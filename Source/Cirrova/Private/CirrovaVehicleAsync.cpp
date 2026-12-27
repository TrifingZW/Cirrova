#include "CirrovaVehicleAsync.h"

#include "CirrovaEngineAero.h"
#include "CirrovaEngineSteering.h"
#include "CirrovaEngineSuspension.h"
#include "CirrovaLog.h"
#include "CirrovaNetworkPhysics.h"
#include "CirrovaWheelFrictionConstraints.h"
#include "PhysicsProxy/ClusterUnionPhysicsProxy.h"
#include "Chaos/PBDRigidsEvolutionGBF.h"
#include "Chaos/PhysicalMaterials.h"
#include "Chaos/ShapeInstance.h"
#include "Chaos/PBDSuspensionConstraintData.h"
#include "Chaos/PBDSuspensionConstraints.h"
#include "Chaos/ParticleHandle.h"
#include "Chaos/PhysicsObjectCollisionInterface.h"
#include "Chaos/Sphere.h"
#include "HAL/PlatformTime.h"
#include "HAL/IConsoleManager.h"
#include "Chaos/PhysicsObjectInternalInterface.h"
#include "Chaos/Particle/ParticleUtilities.h"
// FPhysicsObject 的完整定义位于 Chaos 私有头；物理对象查询需要其成员访问。
#include "PBDRigidsSolver.h"
#include "PhysicsPublic.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "PhysicsProxy/SuspensionConstraintProxy.h"
#include "Runtime/Experimental/Chaos/Private/Chaos/PhysicsObjectInternal.h"

using namespace Chaos;

namespace
{
	// 外力回退模式的内部子步上限：轮胎力与轮速为显式耦合，子步长须低于数值刚度阈值。
	constexpr float MaxSubstepDeltaTime = 0.0025f;
	constexpr int32 MaxSubstepsPerTick = 32;

	// 阻尼压缩速度钳制（m/s）：仅用于外力回退路径的显式耦合稳定性，等效减振器泄压阀。
	// 原生悬挂约束的刚度/阻尼由求解器位置迭代承担，不使用该钳制。
	constexpr float MaxCompressionVelocity = 2.0f;

	// 原生路径的压缩速度数值防护上限（m/s）：仅防止遥测出现荒谬值，不参与动力学。
	constexpr float MaxNativeCompressionVelocity = 20.0f;

	// 滑移归一化参考速度（m/s），低于该值按该值归一，避免低速除零。
	constexpr float SlipReferenceSpeed = 1.0f;

	constexpr float MeterToCentimeter = 100.0f;
	constexpr float CentimeterToMeter = 0.01f;

	// 地面材质摩擦系数上限，避免异常物理材质产生非物理抓地。
	constexpr float MaxSurfaceFriction = 2.0f;

	// ABS 泄压下限：保留少量制动压力，避免完全释放后距离严重增加。
	constexpr float AbsMinModulation = 0.1f;

	// 车轮接触的最大坡面角（80°），避免把垂直墙面当作可支撑地面。
	constexpr float MaxContactSlopeCos = 0.173648f;

	// 静止保持：无驱动输入且底盘低于该速度（cm/s）时回退接触平面内的积分位移。
	constexpr float StaticHoldSpeedThresholdCm = 30.0f;
	constexpr float StaticHoldAngularThresholdRad = 0.5f;
	constexpr float MaxStaticHoldCorrectionCm = 0.5f;

	/** 有限且非负的摩擦系数；无效时回退。 */
	float SanitizeFriction(const float Value, const float Fallback)
	{
		if (!FMath::IsFinite(Value) || Value < 0.0f) { return Fallback; }
		return FMath::Min(Value, MaxSurfaceFriction);
	}

	/** 从接触形状解析地面动/静摩擦系数；无材质时回退默认摩擦。 */
	void ResolveSurfaceFriction(
		const Chaos::FPerShapeData* Shape,
		const float DefaultFriction,
		float& OutFriction,
		float& OutStaticFriction
	)
	{
		const float SafeDefault = SanitizeFriction(DefaultFriction, 1.0f);
		OutFriction = SafeDefault;
		OutStaticFriction = SafeDefault;
		if (!Shape) { return; }

		const Chaos::FMaterialHandle& Handle = Shape->GetMaterial(0);
		const Chaos::FChaosPhysicsMaterial* Material = Handle.Get();
		if (!Material) { return; }

		OutFriction = SanitizeFriction(Material->Friction, SafeDefault);
		OutStaticFriction = Material->StaticFriction > 0.0f
			? SanitizeFriction(Material->StaticFriction, OutFriction)
			: OutFriction;
		OutStaticFriction = FMath::Max(OutStaticFriction, OutFriction);
	}

	/** 逐轮轮胎配置合并后的侧向附着系数（FTireModel::LateralFrictionCoefficient 的同一来源）。 */
	float ComputeLateralFrictionCoefficient(
		const FCirrovaVehicleRuntime& Runtime,
		const FCirrovaWheelRuntime& Wheel
	)
	{
		const float SurfaceScale = FMath::Sqrt(SanitizeFriction(Wheel.GroundFriction, 1.0f));
		const float FrictionMultiplier = FMath::IsFinite(Wheel.FrictionMultiplier)
			? FMath::Max(Wheel.FrictionMultiplier, 0.0f)
			: 1.0f;
		const float LateralPerTire = FMath::IsFinite(Wheel.LateralFrictionScale)
			? FMath::Clamp(Wheel.LateralFrictionScale, 0.0f, 2.0f)
			: 1.0f;
		return Runtime.TireFriction
			* FMath::Clamp(Runtime.TireLateralFrictionScale, 0.0f, 2.0f)
			* SurfaceScale
			* FrictionMultiplier
			* LateralPerTire;
	}

	/** 逐轮轮胎配置合并后的轮胎模型。 */
	CirrovaEngine::FTireModel MakeTireModel(
		const FCirrovaVehicleRuntime& Runtime,
		const FCirrovaWheelRuntime& Wheel
	)
	{
		const float GroundFriction = SanitizeFriction(Wheel.GroundFriction, 1.0f);
		const float GroundStatic = FMath::Max(
			GroundFriction,
			SanitizeFriction(Wheel.GroundStaticFriction, GroundFriction)
		);
		const float SurfaceScale = FMath::Sqrt(GroundFriction);
		const float StaticRatio = GroundFriction > KINDA_SMALL_NUMBER
			? FMath::Sqrt(GroundStatic / GroundFriction)
			: 1.0f;
		const float FrictionMultiplier = FMath::IsFinite(Wheel.FrictionMultiplier)
			? FMath::Max(Wheel.FrictionMultiplier, 0.0f)
			: 1.0f;
		const float StaticPerTire = FMath::IsFinite(Wheel.StaticFrictionScale)
			? FMath::Clamp(Wheel.StaticFrictionScale, 0.0f, 2.0f)
			: 1.0f;

		CirrovaEngine::FTireModel Model;
		Model.FrictionCoefficient = Runtime.TireFriction * SurfaceScale * FrictionMultiplier;
		Model.LateralFrictionCoefficient = ComputeLateralFrictionCoefficient(Runtime, Wheel);
		Model.LateralStiffness = Wheel.LateralStiffnessOverride > 0.0f
			? Wheel.LateralStiffnessOverride
			: Runtime.TireLateralStiffness;
		Model.LoadSensitivity = Runtime.TireLoadSensitivity;
		Model.ReferenceLoad = Runtime.TireReferenceLoad;
		Model.RollingResistance = Runtime.TireRollingResistance;
		Model.StaticFrictionScale = Runtime.TireStaticFrictionScale * StaticRatio * StaticPerTire;
		Model.LateralSlipGraph = Wheel.LateralSlipGraph;
		Model.LateralSlipGraphMultiplier = FMath::IsFinite(Wheel.LateralSlipGraphMultiplier)
			? FMath::Max(Wheel.LateralSlipGraphMultiplier, 0.0f)
			: 1.0f;
		Model.SlipAngleLimitDeg = FMath::IsFinite(Wheel.SlipAngleLimitDeg)
			? FMath::Max(Wheel.SlipAngleLimitDeg, 0.0f)
			: 0.0f;
		Model.SlipModifier = FMath::IsFinite(Wheel.SlipModifier)
			? FMath::Clamp(Wheel.SlipModifier, 0.0f, 1.0f)
			: 1.0f;
		return Model;
	}

	/** 传给轮胎模型的有效法向载荷（SuspensionForceEffect 仅缩放轮胎有效载荷）。 */
	float EffectiveTireNormalLoad(const FCirrovaWheelRuntime& Wheel)
	{
		const float Effect = FMath::IsFinite(Wheel.SuspensionForceEffect)
			? FMath::Clamp(Wheel.SuspensionForceEffect, 0.0f, 10.0f)
			: 1.0f;
		const float Load = FMath::IsFinite(Wheel.NormalLoad) ? FMath::Max(Wheel.NormalLoad, 0.0f) : 0.0f;
		return Load * Effect;
	}

	// 调试 CVar（物理线程只读）：开关悬挂探测/显式力与地面摩擦覆盖。
	static TAutoConsoleVariable<int32> CVarCirrovaSuspensionRaycastsEnabled(
		TEXT("Cirrova.Debug.SuspensionRaycastsEnabled"),
		1,
		TEXT("0 = 跳过悬挂接触探测（对照实验，会改变物理结果）。"),
		ECVF_Default
	);
	static TAutoConsoleVariable<int32> CVarCirrovaDisableForces(
		TEXT("Cirrova.Debug.DisableForces"),
		0,
		TEXT("1 = 禁用气动/模块/轮胎回退显式力（对照约束结果）。"),
		ECVF_Default
	);
	static TAutoConsoleVariable<float> CVarCirrovaFrictionOverride(
		TEXT("Cirrova.Debug.FrictionOverride"),
		0.0f,
		TEXT(">0 = 覆盖地面摩掖系数（用于调试）。"),
		ECVF_Default
	);

	// 重演地面缓存（04 §5.4）：默认开启，0 强制执行完整世界查询对照。
	static TAutoConsoleVariable<int32> CVarCirrovaNetResimRaycastCache(
		TEXT("Cirrova.Net.ResimRaycastCache"),
		1,
		TEXT("1 = 重演帧使用正常帧缓存的地面平面求交；0 = 关闭缓存。"),
		ECVF_Default
	);

	// 调试/自动化：强制按重演帧运行（不依赖真实网络回滚）。默认 0。
	static TAutoConsoleVariable<int32> CVarCirrovaNetDebugForceResimulating(
		TEXT("Cirrova.Net.DebugForceResimulating"),
		0,
		TEXT("1 = 强制物理回调按重演帧处理（验证重演输入/缓存/输出抑制）。"),
		ECVF_Default
	);

	// 参考转向角更新：驾驶输入正值为左转，容器信号正值为右转，故取反。
	void UpdateSteeringAngle(
		FCirrovaVehicleRuntime& Runtime,
		const float SteeringInput,
		const float DeltaTime
	)
	{
		const float SafeInput = FMath::IsFinite(SteeringInput) ? SteeringInput : 0.0f;
		const float Target = -FMath::Clamp(SafeInput, -1.0f, 1.0f) * Runtime.MaxSteeringAngle;
		if (Runtime.SteeringRateLimitRad > KINDA_SMALL_NUMBER && DeltaTime > 0.0f)
		{
			const float MaxDelta = Runtime.SteeringRateLimitRad * DeltaTime;
			Runtime.SteeringAngleRad = FMath::Clamp(
				Target,
				Runtime.SteeringAngleRad - MaxDelta,
				Runtime.SteeringAngleRad + MaxDelta
			);
		}
		else
		{
			Runtime.SteeringAngleRad = Target;
		}
	}

	/**
	 * 单轮转向角：阿克曼分配按转弯半径给出内外轮差；关闭时所有可转向轮同角。
	 *
	 * 参考自行车模型：`tan(δ) = L / R`；容器约定正值为右转。
	 * 内侧轮用较小转弯半径，故转角幅值更大。
	 */
	float ComputeWheelSteeringAngle(
		const FCirrovaVehicleRuntime& Runtime,
		const FCirrovaWheelRuntime& Wheel
	)
	{
		if (!Wheel.bSteerable) { return 0.0f; }

		const float ReferenceAngle = Runtime.SteeringAngleRad;
		if (!Runtime.bEnableAckermannSteering
			|| FMath::Abs(ReferenceAngle) < 1e-4f
			|| Runtime.Wheels.IsEmpty())
		{
			return ReferenceAngle;
		}

		float RearX = Runtime.Wheels[0].MountLocation.X;
		float FrontX = RearX;
		for (const FCirrovaWheelRuntime& Other : Runtime.Wheels)
		{
			RearX = FMath::Min(RearX, Other.MountLocation.X);
			FrontX = FMath::Max(FrontX, Other.MountLocation.X);
		}
		const float WheelBase = FrontX - RearX;
		if (WheelBase <= KINDA_SMALL_NUMBER) { return ReferenceAngle; }

		const float Sign = FMath::Sign(ReferenceAngle);
		const float AbsRadius = WheelBase / FMath::Abs(FMath::Tan(ReferenceAngle));
		const float Longitudinal = Wheel.MountLocation.X - RearX;
		// 内侧轮（与转向方向同侧）距离转向中心更近。
		const float Denominator = AbsRadius - Sign * Wheel.MountLocation.Y;
		if (Denominator <= KINDA_SMALL_NUMBER) { return ReferenceAngle; }

		const float WheelAngle = Sign * FMath::Atan(Longitudinal / Denominator);
		if (!FMath::IsFinite(WheelAngle)) { return ReferenceAngle; }
		return FMath::Clamp(WheelAngle, -Runtime.MaxSteeringAngle, Runtime.MaxSteeringAngle);
	}

	/** 逐轮制动信号：脚刹（含 ABS 调制）、手刹与自动驻车取较大容量；信号归一化到转向节容量。 */
	void ComputeBrakeSignals(
		FCirrovaVehicleRuntime& Runtime,
		const FCirrovaVehicleAsyncInput& Input,
		const float VehicleSpeedMps
	)
	{
		const float Brake = FMath::IsFinite(Input.Brake) ? FMath::Clamp(Input.Brake, 0.0f, 1.0f) : 0.0f;
		const float Handbrake = FMath::IsFinite(Input.Handbrake)
			? FMath::Clamp(Input.Handbrake, 0.0f, 1.0f)
			: 0.0f;
		const float Throttle = FMath::IsFinite(Input.Throttle)
			? FMath::Clamp(Input.Throttle, 0.0f, 1.0f)
			: 0.0f;
		const float AbsSpeed = FMath::IsFinite(VehicleSpeedMps)
			? FMath::Abs(VehicleSpeedMps)
			: TNumericLimits<float>::Max();
		const bool bAutoHandbrakeConditions = Runtime.bEnableAutoHandbrake
			&& Throttle < 0.02f
			&& Brake < 0.02f
			&& Handbrake < 0.02f
			&& AbsSpeed < Runtime.AutoHandbrakeVelocityThresholdMps;
		bool bAnyAutoActive = false;
		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			const float Base = Runtime.MaxBrakeTorquePerWheel.IsValidIndex(Index)
				? Runtime.MaxBrakeTorquePerWheel[Index]
				: 0.0f;
			const float KnuckleCapacity = Runtime.KnuckleBrakeTorquePerWheel.IsValidIndex(Index)
				? Runtime.KnuckleBrakeTorquePerWheel[Index]
				: Base;
			const float Modulation = Runtime.ABSModulation.IsValidIndex(Index)
				? Runtime.ABSModulation[Index]
				: 1.0f;
			const float FootCapacity = Brake * Modulation * FMath::Max(Base, 0.0f);

			// 手刹不参与 ABS 调制（旧行为）。
			const float HandbrakeTorque = Runtime.HandbrakeTorquePerWheel.IsValidIndex(Index)
				? Runtime.HandbrakeTorquePerWheel[Index]
				: 0.0f;
			const bool bHandbrakeOnWheel = Handbrake > 0.0f
				&& Wheel.bHandbrakeEnabled
				&& HandbrakeTorque > 0.0f;
			const float HandbrakeCapacity = bHandbrakeOnWheel ? Handbrake * HandbrakeTorque : 0.0f;

			const float AutoTorque = Runtime.AutoHandbrakeTorquePerWheel.IsValidIndex(Index)
				? Runtime.AutoHandbrakeTorquePerWheel[Index]
				: 0.0f;
			const bool bAutoOnWheel = bAutoHandbrakeConditions
				&& Wheel.bAutoHandbrakeEnabled
				&& AutoTorque > 0.0f;
			const float AutoCapacity = bAutoOnWheel ? AutoTorque : 0.0f;

			Wheel.bHandbrakeApplied = bHandbrakeOnWheel;
			Wheel.bAutoHandbrakeActive = bAutoOnWheel;
			bAnyAutoActive |= bAutoOnWheel;
			Wheel.BrakeTorqueCapacity = FMath::Max(FootCapacity, FMath::Max(HandbrakeCapacity, AutoCapacity));
			Wheel.BrakeSignal = KnuckleCapacity > KINDA_SMALL_NUMBER
				? FMath::Clamp(Wheel.BrakeTorqueCapacity / KnuckleCapacity, 0.0f, 1.0f)
				: 0.0f;
		}
		Runtime.bAutoHandbrakeActive = bAnyAutoActive;
	}

	/** 扭矩矢量：左转时右侧驱动轮增加正扭矩，左侧反向。 */
	float ComputeVectoringTorque(
		const FCirrovaVehicleRuntime& Runtime,
		const FCirrovaWheelRuntime& Wheel,
		const int32 WheelIndex
	)
	{
		if (!Runtime.bEnableTorqueVectoring
			|| Runtime.TorqueVectoringStrength <= 0.0f
			|| !Runtime.DrivenWheels.IsValidIndex(WheelIndex)
			|| !Runtime.DrivenWheels[WheelIndex])
		{
			return 0.0f;
		}
		const float Steering = FMath::Clamp(Runtime.LastSteeringInput, -1.0f, 1.0f);
		const float Throttle = FMath::Clamp(Runtime.LastThrottleInput, 0.0f, 1.0f);
		if (FMath::Abs(Steering) < KINDA_SMALL_NUMBER || Throttle <= 0.0f) { return 0.0f; }

		const float Side = Wheel.MountLocation.Y >= 0.0f ? 1.0f : -1.0f;
		return Side * Steering * Throttle * Runtime.TorqueVectoringStrength;
	}


	/** 低速静摩擦权重：1 为静止，0 为完全滑动。 */
	float ComputeStictionWeight(const FCirrovaWheelRuntime& Wheel)
	{
		if (!Wheel.bInContact) { return 0.0f; }

		const float LongitudinalSlip = Wheel.SurfaceSpeed - Wheel.ContactLongitudinalSpeed;
		const float CombinedSlip = FMath::Sqrt(
			FMath::Square(LongitudinalSlip)
			+ FMath::Square(Wheel.ContactLateralSpeed)
		);
		if (!FMath::IsFinite(CombinedSlip)) { return 0.0f; }
		return 1.0f - FMath::Clamp(CombinedSlip / SlipReferenceSpeed, 0.0f, 1.0f);
	}

	/** 按静摩擦权重在动/静界之间线性插值。 */
	float EffectiveFrictionLimit(
		const float KineticLimit,
		const float StaticLimit,
		const float StictionWeight
	)
	{
		return FMath::Lerp(
			FMath::Max(KineticLimit, 0.0f),
			FMath::Max(StaticLimit, 0.0f),
			FMath::Clamp(StictionWeight, 0.0f, 1.0f)
		);
	}

	/** 更新纵向松弛后的轮面速度；制动或离地时重置为真实轮面速度。 */
	void UpdateLongitudinalRelaxation(
		const FCirrovaVehicleRuntime& Runtime,
		FCirrovaWheelRuntime& Wheel,
		const float DeltaTime,
		const bool bBraking
	)
	{
		const float SurfaceSpeed = Wheel.Omega * Wheel.Radius;
		Wheel.SurfaceSpeed = SurfaceSpeed;
		if (!FMath::IsFinite(SurfaceSpeed)) { Wheel.RelaxedSurfaceSpeed = 0.0f; return; }

		const float RelaxationLength = FMath::Max(Runtime.TireRelaxationLength, 0.0f);
		if (!Wheel.bInContact || bBraking || RelaxationLength <= KINDA_SMALL_NUMBER)
		{
			Wheel.RelaxedSurfaceSpeed = SurfaceSpeed;
			Wheel.bLongitudinalRelaxationInitialized = Wheel.bInContact;
			return;
		}
		if (!Wheel.bLongitudinalRelaxationInitialized)
		{
			Wheel.RelaxedSurfaceSpeed = SurfaceSpeed;
			Wheel.bLongitudinalRelaxationInitialized = true;
			return;
		}

		const float Speed = FMath::Max(
			FMath::Abs(Wheel.ContactLongitudinalSpeed),
			SlipReferenceSpeed
		);
		const float Blend = 1.0f - FMath::Exp(-Speed * DeltaTime / RelaxationLength);
		Wheel.RelaxedSurfaceSpeed += (SurfaceSpeed - Wheel.RelaxedSurfaceSpeed) * Blend;
		if (!FMath::IsFinite(Wheel.RelaxedSurfaceSpeed))
		{
			Wheel.RelaxedSurfaceSpeed = SurfaceSpeed;
		}
	}

	/**
	 * ABS/TCS 逐轮调制：输入为上一步遥测，物理线程每步更新。
	 *
	 * ABS：制动中且车速高于门限时，纵向滑移率（负值为拖滑）超过进入阈即泄压，
	 * 回落到退出阈以下后建压；迟滞与速率限制避免极限环。
	 * TCS：驱动轮正滑移超过阈值时衰减油门。
	 */
	void UpdateTractionControls(
		FCirrovaVehicleRuntime& Runtime,
		const FVector& LinearVelocity,
		const float BrakeInput,
		const float DeltaTime
	)
	{
		const float SafeDt = FMath::IsFinite(DeltaTime) && DeltaTime > 0.0f ? DeltaTime : 0.0f;
		if (Runtime.ABSModulation.Num() != Runtime.Wheels.Num())
		{
			Runtime.ABSModulation.Init(1.0f, Runtime.Wheels.Num());
		}

		const float SpeedMs = LinearVelocity.Size() * CentimeterToMeter;
		const float Brake = FMath::IsFinite(BrakeInput)
			? FMath::Clamp(BrakeInput, 0.0f, 1.0f)
			: 0.0f;
		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			const FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			float& Modulation = Runtime.ABSModulation[Index];
			const bool bAbsWheelEnabled = Runtime.ABSEnabledPerWheel.IsValidIndex(Index)
				? Runtime.ABSEnabledPerWheel[Index] != 0
				: Runtime.bEnableABS;
			const bool bAbsActive = Runtime.bEnableABS
				&& bAbsWheelEnabled
				&& Brake > 0.0f
				&& Wheel.bInContact
				&& SpeedMs > Runtime.ABSMinSpeed;

			if (!bAbsActive)
			{
				Modulation = FMath::Min(Modulation + Runtime.ABSApplyRate * SafeDt, 1.0f);
			}
			else if (Wheel.SlipRatio < -Runtime.ABSSlipThreshold)
			{
				Modulation = FMath::Max(
					Modulation - Runtime.ABSReleaseRate * SafeDt,
					AbsMinModulation
				);
			}
			else if (Wheel.SlipRatio > -Runtime.ABSReleaseThreshold)
			{
				Modulation = FMath::Min(Modulation + Runtime.ABSApplyRate * SafeDt, 1.0f);
			}
		}

		// TCS：驱动轮正滑移（空转）超阈时衰减油门。
		bool bDrivenSlip = false;
		if (Runtime.bEnableTCS && FMath::Clamp(Runtime.TCSModulation, 0.0f, 1.0f) > 0.0f)
		{
			for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
			{
				const FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
				const bool bDriven = Runtime.DrivenWheels.IsValidIndex(Index)
					&& Runtime.DrivenWheels[Index];
				const bool bTcsParticipates = Runtime.TCSEnabledPerWheel.IsValidIndex(Index)
					? Runtime.TCSEnabledPerWheel[Index] != 0
					: true;
				if (bDriven && bTcsParticipates && Wheel.bInContact
					&& Wheel.SlipRatio > Runtime.TCSSlipThreshold)
				{
					bDrivenSlip = true;
					break;
				}
			}
		}
		if (bDrivenSlip)
		{
			Runtime.TCSModulation = FMath::Max(
				Runtime.TCSModulation - Runtime.TCSReleaseRate * SafeDt,
				0.0f
			);
		}
		else
		{
			Runtime.TCSModulation = FMath::Min(
				Runtime.TCSModulation + Runtime.TCSReleaseRate * SafeDt,
				1.0f
			);
		}
	}

	/** 逐轮写入转向节制动信号；约束形态下由求解器承担制动的轮写 0。 */
	void WriteBrakeSignals(const FCirrovaVehicleRuntime& Runtime, const bool bConstraintCoupling)
	{
		if (Runtime.BrakeSignalPorts.Num() != Runtime.Wheels.Num()) { return; }

		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			const FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			const CirrovaContainer::FPortId Port = Runtime.BrakeSignalPorts[Index];
			if (!Port.IsValid()) { continue; }

			// 求解器制动行承担的轮写 0，其余（离地、载荷为零、外力回退）
			// 由一维域转向节摩擦约束承担制动。
			const bool bSolverOwnsBrake = bConstraintCoupling && Wheel.bTireConstraintApplied;
			if (!Runtime.Graph->Simulator) { return; }
			Runtime.Graph->Simulator->WriteSignal(
				Port,
				bSolverOwnsBrake ? 0.0f : Wheel.BrakeSignal
			);
		}
	}

	/** 解析底盘粒子；单粒子与 Cluster Union 代理均支持，其余或未初始化返回空。 */
	FPBDRigidParticleHandle* ResolveParticle(IPhysicsProxyBase* Proxy)
	{
		if (!Proxy) { return nullptr; }
		if (Proxy->GetType() == EPhysicsProxyType::SingleParticleProxy)
		{
			auto* ParticleProxy = static_cast<FSingleParticlePhysicsProxy*>(Proxy);
			FGeometryParticleHandle* Handle = ParticleProxy->GetHandle_LowLevel();
			return Handle ? Handle->CastToRigidParticle() : nullptr;
		}
		if (Proxy->GetType() == EPhysicsProxyType::ClusterUnionProxy)
		{
			auto* ClusterProxy = static_cast<FClusterUnionPhysicsProxy*>(Proxy);
			FGeometryParticleHandle* Handle = static_cast<FGeometryParticleHandle*>(ClusterProxy->GetParticle_Internal());
			return Handle ? Handle->CastToRigidParticle() : nullptr;
		}
		return nullptr;
	}

	Chaos::FVec3 ToChaosVector(const FVector& Vector)
	{
		return Chaos::FVec3(Vector.X, Vector.Y, Vector.Z);
	}

	bool IsFiniteVector(const FVector& Vector)
	{
		return FMath::IsFinite(Vector.X) && FMath::IsFinite(Vector.Y) && FMath::IsFinite(Vector.Z);
	}

	/** 接触法线是否可作为车轮支撑面；过滤垂直墙面。 */
	bool IsGroundContactNormal(const FVector& Normal, const FVector& ChassisUp)
	{
		const FVector UnitNormal = Normal.GetSafeNormal();
		return !UnitNormal.IsNearlyZero()
			&& FVector::DotProduct(UnitNormal, ChassisUp) >= MaxContactSlopeCos;
	}

	/** 接触探针前瞻补偿（cm）：仅时间膨胀 <1 时按未膨胀帧长估计位移。 */
	float ComputeSuspensionLookaheadCm(
		const FCirrovaWheelRuntime& Wheel,
		const FVector& SuspensionAxis,
		const FVector& LinearVelocityCm,
		const float SimDeltaTime,
		const float TimeDilation
	)
	{
		if (!FMath::IsFinite(TimeDilation) || TimeDilation <= 0.01f || TimeDilation >= 1.0f) { return 0.0f; }
		if (!FMath::IsFinite(SimDeltaTime) || SimDeltaTime <= 0.0f) { return 0.0f; }
		const float Along = FMath::Abs(FVector::DotProduct(LinearVelocityCm, SuspensionAxis));
		if (!FMath::IsFinite(Along)) { return 0.0f; }
		const float Scaled = Along * SimDeltaTime / FMath::Clamp(TimeDilation, 0.01f, 1.0f);
		const float MaxExpansion = FMath::Min(
			2.0f * Wheel.Radius * MeterToCentimeter,
			Wheel.MaxLength * MeterToCentimeter
		);
		const float Clamped = FMath::Min(FMath::Max(Scaled, 0.0f), FMath::Max(MaxExpansion, 0.0f));
		return FMath::IsFinite(Clamped) ? Clamped : 0.0f;
	}

	/** 单轮接触解：射线/球体/圆柱包络、接触坐标系、地面材质与相对速度。 */
	void SolveContact(
		FPhysicsObjectCollisionInterface_Internal& CollisionInterface,
		const TArray<Chaos::FConstPhysicsObjectHandle>& BlockingObjects,
		const TArray<Chaos::FConstPhysicsObjectHandle>& UnsupportedGroundObjects,
		FPhysicsSolver* Solver,
		const FGeometryParticleHandle* ChassisParticle,
		const FTransform& ChassisToWorld,
		const FVector& ChassisUp,
		const FVector& LinearVelocity,
		const FVector& AngularVelocity,
		const FVector& CenterOfMass,
		const ECirrovaWheelProbeMode ProbeMode,
		const bool bForceSuspensionFallback,
		FCirrovaVehicleRuntime& Runtime,
		const float SimDeltaTime,
		FCirrovaWheelRuntime& Wheel
	)
	{
		const FVector MountWorld = ChassisToWorld.TransformPosition(Wheel.MountLocation);
		FVector SuspensionAxis =
			ChassisToWorld.TransformVectorNoScale(Wheel.SuspensionAxis).GetSafeNormal();
		if (SuspensionAxis.IsNearlyZero()) { SuspensionAxis = ChassisUp; }

		// 沿悬挂轴下探；轴越倾斜，轮心沿射线方向的半径补偿越长；时间膨胀 <1 时加前瞻补偿。
		const float AxisVertical = FMath::Max(
			FMath::Abs(FVector::DotProduct(SuspensionAxis, ChassisUp)),
			0.25f
		);
		const float BaseTraceLength =
			(Wheel.MaxLength + Wheel.Radius / AxisVertical) * MeterToCentimeter;
		const float LookaheadCm = ComputeSuspensionLookaheadCm(
			Wheel,
			SuspensionAxis,
			LinearVelocity,
			SimDeltaTime,
			Runtime.TimeDilation
		);
		const float TraceLength = BaseTraceLength + LookaheadCm;
		const FVector BaseTraceEnd = MountWorld - SuspensionAxis * BaseTraceLength;
		const FVector TraceEnd = MountWorld - SuspensionAxis * TraceLength;

		FVector SteeringAxis =
			ChassisToWorld.TransformVectorNoScale(Wheel.SteeringAxis).GetSafeNormal();
		if (SteeringAxis.IsNearlyZero()) { SteeringAxis = ChassisUp; }
		const FQuat SteeringRotation(
			SteeringAxis,
			Wheel.bSteerable ? Wheel.SteeringAngleRad : 0.0f
		);
		const EAxis::Type ForwardAxis = Wheel.AxisType == ECirrovaWheelAxisType::Y ? EAxis::Y : EAxis::X;
		const EAxis::Type SpinAxis = Wheel.AxisType == ECirrovaWheelAxisType::Y ? EAxis::X : EAxis::Y;
		const FVector WheelSpinAxis =
			SteeringRotation.RotateVector(ChassisToWorld.GetUnitAxis(SpinAxis)).GetSafeNormal();

		Wheel.bInContact = false;
		Wheel.GroundProxy = nullptr;
		Wheel.bGroundSupportsConstraint = false;
		Wheel.RaycastLength = Wheel.MaxLength;
		Wheel.GroundFriction = FMath::IsFinite(Runtime.DefaultSurfaceFriction)
			? Runtime.DefaultSurfaceFriction
			: 1.0f;
		Wheel.GroundStaticFriction = Wheel.GroundFriction;
		FVector GroundVelocity = FVector::ZeroVector;
		const bool bRaycastsEnabled = CVarCirrovaSuspensionRaycastsEnabled.GetValueOnAnyThread() != 0;
		bool bResolvedByCache = false;
		const bool bCacheEnabled = CVarCirrovaNetResimRaycastCache.GetValueOnAnyThread() != 0;
		if (bCacheEnabled && Runtime.bResimulating && Wheel.bResimGroundCacheValid)
		{
			Wheel.ResimGroundCacheAge += 1;
			const float Denom = -FVector::DotProduct(SuspensionAxis, Wheel.ResimGroundNormal);
			if (Wheel.ResimGroundCacheAge > 8 || FMath::Abs(Denom) < 1.0e-4f)
			{
				Wheel.bResimGroundCacheValid = false;
			}
			else
			{
				const float Distance = FVector::DotProduct(Wheel.ResimGroundPoint - MountWorld, Wheel.ResimGroundNormal) / Denom;
				if (FMath::IsFinite(Distance) && Distance > 0.0f && Distance <= TraceLength)
				{
					const FVector HitPosition = MountWorld - SuspensionAxis * Distance;
					Wheel.bInContact = true;
					Wheel.ContactPoint = HitPosition;
					Wheel.ContactNormal = Wheel.ResimGroundNormal;
					Wheel.GroundFriction = Wheel.ResimGroundFriction;
					Wheel.GroundStaticFriction = Wheel.ResimGroundStaticFriction;
					Wheel.WheelCenter = Wheel.ContactPoint
						+ Wheel.ContactNormal * (Wheel.Radius * MeterToCentimeter);
					Wheel.RaycastLength = FMath::Clamp(
						FVector::DotProduct(MountWorld - Wheel.WheelCenter, SuspensionAxis) * CentimeterToMeter,
						Wheel.MinLength,
						Wheel.MaxLength
					);
					Wheel.GroundProxy = Wheel.ResimGroundProxy;
					Wheel.bGroundSupportsConstraint = !bForceSuspensionFallback
						&& Wheel.ResimGroundSupportsConstraint
						&& Wheel.GroundProxy
						&& Wheel.GroundProxy->GetType() == EPhysicsProxyType::SingleParticleProxy;
					GroundVelocity = FVector::ZeroVector;
					bResolvedByCache = true;
					++Runtime.ResimGroundCacheHits;
				}
				else
				{
					Wheel.bResimGroundCacheValid = false;
				}
			}
		}
		if (bRaycastsEnabled && !BlockingObjects.IsEmpty() && !bResolvedByCache)
		{
			bool bHit = false;
			FVector HitPosition = FVector::ZeroVector;
			FVector HitNormal = ChassisUp;
			FGeometryParticleHandle* HitActor = nullptr;
			const Chaos::FPerShapeData* HitShape = nullptr;

			if (ProbeMode == ECirrovaWheelProbeMode::Cylinder)
			{
				// 圆柱包络：Chaos 的 ShapeSweep 不支持 FCylinder，沿轮宽布置多条射线，
				// 取沿悬挂轴最先命中的接触作为包络接触。
				const int32 EnvelopeSamples = 3;
				const float HalfWidthCm = FMath::Max(Wheel.WheelWidth, 0.01f) * 50.0f;
				float BestAxialDistance = TNumericLimits<float>::Max();
				for (int32 Sample = 0; Sample < EnvelopeSamples; ++Sample)
				{
					const float Alpha = EnvelopeSamples > 1
						? 2.0f * static_cast<float>(Sample) / static_cast<float>(EnvelopeSamples - 1) - 1.0f
						: 0.0f;
					const FVector SampleOrigin = MountWorld + WheelSpinAxis * (Alpha * HalfWidthCm);
					const FVector SampleEnd = SampleOrigin - SuspensionAxis * TraceLength;
					ChaosInterface::FPTRaycastHit Hit;
					if (!CollisionInterface.LineTrace(
						BlockingObjects,
						SampleOrigin,
						SampleEnd,
						false,
						Hit
					)) { continue; }
					if (!IsFiniteVector(Hit.WorldPosition)
						|| !IsFiniteVector(Hit.WorldNormal)
						|| !IsGroundContactNormal(Hit.WorldNormal, ChassisUp)) { continue; }

					const float AxialDistance = FVector::DotProduct(
						SampleOrigin - Hit.WorldPosition,
						SuspensionAxis
					);
					if (AxialDistance >= BestAxialDistance) { continue; }

					BestAxialDistance = AxialDistance;
					bHit = true;
					HitPosition = Hit.WorldPosition;
					HitNormal = Hit.WorldNormal;
					HitActor = Hit.Actor;
					HitShape = Hit.Shape;
				}
			}
			else if (ProbeMode == ECirrovaWheelProbeMode::Sphere)
			{
				// 球体扫掠：从轮心最高位置上方开始，覆盖整个悬挂行程。
				const float RadiusCm = Wheel.Radius * MeterToCentimeter;
				constexpr float ProbeMarginCm = 10.0f;
				const FVector SweepEnd = MountWorld
					- SuspensionAxis * (Wheel.MaxLength * MeterToCentimeter + ProbeMarginCm + LookaheadCm);
				const Chaos::FSphere Probe(Chaos::FVec3(0.0f, 0.0f, 0.0f), RadiusCm);
				Chaos::FSweepParameters SweepParameters;
				ChaosInterface::FPTSweepHit SweepHit;
				bHit = CollisionInterface.ShapeSweep(
					BlockingObjects,
					Probe,
					FTransform(FQuat::Identity, MountWorld),
					SweepEnd,
					SweepParameters,
					SweepHit
				);
				if (bHit)
				{
					// 初始重叠时位置/法线未初始化；此时回退射线。
					if (!IsFiniteVector(SweepHit.WorldPosition)
						|| !IsFiniteVector(SweepHit.WorldNormal)
						|| SweepHit.WorldNormal.IsNearlyZero()
						|| !IsGroundContactNormal(SweepHit.WorldNormal, ChassisUp))
					{
						bHit = false;
					}
					else
					{
						HitPosition = SweepHit.WorldPosition;
						HitNormal = SweepHit.WorldNormal;
						HitActor = SweepHit.Actor;
						HitShape = SweepHit.Shape;
					}
				}
			}

			// 扫掠未命中（深度压缩/陡峭边缘）时回退到零厚度射线。
			if (!bHit)
			{
				ChaosInterface::FPTRaycastHit Hit;
				bHit = CollisionInterface.LineTrace(
					BlockingObjects,
					MountWorld,
					TraceEnd,
					false,
					Hit
				);
				if (bHit)
				{
					if (!IsFiniteVector(Hit.WorldPosition)
						|| !IsFiniteVector(Hit.WorldNormal)
						|| !IsGroundContactNormal(Hit.WorldNormal, ChassisUp))
					{
						bHit = false;
					}
					else
					{
						HitPosition = Hit.WorldPosition;
						HitNormal = Hit.WorldNormal;
						HitActor = Hit.Actor;
						HitShape = Hit.Shape;
					}
				}
			}

			// 自命中防护：忽略拥有者组件，并排除命中底盘自身粒子的情况。
			if (bHit && HitActor == ChassisParticle) { bHit = false; }

			Wheel.bInContact = bHit;
			if (Wheel.bInContact)
			{
				Wheel.ContactPoint = HitPosition;
				Wheel.ContactNormal = HitNormal.GetSafeNormal();
				if (Wheel.ContactNormal.IsNearlyZero()) { Wheel.ContactNormal = ChassisUp; }

				ResolveSurfaceFriction(
					HitShape,
					Runtime.DefaultSurfaceFriction,
					Wheel.GroundFriction,
					Wheel.GroundStaticFriction
				);

				// 轮心由接触点沿法线偏移半径，再投影到悬挂轴得到弹簧长度。
				Wheel.WheelCenter =
					Wheel.ContactPoint + Wheel.ContactNormal * (Wheel.Radius * MeterToCentimeter);
				Wheel.RaycastLength = FMath::Clamp(
					FVector::DotProduct(MountWorld - Wheel.WheelCenter, SuspensionAxis)
					* CentimeterToMeter,
					Wheel.MinLength,
					Wheel.MaxLength
				);
				const float FrictionOverride = CVarCirrovaFrictionOverride.GetValueOnAnyThread();
				if (FMath::IsFinite(FrictionOverride) && FrictionOverride > 0.0f)
				{
					Wheel.GroundFriction = SanitizeFriction(FrictionOverride, 1.0f);
					Wheel.GroundStaticFriction = Wheel.GroundFriction;
				}
				Wheel.GroundProxy = HitActor ? HitActor->PhysicsProxy() : nullptr;
				bool bClusterGround = false;
				if (HitActor)
				{
					if (const FPBDRigidClusteredParticleHandle* Clustered = HitActor->CastToClustered())
					{
						bClusterGround = Clustered->Parent() != nullptr;
					}
					if (!bClusterGround && Solver)
					{
						if (FPBDRigidsEvolution* Evolution = Solver->GetEvolution())
						{
							FClusterUnionManager& ClusterManager =
								Evolution->GetRigidClustering().GetClusterUnionManager();
							if (const FPBDRigidParticleHandle* HitRigid = HitActor->CastToRigidParticle())
							{
								bClusterGround = ClusterManager.FindClusterUnionFromParticle(HitRigid) != nullptr;
							}
							if (!bClusterGround)
							{
								FPBDRigidClusteredParticleHandle* Clustered =
									const_cast<FGeometryParticleHandle*>(HitActor)->CastToClustered();
								bClusterGround = Clustered != nullptr
									&& ClusterManager.IsClusterUnionParticle(Clustered);
							}
						}
					}
				}
				Wheel.bGroundSupportsConstraint = !bForceSuspensionFallback
					&& Wheel.GroundProxy
					&& Wheel.GroundProxy->GetType() == EPhysicsProxyType::SingleParticleProxy
					&& !bClusterGround;
				if (Wheel.bGroundSupportsConstraint && Wheel.GroundProxy)
				{
					for (const Chaos::FConstPhysicsObjectHandle Object : UnsupportedGroundObjects)
					{
						if (Object && Object->PhysicsProxy() == Wheel.GroundProxy)
						{
							Wheel.bGroundSupportsConstraint = false;
							break;
						}
					}
				}

				// 动态地面：接触点速度叠加地面刚体的平动与转动贡献。
				bool bDynamicGround = false;
				if (auto* GroundParticle = HitActor ? HitActor->CastToRigidParticle() : nullptr)
				{
					bDynamicGround = GroundParticle->ObjectState() != EObjectStateType::Static;
					const FVector GroundArm = Wheel.ContactPoint - FVector(GroundParticle->GetX());
					GroundVelocity =
						FVector(GroundParticle->GetV())
						+ FVector::CrossProduct(FVector(GroundParticle->GetW()), GroundArm);
					if (!IsFiniteVector(GroundVelocity)) { GroundVelocity = FVector::ZeroVector; }
				}
				// 仅非重演帧写入静态地面缓存；动态地面使缓存失效。
				if (!Runtime.bResimulating)
				{
					if (!bDynamicGround && bCacheEnabled)
					{
						Wheel.bResimGroundCacheValid = true;
						Wheel.ResimGroundCacheAge = 0;
						Wheel.ResimGroundPoint = Wheel.ContactPoint;
						Wheel.ResimGroundNormal = Wheel.ContactNormal;
						Wheel.ResimGroundFriction = Wheel.GroundFriction;
						Wheel.ResimGroundStaticFriction = Wheel.GroundStaticFriction;
						Wheel.ResimGroundProxy = Wheel.GroundProxy;
						Wheel.ResimGroundSupportsConstraint = Wheel.bGroundSupportsConstraint;
					}
					else
					{
						Wheel.bResimGroundCacheValid = false;
					}
					if (bDynamicGround)
					{
						++Runtime.ResimGroundDynamicInvalidations;
					}
				}
			}
		}
		if (!Wheel.bInContact && !Runtime.bResimulating)
		{
			// 正常帧离地清除缓存。
			Wheel.bResimGroundCacheValid = false;
		}
		if (Runtime.bResimulating && !bResolvedByCache)
		{
			++Runtime.ResimGroundCacheMisses;
		}
		if (!Wheel.bInContact)
		{
			Wheel.ContactPoint = BaseTraceEnd;
			Wheel.ContactNormal = ChassisUp;
			Wheel.WheelCenter = MountWorld - SuspensionAxis * (Wheel.MaxLength * MeterToCentimeter);
			Wheel.RaycastLength = Wheel.MaxLength;
		}

		FVector Forward = SteeringRotation.RotateVector(ChassisToWorld.GetUnitAxis(ForwardAxis));
		Forward = (Forward - Wheel.ContactNormal * FVector::DotProduct(Forward, Wheel.ContactNormal))
			.GetSafeNormal();
		if (Forward.IsNearlyZero()) { Forward = ChassisToWorld.GetUnitAxis(ForwardAxis); }
		if (Wheel.bReverseDirection) { Forward = -Forward; }
		Wheel.LongitudinalAxis = Forward;
		Wheel.LateralAxis = FVector::CrossProduct(Wheel.ContactNormal, Forward).GetSafeNormal();
		if (Wheel.LateralAxis.IsNearlyZero()) { Wheel.LateralAxis = ChassisToWorld.GetUnitAxis(EAxis::Y); }

		const FVector PositionOffset = Wheel.ForceOffsetCm;
		const FVector ApplicationPoint = Wheel.ContactPoint
			+ Wheel.LongitudinalAxis * PositionOffset.X
			+ Wheel.LateralAxis * PositionOffset.Y
			+ Wheel.ContactNormal * PositionOffset.Z;
		Wheel.ForceApplicationPoint = IsFiniteVector(ApplicationPoint) ? ApplicationPoint : Wheel.ContactPoint;

		Wheel.GroundVelocity = GroundVelocity;
		Wheel.ContactVelocity = LinearVelocity
			+ FVector::CrossProduct(AngularVelocity, Wheel.ContactPoint - CenterOfMass)
			- GroundVelocity;

		Wheel.ContactLongitudinalSpeed =
			FVector::DotProduct(Wheel.ContactVelocity, Wheel.LongitudinalAxis) * CentimeterToMeter;
		Wheel.ContactLateralSpeed =
			FVector::DotProduct(Wheel.ContactVelocity, Wheel.LateralAxis) * CentimeterToMeter;
		Wheel.SlipAngleRad = FMath::Atan2(
			Wheel.ContactLateralSpeed,
			FMath::Max(FMath::Abs(Wheel.ContactLongitudinalSpeed), SlipReferenceSpeed)
		);

		// 非有限值归零，避免 NaN 沿遥测与轮胎模型传播。
		if (!FMath::IsFinite(Wheel.ContactLongitudinalSpeed)) { Wheel.ContactLongitudinalSpeed = 0.0f; }
		if (!FMath::IsFinite(Wheel.ContactLateralSpeed)) { Wheel.ContactLateralSpeed = 0.0f; }
		if (!FMath::IsFinite(Wheel.SlipAngleRad)) { Wheel.SlipAngleRad = 0.0f; }
	}

	/** 读回原生悬挂约束的求解长度，并按求解器步长与位置迭代数刷新刚度/阻尼。 */
	void RefreshSuspensionConstraints(
		FCirrovaVehicleRuntime& Runtime,
		FPhysicsSolver& Solver,
		float SolverDeltaTime
	)
	{
		auto* Evolution = Solver.GetEvolution();
		if (!Evolution) { return; }

		const int32 PositionIterations = FMath::Max(Evolution->GetNumPositionIterations(), 1);
		const float IterationScale = 1.0f / static_cast<float>(PositionIterations);
		FPBDSuspensionConstraints& Container = Evolution->GetSuspensionConstraints();

		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			if (!Wheel.bUseSuspensionConstraint || !Wheel.SuspensionConstraint) { continue; }

			FSuspensionConstraintPhysicsProxy* Proxy =
				Wheel.SuspensionConstraint->GetProxy<FSuspensionConstraintPhysicsProxy>();
			FPBDSuspensionConstraintHandle* Handle = Proxy ? Proxy->GetHandle() : nullptr;
			if (!Handle) { continue; }

			const int32 Index = Handle->GetConstraintIndex();
			if (Index == INDEX_NONE || Index >= Container.NumConstraints()) { continue; }

			// 弹簧在每次位置迭代中完整施加，按迭代数折算；刚度按行程曲线与渐进限位刷新，
			// 阻尼按压缩/回弹方向选择，保持有效刚度/阻尼与适配层模型一致。
			const float Compression = FMath::Max(Wheel.Compression, 0.0f);
			const float EffectiveStiffness = EvaluateSuspensionStiffness(Wheel, Compression);
			const float EffectiveDamping = SelectSuspensionDamping(Wheel, Wheel.CompressionVelocity);
			FPBDSuspensionSettings Settings = Container.GetSettings(Index);
			Settings.SpringStiffness = EffectiveStiffness * IterationScale;
			Settings.SpringDamping = FMath::Max(EffectiveDamping, 0.0f)
				* SolverDeltaTime * IterationScale;
			Container.SetSettings(Index, Settings);

			const FPBDSuspensionResults& Results = Container.GetResults(Index);
			if (Wheel.bInContact && Wheel.bGroundSupportsConstraint
				&& FMath::IsFinite(Results.Length))
			{
				// Results.Length 是相对静止轮心的有符号位移（cm）：压缩为负、伸展为正；
				// 还原为绝对弹簧长度 rest_length + 位移。
				Wheel.ConstraintLength =
					Wheel.RestLength + static_cast<float>(Results.Length) * CentimeterToMeter;
				Wheel.bConstraintLengthValid = true;
				Wheel.ConstraintPushOut = FVector(
					static_cast<float>(Results.NetPushOut.X),
					static_cast<float>(Results.NetPushOut.Y),
					static_cast<float>(Results.NetPushOut.Z)
				);
				Wheel.ConstraintHardStopPushOut = FVector(
					static_cast<float>(Results.HardStopNetPushOut.X),
					static_cast<float>(Results.HardStopNetPushOut.Y),
					static_cast<float>(Results.HardStopNetPushOut.Z)
				);
				Wheel.bConstraintPushOutValid = true;
			}
			else
			{
				// 约束未求解（离地或禁用）：退回射线估计，避免使用陈旧的弹簧长度。
				Wheel.ConstraintLength = 0.0f;
				Wheel.bConstraintLengthValid = false;
				Wheel.ConstraintPushOut = FVector::ZeroVector;
				Wheel.ConstraintHardStopPushOut = FVector::ZeroVector;
				Wheel.bConstraintPushOutValid = false;
			}
		}
	}

	/** 由压缩量与压缩速度得到悬挂法向力；原生约束模式下长度取约束求解值。 */
	void ResolveSuspensionLoad(FCirrovaWheelRuntime& Wheel, float DeltaTime)
	{
		const bool bUseConstraintLength =
			Wheel.bUseSuspensionConstraint
			&& Wheel.bGroundSupportsConstraint
			&& Wheel.bConstraintLengthValid
			&& Wheel.bInContact;
		const float Length = bUseConstraintLength
			                     ? FMath::Clamp(Wheel.ConstraintLength, Wheel.MinLength, Wheel.MaxLength)
			                     : Wheel.RaycastLength;
		Wheel.CurrentLength = Length;

		const float Compression = FMath::Max(Wheel.RestLength - Length, 0.0f);
		float CompressionVelocity = 0.0f;
		Wheel.bCompressionVelocityClamped = false;
		if (Wheel.bSolved && DeltaTime > KINDA_SMALL_NUMBER)
		{
			const float RawCompressionVelocity = (Compression - Wheel.PreviousCompression) / DeltaTime;
			if (bUseConstraintLength)
			{
				// 原生约束：阻尼由求解器承担，保留真实压缩速度（仅数值防护）。
				CompressionVelocity = FMath::Clamp(
					RawCompressionVelocity,
					-MaxNativeCompressionVelocity,
					MaxNativeCompressionVelocity
				);
			}
			else
			{
				// 外力回退：钳制压缩速度以限制落地帧阻尼冲量。
				Wheel.bCompressionVelocityClamped =
					FMath::Abs(RawCompressionVelocity) > MaxCompressionVelocity;
				CompressionVelocity = FMath::Clamp(
					RawCompressionVelocity,
					-MaxCompressionVelocity,
					MaxCompressionVelocity
				);
			}
		}
		Wheel.CompressionVelocity = CompressionVelocity;
		Wheel.bUsingConstraintLength = bUseConstraintLength;
		Wheel.PreviousCompression = Compression;
		Wheel.Compression = Compression;
		Wheel.bSolved = true;

		float Force = 0.0f;
		if (bUseConstraintLength && Wheel.bConstraintPushOutValid && DeltaTime > KINDA_SMALL_NUMBER)
		{
			// NetPushOut 是位置求解累积的 kg·cm 修正量；等价法向力 = 修正量 / dt²，换算为 N 乘以 0.01。
			// 该值包含弹簧、阻尼、行程曲线与硬限位；预载由适配层显式叠加。
			const FVector PushOut = Wheel.ConstraintPushOut + Wheel.ConstraintHardStopPushOut;
			const float NormalPushOut = FVector::DotProduct(PushOut, Wheel.ContactNormal);
			Force = NormalPushOut / (DeltaTime * DeltaTime) * 0.01f + Wheel.SuspensionPreload;
			if (!FMath::IsFinite(Force) || Force < 0.0f) { Force = 0.0f; }
		}
		else if (Wheel.bInContact)
		{
			// 外力回退：与原生约束相同的曲线、渐进限位、分向阻尼与预载。
			const float StiffnessScale = EvaluateSuspensionStiffnessScale(
				Wheel.SuspensionCurve,
				Compression
			);
			const float EffectiveStiffness = Wheel.SuspensionStiffness * StiffnessScale;
			const float EffectiveDamping = SelectSuspensionDamping(Wheel, CompressionVelocity);
			Force = CirrovaEngine::SuspensionNormalForce(
				EffectiveStiffness,
				EffectiveDamping,
				Compression,
				CompressionVelocity
			);
			if (Wheel.BumpStopStiffness > 0.0f && Compression > Wheel.BumpStopStart)
			{
				Force += Wheel.BumpStopStiffness * (Compression - Wheel.BumpStopStart);
			}
			Force += Wheel.SuspensionPreload;
			if (!FMath::IsFinite(Force) || Force < 0.0f) { Force = 0.0f; }
		}

		Wheel.SuspensionForce = Force;
	}

	/** 成对求解防倾杆：两侧均接地时产生等量反向的附加法向力。 */
	void SolveAntiRollBars(FCirrovaVehicleRuntime& Runtime)
	{
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels) { Wheel.AntiRollForce = 0.0f; }

		for (const FCirrovaAntiRollBarRuntime& Bar : Runtime.AntiRollBars)
		{
			if (!Runtime.Wheels.IsValidIndex(Bar.WheelA) || !Runtime.Wheels.IsValidIndex(Bar.WheelB)) { continue; }

			FCirrovaWheelRuntime& WheelA = Runtime.Wheels[Bar.WheelA];
			FCirrovaWheelRuntime& WheelB = Runtime.Wheels[Bar.WheelB];
			if (!WheelA.bInContact || !WheelB.bInContact) { continue; }

			const float Force = CirrovaEngine::AntiRollForce(
				Bar.Stiffness,
				WheelA.Compression,
				WheelB.Compression
			);
			if (!FMath::IsFinite(Force)) { continue; }

			WheelA.AntiRollForce += Force;
			WheelB.AntiRollForce -= Force;
		}
	}

	/** 由悬挂与防倾杆支撑力得到法向载荷与待施加支撑力。 */
	void ResolveWheelSupport(
		const FTransform& ChassisToWorld,
		const FVector& ChassisUp,
		FCirrovaWheelRuntime& Wheel
	)
	{
		if (!Wheel.bInContact)
		{
			Wheel.NormalLoad = 0.0f;
			Wheel.SupportForce = FVector::ZeroVector;
			return;
		}

		FVector Axis = ChassisToWorld.TransformVectorNoScale(Wheel.SuspensionAxis).GetSafeNormal();
		if (Axis.IsNearlyZero()) { Axis = ChassisUp; }

		const float CalculatedSupport = Wheel.SuspensionForce + Wheel.AntiRollForce;
		Wheel.NormalLoad = FMath::Max(
			FVector::DotProduct(Axis * CalculatedSupport, Wheel.ContactNormal),
			0.0f
		);

		// 原生悬挂约束已承担弹簧/阻尼/曲线/渐进限位；预载由适配层沿悬挂轴外部施加。
		const bool bConstraintSupportsLoad =
			Wheel.bUseSuspensionConstraint && Wheel.bGroundSupportsConstraint;
		const float AppliedSuspension = bConstraintSupportsLoad
			? Wheel.SuspensionPreload
			: Wheel.SuspensionForce;
		Wheel.SupportForce = Axis * (AppliedSuspension + Wheel.AntiRollForce);
	}

	/** 外力回退的单轮轮胎冲量解与车轮反作用力矩回注。 */
	void SolveTire(
		FCirrovaVehicleRuntime& Runtime,
		FCirrovaWheelRuntime& Wheel,
		const int32 WheelIndex,
		float SubDeltaTime,
		int32 GroundedWheelCount
	)
	{
		Wheel.TireForces = CirrovaEngine::FTireForces{};
		Wheel.TireFrictionLongitudinal = 0.0f;
		Wheel.TireFrictionLateral = 0.0f;
		Wheel.WheelTorque = 0.0f;
		Wheel.RollingResistance = 0.0f;
		Wheel.FrictionForceLimit = 0.0f;
		Wheel.PendingFrictionForceLimit = 0.0f;
		Wheel.LateralForceLimit = 0.0f;
		Wheel.StaticFrictionForceLimit = 0.0f;
		Wheel.StaticLateralForceLimit = 0.0f;
		Wheel.KineticFrictionForceLimit = 0.0f;
		Wheel.KineticLateralForceLimit = 0.0f;
		Wheel.FrictionUtilization = 0.0f;
		Wheel.SlipRatio = 0.0f;
		Wheel.SurfaceSpeed = Wheel.Omega * Wheel.Radius;
		Wheel.bTireConstraintApplied = false;
		Wheel.bWheelLocked = false;
		Wheel.LongitudinalImpulse = 0.0f;
		Wheel.LateralImpulse = 0.0f;
		Wheel.ImpulseWindow = 0.0f;
		Wheel.ConstraintWheelInverseMass = 0.0f;
		if (!Wheel.bInContact || Wheel.NormalLoad <= 0.0f) { return; }

		const float LongitudinalSpeed = Wheel.ContactLongitudinalSpeed;
		const float LateralSpeed = Wheel.ContactLateralSpeed;
		const float SlipAngle = Wheel.RelaxedSlipAngleRad;
		Wheel.SlipRatio = (Wheel.SurfaceSpeed - LongitudinalSpeed) / FMath::Max(
			FMath::Abs(LongitudinalSpeed),
			SlipReferenceSpeed
		);

		const CirrovaEngine::FTireModel Model = MakeTireModel(Runtime, Wheel);
		const float EffectiveNormalLoad = EffectiveTireNormalLoad(Wheel);
		const float EffectiveInertia = Wheel.EffectiveInertia > 0.0f
			                               ? Wheel.EffectiveInertia
			                               : Runtime.WheelInertia;
		const float RelaxedOmega = Wheel.Radius > KINDA_SMALL_NUMBER
			? Wheel.RelaxedSurfaceSpeed / Wheel.Radius
			: Wheel.Omega;
		CirrovaEngine::FWheelMotion Motion;
		Motion.AngularVelocity = RelaxedOmega;
		Motion.GroundSpeed = LongitudinalSpeed;
		Motion.Radius = Wheel.Radius;
		Motion.Inertia = EffectiveInertia;
		Wheel.TireForces = Model.ImpulseForces(
			Motion,
			SlipAngle,
			LateralSpeed,
			EffectiveNormalLoad,
			SubDeltaTime
		);

		if (!FMath::IsFinite(Wheel.TireForces.Longitudinal)
			|| !FMath::IsFinite(Wheel.TireForces.Lateral)
			|| !FMath::IsFinite(Wheel.TireForces.WheelTorque))
		{
			Wheel.TireForces = CirrovaEngine::FTireForces{};
			return;
		}

		// 遥测：摩擦椭圆界、侧向界与模型滚动阻力；纯函数求值，不参与本步力解。
		const CirrovaEngine::FTireConstraint Constraint = Model.ConstraintForces(
			LongitudinalSpeed,
			SlipAngle,
			LateralSpeed,
			EffectiveNormalLoad
		);
		if (FMath::IsFinite(Constraint.LongitudinalLimit)
			&& FMath::IsFinite(Constraint.LateralLimit)
			&& FMath::IsFinite(Constraint.LateralForce)
			&& FMath::IsFinite(Constraint.RollingForce))
		{
			Wheel.FrictionForceLimit = FMath::Max(Constraint.LongitudinalLimit, 0.0f);
			Wheel.PendingFrictionForceLimit = Wheel.FrictionForceLimit;
			Wheel.LateralForceLimit = FMath::Max(Constraint.LateralLimit, 0.0f);
			Wheel.StaticFrictionForceLimit =
				FMath::Max(Constraint.StaticLongitudinalLimit, 0.0f);
			Wheel.StaticLateralForceLimit = FMath::Max(Constraint.StaticLateralLimit, 0.0f);
			Wheel.KineticFrictionForceLimit = FMath::Max(Constraint.LongitudinalLimit, 0.0f);
			Wheel.KineticLateralForceLimit = FMath::Max(Constraint.LateralLimit, 0.0f);
			Wheel.RollingResistance = Constraint.RollingForce;
		}

		// 阻力侧零过冲：单轮阻力不得超过本步内使整车相对速度归零的分担量。
		const float UnclampedLongitudinal = Wheel.TireForces.Longitudinal;
		const float StopForceShare = Runtime.ChassisMass * FMath::Abs(LongitudinalSpeed) / (
			FMath::Max(SubDeltaTime, KINDA_SMALL_NUMBER)
			* static_cast<float>(FMath::Max(GroundedWheelCount, 1))
		);
		if (Wheel.TireForces.Longitudinal * LongitudinalSpeed < 0.0f
			&& FMath::Abs(Wheel.TireForces.Longitudinal) > StopForceShare)
		{
			Wheel.TireForces.Longitudinal =
				FMath::Sign(Wheel.TireForces.Longitudinal) * StopForceShare;
		}
		// 保持车轮反作用力矩与钳制后的施加力一致。
		Wheel.TireForces.WheelTorque -=
			(Wheel.TireForces.Longitudinal - UnclampedLongitudinal) * Wheel.Radius;

		Wheel.WheelTorque = Wheel.TireForces.WheelTorque;
		Wheel.TireFrictionLongitudinal = Wheel.TireForces.Longitudinal - Wheel.RollingResistance;
		Wheel.TireFrictionLateral = Wheel.TireForces.Lateral;
		const float NormalizedLongitudinal = Wheel.FrictionForceLimit > KINDA_SMALL_NUMBER
			? Wheel.TireFrictionLongitudinal / Wheel.FrictionForceLimit
			: 0.0f;
		const float NormalizedLateral = Wheel.LateralForceLimit > KINDA_SMALL_NUMBER
			? Wheel.TireFrictionLateral / Wheel.LateralForceLimit
			: 0.0f;
		Wheel.FrictionUtilization = FMath::Sqrt(
			FMath::Square(NormalizedLongitudinal)
			+ FMath::Square(NormalizedLateral)
		);

		Wheel.TireForce += Wheel.LongitudinalAxis * Wheel.TireForces.Longitudinal
			+ Wheel.LateralAxis * Wheel.TireForces.Lateral;

		if (Runtime.Graph->Simulator)
		{
			Runtime.Graph->Simulator->WriteTorque(
				Wheel.ShaftPort,
				Wheel.TireForces.WheelTorque + ComputeVectoringTorque(Runtime, Wheel, WheelIndex)
			);
		}
	}

	/** 为当前载具的车轮分配共享容器中的约束槽位。 */
	void BindTireConstraints(
		FCirrovaWheelFrictionConstraints& Container,
		FCirrovaVehicleRuntime& Runtime,
		int32 VehicleId,
		FGeometryParticleHandle* Particle
	)
	{
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			const bool bBoundToOwner = Container.IsBoundToOwner(Wheel.TireConstraintIndex, VehicleId);
			const bool bBoundToParticle = Container.IsBoundToParticle(Wheel.TireConstraintIndex, Particle);
			if (bBoundToOwner && bBoundToParticle) { continue; }
			if (bBoundToOwner) { Container.ReleaseConstraint(Wheel.TireConstraintIndex); }
			Wheel.TireConstraintIndex = Container.AcquireConstraint(Particle, VehicleId);
		}
	}

	/** 读取上一物理帧求解的轮胎冲量，换算为力与轮端反作用力矩。 */
	void ReadTireConstraint(
		FCirrovaWheelFrictionConstraints& Container,
		FCirrovaWheelRuntime& Wheel
	)
	{
		Wheel.TireForces = CirrovaEngine::FTireForces{};
		Wheel.TireFrictionLongitudinal = 0.0f;
		Wheel.TireFrictionLateral = 0.0f;
		Wheel.WheelTorque = 0.0f;
		Wheel.FrictionForceLimit = Wheel.PendingFrictionForceLimit;
		Wheel.FrictionUtilization = 0.0f;
		Wheel.LongitudinalImpulse = 0.0f;
		Wheel.LateralImpulse = 0.0f;
		Wheel.ImpulseWindow = 0.0f;
		Wheel.ConstraintWheelInverseMass = 0.0f;
		Wheel.bWheelLocked = false;
		if (Wheel.TireConstraintIndex == INDEX_NONE) { return; }

		Wheel.ConstraintWheelInverseMass = Container.IsConstraintEnabled(Wheel.TireConstraintIndex)
			? Container.GetWheelInverseMass(Wheel.TireConstraintIndex)
			: 0.0f;
		Wheel.bWheelLocked = Container.IsWheelLocked(Wheel.TireConstraintIndex);

		const FCirrovaWheelFrictionResults Results =
			Container.ConsumeFrameResults(Wheel.TireConstraintIndex);
		if (Results.FrameDeltaTime <= KINDA_SMALL_NUMBER) { return; }

		// 冲量 kg·cm/s → N·s（÷100）。
		Wheel.LongitudinalImpulse = Results.LongitudinalImpulse * CentimeterToMeter;
		Wheel.LateralImpulse = Results.LateralImpulse * CentimeterToMeter;
		Wheel.ImpulseWindow = Results.FrameDeltaTime;

		const float LongitudinalForce =
			Results.LongitudinalImpulse / Results.FrameDeltaTime / MeterToCentimeter;
		const float LateralForce =
			Results.LateralImpulse / Results.FrameDeltaTime / MeterToCentimeter;
		if (!FMath::IsFinite(LongitudinalForce) || !FMath::IsFinite(LateralForce)) { return; }

		// 轮端净角冲量（kg·cm²/s）→ 力矩 N·m：×10⁻⁴ / dt。
		// 含轮胎反作用与制动角冲量；一维域仅由该净力矩推进轮速。
		const float WheelTorque = Results.WheelAngularImpulse
			* 0.0001f / Results.FrameDeltaTime;
		if (!FMath::IsFinite(WheelTorque)) { return; }

		Wheel.TireForces.Longitudinal = LongitudinalForce;
		Wheel.TireForces.Lateral = LateralForce;
		Wheel.TireForces.WheelTorque = WheelTorque;

		Wheel.TireFrictionLongitudinal = LongitudinalForce;
		Wheel.TireFrictionLateral = LateralForce;
		Wheel.WheelTorque = WheelTorque;
		const float NormalizedLongitudinal = Wheel.FrictionForceLimit > KINDA_SMALL_NUMBER
			? LongitudinalForce / Wheel.FrictionForceLimit
			: 0.0f;
		const float NormalizedLateral = Wheel.LateralForceLimit > KINDA_SMALL_NUMBER
			? LateralForce / Wheel.LateralForceLimit
			: 0.0f;
		Wheel.FrictionUtilization = FMath::Sqrt(
			FMath::Square(NormalizedLongitudinal)
			+ FMath::Square(NormalizedLateral)
		);
	}

	/** 写入本物理步的轮胎约束输入；滚动阻力作为外部力累积。 */
	void WriteTireConstraint(
		FCirrovaWheelFrictionConstraints& Container,
		const FCirrovaVehicleRuntime& Runtime,
		FCirrovaWheelRuntime& Wheel,
		const float DeltaTime
	)
	{
		FCirrovaWheelFrictionSettings Settings;
		Wheel.RollingResistance = 0.0f;
		Wheel.TireForce = FVector::ZeroVector;
		Wheel.SurfaceSpeed = Wheel.Omega * Wheel.Radius;
		Wheel.SlipRatio = 0.0f;
		Wheel.bTireConstraintApplied = false;
		Wheel.PendingFrictionForceLimit = 0.0f;
		Wheel.LateralForceLimit = 0.0f;
		Wheel.StaticFrictionForceLimit = 0.0f;
		Wheel.StaticLateralForceLimit = 0.0f;
		Wheel.KineticFrictionForceLimit = 0.0f;
		Wheel.KineticLateralForceLimit = 0.0f;

		// 逐轮制动容量已在 ComputeBrakeSignals 中按脚刹/手刹取较大值（N·m）。
		const float BrakeTorqueCapacity = Wheel.BrakeTorqueCapacity;

		if (Wheel.bInContact && Wheel.NormalLoad > 0.0f
			&& Wheel.TireConstraintIndex != INDEX_NONE
			&& IsFiniteVector(Wheel.ContactPoint)
			&& IsFiniteVector(Wheel.LongitudinalAxis)
			&& IsFiniteVector(Wheel.LateralAxis)
			&& IsFiniteVector(Wheel.GroundVelocity))
		{
			const float LongitudinalSpeed = Wheel.ContactLongitudinalSpeed;
			const float LateralSpeed = Wheel.ContactLateralSpeed;
			const float SlipAngle = Wheel.RelaxedSlipAngleRad;
			Wheel.SlipRatio = (Wheel.SurfaceSpeed - LongitudinalSpeed) / FMath::Max(
				FMath::Abs(LongitudinalSpeed),
				SlipReferenceSpeed
			);

			const CirrovaEngine::FTireModel Model = MakeTireModel(Runtime, Wheel);
			const float EffectiveNormalLoad = EffectiveTireNormalLoad(Wheel);
			const float EffectiveInertia = Wheel.EffectiveInertia > KINDA_SMALL_NUMBER
				? Wheel.EffectiveInertia
				: Runtime.WheelInertia;
			const float RelaxedOmega = Wheel.Radius > KINDA_SMALL_NUMBER
				? Wheel.RelaxedSurfaceSpeed / Wheel.Radius
				: Wheel.Omega;
			CirrovaEngine::FWheelMotion Motion;
			Motion.AngularVelocity = RelaxedOmega;
			Motion.GroundSpeed = LongitudinalSpeed;
			Motion.Radius = Wheel.Radius;
			Motion.Inertia = EffectiveInertia;
			const CirrovaEngine::FTireConstraint Constraint = DeltaTime > KINDA_SMALL_NUMBER
				? Model.ConstraintForcesWithMotion(
					Motion,
					SlipAngle,
					LateralSpeed,
					EffectiveNormalLoad,
					DeltaTime
				)
				: Model.ConstraintForces(
					LongitudinalSpeed,
					SlipAngle,
					LateralSpeed,
					EffectiveNormalLoad
				);

			const float WheelRelaxedSurfaceSpeed = Wheel.RelaxedSurfaceSpeed * MeterToCentimeter;
			const bool bValid = FMath::IsFinite(Constraint.LongitudinalLimit)
				&& FMath::IsFinite(Constraint.LateralLimit)
				&& FMath::IsFinite(Constraint.StaticLongitudinalLimit)
				&& FMath::IsFinite(Constraint.StaticLateralLimit)
				&& FMath::IsFinite(Constraint.LateralForce)
				&& FMath::IsFinite(Constraint.RollingForce)
				&& FMath::IsFinite(WheelRelaxedSurfaceSpeed)
				&& (Constraint.LongitudinalLimit > 0.0f || Constraint.LateralLimit > 0.0f);

			if (bValid)
			{
				// 低速静摩擦：静止附近提高附着，进入滑移后平滑回到动摩擦。
				const float StictionWeight = ComputeStictionWeight(Wheel);
				const float EffectiveLongitudinalLimit = EffectiveFrictionLimit(
					Constraint.LongitudinalLimit,
					Constraint.StaticLongitudinalLimit,
					StictionWeight
				);
				const float EffectiveLateralLimit = EffectiveFrictionLimit(
					Constraint.LateralLimit,
					Constraint.StaticLateralLimit,
					StictionWeight
				);

				Settings.bEnabled = true;
				Settings.ContactPoint = ToChaosVector(Wheel.ContactPoint);
				if (IsFiniteVector(Wheel.ForceApplicationPoint))
				{
					Settings.ForceApplicationPoint = ToChaosVector(Wheel.ForceApplicationPoint);
					Settings.bHasForceApplicationPoint = true;
				}
				Settings.LongitudinalAxis = ToChaosVector(Wheel.LongitudinalAxis);
				Settings.LateralAxis = ToChaosVector(Wheel.LateralAxis);
				Settings.GroundVelocity = ToChaosVector(Wheel.GroundVelocity);
				Settings.RelaxedWheelSurfaceSpeed = WheelRelaxedSurfaceSpeed;
				Settings.WheelAngularVelocity = FMath::IsFinite(Wheel.Omega) ? Wheel.Omega : 0.0f;
				Settings.WheelRadiusCm = Wheel.Radius * MeterToCentimeter;
				const float ConstraintInertia = Wheel.EffectiveInertia > KINDA_SMALL_NUMBER
					? Wheel.EffectiveInertia
					: Runtime.WheelInertia;
				Settings.WheelInertiaKgCm2 = FMath::Max(ConstraintInertia, 0.0f)
					* MeterToCentimeter * MeterToCentimeter;
				// 制动扭矩容量作为轮端 DOF 的速度约束行界进入求解器；锁止由制动行与
				// 轮胎行的容量竞争涌现，不再预先判定。
				Settings.BrakeTorqueCapacity = FMath::Max(BrakeTorqueCapacity, 0.0f);
				Settings.LongitudinalForceLimit = EffectiveLongitudinalLimit * MeterToCentimeter;
				Settings.LateralForceLimit = EffectiveLateralLimit * MeterToCentimeter;

				Wheel.PendingFrictionForceLimit = EffectiveLongitudinalLimit;
				Wheel.LateralForceLimit = EffectiveLateralLimit;
				Wheel.StaticFrictionForceLimit = FMath::Max(Constraint.StaticLongitudinalLimit, 0.0f);
				Wheel.StaticLateralForceLimit = FMath::Max(Constraint.StaticLateralLimit, 0.0f);
				Wheel.KineticFrictionForceLimit = FMath::Max(Constraint.LongitudinalLimit, 0.0f);
				Wheel.KineticLateralForceLimit = FMath::Max(Constraint.LateralLimit, 0.0f);
				Wheel.RollingResistance = Constraint.RollingForce;
				Wheel.TireForce = Wheel.LongitudinalAxis * Wheel.RollingResistance;
				Wheel.bTireConstraintApplied = true;
			}
		}

		Container.SetSettings(Wheel.TireConstraintIndex, Settings);
	}

	/** 仅在有效粒子的步边界接纳新计划。延迟或被拒的快照不能覆盖当前图的电平。 */
	void ApplyModulePlan(const FCirrovaVehicleAsyncInput& Input, FCirrovaVehicleRuntime& Runtime)
	{
		const auto& Candidate = Input.ModulePlan;
		if (!Candidate || Candidate->Revision < Runtime.Graph->Revision) { return; }

		if (Candidate->Revision > Runtime.Graph->Revision)
		{
			if (!Candidate->Simulator || !Runtime.Graph->Simulator) { return; }
			const CirrovaContainer::EInheritResult Status = Candidate->Simulator->InheritPayloads(*Runtime.Graph->Simulator);
			if (Status != CirrovaContainer::EInheritResult::Ok)
			{
				if (!Runtime.bReportedInheritFailure)
				{
					Runtime.bReportedInheritFailure = true;
					UE_LOG(LogCirrova, Warning,
						TEXT("载具 %d：模块图 %llu 无法继承修订 %llu 的载荷（容器状态 %d），继续使用旧图。"),
						Input.VehicleId, Candidate->Revision, Runtime.Graph->Revision, static_cast<int32>(Status));
				}
				return;
			}
			Runtime.Graph = Candidate;
			Runtime.bReportedInheritFailure = false;
			Runtime.AppliedRevision = Candidate->Revision;
			Runtime.CommandBuffer.Reserve(Candidate->Effectors.Num());
			Runtime.AppliedTriggerLevels.Reset();
		}

		const FCirrovaModulePlan& Graph = *Runtime.Graph;
		if (Runtime.AppliedRevision < Graph.Revision) { Runtime.AppliedRevision = Graph.Revision; }
		if (Input.TriggerLevels.Num() != Graph.TriggerSourcePorts.Num()) { return; }
		Runtime.AppliedTriggerLevels = Input.TriggerLevels;
	}

	/** 轴扭矩按累加语义注入：先清零本步载荷再叠加总和，避免停发后残留。 */
	void ApplyEffectorShaftTorques(const FCirrovaModulePlan& Graph, const FCirrovaCommandBuffer& Commands)
	{
		if (!Graph.Simulator) { return; }
		const TArray<FCirrovaShaftTorqueCommand>& ShaftTorques = Commands.GetShaftTorques();
		for (const FCirrovaBoundEffector& Binding : Graph.Effectors)
		{
			if (!Binding.bShaftConnected || !Binding.ShaftPort.IsValid()) { continue; }
			float TotalTorque = 0.0f;
			for (const FCirrovaShaftTorqueCommand& Command : ShaftTorques)
			{
				if (Command.SourceModule == Binding.ConfigIndex && FMath::IsFinite(Command.TorqueNm))
				{
					TotalTorque += Command.TorqueNm;
				}
			}
			if (!FMath::IsFinite(TotalTorque)) { TotalTorque = 0.0f; }
			Graph.Simulator->WriteTorque(Binding.ShaftPort, 0.0f);
			if (!FMath::IsNearlyZero(TotalTorque))
			{
				Graph.Simulator->AddTorque(Binding.ShaftPort, TotalTorque);
			}
		}
	}

	/** 填充模块上下文公共字段（GT 输入/车辆状态/环境）。 */
	void FillModuleContextBase(
		const FCirrovaVehicleAsyncInput& Input,
		const FCirrovaVehicleRuntime& Runtime,
		const FPBDRigidParticleHandle& Particle,
		const float DeltaTime,
		const float EngineRPM,
		const float ForwardSpeedMps,
		FCirrovaModuleContext& Out
	)
	{
		Out = FCirrovaModuleContext{};
		Out.DeltaTime = DeltaTime;
		Out.VehicleId = Input.VehicleId;
		Out.ChassisToWorld = FTransform(FQuat(Particle.GetR()), FVector(Particle.GetX()));
		Out.CenterOfMassWorld = Out.ChassisToWorld.TransformPosition(FVector(Particle.CenterOfMass()));
		Out.LinearVelocityCm = FVector(Particle.GetV());
		Out.AngularVelocityRad = FVector(Particle.GetW());
		Out.LocalLinearVelocityCm =
			Out.ChassisToWorld.InverseTransformVectorNoScale(Out.LinearVelocityCm);
		Out.LocalAngularVelocityRad =
			Out.ChassisToWorld.InverseTransformVectorNoScale(Out.AngularVelocityRad);
		Out.WorldLocation = Out.ChassisToWorld.GetLocation();
		Out.AltitudeM = Out.WorldLocation.Z * CentimeterToMeter;
		Out.AirDensityKgM3 = FMath::IsFinite(Input.AirDensityKgM3) && Input.AirDensityKgM3 > 0.0f
			? Input.AirDensityKgM3
			: Runtime.AeroAirDensity;
		Out.GravityMps2 = Input.GravityMps2;
		Out.bIsResimulating = Input.bResimulating;
		Out.Throttle = Runtime.LastThrottleInput;
		Out.Steering = Runtime.LastSteeringInput;
		Out.Brake = FMath::IsFinite(Input.Brake) ? FMath::Clamp(Input.Brake, 0.0f, 1.0f) : 0.0f;
		Out.Handbrake = FMath::IsFinite(Input.Handbrake)
			? FMath::Clamp(Input.Handbrake, 0.0f, 1.0f)
			: 0.0f;
		Out.Clutch = FMath::IsFinite(Input.Clutch) ? FMath::Clamp(Input.Clutch, 0.0f, 1.0f) : 0.0f;
		Out.Boost = FMath::IsFinite(Input.Boost) ? FMath::Clamp(Input.Boost, 0.0f, 1.0f) : 0.0f;
		Out.Pitch = FMath::IsFinite(Input.Pitch) ? FMath::Clamp(Input.Pitch, -1.0f, 1.0f) : 0.0f;
		Out.Roll = FMath::IsFinite(Input.Roll) ? FMath::Clamp(Input.Roll, -1.0f, 1.0f) : 0.0f;
		Out.Yaw = FMath::IsFinite(Input.Yaw) ? FMath::Clamp(Input.Yaw, -1.0f, 1.0f) : 0.0f;
		Out.Gear = Input.Gear;
		Out.CurrentGear = Runtime.DrivetrainOutput.CurrentGear;
		Out.EngineRPM = EngineRPM;
		Out.VehicleSpeedMps = ForwardSpeedMps;
		Out.bReverseRequest = Input.bReverseRequest;
		Out.bEngineEnabled = Input.bEngineEnabled;
		Out.bChangeUpPressed = Runtime.bPendingChangeUp;
		Out.bChangeDownPressed = Runtime.bPendingChangeDown;
		Out.bNeutralReset = Runtime.bPendingNeutralReset;
	}

	/** 写入源电平、同步图，再用各执行器自己的输入端口求值。失效计划不复用上一帧命令。 */
	void PrepareEffectors(
		const FCirrovaVehicleAsyncInput& Input,
		FCirrovaVehicleRuntime& Runtime,
		const FPBDRigidParticleHandle& Particle,
		const float DeltaTime,
		const float ForwardSpeedMps
	)
	{
		Runtime.ModuleOutputs.Reset();
		const FCirrovaModulePlan& Graph = *Runtime.Graph;
		Runtime.CommandBuffer.Reset();
		if (!Graph.Simulator) { return; }
		if (Graph.Effectors.IsEmpty() || Runtime.AppliedTriggerLevels.Num() != Graph.TriggerSourcePorts.Num()) { return; }
		for (int32 Channel = 0; Channel < Runtime.AppliedTriggerLevels.Num(); ++Channel)
		{
			const float RawLevel = Runtime.AppliedTriggerLevels[Channel];
			const float Level = FMath::IsFinite(RawLevel) ? FMath::Clamp(RawLevel, 0.0f, 1.0f) : 0.0f;
			if (!Graph.Simulator->WriteSignal(Graph.TriggerSourcePorts[Channel], Level)) { return; }
		}
		if (!Graph.Simulator->SyncSignals()) { return; }

		float EngineOmega = 0.0f;
		if (Runtime.EngineShaftPort.IsValid())
		{
			Runtime.Graph->Simulator->ReadOmega(Runtime.EngineShaftPort, EngineOmega);
		}
		const float EngineRPM = FMath::IsFinite(EngineOmega)
			? FMath::Abs(EngineOmega) * 60.0f / static_cast<float>(2.0 * PI)
			: 0.0f;
		FCirrovaModuleContext BaseContext;
		FillModuleContextBase(Input, Runtime, Particle, DeltaTime, EngineRPM, ForwardSpeedMps, BaseContext);
		for (const FCirrovaBoundEffector& Binding : Graph.Effectors)
		{
			FCirrovaModuleContext Context = BaseContext;
			float Signal = 0.0f;
			if (Binding.bTriggerConnected &&
				!Graph.Simulator->ReadSignal(Binding.TriggerPort, Signal)) { continue; }
			if (!FMath::IsFinite(Signal)) { Signal = 0.0f; }
			Context.ModuleIndex = Binding.ConfigIndex;
			Context.ResolvedModeId = Binding.ResolvedModeId;
			Context.TriggerLevel = FMath::Clamp(Signal, 0.0f, 1.0f);
			Context.bTriggered = Context.TriggerLevel > 0.5f;
			Context.bShaftConnected = false;
			Context.ShaftOmegaRad = 0.0f;
			if (Binding.bShaftConnected && Binding.ShaftPort.IsValid())
			{
				float Omega = 0.0f;
				if (Graph.Simulator->ReadOmega(Binding.ShaftPort, Omega) && FMath::IsFinite(Omega))
				{
					Context.bShaftConnected = true;
					Context.ShaftOmegaRad = Omega;
				}
			}
			Binding.Executor->PreSolve(Context, Runtime.CommandBuffer);

			FCirrovaModuleOutput ModuleOutput;
			ModuleOutput.StableId = Binding.StableId;
			ModuleOutput.ConfigIndex = Binding.ConfigIndex;
			ModuleOutput.TypeId = Binding.TypeId;
			ModuleOutput.bTriggered = Context.bTriggered;
			ModuleOutput.TriggerLevel = Context.TriggerLevel;
			Binding.Executor->GetAnimationState(ModuleOutput.AnimationState);
#if !UE_BUILD_SHIPPING
			ModuleOutput.DebugString = Binding.Executor->GetDebugString();
#endif
			Runtime.ModuleOutputs.Add(MoveTemp(ModuleOutput));
		}
		Runtime.ModuleOutputs.Sort(
			[](const FCirrovaModuleOutput& A, const FCirrovaModuleOutput& B)
			{
				return A.ConfigIndex < B.ConfigIndex;
			}
		);
	}

	float CleanRange(const float Value, const float Min, const float Max)
	{
		return FMath::IsFinite(Value) ? FMath::Clamp(Value, Min, Max) : 0.0f;
	}

	/** 逐轮转向目标与状态积分（统一旧兼容与逐轮状态模式）。 */
	void UpdateWheelSteering(
		FCirrovaVehicleRuntime& Runtime,
		const FVector& LinearVelocity,
		const FTransform& ChassisToWorld,
		const float DeltaTime
	)
	{
		float RearX = 0.0f;
		float FrontX = 0.0f;
		bool bHasWheels = false;
		for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			const float X = Wheel.MountLocation.X;
			if (!bHasWheels) { RearX = FrontX = X; bHasWheels = true; }
			RearX = FMath::Min(RearX, X);
			FrontX = FMath::Max(FrontX, X);
		}
		const float DefaultWheelBase = FMath::Max(FrontX - RearX, 0.0f);
		const FVector ChassisForward = ChassisToWorld.GetUnitAxis(EAxis::X);
		const float ForwardSpeedMps = FMath::Abs(
			FVector::DotProduct(LinearVelocity * CentimeterToMeter, ChassisForward)
		);
		const float ForwardSpeedKmh = ForwardSpeedMps * 3.6f;

		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			if (!Wheel.bSteerable)
			{
				Wheel.SteeringAngleRad = 0.0f;
				Wheel.SteeringTargetRad = 0.0f;
				continue;
			}

			const float WheelSpeedKmh = Wheel.bInContact
				? FMath::Abs(Wheel.ContactLongitudinalSpeed) * 3.6f
				: ForwardSpeedKmh;
			const float WheelBaseCm = Wheel.SteeringWheelBaseCm > 0.0f
				? Wheel.SteeringWheelBaseCm
				: DefaultWheelBase;
			float Reference = 0.0f;
			if (Runtime.bUsePerWheelSteeringState)
			{
				Reference = CirrovaEngine::ComputeReferenceSteeringRad(
					Runtime.LastSteeringInput,
					Runtime.MaxSteeringAngle,
					WheelSpeedKmh,
					Runtime.SpeedSteeringCurve
				);

				// 车速敏感转向限幅：用轮胎模型同一侧向附着系数估计可用侧向加速度，
				// 按运动学 a_y = v²·tan(δ)/L 把参考转角约束在可达范围内，
				// 避免高速下前轮指令角远超附着能力（饱和后偏航率受 μg/v 限制而与轮角脱节）。
				const float Gravity = FMath::Max(Runtime.InputGravityMps2.Size(), 0.01f);
				// 保留附着预算：目标侧向加速度低于轮胎极限，避免载荷转移/纵向力占用导致前轮直接饱和。
				constexpr float LateralGripBudget = 0.85f;
				const float MaxLateralAcceleration = ComputeLateralFrictionCoefficient(Runtime, Wheel)
					* Gravity * LateralGripBudget;
				Reference = CirrovaEngine::LimitSteeringByLateralAcceleration(
					Reference,
					Runtime.MaxSteeringAngle,
					ForwardSpeedMps,
					WheelBaseCm * CentimeterToMeter,
					MaxLateralAcceleration
				);
			}
			else
			{
				// 旧兼容模式：使用旧参考角限速后的全局参考角。
				Reference = Runtime.SteeringAngleRad;
			}

			CirrovaEngine::FCirrovaSteeringGeometryInput Geometry;
			Geometry.Type = Wheel.SteeringType;
			Geometry.ReferenceAngleRad = Reference;
			Geometry.MaxWheelAngleRad = Wheel.SteeringMaxAngleRad > 0.0f
				? Wheel.SteeringMaxAngleRad
				: Runtime.MaxSteeringAngle;
			Geometry.AngleRatio = Wheel.SteeringAngleRatio > 0.0f
				? Wheel.SteeringAngleRatio
				: Runtime.SteeringAngleRatio;
			Geometry.WheelMountYCm = Wheel.MountLocation.Y;
			Geometry.WheelMountXCm = Wheel.MountLocation.X;
			Geometry.RearAxleXCm = RearX;
			Geometry.WheelBaseCm = WheelBaseCm;
			Geometry.TrackWidthCm = Wheel.SteeringTrackWidthCm;

			const float Target = CirrovaEngine::ComputeWheelSteeringTargetRad(Geometry);
			Wheel.SteeringTargetRad = FMath::IsFinite(Target) ? Target : 0.0f;
			if (Runtime.bUsePerWheelSteeringState)
			{
				Wheel.SteeringAngleRad = CirrovaEngine::StepSteeringAngleRad(
					Wheel.SteeringAngleRad,
					Wheel.SteeringTargetRad,
					Wheel.SteeringRiseRateRad,
					Wheel.SteeringFallRateRad,
					Wheel.SelfAligningGainDegPerNs,
					FMath::Abs(Wheel.TireFrictionLateral),
					DeltaTime,
					Geometry.MaxWheelAngleRad
				);
			}
			else
			{
				Wheel.SteeringAngleRad = FMath::Clamp(
					Wheel.SteeringTargetRad,
					-Geometry.MaxWheelAngleRad,
					Geometry.MaxWheelAngleRad
				);
			}
		}
	}

	// 网络状态记录类型名（与网络数据记录 TypeHash 对应）。
	constexpr const TCHAR* NetTypeRotational = TEXT("Cirrova.RotationalPort");
	constexpr const TCHAR* NetTypeGearbox = TEXT("Cirrova.Gearbox");
	constexpr const TCHAR* NetTypeClutch = TEXT("Cirrova.Clutch");
	constexpr const TCHAR* NetTypeTCS = TEXT("Cirrova.TCS");
	constexpr const TCHAR* NetTypePrimeMover = TEXT("Cirrova.PrimeMover");
	constexpr const TCHAR* NetTypeWheel = TEXT("Cirrova.WheelRuntime");
	constexpr const TCHAR* NetTypePulses = TEXT("Cirrova.Pulses");
	constexpr const TCHAR* NetTypeEventBaseline = TEXT("Cirrova.EventBaseline");
	constexpr const TCHAR* NetTypeModule = TEXT("Cirrova.ModuleState");

	uint32 MixLayoutHash(uint32 Hash, const FString& Key, const TCHAR* TypeName)
	{
		Hash = (Hash ^ CirrovaNetworkStableKeyHash(Key)) * 16777619u;
		Hash = (Hash ^ CirrovaNetworkTypeHash(TypeName)) * 16777619u;
		return Hash;
	}

	uint32 ComputeVehicleLayoutHash(const FCirrovaVehicleRuntime& Runtime)
	{
		uint32 Hash = 2166136261u;
		for (const FCirrovaRotationStatePort& Binding : Runtime.RotationStatePorts)
		{
			Hash = MixLayoutHash(Hash, Binding.StableKey, NetTypeRotational);
		}
		Hash = MixLayoutHash(Hash, TEXT("Gearbox.Main"), NetTypeGearbox);
		Hash = MixLayoutHash(Hash, TEXT("Clutch.Main"), NetTypeClutch);
		Hash = MixLayoutHash(Hash, TEXT("TCS.Main"), NetTypeTCS);
		Hash = MixLayoutHash(Hash, TEXT("PrimeMover.Main"), NetTypePrimeMover);
		Hash = MixLayoutHash(Hash, TEXT("Runtime.Pulses"), NetTypePulses);
		Hash = MixLayoutHash(Hash, TEXT("Runtime.EventBaseline"), NetTypeEventBaseline);
		for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			Hash = MixLayoutHash(
				Hash,
				FString::Printf(TEXT("Wheel.%d.Runtime"), Wheel.StableId),
				NetTypeWheel
			);
		}
		if (Runtime.Graph.IsValid())
		{
			for (const FCirrovaBoundEffector& Effector : Runtime.Graph->Effectors)
			{
				if (Effector.Executor.IsValid() && Effector.Executor->IsStatePersistent())
				{
					Hash = MixLayoutHash(
						Hash,
						FString::Printf(TEXT("Module.%lld"), Effector.StableId),
						NetTypeModule
					);
				}
			}
		}
		return Hash;
	}

	void AppendNetworkRecord(
		FCirrovaNetworkState& State,
		const FString& Key,
		const TCHAR* TypeName,
		TConstArrayView<float> Values
	)
	{
		CirrovaSetNetworkStateRecord(
			State,
			CirrovaMakeNetworkStateRecord(Key, TypeName, FCirrovaNetworkLimits::StateRecordVersion, Values)
		);
	}

	/** 从当前运行态构建自描述状态记录（PT，任意线程可调用）。 */
	void BuildVehicleNetworkState(const FCirrovaVehicleRuntime& Runtime, FCirrovaNetworkState& OutState)
	{
		OutState.ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
		OutState.LayoutHash = Runtime.NetworkLayoutHash;
		OutState.Records.Reset();
		if (!Runtime.Graph.IsValid() || !Runtime.Graph->Simulator)
		{
			OutState.LayoutHash = 0;
			return;
		}

		const CirrovaContainer::FSimulator& Simulator = *Runtime.Graph->Simulator;
		for (const FCirrovaRotationStatePort& Binding : Runtime.RotationStatePorts)
		{
			if (!Binding.Port.IsValid()) { continue; }
			float Omega = 0.0f;
			if (!Simulator.ReadOmega(Binding.Port, Omega) || !FMath::IsFinite(Omega)) { continue; }
			AppendNetworkRecord(OutState, Binding.StableKey, NetTypeRotational, MakeArrayView(&Omega, 1));
		}

		{
			float Values[9] = {};
			const FCirrovaDrivetrainOutput& Drivetrain = Runtime.DrivetrainOutput;
			Values[0] = static_cast<float>(Drivetrain.CurrentGear);
			Values[1] = static_cast<float>(Drivetrain.TargetGear);
			Values[2] = Drivetrain.ShiftTimer;
			Values[3] = static_cast<float>(Drivetrain.ShiftFromGear);
			Values[4] = Drivetrain.HysteresisTimer;
			Values[5] = static_cast<float>(Drivetrain.LastEngagedGear);
			Values[6] = Drivetrain.bHasGearShiftBaseline ? 1.0f : 0.0f;
			Values[7] = Drivetrain.bNeutralRequested ? 1.0f : 0.0f;
			Values[8] = Drivetrain.bAutoShiftArmed ? 1.0f : 0.0f;
			AppendNetworkRecord(OutState, TEXT("Gearbox.Main"), NetTypeGearbox, MakeArrayView(Values, 9));
		}
		{
			const float Values[2] = { Runtime.DrivetrainOutput.ClutchEngagement, Runtime.LastClutchSlip };
			AppendNetworkRecord(OutState, TEXT("Clutch.Main"), NetTypeClutch, MakeArrayView(Values, 2));
		}
		{
			const float Values[1] = { Runtime.TCSModulation };
			AppendNetworkRecord(OutState, TEXT("TCS.Main"), NetTypeTCS, MakeArrayView(Values, 1));
		}
		{
			const float Values[5] = {
				Runtime.bLastEngineEnabled ? 1.0f : 0.0f,
				Runtime.bLastCreepActive ? 1.0f : 0.0f,
				Runtime.bLastOverRev ? 1.0f : 0.0f,
				Runtime.LastEngineNetTorque,
				Runtime.bLastTorqueRateLimited ? 1.0f : 0.0f
			};
			AppendNetworkRecord(OutState, TEXT("PrimeMover.Main"), NetTypePrimeMover, MakeArrayView(Values, 5));
		}
		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			const FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			const float Abs = Runtime.ABSModulation.IsValidIndex(Index) ? Runtime.ABSModulation[Index] : 1.0f;
			const float Values[5] = {
				Wheel.WheelAngleRad,
				Wheel.SteeringAngleRad,
				Wheel.SteeringTargetRad,
				Abs,
				Wheel.bAutoHandbrakeActive ? 1.0f : 0.0f
			};
			AppendNetworkRecord(
				OutState,
				FString::Printf(TEXT("Wheel.%d.Runtime"), Wheel.StableId),
				NetTypeWheel,
				MakeArrayView(Values, 5)
			);
		}
		{
			const float Values[3] = {
				Runtime.bPendingChangeUp ? 1.0f : 0.0f,
				Runtime.bPendingChangeDown ? 1.0f : 0.0f,
				Runtime.bPendingNeutralReset ? 1.0f : 0.0f
			};
			AppendNetworkRecord(OutState, TEXT("Runtime.Pulses"), NetTypePulses, MakeArrayView(Values, 3));
		}
		if (Runtime.Wheels.Num() > 0 && Runtime.Wheels.Num() <= static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit))
		{
			float Values[FCirrovaNetworkLimits::MaxValuesPerUnit] = {};
			for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
			{
				const FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
				const int32 Mask = (Wheel.bInContact ? 1 : 0)
					| (Wheel.bWheelSlip ? 2 : 0)
					| (Wheel.bWheelLocked ? 4 : 0)
					| (Wheel.bSuspensionBottomedOut ? 8 : 0);
				Values[Index] = static_cast<float>(Mask);
			}
			AppendNetworkRecord(
				OutState,
				TEXT("Runtime.EventBaseline"),
				NetTypeEventBaseline,
				MakeArrayView(Values, Runtime.Wheels.Num())
			);
		}
		for (const FCirrovaBoundEffector& Effector : Runtime.Graph->Effectors)
		{
			if (!Effector.Executor.IsValid() || !Effector.Executor->IsStatePersistent()) { continue; }
			float Values[FCirrovaNetworkLimits::MaxValuesPerUnit] = {};
			const int32 Count = Effector.Executor->SavePersistentState(
				Values,
				static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit)
			);
			if (Count <= 0) { continue; }
			const int32 ClampedCount = FMath::Min(Count, static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit));
			AppendNetworkRecord(
				OutState,
				FString::Printf(TEXT("Module.%lld"), Effector.StableId),
				NetTypeModule,
				MakeArrayView(Values, ClampedCount)
			);
		}
	}

	const FCirrovaNetworkStateRecord* FindNetworkRecord(
		const FCirrovaNetworkState& State,
		const uint32 KeyHash
	)
	{
		for (const FCirrovaNetworkStateRecord& Record : State.Records)
		{
			if (Record.KeyHash == KeyHash) { return &Record; }
		}
		return nullptr;
	}

	/**
	 * 将状态记录应用到运行态。
	 * 未知键/类型哈希/记录版本不符的记录跳过；已识别记录的字段数与非有限检查失败时整包失败且不写入。
	 */
	bool ApplyVehicleNetworkState(
		FCirrovaVehicleRuntime& Runtime,
		const FCirrovaNetworkState& State,
		int32& InOutUnknownRecordCount
	)
	{
		if (State.ProtocolVersion != FCirrovaNetworkLimits::ProtocolVersion) { return false; }
		if (!Runtime.Graph.IsValid() || !Runtime.Graph->Simulator) { return false; }

		auto ValidateKnown = [&State](
			const uint32 KeyHash,
			const TCHAR* TypeName,
			const int32 MinFields,
			const int32 MaxFields,
			const FCirrovaNetworkStateRecord*& OutRecord,
			bool& bOutOk
		) -> bool
		{
			OutRecord = nullptr;
			const FCirrovaNetworkStateRecord* Record = FindNetworkRecord(State, KeyHash);
			if (!Record) { return false; }
			if (Record->TypeHash != CirrovaNetworkTypeHash(TypeName)
				|| Record->Version != FCirrovaNetworkLimits::StateRecordVersion)
			{
				return false;
			}
			if (Record->FieldCount < MinFields || Record->FieldCount > MaxFields
				|| Record->FieldCount > FCirrovaNetworkLimits::MaxValuesPerUnit)
			{
				bOutOk = false;
				return true;
			}
			for (int32 Index = 0; Index < Record->FieldCount; ++Index)
			{
				if (!FMath::IsFinite(Record->Values[Index]))
				{
					bOutOk = false;
					return true;
				}
			}
			OutRecord = Record;
			return true;
		};

		bool bOk = true;
		const auto FindFixed = [&](const TCHAR* Key, const TCHAR* TypeName, const int32 MinFields, const int32 MaxFields, const FCirrovaNetworkStateRecord*& OutRecord)
		{
			return ValidateKnown(CirrovaNetworkStableKeyHash(Key), TypeName, MinFields, MaxFields, OutRecord, bOk);
		};

		const FCirrovaNetworkStateRecord* GearboxRecord = nullptr;
		const FCirrovaNetworkStateRecord* ClutchRecord = nullptr;
		const FCirrovaNetworkStateRecord* TCSRecord = nullptr;
		const FCirrovaNetworkStateRecord* PrimeMoverRecord = nullptr;
		const FCirrovaNetworkStateRecord* PulseRecord = nullptr;
		const FCirrovaNetworkStateRecord* BaselineRecord = nullptr;
		FindFixed(TEXT("Gearbox.Main"), NetTypeGearbox, 9, 9, GearboxRecord);
		FindFixed(TEXT("Clutch.Main"), NetTypeClutch, 2, 2, ClutchRecord);
		FindFixed(TEXT("TCS.Main"), NetTypeTCS, 1, 1, TCSRecord);
		FindFixed(TEXT("PrimeMover.Main"), NetTypePrimeMover, 5, 5, PrimeMoverRecord);
		FindFixed(TEXT("Runtime.Pulses"), NetTypePulses, 3, 3, PulseRecord);
		FindFixed(TEXT("Runtime.EventBaseline"), NetTypeEventBaseline, 1, static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit), BaselineRecord);

		TArray<const FCirrovaNetworkStateRecord*> PortRecords;
		PortRecords.SetNum(Runtime.RotationStatePorts.Num());
		for (int32 Index = 0; Index < Runtime.RotationStatePorts.Num(); ++Index)
		{
			const FCirrovaRotationStatePort& Binding = Runtime.RotationStatePorts[Index];
			ValidateKnown(
				CirrovaNetworkStableKeyHash(Binding.StableKey),
				NetTypeRotational,
				1,
				1,
				PortRecords[Index],
				bOk
			);
		}
		TArray<const FCirrovaNetworkStateRecord*> WheelRecords;
		WheelRecords.SetNum(Runtime.Wheels.Num());
		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			const FString Key = FString::Printf(TEXT("Wheel.%d.Runtime"), Runtime.Wheels[Index].StableId);
			ValidateKnown(
				CirrovaNetworkStableKeyHash(Key),
				NetTypeWheel,
				5,
				5,
				WheelRecords[Index],
				bOk
			);
		}
		TArray<const FCirrovaNetworkStateRecord*> ModuleRecords;
		TArray<FCirrovaModuleExecutor*> ModuleExecutors;
		if (Runtime.Graph.IsValid())
		{
			for (const FCirrovaBoundEffector& Effector : Runtime.Graph->Effectors)
			{
				if (!Effector.Executor.IsValid() || !Effector.Executor->IsStatePersistent()) { continue; }
				const FCirrovaNetworkStateRecord* Record = nullptr;
				const FString Key = FString::Printf(TEXT("Module.%lld"), Effector.StableId);
				ValidateKnown(
					CirrovaNetworkStableKeyHash(Key),
					NetTypeModule,
					1,
					static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit),
					Record,
					bOk
				);
				ModuleRecords.Add(Record);
				ModuleExecutors.Add(Effector.Executor.Get());
			}
		}
		if (!bOk) { return false; }

		// 统计未映射/跳过的记录数供诊断（不视为失败）。
		int32 Recognized = 0;
		if (GearboxRecord) { ++Recognized; }
		if (ClutchRecord) { ++Recognized; }
		if (TCSRecord) { ++Recognized; }
		if (PrimeMoverRecord) { ++Recognized; }
		if (PulseRecord) { ++Recognized; }
		if (BaselineRecord) { ++Recognized; }
		for (const FCirrovaNetworkStateRecord* Record : PortRecords) { if (Record) { ++Recognized; } }
		for (const FCirrovaNetworkStateRecord* Record : WheelRecords) { if (Record) { ++Recognized; } }
		for (const FCirrovaNetworkStateRecord* Record : ModuleRecords) { if (Record) { ++Recognized; } }
		InOutUnknownRecordCount += FMath::Max(0, State.Records.Num() - Recognized);

		CirrovaContainer::FSimulator& Simulator = *Runtime.Graph->Simulator;
		for (int32 Index = 0; Index < PortRecords.Num(); ++Index)
		{
			if (!PortRecords[Index]) { continue; }
			const FCirrovaRotationStatePort& Binding = Runtime.RotationStatePorts[Index];
			if (Binding.Port.IsValid())
			{
				Simulator.WriteOmega(Binding.Port, PortRecords[Index]->Values[0]);
			}
		}
		// 同步缓存的轮角速度（轮胎约束写入使用上一求解步缓存值）。
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			const FString Key = FString::Printf(TEXT("Wheel.%d.Shaft"), Wheel.StableId);
			for (int32 Index = 0; Index < Runtime.RotationStatePorts.Num(); ++Index)
			{
				if (PortRecords[Index] && Runtime.RotationStatePorts[Index].StableKey == Key)
				{
					Wheel.Omega = PortRecords[Index]->Values[0];
					Wheel.SurfaceSpeed = Wheel.Omega * Wheel.Radius;
					break;
				}
			}
		}

		const bool bHasGearbox = GearboxRecord != nullptr;
		const bool bHasClutch = ClutchRecord != nullptr;
		if (bHasGearbox || bHasClutch)
		{
			FCirrovaDrivetrainOutput StateOut = bHasGearbox ? FCirrovaDrivetrainOutput{} : Runtime.DrivetrainOutput;
			if (bHasGearbox)
			{
				StateOut.bInitialized = true;
				StateOut.CurrentGear = Runtime.Drivetrain.ClampGear(FMath::RoundToInt(GearboxRecord->Values[0]));
				StateOut.TargetGear = Runtime.Drivetrain.ClampGear(FMath::RoundToInt(GearboxRecord->Values[1]));
				StateOut.ShiftTimer = FMath::Max(GearboxRecord->Values[2], 0.0f);
				StateOut.ShiftFromGear = Runtime.Drivetrain.ClampGear(FMath::RoundToInt(GearboxRecord->Values[3]));
				StateOut.HysteresisTimer = FMath::Max(GearboxRecord->Values[4], 0.0f);
				StateOut.LastEngagedGear = Runtime.Drivetrain.ClampGear(FMath::RoundToInt(GearboxRecord->Values[5]));
				StateOut.bHasGearShiftBaseline = GearboxRecord->Values[6] > 0.5f;
				StateOut.bNeutralRequested = GearboxRecord->Values[7] > 0.5f;
				StateOut.bAutoShiftArmed = GearboxRecord->Values[8] > 0.5f;
				StateOut.bShifting = StateOut.ShiftTimer > 0.0f;
				StateOut.GearRatio = Runtime.Drivetrain.EffectiveGearRatio(StateOut.CurrentGear);
			}
			if (bHasClutch)
			{
				StateOut.ClutchEngagement = FMath::Clamp(ClutchRecord->Values[0], 0.0f, 1.0f);
				StateOut.ClutchSlipRad = ClutchRecord->Values[1];
				Runtime.LastClutchSlip = ClutchRecord->Values[1];
			}
			Runtime.Drivetrain.RestoreState(StateOut);
			Runtime.DrivetrainOutput = StateOut;
			Runtime.bGearStateAppliedThisStep = true;
		}
		if (TCSRecord)
		{
			Runtime.TCSModulation = FMath::Clamp(TCSRecord->Values[0], 0.0f, 1.0f);
		}
		if (PrimeMoverRecord)
		{
			Runtime.bLastEngineEnabled = PrimeMoverRecord->Values[0] > 0.5f;
			Runtime.bLastCreepActive = PrimeMoverRecord->Values[1] > 0.5f;
			Runtime.bLastOverRev = PrimeMoverRecord->Values[2] > 0.5f;
			Runtime.LastEngineNetTorque = PrimeMoverRecord->Values[3];
			Runtime.bLastTorqueRateLimited = PrimeMoverRecord->Values[4] > 0.5f;
		}
		for (int32 Index = 0; Index < WheelRecords.Num(); ++Index)
		{
			if (!WheelRecords[Index]) { continue; }
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			const FCirrovaNetworkStateRecord& Record = *WheelRecords[Index];
			Wheel.WheelAngleRad = Record.Values[0];
			Wheel.SteeringAngleRad = Record.Values[1];
			Wheel.SteeringTargetRad = Record.Values[2];
			Wheel.bAutoHandbrakeActive = Record.Values[4] > 0.5f;
			if (Runtime.ABSModulation.IsValidIndex(Index))
			{
				Runtime.ABSModulation[Index] = FMath::Clamp(Record.Values[3], 0.0f, 1.0f);
			}
		}
		if (PulseRecord)
		{
			Runtime.bPendingChangeUp = PulseRecord->Values[0] > 0.5f;
			Runtime.bPendingChangeDown = PulseRecord->Values[1] > 0.5f;
			Runtime.bPendingNeutralReset = PulseRecord->Values[2] > 0.5f;
		}
		if (BaselineRecord)
		{
			for (int32 Index = 0; Index < Runtime.Wheels.Num() && Index < BaselineRecord->FieldCount; ++Index)
			{
				const int32 Mask = FMath::RoundToInt(BaselineRecord->Values[Index]);
				FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
				Wheel.bInContact = (Mask & 1) != 0;
				Wheel.bWheelSlip = (Mask & 2) != 0;
				Wheel.bWheelLocked = (Mask & 4) != 0;
				Wheel.bSuspensionBottomedOut = (Mask & 8) != 0;
			}
		}
		for (int32 Index = 0; Index < ModuleRecords.Num(); ++Index)
		{
			if (!ModuleRecords[Index] || !ModuleExecutors[Index]) { continue; }
			ModuleExecutors[Index]->LoadPersistentState(
				ModuleRecords[Index]->Values,
				ModuleRecords[Index]->FieldCount
			);
		}
		return true;
	}

	bool ApplyVehicleSnapshot(
		FCirrovaVehicleRuntime& Runtime,
		const FCirrovaStateSnapshot& Snapshot,
		FPBDRigidParticleHandle* Particle,
		int32& InOutUnknownRecordCount
	)
	{
		if (Snapshot.ProtocolVersion != FCirrovaNetworkLimits::ProtocolVersion) { return false; }
		FCirrovaNetworkState State;
		State.ProtocolVersion = Snapshot.ProtocolVersion;
		State.LayoutHash = Snapshot.LayoutHash;
		State.Records = Snapshot.Records;
		if (!ApplyVehicleNetworkState(Runtime, State, InOutUnknownRecordCount)) { return false; }
		// 快照不携带轮胎松弛/压缩暂态：恢复后重置，避免用恢复前的暂态驱动新轨迹。
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			Wheel.bRelaxationInitialized = false;
			Wheel.bLongitudinalRelaxationInitialized = false;
			Wheel.RelaxedSlipAngleRad = 0.0f;
			Wheel.RelaxedSurfaceSpeed = 0.0f;
			Wheel.SurfaceSpeed = Wheel.Omega * Wheel.Radius;
			Wheel.SlipRatio = 0.0f;
			Wheel.SlipAngleRad = 0.0f;
			Wheel.bSolved = false;
			Wheel.CompressionVelocity = 0.0f;
			Wheel.bUsingConstraintLength = false;
			Wheel.bConstraintLengthValid = false;
			Wheel.bConstraintPushOutValid = false;
			Wheel.ConstraintLength = 0.0f;
			Wheel.ConstraintPushOut = FVector::ZeroVector;
			Wheel.ConstraintHardStopPushOut = FVector::ZeroVector;
		}
		if (Snapshot.bHasChassisPose && Particle)
		{
			const FVector Location = Snapshot.ChassisLocationCm;
			const FQuat Rotation = Snapshot.ChassisRotation;
			const FVector LinearVelocity = Snapshot.LinearVelocityCmPerSec;
			const FVector AngularVelocity = Snapshot.AngularVelocityRadPerSec;
			if (!Location.ContainsNaN() && !Rotation.ContainsNaN()
				&& !LinearVelocity.ContainsNaN() && !AngularVelocity.ContainsNaN())
			{
				Particle->SetX(FVec3(Location));
				Particle->SetR(FRotation3(Rotation));
				Particle->SetV(FVec3(LinearVelocity));
				Particle->SetW(FVec3(AngularVelocity));
				Runtime.LastChassisLocation = Location;
				Runtime.LastChassisLocationCm = Location;
				// 与快照保存时的静止保持基准对齐：避免恢复后首步失去静态保持导致车轮空转。
				Runtime.bLastChassisLocationValid = true;
				Runtime.bStaticHoldActive = false;
			}
		}
		return true;
	}

	void UpdateBridgeCurrentState(
		FCirrovaVehicleRuntime& Runtime,
		const FPBDRigidParticleHandle& Particle,
		const float SimTime
	)
	{
		if (!Runtime.NetworkBridge.IsValid()) { return; }
		Runtime.NetworkLayoutHash = ComputeVehicleLayoutHash(Runtime);
		FCirrovaNetworkState State;
		BuildVehicleNetworkState(Runtime, State);
		FCirrovaNetworkBridge* Bridge = Runtime.NetworkBridge.Get();
		FScopeLock Lock(&Bridge->Lock);
		Bridge->CurrentState = MoveTemp(State);
		Bridge->bHasCurrentState = true;
		Bridge->CurrentSimTime = SimTime;
		Bridge->bHasCurrentChassisPose = true;
		Bridge->CurrentChassisLocationCm = FVector(Particle.GetX());
		Bridge->CurrentChassisRotation = FQuat(Particle.GetR());
		Bridge->CurrentChassisLinearVelocityCmPerSec = FVector(Particle.GetV());
		Bridge->CurrentChassisAngularVelocityRadPerSec = FVector(Particle.GetW());
		Bridge->ResimGroundCacheHits.store(Runtime.ResimGroundCacheHits);
		Bridge->ResimGroundCacheMisses.store(Runtime.ResimGroundCacheMisses);
		Bridge->ResimGroundDynamicInvalidations.store(Runtime.ResimGroundDynamicInvalidations);
	}

	FCirrovaPreparedNetworkControl MakePreparedNetworkControl(
		FCirrovaVehicleRuntime& Runtime,
		const FCirrovaNetworkControlSnapshot* Snapshot,
		const bool bResimulating,
		const bool bLocallyControlled
	)
	{
		FCirrovaNetworkControlSnapshot Neutral;
		const FCirrovaNetworkControlSnapshot& Source = Snapshot ? *Snapshot : Neutral;
		if (!Snapshot) { Neutral.ResetToNeutral(); }
		FCirrovaPreparedNetworkControl Out;
		auto ClampFinite = [](const float Value, const float Min, const float Max)
		{
			return FMath::IsFinite(Value) ? FMath::Clamp(Value, Min, Max) : 0.0f;
		};
		Out.Throttle = ClampFinite(Source.Throttle, 0.0f, 1.0f);
		Out.Steering = ClampFinite(Source.Steering, -1.0f, 1.0f);
		Out.Brake = ClampFinite(Source.Brake, 0.0f, 1.0f);
		Out.Handbrake = ClampFinite(Source.Handbrake, 0.0f, 1.0f);
		Out.Clutch = ClampFinite(Source.Clutch, 0.0f, 1.0f);
		Out.Boost = ClampFinite(Source.Boost, 0.0f, 1.0f);
		Out.Pitch = ClampFinite(Source.Pitch, -1.0f, 1.0f);
		Out.Roll = ClampFinite(Source.Roll, -1.0f, 1.0f);
		Out.Yaw = ClampFinite(Source.Yaw, -1.0f, 1.0f);
		Out.Gear = Runtime.Drivetrain.ClampGear(Source.Gear);
		Out.bReverseRequest = (Source.Flags & CirrovaNetworkControlFlags::ReverseRequest) != 0;
		Out.bChangeUp = (Source.Flags & CirrovaNetworkControlFlags::ChangeUp) != 0;
		Out.bChangeDown = (Source.Flags & CirrovaNetworkControlFlags::ChangeDown) != 0;
		Out.bNeutralReset = (Source.Flags & CirrovaNetworkControlFlags::NeutralReset) != 0;
		Out.bEngineEnabled = (Source.Flags & CirrovaNetworkControlFlags::EngineEnabled) != 0;
		Out.bKeepAwake = (Source.Flags & CirrovaNetworkControlFlags::KeepAwake) != 0;
		Out.bLocalControl = bLocallyControlled && !bResimulating;
		Out.bResimulating = bResimulating;
		Out.TimeDilation = Runtime.TimeDilation;
		Out.InputTimestamp = ++Runtime.NetworkInputTimestampCounter;
		Out.GearSerial = (bResimulating || Out.Gear == Runtime.LastGearInput)
			? Runtime.LastGearSerial
			: Runtime.LastGearSerial + 1;
		Out.bUseNetworkInput = true;
		Out.bValid = true;
		return Out;
	}

	void ApplyPreparedNetworkControl(
		const FCirrovaPreparedNetworkControl& Prepared,
		FCirrovaVehicleAsyncInput& InOutInput
	)
	{
		InOutInput.Throttle = Prepared.Throttle;
		InOutInput.Steering = Prepared.Steering;
		InOutInput.Brake = Prepared.Brake;
		InOutInput.Handbrake = Prepared.Handbrake;
		InOutInput.Clutch = Prepared.Clutch;
		InOutInput.Boost = Prepared.Boost;
		InOutInput.Pitch = Prepared.Pitch;
		InOutInput.Roll = Prepared.Roll;
		InOutInput.Yaw = Prepared.Yaw;
		InOutInput.Gear = Prepared.Gear;
		InOutInput.GearSerial = Prepared.GearSerial;
		InOutInput.bReverseRequest = Prepared.bReverseRequest;
		InOutInput.bChangeUp = Prepared.bChangeUp;
		InOutInput.bChangeDown = Prepared.bChangeDown;
		InOutInput.bNeutralReset = Prepared.bNeutralReset;
		InOutInput.bEngineEnabled = Prepared.bEngineEnabled;
		InOutInput.InputTimestamp = Prepared.InputTimestamp;
		InOutInput.TimeDilation = Prepared.TimeDilation;
		InOutInput.bLocalControl = Prepared.bLocalControl;
		InOutInput.bKeepAwake = InOutInput.bKeepAwake || Prepared.bKeepAwake;
		InOutInput.bResimulating = Prepared.bResimulating;
	}

	/** 重置物理线程积分/辅助状态（ResetVehicleState 请求，不重建物理状态）。 */
	void ResetRuntimeState(FCirrovaVehicleRuntime& Runtime)
	{
		Runtime.Drivetrain.Reset();
		Runtime.DrivetrainOutput = FCirrovaDrivetrainOutput{};
		Runtime.DrivetrainTorques = FCirrovaDrivetrainTorques{};
		Runtime.TCSModulation = 1.0f;
		Runtime.bAutoHandbrakeActive = false;
		Runtime.bStaticHoldActive = false;
		Runtime.bLastChassisLocationValid = false;
		Runtime.LastEngineNetTorque = 0.0f;
		Runtime.bLastOverRev = false;
		Runtime.bLastCreepActive = false;
		Runtime.bLastTorqueRateLimited = false;
		Runtime.bGearStateAppliedThisStep = false;
		Runtime.bPendingChangeUp = false;
		Runtime.bPendingChangeDown = false;
		Runtime.bPendingNeutralReset = false;
		Runtime.LastInputTimestamp = INDEX_NONE;
		Runtime.LastGearSerial = 0;
		Runtime.bApplyGearInputThisStep = true;
		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			Wheel.WheelAngleRad = 0.0f;
			Wheel.SteeringAngleRad = 0.0f;
			Wheel.SteeringTargetRad = 0.0f;
			Wheel.bWheelSlip = false;
			Wheel.bWheelLocked = false;
			Wheel.bSuspensionBottomedOut = false;
			Wheel.bRelaxationInitialized = false;
			Wheel.bLongitudinalRelaxationInitialized = false;
			Wheel.bSolved = false;
			Wheel.Compression = 0.0f;
			Wheel.PreviousCompression = 0.0f;
			Wheel.TireFrictionLongitudinal = 0.0f;
			Wheel.TireFrictionLateral = 0.0f;
			Wheel.GroundReactionImpulseLongitudinal = 0.0f;
			Wheel.GroundReactionImpulseLateral = 0.0f;
			if (Runtime.ABSModulation.IsValidIndex(Index)) { Runtime.ABSModulation[Index] = 1.0f; }
		}
		if (Runtime.Graph && Runtime.Graph->Simulator && Runtime.EngineShaftPort.IsValid())
		{
			Runtime.Graph->Simulator->WriteOmega(Runtime.EngineShaftPort, 0.0f);
		}
	}

	/** 传送后清除接触/松弛历史，使下一物理步重新求解接触。 */
	void ClearContactHistory(FCirrovaVehicleRuntime& Runtime)
	{
		Runtime.bLastChassisLocationValid = false;
		Runtime.bStaticHoldActive = false;
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			Wheel.bInContact = false;
			Wheel.bRelaxationInitialized = false;
			Wheel.bLongitudinalRelaxationInitialized = false;
			Wheel.bConstraintLengthValid = false;
			Wheel.bConstraintPushOutValid = false;
			Wheel.ConstraintPushOut = FVector::ZeroVector;
			Wheel.ConstraintHardStopPushOut = FVector::ZeroVector;
			Wheel.ContactVelocity = FVector::ZeroVector;
			Wheel.GroundVelocity = FVector::ZeroVector;
			Wheel.bResimGroundCacheValid = false;
			Wheel.ResimGroundCacheAge = 0;
			Wheel.ResimGroundProxy = nullptr;
		}
	}

	/** 推进齿轮箱状态机并写入挡位/油门/离合信号（每物理步一次）。 */
	void UpdateDrivetrainState(FCirrovaVehicleRuntime& Runtime, const float DeltaTime)
	{
		if (!Runtime.Graph || !Runtime.Graph->Simulator) { return; }
		float EngineOmega = 0.0f;
		if (Runtime.EngineShaftPort.IsValid())
		{
			Runtime.Graph->Simulator->ReadOmega(Runtime.EngineShaftPort, EngineOmega);
		}

		FCirrovaDrivetrainInput DrivetrainInput;
		DrivetrainInput.DeltaTime = DeltaTime;
		DrivetrainInput.Throttle = Runtime.LastThrottleInput * Runtime.TCSModulation;
		DrivetrainInput.Brake = Runtime.LastBrakeInput;
		DrivetrainInput.Handbrake = Runtime.LastHandbrakeInput;
		DrivetrainInput.ClutchPedal = Runtime.LastClutchInput;
		DrivetrainInput.bReverseRequest = Runtime.bLastReverseRequest;
		DrivetrainInput.bChangeUpPressed = Runtime.bPendingChangeUp;
		DrivetrainInput.bChangeDownPressed = Runtime.bPendingChangeDown;
		DrivetrainInput.bNeutralReset = Runtime.bPendingNeutralReset;
		DrivetrainInput.bEngineEnabled = Runtime.bLastEngineEnabled;
		DrivetrainInput.Gear = Runtime.LastGearInput;
		DrivetrainInput.bApplyAbsoluteGear = Runtime.bApplyGearInputThisStep;
		DrivetrainInput.VehicleSpeedMps = Runtime.LastVehicleSpeedMps;
		DrivetrainInput.EngineOmega = EngineOmega;
		Runtime.Drivetrain.UpdateState(DrivetrainInput, Runtime.DrivetrainOutput);

		// 一次性脉冲在首个消费步后清零，避免同帧多子步重复换挡。
		Runtime.bPendingChangeUp = false;
		Runtime.bPendingChangeDown = false;
		Runtime.bPendingNeutralReset = false;

		if (Runtime.ThrottleSignalPort.IsValid())
		{
			Runtime.Graph->Simulator->WriteSignal(
				Runtime.ThrottleSignalPort,
				Runtime.LastThrottleInput * Runtime.TCSModulation
			);
		}
		if (Runtime.GearSignalPort.IsValid())
		{
			Runtime.Graph->Simulator->WriteSignal(
				Runtime.GearSignalPort,
				static_cast<float>(Runtime.DrivetrainOutput.CurrentGear)
			);
		}
		if (Runtime.ClutchEngagePort.IsValid())
		{
			Runtime.Graph->Simulator->WriteSignal(
				Runtime.ClutchEngagePort,
				Runtime.DrivetrainOutput.ClutchEngagement
			);
		}
	}

	/** 每个一维求解步前按当前角速度计算并注入原动机扭矩（统一加法写入）。 */
	void ApplyDrivetrainStepTorques(FCirrovaVehicleRuntime& Runtime, const float StepDeltaTime)
	{
		if (!Runtime.Graph || !Runtime.Graph->Simulator) { return; }
		float EngineOmega = 0.0f;
		if (Runtime.EngineShaftPort.IsValid())
		{
			Runtime.Graph->Simulator->ReadOmega(Runtime.EngineShaftPort, EngineOmega);
		}

		FCirrovaDrivetrainInput DrivetrainInput;
		DrivetrainInput.DeltaTime = StepDeltaTime;
		DrivetrainInput.Throttle = Runtime.LastThrottleInput * Runtime.TCSModulation;
		DrivetrainInput.Brake = Runtime.LastBrakeInput;
		DrivetrainInput.Handbrake = Runtime.LastHandbrakeInput;
		DrivetrainInput.ClutchPedal = Runtime.LastClutchInput;
		DrivetrainInput.bReverseRequest = Runtime.bLastReverseRequest;
		DrivetrainInput.bEngineEnabled = Runtime.bLastEngineEnabled;
		DrivetrainInput.Gear = Runtime.LastGearInput;
		DrivetrainInput.VehicleSpeedMps = Runtime.LastVehicleSpeedMps;
		DrivetrainInput.EngineOmega = EngineOmega;
		Runtime.Drivetrain.ComputeStepTorques(
			DrivetrainInput,
			Runtime.DrivetrainOutput,
			EngineOmega,
			Runtime.DrivetrainTorques
		);

		if (Runtime.ThrottleSignalPort.IsValid())
		{
			Runtime.Graph->Simulator->WriteSignal(
				Runtime.ThrottleSignalPort,
				Runtime.DrivetrainTorques.ThrottleSignal
			);
		}
		if (Runtime.ClutchEngagePort.IsValid())
		{
			Runtime.Graph->Simulator->WriteSignal(
				Runtime.ClutchEngagePort,
				Runtime.DrivetrainOutput.ClutchEngagement
			);
		}
		if (Runtime.EngineShaftPort.IsValid())
		{
			Runtime.Graph->Simulator->WriteTorque(Runtime.EngineShaftPort, 0.0f);
			if (!FMath::IsNearlyZero(Runtime.DrivetrainTorques.InjectedTorque))
			{
				Runtime.Graph->Simulator->AddTorque(
					Runtime.EngineShaftPort,
					Runtime.DrivetrainTorques.InjectedTorque
				);
			}
			if (!FMath::IsNearlyZero(Runtime.DrivetrainTorques.EfficiencyTorque))
			{
				Runtime.Graph->Simulator->AddTorque(
					Runtime.EngineShaftPort,
					Runtime.DrivetrainTorques.EfficiencyTorque
				);
			}
		}
		Runtime.LastEngineNetTorque = Runtime.DrivetrainTorques.NetTorque;
		Runtime.bLastOverRev = Runtime.DrivetrainTorques.bOverRev;
		Runtime.bLastCreepActive = Runtime.DrivetrainTorques.bIdleCreepActive;
		Runtime.bLastTorqueRateLimited = Runtime.DrivetrainTorques.bFreeRevRateLimited;
	}

	/** 可选硬钳制原动机最大角速度（默认关闭保旧行为）。 */
	void ApplyEngineOmegaClamp(FCirrovaVehicleRuntime& Runtime)
	{
		const FCirrovaDrivetrainConfig& Config = Runtime.Drivetrain.GetConfig();
		if (!Config.bClampEngineMaxOmega || !Runtime.Graph || !Runtime.Graph->Simulator) { return; }
		if (!Runtime.EngineShaftPort.IsValid()) { return; }
		const float MaxOmega = Runtime.Drivetrain.MaxPrimeOmega();
		if (!(MaxOmega > 0.0f)) { return; }
		float Omega = 0.0f;
		if (!Runtime.Graph->Simulator->ReadOmega(Runtime.EngineShaftPort, Omega) || !FMath::IsFinite(Omega))
		{
			return;
		}
		if (FMath::Abs(Omega) > MaxOmega)
		{
			Runtime.Graph->Simulator->WriteOmega(
				Runtime.EngineShaftPort,
				FMath::Clamp(Omega, -MaxOmega, MaxOmega)
			);
		}
	}

	/** 打滑事件滞回状态（PT 持久，GT 基于输出边沿生成事件）。 */
	void UpdateWheelSlipState(FCirrovaVehicleRuntime& Runtime, FCirrovaWheelRuntime& Wheel)
	{
		constexpr float RadToDegLocal = 180.0f / static_cast<float>(PI);
		if (!Wheel.bInContact)
		{
			Wheel.bWheelSlip = false;
			return;
		}
		const float AbsAngleDeg = FMath::Abs(Wheel.SlipAngleRad) * RadToDegLocal;
		const float AbsRatio = FMath::Abs(Wheel.SlipRatio);
		if (!FMath::IsFinite(AbsAngleDeg) || !FMath::IsFinite(AbsRatio))
		{
			Wheel.bWheelSlip = false;
			return;
		}
		if (Wheel.bWheelSlip)
		{
			const bool bBelowAngle = AbsAngleDeg < Runtime.SlipStopAngleRad * RadToDegLocal;
			const bool bBelowRatio = Runtime.SlipStopRatio <= 0.0f || AbsRatio < Runtime.SlipStopRatio;
			if (bBelowAngle && bBelowRatio) { Wheel.bWheelSlip = false; }
		}
		else
		{
			const bool bStartAngle = AbsAngleDeg >= Runtime.SlipStartAngleRad * RadToDegLocal;
			const bool bStartRatio = Runtime.SlipStartRatio > 0.0f && AbsRatio >= Runtime.SlipStartRatio;
			if (bStartAngle || bStartRatio) { Wheel.bWheelSlip = true; }
		}
	}

	/** 将本步轮胎对地冲量的反向力施加到动态地面粒子（1 步延迟，默认关闭）。 */
	void ApplyGroundReaction(
		FCirrovaVehicleRuntime& Runtime,
		FCirrovaWheelRuntime& Wheel,
		FPBDRigidParticleHandle& ChassisParticle,
		const float DeltaTime,
		const bool bConstraintCoupling
	)
	{
		Wheel.GroundReactionImpulseLongitudinal = 0.0f;
		Wheel.GroundReactionImpulseLateral = 0.0f;
		if (!Runtime.bApplyWheelForceToGroundBody
			|| !Wheel.bInContact
			|| !Wheel.GroundProxy
			|| !FMath::IsFinite(DeltaTime)
			|| DeltaTime <= KINDA_SMALL_NUMBER)
		{
			return;
		}

		FPBDRigidParticleHandle* GroundParticle = ResolveParticle(Wheel.GroundProxy);
		if (!GroundParticle || GroundParticle == &ChassisParticle) { return; }
		if (GroundParticle->ObjectState() != EObjectStateType::Dynamic) { return; }

		float VehicleImpulseLong = Wheel.LongitudinalImpulse;
		float VehicleImpulseLat = Wheel.LateralImpulse;
		if (!bConstraintCoupling)
		{
			VehicleImpulseLong = Wheel.TireFrictionLongitudinal * DeltaTime;
			VehicleImpulseLat = Wheel.TireFrictionLateral * DeltaTime;
		}
		if (!FMath::IsFinite(VehicleImpulseLong) || !FMath::IsFinite(VehicleImpulseLat)) { return; }

		const float Scale = FMath::IsFinite(Runtime.GroundForceScale)
			? FMath::Clamp(Runtime.GroundForceScale, 0.0f, 10.0f)
			: 1.0f;
		const float GroundImpulseLong = -VehicleImpulseLong * Scale;
		const float GroundImpulseLat = -VehicleImpulseLat * Scale;
		const FVector GroundImpulseN =
			Wheel.LongitudinalAxis * GroundImpulseLong + Wheel.LateralAxis * GroundImpulseLat;
		if (!IsFiniteVector(GroundImpulseN)) { return; }

		FVector GroundForceN = GroundImpulseN / DeltaTime;
		const float ForceMagnitude = GroundForceN.Size();
		if (!FMath::IsFinite(ForceMagnitude)) { return; }
		constexpr float MaxGroundForceN = 500000.0f;
		if (ForceMagnitude > MaxGroundForceN)
		{
			GroundForceN *= MaxGroundForceN / ForceMagnitude;
		}

		const FVec3 ForceChaos(GroundForceN * MeterToCentimeter);
		const FVector GroundCOM = FVector(GroundParticle->GetX())
			+ FVector(GroundParticle->GetR().RotateVector(GroundParticle->CenterOfMass()));
		const FVec3 TorqueChaos = FVec3::CrossProduct(
			FVec3(Wheel.ContactPoint) - FVec3(GroundCOM),
			ForceChaos
		);
		if (!IsFiniteVector(FVector(TorqueChaos))) { return; }

		GroundParticle->SetSleepCounter(0);
		GroundParticle->SetSleeping(false);
		GroundParticle->AddForce(ForceChaos);
		GroundParticle->AddTorque(TorqueChaos);
		Wheel.GroundReactionImpulseLongitudinal = GroundImpulseLong;
		Wheel.GroundReactionImpulseLateral = GroundImpulseLat;
	}

	/** 物理步准备：接触解、悬挂载荷、轮胎约束输入与外力施加。 */
	void PrepareVehicle(
		const float DeltaTime,
		const FCirrovaVehicleAsyncInput& Input,
		FCirrovaWheelFrictionConstraints* WheelConstraints,
		FCirrovaVehicleRuntime& Runtime,
		FPBDRigidParticleHandle& Particle
	)
	{
		FVec3 ParticlePosition = Particle.GetX();
		FRotation3 ParticleRotation = Particle.GetR();
		FVec3 ParticleLinearVelocity = Particle.GetV();
		FVec3 ParticleAngularVelocity = Particle.GetW();
		FVector ChassisLocation(ParticlePosition);

		// 输入清洗与状态缓存（物理线程不直接读 UObject）。
		Runtime.LastThrottleInput = CleanRange(Input.Throttle, 0.0f, 1.0f);
		Runtime.LastSteeringInput = CleanRange(Input.Steering, -1.0f, 1.0f);
		Runtime.LastBrakeInput = CleanRange(Input.Brake, 0.0f, 1.0f);
		Runtime.LastHandbrakeInput = CleanRange(Input.Handbrake, 0.0f, 1.0f);
		Runtime.LastClutchInput = CleanRange(Input.Clutch, 0.0f, 1.0f);
		Runtime.bLastReverseRequest = Input.bReverseRequest;
		Runtime.bLastEngineEnabled = Input.bEngineEnabled;
		Runtime.LastGearInput = Input.Gear;
		Runtime.TimeDilation = FMath::IsFinite(Input.TimeDilation)
			? FMath::Clamp(Input.TimeDilation, 0.01f, 100.0f)
			: 1.0f;
		Runtime.InputAirDensity = FMath::IsFinite(Input.AirDensityKgM3) && Input.AirDensityKgM3 > 0.0f
			? Input.AirDensityKgM3
			: Runtime.AeroAirDensity;
		Runtime.InputGravityMps2 = Input.GravityMps2;
		Runtime.bLocalControl = Input.bLocalControl;

		{
			const FVector RawVelocityMs = FVector(ParticleLinearVelocity) * CentimeterToMeter;
			const FVector RawForward = FQuat(ParticleRotation).GetAxisX();
			Runtime.LastVehicleSpeedMps = RawVelocityMs.Size();
			Runtime.LastForwardSpeedMps = FVector::DotProduct(RawVelocityMs, RawForward);
		}

		PrepareEffectors(Input, Runtime, Particle, DeltaTime, Runtime.LastForwardSpeedMps);
		const bool bApplyingModuleForce = !Runtime.CommandBuffer.IsEmpty();
		if (bApplyingModuleForce)
		{
			Particle.SetSleepCounter(0);
			Particle.SetSleeping(false);
		}

		// 静止保持：无驱动/转向输入时，若上一步在接触平面内的位移速度低于阈值，
		// 回退该位移，抑制速度级约束的积分残差在斜坡上累积为持续蠕滑。
		bool bAnyContact = false;
		FVector ContactNormal = FVector::UpVector;
		for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			if (!Wheel.bInContact) { continue; }
			if (!bAnyContact) { ContactNormal = Wheel.ContactNormal; }
			bAnyContact = true;
		}
		const FVector RawDrift = Runtime.bLastChassisLocationValid
			? ChassisLocation - Runtime.LastChassisLocation
			: FVector::ZeroVector;
		const FVector PlanarDrift = RawDrift
			- ContactNormal * FVector::DotProduct(RawDrift, ContactNormal);
		const float DriftSpeed = DeltaTime > KINDA_SMALL_NUMBER
			? PlanarDrift.Size() / DeltaTime
			: 0.0f;
		const bool bStaticHold = bAnyContact && !bApplyingModuleForce
			&& !Runtime.bLastCreepActive
			&& Runtime.LastThrottleInput <= 0.02f
			&& FMath::Abs(Runtime.LastSteeringInput) <= 0.02f
			&& Runtime.bLastChassisLocationValid
			&& DriftSpeed < StaticHoldSpeedThresholdCm
			// 总速度与角速度上限：外部速度/冲击不应被位移判据自锁或清除。
			&& FVector(ParticleLinearVelocity).Size() < StaticHoldSpeedThresholdCm * 2.0f
			&& FVector(ParticleAngularVelocity).Size() < StaticHoldAngularThresholdRad;
		Runtime.bStaticHoldActive = bStaticHold;
		if (bStaticHold)
		{
			// 清除角速度：静止时轮胎侧向力接近饱和，偏航残差会缓慢累积
			// 并改变车头朝向，最终使侧向静摩擦失效。
			Particle.SetW(FVec3(0.0f, 0.0f, 0.0f));

			FVector Drift = PlanarDrift;
			const float DriftLength = Drift.Size();
			if (DriftLength > MaxStaticHoldCorrectionCm)
			{
				Drift *= MaxStaticHoldCorrectionCm / DriftLength;
			}
			if (!Drift.IsNearlyZero())
			{
				ChassisLocation -= Drift;
				ParticlePosition = FVec3(ChassisLocation);
				Particle.SetX(ParticlePosition);
			}
		}
		Runtime.LastChassisLocation = ChassisLocation;

		// 防翻滚：把车身 up 限制在世界 up 的锥内。速度级清除继续倾覆的角速度，
		// 位置级按小角度回正；不依赖轮胎接触，腾空时同样生效。
		if (Runtime.MaxPitchRollCos > -1.0f)
		{
			const FVector VehicleUp = FQuat(ParticleRotation).GetAxisZ();
			const float CosAngle = FVector::DotProduct(VehicleUp, FVector::UpVector);
			if (FMath::IsFinite(CosAngle) && CosAngle < Runtime.MaxPitchRollCos)
			{
				const FVector Axis = FVector::CrossProduct(VehicleUp, FVector::UpVector).GetSafeNormal();
				const FVector SafeAxis = Axis.IsNearlyZero() ? FVector::ForwardVector : Axis;
				{
					const FVector AngularVelocity(ParticleAngularVelocity);
					const float Omega = FVector::DotProduct(AngularVelocity, SafeAxis);
					ParticleAngularVelocity = FVec3(AngularVelocity - SafeAxis * Omega);
					Particle.SetW(ParticleAngularVelocity);

					const float Angle = FMath::Acos(FMath::Clamp(CosAngle, -1.0f, 1.0f));
					const float MaxAngle = FMath::Acos(
						FMath::Clamp(Runtime.MaxPitchRollCos, -1.0f, 1.0f)
					);
					const float Error = Angle - MaxAngle;
					if (Error > 0.0f)
					{
						const float Correction = FMath::Min(Error * 0.2f, 0.05f);
						const FQuat CorrectedRotation = FQuat(SafeAxis, Correction)
							* FQuat(ParticleRotation);
						ParticleRotation = FRotation3(CorrectedRotation);
						Particle.SetR(ParticleRotation);
					}
				}
			}
		}

		const FQuat ChassisRotation(ParticleRotation);
		const FTransform ChassisToWorld(ChassisRotation, ChassisLocation);
		const FVector ChassisUp = ChassisToWorld.GetUnitAxis(EAxis::Z);
		const FVector LinearVelocity(ParticleLinearVelocity);
		const FVector AngularVelocity(ParticleAngularVelocity);
		const FVec3 CenterOfMassChaos =
			Particle.GetX() + Particle.GetR().RotateVector(Particle.CenterOfMass());
		const FVector CenterOfMass(CenterOfMassChaos);

		Runtime.LastVehicleSpeedMps = LinearVelocity.Size() * CentimeterToMeter;
		Runtime.LastForwardSpeedMps = FVector::DotProduct(
			LinearVelocity * CentimeterToMeter,
			ChassisToWorld.GetUnitAxis(EAxis::X)
		);
		Runtime.LastChassisLocationCm = ChassisLocation;
		Runtime.LastChassisLocation = ChassisLocation;
		Runtime.bLastChassisLocationValid = bAnyContact;

		// ABS/TCS 逐轮调制：输入为上一步遥测，物理线程每步更新。
		UpdateTractionControls(Runtime, LinearVelocity, Runtime.LastBrakeInput, DeltaTime);
		// 逐轮制动信号与容量：脚刹（含 ABS 调制）、手刹与自动驻车取较大值。
		ComputeBrakeSignals(Runtime, Input, Runtime.LastVehicleSpeedMps);

		// 驾驶输入正值为左转；容器车辆坐标系 X=右，转向信号正值为右转，故取反。
		// 旧兼容模式参考角按旧 SteeringRateLimit 限速；逐轮状态模式逐轮计算目标与状态。
		UpdateSteeringAngle(Runtime, Runtime.LastSteeringInput, DeltaTime);
		UpdateDrivetrainState(Runtime, DeltaTime);
		UpdateWheelSteering(Runtime, LinearVelocity, ChassisToWorld, DeltaTime);

		CirrovaContainer::FSimulator* Simulator = Runtime.Graph->Simulator.Get();
		if (!Simulator) { return; }
		Simulator->WriteSignal(
			Runtime.ThrottleSignalPort,
			Runtime.LastThrottleInput * Runtime.TCSModulation
		);
		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			if (Runtime.SteeringSignalPorts.IsValidIndex(Index)
				&& Runtime.SteeringSignalPorts[Index].IsValid())
			{
				Simulator->WriteSignal(
					Runtime.SteeringSignalPorts[Index],
					Wheel.SteeringAngleRad
				);
			}
		}

		FReadPhysicsObjectInterface_Internal ReadInterface = FPhysicsObjectInternalInterface::GetRead();
		FPhysicsObjectCollisionInterface_Internal CollisionInterface{ReadInterface};
		FPhysicsSolver* Solver = Input.Proxy
			                         ? Input.Proxy->GetSolver<FPhysicsSolver>()
			                         : nullptr;

		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			Wheel.SupportForce = FVector::ZeroVector;
			Wheel.TireForce = FVector::ZeroVector;
			Wheel.LongitudinalImpulse = 0.0f;
			Wheel.LateralImpulse = 0.0f;
			Wheel.ImpulseWindow = 0.0f;
			SolveContact(
				CollisionInterface,
				Input.BlockingObjects,
				Input.UnsupportedGroundObjects,
				Solver,
				&Particle,
				ChassisToWorld,
				ChassisUp,
				LinearVelocity,
				AngularVelocity,
				CenterOfMass,
				Runtime.WheelProbeMode,
				Runtime.bForceSuspensionFallback,
				Runtime,
				DeltaTime,
				Wheel
			);
		}

		// 侧向松弛：一阶过滤侧偏角，模拟胎体变形/松弛长度造成的瞬态滞后。
		const float RelaxationLength = FMath::Max(Runtime.TireRelaxationLength, 0.0f);
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			if (!Wheel.bInContact)
			{
				Wheel.bRelaxationInitialized = false;
				continue;
			}
			if (RelaxationLength <= KINDA_SMALL_NUMBER || !Wheel.bRelaxationInitialized)
			{
				Wheel.RelaxedSlipAngleRad = Wheel.SlipAngleRad;
				Wheel.bRelaxationInitialized = true;
				continue;
			}

			const float Speed = FMath::Max(
				FMath::Abs(Wheel.ContactLongitudinalSpeed),
				SlipReferenceSpeed
			);
			const float Blend = 1.0f - FMath::Exp(-Speed * DeltaTime / RelaxationLength);
			Wheel.RelaxedSlipAngleRad +=
				(Wheel.SlipAngleRad - Wheel.RelaxedSlipAngleRad) * Blend;
		}

		// 纵向松弛：对轮面速度做一阶低通，保留稳态抓地同时给出瞬态滞后。
		// 制动标志取逐轮制动信号：仍有制动压力时（含 ABS 释压）重置松弛，避免目标滞后于实际轮速。
		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			UpdateLongitudinalRelaxation(
				Runtime,
				Wheel,
				DeltaTime,
				Wheel.BrakeSignal > 0.0f
			);
		}

		// 原生悬挂约束：以轮心为目标点、接触法线为法向，接地状态决定启用。
		if (Solver)
		{
			for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
			{
				if (!Wheel.bUseSuspensionConstraint || !Wheel.SuspensionConstraint) { continue; }

				const FVector TargetPosition = Wheel.bInContact
					                               ? Wheel.WheelCenter
					                               : Wheel.ContactPoint;
				// 弹簧沿真实悬挂轴作用，而不是地面法线；斜坡与台阶上轮胎摩擦才参与支撑。
				FVector SuspensionNormal =
					ChassisToWorld.TransformVectorNoScale(Wheel.SuspensionAxis).GetSafeNormal();
				if (SuspensionNormal.IsNearlyZero()) { SuspensionNormal = ChassisUp; }
				// 引擎的 SetSuspensionTarget 只接受 SingleParticleProxy 地面体；
				// 不兼容时禁用本步约束，由射线弹簧力接管。
				const bool bConstraintEnabled =
					Wheel.bInContact && Wheel.bGroundSupportsConstraint;
				Solver->SetSuspensionTarget(
					Wheel.SuspensionConstraint,
					TargetPosition,
					SuspensionNormal,
					bConstraintEnabled,
					Wheel.GroundProxy
				);
			}
		}

		// 原生悬挂约束：读回求解长度并保持阻尼项与求解器步长同步。
		float SolverDeltaTime = Solver ? static_cast<float>(Solver->GetAsyncDeltaTime()) : DeltaTime;
		if (SolverDeltaTime <= KINDA_SMALL_NUMBER) { SolverDeltaTime = DeltaTime; }
		SolverDeltaTime = FMath::Clamp(SolverDeltaTime, 1.0f / 1000.0f, 0.1f);
		if (Solver) { RefreshSuspensionConstraints(Runtime, *Solver, SolverDeltaTime); }

		int32 GroundedWheelCount = 0;
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			ResolveSuspensionLoad(Wheel, DeltaTime);
			const float MaxCompression = FMath::Max(Wheel.RestLength - Wheel.MinLength, 0.0f);
			const float Tolerance = FMath::Clamp(Runtime.SuspensionBottomOutTolerance, 0.0f, MaxCompression);
			Wheel.bSuspensionBottomedOut = Wheel.bInContact
				&& MaxCompression > 0.0f
				&& Wheel.Compression >= MaxCompression - Tolerance;
			if (Wheel.bInContact) { ++GroundedWheelCount; }
		}

		SolveAntiRollBars(Runtime);
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			ResolveWheelSupport(ChassisToWorld, ChassisUp, Wheel);
		}

		const bool bExplicitForcesDisabled = CVarCirrovaDisableForces.GetValueOnAnyThread() != 0;

		// 空气动力学：阻力（轴倍率）、下压力与角阻尼。
		if (Runtime.bEnableAerodynamics && !bExplicitForcesDisabled)
		{
			const FVector VelocityMs = LinearVelocity * CentimeterToMeter;
			const float Speed = VelocityMs.Size();
			const float MinSpeed = FMath::IsFinite(Runtime.AeroMinSpeed) ? Runtime.AeroMinSpeed : 1.0f;
			if (FMath::IsFinite(Speed) && Speed > MinSpeed)
			{
				auto ApplyAeroForce = [&Particle, &CenterOfMassChaos](
					const FVector& Force,
					const FVector& Position
				)
				{
					if (!IsFiniteVector(Force) || Force.IsNearlyZero()) { return; }
					const FVec3 ForceChaos(Force * MeterToCentimeter);
					const FVec3 TorqueChaos = FVec3::CrossProduct(
						FVec3(Position) - CenterOfMassChaos,
						ForceChaos
					);
					Particle.AddForce(ForceChaos);
					Particle.AddTorque(TorqueChaos);
				};

				const FVector LocalVelocityMs = ChassisToWorld.InverseTransformVectorNoScale(VelocityMs);
				const float LocalVelocityMps[3] = {
					static_cast<float>(LocalVelocityMs.X),
					static_cast<float>(LocalVelocityMs.Y),
					static_cast<float>(LocalVelocityMs.Z)
				};
				const CirrovaEngine::FChassisDragResult Drag = CirrovaEngine::ComputeChassisDragLocal(
					LocalVelocityMps,
					Runtime.AeroAirDensity,
					Runtime.AeroDragCoefficient,
					Runtime.AeroFrontalArea,
					Runtime.AeroXAxisMultiplier,
					Runtime.AeroYAxisMultiplier,
					MinSpeed
				);
				if (Drag.bApplied)
				{
					const FVector LocalForce(Drag.LocalForceN[0], Drag.LocalForceN[1], Drag.LocalForceN[2]);
					ApplyAeroForce(ChassisToWorld.TransformVectorNoScale(LocalForce), FVector(CenterOfMassChaos));
				}

				const float DynamicPressure = 0.5f * Runtime.AeroAirDensity * Speed * Speed;
				if (FMath::IsFinite(DynamicPressure) && Runtime.AeroDownforceCoefficient > 0.0f)
				{
					const FVector Downforce = -ChassisToWorld.GetUnitAxis(EAxis::Z)
						* (DynamicPressure * Runtime.AeroDownforceCoefficient * Runtime.AeroFrontalArea);
					const FVector CenterOfPressureWorld =
						ChassisToWorld.TransformPosition(Runtime.AeroCenterOfPressure);
					ApplyAeroForce(Downforce, CenterOfPressureWorld);
				}

				if (Runtime.AeroAngularDamping > 0.0f && FMath::IsFinite(Runtime.AeroAngularDamping))
				{
					const FVector LocalAngular = ChassisToWorld.InverseTransformVectorNoScale(AngularVelocity);
					const FVector LocalTorque = -LocalAngular * Runtime.AeroAngularDamping;
					const FVector WorldTorque = ChassisToWorld.TransformVectorNoScale(LocalTorque);
					if (IsFiniteVector(WorldTorque) && !WorldTorque.IsNearlyZero())
					{
						Particle.AddTorque(FVec3(WorldTorque * 10000.0f));
					}
				}
			}
		}

		const bool bConstraintCoupling =
			Runtime.bUseTireConstraint && WheelConstraints != nullptr && Solver != nullptr;
		int32 AppliedSubsteps = 1;

		if (bConstraintCoupling)
		{
			FCirrovaWheelFrictionConstraints& Container = *WheelConstraints;
			BindTireConstraints(Container, Runtime, Input.VehicleId, &Particle);

			// 以本步开始时的轮速写入约束输入；冲量与轮端反作用在 PostSolve 收尾。
			for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
			{
				WriteTireConstraint(
					Container,
					Runtime,
					Runtime.Wheels[Index],
					DeltaTime
				);
			}

			// 权威门控：约束生效的轮由求解器制动行承担，转向节信号写 0；
			// 离地/载荷为零的轮仍由一维域转向节约束承担。
			WriteBrakeSignals(Runtime, true);
			Runtime.bSubstepBudgetExceeded = false;
		}
		else
		{
			// 约束不可用的帧：丢弃未消费的冲量，避免模式恢复后出现过期的回注力矩。
			if (WheelConstraints)
			{
				for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
				{
					if (Wheel.TireConstraintIndex != INDEX_NONE)
					{
						WheelConstraints->ConsumeFrameResults(Wheel.TireConstraintIndex);
					}
				}
			}

			// 外力回退：制动完全由一维域转向节约束承担，逐轮直写信号。
			WriteBrakeSignals(Runtime, false);

			// 外力回退：轮胎力与轮速显式交替，子步化压回稳定区。
			AppliedSubsteps = FMath::Clamp(
				FMath::CeilToInt(DeltaTime / MaxSubstepDeltaTime),
				1,
				MaxSubstepsPerTick
			);
			Runtime.bSubstepBudgetExceeded =
				DeltaTime > MaxSubstepDeltaTime * static_cast<float>(MaxSubstepsPerTick);
			const float SubDeltaTime = DeltaTime / static_cast<float>(AppliedSubsteps);
			for (int32 Step = 0; Step < AppliedSubsteps; ++Step)
			{
				for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
				{
					SolveTire(Runtime, Runtime.Wheels[Index], Index, SubDeltaTime, GroundedWheelCount);
				}
				ApplyEffectorShaftTorques(*Runtime.Graph, Runtime.CommandBuffer);
				ApplyDrivetrainStepTorques(Runtime, SubDeltaTime);
				Runtime.Graph->Simulator->Step(SubDeltaTime);
				ApplyEngineOmegaClamp(Runtime);
				for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
				{
					Runtime.Graph->Simulator->ReadOmega(Wheel.ShaftPort, Wheel.Omega);
					float EffectiveInertia = 0.0f;
					if (Runtime.Graph->Simulator->EffectiveInertia(Wheel.ShaftPort, EffectiveInertia)
						&& EffectiveInertia > 0.0f) { Wheel.EffectiveInertia = EffectiveInertia; }
					else { Wheel.EffectiveInertia = Runtime.WheelInertia; }
				}
			}
		}

		Runtime.AppliedSubsteps = AppliedSubsteps;
		Runtime.SolverDeltaTime = SolverDeltaTime;
		Runtime.bTireConstraintCoupling = bConstraintCoupling;

		// 支撑力为整步常量；轮胎力在回退模式下为内部子步平均，约束模式下只剩滚动阻力。
		const float TireForceScale = bConstraintCoupling
			                             ? 1.0f
			                             : 1.0f / static_cast<float>(AppliedSubsteps);
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			auto ApplyForceAtPosition = [&Particle, &CenterOfMassChaos](
				const FVector& Force,
				const FVector& Position
			)
			{
				if (!IsFiniteVector(Force) || Force.IsNearlyZero()) { return; }
				const FVec3 ForceChaos(Force);
				const FVec3 TorqueChaos = FVec3::CrossProduct(
					FVec3(Position) - CenterOfMassChaos,
					ForceChaos
				);
				Particle.AddForce(ForceChaos);
				Particle.AddTorque(TorqueChaos);
			};

			ApplyForceAtPosition(
				Wheel.SupportForce * MeterToCentimeter,
				Wheel.WheelCenter
			);
			const FVector TireApplicationPoint = IsFiniteVector(Wheel.ForceApplicationPoint)
				? Wheel.ForceApplicationPoint
				: Wheel.ContactPoint;
			if (!bExplicitForcesDisabled || bConstraintCoupling)
			{
				ApplyForceAtPosition(
					Wheel.TireForce * (MeterToCentimeter * TireForceScale),
					TireApplicationPoint
				);
			}
			Wheel.SupportForce = FVector::ZeroVector;
			Wheel.TireForce = FVector::ZeroVector;
		}

		for (const FCirrovaForceCommand& Command : Runtime.CommandBuffer.GetForces())
		{
			if (bExplicitForcesDisabled) { break; }
			const FVec3 ForceChaos(Command.ForceN * MeterToCentimeter);
			const FVec3 TorqueChaos = FVec3::CrossProduct(
				FVec3(Command.PositionCm) - CenterOfMassChaos,
				ForceChaos
			);
			Particle.AddForce(ForceChaos);
			Particle.AddTorque(TorqueChaos);
		}
	}

	/** 物理步收尾：消费本步轮胎冲量、回注轮端力矩、推进 1D 域并产出快照。 */
	void FinishVehicle(
		const float DeltaTime,
		FCirrovaWheelFrictionConstraints* WheelConstraints,
		FCirrovaVehicleRuntime& Runtime,
		FPBDRigidParticleHandle& Particle,
		FCirrovaVehicleOutput& Output
	)
	{
		const FCirrovaModulePlan& Graph = *Runtime.Graph;
		// 约束形态在求解器步结束后消费同一物理步的冲量；外力回退已在准备阶段推进。
		if (Runtime.bTireConstraintCoupling && WheelConstraints)
		{
			FCirrovaWheelFrictionConstraints& Container = *WheelConstraints;

			for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
			{
				FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
				ReadTireConstraint(Container, Wheel);
				if (Wheel.TireConstraintIndex != INDEX_NONE && Graph.Simulator)
				{
					Graph.Simulator->WriteTorque(
						Wheel.ShaftPort,
						Wheel.TireForces.WheelTorque + ComputeVectoringTorque(Runtime, Wheel, Index)
					);
				}
				ApplyGroundReaction(Runtime, Wheel, Particle, DeltaTime, true);
			}

			ApplyEffectorShaftTorques(Graph, Runtime.CommandBuffer);
			ApplyDrivetrainStepTorques(Runtime, DeltaTime);
			if (Graph.Simulator) { Graph.Simulator->Step(DeltaTime); }
			ApplyEngineOmegaClamp(Runtime);
			for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
			{
				if (Graph.Simulator) { Graph.Simulator->ReadOmega(Wheel.ShaftPort, Wheel.Omega); }
				float EffectiveInertia = 0.0f;
				if (Graph.Simulator
					&& Graph.Simulator->EffectiveInertia(Wheel.ShaftPort, EffectiveInertia)
					&& EffectiveInertia > 0.0f) { Wheel.EffectiveInertia = EffectiveInertia; }
				else { Wheel.EffectiveInertia = Runtime.WheelInertia; }
			}
		}
		else
		{
			for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
			{
				ApplyGroundReaction(Runtime, Wheel, Particle, DeltaTime, false);
			}
		}

		Output.ModuleRevision = Runtime.AppliedRevision > 0 ? Runtime.AppliedRevision : Graph.Revision;
		Output.bGrounded = false;
		Output.bTireConstraintCoupling = Runtime.bTireConstraintCoupling;
		Output.AppliedSubsteps = Runtime.AppliedSubsteps;
		Output.SolverDeltaTime = Runtime.SolverDeltaTime;
		Output.bSubstepBudgetExceeded = Runtime.bSubstepBudgetExceeded;

		// 轮角累积、轮面速度与打滑滞后在收尾统一刷新，保证快照内部一致。
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			if (FMath::IsFinite(Wheel.Omega) && FMath::IsFinite(DeltaTime) && DeltaTime > 0.0f)
			{
				Wheel.WheelAngleRad += Wheel.Omega * DeltaTime;
				if (!FMath::IsFinite(Wheel.WheelAngleRad)) { Wheel.WheelAngleRad = 0.0f; }
			}
			Wheel.SurfaceSpeed = Wheel.Omega * Wheel.Radius;
			Wheel.SlipRatio = Wheel.bInContact
				? (Wheel.SurfaceSpeed - Wheel.ContactLongitudinalSpeed) / FMath::Max(
					FMath::Abs(Wheel.ContactLongitudinalSpeed),
					SlipReferenceSpeed
				)
				: 0.0f;
			if (!FMath::IsFinite(Wheel.SlipRatio)) { Wheel.SlipRatio = 0.0f; }
			UpdateWheelSlipState(Runtime, Wheel);
		}

		Output.CurrentGear = Runtime.DrivetrainOutput.CurrentGear;
		Output.TargetGear = Runtime.DrivetrainOutput.TargetGear;
		Output.bShifting = Runtime.DrivetrainOutput.bShifting;
		Output.bNeutralRequested = Runtime.DrivetrainOutput.bNeutralRequested;
		Output.bAutoShiftArmed = Runtime.DrivetrainOutput.bAutoShiftArmed;
		Output.ShiftTimer = Runtime.DrivetrainOutput.ShiftTimer;
		Output.HysteresisTimer = Runtime.DrivetrainOutput.HysteresisTimer;
		Output.LastEngagedGear = Runtime.DrivetrainOutput.LastEngagedGear;
		Output.bHasGearShiftBaseline = Runtime.DrivetrainOutput.bHasGearShiftBaseline;
		Output.ChangeUpRPM = Runtime.DrivetrainOutput.ChangeUpRPM;
		Output.ChangeDownRPM = Runtime.DrivetrainOutput.ChangeDownRPM;
		Output.GearRatio = Runtime.DrivetrainOutput.GearRatio;
		Output.EngineTorqueNm = Runtime.LastEngineNetTorque;
		Output.ClutchEngagement = Runtime.DrivetrainOutput.ClutchEngagement;
		Output.ClutchSlipRad = Runtime.LastClutchSlip;
		Output.bOverRev = Runtime.bLastOverRev;
		Output.bIdleCreepActive = Runtime.bLastCreepActive;
		Output.bPrimeMoverEnabled = Runtime.DrivetrainOutput.bInitialized ? Runtime.bLastEngineEnabled : true;
		Output.TCSModulation = Runtime.TCSModulation;
		Output.VehicleSpeedMps = Runtime.LastVehicleSpeedMps;
		Output.ForwardSpeedMps = Runtime.LastForwardSpeedMps;
		Output.ChassisLocationCm = Runtime.LastChassisLocationCm;
		Output.bAutoHandbrakeActive = Runtime.bAutoHandbrakeActive;
		Output.ModuleOutputs = Runtime.ModuleOutputs;

		Output.Wheels.SetNum(Runtime.Wheels.Num());
		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			const FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			FCirrovaWheelOutput& WheelOutput = Output.Wheels[Index];
			WheelOutput.bInContact = Wheel.bInContact;
			WheelOutput.Omega = Wheel.Omega;
			WheelOutput.SurfaceSpeed = Wheel.SurfaceSpeed;
			WheelOutput.EffectiveInertia = Wheel.EffectiveInertia;
			WheelOutput.ConstraintWheelInverseMass = Wheel.ConstraintWheelInverseMass;
			WheelOutput.SuspensionLength = Wheel.CurrentLength;
			WheelOutput.SuspensionForce = Wheel.SuspensionForce;
			WheelOutput.AntiRollForce = Wheel.AntiRollForce;
			WheelOutput.NormalLoad = Wheel.NormalLoad;
			WheelOutput.Compression = Wheel.Compression;
			WheelOutput.CompressionVelocity = Wheel.CompressionVelocity;
			WheelOutput.bCompressionVelocityClamped = Wheel.bCompressionVelocityClamped;
			WheelOutput.bNativeSuspensionActive =
				Wheel.bUseSuspensionConstraint && Wheel.bGroundSupportsConstraint;
			WheelOutput.bGroundProxyUnsupported = Wheel.bInContact
				&& Wheel.bUseSuspensionConstraint
				&& !Wheel.bGroundSupportsConstraint;
			WheelOutput.bUsingConstraintLength = Wheel.bUsingConstraintLength;
			WheelOutput.SuspensionConstraintLength = Wheel.ConstraintLength;
			WheelOutput.TireLongitudinalForce = Wheel.TireFrictionLongitudinal;
			WheelOutput.TireLateralForce = Wheel.TireFrictionLateral;
			WheelOutput.WheelTorque = Wheel.WheelTorque;
			WheelOutput.RollingResistance = Wheel.RollingResistance;
			WheelOutput.FrictionForceLimit = Wheel.FrictionForceLimit;
			WheelOutput.LateralForceLimit = Wheel.LateralForceLimit;
			WheelOutput.StaticFrictionForceLimit = Wheel.StaticFrictionForceLimit;
			WheelOutput.StaticLateralForceLimit = Wheel.StaticLateralForceLimit;
			WheelOutput.KineticFrictionForceLimit = Wheel.KineticFrictionForceLimit;
			WheelOutput.KineticLateralForceLimit = Wheel.KineticLateralForceLimit;
			WheelOutput.GroundFriction = Wheel.GroundFriction;
			WheelOutput.GroundStaticFriction = Wheel.GroundStaticFriction;
			WheelOutput.RelaxedSurfaceSpeed = Wheel.RelaxedSurfaceSpeed;
			WheelOutput.FrictionUtilization = Wheel.FrictionUtilization;
			WheelOutput.bTireConstraintApplied = Wheel.bTireConstraintApplied;
			WheelOutput.bWheelLocked = Wheel.bWheelLocked;
			WheelOutput.BrakeTorqueCapacity = Wheel.BrakeTorqueCapacity;
			WheelOutput.ABSModulation = Runtime.ABSModulation.IsValidIndex(Index)
				? Runtime.ABSModulation[Index]
				: 1.0f;
			WheelOutput.SteeringAngleDegrees = FMath::RadiansToDegrees(Wheel.SteeringAngleRad);
			WheelOutput.LongitudinalImpulse = Wheel.LongitudinalImpulse;
			WheelOutput.LateralImpulse = Wheel.LateralImpulse;
			WheelOutput.ImpulseWindow = Wheel.ImpulseWindow;
			WheelOutput.ContactLongitudinalSpeed = Wheel.ContactLongitudinalSpeed;
			WheelOutput.ContactLateralSpeed = Wheel.ContactLateralSpeed;
			WheelOutput.SlipRatio = Wheel.SlipRatio;
			WheelOutput.SlipAngleDegrees = FMath::RadiansToDegrees(Wheel.SlipAngleRad);
			WheelOutput.RelaxedSlipAngleDegrees = FMath::RadiansToDegrees(Wheel.RelaxedSlipAngleRad);
			WheelOutput.SuspensionAxis = Wheel.SuspensionAxis;
			WheelOutput.ContactPoint = Wheel.ContactPoint;
			WheelOutput.ContactNormal = Wheel.ContactNormal;
			WheelOutput.LongitudinalAxis = Wheel.LongitudinalAxis;
			WheelOutput.LateralAxis = Wheel.LateralAxis;
			WheelOutput.ContactVelocity = Wheel.ContactVelocity;
			WheelOutput.GroundVelocity = Wheel.GroundVelocity;

			WheelOutput.WheelAngleRad = Wheel.WheelAngleRad;
			WheelOutput.SteeringTargetAngleDegrees = FMath::RadiansToDegrees(Wheel.SteeringTargetRad);
			WheelOutput.bSuspensionBottomedOut = Wheel.bSuspensionBottomedOut;
			WheelOutput.bWheelSlip = Wheel.bWheelSlip;
			WheelOutput.TCSModulation = Runtime.TCSModulation;
			WheelOutput.bAutoHandbrakeActive = Wheel.bAutoHandbrakeActive;
			WheelOutput.bHandbrakeApplied = Wheel.bHandbrakeApplied;
			WheelOutput.GroundReactionImpulseLongitudinal = Wheel.GroundReactionImpulseLongitudinal;
			WheelOutput.GroundReactionImpulseLateral = Wheel.GroundReactionImpulseLateral;
			WheelOutput.ForceApplicationPointX = Wheel.ForceApplicationPoint.X;
			WheelOutput.ForceApplicationPointY = Wheel.ForceApplicationPoint.Y;
			WheelOutput.ForceApplicationPointZ = Wheel.ForceApplicationPoint.Z;
			Output.bGrounded |= Wheel.bInContact;
		}

		float EngineOmega = 0.0f;
		if (Runtime.EngineShaftPort.IsValid() && Graph.Simulator
			&& Graph.Simulator->ReadOmega(Runtime.EngineShaftPort, EngineOmega))
		{
			Output.EngineOmega = EngineOmega;
		}
		Output.EngineRPM = FMath::IsFinite(Output.EngineOmega)
			? FMath::Abs(Output.EngineOmega) * 60.0f / static_cast<float>(2.0 * PI)
			: 0.0f;
	}
}

void FCirrovaAsyncCallback::OnInjectInputs_External(int32 PhysicsStep, int32 NumSteps)
{
	(void)PhysicsStep;
	(void)NumSteps;
}

void FCirrovaAsyncCallback::OnProcessInputs_Internal(int32 PhysicsStep)
{
	(void)PhysicsStep;
	const FCirrovaAsyncInput* Input = GetConsumerInput_Internal();
	if (!Input) { return; }

	for (const FCirrovaVehicleAsyncInput& VehicleInput : Input->Vehicles)
	{
		FCirrovaVehicleRuntime* Runtime = VehicleInput.Runtime;
		if (!Runtime || !Runtime->Graph || !Runtime->Graph->Simulator) { continue; }

		const bool bLocalControl = VehicleInput.bLocalControl;
		bool bResimulating = false;
		if (FPhysicsSolver* SolverPtr = VehicleInput.Proxy
			? VehicleInput.Proxy->GetSolver<FPhysicsSolver>()
			: nullptr)
		{
			if (auto* Evolution = SolverPtr->GetEvolution())
			{
				bResimulating = Evolution->IsResimming();
			}
		}
		if (CVarCirrovaNetDebugForceResimulating.GetValueOnAnyThread() != 0)
		{
			bResimulating = true;
		}
		Runtime->bResimulating = bResimulating;
		Runtime->PreparedNetworkControl = FCirrovaPreparedNetworkControl{};

		FCirrovaNetworkBridge* Bridge = Runtime->NetworkBridge.Get();
		if (!Bridge) { continue; }
		Bridge->bResimming.store(bResimulating);
		Bridge->bLocallyControlled.store(bLocalControl);

		FCirrovaNetworkControlSnapshot NetInput;
		bool bHasNetInput = false;
		FCirrovaNetworkState NetState;
		bool bHasNetState = false;
		FCirrovaStateSnapshot Snapshot;
		bool bHasSnapshot = false;
		{
			FScopeLock Lock(&Bridge->Lock);
			if (Bridge->bHasAppliedNetworkState)
			{
				NetState = MoveTemp(Bridge->AppliedNetworkState);
				Bridge->bHasAppliedNetworkState = false;
				bHasNetState = true;
			}
			if (Bridge->bHasPendingRestoreSnapshot)
			{
				Snapshot = MoveTemp(Bridge->PendingRestoreSnapshot);
				Bridge->bHasPendingRestoreSnapshot = false;
				bHasSnapshot = true;
			}
			const bool bUseNetworkInput = bResimulating || !bLocalControl;
			if (bUseNetworkInput && Bridge->bHasAppliedNetworkInput)
			{
				NetInput = Bridge->AppliedNetworkInput;
				bHasNetInput = true;
			}
			Bridge->bHasAppliedNetworkInput = false;
		}

		FPBDRigidParticleHandle* Particle = ResolveParticle(VehicleInput.Proxy);
		int32 UnknownRecords = 0;
		if (bHasNetState && Particle)
		{
			if (!ApplyVehicleNetworkState(*Runtime, NetState, UnknownRecords))
			{
				Bridge->ApplyFailedCount.fetch_add(1);
			}
		}
		if (bHasSnapshot && Particle)
		{
			if (!ApplyVehicleSnapshot(*Runtime, Snapshot, Particle, UnknownRecords))
			{
				Bridge->ApplyFailedCount.fetch_add(1);
			}
		}

		if (bResimulating || !bLocalControl)
		{
			Runtime->PreparedNetworkControl = MakePreparedNetworkControl(
				*Runtime,
				bHasNetInput ? &NetInput : nullptr,
				bResimulating,
				bLocalControl
			);
		}
	}
}

void FCirrovaAsyncCallback::OnPreSimulate_Internal()
{
	PendingStepStartSeconds = FPlatformTime::Seconds();
	PendingPreSimulateMs = 0.0f;
	PendingVehicles.Reset();
	PendingWheelConstraints = nullptr;
	PendingDeltaTime = 0.0f;

	const FCirrovaAsyncInput* Input = GetConsumerInput_Internal();
	if (!Input) { return; }

	const float DeltaTime = GetDeltaTime_Internal();
	if (!FMath::IsFinite(DeltaTime) || DeltaTime <= 0.0f) { return; }

	// 输出统一在 PostSolve 产出；此处清空避免求解未收尾时残留上一物理步数据。
	FCirrovaAsyncOutput& Output = GetProducerOutputData_Internal();
	Output.Reset();

	PendingWheelConstraints = Input->WheelConstraints;
	PendingDeltaTime = DeltaTime;
	PendingVehicles.Reserve(Input->Vehicles.Num());

	FCirrovaWheelFrictionConstraints* WheelConstraints = Input->WheelConstraints;
	if (WheelConstraints) { WheelConstraints->BeginFrame(); }

	for (const FCirrovaVehicleAsyncInput& VehicleInput : Input->Vehicles)
	{
		FCirrovaVehicleRuntime* Runtime = VehicleInput.Runtime;
		if (!Runtime || !Runtime->Graph || !Runtime->Graph->Simulator) { continue; }

		FPBDRigidParticleHandle* Particle = ResolveParticle(VehicleInput.Proxy);
		if (!Particle) { continue; }

		FCirrovaVehicleAsyncInput EffectiveInput;
		const FCirrovaVehicleAsyncInput* ActiveInputPtr = &VehicleInput;
		if (Runtime->PreparedNetworkControl.bValid && Runtime->PreparedNetworkControl.bUseNetworkInput)
		{
			EffectiveInput = VehicleInput;
			ApplyPreparedNetworkControl(Runtime->PreparedNetworkControl, EffectiveInput);
			ActiveInputPtr = &EffectiveInput;
		}
		const FCirrovaVehicleAsyncInput& ActiveInput = *ActiveInputPtr;

		ApplyModulePlan(ActiveInput, *Runtime);

		if (ActiveInput.bResetRequested)
		{
			ResetRuntimeState(*Runtime);
			// 复位包含停车：清除线/角速度并重建接触历史，下一物理步重新求解接触。
			Particle->SetV(FVec3(0.0f, 0.0f, 0.0f));
			Particle->SetW(FVec3(0.0f, 0.0f, 0.0f));
			ClearContactHistory(*Runtime);
		}
		if (ActiveInput.bTeleportRequested) { ClearContactHistory(*Runtime); }

		// 一次性脉冲按输入时间戳载入；同一帧多个物理子步仅首个消费步生效。
		// 与状态记录恢复的待消费脉冲做逻辑或合并，保证恢复态脉冲不会被同帧无脉冲输入清掉。
		if (ActiveInput.InputTimestamp != Runtime->LastInputTimestamp)
		{
			Runtime->LastInputTimestamp = ActiveInput.InputTimestamp;
			Runtime->bPendingChangeUp = Runtime->bPendingChangeUp || ActiveInput.bChangeUp;
			Runtime->bPendingChangeDown = Runtime->bPendingChangeDown || ActiveInput.bChangeDown;
			Runtime->bPendingNeutralReset = Runtime->bPendingNeutralReset || ActiveInput.bNeutralReset;
		}

		// 绝对挡位仅在输入序列号变化时应用，避免常量 Gear 覆盖逐挡脉冲结果。
		Runtime->bApplyGearInputThisStep = ActiveInput.GearSerial != Runtime->LastGearSerial;
		if (Runtime->bApplyGearInputThisStep)
		{
			Runtime->LastGearSerial = ActiveInput.GearSerial;
		}
		if (Runtime->bGearStateAppliedThisStep)
		{
			// 网络/快照状态已恢复变速箱状态，本步不再让绝对挡位输入覆盖。
			Runtime->bApplyGearInputThisStep = false;
			Runtime->bGearStateAppliedThisStep = false;
		}

		if (WheelConstraints) { WheelConstraints->MarkOwnerActive(VehicleInput.VehicleId); }

		// 休眠粒子不响应力累加器：测试载具禁用休眠；驾驶员输入时也显式唤醒并清零计数。
		const bool bHasDriverInput = ActiveInput.Throttle > 0.0f
			|| ActiveInput.Brake > 0.0f
			|| FMath::Abs(ActiveInput.Steering) > 0.0f
			|| ActiveInput.Handbrake > 0.0f
			|| ActiveInput.Clutch > 0.0f
			|| ActiveInput.Gear != 0
			|| ActiveInput.bReverseRequest
			|| ActiveInput.bKeepAwake
			|| Runtime->bKeepAwake;
		if (bHasDriverInput)
		{
			Particle->SetSleepCounter(0);
			Particle->SetSleeping(false);
		}
		if (!Runtime->bAllowPhysicsSleep || Runtime->bNeverSleep)
		{
			Particle->SetSleepThresholdMultiplier(0.0f);
			Particle->SetSleepCounter(0);
			Particle->SetSleeping(false);
		}

		PrepareVehicle(
			DeltaTime,
			ActiveInput,
			WheelConstraints,
			*Runtime,
			*Particle
		);

		FPendingVehicle& Pending = PendingVehicles.AddDefaulted_GetRef();
		Pending.Runtime = Runtime;
		Pending.Proxy = VehicleInput.Proxy;
		Pending.VehicleId = VehicleInput.VehicleId;
	}
}

void FCirrovaAsyncCallback::OnPostSolve_Internal()
{
	const double PostSolveStartSeconds = FPlatformTime::Seconds();

	FCirrovaAsyncOutput& Output = GetProducerOutputData_Internal();
	Output.Reset();
	Output.PreSimulateMs = PendingPreSimulateMs;
	Output.StepWallMs = static_cast<float>(
		(PostSolveStartSeconds - PendingStepStartSeconds) * 1000.0
	);
	Output.VehicleCount = PendingVehicles.Num();
	Output.Vehicles.Reserve(PendingVehicles.Num());

	for (const FPendingVehicle& Pending : PendingVehicles)
	{
		if (!Pending.Runtime || !Pending.Runtime->Graph || !Pending.Runtime->Graph->Simulator) { continue; }
		FPBDRigidParticleHandle* Particle = ResolveParticle(Pending.Proxy);
		if (!Particle) { continue; }

		FCirrovaVehicleOutput& VehicleOutput = Output.Vehicles.AddDefaulted_GetRef();
		VehicleOutput.VehicleId = Pending.VehicleId;
		VehicleOutput.InternalTime = static_cast<float>(GetSimTime_Internal());
		VehicleOutput.StepDeltaSeconds = PendingDeltaTime;
		VehicleOutput.bReplaySuppressed = Pending.Runtime->bResimulating;
		FinishVehicle(
			PendingDeltaTime,
			PendingWheelConstraints,
			*Pending.Runtime,
			*Particle,
			VehicleOutput
		);

		// 静止保持：步末清除残余速度，使底盘满足休眠条件。
		if (Pending.Runtime->bStaticHoldActive)
		{
			Particle->SetV(FVec3(0.0f, 0.0f, 0.0f));
			Particle->SetW(FVec3(0.0f, 0.0f, 0.0f));
		}

		// 每步末刷新网络桥状态镜像（含重演帧，供 BuildData/比较/快照）。
		UpdateBridgeCurrentState(
			*Pending.Runtime,
			*Particle,
			static_cast<float>(GetSimTime_Internal())
		);
	}

	// 未在本步出现的载具所拥有的约束槽位在此释放。
	if (PendingWheelConstraints) { PendingWheelConstraints->EndFrame(); }

	PendingVehicles.Reset();
	PendingWheelConstraints = nullptr;
	PendingDeltaTime = 0.0f;

	Output.PostSolveMs =
		static_cast<float>((FPlatformTime::Seconds() - PostSolveStartSeconds) * 1000.0);
}
