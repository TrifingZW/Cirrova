#include "CirrovaVehicleAsync.h"

#include "CirrovaEngineSuspension.h"
#include "CirrovaLog.h"
#include "CirrovaWheelFrictionConstraints.h"
#include "Chaos/PBDRigidsEvolutionGBF.h"
#include "Chaos/PhysicalMaterials.h"
#include "Chaos/ShapeInstance.h"
#include "Chaos/PBDSuspensionConstraintData.h"
#include "Chaos/PBDSuspensionConstraints.h"
#include "Chaos/ParticleHandle.h"
#include "Chaos/PhysicsObjectCollisionInterface.h"
#include "Chaos/Sphere.h"
#include "HAL/PlatformTime.h"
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

	/** 从接触形状解析地面动/静摩擦系数；无材质时回退 1。 */
	void ResolveSurfaceFriction(
		const Chaos::FPerShapeData* Shape,
		float& OutFriction,
		float& OutStaticFriction
	)
	{
		OutFriction = 1.0f;
		OutStaticFriction = 1.0f;
		if (!Shape) { return; }

		const Chaos::FMaterialHandle& Handle = Shape->GetMaterial(0);
		const Chaos::FChaosPhysicsMaterial* Material = Handle.Get();
		if (!Material) { return; }

		OutFriction = SanitizeFriction(Material->Friction, 1.0f);
		OutStaticFriction = Material->StaticFriction > 0.0f
			? SanitizeFriction(Material->StaticFriction, OutFriction)
			: OutFriction;
		OutStaticFriction = FMath::Max(OutStaticFriction, OutFriction);
	}

	/**
	 * 构造单轮轮胎模型：轮胎参数与地面材质按几何平均合并。
	 *
	 * 静摩擦倍率同时包含地面静/动摩擦比，供适配层在低滑移速度下使用。
	 */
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

		CirrovaEngine::FTireModel Model;
		Model.FrictionCoefficient = Runtime.TireFriction * SurfaceScale;
		Model.LateralFrictionCoefficient = Runtime.TireFriction
			* FMath::Clamp(Runtime.TireLateralFrictionScale, 0.0f, 2.0f)
			* SurfaceScale;
		Model.LateralStiffness = Runtime.TireLateralStiffness;
		Model.LoadSensitivity = Runtime.TireLoadSensitivity;
		Model.ReferenceLoad = Runtime.TireReferenceLoad;
		Model.RollingResistance = Runtime.TireRollingResistance;
		Model.StaticFrictionScale = Runtime.TireStaticFrictionScale * StaticRatio;
		return Model;
	}

	/** 发动机制动曲线插值；曲线为空时返回 0。 */
	float EvaluateEngineBrakingCurve(const FCirrovaVehicleRuntime& Runtime, const float RPM)
	{
		const TArray<FCirrovaEngineBrakingRuntimePoint>& Curve = Runtime.EngineBrakingCurve;
		if (Curve.IsEmpty() || !FMath::IsFinite(RPM) || RPM <= 0.0f) { return 0.0f; }
		if (RPM <= Curve[0].RPM) { return Curve[0].Torque; }

		for (int32 Index = 1; Index < Curve.Num(); ++Index)
		{
			if (RPM > Curve[Index].RPM) { continue; }
			const float Span = Curve[Index].RPM - Curve[Index - 1].RPM;
			const float Alpha = Span > KINDA_SMALL_NUMBER
				? (RPM - Curve[Index - 1].RPM) / Span
				: 1.0f;
			return FMath::Lerp(Curve[Index - 1].Torque, Curve[Index].Torque, Alpha);
		}
		return Curve.Last().Torque;
	}

	/** 参考转向角更新：驾驶输入正值为左转，容器信号正值为右转，故取反。 */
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

	/** 逐轮制动信号：脚刹（含 ABS 调制）与手刹取较大容量。信号归一化到转向节容量。 */
	void ComputeBrakeSignals(
		FCirrovaVehicleRuntime& Runtime,
		const FCirrovaVehicleAsyncInput& Input
	)
	{
		const float Brake = FMath::IsFinite(Input.Brake)
			? FMath::Clamp(Input.Brake, 0.0f, 1.0f)
			: 0.0f;
		const float Handbrake = FMath::IsFinite(Input.Handbrake)
			? FMath::Clamp(Input.Handbrake, 0.0f, 1.0f)
			: 0.0f;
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
			const float FootCapacity = Brake * Modulation * Base;

			// 手刹默认仅作用于后轴（挂点 X < 0）；不做 ABS 调制。
			const bool bHandbrakeOnWheel = Handbrake > 0.0f
				&& Runtime.MaxHandbrakeTorque > 0.0f
				&& (!Runtime.bHandbrakeRearOnly || Wheel.MountLocation.X < 0.0f);
			const float HandbrakeCapacity = bHandbrakeOnWheel
				? Handbrake * Runtime.MaxHandbrakeTorque
				: 0.0f;

			Wheel.BrakeTorqueCapacity = FMath::Max(FootCapacity, HandbrakeCapacity);
			Wheel.BrakeSignal = KnuckleCapacity > KINDA_SMALL_NUMBER
				? FMath::Clamp(Wheel.BrakeTorqueCapacity / KnuckleCapacity, 0.0f, 1.0f)
				: 0.0f;
		}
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

	/** 发动机制动曲线注入：仅在油门关闭且转速高于怠速时施加反向扭矩。 */
	void ApplyEngineBrakingCurve(FCirrovaVehicleRuntime& Runtime, const float ThrottleInput)
	{
		if (!Runtime.bUseEngineBrakingCurve || !Runtime.EngineShaftPort.IsValid()) { return; }
		if (FMath::Clamp(ThrottleInput, 0.0f, 1.0f) > 0.02f) { return; }

		float Omega = 0.0f;
		if (!Runtime.Graph->Simulator || !Runtime.Graph->Simulator->ReadOmega(Runtime.EngineShaftPort, Omega))
		{
			return;
		}
		if (!FMath::IsFinite(Omega)) { return; }

		const float AbsOmega = FMath::Abs(Omega);
		if (AbsOmega <= Runtime.EngineIdleAngularVelocity) { return; }

		const float RPM = AbsOmega * 60.0f / (2.0f * PI);
		const float Torque = EvaluateEngineBrakingCurve(Runtime, RPM);
		if (Torque <= 0.0f || !FMath::IsFinite(Torque)) { return; }

		Runtime.Graph->Simulator->WriteTorque(
			Runtime.EngineShaftPort,
			-FMath::Sign(Omega) * Torque
		);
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
			const bool bAbsActive = Runtime.bEnableABS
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
				if (bDriven && Wheel.bInContact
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

	/** 解析底盘粒子；非单粒子代理或已销毁时返回空。 */
	FPBDRigidParticleHandle* ResolveParticle(IPhysicsProxyBase* Proxy)
	{
		if (!Proxy || Proxy->GetType() != EPhysicsProxyType::SingleParticleProxy) { return nullptr; }
		auto* ParticleProxy = static_cast<FSingleParticlePhysicsProxy*>(Proxy);
		FGeometryParticleHandle* Handle = ParticleProxy->GetHandle_LowLevel();
		return Handle ? Handle->CastToRigidParticle() : nullptr;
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

	/** 单轮接触解：射线/球体/圆柱包络、接触坐标系、地面材质与相对速度。 */
	void SolveContact(
		FPhysicsObjectCollisionInterface_Internal& CollisionInterface,
		const TArray<Chaos::FConstPhysicsObjectHandle>& BlockingObjects,
		const FGeometryParticleHandle* ChassisParticle,
		const FTransform& ChassisToWorld,
		const FVector& ChassisUp,
		const FVector& LinearVelocity,
		const FVector& AngularVelocity,
		const FVector& CenterOfMass,
		const ECirrovaWheelProbeMode ProbeMode,
		const bool bForceSuspensionFallback,
		FCirrovaWheelRuntime& Wheel
	)
	{
		const FVector MountWorld = ChassisToWorld.TransformPosition(Wheel.MountLocation);
		FVector SuspensionAxis =
			ChassisToWorld.TransformVectorNoScale(Wheel.SuspensionAxis).GetSafeNormal();
		if (SuspensionAxis.IsNearlyZero()) { SuspensionAxis = ChassisUp; }

		// 沿悬挂轴下探；轴越倾斜，轮心沿射线方向的半径补偿越长。
		const float AxisVertical = FMath::Max(
			FMath::Abs(FVector::DotProduct(SuspensionAxis, ChassisUp)),
			0.25f
		);
		const float TraceLength =
			(Wheel.MaxLength + Wheel.Radius / AxisVertical) * MeterToCentimeter;
		const FVector TraceEnd = MountWorld - SuspensionAxis * TraceLength;

		FVector SteeringAxis =
			ChassisToWorld.TransformVectorNoScale(Wheel.SteeringAxis).GetSafeNormal();
		if (SteeringAxis.IsNearlyZero()) { SteeringAxis = ChassisUp; }
		const FQuat SteeringRotation(
			SteeringAxis,
			Wheel.bSteerable ? Wheel.SteeringAngleRad : 0.0f
		);
		const FVector WheelSpinAxis =
			SteeringRotation.RotateVector(ChassisToWorld.GetUnitAxis(EAxis::Y)).GetSafeNormal();

		Wheel.bInContact = false;
		Wheel.GroundProxy = nullptr;
		Wheel.bGroundSupportsConstraint = false;
		Wheel.RaycastLength = Wheel.MaxLength;
		Wheel.GroundFriction = 1.0f;
		Wheel.GroundStaticFriction = 1.0f;
		FVector GroundVelocity = FVector::ZeroVector;
		if (!BlockingObjects.IsEmpty())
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
					- SuspensionAxis * (Wheel.MaxLength * MeterToCentimeter + ProbeMarginCm);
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
				Wheel.GroundProxy = HitActor ? HitActor->PhysicsProxy() : nullptr;
				Wheel.bGroundSupportsConstraint = !bForceSuspensionFallback
					&& Wheel.GroundProxy
					&& Wheel.GroundProxy->GetType() == EPhysicsProxyType::SingleParticleProxy;

				// 动态地面：接触点速度叠加地面刚体的平动与转动贡献。
				if (auto* GroundParticle = HitActor ? HitActor->CastToRigidParticle() : nullptr)
				{
					const FVector GroundArm = Wheel.ContactPoint - FVector(GroundParticle->GetX());
					GroundVelocity =
						FVector(GroundParticle->GetV())
						+ FVector::CrossProduct(FVector(GroundParticle->GetW()), GroundArm);
					if (!IsFiniteVector(GroundVelocity)) { GroundVelocity = FVector::ZeroVector; }
				}
			}
		}
		if (!Wheel.bInContact)
		{
			Wheel.ContactPoint = TraceEnd;
			Wheel.ContactNormal = ChassisUp;
			Wheel.WheelCenter = MountWorld - SuspensionAxis * (Wheel.MaxLength * MeterToCentimeter);
			Wheel.RaycastLength = Wheel.MaxLength;
		}

		FVector Forward =
			SteeringRotation.RotateVector(ChassisToWorld.GetUnitAxis(EAxis::X));
		Forward = (Forward - Wheel.ContactNormal * FVector::DotProduct(Forward, Wheel.ContactNormal))
			.GetSafeNormal();
		if (Forward.IsNearlyZero()) { Forward = ChassisToWorld.GetUnitAxis(EAxis::X); }
		Wheel.LongitudinalAxis = Forward;
		Wheel.LateralAxis = FVector::CrossProduct(Wheel.ContactNormal, Forward).GetSafeNormal();
		if (Wheel.LateralAxis.IsNearlyZero()) { Wheel.LateralAxis = ChassisToWorld.GetUnitAxis(EAxis::Y); }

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
			Wheel.NormalLoad,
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
			Wheel.NormalLoad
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
			if (!Container.IsBoundToOwner(Wheel.TireConstraintIndex, VehicleId))
			{
				Wheel.TireConstraintIndex = Container.AcquireConstraint(Particle, VehicleId);
			}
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
		FCirrovaWheelRuntime& Wheel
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
			const CirrovaEngine::FTireConstraint Constraint = Model.ConstraintForces(
				LongitudinalSpeed,
				SlipAngle,
				LateralSpeed,
				Wheel.NormalLoad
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
				Settings.LongitudinalAxis = ToChaosVector(Wheel.LongitudinalAxis);
				Settings.LateralAxis = ToChaosVector(Wheel.LateralAxis);
				Settings.GroundVelocity = ToChaosVector(Wheel.GroundVelocity);
				Settings.RelaxedWheelSurfaceSpeed = WheelRelaxedSurfaceSpeed;
				Settings.WheelAngularVelocity = FMath::IsFinite(Wheel.Omega) ? Wheel.Omega : 0.0f;
				Settings.WheelRadiusCm = Wheel.Radius * MeterToCentimeter;
				const float EffectiveInertia = Wheel.EffectiveInertia > KINDA_SMALL_NUMBER
					? Wheel.EffectiveInertia
					: Runtime.WheelInertia;
				Settings.WheelInertiaKgCm2 = FMath::Max(EffectiveInertia, 0.0f)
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
				if (!Candidate->bReportedInheritFailure)
				{
					Candidate->bReportedInheritFailure = true;
					UE_LOG(LogCirrova, Warning,
						TEXT("载具 %d：模块图 %llu 无法继承修订 %llu 的载荷（容器状态 %d），继续使用旧图。"),
						Input.VehicleId, Candidate->Revision, Runtime.Graph->Revision, static_cast<int32>(Status));
				}
				return;
			}
			Runtime.Graph = Candidate;
			Runtime.CommandBuffer.Reserve(Candidate->Effectors.Num());
		}

		FCirrovaModulePlan& Graph = *Runtime.Graph;
		if (Input.TriggerLevels.Num() != Graph.TriggerSourcePorts.Num()) { return; }
		Graph.AppliedTriggerLevels.Reset();
		Graph.AppliedTriggerLevels.Append(Input.TriggerLevels);
	}

	/** 轴扭矩按端口覆写待施加值，在每个推进一维域的 step 前写入。 */
	void ApplyEffectorShaftTorques(const FCirrovaModulePlan& Graph, const FCirrovaCommandBuffer& Commands)
	{
		const TArray<FCirrovaShaftTorqueCommand>& ShaftTorques = Commands.GetShaftTorques();
		if (ShaftTorques.IsEmpty()) { return; }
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
			if (FMath::IsFinite(TotalTorque) && !FMath::IsNearlyZero(TotalTorque) && Graph.Simulator)
			{
				Graph.Simulator->WriteTorque(Binding.ShaftPort, TotalTorque);
			}
		}
	}

	/** 写入源电平、同步图，再用各执行器自己的输入端口求值。失效计划不复用上一帧命令。 */
	void PrepareEffectors(
		const int32 VehicleId,
		FCirrovaVehicleRuntime& Runtime,
		const FPBDRigidParticleHandle& Particle,
		const float DeltaTime
	)
	{
		const FCirrovaModulePlan& Graph = *Runtime.Graph;
		Runtime.CommandBuffer.Reset();
		if (!Graph.Simulator) { return; }
		if (Graph.Effectors.IsEmpty() || Graph.AppliedTriggerLevels.Num() != Graph.TriggerSourcePorts.Num()) { return; }
		for (int32 Channel = 0; Channel < Graph.AppliedTriggerLevels.Num(); ++Channel)
		{
			if (!Graph.Simulator->WriteSignal(Graph.TriggerSourcePorts[Channel],
				Graph.AppliedTriggerLevels[Channel] ? 1.0f : 0.0f)) { return; }
		}
		if (!Graph.Simulator->SyncSignals()) { return; }

		FCirrovaModuleContext Context;
		Context.DeltaTime = DeltaTime;
		Context.VehicleId = VehicleId;
		Context.ChassisToWorld = FTransform(FQuat(Particle.GetR()), FVector(Particle.GetX()));
		Context.CenterOfMassWorld = Context.ChassisToWorld.TransformPosition(FVector(Particle.CenterOfMass()));
		Context.LinearVelocityCm = FVector(Particle.GetV());
		Context.AngularVelocityRad = FVector(Particle.GetW());
		for (const FCirrovaBoundEffector& Binding : Graph.Effectors)
		{
			float Signal = 0.0f;
			if (Binding.bTriggerConnected &&
				!Graph.Simulator->ReadSignal(Binding.TriggerPort, Signal)) { continue; }
			Context.ModuleIndex = Binding.ConfigIndex;
			Context.ResolvedModeId = Binding.ResolvedModeId;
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
			Context.bTriggered = Signal > 0.5f;
			Binding.Executor->PreSolve(Context, Runtime.CommandBuffer);
		}
	}

	/** 物理步准备：接触解、悬挂载荷、轮胎约束输入与外力施加。 */
	void PrepareVehicle(
		float DeltaTime,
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
		PrepareEffectors(Input.VehicleId, Runtime, Particle, DeltaTime);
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
			&& Input.Throttle <= 0.02f
			&& FMath::Abs(Input.Steering) <= 0.02f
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
		Runtime.bLastChassisLocationValid = bAnyContact;

		// 防翻滚：把车身 up 限制在世界 up 的锥内。速度级清除继续倾覆的角速度，
		// 位置级按小角度回正；不依赖轮胎接触，腾空时同样生效。
		if (Runtime.MaxPitchRollCos > -1.0f)
		{
			const FVector VehicleUp = FQuat(ParticleRotation).GetAxisZ();
			const float CosAngle = FVector::DotProduct(VehicleUp, FVector::UpVector);
			if (FMath::IsFinite(CosAngle) && CosAngle < Runtime.MaxPitchRollCos)
			{
				const FVector Axis = FVector::CrossProduct(FVector::UpVector, VehicleUp).GetSafeNormal();
				if (!Axis.IsNearlyZero())
				{
					const FVector AngularVelocity(ParticleAngularVelocity);
					const float Omega = FVector::DotProduct(AngularVelocity, Axis);
					ParticleAngularVelocity = FVec3(AngularVelocity - Axis * Omega);
					Particle.SetW(ParticleAngularVelocity);

					const float Angle = FMath::Acos(FMath::Clamp(CosAngle, -1.0f, 1.0f));
					const float MaxAngle = FMath::Acos(
						FMath::Clamp(Runtime.MaxPitchRollCos, -1.0f, 1.0f)
					);
					const float Error = Angle - MaxAngle;
					if (Error > 0.0f)
					{
						const float Correction = FMath::Min(Error * 0.2f, 0.05f);
						const FQuat CorrectedRotation = FQuat(Axis, Correction)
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

		// 驾驶输入正值为左转；容器车辆坐标系 X=右，转向信号正值为右转，故取反。
		// 参考转向角受速率限制；阿克曼转角逐轮计算，信号逐轮直写。
		UpdateSteeringAngle(Runtime, Input.Steering, DeltaTime);
		const float BrakeInput = FMath::IsFinite(Input.Brake)
			? FMath::Clamp(Input.Brake, 0.0f, 1.0f)
			: 0.0f;
		Runtime.LastThrottleInput = FMath::IsFinite(Input.Throttle)
			? FMath::Clamp(Input.Throttle, 0.0f, 1.0f)
			: 0.0f;
		Runtime.LastSteeringInput = FMath::IsFinite(Input.Steering)
			? FMath::Clamp(Input.Steering, -1.0f, 1.0f)
			: 0.0f;
		// ABS/TCS 逐轮调制：输入为上一步遥测，物理线程每步更新。
		UpdateTractionControls(Runtime, LinearVelocity, BrakeInput, DeltaTime);
		// 逐轮制动信号与容量：脚刹（含 ABS 调制）与手刹取较大值。
		ComputeBrakeSignals(Runtime, Input);
		// 油门经 TCS 调制；挡位直写；转向逐轮直写（阿克曼）。
		CirrovaContainer::FSimulator* Simulator = Runtime.Graph->Simulator.Get();
		if (!Simulator) { return; }
		Simulator->WriteSignal(
			Runtime.ThrottleSignalPort,
			Runtime.LastThrottleInput * Runtime.TCSModulation
		);
		Simulator->WriteSignal(
			Runtime.GearSignalPort,
			static_cast<float>(Input.Gear)
		);
		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			Wheel.SteeringAngleRad = ComputeWheelSteeringAngle(Runtime, Wheel);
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
			SolveContact(
				CollisionInterface,
				Input.BlockingObjects,
				&Particle,
				ChassisToWorld,
				ChassisUp,
				LinearVelocity,
				AngularVelocity,
				CenterOfMass,
				Runtime.WheelProbeMode,
				Runtime.bForceSuspensionFallback,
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
			if (Wheel.bInContact) { ++GroundedWheelCount; }
		}

		SolveAntiRollBars(Runtime);
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			ResolveWheelSupport(ChassisToWorld, ChassisUp, Wheel);
		}

		// 空气动力学：阻力作用于质心，下压力沿底盘向下作用于压力中心。
		if (Runtime.bEnableAerodynamics)
		{
			const FVector VelocityMs = LinearVelocity * CentimeterToMeter;
			const float Speed = VelocityMs.Size();
			if (FMath::IsFinite(Speed) && Speed > 1.0f)
			{
				const float DynamicPressure =
					0.5f * Runtime.AeroAirDensity * Speed * Speed;
				if (FMath::IsFinite(DynamicPressure))
				{
					const FVector DragForce = -VelocityMs.GetSafeNormal()
						* (DynamicPressure * Runtime.AeroDragCoefficient * Runtime.AeroFrontalArea);
					const FVector Downforce = -ChassisToWorld.GetUnitAxis(EAxis::Z)
						* (DynamicPressure * Runtime.AeroDownforceCoefficient * Runtime.AeroFrontalArea);
					const FVector CenterOfPressureWorld =
						ChassisToWorld.TransformPosition(Runtime.AeroCenterOfPressure);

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

					ApplyAeroForce(DragForce, FVector(CenterOfMassChaos));
					ApplyAeroForce(Downforce, CenterOfPressureWorld);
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
					Runtime.Wheels[Index]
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
				ApplyEngineBrakingCurve(
					Runtime,
					Runtime.LastThrottleInput * Runtime.TCSModulation
				);
				ApplyEffectorShaftTorques(*Runtime.Graph, Runtime.CommandBuffer);
				Runtime.Graph->Simulator->Step(SubDeltaTime);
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
			ApplyForceAtPosition(
				Wheel.TireForce * (MeterToCentimeter * TireForceScale),
				Wheel.ContactPoint
			);
			Wheel.SupportForce = FVector::ZeroVector;
			Wheel.TireForce = FVector::ZeroVector;
		}


		for (const FCirrovaForceCommand& Command : Runtime.CommandBuffer.GetForces())
		{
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
		float DeltaTime,
		FCirrovaWheelFrictionConstraints* WheelConstraints,
		FCirrovaVehicleRuntime& Runtime,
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
			}

			// 发动机制动曲线在推进一维域前注入（容器内置线性制动已关闭）。
			ApplyEngineBrakingCurve(
				Runtime,
				Runtime.LastThrottleInput * Runtime.TCSModulation
			);
			ApplyEffectorShaftTorques(Graph, Runtime.CommandBuffer);
			if (Graph.Simulator) { Graph.Simulator->Step(DeltaTime); }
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

		Output.ModuleRevision = Graph.Revision;
		Output.bGrounded = false;
		Output.bTireConstraintCoupling = Runtime.bTireConstraintCoupling;
		Output.AppliedSubsteps = Runtime.AppliedSubsteps;
		Output.SolverDeltaTime = Runtime.SolverDeltaTime;
		Output.bSubstepBudgetExceeded = Runtime.bSubstepBudgetExceeded;

		// 以收尾后的轮速刷新轮面速度与滑移率，保证快照内部一致。
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			Wheel.SurfaceSpeed = Wheel.Omega * Wheel.Radius;
			Wheel.SlipRatio = Wheel.bInContact
				? (Wheel.SurfaceSpeed - Wheel.ContactLongitudinalSpeed) / FMath::Max(
					FMath::Abs(Wheel.ContactLongitudinalSpeed),
					SlipReferenceSpeed
				)
				: 0.0f;
		}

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
			Output.bGrounded |= Wheel.bInContact;
		}

		float EngineOmega = 0.0f;
		if (Runtime.EngineShaftPort.IsValid() && Graph.Simulator
			&& Graph.Simulator->ReadOmega(Runtime.EngineShaftPort, EngineOmega)) { Output.EngineOmega = EngineOmega; }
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

		ApplyModulePlan(VehicleInput, *Runtime);

		if (WheelConstraints) { WheelConstraints->MarkOwnerActive(VehicleInput.VehicleId); }

		// 休眠粒子不响应力累加器：测试载具禁用休眠；驾驶员输入时也显式唤醒并清零计数。
		const bool bHasDriverInput = VehicleInput.Throttle > 0.0f
			|| VehicleInput.Brake > 0.0f
			|| FMath::Abs(VehicleInput.Steering) > 0.0f
			|| VehicleInput.Gear != 0;
		if (bHasDriverInput)
		{
			Particle->SetSleepCounter(0);
			Particle->SetSleeping(false);
		}
		if (!Runtime->bAllowPhysicsSleep)
		{
			Particle->SetSleepThresholdMultiplier(0.0f);
			Particle->SetSleepCounter(0);
			Particle->SetSleeping(false);
		}

		PrepareVehicle(
			DeltaTime,
			VehicleInput,
			WheelConstraints,
			*Runtime,
			*Particle
		);

		FPendingVehicle& Pending = PendingVehicles.AddDefaulted_GetRef();
		Pending.Runtime = Runtime;
		Pending.Proxy = VehicleInput.Proxy;
		Pending.VehicleId = VehicleInput.VehicleId;
	}

	PendingPreSimulateMs =
		static_cast<float>((FPlatformTime::Seconds() - PendingStepStartSeconds) * 1000.0);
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
		FinishVehicle(
			PendingDeltaTime,
			PendingWheelConstraints,
			*Pending.Runtime,
			VehicleOutput
		);

		// 静止保持：步末清除残余速度，使底盘满足休眠条件。
		if (Pending.Runtime->bStaticHoldActive)
		{
			Particle->SetV(FVec3(0.0f, 0.0f, 0.0f));
			Particle->SetW(FVec3(0.0f, 0.0f, 0.0f));
		}
	}

	// 未在本步出现的载具所拥有的约束槽位在此释放。
	if (PendingWheelConstraints) { PendingWheelConstraints->EndFrame(); }

	PendingVehicles.Reset();
	PendingWheelConstraints = nullptr;
	PendingDeltaTime = 0.0f;

	Output.PostSolveMs =
		static_cast<float>((FPlatformTime::Seconds() - PostSolveStartSeconds) * 1000.0);
}
