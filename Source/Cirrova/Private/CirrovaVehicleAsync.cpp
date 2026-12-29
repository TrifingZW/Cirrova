#include "CirrovaVehicleAsync.h"

#include "CirrovaEngineAero.h"
#include "CirrovaEngineMotorcycle.h"
#include "CirrovaEngineSteering.h"
#include "CirrovaEngineTracked.h"
#include "CirrovaEngineSuspension.h"
#include "CirrovaLog.h"
#include "CirrovaModuleRegistry.h"
#include "CirrovaNetworkPhysics.h"
#include "CirrovaPhysicsAdapter.h"
#include "CirrovaVehicleStabilityConstraints.h"
#include "CirrovaWheelFrictionConstraints.h"
#include "HAL/PlatformTime.h"
#include "HAL/IConsoleManager.h"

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

	/** 将有限浮点值四舍五入并钳制到指定整数区间，避免超大值转换未定义。 */
	int32 CirrovaClampRoundToInt(const float Value, const int32 MinValue, const int32 MaxValue)
	{
		if (MaxValue < MinValue) { return MinValue; }
		if (!FMath::IsFinite(Value)) { return MinValue; }
		const double Rounded = FMath::RoundToDouble(static_cast<double>(Value));
		if (Rounded <= static_cast<double>(MinValue)) { return MinValue; }
		if (Rounded >= static_cast<double>(MaxValue)) { return MaxValue; }
		return static_cast<int32>(Rounded);
	}

	/** 同时保留活跃/非活跃探测间隔相位的最小步号模数（两间隔最小公倍数）。 */
	int32 CirrovaComputeProbeStepModulus(const int32 ActiveInterval, const int32 InactiveInterval)
	{
		const int32 A = FMath::Clamp(ActiveInterval, 0, 1000);
		const int32 B = FMath::Clamp(InactiveInterval, 0, 1000);
		if (A <= 0) { return B > 0 ? B : 1; }
		if (B <= 0) { return A; }
		int32 X = A;
		int32 Y = B;
		while (Y != 0)
		{
			const int32 Remainder = X % Y;
			X = Y;
			Y = Remainder;
		}
		return (A / X) * B;
	}


	CirrovaEngine::FCirrovaFrictionCombineInput MakeFrictionCombineInput(
		const FCirrovaVehicleRuntime& Runtime,
		const FCirrovaWheelRuntime& Wheel
	)
	{
		const float GroundFriction = SanitizeFriction(Wheel.GroundFriction, 1.0f);
		const float GroundStatic = FMath::Max(
			GroundFriction,
			SanitizeFriction(Wheel.GroundStaticFriction, GroundFriction)
		);
		const float FrictionMultiplier = FMath::IsFinite(Wheel.FrictionMultiplier)
			? FMath::Max(Wheel.FrictionMultiplier, 0.0f)
			: 1.0f;
		const float LateralPerTire = FMath::IsFinite(Wheel.LateralFrictionScale)
			? FMath::Clamp(Wheel.LateralFrictionScale, 0.0f, 2.0f)
			: 1.0f;
		const float StaticPerTire = FMath::IsFinite(Wheel.StaticFrictionScale)
			? FMath::Clamp(Wheel.StaticFrictionScale, 0.0f, 2.0f)
			: 1.0f;
		const float TireFriction = FMath::IsFinite(Runtime.TireFriction)
			? FMath::Max(Runtime.TireFriction, 0.0f)
			: 0.0f;
		CirrovaEngine::FCirrovaFrictionCombineInput Input;
		Input.GroundFriction = GroundFriction;
		Input.GroundStaticFriction = GroundStatic;
		Input.TireLongitudinalCoefficient = TireFriction * FrictionMultiplier;
		Input.TireLateralCoefficient = TireFriction
		 * FMath::Clamp(Runtime.TireLateralFrictionScale, 0.0f, 2.0f)
		 * FrictionMultiplier
		 * LateralPerTire;
		Input.StaticScale = Runtime.TireStaticFrictionScale * StaticPerTire;
		Input.WheelIndex = Wheel.ConfigIndex >= 0 ? Wheel.ConfigIndex : 0;
		Input.GroundSurfaceStableKey = 0;
		return Input;
	}

	/** 逐轮轮胎配置合成后的侧向附着系数（FTireModel::LateralFrictionCoefficient 的同一来源）。 */
	float ComputeLateralFrictionCoefficient(
		const FCirrovaVehicleRuntime& Runtime,
		const FCirrovaWheelRuntime& Wheel
	)
	{
		const CirrovaEngine::FCirrovaFrictionCombineInput Input = MakeFrictionCombineInput(Runtime, Wheel);
		const CirrovaEngine::FCirrovaFrictionCombineOutput Combined = CirrovaEngine::CombineFriction(
			Runtime.FrictionCombineMode,
			Input,
			Runtime.FrictionCombinePolicy.Get()
		);
		return Combined.LateralCoefficient;
	}

	/** 逐轮轮胎配置合并后的轮胎模型。 */
	CirrovaEngine::FTireModel MakeTireModel(
		const FCirrovaVehicleRuntime& Runtime,
		const FCirrovaWheelRuntime& Wheel
	)
	{
		const CirrovaEngine::FCirrovaFrictionCombineInput CombineInput = MakeFrictionCombineInput(Runtime, Wheel);
		const CirrovaEngine::FCirrovaFrictionCombineOutput Combined = CirrovaEngine::CombineFriction(
			Runtime.FrictionCombineMode,
			CombineInput,
			Runtime.FrictionCombinePolicy.Get()
		);
		CirrovaEngine::FTireModel Model;
		Model.FrictionCoefficient = Combined.LongitudinalCoefficient;
		Model.LateralFrictionCoefficient = Combined.LateralCoefficient;
		Model.LateralStiffness = Wheel.LateralStiffnessOverride > 0.0f
			? Wheel.LateralStiffnessOverride
			: Runtime.TireLateralStiffness;
		Model.LoadSensitivity = Runtime.TireLoadSensitivity;
		Model.ReferenceLoad = Runtime.TireReferenceLoad;
		Model.RollingResistance = Runtime.TireRollingResistance;
		Model.StaticFrictionScale = Combined.StaticScale;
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
		if (Runtime.ResolvedSettings.IsValid())
		{
			const FCirrovaResolvedWheelSettings* ResolvedWheel =
				FindResolvedWheelSettingsByConfigIndex(*Runtime.ResolvedSettings, Wheel.ConfigIndex);
			if (ResolvedWheel)
			{
				if (!ResolvedWheel->LongitudinalFrictionCurve.IsEmpty())
				{
					Model.LongitudinalFrictionCurve = &ResolvedWheel->LongitudinalFrictionCurve;
				}
				if (!ResolvedWheel->LateralFrictionCurve.IsEmpty())
				{
					Model.LateralFrictionCurve = &ResolvedWheel->LateralFrictionCurve;
				}
			}
		}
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

	bool ApplyTireMaxImpulsePolicy(
		FCirrovaVehicleRuntime& Runtime,
		const int32 WheelIndex,
		const FCirrovaWheelRuntime& Wheel,
		const float DeltaTime,
		const float EffectiveNormalLoad,
		const CirrovaEngine::FTireModel& Model,
		const CirrovaEngine::FTireConstraint& Constraint,
		float& OutLongitudinalLimitN,
		float& OutLateralLimitN
	)
	{
		if (!Runtime.TireMaxImpulsePolicy.IsValid()) { return false; }
		CirrovaEngine::FCirrovaTireMaxImpulseInput Input;
		Input.WheelIndex = WheelIndex;
		Input.DeltaTime = FMath::IsFinite(DeltaTime) ? FMath::Max(DeltaTime, 0.0f) : 0.0f;
		Input.NormalLoadN = FMath::IsFinite(EffectiveNormalLoad) ? FMath::Max(EffectiveNormalLoad, 0.0f) : 0.0f;
		Input.SuspensionImpulseNs = Input.NormalLoadN * Input.DeltaTime;
		Input.CombinedLongitudinalFriction = Model.FrictionCoefficient;
		Input.CombinedLateralFriction = Model.LateralFrictionCoefficient;
		Input.LongitudinalSlipRatio = Wheel.SlipRatio;
		Input.LateralSlipAngleRad = Wheel.RelaxedSlipAngleRad;
		Input.ModelLongitudinalForceLimitN = Constraint.LongitudinalLimit;
		Input.ModelLateralForceLimitN = Constraint.LateralLimit;
		Input.ModelStaticLongitudinalForceLimitN = Constraint.StaticLongitudinalLimit;
		Input.ModelStaticLateralForceLimitN = Constraint.StaticLateralLimit;
		Input.bBraking = Wheel.BrakeSignal > 0.0f
			|| Wheel.BrakeTorqueCapacity > KINDA_SMALL_NUMBER
			|| Wheel.bHandbrakeApplied;
		Input.GroundSurfaceKey = 0;
		const CirrovaEngine::FCirrovaTireMaxImpulseOutput Output =
			Runtime.TireMaxImpulsePolicy->Evaluate(Input);
		if (!FMath::IsFinite(Output.LongitudinalForceLimitN)
			|| !FMath::IsFinite(Output.LateralForceLimitN))
		{
			++Runtime.TirePolicyRejectedCount;
			return false;
		}
		OutLongitudinalLimitN = FMath::Max(Output.LongitudinalForceLimitN, 0.0f);
		OutLateralLimitN = FMath::Max(Output.LateralForceLimitN, 0.0f);
		if (!FMath::IsFinite(OutLongitudinalLimitN) || !FMath::IsFinite(OutLateralLimitN))
		{
			++Runtime.TirePolicyRejectedCount;
			return false;
		}
		return true;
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
		TEXT(">0 = 覆盖地面摩擦系数（用于调试）。"),
		ECVF_Default
	);

	// 重演地面缓存：默认开启，0 强制执行完整世界查询对照。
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
		const bool bAutoHandbrakeConditions = Throttle < 0.02f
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
			if (!FMath::IsFinite(Modulation)) { Modulation = 1.0f; }
			const bool bAbsWheelEnabled = Runtime.ABSEnabledPerWheel.IsValidIndex(Index)
				? Runtime.ABSEnabledPerWheel[Index] != 0
				: Runtime.bEnableABS;
			const bool bAbsActive = bAbsWheelEnabled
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
		if (!FMath::IsFinite(Runtime.TCSModulation)) { Runtime.TCSModulation = 1.0f; }
		bool bDrivenSlip = false;
		if (FMath::Clamp(Runtime.TCSModulation, 0.0f, 1.0f) > 0.0f)
		{
			for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
			{
				const FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
				const bool bDriven = Runtime.DrivenWheels.IsValidIndex(Index)
					&& Runtime.DrivenWheels[Index];
				const bool bTcsParticipates = Runtime.TCSEnabledPerWheel.IsValidIndex(Index)
					? Runtime.TCSEnabledPerWheel[Index] != 0
					: Runtime.bEnableTCS;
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
		if (!Runtime.Graph || !Runtime.Graph->Simulator) { return; }

		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			const FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			const CirrovaContainer::FPortId Port = Runtime.BrakeSignalPorts[Index];
			if (!Port.IsValid()) { continue; }

			// 求解器制动行承担的轮写 0，其余（离地、载荷为零、外力回退）
			// 由一维域转向节摩擦约束承担制动。
			const bool bSolverOwnsBrake = bConstraintCoupling && Wheel.bTireConstraintApplied;
			Runtime.Graph->Simulator->WriteSignal(
				Port,
				bSolverOwnsBrake ? 0.0f : Wheel.BrakeSignal
			);
		}
	}


	bool IsFiniteVector3(const FVector& Vector)
	{
		return FMath::IsFinite(Vector.X) && FMath::IsFinite(Vector.Y) && FMath::IsFinite(Vector.Z);
	}

	/** 接触法线是否可作为车轮支撑面；过滤超坡面与垂直墙面。 */
	bool IsGroundContactNormal(const FVector& Normal, const FVector& ReferenceUp, const float MinCos)
	{
		const FVector UnitNormal = Normal.GetSafeNormal();
		const FVector UnitUp = ReferenceUp.GetSafeNormal();
		if (UnitNormal.IsNearlyZero() || UnitUp.IsNearlyZero()) { return false; }
		const float SafeMinCos = FMath::IsFinite(MinCos) ? FMath::Clamp(MinCos, 0.0f, 1.0f) : MaxContactSlopeCos;
		const float Cos = static_cast<float>(FVector::DotProduct(UnitNormal, UnitUp));
		return FMath::IsFinite(Cos) && Cos >= SafeMinCos;
	}

	/** 显式车轮基：将底盘本地上方向/前向变换到世界并重新正交化；失败时由调用方回退旧轴基。 */
	bool BuildExplicitWheelBasisWorld(
		const FTransform& ChassisToWorld,
		const FCirrovaWheelRuntime& Wheel,
		FVector& OutUp,
		FVector& OutForward,
		FVector& OutRight
	)
	{
		if (!Wheel.bOverrideWheelBasis) { return false; }
		OutUp = ChassisToWorld.TransformVectorNoScale(Wheel.WheelUpLocal).GetSafeNormal();
		OutForward = ChassisToWorld.TransformVectorNoScale(Wheel.WheelForwardLocal).GetSafeNormal();
		if (OutUp.IsNearlyZero() || OutForward.IsNearlyZero()
			|| OutUp.ContainsNaN() || OutForward.ContainsNaN())
		{
			return false;
		}
		OutRight = FVector::CrossProduct(OutUp, OutForward).GetSafeNormal();
		if (OutRight.IsNearlyZero() || OutRight.ContainsNaN()) { return false; }
		OutForward = FVector::CrossProduct(OutRight, OutUp).GetSafeNormal();
		OutUp = FVector::CrossProduct(OutForward, OutRight).GetSafeNormal();
		return !OutUp.IsNearlyZero() && !OutForward.IsNearlyZero() && !OutRight.IsNearlyZero();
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

	/** 接触 LOD 预测结果。 */
	enum class ECirrovaLodPredictionResult : uint8
	{
		Success,
		Detached,
		Invalidated,
	};

	/** 粒子是否处于活跃动态状态（保守判定，仅使用 Chaos ObjectState）。 */
	bool CirrovaLodIsParticleActive(const FCirrovaParticleRef Particle)
	{
		return Particle.IsValid() && FCirrovaPhysicsAdapter::IsParticleDynamic(Particle);
	}

	/** 清空单轮接触 LOD 缓存（不影响当前接触输出与重演缓存）。 */
	void CirrovaLodClearWheelCache(FCirrovaWheelRuntime& Wheel)
	{
		Wheel.bContactCacheValid = false;
		Wheel.CachedContactPoint = FVector::ZeroVector;
		Wheel.CachedContactNormal = FVector::UpVector;
		Wheel.CachedWheelUpWorld = FVector(0.0f, 0.0f, 1.0f);
		Wheel.CachedWheelForwardWorld = FVector(1.0f, 0.0f, 0.0f);
		Wheel.CachedWheelSpinAxisWorld = FVector(0.0f, 1.0f, 0.0f);
		Wheel.CachedGroundProxy = nullptr;
		Wheel.CachedGroundParticle = FCirrovaParticleRef();
		Wheel.bCachedDynamicGround = false;
		Wheel.CachedGroundFriction = 1.0f;
		Wheel.CachedGroundStaticFriction = 1.0f;
		Wheel.bCachedGroundSupportsConstraint = false;
		Wheel.LastFullProbeStep = -1;
	}

	/** 以当前完整探测结果填充接触 LOD 缓存。 */
	void CirrovaLodStoreWheelCacheFromCurrent(
		FCirrovaWheelRuntime& Wheel,
		const int32 StepCounter,
		const bool bDynamicGround
	)
	{
		if (!Wheel.bInContact)
		{
			CirrovaLodClearWheelCache(Wheel);
			return;
		}
		Wheel.bContactCacheValid = true;
		Wheel.CachedContactPoint = Wheel.ContactPoint;
		Wheel.CachedContactNormal = Wheel.ContactNormal;
		Wheel.CachedWheelUpWorld = Wheel.WheelUpWorld;
		Wheel.CachedWheelForwardWorld = Wheel.WheelForwardWorld;
		Wheel.CachedWheelSpinAxisWorld = Wheel.WheelSpinAxisWorld;
		Wheel.CachedGroundProxy = Wheel.GroundProxy;
		// 不跨步保留裸粒子指针；预测时通过代理重新解析，避免悬垂。
		Wheel.CachedGroundParticle = FCirrovaParticleRef();
		Wheel.bCachedDynamicGround = bDynamicGround;
		Wheel.CachedGroundFriction = Wheel.GroundFriction;
		Wheel.CachedGroundStaticFriction = Wheel.GroundStaticFriction;
		Wheel.bCachedGroundSupportsConstraint = Wheel.bGroundSupportsConstraint;
		Wheel.LastFullProbeStep = StepCounter;
	}

	/**
	 * 通用接触预测：使用上次完整探测的接触平面/法线/轮基，
	 * 按探针模式（射线/球/圆柱）在当前轮挂点与悬挂轴下预测接触点。
	 */
	ECirrovaLodPredictionResult CirrovaLodPredictWheelContact(
		const TArray<FCirrovaPhysicsObjectRef>& BlockingObjects,
		const TArray<FCirrovaPhysicsObjectRef>& UnsupportedGroundObjects,
		const FCirrovaParticleRef ChassisParticle,
		const FVector& MountWorld,
		const FVector& SuspensionAxis,
		const bool bForceSuspensionFallback,
		const ECirrovaWheelProbeMode ProbeMode,
		FCirrovaVehicleRuntime& Runtime,
		FCirrovaWheelRuntime& Wheel,
		FVector& OutGroundVelocity
	)
	{
		OutGroundVelocity = FVector::ZeroVector;
		if (!Wheel.bContactCacheValid) { return ECirrovaLodPredictionResult::Detached; }

		const FVector Dir = (-SuspensionAxis).GetSafeNormal();
		const FVector CachedNormal = Wheel.CachedContactNormal.GetSafeNormal();
		if (Dir.IsNearlyZero() || !IsFiniteVector3(Dir)
			|| CachedNormal.IsNearlyZero() || !IsFiniteVector3(CachedNormal))
		{
			return ECirrovaLodPredictionResult::Invalidated;
		}
		const float Denom = static_cast<float>(FVector::DotProduct(Dir, CachedNormal));
		if (!FMath::IsFinite(Denom)) { return ECirrovaLodPredictionResult::Invalidated; }
		if (Denom >= -1.0e-6f) { return ECirrovaLodPredictionResult::Detached; }

		const FVector CachedPoint = Wheel.CachedContactPoint;
		if (!IsFiniteVector3(CachedPoint)) { return ECirrovaLodPredictionResult::Invalidated; }

		IPhysicsProxyBase* CachedProxy = Wheel.CachedGroundProxy;
		if (CachedProxy)
		{
			bool bFound = false;
			for (const FCirrovaPhysicsObjectRef Object : BlockingObjects)
			{
				if (Object.IsValid() && FCirrovaPhysicsAdapter::GetPhysicsObjectProxy(Object) == CachedProxy)
				{
					bFound = true;
					break;
				}
			}
			if (!bFound)
			{
				return ECirrovaLodPredictionResult::Invalidated;
			}
		}

		FCirrovaParticleRef GroundRigid;
		if (Wheel.bCachedDynamicGround)
		{
			if (!CachedProxy)
			{
				return ECirrovaLodPredictionResult::Invalidated;
			}
			GroundRigid = FCirrovaPhysicsAdapter::ResolveRigidParticle(CachedProxy);
			if (!GroundRigid.IsValid()
				|| GroundRigid == ChassisParticle
				|| FCirrovaPhysicsAdapter::GetParticleObjectState(GroundRigid) == ECirrovaObjectState::Static)
			{
				return ECirrovaLodPredictionResult::Invalidated;
			}
		}

		const float RadiusCm = Wheel.Radius * MeterToCentimeter;
		const ECirrovaWheelProbeMode SafeMode =
			static_cast<uint8>(ProbeMode) <= 2 ? ProbeMode : ECirrovaWheelProbeMode::Ray;
		const auto ComputeRayPoint = [&](FVector& OutPoint) -> ECirrovaLodPredictionResult
		{
			const float T = static_cast<float>(FVector::DotProduct(CachedPoint - MountWorld, CachedNormal)) / Denom;
			if (!FMath::IsFinite(T)) { return ECirrovaLodPredictionResult::Invalidated; }
			if (T < 0.0f) { return ECirrovaLodPredictionResult::Detached; }
			OutPoint = MountWorld + Dir * T;
			return IsFiniteVector3(OutPoint)
				? ECirrovaLodPredictionResult::Success
				: ECirrovaLodPredictionResult::Invalidated;
		};

		FVector PredictedPoint = FVector::ZeroVector;
		if (SafeMode == ECirrovaWheelProbeMode::Cylinder)
		{
			const FVector CachedForward = Wheel.CachedWheelForwardWorld.GetSafeNormal();
			const FVector CachedUp = Wheel.CachedWheelUpWorld.GetSafeNormal();
			const FVector CachedSpin = Wheel.CachedWheelSpinAxisWorld.GetSafeNormal();
			const bool bCachedBasisValid =
				!CachedForward.IsNearlyZero() && !CachedUp.IsNearlyZero() && !CachedSpin.IsNearlyZero()
				&& IsFiniteVector3(CachedForward) && IsFiniteVector3(CachedUp) && IsFiniteVector3(CachedSpin);
			if (!bCachedBasisValid)
			{
				const ECirrovaLodPredictionResult RayResult = ComputeRayPoint(PredictedPoint);
				if (RayResult != ECirrovaLodPredictionResult::Success) { return RayResult; }
			}
			else
			{
				const FVector NegNormal = -CachedNormal;
				const float LocalX = static_cast<float>(FVector::DotProduct(NegNormal, CachedForward));
				const float LocalY = static_cast<float>(FVector::DotProduct(NegNormal, CachedSpin));
				const float LocalZ = static_cast<float>(FVector::DotProduct(NegNormal, CachedUp));
				const float Radial = FMath::Sqrt(LocalX * LocalX + LocalZ * LocalZ);
				const float HalfWidthCm = FMath::Max(Wheel.WheelWidth, 0.01f) * 50.0f;
				const float SignY = LocalY > 0.0f ? 1.0f : (LocalY < 0.0f ? -1.0f : 0.0f);
				FVector Support = FVector::ZeroVector;
				if (Radial > 1.0e-6f)
				{
					Support = CachedForward * (RadiusCm * LocalX / Radial)
						+ CachedUp * (RadiusCm * LocalZ / Radial)
						+ CachedSpin * (SignY * HalfWidthCm);
				}
				else
				{
					Support = CachedSpin * (SignY * HalfWidthCm);
				}
				if (!IsFiniteVector3(Support)) { return ECirrovaLodPredictionResult::Invalidated; }
				const FVector ShiftedOrigin = MountWorld + Support;
				const float T = static_cast<float>(
					FVector::DotProduct(CachedPoint - ShiftedOrigin, CachedNormal)
				) / Denom;
				if (!FMath::IsFinite(T)) { return ECirrovaLodPredictionResult::Invalidated; }
				if (T < 0.0f) { return ECirrovaLodPredictionResult::Detached; }
				PredictedPoint = ShiftedOrigin + Dir * T;
				if (!IsFiniteVector3(PredictedPoint)) { return ECirrovaLodPredictionResult::Invalidated; }
			}
		}
		else if (SafeMode == ECirrovaWheelProbeMode::Sphere)
		{
			const float T = (RadiusCm
				+ static_cast<float>(FVector::DotProduct(CachedPoint - MountWorld, CachedNormal))) / Denom;
			if (!FMath::IsFinite(T)) { return ECirrovaLodPredictionResult::Invalidated; }
			if (T < 0.0f) { return ECirrovaLodPredictionResult::Detached; }
			PredictedPoint = MountWorld + Dir * T - CachedNormal * RadiusCm;
			if (!IsFiniteVector3(PredictedPoint)) { return ECirrovaLodPredictionResult::Invalidated; }
		}
		else
		{
			const ECirrovaLodPredictionResult RayResult = ComputeRayPoint(PredictedPoint);
			if (RayResult != ECirrovaLodPredictionResult::Success) { return RayResult; }
		}

		const FVector PredictedCenter = PredictedPoint + CachedNormal * RadiusCm;
		if (!IsFiniteVector3(PredictedCenter)) { return ECirrovaLodPredictionResult::Invalidated; }
		const float RawLength = static_cast<float>(
			FVector::DotProduct(MountWorld - PredictedCenter, SuspensionAxis) * CentimeterToMeter
		);
		if (!FMath::IsFinite(RawLength)) { return ECirrovaLodPredictionResult::Invalidated; }
		// 低于最小压缩长度仍视为接触（钳制），超过最大悬挂行程则判为脱离。
		if (RawLength > Wheel.MaxLength + 1.0e-3f)
		{
			return ECirrovaLodPredictionResult::Detached;
		}

		Wheel.bInContact = true;
		Wheel.ContactPoint = PredictedPoint;
		Wheel.ContactNormal = CachedNormal;
		Wheel.WheelCenter = PredictedCenter;
		Wheel.RaycastLength = FMath::Clamp(RawLength, Wheel.MinLength, Wheel.MaxLength);
		Wheel.GroundFriction = (FMath::IsFinite(Wheel.CachedGroundFriction)
			&& Wheel.CachedGroundFriction >= 0.0f) ? Wheel.CachedGroundFriction : 1.0f;
		Wheel.GroundStaticFriction = (FMath::IsFinite(Wheel.CachedGroundStaticFriction)
			&& Wheel.CachedGroundStaticFriction >= 0.0f)
			? Wheel.CachedGroundStaticFriction
			: Wheel.GroundFriction;
		Wheel.GroundProxy = CachedProxy;
		Wheel.GroundParticle = Wheel.bCachedDynamicGround ? GroundRigid : FCirrovaParticleRef();
		bool bSupportsConstraint = !bForceSuspensionFallback
			&& Wheel.bCachedGroundSupportsConstraint
			&& CachedProxy
			&& FCirrovaPhysicsAdapter::IsSingleParticleProxy(CachedProxy);
		if (bSupportsConstraint)
		{
			for (const FCirrovaPhysicsObjectRef Object : UnsupportedGroundObjects)
			{
				if (Object.IsValid() && FCirrovaPhysicsAdapter::GetPhysicsObjectProxy(Object) == CachedProxy)
				{
					bSupportsConstraint = false;
					break;
				}
			}
		}
		Wheel.bGroundSupportsConstraint = bSupportsConstraint;

		if (Wheel.bCachedDynamicGround && GroundRigid.IsValid())
		{
			const FVector GroundArm = PredictedPoint - FCirrovaPhysicsAdapter::GetParticleLocation(GroundRigid);
			const FVector Velocity = FCirrovaPhysicsAdapter::GetParticleLinearVelocity(GroundRigid)
				+ FVector::CrossProduct(FCirrovaPhysicsAdapter::GetParticleAngularVelocity(GroundRigid), GroundArm);
			OutGroundVelocity = IsFiniteVector3(Velocity) ? Velocity : FVector::ZeroVector;
		}
		Wheel.bPredictedContact = true;
		++Runtime.PredictionCount;
		return ECirrovaLodPredictionResult::Success;
	}

	/** 圆柱探针降级：沿轮轴在 ±(半宽 - 凸半径) 布置两枚球分别扫掠，取最先命中的接触。 */
	bool CirrovaProbeCylinderDoubleSphere(
		const TArray<FCirrovaPhysicsObjectRef>& BlockingObjects,
		const FCirrovaVehicleRuntime& Runtime,
		const FCirrovaWheelRuntime& Wheel,
		const FVector& MountWorld,
		const FVector& SuspensionAxis,
		const FVector& WheelSpinAxis,
		const FVector& SlopeReferenceUp,
		const float LookaheadCm,
		FCirrovaContactHit& OutHit
	)
	{
		OutHit = FCirrovaContactHit();
		const float RadiusCm = Wheel.Radius * MeterToCentimeter;
		const float HalfWidthCm = FMath::Max(Wheel.WheelWidth, 0.01f) * 50.0f;
		const float Fraction = FMath::IsFinite(Runtime.CylinderConvexRadiusFraction)
			? FMath::Clamp(Runtime.CylinderConvexRadiusFraction, 0.0f, 1.0f)
			: 0.1f;
		const float ConvexRadiusCm = Fraction * FMath::Min(RadiusCm, HalfWidthCm);
		const float SphereRadiusCm = FMath::Max(ConvexRadiusCm, 0.5f);
		const float AxialOffsetCm = FMath::Max(HalfWidthCm - SphereRadiusCm, 0.0f);
		constexpr float ProbeMarginCm = 10.0f;
		const FVector SweepEndBase = MountWorld
			- SuspensionAxis * (Wheel.MaxLength * MeterToCentimeter + ProbeMarginCm + LookaheadCm);
		float BestAxialDistance = TNumericLimits<float>::Max();
		bool bHit = false;
		for (int32 SideIndex = 0; SideIndex < 2; ++SideIndex)
		{
			const float SideSign = SideIndex == 0 ? 1.0f : -1.0f;
			const FVector AxialOffset = WheelSpinAxis * (SideSign * AxialOffsetCm);
			const FVector SampleOrigin = MountWorld + AxialOffset;
			const FVector SampleEnd = SweepEndBase + AxialOffset;
			FCirrovaContactHit SweepHit;
			if (!FCirrovaPhysicsAdapter::SphereSweep(
				BlockingObjects,
				SampleOrigin,
				SampleEnd,
				SphereRadiusCm,
				false,
				SweepHit)) { continue; }
			if (!IsFiniteVector3(SweepHit.WorldPosition)
				|| !IsFiniteVector3(SweepHit.WorldNormal)
				|| SweepHit.WorldNormal.IsNearlyZero()
				|| !IsGroundContactNormal(SweepHit.WorldNormal, SlopeReferenceUp, Wheel.MaxSlopeCos)) { continue; }
			const float AxialDistance = FVector::DotProduct(
				SampleOrigin - SweepHit.WorldPosition,
				SuspensionAxis
			);
			if (!FMath::IsFinite(AxialDistance) || AxialDistance >= BestAxialDistance) { continue; }
			BestAxialDistance = AxialDistance;
			bHit = true;
			OutHit = SweepHit;
		}
		return bHit;
	}

	/** 单轮接触解：射线/球体/圆柱包络、接触坐标系、地面材质与相对速度。 */
	void SolveContact(
		const TArray<FCirrovaPhysicsObjectRef>& BlockingObjects,
		const TArray<FCirrovaPhysicsObjectRef>& UnsupportedGroundObjects,
		const FCirrovaSolverRef Solver,
		const FCirrovaParticleRef ChassisParticle,
		const FTransform& ChassisToWorld,
		const FVector& ChassisUp,
		const FVector& LinearVelocity,
		const FVector& AngularVelocity,
		const FVector& CenterOfMass,
		const bool bForceSuspensionFallback,
		FCirrovaVehicleRuntime& Runtime,
		const float SimDeltaTime,
		FCirrovaWheelRuntime& Wheel,
		const int32 WheelIndex
	)
	{
		const FVector MountWorld = ChassisToWorld.TransformPosition(Wheel.MountLocation);
		const ECirrovaWheelProbeMode ProbeMode =
			static_cast<uint8>(Wheel.EffectiveProbeMode) <= 2
				? Wheel.EffectiveProbeMode
				: ECirrovaWheelProbeMode::Cylinder;
		const FVector SlopeReferenceUp =
			!Runtime.EffectiveWorldUp.IsNearlyZero()
				? Runtime.EffectiveWorldUp
				: ChassisUp;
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
		FVector ExplicitUp0 = ChassisToWorld.GetUnitAxis(EAxis::Z);
		FVector ExplicitForward0 = ChassisToWorld.GetUnitAxis(ForwardAxis);
		FVector ExplicitRight0 = ChassisToWorld.GetUnitAxis(EAxis::Y);
		const bool bExplicitBasis = BuildExplicitWheelBasisWorld(
			ChassisToWorld,
			Wheel,
			ExplicitUp0,
			ExplicitForward0,
			ExplicitRight0
		);
		const FVector SteeredExplicitForward = SteeringRotation.RotateVector(ExplicitForward0).GetSafeNormal();
		const FVector SteeredExplicitRight = SteeringRotation.RotateVector(ExplicitRight0).GetSafeNormal();
		const FVector SteeredExplicitUp = SteeringRotation.RotateVector(ExplicitUp0).GetSafeNormal();
		const FVector WheelSpinAxis = bExplicitBasis
			? SteeredExplicitRight
			: SteeringRotation.RotateVector(ChassisToWorld.GetUnitAxis(SpinAxis)).GetSafeNormal();
		Wheel.WheelSpinAxisWorld = WheelSpinAxis;
		Wheel.WheelUpWorld = bExplicitBasis
			? SteeredExplicitUp
			: SteeringRotation.RotateVector(ChassisToWorld.GetUnitAxis(EAxis::Z)).GetSafeNormal();
		Wheel.WheelForwardWorld = bExplicitBasis
			? SteeredExplicitForward
			: SteeringRotation.RotateVector(ChassisToWorld.GetUnitAxis(ForwardAxis)).GetSafeNormal();

		Wheel.bInContact = false;
		Wheel.GroundProxy = nullptr;
		Wheel.GroundParticle = FCirrovaParticleRef();
		Wheel.bTwoBodyTireConstraintActive = false;
		Wheel.bGroundSupportsConstraint = false;
		Wheel.bCylinderProbeApproximate = false;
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
			bool bCachedProxyStillPresent = Wheel.ResimGroundProxy == nullptr;
			if (!bCachedProxyStillPresent)
			{
				for (const FCirrovaPhysicsObjectRef Object : BlockingObjects)
				{
					if (Object.IsValid()
						&& FCirrovaPhysicsAdapter::GetPhysicsObjectProxy(Object) == Wheel.ResimGroundProxy)
					{
						bCachedProxyStillPresent = true;
						break;
					}
				}
			}
			const float Denom = -FVector::DotProduct(SuspensionAxis, Wheel.ResimGroundNormal);
			if (!bCachedProxyStillPresent
				|| Wheel.ResimGroundCacheAge > 8
				|| FMath::Abs(Denom) < 1.0e-4f
				|| !IsFiniteVector3(Wheel.ResimGroundPoint)
				|| !IsFiniteVector3(Wheel.ResimGroundNormal))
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
						&& FCirrovaPhysicsAdapter::IsSingleParticleProxy(Wheel.GroundProxy);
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
		if (bResolvedByCache)
		{
			Wheel.bPredictedContact = false;
			Wheel.bForceFullProbe = false;
			CirrovaLodStoreWheelCacheFromCurrent(Wheel, Runtime.ProbeStepCounter, false);
		}
		const int32 RawProbeInterval = Wheel.ProbeIntervalOverride >= 0
			? Wheel.ProbeIntervalOverride
			: (Runtime.bProbeActive ? Runtime.ActiveProbeInterval : Runtime.InactiveProbeInterval);
		const int32 ProbeInterval = FMath::Clamp(RawProbeInterval, 0, 1000);
		bool bFullProbeScheduled = Wheel.bForceFullProbe
			|| ProbeInterval == 1
			|| (ProbeInterval > 0 && ((Runtime.ProbeStepCounter + WheelIndex) % ProbeInterval) == 0);
		if (!bFullProbeScheduled
			&& Runtime.PredictionMaxAgeSteps > 0
			&& Wheel.bContactCacheValid
			&& Wheel.LastFullProbeStep >= 0
			&& Runtime.ProbeStepCounter - Wheel.LastFullProbeStep > Runtime.PredictionMaxAgeSteps)
		{
			bFullProbeScheduled = true;
		}
		if (!bFullProbeScheduled && Runtime.bResimulating && !Wheel.bContactCacheValid)
		{
			// 重演帧：重演缓存与预测缓存均不可用时回退完整查询，保持轨迹一致。
			bFullProbeScheduled = true;
		}
		bool bFullProbeExecuted = false;
		bool bHitDynamicGround = false;
		if (!bResolvedByCache && !bFullProbeScheduled)
		{
			if (bRaycastsEnabled && Wheel.bContactCacheValid)
			{
				FVector PredictedGroundVelocity = FVector::ZeroVector;
				const ECirrovaLodPredictionResult PredictionResult = CirrovaLodPredictWheelContact(
					BlockingObjects,
					UnsupportedGroundObjects,
					ChassisParticle,
					MountWorld,
					SuspensionAxis,
					bForceSuspensionFallback,
					ProbeMode,
					Runtime,
					Wheel,
					PredictedGroundVelocity
				);
				if (PredictionResult == ECirrovaLodPredictionResult::Success)
				{
					GroundVelocity = PredictedGroundVelocity;
				}
				else if (PredictionResult == ECirrovaLodPredictionResult::Invalidated)
				{
					Wheel.bInContact = false;
					Wheel.bPredictedContact = false;
					CirrovaLodClearWheelCache(Wheel);
					Wheel.bForceFullProbe = true;
					++Runtime.PredictionInvalidatedCount;
				}
				else
				{
					Wheel.bInContact = false;
					Wheel.bPredictedContact = false;
				}
			}
			else
			{
				Wheel.bPredictedContact = false;
				++Runtime.SkippedNoContactCount;
				if (!bRaycastsEnabled)
				{
					Wheel.bContactCacheValid = false;
				}
			}
		}
		if (bRaycastsEnabled && !BlockingObjects.IsEmpty() && !bResolvedByCache && bFullProbeScheduled)
		{
			bFullProbeExecuted = true;
			++Runtime.FullProbeCount;
			bool bHit = false;
			FCirrovaContactHit Hit;

			if (ProbeMode == ECirrovaWheelProbeMode::Cylinder)
			{
				// 真凸包圆柱扫掠；仅在形状参数非法/凸包构造失败时降级双球并计数。
				const float RadiusCm = Wheel.Radius * MeterToCentimeter;
				const float HalfHeightCm = FMath::Max(Wheel.WheelWidth, 0.01f) * 50.0f;
				const float Fraction = FMath::IsFinite(Runtime.CylinderConvexRadiusFraction)
					? FMath::Clamp(Runtime.CylinderConvexRadiusFraction, 0.0f, 1.0f)
					: 0.1f;
				FVector ProbeSpinAxis = WheelSpinAxis.GetSafeNormal();
				if (!IsFiniteVector3(ProbeSpinAxis) || ProbeSpinAxis.IsNearlyZero())
				{
					ProbeSpinAxis = FVector::RightVector;
				}
				const FVector ReferenceAxis = FMath::Abs(ProbeSpinAxis.Z) < 0.999
					? FVector::UpVector
					: FVector::ForwardVector;
				FVector BasisX = FVector::CrossProduct(ReferenceAxis, ProbeSpinAxis).GetSafeNormal();
				if (!IsFiniteVector3(BasisX) || BasisX.IsNearlyZero())
				{
					BasisX = FVector::CrossProduct(FVector::ForwardVector, ProbeSpinAxis).GetSafeNormal();
				}
				const FQuat ProbeRotation = FRotationMatrix::MakeFromXZ(BasisX, ProbeSpinAxis).ToQuat();
				const FTransform ProbeStart(ProbeRotation, MountWorld);
				const float ProbeEndpointDistance =
					Wheel.MaxLength * MeterToCentimeter
					+ FMath::Max(0.0f, Wheel.Radius * MeterToCentimeter * 0.5f)
					+ 10.0f
					+ LookaheadCm;
				const FVector ProbeEnd = MountWorld - SuspensionAxis * ProbeEndpointDistance;
				bool bDegraded = false;
				if (FCirrovaPhysicsAdapter::ConvexHullCylinderSweep(
					BlockingObjects,
					ProbeStart,
					ProbeEnd,
					RadiusCm,
					HalfHeightCm,
					Runtime.CylinderConvexSides,
					Fraction,
					false,
					Hit,
					bDegraded)
					&& IsFiniteVector3(Hit.WorldPosition)
					&& IsFiniteVector3(Hit.WorldNormal)
					&& !Hit.WorldNormal.IsNearlyZero()
					&& IsGroundContactNormal(Hit.WorldNormal, SlopeReferenceUp, Wheel.MaxSlopeCos))
				{
					bHit = true;
					Wheel.bCylinderProbeApproximate = false;
				}
				else
				{
					bHit = false;
					Hit = FCirrovaContactHit();
					if (bDegraded)
					{
						++Runtime.CylinderProbeFallbackCount;
						Wheel.bCylinderProbeApproximate = true;
						FCirrovaContactHit FallbackHit;
						if (CirrovaProbeCylinderDoubleSphere(
							BlockingObjects,
							Runtime,
							Wheel,
							MountWorld,
							SuspensionAxis,
							WheelSpinAxis,
							SlopeReferenceUp,
							LookaheadCm,
							FallbackHit))
						{
							bHit = true;
							Hit = FallbackHit;
						}
					}
				}
			}
			else if (ProbeMode == ECirrovaWheelProbeMode::Sphere)
			{
				// 球体扫掠：从轮心最高位置上方开始，覆盖整个悬挂行程。
				const float RadiusCm = Wheel.Radius * MeterToCentimeter;
				constexpr float ProbeMarginCm = 10.0f;
				const FVector SweepEnd = MountWorld
					- SuspensionAxis * (Wheel.MaxLength * MeterToCentimeter + ProbeMarginCm + LookaheadCm);
				FCirrovaContactHit SweepHit;
				bHit = FCirrovaPhysicsAdapter::SphereSweep(
					BlockingObjects,
					MountWorld,
					SweepEnd,
					RadiusCm,
					false,
					SweepHit
				);
				if (bHit)
				{
					// 初始重叠时位置/法线未初始化；此时回退射线。
					if (!IsFiniteVector3(SweepHit.WorldPosition)
						|| !IsFiniteVector3(SweepHit.WorldNormal)
						|| SweepHit.WorldNormal.IsNearlyZero()
						|| !IsGroundContactNormal(SweepHit.WorldNormal, SlopeReferenceUp, Wheel.MaxSlopeCos))
					{
						bHit = false;
					}
					else
					{
						Hit = SweepHit;
					}
				}
			}

			// 扫掠未命中（深度压缩/陡峭边缘）时回退到零厚度射线。
			if (!bHit)
			{
				FCirrovaContactHit RayHit;
				bHit = FCirrovaPhysicsAdapter::LineTrace(
					BlockingObjects,
					MountWorld,
					TraceEnd,
					false,
					RayHit
				);
				if (bHit)
				{
					if (!IsFiniteVector3(RayHit.WorldPosition)
						|| !IsFiniteVector3(RayHit.WorldNormal)
						|| !IsGroundContactNormal(RayHit.WorldNormal, SlopeReferenceUp, Wheel.MaxSlopeCos))
					{
						bHit = false;
					}
					else
					{
						Hit = RayHit;
					}
				}
			}

			// 自命中防护：忽略拥有者组件，并排除命中底盘自身粒子的情况。
			if (bHit && Hit.Actor == ChassisParticle) { bHit = false; }

			Wheel.bInContact = bHit;
			if (Wheel.bInContact)
			{
				Wheel.ContactPoint = Hit.WorldPosition;
				Wheel.ContactNormal = Hit.WorldNormal.GetSafeNormal();
				if (Wheel.ContactNormal.IsNearlyZero()) { Wheel.ContactNormal = ChassisUp; }

				FCirrovaPhysicsAdapter::ResolveSurfaceFriction(
					Hit,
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
				Wheel.GroundProxy = FCirrovaPhysicsAdapter::GetParticlePhysicsProxy(Hit.Actor);
				Wheel.GroundParticle = FCirrovaParticleRef();
				if (Hit.Actor.IsValid() && Hit.Actor != ChassisParticle)
				{
					const ECirrovaObjectState GroundState =
						FCirrovaPhysicsAdapter::GetParticleObjectState(Hit.Actor);
					if (GroundState != ECirrovaObjectState::Invalid
						&& GroundState != ECirrovaObjectState::Static)
					{
						Wheel.GroundParticle = Hit.Actor;
					}
				}
				const bool bClusterGround = Hit.Actor.IsValid()
					&& FCirrovaPhysicsAdapter::IsClusterGroundParticle(Hit.Actor, Solver);
				Wheel.bGroundSupportsConstraint = !bForceSuspensionFallback
					&& Wheel.GroundProxy
					&& FCirrovaPhysicsAdapter::IsSingleParticleProxy(Wheel.GroundProxy)
					&& !bClusterGround;
				if (Wheel.bGroundSupportsConstraint && Wheel.GroundProxy)
				{
					for (const FCirrovaPhysicsObjectRef Object : UnsupportedGroundObjects)
					{
						if (Object.IsValid()
							&& FCirrovaPhysicsAdapter::GetPhysicsObjectProxy(Object) == Wheel.GroundProxy)
						{
							Wheel.bGroundSupportsConstraint = false;
							break;
						}
					}
				}

				// 动态地面：接触点速度叠加地面刚体的平动与转动贡献。
				bool bDynamicGround = false;
				if (Hit.Actor.IsValid())
				{
					const ECirrovaObjectState GroundState =
						FCirrovaPhysicsAdapter::GetParticleObjectState(Hit.Actor);
					if (GroundState != ECirrovaObjectState::Invalid)
					{
						bDynamicGround = GroundState != ECirrovaObjectState::Static;
						bHitDynamicGround = bDynamicGround;
						const FVector GroundArm = Wheel.ContactPoint
							- FCirrovaPhysicsAdapter::GetParticleLocation(Hit.Actor);
						GroundVelocity =
							FCirrovaPhysicsAdapter::GetParticleLinearVelocity(Hit.Actor)
							+ FVector::CrossProduct(
								FCirrovaPhysicsAdapter::GetParticleAngularVelocity(Hit.Actor),
								GroundArm
							);
						if (!IsFiniteVector3(GroundVelocity)) { GroundVelocity = FVector::ZeroVector; }
					}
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
		if (bFullProbeScheduled && !bResolvedByCache)
		{
			Wheel.bForceFullProbe = false;
			Wheel.bPredictedContact = false;
			if (bFullProbeExecuted)
			{
				if (Wheel.bInContact)
				{
					CirrovaLodStoreWheelCacheFromCurrent(
						Wheel,
						Runtime.ProbeStepCounter,
						bHitDynamicGround
					);
				}
				else
				{
					CirrovaLodClearWheelCache(Wheel);
				}
			}
			else
			{
				CirrovaLodClearWheelCache(Wheel);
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

		const FVector ForwardBase = bExplicitBasis
			? SteeredExplicitForward
			: SteeringRotation.RotateVector(ChassisToWorld.GetUnitAxis(ForwardAxis));
		FVector Forward = (ForwardBase - Wheel.ContactNormal * FVector::DotProduct(ForwardBase, Wheel.ContactNormal))
			.GetSafeNormal();
		if (Forward.IsNearlyZero())
		{
			Forward = bExplicitBasis ? SteeredExplicitForward : ChassisToWorld.GetUnitAxis(ForwardAxis);
			if (Forward.IsNearlyZero()) { Forward = ForwardBase; }
		}
		if (Wheel.bReverseDirection) { Forward = -Forward; }
		Wheel.LongitudinalAxis = Forward;
		Wheel.LateralAxis = FVector::CrossProduct(Wheel.ContactNormal, Forward).GetSafeNormal();
		if (Wheel.LateralAxis.IsNearlyZero())
		{
			Wheel.LateralAxis = bExplicitBasis
				? SteeredExplicitRight
				: ChassisToWorld.GetUnitAxis(EAxis::Y);
		}
		Wheel.WheelForwardWorld = ForwardBase;
		Wheel.WheelUpWorld = bExplicitBasis
			? SteeredExplicitUp
			: SteeringRotation.RotateVector(ChassisToWorld.GetUnitAxis(EAxis::Z)).GetSafeNormal();
		Wheel.WheelSpinAxisWorld = WheelSpinAxis;

		const FVector PositionOffset = Wheel.ForceOffsetCm;
		const FVector ApplicationPoint = Wheel.ContactPoint
			+ Wheel.LongitudinalAxis * PositionOffset.X
			+ Wheel.LateralAxis * PositionOffset.Y
			+ Wheel.ContactNormal * PositionOffset.Z;
		Wheel.ForceApplicationPoint = IsFiniteVector3(ApplicationPoint) ? ApplicationPoint : Wheel.ContactPoint;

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

	/**
	 * 按粒子真实质量/逆惯量与力臂计算单轮弹簧有效质量，并按模式刷新基础 k/c。
	 * Raw 模式下 ConvertSpringToStiffnessDamping 直接返回原始刚度/阻尼。
	 */
	void CirrovaRefreshWheelSpringFromParticle(
		const FCirrovaParticleRef Particle,
		FCirrovaWheelRuntime& Wheel,
		const float FallbackMassKg
	)
	{
		const float SettingsMassKg = (FMath::IsFinite(FallbackMassKg) && FallbackMassKg > 0.0f)
			? FallbackMassKg
			: ((FMath::IsFinite(Wheel.EffectiveMassKg) && Wheel.EffectiveMassKg > 0.0f)
				? Wheel.EffectiveMassKg : 1.0f);

		bool bMassFromParticle = false;
		float ComputedMassKg = 0.0f;
		const FCirrovaParticleMassProperties MassProperties =
			FCirrovaPhysicsAdapter::GetParticleMassProperties(Particle);
		const float ParticleMassKg = MassProperties.MassKg;
		if (FMath::IsFinite(ParticleMassKg) && ParticleMassKg > 0.0f)
		{
			const FVector ParticleInvI = MassProperties.InverseInertia;
			const float InvIScale = 1.0e4f; // kg^-1 cm^-2 → kg^-1 m^-2
			float InvIMatrix[9] = {
				static_cast<float>(ParticleInvI.X) * InvIScale, 0.0f, 0.0f,
				0.0f, static_cast<float>(ParticleInvI.Y) * InvIScale, 0.0f,
				0.0f, 0.0f, static_cast<float>(ParticleInvI.Z) * InvIScale
			};
			bool bInvIFinite = true;
			for (int32 Index = 0; Index < 9; ++Index)
			{
				if (!FMath::IsFinite(InvIMatrix[Index])) { bInvIFinite = false; break; }
			}

			FVector ForcePointLocalCm = Wheel.MountLocation
				- Wheel.SuspensionAxis * (FMath::Max(Wheel.CurrentLength, 0.0f) * MeterToCentimeter);
			if (Wheel.SuspensionForcePointMode == ECirrovaSuspensionForcePointMode::FixedBodyPoint
				&& IsFiniteVector3(Wheel.SuspensionForcePointLocalCm))
			{
				ForcePointLocalCm = Wheel.SuspensionForcePointLocalCm;
			}
			const FVector ComLocal = MassProperties.CenterOfMass;
			const FVector ArmLocalCm = ForcePointLocalCm
				- FVector(static_cast<float>(ComLocal.X), static_cast<float>(ComLocal.Y), static_cast<float>(ComLocal.Z));
			const FVector ArmLocalM = ArmLocalCm * CentimeterToMeter;
			FVector AxisLocal = Wheel.SuspensionAxis.GetSafeNormal();
			if (AxisLocal.IsNearlyZero()) { AxisLocal = FVector::UpVector; }
			// 逆惯量在质量主轴系；将力臂与轴旋转到质量局部系后计算。
			const FVector ArmInInertiaFrame =
				FCirrovaPhysicsAdapter::UnrotateParticleMassFrameVector(Particle, ArmLocalM);
			const FVector AxisInInertiaFrame =
				FCirrovaPhysicsAdapter::UnrotateParticleMassFrameVector(Particle, AxisLocal);
			const float ArmArray[3] = {
				static_cast<float>(ArmInInertiaFrame.X),
				static_cast<float>(ArmInInertiaFrame.Y),
				static_cast<float>(ArmInInertiaFrame.Z)
			};
			const float AxisArray[3] = {
				static_cast<float>(AxisInInertiaFrame.X),
				static_cast<float>(AxisInInertiaFrame.Y),
				static_cast<float>(AxisInInertiaFrame.Z)
			};
			if (bInvIFinite && IsFiniteVector3(ArmLocalM) && IsFiniteVector3(AxisLocal))
			{
				ComputedMassKg = CirrovaEngine::ComputeEffectiveMassKg(
					ParticleMassKg,
					InvIMatrix,
					ArmArray,
					AxisArray
				);
				bMassFromParticle = FMath::IsFinite(ComputedMassKg) && ComputedMassKg > 0.0f;
			}
		}
		if (!bMassFromParticle || !FMath::IsFinite(ComputedMassKg) || ComputedMassKg <= 0.0f)
		{
			ComputedMassKg = SettingsMassKg;
			bMassFromParticle = false;
		}

		float NewStiffness = 0.0f;
		float NewDamping = 0.0f;
		CirrovaEngine::ConvertSpringToStiffnessDamping(
			Wheel.SpringSettings,
			ComputedMassKg,
			NewStiffness,
			NewDamping
		);
		if (!FMath::IsFinite(NewStiffness) || NewStiffness < 0.0f)
		{
			NewStiffness = FMath::IsFinite(Wheel.SuspensionStiffness) ? FMath::Max(Wheel.SuspensionStiffness, 0.0f) : 0.0f;
		}
		if (!FMath::IsFinite(NewDamping) || NewDamping < 0.0f)
		{
			NewDamping = FMath::IsFinite(Wheel.SuspensionDamping) ? FMath::Max(Wheel.SuspensionDamping, 0.0f) : 0.0f;
		}
		Wheel.EffectiveMassKg = ComputedMassKg;
		Wheel.SpringStiffnessNPerM = NewStiffness;
		Wheel.SpringDampingNsPerM = NewDamping;
		Wheel.SuspensionStiffness = NewStiffness;
		Wheel.SuspensionDamping = NewDamping;
		Wheel.bSpringMassFromParticle = bMassFromParticle;
	}

	/** 解析单轮悬挂支撑力作用点（世界 cm）；非法配置回退轮心。 */
	FVector CirrovaResolveSuspensionForcePointWorld(
		const FTransform& ChassisToWorld,
		const FCirrovaWheelRuntime& Wheel
	)
	{
		const FVector SafeWheelCenter = IsFiniteVector3(Wheel.WheelCenter) ? Wheel.WheelCenter : FVector::ZeroVector;
		switch (Wheel.SuspensionForcePointMode)
		{
		case ECirrovaSuspensionForcePointMode::ContactPoint:
			if (Wheel.bInContact && IsFiniteVector3(Wheel.ContactPoint))
			{
				return Wheel.ContactPoint;
			}
			return SafeWheelCenter;
		case ECirrovaSuspensionForcePointMode::FixedBodyPoint:
		{
			if (IsFiniteVector3(Wheel.SuspensionForcePointLocalCm))
			{
				const FVector WorldPoint = ChassisToWorld.TransformPosition(Wheel.SuspensionForcePointLocalCm);
				if (IsFiniteVector3(WorldPoint)) { return WorldPoint; }
			}
			return SafeWheelCenter;
		}
		case ECirrovaSuspensionForcePointMode::WheelCenter:
		default:
			return SafeWheelCenter;
		}
	}

	/** 读回原生悬挂约束的求解长度，并按求解器步长与位置迭代数刷新刚度/阻尼（含几何补偿）。 */
	void RefreshSuspensionConstraints(
		FCirrovaVehicleRuntime& Runtime,
		const FCirrovaSolverRef Solver,
		float SolverDeltaTime,
		const FTransform& ChassisToWorld,
		const FVector& ChassisUp
	)
	{
		const int32 PositionIterations = FCirrovaPhysicsAdapter::GetSolverPositionIterations(Solver);
		if (PositionIterations <= 0) { return; }

		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			if (!Wheel.bUseSuspensionConstraint || !Wheel.SuspensionConstraint.IsValid()) { continue; }

			// 弹簧在每次位置迭代中完整施加，按迭代数折算；刚度按行程曲线与渐进限位刷新，
			// 阻尼按压缩/回弹方向选择，保持有效刚度/阻尼与适配层模型一致。
			// 几何补偿打开时按当前悬挂轴与接触法线夹角把基础 k/c 除以 cosAlpha。
			const float Compression = FMath::Max(Wheel.Compression, 0.0f);
			const float CosAlpha = Wheel.bUseGeometryCompensation
				? ComputeSuspensionGeometryCosAlpha(ChassisToWorld, Wheel, ChassisUp)
				: 1.0f;
			const float EffectiveStiffness = EvaluateCompensatedSuspensionStiffness(Wheel, Compression, CosAlpha);
			const float EffectiveDamping = SelectCompensatedSuspensionDamping(
				Wheel,
				Wheel.CompressionVelocity,
				CosAlpha
			);
			FCirrovaSuspensionResults Results;
			if (!FCirrovaPhysicsAdapter::UpdateSuspensionConstraint(
				Solver,
				Wheel.SuspensionConstraint,
				PositionIterations,
				EffectiveStiffness,
				EffectiveDamping,
				SolverDeltaTime,
				Results))
			{
				Wheel.ConstraintLength = 0.0f;
				Wheel.bConstraintLengthValid = false;
				Wheel.ConstraintPushOut = FVector::ZeroVector;
				Wheel.ConstraintHardStopPushOut = FVector::ZeroVector;
				Wheel.bConstraintPushOutValid = false;
				continue;
			}

			if (Wheel.bInContact && Wheel.bGroundSupportsConstraint
				&& FMath::IsFinite(Results.Length))
			{
				// Results.Length 是相对静止轮心的有符号位移（cm）：压缩为负、伸展为正；
				// 还原为弹簧长度 rest_length + 位移。
				Wheel.ConstraintLength =
					Wheel.RestLength + static_cast<float>(Results.Length) * CentimeterToMeter;
				Wheel.bConstraintLengthValid = true;
				Wheel.ConstraintPushOut = IsFiniteVector3(Results.NetPushOut)
					? Results.NetPushOut : FVector::ZeroVector;
				Wheel.ConstraintHardStopPushOut = IsFiniteVector3(Results.HardStopNetPushOut)
					? Results.HardStopNetPushOut : FVector::ZeroVector;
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

	/** 由压缩量与压缩速度得到悬挂法向力；原生约束模式下长度取约束求解值（含几何补偿与预载长度）。 */
	void ResolveSuspensionLoad(
		FCirrovaWheelRuntime& Wheel,
		float DeltaTime,
		const FTransform& ChassisToWorld,
		const FVector& ChassisUp
	)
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

		const float CosAlpha = Wheel.bUseGeometryCompensation
			? ComputeSuspensionGeometryCosAlpha(ChassisToWorld, Wheel, ChassisUp)
			: 1.0f;

		float Force = 0.0f;
		if (bUseConstraintLength && Wheel.bConstraintPushOutValid && DeltaTime > KINDA_SMALL_NUMBER)
		{
			// NetPushOut 是位置求解累积的 kg·cm 修正量；等价法向力 = 修正量 / dt²，换算为 N 乘以 0.01。
			// 该值包含弹簧、阻尼、行程曲线与硬限位；预载（力预载 + 预载长度等效力）由适配层显式叠加。
			const FVector PushOut = Wheel.ConstraintPushOut + Wheel.ConstraintHardStopPushOut;
			const float NormalPushOut = FVector::DotProduct(PushOut, Wheel.ContactNormal);
			const float PreloadLengthForce = ComputeSuspensionPreloadLengthForce(Wheel, Compression, CosAlpha);
			Force = NormalPushOut / (DeltaTime * DeltaTime) * 0.01f
				+ Wheel.SuspensionPreload
				+ PreloadLengthForce;
			if (!FMath::IsFinite(Force) || Force < 0.0f) { Force = 0.0f; }
		}
		else if (Wheel.bInContact)
		{
			// 外力回退：与原生约束相同的曲线、渐进限位、分向阻尼、几何补偿与预载。
			const float EffectiveStiffness = EvaluateCompensatedSuspensionBaseStiffness(
				Wheel,
				Compression,
				CosAlpha
			);
			const float EffectiveDamping = SelectCompensatedSuspensionDamping(
				Wheel,
				CompressionVelocity,
				CosAlpha
			);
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
			Force += ComputeSuspensionPreloadLengthForce(Wheel, Compression, CosAlpha);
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
		Wheel.SuspensionForcePointWorld = CirrovaResolveSuspensionForcePointWorld(ChassisToWorld, Wheel);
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

		// 原生悬挂约束已承担弹簧/阻尼/曲线/渐进限位；力预载与预载长度等效力由适配层沿悬挂轴外部施加。
		const bool bConstraintSupportsLoad =
			Wheel.bUseSuspensionConstraint && Wheel.bGroundSupportsConstraint && Wheel.bConstraintLengthValid;
		float AppliedSuspension = Wheel.SuspensionForce;
		if (bConstraintSupportsLoad)
		{
			const float CosAlpha = Wheel.bUseGeometryCompensation
				? ComputeSuspensionGeometryCosAlpha(ChassisToWorld, Wheel, ChassisUp)
				: 1.0f;
			AppliedSuspension = Wheel.SuspensionPreload
				+ ComputeSuspensionPreloadLengthForce(Wheel, Wheel.Compression, CosAlpha);
		}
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
		Wheel.bTirePolicyApplied = false;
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
		const bool bConstraintValid = FMath::IsFinite(Constraint.LongitudinalLimit)
			&& FMath::IsFinite(Constraint.LateralLimit)
			&& FMath::IsFinite(Constraint.StaticLongitudinalLimit)
			&& FMath::IsFinite(Constraint.StaticLateralLimit)
			&& FMath::IsFinite(Constraint.LateralForce)
			&& FMath::IsFinite(Constraint.RollingForce);
		if (bConstraintValid)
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
		float PolicyLongLimitN = 0.0f;
		float PolicyLatLimitN = 0.0f;
		if (bConstraintValid && ApplyTireMaxImpulsePolicy(
			Runtime,
			WheelIndex,
			Wheel,
			SubDeltaTime,
			EffectiveNormalLoad,
			Model,
			Constraint,
			PolicyLongLimitN,
			PolicyLatLimitN))
		{
			Wheel.bTirePolicyApplied = true;
			Wheel.FrictionForceLimit = FMath::Max(PolicyLongLimitN, 0.0f);
			Wheel.PendingFrictionForceLimit = Wheel.FrictionForceLimit;
			Wheel.LateralForceLimit = FMath::Max(PolicyLatLimitN, 0.0f);
			const float PrePolicyLongitudinal = Wheel.TireForces.Longitudinal;
			Wheel.TireForces.Longitudinal = FMath::Clamp(
				Wheel.TireForces.Longitudinal,
				-Wheel.FrictionForceLimit,
				Wheel.FrictionForceLimit);
			Wheel.TireForces.Lateral = FMath::Clamp(
				Wheel.TireForces.Lateral,
				-Wheel.LateralForceLimit,
				Wheel.LateralForceLimit);
			Wheel.TireForces.WheelTorque -=
				(Wheel.TireForces.Longitudinal - PrePolicyLongitudinal) * Wheel.Radius;
		}
		Wheel.WheelTorque = Wheel.TireForces.WheelTorque;

		Wheel.TireFrictionLongitudinal = Wheel.TireForces.Longitudinal - Wheel.RollingResistance;
		Wheel.TireFrictionLateral = Wheel.TireForces.Lateral;
		const float NormalizedLongitudinal = Wheel.FrictionForceLimit > KINDA_SMALL_NUMBER
			? Wheel.TireFrictionLongitudinal / Wheel.FrictionForceLimit
			: 0.0f;
		const float NormalizedLateral = Wheel.LateralForceLimit > KINDA_SMALL_NUMBER
			? Wheel.TireFrictionLateral / Wheel.LateralForceLimit
			: 0.0f;
		const float Utilization = FMath::Sqrt(
			FMath::Square(NormalizedLongitudinal)
			+ FMath::Square(NormalizedLateral)
		);
		Wheel.FrictionUtilization = FMath::IsFinite(Utilization) ? Utilization : 0.0f;

		Wheel.TireForce += Wheel.LongitudinalAxis * Wheel.TireForces.Longitudinal
			+ Wheel.LateralAxis * Wheel.TireForces.Lateral;

		if (Runtime.Graph && Runtime.Graph->Simulator && Wheel.ShaftPort.IsValid())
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
		const FCirrovaParticleRef Particle
	)
	{
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			const bool bBoundToOwner = Container.IsBoundToOwner(Wheel.TireConstraintIndex, VehicleId);
			const bool bBoundToParticle = FCirrovaPhysicsAdapter::IsWheelConstraintBoundToParticle(
				Container,
				Wheel.TireConstraintIndex,
				Particle
			);
			if (bBoundToOwner && bBoundToParticle) { continue; }
			if (bBoundToOwner) { Container.ReleaseConstraint(Wheel.TireConstraintIndex); }
			Wheel.TireConstraintIndex = FCirrovaPhysicsAdapter::AcquireWheelConstraint(
				Container,
				Particle,
				VehicleId
			);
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
		Wheel.GroundReactionImpulseLongitudinal = 0.0f;
		Wheel.GroundReactionImpulseLateral = 0.0f;
		Wheel.FrictionForceLimit = Wheel.PendingFrictionForceLimit;
		Wheel.FrictionUtilization = 0.0f;
		Wheel.LongitudinalImpulse = 0.0f;
		Wheel.LateralImpulse = 0.0f;
		Wheel.ImpulseWindow = 0.0f;
		Wheel.ConstraintWheelInverseMass = 0.0f;
		Wheel.bWheelLocked = false;
		Wheel.TireGroupOmegaRad = 0.0f;
		Wheel.TireGroupAngularImpulseKgCm2s = 0.0f;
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
		Wheel.TireGroupOmegaRad = FMath::IsFinite(Results.GroupOmegaRad) ? Results.GroupOmegaRad : 0.0f;
		Wheel.TireGroupAngularImpulseKgCm2s = FMath::IsFinite(Results.GroupAngularImpulseKgCm2s)
			? Results.GroupAngularImpulseKgCm2s
			: 0.0f;
		if (Wheel.TrackRuntimeIndex != INDEX_NONE && FMath::IsFinite(Wheel.TrackGroupRatio)
			&& Wheel.TrackGroupRatio > 0.0f)
		{
			Wheel.Omega = Wheel.TireGroupOmegaRad * Wheel.TrackGroupRatio;
			Wheel.SurfaceSpeed = Wheel.Omega * Wheel.Radius;
		}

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
		const float Utilization = FMath::Sqrt(
			FMath::Square(NormalizedLongitudinal)
			+ FMath::Square(NormalizedLateral)
		);
		Wheel.FrictionUtilization = FMath::IsFinite(Utilization) ? Utilization : 0.0f;
		if (Wheel.bTwoBodyTireConstraintActive)
		{
			Wheel.GroundReactionImpulseLongitudinal = Results.GroundImpulseLongitudinal * CentimeterToMeter;
			Wheel.GroundReactionImpulseLateral = Results.GroundImpulseLateral * CentimeterToMeter;
		}
	}

	/** 写入本物理步的轮胎约束输入；滚动阻力作为外部力累积。 */
	void WriteTireConstraint(
		FCirrovaWheelFrictionConstraints& Container,
		FCirrovaVehicleRuntime& Runtime,
		FCirrovaWheelRuntime& Wheel,
		const int32 WheelIndex,
		const float DeltaTime
	)
	{
		FCirrovaWheelFrictionSettings Settings;
		Wheel.RollingResistance = 0.0f;
		Wheel.TireForce = FVector::ZeroVector;
		Wheel.SurfaceSpeed = Wheel.Omega * Wheel.Radius;
		Wheel.SlipRatio = 0.0f;
		Wheel.bTireConstraintApplied = false;
		Wheel.bTirePolicyApplied = false;
		Wheel.bTwoBodyTireConstraintActive = false;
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
			&& IsFiniteVector3(Wheel.ContactPoint)
			&& IsFiniteVector3(Wheel.LongitudinalAxis)
			&& IsFiniteVector3(Wheel.LateralAxis)
			&& IsFiniteVector3(Wheel.GroundVelocity))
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
				float EffectiveLongitudinalLimit = EffectiveFrictionLimit(
					Constraint.LongitudinalLimit,
					Constraint.StaticLongitudinalLimit,
					StictionWeight
				);
				float EffectiveLateralLimit = EffectiveFrictionLimit(
					Constraint.LateralLimit,
					Constraint.StaticLateralLimit,
					StictionWeight
				);
				float PolicyLongLimitN = 0.0f;
				float PolicyLatLimitN = 0.0f;
				if (ApplyTireMaxImpulsePolicy(
					Runtime,
					WheelIndex,
					Wheel,
					DeltaTime,
					EffectiveNormalLoad,
					Model,
					Constraint,
					PolicyLongLimitN,
					PolicyLatLimitN))
				{
					Wheel.bTirePolicyApplied = true;
					EffectiveLongitudinalLimit = FMath::Max(PolicyLongLimitN, 0.0f);
					EffectiveLateralLimit = FMath::Max(PolicyLatLimitN, 0.0f);
				}

				Settings.bEnabled = true;
				const bool bHasForceApplicationPoint = IsFiniteVector3(Wheel.ForceApplicationPoint);
				const bool bTwoBodyActive = Runtime.bUseTwoBodyTireConstraint
					&& Wheel.GroundParticle.IsValid();
				FCirrovaPhysicsAdapter::SetWheelFrictionGeometry(
					Settings,
					Wheel.ContactPoint,
					bHasForceApplicationPoint,
					Wheel.ForceApplicationPoint,
					Wheel.LongitudinalAxis,
					Wheel.LateralAxis,
					bTwoBodyActive ? Wheel.GroundParticle : FCirrovaParticleRef(),
					bTwoBodyActive ? FVector::ZeroVector : Wheel.GroundVelocity
				);
				if (bTwoBodyActive)
				{
					Wheel.bTwoBodyTireConstraintActive = true;
				}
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

		if (Runtime.bTrackedVehicle && Runtime.Tracks.IsValidIndex(Wheel.TrackRuntimeIndex))
		{
			const FCirrovaTrackRuntime& Track = Runtime.Tracks[Wheel.TrackRuntimeIndex];
			float EffectiveInertia = FMath::Max(Track.InertiaKgM2, 0.0f);
			float PortInertia = 0.0f;
			if (Runtime.Graph && Runtime.Graph->Simulator && Track.DrivePort.IsValid()
				&& Runtime.Graph->Simulator->EffectiveInertia(Track.DrivePort, PortInertia)
				&& FMath::IsFinite(PortInertia) && PortInertia > 0.0f)
			{
				EffectiveInertia = PortInertia;
			}
			Settings.GroupKey = Track.ConfigIndex;
			Settings.GroupRatio = FMath::IsFinite(Wheel.TrackGroupRatio) && Wheel.TrackGroupRatio > 0.0f
				? Wheel.TrackGroupRatio : 1.0f;
			Settings.GroupInertiaKgCm2 = EffectiveInertia * 1.0e4f;
			Settings.bGroupOwnsBrake = Wheel.bTrackOwnsBrake;
			Settings.BrakeTorqueCapacity = Wheel.bTrackOwnsBrake
				? FMath::Max(Track.BrakeTorqueCapacity, 0.0f)
				: 0.0f;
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
			Runtime.NetworkLayoutHash = 0;
			Runtime.PendingConstraintState.Reset();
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

	/** 读取主仪表轴角速度：优先 EngineShaftPort，仅单动力源时回退其轴端口（不取首个匹配）。 */
	float ReadPrimaryEngineOmega(
		const FCirrovaVehicleRuntime& Runtime,
		const CirrovaContainer::FSimulator* Simulator
	)
	{
		if (!Simulator) { return 0.0f; }
		CirrovaContainer::FPortId Port = Runtime.EngineShaftPort;
		if (!Port.IsValid() && Runtime.PowerSources.Num() == 1)
		{
			Port = Runtime.PowerSources[0].ShaftPort;
		}
		if (!Port.IsValid()) { return 0.0f; }
		float Omega = 0.0f;
		if (!Simulator->ReadOmega(Port, Omega) || !FMath::IsFinite(Omega)) { return 0.0f; }
		return Omega;
	}

	/** 写入全部油门信号端口：ThrottleSignalPorts 非空时逐端口去重写入，否则回退旧单端口。 */
	void WriteThrottleSignals(FCirrovaVehicleRuntime& Runtime, const float Throttle)
	{
		if (!Runtime.Graph || !Runtime.Graph->Simulator) { return; }
		CirrovaContainer::FSimulator* Simulator = Runtime.Graph->Simulator.Get();
		const float SafeThrottle = FMath::IsFinite(Throttle) ? Throttle : 0.0f;
		TArray<CirrovaContainer::FPortId> Written;
		const auto WritePort = [Simulator, &Written, SafeThrottle](const CirrovaContainer::FPortId Port)
		{
			if (!Port.IsValid()) { return; }
			for (const CirrovaContainer::FPortId& Existing : Written)
			{
				if (Existing == Port) { return; }
			}
			Written.Add(Port);
			Simulator->WriteSignal(Port, SafeThrottle);
		};
		if (Runtime.ThrottleSignalPorts.Num() > 0)
		{
			for (const CirrovaContainer::FPortId& Port : Runtime.ThrottleSignalPorts)
			{
				WritePort(Port);
			}
		}
		else
		{
			WritePort(Runtime.ThrottleSignalPort);
		}
	}

	/** 逐物理子步通知模块：给出本子步真实步后轴速与负载是否已施加；每子步恰调用一次。 */
	void NotifyEffectorsPhysicsSubstep(FCirrovaVehicleRuntime& Runtime, const float SubDeltaTime)
	{
		if (!Runtime.Graph || !Runtime.Graph->Simulator) { return; }
		const FCirrovaModulePlan& Graph = *Runtime.Graph;
		if (Graph.Effectors.IsEmpty()) { return; }
		const bool bHostCapable = (Graph.HostCapabilities & CirrovaHostCapability::Drivetrain1D) != 0;
		for (int32 EffectorIndex = 0; EffectorIndex < Graph.Effectors.Num(); ++EffectorIndex)
		{
			const FCirrovaBoundEffector& Binding = Graph.Effectors[EffectorIndex];
			if (!Binding.Executor.IsValid()) { continue; }
			FCirrovaModuleSubstepContext Context;
			Context.DeltaTime = SubDeltaTime;
			Context.ModuleIndex = Binding.ConfigIndex;
			Context.bHostCapable = bHostCapable;
			Context.bLoadApplied = Runtime.EffectorShaftLoadApplied.IsValidIndex(EffectorIndex)
				&& Runtime.EffectorShaftLoadApplied[EffectorIndex] != 0;
			const FCirrovaBoundModulePort* PrimaryPort = nullptr;
			for (const FCirrovaBoundModulePort& PortBinding : Binding.ShaftBindings)
			{
				if (!PortBinding.bConnected || !PortBinding.Port.IsValid()) { continue; }
				if (PortBinding.Name == FName(TEXT("Shaft"))) { PrimaryPort = &PortBinding; break; }
				if (!PrimaryPort) { PrimaryPort = &PortBinding; }
			}
			if (PrimaryPort)
			{
				Context.ShaftPortName = PrimaryPort->Name;
				Context.ShaftSlot = PrimaryPort->Slot;
				float Omega = 0.0f;
				if (Graph.Simulator->ReadOmega(PrimaryPort->Port, Omega) && FMath::IsFinite(Omega))
				{
					Context.bShaftConnected = true;
					Context.ShaftOmegaRad = Omega;
				}
			}
			else if (Binding.bShaftConnected && Binding.ShaftPort.IsValid())
			{
				float Omega = 0.0f;
				if (Graph.Simulator->ReadOmega(Binding.ShaftPort, Omega) && FMath::IsFinite(Omega))
				{
					Context.bShaftConnected = true;
					Context.ShaftOmegaRad = Omega;
				}
			}
			Binding.Executor->OnPhysicsSubstep(Context);
		}
	}

	/** 轴扭矩按累加语义注入：先清零全部已连接绑定端口，再按目标端口聚合叠加总和。 */
	void ApplyEffectorShaftTorques(
		const FCirrovaModulePlan& Graph,
		const FCirrovaCommandBuffer& Commands,
		FCirrovaVehicleRuntime& Runtime
	)
	{
		Runtime.EffectorShaftLoadApplied.Reset();
		Runtime.EffectorShaftLoadApplied.Init(0, Graph.Effectors.Num());
		if (!Graph.Simulator) { return; }
		const TArray<FCirrovaShaftTorqueCommand>& ShaftTorques = Commands.GetShaftTorques();

		// 先收集全部已连接绑定端口（含旧单轴别名端口），全局去重后只清零一次。
		TArray<CirrovaContainer::FPortId> ConnectedPorts;
		const auto AddConnectedPort = [&ConnectedPorts](const CirrovaContainer::FPortId Port)
		{
			if (!Port.IsValid()) { return; }
			for (const CirrovaContainer::FPortId& Existing : ConnectedPorts)
			{
				if (Existing == Port) { return; }
			}
			ConnectedPorts.Add(Port);
		};
		for (const FCirrovaBoundEffector& Binding : Graph.Effectors)
		{
			for (const FCirrovaBoundModulePort& PortBinding : Binding.ShaftBindings)
			{
				if (PortBinding.bConnected && PortBinding.Port.IsValid())
				{
					AddConnectedPort(PortBinding.Port);
				}
			}
			if (Binding.bShaftConnected && Binding.ShaftPort.IsValid())
			{
				AddConnectedPort(Binding.ShaftPort);
			}
		}
		for (const CirrovaContainer::FPortId& Port : ConnectedPorts)
		{
			Graph.Simulator->WriteTorque(Port, 0.0f);
		}

		// 按目标端口全局聚合并施加，避免共享端口被逐个绑定的清零覆盖。
		TArray<TPair<CirrovaContainer::FPortId, float>> Totals;
		const auto AddTorqueToPort = [&Totals](const CirrovaContainer::FPortId Port, const float Torque)
		{
			for (TPair<CirrovaContainer::FPortId, float>& Entry : Totals)
			{
				if (Entry.Key == Port)
				{
					Entry.Value += Torque;
					return;
				}
			}
			Totals.Add(TPair<CirrovaContainer::FPortId, float>(Port, Torque));
		};

		for (int32 BindingIndex = 0; BindingIndex < Graph.Effectors.Num(); ++BindingIndex)
		{
			const FCirrovaBoundEffector& Binding = Graph.Effectors[BindingIndex];
			for (const FCirrovaShaftTorqueCommand& Command : ShaftTorques)
			{
				if (Command.SourceModule != Binding.ConfigIndex || !FMath::IsFinite(Command.TorqueNm)) { continue; }
				CirrovaContainer::FPortId TargetPort{};
				if (Command.TargetShaftSlot == INDEX_NONE)
				{
					// 旧单轴语义：优先旧别名端口，否则首个已连接命名轴。
					if (Binding.bShaftConnected && Binding.ShaftPort.IsValid())
					{
						TargetPort = Binding.ShaftPort;
					}
					else
					{
						for (const FCirrovaBoundModulePort& PortBinding : Binding.ShaftBindings)
						{
							if (PortBinding.bConnected && PortBinding.Port.IsValid())
							{
								TargetPort = PortBinding.Port;
								break;
							}
						}
					}
				}
				else
				{
					// 多轴语义按声明槽位精确寻址，不跨轴回退。
					for (const FCirrovaBoundModulePort& PortBinding : Binding.ShaftBindings)
					{
						if (PortBinding.Slot == Command.TargetShaftSlot
							&& PortBinding.bConnected && PortBinding.Port.IsValid())
						{
							TargetPort = PortBinding.Port;
							break;
						}
					}
				}
				if (!TargetPort.IsValid()) { continue; }
				AddTorqueToPort(TargetPort, Command.TorqueNm);
				if (!FMath::IsNearlyZero(Command.TorqueNm)
					&& Runtime.EffectorShaftLoadApplied.IsValidIndex(BindingIndex))
				{
					Runtime.EffectorShaftLoadApplied[BindingIndex] = 1;
				}
			}
		}
		for (const TPair<CirrovaContainer::FPortId, float>& Entry : Totals)
		{
			float TotalTorque = Entry.Value;
			if (!FMath::IsFinite(TotalTorque)) { TotalTorque = 0.0f; }
			if (!FMath::IsNearlyZero(TotalTorque))
			{
				Graph.Simulator->AddTorque(Entry.Key, TotalTorque);
			}
		}
	}

	/** 填充模块上下文公共字段（GT 输入/车辆状态/环境）。 */
	void FillModuleContextBase(
		const FCirrovaVehicleAsyncInput& Input,
		const FCirrovaVehicleRuntime& Runtime,
		const FCirrovaParticleRef Particle,
		const float DeltaTime,
		const float EngineRPM,
		const float ForwardSpeedMps,
		FCirrovaModuleContext& Out
	)
	{
		Out = FCirrovaModuleContext{};
		Out.DeltaTime = DeltaTime;
		Out.VehicleId = Input.VehicleId;
		const FVector ParticleLocation = FCirrovaPhysicsAdapter::GetParticleLocation(Particle);
		const FQuat ParticleRotation = FCirrovaPhysicsAdapter::GetParticleRotation(Particle);
		Out.ChassisToWorld = FTransform(ParticleRotation, ParticleLocation);
		Out.CenterOfMassWorld = Out.ChassisToWorld.TransformPosition(
			FCirrovaPhysicsAdapter::GetParticleCenterOfMassLocal(Particle));
		Out.LinearVelocityCm = FCirrovaPhysicsAdapter::GetParticleLinearVelocity(Particle);
		Out.AngularVelocityRad = FCirrovaPhysicsAdapter::GetParticleAngularVelocity(Particle);
		Out.LocalLinearVelocityCm =
			Out.ChassisToWorld.InverseTransformVectorNoScale(Out.LinearVelocityCm);
		Out.LocalAngularVelocityRad =
			Out.ChassisToWorld.InverseTransformVectorNoScale(Out.AngularVelocityRad);
		Out.WorldLocation = Out.ChassisToWorld.GetLocation();
		Out.AltitudeM = Out.WorldLocation.Z * CentimeterToMeter;
		Out.AirDensityKgM3 = FMath::IsFinite(Input.AirDensityKgM3) && Input.AirDensityKgM3 > 0.0f
			? Input.AirDensityKgM3
			: Runtime.AeroAirDensity;
		Out.GravityMps2 = Runtime.EffectiveGravityMps2;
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
		const FCirrovaParticleRef Particle,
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
		if (Runtime.bTrackedVehicle)
		{
			EngineOmega = FMath::IsFinite(Runtime.TrackedEngineOmega) ? Runtime.TrackedEngineOmega : 0.0f;
		}
		else
		{
			EngineOmega = ReadPrimaryEngineOmega(Runtime, Graph.Simulator.Get());
		}
		const float EngineRPM = FMath::IsFinite(EngineOmega)
			? FMath::Abs(EngineOmega) * 60.0f / static_cast<float>(2.0 * PI)
			: 0.0f;
		FCirrovaModuleContext BaseContext;
		FillModuleContextBase(Input, Runtime, Particle, DeltaTime, EngineRPM, ForwardSpeedMps, BaseContext);
		BaseContext.HostCapabilities = Graph.HostCapabilities;
		for (const FCirrovaBoundEffector& Binding : Graph.Effectors)
		{
			if (!Binding.Executor.IsValid()) { continue; }
			FCirrovaModuleContext Context = BaseContext;
			Context.SignalInputs.Reset();
			for (const FCirrovaBoundModulePort& TriggerBinding : Binding.TriggerBindings)
			{
				FCirrovaModulePortSample Sample;
				Sample.Name = TriggerBinding.Name;
				float Value = 0.0f;
				const bool bReadOk = TriggerBinding.Port.IsValid()
					&& Graph.Simulator->ReadSignal(TriggerBinding.Port, Value);
				const bool bFinite = FMath::IsFinite(Value);
				Sample.Value = bFinite ? Value : 0.0f;
				Sample.bValid = bReadOk && bFinite;
				Context.SignalInputs.Add(Sample);
			}

			// 旧单触发别名：优先 TriggerPort，否则首个已连接的命名触发输入。
			CirrovaContainer::FPortId LegacyTriggerPort{};
			bool bLegacyTriggerConnected = false;
			if (Binding.bTriggerConnected)
			{
				LegacyTriggerPort = Binding.TriggerPort;
				bLegacyTriggerConnected = true;
			}
			else
			{
				for (const FCirrovaBoundModulePort& TriggerBinding : Binding.TriggerBindings)
				{
					if (TriggerBinding.bConnected && TriggerBinding.Port.IsValid())
					{
						LegacyTriggerPort = TriggerBinding.Port;
						bLegacyTriggerConnected = true;
						break;
					}
				}
			}
			Context.ModuleIndex = Binding.ConfigIndex;
			Context.ResolvedModeId = Binding.ResolvedModeId;
			if (bLegacyTriggerConnected)
			{
				float Signal = 0.0f;
				if (!Graph.Simulator->ReadSignal(LegacyTriggerPort, Signal)) { continue; }
				if (!FMath::IsFinite(Signal)) { Signal = 0.0f; }
				Context.TriggerLevel = FMath::Clamp(Signal, 0.0f, 1.0f);
				Context.bTriggered = Context.TriggerLevel > 0.5f;
			}
			else
			{
				Context.TriggerLevel = 0.0f;
				Context.bTriggered = false;
			}

			Context.Shafts.Reset();
			for (const FCirrovaBoundModulePort& ShaftBinding : Binding.ShaftBindings)
			{
				if (!ShaftBinding.bConnected || !ShaftBinding.Port.IsValid()) { continue; }
				float Omega = 0.0f;
				const bool bReadOk = Graph.Simulator->ReadOmega(ShaftBinding.Port, Omega);
				const bool bFinite = FMath::IsFinite(Omega);
				FCirrovaModuleShaftSample Sample;
				Sample.Name = ShaftBinding.Name;
				Sample.Slot = ShaftBinding.Slot;
				Sample.OmegaRad = (bReadOk && bFinite) ? Omega : 0.0f;
				Sample.bConnected = bReadOk && bFinite;
				Context.Shafts.Add(Sample);
			}
			Context.bShaftConnected = false;
			Context.ShaftOmegaRad = 0.0f;
			{
				const FCirrovaModuleShaftSample* LegacySample = nullptr;
				for (const FCirrovaModuleShaftSample& Sample : Context.Shafts)
				{
					if (Sample.bConnected && Sample.Name == FName(TEXT("Shaft")))
					{
						LegacySample = &Sample;
						break;
					}
				}
				if (!LegacySample)
				{
					for (const FCirrovaModuleShaftSample& Sample : Context.Shafts)
					{
						if (Sample.bConnected)
						{
							LegacySample = &Sample;
							break;
						}
					}
				}
				if (LegacySample)
				{
					Context.bShaftConnected = true;
					Context.ShaftOmegaRad = LegacySample->OmegaRad;
				}
				else if (Binding.ShaftBindings.IsEmpty()
					&& Binding.bShaftConnected && Binding.ShaftPort.IsValid())
				{
					// 旧计划可能只填旧别名字段；无命名轴绑定时保持兼容读取。
					float Omega = 0.0f;
					if (Graph.Simulator->ReadOmega(Binding.ShaftPort, Omega) && FMath::IsFinite(Omega))
					{
						Context.bShaftConnected = true;
						Context.ShaftOmegaRad = Omega;
					}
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
			// 输出值统一在求解后由 SamplePostSolveModuleOutputs 按真实步后轴速采样。
			ModuleOutput.bOutputsValid = true;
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

	/**
	 * 求解后模块输出采样：用真实步后轴速/信号重采输出，并更新模块步后状态（如连续累计角度）。
	 * 仅在物理步完成后调用；步前 PrepareEffectors 只生成触发/动画元数据。
	 */
	void SamplePostSolveModuleOutputs(
		FCirrovaVehicleRuntime& Runtime,
		const FCirrovaParticleRef Particle,
		const float DeltaTime
	)
	{
		if (!Runtime.Graph || !Runtime.Graph->Simulator) { return; }
		const FCirrovaModulePlan& Graph = *Runtime.Graph;
		if (Graph.Effectors.IsEmpty()) { return; }
		const FVector ParticleLocation = FCirrovaPhysicsAdapter::GetParticleLocation(Particle);
		const FQuat ParticleRotation = FCirrovaPhysicsAdapter::GetParticleRotation(Particle);
		FCirrovaModuleContext BaseContext;
		BaseContext.DeltaTime = DeltaTime;
		BaseContext.VehicleId = Runtime.VehicleId;
		BaseContext.HostCapabilities = Graph.HostCapabilities;
		BaseContext.ChassisToWorld = FTransform(ParticleRotation, ParticleLocation);
		BaseContext.CenterOfMassWorld = BaseContext.ChassisToWorld.TransformPosition(
			FCirrovaPhysicsAdapter::GetParticleCenterOfMassLocal(Particle));
		BaseContext.LinearVelocityCm = FCirrovaPhysicsAdapter::GetParticleLinearVelocity(Particle);
		BaseContext.AngularVelocityRad = FCirrovaPhysicsAdapter::GetParticleAngularVelocity(Particle);
		BaseContext.LocalLinearVelocityCm =
			BaseContext.ChassisToWorld.InverseTransformVectorNoScale(BaseContext.LinearVelocityCm);
		BaseContext.LocalAngularVelocityRad =
			BaseContext.ChassisToWorld.InverseTransformVectorNoScale(BaseContext.AngularVelocityRad);
		BaseContext.WorldLocation = BaseContext.ChassisToWorld.GetLocation();
		BaseContext.AltitudeM = BaseContext.WorldLocation.Z * CentimeterToMeter;
		BaseContext.AirDensityKgM3 = Runtime.AeroAirDensity;
		BaseContext.GravityMps2 = Runtime.EffectiveGravityMps2;
		BaseContext.bIsResimulating = Runtime.bResimulating;
		BaseContext.Throttle = Runtime.LastThrottleInput;
		BaseContext.Steering = Runtime.LastSteeringInput;
		BaseContext.Brake = Runtime.LastBrakeInput;
		BaseContext.Handbrake = Runtime.LastHandbrakeInput;
		BaseContext.Clutch = Runtime.LastClutchInput;
		BaseContext.Gear = Runtime.LastGearInput;
		BaseContext.CurrentGear = Runtime.DrivetrainOutput.CurrentGear;
		BaseContext.EngineRPM = Runtime.LastEngineRPM;
		BaseContext.VehicleSpeedMps = Runtime.LastForwardSpeedMps;
		BaseContext.bReverseRequest = Runtime.bLastReverseRequest;
		BaseContext.bEngineEnabled = Runtime.bLastEngineEnabled;

		for (const FCirrovaBoundEffector& Binding : Graph.Effectors)
		{
			if (!Binding.Executor.IsValid()) { continue; }
			FCirrovaModuleOutput* TargetOutput = nullptr;
			for (FCirrovaModuleOutput& Candidate : Runtime.ModuleOutputs)
			{
				if (Candidate.ConfigIndex == Binding.ConfigIndex)
				{
					TargetOutput = &Candidate;
					break;
				}
			}
			if (!TargetOutput) { continue; }

			FCirrovaModuleContext Context = BaseContext;
			Context.ModuleIndex = Binding.ConfigIndex;
			Context.ResolvedModeId = Binding.ResolvedModeId;
			Context.TriggerLevel = TargetOutput->TriggerLevel;
			Context.bTriggered = TargetOutput->bTriggered;
			Context.SignalInputs.Reset();
			for (const FCirrovaBoundModulePort& TriggerBinding : Binding.TriggerBindings)
			{
				FCirrovaModulePortSample Sample;
				Sample.Name = TriggerBinding.Name;
				float Value = 0.0f;
				const bool bReadOk = TriggerBinding.Port.IsValid()
					&& Graph.Simulator->ReadSignal(TriggerBinding.Port, Value);
				const bool bFinite = FMath::IsFinite(Value);
				Sample.Value = bFinite ? Value : 0.0f;
				Sample.bValid = bReadOk && bFinite;
				Context.SignalInputs.Add(Sample);
			}

			Context.Shafts.Reset();
			for (const FCirrovaBoundModulePort& ShaftBinding : Binding.ShaftBindings)
			{
				if (!ShaftBinding.bConnected || !ShaftBinding.Port.IsValid()) { continue; }
				float Omega = 0.0f;
				const bool bReadOk = Graph.Simulator->ReadOmega(ShaftBinding.Port, Omega);
				const bool bFinite = FMath::IsFinite(Omega);
				FCirrovaModuleShaftSample Sample;
				Sample.Name = ShaftBinding.Name;
				Sample.Slot = ShaftBinding.Slot;
				Sample.OmegaRad = (bReadOk && bFinite) ? Omega : 0.0f;
				Sample.bConnected = bReadOk && bFinite;
				Context.Shafts.Add(Sample);
			}
			Context.bShaftConnected = false;
			Context.ShaftOmegaRad = 0.0f;
			const FCirrovaModuleShaftSample* LegacySample = nullptr;
			for (const FCirrovaModuleShaftSample& Sample : Context.Shafts)
			{
				if (!Sample.bConnected) { continue; }
				if (Sample.Name == FName(TEXT("Shaft"))) { LegacySample = &Sample; break; }
				if (!LegacySample) { LegacySample = &Sample; }
			}
			if (LegacySample)
			{
				Context.bShaftConnected = true;
				Context.ShaftOmegaRad = LegacySample->OmegaRad;
			}
			else if (Binding.ShaftBindings.IsEmpty() && Binding.bShaftConnected && Binding.ShaftPort.IsValid())
			{
				float Omega = 0.0f;
				if (Graph.Simulator->ReadOmega(Binding.ShaftPort, Omega) && FMath::IsFinite(Omega))
				{
					Context.bShaftConnected = true;
					Context.ShaftOmegaRad = Omega;
				}
			}

			TArray<FCirrovaModuleOutputValue> Outputs;
			Binding.Executor->SamplePostSolveOutputs(Context, Outputs);
			bool bOutputsValid = true;
			TSet<FName> SeenKeys;
			for (FCirrovaModuleOutputValue& Value : Outputs)
			{
				bool bValueValid = Value.bValid && FMath::IsFinite(Value.Value);
				if (SeenKeys.Contains(Value.Key)) { bValueValid = false; }
				else { SeenKeys.Add(Value.Key); }
				if (bValueValid && !Binding.OutputSchemas.IsEmpty())
				{
					bool bRecognized = false;
					for (const FCirrovaModuleOutputSchema& Schema : Binding.OutputSchemas)
					{
						if (Schema.Key == Value.Key)
						{
							bRecognized = true;
							if (Schema.Phase != Value.Phase) { bValueValid = false; }
							break;
						}
					}
					if (!bRecognized) { bValueValid = false; }
				}
				if (!bValueValid)
				{
					bOutputsValid = false;
					Value.bValid = false;
					Value.Value = 0.0f;
				}
			}
			TargetOutput->Outputs = MoveTemp(Outputs);
			TargetOutput->bOutputsValid = bOutputsValid;
		}
	}

	float CleanRange(const float Value, const float Min, const float Max)
	{
		return FMath::IsFinite(Value) ? FMath::Clamp(Value, Min, Max) : 0.0f;
	}

	/** 根据上一物理步接触/冲量样本更新倾角目标与积分（禁用时复位）。 */
	void CirrovaLeanUpdateTargetState(
		FCirrovaVehicleRuntime& Runtime,
		const FVector& ForwardWorld,
		const FVector& VehicleUpWorld,
		const float DeltaTime
	)
	{
		const CirrovaEngine::FCirrovaLeanAssistSettings& Settings = Runtime.LeanAssistSettings;
		const FVector WorldUp = (IsFiniteVector3(Runtime.EffectiveWorldUp)
			&& !Runtime.EffectiveWorldUp.IsNearlyZero())
			? Runtime.EffectiveWorldUp.GetSafeNormal()
			: FVector::UpVector;
		if (!Settings.bEnabled)
		{
			Runtime.LeanTargetWorld = WorldUp;
			Runtime.LeanIntegralRadS = 0.0f;
			Runtime.AppliedImpulseNmS = FVector::ZeroVector;
			Runtime.LeanAssistTorqueNm = 0.0f;
			Runtime.LeanTargetAngleDeg = 0.0f;
			Runtime.LeanCurrentAngleDeg = 0.0f;
			Runtime.bLeanActive = false;
			Runtime.bLeanSteeringLimited = false;
			Runtime.bLeanControllerEnabled = false;
			Runtime.bLeanIntegralDecayedThisStep = false;
			return;
		}
		Runtime.bLeanControllerEnabled = Settings.bEnableLeanController;

		FVector Forward = ForwardWorld.GetSafeNormal();
		if (Forward.IsNearlyZero() || !IsFiniteVector3(Forward)) { Forward = FVector::ForwardVector; }
		FVector VehicleUp = VehicleUpWorld.GetSafeNormal();
		if (VehicleUp.IsNearlyZero() || !IsFiniteVector3(VehicleUp)) { VehicleUp = WorldUp; }

		std::vector<CirrovaEngine::FCirrovaLeanWheelSample>& Samples = Runtime.LeanSampleScratch;
		Samples.clear();
		if (Samples.capacity() < static_cast<size_t>(Runtime.Wheels.Num()))
		{
			Samples.reserve(static_cast<size_t>(Runtime.Wheels.Num()));
		}
		bool bAllWheelsGroundedPrev = !Runtime.Wheels.IsEmpty();
		for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			CirrovaEngine::FCirrovaLeanWheelSample Sample;
			Sample.bInContact = Wheel.bLeanSampleValid;
			if (Sample.bInContact)
			{
				Sample.ContactNormal[0] = static_cast<float>(Wheel.LeanSampleContactNormal.X);
				Sample.ContactNormal[1] = static_cast<float>(Wheel.LeanSampleContactNormal.Y);
				Sample.ContactNormal[2] = static_cast<float>(Wheel.LeanSampleContactNormal.Z);
				Sample.ContactLateral[0] = static_cast<float>(Wheel.LeanSampleContactLateral.X);
				Sample.ContactLateral[1] = static_cast<float>(Wheel.LeanSampleContactLateral.Y);
				Sample.ContactLateral[2] = static_cast<float>(Wheel.LeanSampleContactLateral.Z);
				Sample.SuspensionImpulseNs = FMath::IsFinite(Wheel.LeanSampleSuspensionImpulseNs)
					? FMath::Max(Wheel.LeanSampleSuspensionImpulseNs, 0.0f)
					: 0.0f;
				Sample.LateralImpulseNs = FMath::IsFinite(Wheel.LeanSampleLateralImpulseNs)
					? Wheel.LeanSampleLateralImpulseNs
					: 0.0f;
			}
			else
			{
				bAllWheelsGroundedPrev = false;
			}
			Samples.push_back(Sample);
		}

		const float WorldUpArray[3] = {
			static_cast<float>(WorldUp.X), static_cast<float>(WorldUp.Y), static_cast<float>(WorldUp.Z)
		};
		const float ForwardArray[3] = {
			static_cast<float>(Forward.X), static_cast<float>(Forward.Y), static_cast<float>(Forward.Z)
		};
		const float VehicleUpArray[3] = {
			static_cast<float>(VehicleUp.X), static_cast<float>(VehicleUp.Y), static_cast<float>(VehicleUp.Z)
		};
		const float PrevTargetArray[3] = {
			static_cast<float>(Runtime.LeanTargetWorld.X),
			static_cast<float>(Runtime.LeanTargetWorld.Y),
			static_cast<float>(Runtime.LeanTargetWorld.Z)
		};
		float OutTargetArray[3] = {
			static_cast<float>(WorldUp.X), static_cast<float>(WorldUp.Y), static_cast<float>(WorldUp.Z)
		};
		float OutIntegral = Runtime.LeanIntegralRadS;
		CirrovaEngine::ComputeLeanTarget(
			Settings,
			WorldUpArray,
			ForwardArray,
			Samples,
			PrevTargetArray,
			DeltaTime,
			OutTargetArray,
			OutIntegral,
			true,
			VehicleUpArray,
			bAllWheelsGroundedPrev
		);
		const FVector Target(OutTargetArray[0], OutTargetArray[1], OutTargetArray[2]);
		if (IsFiniteVector3(Target) && !Target.IsNearlyZero())
		{
			Runtime.LeanTargetWorld = Target.GetSafeNormal();
		}
		else
		{
			Runtime.LeanTargetWorld = WorldUp;
		}
		Runtime.LeanIntegralRadS = FMath::IsFinite(OutIntegral) ? OutIntegral : 0.0f;
		Runtime.bLeanIntegralDecayedThisStep = Settings.bEnableLeanController
			&& !bAllWheelsGroundedPrev
			&& FMath::IsFinite(DeltaTime) && DeltaTime > 0.0f;
		Runtime.AppliedImpulseNmS = FVector::ZeroVector;
		Runtime.LeanAssistTorqueNm = 0.0f;
		Runtime.bLeanActive = false;

		const float TargetArray[3] = {
			static_cast<float>(Runtime.LeanTargetWorld.X),
			static_cast<float>(Runtime.LeanTargetWorld.Y),
			static_cast<float>(Runtime.LeanTargetWorld.Z)
		};
		const float TargetErrorRad = CirrovaEngine::ComputeLeanAngleErrorRad(
			WorldUpArray,
			ForwardArray,
			TargetArray
		);
		const float CurrentErrorRad = CirrovaEngine::ComputeLeanAngleErrorRad(
			WorldUpArray,
			ForwardArray,
			VehicleUpArray
		);
		Runtime.LeanTargetAngleDeg = FMath::IsFinite(TargetErrorRad)
			? FMath::RadiansToDegrees(TargetErrorRad) : 0.0f;
		Runtime.LeanCurrentAngleDeg = FMath::IsFinite(CurrentErrorRad)
			? FMath::RadiansToDegrees(CurrentErrorRad) : 0.0f;
	}

	/** 接触/载荷解析后按全轮接地门控计算并施加倾角辅助力矩（每物理步一次）。 */
	void CirrovaLeanApplyAssistForces(
		FCirrovaVehicleRuntime& Runtime,
		const FCirrovaParticleRef Particle,
		const FTransform& ChassisToWorld,
		const FVector& AngularVelocity,
		const float DeltaTime
	)
	{
		const CirrovaEngine::FCirrovaLeanAssistSettings& Settings = Runtime.LeanAssistSettings;
		if (!Settings.bEnabled || !Settings.bEnableLeanController)
		{
			Runtime.bLeanActive = false;
			Runtime.LeanAssistTorqueNm = 0.0f;
			Runtime.AppliedImpulseNmS = FVector::ZeroVector;
			Runtime.LeanAssistLinearImpulseNs = FVector::ZeroVector;
			Runtime.bLeanAssistLinearCompensated = false;
			return;
		}
		bool bAllWheelsGrounded = !Runtime.Wheels.IsEmpty();
		for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			if (!Wheel.bInContact || !FMath::IsFinite(Wheel.NormalLoad) || Wheel.NormalLoad <= 0.0f)
			{
				bAllWheelsGrounded = false;
				break;
			}
		}
		if (!bAllWheelsGrounded || !FMath::IsFinite(DeltaTime) || DeltaTime <= 0.0f)
		{
			if (!bAllWheelsGrounded && !Runtime.bLeanIntegralDecayedThisStep
				&& FMath::IsFinite(DeltaTime) && DeltaTime > 0.0f)
			{
				CirrovaEngine::UpdateLeanIntegralRadS(
					Settings,
					0.0f,
					DeltaTime,
					false,
					Runtime.LeanIntegralRadS
				);
				Runtime.bLeanIntegralDecayedThisStep = true;
			}
			Runtime.bLeanActive = false;
			Runtime.LeanAssistTorqueNm = 0.0f;
			Runtime.AppliedImpulseNmS = FVector::ZeroVector;
			Runtime.LeanAssistLinearImpulseNs = FVector::ZeroVector;
			Runtime.bLeanAssistLinearCompensated = false;
			return;
		}

		FVector Forward = ChassisToWorld.GetUnitAxis(EAxis::X).GetSafeNormal();
		if (Forward.IsNearlyZero() || !IsFiniteVector3(Forward)) { Forward = FVector::ForwardVector; }
		FVector VehicleUp = ChassisToWorld.GetUnitAxis(EAxis::Z).GetSafeNormal();
		if (VehicleUp.IsNearlyZero() || !IsFiniteVector3(VehicleUp)) { VehicleUp = FVector::UpVector; }
		FVector Target = Runtime.LeanTargetWorld.GetSafeNormal();
		if (Target.IsNearlyZero() || !IsFiniteVector3(Target)) { Target = VehicleUp; }

		const float VehicleUpArray[3] = {
			static_cast<float>(VehicleUp.X), static_cast<float>(VehicleUp.Y), static_cast<float>(VehicleUp.Z)
		};
		const float ForwardArray[3] = {
			static_cast<float>(Forward.X), static_cast<float>(Forward.Y), static_cast<float>(Forward.Z)
		};
		const float TargetArray[3] = {
			static_cast<float>(Target.X), static_cast<float>(Target.Y), static_cast<float>(Target.Z)
		};
		const float AngularArray[3] = {
			static_cast<float>(AngularVelocity.X),
			static_cast<float>(AngularVelocity.Y),
			static_cast<float>(AngularVelocity.Z)
		};
		float OutImpulse[3] = { 0.0f, 0.0f, 0.0f };
		float OutTorqueNm = 0.0f;
		bool bActive = false;
		CirrovaEngine::ComputeLeanAssistImpulse(
			Settings,
			VehicleUpArray,
			ForwardArray,
			TargetArray,
			AngularArray,
			Runtime.LeanIntegralRadS,
			DeltaTime,
			OutImpulse,
			OutTorqueNm,
			bActive,
			bAllWheelsGrounded
		);
		if (!bActive || !FMath::IsFinite(OutTorqueNm) || FMath::IsNearlyZero(OutTorqueNm))
		{
			Runtime.bLeanActive = false;
			Runtime.LeanAssistTorqueNm = 0.0f;
			Runtime.AppliedImpulseNmS = FVector::ZeroVector;
			Runtime.LeanAssistLinearImpulseNs = FVector::ZeroVector;
			Runtime.bLeanAssistLinearCompensated = false;
			return;
		}

		Runtime.bLeanActive = true;
		Runtime.LeanAssistTorqueNm = OutTorqueNm;
		const FVector ImpulseVector(OutImpulse[0], OutImpulse[1], OutImpulse[2]);
		Runtime.AppliedImpulseNmS = IsFiniteVector3(ImpulseVector) ? ImpulseVector : FVector::ZeroVector;
		Runtime.LeanAssistLinearImpulseNs = FVector::ZeroVector;
		Runtime.bLeanAssistLinearCompensated = false;
		const FVector TorqueWorld = Forward * OutTorqueNm;
		if (IsFiniteVector3(TorqueWorld) && !TorqueWorld.IsNearlyZero())
		{
			// N·m → kg·cm²/s²（×1e4），与气动角阻尼同一单位约定。
			Runtime.LeanAssistTorqueNm = OutTorqueNm;
			FCirrovaPhysicsAdapter::WakeParticle(Particle);
			FCirrovaPhysicsAdapter::AddParticleTorque(Particle, TorqueWorld * 10000.0f);

			// 线性冲量补偿：用真实粒子逆惯量估算当步 Δω = I⁻¹·(τ·dt)，
			// 再按接触法向载荷冲量权重求 Σλ·(Δω×r) 并反向施加质心冲量。
			const FVector TorqueChaos = TorqueWorld * 10000.0f;
			const FCirrovaParticleMassProperties MassProperties =
				FCirrovaPhysicsAdapter::GetParticleMassProperties(Particle);
			const FVector ParticleInvI = MassProperties.InverseInertia;
			const FVector UnrotatedTorque =
				FCirrovaPhysicsAdapter::UnrotateParticleVector(Particle, TorqueChaos);
			const FVector InvITorque(
				UnrotatedTorque.X * ParticleInvI.X,
				UnrotatedTorque.Y * ParticleInvI.Y,
				UnrotatedTorque.Z * ParticleInvI.Z
			);
			const FVector DeltaOmega =
				FCirrovaPhysicsAdapter::RotateParticleVector(Particle, InvITorque) * DeltaTime;
			const FVector CenterOfMass =
				FCirrovaPhysicsAdapter::GetParticleCenterOfMassWorld(Particle);
			FVector WeightedAcceleration = FVector::ZeroVector;
			float TotalLambda = 0.0f;
			if (IsFiniteVector3(DeltaOmega) && IsFiniteVector3(CenterOfMass))
			{
				for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
				{
					if (!Wheel.bInContact || !FMath::IsFinite(Wheel.NormalLoad) || Wheel.NormalLoad <= 0.0f)
					{
						continue;
					}
					const float Lambda = Wheel.NormalLoad * DeltaTime;
					if (!FMath::IsFinite(Lambda) || Lambda <= 0.0f) { continue; }
					const FVector ArmM = (Wheel.ContactPoint - CenterOfMass) * CentimeterToMeter;
					if (!IsFiniteVector3(ArmM)) { continue; }
					const FVector Cross = FVector::CrossProduct(DeltaOmega, ArmM);
					if (!IsFiniteVector3(Cross)) { continue; }
					WeightedAcceleration += Cross * Lambda;
					TotalLambda += Lambda;
				}
			}
			const float ParticleMassKg = MassProperties.MassKg;
			const float MassKg = (FMath::IsFinite(ParticleMassKg) && ParticleMassKg > 0.0f)
				? ParticleMassKg
				: (FMath::IsFinite(Runtime.ChassisMass) ? FMath::Max(Runtime.ChassisMass, 0.0f) : 0.0f);
			if (TotalLambda > 1.0e-6f && MassKg > 0.0f && IsFiniteVector3(WeightedAcceleration))
			{
				const FVector LinearImpulseNs = -WeightedAcceleration * MassKg / TotalLambda;
				if (IsFiniteVector3(LinearImpulseNs) && !LinearImpulseNs.IsNearlyZero())
				{
					Runtime.LeanAssistLinearImpulseNs = LinearImpulseNs;
					Runtime.bLeanAssistLinearCompensated = true;
					// N·s → 当步恒定力（kg·cm/s²）：冲量 × 100 / dt。
					const FVector LinearForceChaos = LinearImpulseNs * (MeterToCentimeter / DeltaTime);
					if (IsFiniteVector3(LinearForceChaos))
					{
						FCirrovaPhysicsAdapter::AddParticleForce(Particle, LinearForceChaos);
					}
				}
			}
		}
	}

	/** 构建只读状态视图（Output 为空时从 Runtime 当前状态推导）。 */
	FCirrovaVehicleStateView CirrovaBuildStepHookStateView(
		const FCirrovaVehicleRuntime& Runtime,
		const float DeltaTime,
		const FCirrovaVehicleOutput* OutputOverride
	)
	{
		FCirrovaVehicleStateView View;
		View.StepDeltaSeconds = FMath::IsFinite(DeltaTime) ? DeltaTime : 0.0f;
		if (OutputOverride)
		{
			View.bGrounded = OutputOverride->bGrounded;
			View.bShifting = OutputOverride->bShifting;
			View.bLeanActive = OutputOverride->bLeanAssistActive;
			View.CurrentGear = OutputOverride->CurrentGear;
			View.EngineRPM = OutputOverride->EngineRPM;
			View.EngineOmega = OutputOverride->EngineOmega;
			View.VehicleSpeedMps = OutputOverride->VehicleSpeedMps;
			View.ForwardSpeedMps = OutputOverride->ForwardSpeedMps;
			View.ChassisLocationCm = OutputOverride->ChassisLocationCm;
			View.LeanTargetAngleDeg = OutputOverride->LeanTargetAngleDeg;
			return View;
		}
		bool bGrounded = false;
		for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			if (Wheel.bInContact) { bGrounded = true; break; }
		}
		View.bGrounded = bGrounded;
		View.bShifting = Runtime.DrivetrainOutput.bShifting;
		View.bLeanActive = Runtime.bLeanActive;
		View.CurrentGear = Runtime.DrivetrainOutput.CurrentGear;
		View.EngineRPM = FMath::IsFinite(Runtime.LastEngineRPM) ? Runtime.LastEngineRPM : 0.0f;
		if (Runtime.bTrackedVehicle)
		{
			View.EngineOmega = FMath::IsFinite(Runtime.TrackedEngineOmega) ? Runtime.TrackedEngineOmega : 0.0f;
		}
		else if (Runtime.Graph.IsValid() && Runtime.Graph->Simulator)
		{
			View.EngineOmega = ReadPrimaryEngineOmega(Runtime, Runtime.Graph->Simulator.Get());
		}
		View.VehicleSpeedMps = Runtime.LastVehicleSpeedMps;
		View.ForwardSpeedMps = Runtime.LastForwardSpeedMps;
		View.ChassisLocationCm = Runtime.LastChassisLocationCm;
		View.LeanTargetAngleDeg = Runtime.LeanTargetAngleDeg;
		return View;
	}

	enum class ECirrovaHookPhase : uint8
	{
		PreContact,
		PostContact,
		PostSolve,
		Reset
	};

	/** 按注册顺序调用阶段钩子；Pre/PostContact 提供逐钩子命令缓冲。 */
	void CirrovaInvokeStepHooks(
		FCirrovaVehicleRuntime& Runtime,
		const ECirrovaHookPhase Phase,
		const float DeltaTime,
		const FCirrovaVehicleOutput* OutputOverride = nullptr
	)
	{
		if (!Runtime.ResolvedSettings.IsValid()) { return; }
		const TArray<TSharedPtr<ICirrovaVehicleStepHook>>& Hooks = Runtime.ResolvedSettings->StepHooks;
		if (Hooks.IsEmpty()) { return; }
		if (Phase == ECirrovaHookPhase::PreContact)
		{
			if (Runtime.HookCommandBuffers.Num() < Hooks.Num())
			{
				const int32 OldNum = Runtime.HookCommandBuffers.Num();
				Runtime.HookCommandBuffers.SetNum(Hooks.Num());
				for (int32 Index = OldNum; Index < Runtime.HookCommandBuffers.Num(); ++Index)
				{
					Runtime.HookCommandBuffers[Index].SetBudget(64);
				}
			}
			for (int32 Index = 0; Index < Hooks.Num(); ++Index)
			{
				Runtime.HookCommandBuffers[Index].Reset();
			}
			if (Runtime.HookShaftCommandBuffers.Num() < Hooks.Num())
			{
				const int32 OldNum = Runtime.HookShaftCommandBuffers.Num();
				Runtime.HookShaftCommandBuffers.SetNum(Hooks.Num());
				for (int32 Index = OldNum; Index < Runtime.HookShaftCommandBuffers.Num(); ++Index)
				{
					Runtime.HookShaftCommandBuffers[Index].SetBudget(64);
				}
			}
			for (int32 Index = 0; Index < Hooks.Num(); ++Index)
			{
				Runtime.HookShaftCommandBuffers[Index].Reset();
			}
		}
		const FCirrovaVehicleStateView StateView = CirrovaBuildStepHookStateView(
			Runtime,
			DeltaTime,
			OutputOverride
		);
		FCirrovaVehicleStepHookContext Context;
		Context.VehicleId = Runtime.VehicleId;
		Context.StepIndex = Runtime.HookStepIndex;
		Context.DeltaTime = FMath::IsFinite(DeltaTime) ? DeltaTime : 0.0f;
		Context.Settings = Runtime.ResolvedSettings.Get();
		Context.State = &StateView;
		Context.ShaftPorts = &Runtime.HookShaftPorts;
		for (int32 Index = 0; Index < Hooks.Num(); ++Index)
		{
			ICirrovaVehicleStepHook* Hook = Hooks[Index].Get();
			if (!Hook) { continue; }
			switch (Phase)
			{
			case ECirrovaHookPhase::PreContact:
				Context.Commands = Runtime.HookCommandBuffers.IsValidIndex(Index)
					? &Runtime.HookCommandBuffers[Index]
					: nullptr;
				Context.ShaftCommands = Runtime.HookShaftCommandBuffers.IsValidIndex(Index)
					? &Runtime.HookShaftCommandBuffers[Index]
					: nullptr;
				Hook->OnPreContact(Context);
				break;
			case ECirrovaHookPhase::PostContact:
				Context.Commands = Runtime.HookCommandBuffers.IsValidIndex(Index)
					? &Runtime.HookCommandBuffers[Index]
					: nullptr;
				Context.ShaftCommands = Runtime.HookShaftCommandBuffers.IsValidIndex(Index)
					? &Runtime.HookShaftCommandBuffers[Index]
					: nullptr;
				Hook->OnPostContact(Context);
				break;
			case ECirrovaHookPhase::PostSolve:
				Context.Commands = nullptr;
				Context.ShaftCommands = nullptr;
				Hook->OnPostSolve(Context);
				break;
			case ECirrovaHookPhase::Reset:
				Context.Commands = nullptr;
				Context.ShaftCommands = nullptr;
				Hook->OnVehicleReset(Context);
				break;
			}
		}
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
		Runtime.bLeanSteeringLimited = false;
		const bool bLeanLimitEnabled = Runtime.LeanAssistSettings.bEnabled
			&& Runtime.LeanAssistSettings.bEnableLeanSteeringLimit;
		float LeanWheelBaseM = 0.0f;
		if (bLeanLimitEnabled)
		{
			if (Runtime.LeanAssistSettings.LeanWheelBaseOverrideCm > 0.0f)
			{
				LeanWheelBaseM = Runtime.LeanAssistSettings.LeanWheelBaseOverrideCm * CentimeterToMeter;
			}
			else
			{
				std::vector<float>& MountForwardCm = Runtime.LeanMountForwardScratch;
				MountForwardCm.clear();
				if (MountForwardCm.capacity() < static_cast<size_t>(Runtime.Wheels.Num()))
				{
					MountForwardCm.reserve(static_cast<size_t>(Runtime.Wheels.Num()));
				}
				for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
				{
					MountForwardCm.push_back(static_cast<float>(Wheel.MountLocation.X));
				}
				LeanWheelBaseM = CirrovaEngine::ComputeLeanWheelBaseM(MountForwardCm);
				if (!(LeanWheelBaseM > 0.0f) || !FMath::IsFinite(LeanWheelBaseM))
				{
					LeanWheelBaseM = DefaultWheelBase * CentimeterToMeter;
				}
			}
		}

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
			bool bLeanLimited = false;
			float LeanSteerLimitRad = static_cast<float>(PI) * 0.5f;
			if (bLeanLimitEnabled && Wheel.bSteerable && LeanWheelBaseM > 0.0f)
			{
				FVector LocalUp = Wheel.WheelUpLocal;
				if (LocalUp.IsNearlyZero() || !IsFiniteVector3(LocalUp)) { LocalUp = FVector::UpVector; }
				FVector SteeringAxisLocal = Wheel.SteeringAxisLocal;
				if (SteeringAxisLocal.IsNearlyZero() || !IsFiniteVector3(SteeringAxisLocal))
				{
					SteeringAxisLocal = FVector::UpVector;
				}
				const float LocalUpArray[3] = {
					static_cast<float>(LocalUp.X),
					static_cast<float>(LocalUp.Y),
					static_cast<float>(LocalUp.Z)
				};
				const float SteeringAxisArray[3] = {
					static_cast<float>(SteeringAxisLocal.X),
					static_cast<float>(SteeringAxisLocal.Y),
					static_cast<float>(SteeringAxisLocal.Z)
				};
				const float CasterCos = CirrovaEngine::ComputeLeanCasterCos(
					SteeringAxisArray,
					LocalUpArray
				);
				if (FMath::IsFinite(CasterCos) && CasterCos > 0.0f)
				{
					const float MaxLeanRad = FMath::DegreesToRadians(FMath::Clamp(
						Runtime.LeanAssistSettings.MaxLeanAngleDeg,
						0.0f,
						89.0f
					));
					const float GravityMps2 = Runtime.EffectiveGravityMps2.Size();
					bool bFunctionLimited = false;
					const float LimitRad = CirrovaEngine::ComputeLeanSteeringLimitRad(
						LeanWheelBaseM,
						MaxLeanRad,
						GravityMps2,
						ForwardSpeedMps,
						CasterCos,
						Runtime.LeanAssistSettings.LeanSteeringLimitSafety,
						bFunctionLimited
					);
					if (FMath::IsFinite(LimitRad) && bFunctionLimited)
					{
						LeanSteerLimitRad = FMath::Max(LimitRad, 0.0f);
						bLeanLimited = true;
						Runtime.bLeanSteeringLimited = true;
					}
				}
			}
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
				const float Gravity = FMath::Max(Runtime.EffectiveGravityMps2.Size(), 0.01f);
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
				if (bLeanLimited)
				{
					Reference = FMath::Clamp(Reference, -LeanSteerLimitRad, LeanSteerLimitRad);
				}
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

			float Target = CirrovaEngine::ComputeWheelSteeringTargetRad(Geometry);
			if (bLeanLimited)
			{
				Target = FMath::Clamp(Target, -LeanSteerLimitRad, LeanSteerLimitRad);
			}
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
	constexpr const TCHAR* NetTypeGravity = TEXT("Cirrova.Gravity");
	constexpr const TCHAR* NetTypeGearboxPhase = TEXT("Cirrova.GearboxPhase");
	constexpr const TCHAR* NetTypeContactLod = TEXT("Cirrova.ContactLod");
	constexpr const TCHAR* NetTypeWheelContact = TEXT("Cirrova.WheelContact");
	constexpr const TCHAR* NetTypeLeanAssist = TEXT("Cirrova.LeanAssist");
	constexpr const TCHAR* NetTypeWheelLean = TEXT("Cirrova.WheelLean");
	constexpr const TCHAR* NetTypeTrackedDrivetrain = TEXT("Cirrova.TrackedDrivetrain");
	constexpr const TCHAR* NetTypeTireState = TEXT("Cirrova.TireConstraintState");
	constexpr const TCHAR* NetTypeStabilityState = TEXT("Cirrova.StabilityState");
	constexpr const TCHAR* NetTypeSolverRows = TEXT("Cirrova.SolverRows");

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
		Hash = MixLayoutHash(Hash, TEXT("Runtime.Gravity"), NetTypeGravity);
		Hash = MixLayoutHash(Hash, TEXT("Gearbox.Phase"), NetTypeGearboxPhase);
		Hash = MixLayoutHash(Hash, TEXT("Runtime.ContactLod"), NetTypeContactLod);
		Hash = MixLayoutHash(Hash, TEXT("Runtime.LeanAssist"), NetTypeLeanAssist);
		if (Runtime.bTrackedVehicle)
		{
			Hash = MixLayoutHash(Hash, TEXT("Runtime.TrackedDrivetrain"), NetTypeTrackedDrivetrain);
		}
		for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			Hash = MixLayoutHash(
				Hash,
				FString::Printf(TEXT("Wheel.%d.Runtime"), Wheel.StableId),
				NetTypeWheel
			);
			Hash = MixLayoutHash(
				Hash,
				FString::Printf(TEXT("Wheel.%d.Contact"), Wheel.StableId),
				NetTypeWheelContact
			);
			Hash = MixLayoutHash(
				Hash,
				FString::Printf(TEXT("Wheel.%d.TireState.A"), Wheel.StableId),
				NetTypeTireState
			);
			if (Runtime.LeanAssistSettings.bEnabled)
			{
				Hash = MixLayoutHash(
					Hash,
					FString::Printf(TEXT("Wheel.%d.Lean"), Wheel.StableId),
					NetTypeWheelLean
				);
			}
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
		Hash = MixLayoutHash(Hash, TEXT("Runtime.Stability"), NetTypeStabilityState);
		Hash = MixLayoutHash(Hash, TEXT("Runtime.SolverRows"), NetTypeSolverRows);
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

	/** 将车轮接触缓存的轮基编码为右手正交旋转四元数（列为 (Forward或Spin, Spin或Forward, Up)）。 */
	FQuat CirrovaLodBuildBasisQuat(const FCirrovaWheelRuntime& Wheel)
	{
		const bool bLegacyY = !Wheel.bOverrideWheelBasis && Wheel.AxisType == ECirrovaWheelAxisType::Y;
		FVector Up = FVector::UpVector;
		if (IsFiniteVector3(Wheel.CachedWheelUpWorld) && !Wheel.CachedWheelUpWorld.IsNearlyZero())
		{
			Up = Wheel.CachedWheelUpWorld.GetSafeNormal();
		}
		FVector ForwardCandidate = FVector::ForwardVector;
		if (IsFiniteVector3(Wheel.CachedWheelForwardWorld) && !Wheel.CachedWheelForwardWorld.IsNearlyZero())
		{
			ForwardCandidate = Wheel.CachedWheelForwardWorld.GetSafeNormal();
		}
		FVector SpinCandidate = FVector::RightVector;
		if (IsFiniteVector3(Wheel.CachedWheelSpinAxisWorld) && !Wheel.CachedWheelSpinAxisWorld.IsNearlyZero())
		{
			SpinCandidate = Wheel.CachedWheelSpinAxisWorld.GetSafeNormal();
		}
		FVector Col0 = bLegacyY ? SpinCandidate : ForwardCandidate;
		Col0 = (Col0 - Up * FVector::DotProduct(Col0, Up)).GetSafeNormal();
		if (Col0.IsNearlyZero() || !IsFiniteVector3(Col0))
		{
			Col0 = bLegacyY ? FVector::RightVector : FVector::ForwardVector;
			Col0 = (Col0 - Up * FVector::DotProduct(Col0, Up)).GetSafeNormal();
		}
		if (Col0.IsNearlyZero() || !IsFiniteVector3(Col0)) { return FQuat::Identity; }
		const FVector Col2 = Up;
		const FVector Col1 = FVector::CrossProduct(Col2, Col0).GetSafeNormal();
		if (Col1.IsNearlyZero() || !IsFiniteVector3(Col1)) { return FQuat::Identity; }

		const double M00 = Col0.X; const double M10 = Col0.Y; const double M20 = Col0.Z;
		const double M01 = Col1.X; const double M11 = Col1.Y; const double M21 = Col1.Z;
		const double M02 = Col2.X; const double M12 = Col2.Y; const double M22 = Col2.Z;
		const double Trace = M00 + M11 + M22;
		FQuat Q = FQuat::Identity;
		if (Trace > 0.0)
		{
			const double S = FMath::Sqrt(Trace + 1.0) * 2.0;
			Q.W = static_cast<float>(0.25 * S);
			Q.X = static_cast<float>((M21 - M12) / S);
			Q.Y = static_cast<float>((M02 - M20) / S);
			Q.Z = static_cast<float>((M10 - M01) / S);
		}
		else if (M00 > M11 && M00 > M22)
		{
			const double S = FMath::Sqrt(1.0 + M00 - M11 - M22) * 2.0;
			Q.W = static_cast<float>((M21 - M12) / S);
			Q.X = static_cast<float>(0.25 * S);
			Q.Y = static_cast<float>((M01 + M10) / S);
			Q.Z = static_cast<float>((M02 + M20) / S);
		}
		else if (M11 > M22)
		{
			const double S = FMath::Sqrt(1.0 + M11 - M00 - M22) * 2.0;
			Q.W = static_cast<float>((M02 - M20) / S);
			Q.X = static_cast<float>((M01 + M10) / S);
			Q.Y = static_cast<float>(0.25 * S);
			Q.Z = static_cast<float>((M12 + M21) / S);
		}
		else
		{
			const double S = FMath::Sqrt(1.0 + M22 - M00 - M11) * 2.0;
			Q.W = static_cast<float>((M10 - M01) / S);
			Q.X = static_cast<float>((M02 + M20) / S);
			Q.Y = static_cast<float>((M12 + M21) / S);
			Q.Z = static_cast<float>(0.25 * S);
		}
		const float NormSq = Q.X * Q.X + Q.Y * Q.Y + Q.Z * Q.Z + Q.W * Q.W;
		if (!FMath::IsFinite(NormSq) || NormSq < 1.0e-12f) { return FQuat::Identity; }
		const float InvNorm = 1.0f / FMath::Sqrt(NormSq);
		return FQuat(Q.X * InvNorm, Q.Y * InvNorm, Q.Z * InvNorm, Q.W * InvNorm);
	}

	/** 从四元数恢复车轮接触缓存的轮基（非法时回退当前轮基）。 */
	void CirrovaLodApplyBasisQuat(const FQuat& Quat, FCirrovaWheelRuntime& Wheel)
	{
		const float NormSq = Quat.X * Quat.X + Quat.Y * Quat.Y + Quat.Z * Quat.Z + Quat.W * Quat.W;
		if (!FMath::IsFinite(NormSq) || NormSq < 1.0e-12f)
		{
			Wheel.CachedWheelUpWorld = Wheel.WheelUpWorld;
			Wheel.CachedWheelForwardWorld = Wheel.WheelForwardWorld;
			Wheel.CachedWheelSpinAxisWorld = Wheel.WheelSpinAxisWorld;
			return;
		}
		const float InvNorm = 1.0f / FMath::Sqrt(NormSq);
		const FQuat Normalized(Quat.X * InvNorm, Quat.Y * InvNorm, Quat.Z * InvNorm, Quat.W * InvNorm);
		const FVector Col0 = Normalized.RotateVector(FVector::ForwardVector);
		const FVector Col1 = Normalized.RotateVector(FVector::RightVector);
		const FVector Col2 = Normalized.RotateVector(FVector::UpVector);
		const bool bLegacyY = !Wheel.bOverrideWheelBasis && Wheel.AxisType == ECirrovaWheelAxisType::Y;
		if (bLegacyY)
		{
			Wheel.CachedWheelSpinAxisWorld = Col0;
			Wheel.CachedWheelForwardWorld = Col1;
			Wheel.CachedWheelUpWorld = Col2;
		}
		else
		{
			Wheel.CachedWheelForwardWorld = Col0;
			Wheel.CachedWheelSpinAxisWorld = Col1;
			Wheel.CachedWheelUpWorld = Col2;
		}
	}

	/** 构造单轮接触/LOD 状态记录（15 字段，<= MaxValuesPerUnit）。 */
	void CirrovaLodBuildWheelContactValues(
		const FCirrovaWheelRuntime& Wheel,
		const int32 ProbeStepCounter,
		float OutValues[15]
	)
	{
		for (int32 Index = 0; Index < 15; ++Index) { OutValues[Index] = 0.0f; }
		const int32 Mask = (Wheel.bInContact ? 1 : 0)
			| (Wheel.bPredictedContact ? 2 : 0)
			| (Wheel.bForceFullProbe ? 4 : 0)
			| (Wheel.bContactCacheValid ? 8 : 0)
			| (Wheel.bCachedDynamicGround ? 16 : 0)
			| (Wheel.bCachedGroundSupportsConstraint ? 32 : 0)
			| (Wheel.bGroundSupportsConstraint ? 64 : 0)
			| (Wheel.bResimGroundCacheValid ? 128 : 0);
		OutValues[0] = static_cast<float>(Mask);
		OutValues[1] = static_cast<float>(Wheel.ContactPoint.X);
		OutValues[2] = static_cast<float>(Wheel.ContactPoint.Y);
		OutValues[3] = static_cast<float>(Wheel.ContactPoint.Z);
		OutValues[4] = static_cast<float>(Wheel.ContactNormal.X);
		OutValues[5] = static_cast<float>(Wheel.ContactNormal.Y);
		OutValues[6] = static_cast<float>(Wheel.ContactNormal.Z);
		OutValues[7] = Wheel.RaycastLength;
		OutValues[8] = Wheel.GroundFriction;
		OutValues[9] = Wheel.GroundStaticFriction;
		const FQuat Basis = Wheel.bContactCacheValid ? CirrovaLodBuildBasisQuat(Wheel) : FQuat::Identity;
		OutValues[10] = Basis.X;
		OutValues[11] = Basis.Y;
		OutValues[12] = Basis.Z;
		OutValues[13] = Basis.W;
		// 记录相对的探测年龄而不是绝对步号：重演/快照恢复后步号与状态同步推进，
		// 绝对步号会让快照内容随等待时间漂移；调度只依赖步号模间隔与年龄。
		OutValues[14] = static_cast<float>(FMath::Max(ProbeStepCounter - Wheel.LastFullProbeStep, 0));
	}

	/** 应用单轮接触/LOD 状态记录；动态地面或无有效缓存时清空缓存并要求下一完整探测。 */
	void CirrovaLodApplyWheelContactRecord(
		const FCirrovaNetworkStateRecord& Record,
		FCirrovaWheelRuntime& Wheel,
		const int32 ProbeStepCounter
	)
	{
		if (Record.FieldCount < 15) { return; }
		const int32 Mask = CirrovaClampRoundToInt(Record.Values[0], 0, 255);
		const bool bInContact = (Mask & 1) != 0;
		const bool bPredicted = (Mask & 2) != 0;
		const bool bForceFull = (Mask & 4) != 0;
		const bool bCacheValid = (Mask & 8) != 0;
		const bool bCachedDynamic = (Mask & 16) != 0;
		const bool bCachedSupports = (Mask & 32) != 0;
		const bool bSupports = (Mask & 64) != 0;
		const bool bResimValid = (Mask & 128) != 0;

		FVector ContactPoint(Record.Values[1], Record.Values[2], Record.Values[3]);
		if (!IsFiniteVector3(ContactPoint)) { ContactPoint = FVector::ZeroVector; }
		Wheel.ContactPoint = ContactPoint;
		FVector Normal(Record.Values[4], Record.Values[5], Record.Values[6]);
		Normal = Normal.GetSafeNormal();
		if (Normal.IsNearlyZero() || !IsFiniteVector3(Normal)) { Normal = FVector::UpVector; }
		Wheel.ContactNormal = Normal;
		Wheel.RaycastLength = FMath::Clamp(Record.Values[7], Wheel.MinLength, Wheel.MaxLength);
		Wheel.GroundFriction = SanitizeFriction(Record.Values[8], 1.0f);
		Wheel.GroundStaticFriction = SanitizeFriction(Record.Values[9], Wheel.GroundFriction);
		Wheel.bInContact = bInContact;
		Wheel.bPredictedContact = bPredicted;
		Wheel.bForceFullProbe = bForceFull;
		Wheel.bGroundSupportsConstraint = bSupports;
		const int32 ProbeAge = CirrovaClampRoundToInt(Record.Values[14], 0, 1000000);
		Wheel.LastFullProbeStep = ProbeStepCounter - ProbeAge;
		Wheel.CachedContactPoint = Wheel.ContactPoint;
		Wheel.CachedContactNormal = Wheel.ContactNormal;
		Wheel.CachedGroundFriction = Wheel.GroundFriction;
		Wheel.CachedGroundStaticFriction = Wheel.GroundStaticFriction;
		Wheel.CachedGroundParticle = FCirrovaParticleRef();
		Wheel.GroundParticle = FCirrovaParticleRef();
		Wheel.ContactVelocity = FVector::ZeroVector;
		Wheel.GroundVelocity = FVector::ZeroVector;
		const FQuat Basis(Record.Values[10], Record.Values[11], Record.Values[12], Record.Values[13]);
		CirrovaLodApplyBasisQuat(Basis, Wheel);

		if (bCacheValid && bInContact && !bCachedDynamic)
		{
			Wheel.bContactCacheValid = true;
			Wheel.bCachedDynamicGround = false;
			Wheel.bCachedGroundSupportsConstraint = bCachedSupports;
			Wheel.bResimGroundCacheValid = bResimValid;
			Wheel.ResimGroundCacheAge = 0;
			if (bResimValid)
			{
				Wheel.ResimGroundPoint = Wheel.ContactPoint;
				Wheel.ResimGroundNormal = Wheel.ContactNormal;
				Wheel.ResimGroundFriction = Wheel.GroundFriction;
				Wheel.ResimGroundStaticFriction = Wheel.GroundStaticFriction;
				Wheel.ResimGroundSupportsConstraint = bSupports;
			}
			Wheel.CachedGroundProxy = bResimValid ? Wheel.ResimGroundProxy : nullptr;
			Wheel.GroundProxy = Wheel.CachedGroundProxy;
		}
		else
		{
			Wheel.bContactCacheValid = false;
			Wheel.bCachedDynamicGround = false;
			Wheel.bCachedGroundSupportsConstraint = false;
			Wheel.CachedGroundProxy = nullptr;
			Wheel.bResimGroundCacheValid = false;
			Wheel.ResimGroundCacheAge = 0;
			Wheel.GroundProxy = nullptr;
			Wheel.bForceFullProbe = true;
		}
	}

	// 持久状态记录字段布局（固定紧凑，单记录 <= 16）。
	constexpr int32 CirrovaStateTireFieldCountA = 11;
	constexpr int32 CirrovaStateStabilityFieldCount = 6;
	constexpr int32 CirrovaStateSolverRowsPerRecord = 4;
	constexpr int32 CirrovaStateSolverRecordFieldCount = 16;

	int32 CirrovaStateWheelGroupKey(
		const FCirrovaVehicleRuntime& Runtime,
		const FCirrovaWheelRuntime& Wheel
	)
	{
		if (Runtime.bTrackedVehicle && Runtime.Tracks.IsValidIndex(Wheel.TrackRuntimeIndex))
		{
			return Runtime.Tracks[Wheel.TrackRuntimeIndex].ConfigIndex;
		}
		return -1;
	}

	bool CirrovaStateDecodeIntField(
		const float Value,
		int32& OutValue,
		const int32 MinValue,
		const int32 MaxValue
	)
	{
		if (!FMath::IsFinite(Value)) { return false; }
		const double Raw = static_cast<double>(Value);
		const double Rounded = FMath::RoundToDouble(Raw);
		if (FMath::Abs(Raw - Rounded) > 1.0e-3) { return false; }
		if (Rounded < static_cast<double>(MinValue) || Rounded > static_cast<double>(MaxValue)) { return false; }
		OutValue = static_cast<int32>(Rounded);
		return true;
	}

	bool CirrovaStateValidateTireSlot(const FCirrovaWheelFrictionPersistentSlot& Slot)
	{
		if (Slot.SlotOrdinal < 0) { return false; }
		const int32 ValidMask = static_cast<int32>(ECirrovaWheelFrictionPersistentGroupFlags::ValidMask);
		if ((Slot.GroupFlags & ~ValidMask) != 0) { return false; }
		const float FiniteValues[] = {
			Slot.AccumulatedLongitudinal,
			Slot.AccumulatedLateral,
			Slot.AccumulatedTireAngularImpulse,
			Slot.AccumulatedBrakeAngularImpulse,
			Slot.WarmStartLateralImpulse,
			Slot.LastAccumulatedLongitudinal,
			Slot.LastAccumulatedLateral,
			Slot.LastMaxLongitudinalImpulse,
			Slot.LastMaxLateralImpulse,
			Slot.LocalOmega,
			Slot.WheelInverseMass,
			Slot.MaxLongitudinalImpulse,
			Slot.MaxLateralImpulse,
			Slot.MaxBrakeAngularImpulse,
			Slot.GroupOmega,
			Slot.GroupInertiaKgCm2,
			Slot.GroupAccumulatedBrakeAngularImpulse,
			Slot.GroupMaxBrakeAngularImpulse,
			Slot.GroupStepAngularImpulseKgCm2s,
		};
		for (const float Value : FiniteValues)
		{
			if (!FMath::IsFinite(Value)) { return false; }
		}
		if (Slot.WheelInverseMass < 0.0f) { return false; }
		if (Slot.MaxLongitudinalImpulse < 0.0f
			|| Slot.MaxLateralImpulse < 0.0f
			|| Slot.MaxBrakeAngularImpulse < 0.0f
			|| Slot.LastMaxLongitudinalImpulse < 0.0f
			|| Slot.LastMaxLateralImpulse < 0.0f
			|| Slot.GroupInertiaKgCm2 < 0.0f
			|| Slot.GroupMaxBrakeAngularImpulse < 0.0f)
		{
			return false;
		}
		return true;
	}

	void CirrovaStateEncodeTireSlot(
		const FCirrovaWheelFrictionPersistentSlot& Slot,
		float OutA[CirrovaStateTireFieldCountA]
	)
	{
		OutA[0] = static_cast<float>(Slot.OwnerId);
		OutA[1] = static_cast<float>(Slot.GroupKey);
		OutA[2] = static_cast<float>(Slot.SlotOrdinal);
		OutA[3] = Slot.WarmStartLateralImpulse;
		OutA[4] = Slot.LastAccumulatedLongitudinal;
		OutA[5] = Slot.LastAccumulatedLateral;
		OutA[6] = Slot.LastMaxLongitudinalImpulse;
		OutA[7] = Slot.LastMaxLateralImpulse;
		OutA[8] = Slot.GroupOmega;
		OutA[9] = Slot.GroupInertiaKgCm2;
		OutA[10] = static_cast<float>(Slot.GroupFlags);
	}

	bool CirrovaStateDecodeTireSlot(
		const FCirrovaNetworkStateRecord& RecordA,
		FCirrovaWheelFrictionPersistentSlot& OutSlot
	)
	{
		if (RecordA.FieldCount != CirrovaStateTireFieldCountA) { return false; }
		FCirrovaWheelFrictionPersistentSlot Slot;
		if (!CirrovaStateDecodeIntField(RecordA.Values[0], Slot.OwnerId, -16777216, 16777216)) { return false; }
		if (!CirrovaStateDecodeIntField(RecordA.Values[1], Slot.GroupKey, -16777216, 16777216)) { return false; }
		if (!CirrovaStateDecodeIntField(RecordA.Values[2], Slot.SlotOrdinal, 0, 16777216)) { return false; }
		Slot.WarmStartLateralImpulse = RecordA.Values[3];
		Slot.LastAccumulatedLongitudinal = RecordA.Values[4];
		Slot.LastAccumulatedLateral = RecordA.Values[5];
		Slot.LastMaxLongitudinalImpulse = RecordA.Values[6];
		Slot.LastMaxLateralImpulse = RecordA.Values[7];
		Slot.GroupOmega = RecordA.Values[8];
		Slot.GroupInertiaKgCm2 = RecordA.Values[9];
		if (!CirrovaStateDecodeIntField(RecordA.Values[10], Slot.GroupFlags,
			0, static_cast<int32>(ECirrovaWheelFrictionPersistentGroupFlags::ValidMask)))
		{
			return false;
		}
		const float FiniteValues[] = {
			Slot.WarmStartLateralImpulse,
			Slot.LastAccumulatedLongitudinal,
			Slot.LastAccumulatedLateral,
			Slot.LastMaxLongitudinalImpulse,
			Slot.LastMaxLateralImpulse,
			Slot.GroupOmega,
			Slot.GroupInertiaKgCm2,
		};
		for (const float Value : FiniteValues)
		{
			if (!FMath::IsFinite(Value)) { return false; }
		}
		if (Slot.LastMaxLongitudinalImpulse < 0.0f || Slot.LastMaxLateralImpulse < 0.0f
			|| Slot.GroupInertiaKgCm2 < 0.0f)
		{
			return false;
		}
		OutSlot = Slot;
		return true;
	}

	void CirrovaStateMergeTirePersistent(
		FCirrovaWheelFrictionPersistentSlot& Target,
		const FCirrovaWheelFrictionPersistentSlot& Source
	)
	{
		Target.WarmStartLateralImpulse = Source.WarmStartLateralImpulse;
		Target.LastAccumulatedLongitudinal = Source.LastAccumulatedLongitudinal;
		Target.LastAccumulatedLateral = Source.LastAccumulatedLateral;
		Target.LastMaxLongitudinalImpulse = Source.LastMaxLongitudinalImpulse;
		Target.LastMaxLateralImpulse = Source.LastMaxLateralImpulse;
		Target.GroupOmega = Source.GroupOmega;
		Target.GroupInertiaKgCm2 = Source.GroupInertiaKgCm2;
		Target.GroupFlags = Source.GroupFlags;
	}

	void CirrovaStateEncodeStabilitySlot(
		const FCirrovaStabilityPersistentSlot& Slot,
		float OutValues[CirrovaStateStabilityFieldCount]
	)
	{
		OutValues[0] = static_cast<float>(Slot.OwnerId);
		OutValues[1] = Slot.AccumulatedImpulse;
		OutValues[2] = Slot.FrameCosPitchRoll;
		OutValues[3] = Slot.FrameAccumulatedImpulse;
		OutValues[4] = Slot.SubstepCosPitchRoll;
		OutValues[5] = static_cast<float>(Slot.Flags);
	}

	bool CirrovaStateDecodeStabilitySlot(
		const FCirrovaNetworkStateRecord& Record,
		FCirrovaStabilityPersistentSlot& OutSlot
	)
	{
		if (Record.FieldCount != CirrovaStateStabilityFieldCount) { return false; }
		FCirrovaStabilityPersistentSlot Slot;
		if (!CirrovaStateDecodeIntField(Record.Values[0], Slot.OwnerId, -16777216, 16777216)) { return false; }
		Slot.AccumulatedImpulse = Record.Values[1];
		Slot.FrameCosPitchRoll = Record.Values[2];
		Slot.FrameAccumulatedImpulse = Record.Values[3];
		Slot.SubstepCosPitchRoll = Record.Values[4];
		if (!CirrovaStateDecodeIntField(Record.Values[5], Slot.Flags,
			0, static_cast<int32>(ECirrovaStabilityPersistentFlags::ValidMask)))
		{
			return false;
		}
		if (!FMath::IsFinite(Slot.AccumulatedImpulse)
			|| !FMath::IsFinite(Slot.FrameCosPitchRoll)
			|| !FMath::IsFinite(Slot.FrameAccumulatedImpulse)
			|| !FMath::IsFinite(Slot.SubstepCosPitchRoll))
		{
			return false;
		}
		if (Slot.AccumulatedImpulse < 0.0f || Slot.FrameAccumulatedImpulse < 0.0f) { return false; }
		if (Slot.FrameCosPitchRoll < -1.0f || Slot.FrameCosPitchRoll > 1.0f) { return false; }
		if (Slot.SubstepCosPitchRoll < -1.0f || Slot.SubstepCosPitchRoll > 1.0f) { return false; }
		OutSlot = Slot;
		return true;
	}

	void CirrovaStateEncodeSolverRowsRecord(
		const std::vector<CirrovaContainer::FCirrovaSolverPersistentRow>& Rows,
		const int32 StartRow,
		float OutValues[CirrovaStateSolverRecordFieldCount]
	)
	{
		for (int32 SlotIndex = 0; SlotIndex < CirrovaStateSolverRowsPerRecord; ++SlotIndex)
		{
			const int32 RowIndex = StartRow + SlotIndex;
			float* Base = &OutValues[SlotIndex * 4];
			if (RowIndex < 0 || RowIndex >= static_cast<int32>(Rows.size()))
			{
				Base[0] = 0.0f;
				Base[1] = 0.0f;
				Base[2] = 0.0f;
				Base[3] = 0.0f;
				continue;
			}
			const CirrovaContainer::FCirrovaSolverPersistentRow& Row = Rows[RowIndex];
			const uint32 Key = Row.Key;
			Base[0] = static_cast<float>(Key & 0xFFFFu);
			Base[1] = static_cast<float>((Key >> 16) & 0xFFFFu);
			Base[2] = FMath::IsFinite(Row.AccumulatedImpulse) ? Row.AccumulatedImpulse : 0.0f;
			const int32 SafeFlags = FMath::Clamp(
				Row.Flags,
				0,
				static_cast<int32>(CirrovaContainer::ECirrovaSolverRowFlags::ValidMask)
			);
			// 0 表示空槽；有效行用 Flags+1 (1..8) 保证 Key==0 也无损。
			Base[3] = static_cast<float>(SafeFlags + 1);
		}
	}

	bool CirrovaStateDecodeSolverRowsRecord(
		const FCirrovaNetworkStateRecord& Record,
		const bool bLastRecord,
		TArray<CirrovaContainer::FCirrovaSolverPersistentRow>& OutRows,
		int32& OutCountInRecord
	)
	{
		if (Record.FieldCount != CirrovaStateSolverRecordFieldCount) { return false; }
		const int32 MaxEncodedFlags = static_cast<int32>(
			CirrovaContainer::ECirrovaSolverRowFlags::ValidMask) + 1;
		int32 Count = 0;
		bool bSawEmptySlot = false;
		for (int32 SlotIndex = 0; SlotIndex < CirrovaStateSolverRowsPerRecord; ++SlotIndex)
		{
			const float* Base = &Record.Values[SlotIndex * 4];
			const bool bAllZero = Base[0] == 0.0f && Base[1] == 0.0f && Base[2] == 0.0f && Base[3] == 0.0f;
			if (bAllZero)
			{
				bSawEmptySlot = true;
				continue;
			}
			if (bSawEmptySlot) { return false; }
			int32 KeyLo = 0;
			int32 KeyHi = 0;
			int32 FlagsEncoded = 0;
			if (!CirrovaStateDecodeIntField(Base[0], KeyLo, 0, 0xFFFF)) { return false; }
			if (!CirrovaStateDecodeIntField(Base[1], KeyHi, 0, 0xFFFF)) { return false; }
			if (!FMath::IsFinite(Base[2])) { return false; }
			if (!CirrovaStateDecodeIntField(Base[3], FlagsEncoded, 1, MaxEncodedFlags)) { return false; }
			CirrovaContainer::FCirrovaSolverPersistentRow Row;
			Row.Key = (static_cast<uint32>(KeyHi) << 16) | static_cast<uint32>(KeyLo);
			Row.AccumulatedImpulse = Base[2];
			Row.Flags = FlagsEncoded - 1;
			OutRows.Add(Row);
			++Count;
		}
		if (bLastRecord)
		{
			if (Count <= 0) { return false; }
		}
		else if (Count != CirrovaStateSolverRowsPerRecord)
		{
			return false;
		}
		OutCountInRecord = Count;
		return true;
	}

	void CirrovaStateConsumeSolverRows(FCirrovaVehicleRuntime& Runtime)
	{
		if (!Runtime.PendingConstraintState.bHasSolverRows) { return; }
		Runtime.PendingConstraintState.bHasSolverRows = false;
		CirrovaContainer::FCirrovaSolverPersistentState State = MoveTemp(
			Runtime.PendingConstraintState.SolverState
		);
		Runtime.PendingConstraintState.SolverState = CirrovaContainer::FCirrovaSolverPersistentState();
		if (!Runtime.Graph.IsValid() || !Runtime.Graph->Simulator) { return; }
		if (Runtime.Graph->Simulator->RestorePersistentState(State))
		{
			++Runtime.PersistentStateRestoredCount;
		}
		else
		{
			++Runtime.PersistentStateRejectedCount;
			UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具 %d：1D 约束行持久状态恢复失败（行集不匹配或数值非法）。"), Runtime.VehicleId);
		}
	}

	void CirrovaStateConsumeWheelFriction(
		FCirrovaWheelFrictionConstraints& Container,
		FCirrovaVehicleRuntime& Runtime
	)
	{
		if (Runtime.PendingConstraintState.TireStates.IsEmpty()) { return; }
		const TArray<FCirrovaPendingTirePersistentState> Pending = MoveTemp(
			Runtime.PendingConstraintState.TireStates
		);
		Runtime.PendingConstraintState.TireStates.Reset();

		TArray<FCirrovaWheelFrictionPersistentSlot> Current;
		Container.CapturePersistentState(FCirrovaWheelFrictionPersistentState::MaxPersistentSlots, Current);
		TArray<FCirrovaWheelFrictionPersistentSlot> Merged = Current;
		bool bAllMatched = true;
		for (const FCirrovaPendingTirePersistentState& Entry : Pending)
		{
			const FCirrovaWheelRuntime* Wheel = nullptr;
			for (const FCirrovaWheelRuntime& Candidate : Runtime.Wheels)
			{
				if (Candidate.StableId == Entry.StableId)
				{
					Wheel = &Candidate;
					break;
				}
			}
			if (!Wheel || Wheel->TireConstraintIndex == INDEX_NONE
				|| Entry.Slot.OwnerId != Runtime.VehicleId)
			{
				bAllMatched = false;
				break;
			}
			bool bReplaced = false;
			for (FCirrovaWheelFrictionPersistentSlot& Slot : Merged)
			{
				if (Slot.OwnerId == Entry.Slot.OwnerId
					&& Slot.GroupKey == Entry.Slot.GroupKey
					&& Slot.SlotOrdinal == Entry.Slot.SlotOrdinal)
				{
					CirrovaStateMergeTirePersistent(Slot, Entry.Slot);
					bReplaced = true;
					break;
				}
			}
			if (!bReplaced)
			{
				bAllMatched = false;
				break;
			}
		}
		if (!bAllMatched)
		{
			++Runtime.PersistentStateRejectedCount;
			UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具 %d：轮胎持久状态与当前约束槽位不匹配，已丢弃。"), Runtime.VehicleId);
			return;
		}
		if (Container.RestorePersistentState(Merged))
		{
			++Runtime.PersistentStateRestoredCount;
		}
		else
		{
			++Runtime.PersistentStateRejectedCount;
			UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具 %d：轮胎持久状态恢复失败。"), Runtime.VehicleId);
		}
	}

	void CirrovaStateConsumeStability(
		FCirrovaVehicleStabilityConstraints& Container,
		FCirrovaVehicleRuntime& Runtime
	)
	{
		if (!Runtime.PendingConstraintState.bHasStability) { return; }
		Runtime.PendingConstraintState.bHasStability = false;
		const FCirrovaStabilityPersistentSlot Slot = Runtime.PendingConstraintState.StabilitySlot;
		Runtime.PendingConstraintState.StabilitySlot = FCirrovaStabilityPersistentSlot();
		if (Slot.OwnerId != Runtime.VehicleId)
		{
			++Runtime.PersistentStateRejectedCount;
			UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具 %d：稳定性持久状态 OwnerId 不匹配，已丢弃。"), Runtime.VehicleId);
			return;
		}
		FCirrovaStabilityPersistentState State;
		State.Version = FCirrovaStabilityPersistentState::CurrentVersion;
		State.Slots.Add(Slot);
		if (Container.RestorePersistentState(State))
		{
			++Runtime.PersistentStateRestoredCount;
		}
		else
		{
			++Runtime.PersistentStateRejectedCount;
			UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具 %d：稳定性持久状态恢复失败。"), Runtime.VehicleId);
		}
	}

	/** 从当前运行态构建自描述状态记录（PT，任意线程可调用）。 */
	void BuildVehicleNetworkState(
		const FCirrovaVehicleRuntime& Runtime,
		FCirrovaNetworkState& OutState,
		const FCirrovaWheelFrictionConstraints* WheelConstraints = nullptr,
		const FCirrovaVehicleStabilityConstraints* StabilityConstraints = nullptr
	)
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
			const FCirrovaDrivetrainOutput& Drivetrain = Runtime.DrivetrainOutput;
			const float Values[5] = {
				static_cast<float>(static_cast<uint8>(Drivetrain.ShiftPhase)),
				Drivetrain.ClutchReleaseTimer,
				Drivetrain.LatencyTimer,
				Drivetrain.WheelSpeedAtClutchRPM,
				Drivetrain.bShiftBlockedBySlip ? 1.0f : 0.0f
			};
			AppendNetworkRecord(OutState, TEXT("Gearbox.Phase"), NetTypeGearboxPhase, MakeArrayView(Values, 5));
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
			float ContactValues[15] = {};
			CirrovaLodBuildWheelContactValues(Wheel, Runtime.ProbeStepCounter, ContactValues);
			AppendNetworkRecord(
				OutState,
				FString::Printf(TEXT("Wheel.%d.Contact"), Wheel.StableId),
				NetTypeWheelContact,
				MakeArrayView(ContactValues, 15)
			);
			if (Runtime.LeanAssistSettings.bEnabled)
			{
				const float LeanValues[9] = {
					Wheel.bLeanSampleValid ? 1.0f : 0.0f,
					static_cast<float>(Wheel.LeanSampleContactNormal.X),
					static_cast<float>(Wheel.LeanSampleContactNormal.Y),
					static_cast<float>(Wheel.LeanSampleContactNormal.Z),
					static_cast<float>(Wheel.LeanSampleContactLateral.X),
					static_cast<float>(Wheel.LeanSampleContactLateral.Y),
					static_cast<float>(Wheel.LeanSampleContactLateral.Z),
					Wheel.LeanSampleSuspensionImpulseNs,
					Wheel.LeanSampleLateralImpulseNs
				};
				AppendNetworkRecord(
					OutState,
					FString::Printf(TEXT("Wheel.%d.Lean"), Wheel.StableId),
					NetTypeWheelLean,
					MakeArrayView(LeanValues, 9)
				);
			}
		}
		{
			const float Values[3] = {
				Runtime.bPendingChangeUp ? 1.0f : 0.0f,
				Runtime.bPendingChangeDown ? 1.0f : 0.0f,
				Runtime.bPendingNeutralReset ? 1.0f : 0.0f
			};
			AppendNetworkRecord(OutState, TEXT("Runtime.Pulses"), NetTypePulses, MakeArrayView(Values, 3));
		}
		{
			const float Values[7] = {
				Runtime.bGravityOverrideActive ? 1.0f : 0.0f,
				Runtime.ActiveGravityOverrideMps2.X,
				Runtime.ActiveGravityOverrideMps2.Y,
				Runtime.ActiveGravityOverrideMps2.Z,
				Runtime.EffectiveWorldUp.X,
				Runtime.EffectiveWorldUp.Y,
				Runtime.EffectiveWorldUp.Z
			};
			AppendNetworkRecord(OutState, TEXT("Runtime.Gravity"), NetTypeGravity, MakeArrayView(Values, 7));
		}
		{
			const int32 Modulus = CirrovaComputeProbeStepModulus(
				Runtime.ActiveProbeInterval,
				Runtime.InactiveProbeInterval
			);
			const float Values[8] = {
				static_cast<float>(Runtime.ProbeStepCounter % Modulus),
				Runtime.bHasProbeSchedulerState ? 1.0f : 0.0f,
				Runtime.bPreviousProbeActive ? 1.0f : 0.0f,
				Runtime.bProbeActive ? 1.0f : 0.0f,
				0.0f,
				0.0f,
				0.0f,
				0.0f
			};
			AppendNetworkRecord(OutState, TEXT("Runtime.ContactLod"), NetTypeContactLod, MakeArrayView(Values, 8));
		}
		{
			const int32 LeanMask = (Runtime.bLeanActive ? 1 : 0)
				| (Runtime.bLeanSteeringLimited ? 2 : 0)
				| (Runtime.bLeanControllerEnabled ? 4 : 0);
			const float Values[11] = {
				static_cast<float>(LeanMask),
				static_cast<float>(Runtime.LeanTargetWorld.X),
				static_cast<float>(Runtime.LeanTargetWorld.Y),
				static_cast<float>(Runtime.LeanTargetWorld.Z),
				Runtime.LeanIntegralRadS,
				static_cast<float>(Runtime.AppliedImpulseNmS.X),
				static_cast<float>(Runtime.AppliedImpulseNmS.Y),
				static_cast<float>(Runtime.AppliedImpulseNmS.Z),
				Runtime.LeanAssistTorqueNm,
				Runtime.LeanTargetAngleDeg,
				Runtime.LeanCurrentAngleDeg
			};
			AppendNetworkRecord(OutState, TEXT("Runtime.LeanAssist"), NetTypeLeanAssist, MakeArrayView(Values, 11));
		}
		if (Runtime.bTrackedVehicle)
		{
			const float Values[4] = {
				Runtime.TrackedEngineOmega,
				Runtime.TrackLeftRatio,
				Runtime.TrackRightRatio,
				Runtime.bHasTrackRatios ? 1.0f : 0.0f
			};
			AppendNetworkRecord(OutState, TEXT("Runtime.TrackedDrivetrain"), NetTypeTrackedDrivetrain, MakeArrayView(Values, 4));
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

		// 约束/稳定性/1D 行持久状态记录（在现有记录之后按剩余槽位追加）。
		const int32 MaxUnits = static_cast<int32>(FCirrovaNetworkLimits::MaxUnits);
		auto HasRecordCapacity = [&OutState, MaxUnits]()
		{
			return OutState.Records.Num() < MaxUnits;
		};
		if (WheelConstraints && Runtime.VehicleId != INDEX_NONE && HasRecordCapacity())
		{
			TArray<FCirrovaWheelFrictionPersistentSlot> CapturedSlots;
			WheelConstraints->CapturePersistentState(
				FCirrovaWheelFrictionPersistentState::MaxPersistentSlots,
				CapturedSlots
			);
			for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
			{
				if (Wheel.TireConstraintIndex == INDEX_NONE) { continue; }
				if (MaxUnits - OutState.Records.Num() < 1) { break; }
				const int32 GroupKey = CirrovaStateWheelGroupKey(Runtime, Wheel);
				int32 SlotOrdinal = 0;
				for (const FCirrovaWheelRuntime& Other : Runtime.Wheels)
				{
					if (Other.TireConstraintIndex == INDEX_NONE) { continue; }
					if (CirrovaStateWheelGroupKey(Runtime, Other) != GroupKey) { continue; }
					if (Other.TireConstraintIndex < Wheel.TireConstraintIndex) { ++SlotOrdinal; }
				}
				const FCirrovaWheelFrictionPersistentSlot* FoundSlot = nullptr;
				for (const FCirrovaWheelFrictionPersistentSlot& Slot : CapturedSlots)
				{
					if (Slot.OwnerId == Runtime.VehicleId
						&& Slot.GroupKey == GroupKey
						&& Slot.SlotOrdinal == SlotOrdinal)
					{
						FoundSlot = &Slot;
						break;
					}
				}
				if (!FoundSlot || !CirrovaStateValidateTireSlot(*FoundSlot)) { continue; }
				float ValuesA[CirrovaStateTireFieldCountA] = {};
				CirrovaStateEncodeTireSlot(*FoundSlot, ValuesA);
				AppendNetworkRecord(
					OutState,
					FString::Printf(TEXT("Wheel.%d.TireState.A"), Wheel.StableId),
					NetTypeTireState,
					MakeArrayView(ValuesA, CirrovaStateTireFieldCountA)
				);
			}
		}
		if (StabilityConstraints && Runtime.VehicleId != INDEX_NONE && HasRecordCapacity())
		{
			FCirrovaStabilityPersistentState CapturedStability;
			StabilityConstraints->CapturePersistentState(CapturedStability);
			const FCirrovaStabilityPersistentSlot* FoundSlot = nullptr;
			for (const FCirrovaStabilityPersistentSlot& Slot : CapturedStability.Slots)
			{
				if (Slot.OwnerId == Runtime.VehicleId)
				{
					FoundSlot = &Slot;
					break;
				}
			}
			if (FoundSlot
				&& FMath::IsFinite(FoundSlot->AccumulatedImpulse)
				&& FMath::IsFinite(FoundSlot->FrameCosPitchRoll)
				&& FMath::IsFinite(FoundSlot->FrameAccumulatedImpulse)
				&& FMath::IsFinite(FoundSlot->SubstepCosPitchRoll)
				&& FoundSlot->AccumulatedImpulse >= 0.0f
				&& FoundSlot->FrameAccumulatedImpulse >= 0.0f
				&& FoundSlot->FrameCosPitchRoll >= -1.0f && FoundSlot->FrameCosPitchRoll <= 1.0f
				&& FoundSlot->SubstepCosPitchRoll >= -1.0f && FoundSlot->SubstepCosPitchRoll <= 1.0f
				&& (FoundSlot->Flags & ~static_cast<int32>(ECirrovaStabilityPersistentFlags::ValidMask)) == 0)
			{
				float Values[CirrovaStateStabilityFieldCount] = {};
				CirrovaStateEncodeStabilitySlot(*FoundSlot, Values);
				AppendNetworkRecord(
					OutState,
					TEXT("Runtime.Stability"),
					NetTypeStabilityState,
					MakeArrayView(Values, CirrovaStateStabilityFieldCount)
				);
			}
		}
		if (Runtime.Graph.IsValid() && Runtime.Graph->Simulator && HasRecordCapacity())
		{
			CirrovaContainer::FCirrovaSolverPersistentState SolverState;
			Runtime.Graph->Simulator->CapturePersistentState(SolverState);
			const int32 RowCount = static_cast<int32>(SolverState.Rows.size());
			if (RowCount > 0)
			{
				const int32 RecordCount = (RowCount + CirrovaStateSolverRowsPerRecord - 1)
					/ CirrovaStateSolverRowsPerRecord;
				const int32 Available = MaxUnits - OutState.Records.Num();
				const int32 EncodedRecords = FMath::Min(RecordCount, Available);
				for (int32 RecordIndex = 0; RecordIndex < EncodedRecords; ++RecordIndex)
				{
					float Values[CirrovaStateSolverRecordFieldCount] = {};
					CirrovaStateEncodeSolverRowsRecord(
						SolverState.Rows,
						RecordIndex * CirrovaStateSolverRowsPerRecord,
						Values
					);
					AppendNetworkRecord(
						OutState,
						FString::Printf(TEXT("Runtime.SolverRows.%d"), RecordIndex),
						NetTypeSolverRows,
						MakeArrayView(Values, CirrovaStateSolverRecordFieldCount)
					);
				}
			}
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
		int32& InOutUnknownRecordCount,
		TArray<bool>* bOutAppliedWheelContacts = nullptr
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
		const FCirrovaNetworkStateRecord* GravityRecord = nullptr;
		const FCirrovaNetworkStateRecord* GearboxPhaseRecord = nullptr;
		const FCirrovaNetworkStateRecord* ContactLodRecord = nullptr;
		const FCirrovaNetworkStateRecord* LeanRecord = nullptr;
		const FCirrovaNetworkStateRecord* TrackedRecord = nullptr;
		FindFixed(TEXT("Gearbox.Main"), NetTypeGearbox, 9, 9, GearboxRecord);
		FindFixed(TEXT("Clutch.Main"), NetTypeClutch, 2, 2, ClutchRecord);
		FindFixed(TEXT("TCS.Main"), NetTypeTCS, 1, 1, TCSRecord);
		FindFixed(TEXT("PrimeMover.Main"), NetTypePrimeMover, 5, 5, PrimeMoverRecord);
		FindFixed(TEXT("Runtime.Pulses"), NetTypePulses, 3, 3, PulseRecord);
		FindFixed(TEXT("Runtime.EventBaseline"), NetTypeEventBaseline, 1, static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit), BaselineRecord);
		FindFixed(TEXT("Runtime.Gravity"), NetTypeGravity, 7, 7, GravityRecord);
		FindFixed(TEXT("Gearbox.Phase"), NetTypeGearboxPhase, 5, 5, GearboxPhaseRecord);
		FindFixed(TEXT("Runtime.ContactLod"), NetTypeContactLod, 8, 8, ContactLodRecord);
		FindFixed(TEXT("Runtime.LeanAssist"), NetTypeLeanAssist, 11, 11, LeanRecord);
		if (Runtime.bTrackedVehicle)
		{
			FindFixed(TEXT("Runtime.TrackedDrivetrain"), NetTypeTrackedDrivetrain, 4, 4, TrackedRecord);
		}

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
		TArray<const FCirrovaNetworkStateRecord*> WheelContactRecords;
		WheelContactRecords.SetNum(Runtime.Wheels.Num());
		TArray<const FCirrovaNetworkStateRecord*> WheelLeanRecords;
		WheelLeanRecords.SetNum(Runtime.Wheels.Num());
		TArray<const FCirrovaNetworkStateRecord*> WheelTireRecordsA;
		WheelTireRecordsA.SetNum(Runtime.Wheels.Num());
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
			const FString ContactKey = FString::Printf(TEXT("Wheel.%d.Contact"), Runtime.Wheels[Index].StableId);
			ValidateKnown(
				CirrovaNetworkStableKeyHash(ContactKey),
				NetTypeWheelContact,
				15,
				15,
				WheelContactRecords[Index],
				bOk
			);
			const FString TireKeyA = FString::Printf(TEXT("Wheel.%d.TireState.A"), Runtime.Wheels[Index].StableId);
			ValidateKnown(
				CirrovaNetworkStableKeyHash(TireKeyA),
				NetTypeTireState,
				CirrovaStateTireFieldCountA,
				CirrovaStateTireFieldCountA,
				WheelTireRecordsA[Index],
				bOk
			);
			if (Runtime.LeanAssistSettings.bEnabled)
			{
				const FString LeanKey = FString::Printf(TEXT("Wheel.%d.Lean"), Runtime.Wheels[Index].StableId);
				ValidateKnown(
					CirrovaNetworkStableKeyHash(LeanKey),
					NetTypeWheelLean,
					9,
					9,
					WheelLeanRecords[Index],
					bOk
				);
			}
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
		const FCirrovaNetworkStateRecord* StabilityRecord = nullptr;
		FindFixed(TEXT("Runtime.Stability"), NetTypeStabilityState,
			CirrovaStateStabilityFieldCount, CirrovaStateStabilityFieldCount, StabilityRecord);
		TArray<const FCirrovaNetworkStateRecord*> SolverRowRecords;
		bool bSolverRowGap = false;
		for (int32 SolverIndex = 0; SolverIndex < static_cast<int32>(FCirrovaNetworkLimits::MaxUnits); ++SolverIndex)
		{
			const FCirrovaNetworkStateRecord* SolverRecord = nullptr;
			const FString SolverKey = FString::Printf(TEXT("Runtime.SolverRows.%d"), SolverIndex);
			const bool bKeyPresent = ValidateKnown(
				CirrovaNetworkStableKeyHash(SolverKey),
				NetTypeSolverRows,
				CirrovaStateSolverRecordFieldCount,
				CirrovaStateSolverRecordFieldCount,
				SolverRecord,
				bOk
			);
			if (bKeyPresent)
			{
				if (!SolverRecord) { continue; }
				if (SolverRowRecords.Num() != SolverIndex) { bSolverRowGap = true; }
				SolverRowRecords.Add(SolverRecord);
			}
		}
		if (bSolverRowGap) { bOk = false; }
		if (!bOk) { return false; }

		// 解析新增持久状态到临时结构，全部校验通过后才统一提交。
		FCirrovaPendingConstraintState ParsedPending = Runtime.PendingConstraintState;
		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			const FCirrovaNetworkStateRecord* RecordA = WheelTireRecordsA[Index];
			if (!RecordA) { continue; }
			FCirrovaWheelFrictionPersistentSlot DecodedSlot;
			if (!CirrovaStateDecodeTireSlot(*RecordA, DecodedSlot))
			{
				bOk = false;
				break;
			}
			const int32 StableId = Runtime.Wheels[Index].StableId;
			bool bReplaced = false;
			for (FCirrovaPendingTirePersistentState& PendingWheel : ParsedPending.TireStates)
			{
				if (PendingWheel.StableId == StableId)
				{
					PendingWheel.Slot = DecodedSlot;
					bReplaced = true;
					break;
				}
			}
			if (!bReplaced)
			{
				FCirrovaPendingTirePersistentState NewPending;
				NewPending.StableId = StableId;
				NewPending.Slot = DecodedSlot;
				ParsedPending.TireStates.Add(NewPending);
			}
		}
		if (bOk && StabilityRecord)
		{
			FCirrovaStabilityPersistentSlot DecodedStability;
			if (!CirrovaStateDecodeStabilitySlot(*StabilityRecord, DecodedStability))
			{
				bOk = false;
			}
			else
			{
				ParsedPending.bHasStability = true;
				ParsedPending.StabilitySlot = DecodedStability;
			}
		}
		if (bOk && !SolverRowRecords.IsEmpty())
		{
			TArray<CirrovaContainer::FCirrovaSolverPersistentRow> ParsedRows;
			for (int32 RecordIndex = 0; RecordIndex < SolverRowRecords.Num(); ++RecordIndex)
			{
				int32 RowCountInRecord = 0;
				const bool bLast = RecordIndex == SolverRowRecords.Num() - 1;
				if (!CirrovaStateDecodeSolverRowsRecord(
					*SolverRowRecords[RecordIndex], bLast, ParsedRows, RowCountInRecord))
				{
					bOk = false;
					break;
				}
			}
			if (bOk && (ParsedRows.Num() <= 0
				|| ParsedRows.Num() > CirrovaContainer::FCirrovaSolverPersistentState::MaxPersistentRows))
			{
				bOk = false;
			}
			if (bOk)
			{
				ParsedPending.SolverState = CirrovaContainer::FCirrovaSolverPersistentState();
				ParsedPending.SolverState.Version = CirrovaContainer::FCirrovaSolverPersistentState::CurrentVersion;
				ParsedPending.SolverState.Rows.reserve(static_cast<size_t>(ParsedRows.Num()));
				for (const CirrovaContainer::FCirrovaSolverPersistentRow& Row : ParsedRows)
				{
					ParsedPending.SolverState.Rows.push_back(Row);
				}
				ParsedPending.bHasSolverRows = true;
			}
		}
		if (!bOk) { return false; }

		// 模块持久状态先于运行态写入加载，失败时不半更新运行态。
		for (int32 Index = 0; Index < ModuleRecords.Num(); ++Index)
		{
			if (!ModuleRecords[Index] || !ModuleExecutors[Index]) { continue; }
			if (!ModuleExecutors[Index]->LoadPersistentState(
				ModuleRecords[Index]->Values,
				ModuleRecords[Index]->FieldCount))
			{
				return false;
			}
		}

		// 统计未映射/跳过的记录数供诊断（不视为失败）。
		int32 Recognized = 0;
		if (GearboxRecord) { ++Recognized; }
		if (ClutchRecord) { ++Recognized; }
		if (TCSRecord) { ++Recognized; }
		if (PrimeMoverRecord) { ++Recognized; }
		if (PulseRecord) { ++Recognized; }
		if (BaselineRecord) { ++Recognized; }
		if (GravityRecord) { ++Recognized; }
		if (GearboxPhaseRecord) { ++Recognized; }
		if (ContactLodRecord) { ++Recognized; }
		if (LeanRecord) { ++Recognized; }
		if (TrackedRecord) { ++Recognized; }
		for (const FCirrovaNetworkStateRecord* Record : PortRecords) { if (Record) { ++Recognized; } }
		for (const FCirrovaNetworkStateRecord* Record : WheelRecords) { if (Record) { ++Recognized; } }
		if (bOutAppliedWheelContacts)
		{
			bOutAppliedWheelContacts->Init(false, WheelContactRecords.Num());
		}
		for (int32 Index = 0; Index < WheelContactRecords.Num(); ++Index)
		{
			if (!WheelContactRecords[Index]) { continue; }
			++Recognized;
			if (bOutAppliedWheelContacts) { (*bOutAppliedWheelContacts)[Index] = true; }
		}
		for (const FCirrovaNetworkStateRecord* Record : WheelLeanRecords) { if (Record) { ++Recognized; } }
		for (const FCirrovaNetworkStateRecord* Record : WheelTireRecordsA) { if (Record) { ++Recognized; } }
		if (StabilityRecord) { ++Recognized; }
		for (const FCirrovaNetworkStateRecord* Record : SolverRowRecords) { if (Record) { ++Recognized; } }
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
				StateOut.CurrentGear = Runtime.Drivetrain.ClampGear(
					CirrovaClampRoundToInt(GearboxRecord->Values[0], -1000, 1000));
				StateOut.TargetGear = Runtime.Drivetrain.ClampGear(
					CirrovaClampRoundToInt(GearboxRecord->Values[1], -1000, 1000));
				StateOut.ShiftTimer = FMath::Max(GearboxRecord->Values[2], 0.0f);
				StateOut.ShiftFromGear = Runtime.Drivetrain.ClampGear(
					CirrovaClampRoundToInt(GearboxRecord->Values[3], -1000, 1000));
				StateOut.HysteresisTimer = FMath::Max(GearboxRecord->Values[4], 0.0f);
				StateOut.LastEngagedGear = Runtime.Drivetrain.ClampGear(
					CirrovaClampRoundToInt(GearboxRecord->Values[5], -1000, 1000));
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
		if (GearboxPhaseRecord)
		{
			const int32 PhaseValue = CirrovaClampRoundToInt(GearboxPhaseRecord->Values[0], 0, 3);
			Runtime.DrivetrainOutput.ShiftPhase = static_cast<CirrovaEngine::ECirrovaShiftPhase>(PhaseValue);
			Runtime.DrivetrainOutput.ClutchReleaseTimer = FMath::Max(GearboxPhaseRecord->Values[1], 0.0f);
			Runtime.DrivetrainOutput.LatencyTimer = FMath::Max(GearboxPhaseRecord->Values[2], 0.0f);
			Runtime.DrivetrainOutput.WheelSpeedAtClutchRPM = FMath::Max(GearboxPhaseRecord->Values[3], 0.0f);
			Runtime.DrivetrainOutput.bShiftBlockedBySlip = GearboxPhaseRecord->Values[4] > 0.5f;
			Runtime.Drivetrain.RestoreState(Runtime.DrivetrainOutput);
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
			const float MaxSteeringRad = (FMath::IsFinite(Wheel.SteeringMaxAngleRad)
				&& Wheel.SteeringMaxAngleRad > 0.0f)
				? Wheel.SteeringMaxAngleRad : Runtime.MaxSteeringAngle;
			Wheel.SteeringAngleRad = FMath::Clamp(Record.Values[1], -MaxSteeringRad, MaxSteeringRad);
			Wheel.SteeringTargetRad = FMath::Clamp(Record.Values[2], -MaxSteeringRad, MaxSteeringRad);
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
		if (GravityRecord)
		{
			Runtime.bHasRecordedGravityState = true;
			Runtime.bRecordedGravityOverride = GravityRecord->Values[0] > 0.5f;
			Runtime.RecordedGravityOverrideMps2 = FVector(
				GravityRecord->Values[1],
				GravityRecord->Values[2],
				GravityRecord->Values[3]
			);
			const FVector RecordedUp(
				GravityRecord->Values[4],
				GravityRecord->Values[5],
				GravityRecord->Values[6]
			);
			Runtime.RecordedEffectiveWorldUp = (IsFiniteVector3(RecordedUp) && !RecordedUp.IsNearlyZero())
				? RecordedUp.GetSafeNormal() : FVector::ZeroVector;
		}
		if (ContactLodRecord)
		{
			Runtime.ProbeStepCounter = CirrovaClampRoundToInt(ContactLodRecord->Values[0], 0, 1000000);
			Runtime.bHasProbeSchedulerState = ContactLodRecord->Values[1] > 0.5f;
			Runtime.bPreviousProbeActive = ContactLodRecord->Values[2] > 0.5f;
			Runtime.bProbeActive = ContactLodRecord->Values[3] > 0.5f;
			Runtime.PreviousActiveProbeInterval = Runtime.ActiveProbeInterval;
			Runtime.PreviousInactiveProbeInterval = Runtime.InactiveProbeInterval;
		}
		if (TrackedRecord)
		{
			Runtime.TrackedEngineOmega = TrackedRecord->Values[0];
			Runtime.TrackLeftRatio = FMath::Clamp(TrackedRecord->Values[1], -1.0f, 1.0f);
			Runtime.TrackRightRatio = FMath::Clamp(TrackedRecord->Values[2], -1.0f, 1.0f);
			Runtime.bHasTrackRatios = TrackedRecord->Values[3] > 0.5f;
		}
		if (LeanRecord)
		{
			const int32 LeanMask = CirrovaClampRoundToInt(LeanRecord->Values[0], 0, 255);
			Runtime.bLeanActive = (LeanMask & 1) != 0;
			Runtime.bLeanSteeringLimited = (LeanMask & 2) != 0;
			Runtime.bLeanControllerEnabled = (LeanMask & 4) != 0;
			const FVector LeanTarget(
				LeanRecord->Values[1], LeanRecord->Values[2], LeanRecord->Values[3]
			);
			Runtime.LeanTargetWorld = (IsFiniteVector3(LeanTarget) && !LeanTarget.IsNearlyZero())
				? LeanTarget.GetSafeNormal() : FVector::UpVector;
			Runtime.LeanIntegralRadS = LeanRecord->Values[4];
			Runtime.AppliedImpulseNmS = FVector(
				LeanRecord->Values[5], LeanRecord->Values[6], LeanRecord->Values[7]
			);
			Runtime.LeanAssistTorqueNm = LeanRecord->Values[8];
			Runtime.LeanTargetAngleDeg = LeanRecord->Values[9];
			Runtime.LeanCurrentAngleDeg = LeanRecord->Values[10];
		}
		if (BaselineRecord)
		{
			for (int32 Index = 0; Index < Runtime.Wheels.Num() && Index < BaselineRecord->FieldCount; ++Index)
			{
				const int32 Mask = CirrovaClampRoundToInt(BaselineRecord->Values[Index], 0, 255);
				FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
				Wheel.bInContact = (Mask & 1) != 0;
				Wheel.bWheelSlip = (Mask & 2) != 0;
				Wheel.bWheelLocked = (Mask & 4) != 0;
				Wheel.bSuspensionBottomedOut = (Mask & 8) != 0;
			}
		}
		for (int32 Index = 0; Index < WheelContactRecords.Num(); ++Index)
		{
			if (!WheelContactRecords[Index]) { continue; }
			CirrovaLodApplyWheelContactRecord(*WheelContactRecords[Index], Runtime.Wheels[Index], Runtime.ProbeStepCounter);
		}
		for (int32 Index = 0; Index < WheelLeanRecords.Num(); ++Index)
		{
			if (!WheelLeanRecords[Index]) { continue; }
			const FCirrovaNetworkStateRecord& Record = *WheelLeanRecords[Index];
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			Wheel.bLeanSampleValid = Record.Values[0] > 0.5f;
			if (Wheel.bLeanSampleValid)
			{
				FVector SampleNormal(Record.Values[1], Record.Values[2], Record.Values[3]);
				SampleNormal = SampleNormal.GetSafeNormal();
				if (SampleNormal.IsNearlyZero() || !IsFiniteVector3(SampleNormal))
				{
					SampleNormal = FVector::UpVector;
				}
				FVector SampleLateral(Record.Values[4], Record.Values[5], Record.Values[6]);
				SampleLateral = SampleLateral.GetSafeNormal();
				if (SampleLateral.IsNearlyZero() || !IsFiniteVector3(SampleLateral))
				{
					SampleLateral = FVector::RightVector;
				}
				Wheel.LeanSampleContactNormal = SampleNormal;
				Wheel.LeanSampleContactLateral = SampleLateral;
				Wheel.LeanSampleSuspensionImpulseNs = FMath::Max(Record.Values[7], 0.0f);
				Wheel.LeanSampleLateralImpulseNs = Record.Values[8];
			}
			else
			{
				Wheel.LeanSampleContactNormal = FVector::UpVector;
				Wheel.LeanSampleContactLateral = FVector::RightVector;
				Wheel.LeanSampleSuspensionImpulseNs = 0.0f;
				Wheel.LeanSampleLateralImpulseNs = 0.0f;
			}
		}
		// 约束/1D 行持久状态在绑定完成后由 PreSimulate 消费。
		Runtime.PendingConstraintState = MoveTemp(ParsedPending);
		return true;
	}

	bool ApplyVehicleSnapshot(
		FCirrovaVehicleRuntime& Runtime,
		const FCirrovaStateSnapshot& Snapshot,
		const FCirrovaParticleRef Particle,
		int32& InOutUnknownRecordCount
	)
	{
		if (Snapshot.ProtocolVersion != FCirrovaNetworkLimits::ProtocolVersion) { return false; }
		FCirrovaNetworkState State;
		State.ProtocolVersion = Snapshot.ProtocolVersion;
		State.LayoutHash = Snapshot.LayoutHash;
		State.Records = Snapshot.Records;
		TArray<bool> AppliedWheelContacts;
		if (!ApplyVehicleNetworkState(Runtime, State, InOutUnknownRecordCount, &AppliedWheelContacts)) { return false; }
		// 快照不携带轮胎松弛/压缩暂态：恢复后重置，避免用恢复前的暂态驱动新轨迹。
		for (int32 WheelIndex = 0; WheelIndex < Runtime.Wheels.Num(); ++WheelIndex)
		{
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[WheelIndex];
			const bool bContactApplied = AppliedWheelContacts.IsValidIndex(WheelIndex)
				&& AppliedWheelContacts[WheelIndex];
			if (!bContactApplied)
			{
				Wheel.bContactCacheValid = false;
				Wheel.bPredictedContact = false;
				Wheel.bForceFullProbe = true;
				CirrovaLodClearWheelCache(Wheel);
			}
			Wheel.GroundParticle = FCirrovaParticleRef();
			Wheel.CachedGroundParticle = FCirrovaParticleRef();
			Wheel.bRelaxationInitialized = false;
			Wheel.bLongitudinalRelaxationInitialized = false;
			Wheel.RelaxedSlipAngleRad = 0.0f;
			Wheel.RelaxedSurfaceSpeed = 0.0f;
			Wheel.SurfaceSpeed = Wheel.Omega * Wheel.Radius;
			Wheel.SlipRatio = 0.0f;
			Wheel.SlipAngleRad = 0.0f;
			Wheel.bSolved = false;
			Wheel.CompressionVelocity = 0.0f;
			Wheel.bCompressionVelocityClamped = false;
			Wheel.bUsingConstraintLength = false;
			Wheel.bConstraintLengthValid = false;
			Wheel.bConstraintPushOutValid = false;
			Wheel.bTwoBodyTireConstraintActive = false;
			Wheel.bTireConstraintApplied = false;
			Wheel.bTirePolicyApplied = false;
			Wheel.ConstraintLength = 0.0f;
			Wheel.ConstraintPushOut = FVector::ZeroVector;
			Wheel.ConstraintHardStopPushOut = FVector::ZeroVector;
			Wheel.SupportForce = FVector::ZeroVector;
			Wheel.TireForce = FVector::ZeroVector;
			Wheel.RollingResistance = 0.0f;
			Wheel.NormalLoad = 0.0f;
			Wheel.SuspensionForce = 0.0f;
			Wheel.AntiRollForce = 0.0f;
		}
		if (Snapshot.bHasChassisPose && Particle.IsValid())
		{
			const FVector Location = Snapshot.ChassisLocationCm;
			const FQuat Rotation = Snapshot.ChassisRotation;
			const FVector LinearVelocity = Snapshot.LinearVelocityCmPerSec;
			const FVector AngularVelocity = Snapshot.AngularVelocityRadPerSec;
			const bool bRotationFinite = FMath::IsFinite(Rotation.X) && FMath::IsFinite(Rotation.Y)
				&& FMath::IsFinite(Rotation.Z) && FMath::IsFinite(Rotation.W);
			const bool bRotationValid = bRotationFinite
				&& Rotation.SizeSquared() > 1.0e-12f;
			if (IsFiniteVector3(Location) && IsFiniteVector3(LinearVelocity)
				&& IsFiniteVector3(AngularVelocity) && bRotationValid)
			{
				const FQuat SafeRotation = Rotation.GetNormalized();
				FCirrovaPhysicsAdapter::SetParticleLocation(Particle, Location);
				FCirrovaPhysicsAdapter::SetParticleRotation(Particle, SafeRotation);
				FCirrovaPhysicsAdapter::SetParticleLinearVelocity(Particle, LinearVelocity);
				FCirrovaPhysicsAdapter::SetParticleAngularVelocity(Particle, AngularVelocity);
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
		const FCirrovaParticleRef Particle,
		const float SimTime,
		const FCirrovaWheelFrictionConstraints* WheelConstraints = nullptr,
		const FCirrovaVehicleStabilityConstraints* StabilityConstraints = nullptr
	)
	{
		if (!Runtime.NetworkBridge.IsValid()) { return; }
		if (Runtime.NetworkLayoutHash == 0)
		{
			Runtime.NetworkLayoutHash = ComputeVehicleLayoutHash(Runtime);
		}
		FCirrovaNetworkState State;
		BuildVehicleNetworkState(Runtime, State, WheelConstraints, StabilityConstraints);
		FCirrovaNetworkBridge* Bridge = Runtime.NetworkBridge.Get();
		FScopeLock Lock(&Bridge->Lock);
		Bridge->CurrentState = MoveTemp(State);
		Bridge->bHasCurrentState = true;
		Bridge->CurrentSimTime = SimTime;
		Bridge->bHasCurrentChassisPose = true;
		Bridge->CurrentChassisLocationCm = FCirrovaPhysicsAdapter::GetParticleLocation(Particle);
		Bridge->CurrentChassisRotation = FCirrovaPhysicsAdapter::GetParticleRotation(Particle);
		Bridge->CurrentChassisLinearVelocityCmPerSec = FCirrovaPhysicsAdapter::GetParticleLinearVelocity(Particle);
		Bridge->CurrentChassisAngularVelocityRadPerSec = FCirrovaPhysicsAdapter::GetParticleAngularVelocity(Particle);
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
		Neutral.ResetToNeutral();
		const FCirrovaNetworkControlSnapshot& Source = Snapshot ? *Snapshot : Neutral;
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
		Runtime.NetworkInputTimestampCounter = Runtime.NetworkInputTimestampCounter >= MAX_int32
			? 1
			: Runtime.NetworkInputTimestampCounter + 1;
		Out.InputTimestamp = Runtime.NetworkInputTimestampCounter;
		const uint32 NextGearSerial = Runtime.LastGearSerial == TNumericLimits<uint32>::Max()
			? 1u
			: Runtime.LastGearSerial + 1u;
		Out.GearSerial = (bResimulating || Out.Gear == Runtime.LastGearInput)
			? Runtime.LastGearSerial
			: NextGearSerial;
		CirrovaBuildPreparedNetworkChannels(Source, Out);
		Out.bUseNetworkInput = true;
		Out.bValid = true;
		return Out;
	}

	/** 重置物理线程积分/辅助状态（ResetVehicleState 请求，不重建物理状态）。 */
	void ResetRuntimeState(FCirrovaVehicleRuntime& Runtime)
	{
		if (Runtime.ResolvedSettings.IsValid() && !Runtime.ResolvedSettings->StepHooks.IsEmpty())
		{
			CirrovaInvokeStepHooks(Runtime, ECirrovaHookPhase::Reset, 0.0f, nullptr);
		}
		Runtime.Drivetrain.Reset();
		Runtime.DrivetrainOutput = FCirrovaDrivetrainOutput{};
		Runtime.DrivetrainTorques = FCirrovaDrivetrainTorques{};
		Runtime.TCSModulation = 1.0f;
		Runtime.bAutoHandbrakeActive = false;
		Runtime.bStaticHoldActive = false;
		Runtime.bLastChassisLocationValid = false;
		Runtime.LastEngineNetTorque = 0.0f;
		Runtime.LastEngineRPM = 0.0f;
		Runtime.LastClutchSlip = 0.0f;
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
		Runtime.ProbeStepCounter = 0;
		Runtime.bProbeActive = true;
		Runtime.bHasProbeSchedulerState = false;
		Runtime.bPreviousProbeActive = true;
		Runtime.PreviousActiveProbeInterval = Runtime.ActiveProbeInterval;
		Runtime.PreviousInactiveProbeInterval = Runtime.InactiveProbeInterval;
		Runtime.FullProbeCount = 0;
		Runtime.PredictionCount = 0;
		Runtime.SkippedNoContactCount = 0;
		Runtime.PredictionInvalidatedCount = 0;
		Runtime.CylinderProbeFallbackCount = 0;
		Runtime.TirePolicyRejectedCount = 0;
		Runtime.ResimGroundCacheHits = 0;
		Runtime.ResimGroundCacheMisses = 0;
		Runtime.ResimGroundDynamicInvalidations = 0;
		Runtime.bHasLastShiftGateEngineRPM = false;
		Runtime.LastShiftGateEngineRPM = 0.0f;
		Runtime.PendingConstraintState.Reset();
		Runtime.PersistentStateRestoredCount = 0;
		Runtime.PersistentStateRejectedCount = 0;
		Runtime.LeanTargetWorld = FVector::UpVector;
		Runtime.LeanIntegralRadS = 0.0f;
		Runtime.AppliedImpulseNmS = FVector::ZeroVector;
		Runtime.LeanAssistTorqueNm = 0.0f;
		Runtime.LeanTargetAngleDeg = 0.0f;
		Runtime.LeanCurrentAngleDeg = 0.0f;
		Runtime.LeanAssistLinearImpulseNs = FVector::ZeroVector;
		Runtime.bLeanAssistLinearCompensated = false;
		Runtime.bLeanActive = false;
		Runtime.bLeanSteeringLimited = false;
		Runtime.bLeanControllerEnabled = Runtime.LeanAssistSettings.bEnabled
			&& Runtime.LeanAssistSettings.bEnableLeanController;
		Runtime.bLeanIntegralDecayedThisStep = false;
		Runtime.TrackedEngineOmega = 0.0f;
		Runtime.TrackedEngineRPM = 0.0f;
		Runtime.bHasRecordedGravityState = false;
		Runtime.bRecordedGravityOverride = false;
		Runtime.RecordedGravityOverrideMps2 = FVector::ZeroVector;
		Runtime.RecordedEffectiveWorldUp = FVector::UpVector;
		Runtime.TrackLeftRatio = 1.0f;
		Runtime.TrackRightRatio = 1.0f;
		Runtime.bHasTrackRatios = false;
		for (FCirrovaTrackRuntime& Track : Runtime.Tracks)
		{
			Track.Omega = 0.0f;
			Track.SurfaceSpeedMps = 0.0f;
			Track.BrakeSignal = 0.0f;
			Track.BrakeTorqueCapacity = 0.0f;
			Track.TireGroupTorqueNm = 0.0f;
		}
		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			Wheel.bPredictedContact = false;
			Wheel.bForceFullProbe = true;
			CirrovaLodClearWheelCache(Wheel);
			Wheel.bLeanSampleValid = false;
			Wheel.LeanSampleContactNormal = FVector::UpVector;
			Wheel.LeanSampleContactLateral = FVector::RightVector;
			Wheel.LeanSampleSuspensionImpulseNs = 0.0f;
			Wheel.LeanSampleLateralImpulseNs = 0.0f;
			Wheel.GroundParticle = FCirrovaParticleRef();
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
			Wheel.bCylinderProbeApproximate = false;
			Wheel.Omega = 0.0f;
			Wheel.SurfaceSpeed = 0.0f;
			Wheel.SlipRatio = 0.0f;
			Wheel.SlipAngleRad = 0.0f;
			Wheel.RelaxedSlipAngleRad = 0.0f;
			Wheel.RelaxedSurfaceSpeed = 0.0f;
			Wheel.WheelTorque = 0.0f;
			Wheel.RollingResistance = 0.0f;
			Wheel.BrakeSignal = 0.0f;
			Wheel.BrakeTorqueCapacity = 0.0f;
			Wheel.bHandbrakeApplied = false;
			Wheel.bAutoHandbrakeActive = false;
			Wheel.bTireConstraintApplied = false;
			Wheel.bTirePolicyApplied = false;
			Wheel.bTwoBodyTireConstraintActive = false;
			Wheel.TireForces = CirrovaEngine::FTireForces{};
			Wheel.TireGroupOmegaRad = 0.0f;
			Wheel.TireGroupAngularImpulseKgCm2s = 0.0f;
			if (Runtime.ABSModulation.IsValidIndex(Index)) { Runtime.ABSModulation[Index] = 1.0f; }
		}
		if (Runtime.Graph && Runtime.Graph->Simulator)
		{
			for (const FCirrovaRotationStatePort& Binding : Runtime.RotationStatePorts)
			{
				if (Binding.Port.IsValid())
				{
					Runtime.Graph->Simulator->WriteOmega(Binding.Port, 0.0f);
				}
			}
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
			Wheel.bSolved = false;
			Wheel.bUsingConstraintLength = false;
			Wheel.bConstraintLengthValid = false;
			Wheel.bConstraintPushOutValid = false;
			Wheel.ConstraintLength = 0.0f;
			Wheel.ConstraintPushOut = FVector::ZeroVector;
			Wheel.ConstraintHardStopPushOut = FVector::ZeroVector;
			Wheel.CurrentLength = Wheel.RestLength;
			Wheel.RaycastLength = Wheel.RestLength;
			Wheel.Compression = 0.0f;
			Wheel.PreviousCompression = 0.0f;
			Wheel.CompressionVelocity = 0.0f;
			Wheel.bCompressionVelocityClamped = false;
			Wheel.RelaxedSlipAngleRad = 0.0f;
			Wheel.ContactVelocity = FVector::ZeroVector;
			Wheel.GroundVelocity = FVector::ZeroVector;
			Wheel.bResimGroundCacheValid = false;
			Wheel.ResimGroundCacheAge = 0;
			Wheel.ResimGroundProxy = nullptr;
			Wheel.GroundParticle = FCirrovaParticleRef();
			Wheel.bPredictedContact = false;
			Wheel.bForceFullProbe = true;
			Wheel.bCylinderProbeApproximate = false;
			Wheel.GroundProxy = nullptr;
			Wheel.bGroundSupportsConstraint = false;
			CirrovaLodClearWheelCache(Wheel);
			Wheel.bLeanSampleValid = false;
			Wheel.LeanSampleContactNormal = FVector::UpVector;
			Wheel.LeanSampleContactLateral = FVector::RightVector;
			Wheel.LeanSampleSuspensionImpulseNs = 0.0f;
			Wheel.LeanSampleLateralImpulseNs = 0.0f;
		}
		Runtime.bHasProbeSchedulerState = false;
		Runtime.bLeanActive = false;
		Runtime.LeanAssistTorqueNm = 0.0f;
		Runtime.AppliedImpulseNmS = FVector::ZeroVector;
		Runtime.LeanAssistLinearImpulseNs = FVector::ZeroVector;
		Runtime.bLeanAssistLinearCompensated = false;
		Runtime.bLeanSteeringLimited = false;
	}

	/** 推进齿轮箱状态机并写入挡位/油门/离合信号（每物理步一次）。 */
	void UpdateDrivetrainState(FCirrovaVehicleRuntime& Runtime, const float DeltaTime)
	{
		if (!Runtime.Graph || !Runtime.Graph->Simulator) { return; }
		float EngineOmega = ReadPrimaryEngineOmega(Runtime, Runtime.Graph->Simulator.Get());
		if (Runtime.bTrackedVehicle)
		{
			CirrovaContainer::FSimulator* Simulator = Runtime.Graph->Simulator.Get();
			float FastestOmega = 0.0f;
			float FastestDiffRatio = 6.0f;
			bool bHasTrack = false;
			for (FCirrovaTrackRuntime& Track : Runtime.Tracks)
			{
				float TrackOmega = 0.0f;
				if (Simulator && Track.DrivePort.IsValid()
					&& Simulator->ReadOmega(Track.DrivePort, TrackOmega)
					&& FMath::IsFinite(TrackOmega))
				{
					Track.Omega = TrackOmega;
				}
				else
				{
					TrackOmega = FMath::IsFinite(Track.Omega) ? Track.Omega : 0.0f;
				}
				if (!bHasTrack || FMath::Abs(TrackOmega) > FMath::Abs(FastestOmega))
				{
					FastestOmega = TrackOmega;
					FastestDiffRatio = Track.DifferentialRatio;
					bHasTrack = true;
				}
			}
			const FCirrovaDrivetrainConfig& Config = Runtime.Drivetrain.GetConfig();
			const float GearRatio = Runtime.Drivetrain.EffectiveGearRatio(Runtime.DrivetrainOutput.CurrentGear);
			const bool bClutchEngaged = !Config.bUseClutch
				|| Runtime.DrivetrainOutput.ClutchEngagement >= 0.05f;
			if (bHasTrack && Runtime.DrivetrainOutput.bInitialized
				&& Runtime.DrivetrainOutput.CurrentGear != 0
				&& FMath::Abs(GearRatio) > KINDA_SMALL_NUMBER && bClutchEngaged)
			{
				float DrivenOmega = CirrovaEngine::ComputeTrackedEngineOmega(
					FastestOmega,
					GearRatio,
					FastestDiffRatio
				);
				// 履带接合时发动机转速由最快履带换算并钳制到怠速下限（Jolt SetCurrentRPM 的 minRPM 语义），
				// 避免车辆静止受静摩擦保持时发动机无载升到高转速/零扭矩。
				const float IdleOmega = FMath::Max(
					Runtime.Drivetrain.IdleRPM() * 2.0f * static_cast<float>(PI) / 60.0f,
					1.0f
				);
				if (!FMath::IsFinite(DrivenOmega) || FMath::Abs(DrivenOmega) < IdleOmega)
				{
					DrivenOmega = IdleOmega;
				}
				EngineOmega = DrivenOmega;
				const float MaxOmega = Runtime.Drivetrain.MaxPrimeOmega();
				if (MaxOmega > 0.0f) { EngineOmega = FMath::Clamp(EngineOmega, -MaxOmega, MaxOmega); }
				Runtime.TrackedEngineOmega = EngineOmega;
			}
			else
			{
				EngineOmega = FMath::IsFinite(Runtime.TrackedEngineOmega) ? Runtime.TrackedEngineOmega : 0.0f;
			}
			Runtime.TrackedEngineRPM = FMath::IsFinite(EngineOmega)
				? FMath::Abs(EngineOmega) * 60.0f / static_cast<float>(2.0 * PI)
				: 0.0f;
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

		const FCirrovaDrivetrainConfig& DriveConfig = Runtime.Drivetrain.GetConfig();
		const float SlipGateThreshold = FMath::IsFinite(DriveConfig.ShiftUpSlipGateThreshold)
			? FMath::Max(DriveConfig.ShiftUpSlipGateThreshold, 0.0f)
			: 0.1f;
		bool bAnyDrivenSlipping = false;
		for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
		{
			if (!Runtime.DrivenWheels.IsValidIndex(Index) || Runtime.DrivenWheels[Index] == 0) { continue; }
			const FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
			if (!Wheel.bInContact || !FMath::IsFinite(Wheel.SlipRatio)
				|| FMath::Abs(Wheel.SlipRatio) > SlipGateThreshold)
			{
				bAnyDrivenSlipping = true;
				break;
			}
		}
		const float CurrentRPM = FMath::IsFinite(EngineOmega)
			? FMath::Abs(EngineOmega) * 60.0f / static_cast<float>(2.0 * PI)
			: 0.0f;
		const float PreviousRPM = Runtime.bHasLastShiftGateEngineRPM
			? Runtime.LastShiftGateEngineRPM
			: CurrentRPM;
		DrivetrainInput.bAnyDrivenWheelSlipping = bAnyDrivenSlipping;
		DrivetrainInput.bRPMIncreasing = !Runtime.bHasLastShiftGateEngineRPM || CurrentRPM >= PreviousRPM;
		DrivetrainInput.PreviousRPM = PreviousRPM;
		{
			const float GearRatio = Runtime.Drivetrain.EffectiveGearRatio(Runtime.DrivetrainOutput.CurrentGear);
			float OmegaSum = 0.0f;
			int32 DrivenCount = 0;
			for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
			{
				if (!Runtime.DrivenWheels.IsValidIndex(Index) || Runtime.DrivenWheels[Index] == 0) { continue; }
				const float WheelOmega = Runtime.Wheels[Index].Omega;
				if (FMath::IsFinite(WheelOmega))
				{
					OmegaSum += WheelOmega;
					++DrivenCount;
				}
			}
			const float MeanOmega = DrivenCount > 0 ? OmegaSum / static_cast<float>(DrivenCount) : 0.0f;
			DrivetrainInput.WheelSpeedAtClutchRPM = (DrivenCount > 0
				&& FMath::IsFinite(GearRatio) && FMath::Abs(GearRatio) > KINDA_SMALL_NUMBER)
				? FMath::Abs(MeanOmega * GearRatio) * 60.0f / static_cast<float>(2.0 * PI)
				: 0.0f;
		}
		Runtime.LastShiftGateEngineRPM = CurrentRPM;
		Runtime.bHasLastShiftGateEngineRPM = true;
		Runtime.Drivetrain.UpdateState(DrivetrainInput, Runtime.DrivetrainOutput);

		// 一次性脉冲在首个消费步后清零，避免同帧多子步重复换挡。
		Runtime.bPendingChangeUp = false;
		Runtime.bPendingChangeDown = false;
		Runtime.bPendingNeutralReset = false;

		WriteThrottleSignals(Runtime, Runtime.LastThrottleInput * Runtime.TCSModulation);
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

	/** 履带传动每子步扭矩注入（发动机扭矩 → 履带差速/左右比，含最大轮速门控与角阻尼）。 */
	void CirrovaApplyTrackedStepTorques(FCirrovaVehicleRuntime& Runtime, const float StepDeltaTime)
	{
		if (!Runtime.Graph || !Runtime.Graph->Simulator || Runtime.Tracks.IsEmpty()) { return; }
		CirrovaContainer::FSimulator* Simulator = Runtime.Graph->Simulator.Get();
		if (!Simulator) { return; }
		const FCirrovaDrivetrainConfig& Config = Runtime.Drivetrain.GetConfig();

		float FastestOmega = 0.0f;
		float FastestDiffRatio = Runtime.Tracks[0].DifferentialRatio;
		bool bHasTrack = false;
		for (FCirrovaTrackRuntime& Track : Runtime.Tracks)
		{
			float TrackOmega = 0.0f;
			if (Track.DrivePort.IsValid() && Simulator->ReadOmega(Track.DrivePort, TrackOmega)
				&& FMath::IsFinite(TrackOmega))
			{
				Track.Omega = TrackOmega;
			}
			else
			{
				TrackOmega = FMath::IsFinite(Track.Omega) ? Track.Omega : 0.0f;
			}
			if (!bHasTrack || FMath::Abs(TrackOmega) > FMath::Abs(FastestOmega))
			{
				FastestOmega = TrackOmega;
				FastestDiffRatio = Track.DifferentialRatio;
				bHasTrack = true;
			}
		}

		const float GearRatio = Runtime.Drivetrain.EffectiveGearRatio(Runtime.DrivetrainOutput.CurrentGear);
		const bool bGearEngaged = Runtime.DrivetrainOutput.CurrentGear != 0
			&& FMath::Abs(GearRatio) > KINDA_SMALL_NUMBER;
		const bool bClutchEngaged = !Config.bUseClutch
			|| Runtime.DrivetrainOutput.ClutchEngagement >= 0.05f;
		const bool bDrivetrainEngaged = bGearEngaged && bClutchEngaged;
		float EngineOmega = FMath::IsFinite(Runtime.TrackedEngineOmega) ? Runtime.TrackedEngineOmega : 0.0f;
		const float IdleOmega = FMath::Max(
			Runtime.Drivetrain.IdleRPM() * 2.0f * static_cast<float>(PI) / 60.0f,
			1.0f
		);
		bool bHasDrivenOmega = false;
		if (bHasTrack && bDrivetrainEngaged)
		{
			float DrivenOmega = CirrovaEngine::ComputeTrackedEngineOmega(FastestOmega, GearRatio, FastestDiffRatio);
			if (!FMath::IsFinite(DrivenOmega) || FMath::Abs(DrivenOmega) < IdleOmega)
			{
				DrivenOmega = IdleOmega;
			}
			EngineOmega = DrivenOmega;
			const float MaxOmega = Runtime.Drivetrain.MaxPrimeOmega();
			if (MaxOmega > 0.0f) { EngineOmega = FMath::Clamp(EngineOmega, -MaxOmega, MaxOmega); }
			Runtime.TrackedEngineOmega = EngineOmega;
			bHasDrivenOmega = true;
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

		if (bDrivetrainEngaged && bHasDrivenOmega)
		{
			// EngineOmega 已在 ComputeStepTorques 前按履带速度/怠速下限设定，保留该耦合值。
			Runtime.TrackedEngineOmega = EngineOmega;
		}
		else
		{
			const float Inertia = Config.EngineInertia > 1.0e-6f ? Config.EngineInertia : 0.5f;
			float NewOmega = EngineOmega + Runtime.DrivetrainTorques.NetTorque * StepDeltaTime / Inertia;
			if (!FMath::IsFinite(NewOmega)) { NewOmega = 0.0f; }
			const float MaxOmega = Runtime.Drivetrain.MaxPrimeOmega();
			if (MaxOmega > 0.0f) { NewOmega = FMath::Clamp(NewOmega, -MaxOmega, MaxOmega); }
			Runtime.TrackedEngineOmega = NewOmega;
			EngineOmega = NewOmega;
		}
		Runtime.TrackedEngineRPM = FMath::IsFinite(EngineOmega)
			? FMath::Abs(EngineOmega) * 60.0f / static_cast<float>(2.0 * PI)
			: 0.0f;

		const float ClutchFactor = Config.bUseClutch
			? FMath::Clamp(Runtime.DrivetrainOutput.ClutchEngagement, 0.0f, 1.0f)
			: 1.0f;
		const float TransmissionTorque = bDrivetrainEngaged
			? Runtime.DrivetrainTorques.NetTorque * GearRatio * ClutchFactor
			: 0.0f;

		for (FCirrovaTrackRuntime& Track : Runtime.Tracks)
		{
			const float SideRatio = Track.Side == ECirrovaTrackSide::Left
				? Runtime.TrackLeftRatio
				: Runtime.TrackRightRatio;
			const float SafeSideRatio = FMath::IsFinite(SideRatio) ? FMath::Clamp(SideRatio, -1.0f, 1.0f) : 1.0f;
			float DriveTorque = 0.0f;
			if (bDrivetrainEngaged && FMath::Abs(TransmissionTorque) > 0.0f)
			{
				const float MaxTrackOmega = CirrovaEngine::ComputeTrackMaxOmega(
					EngineOmega,
					GearRatio,
					Track.DifferentialRatio,
					SafeSideRatio
				);
				if (CirrovaEngine::PassesTrackMaxOmegaGate(Track.Omega, MaxTrackOmega))
				{
					DriveTorque = CirrovaEngine::ComputeTrackTorque(
						TransmissionTorque,
						Track.DifferentialRatio,
						SafeSideRatio
					);
				}
			}
			float EffectiveInertia = FMath::Max(Track.InertiaKgM2, 0.0f);
			float PortInertia = 0.0f;
			if (Track.DrivePort.IsValid()
				&& Simulator->EffectiveInertia(Track.DrivePort, PortInertia)
				&& FMath::IsFinite(PortInertia) && PortInertia > 0.0f)
			{
				EffectiveInertia = PortInertia;
			}
			float DampingTorque = 0.0f;
			if (FMath::IsFinite(Track.AngularDamping) && Track.AngularDamping > 0.0f)
			{
				DampingTorque = -Track.AngularDamping * EffectiveInertia * (FMath::IsFinite(Track.Omega) ? Track.Omega : 0.0f);
			}
			const float TireTorque = FMath::IsFinite(Track.TireGroupTorqueNm) ? Track.TireGroupTorqueNm : 0.0f;
			const float TotalTorque = FMath::IsFinite(DriveTorque) && FMath::IsFinite(DampingTorque)
				? DriveTorque + DampingTorque + TireTorque
				: 0.0f;
			if (Track.DrivePort.IsValid())
			{
				Simulator->WriteTorque(Track.DrivePort, 0.0f);
				if (!FMath::IsNearlyZero(TotalTorque))
				{
					Simulator->AddTorque(Track.DrivePort, TotalTorque);
				}
			}
		}
		Runtime.LastEngineNetTorque = Runtime.DrivetrainTorques.NetTorque;
		Runtime.bLastOverRev = Runtime.DrivetrainTorques.bOverRev;
		Runtime.bLastCreepActive = Runtime.DrivetrainTorques.bIdleCreepActive;
		Runtime.bLastTorqueRateLimited = Runtime.DrivetrainTorques.bFreeRevRateLimited;
	}

	/** 每个一维求解步前按当前角速度计算并注入原动机扭矩（统一加法写入）。 */
	void ApplyDrivetrainStepTorques(FCirrovaVehicleRuntime& Runtime, const float StepDeltaTime)
	{
		if (!Runtime.Graph || !Runtime.Graph->Simulator) { return; }
		if (Runtime.bTrackedVehicle)
		{
			CirrovaApplyTrackedStepTorques(Runtime, StepDeltaTime);
			return;
		}
		float EngineOmega = ReadPrimaryEngineOmega(Runtime, Runtime.Graph->Simulator.Get());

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

		WriteThrottleSignals(Runtime, Runtime.DrivetrainTorques.ThrottleSignal);
		if (Runtime.ClutchEngagePort.IsValid())
		{
			Runtime.Graph->Simulator->WriteSignal(
				Runtime.ClutchEngagePort,
				Runtime.DrivetrainOutput.ClutchEngagement
			);
		}
		if (Runtime.bDrivetrainTorqueInjectionEnabled && Runtime.EngineShaftPort.IsValid())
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
			const FCirrovaDrivetrainConfig& DampingConfig = Runtime.Drivetrain.GetConfig();
			const float EngineDamping = DampingConfig.EngineAngularDamping;
			if (FMath::IsFinite(EngineDamping) && EngineDamping > 0.0f)
			{
				float EngineDampingOmega = 0.0f;
				if (Runtime.Graph->Simulator->ReadOmega(Runtime.EngineShaftPort, EngineDampingOmega)
					&& FMath::IsFinite(EngineDampingOmega))
				{
					const float EngineInertia = DampingConfig.EngineInertia > 1.0e-6f
						? DampingConfig.EngineInertia : 0.5f;
					Runtime.Graph->Simulator->AddTorque(
						Runtime.EngineShaftPort,
						-EngineDamping * EngineInertia * EngineDampingOmega
					);
				}
			}
		}
		Runtime.LastEngineNetTorque = Runtime.DrivetrainTorques.NetTorque;
		Runtime.bLastOverRev = Runtime.DrivetrainTorques.bOverRev;
		Runtime.bLastCreepActive = Runtime.DrivetrainTorques.bIdleCreepActive;
		Runtime.bLastTorqueRateLimited = Runtime.DrivetrainTorques.bFreeRevRateLimited;
	}

	/** 把本步钩子轴扭矩命令按稳定端口索引施加到 1D 仿真器（越界/非有限值清洗）。 */
	void CirrovaApplyHookShaftTorques(FCirrovaVehicleRuntime& Runtime)
	{
		if (!Runtime.Graph || !Runtime.Graph->Simulator || !Runtime.ResolvedSettings.IsValid()) { return; }
		if (Runtime.ResolvedSettings->StepHooks.IsEmpty()) { return; }
		const int32 HookCount = FMath::Min(
			Runtime.ResolvedSettings->StepHooks.Num(),
			Runtime.HookShaftCommandBuffers.Num()
		);
		for (int32 HookIndex = 0; HookIndex < HookCount; ++HookIndex)
		{
			for (const FCirrovaHookShaftTorqueCommand& Command
				: Runtime.HookShaftCommandBuffers[HookIndex].GetCommands())
			{
				if (Command.ShaftPortIndex < 0
					|| !Runtime.RotationStatePorts.IsValidIndex(Command.ShaftPortIndex)) { continue; }
				const CirrovaContainer::FPortId Port =
					Runtime.RotationStatePorts[Command.ShaftPortIndex].Port;
				if (!Port.IsValid() || !FMath::IsFinite(Command.TorqueNm)) { continue; }
				const float ClampedTorque = FMath::Clamp(Command.TorqueNm, -1.0e7f, 1.0e7f);
				if (FMath::IsNearlyZero(ClampedTorque)) { continue; }
				Runtime.Graph->Simulator->AddTorque(Port, ClampedTorque);
			}
		}
	}

	/** 一维求解后的轮端/原动机角速度隐式阻尼：ω' = ω / (1 + c·dt)。 */
	void ApplyOneDimensionalAngularDamping(FCirrovaVehicleRuntime& Runtime, const float DeltaTime)
	{
		if (!Runtime.Graph || !Runtime.Graph->Simulator) { return; }
		if (!FMath::IsFinite(DeltaTime) || DeltaTime <= 0.0f) { return; }
		CirrovaContainer::FSimulator* Simulator = Runtime.Graph->Simulator.Get();
		if (!Simulator) { return; }
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			const float Damping = Wheel.WheelAngularDamping;
			if (!FMath::IsFinite(Damping) || Damping <= 0.0f || !Wheel.ShaftPort.IsValid()) { continue; }
			float Omega = 0.0f;
			if (!Simulator->ReadOmega(Wheel.ShaftPort, Omega) || !FMath::IsFinite(Omega)) { continue; }
			const float Damped = Omega / (1.0f + Damping * DeltaTime);
			if (!FMath::IsFinite(Damped)) { continue; }
			if (Simulator->WriteOmega(Wheel.ShaftPort, Damped))
			{
				Wheel.Omega = Damped;
			}
		}
		const FCirrovaDrivetrainConfig& Config = Runtime.Drivetrain.GetConfig();
		const float EngineDamping = Config.EngineAngularDamping;
		if (FMath::IsFinite(EngineDamping) && EngineDamping > 0.0f && Runtime.bTrackedVehicle)
		{
			const float EngineOmega = FMath::IsFinite(Runtime.TrackedEngineOmega) ? Runtime.TrackedEngineOmega : 0.0f;
			const float Damped = EngineOmega / (1.0f + EngineDamping * DeltaTime);
			Runtime.TrackedEngineOmega = FMath::IsFinite(Damped) ? Damped : 0.0f;
		}
	}

	/** 可选硬钳制原动机最大角速度（默认关闭保旧行为）。 */
	void ApplyEngineOmegaClamp(FCirrovaVehicleRuntime& Runtime)
	{
		const FCirrovaDrivetrainConfig& Config = Runtime.Drivetrain.GetConfig();
		if (!Config.bClampEngineMaxOmega || !Runtime.Graph || !Runtime.Graph->Simulator) { return; }
		if (Runtime.bTrackedVehicle)
		{
			const float MaxOmega = Runtime.Drivetrain.MaxPrimeOmega();
			if (MaxOmega > 0.0f && FMath::IsFinite(Runtime.TrackedEngineOmega))
			{
				Runtime.TrackedEngineOmega = FMath::Clamp(Runtime.TrackedEngineOmega, -MaxOmega, MaxOmega);
			}
			return;
		}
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


	/** 物理步准备：接触解、悬挂载荷、轮胎约束输入与外力施加。 */
	void PrepareVehicle(
		const float DeltaTime,
		const FCirrovaVehicleAsyncInput& Input,
		FCirrovaWheelFrictionConstraints* WheelConstraints,
		FCirrovaVehicleRuntime& Runtime,
		const FCirrovaParticleRef Particle
	)
	{
		FVector ParticlePosition = FCirrovaPhysicsAdapter::GetParticleLocation(Particle);
		FQuat ParticleRotation = FCirrovaPhysicsAdapter::GetParticleRotation(Particle);
		FVector ParticleLinearVelocity = FCirrovaPhysicsAdapter::GetParticleLinearVelocity(Particle);
		FVector ParticleAngularVelocity = FCirrovaPhysicsAdapter::GetParticleAngularVelocity(Particle);
		FVector ChassisLocation = ParticlePosition;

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
		Runtime.bLocalControl = Input.bLocalControl;
		Runtime.VehicleId = Input.VehicleId;

		// 有效重力（覆盖优先/重演记录优先）与世界 Up；旧默认关闭时与输入重力数值等价。
		const FVector BaseGravity = IsFiniteVector3(Input.GravityMps2)
			? Input.GravityMps2
			: Runtime.InputGravityMps2;
		const bool bRecordedGravity = Runtime.bResimulating && Runtime.bHasRecordedGravityState;
		bool bGravityOverride = false;
		FVector GravityOverrideVector = FVector(0.0f, 0.0f, -9.8f);
		if (bRecordedGravity)
		{
			bGravityOverride = Runtime.bRecordedGravityOverride
				&& IsFiniteVector3(Runtime.RecordedGravityOverrideMps2)
				&& Runtime.RecordedGravityOverrideMps2.Size() <= 10000.0;
			if (bGravityOverride)
			{
				GravityOverrideVector = Runtime.RecordedGravityOverrideMps2;
			}
		}
		else if (Input.bHasGravityOverride
			&& IsFiniteVector3(Input.GravityOverrideMps2)
			&& Input.GravityOverrideMps2.Size() <= 10000.0)
		{
			bGravityOverride = true;
			GravityOverrideVector = Input.GravityOverrideMps2;
		}
		const FVector EffectiveGravity = bGravityOverride ? GravityOverrideVector : BaseGravity;
		Runtime.WorldGravityMps2 = BaseGravity;
		Runtime.EffectiveGravityMps2 = IsFiniteVector3(EffectiveGravity) ? EffectiveGravity : FVector(0.0f, 0.0f, -9.8f);
		Runtime.bGravityOverrideActive = bGravityOverride;
		Runtime.ActiveGravityOverrideMps2 = bGravityOverride ? GravityOverrideVector : FVector::ZeroVector;
		Runtime.InputGravityMps2 = BaseGravity;
		if (bRecordedGravity
			&& (bGravityOverride || !Runtime.bRecordedGravityOverride)
			&& IsFiniteVector3(Runtime.RecordedEffectiveWorldUp)
			&& !Runtime.RecordedEffectiveWorldUp.IsNearlyZero())
		{
			Runtime.EffectiveWorldUp = Runtime.RecordedEffectiveWorldUp.GetSafeNormal();
		}
		else
		{
			const float GravityArray[3] = {
				static_cast<float>(Runtime.EffectiveGravityMps2.X),
				static_cast<float>(Runtime.EffectiveGravityMps2.Y),
				static_cast<float>(Runtime.EffectiveGravityMps2.Z)
			};
			const float PreviousUp[3] = {
				static_cast<float>(Runtime.EffectiveWorldUp.X),
				static_cast<float>(Runtime.EffectiveWorldUp.Y),
				static_cast<float>(Runtime.EffectiveWorldUp.Z)
			};
			float ComputedUp[3] = { PreviousUp[0], PreviousUp[1], PreviousUp[2] };
			CirrovaEngine::ComputeWorldUpFromGravity(GravityArray, PreviousUp, ComputedUp);
			const FVector NewUp(ComputedUp[0], ComputedUp[1], ComputedUp[2]);
			if (IsFiniteVector3(NewUp) && !NewUp.IsNearlyZero())
			{
				Runtime.EffectiveWorldUp = NewUp.GetSafeNormal();
			}
		}
		if (bGravityOverride)
		{
			// 路径 B：保留引擎重力，额外施加差分力 F = m·(G_override - G_world)（kg·cm/s²）。
			const float MassKg = FMath::IsFinite(Runtime.ChassisMass)
				? FMath::Max(Runtime.ChassisMass, 0.0f)
				: 0.0f;
			const FVector DeltaAcceleration = Runtime.EffectiveGravityMps2 - BaseGravity;
			const FVector DeltaForce = DeltaAcceleration * MassKg * MeterToCentimeter;
			if (MassKg > 0.0f && IsFiniteVector3(DeltaForce) && !DeltaForce.IsNearlyZero())
			{
				FCirrovaPhysicsAdapter::AddParticleForce(Particle, DeltaForce);
			}
		}

		{
			const FVector RawVelocityMs = ParticleLinearVelocity * CentimeterToMeter;
			const FVector RawForward = ParticleRotation.GetAxisX();
			Runtime.LastVehicleSpeedMps = RawVelocityMs.Size();
			Runtime.LastForwardSpeedMps = FVector::DotProduct(RawVelocityMs, RawForward);
		}
		{
			CirrovaLeanUpdateTargetState(
				Runtime,
				ParticleRotation.GetAxisX(),
				ParticleRotation.GetAxisZ(),
				DeltaTime
			);
		}

		PrepareEffectors(Input, Runtime, Particle, DeltaTime, Runtime.LastForwardSpeedMps);
		if (Runtime.NetworkBridge.IsValid())
		{
			FCirrovaNetworkBridge& Bridge = *Runtime.NetworkBridge;
			const int32 CommandCount = Runtime.CommandBuffer.Num();
			Bridge.ModuleCommandSamples.fetch_add(1, std::memory_order_relaxed);
			Bridge.ModuleCommandLast.store(CommandCount, std::memory_order_relaxed);
			int32 PreviousPeak = Bridge.ModuleCommandPeak.load(std::memory_order_relaxed);
			while (CommandCount > PreviousPeak
				&& !Bridge.ModuleCommandPeak.compare_exchange_weak(
					PreviousPeak, CommandCount, std::memory_order_relaxed))
			{
			}
		}
		const bool bApplyingModuleForce = !Runtime.CommandBuffer.IsEmpty();
		if (bApplyingModuleForce)
		{
			FCirrovaPhysicsAdapter::WakeParticle(Particle);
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
			&& ParticleLinearVelocity.Size() < StaticHoldSpeedThresholdCm * 2.0f
			&& ParticleAngularVelocity.Size() < StaticHoldAngularThresholdRad;
		Runtime.bStaticHoldActive = bStaticHold;
		if (bStaticHold)
		{
			// 清除角速度：静止时轮胎侧向力接近饱和，偏航残差会缓慢累积
			// 并改变车头朝向，最终使侧向静摩擦失效。
			ParticleAngularVelocity = FVector::ZeroVector;
			FCirrovaPhysicsAdapter::SetParticleAngularVelocity(Particle, ParticleAngularVelocity);

			FVector Drift = PlanarDrift;
			const float DriftLength = Drift.Size();
			if (DriftLength > MaxStaticHoldCorrectionCm)
			{
				Drift *= MaxStaticHoldCorrectionCm / DriftLength;
			}
			if (!Drift.IsNearlyZero())
			{
				ChassisLocation -= Drift;
				ParticlePosition = ChassisLocation;
				FCirrovaPhysicsAdapter::SetParticleLocation(Particle, ParticlePosition);
			}
		}
		Runtime.LastChassisLocation = ChassisLocation;

		// 防翻滚：稳定性约束不可用/禁用时的引擎能力回退（速度级清除 + 小角度回正）。
		if (Runtime.MaxPitchRollCos > -1.0f && !Runtime.bUseStabilityConstraint)
		{
			const FVector VehicleUp = ParticleRotation.GetAxisZ();
			const float CosAngle = FVector::DotProduct(VehicleUp, FVector::UpVector);
			if (FMath::IsFinite(CosAngle) && CosAngle < Runtime.MaxPitchRollCos)
			{
				const FVector Axis = FVector::CrossProduct(VehicleUp, FVector::UpVector).GetSafeNormal();
				const FVector SafeAxis = Axis.IsNearlyZero() ? FVector::ForwardVector : Axis;
				{
					const float Omega = FVector::DotProduct(ParticleAngularVelocity, SafeAxis);
					ParticleAngularVelocity = ParticleAngularVelocity - SafeAxis * Omega;
					FCirrovaPhysicsAdapter::SetParticleAngularVelocity(Particle, ParticleAngularVelocity);

					const float Angle = FMath::Acos(FMath::Clamp(CosAngle, -1.0f, 1.0f));
					const float MaxAngle = FMath::Acos(
						FMath::Clamp(Runtime.MaxPitchRollCos, -1.0f, 1.0f)
					);
					const float Error = Angle - MaxAngle;
					if (Error > 0.0f)
					{
						const float Correction = FMath::Min(Error * 0.2f, 0.05f);
						const FQuat CorrectedRotation = FQuat(SafeAxis, Correction)
						 * ParticleRotation;
						ParticleRotation = CorrectedRotation;
						FCirrovaPhysicsAdapter::SetParticleRotation(Particle, ParticleRotation);
					}
				}
			}
		}

		const FTransform ChassisToWorld(ParticleRotation, ChassisLocation);
		const FVector ChassisUp = ChassisToWorld.GetUnitAxis(EAxis::Z);
		const FVector LinearVelocity = ParticleLinearVelocity;
		const FVector AngularVelocity = ParticleAngularVelocity;
		const FVector CenterOfMass = FCirrovaPhysicsAdapter::GetParticleCenterOfMassWorld(Particle);

		Runtime.LastVehicleSpeedMps = LinearVelocity.Size() * CentimeterToMeter;
		Runtime.LastForwardSpeedMps = FVector::DotProduct(
			LinearVelocity * CentimeterToMeter,
			ChassisToWorld.GetUnitAxis(EAxis::X)
		);
		// 每物理步用真实粒子质量/逆惯量刷新逐轮有效质量与基础 k/c（Raw 模式结果与旧值一致）。
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			float FallbackMassKg = Runtime.ChassisMass / static_cast<float>(FMath::Max(Runtime.Wheels.Num(), 1));
			if (Runtime.ResolvedSettings.IsValid())
			{
				if (const FCirrovaResolvedWheelSettings* ResolvedWheel =
					FindResolvedWheelSettingsByConfigIndex(*Runtime.ResolvedSettings, Wheel.ConfigIndex))
				{
					FallbackMassKg = ResolvedWheel->EffectiveMassKg;
				}
			}
			CirrovaRefreshWheelSpringFromParticle(Particle, Wheel, FallbackMassKg);
		}
		Runtime.LastChassisLocationCm = ChassisLocation;
		Runtime.LastChassisLocation = ChassisLocation;
		Runtime.bLastChassisLocationValid = bAnyContact;

		// ABS/TCS 逐轮调制：输入为上一步遥测，物理线程每步更新。
		UpdateTractionControls(Runtime, LinearVelocity, Runtime.LastBrakeInput, DeltaTime);
		// 逐轮制动信号与容量：脚刹（含 ABS 调制）、手刹与自动驻车取较大值。
		ComputeBrakeSignals(Runtime, Input, Runtime.LastVehicleSpeedMps);
		if (Runtime.bTrackedVehicle)
		{
			const float TrackBrakeSignal = FMath::Clamp(
				FMath::Max(Runtime.LastBrakeInput, Runtime.LastHandbrakeInput), 0.0f, 1.0f);
			for (FCirrovaTrackRuntime& Track : Runtime.Tracks)
			{
				Track.BrakeSignal = TrackBrakeSignal;
				Track.BrakeTorqueCapacity = FMath::Max(Track.MaxBrakeTorqueNm, 0.0f) * TrackBrakeSignal;
			}
		}

		// 驾驶输入正值为左转；容器车辆坐标系 X=右，转向信号正值为右转，故取反。
		// 旧兼容模式参考角按旧 SteeringRateLimit 限速；逐轮状态模式逐轮计算目标与状态。
		UpdateSteeringAngle(Runtime, Runtime.LastSteeringInput, DeltaTime);
		UpdateDrivetrainState(Runtime, DeltaTime);
		UpdateWheelSteering(Runtime, LinearVelocity, ChassisToWorld, DeltaTime);

		CirrovaContainer::FSimulator* Simulator = Runtime.Graph->Simulator.Get();
		if (!Simulator) { return; }
		if (Runtime.bTrackedVehicle)
		{
			float LeftRatio = 1.0f;
			float RightRatio = 1.0f;
			if (Input.bHasTrackRatios)
			{
				LeftRatio = FMath::IsFinite(Input.LeftTrackRatio)
					? FMath::Clamp(Input.LeftTrackRatio, -1.0f, 1.0f) : 1.0f;
				RightRatio = FMath::IsFinite(Input.RightTrackRatio)
					? FMath::Clamp(Input.RightTrackRatio, -1.0f, 1.0f) : 1.0f;
			}
			else
			{
				CirrovaEngine::ComputeDefaultTrackRatios(
					Runtime.LastSteeringInput,
					Runtime.LastThrottleInput,
					Runtime.LastBrakeInput,
					Runtime.LastForwardSpeedMps,
					Runtime.bEnablePivotTurnSteer,
					Runtime.TrackPivotSpeedThresholdMps,
					Runtime.TrackPivotRatio,
					LeftRatio,
					RightRatio
				);
			}
			Runtime.TrackLeftRatio = FMath::IsFinite(LeftRatio) ? FMath::Clamp(LeftRatio, -1.0f, 1.0f) : 1.0f;
			Runtime.TrackRightRatio = FMath::IsFinite(RightRatio) ? FMath::Clamp(RightRatio, -1.0f, 1.0f) : 1.0f;
			Runtime.bHasTrackRatios = Input.bHasTrackRatios;
			if (Runtime.TrackPairLeftRatioPort.IsValid())
			{
				Simulator->WriteSignal(Runtime.TrackPairLeftRatioPort, Runtime.TrackLeftRatio);
			}
			if (Runtime.TrackPairRightRatioPort.IsValid())
			{
				Simulator->WriteSignal(Runtime.TrackPairRightRatioPort, Runtime.TrackRightRatio);
			}
		}
		WriteThrottleSignals(Runtime, Runtime.LastThrottleInput * Runtime.TCSModulation);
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

		const FCirrovaSolverRef Solver = FCirrovaPhysicsAdapter::GetSolverFromProxy(Input.Proxy);

		// 使用当前步计数（首步 0，步末递增）判定活跃状态；状态/间隔变化时强制完整探测。
		bool bProbeActive = CirrovaLodIsParticleActive(Particle);
		if (!bProbeActive)
		{
			for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
			{
				if (!Wheel.bContactCacheValid || !Wheel.CachedGroundProxy) { continue; }
				bool bFound = false;
				for (const FCirrovaPhysicsObjectRef Object : Input.BlockingObjects)
				{
					if (Object.IsValid() && FCirrovaPhysicsAdapter::GetPhysicsObjectProxy(Object) == Wheel.CachedGroundProxy)
					{
						bFound = true;
						break;
					}
				}
				if (!bFound) { continue; }
				const FCirrovaParticleRef GroundParticle =
					FCirrovaPhysicsAdapter::ResolveRigidParticle(Wheel.CachedGroundProxy);
				if (GroundParticle.IsValid() && GroundParticle != Particle
					&& CirrovaLodIsParticleActive(GroundParticle))
				{
					bProbeActive = true;
					break;
				}
			}
		}
		if (!Runtime.bHasProbeSchedulerState
			|| Runtime.bPreviousProbeActive != bProbeActive
			|| Runtime.PreviousActiveProbeInterval != Runtime.ActiveProbeInterval
			|| Runtime.PreviousInactiveProbeInterval != Runtime.InactiveProbeInterval)
		{
			for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels) { Wheel.bForceFullProbe = true; }
		}
		Runtime.bProbeActive = bProbeActive;
		Runtime.bHasProbeSchedulerState = true;
		Runtime.bPreviousProbeActive = bProbeActive;
		Runtime.PreviousActiveProbeInterval = Runtime.ActiveProbeInterval;
		Runtime.PreviousInactiveProbeInterval = Runtime.InactiveProbeInterval;

		if (Runtime.ResolvedSettings.IsValid() && !Runtime.ResolvedSettings->StepHooks.IsEmpty())
		{
			CirrovaInvokeStepHooks(Runtime, ECirrovaHookPhase::PreContact, DeltaTime, nullptr);
		}

		for (int32 WheelIndex = 0; WheelIndex < Runtime.Wheels.Num(); ++WheelIndex)
		{
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[WheelIndex];
			Wheel.SupportForce = FVector::ZeroVector;
			Wheel.TireForce = FVector::ZeroVector;
			Wheel.LongitudinalImpulse = 0.0f;
			Wheel.LateralImpulse = 0.0f;
			Wheel.ImpulseWindow = 0.0f;
			SolveContact(
				Input.BlockingObjects,
				Input.UnsupportedGroundObjects,
				Solver,
				Particle,
				ChassisToWorld,
				ChassisUp,
				LinearVelocity,
				AngularVelocity,
				CenterOfMass,
				Runtime.bForceSuspensionFallback,
				Runtime,
				DeltaTime,
				Wheel,
				WheelIndex
			);
		}
		// 步计数在整步接触调度完成后递增：首步使用 0，模相位与 ceil 计数一致。
		++Runtime.ProbeStepCounter;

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
		if (Solver.IsValid())
		{
			for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
			{
				if (Wheel.SuspensionForcePointMode == ECirrovaSuspensionForcePointMode::FixedBodyPoint
					&& (Wheel.bUseSuspensionConstraint || Wheel.SuspensionConstraint.IsValid()))
				{
					// 防御：FixedBodyPoint 不可由原生约束表达，禁用并交由显式力路径（避免双计）。
					Wheel.bUseSuspensionConstraint = false;
					Wheel.bNativeSuspensionDisabledByForcePoint = true;
					Runtime.bNativeSuspensionDisabledByForcePoint = true;
					continue;
				}
				if (!Wheel.bUseSuspensionConstraint || !Wheel.SuspensionConstraint.IsValid()) { continue; }

				FVector TargetPosition = Wheel.bInContact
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
				FCirrovaPhysicsAdapter::SetSuspensionConstraintTarget(
					Solver,
					Wheel.SuspensionConstraint,
					TargetPosition,
					SuspensionNormal,
					bConstraintEnabled,
					Wheel.GroundProxy
				);
			}
		}

		// 原生悬挂约束：读回求解长度并保持阻尼项与求解器步长同步。
		float SolverDeltaTime = Solver.IsValid()
			? FCirrovaPhysicsAdapter::GetSolverAsyncDeltaTime(Solver)
			: DeltaTime;
		if (SolverDeltaTime <= KINDA_SMALL_NUMBER) { SolverDeltaTime = DeltaTime; }
		SolverDeltaTime = FMath::Clamp(SolverDeltaTime, 1.0f / 1000.0f, 0.1f);
		if (Solver.IsValid())
		{
			RefreshSuspensionConstraints(Runtime, Solver, SolverDeltaTime, ChassisToWorld, ChassisUp);
		}

		int32 GroundedWheelCount = 0;
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			ResolveSuspensionLoad(Wheel, DeltaTime, ChassisToWorld, ChassisUp);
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

		// 接触/支撑载荷解析后、显式力/约束阶段前施加倾角辅助（每物理步一次）。
		CirrovaLeanApplyAssistForces(Runtime, Particle, ChassisToWorld, AngularVelocity, DeltaTime);
		if (Runtime.ResolvedSettings.IsValid() && !Runtime.ResolvedSettings->StepHooks.IsEmpty())
		{
			CirrovaInvokeStepHooks(Runtime, ECirrovaHookPhase::PostContact, DeltaTime, nullptr);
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
				auto ApplyAeroForce = [&Particle, &CenterOfMass](
					const FVector& Force,
					const FVector& Position
				)
				{
					if (!IsFiniteVector3(Force) || Force.IsNearlyZero()) { return; }
					FCirrovaPhysicsAdapter::AddParticleForceAtPosition(
						Particle,
						Force * MeterToCentimeter,
						Position,
						CenterOfMass
					);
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
					ApplyAeroForce(ChassisToWorld.TransformVectorNoScale(LocalForce), CenterOfMass);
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
					if (IsFiniteVector3(WorldTorque) && !WorldTorque.IsNearlyZero())
					{
						FCirrovaPhysicsAdapter::AddParticleTorque(Particle, WorldTorque * 10000.0f);
					}
				}
			}
		}

		// 1D 约束行持久状态在端口信号/拓扑就绪后、任何求解步之前恢复。
		CirrovaStateConsumeSolverRows(Runtime);

		const bool bConstraintCoupling =
			Runtime.bUseTireConstraint && WheelConstraints != nullptr && Solver.IsValid();
		if (Runtime.bTrackedVehicle && Simulator)
		{
			for (const FCirrovaTrackRuntime& Track : Runtime.Tracks)
			{
				if (Track.BrakePort.IsValid())
				{
					Simulator->WriteSignal(Track.BrakePort, bConstraintCoupling ? 0.0f : Track.BrakeSignal);
				}
			}
		}
		int32 AppliedSubsteps = 1;

		if (bConstraintCoupling)
		{
			FCirrovaWheelFrictionConstraints& Container = *WheelConstraints;
			BindTireConstraints(Container, Runtime, Input.VehicleId, Particle);

			// 以本步开始时的轮速写入约束输入；冲量与轮端反作用在 PostSolve 收尾。
			for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
			{
				WriteTireConstraint(
					Container,
					Runtime,
					Runtime.Wheels[Index],
					Index,
					DeltaTime
				);
			}
			CirrovaStateConsumeWheelFriction(Container, Runtime);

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
				ApplyEffectorShaftTorques(*Runtime.Graph, Runtime.CommandBuffer, Runtime);
				ApplyDrivetrainStepTorques(Runtime, SubDeltaTime);
				CirrovaApplyHookShaftTorques(Runtime);
				Runtime.Graph->Simulator->Step(SubDeltaTime);
				ApplyOneDimensionalAngularDamping(Runtime, SubDeltaTime);
				ApplyEngineOmegaClamp(Runtime);
				NotifyEffectorsPhysicsSubstep(Runtime, SubDeltaTime);
				for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
				{
					float EffectiveInertia = 0.0f;
					if (Wheel.ShaftPort.IsValid()
						&& Runtime.Graph->Simulator->ReadOmega(Wheel.ShaftPort, Wheel.Omega)
						&& Runtime.Graph->Simulator->EffectiveInertia(Wheel.ShaftPort, EffectiveInertia)
						&& EffectiveInertia > 0.0f)
					{
						Wheel.EffectiveInertia = EffectiveInertia;
					}
					else
					{
						Wheel.EffectiveInertia = Runtime.WheelInertia;
					}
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
			auto ApplyForceAtPosition = [&Particle, &CenterOfMass](
				const FVector& Force,
				const FVector& Position
			)
			{
				if (!IsFiniteVector3(Force) || Force.IsNearlyZero()) { return; }
				FCirrovaPhysicsAdapter::AddParticleForceAtPosition(
					Particle,
					Force,
					Position,
					CenterOfMass
				);
			};

			const FVector SupportPoint = IsFiniteVector3(Wheel.SuspensionForcePointWorld)
				? Wheel.SuspensionForcePointWorld
				: Wheel.WheelCenter;
			ApplyForceAtPosition(
				Wheel.SupportForce * MeterToCentimeter,
				SupportPoint
			);
			const FVector TireApplicationPoint = IsFiniteVector3(Wheel.ForceApplicationPoint)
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
			FCirrovaPhysicsAdapter::AddParticleForceAtPosition(
				Particle,
				Command.ForceN * MeterToCentimeter,
				Command.PositionCm,
				CenterOfMass
			);
		}

		// 阶段钩子命令在模块命令之后按注册顺序施加。
		if (Runtime.ResolvedSettings.IsValid() && !Runtime.HookCommandBuffers.IsEmpty())
		{
			const int32 HookCount = FMath::Min(
				Runtime.ResolvedSettings->StepHooks.Num(),
				Runtime.HookCommandBuffers.Num()
			);
			for (int32 HookIndex = 0; HookIndex < HookCount && !bExplicitForcesDisabled; ++HookIndex)
			{
				for (const FCirrovaForceCommand& Command : Runtime.HookCommandBuffers[HookIndex].GetForces())
				{
					if (bExplicitForcesDisabled) { break; }
					FCirrovaPhysicsAdapter::AddParticleForceAtPosition(
						Particle,
						Command.ForceN * MeterToCentimeter,
						Command.PositionCm,
						CenterOfMass
					);
				}
			}
		}
	}

	/** 物理步收尾：消费本步轮胎冲量、回注轮端力矩、推进 1D 域并产出快照。 */
	void FinishVehicle(
		const float DeltaTime,
		FCirrovaWheelFrictionConstraints* WheelConstraints,
		FCirrovaVehicleRuntime& Runtime,
		const FCirrovaParticleRef Particle,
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
				if (!Runtime.bTrackedVehicle && Wheel.TireConstraintIndex != INDEX_NONE && Graph.Simulator)
				{
					Graph.Simulator->WriteTorque(
						Wheel.ShaftPort,
						Wheel.TireForces.WheelTorque + ComputeVectoringTorque(Runtime, Wheel, Index)
					);
				}
				const bool bTwoBodyActive = Runtime.bUseTwoBodyTireConstraint
					&& Wheel.bTwoBodyTireConstraintActive && Wheel.GroundParticle.IsValid();
				if (bTwoBodyActive)
				{
					if (FCirrovaPhysicsAdapter::GetParticleObjectState(Wheel.GroundParticle)
						== ECirrovaObjectState::Dynamic)
					{
						FCirrovaPhysicsAdapter::WakeParticle(Wheel.GroundParticle);
					}
				}
			}

			if (Runtime.bTrackedVehicle)
			{
				for (FCirrovaTrackRuntime& Track : Runtime.Tracks)
				{
					float GroupImpulseKgCm2s = 0.0f;
					for (const int32 ActiveIndex : Track.ActiveWheelIndices)
					{
						if (Runtime.Wheels.IsValidIndex(ActiveIndex))
						{
							const FCirrovaWheelRuntime& Wheel = Runtime.Wheels[ActiveIndex];
							if (Wheel.TireConstraintIndex != INDEX_NONE && Wheel.bTireConstraintApplied)
							{
								GroupImpulseKgCm2s = Wheel.TireGroupAngularImpulseKgCm2s;
								break;
							}
						}
					}
					Track.TireGroupTorqueNm = (FMath::IsFinite(GroupImpulseKgCm2s)
						&& FMath::IsFinite(DeltaTime) && DeltaTime > KINDA_SMALL_NUMBER)
						? GroupImpulseKgCm2s * 0.0001f / DeltaTime
						: 0.0f;
				}
			}
			ApplyEffectorShaftTorques(Graph, Runtime.CommandBuffer, Runtime);
			ApplyDrivetrainStepTorques(Runtime, DeltaTime);
			CirrovaApplyHookShaftTorques(Runtime);
			if (Graph.Simulator) { Graph.Simulator->Step(DeltaTime); }
			if (Runtime.bTrackedVehicle)
			{
				for (FCirrovaTrackRuntime& Track : Runtime.Tracks) { Track.TireGroupTorqueNm = 0.0f; }
			}
			ApplyOneDimensionalAngularDamping(Runtime, DeltaTime);
			ApplyEngineOmegaClamp(Runtime);
			NotifyEffectorsPhysicsSubstep(Runtime, DeltaTime);
			for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
			{
				float EffectiveInertia = 0.0f;
				if (Graph.Simulator && Wheel.ShaftPort.IsValid()
					&& Graph.Simulator->ReadOmega(Wheel.ShaftPort, Wheel.Omega)
					&& Graph.Simulator->EffectiveInertia(Wheel.ShaftPort, EffectiveInertia)
					&& EffectiveInertia > 0.0f)
				{
					Wheel.EffectiveInertia = EffectiveInertia;
				}
				else
				{
					Wheel.EffectiveInertia = Runtime.WheelInertia;
				}
			}
		}

		// 两个求解路径（约束耦合/外力回退）均已完成本步模拟器推进，统一按真实步后轴速采样模块输出。
		SamplePostSolveModuleOutputs(Runtime, Particle, DeltaTime);

		Output.ModuleRevision = Runtime.AppliedRevision > 0 ? Runtime.AppliedRevision : Graph.Revision;
		Output.WheelLayoutId = Runtime.WheelLayoutId;
		Output.SamplingPhase = ECirrovaSamplePhase::PostSolveResult;
		Output.bValid = true;
		Output.ObservationCount = 0;
		Output.bGrounded = false;
		Output.bTireConstraintCoupling = Runtime.bTireConstraintCoupling;
		Output.AppliedSubsteps = Runtime.AppliedSubsteps;
		Output.SolverDeltaTime = Runtime.SolverDeltaTime;
		Output.bSubstepBudgetExceeded = Runtime.bSubstepBudgetExceeded;

		// 轮角累积、轮面速度与打滑滞后在收尾统一刷新，保证快照内部一致。
		for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			if (!FMath::IsFinite(Wheel.Omega)) { Wheel.Omega = 0.0f; }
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

			// 为下一物理步倾角目标保存本步接触/冲量样本（SI：N、N·s）。
			const bool bLeanSampleValid = Wheel.bInContact
				&& FMath::IsFinite(Wheel.NormalLoad)
				&& Wheel.NormalLoad > 0.0f;
			Wheel.bLeanSampleValid = bLeanSampleValid;
			if (bLeanSampleValid)
			{
				FVector SampleNormal = Wheel.ContactNormal.GetSafeNormal();
				if (SampleNormal.IsNearlyZero() || !IsFiniteVector3(SampleNormal))
				{
					SampleNormal = FVector::UpVector;
				}
				FVector SampleLateral = Wheel.LateralAxis.GetSafeNormal();
				if (SampleLateral.IsNearlyZero() || !IsFiniteVector3(SampleLateral))
				{
					SampleLateral = FVector::RightVector;
				}
				Wheel.LeanSampleContactNormal = SampleNormal;
				Wheel.LeanSampleContactLateral = SampleLateral;
				const float SafeDt = FMath::IsFinite(DeltaTime) && DeltaTime > 0.0f ? DeltaTime : 0.0f;
				const float SuspensionImpulseNs = Wheel.NormalLoad * SafeDt;
				Wheel.LeanSampleSuspensionImpulseNs = FMath::IsFinite(SuspensionImpulseNs)
					? FMath::Max(SuspensionImpulseNs, 0.0f)
					: 0.0f;
				float LateralImpulseNs = FMath::IsFinite(Wheel.LateralImpulse)
					? Wheel.LateralImpulse
					: 0.0f;
				if (!Runtime.bTireConstraintCoupling
					&& FMath::IsFinite(Wheel.TireForces.Lateral)
					&& SafeDt > 0.0f)
				{
					LateralImpulseNs = Wheel.TireForces.Lateral * SafeDt;
				}
				Wheel.LeanSampleLateralImpulseNs = FMath::IsFinite(LateralImpulseNs) ? LateralImpulseNs : 0.0f;
			}
			else
			{
				Wheel.LeanSampleContactNormal = FVector::UpVector;
				Wheel.LeanSampleContactLateral = FVector::RightVector;
				Wheel.LeanSampleSuspensionImpulseNs = 0.0f;
				Wheel.LeanSampleLateralImpulseNs = 0.0f;
			}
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
		Output.TirePolicyRejectedCount = Runtime.TirePolicyRejectedCount;
		Output.ShiftPhase = static_cast<int32>(Runtime.DrivetrainOutput.ShiftPhase);
		Output.ClutchReleaseTimer = Runtime.DrivetrainOutput.ClutchReleaseTimer;
		Output.LatencyTimer = Runtime.DrivetrainOutput.LatencyTimer;
		Output.WheelSpeedAtClutchRPM = Runtime.DrivetrainOutput.WheelSpeedAtClutchRPM;
		Output.bShiftBlockedBySlip = Runtime.DrivetrainOutput.bShiftBlockedBySlip;
		Output.FullProbeCount = Runtime.FullProbeCount;
		Output.PredictionCount = Runtime.PredictionCount;
		Output.SkippedNoContactCount = Runtime.SkippedNoContactCount;
		Output.PredictionInvalidatedCount = Runtime.PredictionInvalidatedCount;
		Output.CylinderProbeFallbackCount = Runtime.CylinderProbeFallbackCount;
		Output.bCylinderProbeApproximate = false;
		for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			if (Wheel.bCylinderProbeApproximate) { Output.bCylinderProbeApproximate = true; break; }
		}
		Output.bNativeSuspensionDisabledByForcePoint = Runtime.bNativeSuspensionDisabledByForcePoint;
		Output.bUseImplicitIslandSolve = Runtime.bUseImplicitIslandSolve;
		Output.StepHookCount = Runtime.ResolvedSettings.IsValid() ? Runtime.ResolvedSettings->StepHooks.Num() : 0;
		Output.LeanAssistLinearImpulseNs = Runtime.LeanAssistLinearImpulseNs;
		Output.bLeanAssistLinearCompensated = Runtime.bLeanAssistLinearCompensated;
		Output.bLeanAssistEnabled = Runtime.LeanAssistSettings.bEnabled;
		Output.bLeanAssistActive = Runtime.bLeanActive;
		Output.LeanTargetAngleDeg = Runtime.LeanTargetAngleDeg;
		Output.LeanCurrentAngleDeg = Runtime.LeanCurrentAngleDeg;
		Output.LeanAssistTorqueNm = Runtime.LeanAssistTorqueNm;
		Output.bLeanSteeringLimited = Runtime.bLeanSteeringLimited;
		Output.LeanIntegralRadS = Runtime.LeanIntegralRadS;
		Output.LeanTargetWorld = Runtime.LeanTargetWorld;
		Output.ModuleOutputs = Runtime.ModuleOutputs;
		Output.PersistentStateRestoredCount = Runtime.PersistentStateRestoredCount;
		Output.PersistentStateRejectedCount = Runtime.PersistentStateRejectedCount;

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
			WheelOutput.bTirePolicyApplied = Wheel.bTirePolicyApplied;
			WheelOutput.bPredictedContact = Wheel.bPredictedContact;
			WheelOutput.bCylinderProbeApproximate = Wheel.bCylinderProbeApproximate;
			WheelOutput.EffectiveMassKg = Wheel.EffectiveMassKg;
			WheelOutput.SpringStiffnessNPerM = Wheel.SpringStiffnessNPerM;
			WheelOutput.SpringDampingNsPerM = Wheel.SpringDampingNsPerM;
			WheelOutput.SuspensionForcePointWorld = Wheel.SuspensionForcePointWorld;
			WheelOutput.bNativeSuspensionDisabledByForcePoint = Wheel.bNativeSuspensionDisabledByForcePoint;
			WheelOutput.bTwoBodyTireConstraintActive = Wheel.bTwoBodyTireConstraintActive;
			WheelOutput.bSpringMassFromParticle = Wheel.bSpringMassFromParticle;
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
			WheelOutput.WheelUpWorld = Wheel.WheelUpWorld;
			WheelOutput.WheelForwardWorld = Wheel.WheelForwardWorld;
			WheelOutput.WheelSpinAxisWorld = Wheel.WheelSpinAxisWorld;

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
			WheelOutput.StableId = Wheel.StableId;
			WheelOutput.RestLength = Wheel.RestLength;
			Output.bGrounded |= Wheel.bInContact;
		}

		float EngineOmega = 0.0f;
		if (Runtime.bTrackedVehicle)
		{
			EngineOmega = Runtime.TrackedEngineOmega;
		}
		else
		{
			EngineOmega = ReadPrimaryEngineOmega(Runtime, Graph.Simulator.Get());
		}
		Output.EngineOmega = FMath::IsFinite(EngineOmega) ? EngineOmega : 0.0f;
		Output.EngineRPM = FMath::IsFinite(Output.EngineOmega)
			? FMath::Abs(Output.EngineOmega) * 60.0f / static_cast<float>(2.0 * PI)
			: 0.0f;
		Runtime.LastEngineRPM = Output.EngineRPM;
		Output.bTrackedVehicle = Runtime.bTrackedVehicle;
		Output.Tracks.Reset();
		if (Runtime.bTrackedVehicle)
		{
			Output.Tracks.Reserve(Runtime.Tracks.Num());
			for (FCirrovaTrackRuntime& Track : Runtime.Tracks)
			{
				float TrackOmega = 0.0f;
				if (Graph.Simulator && Track.DrivePort.IsValid()
					&& Graph.Simulator->ReadOmega(Track.DrivePort, TrackOmega)
					&& FMath::IsFinite(TrackOmega))
				{
					Track.Omega = TrackOmega;
				}
				else if (!FMath::IsFinite(Track.Omega))
				{
					Track.Omega = 0.0f;
				}
				FCirrovaTrackOutput TrackOutput;
				TrackOutput.StableId = Track.StableId;
				TrackOutput.Side = static_cast<int32>(Track.Side);
				TrackOutput.Omega = FMath::IsFinite(Track.Omega) ? Track.Omega : 0.0f;
				TrackOutput.SurfaceSpeedMps = TrackOutput.Omega * Track.DrivenRadiusM;
				TrackOutput.BrakeTorqueCapacity = Track.BrakeTorqueCapacity;
				TrackOutput.BrakeSignal = Track.BrakeSignal;
				TrackOutput.WheelCount = Track.ActiveWheelIndices.Num();
				int32 TrackGrounded = 0;
				for (const int32 ActiveIndex : Track.ActiveWheelIndices)
				{
					if (Runtime.Wheels.IsValidIndex(ActiveIndex) && Runtime.Wheels[ActiveIndex].bInContact)
					{
						++TrackGrounded;
					}
				}
				TrackOutput.GroundedWheelCount = TrackGrounded;
				TrackOutput.RatioInput = Track.Side == ECirrovaTrackSide::Left
					? Runtime.TrackLeftRatio : Runtime.TrackRightRatio;
				Output.Tracks.Add(TrackOutput);
			}
		}
		// 观测按 PT 计划声明顺序采样；不支持的观测类型只标记无效，不伪造数值。
		for (const FCirrovaPtSampleBinding& Binding : Graph.PtSampleBindings)
		{
			FCirrovaObservationSample Sample;
			Sample.StableKey = Binding.StableKey;
			Sample.Phase = Binding.Phase;
			Sample.Unit = Binding.Unit;
			Sample.Value = 0.0f;
			Sample.bValid = false;
			if (Graph.Simulator && Binding.Port.IsValid())
			{
				float Value = 0.0f;
				bool bReadOk = false;
				switch (Binding.Kind)
				{
				case CirrovaTopology::EObservationKind::RotationalOmega:
					bReadOk = Graph.Simulator->ReadOmega(Binding.Port, Value);
					break;
				case CirrovaTopology::EObservationKind::ScalarSignal:
					bReadOk = Graph.Simulator->ReadSignal(Binding.Port, Value);
					break;
				case CirrovaTopology::EObservationKind::RotationalAngle:
				default:
					bReadOk = false;
					break;
				}
				if (bReadOk && FMath::IsFinite(Value))
				{
					Sample.Value = Value;
					Sample.bValid = true;
				}
			}
			if (Output.ObservationCount < FCirrovaVehicleOutput::MaxObservationSamples)
			{
				Output.ObservationSamples[Output.ObservationCount++] = Sample;
			}
		}
		if (Runtime.ResolvedSettings.IsValid() && !Runtime.ResolvedSettings->StepHooks.IsEmpty())
		{
			CirrovaInvokeStepHooks(Runtime, ECirrovaHookPhase::PostSolve, DeltaTime, &Output);
		}
		++Runtime.HookStepIndex;
	}
}

void CirrovaBuildPreparedNetworkChannels(
	const FCirrovaNetworkControlSnapshot& Snapshot,
	FCirrovaPreparedNetworkControl& InOutControl
)
{
	auto ResolveKnownName = [](const uint32 ChannelId) -> FName
	{
		const FName KnownNames[] = {
			CirrovaInput::Throttle(),
			CirrovaInput::Steering(),
			CirrovaInput::Brake(),
			CirrovaInput::Handbrake(),
			CirrovaInput::Clutch(),
			CirrovaInput::Boost(),
			CirrovaInput::Pitch(),
			CirrovaInput::Roll(),
			CirrovaInput::Yaw(),
			CirrovaInput::Gear(),
			CirrovaInput::Reverse(),
			CirrovaInput::ChangeUp(),
			CirrovaInput::ChangeDown(),
			CirrovaInput::TransmissionNeutral(),
			CirrovaInput::EngineEnabled(),
			CirrovaInput::LeftTrackRatio(),
			CirrovaInput::RightTrackRatio(),
		};
		for (const FName& Name : KnownNames)
		{
			if (CirrovaNetworkChannelId(Name) == ChannelId) { return Name; }
		}
		return NAME_None;
	};
	const int32 MaxChannels = static_cast<int32>(FCirrovaNetworkLimits::MaxChannels);
	auto BuildChannelArray = [&](const TArray<FCirrovaNetworkChannelValue>& Source, TArray<FCirrovaNamedChannel>& OutChannels, const bool bState)
	{
		OutChannels.Reset();
		OutChannels.Reserve(FMath::Min(Source.Num(), MaxChannels));
		for (int32 SourceIndex = 0; SourceIndex < Source.Num() && OutChannels.Num() < MaxChannels; ++SourceIndex)
		{
			const FCirrovaNetworkChannelValue& NetValue = Source[SourceIndex];
			FName Name = NAME_None;
			FCirrovaChannelValue Value;
			if (!CirrovaNetworkChannelValueToInput(NetValue, Name, Value))
			{
				Name = ResolveKnownName(NetValue.ChannelId);
				if (Name.IsNone()) { continue; }
				ECirrovaChannelType IgnoredType = ECirrovaChannelType::Float;
				if (!CirrovaNetworkChannelValueToInput(NetValue, IgnoredType, Value)) { continue; }
			}
			if (Name.IsNone()) { continue; }
			FCirrovaNamedChannel* Existing = OutChannels.FindByPredicate(
				[&Name](const FCirrovaNamedChannel& Channel) { return Channel.Name == Name; }
			);
			if (Existing)
			{
				Existing->Value = Value;
				Existing->bState = bState;
				continue;
			}
			FCirrovaNamedChannel Channel;
			Channel.Name = Name;
			Channel.Value = Value;
			Channel.bState = bState;
			OutChannels.Add(MoveTemp(Channel));
		}
		OutChannels.Sort([](const FCirrovaNamedChannel& A, const FCirrovaNamedChannel& B)
		{
			return A.Name.ToString() < B.Name.ToString();
		});
	};

	InOutControl.Channels.Reset();
	InOutControl.States.Reset();
	InOutControl.bHasTrackRatios = false;
	InOutControl.LeftTrackRatio = 1.0f;
	InOutControl.RightTrackRatio = 1.0f;

	const uint32 LeftRatioId = CirrovaNetworkChannelId(CirrovaInput::LeftTrackRatio());
	const uint32 RightRatioId = CirrovaNetworkChannelId(CirrovaInput::RightTrackRatio());
	for (int32 ChannelIndex = 0; ChannelIndex < Snapshot.Channels.Num() && ChannelIndex < MaxChannels; ++ChannelIndex)
	{
		const FCirrovaNetworkChannelValue& NetValue = Snapshot.Channels[ChannelIndex];
		if (NetValue.ChannelId != LeftRatioId && NetValue.ChannelId != RightRatioId) { continue; }
		if (NetValue.Type != CirrovaNetworkChannelType::Float) { continue; }
		const bool bIsLeft = NetValue.ChannelId == LeftRatioId;
		const float Ratio = FMath::IsFinite(NetValue.FloatValue)
			? FMath::Clamp(NetValue.FloatValue, -1.0f, 1.0f)
			: 1.0f;
		if (bIsLeft) { InOutControl.LeftTrackRatio = Ratio; }
		else { InOutControl.RightTrackRatio = Ratio; }
		InOutControl.bHasTrackRatios = true;
	}
	BuildChannelArray(Snapshot.Channels, InOutControl.Channels, false);
	BuildChannelArray(Snapshot.States, InOutControl.States, true);
}

void CirrovaApplyPreparedNetworkControl(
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
	InOutInput.bHasTrackRatios = Prepared.bHasTrackRatios;
	InOutInput.LeftTrackRatio = Prepared.bHasTrackRatios && FMath::IsFinite(Prepared.LeftTrackRatio)
		? FMath::Clamp(Prepared.LeftTrackRatio, -1.0f, 1.0f)
		: 1.0f;
	InOutInput.RightTrackRatio = Prepared.bHasTrackRatios && FMath::IsFinite(Prepared.RightTrackRatio)
		? FMath::Clamp(Prepared.RightTrackRatio, -1.0f, 1.0f)
		: 1.0f;
	InOutInput.Channels = Prepared.Channels;
	InOutInput.States = Prepared.States;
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
		bool bResimulating = FCirrovaPhysicsAdapter::IsResimulating(
			FCirrovaPhysicsAdapter::GetSolverFromProxy(VehicleInput.Proxy)
		);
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

		const FCirrovaParticleRef Particle =
			FCirrovaPhysicsAdapter::ResolveRigidParticle(VehicleInput.Proxy);
		int32 UnknownRecords = 0;
		if (bHasNetState && Particle.IsValid())
		{
			if (!ApplyVehicleNetworkState(*Runtime, NetState, UnknownRecords))
			{
				Bridge->ApplyFailedCount.fetch_add(1);
			}
		}
		if (bHasSnapshot && Particle.IsValid())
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
	PendingStabilityConstraints = nullptr;
	PendingDeltaTime = 0.0f;

	// 输出统一在 PostSolve 产出；此处清空避免求解未收尾时残留上一物理步数据。
	FCirrovaAsyncOutput& Output = GetProducerOutputData_Internal();
	Output.Reset();

	const FCirrovaAsyncInput* Input = GetConsumerInput_Internal();
	if (!Input) { return; }

	const float DeltaTime = GetDeltaTime_Internal();
	if (!FMath::IsFinite(DeltaTime) || DeltaTime <= 0.0f) { return; }

	PendingWheelConstraints = Input->WheelConstraints;
	PendingStabilityConstraints = Input->StabilityConstraints;
	PendingDeltaTime = DeltaTime;
	PendingVehicles.Reserve(Input->Vehicles.Num());

	FCirrovaWheelFrictionConstraints* WheelConstraints = Input->WheelConstraints;
	if (WheelConstraints) { WheelConstraints->BeginFrame(); }
	FCirrovaVehicleStabilityConstraints* StabilityConstraints = Input->StabilityConstraints;
	if (StabilityConstraints) { StabilityConstraints->BeginFrame(); }

	for (const FCirrovaVehicleAsyncInput& VehicleInput : Input->Vehicles)
	{
		FCirrovaVehicleRuntime* Runtime = VehicleInput.Runtime;
		if (!Runtime || !Runtime->Graph || !Runtime->Graph->Simulator) { continue; }

		const FCirrovaParticleRef Particle =
			FCirrovaPhysicsAdapter::ResolveRigidParticle(VehicleInput.Proxy);
		if (!Particle.IsValid()) { continue; }
		Runtime->VehicleId = VehicleInput.VehicleId;

		FCirrovaVehicleAsyncInput EffectiveInput;
		const FCirrovaVehicleAsyncInput* ActiveInputPtr = &VehicleInput;
		if (Runtime->PreparedNetworkControl.bValid && Runtime->PreparedNetworkControl.bUseNetworkInput)
		{
			EffectiveInput = VehicleInput;
			CirrovaApplyPreparedNetworkControl(Runtime->PreparedNetworkControl, EffectiveInput);
			ActiveInputPtr = &EffectiveInput;
		}
		const FCirrovaVehicleAsyncInput& ActiveInput = *ActiveInputPtr;
		Runtime->bKeepAwake = ActiveInput.bKeepAwake;

		ApplyModulePlan(ActiveInput, *Runtime);

		if (ActiveInput.bResetRequested)
		{
			ResetRuntimeState(*Runtime);
			// 复位包含停车：清除线/角速度并重建接触历史，下一物理步重新求解接触。
			FCirrovaPhysicsAdapter::SetParticleLinearVelocity(Particle, FVector::ZeroVector);
			FCirrovaPhysicsAdapter::SetParticleAngularVelocity(Particle, FVector::ZeroVector);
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

		// 脉冲在本步 UpdateDrivetrainState 内消费清零，休眠门控需使用消费前的待处理状态。
		const bool bPendingShiftAtStepStart = Runtime->bPendingChangeUp
			|| Runtime->bPendingChangeDown
			|| Runtime->bPendingNeutralReset;

		if (WheelConstraints) { WheelConstraints->MarkOwnerActive(VehicleInput.VehicleId); }
		bool bWantStabilityConstraint = false;
		if (StabilityConstraints)
		{
			bWantStabilityConstraint = Runtime->MaxPitchRollCos > -1.0f;
			if (bWantStabilityConstraint)
			{
				StabilityConstraints->MarkOwnerActive(VehicleInput.VehicleId);
				int32 StabilityIndex = Runtime->StabilityConstraintIndex;
				if (!StabilityConstraints->IsBoundToOwner(StabilityIndex, VehicleInput.VehicleId)
					|| !FCirrovaPhysicsAdapter::IsStabilityConstraintBoundToParticle(
						*StabilityConstraints,
						StabilityIndex,
						Particle))
				{
					StabilityIndex = FCirrovaPhysicsAdapter::AcquireStabilityConstraint(
						*StabilityConstraints,
						Particle,
						VehicleInput.VehicleId
					);
				}
				Runtime->StabilityConstraintIndex = StabilityIndex;
				Runtime->bUseStabilityConstraint = StabilityIndex != INDEX_NONE;
			}
			else
			{
				// 约束禁用：不标记活跃，由 EndFrame 释放该 owner 的旧槽位（覆盖重塑后索引丢失的情况）。
				if (Runtime->StabilityConstraintIndex != INDEX_NONE)
				{
					StabilityConstraints->ReleaseConstraint(Runtime->StabilityConstraintIndex);
					Runtime->StabilityConstraintIndex = INDEX_NONE;
				}
				Runtime->bUseStabilityConstraint = false;
			}
		}
		else
		{
			Runtime->bUseStabilityConstraint = false;
		}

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
			FCirrovaPhysicsAdapter::WakeParticle(Particle);
		}
		if (!Runtime->bAllowPhysicsSleep || Runtime->bNeverSleep)
		{
			FCirrovaPhysicsAdapter::SetParticleSleepThresholdMultiplier(Particle, 0.0f);
			FCirrovaPhysicsAdapter::WakeParticle(Particle);
		}

		PrepareVehicle(
			DeltaTime,
			ActiveInput,
			WheelConstraints,
			*Runtime,
			Particle
		);

		if (Runtime->bUseSleepGating)
		{
			CirrovaEngine::FCirrovaSleepInput SleepInput;
			SleepInput.bAllowSleep = Runtime->bAllowPhysicsSleep;
			SleepInput.bNeverSleep = Runtime->bNeverSleep;
			SleepInput.bKeepAwake = ActiveInput.bKeepAwake || Runtime->bKeepAwake;
			SleepInput.Throttle = ActiveInput.Throttle;
			SleepInput.Steering = ActiveInput.Steering;
			SleepInput.Brake = ActiveInput.Brake;
			SleepInput.Handbrake = ActiveInput.Handbrake;
			SleepInput.Clutch = ActiveInput.Clutch;
			SleepInput.Boost = ActiveInput.Boost;
			SleepInput.Gear = ActiveInput.Gear;
			SleepInput.bReverse = ActiveInput.bReverseRequest;
			SleepInput.bShiftPulse = ActiveInput.bChangeUp || ActiveInput.bChangeDown || ActiveInput.bNeutralReset;
			SleepInput.bEngineInputPending = false;
			SleepInput.PrimoverEnabled = Runtime->bLastEngineEnabled;
			float EngineOmega = Runtime->bTrackedVehicle && FMath::IsFinite(Runtime->TrackedEngineOmega)
				? Runtime->TrackedEngineOmega : 0.0f;
			if (!Runtime->bTrackedVehicle
				&& Runtime->EngineShaftPort.IsValid()
				&& Runtime->Graph && Runtime->Graph->Simulator)
			{
				float ShaftOmega = 0.0f;
				if (Runtime->Graph->Simulator->ReadOmega(Runtime->EngineShaftPort, ShaftOmega)
					&& FMath::IsFinite(ShaftOmega))
				{
					EngineOmega = ShaftOmega;
				}
			}
			SleepInput.EngineOmega = EngineOmega;
			SleepInput.IdleOmega = Runtime->EngineIdleAngularVelocity;
			SleepInput.IdleOmegaToleranceRadPerSec = 0.0f;
			SleepInput.ShiftPhase = Runtime->DrivetrainOutput.ShiftPhase;
			SleepInput.ShiftTimer = Runtime->DrivetrainOutput.ShiftTimer;
			SleepInput.ClutchReleaseTimer = Runtime->DrivetrainOutput.ClutchReleaseTimer;
			SleepInput.LatencyTimer = Runtime->DrivetrainOutput.LatencyTimer;
			SleepInput.bShiftPending = bPendingShiftAtStepStart;
			float WheelOmegaMax = 0.0f;
			for (const FCirrovaWheelRuntime& Wheel : Runtime->Wheels)
			{
				if (FMath::IsFinite(Wheel.Omega))
				{
					WheelOmegaMax = FMath::Max(WheelOmegaMax, FMath::Abs(Wheel.Omega));
				}
			}
			SleepInput.WheelOmegaMaxRad = WheelOmegaMax;
			SleepInput.WheelSleepThresholdRad = Runtime->SleepWheelOmegaThresholdRadPerSec;
			SleepInput.bLeanAssistActive = Runtime->bLeanActive;
			SleepInput.bStabilityAssistActive = false;
			const bool bCanSleep = CirrovaEngine::EvaluateVehicleSleepGate(SleepInput);
			if (!bCanSleep && Runtime->bAllowPhysicsSleep && !Runtime->bNeverSleep)
			{
				FCirrovaPhysicsAdapter::SetParticleSleepCounter(Particle, 0);
			}
		}

		if (StabilityConstraints && bWantStabilityConstraint && Runtime->StabilityConstraintIndex != INDEX_NONE)
		{
			FCirrovaVehicleStabilitySettings StabilitySettings;
			FCirrovaPhysicsAdapter::SetStabilitySettings(
				StabilitySettings,
				true,
				Runtime->EffectiveWorldUp,
				FVector(0.0f, 0.0f, 1.0f),
				Runtime->MaxPitchRollCos
			);
			StabilityConstraints->SetSettings(Runtime->StabilityConstraintIndex, StabilitySettings);
			CirrovaStateConsumeStability(*StabilityConstraints, *Runtime);
		}
		else if (StabilityConstraints && Runtime->StabilityConstraintIndex != INDEX_NONE)
		{
			FCirrovaVehicleStabilitySettings DisabledSettings;
			FCirrovaPhysicsAdapter::SetStabilitySettings(
				DisabledSettings,
				false,
				FVector(0.0f, 0.0f, 1.0f),
				FVector(0.0f, 0.0f, 1.0f),
				-1.0f
			);
			StabilityConstraints->SetSettings(Runtime->StabilityConstraintIndex, DisabledSettings);
		}

		FPendingVehicle& Pending = PendingVehicles.AddDefaulted_GetRef();
		Pending.Runtime = Runtime;
		Pending.Proxy = VehicleInput.Proxy;
		Pending.VehicleId = VehicleInput.VehicleId;
	}
	PendingPreSimulateMs = static_cast<float>(
		(FPlatformTime::Seconds() - PendingStepStartSeconds) * 1000.0
	);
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
		const FCirrovaParticleRef Particle =
			FCirrovaPhysicsAdapter::ResolveRigidParticle(Pending.Proxy);
		if (!Particle.IsValid()) { continue; }

		FCirrovaVehicleOutput& VehicleOutput = Output.Vehicles.AddDefaulted_GetRef();
		VehicleOutput.VehicleId = Pending.VehicleId;
		VehicleOutput.InternalTime = static_cast<float>(GetSimTime_Internal());
		VehicleOutput.StepDeltaSeconds = PendingDeltaTime;
		VehicleOutput.bReplaySuppressed = Pending.Runtime->bResimulating;
		FinishVehicle(
			PendingDeltaTime,
			PendingWheelConstraints,
			*Pending.Runtime,
			Particle,
			VehicleOutput
		);
		VehicleOutput.EffectiveGravityMps2 = Pending.Runtime->EffectiveGravityMps2;
		VehicleOutput.EffectiveWorldUp = Pending.Runtime->EffectiveWorldUp;
		VehicleOutput.bStabilityConstraintActive = Pending.Runtime->bUseStabilityConstraint;

		// 静止保持：步末清除残余速度，使底盘满足休眠条件。
		if (Pending.Runtime->bStaticHoldActive)
		{
			FCirrovaPhysicsAdapter::SetParticleLinearVelocity(Particle, FVector::ZeroVector);
			FCirrovaPhysicsAdapter::SetParticleAngularVelocity(Particle, FVector::ZeroVector);
		}

		// 每步末、消费帧输出前刷新网络桥状态镜像（含重演帧，供 BuildData/比较/快照）。
		UpdateBridgeCurrentState(
			*Pending.Runtime,
			Particle,
			static_cast<float>(GetSimTime_Internal()),
			PendingWheelConstraints,
			PendingStabilityConstraints
		);

		if (PendingStabilityConstraints && Pending.Runtime->StabilityConstraintIndex != INDEX_NONE)
		{
			const FCirrovaVehicleStabilityResults StabilityResults = PendingStabilityConstraints->ConsumeFrameResults(
				Pending.Runtime->StabilityConstraintIndex
			);
			VehicleOutput.bPitchRollLimitActive = StabilityResults.bLimitActive;
			const bool bStabilityValuesFinite = FMath::IsFinite(StabilityResults.CosPitchRoll)
				&& FMath::IsFinite(StabilityResults.AccumulatedImpulse);
			VehicleOutput.PitchRollLimitError = Pending.Runtime->bUseStabilityConstraint && bStabilityValuesFinite
				? FMath::Max(0.0f, Pending.Runtime->MaxPitchRollCos - StabilityResults.CosPitchRoll)
				: 0.0f;
			VehicleOutput.StabilityImpulse = bStabilityValuesFinite
				? StabilityResults.AccumulatedImpulse : 0.0f;
		}
	}

	// 未在本步出现的载具所拥有的约束槽位在此释放。
	if (PendingWheelConstraints) { PendingWheelConstraints->EndFrame(); }
	if (PendingStabilityConstraints) { PendingStabilityConstraints->EndFrame(); }

	PendingVehicles.Reset();
	PendingWheelConstraints = nullptr;
	PendingStabilityConstraints = nullptr;
	PendingDeltaTime = 0.0f;

	Output.PostSolveMs =
		static_cast<float>((FPlatformTime::Seconds() - PostSolveStartSeconds) * 1000.0);
}
