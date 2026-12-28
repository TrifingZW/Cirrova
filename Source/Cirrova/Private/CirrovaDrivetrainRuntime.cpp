#include "CirrovaDrivetrainRuntime.h"

#include <algorithm>
#include <cmath>

namespace
{
	constexpr float DrivetrainPi = 3.14159265358979323846f;

	float FiniteOr(const float Value, const float Fallback)
	{
		return FMath::IsFinite(Value) ? Value : Fallback;
	}

	float Clamp01(const float Value)
	{
		return FMath::IsFinite(Value) ? FMath::Clamp(Value, 0.0f, 1.0f) : 0.0f;
	}


	/** 电动机连续扭矩形状（与容器 FMotor 同一公式）。 */
	float MotorShape(const float Ratio)
	{
		const float R = FMath::IsFinite(Ratio) ? FMath::Clamp(Ratio, 0.0f, 1.0f) : 0.0f;
		const float Delta = 1.0f - 2.0f * R;
		const float Peak = 1.0f - 0.5f * Delta * Delta;
		const float Taper = FMath::Clamp((1.0f - R) / 0.1f, 0.0f, 1.0f);
		const float Shape = Peak * Taper;
		return (FMath::IsFinite(Shape) && Shape > 0.0f) ? Shape : 0.0f;
	}

	float ComputeDrivetrainPhaseRamp(
		const FCirrovaDrivetrainConfig& Config,
		const FCirrovaDrivetrainOutput& State
	)
	{
		switch (State.ShiftPhase)
		{
		case CirrovaEngine::ECirrovaShiftPhase::Shifting:
			return 0.0f;
		case CirrovaEngine::ECirrovaShiftPhase::ClutchRelease:
		{
			if (!FMath::IsFinite(Config.ClutchReleaseTime) || Config.ClutchReleaseTime <= 0.0f)
			{
				return 1.0f;
			}
			const float Elapsed = Config.ClutchReleaseTime
				- FMath::Clamp(State.ClutchReleaseTimer, 0.0f, Config.ClutchReleaseTime);
			return Clamp01(Elapsed / Config.ClutchReleaseTime);
		}
		default:
			return 1.0f;
		}
	}

	void EnterPostShiftPhase(
		const FCirrovaDrivetrainConfig& Config,
		FCirrovaDrivetrainOutput& State
	)
	{
		State.ClutchReleaseTimer = 0.0f;
		State.LatencyTimer = 0.0f;
		if (FMath::IsFinite(Config.ClutchReleaseTime) && Config.ClutchReleaseTime > 0.0f)
		{
			State.ShiftPhase = CirrovaEngine::ECirrovaShiftPhase::ClutchRelease;
			State.ClutchReleaseTimer = Config.ClutchReleaseTime;
		}
		else if (FMath::IsFinite(Config.ShiftLatencyTime) && Config.ShiftLatencyTime > 0.0f)
		{
			State.ShiftPhase = CirrovaEngine::ECirrovaShiftPhase::Latency;
			State.LatencyTimer = Config.ShiftLatencyTime;
		}
		else
		{
			State.ShiftPhase = CirrovaEngine::ECirrovaShiftPhase::Idle;
		}
	}
}

void FCirrovaDrivetrainRuntime::Configure(const FCirrovaDrivetrainConfig& InConfig)
{
	Config = InConfig;
	Config.FinalDriveRatio = FMath::IsFinite(Config.FinalDriveRatio) && Config.FinalDriveRatio > 0.0f
		? Config.FinalDriveRatio
		: 1.0f;
	const float MotorMaxOmega = FMath::IsFinite(Config.MotorMaxRPM) && Config.MotorMaxRPM > 0.0f
		? Config.MotorMaxRPM * 2.0f * DrivetrainPi / 60.0f
		: 0.0f;
	Config.MotorMaxOmega = FMath::IsFinite(MotorMaxOmega) && MotorMaxOmega > 0.0f ? MotorMaxOmega : 0.0f;
	Config.TransmissionEfficiency = FMath::IsFinite(Config.TransmissionEfficiency)
		? FMath::Clamp(Config.TransmissionEfficiency, 0.0001f, 1.0f)
		: 1.0f;
	Config.GearChangeTime = FiniteOr(Config.GearChangeTime, 0.0f);
	Config.GearHysteresisTime = FiniteOr(Config.GearHysteresisTime, 0.0f);
	Config.GearChangeTime = FMath::Max(Config.GearChangeTime, 0.0f);
	Config.GearHysteresisTime = FMath::Max(Config.GearHysteresisTime, 0.0f);
	Config.ClutchReleaseTime = (FMath::IsFinite(Config.ClutchReleaseTime) && Config.ClutchReleaseTime > 0.0f)
		? Config.ClutchReleaseTime
		: 0.0f;
	Config.ShiftLatencyTime = (FMath::IsFinite(Config.ShiftLatencyTime) && Config.ShiftLatencyTime > 0.0f)
		? Config.ShiftLatencyTime
		: 0.0f;
	Config.TransmissionType = Config.TransmissionType != 0 ? 1 : 0;
	Config.AutoStartThrottleThreshold = FMath::Max(FiniteOr(Config.AutoStartThrottleThreshold, 0.0f), 0.0f);
	Config.AutoReverseSpeedThreshold = FMath::Max(FiniteOr(Config.AutoReverseSpeedThreshold, 0.0f), 0.0f);
	Config.EngineMaxTorque = FMath::Max(FiniteOr(Config.EngineMaxTorque, 0.0f), 0.0f);
	Config.MotorMaxTorque = FMath::Max(FiniteOr(Config.MotorMaxTorque, 0.0f), 0.0f);
	Config.EngineMaxOmega = FMath::Max(FiniteOr(Config.EngineMaxOmega, 0.0f), 0.0f);
	Config.EngineInertia = FMath::Max(FiniteOr(Config.EngineInertia, 0.0f), 0.0f);
	Config.EngineIdleOmega = FMath::Max(FiniteOr(Config.EngineIdleOmega, 0.0f), 0.0f);
	Config.EngineIdleTorque = FMath::Max(FiniteOr(Config.EngineIdleTorque, 0.0f), 0.0f);
	Config.IdleCreepTorqueRatio = FMath::Max(FiniteOr(Config.IdleCreepTorqueRatio, 0.0f), 0.0f);
	Config.RevUpRateRadPerSec2 = FMath::Max(FiniteOr(Config.RevUpRateRadPerSec2, 0.0f), 0.0f);
	Config.RevDownRateRadPerSec2 = FMath::Max(FiniteOr(Config.RevDownRateRadPerSec2, 0.0f), 0.0f);
	Config.RevLimitSoftBand = FMath::Clamp(FiniteOr(Config.RevLimitSoftBand, 0.0f), 0.0f, 0.5f);
	Config.OverRevBrakeScale = FMath::Max(FiniteOr(Config.OverRevBrakeScale, 0.0f), 0.0f);
	Config.ShiftUpSlipGateThreshold = (FMath::IsFinite(Config.ShiftUpSlipGateThreshold)
		&& Config.ShiftUpSlipGateThreshold >= 0.0f)
		? Config.ShiftUpSlipGateThreshold
		: 0.1f;
	Config.EngineAngularDamping = (FMath::IsFinite(Config.EngineAngularDamping)
		&& Config.EngineAngularDamping >= 0.0f)
		? Config.EngineAngularDamping
		: 0.0f;
	Reset();
}

void FCirrovaDrivetrainRuntime::Reset()
{
	State = FCirrovaDrivetrainOutput{};
}

void FCirrovaDrivetrainRuntime::RestoreState(const FCirrovaDrivetrainOutput& InState)
{
	State = InState;
	State.CurrentGear = ClampGear(State.CurrentGear);
	State.TargetGear = ClampGear(State.TargetGear);
	State.ShiftFromGear = ClampGear(State.ShiftFromGear);
	State.LastEngagedGear = ClampGear(State.LastEngagedGear);
	State.ShiftTimer = FMath::Max(FiniteOr(State.ShiftTimer, 0.0f), 0.0f);
	State.bShifting = State.ShiftTimer > 0.0f;
	State.HysteresisTimer = FMath::Max(FiniteOr(State.HysteresisTimer, 0.0f), 0.0f);
	State.ClutchReleaseTimer = FMath::Max(FiniteOr(State.ClutchReleaseTimer, 0.0f), 0.0f);
	State.LatencyTimer = FMath::Max(FiniteOr(State.LatencyTimer, 0.0f), 0.0f);
	State.ClutchEngagement = Clamp01(State.ClutchEngagement);
	State.ClutchSlipRad = FiniteOr(State.ClutchSlipRad, 0.0f);
	State.GearRatio = FiniteOr(State.GearRatio, 0.0f);
	State.ChangeUpRPM = FMath::Max(FiniteOr(State.ChangeUpRPM, 0.0f), 0.0f);
	State.ChangeDownRPM = FMath::Max(FiniteOr(State.ChangeDownRPM, 0.0f), 0.0f);
	State.WheelSpeedAtClutchRPM = FMath::Max(FiniteOr(State.WheelSpeedAtClutchRPM, 0.0f), 0.0f);
	const uint8 PhaseValue = static_cast<uint8>(State.ShiftPhase);
	if (PhaseValue > static_cast<uint8>(CirrovaEngine::ECirrovaShiftPhase::Latency))
	{
		State.ShiftPhase = CirrovaEngine::ECirrovaShiftPhase::Idle;
	}
}

float FCirrovaDrivetrainRuntime::MaxPrimeOmega() const
{
	if (Config.bUseMotor)
	{
		return FMath::IsFinite(Config.MotorMaxOmega) ? FMath::Max(Config.MotorMaxOmega, 0.0f) : 0.0f;
	}
	return FMath::IsFinite(Config.EngineMaxOmega) ? FMath::Max(Config.EngineMaxOmega, 0.0f) : 0.0f;
}

float FCirrovaDrivetrainRuntime::MaxPrimeRPM() const
{
	const float RPM = MaxPrimeOmega() * 60.0f / (2.0f * DrivetrainPi);
	return FMath::IsFinite(RPM) && RPM > 0.0f ? RPM : 0.0f;
}

float FCirrovaDrivetrainRuntime::IdleRPM() const
{
	if (Config.bUseMotor) { return 0.0f; }
	const float RPM = FMath::Max(FiniteOr(Config.EngineIdleOmega, 0.0f), 0.0f) * 60.0f / (2.0f * DrivetrainPi);
	return FMath::IsFinite(RPM) && RPM > 0.0f ? RPM : 0.0f;
}

int32 FCirrovaDrivetrainRuntime::ClampGear(const int32 Gear) const
{
	const int32 ForwardCount = static_cast<int32>(Config.ForwardRatios.size());
	const int32 ReverseCount = static_cast<int32>(Config.ReverseRatios.size());
	return FMath::Clamp(Gear, -ReverseCount, ForwardCount);
}

float FCirrovaDrivetrainRuntime::EffectiveGearRatio(const int32 Gear) const
{
	if (Gear == 0) { return 0.0f; }
	const float FinalDrive = Config.FinalDriveRatio > 0.0f ? Config.FinalDriveRatio : 1.0f;
	if (Gear > 0)
	{
		const int32 Index = Gear - 1;
		if (!Config.ForwardRatios.empty() && Index < static_cast<int32>(Config.ForwardRatios.size()))
		{
			const float Ratio = Config.ForwardRatios[static_cast<size_t>(Index)];
			if (FMath::IsFinite(Ratio) && Ratio > 0.0f)
			{
				const float Effective = Ratio * FinalDrive;
				if (FMath::IsFinite(Effective) && Effective > 0.0f) { return Effective; }
			}
		}
		return 0.0f;
	}
	const int64 ReverseIndex = -static_cast<int64>(Gear) - 1;
	if (ReverseIndex >= 0 && ReverseIndex < static_cast<int64>(Config.ReverseRatios.size()))
	{
		const float Ratio = Config.ReverseRatios[static_cast<size_t>(ReverseIndex)];
		if (FMath::IsFinite(Ratio) && Ratio > 0.0f)
		{
			const float Effective = -Ratio * FinalDrive;
			if (FMath::IsFinite(Effective) && Effective < 0.0f) { return Effective; }
		}
	}
	return 0.0f;
}

void FCirrovaDrivetrainRuntime::InitializeState(const FCirrovaDrivetrainInput& In)
{
	State = FCirrovaDrivetrainOutput{};
	State.bInitialized = true;
	State.ClutchEngagement = 1.0f;

	if (Config.TransmissionType == 0)
	{
		State.TargetGear = ClampGear(In.Gear);
		if (Config.GearChangeTime <= 0.0f)
		{
			State.CurrentGear = State.TargetGear;
		}
		else
		{
			State.ShiftFromGear = 0;
			State.CurrentGear = 0;
			State.ShiftTimer = FMath::Max(Config.GearChangeTime, 0.0f);
		}
	}
	else
	{
		State.CurrentGear = 0;
		State.TargetGear = 0;
		State.bNeutralRequested = false;
	}
}

void FCirrovaDrivetrainRuntime::StartShift(const int32 NewTarget, const bool bSetHysteresis)
{
	State.TargetGear = NewTarget;
	State.bShiftBlockedBySlip = false;
	if (Config.GearChangeTime <= 0.0f)
	{
		State.CurrentGear = NewTarget;
		State.ShiftTimer = 0.0f;
		EnterPostShiftPhase(Config, State);
	}
	else
	{
		State.ShiftFromGear = State.CurrentGear;
		State.CurrentGear = 0;
		State.ShiftTimer = FMath::Max(Config.GearChangeTime, 0.0f);
		State.ShiftPhase = CirrovaEngine::ECirrovaShiftPhase::Shifting;
		State.ClutchReleaseTimer = 0.0f;
		State.LatencyTimer = 0.0f;
	}
	if (bSetHysteresis)
	{
		State.HysteresisTimer = FMath::Max(Config.GearHysteresisTime, 0.0f);
	}
}

void FCirrovaDrivetrainRuntime::ComputeShiftPoints(float& OutUp, float& OutDown) const
{
	CirrovaEngine::FCirrovaTransmissionShiftSettings Settings;
	Settings.ShiftUpRPMRatio = Config.ShiftUpRPMRatio;
	Settings.ShiftDownRPMRatio = Config.ShiftDownRPMRatio;
	const CirrovaEngine::FCirrovaTransmissionShiftPoints Points =
		CirrovaEngine::CalculateTransmissionShiftPoints(
			Settings,
			Config.ForwardRatios,
			Config.ReverseRatios,
			MaxPrimeRPM(),
			IdleRPM()
		);
	if (Points.bAutoCalculated
		&& FMath::IsFinite(Points.ChangeUpRPM)
		&& FMath::IsFinite(Points.ChangeDownRPM)
		&& Points.ChangeUpRPM > 0.0f
		&& Points.ChangeDownRPM >= 0.0f)
	{
		OutUp = Points.ChangeUpRPM;
		OutDown = Points.ChangeDownRPM;
		return;
	}
	// 计算失败时保留调用方传入的有效旧值；无有效旧值才退回安全边界，MaxRPM<=0 时不可自动换挡。
	if (FMath::IsFinite(OutUp) && OutUp > 0.0f
		&& FMath::IsFinite(OutDown) && OutDown >= 0.0f)
	{
		return;
	}
	const float MaxRPM = MaxPrimeRPM();
	const float Idle = FMath::Clamp(IdleRPM(), 0.0f, MaxRPM);
	OutUp = MaxRPM;
	OutDown = Idle;
}

void FCirrovaDrivetrainRuntime::UpdateState(
	const FCirrovaDrivetrainInput& In,
	FCirrovaDrivetrainOutput& Out
)
{
	const float DeltaTime = FMath::IsFinite(In.DeltaTime) && In.DeltaTime > 0.0f ? In.DeltaTime : 0.0f;
	if (!State.bInitialized)
	{
		InitializeState(In);
	}
	if (State.ShiftTimer > 0.0f && State.ShiftPhase == CirrovaEngine::ECirrovaShiftPhase::Idle)
	{
		// 兼容旧恢复状态：旧字段仅存在 ShiftTimer，补全阶段诊断。
		State.ShiftPhase = CirrovaEngine::ECirrovaShiftPhase::Shifting;
	}
	if (DeltaTime <= 0.0f)
	{
		const float PhaseRamp = ComputeDrivetrainPhaseRamp(Config, State);
		State.ClutchEngagement = Config.bUseClutch
			? CirrovaEngine::ComputeClutchEngagementEffective(In.ClutchPedal, PhaseRamp, Config.ClutchStrength)
			: 1.0f;
		State.GearRatio = EffectiveGearRatio(State.CurrentGear);
		State.bShifting = State.ShiftTimer > 0.0f;
		State.WheelSpeedAtClutchRPM = FMath::IsFinite(In.WheelSpeedAtClutchRPM)
			? In.WheelSpeedAtClutchRPM
			: 0.0f;
		Out = State;
		return;
	}

	State.bShiftBlockedBySlip = false;
	const int32 ForwardCount = static_cast<int32>(Config.ForwardRatios.size());
	const int32 ReverseCount = static_cast<int32>(Config.ReverseRatios.size());
	const bool bAutomatic = Config.TransmissionType != 0;
	const float Throttle = Clamp01(In.Throttle);
	const float Brake = Clamp01(In.Brake);
	const float Handbrake = Clamp01(In.Handbrake);
	const bool bReverseAvailable = ReverseCount > 0;

	const auto RequestNeutral = [this]()
	{
		State.bNeutralRequested = true;
		State.TargetGear = 0;
		State.CurrentGear = 0;
		State.ShiftTimer = 0.0f;
		State.bAutoShiftArmed = false;
		State.bShiftBlockedBySlip = false;
		State.ShiftPhase = CirrovaEngine::ECirrovaShiftPhase::Idle;
		State.ClutchReleaseTimer = 0.0f;
		State.LatencyTimer = 0.0f;
	};

	// 1. 空挡请求（脉冲或自动挡绝对空挡输入）。
	if (In.bNeutralReset)
	{
		RequestNeutral();
	}
	else if (bAutomatic && In.Gear == 0)
	{
		RequestNeutral();
	}

	const bool bAutoReverseRequested = Config.bAutoReverseFromBrake
		&& Config.bAutoReverse
		&& bReverseAvailable
		&& Brake > 0.5f
		&& Throttle < FMath::Max(Config.AutoStartThrottleThreshold, 0.0f)
		&& FMath::Abs(FiniteOr(In.VehicleSpeedMps, 0.0f)) < FMath::Max(Config.AutoReverseSpeedThreshold, 0.0f);
	const bool bWantReverse = In.bReverseRequest || bAutoReverseRequested;

	if (!bAutomatic)
	{
		// 2. 手动：绝对目标（仅变化时应用） + 逐挡脉冲。
		int32 Desired = State.TargetGear;
		if (In.bApplyAbsoluteGear) { Desired = ClampGear(In.Gear); }
		if (In.bChangeUpPressed) { Desired = ClampGear(Desired + 1); }
		if (In.bChangeDownPressed) { Desired = ClampGear(Desired - 1); }
		State.TargetGear = Desired;
		if (State.CurrentGear != State.TargetGear && State.ShiftTimer <= 0.0f
			&& State.ShiftPhase == CirrovaEngine::ECirrovaShiftPhase::Idle)
		{
			StartShift(State.TargetGear, false);
		}
	}
	else
	{
		// 自动挡：在请求撤销且无起步意愿时清除空挡请求。
		if (State.bNeutralRequested && In.Gear != 0 && !In.bNeutralReset
			&& Throttle <= FMath::Max(Config.AutoStartThrottleThreshold, 0.0f)
			&& !bWantReverse)
		{
			State.bNeutralRequested = false;
		}

		if (!State.bNeutralRequested)
		{
			if (State.CurrentGear == 0 && State.ShiftTimer <= 0.0f && State.TargetGear == 0
				&& State.ShiftPhase == CirrovaEngine::ECirrovaShiftPhase::Idle)
			{
				// 空挡起步。
				const bool bStartForward = Throttle > FMath::Max(Config.AutoStartThrottleThreshold, 0.0f)
					&& ForwardCount > 0;
				const bool bStartReverse = bWantReverse && Config.bAutoReverse && bReverseAvailable;
				if (bStartForward || bStartReverse)
				{
					const int32 Direction = bStartReverse ? -1 : 1;
					State.bAutoShiftArmed = true;
					StartShift(Direction, false);
				}
			}
			else
			{
				// 方向切换与自动换挡判定相互独立：方向切换未发生时不阻断自动换挡。
				bool bDirectionChanged = false;
				if (Config.bAutoReverse
					&& State.CurrentGear != 0
					&& State.TargetGear == State.CurrentGear
					&& State.ShiftTimer <= 0.0f
					&& State.HysteresisTimer <= 0.0f
					&& State.ShiftPhase == CirrovaEngine::ECirrovaShiftPhase::Idle)
				{
					if (State.CurrentGear > 0 && bWantReverse && bReverseAvailable)
					{
						StartShift(-1, true);
						bDirectionChanged = true;
					}
					else if (State.CurrentGear < 0 && !bWantReverse && ForwardCount > 0)
					{
						StartShift(1, true);
						bDirectionChanged = true;
					}
				}

				if (!bDirectionChanged
					&& State.CurrentGear != 0
					&& State.TargetGear == State.CurrentGear
					&& State.ShiftTimer <= 0.0f
					&& State.HysteresisTimer <= 0.0f
					&& State.ShiftPhase == CirrovaEngine::ECirrovaShiftPhase::Idle
					&& State.bAutoShiftArmed)
				{
					// 自动换挡判定。
					float UpRPM = 0.0f;
					float DownRPM = 0.0f;
					if (State.ChangeUpRPM > 0.0f && State.ChangeDownRPM >= 0.0f)
					{
						UpRPM = State.ChangeUpRPM;
						DownRPM = State.ChangeDownRPM;
					}
					ComputeShiftPoints(UpRPM, DownRPM);
					if (UpRPM > 0.0f)
					{
						State.ChangeUpRPM = UpRPM;
						State.ChangeDownRPM = DownRPM;
					}
					const float MaxRPM = MaxPrimeRPM();
					if (State.ChangeUpRPM > 0.0f && MaxRPM > 0.0f)
					{
						const float RPM = FMath::Abs(FiniteOr(In.EngineOmega, 0.0f)) * 60.0f / (2.0f * DrivetrainPi);
						if (FMath::IsFinite(RPM) && RPM >= State.ChangeUpRPM)
						{
							int32 NewTarget = State.CurrentGear;
							if (State.CurrentGear > 0 && State.CurrentGear < ForwardCount)
							{
								NewTarget = State.CurrentGear + 1;
							}
							else if (State.CurrentGear < -1)
							{
								NewTarget = State.CurrentGear + 1;
							}
							if (NewTarget != State.CurrentGear)
							{
								const float PreviousRPM = FMath::IsFinite(In.PreviousRPM) ? In.PreviousRPM : RPM;
								const bool bGateAllowed = !Config.bUseShiftGates
									|| (In.bRPMIncreasing && CirrovaEngine::EvaluateAutomaticShiftGate(
										In.bAnyDrivenWheelSlipping,
										RPM,
										PreviousRPM,
										true
									));
								if (!bGateAllowed)
								{
									State.bShiftBlockedBySlip = true;
								}
								else
								{
									StartShift(NewTarget, true);
								}
							}
						}
						else if (FMath::IsFinite(RPM) && RPM <= State.ChangeDownRPM
							&& (State.CurrentGear > 1
								|| (State.CurrentGear < 0 && State.CurrentGear > -ReverseCount)))
						{
							StartShift(State.CurrentGear - 1, true);
						}
					}
				}
			}
		}
	}

	// 计时器推进：过渡结束切换实际啮合挡位，并推进离合释放/延迟阶段。
	if (State.ShiftTimer > 0.0f)
	{
		State.ShiftTimer = FMath::Max(State.ShiftTimer - DeltaTime, 0.0f);
		if (State.ShiftTimer <= 0.0f)
		{
			State.CurrentGear = State.TargetGear;
			if (State.ShiftPhase == CirrovaEngine::ECirrovaShiftPhase::Shifting
				|| State.ShiftPhase == CirrovaEngine::ECirrovaShiftPhase::Idle)
			{
				EnterPostShiftPhase(Config, State);
			}
		}
	}
	if (State.ShiftPhase == CirrovaEngine::ECirrovaShiftPhase::Shifting && State.ShiftTimer <= 0.0f)
	{
		State.CurrentGear = State.TargetGear;
		EnterPostShiftPhase(Config, State);
	}
	if (State.ShiftPhase == CirrovaEngine::ECirrovaShiftPhase::ClutchRelease)
	{
		State.ClutchReleaseTimer = FMath::Max(State.ClutchReleaseTimer - DeltaTime, 0.0f);
		if (State.ClutchReleaseTimer <= 0.0f)
		{
			State.ClutchReleaseTimer = 0.0f;
			if (FMath::IsFinite(Config.ShiftLatencyTime) && Config.ShiftLatencyTime > 0.0f)
			{
				State.ShiftPhase = CirrovaEngine::ECirrovaShiftPhase::Latency;
				State.LatencyTimer = Config.ShiftLatencyTime;
			}
			else
			{
				State.ShiftPhase = CirrovaEngine::ECirrovaShiftPhase::Idle;
				State.LatencyTimer = 0.0f;
			}
		}
	}
	else if (State.ShiftPhase == CirrovaEngine::ECirrovaShiftPhase::Latency)
	{
		State.LatencyTimer = FMath::Max(State.LatencyTimer - DeltaTime, 0.0f);
		if (State.LatencyTimer <= 0.0f)
		{
			State.LatencyTimer = 0.0f;
			State.ShiftPhase = CirrovaEngine::ECirrovaShiftPhase::Idle;
		}
	}
	if (State.HysteresisTimer > 0.0f)
	{
		State.HysteresisTimer = FMath::Max(State.HysteresisTimer - DeltaTime, 0.0f);
	}

	// 非空挡啮合更新（事件由 GT 基于输出边沿生成）。
	if (State.CurrentGear != 0 && State.CurrentGear != State.LastEngagedGear)
	{
		State.LastEngagedGear = State.CurrentGear;
		State.bHasGearShiftBaseline = true;
	}

	const float PhaseRamp = ComputeDrivetrainPhaseRamp(Config, State);
	const float Engagement = Config.bUseClutch
		? CirrovaEngine::ComputeClutchEngagementEffective(In.ClutchPedal, PhaseRamp, Config.ClutchStrength)
		: 1.0f;
	State.WheelSpeedAtClutchRPM = FMath::IsFinite(In.WheelSpeedAtClutchRPM)
		? In.WheelSpeedAtClutchRPM
		: 0.0f;
	State.ClutchEngagement = Engagement;
	State.bShifting = State.ShiftTimer > 0.0f;
	State.GearRatio = EffectiveGearRatio(State.CurrentGear);

	Out = State;
}

float FCirrovaDrivetrainRuntime::ComputeThrottleSignal(
	const float ThrottleAfterTCS,
	const float Omega,
	const bool bEngineEnabled
) const
{
	if (!bEngineEnabled) { return 0.0f; }
	float Throttle = Clamp01(ThrottleAfterTCS);
	if (Config.bUseMotor)
	{
		if (Config.MotorMaxOmega <= 0.0f) { return 0.0f; }
		return Throttle;
	}
	const float MaxOmega = Config.EngineMaxOmega;
	if (!FMath::IsFinite(MaxOmega) || MaxOmega <= 0.0f) { return 0.0f; }
	const float SafeOmega = FiniteOr(Omega, 0.0f);
	if (SafeOmega >= MaxOmega) { return 0.0f; }
	const float Band = FMath::IsFinite(Config.RevLimitSoftBand)
		? FMath::Clamp(Config.RevLimitSoftBand, 0.0f, 0.5f)
		: 0.0f;
	if (Band > 0.0f)
	{
		const float Start = (1.0f - Band) * MaxOmega;
		if (SafeOmega > Start)
		{
			Throttle *= FMath::Clamp((MaxOmega - SafeOmega) / (Band * MaxOmega), 0.0f, 1.0f);
		}
	}
	return Throttle;
}

float FCirrovaDrivetrainRuntime::EvaluateUnitTorque(const float ThrottleSignal, const float Omega) const
{
	const float Throttle = Clamp01(ThrottleSignal);
	const float SafeOmega = FiniteOr(Omega, 0.0f);
	if (Config.bUseMotor)
	{
		if (Config.MotorMaxOmega <= 0.0f) { return 0.0f; }
		const float Ratio = FMath::Clamp(FMath::Abs(SafeOmega) / Config.MotorMaxOmega, 0.0f, 1.0f);
		const float Result = Throttle * FMath::Max(Config.MotorMaxTorque, 0.0f) * MotorShape(Ratio);
		return (FMath::IsFinite(Result) && Result > 0.0f) ? Result : 0.0f;
	}

	const float MaxOmega = Config.EngineMaxOmega;
	if (!FMath::IsFinite(MaxOmega) || MaxOmega <= 0.0f) { return 0.0f; }
	const float Ratio = FMath::Clamp(SafeOmega / MaxOmega, 0.0f, 1.0f);
	const float Scale = Clamp01(CirrovaEngine::EvaluateTorqueCurve(Config.TorqueCurve, Ratio));
	const float Drive = Throttle * FMath::Max(Config.EngineMaxTorque, 0.0f) * Scale;

	float Idle = 0.0f;
	const float IdleOmega = FMath::Max(FiniteOr(Config.EngineIdleOmega, 0.0f), 0.0f);
	const float IdleTorque = FMath::Max(FiniteOr(Config.EngineIdleTorque, 0.0f), 0.0f);
	if (IdleOmega > 0.0f && IdleTorque > 0.0f && SafeOmega < IdleOmega)
	{
		const float IdleBand = FMath::Max(IdleOmega * 0.2f, 1.0e-6f);
		Idle = IdleTorque * FMath::Clamp((IdleOmega - SafeOmega) / IdleBand, 0.0f, 1.0f);
	}
	const float Result = FMath::Max(Drive, Idle);
	return FMath::IsFinite(Result) ? Result : 0.0f;
}

void FCirrovaDrivetrainRuntime::ComputeStepTorques(
	const FCirrovaDrivetrainInput& In,
	const FCirrovaDrivetrainOutput& StateOut,
	const float EngineOmega,
	FCirrovaDrivetrainTorques& Out
) const
{
	Out = FCirrovaDrivetrainTorques{};
	const float DeltaTime = FMath::IsFinite(In.DeltaTime) && In.DeltaTime > 0.0f ? In.DeltaTime : 0.0f;
	const float Omega = FiniteOr(EngineOmega, 0.0f);
	const float Throttle = Clamp01(In.Throttle);
	const float Brake = Clamp01(In.Brake);
	const float Handbrake = Clamp01(In.Handbrake);
	const bool bEnabled = In.bEngineEnabled;

	const float PhaseRamp = ComputeDrivetrainPhaseRamp(Config, StateOut);
	const float EffectiveClutchEngagement = Config.bUseClutch
		? CirrovaEngine::ComputeClutchEngagementEffective(In.ClutchPedal, PhaseRamp, Config.ClutchStrength)
		: 1.0f;

	Out.ThrottleSignal = ComputeThrottleSignal(Throttle, Omega, bEnabled);
	Out.UnitTorque = EvaluateUnitTorque(Out.ThrottleSignal, Omega);

	if (Config.bUseMotor)
	{
		// 电动机：无怠速/蠕行/制动曲线；禁用时信号已为 0，单元扭矩为 0。
		Out.NetTorque = Out.UnitTorque;
		if (!bEnabled)
		{
			Out.UnitTorque = 0.0f;
			Out.NetTorque = 0.0f;
			Out.ThrottleSignal = 0.0f;
		}
	}
	else
	{
		const float MaxOmega = FMath::Max(FiniteOr(Config.EngineMaxOmega, 0.0f), 1.0e-6f);
		const float MaxTorque = FMath::Max(FiniteOr(Config.EngineMaxTorque, 0.0f), 0.0f);
		const float IdleOmega = FMath::Max(FiniteOr(Config.EngineIdleOmega, 0.0f), 0.0f);
		const float IdleTorque = FMath::Max(FiniteOr(Config.EngineIdleTorque, 0.0f), 0.0f);
		float Injected = 0.0f;

		// 内燃机单元在禁用时仍会输出怠速扭矩，这里用等幅反向注入抵消。
		if (!bEnabled)
		{
			float IdleBase = 0.0f;
			if (IdleOmega > 0.0f && IdleTorque > 0.0f && Omega < IdleOmega)
			{
				const float IdleBand = FMath::Max(IdleOmega * 0.2f, 1.0e-6f);
				IdleBase = IdleTorque * FMath::Clamp((IdleOmega - Omega) / IdleBand, 0.0f, 1.0f);
			}
			Injected -= IdleBase;
			Out.UnitTorque = IdleBase;
			Out.ThrottleSignal = 0.0f;
		}

		// 发动机制动曲线（启用时容器线性制动已置 0）。
		if (bEnabled && Config.bUseEngineBrakingCurve && Throttle <= 0.02f && FMath::Abs(Omega) > IdleOmega)
		{
			const float RPM = FMath::Abs(Omega) * 60.0f / (2.0f * DrivetrainPi);
			const float BrakeTorque = CirrovaEngine::EvaluateEngineBrakingCurve(Config.EngineBrakingCurve, RPM);
			if (BrakeTorque > 0.0f && FMath::IsFinite(BrakeTorque))
			{
				Injected -= FMath::Sign(Omega) * BrakeTorque;
			}
		}

		// 怠速蠕行（事件/状态输出用 Out.bIdleCreepActive）。
		const bool bClutchEngaged = EffectiveClutchEngagement >= 0.5f;
		const bool bCreepConditions = bEnabled
			&& Config.IdleCreepTorqueRatio > 0.0f
			&& StateOut.CurrentGear != 0
			&& StateOut.ShiftTimer <= 0.0f
			&& bClutchEngaged
			&& Throttle < 0.02f
			&& Brake < 0.02f
			&& Handbrake < 0.02f;
		if (bCreepConditions && IdleOmega > 0.0f && Omega < IdleOmega)
		{
			const float Band = FMath::Max(0.2f * IdleOmega, 1.0e-6f);
			const float Fade = FMath::Clamp((IdleOmega - Omega) / Band, 0.0f, 1.0f);
			const float Creep = Config.IdleCreepTorqueRatio * MaxTorque * Fade * (1.0f - Throttle);
			if (Creep > 0.0f && FMath::IsFinite(Creep))
			{
				Injected += Creep;
				Out.bIdleCreepActive = true;
			}
		}

		// 超速制动。
		if (bEnabled && Config.OverRevBrakeScale > 0.0f && FMath::Abs(Omega) > MaxOmega)
		{
			const float Factor = FMath::Clamp((FMath::Abs(Omega) - MaxOmega) / MaxOmega, 0.0f, 1.0f);
			const float OverRev = Config.OverRevBrakeScale * MaxTorque * Factor;
			if (FMath::IsFinite(OverRev) && OverRev > 0.0f)
			{
				Injected -= FMath::Sign(Omega) * OverRev;
				Out.bOverRev = true;
			}
		}

		// 自由转速速率限制：仅动力链断开时生效（空挡或离合分离）。
		const bool bChainDisconnected = StateOut.CurrentGear == 0
			|| (Config.bUseClutch && EffectiveClutchEngagement < 0.05f);
		const bool bHasRate = (Config.RevUpRateRadPerSec2 > 0.0f || Config.RevDownRateRadPerSec2 > 0.0f);
		if (bChainDisconnected && bHasRate && DeltaTime > 0.0f
			&& Config.EngineInertia > 0.0f && FMath::IsFinite(Config.EngineInertia))
		{
			const float TotalPredicted = Out.UnitTorque + Injected;
			const float DriveDeltaOmega = TotalPredicted * DeltaTime / Config.EngineInertia;
			if (FMath::IsFinite(DriveDeltaOmega))
			{
				float AllowedDeltaOmega = DriveDeltaOmega;
				if (DriveDeltaOmega > 0.0f && Config.RevUpRateRadPerSec2 > 0.0f)
				{
					AllowedDeltaOmega = FMath::Min(DriveDeltaOmega, Config.RevUpRateRadPerSec2 * DeltaTime);
				}
				else if (DriveDeltaOmega < 0.0f && Config.RevDownRateRadPerSec2 > 0.0f)
				{
					AllowedDeltaOmega = FMath::Max(DriveDeltaOmega, -Config.RevDownRateRadPerSec2 * DeltaTime);
				}
				const float Correction = Config.EngineInertia
				 * (AllowedDeltaOmega - DriveDeltaOmega) / DeltaTime;
				if (FMath::IsFinite(Correction))
				{
					if (!FMath::IsNearlyZero(Correction))
					{
						Injected += Correction;
						Out.bFreeRevRateLimited = true;
					}
				}
			}
		}

		Out.InjectedTorque = Injected;
	}

	// 传动效率：挂挡啮合且非过渡、离合结合、原动机启用时按净输出向零缩放。
	const bool bClutchEngagedForEfficiency = EffectiveClutchEngagement >= 0.5f;
	if (bEnabled
		&& Config.TransmissionEfficiency < 1.0f
		&& StateOut.CurrentGear != 0
		&& StateOut.ShiftTimer <= 0.0f
		&& bClutchEngagedForEfficiency)
	{
		const float PrimeTorque = Out.UnitTorque + Out.InjectedTorque;
		const float Loss = -(1.0f - Config.TransmissionEfficiency) * PrimeTorque;
		Out.EfficiencyTorque = FMath::IsFinite(Loss) ? Loss : 0.0f;
	}

	Out.NetTorque = Out.UnitTorque + Out.InjectedTorque + Out.EfficiencyTorque;
	if (!FMath::IsFinite(Out.NetTorque))
	{
		Out.NetTorque = 0.0f;
		Out.InjectedTorque = 0.0f;
		Out.EfficiencyTorque = 0.0f;
	}
}
