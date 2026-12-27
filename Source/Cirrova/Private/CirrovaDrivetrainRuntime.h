#pragma once

#include "CoreMinimal.h"
#include "CirrovaEngineDrivetrain.h"

#include <utility>
#include <vector>

/** 传动运行态构建期配置（GT 从组件字段复制，构建后只读）。 */
struct FCirrovaDrivetrainConfig
{
	// 原动机类型：false = 内燃机，true = 电动机。
	bool bUseMotor = false;

#pragma region 内燃机

	float EngineMaxTorque = 300.0f;
	float EngineMaxOmega = 600.0f;
	float EngineInertia = 0.5f;
	float EngineIdleOmega = 0.0f;
	float EngineIdleTorque = 40.0f;
	bool bUseEngineBrakingCurve = false;
	/** (SpeedRatio, TorqueScale) */ std::vector<std::pair<float, float>> TorqueCurve;
	/** (RPM, TorqueN·m) */ std::vector<std::pair<float, float>> EngineBrakingCurve;
	float IdleCreepTorqueRatio = 0.0f;
	float RevUpRateRadPerSec2 = 0.0f;
	float RevDownRateRadPerSec2 = 0.0f;
	float RevLimitSoftBand = 0.0f;
	float OverRevBrakeScale = 0.0f;
	bool bClampEngineMaxOmega = false;

#pragma endregion

#pragma region 电动机

	float MotorMaxTorque = 200.0f;
	float MotorMaxRPM = 6000.0f;
	float MotorMaxOmega = 0.0f;
	float MotorInertia = 0.2f;

#pragma endregion

#pragma region 离合器

	bool bUseClutch = false;
	float ClutchMaxTorque = 500.0f;
	float ClutchStrength = 1.0f;

#pragma endregion

#pragma region 变速箱

	/** 前进/倒挡齿比幅值（>0）；主减速比单独保存。 */
	std::vector<float> ForwardRatios;
	std::vector<float> ReverseRatios;
	float FinalDriveRatio = 1.0f;
	/** 0 = 手动，1 = 自动（与 ECirrovaTransmissionType 对齐）。 */
	int32 TransmissionType = 0;
	float ShiftUpRPMRatio = 0.9f;
	float ShiftDownRPMRatio = 0.55f;
	float GearChangeTime = 0.0f;
	float GearHysteresisTime = 0.0f;
	float ClutchReleaseTime = 0.0f;
	float ShiftLatencyTime = 0.0f;
	bool bUseShiftGates = false;
	float ShiftUpSlipGateThreshold = 0.1f;
	float EngineAngularDamping = 0.0f;
	float TransmissionEfficiency = 1.0f;
	bool bAutoReverse = true;
	bool bAutoReverseFromBrake = false;
	float AutoStartThrottleThreshold = 0.05f;
	float AutoReverseSpeedThreshold = 1.0f;

#pragma endregion
};

/** 单步传动输入（已清洗，物理线程使用）。 */
struct FCirrovaDrivetrainInput
{
	float DeltaTime = 0.0f;
	/** 经 TCS 调制后的油门 [0,1]。 */
	float Throttle = 0.0f;
	float Brake = 0.0f;
	float Handbrake = 0.0f;
	/** 离合器踏板 [0,1]；0 接合、1 分离。 */
	float ClutchPedal = 0.0f;
	bool bReverseRequest = false;
	bool bChangeUpPressed = false;
	bool bChangeDownPressed = false;
	bool bNeutralReset = false;
	bool bEngineEnabled = true;
	/** 绝对目标挡位（手动挡直接采用）。 */
	int32 Gear = 0;
	/** 本步是否应用绝对 Gear（仅绝对输入变化/首次时置真，避免覆盖逐挡脉冲）。 */
	bool bApplyAbsoluteGear = true;
	float VehicleSpeedMps = 0.0f;
	float EngineOmega = 0.0f;
	// 自动升挡门控与离合端轮速诊断（默认值保持旧行为）。
	bool bAnyDrivenWheelSlipping = false;
	bool bRPMIncreasing = true;
	float PreviousRPM = 0.0f;
	float WheelSpeedAtClutchRPM = 0.0f;
};

/** 传动状态输出（同时作为网络/重建迁移快照）。 */
struct FCirrovaDrivetrainOutput
{
	bool bInitialized = false;
	int32 CurrentGear = 0;
	int32 TargetGear = 0;
	float ShiftTimer = 0.0f;
	float HysteresisTimer = 0.0f;
	int32 ShiftFromGear = 0;
	int32 LastEngagedGear = 0;
	bool bHasGearShiftBaseline = false;
	bool bNeutralRequested = false;
	bool bAutoShiftArmed = false;
	float ChangeUpRPM = 0.0f;
	float ChangeDownRPM = 0.0f;
	float GearRatio = 0.0f;
	float ClutchEngagement = 1.0f;
	float ClutchSlipRad = 0.0f;
	bool bShifting = false;
	// 阶段状态机与诊断（默认 Idle/0 保持旧输出）。
	CirrovaEngine::ECirrovaShiftPhase ShiftPhase = CirrovaEngine::ECirrovaShiftPhase::Idle;
	float ClutchReleaseTimer = 0.0f;
	float LatencyTimer = 0.0f;
	float WheelSpeedAtClutchRPM = 0.0f;
	bool bShiftBlockedBySlip = false;
};

/** 单步传动扭矩求解结果。 */
struct FCirrovaDrivetrainTorques
{
	float ThrottleSignal = 0.0f;
	float UnitTorque = 0.0f;
	float InjectedTorque = 0.0f;
	float EfficiencyTorque = 0.0f;
	float NetTorque = 0.0f;
	bool bOverRev = false;
	bool bIdleCreepActive = false;
	bool bFreeRevRateLimited = false;
};

/**
 * 1D 传动运行态：齿轮箱/原动机/离合状态机与运行时扭矩注入。
 *
 * 状态机在物理线程每物理步推进一次；扭矩在每个一维求解步前按当前角速度计算。
 * 所有注入扭矩由调用方经 FSimulator::AddTorque 叠加，不覆盖容器单元扭矩。
 */
class FCirrovaDrivetrainRuntime final
{
public:
	void Configure(const FCirrovaDrivetrainConfig& InConfig);
	void Reset();

	/** 推进齿轮箱/方向/自动换挡状态，产出信号与遥测；每个物理步调用一次。 */
	void UpdateState(const FCirrovaDrivetrainInput& In, FCirrovaDrivetrainOutput& Out);

	/** 计算本步原动机单元扭矩、运行时注入扭矩与效率补偿（按当前角速度）。 */
	void ComputeStepTorques(
		const FCirrovaDrivetrainInput& In,
		const FCirrovaDrivetrainOutput& State,
		const float EngineOmega,
		FCirrovaDrivetrainTorques& Out
	) const;

	/** 镜像容器原动机单元扭矩（仅用于诊断/注入计算）。 */
	float EvaluateUnitTorque(const float ThrottleSignal, const float Omega) const;

	/** 写入原动机的油门信号（含断开/软限速）。 */
	float ComputeThrottleSignal(const float ThrottleAfterTCS, const float Omega, const bool bEngineEnabled) const;

	/** 指定挡位的有效有符号齿比（含主减速比）；0 空挡/越界返回 0。 */
	float EffectiveGearRatio(int32 Gear) const;

	/** 目标挡位钳制到可用的前进/倒挡范围。 */
	int32 ClampGear(int32 Gear) const;

	float MaxPrimeOmega() const;
	float MaxPrimeRPM() const;
	float IdleRPM() const;
	bool IsEngine() const { return !Config.bUseMotor; }
	const FCirrovaDrivetrainConfig& GetConfig() const { return Config; }

	/** 当前状态快照（网络/重建迁移）。 */
	const FCirrovaDrivetrainOutput& GetState() const { return State; }

	/** 恢复状态快照（重建/网络）。 */
	void RestoreState(const FCirrovaDrivetrainOutput& InState);

private:
	void InitializeState(const FCirrovaDrivetrainInput& In);
	void StartShift(int32 NewTarget, bool bSetHysteresis);
	void ComputeShiftPoints(float& OutUp, float& OutDown) const;

	FCirrovaDrivetrainConfig Config;
	FCirrovaDrivetrainOutput State;
};
