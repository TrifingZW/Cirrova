#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

#include <cstdint>
#include <utility>
#include <vector>

namespace CirrovaEngine
{
	/** 自动变速箱阶段。 */
	enum class ECirrovaShiftPhase : uint8_t
	{
		Idle = 0,
		Shifting = 1,
		ClutchRelease = 2,
		Latency = 3,
	};
	/** 自动变速箱换挡转速比例配置。 */
	struct CIRROVAENGINE_API FCirrovaTransmissionShiftSettings
	{
		/** 升挡转速占可用转速带（怠速 → 最大转速）的比例，[0.1, 1.0]。 */
		float ShiftUpRPMRatio = 0.9f;
		/** 降挡转速占升挡转速的比例上限，实际值还会被齿比步长进一步压低。 */
		float ShiftDownRPMRatio = 0.55f;
	};

	/** 自动换挡点计算结果（RPM）。 */
	struct CIRROVAENGINE_API FCirrovaTransmissionShiftPoints
	{
		/** 升挡转速（RPM）。 */
		float ChangeUpRPM = 0.0f;
		/** 降挡转速（RPM）。 */
		float ChangeDownRPM = 0.0f;
		/** 是否完成计算；false 表示原动机转速区间无效，调用方应保留现有阈值。 */
		bool bAutoCalculated = false;
	};

	/**
	 * 计算自动换挡转速点。
	 * 非有限 Max/Idle 或 MaxRPM <= 1e-4 时返回 bAutoCalculated=false；
	 * 可用转速带 <= 100 RPM 时退回安全边界（升挡=最大转速、降挡=怠速）。
	 */
	CIRROVAENGINE_API FCirrovaTransmissionShiftPoints CalculateTransmissionShiftPoints(
		const FCirrovaTransmissionShiftSettings& Settings,
		const std::vector<float>& ForwardRatios,
		const std::vector<float>& ReverseRatios,
		float MaxRPM,
		float IdleRPM
	);

	/**
	 * 扭矩曲线插值：空曲线返回 clamp(1 - SpeedRatio, 0, 1)；
	 * 曲线按 SpeedRatio 升序线性插值并做端点钳制，过滤非有限点，单点常值；
	 * 输入 SpeedRatio 非有限按 0 处理。
	 */
	CIRROVAENGINE_API float EvaluateTorqueCurve(
		const std::vector<std::pair<float, float>>& Curve,
		float SpeedRatio
	);

	/**
	 * 电动机连续扭矩形状：r = clamp(|ω| / maxOmega, 0, 1)；
	 * shape = max(0, (1 - 0.5 * (1 - 2r)^2) * clamp((1 - r) / 0.1, 0, 1))。
	 * 与容器 FMotor 使用同一公式。
	 */
	CIRROVAENGINE_API float EvaluateMotorShape(float RpmRatio);

	/**
	 * 发动机制动曲线插值（RPM 点线性插值，端点钳制，过滤非有限点，单点常值）；
	 * 空曲线或非正/非有限 RPM 返回 0。
	 */
	CIRROVAENGINE_API float EvaluateEngineBrakingCurve(
		const std::vector<std::pair<float, float>>& Curve,
		float RPM
	);

	/**
	 * 离合有效接合量：
	 * clamp01((1 - clamp01(ClutchPedal)) × clamp01(PhaseRamp) × max(ClutchStrength, 0))。
	 * PhaseRamp=1 时与旧公式完全等价；非有限输入保守清洗（踏板按 1、相位按 0、强度按 0）。
	 */
	CIRROVAENGINE_API float ComputeClutchEngagementEffective(
		float ClutchPedal,
		float PhaseRamp,
		float ClutchStrength
	);

	/**
	 * 自动升挡门控：
	 * - bUseShiftGates=false 时总是允许（保持旧行为）；
	 * - 开启时滑动轮阻止升挡（bAnyDrivenWheelSlipping=true 返回 false）；
	 * - 未打滑且 RPM 有限时需 CurrentRPM >= PreviousRPM；RPM 非有限返回 true，避免无效输入卡死换挡。
	 */
	CIRROVAENGINE_API bool EvaluateAutomaticShiftGate(
		bool bAnyDrivenWheelSlipping,
		float CurrentRPM,
		float PreviousRPM,
		bool bUseShiftGates
	);

	/** 休眠门控纯输入 POD（无 UE 依赖）。 */
	struct CIRROVAENGINE_API FCirrovaSleepInput
	{
		bool bAllowSleep = true;
		bool bNeverSleep = false;
		bool bKeepAwake = false;

		// 驾驶输入：任一非零/为真即保持唤醒。
		float Throttle = 0.0f;
		float Steering = 0.0f;
		float Brake = 0.0f;
		float Handbrake = 0.0f;
		float Clutch = 0.0f;
		float Boost = 0.0f;
		int32_t Gear = 0;
		bool bReverse = false;
		bool bShiftPulse = false;
		bool bEngineInputPending = false;

		// 原动机（发动机/电机）状态。
		bool PrimoverEnabled = false;
		float EngineOmega = 0.0f;
		float IdleOmega = 0.0f;
		/** 怠速允许带宽（rad/s）。 */
		float IdleOmegaToleranceRadPerSec = 0.0f;

		// 变速箱状态。
		ECirrovaShiftPhase ShiftPhase = ECirrovaShiftPhase::Idle;
		float ShiftTimer = 0.0f;
		float ClutchReleaseTimer = 0.0f;
		float LatencyTimer = 0.0f;
		bool bShiftPending = false;

		// 轮端/履带角速度（取所有轮 |ω| 最大值）与休眠阈值（默认 10°/s）。
		float WheelOmegaMaxRad = 0.0f;
		float WheelSleepThresholdRad = 0.174532925f;

		// 可选辅助积分状态。
		bool bLeanAssistActive = false;
		bool bStabilityAssistActive = false;
	};

	/**
	 * 休眠门控：满足以下全部条件才允许休眠（返回 true）：
	 * - bAllowSleep=true 且 bNeverSleep/bKeepAwake=false；
	 * - 无驾驶输入（含非有限输入视为活跃）、Gear=0、非倒挡、无换挡脉冲/待处理；
	 * - 原动机未启用，或转速有限且 |EngineOmega| <= |IdleOmega| + 允许带宽；
	 * - 变速箱处于 Idle 阶段且各阶段计时器归零；
	 * - |WheelOmegaMaxRad| <= WheelSleepThresholdRad（无效阈值回退 10°/s）；
	 * - 倾角/稳定性辅助无活跃积分修正。
	 */
	CIRROVAENGINE_API bool EvaluateVehicleSleepGate(const FCirrovaSleepInput& Input);

	/** 命名别名：等同于 EvaluateVehicleSleepGate。 */
	CIRROVAENGINE_API bool CanVehicleSleep(const FCirrovaSleepInput& Input);
}
