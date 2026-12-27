#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

#include <utility>
#include <vector>

namespace CirrovaEngine
{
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
	 * 非有限 Max/Idle 或 MaxRPM <= 0 时返回 bAutoCalculated=false；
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
}
