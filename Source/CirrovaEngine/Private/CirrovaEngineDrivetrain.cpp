#include "CirrovaEngineDrivetrain.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace CirrovaEngine
{
	namespace
	{
		/** 可用转速带下限（RPM）；低于/等于该值时退回安全边界。 */
		constexpr float MinUsableRPMBand = 100.0f;

		/** 升挡转速比例下限：避免升挡点贴近怠速导致换挡点重叠。 */
		constexpr float MinShiftUpRPMRatio = 0.1f;

		/** 降挡后转速相对升挡点的安全余量（降挡后转速不高于升挡点的 90%）。 */
		constexpr float DownshiftSafetyFactor = 0.9f;

		/** 升/降挡点之间的最小间隔比例（相对可用转速带）。 */
		constexpr float MinShiftHysteresisRatio = 0.05f;

		/** 有效齿比最小幅值与 RPM 区间有效判定阈值（与基线 KINDA_SMALL_NUMBER 一致）。 */
		constexpr float SmallValue = 1e-4f;

		float CalculateMaxGearStep(const std::vector<float>& Ratios)
		{
			float MaxStep = 1.0f;
			float PreviousMagnitude = 0.0f;
			for (const float Ratio : Ratios)
			{
				const float Magnitude = std::fabs(Ratio);
				if (!std::isfinite(Magnitude) || Magnitude <= SmallValue) { continue; }
				// 仅当当前挡位齿比幅值小于上一挡位（升挡方向递减）时统计步长；乱序按相邻有效对处理。
				if (PreviousMagnitude > SmallValue && Magnitude < PreviousMagnitude)
				{
					const float Step = PreviousMagnitude / Magnitude;
					if (std::isfinite(Step) && Step > MaxStep) { MaxStep = Step; }
				}
				PreviousMagnitude = Magnitude;
			}
			return MaxStep;
		}

		std::vector<std::pair<float, float>> SanitizeCurve(const std::vector<std::pair<float, float>>& Curve)
		{
			std::vector<std::pair<float, float>> Points;
			Points.reserve(Curve.size());
			for (const std::pair<float, float>& Point : Curve)
			{
				if (!std::isfinite(Point.first) || !std::isfinite(Point.second)) { continue; }
				Points.push_back(Point);
			}
			std::stable_sort(Points.begin(), Points.end(), [](const std::pair<float, float>& Left, const std::pair<float, float>& Right)
			{
				return Left.first < Right.first;
			});
			return Points;
		}
	}

	FCirrovaTransmissionShiftPoints CalculateTransmissionShiftPoints(
		const FCirrovaTransmissionShiftSettings& Settings,
		const std::vector<float>& ForwardRatios,
		const std::vector<float>& ReverseRatios,
		const float MaxRPM,
		const float IdleRPM
	)
	{
		FCirrovaTransmissionShiftPoints Points;

		// 1) 原动机转速区间不可信时返回失败，由调用方保留现有阈值。
		if (!std::isfinite(MaxRPM) || !std::isfinite(IdleRPM) || MaxRPM <= 0.0f) { return Points; }

		// 2) 归一化转速区间；怠速钳制在最大转速内。
		const float ClampedMaxRPM = std::fmax(MaxRPM, 0.0f);
		const float ClampedIdleRPM = std::clamp(IdleRPM, 0.0f, ClampedMaxRPM);
		const float UsableBand = ClampedMaxRPM - ClampedIdleRPM;

		// 3) 区间不足以划分有意义的手感时，仍按实际转速范围给出安全边界。
		if (UsableBand <= MinUsableRPMBand)
		{
			Points.ChangeUpRPM = ClampedMaxRPM;
			Points.ChangeDownRPM = ClampedIdleRPM;
			Points.bAutoCalculated = ClampedMaxRPM > SmallValue;
			return Points;
		}

		// 4) 升挡点位于可用转速带上部；非有限设置按 1.0 处理（与基线一致）。
		const float RequestedUpRatio = std::isfinite(Settings.ShiftUpRPMRatio) ? Settings.ShiftUpRPMRatio : 1.0f;
		const float UpRatio = std::clamp(RequestedUpRatio, MinShiftUpRPMRatio, 1.0f);
		const float UpRPM = ClampedIdleRPM + (ClampedMaxRPM - ClampedIdleRPM) * UpRatio;

		// 5) 最大齿比步长决定降挡比例上限，前进/倒挡共用较大步长。
		const float MaxGearStep = std::fmax(
			CalculateMaxGearStep(ForwardRatios),
			CalculateMaxGearStep(ReverseRatios)
		);
		const float RatioBound = MaxGearStep > 1.0f ? DownshiftSafetyFactor / MaxGearStep : 1.0f;
		const float RequestedDownRatio = std::isfinite(Settings.ShiftDownRPMRatio) ? Settings.ShiftDownRPMRatio : 1.0f;
		const float DownRatio = std::clamp(std::fmin(RequestedDownRatio, RatioBound), 0.0f, 1.0f);

		// 6) 保证升降挡点间存在可辨识迟滞，且降挡点不低于怠速。
		const float MinHysteresis = std::fmax(UsableBand * MinShiftHysteresisRatio, 1.0f);
		const float DownRPMUpperBound = std::fmax(UpRPM - MinHysteresis, ClampedIdleRPM);
		const float DownRPM = std::clamp(UpRPM * DownRatio, ClampedIdleRPM, DownRPMUpperBound);

		// 7) 结果有限性防护。
		if (!std::isfinite(UpRPM) || !std::isfinite(DownRPM)) { return FCirrovaTransmissionShiftPoints{}; }

		Points.ChangeUpRPM = UpRPM;
		Points.ChangeDownRPM = DownRPM;
		Points.bAutoCalculated = true;
		return Points;
	}

	float EvaluateTorqueCurve(
		const std::vector<std::pair<float, float>>& Curve,
		const float SpeedRatio
	)
	{
		const float Ratio = std::isfinite(SpeedRatio) ? SpeedRatio : 0.0f;
		const std::vector<std::pair<float, float>> Points = SanitizeCurve(Curve);
		if (Points.empty()) { return std::clamp(1.0f - Ratio, 0.0f, 1.0f); }
		if (Points.size() == 1) { return Points[0].second; }

		const float Epsilon = std::numeric_limits<float>::epsilon();
		std::pair<float, float> Previous = Points[0];
		for (size_t Index = 1; Index < Points.size(); ++Index)
		{
			const std::pair<float, float>& Point = Points[Index];
			if (Ratio <= Point.first)
			{
				const float Width = Point.first - Previous.first;
				if (Width <= Epsilon) { return Point.second; }
				const float T = std::clamp((Ratio - Previous.first) / Width, 0.0f, 1.0f);
				const float Value = Previous.second + (Point.second - Previous.second) * T;
				return std::isfinite(Value) ? Value : Previous.second;
			}
			Previous = Point;
		}
		return Points.back().second;
	}

	float EvaluateMotorShape(const float RpmRatio)
	{
		const float Ratio = std::isfinite(RpmRatio) ? std::clamp(RpmRatio, 0.0f, 1.0f) : 0.0f;
		const float Delta = 1.0f - 2.0f * Ratio;
		const float Peak = 1.0f - 0.5f * Delta * Delta;
		const float Taper = std::clamp((1.0f - Ratio) / 0.1f, 0.0f, 1.0f);
		const float Shape = Peak * Taper;
		return (std::isfinite(Shape) && Shape > 0.0f) ? Shape : 0.0f;
	}

	float EvaluateEngineBrakingCurve(
		const std::vector<std::pair<float, float>>& Curve,
		const float RPM
	)
	{
		if (!std::isfinite(RPM) || RPM <= 0.0f) { return 0.0f; }
		const std::vector<std::pair<float, float>> Points = SanitizeCurve(Curve);
		if (Points.empty()) { return 0.0f; }
		if (RPM <= Points.front().first) { return Points.front().second; }

		const float Epsilon = std::numeric_limits<float>::epsilon();
		for (size_t Index = 1; Index < Points.size(); ++Index)
		{
			const std::pair<float, float>& Point = Points[Index];
			if (RPM > Point.first) { continue; }
			const float Span = Point.first - Points[Index - 1].first;
			const float Alpha = Span > Epsilon ? (RPM - Points[Index - 1].first) / Span : 1.0f;
			const float Value = Points[Index - 1].second + (Point.second - Points[Index - 1].second) * Alpha;
			return std::isfinite(Value) ? Value : 0.0f;
		}
		return Points.back().second;
	}
}
