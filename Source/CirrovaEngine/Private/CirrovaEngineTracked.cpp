#include "CirrovaEngineTracked.h"

#include <algorithm>
#include <cmath>

namespace CirrovaEngine
{
	namespace
	{
		/** 履带最大角速度换算的分母最小幅值。 */
		constexpr double TrackedMinDenominator = 1.0e-12;
		/** 履带最大轮速门控的相对数值余量。 */
		constexpr double TrackedMaxOmegaGateMargin = 1.001;
		/** 原地转向判定阈值：满转向、油门非零、无制动。 */
		constexpr double TrackedPivotFullSteer = 0.999;
		constexpr double TrackedPivotInputThreshold = 1.0e-4;
		/** 门控无效时回退的原地转向车速阈值（m/s）与内轮默认比例。 */
		constexpr double TrackedDefaultPivotSpeedThresholdMps = 1.0;
		constexpr double TrackedDefaultPivotRatio = -1.0;

		double TrackedClamp01(const float Value, const double Fallback)
		{
			if (!std::isfinite(Value)) { return Fallback; }
			return std::clamp(static_cast<double>(Value), 0.0, 1.0);
		}
	}

	float ComputeTrackWheelOmega(
		const float TrackOmega,
		const float DrivenRadiusM,
		const float WheelRadiusM
	)
	{
		if (!std::isfinite(TrackOmega) || !std::isfinite(DrivenRadiusM) || !std::isfinite(WheelRadiusM))
		{
			return 0.0f;
		}
		if (DrivenRadiusM <= 0.0f || WheelRadiusM <= 0.0f)
		{
			return 0.0f;
		}
		const double Result = static_cast<double>(TrackOmega)
			 * static_cast<double>(DrivenRadiusM)
			/ static_cast<double>(WheelRadiusM);
		if (!std::isfinite(Result)) { return 0.0f; }
		const float Out = static_cast<float>(Result);
		return std::isfinite(Out) ? Out : 0.0f;
	}

	float ComputeTrackedEngineOmega(
		const float FastestTrackOmega,
		const float GearRatio,
		const float DifferentialRatio
	)
	{
		if (!std::isfinite(FastestTrackOmega) || !std::isfinite(GearRatio)
			|| !std::isfinite(DifferentialRatio))
		{
			return 0.0f;
		}
		const double Result = static_cast<double>(FastestTrackOmega)
		 * static_cast<double>(GearRatio)
		 * static_cast<double>(DifferentialRatio);
		if (!std::isfinite(Result)) { return 0.0f; }
		const float Out = static_cast<float>(Result);
		return std::isfinite(Out) ? Out : 0.0f;
	}

	float ComputeTrackEquivalentTorqueScale(
		const float GearRatio,
		const float DifferentialRatio,
		const float SideRatio
	)
	{
		if (!std::isfinite(GearRatio) || !std::isfinite(DifferentialRatio) || !std::isfinite(SideRatio))
		{
			return 0.0f;
		}
		const double Result = static_cast<double>(GearRatio)
		 * static_cast<double>(DifferentialRatio)
		 * static_cast<double>(SideRatio);
		if (!std::isfinite(Result)) { return 0.0f; }
		const float Out = static_cast<float>(Result);
		return std::isfinite(Out) ? Out : 0.0f;
	}

	float ComputeTrackTorqueScale(
		const float GearRatio,
		const float DifferentialRatio,
		const float SideRatio
	)
	{
		return ComputeTrackEquivalentTorqueScale(GearRatio, DifferentialRatio, SideRatio);
	}

	float ComputeTrackTorque(
		const float TransmissionTorqueNm,
		const float DifferentialRatio,
		const float SideRatio
	)
	{
		if (!std::isfinite(TransmissionTorqueNm) || !std::isfinite(DifferentialRatio)
			|| !std::isfinite(SideRatio))
		{
			return 0.0f;
		}
		const double Result = static_cast<double>(TransmissionTorqueNm)
		 * static_cast<double>(DifferentialRatio)
		 * static_cast<double>(SideRatio);
		if (!std::isfinite(Result)) { return 0.0f; }
		const float Out = static_cast<float>(Result);
		return std::isfinite(Out) ? Out : 0.0f;
	}

	float ComputeTrackMaxOmega(
		const float EngineOmega,
		const float GearRatio,
		const float DifferentialRatio,
		const float SideRatio
	)
	{
		if (!std::isfinite(EngineOmega) || !std::isfinite(GearRatio)
			|| !std::isfinite(DifferentialRatio) || !std::isfinite(SideRatio))
		{
			return 0.0f;
		}
		const double Denominator = static_cast<double>(GearRatio)
		 * static_cast<double>(DifferentialRatio)
		 * static_cast<double>(SideRatio);
		if (!std::isfinite(Denominator) || std::fabs(Denominator) <= TrackedMinDenominator)
		{
			return 0.0f;
		}
		const double Result = static_cast<double>(EngineOmega) / Denominator;
		if (!std::isfinite(Result)) { return 0.0f; }
		const float Out = static_cast<float>(Result);
		return std::isfinite(Out) ? Out : 0.0f;
	}

	bool PassesTrackMaxOmegaGate(const float TrackOmega, const float TrackMaxOmega)
	{
		if (!std::isfinite(TrackOmega) || !std::isfinite(TrackMaxOmega))
		{
			return false;
		}
		const double Omega = static_cast<double>(TrackOmega);
		const double MaxOmega = static_cast<double>(TrackMaxOmega);
		// 反向：发动机可向履带施加推动扭矩。
		if (Omega * MaxOmega < 0.0) { return true; }
		// 同向：保留相对数值余量与 Jolt 对齐。
		return std::fabs(Omega) < std::fabs(MaxOmega) * TrackedMaxOmegaGateMargin;
	}

	bool PassesTorqueMaxOmegaGate(const float TrackOmega, const float TrackMaxOmega)
	{
		return PassesTrackMaxOmegaGate(TrackOmega, TrackMaxOmega);
	}

	void ComputeDefaultTrackRatios(
		const float Steering,
		const float Throttle,
		const float Brake,
		const float ForwardSpeedMps,
		const bool bEnablePivot,
		const float PivotSpeedThresholdMps,
		const float PivotRatio,
		float& OutLeft,
		float& OutRight
	)
	{
		const double SafeSteering = std::isfinite(Steering)
			? std::clamp(static_cast<double>(Steering), -1.0, 1.0)
			: 0.0;
		const double SafeThrottle = std::isfinite(Throttle)
			? static_cast<double>(Throttle)
			: 0.0;
		const double SafeBrake = TrackedClamp01(Brake, 1.0);
		const double SafeSpeed = std::isfinite(ForwardSpeedMps)
			? static_cast<double>(ForwardSpeedMps)
			: 0.0;

		double Left = std::clamp(1.0 - SafeSteering, -1.0, 1.0);
		double Right = std::clamp(1.0 + SafeSteering, -1.0, 1.0);

		if (bEnablePivot)
		{
			const double Threshold = (std::isfinite(PivotSpeedThresholdMps)
				&& PivotSpeedThresholdMps >= 0.0f)
				? static_cast<double>(PivotSpeedThresholdMps)
				: TrackedDefaultPivotSpeedThresholdMps;
			const double PivotInner = std::isfinite(PivotRatio)
				? std::clamp(static_cast<double>(PivotRatio), -1.0, 1.0)
				: TrackedDefaultPivotRatio;
			const bool bLowSpeed = std::fabs(SafeSpeed) < Threshold;
			const bool bNoBrake = SafeBrake <= TrackedPivotInputThreshold;
			const bool bFullSteer = std::fabs(SafeSteering) >= TrackedPivotFullSteer;
			const bool bThrottleActive = std::fabs(SafeThrottle) > TrackedPivotInputThreshold;
			if (bLowSpeed && bNoBrake && bFullSteer && bThrottleActive)
			{
				if (SafeSteering > 0.0)
				{
					// 正转向为左转：左履带为内侧。
					Left = PivotInner;
					Right = 1.0;
				}
				else if (SafeSteering < 0.0)
				{
					Left = 1.0;
					Right = PivotInner;
				}
			}
		}

		OutLeft = std::isfinite(Left)
			? static_cast<float>(std::clamp(Left, -1.0, 1.0))
			: 0.0f;
		OutRight = std::isfinite(Right)
			? static_cast<float>(std::clamp(Right, -1.0, 1.0))
			: 0.0f;
	}
}
