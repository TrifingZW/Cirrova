#include "CirrovaEngineSteering.h"

#include <algorithm>
#include <cmath>

namespace CirrovaEngine
{
	namespace
	{
		constexpr float SteeringPi = 3.14159265358979323846f;
		constexpr float SteeringDegToRad = SteeringPi / 180.0f;
		constexpr float SmallEpsilon = 1.0e-6f;
		constexpr float DefaultAngleRatio = 0.7f;

		/** 曲线是否已全为有限点且按车速非递减（此时无需过滤/排序拷贝）。 */
		bool SteeringSpeedCurveIsNormalized(const std::vector<FCirrovaSpeedSteeringPoint>& Curve)
		{
			for (size_t Index = 0; Index < Curve.size(); ++Index)
			{
				const FCirrovaSpeedSteeringPoint& Point = Curve[Index];
				if (!std::isfinite(Point.SpeedKmh) || !std::isfinite(Point.Scale)) { return false; }
				if (Index > 0 && Point.SpeedKmh < Curve[Index - 1].SpeedKmh) { return false; }
			}
			return true;
		}
	}

	float EvaluateSpeedSteeringCurve(
		const std::vector<FCirrovaSpeedSteeringPoint>& Curve,
		const float SpeedKmh
	)
	{
		if (Curve.empty() || !std::isfinite(SpeedKmh)) { return 1.0f; }

		std::vector<FCirrovaSpeedSteeringPoint> Sanitized;
		const std::vector<FCirrovaSpeedSteeringPoint>* Source = &Curve;
		if (!SteeringSpeedCurveIsNormalized(Curve))
		{
			// 对未校验的非有限/乱序输入过滤无效点并按车速稳定排序后采样。
			Sanitized.reserve(Curve.size());
			for (const FCirrovaSpeedSteeringPoint& Point : Curve)
			{
				if (!std::isfinite(Point.SpeedKmh) || !std::isfinite(Point.Scale)) { continue; }
				Sanitized.push_back(Point);
			}
			std::stable_sort(
				Sanitized.begin(),
				Sanitized.end(),
				[](const FCirrovaSpeedSteeringPoint& A, const FCirrovaSpeedSteeringPoint& B)
				{
					return A.SpeedKmh < B.SpeedKmh;
				}
			);
			Source = &Sanitized;
		}
		const std::vector<FCirrovaSpeedSteeringPoint>& Valid = *Source;
		if (Valid.empty()) { return 1.0f; }

		float Scale = 1.0f;
		if (SpeedKmh <= Valid.front().SpeedKmh)
		{
			Scale = Valid.front().Scale;
		}
		else if (SpeedKmh >= Valid.back().SpeedKmh)
		{
			Scale = Valid.back().Scale;
		}
		else
		{
			for (size_t Index = 1; Index < Valid.size(); ++Index)
			{
				if (SpeedKmh > Valid[Index].SpeedKmh) { continue; }
				const float Span = Valid[Index].SpeedKmh - Valid[Index - 1].SpeedKmh;
				if (!(Span > 0.0f))
				{
					Scale = Valid[Index].Scale;
					break;
				}
				const float Alpha = (SpeedKmh - Valid[Index - 1].SpeedKmh) / Span;
				if (!std::isfinite(Alpha))
				{
					Scale = Valid[Index].Scale;
					break;
				}
				Scale = Valid[Index - 1].Scale
					+ (Valid[Index].Scale - Valid[Index - 1].Scale) * Alpha;
				break;
			}
		}
		if (!std::isfinite(Scale)) { return 1.0f; }
		return std::clamp(Scale, 0.0f, 2.0f);
	}

	float ComputeWheelSteeringTargetRad(const FCirrovaSteeringGeometryInput& Input)
	{
		const float MaxWheel = (std::isfinite(Input.MaxWheelAngleRad) && Input.MaxWheelAngleRad > 0.0f)
			? Input.MaxWheelAngleRad
			: 0.0f;
		if (MaxWheel <= 0.0f || !std::isfinite(Input.ReferenceAngleRad)) { return 0.0f; }

		const float Reference = Input.ReferenceAngleRad;
		const float SingleAngle = std::clamp(Reference, -MaxWheel, MaxWheel);

		switch (Input.Type)
		{
		case ECirrovaSteeringType::SingleAngle:
			return SingleAngle;

		case ECirrovaSteeringType::AngleRatio:
		{
			const float Ratio = std::isfinite(Input.AngleRatio)
				? std::clamp(Input.AngleRatio, 0.01f, 1.0f)
				: DefaultAngleRatio;
			const float MountY = std::isfinite(Input.WheelMountYCm) ? Input.WheelMountYCm : 0.0f;
			const bool bInner = (Reference * MountY) > 0.0f;
			if (!bInner) { return SingleAngle; }
			const float InnerTarget = Reference / Ratio;
			if (!std::isfinite(InnerTarget))
			{
				return Reference > 0.0f ? MaxWheel : -MaxWheel;
			}
			return std::clamp(InnerTarget, -MaxWheel, MaxWheel);
		}

		case ECirrovaSteeringType::Ackermann:
		{
			const float WheelBase = Input.WheelBaseCm;
			const float MountY = Input.WheelMountYCm;
			const float MountX = Input.WheelMountXCm;
			const float RearX = Input.RearAxleXCm;
			if (!std::isfinite(WheelBase) || WheelBase <= SmallEpsilon
				|| !std::isfinite(MountY) || !std::isfinite(MountX) || !std::isfinite(RearX))
			{
				return SingleAngle;
			}
			if (std::fabs(Reference) <= SmallEpsilon) { return SingleAngle; }
			const float TanReference = std::tan(Reference);
			if (!std::isfinite(TanReference)) { return SingleAngle; }
			const float AbsTan = std::fabs(TanReference);
			if (!std::isfinite(AbsTan) || AbsTan <= SmallEpsilon) { return SingleAngle; }

			const float AbsR = WheelBase / AbsTan;
			if (!std::isfinite(AbsR)) { return SingleAngle; }
			const float Sign = Reference > 0.0f ? 1.0f : -1.0f;
			const float Denom = AbsR - Sign * MountY;
			if (!std::isfinite(Denom) || Denom <= SmallEpsilon) { return SingleAngle; }
			const float Longitudinal = MountX - RearX;
			if (!std::isfinite(Longitudinal)) { return SingleAngle; }
			const float Angle = Sign * std::atan(Longitudinal / Denom);
			if (!std::isfinite(Angle)) { return SingleAngle; }
			return std::clamp(Angle, -MaxWheel, MaxWheel);
		}

		default:
			return SingleAngle;
		}
	}

	float ComputeReferenceSteeringRad(
		const float SteeringInput,
		const float MaxSteeringAngleRad,
		const float SpeedKmh,
		const std::vector<FCirrovaSpeedSteeringPoint>& Curve
	)
	{
		if (!std::isfinite(SteeringInput)
			|| !std::isfinite(MaxSteeringAngleRad)
			|| MaxSteeringAngleRad <= 0.0f)
		{
			return 0.0f;
		}
		const float Input = std::clamp(SteeringInput, -1.0f, 1.0f);
		const float Scale = EvaluateSpeedSteeringCurve(Curve, SpeedKmh);
		const float Reference = -Input * MaxSteeringAngleRad * Scale;
		return std::isfinite(Reference) ? Reference : 0.0f;
	}

	float StepSteeringAngleRad(
		const float Current,
		const float Target,
		const float RiseRateRadPerSec,
		const float FallRateRadPerSec,
		const float SelfAligningGainDegPerNs,
		const float LastLateralForceN,
		const float DeltaTime,
		const float MaxWheelAngleRad
	)
	{
		float Angle = std::isfinite(Current) ? Current : 0.0f;
		if (!std::isfinite(DeltaTime) || DeltaTime <= 0.0f) { return Angle; }

		const float TargetAngle = std::isfinite(Target) ? Target : 0.0f;
		const float MaxWheel = (std::isfinite(MaxWheelAngleRad) && MaxWheelAngleRad > 0.0f)
			? MaxWheelAngleRad
			: 0.0f;

		// 回正：按上一步侧向力削减当前转向角幅值，不跨零。
		if (std::isfinite(SelfAligningGainDegPerNs) && SelfAligningGainDegPerNs > 0.0f
			&& std::isfinite(LastLateralForceN))
		{
			const float DeltaDeg = SelfAligningGainDegPerNs * std::fabs(LastLateralForceN) * DeltaTime;
			const float DeltaRad = DeltaDeg * SteeringDegToRad;
			if (std::isfinite(DeltaRad))
			{
				const float Magnitude = std::fabs(Angle);
				const float Reduction = std::fmin(Magnitude, DeltaRad);
				if (Angle > 0.0f) { Angle -= Reduction; }
				else if (Angle < 0.0f) { Angle += Reduction; }
			}
			else if (std::isinf(DeltaRad))
			{
				Angle = 0.0f;
			}
		}

		const bool bBuilding = std::fabs(TargetAngle) > std::fabs(Angle);
		const float ActiveRate = bBuilding ? RiseRateRadPerSec : FallRateRadPerSec;
		if (!std::isfinite(ActiveRate) || ActiveRate <= 0.0f)
		{
			Angle = TargetAngle;
		}
		else
		{
			const float Delta = TargetAngle - Angle;
			if (!std::isfinite(Delta))
			{
				Angle = TargetAngle;
			}
			else
			{
				const float MaxStep = ActiveRate * DeltaTime;
				if (std::isfinite(MaxStep))
				{
					Angle += std::clamp(Delta, -MaxStep, MaxStep);
				}
				else
				{
					Angle += Delta;
				}
				if (!std::isfinite(Angle)) { Angle = TargetAngle; }
			}
		}

		if (!std::isfinite(Angle)) { Angle = 0.0f; }
		return std::clamp(Angle, -MaxWheel, MaxWheel);
	}
}
