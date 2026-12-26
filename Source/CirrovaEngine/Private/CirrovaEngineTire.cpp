#include "CirrovaEngineTire.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace CirrovaEngine
{
	namespace
	{
		struct FFrictionLimits
		{
			float Longitudinal = 0.0f;
			float Lateral = 0.0f;
			float StaticLongitudinal = 0.0f;
			float StaticLateral = 0.0f;
		};

		float FiniteOrZero(const float Value)
		{
			return std::isfinite(Value) ? Value : 0.0f;
		}

		float PositiveOrZero(const float Value)
		{
			return std::isfinite(Value) && Value > 0.0f ? Value : 0.0f;
		}

		std::pair<float, float> ClipToFrictionEllipse(
			const float Longitudinal,
			const float Lateral,
			const float LongitudinalLimit,
			const float LateralLimit
		)
		{
			const float LimitX = PositiveOrZero(LongitudinalLimit);
			const float LimitY = PositiveOrZero(LateralLimit);
			if (LimitX <= 0.0f && LimitY <= 0.0f) { return {0.0f, 0.0f}; }
			if (!std::isfinite(Longitudinal) || !std::isfinite(Lateral)) { return {0.0f, 0.0f}; }
			if (LimitX <= 0.0f) { return {0.0f, std::clamp(Lateral, -LimitY, LimitY)}; }
			if (LimitY <= 0.0f) { return {std::clamp(Longitudinal, -LimitX, LimitX), 0.0f}; }

			const float NormalizedX = Longitudinal / LimitX;
			const float NormalizedY = Lateral / LimitY;
			const float Magnitude = std::hypot(NormalizedX, NormalizedY);
			if (Magnitude <= 1.0f || Magnitude == 0.0f) { return {Longitudinal, Lateral}; }
			const float Scale = 1.0f / Magnitude;
			return {Longitudinal * Scale, Lateral * Scale};
		}

		float LoadScale(const FTireModel& Model, const float Load)
		{
			const float Sensitivity = Model.LoadSensitivity;
			const float Reference = Model.ReferenceLoad;
			if (!std::isfinite(Sensitivity) || Sensitivity <= 0.0f || !std::isfinite(Reference) || Reference <= 0.0f)
			{
				return 1.0f;
			}
			const float Ratio = std::clamp(Load / Reference, 0.25f, 4.0f);
			return std::pow(Ratio, -std::fmin(Sensitivity, 1.0f));
		}

		FFrictionLimits FrictionLimits(const FTireModel& Model, const float NormalForce)
		{
			const float Load = std::fmax(FiniteOrZero(NormalForce), 0.0f);
			if (Load <= 0.0f) { return FFrictionLimits{}; }

			const float Scale = LoadScale(Model, Load);
			const float Longitudinal = PositiveOrZero(Model.FrictionCoefficient) * Load * Scale;
			const float Lateral = PositiveOrZero(Model.LateralFrictionCoefficient) * Load * Scale;
			const float StaticScale = (std::isfinite(Model.StaticFrictionScale) && Model.StaticFrictionScale > 0.0f)
				? std::fmin(Model.StaticFrictionScale, 2.0f)
				: 1.0f;

			FFrictionLimits Limits;
			Limits.Longitudinal = Longitudinal;
			Limits.Lateral = Lateral;
			Limits.StaticLongitudinal = Longitudinal * StaticScale;
			Limits.StaticLateral = Lateral * StaticScale;
			return Limits;
		}

		float RollingForce(const FTireModel& Model, const float GroundSpeed, const float NormalForce, const float MaxForce)
		{
			const float Coefficient = Model.RollingResistance;
			const float Load = std::fmax(FiniteOrZero(NormalForce), 0.0f);
			if (!std::isfinite(Coefficient) || Coefficient <= 0.0f || Load <= 0.0f) { return 0.0f; }
			if (std::fabs(GroundSpeed) <= std::numeric_limits<float>::epsilon() || MaxForce <= 0.0f) { return 0.0f; }

			const float Magnitude = std::fmin(Coefficient * Load, MaxForce);
			if (!std::isfinite(Magnitude) || Magnitude <= 0.0f) { return 0.0f; }
			const float Direction = GroundSpeed > 0.0f ? 1.0f : -1.0f;
			return -Magnitude * Direction;
		}
	}

	FTireForces FTireModel::ImpulseForces(
		const FWheelMotion Motion,
		const float SlipAngle,
		const float LateralSpeed,
		const float NormalForce,
		const float DeltaTime
	) const
	{
		const FFrictionLimits Limits = FrictionLimits(*this, NormalForce);
		const bool bValid = std::isfinite(DeltaTime) && DeltaTime > 0.0f
			&& std::isfinite(Motion.Radius) && Motion.Radius > 0.0f
			&& std::isfinite(Motion.Inertia) && Motion.Inertia > 0.0f
			&& std::isfinite(Motion.AngularVelocity)
			&& std::isfinite(Motion.GroundSpeed)
			&& std::isfinite(SlipAngle);
		if (!bValid || (Limits.Longitudinal <= 0.0f && Limits.Lateral <= 0.0f))
		{
			return FTireForces{};
		}

		const float SlipSpeed = Motion.AngularVelocity * Motion.Radius - Motion.GroundSpeed;
		if (!std::isfinite(SlipSpeed)) { return FTireForces{}; }
		const float Impulse = Motion.Inertia * SlipSpeed / (Motion.Radius * Motion.Radius);
		const float Longitudinal = Limits.Longitudinal > 0.0f
			? std::clamp(Impulse / DeltaTime, -Limits.Longitudinal, Limits.Longitudinal)
			: 0.0f;

		const float LateralSlip = FiniteOrZero(-LateralStiffness * SlipAngle);
		const float ClampedLateralSpeed = FiniteOrZero(LateralSpeed);
		const float SpeedRatio = std::fmin(std::fabs(Motion.GroundSpeed) / LowSpeedReference, 1.0f);
		const float LowSpeedWeight = (1.0f - SpeedRatio) * (1.0f - SpeedRatio);
		const float LateralDamping = LateralStiffness / LowSpeedReference;
		const float Lateral = FiniteOrZero(
			LateralSlip - LateralDamping * ClampedLateralSpeed * LowSpeedWeight);

		const auto [ClippedLongitudinal, ClippedLateral] = ClipToFrictionEllipse(
			Longitudinal, Lateral, Limits.Longitudinal, Limits.Lateral);
		const float Rolling = RollingForce(*this, Motion.GroundSpeed, NormalForce, Limits.Longitudinal);

		FTireForces Result;
		Result.Longitudinal = ClippedLongitudinal + Rolling;
		Result.Lateral = ClippedLateral;
		Result.WheelTorque = -ClippedLongitudinal * Motion.Radius;
		return Result;
	}

	FTireConstraint FTireModel::ConstraintForces(
		const float GroundSpeed,
		const float SlipAngle,
		const float LateralSpeed,
		const float NormalForce
	) const
	{
		const FFrictionLimits Limits = FrictionLimits(*this, NormalForce);
		if (!std::isfinite(GroundSpeed) || !std::isfinite(SlipAngle)
			|| (Limits.Longitudinal <= 0.0f && Limits.Lateral <= 0.0f))
		{
			return FTireConstraint{};
		}

		const float LateralSlip = FiniteOrZero(-LateralStiffness * SlipAngle);
		const float ClampedLateralSpeed = FiniteOrZero(LateralSpeed);
		const float SpeedRatio = std::fmin(std::fabs(GroundSpeed) / LowSpeedReference, 1.0f);
		const float LowSpeedWeight = (1.0f - SpeedRatio) * (1.0f - SpeedRatio);
		const float LateralDamping = LateralStiffness / LowSpeedReference;
		const float Lateral = FiniteOrZero(
			LateralSlip - LateralDamping * ClampedLateralSpeed * LowSpeedWeight);
		const float ClippedLateral = Limits.Lateral > 0.0f
			? std::clamp(Lateral, -Limits.Lateral, Limits.Lateral)
			: 0.0f;

		FTireConstraint Constraint;
		Constraint.LongitudinalLimit = Limits.Longitudinal;
		Constraint.LateralLimit = Limits.Lateral;
		Constraint.StaticLongitudinalLimit = Limits.StaticLongitudinal;
		Constraint.StaticLateralLimit = Limits.StaticLateral;
		Constraint.LateralForce = ClippedLateral;
		Constraint.RollingForce = RollingForce(*this, GroundSpeed, NormalForce, Limits.Longitudinal);
		return Constraint;
	}
}
