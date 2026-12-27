#include "CirrovaEngineTire.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace CirrovaEngine
{
	namespace
	{
		constexpr float TirePi = 3.14159265358979323846f;
		constexpr float TireDegToRad = TirePi / 180.0f;
		constexpr float TireRadToDeg = 180.0f / TirePi;

		struct FFrictionLimits
		{
			float Longitudinal = 0.0f;
			float Lateral = 0.0f;
			float StaticLongitudinal = 0.0f;
			float StaticLateral = 0.0f;
		};

		struct FEllipseClipResult
		{
			float Longitudinal = 0.0f;
			float Lateral = 0.0f;
			bool bClipped = false;
		};

		float FiniteOrZero(const float Value)
		{
			return std::isfinite(Value) ? Value : 0.0f;
		}

		float PositiveOrZero(const float Value)
		{
			return std::isfinite(Value) && Value > 0.0f ? Value : 0.0f;
		}

		/** SlipModifier 钳制 [0,1]；非有限值按 1（不衰减）处理以保持旧行为。 */
		float ClampedSlipModifier(const float Modifier)
		{
			if (!std::isfinite(Modifier)) { return 1.0f; }
			return std::clamp(Modifier, 0.0f, 1.0f);
		}

		FEllipseClipResult ClipToFrictionEllipse(
			const float Longitudinal,
			const float Lateral,
			const float LongitudinalLimit,
			const float LateralLimit
		)
		{
			FEllipseClipResult Result;
			const float LimitX = PositiveOrZero(LongitudinalLimit);
			const float LimitY = PositiveOrZero(LateralLimit);
			if (LimitX <= 0.0f && LimitY <= 0.0f) { return Result; }
			if (!std::isfinite(Longitudinal) || !std::isfinite(Lateral)) { return Result; }
			if (LimitX <= 0.0f)
			{
				Result.Lateral = std::clamp(Lateral, -LimitY, LimitY);
				Result.bClipped = std::fabs(Lateral) > LimitY;
				return Result;
			}
			if (LimitY <= 0.0f)
			{
				Result.Longitudinal = std::clamp(Longitudinal, -LimitX, LimitX);
				Result.bClipped = std::fabs(Longitudinal) > LimitX;
				return Result;
			}

			const float NormalizedX = Longitudinal / LimitX;
			const float NormalizedY = Lateral / LimitY;
			const float Magnitude = std::hypot(NormalizedX, NormalizedY);
			if (Magnitude <= 1.0f || Magnitude == 0.0f)
			{
				Result.Longitudinal = Longitudinal;
				Result.Lateral = Lateral;
				return Result;
			}
			const float Scale = 1.0f / Magnitude;
			Result.Longitudinal = Longitudinal * Scale;
			Result.Lateral = Lateral * Scale;
			Result.bClipped = true;
			return Result;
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

		/**
		 * 侧向滑移曲线按角度分段线性采样（deg），范围外钳制端点。
		 * 配置阶段由 ValidateSlipGraph 保证严格升序与有限值；此处仍逐点清洗，
		 * 遇到非有限或非递增残留时退化到当前点力值，保证输出有限。
		 */
		float SampleLateralSlipGraph(
			const std::vector<FCirrovaSlipPoint>& Graph,
			const float AngleDeg
		)
		{
			if (Graph.empty() || !std::isfinite(AngleDeg)) { return 0.0f; }

			auto SanitizedAngle = [&Graph](const size_t Index)
			{
				return FiniteOrZero(Graph[Index].AngleDeg);
			};
			auto SanitizedForce = [&Graph](const size_t Index)
			{
				return FiniteOrZero(Graph[Index].ForceN);
			};

			const float FirstAngle = SanitizedAngle(0);
			if (AngleDeg <= FirstAngle) { return SanitizedForce(0); }

			const size_t LastIndex = Graph.size() - 1;
			const float LastAngle = SanitizedAngle(LastIndex);
			if (AngleDeg >= LastAngle) { return SanitizedForce(LastIndex); }

			for (size_t Index = 1; Index < Graph.size(); ++Index)
			{
				const float NextAngle = SanitizedAngle(Index);
				if (AngleDeg > NextAngle) { continue; }
				const float PreviousAngle = SanitizedAngle(Index - 1);
				const float PreviousForce = SanitizedForce(Index - 1);
				const float NextForce = SanitizedForce(Index);
				const float Span = NextAngle - PreviousAngle;
				if (!std::isfinite(Span) || Span <= 0.0f) { return NextForce; }
				const float Alpha = (AngleDeg - PreviousAngle) / Span;
				if (!std::isfinite(Alpha)) { return NextForce; }
				return FiniteOrZero(PreviousForce + (NextForce - PreviousForce) * Alpha);
			}
			return SanitizedForce(LastIndex);
		}

		/**
		 * 侧向目标力（N）：正侧偏角产生负向恢复力。
		 * 先按 SlipAngleLimitDeg 限幅侧偏角；曲线非空时采样曲线并乘倍率（曲线数据自带符号），
		 * 否则使用 -LateralStiffness * slipAngle；最后叠加现有低速侧向阻尼项。
		 */
		float ComputeLateralTarget(
			const FTireModel& Model,
			const float SlipAngle,
			const float LateralSpeed,
			const float GroundSpeed
		)
		{
			float ClampedSlipAngle = FiniteOrZero(SlipAngle);
			const float LimitDeg = Model.SlipAngleLimitDeg;
			if (std::isfinite(LimitDeg) && LimitDeg > 0.0f)
			{
				const float LimitRad = LimitDeg * TireDegToRad;
				if (std::isfinite(LimitRad))
				{
					ClampedSlipAngle = std::clamp(ClampedSlipAngle, -LimitRad, LimitRad);
				}
			}

			float LateralSlip = 0.0f;
			if (!Model.LateralSlipGraph.empty())
			{
				const float CurveForce = SampleLateralSlipGraph(
					Model.LateralSlipGraph,
					ClampedSlipAngle * TireRadToDeg
				);
				const float Multiplier = std::isfinite(Model.LateralSlipGraphMultiplier)
					? std::fmax(Model.LateralSlipGraphMultiplier, 0.0f)
					: 1.0f;
				LateralSlip = FiniteOrZero(CurveForce * Multiplier);
			}
			else
			{
				LateralSlip = FiniteOrZero(-Model.LateralStiffness * ClampedSlipAngle);
			}

			const float ClampedLateralSpeed = FiniteOrZero(LateralSpeed);
			const float EffectiveGroundSpeed = FiniteOrZero(GroundSpeed);
			const float SpeedRatio = std::fmin(
				std::fabs(EffectiveGroundSpeed) / LowSpeedReference,
				1.0f
			);
			const float LowSpeedWeight = (1.0f - SpeedRatio) * (1.0f - SpeedRatio);
			const float LateralDamping = FiniteOrZero(Model.LateralStiffness) / LowSpeedReference;
			return FiniteOrZero(
				LateralSlip - LateralDamping * ClampedLateralSpeed * LowSpeedWeight);
		}
	}

	bool ValidateSlipGraph(const std::vector<FCirrovaSlipPoint>& Graph, std::string* OutError)
	{
		for (size_t Index = 0; Index < Graph.size(); ++Index)
		{
			const FCirrovaSlipPoint& Point = Graph[Index];
			if (!std::isfinite(Point.AngleDeg) || !std::isfinite(Point.ForceN))
			{
				if (OutError != nullptr)
				{
					*OutError = "侧滑图第 " + std::to_string(Index) + " 个点包含非有限值。";
				}
				return false;
			}
			if (Index > 0 && !(Point.AngleDeg > Graph[Index - 1].AngleDeg))
			{
				if (OutError != nullptr)
				{
					*OutError = "侧滑图第 " + std::to_string(Index) + " 个点的角度必须严格递增且不重复。";
				}
				return false;
			}
		}
		if (OutError != nullptr) { OutError->clear(); }
		return true;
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

		const float Lateral = ComputeLateralTarget(*this, SlipAngle, LateralSpeed, Motion.GroundSpeed);

		FEllipseClipResult Clipped = ClipToFrictionEllipse(
			Longitudinal,
			Lateral,
			Limits.Longitudinal,
			Limits.Lateral
		);
		// 仅在摩擦椭圆实际裁剪（Magnitude > 1）时按 SlipModifier 缩减两轴输出；默认 1 与旧行为等价。
		const float Modifier = ClampedSlipModifier(SlipModifier);
		if (Clipped.bClipped && Modifier < 1.0f)
		{
			Clipped.Longitudinal *= Modifier;
			Clipped.Lateral *= Modifier;
		}
		const float Rolling = RollingForce(*this, Motion.GroundSpeed, NormalForce, Limits.Longitudinal);

		FTireForces Result;
		Result.Longitudinal = Clipped.Longitudinal + Rolling;
		Result.Lateral = Clipped.Lateral;
		Result.WheelTorque = -Clipped.Longitudinal * Motion.Radius;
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

		const float Lateral = ComputeLateralTarget(*this, SlipAngle, LateralSpeed, GroundSpeed);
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

	FTireConstraint FTireModel::ConstraintForcesWithMotion(
		const FWheelMotion& Motion,
		const float SlipAngle,
		const float LateralSpeed,
		const float NormalForce,
		const float DeltaTime
	) const
	{
		const FTireConstraint Constraint = ConstraintForces(
			Motion.GroundSpeed,
			SlipAngle,
			LateralSpeed,
			NormalForce
		);
		const FFrictionLimits Limits = FrictionLimits(*this, NormalForce);
		if (!std::isfinite(Motion.GroundSpeed) || !std::isfinite(SlipAngle)
			|| (Limits.Longitudinal <= 0.0f && Limits.Lateral <= 0.0f))
		{
			return Constraint;
		}

		const float Modifier = ClampedSlipModifier(SlipModifier);
		if (Modifier >= 1.0f) { return Constraint; }

		// 纵向需求与 ImpulseForces 一致：Motion.AngularVelocity 为松弛后的轮面角速度；
		// FxDemand = Inertia * (ω * R - GroundSpeed) / (R² * Δt)，再钳制到纵向动摩擦界。
		float LongitudinalDemand = 0.0f;
		if (Limits.Longitudinal > 0.0f
			&& std::isfinite(Motion.AngularVelocity)
			&& std::isfinite(Motion.Radius) && Motion.Radius > 0.0f
			&& std::isfinite(Motion.Inertia) && Motion.Inertia > 0.0f
			&& std::isfinite(DeltaTime) && DeltaTime > 0.0f)
		{
			const float SurfaceSpeed = Motion.AngularVelocity * Motion.Radius;
			const float SlipSpeed = SurfaceSpeed - Motion.GroundSpeed;
			const float RadiusSquared = Motion.Radius * Motion.Radius;
			const float Denominator = RadiusSquared * DeltaTime;
			if (std::isfinite(SlipSpeed) && std::isfinite(Denominator) && Denominator > 0.0f)
			{
				const float Demand = Motion.Inertia * SlipSpeed / Denominator;
				if (std::isfinite(Demand))
				{
					LongitudinalDemand = std::clamp(
						Demand,
						-Limits.Longitudinal,
						Limits.Longitudinal
					);
				}
			}
		}

		// 与回退路径的椭圆裁剪一致：纵向使用钳制后的需求，侧向使用限幅前的侧向目标。
		const float LateralTarget = ComputeLateralTarget(*this, SlipAngle, LateralSpeed, Motion.GroundSpeed);
		const float NormalizedLongitudinal = Limits.Longitudinal > 0.0f
			? LongitudinalDemand / Limits.Longitudinal
			: 0.0f;
		const float NormalizedLateral = Limits.Lateral > 0.0f
			? LateralTarget / Limits.Lateral
			: 0.0f;
		const float Utilization = std::hypot(NormalizedLongitudinal, NormalizedLateral);
		if (!std::isfinite(Utilization) || Utilization <= 1.0f)
		{
			return Constraint;
		}

		// 饱和时按 SlipModifier 统一缩减四轴摩擦界，使宿主按静/动权重插值后的有效界同步衰减。
		FTireConstraint Scaled = Constraint;
		Scaled.LongitudinalLimit *= Modifier;
		Scaled.LateralLimit *= Modifier;
		Scaled.StaticLongitudinalLimit *= Modifier;
		Scaled.StaticLateralLimit *= Modifier;
		return Scaled;
	}
}
