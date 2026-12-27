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

		struct FTireFrictionLimits
		{
			float Longitudinal = 0.0f;
			float Lateral = 0.0f;
			float StaticLongitudinal = 0.0f;
			float StaticLateral = 0.0f;
		};

		struct FTireEllipseClipResult
		{
			float Longitudinal = 0.0f;
			float Lateral = 0.0f;
			bool bClipped = false;
		};

		float TireFiniteOrZero(const float Value)
		{
			return std::isfinite(Value) ? Value : 0.0f;
		}

		float TirePositiveOrZero(const float Value)
		{
			return std::isfinite(Value) && Value > 0.0f ? Value : 0.0f;
		}

		/** SlipModifier 钳制 [0,1]；非有限值按 1（不衰减）处理以保持旧行为。 */
		float TireClampedSlipModifier(const float Modifier)
		{
			if (!std::isfinite(Modifier)) { return 1.0f; }
			return std::clamp(Modifier, 0.0f, 1.0f);
		}

		FTireEllipseClipResult TireClipToFrictionEllipse(
			const float Longitudinal,
			const float Lateral,
			const float LongitudinalLimit,
			const float LateralLimit
		)
		{
			FTireEllipseClipResult Result;
			const float LimitX = TirePositiveOrZero(LongitudinalLimit);
			const float LimitY = TirePositiveOrZero(LateralLimit);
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

			const double NormalizedX = static_cast<double>(Longitudinal) / static_cast<double>(LimitX);
			const double NormalizedY = static_cast<double>(Lateral) / static_cast<double>(LimitY);
			const double Magnitude = std::hypot(NormalizedX, NormalizedY);
			if (!std::isfinite(Magnitude)) { return Result; }
			if (Magnitude <= 1.0)
			{
				Result.Longitudinal = Longitudinal;
				Result.Lateral = Lateral;
				return Result;
			}
			const double Scale = 1.0 / Magnitude;
			Result.Longitudinal = static_cast<float>(static_cast<double>(Longitudinal) * Scale);
			Result.Lateral = static_cast<float>(static_cast<double>(Lateral) * Scale);
			Result.bClipped = true;
			return Result;
		}

		float TireLoadScale(const FTireModel& Model, const float Load)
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

		/** 侧偏角清洗与 SlipAngleLimitDeg 限幅（rad）。 */
		float TireClampedSlipAngleRad(const FTireModel& Model, const float SlipAngle)
		{
			float Clamped = TireFiniteOrZero(SlipAngle);
			const float LimitDeg = Model.SlipAngleLimitDeg;
			if (std::isfinite(LimitDeg) && LimitDeg > 0.0f)
			{
				const float LimitRad = LimitDeg * TireDegToRad;
				if (std::isfinite(LimitRad))
				{
					Clamped = std::clamp(Clamped, -LimitRad, LimitRad);
				}
			}
			return Clamped;
		}

		/**
		 * 由轮端运动计算纵向滑移率 s = (ω·R - v_x) / max(|v_x|, 1.0)。
		 * 任一输入非有限、半径非正或分母无效时返回 0。
		 */
		float TireComputeLongitudinalSlipRatio(const FWheelMotion& Motion)
		{
			if (!std::isfinite(Motion.AngularVelocity) || !std::isfinite(Motion.Radius)
				|| Motion.Radius <= 0.0f || !std::isfinite(Motion.GroundSpeed))
			{
				return 0.0f;
			}
			const double Reference = std::fmax(
				std::fabs(static_cast<double>(Motion.GroundSpeed)),
				static_cast<double>(LowSpeedReference)
			);
			if (!std::isfinite(Reference) || Reference <= 0.0)
			{
				return 0.0f;
			}
			const double SlipRatio = (
				static_cast<double>(Motion.AngularVelocity) * static_cast<double>(Motion.Radius)
				- static_cast<double>(Motion.GroundSpeed)
			) / Reference;
			return std::isfinite(SlipRatio) ? static_cast<float>(SlipRatio) : 0.0f;
		}

		FTireFrictionLimits TireFrictionLimits(
			const FTireModel& Model,
			const float NormalForce,
			const float AbsLongitudinalSlipRatio,
			const float AbsLateralSlipAngleDeg
		)
		{
			const float Load = std::fmax(TireFiniteOrZero(NormalForce), 0.0f);
			if (Load <= 0.0f) { return FTireFrictionLimits{}; }

			const float Scale = TireLoadScale(Model, Load);
			float LongitudinalMu = TirePositiveOrZero(Model.FrictionCoefficient);
			float LateralMu = TirePositiveOrZero(Model.LateralFrictionCoefficient);
			// 纵向 μ 曲线：X = |滑移率|；空曲线时保持旧 FrictionCoefficient。
			if (Model.LongitudinalFrictionCurve != nullptr)
			{
				LongitudinalMu = EvaluateTireFrictionCurve(
					Model.LongitudinalFrictionCurve,
					std::fabs(TireFiniteOrZero(AbsLongitudinalSlipRatio)),
					LongitudinalMu
				);
			}
			// 侧向 μ 曲线：X = |侧偏角| deg；空曲线时保持旧 LateralFrictionCoefficient。
			// 即使 LateralSlipGraph 存在，横向摩擦界仍按 μ 曲线解析（力图优先级仅影响目标力）。
			if (Model.LateralFrictionCurve != nullptr)
			{
				LateralMu = EvaluateTireFrictionCurve(
					Model.LateralFrictionCurve,
					std::fabs(TireFiniteOrZero(AbsLateralSlipAngleDeg)),
					LateralMu
				);
			}
			const float Longitudinal = TireFiniteOrZero(LongitudinalMu * Load * Scale);
			const float Lateral = TireFiniteOrZero(LateralMu * Load * Scale);
			const float StaticScale = (std::isfinite(Model.StaticFrictionScale) && Model.StaticFrictionScale > 0.0f)
				? std::fmin(Model.StaticFrictionScale, 2.0f)
				: 1.0f;

			FTireFrictionLimits Limits;
			Limits.Longitudinal = Longitudinal;
			Limits.Lateral = Lateral;
			Limits.StaticLongitudinal = TireFiniteOrZero(Longitudinal * StaticScale);
			Limits.StaticLateral = TireFiniteOrZero(Lateral * StaticScale);
			return Limits;
		}

		float TireRollingForce(const FTireModel& Model, const float GroundSpeed, const float NormalForce, const float MaxForce)
		{
			const float Coefficient = Model.RollingResistance;
			const float Load = std::fmax(TireFiniteOrZero(NormalForce), 0.0f);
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
		float TireSampleLateralSlipGraph(
			const std::vector<FCirrovaSlipPoint>& Graph,
			const float AngleDeg
		)
		{
			if (Graph.empty() || !std::isfinite(AngleDeg)) { return 0.0f; }

			auto SanitizedAngle = [&Graph](const size_t Index)
			{
				return TireFiniteOrZero(Graph[Index].AngleDeg);
			};
			auto SanitizedForce = [&Graph](const size_t Index)
			{
				return TireFiniteOrZero(Graph[Index].ForceN);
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
				return TireFiniteOrZero(PreviousForce + (NextForce - PreviousForce) * Alpha);
			}
			return SanitizedForce(LastIndex);
		}

		/**
		 * 侧向目标力（N）：正侧偏角产生负向恢复力。
		 * 先按 SlipAngleLimitDeg 限幅侧偏角；曲线非空时采样曲线并乘倍率（曲线数据自带符号），
		 * 否则使用 -LateralStiffness * slipAngle；最后叠加现有低速侧向阻尼项。
		 */
		float TireComputeLateralTarget(
			const FTireModel& Model,
			const FTireFrictionLimits& Limits,
			const float ClampedSlipAngle,
			const float LateralSpeed,
			const float GroundSpeed
		)
		{
			float LateralSlip = 0.0f;
			if (!Model.LateralSlipGraph.empty())
			{
				// 优先级 1：显式侧向力-侧偏角图（带符号力，乘倍率）。
				const float CurveForce = TireSampleLateralSlipGraph(
					Model.LateralSlipGraph,
					ClampedSlipAngle * TireRadToDeg
				);
				const float Multiplier = std::isfinite(Model.LateralSlipGraphMultiplier)
					? std::fmax(Model.LateralSlipGraphMultiplier, 0.0f)
					: 1.0f;
				LateralSlip = TireFiniteOrZero(CurveForce * Multiplier);
			}
			else if (Model.LateralFrictionCurve != nullptr && !Model.LateralFrictionCurve->IsEmpty())
			{
				// 优先级 2：侧向 μ 曲线 × 有效载荷，方向与侧偏角相反。
				// Limits.Lateral 已按 |α|deg 采样曲线并含载荷敏感/静摩擦前缩放。
				if (ClampedSlipAngle > 0.0f)
				{
					LateralSlip = -Limits.Lateral;
				}
				else if (ClampedSlipAngle < 0.0f)
				{
					LateralSlip = Limits.Lateral;
				}
			}
			else
			{
				// 优先级 3：旧线性侧偏刚度模型。
				LateralSlip = TireFiniteOrZero(-Model.LateralStiffness * ClampedSlipAngle);
			}

			const float ClampedLateralSpeed = TireFiniteOrZero(LateralSpeed);
			const float EffectiveGroundSpeed = TireFiniteOrZero(GroundSpeed);
			const float SpeedRatio = std::fmin(
				std::fabs(EffectiveGroundSpeed) / LowSpeedReference,
				1.0f
			);
			const float LowSpeedWeight = (1.0f - SpeedRatio) * (1.0f - SpeedRatio);
			const float LateralDamping = TireFiniteOrZero(Model.LateralStiffness) / LowSpeedReference;
			return TireFiniteOrZero(
				LateralSlip - LateralDamping * ClampedLateralSpeed * LowSpeedWeight);
		}

		/** 三条路径共用的约束构造：以显式纵向滑移率采样曲线。 */
		FTireConstraint TireBuildConstraint(
			const FTireModel& Model,
			const float GroundSpeed,
			const float SlipAngle,
			const float LateralSpeed,
			const float NormalForce,
			const float SlipRatio
		)
		{
			const float ClampedSlip = TireClampedSlipAngleRad(Model, SlipAngle);
			const float AbsSlipRatio = std::isfinite(SlipRatio) ? std::fabs(SlipRatio) : 0.0f;
			const FTireFrictionLimits Limits = TireFrictionLimits(
				Model,
				NormalForce,
				AbsSlipRatio,
				std::fabs(ClampedSlip) * TireRadToDeg
			);
			if (!std::isfinite(GroundSpeed) || !std::isfinite(SlipAngle)
				|| (Limits.Longitudinal <= 0.0f && Limits.Lateral <= 0.0f))
			{
				return FTireConstraint{};
			}

			const float Lateral = TireComputeLateralTarget(Model, Limits, ClampedSlip, LateralSpeed, GroundSpeed);
			const float ClippedLateral = Limits.Lateral > 0.0f
				? std::clamp(Lateral, -Limits.Lateral, Limits.Lateral)
				: 0.0f;

			FTireConstraint Constraint;
			Constraint.LongitudinalLimit = Limits.Longitudinal;
			Constraint.LateralLimit = Limits.Lateral;
			Constraint.StaticLongitudinalLimit = Limits.StaticLongitudinal;
			Constraint.StaticLateralLimit = Limits.StaticLateral;
			Constraint.LateralForce = ClippedLateral;
			Constraint.RollingForce = TireRollingForce(Model, GroundSpeed, NormalForce, Limits.Longitudinal);
			return Constraint;
		}
	}

	float EvaluateTireFrictionCurve(
		const FCirrovaCurve1D* Curve,
		const float AbsX,
		const float FallbackMu
	)
	{
		const float SafeFallback = std::isfinite(FallbackMu) ? std::fmax(FallbackMu, 0.0f) : 0.0f;
		if (Curve == nullptr || Curve->IsEmpty() || !std::isfinite(AbsX))
		{
			return SafeFallback;
		}
		const float Mu = Curve->Evaluate(std::fabs(AbsX), SafeFallback);
		if (!std::isfinite(Mu)) { return SafeFallback; }
		return std::clamp(Mu, 0.0f, 2.0f);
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
		const float ClampedSlip = TireClampedSlipAngleRad(*this, SlipAngle);
		const float SlipRatio = TireComputeLongitudinalSlipRatio(Motion);
		const FTireFrictionLimits Limits = TireFrictionLimits(
			*this,
			NormalForce,
			std::fabs(SlipRatio),
			std::fabs(ClampedSlip) * TireRadToDeg
		);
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
		if (!std::isfinite(Longitudinal)) { return FTireForces{}; }

		const float Lateral = TireComputeLateralTarget(*this, Limits, ClampedSlip, LateralSpeed, Motion.GroundSpeed);

		FTireEllipseClipResult Clipped = TireClipToFrictionEllipse(
			Longitudinal,
			Lateral,
			Limits.Longitudinal,
			Limits.Lateral
		);
		// 仅在摩擦椭圆实际裁剪（Magnitude > 1）时按 SlipModifier 缩减两轴输出；默认 1 与旧行为等价。
		const float Modifier = TireClampedSlipModifier(SlipModifier);
		if (Clipped.bClipped && Modifier < 1.0f)
		{
			Clipped.Longitudinal *= Modifier;
			Clipped.Lateral *= Modifier;
		}
		const float Rolling = TireRollingForce(*this, Motion.GroundSpeed, NormalForce, Limits.Longitudinal);

		FTireForces Result;
		Result.Longitudinal = TireFiniteOrZero(Clipped.Longitudinal + Rolling);
		Result.Lateral = TireFiniteOrZero(Clipped.Lateral);
		Result.WheelTorque = TireFiniteOrZero(-Clipped.Longitudinal * Motion.Radius);
		return Result;
	}

	FTireConstraint FTireModel::ConstraintForces(
		const float GroundSpeed,
		const float SlipAngle,
		const float LateralSpeed,
		const float NormalForce
	) const
	{
		// ConstraintForces 无轮端角速度/半径，纵向滑移率未知，纵向曲线按 X=0 采样（零滑移系数）；
		// 需要滑移率相关纵向摩擦界时请使用 ConstraintForcesWithMotion 或 ImpulseForces。
		return TireBuildConstraint(*this, GroundSpeed, SlipAngle, LateralSpeed, NormalForce, 0.0f);
	}

	FTireConstraint FTireModel::ConstraintForcesWithMotion(
		const FWheelMotion& Motion,
		const float SlipAngle,
		const float LateralSpeed,
		const float NormalForce,
		const float DeltaTime
	) const
	{
		const float ClampedSlip = TireClampedSlipAngleRad(*this, SlipAngle);
		const bool bUsableMotion = std::isfinite(Motion.AngularVelocity)
			&& std::isfinite(Motion.Radius) && Motion.Radius > 0.0f
			&& std::isfinite(Motion.Inertia) && Motion.Inertia > 0.0f
			&& std::isfinite(Motion.GroundSpeed)
			&& std::isfinite(DeltaTime) && DeltaTime > 0.0f;
		const float SlipRatio = bUsableMotion ? TireComputeLongitudinalSlipRatio(Motion) : 0.0f;
		const FTireConstraint Constraint = TireBuildConstraint(
			*this,
			Motion.GroundSpeed,
			SlipAngle,
			LateralSpeed,
			NormalForce,
			SlipRatio
		);
		const float Modifier = TireClampedSlipModifier(SlipModifier);
		if (Modifier >= 1.0f) { return Constraint; }
		if (!std::isfinite(Motion.GroundSpeed) || !std::isfinite(SlipAngle)
			|| (Constraint.LongitudinalLimit <= 0.0f && Constraint.LateralLimit <= 0.0f))
		{
			return Constraint;
		}
		const FTireFrictionLimits Limits{
			Constraint.LongitudinalLimit,
			Constraint.LateralLimit,
			Constraint.StaticLongitudinalLimit,
			Constraint.StaticLateralLimit,
		};

		// 纵向需求与 ImpulseForces 一致：Motion.AngularVelocity 为松弛后的轮面角速度；
		// FxDemand = Inertia * (ω * R - GroundSpeed) / (R² * Δt)，再钳制到纵向动摩擦界。
		float LongitudinalDemand = 0.0f;
		if (Limits.Longitudinal > 0.0f && bUsableMotion)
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
		const float LateralTarget = TireComputeLateralTarget(*this, Limits, ClampedSlip, LateralSpeed, Motion.GroundSpeed);
		const double NormalizedLongitudinal = Limits.Longitudinal > 0.0f
			? static_cast<double>(LongitudinalDemand) / static_cast<double>(Limits.Longitudinal)
			: 0.0;
		const double NormalizedLateral = Limits.Lateral > 0.0f
			? static_cast<double>(LateralTarget) / static_cast<double>(Limits.Lateral)
			: 0.0;
		const double Utilization = std::hypot(NormalizedLongitudinal, NormalizedLateral);
		if (!std::isfinite(Utilization) || Utilization <= 1.0)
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
