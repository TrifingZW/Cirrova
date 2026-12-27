#include "CirrovaEngineAero.h"

#include <algorithm>
#include <cmath>

namespace CirrovaEngine
{
	namespace
	{
		constexpr float AeroPi = 3.14159265358979323846f;
		constexpr float AeroDegToRad = AeroPi / 180.0f;
		constexpr float AeroRadToDeg = 180.0f / AeroPi;
		constexpr float SpeedSquaredEpsilon = 1.0e-12f;

		bool IsFiniteVector(const float Vector[3])
		{
			return std::isfinite(Vector[0]) && std::isfinite(Vector[1]) && std::isfinite(Vector[2]);
		}

		float Dot(const float A[3], const float B[3])
		{
			return A[0] * B[0] + A[1] * B[1] + A[2] * B[2];
		}
	}

	FAerofoilResult EvaluateAerofoil(const FAerofoilParams& Params, const FAerofoilInput& Input)
	{
		FAerofoilResult Result;

		// 控制角动画始终输出：输入非有限按 0、最大角非有限/<=0 按 0。
		const float ControlInput = std::isfinite(Input.ControlInput)
			? std::clamp(Input.ControlInput, -1.0f, 1.0f)
			: 0.0f;
		const float MaxControlAngle = (std::isfinite(Params.MaxControlAngleDeg) && Params.MaxControlAngleDeg > 0.0f)
			? Params.MaxControlAngleDeg
			: 0.0f;
		const float ControlAngleDeg = ControlInput * MaxControlAngle;
		Result.ControlAngleDeg = std::isfinite(ControlAngleDeg) ? ControlAngleDeg : 0.0f;

		const float Gate = Params.bAlwaysActive
			? 1.0f
			: (std::isfinite(Input.TriggerLevel) ? std::clamp(Input.TriggerLevel, 0.0f, 1.0f) : 0.0f);

		const bool bParamsFinite = std::isfinite(Params.AreaM2)
			&& std::isfinite(Params.CamberDeg)
			&& std::isfinite(Params.MaxControlAngleDeg)
			&& std::isfinite(Params.StallAngleDeg)
			&& std::isfinite(Params.LiftMultiplier)
			&& std::isfinite(Params.DragMultiplier)
			&& std::isfinite(Params.ChordM)
			&& std::isfinite(Params.AirDensityKgM3)
			&& std::isfinite(Input.ControlInput)
			&& IsFiniteVector(Input.LocalVelocityMps)
			&& IsFiniteVector(Input.ForceAxisLocal);
		if (!bParamsFinite) { return Result; }
		if (Gate <= 0.0f || Params.AreaM2 <= 0.0f
			|| Params.AirDensityKgM3 <= 0.0f || Params.StallAngleDeg <= 0.0f)
		{
			return Result;
		}

		const float SpeedSquared = Dot(Input.LocalVelocityMps, Input.LocalVelocityMps);
		if (!std::isfinite(SpeedSquared) || SpeedSquared < SpeedSquaredEpsilon) { return Result; }
		const float Speed = std::sqrt(SpeedSquared);
		if (!std::isfinite(Speed) || Speed <= 0.0f) { return Result; }

		const float AxisLengthSquared = Dot(Input.ForceAxisLocal, Input.ForceAxisLocal);
		if (!std::isfinite(AxisLengthSquared) || AxisLengthSquared < SpeedSquaredEpsilon) { return Result; }
		const float AxisLength = std::sqrt(AxisLengthSquared);
		if (!std::isfinite(AxisLength) || AxisLength <= 0.0f) { return Result; }
		const float Axis[3] = {
			Input.ForceAxisLocal[0] / AxisLength,
			Input.ForceAxisLocal[1] / AxisLength,
			Input.ForceAxisLocal[2] / AxisLength
		};

		const float Airflow[3] = {
			-Input.LocalVelocityMps[0] / Speed,
			-Input.LocalVelocityMps[1] / Speed,
			-Input.LocalVelocityMps[2] / Speed
		};
		if (!IsFiniteVector(Airflow)) { return Result; }

		const float AxisDotAirflow = std::clamp(Dot(Axis, Airflow), -1.0f, 1.0f);
		const float AngleOfAttackDeg = std::asin(AxisDotAirflow) * AeroRadToDeg;
		if (!std::isfinite(AngleOfAttackDeg)) { return Result; }

		const float Stall = Params.StallAngleDeg;
		const float TotalDeg = AngleOfAttackDeg + Params.CamberDeg + Result.ControlAngleDeg;
		if (!std::isfinite(TotalDeg)) { return Result; }

		const float LiftCoefficientBase = std::fabs(TotalDeg) > 2.0f * Stall
			? 0.0f
			: 2.0f * std::sin((TotalDeg / Stall) * (AeroPi * 0.5f));
		const float LiftCoefficient = LiftCoefficientBase * Params.LiftMultiplier;
		if (!std::isfinite(LiftCoefficient)) { return Result; }

		float FoldedAoA = AngleOfAttackDeg;
		if (FoldedAoA > 90.0f) { FoldedAoA = 180.0f - FoldedAoA; }
		else if (FoldedAoA < -90.0f) { FoldedAoA = -180.0f - FoldedAoA; }
		const float DragDenominator = Stall + std::fabs(Result.ControlAngleDeg);
		if (!std::isfinite(DragDenominator) || DragDenominator <= 0.0f) { return Result; }
		const float DragRatio = (FoldedAoA + Result.ControlAngleDeg) / DragDenominator;
		if (!std::isfinite(DragRatio)) { return Result; }
		const float DragCoefficient = (0.05f + DragRatio * DragRatio) * Params.DragMultiplier;
		if (!std::isfinite(DragCoefficient)) { return Result; }

		const float DynamicPressure = 0.5f * Params.AirDensityKgM3 * SpeedSquared;
		const float LiftScale = DynamicPressure * Params.AreaM2 * LiftCoefficient * Gate;
		const float DragScale = DynamicPressure * Params.AreaM2 * DragCoefficient * Gate;
		if (!std::isfinite(DynamicPressure) || !std::isfinite(LiftScale) || !std::isfinite(DragScale))
		{
			return Result;
		}

		const float Force[3] = {
			Axis[0] * LiftScale + Airflow[0] * DragScale,
			Axis[1] * LiftScale + Airflow[1] * DragScale,
			Axis[2] * LiftScale + Airflow[2] * DragScale
		};
		if (!IsFiniteVector(Force)) { return Result; }

		if (Params.Type == ECirrovaAerofoilType::Wing)
		{
			const float AbsAoA = std::fabs(AngleOfAttackDeg);
			const float BaseShiftCm = AbsAoA > Stall
				? (AbsAoA - Stall) * 10.0f
				: (Stall - AbsAoA) * 20.0f / Stall;
			// 基准偏移量以 cm 计（弦长 1 m）；按 ChordM 缩放并转米，仅 Wing 类型生效。
			const float Chord = Params.ChordM > 0.0f ? Params.ChordM : 0.0f;
			const float ShiftM = BaseShiftCm * Chord * 0.01f;
			if (!std::isfinite(ShiftM)) { return Result; }
			Result.LocalCenterShiftM = ShiftM;
		}

		Result.AngleOfAttackDeg = AngleOfAttackDeg;
		Result.LocalForceN[0] = Force[0];
		Result.LocalForceN[1] = Force[1];
		Result.LocalForceN[2] = Force[2];
		Result.bApplied = true;
		return Result;
	}

	FThrusterResult EvaluateThruster(const FThrusterParams& Params, const FThrusterInput& Input)
	{
		FThrusterResult Result;

		// 转向方向：控制输入与参数非有限/负值按 0 处理，结果始终有限。
		const float SteeringInput = std::isfinite(Input.Steering)
			? std::clamp(Input.Steering, -1.0f, 1.0f)
			: 0.0f;
		const float MaxSteeringAngle = (std::isfinite(Params.MaxSteeringAngleDeg)
			&& Params.MaxSteeringAngleDeg > 0.0f) ? Params.MaxSteeringAngleDeg : 0.0f;
		const float SteeringEffect = (std::isfinite(Params.SteeringForceEffect)
			&& Params.SteeringForceEffect > 0.0f) ? Params.SteeringForceEffect : 0.0f;
		if (Params.bSteeringEnabled)
		{
			const float SteerAngleDeg = SteeringInput * MaxSteeringAngle;
			Result.SteerAngleDeg = std::isfinite(SteerAngleDeg) ? SteerAngleDeg : 0.0f;
			const float EffectiveAngleDeg = Result.SteerAngleDeg * SteeringEffect;
			Result.EffectiveAngleDeg = std::isfinite(EffectiveAngleDeg) ? EffectiveAngleDeg : 0.0f;
		}
		const float EffectiveRad = Result.EffectiveAngleDeg * AeroDegToRad;
		if (std::isfinite(EffectiveRad))
		{
			Result.LocalDirection[0] = std::cos(EffectiveRad);
			Result.LocalDirection[1] = std::sin(EffectiveRad);
			Result.LocalDirection[2] = 0.0f;
		}
		if (!std::isfinite(Result.LocalDirection[0]) || !std::isfinite(Result.LocalDirection[1]))
		{
			Result.LocalDirection[0] = 1.0f;
			Result.LocalDirection[1] = 0.0f;
			Result.LocalDirection[2] = 0.0f;
		}

		// 仅校验实际参与推力计算的输入/参数；任一非有限则推力为 0。
		const bool bBaseInputsFinite = Params.bUseThrottle
			? (std::isfinite(Params.MaxThrustN)
				&& std::isfinite(Input.Throttle)
				&& std::isfinite(Input.TriggerLevel))
			: std::isfinite(Params.ThrustN);
		if (!bBaseInputsFinite
			|| !std::isfinite(Params.BoostMultiplier)
			|| !std::isfinite(Params.MaxSpeedMps)
			|| !std::isfinite(Input.Boost)
			|| !std::isfinite(Input.VehicleSpeedMps))
		{
			return Result;
		}

		const float BoostInput = std::clamp(Input.Boost, 0.0f, 1.0f);
		const float BoostMultiplier = std::fmax(Params.BoostMultiplier, 0.0f);
		const float BoostFactor = 1.0f + BoostInput * BoostMultiplier;
		if (!std::isfinite(BoostFactor)) { return Result; }

		float BaseThrust = 0.0f;
		float Gate = 0.0f;
		if (!Params.bUseThrottle)
		{
			BaseThrust = std::fmax(Params.ThrustN, 0.0f);
			Gate = Input.bTriggered ? 1.0f : 0.0f;
		}
		else
		{
			BaseThrust = std::fmax(Params.MaxThrustN, 0.0f)
				* std::clamp(Input.Throttle, 0.0f, 1.0f);
			Gate = std::clamp(Input.TriggerLevel, 0.0f, 1.0f);
		}

		float Thrust = BaseThrust * Gate * BoostFactor;
		if (Params.MaxSpeedMps > 0.0f)
		{
			const float Attenuation = std::clamp(
				(Params.MaxSpeedMps - Input.VehicleSpeedMps) / Params.MaxSpeedMps,
				0.0f,
				1.0f
			);
			Thrust *= Attenuation;
		}
		if (!std::isfinite(Thrust) || Thrust <= 0.0f) { return Result; }

		Result.ThrustN = Thrust;
		Result.LocalForceN[0] = Result.LocalDirection[0] * Thrust;
		Result.LocalForceN[1] = Result.LocalDirection[1] * Thrust;
		Result.LocalForceN[2] = Result.LocalDirection[2] * Thrust;
		if (!IsFiniteVector(Result.LocalForceN))
		{
			Result.ThrustN = 0.0f;
			Result.LocalForceN[0] = 0.0f;
			Result.LocalForceN[1] = 0.0f;
			Result.LocalForceN[2] = 0.0f;
			return Result;
		}
		Result.bApplied = true;
		return Result;
	}

	FChassisDragResult ComputeChassisDragLocal(
		const float LocalVelocityMps[3],
		const float AirDensityKgM3,
		const float DragCoefficient,
		const float FrontalAreaM2,
		const float XAxisMultiplier,
		const float YAxisMultiplier,
		const float MinSpeedMps
	)
	{
		FChassisDragResult Result;
		if (LocalVelocityMps == nullptr) { return Result; }
		if (!IsFiniteVector(LocalVelocityMps)
			|| !std::isfinite(AirDensityKgM3) || AirDensityKgM3 <= 0.0f
			|| !std::isfinite(DragCoefficient) || DragCoefficient <= 0.0f
			|| !std::isfinite(FrontalAreaM2) || FrontalAreaM2 <= 0.0f
			|| !std::isfinite(XAxisMultiplier) || !std::isfinite(YAxisMultiplier))
		{
			return Result;
		}

		const float SafeMinSpeed = (std::isfinite(MinSpeedMps) && MinSpeedMps > 0.0f) ? MinSpeedMps : 0.0f;
		const float SpeedSquared = Dot(LocalVelocityMps, LocalVelocityMps);
		if (!std::isfinite(SpeedSquared) || SpeedSquared <= 0.0f) { return Result; }
		const float Speed = std::sqrt(SpeedSquared);
		if (!std::isfinite(Speed) || Speed <= SafeMinSpeed) { return Result; }

		const float DynamicPressure = 0.5f * AirDensityKgM3 * SpeedSquared;
		const float DragScale = DynamicPressure * DragCoefficient * FrontalAreaM2;
		if (!std::isfinite(DynamicPressure) || !std::isfinite(DragScale)) { return Result; }

		const float SafeX = std::fmax(XAxisMultiplier, 0.0f);
		const float SafeY = std::fmax(YAxisMultiplier, 0.0f);
		Result.LocalForceN[0] = -LocalVelocityMps[0] / Speed * DragScale * SafeX;
		Result.LocalForceN[1] = -LocalVelocityMps[1] / Speed * DragScale * SafeY;
		Result.LocalForceN[2] = -LocalVelocityMps[2] / Speed * DragScale;
		if (!IsFiniteVector(Result.LocalForceN)) { return FChassisDragResult{}; }
		Result.bApplied = true;
		return Result;
	}
}
