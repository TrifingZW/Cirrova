#include "CirrovaEngineMotorcycle.h"

#include <algorithm>
#include <cmath>

namespace CirrovaEngine
{
	namespace
	{
		constexpr double MotorcycleLeanPi = 3.14159265358979323846;
		constexpr double MotorcycleLeanHalfPi = MotorcycleLeanPi * 0.5;
		constexpr double MotorcycleLeanDegToRad = MotorcycleLeanPi / 180.0;

		bool MotorcycleReadVector3(const float In[3], double Out[3])
		{
			if (In == nullptr) { return false; }
			for (int Index = 0; Index < 3; ++Index)
			{
				if (!std::isfinite(In[Index])) { return false; }
				Out[Index] = static_cast<double>(In[Index]);
			}
			return true;
		}

		bool MotorcycleTryReadUnitVector(const float In[3], double Out[3])
		{
			double Raw[3];
			if (!MotorcycleReadVector3(In, Raw)) { return false; }
			const double Norm = std::sqrt(
				Raw[0] * Raw[0] + Raw[1] * Raw[1] + Raw[2] * Raw[2]
			);
			if (!std::isfinite(Norm) || Norm <= 1.0e-12) { return false; }
			Out[0] = Raw[0] / Norm;
			Out[1] = Raw[1] / Norm;
			Out[2] = Raw[2] / Norm;
			return std::isfinite(Out[0]) && std::isfinite(Out[1]) && std::isfinite(Out[2]);
		}

		double MotorcycleDot3(const double A[3], const double B[3])
		{
			return A[0] * B[0] + A[1] * B[1] + A[2] * B[2];
		}

		void MotorcycleCross3(const double A[3], const double B[3], double Out[3])
		{
			Out[0] = A[1] * B[2] - A[2] * B[1];
			Out[1] = A[2] * B[0] - A[0] * B[2];
			Out[2] = A[0] * B[1] - A[1] * B[0];
		}

		bool MotorcycleNormalize3(double V[3])
		{
			const double Norm = std::sqrt(V[0] * V[0] + V[1] * V[1] + V[2] * V[2]);
			if (!std::isfinite(Norm) || Norm <= 1.0e-12) { return false; }
			V[0] /= Norm;
			V[1] /= Norm;
			V[2] /= Norm;
			return std::isfinite(V[0]) && std::isfinite(V[1]) && std::isfinite(V[2]);
		}

		void MotorcycleWriteVector3(const double In[3], float Out[3])
		{
			if (Out == nullptr) { return; }
			for (int Index = 0; Index < 3; ++Index)
			{
				const float Value = std::isfinite(In[Index]) ? static_cast<float>(In[Index]) : 0.0f;
				Out[Index] = std::isfinite(Value) ? Value : 0.0f;
			}
		}

		/** 绕单位轴 Axis 旋转角度 Angle（Rodrigues），输入输出可为不同数组。 */
		void MotorcycleRotateAroundAxis(const double V[3], const double Axis[3], const double Angle, double Out[3])
		{
			const double CosA = std::cos(Angle);
			const double SinA = std::sin(Angle);
			double CrossAV[3];
			MotorcycleCross3(Axis, V, CrossAV);
			const double DotAV = MotorcycleDot3(Axis, V);
			for (int Index = 0; Index < 3; ++Index)
			{
				Out[Index] = V[Index] * CosA + CrossAV[Index] * SinA + Axis[Index] * DotAV * (1.0 - CosA);
			}
		}

		/** 带符号角误差（rad）：atan2(cross(u,t)·f, u·t)。 */
		double MotorcycleComputeAngleErrorDouble(const double U[3], const double F[3], const double Target[3])
		{
			double CrossUT[3];
			MotorcycleCross3(U, Target, CrossUT);
			const double SinTerm = MotorcycleDot3(CrossUT, F);
			const double CosTerm = MotorcycleDot3(U, Target);
			if (!std::isfinite(SinTerm) || !std::isfinite(CosTerm)) { return 0.0; }
			if (std::fabs(SinTerm) <= 1.0e-12 && std::fabs(CosTerm) <= 1.0e-12) { return 0.0; }
			const double Angle = std::atan2(SinTerm, CosTerm);
			return std::isfinite(Angle) ? Angle : 0.0;
		}

		float MotorcycleSanitizeNonFiniteToZero(const float Value)
		{
			return std::isfinite(Value) ? Value : 0.0f;
		}

		float MotorcycleSanitizeNonNegative(const float Value, const float Fallback = 0.0f)
		{
			if (!std::isfinite(Value)) { return Fallback; }
			return Value >= 0.0f ? Value : Fallback;
		}
	}

	bool FCirrovaLeanAssistSettings::Validate(std::string* OutError) const
	{
		auto Fail = [OutError](const char* Message)
		{
			if (OutError != nullptr) { *OutError = Message; }
			return false;
		};
		auto InRange = [](const float Value, const float MinValue, const float MaxValue, const bool bMinExclusive, const bool bMaxExclusive)
		{
			if (!std::isfinite(Value)) { return false; }
			const bool bAboveMin = bMinExclusive ? Value > MinValue : Value >= MinValue;
			const bool bBelowMax = bMaxExclusive ? Value < MaxValue : Value <= MaxValue;
			return bAboveMin && bBelowMax;
		};

		if (!InRange(MaxLeanAngleDeg, 0.0f, 89.0f, true, false))
		{
			return Fail("最大倾角必须在 (0, 89] 度范围内。");
		}
		if (!std::isfinite(LeanSpringConstant) || LeanSpringConstant < 0.0f)
		{
			return Fail("倾角弹簧刚度必须为有限且非负值。");
		}
		if (!std::isfinite(LeanSpringDamping) || LeanSpringDamping < 0.0f)
		{
			return Fail("倾角弹簧阻尼必须为有限且非负值。");
		}
		if (!std::isfinite(LeanSpringIntegrationCoefficient) || LeanSpringIntegrationCoefficient < 0.0f)
		{
			return Fail("倾角积分系数必须为有限且非负值。");
		}
		if (!std::isfinite(LeanSpringIntegrationCoefficientDecay) || LeanSpringIntegrationCoefficientDecay < 0.0f)
		{
			return Fail("倾角积分衰减率必须为有限且非负值。");
		}
		if (!InRange(LeanSmoothingFactor, 0.0f, 1.0f, false, false))
		{
			return Fail("倾角平滑因子必须在 [0, 1] 范围内。");
		}
		if (!std::isfinite(LeanSmoothingTimeConstant) || LeanSmoothingTimeConstant < 0.0f)
		{
			return Fail("倾角平滑时间常数必须为有限且非负值。");
		}
		if (!InRange(LeanSteeringLimitSafety, 0.0f, 1.0f, true, false))
		{
			return Fail("倾角限转向安全倍率必须在 (0, 1] 范围内。");
		}
		if (!std::isfinite(MaxLeanAssistTorqueNm) || MaxLeanAssistTorqueNm < 0.0f)
		{
			return Fail("最大倾角辅助力矩必须为有限且非负值。");
		}
		if (!std::isfinite(LeanWheelBaseOverrideCm) || LeanWheelBaseOverrideCm < 0.0f)
		{
			return Fail("轴距覆盖值必须为有限且非负值。");
		}

		if (OutError != nullptr) { OutError->clear(); }
		return true;
	}

	float ComputeLeanSmoothingFactor(
		const FCirrovaLeanAssistSettings& Settings,
		const float DeltaTime
	)
	{
		const float TimeConstant = Settings.LeanSmoothingTimeConstant;
		if (std::isfinite(TimeConstant) && TimeConstant > 0.0f)
		{
			if (!std::isfinite(DeltaTime) || DeltaTime <= 0.0f)
			{
				return 1.0f;
			}
			const double Ratio = static_cast<double>(DeltaTime) / static_cast<double>(TimeConstant);
			if (!std::isfinite(Ratio)) { return 1.0f; }
			const double S = std::exp(-Ratio);
			if (!std::isfinite(S)) { return 0.0f; }
			return static_cast<float>(std::clamp(S, 0.0, 1.0));
		}

		if (!std::isfinite(Settings.LeanSmoothingFactor))
		{
			return 1.0f;
		}
		return std::clamp(Settings.LeanSmoothingFactor, 0.0f, 1.0f);
	}

	void ComputeWorldUpFromGravity(
		const float GravityMps2[3],
		const float PreviousWorldUp[3],
		float OutWorldUp[3]
	)
	{
		if (OutWorldUp == nullptr) { return; }

		// 1) 解析上一有效 Up，默认 (0,0,1)。
		double Previous[3] = { 0.0, 0.0, 1.0 };
		if (!MotorcycleTryReadUnitVector(PreviousWorldUp, Previous))
		{
			Previous[0] = 0.0;
			Previous[1] = 0.0;
			Previous[2] = 1.0;
		}

		// 2) 由 -G 派生；零/非有限/幅度过小保持上一有效值。
		double Gravity[3];
		if (MotorcycleReadVector3(GravityMps2, Gravity))
		{
			const double Norm = std::sqrt(
				Gravity[0] * Gravity[0] + Gravity[1] * Gravity[1] + Gravity[2] * Gravity[2]
			);
			if (std::isfinite(Norm) && Norm >= 1.0e-4)
			{
				double Up[3] = { -Gravity[0] / Norm, -Gravity[1] / Norm, -Gravity[2] / Norm };
				if (std::isfinite(Up[0]) && std::isfinite(Up[1]) && std::isfinite(Up[2]))
				{
					MotorcycleWriteVector3(Up, OutWorldUp);
					return;
				}
			}
		}

		MotorcycleWriteVector3(Previous, OutWorldUp);
	}

	void ComputeLeanTarget(
		const FCirrovaLeanAssistSettings& Settings,
		const float WorldUp[3],
		const float Forward[3],
		const std::vector<FCirrovaLeanWheelSample>& Wheels,
		const float PrevTarget[3],
		const float DeltaTime,
		float OutTarget[3],
		float& OutIntegralRadS,
		const bool bAddIntegration,
		const float VehicleUp[3],
		const bool bAllWheelsGrounded
	)
	{
		if (OutTarget == nullptr)
		{
			OutIntegralRadS = MotorcycleSanitizeNonFiniteToZero(OutIntegralRadS);
			return;
		}

		// 1) 世界 Up 与前进方向（无效时使用安全回退）。
		double W[3] = { 0.0, 0.0, 1.0 };
		if (!MotorcycleTryReadUnitVector(WorldUp, W))
		{
			W[0] = 0.0; W[1] = 0.0; W[2] = 1.0;
		}
		double F[3] = { 1.0, 0.0, 0.0 };
		if (!MotorcycleTryReadUnitVector(Forward, F))
		{
			F[0] = 1.0; F[1] = 0.0; F[2] = 0.0;
		}

		// 2) 原始目标向量 Raw = Σ[n_i·λ_susp + lateral_i·λ_lat]。
		double Raw[3] = { 0.0, 0.0, 0.0 };
		for (const FCirrovaLeanWheelSample& Wheel : Wheels)
		{
			if (!Wheel.bInContact) { continue; }
			const double Susp = std::isfinite(Wheel.SuspensionImpulseNs)
				? static_cast<double>(Wheel.SuspensionImpulseNs)
				: 0.0;
			const double Lat = std::isfinite(Wheel.LateralImpulseNs)
				? static_cast<double>(Wheel.LateralImpulseNs)
				: 0.0;

			double Normal[3];
			if (MotorcycleReadVector3(Wheel.ContactNormal, Normal))
			{
				for (int Index = 0; Index < 3; ++Index) { Raw[Index] += Normal[Index] * Susp; }
			}
			double Lateral[3];
			if (MotorcycleReadVector3(Wheel.ContactLateral, Lateral))
			{
				for (int Index = 0; Index < 3; ++Index) { Raw[Index] += Lateral[Index] * Lat; }
			}
		}

		double RawNorm = std::sqrt(Raw[0] * Raw[0] + Raw[1] * Raw[1] + Raw[2] * Raw[2]);
		double RawN[3] = { W[0], W[1], W[2] };
		if (std::isfinite(RawNorm) && RawNorm >= 1.0e-6)
		{
			RawN[0] = Raw[0] / RawNorm;
			RawN[1] = Raw[1] / RawNorm;
			RawN[2] = Raw[2] / RawNorm;
			if (!std::isfinite(RawN[0]) || !std::isfinite(RawN[1]) || !std::isfinite(RawN[2]))
			{
				RawN[0] = W[0]; RawN[1] = W[1]; RawN[2] = W[2];
			}
		}

		// 3) 平滑：PrevTarget 无效时从 W 开始。
		double PrevN[3] = { W[0], W[1], W[2] };
		if (PrevTarget != nullptr && !MotorcycleTryReadUnitVector(PrevTarget, PrevN))
		{
			PrevN[0] = W[0]; PrevN[1] = W[1]; PrevN[2] = W[2];
		}
		const float SmoothingFactor = ComputeLeanSmoothingFactor(Settings, DeltaTime);
		const double S = std::isfinite(SmoothingFactor)
			? std::clamp(static_cast<double>(SmoothingFactor), 0.0, 1.0)
			: 1.0;
		double Target[3];
		for (int Index = 0; Index < 3; ++Index)
		{
			Target[Index] = S * PrevN[Index] + (1.0 - S) * RawN[Index];
		}
		if (!MotorcycleNormalize3(Target))
		{
			Target[0] = W[0]; Target[1] = W[1]; Target[2] = W[2];
		}

		// 4) 去除前进方向分量并归一化。
		const double DotForward = MotorcycleDot3(Target, F);
		for (int Index = 0; Index < 3; ++Index)
		{
			Target[Index] -= F[Index] * DotForward;
		}
		if (!MotorcycleNormalize3(Target))
		{
			Target[0] = W[0]; Target[1] = W[1]; Target[2] = W[2];
		}

		// 5) 最大倾角钳制：以 Forward 为轴比较世界 Up 侧向分量。
		double WAdj[3] = {
			W[0] - F[0] * MotorcycleDot3(W, F),
			W[1] - F[1] * MotorcycleDot3(W, F),
			W[2] - F[2] * MotorcycleDot3(W, F)
		};
		if (!MotorcycleNormalize3(WAdj))
		{
			WAdj[0] = W[0]; WAdj[1] = W[1]; WAdj[2] = W[2];
		}

		const double MaxLeanDeg = std::isfinite(Settings.MaxLeanAngleDeg)
			? std::clamp(static_cast<double>(Settings.MaxLeanAngleDeg), 0.0, 89.0)
			: 45.0;
		const double MaxLeanRad = MaxLeanDeg * MotorcycleLeanDegToRad;

		double CrossWT[3];
		MotorcycleCross3(WAdj, Target, CrossWT);
		const double SinTerm = MotorcycleDot3(CrossWT, F);
		const double CosTerm = MotorcycleDot3(WAdj, Target);
		double Phi = 0.0;
		if (std::isfinite(SinTerm) && std::isfinite(CosTerm))
		{
			if (std::fabs(SinTerm) <= 1.0e-12 && std::fabs(CosTerm) <= 1.0e-12)
			{
				Phi = 0.0;
			}
			else
			{
				Phi = std::atan2(SinTerm, CosTerm);
				if (!std::isfinite(Phi)) { Phi = 0.0; }
			}
		}

		if (std::fabs(Phi) <= 1.0e-9)
		{
			Target[0] = WAdj[0]; Target[1] = WAdj[1]; Target[2] = WAdj[2];
		}
		else if (std::fabs(Phi) > MaxLeanRad)
		{
			const double SignedMax = (Phi > 0.0 ? 1.0 : -1.0) * MaxLeanRad;
			double Clamped[3];
			MotorcycleRotateAroundAxis(WAdj, F, SignedMax, Clamped);
			if (MotorcycleNormalize3(Clamped) && std::isfinite(Clamped[0])
				&& std::isfinite(Clamped[1]) && std::isfinite(Clamped[2]))
			{
				Target[0] = Clamped[0]; Target[1] = Clamped[1]; Target[2] = Clamped[2];
			}
			else
			{
				Target[0] = WAdj[0]; Target[1] = WAdj[1]; Target[2] = WAdj[2];
			}
		}

		// 输出目标（再次保证有限与单位化）。
		if (!MotorcycleNormalize3(Target))
		{
			Target[0] = WAdj[0]; Target[1] = WAdj[1]; Target[2] = WAdj[2];
		}
		MotorcycleWriteVector3(Target, OutTarget);

		// 6) 可选积分更新：需要当前车体 Up 才能计算倾角误差。
		if (bAddIntegration && Settings.bEnableLeanController && VehicleUp != nullptr)
		{
			double U[3];
			if (MotorcycleTryReadUnitVector(VehicleUp, U))
			{
				const double ErrorRad = MotorcycleComputeAngleErrorDouble(U, F, Target);
				UpdateLeanIntegralRadS(
					Settings,
					static_cast<float>(std::isfinite(ErrorRad) ? ErrorRad : 0.0),
					DeltaTime,
					bAllWheelsGrounded,
					OutIntegralRadS
				);
			}
			else if (!std::isfinite(OutIntegralRadS))
			{
				OutIntegralRadS = 0.0f;
			}
		}
		else
		{
			OutIntegralRadS = MotorcycleSanitizeNonFiniteToZero(OutIntegralRadS);
		}
	}

	float ComputeLeanAngleErrorRad(
		const float VehicleUp[3],
		const float Forward[3],
		const float Target[3]
	)
	{
		double U[3];
		double F[3];
		double T[3];
		if (!MotorcycleTryReadUnitVector(VehicleUp, U)
			|| !MotorcycleTryReadUnitVector(Forward, F)
			|| !MotorcycleTryReadUnitVector(Target, T))
		{
			return 0.0f;
		}
		const double Angle = MotorcycleComputeAngleErrorDouble(U, F, T);
		return std::isfinite(Angle) ? static_cast<float>(Angle) : 0.0f;
	}

	void UpdateLeanIntegralRadS(
		const FCirrovaLeanAssistSettings& Settings,
		const float ErrorRad,
		const float DeltaTime,
		const bool bAllWheelsGrounded,
		float& InOutIntegralRadS
	)
	{
		if (!Settings.bEnableLeanController)
		{
			InOutIntegralRadS = MotorcycleSanitizeNonFiniteToZero(InOutIntegralRadS);
			return;
		}
		if (!std::isfinite(ErrorRad) || !std::isfinite(DeltaTime) || DeltaTime <= 0.0f)
		{
			InOutIntegralRadS = MotorcycleSanitizeNonFiniteToZero(InOutIntegralRadS);
			return;
		}

		double Integral = std::isfinite(InOutIntegralRadS)
			? static_cast<double>(InOutIntegralRadS)
			: 0.0;
		// 先累加误差积分。
		Integral += static_cast<double>(ErrorRad) * static_cast<double>(DeltaTime);
		// 非全轮接地时按帧率无关指数形式衰减。
		if (!bAllWheelsGrounded)
		{
			const double Decay = (std::isfinite(Settings.LeanSpringIntegrationCoefficientDecay)
				&& Settings.LeanSpringIntegrationCoefficientDecay > 0.0f)
				? static_cast<double>(Settings.LeanSpringIntegrationCoefficientDecay)
				: 0.0;
			const double Factor = std::exp(-Decay * static_cast<double>(DeltaTime));
			if (std::isfinite(Factor))
			{
				Integral *= Factor;
			}
		}
		if (!std::isfinite(Integral)) { Integral = 0.0; }
		const float Result = static_cast<float>(Integral);
		InOutIntegralRadS = std::isfinite(Result) ? Result : 0.0f;
	}

	void ComputeLeanAssistImpulse(
		const FCirrovaLeanAssistSettings& Settings,
		const float VehicleUp[3],
		const float Forward[3],
		const float Target[3],
		const float AngularVelocity[3],
		const float LeanIntegralRadS,
		const float DeltaTime,
		float OutAngularImpulseNmS[3],
		float& OutTorqueNm,
		bool& bActive,
		const bool bAllWheelsGrounded
	)
	{
		OutTorqueNm = 0.0f;
		bActive = false;
		if (OutAngularImpulseNmS != nullptr)
		{
			OutAngularImpulseNmS[0] = 0.0f;
			OutAngularImpulseNmS[1] = 0.0f;
			OutAngularImpulseNmS[2] = 0.0f;
		}

		if (!Settings.bEnableLeanController || !bAllWheelsGrounded)
		{
			return;
		}
		if (!std::isfinite(DeltaTime) || DeltaTime <= 0.0f)
		{
			return;
		}

		double U[3];
		double F[3];
		double T[3];
		if (!MotorcycleTryReadUnitVector(VehicleUp, U)
			|| !MotorcycleTryReadUnitVector(Forward, F)
			|| !MotorcycleTryReadUnitVector(Target, T))
		{
			return;
		}

		double Omega[3] = { 0.0, 0.0, 0.0 };
		if (AngularVelocity != nullptr)
		{
			for (int Index = 0; Index < 3; ++Index)
			{
				Omega[Index] = std::isfinite(AngularVelocity[Index])
					? static_cast<double>(AngularVelocity[Index])
					: 0.0;
			}
		}

		const double Error = MotorcycleComputeAngleErrorDouble(U, F, T);
		const double AngularRate = MotorcycleDot3(Omega, F);
		const double Ks = MotorcycleSanitizeNonNegative(Settings.LeanSpringConstant, 0.0f);
		const double Kd = MotorcycleSanitizeNonNegative(Settings.LeanSpringDamping, 0.0f);
		const double Ki = MotorcycleSanitizeNonNegative(Settings.LeanSpringIntegrationCoefficient, 0.0f);
		const double Integral = std::isfinite(LeanIntegralRadS)
			? static_cast<double>(LeanIntegralRadS)
			: 0.0;

		double Torque = Ks * Error - Kd * AngularRate + Ki * Integral;
		if (!std::isfinite(Torque)) { Torque = 0.0; }
		if (std::isfinite(Settings.MaxLeanAssistTorqueNm) && Settings.MaxLeanAssistTorqueNm > 0.0f)
		{
			const double MaxTorque = static_cast<double>(Settings.MaxLeanAssistTorqueNm);
			Torque = std::clamp(Torque, -MaxTorque, MaxTorque);
		}

		const float TorqueOut = static_cast<float>(Torque);
		OutTorqueNm = std::isfinite(TorqueOut) ? TorqueOut : 0.0f;

		// 力矩输出溢出时同步清零角冲量，避免两者不一致。
		const double EffectiveTorque = std::isfinite(TorqueOut) ? Torque : 0.0;
		const double AngularImpulse = EffectiveTorque * static_cast<double>(DeltaTime);
		if (OutAngularImpulseNmS != nullptr)
		{
			double ImpulseVec[3];
			for (int Index = 0; Index < 3; ++Index)
			{
				ImpulseVec[Index] = std::isfinite(AngularImpulse)
					? F[Index] * AngularImpulse
					: 0.0;
			}
			MotorcycleWriteVector3(ImpulseVec, OutAngularImpulseNmS);
		}
		bActive = true;
	}

	float ComputeLeanSteeringLimitRad(
		const float WheelBaseM,
		const float MaxLeanAngleRad,
		const float GravityMps2,
		const float SpeedMps,
		const float CosCaster,
		const float Safety,
		bool& bLimited
	)
	{
		bLimited = false;

		if (!std::isfinite(WheelBaseM) || WheelBaseM <= 0.0f
			|| !std::isfinite(MaxLeanAngleRad) || MaxLeanAngleRad < 0.0f
			|| !std::isfinite(GravityMps2)
			|| !std::isfinite(SpeedMps)
			|| !std::isfinite(CosCaster))
		{
			return static_cast<float>(MotorcycleLeanHalfPi);
		}

		const double SpeedSquared = static_cast<double>(SpeedMps) * static_cast<double>(SpeedMps);
		const double SafeCos = std::clamp(static_cast<double>(CosCaster), 0.0, 1.0);
		if (!std::isfinite(SpeedSquared) || SpeedSquared <= 1.0e-6 || SafeCos <= 1.0e-6)
		{
			// 低速/侧倾轴退化：不额外限制。
			return static_cast<float>(MotorcycleLeanHalfPi);
		}

		// tan 防止接近 π/2 溢出（配置范围上限 89°）。
		const double LeanClamped = std::clamp(
			static_cast<double>(MaxLeanAngleRad),
			0.0,
			MotorcycleLeanHalfPi - 1.0e-3
		);
		const double GravityMagnitude = std::fabs(static_cast<double>(GravityMps2));
		const double OmegaBase = static_cast<double>(WheelBaseM)
		 * std::tan(LeanClamped)
		 * GravityMagnitude;
		const double SafetyValue = (std::isfinite(Safety) && Safety > 0.0f)
			? std::min(static_cast<double>(Safety), 1.0)
			: 1.0;

		const double Ratio = OmegaBase / (SpeedSquared * SafeCos) * SafetyValue;
		if (!std::isfinite(Ratio))
		{
			// +inf 表示运动学上限超过满舵（不额外限制）；NaN 同样按不限制保护。
			return static_cast<float>(MotorcycleLeanHalfPi);
		}

		const double ClampedRatio = std::clamp(Ratio, -1.0, 1.0);
		const double MaxSteer = std::asin(ClampedRatio);
		if (!std::isfinite(MaxSteer))
		{
			return static_cast<float>(MotorcycleLeanHalfPi);
		}

		if (MaxSteer < MotorcycleLeanHalfPi - 1.0e-6)
		{
			bLimited = true;
			const float Result = static_cast<float>(MaxSteer);
			return std::isfinite(Result) ? Result : 0.0f;
		}
		return static_cast<float>(MotorcycleLeanHalfPi);
	}

	float ComputeLeanCasterCos(
		const float SteeringAxisLocal[3],
		const float LocalUp[3]
	)
	{
		double Axis[3];
		double Up[3];
		if (!MotorcycleTryReadUnitVector(SteeringAxisLocal, Axis) || !MotorcycleTryReadUnitVector(LocalUp, Up))
		{
			// 无效输入返回 0，运行时据此禁用倾角限转向。
			return 0.0f;
		}
		const double Value = MotorcycleDot3(Axis, Up);
		if (!std::isfinite(Value)) { return 0.0f; }
		return static_cast<float>(std::clamp(Value, 0.0, 1.0));
	}

	float ComputeLeanWheelBaseM(const std::vector<float>& WheelMountForwardCm)
	{
		bool bAny = false;
		double MinValue = 0.0;
		double MaxValue = 0.0;
		for (const float Value : WheelMountForwardCm)
		{
			if (!std::isfinite(Value)) { continue; }
			const double Current = static_cast<double>(Value);
			if (!bAny)
			{
				MinValue = Current;
				MaxValue = Current;
				bAny = true;
			}
			else
			{
				MinValue = std::min(MinValue, Current);
				MaxValue = std::max(MaxValue, Current);
			}
		}
		if (!bAny || MaxValue <= MinValue) { return 0.0f; }
		const double Meters = (MaxValue - MinValue) / 100.0;
		if (!std::isfinite(Meters) || Meters <= 0.0) { return 0.0f; }
		const float Result = static_cast<float>(Meters);
		return std::isfinite(Result) ? Result : 0.0f;
	}
}
