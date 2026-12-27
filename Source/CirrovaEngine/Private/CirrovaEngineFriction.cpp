#include "CirrovaEngineFriction.h"

#include <algorithm>
#include <cmath>

namespace CirrovaEngine
{
	namespace
	{
		constexpr double FrictionCombineSmall = 1.0e-4;
		constexpr double FrictionCombineMax = 2.0;

		float FrictionSanitizeGroundFriction(const float Value)
		{
			// 与现有 SanitizeFriction(Value, 1.0f) 一致：非法回退 1，上限 2。
			if (!std::isfinite(Value) || Value < 0.0f) { return 1.0f; }
			return static_cast<float>(std::min(static_cast<double>(Value), FrictionCombineMax));
		}

		float FrictionSanitizeGroundStaticFriction(const float Value, const float Fallback)
		{
			// 与现有 SanitizeFriction(Value, GroundFriction) 一致。
			if (!std::isfinite(Value) || Value < 0.0f) { return Fallback; }
			return static_cast<float>(std::min(static_cast<double>(Value), FrictionCombineMax));
		}

		float FrictionSanitizeTireCoefficient(const float Value)
		{
			if (!std::isfinite(Value) || Value < 0.0f) { return 0.0f; }
			return Value;
		}

		float FrictionSanitizeStaticScale(const float Value)
		{
			if (!std::isfinite(Value) || Value < 0.0f) { return 1.0f; }
			return Value;
		}

		double FrictionComputeStaticRatio(const double GroundFriction, const double GroundStatic)
		{
			// 与既有 MakeTireModel 的 StaticRatio 一致：地面系数接近 0 时回退 1。
			if (GroundFriction <= FrictionCombineSmall) { return 1.0; }
			const double Ratio = GroundStatic / GroundFriction;
			if (!std::isfinite(Ratio) || Ratio <= 0.0) { return 1.0; }
			const double Root = std::sqrt(Ratio);
			return std::isfinite(Root) ? Root : 1.0;
		}

		float FrictionClampOutput(const float Value)
		{
			if (!std::isfinite(Value)) { return 0.0f; }
			return static_cast<float>(std::clamp(static_cast<double>(Value), 0.0, FrictionCombineMax));
		}

		FCirrovaFrictionCombineOutput FrictionFinalizeOutput(FCirrovaFrictionCombineOutput Output)
		{
			Output.LongitudinalCoefficient = FrictionClampOutput(Output.LongitudinalCoefficient);
			Output.LateralCoefficient = FrictionClampOutput(Output.LateralCoefficient);
			Output.StaticScale = FrictionClampOutput(Output.StaticScale);
			return Output;
		}

		FCirrovaFrictionCombineOutput FrictionCombineLegacySqrt(const FCirrovaFrictionCombineInput& Input)
		{
			const double GroundFriction = FrictionSanitizeGroundFriction(Input.GroundFriction);
			const double GroundStaticRaw = FrictionSanitizeGroundStaticFriction(
				Input.GroundStaticFriction,
				static_cast<float>(GroundFriction)
			);
			const double GroundStatic = std::max(GroundFriction, GroundStaticRaw);
			const double TireLong = FrictionSanitizeTireCoefficient(Input.TireLongitudinalCoefficient);
			const double TireLat = FrictionSanitizeTireCoefficient(Input.TireLateralCoefficient);
			const double StaticScale = FrictionSanitizeStaticScale(Input.StaticScale);

			const double SurfaceScale = std::sqrt(GroundFriction);
			const double StaticRatio = FrictionComputeStaticRatio(GroundFriction, GroundStatic);

			FCirrovaFrictionCombineOutput Output;
			Output.LongitudinalCoefficient = static_cast<float>(TireLong * SurfaceScale);
			Output.LateralCoefficient = static_cast<float>(TireLat * SurfaceScale);
			Output.StaticScale = static_cast<float>(StaticScale * StaticRatio);
			return FrictionFinalizeOutput(Output);
		}

		FCirrovaFrictionCombineInput FrictionSanitizeInput(const FCirrovaFrictionCombineInput& Input)
		{
			FCirrovaFrictionCombineInput Sanitized = Input;
			Sanitized.GroundFriction = FrictionSanitizeGroundFriction(Input.GroundFriction);
			Sanitized.GroundStaticFriction = FrictionSanitizeGroundStaticFriction(
				Input.GroundStaticFriction,
				Sanitized.GroundFriction
			);
			Sanitized.TireLongitudinalCoefficient = FrictionSanitizeTireCoefficient(Input.TireLongitudinalCoefficient);
			Sanitized.TireLateralCoefficient = FrictionSanitizeTireCoefficient(Input.TireLateralCoefficient);
			Sanitized.StaticScale = FrictionSanitizeStaticScale(Input.StaticScale);
			return Sanitized;
		}
	}

	FCirrovaFrictionCombineOutput CombineFriction(
		const ECirrovaFrictionCombine Mode,
		const FCirrovaFrictionCombineInput& Input,
		const ICirrovaFrictionCombinePolicy* Custom
	)
	{
		const FCirrovaFrictionCombineInput Sanitized = FrictionSanitizeInput(Input);
		const double GroundFriction = Sanitized.GroundFriction;
		const double GroundStatic = std::max(GroundFriction, static_cast<double>(Sanitized.GroundStaticFriction));
		const double TireLong = Sanitized.TireLongitudinalCoefficient;
		const double TireLat = Sanitized.TireLateralCoefficient;
		const double StaticRatio = FrictionComputeStaticRatio(GroundFriction, GroundStatic);
		const double StaticScale = static_cast<double>(Sanitized.StaticScale) * StaticRatio;

		if (Mode == ECirrovaFrictionCombine::Custom)
		{
			const FCirrovaFrictionCombineOutput Legacy = FrictionCombineLegacySqrt(Sanitized);
			if (Custom == nullptr)
			{
				return Legacy;
			}
			const FCirrovaFrictionCombineOutput CustomOutput = Custom->Combine(Sanitized);
			FCirrovaFrictionCombineOutput Output;
			// 非有限字段丢弃并回退 LegacySqrt；有限负值按 0 钳制。
			Output.LongitudinalCoefficient = std::isfinite(CustomOutput.LongitudinalCoefficient)
				? CustomOutput.LongitudinalCoefficient
				: Legacy.LongitudinalCoefficient;
			Output.LateralCoefficient = std::isfinite(CustomOutput.LateralCoefficient)
				? CustomOutput.LateralCoefficient
				: Legacy.LateralCoefficient;
			Output.StaticScale = std::isfinite(CustomOutput.StaticScale)
				? CustomOutput.StaticScale
				: Legacy.StaticScale;
			return FrictionFinalizeOutput(Output);
		}

		double LongCoefficient = 0.0;
		double LatCoefficient = 0.0;
		switch (Mode)
		{
		case ECirrovaFrictionCombine::LegacySqrt:
			return FrictionCombineLegacySqrt(Sanitized);
		case ECirrovaFrictionCombine::SqrtProduct:
			LongCoefficient = std::sqrt(std::max(GroundFriction * TireLong, 0.0));
			LatCoefficient = std::sqrt(std::max(GroundFriction * TireLat, 0.0));
			break;
		case ECirrovaFrictionCombine::Multiply:
			LongCoefficient = GroundFriction * TireLong;
			LatCoefficient = GroundFriction * TireLat;
			break;
		case ECirrovaFrictionCombine::Minimum:
			LongCoefficient = std::min(GroundFriction, TireLong);
			LatCoefficient = std::min(GroundFriction, TireLat);
			break;
		case ECirrovaFrictionCombine::Maximum:
			LongCoefficient = std::max(GroundFriction, TireLong);
			LatCoefficient = std::max(GroundFriction, TireLat);
			break;
		case ECirrovaFrictionCombine::Average:
			LongCoefficient = 0.5 * (GroundFriction + TireLong);
			LatCoefficient = 0.5 * (GroundFriction + TireLat);
			break;
		default:
			return FrictionCombineLegacySqrt(Sanitized);
		}

		FCirrovaFrictionCombineOutput Output;
		Output.LongitudinalCoefficient = static_cast<float>(LongCoefficient);
		Output.LateralCoefficient = static_cast<float>(LatCoefficient);
		Output.StaticScale = static_cast<float>(StaticScale);
		return FrictionFinalizeOutput(Output);
	}

	FCirrovaTireMaxImpulseOutput FCirrovaDefaultTireMaxImpulsePolicy::Evaluate(
		const FCirrovaTireMaxImpulseInput& Input
	) const
	{
		auto Sanitize = [](const float Value)
		{
			if (!std::isfinite(Value) || Value <= 0.0f) { return 0.0f; }
			return Value;
		};
		FCirrovaTireMaxImpulseOutput Output;
		Output.LongitudinalForceLimitN = Sanitize(Input.ModelLongitudinalForceLimitN);
		Output.LateralForceLimitN = Sanitize(Input.ModelLateralForceLimitN);
		return Output;
	}
}
