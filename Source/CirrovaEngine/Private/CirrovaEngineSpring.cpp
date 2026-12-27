#include "CirrovaEngineSpring.h"

#include <algorithm>
#include <cmath>

namespace CirrovaEngine
{
	namespace
	{
		constexpr double SpringPi = 3.14159265358979323846;

		bool SpringIsFiniteNonNegative(const float Value)
		{
			return std::isfinite(Value) && Value >= 0.0f;
		}
	}

	bool FCirrovaSpringSettings::Validate(std::string* OutError) const
	{
		auto Fail = [OutError](const char* Message)
		{
			if (OutError != nullptr) { *OutError = Message; }
			return false;
		};

		switch (Mode)
		{
		case ECirrovaSpringMode::RawStiffnessDamping:
			if (!SpringIsFiniteNonNegative(StiffnessNPerM))
			{
				return Fail("弹簧原始刚度必须为有限且非负值。");
			}
			if (!SpringIsFiniteNonNegative(DampingNsPerM))
			{
				return Fail("弹簧原始阻尼必须为有限且非负值。");
			}
			break;
		case ECirrovaSpringMode::FrequencyAndDamping:
			if (!std::isfinite(FrequencyHz) || FrequencyHz <= 0.0f)
			{
				return Fail("弹簧频率必须为有限正数。");
			}
			if (!SpringIsFiniteNonNegative(DampingRatio))
			{
				return Fail("弹簧阻尼比必须为有限且非负值。");
			}
			break;
		case ECirrovaSpringMode::MassNormalizedStiffnessAndDamping:
			if (!std::isfinite(StiffnessPerMass) || StiffnessPerMass <= 0.0f)
			{
				return Fail("单位质量刚度必须为有限正数。");
			}
			if (!SpringIsFiniteNonNegative(DampingPerMass))
			{
				return Fail("单位质量阻尼必须为有限且非负值。");
			}
			break;
		default:
			return Fail("弹簧模式无效。");
		}

		if (OutError != nullptr) { OutError->clear(); }
		return true;
	}

	float ComputeEffectiveMassKg(
		const float MassKg,
		const float LocalInverseInertiaKgM2[9],
		const float ForceArmLocalM[3],
		const float AxisLocal[3]
	)
	{
		if (!std::isfinite(MassKg) || MassKg <= 0.0f)
		{
			return 0.0f;
		}
		if (LocalInverseInertiaKgM2 == nullptr || ForceArmLocalM == nullptr || AxisLocal == nullptr)
		{
			return MassKg;
		}

		for (int Index = 0; Index < 9; ++Index)
		{
			if (!std::isfinite(LocalInverseInertiaKgM2[Index])) { return MassKg; }
		}
		for (int Index = 0; Index < 3; ++Index)
		{
			if (!std::isfinite(ForceArmLocalM[Index]) || !std::isfinite(AxisLocal[Index]))
			{
				return MassKg;
			}
		}

		const double Rx = ForceArmLocalM[0];
		const double Ry = ForceArmLocalM[1];
		const double Rz = ForceArmLocalM[2];
		const double Nx = AxisLocal[0];
		const double Ny = AxisLocal[1];
		const double Nz = AxisLocal[2];

		// 力矩臂：r × n。
		const double Cx = Ry * Nz - Rz * Ny;
		const double Cy = Rz * Nx - Rx * Nz;
		const double Cz = Rx * Ny - Ry * Nx;

		// 局部逆惯量矩阵（行主序）乘以 r × n。
		const double Vx = LocalInverseInertiaKgM2[0] * Cx + LocalInverseInertiaKgM2[1] * Cy + LocalInverseInertiaKgM2[2] * Cz;
		const double Vy = LocalInverseInertiaKgM2[3] * Cx + LocalInverseInertiaKgM2[4] * Cy + LocalInverseInertiaKgM2[5] * Cz;
		const double Vz = LocalInverseInertiaKgM2[6] * Cx + LocalInverseInertiaKgM2[7] * Cy + LocalInverseInertiaKgM2[8] * Cz;

		const double RotationalTerm = Cx * Vx + Cy * Vy + Cz * Vz;
		const double InverseMass = 1.0 / static_cast<double>(MassKg);
		const double Denominator = InverseMass + RotationalTerm;
		if (!std::isfinite(Denominator) || Denominator <= 0.0)
		{
			return MassKg;
		}

		const double EffectiveMass = 1.0 / Denominator;
		if (!std::isfinite(EffectiveMass) || EffectiveMass <= 0.0)
		{
			return MassKg;
		}
		const float Result = static_cast<float>(EffectiveMass);
		return std::isfinite(Result) ? Result : MassKg;
	}

	void ConvertSpringToStiffnessDamping(
		const FCirrovaSpringSettings& Settings,
		const float EffectiveMassKg,
		float& OutStiffnessNPerM,
		float& OutDampingNsPerM
	)
	{
		OutStiffnessNPerM = 0.0f;
		OutDampingNsPerM = 0.0f;

		if (Settings.Mode == ECirrovaSpringMode::RawStiffnessDamping)
		{
			// Raw 模式直接使用原值；非法值回退 0。
			if (SpringIsFiniteNonNegative(Settings.StiffnessNPerM))
			{
				OutStiffnessNPerM = Settings.StiffnessNPerM;
			}
			if (SpringIsFiniteNonNegative(Settings.DampingNsPerM))
			{
				OutDampingNsPerM = Settings.DampingNsPerM;
			}
			return;
		}

		if (!std::isfinite(EffectiveMassKg) || EffectiveMassKg <= 0.0f)
		{
			return;
		}
		const double Mass = static_cast<double>(EffectiveMassKg);

		if (Settings.Mode == ECirrovaSpringMode::FrequencyAndDamping)
		{
			if (!std::isfinite(Settings.FrequencyHz) || Settings.FrequencyHz <= 0.0f
				|| !SpringIsFiniteNonNegative(Settings.DampingRatio))
			{
				return;
			}
			const double Omega = 2.0 * SpringPi * static_cast<double>(Settings.FrequencyHz);
			const double Stiffness = Mass * Omega * Omega;
			const double Damping = 2.0 * Mass * static_cast<double>(Settings.DampingRatio) * Omega;
			if (std::isfinite(Stiffness) && Stiffness >= 0.0)
			{
				OutStiffnessNPerM = static_cast<float>(Stiffness);
			}
			if (std::isfinite(Damping) && Damping >= 0.0)
			{
				OutDampingNsPerM = static_cast<float>(Damping);
			}
			if (!std::isfinite(OutStiffnessNPerM)) { OutStiffnessNPerM = 0.0f; }
			if (!std::isfinite(OutDampingNsPerM)) { OutDampingNsPerM = 0.0f; }
			return;
		}

		if (Settings.Mode == ECirrovaSpringMode::MassNormalizedStiffnessAndDamping)
		{
			if (!std::isfinite(Settings.StiffnessPerMass) || Settings.StiffnessPerMass <= 0.0f
				|| !SpringIsFiniteNonNegative(Settings.DampingPerMass))
			{
				return;
			}
			const double Stiffness = Mass * static_cast<double>(Settings.StiffnessPerMass);
			const double Damping = Mass * static_cast<double>(Settings.DampingPerMass);
			if (std::isfinite(Stiffness) && Stiffness >= 0.0)
			{
				OutStiffnessNPerM = static_cast<float>(Stiffness);
			}
			if (std::isfinite(Damping) && Damping >= 0.0)
			{
				OutDampingNsPerM = static_cast<float>(Damping);
			}
			if (!std::isfinite(OutStiffnessNPerM)) { OutStiffnessNPerM = 0.0f; }
			if (!std::isfinite(OutDampingNsPerM)) { OutDampingNsPerM = 0.0f; }
			return;
		}

		// 未知模式：保持 0。
		OutStiffnessNPerM = 0.0f;
		OutDampingNsPerM = 0.0f;
	}

	void ApplySpringGeometryCompensation(
		const float StiffnessNPerM,
		const float DampingNsPerM,
		const bool bEnable,
		const float CosAlpha,
		float& OutStiffness,
		float& OutDamping
	)
	{
		const double Stiffness = std::isfinite(StiffnessNPerM) ? static_cast<double>(StiffnessNPerM) : 0.0;
		const double Damping = std::isfinite(DampingNsPerM) ? static_cast<double>(DampingNsPerM) : 0.0;
		if (!bEnable)
		{
			OutStiffness = static_cast<float>(Stiffness);
			OutDamping = static_cast<float>(Damping);
			return;
		}

		// 非有限 CosAlpha 视为 1（不额外补偿），避免 NaN 传播。
		const double SafeCos = std::isfinite(CosAlpha)
			? std::clamp(static_cast<double>(CosAlpha), 0.1, 1.0)
			: 1.0;
		const double CompensatedStiffness = Stiffness / SafeCos;
		const double CompensatedDamping = Damping / SafeCos;
		OutStiffness = std::isfinite(CompensatedStiffness)
			? static_cast<float>(CompensatedStiffness)
			: 0.0f;
		OutDamping = std::isfinite(CompensatedDamping)
			? static_cast<float>(CompensatedDamping)
			: 0.0f;
		if (!std::isfinite(OutStiffness)) { OutStiffness = 0.0f; }
		if (!std::isfinite(OutDamping)) { OutDamping = 0.0f; }
	}

	FCirrovaSpringLoadParameters ComputeSpringLoadParameters(
		const FCirrovaSpringSettings& Settings,
		const float MassKg,
		const float LocalInverseInertiaKgM2[9],
		const float ForceArmLocalM[3],
		const float AxisLocal[3],
		const bool bEnableGeometryCompensation,
		const float CosAlpha
	)
	{
		FCirrovaSpringLoadParameters Result;
		Result.EffectiveMassKg = ComputeEffectiveMassKg(
			MassKg,
			LocalInverseInertiaKgM2,
			ForceArmLocalM,
			AxisLocal
		);

		float RawStiffness = 0.0f;
		float RawDamping = 0.0f;
		ConvertSpringToStiffnessDamping(Settings, Result.EffectiveMassKg, RawStiffness, RawDamping);
		ApplySpringGeometryCompensation(
			RawStiffness,
			RawDamping,
			bEnableGeometryCompensation,
			CosAlpha,
			Result.StiffnessNPerM,
			Result.DampingNsPerM
		);

		Result.bValid = std::isfinite(Result.EffectiveMassKg)
			&& std::isfinite(Result.StiffnessNPerM)
			&& std::isfinite(Result.DampingNsPerM);
		return Result;
	}
}
