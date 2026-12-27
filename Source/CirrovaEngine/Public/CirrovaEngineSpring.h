#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

#include <cstdint>
#include <string>

namespace CirrovaEngine
{
	/** 弹簧参数化模式。 */
	enum class ECirrovaSpringMode : uint8_t
	{
		/** 直接使用 StiffnessNPerM / DampingNsPerM（与既有 SuspensionStiffness/Damping 一一对应）。 */
		RawStiffnessDamping = 0,
		/** 使用 FrequencyHz（>0）与 DampingRatio（≥0，1 为临界阻尼）。 */
		FrequencyAndDamping = 1,
		/** 使用单位质量刚度 StiffnessPerMass（1/s²，>0）与阻尼 DampingPerMass（1/s，≥0）。 */
		MassNormalizedStiffnessAndDamping = 2,
	};

	/** 弹簧参数设置；默认 Raw 模式以保持旧行为。 */
	struct CIRROVAENGINE_API FCirrovaSpringSettings
	{
		ECirrovaSpringMode Mode = ECirrovaSpringMode::RawStiffnessDamping;
		/** 原始刚度（N/m，≥0）。 */
		float StiffnessNPerM = 0.0f;
		/** 原始阻尼（N·s/m，≥0）。 */
		float DampingNsPerM = 0.0f;
		/** 频率（Hz，>0）。 */
		float FrequencyHz = 0.0f;
		/** 阻尼比（≥0）。 */
		float DampingRatio = 0.0f;
		/** 单位质量刚度（1/s²，>0）。 */
		float StiffnessPerMass = 0.0f;
		/** 单位质量阻尼（1/s，≥0）。 */
		float DampingPerMass = 0.0f;

		/** 按当前模式校验字段：有限、范围合法；失败写入中文原因并返回 false。 */
		bool Validate(std::string* OutError = nullptr) const;
	};

	/**
	 * 计算弹簧力作用点的有效质量（kg）：
	 * m_eff = 1 / (1/m + (r×n)ᵀ I⁻¹ (r×n))。
	 *
	 * @param MassKg 刚体质量（kg，需有限且 >0，否则返回 0）。
	 * @param LocalInverseInertiaKgM2 局部逆惯量矩阵（3×3 行主序，1/(kg·m²)）。
	 * @param ForceArmLocalM 力作用点相对质心的局部偏移 r（m）。
	 * @param AxisLocal 弹簧轴向单位向量 n（局部坐标）。
	 * 逆惯量/偏移/轴向非有限或分母非有限/非正时回退 MassKg；中间使用 double。
	 */
	CIRROVAENGINE_API float ComputeEffectiveMassKg(
		float MassKg,
		const float LocalInverseInertiaKgM2[9],
		const float ForceArmLocalM[3],
		const float AxisLocal[3]
	);

	/**
	 * 按模式换算为刚度（N/m）与阻尼（N·s/m）：
	 * - Raw：直接使用原始值；
	 * - FrequencyAndDamping：ω=2πf，k=m_eff·ω²，c=2·m_eff·ζ·ω；
	 * - MassNormalized：k=m_eff·StiffnessPerMass，c=m_eff·DampingPerMass。
	 * 非法输入或结果非有限时回退 0（保持有限值）。
	 */
	CIRROVAENGINE_API void ConvertSpringToStiffnessDamping(
		const FCirrovaSpringSettings& Settings,
		float EffectiveMassKg,
		float& OutStiffnessNPerM,
		float& OutDampingNsPerM
	);

	/**
	 * 悬挂几何夹角补偿：启用时将刚度与阻尼除以 clamp(CosAlpha, 0.1, 1)；
	 * 未启用时原样复制（仅做非有限保护）。结果保证有限。
	 */
	CIRROVAENGINE_API void ApplySpringGeometryCompensation(
		float StiffnessNPerM,
		float DampingNsPerM,
		bool bEnable,
		float CosAlpha,
		float& OutStiffness,
		float& OutDamping
	);

	/** 合并结果：有效质量 + 换算刚度/阻尼 + 可选几何补偿。 */
	struct CIRROVAENGINE_API FCirrovaSpringLoadParameters
	{
		float EffectiveMassKg = 0.0f;
		float StiffnessNPerM = 0.0f;
		float DampingNsPerM = 0.0f;
		bool bValid = false;
	};

	/** 依次执行有效质量、模式换算与可选几何补偿的便捷组合。 */
	CIRROVAENGINE_API FCirrovaSpringLoadParameters ComputeSpringLoadParameters(
		const FCirrovaSpringSettings& Settings,
		float MassKg,
		const float LocalInverseInertiaKgM2[9],
		const float ForceArmLocalM[3],
		const float AxisLocal[3],
		bool bEnableGeometryCompensation,
		float CosAlpha
	);
}
