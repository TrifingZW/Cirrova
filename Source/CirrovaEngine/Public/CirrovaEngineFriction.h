#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

#include <cstdint>

namespace CirrovaEngine
{
	/** 地面/轮胎摩擦系数合成策略。 */
	enum class ECirrovaFrictionCombine : uint8_t
	{
		/** 轮胎系数 × sqrt(地面系数)，静态项 sqrt(静态/动态)。 */
		TireTimesGroundRoot = 0,
		/** sqrt(地面系数 × 轮胎系数)（Jolt 默认语义）。 */
		SqrtProduct = 1,
		/** 地面系数 × 轮胎系数。 */
		Multiply = 2,
		/** 两系数取较小值。 */
		Minimum = 3,
		/** 两系数取较大值。 */
		Maximum = 4,
		/** 两系数算术平均。 */
		Average = 5,
		/** 调用纯策略对象；空指针回退 TireTimesGroundRoot。 */
		Custom = 6,
	};

	/** 摩擦合成输入（逐轮解析后的纯 POD）。 */
	struct CIRROVAENGINE_API FCirrovaFrictionCombineInput
	{
		float GroundFriction = 1.0f;
		float GroundStaticFriction = 1.0f;
		float TireLongitudinalCoefficient = 1.0f;
		float TireLateralCoefficient = 1.0f;
		float StaticScale = 1.0f;
		uint64_t GroundSurfaceStableKey = 0;
		int32_t WheelIndex = 0;
	};

	/** 摩擦合成输出：最终纵向/侧向附着系数与静态缩放。 */
	struct CIRROVAENGINE_API FCirrovaFrictionCombineOutput
	{
		float LongitudinalCoefficient = 0.0f;
		float LateralCoefficient = 0.0f;
		float StaticScale = 1.0f;
	};

	/** 自定义摩擦合成纯策略接口（必须无状态/线程安全，禁止访问 UObject/UWorld/蓝图）。 */
	class CIRROVAENGINE_API ICirrovaFrictionCombinePolicy
	{
	public:
		virtual ~ICirrovaFrictionCombinePolicy() = default;
		virtual FCirrovaFrictionCombineOutput Combine(const FCirrovaFrictionCombineInput& Input) const = 0;
	};

	/**
	 * 按策略合成摩擦系数。
	 * - 输入先清洗：地面动态系数为有限非负（上限 2，非法回退 1）；地面静态系数非法回退清洗后的地面动态系数（上限 2）；
	 *   轮胎系数非有限或负值按 0，StaticScale 非法回退 1；
	 * - TireTimesGroundRoot：纵向 = TireLong·sqrt(Ground)，横向 = TireLat·sqrt(Ground)，
	 * StaticScale = StaticScale·sqrt(GroundStatic/Ground)（Ground≈0 时静态比回退 1），
	 * 与既有 MakeTireModel/ComputeLateralFrictionCoefficient 数值一致；
	 * - 其余枚举按名称公式；所有模式均保留地面静态比（同 TireTimesGroundRoot 规则）；
	 * - 输出统一钳制到 [0, 2]，非有限回退 0（Custom 输出的非有限字段回退 TireTimesGroundRoot）；
	 * - Custom 且策略为空指针时回退 TireTimesGroundRoot。
	 */
	CIRROVAENGINE_API FCirrovaFrictionCombineOutput CombineFriction(
		ECirrovaFrictionCombine Mode,
		const FCirrovaFrictionCombineInput& Input,
		const ICirrovaFrictionCombinePolicy* Custom = nullptr
	);

	/** 每轮轮胎最大冲量/力限策略输入（SI 单位）。 */
	struct CIRROVAENGINE_API FCirrovaTireMaxImpulseInput
	{
		int32_t WheelIndex = 0;
		float DeltaTime = 0.0f;
		float NormalLoadN = 0.0f;
		/** 悬挂法向冲量 λ = NormalLoadN × DeltaTime（N·s）。 */
		float SuspensionImpulseNs = 0.0f;
		float CombinedLongitudinalFriction = 0.0f;
		float CombinedLateralFriction = 0.0f;
		float LongitudinalSlipRatio = 0.0f;
		float LateralSlipAngleRad = 0.0f;
		float ModelLongitudinalForceLimitN = 0.0f;
		float ModelLateralForceLimitN = 0.0f;
		float ModelStaticLongitudinalForceLimitN = 0.0f;
		float ModelStaticLateralForceLimitN = 0.0f;
		bool bBraking = false;
		uint64_t GroundSurfaceKey = 0;
	};

	/** 每轮最终有效纵/侧向力限（N）。 */
	struct CIRROVAENGINE_API FCirrovaTireMaxImpulseOutput
	{
		float LongitudinalForceLimitN = 0.0f;
		float LateralForceLimitN = 0.0f;
	};

	/** 轮胎最大冲量/力限纯策略接口（无状态/线程安全）。 */
	class CIRROVAENGINE_API ICirrovaTireMaxImpulsePolicy
	{
	public:
		virtual ~ICirrovaTireMaxImpulsePolicy() = default;
		virtual FCirrovaTireMaxImpulseOutput Evaluate(const FCirrovaTireMaxImpulseInput& Input) const = 0;
	};

	/** 默认策略：回显模型有效纵/侧向力限（非有限/负值清洗为 0）。 */
	class CIRROVAENGINE_API FCirrovaDefaultTireMaxImpulsePolicy final : public ICirrovaTireMaxImpulsePolicy
	{
	public:
		FCirrovaTireMaxImpulseOutput Evaluate(const FCirrovaTireMaxImpulseInput& Input) const override;
	};
}
