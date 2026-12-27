#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

#include <string>
#include <vector>

namespace CirrovaEngine
{
	/**
	 * 摩托车倾角辅助配置。
	 * 默认值与范围校验按字段定义；bEnabled=false 时运行态不进入路径。
	 */
	struct CIRROVAENGINE_API FCirrovaLeanAssistSettings
	{
		bool bEnabled = false;
		bool bEnableLeanController = true;
		/** 最大倾角（deg，范围 (0, 89]）。 */
		float MaxLeanAngleDeg = 45.0f;
		/** 倾角弹簧刚度（N·m/rad，≥0）。 */
		float LeanSpringConstant = 5000.0f;
		/** 倾角弹簧阻尼（N·m·s/rad，≥0）。 */
		float LeanSpringDamping = 1000.0f;
		/** 积分系数（N·m/(rad·s)，≥0）。 */
		float LeanSpringIntegrationCoefficient = 0.0f;
		/** 积分衰减率（1/s，≥0）。 */
		float LeanSpringIntegrationCoefficientDecay = 4.0f;
		/** 每步平滑因子（[0,1]，兼容旧 Jolt 语义）。 */
		float LeanSmoothingFactor = 0.8f;
		/** 平滑时间常数（s，≥0；>0 时用 exp(-dt/tau) 替代因子）。 */
		float LeanSmoothingTimeConstant = 0.0f;
		bool bEnableLeanSteeringLimit = true;
		/** 限幅安全倍率（(0,1]，1 = 不额外收紧）。 */
		float LeanSteeringLimitSafety = 1.0f;
		/** 总辅助力矩上限（N·m，0 = 不限制，≥0）。 */
		float MaxLeanAssistTorqueNm = 0.0f;
		/** 轴距覆盖（cm，0 = 由轮挂点测量，≥0）。 */
		float LeanWheelBaseOverrideCm = 0.0f;

		/** 校验字段有限且满足范围；失败写入中文原因并返回 false。 */
		bool Validate(std::string* OutError = nullptr) const;
	};

	/**
	 * 倾角目标平滑因子 s（[0,1]）：
	 * - LeanSmoothingTimeConstant > 0：dt 有限且 >0 时 s = exp(-dt/tau)，否则 s=1（不变）；
	 * - 否则 s = clamp(LeanSmoothingFactor, 0, 1)，非有限回退 1。
	 */
	CIRROVAENGINE_API float ComputeLeanSmoothingFactor(
		const FCirrovaLeanAssistSettings& Settings,
		float DeltaTime
	);

	/**
	 * 由重力向量派生世界 Up（公用）：WorldUp = normalize(-Gravity)。
	 * |Gravity| < 1e-4 或非有限时保持 PreviousWorldUp；上一值也无效/零时回退 (0,0,1)。
	 * 允许 PreviousWorldUp 与 OutWorldUp 指向同一数组。
	 */
	CIRROVAENGINE_API void ComputeWorldUpFromGravity(
		const float GravityMps2[3],
		const float PreviousWorldUp[3],
		float OutWorldUp[3]
	);

	/** 摩托车倾角目标计算所需的单轮上一物理步数据（SI：N·s）。 */
	struct CIRROVAENGINE_API FCirrovaLeanWheelSample
	{
		bool bInContact = false;
		float ContactNormal[3] = { 0.0f, 0.0f, 1.0f };
		float ContactLateral[3] = { 1.0f, 0.0f, 0.0f };
		/** 上一物理步悬挂法向冲量 λ_susp = NormalLoadN × dt（N·s）。 */
		float SuspensionImpulseNs = 0.0f;
		/** 上一物理步带符号侧向轮胎冲量 λ_lat（N·s）。 */
		float LateralImpulseNs = 0.0f;
	};

	/**
	 * 计算目标倾角：
	 * - Raw = Σ_接触轮 [n_i·λ_susp_i + lateral_i·λ_lat_i]，无接触或 |Raw|<1e-6 时 Raw=WorldUp；
	 * - 平滑 Target = normalize(s·PrevTarget + (1-s)·normalize(Raw))；
	 * - 去除前进方向分量并归一化；
	 * - 以 Forward 为轴比较世界 Up 侧向分量，|φ|>MaxLean 时钳制到 ±MaxLean（atan2/Rodrigues 实现）。
	 *
	 * OutIntegralRadS 为积分状态（rad·s）：
	 * - 若额外提供 VehicleUp（非空）且 bAddIntegration=true 且控制器启用、dt 有效：
	 * 先累加 LeanAngleError·dt，再在 bAllWheelsGrounded=false 时乘 exp(-decay·dt)（见 UpdateLeanIntegralRadS）；
	 * - 否则不做累加/衰减，仅做有限性清洗（非有限值按 0）。
	 */
	CIRROVAENGINE_API void ComputeLeanTarget(
		const FCirrovaLeanAssistSettings& Settings,
		const float WorldUp[3],
		const float Forward[3],
		const std::vector<FCirrovaLeanWheelSample>& Wheels,
		const float PrevTarget[3],
		float DeltaTime,
		float OutTarget[3],
		float& OutIntegralRadS,
		bool bAddIntegration = true,
		const float VehicleUp[3] = nullptr,
		bool bAllWheelsGrounded = true
	);

	/** 便捷重载：只计算目标倾角，不更新积分（等价于 OutIntegral=0、bAddIntegration=false）。 */
	inline void ComputeLeanTarget(
		const FCirrovaLeanAssistSettings& Settings,
		const float WorldUp[3],
		const float Forward[3],
		const std::vector<FCirrovaLeanWheelSample>& Wheels,
		const float PrevTarget[3],
		const float DeltaTime,
		float OutTarget[3]
	)
	{
		float UnusedIntegral = 0.0f;
		ComputeLeanTarget(
			Settings,
			WorldUp,
			Forward,
			Wheels,
			PrevTarget,
			DeltaTime,
			OutTarget,
			UnusedIntegral,
			false,
			nullptr,
			true
		);
	}

	/**
	 * 带符号倾角误差（rad）：d = atan2(dot(cross(u, Target), f), dot(u, Target))。
	 * dot 与 cross·f 均接近 0 或输入无效时返回 0。
	 */
	CIRROVAENGINE_API float ComputeLeanAngleErrorRad(
		const float VehicleUp[3],
		const float Forward[3],
		const float Target[3]
	);

	/**
	 * 更新倾角积分（rad·s，控制器启用时）：
	 * - 先累加 Integral += ErrorRad · dt；
	 * - 非全轮接地时 Integral *= exp(-decay·dt)（帧率无关）；
	 * 误差/dt 非有限或 dt<=0 时不更新；结果保证有限。
	 */
	CIRROVAENGINE_API void UpdateLeanIntegralRadS(
		const FCirrovaLeanAssistSettings& Settings,
		float ErrorRad,
		float DeltaTime,
		bool bAllWheelsGrounded,
		float& InOutIntegralRadS
	);

	/**
	 * 计算倾角辅助力矩与角冲量：
	 * τ_total = K_s·d - K_d·dot(ω, f) + K_i·Integral（N·m）；
	 * MaxLeanAssistTorqueNm > 0 时钳制 |τ_total|；角冲量 J_ang = τ_total·dt 沿 Forward 输出。
	 * 仅当 bEnableLeanController 且 bAllWheelsGrounded 且 dt>0 时激活；否则输出 0、bActive=false。
	 */
	CIRROVAENGINE_API void ComputeLeanAssistImpulse(
		const FCirrovaLeanAssistSettings& Settings,
		const float VehicleUp[3],
		const float Forward[3],
		const float Target[3],
		const float AngularVelocity[3],
		float LeanIntegralRadS,
		float DeltaTime,
		float OutAngularImpulseNmS[3],
		float& OutTorqueNm,
		bool& bActive,
		bool bAllWheelsGrounded = true
	);

	/**
	 * 倾角限转向（rad）：
	 * ω_base = L·tan(MaxLean)·|g|；
	 * 当 v² > 1e-6 且 cos_caster > 1e-6 时
	 * max_steer = asin(clamp(ω_base / (v²·cos_caster) · Safety, -1, 1))；
	 * 否则返回 π/2（不额外限制）。仅当结果小于 π/2 时 bLimited=true。
	 * 无效轴距/非有限输入回退 π/2 且 bLimited=false。
	 */
	CIRROVAENGINE_API float ComputeLeanSteeringLimitRad(
		float WheelBaseM,
		float MaxLeanAngleRad,
		float GravityMps2,
		float SpeedMps,
		float CosCaster,
		float Safety,
		bool& bLimited
	);

	/**
	 * 前叉/转向轴与局部 Up 的夹角余弦：clamp(dot(normalize(SteeringAxisLocal), normalize(LocalUp)), 0, 1)。
	 * 输入无效/零向量时返回 0（运行时据此禁用限幅）。
	 */
	CIRROVAENGINE_API float ComputeLeanCasterCos(
		const float SteeringAxisLocal[3],
		const float LocalUp[3]
	);

	/**
	 * 由轮挂点本地前向投影（cm）计算轴距（m）：max-min；有效点不足或极差非正时返回 0。
	 */
	CIRROVAENGINE_API float ComputeLeanWheelBaseM(
		const std::vector<float>& WheelMountForwardCm
	);
}
