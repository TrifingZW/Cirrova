#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

#include <string>
#include <vector>

#include "CirrovaEngineCurve.h"

namespace CirrovaEngine
{
	/**
	 * 采样轮胎 μ 曲线：X 为绝对值（滑移率或侧偏角 deg），Y 视为 μ 并钳制 [0,2]。
	 * 曲线为空指针/空曲线/X 非有限时返回 FallbackMu（非有限或负值回退 0，不做上限钳制以保持旧系数行为）。
	 */
	CIRROVAENGINE_API float EvaluateTireFrictionCurve(
		const FCirrovaCurve1D* Curve,
		float AbsX,
		float FallbackMu
	);
	/** 低速侧向阻尼的参考速度（m/s）。 */
	constexpr float LowSpeedReference = 1.0f;

	/** 侧向滑移曲线点：AngleDeg 为侧偏角（deg），ForceN 为该角度下的带符号侧向力（N）。 */
	struct FCirrovaSlipPoint
	{
		float AngleDeg = 0.0f;
		float ForceN = 0.0f;
	};

	/**
	 * 校验侧向滑移曲线：角度严格升序且不重复、角度与力值均有限。
	 * 空曲线合法（回退线性侧偏刚度模型）；失败时写入可读原因并返回 false。
	 */
	CIRROVAENGINE_API bool ValidateSlipGraph(
		const std::vector<FCirrovaSlipPoint>& Graph,
		std::string* OutError = nullptr
	);

	/** 轮胎坐标系下的合力与车轮反作用。 */
	struct FTireForces
	{
		float Longitudinal = 0.0f;
		float Lateral = 0.0f;
		/** 摩擦对车轮的反作用力矩（N·m），不含滚动阻力。 */
		float WheelTorque = 0.0f;

		bool operator==(const FTireForces& Other) const
		{
			return Longitudinal == Other.Longitudinal && Lateral == Other.Lateral && WheelTorque == Other.WheelTorque;
		}
	};

	/** 约束式耦合所需的力界与外部力。 */
	struct FTireConstraint
	{
		/** 纵向动摩擦上限（N），摩擦椭圆长轴界。 */
		float LongitudinalLimit = 0.0f;
		/** 侧向动摩擦上限（N），摩擦椭圆短轴界。 */
		float LateralLimit = 0.0f;
		/** 纵向静摩擦上限（N），低速/静止时使用。 */
		float StaticLongitudinalLimit = 0.0f;
		/** 侧向静摩擦上限（N），低速/静止时使用。 */
		float StaticLateralLimit = 0.0f;
		/** 侧向力（N），正侧偏角产生负向力，已按侧向动摩擦界裁剪。 */
		float LateralForce = 0.0f;
		/** 滚动阻力（N），逆向地面速度，不产生车轮反作用。 */
		float RollingForce = 0.0f;

		bool operator==(const FTireConstraint& Other) const
		{
			return LongitudinalLimit == Other.LongitudinalLimit && LateralLimit == Other.LateralLimit
				&& StaticLongitudinalLimit == Other.StaticLongitudinalLimit
				&& StaticLateralLimit == Other.StaticLateralLimit
				&& LateralForce == Other.LateralForce
				&& RollingForce == Other.RollingForce;
		}
	};

	/** 车轮运动状态：轮胎冲量解的输入。 */
	struct FWheelMotion
	{
		/** 车轮角速度（rad/s）。 */
		float AngularVelocity = 0.0f;
		/** 接触点纵向速度（m/s）。 */
		float GroundSpeed = 0.0f;
		/** 车轮滚动半径（m），须为正。 */
		float Radius = 0.0f;
		/** 车轮转动惯量（kg·m²），须为正。 */
		float Inertia = 0.0f;
	};

	/** 轮胎模型参数：纵向与侧向使用独立附着系数，合力受摩擦椭圆约束。 */
	struct CIRROVAENGINE_API FTireModel
	{
		float FrictionCoefficient = 0.0f;
		float LateralFrictionCoefficient = 0.0f;
		float LateralStiffness = 0.0f;
		float LoadSensitivity = 0.0f;
		float ReferenceLoad = 4000.0f;
		float RollingResistance = 0.0f;
		float StaticFrictionScale = 1.0f;
		/** 侧向力-侧偏角曲线（deg→N）；空时使用 -LateralStiffness * slipAngle 线性模型。 */
		std::vector<FCirrovaSlipPoint> LateralSlipGraph;
		/** 曲线输出倍率（≥0，非有限按 1）；仅作用于曲线模式。 */
		float LateralSlipGraphMultiplier = 1.0f;
		/** 侧偏角限幅（deg），0 表示不限制；>0 时在线性/曲线采样前限制侧偏角幅值。 */
		float SlipAngleLimitDeg = 0.0f;
		/** 摩擦椭圆饱和时的附着缩减系数，钳制 [0,1]；1 表示不衰减（旧行为）。 */
		float SlipModifier = 1.0f;
		/**
		 * 可选纵向 μ 曲线（X=|滑移率|，Y=μ 并钳制 [0,2]）；由宿主 Settings 持有，纯模型不拷贝/不分配。
		 * 空指针或空曲线时完全保持旧摩擦系数行为。
		 */
		const FCirrovaCurve1D* LongitudinalFrictionCurve = nullptr;
		/**
		 * 可选侧向 μ 曲线（X=|侧偏角| deg，Y=μ 并钳制 [0,2]）；空时保持旧模型。
		 * 侧向力优先级：LateralSlipGraph > LateralFrictionCurve > 线性 LateralStiffness。
		 */
		const FCirrovaCurve1D* LateralFrictionCurve = nullptr;

		/** 纵/侧向附着系数相同，载荷敏感、静摩擦放大与滚动阻力关闭。 */
		static FTireModel New(const float FrictionCoefficient, const float LateralStiffness)
		{
			FTireModel Model;
			Model.FrictionCoefficient = FrictionCoefficient;
			Model.LateralFrictionCoefficient = FrictionCoefficient;
			Model.LateralStiffness = LateralStiffness;
			return Model;
		}

		/** 冲量解：纵向目标速度对齐、侧向刚度与低速阻尼、摩擦椭圆裁剪并叠加滚动阻力。 */
		FTireForces ImpulseForces(
			FWheelMotion Motion,
			float SlipAngle,
			float LateralSpeed,
			float NormalForce,
			float DeltaTime
		) const;

		/** 约束式耦合：输出四轴摩擦界、侧向力与滚动阻力；纵向由宿主求解器对齐。 */
		FTireConstraint ConstraintForces(
			float GroundSpeed,
			float SlipAngle,
			float LateralSpeed,
			float NormalForce
		) const;

		/**
		 * 约束式耦合的饱和预测版本：先按 ConstraintForces 计算，再以 Motion 的角速度/惯量/半径预测
		 * 纵向需求 FxDemand = Inertia * (AngularVelocity * Radius - GroundSpeed) / (Radius² * DeltaTime)，
		 * 将 FxDemand 钳制到纵向动摩擦界后与裁剪前的侧向目标组成归一化椭圆距离 u。
		 * 当 u > 1 且 SlipModifier < 1 时，将输出各摩擦界（含静摩擦界）乘以 SlipModifier。
		 * Motion 的半径/惯量/时间或角速度无效时 FxDemand 按 0 处理；其余字段与 ConstraintForces 一致。
		 */
		FTireConstraint ConstraintForcesWithMotion(
			const FWheelMotion& Motion,
			float SlipAngle,
			float LateralSpeed,
			float NormalForce,
			float DeltaTime
		) const;
	};
}
