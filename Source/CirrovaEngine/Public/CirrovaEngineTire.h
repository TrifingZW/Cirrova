#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

namespace CirrovaEngine
{
	/** 低速侧向阻尼的参考速度（m/s）。 */
	constexpr float LowSpeedReference = 1.0f;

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
	};
}
