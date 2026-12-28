#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

#include <cstdint>

namespace CirrovaEngine
{
	/** 翼面类型：固定翼/机翼/方向舵/升降舵（控制输入选择由调用方按类型给出）。 */
	enum class ECirrovaAerofoilType : uint8_t
	{
		Fixed = 0,
		Wing = 1,
		Rudder = 2,
		Elevator = 3,
	};

	/** 翼面气动参数（SI：m²、deg、m、kg/m³）。 */
	struct FAerofoilParams
	{
		ECirrovaAerofoilType Type = ECirrovaAerofoilType::Fixed;
		float AreaM2 = 5.0f;
		float CamberDeg = 0.0f;
		float MaxControlAngleDeg = 30.0f;
		float StallAngleDeg = 16.0f;
		float LiftMultiplier = 1.0f;
		float DragMultiplier = 1.0f;
		float ChordM = 1.0f;
		float AirDensityKgM3 = 1.225f;
		bool bAlwaysActive = false;
	};

	/** 翼面局部输入：速度（m/s）、力轴单位向量（本地）、触发层级 [0,1] 与控制输入 [-1,1]。 */
	struct FAerofoilInput
	{
		float LocalVelocityMps[3] = { 0.0f, 0.0f, 0.0f };
		float ForceAxisLocal[3] = { 1.0f, 0.0f, 0.0f };
		float TriggerLevel = 0.0f;
		/** 已由调用方按类型选定的控制输入：Wing←Roll、Rudder←Yaw、Elevator←Pitch。 */
		float ControlInput = 0.0f;
	};

	/** 翼面局部结果：力（N）、升力中心沿本地 X 轴偏移（m）、控制角与攻角（deg）。 */
	struct FAerofoilResult
	{
		float LocalForceN[3] = { 0.0f, 0.0f, 0.0f };
		float LocalCenterShiftM = 0.0f;
		float ControlAngleDeg = 0.0f;
		float AngleOfAttackDeg = 0.0f;
		bool bApplied = false;
	};

	/**
	 * 计算翼面局部气动力（SI）：
	 * - Gate = bAlwaysActive ? 1 : clamp(TriggerLevel,0,1)；控制角始终输出；
	 * - Airflow = -normalize(LocalVelocity)，AoA = asin(dot(ForceAxis, Airflow))；
	 * - Cl = |Total| > 2*Stall ? 0 : 2*sin((Total/Stall)*π/2)，Total = AoA+Camber+Control；
	 * - Cd = (0.05 + ((AoA_folded + Control)/(Stall + |Control|))²) * DragMultiplier；
	 * - F_local = ForceAxis * (q*Area*Cl*Gate) + Airflow * (q*Area*Cd*Gate)，q = 0.5*rho*V²；
	 * - Wing 中心偏移（m）= 基准 cm 偏移 * ChordM * 0.01。
	 * 非有限参数或参与计算的输入（bAlwaysActive 开启时不校验 TriggerLevel）、零面积/零密度/零速或非法失速角
	 * 返回零力与 bApplied=false（仍输出控制角）。
	 */
	CIRROVAENGINE_API FAerofoilResult EvaluateAerofoil(
		const FAerofoilParams& Params,
		const FAerofoilInput& Input
	);

	/** 推进器参数（SI：N、deg、m/s）。 */
	struct FThrusterParams
	{
		float ThrustN = 0.0f;
		float MaxThrustN = 0.0f;
		bool bUseThrottle = false;
		float BoostMultiplier = 2.0f;
		bool bSteeringEnabled = false;
		float MaxSteeringAngleDeg = 0.0f;
		float SteeringForceEffect = 1.0f;
		float MaxSpeedMps = 0.0f;
		/** 仅供模块动画倍率使用；纯模型方向/推力不缩放。 */
		float AnimationMultiplier = 1.0f;
	};

	/** 推进器输入：触发层级/布尔、油门、Boost、矢量转向与车速。 */
	struct FThrusterInput
	{
		float TriggerLevel = 0.0f;
		bool bTriggered = false;
		float Throttle = 0.0f;
		float Boost = 0.0f;
		float Steering = 0.0f;
		float VehicleSpeedMps = 0.0f;
	};

	/** 推进器局部结果：本地力方向/力向量（N）、推力幅值（N）与转向角（deg）。 */
	struct FThrusterResult
	{
		float LocalDirection[3] = { 1.0f, 0.0f, 0.0f };
		float LocalForceN[3] = { 0.0f, 0.0f, 0.0f };
		float ThrustN = 0.0f;
		float SteerAngleDeg = 0.0f;
		float EffectiveAngleDeg = 0.0f;
		bool bApplied = false;
	};

	/**
	 * 计算推进器局部推力与转向方向（本地 +X 绕 +Z 旋转）：
	 * - 旧模式（bUseThrottle=false）：Base=ThrustN，Gate=(bTriggered ? 1 : 0)；
	 * - 油门模式（bUseThrottle=true）：Base=MaxThrustN*clamp(Throttle,0,1)，Gate=clamp(TriggerLevel,0,1)；
	 * - BoostFactor = 1 + clamp(Boost,0,1)*BoostMultiplier；
	 * - Thrust = Base*Gate*BoostFactor，MaxSpeedMps>0 时再乘 clamp((MaxSpeedMps-Speed)/MaxSpeedMps,0,1)；
	 * - SteerAngle = bSteeringEnabled ? clamp(Steering,-1,1)*MaxSteeringAngleDeg : 0；
	 *   EffectiveAngle = SteerAngle * SteeringForceEffect；方向 = (cos, sin, 0)（绕本地 Z）。
	 * 非有限推力相关输入使推力按 0；非法转向参数按 0 角处理。
	 */
	CIRROVAENGINE_API FThrusterResult EvaluateThruster(
		const FThrusterParams& Params,
		const FThrusterInput& Input
	);

	/** 底盘本地阻力计算结果。 */
	struct FChassisDragResult
	{
		float LocalForceN[3] = { 0.0f, 0.0f, 0.0f };
		bool bApplied = false;
	};

	/**
	 * 底盘本地阻力：Drag = -normalize(V) * 0.5*rho*|V|²*Cd*Area，
	 * X/Y 分量分别乘 XAxisMultiplier/YAxisMultiplier，Z 不缩放。
	 * 速度 <= MinSpeedMps、参数非有限/非正（密度、Cd、面积）或倍率非有限时返回零力；
	 * MinSpeedMps 非有限或非正值按 0 处理，负倍率按 0 处理。
	 */
	CIRROVAENGINE_API FChassisDragResult ComputeChassisDragLocal(
		const float LocalVelocityMps[3],
		float AirDensityKgM3,
		float DragCoefficient,
		float FrontalAreaM2,
		float XAxisMultiplier,
		float YAxisMultiplier,
		float MinSpeedMps = 0.0f
	);
}
