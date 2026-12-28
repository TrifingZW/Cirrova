#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

namespace CirrovaEngine
{
	/**
	 * 履带角速度换算到轮角速度（rad/s）：ω_wheel = ω_track · r_driven / r_wheel。
	 * 任一输入非有限或半径非正时返回 0。
	 */
	CIRROVAENGINE_API float ComputeTrackWheelOmega(
		float TrackOmega,
		float DrivenRadiusM,
		float WheelRadiusM
	);

	/**
	 * 由最快履带带符号角速度换算发动机角速度（rad/s）：
	 * ω_engine = FastestTrackOmega · GearRatio · DifferentialRatio。
	 * 输入非有限返回 0；结果有限保护。
	 */
	CIRROVAENGINE_API float ComputeTrackedEngineOmega(
		float FastestTrackOmega,
		float GearRatio,
		float DifferentialRatio
	);

	/**
	 * 发动机扭矩到单侧履带的等效倍率：GearRatio · DifferentialRatio · SideRatio（带符号）。
	 * 输入非有限返回 0；结果有限保护。
	 */
	CIRROVAENGINE_API float ComputeTrackEquivalentTorqueScale(
		float GearRatio,
		float DifferentialRatio,
		float SideRatio
	);

	/** 别名：等价于 ComputeTrackEquivalentTorqueScale（GearRatio·DifferentialRatio·SideRatio）。 */
	CIRROVAENGINE_API float ComputeTrackTorqueScale(
		float GearRatio,
		float DifferentialRatio,
		float SideRatio
	);

	/**
	 * 单侧履带驱动扭矩（N·m）：TransmissionTorque · DifferentialRatio · SideRatio。
	 * 输入非有限返回 0；结果有限保护。
	 */
	CIRROVAENGINE_API float ComputeTrackTorque(
		float TransmissionTorqueNm,
		float DifferentialRatio,
		float SideRatio
	);

	/**
	 * 发动机可达最大履带角速度（rad/s）：
	 * trackMaxOmega = EngineOmega / (GearRatio · DifferentialRatio · SideRatio)。
	 * 任一输入非有限或分母接近 0 时返回 0；结果非有限回退 0。
	 */
	CIRROVAENGINE_API float ComputeTrackMaxOmega(
		float EngineOmega,
		float GearRatio,
		float DifferentialRatio,
		float SideRatio
	);

	/**
	 * 履带最大轮速门控（Jolt 对齐）：
	 * 当 TrackOmega 与 TrackMaxOmega 反向（乘积 < 0），或
	 * |TrackOmega| < |TrackMaxOmega| · 1.001（数值余量）时允许施加扭矩。
	 * 任一输入非有限返回 false。
	 */
	CIRROVAENGINE_API bool PassesTrackMaxOmegaGate(
		float TrackOmega,
		float TrackMaxOmega
	);

	/** 命名别名：等价于 PassesTrackMaxOmegaGate。 */
	CIRROVAENGINE_API bool PassesTorqueMaxOmegaGate(
		float TrackOmega,
		float TrackMaxOmega
	);

	/**
	 * 默认履带比映射：
	 * - Left = clamp(1 - Steering, -1, 1)，Right = clamp(1 + Steering, -1, 1)；
	 * - bEnablePivot=true 时，满足 |车速| < PivotSpeedThresholdMps、无制动、
	 * 全转向（|Steering| >= 0.999）且油门非零时：
	 * Steering>0 左转 → 左内侧 = PivotRatio、右外侧 = 1；Steering<0 对称；
	 * - 非有限输入清洗（Steering→0、Throttle→0、Brake→1、Speed→0、PivotSpeedThreshold 非法→1、PivotRatio→-1），
	 *   Brake 与 Steering/PivotRatio 钳制到各自有效范围，输出恒在 [-1,1]。
	 */
	CIRROVAENGINE_API void ComputeDefaultTrackRatios(
		float Steering,
		float Throttle,
		float Brake,
		float ForwardSpeedMps,
		bool bEnablePivot,
		float PivotSpeedThresholdMps,
		float PivotRatio,
		float& OutLeft,
		float& OutRight
	);
}
