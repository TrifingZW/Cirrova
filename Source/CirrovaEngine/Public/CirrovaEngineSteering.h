#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

#include <cstdint>
#include <vector>

namespace CirrovaEngine
{
	/** 转向几何类型。 */
	enum class ECirrovaSteeringType : uint8_t
	{
		SingleAngle = 0,
		AngleRatio = 1,
		Ackermann = 2,
	};

	/** 车速-转向倍率曲线点：SpeedKmh 为车速（km/h），Scale 为倍率（采样结果钳制 [0,2]）。 */
	struct FCirrovaSpeedSteeringPoint
	{
		float SpeedKmh = 0.0f;
		float Scale = 1.0f;
	};

	/**
	 * 采样车速转向曲线：空曲线或有效点为空返回 1；非有限曲线点被过滤并按键值升序整理；
	 * 范围内分段线性插值，范围外钳制端点；结果钳制 [0,2]；非有限车速返回 1。
	 */
	CIRROVAENGINE_API float EvaluateSpeedSteeringCurve(
		const std::vector<FCirrovaSpeedSteeringPoint>& Curve,
		float SpeedKmh
	);

	/** 逐轮转向目标角计算输入；角度为 rad，挂点/轴距为 cm（与旧配置一致）。 */
	struct FCirrovaSteeringGeometryInput
	{
		ECirrovaSteeringType Type = ECirrovaSteeringType::SingleAngle;
		float ReferenceAngleRad = 0.0f;
		float MaxWheelAngleRad = 0.0f;
		float AngleRatio = 0.7f;
		float WheelMountYCm = 0.0f;
		float WheelMountXCm = 0.0f;
		float RearAxleXCm = 0.0f;
		float WheelBaseCm = 0.0f;
		/** 轮距（cm）；当前简化 Ackermann 公式不使用，保留供扩展。 */
		float TrackWidthCm = 0.0f;
	};

	/**
	 * 按转向几何计算单轮目标角（rad）：
	 * - SingleAngle：ReferenceAngleRad 钳制 ±MaxWheelAngleRad；
	 * - AngleRatio：Reference * WheelMountY > 0 为内轮，内轮按 clamp(AngleRatio,0.01,1) 放大；
	 * - Ackermann：Sign * atan((MountX - RearX) / (WheelBase/|tan(Ref)| - Sign*MountY))；
	 *   退化/非有限时回退 SingleAngle；
	 * 最终结果钳制 ±MaxWheelAngleRad；非有限输入返回 0。
	 */
	CIRROVAENGINE_API float ComputeWheelSteeringTargetRad(const FCirrovaSteeringGeometryInput& Input);

	/**
	 * 参考转向角（rad）：-clamp(SteeringInput,-1,1) * MaxSteeringAngleRad * 车速曲线倍率。
	 * 输入或最大角非有限、最大角 <= 0 时返回 0。
	 */
	CIRROVAENGINE_API float ComputeReferenceSteeringRad(
		float SteeringInput,
		float MaxSteeringAngleRad,
		float SpeedKmh,
		const std::vector<FCirrovaSpeedSteeringPoint>& Curve
	);

	/**
	 * 逐轮转向状态步进（rad）：
	 * 1) 回正：SelfAligningGainDegPerNs > 0 且上一步侧向力有限时，按
	 *    deg2rad(Gain * |F_y| * dt) 削减当前角幅值且不跨零；
	 * 2) 速率：|Target| > |Current| 使用 RiseRateRadPerSec，否则 FallRateRadPerSec；
	 *    速率为 0/非有限时瞬时置目标；
	 * 3) 结果钳制 ±MaxWheelAngleRad；dt 非有限或 <= 0 时返回清洗后的 Current。
	 */
	CIRROVAENGINE_API float StepSteeringAngleRad(
		float Current,
		float Target,
		float RiseRateRadPerSec,
		float FallRateRadPerSec,
		float SelfAligningGainDegPerNs,
		float LastLateralForceN,
		float DeltaTime,
		float MaxWheelAngleRad
	);
}
