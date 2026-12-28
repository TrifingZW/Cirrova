#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

#include <cmath>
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
	 * 最终结果钳制 ±MaxWheelAngleRad；ReferenceAngleRad/MaxWheelAngleRad 非有限或最大角 <=0 返回 0，
	 * 局部几何字段非有限时按退化处理（默认齿比或 SingleAngle 回退）。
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
	 * 按可用侧向加速度钳制参考转向角（rad）：
	 * 将 |ReferenceAngleRad| / MaxReferenceAngleRad（参考满舵角）视为需求侧向加速度占
	 * MaxLateralAccelerationMps2 的比例，由运动学关系 a_y = v²·tan(δ)/L 反解允许的最大转角
	 * atan(L·a_y/v²)，取原参考角与该上限的较小幅值。
	 * 低速时上限超过原参考角（保留机械满舵）；可用侧向加速度<=0、参考满舵角/车速/轴距过小（<=1e-4，车速平方<=1e-6）
	 * 或非有限时原样返回参考角。
	 */
	inline float LimitSteeringByLateralAcceleration(
		const float ReferenceAngleRad,
		const float MaxReferenceAngleRad,
		const float SpeedMps,
		const float WheelBaseM,
		const float MaxLateralAccelerationMps2
	)
	{
		if (!std::isfinite(ReferenceAngleRad)) { return 0.0f; }
		if (ReferenceAngleRad == 0.0f) { return 0.0f; }
		if (!std::isfinite(MaxReferenceAngleRad) || MaxReferenceAngleRad <= 1.0e-4f
			|| !std::isfinite(SpeedMps)
			|| !std::isfinite(WheelBaseM) || WheelBaseM <= 1.0e-4f
			|| !std::isfinite(MaxLateralAccelerationMps2) || MaxLateralAccelerationMps2 <= 0.0f)
		{
			return ReferenceAngleRad;
		}

		const double Speed = std::fabs(static_cast<double>(SpeedMps));
		const double SpeedSquared = Speed * Speed;
		if (!std::isfinite(SpeedSquared) || SpeedSquared <= 1.0e-6)
		{
			// 静止/极低速：运动学上限无穷大，保留机械满舵。
			return ReferenceAngleRad;
		}

		const double Magnitude = std::fabs(static_cast<double>(ReferenceAngleRad));
		const double Fraction = std::fmin(Magnitude / static_cast<double>(MaxReferenceAngleRad), 1.0);
		const double DesiredLateralAcceleration = static_cast<double>(MaxLateralAccelerationMps2) * Fraction;
		const double TanLimit = static_cast<double>(WheelBaseM) * DesiredLateralAcceleration / SpeedSquared;
		if (!std::isfinite(TanLimit) || TanLimit <= 0.0) { return ReferenceAngleRad; }

		const double AllowedMagnitude = std::fmin(Magnitude, std::atan(TanLimit));
		if (!std::isfinite(AllowedMagnitude)) { return ReferenceAngleRad; }
		const float Result = static_cast<float>(AllowedMagnitude);
		if (!std::isfinite(Result)) { return ReferenceAngleRad; }
		return ReferenceAngleRad > 0.0f ? Result : -Result;
	}

	/**
	 * 逐轮转向状态步进（rad）：
	 * - 回正：SelfAligningGainDegPerNs > 0 且上一步侧向力有限时，按
	 *   deg2rad(Gain * |F_y| * dt) 削减当前角幅值且不跨零；
	 * - 速率：|Target| > |Current| 使用 RiseRateRadPerSec，否则 FallRateRadPerSec；
	 *   速率 <=0 或非有限时瞬时置目标；
	 * - 结果钳制 ±MaxWheelAngleRad；dt 非有限或 <= 0 时返回清洗后的 Current。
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
