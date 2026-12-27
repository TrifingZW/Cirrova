#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

namespace CirrovaEngine
{
	/** 单项性能测量结果：是否完成、累计时间（s）、累计前进距离（m）。 */
	struct FCirrovaPerformanceMeasureResult
	{
		bool bComplete = false;
		float TimeSeconds = 0.0f;
		float DistanceM = 0.0f;
	};

	/**
	 * 车辆性能测量（纯逻辑，按调用方提供的物理步长 dt 累计，不依赖墙钟）。
	 *
	 * 状态机约定：
	 * - 加速项（0→30 / 0→60 mph）：车辆先接近静止（|v|<=0.05 m/s）进入待命，
	 *   从正向运动那一步开始累计（该步 dt 与前向距离计入），达到/超过目标速度完成；
	 *   完成前回到静止或倒车则清零累计并重新待命；明显倒车会解除待命直至再次静止。
	 * - 减速项（30→0 / 60→0 mph）：车辆先达到起始速度进入待命，随后速度跌破起始速度
	 *   即开始累计（该步 dt 与前向距离计入），速度 <= 0.05 m/s 完成；
	 *   中途重新达到起始速度则清零累计并保持待命。
	 * - 1/4 英里（402.336 m）：与加速项相同的静止起步条件，累计正向前进距离，
	 *   达到 402.336 m 完成；完成前回到静止/倒车按加速项相同规则重新待命。
	 * - 每项完成后保持结果直到 Reset()；非有限输入或 DeltaTime<=0 跳过该步。
	 * - 未完成时返回当前进行中的累计时间/距离（未开始或已清零时为 0）。
	 * - ForwardDistanceDeltaM 仅累计正值（负值忽略）。
	 */
	class CIRROVAENGINE_API FCirrovaPerformanceMeasure
	{
	public:
		FCirrovaPerformanceMeasure() = default;

		/** 清零全部测量状态与结果。 */
		void Reset();

		/** 按物理步更新：DeltaTime（s）、SpeedMps（m/s，前向）、ForwardDistanceDeltaM（m，前向增量）。 */
		void Update(float DeltaTime, float SpeedMps, float ForwardDistanceDeltaM);

		FCirrovaPerformanceMeasureResult GetZeroTo30Mph() const;
		FCirrovaPerformanceMeasureResult GetZeroTo60Mph() const;
		FCirrovaPerformanceMeasureResult GetQuarterMile() const;
		FCirrovaPerformanceMeasureResult Get30ToZeroMph() const;
		FCirrovaPerformanceMeasureResult Get60ToZeroMph() const;

	private:
		struct FMeasureState
		{
			bool bArmed = false;
			bool bComplete = false;
			float TimeSeconds = 0.0f;
			float DistanceM = 0.0f;
		};

		static void Accumulate(FMeasureState& State, float DeltaTime, float ForwardDistanceDeltaM);
		static void UpdateAcceleration(
			FMeasureState& State,
			float TargetSpeedMps,
			float DeltaTime,
			float SpeedMps,
			float ForwardDistanceDeltaM);
		static void UpdateQuarterMile(
			FMeasureState& State,
			float DeltaTime,
			float SpeedMps,
			float ForwardDistanceDeltaM);
		static void UpdateDeceleration(
			FMeasureState& State,
			float StartSpeedMps,
			float DeltaTime,
			float SpeedMps,
			float ForwardDistanceDeltaM);
		static FCirrovaPerformanceMeasureResult ToResult(const FMeasureState& State);

		FMeasureState ZeroTo30Mph;
		FMeasureState ZeroTo60Mph;
		FMeasureState QuarterMile;
		FMeasureState ThirtyToZeroMph;
		FMeasureState SixtyToZeroMph;
	};
}
