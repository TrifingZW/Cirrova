#include "CirrovaEnginePerformance.h"

#include <cmath>

namespace CirrovaEngine
{
	namespace
	{
		/** 30 mph = 13.4112 m/s，60 mph = 26.8224 m/s，1/4 mile = 402.336 m。 */
		constexpr float ThirtyMphMps = 13.4112f;
		constexpr float SixtyMphMps = 26.8224f;
		constexpr float QuarterMileM = 402.336f;
		/** 静止/完成判定容差（0.05 m/s）。 */
		constexpr float RestSpeedToleranceMps = 0.05f;
	}

	void FCirrovaPerformanceMeasure::Reset()
	{
		ZeroTo30Mph = FMeasureState{};
		ZeroTo60Mph = FMeasureState{};
		QuarterMile = FMeasureState{};
		ThirtyToZeroMph = FMeasureState{};
		SixtyToZeroMph = FMeasureState{};
	}

	void FCirrovaPerformanceMeasure::Update(
		const float DeltaTime,
		const float SpeedMps,
		const float ForwardDistanceDeltaM
	)
	{
		if (!std::isfinite(DeltaTime) || DeltaTime <= 0.0f
			|| !std::isfinite(SpeedMps)
			|| !std::isfinite(ForwardDistanceDeltaM))
		{
			return;
		}

		UpdateAcceleration(ZeroTo30Mph, ThirtyMphMps, DeltaTime, SpeedMps, ForwardDistanceDeltaM);
		UpdateAcceleration(ZeroTo60Mph, SixtyMphMps, DeltaTime, SpeedMps, ForwardDistanceDeltaM);
		UpdateQuarterMile(QuarterMile, DeltaTime, SpeedMps, ForwardDistanceDeltaM);
		UpdateDeceleration(ThirtyToZeroMph, ThirtyMphMps, DeltaTime, SpeedMps, ForwardDistanceDeltaM);
		UpdateDeceleration(SixtyToZeroMph, SixtyMphMps, DeltaTime, SpeedMps, ForwardDistanceDeltaM);
	}

	FCirrovaPerformanceMeasureResult FCirrovaPerformanceMeasure::GetZeroTo30Mph() const
	{
		return ToResult(ZeroTo30Mph);
	}

	FCirrovaPerformanceMeasureResult FCirrovaPerformanceMeasure::GetZeroTo60Mph() const
	{
		return ToResult(ZeroTo60Mph);
	}

	FCirrovaPerformanceMeasureResult FCirrovaPerformanceMeasure::GetQuarterMile() const
	{
		return ToResult(QuarterMile);
	}

	FCirrovaPerformanceMeasureResult FCirrovaPerformanceMeasure::Get30ToZeroMph() const
	{
		return ToResult(ThirtyToZeroMph);
	}

	FCirrovaPerformanceMeasureResult FCirrovaPerformanceMeasure::Get60ToZeroMph() const
	{
		return ToResult(SixtyToZeroMph);
	}

	void FCirrovaPerformanceMeasure::Accumulate(
		FMeasureState& State,
		const float DeltaTime,
		const float ForwardDistanceDeltaM
	)
	{
		const float NextTime = State.TimeSeconds + DeltaTime;
		if (std::isfinite(NextTime)) { State.TimeSeconds = NextTime; }
		if (ForwardDistanceDeltaM > 0.0f)
		{
			const float NextDistance = State.DistanceM + ForwardDistanceDeltaM;
			if (std::isfinite(NextDistance)) { State.DistanceM = NextDistance; }
		}
	}

	void FCirrovaPerformanceMeasure::UpdateAcceleration(
		FMeasureState& State,
		const float TargetSpeedMps,
		const float DeltaTime,
		const float SpeedMps,
		const float ForwardDistanceDeltaM
	)
	{
		if (State.bComplete) { return; }

		if (!State.bArmed)
		{
			if (std::fabs(SpeedMps) <= RestSpeedToleranceMps)
			{
				State.bArmed = true;
				State.TimeSeconds = 0.0f;
				State.DistanceM = 0.0f;
			}
			return;
		}

		if (SpeedMps <= RestSpeedToleranceMps)
		{
			// 静止：清零进行中的计时并保持待命；明显倒车：解除待命直到再次接近静止。
			State.TimeSeconds = 0.0f;
			State.DistanceM = 0.0f;
			if (SpeedMps < -RestSpeedToleranceMps) { State.bArmed = false; }
			return;
		}

		Accumulate(State, DeltaTime, ForwardDistanceDeltaM);
		if (SpeedMps >= TargetSpeedMps)
		{
			State.bComplete = true;
		}
	}

	void FCirrovaPerformanceMeasure::UpdateQuarterMile(
		FMeasureState& State,
		const float DeltaTime,
		const float SpeedMps,
		const float ForwardDistanceDeltaM
	)
	{
		if (State.bComplete) { return; }

		if (!State.bArmed)
		{
			if (std::fabs(SpeedMps) <= RestSpeedToleranceMps)
			{
				State.bArmed = true;
				State.TimeSeconds = 0.0f;
				State.DistanceM = 0.0f;
			}
			return;
		}

		if (SpeedMps <= RestSpeedToleranceMps)
		{
			State.TimeSeconds = 0.0f;
			State.DistanceM = 0.0f;
			if (SpeedMps < -RestSpeedToleranceMps) { State.bArmed = false; }
			return;
		}

		Accumulate(State, DeltaTime, ForwardDistanceDeltaM);
		if (State.DistanceM >= QuarterMileM)
		{
			State.bComplete = true;
		}
	}

	void FCirrovaPerformanceMeasure::UpdateDeceleration(
		FMeasureState& State,
		const float StartSpeedMps,
		const float DeltaTime,
		const float SpeedMps,
		const float ForwardDistanceDeltaM
	)
	{
		if (State.bComplete) { return; }

		if (!State.bArmed)
		{
			if (SpeedMps >= StartSpeedMps)
			{
				State.bArmed = true;
				State.TimeSeconds = 0.0f;
				State.DistanceM = 0.0f;
			}
			return;
		}

		if (SpeedMps >= StartSpeedMps)
		{
			// 未开始减速或中途重新达到起始速度：清零累计并保持待命。
			State.TimeSeconds = 0.0f;
			State.DistanceM = 0.0f;
			return;
		}

		Accumulate(State, DeltaTime, ForwardDistanceDeltaM);
		if (SpeedMps <= RestSpeedToleranceMps)
		{
			State.bComplete = true;
		}
	}

	FCirrovaPerformanceMeasureResult FCirrovaPerformanceMeasure::ToResult(const FMeasureState& State)
	{
		FCirrovaPerformanceMeasureResult Result;
		Result.bComplete = State.bComplete;
		Result.TimeSeconds = State.TimeSeconds;
		Result.DistanceM = State.DistanceM;
		return Result;
	}
}
