#pragma once

#include "CoreMinimal.h"
#include "CirrovaNetworkPhysics.h"
#include "CirrovaTestScenarios.h"
#include "CirrovaTestSupport.h"
#include "CirrovaVehicleComponent.h"

namespace CirrovaJoltTest
{
	/** 检查三维向量各分量为有限值。 */
	inline bool IsFiniteJoltVector(const FVector& Vector)
	{
		return FMath::IsFinite(Vector.X) && FMath::IsFinite(Vector.Y) && FMath::IsFinite(Vector.Z);
	}

	/** 检查载具遥测中全部浮点/向量字段为有限值。 */
	inline bool IsFiniteTelemetry(const FCirrovaVehicleTelemetry& Telemetry)
	{
		if (!FMath::IsFinite(Telemetry.SpeedKmh) || !FMath::IsFinite(Telemetry.SpeedMph)
			|| !FMath::IsFinite(Telemetry.EngineRPM) || !FMath::IsFinite(Telemetry.EngineMaxRPM)
			|| !FMath::IsFinite(Telemetry.EngineRPMRatio) || !FMath::IsFinite(Telemetry.EngineTorque)
			|| !FMath::IsFinite(Telemetry.ClutchEngagement) || !FMath::IsFinite(Telemetry.TCSModulation)
			|| !IsFiniteJoltVector(Telemetry.EffectiveGravityMps2)
			|| !IsFiniteJoltVector(Telemetry.EffectiveWorldUp)
			|| !FMath::IsFinite(Telemetry.ClutchReleaseTimer)
			|| !FMath::IsFinite(Telemetry.LatencyTimer)
			|| !FMath::IsFinite(Telemetry.WheelSpeedAtClutchRPM)
			|| !FMath::IsFinite(Telemetry.LeftTrackOmega)
			|| !FMath::IsFinite(Telemetry.RightTrackOmega)
			|| !FMath::IsFinite(Telemetry.LeanTargetAngleDeg)
			|| !FMath::IsFinite(Telemetry.LeanCurrentAngleDeg)
			|| !FMath::IsFinite(Telemetry.LeanAssistTorqueNm)
			|| !FMath::IsFinite(Telemetry.LeanIntegralRadS)
			|| !IsFiniteJoltVector(Telemetry.LeanTargetWorld)
			|| !IsFiniteJoltVector(Telemetry.LeanAssistLinearImpulseNs))
		{
			return false;
		}
		for (const FCirrovaTrackTelemetry& Track : Telemetry.Tracks)
		{
			if (!FMath::IsFinite(Track.Omega)
				|| !FMath::IsFinite(Track.SurfaceSpeedMps)
				|| !FMath::IsFinite(Track.BrakeTorqueCapacity)
				|| !FMath::IsFinite(Track.BrakeSignal)
				|| !FMath::IsFinite(Track.RatioInput))
			{
				return false;
			}
		}
		return true;
	}

	/** 由盒体中心与半尺寸生成顶面地面变换。 */
	inline FTransform MakeBoxTopGround(const FVector& BoxCenter, const FVector& BoxHalfExtent)
	{
		return FTransform(
			FQuat::Identity,
			FVector(BoxCenter.X, BoxCenter.Y, BoxCenter.Z + BoxHalfExtent.Z - 50.0f)
		);
	}

	/** 时间窗内全部车轮纵/侧向力限均值。 */
	inline float MeanWheelLimit(
		FCirrovaTestHarness& Harness,
		const int32 VehicleIndex,
		const double Start,
		const double End,
		const bool bLateral
	)
	{
		float Sum = 0.0f;
		int32 Count = 0;
		for (const FCirrovaTestVehicleSample& Sample : Harness.GetSamples(VehicleIndex))
		{
			if (Sample.Time < Start || Sample.Time > End) { continue; }
			for (const FCirrovaWheelState& Wheel : Sample.Wheels)
			{
				Sum += bLateral ? Wheel.LateralForceLimit : Wheel.FrictionForceLimit;
				++Count;
			}
		}
		return Count > 0 ? Sum / static_cast<float>(Count) : 0.0f;
	}

	/** 比较快照中跨时刻稳定记录（跳过步内求解冲量类记录）；按 KeyHash/TypeHash 匹配并以容差比较字段值。 */
	inline bool CompareSnapshots(
		const FCirrovaStateSnapshot& Reference,
		const FCirrovaStateSnapshot& Other,
		const float Tolerance,
		float& OutMaxDiff
	)
	{
		OutMaxDiff = 0.0f;
		if (Reference.Records.Num() == 0 || Reference.Records.Num() != Other.Records.Num())
		{
			return false;
		}
		const uint32 TireTypeHash = CirrovaNetworkTypeHash(TEXT("Cirrova.TireConstraintState"));
		const uint32 StabilityTypeHash = CirrovaNetworkTypeHash(TEXT("Cirrova.StabilityState"));
		const uint32 SolverTypeHash = CirrovaNetworkTypeHash(TEXT("Cirrova.SolverRows"));
		const int32 MaxValues = static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit);
		for (const FCirrovaNetworkStateRecord& Record : Reference.Records)
		{
			// 轮胎/稳定性/1D 行持久记录含步内求解冲量，跨时刻比较由重演一致性场景专项断言。
			if (Record.TypeHash == TireTypeHash
				|| Record.TypeHash == StabilityTypeHash
				|| Record.TypeHash == SolverTypeHash)
			{
				continue;
			}
			if (Record.FieldCount > MaxValues) { return false; }
			const FCirrovaNetworkStateRecord* Match = nullptr;
			for (const FCirrovaNetworkStateRecord& Candidate : Other.Records)
			{
				if (Candidate.KeyHash == Record.KeyHash && Candidate.TypeHash == Record.TypeHash)
				{
					Match = &Candidate;
					break;
				}
			}
			if (!Match || Match->FieldCount != Record.FieldCount || Match->FieldCount > MaxValues) { return false; }
			for (int32 Index = 0; Index < Record.FieldCount; ++Index)
			{
				const float Diff = FMath::Abs(Match->Values[Index] - Record.Values[Index]);
				OutMaxDiff = FMath::Max(OutMaxDiff, Diff);
				if (!FMath::IsFinite(Diff) || Diff > Tolerance) { return false; }
			}
		}
		return true;
	}

	/** 配置双履带差速测试载具（两侧履带轴与齿轮比）。 */
	inline void ConfigureTrackedVehicle(UCirrovaVehicleComponent& Vehicle)
	{
		Vehicle.bTrackedVehicle = true;
		// 测试履带车：提高发动机扭矩并降低地面附着，使左右履带差速/原地转向能克服横向静摩擦。
		Vehicle.TireFriction = 0.35f;
		Vehicle.EngineMaxTorque = 2500.0f;
		Vehicle.GearRatios = {0.6f, 0.4f, 0.25f};
		Vehicle.Tracks.SetNum(2);
		for (int32 TrackIndex = 0; TrackIndex < 2; ++TrackIndex)
		{
			FCirrovaTrackConfig& Track = Vehicle.Tracks[TrackIndex];
			Track.StableId = TrackIndex;
			Track.TrackSide = TrackIndex == 0 ? ECirrovaTrackSide::Left : ECirrovaTrackSide::Right;
			Track.WheelIndices = {TrackIndex == 0 ? 0 : 1, TrackIndex == 0 ? 2 : 3};
			Track.DrivenWheelIndex = TrackIndex == 0 ? 0 : 1;
			Track.InertiaKgM2 = 10.0f;
			Track.AngularDamping = 0.5f;
			Track.MaxBrakeTorqueNm = 15000.0f;
			Track.DifferentialRatio = 6.0f;
		}
	}

	/** 场景公共访问与遥测检查辅助基类。 */
	class FScenarioBase : public FCirrovaTestScenario
	{
	public:
		using FCirrovaTestScenario::FCirrovaTestScenario;

	protected:
		ACirrovaTestVehicle* GetTestVehicle(FCirrovaTestHarness& Harness, const int32 Index = 0) const
		{
			return Harness.GetVehicle(Index);
		}

		UCirrovaVehicleComponent* GetTestComponent(FCirrovaTestHarness& Harness, const int32 Index = 0) const
		{
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index);
			return Vehicle ? Vehicle->GetVehicleComponent() : nullptr;
		}

		float LatestSpeedMps(FCirrovaTestHarness& Harness, const int32 Index = 0) const
		{
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
			return Latest ? static_cast<float>(Latest->Velocity.Size() * 0.01) : 0.0f;
		}

		int32 LatestContactCount(FCirrovaTestHarness& Harness, const int32 Index = 0) const
		{
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
			if (!Latest) { return 0; }
			int32 Count = 0;
			for (const FCirrovaWheelState& Wheel : Latest->Wheels)
			{
				Count += Wheel.bInContact ? 1 : 0;
			}
			return Count;
		}

		bool CheckLatestAndTelemetry(
			FCirrovaTestHarness& Harness,
			const int32 Index,
			const FString& Label,
			FCirrovaVehicleTelemetry* OutTelemetry = nullptr
		)
		{
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
			if (!Latest)
			{
				AddFailure(Label + TEXT(": 没有采样"));
				return false;
			}
			const bool bSampleFinite = Latest->IsFinite();
			AddCheck(bSampleFinite, Label + TEXT(": 采样存在非有限值"));

			UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index);
			if (!Component)
			{
				AddFailure(Label + TEXT(": 组件不存在"));
				return false;
			}
			const FCirrovaVehicleTelemetry Telemetry = Component->GetVehicleTelemetry();
			if (OutTelemetry) { *OutTelemetry = Telemetry; }
			AddCheck(Telemetry.bValid, Label + TEXT(": 遥测无效"));
			const bool bTelemetryFinite = IsFiniteTelemetry(Telemetry);
			AddCheck(bTelemetryFinite, Label + TEXT(": 遥测存在非有限值"));
			return bSampleFinite && Telemetry.bValid && bTelemetryFinite;
		}
	};
}
