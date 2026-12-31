#include "CirrovaTestScenarios.h"

#include "CirrovaTestScenarioJoltSupport.h"
#include "CirrovaTestSupport.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleStepHook.h"
#include "HAL/PlatformMemory.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

#include <atomic>
#include <cmath>
#include <limits>

namespace
{
	using namespace CirrovaTestSupport;
	using namespace CirrovaJoltTest;

#pragma region T103 StateRecordRoundTrip
	/** 重演采样快照。 */
	struct FJoltT103SampleState
	{
		FVector Location = FVector::ZeroVector;
		FVector Velocity = FVector::ZeroVector;
		FQuat Rotation = FQuat::Identity;
		float EngineRPM = 0.0f;
		int32 Gear = 0;
		TArray<float> WheelOmega;
	};

	bool FJoltT103CaptureSample(
		FCirrovaTestHarness& Harness,
		const int32 VehicleIndex,
		FJoltT103SampleState& OutState
	)
	{
		const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(VehicleIndex);
		if (!Latest) { return false; }
		OutState = FJoltT103SampleState();
		OutState.Location = Latest->Location;
		OutState.Velocity = Latest->Velocity;
		OutState.Rotation = Latest->Rotation;
		OutState.EngineRPM = Latest->EngineRPM;
		if (const ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(VehicleIndex))
		{
			if (const UCirrovaVehicleComponent* Component = Vehicle->GetVehicleComponent())
			{
				OutState.Gear = Component->GetVehicleTelemetry().Gear;
			}
		}
		for (const FCirrovaWheelState& Wheel : Latest->Wheels)
		{
			OutState.WheelOmega.Add(Wheel.Omega);
		}
		return Latest->IsFinite();
	}

	const FCirrovaNetworkStateRecord* FJoltT103FindRecord(
		const TArray<FCirrovaNetworkStateRecord>& Records,
		const uint32 KeyHash
	)
	{
		for (const FCirrovaNetworkStateRecord& Record : Records)
		{
			if (Record.KeyHash == KeyHash) { return &Record; }
		}
		return nullptr;
	}

	bool FJoltT103IsNewRecordType(
		const uint32 TypeHash,
		const uint32 TireTypeHash,
		const uint32 StabilityTypeHash,
		const uint32 SolverTypeHash
	)
	{
		return TypeHash == TireTypeHash || TypeHash == StabilityTypeHash || TypeHash == SolverTypeHash;
	}

	/** 比较重演前后新持久状态记录（步内冲量按绝对容差加 2% 相对容差）。 */
	bool FJoltT103CompareNewRecords(
		const FCirrovaStateSnapshot& Reference,
		const FCirrovaStateSnapshot& Other,
		const uint32 TireTypeHash,
		const uint32 StabilityTypeHash,
		const uint32 SolverTypeHash,
		const float Tolerance,
		float& OutMaxDiff,
		int32& OutCount
	)
	{
		OutMaxDiff = 0.0f;
		OutCount = 0;
		const int32 MaxValues = static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit);
		for (const FCirrovaNetworkStateRecord& Record : Reference.Records)
		{
			if (!FJoltT103IsNewRecordType(Record.TypeHash, TireTypeHash, StabilityTypeHash, SolverTypeHash)) { continue; }
			const FCirrovaNetworkStateRecord* Match = FJoltT103FindRecord(Other.Records, Record.KeyHash);
			if (!Match || Match->TypeHash != Record.TypeHash || Match->FieldCount != Record.FieldCount
				|| Record.FieldCount > MaxValues || Match->FieldCount > MaxValues)
			{
				return false;
			}
			const bool bTire = Record.TypeHash == TireTypeHash;
			const bool bStability = Record.TypeHash == StabilityTypeHash;
			if ((bTire && Record.FieldCount < 11)
				|| (bStability && Record.FieldCount < 6)
				|| (!bTire && !bStability && Record.FieldCount < 16))
			{
				return false;
			}
			for (int32 ValueIndex = 0; ValueIndex < Record.FieldCount; ++ValueIndex)
			{
				const float RefValue = Record.Values[ValueIndex];
				const float OtherValue = Match->Values[ValueIndex];
				const float Diff = FMath::Abs(OtherValue - RefValue);
				OutMaxDiff = FMath::Max(OutMaxDiff, Diff);
				// 标识/键/标志位等离散字段必须精确一致；仅冲量类连续字段允许相对容差。
				bool bDiscrete = false;
				if (bTire)
				{
					bDiscrete = ValueIndex == 0 || ValueIndex == 1 || ValueIndex == 2 || ValueIndex == 10;
				}
				else if (bStability)
				{
					bDiscrete = ValueIndex == 0 || ValueIndex == 5;
				}
				else
				{
					bDiscrete = (ValueIndex % 4) != 2;
				}
				if (bDiscrete)
				{
					if (!FMath::IsFinite(RefValue) || RefValue != OtherValue) { return false; }
					continue;
				}
				// 冲量界（LastMax*）随步内法向载荷微变，采用绝对容差加 2% 相对容差。
				const float Allowed = Tolerance
					+ 0.02f * FMath::Max(FMath::Abs(RefValue), FMath::Abs(OtherValue));
				if (!FMath::IsFinite(Diff) || Diff > Allowed) { return false; }
			}
			++OutCount;
		}
		return OutCount > 0;
	}
	/** 比较静止恢复前后新持久状态记录的持久身份/姿态字段。 */
	bool FJoltT103CompareStationaryNewRecords(
		const FCirrovaStateSnapshot& Reference,
		const FCirrovaStateSnapshot& Other,
		const uint32 TireTypeHash,
		const uint32 StabilityTypeHash,
		const uint32 SolverTypeHash,
		const float Tolerance,
		float& OutMaxDiff,
		int32& OutCount
	)
	{
		OutMaxDiff = 0.0f;
		OutCount = 0;
		const int32 MaxValues = static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit);
		for (const FCirrovaNetworkStateRecord& Record : Reference.Records)
		{
			if (!FJoltT103IsNewRecordType(Record.TypeHash, TireTypeHash, StabilityTypeHash, SolverTypeHash))
			{
				continue;
			}
			const FCirrovaNetworkStateRecord* Match = FJoltT103FindRecord(Other.Records, Record.KeyHash);
			if (!Match || Match->TypeHash != Record.TypeHash || Match->FieldCount != Record.FieldCount
				|| Record.FieldCount > MaxValues || Match->FieldCount > MaxValues)
			{
				return false;
			}
			const int32 FieldCount = static_cast<int32>(Record.FieldCount);
			auto CompareField = [&](const int32 FieldIndex) -> bool
			{
				if (FieldIndex < 0 || FieldIndex >= FieldCount) { return false; }
				const float RefValue = Record.Values[FieldIndex];
				const float OtherValue = Match->Values[FieldIndex];
				const float Diff = FMath::Abs(OtherValue - RefValue);
				OutMaxDiff = FMath::Max(OutMaxDiff, Diff);
				return FMath::IsFinite(Diff) && Diff <= Tolerance;
			};
			if (Record.TypeHash == TireTypeHash)
			{
				// 稳态恢复只比较持久身份与组状态；Last*/WarmStart 为步内求解结果，由重演整段对比覆盖。
				if (FieldCount < 11) { return false; }
				for (const int32 FieldIndex : {0, 1, 2, 8, 9, 10})
				{
					if (!CompareField(FieldIndex)) { return false; }
				}
			}
			else if (Record.TypeHash == StabilityTypeHash)
			{
				// 倾角余弦与 OwnerId 在静止姿态下应保持；帧累计冲量为步内结果。
				if (FieldCount < 5) { return false; }
				for (const int32 FieldIndex : {0, 2, 4})
				{
					if (!CompareField(FieldIndex)) { return false; }
				}
			}
			else
			{
				// 1D 行只比较键集合（每 4 槽的 KeyLo/KeyHi），累计冲量为步内结果。
				if (FieldCount < 16) { return false; }
				for (int32 Slot = 0; Slot < 4; ++Slot)
				{
					const int32 Base = Slot * 4;
					if (Record.Values[Base + 3] == 0.0f) { continue; }
					for (const int32 FieldIndex : {Base, Base + 1})
					{
						if (!CompareField(FieldIndex)) { return false; }
					}
				}
			}
			++OutCount;
		}
		return OutCount > 0;
	}

	/** 状态记录完整性、确定性重演与非法快照拒绝验证。 */
	class FJoltT103Scenario final : public FScenarioBase
	{
	public:
		FJoltT103Scenario() : FScenarioBase(TEXT("T103"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 250.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.MaxPitchRollAngle = 15.0f;
			Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.bUseTwoBodyTireConstraint = true;
			};
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			// 预先挂入 1 挡：快照保存的变速箱状态与后续固定输入一致，避免恢复首步因输入序列号重置挡位。
			if (Vehicle) { Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 1); }
			Harness.SetVehicleLabel(0, TEXT("state_roundtrip_replay"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			UCirrovaVehicleComponent* Component = GetTestComponent(Harness, 0);
			if (!Component) { return; }
			const uint32 TireTypeHash = CirrovaNetworkTypeHash(TEXT("Cirrova.TireConstraintState"));
			const uint32 StabilityTypeHash = CirrovaNetworkTypeHash(TEXT("Cirrova.StabilityState"));
			const uint32 SolverTypeHash = CirrovaNetworkTypeHash(TEXT("Cirrova.SolverRows"));

			if (Stage == EStage::StageSave)
			{
				if (Elapsed < 1.0f) { return; }
				const bool bOk = Component->TrySaveStateSnapshot(SnapshotA);
				AddCheck(bOk, TEXT("保存状态快照失败"));
				AddCheck(SnapshotA.ProtocolVersion == FCirrovaNetworkLimits::ProtocolVersion, TEXT("快照协议版本错误"));
				AddCheck(SnapshotA.LayoutHash != 0, TEXT("快照布局哈希为 0"));
				AddCheck(SnapshotA.bHasChassisPose, TEXT("快照缺少底盘位姿"));
				AddCheck(SnapshotA.Records.Num() > 0
					&& SnapshotA.Records.Num() <= static_cast<int32>(FCirrovaNetworkLimits::MaxUnits),
					FString::Printf(TEXT("快照记录数异常 %d"), SnapshotA.Records.Num()));

				bool bSorted = true;
				bool bRecordsValid = true;
				bool bHasPrev = false;
				uint32 PrevKeyHash = 0;
				int32 TireCount = 0;
				int32 StabilityCount = 0;
				int32 SolverCount = 0;
				int32 NewRecordCount = 0;
				NewRecordIndex = INDEX_NONE;
				for (int32 RecordIndex = 0; RecordIndex < SnapshotA.Records.Num(); ++RecordIndex)
				{
					const FCirrovaNetworkStateRecord& Record = SnapshotA.Records[RecordIndex];
					if (bHasPrev && Record.KeyHash <= PrevKeyHash) { bSorted = false; }
					PrevKeyHash = Record.KeyHash;
					bHasPrev = true;
					const int32 MaxValues = static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit);
					if (Record.Version != FCirrovaNetworkLimits::StateRecordVersion
						|| Record.FieldCount > MaxValues)
					{
						bRecordsValid = false;
					}
					const int32 ValueCount = FMath::Min(static_cast<int32>(Record.FieldCount), MaxValues);
					for (int32 ValueIndex = 0; ValueIndex < ValueCount; ++ValueIndex)
					{
						if (!FMath::IsFinite(Record.Values[ValueIndex]))
						{
							bRecordsValid = false;
							break;
						}
					}
					if (Record.TypeHash == TireTypeHash) { ++TireCount; }
					if (Record.TypeHash == StabilityTypeHash) { ++StabilityCount; }
					if (Record.TypeHash == SolverTypeHash) { ++SolverCount; }
					if (FJoltT103IsNewRecordType(Record.TypeHash, TireTypeHash, StabilityTypeHash, SolverTypeHash))
					{
						++NewRecordCount;
						if (NewRecordIndex == INDEX_NONE && Record.FieldCount > 0) { NewRecordIndex = RecordIndex; }
					}
				}
				AddCheck(bSorted, TEXT("快照记录未按 KeyHash 严格升序唯一"));
				AddCheck(bRecordsValid, TEXT("快照记录版本/字段数/值有效性异常"));
				AddCheck(TireCount >= 1, TEXT("快照缺少 TireConstraintState 记录"));
				AddCheck(StabilityCount >= 1, TEXT("快照缺少 StabilityState 记录"));
				AddCheck(SolverCount >= 1, TEXT("快照缺少 SolverRows 记录"));
				AddMetric(TEXT("snapshot_records"), SnapshotA.Records.Num());
				AddMetric(TEXT("new_state_records"), NewRecordCount);
				AddMetric(TEXT("tire_state_records"), TireCount);
				AddMetric(TEXT("stability_records"), StabilityCount);
				AddMetric(TEXT("solver_row_records"), SolverCount);
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					const FString KeyA = FString::Printf(TEXT("Wheel.%d.TireState.A"), WheelIndex);
					const FCirrovaNetworkStateRecord* RecordA =
						FJoltT103FindRecord(SnapshotA.Records, CirrovaNetworkStableKeyHash(KeyA));
					AddCheck(RecordA != nullptr && RecordA->TypeHash == TireTypeHash,
						FString::Printf(TEXT("缺少或类型错误的轮胎状态记录 %s"), *KeyA));
				}
				const FCirrovaNetworkStateRecord* StabilityRecord =
					FJoltT103FindRecord(SnapshotA.Records, CirrovaNetworkStableKeyHash(TEXT("Runtime.Stability")));
				AddCheck(StabilityRecord != nullptr && StabilityRecord->TypeHash == StabilityTypeHash,
					TEXT("缺少或类型错误的 Runtime.Stability 记录"));
				const FCirrovaNetworkStateRecord* SolverRecord =
					FJoltT103FindRecord(SnapshotA.Records, CirrovaNetworkStableKeyHash(TEXT("Runtime.SolverRows.0")));
				AddCheck(SolverRecord != nullptr && SolverRecord->TypeHash == SolverTypeHash,
					TEXT("缺少或类型错误的 Runtime.SolverRows.0 记录"));

				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				LocationA = Latest ? Latest->Location : FVector::ZeroVector;
				FCirrovaVehicleTelemetry SaveTelemetry;
				CheckLatestAndTelemetry(Harness, 0, TEXT("save_snapshot"), &SaveTelemetry);
				AddCheck(SaveTelemetry.Gear == 1,
					FString::Printf(TEXT("快照保存时挡位 %d != 1，重演挡位状态不一致"), SaveTelemetry.Gear));
				FString SettingsError;
				const bool bValidSettings = Component->ValidateResolvedSettings(SettingsError);
				AddCheck(bValidSettings,
					FString::Printf(TEXT("载具解析设置无效：%s"), *SettingsError));
				FCirrovaNetworkBridge* Bridge = Component->GetNetworkBridgeForPhysicsThread();
				AddCheck(Bridge != nullptr, TEXT("网络桥不存在，无法检查快照应用计数"));
				if (Bridge)
				{
					bHasBridgeCounters = true;
					ApplyFailedBefore = Bridge->ApplyFailedCount.load();
					SerializationRejectedBefore = Bridge->SerializationRejectedCount.load();
				}
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0))
				{
					Vehicle->SetInputs(0.6f, 0.0f, 0.0f, 1);
				}
				SavedTime = Elapsed;
				TicksSinceSave = 0;
				Stage = EStage::StageBaseline;
				return;
			}

			if (Stage == EStage::StageBaseline)
			{
				++TicksSinceSave;
				if (TicksSinceSave < ReplayTicks) { return; }
				CheckLatestAndTelemetry(Harness, 0, TEXT("baseline_end"));
				AddCheck(FJoltT103CaptureSample(Harness, 0, BaselineEnd), TEXT("基准结束采样无效"));
				bBaselineSnapshotOk = Component->TrySaveStateSnapshot(SnapshotBaselineEnd);
				AddCheck(bBaselineSnapshotOk, TEXT("基准结束快照保存失败"));
				FString RestoreError;
				const bool bRestored = Component->TryRestoreStateSnapshot(SnapshotA, &RestoreError);
				AddCheck(bRestored, FString::Printf(TEXT("重演前恢复快照失败：%s"), *RestoreError));
				RestoreTime = Elapsed;
				TicksSinceRestore = 0;
				Stage = EStage::StageReplay;
				return;
			}

			if (Stage == EStage::StageReplay)
			{
				++TicksSinceRestore;
				if (TicksSinceRestore < ReplayTicks) { return; }
				CheckLatestAndTelemetry(Harness, 0, TEXT("replay_end"));
				AddCheck(FJoltT103CaptureSample(Harness, 0, ReplayEnd), TEXT("重演结束采样无效"));
				bReplaySnapshotOk = Component->TrySaveStateSnapshot(SnapshotReplay);
				AddCheck(bReplaySnapshotOk, TEXT("重演结束快照保存失败"));
				const float PosErrorCm = static_cast<float>(FVector::Dist(ReplayEnd.Location, BaselineEnd.Location));
				const float VelErrorMps = static_cast<float>(FVector::Dist(ReplayEnd.Velocity, BaselineEnd.Velocity)) * 0.01f;
				const float RpmError = FMath::Abs(ReplayEnd.EngineRPM - BaselineEnd.EngineRPM);
				float OmegaError = 0.0f;
				const int32 OmegaCount = FMath::Min(ReplayEnd.WheelOmega.Num(), BaselineEnd.WheelOmega.Num());
				for (int32 WheelIndex = 0; WheelIndex < OmegaCount; ++WheelIndex)
				{
					OmegaError = FMath::Max(OmegaError,
						FMath::Abs(ReplayEnd.WheelOmega[WheelIndex] - BaselineEnd.WheelOmega[WheelIndex]));
				}
				AddMetric(TEXT("baseline_elapsed_s"), SavedTime);
				AddMetric(TEXT("restore_elapsed_s"), RestoreTime);
				AddMetric(TEXT("replay_pos_error_cm"), PosErrorCm);
				AddMetric(TEXT("replay_vel_error_mps"), VelErrorMps);
				AddMetric(TEXT("replay_rpm_error"), RpmError);
				AddMetric(TEXT("replay_wheel_omega_error_rad_s"), OmegaError);
				AddCheck(PosErrorCm < 25.0f, FString::Printf(TEXT("重演位置偏差 %.2f cm"), PosErrorCm));
				AddCheck(VelErrorMps < 0.3f, FString::Printf(TEXT("重演速度偏差 %.3f m/s"), VelErrorMps));
				AddCheck(RpmError < 50.0f, FString::Printf(TEXT("重演 RPM 偏差 %.1f"), RpmError));
				AddCheck(ReplayEnd.Gear == BaselineEnd.Gear,
					FString::Printf(TEXT("重演挡位不一致 %d vs %d"), ReplayEnd.Gear, BaselineEnd.Gear));
				AddCheck(OmegaError < 5.0f,
					FString::Printf(TEXT("重演轮角速度偏差 %.3f rad/s"), OmegaError));
				if (bBaselineSnapshotOk && bReplaySnapshotOk)
				{
					float SnapshotMaxDiff = 0.0f;
					const bool bSnapshotMatch = CompareSnapshots(
						SnapshotBaselineEnd, SnapshotReplay, 1.0f, SnapshotMaxDiff);
					AddMetric(TEXT("replay_snapshot_max_diff"), SnapshotMaxDiff);
					AddCheck(bSnapshotMatch,
						FString::Printf(TEXT("重演前后状态记录不一致（最大差 %.4f）"), SnapshotMaxDiff));
					float NewRecordMaxDiff = 0.0f;
					int32 NewRecordCount = 0;
					const bool bNewRecordMatch = FJoltT103CompareNewRecords(
						SnapshotBaselineEnd,
						SnapshotReplay,
						TireTypeHash,
						StabilityTypeHash,
						SolverTypeHash,
						1.0f,
						NewRecordMaxDiff,
						NewRecordCount);
					AddMetric(TEXT("replay_new_record_max_diff"), NewRecordMaxDiff);
					AddMetric(TEXT("replay_new_record_count"), NewRecordCount);
					AddCheck(bNewRecordMatch && NewRecordCount > 0,
						FString::Printf(TEXT("重演前后新状态记录不一致（最大差 %.4f，数量 %d）"),
							NewRecordMaxDiff, NewRecordCount));
				}

				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0))
				{
					Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 1);
				}
				FString StationaryError;
				const bool bStationaryRestored = Component->TryRestoreStateSnapshot(SnapshotA, &StationaryError);
				AddCheck(bStationaryRestored,
					FString::Printf(TEXT("恢复后状态校验前恢复快照失败：%s"), *StationaryError));
				TicksSinceStationaryRestore = 0;
				Stage = EStage::StageStationaryCheck;
				return;
			}

			if (Stage == EStage::StageStationaryCheck)
			{
				++TicksSinceStationaryRestore;
				if (TicksSinceStationaryRestore < 1) { return; }
				CheckLatestAndTelemetry(Harness, 0, TEXT("stationary_restore"));
				FCirrovaStateSnapshot SnapshotB;
				if (Component->TrySaveStateSnapshot(SnapshotB))
				{
					float NewMaxDiff = 0.0f;
					int32 NewCount = 0;
					const bool bNewMatch = FJoltT103CompareStationaryNewRecords(
						SnapshotA, SnapshotB, TireTypeHash, StabilityTypeHash, SolverTypeHash,
						0.05f, NewMaxDiff, NewCount);
					AddMetric(TEXT("stationary_new_record_max_diff"), NewMaxDiff);
					AddMetric(TEXT("stationary_new_record_count"), NewCount);
					AddCheck(bNewMatch && NewCount > 0,
						FString::Printf(TEXT("恢复后新状态记录不一致（最大差 %.4f，数量 %d）"), NewMaxDiff, NewCount));
				}
				else
				{
					AddFailure(TEXT("恢复后保存快照失败"));
				}
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				if (Latest)
				{
					const float PosErrorCm = static_cast<float>(FVector::Dist(Latest->Location, LocationA));
					AddMetric(TEXT("restore_pos_error_cm"), PosErrorCm);
					AddCheck(PosErrorCm < 15.0f, FString::Printf(TEXT("恢复后位置偏差 %.1f cm"), PosErrorCm));
					AddCheck(LatestSpeedMps(Harness, 0) < 0.5f,
						FString::Printf(TEXT("恢复后速度过大 %.3f"), LatestSpeedMps(Harness, 0)));
				}

				if (!SnapshotA.Records.IsValidIndex(NewRecordIndex))
				{
					AddFailure(TEXT("未找到可篡改的新状态记录"));
				}
				else
				{
					FCirrovaStateSnapshot BadFieldSnapshot = SnapshotA;
					BadFieldSnapshot.Records[NewRecordIndex].FieldCount =
						static_cast<uint8>(FCirrovaNetworkLimits::MaxValuesPerUnit + 1);
					FString BadFieldError;
					AddCheck(!Component->TryRestoreStateSnapshot(BadFieldSnapshot, &BadFieldError),
						TEXT("超限 FieldCount 快照未被拒绝"));
					AddCheck(!BadFieldError.IsEmpty(), TEXT("超限 FieldCount 快照拒绝未返回错误"));

					FCirrovaStateSnapshot BadValueSnapshot = SnapshotA;
					if (BadValueSnapshot.Records[NewRecordIndex].FieldCount == 0)
					{
						BadValueSnapshot.Records[NewRecordIndex].FieldCount = 1;
					}
					BadValueSnapshot.Records[NewRecordIndex].Values[0] = std::numeric_limits<float>::quiet_NaN();
					FString BadValueError;
					AddCheck(!Component->TryRestoreStateSnapshot(BadValueSnapshot, &BadValueError),
						TEXT("含 NaN 状态记录的快照未被拒绝"));
					AddCheck(!BadValueError.IsEmpty(), TEXT("含 NaN 状态记录的快照拒绝未返回错误"));
				}

				FCirrovaStateSnapshot BadSnapshot = SnapshotA;
				BadSnapshot.ProtocolVersion = 999;
				FString BadError;
				AddCheck(!Component->TryRestoreStateSnapshot(BadSnapshot, &BadError), TEXT("非法协议快照未被拒绝"));
				AddCheck(!BadError.IsEmpty(), TEXT("非法快照未返回错误"));

				if (bHasBridgeCounters)
				{
					if (FCirrovaNetworkBridge* Bridge = Component->GetNetworkBridgeForPhysicsThread())
					{
						const int32 ApplyFailed = Bridge->ApplyFailedCount.load();
						const int32 SerializationRejected = Bridge->SerializationRejectedCount.load();
						AddMetric(TEXT("apply_failed_count"), ApplyFailed);
						AddMetric(TEXT("serialization_rejected_count"), SerializationRejected);
						AddCheck(ApplyFailed == ApplyFailedBefore, TEXT("快照恢复/重演期间出现物理线程应用失败"));
						AddCheck(SerializationRejected == SerializationRejectedBefore,
							TEXT("快照恢复/重演期间序列化拒绝计数增长"));
					}
				}
				Complete(TEXT("状态记录完整性/TireState/Stability/SolverRows 覆盖、确定性重演与非法快照拒绝验证通过"));
				Stage = EStage::StageDone;
				return;
			}
		}

	private:
		enum class EStage
		{
			StageSave = 0,
			StageBaseline = 1,
			StageReplay = 2,
			StageStationaryCheck = 3,
			StageDone = 4
		};

		static constexpr int32 ReplayTicks = 30;
		FCirrovaStateSnapshot SnapshotA;
		FCirrovaStateSnapshot SnapshotBaselineEnd;
		FCirrovaStateSnapshot SnapshotReplay;
		FJoltT103SampleState BaselineEnd;
		FJoltT103SampleState ReplayEnd;
		FVector LocationA = FVector::ZeroVector;
		EStage Stage = EStage::StageSave;
		float SavedTime = 0.0f;
		float RestoreTime = 0.0f;
		int32 TicksSinceSave = 0;
		int32 TicksSinceRestore = 0;
		int32 TicksSinceStationaryRestore = 0;
		int32 NewRecordIndex = INDEX_NONE;
		int32 ApplyFailedBefore = 0;
		int32 SerializationRejectedBefore = 0;
		bool bHasBridgeCounters = false;
		bool bBaselineSnapshotOk = false;
		bool bReplaySnapshotOk = false;
	};
#pragma endregion

#pragma region T104 TrackedStraightSteerPivot
	/** 履带直线/差速转向/原地 pivot 遥测验证。 */
	class FJoltT104Scenario final : public FScenarioBase
	{
	public:
		FJoltT104Scenario() : FScenarioBase(TEXT("T104"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 400.0f);
			Harness.SpawnGround(Ground);
			for (int32 Index = 0; Index < 3; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
				{
					ConfigureTrackedVehicle(Vehicle);
				};
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 1) * 22.0f),
					Setup);
				if (Vehicle)
				{
					Vehicle->SetInputs(Index == 1 ? 0.7f : 0.8f, Index == 1 ? 0.6f : 0.0f, 0.0f, 1);
					if (Index == 2)
					{
						if (UCirrovaVehicleComponent* Component = Vehicle->GetVehicleComponent())
						{
							Component->SetTrackRatios(1.0f, -1.0f);
						}
					}
				}
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("tracked_straight")
					: (Index == 1 ? TEXT("tracked_steer") : TEXT("tracked_pivot")));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.4f) { return; }
			FCirrovaVehicleTelemetry Telemetry[3];
			for (int32 Index = 0; Index < 3; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				CheckLatestAndTelemetry(Harness, Index, Label, &Telemetry[Index]);
				AddCheck(Telemetry[Index].bTrackedVehicle, Label + TEXT(" 遥测未标记履带载具"));
				AddCheck(Telemetry[Index].Tracks.Num() == 2, Label + TEXT(" 履带数不为 2"));
				AddCheck(Telemetry[Index].WheelCount == 4, Label + TEXT(" 轮数不为 4"));
				AddCheck(LatestContactCount(Harness, Index) >= 2, Label + TEXT(" 履带未接地"));
				for (int32 TrackIndex = 0; TrackIndex < Telemetry[Index].Tracks.Num(); ++TrackIndex)
				{
					const FCirrovaTrackTelemetry& Track = Telemetry[Index].Tracks[TrackIndex];
					AddCheck(Track.StableId == TrackIndex, Label + TEXT(" 履带稳定 ID 异常"));
					AddCheck(Track.Side == TrackIndex, Label + TEXT(" 履带侧别异常"));
					AddCheck(Track.WheelCount == 2, Label + TEXT(" 履带轮数不为 2"));
					AddCheck(FMath::IsFinite(Track.Omega), Label + TEXT(" 履带角速度非有限"));
					AddMetric(VehicleMetricName(Index, TrackIndex == 0 ? TEXT("track_l_omega") : TEXT("track_r_omega")), Track.Omega);
				}
				if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index))
				{
					FString Error;
					const bool bValidSettings = Component->ValidateResolvedSettings(Error);
					AddCheck(bValidSettings,
						FString::Printf(TEXT("%s 履带配置校验失败：%s"), *Label, *Error));
					AddCheck(Component->GetWheelStates().Num() == 4, Label + TEXT(" 车轮状态数不为 4"));
				}
				AddMetric(VehicleMetricName(Index, TEXT("speed_mps")), LatestSpeedMps(Harness, Index));
			}

			AddCheck(LatestSpeedMps(Harness, 0) > 0.2f,
				FString::Printf(TEXT("履带直线驱动速度不足 %.3f"), LatestSpeedMps(Harness, 0)));
			if (Telemetry[0].Tracks.Num() == 2)
			{
				AddCheck(FMath::Abs(Telemetry[0].Tracks[0].RatioInput - 1.0f) < 0.02f
					&& FMath::Abs(Telemetry[0].Tracks[1].RatioInput - 1.0f) < 0.02f,
					TEXT("履带直线默认比例不为 1/1"));
			}
			AddCheck(LatestSpeedMps(Harness, 1) > 0.15f,
				FString::Printf(TEXT("履带转向驱动速度不足 %.3f"), LatestSpeedMps(Harness, 1)));
			if (Telemetry[1].Tracks.Num() == 2)
			{
				AddCheck(FMath::Abs(Telemetry[1].Tracks[0].RatioInput - 0.4f) < 0.03f
					&& FMath::Abs(Telemetry[1].Tracks[1].RatioInput - 1.0f) < 0.03f,
					TEXT("履带转向默认左右比不符合 0.4/1.0"));
			}

			if (Telemetry[2].Tracks.Num() == 2)
			{
				AddCheck(FMath::Abs(Telemetry[2].Tracks[0].RatioInput - 1.0f) < 0.02f
					&& FMath::Abs(Telemetry[2].Tracks[1].RatioInput + 1.0f) < 0.02f,
					TEXT("显式履带 pivot 比例输入未保留"));
			}
			AddCheck(FMath::Abs(Telemetry[2].LeftTrackOmega) > 0.01f,
				TEXT("履带 pivot 未产生履带角速度"));
			AddCheck(Telemetry[2].LeftTrackOmega * Telemetry[2].RightTrackOmega <= 0.0f,
				TEXT("履带 pivot 左右角速度未反向"));
			const float PivotSumTolerance = 0.1f * FMath::Max(FMath::Abs(Telemetry[2].LeftTrackOmega),
				FMath::Abs(Telemetry[2].RightTrackOmega)) + 0.05f;
			AddCheck(FMath::Abs(Telemetry[2].LeftTrackOmega + Telemetry[2].RightTrackOmega) <= PivotSumTolerance,
				FString::Printf(TEXT("履带 pivot 比例约束未守恒：%.3f / %.3f"),
					Telemetry[2].LeftTrackOmega, Telemetry[2].RightTrackOmega));
			Complete(TEXT("履带直线/差速转向/显式 pivot 与遥测验证通过"));
		}
	};
#pragma endregion

#pragma region T105 TrackedBrakeTorqueAndSync
	/** 履带制动、左右比同步与倒挡验证。 */
	class FJoltT105Scenario final : public FScenarioBase
	{
	public:
		FJoltT105Scenario() : FScenarioBase(TEXT("T105"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 500.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup BrakeSetup;
			BrakeSetup.bEnableAerodynamics = false;
			BrakeSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				ConfigureTrackedVehicle(Vehicle);
			};
			ACirrovaTestVehicle* V0 = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -24.0f), BrakeSetup);
			if (V0) { V0->SetInputs(0.8f, 0.0f, 0.0f, 1); }
			Harness.SetVehicleLabel(0, TEXT("tracked_brake"));

			FCirrovaTestVehicleSetup RatioSetup = BrakeSetup;
			ACirrovaTestVehicle* V1 = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 0.0f), RatioSetup);
			if (V1)
			{
				V1->SetInputs(0.7f, 0.0f, 0.0f, 1);
				if (UCirrovaVehicleComponent* Component = V1->GetVehicleComponent())
				{
					Component->SetTrackRatios(0.8f, 0.4f);
				}
			}
			Harness.SetVehicleLabel(1, TEXT("tracked_diff_ratio"));

			FCirrovaTestVehicleSetup ReverseSetup;
			ReverseSetup.bEnableAerodynamics = false;
			ReverseSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				ConfigureTrackedVehicle(Vehicle);
				Vehicle.ReverseGearRatios = {0.8f};
				Vehicle.bAutoReverse = false;
			};
			ACirrovaTestVehicle* V2 = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 24.0f), ReverseSetup);
			if (V2)
			{
				V2->SetInputs(0.6f, 0.0f, 0.0f, 0);
				if (UCirrovaVehicleComponent* Component = V2->GetVehicleComponent())
				{
					Component->SetGear(-1);
				}
			}
			Harness.SetVehicleLabel(2, TEXT("tracked_reverse"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (!bBraked && Elapsed >= 0.8f)
			{
				bBraked = true;
				SpeedBeforeBrake = LatestSpeedMps(Harness, 0);
				if (ACirrovaTestVehicle* V0 = Harness.GetVehicle(0))
				{
					V0->SetInputs(0.0f, 0.0f, 1.0f, 1);
				}
			}
			if (Elapsed < 1.6f) { return; }

			FCirrovaVehicleTelemetry T0;
			FCirrovaVehicleTelemetry T1;
			FCirrovaVehicleTelemetry T2;
			CheckLatestAndTelemetry(Harness, 0, TEXT("brake"), &T0);
			CheckLatestAndTelemetry(Harness, 1, TEXT("diff"), &T1);
			CheckLatestAndTelemetry(Harness, 2, TEXT("reverse"), &T2);
			for (int32 Index = 0; Index < 3; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				AddCheck(LatestContactCount(Harness, Index) >= 2, Label + TEXT(" 未接地"));
				const FCirrovaVehicleTelemetry* TrackTelemetry = Index == 0 ? &T0 : (Index == 1 ? &T1 : &T2);
				const bool bTrackTelemetryValid = TrackTelemetry->bTrackedVehicle
					&& TrackTelemetry->Tracks.Num() == 2
					&& IsFiniteTelemetry(*TrackTelemetry);
				AddCheck(bTrackTelemetryValid, Label + TEXT(" 履带遥测数量/标志或数值异常"));
			}
			const float BrakeSpeed = LatestSpeedMps(Harness, 0);
			AddMetric(TEXT("speed_before_brake_mps"), SpeedBeforeBrake);
			AddMetric(TEXT("speed_after_brake_mps"), BrakeSpeed);
			AddCheck(SpeedBeforeBrake > 0.2f,
				FString::Printf(TEXT("制动前速度不足 %.3f"), SpeedBeforeBrake));
			AddCheck(BrakeSpeed < SpeedBeforeBrake * 0.85f,
				FString::Printf(TEXT("履带制动未显著减速 %.3f -> %.3f"), SpeedBeforeBrake, BrakeSpeed));
			if (T0.Tracks.Num() == 2)
			{
				AddCheck(T0.Tracks[0].BrakeSignal > 0.5f, TEXT("履带制动信号未写入"));
				AddCheck(T0.Tracks[0].BrakeTorqueCapacity > 1000.0f, TEXT("履带制动容量未生效"));
				AddMetric(TEXT("track_brake_signal"), T0.Tracks[0].BrakeSignal);
			}
			if (T1.Tracks.Num() == 2)
			{
				AddCheck(FMath::Abs(T1.Tracks[0].RatioInput - 0.8f) < 0.03f
					&& FMath::Abs(T1.Tracks[1].RatioInput - 0.4f) < 0.03f,
					TEXT("履带左右比输入未按 0.8/0.4 生效"));
			}
			AddCheck(LatestSpeedMps(Harness, 1) > 0.1f, TEXT("履带差速比车辆未移动"));
			AddCheck(FMath::Abs(T2.LeftTrackOmega) + FMath::Abs(T2.RightTrackOmega) > 0.001f, TEXT("履带倒挡无角速度"));
			if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, 2))
			{
				AddCheck(Component->GetCurrentGear() == -1, TEXT("履带倒挡挡位未生效"));
			}
			AddMetric(TEXT("reverse_speed_mps"), LatestSpeedMps(Harness, 2));
			AddMetric(TEXT("diff_speed_mps"), LatestSpeedMps(Harness, 1));
			Complete(TEXT("履带制动/左右比同步/倒挡遥测验证通过"));
		}

	private:
		bool bBraked = false;
		float SpeedBeforeBrake = 0.0f;
	};
#pragma endregion

#pragma region T106 TrackedStateRoundTripRebuild
	/** 履带状态快照/恢复与拓扑重建验证。 */
	class FJoltT106Scenario final : public FScenarioBase
	{
	public:
		FJoltT106Scenario() : FScenarioBase(TEXT("T106"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 400.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				ConfigureTrackedVehicle(Vehicle);
			};
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			if (Vehicle) { Vehicle->SetInputs(0.7f, 0.0f, 0.0f, 1); }
			Harness.SetVehicleLabel(0, TEXT("tracked_roundtrip_rebuild"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			UCirrovaVehicleComponent* Component = GetTestComponent(Harness, 0);
			if (!Component) { return; }
			if (!bBrakeRequested && Elapsed >= 0.8f)
			{
				bBrakeRequested = true;
				BrakeTime = Elapsed;
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0))
				{
					Vehicle->SetInputs(0.0f, 0.0f, 1.0f, 1);
				}
			}
			if (!bInputsCleared && bBrakeRequested && Elapsed >= BrakeTime + 0.7f)
			{
				bInputsCleared = true;
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0))
				{
					Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
				}
			}
			if (!bSaved && bInputsCleared && Elapsed >= BrakeTime + 0.9f)
			{
				bSaved = true;
				AddCheck(Component->TrySaveStateSnapshot(SnapshotA), TEXT("履带快照保存失败"));
				AddCheck(SnapshotA.Records.Num() > 0, TEXT("履带快照无状态记录"));
				AddCheck(LatestSpeedMps(Harness, 0) < 0.5f,
					FString::Printf(TEXT("履带快照前未制动停稳（%.3f m/s）"), LatestSpeedMps(Harness, 0)));
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				LocationA = Latest ? Latest->Location : FVector::ZeroVector;
				AddMetric(TEXT("track_snapshot_records"), SnapshotA.Records.Num());
				SavedTime = Elapsed;
			}
			if (bSaved && !bRebuilt && Elapsed >= SavedTime + 0.15f)
			{
				bRebuilt = true;
				FString Error;
				const bool bOk = Component->TryRebuildTopology(Error);
				AddCheck(bOk, FString::Printf(TEXT("履带拓扑重建失败：%s"), *Error));
				RebuildTime = Elapsed;
			}
			if (bRebuilt && !bRestored && Elapsed >= RebuildTime + 0.2f)
			{
				bRestored = true;
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0))
				{
					Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
				}
				FString RestoreError;
				const bool bRestoreOk = Component->TryRestoreStateSnapshot(SnapshotA, &RestoreError);
				AddCheck(bRestoreOk,
					FString::Printf(TEXT("履带恢复快照失败：%s"), *RestoreError));
				RestoreTime = Elapsed;
			}
			if (bRestored && !bChecked && Elapsed >= RestoreTime + 0.2f)
			{
				bChecked = true;
				FCirrovaVehicleTelemetry Telemetry;
				CheckLatestAndTelemetry(Harness, 0, TEXT("tracked_after_rebuild"), &Telemetry);
				AddCheck(Telemetry.bTrackedVehicle, TEXT("重建后非履带标志"));
				AddCheck(Telemetry.Tracks.Num() == 2, TEXT("重建后履带数不为 2"));
				AddCheck(LatestContactCount(Harness, 0) >= 2, TEXT("重建后履带未接地"));
				const bool bSnapshotSaved = Component->TrySaveStateSnapshot(SnapshotB);
				AddCheck(bSnapshotSaved, TEXT("履带重建后快照保存失败"));
				if (bSnapshotSaved)
				{
					float MaxDiff = 0.0f;
					const bool bMatch = CompareSnapshots(SnapshotA, SnapshotB, 3.0f, MaxDiff);
					AddMetric(TEXT("tracked_restore_max_diff"), MaxDiff);
					AddCheck(bMatch, FString::Printf(TEXT("履带重建/恢复后记录不一致（%.3f）"), MaxDiff));
				}
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				if (Latest)
				{
					const float PoseError = static_cast<float>(FVector::Dist(Latest->Location, LocationA) * 0.01);
					AddMetric(TEXT("tracked_restore_pose_error_m"), PoseError);
					AddCheck(PoseError < 1.2f, FString::Printf(TEXT("履带恢复后位置偏差过大 %.2f m"), PoseError));
				}
				FString Error;
				AddCheck(Component->ValidateResolvedSettings(Error), TEXT("履带重建后解析设置无效"));
				Complete(TEXT("履带状态快照/恢复与拓扑重建后遥测稳定验证通过"));
			}
		}

	private:
		FCirrovaStateSnapshot SnapshotA;
		FCirrovaStateSnapshot SnapshotB;
		FVector LocationA = FVector::ZeroVector;
		bool bBrakeRequested = false;
		bool bInputsCleared = false;
		bool bSaved = false;
		bool bRebuilt = false;
		bool bRestored = false;
		bool bChecked = false;
		float BrakeTime = 0.0f;
		float SavedTime = 0.0f;
		float RebuildTime = 0.0f;
		float RestoreTime = 0.0f;
	};
#pragma endregion

#pragma region T107 MotorcycleLeanAssist
	/** 倾角辅助启用/禁用遥测与直立保持验证。 */
	class FJoltT107Scenario final : public FScenarioBase
	{
	public:
		FJoltT107Scenario() : FScenarioBase(TEXT("T107"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 250.0f);
			Harness.SpawnGround(Ground);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.LeanAssist.bEnabled = Index == 0;
				Setup.LeanAssist.bEnableLeanController = true;
				Setup.LeanAssist.MaxLeanAngleDeg = 30.0f;
				Setup.LeanAssist.LeanSmoothingFactor = 0.8f;
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 0.5f) * 12.0f),
					Setup);
				if (Vehicle) { Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0); }
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("lean_enabled") : TEXT("lean_disabled"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.3f) { return; }
			FCirrovaVehicleTelemetry Enabled;
			FCirrovaVehicleTelemetry Disabled;
			CheckLatestAndTelemetry(Harness, 0, TEXT("lean_enabled"), &Enabled);
			CheckLatestAndTelemetry(Harness, 1, TEXT("lean_disabled"), &Disabled);
			AddCheck(Enabled.bLeanAssistEnabled, TEXT("倾角辅助启用遥测未标记"));
			AddCheck(!Disabled.bLeanAssistEnabled, TEXT("倾角辅助禁用遥测标记错误"));
			AddCheck(std::isfinite(Enabled.LeanTargetAngleDeg)
				&& std::isfinite(Enabled.LeanCurrentAngleDeg)
				&& std::isfinite(Enabled.LeanAssistTorqueNm)
				&& std::isfinite(Enabled.LeanIntegralRadS), TEXT("倾角辅助遥测非有限"));
			AddCheck(FMath::Abs(Enabled.LeanTargetAngleDeg) <= 31.0f,
				FString::Printf(TEXT("倾角目标超限 %.2f deg"), Enabled.LeanTargetAngleDeg));
			AddCheck(FMath::Abs(Enabled.LeanCurrentAngleDeg) < 10.0f,
				FString::Printf(TEXT("倾角辅助启用车辆未保持直立 %.2f deg"), Enabled.LeanCurrentAngleDeg));
			AddCheck(FMath::Abs(Disabled.LeanCurrentAngleDeg) < 10.0f, TEXT("禁用倾角辅助车辆姿态异常"));
			for (int32 Index = 0; Index < 2; ++Index)
			{
				const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(Index);
				if (Samples.IsEmpty()) { continue; }
				const FVehicleStat Stat = ComputeVehicleStat(Samples, 0.3, Samples.Last().Time, FVector::UpVector);
				AddCheck(Stat.bAllFinite, FString::Printf(TEXT("v%d 采样非有限"), Index));
				AddMetric(VehicleMetricName(Index, TEXT("max_tilt_deg")), Stat.MaxTiltDegrees);
				AddCheck(Stat.MaxTiltDegrees < 15.0f,
					FString::Printf(TEXT("v%d 直立保持失败 %.1f 度"), Index, Stat.MaxTiltDegrees));
			}
			AddMetric(TEXT("lean_target_deg"), Enabled.LeanTargetAngleDeg);
			AddMetric(TEXT("lean_current_deg"), Enabled.LeanCurrentAngleDeg);
			AddMetric(TEXT("lean_torque_nm"), Enabled.LeanAssistTorqueNm);
			Complete(TEXT("倾角辅助启用/禁用遥测与直立保持验证通过"));
		}
	};
#pragma endregion

#pragma region T108 MotorcycleLeanSteeringLimit
	/** 倾角限转向随速度限幅转角验证。 */
	class FJoltT108Scenario final : public FScenarioBase
	{
	public:
		FJoltT108Scenario() : FScenarioBase(TEXT("T108"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 400.0f);
			Harness.SpawnGround(Ground);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.LeanAssist.bEnabled = true;
				Setup.LeanAssist.bEnableLeanController = false;
				Setup.LeanAssist.MaxLeanAngleDeg = 45.0f;
				Setup.LeanAssist.bEnableLeanSteeringLimit = Index == 0;
				Setup.LeanAssist.LeanWheelBaseOverrideCm = 280.0f;
				Setup.LeanAssist.LeanSteeringLimitSafety = 1.0f;
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 0.5f) * 16.0f),
					Setup);
				if (Vehicle) { Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0); }
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("lean_limit_on") : TEXT("lean_limit_off"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (!bVelocityApplied && Elapsed >= 0.15f)
			{
				bVelocityApplied = true;
				for (int32 Index = 0; Index < 2; ++Index)
				{
					if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
					{
						SetHeldVelocity(Vehicle, Vehicle->GetActorForwardVector(), 15.0f);
						Vehicle->SetInputs(0.2f, 1.0f, 0.0f, 1);
					}
				}
			}
			if (Elapsed < 1.3f) { return; }
			for (int32 Index = 0; Index < 2; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				FCirrovaVehicleTelemetry Telemetry;
				CheckLatestAndTelemetry(Harness, Index, Label, &Telemetry);
				AddCheck(LatestContactCount(Harness, Index) >= 2, Label + TEXT(" 未接地"));
				float MaxSteerDeg = 0.0f;
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
				if (Latest && Latest->Wheels.Num() >= 2)
				{
					MaxSteerDeg = FMath::Max(FMath::Abs(Latest->Wheels[0].SteeringAngleDegrees),
						FMath::Abs(Latest->Wheels[1].SteeringAngleDegrees));
				}
				AddMetric(VehicleMetricName(Index, TEXT("max_steer_deg")), MaxSteerDeg);
				AddCheck(MaxSteerDeg > 0.5f, Label + TEXT(" 转向角为零"));
				if (Index == 0)
				{
					AddCheck(Telemetry.bLeanSteeringLimited, TEXT("倾角限转向未标记生效"));
					AddCheck(MaxSteerDeg < 15.0f,
						FString::Printf(TEXT("倾角限转向未将转角压至上限内 %.2f"), MaxSteerDeg));
				}
				else
				{
					AddCheck(!Telemetry.bLeanSteeringLimited, TEXT("限转向关闭仍标记生效"));
					AddCheck(MaxSteerDeg > 15.0f,
						FString::Printf(TEXT("限转向关闭转角未放开 %.2f"), MaxSteerDeg));
				}
				AddMetric(VehicleMetricName(Index, TEXT("speed_mps")), LatestSpeedMps(Harness, Index));
			}
			Complete(TEXT("倾角限转向开关随速度限幅转角验证通过"));
		}

	private:
		bool bVelocityApplied = false;
	};
#pragma endregion

#pragma region T109 MotorcycleStateRoundTrip
	/** 倾角辅助状态保存/恢复记录与位姿验证。 */
	class FJoltT109Scenario final : public FScenarioBase
	{
	public:
		FJoltT109Scenario() : FScenarioBase(TEXT("T109"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 250.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.LeanAssist.bEnabled = true;
			Setup.LeanAssist.bEnableLeanController = true;
			Setup.LeanAssist.MaxLeanAngleDeg = 45.0f;
			Setup.LeanAssist.LeanSmoothingFactor = 0.8f;
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			if (Vehicle) { Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0); }
			Harness.SetVehicleLabel(0, TEXT("lean_roundtrip"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			UCirrovaVehicleComponent* Component = GetTestComponent(Harness, 0);
			if (!Component) { return; }
			if (!bSaved && Elapsed >= 1.0f)
			{
				bSaved = true;
				AddCheck(Component->TrySaveStateSnapshot(SnapshotA), TEXT("倾角辅助快照保存失败"));
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				LocationA = Latest ? Latest->Location : FVector::ZeroVector;
				SavedTime = Elapsed;
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0))
				{
					Vehicle->SetInputs(0.5f, 0.4f, 0.0f, 1);
				}
			}
			if (bSaved && !bRestored && Elapsed >= SavedTime + 0.4f)
			{
				bRestored = true;
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0))
				{
					Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
				}
				FString RestoreError;
				const bool bRestoreOk = Component->TryRestoreStateSnapshot(SnapshotA, &RestoreError);
				AddCheck(bRestoreOk,
					FString::Printf(TEXT("倾角辅助恢复快照失败：%s"), *RestoreError));
				RestoreTime = Elapsed;
			}
			if (bRestored && !bChecked && Elapsed >= RestoreTime + 0.25f)
			{
				bChecked = true;
				FCirrovaVehicleTelemetry Telemetry;
				CheckLatestAndTelemetry(Harness, 0, TEXT("lean_after_restore"), &Telemetry);
				AddCheck(Telemetry.bLeanAssistEnabled, TEXT("恢复后倾角辅助启用标志丢失"));
				AddCheck(std::isfinite(Telemetry.LeanTargetAngleDeg)
					&& std::isfinite(Telemetry.LeanCurrentAngleDeg)
					&& std::isfinite(Telemetry.LeanAssistTorqueNm)
					&& std::isfinite(Telemetry.LeanIntegralRadS), TEXT("恢复后倾角遥测非有限"));
				const bool bSnapshotSaved = Component->TrySaveStateSnapshot(SnapshotB);
				AddCheck(bSnapshotSaved, TEXT("倾角辅助恢复后快照保存失败"));
				if (bSnapshotSaved)
				{
					float MaxDiff = 0.0f;
					// 倾角采样记录含 N·s 级法向冲量（~40 N·s），容差按该量级设置；位姿另有厘米级检查。
					const bool bMatch = CompareSnapshots(SnapshotA, SnapshotB, 5.0f, MaxDiff);
					AddMetric(TEXT("lean_restore_max_diff"), MaxDiff);
					AddCheck(bMatch, FString::Printf(TEXT("倾角辅助恢复记录不一致（%.3f）"), MaxDiff));
				}
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				if (Latest)
				{
					const float PosErrorCm = static_cast<float>(FVector::Dist(Latest->Location, LocationA));
					AddMetric(TEXT("lean_restore_pos_error_cm"), PosErrorCm);
					AddCheck(PosErrorCm < 20.0f,
						FString::Printf(TEXT("倾角辅助恢复位置偏差 %.1f cm"), PosErrorCm));
				}
				Complete(TEXT("倾角辅助状态保存/恢复记录与位姿一致验证通过"));
			}
		}

	private:
		FCirrovaStateSnapshot SnapshotA;
		FCirrovaStateSnapshot SnapshotB;
		FVector LocationA = FVector::ZeroVector;
		bool bSaved = false;
		bool bRestored = false;
		bool bChecked = false;
		float SavedTime = 0.0f;
		float RestoreTime = 0.0f;
	};
#pragma endregion

#pragma region T110 VehicleStressLodBenchmark
	/** 压力场景配置。 */
	struct FJoltT110Options
	{
		bool bStressAll = false;
		int32 RequestedVehicles = 16;
	};

	/** 解析压力场景命令行覆盖项：-CirrovaStressAll[=0|1] 与 -CirrovaStressVehicles=N。 */
	FJoltT110Options JoltT110ParseOptions()
	{
		FJoltT110Options Options;
		int32 AllValue = 0;
		if (FParse::Value(FCommandLine::Get(), TEXT("CirrovaStressAll="), AllValue))
		{
			Options.bStressAll = AllValue != 0;
		}
		else
		{
			Options.bStressAll = FParse::Param(FCommandLine::Get(), TEXT("CirrovaStressAll"));
		}
		int64 VehiclesValue = 0;
		if (FParse::Value(FCommandLine::Get(), TEXT("CirrovaStressVehicles="), VehiclesValue))
		{
			Options.RequestedVehicles = static_cast<int32>(FMath::Clamp<int64>(VehiclesValue, 2, 225));
		}
		if (Options.bStressAll)
		{
			Options.RequestedVehicles = 64;
		}
		return Options;
	}

	float JoltT110ResolveTimeoutSeconds()
	{
		const FJoltT110Options Options = JoltT110ParseOptions();
		if (Options.bStressAll || Options.RequestedVehicles > 32)
		{
			return 120.0f;
		}
		return 15.0f;
	}

	/** 多载具混合 LOD 压力基准。 */
	class FJoltT110Scenario final : public FScenarioBase
	{
	public:
		FJoltT110Scenario() : FScenarioBase(TEXT("T110"), JoltT110ResolveTimeoutSeconds()) {}

	protected:
		static constexpr float SpacingM = 8.0f;
		static constexpr float SampleDurationSeconds = 1.2f;

		void SpawnRange(FCirrovaTestHarness& Harness, const int32 FirstIndex, const int32 LastIndex)
		{
			for (int32 Index = FirstIndex; Index < LastIndex; ++Index)
			{
				const int32 Column = Index % LayoutColumns;
				const int32 Row = Index / LayoutColumns;
				const float XOffsetM = (static_cast<float>(Column)
					- 0.5f * static_cast<float>(LayoutColumns - 1)) * SpacingM;
				const float YOffsetM = (static_cast<float>(Row)
					- 0.5f * static_cast<float>(LayoutRows - 1)) * SpacingM;
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.ActiveProbeInterval = (Index % 2) == 0 ? 1 : 2;
				Setup.InactiveProbeInterval = Setup.ActiveProbeInterval;
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(GroundTransform, 0.02f, XOffsetM, YOffsetM),
					Setup);
				if (Vehicle)
				{
					const float Throttle = 0.45f + 0.05f * static_cast<float>(Index % 3);
					const float Steering = (static_cast<float>(Index % 5) - 2.0f) * 0.04f;
					Vehicle->SetInputs(Throttle, Steering, 0.0f, 1);
				}
				Harness.SetVehicleLabel(Index, FString::Printf(TEXT("stress_%d_i%d"), Index, Setup.ActiveProbeInterval));
			}
		}

		void MeasurePhase(FCirrovaTestHarness& Harness, const int32 TargetCount, const bool bAddLegacyMetricNames)
		{
			const FString Prefix = FString::Printf(TEXT("n%d_"), TargetCount);
			auto AddScaledMetric = [this, &Prefix, bAddLegacyMetricNames](const TCHAR* Name, const double Value)
			{
				AddMetric(Prefix + Name, Value);
				if (bAddLegacyMetricNames) { AddMetric(Name, Value); }
			};

			int32 TotalFull = 0;
			int32 TotalPred = 0;
			int32 Interval1Full = 0;
			int32 Interval2Full = 0;
			int32 Interval1Pred = 0;
			int32 Interval2Pred = 0;
			int32 GroundedVehicles = 0;
			int32 FiniteVehicles = 0;
			float MeanSpeed = 0.0f;
			uint32 StateHash = 2166136261u;
			auto MixHash = [&StateHash](const uint32 Value)
			{
				StateHash = (StateHash ^ Value) * 16777619u;
			};

			for (int32 Index = 0; Index < TargetCount; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				FCirrovaVehicleTelemetry Telemetry;
				const bool bFinite = CheckLatestAndTelemetry(Harness, Index, Label, &Telemetry);
				if (bFinite) { ++FiniteVehicles; }
				const bool bGrounded = LatestContactCount(Harness, Index) >= 2;
				if (bGrounded) { ++GroundedVehicles; }
				AddCheck(bGrounded, Label + TEXT(" 未接地"));
				TotalFull += Telemetry.FullProbeCount;
				TotalPred += Telemetry.PredictionCount;
				MeanSpeed += LatestSpeedMps(Harness, Index);
				if ((Index % 2) == 0)
				{
					Interval1Full += Telemetry.FullProbeCount;
					Interval1Pred += Telemetry.PredictionCount;
					AddCheck(Telemetry.PredictionCount == 0, Label + TEXT(" 间隔 1 不应走预测"));
				}
				else
				{
					Interval2Full += Telemetry.FullProbeCount;
					Interval2Pred += Telemetry.PredictionCount;
					AddCheck(Telemetry.PredictionCount > 0, Label + TEXT(" 间隔 2 无预测计数"));
				}
				if (const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index))
				{
					MixHash(static_cast<uint32>(FMath::RoundToInt(Latest->Location.X * 0.1f)));
					MixHash(static_cast<uint32>(FMath::RoundToInt(Latest->Location.Y * 0.1f)));
					MixHash(static_cast<uint32>(FMath::RoundToInt(Latest->Location.Z * 0.1f)));
					MixHash(static_cast<uint32>(FMath::RoundToInt(Latest->Velocity.X * 0.1f)));
					MixHash(static_cast<uint32>(FMath::RoundToInt(Latest->Velocity.Y * 0.1f)));
					MixHash(static_cast<uint32>(FMath::RoundToInt(Latest->Velocity.Z * 0.1f)));
					MixHash(static_cast<uint32>(FMath::RoundToInt(Latest->EngineRPM)));
				}
				MixHash(static_cast<uint32>(Telemetry.FullProbeCount));
				MixHash(static_cast<uint32>(Telemetry.PredictionCount));
			}

			const float AvgStep = Harness.GetAverageStepMs();
			const float PeakStep = Harness.GetPeakStepMs();
			const FPlatformMemoryStats MemoryStats = FPlatformMemory::GetStats();
			const double UsedMB = static_cast<double>(MemoryStats.UsedPhysical) / (1024.0 * 1024.0);
			const double PeakMB = static_cast<double>(MemoryStats.PeakUsedPhysical) / (1024.0 * 1024.0);
			const float MeanSpeedValue = MeanSpeed / static_cast<float>(FMath::Max(TargetCount, 1));
			AddScaledMetric(TEXT("vehicle_count"), TargetCount);
			AddScaledMetric(TEXT("average_step_ms"), AvgStep);
			AddScaledMetric(TEXT("peak_step_ms"), PeakStep);
			AddScaledMetric(TEXT("registered_vehicles"), Harness.GetRegisteredVehicleCount());
			AddScaledMetric(TEXT("active_wheel_constraints"), Harness.GetActiveWheelConstraintCount());
			AddScaledMetric(TEXT("total_full_probes"), TotalFull);
			AddScaledMetric(TEXT("total_predictions"), TotalPred);
			AddScaledMetric(TEXT("interval1_full_probes"), Interval1Full);
			AddScaledMetric(TEXT("interval2_full_probes"), Interval2Full);
			AddScaledMetric(TEXT("interval1_predictions"), Interval1Pred);
			AddScaledMetric(TEXT("interval2_predictions"), Interval2Pred);
			AddScaledMetric(TEXT("grounded_vehicles"), GroundedVehicles);
			AddScaledMetric(TEXT("finite_vehicles"), FiniteVehicles);
			AddScaledMetric(TEXT("mean_speed_mps"), MeanSpeedValue);
			AddScaledMetric(TEXT("memory_used_mb"), UsedMB);
			AddScaledMetric(TEXT("memory_peak_mb"), PeakMB);
			AddScaledMetric(TEXT("state_hash"), static_cast<double>(StateHash));
			AddScaledMetric(TEXT("sim_time_s"), Elapsed);

			AddCheck(Harness.GetRegisteredVehicleCount() == TargetCount,
				FString::Printf(TEXT("%d 车压力场景注册载具数为 %d"), TargetCount, Harness.GetRegisteredVehicleCount()));
			AddCheck(FiniteVehicles == TargetCount,
				FString::Printf(TEXT("%d 车压力场景存在 %d 辆无效/非有限遥测"), TargetCount, TargetCount - FiniteVehicles));
			AddCheck(GroundedVehicles == TargetCount,
				FString::Printf(TEXT("%d 车压力场景仅 %d 辆接地≥2 轮"), TargetCount, GroundedVehicles));
			AddCheck(FMath::IsFinite(AvgStep) && AvgStep >= 0.0f, TEXT("平均步耗时无效"));
			AddCheck(FMath::IsFinite(PeakStep) && PeakStep >= 0.0f, TEXT("峰值步耗时无效"));
			AddCheck(TotalFull > 0 && TotalPred > 0, TEXT("压力场景 LOD 计数不足"));
			const float MinMeanSpeed = TargetCount <= 32 ? 0.4f : 0.1f;
			AddCheck(MeanSpeedValue > MinMeanSpeed,
				FString::Printf(TEXT("%d 车压力场景平均速度 %.3f 过低"), TargetCount, MeanSpeedValue));
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FJoltT110Options Options = JoltT110ParseOptions();
			bStressAll = Options.bStressAll;
			if (bStressAll)
			{
				PhaseTargets = {64, 225};
			}
			else
			{
				PhaseTargets = {Options.RequestedVehicles};
			}
			const int32 MaxTarget = PhaseTargets.Last();
			LayoutColumns = FMath::Max(1, FMath::CeilToInt(FMath::Sqrt(static_cast<float>(MaxTarget))));
			LayoutRows = FMath::Max(1, (MaxTarget + LayoutColumns - 1) / LayoutColumns);
			GroundTransform = Harness.MakeFlatGround(Harness.GetTestOrigin(), 400.0f);
			Harness.SpawnGround(GroundTransform);
			SpawnedCount = 0;
			PhaseIndex = 0;
			PhaseStartTime = 0.0f;
			SpawnRange(Harness, 0, PhaseTargets[0]);
			SpawnedCount = PhaseTargets[0];
			AddMetric(TEXT("stress_all"), bStressAll ? 1.0 : 0.0);
			AddMetric(TEXT("stress_configured_vehicles"), PhaseTargets[0]);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (PhaseIndex >= PhaseTargets.Num()) { return; }
			const int32 TargetCount = PhaseTargets[PhaseIndex];
			const float SampleTime = PhaseStartTime + SampleDurationSeconds;
			if (Elapsed < SampleTime) { return; }
			if (Harness.GetRegisteredVehicleCount() != TargetCount && Elapsed < SampleTime + 5.0f) { return; }
			MeasurePhase(Harness, TargetCount, PhaseTargets.Num() == 1);
			++PhaseIndex;
			if (PhaseIndex < PhaseTargets.Num())
			{
				PhaseStartTime = Elapsed;
				SpawnRange(Harness, SpawnedCount, PhaseTargets[PhaseIndex]);
				SpawnedCount = PhaseTargets[PhaseIndex];
			}
			else
			{
				const FString Summary = bStressAll
					? FString(TEXT("64/225 车混合 LOD 压力基准完成（计数/耗时/内存/状态哈希已记录）"))
					: FString::Printf(TEXT("%d 车混合 LOD 压力基准完成（计数/耗时/内存/状态哈希已记录）"), TargetCount);
				Complete(Summary);
			}
		}

	private:
		TArray<int32> PhaseTargets;
		int32 SpawnedCount = 0;
		int32 PhaseIndex = 0;
		int32 LayoutColumns = 1;
		int32 LayoutRows = 1;
		bool bStressAll = false;
		float PhaseStartTime = 0.0f;
		FTransform GroundTransform = FTransform::Identity;
	};
#pragma endregion

#pragma region T111 SettingsRoundTripAndMigration
	/** 设置记录二进制/JSON 往返、现代默认值与非法输入拒绝验证。 */
	class FJoltT111Scenario final : public FScenarioBase
	{
	public:
		FJoltT111Scenario() : FScenarioBase(TEXT("T111"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 150.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			Harness.SetVehicleLabel(0, TEXT("settings_record"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (bChecked || Elapsed < 0.2f) { return; }
			bChecked = true;
			UCirrovaVehicleComponent* Component = GetTestComponent(Harness, 0);
			if (!Component) { return; }

			FString Error;
			const bool bValidSettings = Component->ValidateResolvedSettings(Error);
			AddCheck(bValidSettings,
				FString::Printf(TEXT("默认解析设置校验失败：%s"), *Error));
			TArray<uint8> BinaryDefault;
			FString JsonDefault;
			uint64 HashDefault = 0;
			const bool bExportDefault = Component->ExportSettingsRecord(BinaryDefault, JsonDefault, HashDefault, Error);
			AddCheck(bExportDefault, FString::Printf(TEXT("默认导出设置记录失败：%s"), *Error));
			AddCheck(BinaryDefault.Num() > 0 && !JsonDefault.IsEmpty() && HashDefault != 0,
				TEXT("默认设置记录为空"));
			FString DecodedJsonDefault;
			uint64 DecodedHashDefault = 0;
			FString DecodeError;
			const bool bDecodeDefault = UCirrovaVehicleComponent::DecodeSettingsRecord(
				BinaryDefault, DecodedJsonDefault, DecodedHashDefault, DecodeError);
			AddCheck(bDecodeDefault, FString::Printf(TEXT("默认解码失败：%s"), *DecodeError));
			AddCheck(DecodedHashDefault == HashDefault, TEXT("默认解码哈希不一致"));
			AddCheck(DecodedJsonDefault == JsonDefault, TEXT("默认解码 JSON 不一致"));
			AddCheck(Component->GetResolvedSettingsHash() == HashDefault, TEXT("默认组件哈希不一致"));
			AddCheck(Component->GetResolvedSettingsJson() == JsonDefault, TEXT("默认组件 JSON 不一致"));
			AddCheck(JsonDefault.Contains(TEXT("\"schemaVersion\":8")), TEXT("默认 JSON schemaVersion 不是 8"));
			AddCheck(!JsonDefault.Contains(TEXT("\"simulationVersion\"")),
				TEXT("默认 JSON 不应包含 simulationVersion"));
			AddCheck(JsonDefault.Contains(TEXT("\"useGeometryCompensation\":true")),
				TEXT("默认几何补偿应为开启"));
			AddCheck(JsonDefault.Contains(TEXT("\"useTwoBodyTireConstraint\":true")),
				TEXT("默认两体轮胎约束应为开启"));
			AddCheck(JsonDefault.Contains(TEXT("\"useSleepGating\":true")),
				TEXT("默认休眠门控应为开启"));
			AddCheck(JsonDefault.Contains(TEXT("\"useImplicitIslandSolve\":true")),
				TEXT("默认隐式岛求解应为开启"));
			AddCheck(JsonDefault.Contains(TEXT("\"useShiftGates\":true")),
				TEXT("默认自动升挡门控应为开启"));

			const TArray<FCirrovaWheelConfig> OriginalWheels = Component->GetActiveWheelConfigs();
			const TArray<FCirrovaAxleConfig> OriginalAxles = Component->GetActiveAxles();
			const ECirrovaDriveLayout OriginalLayout = Component->GetActiveDriveLayout();
			if (!OriginalWheels.IsValidIndex(0))
			{
				AddFailure(TEXT("缺少车轮配置"));
				Complete(TEXT(""));
				return;
			}
			Component->bUseTwoBodyTireConstraint = false;
			FCirrovaTestPresetConfig ChangedConfig;
			ChangedConfig.WheelConfigs = OriginalWheels;
			ChangedConfig.Axles = OriginalAxles;
			ChangedConfig.DriveLayout = OriginalLayout;
			FillDefaultTestPresetRoles(ChangedConfig);
			ChangedConfig.WheelConfigs[0].SpringMode = ECirrovaSuspensionSpringMode::FrequencyAndDamping;
			ChangedConfig.WheelConfigs[0].SuspensionFrequencyHz = 2.0f;
			ChangedConfig.WheelConfigs[0].SuspensionDampingRatio = 0.7f;
			ChangedConfig.WheelConfigs[0].bUseGeometryCompensation = false;
			Component->SetTestPresetConfiguration(
				ChangedConfig.WheelConfigs,
				ChangedConfig.Axles,
				ChangedConfig.DriveLayout,
				ChangedConfig.RoleDeclarations,
				ChangedConfig.RoleProviderBindings);
			TArray<uint8> BinaryChanged;
			FString JsonChanged;
			uint64 HashChanged = 0;
			Error.Reset();
			const bool bExportChanged = Component->ExportSettingsRecord(BinaryChanged, JsonChanged, HashChanged, Error);
			AddCheck(bExportChanged, FString::Printf(TEXT("变更导出设置记录失败：%s"), *Error));
			AddCheck(HashChanged != HashDefault, TEXT("布尔/弹簧模式变更未改变内容哈希"));
			FString DecodedJsonChanged;
			uint64 DecodedHashChanged = 0;
			DecodeError.Reset();
			const bool bDecodeChanged = UCirrovaVehicleComponent::DecodeSettingsRecord(
				BinaryChanged, DecodedJsonChanged, DecodedHashChanged, DecodeError);
			AddCheck(bDecodeChanged && DecodedHashChanged == HashChanged && DecodedJsonChanged == JsonChanged,
				TEXT("变更设置记录解码往返不一致"));
			AddCheck(JsonChanged.Contains(TEXT("\"schemaVersion\":8")), TEXT("变更 JSON schemaVersion 不是 8"));
			AddCheck(!JsonChanged.Contains(TEXT("\"simulationVersion\"")),
				TEXT("变更 JSON 不应包含 simulationVersion"));
			AddCheck(JsonChanged.Contains(TEXT("\"useGeometryCompensation\":false")),
				TEXT("显式关闭几何补偿未写入记录"));
			AddCheck(JsonChanged.Contains(TEXT("\"useTwoBodyTireConstraint\":false")),
				TEXT("关闭两体轮胎约束未写入记录"));
			AddCheck(JsonChanged.Contains(TEXT("\"springMode\":1")), TEXT("频率模式字段未写入记录"));

			FCirrovaTestPresetConfig InvalidConfig = ChangedConfig;
			InvalidConfig.WheelConfigs[0].SuspensionFrequencyHz = 0.0f;
			Component->SetTestPresetConfiguration(
				InvalidConfig.WheelConfigs,
				InvalidConfig.Axles,
				InvalidConfig.DriveLayout,
				InvalidConfig.RoleDeclarations,
				InvalidConfig.RoleProviderBindings);
			{
				FString RejectError;
				AddCheck(!Component->ValidateResolvedSettings(RejectError) && !RejectError.IsEmpty(),
					TEXT("非法频率参数未被拒绝"));
			}
			Component->SetTestPresetConfiguration(
				ChangedConfig.WheelConfigs,
				ChangedConfig.Axles,
				ChangedConfig.DriveLayout,
				ChangedConfig.RoleDeclarations,
				ChangedConfig.RoleProviderBindings);

			TArray<uint8> Corrupt = BinaryChanged;
			if (Corrupt.Num() > 0) { Corrupt[0] ^= 0xFF; }
			FString CorruptError;
			AddCheck(!UCirrovaVehicleComponent::DecodeSettingsRecord(Corrupt, DecodedJsonChanged, DecodedHashChanged, CorruptError),
				TEXT("损坏设置记录未被拒绝"));
			TArray<uint8> EmptyBinary;
			DecodeError.Reset();
			AddCheck(!UCirrovaVehicleComponent::DecodeSettingsRecord(EmptyBinary, DecodedJsonChanged, DecodedHashChanged, DecodeError),
				TEXT("空设置记录未被拒绝"));
			AddMetric(TEXT("settings_default_bytes"), BinaryDefault.Num());
			AddMetric(TEXT("settings_changed_bytes"), BinaryChanged.Num());
			AddMetric(TEXT("settings_default_hash"), static_cast<double>(HashDefault & 0xFFFFFFFFULL));
			Complete(TEXT("设置记录二进制/JSON 往返、现代默认值与非法输入拒绝验证通过"));
		}

	private:
		bool bChecked = false;
	};
#pragma endregion

#pragma region T112 PhaseHooksOrder
	/** 阶段钩子记录器：记录调用顺序/上下文并注入轴扭矩与清洗探针。 */
	class FJoltT112RecordingHook final : public ICirrovaVehicleStepHook
	{
	public:
		enum class EPhase : uint8
		{
			PreContact = 0,
			PostContact = 1,
			PostSolve = 2,
			Reset = 3
		};

		struct FEvent
		{
			EPhase Phase = EPhase::PreContact;
			uint64 StepIndex = 0;
			bool bHasState = false;
			bool bHasSettings = false;
			bool bHasCommands = false;
			bool bHasShaftCommands = false;
			bool bHasShaftPorts = false;
			bool bHasWheel0Shaft = false;
			bool bHasEngineShaft = false;
			int32 ShaftPortCount = 0;
			int32 CurrentGear = 0;
			float VehicleSpeedMps = 0.0f;
		};

		struct FSanitization
		{
			bool bExecuted = false;
			bool bNegativeRejected = false;
			bool bNanRejected = false;
			bool bInfRejected = false;
			bool bOutOfRangeBuffered = false;
			bool bBudgetRejected = false;
			int32 Budget = 0;
			int32 FilledCount = 0;
			int32 AcceptedCount = 0;
			int32 RejectedCount = 0;
		};

		FJoltT112RecordingHook(const bool bInInjectTorque, const float InTorqueNm)
			: bInjectTorque(bInInjectTorque), InjectTorqueNm(InTorqueNm)
		{
		}

		void OnPreContact(const FCirrovaVehicleStepHookContext& Context) override
		{
			RecordPhase(EPhase::PreContact, Context);
		}

		void OnPostContact(const FCirrovaVehicleStepHookContext& Context) override
		{
			RecordPhase(EPhase::PostContact, Context);
		}

		void OnPostSolve(const FCirrovaVehicleStepHookContext& Context) override
		{
			RecordPhase(EPhase::PostSolve, Context);
		}

		void OnVehicleReset(const FCirrovaVehicleStepHookContext& Context) override
		{
			RecordPhase(EPhase::Reset, Context);
		}

		TArray<FEvent> SnapshotEvents() const
		{
			FScopeLock Lock(&Mutex);
			return Events;
		}

		int32 GetEventCount() const
		{
			FScopeLock Lock(&Mutex);
			return Events.Num();
		}

		int32 GetResetCount() const
		{
			FScopeLock Lock(&Mutex);
			return ResetCount;
		}

		int32 GetTorqueAcceptedCount() const
		{
			FScopeLock Lock(&Mutex);
			return TorqueAcceptedCount;
		}

		FSanitization GetSanitization() const
		{
			FScopeLock Lock(&Mutex);
			return Sanitization;
		}

	private:
		void RecordPhase(const EPhase Phase, const FCirrovaVehicleStepHookContext& Context)
		{
			FEvent Event;
			Event.Phase = Phase;
			Event.StepIndex = Context.StepIndex;
			Event.bHasState = Context.State != nullptr;
			Event.bHasSettings = Context.Settings != nullptr;
			Event.bHasCommands = Context.Commands != nullptr;
			Event.bHasShaftCommands = Context.ShaftCommands != nullptr;
			Event.bHasShaftPorts = Context.ShaftPorts != nullptr;
			if (Context.State)
			{
				Event.CurrentGear = Context.State->CurrentGear;
				Event.VehicleSpeedMps = Context.State->VehicleSpeedMps;
			}
			if (Context.ShaftPorts)
			{
				Event.ShaftPortCount = Context.ShaftPorts->Num();
				for (const FCirrovaVehicleStepHookShaftPort& Port : *Context.ShaftPorts)
				{
					if (Port.StableKey == TEXT("Wheel.0.Shaft")) { Event.bHasWheel0Shaft = true; }
					if (Port.StableKey == TEXT("Engine.Main.Shaft")) { Event.bHasEngineShaft = true; }
				}
			}

			bool bAcceptedTorque = false;
			bool bRunSanitization = false;
			FSanitization LocalSanitization;
			if (Phase == EPhase::PreContact && Context.ShaftCommands && Context.ShaftPorts)
			{
				int32 EngineIndex = INDEX_NONE;
				int32 WheelIndex = INDEX_NONE;
				for (int32 PortIndex = 0; PortIndex < Context.ShaftPorts->Num(); ++PortIndex)
				{
					const FString& Key = (*Context.ShaftPorts)[PortIndex].StableKey;
					if (Key == TEXT("Engine.Main.Shaft")) { EngineIndex = PortIndex; }
					if (Key == TEXT("Wheel.0.Shaft")) { WheelIndex = PortIndex; }
				}
				int32 TargetIndex = INDEX_NONE;
				float TorqueNm = 0.0f;
				bool bInject = false;
				{
					FScopeLock Lock(&Mutex);
					TargetIndex = EngineIndex != INDEX_NONE ? EngineIndex : WheelIndex;
					TorqueNm = InjectTorqueNm;
					bInject = bInjectTorque;
					if (!bSanitizationExecuted)
					{
						bSanitizationExecuted = true;
						bRunSanitization = true;
					}
				}
				FCirrovaVehicleStepHookShaftCommands* ShaftCommands = Context.ShaftCommands;
				if (bInject && TargetIndex != INDEX_NONE && TorqueNm != 0.0f)
				{
					bAcceptedTorque = ShaftCommands->AddShaftTorque(TargetIndex, TorqueNm);
				}
				if (bRunSanitization)
				{
					const float NanTorque = std::numeric_limits<float>::quiet_NaN();
					const float InfTorque = std::numeric_limits<float>::infinity();
					LocalSanitization.bExecuted = true;
					LocalSanitization.bNegativeRejected = !ShaftCommands->AddShaftTorque(-1, 250.0f);
					LocalSanitization.bNanRejected = !ShaftCommands->AddShaftTorque(0, NanTorque);
					LocalSanitization.bInfRejected = !ShaftCommands->AddShaftTorque(0, InfTorque);
					LocalSanitization.Budget = ShaftCommands->GetBudget();
					for (int32 Attempt = 0; Attempt < 96; ++Attempt)
					{
						if (ShaftCommands->AddShaftTorque(999999, 1000.0f))
						{
							if (Attempt == 0) { LocalSanitization.bOutOfRangeBuffered = true; }
							++LocalSanitization.AcceptedCount;
						}
						else
						{
							++LocalSanitization.RejectedCount;
						}
					}
					LocalSanitization.FilledCount = ShaftCommands->GetCommands().Num();
					LocalSanitization.bBudgetRejected =
						!ShaftCommands->AddShaftTorque(TargetIndex != INDEX_NONE ? TargetIndex : 0, 100.0f);
				}
			}

			FScopeLock Lock(&Mutex);
			if (bAcceptedTorque) { ++TorqueAcceptedCount; }
			if (bRunSanitization) { Sanitization = LocalSanitization; }
			if (Phase == EPhase::Reset) { ++ResetCount; }
			Events.Add(Event);
		}

		mutable FCriticalSection Mutex;
		TArray<FEvent> Events;
		int32 ResetCount = 0;
		int32 TorqueAcceptedCount = 0;
		FSanitization Sanitization;
		bool bSanitizationExecuted = false;
		bool bInjectTorque = true;
		float InjectTorqueNm = -500.0f;
	};

	/** 窗口运动统计。 */
	struct FJoltT112MotionStats
	{
		int32 Count = 0;
		double MeanForwardSpeedMps = 0.0;
		double MeanEngineRPM = 0.0;
		double MeanAbsWheelOmega = 0.0;
	};

	FJoltT112MotionStats FJoltT112ComputeMotionStats(
		FCirrovaTestHarness& Harness,
		const int32 VehicleIndex,
		const double Start,
		const double End
	)
	{
		FJoltT112MotionStats Stats;
		for (const FCirrovaTestVehicleSample& Sample : Harness.GetSamples(VehicleIndex))
		{
			if (Sample.Time < Start || Sample.Time > End) { continue; }
			const FVector Forward = Sample.Rotation.GetAxisX();
			Stats.MeanForwardSpeedMps += FVector::DotProduct(Sample.Velocity, Forward) * 0.01;
			Stats.MeanEngineRPM += Sample.EngineRPM;
			for (const FCirrovaWheelState& Wheel : Sample.Wheels)
			{
				Stats.MeanAbsWheelOmega += FMath::Abs(Wheel.Omega);
			}
			++Stats.Count;
		}
		if (Stats.Count > 0)
		{
			const double InvCount = 1.0 / static_cast<double>(Stats.Count);
			Stats.MeanForwardSpeedMps *= InvCount;
			Stats.MeanEngineRPM *= InvCount;
			Stats.MeanAbsWheelOmega *= InvCount;
		}
		return Stats;
	}

	/** 阶段钩子顺序/上下文/命令效果/复位与卸载清理验证。 */
	class FJoltT112Scenario final : public FScenarioBase
	{
	public:
		FJoltT112Scenario() : FScenarioBase(TEXT("T112"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 250.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			for (int32 Index = 0; Index < 2; ++Index)
			{
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, Index == 0 ? -12.0f : 12.0f), Setup);
				if (Vehicle) { Vehicle->SetInputs(0.8f, 0.0f, 0.0f, 1); }
				Harness.SetVehicleLabel(Index,
					Index == 0 ? TEXT("phase_hooks_brake") : TEXT("phase_hooks_control"));
			}
			TSharedPtr<FJoltT112RecordingHook> NewHook =
				MakeShared<FJoltT112RecordingHook>(true, -500.0f);
			Hook = NewHook;
			HookView = Hook;
			UCirrovaVehicleComponent* Component = GetTestComponent(Harness, 0);
			if (Component)
			{
				Component->ClearStepHooks();
				Component->AddStepHook(HookView);
				bHookRegistered = true;
				FString Error;
				if (Component->TryRebuildTopology(Error))
				{
					bHookActive = true;
					HookStartTime = Elapsed;
					for (int32 Index = 0; Index < 2; ++Index)
					{
						if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
						{
							Vehicle->SetInputs(0.8f, 0.0f, 0.0f, 1);
						}
					}
					Stage = EStage::Measure;
					return;
				}
				Stage = EStage::Install;
				return;
			}
			Fail(TEXT("钩子测试载具组件不存在"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			UCirrovaVehicleComponent* Component = GetTestComponent(Harness, 0);
			if (!Component) { return; }
			if (Stage == EStage::Install)
			{
				if (!bHookRegistered)
				{
					Component->ClearStepHooks();
					Component->AddStepHook(HookView);
					bHookRegistered = true;
				}
				FString Error;
				if (Component->TryRebuildTopology(Error))
				{
					bHookActive = true;
					HookStartTime = Elapsed;
					for (int32 Index = 0; Index < 2; ++Index)
					{
						if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
						{
							Vehicle->SetInputs(0.8f, 0.0f, 0.0f, 1);
						}
					}
					Stage = EStage::Measure;
				}
				else if (Elapsed > 4.0f)
				{
					Fail(FString::Printf(TEXT("阶段钩子拓扑激活失败：%s"), *Error));
				}
				return;
			}

			if (Stage == EStage::Measure)
			{
				if (!bHookActive || Elapsed < HookStartTime + 1.5f) { return; }
				EvaluateInjectedPhase(Harness);
				Component->RemoveStepHook(HookView);
				FString Error;
				const bool bRebuilt = Component->TryRebuildTopology(Error);
				AddCheck(bRebuilt,
					FString::Printf(TEXT("卸载钩子后拓扑重建失败：%s"), *Error));
				ActionTime = Elapsed;
				Stage = EStage::UnhookGrace;
				return;
			}

			if (Stage == EStage::UnhookGrace)
			{
				if (Elapsed < ActionTime + 0.15f) { return; }
				UnhookBaselineCount = Hook->GetEventCount();
				ActionTime = Elapsed;
				Stage = EStage::UnhookCheck;
				return;
			}

			if (Stage == EStage::UnhookCheck)
			{
				if (Elapsed < ActionTime + 0.35f) { return; }
				const int32 Count = Hook->GetEventCount();
				AddMetric(TEXT("events_after_unhook"), Count);
				AddCheck(Count == UnhookBaselineCount,
					FString::Printf(TEXT("卸载钩子后事件仍增长 %d -> %d"), UnhookBaselineCount, Count));
				Component->AddStepHook(HookView);
				FString Error;
				const bool bRebuilt = Component->TryRebuildTopology(Error);
				AddCheck(bRebuilt,
					FString::Printf(TEXT("重新注册钩子拓扑重建失败：%s"), *Error));
				RehookBaselineCount = Hook->GetEventCount();
				ActionTime = Elapsed;
				Stage = EStage::RehookWait;
				return;
			}

			if (Stage == EStage::RehookWait)
			{
				if (Elapsed < ActionTime + 0.35f) { return; }
				const int32 Count = Hook->GetEventCount();
				AddMetric(TEXT("events_after_rehook_growth"), Count - RehookBaselineCount);
				AddCheck(Count > RehookBaselineCount + 10,
					FString::Printf(TEXT("重新注册钩子后事件未继续增长 %d -> %d"), RehookBaselineCount, Count));
				const FCirrovaVehicleTelemetry Telemetry = Component->GetVehicleTelemetry();
				AddCheck(Telemetry.bValid && Telemetry.StepHookCount == 1,
					FString::Printf(TEXT("重新注册后遥测钩子数为 %d"), Telemetry.StepHookCount));
				ResetCountBefore = Hook->GetResetCount();
				Component->ResetVehicleState();
				ActionTime = Elapsed;
				Stage = EStage::ResetWait;
				return;
			}

			if (Stage == EStage::ResetWait)
			{
				if (Elapsed < ActionTime + 0.35f) { return; }
				const int32 ResetCountNow = Hook->GetResetCount();
				AddMetric(TEXT("reset_events"), ResetCountNow);
				AddCheck(ResetCountNow > ResetCountBefore,
					FString::Printf(TEXT("车载复位未触发阶段钩子 OnVehicleReset %d -> %d"),
						ResetCountBefore, ResetCountNow));
				Component->ClearStepHooks();
				FString Error;
				const bool bRebuilt = Component->TryRebuildTopology(Error);
				AddCheck(bRebuilt,
					FString::Printf(TEXT("清空钩子后拓扑重建失败：%s"), *Error));
				ActionTime = Elapsed;
				Stage = EStage::ClearGrace;
				return;
			}

			if (Stage == EStage::ClearGrace)
			{
				if (Elapsed < ActionTime + 0.15f) { return; }
				ClearBaselineCount = Hook->GetEventCount();
				ActionTime = Elapsed;
				Stage = EStage::ClearCheck;
				return;
			}

			if (Stage == EStage::ClearCheck)
			{
				if (Elapsed < ActionTime + 0.35f) { return; }
				const int32 Count = Hook->GetEventCount();
				AddMetric(TEXT("events_after_clear"), Count);
				AddCheck(Count == ClearBaselineCount,
					FString::Printf(TEXT("清空钩子后事件仍增长 %d -> %d"), ClearBaselineCount, Count));
				AddCheck(Component->GetStepHooks().IsEmpty(), TEXT("ClearStepHooks 后注册表未清空"));
				AddCheck(Component->GetVehicleTelemetry().StepHookCount == 0,
					FString::Printf(TEXT("清空钩子后遥测钩子数 %d != 0"), Component->GetVehicleTelemetry().StepHookCount));
				CheckLatestAndTelemetry(Harness, 0, TEXT("phase_hooks_cleared"));
				CheckLatestAndTelemetry(Harness, 1, TEXT("phase_hooks_control_final"));
				HookView.Reset();
				Complete(TEXT("阶段钩子严格顺序/上下文/命令效果/复位与卸载清理行为验证通过"));
				Stage = EStage::Done;
				return;
			}
		}

	private:
		enum class EStage
		{
			Install = 0,
			Measure = 1,
			UnhookGrace = 2,
			UnhookCheck = 3,
			RehookWait = 4,
			ResetWait = 5,
			ClearGrace = 6,
			ClearCheck = 7,
			Done = 8
		};

		void EvaluateInjectedPhase(FCirrovaTestHarness& Harness)
		{
			UCirrovaVehicleComponent* Component = GetTestComponent(Harness, 0);
			UCirrovaVehicleComponent* ControlComponent = GetTestComponent(Harness, 1);
			if (!Hook.IsValid()) { AddFailure(TEXT("阶段钩子对象已失效")); return; }
			const TArray<FJoltT112RecordingHook::FEvent> Events = Hook->SnapshotEvents();
			int32 PreCount = 0;
			int32 PostCount = 0;
			int32 SolveCount = 0;
			int32 ResetEventCount = 0;
			int32 BadContextCount = 0;
			int32 BadOrderCount = 0;
			int32 DuplicatePhaseCount = 0;
			int32 BadIncompleteCount = 0;
			int32 CompleteStepCount = 0;
			bool bHasStep = false;
			uint64 CurrentStep = 0;
			int32 PhaseMask = 0;
			int32 LastPhaseValue = -1;
			for (const FJoltT112RecordingHook::FEvent& Event : Events)
			{
				int32 PhaseValue = -1;
				switch (Event.Phase)
				{
				case FJoltT112RecordingHook::EPhase::PreContact: PhaseValue = 0; ++PreCount; break;
				case FJoltT112RecordingHook::EPhase::PostContact: PhaseValue = 1; ++PostCount; break;
				case FJoltT112RecordingHook::EPhase::PostSolve: PhaseValue = 2; ++SolveCount; break;
				case FJoltT112RecordingHook::EPhase::Reset: PhaseValue = 3; ++ResetEventCount; break;
				default: break;
				}
				if (!Event.bHasState || !Event.bHasSettings || !Event.bHasShaftPorts
					|| Event.ShaftPortCount <= 0 || !Event.bHasWheel0Shaft || !Event.bHasEngineShaft)
				{
					++BadContextCount;
				}
				if (Event.Phase == FJoltT112RecordingHook::EPhase::PreContact
					|| Event.Phase == FJoltT112RecordingHook::EPhase::PostContact)
				{
					if (!Event.bHasCommands || !Event.bHasShaftCommands) { ++BadContextCount; }
				}
				else if (Event.bHasCommands || Event.bHasShaftCommands)
				{
					++BadContextCount;
				}
				if (Event.Phase == FJoltT112RecordingHook::EPhase::Reset) { continue; }
				if (!bHasStep)
				{
					bHasStep = true;
					CurrentStep = Event.StepIndex;
					PhaseMask = 0;
					LastPhaseValue = -1;
				}
				else if (Event.StepIndex != CurrentStep)
				{
					if (Event.StepIndex < CurrentStep) { ++BadOrderCount; }
					if (PhaseMask == 7) { ++CompleteStepCount; } else if (PhaseMask != 0) { ++BadIncompleteCount; }
					CurrentStep = Event.StepIndex;
					PhaseMask = 0;
					LastPhaseValue = -1;
				}
				if (PhaseValue <= LastPhaseValue) { ++BadOrderCount; }
				const int32 PhaseBit = PhaseValue == 0 ? 1 : (PhaseValue == 1 ? 2 : 4);
				if ((PhaseMask & PhaseBit) != 0) { ++DuplicatePhaseCount; }
				PhaseMask |= PhaseBit;
				LastPhaseValue = PhaseValue;
			}
			if (bHasStep && PhaseMask == 7) { ++CompleteStepCount; }
			AddCheck(Events.Num() > 0, TEXT("阶段钩子未记录到任何事件"));
			AddCheck(PreCount > 0 && PostCount > 0 && SolveCount > 0,
				FString::Printf(TEXT("三阶段调用不全 Pre=%d PostContact=%d PostSolve=%d"),
					PreCount, PostCount, SolveCount));
			AddCheck(CompleteStepCount >= 10,
				FString::Printf(TEXT("完整三阶段物理步不足：%d"), CompleteStepCount));
			AddCheck(BadOrderCount == 0,
				FString::Printf(TEXT("阶段调用顺序异常次数 %d"), BadOrderCount));
			AddCheck(DuplicatePhaseCount == 0,
				FString::Printf(TEXT("同一步重复阶段次数 %d"), DuplicatePhaseCount));
			AddCheck(BadIncompleteCount == 0,
				FString::Printf(TEXT("中间物理步阶段不完整次数 %d"), BadIncompleteCount));
			AddCheck(BadContextCount == 0,
				FString::Printf(TEXT("阶段上下文指针/端口/命令缓冲校验失败次数 %d"), BadContextCount));
			AddMetric(TEXT("hook_events"), Events.Num());
			AddMetric(TEXT("hook_complete_steps"), CompleteStepCount);
			AddMetric(TEXT("hook_pre_events"), PreCount);
			AddMetric(TEXT("hook_post_contact_events"), PostCount);
			AddMetric(TEXT("hook_post_solve_events"), SolveCount);
			AddMetric(TEXT("hook_reset_events"), ResetEventCount);

			const FJoltT112RecordingHook::FSanitization San = Hook->GetSanitization();
			AddCheck(San.bExecuted, TEXT("命令清洗测试未执行"));
			AddCheck(San.bNegativeRejected, TEXT("负数轴端口索引命令未被拒绝"));
			AddCheck(San.bNanRejected, TEXT("NaN 力矩命令未被拒绝"));
			AddCheck(San.bInfRejected, TEXT("Inf 力矩命令未被拒绝"));
			AddCheck(San.bBudgetRejected, TEXT("超过命令预算的写入未被拒绝"));
			AddCheck(San.Budget >= 32 && San.Budget <= 1024,
				FString::Printf(TEXT("命令预算异常 %d"), San.Budget));
			AddCheck(San.FilledCount == San.Budget,
				FString::Printf(TEXT("填满后命令数 %d != 预算 %d"), San.FilledCount, San.Budget));
			AddCheck(San.AcceptedCount <= San.Budget && San.RejectedCount > 0,
				FString::Printf(TEXT("超预算写入计数异常 accepted=%d rejected=%d"),
					San.AcceptedCount, San.RejectedCount));
			AddCheck(Hook->GetTorqueAcceptedCount() > 0, TEXT("有效轴扭矩命令从未被接受"));
			AddMetric(TEXT("sanitize_budget"), San.Budget);
			AddMetric(TEXT("sanitize_accepted"), San.AcceptedCount);
			AddMetric(TEXT("sanitize_rejected"), San.RejectedCount);
			AddMetric(TEXT("torque_commands_accepted"), Hook->GetTorqueAcceptedCount());
			AddMetric(TEXT("out_of_range_buffered"), San.bOutOfRangeBuffered ? 1.0 : 0.0);

			FCirrovaVehicleTelemetry HookTelemetry;
			FCirrovaVehicleTelemetry ControlTelemetry;
			CheckLatestAndTelemetry(Harness, 0, TEXT("phase_hooks_vehicle"), &HookTelemetry);
			CheckLatestAndTelemetry(Harness, 1, TEXT("phase_hooks_control"), &ControlTelemetry);
			AddCheck(LatestContactCount(Harness, 0) >= 2, TEXT("钩子车未稳定接地"));
			AddCheck(LatestContactCount(Harness, 1) >= 2, TEXT("对照车未稳定接地"));
			AddCheck(HookTelemetry.StepHookCount == 1,
				FString::Printf(TEXT("钩子车遥测钩子数 %d != 1"), HookTelemetry.StepHookCount));
			AddCheck(ControlTelemetry.StepHookCount == 0,
				FString::Printf(TEXT("对照车遥测钩子数 %d != 0"), ControlTelemetry.StepHookCount));
			if (Component)
			{
				FString Error;
				const bool bValidSettings = Component->ValidateResolvedSettings(Error);
				AddCheck(bValidSettings,
					FString::Printf(TEXT("钩子车解析设置无效：%s"), *Error));
			}
			if (ControlComponent)
			{
				FString Error;
				const bool bControlValid = ControlComponent->ValidateResolvedSettings(Error);
				AddCheck(bControlValid,
					FString::Printf(TEXT("对照车解析设置无效：%s"), *Error));
			}

			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
			const double End = Latest ? Latest->Time : static_cast<double>(HookStartTime) + 1.5;
			const double Start = FMath::Max(static_cast<double>(HookStartTime) + 0.4, End - 0.7);
			const FJoltT112MotionStats HookStats = FJoltT112ComputeMotionStats(Harness, 0, Start, End);
			const FJoltT112MotionStats ControlStats = FJoltT112ComputeMotionStats(Harness, 1, Start, End);
			AddCheck(HookStats.Count > 0 && ControlStats.Count > 0, TEXT("速度统计窗口无采样"));
			const double SpeedReduction = ControlStats.MeanForwardSpeedMps - HookStats.MeanForwardSpeedMps;
			AddMetric(TEXT("hook_mean_forward_mps"), HookStats.MeanForwardSpeedMps);
			AddMetric(TEXT("control_mean_forward_mps"), ControlStats.MeanForwardSpeedMps);
			AddMetric(TEXT("forward_speed_reduction_mps"), SpeedReduction);
			AddMetric(TEXT("hook_mean_engine_rpm"), HookStats.MeanEngineRPM);
			AddMetric(TEXT("control_mean_engine_rpm"), ControlStats.MeanEngineRPM);
			AddMetric(TEXT("hook_mean_abs_wheel_omega"), HookStats.MeanAbsWheelOmega);
			AddMetric(TEXT("control_mean_abs_wheel_omega"), ControlStats.MeanAbsWheelOmega);
			AddCheck(SpeedReduction > 0.2,
				FString::Printf(TEXT("轴扭矩命令未显著降低车速：钩子 %.3f / 对照 %.3f m/s"),
					HookStats.MeanForwardSpeedMps, ControlStats.MeanForwardSpeedMps));
			AddCheck(HookStats.MeanEngineRPM < ControlStats.MeanEngineRPM,
				FString::Printf(TEXT("轴扭矩命令未降低引擎转速：钩子 %.1f / 对照 %.1f RPM"),
					HookStats.MeanEngineRPM, ControlStats.MeanEngineRPM));
		}

		TSharedPtr<FJoltT112RecordingHook> Hook;
		TSharedPtr<ICirrovaVehicleStepHook> HookView;
		EStage Stage = EStage::Install;
		bool bHookRegistered = false;
		bool bHookActive = false;
		float HookStartTime = 0.0f;
		float ActionTime = 0.0f;
		int32 UnhookBaselineCount = 0;
		int32 RehookBaselineCount = 0;
		int32 ClearBaselineCount = 0;
		int32 ResetCountBefore = 0;
	};
#pragma endregion

#pragma region T113 AngularDampingResponse
	/** 车轮/发动机角阻尼衰减与零值对照验证。 */
	class FJoltT113Scenario final : public FScenarioBase
	{
	public:
		FJoltT113Scenario() : FScenarioBase(TEXT("T113"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 350.0f);
			Harness.SpawnGround(Ground);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.CustomizeComponent = [Index](UCirrovaVehicleComponent& Vehicle)
				{
					Vehicle.TireRollingResistance = 0.0f;
					Vehicle.WheelFrictionTorque = 0.0f;
					Vehicle.EngineAngularDamping = Index == 0 ? 8.0f : 0.0f;
				};
				Setup.CustomizeDefinition = [Index](FCirrovaTestPresetConfig& Definition)
				{
					for (FCirrovaWheelConfig& Config : Definition.WheelConfigs)
					{
						Config.WheelAngularDamping = Index == 0 ? 15.0f : 0.0f;
					}
				};
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 0.5f) * 14.0f),
					Setup);
				if (Vehicle) { Vehicle->SetInputs(0.9f, 0.0f, 0.0f, 1); }
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("angular_damped") : TEXT("angular_baseline"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (!bCoasting && Elapsed >= 0.8f)
			{
				bCoasting = true;
				CoastTime = Elapsed;
				for (int32 Index = 0; Index < 2; ++Index)
				{
					if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
					{
						Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
					}
				}
			}
			if (!bCoasting || Elapsed < CoastTime + 0.6f) { return; }

			FCirrovaVehicleTelemetry T0;
			FCirrovaVehicleTelemetry T1;
			CheckLatestAndTelemetry(Harness, 0, TEXT("damped"), &T0);
			CheckLatestAndTelemetry(Harness, 1, TEXT("baseline"), &T1);
			const float DampedSpeed = LatestSpeedMps(Harness, 0);
			const float BaselineSpeed = LatestSpeedMps(Harness, 1);
			AddMetric(TEXT("damped_speed_mps"), DampedSpeed);
			AddMetric(TEXT("baseline_speed_mps"), BaselineSpeed);
			AddMetric(TEXT("damped_rpm"), T0.EngineRPM);
			AddMetric(TEXT("baseline_rpm"), T1.EngineRPM);
			AddCheck(BaselineSpeed > 0.3f, FString::Printf(TEXT("基线滑行速度不足 %.3f"), BaselineSpeed));
			AddCheck(BaselineSpeed > DampedSpeed + 0.02f,
				FString::Printf(TEXT("车轮角阻尼未降低滑行速度 %.3f vs %.3f"), DampedSpeed, BaselineSpeed));
			AddCheck(T1.EngineRPM > 5.0f, FString::Printf(TEXT("基线发动机 RPM 过低 %.2f"), T1.EngineRPM));
			AddCheck(T1.EngineRPM > T0.EngineRPM + 1.0f,
				FString::Printf(TEXT("发动机角阻尼未降低 RPM %.2f vs %.2f"), T0.EngineRPM, T1.EngineRPM));
			if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, 0))
			{
				FString Error;
				AddCheck(Component->ValidateResolvedSettings(Error), TEXT("角阻尼配置校验失败"));
				AddCheck(Component->EngineAngularDamping == 8.0f, TEXT("发动机角阻尼配置未保留"));
				if (Component->GetActiveWheelConfigs().IsValidIndex(0))
				{
					AddCheck(Component->GetActiveWheelConfigs()[0].WheelAngularDamping == 15.0f, TEXT("车轮角阻尼配置未保留"));
				}
				else
				{
					AddFailure(TEXT("缺少车轮配置"));
				}
			}
			Complete(TEXT("车轮/原动机角阻尼衰减与非零默认零值对照验证通过"));
		}

	private:
		bool bCoasting = false;
		float CoastTime = 0.0f;
	};
#pragma endregion

} // namespace

namespace CirrovaTest
{
	TUniquePtr<FCirrovaTestScenario> CreateJoltScenarioPart2(const FString& Name)
	{
		if (Name == TEXT("T103")) { return MakeUnique<FJoltT103Scenario>(); }
		if (Name == TEXT("T104")) { return MakeUnique<FJoltT104Scenario>(); }
		if (Name == TEXT("T105")) { return MakeUnique<FJoltT105Scenario>(); }
		if (Name == TEXT("T106")) { return MakeUnique<FJoltT106Scenario>(); }
		if (Name == TEXT("T107")) { return MakeUnique<FJoltT107Scenario>(); }
		if (Name == TEXT("T108")) { return MakeUnique<FJoltT108Scenario>(); }
		if (Name == TEXT("T109")) { return MakeUnique<FJoltT109Scenario>(); }
		if (Name == TEXT("T110")) { return MakeUnique<FJoltT110Scenario>(); }
		if (Name == TEXT("T111")) { return MakeUnique<FJoltT111Scenario>(); }
		if (Name == TEXT("T112")) { return MakeUnique<FJoltT112Scenario>(); }
		if (Name == TEXT("T113")) { return MakeUnique<FJoltT113Scenario>(); }
		return nullptr;
	}
}
