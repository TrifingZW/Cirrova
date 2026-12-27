#include "CirrovaTestScenarios.h"

#include "CirrovaNetworkPhysics.h"
#include "CirrovaPhysicsAdapter.h"
#include "CirrovaTestSupport.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "PhysicsEngine/PhysicsSettings.h"

namespace
{
	FString NetworkRuntimeKeyGearbox() { return TEXT("Gearbox.Main"); }
	FString NetworkRuntimeKeyClutch() { return TEXT("Clutch.Main"); }
	FString NetworkRuntimeKeyTCS() { return TEXT("TCS.Main"); }
	FString NetworkRuntimeKeyPrimeMover() { return TEXT("PrimeMover.Main"); }
	FString NetworkRuntimeKeyPulses() { return TEXT("Runtime.Pulses"); }
	FString NetworkRuntimeKeyBaseline() { return TEXT("Runtime.EventBaseline"); }
	FString NetworkRuntimeKeyWheel(const int32 StableId) { return FString::Printf(TEXT("Wheel.%d.Runtime"), StableId); }
	FString NetworkRuntimeKeyShaft(const int32 StableId) { return FString::Printf(TEXT("Wheel.%d.Shaft"), StableId); }

	const FCirrovaNetworkStateRecord* FindSnapshotRecord(
		const FCirrovaStateSnapshot& Snapshot,
		const FString& Key
	)
	{
		const uint32 Hash = CirrovaNetworkStableKeyHash(Key);
		for (const FCirrovaNetworkStateRecord& Record : Snapshot.Records)
		{
			if (Record.KeyHash == Hash) { return &Record; }
		}
		return nullptr;
	}

	int32 FindSnapshotRecordIndex(const FCirrovaStateSnapshot& Snapshot, const FString& Key)
	{
		const uint32 Hash = CirrovaNetworkStableKeyHash(Key);
		for (int32 Index = 0; Index < Snapshot.Records.Num(); ++Index)
		{
			if (Snapshot.Records[Index].KeyHash == Hash) { return Index; }
		}
		return INDEX_NONE;
	}

	int32 CountSnapshotRecordsWithPrefix(const FCirrovaStateSnapshot& Snapshot, const FString& Prefix)
	{
		int32 Count = 0;
		for (const FCirrovaNetworkStateRecord& Record : Snapshot.Records)
		{
			for (int32 StableId = 0; StableId < 16; ++StableId)
			{
				const FString Key = FString::Printf(TEXT("%s%d%s"), *Prefix, StableId,
					Prefix == TEXT("Wheel.") ? TEXT(".Runtime") : TEXT(""));
				if (Record.KeyHash == CirrovaNetworkStableKeyHash(Key)) { ++Count; }
			}
		}
		return Count;
	}

	bool CompareSnapshotRecords(
		const FCirrovaStateSnapshot& Reference,
		const FCirrovaStateSnapshot& Other,
		const float Tolerance,
		FString& OutFirstDifference,
		float& OutMaxDifference
	)
	{
		OutFirstDifference.Reset();
		OutMaxDifference = 0.0f;
		const uint32 TireTypeHash = CirrovaNetworkTypeHash(TEXT("Cirrova.TireConstraintState"));
		const uint32 StabilityTypeHash = CirrovaNetworkTypeHash(TEXT("Cirrova.StabilityState"));
		const uint32 SolverTypeHash = CirrovaNetworkTypeHash(TEXT("Cirrova.SolverRows"));
		for (const FCirrovaNetworkStateRecord& Record : Reference.Records)
		{
			// 步内求解冲量类新记录由重演一致性场景验证，旧回归只比较跨时刻稳定记录。
			if (Record.TypeHash == TireTypeHash
				|| Record.TypeHash == StabilityTypeHash
				|| Record.TypeHash == SolverTypeHash)
			{
				continue;
			}
			const int32 MaxValues = static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit);
			const FCirrovaNetworkStateRecord* Match = nullptr;
			for (const FCirrovaNetworkStateRecord& Candidate : Other.Records)
			{
				if (Candidate.KeyHash == Record.KeyHash && Candidate.TypeHash == Record.TypeHash)
				{
					Match = &Candidate;
					break;
				}
			}
			if (!Match)
			{
				if (OutFirstDifference.IsEmpty())
				{
					OutFirstDifference = FString::Printf(TEXT("缺少记录哈希 %u"), Record.KeyHash);
				}
				return false;
			}
			if (Match->FieldCount != Record.FieldCount || Record.FieldCount > MaxValues || Match->FieldCount > MaxValues)
			{
				if (OutFirstDifference.IsEmpty())
				{
					OutFirstDifference = FString::Printf(TEXT("记录 %u 字段数不同"), Record.KeyHash);
				}
				return false;
			}
			for (int32 Index = 0; Index < Record.FieldCount; ++Index)
			{
				const float Diff = FMath::Abs(Match->Values[Index] - Record.Values[Index]);
				if (!FMath::IsFinite(Diff))
				{
					if (OutFirstDifference.IsEmpty())
					{
						OutFirstDifference = FString::Printf(TEXT("记录 %u 字段 %d 非有限"), Record.KeyHash, Index);
					}
					return false;
				}
				OutMaxDifference = FMath::Max(OutMaxDifference, Diff);
				if (Diff > Tolerance)
				{
					if (OutFirstDifference.IsEmpty())
					{
						OutFirstDifference = FString::Printf(
							TEXT("记录 %u 字段 %d 偏差 %.4f (%.4f vs %.4f)"),
							Record.KeyHash,
							Index,
							Diff,
							Record.Values[Index],
							Match->Values[Index]
						);
					}
					return false;
				}
			}
		}
		if (Reference.Records.Num() != Other.Records.Num())
		{
			if (OutFirstDifference.IsEmpty())
			{
				OutFirstDifference = FString::Printf(
					TEXT("记录数量不同：%d vs %d"), Reference.Records.Num(), Other.Records.Num());
			}
			return false;
		}
		return true;
	}

	float SnapshotWheelAngle(const FCirrovaStateSnapshot& Snapshot, const int32 StableId)
	{
		const FCirrovaNetworkStateRecord* Record = FindSnapshotRecord(Snapshot, NetworkRuntimeKeyWheel(StableId));
		return Record && Record->FieldCount > 0 ? Record->Values[0] : 0.0f;
	}

	int32 SnapshotCurrentGear(const FCirrovaStateSnapshot& Snapshot)
	{
		const FCirrovaNetworkStateRecord* Record = FindSnapshotRecord(Snapshot, NetworkRuntimeKeyGearbox());
		return Record && Record->FieldCount > 0 ? FMath::RoundToInt(Record->Values[0]) : 0;
	}

	float SpeedMps(const FCirrovaTestVehicleSample* Sample)
	{
		return Sample ? static_cast<float>(Sample->Velocity.Size() * 0.01) : 0.0f;
	}

	float WheelAngleDelta(
		const TArray<FCirrovaWheelState>& From,
		const TArray<FCirrovaWheelState>& To
	)
	{
		float Sum = 0.0f;
		int32 Count = 0;
		for (int32 Index = 0; Index < From.Num() && Index < To.Num(); ++Index)
		{
			Sum += FMath::Abs(To[Index].WheelAngleRad - From[Index].WheelAngleRad);
			++Count;
		}
		return Count > 0 ? Sum / static_cast<float>(Count) : 0.0f;
	}

#pragma region T68 回放/快照/确定性

	class FT68ReplaySnapshotScenario final : public FCirrovaTestScenario
	{
	public:
		FT68ReplaySnapshotScenario() : FCirrovaTestScenario(TEXT("T68"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 250.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.bUseClutch = true;
				Vehicle.ClutchMaxTorque = 500.0f;
				Vehicle.bEnableTCS = true;
				Vehicle.TCSSlipThreshold = 0.3f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			Harness.SetVehicleLabel(0, TEXT("replay_snapshot"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle) { return; }

			if (!bSnapshotSaved && Elapsed >= 1.0f)
			{
				bSnapshotSaved = true;
				AddCheck(Vehicle->TrySaveStateSnapshot(SnapshotA), TEXT("稳态后保存快照失败"));
				AddCheck(SnapshotA.ProtocolVersion == FCirrovaNetworkLimits::ProtocolVersion, TEXT("快照协议版本错误"));
				AddCheck(SnapshotA.LayoutHash != 0, TEXT("快照布局哈希为 0"));
				AddCheck(SnapshotA.bHasChassisPose, TEXT("快照未包含底盘位姿"));
				AddCheck(SnapshotA.Records.Num() > 0, TEXT("快照无状态记录"));
				AddMetric(TEXT("snapshot_records"), SnapshotA.Records.Num());
				AddCheck(FindSnapshotRecord(SnapshotA, NetworkRuntimeKeyGearbox()) != nullptr, TEXT("快照缺少 Gearbox.Main"));
				AddCheck(FindSnapshotRecord(SnapshotA, NetworkRuntimeKeyClutch()) != nullptr, TEXT("快照缺少 Clutch.Main"));
				AddCheck(FindSnapshotRecord(SnapshotA, NetworkRuntimeKeyTCS()) != nullptr, TEXT("快照缺少 TCS.Main"));
				AddCheck(FindSnapshotRecord(SnapshotA, NetworkRuntimeKeyPrimeMover()) != nullptr, TEXT("快照缺少 PrimeMover.Main"));
				AddCheck(FindSnapshotRecord(SnapshotA, NetworkRuntimeKeyPulses()) != nullptr, TEXT("快照缺少 Runtime.Pulses"));
				AddCheck(FindSnapshotRecord(SnapshotA, NetworkRuntimeKeyBaseline()) != nullptr, TEXT("快照缺少 Runtime.EventBaseline"));
				AddCheck(FindSnapshotRecord(SnapshotA, TEXT("Engine.Main.Shaft")) != nullptr, TEXT("快照缺少 Engine.Main.Shaft"));
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					AddCheck(FindSnapshotRecord(SnapshotA, NetworkRuntimeKeyWheel(WheelIndex)) != nullptr,
						FString::Printf(TEXT("快照缺少 Wheel.%d.Runtime"), WheelIndex));
					AddCheck(FindSnapshotRecord(SnapshotA, NetworkRuntimeKeyShaft(WheelIndex)) != nullptr,
						FString::Printf(TEXT("快照缺少 Wheel.%d.Shaft"), WheelIndex));
				}
				const FCirrovaNetworkStateRecord* Wheel0Record = FindSnapshotRecord(SnapshotA, NetworkRuntimeKeyWheel(0));
				const FCirrovaNetworkStateRecord* GearboxRecord = FindSnapshotRecord(SnapshotA, NetworkRuntimeKeyGearbox());
				AddCheck(Wheel0Record != nullptr && Wheel0Record->FieldCount == 5, TEXT("Wheel runtime 字段数不为 5"));
				AddCheck(GearboxRecord != nullptr && GearboxRecord->FieldCount == 9, TEXT("Gearbox 字段数不为 9"));

				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				LocationA = Latest ? Latest->Location : FVector::ZeroVector;
				WheelAnglesA = Vehicle->GetWheelStates();
				Vehicle->StartInputRecording();
				RecordingStartTime = Elapsed;
				Vehicle->SetThrottle(0.7f);
				Run1StartLocation = LocationA;
				Run1StartWheelAngles = WheelAnglesA;
			}

			if (bSnapshotSaved && !bRun1Done && Elapsed >= RecordingStartTime + 0.6f)
			{
				bRun1Done = true;
				Vehicle->SetThrottle(0.0f);
				Vehicle->StopInputRecording();
				RecordedFrameCount = Vehicle->GetRecordedFrameCount();
				AddMetric(TEXT("recorded_frames"), RecordedFrameCount);
				AddCheck(RecordedFrameCount > 5, TEXT("录制输入帧数不足"));
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				if (Latest)
				{
					Run1DisplacementM = static_cast<float>(
						FVector::DotProduct(Latest->Location - Run1StartLocation, FVector::ForwardVector) * 0.01
					);
					Run1SpeedMps = SpeedMps(Latest);
					Run1WheelAngleDelta = WheelAngleDelta(Run1StartWheelAngles, Latest->Wheels);
				}
				AddMetric(TEXT("run1_displacement_m"), Run1DisplacementM);
				AddMetric(TEXT("run1_speed_mps"), Run1SpeedMps);
				AddCheck(Run1DisplacementM > 0.05f, TEXT("第一次运行未产生位移"));

				FString RestoreError;
				const bool bRestored = Vehicle->TryRestoreStateSnapshot(SnapshotA, &RestoreError);
				AddCheck(bRestored, FString::Printf(TEXT("恢复快照失败：%s"), *RestoreError));
				RestoreTime = Elapsed;
			}

			if (bRun1Done && !bRestoreChecked && Elapsed >= RestoreTime + 0.25f)
			{
				bRestoreChecked = true;
				FCirrovaStateSnapshot SnapshotB;
				AddCheck(Vehicle->TrySaveStateSnapshot(SnapshotB), TEXT("恢复后保存快照失败"));
				FString Diff;
				float MaxDiff = 0.0f;
				const bool bRecordsMatch = CompareSnapshotRecords(SnapshotA, SnapshotB, 0.15f, Diff, MaxDiff);
				AddMetric(TEXT("restore_max_record_diff"), MaxDiff);
				AddCheck(bRecordsMatch, FString::Printf(TEXT("恢复后记录不一致：%s"), *Diff));
				AddMetric(TEXT("angle_A"), SnapshotWheelAngle(SnapshotA, 0));
				AddMetric(TEXT("angle_B"), SnapshotWheelAngle(SnapshotB, 0));
				if (const FCirrovaNetworkBridge* Bridge = Vehicle->GetNetworkBridgeForPhysicsThread())
				{
					AddMetric(TEXT("apply_failed"), Bridge->ApplyFailedCount.load());
					AddMetric(TEXT("pending_restore"), Bridge->bHasPendingRestoreSnapshot ? 1.0 : 0.0);
				}
				const TArray<FCirrovaWheelState>& RestoredWheels = Vehicle->GetWheelStates();
				AddMetric(TEXT("telemetry_angle_0"), RestoredWheels.Num() > 0 ? RestoredWheels[0].WheelAngleRad : 0.0);
				AddMetric(TEXT("telemetry_omega_0"), RestoredWheels.Num() > 0 ? RestoredWheels[0].Omega : 0.0);
				AddMetric(TEXT("gear_A"), SnapshotCurrentGear(SnapshotA));
				AddMetric(TEXT("gear_B"), SnapshotCurrentGear(SnapshotB));
				AddCheck(SnapshotCurrentGear(SnapshotB) == SnapshotCurrentGear(SnapshotA), TEXT("恢复后挡位不一致"));

				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				if (Latest)
				{
					const float PosErrCm = FVector::Dist(Latest->Location, LocationA);
					AddMetric(TEXT("restore_pos_err_cm"), PosErrCm);
					AddCheck(PosErrCm < 15.0f, FString::Printf(TEXT("恢复后底盘位置偏差过大 %.2f cm"), PosErrCm));
					AddCheck(SpeedMps(Latest) < 0.5f, FString::Printf(TEXT("恢复后静止速度过大 %.3f m/s"), SpeedMps(Latest)));
				}

				// 非法快照拒绝
				FCirrovaStateSnapshot BadSnapshot = SnapshotA;
				BadSnapshot.ProtocolVersion = 999;
				FString BadError;
				AddCheck(!Vehicle->TryRestoreStateSnapshot(BadSnapshot, &BadError), TEXT("非法协议快照未被拒绝"));
				AddCheck(!BadError.IsEmpty(), TEXT("非法快照未返回错误信息"));

				// 从恢复态开始第二次相同输入。
				Run2StartLocation = Latest ? Latest->Location : FVector::ZeroVector;
				Run2StartWheelAngles = Vehicle->GetWheelStates();
				Vehicle->SetThrottle(0.7f);
				Run2StartTime = Elapsed;
			}

			if (bRestoreChecked && !bRun2Done && Elapsed >= Run2StartTime + 0.6f)
			{
				bRun2Done = true;
				Vehicle->SetThrottle(0.0f);
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				if (Latest)
				{
					Run2DisplacementM = static_cast<float>(
						FVector::DotProduct(Latest->Location - Run2StartLocation, FVector::ForwardVector) * 0.01
					);
					Run2SpeedMps = SpeedMps(Latest);
					Run2WheelAngleDelta = WheelAngleDelta(Run2StartWheelAngles, Latest->Wheels);
				}
				AddMetric(TEXT("run2_displacement_m"), Run2DisplacementM);
				AddMetric(TEXT("run2_speed_mps"), Run2SpeedMps);
				AddMetric(TEXT("run2_wheel_angle_delta"), Run2WheelAngleDelta);
				AddMetric(TEXT("run1_wheel_angle_delta"), Run1WheelAngleDelta);
				AddCheck(FMath::Abs(Run2DisplacementM - Run1DisplacementM) < 0.35f,
					FString::Printf(TEXT("恢复后相同输入位移不一致 %.3f vs %.3f"), Run1DisplacementM, Run2DisplacementM));
				AddCheck(FMath::Abs(Run2SpeedMps - Run1SpeedMps) < 0.4f,
					FString::Printf(TEXT("恢复后相同输入速度不一致 %.3f vs %.3f"), Run1SpeedMps, Run2SpeedMps));
				AddCheck(FMath::Abs(Run2WheelAngleDelta - Run1WheelAngleDelta) < 0.6f,
					FString::Printf(TEXT("恢复后轮角增量不一致 %.3f vs %.3f"), Run1WheelAngleDelta, Run2WheelAngleDelta));

				// 录制回放 API：播放录制帧并确认活跃与推进。
				Vehicle->StartPlayback(false);
				PlaybackStartTime = Elapsed;
				AddCheck(Vehicle->IsPlaybackActive(), TEXT("StartPlayback 后未处于回放状态"));
			}

			if (bRun2Done && !bPlaybackChecked && Elapsed >= PlaybackStartTime + 0.25f)
			{
				bPlaybackChecked = true;
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				AddMetric(TEXT("playback_speed_mps"), SpeedMps(Latest));
				AddCheck(Vehicle->IsPlaybackActive(), TEXT("回放中状态丢失"));
				AddCheck(SpeedMps(Latest) > 0.2f, TEXT("回放未驱动载具"));
				Vehicle->StopPlayback();
				AddCheck(!Vehicle->IsPlaybackActive(), TEXT("StopPlayback 后仍处于回放状态"));
				Vehicle->SetThrottle(0.0f);
				Complete(TEXT("录制/回放/快照保存恢复与确定性重跑通过"));
			}
		}

	private:
		bool bSnapshotSaved = false;
		bool bRun1Done = false;
		bool bRestoreChecked = false;
		bool bRun2Done = false;
		bool bPlaybackChecked = false;
		FCirrovaStateSnapshot SnapshotA;
		FVector LocationA = FVector::ZeroVector;
		TArray<FCirrovaWheelState> WheelAnglesA;
		FVector Run1StartLocation = FVector::ZeroVector;
		TArray<FCirrovaWheelState> Run1StartWheelAngles;
		FVector Run2StartLocation = FVector::ZeroVector;
		TArray<FCirrovaWheelState> Run2StartWheelAngles;
		float RecordingStartTime = 0.0f;
		float RestoreTime = 0.0f;
		float Run2StartTime = 0.0f;
		float PlaybackStartTime = 0.0f;
		int32 RecordedFrameCount = 0;
		float Run1DisplacementM = 0.0f;
		float Run2DisplacementM = 0.0f;
		float Run1SpeedMps = 0.0f;
		float Run2SpeedMps = 0.0f;
		float Run1WheelAngleDelta = 0.0f;
		float Run2WheelAngleDelta = 0.0f;
	};

#pragma endregion

#pragma region T69 状态布局/版本/部分应用/拓扑重建

	class FT69NetworkStateLayoutScenario final : public FCirrovaTestScenario
	{
	public:
		FT69NetworkStateLayoutScenario() : FCirrovaTestScenario(TEXT("T69"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 250.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle) { return; }
			FCirrovaNetworkBridge* Bridge = Vehicle->GetNetworkBridgeForPhysicsThread();

			if (!bBaseSaved && Elapsed >= 0.9f)
			{
				bBaseSaved = true;
				AddCheck(Vehicle->TrySaveStateSnapshot(SnapshotA), TEXT("T69 保存基准快照失败"));
				BaseLayoutHash = SnapshotA.LayoutHash;
				BaseWheelCount = CountSnapshotRecordsWithPrefix(SnapshotA, TEXT("Wheel."));
				AddMetric(TEXT("base_records"), SnapshotA.Records.Num());
				AddMetric(TEXT("base_wheel_records"), BaseWheelCount);
				AddCheck(BaseWheelCount == 4, FString::Printf(TEXT("基准快照轮记录数应为 4，实际 %d"), BaseWheelCount));

				// 驱动到不同状态（切换到 2 挡并加速），以便检验恢复效果。
				Vehicle->SetGearInput(2);
				Vehicle->SetThrottle(0.5f);
				CategoryStartTime = Elapsed;
			}

			if (bBaseSaved && !bChanged && Elapsed >= CategoryStartTime + 0.5f)
			{
				bChanged = true;
				Vehicle->SetThrottle(0.0f);
				AddCheck(Vehicle->GetCurrentGear() == 2,
					FString::Printf(TEXT("准备阶段未进入 2 挡：%d"), Vehicle->GetCurrentGear()));
				const int32 ApplyFailedBefore = Bridge ? Bridge->ApplyFailedCount.load() : 0;

				// 1) 未知键记录：跳过且不失败。
				FCirrovaNetworkState TempState;
				TempState.Records = SnapshotA.Records;
				const float UnknownValue = 42.0f;
				CirrovaSetNetworkStateRecord(
					TempState,
					CirrovaMakeNetworkStateRecord(
						TEXT("Unknown.Old.Unit"),
						TEXT("UnknownType"),
						FCirrovaNetworkLimits::StateRecordVersion,
						MakeArrayView(&UnknownValue, 1)
					)
				);
				FCirrovaStateSnapshot UnknownSnapshot = SnapshotA;
				UnknownSnapshot.Records = TempState.Records;
				AddCheck(Vehicle->TryRestoreStateSnapshot(UnknownSnapshot), TEXT("含未知键快照排队失败"));
				WaitKind = EWaitKind::Unknown;
				WaitStartTime = Elapsed;
				ApplyFailedBeforeWait = ApplyFailedBefore;
			}

			if (WaitKind == EWaitKind::Unknown && Elapsed >= WaitStartTime + 0.25f)
			{
				WaitKind = EWaitKind::None;
				AddCheck(Bridge && Bridge->ApplyFailedCount.load() == ApplyFailedBeforeWait,
					TEXT("未知键记录不应使应用失败"));
				AddCheck(SnapshotCurrentGear(SnapshotA) == 1, TEXT("基准快照挡位应为 1"));
				AddMetric(TEXT("gear_after_unknown"), Vehicle->GetCurrentGear());

				// 2) 已知记录版本不符：跳过该记录（挡位保持当前值），其余记录照常应用。
				FCirrovaStateSnapshot VersionSnapshot = SnapshotA;
				const int32 GearboxIndex = FindSnapshotRecordIndex(VersionSnapshot, NetworkRuntimeKeyGearbox());
				AddCheck(GearboxIndex != INDEX_NONE, TEXT("未找到 Gearbox.Main 记录"));
				if (GearboxIndex != INDEX_NONE)
				{
					VersionSnapshot.Records[GearboxIndex].Version = 77;
					VersionSnapshot.Records[GearboxIndex].Values[0] = 3.0f;
				}
				AddCheck(Vehicle->TryRestoreStateSnapshot(VersionSnapshot), TEXT("版本不符快照排队失败"));
				WaitKind = EWaitKind::VersionMismatch;
				WaitStartTime = Elapsed;
				ApplyFailedBeforeWait = Bridge ? Bridge->ApplyFailedCount.load() : 0;
			}

			if (WaitKind == EWaitKind::VersionMismatch && Elapsed >= WaitStartTime + 0.25f)
			{
				WaitKind = EWaitKind::None;
				AddCheck(Bridge && Bridge->ApplyFailedCount.load() == ApplyFailedBeforeWait,
					TEXT("单记录版本不符不应整包失败"));
				AddMetric(TEXT("gear_after_version_skip"), Vehicle->GetCurrentGear());
				AddCheck(Vehicle->GetCurrentGear() == 1,
					FString::Printf(TEXT("版本不符记录应跳过而保持当前 1 挡：%d"), Vehicle->GetCurrentGear()));

				// 3) 部分应用保护：一个有效挡位记录 + 一个字段数非法轮记录 → 整包拒绝不半写。
				FCirrovaStateSnapshot PartialSnapshot = SnapshotA;
				const int32 GearboxIdx2 = FindSnapshotRecordIndex(PartialSnapshot, NetworkRuntimeKeyGearbox());
				if (GearboxIdx2 != INDEX_NONE) { PartialSnapshot.Records[GearboxIdx2].Values[0] = 4.0f; }
				const int32 WheelIdx = FindSnapshotRecordIndex(PartialSnapshot, NetworkRuntimeKeyWheel(0));
				AddCheck(WheelIdx != INDEX_NONE, TEXT("未找到 Wheel.0.Runtime 记录"));
				if (WheelIdx != INDEX_NONE) { PartialSnapshot.Records[WheelIdx].FieldCount = 1; }
				ApplyFailedBeforeWait = Bridge ? Bridge->ApplyFailedCount.load() : 0;
				AddCheck(Vehicle->TryRestoreStateSnapshot(PartialSnapshot), TEXT("部分非法快照排队失败"));
				WaitKind = EWaitKind::Partial;
				WaitStartTime = Elapsed;
			}

			if (WaitKind == EWaitKind::Partial && Elapsed >= WaitStartTime + 0.25f)
			{
				WaitKind = EWaitKind::None;
				AddMetric(TEXT("gear_after_partial_guard"), Vehicle->GetCurrentGear());
				AddCheck(Vehicle->GetCurrentGear() == 1,
					FString::Printf(TEXT("非法记录导致部分应用（挡位被改）：%d"), Vehicle->GetCurrentGear()));
				AddCheck(Bridge && Bridge->ApplyFailedCount.load() == ApplyFailedBeforeWait + 1,
					FString::Printf(TEXT("部分非法状态应累计一次应用失败，实际 %d"),
						Bridge ? Bridge->ApplyFailedCount.load() : -1));

				// 4) LayoutHash 不符：按键记录级应用，仍成功。
				FCirrovaStateSnapshot LayoutSnapshot = SnapshotA;
				LayoutSnapshot.LayoutHash ^= 0x5A5A5A5Au;
				ApplyFailedBeforeWait = Bridge ? Bridge->ApplyFailedCount.load() : 0;
				AddCheck(Vehicle->TryRestoreStateSnapshot(LayoutSnapshot), TEXT("布局哈希不符快照排队失败"));
				WaitKind = EWaitKind::Layout;
				WaitStartTime = Elapsed;
			}

			if (WaitKind == EWaitKind::Layout && Elapsed >= WaitStartTime + 0.25f)
			{
				WaitKind = EWaitKind::None;
				AddCheck(Bridge && Bridge->ApplyFailedCount.load() == ApplyFailedBeforeWait,
					TEXT("布局哈希不符不应使应用失败"));
				AddMetric(TEXT("gear_after_layout_restore"), Vehicle->GetCurrentGear());
				AddCheck(Vehicle->GetCurrentGear() == SnapshotCurrentGear(SnapshotA),
					TEXT("布局哈希不符时仍应按键恢复挡位"));

				// 5) 拓扑重建：禁用一轮后记录数/布局变化，恢复后再回到 4 轮。
				AddCheck(Vehicle->SetWheelEnabled(1, false), TEXT("禁用轮 1 失败"));
				WaitKind = EWaitKind::WheelDisabled;
				WaitStartTime = Elapsed;
			}

			if (WaitKind == EWaitKind::WheelDisabled && Elapsed >= WaitStartTime + 0.35f)
			{
				WaitKind = EWaitKind::None;
				FCirrovaStateSnapshot SnapshotC;
				AddCheck(Vehicle->TrySaveStateSnapshot(SnapshotC), TEXT("禁用轮后保存快照失败"));
				const int32 WheelRecordsC = CountSnapshotRecordsWithPrefix(SnapshotC, TEXT("Wheel."));
				AddMetric(TEXT("wheel_records_after_disable"), WheelRecordsC);
				AddMetric(TEXT("layout_hash_before"), static_cast<double>(BaseLayoutHash));
				AddMetric(TEXT("layout_hash_after_disable"), static_cast<double>(SnapshotC.LayoutHash));
				AddCheck(WheelRecordsC == 3, FString::Printf(TEXT("禁用轮后轮记录应为 3，实际 %d"), WheelRecordsC));
				AddCheck(SnapshotC.LayoutHash != BaseLayoutHash, TEXT("拓扑变更后 LayoutHash 未变化"));

				AddCheck(Vehicle->SetWheelEnabled(1, true), TEXT("重新启用轮 1 失败"));
				WaitKind = EWaitKind::WheelRestored;
				WaitStartTime = Elapsed;
			}

			if (WaitKind == EWaitKind::WheelRestored && Elapsed >= WaitStartTime + 0.35f)
			{
				WaitKind = EWaitKind::None;
				FCirrovaStateSnapshot SnapshotD;
				AddCheck(Vehicle->TrySaveStateSnapshot(SnapshotD), TEXT("恢复轮后保存快照失败"));
				const int32 WheelRecordsD = CountSnapshotRecordsWithPrefix(SnapshotD, TEXT("Wheel."));
				AddMetric(TEXT("wheel_records_after_restore"), WheelRecordsD);
				AddCheck(WheelRecordsD == 4, FString::Printf(TEXT("恢复轮后轮记录应回到 4，实际 %d"), WheelRecordsD));
				AddCheck(SnapshotD.LayoutHash == BaseLayoutHash, TEXT("恢复原拓扑后 LayoutHash 应恢复一致"));
				Complete(TEXT("状态布局哈希/未知键/版本跳过/部分应用保护/拓扑重建通过"));
			}
		}

	private:
		enum class EWaitKind : uint8 { None, Unknown, VersionMismatch, Partial, Layout, WheelDisabled, WheelRestored };
		bool bBaseSaved = false;
		bool bChanged = false;
		FCirrovaStateSnapshot SnapshotA;
		uint32 BaseLayoutHash = 0;
		int32 BaseWheelCount = 0;
		float CategoryStartTime = 0.0f;
		float WaitStartTime = 0.0f;
		int32 ApplyFailedBeforeWait = 0;
		EWaitKind WaitKind = EWaitKind::None;
	};

#pragma endregion

#pragma region T70 网络集成/本地控制/生命周期

	class FT70NetworkIntegrationScenario final : public FCirrovaTestScenario
	{
	public:
		FT70NetworkIntegrationScenario() : FCirrovaTestScenario(TEXT("T70"), 15.0f) {}

		~FT70NetworkIntegrationScenario() override
		{
			if (!bPredictionSettingCaptured) { return; }
			if (UPhysicsSettings* Settings = UPhysicsSettings::Get())
			{
				Settings->PhysicsPrediction.bEnablePhysicsPrediction = OriginalPredictionSetting;
			}
		}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			GroundTransform = Ground;
			if (const UPhysicsSettings* Settings = UPhysicsSettings::Get())
			{
				OriginalPredictionSetting = Settings->PhysicsPrediction.bEnablePhysicsPrediction;
				bPredictionSettingCaptured = true;
			}
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			PredictionEnabled = FCirrovaPhysicsAdapter::IsNetworkPhysicsPredictionEnabled();
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle) { return; }

			if (!bPathChecked && Elapsed >= 0.6f)
			{
				bPathChecked = true;
				AddMetric(TEXT("prediction_enabled"), PredictionEnabled ? 1.0 : 0.0);
				AddCheck(Vehicle->GetNetworkBridgeForPhysicsThread() != nullptr, TEXT("网络桥始终应被创建"));
				if (!PredictionEnabled)
				{
					AddCheck(Vehicle->GetNetworkPhysicsComponent() == nullptr, TEXT("预测关闭时不应创建网络物理组件"));
					AddCheck(!Vehicle->IsNetworkPhysicsPredictionActive(), TEXT("预测关闭时网络预测不应生效"));
				}
				else
				{
					AddCheck(Vehicle->GetNetworkPhysicsComponent() != nullptr, TEXT("预测开启时应创建/复用网络物理组件"));
				}
				FCirrovaStateSnapshot Snapshot;
				AddCheck(Vehicle->TrySaveStateSnapshot(Snapshot), TEXT("预测关闭时快照 API 仍应可用"));
				AddCheck(Snapshot.Records.Num() > 0, TEXT("初始快照状态记录为空"));

				// 显式本地控制覆盖优先级。
				AddCheck(Vehicle->IsLocallyControlled(), TEXT("默认普通 Actor 应视为本地控制"));
				AddCheck(Vehicle->GetVehicleTelemetry().bLocallyControlled, TEXT("遥测本地控制标志与查询不一致"));
				Vehicle->SetLocallyControlled(false);
				AddCheck(!Vehicle->IsLocallyControlled(), TEXT("SetLocallyControlled(false) 未生效"));
				AddCheck(Vehicle->HasLocallyControlledOverride(), TEXT("显式覆盖标志未设置"));
				AddCheck(!Vehicle->GetVehicleTelemetry().bLocallyControlled, TEXT("遥测未同步覆盖后的本地控制"));
				Vehicle->SetLocallyControlled(true);
				AddCheck(Vehicle->IsLocallyControlled(), TEXT("SetLocallyControlled(true) 未生效"));
				Vehicle->ClearLocallyControlledOverride();
				AddCheck(!Vehicle->HasLocallyControlledOverride(), TEXT("清除覆盖后标志仍存在"));
				AddCheck(Vehicle->IsLocallyControlled(), TEXT("清除覆盖后应回到默认本地控制"));

				// SimulatedProxy 强制非本地，覆盖显式声明无效。
				Owner = Vehicle->GetOwner();
				if (Owner)
				{
					OriginalRole = Owner->GetLocalRole();
					Owner->SetRole(ROLE_SimulatedProxy);
					AddCheck(!Vehicle->IsLocallyControlled(), TEXT("SimulatedProxy 仍报告本地控制"));
					Vehicle->SetLocallyControlled(true);
					AddCheck(!Vehicle->HasLocallyControlledOverride(), TEXT("SimulatedProxy 不应接受显式本地覆盖"));
					AddCheck(!Vehicle->IsLocallyControlled(), TEXT("SimulatedProxy 覆盖后仍报告本地控制"));
					Owner->SetRole(OriginalRole);
					AddCheck(Vehicle->IsLocallyControlled(), TEXT("恢复角色后本地控制未恢复"));
				}

				// 生命周期：重复销毁/重建幂等。
				const int32 RegisteredBefore = Harness.GetRegisteredVehicleCount();
				AddCheck(RegisteredBefore == 1, TEXT("初始注册数量不为 1"));
				Vehicle->OnDestroyPhysicsState();
				AddCheck(Harness.GetRegisteredVehicleCount() == 0, TEXT("销毁后仍注册"));
				if (!PredictionEnabled)
				{
					AddCheck(Vehicle->GetNetworkPhysicsComponent() == nullptr, TEXT("销毁物理状态不应创建网络组件"));
				}
				Vehicle->OnCreatePhysicsState();
				AddCheck(Harness.GetRegisteredVehicleCount() == 1, TEXT("重建后注册数量不为 1"));
				if (!PredictionEnabled)
				{
					AddCheck(Vehicle->GetNetworkPhysicsComponent() == nullptr, TEXT("预测关闭时重建仍不应创建网络组件"));
				}
				RecreateTime = Elapsed;
			}

			if (bPathChecked && !bFinalChecked && Elapsed >= RecreateTime + 0.4f)
			{
				bFinalChecked = true;
				AddCheck(Harness.GetRegisteredVehicleCount() == 1, TEXT("重建后稳态注册数量不为 1"));
				AddCheck(Harness.GetActiveWheelConstraintCount() == 4, TEXT("重建后活动轮胎约束数量不为 4"));
				AddCheck(Vehicle->GetVehicleTelemetry().bValid, TEXT("重建后遥测无效"));
				FCirrovaStateSnapshot Snapshot;
				AddCheck(Vehicle->TrySaveStateSnapshot(Snapshot), TEXT("重建后无法保存状态快照"));
				AddCheck(Snapshot.Records.Num() > 0, TEXT("重建后快照记录为空"));

				FString ReparentError;
				AddCheck(!Vehicle->TryReparentPart(0, 1, ReparentError) && !ReparentError.IsEmpty(),
					TEXT("未配置轴列表时重挂应返回可读错误"));

				Vehicle->SetGear(2);
				Vehicle->SetThrottle(0.6f);
				ResetDriveStartTime = Elapsed;
			}

			if (bFinalChecked && !bResetChecked && Elapsed >= ResetDriveStartTime + 0.4f)
			{
				bResetChecked = true;
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				const float BeforeResetSpeed = SpeedMps(Latest);
				AddMetric(TEXT("speed_before_reset"), BeforeResetSpeed);
				AddCheck(BeforeResetSpeed > 0.05f, TEXT("重置前未驱动物体，无法验证重置"));
				AddCheck(Vehicle->GetCurrentGear() == 2, TEXT("重置前未进入 2 挡"));
				Vehicle->ResetVehicleState();
				ResetTime = Elapsed;
			}

			if (bResetChecked && !bResetVerified && Elapsed >= ResetTime + 0.35f)
			{
				bResetVerified = true;
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				const float AfterResetSpeed = SpeedMps(Latest);
				AddMetric(TEXT("speed_after_reset"), AfterResetSpeed);
				AddCheck(Vehicle->GetCurrentGear() == 0, FString::Printf(TEXT("重置后挡位应为 0：%d"), Vehicle->GetCurrentGear()));
				AddCheck(AfterResetSpeed < 0.2f, FString::Printf(TEXT("重置后仍有速度 %.3f m/s"), AfterResetSpeed));
				AddCheck(Harness.GetRegisteredVehicleCount() == 1, TEXT("重置不应销毁物理状态"));
				AddCheck(Harness.GetActiveWheelConstraintCount() == 4, TEXT("重置后活动轮胎约束数量不为 4"));
				AddCheck(Vehicle->GetVehicleTelemetry().bValid, TEXT("重置后遥测无效"));

				if (!PredictionEnabled && !bEnabledVehicleSpawned)
				{
					// 临时开启引擎预测设置，验证运行时创建/注册网络组件与数据历史路径。
					bEnabledVehicleSpawned = true;
					if (UPhysicsSettings* Settings = UPhysicsSettings::Get())
					{
						Settings->PhysicsPrediction.bEnablePhysicsPrediction = true;
					}
					FCirrovaTestVehicleSetup EnabledSetup;
					EnabledSetup.bEnableAerodynamics = false;
					Harness.SpawnVehicle(
						Harness.MakeVehicleOnGround(GroundTransform, 0.02f, 0.0f, -8.0f),
						EnabledSetup
					);
					EnabledVehicleStartTime = Elapsed;
				}
				else
				{
					if (bPredictionSettingCaptured)
					{
						if (UPhysicsSettings* Settings = UPhysicsSettings::Get())
						{
							Settings->PhysicsPrediction.bEnablePhysicsPrediction = OriginalPredictionSetting;
						}
					}
					Complete(TEXT("网络预测关闭零开销/本地控制优先级/生命周期幂等/状态重置验证通过"));
				}
			}

			if (bEnabledVehicleSpawned && !bEnabledVehicleChecked && Elapsed >= EnabledVehicleStartTime + 0.5f)
			{
				bEnabledVehicleChecked = true;
				ACirrovaTestVehicle* EnabledVehicle = Harness.GetVehicle(1);
				UCirrovaVehicleComponent* EnabledComponent = EnabledVehicle ? EnabledVehicle->GetVehicleComponent() : nullptr;
				AddCheck(EnabledComponent != nullptr, TEXT("预测开启路径未生成第二个载具组件"));
				if (EnabledComponent)
				{
					AddCheck(EnabledComponent->GetNetworkPhysicsComponent() != nullptr, TEXT("预测开启时未创建/复用网络物理组件"));
					AddCheck(EnabledComponent->IsNetworkPhysicsPredictionActive(), TEXT("预测开启时网络预测未生效"));
					AddCheck(EnabledComponent->GetNetworkBridgeForPhysicsThread() != nullptr, TEXT("预测开启时网络桥为空"));
					FCirrovaStateSnapshot EnabledSnapshot;
					const bool bSaved = EnabledComponent->TrySaveStateSnapshot(EnabledSnapshot);
					AddMetric(TEXT("enabled_snapshot_records"), EnabledSnapshot.Records.Num());
					AddCheck(bSaved && EnabledSnapshot.Records.Num() > 0, TEXT("预测开启路径无法保存有效状态快照"));
				}
				if (bPredictionSettingCaptured)
				{
					if (UPhysicsSettings* Settings = UPhysicsSettings::Get())
					{
						Settings->PhysicsPrediction.bEnablePhysicsPrediction = OriginalPredictionSetting;
					}
				}
				Complete(TEXT("网络预测关闭与开启路径/本地控制优先级/生命周期幂等/状态重置通过"));
			}
		}

	private:
		bool PredictionEnabled = false;
		bool bPathChecked = false;
		bool bFinalChecked = false;
		float RecreateTime = 0.0f;
		float ResetDriveStartTime = 0.0f;
		float ResetTime = 0.0f;
		float EnabledVehicleStartTime = 0.0f;
		bool bResetChecked = false;
		bool bResetVerified = false;
		bool bEnabledVehicleSpawned = false;
		bool bEnabledVehicleChecked = false;
		bool OriginalPredictionSetting = false;
		bool bPredictionSettingCaptured = false;
		FTransform GroundTransform = FTransform::Identity;
		AActor* Owner = nullptr;
		ENetRole OriginalRole = ROLE_Authority;
	};

#pragma endregion
}

namespace CirrovaTest
{
	TUniquePtr<FCirrovaTestScenario> CreateNetworkRuntimeScenario(const FString& Name)
	{
		if (Name == TEXT("T68")) { return MakeUnique<FT68ReplaySnapshotScenario>(); }
		if (Name == TEXT("T69")) { return MakeUnique<FT69NetworkStateLayoutScenario>(); }
		if (Name == TEXT("T70")) { return MakeUnique<FT70NetworkIntegrationScenario>(); }
		return nullptr;
	}
}
