#include "CirrovaTestScenarios.h"

#include "CirrovaDiagnostics.h"
#include "CirrovaNetworkPhysics.h"
#include "CirrovaTestSupport.h"
#include "CirrovaVehicleSoundComponent.h"
#include "Components/AudioComponent.h"
#include "Components/BoxComponent.h"
#include "HAL/IConsoleManager.h"
#include "PhysicsEngine/PhysicsSettings.h"

using namespace CirrovaTestSupport;

namespace
{
#pragma region T62 物理状态生命周期

	class FT62LifecycleScenario final : public FCirrovaTestScenario
	{
	public:
		FT62LifecycleScenario() : FCirrovaTestScenario(TEXT("T62"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 100.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle) { Fail(TEXT("生命周期测试载具组件丢失")); return; }

			if (!bDestroyed && Elapsed >= 0.4f)
			{
				bDestroyed = true;
				AddCheck(Vehicle->ShouldCreatePhysicsState(), TEXT("ShouldCreatePhysicsState 应为 true"));
				AddCheck(Vehicle->GetVehicleTelemetry().bValid, TEXT("物理状态激活前遥测应有效"));
				AddCheck(Harness.GetRegisteredVehicleCount() == 1, TEXT("初始未注册载具"));
				AddCheck(Harness.GetActiveWheelConstraintCount() == 4, TEXT("初始活动轮胎约束数量不为 4"));
				Vehicle->OnDestroyPhysicsState();
				AddCheck(Harness.GetRegisteredVehicleCount() == 0, TEXT("销毁物理状态后仍注册"));
				AddCheck(!Vehicle->GetVehicleTelemetry().bValid, TEXT("销毁物理状态后遥测仍有效"));
			}
			if (!bConstraintChecked && Elapsed >= 0.7f)
			{
				bConstraintChecked = true;
				AddCheck(Harness.GetActiveWheelConstraintCount() == 0, TEXT("物理状态销毁后约束槽未释放"));
				Vehicle->OnCreatePhysicsState();
				AddCheck(Harness.GetRegisteredVehicleCount() == 1, TEXT("重建物理状态后未重新注册"));
				AddCheck(Vehicle->GetVehicleTelemetry().bValid, TEXT("重建物理状态后遥测应恢复有效"));
			}
			if (Elapsed < 1.2f) { return; }
			AddCheck(Harness.GetActiveWheelConstraintCount() == 4, TEXT("重建物理状态后约束数量不为 4"));
			AddCheck(Harness.GetRegisteredVehicleCount() == 1, TEXT("重建后注册数量不为 1"));
			Complete(TEXT("物理状态生命周期：销毁/清理/重建幂等通过"));
		}

	private:
		bool bDestroyed = false;
		bool bConstraintChecked = false;
	};

#pragma endregion

#pragma region T72 声音组件逻辑

	class FT72SoundScenario final : public FCirrovaTestScenario
	{
	public:
		FT72SoundScenario() : FCirrovaTestScenario(TEXT("T72"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!TestVehicle || !Vehicle) { Fail(TEXT("声音测试载具创建失败")); return; }

			Audio = NewObject<UAudioComponent>(TestVehicle, TEXT("CirrovaTestAudio"));
			if (Audio)
			{
				Audio->SetupAttachment(TestVehicle->GetRootComponent());
				Audio->bAutoActivate = false;
				Audio->RegisterComponent();
			}
			else
			{
				Fail(TEXT("声音测试音频组件创建失败"));
				return;
			}
			Sound = NewObject<UCirrovaVehicleSoundComponent>(TestVehicle, TEXT("CirrovaTestSound"));
			if (Sound)
			{
				Sound->SimulationComponentReference.OverrideComponent = Vehicle;
				Sound->AudioComponentReference.OverrideComponent = Audio;
				Sound->bAutoPlay = false;
				Sound->RegisterComponent();
			}
			else
			{
				Fail(TEXT("声音测试组件创建失败"));
				return;
			}
			if (Sound && Audio)
			{
				Sound->Play();
				Sound->Stop();
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle || !Sound) { if (Elapsed > 2.0f) { Fail(TEXT("声音测试夹具丢失")); } return; }
			if (!bDriving && Elapsed >= 0.2f)
			{
				bDriving = true;
				AddCheck(Sound->IsObserving(), TEXT("声音组件未绑定仿真组件"));
				Vehicle->SetThrottle(0.7f);
				Vehicle->SetGearInput(2);
			}
			if (Elapsed >= 1.0f && !bChecked)
			{
				bChecked = true;
				AddMetric(TEXT("float_push_count"), Sound->GetFloatPushCount());
				AddMetric(TEXT("int_push_count"), Sound->GetIntPushCount());
				AddMetric(TEXT("trigger_count"), Sound->GetTriggerCount());
				AddCheck(Sound->GetFloatPushCount() > 0, TEXT("连续参数未推送"));
				AddCheck(Sound->GetIntPushCount() > 0, TEXT("挡位参数未推送"));
				AddCheck(Sound->GetTriggerCount() > 0, TEXT("换挡事件未触发声音参数"));
				Complete(TEXT("声音组件订阅/连续参数差异推送/事件触发通过"));
			}
		}

	private:
		UAudioComponent* Audio = nullptr;
		UCirrovaVehicleSoundComponent* Sound = nullptr;
		bool bDriving = false;
		bool bChecked = false;
	};

#pragma endregion

#pragma region T73 遥测与调试查询

	class FT73TelemetryScenario final : public FCirrovaTestScenario
	{
	public:
		FT73TelemetryScenario() : FCirrovaTestScenario(TEXT("T73"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			ACirrovaTestVehicle* TestVehicle = Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			if (TestVehicle)
			{
				TestVehicle->SetInputs(0.6f, 0.1f, 0.0f, 1);
			}
			else
			{
				Fail(TEXT("无法创建遥测测试载具"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.0f) { return; }
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle) { Fail(TEXT("遥测测试载具组件丢失")); return; }
			const FCirrovaVehicleTelemetry Telemetry = Vehicle->GetVehicleTelemetry();
			AddMetric(TEXT("telemetry_speed_kmh"), Telemetry.SpeedKmh);
			AddMetric(TEXT("telemetry_rpm"), Telemetry.EngineRPM);
			AddMetric(TEXT("telemetry_torque"), Telemetry.EngineTorque);
			AddCheck(Telemetry.bValid, TEXT("遥测无效"));
			AddCheck(FMath::IsFinite(Telemetry.SpeedKmh) && Telemetry.SpeedKmh > 1.0f, TEXT("遥测车速异常"));
			AddCheck(FMath::IsFinite(Telemetry.SpeedMph) && Telemetry.SpeedMph > 0.5f, TEXT("遥测 mph 异常"));
			AddCheck(Telemetry.Gear == Vehicle->GetCurrentGear(), TEXT("遥测挡位与查询不一致"));
			AddCheck(Telemetry.bReversing == Vehicle->IsReversing(), TEXT("遥测倒车标志不一致"));
			AddCheck(Telemetry.WheelCount == 4, TEXT("遥测轮数不为 4"));
			AddCheck(Telemetry.bGrounded, TEXT("遥测未接地"));
			AddCheck(Telemetry.EngineMaxRPM > 0.0f && Telemetry.EngineRPM > 0.0f, TEXT("遥测转速异常"));
			AddCheck(Telemetry.EngineRPMRatio >= 0.0f && Telemetry.EngineRPMRatio <= 1.0f, TEXT("遥测转速比越界"));
			AddCheck(FMath::IsFinite(Telemetry.EngineTorque), TEXT("遥测扭矩非有限"));
			AddCheck(Telemetry.ClutchEngagement >= 0.0f && Telemetry.ClutchEngagement <= 1.0f, TEXT("遥测离合接合量越界"));
			AddCheck(Telemetry.TCSModulation >= 0.0f && Telemetry.TCSModulation <= 1.0f, TEXT("遥测 TCS 越界"));
			AddCheck(Telemetry.CurrentModuleRevision > 0, TEXT("遥测修订号未更新"));
			AddCheck(Telemetry.bLocallyControlled, TEXT("单机遥测应本地控制"));
			AddCheck(Vehicle->GetInterpolatedWheelStates().Num() == 4, TEXT("插值轮状态数量不为 4"));
			Complete(TEXT("遥测字段与组件查询一致且有限"));
		}
	};

#pragma endregion

#pragma region T77 诊断与调试

	class FT77DiagnosticsScenario final : public FCirrovaTestScenario
	{
	public:
		FT77DiagnosticsScenario() : FCirrovaTestScenario(TEXT("T77"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 100.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 0.5f) { return; }
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle) { Fail(TEXT("诊断测试载具组件丢失")); return; }
			UWorld* World = Harness.GetWorld();
			const int32 Count = UCirrovaDiagnostics::GetRegisteredVehicleCount(World);
			const int32 ActiveConstraints = UCirrovaDiagnostics::GetActiveWheelConstraintCount(World);
			const float PreMs = UCirrovaDiagnostics::GetLastPreSimulateMs(World);
			const float PostMs = UCirrovaDiagnostics::GetLastPostSolveMs(World);
			const int64 Resims = UCirrovaDiagnostics::GetResimulatedFrameCount(World);
			const int64 NetErrors = UCirrovaDiagnostics::GetNetworkSerializationErrorCount(World);
			AddMetric(TEXT("registered"), Count);
			AddMetric(TEXT("constraints"), ActiveConstraints);
			AddCheck(Count == 1, TEXT("诊断注册载具数量错误"));
			AddCheck(ActiveConstraints == 4, TEXT("诊断活动约束数量错误"));
			AddCheck(FMath::IsFinite(PreMs) && PreMs >= 0.0f, TEXT("PreSimulate 耗时无效"));
			AddCheck(FMath::IsFinite(PostMs) && PostMs >= 0.0f, TEXT("PostSolve 耗时无效"));
			AddCheck(Resims == 0 && NetErrors == 0, TEXT("单机诊断计数应保持 0"));
			AddCheck(!Vehicle->GetWheelDebugText(0).IsEmpty(), TEXT("车轮调试文本为空"));
			Vehicle->LogDebugSnapshot();
			const IConsoleVariable* DrawCVar = IConsoleManager::Get().FindConsoleVariable(TEXT("Cirrova.Debug.Draw"));
			AddCheck(DrawCVar != nullptr && DrawCVar->GetInt() == 0, TEXT("Cirrova.Debug.Draw 默认应为 0"));
			const IConsoleVariable* ResimCacheCVar = IConsoleManager::Get().FindConsoleVariable(TEXT("Cirrova.Net.ResimRaycastCache"));
			AddCheck(ResimCacheCVar != nullptr && ResimCacheCVar->GetInt() == 1, TEXT("Cirrova.Net.ResimRaycastCache 默认应为 1"));
			Complete(TEXT("诊断计数/阶段耗时/调试文本与 CVar 默认值验证通过"));
		}
	};

#pragma endregion

#pragma region T79 一次性脉冲

	class FT79PulseScenario final : public FCirrovaTestScenario
	{
	public:
		FT79PulseScenario() : FCirrovaTestScenario(TEXT("T79"), 15.0f) {}

		~FT79PulseScenario() override
		{
			RestoreSubstepping();
		}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			// 启用 2 个物理子步（60 Hz 固定帧率下 1/120 s 子步）：验证脉冲仅首个消费子步生效。
			if (UPhysicsSettings* Settings = UPhysicsSettings::Get())
			{
				bOriginalSubstepping = Settings->bSubstepping;
				OriginalMaxSubstepDeltaTime = Settings->MaxSubstepDeltaTime;
				OriginalMaxSubsteps = Settings->MaxSubsteps;
				Settings->bSubstepping = true;
				Settings->MaxSubstepDeltaTime = 1.0f / 120.0f;
				Settings->MaxSubsteps = 4;
				bAppliedSubstepping = true;
			}

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 100.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle) { Fail(TEXT("脉冲测试载具组件丢失")); return; }

			if (!bObservedSolverDt && Elapsed >= 0.2f)
			{
				bObservedSolverDt = true;
				const float SolverDt = Vehicle->GetSolverDeltaTime();
				AddMetric(TEXT("solver_dt_ms"), SolverDt * 1000.0f);
				AddCheck(SolverDt > 0.006f && SolverDt < 0.011f,
					FString::Printf(TEXT("多子步求解器步长 %.2f ms 应接近 8.33 ms"), SolverDt * 1000.0f));
			}

			if (!bUpPulse && Elapsed >= 0.1f)
			{
				bUpPulse = true;
				Vehicle->SetGearInput(1);
				Vehicle->SetInputBool(TEXT("ChangeUp"), true);
			}
			if (!bDownPulse && Elapsed >= 0.6f)
			{
				bDownPulse = true;
				AddMetric(TEXT("after_up_gear"), Vehicle->GetCurrentGear());
				if (Vehicle->GetCurrentGear() != 2)
				{
					AddFailure(FString::Printf(TEXT("ChangeUp 脉冲未恰好升一挡（当前 %d）"), Vehicle->GetCurrentGear()));
				}
				Vehicle->SetInputBool(TEXT("ChangeDown"), true);
			}
			if (!bNeutralPulse && Elapsed >= 1.0f)
			{
				bNeutralPulse = true;
				AddMetric(TEXT("after_down_gear"), Vehicle->GetCurrentGear());
				AddCheck(Vehicle->GetCurrentGear() == 1,
					FString::Printf(TEXT("ChangeDown 脉冲未恰好降一挡（当前 %d）"), Vehicle->GetCurrentGear()));
				Vehicle->SetInputBool(TEXT("TransmissionNeutral"), true);
			}
			if (!bNeutralChecked && Elapsed >= 1.4f)
			{
				bNeutralChecked = true;
				AddMetric(TEXT("after_neutral_gear"), Vehicle->GetCurrentGear());
				AddCheck(Vehicle->GetCurrentGear() == 0,
					FString::Printf(TEXT("TransmissionNeutral 脉冲未回到空挡（当前 %d）"), Vehicle->GetCurrentGear()));
				// 从空挡再发一次升挡脉冲：应只升到 1 挡（多子步不重复步进到 2 挡）。
				Vehicle->SetInputBool(TEXT("ChangeUp"), true);
			}
			if (!bNeutralUpChecked && Elapsed >= 1.8f)
			{
				bNeutralUpChecked = true;
				AddMetric(TEXT("neutral_up_gear"), Vehicle->GetCurrentGear());
				AddCheck(Vehicle->GetCurrentGear() == 1,
					FString::Printf(TEXT("空挡 ChangeUp 脉冲未只升一挡（当前 %d）"), Vehicle->GetCurrentGear()));

				AddCheck(Vehicle->TrySaveStateSnapshot(SnapshotA), TEXT("T79 保存基准快照失败"));
				FCirrovaNetworkState TempState;
				TempState.Records = SnapshotA.Records;
				FCirrovaNetworkStateRecord PulseRecord;
				const uint32 PulseHash = CirrovaNetworkStableKeyHash(TEXT("Runtime.Pulses"));
				const bool bFoundPulse = CirrovaFindNetworkStateRecord(TempState, PulseHash, PulseRecord);
				AddCheck(bFoundPulse, TEXT("T79 快照缺少 Runtime.Pulses 记录"));
				if (bFoundPulse)
				{
					PulseRecord.Values[0] = 1.0f;
					PulseRecord.Values[1] = 0.0f;
					PulseRecord.Values[2] = 0.0f;
					CirrovaSetNetworkStateRecord(TempState, PulseRecord);
				}
				FCirrovaStateSnapshot RestoreSnapshot = SnapshotA;
				RestoreSnapshot.Records = TempState.Records;
				FString RestoreError;
				const bool bRestored = Vehicle->TryRestoreStateSnapshot(RestoreSnapshot, &RestoreError);
				AddCheck(bRestored,
					FString::Printf(TEXT("T79 恢复 ClearAfterConsumed 快照失败：%s"), *RestoreError));
			}
			if (!bRestoreConsumedChecked && Elapsed >= 2.2f)
			{
				bRestoreConsumedChecked = true;
				AddMetric(TEXT("restored_pulse_gear"), Vehicle->GetCurrentGear());
				AddCheck(Vehicle->GetCurrentGear() == 2,
					FString::Printf(TEXT("恢复的 ChangeUp 待消费脉冲未生效（当前 %d）"), Vehicle->GetCurrentGear()));
				FCirrovaStateSnapshot SnapshotB;
				AddCheck(Vehicle->TrySaveStateSnapshot(SnapshotB), TEXT("T79 恢复后保存快照失败"));
				FCirrovaNetworkState TempStateB;
				TempStateB.Records = SnapshotB.Records;
				FCirrovaNetworkStateRecord PulseRecordB;
				const uint32 PulseHash = CirrovaNetworkStableKeyHash(TEXT("Runtime.Pulses"));
				const bool bFoundPulseB = CirrovaFindNetworkStateRecord(TempStateB, PulseHash, PulseRecordB);
				AddCheck(bFoundPulseB, TEXT("T79 恢复后快照缺少 Runtime.Pulses 记录"));
				AddCheck(bFoundPulseB
					&& PulseRecordB.Values[0] == 0.0f && PulseRecordB.Values[1] == 0.0f && PulseRecordB.Values[2] == 0.0f,
					TEXT("ClearAfterConsumed 脉冲消费后状态记录未清零"));
			}
			if (bRestoreConsumedChecked && Elapsed >= 2.5f)
			{
				AddMetric(TEXT("final_gear"), Vehicle->GetCurrentGear());
				AddCheck(Vehicle->GetCurrentGear() == 2,
					FString::Printf(TEXT("已消费的脉冲在后续子步重复生效（当前 %d）"), Vehicle->GetCurrentGear()));
				Complete(TEXT("多子步脉冲仅首步消费/空挡复位/状态记录恢复 ClearAfterConsumed 通过"));
			}
		}

	private:
		void RestoreSubstepping()
		{
			if (!bAppliedSubstepping) { return; }
			bAppliedSubstepping = false;
			if (UPhysicsSettings* Settings = UPhysicsSettings::Get())
			{
				Settings->bSubstepping = bOriginalSubstepping;
				Settings->MaxSubstepDeltaTime = OriginalMaxSubstepDeltaTime;
				Settings->MaxSubsteps = OriginalMaxSubsteps;
			}
		}

		bool bUpPulse = false;
		bool bDownPulse = false;
		bool bNeutralPulse = false;
		bool bNeutralChecked = false;
		bool bNeutralUpChecked = false;
		bool bRestoreConsumedChecked = false;
		bool bObservedSolverDt = false;
		bool bOriginalSubstepping = false;
		bool bAppliedSubstepping = false;
		float OriginalMaxSubstepDeltaTime = 1.0f / 60.0f;
		int32 OriginalMaxSubsteps = 6;
		FCirrovaStateSnapshot SnapshotA;
	};

#pragma endregion
}

namespace CirrovaTest
{
	TUniquePtr<FCirrovaTestScenario> CreateExtended2Scenario(const FString& Name)
	{
		if (Name == TEXT("T62")) { return MakeUnique<FT62LifecycleScenario>(); }
		if (Name == TEXT("T72")) { return MakeUnique<FT72SoundScenario>(); }
		if (Name == TEXT("T73")) { return MakeUnique<FT73TelemetryScenario>(); }
		if (Name == TEXT("T77")) { return MakeUnique<FT77DiagnosticsScenario>(); }
		if (Name == TEXT("T79")) { return MakeUnique<FT79PulseScenario>(); }
		return nullptr;
	}
}
