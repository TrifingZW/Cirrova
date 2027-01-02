#include "CirrovaTestWorldSubsystem.h"

#include "CirrovaLog.h"
#include "CirrovaTestScenarios.h"
#include "Engine/Engine.h"
#include "HAL/PlatformMisc.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"

namespace
{
	// 基线载具的销毁与调度器注销跨帧生效，连续多帧计数为 0 才视为稳定。
	constexpr int32 BaselinePurgeStableFrames = 2;
	constexpr float BaselinePurgeTimeoutSeconds = 5.0f;
}

bool UCirrovaTestWorldSubsystem::ShouldCreateSubsystem(UObject* Outer) const
{
	if (!Super::ShouldCreateSubsystem(Outer)) { return false; }

	FString Spec;
	// 场景列表以逗号分隔，解析时禁用分隔符截断，与 ParseCommandLine 保持一致。
	if (!FParse::Value(FCommandLine::Get(), TEXT("CirrovaTest="), Spec, false)) { return false; }
	Spec.TrimStartAndEndInline();
	return !Spec.IsEmpty();
}

bool UCirrovaTestWorldSubsystem::DoesSupportWorldType(const EWorldType::Type WorldType) const
{
	return WorldType == EWorldType::Game || WorldType == EWorldType::PIE;
}

void UCirrovaTestWorldSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	ParseCommandLine();
}

void UCirrovaTestWorldSubsystem::OnWorldBeginPlay(UWorld& InWorld)
{
	Super::OnWorldBeginPlay(InWorld);

	if (!bEnabled || ScenarioQueue.IsEmpty()) { return; }

	// 测试固定 60 Hz 逻辑步：避免帧毛刺改变物理步长，导致采样相位/瞬态断言抖动。
	if (GEngine && !bAppliedFixedFrameRate)
	{
		bSavedUseFixedFrameRate = GEngine->bUseFixedFrameRate != 0;
		SavedFixedFrameRate = GEngine->FixedFrameRate;
		GEngine->bUseFixedFrameRate = true;
		GEngine->FixedFrameRate = 60.0f;
		bAppliedFixedFrameRate = true;
	}

	Harness = MakeUnique<FCirrovaTestHarness>(&InWorld, OutputDir);
	UE_LOG(
		LogCirrova,
		Display,
		TEXT("Cirrova 测试：开始自动化测试，共 %d 个场景，输出 %s。"),
		ScenarioQueue.Num(),
		*OutputDir
	);

	// 关卡预置载具随地图加载即注册进调度器，会污染所有场景的全局计数基线；
	// 先移除并等待其完成注销，再启动首个场景。
	const int32 RemovedBaselineVehicles = Harness->DestroyBaselineVehicles();
	if (RemovedBaselineVehicles > 0)
	{
		UE_LOG(
			LogCirrova,
			Display,
			TEXT("Cirrova 测试：已移除 %d 辆关卡基线载具，等待调度器清零。"),
			RemovedBaselineVehicles
		);
	}
	bWaitingForBaselinePurge = true;
	BaselinePurgeZeroFrames = 0;
	BaselinePurgeElapsed = 0.0f;
}

void UCirrovaTestWorldSubsystem::Deinitialize()
{
	if (bAppliedFixedFrameRate && GEngine)
	{
		GEngine->bUseFixedFrameRate = bSavedUseFixedFrameRate;
		GEngine->FixedFrameRate = SavedFixedFrameRate;
		bAppliedFixedFrameRate = false;
	}
	// 先销毁夹具生成的 Actor（此时活动场景仍存活，可安全响应销毁期间广播的委托），再释放场景与夹具。
	if (Harness) { Harness->DestroySpawned(); }
	ActiveScenario.Reset();
	Harness.Reset();
	Super::Deinitialize();
}

void UCirrovaTestWorldSubsystem::Tick(const float DeltaTime)
{
	if (!Harness || bFinishedAll) { return; }

	TotalElapsed += DeltaTime;
	if (TotalElapsed > MaxTotalSeconds)
	{
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 测试：总执行时间超过 %.0f s，终止。"), MaxTotalSeconds);
		if (ActiveScenario)
		{
			ActiveScenario->Abort(TEXT("总执行时间超出上限"));
			FinishActiveScenario();
		}
		FinishAll();
		return;
	}

	if (bWaitingForBaselinePurge)
	{
		AdvanceBaselinePurge(DeltaTime);
		return;
	}

	Harness->Tick(DeltaTime);

	if (ActiveScenario)
	{
		if (ActiveScenario->GetElapsed() > ActiveScenario->GetTimeoutSeconds())
		{
			ActiveScenario->Abort(FString::Printf(
				TEXT("场景执行超过 %.1f s"),
				ActiveScenario->GetTimeoutSeconds()
			));
		}
		else
		{
			ActiveScenario->Tick(*Harness, DeltaTime);
		}

		if (ActiveScenario->IsFinished()) { FinishActiveScenario(); }
		return;
	}

	if (CooldownRemaining > 0.0f)
	{
		CooldownRemaining -= DeltaTime;
		if (CooldownRemaining <= 0.0f) { StartNextScenario(); }
	}
}

TStatId UCirrovaTestWorldSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UCirrovaTestWorldSubsystem, STATGROUP_Tickables);
}

bool UCirrovaTestWorldSubsystem::IsTickable() const
{
	return bEnabled && !bFinishedAll;
}

void UCirrovaTestWorldSubsystem::ParseCommandLine()
{
	// 场景列表本身以逗号分隔，解析时禁用分隔符截断。
	if (!FParse::Value(FCommandLine::Get(), TEXT("CirrovaTest="), ScenarioSpec, false))
	{
		bEnabled = false;
		return;
	}

	ScenarioSpec.TrimStartAndEndInline();
	if (ScenarioSpec.IsEmpty())
	{
		bEnabled = false;
		return;
	}

	FParse::Value(FCommandLine::Get(), TEXT("CirrovaTestOut="), OutputDir, false);
	OutputDir.TrimStartAndEndInline();
	if (OutputDir.IsEmpty())
	{
		OutputDir = FPaths::Combine(
			FPaths::ProjectSavedDir(),
			TEXT("CirrovaTests"),
			FDateTime::Now().ToString(TEXT("%Y%m%d-%H%M%S"))
		);
	}

	int32 ExitOnFinish = 1;
	FParse::Value(FCommandLine::Get(), TEXT("CirrovaTestExit="), ExitOnFinish);
	bQuitWhenDone = ExitOnFinish != 0;

	float MaxSeconds = 0.0f;
	if (FParse::Value(FCommandLine::Get(), TEXT("CirrovaTestMaxSeconds="), MaxSeconds)
		&& FMath::IsFinite(MaxSeconds) && MaxSeconds > 0.0f)
	{
		MaxTotalSeconds = MaxSeconds;
	}

	TArray<FString> Tokens;
	ScenarioSpec.ParseIntoArray(Tokens, TEXT(","), true);
	for (FString Token : Tokens)
	{
		Token.TrimStartAndEndInline();
		if (Token.IsEmpty()) { continue; }
		Token.ToUpperInline();
		if (Token == TEXT("ALL") || Token == TEXT("*"))
		{
			ScenarioQueue.Reset();
			CirrovaTest::GetScenarioNames(ScenarioQueue);
			break;
		}
		if (!CirrovaTest::IsKnownScenario(Token))
		{
			UE_LOG(LogCirrova, Warning, TEXT("Cirrova 测试：忽略未知场景 %s。"), *Token);
			continue;
		}
		ScenarioQueue.AddUnique(Token);
	}

	if (ScenarioQueue.IsEmpty())
	{
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 测试：没有有效场景，测试停用。"));
		bEnabled = false;
		return;
	}

	bEnabled = true;
}

void UCirrovaTestWorldSubsystem::AdvanceBaselinePurge(const float DeltaTime)
{
	BaselinePurgeElapsed += DeltaTime;

	const bool bBaselineCleared = Harness->GetRegisteredVehicleCount() == 0
		&& Harness->GetActiveWheelConstraintCount() == 0;
	BaselinePurgeZeroFrames = bBaselineCleared ? BaselinePurgeZeroFrames + 1 : 0;

	if (BaselinePurgeZeroFrames >= BaselinePurgeStableFrames)
	{
		bWaitingForBaselinePurge = false;
		UE_LOG(
			LogCirrova,
			Display,
			TEXT("Cirrova 测试：世界基线已清零（等待 %.2f s），开始执行场景。"),
			BaselinePurgeElapsed
		);
		StartNextScenario();
		return;
	}

	if (BaselinePurgeElapsed >= BaselinePurgeTimeoutSeconds)
	{
		bWaitingForBaselinePurge = false;
		UE_LOG(
			LogCirrova,
			Error,
			TEXT("Cirrova 测试：等待世界基线清零超时（%.1f s，载具 %d，轮胎约束 %d），放弃等待。"),
			BaselinePurgeTimeoutSeconds,
			Harness->GetRegisteredVehicleCount(),
			Harness->GetActiveWheelConstraintCount()
		);
		StartNextScenario();
	}
}

void UCirrovaTestWorldSubsystem::StartNextScenario()
{
	if (!Harness || NextScenarioIndex >= ScenarioQueue.Num())
	{
		FinishAll();
		return;
	}

	const FString Name = ScenarioQueue[NextScenarioIndex++];
	ActiveScenario = CirrovaTest::CreateScenario(Name);
	if (!ActiveScenario)
	{
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 测试：场景 %s 创建失败。"), *Name);
		FCirrovaTestScenarioResult Failed;
		Failed.Name = Name;
		Failed.bPassed = false;
		Failed.Summary = TEXT("场景创建失败");
		Failed.Failures.Add(TEXT("未知或未注册的场景"));
		Results.Add(MoveTemp(Failed));
		CooldownRemaining = 0.1f;
		return;
	}

	Harness->BeginCase(Name);
	UE_LOG(LogCirrova, Display, TEXT("Cirrova 测试：开始 %s。"), *Name);
	ActiveScenario->Start(*Harness);
}

void UCirrovaTestWorldSubsystem::FinishActiveScenario()
{
	if (!ActiveScenario || !Harness) { return; }

	const FCirrovaTestScenarioResult Result = ActiveScenario->GetResult();
	Results.Add(Result);
	Harness->EndCase();
	Harness->DestroySpawned();

	UE_LOG(
		LogCirrova,
		Display,
		TEXT("Cirrova 测试：%s %s（%.2f s）%s"),
		*Result.Name,
		Result.bPassed ? TEXT("PASS") : TEXT("FAIL"),
		Result.Duration,
		*Result.Summary
	);
	for (const FString& Failure : Result.Failures)
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 测试：%s - %s"), *Result.Name, *Failure);
	}

	ActiveScenario.Reset();
	CooldownRemaining = 0.25f;

	if (NextScenarioIndex >= ScenarioQueue.Num()) { FinishAll(); }
}

void UCirrovaTestWorldSubsystem::FinishAll()
{
	if (bFinishedAll || !Harness) { return; }
	bFinishedAll = true;

	Harness->EndCase();
	Harness->DestroySpawned();
	bool bAllPassed = Results.Num() == ScenarioQueue.Num();
	for (const FCirrovaTestScenarioResult& Result : Results) { bAllPassed &= Result.bPassed; }

	int32 Passed = 0;
	for (const FCirrovaTestScenarioResult& Result : Results) { Passed += Result.bPassed ? 1 : 0; }

	Harness->WriteReport(Results, bAllPassed);
	UE_LOG(
		LogCirrova,
		Display,
		TEXT("Cirrova 测试：全部完成，通过 %d/%d，总判定 %s。"),
		Passed,
		Results.Num(),
		bAllPassed ? TEXT("PASS") : TEXT("FAIL")
	);

	RequestExitIfConfigured(bAllPassed);
}

void UCirrovaTestWorldSubsystem::RequestExitIfConfigured(const bool bAllPassed) const
{
	if (!bQuitWhenDone) { return; }

	if (GLog) { GLog->Flush(); }
	FPlatformMisc::RequestExitWithStatus(false, bAllPassed ? 0 : 1);
}
