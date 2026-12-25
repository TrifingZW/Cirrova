#include "CirrovaTestScenarios.h"

#include "CirrovaLog.h"

#pragma region Scenario Base

FCirrovaTestScenario::FCirrovaTestScenario(FString InName, const float InTimeoutSeconds)
	: TimeoutSeconds(InTimeoutSeconds)
{
	Result.Name = MoveTemp(InName);
}

void FCirrovaTestScenario::Start(FCirrovaTestHarness& InHarness)
{
	if (bStarted) { return; }
	bStarted = true;
	OnBegin(InHarness);
}

void FCirrovaTestScenario::Tick(FCirrovaTestHarness& InHarness, const float DeltaTime)
{
	if (bFinished) { return; }
	Elapsed += DeltaTime;
	OnTick(InHarness, DeltaTime);
}

void FCirrovaTestScenario::Abort(const FString& Reason)
{
	if (bFinished) { return; }
	AddFailure(Reason);
	Result.Summary = TEXT("场景中止");
	Result.bPassed = false;
	Result.Duration = Elapsed;
	bFinished = true;
}

void FCirrovaTestScenario::Pass(const FString& Summary)
{
	Result.Summary = Summary;
	Result.bPassed = true;
	Result.Duration = Elapsed;
	bFinished = true;
}

void FCirrovaTestScenario::Fail(const FString& Reason)
{
	if (!Reason.IsEmpty()) { AddFailure(Reason); }
	Result.Summary = TEXT("存在失败项");
	Result.bPassed = false;
	Result.Duration = Elapsed;
	bFinished = true;
}

void FCirrovaTestScenario::AddFailure(const FString& Reason)
{
	Result.Failures.Add(Reason);
	UE_LOG(LogCirrova, Warning, TEXT("Cirrova 测试：%s 失败项：%s"), *Result.Name, *Reason);
}

void FCirrovaTestScenario::AddCheck(const bool bCondition, const FString& FailureReason)
{
	if (!bCondition) { AddFailure(FailureReason); }
}

void FCirrovaTestScenario::AddMetric(const FString& Name, const double Value)
{
	Result.Metrics.Add({Name, Value});
}

void FCirrovaTestScenario::Complete(const FString& PassSummary)
{
	if (Result.Failures.IsEmpty()) { Pass(PassSummary); }
	else { Fail(TEXT("")); }
}

#pragma endregion

#pragma region Factory

void CirrovaTest::GetScenarioNames(TArray<FString>& OutNames)
{
	OutNames = {
		TEXT("T0"),
		TEXT("T1"),
		TEXT("T2"),
		TEXT("T3"),
		TEXT("T4"),
		TEXT("T5"),
		TEXT("T6"),
		TEXT("T7"),
		TEXT("T8"),
		TEXT("T9"),
		TEXT("T10"),
		TEXT("T11"),
		TEXT("T12"),
		TEXT("T13"),
		TEXT("T14"),
		TEXT("T15"),
		TEXT("T16"),
		TEXT("T17"),
		TEXT("T18"),
		TEXT("T19"),
		TEXT("T20"),
		TEXT("T21"),
		TEXT("T22"),
		TEXT("T23"),
		TEXT("T24"),
		TEXT("T25"),
		TEXT("T26"),
		TEXT("T27"),
		TEXT("T28"),
		TEXT("T29"),
		TEXT("T30"),
		TEXT("T31"),
		TEXT("T32"),
		TEXT("T33"),
		TEXT("T34"),
		TEXT("T35"),
		TEXT("T36")
	};
}

bool CirrovaTest::IsKnownScenario(const FString& Name)
{
	TArray<FString> Names;
	GetScenarioNames(Names);
	return Names.Contains(Name);
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateScenario(const FString& Name)
{
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateStaticScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateSlopeScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateDrivetrainScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateSuspensionScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateBrakingScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateFallbackScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateDrivingScenario(Name)) { return Scenario; }
	if (Name == TEXT("T28")) { return CreateModuleEditScenario(); }
	if (Name == TEXT("T29")) { return CreateModuleGraphScenario(); }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateDistributedScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateAbi7Scenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateModuleSchemaScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreatePropellerScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateControlGraphScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateControlGraph2Scenario(Name)) { return Scenario; }
	return CreateModuleScenario(Name);
}

#pragma endregion
