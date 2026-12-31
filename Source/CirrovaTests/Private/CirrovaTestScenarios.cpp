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
	if (bFinished) { return; }
	Result.Summary = Summary;
	Result.bPassed = true;
	Result.Duration = Elapsed;
	bFinished = true;
}

void FCirrovaTestScenario::Fail(const FString& Reason)
{
	if (bFinished) { return; }
	if (!Reason.IsEmpty()) { AddFailure(Reason); }
	Result.Summary = TEXT("存在失败项");
	Result.bPassed = false;
	Result.Duration = Elapsed;
	bFinished = true;
}

void FCirrovaTestScenario::AddFailure(const FString& Reason)
{
	if (bFinished) { return; }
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
	if (bFinished) { return; }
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
		TEXT("T27"),
		TEXT("T28"),
		TEXT("T29"),
		TEXT("T30"),
		TEXT("T31"),
		TEXT("T33"),
		TEXT("T34"),

		TEXT("T40"),
		TEXT("T41"),
		TEXT("T42"),
		TEXT("T43"),
		TEXT("T44"),
		TEXT("T45"),
		TEXT("T46"),
		TEXT("T47"),
		TEXT("T48"),
		TEXT("T49"),
		TEXT("T50"),
		TEXT("T51"),
		TEXT("T52"),
		TEXT("T53"),
		TEXT("T54"),
		TEXT("T55"),
		TEXT("T56"),
		TEXT("T57"),
		TEXT("T58"),
		TEXT("T59"),
		TEXT("T60"),
		TEXT("T61"),
		TEXT("T62"),
		TEXT("T63"),
		TEXT("T64"),
		TEXT("T65"),
		TEXT("T66"),
		TEXT("T67"),
		TEXT("T68"),
		TEXT("T69"),
		TEXT("T70"),
		TEXT("T71"),
		TEXT("T72"),
		TEXT("T73"),
		TEXT("T74"),
		TEXT("T75"),
		TEXT("T76"),
		TEXT("T77"),
		TEXT("T78"),
		TEXT("T79"),
		TEXT("T80"),
		TEXT("T81"),
		TEXT("T82"),
		TEXT("T83"),
		TEXT("T84"),
		TEXT("T85"),
		TEXT("T86"),
		TEXT("T87"),
		TEXT("T88"),
		TEXT("T89"),
		TEXT("T90"),
		TEXT("T91"),
		TEXT("T92"),
		TEXT("T93"),
		TEXT("T94"),
		TEXT("T95"),
		TEXT("T96"),
		TEXT("T97"),
		TEXT("T98"),
		TEXT("T99"),
		TEXT("T100"),
		TEXT("T101"),
		TEXT("T102"),
		TEXT("T103"),
		TEXT("T104"),
		TEXT("T105"),
		TEXT("T106"),
		TEXT("T107"),
		TEXT("T108"),
		TEXT("T109"),
		TEXT("T110"),
		TEXT("T111"),
		TEXT("T112"),
		TEXT("T113"),
		TEXT("T117"),
		TEXT("T118"),
		TEXT("T119"),
		TEXT("T120"),
		TEXT("T121"),
		TEXT("T122"),
		TEXT("T123"),
		TEXT("T124"),
		TEXT("T125"),
		TEXT("T126"),
		TEXT("T127"),
		TEXT("T128"),
		TEXT("T129"),
		TEXT("T130"),
		TEXT("T131"),
		TEXT("T132"),
		TEXT("T133"),
		TEXT("T134"),
		TEXT("T135"),
		TEXT("T136"),
		TEXT("T137"),
		TEXT("T138"),
		TEXT("T139"),
		TEXT("T140"),
		TEXT("T141"),
		TEXT("T143"),
		TEXT("T144"),
		TEXT("T145"),
		TEXT("T146"),
		TEXT("T147"),
		TEXT("T148"),
		TEXT("T149"),
		TEXT("T151"),

		TEXT("T153"),
		TEXT("T154"),
		TEXT("T155"),
		TEXT("T156"),
		TEXT("T157"),
		TEXT("T158"),
		TEXT("T159"),
		TEXT("T160"),
		TEXT("T161"),
		TEXT("T162"),
		TEXT("T163"),
		TEXT("T164"),
		TEXT("T165"),
		TEXT("T166"),

		TEXT("T115"),
		TEXT("T116"),
		TEXT("CORE")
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
	if (Name == TEXT("CORE")) { return CreateCoreSelfTestScenario(); }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateDefinitionScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateDefinitionSharingScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateDefinitionGraphScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreatePresentationScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreatePresentationSharingScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateBehaviorScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreatePumpResourceScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateAuthoringScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateRuntimeSemanticsScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreatePerformanceScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateRuntimeStatsScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateTankStateScenario(Name)) { return Scenario; }
	if (Name == TEXT("T115") || Name == TEXT("T116")) { return CreateRoleScenario(Name); }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateTopologyScenario(Name)) { return Scenario; }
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
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateModuleSchemaScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreatePropellerScenario(Name)) { return Scenario; }

	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateExtendedScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateModulesExtendedScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateExtended2Scenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateNetworkScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateNetworkRuntimeScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateClusterScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateRaycastCacheScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateTrackerScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateJoltScenarioPart1(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateJoltScenarioPart2(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateModuleDefinitionScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreatePhase4Scenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreatePresentationHandlerScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateRuntimeModuleRefreshScenario(Name)) { return Scenario; }
	if (TUniquePtr<FCirrovaTestScenario> Scenario = CreateBlueprintBehaviorScenario(Name)) { return Scenario; }

	return CreateModuleScenario(Name);
}

#pragma endregion
