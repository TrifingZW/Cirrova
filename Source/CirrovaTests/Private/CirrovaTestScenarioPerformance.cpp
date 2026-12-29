#include "CirrovaTestScenarios.h"

#include "CirrovaDiagnostics.h"
#include "CirrovaObservation.h"
#include "CirrovaPresentationBinding.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaTestGameplayBehaviors.h"
#include "CirrovaTestPresentationTargets.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleTelemetry.h"
#include "CirrovaVehicleTopology.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SceneComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/PlatformMemory.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
#pragma region Perf Scenario Common Helpers

	constexpr float PerfSettleSeconds = 0.45f;
	constexpr float PerfMeasureSeconds = 1.1f;
	constexpr int32 PerfExtraObservationCount = 6;
	constexpr int32 PerfBehaviorCount = 6;
	constexpr int32 PerfBehaviorStableIdBase = 2000;

	constexpr int32 HotBehaviorCount = 3;
	constexpr int32 HotBehaviorStableIdBase = 2100;
	constexpr int32 HotPresentationToggleRounds = 8;
	constexpr int32 HotRebuildRounds = 5;
	constexpr int32 HotMemoryBaselineRound = 2;
	constexpr double HotMemoryDeltaLimitMB = 32.0;

	const FName PerfScopeType(TEXT("PerfScope"));
	const FName HotPathScopeType(TEXT("HotPathScope"));
	const FName HotPathSignalKey(TEXT("HotPath.Signal"));

	bool TopologyCountsEqual(
		const FCirrovaRoleTopologySnapshot& Left,
		const FCirrovaRoleTopologySnapshot& Right
	)
	{
		return Left.GraphEdgeCount == Right.GraphEdgeCount
			&& Left.GraphPortCount == Right.GraphPortCount
			&& Left.RotationalIslandCount == Right.RotationalIslandCount;
	}

	int32 CountDefinitionErrors(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
	{
		int32 Count = 0;
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Error) { ++Count; }
		}
		return Count;
	}

	bool HasPresentationError(const TArray<FCirrovaPresentationDiagnostic>& Diagnostics)
	{
		for (const FCirrovaPresentationDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { return true; }
		}
		return false;
	}

	double UsedPhysicalMB()
	{
		const FPlatformMemoryStats Stats = FPlatformMemory::GetStats();
		return static_cast<double>(Stats.UsedPhysical) / (1024.0 * 1024.0);
	}

	double PeakPhysicalMB()
	{
		const FPlatformMemoryStats Stats = FPlatformMemory::GetStats();
		return static_cast<double>(Stats.PeakUsedPhysical) / (1024.0 * 1024.0);
	}

	bool PlanHasObservationKey(const FCirrovaGtPlan& Plan, const FName Key)
	{
		for (const FCirrovaGtObservation& Observation : Plan.Observations)
		{
			if (Observation.StableKey == Key) { return true; }
		}
		return false;
	}

	bool IsNonNegativeFinite(const float Value)
	{
		return FMath::IsFinite(Value) && Value >= 0.0f;
	}

	const TCHAR* PerfVariantName(const int32 StageIndex)
	{
		switch (StageIndex)
		{
		case 0: return TEXT("legacy_no_asset");
		case 1: return TEXT("definition_bound");
		case 2: return TEXT("multi_observation");
		case 3: return TEXT("multi_behavior");
		case 4: return TEXT("presentation_on");
		case 5: return TEXT("presentation_off");
		default: return TEXT("unknown");
		}
	}

#pragma endregion

#pragma region T147 Five Configuration Cost Comparison

	class FT147PerfVariantsScenario final : public FCirrovaTestScenario
	{
	public:
		FT147PerfVariantsScenario() : FCirrovaTestScenario(TEXT("T147"), 45.0f) {}

	private:
		enum class EPhase
		{
			Warmup,
			Apply,
			WaitReady,
			Settle,
			Measure,
			Done
		};

		EPhase Phase = EPhase::Warmup;
		int32 StageIndex = 0;
		double PhaseStart = 0.0;
		double MeasureStart = 0.0;
		int32 SampleStartIndex = 0;
		double MemStartMB = 0.0;
		int64 RevisionBefore = 0;
		int64 StageBaseRevision = 0;
		uint64 StageBasePlanRevision = 0;
		uint64 StageBasePlanLayout = 0;
		FCirrovaRoleTopologySnapshot StageBaseTopology;
		int32 StageBaseInstances = 0;
		int32 StageBaseSubscriptions = 0;
		int32 LastPlanObservations = 0;

		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TStrongObjectPtr<UCirrovaTestPresentationTarget> PresentationTarget;
		USceneComponent* VisualTarget = nullptr;
		TStrongObjectPtr<UTestCounterBehavior> BehaviorTemplates[PerfBehaviorCount];
		TArray<FName> PerfBehaviorIds;
		TArray<FName> ExtraObservationKeys;
		TArray<FCirrovaPresentationBinding> PresentationBindings;

		void CaptureStageBase(UCirrovaVehicleComponent* Component)
		{
			if (!Component) { return; }
			StageBaseRevision = Component->GetConfirmedModuleRevision();
			StageBaseTopology = Component->GetRoleTopologySnapshot();
			StageBaseInstances = Component->GetGameplayBehaviorInstanceCount();
			StageBaseSubscriptions = Component->GetGameplaySubscriptionCount();
			FCirrovaGtPlan Plan;
			if (Component->GetAppliedGtPlan(Plan))
			{
				StageBasePlanRevision = Plan.Revision;
				StageBasePlanLayout = Plan.LayoutId;
			}
			else
			{
				StageBasePlanRevision = 0;
				StageBasePlanLayout = 0;
			}
		}

		int32 SumGameplayEvaluationCounts(UCirrovaVehicleComponent* Component) const
		{
			if (!Component) { return 0; }
			int32 Total = 0;
			for (int32 Index = 0; Index < PerfBehaviorIds.Num(); ++Index)
			{
				Total += Component->GetGameplayEvaluationCount(
					PerfScopeType,
					PerfBehaviorStableIdBase + Index,
					PerfBehaviorIds[Index]
				);
			}
			return Total;
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f),
				Setup
			);
			if (!Vehicle || !Vehicle->GetVehicleComponent() || !IsValid(Vehicle))
			{
				Fail(TEXT("T147 vehicle spawn failed"));
				return;
			}
			Vehicle->SetInputs(0.6f, 0.0f, 0.0f, 1);
			Harness.SetVehicleLabel(0, TEXT("m8_perf_variants"));
			UCirrovaVehicleComponent* Component = Vehicle->GetVehicleComponent();
			Component->SetPresentationEnabled(false);

			Definition.Reset(CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage(), 17));
			if (!Definition.IsValid())
			{
				Fail(TEXT("T147 default definition creation failed"));
				return;
			}

			UCirrovaTestPresentationTarget* RawTarget =
				CirrovaTestPresentation::AddCustomTarget(Vehicle, FName(TEXT("PerfTarget")));
			if (!IsValid(RawTarget))
			{
				Fail(TEXT("T147 presentation target creation failed"));
				return;
			}
			PresentationTarget.Reset(RawTarget);

			VisualTarget = CirrovaTestPresentation::AddVisualTarget(
				Vehicle,
				Vehicle->GetRootComponent(),
				FName(TEXT("PerfVisualFL"))
			);
			if (!IsValid(VisualTarget))
			{
				Fail(TEXT("T147 presentation visual target creation failed"));
				return;
			}

			PresentationBindings.Reset();
			PresentationBindings.Add(CirrovaPresentation::MakeWheelTireBinding(
				FName(TEXT("FrontLeft")),
				VisualTarget,
				FName(TEXT("Perf.FrontLeft.Tire"))
			));
			PresentationBindings.Add(CirrovaPresentation::MakeCustomBinding(
				FName(TEXT("Perf.EngineRPM")),
				ECirrovaPresentationSource::EngineRPM,
				NAME_None,
				RawTarget
			));

			PerfBehaviorIds.Reset();
			for (int32 Index = 0; Index < PerfBehaviorCount; ++Index)
			{
				UTestCounterBehavior* RawBehavior = NewObject<UTestCounterBehavior>(Vehicle);
				RawBehavior->BehaviorId = FName(*FString::Printf(TEXT("Perf.Counter.%d"), Index));
				RawBehavior->TargetModuleType = PerfScopeType;
				RawBehavior->TargetModuleStableId = PerfBehaviorStableIdBase + Index;
				RawBehavior->bRequiresPhysicsModule = false;
				RawBehavior->Order = 10 + Index;
				RawBehavior->ObservationKey = FName(TEXT("Perf.Pending"));
				RawBehavior->bScheduleDuringResolve = false;
				RawBehavior->bScheduleOnActivate = false;
				RawBehavior->ConfigTag = TEXT("m8perf");
				BehaviorTemplates[Index].Reset(RawBehavior);
				PerfBehaviorIds.Add(RawBehavior->BehaviorId);
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Phase == EPhase::Done) { return; }
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component =
				IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;
			if (!Component)
			{
				Fail(TEXT("T147 lost vehicle component"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				FCirrovaGtPlan Plan;
				const bool bPlanOk = Component->GetAppliedGtPlan(Plan);
				const int64 Confirmed = Component->GetConfirmedModuleRevision();
				const bool bReady = Confirmed > 0
					&& bPlanOk
					&& Plan.Revision == static_cast<uint64>(Confirmed)
					&& Harness.GetRegisteredVehicleCount() >= 1
					&& Latest != nullptr
					&& Latest->Time == Now
					&& Latest->IsFinite();
				if (!bReady)
				{
					if (Elapsed > 5.0f) { Fail(TEXT("T147 initial vehicle/revision not ready")); }
					return;
				}
				CaptureStageBase(Component);
				StageIndex = 0;
				Phase = EPhase::Settle;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::Apply)
			{
				CaptureStageBase(Component);
				PhaseStart = Elapsed;

				if (StageIndex == 1)
				{
					if (!Definition.IsValid())
					{
						Fail(TEXT("T147 definition asset missing"));
						return;
					}
					CirrovaTestDefinition::SetDefaultMountBindings(*Component, true);
					TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
					const bool bApplied = Component->TryApplyVehicleDefinition(Definition.Get(), ApplyDiags);
					if (!bApplied)
					{
						Fail(FString::Printf(
							TEXT("T147 TryApplyVehicleDefinition failed (%d diagnostics)"),
							ApplyDiags.Num()
						));
						return;
					}
					AddCheck(CountDefinitionErrors(ApplyDiags) == 0,
						TEXT("T147 definition apply emitted Error diagnostics"));
					AddCheck(Component->HasActiveVehicleDefinition(),
						TEXT("T147 definition apply did not activate definition mode"));
					RevisionBefore = Component->GetConfirmedModuleRevision();
					Phase = EPhase::WaitReady;
					return;
				}

				if (StageIndex == 2)
				{
					FCirrovaVehicleTopologySpec Spec = Component->BuildStandardVehicleTopology();
					AddCheck(Spec.Nodes.Num() > 0 && Spec.Edges.Num() > 0 && Spec.Observations.Num() > 0,
						TEXT("T147 standard topology is incomplete"));
					FCirrovaObservationSpec BaseObservation;
					bool bFoundBase = false;
					for (const FCirrovaObservationSpec& Candidate : Spec.Observations)
					{
						if (Candidate.bPrimaryTachometer) { continue; }
						if (Candidate.Kind != CirrovaTopology::EObservationKind::RotationalOmega) { continue; }
						if (!bFoundBase)
						{
							BaseObservation = Candidate;
							bFoundBase = true;
						}
						if (Candidate.StableKey.ToString().Contains(TEXT("Wheel.")))
						{
							BaseObservation = Candidate;
							break;
						}
					}
					if (!bFoundBase)
					{
						for (const FCirrovaObservationSpec& Candidate : Spec.Observations)
						{
							if (Candidate.bPrimaryTachometer) { continue; }
							BaseObservation = Candidate;
							bFoundBase = true;
							break;
						}
					}
					if (!bFoundBase && Spec.Observations.Num() > 0)
					{
						BaseObservation = Spec.Observations[0];
						bFoundBase = true;
					}
					if (!bFoundBase)
					{
						Fail(TEXT("T147 standard topology has no observation to clone"));
						return;
					}
					const int32 BaseEdges = Spec.Edges.Num();
					ExtraObservationKeys.Reset();
					for (int32 Index = 0; Index < PerfExtraObservationCount; ++Index)
					{
						FCirrovaObservationSpec Extra = BaseObservation;
						Extra.StableKey = FName(*FString::Printf(TEXT("Perf.Obs.%d"), Index));
						Extra.bPrimaryTachometer = false;
						Extra.bContinuous = true;
						Spec.Observations.Add(Extra);
						ExtraObservationKeys.Add(Extra.StableKey);
					}
					AddCheck(Spec.Edges.Num() == BaseEdges,
						TEXT("T147 adding observations changed spec edge count"));
					FString Error;
					if (!Component->TrySetVehicleTopology(Spec, Error))
					{
						Fail(TEXT("T147 TrySetVehicleTopology failed: ") + Error);
						return;
					}
					if (!Component->TryRebuildTopology(Error))
					{
						Fail(TEXT("T147 TryRebuildTopology failed: ") + Error);
						return;
					}
					RevisionBefore = Component->GetConfirmedModuleRevision();
					Phase = EPhase::WaitReady;
					return;
				}

				if (StageIndex == 3)
				{
					FName ObservationKey = ExtraObservationKeys.Num() > 0 ? ExtraObservationKeys[0] : NAME_None;
					if (ObservationKey.IsNone())
					{
						FCirrovaGtPlan Plan;
						if (Component->GetAppliedGtPlan(Plan) && Plan.Observations.Num() > 0)
						{
							ObservationKey = Plan.Observations[0].StableKey;
						}
					}
					if (ObservationKey.IsNone())
					{
						Fail(TEXT("T147 behavior stage has no observation key available"));
						return;
					}
					TArray<UCirrovaGameplayBehavior*> RawTemplates;
					RawTemplates.Reserve(PerfBehaviorCount);
					for (int32 Index = 0; Index < PerfBehaviorCount; ++Index)
					{
						if (!BehaviorTemplates[Index].IsValid())
						{
							Fail(TEXT("T147 behavior template missing"));
							return;
						}
						BehaviorTemplates[Index]->ObservationKey = ObservationKey;
						RawTemplates.Add(BehaviorTemplates[Index].Get());
					}
					Component->SetGameplayBehaviorTemplates(RawTemplates);
					RevisionBefore = Component->GetConfirmedModuleRevision();
					Phase = EPhase::WaitReady;
					return;
				}

				if (StageIndex == 4)
				{
					Component->SetPresentationBindings(PresentationBindings);
					Component->SetPresentationEnabled(true);
					AddCheck(Component->GetPresentationBindingCount() == PresentationBindings.Num(),
						TEXT("T147 presentation binding count mismatch after SetPresentationBindings"));
					AddCheck(!HasPresentationError(Component->GetPresentationDiagnostics()),
						TEXT("T147 presentation bindings emitted Error diagnostics"));
					AddCheck(Component->IsPresentationEnabled(),
						TEXT("T147 presentation did not enable"));
					RevisionBefore = Component->GetConfirmedModuleRevision();
					Phase = EPhase::Settle;
					PhaseStart = Elapsed;
					return;
				}

				if (StageIndex == 5)
				{
					Component->SetPresentationEnabled(false);
					AddCheck(!Component->IsPresentationEnabled(),
						TEXT("T147 presentation did not disable"));
					RevisionBefore = Component->GetConfirmedModuleRevision();
					Phase = EPhase::Settle;
					PhaseStart = Elapsed;
					return;
				}

				Fail(TEXT("T147 invalid stage index in Apply"));
				return;
			}

			if (Phase == EPhase::WaitReady)
			{
				bool bReady = false;
				if (StageIndex == 1 || StageIndex == 2)
				{
					const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
					FCirrovaGtPlan Plan;
					const bool bPlanOk = Component->GetAppliedGtPlan(Plan);
					const int64 Confirmed = Component->GetConfirmedModuleRevision();
					bReady = Confirmed > 0
						&& Confirmed > RevisionBefore
						&& bPlanOk
						&& Plan.Revision == static_cast<uint64>(Confirmed)
						&& Harness.GetRegisteredVehicleCount() >= 1
						&& Latest != nullptr
						&& Latest->Time == Now
						&& Latest->IsFinite();
				}
				else if (StageIndex == 3)
				{
					bReady = Component->GetGameplayBehaviorInstanceCount() == PerfBehaviorCount
						&& Component->GetGameplaySubscriptionCount() == PerfBehaviorCount
						&& Component->GetGameplayTimerCount() == 0;
				}
				else
				{
					bReady = true;
				}

				if (!bReady)
				{
					const double Timeout = StageIndex == 3 ? 4.0 : 6.0;
					if (Elapsed - PhaseStart > Timeout)
					{
						Fail(FString::Printf(
							TEXT("T147 stage %s not ready within %.1fs"),
							PerfVariantName(StageIndex),
							Timeout
						));
					}
					return;
				}
				Phase = EPhase::Settle;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::Settle)
			{
				if (Elapsed - PhaseStart < PerfSettleSeconds) { return; }
				SampleStartIndex = Harness.GetPhysicsStepMs().Num();
				MemStartMB = UsedPhysicalMB();
				MeasureStart = Elapsed;
				Phase = EPhase::Measure;
				return;
			}

			if (Phase == EPhase::Measure)
			{
				if (Elapsed - MeasureStart < PerfMeasureSeconds) { return; }
				EvaluateStageAndAdvance(Harness, Component);
			}
		}

		void EvaluateStageAndAdvance(FCirrovaTestHarness& Harness, UCirrovaVehicleComponent* Component)
		{
			const double Now = Harness.GetTime();
			UWorld* World = Harness.GetWorld();
			const TCHAR* Variant = PerfVariantName(StageIndex);
			const FString Prefix = FString::Printf(TEXT("t147_%s_"), Variant);

			const TArray<float>& StepSamples = Harness.GetPhysicsStepMs();
			int32 SampleCount = 0;
			int32 NonFiniteSamples = 0;
			double SumStepMs = 0.0;
			double PeakStepMs = 0.0;
			double MinStepMs = 0.0;
			bool bHaveMinStep = false;
			for (int32 Index = SampleStartIndex; Index < StepSamples.Num(); ++Index)
			{
				const float Step = StepSamples[Index];
				++SampleCount;
				if (!FMath::IsFinite(Step))
				{
					++NonFiniteSamples;
					continue;
				}
				SumStepMs += Step;
				PeakStepMs = FMath::Max(PeakStepMs, static_cast<double>(Step));
				if (!bHaveMinStep || Step < MinStepMs)
				{
					MinStepMs = Step;
					bHaveMinStep = true;
				}
			}
			const double MeanStepMs = SampleCount > 0 ? SumStepMs / static_cast<double>(SampleCount) : 0.0;
			AddCheck(SampleCount > 0, FString::Printf(
				TEXT("T147 %s measurement window produced no physics step samples"),
				Variant
			));
			AddCheck(NonFiniteSamples == 0, FString::Printf(
				TEXT("T147 %s physics step samples contain %d non-finite values"),
				Variant,
				NonFiniteSamples
			));
			AddCheck(FMath::IsFinite(MeanStepMs) && MeanStepMs >= 0.0, FString::Printf(
				TEXT("T147 %s mean step time is invalid (%f)"),
				Variant,
				MeanStepMs
			));
			AddCheck(FMath::IsFinite(PeakStepMs) && PeakStepMs >= 0.0, FString::Printf(
				TEXT("T147 %s peak step time is invalid (%f)"),
				Variant,
				PeakStepMs
			));
			AddCheck(FMath::IsFinite(MinStepMs) && MinStepMs >= 0.0, FString::Printf(
				TEXT("T147 %s min step time is invalid (%f)"),
				Variant,
				MinStepMs
			));

			const float HarnessLastMs = Harness.GetLastStepMs();
			const float HarnessAverageMs = Harness.GetAverageStepMs();
			const float HarnessPeakMs = Harness.GetPeakStepMs();
			const float DiagLastMs = UCirrovaDiagnostics::GetLastPhysicsStepMs(World);
			const float DiagAverageMs = UCirrovaDiagnostics::GetAveragePhysicsStepMs(World);
			const float DiagPeakMs = UCirrovaDiagnostics::GetPeakPhysicsStepMs(World);
			const float PreMs = UCirrovaDiagnostics::GetLastPreSimulateMs(World);
			const float PostMs = UCirrovaDiagnostics::GetLastPostSolveMs(World);
			AddCheck(IsNonNegativeFinite(HarnessLastMs) && IsNonNegativeFinite(HarnessAverageMs)
				&& IsNonNegativeFinite(HarnessPeakMs),
				FString::Printf(TEXT("T147 %s harness step metrics are invalid"), Variant));
			AddCheck(IsNonNegativeFinite(DiagLastMs) && IsNonNegativeFinite(DiagAverageMs)
				&& IsNonNegativeFinite(DiagPeakMs) && IsNonNegativeFinite(PreMs)
				&& IsNonNegativeFinite(PostMs),
				FString::Printf(TEXT("T147 %s diagnostics stage times are invalid"), Variant));

			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
			AddCheck(Latest != nullptr && Latest->Time == Now && Latest->IsFinite(),
				FString::Printf(TEXT("T147 %s latest vehicle sample missing or non-finite"), Variant));
			const FCirrovaVehicleTelemetry Telemetry = Component->GetVehicleTelemetry();
			AddCheck(Telemetry.bValid
				&& FMath::IsFinite(Telemetry.SpeedKmh)
				&& FMath::IsFinite(Telemetry.EngineRPM)
				&& FMath::IsFinite(Telemetry.EngineTorque),
				FString::Printf(TEXT("T147 %s telemetry invalid or non-finite"), Variant));

			FCirrovaGtPlan Plan;
			const bool bPlanOk = Component->GetAppliedGtPlan(Plan);
			const int64 Confirmed = Component->GetConfirmedModuleRevision();
			AddCheck(bPlanOk && Plan.Revision == static_cast<uint64>(Confirmed),
				FString::Printf(TEXT("T147 %s applied GT plan missing or revision mismatch"), Variant));

			const FCirrovaRoleTopologySnapshot Topology = Component->GetRoleTopologySnapshot();
			const int32 RegisteredVehicles = Harness.GetRegisteredVehicleCount();
			const int32 InstanceCount = Component->GetGameplayBehaviorInstanceCount();
			const int32 SubscriptionCount = Component->GetGameplaySubscriptionCount();
			const int32 TimerCount = Component->GetGameplayTimerCount();
			const int32 PresentationBindingsCount = Component->GetPresentationBindingCount();
			const int32 PresentationEnabled = Component->IsPresentationEnabled() ? 1 : 0;
			const int32 StaleFrames = Component->GetStaleOutputFrameCount();
			const int32 EvaluationTotal = SumGameplayEvaluationCounts(Component);

			int32 ValidObservationSamples = 0;
			for (const FCirrovaGtObservation& Observation : Plan.Observations)
			{
				FCirrovaObservationSample Sample;
				if (Component->TryGetObservationSample(Observation.StableKey, Sample)
					&& Sample.bValid && FMath::IsFinite(Sample.Value))
				{
					++ValidObservationSamples;
				}
			}

			const double EndUsedMB = UsedPhysicalMB();
			const double PeakUsedMB = PeakPhysicalMB();
			const double MemDeltaMB = EndUsedMB - MemStartMB;

			AddMetric(Prefix + TEXT("samples"), SampleCount);
			AddMetric(Prefix + TEXT("mean_step_ms"), MeanStepMs);
			AddMetric(Prefix + TEXT("peak_step_ms"), PeakStepMs);
			AddMetric(Prefix + TEXT("min_step_ms"), MinStepMs);
			AddMetric(Prefix + TEXT("last_step_ms"), HarnessLastMs);
			AddMetric(Prefix + TEXT("harness_avg_step_ms"), HarnessAverageMs);
			AddMetric(Prefix + TEXT("harness_peak_step_ms"), HarnessPeakMs);
			AddMetric(Prefix + TEXT("diag_last_step_ms"), DiagLastMs);
			AddMetric(Prefix + TEXT("diag_avg_step_ms"), DiagAverageMs);
			AddMetric(Prefix + TEXT("diag_peak_step_ms"), DiagPeakMs);
			AddMetric(Prefix + TEXT("pre_ms"), PreMs);
			AddMetric(Prefix + TEXT("post_ms"), PostMs);
			AddMetric(Prefix + TEXT("revision"), static_cast<double>(Confirmed));
			AddMetric(Prefix + TEXT("plan_revision"), static_cast<double>(Plan.Revision));
			AddMetric(Prefix + TEXT("layout_id"), static_cast<double>(Plan.LayoutId));
			AddMetric(Prefix + TEXT("registered_vehicles"), RegisteredVehicles);
			AddMetric(Prefix + TEXT("stale_frames"), StaleFrames);
			AddMetric(Prefix + TEXT("plan_observations"), Plan.Observations.Num());
			AddMetric(Prefix + TEXT("observation_valid_samples"), ValidObservationSamples);
			AddMetric(Prefix + TEXT("plan_behaviors"), Plan.Behaviors.Num());
			AddMetric(Prefix + TEXT("plan_outputs"), Plan.Outputs.Num());
			AddMetric(Prefix + TEXT("presentation_entries"), Plan.Presentation.Num());
			AddMetric(Prefix + TEXT("behaviors"), InstanceCount);
			AddMetric(Prefix + TEXT("subscriptions"), SubscriptionCount);
			AddMetric(Prefix + TEXT("timers"), TimerCount);
			AddMetric(Prefix + TEXT("gameplay_evaluations"), EvaluationTotal);
			AddMetric(Prefix + TEXT("presentation_bindings"), PresentationBindingsCount);
			AddMetric(Prefix + TEXT("presentation_enabled"), PresentationEnabled);
			AddMetric(Prefix + TEXT("topology_edges"), Topology.GraphEdgeCount);
			AddMetric(Prefix + TEXT("topology_ports"), Topology.GraphPortCount);
			AddMetric(Prefix + TEXT("topology_islands"), Topology.RotationalIslandCount);
			AddMetric(Prefix + TEXT("memory_mb"), EndUsedMB);
			AddMetric(Prefix + TEXT("used_physical_mb"), EndUsedMB);
			AddMetric(Prefix + TEXT("peak_memory_mb"), PeakUsedMB);
			AddMetric(Prefix + TEXT("peak_used_physical_mb"), PeakUsedMB);
			AddMetric(Prefix + TEXT("mem_delta_mb"), MemDeltaMB);

			AddCheck(Topology.GraphEdgeCount > 0 && Topology.GraphPortCount > 0
				&& Topology.RotationalIslandCount > 0,
				FString::Printf(TEXT("T147 %s topology counts are not all positive"), Variant));
			AddCheck(FMath::IsFinite(MemDeltaMB), FString::Printf(
				TEXT("T147 %s memory delta is non-finite"), Variant));

			if (StageIndex == 0)
			{
				AddCheck(!Component->HasActiveVehicleDefinition(),
					TEXT("T147 legacy_no_asset unexpectedly has active definition"));
				AddCheck(InstanceCount == 0 && SubscriptionCount == 0,
					TEXT("T147 legacy_no_asset unexpectedly has gameplay behaviors"));
				AddCheck(Plan.Observations.Num() > 0,
					TEXT("T147 legacy_no_asset applied plan has no observations"));
				LastPlanObservations = Plan.Observations.Num();
			}
			else if (StageIndex == 1)
			{
				AddCheck(Component->HasActiveVehicleDefinition(),
					TEXT("T147 definition_bound did not activate definition"));
				AddCheck(CountDefinitionErrors(Component->GetDefinitionDiagnostics()) == 0,
					TEXT("T147 definition_bound stored definition diagnostics contain errors"));
				AddCheck(Confirmed > RevisionBefore,
					TEXT("T147 definition_bound did not advance confirmed revision"));
				AddCheck(Plan.Observations.Num() > 0,
					TEXT("T147 definition_bound applied plan has no observations"));
				LastPlanObservations = Plan.Observations.Num();
			}
			else if (StageIndex == 2)
			{
				AddCheck(Component->HasExplicitVehicleTopology(),
					TEXT("T147 multi_observation did not keep explicit topology"));
				int32 FoundExtraKeys = 0;
				int32 ValidExtraSamples = 0;
				for (const FName Key : ExtraObservationKeys)
				{
					if (PlanHasObservationKey(Plan, Key)) { ++FoundExtraKeys; }
					FCirrovaObservationSample Sample;
					if (Component->TryGetObservationSample(Key, Sample)
						&& Sample.bValid && FMath::IsFinite(Sample.Value))
					{
						++ValidExtraSamples;
					}
				}
				AddCheck(FoundExtraKeys == ExtraObservationKeys.Num(), FString::Printf(
					TEXT("T147 multi_observation plan only contains %d/%d extra observation keys"),
					FoundExtraKeys,
					ExtraObservationKeys.Num()
				));
				AddCheck(Plan.Observations.Num() >= LastPlanObservations + ExtraObservationKeys.Num(),
					TEXT("T147 multi_observation plan observation count did not grow by extra observations"));
				AddCheck(TopologyCountsEqual(StageBaseTopology, Topology),
					TEXT("T147 multi_observation adding observations changed topology counts"));
				AddCheck(Confirmed > StageBaseRevision,
					TEXT("T147 multi_observation topology rebuild did not advance revision"));
				AddCheck(ValidExtraSamples > 0,
					TEXT("T147 multi_observation produced no valid extra observation samples"));
				LastPlanObservations = Plan.Observations.Num();
			}
			else if (StageIndex == 3)
			{
				AddCheck(InstanceCount == PerfBehaviorCount && StageBaseInstances == 0, FString::Printf(
					TEXT("T147 multi_behavior instance count %d != %d"),
					InstanceCount,
					PerfBehaviorCount
				));
				AddCheck(SubscriptionCount == PerfBehaviorCount && StageBaseSubscriptions == 0, FString::Printf(
					TEXT("T147 multi_behavior subscription count %d != %d"),
					SubscriptionCount,
					PerfBehaviorCount
				));
				AddCheck(TimerCount == 0,
					TEXT("T147 multi_behavior pure GT behaviors created timers"));
				AddCheck(TopologyCountsEqual(StageBaseTopology, Topology),
					TEXT("T147 multi_behavior pure GT behaviors changed topology counts"));
				AddCheck(Plan.Behaviors.Num() == PerfBehaviorCount, FString::Printf(
					TEXT("T147 multi_behavior plan has %d behavior slots"),
					Plan.Behaviors.Num()
				));
				AddCheck(Confirmed == StageBaseRevision,
					TEXT("T147 multi_behavior templates changed physics revision"));
				for (int32 Index = 0; Index < PerfBehaviorCount; ++Index)
				{
					const UTestCounterBehavior* BehaviorTemplate = BehaviorTemplates[Index].Get();
					AddCheck(BehaviorTemplate != nullptr
						&& BehaviorTemplate->ResolveCount == 0
						&& BehaviorTemplate->ActivateCount == 0
						&& BehaviorTemplate->EvaluateCount == 0
						&& BehaviorTemplate->TimerCount == 0
						&& BehaviorTemplate->ReleaseCount == 0,
						TEXT("T147 multi_behavior template object was used as instance"));
				}
			}
			else if (StageIndex == 4)
			{
				AddCheck(Component->IsPresentationEnabled(),
					TEXT("T147 presentation_on is not enabled"));
				AddCheck(PresentationBindingsCount == PresentationBindings.Num(),
					TEXT("T147 presentation_on binding count mismatch"));
				AddCheck(!HasPresentationError(Component->GetPresentationDiagnostics()),
					TEXT("T147 presentation_on emitted presentation errors"));
				AddCheck(InstanceCount == PerfBehaviorCount
					&& SubscriptionCount == PerfBehaviorCount && TimerCount == 0,
					TEXT("T147 presentation_on changed behavior instances/subscriptions"));
				AddCheck(TopologyCountsEqual(StageBaseTopology, Topology),
					TEXT("T147 presentation_on changed topology counts"));
				AddCheck(Confirmed == StageBaseRevision,
					TEXT("T147 presentation_on changed physics revision"));
				AddCheck(Plan.Revision == StageBasePlanRevision && Plan.LayoutId == StageBasePlanLayout,
					TEXT("T147 presentation_on changed plan revision/layout"));
			}
			else if (StageIndex == 5)
			{
				AddCheck(!Component->IsPresentationEnabled(),
					TEXT("T147 presentation_off is still enabled"));
				AddCheck(PresentationBindingsCount == PresentationBindings.Num(),
					TEXT("T147 presentation_off lost presentation bindings"));
				AddCheck(!HasPresentationError(Component->GetPresentationDiagnostics()),
					TEXT("T147 presentation_off emitted presentation errors"));
				AddCheck(InstanceCount == PerfBehaviorCount
					&& SubscriptionCount == PerfBehaviorCount && TimerCount == 0,
					TEXT("T147 presentation_off changed behavior instances/subscriptions/timers"));
				AddCheck(TopologyCountsEqual(StageBaseTopology, Topology),
					TEXT("T147 presentation_off changed topology counts"));
				AddCheck(Confirmed == StageBaseRevision,
					TEXT("T147 presentation_off changed physics revision"));
				AddCheck(Plan.Revision == StageBasePlanRevision && Plan.LayoutId == StageBasePlanLayout,
					TEXT("T147 presentation_off changed plan revision/layout"));
			}

			if (StageIndex == 5)
			{
				Component->SetPresentationEnabled(false);
				Component->ClearGameplayBehaviorTemplates();
				Component->SetPresentationBindings({});
				Phase = EPhase::Done;
				Complete(TEXT(
					"T147 five-configuration perf comparison measured: "
					"legacy_no_asset, definition_bound, multi_observation, multi_behavior, "
					"presentation_on, presentation_off on the same world/vehicle/build/60Hz input; "
					"GT/PT stage times, memory, queue/revision/topology and output counts are recorded "
					"as t147_<variant>_* metrics (informational, not pass thresholds)."
				));
				return;
			}

			++StageIndex;
			Phase = EPhase::Apply;
			PhaseStart = Elapsed;
		}
	};

#pragma endregion

#pragma region T148 Hot Path Invariants

	class FT148HotPathInvariantsScenario final : public FCirrovaTestScenario
	{
	public:
		FT148HotPathInvariantsScenario() : FCirrovaTestScenario(TEXT("T148"), 35.0f) {}

	private:
		enum class EPhase
		{
			Warmup,
			NoSubscription,
			BehaviorActivate,
			SharedField,
			StableField,
			RepeatedRebuild,
			Done
		};

		enum class ERepeatStep
		{
			BeginRound,
			WaitCleared,
			WaitRestored
		};

		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		int32 TickCounter = 0;
		int64 BaselineRevision = 0;
		uint64 BaselinePlanRevision = 0;
		uint64 BaselinePlanLayout = 0;
		FCirrovaRoleTopologySnapshot BaselineTopology;
		int32 StableSubscriptionBaseline = 0;
		int32 EvalBaseline = 0;
		int32 SharedFrameStart = 0;
		int32 SharedQueryStart = 0;
		int32 SharedFrames = 0;
		int32 SharedQueriesDelta = 0;
		double QueryRatio = 0.0;
		bool bStableBaselineCaptured = false;
		int32 StableEntryTick = 0;
		int32 StableEvalDelta = 0;
		int64 RevisionBeforeToggle = 0;
		int64 RevisionAfterToggle = 0;
		uint64 LayoutBeforeToggle = 0;
		uint64 LayoutAfterToggle = 0;
		int32 RepeatRound = 0;
		ERepeatStep RepeatStep = ERepeatStep::BeginRound;
		bool bHaveMemoryBaseline = false;
		double MemoryBaselineMB = 0.0;
		double MemoryEndMB = 0.0;
		double MemoryDeltaMB = 0.0;

		TStrongObjectPtr<UTestObservationProvider> Provider;
		TStrongObjectPtr<UTestCounterBehavior> Templates[HotBehaviorCount];
		TStrongObjectPtr<UTestCounterBehavior> Instances[HotBehaviorCount];
		TArray<FName> HotBehaviorIds;
		TStrongObjectPtr<UCirrovaTestPresentationTarget> PresentationTarget;
		TArray<FCirrovaPresentationBinding> PresentationBindings;

		int32 SumHotEvaluationCounts(UCirrovaVehicleComponent* Component) const
		{
			if (!Component) { return 0; }
			int32 Total = 0;
			for (int32 Index = 0; Index < HotBehaviorIds.Num(); ++Index)
			{
				Total += Component->GetGameplayEvaluationCount(
					HotPathScopeType,
					HotBehaviorStableIdBase + Index,
					HotBehaviorIds[Index]
				);
			}
			return Total;
		}

		bool InstancesMatchStored(UCirrovaVehicleComponent* Component) const
		{
			for (int32 Index = 0; Index < HotBehaviorCount; ++Index)
			{
				UCirrovaGameplayBehavior* Found = Component->FindGameplayBehaviorInstance(
					HotPathScopeType,
					HotBehaviorStableIdBase + Index,
					HotBehaviorIds[Index]
				);
				if (Found == nullptr || Found != Instances[Index].Get()) { return false; }
			}
			return true;
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f),
				Setup
			);
			if (!Vehicle || !Vehicle->GetVehicleComponent() || !IsValid(Vehicle))
			{
				Fail(TEXT("T148 vehicle spawn failed"));
				return;
			}
			Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
			Harness.SetVehicleLabel(0, TEXT("m8_hot_path_invariants"));
			UCirrovaVehicleComponent* Component = Vehicle->GetVehicleComponent();
			Component->SetPresentationEnabled(false);

			UTestObservationProvider* RawProvider = NewObject<UTestObservationProvider>(Vehicle);
			if (!IsValid(RawProvider))
			{
				Fail(TEXT("T148 provider creation failed"));
				return;
			}
			Provider.Reset(RawProvider);
			RawProvider->Signal = 1.0f;
			Component->AddGameplayObservationProvider(
				FName(TEXT("HotPathProvider")),
				RawProvider,
				[RawProvider](const FName Key, float& OutValue)
				{
					if (Key != HotPathSignalKey) { return false; }
					++RawProvider->QueryCount;
					OutValue = RawProvider->Signal;
					return true;
				}
			);

			HotBehaviorIds.Reset();
			for (int32 Index = 0; Index < HotBehaviorCount; ++Index)
			{
				UTestCounterBehavior* RawBehavior = NewObject<UTestCounterBehavior>(Vehicle);
				RawBehavior->BehaviorId = FName(*FString::Printf(TEXT("HotPath.B%d"), Index));
				RawBehavior->TargetModuleType = HotPathScopeType;
				RawBehavior->TargetModuleStableId = HotBehaviorStableIdBase + Index;
				RawBehavior->bRequiresPhysicsModule = false;
				RawBehavior->Order = 10 * (Index + 1);
				RawBehavior->ObservationKey = HotPathSignalKey;
				RawBehavior->bScheduleDuringResolve = false;
				RawBehavior->bScheduleOnActivate = false;
				RawBehavior->ConfigTag = TEXT("m8hot");
				Templates[Index].Reset(RawBehavior);
				HotBehaviorIds.Add(RawBehavior->BehaviorId);
			}

			UCirrovaTestPresentationTarget* RawTarget =
				CirrovaTestPresentation::AddCustomTarget(Vehicle, FName(TEXT("HotPathTarget")));
			if (!IsValid(RawTarget))
			{
				Fail(TEXT("T148 presentation target creation failed"));
				return;
			}
			PresentationTarget.Reset(RawTarget);
			PresentationBindings.Reset();
			PresentationBindings.Add(CirrovaPresentation::MakeCustomBinding(
				FName(TEXT("HotPath.Rpm")),
				ECirrovaPresentationSource::EngineRPM,
				NAME_None,
				RawTarget
			));
		}

		TArray<UCirrovaGameplayBehavior*> GetRawTemplates() const
		{
			TArray<UCirrovaGameplayBehavior*> RawTemplates;
			RawTemplates.Reserve(HotBehaviorCount);
			for (int32 Index = 0; Index < HotBehaviorCount; ++Index)
			{
				if (Templates[Index].IsValid()) { RawTemplates.Add(Templates[Index].Get()); }
			}
			return RawTemplates;
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Phase == EPhase::Done) { return; }
			++TickCounter;
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component =
				IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;
			if (!Component)
			{
				Fail(TEXT("T148 lost vehicle component"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				FCirrovaGtPlan Plan;
				const bool bPlanOk = Component->GetAppliedGtPlan(Plan);
				const int64 Confirmed = Component->GetConfirmedModuleRevision();
				const bool bReady = Confirmed > 0
					&& bPlanOk
					&& Plan.Revision == static_cast<uint64>(Confirmed)
					&& Harness.GetRegisteredVehicleCount() >= 1
					&& Latest != nullptr
					&& Latest->Time == Now
					&& Latest->IsFinite();
				if (!bReady)
				{
					if (Elapsed > 5.0f) { Fail(TEXT("T148 initial vehicle/revision not ready")); }
					return;
				}
				BaselineRevision = Confirmed;
				BaselinePlanRevision = Plan.Revision;
				BaselinePlanLayout = Plan.LayoutId;
				BaselineTopology = Component->GetRoleTopologySnapshot();
				Phase = EPhase::NoSubscription;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::NoSubscription)
			{
				if (Elapsed - PhaseStart < 0.5f) { return; }
				AddMetric(TEXT("t148_no_subscription_queries"), Provider.IsValid() ? Provider->QueryCount : 0);
				AddCheck(Provider.IsValid() && Provider->QueryCount == 0,
					TEXT("T148 observation provider was queried without any subscription"));
				AddCheck(Component->GetGameplayBehaviorInstanceCount() == 0,
					TEXT("T148 behavior instances exist without templates"));
				AddCheck(Component->GetGameplaySubscriptionCount() == 0,
					TEXT("T148 subscriptions exist without templates"));
				Component->SetGameplayBehaviorTemplates(GetRawTemplates());
				Phase = EPhase::BehaviorActivate;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::BehaviorActivate)
			{
				bool bAllFound = true;
				for (int32 Index = 0; Index < HotBehaviorCount; ++Index)
				{
					UTestCounterBehavior* Found = Cast<UTestCounterBehavior>(
						Component->FindGameplayBehaviorInstance(
							HotPathScopeType,
							HotBehaviorStableIdBase + Index,
							HotBehaviorIds[Index]
						)
					);
					if (!Found || Found->ActivateCount < 1)
					{
						bAllFound = false;
						break;
					}
				}
				const bool bReady = bAllFound
					&& Component->GetGameplayBehaviorInstanceCount() == HotBehaviorCount
					&& Component->GetGameplaySubscriptionCount() == HotBehaviorCount
					&& Component->GetGameplayTimerCount() == 0;
				if (!bReady)
				{
					if (Elapsed - PhaseStart > 3.0f)
					{
						Fail(TEXT("T148 behavior templates not activated within timeout"));
					}
					return;
				}
				for (int32 Index = 0; Index < HotBehaviorCount; ++Index)
				{
					Instances[Index].Reset(Cast<UTestCounterBehavior>(
						Component->FindGameplayBehaviorInstance(
							HotPathScopeType,
							HotBehaviorStableIdBase + Index,
							HotBehaviorIds[Index]
						)
					));
					AddCheck(Instances[Index].IsValid(),
						TEXT("T148 behavior instance pointer missing after activation"));
				}
				AddCheck(TopologyCountsEqual(BaselineTopology, Component->GetRoleTopologySnapshot()),
					TEXT("T148 behavior activation changed topology counts"));
				AddMetric(TEXT("t148_behavior_instances"), Component->GetGameplayBehaviorInstanceCount());
				AddMetric(TEXT("t148_behavior_subscriptions"), Component->GetGameplaySubscriptionCount());
				StableSubscriptionBaseline = Component->GetGameplaySubscriptionCount();
				if (Provider.IsValid()) { Provider->Signal = 1.0f; }
				SharedFrameStart = TickCounter;
				SharedQueryStart = Provider.IsValid() ? Provider->QueryCount : 0;
				Phase = EPhase::SharedField;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::SharedField)
			{
				if (Provider.IsValid())
				{
					const int32 TickIndex = TickCounter - SharedFrameStart;
					Provider->Signal = 1.0f + static_cast<float>(TickIndex) * 0.01f;
				}
				if (Elapsed - PhaseStart < 0.6f) { return; }

				const int32 QueryNow = Provider.IsValid() ? Provider->QueryCount : 0;
				SharedQueriesDelta = QueryNow - SharedQueryStart;
				SharedFrames = FMath::Max(TickCounter - SharedFrameStart, 1);
				QueryRatio = static_cast<double>(SharedQueriesDelta) / static_cast<double>(SharedFrames);
				AddCheck(SharedFrames > 0, TEXT("T148 shared-field window measured zero frames"));
				AddCheck(QueryNow > 0 && SharedQueriesDelta >= 1,
					TEXT("T148 shared-field observations were never queried"));
				AddCheck(SharedQueriesDelta <= SharedFrames + 3, FString::Printf(
					TEXT("T148 shared field queried %d times over %d frames (expected <= frames + 3)"),
					SharedQueriesDelta,
					SharedFrames
				));
				AddCheck(Component->GetGameplayBehaviorInstanceCount() == HotBehaviorCount
					&& Component->GetGameplaySubscriptionCount() == HotBehaviorCount,
					TEXT("T148 shared-field stage changed behavior instance/subscription count"));
				for (int32 Index = 0; Index < HotBehaviorCount; ++Index)
				{
					AddCheck(Instances[Index].IsValid() && Instances[Index]->ValidReadCount > 0,
						TEXT("T148 behavior did not read a valid observation sample"));
				}
				AddMetric(TEXT("t148_shared_field_queries"), SharedQueriesDelta);
				AddMetric(TEXT("t148_frames"), SharedFrames);
				AddMetric(TEXT("t148_query_ratio"), QueryRatio);
				StableEntryTick = TickCounter;
				bStableBaselineCaptured = false;
				Phase = EPhase::StableField;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::StableField)
			{
				if (!bStableBaselineCaptured)
				{
					if (TickCounter - StableEntryTick < 2) { return; }
					EvalBaseline = SumHotEvaluationCounts(Component);
					StableSubscriptionBaseline = Component->GetGameplaySubscriptionCount();
					PhaseStart = Elapsed;
					bStableBaselineCaptured = true;
					return;
				}
				if (Elapsed - PhaseStart < 0.4f) { return; }

				const int32 EvalNow = SumHotEvaluationCounts(Component);
				StableEvalDelta = EvalNow - EvalBaseline;
				AddCheck(StableEvalDelta == 0, FString::Printf(
					TEXT("T148 stable signal still advanced gameplay evaluations by %d"),
					StableEvalDelta
				));
				AddCheck(InstancesMatchStored(Component),
					TEXT("T148 stable-field behavior instance pointers changed"));
				AddCheck(Component->GetGameplayBehaviorInstanceCount() == HotBehaviorCount,
					TEXT("T148 stable-field behavior instance count changed"));
				AddCheck(Component->GetGameplaySubscriptionCount() == StableSubscriptionBaseline
					&& StableSubscriptionBaseline == HotBehaviorCount,
					TEXT("T148 stable-field subscription count changed"));
				AddCheck(Component->GetGameplayTimerCount() == 0,
					TEXT("T148 stable-field self-created timers present"));
				AddMetric(TEXT("t148_stable_eval_delta"), StableEvalDelta);

				FCirrovaGtPlan PlanBefore;
				const bool bPlanBefore = Component->GetAppliedGtPlan(PlanBefore);
				RevisionBeforeToggle = Component->GetConfirmedModuleRevision();
				LayoutBeforeToggle = bPlanBefore ? PlanBefore.LayoutId : 0;
				const FCirrovaRoleTopologySnapshot TopologyBefore = Component->GetRoleTopologySnapshot();

				for (int32 Round = 0; Round < HotPresentationToggleRounds; ++Round)
				{
					Component->SetPresentationEnabled(false);
					Component->SetPresentationBindings({});
					Component->SetPresentationBindings(PresentationBindings);
					Component->SetPresentationEnabled(true);
				}
				AddCheck(Component->IsPresentationEnabled(),
					TEXT("T148 presentation did not end enabled after toggle loop"));
				AddCheck(Component->GetPresentationBindingCount() == PresentationBindings.Num(),
					TEXT("T148 presentation binding count mismatch after toggle loop"));
				AddCheck(!HasPresentationError(Component->GetPresentationDiagnostics()),
					TEXT("T148 presentation toggle emitted Error diagnostics"));

				FCirrovaGtPlan PlanAfter;
				const bool bPlanAfter = Component->GetAppliedGtPlan(PlanAfter);
				RevisionAfterToggle = Component->GetConfirmedModuleRevision();
				LayoutAfterToggle = bPlanAfter ? PlanAfter.LayoutId : 0;
				const FCirrovaRoleTopologySnapshot TopologyAfter = Component->GetRoleTopologySnapshot();
				AddCheck(RevisionAfterToggle == RevisionBeforeToggle, FString::Printf(
					TEXT("T148 presentation/role toggles changed confirmed revision %lld -> %lld"),
					static_cast<long long>(RevisionBeforeToggle),
					static_cast<long long>(RevisionAfterToggle)
				));
				AddCheck(bPlanBefore && bPlanAfter && PlanAfter.Revision == PlanBefore.Revision
					&& PlanAfter.LayoutId == PlanBefore.LayoutId,
					TEXT("T148 presentation/role toggles changed GT plan revision/layout"));
				AddCheck(InstancesMatchStored(Component),
					TEXT("T148 presentation toggles changed behavior instance pointers"));
				AddCheck(Component->GetGameplayBehaviorInstanceCount() == HotBehaviorCount
					&& Component->GetGameplaySubscriptionCount() == HotBehaviorCount
					&& Component->GetGameplayTimerCount() == 0,
					TEXT("T148 presentation toggles changed behavior counts or created timers"));
				AddCheck(TopologyCountsEqual(TopologyBefore, TopologyAfter),
					TEXT("T148 presentation toggles changed topology counts"));
				AddMetric(TEXT("t148_revision_before"), static_cast<double>(RevisionBeforeToggle));
				AddMetric(TEXT("t148_revision_after"), static_cast<double>(RevisionAfterToggle));
				AddMetric(TEXT("t148_layout_before"), static_cast<double>(LayoutBeforeToggle));
				AddMetric(TEXT("t148_layout_after"), static_cast<double>(LayoutAfterToggle));
				AddMetric(TEXT("t148_presentation_toggle_rounds"), HotPresentationToggleRounds);

				// 丢弃旧实例强引用，后续轮次只比较计数与不变量。
				for (int32 Index = 0; Index < HotBehaviorCount; ++Index)
				{
					Instances[Index].Reset();
				}
				RepeatRound = 0;
				RepeatStep = ERepeatStep::BeginRound;
				bHaveMemoryBaseline = false;
				Phase = EPhase::RepeatedRebuild;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::RepeatedRebuild)
			{
				if (RepeatStep == ERepeatStep::BeginRound)
				{
					if (RepeatRound >= HotRebuildRounds)
					{
						MemoryEndMB = UsedPhysicalMB();
						MemoryDeltaMB = MemoryEndMB - MemoryBaselineMB;
						AddMetric(TEXT("t148_memory_delta_mb"), MemoryDeltaMB);
						AddMetric(TEXT("t148_rebuild_rounds"), HotRebuildRounds);
						AddMetric(TEXT("t148_final_instances"), Component->GetGameplayBehaviorInstanceCount());
						AddMetric(TEXT("t148_final_subscriptions"), Component->GetGameplaySubscriptionCount());
						AddMetric(TEXT("t148_final_timers"), Component->GetGameplayTimerCount());
						AddCheck(bHaveMemoryBaseline, TEXT("T148 memory baseline was not captured"));
						AddCheck(FMath::IsFinite(MemoryDeltaMB)
							&& MemoryDeltaMB <= HotMemoryDeltaLimitMB,
							FString::Printf(
								TEXT("T148 repeated rebuild grew used physical memory by %.3f MB (limit %.1f MB)"),
								MemoryDeltaMB,
								HotMemoryDeltaLimitMB
							));
						AddCheck(Component->GetGameplayBehaviorInstanceCount() == HotBehaviorCount
							&& Component->GetGameplaySubscriptionCount() == HotBehaviorCount
							&& Component->GetGameplayTimerCount() == 0,
							TEXT("T148 repeated rebuild left duplicated instances/subscriptions or timers"));
						AddCheck(TopologyCountsEqual(BaselineTopology, Component->GetRoleTopologySnapshot()),
							TEXT("T148 repeated rebuild changed topology counts"));
						FCirrovaGtPlan PlanFinal;
						const bool bPlanFinal = Component->GetAppliedGtPlan(PlanFinal);
						AddCheck(Component->GetConfirmedModuleRevision() == BaselineRevision,
							TEXT("T148 repeated rebuild changed confirmed physics revision"));
						AddCheck(bPlanFinal && PlanFinal.Revision == BaselinePlanRevision
							&& PlanFinal.LayoutId == BaselinePlanLayout,
							TEXT("T148 repeated rebuild changed GT plan revision/layout"));
						AddCheck(!HasPresentationError(Component->GetPresentationDiagnostics()),
							TEXT("T148 repeated rebuild produced presentation errors"));

						Component->SetPresentationEnabled(false);
						Component->SetPresentationBindings({});
						Component->ClearGameplayBehaviorTemplates();
						Component->ClearGameplayObservationProviders();
						Phase = EPhase::Done;
						Complete(TEXT(
							"T148 hot path invariants passed: no provider query without subscriptions, "
							"shared-field observation queried once per frame (within tolerance), "
							"stable instances/evaluations, role/presentation toggles preserve physics revision/layout, "
							"repeated template/presentation rebuilds keep instance/subscription/timer counts "
							"and bounded memory growth."
						));
						return;
					}

					Component->SetPresentationEnabled(false);
					Component->ClearGameplayBehaviorTemplates();
					PhaseStart = Elapsed;
					RepeatStep = ERepeatStep::WaitCleared;
					return;
				}

				if (RepeatStep == ERepeatStep::WaitCleared)
				{
					const bool bCleared = Component->GetGameplayBehaviorInstanceCount() == 0
						&& Component->GetGameplaySubscriptionCount() == 0
						&& Component->GetGameplayTimerCount() == 0;
					if (!bCleared)
					{
						if (Elapsed - PhaseStart > 2.0f)
						{
							Fail(TEXT("T148 clearing gameplay templates did not release instances"));
						}
						return;
					}
					Component->SetGameplayBehaviorTemplates(GetRawTemplates());
					Component->SetPresentationEnabled(true);
					AddCheck(Component->GetPresentationBindingCount() == PresentationBindings.Num(),
						TEXT("T148 repeated rebuild lost presentation bindings"));
					PhaseStart = Elapsed;
					RepeatStep = ERepeatStep::WaitRestored;
					return;
				}

				// WaitRestored
				const bool bRestored = Component->GetGameplayBehaviorInstanceCount() == HotBehaviorCount
					&& Component->GetGameplaySubscriptionCount() == HotBehaviorCount
					&& Component->GetGameplayTimerCount() == 0;
				if (!bRestored)
				{
					if (Elapsed - PhaseStart > 3.0f)
					{
						Fail(TEXT("T148 restoring gameplay templates did not activate expected instances"));
					}
					return;
				}
				AddCheck(TopologyCountsEqual(BaselineTopology, Component->GetRoleTopologySnapshot()),
					TEXT("T148 repeated rebuild round changed topology counts"));
				AddCheck(!HasPresentationError(Component->GetPresentationDiagnostics()),
					TEXT("T148 repeated rebuild round produced presentation errors"));
				++RepeatRound;
				if (!bHaveMemoryBaseline && RepeatRound == HotMemoryBaselineRound)
				{
					MemoryBaselineMB = UsedPhysicalMB();
					bHaveMemoryBaseline = true;
				}
				RepeatStep = ERepeatStep::BeginRound;
				PhaseStart = Elapsed;
				return;
			}
		}
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreatePerformanceScenario(const FString& Name)
{
	if (Name == TEXT("T147"))
	{
		return MakeUnique<FT147PerfVariantsScenario>();
	}
	if (Name == TEXT("T148"))
	{
		return MakeUnique<FT148HotPathInvariantsScenario>();
	}
	return nullptr;
}
