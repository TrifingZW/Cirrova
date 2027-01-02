#include "CirrovaTestScenarios.h"

#include "CirrovaTestGameplayBehaviors.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleTopology.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
#pragma region Common Helpers

	bool HasGameplayDiagnostic(
		const TArray<FCirrovaGameplayDiagnostic>& Diagnostics,
		const FName Code,
		const FName BehaviorId = NAME_None,
		const FName Key = NAME_None
	)
	{
		for (const FCirrovaGameplayDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Code != Code) { continue; }
			if (!BehaviorId.IsNone() && Diagnostic.BehaviorId != BehaviorId) { continue; }
			if (!Key.IsNone() && Diagnostic.Key != Key) { continue; }
			return true;
		}
		return false;
	}

	int32 CountGameplayDiagnostics(
		const TArray<FCirrovaGameplayDiagnostic>& Diagnostics,
		const FName Code,
		const FName BehaviorId = NAME_None
	)
	{
		int32 Count = 0;
		for (const FCirrovaGameplayDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Code != Code) { continue; }
			if (!BehaviorId.IsNone() && Diagnostic.BehaviorId != BehaviorId) { continue; }
			++Count;
		}
		return Count;
	}

	bool PlanHasBehaviorSlot(
		const FCirrovaGtPlan& Plan,
		const FName BehaviorId,
		const FName ModuleType,
		const int64 StableId,
		const int32 Order,
		const bool bRequiresPhysicsModule,
		const FName TemplateId
	)
	{
		for (const FCirrovaGtBehaviorSlot& Slot : Plan.Behaviors)
		{
			if (Slot.BehaviorId != BehaviorId) { continue; }
			if (!ModuleType.IsNone() && Slot.ModuleType != ModuleType) { return false; }
			if (StableId != 0 && Slot.ModuleStableId != StableId) { return false; }
			if (Order != 0 && Slot.Order != Order) { return false; }
			if (Slot.bRequiresPhysicsModule != bRequiresPhysicsModule) { return false; }
			if (!TemplateId.IsNone() && Slot.TemplateId != TemplateId) { return false; }
			return true;
		}
		return false;
	}

	bool TransitionContains(const TArray<FName>& Names, const FName Name)
	{
		for (const FName Entry : Names)
		{
			if (Entry == Name) { return true; }
		}
		return false;
	}

	bool TopologyCountsEqual(
		const FCirrovaRoleTopologySnapshot& Left,
		const FCirrovaRoleTopologySnapshot& Right
	)
	{
		return Left.GraphEdgeCount == Right.GraphEdgeCount
			&& Left.GraphPortCount == Right.GraphPortCount
			&& Left.RotationalIslandCount == Right.RotationalIslandCount;
	}

	FCirrovaTestVehicleSetup MakeHoverSetup()
	{
		FCirrovaTestVehicleSetup Setup;
		Setup.bEnableAerodynamics = false;
		Setup.bUseNativeSuspension = false;
		Setup.ChassisMassKg = 1000.0f;
		return Setup;
	}

#pragma endregion

#pragma region T131 Behavior Lifecycle, Plan Slots, Subscriptions, Claims and Migration

	class FT131BehaviorLifecycleScenario final : public FCirrovaTestScenario
	{
	public:
		FT131BehaviorLifecycleScenario() : FCirrovaTestScenario(TEXT("T131"), 25.0f) {}

	private:
		enum class EPhase
		{
			Warmup,
			ActiveWait,
			TimerWait,
			SignalWait,
			SignalChangedWait,
			ConflictWait,
			RemoveWait,
			ReplaceWait,
			ClassWait,
			ToggleOffWait,
			ToggleOnWait,
			Done
		};

		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		TStrongObjectPtr<UTestObservationProvider> Provider;
		TStrongObjectPtr<UTestCounterBehavior> TemplateA;
		TStrongObjectPtr<UTestCounterBehavior> TemplateB;
		TStrongObjectPtr<UTestCounterBehavior> TemplateB2;
		TStrongObjectPtr<UTestReplacementBehavior> TemplateReplacement;
		TStrongObjectPtr<UTestCounterBehavior> InstanceA;
		TStrongObjectPtr<UTestCounterBehavior> InstanceB;
		FCirrovaRoleTopologySnapshot BaselineSnapshot;
		int32 StableEvalCount = 0;
		int32 ToggleIteration = 0;
		int32 ToggleSubscriptions = 0;

		UCirrovaVehicleComponent* GetComponent(FCirrovaTestHarness& Harness) const
		{
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
			return IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f),
				Setup
			);
			if (!Vehicle || !Vehicle->GetVehicleComponent() || !IsValid(Vehicle))
			{
				Fail(TEXT("T131 vehicle spawn failed"));
				return;
			}
			Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
			Harness.SetVehicleLabel(0, TEXT("behavior_lifecycle"));

			UTestObservationProvider* RawProvider =
				NewObject<UTestObservationProvider>(Vehicle, TEXT("T131Provider"));
			Provider.Reset(RawProvider);
			RawProvider->Signal = 1.0f;
			Vehicle->GetVehicleComponent()->AddGameplayObservationProvider(
				FName(TEXT("T131Provider")),
				RawProvider,
				[RawProvider](FName Key, float& OutValue)
				{
					if (Key != FName(TEXT("T131.Signal"))) { return false; }
					++RawProvider->QueryCount;
					OutValue = RawProvider->Signal;
					return true;
				}
			);

			UTestCounterBehavior* RawA = NewObject<UTestCounterBehavior>(Vehicle);
			RawA->BehaviorId = FName(TEXT("Counter"));
			RawA->TargetModuleType = FName(TEXT("Engine"));
			RawA->TargetModuleStableId = 13101;
			RawA->bRequiresPhysicsModule = false;
			RawA->Order = 10;
			RawA->ClaimedResources = { FName(TEXT("T131.Resource")) };
			RawA->ObservationKey = FName(TEXT("T131.Signal"));
			RawA->TimerDelay = 0.08f;
			RawA->bScheduleDuringResolve = true;
			RawA->bScheduleOnActivate = true;
			RawA->ConfigTag = TEXT("v1");
			TemplateA.Reset(RawA);

			UTestCounterBehavior* RawB = NewObject<UTestCounterBehavior>(Vehicle);
			RawB->BehaviorId = FName(TEXT("Conflict"));
			RawB->TargetModuleType = FName(TEXT("Engine"));
			RawB->TargetModuleStableId = 13101;
			RawB->bRequiresPhysicsModule = false;
			RawB->Order = 20;
			RawB->ClaimedResources = { FName(TEXT("T131.Resource")) };
			RawB->ObservationKey = FName(TEXT("T131.Signal"));
			RawB->ConfigTag = TEXT("b1");
			TemplateB.Reset(RawB);

			UTestCounterBehavior* RawB2 = NewObject<UTestCounterBehavior>(Vehicle);
			RawB2->BehaviorId = FName(TEXT("Conflict"));
			RawB2->TargetModuleType = FName(TEXT("Engine"));
			RawB2->TargetModuleStableId = 13101;
			RawB2->bRequiresPhysicsModule = false;
			RawB2->Order = 20;
			RawB2->ClaimedResources = { FName(TEXT("T131.Resource")) };
			RawB2->ObservationKey = FName(TEXT("T131.Signal"));
			RawB2->bScheduleOnActivate = true;
			RawB2->TimerDelay = 5.0f;
			RawB2->TimerTaskId = FName(TEXT("LongTimer"));
			RawB2->ConfigTag = TEXT("b2");
			TemplateB2.Reset(RawB2);

			UTestReplacementBehavior* RawReplacement =
				NewObject<UTestReplacementBehavior>(Vehicle);
			RawReplacement->BehaviorId = FName(TEXT("Conflict"));
			RawReplacement->TargetModuleType = FName(TEXT("Engine"));
			RawReplacement->TargetModuleStableId = 13101;
			RawReplacement->bRequiresPhysicsModule = false;
			RawReplacement->Order = 20;
			RawReplacement->ClaimedResources = { FName(TEXT("T131.Resource")) };
			TemplateReplacement.Reset(RawReplacement);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			UCirrovaVehicleComponent* Component = GetComponent(Harness);
			if (!Component)
			{
				if (Phase == EPhase::Done) { return; }
				Fail(TEXT("T131 lost vehicle component"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				if (Component->GetAppliedModuleRevision() <= 0
					|| Component->GetConfirmedModuleRevision() <= 0
					|| Harness.GetRegisteredVehicleCount() < 1)
				{
					if (Elapsed > 4.0f) { Fail(TEXT("T131 initial revision not ready")); }
					return;
				}
				BaselineSnapshot = Component->GetRoleTopologySnapshot();
				Component->SetGameplayBehaviorTemplates({ TemplateA.Get() });
				Phase = EPhase::ActiveWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ActiveWait)
			{
				UTestCounterBehavior* Instance = Cast<UTestCounterBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13101, FName(TEXT("Counter"))));
				if (!Instance || Instance->ActivateCount < 1)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T131 behavior not activated")); }
					return;
				}
				InstanceA.Reset(Instance);
				AddCheck(Instance != TemplateA.Get(), TEXT("T131 behavior template was used directly as instance"));
				AddCheck(TemplateA->ResolveCount == 0 && TemplateA->ActivateCount == 0
					&& TemplateA->EvaluateCount == 0 && TemplateA->TimerCount == 0
					&& TemplateA->ReleaseCount == 0,
					TEXT("T131 template/CDO started lifecycle or timers"));
				AddCheck(Instance->ResolveCount == 1, TEXT("T131 Resolve lifecycle not called exactly once"));
				AddCheck(Instance->ActivateCount == 1, TEXT("T131 Activate lifecycle not called exactly once"));
				AddCheck(Instance->ResolveTimerFailures == 1,
					TEXT("T131 timer scheduled during OnResolve was not rejected"));
				AddCheck(Component->GetGameplayTimerCount() == 1,
					TEXT("T131 active timer count mismatch"));
				AddCheck(Component->GetGameplaySubscriptionCount() == 1,
					TEXT("T131 subscription count mismatch"));
				const TArray<FCirrovaGameplayDiagnostic> Diagnostics = Component->GetGameplayDiagnostics();
				AddCheck(HasGameplayDiagnostic(Diagnostics, FName(TEXT("Behavior.TimerNotActive"))),
					TEXT("T131 missing Behavior.TimerNotActive diagnostic for Resolve timer"));
				const FCirrovaRoleTopologySnapshot AfterSnapshot = Component->GetRoleTopologySnapshot();
				AddCheck(TopologyCountsEqual(BaselineSnapshot, AfterSnapshot),
					TEXT("T131 pure GT behavior changed container topology counts"));
				FCirrovaGtPlan AppliedPlan;
				const bool bPlanOk = Component->GetAppliedGtPlan(AppliedPlan);
				AddCheck(bPlanOk && AppliedPlan.Revision == Component->GetConfirmedModuleRevision(),
					TEXT("T131 applied GT plan revision mismatch"));
				AddCheck(PlanHasBehaviorSlot(
						AppliedPlan,
						FName(TEXT("Counter")),
						FName(TEXT("Engine")),
						13101,
						10,
						false,
						FName(*TemplateA->GetClass()->GetName())),
					TEXT("T131 GT plan missing behavior slot declaration"));
				const FCirrovaGameplayBehaviorTransition Transition = Component->GetLastGameplayBehaviorTransition();
				AddCheck(TransitionContains(Transition.Added, FName(TEXT("Counter")))
					&& Transition.Removed.IsEmpty() && Transition.Migrated.IsEmpty(),
					TEXT("T131 behavior activation transition summary mismatch"));
				Phase = EPhase::TimerWait;
				PhaseStart = Now;
				StableEvalCount = Instance->EvaluateCount;
				return;
			}

			if (Phase == EPhase::TimerWait)
			{
				UTestCounterBehavior* Instance = InstanceA.Get();
				if (!Instance)
				{
					Fail(TEXT("T131 counter instance lost"));
					return;
				}
				if (Instance->TimerCount < 1)
				{
					if (Now - PhaseStart > 2.0) { Fail(TEXT("T131 activate timer did not fire")); }
					return;
				}
				AddCheck(Instance->TimerCount == 1, TEXT("T131 timer fired more than once"));
				AddCheck(Component->GetGameplayTimerCount() == 0, TEXT("T131 timer remained after firing"));
				StableEvalCount = Instance->EvaluateCount;
				Phase = EPhase::SignalWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::SignalWait)
			{
				if (Now - PhaseStart < 0.18) { return; }
				UTestCounterBehavior* Instance = InstanceA.Get();
				AddCheck(Instance != nullptr && Instance->EvaluateCount == StableEvalCount,
					TEXT("T131 behavior evaluated without subscription change (unexpected tick)"));
				if (Provider.IsValid())
				{
					Provider->Signal = 2.0f;
				}
				Phase = EPhase::SignalChangedWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::SignalChangedWait)
			{
				UTestCounterBehavior* Instance = InstanceA.Get();
				if (!Instance) { Fail(TEXT("T131 instance lost in signal wait")); return; }
				if (Instance->EvaluateCount <= StableEvalCount)
				{
					if (Now - PhaseStart > 1.5) { Fail(TEXT("T131 subscribed observation change did not trigger evaluation")); }
					return;
				}
				AddCheck(Instance->EvaluateCount == StableEvalCount + 1,
					TEXT("T131 observation change caused duplicate evaluations: ")
						+ FString::FromInt(Instance->EvaluateCount - StableEvalCount));
				AddCheck(FMath::IsNearlyEqual(Instance->LastValue, 2.0f, 1.0e-4f),
					TEXT("T131 behavior read stale observation value"));
				AddCheck(Provider.IsValid() && Provider->QueryCount > 0,
					TEXT("T131 observation provider was never queried"));
				Component->SetGameplayBehaviorTemplates({ TemplateA.Get(), TemplateB.Get() });
				Phase = EPhase::ConflictWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ConflictWait)
			{
				const TArray<FCirrovaGameplayDiagnostic> Diagnostics = Component->GetGameplayDiagnostics();
				const bool bHasConflict = HasGameplayDiagnostic(
					Diagnostics, FName(TEXT("Behavior.ResourceConflict")), FName(TEXT("Conflict")));
				const UTestCounterBehavior* ConflictInstance = Cast<UTestCounterBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13101, FName(TEXT("Conflict"))));
				if (!bHasConflict || ConflictInstance != nullptr)
				{
					if (Now - PhaseStart > 2.0)
					{
						Fail(TEXT("T131 resource conflict behavior was not rejected with diagnostic"));
					}
					return;
				}
				AddCheck(Component->GetGameplayBehaviorInstanceCount() == 1,
					TEXT("T131 conflict behavior changed active instance count"));
				AddCheck(Component->GetGameplaySubscriptionCount() == 1,
					TEXT("T131 conflict behavior contributed duplicate subscription"));
				Component->SetGameplayBehaviorTemplates({ TemplateB.Get() });
				Phase = EPhase::RemoveWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::RemoveWait)
			{
				UTestCounterBehavior* Instance = Cast<UTestCounterBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13101, FName(TEXT("Conflict"))));
				if (!Instance || Instance->ActivateCount < 1)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T131 conflict behavior did not activate after resource release")); }
					return;
				}
				InstanceB.Reset(Instance);
				AddCheck(InstanceA.IsValid() && InstanceA->DeactivateCount == 1 && InstanceA->ReleaseCount == 1,
					TEXT("T131 removed behavior did not run deactivate/release lifecycle"));
				AddCheck(TemplateB->ActivateCount == 0,
					TEXT("T131 template B ran activation instead of instance"));
				AddCheck(Component->GetGameplaySubscriptionCount() == 1,
					TEXT("T131 subscription count after replacing behavior mismatch"));
				Instance->RuntimeValue = 42;
				Component->SetGameplayBehaviorTemplates({ TemplateB2.Get() });
				Phase = EPhase::ReplaceWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ReplaceWait)
			{
				UTestCounterBehavior* Instance = Cast<UTestCounterBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13101, FName(TEXT("Conflict"))));
				if (!Instance || Instance == InstanceB.Get())
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T131 behavior config change did not replace instance")); }
					return;
				}
				AddCheck(InstanceB.IsValid() && InstanceB->DeactivateCount == 1 && InstanceB->ReleaseCount == 1,
					TEXT("T131 replaced behavior instance not deactivated/released once"));
				AddCheck(Instance->Migrated == 1, TEXT("T131 compatible state was not migrated on config change"));
				AddCheck(Instance->RuntimeValue == 42, TEXT("T131 migrated state value mismatch"));
				AddCheck(Component->GetGameplaySubscriptionCount() == 1,
					TEXT("T131 replacement behavior duplicated subscriptions"));
				AddCheck(Component->GetGameplayTimerCount() == 1,
					TEXT("T131 replacement behavior did not start its long timer exactly once"));
				const FCirrovaGameplayBehaviorTransition Transition = Component->GetLastGameplayBehaviorTransition();
				AddCheck(TransitionContains(Transition.Migrated, FName(TEXT("Conflict"))),
					TEXT("T131 migration transition summary missing"));
				InstanceB.Reset(Instance);
				Component->SetGameplayBehaviorTemplates({ TemplateReplacement.Get() });
				Phase = EPhase::ClassWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ClassWait)
			{
				UTestReplacementBehavior* Replacement = Cast<UTestReplacementBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13101, FName(TEXT("Conflict"))));
				if (!Replacement || Replacement->ActivateCount < 1)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T131 class replacement behavior not active")); }
					return;
				}
				AddCheck(InstanceB.IsValid() && InstanceB->ReleaseCount == 1,
					TEXT("T131 previous instance not released on class change"));
				AddCheck(Replacement->Migrated == 0,
					TEXT("T131 state migrated across incompatible behavior classes"));
				AddCheck(Component->GetGameplaySubscriptionCount() == 1,
					TEXT("T131 class replacement subscription count mismatch"));
				AddCheck(Component->GetGameplayTimerCount() == 0,
					TEXT("T131 class replacement did not cancel previous behavior timer"));
				ToggleIteration = 0;
				ToggleSubscriptions = Component->GetGameplaySubscriptionCount();
				Component->SetGameplayEnabled(false);
				Phase = EPhase::ToggleOffWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ToggleOffWait)
			{
				if (Component->GetGameplayBehaviorInstanceCount() != 0
					|| Component->GetGameplaySubscriptionCount() != 0
					|| Component->GetGameplayTimerCount() != 0)
				{
					if (Now - PhaseStart > 2.0) { Fail(TEXT("T131 disabling gameplay did not release instances/subscriptions")); }
					return;
				}
				Component->SetGameplayEnabled(true);
				Phase = EPhase::ToggleOnWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ToggleOnWait)
			{
				UTestReplacementBehavior* Replacement = Cast<UTestReplacementBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13101, FName(TEXT("Conflict"))));
				if (!Replacement || Replacement->ActivateCount < 1)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T131 re-enabling gameplay did not rebuild instance")); }
					return;
				}
				AddCheck(Component->GetGameplayBehaviorInstanceCount() == 1,
					TEXT("T131 re-enable duplicated behavior instances"));
				AddCheck(Component->GetGameplaySubscriptionCount() == ToggleSubscriptions,
					TEXT("T131 re-enable duplicated subscriptions"));
				AddCheck(Component->GetGameplayTimerCount() == 0,
					TEXT("T131 re-enable created unexpected timers"));
				++ToggleIteration;
				if (ToggleIteration < 3)
				{
					Component->SetGameplayEnabled(false);
					Phase = EPhase::ToggleOffWait;
					PhaseStart = Now;
					return;
				}
				Phase = EPhase::Done;
				AddMetric(TEXT("t131_toggle_iterations"), ToggleIteration);
				Complete(TEXT("T131 behavior lifecycle, plan slots, subscriptions, claims and migration passed"));
				return;
			}
		}
	};

#pragma endregion

#pragma region T132 Action Primitives, Continuous Control, Capability Rejection and Pure GT Scope

	class FT132ActionPrimitivesScenario final : public FCirrovaTestScenario
	{
	public:
		FT132ActionPrimitivesScenario() : FCirrovaTestScenario(TEXT("T132"), 25.0f) {}

	private:
		enum class EPhase { Warmup, ActionWait, MissingWait, Done };
		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		double DriveStart = 0.0;
		int32 DiscreteCount = 0;
		int32 ProjectCount = 0;
		int32 DamageCount = 0;
		int32 ImpulseCount = 0;
		FName LastDiscreteKey;
		int64 LastDiscreteRequestId = 0;
		float LastDiscreteValue = 0.0f;
		FString LastProjectPayload;
		FName LastProjectSource;
		int64 LastDamageRequestId = 0;
		float LastDamageRadius = 0.0f;
		float LastDamageBase = 0.0f;
		int64 LastImpulseRequestId = 0;
		float LastImpulseStrength = 0.0f;
		FCirrovaRoleTopologySnapshot BaselineSnapshot;
		FVector StartLocation = FVector::ZeroVector;
		TStrongObjectPtr<UTestActionBehavior> ActionTemplate;
		TStrongObjectPtr<UTestCounterBehavior> UnsupportedTemplate;
		TStrongObjectPtr<UTestMissingProjectCallBehavior> MissingTemplate;
		TStrongObjectPtr<UTestActionBehavior> ActionInstance;
		TStrongObjectPtr<UTestMissingProjectCallBehavior> MissingInstance;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 400.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f),
				Setup
			);
			if (!Vehicle || !Vehicle->GetVehicleComponent())
			{
				Fail(TEXT("T132 vehicle spawn failed"));
				return;
			}
			Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 1);
			StartLocation = Vehicle->GetActorLocation();
			Harness.SetVehicleLabel(0, TEXT("action_primitives"));
			UCirrovaVehicleComponent* Component = Vehicle->GetVehicleComponent();
			Component->SetPresentationEnabled(false);

			Component->SetGameplayDiscreteActionHandler(
				[this](const FCirrovaGameplayDiscreteActionRequest& Request)
				{
					++DiscreteCount;
					LastDiscreteKey = Request.ActionKey;
					LastDiscreteRequestId = Request.RequestId;
					LastDiscreteValue = Request.Value;
				});
			Component->SetGameplayProjectCallHandler(
				[this](const FCirrovaGameplayProjectCall& Call)
				{
					++ProjectCount;
					LastProjectPayload = Call.Payload;
					LastProjectSource = Call.SourceBehaviorId;
					return true;
				});
			Component->SetGameplayDamageHandler(
				[this](const FCirrovaGameplayDamageRequest& Request)
				{
					++DamageCount;
					LastDamageRequestId = Request.RequestId;
					LastDamageRadius = Request.RadiusCm;
					LastDamageBase = Request.BaseDamage;
				});
			Component->SetGameplayImpulseHandler(
				[this](const FCirrovaGameplayImpulseRequest& Request)
				{
					++ImpulseCount;
					LastImpulseRequestId = Request.RequestId;
					LastImpulseStrength = Request.Strength;
				});

			UTestActionBehavior* RawAction = NewObject<UTestActionBehavior>(Vehicle);
			RawAction->BehaviorId = FName(TEXT("DriveActions"));
			RawAction->TargetModuleType = FName(TEXT("Engine"));
			RawAction->TargetModuleStableId = 13201;
			RawAction->bRequiresPhysicsModule = false;
			RawAction->Order = 10;
			RawAction->ClaimedResources = { FName(TEXT("T132.Throttle")) };
			RawAction->ObservationKey = FName(TEXT("Engine.Main.Shaft.Omega"));
			RawAction->bRequestActions = true;
			RawAction->bRequestControl = true;
			RawAction->ThrottleValue = 0.5f;
			ActionTemplate.Reset(RawAction);

			UTestCounterBehavior* RawUnsupported = NewObject<UTestCounterBehavior>(Vehicle);
			RawUnsupported->BehaviorId = FName(TEXT("Unsupported"));
			RawUnsupported->TargetModuleType = FName(TEXT("Engine"));
			RawUnsupported->TargetModuleStableId = 13202;
			RawUnsupported->bRequiresPhysicsModule = false;
			RawUnsupported->Order = 20;
			RawUnsupported->ObservationKey = FName(TEXT("T132.Signal"));
			RawUnsupported->RequiredCapabilities =
				static_cast<int32>(CirrovaGameplayCapability::PredictionCompatible);
			UnsupportedTemplate.Reset(RawUnsupported);

			UTestMissingProjectCallBehavior* RawMissing =
				NewObject<UTestMissingProjectCallBehavior>(Vehicle);
			RawMissing->BehaviorId = FName(TEXT("MissingCall"));
			RawMissing->TargetModuleType = FName(TEXT("Engine"));
			RawMissing->TargetModuleStableId = 13203;
			RawMissing->bRequiresPhysicsModule = false;
			RawMissing->Order = 30;
			RawMissing->ObservationKey = FName(TEXT("Engine.Main.Shaft.Omega"));
			MissingTemplate.Reset(RawMissing);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle || !Component)
			{
				if (Phase == EPhase::Done) { return; }
				Fail(TEXT("T132 lost vehicle component"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				if (Component->GetAppliedModuleRevision() <= 0
					|| Component->GetConfirmedModuleRevision() <= 0
					|| Harness.GetRegisteredVehicleCount() < 1)
				{
					if (Elapsed > 4.0f) { Fail(TEXT("T132 initial revision not ready")); }
					return;
				}
				BaselineSnapshot = Component->GetRoleTopologySnapshot();
				Component->SetGameplayBehaviorTemplates({ ActionTemplate.Get(), UnsupportedTemplate.Get() });
				Phase = EPhase::ActionWait;
				PhaseStart = Now;
				DriveStart = Now;
				return;
			}

			if (Phase == EPhase::ActionWait)
			{
				UTestActionBehavior* Instance = Cast<UTestActionBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13201, FName(TEXT("DriveActions"))));
				if (!Instance || !Instance->bActionsDone)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T132 action behavior did not request actions")); }
					return;
				}
				ActionInstance.Reset(Instance);
				AddCheck(Instance->bDiscreteFirst && !Instance->bDiscreteDuplicate,
					TEXT("T132 discrete action request/dedupe result mismatch"));
				AddCheck(Instance->ValidObservationCount >= 1,
					TEXT("T132 read-only observation did not produce a valid sample"));
				AddCheck(Instance->bProjectFirst && !Instance->bProjectDuplicate,
					TEXT("T132 project call request/dedupe result mismatch"));
				AddCheck(Instance->bDamageFirst && !Instance->bDamageDuplicate,
					TEXT("T132 radial damage request/dedupe result mismatch"));
				AddCheck(Instance->bImpulseFirst && !Instance->bImpulseDuplicate,
					TEXT("T132 radial impulse request/dedupe result mismatch"));
				AddCheck(DiscreteCount == 1 && LastDiscreteKey == FName(TEXT("T132.Click"))
					&& LastDiscreteRequestId == 21 && FMath::IsNearlyEqual(LastDiscreteValue, 1.5f),
					TEXT("T132 discrete action handler mismatch"));
				AddCheck(ProjectCount == 1 && LastProjectPayload == TEXT("hello")
					&& LastProjectSource == FName(TEXT("DriveActions")),
					TEXT("T132 project call handler mismatch"));
				AddCheck(DamageCount == 1 && LastDamageRequestId == 23
					&& FMath::IsNearlyEqual(LastDamageRadius, 500.0f)
					&& FMath::IsNearlyEqual(LastDamageBase, 25.0f),
					TEXT("T132 radial damage handler mismatch"));
				AddCheck(ImpulseCount == 1 && LastImpulseRequestId == 24
					&& FMath::IsNearlyEqual(LastImpulseStrength, 100.0f),
					TEXT("T132 radial impulse handler mismatch"));
				const TArray<FCirrovaGameplayDiagnostic> Diagnostics = Component->GetGameplayDiagnostics();
				AddCheck(CountGameplayDiagnostics(Diagnostics, FName(TEXT("Behavior.DuplicateRequest"))) >= 4,
					TEXT("T132 duplicate action requests did not produce diagnostics"));
				AddCheck(HasGameplayDiagnostic(Diagnostics, FName(TEXT("Behavior.UnsupportedCapability")),
						FName(TEXT("Unsupported"))),
					TEXT("T132 unsupported capability template was not rejected with diagnostic"));
				AddCheck(Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13202, FName(TEXT("Unsupported"))) == nullptr,
					TEXT("T132 unsupported capability behavior unexpectedly activated"));
				const TMap<FName, float> Controls = Component->GetGameplayControlRequests();
				const float* Throttle = Controls.Find(CirrovaInput::Throttle());
				const float* Gear = Controls.Find(CirrovaInput::Gear());
				AddCheck(Throttle && FMath::IsNearlyEqual(*Throttle, 0.5f, 1.0e-4f),
					TEXT("T132 continuous throttle request missing"));
				AddCheck(Gear && FMath::IsNearlyEqual(*Gear, 1.0f, 1.0e-4f),
					TEXT("T132 continuous gear request missing"));
				const FCirrovaRoleTopologySnapshot AfterSnapshot = Component->GetRoleTopologySnapshot();
				AddCheck(TopologyCountsEqual(BaselineSnapshot, AfterSnapshot),
					TEXT("T132 pure GT behaviors changed container topology counts"));
				AddCheck(!Component->IsPresentationEnabled(),
					TEXT("T132 presentation should be disabled for no-presentation path"));

				// 清除项目接口能力后新增行为，验证无能力时的显式拒绝诊断。
				Component->ClearGameplayProjectHandlers();
				Component->SetGameplayBehaviorTemplates({
					ActionTemplate.Get(), UnsupportedTemplate.Get(), MissingTemplate.Get() });
				Phase = EPhase::MissingWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::MissingWait)
			{
				UTestMissingProjectCallBehavior* Missing = Cast<UTestMissingProjectCallBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13203, FName(TEXT("MissingCall"))));
				if (!Missing || Missing->Attempts < 1)
				{
					if (Now - PhaseStart > 2.0) { Fail(TEXT("T132 missing-call behavior did not evaluate")); }
					return;
				}
				MissingInstance.Reset(Missing);
				AddCheck(Missing->SuccessCount == 0,
					TEXT("T132 project call without handler unexpectedly succeeded"));
				AddCheck(ProjectCount == 1,
					TEXT("T132 project handler invoked after capability removal"));
				AddCheck(HasGameplayDiagnostic(Component->GetGameplayDiagnostics(),
						FName(TEXT("Behavior.UnsupportedCapability")),
						FName(TEXT("MissingCall")),
						FName(TEXT("T132.Late"))),
					TEXT("T132 missing project capability diagnostic absent"));
				if (Now - DriveStart < 1.4)
				{
					return;
				}
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				const float SpeedMps = Latest ? static_cast<float>(Latest->Velocity.Size() * 0.01) : 0.0f;
				const double DistanceM = FVector::Dist(Vehicle->GetActorLocation(), StartLocation) * 0.01;
				AddCheck(SpeedMps > 0.25f || DistanceM > 0.2,
					TEXT("T132 continuous throttle control did not drive vehicle"));
				AddMetric(TEXT("t132_speed_mps"), SpeedMps);
				AddMetric(TEXT("t132_distance_m"), DistanceM);
				AddMetric(TEXT("t132_discrete_calls"), DiscreteCount);
				AddMetric(TEXT("t132_project_calls"), ProjectCount);
				AddMetric(TEXT("t132_damage_calls"), DamageCount);
				AddMetric(TEXT("t132_impulse_calls"), ImpulseCount);
				ECirrovaBehaviorLifecycleState ActionState = ECirrovaBehaviorLifecycleState::Released;
				AddCheck(Component->GetGameplayBehaviorState(
						FName(TEXT("Engine")), 13201, FName(TEXT("DriveActions")), ActionState)
					&& ActionState == ECirrovaBehaviorLifecycleState::Active,
					TEXT("T132 action behavior state not Active"));
				Phase = EPhase::Done;
				Complete(TEXT("T132 action primitives, continuous control and explicit rejection passed"));
				return;
			}
		}
	};

#pragma endregion

#pragma region T133 Overheat Protection and Damage Behavior

	class FT133OverheatScenario final : public FCirrovaTestScenario
	{
	public:
		FT133OverheatScenario() : FCirrovaTestScenario(TEXT("T133"), 25.0f) {}

	private:
		enum class EPhase { Warmup, ActiveWait, ProtectedWait, RemoveWait, ExplodeWait, HoldWait, Done };
		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		TStrongObjectPtr<UTestObservationProvider> Provider;
		TStrongObjectPtr<UTestOverheatProtectionBehavior> ProtectionTemplate;
		TStrongObjectPtr<UTestOverheatDamageBehavior> DamageTemplate;
		TStrongObjectPtr<UTestEventObserverBehavior> ExplodedObserverTemplate;
		TStrongObjectPtr<UTestEventObserverBehavior> CancelledObserverTemplate;
		TStrongObjectPtr<UTestOverheatProtectionBehavior> ProtectionInstance;
		TStrongObjectPtr<UTestOverheatDamageBehavior> DamageInstance;
		TStrongObjectPtr<UTestEventObserverBehavior> ExplodedObserverInstance;
		TStrongObjectPtr<UTestEventObserverBehavior> CancelledObserverInstance;
		int32 DamageCalls = 0;
		int64 LastDamageRequestId = 0;

		UCirrovaVehicleComponent* GetComponent(FCirrovaTestHarness& Harness) const
		{
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
			return IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			FCirrovaTestVehicleSetup Setup = MakeHoverSetup();
			const FTransform Pose(Harness.GetTestOrigin() + FVector(0.0f, 0.0f, 5000.0f));
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(Pose, Setup);
			if (!Vehicle || !Vehicle->GetChassis() || !Vehicle->GetVehicleComponent())
			{
				Fail(TEXT("T133 vehicle spawn failed"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("overheat_behavior"));
			Vehicle->GetChassis()->SetEnableGravity(false);
			Vehicle->ZeroMotion();
			Vehicle->KeepAwake();
			Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
			UCirrovaVehicleComponent* Component = Vehicle->GetVehicleComponent();
			Component->SetPresentationEnabled(false);
			Component->SetGameplayDamageHandler(
				[this](const FCirrovaGameplayDamageRequest& Request)
				{
					++DamageCalls;
					LastDamageRequestId = Request.RequestId;
				});

			UTestObservationProvider* RawProvider =
				NewObject<UTestObservationProvider>(Vehicle, TEXT("T133Provider"));
			RawProvider->TemperatureC = 80.0f;
			Provider.Reset(RawProvider);
			Component->AddGameplayObservationProvider(
				FName(TEXT("T133Provider")),
				RawProvider,
				[RawProvider](FName Key, float& OutValue)
				{
					if (Key != FName(TEXT("Engine.TemperatureC"))) { return false; }
					++RawProvider->QueryCount;
					OutValue = RawProvider->TemperatureC;
					return true;
				}
			);

			UTestOverheatProtectionBehavior* RawProtection =
				NewObject<UTestOverheatProtectionBehavior>(Vehicle);
			RawProtection->BehaviorId = FName(TEXT("Protection"));
			RawProtection->TargetModuleType = FName(TEXT("Engine"));
			RawProtection->TargetModuleStableId = 13300;
			RawProtection->bRequiresPhysicsModule = false;
			RawProtection->Order = 10;
			RawProtection->ClaimedResources = { FName(TEXT("Engine.OverheatGuard")) };
			ProtectionTemplate.Reset(RawProtection);

			UTestOverheatDamageBehavior* RawDamage =
				NewObject<UTestOverheatDamageBehavior>(Vehicle);
			RawDamage->BehaviorId = FName(TEXT("Damage"));
			RawDamage->TargetModuleType = FName(TEXT("Engine"));
			RawDamage->TargetModuleStableId = 13300;
			RawDamage->bRequiresPhysicsModule = false;
			RawDamage->Order = 20;
			DamageTemplate.Reset(RawDamage);

			UTestEventObserverBehavior* RawExploded =
				NewObject<UTestEventObserverBehavior>(Vehicle);
			RawExploded->BehaviorId = FName(TEXT("ObserveExploded"));
			RawExploded->TargetModuleType = FName(TEXT("Engine"));
			RawExploded->TargetModuleStableId = 13300;
			RawExploded->bRequiresPhysicsModule = false;
			RawExploded->Order = 30;
			RawExploded->EventKey = FName(TEXT("Engine.Exploded"));
			ExplodedObserverTemplate.Reset(RawExploded);

			UTestEventObserverBehavior* RawCancelled =
				NewObject<UTestEventObserverBehavior>(Vehicle);
			RawCancelled->BehaviorId = FName(TEXT("ObserveCancelled"));
			RawCancelled->TargetModuleType = FName(TEXT("Engine"));
			RawCancelled->TargetModuleStableId = 13300;
			RawCancelled->bRequiresPhysicsModule = false;
			RawCancelled->Order = 31;
			RawCancelled->EventKey = FName(TEXT("Engine.OverheatCancelled"));
			CancelledObserverTemplate.Reset(RawCancelled);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			UCirrovaVehicleComponent* Component = GetComponent(Harness);
			if (!Component)
			{
				if (Phase == EPhase::Done) { return; }
				Fail(TEXT("T133 lost vehicle component"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				if (Component->GetAppliedModuleRevision() <= 0
					|| Component->GetConfirmedModuleRevision() <= 0
					|| Harness.GetRegisteredVehicleCount() < 1)
				{
					if (Elapsed > 4.0f) { Fail(TEXT("T133 initial revision not ready")); }
					return;
				}
				Component->SetGameplayBehaviorTemplates({
					ProtectionTemplate.Get(),
					DamageTemplate.Get(),
					ExplodedObserverTemplate.Get(),
					CancelledObserverTemplate.Get() });
				Phase = EPhase::ActiveWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ActiveWait)
			{
				UTestOverheatProtectionBehavior* Protection = Cast<UTestOverheatProtectionBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13300, FName(TEXT("Protection"))));
				UTestOverheatDamageBehavior* Damage = Cast<UTestOverheatDamageBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13300, FName(TEXT("Damage"))));
				UTestEventObserverBehavior* Exploded = Cast<UTestEventObserverBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13300, FName(TEXT("ObserveExploded"))));
				UTestEventObserverBehavior* Cancelled = Cast<UTestEventObserverBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13300, FName(TEXT("ObserveCancelled"))));
				if (!Protection || !Damage || !Exploded || !Cancelled
					|| Component->GetGameplayBehaviorInstanceCount() < 4)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T133 behaviors not activated")); }
					return;
				}
				ProtectionInstance.Reset(Protection);
				DamageInstance.Reset(Damage);
				ExplodedObserverInstance.Reset(Exploded);
				CancelledObserverInstance.Reset(Cancelled);
				AddCheck(!Component->IsPresentationEnabled(),
					TEXT("T133 presentation should be disabled for no-presentation gameplay"));
				AddCheck(Component->GetGameplayBehaviorInstanceCount() == 4,
					TEXT("T133 behavior instance count mismatch"));
				AddCheck(Component->GetGameplaySubscriptionCount() == 4,
					TEXT("T133 behavior subscription count mismatch"));
				if (Provider.IsValid()) { Provider->TemperatureC = 120.0f; }
				Phase = EPhase::ProtectedWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ProtectedWait)
			{
				if (Now - PhaseStart < 0.55)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T133 protected wait timed out")); }
					return;
				}
				AddCheck(ProtectionInstance.IsValid() && ProtectionInstance->ConditionCount >= 1,
					TEXT("T133 threshold did not enter protection condition judgement"));
				AddCheck(DamageInstance.IsValid() && DamageInstance->FuseStartedCount >= 1,
					TEXT("T133 overheat damage fuse did not start"));
				AddCheck(DamageInstance.IsValid() && DamageInstance->CancelCount >= 1,
					TEXT("T133 overheat protection did not cancel damage"));
				AddCheck(DamageInstance.IsValid() && !DamageInstance->bExploded
					&& DamageInstance->ExplodedCount == 0,
					TEXT("T133 damage exploded while protection active"));
				AddCheck(DamageCalls == 0, TEXT("T133 project damage called despite protection"));
				AddCheck(ExplodedObserverInstance.IsValid() && ExplodedObserverInstance->ReceivedCount == 0,
					TEXT("T133 exploded event emitted while protected"));
				AddCheck(CancelledObserverInstance.IsValid() && CancelledObserverInstance->ReceivedCount >= 1,
					TEXT("T133 cancelled event not delivered to subscriber"));
				AddCheck(Component->GetGameplayEventCount(FName(TEXT("Engine.Exploded"))) == 0,
					TEXT("T133 exploded event count non-zero while protected"));

				// 移除保护行为，保留损坏/观察行为；不应影响其他行为。
				ProtectionInstance.Reset();
				Component->SetGameplayBehaviorTemplates({
					DamageTemplate.Get(),
					ExplodedObserverTemplate.Get(),
					CancelledObserverTemplate.Get() });
				Phase = EPhase::RemoveWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::RemoveWait)
			{
				UTestOverheatProtectionBehavior* Protection = Cast<UTestOverheatProtectionBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13300, FName(TEXT("Protection"))));
				UTestOverheatDamageBehavior* Damage = Cast<UTestOverheatDamageBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13300, FName(TEXT("Damage"))));
				UTestEventObserverBehavior* Exploded = Cast<UTestEventObserverBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13300, FName(TEXT("ObserveExploded"))));
				if (Protection != nullptr || !Damage || !Exploded)
				{
					if (Now - PhaseStart > 2.0) { Fail(TEXT("T133 removing protection affected other behaviors")); }
					return;
				}
				AddCheck(DamageInstance.Get() == Damage,
					TEXT("T133 damage behavior instance was recreated when protection removed"));
				AddCheck(ExplodedObserverInstance.Get() == Exploded,
					TEXT("T133 observer behavior instance was recreated when protection removed"));
				const FCirrovaGameplayBehaviorTransition Transition = Component->GetLastGameplayBehaviorTransition();
				AddCheck(TransitionContains(Transition.Removed, FName(TEXT("Protection"))),
					TEXT("T133 behavior transition summary missing removed protection"));
				Phase = EPhase::ExplodeWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ExplodeWait)
			{
				if (!DamageInstance.IsValid() || DamageInstance->ExplodedCount == 0)
				{
					if (Now - PhaseStart > 2.5) { Fail(TEXT("T133 unprotected overheat did not explode")); }
					return;
				}
				AddCheck(DamageInstance->ExplodedCount == 1,
					TEXT("T133 damage exploded more than once"));
				AddCheck(DamageCalls == 1 && LastDamageRequestId == UTestOverheatDamageBehavior::ExplosionRequestId,
					TEXT("T133 project damage call count/id mismatch"));
				AddCheck(ExplodedObserverInstance.IsValid() && ExplodedObserverInstance->ReceivedCount == 1,
					TEXT("T133 exploded event not delivered exactly once"));
				AddCheck(ExplodedObserverInstance.IsValid()
					&& ExplodedObserverInstance->LastSourceBehaviorId == FName(TEXT("Damage")),
					TEXT("T133 exploded event source mismatch"));
				AddCheck(Component->GetGameplayEventCount(FName(TEXT("Engine.Exploded"))) == 1,
					TEXT("T133 component exploded event count mismatch"));
				Phase = EPhase::HoldWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::HoldWait)
			{
				if (Now - PhaseStart < 0.45) { return; }
				AddCheck(DamageInstance.IsValid() && DamageInstance->ExplodedCount == 1 && DamageCalls == 1,
					TEXT("T133 explosion repeated while temperature stayed high"));
				AddCheck(ExplodedObserverInstance.IsValid() && ExplodedObserverInstance->ReceivedCount == 1,
					TEXT("T133 exploded event repeated while temperature stayed high"));
				AddCheck(Component->GetGameplayEventCount(FName(TEXT("Engine.Exploded"))) == 1,
					TEXT("T133 component exploded event repeated while temperature stayed high"));
				AddMetric(TEXT("t133_damage_calls"), DamageCalls);
				AddMetric(TEXT("t133_exploded_event_count"),
					Component->GetGameplayEventCount(FName(TEXT("Engine.Exploded"))));
				AddMetric(TEXT("t133_cancelled_event_count"),
					Component->GetGameplayEventCount(FName(TEXT("Engine.OverheatCancelled"))));
				AddMetric(TEXT("t133_provider_queries"), Provider.IsValid() ? Provider->QueryCount : 0);
				Phase = EPhase::Done;
				Complete(TEXT("T133 overheat protection, cancellation and single explosion event passed"));
				return;
			}
		}
	};

#pragma endregion

#pragma region T134 Skipped Revision, Reentrancy and Rebuild Lifecycle

	class FT134RevisionReentrancyScenario final : public FCirrovaTestScenario
	{
	public:
		FT134RevisionReentrancyScenario() : FCirrovaTestScenario(TEXT("T134"), 30.0f) {}

	private:
		enum class EPhase
		{
			Warmup,
			NoModuleWait,
			SkipWait,
			ActivateWait,
			RebuildWait,
			ReentrantWait,
			DestroyWait,
			Done
		};
		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		TStrongObjectPtr<UTestObservationProvider> Provider;
		TStrongObjectPtr<UTestCounterBehavior> CounterTemplate;
		TStrongObjectPtr<UTestReentrantBehavior> ReentrantGraphTemplate;
		TStrongObjectPtr<UTestReentrantBehavior> ReentrantDestroyTemplate;
		TStrongObjectPtr<UTestCounterBehavior> CounterInstance;
		TStrongObjectPtr<UTestReentrantBehavior> ReentrantInstance;
		int64 RevisionBefore = 0;
		int64 RevisionB = 0;
		int64 RevisionC = 0;
		int64 RevisionBeforeGraph = 0;
		int32 ReentrantInstanceSlotBefore = INDEX_NONE;

		static TStrongObjectPtr<UCirrovaModuleGraph> MakeModuleDocument(
			ACirrovaTestVehicle* TestVehicle,
			const FName TypeId,
			const int64 ModuleStableId
		)
		{
			FCirrovaTestModuleConfig Config;
			Config.TypeId = TypeId;
			Config.StableId = ModuleStableId;
			TArray<FCirrovaTestModuleConfig> Configs;
			Configs.Add(Config);
			UCirrovaModuleGraph* Graph = TestVehicle
				? TestVehicle->BuildModuleGraph(Configs)
				: MakeModuleGraphFromConfigs(Configs);
			return TStrongObjectPtr<UCirrovaModuleGraph>(Graph);
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			FCirrovaTestVehicleSetup Setup = MakeHoverSetup();
			const FTransform Pose(Harness.GetTestOrigin() + FVector(0.0f, 0.0f, 5000.0f));
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(Pose, Setup);
			if (!Vehicle || !Vehicle->GetChassis() || !Vehicle->GetVehicleComponent())
			{
				Fail(TEXT("T134 vehicle spawn failed"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("revision_reentrancy"));
			Vehicle->GetChassis()->SetEnableGravity(false);
			Vehicle->ZeroMotion();
			Vehicle->KeepAwake();
			Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
			UCirrovaVehicleComponent* Component = Vehicle->GetVehicleComponent();
			Component->SetPresentationEnabled(false);

			UTestObservationProvider* RawProvider =
				NewObject<UTestObservationProvider>(Vehicle, TEXT("T134Provider"));
			RawProvider->Signal = 1.0f;
			Provider.Reset(RawProvider);
			Component->AddGameplayObservationProvider(
				FName(TEXT("T134Provider")),
				RawProvider,
				[RawProvider](FName Key, float& OutValue)
				{
					if (Key != FName(TEXT("T134.Signal"))) { return false; }
					++RawProvider->QueryCount;
					OutValue = RawProvider->Signal;
					return true;
				}
			);

			UTestCounterBehavior* RawCounter = NewObject<UTestCounterBehavior>(Vehicle);
			RawCounter->BehaviorId = FName(TEXT("ThrusterCounter"));
			RawCounter->TargetModuleType = FName(TEXT("Thruster"));
			RawCounter->TargetModuleStableId = 13401;
			RawCounter->bRequiresPhysicsModule = true;
			RawCounter->Order = 10;
			RawCounter->ObservationKey = FName(TEXT("T134.Signal"));
			CounterTemplate.Reset(RawCounter);

			UTestReentrantBehavior* RawReentrantGraph = NewObject<UTestReentrantBehavior>(Vehicle);
			RawReentrantGraph->BehaviorId = FName(TEXT("ReentrantGraph"));
			RawReentrantGraph->TargetModuleType = FName(TEXT("Engine"));
			RawReentrantGraph->TargetModuleStableId = 13410;
			RawReentrantGraph->bRequiresPhysicsModule = false;
			RawReentrantGraph->Order = 10;
			RawReentrantGraph->Mode = 0;
			RawReentrantGraph->ConfigTag = TEXT("g0");
			RawReentrantGraph->ObservationKey = FName(TEXT("T134.Signal"));
			RawReentrantGraph->GraphModuleStableId = 13420;
			ReentrantGraphTemplate.Reset(RawReentrantGraph);

			UTestReentrantBehavior* RawReentrantDestroy = NewObject<UTestReentrantBehavior>(Vehicle);
			RawReentrantDestroy->BehaviorId = FName(TEXT("ReentrantGraph"));
			RawReentrantDestroy->TargetModuleType = FName(TEXT("Engine"));
			RawReentrantDestroy->TargetModuleStableId = 13410;
			RawReentrantDestroy->bRequiresPhysicsModule = false;
			RawReentrantDestroy->Order = 10;
			RawReentrantDestroy->Mode = 1;
			RawReentrantDestroy->ConfigTag = TEXT("g1");
			RawReentrantDestroy->ObservationKey = FName(TEXT("T134.Signal"));
			RawReentrantDestroy->GraphModuleStableId = 13420;
			ReentrantDestroyTemplate.Reset(RawReentrantDestroy);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;

			if (Phase == EPhase::DestroyWait)
			{
				if (!ReentrantInstance.IsValid() && Component)
				{
					UTestReentrantBehavior* NewInstance = Cast<UTestReentrantBehavior>(
						Component->FindGameplayBehaviorInstance(
							FName(TEXT("Engine")), 13410, FName(TEXT("ReentrantGraph"))));
					if (NewInstance) { ReentrantInstance.Reset(NewInstance); }
				}
				if (ReentrantDestroyTemplate.IsValid()
					&& ReentrantInstance.IsValid()
					&& ReentrantInstance->RequestCount >= 1
					&& !IsValid(Vehicle))
				{
					AddCheck(!ReentrantInstance->bReentered,
						TEXT("T134 destroy request re-entered behavior callback"));
					AddCheck(ReentrantInstance->bRequestResult,
						TEXT("T134 destroy request was not accepted"));
					AddCheck(ReentrantInstance->ReleaseCount >= 1,
						TEXT("T134 behavior not released when actor destroyed"));
					AddMetric(TEXT("t134_reentrant_evaluations"), ReentrantInstance->EvaluateCount);
					Phase = EPhase::Done;
					Complete(TEXT("T134 skipped revision, rebuild lifecycle and non-reentrant callbacks passed"));
					return;
				}
				if (Now - PhaseStart > 4.0)
				{
					Fail(TEXT("T134 destroy request did not destroy actor"));
				}
				return;
			}

			if (!Component)
			{
				if (Phase == EPhase::Done) { return; }
				Fail(TEXT("T134 lost vehicle component"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				if (Component->GetAppliedModuleRevision() <= 0
					|| Component->GetConfirmedModuleRevision() <= 0
					|| Harness.GetRegisteredVehicleCount() < 1)
				{
					if (Elapsed > 4.0f) { Fail(TEXT("T134 initial revision not ready")); }
					return;
				}
				Component->SetGameplayBehaviorTemplates({ CounterTemplate.Get() });
				Phase = EPhase::NoModuleWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::NoModuleWait)
			{
				if (Now - PhaseStart < 0.2)
				{
					if (Now - PhaseStart > 2.0) { Fail(TEXT("T134 missing module wait timed out")); }
					return;
				}
				AddCheck(Component->GetGameplayBehaviorInstanceCount() == 0,
					TEXT("T134 behavior bound to missing module activated without module"));
				FCirrovaGtPlan Plan;
				AddCheck(Component->GetAppliedGtPlan(Plan) && Plan.Behaviors.IsEmpty(),
					TEXT("T134 GT plan retained behavior slot without target module"));
				RevisionBefore = Component->GetConfirmedModuleRevision();
				RevisionB = RevisionBefore + 1;
				RevisionC = RevisionBefore + 2;
				const TStrongObjectPtr<UCirrovaModuleGraph> DocB =
					MakeModuleDocument(Vehicle, FName(TEXT("Thruster")), 13401);
				const TStrongObjectPtr<UCirrovaModuleGraph> DocC =
					MakeModuleDocument(Vehicle, FName(TEXT("Propeller")), 13402);
				FString ErrorB;
				FString ErrorC;
				const bool bAcceptedB = Component->TrySetModuleGraph(DocB.Get(), ErrorB);
				const bool bAcceptedC = Component->TrySetModuleGraph(DocC.Get(), ErrorC);
				AddCheck(bAcceptedB, TEXT("T134 DocB rejected: ") + ErrorB);
				AddCheck(bAcceptedC, TEXT("T134 DocC rejected: ") + ErrorC);
				if (!bAcceptedB || !bAcceptedC) { return; }
				Phase = EPhase::SkipWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::SkipWait)
			{
				const int64 Confirmed = Component->GetConfirmedModuleRevision();
				if (Confirmed < RevisionC)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T134 skipped-revision confirmation timed out")); }
					return;
				}
				AddCheck(Confirmed == RevisionC, TEXT("T134 confirmed revision did not skip B to C"));
				FCirrovaGtPlan PlanB;
				FCirrovaGtPlan PlanC;
				const bool bHasB = Component->GetGtPlanForRevision(RevisionB, PlanB);
				const bool bHasC = Component->GetGtPlanForRevision(RevisionC, PlanC);
				AddCheck(bHasB && PlanHasBehaviorSlot(
						PlanB, FName(TEXT("ThrusterCounter")), FName(TEXT("Thruster")), 13401, 10, true, NAME_None),
					TEXT("T134 skipped revision B GT plan missing behavior slot"));
				AddCheck(bHasC && !PlanHasBehaviorSlot(
						PlanC, FName(TEXT("ThrusterCounter")), NAME_None, 0, 0, true, NAME_None),
					TEXT("T134 revision C GT plan unexpectedly contains skipped B behavior slot"));
				const FCirrovaGameplayBehaviorTransition Transition = Component->GetLastGameplayBehaviorTransition();
				AddCheck(Transition.Revision == static_cast<uint64>(RevisionC)
					&& Transition.Added.IsEmpty() && Transition.Removed.IsEmpty() && Transition.Migrated.IsEmpty(),
					TEXT("T134 skipped revision B created behavior instances/events"));
				AddCheck(Component->GetGameplayBehaviorInstanceCount() == 0,
					TEXT("T134 behavior instance created for skipped revision"));
				AddCheck(Component->FindGameplayBehaviorInstance(
						FName(TEXT("Thruster")), 13401, FName(TEXT("ThrusterCounter"))) == nullptr,
					TEXT("T134 skipped-revision behavior unexpectedly present"));

				const TStrongObjectPtr<UCirrovaModuleGraph> DocD =
					MakeModuleDocument(Vehicle, FName(TEXT("Thruster")), 13401);
				FString ErrorD;
				const bool bAcceptedD = Component->TrySetModuleGraph(DocD.Get(), ErrorD);
				AddCheck(bAcceptedD, TEXT("T134 DocD rejected: ") + ErrorD);
				if (!bAcceptedD) { return; }
				Phase = EPhase::ActivateWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ActivateWait)
			{
				UTestCounterBehavior* Instance = Cast<UTestCounterBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Thruster")), 13401, FName(TEXT("ThrusterCounter"))));
				if (!Instance || Instance->ActivateCount < 1)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T134 behavior did not activate for matching revision")); }
					return;
				}
				CounterInstance.Reset(Instance);
				const FCirrovaGameplayBehaviorTransition Transition = Component->GetLastGameplayBehaviorTransition();
				AddCheck(TransitionContains(Transition.Added, FName(TEXT("ThrusterCounter"))),
					TEXT("T134 matching revision behavior transition missing added"));
				AddCheck(Component->GetGameplayBehaviorInstanceCount() == 1,
					TEXT("T134 matching revision behavior instance count mismatch"));
				AddCheck(Component->GetGameplaySubscriptionCount() == 1,
					TEXT("T134 matching revision subscription count mismatch"));
				FString RebuildError;
				const bool bRebuild = Component->TryRebuildTopology(RebuildError);
				AddCheck(bRebuild, TEXT("T134 topology rebuild failed: ") + RebuildError);
				if (!bRebuild) { return; }
				Phase = EPhase::RebuildWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::RebuildWait)
			{
				UTestCounterBehavior* Instance = Cast<UTestCounterBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Thruster")), 13401, FName(TEXT("ThrusterCounter"))));
				if (!Instance || Instance == CounterInstance.Get() || Instance->ActivateCount < 1)
				{
					if (Now - PhaseStart > 4.0)
					{
						FCirrovaGtPlan Plan;
						Component->GetAppliedGtPlan(Plan);
						Fail(FString::Printf(
							TEXT("T134 behavior not recreated after topology rebuild (instance=%d same=%d activate=%d templates=%d planBehaviors=%d instances=%d)"),
							Instance ? 1 : 0,
							Instance == CounterInstance.Get() ? 1 : 0,
							Instance ? Instance->ActivateCount : -1,
							Component->GetGameplayBehaviorTemplates().Num(),
							Plan.Behaviors.Num(),
							Component->GetGameplayBehaviorInstanceCount()));
					}
					return;
				}
				AddCheck(CounterInstance.IsValid() && CounterInstance->ReleaseCount >= 1,
					TEXT("T134 old behavior instance not released on topology rebuild"));
				AddCheck(Component->GetGameplayBehaviorInstanceCount() == 1,
					TEXT("T134 rebuild duplicated behavior instances"));
				AddCheck(Component->GetGameplaySubscriptionCount() == 1,
					TEXT("T134 rebuild duplicated behavior subscriptions"));
				if (Provider.IsValid()) { Provider->Signal = 2.0f; }
				Phase = EPhase::ReentrantWait;
				PhaseStart = Now;
				ReentrantInstance.Reset();
				Component->SetGameplayBehaviorTemplates({ ReentrantGraphTemplate.Get() });
				RevisionBeforeGraph = Component->GetConfirmedModuleRevision();
				return;
			}

			if (Phase == EPhase::ReentrantWait)
			{
				UTestReentrantBehavior* Instance = Cast<UTestReentrantBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 13410, FName(TEXT("ReentrantGraph"))));
				if (!Instance || Instance->EvaluateCount < 1)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T134 reentrant behavior not evaluated")); }
					return;
				}
				if (ReentrantInstanceSlotBefore == INDEX_NONE)
				{
					ReentrantInstanceSlotBefore = Instance->EvaluateCount;
					ReentrantInstance.Reset(Instance);
				}
				if (Now - PhaseStart < 0.25) { return; }
				const int64 Confirmed = Component->GetConfirmedModuleRevision();
				if (Confirmed <= RevisionBeforeGraph)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T134 deferred module graph change not confirmed")); }
					return;
				}
				AddCheck(!Instance->bReentered, TEXT("T134 module graph change re-entered behavior callback"));
				AddCheck(Instance->RequestCount == 1 && Instance->bRequestResult,
					TEXT("T134 deferred module graph change request not accepted"));
				AddCheck(ReentrantInstance.IsValid() && ReentrantInstance.Get() == Instance,
					TEXT("T134 behavior instance not reused across graph change revision"));
				const FCirrovaGameplayBehaviorTransition Transition = Component->GetLastGameplayBehaviorTransition();
				AddCheck(Transition.Revision == static_cast<uint64>(Confirmed),
					TEXT("T134 behavior transition revision mismatch after graph change"));

				ReentrantInstanceSlotBefore = INDEX_NONE;
				ReentrantInstance.Reset();
				Component->SetGameplayBehaviorTemplates({ ReentrantDestroyTemplate.Get() });
				Phase = EPhase::DestroyWait;
				PhaseStart = Now;
				return;
			}
		}
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateBehaviorScenario(const FString& Name)
{
	if (Name == TEXT("T131")) { return MakeUnique<FT131BehaviorLifecycleScenario>(); }
	if (Name == TEXT("T132")) { return MakeUnique<FT132ActionPrimitivesScenario>(); }
	if (Name == TEXT("T133")) { return MakeUnique<FT133OverheatScenario>(); }
	if (Name == TEXT("T134")) { return MakeUnique<FT134RevisionReentrancyScenario>(); }
	return nullptr;
}
