#include "CirrovaTestScenarios.h"

#include "CirrovaGameplayBehavior.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaPlanRevision.h"
#include "CirrovaTestPumpExample.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleTelemetry.h"
#include "CirrovaVehicleTopology.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
#pragma region Shared Scenario Helpers

	FCirrovaPlanModuleRef MakePlanModuleRef(const TCHAR* TypeName, const int64 StableId)
	{
		FCirrovaPlanModuleRef Ref;
		Ref.TypeId = FName(TypeName);
		Ref.StableId = StableId;
		return Ref;
	}

	FCirrovaPlanRevisionLayout MakePlanLayout(
		const uint64 Revision,
		const uint64 LayoutId,
		TArray<FCirrovaPlanModuleRef> Modules
	)
	{
		FCirrovaPlanRevisionLayout Layout;
		Layout.Revision = Revision;
		Layout.LayoutId = LayoutId;
		Layout.Modules = MoveTemp(Modules);
		Layout.GtPlan.Revision = Revision;
		Layout.GtPlan.LayoutId = LayoutId;
		return Layout;
	}

	bool LayoutHasBehaviorSlot(const FCirrovaPlanRevisionLayout* Layout, const FName BehaviorId)
	{
		if (!Layout) { return false; }
		for (const FCirrovaGtBehaviorSlot& Slot : Layout->GtPlan.Behaviors)
		{
			if (Slot.BehaviorId == BehaviorId) { return true; }
		}
		return false;
	}

	bool HasModuleRef(const TArray<FCirrovaPlanModuleRef>& Refs, const FName TypeId, const int64 StableId)
	{
		for (const FCirrovaPlanModuleRef& Ref : Refs)
		{
			if (Ref.TypeId == TypeId && Ref.StableId == StableId) { return true; }
		}
		return false;
	}

	constexpr float PumpTargetOmegaRadPerSec = 125.663706f;
	constexpr float M8TankCapacityM3 = 0.02f;
	constexpr float MaxTankGrantPerPumpPerWindowM3 = 0.01f;

	FCirrovaGraphModule MakePumpGraphModule(
		const int64 StableId,
		const float PressureDeltaPa,
		const float DisplacementM3PerRev = 5.0e-5f,
		const float VolumetricEfficiency = 1.0f,
		const float MechanicalEfficiency = 1.0f
	)
	{
		FCirrovaGraphModule Module;
		Module.StableId = StableId;
		Module.TypeId = FName(TEXT("Pump"));
		Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
		Module.LocalTransform = FTransform::Identity;
		Module.Parameters.Add(FName(TEXT("DisplacementM3PerRev")), DisplacementM3PerRev);
		Module.Parameters.Add(FName(TEXT("PressureDeltaPa")), PressureDeltaPa);
		Module.Parameters.Add(FName(TEXT("VolumetricEfficiency")), VolumetricEfficiency);
		Module.Parameters.Add(FName(TEXT("MechanicalEfficiency")), MechanicalEfficiency);
		return Module;
	}

	FCirrovaGraphModule MakeGovernorGraphModule(
		const int64 StableId,
		const float TargetOmegaRadPerSec,
		const float ProportionalGain,
		const float IntegralGain,
		const float MaxTorqueNm
	)
	{
		FCirrovaGraphModule Module;
		Module.StableId = StableId;
		Module.TypeId = FName(TEXT("PumpGovernor"));
		Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
		Module.LocalTransform = FTransform::Identity;
		Module.Parameters.Add(FName(TEXT("TargetOmegaRadPerSec")), TargetOmegaRadPerSec);
		Module.Parameters.Add(FName(TEXT("MaxTorqueNm")), MaxTorqueNm);
		Module.Parameters.Add(FName(TEXT("ProportionalGain")), ProportionalGain);
		Module.Parameters.Add(FName(TEXT("IntegralGain")), IntegralGain);
		return Module;
	}

	void AddSource(FCirrovaModuleGraphDocument& Doc, const int64 StableId, const FName Channel)
	{
		FCirrovaGraphSource& Source = Doc.Sources.AddDefaulted_GetRef();
		Source.StableId = StableId;
		Source.Channel = Channel;
	}

	void AddAnchor(FCirrovaModuleGraphDocument& Doc, const int64 StableId, const FName Anchor)
	{
		FCirrovaGraphAnchor& Entry = Doc.Anchors.AddDefaulted_GetRef();
		Entry.StableId = StableId;
		Entry.Anchor = Anchor;
	}

	void AddEdge(
		FCirrovaModuleGraphDocument& Doc,
		const int64 EdgeId,
		const int64 SourceNodeId,
		const FName SourcePort,
		const int64 TargetNodeId,
		const FName TargetPort
	)
	{
		FCirrovaGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
		Edge.StableId = EdgeId;
		Edge.Source.NodeId = SourceNodeId;
		Edge.Source.Port = SourcePort;
		Edge.Target.NodeId = TargetNodeId;
		Edge.Target.Port = TargetPort;
	}

	FCirrovaModuleGraphDocument MakeSinglePumpDocument(
		const int64 AssemblyId,
		const int64 PumpId,
		const float PressureDeltaPa,
		const FName SourceChannel
	)
	{
		const int64 GovernorId = PumpId + 1;
		FCirrovaModuleGraphDocument Doc;
		Doc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
		Doc.AssemblyId = AssemblyId;
		AddSource(Doc, 1, SourceChannel);
		AddAnchor(Doc, 101, FName(TEXT("Pto1")));
		AddAnchor(Doc, 102, FName(TEXT("Pto2")));
		Doc.Modules.Add(MakePumpGraphModule(PumpId, PressureDeltaPa));
		Doc.Modules.Add(MakeGovernorGraphModule(
			GovernorId, PumpTargetOmegaRadPerSec, 20.0f, 5.0f, 100.0f));
		AddEdge(Doc, 1, 1, CirrovaModuleGraph::SourcePort, PumpId, FName(TEXT("Trigger")));
		AddEdge(Doc, 2, 101, CirrovaModuleGraph::ShaftPort, PumpId, FName(TEXT("Shaft")));
		AddEdge(Doc, 3, 102, CirrovaModuleGraph::ShaftPort, GovernorId, FName(TEXT("Shaft")));
		return Doc;
	}

	ACirrovaTestVehicle* SpawnPumpVehicle(
		FCirrovaTestHarness& Harness,
		const FVector& HorizontalOffset
	)
	{
		FCirrovaTestVehicleSetup Setup;
		Setup.bEnableAerodynamics = false;
		Setup.bUseNativeSuspension = false;
		Setup.ChassisMassKg = 1000.0f;
		Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
		{
			Vehicle.bUseMotor = true;
			Vehicle.MotorMaxTorque = 0.0f;
			Vehicle.MotorMaxRPM = 6000.0f;
			Vehicle.MotorInertia = 0.5f;
			Vehicle.bUseClutch = false;
			Vehicle.bUseEngineBrakingCurve = false;
			Vehicle.bEnableAerodynamics = false;
		};
		const FTransform Pose(Harness.GetTestOrigin() + HorizontalOffset + FVector(0.0f, 0.0f, 5000.0f));
		ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
		if (Rig)
		{
			if (UPrimitiveComponent* Chassis = Rig->GetChassis())
			{
				Chassis->SetEnableGravity(false);
			}
			Rig->ZeroMotion();
			Rig->KeepAwake();
			Rig->SetInputs(0.0f, 0.0f, 0.0f, 0);
		}
		return Rig;
	}

	UTestTankOwner* CreateTankOwner(AActor* Outer, const float CapacityM3, const TCHAR* Name)
	{
		UTestTankOwner* Tank = NewObject<UTestTankOwner>(Outer, Name);
		if (Tank) { Tank->Initialize(CapacityM3); }
		return Tank;
	}

	UTestPumpTankManagerBehavior* CreateManagerTemplate(
		AActor* Outer,
		UTestTankOwner* Tank,
		const TArray<int64>& PumpStableIds,
		const TArray<FName>& PumpEnableChannels,
		const float MaxPerPumpPerWindowM3
	)
	{
		UTestPumpTankManagerBehavior* Manager = NewObject<UTestPumpTankManagerBehavior>(Outer);
		if (!Manager) { return nullptr; }
		Manager->BehaviorId = FName(TEXT("PumpTankManager"));
		Manager->TargetModuleType = FName(TEXT("PumpTankManagerScope"));
		Manager->TargetModuleStableId = 0;
		Manager->Order = 0;
		Manager->bRequiresPhysicsModule = false;
		Manager->RequiredCapabilities = 0;
		Manager->TankOwner = Tank;
		Manager->PumpStableIds = PumpStableIds;
		Manager->PumpEnableChannels = PumpEnableChannels;
		Manager->MaxPerPumpPerWindowM3 = MaxPerPumpPerWindowM3;
		return Manager;
	}

	bool ReadValidOutput(
		UCirrovaVehicleComponent* Component,
		const int64 StableId,
		const TCHAR* Key,
		FCirrovaModuleOutputValue& OutValue
	)
	{
		if (!Component) { return false; }
		FCirrovaModuleOutputValue Value;
		if (!Component->TryGetModuleOutputValue(StableId, FName(Key), Value)) { return false; }
		if (!Value.bValid) { return false; }
		OutValue = Value;
		return true;
	}

	bool IsTelemetryFinite(const FCirrovaVehicleTelemetry& Telemetry)
	{
		return Telemetry.bValid
			&& FMath::IsFinite(Telemetry.SpeedKmh)
			&& FMath::IsFinite(Telemetry.SpeedMph)
			&& FMath::IsFinite(Telemetry.EngineRPM)
			&& FMath::IsFinite(Telemetry.EngineMaxRPM)
			&& FMath::IsFinite(Telemetry.EngineRPMRatio)
			&& FMath::IsFinite(Telemetry.EngineTorque)
			&& FMath::IsFinite(Telemetry.ClutchEngagement)
			&& FMath::IsFinite(Telemetry.TCSModulation);
	}

#pragma endregion

#pragma region T145 Plan Revision, Prediction Capability Boundary and Ledger Idempotency

	class FT145PlanRevisionLedgerScenario final : public FCirrovaTestScenario
	{
	public:
		FT145PlanRevisionLedgerScenario() : FCirrovaTestScenario(TEXT("T145"), 10.0f) {}

	private:
		void CheckPlanRevisions()
		{
			FCirrovaPlanRevisionHistory History;
			History.SetCapacity(4);

			const FCirrovaPlanRevisionLayout Layout1 = MakePlanLayout(1, 100, {
				MakePlanModuleRef(TEXT("Engine"), 51),
				MakePlanModuleRef(TEXT("Wheel"), 52)
			});
			const FCirrovaPlanRevisionLayout Layout2 = MakePlanLayout(2, 200, {
				MakePlanModuleRef(TEXT("Engine"), 51),
				MakePlanModuleRef(TEXT("Wheel"), 52),
				MakePlanModuleRef(TEXT("Pump"), 53)
			});
			const FCirrovaPlanRevisionLayout Layout3 = MakePlanLayout(3, 300, {
				MakePlanModuleRef(TEXT("Engine"), 51),
				MakePlanModuleRef(TEXT("Wheel"), 52)
			});

			History.Register(Layout1);
			History.Register(Layout2);
			History.Register(Layout3);
			AddCheck(History.Num() == 3, TEXT("T145 register did not retain three revision layouts"));

			const FCirrovaPlanRevisionLayout* Found1 = History.Find(1);
			const FCirrovaPlanRevisionLayout* Found2 = History.Find(2);
			const FCirrovaPlanRevisionLayout* Found3 = History.Find(3);
			AddCheck(Found1 && Found1->Revision == 1 && Found1->LayoutId == 100 && Found1->Modules.Num() == 2,
				TEXT("T145 revision 1 layout lookup mismatch"));
			AddCheck(Found2 && Found2->Revision == 2 && Found2->LayoutId == 200 && Found2->Modules.Num() == 3,
				TEXT("T145 revision 2 layout lookup mismatch"));
			AddCheck(Found3 && Found3->Revision == 3 && Found3->LayoutId == 300 && Found3->Modules.Num() == 2,
				TEXT("T145 revision 3 layout lookup mismatch"));
			AddCheck(History.Find(99) == nullptr, TEXT("T145 unknown revision should not resolve"));

			History.Register(Layout2);
			AddCheck(History.Num() == 3, TEXT("T145 duplicate register for same revision added a new entry"));
			const FCirrovaPlanRevisionLayout* Duplicate2 = History.Find(2);
			AddCheck(Duplicate2 && Duplicate2->LayoutId == 200 && Duplicate2->Modules.Num() == 3,
				TEXT("T145 duplicate register corrupted revision 2 layout"));

			const FName PumpBehaviorId(TEXT("T145PumpBehavior"));
			const FName PureGtBehaviorId(TEXT("T145PureGtBehavior"));
			FCirrovaGtBehaviorSlot PumpSlot;
			PumpSlot.BehaviorId = PumpBehaviorId;
			PumpSlot.TemplateId = FName(TEXT("T146ManagerTemplate"));
			PumpSlot.ModuleType = FName(TEXT("Pump"));
			PumpSlot.ModuleStableId = 53;
			PumpSlot.Order = 10;
			PumpSlot.bRequiresPhysicsModule = true;
			FCirrovaGtBehaviorSlot PureGtSlot;
			PureGtSlot.BehaviorId = PureGtBehaviorId;
			PureGtSlot.TemplateId = FName(TEXT("T146ManagerTemplate"));
			PureGtSlot.ModuleType = FName(TEXT("PumpTankManagerScope"));
			PureGtSlot.ModuleStableId = 0;
			PureGtSlot.Order = 0;
			PureGtSlot.bRequiresPhysicsModule = false;
			History.UpdateBehaviors({ PumpSlot, PureGtSlot });

			const FCirrovaPlanRevisionLayout* Behavior1 = History.Find(1);
			const FCirrovaPlanRevisionLayout* Behavior2 = History.Find(2);
			const FCirrovaPlanRevisionLayout* Behavior3 = History.Find(3);
			AddCheck(Behavior1 && Behavior1->GtPlan.Behaviors.Num() == 1
				&& LayoutHasBehaviorSlot(Behavior1, PureGtBehaviorId)
				&& !LayoutHasBehaviorSlot(Behavior1, PumpBehaviorId),
				TEXT("T145 behavior filtering failed for revision 1 (no Pump module)"));
			AddCheck(Behavior2 && Behavior2->GtPlan.Behaviors.Num() == 2
				&& LayoutHasBehaviorSlot(Behavior2, PureGtBehaviorId)
				&& LayoutHasBehaviorSlot(Behavior2, PumpBehaviorId),
				TEXT("T145 behavior filtering failed for revision 2 (Pump module present)"));
			AddCheck(Behavior3 && Behavior3->GtPlan.Behaviors.Num() == 1
				&& LayoutHasBehaviorSlot(Behavior3, PureGtBehaviorId)
				&& !LayoutHasBehaviorSlot(Behavior3, PumpBehaviorId),
				TEXT("T145 behavior filtering failed for revision 3 (no Pump module)"));
			AddCheck(Behavior1 && Behavior1->GtPlan.Revision == 1 && Behavior1->GtPlan.LayoutId == 100
				&& Behavior2 && Behavior2->GtPlan.Revision == 2 && Behavior2->GtPlan.LayoutId == 200
				&& Behavior3 && Behavior3->GtPlan.Revision == 3 && Behavior3->GtPlan.LayoutId == 300,
				TEXT("T145 behavior update changed GT plan revision/layout identity"));

			FCirrovaGtPresentationEntry PresentationEntry;
			PresentationEntry.BindingIndex = 0;
			PresentationEntry.BindingName = FName(TEXT("T145PumpPresentation"));
			PresentationEntry.RoleName = FName(TEXT("PumpRole"));
			PresentationEntry.Source = 1;
			PresentationEntry.TargetKind = 2;
			PresentationEntry.bEnabled = false;
			History.UpdatePresentation({ PresentationEntry });

			const FCirrovaPlanRevisionLayout* Presentation1 = History.Find(1);
			const FCirrovaPlanRevisionLayout* Presentation2 = History.Find(2);
			const FCirrovaPlanRevisionLayout* Presentation3 = History.Find(3);
			const auto HasUpdatedPresentation = [&PresentationEntry](const FCirrovaPlanRevisionLayout* Layout)
			{
				return Layout
					&& Layout->GtPlan.Revision == Layout->Revision
					&& Layout->GtPlan.LayoutId == Layout->LayoutId
					&& Layout->GtPlan.Presentation.Num() == 1
					&& Layout->GtPlan.Presentation[0].BindingName == PresentationEntry.BindingName
					&& Layout->GtPlan.Presentation[0].bEnabled == PresentationEntry.bEnabled;
			};
			AddCheck(HasUpdatedPresentation(Presentation1)
				&& HasUpdatedPresentation(Presentation2)
				&& HasUpdatedPresentation(Presentation3),
				TEXT("T145 presentation summary update did not reach all retained layouts"));

			FCirrovaPlanTransition FirstTransition;
			const bool bFirstConfirmed = History.Confirm(1, 100, FirstTransition);
			AddCheck(bFirstConfirmed, TEXT("T145 first confirmation of revision 1 failed"));
			AddCheck(FirstTransition.bFirstConfirmation
				&& FirstTransition.PreviousRevision == 0
				&& FirstTransition.NewRevision == 1
				&& FirstTransition.LayoutId == 100
				&& FirstTransition.Added.IsEmpty()
				&& FirstTransition.Removed.IsEmpty(),
				TEXT("T145 first confirmation transition fields mismatch"));
			AddCheck(History.HasConfirmation()
				&& History.GetConfirmedRevision() == 1
				&& History.GetConfirmedLayoutId() == 100,
				TEXT("T145 history confirmed revision/layout mismatch after first confirmation"));

			FCirrovaPlanTransition RepeatedTransition;
			AddCheck(!History.Confirm(1, 100, RepeatedTransition)
				&& History.GetConfirmedRevision() == 1
				&& History.GetConfirmedLayoutId() == 100,
				TEXT("T145 repeated confirmation of revision 1 should fail"));

			FCirrovaPlanTransition UnknownTransition;
			AddCheck(!History.Confirm(99, 999, UnknownTransition)
				&& History.GetConfirmedRevision() == 1,
				TEXT("T145 confirmation of unregistered revision 99 should fail"));

			FCirrovaPlanTransition SkipTransition;
			const bool bSkippedConfirmed = History.Confirm(3, 300, SkipTransition);
			AddCheck(bSkippedConfirmed, TEXT("T145 confirmation of revision 3 skipping revision 2 failed"));
			AddCheck(SkipTransition.PreviousRevision == 1
				&& SkipTransition.NewRevision == 3
				&& SkipTransition.LayoutId == 300
				&& !SkipTransition.bFirstConfirmation,
				TEXT("T145 skip transition revision/layout mismatch"));
			AddCheck(SkipTransition.Added.IsEmpty() && SkipTransition.Removed.IsEmpty(),
				TEXT("T145 skip transition should have no module add/remove because rev1 and rev3 share module identities"));
			AddCheck(!HasModuleRef(SkipTransition.Added, FName(TEXT("Pump")), 53)
				&& !HasModuleRef(SkipTransition.Removed, FName(TEXT("Pump")), 53),
				TEXT("T145 skipped revision 2 produced a Pump 53 transition event"));

			const FCirrovaPlanRevisionLayout* OldRevision2 = History.Find(2);
			AddCheck(OldRevision2 && OldRevision2->Revision == 2 && OldRevision2->LayoutId == 200
				&& OldRevision2->Modules.Num() == 3,
				TEXT("T145 skipped revision 2 layout was not retained for lookup"));
			AddCheck(History.GetConfirmedRevision() == 3 && History.GetConfirmedLayoutId() == 300,
				TEXT("T145 confirmed state after skip mismatch"));

			FCirrovaPlanTransition Earlier1;
			FCirrovaPlanTransition Earlier2;
			AddCheck(!History.Confirm(1, 100, Earlier1) && !History.Confirm(2, 200, Earlier2)
				&& History.GetConfirmedRevision() == 3,
				TEXT("T145 confirming earlier/equal revisions after revision 3 should fail"));

			int32 StaleChecks = 0;
			int32 StaleFlagged = 0;
			const auto ExpectStale = [this, &History, &StaleChecks, &StaleFlagged](
				const bool bExpectedStale,
				const uint64 Revision,
				const uint64 OutputLayoutId,
				const uint64 ActiveLayoutId,
				const TCHAR* Label)
			{
				++StaleChecks;
				const bool bStale = History.IsStaleOutput(Revision, OutputLayoutId, ActiveLayoutId);
				if (bStale) { ++StaleFlagged; }
				AddCheck(bStale == bExpectedStale,
					FString::Printf(TEXT("T145 stale check '%s' expected=%d actual=%d"),
						Label, bExpectedStale ? 1 : 0, bStale ? 1 : 0));
			};
			ExpectStale(true, 2, 200, 300, TEXT("older_revision_2"));
			ExpectStale(true, 3, 100, 300, TEXT("layout_mismatch"));
			ExpectStale(false, 3, 300, 300, TEXT("current_confirmed"));
			ExpectStale(true, 0, 300, 300, TEXT("zero_revision"));
			ExpectStale(true, 99, 300, 300, TEXT("unregistered_revision"));

			const FCirrovaPlanRevisionLayout* Final1 = History.Find(1);
			const FCirrovaPlanRevisionLayout* Final2 = History.Find(2);
			const FCirrovaPlanRevisionLayout* Final3 = History.Find(3);
			bool bStableModuleRefs = false;
			int32 DistinctLayoutIds = 0;
			if (Final1 && Final2 && Final3 && Final1->Modules.Num() == 2
				&& Final2->Modules.Num() == 3 && Final3->Modules.Num() == 2)
			{
				const FCirrovaPlanModuleRef EngineRef = MakePlanModuleRef(TEXT("Engine"), 51);
				const FCirrovaPlanModuleRef WheelRef = MakePlanModuleRef(TEXT("Wheel"), 52);
				bStableModuleRefs = Final1->Modules[0] == EngineRef
					&& Final2->Modules[0] == EngineRef
					&& Final3->Modules[0] == EngineRef
					&& Final1->Modules[1] == WheelRef
					&& Final2->Modules[1] == WheelRef
					&& Final3->Modules[1] == WheelRef
					&& Final2->Modules[2] == MakePlanModuleRef(TEXT("Pump"), 53);
				TSet<uint64> UniqueLayoutIds;
				UniqueLayoutIds.Add(Final1->LayoutId);
				UniqueLayoutIds.Add(Final2->LayoutId);
				UniqueLayoutIds.Add(Final3->LayoutId);
				DistinctLayoutIds = UniqueLayoutIds.Num();
			}
			AddCheck(bStableModuleRefs,
				TEXT("T145 module (TypeId,StableId) identity did not stay stable across revisions"));
			AddCheck(DistinctLayoutIds == 3,
				TEXT("T145 layout ids were not distinct across the three revisions"));

			AddMetric(TEXT("t145_modulerefs_stable"), bStableModuleRefs ? 1.0 : 0.0);
			AddMetric(TEXT("t145_layout_ids"), static_cast<double>(DistinctLayoutIds));
			AddMetric(TEXT("t145_stale_checks"), static_cast<double>(StaleChecks));
			AddMetric(TEXT("t145_stale_flagged"), static_cast<double>(StaleFlagged));
			AddMetric(TEXT("t145_confirmed_revision"), static_cast<double>(History.GetConfirmedRevision()));
		}

		void CheckPredictionCapability()
		{
			const uint32 AllCaps = CirrovaGameplayCapability::All;
			const uint32 ExpectedAll = CirrovaGameplayCapability::Observation
				| CirrovaGameplayCapability::ContinuousControl
				| CirrovaGameplayCapability::DiscreteAction
				| CirrovaGameplayCapability::ProjectCall
				| CirrovaGameplayCapability::RadialDamage
				| CirrovaGameplayCapability::RadialImpulse
				| CirrovaGameplayCapability::PredictionCompatible;
			AddCheck(AllCaps == ExpectedAll, TEXT("T145 capability All mask mismatch"));
			AddCheck(CirrovaGameplayCapability::PredictionCompatible == (1u << 6)
				&& (AllCaps & CirrovaGameplayCapability::PredictionCompatible) != 0,
				TEXT("T145 PredictionCompatible reserved bit mismatch"));

			const FString CapabilityText = CirrovaGameplayCapability::DescribeCapabilities(AllCaps);
			const FString MissingText = CirrovaGameplayCapability::DescribeMissingCapabilities(
				CirrovaGameplayCapability::PredictionCompatible,
				CirrovaGameplayCapability::Observation | CirrovaGameplayCapability::ContinuousControl);
			AddCheck(CapabilityText.Contains(TEXT("PredictionCompatible")),
				TEXT("T145 DescribeCapabilities missing PredictionCompatible text"));
			AddCheck(MissingText.Contains(TEXT("PredictionCompatible")),
				TEXT("T145 DescribeMissingCapabilities missing PredictionCompatible text"));
			AddCheck(CirrovaGameplayCapability::DescribeCapabilities(0u) == TEXT("None"),
				TEXT("T145 empty capability description should be None"));
			AddCheck(CirrovaGameplayCapability::DescribeMissingCapabilities(AllCaps, AllCaps) == TEXT("None"),
				TEXT("T145 no-missing capability description should be None"));
			// 当前宿主行为可用能力不包含 PredictionCompatible（未接入网络协议通道）；仅以文本/指标记录边界。
			AddMetric(TEXT("t145_prediction_capability_text"), static_cast<double>(CapabilityText.Len()));
		}

		void CheckLedgerIdempotency()
		{
			const auto Approx = [](const float A, const float B, const float Tolerance = 1.0e-6f)
			{
				return FMath::Abs(A - B) <= Tolerance;
			};
			const auto MakeProduction = [](const int64 PumpId, const float VolumeM3)
			{
				CirrovaTestPump::FPumpProduction Production;
				Production.PumpStableId = PumpId;
				Production.VolumeM3 = VolumeM3;
				return Production;
			};

			CirrovaTestPump::FCirrovaPumpTankOwner Ledger;
			Ledger.Reset(0.01f);

			TArray<CirrovaTestPump::FPumpProduction> Window1;
			TArray<CirrovaTestPump::FPumpProduction> Window2;
			TArray<CirrovaTestPump::FPumpProduction> Window3;
			Window1.Add(MakeProduction(701, 0.002f));
			Window2.Add(MakeProduction(701, 0.002f));
			Window3.Add(MakeProduction(701, 0.002f));

			CirrovaTestPump::EIntervalResult Outcome = CirrovaTestPump::EIntervalResult::Invalid;
			CirrovaTestPump::FWindowSettlement Settlement =
				Ledger.CommitWindow(3, Window3, &Outcome);
			AddCheck(Outcome == CirrovaTestPump::EIntervalResult::Buffered
				&& Approx(Ledger.GetStoredM3(), 0.0f, 1.0e-7f)
				&& Ledger.GetBufferedWindowCount() == 1
				&& Ledger.GetCommittedWindowCount() == 0
				&& Ledger.GetConfirmedWindowId() == 0,
				TEXT("T145 out-of-order window 3 was not buffered without side effects"));
			AddCheck(!Settlement.bApplied && !Settlement.bAlreadyApplied,
				TEXT("T145 buffered settlement flags mismatch"));

			Outcome = CirrovaTestPump::EIntervalResult::Invalid;
			Settlement = Ledger.CommitWindow(1, Window1, &Outcome);
			AddCheck(Outcome == CirrovaTestPump::EIntervalResult::Applied
				&& Approx(Ledger.GetStoredM3(), 0.002f)
				&& Ledger.GetConfirmedWindowId() == 1
				&& Ledger.GetCommittedWindowCount() == 1,
				TEXT("T145 window 1 was not applied in order"));

			Outcome = CirrovaTestPump::EIntervalResult::Invalid;
			Settlement = Ledger.CommitWindow(2, Window2, &Outcome);
			AddCheck(Outcome == CirrovaTestPump::EIntervalResult::Applied
				&& Approx(Ledger.GetStoredM3(), 0.006f)
				&& Approx(Ledger.GetTotalAdmittedM3(), 0.006f)
				&& Ledger.GetConfirmedWindowId() == 3
				&& Ledger.GetCommittedWindowCount() == 3
				&& Ledger.GetBufferedWindowCount() == 0,
				TEXT("T145 window 2 did not drain pending window 3 correctly"));

			const float StoredBeforeDuplicate = Ledger.GetStoredM3();
			const uint64 ConfirmedBeforeDuplicate = Ledger.GetConfirmedWindowId();
			const float AdmittedBeforeDuplicate = Ledger.GetTotalAdmittedM3();
			Outcome = CirrovaTestPump::EIntervalResult::Invalid;
			Settlement = Ledger.CommitWindow(1, Window1, &Outcome);
			AddCheck(Outcome == CirrovaTestPump::EIntervalResult::Duplicate
				&& Settlement.bAlreadyApplied && !Settlement.bApplied,
				TEXT("T145 duplicate window 1 was not reported as Duplicate"));
			AddCheck(Approx(Ledger.GetStoredM3(), StoredBeforeDuplicate, 1.0e-7f)
				&& Ledger.GetConfirmedWindowId() == ConfirmedBeforeDuplicate
				&& Approx(Ledger.GetTotalAdmittedM3(), AdmittedBeforeDuplicate, 1.0e-7f),
				TEXT("T145 duplicate window 1 changed stored/confirmed/admitted state"));
			AddCheck(Ledger.CommitProducedVolume(2, 0.002f) == CirrovaTestPump::EIntervalResult::Duplicate
				&& Approx(Ledger.GetStoredM3(), StoredBeforeDuplicate, 1.0e-7f),
				TEXT("T145 resending same interval via CommitProducedVolume double-counted"));

			const float StoredBeforeExtract = Ledger.GetStoredM3();
			const CirrovaTestPump::FExtractionReceipt FirstExtract = Ledger.Extract(14601, 0.0015f);
			AddCheck(FirstExtract.bAccepted && !FirstExtract.bAlreadyApplied
				&& FirstExtract.RequestId == 14601
				&& Approx(FirstExtract.DispensedM3, 0.0015f)
				&& Approx(FirstExtract.RemainingM3, StoredBeforeExtract - 0.0015f),
				TEXT("T145 first extraction receipt mismatch"));
			const CirrovaTestPump::FExtractionReceipt ReplayExtract = Ledger.Extract(14601, 0.0015f);
			AddCheck(ReplayExtract.bAlreadyApplied
				&& ReplayExtract.RequestId == 14601
				&& Approx(ReplayExtract.DispensedM3, FirstExtract.DispensedM3)
				&& Approx(ReplayExtract.RemainingM3, FirstExtract.RemainingM3),
				TEXT("T145 extraction replay did not return identical dispense/remaining"));
			AddCheck(Approx(Ledger.GetStoredM3(), StoredBeforeExtract - 0.0015f)
				&& Approx(Ledger.GetTotalExtractedM3(), 0.0015f),
				TEXT("T145 duplicate extraction deducted stock a second time"));

			const float StoredForConservation = Ledger.GetStoredM3();
			const float ExtractedForConservation = Ledger.GetTotalExtractedM3();
			const float AdmittedForConservation = Ledger.GetTotalAdmittedM3();
			AddCheck(Approx(
				Ledger.GetStoredM3() + Ledger.GetTotalExtractedM3() + Ledger.GetBypassedM3(),
				Ledger.GetTotalAdmittedM3(),
				1.0e-6f),
				TEXT("T145 stored+extracted+bypassed conservation mismatch"));

			// 业务代次语义：新业务代次重置窗口游标/库存/回执；新代次同窗口首次 Applied，重复提交 Duplicate。
			Ledger.SetBusinessGeneration(2);
			AddCheck(Ledger.GetBusinessGeneration() == 2
				&& Approx(Ledger.GetStoredM3(), 0.0f, 1.0e-7f)
				&& Approx(Ledger.GetTotalAdmittedM3(), 0.0f, 1.0e-7f)
				&& Approx(Ledger.GetTotalExtractedM3(), 0.0f, 1.0e-7f)
				&& Ledger.GetConfirmedWindowId() == 0
				&& Ledger.GetNextWindowId() == 1
				&& Ledger.GetCommittedWindowCount() == 0,
				TEXT("T145 business generation reset did not clear windows/stock"));
			CirrovaTestPump::FWindowSettlement OldGenerationSettlement;
			AddCheck(!Ledger.TryGetCommittedWindow(1, OldGenerationSettlement),
				TEXT("T145 old generation committed window survived generation reset"));
			AddCheck(Ledger.CommitProducedVolume(1, 0.002f) == CirrovaTestPump::EIntervalResult::Applied
				&& Approx(Ledger.GetStoredM3(), 0.002f),
				TEXT("T145 new generation window 1 was not applied once"));
			AddCheck(Ledger.CommitProducedVolume(1, 0.002f) == CirrovaTestPump::EIntervalResult::Duplicate
				&& Approx(Ledger.GetStoredM3(), 0.002f),
				TEXT("T145 new generation duplicate window 1 double-counted"));

			FString SettlementError;
			AddCheck(!Ledger.SetNetworkSettlementEnabled(true, &SettlementError)
				&& !SettlementError.IsEmpty(),
				TEXT("T145 network settlement enable should be rejected with explanation"));
			AddCheck(!Ledger.IsNetworkSettlementEnabled(),
				TEXT("T145 network settlement should remain disabled"));
			AddCheck(Ledger.SetNetworkSettlementEnabled(false, &SettlementError)
				&& SettlementError.IsEmpty(),
				TEXT("T145 network settlement disable should succeed cleanly"));

			AddMetric(TEXT("t145_ledger_windows_committed"), 3.0);
			AddMetric(TEXT("t145_ledger_stored_m3"), StoredForConservation);
			AddMetric(TEXT("t145_ledger_extracted_m3"), ExtractedForConservation);
			AddMetric(TEXT("t145_ledger_admitted_m3"), AdmittedForConservation);
			AddMetric(TEXT("t145_ledger_generation"), static_cast<double>(Ledger.GetBusinessGeneration()));
			AddMetric(TEXT("t145_ledger_network_rejected"), 1.0);
			AddMetric(TEXT("t145_ledger_extract_replay"), 1.0);
		}

	protected:
		void OnBegin(FCirrovaTestHarness&) override
		{
			CheckPlanRevisions();
			CheckPredictionCapability();
			CheckLedgerIdempotency();
			// 伤害/请求去重集成由既有 T132/T133 headless 场景覆盖，本场景保持纯 C++ 账本/修订确定性验证。
			Complete(TEXT("T145 plan revision identity, prediction capability boundary and ledger idempotency passed"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T146 Mid-Run Vehicle Join, Cross-Revision Reconnect and Presentation-Free Continuity

	class FT146JoinRevisionScenario final : public FCirrovaTestScenario
	{
	public:
		FT146JoinRevisionScenario() : FCirrovaTestScenario(TEXT("T146"), 40.0f) {}

	private:
		enum class EPhase
		{
			WarmupA,
			AcceptA,
			ProduceA,
			SpawnB,
			WarmupB,
			AcceptB,
			ProduceB,
			AcceptRevision,
			VerifyRevision,
			Done,
		};

		static constexpr int64 AssemblyAId = 14600;
		static constexpr int64 PumpAId = 14601;
		static constexpr int64 AssemblyBId = 14610;
		static constexpr int64 PumpBId = 14611;

		const FName ChannelA = FName(TEXT("T146PumpAEnable"));
		const FName ChannelB = FName(TEXT("T146PumpBEnable"));
		const FName ManagerScope = FName(TEXT("PumpTankManagerScope"));
		const FName ManagerBehaviorId = FName(TEXT("PumpTankManager"));

		EPhase Phase = EPhase::WarmupA;
		double PhaseStart = 0.0;
		double VerifyStart = 0.0;
		int64 ExpectedRevisionA = 0;
		int64 ExpectedRevisionB = 0;
		int64 ExpectedRevisionA2 = 0;

		TStrongObjectPtr<UTestTankOwner> TankA;
		TStrongObjectPtr<UTestTankOwner> TankB;
		TStrongObjectPtr<UTestPumpTankManagerBehavior> ManagerA;
		TStrongObjectPtr<UTestPumpTankManagerBehavior> ManagerB;

		int64 RevisionAAtSpawnB = 0;
		float StoredAAtSpawnB = 0.0f;
		int32 CommittedAAtSpawnB = 0;
		int32 InstanceCountAAtSpawnB = 0;
		TWeakObjectPtr<UCirrovaGameplayBehavior> InstanceAAtSpawnB;

		int64 RevisionBAtProduceB = 0;
		float StoredBAtProduceB = 0.0f;
		int32 CommittedBAtProduceB = 0;
		TWeakObjectPtr<UCirrovaGameplayBehavior> ManagerInstanceB;

		int64 OldRevisionA = 0;
		uint64 OldLayoutIdA = 0;
		FCirrovaGtPlan OldPlanBefore;
		TWeakObjectPtr<UCirrovaGameplayBehavior> OldManagerInstanceA;
		int32 OldInstanceCountA = 0;
		int32 RegisteredAtA = 0;
		int32 OldSubscriptionCountA = 0;
		int32 OldTimerCountA = 0;
		float StoredBeforeRevision = 0.0f;
		uint64 ConfirmedWindowBeforeRevision = 0;
		int32 CommittedBeforeRevision = 0;
		uint64 GenerationBeforeRevision = 0;
		float ResendWindowVolume = 0.0f;
		int32 StaleFramesBeforeRevision = 0;

		bool FailIfTimedOut(const double Now, const double Limit, const TCHAR* Label)
		{
			if (Now - PhaseStart <= Limit) { return false; }
			Fail(FString::Printf(TEXT("T146 %s timeout after %.2fs"), Label, Now - PhaseStart));
			return true;
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			RegisterTestPumpExampleModules();

			ACirrovaTestGround* Ground = Harness.SpawnGround(
				FCirrovaTestHarness::MakeFlatGround(Harness.GetTestOrigin(), 100.0f));
			AddCheck(Ground != nullptr, TEXT("T146 ground spawn failed"));

			ACirrovaTestVehicle* RigA = SpawnPumpVehicle(Harness, FVector::ZeroVector);
			if (!IsValid(RigA) || !IsValid(RigA->GetVehicleComponent()))
			{
				Fail(TEXT("T146 vehicle A spawn failed"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("t146_pump_a"));
			UCirrovaVehicleComponent* ComponentA = RigA->GetVehicleComponent();
			ComponentA->SetPresentationEnabled(false);
			AddCheck(!ComponentA->IsPresentationEnabled(),
				TEXT("T146 vehicle A presentation must start disabled"));

			TankA.Reset(CreateTankOwner(RigA, M8TankCapacityM3, TEXT("T146TankA")));
			ManagerA.Reset(CreateManagerTemplate(
				RigA, TankA.Get(), { PumpAId }, { ChannelA }, MaxTankGrantPerPumpPerWindowM3));
			if (!TankA.IsValid() || !ManagerA.IsValid())
			{
				Fail(TEXT("T146 vehicle A tank/manager creation failed"));
				return;
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Phase == EPhase::Done) { return; }

			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* RigA = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* ComponentA =
				IsValid(RigA) ? RigA->GetVehicleComponent() : nullptr;
			if (!IsValid(RigA) || !ComponentA)
			{
				Fail(TEXT("T146 lost vehicle A or component"));
				return;
			}
			ACirrovaTestVehicle* RigB = Harness.GetVehicle(1);
			UCirrovaVehicleComponent* ComponentB =
				IsValid(RigB) ? RigB->GetVehicleComponent() : nullptr;

			if (Phase == EPhase::WarmupA)
			{
				if (Elapsed < 0.25f) { return; }
				if (Harness.GetRegisteredVehicleCount() < 1 || ComponentA->GetAppliedModuleRevision() <= 0)
				{
					if (Elapsed > 5.0f) { Fail(TEXT("T146 A startup revision not applied")); }
					return;
				}
				const FCirrovaModuleGraphDocument DocA =
					MakeSinglePumpDocument(AssemblyAId, PumpAId, 100000.0f, ChannelA);
				FString ValidateError;
				if (!DocA.Validate(ValidateError))
				{
					Fail(TEXT("T146 A graph invalid: ") + ValidateError);
					return;
				}
				ExpectedRevisionA = ComponentA->GetAppliedModuleRevision() + 1;
				FString Error;
				if (!ComponentA->TrySetModuleGraph(DocA, Error))
				{
					Fail(TEXT("T146 A graph rejected: ") + Error);
					return;
				}
				ComponentA->SetGameplayBehaviorTemplates({ ManagerA.Get() });
				ComponentA->SetPresentationEnabled(false);
				Phase = EPhase::AcceptA;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::AcceptA)
			{
				if (ComponentA->GetAppliedModuleRevision() != ExpectedRevisionA
					|| ComponentA->GetConfirmedModuleRevision() < ExpectedRevisionA)
				{
					if (FailIfTimedOut(Now, 5.0, TEXT("A revision confirmation"))) { return; }
					return;
				}
				AddCheck(!ComponentA->IsPresentationEnabled(),
					TEXT("T146 A presentation became enabled after graph acceptance"));
				Phase = EPhase::ProduceA;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ProduceA)
			{
				const bool bReady = TankA->Ledger.GetCommittedWindowCount() >= 1
					&& TankA->Ledger.GetStoredM3() > 0.0f;
				if (!bReady)
				{
					if (FailIfTimedOut(Now, 8.0, TEXT("A first window settlement"))) { return; }
					return;
				}
				AddCheck(TankA->Ledger.GetCommittedWindowCount() >= 1,
					TEXT("T146 A ledger did not commit a window"));
				AddCheck(TankA->Ledger.GetStoredM3() > 0.0f
					&& TankA->Ledger.GetStoredM3() <= M8TankCapacityM3 + 1.0e-6f,
					TEXT("T146 A stored volume out of range after first settlement"));
				AddCheck(!ComponentA->IsPresentationEnabled(),
					TEXT("T146 A presentation disabled assumption broken during pumping"));

				FCirrovaModuleOutputValue OmegaValue;
				FCirrovaModuleOutputValue VolumeValue;
				FCirrovaModuleOutputValue FlowValue;
				AddCheck(ReadValidOutput(ComponentA, PumpAId, TEXT("ShaftOmegaRadPerSec"), OmegaValue)
					&& FMath::IsFinite(OmegaValue.Value) && OmegaValue.Value > 0.05f,
					TEXT("T146 A pump shaft omega missing or non-finite"));
				AddCheck(ReadValidOutput(ComponentA, PumpAId, TEXT("CumulativeVolumeM3"), VolumeValue)
					&& FMath::IsFinite(VolumeValue.Value) && VolumeValue.Value > 0.0f,
					TEXT("T146 A pump cumulative volume missing or non-finite"));
				AddCheck(ReadValidOutput(ComponentA, PumpAId, TEXT("FlowM3PerSec"), FlowValue)
					&& FMath::IsFinite(FlowValue.Value),
					TEXT("T146 A pump flow output missing or non-finite"));

				ECirrovaBehaviorLifecycleState StateA = ECirrovaBehaviorLifecycleState::Released;
				AddCheck(ComponentA->GetGameplayBehaviorState(
					ManagerScope, 0, ManagerBehaviorId, StateA)
					&& StateA == ECirrovaBehaviorLifecycleState::Active,
					TEXT("T146 A manager behavior not Active"));
				UCirrovaGameplayBehavior* InstanceA = ComponentA->FindGameplayBehaviorInstance(
					ManagerScope, 0, ManagerBehaviorId);
				AddCheck(InstanceA != nullptr, TEXT("T146 A manager behavior instance missing"));
				AddCheck(IsTelemetryFinite(ComponentA->GetVehicleTelemetry()),
					TEXT("T146 A telemetry invalid or non-finite before B join"));

				RevisionAAtSpawnB = ComponentA->GetConfirmedModuleRevision();
				StoredAAtSpawnB = TankA->Ledger.GetStoredM3();
				CommittedAAtSpawnB = TankA->Ledger.GetCommittedWindowCount();
				InstanceCountAAtSpawnB = ComponentA->GetGameplayBehaviorInstanceCount();
				InstanceAAtSpawnB = InstanceA;
				RegisteredAtA = Harness.GetRegisteredVehicleCount();
				AddMetric(TEXT("t146_registered_at_a"), RegisteredAtA);
				AddMetric(TEXT("t146_a_initial_stored_m3"), StoredAAtSpawnB);
				AddMetric(TEXT("t146_a_initial_windows"), CommittedAAtSpawnB);
				Phase = EPhase::SpawnB;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::SpawnB)
			{
				ACirrovaTestVehicle* NewRigB = SpawnPumpVehicle(Harness, FVector(0.0f, 600.0f, 0.0f));
				if (!IsValid(NewRigB) || !IsValid(NewRigB->GetVehicleComponent()))
				{
					Fail(TEXT("T146 vehicle B spawn failed"));
					return;
				}
				Harness.SetVehicleLabel(1, TEXT("t146_pump_b"));
				UCirrovaVehicleComponent* NewComponentB = NewRigB->GetVehicleComponent();
				NewComponentB->SetPresentationEnabled(false);
				AddCheck(!NewComponentB->IsPresentationEnabled(),
					TEXT("T146 vehicle B presentation must start disabled"));

				TankB.Reset(CreateTankOwner(NewRigB, M8TankCapacityM3, TEXT("T146TankB")));
				ManagerB.Reset(CreateManagerTemplate(
					NewRigB, TankB.Get(), { PumpBId }, { ChannelB }, MaxTankGrantPerPumpPerWindowM3));
				if (!TankB.IsValid() || !ManagerB.IsValid())
				{
					Fail(TEXT("T146 vehicle B tank/manager creation failed"));
					return;
				}
				AddCheck(Harness.GetVehicleCount() == 2,
					TEXT("T146 harness vehicle count did not grow to 2 after B spawn"));
				AddCheck(TankA.Get() != TankB.Get() && &TankA->Ledger != &TankB->Ledger,
					TEXT("T146 A and B ledger objects are not independent"));
				AddCheck(ManagerA->TankOwner == TankA.Get() && ManagerB->TankOwner == TankB.Get(),
					TEXT("T146 behavior templates are not bound to their own tank owners"));
				AddCheck(TankB->Ledger.GetStoredM3() == 0.0f
					&& TankB->Ledger.GetCommittedWindowCount() == 0
					&& TankB->Ledger.GetNextWindowId() == 1,
					TEXT("T146 B ledger did not start empty"));
				Phase = EPhase::WarmupB;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::WarmupB)
			{
				const int32 ExpectedRegistered = RegisteredAtA + 1;
				const bool bRegistered = Harness.GetRegisteredVehicleCount() >= ExpectedRegistered;
				const bool bBStarted = ComponentB && ComponentB->GetAppliedModuleRevision() > 0;
				if (!bRegistered || !bBStarted)
				{
					if (FailIfTimedOut(Now, 6.0, TEXT("B startup"))) { return; }
					return;
				}
				AddMetric(TEXT("t146_registered_after_b"), Harness.GetRegisteredVehicleCount());
				AddCheck(Harness.GetRegisteredVehicleCount() == ExpectedRegistered,
					TEXT("T146 registered vehicle count mismatch after B join"));
				AddCheck(ComponentA->GetConfirmedModuleRevision() == RevisionAAtSpawnB,
					TEXT("T146 A confirmed revision changed by B join"));
				AddCheck(ComponentA->FindGameplayBehaviorInstance(
					ManagerScope, 0, ManagerBehaviorId) == InstanceAAtSpawnB.Get(),
					TEXT("T146 A behavior instance replaced by B join"));
				AddCheck(ComponentA->GetGameplayBehaviorInstanceCount() == InstanceCountAAtSpawnB,
					TEXT("T146 A behavior instance count changed by B join"));
				AddCheck(TankA->Ledger.GetStoredM3() >= StoredAAtSpawnB - 1.0e-6f
					&& TankA->Ledger.GetCommittedWindowCount() >= CommittedAAtSpawnB,
					TEXT("T146 A ledger state regressed while B joined"));

				const FCirrovaModuleGraphDocument DocB =
					MakeSinglePumpDocument(AssemblyBId, PumpBId, 100000.0f, ChannelB);
				FString ValidateError;
				if (!DocB.Validate(ValidateError))
				{
					Fail(TEXT("T146 B graph invalid: ") + ValidateError);
					return;
				}
				ExpectedRevisionB = ComponentB->GetAppliedModuleRevision() + 1;
				FString Error;
				if (!ComponentB->TrySetModuleGraph(DocB, Error))
				{
					Fail(TEXT("T146 B graph rejected: ") + Error);
					return;
				}
				ComponentB->SetGameplayBehaviorTemplates({ ManagerB.Get() });
				ComponentB->SetPresentationEnabled(false);
				Phase = EPhase::AcceptB;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::AcceptB)
			{
				if (!ComponentB)
				{
					Fail(TEXT("T146 lost vehicle B component"));
					return;
				}
				if (ComponentB->GetAppliedModuleRevision() != ExpectedRevisionB
					|| ComponentB->GetConfirmedModuleRevision() < ExpectedRevisionB)
				{
					if (FailIfTimedOut(Now, 5.0, TEXT("B revision confirmation"))) { return; }
					return;
				}
				AddCheck(ComponentB->GetAppliedModuleRevision() >= 1
					&& ComponentB->GetConfirmedModuleRevision() >= 1,
					TEXT("T146 B applied/confirmed revision below 1"));
				AddCheck(Harness.GetRegisteredVehicleCount() == RegisteredAtA + 1,
					TEXT("T146 registered vehicle count changed during B acceptance"));
				AddCheck(!ComponentB->IsPresentationEnabled() && !ComponentA->IsPresentationEnabled(),
					TEXT("T146 presentation became enabled after B acceptance"));
				AddCheck(ComponentA->GetConfirmedModuleRevision() == RevisionAAtSpawnB,
					TEXT("T146 A confirmed revision changed by B graph acceptance"));
				AddCheck(ComponentA->FindGameplayBehaviorInstance(
					ManagerScope, 0, ManagerBehaviorId) == InstanceAAtSpawnB.Get()
					&& ComponentA->GetGameplayBehaviorInstanceCount() == InstanceCountAAtSpawnB,
					TEXT("T146 A behavior changed by B graph acceptance"));
				AddCheck(TankA->Ledger.GetStoredM3() >= StoredAAtSpawnB - 1.0e-6f
					&& TankA->Ledger.GetCommittedWindowCount() >= CommittedAAtSpawnB,
					TEXT("T146 A ledger regressed during B acceptance"));
				ECirrovaBehaviorLifecycleState StateB = ECirrovaBehaviorLifecycleState::Released;
				AddCheck(ComponentB->GetGameplayBehaviorState(
					ManagerScope, 0, ManagerBehaviorId, StateB)
					&& StateB == ECirrovaBehaviorLifecycleState::Active,
					TEXT("T146 B manager behavior not Active"));
				AddCheck(TankB->Ledger.GetStoredM3() <= M8TankCapacityM3 + 1.0e-6f,
					TEXT("T146 B ledger exceeded capacity before production"));
				Phase = EPhase::ProduceB;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ProduceB)
			{
				if (!ComponentB)
				{
					Fail(TEXT("T146 lost vehicle B component"));
					return;
				}
				const bool bReadyB = TankB->Ledger.GetCommittedWindowCount() >= 1
					&& TankB->Ledger.GetStoredM3() > 0.0f;
				if (!bReadyB)
				{
					if (FailIfTimedOut(Now, 8.0, TEXT("B first window settlement"))) { return; }
					return;
				}
				AddCheck(TankB->Ledger.GetStoredM3() > 0.0f
					&& TankB->Ledger.GetStoredM3() <= M8TankCapacityM3 + 1.0e-6f
					&& TankB->Ledger.GetCommittedWindowCount() >= 1,
					TEXT("T146 B ledger production/range mismatch"));
				AddCheck(TankA->Ledger.GetStoredM3() >= StoredAAtSpawnB - 1.0e-6f
					&& TankA->Ledger.GetStoredM3() <= M8TankCapacityM3 + 1.0e-6f
					&& TankA->Ledger.GetCommittedWindowCount() >= CommittedAAtSpawnB,
					TEXT("T146 A ledger range/continuity mismatch after B production"));
				AddCheck(ComponentA->GetGameplayBehaviorInstanceCount() == InstanceCountAAtSpawnB
					&& ComponentA->FindGameplayBehaviorInstance(
						ManagerScope, 0, ManagerBehaviorId) == InstanceAAtSpawnB.Get(),
					TEXT("T146 A behavior instance changed after B production"));

				CirrovaTestPump::FWindowSettlement LatestA;
				const bool bHasLatestA =
					TankA->Ledger.TryGetCommittedWindow(TankA->Ledger.GetConfirmedWindowId(), LatestA);
				bool bOwnedOnlyByA = bHasLatestA;
				if (bHasLatestA)
				{
					for (const CirrovaTestPump::FPumpProduction& Production : LatestA.ActualProductions)
					{
						if (Production.PumpStableId == PumpBId) { bOwnedOnlyByA = false; }
					}
				}
				AddCheck(bHasLatestA && bOwnedOnlyByA,
					TEXT("T146 A ledger contains unexpected settlement data from B"));

				FCirrovaModuleOutputValue ValueA;
				FCirrovaModuleOutputValue ValueB;
				AddCheck(ReadValidOutput(ComponentA, PumpAId, TEXT("CumulativeVolumeM3"), ValueA)
					&& FMath::IsFinite(ValueA.Value) && ValueA.Value > 0.0f,
					TEXT("T146 A cumulative output invalid while B runs"));
				AddCheck(ReadValidOutput(ComponentB, PumpBId, TEXT("CumulativeVolumeM3"), ValueB)
					&& FMath::IsFinite(ValueB.Value) && ValueB.Value > 0.0f,
					TEXT("T146 B cumulative output invalid"));
				AddCheck(IsTelemetryFinite(ComponentA->GetVehicleTelemetry())
					&& IsTelemetryFinite(ComponentB->GetVehicleTelemetry()),
					TEXT("T146 A or B telemetry invalid/non-finite with both vehicles running"));

				FCirrovaGtPlan PlanA;
				FCirrovaGtPlan PlanB;
				AddCheck(ComponentA->GetAppliedGtPlan(PlanA)
					&& PlanA.Revision == static_cast<uint64>(ComponentA->GetConfirmedModuleRevision()),
					TEXT("T146 A applied GT plan missing or revision mismatch"));
				AddCheck(ComponentB->GetAppliedGtPlan(PlanB)
					&& PlanB.Revision == static_cast<uint64>(ComponentB->GetConfirmedModuleRevision()),
					TEXT("T146 B applied GT plan missing or revision mismatch"));

				UCirrovaGameplayBehavior* InstanceB = ComponentB->FindGameplayBehaviorInstance(
					ManagerScope, 0, ManagerBehaviorId);
				AddCheck(InstanceB != nullptr && InstanceB != InstanceAAtSpawnB.Get(),
					TEXT("T146 B behavior instance missing or shared with A"));
				ManagerInstanceB = InstanceB;
				RevisionBAtProduceB = ComponentB->GetConfirmedModuleRevision();
				StoredBAtProduceB = TankB->Ledger.GetStoredM3();
				CommittedBAtProduceB = TankB->Ledger.GetCommittedWindowCount();
				AddMetric(TEXT("t146_b_initial_stored_m3"), StoredBAtProduceB);
				AddMetric(TEXT("t146_b_initial_windows"), CommittedBAtProduceB);

				OldRevisionA = ComponentA->GetConfirmedModuleRevision();
				FCirrovaGtPlan OldPlanForRevision;
				const bool bHasOldPlan = ComponentA->GetAppliedGtPlan(OldPlanBefore);
				const bool bHasOldByRevision =
					ComponentA->GetGtPlanForRevision(OldRevisionA, OldPlanForRevision);
				AddCheck(bHasOldPlan && bHasOldByRevision
					&& OldPlanBefore.Revision == static_cast<uint64>(OldRevisionA)
					&& OldPlanForRevision.Revision == OldPlanBefore.Revision
					&& OldPlanForRevision.LayoutId == OldPlanBefore.LayoutId,
					TEXT("T146 A old plan/revision lookup mismatch before graph update"));
				OldLayoutIdA = OldPlanBefore.LayoutId;
				OldManagerInstanceA = ComponentA->FindGameplayBehaviorInstance(
					ManagerScope, 0, ManagerBehaviorId);
				OldInstanceCountA = ComponentA->GetGameplayBehaviorInstanceCount();
				OldSubscriptionCountA = ComponentA->GetGameplaySubscriptionCount();
				OldTimerCountA = ComponentA->GetGameplayTimerCount();
				StoredBeforeRevision = TankA->Ledger.GetStoredM3();
				ConfirmedWindowBeforeRevision = TankA->Ledger.GetConfirmedWindowId();
				CommittedBeforeRevision = TankA->Ledger.GetCommittedWindowCount();
				GenerationBeforeRevision = TankA->Ledger.GetBusinessGeneration();
				StaleFramesBeforeRevision = ComponentA->GetStaleOutputFrameCount();
				AddCheck(OldManagerInstanceA.IsValid() && OldInstanceCountA == 1,
					TEXT("T146 A manager instance snapshot invalid before graph update"));
				AddCheck(OldSubscriptionCountA >= 1,
					TEXT("T146 A manager subscriptions missing before graph update"));
				CirrovaTestPump::FWindowSettlement OldWindowSettlement;
				const bool bHasOldWindow = TankA->Ledger.TryGetCommittedWindow(
					ConfirmedWindowBeforeRevision, OldWindowSettlement);
				AddCheck(bHasOldWindow && ConfirmedWindowBeforeRevision >= 1,
					TEXT("T146 A confirmed window snapshot missing before revision update"));
				ResendWindowVolume = bHasOldWindow ? OldWindowSettlement.ProducedM3 : 0.0f;

				const FCirrovaModuleGraphDocument DocA2 =
					MakeSinglePumpDocument(AssemblyAId, PumpAId, 80000.0f, ChannelA);
				FString ValidateError;
				if (!DocA2.Validate(ValidateError))
				{
					Fail(TEXT("T146 A updated graph invalid: ") + ValidateError);
					return;
				}
				ExpectedRevisionA2 = ComponentA->GetAppliedModuleRevision() + 1;
				FString Error;
				if (!ComponentA->TrySetModuleGraph(DocA2, Error))
				{
					Fail(TEXT("T146 A updated graph rejected: ") + Error);
					return;
				}
				Phase = EPhase::AcceptRevision;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::AcceptRevision)
			{
				if (ComponentA->GetAppliedModuleRevision() < ExpectedRevisionA2
					|| ComponentA->GetConfirmedModuleRevision() < ExpectedRevisionA2)
				{
					if (FailIfTimedOut(Now, 6.0, TEXT("A revision reconnect confirmation"))) { return; }
					return;
				}
				AddCheck(ComponentA->GetConfirmedModuleRevision() > OldRevisionA
					&& ComponentA->GetConfirmedModuleRevision() >= ExpectedRevisionA2,
					TEXT("T146 A confirmed revision did not advance on graph update"));
				VerifyStart = Now;
				Phase = EPhase::VerifyRevision;
				return;
			}

			if (Phase == EPhase::VerifyRevision)
			{
				if (Now - VerifyStart < 0.35) { return; }
				if (!ComponentB)
				{
					Fail(TEXT("T146 lost vehicle B component during A revision verify"));
					return;
				}
				const int64 NewRevisionA = ComponentA->GetConfirmedModuleRevision();
				AddCheck(ComponentA->GetAppliedModuleRevision() >= ExpectedRevisionA2
					&& NewRevisionA >= ExpectedRevisionA2,
					TEXT("T146 A revision regressed during verification"));

				FCirrovaGtPlan OldPlanAfter;
				AddCheck(ComponentA->GetGtPlanForRevision(OldRevisionA, OldPlanAfter)
					&& OldPlanAfter.Revision == static_cast<uint64>(OldRevisionA)
					&& OldPlanAfter.LayoutId == OldLayoutIdA,
					TEXT("T146 old revision GT plan was lost or altered after new revision"));
				AddCheck(OldPlanAfter.Revision == OldPlanBefore.Revision
					&& OldPlanAfter.LayoutId == OldPlanBefore.LayoutId,
					TEXT("T146 old revision GT plan identity changed after new revision"));

				FCirrovaGtPlan NewPlan;
				FCirrovaGtPlan NewPlanByRevision;
				AddCheck(ComponentA->GetAppliedGtPlan(NewPlan)
					&& NewPlan.Revision == static_cast<uint64>(NewRevisionA),
					TEXT("T146 new applied GT plan missing or revision mismatch"));
				AddCheck(ComponentA->GetGtPlanForRevision(NewRevisionA, NewPlanByRevision)
					&& NewPlanByRevision.Revision == NewPlan.Revision
					&& NewPlanByRevision.LayoutId == NewPlan.LayoutId,
					TEXT("T146 new revision GT plan lookup mismatch"));
				AddCheck(NewPlan.Revision != static_cast<uint64>(OldRevisionA)
					&& NewPlan.Revision != OldPlanBefore.Revision,
					TEXT("T146 new GT plan revision equals old revision"));

				UCirrovaGameplayBehavior* ManagerAfter = ComponentA->FindGameplayBehaviorInstance(
					ManagerScope, 0, ManagerBehaviorId);
				ECirrovaBehaviorLifecycleState StateAfter = ECirrovaBehaviorLifecycleState::Released;
				AddCheck(ManagerAfter != nullptr && ManagerAfter == OldManagerInstanceA.Get(),
					TEXT("T146 A manager behavior instance was not reused across revision"));
				AddCheck(ComponentA->GetGameplayBehaviorInstanceCount() == OldInstanceCountA
					&& ComponentA->GetGameplayBehaviorInstanceCount() == 1,
					TEXT("T146 A behavior instance count changed across revision"));
				AddCheck(ComponentA->GetGameplayBehaviorState(
					ManagerScope, 0, ManagerBehaviorId, StateAfter)
					&& StateAfter == ECirrovaBehaviorLifecycleState::Active,
					TEXT("T146 A manager behavior not Active after revision"));
				AddCheck(ComponentA->GetGameplaySubscriptionCount() == OldSubscriptionCountA,
					TEXT("T146 A subscriptions duplicated across revision"));
				AddCheck(ComponentA->GetGameplayTimerCount() <= OldTimerCountA,
					TEXT("T146 A timer count grew abnormally across revision"));

				const float StoredAfterRevision = TankA->Ledger.GetStoredM3();
				AddCheck(StoredAfterRevision >= StoredBeforeRevision - 1.0e-6f
					&& StoredAfterRevision <= M8TankCapacityM3 + 1.0e-6f,
					TEXT("T146 A stored volume decreased or exceeded capacity across revision"));
				// 泵在修订切换期间持续产出，管理器可能继续结算更新的窗口；
				// 连续性不变量是窗口游标/库存/代次不回退，旧窗口记录保留且重送为 Duplicate。
				AddCheck(TankA->Ledger.GetConfirmedWindowId() >= ConfirmedWindowBeforeRevision,
					TEXT("T146 A confirmed window regressed across revision"));
				AddCheck(TankA->Ledger.GetBusinessGeneration() == GenerationBeforeRevision,
					TEXT("T146 A business generation changed across revision"));
				AddCheck(TankA->Ledger.GetCommittedWindowCount() >= CommittedBeforeRevision,
					TEXT("T146 A committed window count regressed across revision"));
				CirrovaTestPump::FWindowSettlement OldWindowAfter;
				AddCheck(TankA->Ledger.TryGetCommittedWindow(
					ConfirmedWindowBeforeRevision, OldWindowAfter)
					&& FMath::Abs(OldWindowAfter.ProducedM3 - ResendWindowVolume) <= 1.0e-7f,
					TEXT("T146 A old committed window record lost after revision"));

				const float StoredBeforeResend = TankA->Ledger.GetStoredM3();
				const float AdmittedBeforeResend = TankA->Ledger.GetTotalAdmittedM3();
				const uint64 ConfirmedBeforeResend = TankA->Ledger.GetConfirmedWindowId();
				const int32 CommittedBeforeResend = TankA->Ledger.GetCommittedWindowCount();
				const CirrovaTestPump::EIntervalResult ResendOutcome =
					TankA->Ledger.CommitProducedVolume(
						ConfirmedWindowBeforeRevision, ResendWindowVolume);
				AddCheck(ResendOutcome == CirrovaTestPump::EIntervalResult::Duplicate,
					TEXT("T146 resending old committed window after revision was not Duplicate"));
				AddCheck(FMath::Abs(TankA->Ledger.GetStoredM3() - StoredBeforeResend) <= 1.0e-7f
					&& FMath::Abs(TankA->Ledger.GetTotalAdmittedM3() - AdmittedBeforeResend) <= 1.0e-7f
					&& TankA->Ledger.GetConfirmedWindowId() == ConfirmedBeforeResend
					&& TankA->Ledger.GetCommittedWindowCount() == CommittedBeforeResend,
					TEXT("T146 resending old committed window altered ledger state"));

				FCirrovaModuleOutputValue OmegaAfter;
				FCirrovaModuleOutputValue VolumeAfter;
				FCirrovaModuleOutputValue FlowAfter;
				const bool bOmegaAfter = ReadValidOutput(
					ComponentA, PumpAId, TEXT("ShaftOmegaRadPerSec"), OmegaAfter);
				const bool bVolumeAfter = ReadValidOutput(
					ComponentA, PumpAId, TEXT("CumulativeVolumeM3"), VolumeAfter);
				const bool bFlowAfter = ReadValidOutput(
					ComponentA, PumpAId, TEXT("FlowM3PerSec"), FlowAfter);
				AddCheck(bOmegaAfter && FMath::IsFinite(OmegaAfter.Value) && OmegaAfter.Value > 0.05f,
					TEXT("T146 A shaft omega invalid or non-finite after revision"));
				AddCheck(bVolumeAfter && FMath::IsFinite(VolumeAfter.Value),
					TEXT("T146 A cumulative volume invalid or non-finite after revision"));
				AddCheck(bFlowAfter && FMath::IsFinite(FlowAfter.Value),
					TEXT("T146 A flow invalid or non-finite after revision"));
				AddCheck(IsTelemetryFinite(ComponentA->GetVehicleTelemetry())
					&& IsTelemetryFinite(ComponentB->GetVehicleTelemetry()),
					TEXT("T146 A or B telemetry invalid/non-finite after A revision"));

				AddCheck(ComponentB->GetConfirmedModuleRevision() == RevisionBAtProduceB,
					TEXT("T146 B confirmed revision changed by A revision update"));
				AddCheck(ComponentB->FindGameplayBehaviorInstance(
					ManagerScope, 0, ManagerBehaviorId) == ManagerInstanceB.Get(),
					TEXT("T146 B behavior instance changed by A revision update"));
				AddCheck(TankB->Ledger.GetStoredM3() >= StoredBAtProduceB - 1.0e-6f
					&& TankB->Ledger.GetStoredM3() <= M8TankCapacityM3 + 1.0e-6f
					&& TankB->Ledger.GetCommittedWindowCount() >= CommittedBAtProduceB,
					TEXT("T146 B ledger regressed across A revision update"));
				AddCheck(!ComponentA->IsPresentationEnabled()
					&& !ComponentB->IsPresentationEnabled(),
					TEXT("T146 presentation unexpectedly enabled at revision verification"));
				AddCheck(Harness.GetRegisteredVehicleCount() == RegisteredAtA + 1,
					TEXT("T146 registered vehicle count changed at revision verification"));

				AddMetric(TEXT("t146_a_windows"), TankA->Ledger.GetCommittedWindowCount());
				AddMetric(TEXT("t146_b_windows"), TankB->Ledger.GetCommittedWindowCount());
				AddMetric(TEXT("t146_a_stored_m3"), StoredAfterRevision);
				AddMetric(TEXT("t146_b_stored_m3"), TankB->Ledger.GetStoredM3());
				AddMetric(TEXT("t146_old_revision"), static_cast<double>(OldRevisionA));
				AddMetric(TEXT("t146_new_revision"), static_cast<double>(NewRevisionA));
				AddMetric(TEXT("t146_old_layout_id"), static_cast<double>(OldLayoutIdA));
				AddMetric(TEXT("t146_new_layout_id"), static_cast<double>(NewPlan.LayoutId));
				AddMetric(TEXT("t146_behavior_instances"),
					ComponentA->GetGameplayBehaviorInstanceCount());
				AddMetric(TEXT("t146_subscriptions"), ComponentA->GetGameplaySubscriptionCount());
				AddMetric(TEXT("t146_timers"), ComponentA->GetGameplayTimerCount());
				AddMetric(TEXT("t146_stored_before_revision_m3"), StoredBeforeRevision);
				AddMetric(TEXT("t146_stored_after_revision_m3"), StoredAfterRevision);
				AddMetric(TEXT("t146_resend_outcome"),
					static_cast<double>(static_cast<int32>(ResendOutcome)));
				AddMetric(TEXT("t146_omega_after_rad_s"),
					bOmegaAfter ? OmegaAfter.Value : 0.0f);
				AddMetric(TEXT("t146_stale_frames_delta"),
					ComponentA->GetStaleOutputFrameCount() - StaleFramesBeforeRevision);

				Phase = EPhase::Done;
				Complete(TEXT("T146 mid-run vehicle join, independent ledgers, cross-revision reconnect and presentation-free continuity passed"));
				return;
			}
		}
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateRuntimeSemanticsScenario(const FString& Name)
{
	if (Name == TEXT("T145")) { return MakeUnique<FT145PlanRevisionLedgerScenario>(); }
	if (Name == TEXT("T146")) { return MakeUnique<FT146JoinRevisionScenario>(); }
	return nullptr;
}
