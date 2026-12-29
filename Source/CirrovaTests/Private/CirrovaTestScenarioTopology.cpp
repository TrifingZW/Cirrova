#include "CirrovaTestScenarios.h"

#include "CirrovaCommandBuffer.h"
#include "CirrovaContainerCompiler.h"
#include "CirrovaContainerGraph.h"
#include "CirrovaContainerUnit.h"
#include "CirrovaContainerUnits.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleRegistry.h"
#include "CirrovaOutputContract.h"
#include "CirrovaPlanRevision.h"
#include "CirrovaTestPresentationTargets.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleTopology.h"
#include "Components/ActorComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"

#include <memory>
#include <string>
#include <vector>

namespace
{
	using namespace CirrovaTopology;

#pragma region Common Helpers

	bool HasErrorDiagnostic(const TArray<FCirrovaTopologyDiagnostic>& Diagnostics)
	{
		for (const FCirrovaTopologyDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { return true; }
		}
		return false;
	}

	bool HasDiagnosticCode(const TArray<FCirrovaTopologyDiagnostic>& Diagnostics, const TCHAR* Code)
	{
		const FName TargetCode(Code);
		for (const FCirrovaTopologyDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Code == TargetCode) { return true; }
		}
		return false;
	}

	FString DiagnosticCodes(const TArray<FCirrovaTopologyDiagnostic>& Diagnostics)
	{
		FString Text;
		for (const FCirrovaTopologyDiagnostic& Diagnostic : Diagnostics)
		{
			if (!Text.IsEmpty()) { Text += TEXT(","); }
			Text += Diagnostic.Code.ToString();
		}
		return Text;
	}

	bool DiagnosticMentionsText(const FCirrovaTopologyDiagnostic& Diagnostic, const TCHAR* Text)
	{
		return Diagnostic.Code.ToString().Contains(Text, ESearchCase::IgnoreCase)
			|| Diagnostic.Node.ToString().Contains(Text, ESearchCase::IgnoreCase)
			|| Diagnostic.Port.ToString().Contains(Text, ESearchCase::IgnoreCase)
			|| Diagnostic.OtherNode.ToString().Contains(Text, ESearchCase::IgnoreCase)
			|| Diagnostic.OtherPort.ToString().Contains(Text, ESearchCase::IgnoreCase)
			|| Diagnostic.Message.Contains(Text, ESearchCase::IgnoreCase);
	}

	bool DiagnosticsMentionText(const TArray<FCirrovaTopologyDiagnostic>& Diagnostics, const TCHAR* Text)
	{
		for (const FCirrovaTopologyDiagnostic& Diagnostic : Diagnostics)
		{
			if (DiagnosticMentionsText(Diagnostic, Text)) { return true; }
		}
		return false;
	}

	bool SpecMentionsPto(const FCirrovaVehicleTopologySpec& Spec)
	{
		for (const FCirrovaNodeSpec& Node : Spec.Nodes)
		{
			if (Node.StableId.ToString().Contains(TEXT("Pto"), ESearchCase::IgnoreCase)) { return true; }
		}
		for (const FCirrovaProviderEntry& Provider : Spec.Providers)
		{
			if (Provider.Role.ToString().Contains(TEXT("Pto"), ESearchCase::IgnoreCase)
				|| Provider.Node.ToString().Contains(TEXT("Pto"), ESearchCase::IgnoreCase))
			{
				return true;
			}
		}
		for (const FCirrovaObservationSpec& Observation : Spec.Observations)
		{
			if (Observation.StableKey.ToString().Contains(TEXT("Pto"), ESearchCase::IgnoreCase)
				|| Observation.Node.ToString().Contains(TEXT("Pto"), ESearchCase::IgnoreCase)
				|| Observation.Port.ToString().Contains(TEXT("Pto"), ESearchCase::IgnoreCase))
			{
				return true;
			}
		}
		for (const FCirrovaAnchorSpec& Anchor : Spec.Anchors)
		{
			if (Anchor.Name.ToString().Contains(TEXT("Pto"), ESearchCase::IgnoreCase)
				|| Anchor.Node.ToString().Contains(TEXT("Pto"), ESearchCase::IgnoreCase))
			{
				return true;
			}
		}
		return false;
	}

	int32 FindNodeIndexById(const FCirrovaVehicleTopologySpec& Spec, const FName NodeId)
	{
		for (int32 Index = 0; Index < Spec.Nodes.Num(); ++Index)
		{
			if (Spec.Nodes[Index].StableId == NodeId) { return Index; }
		}
		return INDEX_NONE;
	}

	const FCirrovaNodeSpec* FindNodeById(const FCirrovaVehicleTopologySpec& Spec, const FName NodeId)
	{
		const int32 Index = FindNodeIndexById(Spec, NodeId);
		return Index != INDEX_NONE ? &Spec.Nodes[Index] : nullptr;
	}

	const FCirrovaObservationSpec* FindObservationByKey(
		const FCirrovaVehicleTopologySpec& Spec,
		const FName StableKey
	)
	{
		for (const FCirrovaObservationSpec& Observation : Spec.Observations)
		{
			if (Observation.StableKey == StableKey) { return &Observation; }
		}
		return nullptr;
	}

	bool PlanHasObservation(const FCirrovaGtPlan& Plan, const FName StableKey)
	{
		for (const FCirrovaGtObservation& Observation : Plan.Observations)
		{
			if (Observation.StableKey == StableKey) { return true; }
		}
		return false;
	}

	bool PlanHasModuleOutput(const FCirrovaGtPlan& Plan, const FName ModuleType, const FName Key)
	{
		for (const FCirrovaGtModuleOutput& Output : Plan.ModuleOutputs)
		{
			if (Output.ModuleType == ModuleType && Output.Key == Key) { return true; }
		}
		return false;
	}

	const FCirrovaGtModuleOutput* FindPlanModuleOutput(
		const FCirrovaGtPlan& Plan,
		const FName ModuleType,
		const FName Key
	)
	{
		for (const FCirrovaGtModuleOutput& Output : Plan.ModuleOutputs)
		{
			if (Output.ModuleType == ModuleType && Output.Key == Key) { return &Output; }
		}
		return nullptr;
	}

	TArray<FString> CaptureComponentNames(AActor* Actor)
	{
		TArray<FString> Names;
		if (!Actor) { return Names; }
		TArray<UActorComponent*> Components;
		Actor->GetComponents(Components);
		for (const UActorComponent* Component : Components)
		{
			if (Component) { Names.Add(Component->GetName()); }
		}
		Names.Sort();
		return Names;
	}

	bool StringArraysEqual(const TArray<FString>& Left, const TArray<FString>& Right)
	{
		if (Left.Num() != Right.Num()) { return false; }
		for (int32 Index = 0; Index < Left.Num(); ++Index)
		{
			if (Left[Index] != Right[Index]) { return false; }
		}
		return true;
	}

	struct FMotionSnapshot
	{
		FVector Location = FVector::ZeroVector;
		TArray<float> WheelAngles;
	};

	struct FMotionResult
	{
		bool bValid = false;
		float DisplacementM = 0.0f;
		float SpeedMps = 0.0f;
		float MeanWheelDeltaRad = 0.0f;
	};

	FMotionSnapshot CaptureMotionSnapshot(const FCirrovaTestVehicleSample* Latest)
	{
		FMotionSnapshot Snapshot;
		if (!Latest) { return Snapshot; }
		Snapshot.Location = Latest->Location;
		Snapshot.WheelAngles.Reserve(Latest->Wheels.Num());
		for (const FCirrovaWheelState& Wheel : Latest->Wheels)
		{
			Snapshot.WheelAngles.Add(Wheel.WheelAngleRad);
		}
		return Snapshot;
	}

	FMotionResult EvaluateMotion(const FMotionSnapshot& Start, const FCirrovaTestVehicleSample* Latest)
	{
		FMotionResult Out;
		if (!Latest) { return Out; }
		Out.bValid = Latest->IsFinite();
		Out.DisplacementM = static_cast<float>((Latest->Location - Start.Location).Size2D() * 0.01);
		Out.SpeedMps = static_cast<float>(Latest->Velocity.Size() * 0.01);
		float Sum = 0.0f;
		int32 Count = 0;
		const int32 WheelCount = FMath::Min(Latest->Wheels.Num(), Start.WheelAngles.Num());
		for (int32 Index = 0; Index < WheelCount; ++Index)
		{
			Sum += FMath::Abs(Latest->Wheels[Index].WheelAngleRad - Start.WheelAngles[Index]);
			++Count;
		}
		Out.MeanWheelDeltaRad = Count > 0 ? Sum / static_cast<float>(Count) : 0.0f;
		return Out;
	}

#pragma endregion

#pragma region Explicit Topology Helpers

	FCirrovaNodeSpec MakeNodeSpec(const TCHAR* Id, const ENodeKind Kind)
	{
		FCirrovaNodeSpec Node;
		Node.StableId = FName(Id);
		Node.Kind = Kind;
		return Node;
	}

	FCirrovaEdgeSpec MakeEdgeSpec(
		const TCHAR* SourceNode,
		const TCHAR* SourcePort,
		const TCHAR* TargetNode,
		const TCHAR* TargetPort
	)
	{
		FCirrovaEdgeSpec Edge;
		Edge.StableId = NAME_None;
		Edge.SourceNode = FName(SourceNode);
		Edge.SourcePort = FName(SourcePort);
		Edge.TargetNode = FName(TargetNode);
		Edge.TargetPort = FName(TargetPort);
		return Edge;
	}

	FCirrovaObservationSpec MakeObservationSpec(
		const TCHAR* StableKey,
		const TCHAR* NodeId,
		const TCHAR* Port,
		const bool bPrimary
	)
	{
		FCirrovaObservationSpec Observation;
		Observation.StableKey = FName(StableKey);
		Observation.Node = FName(NodeId);
		Observation.Port = FName(Port);
		Observation.Kind = EObservationKind::RotationalOmega;
		Observation.Phase = ECirrovaSamplePhase::PostSolveResult;
		Observation.Unit = ECirrovaOutputUnit::RadiansPerSecond;
		Observation.bPrimaryTachometer = bPrimary;
		Observation.bContinuous = true;
		return Observation;
	}

	void AddProviderSpec(
		FCirrovaVehicleTopologySpec& Spec,
		const TCHAR* Role,
		const EProviderKind Kind,
		const TCHAR* NodeId,
		const int64 StableId = 0,
		const bool bPrimary = false
	)
	{
		FCirrovaProviderEntry Provider;
		Provider.Role = FName(Role);
		Provider.Kind = Kind;
		Provider.Node = FName(NodeId);
		Provider.StableId = StableId;
		Provider.bPrimary = bPrimary;
		Spec.Providers.Add(Provider);
	}

	/** 双动力源、双轮组最小显式拓扑：Engine.A/B 各自经 Axle.A/B 驱动 Wheel.1/2。 */
	FCirrovaVehicleTopologySpec MakeTwoSourceTopology()
	{
		FCirrovaVehicleTopologySpec Spec;
		Spec.bTracked = false;
		Spec.PrimaryPowerSource = FName(TEXT("Engine.A"));

		{
			FCirrovaNodeSpec Node = MakeNodeSpec(TEXT("Chassis"), ENodeKind::Chassis);
			Node.MountTranslationsM = {FVector(1.4, -0.8, 0.3), FVector(-1.4, 0.8, 0.3)};
			Spec.Nodes.Add(MoveTemp(Node));
		}
		for (int32 WheelIndex = 1; WheelIndex <= 2; ++WheelIndex)
		{
			const FString Suffix = FString::FromInt(WheelIndex);
			{
				FCirrovaNodeSpec Node = MakeNodeSpec(*(FString(TEXT("Suspension.")) + Suffix), ENodeKind::Suspension);
				Node.Stiffness = 30000.0f;
				Node.Damping = 3500.0f;
				Node.RestLength = 0.35f;
				Node.MinLength = 0.15f;
				Node.MaxLength = 0.45f;
				Spec.Nodes.Add(MoveTemp(Node));
			}
			{
				FCirrovaNodeSpec Node = MakeNodeSpec(*(FString(TEXT("Knuckle.")) + Suffix), ENodeKind::Knuckle);
				Node.MaxTorque = 1500.0f;
				Spec.Nodes.Add(MoveTemp(Node));
			}
			{
				FCirrovaNodeSpec Node = MakeNodeSpec(*(FString(TEXT("Wheel.")) + Suffix), ENodeKind::Wheel);
				Node.WheelInertia = 0.8f;
				Node.WheelFrictionTorque = 12.0f;
				Node.RadiusM = 0.35f;
				Node.MaxOmegaRadPerSec = 300.0f;
				Spec.Nodes.Add(MoveTemp(Node));
			}
		}
		{
			FCirrovaNodeSpec Node = MakeNodeSpec(TEXT("Cockpit"), ENodeKind::Cockpit);
			Spec.Nodes.Add(MoveTemp(Node));
		}
		for (int32 SourceIndex = 0; SourceIndex < 2; ++SourceIndex)
		{
			const TCHAR* NodeId = SourceIndex == 0 ? TEXT("Engine.A") : TEXT("Engine.B");
			FCirrovaNodeSpec Node = MakeNodeSpec(NodeId, ENodeKind::Engine);
			Node.EngineMaxTorque = SourceIndex == 0 ? 350.0f : 300.0f;
			Node.EngineMaxAngularVelocity = 600.0f;
			Node.EngineInertia = 0.25f;
			Node.IdleAngularVelocity = 80.0f;
			Node.IdleTorqueLimit = 12.0f;
			Node.EngineBrakingTorque = 5.0f;
			Spec.Nodes.Add(MoveTemp(Node));

			const TCHAR* AxleId = SourceIndex == 0 ? TEXT("Axle.A") : TEXT("Axle.B");
			FCirrovaNodeSpec Axle = MakeNodeSpec(AxleId, ENodeKind::Axle);
			Axle.OutputCount = 1;
			Axle.AxleInertia = 0.05f;
			Spec.Nodes.Add(MoveTemp(Axle));
		}

		AddProviderSpec(Spec, TEXT("Chassis"), EProviderKind::Chassis, TEXT("Chassis"));
		AddProviderSpec(Spec, TEXT("Wheel.1"), EProviderKind::WheelEnd, TEXT("Wheel.1"), 1);
		AddProviderSpec(Spec, TEXT("Wheel.2"), EProviderKind::WheelEnd, TEXT("Wheel.2"), 2);
		AddProviderSpec(Spec, TEXT("Power.A"), EProviderKind::PowerSource, TEXT("Engine.A"), 0, true);
		AddProviderSpec(Spec, TEXT("Power.B"), EProviderKind::PowerSource, TEXT("Engine.B"));
		AddProviderSpec(Spec, TEXT("Input"), EProviderKind::Input, TEXT("Cockpit"));
		AddProviderSpec(Spec, TEXT("Axle.A"), EProviderKind::Axle, TEXT("Axle.A"));
		AddProviderSpec(Spec, TEXT("Axle.B"), EProviderKind::Axle, TEXT("Axle.B"));

		Spec.Observations.Add(MakeObservationSpec(TEXT("Engine.A.Shaft.Omega"), TEXT("Engine.A"), TEXT("shaft"), true));
		Spec.Observations.Add(MakeObservationSpec(TEXT("Wheel.1.Shaft.Omega"), TEXT("Wheel.1"), TEXT("shaft"), false));
		Spec.Observations.Add(MakeObservationSpec(TEXT("Wheel.2.Shaft.Omega"), TEXT("Wheel.2"), TEXT("shaft"), false));

		Spec.Edges.Add(MakeEdgeSpec(TEXT("Chassis"), TEXT("mount0"), TEXT("Suspension.1"), TEXT("top")));
		Spec.Edges.Add(MakeEdgeSpec(TEXT("Suspension.1"), TEXT("bottom"), TEXT("Knuckle.1"), TEXT("top")));
		Spec.Edges.Add(MakeEdgeSpec(TEXT("Knuckle.1"), TEXT("bottom"), TEXT("Wheel.1"), TEXT("mount")));
		Spec.Edges.Add(MakeEdgeSpec(TEXT("Knuckle.1"), TEXT("shaft"), TEXT("Wheel.1"), TEXT("shaft")));
		Spec.Edges.Add(MakeEdgeSpec(TEXT("Chassis"), TEXT("mount1"), TEXT("Suspension.2"), TEXT("top")));
		Spec.Edges.Add(MakeEdgeSpec(TEXT("Suspension.2"), TEXT("bottom"), TEXT("Knuckle.2"), TEXT("top")));
		Spec.Edges.Add(MakeEdgeSpec(TEXT("Knuckle.2"), TEXT("bottom"), TEXT("Wheel.2"), TEXT("mount")));
		Spec.Edges.Add(MakeEdgeSpec(TEXT("Knuckle.2"), TEXT("shaft"), TEXT("Wheel.2"), TEXT("shaft")));
		Spec.Edges.Add(MakeEdgeSpec(TEXT("Engine.A"), TEXT("shaft"), TEXT("Axle.A"), TEXT("in")));
		Spec.Edges.Add(MakeEdgeSpec(TEXT("Axle.A"), TEXT("out0"), TEXT("Wheel.1"), TEXT("shaft")));
		Spec.Edges.Add(MakeEdgeSpec(TEXT("Engine.B"), TEXT("shaft"), TEXT("Axle.B"), TEXT("in")));
		Spec.Edges.Add(MakeEdgeSpec(TEXT("Axle.B"), TEXT("out0"), TEXT("Wheel.2"), TEXT("shaft")));
		return Spec;
	}

	bool IslandContainsAll(
		const FCirrovaCompiledTopology& Compiled,
		const TArray<CirrovaContainer::FPortId>& TargetPorts
	)
	{
		for (const CirrovaContainer::FDrivetrainIsland& Island : Compiled.Compiled.DrivetrainIslands())
		{
			bool bContainsAll = true;
			for (const CirrovaContainer::FPortId& Target : TargetPorts)
			{
				bool bFound = false;
				for (const CirrovaContainer::FPortId& Port : Island.PortValues)
				{
					if (Port == Target)
					{
						bFound = true;
						break;
					}
				}
				if (!bFound)
				{
					bContainsAll = false;
					break;
				}
			}
			if (bContainsAll && TargetPorts.Num() > 0) { return true; }
		}
		return false;
	}

	int32 FindIslandIndexContaining(
		const FCirrovaCompiledTopology& Compiled,
		const CirrovaContainer::FPortId Target
	)
	{
		const std::vector<CirrovaContainer::FDrivetrainIsland>& Islands = Compiled.Compiled.DrivetrainIslands();
		for (size_t IslandIndex = 0; IslandIndex < Islands.size(); ++IslandIndex)
		{
			for (const CirrovaContainer::FPortId& Port : Islands[IslandIndex].PortValues)
			{
				if (Port == Target) { return static_cast<int32>(IslandIndex); }
			}
		}
		return INDEX_NONE;
	}

	const FCirrovaModuleOutputSchema* FindOutputSchema(
		const FCirrovaModuleTypeDescriptor& Descriptor,
		const TCHAR* Key
	)
	{
		const FName TargetKey(Key);
		for (const FCirrovaModuleOutputSchema& Schema : Descriptor.Outputs)
		{
			if (Schema.Key == TargetKey) { return &Schema; }
		}
		return nullptr;
	}

#pragma endregion

#pragma region T122 Standard 4WD Equivalence and Observation Invariance

	class FT122StandardEquivalenceScenario final : public FCirrovaTestScenario
	{
	public:
		FT122StandardEquivalenceScenario() : FCirrovaTestScenario(TEXT("T122"), 20.0f) {}

	private:
		enum class EPhase { Settle, ApplyWait, Drive, Done };
		EPhase Phase = EPhase::Settle;
		double PhaseStart = 0.0;
		FCirrovaVehicleTopologySpec StandardSpec;
		FCirrovaVehicleTopologySpec ObservedSpec;
		FName ExtraObservationKey;
		FMotionSnapshot DriveStarts[3];
		FCirrovaRoleTopologySnapshot BaselineSnapshots[3];
		FCirrovaRoleTopologySnapshot AppliedSnapshots[3];
		bool bObservationSampleValid = false;
		float LastObservationValue = 0.0f;

		static constexpr int32 VehicleCount = 3;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const TCHAR* const Labels[VehicleCount] = {
				TEXT("standard_control"), TEXT("explicit_standard"), TEXT("explicit_observed")
			};
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			for (int32 Index = 0; Index < VehicleCount; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 1) * 5.0f),
					Setup
				);
				if (!Vehicle || !Vehicle->GetVehicleComponent())
				{
					Fail(TEXT("T122 vehicle spawn failed"));
					return;
				}
				Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
				Harness.SetVehicleLabel(Index, Labels[Index]);
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Vehicles[VehicleCount] = {
				Harness.GetVehicle(0), Harness.GetVehicle(1), Harness.GetVehicle(2)
			};
			UCirrovaVehicleComponent* Components[VehicleCount] = {};
			for (int32 Index = 0; Index < VehicleCount; ++Index)
			{
				if (!IsValid(Vehicles[Index]) || !Vehicles[Index]->GetVehicleComponent())
				{
					Fail(TEXT("T122 lost vehicle or component"));
					return;
				}
				Components[Index] = Vehicles[Index]->GetVehicleComponent();
			}

			if (Phase == EPhase::Settle)
			{
				if (Elapsed < 1.2f) { return; }
				for (int32 Index = 0; Index < VehicleCount; ++Index)
				{
					const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
					AddCheck(Latest && Latest->Time == Now && Latest->IsFinite(),
						TEXT("T122 baseline sample missing or non-finite"));
				}

				StandardSpec = Components[0]->BuildStandardVehicleTopology();
				AddCheck(StandardSpec.Nodes.Num() > 0, TEXT("T122 standard topology has no nodes"));
				AddCheck(StandardSpec.Edges.Num() > 0, TEXT("T122 standard topology has no edges"));
				AddCheck(StandardSpec.Providers.Num() > 0, TEXT("T122 standard topology has no providers"));
				AddCheck(StandardSpec.Observations.Num() > 0, TEXT("T122 standard topology has no observations"));

				FCirrovaCompiledTopology StandardCompiled;
				const uint64 HostCapabilities = FCirrovaModuleRegistry::Get().GetHostCapabilities();
				const bool bStandardValid = ValidateTopology(StandardSpec, HostCapabilities, StandardCompiled);
				AddCheck(bStandardValid && !StandardCompiled.HasErrors(),
					TEXT("T122 standard topology validation failed: ") + DiagnosticCodes(StandardCompiled.Diagnostics));
				AddCheck(StandardCompiled.DrivenWheelNodes.Num() == 4,
					TEXT("T122 standard topology driven wheel count is not 4: ")
						+ FString::FromInt(StandardCompiled.DrivenWheelNodes.Num()));
				AddCheck(StandardCompiled.PowerSourceNodes.Num() == 1,
					TEXT("T122 standard topology power source count is not 1"));

				FCirrovaObservationSpec ExtraObservation;
				bool bFoundObservation = false;
				for (const FCirrovaObservationSpec& Observation : StandardSpec.Observations)
				{
					if (Observation.bPrimaryTachometer) { continue; }
					if (Observation.Kind != EObservationKind::RotationalOmega) { continue; }
					if (!bFoundObservation)
					{
						ExtraObservation = Observation;
						bFoundObservation = true;
					}
					if (Observation.StableKey.ToString().Contains(TEXT("Wheel.")))
					{
						ExtraObservation = Observation;
						break;
					}
				}
				if (!bFoundObservation)
				{
					Fail(TEXT("T122 standard topology has no non-primary rotational observation to clone"));
					return;
				}
				ExtraObservationKey = FName(TEXT("T122.Extra.MotionOmega"));
				ExtraObservation.StableKey = ExtraObservationKey;
				ExtraObservation.bPrimaryTachometer = false;
				ExtraObservation.bContinuous = true;
				ObservedSpec = StandardSpec;
				ObservedSpec.Observations.Add(ExtraObservation);
				AddCheck(ObservedSpec.Edges.Num() == StandardSpec.Edges.Num(),
					TEXT("T122 adding observation changed spec edge count"));

				for (int32 Index = 0; Index < VehicleCount; ++Index)
				{
					BaselineSnapshots[Index] = Components[Index]->GetRoleTopologySnapshot();
					AddCheck(BaselineSnapshots[Index].GraphEdgeCount > 0
						&& BaselineSnapshots[Index].GraphPortCount > 0
						&& BaselineSnapshots[Index].RotationalIslandCount > 0,
						TEXT("T122 baseline topology counts are not all positive"));
					AddCheck(BaselineSnapshots[Index].GraphEdgeCount == BaselineSnapshots[0].GraphEdgeCount
						&& BaselineSnapshots[Index].GraphPortCount == BaselineSnapshots[0].GraphPortCount
						&& BaselineSnapshots[Index].RotationalIslandCount == BaselineSnapshots[0].RotationalIslandCount,
						TEXT("T122 baseline topology counts differ between identical vehicles"));
				}

				const FCirrovaVehicleTelemetry Telemetry = Components[0]->GetVehicleTelemetry();
				AddCheck(Telemetry.bValid
					&& FMath::IsFinite(Telemetry.SpeedKmh)
					&& FMath::IsFinite(Telemetry.EngineRPM)
					&& FMath::IsFinite(Telemetry.EngineTorque),
					TEXT("T122 baseline telemetry invalid or non-finite"));

				FString Error;
				const bool bSetStandard = Components[1]->TrySetVehicleTopology(StandardSpec, Error);
				const bool bRebuildStandard = bSetStandard && Components[1]->TryRebuildTopology(Error);
				AddCheck(bSetStandard, TEXT("T122 explicit standard topology rejected: ") + Error);
				AddCheck(bRebuildStandard, TEXT("T122 explicit standard rebuild failed: ") + Error);
				AddCheck(Components[1]->HasExplicitVehicleTopology(),
					TEXT("T122 explicit standard topology flag not set"));

				FString ObservedError;
				const bool bSetObserved = Components[2]->TrySetVehicleTopology(ObservedSpec, ObservedError);
				const bool bRebuildObserved = bSetObserved && Components[2]->TryRebuildTopology(ObservedError);
				AddCheck(bSetObserved, TEXT("T122 observed topology rejected: ") + ObservedError);
				AddCheck(bRebuildObserved, TEXT("T122 observed rebuild failed: ") + ObservedError);
				AddCheck(Components[2]->HasExplicitVehicleTopology(),
					TEXT("T122 observed topology flag not set"));
				if (!bRebuildStandard || !bRebuildObserved)
				{
					return;
				}
				Phase = EPhase::ApplyWait;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::ApplyWait)
			{
				if (Elapsed - PhaseStart < 0.9f) { return; }
				for (int32 Index = 0; Index < VehicleCount; ++Index)
				{
					const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
					AddCheck(Latest && Latest->Time == Now && Latest->IsFinite(),
						TEXT("T122 post-apply sample missing or non-finite"));
					AppliedSnapshots[Index] = Components[Index]->GetRoleTopologySnapshot();
				}

				AddCheck(AppliedSnapshots[1].GraphEdgeCount == AppliedSnapshots[0].GraphEdgeCount
					&& AppliedSnapshots[1].GraphPortCount == AppliedSnapshots[0].GraphPortCount
					&& AppliedSnapshots[1].RotationalIslandCount == AppliedSnapshots[0].RotationalIslandCount,
					TEXT("T122 explicit standard topology counts differ from standard preset"));
				AddCheck(AppliedSnapshots[2].GraphEdgeCount == AppliedSnapshots[1].GraphEdgeCount
					&& AppliedSnapshots[2].GraphPortCount == AppliedSnapshots[1].GraphPortCount
					&& AppliedSnapshots[2].RotationalIslandCount == AppliedSnapshots[1].RotationalIslandCount,
					TEXT("T122 extra observation changed topology edge/port/island counts"));
				AddCheck(AppliedSnapshots[2].GraphEdgeCount == BaselineSnapshots[2].GraphEdgeCount,
					TEXT("T122 observation-only apply changed graph edge count"));

				const TArray<FCirrovaTopologyDiagnostic> StandardDiags = Components[1]->GetTopologyDiagnostics();
				const TArray<FCirrovaTopologyDiagnostic> ObservedDiags = Components[2]->GetTopologyDiagnostics();
				AddCheck(!HasErrorDiagnostic(StandardDiags),
					TEXT("T122 explicit standard apply emitted topology errors: ") + DiagnosticCodes(StandardDiags));
				AddCheck(!HasErrorDiagnostic(ObservedDiags),
					TEXT("T122 observed apply emitted topology errors: ") + DiagnosticCodes(ObservedDiags));

				for (int32 Index = 0; Index < VehicleCount; ++Index)
				{
					const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
					DriveStarts[Index] = CaptureMotionSnapshot(Latest);
					Vehicles[Index]->SetInputs(1.0f, 0.0f, 0.0f, 1);
				}
				bObservationSampleValid = false;
				LastObservationValue = 0.0f;
				Phase = EPhase::Drive;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::Drive)
			{
				FCirrovaObservationSample Sample;
				if (Components[2]->TryGetObservationSample(ExtraObservationKey, Sample)
					&& Sample.bValid && FMath::IsFinite(Sample.Value))
				{
					bObservationSampleValid = true;
					LastObservationValue = Sample.Value;
				}

				if (Elapsed - PhaseStart < 1.0f) { return; }

				FMotionResult Motion[VehicleCount];
				for (int32 Index = 0; Index < VehicleCount; ++Index)
				{
					const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
					AddCheck(Latest && Latest->Time == Now && Latest->IsFinite(),
						TEXT("T122 drive sample missing or non-finite"));
					Motion[Index] = EvaluateMotion(DriveStarts[Index], Latest);
					AddCheck(Motion[Index].bValid
						&& Motion[Index].DisplacementM > 0.5f
						&& Motion[Index].SpeedMps > 0.5f
						&& Motion[Index].MeanWheelDeltaRad > 0.5f,
						TEXT("T122 vehicle produced insufficient forward motion/wheel spin"));
					AddMetric(TEXT("t122_disp_") + FString::FromInt(Index), Motion[Index].DisplacementM);
					AddMetric(TEXT("t122_speed_") + FString::FromInt(Index), Motion[Index].SpeedMps);
					AddMetric(TEXT("t122_wheel_delta_") + FString::FromInt(Index), Motion[Index].MeanWheelDeltaRad);
				}

				const auto CheckEquivalent = [this](const FMotionResult& Ref, const FMotionResult& Other, const TCHAR* Label)
				{
					const float DispTol = FMath::Max(0.35f, 0.25f * FMath::Max(Ref.DisplacementM, Other.DisplacementM));
					const float SpeedTol = FMath::Max(0.35f, 0.25f * FMath::Max(Ref.SpeedMps, Other.SpeedMps));
					const float WheelTol = FMath::Max(0.4f, 0.25f * FMath::Max(Ref.MeanWheelDeltaRad, Other.MeanWheelDeltaRad));
					AddCheck(FMath::Abs(Ref.DisplacementM - Other.DisplacementM) <= DispTol,
						FString(Label) + TEXT(": displacement mismatch ref=")
							+ FString::SanitizeFloat(Ref.DisplacementM) + TEXT(" other=")
							+ FString::SanitizeFloat(Other.DisplacementM));
					AddCheck(FMath::Abs(Ref.SpeedMps - Other.SpeedMps) <= SpeedTol,
						FString(Label) + TEXT(": speed mismatch ref=")
							+ FString::SanitizeFloat(Ref.SpeedMps) + TEXT(" other=")
							+ FString::SanitizeFloat(Other.SpeedMps));
					AddCheck(FMath::Abs(Ref.MeanWheelDeltaRad - Other.MeanWheelDeltaRad) <= WheelTol,
						FString(Label) + TEXT(": wheel angle mismatch ref=")
							+ FString::SanitizeFloat(Ref.MeanWheelDeltaRad) + TEXT(" other=")
							+ FString::SanitizeFloat(Other.MeanWheelDeltaRad));
				};
				CheckEquivalent(Motion[0], Motion[1], TEXT("T122 explicit standard vs preset"));
				CheckEquivalent(Motion[1], Motion[2], TEXT("T122 observation-only vs explicit standard"));

				AddCheck(bObservationSampleValid
					&& FMath::IsFinite(LastObservationValue)
					&& FMath::Abs(LastObservationValue) > 0.2f,
					TEXT("T122 extra observation sample invalid or zero while moving: ")
						+ FString::SanitizeFloat(LastObservationValue));
				AddMetric(TEXT("t122_extra_observation_value"), LastObservationValue);

				FCirrovaGtPlan AppliedPlan;
				const bool bHasPlan = Components[2]->GetAppliedGtPlan(AppliedPlan);
				AddCheck(bHasPlan, TEXT("T122 observed component has no applied GT plan"));
				if (bHasPlan)
				{
					AddCheck(PlanHasObservation(AppliedPlan, ExtraObservationKey),
						TEXT("T122 applied GT plan missing extra observation key"));
				}

				Phase = EPhase::Done;
				Complete(TEXT("T122 standard preset equivalence and observation-only invariance passed"));
			}
		}
	};

#pragma endregion

#pragma region T123 Clutch Before/After Observation

	class FT123ClutchObservationScenario final : public FCirrovaTestScenario
	{
	public:
		FT123ClutchObservationScenario() : FCirrovaTestScenario(TEXT("T123"), 20.0f) {}

	private:
		enum class EPhase { Settle, Disengaged, Engaged, Done };
		EPhase Phase = EPhase::Settle;
		double PhaseStart = 0.0;
		FCirrovaVehicleTopologySpec StandardSpec;
		FName InputKey = FName(TEXT("Clutch.Input.Omega"));
		FName OutputKey = FName(TEXT("Clutch.Output.Omega"));
		FVector DriveStartLocation = FVector::ZeroVector;
		bool bDisengagedInputValid = false;
		bool bDisengagedOutputValid = false;
		float DisengagedInput = 0.0f;
		float DisengagedOutput = 0.0f;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.bUseClutch = true;
				Vehicle.ClutchMaxTorque = 500.0f;
				Vehicle.ClutchStrength = 1.0f;
			};
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f),
				Setup
			);
			if (!Vehicle || !Vehicle->GetVehicleComponent())
			{
				Fail(TEXT("T123 vehicle spawn failed"));
				return;
			}
			Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
			Harness.SetVehicleLabel(0, TEXT("clutch_observation"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle || !Component)
			{
				Fail(TEXT("T123 lost vehicle or component"));
				return;
			}
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);

			if (Phase == EPhase::Settle)
			{
				if (Elapsed < 1.2f) { return; }
				AddCheck(Latest && Latest->Time == Now && Latest->IsFinite(),
					TEXT("T123 baseline sample missing or non-finite"));

				StandardSpec = Component->BuildStandardVehicleTopology();
				int32 ClutchNodeCount = 0;
				for (const FCirrovaNodeSpec& Node : StandardSpec.Nodes)
				{
					if (Node.Kind == ENodeKind::Clutch) { ++ClutchNodeCount; }
				}
				AddCheck(ClutchNodeCount == 1,
					TEXT("T123 standard topology did not include exactly one clutch node"));

				const FCirrovaObservationSpec* InputSpec = FindObservationByKey(StandardSpec, InputKey);
				const FCirrovaObservationSpec* OutputSpec = FindObservationByKey(StandardSpec, OutputKey);
				AddCheck(InputSpec != nullptr, TEXT("T123 spec missing Clutch.Input.Omega observation"));
				AddCheck(OutputSpec != nullptr, TEXT("T123 spec missing Clutch.Output.Omega observation"));
				if (InputSpec)
				{
					AddCheck(InputSpec->Unit == ECirrovaOutputUnit::RadiansPerSecond
						&& InputSpec->Phase == ECirrovaSamplePhase::PostSolveResult,
						TEXT("T123 Clutch.Input.Omega spec unit/phase mismatch"));
				}
				if (OutputSpec)
				{
					AddCheck(OutputSpec->Unit == ECirrovaOutputUnit::RadiansPerSecond
						&& OutputSpec->Phase == ECirrovaSamplePhase::PostSolveResult,
						TEXT("T123 Clutch.Output.Omega spec unit/phase mismatch"));
				}

				FCirrovaCompiledTopology Compiled;
				const bool bValid = ValidateTopology(
					StandardSpec,
					FCirrovaModuleRegistry::Get().GetHostCapabilities(),
					Compiled
				);
				AddCheck(bValid && !Compiled.HasErrors() && Compiled.bHasClutch,
					TEXT("T123 clutch standard topology validation failed: ") + DiagnosticCodes(Compiled.Diagnostics));

				FString Error;
				const bool bSet = Component->TrySetVehicleTopology(StandardSpec, Error);
				const bool bRebuild = bSet && Component->TryRebuildTopology(Error);
				AddCheck(bSet, TEXT("T123 TrySetVehicleTopology failed: ") + Error);
				AddCheck(bRebuild, TEXT("T123 TryRebuildTopology failed: ") + Error);
				if (!bRebuild) { Fail(TEXT("")); return; }

				// Start neutral and disengaged before new runtime receives any engaged torque.
				Component->SetClutch(1.0f);
				Vehicle->SetInputs(1.0f, 0.0f, 0.0f, 0);
				bDisengagedInputValid = false;
				bDisengagedOutputValid = false;
				Phase = EPhase::Disengaged;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::Disengaged)
			{
				FCirrovaObservationSample InputSample;
				FCirrovaObservationSample OutputSample;
				if (Component->TryGetObservationSample(InputKey, InputSample)
					&& InputSample.bValid && FMath::IsFinite(InputSample.Value))
				{
					bDisengagedInputValid = true;
					DisengagedInput = InputSample.Value;
				}
				if (Component->TryGetObservationSample(OutputKey, OutputSample)
					&& OutputSample.bValid && FMath::IsFinite(OutputSample.Value))
				{
					bDisengagedOutputValid = true;
					DisengagedOutput = OutputSample.Value;
				}
				if (Elapsed - PhaseStart < 0.9f) { return; }

				AddCheck(bDisengagedInputValid, TEXT("T123 disengaged clutch input sample missing or invalid"));
				AddCheck(bDisengagedOutputValid, TEXT("T123 disengaged clutch output sample missing or invalid"));
				AddCheck(FMath::Abs(DisengagedInput) > 20.0f,
					TEXT("T123 clutch input not spinning while engine revved in neutral: ")
						+ FString::SanitizeFloat(DisengagedInput));
				AddCheck(FMath::Abs(DisengagedOutput) < FMath::Max(5.0f, FMath::Abs(DisengagedInput) * 0.25f),
					TEXT("T123 clutch output not near zero while disengaged: output=")
						+ FString::SanitizeFloat(DisengagedOutput) + TEXT(" input=")
						+ FString::SanitizeFloat(DisengagedInput));
				AddMetric(TEXT("t123_disengaged_input_omega"), DisengagedInput);
				AddMetric(TEXT("t123_disengaged_output_omega"), DisengagedOutput);

				FCirrovaGtPlan Plan;
				const bool bHasPlan = Component->GetAppliedGtPlan(Plan);
				AddCheck(bHasPlan, TEXT("T123 component has no applied GT plan"));
				if (bHasPlan)
				{
					AddCheck(PlanHasObservation(Plan, InputKey) && PlanHasObservation(Plan, OutputKey),
						TEXT("T123 GT plan missing clutch observations"));
				}
				AddCheck(!HasErrorDiagnostic(Component->GetTopologyDiagnostics()),
					TEXT("T123 topology diagnostics contain errors: ")
						+ DiagnosticCodes(Component->GetTopologyDiagnostics()));

				Component->SetClutch(0.0f);
				Vehicle->SetInputs(1.0f, 0.0f, 0.0f, 1);
				DriveStartLocation = Latest ? Latest->Location : FVector::ZeroVector;
				Phase = EPhase::Engaged;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::Engaged)
			{
				if (Elapsed - PhaseStart < 1.0f) { return; }

				FCirrovaObservationSample InputSample;
				FCirrovaObservationSample OutputSample;
				const bool bHasInput = Component->TryGetObservationSample(InputKey, InputSample)
					&& InputSample.bValid && FMath::IsFinite(InputSample.Value);
				const bool bHasOutput = Component->TryGetObservationSample(OutputKey, OutputSample)
					&& OutputSample.bValid && FMath::IsFinite(OutputSample.Value);
				AddCheck(bHasInput, TEXT("T123 engaged clutch input sample missing or invalid"));
				AddCheck(bHasOutput, TEXT("T123 engaged clutch output sample missing or invalid"));
				AddCheck(bHasInput && FMath::Abs(InputSample.Value) > 20.0f,
					TEXT("T123 engaged clutch input is too low: ")
						+ FString::SanitizeFloat(InputSample.Value));
				AddCheck(bHasOutput && FMath::Abs(OutputSample.Value) > 5.0f,
					TEXT("T123 engaged clutch output is near zero: ")
						+ FString::SanitizeFloat(OutputSample.Value));
				AddMetric(TEXT("t123_engaged_input_omega"), InputSample.Value);
				AddMetric(TEXT("t123_engaged_output_omega"), OutputSample.Value);

				AddCheck(Latest && Latest->Time == Now && Latest->IsFinite(),
					TEXT("T123 engaged drive sample missing or non-finite"));
				const float DisplacementM = Latest
					? static_cast<float>((Latest->Location - DriveStartLocation).Size2D() * 0.01)
					: 0.0f;
				const float SpeedMps = Latest ? static_cast<float>(Latest->Velocity.Size() * 0.01) : 0.0f;
				AddCheck(DisplacementM > 0.3f && SpeedMps > 0.2f,
					TEXT("T123 vehicle did not move after clutch engagement: displacement=")
						+ FString::SanitizeFloat(DisplacementM) + TEXT(" speed=")
						+ FString::SanitizeFloat(SpeedMps));
				AddMetric(TEXT("t123_drive_displacement_m"), DisplacementM);
				AddMetric(TEXT("t123_drive_speed_mps"), SpeedMps);
				AddCheck(!HasErrorDiagnostic(Component->GetTopologyDiagnostics()),
					TEXT("T123 topology diagnostics contain errors after drive"));
				Phase = EPhase::Done;
				Complete(TEXT("T123 clutch before/after observation passed"));
				return;
			}

			(void)bDisengagedInputValid;
		}
	};

#pragma endregion

#pragma region T124 PTO Reroute Without Actor Hierarchy Change

	class FT124PtoRerouteScenario final : public FCirrovaTestScenario
	{
	public:
		FT124PtoRerouteScenario() : FCirrovaTestScenario(TEXT("T124"), 20.0f) {}

	private:
		enum class EPhase { Settle, ApplyWait, BaselineDrive, StopAndReroute, RerouteWait, PostDrive, Done };
		EPhase Phase = EPhase::Settle;
		double PhaseStart = 0.0;
		FCirrovaVehicleTopologySpec StandardSpec;
		FCirrovaVehicleTopologySpec ReroutedSpec;
		FMotionSnapshot BaselineStarts[2];
		FMotionSnapshot PostStarts[2];
		FCirrovaRoleTopologySnapshot BeforeRerouteSnapshot;
		FCirrovaRoleTopologySnapshot AfterRerouteSnapshot;
		TArray<FString> HierarchyBefore;
		int32 VehicleCountBefore = 0;
		FName RemovedEdgeSource;
		FName RemovedEdgeTarget;
		bool bRemovedEdgeFound = false;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index == 0 ? -5.0f : 5.0f)),
					Setup
				);
				if (!Vehicle || !Vehicle->GetVehicleComponent())
				{
					Fail(TEXT("T124 vehicle spawn failed"));
					return;
				}
				Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("pto_control") : TEXT("pto_rerouted"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Control = Harness.GetVehicle(0);
			ACirrovaTestVehicle* Subject = Harness.GetVehicle(1);
			UCirrovaVehicleComponent* ControlComp = IsValid(Control) ? Control->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* SubjectComp = IsValid(Subject) ? Subject->GetVehicleComponent() : nullptr;
			if (!Control || !Subject || !ControlComp || !SubjectComp)
			{
				Fail(TEXT("T124 lost vehicle or component"));
				return;
			}

			if (Phase == EPhase::Settle)
			{
				if (Elapsed < 1.2f) { return; }
				for (int32 Index = 0; Index < 2; ++Index)
				{
					const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
					AddCheck(Latest && Latest->Time == Now && Latest->IsFinite(),
						TEXT("T124 baseline sample missing or non-finite"));
				}
				StandardSpec = ControlComp->BuildStandardVehicleTopology();
				FCirrovaCompiledTopology Compiled;
				const bool bValid = ValidateTopology(
					StandardSpec,
					FCirrovaModuleRegistry::Get().GetHostCapabilities(),
					Compiled
				);
				AddCheck(bValid && !Compiled.HasErrors(),
					TEXT("T124 standard topology validation failed: ") + DiagnosticCodes(Compiled.Diagnostics));

				for (int32 Index = 0; Index < 2; ++Index)
				{
					UCirrovaVehicleComponent* Component = Index == 0 ? ControlComp : SubjectComp;
					FString Error;
					const bool bSet = Component->TrySetVehicleTopology(StandardSpec, Error);
					const bool bRebuild = bSet && Component->TryRebuildTopology(Error);
					AddCheck(bSet && bRebuild,
						TEXT("T124 explicit standard topology apply failed: ") + Error);
					if (!bRebuild) { Fail(TEXT("")); return; }
				}
				Phase = EPhase::ApplyWait;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::ApplyWait)
			{
				if (Elapsed - PhaseStart < 0.9f) { return; }
				for (int32 Index = 0; Index < 2; ++Index)
				{
					const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
					AddCheck(Latest && Latest->Time == Now && Latest->IsFinite(),
						TEXT("T124 post-apply sample missing or non-finite"));
					BaselineStarts[Index] = CaptureMotionSnapshot(Latest);
					ACirrovaTestVehicle* Vehicle = Index == 0 ? Control : Subject;
					Vehicle->SetInputs(1.0f, 0.0f, 0.0f, 1);
				}
				Phase = EPhase::BaselineDrive;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::BaselineDrive)
			{
				if (Elapsed - PhaseStart < 0.9f) { return; }
				FMotionResult Motion[2];
				for (int32 Index = 0; Index < 2; ++Index)
				{
					const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
					Motion[Index] = EvaluateMotion(BaselineStarts[Index], Latest);
					AddCheck(Motion[Index].bValid && Motion[Index].DisplacementM > 0.5f,
						TEXT("T124 baseline standard topology did not drive forward"));
					AddMetric(TEXT("t124_baseline_disp_") + FString::FromInt(Index), Motion[Index].DisplacementM);
				}
				const float Tolerance = FMath::Max(0.35f, 0.25f * FMath::Max(
					Motion[0].DisplacementM, Motion[1].DisplacementM));
				AddCheck(FMath::Abs(Motion[0].DisplacementM - Motion[1].DisplacementM) <= Tolerance,
					TEXT("T124 baseline vehicles did not move equivalently"));

				for (int32 Index = 0; Index < 2; ++Index)
				{
					ACirrovaTestVehicle* Vehicle = Index == 0 ? Control : Subject;
					Vehicle->SetInputs(0.0f, 0.0f, 1.0f, 0);
					Vehicle->ZeroMotion();
				}
				Phase = EPhase::StopAndReroute;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::StopAndReroute)
			{
				if (Elapsed - PhaseStart < 0.7f) { return; }
				Control->SetInputs(0.0f, 0.0f, 0.0f, 0);
				Subject->SetInputs(0.0f, 0.0f, 0.0f, 0);
				Control->ZeroMotion();
				Subject->ZeroMotion();

				BeforeRerouteSnapshot = SubjectComp->GetRoleTopologySnapshot();
				HierarchyBefore = CaptureComponentNames(Subject);
				VehicleCountBefore = Harness.GetVehicleCount();

				// 定位 PtoTap 到 Clutch/Gearbox 的输入边并移除。
				FName PtoNodeId = NAME_None;
				for (const FCirrovaNodeSpec& Node : StandardSpec.Nodes)
				{
					if (Node.Kind == ENodeKind::PtoTap)
					{
						PtoNodeId = Node.StableId;
						break;
					}
				}
				if (PtoNodeId.IsNone())
				{
					Fail(TEXT("T124 standard topology has no PtoTap node"));
					return;
				}
				ReroutedSpec = StandardSpec;
				int32 RemoveIndex = INDEX_NONE;
				for (int32 EdgeIndex = 0; EdgeIndex < ReroutedSpec.Edges.Num(); ++EdgeIndex)
				{
					const FCirrovaEdgeSpec& Edge = ReroutedSpec.Edges[EdgeIndex];
					if (Edge.SourceNode != PtoNodeId) { continue; }
					const FCirrovaNodeSpec* TargetNode = FindNodeById(StandardSpec, Edge.TargetNode);
					if (!TargetNode) { continue; }
					if (TargetNode->Kind == ENodeKind::Gearbox || TargetNode->Kind == ENodeKind::Clutch)
					{
						RemoveIndex = EdgeIndex;
						RemovedEdgeSource = Edge.SourceNode;
						RemovedEdgeTarget = Edge.TargetNode;
						break;
					}
				}
				AddCheck(RemoveIndex != INDEX_NONE,
					TEXT("T124 could not find Pto -> Gearbox/Clutch edge in standard topology"));
				if (RemoveIndex == INDEX_NONE) { return; }
				bRemovedEdgeFound = true;
				ReroutedSpec.Edges.RemoveAt(RemoveIndex);
				AddCheck(ReroutedSpec.Edges.Num() == StandardSpec.Edges.Num() - 1,
					TEXT("T124 rerouted spec edge count did not drop by one"));

				FCirrovaCompiledTopology ReroutedCompiled;
				const bool bValid = ValidateTopology(
					ReroutedSpec,
					FCirrovaModuleRegistry::Get().GetHostCapabilities(),
					ReroutedCompiled
				);
				AddCheck(bValid && !ReroutedCompiled.HasErrors(),
					TEXT("T124 rerouted topology validation failed: ") + DiagnosticCodes(ReroutedCompiled.Diagnostics));

				FString Error;
				const bool bSet = SubjectComp->TrySetVehicleTopology(ReroutedSpec, Error);
				const bool bRebuild = bSet && SubjectComp->TryRebuildTopology(Error);
				AddCheck(bSet, TEXT("T124 rerouted topology rejected: ") + Error);
				AddCheck(bRebuild, TEXT("T124 rerouted topology rebuild failed: ") + Error);
				if (!bRebuild) { Fail(TEXT("")); return; }

				Phase = EPhase::RerouteWait;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::RerouteWait)
			{
				if (Elapsed - PhaseStart < 0.6f) { return; }
				AfterRerouteSnapshot = SubjectComp->GetRoleTopologySnapshot();
				AddCheck(AfterRerouteSnapshot.GraphEdgeCount < BeforeRerouteSnapshot.GraphEdgeCount,
					TEXT("T124 reroute did not reduce graph edge count"));
				AddCheck(AfterRerouteSnapshot.RotationalIslandCount != BeforeRerouteSnapshot.RotationalIslandCount,
					TEXT("T124 reroute did not change rotational island count"));
				AddMetric(TEXT("t124_edges_before"), BeforeRerouteSnapshot.GraphEdgeCount);
				AddMetric(TEXT("t124_edges_after"), AfterRerouteSnapshot.GraphEdgeCount);
				AddMetric(TEXT("t124_islands_before"), BeforeRerouteSnapshot.RotationalIslandCount);
				AddMetric(TEXT("t124_islands_after"), AfterRerouteSnapshot.RotationalIslandCount);

				const TArray<FString> HierarchyAfter = CaptureComponentNames(Subject);
				AddCheck(StringArraysEqual(HierarchyAfter, HierarchyBefore),
					TEXT("T124 reroute changed actor component hierarchy"));
				AddCheck(Harness.GetVehicleCount() == VehicleCountBefore,
					TEXT("T124 reroute changed spawned vehicle count"));
				AddCheck(Harness.GetVehicle(1) == Subject,
					TEXT("T124 subject vehicle instance changed"));
				AddCheck(SubjectComp->HasExplicitVehicleTopology(),
					TEXT("T124 rerouted topology flag not set"));
				AddCheck(!HasErrorDiagnostic(SubjectComp->GetTopologyDiagnostics()),
					TEXT("T124 reroute emitted topology errors: ")
						+ DiagnosticCodes(SubjectComp->GetTopologyDiagnostics()));

				for (int32 Index = 0; Index < 2; ++Index)
				{
					const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
					AddCheck(Latest && Latest->Time == Now && Latest->IsFinite(),
						TEXT("T124 post-reroute sample missing or non-finite"));
					PostStarts[Index] = CaptureMotionSnapshot(Latest);
					ACirrovaTestVehicle* Vehicle = Index == 0 ? Control : Subject;
					Vehicle->SetInputs(1.0f, 0.0f, 0.0f, 1);
				}
				Phase = EPhase::PostDrive;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::PostDrive)
			{
				if (Elapsed - PhaseStart < 0.9f) { return; }
				FMotionResult ControlMotion;
				FMotionResult SubjectMotion;
				{
					const FCirrovaTestVehicleSample* Latest0 = Harness.GetLatest(0);
					ControlMotion = EvaluateMotion(PostStarts[0], Latest0);
				}
				{
					const FCirrovaTestVehicleSample* Latest1 = Harness.GetLatest(1);
					SubjectMotion = EvaluateMotion(PostStarts[1], Latest1);
				}
				AddCheck(ControlMotion.bValid && ControlMotion.DisplacementM > 0.5f,
					TEXT("T124 control vehicle failed to drive after subject reroute"));
				AddCheck(SubjectMotion.bValid, TEXT("T124 subject post-reroute sample invalid"));
				AddCheck(SubjectMotion.DisplacementM < FMath::Max(0.25f, ControlMotion.DisplacementM * 0.25f),
					TEXT("T124 rerouted PTO still drove vehicle: subject=")
						+ FString::SanitizeFloat(SubjectMotion.DisplacementM) + TEXT(" control=")
						+ FString::SanitizeFloat(ControlMotion.DisplacementM));
				AddCheck(SubjectMotion.SpeedMps < FMath::Max(0.3f, ControlMotion.SpeedMps * 0.3f),
					TEXT("T124 rerouted PTO still accelerated vehicle: subject=")
						+ FString::SanitizeFloat(SubjectMotion.SpeedMps) + TEXT(" control=")
						+ FString::SanitizeFloat(ControlMotion.SpeedMps));
				AddMetric(TEXT("t124_control_post_disp_m"), ControlMotion.DisplacementM);
				AddMetric(TEXT("t124_rerouted_post_disp_m"), SubjectMotion.DisplacementM);
				AddMetric(TEXT("t124_control_post_speed_mps"), ControlMotion.SpeedMps);
				AddMetric(TEXT("t124_rerouted_post_speed_mps"), SubjectMotion.SpeedMps);

				// 纯拓扑验证：移除一根轴输入边后，该轴轮端不再与动力源同一旋转岛。
				FCirrovaVehicleTopologySpec AxleVariant = StandardSpec;
				FName CenterKindNode = NAME_None;
				for (const FCirrovaNodeSpec& Node : StandardSpec.Nodes)
				{
					if (Node.Kind == ENodeKind::CenterDifferential || Node.Kind == ENodeKind::CenterAxle)
					{
						CenterKindNode = Node.StableId;
						break;
					}
				}
				int32 AxleEdgeIndex = INDEX_NONE;
				for (int32 EdgeIndex = 0; EdgeIndex < AxleVariant.Edges.Num(); ++EdgeIndex)
				{
					const FCirrovaEdgeSpec& Edge = AxleVariant.Edges[EdgeIndex];
					const FCirrovaNodeSpec* SourceNode = FindNodeById(StandardSpec, Edge.SourceNode);
					const FCirrovaNodeSpec* TargetNode = FindNodeById(StandardSpec, Edge.TargetNode);
					if (!SourceNode || !TargetNode) { continue; }
					const bool bTargetIsAxle = TargetNode->Kind == ENodeKind::Axle
						|| TargetNode->Kind == ENodeKind::Differential;
					const bool bSourceIsCenter = SourceNode->Kind == ENodeKind::CenterDifferential
						|| SourceNode->Kind == ENodeKind::CenterAxle
						|| (SourceNode->Kind == ENodeKind::Gearbox && CenterKindNode.IsNone());
					if (bTargetIsAxle && bSourceIsCenter)
					{
						AxleEdgeIndex = EdgeIndex;
						break;
					}
				}
				AddCheck(AxleEdgeIndex != INDEX_NONE,
					TEXT("T124 could not find center -> axle input edge for axle rewire check"));
				if (AxleEdgeIndex != INDEX_NONE)
				{
					AxleVariant.Edges.RemoveAt(AxleEdgeIndex);
					FCirrovaCompiledTopology AxleCompiled;
					const bool bAxleValid = ValidateTopology(
						AxleVariant,
						FCirrovaModuleRegistry::Get().GetHostCapabilities(),
						AxleCompiled
					);
					AddCheck(bAxleValid && !AxleCompiled.HasErrors(),
						TEXT("T124 axle rewire topology validation failed: ")
							+ DiagnosticCodes(AxleCompiled.Diagnostics));
					if (bAxleValid)
					{
						const CirrovaContainer::FPortId PowerPort =
							AxleCompiled.Port(FName(TEXT("Engine.Main")), FName(TEXT("shaft")));
						AddCheck(PowerPort.IsValid(), TEXT("T124 axle rewire missing power port"));
						int32 DisconnectedWheels = 0;
						for (const FCirrovaNodeSpec& Node : AxleVariant.Nodes)
						{
							if (Node.Kind != ENodeKind::Wheel) { continue; }
							const CirrovaContainer::FPortId WheelPort =
								AxleCompiled.Port(Node.StableId, FName(TEXT("shaft")));
							const int32 IslandA = FindIslandIndexContaining(AxleCompiled, PowerPort);
							const int32 IslandB = FindIslandIndexContaining(AxleCompiled, WheelPort);
							if (IslandA != INDEX_NONE && IslandB != INDEX_NONE && IslandA != IslandB)
							{
								++DisconnectedWheels;
							}
						}
						AddCheck(DisconnectedWheels > 0,
							TEXT("T124 axle rewire did not isolate any wheel from power source island"));
						AddMetric(TEXT("t124_axle_rewire_disconnected_wheels"), DisconnectedWheels);
					}
				}

				AddCheck(bRemovedEdgeFound && !RemovedEdgeSource.IsNone() && !RemovedEdgeTarget.IsNone(),
					TEXT("T124 removed PTO edge identity not recorded"));
				Phase = EPhase::Done;
				Complete(TEXT("T124 PTO reroute changed drive without actor hierarchy change"));
				return;
			}
		}
	};

#pragma endregion

#pragma region T125 Dual Power Sources and Shared Shaft Coupling

	class FT125DualPowerSourceScenario final : public FCirrovaTestScenario
	{
	public:
		FT125DualPowerSourceScenario() : FCirrovaTestScenario(TEXT("T125"), 10.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			const uint64 CapsDefault = CirrovaHostCapability::Default;
			const uint64 CapsAll = CirrovaHostCapability::All;
			const FCirrovaVehicleTopologySpec Spec = MakeTwoSourceTopology();

			FCirrovaCompiledTopology DefaultOut;
			const bool bDefaultValid = ValidateTopology(Spec, CapsDefault, DefaultOut);
			AddCheck(bDefaultValid && !DefaultOut.HasErrors(),
				TEXT("T125 two-source topology default capability validation failed: ")
					+ DiagnosticCodes(DefaultOut.Diagnostics));
			FCirrovaCompiledTopology AllOut;
			const bool bAllValid = ValidateTopology(Spec, CapsAll, AllOut);
			AddCheck(bAllValid && !AllOut.HasErrors(),
				TEXT("T125 two-source topology all capability validation failed: ")
					+ DiagnosticCodes(AllOut.Diagnostics));
			CirrovaContainer::FGraph Graph;
			FCirrovaCompiledTopology GraphOut;
			const bool bCompileOk = CompileTopology(Spec, Graph, CapsDefault, GraphOut);
			AddCheck(bCompileOk && !GraphOut.HasErrors(),
				TEXT("T125 CompileTopology failed: ") + DiagnosticCodes(GraphOut.Diagnostics));

			AddCheck(DefaultOut.PowerSourceNodes.Contains(FName(TEXT("Engine.A")))
				&& DefaultOut.PowerSourceNodes.Contains(FName(TEXT("Engine.B"))),
				TEXT("T125 PowerSourceNodes missing Engine.A/Engine.B"));
			AddCheck(DefaultOut.PowerSourceNodes.Num() == 2,
				TEXT("T125 PowerSourceNodes count is not 2"));
			AddCheck(DefaultOut.DrivenWheelNodes.Contains(FName(TEXT("Wheel.1")))
				&& DefaultOut.DrivenWheelNodes.Contains(FName(TEXT("Wheel.2"))),
				TEXT("T125 DrivenWheelNodes missing Wheel.1/Wheel.2"));
			AddCheck(DefaultOut.PrimaryPowerSourceNode == FName(TEXT("Engine.A")),
				TEXT("T125 primary power source node is not Engine.A"));
			const CirrovaContainer::FPortId EngineAShaft = DefaultOut.Port(FName(TEXT("Engine.A")), FName(TEXT("shaft")));
			const CirrovaContainer::FPortId EngineBShaft = DefaultOut.Port(FName(TEXT("Engine.B")), FName(TEXT("shaft")));
			AddCheck(DefaultOut.PrimaryTachometerPort.IsValid()
				&& DefaultOut.PrimaryTachometerPort == EngineAShaft,
				TEXT("T125 primary tachometer port is not Engine.A shaft"));
			AddCheck(DefaultOut.PrimaryTachometerPort != EngineBShaft,
				TEXT("T125 primary tachometer port incorrectly matches Engine.B shaft"));
			AddCheck(DefaultOut.Compiled.DrivetrainIslands().size() >= 2,
				TEXT("T125 separated drivetrain groups did not compile into multiple islands"));

			// 共享轴耦合变体：两个动力源直接耦合到 Wheel.1.shaft，无 Knuckle.1.shaft 占位。
			FCirrovaVehicleTopologySpec Shared = Spec;
			const FName AxleAName(TEXT("Axle.A"));
			const FName AxleBName(TEXT("Axle.B"));
			const FName Knuckle1Name(TEXT("Knuckle.1"));
			const FName ShaftPort(TEXT("shaft"));
			Shared.Edges.RemoveAll([&](const FCirrovaEdgeSpec& Edge)
			{
				if (Edge.SourceNode == AxleAName || Edge.TargetNode == AxleAName
					|| Edge.SourceNode == AxleBName || Edge.TargetNode == AxleBName)
				{
					return true;
				}
				return Edge.SourceNode == Knuckle1Name && Edge.SourcePort == ShaftPort;
			});
			Shared.Edges.Add(MakeEdgeSpec(TEXT("Engine.A"), TEXT("shaft"), TEXT("Wheel.1"), TEXT("shaft")));
			Shared.Edges.Add(MakeEdgeSpec(TEXT("Engine.B"), TEXT("shaft"), TEXT("Wheel.1"), TEXT("shaft")));

			FCirrovaCompiledTopology SharedOut;
			const bool bSharedValid = ValidateTopology(Shared, CapsAll, SharedOut);
			AddCheck(bSharedValid && !SharedOut.HasErrors(),
				TEXT("T125 shared shaft topology validation failed: ") + DiagnosticCodes(SharedOut.Diagnostics));
			if (bSharedValid)
			{
				const CirrovaContainer::FPortId SharedA =
					SharedOut.Port(FName(TEXT("Engine.A")), FName(TEXT("shaft")));
				const CirrovaContainer::FPortId SharedB =
					SharedOut.Port(FName(TEXT("Engine.B")), FName(TEXT("shaft")));
				const CirrovaContainer::FPortId SharedWheel =
					SharedOut.Port(FName(TEXT("Wheel.1")), FName(TEXT("shaft")));
				TArray<CirrovaContainer::FPortId> TargetPorts;
				TargetPorts.Add(SharedA);
				TargetPorts.Add(SharedB);
				TargetPorts.Add(SharedWheel);
				AddCheck(SharedA.IsValid() && SharedB.IsValid() && SharedWheel.IsValid(),
					TEXT("T125 shared shaft topology missing engine/wheel shaft ports"));
				AddCheck(IslandContainsAll(SharedOut, TargetPorts),
					TEXT("T125 shared shaft topology has no island containing both engines and Wheel.1.shaft"));
				AddCheck(SharedOut.DrivenWheelNodes.Contains(FName(TEXT("Wheel.1"))),
					TEXT("T125 shared shaft topology did not mark Wheel.1 driven"));
				AddMetric(TEXT("t125_shared_island_count"),
					static_cast<double>(SharedOut.Compiled.DrivetrainIslands().size()));
			}

			// 多源但缺少 PrimaryPowerSource 必须报 AmbiguousPrimarySource。
			FCirrovaVehicleTopologySpec NoPrimary = Spec;
			NoPrimary.PrimaryPowerSource = NAME_None;
			FCirrovaCompiledTopology NoPrimaryOut;
			const bool bNoPrimaryOk = ValidateTopology(NoPrimary, CapsDefault, NoPrimaryOut);
			AddCheck(!bNoPrimaryOk,
				TEXT("T125 multi-source topology without PrimaryPowerSource was accepted"));
			AddCheck(HasDiagnosticCode(NoPrimaryOut.Diagnostics, TEXT("Topology.AmbiguousPrimarySource")),
				TEXT("T125 missing AmbiguousPrimarySource diagnostic when primary absent: ")
					+ DiagnosticCodes(NoPrimaryOut.Diagnostics));

			// 主源改为 Engine.B 且取消主仪表观测后，主仪表回退端口必须跟随 Engine.B 而非首个匹配。
			FCirrovaVehicleTopologySpec Fallback = Spec;
			Fallback.PrimaryPowerSource = FName(TEXT("Engine.B"));
			for (FCirrovaObservationSpec& Observation : Fallback.Observations)
			{
				Observation.bPrimaryTachometer = false;
			}
			FCirrovaCompiledTopology FallbackOut;
			const bool bFallbackOk = ValidateTopology(Fallback, CapsDefault, FallbackOut);
			AddCheck(bFallbackOk && !FallbackOut.HasErrors(),
				TEXT("T125 fallback-primary topology validation failed: ")
					+ DiagnosticCodes(FallbackOut.Diagnostics));
			AddCheck(FallbackOut.PrimaryPowerSourceNode == FName(TEXT("Engine.B")),
				TEXT("T125 fallback primary power source node is not Engine.B"));
			const CirrovaContainer::FPortId FallbackB =
				FallbackOut.Port(FName(TEXT("Engine.B")), FName(TEXT("shaft")));
			const CirrovaContainer::FPortId FallbackA =
				FallbackOut.Port(FName(TEXT("Engine.A")), FName(TEXT("shaft")));
			AddCheck(FallbackOut.PrimaryTachometerPort.IsValid()
				&& FallbackOut.PrimaryTachometerPort == FallbackB
				&& FallbackOut.PrimaryTachometerPort != FallbackA,
				TEXT("T125 primary tachometer fallback did not follow PrimaryPowerSource"));

			Complete(TEXT("T125 dual power sources, shared shaft coupling and primary-source diagnostics passed"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T126 Topology Diagnostics

	class FT126DiagnosticsScenario final : public FCirrovaTestScenario
	{
	public:
		FT126DiagnosticsScenario() : FCirrovaTestScenario(TEXT("T126"), 10.0f) {}

	private:
		void ExpectFailure(
			const FCirrovaVehicleTopologySpec& Spec,
			const TCHAR* ExpectedCode,
			const TCHAR* Label
		)
		{
			FCirrovaCompiledTopology Out;
			const bool bOk = ValidateTopology(
				Spec,
				FCirrovaModuleRegistry::Get().GetHostCapabilities(),
				Out
			);
			AddCheck(!bOk, FString(Label) + TEXT(": invalid topology was accepted"));
			AddCheck(HasDiagnosticCode(Out.Diagnostics, ExpectedCode),
				FString(Label) + TEXT(": expected ") + FString(ExpectedCode)
					+ TEXT(" but got [") + DiagnosticCodes(Out.Diagnostics) + TEXT("]"));
			AddMetric(FString(Label) + TEXT("_error_count"), Out.Diagnostics.Num());
		}

		void OnBegin(FCirrovaTestHarness&) override
		{
			const FCirrovaVehicleTopologySpec Base = MakeTwoSourceTopology();
			const uint64 HostCaps = FCirrovaModuleRegistry::Get().GetHostCapabilities();

			FCirrovaCompiledTopology BaseOut;
			const bool bBaseOk = ValidateTopology(Base, HostCaps, BaseOut);
			AddCheck(bBaseOk && !BaseOut.HasErrors(),
				TEXT("T126 baseline explicit topology failed: ") + DiagnosticCodes(BaseOut.Diagnostics));

			// Domain mismatch: Spatial source -> Rotational target.
			{
				FCirrovaVehicleTopologySpec Spec = Base;
				Spec.Edges.Add(MakeEdgeSpec(TEXT("Chassis"), TEXT("mount0"), TEXT("Wheel.1"), TEXT("shaft")));
				ExpectFailure(Spec, TEXT("Topology.DomainMismatch"), TEXT("t126_domain"));
			}

			// Direction incompatible: signal input -> signal output.
			{
				FCirrovaVehicleTopologySpec Spec = Base;
				Spec.Edges.Add(MakeEdgeSpec(TEXT("Knuckle.1"), TEXT("steering"), TEXT("Cockpit"), TEXT("throttle")));
				ExpectFailure(Spec, TEXT("Topology.DirectionIncompatible"), TEXT("t126_direction"));
			}

			// Capacity exceeded: two edges target single-capacity Engine.A.throttle.
			{
				FCirrovaVehicleTopologySpec Spec = Base;
				Spec.Edges.Add(MakeEdgeSpec(TEXT("Cockpit"), TEXT("throttle"), TEXT("Engine.A"), TEXT("throttle")));
				Spec.Edges.Add(MakeEdgeSpec(TEXT("Cockpit"), TEXT("steering"), TEXT("Engine.A"), TEXT("throttle")));
				ExpectFailure(Spec, TEXT("Topology.CapacityExceeded"), TEXT("t126_capacity"));
			}

			// Unknown port.
			{
				FCirrovaVehicleTopologySpec Spec = Base;
				Spec.Edges.Add(MakeEdgeSpec(TEXT("Cockpit"), TEXT("throttle"), TEXT("Engine.A"), TEXT("nope")));
				ExpectFailure(Spec, TEXT("Topology.UnknownPort"), TEXT("t126_unknown_port"));
			}

			// Signal cycle between two splitters.
			{
				FCirrovaVehicleTopologySpec Spec = Base;
				FCirrovaNodeSpec SplitterA = MakeNodeSpec(TEXT("SplitterA"), ENodeKind::SignalSplitter);
				SplitterA.SignalOutputCount = 1;
				Spec.Nodes.Add(MoveTemp(SplitterA));
				FCirrovaNodeSpec SplitterB = MakeNodeSpec(TEXT("SplitterB"), ENodeKind::SignalSplitter);
				SplitterB.SignalOutputCount = 1;
				Spec.Nodes.Add(MoveTemp(SplitterB));
				Spec.Edges.Add(MakeEdgeSpec(TEXT("SplitterA"), TEXT("out0"), TEXT("SplitterB"), TEXT("in")));
				Spec.Edges.Add(MakeEdgeSpec(TEXT("SplitterB"), TEXT("out0"), TEXT("SplitterA"), TEXT("in")));
				ExpectFailure(Spec, TEXT("Topology.Cycle"), TEXT("t126_cycle"));
			}

			// Unknown capability: topology has rotational power but host lacks Drivetrain1D.
			{
				FCirrovaCompiledTopology Out;
				const bool bOk = ValidateTopology(Base, 0, Out);
				AddCheck(!bOk, TEXT("T126 topology with zero capabilities was accepted"));
				AddCheck(HasDiagnosticCode(Out.Diagnostics, TEXT("Topology.UnknownCapability")),
					TEXT("T126 missing UnknownCapability diagnostic: ") + DiagnosticCodes(Out.Diagnostics));
			}

			// Unknown primary source (single source but PrimaryPowerSource points elsewhere).
			{
				FCirrovaVehicleTopologySpec Spec = Base;
				Spec.Providers.RemoveAll([](const FCirrovaProviderEntry& Provider)
				{
					return Provider.Role == FName(TEXT("Power.B"));
				});
				Spec.PrimaryPowerSource = FName(TEXT("Engine.B"));
				ExpectFailure(Spec, TEXT("Topology.UnknownPrimarySource"), TEXT("t126_unknown_primary"));
			}

			// Multi-source ambiguity also covered here.
			{
				FCirrovaVehicleTopologySpec Spec = Base;
				Spec.PrimaryPowerSource = NAME_None;
				ExpectFailure(Spec, TEXT("Topology.AmbiguousPrimarySource"), TEXT("t126_ambiguous_primary"));
			}

			// Container-level mode ambiguity.
			{
				CirrovaContainer::FGraph Graph;
				auto SourceNode = Graph.AddNode(std::make_shared<CirrovaContainer::FCockpitInput>());
				CirrovaContainer::FPortDescriptor InputPort;
				InputPort.Name = "signal";
				InputPort.Domain = CirrovaContainer::EDomain::SignalScalar;
				InputPort.Direction = CirrovaContainer::EDirection::Input;
				InputPort.MaxConnections = 1;

				CirrovaContainer::FExecutionModeDesc ModeA;
				ModeA.ModeId = 1;
				ModeA.Priority = 0;
				ModeA.ClassMask = CirrovaContainer::ExecutionClassBit(CirrovaContainer::EExecutionClass::Effector);
				ModeA.RequiredPorts = {0};
				CirrovaContainer::FExecutionModeDesc ModeB = ModeA;
				ModeB.ModeId = 2;

				auto ModuleNode = Graph.AddNode(std::make_shared<CirrovaContainer::FExternalModule>(
					CirrovaContainer::FExternalModule::WithMetadataAndModes(
						3002u,
						7101u,
						CirrovaContainer::EExecutionClass::Effector,
						std::vector<CirrovaContainer::FPortDescriptor>{InputPort},
						std::vector<CirrovaContainer::FExecutionModeDesc>{ModeA, ModeB}
					)
				));
				const CirrovaContainer::FPortId SourcePort = Graph.GetNodePort(SourceNode, 0);
				const CirrovaContainer::FPortId TargetPort = Graph.GetNodePort(ModuleNode, 0);
				AddCheck(Graph.Connect(SourcePort, TargetPort),
					TEXT("T126 mode ambiguity graph connection failed"));

				CirrovaContainer::FCompiledVehicle Compiled;
				CirrovaContainer::FCompileError Error;
				const bool bCompiled = CirrovaContainer::CompileWithCapabilities(Graph, 0, Compiled, &Error);
				AddCheck(!bCompiled, TEXT("T126 ambiguous mode graph compiled successfully"));
				AddCheck(Error.Kind == CirrovaContainer::ECompileErrorKind::ModeAmbiguous,
					TEXT("T126 mode ambiguity diagnostic kind mismatch"));
				AddCheck(!Error.ToString().empty(), TEXT("T126 mode ambiguity diagnostic text empty"));
			}

			Complete(TEXT("T126 topology diagnostics (domain, capacity, unknown port, cycle, capability, mode, multi-source) passed"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T127 Revision Switching, Layout Pairing and Lazy Events

	class FT127RevisionHistoryScenario final : public FCirrovaTestScenario
	{
	public:
		FT127RevisionHistoryScenario() : FCirrovaTestScenario(TEXT("T127"), 20.0f) {}

		~FT127RevisionHistoryScenario() override
		{
			UnbindEvents();
		}

	private:
		enum class EPhase { Warmup, ConfirmWait, Done };
		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		int64 RevisionBefore = 0;
		int64 RevisionB = 0;
		int64 RevisionC = 0;
		TWeakObjectPtr<UCirrovaVehicleComponent> BoundComponent;
		FDelegateHandle ModuleAddedHandle;
		FDelegateHandle ModuleRemovedHandle;
		FDelegateHandle PlanRevisionHandle;
		TArray<int64> AddedModuleIds;
		TArray<int64> RemovedModuleIds;
		TArray<int64> AppliedRevisions;
		int64 T127PropellerId = 102;
		int64 T127ThrusterId = 103;

		static FCirrovaPlanModuleRef MakeModuleRef(const int64 StableId)
		{
			FCirrovaPlanModuleRef Ref;
			Ref.TypeId = FName(TEXT("T127Module"));
			Ref.StableId = StableId;
			return Ref;
		}

		void BindEvents(UCirrovaVehicleComponent* Component)
		{
			UnbindEvents();
			if (!Component) { return; }
			BoundComponent = Component;
			ModuleAddedHandle = Component->OnModuleAddedNative.AddLambda(
				[this](FName, int64 StableId, int32)
				{
					AddedModuleIds.Add(StableId);
				});
			ModuleRemovedHandle = Component->OnModuleRemovedNative.AddLambda(
				[this](FName, int64 StableId, int32)
				{
					RemovedModuleIds.Add(StableId);
				});
			PlanRevisionHandle = Component->OnPlanRevisionAppliedNative.AddLambda(
				[this](const int64 AppliedRevision)
				{
					AppliedRevisions.Add(AppliedRevision);
				});
		}

		void UnbindEvents()
		{
			if (UCirrovaVehicleComponent* Component = BoundComponent.Get())
			{
				if (ModuleAddedHandle.IsValid()) { Component->OnModuleAddedNative.Remove(ModuleAddedHandle); }
				if (ModuleRemovedHandle.IsValid()) { Component->OnModuleRemovedNative.Remove(ModuleRemovedHandle); }
				if (PlanRevisionHandle.IsValid()) { Component->OnPlanRevisionAppliedNative.Remove(PlanRevisionHandle); }
			}
			BoundComponent.Reset();
			ModuleAddedHandle.Reset();
			ModuleRemovedHandle.Reset();
			PlanRevisionHandle.Reset();
		}

		static FCirrovaModuleGraphDocument MakeModuleDocument(
			const int64 AssemblyId,
			const FName TypeId,
			const int64 ModuleStableId
		)
		{
			FCirrovaModuleGraphDocument Doc;
			Doc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
			Doc.AssemblyId = AssemblyId;
			FCirrovaGraphModule Module;
			Module.StableId = ModuleStableId;
			Module.TypeId = TypeId;
			Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
			Module.LocalTransform = FTransform::Identity;
			Doc.Modules.Add(MoveTemp(Module));
			return Doc;
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			// 纯 C++：FCirrovaPlanRevisionHistory 修订/布局配对与跳过事件。
			FCirrovaPlanRevisionHistory History;
			History.Reset();
			FCirrovaPlanRevisionLayout LayoutA;
			LayoutA.Revision = 1;
			LayoutA.LayoutId = 10;
			LayoutA.Modules = {MakeModuleRef(1)};
			FCirrovaPlanRevisionLayout LayoutB;
			LayoutB.Revision = 2;
			LayoutB.LayoutId = 11;
			LayoutB.Modules = {MakeModuleRef(1), MakeModuleRef(2)};
			FCirrovaPlanRevisionLayout LayoutC;
			LayoutC.Revision = 3;
			LayoutC.LayoutId = 12;
			LayoutC.Modules = {MakeModuleRef(1), MakeModuleRef(3)};
			History.Register(LayoutA);
			History.Register(LayoutB);
			History.Register(LayoutC);

			FCirrovaPlanTransition Transition;
			const bool bFirstConfirm = History.Confirm(1, 10, Transition);
			AddCheck(bFirstConfirm, TEXT("T127 first confirmation of revision 1 failed"));
			AddCheck(Transition.bFirstConfirmation, TEXT("T127 first confirmation did not mark bFirstConfirmation"));
			AddCheck(Transition.PreviousRevision == 0 && Transition.NewRevision == 1 && Transition.LayoutId == 10,
				TEXT("T127 first transition revision/layout mismatch"));
			AddCheck(Transition.Added.Num() == 0 && Transition.Removed.Num() == 0,
				TEXT("T127 first confirmation must not emit module add/remove events"));
			AddCheck(History.GetConfirmedRevision() == 1 && History.GetConfirmedLayoutId() == 10,
				TEXT("T127 confirmed revision/layout after first confirm mismatch"));

			// 直接确认 C，跳过 B：事件只对比 A 与 C，不包含 B 专有模块的增删。
			const bool bConfirmC = History.Confirm(3, 12, Transition);
			AddCheck(bConfirmC, TEXT("T127 direct confirmation of revision 3 failed"));
			AddCheck(!Transition.bFirstConfirmation, TEXT("T127 second confirmation marked first"));
			AddCheck(Transition.PreviousRevision == 1 && Transition.NewRevision == 3 && Transition.LayoutId == 12,
				TEXT("T127 direct C transition revision/layout mismatch"));
			bool bAddedModule3 = false;
			bool bSawModule2 = false;
			for (const FCirrovaPlanModuleRef& Ref : Transition.Added)
			{
				if (Ref.StableId == 3) { bAddedModule3 = true; }
				if (Ref.StableId == 2) { bSawModule2 = true; }
			}
			for (const FCirrovaPlanModuleRef& Ref : Transition.Removed)
			{
				if (Ref.StableId == 2) { bSawModule2 = true; }
			}
			AddCheck(bAddedModule3, TEXT("T127 skipped-B transition did not add module 3"));
			AddCheck(!bSawModule2, TEXT("T127 skipped-B transition leaked B-only module 2 event"));
			AddMetric(TEXT("t127_transition_added_count"), Transition.Added.Num());
			AddMetric(TEXT("t127_transition_removed_count"), Transition.Removed.Num());

			const FCirrovaPlanRevisionLayout* FoundB = History.Find(2);
			AddCheck(FoundB != nullptr && FoundB->LayoutId == 11 && FoundB->Modules.Num() == 2,
				TEXT("T127 Find(2) did not preserve skipped revision B layout"));

			AddCheck(History.IsStaleOutput(1, 10, 12), TEXT("T127 stale revision 1 frame was not rejected"));
			AddCheck(History.IsStaleOutput(2, 11, 12), TEXT("T127 stale revision 2 frame was not rejected"));
			AddCheck(!History.IsStaleOutput(3, 12, 12), TEXT("T127 current revision 3 frame was rejected"));
			AddCheck(History.IsStaleOutput(3, 99, 12), TEXT("T127 mismatched layout frame was not rejected"));

			FCirrovaPlanTransition RejectedTransition;
			AddCheck(!History.Confirm(2, 11, RejectedTransition),
				TEXT("T127 confirming older revision B after C was accepted"));
			AddCheck(!History.Confirm(4, 13, RejectedTransition),
				TEXT("T127 confirming unregistered revision 4 was accepted"));
			AddCheck(History.GetConfirmedRevision() == 3,
				TEXT("T127 rejected confirmations changed confirmed revision"));

			// 表现项独立于物理修订：更新所有布局的 GT 表现摘要，行为槽位保持空表并由行为系统接管。
			TArray<FCirrovaGtPresentationEntry> PresentationEntries;
			FCirrovaGtPresentationEntry PresentationEntry;
			PresentationEntry.BindingIndex = 0;
			PresentationEntry.BindingName = FName(TEXT("T127PurePresentation"));
			PresentationEntry.RoleName = FName(TEXT("FrontLeft"));
			PresentationEntry.Source = 2;
			PresentationEntry.TargetKind = 3;
			PresentationEntry.bEnabled = true;
			PresentationEntries.Add(PresentationEntry);
			History.UpdatePresentation(PresentationEntries);
			for (const uint64 Rev : {1, 2, 3})
			{
				const FCirrovaPlanRevisionLayout* Layout = History.Find(Rev);
				AddCheck(Layout != nullptr && Layout->GtPlan.Presentation.Num() == 1
					&& Layout->GtPlan.Presentation[0].BindingName == FName(TEXT("T127PurePresentation"))
					&& Layout->GtPlan.Behaviors.IsEmpty(),
					TEXT("T127 presentation/behavior GT plan layout mismatch"));
			}

			// 组件集成：同一 GT tick 连续提交 B、C，PT 跳过 B。
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f),
				Setup
			);
			if (!Vehicle || !Vehicle->GetVehicleComponent())
			{
				Fail(TEXT("T127 vehicle spawn failed"));
				return;
			}
			Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
			Harness.SetVehicleLabel(0, TEXT("revision_pairing"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle || !Component)
			{
				Fail(TEXT("T127 lost vehicle or component"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				if (Harness.GetRegisteredVehicleCount() < 1) { return; }
				if (Component->GetAppliedModuleRevision() <= 0
					|| Component->GetConfirmedModuleRevision() <= 0)
				{
					if (Elapsed > 4.0f) { Fail(TEXT("T127 initial revision was not confirmed")); }
					return;
				}
				RevisionBefore = Component->GetConfirmedModuleRevision();
				AddMetric(TEXT("t127_revision_before"), static_cast<double>(RevisionBefore));
				RevisionB = RevisionBefore + 1;
				RevisionC = RevisionBefore + 2;

				UCirrovaTestPresentationTarget* CustomTarget =
					NewObject<UCirrovaTestPresentationTarget>(Vehicle, TEXT("T127PresentationTarget"));
				FCirrovaPresentationBinding PresentationBinding;
				PresentationBinding.BindingName = FName(TEXT("T127PlanPresentation"));
				PresentationBinding.Source = ECirrovaPresentationSource::EngineRPM;
				PresentationBinding.TargetKind = ECirrovaPresentationTargetKind::CustomTarget;
				PresentationBinding.CustomTarget = CustomTarget;
				Component->SetPresentationBindings({ PresentationBinding });

				BindEvents(Component);
				AddedModuleIds.Reset();
				RemovedModuleIds.Reset();
				AppliedRevisions.Reset();

				const FCirrovaModuleGraphDocument DocB =
					MakeModuleDocument(127, FName(TEXT("Propeller")), T127PropellerId);
				const FCirrovaModuleGraphDocument DocC =
					MakeModuleDocument(127, FName(TEXT("Thruster")), T127ThrusterId);
				FString ValidateErrorB;
				FString ValidateErrorC;
				AddCheck(DocB.Validate(ValidateErrorB), TEXT("T127 document B invalid: ") + ValidateErrorB);
				AddCheck(DocC.Validate(ValidateErrorC), TEXT("T127 document C invalid: ") + ValidateErrorC);

				FString ErrorB;
				FString ErrorC;
				const bool bAcceptedB = Component->TrySetModuleGraph(DocB, ErrorB);
				const bool bAcceptedC = Component->TrySetModuleGraph(DocC, ErrorC);
				AddCheck(bAcceptedB, TEXT("T127 document B rejected: ") + ErrorB);
				AddCheck(bAcceptedC, TEXT("T127 document C rejected: ") + ErrorC);
				if (!bAcceptedB || !bAcceptedC) { return; }
				Phase = EPhase::ConfirmWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ConfirmWait)
			{
				const int64 Confirmed = Component->GetConfirmedModuleRevision();
				if (Confirmed < RevisionC)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T127 confirmed revision did not reach C")); }
					return;
				}
				AddCheck(Confirmed == RevisionC,
					TEXT("T127 confirmed revision did not equal C revision: ")
						+ FString::FromInt(static_cast<int32>(Confirmed)));

				FCirrovaGtPlan PlanB;
				FCirrovaGtPlan PlanC;
				FCirrovaGtPlan UnknownPlan;
				const bool bHasPlanB = Component->GetGtPlanForRevision(RevisionB, PlanB);
				const bool bHasPlanC = Component->GetGtPlanForRevision(RevisionC, PlanC);
				AddCheck(bHasPlanB, TEXT("T127 GetGtPlanForRevision(revB) failed"));
				AddCheck(bHasPlanC, TEXT("T127 GetGtPlanForRevision(revC) failed"));
				AddCheck(!Component->GetGtPlanForRevision(RevisionC + 100, UnknownPlan),
					TEXT("T127 GetGtPlanForRevision returned a plan for unknown revision"));
				if (bHasPlanB)
				{
					AddCheck(PlanB.Revision == static_cast<uint64>(RevisionB),
						TEXT("T127 PlanB revision mismatch"));
					AddCheck(PlanHasModuleOutput(
							PlanB,
							FName(TEXT("Propeller")),
							FName(TEXT("CumulativeAngleRad"))),
						TEXT("T127 PlanB missing B module (Propeller) output declarations"));
				}
				if (bHasPlanC)
				{
					AddCheck(PlanC.Revision == static_cast<uint64>(RevisionC),
						TEXT("T127 PlanC revision mismatch"));
					AddCheck(!PlanHasModuleOutput(
							PlanC,
							FName(TEXT("Propeller")),
							FName(TEXT("CumulativeAngleRad"))),
						TEXT("T127 PlanC unexpectedly contains B-only Propeller output"));
				}

				FCirrovaGtPlan AppliedPlan;
				const bool bHasAppliedPlan = Component->GetAppliedGtPlan(AppliedPlan);
				AddCheck(bHasAppliedPlan, TEXT("T127 GetAppliedGtPlan failed"));
				if (bHasAppliedPlan)
				{
					AddCheck(AppliedPlan.Revision == static_cast<uint64>(RevisionC),
						TEXT("T127 applied GT plan revision is not C"));
					AddCheck(AppliedPlan.Presentation.Num() == 1
						&& AppliedPlan.Presentation[0].BindingIndex == 0
						&& AppliedPlan.Presentation[0].BindingName == FName(TEXT("T127PlanPresentation"))
						&& AppliedPlan.Presentation[0].Source == static_cast<uint8>(ECirrovaPresentationSource::EngineRPM)
						&& AppliedPlan.Presentation[0].TargetKind == static_cast<uint8>(ECirrovaPresentationTargetKind::CustomTarget)
						&& AppliedPlan.Presentation[0].bEnabled,
						TEXT("T127 applied GT plan missing presentation entry"));
					AddCheck(AppliedPlan.Behaviors.IsEmpty(),
						TEXT("T127 GT plan unexpectedly populated behavior slots"));
				}

				// 仅改变表现绑定不改变已确认修订/布局，且 GT 计划表现摘要随之更新。
				Component->ClearPresentationBindings();
				FCirrovaGtPlan PlanAfterClear;
				const bool bHasPlanAfterClear = Component->GetAppliedGtPlan(PlanAfterClear);
				AddCheck(bHasPlanAfterClear
					&& PlanAfterClear.Revision == static_cast<uint64>(RevisionC)
					&& PlanAfterClear.Presentation.IsEmpty()
					&& Component->GetConfirmedModuleRevision() == RevisionC,
					TEXT("T127 presentation-only update changed revision/layout or failed to refresh GT plan"));

				bool bSawBAdded = false;
				bool bSawCAdded = false;
				for (const int64 StableId : AddedModuleIds)
				{
					if (StableId == T127PropellerId) { bSawBAdded = true; }
					if (StableId == T127ThrusterId) { bSawCAdded = true; }
				}
				for (const int64 StableId : RemovedModuleIds)
				{
					if (StableId == T127PropellerId) { bSawBAdded = true; }
				}
				AddCheck(!bSawBAdded,
					TEXT("T127 B-only module received an add/remove event despite PT skipping B"));
				AddCheck(bSawCAdded, TEXT("T127 C module did not receive an add event"));

				bool bAppliedRevC = false;
				bool bAppliedRevB = false;
				for (const int64 Revision : AppliedRevisions)
				{
					if (Revision == RevisionC) { bAppliedRevC = true; }
					if (Revision == RevisionB) { bAppliedRevB = true; }
				}
				AddCheck(bAppliedRevC, TEXT("T127 plan applied event did not fire for revision C"));
				AddCheck(!bAppliedRevB, TEXT("T127 plan applied event fired for skipped revision B"));
				AddMetric(TEXT("t127_added_events"), AddedModuleIds.Num());
				AddMetric(TEXT("t127_applied_events"), AppliedRevisions.Num());
				AddMetric(TEXT("t127_stale_frames"), Component->GetStaleOutputFrameCount());

				Phase = EPhase::Done;
				Complete(TEXT("T127 revision/layout pairing, skipped B and lazy geometry events passed"));
				return;
			}
		}
	};

#pragma endregion

#pragma region T128 Tracked Vehicle Without PTO

	class FT128TrackedNoPtoScenario final : public FCirrovaTestScenario
	{
	public:
		FT128TrackedNoPtoScenario() : FCirrovaTestScenario(TEXT("T128"), 20.0f) {}

	private:
		enum class EPhase { Settle, BaselineDrive, StopApply, RebuildWait, PostDrive, Done };
		EPhase Phase = EPhase::Settle;
		double PhaseStart = 0.0;
		FCirrovaVehicleTopologySpec TrackedSpec;
		FVector BaselineStartLocation = FVector::ZeroVector;
		FVector PostStartLocation = FVector::ZeroVector;
		bool bBaselineDrove = false;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.bTrackedVehicle = true;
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
			};
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f),
				Setup
			);
			if (!Vehicle || !Vehicle->GetVehicleComponent())
			{
				Fail(TEXT("T128 tracked vehicle spawn failed"));
				return;
			}
			Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
			Harness.SetVehicleLabel(0, TEXT("tracked_no_pto"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle || !Component)
			{
				Fail(TEXT("T128 lost vehicle or component"));
				return;
			}
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);

			if (Phase == EPhase::Settle)
			{
				if (Elapsed < 1.2f) { return; }
				AddCheck(Latest && Latest->Time == Now && Latest->IsFinite(),
					TEXT("T128 settle sample missing or non-finite"));
				TrackedSpec = Component->BuildStandardVehicleTopology();
				AddCheck(TrackedSpec.bTracked, TEXT("T128 tracked topology bTracked is false"));

				int32 PtoNodeCount = 0;
				for (const FCirrovaNodeSpec& Node : TrackedSpec.Nodes)
				{
					if (Node.Kind == ENodeKind::PtoTap) { ++PtoNodeCount; }
				}
				AddCheck(PtoNodeCount == 0, TEXT("T128 tracked topology unexpectedly contains PtoTap nodes"));

				int32 TrackProviderCount = 0;
				int32 PtoProviderCount = 0;
				for (const FCirrovaProviderEntry& Provider : TrackedSpec.Providers)
				{
					if (Provider.Kind == EProviderKind::Track) { ++TrackProviderCount; }
					if (Provider.Kind == EProviderKind::Pto) { ++PtoProviderCount; }
				}
				AddCheck(TrackProviderCount > 0, TEXT("T128 tracked topology missing Track providers"));
				AddCheck(PtoProviderCount == 0, TEXT("T128 tracked topology unexpectedly has PTO providers"));
				AddCheck(!SpecMentionsPto(TrackedSpec),
					TEXT("T128 tracked topology contains PTO node/provider/observation/anchor"));

				FCirrovaCompiledTopology Compiled;
				const bool bValid = ValidateTopology(
					TrackedSpec,
					FCirrovaModuleRegistry::Get().GetHostCapabilities(),
					Compiled
				);
				AddCheck(bValid && !Compiled.HasErrors() && Compiled.bTracked,
					TEXT("T128 tracked topology validation failed: ") + DiagnosticCodes(Compiled.Diagnostics));
				AddCheck(!Compiled.Node(FName(TEXT("Pto"))).IsValid(),
					TEXT("T128 tracked compiled topology contains Pto node"));

				BaselineStartLocation = Latest ? Latest->Location : FVector::ZeroVector;
				Vehicle->SetInputs(1.0f, 0.0f, 0.0f, 1);
				Phase = EPhase::BaselineDrive;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::BaselineDrive)
			{
				if (Elapsed - PhaseStart < 1.3f) { return; }
				AddCheck(Latest && Latest->Time == Now && Latest->IsFinite(),
					TEXT("T128 baseline drive sample missing or non-finite"));
				const FCirrovaVehicleTelemetry Telemetry = Component->GetVehicleTelemetry();
				AddCheck(Telemetry.bValid && Telemetry.bTrackedVehicle && Telemetry.Tracks.Num() == 2,
					TEXT("T128 baseline telemetry not tracked / track count != 2"));
				const float DisplacementM = Latest
					? static_cast<float>((Latest->Location - BaselineStartLocation).Size2D() * 0.01)
					: 0.0f;
				const float SpeedMps = Latest ? static_cast<float>(Latest->Velocity.Size() * 0.01) : 0.0f;
				bBaselineDrove = DisplacementM > 0.03f && SpeedMps > 0.1f;
				AddCheck(bBaselineDrove, TEXT("T128 tracked vehicle did not drive forward before explicit apply"));
				AddMetric(TEXT("t128_baseline_disp_m"), DisplacementM);
				AddMetric(TEXT("t128_baseline_speed_mps"), SpeedMps);

				Vehicle->SetInputs(0.0f, 0.0f, 1.0f, 0);
				Vehicle->ZeroMotion();
				Phase = EPhase::StopApply;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::StopApply)
			{
				if (Elapsed - PhaseStart < 0.6f) { return; }
				Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
				Vehicle->ZeroMotion();

				FString Error;
				const bool bSet = Component->TrySetVehicleTopology(TrackedSpec, Error);
				const bool bRebuild = bSet && Component->TryRebuildTopology(Error);
				AddCheck(bSet, TEXT("T128 tracked topology rejected: ") + Error);
				AddCheck(bRebuild, TEXT("T128 tracked topology rebuild failed: ") + Error);
				if (!bRebuild) { Fail(TEXT("")); return; }
				AddCheck(Component->HasExplicitVehicleTopology(),
					TEXT("T128 tracked explicit topology flag not set"));

				const TArray<FCirrovaTopologyDiagnostic> Diags = Component->GetTopologyDiagnostics();
				AddCheck(!HasErrorDiagnostic(Diags),
					TEXT("T128 tracked topology emitted errors: ") + DiagnosticCodes(Diags));
				AddCheck(!DiagnosticsMentionText(Diags, TEXT("Pto")),
					TEXT("T128 tracked topology emitted unexpected PTO diagnostics: ") + DiagnosticCodes(Diags));
				Phase = EPhase::RebuildWait;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::RebuildWait)
			{
				if (Elapsed - PhaseStart < 0.6f) { return; }
				AddCheck(Latest && Latest->Time == Now && Latest->IsFinite(),
					TEXT("T128 post-rebuild sample missing or non-finite"));
				const FCirrovaVehicleTelemetry Telemetry = Component->GetVehicleTelemetry();
				AddCheck(Telemetry.bValid && Telemetry.bTrackedVehicle && Telemetry.Tracks.Num() == 2,
					TEXT("T128 post-rebuild telemetry not tracked / track count != 2"));
				PostStartLocation = Latest ? Latest->Location : FVector::ZeroVector;
				Vehicle->SetInputs(1.0f, 0.0f, 0.0f, 1);
				Phase = EPhase::PostDrive;
				PhaseStart = Elapsed;
				return;
			}

			if (Phase == EPhase::PostDrive)
			{
				if (Elapsed - PhaseStart < 1.3f) { return; }
				AddCheck(Latest && Latest->Time == Now && Latest->IsFinite(),
					TEXT("T128 post-rebuild drive sample missing or non-finite"));
				const float DisplacementM = Latest
					? static_cast<float>((Latest->Location - PostStartLocation).Size2D() * 0.01)
					: 0.0f;
				const float SpeedMps = Latest ? static_cast<float>(Latest->Velocity.Size() * 0.01) : 0.0f;
				AddCheck(DisplacementM > 0.03f && SpeedMps > 0.1f,
					TEXT("T128 tracked vehicle did not drive after explicit tracked topology apply: disp=")
						+ FString::SanitizeFloat(DisplacementM) + TEXT(" speed=")
						+ FString::SanitizeFloat(SpeedMps));
				AddMetric(TEXT("t128_post_disp_m"), DisplacementM);
				AddMetric(TEXT("t128_post_speed_mps"), SpeedMps);
				AddCheck(!HasErrorDiagnostic(Component->GetTopologyDiagnostics()),
					TEXT("T128 diagnostics contain errors after post-rebuild drive"));
				Phase = EPhase::Done;
				Complete(TEXT("T128 tracked topology (no PTO, drive, explicit apply) passed"));
				return;
			}
		}
	};

#pragma endregion

#pragma region T129 Propeller Cumulative Angle Output

	class FT129PropellerCumulativeAngleScenario final : public FCirrovaTestScenario
	{
	public:
		FT129PropellerCumulativeAngleScenario() : FCirrovaTestScenario(TEXT("T129"), 15.0f) {}

	private:
		enum class EPhase { Warmup, AcceptWait, Sample, ReuseWait, ReuseSample, Done };
		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		int64 ExpectedRevision = 0;
		const int64 PropellerStableId = 12901;
		const int64 AnchorStableId = 12902;
		const int64 EdgeStableId = 12903;
		bool bHavePrevAngle = false;
		double PrevAngleTime = 0.0;
		float PrevAngle = 0.0f;
		float PrevOmega = 0.0f;
		bool bHaveOmega = false;
		int32 AngleChanges = 0;
		int32 SampleTicks = 0;
		bool bSignSet = false;
		float Sign = 0.0f;
		bool bSignConsistent = true;
		double TotalAngleDelta = 0.0;
		double FirstAngle = 0.0;
		double LastAngle = 0.0;
		bool bSawValidAngle = false;
		bool bSawValidOmega = false;
		bool bSawValidThrust = false;
		bool bSawValidLoad = false;
		float LastOmega = 0.0f;
		float LastThrust = 0.0f;
		float LastLoad = 0.0f;
		int32 DiscontinuityCount = 0;
		double MaxAbsDelta = 0.0;
		bool bAnglePhaseOk = true;
		bool bOmegaPhaseOk = true;
		bool bThrustPhaseOk = true;
		bool bLoadPhaseOk = true;
		bool bPlanPhaseChecked = false;
		bool bPlanPhaseOk = true;
		int32 OmegaObservationMatches = 0;
		double MaxOmegaObservationDiff = 0.0;
		int64 ReuseRevision = 0;
		float ReuseBaselineAngle = 0.0f;
		bool bReuseBaselineValid = false;
		bool bReuseContinued = false;

		static FCirrovaModuleGraphDocument MakePropellerDocument(
			const int64 AssemblyId,
			const int64 AnchorId,
			const int64 ModuleId,
			const int64 EdgeId
		)
		{
			FCirrovaModuleGraphDocument Doc;
			Doc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
			Doc.AssemblyId = AssemblyId;

			FCirrovaGraphAnchor& Anchor = Doc.Anchors.AddDefaulted_GetRef();
			Anchor.StableId = AnchorId;
			Anchor.Anchor = FName(TEXT("Pto1"));

			FCirrovaGraphModule& Module = Doc.Modules.AddDefaulted_GetRef();
			Module.StableId = ModuleId;
			Module.TypeId = FName(TEXT("Propeller"));
			Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
			Module.LocalTransform = FTransform::Identity;
			Module.Parameters.Add(FName(TEXT("MaxThrustN")), 100.0f);
			Module.Parameters.Add(FName(TEXT("ReferenceOmegaRadPerSec")), 100.0f);
			Module.Parameters.Add(FName(TEXT("LoadTorqueCoefficient")), 0.001f);
			Module.Parameters.Add(FName(TEXT("ThrustN")), 0.0f);

			FCirrovaGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
			Edge.StableId = EdgeId;
			Edge.Source.NodeId = AnchorId;
			Edge.Source.Port = CirrovaModuleGraph::ShaftPort;
			Edge.Target.NodeId = ModuleId;
			Edge.Target.Port = CirrovaModuleGraph::ShaftPort;
			return Doc;
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = 1000.0f;
			const FTransform Pose(Harness.GetTestOrigin() + FVector(0.0f, 0.0f, 5000.0f));
			ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
			if (!IsValid(Rig) || !Rig->GetChassis() || !Rig->GetVehicleComponent())
			{
				Fail(TEXT("T129 propeller rig spawn failed"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("propeller_angle"));
			Rig->GetChassis()->SetEnableGravity(false);
			Rig->ZeroMotion();
			Rig->KeepAwake();
			Rig->SetInputs(0.0f, 0.0f, 0.0f, 0);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
			if (!Rig || !Component)
			{
				Fail(TEXT("T129 lost vehicle or component"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				if (Harness.GetRegisteredVehicleCount() < 1) { return; }
				if (Component->GetAppliedModuleRevision() <= 0)
				{
					if (Elapsed > 3.0f) { Fail(TEXT("T129 startup module revision not applied")); }
					return;
				}
				const FCirrovaModuleGraphDocument Doc =
					MakePropellerDocument(129, AnchorStableId, PropellerStableId, EdgeStableId);
				FString ValidateError;
				AddCheck(Doc.Validate(ValidateError), TEXT("T129 propeller document invalid: ") + ValidateError);
				ExpectedRevision = Component->GetAppliedModuleRevision() + 1;
				FString Error;
				if (!Component->TrySetModuleGraph(Doc, Error))
				{
					Fail(TEXT("T129 propeller graph rejected: ") + Error);
					return;
				}
				Rig->SetInputs(1.0f, 0.0f, 0.0f, 1);
				Phase = EPhase::AcceptWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::AcceptWait)
			{
				if (Component->GetAppliedModuleRevision() != ExpectedRevision)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T129 propeller revision not applied")); }
					return;
				}
				if (!bPlanPhaseChecked)
				{
					bPlanPhaseChecked = true;
					FCirrovaGtPlan AppliedPlan;
					const bool bPlanOk = Component->GetAppliedGtPlan(AppliedPlan)
						&& AppliedPlan.Revision == static_cast<uint64>(ExpectedRevision);
					const FCirrovaGtModuleOutput* PlanAngle = FindPlanModuleOutput(
						AppliedPlan, FName(TEXT("Propeller")), FName(TEXT("CumulativeAngleRad")));
					const FCirrovaGtModuleOutput* PlanOmega = FindPlanModuleOutput(
						AppliedPlan, FName(TEXT("Propeller")), FName(TEXT("ShaftOmegaRadPerSec")));
					const FCirrovaGtModuleOutput* PlanThrust = FindPlanModuleOutput(
						AppliedPlan, FName(TEXT("Propeller")), FName(TEXT("ThrustN")));
					const FCirrovaGtModuleOutput* PlanLoad = FindPlanModuleOutput(
						AppliedPlan, FName(TEXT("Propeller")), FName(TEXT("LoadTorqueNm")));
					bPlanPhaseOk = bPlanOk
						&& PlanAngle && PlanAngle->Phase == ECirrovaSamplePhase::PostSolveResult
						&& PlanOmega && PlanOmega->Phase == ECirrovaSamplePhase::PostSolveResult
						&& PlanThrust && PlanThrust->Phase == ECirrovaSamplePhase::PreSolveInput
						&& PlanLoad && PlanLoad->Phase == ECirrovaSamplePhase::PreSolveInput;
				}
				Phase = EPhase::Sample;
				PhaseStart = Now;
				bHavePrevAngle = false;
				bHaveOmega = false;
				AngleChanges = 0;
				SampleTicks = 0;
				bSignSet = false;
				bSignConsistent = true;
				TotalAngleDelta = 0.0;
				MaxAbsDelta = 0.0;
				bSawValidAngle = false;
				bSawValidOmega = false;
				bSawValidThrust = false;
				bSawValidLoad = false;
				DiscontinuityCount = 0;
				bAnglePhaseOk = true;
				bOmegaPhaseOk = true;
				bThrustPhaseOk = true;
				bLoadPhaseOk = true;
				OmegaObservationMatches = 0;
				MaxOmegaObservationDiff = 0.0;
				return;
			}

			if (Phase == EPhase::Sample)
			{
				FCirrovaModuleOutputValue Angle;
				FCirrovaModuleOutputValue Omega;
				FCirrovaModuleOutputValue Thrust;
				FCirrovaModuleOutputValue Load;
				const bool bAngleOk = Component->TryGetModuleOutputValue(
					PropellerStableId, FName(TEXT("CumulativeAngleRad")), Angle);
				const bool bOmegaOk = Component->TryGetModuleOutputValue(
					PropellerStableId, FName(TEXT("ShaftOmegaRadPerSec")), Omega);
				const bool bThrustOk = Component->TryGetModuleOutputValue(
					PropellerStableId, FName(TEXT("ThrustN")), Thrust);
				const bool bLoadOk = Component->TryGetModuleOutputValue(
					PropellerStableId, FName(TEXT("LoadTorqueNm")), Load);

				float CurrentOmega = 0.0f;
				bool bCurrentOmegaValid = false;
				if (bOmegaOk && Omega.bValid && FMath::IsFinite(Omega.Value))
				{
					CurrentOmega = Omega.Value;
					bCurrentOmegaValid = true;
					bSawValidOmega = true;
					LastOmega = Omega.Value;
					bHaveOmega = true;
					PrevOmega = CurrentOmega;
				}
				else if (bHaveOmega)
				{
					CurrentOmega = PrevOmega;
					bCurrentOmegaValid = true;
				}
				if (bThrustOk && Thrust.bValid && FMath::IsFinite(Thrust.Value))
				{
					bSawValidThrust = true;
					LastThrust = Thrust.Value;
				}
				if (bLoadOk && Load.bValid && FMath::IsFinite(Load.Value))
				{
					bSawValidLoad = true;
					LastLoad = Load.Value;
				}

				++SampleTicks;
				if (bAngleOk && Angle.Phase != ECirrovaSamplePhase::PostSolveResult) { bAnglePhaseOk = false; }
				if (bOmegaOk && Omega.Phase != ECirrovaSamplePhase::PostSolveResult) { bOmegaPhaseOk = false; }
				if (bThrustOk && Thrust.Phase != ECirrovaSamplePhase::PreSolveInput) { bThrustPhaseOk = false; }
				if (bLoadOk && Load.Phase != ECirrovaSamplePhase::PreSolveInput) { bLoadPhaseOk = false; }
				if (bOmegaOk && Omega.bValid && FMath::IsFinite(Omega.Value))
				{
					FCirrovaObservationSample AnchorObservation;
					if (Component->TryGetObservationSample(FName(TEXT("Pto.Anchor.0.Omega")), AnchorObservation)
						&& AnchorObservation.bValid && FMath::IsFinite(AnchorObservation.Value))
					{
						++OmegaObservationMatches;
						MaxOmegaObservationDiff = FMath::Max(
							MaxOmegaObservationDiff,
							static_cast<double>(FMath::Abs(Omega.Value - AnchorObservation.Value)));
					}
				}
				if (bAngleOk && Angle.bValid && FMath::IsFinite(Angle.Value))
				{
					bSawValidAngle = true;
					if (!bHavePrevAngle)
					{
						bHavePrevAngle = true;
						PrevAngle = Angle.Value;
						PrevAngleTime = Now;
						FirstAngle = Angle.Value;
						LastAngle = Angle.Value;
					}
					else if (FMath::Abs(Angle.Value - PrevAngle) > 1e-5f)
					{
						const double DeltaTime = Now - PrevAngleTime;
						const float Delta = Angle.Value - PrevAngle;
						if (DeltaTime > 0.0)
						{
							++AngleChanges;
							TotalAngleDelta += Delta;
							LastAngle = Angle.Value;
							MaxAbsDelta = FMath::Max(MaxAbsDelta, static_cast<double>(FMath::Abs(Delta)));
							if (FMath::Abs(Delta) > 1e-5f)
							{
								const float DeltaSign = Delta > 0.0f ? 1.0f : -1.0f;
								if (!bSignSet)
								{
									bSignSet = true;
									Sign = DeltaSign;
								}
								else if (DeltaSign != Sign)
								{
									bSignConsistent = false;
								}
							}
							if (bCurrentOmegaValid)
							{
								const float MaxOmega = FMath::Max(FMath::Abs(PrevOmega), FMath::Abs(CurrentOmega));
								const float Bound = MaxOmega * static_cast<float>(DeltaTime) * 1.75f + 0.75f;
								if (FMath::Abs(Delta) > Bound)
								{
									++DiscontinuityCount;
								}
							}
						}
						PrevAngle = Angle.Value;
						PrevAngleTime = Now;
					}
				}

				const double SampleDuration = Now - PhaseStart;
				if (SampleDuration < 1.0)
				{
					if (SampleDuration > 3.0) { Fail(TEXT("T129 cumulative angle sampling timed out")); }
					return;
				}

				AddCheck(bSawValidAngle, TEXT("T129 CumulativeAngleRad output never became valid"));
				AddCheck(bSawValidOmega, TEXT("T129 ShaftOmegaRadPerSec output never became valid"));
				AddCheck(bSawValidThrust, TEXT("T129 ThrustN output never became valid"));
				AddCheck(bSawValidLoad, TEXT("T129 LoadTorqueNm output never became valid"));
				AddCheck(AngleChanges >= 4,
					TEXT("T129 too few cumulative angle changes: ") + FString::FromInt(AngleChanges));
				AddCheck(FMath::Abs(TotalAngleDelta) > 0.5,
					TEXT("T129 cumulative angle did not accumulate: ")
						+ FString::SanitizeFloat(static_cast<float>(TotalAngleDelta)));
				AddCheck(bSignConsistent, TEXT("T129 cumulative angle delta sign was not consistent"));
				AddCheck(DiscontinuityCount == 0,
					TEXT("T129 cumulative angle had wrap/discontinuity jumps: ")
						+ FString::FromInt(DiscontinuityCount));
				AddCheck(bSignSet && Sign * LastOmega >= 0.0f,
					TEXT("T129 cumulative angle sign disagrees with shaft omega sign"));
				AddCheck(bHaveOmega && FMath::Abs(LastOmega) > 1.0f,
					TEXT("T129 shaft omega too small: ") + FString::SanitizeFloat(LastOmega));
				AddCheck(bPlanPhaseChecked && bPlanPhaseOk,
					TEXT("T129 GT plan module output phases do not match schema"));
				AddCheck(bAnglePhaseOk && bOmegaPhaseOk,
					TEXT("T129 post-solve outputs are not marked PostSolveResult"));
				AddCheck(bThrustPhaseOk && bLoadPhaseOk,
					TEXT("T129 pre-solve command outputs are not marked PreSolveInput"));
				AddCheck(OmegaObservationMatches > 0 && MaxOmegaObservationDiff <= 0.05,
					TEXT("T129 post-solve ShaftOmegaRadPerSec disagrees with post-solve anchor omega: ")
						+ FString::SanitizeFloat(static_cast<float>(MaxOmegaObservationDiff)));

				const double DeltaCheck = LastAngle - FirstAngle;
				AddCheck(FMath::Abs(TotalAngleDelta - DeltaCheck) < 0.01,
					TEXT("T129 cumulative angle delta sum does not match endpoint difference"));
				AddMetric(TEXT("t129_angle_changes"), AngleChanges);
				AddMetric(TEXT("t129_angle_total_delta_rad"), TotalAngleDelta);
				AddMetric(TEXT("t129_angle_max_step_rad"), MaxAbsDelta);
				AddMetric(TEXT("t129_omega_rad_per_sec"), LastOmega);
				AddMetric(TEXT("t129_thrust_n"), LastThrust);
				AddMetric(TEXT("t129_load_torque_nm"), LastLoad);
				AddMetric(TEXT("t129_omega_observation_diff"), MaxOmegaObservationDiff);
				AddMetric(TEXT("t129_omega_observation_matches"), OmegaObservationMatches);
				(void)SampleTicks;

				// 修订迁移：相同模块配置仅重发计划，执行器应复用且累计角度不重置。
				ReuseBaselineAngle = LastAngle;
				bReuseBaselineValid = bSawValidAngle;
				ReuseRevision = Component->GetAppliedModuleRevision() + 1;
				FString ReuseError;
				const FCirrovaModuleGraphDocument ReuseDoc =
					MakePropellerDocument(129, AnchorStableId, PropellerStableId, EdgeStableId);
				if (!Component->TrySetModuleGraph(ReuseDoc, ReuseError))
				{
					AddCheck(false, TEXT("T129 resubmit of identical module graph rejected: ") + ReuseError);
					Phase = EPhase::Done;
					Complete(TEXT("T129 propeller post-solve output phases verified; executor reuse resubmit failed"));
					return;
				}
				Phase = EPhase::ReuseWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ReuseWait)
			{
				if (Component->GetAppliedModuleRevision() != ReuseRevision)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T129 resubmitted revision was not applied")); }
					return;
				}
				Phase = EPhase::ReuseSample;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ReuseSample)
			{
				if (Now - PhaseStart < 0.15) { return; }
				FCirrovaModuleOutputValue ContinuedAngle;
				const bool bContinuedOk = Component->TryGetModuleOutputValue(
					PropellerStableId, FName(TEXT("CumulativeAngleRad")), ContinuedAngle);
				bReuseContinued = bContinuedOk && ContinuedAngle.bValid && FMath::IsFinite(ContinuedAngle.Value)
					&& bReuseBaselineValid
					&& FMath::Sign(ContinuedAngle.Value) == FMath::Sign(ReuseBaselineAngle)
					&& FMath::Abs(ContinuedAngle.Value) >= FMath::Abs(ReuseBaselineAngle) - 1e-3f;
				AddCheck(bReuseContinued,
					TEXT("T129 executor reuse across revision reset cumulative angle: baseline ")
						+ FString::SanitizeFloat(ReuseBaselineAngle) + TEXT(" continued ")
						+ FString::SanitizeFloat(ContinuedAngle.Value));
				AddMetric(TEXT("t129_reuse_baseline_angle"), ReuseBaselineAngle);
				AddMetric(TEXT("t129_reuse_continued_angle"), ContinuedAngle.Value);
				Phase = EPhase::Done;
				Complete(TEXT("T129 propeller post-solve outputs, phases and executor reuse passed"));
				return;
			}
		}
	};

#pragma endregion

#pragma region T130 Module Named Ports, Output Schema and Command Buffer

	class FT130ModulePortsScenario final : public FCirrovaTestScenario
	{
	public:
		FT130ModulePortsScenario() : FCirrovaTestScenario(TEXT("T130"), 10.0f) {}

	private:
		static FCirrovaModuleGraphDocument MakeSignalDocument(const TCHAR* TargetPort)
		{
			FCirrovaModuleGraphDocument Doc;
			Doc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
			Doc.AssemblyId = 13001;
			FCirrovaGraphSource& Source = Doc.Sources.AddDefaulted_GetRef();
			Source.StableId = 1;
			Source.Channel = FName(TEXT("T130Trigger"));
			FCirrovaGraphModule& Module = Doc.Modules.AddDefaulted_GetRef();
			Module.StableId = 10;
			Module.TypeId = FName(TEXT("Propeller"));
			Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
			Module.LocalTransform = FTransform::Identity;
			FCirrovaGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
			Edge.StableId = 101;
			Edge.Source.NodeId = 1;
			Edge.Source.Port = CirrovaModuleGraph::SourcePort;
			Edge.Target.NodeId = 10;
			Edge.Target.Port = FName(TargetPort);
			return Doc;
		}

		static FCirrovaModuleGraphDocument MakeAnchorDocument(const TCHAR* TargetPort)
		{
			FCirrovaModuleGraphDocument Doc;
			Doc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
			Doc.AssemblyId = 13002;
			FCirrovaGraphAnchor& Anchor = Doc.Anchors.AddDefaulted_GetRef();
			Anchor.StableId = 2;
			Anchor.Anchor = FName(TEXT("Pto1"));
			FCirrovaGraphModule& Module = Doc.Modules.AddDefaulted_GetRef();
			Module.StableId = 10;
			Module.TypeId = FName(TEXT("Propeller"));
			Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
			Module.LocalTransform = FTransform::Identity;
			FCirrovaGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
			Edge.StableId = 102;
			Edge.Source.NodeId = 2;
			Edge.Source.Port = CirrovaModuleGraph::ShaftPort;
			Edge.Target.NodeId = 10;
			Edge.Target.Port = FName(TargetPort);
			return Doc;
		}

		void OnBegin(FCirrovaTestHarness&) override
		{
			FCirrovaModuleTypeDescriptor Descriptor;
			const bool bGotDescriptor = FCirrovaModuleRegistry::Get().GetDescriptor(
				FName(TEXT("Propeller")), Descriptor);
			AddCheck(bGotDescriptor, TEXT("T130 Propeller descriptor not registered"));
			if (bGotDescriptor)
			{
				bool bHasTrigger = false;
				bool bHasShaft = false;
				for (const FCirrovaPortSchema& Port : Descriptor.Ports)
				{
					if (Port.Name == FName(TEXT("Trigger"))
						&& Port.Domain == CirrovaContainer::EDomain::SignalScalar
						&& Port.Direction == CirrovaContainer::EDirection::Input)
					{
						bHasTrigger = true;
					}
					if (Port.Name == FName(TEXT("Shaft"))
						&& Port.Domain == CirrovaContainer::EDomain::Rotational1D
						&& Port.Direction == CirrovaContainer::EDirection::Bidirectional)
					{
						bHasShaft = true;
					}
				}
				AddCheck(bHasTrigger, TEXT("T130 Propeller descriptor missing Trigger scalar input"));
				AddCheck(bHasShaft, TEXT("T130 Propeller descriptor missing Shaft rotational port"));
				AddCheck(Descriptor.Outputs.Num() == 4,
					TEXT("T130 Propeller output schema count is not 4: ")
						+ FString::FromInt(Descriptor.Outputs.Num()));

				const FCirrovaModuleOutputSchema* Cumulative =
					FindOutputSchema(Descriptor, TEXT("CumulativeAngleRad"));
				const FCirrovaModuleOutputSchema* ShaftOmega =
					FindOutputSchema(Descriptor, TEXT("ShaftOmegaRadPerSec"));
				const FCirrovaModuleOutputSchema* Thrust = FindOutputSchema(Descriptor, TEXT("ThrustN"));
				const FCirrovaModuleOutputSchema* Load = FindOutputSchema(Descriptor, TEXT("LoadTorqueNm"));
				AddCheck(Cumulative != nullptr
					&& Cumulative->Phase == ECirrovaSamplePhase::PostSolveResult
					&& Cumulative->Unit == ECirrovaOutputUnit::Radians
					&& Cumulative->bContinuous
					&& Cumulative->bRequiresConnection,
					TEXT("T130 CumulativeAngleRad schema mismatch"));
				AddCheck(ShaftOmega != nullptr
					&& ShaftOmega->Phase == ECirrovaSamplePhase::PostSolveResult
					&& ShaftOmega->Unit == ECirrovaOutputUnit::RadiansPerSecond
					&& ShaftOmega->bContinuous
					&& ShaftOmega->bRequiresConnection,
					TEXT("T130 ShaftOmegaRadPerSec schema mismatch"));
				AddCheck(Thrust != nullptr
					&& Thrust->Phase == ECirrovaSamplePhase::PreSolveInput
					&& Thrust->Unit == ECirrovaOutputUnit::Newtons
					&& Thrust->bContinuous
					&& !Thrust->bRequiresConnection,
					TEXT("T130 ThrustN schema mismatch"));
				AddCheck(Load != nullptr
					&& Load->Phase == ECirrovaSamplePhase::PreSolveInput
					&& Load->Unit == ECirrovaOutputUnit::NewtonMeters
					&& Load->bContinuous
					&& !Load->bRequiresConnection,
					TEXT("T130 LoadTorqueNm schema mismatch"));
			}

			FString Error;
			const FCirrovaModuleGraphDocument SignalGood = MakeSignalDocument(TEXT("Trigger"));
			AddCheck(SignalGood.Validate(Error), TEXT("T130 signal doc to Trigger rejected: ") + Error);
			const FCirrovaModuleGraphDocument SignalNamed = MakeSignalDocument(TEXT("Shaft"));
			Error.Reset();
			AddCheck(!SignalNamed.Validate(Error) && !Error.IsEmpty(),
				TEXT("T130 signal edge targeting rotational Shaft should be rejected"));
			const FCirrovaModuleGraphDocument SignalBad = MakeSignalDocument(TEXT("Nope"));
			Error.Reset();
			AddCheck(!SignalBad.Validate(Error) && !Error.IsEmpty(),
				TEXT("T130 signal edge targeting unknown Nope should be rejected"));

			const FCirrovaModuleGraphDocument AnchorGood = MakeAnchorDocument(TEXT("Shaft"));
			Error.Reset();
			AddCheck(AnchorGood.Validate(Error), TEXT("T130 anchor doc to Shaft rejected: ") + Error);
			const FCirrovaModuleGraphDocument AnchorBad = MakeAnchorDocument(TEXT("Nope"));
			Error.Reset();
			AddCheck(!AnchorBad.Validate(Error) && !Error.IsEmpty(),
				TEXT("T130 anchor edge targeting unknown Nope should be rejected"));
			const FCirrovaModuleGraphDocument AnchorScalar = MakeAnchorDocument(TEXT("Trigger"));
			Error.Reset();
			AddCheck(!AnchorScalar.Validate(Error) && !Error.IsEmpty(),
				TEXT("T130 anchor edge targeting scalar Trigger should be rejected"));

			FCirrovaCommandBuffer Buffer;
			Buffer.AddShaftTorque(12.5f, 7);
			Buffer.AddShaftTorqueAt(25.0f, 9, 2);
			Buffer.AddShaftTorqueAt(3.25f, 5, 0);
			const TArray<FCirrovaShaftTorqueCommand>& Commands = Buffer.GetShaftTorques();
			AddCheck(Commands.Num() == 3,
				TEXT("T130 command buffer shaft torque count mismatch: ")
					+ FString::FromInt(Commands.Num()));
			if (Commands.Num() == 3)
			{
				AddCheck(FMath::IsNearlyEqual(Commands[0].TorqueNm, 12.5f)
					&& Commands[0].SourceModule == 7
					&& Commands[0].TargetShaftSlot == INDEX_NONE,
					TEXT("T130 legacy AddShaftTorque command fields mismatch"));
				AddCheck(FMath::IsNearlyEqual(Commands[1].TorqueNm, 25.0f)
					&& Commands[1].SourceModule == 9
					&& Commands[1].TargetShaftSlot == 2,
					TEXT("T130 AddShaftTorqueAt slot 2 command fields mismatch"));
				AddCheck(FMath::IsNearlyEqual(Commands[2].TorqueNm, 3.25f)
					&& Commands[2].SourceModule == 5
					&& Commands[2].TargetShaftSlot == 0,
					TEXT("T130 AddShaftTorqueAt slot 0 command fields mismatch"));
			}

			Complete(TEXT("T130 module named ports, output schema and multi-axis command buffer passed"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateTopologyScenario(const FString& Name)
{
	if (Name == TEXT("T122")) { return MakeUnique<FT122StandardEquivalenceScenario>(); }
	if (Name == TEXT("T123")) { return MakeUnique<FT123ClutchObservationScenario>(); }
	if (Name == TEXT("T124")) { return MakeUnique<FT124PtoRerouteScenario>(); }
	if (Name == TEXT("T125")) { return MakeUnique<FT125DualPowerSourceScenario>(); }
	if (Name == TEXT("T126")) { return MakeUnique<FT126DiagnosticsScenario>(); }
	if (Name == TEXT("T127")) { return MakeUnique<FT127RevisionHistoryScenario>(); }
	if (Name == TEXT("T128")) { return MakeUnique<FT128TrackedNoPtoScenario>(); }
	if (Name == TEXT("T129")) { return MakeUnique<FT129PropellerCumulativeAngleScenario>(); }
	if (Name == TEXT("T130")) { return MakeUnique<FT130ModulePortsScenario>(); }
	return nullptr;
}
