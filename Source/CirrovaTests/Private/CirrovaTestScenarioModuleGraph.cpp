#include "CirrovaTestScenarios.h"

#include "Algo/Reverse.h"
#include "CirrovaModuleGraphDocument.h"

namespace CirrovaTestT29
{
	const FName BoostChannel(TEXT("T29Boost"));
	constexpr int64 BoostSourceId = MAX_int64; // Exercise a real edge endpoint beyond JSON's exact integer range.
	constexpr int64 ColdSourceId = 2;
	constexpr int64 ForwardId = 10;
	constexpr int64 SideId = 20;
	constexpr float ThrustN = 6000.0f;
	constexpr float MassKg = 1000.0f;
	constexpr double Accel = ThrustN / MassKg;
	constexpr double InputSettleSeconds = 0.25;
	constexpr double WindowSeconds = 0.45;
	constexpr double CoastTolerance = 0.25; // m/s over a full window

	FCirrovaGraphModule MakeT29Thruster(const int64 Id, const double Yaw)
	{
		FCirrovaGraphModule Module;
		Module.StableId = Id;
		Module.TypeId = TEXT("Thruster");
		Module.LocalTransform.SetRotation(FRotator(0, Yaw, 0).Quaternion());
		Module.Parameters.Add(TEXT("ThrustN"), ThrustN);
		return Module;
	}

	FCirrovaGraphEdge MakeT29Edge(const int64 Id, const int64 SourceId, const int64 ModuleId)
	{
		FCirrovaGraphEdge Edge;
		Edge.StableId = Id;
		Edge.Source.NodeId = SourceId;
		Edge.Source.Port = CirrovaModuleGraph::SourcePort;
		Edge.Target.NodeId = ModuleId;
		Edge.Target.Port = FName(TEXT("Trigger"));
		return Edge;
	}

	class FT29ModuleGraphScenario final : public FCirrovaTestScenario
	{
	public:
		FT29ModuleGraphScenario() : FCirrovaTestScenario(TEXT("T29"), 20.0f) {}

	private:
		enum class EPhase
		{
			Startup, Forward, Side, Reordered, Rejected, ReloadStartup, ReloadedLow, ReloadedHigh, Disconnected, LegacyTrigger
		};
		EPhase Phase = EPhase::Startup;
		FCirrovaModuleGraphDocument Graph;
		FString SavedJson;
		int64 ExpectedRevision = 0;
		double PhaseStart = 0.0;
		double AppliedAt = -1.0;
		double WindowStart = 0.0;
		int32 Samples = 0;
		FVector WindowVelocity = FVector::ZeroVector;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			Graph.AssemblyId = 29;
			auto& Boost = Graph.Sources.AddDefaulted_GetRef();
			Boost.StableId = BoostSourceId;
			Boost.Channel = BoostChannel;
			auto& Cold = Graph.Sources.AddDefaulted_GetRef();
			Cold.StableId = ColdSourceId;
			Cold.Channel = TEXT("T29Cold");
			Graph.Modules = {MakeT29Thruster(ForwardId, 0), MakeT29Thruster(SideId, 90)};
			Graph.Edges = {MakeT29Edge(102, BoostSourceId, ForwardId), MakeT29Edge(101, ColdSourceId, SideId)};
			SpawnRig(Harness, false);
		}

		ACirrovaTestVehicle* SpawnRig(FCirrovaTestHarness& Harness, const bool bReloaded)
		{
			// Both rigs start with no legacy modules. Vary the world yaw so only local directions agree.
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = MassKg;
			const FTransform Pose(FRotator(0, bReloaded ? -65 : 35, 0),
				Harness.GetTestOrigin() + FVector(bReloaded ? 5000 : 0, 0, 5000));
			ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
			if (!IsValid(Rig) || !Rig->GetChassis() || !Rig->GetVehicleComponent())
			{
				Fail(TEXT("Could not spawn T29 vehicle"));
				return nullptr;
			}
			Harness.SetVehicleLabel(0, bReloaded ? TEXT("json_rebuild") : TEXT("original"));
			Rig->GetChassis()->SetEnableGravity(false);
			Rig->ZeroMotion();
			return Rig;
		}

		void BeginPhase(const EPhase Next, const double Now, const int64 Revision)
		{
			Phase = Next;
			ExpectedRevision = Revision;
			PhaseStart = Now;
			AppliedAt = -1.0;
			Samples = 0;
		}

		bool Apply(UCirrovaVehicleComponent& Vehicle, const FCirrovaModuleGraphDocument& Candidate,
			const EPhase Next, const double Now, const TCHAR* Label)
		{
			const int64 Before = Vehicle.GetAppliedModuleRevision();
			FString Error;
			if (!Vehicle.TrySetModuleGraph(Candidate, Error))
			{
				Fail(FString::Printf(TEXT("%s: valid graph rejected: %s"), Label, *Error));
				return false;
			}
			BeginPhase(Next, Now, Before + 1);
			return true;
		}

		bool Save(const UCirrovaVehicleComponent& Vehicle, FString& Json, const TCHAR* Label)
		{
			FString Error;
			if (Vehicle.TrySaveModuleGraphJson(Json, Error)) { return true; }
			Fail(FString::Printf(TEXT("%s: could not save accepted graph: %s"), Label, *Error));
			return false;
		}

		void ExpectRejection(UCirrovaVehicleComponent& Vehicle, const FCirrovaModuleGraphDocument& Candidate,
			const TCHAR* Label, const int64 Revision)
		{
			FString Error;
			const bool bAccepted = Vehicle.TrySetModuleGraph(Candidate, Error);
			AddCheck(!bAccepted && !Error.IsEmpty(), FString::Printf(TEXT("%s: expected rejection with a reason"), Label));
			AddCheck(Vehicle.GetAppliedModuleRevision() == Revision,
				FString::Printf(TEXT("%s: rejected edit changed applied revision"), Label));
			FString After;
			const bool bSaved = Vehicle.TrySaveModuleGraphJson(After, Error);
			AddCheck(bSaved && After.Equals(SavedJson, ESearchCase::CaseSensitive),
				FString::Printf(TEXT("%s: rejected edit changed the accepted document"), Label));
		}

		void CheckRejectedEdits(UCirrovaVehicleComponent& Vehicle, const int64 Revision)
		{
			// If an invalid edge were silently ignored, the rest of the candidate would drive +X, not +Y.
			FCirrovaModuleGraphDocument Candidate = Graph;
			Swap(Candidate.Edges[0].Target.NodeId, Candidate.Edges[1].Target.NodeId);

			FCirrovaModuleGraphDocument Bad = Candidate;
			Bad.Edges[1].Target.Port = TEXT("NotTrigger");
			ExpectRejection(Vehicle, Bad, TEXT("bad port"), Revision);

			Bad = Candidate;
			Bad.Edges[1].Target.NodeId = 999;
			ExpectRejection(Vehicle, Bad, TEXT("dangling target"), Revision);

			Bad = Candidate;
			Bad.Edges[1].StableId = Bad.Edges[0].StableId;
			ExpectRejection(Vehicle, Bad, TEXT("duplicate edge ID"), Revision);

			// Make 65 distinct, existing inputs; rule out occupied inputs or graph size as rejection causes.
			Bad = Candidate;
			for (int32 Index = 1; Index < 64; ++Index)
			{
				Bad.Modules.Add(MakeT29Thruster(1000 + Index, 0));
				Bad.Edges.Add(MakeT29Edge(2000 + Index, BoostSourceId, 1000 + Index));
			}
			FString Error;
			const bool bAtLimitValid = Bad.Validate(Error);
			AddCheck(bAtLimitValid, TEXT("64-way fanout should validate on the CPU: ") + Error);
			Bad.Modules.Add(MakeT29Thruster(1064, 0));
			Bad.Edges.Add(MakeT29Edge(2064, BoostSourceId, 1064));
			ExpectRejection(Vehicle, Bad, TEXT("65-way fanout"), Revision);
		}

		void CheckMotion(const TCHAR* Label, const FVector& DeltaV, const double Duration, const FVector& Expected)
		{
			const FString Prefix(Label);
			AddMetric(Prefix + TEXT("_local_dvx_m_s"), DeltaV.X);
			AddMetric(Prefix + TEXT("_local_dvy_m_s"), DeltaV.Y);
			AddMetric(Prefix + TEXT("_local_dvz_m_s"), DeltaV.Z);
			AddMetric(Prefix + TEXT("_window_s"), Duration);
			const FVector A = DeltaV / Duration;
			const bool bMatches = Expected.IsZero() ? DeltaV.Size() < CoastTolerance : A.Equals(Expected, 1.5);
			AddCheck(bMatches, FString::Printf(TEXT("%s: local dV %s m/s over %.3f s (acceleration %s, expected %s m/s^2)"),
				Label, *DeltaV.ToString(), Duration, *A.ToString(), *Expected.ToString()));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			const FCirrovaTestVehicleSample* Sample = Harness.GetLatest(0);
			if (!IsValid(Rig) || !Rig->GetVehicleComponent() || !Sample || Sample->Time != Now || !Sample->IsFinite() || Sample->bGrounded)
			{
				Fail(TEXT("Expected fresh, finite airborne telemetry"));
				return;
			}
			UCirrovaVehicleComponent& Vehicle = *Rig->GetVehicleComponent();
			const int64 Revision = Vehicle.GetAppliedModuleRevision();
			if (Phase == EPhase::Startup || Phase == EPhase::ReloadStartup)
			{
				if (Revision == 0)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T29 vehicle did not acknowledge its startup revision")); }
					return;
				}
				if (Now - PhaseStart < InputSettleSeconds) { return; }
				if (Phase == EPhase::Startup)
				{
					if (Apply(Vehicle, Graph, EPhase::Forward, Now, TEXT("initial graph")))
					{
						AddCheck(Vehicle.SetTriggerChannel(BoostChannel, true), TEXT("Initial Boost channel missing"));
						Vehicle.SetInputAxis1D(BoostChannel, 1.0f);
					}
				}
				else
				{
					FString Error;
					if (!Vehicle.TryLoadModuleGraphJson(SavedJson, Error))
					{
						Fail(TEXT("Fresh rig could not load saved graph: ") + Error);
						return;
					}
					BeginPhase(EPhase::ReloadedLow, Now, Revision + 1);
				}
				return;
			}

			if (Revision != ExpectedRevision)
			{
				if (AppliedAt >= 0.0 || Revision > ExpectedRevision || Now - PhaseStart > 3.0)
				{
					Fail(FString::Printf(TEXT("Phase %d: expected applied revision %lld, got %lld"),
						static_cast<int32>(Phase), ExpectedRevision, Revision));
				}
				return;
			}
			if (AppliedAt < 0.0) { AppliedAt = Now; }
			if (Now - AppliedAt < InputSettleSeconds) { return; }

			const FVector V = Sample->Rotation.UnrotateVector(Sample->Velocity) * 0.01; // local m/s
			if (++Samples == 1) { WindowStart = Now; WindowVelocity = V; }
			const double Duration = Now - WindowStart;
			if (Duration < WindowSeconds || Samples < 4) { return; }
			const FVector DeltaV = V - WindowVelocity;
			const FVector ForwardAccel(Accel, 0, 0), SideAccel(0, Accel, 0);

			switch (Phase)
			{
			case EPhase::Forward:
				CheckMotion(TEXT("forward"), DeltaV, Duration, ForwardAccel);
				// Keep Boost high and preserve source identity: only the destinations change.
				Swap(Graph.Edges[0].Target.NodeId, Graph.Edges[1].Target.NodeId);
				Apply(Vehicle, Graph, EPhase::Side, Now, TEXT("live rewire"));
				break;
			case EPhase::Side:
			{
				CheckMotion(TEXT("rewired"), DeltaV, Duration, SideAccel);
				if (!Save(Vehicle, SavedJson, TEXT("rewired"))) { return; }
				AddCheck(SavedJson.Contains(TEXT("\"9223372036854775807\""), ESearchCase::CaseSensitive),
					TEXT("Max int64 source and endpoint ID was not serialized as a decimal string"));
				FCirrovaModuleGraphDocument Reordered = Graph;
				Algo::Reverse(Reordered.Sources);
				Algo::Reverse(Reordered.Modules);
				Algo::Reverse(Reordered.Edges);
				Apply(Vehicle, Reordered, EPhase::Reordered, Now, TEXT("reordered graph"));
				break;
			}
			case EPhase::Reordered:
			{
				CheckMotion(TEXT("reordered"), DeltaV, Duration, SideAccel);
				FString ReorderedJson;
				if (!Save(Vehicle, ReorderedJson, TEXT("reordered"))) { return; }
				AddCheck(ReorderedJson.Equals(SavedJson, ESearchCase::CaseSensitive),
					TEXT("Declaration order changed the saved JSON"));
				CheckRejectedEdits(Vehicle, Revision);
				BeginPhase(EPhase::Rejected, Now, Revision);
				break;
			}
			case EPhase::Rejected:
			{
				CheckMotion(TEXT("after_rejection"), DeltaV, Duration, SideAccel);
				Harness.DestroySpawned();
				ACirrovaTestVehicle* Reloaded = SpawnRig(Harness, true);
				if (!Reloaded) { return; }
				if (Reloaded == Rig)
				{
					Fail(TEXT("JSON reload requires a different vehicle instance"));
					return;
				}
				BeginPhase(EPhase::ReloadStartup, Now, 0);
				return; // DestroySpawned invalidated this tick's sample.
			}
			case EPhase::ReloadedLow:
			{
				CheckMotion(TEXT("reloaded_low"), DeltaV, Duration, FVector::ZeroVector);
				AddCheck(WindowVelocity.Size() < CoastTolerance && V.Size() < CoastTolerance,
					TEXT("Fresh JSON rig gained speed before Boost was triggered"));
				FString ReloadedJson;
				if (!Save(Vehicle, ReloadedJson, TEXT("reloaded"))) { return; }
				AddCheck(ReloadedJson.Equals(SavedJson, ESearchCase::CaseSensitive), TEXT("JSON round trip changed the graph"));
				AddCheck(Vehicle.SetTriggerChannel(BoostChannel, true), TEXT("Reloaded Boost channel missing"));
				Vehicle.SetInputAxis1D(BoostChannel, 1.0f);
				BeginPhase(EPhase::ReloadedHigh, Now, Revision);
				break;
			}
			case EPhase::ReloadedHigh:
				CheckMotion(TEXT("reloaded_high"), DeltaV, Duration, SideAccel);
				Graph.Edges.Reset();
				if (Apply(Vehicle, Graph, EPhase::Disconnected, Now, TEXT("explicit disconnect")))
				{
					// Whether the unused source is addressable or not, it must drive neither module.
					Vehicle.SetTriggerChannel(BoostChannel, true);
					Vehicle.SetInputAxis1D(BoostChannel, 1.0f);
				}
				break;
			case EPhase::Disconnected:
				CheckMotion(TEXT("disconnected_boost"), DeltaV, Duration, FVector::ZeroVector);
				// No index may synthesize an independent trigger for an unwired explicit module.
				Vehicle.SetModuleTrigger(0, true);
				Vehicle.SetModuleTrigger(1, true);
				BeginPhase(EPhase::LegacyTrigger, Now, Revision);
				break;
			case EPhase::LegacyTrigger:
				CheckMotion(TEXT("disconnected_legacy"), DeltaV, Duration, FVector::ZeroVector);
				Complete(TEXT("Explicit module graph rewiring, JSON rebuild, disconnection and rejection rollback verified"));
				break;
			default: break;
			}
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateModuleGraphScenario()
{
	return MakeUnique<CirrovaTestT29::FT29ModuleGraphScenario>();
}
