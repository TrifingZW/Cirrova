#include "CirrovaTestScenarios.h"

#include "CirrovaAuthoring.h"
#include "CirrovaBuiltInModules.h"
#include "CirrovaModuleGraphDocument.h"
#include "UObject/StrongObjectPtr.h"

namespace CirrovaTestT29
{
	const FName BoostChannel(TEXT("T29Boost"));
	const FName ColdChannel(TEXT("T29Cold"));
	constexpr int64 ForwardId = 10;
	constexpr int64 SideId = 20;
	constexpr float ThrustN = 6000.0f;
	constexpr float MassKg = 1000.0f;
	constexpr double Accel = ThrustN / MassKg;
	constexpr double InputSettleSeconds = 0.25;
	constexpr double WindowSeconds = 0.45;
	constexpr double CoastTolerance = 0.25;

	FCirrovaTestModuleConfig MakeThruster(const int64 Id, const double Yaw, const FName Channel)
	{
		FCirrovaTestModuleConfig Config;
		Config.TypeId = FName(TEXT("Thruster"));
		Config.StableId = Id;
		Config.Channel = Channel;
		Config.LocalTransform.SetRotation(FRotator(0, Yaw, 0).Quaternion());
		Config.Parameters.Add(FName(TEXT("ThrustN")), ThrustN);
		return Config;
	}

	FCirrovaGraphEdge* FindSourceEdge(UCirrovaModuleGraph& Graph, const int64 SourceId, const int64 TargetModuleId)
	{
		return Graph.Edges.FindByPredicate(
			[SourceId, TargetModuleId](const FCirrovaGraphEdge& Edge)
			{
				return Edge.Source.NodeId == SourceId && Edge.Target.NodeId == TargetModuleId;
			});
	}

	int64 FindSourceId(const UCirrovaModuleGraph& Graph, const FName Channel)
	{
		for (const FCirrovaGraphSource& Source : Graph.Sources)
		{
			if (Source.Channel == Channel) { return Source.StableId; }
		}
		return 0;
	}

	class FT29ModuleGraphScenario final : public FCirrovaTestScenario
	{
	public:
		FT29ModuleGraphScenario() : FCirrovaTestScenario(TEXT("T29"), 20.0f) {}

	private:
		enum class EPhase
		{
			Startup, Forward, Side, Saved, Rejected, ReloadStartup, ReloadedLow, ReloadedHigh, Disconnected, Done
		};
		EPhase Phase = EPhase::Startup;
		TStrongObjectPtr<UCirrovaModuleGraph> Graph;
		FString SavedJson;
		int64 ExpectedRevision = 0;
		double PhaseStart = 0.0;
		double AppliedAt = -1.0;
		double WindowStart = 0.0;
		int32 Samples = 0;
		FVector WindowVelocity = FVector::ZeroVector;
		TWeakObjectPtr<ACirrovaTestVehicle> RigRef;

		void BeginPhase(const EPhase Next, const double Now, const int64 Revision)
		{
			Phase = Next;
			ExpectedRevision = Revision;
			PhaseStart = Now;
			AppliedAt = -1.0;
			Samples = 0;
		}

		ACirrovaTestVehicle* SpawnRig(FCirrovaTestHarness& Harness, const bool bReloaded)
		{
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = MassKg;
			const FTransform Pose(
				FRotator(0, bReloaded ? -65 : 35, 0),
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
			RigRef = Rig;
			return Rig;
		}

		bool Apply(UCirrovaVehicleComponent& Vehicle, UCirrovaModuleGraph* Candidate,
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

		void ExpectRejection(UCirrovaVehicleComponent& Vehicle, UCirrovaModuleGraph* Candidate,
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
			UCirrovaModuleGraph* Base = Graph.Get();
			if (!Base) { return; }

			{
				TStrongObjectPtr<UCirrovaModuleGraph> Bad = TStrongObjectPtr<UCirrovaModuleGraph>(
					DuplicateObject<UCirrovaModuleGraph>(Base, GetTransientPackage()));
				for (FCirrovaGraphEdge& Edge : Bad->Edges)
				{
					if (Edge.Target.NodeId == ForwardId) { Edge.Target.Port = FName(TEXT("NotTrigger")); }
				}
				ExpectRejection(Vehicle, Bad.Get(), TEXT("bad port"), Revision);
			}
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Bad = TStrongObjectPtr<UCirrovaModuleGraph>(
					DuplicateObject<UCirrovaModuleGraph>(Base, GetTransientPackage()));
				for (FCirrovaGraphEdge& Edge : Bad->Edges)
				{
					if (Edge.Target.NodeId == ForwardId) { Edge.Target.NodeId = 999999; }
				}
				ExpectRejection(Vehicle, Bad.Get(), TEXT("dangling target"), Revision);
			}
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Bad = TStrongObjectPtr<UCirrovaModuleGraph>(
					DuplicateObject<UCirrovaModuleGraph>(Base, GetTransientPackage()));
				// 源节点端口容量为 8：追加超过容量的连线必须被拒绝。
				const int64 BoostSource = FindSourceId(*Bad, BoostChannel);
				if (BoostSource > 0)
				{
					for (int32 Index = 0; Index < 10; ++Index)
					{
						FCirrovaTestModuleConfig ExtraConfig;
						ExtraConfig.TypeId = FName(TEXT("Thruster"));
						ExtraConfig.StableId = 30000 + Index;
						ExtraConfig.LocalTransform = FTransform::Identity;
						FCirrovaGraphModule& Node = Bad->Modules.AddDefaulted_GetRef();
						Node.StableId = ExtraConfig.StableId;
						Node.Module = CreateModuleInstance(Bad.Get(), UThrusterModule::StaticClass());
						FCirrovaGraphEdge& Edge = Bad->Edges.AddDefaulted_GetRef();
						Edge.StableId = 900000 + Index;
						Edge.Source.NodeId = BoostSource;
						Edge.Source.Port = FName(TEXT("Value"));
						Edge.Target.NodeId = ExtraConfig.StableId;
						Edge.Target.Port = FName(TEXT("trigger"));
					}
				}
				ExpectRejection(Vehicle, Bad.Get(), TEXT("source fanout"), Revision);
			}
		}

		void CheckMotion(const TCHAR* Label, const FVector& DeltaV, const double Duration, const FVector& Expected)
		{
			const FString Prefix(Label);
			AddMetric(Prefix + TEXT("_local_dvx_m_s"), DeltaV.X);
			AddMetric(Prefix + TEXT("_local_dvy_m_s"), DeltaV.Y);
			AddMetric(Prefix + TEXT("_window_s"), Duration);
			const FVector A = DeltaV / FMath::Max(Duration, 1e-3);
			const bool bMatches = Expected.IsZero() ? DeltaV.Size() < CoastTolerance : A.Equals(Expected, 1.5);
			AddCheck(bMatches, FString::Printf(
				TEXT("%s: local dV %s m/s over %.3f s (acceleration %s, expected %s m/s^2)"),
				Label, *DeltaV.ToString(), Duration, *A.ToString(), *Expected.ToString()));
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			ACirrovaTestVehicle* Rig = SpawnRig(Harness, false);
			if (!Rig || !Rig->GetVehicleComponent()) { return; }
			TArray<FCirrovaTestModuleConfig> Configs;
			Configs.Add(MakeThruster(ForwardId, 0, BoostChannel));
			Configs.Add(MakeThruster(SideId, 90, ColdChannel));
			Graph.Reset(Rig->BuildModuleGraph(Configs));
			PhaseStart = Harness.GetTime();
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Rig = RigRef.Get();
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
					if (Apply(Vehicle, Graph.Get(), EPhase::Forward, Now, TEXT("initial graph")))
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

			const FVector V = Sample->Rotation.UnrotateVector(Sample->Velocity) * 0.01;
			if (++Samples == 1) { WindowStart = Now; WindowVelocity = V; }
			const double Duration = Now - WindowStart;
			if (Duration < WindowSeconds || Samples < 4) { return; }
			const FVector DeltaV = V - WindowVelocity;
			const FVector ForwardAccel(Accel, 0, 0);
			const FVector SideAccel(0, Accel, 0);

			switch (Phase)
			{
			case EPhase::Forward:
			{
				CheckMotion(TEXT("forward"), DeltaV, Duration, ForwardAccel);
				const int64 BoostSource = FindSourceId(*Graph, BoostChannel);
				const int64 ColdSource = FindSourceId(*Graph, ColdChannel);
				FCirrovaGraphEdge* BoostEdge = FindSourceEdge(*Graph, BoostSource, ForwardId);
				FCirrovaGraphEdge* ColdEdge = FindSourceEdge(*Graph, ColdSource, SideId);
				if (BoostEdge && ColdEdge)
				{
					Swap(BoostEdge->Target.NodeId, ColdEdge->Target.NodeId);
				}
				Apply(Vehicle, Graph.Get(), EPhase::Side, Now, TEXT("live rewire"));
				break;
			}
			case EPhase::Side:
			{
				CheckMotion(TEXT("rewired"), DeltaV, Duration, SideAccel);
				if (!Save(Vehicle, SavedJson, TEXT("rewired"))) { return; }
				AddCheck(SavedJson.Contains(TEXT("\"Version\":4")), TEXT("Module graph JSON version is not 4"));
				AddCheck(SavedJson.Contains(TEXT("\"ModuleClass\""), ESearchCase::CaseSensitive),
					TEXT("Module graph JSON missing ModuleClass field"));
				AddCheck(SavedJson.Contains(TEXT("\"PhysicsProperties\""), ESearchCase::CaseSensitive),
					TEXT("Module graph JSON missing PhysicsProperties field"));
				AddCheck(SavedJson.Contains(TEXT("\"T29Boost\""), ESearchCase::CaseSensitive),
					TEXT("Module graph JSON missing source channel"));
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
				BeginPhase(EPhase::ReloadStartup, Now, 0);
				return;
			}
			case EPhase::ReloadedLow:
			{
				CheckMotion(TEXT("reloaded_low"), DeltaV, Duration, FVector::ZeroVector);
				FString ReloadedJson;
				if (!Save(Vehicle, ReloadedJson, TEXT("reloaded"))) { return; }
				AddCheck(ReloadedJson.Equals(SavedJson, ESearchCase::CaseSensitive), TEXT("JSON round trip changed the graph"));
				AddCheck(Vehicle.SetTriggerChannel(BoostChannel, true), TEXT("Reloaded Boost channel missing"));
				Vehicle.SetInputAxis1D(BoostChannel, 1.0f);
				BeginPhase(EPhase::ReloadedHigh, Now, Revision);
				break;
			}
			case EPhase::ReloadedHigh:
			{
				CheckMotion(TEXT("reloaded_high"), DeltaV, Duration, SideAccel);
				for (int32 Index = Graph->Edges.Num() - 1; Index >= 0; --Index)
				{
					const FCirrovaGraphEdge& Edge = Graph->Edges[Index];
					if (Edge.Source.NodeId == FindSourceId(*Graph, BoostChannel)
						|| Edge.Source.NodeId == FindSourceId(*Graph, ColdChannel))
					{
						Graph->Edges.RemoveAt(Index);
					}
				}
				if (Apply(Vehicle, Graph.Get(), EPhase::Disconnected, Now, TEXT("explicit disconnect")))
				{
					Vehicle.SetTriggerChannel(BoostChannel, true);
					Vehicle.SetInputAxis1D(BoostChannel, 1.0f);
				}
				break;
			}
			case EPhase::Disconnected:
				CheckMotion(TEXT("disconnected_boost"), DeltaV, Duration, FVector::ZeroVector);
				Complete(TEXT("Explicit module graph rewiring, JSON v4 rebuild, disconnection and rejection rollback verified"));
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
