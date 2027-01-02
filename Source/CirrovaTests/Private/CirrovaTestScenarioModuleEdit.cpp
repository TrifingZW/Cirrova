#include "CirrovaTestScenarios.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	// A centered 6000 N effector on the undamped 1000 kg airborne box adds 6 m/s per second.
	constexpr double Accel = 6.0;
	constexpr float BurnSeconds = 1.5f;

	FCirrovaTestModuleConfig Thruster(int64 Id, FName Channel, FRotator Rotation)
	{
		FCirrovaTestModuleConfig Config;
		Config.TypeId = TEXT("Thruster");
		Config.StableId = Id;
		Config.Channel = Channel;
		Config.LocalTransform.SetRotation(Rotation.Quaternion());
		Config.Parameters.Add(TEXT("ThrustN"), 6000.0f);
		return Config;
	}

	class FT28ModuleEditScenario final : public FCirrovaTestScenario
	{
	public:
		FT28ModuleEditScenario() : FCirrovaTestScenario(TEXT("T28"), 12.0f) {}

	private:
		enum class EPhase { Warmup, Original, Rewired, Rollback, Removed, Readded };
		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0, WindowStart = 0, StartVz = 0, RemovalVx = 0;
		FVector WindowVelocity = FVector::ZeroVector;
		int32 Samples = 0;
		FCirrovaTestModuleConfig PrivateSide, PrivateOpposite, NamedSide, Forward, Rocket;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			Forward = Thruster(40, TEXT("Boost"), FRotator::ZeroRotator);
			PrivateSide = Thruster(20, NAME_None, FRotator(0, 90, 0));
			PrivateOpposite = Thruster(60, NAME_None, FRotator(0, -90, 0));
			Rocket = Thruster(30, TEXT("Launch"), FRotator(90, 0, 0));
			Rocket.TypeId = TEXT("Firework");
			Rocket.Parameters.Add(TEXT("DurationSeconds"), BurnSeconds);
			NamedSide = Thruster(10, TEXT("Boost"), FRotator(0, 90, 0));

			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = 1000;
			Setup.Modules = {Forward, Rocket, PrivateSide, PrivateOpposite};
			const FTransform Pose(Harness.GetTestOrigin() + FVector(0, 0, 5000));
			ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
			if (!Rig || !Rig->GetChassis()) { Fail(TEXT("Could not spawn T28 vehicle")); return; }
			Rig->GetChassis()->SetEnableGravity(false);
			Rig->ZeroMotion();
		}

		bool Apply(ACirrovaTestVehicle& Rig, UCirrovaVehicleComponent& Vehicle, const TArray<FCirrovaTestModuleConfig>& Candidate)
		{
			TStrongObjectPtr<UCirrovaModuleGraph> Graph(Rig.BuildModuleGraph(Candidate));
			FString Error;
			if (Vehicle.TrySetModuleGraph(Graph.Get(), Error)) { return true; }
			Fail(TEXT("Valid edit rejected: ") + Error);
			return false;
		}

		void ExpectRejection(ACirrovaTestVehicle& Rig, UCirrovaVehicleComponent& Vehicle, const FCirrovaTestModuleConfig& Bad, const TCHAR* Label)
		{
			const TArray<FCirrovaTestModuleConfig> Candidate = {NamedSide, Bad};
			TStrongObjectPtr<UCirrovaModuleGraph> Graph(Rig.BuildModuleGraph(Candidate));
			FString Error;
			const bool bAccepted = Vehicle.TrySetModuleGraph(Graph.Get(), Error);
			AddCheck(!bAccepted && !Error.IsEmpty(), FString::Printf(TEXT("%s: expected false and a reason"), Label));
			AddCheck(!Vehicle.SetTriggerChannel(Bad.Channel, true), TEXT("Rejected channel became addressable"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			if (Elapsed < 0.25f || Harness.GetRegisteredVehicleCount() != 1) { return; }
			const FCirrovaTestVehicleSample* S = Harness.GetLatest(0);
			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			if (!IsValid(Rig) || !Rig->GetVehicleComponent() || !S || S->Time != Now || !S->IsFinite() || S->bGrounded)
			{
				Fail(TEXT("Expected fresh, finite airborne telemetry"));
				return;
			}
			UCirrovaVehicleComponent& Vehicle = *Rig->GetVehicleComponent();
			const FVector V = S->Velocity * 0.01; // m/s
			if (Phase == EPhase::Warmup)
			{
				StartVz = V.Z;
				AddCheck(Vehicle.SetTriggerChannel(TEXT("Boost"), true), TEXT("Missing original Boost"));
				AddCheck(Vehicle.SetTriggerChannel(TEXT("Launch"), true), TEXT("Missing original Launch"));
				Vehicle.SetModuleTrigger(2, true);
				Phase = EPhase::Original;
				PhaseStart = Now;
				return;
			}

			// Skip asynchronous input/snapshot latency. For a completed burn also check the
			// integral from ignition, so a transient second burn cannot hide in this gap.
			const bool bWaitForBurn = Phase == EPhase::Rewired || Phase == EPhase::Readded || Phase == EPhase::Rollback;
			if (Now - PhaseStart < (bWaitForBurn ? BurnSeconds + 0.25 : 0.25)) { return; }
			if (++Samples == 1) { WindowStart = Now; WindowVelocity = V; }
			if (Now - WindowStart < 0.45 || Samples < 4) { return; }
			const FVector A = (V - WindowVelocity) / (Now - WindowStart);
			const auto CheckMotion = [&](const TCHAR* Label, FVector Expected)
			{
				AddCheck(A.Equals(Expected, 1.5), FString::Printf(TEXT("%s: acceleration %s, expected %s m/s^2"),
					Label, *A.ToString(), *Expected.ToString()));
				AddMetric(FString(Label) + TEXT("_dvz_since_ignition_m_s"), V.Z - StartVz);
			};
			const auto CheckBurn = [&]()
			{
				AddCheck(FMath::Abs(V.Z - StartVz - Accel * BurnSeconds) < 0.75, FString::Printf(
					TEXT("Expected exactly one %.2f m/s burn, got %.2f m/s"), Accel * BurnSeconds, V.Z - StartVz));
			};

			switch (Phase)
			{
			case EPhase::Original:
				CheckMotion(TEXT("original"), FVector(Accel, Accel, Accel));
				AddCheck(V.Z - StartVz > 2 && V.Z - StartVz < 7, TEXT("Edit must interrupt a partially consumed burn"));
				// Remove the firing +X thruster. Its replacement and the still-burning rocket
				// share a new, initially low channel. Boost moves to a different +Y effector.
				RemovalVx = V.X;
				Forward.StableId = 50;
				Forward.Channel = Rocket.Channel = TEXT("Cold");
				if (!Apply(*Rig, Vehicle, {PrivateOpposite, NamedSide, Forward, PrivateSide, Rocket})) { return; }
				AddCheck(!Vehicle.SetTriggerChannel(TEXT("Launch"), true), TEXT("Removed Launch still resolves"));
				Phase = EPhase::Rewired;
				break;
			case EPhase::Rewired:
				CheckMotion(TEXT("rewired"), FVector(0, 2 * Accel, 0));
				AddCheck(FMath::Abs(V.X - RemovalVx) < 0.6, TEXT("Removed thruster did not promptly coast at its attained speed"));
				CheckBurn();
				Forward.Channel = Rocket.Channel = TEXT("Hot");
				if (!Apply(*Rig, Vehicle, {Rocket, Forward, NamedSide, PrivateSide, PrivateOpposite})) { return; }
				AddCheck(Vehicle.SetTriggerChannel(TEXT("Hot"), true), TEXT("New Hot channel unavailable on return"));
				{
					FCirrovaTestModuleConfig Bad = NamedSide;
					Bad.Channel = TEXT("Rejected");
					ExpectRejection(*Rig, Vehicle, Bad, TEXT("duplicate StableId"));
					Bad.StableId = 99;
					Bad.TypeId = TEXT("T28UnknownType");
					ExpectRejection(*Rig, Vehicle, Bad, TEXT("unknown TypeId"));
				}
				Phase = EPhase::Rollback;
				break;
			case EPhase::Rollback:
				CheckMotion(TEXT("rollback"), FVector(Accel, 2 * Accel, 0));
				CheckBurn(); // Hot drove +X, but must not reignite the spent rocket.
				if (!Apply(*Rig, Vehicle, {NamedSide})) { return; }
				Phase = EPhase::Removed;
				break;
			case EPhase::Removed:
				CheckMotion(TEXT("removed"), FVector(0, Accel, 0));
				StartVz = V.Z;
				if (!Apply(*Rig, Vehicle, {Rocket, PrivateSide, NamedSide})) { return; }
				AddCheck(Vehicle.SetTriggerChannel(TEXT("Hot"), true), TEXT("Re-added Hot channel unavailable"));
				Phase = EPhase::Readded;
				break;
			case EPhase::Readded:
				CheckMotion(TEXT("readded"), FVector(0, Accel, 0)); // Private level must not resurrect.
				CheckBurn(); // Same rocket ID, but a fresh one-shot executor.
				Complete(TEXT("Live module edits, rollback, channel levels and one-shot lifetime verified"));
				return;
			default: return;
			}
			PhaseStart = Now;
			Samples = 0;
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateModuleEditScenario()
{
	return MakeUnique<FT28ModuleEditScenario>();
}
