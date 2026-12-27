#include "CirrovaTestScenarios.h"

#include "CirrovaContainerTypes.h"
#include "CirrovaModuleGraphDocument.h"

namespace
{
	constexpr int32 T34VehicleCount = 3;
	constexpr float T34MassKg = 1000.0f;
	constexpr float T34SignalThrustN = 6000.0f;
	constexpr double T34SignalAccel = 6000.0 / 1000.0;
	constexpr float T34ShaftMaxThrustN = 6000.0f;
	constexpr float T34ReferenceOmegaRadPerSec = 100.0f;
	constexpr float T34LoadedCoefficient = 0.5f;
	constexpr float T34FreeCoefficient = 0.0f;
	constexpr float T34MinEngineRPM = 50.0f;
	constexpr double T34SettleSeconds = 0.25;
	constexpr double T34WindowSeconds = 0.45;
	constexpr double T34SignalAccelTolerance = 1.5;
	constexpr double T34LateralAccelTolerance = 0.5;
	constexpr double T34ShaftMinDeltaV = 0.3;
	constexpr double T34RpmMargin = 1.0;

	constexpr uint32 T34EffectorMask =
		1u << static_cast<uint32>(CirrovaContainer::EExecutionClass::Effector);
	constexpr uint32 T34DrivetrainMask =
		1u << static_cast<uint32>(CirrovaContainer::EExecutionClass::Drivetrain1D);
	constexpr uint32 T34ShaftMask = T34DrivetrainMask | T34EffectorMask;

	constexpr int64 T34SignalAssemblyId = 3401;
	constexpr int64 T34SignalSourceId = 5001;
	constexpr int64 T34SignalModuleId = 5002;
	constexpr int64 T34SignalEdgeId = 5003;
	const FName T34SignalChannel(TEXT("T34Signal"));

	constexpr int64 T34LoadedAssemblyId = 3402;
	constexpr int64 T34FreeAssemblyId = 3403;
	constexpr int64 T34ShaftAnchorId = 5101;
	constexpr int64 T34ShaftModuleId = 5102;
	constexpr int64 T34ShaftEdgeId = 5103;
	const FName T34ShaftAnchorName(TEXT("Pto1"));

	constexpr int64 T34RejectSourceId = 5201;
	constexpr int64 T34RejectTriggerEdgeId = 5203;

	FCirrovaModuleGraphDocument MakeT34SignalDocument()
	{
		FCirrovaModuleGraphDocument Doc;
		Doc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
		Doc.AssemblyId = T34SignalAssemblyId;

		FCirrovaGraphSource& Source = Doc.Sources.AddDefaulted_GetRef();
		Source.StableId = T34SignalSourceId;
		Source.Channel = T34SignalChannel;

		FCirrovaGraphModule& Module = Doc.Modules.AddDefaulted_GetRef();
		Module.StableId = T34SignalModuleId;
		Module.TypeId = FName(TEXT("Propeller"));
		Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
		Module.LocalTransform = FTransform::Identity;
		Module.Parameters.Add(FName(TEXT("ThrustN")), T34SignalThrustN);
		Module.Parameters.Add(FName(TEXT("MaxThrustN")), 0.0f);

		FCirrovaGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
		Edge.StableId = T34SignalEdgeId;
		Edge.Source.NodeId = T34SignalSourceId;
		Edge.Source.Port = CirrovaModuleGraph::SourcePort;
		Edge.Target.NodeId = T34SignalModuleId;
		Edge.Target.Port = CirrovaModuleGraph::SinkPort;
		return Doc;
	}

	FCirrovaModuleGraphDocument MakeT34ShaftDocument(const int64 AssemblyId, const float LoadCoefficient)
	{
		FCirrovaModuleGraphDocument Doc;
		Doc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
		Doc.AssemblyId = AssemblyId;

		FCirrovaGraphAnchor& Anchor = Doc.Anchors.AddDefaulted_GetRef();
		Anchor.StableId = T34ShaftAnchorId;
		Anchor.Anchor = T34ShaftAnchorName;

		FCirrovaGraphModule& Module = Doc.Modules.AddDefaulted_GetRef();
		Module.StableId = T34ShaftModuleId;
		Module.TypeId = FName(TEXT("Propeller"));
		Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
		Module.LocalTransform = FTransform::Identity;
		Module.Parameters.Add(FName(TEXT("MaxThrustN")), T34ShaftMaxThrustN);
		Module.Parameters.Add(FName(TEXT("ReferenceOmegaRadPerSec")), T34ReferenceOmegaRadPerSec);
		Module.Parameters.Add(FName(TEXT("LoadTorqueCoefficient")), LoadCoefficient);
		Module.Parameters.Add(FName(TEXT("ThrustN")), 0.0f);

		FCirrovaGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
		Edge.StableId = T34ShaftEdgeId;
		Edge.Source.NodeId = T34ShaftAnchorId;
		Edge.Source.Port = CirrovaModuleGraph::ShaftPort;
		Edge.Target.NodeId = T34ShaftModuleId;
		Edge.Target.Port = CirrovaModuleGraph::ShaftPort;
		return Doc;
	}

	/** Propeller shaft/signal dual mode, PTO anchors, mode exclusion, rejection and JSON anchors. */
	class FT34PropellerScenario final : public FCirrovaTestScenario
	{
	public:
		FT34PropellerScenario() : FCirrovaTestScenario(TEXT("T34"), 20.0f) {}

	private:
		enum class EPhase { Warmup, AcceptWait, Settle, Window };

		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		double WindowStart = 0.0;
		int32 Samples = 0;
		int64 ExpectedRevision0 = 0;
		int64 ExpectedRevision1 = 0;
		int64 ExpectedRevision2 = 0;
		double SignalRpmSum = 0.0;
		double LoadedRpmSum = 0.0;
		double FreeRpmSum = 0.0;
		FCirrovaModuleGraphDocument SignalGraph;
		FCirrovaModuleGraphDocument LoadedGraph;
		FCirrovaModuleGraphDocument FreeGraph;
		FVector SignalStartLocal = FVector::ZeroVector;
		FVector LoadedStartLocal = FVector::ZeroVector;
		FVector FreeStartLocal = FVector::ZeroVector;
		FVector SignalStartWorld = FVector::ZeroVector;
		FVector LoadedStartWorld = FVector::ZeroVector;
		FVector FreeStartWorld = FVector::ZeroVector;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = T34MassKg;

			static const TCHAR* const Labels[T34VehicleCount] = {
				TEXT("signal_propeller"), TEXT("shaft_loaded"), TEXT("shaft_free")
			};
			const FVector Origin = Harness.GetTestOrigin() + FVector(0.0, 0.0, 5000.0);
			for (int32 Index = 0; Index < T34VehicleCount; ++Index)
			{
				const FTransform Pose(Origin + FVector(0.0, Index * 3000.0, 0.0));
				ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
				if (!IsValid(Rig) || !Rig->GetChassis() || !Rig->GetVehicleComponent())
				{
					Fail(TEXT("Could not spawn T34 propeller vehicles"));
					return;
				}
				Harness.SetVehicleLabel(Index, Labels[Index]);
				Rig->GetChassis()->SetEnableGravity(false);
				Rig->ZeroMotion();
				Rig->KeepAwake();
			}
		}

		bool SubmitGraph(
			UCirrovaVehicleComponent& Component,
			const FCirrovaModuleGraphDocument& Doc,
			const TCHAR* Label,
			int64& OutExpectedRevision
		)
		{
			OutExpectedRevision = Component.GetAppliedModuleRevision() + 1;
			FString Error;
			if (Component.TrySetModuleGraph(Doc, Error))
			{
				return true;
			}
			Fail(FString::Printf(TEXT("%s graph rejected: %s"), Label, *Error));
			return false;
		}

		void BeginSubmission(FCirrovaTestHarness& Harness, const double Now)
		{
			ACirrovaTestVehicle* SignalRig = Harness.GetVehicle(0);
			ACirrovaTestVehicle* LoadedRig = Harness.GetVehicle(1);
			ACirrovaTestVehicle* FreeRig = Harness.GetVehicle(2);
			if (!IsValid(SignalRig) || !SignalRig->GetVehicleComponent()
				|| !IsValid(LoadedRig) || !LoadedRig->GetVehicleComponent()
				|| !IsValid(FreeRig) || !FreeRig->GetVehicleComponent())
			{
				Fail(TEXT("Lost T34 propeller vehicles"));
				return;
			}

			UCirrovaVehicleComponent& Signal = *SignalRig->GetVehicleComponent();
			UCirrovaVehicleComponent& Loaded = *LoadedRig->GetVehicleComponent();
			UCirrovaVehicleComponent& Free = *FreeRig->GetVehicleComponent();

			SignalGraph = MakeT34SignalDocument();
			LoadedGraph = MakeT34ShaftDocument(T34LoadedAssemblyId, T34LoadedCoefficient);
			FreeGraph = MakeT34ShaftDocument(T34FreeAssemblyId, T34FreeCoefficient);

			if (!SubmitGraph(Signal, SignalGraph, TEXT("signal"), ExpectedRevision0)
				|| !SubmitGraph(Loaded, LoadedGraph, TEXT("loaded shaft"), ExpectedRevision1)
				|| !SubmitGraph(Free, FreeGraph, TEXT("free shaft"), ExpectedRevision2))
			{
				return;
			}

			AddCheck(Signal.SetTriggerChannel(T34SignalChannel, true), TEXT("Signal channel T34Signal missing"));
			LoadedRig->SetInputs(1.0f, 0.0f, 0.0f, 1);
			FreeRig->SetInputs(1.0f, 0.0f, 0.0f, 1);

			Phase = EPhase::AcceptWait;
			PhaseStart = Now;
		}

		void CheckMode(
			UCirrovaVehicleComponent& Component,
			const TCHAR* Label,
			const TCHAR* MetricPrefix,
			const int64 StableId,
			const uint32 ExpectedMode,
			const uint32 ExpectedMask
		)
		{
			uint32 ModeId = 0;
			uint32 ClassMask = 0;
			const bool bFound = Component.GetModuleExecutionMode(StableId, ModeId, ClassMask);
			AddCheck(bFound, FString::Printf(TEXT("%s: module %lld missing from accepted plan"), Label, StableId));
			if (!bFound)
			{
				return;
			}
			AddMetric(FString::Printf(TEXT("%s_mode_id"), MetricPrefix), ModeId);
			AddMetric(FString::Printf(TEXT("%s_class_mask"), MetricPrefix), ClassMask);
			AddCheck(ModeId == ExpectedMode,
				FString::Printf(TEXT("%s: mode %u, expected %u"), Label, ModeId, ExpectedMode));
			AddCheck(ClassMask == ExpectedMask,
				FString::Printf(TEXT("%s: class mask %u, expected %u"), Label, ClassMask, ExpectedMask));
		}

		void CheckRejectionsAndJson(UCirrovaVehicleComponent& Loaded)
		{
			const int64 RevisionBefore = Loaded.GetAppliedModuleRevision();

			FCirrovaModuleGraphDocument BothPorts = LoadedGraph;
			FCirrovaGraphSource& RejectSource = BothPorts.Sources.AddDefaulted_GetRef();
			RejectSource.StableId = T34RejectSourceId;
			RejectSource.Channel = FName(TEXT("T34Reject"));
			FCirrovaGraphEdge& TriggerEdge = BothPorts.Edges.AddDefaulted_GetRef();
			TriggerEdge.StableId = T34RejectTriggerEdgeId;
			TriggerEdge.Source.NodeId = T34RejectSourceId;
			TriggerEdge.Source.Port = CirrovaModuleGraph::SourcePort;
			TriggerEdge.Target.NodeId = T34ShaftModuleId;
			TriggerEdge.Target.Port = CirrovaModuleGraph::SinkPort;

			FString DocError;
			const bool bDualPortDocValid = BothPorts.Validate(DocError);
			AddCheck(bDualPortDocValid,
				TEXT("Dual-port candidate failed document validation: ") + DocError);
			FString RejectError;
			const bool bBothAccepted = Loaded.TrySetModuleGraph(BothPorts, RejectError);
			AddCheck(!bBothAccepted && !RejectError.IsEmpty(),
				TEXT("Propeller with both Trigger and Shaft connections was accepted"));
			AddCheck(Loaded.GetAppliedModuleRevision() == RevisionBefore,
				TEXT("Rejected dual-port graph changed the applied revision"));
			CheckMode(Loaded, TEXT("shaft after dual-port rejection"), TEXT("rejected_dual"),
				T34ShaftModuleId, 1, T34ShaftMask);

			FCirrovaModuleGraphDocument BogusAnchor = LoadedGraph;
			AddCheck(BogusAnchor.Anchors.Num() == 1, TEXT("Shaft template has no anchor"));
			if (BogusAnchor.Anchors.Num() == 1)
			{
				BogusAnchor.Anchors[0].Anchor = FName(TEXT("BogusPto"));
				FString AnchorDocError;
				const bool bBogusAnchorDocValid = BogusAnchor.Validate(AnchorDocError);
				AddCheck(bBogusAnchorDocValid,
					TEXT("Unknown-anchor candidate failed document validation: ") + AnchorDocError);
				FString AnchorError;
				const bool bBogusAccepted = Loaded.TrySetModuleGraph(BogusAnchor, AnchorError);
				AddCheck(!bBogusAccepted && !AnchorError.IsEmpty(),
					TEXT("Unknown anchor BogusPto was accepted"));
				AddCheck(Loaded.GetAppliedModuleRevision() == RevisionBefore,
					TEXT("Rejected unknown anchor changed the applied revision"));
				CheckMode(Loaded, TEXT("shaft after unknown-anchor rejection"), TEXT("rejected_anchor"),
					T34ShaftModuleId, 1, T34ShaftMask);
			}

			FString Json;
			FString JsonError;
			const bool bJson = LoadedGraph.ToJson(Json, JsonError);
			AddCheck(bJson, TEXT("Shaft graph ToJson failed: ") + JsonError);
			if (bJson)
			{
				AddCheck(Json.Contains(TEXT("anchors")), TEXT("Shaft graph JSON lacks anchors"));
				FCirrovaModuleGraphDocument Parsed;
				FString ParseError;
				const bool bParsed = FCirrovaModuleGraphDocument::FromJson(Json, Parsed, ParseError);
				AddCheck(bParsed, TEXT("Shaft graph FromJson failed: ") + ParseError);
				if (bParsed)
				{
					AddCheck(Parsed.Anchors.Num() == 1,
						FString::Printf(TEXT("Parsed anchors %d, expected 1"), Parsed.Anchors.Num()));
					if (Parsed.Anchors.Num() == 1)
					{
						AddCheck(Parsed.Anchors[0].Anchor == T34ShaftAnchorName,
							FString::Printf(TEXT("Parsed anchor '%s', expected '%s'"),
								*Parsed.Anchors[0].Anchor.ToString(), *T34ShaftAnchorName.ToString()));
					}
					FString ValidateError;
					const bool bParsedValid = Parsed.Validate(ValidateError);
					AddCheck(bParsedValid,
						TEXT("Parsed shaft graph failed Validate: ") + ValidateError);
				}
			}
		}

		void CheckAcceptance(
			UCirrovaVehicleComponent& Signal,
			UCirrovaVehicleComponent& Loaded,
			UCirrovaVehicleComponent& Free
		)
		{
			CheckMode(Signal, TEXT("signal propeller"), TEXT("signal"),
				T34SignalModuleId, 2, T34EffectorMask);
			CheckMode(Loaded, TEXT("loaded shaft propeller"), TEXT("loaded"),
				T34ShaftModuleId, 1, T34ShaftMask);
			CheckMode(Free, TEXT("free shaft propeller"), TEXT("free"),
				T34ShaftModuleId, 1, T34ShaftMask);
			CheckRejectionsAndJson(Loaded);
		}

		void TickAcceptWait(FCirrovaTestHarness& Harness, const double Now)
		{
			ACirrovaTestVehicle* SignalRig = Harness.GetVehicle(0);
			ACirrovaTestVehicle* LoadedRig = Harness.GetVehicle(1);
			ACirrovaTestVehicle* FreeRig = Harness.GetVehicle(2);
			if (!IsValid(SignalRig) || !SignalRig->GetVehicleComponent()
				|| !IsValid(LoadedRig) || !LoadedRig->GetVehicleComponent()
				|| !IsValid(FreeRig) || !FreeRig->GetVehicleComponent())
			{
				Fail(TEXT("Lost T34 propeller vehicles"));
				return;
			}

			UCirrovaVehicleComponent& Signal = *SignalRig->GetVehicleComponent();
			UCirrovaVehicleComponent& Loaded = *LoadedRig->GetVehicleComponent();
			UCirrovaVehicleComponent& Free = *FreeRig->GetVehicleComponent();
			if (Signal.GetAppliedModuleRevision() != ExpectedRevision0
				|| Loaded.GetAppliedModuleRevision() != ExpectedRevision1
				|| Free.GetAppliedModuleRevision() != ExpectedRevision2)
			{
				if (Now - PhaseStart > 3.0)
				{
					Fail(TEXT("T34 module graphs were not applied in time"));
				}
				return;
			}

			CheckAcceptance(Signal, Loaded, Free);
			Phase = EPhase::Settle;
			PhaseStart = Now;
			Samples = 0;
		}

		void CheckTelemetry(FCirrovaTestHarness& Harness)
		{
			bool bAllFinite = true;
			int32 Count = 0;
			for (int32 Index = 0; Index < T34VehicleCount; ++Index)
			{
				const TArray<FCirrovaTestVehicleSample>& History = Harness.GetSamples(Index);
				Count += History.Num();
				for (const FCirrovaTestVehicleSample& Recorded : History)
				{
					bAllFinite &= Recorded.IsFinite();
				}
			}
			AddMetric(TEXT("samples"), Count);
			AddCheck(bAllFinite, TEXT("Telemetry contained non-finite values"));
		}

		void TickWindow(FCirrovaTestHarness& Harness, const double Now)
		{
			ACirrovaTestVehicle* SignalRig = Harness.GetVehicle(0);
			ACirrovaTestVehicle* LoadedRig = Harness.GetVehicle(1);
			ACirrovaTestVehicle* FreeRig = Harness.GetVehicle(2);
			const FCirrovaTestVehicleSample* SignalSample = Harness.GetLatest(0);
			const FCirrovaTestVehicleSample* LoadedSample = Harness.GetLatest(1);
			const FCirrovaTestVehicleSample* FreeSample = Harness.GetLatest(2);
			if (!IsValid(SignalRig) || !SignalRig->GetVehicleComponent()
				|| !IsValid(LoadedRig) || !LoadedRig->GetVehicleComponent()
				|| !IsValid(FreeRig) || !FreeRig->GetVehicleComponent()
				|| !SignalSample || !LoadedSample || !FreeSample
				|| SignalSample->Time != Now || LoadedSample->Time != Now || FreeSample->Time != Now
				|| !SignalSample->IsFinite() || !LoadedSample->IsFinite() || !FreeSample->IsFinite()
				|| SignalSample->bGrounded || LoadedSample->bGrounded || FreeSample->bGrounded)
			{
				Fail(TEXT("Expected fresh, finite airborne telemetry from all T34 rigs"));
				return;
			}

			UCirrovaVehicleComponent& SignalComponent = *SignalRig->GetVehicleComponent();
			UCirrovaVehicleComponent& LoadedComponent = *LoadedRig->GetVehicleComponent();
			UCirrovaVehicleComponent& FreeComponent = *FreeRig->GetVehicleComponent();

			const FVector SignalLocal = SignalSample->Rotation.UnrotateVector(SignalSample->Velocity) * 0.01;
			const FVector LoadedLocal = LoadedSample->Rotation.UnrotateVector(LoadedSample->Velocity) * 0.01;
			const FVector FreeLocal = FreeSample->Rotation.UnrotateVector(FreeSample->Velocity) * 0.01;
			const FVector SignalWorld = SignalSample->Velocity * 0.01;
			const FVector LoadedWorld = LoadedSample->Velocity * 0.01;
			const FVector FreeWorld = FreeSample->Velocity * 0.01;

			const float SignalRpm = SignalComponent.GetEngineRPM();
			const float LoadedRpm = LoadedComponent.GetEngineRPM();
			const float FreeRpm = FreeComponent.GetEngineRPM();

			if (++Samples == 1)
			{
				WindowStart = Now;
				SignalStartLocal = SignalLocal;
				LoadedStartLocal = LoadedLocal;
				FreeStartLocal = FreeLocal;
				SignalStartWorld = SignalWorld;
				LoadedStartWorld = LoadedWorld;
				FreeStartWorld = FreeWorld;
				SignalRpmSum = 0.0;
				LoadedRpmSum = 0.0;
				FreeRpmSum = 0.0;
			}
			SignalRpmSum += SignalRpm;
			LoadedRpmSum += LoadedRpm;
			FreeRpmSum += FreeRpm;

			const double Duration = Now - WindowStart;
			if (Duration < T34WindowSeconds || Samples < 4)
			{
				return;
			}

			const double InvCount = 1.0 / static_cast<double>(Samples);
			const double SignalRpmMean = SignalRpmSum * InvCount;
			const double LoadedRpmMean = LoadedRpmSum * InvCount;
			const double FreeRpmMean = FreeRpmSum * InvCount;

			const FVector SignalDeltaLocal = SignalLocal - SignalStartLocal;
			const FVector SignalDeltaWorld = SignalWorld - SignalStartWorld;
			const FVector LoadedDeltaLocal = LoadedLocal - LoadedStartLocal;
			const FVector LoadedDeltaWorld = LoadedWorld - LoadedStartWorld;
			const FVector FreeDeltaLocal = FreeLocal - FreeStartLocal;
			const FVector FreeDeltaWorld = FreeWorld - FreeStartWorld;

			const FVector SignalAccelLocal = SignalDeltaLocal / Duration;
			const FVector SignalAccelWorld = SignalDeltaWorld / Duration;
			const FVector LoadedAccelLocal = LoadedDeltaLocal / Duration;
			const FVector FreeAccelLocal = FreeDeltaLocal / Duration;

			AddMetric(TEXT("signal_window_s"), Duration);
			AddMetric(TEXT("signal_local_dvx_m_s"), SignalDeltaLocal.X);
			AddMetric(TEXT("signal_local_accel_x_m_s2"), SignalAccelLocal.X);
			AddMetric(TEXT("signal_world_accel_x_m_s2"), SignalAccelWorld.X);
			AddMetric(TEXT("signal_engine_rpm_mean"), SignalRpmMean);
			AddMetric(TEXT("shaft_window_s"), Duration);
			AddMetric(TEXT("loaded_local_dvx_m_s"), LoadedDeltaLocal.X);
			AddMetric(TEXT("loaded_local_accel_x_m_s2"), LoadedAccelLocal.X);
			AddMetric(TEXT("loaded_engine_rpm_mean"), LoadedRpmMean);
			AddMetric(TEXT("free_local_dvx_m_s"), FreeDeltaLocal.X);
			AddMetric(TEXT("free_local_accel_x_m_s2"), FreeAccelLocal.X);
			AddMetric(TEXT("free_engine_rpm_mean"), FreeRpmMean);
			AddMetric(TEXT("engine_rpm_margin"), FreeRpmMean - LoadedRpmMean);

			AddCheck(
				FMath::Abs(SignalAccelLocal.X - T34SignalAccel) <= T34SignalAccelTolerance
					&& FMath::Abs(SignalAccelWorld.X - T34SignalAccel) <= T34SignalAccelTolerance,
				FString::Printf(
					TEXT("Signal propeller accel local %.3f / world %.3f m/s^2, expected %.3f m/s^2"),
					SignalAccelLocal.X,
					SignalAccelWorld.X,
					T34SignalAccel
				)
			);
			AddCheck(
				FMath::Abs(SignalAccelLocal.Y) <= T34LateralAccelTolerance
					&& FMath::Abs(SignalAccelLocal.Z) <= T34LateralAccelTolerance
					&& FMath::Abs(SignalAccelWorld.Y) <= T34LateralAccelTolerance
					&& FMath::Abs(SignalAccelWorld.Z) <= T34LateralAccelTolerance,
				FString::Printf(
					TEXT("Signal propeller lateral accel local (%.3f, %.3f) world (%.3f, %.3f) m/s^2"),
					SignalAccelLocal.Y,
					SignalAccelLocal.Z,
					SignalAccelWorld.Y,
					SignalAccelWorld.Z
				)
			);

			AddCheck(
				LoadedDeltaLocal.X > T34ShaftMinDeltaV && FreeDeltaLocal.X > T34ShaftMinDeltaV,
				FString::Printf(
					TEXT("Shaft propellers did not accelerate along local +X: loaded %.3f, free %.3f m/s (min %.2f)"),
					LoadedDeltaLocal.X,
					FreeDeltaLocal.X,
					T34ShaftMinDeltaV
				)
			);
			AddCheck(
				LoadedDeltaWorld.X > T34ShaftMinDeltaV && FreeDeltaWorld.X > T34ShaftMinDeltaV,
				FString::Printf(
					TEXT("Shaft propellers did not accelerate along world +X: loaded %.3f, free %.3f m/s (min %.2f)"),
					LoadedDeltaWorld.X,
					FreeDeltaWorld.X,
					T34ShaftMinDeltaV
				)
			);

			AddCheck(
				LoadedRpmMean > T34MinEngineRPM && FreeRpmMean > T34MinEngineRPM,
				FString::Printf(
					TEXT("Shaft engine RPM too low: loaded %.1f, free %.1f (min %.1f)"),
					LoadedRpmMean,
					FreeRpmMean,
					T34MinEngineRPM
				)
			);
			AddCheck(
				LoadedRpmMean < FreeRpmMean - T34RpmMargin,
				FString::Printf(
					TEXT("Loaded shaft engine RPM %.1f not below free %.1f by margin %.1f"),
					LoadedRpmMean,
					FreeRpmMean,
					T34RpmMargin
				)
			);

			CheckTelemetry(Harness);
			AddCheck(
				Harness.GetRegisteredVehicleCount() == T34VehicleCount,
				FString::Printf(
					TEXT("Expected %d registered vehicles, got %d"),
					T34VehicleCount,
					Harness.GetRegisteredVehicleCount()
				)
			);
			Complete(FString::Printf(
				TEXT("Propeller dual mode verified: signal accel %.2f m/s^2; shaft dV loaded %.2f / free %.2f m/s over %.3f s; engine RPM loaded %.1f < free %.1f (margin %.1f)"),
				SignalAccelLocal.X,
				LoadedDeltaLocal.X,
				FreeDeltaLocal.X,
				Duration,
				LoadedRpmMean,
				FreeRpmMean,
				FreeRpmMean - LoadedRpmMean
			));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				if (Harness.GetRegisteredVehicleCount() != T34VehicleCount)
				{
					if (Elapsed > 5.0f) { Fail(TEXT("T34 vehicles were not registered")); }
					return;
				}
				// Wait for the startup plan (revision 1) to be acknowledged before +1 expectations.
				bool bStartupApplied = true;
				for (int32 Index = 0; Index < T34VehicleCount; ++Index)
				{
					ACirrovaTestVehicle* Rig = Harness.GetVehicle(Index);
					UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
					if (!Component)
					{
						Fail(TEXT("Lost T34 propeller vehicles"));
						return;
					}
					bStartupApplied &= Component->GetAppliedModuleRevision() > 0;
				}
				if (!bStartupApplied)
				{
					if (Elapsed > 3.0f) { Fail(TEXT("T34 startup module revision was not applied")); }
					return;
				}
				BeginSubmission(Harness, Now);
				return;
			}
			if (Phase == EPhase::AcceptWait)
			{
				TickAcceptWait(Harness, Now);
				return;
			}
			if (Phase == EPhase::Settle)
			{
				if (Now - PhaseStart < T34SettleSeconds)
				{
					return;
				}
				Phase = EPhase::Window;
				Samples = 0;
				WindowStart = Now;
				return;
			}
			TickWindow(Harness, Now);
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreatePropellerScenario(const FString& Name)
{
	if (Name == TEXT("T34")) { return MakeUnique<FT34PropellerScenario>(); }
	return nullptr;
}
