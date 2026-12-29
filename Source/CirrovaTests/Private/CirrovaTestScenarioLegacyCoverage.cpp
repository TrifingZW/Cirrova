#include "CirrovaTestScenarios.h"

#include "CirrovaControlGraph.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaNetworkPhysics.h"
#include "CirrovaOutputContract.h"
#include "CirrovaPhysicsAdapter.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleTopology.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/PlatformProperties.h"
#include "Misc/App.h"
#include "Misc/Build.h"

namespace
{
	constexpr int64 T150PropellerStableId = 15001;
	constexpr int64 T150AnchorStableId = 15002;
	constexpr int64 T150EdgeStableId = 15003;
	constexpr int64 T150ReuseEdgeStableId = 15004;
	constexpr int64 T150AssemblyId = 150;

	constexpr int64 T150CtrlSensorNodeId = 15101;
	constexpr int64 T150CtrlConstNodeId = 15102;
	constexpr int64 T150CtrlCounterNodeId = 15103;
	constexpr int64 T150CtrlOutputId = 15104;

	class FT150DocBuilder
	{
	public:
		FCirrovaControlGraphDocument Doc;
		int64 NextEdgeId = 1150001;

		FT150DocBuilder()
		{
			Doc.SchemaVersion = CirrovaControlGraph::SchemaVersion;
		}

		FCirrovaControlGraphNode& Node(const int64 StableId, const FName Type, const FName Operation)
		{
			FCirrovaControlGraphNode& Added = Doc.Nodes.AddDefaulted_GetRef();
			Added.StableId = StableId;
			Added.Type = Type;
			Added.Operation = Operation;
			return Added;
		}

		FCirrovaControlGraphNode& Input(const int64 StableId, const TCHAR* Operation)
		{
			return Node(StableId, CirrovaControlGraph::TypeInput, FName(Operation));
		}

		FCirrovaControlGraphNode& Sensor(const int64 StableId, const FName SensorName)
		{
			FCirrovaControlGraphNode& Added = Node(
				StableId, CirrovaControlGraph::TypeInput, FName(TEXT("Sensor")));
			Added.Sensor = SensorName;
			return Added;
		}

		FCirrovaControlGraphNode& Constant(const int64 StableId, const float Value)
		{
			FCirrovaControlGraphNode& Added = Node(
				StableId, CirrovaControlGraph::TypeConstant, FName(TEXT("Value")));
			Added.Parameters.Add(FName(TEXT("Value")), Value);
			return Added;
		}

		FCirrovaControlGraphNode& Output(const int64 StableId, const FName Channel)
		{
			FCirrovaControlGraphNode& Added = Node(
				StableId, CirrovaControlGraph::TypeOutput, FName(TEXT("Channel")));
			Added.Channel = Channel;
			return Added;
		}

		void Edge(const int64 SourceNode, const int64 TargetNode, const FName TargetPort)
		{
			FCirrovaControlGraphEdge& Added = Doc.Edges.AddDefaulted_GetRef();
			Added.StableId = NextEdgeId++;
			Added.SourceNode = SourceNode;
			Added.SourcePort = CirrovaControlGraph::PortOut;
			Added.TargetNode = TargetNode;
			Added.TargetPort = TargetPort;
		}
	};

	TMap<FName, float> T150MakeCounterParams(const float Max, const float Initial)
	{
		TMap<FName, float> Params;
		Params.Add(FName(TEXT("Min")), 0.0f);
		Params.Add(FName(TEXT("Max")), Max);
		Params.Add(FName(TEXT("Initial")), Initial);
		return Params;
	}

	FCirrovaControlGraphDocument MakeT150FilterMigrationDoc(const float TimeConstant)
	{
		FT150DocBuilder Builder;
		Builder.Input(1, TEXT("Throttle"));
		FCirrovaControlGraphNode& Filter = Builder.Node(
			2, CirrovaControlGraph::TypeControl, FName(TEXT("Filter")));
		Filter.Parameters.Add(FName(TEXT("TimeConstant")), TimeConstant);
		Builder.Output(3, FName(TEXT("T150MigFilter")));
		Builder.Edge(1, 2, CirrovaControlGraph::PortA);
		Builder.Edge(2, 3, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeT150CounterMigrationDoc(const float Max, const float Initial)
	{
		FT150DocBuilder Builder;
		Builder.Input(1, TEXT("Throttle"));
		Builder.Input(2, TEXT("Steer"));
		FCirrovaControlGraphNode& Counter = Builder.Node(
			3, CirrovaControlGraph::TypeLogic, FName(TEXT("Counter")));
		Counter.Parameters = T150MakeCounterParams(Max, Initial);
		Builder.Output(4, FName(TEXT("T150MigCounter")));
		Builder.Edge(1, 3, CirrovaControlGraph::PortA);
		Builder.Edge(2, 3, CirrovaControlGraph::PortB);
		Builder.Edge(3, 4, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeT150ComponentCounterDoc(const float Max, const float Initial)
	{
		FT150DocBuilder Builder;
		Builder.Sensor(T150CtrlSensorNodeId, FName(TEXT("T150.Sensor")));
		Builder.Constant(T150CtrlConstNodeId, 0.0f);
		FCirrovaControlGraphNode& Counter = Builder.Node(
			T150CtrlCounterNodeId, CirrovaControlGraph::TypeLogic, FName(TEXT("Counter")));
		Counter.Parameters = T150MakeCounterParams(Max, Initial);
		Builder.Output(T150CtrlOutputId, FName(TEXT("T150.CounterOut")));
		Builder.Edge(T150CtrlSensorNodeId, T150CtrlCounterNodeId, CirrovaControlGraph::PortA);
		Builder.Edge(T150CtrlConstNodeId, T150CtrlCounterNodeId, CirrovaControlGraph::PortB);
		Builder.Edge(T150CtrlCounterNodeId, T150CtrlOutputId, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaModuleGraphDocument MakeT150PropellerDocument(const int64 EdgeId)
	{
		FCirrovaModuleGraphDocument Doc;
		Doc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
		Doc.AssemblyId = T150AssemblyId;

		FCirrovaGraphAnchor& Anchor = Doc.Anchors.AddDefaulted_GetRef();
		Anchor.StableId = T150AnchorStableId;
		Anchor.Anchor = FName(TEXT("Pto1"));

		FCirrovaGraphModule& Module = Doc.Modules.AddDefaulted_GetRef();
		Module.StableId = T150PropellerStableId;
		Module.TypeId = FName(TEXT("Propeller"));
		Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
		Module.LocalTransform = FTransform::Identity;
		Module.Parameters.Add(FName(TEXT("MaxThrustN")), 100.0f);
		Module.Parameters.Add(FName(TEXT("ReferenceOmegaRadPerSec")), 100.0f);
		Module.Parameters.Add(FName(TEXT("LoadTorqueCoefficient")), 0.001f);
		Module.Parameters.Add(FName(TEXT("ThrustN")), 0.0f);

		FCirrovaGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
		Edge.StableId = EdgeId;
		Edge.Source.NodeId = T150AnchorStableId;
		Edge.Source.Port = CirrovaModuleGraph::ShaftPort;
		Edge.Target.NodeId = T150PropellerStableId;
		Edge.Target.Port = CirrovaModuleGraph::ShaftPort;
		return Doc;
	}

	FCirrovaTestVehicleSetup MakeT150DefaultSetup()
	{
		FCirrovaTestVehicleSetup Setup;
		Setup.bEnableAerodynamics = false;
		Setup.bUseNativeSuspension = false;
		Setup.ChassisMassKg = 1000.0f;
		return Setup;
	}

	/** 旧车生命周期、配置索引回退、执行器复用与控制图迁移的闭合测试。 */
	class FT150LegacyCoverageScenario final : public FCirrovaTestScenario
	{
	public:
		FT150LegacyCoverageScenario() : FCirrovaTestScenario(TEXT("T150"), 35.0f) {}

	private:
		enum class EPhase
		{
			Warmup,
			LifecycleDisableWait,
			LifecycleEnableWait,
			LifecycleRebuildWait,
			LifecycleDestroyWait,
			LifecycleRespawnWait,
			FallbackRebuildWait,
			ControlGraphInitWait,
			ControlGraphRiseWait,
			ControlGraphSameWait,
			ControlGraphLowWait,
			ControlGraphResetWait,
			ExecutorAcceptWait,
			ExecutorSpinWait,
			ExecutorReuseWait,
			ExecutorWaitContinue,
			Done
		};

		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;

		FTransform GroundTransform;
		int32 BaselineRegistered = 0;
		int32 CountBeforeDestroy = 0;
		int32 RespawnVehicleIndex = INDEX_NONE;
		TWeakObjectPtr<ACirrovaTestVehicle> OldLifecycleVehicle;
		TWeakObjectPtr<UCirrovaVehicleComponent> OldLifecycleComponent;

		bool bFallbackMappingOk = true;
		float ControlGraphPreservedValue = 0.0f;

		int64 ExpectedRevision = 0;
		int64 ExecutorReuseRevision = 0;
		float ExecutorInitialAngle = 0.0f;
		float ExecutorBaselineAngle = 0.0f;

		static FName ComponentSensorName()
		{
			return FName(TEXT("T150.Sensor"));
		}

		static bool WheelsFinite(const UCirrovaVehicleComponent& Component)
		{
			for (const FCirrovaWheelState& Wheel : Component.GetWheelStates())
			{
				if (!FMath::IsFinite(Wheel.Omega)
					|| !FMath::IsFinite(Wheel.SurfaceSpeed)
					|| !FMath::IsFinite(Wheel.SuspensionLength)
					|| !FMath::IsFinite(Wheel.SuspensionForce)
					|| !FMath::IsFinite(Wheel.SlipRatio)
					|| !FMath::IsFinite(Wheel.SlipAngleDegrees)
					|| !FMath::IsFinite(Wheel.NormalLoad)
					|| !FMath::IsFinite(Wheel.TireLongitudinalForce)
					|| !FMath::IsFinite(Wheel.TireLateralForce)
					|| !FMath::IsFinite(Wheel.WheelAngleRad)
					|| !FMath::IsFinite(Wheel.SteeringAngleDegrees))
				{
					return false;
				}
			}
			return true;
		}

		bool TryReadPropellerAngle(UCirrovaVehicleComponent& Component, float& OutAngle) const
		{
			FCirrovaModuleOutputValue Value;
			if (!Component.TryGetModuleOutputValue(
				T150PropellerStableId, FName(TEXT("CumulativeAngleRad")), Value))
			{
				return false;
			}
			if (!Value.bValid || !FMath::IsFinite(Value.Value)) { return false; }
			OutAngle = Value.Value;
			return true;
		}

		bool CompileT150Doc(
			const FCirrovaControlGraphDocument& Doc,
			FCirrovaControlGraph& OutGraph,
			FString& OutError,
			const FString& Label)
		{
			FString ValidateError;
			if (!Doc.Validate(ValidateError))
			{
				AddCheck(false, Label + TEXT(": Validate failed: ") + ValidateError);
				return false;
			}
			if (!OutGraph.Compile(Doc, OutError))
			{
				AddCheck(false, Label + TEXT(": Compile failed: ") + OutError);
				return false;
			}
			return true;
		}

		bool CheckT150Output(
			const FString& Label,
			const FCirrovaControlGraph& Graph,
			const int64 OutputId,
			const float Expected,
			const float Tolerance)
		{
			float Value = 0.0f;
			const bool bGot = Graph.GetOutput(OutputId, Value);
			const bool bOk = bGot && FMath::IsFinite(Value)
				&& FMath::Abs(Value - Expected) <= Tolerance;
			AddCheck(bOk, FString::Printf(
				TEXT("%s: expected %.5f +/- %.5f, got %d %.5f"),
				*Label, Expected, Tolerance, bGot ? 1 : 0, Value));
			return bOk;
		}

		void RunPureControlGraphChecks()
		{
			bool bFilterOk = true;
			{
				FCirrovaControlInputs On;
				On.Throttle = 1.0f;
				FCirrovaControlInputs Off;
				const float Dt = 0.1f;

				const FCirrovaControlGraphDocument OldDoc = MakeT150FilterMigrationDoc(0.1f);
				FCirrovaControlGraph OldGraph;
				FString Error;
				if (CompileT150Doc(OldDoc, OldGraph, Error, TEXT("T150 Filter old")))
				{
					for (int32 Step = 0; Step < 3; ++Step) { OldGraph.Evaluate(Dt, On); }
					bFilterOk &= CheckT150Output(
						TEXT("T150 Filter old evolved"), OldGraph, 3, 0.875f, 1e-4f);

					const FCirrovaControlGraphDocument SameDoc = MakeT150FilterMigrationDoc(0.1f);
					FCirrovaControlGraph SameGraph;
					if (CompileT150Doc(SameDoc, SameGraph, Error, TEXT("T150 Filter same")))
					{
						SameGraph.MigrateStateFrom(OldGraph);
						bFilterOk &= CheckT150Output(
							TEXT("T150 Filter state migration preserves output"),
							SameGraph, 3, 0.875f, 1e-4f);
						SameGraph.Evaluate(Dt, On);
						bFilterOk &= CheckT150Output(
							TEXT("T150 Filter same TimeConstant preserves state"),
							SameGraph, 3, 0.9375f, 1e-4f);
					}
					else { bFilterOk = false; }

					const FCirrovaControlGraphDocument ResetDoc = MakeT150FilterMigrationDoc(0.2f);
					FCirrovaControlGraph ResetGraph;
					if (CompileT150Doc(ResetDoc, ResetGraph, Error, TEXT("T150 Filter changed")))
					{
						ResetGraph.MigrateStateFrom(OldGraph);
						ResetGraph.Evaluate(Dt, Off);
						bFilterOk &= CheckT150Output(
							TEXT("T150 Filter TimeConstant change resets state"),
							ResetGraph, 3, 0.0f, 1e-4f);
					}
					else { bFilterOk = false; }
				}
				else { bFilterOk = false; }
			}

			bool bCounterOk = true;
			{
				FCirrovaControlInputs On;
				On.Throttle = 1.0f;
				FCirrovaControlInputs Off;
				const float Dt = 0.1f;

				const FCirrovaControlGraphDocument OldDoc = MakeT150CounterMigrationDoc(3.0f, 1.0f);
				FCirrovaControlGraph OldGraph;
				FString Error;
				if (CompileT150Doc(OldDoc, OldGraph, Error, TEXT("T150 Counter old")))
				{
					OldGraph.Evaluate(Dt, On);
					OldGraph.Evaluate(Dt, On);
					bCounterOk &= CheckT150Output(
						TEXT("T150 Counter old evolved"), OldGraph, 4, 2.0f, 1e-4f);

					const FCirrovaControlGraphDocument SameDoc =
						MakeT150CounterMigrationDoc(3.0f, 1.0f);
					FCirrovaControlGraph SameGraph;
					if (CompileT150Doc(SameDoc, SameGraph, Error, TEXT("T150 Counter same")))
					{
						SameGraph.MigrateStateFrom(OldGraph);
						SameGraph.Evaluate(Dt, Off);
						bCounterOk &= CheckT150Output(
							TEXT("T150 Counter same config preserves count"),
							SameGraph, 4, 2.0f, 1e-4f);
					}
					else { bCounterOk = false; }

					const FCirrovaControlGraphDocument ResetDoc =
						MakeT150CounterMigrationDoc(5.0f, 3.0f);
					FCirrovaControlGraph ResetGraph;
					if (CompileT150Doc(ResetDoc, ResetGraph, Error, TEXT("T150 Counter changed")))
					{
						ResetGraph.MigrateStateFrom(OldGraph);
						ResetGraph.Evaluate(Dt, Off);
						bCounterOk &= CheckT150Output(
							TEXT("T150 Counter changed Max/Initial resets to new Initial"),
							ResetGraph, 4, 3.0f, 1e-4f);
					}
					else { bCounterOk = false; }
				}
				else { bCounterOk = false; }
			}

			AddMetric(TEXT("t150_controlgraph_pure_filter_ok"), bFilterOk ? 1.0 : 0.0);
			AddMetric(TEXT("t150_controlgraph_pure_counter_ok"), bCounterOk ? 1.0 : 0.0);
		}

		bool RecordFallbackMapping(
			const UCirrovaVehicleComponent& Component,
			const FString& Tag,
			bool& bOutOk)
		{
			static const int32 ExpectedIds[4] = {0, 1, 202, 203};
			bOutOk = true;
			for (int32 Index = 0; Index < 4; ++Index)
			{
				const int32 Actual = Component.GetWheelStableId(Index);
				const bool bMatch = Actual == ExpectedIds[Index];
				bOutOk &= bMatch;
				AddCheck(bMatch, FString::Printf(
					TEXT("%s wheel %d stable id expected %d, got %d"),
					*Tag, Index, ExpectedIds[Index], Actual));
				const int32 Reverse = Component.FindWheelIndexByStableId(ExpectedIds[Index]);
				const bool bReverseOk = Reverse == Index;
				bOutOk &= bReverseOk;
				AddCheck(bReverseOk, FString::Printf(
					TEXT("%s reverse lookup for %d expected index %d, got %d"),
					*Tag, ExpectedIds[Index], Index, Reverse));
			}
			const bool bMissingOk = Component.FindWheelIndexByStableId(999) == INDEX_NONE;
			bOutOk &= bMissingOk;
			AddCheck(bMissingOk, Tag + TEXT(" unknown stable id 999 resolved to a wheel index"));
			return bOutOk;
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			UWorld* World = Harness.GetWorld();
			const FString MapName = World ? World->GetMapName() : FString(TEXT("unknown"));
			const FString PlatformName = FString(FPlatformProperties::IniPlatformName());
			const EBuildConfiguration BuildConfiguration = FApp::GetBuildConfiguration();
			const bool bPredictionEnabled = FCirrovaPhysicsAdapter::IsNetworkPhysicsPredictionEnabled();

			AddMetric(TEXT("t150_map_name_length"), MapName.Len());
			AddMetric(TEXT("t150_map_is_example_level"),
				MapName.Contains(TEXT("CirrovaExampleLevel")) ? 1.0 : 0.0);
			AddMetric(TEXT("t150_platform_name_length"), PlatformName.Len());
			AddMetric(TEXT("t150_platform_windows"),
				PlatformName.Contains(TEXT("Windows")) ? 1.0 : 0.0);
			AddMetric(TEXT("t150_build_configuration"),
				static_cast<double>(static_cast<int32>(BuildConfiguration)));
			AddMetric(TEXT("t150_build_development"),
				BuildConfiguration == EBuildConfiguration::Development ? 1.0 : 0.0);
			AddMetric(TEXT("t150_prediction_engine_enabled"), bPredictionEnabled ? 1.0 : 0.0);

			RunPureControlGraphChecks();

			BaselineRegistered = Harness.GetRegisteredVehicleCount();
			AddMetric(TEXT("t150_baseline_registered_vehicles"), BaselineRegistered);

			GroundTransform = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(GroundTransform);

			// 0: 旧路径车辆（不设置 VehicleDefinition）。
			FCirrovaTestVehicleSetup LifecycleSetup = MakeT150DefaultSetup();
			ACirrovaTestVehicle* LifecycleVehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(GroundTransform, 0.02f), LifecycleSetup);
			if (!IsValid(LifecycleVehicle))
			{
				Fail(TEXT("T150 lifecycle vehicle spawn failed"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("t150_lifecycle"));
			LifecycleVehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);

			// 1: 混合 StableId 配置车辆（两轮 -1 回退索引 + 两个显式值）。
			FCirrovaTestVehicleSetup FallbackSetup = MakeT150DefaultSetup();
			FallbackSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (int32 Index = 0; Index < Vehicle.WheelConfigs.Num() && Index < 4; ++Index)
				{
					if (Index < 2) { Vehicle.WheelConfigs[Index].StableId = -1; }
					else if (Index == 2) { Vehicle.WheelConfigs[Index].StableId = 202; }
					else { Vehicle.WheelConfigs[Index].StableId = 203; }
				}
			};
			ACirrovaTestVehicle* FallbackVehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(GroundTransform, 0.02f, 0.0f, 4.0f), FallbackSetup);
			if (!IsValid(FallbackVehicle))
			{
				Fail(TEXT("T150 fallback vehicle spawn failed"));
				return;
			}
			Harness.SetVehicleLabel(1, TEXT("t150_fallback"));
			FallbackVehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);

			// 2: 控制图组件集成车辆。
			FCirrovaTestVehicleSetup ControlSetup = MakeT150DefaultSetup();
			ACirrovaTestVehicle* ControlVehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(GroundTransform, 0.02f, 0.0f, 8.0f), ControlSetup);
			if (!IsValid(ControlVehicle))
			{
				Fail(TEXT("T150 control graph vehicle spawn failed"));
				return;
			}
			Harness.SetVehicleLabel(2, TEXT("t150_controlgraph"));
			ControlVehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);

			// 3: 螺旋桨执行器复用车辆（悬空、无重力）。
			FCirrovaTestVehicleSetup PropellerSetup = MakeT150DefaultSetup();
			const FTransform PropellerPose(Harness.GetTestOrigin() + FVector(0.0f, 0.0f, 5000.0f));
			ACirrovaTestVehicle* PropellerVehicle = Harness.SpawnVehicle(PropellerPose, PropellerSetup);
			if (!IsValid(PropellerVehicle) || !PropellerVehicle->GetChassis()
				|| !PropellerVehicle->GetVehicleComponent())
			{
				Fail(TEXT("T150 propeller vehicle spawn failed"));
				return;
			}
			Harness.SetVehicleLabel(3, TEXT("t150_propeller"));
			PropellerVehicle->GetChassis()->SetEnableGravity(false);
			PropellerVehicle->ZeroMotion();
			PropellerVehicle->KeepAwake();
			PropellerVehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);

			Phase = EPhase::Warmup;
			PhaseStart = Harness.GetTime();
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Phase == EPhase::Done) { return; }
			const double Now = Harness.GetTime();

			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				const int32 Registered = Harness.GetRegisteredVehicleCount();
				const bool bCountOk = Registered >= BaselineRegistered + 4;
				bool bAllReady = bCountOk;
				FString NotReady;
				for (int32 Index = 0; Index < 4; ++Index)
				{
					ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index);
					UCirrovaVehicleComponent* Component =
						IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;
					const int64 Revision = Component ? Component->GetAppliedModuleRevision() : 0;
					if (!Component || Revision <= 0)
					{
						bAllReady = false;
						NotReady += FString::Printf(
							TEXT(" [%d]=%lld"), Index, static_cast<long long>(Revision));
					}
				}
				if (!bAllReady)
				{
					if (Now - PhaseStart > 4.0)
					{
						Fail(FString::Printf(
							TEXT("T150 warmup timeout: registered=%d baseline=%d ready=%d%s"),
							Registered, BaselineRegistered, bAllReady ? 1 : 0, *NotReady));
					}
					return;
				}

				ACirrovaTestVehicle* LifecycleVehicle = Harness.GetVehicle(0);
				UCirrovaVehicleComponent* LifecycleComponent =
					LifecycleVehicle ? LifecycleVehicle->GetVehicleComponent() : nullptr;
				if (!LifecycleComponent)
				{
					Fail(TEXT("T150 lost lifecycle component after warmup"));
					return;
				}

				// 旧车生命周期：无定义资产、旧路径、默认轮映射与遥测。
				const bool bLegacyDefinition = !LifecycleComponent->HasActiveVehicleDefinition()
					&& LifecycleComponent->GetActiveVehicleDefinition() == nullptr;
				AddCheck(bLegacyDefinition, TEXT("T150 lifecycle vehicle unexpectedly active in definition mode"));
				const bool bLegacyWheelCount = LifecycleComponent->WheelConfigs.Num() == 4;
				AddCheck(bLegacyWheelCount, FString::Printf(
					TEXT("T150 lifecycle default wheel config count expected 4, got %d"),
					LifecycleComponent->WheelConfigs.Num()));
				bool bLegacyIdsOk = true;
				for (int32 Index = 0; Index < 4; ++Index)
				{
					const int32 Actual = LifecycleComponent->GetWheelStableId(Index);
					const bool bMatch = Actual == Index;
					bLegacyIdsOk &= bMatch;
					AddCheck(bMatch, FString::Printf(
						TEXT("T150 lifecycle default stable id[%d] expected %d, got %d"),
						Index, Index, Actual));
				}
				const bool bLegacyStates = LifecycleComponent->GetWheelStates().Num() == 4
					&& WheelsFinite(*LifecycleComponent);
				AddCheck(bLegacyStates, FString::Printf(
					TEXT("T150 lifecycle wheel states invalid: count=%d finite=%d"),
					LifecycleComponent->GetWheelStates().Num(),
					WheelsFinite(*LifecycleComponent) ? 1 : 0));
				const FCirrovaTestVehicleSample* LifecycleLatest = Harness.GetLatest(0);
				const bool bLegacySample = LifecycleLatest && LifecycleLatest->IsFinite();
				AddCheck(bLegacySample, TEXT("T150 lifecycle telemetry sample missing or non-finite"));
				AddMetric(TEXT("t150_lifecycle_legacy_ok"),
					(bLegacyDefinition && bLegacyWheelCount && bLegacyIdsOk && bLegacyStates && bLegacySample)
						? 1.0 : 0.0);

				// 禁用/重新启用第 0 轮与拓扑重建。
				const bool bDisabled = LifecycleComponent->SetWheelEnabled(0, false);
				AddCheck(bDisabled, TEXT("T150 SetWheelEnabled(0, false) failed"));
				if (!bDisabled) { Fail(TEXT("")); return; }
				Phase = EPhase::LifecycleDisableWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::LifecycleDisableWait)
			{
				ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
				UCirrovaVehicleComponent* Component =
					IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;
				if (!Component || Component->GetAppliedModuleRevision() <= 0)
				{
					if (Now - PhaseStart > 3.0)
					{
						Fail(TEXT("T150 rebuild after disabling wheel timed out"));
					}
					return;
				}
				AddCheck(!Component->IsWheelEnabled(0), TEXT("T150 wheel 0 still enabled after disable"));
				const int32 WheelCount = Component->GetWheelStates().Num();
				AddCheck(WheelCount == 3, FString::Printf(
					TEXT("T150 disabled wheel active state count expected 3, got %d"), WheelCount));
				AddCheck(WheelsFinite(*Component), TEXT("T150 wheel states non-finite after disabling wheel"));
				AddMetric(TEXT("t150_lifecycle_disabled_wheel_count"), WheelCount);

				const bool bEnabled = Component->SetWheelEnabled(0, true);
				AddCheck(bEnabled, TEXT("T150 SetWheelEnabled(0, true) failed"));
				if (!bEnabled) { Fail(TEXT("")); return; }
				Phase = EPhase::LifecycleEnableWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::LifecycleEnableWait)
			{
				ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
				UCirrovaVehicleComponent* Component =
					IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;
				if (!Component || Component->GetAppliedModuleRevision() <= 0)
				{
					if (Now - PhaseStart > 3.0)
					{
						Fail(TEXT("T150 rebuild after re-enabling wheel timed out"));
					}
					return;
				}
				AddCheck(Component->IsWheelEnabled(0), TEXT("T150 wheel 0 not enabled after re-enable"));
				const int32 WheelCount = Component->GetWheelStates().Num();
				AddCheck(WheelCount == 4, FString::Printf(
					TEXT("T150 re-enabled wheel active state count expected 4, got %d"), WheelCount));
				AddCheck(WheelsFinite(*Component), TEXT("T150 wheel states non-finite after re-enabling wheel"));
				AddMetric(TEXT("t150_lifecycle_enabled_wheel_count"), WheelCount);

				FString RebuildError;
				const bool bRebuild = Component->TryRebuildTopology(RebuildError);
				AddCheck(bRebuild, TEXT("T150 lifecycle TryRebuildTopology failed: ") + RebuildError);
				if (!bRebuild) { Fail(TEXT("")); return; }
				Phase = EPhase::LifecycleRebuildWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::LifecycleRebuildWait)
			{
				ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
				UCirrovaVehicleComponent* Component =
					IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;
				if (!Component || Component->GetAppliedModuleRevision() <= 0)
				{
					if (Now - PhaseStart > 3.0)
					{
						Fail(TEXT("T150 explicit lifecycle topology rebuild timed out"));
					}
					return;
				}
				const bool bStates = Component->GetWheelStates().Num() == 4
					&& WheelsFinite(*Component);
				AddCheck(bStates, TEXT("T150 lifecycle wheel states invalid after explicit rebuild"));
				bool bIdsOk = true;
				for (int32 Index = 0; Index < 4; ++Index)
				{
					const int32 Actual = Component->GetWheelStableId(Index);
					const bool bMatch = Actual == Index;
					bIdsOk &= bMatch;
					AddCheck(bMatch, FString::Printf(
						TEXT("T150 lifecycle rebuilt stable id[%d] expected %d, got %d"),
						Index, Index, Actual));
				}
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
				const bool bTelemetry = Latest && Latest->IsFinite();
				AddCheck(bTelemetry, TEXT("T150 lifecycle telemetry non-finite after explicit rebuild"));
				AddMetric(TEXT("t150_lifecycle_rebuild_ok"), (bStates && bIdsOk && bTelemetry) ? 1.0 : 0.0);

				CountBeforeDestroy = Harness.GetRegisteredVehicleCount();
				OldLifecycleVehicle = Vehicle;
				OldLifecycleComponent = Component;
				Vehicle->Destroy();
				Phase = EPhase::LifecycleDestroyWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::LifecycleDestroyWait)
			{
				const int32 Current = Harness.GetRegisteredVehicleCount();
				const bool bDropped = Current < CountBeforeDestroy;
				const bool bOldComponentInactive = !IsValid(OldLifecycleComponent.Get())
					|| !IsValid(OldLifecycleComponent->GetOwner());
				const bool bOldGone = !IsValid(OldLifecycleVehicle.Get()) && bOldComponentInactive;
				if ((!bDropped || !bOldGone) && Now - PhaseStart <= 3.0) { return; }
				AddCheck(bDropped, FString::Printf(
					TEXT("T150 registered vehicle count did not drop after destroy: before=%d now=%d"),
					CountBeforeDestroy, Current));
				AddCheck(bOldGone, TEXT("T150 old lifecycle vehicle/component still valid after destroy"));
				AddMetric(TEXT("t150_lifecycle_destroy_registered_delta"),
					static_cast<double>(CountBeforeDestroy - Current));
				if (!bDropped || !bOldGone) { Fail(TEXT("")); return; }

				FCirrovaTestVehicleSetup RespawnSetup = MakeT150DefaultSetup();
				RespawnVehicleIndex = Harness.GetVehicleCount();
				ACirrovaTestVehicle* Respawned = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(GroundTransform, 0.02f, 0.0f, 12.0f),
					RespawnSetup);
				if (!IsValid(Respawned) || !Respawned->GetVehicleComponent())
				{
					Fail(TEXT("T150 respawn vehicle creation failed"));
					return;
				}
				Harness.SetVehicleLabel(RespawnVehicleIndex, TEXT("t150_lifecycle_respawn"));
				Respawned->SetInputs(0.0f, 0.0f, 0.0f, 0);
				Phase = EPhase::LifecycleRespawnWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::LifecycleRespawnWait)
			{
				ACirrovaTestVehicle* Respawned = Harness.GetVehicle(RespawnVehicleIndex);
				UCirrovaVehicleComponent* Component =
					IsValid(Respawned) ? Respawned->GetVehicleComponent() : nullptr;
				const bool bRevisionReady = Component && Component->GetAppliedModuleRevision() > 0;
				const bool bCountRestored = Harness.GetRegisteredVehicleCount() >= CountBeforeDestroy;
				if (!bRevisionReady || !bCountRestored)
				{
					if (Now - PhaseStart > 3.0)
					{
						Fail(TEXT("T150 respawned lifecycle vehicle did not become ready"));
					}
					return;
				}
				const bool bNewComponent = !OldLifecycleComponent.IsValid()
					|| Component != OldLifecycleComponent.Get();
				AddCheck(bNewComponent, TEXT("T150 respawned vehicle reused old component object"));
				AddCheck(!Component->HasActiveVehicleDefinition(),
					TEXT("T150 respawned vehicle unexpectedly in definition mode"));
				const bool bStates = Component->GetWheelStates().Num() == 4
					&& WheelsFinite(*Component);
				AddCheck(bStates, FString::Printf(
					TEXT("T150 respawned wheel state count/finite invalid: count=%d finite=%d"),
					Component->GetWheelStates().Num(), WheelsFinite(*Component) ? 1 : 0));
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(RespawnVehicleIndex);
				const bool bSample = Latest && Latest->IsFinite();
				AddCheck(bSample, TEXT("T150 respawned telemetry sample missing or non-finite"));
				AddMetric(TEXT("t150_lifecycle_respawn_ok"),
					(bNewComponent && bStates && bSample) ? 1.0 : 0.0);

				// 进入配置索引回退阶段。
				ACirrovaTestVehicle* FallbackVehicle = Harness.GetVehicle(1);
				UCirrovaVehicleComponent* FallbackComponent =
					IsValid(FallbackVehicle) ? FallbackVehicle->GetVehicleComponent() : nullptr;
				if (!FallbackComponent)
				{
					Fail(TEXT("T150 lost fallback vehicle component"));
					return;
				}
				int32 NegativeConfigCount = 0;
				for (const FCirrovaWheelConfig& Config : FallbackComponent->WheelConfigs)
				{
					if (Config.StableId < 0) { ++NegativeConfigCount; }
				}
				AddCheck(NegativeConfigCount == 2, FString::Printf(
					TEXT("T150 fallback wheel config expected 2 index-fallback entries, got %d"),
					NegativeConfigCount));
				AddMetric(TEXT("t150_fallback_config_count"), NegativeConfigCount);

				bool bResolvedOk = true;
				RecordFallbackMapping(*FallbackComponent, TEXT("T150 fallback"), bResolvedOk);
				const bool bFallbackStates = FallbackComponent->GetWheelStates().Num() == 4
					&& WheelsFinite(*FallbackComponent);
				AddCheck(bFallbackStates, FString::Printf(
					TEXT("T150 fallback wheel states invalid: count=%d finite=%d"),
					FallbackComponent->GetWheelStates().Num(),
					WheelsFinite(*FallbackComponent) ? 1 : 0));
				AddCheck(!FallbackComponent->HasActiveVehicleDefinition(),
					TEXT("T150 fallback vehicle unexpectedly in definition mode"));
				const FCirrovaTestVehicleSample* FallbackLatest = Harness.GetLatest(1);
				const bool bFallbackSample = FallbackLatest && FallbackLatest->IsFinite();
				AddCheck(bFallbackSample, TEXT("T150 fallback telemetry sample missing or non-finite"));
				bFallbackMappingOk = bResolvedOk && bFallbackStates && bFallbackSample;
				AddMetric(TEXT("t150_fallback_resolved_ok"), bFallbackMappingOk ? 1.0 : 0.0);

				FString RebuildError;
				const bool bRebuild = FallbackComponent->TryRebuildTopology(RebuildError);
				AddCheck(bRebuild, TEXT("T150 fallback TryRebuildTopology failed: ") + RebuildError);
				if (!bRebuild) { Fail(TEXT("")); return; }
				Phase = EPhase::FallbackRebuildWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::FallbackRebuildWait)
			{
				ACirrovaTestVehicle* FallbackVehicle = Harness.GetVehicle(1);
				UCirrovaVehicleComponent* FallbackComponent =
					IsValid(FallbackVehicle) ? FallbackVehicle->GetVehicleComponent() : nullptr;
				if (!FallbackComponent || FallbackComponent->GetAppliedModuleRevision() <= 0)
				{
					if (Now - PhaseStart > 3.0)
					{
						Fail(TEXT("T150 fallback topology rebuild timed out"));
					}
					return;
				}
				bool bRebuildMappingOk = true;
				RecordFallbackMapping(*FallbackComponent, TEXT("T150 fallback rebuild"), bRebuildMappingOk);
				const bool bStates = FallbackComponent->GetWheelStates().Num() == 4
					&& WheelsFinite(*FallbackComponent);
				AddCheck(bStates, TEXT("T150 fallback wheel states invalid after rebuild"));
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(1);
				const bool bSample = Latest && Latest->IsFinite();
				AddCheck(bSample, TEXT("T150 fallback telemetry non-finite after rebuild"));
				const bool bRebuildOk = bRebuildMappingOk && bStates && bSample;
				AddMetric(TEXT("t150_fallback_rebuild_ok"), bRebuildOk ? 1.0 : 0.0);

				// 进入控制图组件集成阶段。
				ACirrovaTestVehicle* ControlVehicle = Harness.GetVehicle(2);
				UCirrovaVehicleComponent* ControlComponent =
					IsValid(ControlVehicle) ? ControlVehicle->GetVehicleComponent() : nullptr;
				if (!ControlComponent)
				{
					Fail(TEXT("T150 lost control graph vehicle component"));
					return;
				}
				const bool bSensorSet = ControlComponent->SetControlSensor(ComponentSensorName(), 0.0f);
				AddCheck(bSensorSet, TEXT("T150 SetControlSensor(initial 0) failed: ")
					+ ControlComponent->GetLastControlGraphError());
				if (!bSensorSet) { Fail(TEXT("")); return; }

				const FCirrovaControlGraphDocument InitialDoc =
					MakeT150ComponentCounterDoc(3.0f, 1.0f);
				FString ValidateError;
				const bool bDocValid = InitialDoc.Validate(ValidateError);
				AddCheck(bDocValid, TEXT("T150 component control graph document invalid: ") + ValidateError);
				if (!bDocValid) { Fail(TEXT("")); return; }
				FString GraphError;
				const bool bGraphAccepted = ControlComponent->TrySetControlGraph(InitialDoc, GraphError);
				AddCheck(bGraphAccepted, TEXT("T150 initial control graph rejected: ")
					+ (GraphError.IsEmpty() ? ControlComponent->GetLastControlGraphError() : GraphError));
				if (!bGraphAccepted) { Fail(TEXT("")); return; }
				AddCheck(ControlComponent->HasControlGraph(),
					TEXT("T150 accepted control graph is not present"));
				Phase = EPhase::ControlGraphInitWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ControlGraphInitWait)
			{
				ACirrovaTestVehicle* ControlVehicle = Harness.GetVehicle(2);
				UCirrovaVehicleComponent* Component =
					IsValid(ControlVehicle) ? ControlVehicle->GetVehicleComponent() : nullptr;
				if (!Component)
				{
					Fail(TEXT("T150 lost control graph vehicle component"));
					return;
				}
				float Value = 0.0f;
				const bool bGot = Component->GetControlOutput(T150CtrlOutputId, Value);
				if (!bGot || !FMath::IsFinite(Value) || FMath::Abs(Value - 1.0f) > 1e-3f)
				{
					if (Now - PhaseStart > 2.0)
					{
						Fail(FString::Printf(
							TEXT("T150 control graph initial output expected 1, got %d %.5f error=%s"),
							bGot ? 1 : 0, Value, *Component->GetLastControlGraphError()));
					}
					return;
				}
				AddCheck(true, TEXT("T150 control graph initial output 1"));
				AddMetric(TEXT("t150_controlgraph_initial_output"), Value);

				const bool bSensorHigh = Component->SetControlSensor(ComponentSensorName(), 1.0f);
				AddCheck(bSensorHigh, TEXT("T150 SetControlSensor(rise) failed: ")
					+ Component->GetLastControlGraphError());
				if (!bSensorHigh) { Fail(TEXT("")); return; }
				Phase = EPhase::ControlGraphRiseWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ControlGraphRiseWait)
			{
				ACirrovaTestVehicle* ControlVehicle = Harness.GetVehicle(2);
				UCirrovaVehicleComponent* Component =
					IsValid(ControlVehicle) ? ControlVehicle->GetVehicleComponent() : nullptr;
				if (!Component)
				{
					Fail(TEXT("T150 lost control graph vehicle component"));
					return;
				}
				float Value = 0.0f;
				const bool bGot = Component->GetControlOutput(T150CtrlOutputId, Value);
				if (!bGot || !FMath::IsFinite(Value) || FMath::Abs(Value - 2.0f) > 1e-3f)
				{
					if (Now - PhaseStart > 2.0)
					{
						Fail(FString::Printf(
							TEXT("T150 control graph rising edge output expected 2, got %d %.5f error=%s"),
							bGot ? 1 : 0, Value, *Component->GetLastControlGraphError()));
					}
					return;
				}
				AddCheck(true, TEXT("T150 control graph counter reached 2"));
				AddMetric(TEXT("t150_controlgraph_rising_output"), Value);

				const FCirrovaControlGraphDocument SameDoc =
					MakeT150ComponentCounterDoc(3.0f, 1.0f);
				FString ValidateError;
				const bool bDocValid = SameDoc.Validate(ValidateError);
				AddCheck(bDocValid, TEXT("T150 same-config control graph invalid: ") + ValidateError);
				if (!bDocValid) { Fail(TEXT("")); return; }
				FString GraphError;
				const bool bAccepted = Component->TrySetControlGraph(SameDoc, GraphError);
				AddCheck(bAccepted, TEXT("T150 same-config hot replace rejected: ")
					+ (GraphError.IsEmpty() ? Component->GetLastControlGraphError() : GraphError));
				if (!bAccepted) { Fail(TEXT("")); return; }
				float AfterSwap = 0.0f;
				const bool bGotAfter = Component->GetControlOutput(T150CtrlOutputId, AfterSwap);
				const bool bPreserved = bGotAfter && FMath::IsFinite(AfterSwap)
					&& FMath::Abs(AfterSwap - 2.0f) <= 1e-3f;
				AddCheck(bPreserved, FString::Printf(
					TEXT("T150 same-config migration did not preserve output: got %d %.5f"),
					bGotAfter ? 1 : 0, AfterSwap));
				ControlGraphPreservedValue = AfterSwap;
				Phase = EPhase::ControlGraphSameWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ControlGraphSameWait)
			{
				if (Now - PhaseStart < 0.15) { return; }
				ACirrovaTestVehicle* ControlVehicle = Harness.GetVehicle(2);
				UCirrovaVehicleComponent* Component =
					IsValid(ControlVehicle) ? ControlVehicle->GetVehicleComponent() : nullptr;
				if (!Component)
				{
					Fail(TEXT("T150 lost control graph vehicle component"));
					return;
				}
				float Value = 0.0f;
				const bool bGot = Component->GetControlOutput(T150CtrlOutputId, Value);
				const bool bPreserved = bGot && FMath::IsFinite(Value)
					&& FMath::Abs(Value - ControlGraphPreservedValue) <= 1e-3f
					&& FMath::Abs(Value - 2.0f) <= 1e-3f;
				AddCheck(bPreserved, FString::Printf(
					TEXT("T150 same-config control graph output drifted: expected 2, got %d %.5f"),
					bGot ? 1 : 0, Value));
				AddMetric(TEXT("t150_controlgraph_same_swap_preserved"), bPreserved ? 1.0 : 0.0);

				const bool bSensorLow = Component->SetControlSensor(ComponentSensorName(), 0.0f);
				AddCheck(bSensorLow, TEXT("T150 SetControlSensor(low) failed: ")
					+ Component->GetLastControlGraphError());
				if (!bSensorLow) { Fail(TEXT("")); return; }
				Phase = EPhase::ControlGraphLowWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ControlGraphLowWait)
			{
				if (Now - PhaseStart < 0.10) { return; }
				ACirrovaTestVehicle* ControlVehicle = Harness.GetVehicle(2);
				UCirrovaVehicleComponent* Component =
					IsValid(ControlVehicle) ? ControlVehicle->GetVehicleComponent() : nullptr;
				if (!Component)
				{
					Fail(TEXT("T150 lost control graph vehicle component"));
					return;
				}
				const FCirrovaControlGraphDocument ResetDoc =
					MakeT150ComponentCounterDoc(5.0f, 4.0f);
				FString ValidateError;
				const bool bDocValid = ResetDoc.Validate(ValidateError);
				AddCheck(bDocValid, TEXT("T150 changed-config control graph invalid: ") + ValidateError);
				if (!bDocValid) { Fail(TEXT("")); return; }
				FString GraphError;
				const bool bAccepted = Component->TrySetControlGraph(ResetDoc, GraphError);
				AddCheck(bAccepted, TEXT("T150 changed-config hot replace rejected: ")
					+ (GraphError.IsEmpty() ? Component->GetLastControlGraphError() : GraphError));
				if (!bAccepted) { Fail(TEXT("")); return; }
				Phase = EPhase::ControlGraphResetWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ControlGraphResetWait)
			{
				ACirrovaTestVehicle* ControlVehicle = Harness.GetVehicle(2);
				UCirrovaVehicleComponent* Component =
					IsValid(ControlVehicle) ? ControlVehicle->GetVehicleComponent() : nullptr;
				if (!Component)
				{
					Fail(TEXT("T150 lost control graph vehicle component"));
					return;
				}
				float Value = 0.0f;
				const bool bGot = Component->GetControlOutput(T150CtrlOutputId, Value);
				if (!bGot || !FMath::IsFinite(Value) || FMath::Abs(Value - 4.0f) > 1e-3f)
				{
					if (Now - PhaseStart > 2.0)
					{
						Fail(FString::Printf(
							TEXT("T150 changed-config control graph expected reset to 4, got %d %.5f error=%s"),
							bGot ? 1 : 0, Value, *Component->GetLastControlGraphError()));
					}
					return;
				}
				AddCheck(true, TEXT("T150 changed-config control graph reset to new Initial"));
				AddMetric(TEXT("t150_controlgraph_reset_output"), Value);
				AddMetric(TEXT("t150_controlgraph_ok"), 1.0);

				// 进入执行器复用阶段。
				ACirrovaTestVehicle* PropellerVehicle = Harness.GetVehicle(3);
				UCirrovaVehicleComponent* PropellerComponent =
					IsValid(PropellerVehicle) ? PropellerVehicle->GetVehicleComponent() : nullptr;
				if (!PropellerComponent)
				{
					Fail(TEXT("T150 lost propeller vehicle component"));
					return;
				}
				const FCirrovaModuleGraphDocument Doc = MakeT150PropellerDocument(T150EdgeStableId);
				FString ModuleValidateError;
				const bool bModuleDocValid = Doc.Validate(ModuleValidateError);
				AddCheck(bModuleDocValid,
					TEXT("T150 propeller module document invalid: ") + ModuleValidateError);
				if (!bModuleDocValid) { Fail(TEXT("")); return; }
				ExpectedRevision = PropellerComponent->GetAppliedModuleRevision() + 1;
				FString ModuleError;
				const bool bModuleAccepted = PropellerComponent->TrySetModuleGraph(Doc, ModuleError);
				AddCheck(bModuleAccepted, TEXT("T150 propeller module graph rejected: ") + ModuleError);
				if (!bModuleAccepted) { Fail(TEXT("")); return; }
				PropellerVehicle->SetInputs(1.0f, 0.0f, 0.0f, 1);
				PropellerVehicle->KeepAwake();
				Phase = EPhase::ExecutorAcceptWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ExecutorAcceptWait)
			{
				ACirrovaTestVehicle* PropellerVehicle = Harness.GetVehicle(3);
				UCirrovaVehicleComponent* Component =
					IsValid(PropellerVehicle) ? PropellerVehicle->GetVehicleComponent() : nullptr;
				if (!Component)
				{
					Fail(TEXT("T150 lost propeller vehicle component"));
					return;
				}
				float Angle = 0.0f;
				const bool bRevision = Component->GetAppliedModuleRevision() >= ExpectedRevision;
				const bool bAngle = TryReadPropellerAngle(*Component, Angle);
				if (!bRevision || !bAngle)
				{
					if (Now - PhaseStart > 3.0)
					{
						Fail(FString::Printf(
							TEXT("T150 propeller initial revision/angle timeout: revision=%lld expected=%lld angleOk=%d"),
							static_cast<long long>(Component->GetAppliedModuleRevision()),
							static_cast<long long>(ExpectedRevision),
							bAngle ? 1 : 0));
					}
					return;
				}
				ExecutorInitialAngle = Angle;
				Phase = EPhase::ExecutorSpinWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ExecutorSpinWait)
			{
				ACirrovaTestVehicle* PropellerVehicle = Harness.GetVehicle(3);
				UCirrovaVehicleComponent* Component =
					IsValid(PropellerVehicle) ? PropellerVehicle->GetVehicleComponent() : nullptr;
				if (!Component)
				{
					Fail(TEXT("T150 lost propeller vehicle component"));
					return;
				}
				float Angle = 0.0f;
				const bool bAngle = TryReadPropellerAngle(*Component, Angle);
				const bool bGrew = bAngle && FMath::Abs(Angle - ExecutorInitialAngle) > 0.05f;
				if (!bGrew)
				{
					if (Now - PhaseStart > 2.5)
					{
						Fail(FString::Printf(
							TEXT("T150 propeller cumulative angle did not grow before reuse: initial=%.5f angle=%d %.5f"),
							ExecutorInitialAngle, bAngle ? 1 : 0, Angle));
					}
					return;
				}

				ExecutorBaselineAngle = Angle;
				AddMetric(TEXT("t150_executor_reuse_baseline_angle"), ExecutorBaselineAngle);

				// 同 AssemblyId、同 Propeller StableId/参数，但新 Edge StableId 的修订。
				const FCirrovaModuleGraphDocument ReuseDoc =
					MakeT150PropellerDocument(T150ReuseEdgeStableId);
				FString ReuseValidateError;
				const bool bReuseDocValid = ReuseDoc.Validate(ReuseValidateError);
				AddCheck(bReuseDocValid,
					TEXT("T150 propeller reuse document invalid: ") + ReuseValidateError);
				if (!bReuseDocValid) { Fail(TEXT("")); return; }
				ExpectedRevision = Component->GetAppliedModuleRevision() + 1;
				ExecutorReuseRevision = ExpectedRevision;
				FString ReuseError;
				const bool bReuseAccepted = Component->TrySetModuleGraph(ReuseDoc, ReuseError);
				AddCheck(bReuseAccepted, TEXT("T150 propeller reuse module graph rejected: ") + ReuseError);
				if (!bReuseAccepted) { Fail(TEXT("")); return; }
				Phase = EPhase::ExecutorReuseWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ExecutorReuseWait)
			{
				ACirrovaTestVehicle* PropellerVehicle = Harness.GetVehicle(3);
				UCirrovaVehicleComponent* Component =
					IsValid(PropellerVehicle) ? PropellerVehicle->GetVehicleComponent() : nullptr;
				if (!Component)
				{
					Fail(TEXT("T150 lost propeller vehicle component"));
					return;
				}
				float Angle = 0.0f;
				const bool bRevision = Component->GetAppliedModuleRevision() >= ExpectedRevision;
				const bool bAngle = TryReadPropellerAngle(*Component, Angle);
				if (!bRevision || !bAngle)
				{
					if (Now - PhaseStart > 3.0)
					{
						Fail(FString::Printf(
							TEXT("T150 propeller reuse revision/angle timeout: revision=%lld expected=%lld angleOk=%d"),
							static_cast<long long>(Component->GetAppliedModuleRevision()),
							static_cast<long long>(ExpectedRevision),
							bAngle ? 1 : 0));
					}
					return;
				}
				Phase = EPhase::ExecutorWaitContinue;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ExecutorWaitContinue)
			{
				ACirrovaTestVehicle* PropellerVehicle = Harness.GetVehicle(3);
				UCirrovaVehicleComponent* Component =
					IsValid(PropellerVehicle) ? PropellerVehicle->GetVehicleComponent() : nullptr;
				if (!Component)
				{
					Fail(TEXT("T150 lost propeller vehicle component"));
					return;
				}
				if (Now - PhaseStart < 0.05) { return; }
				float Angle = 0.0f;
				const bool bAngle = TryReadPropellerAngle(*Component, Angle);
				const bool bSameSign = bAngle
					&& FMath::Sign(Angle) == FMath::Sign(ExecutorBaselineAngle);
				const bool bNotReset = bAngle
					&& FMath::Abs(Angle) >= FMath::Abs(ExecutorBaselineAngle) - 1e-3f;
				const bool bContinuedGrowth = bAngle
					&& FMath::Abs(Angle) >= FMath::Abs(ExecutorBaselineAngle) + 0.02f;
				if (!(bSameSign && bNotReset && bContinuedGrowth))
				{
					if (Now - PhaseStart > 2.5)
					{
						AddCheck(false, FString::Printf(
							TEXT("T150 executor reuse did not continue angle: baseline=%.5f continued=%d %.5f sameSign=%d notReset=%d growing=%d timestamp=%lld"),
							ExecutorBaselineAngle, bAngle ? 1 : 0, Angle,
							bSameSign ? 1 : 0, bNotReset ? 1 : 0, bContinuedGrowth ? 1 : 0,
							static_cast<long long>(Component->GetAppliedModuleRevision())));
						AddMetric(TEXT("t150_executor_reuse_continued_angle"), Angle);
						AddMetric(TEXT("t150_executor_reuse_revision"),
							static_cast<double>(Component->GetAppliedModuleRevision()));
						AddMetric(TEXT("t150_executor_reuse_ok"), 0.0);
						Fail(TEXT(""));
						return;
					}
					return;
				}

				AddCheck(true, TEXT("T150 executor reuse continued cumulative angle"));
				AddMetric(TEXT("t150_executor_reuse_continued_angle"), Angle);
				AddMetric(TEXT("t150_executor_reuse_revision"),
					static_cast<double>(Component->GetAppliedModuleRevision()));
				AddMetric(TEXT("t150_executor_reuse_ok"), 1.0);
				(void)ExecutorReuseRevision;
				Phase = EPhase::Done;
				Complete(TEXT(
					"T150 lifecycle, fallback stable id, executor reuse and control graph migration verified"));
				return;
			}
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateLegacyCoverageScenario(const FString& Name)
{
	if (Name == TEXT("T150")) { return MakeUnique<FT150LegacyCoverageScenario>(); }
	return nullptr;
}
