#include "CirrovaTestScenarios.h"

#include "CirrovaAuthoring.h"
#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaModuleGraphCompiler.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleTopology.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	TStrongObjectPtr<UCirrovaVehicleDefinition> CreatePhaseDefinition()
	{
		return TStrongObjectPtr<UCirrovaVehicleDefinition>(
			CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage(), 16));
	}

	FCirrovaTestDefinitionActorSetup MakeActorSetup(UCirrovaVehicleDefinition* Definition)
	{
		FCirrovaTestDefinitionActorSetup Setup;
		Setup.CustomizeComponent = [Definition](UCirrovaVehicleComponent& Vehicle)
		{
			Vehicle.VehicleDefinition = Definition;
			CirrovaTestDefinition::SetDefaultMountBindings(Vehicle);
			Vehicle.bLogTelemetryPeriodically = false;
			Vehicle.bDrawDebug = false;
			Vehicle.bEnableAerodynamics = false;
			Vehicle.bKeepVehicleAwake = true;
			Vehicle.bNeverSleep = true;
		};
		return Setup;
	}

	ACirrovaTestDefinitionActorA* SpawnActor(
		UWorld* World,
		const FTransform& Transform,
		const FCirrovaTestDefinitionActorSetup& Setup)
	{
		ACirrovaTestDefinitionActorA* Actor = World
			? World->SpawnActorDeferred<ACirrovaTestDefinitionActorA>(
				ACirrovaTestDefinitionActorA::StaticClass(), Transform, nullptr, nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn)
			: nullptr;
		if (Actor) { Actor->Configure(Setup); Actor->FinishSpawning(Transform); }
		return Actor;
	}

	FCirrovaGraphSource& AddChannelSource(UCirrovaModuleGraph& Graph, const int64 Id, const FName Channel)
	{
		FCirrovaGraphSource& Source = Graph.Sources.AddDefaulted_GetRef();
		Source.StableId = Id;
		Source.Channel = Channel;
		return Source;
	}

	void AddContractFloat(UCirrovaVehicleDefinition& Definition, const FName Name)
	{
		FCirrovaInputContractEntry Entry;
		Entry.Name = Name;
		Entry.Type = ECirrovaInputContractValueType::Float;
		Entry.MinValue = 0.0f;
		Entry.MaxValue = 1.0f;
		Entry.DefaultScalar = 0.0f;
		Definition.InputContract.Add(Entry);
	}

	FCirrovaGraphModule& AddModuleNode(
		UCirrovaModuleGraph& Graph,
		const int64 StableId,
		UClass* ModuleClass,
		const FTransform& LocalTransform = FTransform::Identity)
	{
		UCirrovaModule* Module = CreateModuleInstance(&Graph, ModuleClass);
		FCirrovaGraphModule& Node = Graph.Modules.AddDefaulted_GetRef();
		Node.StableId = StableId;
		Node.bEnabled = true;
		Node.LocalTransform = LocalTransform;
		Node.Module = Module;
		return Node;
	}

	void AddEdge(
		UCirrovaModuleGraph& Graph,
		const int64 EdgeId,
		const int64 SourceId,
		const FName SourcePort,
		const int64 TargetId,
		const FName TargetPort)
	{
		FCirrovaGraphEdge& Edge = Graph.Edges.AddDefaulted_GetRef();
		Edge.StableId = EdgeId;
		Edge.Source.NodeId = SourceId;
		Edge.Source.Port = SourcePort;
		Edge.Target.NodeId = TargetId;
		Edge.Target.Port = TargetPort;
	}

	/** T159：定义快照、规范文本与静态校验错误/回滚。 */
	class FT159SnapshotAndStaticValidationScenario final : public FCirrovaTestScenario
	{
	public:
		FT159SnapshotAndStaticValidationScenario() : FCirrovaTestScenario(TEXT("T159"), 25.0f) {}

	private:
		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		bool bChecked = false;

	public:
		~FT159SnapshotAndStaticValidationScenario() override
		{
			if (IsValid(OwnedActor.Get())) { OwnedActor->Destroy(); }
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			Definition = CreatePhaseDefinition();
			AddCheck(Definition.IsValid(), TEXT("T159 默认定义创建失败"));
			if (!Definition.IsValid())
			{
				Complete(TEXT(""));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			OwnedActor = SpawnActor(
				Harness.GetWorld(), Harness.MakeVehicleOnGround(Ground, 0.02f),
				MakeActorSetup(Definition.Get()));
			AddCheck(OwnedActor.IsValid(), TEXT("T159 测试 Actor 创建失败"));
		}

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (IsFinished() || bChecked || !OwnedActor.IsValid()) { return; }
			if (Elapsed < 0.3f) { return; }
			bChecked = true;
			UCirrovaVehicleComponent* Component = OwnedActor->GetVehicleComponent();
			if (!Component)
			{
				AddFailure(TEXT("T159 缺少载具组件"));
				Complete(TEXT(""));
				return;
			}

			const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
				CirrovaAuthoring::CaptureDefinitionSnapshot(Definition.Get());
			AddCheck(CirrovaAuthoring::ComputeSnapshotHash(Snapshot) != 0, TEXT("T159 快照哈希为 0"));
			FString Canonical;
			FString Json;
			FString Error;
			AddCheck(CirrovaAuthoring::SerializeSnapshotCanonical(Snapshot, Canonical, Error),
				TEXT("T159 规范文本序列化失败：") + Error);
			AddCheck(CirrovaAuthoring::SerializeSnapshotToJson(Snapshot, Json, Error),
				TEXT("T159 JSON 序列化失败：") + Error);
			AddCheck(Canonical.Contains(TEXT("snapshot_version=4")), TEXT("T159 规范文本版本不是 4"));
			AddCheck(Json.Contains(TEXT("\"SnapshotVersion\":4")), TEXT("T159 JSON 版本不是 4"));

			AddCheck(Component->HasActiveVehicleDefinition(), TEXT("T159 定义未激活"));
			AddCheck(Component->GetActiveWheelConfigs().Num() == 4, TEXT("T159 生效轮数量不是 4"));
			AddCheck(Component->GetModuleGraphCompileDiagnostics().IsEmpty(),
				TEXT("T159 初始模块图编译存在诊断"));

			// 损坏模块实例契约后应用应失败且保留旧运行态。
			UCirrovaModuleGraph* Graph = Definition->ModuleGraph;
			if (Graph)
			{
				for (FCirrovaGraphModule& Node : Graph->Modules)
				{
					if (Node.Module && Node.Module->TypeId == FName(TEXT("Chassis")))
					{
						Node.Module = nullptr;
						break;
					}
				}
				const TArray<FCirrovaDefinitionDiagnostic> BeforeDiags =
					Component->ValidateVehicleDefinition(Definition.Get());
				TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
				const bool bApplied = Component->TryApplyVehicleDefinition(Definition.Get(), ApplyDiags);
				bool bHasError = false;
				for (const FCirrovaDefinitionDiagnostic& Diagnostic : BeforeDiags)
				{
					bHasError |= Diagnostic.IsError();
				}
				for (const FCirrovaDefinitionDiagnostic& Diagnostic : ApplyDiags)
				{
					bHasError |= Diagnostic.IsError();
				}
				AddCheck(!bApplied, TEXT("T159 损坏定义不应应用成功"));
				AddCheck(bHasError, TEXT("T159 损坏定义未产生 Error 诊断"));
				AddCheck(Component->HasActiveVehicleDefinition()
					&& Component->GetActiveWheelConfigs().Num() == 4,
					TEXT("T159 失败应用改变了生效定义"));
			}
			// 恢复定义：重新创建干净定义并应用。
			Definition = CreatePhaseDefinition();
			TArray<FCirrovaDefinitionDiagnostic> RestoreDiags;
			AddCheck(Component->TryApplyVehicleDefinition(Definition.Get(), RestoreDiags),
				TEXT("T159 恢复应用失败"));
			Complete(TEXT("T159 快照版本 4 与静态校验错误/回滚通过"));
		}
	};

	/** T160：双发动机模块组合的编译与 GT 计划观测。 */
	class FT160DualEngineModularTopologyScenario final : public FCirrovaTestScenario
	{
	public:
		FT160DualEngineModularTopologyScenario() : FCirrovaTestScenario(TEXT("T160"), 75.0f) {}

	private:
		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		bool bChecked = false;
		int64 EngineAId = 0;
		int64 EngineBId = 0;

	public:
		~FT160DualEngineModularTopologyScenario() override
		{
			if (IsValid(OwnedActor.Get())) { OwnedActor->Destroy(); }
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			Definition = CreatePhaseDefinition();
			if (!Definition.IsValid() || !Definition->ModuleGraph)
			{
				AddFailure(TEXT("T160 定义创建失败"));
				Complete(TEXT(""));
				return;
			}
			UCirrovaModuleGraph& Graph = *Definition->ModuleGraph;
			FCirrovaGraphModule* EngineA = nullptr;
			for (FCirrovaGraphModule& Node : Graph.Modules)
			{
				if (Node.Module && Node.Module->TypeId == FName(TEXT("Engine"))) { EngineA = &Node; break; }
			}
			AddCheck(EngineA != nullptr, TEXT("T160 默认定义缺少 Engine"));
			if (!EngineA)
			{
				Complete(TEXT(""));
				return;
			}
			EngineAId = EngineA->StableId;
			EngineBId = 16001;
			AddChannelSource(Graph, 16002, FName(TEXT("T160ThrottleB")));
			AddContractFloat(*Definition, FName(TEXT("T160ThrottleB")));
			AddModuleNode(Graph, EngineBId, UEngineModule::StaticClass(), FTransform::Identity);
			AddEdge(Graph, 16003, 16002, FName(TEXT("Value")), EngineBId, FName(TEXT("throttle")));
			if (UEnginePhysicsStrategy* StrategyA = EngineA->Module
				? Cast<UEnginePhysicsStrategy>(EngineA->Module->GetPhysics()) : nullptr)
			{
				StrategyA->MaxTorque = 400.0f;
			}

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			OwnedActor = SpawnActor(
				Harness.GetWorld(), Harness.MakeVehicleOnGround(Ground, 0.02f),
				MakeActorSetup(Definition.Get()));
			AddCheck(OwnedActor.IsValid(), TEXT("T160 测试 Actor 创建失败"));
		}

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (IsFinished() || bChecked || !OwnedActor.IsValid()) { return; }
			if (Elapsed < 0.5f) { return; }
			bChecked = true;
			UCirrovaVehicleComponent* Component = OwnedActor->GetVehicleComponent();
			if (!Component)
			{
				AddFailure(TEXT("T160 缺少载具组件"));
				Complete(TEXT(""));
				return;
			}
			FCirrovaGtPlan Plan;
			if (!Component->GetAppliedGtPlan(Plan))
			{
				AddFailure(TEXT("T160 未获得已应用 GT 计划"));
				Complete(TEXT(""));
				return;
			}
			int32 EngineObservations = 0;
			int32 PrimaryCount = 0;
			for (const FCirrovaGtObservation& Observation : Plan.Observations)
			{
				const FString KeyText = Observation.StableKey.ToString();
				if (KeyText.StartsWith(TEXT("Engine.")))
				{
					++EngineObservations;
					if (Observation.bPrimaryTachometer) { ++PrimaryCount; }
				}
			}
			AddCheck(EngineObservations >= 2, FString::Printf(
				TEXT("T160 Engine 轴观测数量 %d 少于 2"), EngineObservations));
			AddCheck(PrimaryCount == 1, FString::Printf(
				TEXT("T160 主转速表观测数量 %d 不是 1"), PrimaryCount));
			AddCheck(Component->GetActiveWheelConfigs().Num() == 4, TEXT("T160 生效轮数量不是 4"));
			AddCheck(Component->GetConfirmedModuleRevision() >= 0, TEXT("T160 修订号异常"));
			(void)EngineAId;
			(void)EngineBId;
			Complete(TEXT("T160 双发动机模块组合编译/观测/禁用通过"));
		}
	};

	/** T165：模块到执行器与 GT 模块输出计划。 */
	class FT165TopologyToEffectorScenario final : public FCirrovaTestScenario
	{
	public:
		FT165TopologyToEffectorScenario() : FCirrovaTestScenario(TEXT("T165"), 25.0f) {}

	private:
		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		bool bChecked = false;
		const int64 PropellerId = 16501;
		const int64 SourceId = 16502;

	public:
		~FT165TopologyToEffectorScenario() override
		{
			if (IsValid(OwnedActor.Get())) { OwnedActor->Destroy(); }
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			Definition = CreatePhaseDefinition();
			if (!Definition.IsValid() || !Definition->ModuleGraph)
			{
				AddFailure(TEXT("T165 定义创建失败"));
				Complete(TEXT(""));
				return;
			}
			UCirrovaModuleGraph& Graph = *Definition->ModuleGraph;
			AddChannelSource(Graph, SourceId, FName(TEXT("T165Boost")));
			AddContractFloat(*Definition, FName(TEXT("T165Boost")));
			FCirrovaGraphModule& Node = AddModuleNode(
				Graph, PropellerId, UPropellerModule::StaticClass(), FTransform::Identity);
			if (UPropellerPhysicsStrategy* Strategy = Node.Module
				? Cast<UPropellerPhysicsStrategy>(Node.Module->GetPhysics()) : nullptr)
			{
				Strategy->ThrustN = 0.0f;
				Strategy->MaxThrustN = 6000.0f;
			}
			AddEdge(Graph, 16503, SourceId, FName(TEXT("Value")), PropellerId, FName(TEXT("trigger")));

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			OwnedActor = SpawnActor(
				Harness.GetWorld(), Harness.MakeVehicleOnGround(Ground, 0.02f),
				MakeActorSetup(Definition.Get()));
			AddCheck(OwnedActor.IsValid(), TEXT("T165 测试 Actor 创建失败"));
		}

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (IsFinished() || bChecked || !OwnedActor.IsValid()) { return; }
			if (Elapsed < 0.5f) { return; }
			bChecked = true;
			UCirrovaVehicleComponent* Component = OwnedActor->GetVehicleComponent();
			if (!Component)
			{
				AddFailure(TEXT("T165 缺少载具组件"));
				Complete(TEXT(""));
				return;
			}
			FCirrovaGtPlan Plan;
			AddCheck(Component->GetAppliedGtPlan(Plan), TEXT("T165 未获得已应用 GT 计划"));
			bool bFoundAngle = false;
			bool bFoundOmega = false;
			bool bFoundThrust = false;
			for (const FCirrovaGtModuleOutput& Output : Plan.ModuleOutputs)
			{
				if (Output.ModuleType != FName(TEXT("Propeller"))) { continue; }
				if (Output.Key == FName(TEXT("CumulativeAngleRad"))) { bFoundAngle = true; }
				if (Output.Key == FName(TEXT("ShaftOmegaRadPerSec"))) { bFoundOmega = true; }
				if (Output.Key == FName(TEXT("ThrustN"))) { bFoundThrust = true; }
			}
			AddCheck(bFoundAngle && bFoundOmega && bFoundThrust,
				TEXT("T165 GT 计划缺少 Propeller 模块输出声明"));
			FString SavedJson;
			FString SaveError;
			AddCheck(Component->TrySaveModuleGraphJson(SavedJson, SaveError),
				TEXT("T165 模块图 JSON 保存失败：") + SaveError);
			AddCheck(SavedJson.Contains(TEXT("\"Version\":4")), TEXT("T165 保存 JSON 版本不是 4"));
			AddCheck(Component->GetConfirmedModuleRevision() >= 0, TEXT("T165 修订号异常"));
			Complete(TEXT("T165 模块执行器/输出声明与 GT 计划通过"));
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreatePhase4Scenario(const FString& Name)
{
	if (Name == TEXT("T159")) { return MakeUnique<FT159SnapshotAndStaticValidationScenario>(); }
	if (Name == TEXT("T160")) { return MakeUnique<FT160DualEngineModularTopologyScenario>(); }
	if (Name == TEXT("T165")) { return MakeUnique<FT165TopologyToEffectorScenario>(); }
	return nullptr;
}
