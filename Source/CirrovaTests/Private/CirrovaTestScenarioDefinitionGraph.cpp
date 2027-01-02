#include "CirrovaTestScenarios.h"

#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaVehicleDefinition.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	constexpr int64 T119SourceId = 119001;
	constexpr int64 T119ThrusterId = 119002;
	const FName T119Channel(TEXT("T119Channel"));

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

	ACirrovaTestDefinitionActorA* SpawnActorA(
		UWorld* World,
		const FTransform& Transform,
		const FCirrovaTestDefinitionActorSetup& Setup)
	{
		if (!World) { return nullptr; }
		ACirrovaTestDefinitionActorA* Actor = World->SpawnActorDeferred<ACirrovaTestDefinitionActorA>(
			ACirrovaTestDefinitionActorA::StaticClass(),
			Transform,
			nullptr,
			nullptr,
			ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
		if (!Actor) { return nullptr; }
		Actor->Configure(Setup);
		Actor->FinishSpawning(Transform);
		return Actor;
	}

	class FT119DefinitionGraphScenario final : public FCirrovaTestScenario
	{
	public:
		FT119DefinitionGraphScenario() : FCirrovaTestScenario(TEXT("T119"), 25.0f) {}

	private:
		struct FActorSlot
		{
			TWeakObjectPtr<ACirrovaTestDefinitionActorA> Actor;
			bool bSpawned = false;
			bool bReady = false;
		};

		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		FActorSlot SlotA;
		FActorSlot SlotB;
		FString SavedJson;
		int32 Phase = 0;
		float PhaseStart = 0.0f;
		FTransform GroundTransform = FTransform::Identity;
		bool bBSpawnAttempted = false;

	public:
		~FT119DefinitionGraphScenario() override
		{
			for (FActorSlot* Slot : { &SlotA, &SlotB })
			{
				if (IsValid(Slot->Actor.Get())) { Slot->Actor->Destroy(); }
			}
		}

		void SetupDefinitionGraph()
		{
			Definition.Reset(CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage(), 16));
			if (!Definition.IsValid() || !Definition->ModuleGraph) { return; }
			UCirrovaModuleGraph* Graph = Definition->ModuleGraph;
			FCirrovaGraphSource& Source = Graph->Sources.AddDefaulted_GetRef();
			Source.StableId = T119SourceId;
			Source.Channel = T119Channel;
			UCirrovaModule* Thruster = CreateModuleInstance(Graph, UThrusterModule::StaticClass());
			if (UThrusterPhysicsStrategy* Strategy = Thruster
				? Cast<UThrusterPhysicsStrategy>(Thruster->GetPhysics()) : nullptr)
			{
				Strategy->ThrustN = 6000.0f;
			}
			FCirrovaGraphModule& Node = Graph->Modules.AddDefaulted_GetRef();
			Node.StableId = T119ThrusterId;
			Node.LocalTransform = FTransform::Identity;
			Node.Module = Thruster;
			FCirrovaGraphEdge& Edge = Graph->Edges.AddDefaulted_GetRef();
			Edge.StableId = 119003;
			Edge.Source.NodeId = T119SourceId;
			Edge.Source.Port = FName(TEXT("Value"));
			Edge.Target.NodeId = T119ThrusterId;
			Edge.Target.Port = FName(TEXT("trigger"));
			FCirrovaInputContractEntry Entry;
			Entry.Name = T119Channel;
			Entry.Type = ECirrovaInputContractValueType::Float;
			Entry.MinValue = 0.0f;
			Entry.MaxValue = 1.0f;
			Entry.DefaultScalar = 0.0f;
			Definition->InputContract.Add(Entry);
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			SetupDefinitionGraph();
			if (!Definition.IsValid() || !Definition->ModuleGraph)
			{
				AddFailure(TEXT("T119 定义创建失败"));
				Complete(TEXT(""));
				return;
			}
			GroundTransform = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(GroundTransform);
			SlotA.Actor = SpawnActorA(
				Harness.GetWorld(),
				Harness.MakeVehicleOnGround(GroundTransform, 0.02f, 0.0f, -12.0f),
				MakeActorSetup(Definition.Get()));
			AddCheck(SlotA.Actor.IsValid(), TEXT("T119 ActorA 创建失败"));
		}

		bool WaitActorReady(FActorSlot& Slot)
		{
			if (!Slot.Actor.IsValid()) { return false; }
			UCirrovaVehicleComponent* Component = Slot.Actor->GetVehicleComponent();
			if (!Component) { return false; }
			if (Component->HasActiveVehicleDefinition() && Component->GetWheelStableId(0) != -1)
			{
				const int64 Revision = Component->GetAppliedModuleRevision();
				if (Revision > 0 || Slot.bSpawned) { return true; }
			}
			return false;
		}

		void TickPhase0(FCirrovaTestHarness& Harness, UCirrovaVehicleComponent& Component)
		{
			(void)Harness;
			if (!Component.HasActiveVehicleDefinition())
			{
				if (PhaseStart > 5.0f)
				{
					Fail(TEXT("T119 ActorA 未进入定义模式"));
					Complete(TEXT(""));
				}
				return;
			}
			FString Error;
			if (!Component.TrySetModuleGraph(Definition->ModuleGraph, Error))
			{
				Fail(TEXT("T119 有效模块图被拒绝：") + Error);
				Complete(TEXT(""));
				return;
			}
			if (!Component.TrySaveModuleGraphJson(SavedJson, Error))
			{
				Fail(TEXT("T119 保存模块图 JSON 失败：") + Error);
				Complete(TEXT(""));
				return;
			}
			AddCheck(SavedJson.Contains(TEXT("\"Version\":4")), TEXT("T119 JSON 版本不是 4"));
			AddCheck(SavedJson.Contains(TEXT("\"T119Channel\""), ESearchCase::CaseSensitive),
				TEXT("T119 JSON 缺少输入源通道"));
			AddCheck(SavedJson.Contains(TEXT("\"ModuleClass\""), ESearchCase::CaseSensitive),
				TEXT("T119 JSON 缺少模块类字段"));
			AddCheck(SavedJson.Contains(TEXT("\"PhysicsProperties\""), ESearchCase::CaseSensitive),
				TEXT("T119 JSON 缺少物理策略属性字段"));
			AddCheck(SavedJson.Contains(TEXT("Thruster"), ESearchCase::CaseSensitive),
				TEXT("T119 JSON 缺少 Thruster 模块类路径"));
			AddCheck(SavedJson.Contains(TEXT("6000"), ESearchCase::CaseSensitive),
				TEXT("T119 JSON 缺少 ThrustN 参数值"));

			if (!Component.TrySetModuleGraphJson(SavedJson, Error))
			{
				Fail(TEXT("T119 JSON 重新提交失败：") + Error);
				Complete(TEXT(""));
				return;
			}
			FString AfterResubmit;
			if (Component.TrySaveModuleGraphJson(AfterResubmit, Error))
			{
				AddCheck(AfterResubmit.Equals(SavedJson, ESearchCase::CaseSensitive),
					TEXT("T119 JSON 重新提交改变了文档"));
			}

			// 修改副本注入非法端口/悬挂目标，原接受文档保持不变。
			const auto ExpectRejected = [&Component, this](UCirrovaModuleGraph* Bad, const TCHAR* Label)
			{
				FString RejectError;
				AddCheck(!Component.TrySetModuleGraph(Bad, RejectError) && !RejectError.IsEmpty(),
					FString::Printf(TEXT("T119 %s 应被拒绝"), Label));
				FString After;
				FString SaveError;
				AddCheck(Component.TrySaveModuleGraphJson(After, SaveError)
					&& After.Equals(SavedJson, ESearchCase::CaseSensitive),
					FString::Printf(TEXT("T119 %s 被拒后接受文档变化"), Label));
			};
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Bad = TStrongObjectPtr<UCirrovaModuleGraph>(
					DuplicateObject<UCirrovaModuleGraph>(Definition->ModuleGraph, GetTransientPackage()));
				for (FCirrovaGraphEdge& Edge : Bad->Edges)
				{
					if (Edge.Target.NodeId == T119ThrusterId) { Edge.Target.Port = FName(TEXT("MissingPort")); }
				}
				ExpectRejected(Bad.Get(), TEXT("bad port"));
			}
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Bad = TStrongObjectPtr<UCirrovaModuleGraph>(
					DuplicateObject<UCirrovaModuleGraph>(Definition->ModuleGraph, GetTransientPackage()));
				for (FCirrovaGraphEdge& Edge : Bad->Edges)
				{
					if (Edge.Target.NodeId == T119ThrusterId) { Edge.Target.NodeId = 999999; }
				}
				ExpectRejected(Bad.Get(), TEXT("dangling target"));
			}
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Bad = TStrongObjectPtr<UCirrovaModuleGraph>(
					DuplicateObject<UCirrovaModuleGraph>(Definition->ModuleGraph, GetTransientPackage()));
				for (FCirrovaGraphModule& Node : Bad->Modules)
				{
					if (Node.StableId == T119ThrusterId) { Node.Module = nullptr; }
				}
				ExpectRejected(Bad.Get(), TEXT("missing module instance"));
			}

			SlotA.bReady = true;
			Phase = 1;
		}

		void TickPhase1(FCirrovaTestHarness& Harness)
		{
			if (!SlotB.Actor.IsValid() && !bBSpawnAttempted)
			{
				bBSpawnAttempted = true;
				SlotB.Actor = SpawnActorA(
					Harness.GetWorld(),
					Harness.MakeVehicleOnGround(GroundTransform, 0.02f, 0.0f, 12.0f),
					MakeActorSetup(Definition.Get()));
				AddCheck(SlotB.Actor.IsValid(), TEXT("T119 ActorB 创建失败"));
				if (!SlotB.Actor.IsValid())
				{
					Complete(TEXT(""));
					return;
				}
			}
			if (!SlotB.Actor.IsValid()) { return; }
			UCirrovaVehicleComponent* ComponentB = SlotB.Actor->GetVehicleComponent();
			if (!ComponentB || !ComponentB->HasActiveVehicleDefinition()) { return; }
			FString Error;
			AddCheck(ComponentB->TryLoadModuleGraphJson(SavedJson, Error),
				TEXT("T119 新实例加载 JSON 失败：") + Error);
			FString ReloadedJson;
			AddCheck(ComponentB->TrySaveModuleGraphJson(ReloadedJson, Error),
				TEXT("T119 新实例保存 JSON 失败：") + Error);
			AddCheck(ReloadedJson.Equals(SavedJson, ESearchCase::CaseSensitive),
				TEXT("T119 JSON 重建后文本变化"));

			// 清除定义后不再可保存模块图。
			UCirrovaVehicleComponent* ComponentA = SlotA.Actor.IsValid()
				? SlotA.Actor->GetVehicleComponent() : nullptr;
			if (ComponentA)
			{
				TArray<FCirrovaDefinitionDiagnostic> ClearDiags;
				AddCheck(ComponentA->TryClearVehicleDefinition(ClearDiags), TEXT("T119 清除定义失败"));
				FString LegacyAfter;
				FString LegacyError;
				AddCheck(!ComponentA->TrySaveModuleGraphJson(LegacyAfter, LegacyError),
					TEXT("T119 清除定义后 TrySaveModuleGraphJson 仍成功"));
			}
			Complete(TEXT("T119 模块图 JSON 版本 4 应用/保存/拒绝回滚/重建/清除通过"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float DeltaTime) override
		{
			if (IsFinished()) { return; }
			PhaseStart += DeltaTime;
			if (Phase == 0)
			{
				if (!SlotA.Actor.IsValid()) { return; }
				UCirrovaVehicleComponent* Component = SlotA.Actor->GetVehicleComponent();
				if (!Component || !Component->HasActiveVehicleDefinition()
					|| Component->GetAppliedModuleRevision() <= 0)
				{
					if (Elapsed > 5.0f) { Fail(TEXT("T119 ActorA 定义未就绪")); }
					return;
				}
				TickPhase0(Harness, *Component);
			}
			else if (Phase == 1)
			{
				TickPhase1(Harness);
			}
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateDefinitionGraphScenario(const FString& Name)
{
	if (Name == TEXT("T119")) { return MakeUnique<FT119DefinitionGraphScenario>(); }
	return nullptr;
}
