#include "CirrovaTestScenarios.h"

#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	constexpr int64 T162ModuleId = 1620;
	constexpr int64 T162SourceId = 1621;

	FCirrovaTestDefinitionActorSetup MakeSetup(UCirrovaVehicleDefinition* Definition)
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
		ACirrovaTestDefinitionActorA* Actor = World
			? World->SpawnActorDeferred<ACirrovaTestDefinitionActorA>(
				ACirrovaTestDefinitionActorA::StaticClass(), Transform, nullptr, nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn)
			: nullptr;
		if (Actor) { Actor->Configure(Setup); Actor->FinishSpawning(Transform); }
		return Actor;
	}

	void AddSourceAndContract(UCirrovaVehicleDefinition& Definition, const int64 SourceId, const FName Channel)
	{
		FCirrovaGraphSource& Source = Definition.ModuleGraph->Sources.AddDefaulted_GetRef();
		Source.StableId = SourceId;
		Source.Channel = Channel;
		FCirrovaInputContractEntry Entry;
		Entry.Name = Channel;
		Entry.Type = ECirrovaInputContractValueType::Float;
		Entry.MinValue = 0.0f;
		Entry.MaxValue = 1.0f;
		Entry.DefaultScalar = 0.0f;
		Definition.InputContract.Add(Entry);
	}

	/** T162：运行期模块图编辑、确认修订与拒绝回滚。 */
	class FT162RuntimeModuleRefreshScenario final : public FCirrovaTestScenario
	{
	public:
		FT162RuntimeModuleRefreshScenario() : FCirrovaTestScenario(TEXT("T162"), 45.0f) {}

	private:
		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		FString SavedJson;
		int32 Phase = 0;
		int64 ExpectedRevision = 0;
		double PhaseStart = 0.0;

	public:
		~FT162RuntimeModuleRefreshScenario() override
		{
			if (IsValid(OwnedActor.Get())) { OwnedActor->Destroy(); }
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			Definition.Reset(CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage(), 16));
			if (!Definition.IsValid() || !Definition->ModuleGraph)
			{
				AddFailure(TEXT("T162 定义创建失败"));
				Complete(TEXT(""));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 250.0f);
			Harness.SpawnGround(Ground);
			OwnedActor = SpawnActorA(
				Harness.GetWorld(), Harness.MakeVehicleOnGround(Ground, 0.02f),
				MakeSetup(Definition.Get()));
			AddCheck(OwnedActor.IsValid(), TEXT("T162 测试 Actor 创建失败"));
			PhaseStart = Elapsed;
		}

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (IsFinished() || !OwnedActor.IsValid()) { return; }
			UCirrovaVehicleComponent* Component = OwnedActor->GetVehicleComponent();
			if (!Component) { return; }
			if (Phase == 0)
			{
				if (!Component->HasActiveVehicleDefinition()
					|| Component->GetWheelStableId(0) == -1
					|| Component->GetAppliedModuleRevision() <= 0)
				{
					if (Elapsed - PhaseStart > 5.0f) { Fail(TEXT("T162 组件定义未就绪")); }
					return;
				}
				AddCheck(Component->GetActiveWheelConfigs().Num() == 4, TEXT("T162 初始轮配置数量不符"));
				UCirrovaModuleGraph& Graph = *Definition->ModuleGraph;
				AddSourceAndContract(*Definition, T162SourceId, FName(TEXT("T162Gate")));
				UCirrovaModule* Thruster = CreateModuleInstance(&Graph, UThrusterModule::StaticClass());
				if (UThrusterPhysicsStrategy* Strategy = Thruster
					? Cast<UThrusterPhysicsStrategy>(Thruster->GetPhysics()) : nullptr)
				{
					Strategy->ThrustN = 3200.0f;
				}
				FCirrovaGraphModule& Node = Graph.Modules.AddDefaulted_GetRef();
				Node.StableId = T162ModuleId;
				Node.bEnabled = true;
				Node.LocalTransform = FTransform::Identity;
				Node.Module = Thruster;
				FCirrovaGraphEdge& Edge = Graph.Edges.AddDefaulted_GetRef();
				Edge.StableId = 16202;
				Edge.Source.NodeId = T162SourceId;
				Edge.Source.Port = FName(TEXT("Value"));
				Edge.Target.NodeId = T162ModuleId;
				Edge.Target.Port = FName(TEXT("trigger"));

				FString Error;
				AddCheck(Component->TrySetModuleGraph(&Graph, Error),
					TEXT("T162 运行期模块图提交失败：") + Error);
				AddCheck(Component->TrySaveModuleGraphJson(SavedJson, Error),
					TEXT("T162 保存模块图失败：") + Error);
				AddCheck(SavedJson.Contains(TEXT("\"Version\":4")), TEXT("T162 JSON 版本不是 4"));
				ExpectedRevision = Component->GetConfirmedModuleRevision();
				Phase = 1;
				PhaseStart = Elapsed;
				return;
			}
			if (Phase == 1)
			{
				const int64 Confirmed = Component->GetConfirmedModuleRevision();
				if (Confirmed <= ExpectedRevision)
				{
					if (Elapsed - PhaseStart > 5.0f) { Fail(TEXT("T162 新修订未被物理步确认")); }
					return;
				}
				AddCheck(Component->GetAppliedModuleRevision() == Confirmed,
					TEXT("T162 已应用修订与确认修订不符"));
				AddCheck(Component->GetActiveWheelConfigs().Num() == 4,
					TEXT("T162 模块图编辑后生效轮数量变化"));
				AddCheck(Component->GetModuleGraphCompileDiagnostics().IsEmpty(),
					TEXT("T162 编译诊断非空"));

				// 非法图提交被拒且不影响已接受模块图。
				TStrongObjectPtr<UCirrovaModuleGraph> Bad = TStrongObjectPtr<UCirrovaModuleGraph>(
					DuplicateObject<UCirrovaModuleGraph>(Definition->ModuleGraph, GetTransientPackage()));
				for (FCirrovaGraphEdge& Edge : Bad->Edges)
				{
					if (Edge.Target.NodeId == T162ModuleId) { Edge.Target.Port = FName(TEXT("Missing")); }
				}
				FString RejectError;
				AddCheck(!Component->TrySetModuleGraph(Bad.Get(), RejectError) && !RejectError.IsEmpty(),
					TEXT("T162 非法模块图未被拒绝"));
				FString After;
				FString SaveError;
				AddCheck(Component->TrySaveModuleGraphJson(After, SaveError)
					&& After.Equals(SavedJson, ESearchCase::CaseSensitive),
					TEXT("T162 被拒编辑改变了已接受模块图"));
				Complete(TEXT("T162 运行期模块图编辑/确认/拒绝回滚通过"));
			}
		}
	};

	/** T163：定义资产热更新与坏定义回滚。 */
	class FT163DefinitionHotUpdateScenario final : public FCirrovaTestScenario
	{
	public:
		FT163DefinitionHotUpdateScenario() : FCirrovaTestScenario(TEXT("T163"), 45.0f) {}

	private:
		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		bool bChecked = false;

	public:
		~FT163DefinitionHotUpdateScenario() override
		{
			if (IsValid(OwnedActor.Get())) { OwnedActor->Destroy(); }
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			Definition.Reset(CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage(), 16));
			AddCheck(Definition.IsValid(), TEXT("T163 定义创建失败"));
			if (!Definition.IsValid())
			{
				Complete(TEXT(""));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 250.0f);
			Harness.SpawnGround(Ground);
			OwnedActor = SpawnActorA(
				Harness.GetWorld(), Harness.MakeVehicleOnGround(Ground, 0.02f),
				MakeSetup(Definition.Get()));
			AddCheck(OwnedActor.IsValid(), TEXT("T163 测试 Actor 创建失败"));
		}

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (IsFinished() || bChecked || !OwnedActor.IsValid()) { return; }
			if (Elapsed < 0.3f) { return; }
			bChecked = true;
			UCirrovaVehicleComponent* Component = OwnedActor->GetVehicleComponent();
			if (!Component)
			{
				AddFailure(TEXT("T163 缺少载具组件"));
				Complete(TEXT(""));
				return;
			}
			AddCheck(Component->HasActiveVehicleDefinition(), TEXT("T163 定义未激活"));
			const TArray<FCirrovaWheelConfig> InitialWheels = Component->GetActiveWheelConfigs();
			AddCheck(InitialWheels.Num() == 4, TEXT("T163 初始轮数量不是 4"));
			if (InitialWheels.Num() != 4)
			{
				Complete(TEXT(""));
				return;
			}
			const float InitialStiffness = InitialWheels[0].SuspensionStiffness;

			// 热更新：修改悬挂刚度后重新应用定义。
			UCirrovaModuleGraph* Graph = Definition->ModuleGraph;
			if (Graph)
			{
				for (FCirrovaGraphModule& Node : Graph->Modules)
				{
					if (Node.Module && Node.Module->TypeId == FName(TEXT("Suspension")))
					{
						if (USuspensionPhysicsStrategy* Strategy =
							Cast<USuspensionPhysicsStrategy>(Node.Module->GetPhysics()))
						{
							Strategy->SuspensionStiffness = 32000.0f;
						}
					}
				}
				TArray<FCirrovaDefinitionDiagnostic> Diags;
				AddCheck(Component->TryApplyVehicleDefinition(Definition.Get(), Diags),
					TEXT("T163 热更新应用失败"));
				const TArray<FCirrovaWheelConfig>& UpdatedWheels = Component->GetActiveWheelConfigs();
				AddCheck(UpdatedWheels.Num() == 4
					&& FMath::IsNearlyEqual(UpdatedWheels[0].SuspensionStiffness, 32000.0f, 1.0f),
					TEXT("T163 热更新未生效"));
				(void)InitialStiffness;

				// 损坏定义：重复 StableId 应用失败并保留当前运行态。
				const int64 SavedId = Graph->Modules[1].StableId;
				Graph->Modules[1].StableId = Graph->Modules[0].StableId;
				TArray<FCirrovaDefinitionDiagnostic> BadDiags;
				AddCheck(!Component->TryApplyVehicleDefinition(Definition.Get(), BadDiags),
					TEXT("T163 损坏定义应用不应成功"));
				AddCheck(Component->HasActiveVehicleDefinition()
					&& Component->GetActiveWheelConfigs().Num() == 4
					&& FMath::IsNearlyEqual(
						Component->GetActiveWheelConfigs()[0].SuspensionStiffness, 32000.0f, 1.0f),
					TEXT("T163 失败热更新改变了当前运行态"));
				Graph->Modules[1].StableId = SavedId;
			}
			Complete(TEXT("T163 定义热更新与坏定义回滚通过"));
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateRuntimeModuleRefreshScenario(const FString& Name)
{
	if (Name == TEXT("T162")) { return MakeUnique<FT162RuntimeModuleRefreshScenario>(); }
	if (Name == TEXT("T163")) { return MakeUnique<FT163DefinitionHotUpdateScenario>(); }
	return nullptr;
}
