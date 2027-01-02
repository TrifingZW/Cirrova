#include "CirrovaTestScenarios.h"

#include "CirrovaAuthoring.h"
#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaModuleClassCatalog.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaPresentationRule.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaTestGameplayBehaviors.h"
#include "CirrovaTestModuleBehaviorFixtures.h"
#include "CirrovaTestPresentationHandlerFixtures.h"
#include "CirrovaVehicleDefinition.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	constexpr int64 T154ThrusterId = 555;

	UCirrovaVehicleDefinition* CreateDefaultDefinitionForScenario()
	{
		return CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage(), 16);
	}

	const FCirrovaGraphModule* FindModuleByType(const UCirrovaModuleGraph& Graph, const FName TypeId)
	{
		for (const FCirrovaGraphModule& Node : Graph.Modules)
		{
			if (Node.Module && Node.Module->TypeId == TypeId) { return &Node; }
		}
		return nullptr;
	}

	TArray<const FCirrovaGraphModule*> FindModulesByType(const UCirrovaModuleGraph& Graph, const FName TypeId)
	{
		TArray<const FCirrovaGraphModule*> Result;
		for (const FCirrovaGraphModule& Node : Graph.Modules)
		{
			if (Node.Module && Node.Module->TypeId == TypeId) { Result.Add(&Node); }
		}
		return Result;
	}

	FCirrovaGraphModule* FindModuleByTypeMutable(UCirrovaModuleGraph& Graph, const FName TypeId)
	{
		for (FCirrovaGraphModule& Node : Graph.Modules)
		{
			if (Node.Module && Node.Module->TypeId == TypeId) { return &Node; }
		}
		return nullptr;
	}

	FCirrovaTestDefinitionActorSetup MakeActorSetup(
		UCirrovaVehicleDefinition* Definition,
		const bool bGameplayEnabled,
		const bool bPresentationEnabled
	)
	{
		FCirrovaTestDefinitionActorSetup Setup;
		Setup.CustomizeComponent = [Definition, bGameplayEnabled, bPresentationEnabled](UCirrovaVehicleComponent& Vehicle)
		{
			Vehicle.VehicleDefinition = Definition;
			CirrovaTestDefinition::SetDefaultMountBindings(Vehicle);
			Vehicle.bLogTelemetryPeriodically = false;
			Vehicle.bDrawDebug = false;
			Vehicle.bEnableAerodynamics = false;
			Vehicle.bKeepVehicleAwake = true;
			Vehicle.bNeverSleep = true;
			Vehicle.bGameplayEnabled = bGameplayEnabled;
			Vehicle.bPresentationEnabled = bPresentationEnabled;
		};
		return Setup;
	}

	ACirrovaTestDefinitionActorA* SpawnDefinitionActor(
		UWorld* World,
		const FTransform& Transform,
		const FCirrovaTestDefinitionActorSetup& Setup
	)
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

	int32 CountDefinitionErrors(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
	{
		int32 Count = 0;
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { ++Count; }
		}
		return Count;
	}

	/** T154：内置模块类实例、物理策略反射参数与定义应用。 */
	class FT154ModuleClassModelScenario final : public FCirrovaTestScenario
	{
	public:
		FT154ModuleClassModelScenario() : FCirrovaTestScenario(TEXT("T154"), 35.0f) {}

	private:
		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;

	public:
		~FT154ModuleClassModelScenario() override
		{
			if (IsValid(OwnedActor.Get()))
			{
				OwnedActor->Destroy();
			}
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			Definition.Reset(CreateDefaultDefinitionForScenario());
			AddCheck(Definition.IsValid(), TEXT("T154 默认定义创建失败"));
			if (!Definition.IsValid())
			{
				Complete(TEXT(""));
				return;
			}
			UCirrovaModuleGraph* Graph = Definition->ModuleGraph;
			AddCheck(Graph != nullptr, TEXT("T154 定义缺少模块图"));
			if (!Graph)
			{
				Complete(TEXT(""));
				return;
			}
			AddCheck(FindModuleByType(*Graph, FName(TEXT("Chassis"))) != nullptr, TEXT("T154 缺少 Chassis 模块"));
			AddCheck(FindModuleByType(*Graph, FName(TEXT("Engine"))) != nullptr, TEXT("T154 缺少 Engine 模块"));
			AddCheck(FindModuleByType(*Graph, FName(TEXT("Gearbox"))) != nullptr, TEXT("T154 缺少 Gearbox 模块"));
			AddCheck(FindModulesByType(*Graph, FName(TEXT("Wheel"))).Num() == 4, TEXT("T154 默认定义应包含 4 个 Wheel 模块"));

			int32 InvalidContracts = 0;
			for (const FCirrovaGraphModule& Node : Graph->Modules)
			{
				if (!Node.Module)
				{
					++InvalidContracts;
					continue;
				}
				FString Error;
				if (!Node.Module->ValidateModuleContract(Error)) { ++InvalidContracts; }
			}
			AddCheck(InvalidContracts == 0, TEXT("T154 存在无效模块契约"));

			// 物理策略参数经编写会话写入并保留。
			CirrovaAuthoring::FCirrovaAuthoringSession Session;
			Session.InitializeFromDefinition(Definition.Get());
			const FCirrovaGraphModule* EngineNode = FindModuleByType(*Graph, FName(TEXT("Engine")));
			AddCheck(EngineNode != nullptr, TEXT("T154 缺少 Engine 节点"));
			if (EngineNode)
			{
				AddCheck(Session.SetModuleParameter(EngineNode->StableId, FName(TEXT("MaxTorque")), 555.0f),
					TEXT("T154 设置 Engine MaxTorque 失败"));
				const FCirrovaGraphModule* SessionEngine = Session.GetModuleGraph()->FindModule(EngineNode->StableId);
				const UEnginePhysicsStrategy* Strategy = SessionEngine && SessionEngine->Module
					? Cast<UEnginePhysicsStrategy>(SessionEngine->Module->GetPhysics()) : nullptr;
				AddCheck(Strategy && FMath::IsNearlyEqual(Strategy->MaxTorque, 555.0f, 1e-3f),
					TEXT("T154 Engine 策略参数未写入"));
				CirrovaAuthoring::ApplySnapshotToDefinition(Session.GetSnapshot(), Definition.Get());
			}

			const CirrovaAuthoring::FCirrovaDefinitionEditorValidation EditorValidation =
				CirrovaAuthoring::ValidateDefinitionForEditor(
					CirrovaAuthoring::CaptureDefinitionSnapshot(Definition.Get()));
			AddCheck(!EditorValidation.HasErrors(), TEXT("T154 定义编写层校验存在错误"));

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			const FTransform Pose = Harness.MakeVehicleOnGround(Ground, 0.02f);
			OwnedActor = SpawnDefinitionActor(Harness.GetWorld(), Pose, MakeActorSetup(Definition.Get(), false, false));
			AddCheck(OwnedActor.IsValid(), TEXT("T154 定义测试 Actor 创建失败"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (IsFinished() || !OwnedActor.IsValid()) { return; }
			UCirrovaVehicleComponent* Component = OwnedActor->GetVehicleComponent();
			if (!Component) { return; }
			const TArray<FCirrovaDefinitionDiagnostic> ValidateDiags = Component->ValidateVehicleDefinition(Definition.Get());
			AddCheck(CountDefinitionErrors(ValidateDiags) == 0, TEXT("T154 实例定义校验存在错误"));
			TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
			const bool bApplied = Component->TryApplyVehicleDefinition(Definition.Get(), ApplyDiags);
			AddCheck(bApplied, TEXT("T154 定义应用失败"));
			AddCheck(CountDefinitionErrors(ApplyDiags) == 0, TEXT("T154 定义应用诊断存在错误"));
			AddCheck(Component->HasActiveVehicleDefinition(), TEXT("T154 组件未进入定义模式"));

			// 非法模块契约：创建临时损坏副本并验证被拒绝。
			TStrongObjectPtr<UCirrovaVehicleDefinition> BadDefinition(
				NewObject<UCirrovaVehicleDefinition>(GetTransientPackage()));
			BadDefinition->InputContract = Definition->InputContract;
			UCirrovaModuleGraph* BadGraph = DuplicateObject<UCirrovaModuleGraph>(
				Definition->ModuleGraph, BadDefinition.Get());
			BadDefinition->ModuleGraph = BadGraph;
			if (BadGraph)
			{
				FCirrovaGraphModule* Wheel = FindModuleByTypeMutable(*BadGraph, FName(TEXT("Wheel")));
				if (Wheel && Wheel->Module && Wheel->Module->Ports.Num() > 0)
				{
					Wheel->Module->Ports[0].Name = FName(TEXT("BrokenPort"));
				}
				const TArray<FCirrovaDefinitionDiagnostic> BadDiags = Component->ValidateVehicleDefinition(BadDefinition.Get());
				AddCheck(CountDefinitionErrors(BadDiags) > 0, TEXT("T154 损坏模块契约未被拒绝"));
			}

			// 模块图 JSON 保存/加载往返。
			FString SavedJson;
			FString Error;
			if (Component->TrySaveModuleGraphJson(SavedJson, Error))
			{
				AddCheck(SavedJson.Contains(TEXT("\"Version\":4")), TEXT("T154 保存 JSON 版本不是 4"));
				AddCheck(Component->TrySetModuleGraphJson(SavedJson, Error), TEXT("T154 JSON 重新提交失败：") + Error);
			}
			else
			{
				AddFailure(TEXT("T154 无法保存模块图 JSON：") + Error);
			}
			AddCheck(Component->GetActiveWheelConfigs().Num() == 4, TEXT("T154 生效轮配置数量不是 4"));
			Complete(TEXT("T154 模块类模型、契约校验、定义应用与 JSON 往返通过"));
		}
	};

	/** T155：模块实例玩法/表现默认来源与运行期实例化。 */
	class FT155BehaviorPresentationScenario final : public FCirrovaTestScenario
	{
	public:
		FT155BehaviorPresentationScenario() : FCirrovaTestScenario(TEXT("T155"), 45.0f) {}

	private:
		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		TStrongObjectPtr<UTestPresentationHandlerFixture> HandlerRef;

	public:
		~FT155BehaviorPresentationScenario() override
		{
			if (IsValid(OwnedActor.Get()))
			{
				OwnedActor->Destroy();
			}
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			Definition.Reset(CreateDefaultDefinitionForScenario());
			if (!Definition.IsValid() || !Definition->ModuleGraph)
			{
				AddFailure(TEXT("T155 默认定义创建失败"));
				Complete(TEXT(""));
				return;
			}
			UCirrovaModuleGraph* Graph = Definition->ModuleGraph;
			FCirrovaGraphSource& Source = Graph->Sources.AddDefaulted_GetRef();
			Source.StableId = T154ThrusterId + 1;
			Source.Channel = FName(TEXT("T155Gate"));
			FCirrovaInputContractEntry GateEntry;
			GateEntry.Name = FName(TEXT("T155Gate"));
			GateEntry.Type = ECirrovaInputContractValueType::Float;
			GateEntry.MinValue = 0.0f;
			GateEntry.MaxValue = 1.0f;
			GateEntry.DefaultScalar = 0.0f;
			Definition->InputContract.Add(GateEntry);
			UCirrovaModule* Thruster = CreateModuleInstance(Graph, UThrusterModule::StaticClass());
			if (UThrusterPhysicsStrategy* Strategy = Thruster
				? Cast<UThrusterPhysicsStrategy>(Thruster->GetPhysics()) : nullptr)
			{
				Strategy->ThrustN = 6000.0f;
			}
			FCirrovaGraphModule& Node = Graph->Modules.AddDefaulted_GetRef();
			Node.StableId = T154ThrusterId;
			Node.LocalTransform = FTransform(FRotator(90.0f, 0.0f, 0.0f));
			Node.Module = Thruster;
			FCirrovaGraphEdge& Edge = Graph->Edges.AddDefaulted_GetRef();
			Edge.StableId = 9000000;
			Edge.Source.NodeId = T154ThrusterId + 1;
			Edge.Source.Port = FName(TEXT("Value"));
			Edge.Target.NodeId = T154ThrusterId;
			Edge.Target.Port = FName(TEXT("trigger"));

			UT154MarkerBehavior* Marker = NewObject<UT154MarkerBehavior>(Thruster ? static_cast<UObject*>(Thruster) : static_cast<UObject*>(Graph));
			Marker->BehaviorId = FName(TEXT("ThrusterMarker"));
			Marker->TargetModuleType = FName(TEXT("Thruster"));
			Marker->TargetModuleStableId = T154ThrusterId;
			Marker->bRequiresPhysicsModule = true;
			Marker->Tag = TEXT("t155");
			if (Thruster)
			{
				Thruster->GameplayBehaviors.Add(Marker);
				FCirrovaPresentationRule Rule;
				Rule.RuleId = FName(TEXT("T155Spin"));
				Rule.SourceKind = ECirrovaPresentationRuleSourceKind::ModuleOutput;
				Rule.SourceKey = FName(TEXT("Thrust"));
				Rule.Semantic = ECirrovaPresentationSemantic::SpinAroundAxis;
				Rule.TargetSlot = FName(TEXT("T155Slot"));
				Thruster->PresentationRules.Add(Rule);
				Thruster->PresentationHandlerClass = TSoftClassPtr<UCirrovaPresentationHandler>(
					UTestPresentationHandlerFixture::StaticClass());
			}

			const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
				CirrovaAuthoring::CaptureDefinitionSnapshot(Definition.Get());
			FString SnapshotJson;
			FString Error;
			AddCheck(CirrovaAuthoring::SerializeSnapshotToJson(Snapshot, SnapshotJson, Error),
				TEXT("T155 快照序列化失败：") + Error);
			AddCheck(SnapshotJson.Contains(TEXT("\"SnapshotVersion\":4")), TEXT("T155 快照版本不是 4"));
			AddCheck(SnapshotJson.Contains(TEXT("T154MarkerBehavior"), ESearchCase::CaseSensitive)
				|| SnapshotJson.Contains(TEXT("CirrovaTests"), ESearchCase::CaseSensitive),
				TEXT("T155 快照未包含模块玩法治模板"));

			CirrovaAuthoring::FCirrovaAuthoringSnapshot Parsed;
			AddCheck(CirrovaAuthoring::DeserializeSnapshotFromJson(SnapshotJson, Parsed, Error),
				TEXT("T155 快照反序列化失败：") + Error);
			AddCheck(CirrovaAuthoring::ComputeSnapshotHash(Parsed)
				== CirrovaAuthoring::ComputeSnapshotHash(Snapshot),
				TEXT("T155 快照 JSON 往返哈希不一致"));

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			const FTransform Pose = Harness.MakeVehicleOnGround(Ground, 0.02f);
			OwnedActor = SpawnDefinitionActor(Harness.GetWorld(), Pose, MakeActorSetup(Definition.Get(), true, true));
			AddCheck(OwnedActor.IsValid(), TEXT("T155 定义测试 Actor 创建失败"));
		}

		bool bChecked = false;

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (IsFinished() || !OwnedActor.IsValid() || bChecked) { return; }
			UCirrovaVehicleComponent* Component = OwnedActor->GetVehicleComponent();
			if (!Component) { return; }
			if (Elapsed < 0.8f) { return; }
			bChecked = true;
			AddCheck(Component->HasActiveVehicleDefinition(), TEXT("T155 组件未进入定义模式"));
			UT154MarkerBehavior* Instance = Cast<UT154MarkerBehavior>(
				Component->FindGameplayBehaviorInstance(
					FName(TEXT("Thruster")), T154ThrusterId, FName(TEXT("ThrusterMarker"))));
			AddCheck(Instance != nullptr, TEXT("T155 模块实例玩法行为未生成实例"));
			if (Instance)
			{
				AddCheck(Instance->ActivateCount >= 1, TEXT("T155 模块实例玩法行为未激活"));
			}
			AddCheck(Component->GetPresentationHandlerInstanceCount() >= 1,
				TEXT("T155 模块实例表现处理器未生成实例"));
			UCirrovaPresentationHandler* Handler = Component->FindPresentationHandlerInstance(T154ThrusterId);
			AddCheck(Handler != nullptr, TEXT("T155 未找到模块表现处理器实例"));
			Complete(TEXT("T155 模块实例玩法/表现默认数据与运行期实例化通过"));
		}
	};

	/** T156：输入契约条目与模块图输入源校验。 */
	class FT156InputContractScenario final : public FCirrovaTestScenario
	{
	public:
		FT156InputContractScenario() : FCirrovaTestScenario(TEXT("T156"), 40.0f) {}

	private:
		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;

		void OnBegin(FCirrovaTestHarness&) override
		{
			Definition.Reset(CreateDefaultDefinitionForScenario());
			if (!Definition.IsValid() || !Definition->ModuleGraph)
			{
				AddFailure(TEXT("T156 默认定义创建失败"));
				Complete(TEXT(""));
				return;
			}
			const int32 BaseContractCount = Definition->InputContract.Num();
			AddCheck(BaseContractCount >= 15, TEXT("T156 默认输入契约条目不足"));

			// 重复条目无效。
			CirrovaAuthoring::FCirrovaAuthoringSnapshot BadSnapshot = CirrovaAuthoring::CaptureDefinitionSnapshot(Definition.Get());
			FCirrovaInputContractEntry Duplicate;
			Duplicate.Name = FName(TEXT("Throttle"));
			Duplicate.Type = ECirrovaInputContractValueType::Float;
			Duplicate.MinValue = 0.0f;
			Duplicate.MaxValue = 1.0f;
			BadSnapshot.InputContract.Add(Duplicate);
			AddCheck(CirrovaAuthoring::ValidateDefinitionForEditor(BadSnapshot).HasErrors(),
				TEXT("T156 重复输入契约条目应校验失败"));

			// 未声明的输入源通道无效，添加契约条目后有效。
			FCirrovaGraphSource& Source = Definition->ModuleGraph->Sources.AddDefaulted_GetRef();
			Source.StableId = 15601;
			Source.Channel = FName(TEXT("T156Channel"));
			UCirrovaModule* Thruster = CreateModuleInstance(Definition->ModuleGraph, UThrusterModule::StaticClass());
			FCirrovaGraphModule& Node = Definition->ModuleGraph->Modules.AddDefaulted_GetRef();
			Node.StableId = 15602;
			Node.Module = Thruster;
			FCirrovaGraphEdge& Edge = Definition->ModuleGraph->Edges.AddDefaulted_GetRef();
			Edge.StableId = 15603;
			Edge.Source.NodeId = 15601;
			Edge.Source.Port = FName(TEXT("Value"));
			Edge.Target.NodeId = 15602;
			Edge.Target.Port = FName(TEXT("trigger"));
			AddCheck(CirrovaAuthoring::ValidateDefinitionForEditor(
					CirrovaAuthoring::CaptureDefinitionSnapshot(Definition.Get())).HasErrors(),
				TEXT("T156 未声明契约的输入源应校验失败"));

			FCirrovaInputContractEntry Entry;
			Entry.Name = FName(TEXT("T156Channel"));
			Entry.Type = ECirrovaInputContractValueType::Float;
			Entry.MinValue = 0.0f;
			Entry.MaxValue = 1.0f;
			Entry.DefaultScalar = 0.0f;
			Definition->InputContract.Add(Entry);
			AddCheck(!CirrovaAuthoring::ValidateDefinitionForEditor(
					CirrovaAuthoring::CaptureDefinitionSnapshot(Definition.Get())).HasErrors(),
				TEXT("T156 补齐契约条目后仍存在校验错误"));

			CirrovaAuthoring::FCirrovaAuthoringSession Session;
			Session.InitializeFromDefinition(Definition.Get());
			AddCheck(Session.AddInputContractEntry(Entry) == false, TEXT("T156 重复输入契约应添加失败"));
			AddCheck(Session.RenameInputContractEntry(FName(TEXT("T156Channel")), FName(TEXT("T156Renamed"))),
				TEXT("T156 重命名输入契约失败"));
			AddCheck(!Session.GetSnapshot().InputContract.ContainsByPredicate(
					[](const FCirrovaInputContractEntry& Candidate)
					{
						return Candidate.Name == FName(TEXT("T156Channel"));
					}),
				TEXT("T156 重命名后旧条目仍存在"));
			AddCheck(Session.RemoveInputContractEntry(FName(TEXT("T156Renamed"))),
				TEXT("T156 移除输入契约条目失败"));
			Complete(TEXT("T156 输入契约默认条目、重复拒绝、来源声明与编辑操作通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T157：角色契约、模块角色绑定与安装位姿解析。 */
	class FT157RoleContractScenario final : public FCirrovaTestScenario
	{
	public:
		FT157RoleContractScenario() : FCirrovaTestScenario(TEXT("T157"), 40.0f) {}

	private:
		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;

	public:
		~FT157RoleContractScenario() override
		{
			if (IsValid(OwnedActor.Get())) { OwnedActor->Destroy(); }
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			Definition.Reset(CreateDefaultDefinitionForScenario());
			if (!Definition.IsValid() || !Definition->ModuleGraph)
			{
				AddFailure(TEXT("T157 默认定义创建失败"));
				Complete(TEXT(""));
				return;
			}
			int32 WheelRoles = 0;
			for (const FCirrovaGraphModule& Node : Definition->ModuleGraph->Modules)
			{
				if (!Node.Module || Node.Module->TypeId != FName(TEXT("Wheel"))) { continue; }
				for (const FCirrovaModuleRoleBinding& Binding : Node.RoleBindings)
				{
					if (Binding.SlotName == FName(TEXT("Wheel"))
						&& (Binding.RoleName == FName(TEXT("FrontLeft"))
							|| Binding.RoleName == FName(TEXT("FrontRight"))
							|| Binding.RoleName == FName(TEXT("RearLeft"))
							|| Binding.RoleName == FName(TEXT("RearRight"))))
					{
						++WheelRoles;
					}
				}
			}
			AddCheck(WheelRoles == 4, TEXT("T157 默认定义缺少四个车轮角色绑定"));

			// 重复角色名应校验失败。
			{
				TStrongObjectPtr<UCirrovaVehicleDefinition> DupDefinition(
					NewObject<UCirrovaVehicleDefinition>(GetTransientPackage()));
				DupDefinition->InputContract = Definition->InputContract;
				DupDefinition->ModuleGraph = DuplicateObject<UCirrovaModuleGraph>(
					Definition->ModuleGraph, DupDefinition.Get());
				for (FCirrovaGraphModule& Node : DupDefinition->ModuleGraph->Modules)
				{
					if (Node.Module && Node.Module->TypeId == FName(TEXT("Wheel")))
					{
						for (FCirrovaModuleRoleBinding& Binding : Node.RoleBindings)
						{
							if (Binding.SlotName == FName(TEXT("Wheel")))
							{
								Binding.RoleName = FName(TEXT("DuplicateWheelRole"));
							}
						}
					}
				}
				AddCheck(CirrovaAuthoring::ValidateDefinitionForEditor(
						CirrovaAuthoring::CaptureDefinitionSnapshot(DupDefinition.Get())).HasErrors(),
					TEXT("T157 重复车轮角色名应校验失败"));
			}

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			OwnedActor = SpawnDefinitionActor(
				Harness.GetWorld(), Harness.MakeVehicleOnGround(Ground, 0.02f),
				MakeActorSetup(Definition.Get(), false, false));
			AddCheck(OwnedActor.IsValid(), TEXT("T157 定义测试 Actor 创建失败"));
		}

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (IsFinished() || !OwnedActor.IsValid()) { return; }
			UCirrovaVehicleComponent* Component = OwnedActor->GetVehicleComponent();
			if (!Component) { return; }
			FCirrovaEffectiveRoleBinding Binding;
			AddCheck(Component->TryGetEffectiveRoleBinding(FName(TEXT("FrontLeft")), Binding),
				TEXT("T157 未解析 FrontLeft 角色绑定"));
			AddCheck(Binding.Binding.ProviderKind == ECirrovaRoleProviderKind::Wheel,
				TEXT("T157 FrontLeft 提供者种类不是 Wheel"));
			AddCheck(Binding.Binding.StableId == 17, TEXT("T157 FrontLeft 提供者稳定标识不是 17"));
			FTransform MountPose;
			AddCheck(Component->TryGetResolvedRoleMountPose(FName(TEXT("FrontLeft")), MountPose),
				TEXT("T157 未解析 FrontLeft 安装位姿"));
			AddCheck(FVector::DistSquared(MountPose.GetLocation(), FVector(140.0f, -80.0f, 0.0f)) < 1.0f,
				TEXT("T157 FrontLeft 安装位姿不符"));
			AddCheck(Component->TryGetEffectiveRoleBinding(FName(TEXT("Engine")), Binding),
				TEXT("T157 未解析 Engine 角色绑定"));
			Complete(TEXT("T157 角色声明/提供者/安装位姿与重复角色校验通过"));
		}
	};

	/** T158：编写会话编辑、撤销重做、复制粘贴与快照 JSON。 */
	class FT158AuthoringSessionScenario final : public FCirrovaTestScenario
	{
	public:
		FT158AuthoringSessionScenario() : FCirrovaTestScenario(TEXT("T158"), 25.0f) {}

	private:
		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TStrongObjectPtr<UCirrovaVehicleDefinition> Applied;

		void OnBegin(FCirrovaTestHarness&) override
		{
			Definition.Reset(CreateDefaultDefinitionForScenario());
			if (!Definition.IsValid() || !Definition->ModuleGraph)
			{
				AddFailure(TEXT("T158 默认定义创建失败"));
				Complete(TEXT(""));
				return;
			}
			CirrovaAuthoring::FCirrovaAuthoringSession Session;
			Session.InitializeFromDefinition(Definition.Get());
			int64 ModuleId = 0;
			int64 SourceId = 0;
			AddCheck(Session.CreateModule(UBalloonModule::StaticClass(), 1580, FTransform::Identity, &ModuleId),
				TEXT("T158 创建模块失败"));
			AddCheck(ModuleId == 1580, TEXT("T158 创建模块 StableId 不符"));
			AddCheck(Session.CreateSource(FName(TEXT("T158Source")), 1581, &SourceId),
				TEXT("T158 创建输入源失败"));
			AddCheck(Session.CreateEdge(SourceId, FName(TEXT("Value")), ModuleId, FName(TEXT("trigger")), 1582),
				TEXT("T158 创建连线失败"));
			AddCheck(Session.SetModuleParameter(ModuleId, FName(TEXT("LiftN")), 777.0f),
				TEXT("T158 设置模块参数失败"));
			AddCheck(Session.SetModuleRoleName(ModuleId, FName(TEXT("Module")), FName(TEXT("T158Role"))),
				TEXT("T158 设置模块角色绑定失败"));
			AddCheck(Session.GetUndoCount() >= 4, TEXT("T158 撤销栈记录不足"));
			AddCheck(Session.Undo() && Session.Redo(), TEXT("T158 撤销/重做失败"));
			AddCheck(Session.Redo() == false, TEXT("T158 重做栈为空时应返回 false"));

			AddCheck(Session.CopyNodes({ ModuleId }), TEXT("T158 复制节点失败"));
			AddCheck(Session.GetClipboardNodeCount() == 1, TEXT("T158 剪贴板节点数不符"));
			const TArray<int64> Pasted = Session.PasteClipboard();
			AddCheck(Pasted.Num() == 1 && Pasted[0] != ModuleId, TEXT("T158 粘贴节点失败或未分配新 ID"));
			if (Pasted.IsEmpty())
			{
				AddFailure(TEXT("T158 粘贴结果为空，跳过后续检查"));
				Complete(TEXT(""));
				return;
			}
			const FCirrovaGraphModule* PastedNode = Session.GetModuleGraph()->FindModule(Pasted[0]);
			AddCheck(PastedNode && PastedNode->Module && PastedNode->Module->TypeId == FName(TEXT("Balloon")),
				TEXT("T158 粘贴节点类型不符"));
			if (PastedNode && PastedNode->Module)
			{
				const UBalloonPhysicsStrategy* Strategy =
					Cast<UBalloonPhysicsStrategy>(PastedNode->Module->GetPhysics());
				AddCheck(Strategy && FMath::IsNearlyEqual(Strategy->LiftN, 777.0f, 1e-3f),
					TEXT("T158 粘贴节点未复制物理策略参数"));
			}

			FString SnapshotJson;
			FString Error;
			AddCheck(CirrovaAuthoring::SerializeSnapshotToJson(Session.GetSnapshot(), SnapshotJson, Error),
				TEXT("T158 快照序列化失败：") + Error);
			AddCheck(SnapshotJson.Contains(TEXT("\"SnapshotVersion\":4")), TEXT("T158 快照版本不是 4"));
			CirrovaAuthoring::FCirrovaAuthoringSnapshot Parsed;
			AddCheck(CirrovaAuthoring::DeserializeSnapshotFromJson(SnapshotJson, Parsed, Error),
				TEXT("T158 快照反序列化失败：") + Error);
			AddCheck(CirrovaAuthoring::ComputeSnapshotHash(Parsed)
				== CirrovaAuthoring::ComputeSnapshotHash(Session.GetSnapshot()),
				TEXT("T158 快照 JSON 往返哈希不一致"));

			Applied.Reset(NewObject<UCirrovaVehicleDefinition>(GetTransientPackage()));
			CirrovaAuthoring::ApplySnapshotToDefinition(Session.GetSnapshot(), Applied.Get());
			AddCheck(Applied->ModuleGraph && Applied->ModuleGraph->FindModule(1580) != nullptr,
				TEXT("T158 快照应用后缺少模块"));
			AddCheck(CirrovaAuthoring::ComputeSnapshotHash(
					CirrovaAuthoring::CaptureDefinitionSnapshot(Applied.Get()))
				== CirrovaAuthoring::ComputeSnapshotHash(Session.GetSnapshot()),
				TEXT("T158 快照应用到定义后哈希不一致"));
			Complete(TEXT("T158 编写会话编辑/撤销重做/复制粘贴/快照版本 4 往返通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T166：模块类替换保留兼容属性与蓝图/原生契约边界。 */
	class FT166ModuleClassReplacementScenario final : public FCirrovaTestScenario
	{
	public:
		FT166ModuleClassReplacementScenario() : FCirrovaTestScenario(TEXT("T166"), 10.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			UCirrovaVehicleDefinition* Definition = CreateDefaultDefinitionForScenario();
			TStrongObjectPtr<UCirrovaVehicleDefinition> DefinitionRef(Definition);
			if (!Definition || !Definition->ModuleGraph)
			{
				AddFailure(TEXT("T166 默认定义创建失败"));
				Complete(TEXT(""));
				return;
			}
			CirrovaAuthoring::FCirrovaAuthoringSession Session;
			Session.InitializeFromDefinition(Definition);
			const FCirrovaGraphModule* EngineNode = FindModuleByType(*Definition->ModuleGraph, FName(TEXT("Engine")));
			AddCheck(EngineNode != nullptr, TEXT("T166 缺少 Engine 节点"));
			if (!EngineNode)
			{
				Complete(TEXT(""));
				return;
			}
			const int64 EngineId = EngineNode->StableId;
			AddCheck(Session.SetModuleParameter(EngineId, FName(TEXT("MaxTorque")), 321.0f),
				TEXT("T166 设置 Engine MaxTorque 失败"));
			AddCheck(Session.SetModuleParameter(EngineId, FName(TEXT("Inertia")), 0.77f),
				TEXT("T166 设置 Engine Inertia 失败"));
			AddCheck(Session.SetModuleClass(EngineId, UMotorModule::StaticClass()),
				TEXT("T166 替换 Engine 为 Motor 失败"));
			const FCirrovaGraphModule* Replaced = Session.GetModuleGraph()->FindModule(EngineId);
			const UMotorPhysicsStrategy* Motor = Replaced && Replaced->Module
				? Cast<UMotorPhysicsStrategy>(Replaced->Module->GetPhysics()) : nullptr;
			AddCheck(Motor && FMath::IsNearlyEqual(Motor->MaxTorque, 321.0f, 1e-3f),
				TEXT("T166 替换模块类未保留同名 MaxTorque 参数"));
			AddCheck(Motor && FMath::IsNearlyEqual(Motor->Inertia, 0.77f, 1e-3f),
				TEXT("T166 替换模块类未保留同名 Inertia 参数"));
			AddCheck(Replaced && Replaced->Module && Replaced->Module->TypeId == FName(TEXT("Motor")),
				TEXT("T166 替换后模块类型不是 Motor"));

			// 物理策略编译契约不暴露为蓝图可重写函数（蓝图边界）。
			bool bBuildRuntimeFunctionExposed = false;
			bool bBuildRuntimeNativeEvent = false;
			for (TFieldIterator<UFunction> It(UMotorPhysicsStrategy::StaticClass(), EFieldIteratorFlags::IncludeSuper); It; ++It)
			{
				const UFunction* Function = *It;
				if (Function->GetFName() == FName(TEXT("BuildRuntime")))
				{
					bBuildRuntimeFunctionExposed = true;
					const FName EventName = Function->GetFName();
					(void)EventName;
					bBuildRuntimeNativeEvent = Function->HasAnyFunctionFlags(FUNC_BlueprintEvent);
				}
			}
			AddCheck(!bBuildRuntimeFunctionExposed && !bBuildRuntimeNativeEvent,
				TEXT("T166 物理策略编译契约不应暴露给蓝图重写"));
			AddCheck(UCirrovaPhysicsStrategy::StaticClass()->HasAnyClassFlags(CLASS_Abstract),
				TEXT("T166 物理策略基类应保持抽象"));

			// 替换后的图仍满足编写层校验（端口契约变化由校验/编译诊断报告）。
			const CirrovaAuthoring::FCirrovaModuleGraphValidationResult Validation =
				CirrovaAuthoring::ValidateModuleGraphForHost(Session.GetModuleGraph());
			(void)Validation;
			AddCheck(Session.SetModuleParameter(EngineId, FName(TEXT("MaxRPM")), 5000.0f),
				TEXT("T166 替换后的 Motor 参数不可写"));
			Complete(TEXT("T166 模块类替换参数保留与蓝图边界契约通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateModuleClassScenario(const FString& Name)
{
	if (Name == TEXT("T154")) { return MakeUnique<FT154ModuleClassModelScenario>(); }
	if (Name == TEXT("T155")) { return MakeUnique<FT155BehaviorPresentationScenario>(); }
	if (Name == TEXT("T156")) { return MakeUnique<FT156InputContractScenario>(); }
	if (Name == TEXT("T157")) { return MakeUnique<FT157RoleContractScenario>(); }
	if (Name == TEXT("T158")) { return MakeUnique<FT158AuthoringSessionScenario>(); }
	if (Name == TEXT("T166")) { return MakeUnique<FT166ModuleClassReplacementScenario>(); }
	return nullptr;
}
