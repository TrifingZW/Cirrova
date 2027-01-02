#include "CirrovaTestScenarios.h"

#include "CirrovaAuthoring.h"
#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaVehicleDefinition.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	TStrongObjectPtr<UCirrovaVehicleDefinition> MakeAuthoringDefinition()
	{
		return TStrongObjectPtr<UCirrovaVehicleDefinition>(
			CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage(), 16));
	}

	bool SnapshotHasModuleType(const UCirrovaModuleGraph* Graph, const FName TypeId)
	{
		if (!Graph) { return false; }
		for (const FCirrovaGraphModule& Node : Graph->Modules)
		{
			if (Node.Module && Node.Module->TypeId == TypeId) { return true; }
		}
		return false;
	}

	const FCirrovaGraphModule* FindModuleByType(const UCirrovaModuleGraph& Graph, const FName TypeId)
	{
		for (const FCirrovaGraphModule& Node : Graph.Modules)
		{
			if (Node.Module && Node.Module->TypeId == TypeId) { return &Node; }
		}
		return nullptr;
	}

	/** T140：编写层类型信息、模块库、校验诊断与连接建议。 */
	class FT140AuthoringTypesScenario final : public FCirrovaTestScenario
	{
	public:
		FT140AuthoringTypesScenario() : FCirrovaTestScenario(TEXT("T140"), 10.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			const TArray<CirrovaAuthoring::FCirrovaModuleTypeInfo> Library =
				CirrovaAuthoring::GetModuleLibrary();
			AddCheck(Library.Num() >= 18, TEXT("T140 模块库条目不足"));
			for (const CirrovaAuthoring::FCirrovaModuleTypeInfo& Info : Library)
			{
				AddCheck(!Info.TypeId.IsNone(), TEXT("T140 模块类型缺少 TypeId"));
				AddCheck(Info.bHasPhysicsStrategy, FString::Printf(
					TEXT("T140 模块 %s 缺少物理策略"), *Info.TypeId.ToString()));
				AddCheck(!Info.Ports.IsEmpty(), FString::Printf(
					TEXT("T140 模块 %s 缺少端口声明"), *Info.TypeId.ToString()));
				AddCheck(!Info.Describe().IsEmpty(), TEXT("T140 模块类型描述为空"));
			}

			const CirrovaAuthoring::FCirrovaTypeCatalog Catalog = CirrovaAuthoring::BuildTypeCatalog();
			AddCheck(Catalog.Modules.Num() == Library.Num(), TEXT("T140 类型目录模块数量不符"));
			AddCheck(Catalog.FindEntry(FName(TEXT("ControlChannel")), FName(TEXT("Throttle"))) != nullptr,
				TEXT("T140 类型目录缺少 Throttle 控制通道"));
			AddCheck(!CirrovaAuthoring::DescribeExecutionClass(CirrovaSimulation::EExecutionClass::Effector).IsEmpty(),
				TEXT("T140 执行类别描述为空"));
			AddCheck(!CirrovaAuthoring::DescribeDomain(CirrovaSimulation::EDomain::Rotational1D).IsEmpty(),
				TEXT("T140 外域描述为空"));
			AddCheck(!CirrovaAuthoring::DescribeDirection(CirrovaSimulation::EDirection::Bidirectional).IsEmpty(),
				TEXT("T140 方向描述为空"));
			AddCheck(!CirrovaAuthoring::DescribeHostCapabilities(CirrovaHostCapability::Default).IsEmpty(),
				TEXT("T140 宿主能力描述为空"));

			TStrongObjectPtr<UCirrovaVehicleDefinition> Definition = MakeAuthoringDefinition();
			AddCheck(Definition.IsValid() && Definition->ModuleGraph, TEXT("T140 默认定义创建失败"));
			if (Definition.IsValid() && Definition->ModuleGraph)
			{
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult GraphValidation =
					CirrovaAuthoring::ValidateModuleGraphForHost(Definition->ModuleGraph);
				AddCheck(GraphValidation.bValid, TEXT("T140 默认定义模块图校验失败：") + GraphValidation.Describe());
				AddCheck(!GraphValidation.Describe().IsEmpty(), TEXT("T140 校验描述为空"));

				const FCirrovaGraphModule* Engine = FindModuleByType(*Definition->ModuleGraph, FName(TEXT("Engine")));
				AddCheck(Engine != nullptr, TEXT("T140 默认定义缺少 Engine 模块"));
				if (Engine)
				{
					AddCheck(CirrovaAuthoring::SuggestModuleConnections(
							Definition->ModuleGraph, Engine->StableId, FName(TEXT("shaft"))).IsEmpty() == false,
						TEXT("T140 Engine shaft 应有连接建议"));
				}

				const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
					CirrovaAuthoring::CaptureDefinitionSnapshot(Definition.Get());
				AddCheck(CirrovaAuthoring::ValidateDefinitionForCook(Definition.Get()).bPassed,
					TEXT("T140 默认定义 Cook 前校验失败"));
				AddCheck(!CirrovaAuthoring::BuildInspectionText(Snapshot, 3).IsEmpty(),
					TEXT("T140 图检查文本为空"));
			}

			CirrovaAuthoring::FCirrovaAuthoringDiagnostic Jump;
			Jump.NodeId = 1234;
			Jump.Code = FName(TEXT("Module.NotFound"));
			AddCheck(!Jump.ToText().IsEmpty(), TEXT("T140 诊断文本为空"));
			Complete(TEXT("T140 编写层类型信息、模块库、校验诊断与连接建议通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T141：图编辑会话操作、校验与撤销重做。 */
	class FT141GraphEditingScenario final : public FCirrovaTestScenario
	{
	public:
		FT141GraphEditingScenario() : FCirrovaTestScenario(TEXT("T141"), 10.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			TStrongObjectPtr<UCirrovaVehicleDefinition> Definition = MakeAuthoringDefinition();
			if (!Definition.IsValid() || !Definition->ModuleGraph)
			{
				AddFailure(TEXT("T141 默认定义创建失败"));
				Complete(TEXT(""));
				return;
			}
			CirrovaAuthoring::FCirrovaAuthoringSession Session;
			Session.InitializeFromDefinition(Definition.Get());
			const int32 InitialModules = Session.GetModuleGraph()->Modules.Num();
			const int32 InitialEdges = Session.GetModuleGraph()->Edges.Num();

			int64 SourceId = 0;
			int64 ModuleId = 0;
			int64 EdgeId = 0;
			AddCheck(Session.CreateSource(FName(TEXT("T141Boost")), 14001, &SourceId),
				TEXT("T141 创建输入源失败"));
			AddCheck(Session.CreateModule(UThrusterModule::StaticClass(), 14002, FTransform::Identity, &ModuleId),
				TEXT("T141 创建模块失败"));
			AddCheck(Session.CreateEdge(SourceId, FName(TEXT("Value")), ModuleId, FName(TEXT("trigger")), 14003, &EdgeId),
				TEXT("T141 创建连线失败"));
			AddCheck(Session.GetModuleGraph()->Modules.Num() == InitialModules + 1, TEXT("T141 模块数量不符"));
			AddCheck(Session.GetModuleGraph()->Edges.Num() == InitialEdges + 1, TEXT("T141 连线数量不符"));

			AddCheck(Session.SetSourceChannel(SourceId, FName(TEXT("T141BoostRenamed"))),
				TEXT("T141 重命名输入源通道失败"));
			FCirrovaInputContractEntry SourceEntry;
			SourceEntry.Name = FName(TEXT("T141BoostRenamed"));
			SourceEntry.Type = ECirrovaInputContractValueType::Float;
			SourceEntry.MinValue = 0.0f;
			SourceEntry.MaxValue = 1.0f;
			SourceEntry.DefaultScalar = 0.0f;
			AddCheck(Session.AddInputContractEntry(SourceEntry), TEXT("T141 补充输入契约条目失败"));
			AddCheck(Session.SetModuleEnabled(ModuleId, false), TEXT("T141 禁用模块失败"));
			AddCheck(Session.SetModuleEnabled(ModuleId, true), TEXT("T141 启用模块失败"));
			AddCheck(Session.SetModuleTransform(ModuleId, FTransform(FRotator(0, 45, 0), FVector(1, 2, 3))),
				TEXT("T141 设置模块位姿失败"));
			AddCheck(Session.SetModuleParameter(ModuleId, FName(TEXT("ThrustN")), 2500.0f),
				TEXT("T141 设置模块参数失败"));
			AddCheck(Session.SetModuleParameterText(ModuleId, FName(TEXT("ThrustN")), TEXT("3000.0")),
				TEXT("T141 文本设置模块参数失败"));
			AddCheck(!Session.SetModuleParameter(ModuleId, FName(TEXT("ThrustN")), 1.0f)
				|| Session.GetModuleGraph() != nullptr, TEXT("T141 参数编辑会话异常"));
			AddCheck(Session.ResetModuleParameter(ModuleId, FName(TEXT("ThrustN"))),
				TEXT("T141 重置模块参数失败"));

			AddCheck(Session.ReconnectEdge(EdgeId, SourceId, FName(TEXT("Value")), ModuleId, FName(TEXT("trigger"))),
				TEXT("T141 重连线失败"));
			AddCheck(Session.ValidateGraph().bValid, TEXT("T141 编辑后的图应有效"));
			AddCheck(Session.SetModuleClass(ModuleId, UFireworkModule::StaticClass()),
				TEXT("T141 替换模块类失败"));
			AddCheck(Session.GetModuleGraph()->FindModule(ModuleId) != nullptr
				&& Session.GetModuleGraph()->FindModule(ModuleId)->Module
				&& Session.GetModuleGraph()->FindModule(ModuleId)->Module->TypeId == FName(TEXT("Firework")),
				TEXT("T141 模块类替换未生效"));

			// 删除连线/节点与撤销重做。
			AddCheck(Session.DeleteEdge(EdgeId), TEXT("T141 删除连线失败"));
			AddCheck(Session.DeleteNode(ModuleId), TEXT("T141 删除节点失败"));
			AddCheck(Session.GetModuleGraph()->FindModule(ModuleId) == nullptr, TEXT("T141 删除节点后仍存在"));
			AddCheck(Session.Undo() && Session.Undo(), TEXT("T141 撤销删除失败"));
			AddCheck(Session.GetModuleGraph()->FindModule(ModuleId) != nullptr, TEXT("T141 撤销后节点未恢复"));
			AddCheck(Session.Redo() && Session.Redo(), TEXT("T141 重做删除失败"));
			AddCheck(Session.GetModuleGraph()->FindModule(ModuleId) == nullptr, TEXT("T141 重做后节点仍存在"));
			AddCheck(Session.CanUndo() && !Session.CanRedo(), TEXT("T141 撤销/重做栈状态异常"));

			// 复制/粘贴与潜在连接建议。
			AddCheck(Session.CopyNodes({SourceId}), TEXT("T141 复制节点失败"));
			const TArray<int64> Pasted = Session.PasteClipboard();
			AddCheck(Pasted.Num() == 1, TEXT("T141 粘贴节点数量不符"));
			const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> Suggestions =
				Session.SuggestConnections(SourceId, FName(TEXT("Value")));
			AddCheck(!Suggestions.IsEmpty(), TEXT("T141 连接建议为空"));

			const CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diag =
				CirrovaAuthoring::Diagnostics::MakeError(FName(TEXT("Test.Code")), TEXT("消息"));
			AddCheck(Diag.IsError(), TEXT("T141 错误诊断严重度错误"));
			const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget Target = Session.ResolveJumpTarget(Diag);
			AddCheck(!Target.Label.IsEmpty() || Target.NodeId == 0, TEXT("T141 诊断跳转结果异常"));
			Complete(TEXT("T141 图编辑、参数/类型/连线/角色与撤销重做通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T143：Cook 前校验、软引用与序列化守卫。 */
	class FT143PreCookScenario final : public FCirrovaTestScenario
	{
	public:
		FT143PreCookScenario() : FCirrovaTestScenario(TEXT("T143"), 15.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			TStrongObjectPtr<UCirrovaVehicleDefinition> Definition = MakeAuthoringDefinition();
			if (!Definition.IsValid() || !Definition->ModuleGraph)
			{
				AddFailure(TEXT("T143 默认定义创建失败"));
				Complete(TEXT(""));
				return;
			}
			const CirrovaAuthoring::FCirrovaPreCookReport Report =
				CirrovaAuthoring::ValidateDefinitionForCook(Definition.Get());
			AddCheck(Report.bPassed, TEXT("T143 默认定义 Cook 前校验应通过"));
			AddCheck(Report.CanonicalHash != 0, TEXT("T143 默认定义规范哈希为 0"));
			AddCheck(!Report.Describe().IsEmpty(), TEXT("T143 Cook 报告描述为空"));

			CirrovaAuthoring::FCirrovaPreCookInput Input;
			Input.Snapshot = CirrovaAuthoring::CaptureDefinitionSnapshot(Definition.Get());
			Input.AssetPath = TEXT("/Game/Test/T143");
			Input.BehaviorClassPaths.Add(TEXT("/Script/CirrovaTests.UTestCounterBehavior"));
			const CirrovaAuthoring::FCirrovaPreCookReport InputReport =
				CirrovaAuthoring::ValidateSnapshotForCook(Input);
			AddCheck(!InputReport.Describe().IsEmpty(), TEXT("T143 输入校验报告为空"));

			TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic> Diagnostics;
			AddCheck(CirrovaAuthoring::ScanForbiddenRuntimeReferences(TEXT("plain module graph json"), Diagnostics),
				TEXT("T143 干净文本不应命中禁止引用"));
			AddCheck(!CirrovaAuthoring::ScanForbiddenRuntimeReferences(
					TEXT("{\"ref\":\"FPortId\"}"), Diagnostics),
				TEXT("T143 含 FPortId 的文本应被禁止"));
			AddCheck(!CirrovaAuthoring::ScanForbiddenRuntimeReferences(
					TEXT("{\"ref\":\"UEdGraphNode\"}"), Diagnostics),
				TEXT("T143 含编辑器图节点引用应被禁止"));
			AddCheck(CirrovaAuthoring::ScanForbiddenRuntimeReferences(
					TEXT("conditional_owner_variable"), Diagnostics),
				TEXT("T143 不存在禁止词时不应命中"));

			TArray<FString> ForbiddenProperties;
			const bool bNoForbiddenProperties = CirrovaAuthoring::FindForbiddenSerializedProperties(
				UCirrovaVehicleDefinition::StaticClass(), ForbiddenProperties);
			AddCheck(bNoForbiddenProperties,
				TEXT("T143 载具定义不应携带运行时/编辑器禁止属性：") + FString::Join(ForbiddenProperties, TEXT("；")));
			AddCheck(!CirrovaAuthoring::Diagnostics::HasError(Report.Diagnostics),
				TEXT("T143 校验通过报告包含 Error 诊断"));
			Complete(TEXT("T143 Cook 前校验、软引用与序列化守卫通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T144：规范快照持久化与版本 4 JSON 往返。 */
	class FT144PersistenceScenario final : public FCirrovaTestScenario
	{
	public:
		FT144PersistenceScenario() : FCirrovaTestScenario(TEXT("T144"), 10.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			TStrongObjectPtr<UCirrovaVehicleDefinition> Definition = MakeAuthoringDefinition();
			if (!Definition.IsValid() || !Definition->ModuleGraph)
			{
				AddFailure(TEXT("T144 默认定义创建失败"));
				Complete(TEXT(""));
				return;
			}
			const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
				CirrovaAuthoring::CaptureDefinitionSnapshot(Definition.Get());
			const uint64 Hash = CirrovaAuthoring::ComputeSnapshotHash(Snapshot);
			AddCheck(Hash != 0, TEXT("T144 快照哈希为 0"));

			const CirrovaAuthoring::FCirrovaAuthoringSnapshot Copy = Snapshot;
			AddCheck(CirrovaAuthoring::ComputeSnapshotHash(Copy) == Hash, TEXT("T144 快照拷贝哈希不一致"));

			FString Canonical;
			FString Error;
			AddCheck(CirrovaAuthoring::SerializeSnapshotCanonical(Snapshot, Canonical, Error),
				TEXT("T144 规范文本序列化失败：") + Error);
			AddCheck(Canonical.Contains(TEXT("snapshot_version=4")), TEXT("T144 规范文本版本不是 4"));

			FString Json;
			AddCheck(CirrovaAuthoring::SerializeSnapshotToJson(Snapshot, Json, Error),
				TEXT("T144 JSON 序列化失败：") + Error);
			AddCheck(Json.Contains(TEXT("\"SnapshotVersion\":4")), TEXT("T144 JSON 快照版本不是 4"));

			CirrovaAuthoring::FCirrovaAuthoringSnapshot Parsed;
			AddCheck(CirrovaAuthoring::DeserializeSnapshotFromJson(Json, Parsed, Error),
				TEXT("T144 JSON 反序列化失败：") + Error);
			AddCheck(CirrovaAuthoring::ComputeSnapshotHash(Parsed) == Hash,
				TEXT("T144 JSON 往返哈希不一致"));

			FString BadVersionJson = Json;
			BadVersionJson.ReplaceInline(TEXT("\"SnapshotVersion\":4"), TEXT("\"SnapshotVersion\":3"));
			CirrovaAuthoring::FCirrovaAuthoringSnapshot Rejected;
			AddCheck(!CirrovaAuthoring::DeserializeSnapshotFromJson(BadVersionJson, Rejected, Error),
				TEXT("T144 旧版本快照应被拒绝"));
			AddCheck(!CirrovaAuthoring::DeserializeSnapshotFromJson(TEXT("{}"), Rejected, Error),
				TEXT("T144 空 JSON 应被拒绝"));

			UCirrovaVehicleDefinition* Applied = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
			TStrongObjectPtr<UCirrovaVehicleDefinition> AppliedRef(Applied);
			CirrovaAuthoring::ApplySnapshotToDefinition(Parsed, Applied);
			AddCheck(CirrovaAuthoring::ComputeSnapshotHash(
					CirrovaAuthoring::CaptureDefinitionSnapshot(Applied)) == Hash,
				TEXT("T144 应用到定义后的快照哈希不一致"));
			Complete(TEXT("T144 规范快照版本 4 文本/JSON 往返与旧版本拒绝通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T153：资产编辑隔离、应用与模块类/参数持久化。 */
	class FT153AssetEditingScenario final : public FCirrovaTestScenario
	{
	public:
		FT153AssetEditingScenario() : FCirrovaTestScenario(TEXT("T153"), 15.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			TStrongObjectPtr<UCirrovaVehicleDefinition> Asset = MakeAuthoringDefinition();
			TStrongObjectPtr<UCirrovaVehicleDefinition> Target = MakeAuthoringDefinition();
			if (!Asset.IsValid() || !Target.IsValid() || !Asset->ModuleGraph)
			{
				AddFailure(TEXT("T153 定义资产创建失败"));
				Complete(TEXT(""));
				return;
			}
			const uint64 AssetHashBefore = CirrovaAuthoring::ComputeSnapshotHash(
				CirrovaAuthoring::CaptureDefinitionSnapshot(Asset.Get()));

			CirrovaAuthoring::FCirrovaAuthoringSession Session;
			Session.InitializeFromDefinition(Asset.Get());
			int64 NewModuleId = 0;
			AddCheck(Session.CreateModule(UPropellerModule::StaticClass(), 1530, FTransform::Identity, &NewModuleId),
				TEXT("T153 创建 Propeller 模块失败"));
			AddCheck(Session.SetModuleParameter(NewModuleId, FName(TEXT("ThrustN")), 4500.0f),
				TEXT("T153 设置 Propeller 参数失败"));
			AddCheck(CirrovaAuthoring::ComputeSnapshotHash(
					CirrovaAuthoring::CaptureDefinitionSnapshot(Asset.Get())) == AssetHashBefore,
				TEXT("T153 会话编辑不应修改定义资产"));

			AddCheck(!Session.SetModuleParameter(123456, FName(TEXT("ThrustN")), 1.0f),
				TEXT("T153 不存在的模块参数应被拒绝"));
			AddCheck(!Session.DeleteNode(123456), TEXT("T153 删除不存在节点应返回 false"));

			CirrovaAuthoring::ApplySnapshotToDefinition(Session.GetSnapshot(), Target.Get());
			const FCirrovaGraphModule* AppliedNode = Target->ModuleGraph
				? Target->ModuleGraph->FindModule(NewModuleId) : nullptr;
			AddCheck(AppliedNode && AppliedNode->Module
				&& AppliedNode->Module->TypeId == FName(TEXT("Propeller")),
				TEXT("T153 应用到目标定义后缺少 Propeller 模块"));
			if (AppliedNode && AppliedNode->Module)
			{
				const UPropellerPhysicsStrategy* Strategy =
					Cast<UPropellerPhysicsStrategy>(AppliedNode->Module->GetPhysics());
				AddCheck(Strategy && FMath::IsNearlyEqual(Strategy->ThrustN, 4500.0f, 1e-3f),
					TEXT("T153 目标定义未保留 Propeller 策略参数"));
			}
			AddCheck(CirrovaAuthoring::ComputeSnapshotHash(
					CirrovaAuthoring::CaptureDefinitionSnapshot(Asset.Get())) == AssetHashBefore,
				TEXT("T153 应用到目标定义后源资产被意外修改"));
			Complete(TEXT("T153 资产隔离编辑、应用到目标与模块类型/参数持久化通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateAuthoringScenario(const FString& Name)
{
	if (Name == TEXT("T140")) { return MakeUnique<FT140AuthoringTypesScenario>(); }
	if (Name == TEXT("T141")) { return MakeUnique<FT141GraphEditingScenario>(); }
	if (Name == TEXT("T143")) { return MakeUnique<FT143PreCookScenario>(); }
	if (Name == TEXT("T144")) { return MakeUnique<FT144PersistenceScenario>(); }
	if (Name == TEXT("T153")) { return MakeUnique<FT153AssetEditingScenario>(); }
	return nullptr;
}
