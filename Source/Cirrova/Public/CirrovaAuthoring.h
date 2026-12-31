#pragma once

#include "CoreMinimal.h"
#include "CirrovaInputContract.h"
#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleRegistry.h"
#include "CirrovaRoleContract.h"
#include "CirrovaVehicleDefinition.h"

#include "CirrovaAuthoring.generated.h"

/**
 * 编辑器与 Cook 校验共用的纯 C++ 编写层。
 *
 * 可序列化规范数据沿用模块图/模块节点覆盖/输入契约结构；本层只提供类型目录、与运行时编译共用的
 * 校验、图编辑会话和 Cook 前校验。不依赖编辑器模块，可在无头测试和 Cook 检查中复用。
 */
namespace CirrovaAuthoring
{
	/** 结构化编写诊断：文本包含严重度、机器码、定位、预期/实际与建议动作。 */
	struct CIRROVA_API FCirrovaAuthoringDiagnostic
	{
		ECirrovaDefinitionDiagnosticSeverity Severity = ECirrovaDefinitionDiagnosticSeverity::Error;
		FName Code;
		FString Message;
		FString Expected;
		FString Actual;
		FString SuggestedAction;
		FString AssetPath;
		int64 NodeId = 0;
		int64 EdgeId = 0;
		FName PortName;
		FName RoleName;
		FName ChannelName;

		bool IsError() const { return Severity == ECirrovaDefinitionDiagnosticSeverity::Error; }
		FString ToText() const;
	};

	namespace Diagnostics
	{
		CIRROVA_API FCirrovaAuthoringDiagnostic MakeError(FName Code, const FString& Message);
		CIRROVA_API FCirrovaAuthoringDiagnostic MakeWarning(FName Code, const FString& Message);
		CIRROVA_API FCirrovaAuthoringDiagnostic MakeInfo(FName Code, const FString& Message);
		CIRROVA_API void AppendConverted(TArray<FCirrovaAuthoringDiagnostic>& Out, const TArray<FCirrovaDefinitionDiagnostic>& In);
		CIRROVA_API bool HasError(const TArray<FCirrovaAuthoringDiagnostic>& Diagnostics);
		CIRROVA_API FString JoinText(const TArray<FCirrovaAuthoringDiagnostic>& Diagnostics, const TCHAR* Separator = TEXT("\n"));
	}

	/** 端口类型信息：方向、类型域、容量、是否被模式要求及文本描述（不依赖颜色）。 */
	struct CIRROVA_API FCirrovaPortTypeInfo
	{
		FName Name;
		CirrovaContainer::EDomain Domain = CirrovaContainer::EDomain::SignalScalar;
		CirrovaContainer::EDirection Direction = CirrovaContainer::EDirection::Input;
		int32 MaxConnections = 1;
		bool bRequiredByMode = false;
		bool bForbiddenByMode = false;
		FString DirectionText;
		FString DomainText;
		FString UnitText;
		FString Semantics;

		FString Describe() const;
	};

	struct CIRROVA_API FCirrovaModeTypeInfo
	{
		uint32 ModeId = 0;
		int32 Priority = 0;
		uint32 ClassMask = 0;
		uint64 RequiredCapabilities = 0;
		TArray<FName> RequiredPorts;
		TArray<FName> ForbiddenPorts;

		FString Describe() const;
	};

	struct CIRROVA_API FCirrovaParameterTypeInfo
	{
		FName Name;
		FText DisplayName;
		FString Category;
		float DefaultValue = 0.0f;
		float MinValue = 0.0f;
		float MaxValue = 0.0f;
		bool bExclusiveMin = false;
		bool bExclusiveMax = false;
		FString Unit;
		FString Description;
		ECirrovaParameterValueType ValueType = ECirrovaParameterValueType::Float;
		FCirrovaParameterValue DefaultTypedValue;
		FCirrovaParameterValue MinTypedValue;
		FCirrovaParameterValue MaxTypedValue;
		TArray<FName> EnumOptions;
		bool bReadOnly = false;

		FString RangeText() const;
		FString Describe() const;
	};

	struct CIRROVA_API FCirrovaOutputTypeInfo
	{
		FName Key;
		ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;
		ECirrovaOutputUnit Unit = ECirrovaOutputUnit::None;
		bool bContinuous = true;
		bool bRequiresConnection = false;
		FString Semantics;

		FString Describe() const;
	};

	/** 模块定义声明的角色槽信息。 */
	struct CIRROVA_API FCirrovaRoleSlotTypeInfo
	{
		FName SlotName;
		ECirrovaRoleType RoleType = ECirrovaRoleType::Module;
		FString RoleTypeText;

		FString Describe() const;
	};

	struct CIRROVA_API FCirrovaModuleTypeInfo
	{
		FName TypeId;
		uint64 GraphTypeId = 0;
		CirrovaContainer::EExecutionClass ExecutionClass = CirrovaContainer::EExecutionClass::Effector;
		FString ExecutionClassText;
		FText DisplayName;
		FText Description;
		FName Category;
		FString SourcePath;
		uint64 ContentSignature = 0;
		FName ExecutorId;
		bool bHasPhysicsExecutor = false;
		bool bIsBuiltIn = false;
		TArray<FCirrovaPortTypeInfo> Ports;
		TArray<FCirrovaModeTypeInfo> Modes;
		TArray<FCirrovaParameterTypeInfo> Parameters;
		TArray<FCirrovaOutputTypeInfo> Outputs;
		TArray<FCirrovaRoleSlotTypeInfo> RoleSlots;

		FString Describe() const;
	};

	/** 类型目录条目：模块库之外的角色/通道/观测/玩法关联文本描述。 */
	struct CIRROVA_API FCirrovaTypeCatalogEntry
	{
		FName Category;
		FName Key;
		FString DisplayName;
		FString Unit;
		FString Semantics;
	};

	struct CIRROVA_API FCirrovaTypeCatalog
	{
		TArray<FCirrovaModuleTypeInfo> Modules;
		TArray<FCirrovaTypeCatalogEntry> Entries;

		const FCirrovaTypeCatalogEntry* FindEntry(FName Category, FName Key) const;
		FString Describe() const;
	};

	CIRROVA_API FString DescribeExecutionClass(CirrovaContainer::EExecutionClass Class);
	CIRROVA_API FString DescribeDomain(CirrovaContainer::EDomain Domain);
	CIRROVA_API FString DescribeDirection(CirrovaContainer::EDirection Direction);
	CIRROVA_API FString DescribeOutputUnit(ECirrovaOutputUnit Unit);
	CIRROVA_API FString DescribeSamplePhase(ECirrovaSamplePhase Phase);
	CIRROVA_API FString DescribeHostCapabilities(uint64 Capabilities);
	CIRROVA_API FString DescribeGameplayCapabilities(uint32 Capabilities);
	CIRROVA_API FCirrovaModuleTypeInfo BuildModuleTypeInfo(const FCirrovaModuleTypeDescriptor& Descriptor);
	CIRROVA_API FCirrovaModuleTypeInfo BuildModuleTypeInfo(const FCirrovaResolvedModuleDefinition& Resolved);
	CIRROVA_API FCirrovaModuleTypeInfo BuildModuleTypeInfo(FName TypeId);
	CIRROVA_API TArray<FCirrovaModuleTypeInfo> GetModuleLibrary();
	CIRROVA_API FCirrovaTypeCatalog BuildTypeCatalog();

	/** 与运行时编译共用的图校验结果。 */
	struct CIRROVA_API FCirrovaResolvedModuleMode
	{
		int64 StableId = 0;
		uint32 ModeId = 0;
		uint32 ClassMask = 0;
		FString ExecutionClassText;
		FString Describe() const;
	};

	struct CIRROVA_API FCirrovaModuleGraphValidationResult
	{
		bool bValid = false;
		uint64 PreviewRevision = 0;
		FString RuntimeCompileError;
		TArray<FCirrovaAuthoringDiagnostic> Diagnostics;
		TArray<FCirrovaResolvedModuleMode> ResolvedModes;

		bool HasErrors() const { return Diagnostics::HasError(Diagnostics); }
		FString Describe() const;
	};

	/**
	 * 校验模块图：结构校验调用 FCirrovaModuleGraphDocument::ValidateWithDiagnostic，
	 * 随后用与运行时 FCirrovaModuleAssembly::Submit 相同的编译入口做完整预览编译。
	 * 编辑器连接建议、图编辑命令和 Cook 校验共用本实现。
	 */
	CIRROVA_API FCirrovaModuleGraphValidationResult ValidateModuleGraphForHost(
		const FCirrovaModuleGraphDocument& Document
	);

	/** 校验模块图，并按节点级定义覆盖解析模块定义与参数。 */
	CIRROVA_API FCirrovaModuleGraphValidationResult ValidateModuleGraphForHost(
		const FCirrovaModuleGraphDocument& Document,
		const TArray<FCirrovaModuleNodeOverride>& ModuleNodeOverrides
	);

	struct CIRROVA_API FCirrovaConnectionSuggestion
	{
		int64 SourceNodeId = 0;
		FName SourcePort;
		int64 TargetNodeId = 0;
		FName TargetPort;
		int64 ProposedEdgeId = 0;
		bool bValid = false;
		FString SummaryText;
		TArray<FCirrovaAuthoringDiagnostic> Diagnostics;
	};

	/** 通用端口 schema 连接建议：支持输入源、任意模块输出端口（含车体）到所有兼容模块输入。 */
	CIRROVA_API TArray<FCirrovaConnectionSuggestion> SuggestModuleConnections(
		const FCirrovaModuleGraphDocument& Document,
		int64 SourceNodeId,
		FName SourcePort
	);

	/** 通用端口 schema 连接建议，并按节点级定义覆盖解析端口与校验候选图。 */
	CIRROVA_API TArray<FCirrovaConnectionSuggestion> SuggestModuleConnections(
		const FCirrovaModuleGraphDocument& Document,
		int64 SourceNodeId,
		FName SourcePort,
		const TArray<FCirrovaModuleNodeOverride>& ModuleNodeOverrides
	);

	/** 可序列化规范数据快照：与 UCirrovaVehicleDefinition 规范字段一一对应（不含 EditorData），不持有 UObject 或运行时指针。 */
	struct CIRROVA_API FCirrovaAuthoringSnapshot
	{
		FCirrovaModuleGraphDocument ModuleGraph;
		TArray<FCirrovaModuleNodeOverride> ModuleNodeOverrides;
		TArray<FCirrovaInputContractEntry> InputContract;
	};

	CIRROVA_API FCirrovaAuthoringSnapshot CaptureDefinitionSnapshot(const UCirrovaVehicleDefinition* Definition);
	CIRROVA_API void ApplySnapshotToDefinition(const FCirrovaAuthoringSnapshot& Snapshot, UCirrovaVehicleDefinition* Definition);
	CIRROVA_API uint64 ComputeSnapshotHash(const FCirrovaAuthoringSnapshot& Snapshot);
	CIRROVA_API bool SerializeSnapshotCanonical(const FCirrovaAuthoringSnapshot& Snapshot, FString& OutText, FString& OutError);
	/** 完整定义规范快照 JSON 往返（用于持久化重载不漂移验证；不包含运行时/编辑器指针）。 */
	CIRROVA_API bool SerializeSnapshotToJson(const FCirrovaAuthoringSnapshot& Snapshot, FString& OutJson, FString& OutError);
	CIRROVA_API bool DeserializeSnapshotFromJson(const FString& Json, FCirrovaAuthoringSnapshot& OutSnapshot, FString& OutError);

	/** 编辑器统一校验结果：模块图/定义静态校验诊断合并。 */
	struct CIRROVA_API FCirrovaDefinitionEditorValidation
	{
		FCirrovaModuleGraphValidationResult ModuleGraph;
		TArray<FCirrovaAuthoringDiagnostic> Diagnostics;
		TArray<FCirrovaResolvedModuleMode> ResolvedModes;

		bool HasErrors() const;
	};

	CIRROVA_API FCirrovaDefinitionEditorValidation ValidateDefinitionForEditor(
		const FCirrovaAuthoringSnapshot& Snapshot);

	/** 角色/提供者到消费者的文本链与字段可用性。 */
	struct CIRROVA_API FCirrovaRoleLinkInfo
	{
		FName ProviderKey;
		FName RoleName;
		FName Consumer;
		bool bProviderResolved = false;
		bool bRoleDeclared = false;
		FString FieldAvailability;
		FString Describe() const;
	};

	CIRROVA_API TArray<FCirrovaRoleLinkInfo> BuildRoleLinks(
		const TArray<FCirrovaRoleDeclaration>& RoleDeclarations,
		const TArray<FCirrovaRoleProviderBinding>& ProviderBindings,
		const TArray<FString>& ProviderKeys,
		const TArray<FString>& ConsumerKeys,
		int32 ConsumerCount
	);

	/** 图编辑器检查文本：采用修订、执行模式、提供者->角色->消费者与字段可用性。 */
	CIRROVA_API FString BuildInspectionText(
		const FCirrovaAuthoringSnapshot& Snapshot,
		int32 AdoptedRevision,
		const TArray<FString>& ConsumerTargets = TArray<FString>()
	);

	struct CIRROVA_API FCirrovaDiagnosticJumpTarget
	{
		bool bResolved = false;
		FName FocusKind;
		FName GraphKind;
		int64 NodeId = 0;
		int64 EdgeId = 0;
		FName PortName;
		FName RoleName;
		FName ChannelName;
		FString Label;
	};

	/** 图编辑会话：操作模块图文档、节点覆盖与输入契约，带撤销重做与共用校验。 */
	class CIRROVA_API FCirrovaAuthoringSession
	{
	public:
		FCirrovaAuthoringSession();

		void InitializeFromSnapshot(const FCirrovaAuthoringSnapshot& InSnapshot);
		void InitializeFromDefinition(const UCirrovaVehicleDefinition* Definition);
		/** 从定义重载快照，保留剪贴板与选择相关状态；用于编辑器撤销/重做后同步。 */
		void InitializeFromDefinitionPreservingClipboard(const UCirrovaVehicleDefinition* Definition);
		const FCirrovaAuthoringSnapshot& GetSnapshot() const { return Snapshot; }
		FCirrovaAuthoringSnapshot GetWorkingSnapshot() const { return Snapshot; }
		void SetTrackHistory(bool bEnabled) { bTrackHistory = bEnabled; }
		bool IsTrackingHistory() const { return bTrackHistory; }

		FCirrovaModuleGraphValidationResult ValidateGraph() const;
		FCirrovaDefinitionEditorValidation ValidateAll() const;
		const TArray<FCirrovaAuthoringDiagnostic>& GetLastDiagnostics() const { return LastDiagnostics; }

		bool CreateSource(FName Channel, int64 PreferredId = 0, int64* OutCreatedId = nullptr);
		bool CreateModule(
			FName TypeId,
			int64 PreferredId = 0,
			const FTransform& LocalTransform = FTransform::Identity,
			int64* OutCreatedId = nullptr
		);
		bool CreateEdge(
			int64 SourceNodeId,
			FName SourcePort,
			int64 TargetNodeId,
			FName TargetPort,
			int64 PreferredId = 0,
			int64* OutCreatedId = nullptr
		);
		bool DeleteNode(int64 NodeId);
		bool DeleteEdge(int64 EdgeId);
		bool ReconnectEdge(
			int64 EdgeId,
			int64 NewSourceNodeId,
			FName NewSourcePort,
			int64 NewTargetNodeId,
			FName NewTargetPort
		);

		bool SetSourceChannel(int64 SourceId, FName Channel);
		bool SetModuleEnabled(int64 ModuleId, bool bEnabled);
		bool SetModuleTransform(int64 ModuleId, const FTransform& LocalTransform);
		bool SetModuleParameter(int64 ModuleId, FName Parameter, float Value);
		bool SetModuleTypedParameter(int64 ModuleId, FName Parameter, const FCirrovaParameterValue& Value);
		bool ResetModuleParameter(int64 ModuleId, FName Parameter);
		bool SetModuleNodeDefinition(int64 ModuleId, const FCirrovaModuleDefinitionRef& Definition);
		/** 设置模块角色槽绑定；RoleName 为空时移除绑定并回退默认角色名。 */
		bool SetModuleRoleName(int64 ModuleId, FName SlotName, FName RoleName);
		bool SetModuleBehaviorOverride(int64 ModuleId, const FCirrovaModuleBehaviorOverride& Override);
		bool RemoveModuleBehaviorOverride(int64 ModuleId, FName BehaviorId);
		bool SetModulePresentationOverride(int64 ModuleId, const FCirrovaPresentationRuleOverride& Override);
		bool RemoveModulePresentationOverride(int64 ModuleId, FName RuleId);
		bool SetInputContract(const TArray<FCirrovaInputContractEntry>& Entries);
		bool AddInputContractEntry(const FCirrovaInputContractEntry& Entry);
		bool RemoveInputContractEntry(FName Name);
		bool RenameInputContractEntry(FName OldName, FName NewName);
		bool RenameChannel(FName OldChannel, FName NewChannel);

		bool CopyNodes(const TArray<int64>& NodeIds);
		TArray<int64> PasteClipboard();
		int32 GetClipboardNodeCount() const { return Clipboard.Nodes.Num(); }

		bool CanUndo() const { return bTrackHistory && UndoStack.Num() > 0; }
		bool CanRedo() const { return bTrackHistory && RedoStack.Num() > 0; }
		int32 GetUndoCount() const { return UndoStack.Num(); }
		int32 GetRedoCount() const { return RedoStack.Num(); }
		bool Undo();
		bool Redo();
		void ClearHistory();

		TArray<FCirrovaConnectionSuggestion> SuggestConnections(int64 SourceNodeId, FName SourcePort) const;
		FCirrovaDiagnosticJumpTarget ResolveJumpTarget(const FCirrovaAuthoringDiagnostic& Diagnostic) const;

	private:
		struct FCopiedNode
		{
			int64 OldId = 0;
			int64 NodeKind = 0;
			int32 SourceIndex = INDEX_NONE;
			int32 ModuleIndex = INDEX_NONE;
		};
		struct FClipboard
		{
			TArray<FCirrovaGraphSource> Sources;
			TArray<FCirrovaGraphModule> Modules;
			TArray<FCirrovaGraphEdge> Edges;
			TArray<int64> OriginalIds;
			TArray<FCopiedNode> Nodes;
		};

		int64 NextNodeId() const;
		int64 NextEdgeId() const;
		bool CommitCandidate(const FCirrovaAuthoringSnapshot& Candidate, const bool bRequireValid);
		bool RenameChannelInternal(FName OldChannel, FName NewChannel);
		void SetDiagnosticsFromValidation(const FCirrovaModuleGraphValidationResult& Validation);
		bool NodeExists(int64 NodeId) const;
		void RemoveEdgesForNode(int64 NodeId);
		bool ValidateCurrentOrCandidate(
			const FCirrovaAuthoringSnapshot& Candidate,
			FCirrovaModuleGraphValidationResult& OutValidation
		) const;

		FCirrovaAuthoringSnapshot Snapshot;
		TArray<FCirrovaAuthoringDiagnostic> LastDiagnostics;
		TArray<FCirrovaAuthoringSnapshot> UndoStack;
		TArray<FCirrovaAuthoringSnapshot> RedoStack;
		FClipboard Clipboard;
		bool bTrackHistory = true;
	};

	/** Cook 前校验输入与报告。 */
	struct CIRROVA_API FCirrovaPreCookInput
	{
		FCirrovaAuthoringSnapshot Snapshot;
		FString AssetPath;
		TArray<FString> BehaviorClassPaths;
		TArray<FSoftObjectPath> SoftReferences;
		TArray<FString> ExtraSerializedJson;
	};

	struct CIRROVA_API FCirrovaPreCookReport
	{
		bool bPassed = false;
		uint64 CanonicalHash = 0;
		TArray<FName> CheckedCategories;
		TArray<FCirrovaAuthoringDiagnostic> Diagnostics;

		bool HasErrors() const { return Diagnostics::HasError(Diagnostics); }
		FString Describe() const;
	};

	CIRROVA_API FCirrovaPreCookReport ValidateSnapshotForCook(const FCirrovaPreCookInput& Input);
	CIRROVA_API FCirrovaPreCookReport ValidateDefinitionForCook(
		const UCirrovaVehicleDefinition* Definition,
		const TArray<FString>& BehaviorClassPaths = TArray<FString>(),
		const TArray<FSoftObjectPath>& SoftReferences = TArray<FSoftObjectPath>()
	);

	/** 扫描规范序列化文本中的 PT 指针/编辑器图节点禁用引用。 */
	CIRROVA_API bool ScanForbiddenRuntimeReferences(
		const FString& Text,
		TArray<FCirrovaAuthoringDiagnostic>& OutDiagnostics
	);

	/** 递归检查 USTRUCT/UCLASS 属性类型名是否含 PT/编辑器图节点类型（禁止把运行时指针写入规范数据）。 */
	CIRROVA_API bool FindForbiddenSerializedProperties(const UStruct* Struct, TArray<FString>& OutPropertyPaths);
}

/** 规范快照 JSON 传输对象：字段与 FCirrovaAuthoringSnapshot 一一对应，不含编辑器状态。 */
USTRUCT()
struct CIRROVA_API FCirrovaAuthoringSnapshotJson
{
	GENERATED_BODY()

	/** 规范快照 JSON 版本；反序列化仅接受当前版本 3。 */
	UPROPERTY()
	int32 SnapshotVersion = 3;

	UPROPERTY()
	FCirrovaModuleGraphDocument ModuleGraph;

	UPROPERTY()
	TArray<FCirrovaModuleNodeOverride> ModuleNodeOverrides;

	UPROPERTY()
	TArray<FCirrovaInputContractEntry> InputContract;
};

/** 规范快照扩展段传输对象：仅包含节点覆盖与输入契约。 */
USTRUCT()
struct CIRROVA_API FCirrovaAuthoringSnapshotExtJson
{
	GENERATED_BODY()

	UPROPERTY()
	TArray<FCirrovaModuleNodeOverride> ModuleNodeOverrides;

	UPROPERTY()
	TArray<FCirrovaInputContractEntry> InputContract;
};
