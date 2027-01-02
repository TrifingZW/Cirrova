#pragma once

#include "CoreMinimal.h"
#include "CirrovaInputContract.h"
#include "CirrovaModule.h"
#include "CirrovaModuleClassCatalog.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaRoleContract.h"
#include "CirrovaVehicleDefinition.h"
#include "UObject/StrongObjectPtr.h"

#include "CirrovaAuthoring.generated.h"

/**
 * 编辑器与 Cook 校验共用的纯 C++ 编写层。
 *
 * 模块类型信息来自模块类 CDO 与物理策略反射；图编辑会话操作 UCirrovaModuleGraph 实例；
 * 本层不依赖编辑器模块，可在无头测试和 Cook 检查中复用。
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

	/** 端口类型信息：方向、类型域、容量与文本描述（不依赖颜色）。 */
	struct CIRROVA_API FCirrovaPortTypeInfo
	{
		FName Name;
		CirrovaSimulation::EDomain Domain = CirrovaSimulation::EDomain::SignalScalar;
		CirrovaSimulation::EDirection Direction = CirrovaSimulation::EDirection::Input;
		int32 MaxConnections = 1;
		bool bRequiredByMode = false;
		bool bForbiddenByMode = false;
		FString DirectionText;
		FString DomainText;
		FString UnitText;
		FString Semantics;

		FString Describe() const;
	};

	/** 反射参数类型信息：来自模块实例或物理策略的 UPROPERTY。 */
	struct CIRROVA_API FCirrovaParameterTypeInfo
	{
		FName Name;
		FText DisplayName;
		FString Category;
		FString TypeName;
		FString DefaultText;
		FString MinText;
		FString MaxText;
		float DefaultValue = 0.0f;
		float MinValue = 0.0f;
		float MaxValue = 0.0f;
		bool bHasRange = false;
		bool bExclusiveMin = false;
		bool bExclusiveMax = false;
		FString Unit;
		FString Description;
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

	/** 模块类声明的角色槽信息。 */
	struct CIRROVA_API FCirrovaRoleSlotTypeInfo
	{
		FName SlotName;
		ECirrovaRoleType RoleType = ECirrovaRoleType::Module;
		FString RoleTypeText;
		FText DisplayName;
		FText Description;
		TArray<FName> FieldKeys;

		FString Describe() const;
	};

	/** 模块类型信息：从模块类 CDO 与物理策略类反射生成。 */
	struct CIRROVA_API FCirrovaModuleTypeInfo
	{
		FName TypeId;
		FName Category;
		FText DisplayName;
		FText Description;
		FSoftClassPath ModuleClassPath;
		FSoftClassPath PhysicsStrategyClassPath;
		FString SourcePath;
		TArray<FCirrovaPortTypeInfo> Ports;
		TArray<FCirrovaParameterTypeInfo> Parameters;
		TArray<FCirrovaOutputTypeInfo> Outputs;
		TArray<FCirrovaRoleSlotTypeInfo> RoleSlots;
		bool bHasPhysicsStrategy = false;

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

	CIRROVA_API FString DescribeExecutionClass(CirrovaSimulation::EExecutionClass Class);
	CIRROVA_API FString DescribeDomain(CirrovaSimulation::EDomain Domain);
	CIRROVA_API FString DescribeDirection(CirrovaSimulation::EDirection Direction);
	CIRROVA_API FString DescribeOutputUnit(ECirrovaOutputUnit Unit);
	CIRROVA_API FString DescribeSamplePhase(ECirrovaSamplePhase Phase);
	CIRROVA_API FString DescribeHostCapabilities(uint64 Capabilities);
	CIRROVA_API FString DescribeGameplayCapabilities(uint32 Capabilities);
	CIRROVA_API FCirrovaModuleTypeInfo BuildModuleTypeInfo(UClass* ModuleClass);
	CIRROVA_API FCirrovaModuleTypeInfo BuildModuleTypeInfo(FName TypeId);
	CIRROVA_API TArray<FCirrovaModuleTypeInfo> GetModuleLibrary();
	CIRROVA_API FCirrovaTypeCatalog BuildTypeCatalog();

	/** 模块图结构校验结果。 */
	struct CIRROVA_API FCirrovaModuleGraphValidationResult
	{
		bool bValid = false;
		TArray<FCirrovaAuthoringDiagnostic> Diagnostics;

		bool HasErrors() const { return Diagnostics::HasError(Diagnostics); }
		FString Describe() const;
	};

	/** 校验模块图结构、模块契约、端口/边与角色绑定。 */
	CIRROVA_API FCirrovaModuleGraphValidationResult ValidateModuleGraphForHost(
		const UCirrovaModuleGraph* ModuleGraph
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

	/** 连接建议：源可为输入源或模块输出端口，目标为同域兼容输入端口。 */
	CIRROVA_API TArray<FCirrovaConnectionSuggestion> SuggestModuleConnections(
		const UCirrovaModuleGraph* ModuleGraph,
		int64 SourceNodeId,
		FName SourcePort
	);

	/**
	 * 编写快照：拥有模块图的独立副本（含模块实例子对象），并携带输入契约。
	 * 拷贝构造/赋值会深拷贝模块图，使撤销栈与编辑候选互不影响。
	 */
	struct CIRROVA_API FCirrovaAuthoringSnapshot
	{
		FCirrovaAuthoringSnapshot();
		FCirrovaAuthoringSnapshot(const FCirrovaAuthoringSnapshot& Other);
		FCirrovaAuthoringSnapshot(FCirrovaAuthoringSnapshot&& Other) noexcept;
		FCirrovaAuthoringSnapshot& operator=(const FCirrovaAuthoringSnapshot& Other);
		FCirrovaAuthoringSnapshot& operator=(FCirrovaAuthoringSnapshot&& Other) noexcept;
		~FCirrovaAuthoringSnapshot();

		/** 只读模块图视图；始终指向本快照持有的图对象。 */
		const UCirrovaModuleGraph* ModuleGraph = nullptr;

		TArray<FCirrovaInputContractEntry> InputContract;

		const UCirrovaModuleGraph* GetModuleGraph() const { return ModuleGraph; }
		UCirrovaModuleGraph* GetMutableModuleGraph() const;
		/** 接管图对象所有权并同步只读视图。 */
		void SetModuleGraph(UCirrovaModuleGraph* NewGraph);

	private:
		TStrongObjectPtr<UCirrovaModuleGraph> ModuleGraphStorage;
		void SyncGraphPointer();
	};

	CIRROVA_API FCirrovaAuthoringSnapshot CaptureDefinitionSnapshot(const UCirrovaVehicleDefinition* Definition);
	CIRROVA_API void ApplySnapshotToDefinition(const FCirrovaAuthoringSnapshot& Snapshot, UCirrovaVehicleDefinition* Definition);
	CIRROVA_API uint64 ComputeSnapshotHash(const FCirrovaAuthoringSnapshot& Snapshot);
	CIRROVA_API bool SerializeSnapshotCanonical(const FCirrovaAuthoringSnapshot& Snapshot, FString& OutText, FString& OutError);
	/** 完整定义规范快照 JSON 往返；模块图以规范 JSON 文本嵌入。 */
	CIRROVA_API bool SerializeSnapshotToJson(const FCirrovaAuthoringSnapshot& Snapshot, FString& OutJson, FString& OutError);
	CIRROVA_API bool DeserializeSnapshotFromJson(const FString& Json, FCirrovaAuthoringSnapshot& OutSnapshot, FString& OutError);

	/** 编辑器统一校验结果：模块图结构诊断与定义编译诊断合并。 */
	struct CIRROVA_API FCirrovaDefinitionEditorValidation
	{
		FCirrovaModuleGraphValidationResult ModuleGraph;
		TArray<FCirrovaAuthoringDiagnostic> Diagnostics;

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

	/** 图编辑器检查文本：采用修订、模块类型、提供者->角色->消费者与字段可用性。 */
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

	/** 图编辑会话：操作模块图实例、角色绑定与输入契约，带撤销重做与共用校验。 */
	class CIRROVA_API FCirrovaAuthoringSession
	{
	public:
		FCirrovaAuthoringSession();

		void InitializeFromSnapshot(const FCirrovaAuthoringSnapshot& InSnapshot);
		void InitializeFromDefinition(const UCirrovaVehicleDefinition* Definition);
		/** 从定义重载快照，保留剪贴板；用于编辑器撤销/重做后同步。 */
		void InitializeFromDefinitionPreservingClipboard(const UCirrovaVehicleDefinition* Definition);
		const FCirrovaAuthoringSnapshot& GetSnapshot() const { return Snapshot; }
		FCirrovaAuthoringSnapshot GetWorkingSnapshot() const { return Snapshot; }
		const UCirrovaModuleGraph* GetModuleGraph() const { return Snapshot.GetModuleGraph(); }
		void SetTrackHistory(bool bEnabled) { bTrackHistory = bEnabled; }
		bool IsTrackingHistory() const { return bTrackHistory; }

		FCirrovaModuleGraphValidationResult ValidateGraph() const;
		FCirrovaDefinitionEditorValidation ValidateAll() const;
		const TArray<FCirrovaAuthoringDiagnostic>& GetLastDiagnostics() const { return LastDiagnostics; }

		bool CreateSource(FName Channel, int64 PreferredId = 0, int64* OutCreatedId = nullptr);
		bool CreateModule(
			UClass* ModuleClass,
			int64 PreferredId = 0,
			const FTransform& LocalTransform = FTransform::Identity,
			int64* OutCreatedId = nullptr
		);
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
		bool SetModuleClass(int64 ModuleId, UClass* ModuleClass);
		bool SetModuleParameter(int64 ModuleId, FName Parameter, float Value);
		bool SetModuleParameterText(int64 ModuleId, FName Parameter, const FString& ValueText);
		bool ResetModuleParameter(int64 ModuleId, FName Parameter);
		/** 设置模块角色槽绑定；RoleName 为空时移除绑定并回退默认角色名。 */
		bool SetModuleRoleName(int64 ModuleId, FName SlotName, FName RoleName);
		bool SetInputContract(const TArray<FCirrovaInputContractEntry>& Entries);
		bool AddInputContractEntry(const FCirrovaInputContractEntry& Entry);
		bool RemoveInputContractEntry(FName Name);
		bool RenameInputContractEntry(FName OldName, FName NewName);
		bool RenameChannel(FName OldChannel, FName NewChannel);

		bool CopyNodes(const TArray<int64>& NodeIds);
		TArray<int64> PasteClipboard();
		int32 GetClipboardNodeCount() const { return Clipboard.NodeCount; }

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
		struct FClipboard
		{
			FString GraphJson;
			int32 NodeCount = 0;
		};

		int64 NextNodeId() const;
		int64 NextEdgeId() const;
		bool CommitCandidate(const FCirrovaAuthoringSnapshot& Candidate, bool bRequireValid);
		bool RenameChannelInternal(FName OldChannel, FName NewChannel);
		bool NodeExists(int64 NodeId) const;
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

/** 规范快照 JSON 传输对象：仅包含快照版本、模块图 JSON 与输入契约。 */
USTRUCT()
struct CIRROVA_API FCirrovaAuthoringSnapshotJson
{
	GENERATED_BODY()

	/** 规范快照 JSON 版本；反序列化仅接受当前版本 4。 */
	UPROPERTY()
	int32 SnapshotVersion = 4;

	UPROPERTY()
	FString ModuleGraphJson;

	UPROPERTY()
	TArray<FCirrovaInputContractEntry> InputContract;
};
