#pragma once

#include "CoreMinimal.h"
#include "CirrovaAuthoring.h"
#include "CirrovaEditorTypes.h"
#include "CirrovaGraphLayout.h"
#include "CirrovaInputContract.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleGraphEdGraph.h"
#include "CirrovaModuleParameterValue.h"
#include "Delegates/Delegate.h"
#include "UObject/StrongObjectPtr.h"

class UCirrovaVehicleDefinition;

/** 载具资产编辑器控制器：会话、事务、布局数据、校验、选择与面板操作入口。 */
class FCirrovaEditorController
{
public:
	explicit FCirrovaEditorController(UCirrovaVehicleDefinition* InDefinition);
	~FCirrovaEditorController();

	void RefreshFromDefinition();
	/** 属性面板直接编辑资产后重新从资产同步会话，保留选择与视图。 */
	void SyncFromDefinition();
	void RefreshDerived();
	void Validate();

	UCirrovaVehicleDefinition* GetDefinition() const;
	CirrovaAuthoring::FCirrovaAuthoringSession& GetSession();
	const CirrovaAuthoring::FCirrovaAuthoringSession& GetSession() const;
	const CirrovaAuthoring::FCirrovaAuthoringSnapshot& GetSnapshot() const;

	const CirrovaAuthoring::FCirrovaDefinitionEditorValidation& GetValidation() const;
	const TArray<CirrovaAuthoring::FCirrovaModuleTypeInfo>& GetModuleLibrary() const;
	const CirrovaAuthoring::FCirrovaModuleTypeInfo* FindModuleType(FName TypeId) const;

	const FCirrovaEditorSelection& GetSelection() const;
	const TArray<FCirrovaEditorSelection>& GetSelected() const;
	void SetSelection(const FCirrovaEditorSelection& Selection);
	void AddSelection(const FCirrovaEditorSelection& Selection);
	void ClearSelection();
	bool IsSelected(const FCirrovaEditorSelection& Selection) const;

	void GetViewState(float& OutZoom, FVector2D& OutPan) const;
	void SetViewState(float Zoom, FVector2D Pan);
	FVector2D GetNodePosition(int64 StableId) const;
	/** 单事务提交多个节点位置（多选拖动与批量移动）。 */
	bool SetNodePlacements(const TArray<TPair<int64, FVector2D>>& Positions);
	/** 为新建节点挑选不与现有节点重叠的图坐标（以当前布局中心为锚点）。 */
	FVector2D SuggestNodePosition(const FVector2D& NodeSize) const;
	/** 从期望位置开始躲避现有节点，返回不重叠的位置。 */
	FVector2D AvoidNodeOverlap(const FVector2D& DesiredPosition, const FVector2D& NodeSize) const;
	void ResetLayout();
	const FCirrovaGraphLayout& GetLayout() const;

	/** 获取（必要时创建）EdGraph 编辑器投影；生命周期由控制器持有。 */
	UCirrovaModuleGraphEdGraph* GetGraph();
	/** 选择图中的全部节点（输入源与模块）。 */
	void SelectAllNodes();

	bool CreateModuleAt(FName TypeId, const FVector2D& GraphPos);
	/** 在指定位置创建输入源节点并连接到目标输入端口（单事务，失败时回滚会话）。 */
	bool CreateInputContractSourceConnectedAt(
		FName Channel,
		const FVector2D& SourceGraphPos,
		int64 TargetNodeId,
		FName TargetPort
	);
	bool CreateConnection(int64 SourceNodeId, FName SourcePort, int64 TargetNodeId, FName TargetPort);
	bool DeleteSelection();
	bool DeleteNode(int64 NodeId);
	bool DeleteEdge(int64 EdgeId);
	bool DisconnectNodeEdges(int64 NodeId);
	bool CopySelection();
	bool Paste();
	bool ReconnectEdge(int64 EdgeId, int64 NewSourceNodeId, FName NewSourcePort, int64 NewTargetNodeId, FName NewTargetPort);
	TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> GetConnectionSuggestions(int64 SourceNodeId, FName SourcePort) const;
	/** 以指定输出端口为源的建议；ExcludedEdgeId>0 时先假定该边已移除再评估（供端口重连使用）。 */
	TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> GetConnectionSuggestionsExcludingEdge(
		int64 SourceNodeId,
		FName SourcePort,
		int64 ExcludedEdgeId) const;

	bool SetSourceChannel(int64 SourceId, FName Channel);
	bool SetModuleEnabled(int64 ModuleId, bool bEnabled);
	bool SetModuleTransform(int64 ModuleId, const FTransform& LocalTransform);
	bool SetModuleTypedParameter(int64 ModuleId, FName Parameter, const FCirrovaParameterValue& Value);
	bool ResetModuleParameter(int64 ModuleId, FName Parameter);
	bool SetModuleDefinitionRef(int64 ModuleId, const FCirrovaModuleDefinitionRef& Definition);
	bool SetModuleRoleName(int64 ModuleId, FName SlotName, FName RoleName);

	bool SetInputContract(const TArray<FCirrovaInputContractEntry>& Entries);
	bool RenameInputContractEntry(FName OldName, FName NewName);
	/** 在指定图坐标创建输入契约 Source；通道必须存在于 InputContract，已存在同通道 Source 时选中并返回 false。 */
	bool CreateInputContractSourceAt(FName Channel, const FVector2D& GraphPos);

	/** 为空定义资产生成默认四轮模块图（车体、发动机、车轴、四个车轮、输入源与连线）。 */
	bool InitializeDefaultDefinition();

	/** 定义资产是否不含任何模块、输入源或连接。 */
	bool IsDefinitionEmpty() const;

	bool JumpToDiagnostic(const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic);
	FString GetLastErrorText() const;

	bool ExecuteEdit(const FText& TransactionName, TFunction<bool()> EditFunc);

	FSimpleMulticastDelegate OnChanged;
	FSimpleMulticastDelegate OnSelectionChanged;
	/** 资产被外部重载或会话整体同步时广播（保持诊断等面板的刷新订阅）。 */
	FSimpleMulticastDelegate OnActiveGraphChanged;
	FSimpleMulticastDelegate OnValidationChanged;
	FSimpleMulticastDelegate OnFocusRequested;
	FSimpleMulticastDelegate OnZoomToFitRequested;
	/** 请求图区打开节点创建菜单。 */
	FSimpleMulticastDelegate OnCreateNodeRequested;
	FSimpleMulticastDelegate OnJumpRequested;
	/** 双击节点/边时请求激活检查器并聚焦首个可编辑项。 */
	FSimpleMulticastDelegate OnInspectorFocusRequested;

	void RequestFocusSelection();
	void RequestZoomToFit();
	void RequestCreateNode();
	void RequestInspectorFocus();
	const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget& GetLastJumpTarget() const;

private:
	static FCirrovaEditorSelection MakeSelection(ECirrovaSelectionKind Kind, int64 Id);

	void RebuildLayout();
	void HandleModuleCatalogChanged();
	TArray<int64> CollectNodeIds() const;
	TMap<int64, FVector2D> ComputeAutoLayoutPositions() const;

	const FCirrovaGraphViewState* GetEditorViewState() const;
	FCirrovaGraphViewState* GetMutableEditorViewState() const;
	void WriteEditorPlacement(int64 StableId, const FVector2D& Position);
	void RemoveEditorPlacement(int64 StableId);

	bool NodeExists(int64 NodeId) const;
	bool EdgeExists(int64 EdgeId) const;
	ECirrovaSelectionKind FindNodeSelectionKind(int64 NodeId) const;
	bool SelectionExists(const FCirrovaEditorSelection& Item) const;
	void PruneSelection();
	void ApplySelectionList(const TArray<FCirrovaEditorSelection>& Items);

	FString JoinLastDiagnostics() const;

	TWeakObjectPtr<UCirrovaVehicleDefinition> Definition;
	CirrovaAuthoring::FCirrovaAuthoringSession Session;
	FCirrovaEditorSelection Selection;
	TArray<FCirrovaEditorSelection> Selected;
	CirrovaAuthoring::FCirrovaDefinitionEditorValidation Validation;
	TArray<CirrovaAuthoring::FCirrovaModuleTypeInfo> ModuleLibrary;
	FCirrovaGraphLayout Layout;
	TStrongObjectPtr<UCirrovaModuleGraphEdGraph> Graph;
	CirrovaAuthoring::FCirrovaDiagnosticJumpTarget LastJumpTarget;
	FString LastErrorText;
	TMap<int64, FVector2D> RuntimePositions;
	FDelegateHandle CatalogChangedHandle;
};
