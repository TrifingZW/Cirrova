#pragma once

#include "CoreMinimal.h"
#include "CirrovaAuthoring.h"
#include "CirrovaEditorTypes.h"
#include "GraphEditorDragDropAction.h"
#include "Input/DragAndDrop.h"
#include "Types/SlateEnums.h"
#include "Widgets/DeclarativeSyntaxSupport.h"
#include "Widgets/SCompoundWidget.h"

class FCirrovaEditorController;
class ITableRow;
class STableViewBase;
class SSearchBox;
class UEdGraph;
class UEdGraphSchema;
template <typename ItemType> class STreeView;
struct FCirrovaPaletteTreeItem;

/** 节点库拖放载荷：携带输入契约通道或模块类型。 */
class FCirrovaPaletteDragDropOp : public FGraphEditorDragDropAction
{
public:
	DRAG_DROP_OPERATOR_TYPE(FCirrovaPaletteDragDropOp, FGraphEditorDragDropAction)

	bool bInputContract = false;
	FName TypeId;
	FName ContractChannel;

	static TSharedRef<FCirrovaPaletteDragDropOp> New(
		bool bInInputContract,
		FName InTypeId,
		FName InContractChannel = NAME_None
	);

	virtual bool IsSupportedBySchema(const UEdGraphSchema* Schema) const override;
	virtual FReply DroppedOnPanel(
		const TSharedRef<SWidget>& Panel,
		const FVector2f& ScreenPosition,
		const FVector2f& GraphPosition,
		UEdGraph& Graph
	) override;
	virtual FReply DroppedOnPin(const FVector2f& ScreenPosition, const FVector2f& GraphPosition) override;
};

/** 节点库：以分类树列出输入契约输入源与模块（按中文领域分类分组），可拖拽/双击/加号创建节点。 */
class SCirrovaNodePalette final : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SCirrovaNodePalette) {}
		SLATE_ARGUMENT(TSharedPtr<FCirrovaEditorController>, Controller)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);
	virtual ~SCirrovaNodePalette();

private:
	void HandleControllerChanged();
	void HandleSearchTextChanged(const FText& NewText);
	void RebuildTree();
	void HandleGetTreeChildren(
		TSharedPtr<FCirrovaPaletteTreeItem> Item,
		TArray<TSharedPtr<FCirrovaPaletteTreeItem>>& OutChildren);
	TSharedRef<ITableRow> GenerateTreeRow(
		TSharedPtr<FCirrovaPaletteTreeItem> Item,
		const TSharedRef<STableViewBase>& OwnerTable);
	void HandleTreeRowDoubleClicked(TSharedPtr<FCirrovaPaletteTreeItem> Item);
	void HandleTreeExpansionChanged(TSharedPtr<FCirrovaPaletteTreeItem> Item, bool bExpanded);
	void AddTreeItemAtCenter(const FCirrovaPaletteTreeItem& Item);

	TSharedPtr<FCirrovaEditorController> Controller;
	TSharedPtr<SSearchBox> SearchBox;
	TSharedPtr<STreeView<TSharedPtr<FCirrovaPaletteTreeItem>>> TreeView;
	TArray<TSharedPtr<FCirrovaPaletteTreeItem>> TreeItems;
	TMap<FString, bool> CategoryExpansionStates;
	FString SearchText;
	bool bSuppressTreeExpansionTracking = false;
};
