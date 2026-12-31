#pragma once

#include "CoreMinimal.h"
#include "CirrovaEditorTypes.h"
#include "Types/SlateEnums.h"
#include "Widgets/DeclarativeSyntaxSupport.h"
#include "Widgets/SCompoundWidget.h"

class FCirrovaEditorController;
class ITableRow;
class STableViewBase;
template <typename ItemType> class STreeView;

/** 图大纲树项：分组根节点或可选节点。 */
struct FCirrovaOutlineTreeItem
{
	ECirrovaSelectionKind Kind = ECirrovaSelectionKind::None;
	int64 Id = 0;
	FString Display;
	bool bError = false;
	bool bWarning = false;
	bool bIsGroup = false;
	TArray<TSharedPtr<FCirrovaOutlineTreeItem>> Children;
};

/** 图大纲：以分类树列出当前图节点并显示错误/警告图标，点击定位。 */
class SCirrovaGraphOutline final : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SCirrovaGraphOutline) {}
		SLATE_ARGUMENT(TSharedPtr<FCirrovaEditorController>, Controller)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);
	virtual ~SCirrovaGraphOutline();

private:
	void HandleDataChanged();
	void HandleControllerSelectionChanged();
	void RebuildTree();
	void SyncSelection();
	FText GetSummaryText() const;
	TSharedRef<ITableRow> GenerateRow(TSharedPtr<FCirrovaOutlineTreeItem> Item, const TSharedRef<STableViewBase>& OwnerTable);
	void HandleGetChildren(TSharedPtr<FCirrovaOutlineTreeItem> Item, TArray<TSharedPtr<FCirrovaOutlineTreeItem>>& OutChildren);
	void HandleRowSelectionChanged(TSharedPtr<FCirrovaOutlineTreeItem> Item, ESelectInfo::Type SelectInfo);
	void HandleRowClicked(TSharedPtr<FCirrovaOutlineTreeItem> Item);

	TSharedPtr<FCirrovaEditorController> Controller;
	TArray<TSharedPtr<FCirrovaOutlineTreeItem>> RootItems;
	TSharedPtr<FCirrovaOutlineTreeItem> SourceGroup;
	TSharedPtr<FCirrovaOutlineTreeItem> ModuleGroup;
	TSharedPtr<STreeView<TSharedPtr<FCirrovaOutlineTreeItem>>> TreeView;
	bool bSourceGroupExpansionInitialized = false;
	bool bModuleGroupExpansionInitialized = false;
	bool bUpdatingSelection = false;
};
