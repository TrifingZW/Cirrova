#pragma once

#include "CoreMinimal.h"
#include "CirrovaInputContract.h"
#include "Types/SlateEnums.h"
#include "Widgets/DeclarativeSyntaxSupport.h"
#include "Widgets/SCompoundWidget.h"

class FActiveTimerHandle;
class FCirrovaEditorController;
class ITableRow;
class SErrorText;
class SSearchBox;
class STableViewBase;
class STextBlock;
template <typename ItemType> class SListView;

/** 输入契约列表行：保存条目索引与生成行时的展示副本。 */
struct FCirrovaInputContractRow
{
	int32 EntryIndex = INDEX_NONE;
	FCirrovaInputContractEntry Entry;
};

/** 输入契约面板：可搜索、可折叠卡片编辑，条目可拖入载具图或端口。 */
class SCirrovaInputContractPanel final : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SCirrovaInputContractPanel) {}
		SLATE_ARGUMENT(TSharedPtr<FCirrovaEditorController>, Controller)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);
	virtual ~SCirrovaInputContractPanel();

private:
	void HandleChanged();
	void RequestRefresh();
	EActiveTimerReturnType HandleDeferredRefresh(double InCurrentTime, float InDeltaTime);
	void RefreshFromSnapshot();
	void RebuildEntries();
	void HandleSearchChanged(const FText& NewText);
	void SetAllExpanded(bool bExpanded);
	bool IsEntryExpanded(FName EntryName) const;
	void SetEntryExpanded(FName EntryName, bool bExpanded);
	TSharedRef<ITableRow> GenerateRow(
		TSharedPtr<FCirrovaInputContractRow> Item,
		const TSharedRef<STableViewBase>& OwnerTable);
	TSharedRef<SWidget> BuildEntryCard(const FCirrovaInputContractRow& Row);
	void ApplyEntries();
	void HandleAddClicked();
	void UpdateErrorText();

	TSharedPtr<FCirrovaEditorController> Controller;
	TSharedPtr<SListView<TSharedPtr<FCirrovaInputContractRow>>> ListView;
	TSharedPtr<SSearchBox> SearchBox;
	TSharedPtr<STextBlock> EmptyText;
	TSharedPtr<SErrorText> ErrorText;
	TArray<TSharedPtr<FCirrovaInputContractRow>> Rows;
	TArray<FCirrovaInputContractEntry> WorkingEntries;
	TArray<TSharedPtr<FString>> TypeOptions;
	TMap<FName, bool> ExpandedStates;
	FString SearchText;
	FString LocalErrorText;
	TWeakPtr<FActiveTimerHandle> RefreshTimer;
	bool bRefreshPending = false;
	bool bUpdatingUi = false;
};
