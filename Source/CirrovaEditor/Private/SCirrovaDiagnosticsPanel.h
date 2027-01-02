#pragma once

#include "CoreMinimal.h"
#include "CirrovaAuthoring.h"
#include "Widgets/DeclarativeSyntaxSupport.h"
#include "Widgets/SCompoundWidget.h"

class FCirrovaEditorController;
class ITableRow;
class SBox;
class SExpandableArea;
class SImage;
class STableViewBase;
class SSearchBox;
class STextBlock;
template <typename ItemType> class SListView;
template <typename OptionType> class SComboBox;

/** 诊断列表行：保存诊断副本与预格式化文本。 */
struct FCirrovaDiagnosticRow
{
	CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic;
	FString Text;
};

/** 编译结果面板：统一校验结果列表、严重度/文本过滤、模块图摘要与跳转。 */
class SCirrovaDiagnosticsPanel final : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SCirrovaDiagnosticsPanel) {}
		SLATE_ARGUMENT(TSharedPtr<FCirrovaEditorController>, Controller)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);
	virtual ~SCirrovaDiagnosticsPanel();

private:
	void RefreshAll();
	void RebuildRows();
	void UpdateStatus();
	void UpdateSummary();
	void HandleValidationChanged();
	void HandleChanged();
	void HandleActiveGraphChanged();
	void HandleSeverityChanged(TSharedPtr<FString> NewValue, ESelectInfo::Type SelectInfo);
	void HandleSearchChanged(const FText& NewText);
	void HandleRowActivated(TSharedPtr<FCirrovaDiagnosticRow> Item);
	TSharedRef<ITableRow> GenerateRow(TSharedPtr<FCirrovaDiagnosticRow> Item, const TSharedRef<STableViewBase>& OwnerTable);

	TSharedPtr<FCirrovaEditorController> Controller;
	TArray<TSharedPtr<FCirrovaDiagnosticRow>> Rows;
	TSharedPtr<SListView<TSharedPtr<FCirrovaDiagnosticRow>>> ListView;
	TArray<TSharedPtr<FString>> SeverityOptions;
	TSharedPtr<FString> SelectedSeverityOption;
	TSharedPtr<SComboBox<TSharedPtr<FString>>> SeverityCombo;
	TSharedPtr<SSearchBox> SearchBox;
	TSharedPtr<SImage> StatusIcon;
	TSharedPtr<STextBlock> StatusText;
	TSharedPtr<SExpandableArea> SummaryArea;
	TSharedPtr<STextBlock> SummaryText;
	int32 SeverityFilter = 0;
	FString SearchText;
};
