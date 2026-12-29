#pragma once

#include "CoreMinimal.h"
#include "Widgets/SCompoundWidget.h"
#include "CirrovaAuthoring.h"

class UCirrovaVehicleDefinition;
class UCirrovaVehicleComponent;
class FCirrovaEditorGraphController;
class FUICommandList;
class SEditableTextBox;
template<typename ItemType> class SListView;

/**
 * Cirrova 可停靠编写面板（资产编辑视图）。
 *
 * 只调用 Runtime 的 FCirrovaAuthoringSession / ValidateModuleGraphForHost / SuggestConnections /
 * BuildInspectionText / PreviewLegacyVehicleImport / SaveLegacyImportExplicit 等入口；
 * 不复制校验规则或运行时数据格式。预览与编辑在用户点击显式按钮前不写盘、不改原车资产。
 */
class SCirrovaAuthoringPanel : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SCirrovaAuthoringPanel) {}
		SLATE_ARGUMENT(UCirrovaVehicleDefinition*, Definition)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);

	/** 切换当前编辑的定义资产（内容浏览器/AssetTypeActions 打开）。 */
	void SetDefinition(UCirrovaVehicleDefinition* InDefinition);

	virtual bool SupportsKeyboardFocus() const override { return true; }
	virtual FReply OnKeyDown(const FGeometry& MyGeometry, const FKeyEvent& InKeyEvent) override;
	virtual FReply OnMouseButtonDown(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent) override;

private:
	TSharedRef<SWidget> BuildToolbar();
	TSharedRef<SWidget> BuildModuleLibraryPane();
	TSharedRef<SWidget> BuildGraphEditPane();
	TSharedRef<SWidget> BuildInspectionPane();
	TSharedRef<SWidget> BuildLegacyImportPane();

	TSharedRef<ITableRow> OnGenerateRow(TSharedPtr<FString> Item, const TSharedRef<STableViewBase>& OwnerTable) const;
	void OnModuleSelectionChanged(TSharedPtr<FString> Item, ESelectInfo::Type SelectInfo);
	void OnSuggestionSelectionChanged(TSharedPtr<FString> Item, ESelectInfo::Type SelectInfo);
	void OnDiagnosticSelectionChanged(TSharedPtr<FString> Item, ESelectInfo::Type SelectInfo);

	void MapCommands();
	void RefreshAll();
	void RefreshDiagnostics();
	void RefreshSuggestions();
	void SetStatus(const FString& Message);
	void AppendStatus(const FString& Message);

	void HandleUndo();
	void HandleRedo();
	void HandleCopy();
	void HandlePaste();
	void HandleDelete();
	void HandleValidate();
	void HandleCreateSource();
	void HandleCreateAnchor();
	void HandleCreateModule();
	void HandleCreateEdge();
	void HandleDeleteNode();
	void HandleDeleteEdge();
	void HandleReconnectEdge();
	void HandleRenameRole();
	void HandleSuggestConnections();
	void HandleApplySuggestion();
	void HandleJumpSelectedDiagnostic();
	void HandlePreviewLegacyImport();
	void HandleSaveLegacyExplicit();
	void HandleSaveOpenedAsset();
	void HandleSaveAssetAs();

	FString BuildGraphSummary() const;
	FString GetSelectedModuleDetail() const;
	UCirrovaVehicleComponent* ResolveLegacyComponent() const;
	bool ParseInt(const FText& Text, int64& OutValue) const;
	void WriteCanonicalSnapshotSidecar(const FString& AssetLabel);

	TWeakObjectPtr<UCirrovaVehicleDefinition> DefinitionAsset;
	TSharedPtr<FCirrovaEditorGraphController> Controller;
	TSharedPtr<FUICommandList> CommandList;
	TSharedPtr<SListView<TSharedPtr<FString>>> ModuleListView;
	TSharedPtr<SListView<TSharedPtr<FString>>> SuggestionListView;
	TSharedPtr<SListView<TSharedPtr<FString>>> DiagnosticListView;

	TArray<CirrovaAuthoring::FCirrovaModuleTypeInfo> ModuleTypes;
	TArray<TSharedPtr<FString>> ModuleItems;
	TArray<TSharedPtr<FString>> SuggestionItems;
	TArray<TSharedPtr<FString>> DiagnosticItems;
	TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> SuggestionData;
	TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic> DiagnosticData;
	TSharedPtr<CirrovaAuthoring::FCirrovaLegacyImportPreview> LegacyPreview;

	int32 SelectedModuleIndex = INDEX_NONE;
	int32 SelectedSuggestionIndex = INDEX_NONE;
	int32 SelectedDiagnosticIndex = INDEX_NONE;

	FText StatusText;
	FText ModuleDetailText;
	FText GraphText;
	FText InspectionText;
	FText DiagnosticSummaryText;
	FText LegacyReportText;
	FText JumpStatusText;
	FText LegacyPathText;

	FText ChannelInputText;
	FText AnchorInputText;
	FText NodeIdsInputText;
	FText NodeIdInputText;
	FText EdgeIdInputText;
	FText SourceNodeInputText;
	FText SourcePortInputText;
	FText TargetNodeInputText;
	FText TargetPortInputText;
	FText NewSourceNodeInputText;
	FText NewSourcePortInputText;
	FText NewTargetNodeInputText;
	FText NewTargetPortInputText;
	FText OldRoleInputText;
	FText NewRoleInputText;
	FText SavePathInputText;
	FText SaveNameInputText;
	FText ImportDirectoryInputText;
};
