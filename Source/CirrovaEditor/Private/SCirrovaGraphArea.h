#pragma once

#include "CoreMinimal.h"
#include "GraphEditor.h"
#include "Widgets/DeclarativeSyntaxSupport.h"
#include "Widgets/SCompoundWidget.h"

class FCirrovaEditorController;
class UCirrovaModuleGraphEdGraph;
class UEdGraph;
class UEdGraphNode;
class UEdGraphPin;

/** 图区：原生 SGraphEditor 投影视图，负责选择、布局、视图状态同步与节点创建菜单。 */
class SCirrovaGraphArea final : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SCirrovaGraphArea) {}
		SLATE_ARGUMENT(TSharedPtr<FCirrovaEditorController>, Controller)
		SLATE_ARGUMENT(TSharedPtr<FUICommandList>, ToolkitCommands)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);
	virtual ~SCirrovaGraphArea();

private:
	FGraphAppearanceInfo BuildAppearanceInfo() const;

	void HandleChanged();
	void HandleValidationChanged();
	void HandleSelectionChanged();
	void HandleFocusRequested();
	void HandleZoomToFitRequested();

	void HandleGraphSelectionChanged(const FGraphPanelSelectionSet& SelectionSet);
	void HandleGraphNodeDoubleClicked(UEdGraphNode* Node);
	void HandleGraphDoubleClicked();
	FActionMenuContent HandleCreateActionMenuAtLocation(
		UEdGraph* InGraph,
		const FVector2f& GraphPosition,
		const TArray<UEdGraphPin*>& DragFromPins,
		bool bAutoExpand,
		SGraphEditor::FActionMenuClosed OnMenuClosed);

	void ScheduleGraphRebuild();
	void RebuildGraphFromController();
	void SyncSelectionFromController();
	void CommitGraphNodePositions();
	void ApplyViewStateFromController();
	void SyncViewStateToController();
	void FocusSelection();

	void OpenCreateMenuAtViewCenter();
	EActiveTimerReturnType HandleActiveTimer(double InCurrentTime, float InDeltaTime);

	TSharedPtr<FCirrovaEditorController> Controller;
	TSharedPtr<FUICommandList> ToolkitCommands;
	TSharedPtr<SGraphEditor> GraphEditor;
	UCirrovaModuleGraphEdGraph* Graph = nullptr;

	bool bSyncingSelection = false;
	bool bCommittingPositions = false;
	bool bPendingRebuild = false;
	bool bFirstTickDone = false;
};
