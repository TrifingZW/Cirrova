#include "SCirrovaGraphArea.h"

#include "CirrovaEditorController.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleGraphEdGraph.h"
#include "CirrovaModuleGraphNode.h"
#include "EdGraph/EdGraph.h"
#include "EdGraph/EdGraphNode.h"
#include "EdGraph/EdGraphPin.h"
#include "Framework/Application/SlateApplication.h"
#include "Framework/Notifications/NotificationManager.h"
#include "Layout/WidgetPath.h"
#include "SGraphEditorActionMenu.h"
#include "Widgets/Notifications/SNotificationList.h"

namespace
{
	constexpr float ActiveTimerInterval = 0.1f;
	constexpr double PositionCommitThreshold = 0.5;
	constexpr float ZoomCommitThreshold = 0.01f;
	constexpr double PanCommitThreshold = 0.5;
	constexpr float NotificationDuration = 3.5f;
}

void SCirrovaGraphArea::Construct(const FArguments& InArgs)
{
	Controller = InArgs._Controller;
	ToolkitCommands = InArgs._ToolkitCommands;

	if (Controller.IsValid())
	{
		Graph = Controller->GetGraph();
		if (Graph)
		{
			Graph->RebuildFromController();
		}
	}

	SGraphEditor::FGraphEditorEvents Events;
	Events.OnSelectionChanged.BindSP(this, &SCirrovaGraphArea::HandleGraphSelectionChanged);
	Events.OnNodeDoubleClicked.BindSP(this, &SCirrovaGraphArea::HandleGraphNodeDoubleClicked);
	Events.OnDoubleClicked.BindSP(this, &SCirrovaGraphArea::HandleGraphDoubleClicked);
	Events.OnCreateActionMenuAtLocation.BindSP(this, &SCirrovaGraphArea::HandleCreateActionMenuAtLocation);

	ChildSlot
	[
		SAssignNew(GraphEditor, SGraphEditor)
		.GraphToEdit(Graph)
		.AdditionalCommands(ToolkitCommands)
		.IsEditable(true)
		.ShowGraphStateOverlay(false)
		.AllowConnectionSlicing(true)
		.GraphEvents(Events)
		.Appearance_Lambda([this]()
		{
			return BuildAppearanceInfo();
		})
	];

	if (Controller.IsValid())
	{
		Controller->OnChanged.AddSP(this, &SCirrovaGraphArea::HandleChanged);
		Controller->OnValidationChanged.AddSP(this, &SCirrovaGraphArea::HandleValidationChanged);
		Controller->OnSelectionChanged.AddSP(this, &SCirrovaGraphArea::HandleSelectionChanged);
		Controller->OnFocusRequested.AddSP(this, &SCirrovaGraphArea::HandleFocusRequested);
		Controller->OnZoomToFitRequested.AddSP(this, &SCirrovaGraphArea::HandleZoomToFitRequested);
		Controller->OnCreateNodeRequested.AddSP(this, &SCirrovaGraphArea::OpenCreateMenuAtViewCenter);
	}

	if (Graph)
	{
		Graph->OnMessage = [](const FString& Message)
		{
			if (Message.IsEmpty())
			{
				return;
			}
			FNotificationInfo Info(FText::FromString(Message));
			Info.ExpireDuration = NotificationDuration;
			FSlateNotificationManager::Get().AddNotification(Info);
		};
	}

	RegisterActiveTimer(
		ActiveTimerInterval,
		FWidgetActiveTimerDelegate::CreateSP(this, &SCirrovaGraphArea::HandleActiveTimer));
}

SCirrovaGraphArea::~SCirrovaGraphArea()
{
	if (Graph)
	{
		Graph->OnMessage = nullptr;
	}
}

FGraphAppearanceInfo SCirrovaGraphArea::BuildAppearanceInfo() const
{
	FGraphAppearanceInfo Appearance;
	Appearance.CornerText = FText::GetEmpty();
	if (!Controller.IsValid())
	{
		return Appearance;
	}
	if (Controller->IsDefinitionEmpty())
	{
		Appearance.InstructionText = NSLOCTEXT("CirrovaGraphArea", "EmptyGraphInstruction",
			"使用工具栏“生成默认四轮模块图”或从节点库拖入节点开始。");
	}
	else if (Controller->GetLayout().GetNodes().IsEmpty())
	{
		Appearance.InstructionText = NSLOCTEXT("CirrovaGraphArea", "NoNodesInstruction",
			"从节点库拖入节点，或右键/双击空白处添加节点。");
	}
	return Appearance;
}

void SCirrovaGraphArea::HandleChanged()
{
	ScheduleGraphRebuild();
}

void SCirrovaGraphArea::HandleValidationChanged()
{
	ScheduleGraphRebuild();
}

void SCirrovaGraphArea::HandleSelectionChanged()
{
	SyncSelectionFromController();
}

void SCirrovaGraphArea::HandleFocusRequested()
{
	FocusSelection();
}

void SCirrovaGraphArea::HandleZoomToFitRequested()
{
	if (GraphEditor.IsValid())
	{
		GraphEditor->ZoomToFit(false);
	}
}

void SCirrovaGraphArea::HandleGraphSelectionChanged(const FGraphPanelSelectionSet& SelectionSet)
{
	if (!Controller.IsValid() || bSyncingSelection)
	{
		return;
	}
	if (Graph && Graph->IsSyncing())
	{
		return;
	}
	TGuardValue<bool> Guard(bSyncingSelection, true);

	TArray<FCirrovaEditorSelection> Keys;
	for (UObject* Object : SelectionSet)
	{
		if (const UCirrovaModuleGraphNode* Node = Cast<UCirrovaModuleGraphNode>(Object))
		{
			Keys.Add(Node->GetSelectionKey());
		}
	}
	if (Keys.IsEmpty())
	{
		Controller->ClearSelection();
		return;
	}
	Controller->ClearSelection();
	for (const FCirrovaEditorSelection& Key : Keys)
	{
		Controller->AddSelection(Key);
	}
}

void SCirrovaGraphArea::HandleGraphNodeDoubleClicked(UEdGraphNode* Node)
{
	if (!Controller.IsValid())
	{
		return;
	}
	const UCirrovaModuleGraphNode* ProjectionNode = Cast<UCirrovaModuleGraphNode>(Node);
	if (!ProjectionNode)
	{
		return;
	}
	Controller->SetSelection(ProjectionNode->GetSelectionKey());
	Controller->RequestInspectorFocus();
}

void SCirrovaGraphArea::HandleGraphDoubleClicked()
{
	OpenCreateMenuAtViewCenter();
}

FActionMenuContent SCirrovaGraphArea::HandleCreateActionMenuAtLocation(
	UEdGraph* InGraph,
	const FVector2f& GraphPosition,
	const TArray<UEdGraphPin*>& DragFromPins,
	const bool bAutoExpand,
	SGraphEditor::FActionMenuClosed OnMenuClosed)
{
	TSharedRef<SGraphEditorActionMenu> Menu = SNew(SGraphEditorActionMenu)
		.GraphObj(InGraph ? InGraph : Graph)
		.NewNodePosition(GraphPosition)
		.DraggedFromPins(DragFromPins)
		.AutoExpandActionMenu(bAutoExpand)
		.OnClosedCallback(OnMenuClosed);
	return FActionMenuContent(Menu, Menu->GetFilterTextBox());
}

void SCirrovaGraphArea::ScheduleGraphRebuild()
{
	bPendingRebuild = true;
}

void SCirrovaGraphArea::RebuildGraphFromController()
{
	if (!Controller.IsValid() || !Graph || !GraphEditor.IsValid())
	{
		return;
	}
	{
		TGuardValue<bool> Guard(bSyncingSelection, true);
		Graph->RebuildFromController();
	}
	SyncSelectionFromController();
	GraphEditor->Invalidate(EInvalidateWidgetReason::Paint);
}

void SCirrovaGraphArea::SyncSelectionFromController()
{
	if (!Controller.IsValid() || !Graph || !GraphEditor.IsValid())
	{
		return;
	}
	if (bSyncingSelection || Graph->IsSyncing())
	{
		return;
	}
	TGuardValue<bool> Guard(bSyncingSelection, true);

	GraphEditor->ClearSelectionSet();
	const FCirrovaEditorSelection Primary = Controller->GetSelection();
	if (Primary.Kind == ECirrovaSelectionKind::ModuleEdge)
	{
		GraphEditor->Invalidate(EInvalidateWidgetReason::Paint);
		return;
	}
	for (const FCirrovaEditorSelection& Item : Controller->GetSelected())
	{
		if (Item.Kind != ECirrovaSelectionKind::ModuleNode && Item.Kind != ECirrovaSelectionKind::SourceNode)
		{
			continue;
		}
		if (UCirrovaModuleGraphNode* Node = Graph->FindNodeByStableId(Item.Id))
		{
			GraphEditor->SetNodeSelection(Node, true);
		}
	}
	GraphEditor->Invalidate(EInvalidateWidgetReason::Paint);
}

void SCirrovaGraphArea::CommitGraphNodePositions()
{
	if (!Controller.IsValid() || !Graph || bSyncingSelection || bCommittingPositions || Graph->IsSyncing())
	{
		return;
	}
	if (FSlateApplication::Get().GetPressedMouseButtons().Num() != 0)
	{
		return;
	}
	TArray<TPair<int64, FVector2D>> Positions;
	for (UEdGraphNode* Node : Graph->Nodes)
	{
		const UCirrovaModuleGraphNode* ProjectionNode = Cast<UCirrovaModuleGraphNode>(Node);
		if (!ProjectionNode)
		{
			continue;
		}
		const FVector2f Current = ProjectionNode->GetPosition();
		const FVector2D Stored = Controller->GetNodePosition(ProjectionNode->StableId);
		if (FMath::Abs(static_cast<double>(Current.X) - Stored.X) <= PositionCommitThreshold
			&& FMath::Abs(static_cast<double>(Current.Y) - Stored.Y) <= PositionCommitThreshold)
		{
			continue;
		}
		Positions.Emplace(ProjectionNode->StableId, FVector2D(Current.X, Current.Y));
	}
	if (Positions.IsEmpty())
	{
		return;
	}
	TGuardValue<bool> Guard(bCommittingPositions, true);
	Controller->SetNodePlacements(Positions);
}

void SCirrovaGraphArea::ApplyViewStateFromController()
{
	if (!Controller.IsValid() || !GraphEditor.IsValid())
	{
		return;
	}
	float Zoom = 1.0f;
	FVector2D Pan = FVector2D::ZeroVector;
	Controller->GetViewState(Zoom, Pan);
	const float SafeZoom = FMath::Max(Zoom, 0.01f);
	const FVector2D ViewOffset(-Pan.X / SafeZoom, -Pan.Y / SafeZoom);
	GraphEditor->SetViewLocation(
		FVector2f(static_cast<float>(ViewOffset.X), static_cast<float>(ViewOffset.Y)),
		SafeZoom);
}

void SCirrovaGraphArea::SyncViewStateToController()
{
	if (!Controller.IsValid() || !GraphEditor.IsValid())
	{
		return;
	}
	FVector2f ViewLocation = FVector2f::ZeroVector;
	float Zoom = 1.0f;
	GraphEditor->GetViewLocation(ViewLocation, Zoom);
	if (!FMath::IsFinite(Zoom) || Zoom <= 0.0f)
	{
		return;
	}
	const FVector2D Pan(
		-static_cast<double>(ViewLocation.X) * Zoom,
		-static_cast<double>(ViewLocation.Y) * Zoom);
	float CurrentZoom = 1.0f;
	FVector2D CurrentPan = FVector2D::ZeroVector;
	Controller->GetViewState(CurrentZoom, CurrentPan);
	if (FMath::Abs(Zoom - CurrentZoom) <= ZoomCommitThreshold
		&& FMath::Abs(Pan.X - CurrentPan.X) <= PanCommitThreshold
		&& FMath::Abs(Pan.Y - CurrentPan.Y) <= PanCommitThreshold)
	{
		return;
	}
	Controller->SetViewState(Zoom, Pan);
}

void SCirrovaGraphArea::FocusSelection()
{
	if (!Controller.IsValid() || !Graph || !GraphEditor.IsValid())
	{
		return;
	}
	const FCirrovaEditorSelection Selection = Controller->GetSelection();
	bool bJumped = false;
	if (Selection.Kind == ECirrovaSelectionKind::ModuleNode || Selection.Kind == ECirrovaSelectionKind::SourceNode)
	{
		if (UCirrovaModuleGraphNode* Node = Graph->FindNodeByStableId(Selection.Id))
		{
			GraphEditor->JumpToNode(Node, false, true);
			bJumped = true;
		}
	}
	else if (Selection.Kind == ECirrovaSelectionKind::ModuleEdge)
	{
		const UCirrovaModuleGraph* ModuleGraph = Controller->GetSnapshot().GetModuleGraph();
		const FCirrovaGraphEdge* Edge = ModuleGraph ? ModuleGraph->Edges.FindByPredicate(
			[Id = Selection.Id](const FCirrovaGraphEdge& Candidate) { return Candidate.StableId == Id; }) : nullptr;
		if (Edge)
		{
			if (UCirrovaModuleGraphNode* SourceNode = Graph->FindNodeByStableId(Edge->Source.NodeId))
			{
				GraphEditor->JumpToNode(SourceNode, false, false);
				bJumped = true;
			}
		}
	}
	if (!bJumped)
	{
		GraphEditor->ZoomToFit(false);
	}
	FSlateApplication::Get().SetKeyboardFocus(GraphEditor, EFocusCause::SetDirectly);
}

void SCirrovaGraphArea::OpenCreateMenuAtViewCenter()
{
	if (!Graph || !GraphEditor.IsValid())
	{
		return;
	}
	TSharedRef<SGraphEditorActionMenu> Menu = SNew(SGraphEditorActionMenu)
		.GraphObj(Graph)
		.NewNodePosition(GraphEditor->GetPasteLocation2f())
		.DraggedFromPins(TArray<UEdGraphPin*>())
		.AutoExpandActionMenu(true);

	const auto Center = GetCachedGeometry().GetAbsolutePositionAtCoordinates(FVector2f(0.5f, 0.5f));
	const FVector2D ScreenPosition(Center.X, Center.Y);
	FWidgetPath WidgetPath;
	FSlateApplication::Get().FindPathToWidget(SharedThis(this), WidgetPath, EVisibility::Visible);
	FSlateApplication::Get().PushMenu(
		SharedThis(this),
		WidgetPath,
		Menu,
		ScreenPosition,
		FPopupTransitionEffect::ContextMenu);
	FSlateApplication::Get().SetKeyboardFocus(Menu->GetFilterTextBox(), EFocusCause::SetDirectly);
}

EActiveTimerReturnType SCirrovaGraphArea::HandleActiveTimer(const double InCurrentTime, const float InDeltaTime)
{
	(void)InCurrentTime;
	(void)InDeltaTime;
	if (!bFirstTickDone)
	{
		bFirstTickDone = true;
		ApplyViewStateFromController();
		SyncSelectionFromController();
	}
	if (FSlateApplication::Get().GetPressedMouseButtons().Num() == 0)
	{
		if (bPendingRebuild)
		{
			bPendingRebuild = false;
			RebuildGraphFromController();
		}
		else
		{
			CommitGraphNodePositions();
		}
	}
	SyncViewStateToController();
	return EActiveTimerReturnType::Continue;
}
