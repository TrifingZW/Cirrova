#include "CirrovaEditorController.h"

#include "CirrovaDefaultGraph.h"
#include "CirrovaEditorGraphUtils.h"
#include "CirrovaModule.h"
#include "CirrovaModuleClassCatalog.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaSimulationTypes.h"
#include "CirrovaVehicleDefinition.h"
#include "ScopedTransaction.h"

FCirrovaEditorController::FCirrovaEditorController(UCirrovaVehicleDefinition* InDefinition)
	: Definition(InDefinition)
{
	FCirrovaModuleClassCatalog::Get().Refresh();
	RefreshFromDefinition();
}

FCirrovaEditorController::~FCirrovaEditorController()
{
	Graph.Reset();
}

void FCirrovaEditorController::RefreshFromDefinition()
{
	ModuleLibrary = CirrovaAuthoring::GetModuleLibrary();
	LastErrorText.Reset();
	LastJumpTarget = CirrovaAuthoring::FCirrovaDiagnosticJumpTarget();
	Selection = FCirrovaEditorSelection();
	Selected.Reset();
	RuntimePositions.Reset();

	Session.SetTrackHistory(false);
	if (UCirrovaVehicleDefinition* Def = Definition.Get())
	{
		Session.InitializeFromDefinition(Def);
	}
	RefreshDerived();
	OnSelectionChanged.Broadcast();
	OnActiveGraphChanged.Broadcast();
}

void FCirrovaEditorController::SyncFromDefinition()
{
	LastErrorText.Reset();
	LastJumpTarget = CirrovaAuthoring::FCirrovaDiagnosticJumpTarget();
	if (UCirrovaVehicleDefinition* Def = Definition.Get())
	{
		Session.SetTrackHistory(false);
		Session.InitializeFromDefinitionPreservingClipboard(Def);
	}
	ModuleLibrary = CirrovaAuthoring::GetModuleLibrary();
	RefreshDerived();
	OnSelectionChanged.Broadcast();
}

void FCirrovaEditorController::RefreshDerived()
{
	Validation = Session.ValidateAll();
	RebuildLayout();
	PruneSelection();
	OnValidationChanged.Broadcast();
	OnChanged.Broadcast();
}

void FCirrovaEditorController::Compile()
{
	RefreshDerived();
}

UCirrovaVehicleDefinition* FCirrovaEditorController::GetDefinition() const
{
	return Definition.Get();
}

CirrovaAuthoring::FCirrovaAuthoringSession& FCirrovaEditorController::GetSession()
{
	return Session;
}

const CirrovaAuthoring::FCirrovaAuthoringSession& FCirrovaEditorController::GetSession() const
{
	return Session;
}

const CirrovaAuthoring::FCirrovaAuthoringSnapshot& FCirrovaEditorController::GetSnapshot() const
{
	return Session.GetSnapshot();
}

const UCirrovaModuleGraph* FCirrovaEditorController::GetModuleGraph() const
{
	return Session.GetSnapshot().GetModuleGraph();
}

const CirrovaAuthoring::FCirrovaDefinitionEditorValidation& FCirrovaEditorController::GetValidation() const
{
	return Validation;
}

const TArray<CirrovaAuthoring::FCirrovaModuleTypeInfo>& FCirrovaEditorController::GetModuleLibrary() const
{
	return ModuleLibrary;
}

const CirrovaAuthoring::FCirrovaModuleTypeInfo* FCirrovaEditorController::FindModuleType(const FName TypeId) const
{
	return ModuleLibrary.FindByPredicate([TypeId](const CirrovaAuthoring::FCirrovaModuleTypeInfo& Info)
	{
		return Info.TypeId == TypeId;
	});
}

const FCirrovaEditorSelection& FCirrovaEditorController::GetSelection() const
{
	return Selection;
}

const TArray<FCirrovaEditorSelection>& FCirrovaEditorController::GetSelected() const
{
	return Selected;
}

void FCirrovaEditorController::SetSelection(const FCirrovaEditorSelection& InSelection)
{
	const int32 ExpectedCount = InSelection.IsValid() ? 1 : 0;
	const bool bWasSame = Selection == InSelection
		&& Selected.Num() == ExpectedCount
		&& (ExpectedCount == 0 || Selected[0] == InSelection);
	Selection = InSelection;
	Selected.Reset();
	if (InSelection.IsValid())
	{
		Selected.Add(InSelection);
	}
	if (!bWasSame)
	{
		LastErrorText.Reset();
		OnSelectionChanged.Broadcast();
	}
}

void FCirrovaEditorController::AddSelection(const FCirrovaEditorSelection& InSelection)
{
	if (!InSelection.IsValid())
	{
		return;
	}
	Selected.Remove(InSelection);
	Selected.Add(InSelection);
	Selection = InSelection;
	OnSelectionChanged.Broadcast();
}

void FCirrovaEditorController::ClearSelection()
{
	if (!Selection.IsValid() && Selected.IsEmpty())
	{
		return;
	}
	Selection = FCirrovaEditorSelection();
	Selected.Reset();
	OnSelectionChanged.Broadcast();
}

bool FCirrovaEditorController::IsSelected(const FCirrovaEditorSelection& InSelection) const
{
	return Selection == InSelection || Selected.Contains(InSelection);
}

void FCirrovaEditorController::GetViewState(float& OutZoom, FVector2D& OutPan) const
{
	OutZoom = 1.0f;
	OutPan = FVector2D::ZeroVector;
	if (const FCirrovaGraphViewState* State = GetEditorViewState())
	{
		const float Zoom = State->Zoom;
		OutZoom = FMath::Clamp(FMath::IsFinite(Zoom) && Zoom > 0.0f ? Zoom : 1.0f, 0.25f, 2.0f);
		OutPan = FVector2D(
			FMath::IsFinite(State->Pan.X) ? State->Pan.X : 0.0,
			FMath::IsFinite(State->Pan.Y) ? State->Pan.Y : 0.0);
	}
}

void FCirrovaEditorController::SetViewState(const float Zoom, const FVector2D Pan)
{
	const float ClampedZoom = FMath::Clamp(FMath::IsFinite(Zoom) && Zoom > 0.0f ? Zoom : 1.0f, 0.25f, 2.0f);
	const FVector2D SafePan(
		FMath::IsFinite(Pan.X) ? Pan.X : 0.0,
		FMath::IsFinite(Pan.Y) ? Pan.Y : 0.0);
	if (!Definition.IsValid())
	{
		return;
	}
#if WITH_EDITORONLY_DATA
	if (const FCirrovaGraphViewState* Current = GetEditorViewState())
	{
		if (Current->Zoom == ClampedZoom && Current->Pan == SafePan)
		{
			return;
		}
	}
	if (FCirrovaGraphViewState* State = GetMutableEditorViewState())
	{
		State->Zoom = ClampedZoom;
		State->Pan = SafePan;
	}
#else
	(void)ClampedZoom;
	(void)SafePan;
#endif
}

FVector2D FCirrovaEditorController::GetNodePosition(const int64 StableId) const
{
	if (const FVector2D* Position = RuntimePositions.Find(StableId))
	{
		return *Position;
	}
	if (const FCirrovaGraphViewState* State = GetEditorViewState())
	{
		for (const FCirrovaEditorNodePlacement& Placement : State->NodePlacements)
		{
			if (Placement.StableId == StableId)
			{
				return Placement.Position;
			}
		}
	}
	const TMap<int64, FVector2D> AutoPositions = ComputeAutoLayoutPositions();
	if (const FVector2D* Position = AutoPositions.Find(StableId))
	{
		return *Position;
	}
	return FVector2D::ZeroVector;
}

bool FCirrovaEditorController::SetNodePlacements(
	const TArray<TPair<int64, FVector2D>>& Positions
)
{
	if (Positions.IsEmpty())
	{
		return false;
	}
	for (const TPair<int64, FVector2D>& Pair : Positions)
	{
		if (!NodeExists(Pair.Key))
		{
			LastErrorText = FString::Printf(TEXT("节点 %lld 不存在。"), Pair.Key);
			return false;
		}
	}
	return ExecuteEdit(FText::FromString(TEXT("移动节点")), [this, Positions]()
	{
		for (const TPair<int64, FVector2D>& Pair : Positions)
		{
			WriteEditorPlacement(Pair.Key, Pair.Value);
			RuntimePositions.Add(Pair.Key, Pair.Value);
		}
		return true;
	});
}

FVector2D FCirrovaEditorController::SuggestNodePosition(const FVector2D& NodeSize) const
{
	FVector2D Position(80.0, 80.0);
	if (Layout.GetBounds().bIsValid)
	{
		Position = Layout.GetBounds().GetCenter() - NodeSize * 0.5;
	}
	return AvoidNodeOverlap(Position, NodeSize);
}

FVector2D FCirrovaEditorController::AvoidNodeOverlap(
	const FVector2D& DesiredPosition,
	const FVector2D& NodeSize
) const
{
	FVector2D Position = DesiredPosition;
	const auto OverlapsAny = [this, &Position, &NodeSize]()
	{
		const double Gap = 14.0;
		for (const FCirrovaGraphNodeVisual& Node : Layout.GetNodes())
		{
			const bool bSeparate = Position.X + NodeSize.X + Gap <= Node.Min.X
				|| Position.X >= Node.Max.X + Gap
				|| Position.Y + NodeSize.Y + Gap <= Node.Min.Y
				|| Position.Y >= Node.Max.Y + Gap;
			if (!bSeparate)
			{
				return true;
			}
		}
		return false;
	};
	for (int32 Attempt = 0; Attempt < 64 && OverlapsAny(); ++Attempt)
	{
		Position += FVector2D(48.0, 42.0);
	}
	return Position;
}

void FCirrovaEditorController::ResetLayout()
{
	ExecuteEdit(FText::FromString(TEXT("重置布局")), [this]()
	{
#if WITH_EDITORONLY_DATA
		if (FCirrovaGraphViewState* State = GetMutableEditorViewState())
		{
			State->NodePlacements.Reset();
			State->bHasNodePlacements = false;
		}
#endif
		RuntimePositions.Reset();
		return true;
	});
}

const FCirrovaGraphLayout& FCirrovaEditorController::GetLayout() const
{
	return Layout;
}

UCirrovaModuleGraphEdGraph* FCirrovaEditorController::GetGraph()
{
	if (!Graph.IsValid())
	{
		UCirrovaModuleGraphEdGraph* NewGraph = NewObject<UCirrovaModuleGraphEdGraph>(
			GetTransientPackage(),
			NAME_None,
			RF_Transient);
		NewGraph->SetController(this);
		Graph.Reset(NewGraph);
		NewGraph->RebuildFromController();
	}
	return Graph.Get();
}

void FCirrovaEditorController::SelectAllNodes()
{
	TArray<FCirrovaEditorSelection> Items;
	const UCirrovaModuleGraph* ModuleGraph = GetModuleGraph();
	if (!ModuleGraph)
	{
		return;
	}
	Items.Reserve(ModuleGraph->Sources.Num() + ModuleGraph->Modules.Num());
	for (const FCirrovaGraphSource& Source : ModuleGraph->Sources)
	{
		Items.Add(MakeSelection(ECirrovaSelectionKind::SourceNode, Source.StableId));
	}
	for (const FCirrovaGraphModule& Module : ModuleGraph->Modules)
	{
		Items.Add(MakeSelection(ECirrovaSelectionKind::ModuleNode, Module.StableId));
	}
	ApplySelectionList(Items);
}

bool FCirrovaEditorController::CreateModuleAt(const FName TypeId, const FVector2D& GraphPos)
{
	int64 CreatedId = 0;
	const bool bOk = ExecuteEdit(FText::FromString(TEXT("创建模块")), [this, TypeId, GraphPos, &CreatedId]()
	{
		if (!Session.CreateModule(TypeId, 0, FTransform::Identity, &CreatedId))
		{
			return false;
		}
		WriteEditorPlacement(CreatedId, GraphPos);
		RuntimePositions.Add(CreatedId, GraphPos);
		return true;
	});
	if (!bOk)
	{
		return false;
	}
	if (CreatedId > 0)
	{
		SetSelection(MakeSelection(ECirrovaSelectionKind::ModuleNode, CreatedId));
	}
	return true;
}

bool FCirrovaEditorController::CreateInputContractSourceConnectedAt(
	const FName Channel,
	const FVector2D& SourceGraphPos,
	const int64 TargetNodeId,
	const FName TargetPort
)
{
	if (Channel.IsNone())
	{
		LastErrorText = TEXT("输入契约条目名称不能为空。");
		return false;
	}
	const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot = GetSnapshot();
	const bool bDeclared = Snapshot.InputContract.ContainsByPredicate(
		[Channel](const FCirrovaInputContractEntry& Entry) { return Entry.Name == Channel; });
	if (!bDeclared)
	{
		LastErrorText = FString::Printf(TEXT("输入契约中不存在通道 %s。"), *Channel.ToString());
		return false;
	}
	const UCirrovaModuleGraph* ModuleGraph = Snapshot.GetModuleGraph();
	if (!ModuleGraph)
	{
		LastErrorText = TEXT("载具定义缺少模块图。");
		return false;
	}
	if (const FCirrovaGraphSource* Existing = ModuleGraph->Sources.FindByPredicate(
		[Channel](const FCirrovaGraphSource& Source) { return Source.Channel == Channel; }))
	{
		if (Existing->StableId > 0)
		{
			SetSelection(MakeSelection(ECirrovaSelectionKind::SourceNode, Existing->StableId));
		}
		return CreateConnection(
			Existing->StableId,
			CirrovaEditorGraph::SourceValuePort(),
			TargetNodeId,
			TargetPort);
	}
	int64 CreatedId = 0;
	const bool bOk = ExecuteEdit(FText::FromString(TEXT("创建输入源并连接")), [this, Channel, SourceGraphPos, TargetNodeId, TargetPort, &CreatedId]()
	{
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot Backup = Session.GetSnapshot();
		if (!Session.CreateSource(Channel, 0, &CreatedId))
		{
			return false;
		}
		if (!Session.CreateEdge(
			CreatedId,
			CirrovaEditorGraph::SourceValuePort(),
			TargetNodeId,
			TargetPort))
		{
			const FString Reason = CirrovaAuthoring::Diagnostics::JoinText(Session.GetLastDiagnostics(), TEXT("\n"));
			Session.InitializeFromSnapshot(Backup);
			if (!Reason.IsEmpty())
			{
				LastErrorText = Reason;
			}
			return false;
		}
		WriteEditorPlacement(CreatedId, SourceGraphPos);
		RuntimePositions.Add(CreatedId, SourceGraphPos);
		return true;
	});
	if (!bOk)
	{
		return false;
	}
	if (CreatedId > 0)
	{
		SetSelection(MakeSelection(ECirrovaSelectionKind::SourceNode, CreatedId));
	}
	return true;
}

bool FCirrovaEditorController::CreateConnection(
	const int64 SourceNodeId,
	const FName SourcePort,
	const int64 TargetNodeId,
	const FName TargetPort
)
{
	return ExecuteEdit(FText::FromString(TEXT("创建连接")), [this, SourceNodeId, SourcePort, TargetNodeId, TargetPort]()
	{
		return Session.CreateEdge(SourceNodeId, SourcePort, TargetNodeId, TargetPort);
	});
}

bool FCirrovaEditorController::DeleteSelection()
{
	TArray<FCirrovaEditorSelection> Items = Selected;
	if (Items.IsEmpty() && Selection.IsValid())
	{
		Items.Add(Selection);
	}
	if (Items.IsEmpty())
	{
		LastErrorText = TEXT("没有选中的节点或边。");
		return false;
	}
	return ExecuteEdit(FText::FromString(TEXT("删除所选")), [this, Items]()
	{
		bool bAnyDeleted = false;
		for (const FCirrovaEditorSelection& Item : Items)
		{
			switch (Item.Kind)
			{
			case ECirrovaSelectionKind::ModuleNode:
			case ECirrovaSelectionKind::SourceNode:
				if (Session.DeleteNode(Item.Id))
				{
					RemoveEditorPlacement(Item.Id);
					bAnyDeleted = true;
				}
				break;
			case ECirrovaSelectionKind::ModuleEdge:
				if (Session.DeleteEdge(Item.Id))
				{
					bAnyDeleted = true;
				}
				break;
			default:
				break;
			}
		}
		return bAnyDeleted;
	});
}

bool FCirrovaEditorController::DeleteNode(const int64 NodeId)
{
	if (!NodeExists(NodeId))
	{
		LastErrorText = FString::Printf(TEXT("节点 %lld 不存在。"), NodeId);
		return false;
	}
	return ExecuteEdit(FText::FromString(TEXT("删除节点")), [this, NodeId]()
	{
		const bool bDeleted = Session.DeleteNode(NodeId);
		if (bDeleted)
		{
			RemoveEditorPlacement(NodeId);
		}
		return bDeleted;
	});
}

bool FCirrovaEditorController::DeleteEdge(const int64 EdgeId)
{
	if (!EdgeExists(EdgeId))
	{
		LastErrorText = FString::Printf(TEXT("边 %lld 不存在。"), EdgeId);
		return false;
	}
	return ExecuteEdit(FText::FromString(TEXT("删除边")), [this, EdgeId]()
	{
		return Session.DeleteEdge(EdgeId);
	});
}

bool FCirrovaEditorController::DisconnectNodeEdges(const int64 NodeId)
{
	TArray<int64> EdgeIds;
	const UCirrovaModuleGraph* ModuleGraph = GetModuleGraph();
	if (!ModuleGraph)
	{
		return false;
	}
	for (const FCirrovaGraphEdge& Edge : ModuleGraph->Edges)
	{
		if (Edge.Source.NodeId == NodeId || Edge.Target.NodeId == NodeId)
		{
			EdgeIds.AddUnique(Edge.StableId);
		}
	}
	if (EdgeIds.IsEmpty())
	{
		LastErrorText = TEXT("该节点没有可断开的连接。");
		return false;
	}
	return ExecuteEdit(FText::FromString(TEXT("断开节点连接")), [this, EdgeIds]()
	{
		bool bAnyDisconnected = false;
		for (const int64 EdgeId : EdgeIds)
		{
			bAnyDisconnected |= Session.DeleteEdge(EdgeId);
		}
		return bAnyDisconnected;
	});
}

bool FCirrovaEditorController::CopySelection()
{
	TArray<int64> NodeIds;
	const auto CollectFrom = [&NodeIds](const TArray<FCirrovaEditorSelection>& Items)
	{
		for (const FCirrovaEditorSelection& Item : Items)
		{
			if (!Item.IsValid())
			{
				continue;
			}
			if (Item.Kind == ECirrovaSelectionKind::ModuleNode
				|| Item.Kind == ECirrovaSelectionKind::SourceNode)
			{
				NodeIds.AddUnique(Item.Id);
			}
		}
	};
	CollectFrom(Selected);
	if (NodeIds.IsEmpty() && Selection.IsValid())
	{
		TArray<FCirrovaEditorSelection> Single;
		Single.Add(Selection);
		CollectFrom(Single);
	}
	if (NodeIds.IsEmpty())
	{
		LastErrorText = TEXT("没有可复制的节点。");
		return false;
	}
	const bool bCopied = Session.CopyNodes(NodeIds);
	if (!bCopied)
	{
		const FString DiagnosticsText = JoinLastDiagnostics();
		LastErrorText = DiagnosticsText.IsEmpty() ? TEXT("复制失败。") : DiagnosticsText;
		return false;
	}
	LastErrorText.Reset();
	return true;
}

bool FCirrovaEditorController::Paste()
{
	if (Session.GetClipboardNodeCount() <= 0)
	{
		LastErrorText = TEXT("剪贴板为空。");
		return false;
	}

	FVector2D BasePosition = FVector2D::ZeroVector;
	const bool bNodeSelection = Selection.Kind == ECirrovaSelectionKind::ModuleNode
		|| Selection.Kind == ECirrovaSelectionKind::SourceNode;
	if (Selection.IsValid() && bNodeSelection)
	{
		BasePosition = GetNodePosition(Selection.Id);
	}
	else
	{
		for (const TPair<int64, FVector2D>& Pair : RuntimePositions)
		{
			BasePosition = Pair.Value;
			break;
		}
	}

	TArray<int64> CreatedIds;
	const bool bOk = ExecuteEdit(FText::FromString(TEXT("粘贴节点")), [this, BasePosition, &CreatedIds]()
	{
		CreatedIds = Session.PasteClipboard();
		if (CreatedIds.IsEmpty())
		{
			return false;
		}
		for (int32 Index = 0; Index < CreatedIds.Num(); ++Index)
		{
			const FVector2D Position = BasePosition
				+ FVector2D(40.0 + (Index % 4) * 248.0, 40.0 + (Index / 4) * 140.0);
			WriteEditorPlacement(CreatedIds[Index], Position);
			RuntimePositions.Add(CreatedIds[Index], Position);
		}
		return true;
	});
	if (!bOk)
	{
		return false;
	}

	TArray<FCirrovaEditorSelection> NewSelection;
	for (const int64 CreatedId : CreatedIds)
	{
		const ECirrovaSelectionKind Kind = FindNodeSelectionKind(CreatedId);
		if (Kind != ECirrovaSelectionKind::None)
		{
			NewSelection.Add(MakeSelection(Kind, CreatedId));
		}
	}
	if (NewSelection.Num() > 0)
	{
		ApplySelectionList(NewSelection);
	}
	return true;
}

bool FCirrovaEditorController::ReconnectEdge(
	const int64 EdgeId,
	const int64 NewSourceNodeId,
	const FName NewSourcePort,
	const int64 NewTargetNodeId,
	const FName NewTargetPort
)
{
	if (!EdgeExists(EdgeId))
	{
		LastErrorText = FString::Printf(TEXT("边 %lld 不存在。"), EdgeId);
		return false;
	}
	return ExecuteEdit(
		FText::FromString(TEXT("重连边")),
		[this, EdgeId, NewSourceNodeId, NewSourcePort, NewTargetNodeId, NewTargetPort]()
		{
			return Session.ReconnectEdge(EdgeId, NewSourceNodeId, NewSourcePort, NewTargetNodeId, NewTargetPort);
		});
}

TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> FCirrovaEditorController::GetConnectionSuggestions(
	const int64 SourceNodeId,
	const FName SourcePort
) const
{
	return Session.SuggestConnections(SourceNodeId, SourcePort);
}

TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> FCirrovaEditorController::GetConnectionSuggestionsExcludingEdge(
	const int64 SourceNodeId,
	const FName SourcePort,
	const int64 ExcludedEdgeId
) const
{
	if (ExcludedEdgeId <= 0)
	{
		return Session.SuggestConnections(SourceNodeId, SourcePort);
	}
	CirrovaAuthoring::FCirrovaAuthoringSnapshot Candidate = GetSnapshot();
	UCirrovaModuleGraph* CandidateGraph = Candidate.GetMutableModuleGraph();
	if (!CandidateGraph)
	{
		return TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion>();
	}
	CandidateGraph->Edges.RemoveAll([ExcludedEdgeId](const FCirrovaGraphEdge& Edge)
	{
		return Edge.StableId == ExcludedEdgeId;
	});
	return CirrovaAuthoring::SuggestModuleConnections(
		CandidateGraph, SourceNodeId, SourcePort);
}

bool FCirrovaEditorController::SetSourceChannel(const int64 SourceId, const FName Channel)
{
	return ExecuteEdit(FText::FromString(TEXT("修改输入源通道")), [this, SourceId, Channel]()
	{
		return Session.SetSourceChannel(SourceId, Channel);
	});
}

bool FCirrovaEditorController::SetModuleEnabled(const int64 ModuleId, const bool bEnabled)
{
	return ExecuteEdit(FText::FromString(TEXT("切换模块启用")), [this, ModuleId, bEnabled]()
	{
		return Session.SetModuleEnabled(ModuleId, bEnabled);
	});
}

bool FCirrovaEditorController::SetModuleTransform(const int64 ModuleId, const FTransform& LocalTransform)
{
	return ExecuteEdit(FText::FromString(TEXT("修改模块位姿")), [this, ModuleId, LocalTransform]()
	{
		return Session.SetModuleTransform(ModuleId, LocalTransform);
	});
}

bool FCirrovaEditorController::SetModuleClass(const int64 ModuleId, UClass* ModuleClass)
{
	return ExecuteEdit(FText::FromString(TEXT("替换模块类")), [this, ModuleId, ModuleClass]()
	{
		return Session.SetModuleClass(ModuleId, ModuleClass);
	});
}

bool FCirrovaEditorController::CommitModuleInstanceEdit(const int64 ModuleId)
{
	UCirrovaVehicleDefinition* Def = Definition.Get();
	if (!Def)
	{
		LastErrorText = TEXT("没有可编辑的载具定义资产。");
		return false;
	}
	if (!NodeExists(ModuleId))
	{
		LastErrorText = FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId);
		return false;
	}
	LastErrorText.Reset();
	FScopedTransaction Transaction(FText::FromString(TEXT("修改模块属性")));
	Def->Modify();
	CirrovaAuthoring::ApplySnapshotToDefinition(Session.GetSnapshot(), Def);
	Def->MarkPackageDirty();
	RefreshDerived();
	return true;
}

bool FCirrovaEditorController::SetModuleRoleName(
	const int64 ModuleId,
	const FName SlotName,
	const FName RoleName
)
{
	return ExecuteEdit(FText::FromString(TEXT("设置角色名")), [this, ModuleId, SlotName, RoleName]()
	{
		return Session.SetModuleRoleName(ModuleId, SlotName, RoleName);
	});
}

bool FCirrovaEditorController::SetInputContract(const TArray<FCirrovaInputContractEntry>& Entries)
{
	return ExecuteEdit(FText::FromString(TEXT("修改输入契约")), [this, Entries]()
	{
		return Session.SetInputContract(Entries);
	});
}

bool FCirrovaEditorController::RenameInputContractEntry(const FName OldName, const FName NewName)
{
	return ExecuteEdit(FText::FromString(TEXT("重命名输入契约条目")), [this, OldName, NewName]()
	{
		return Session.RenameInputContractEntry(OldName, NewName);
	});
}

bool FCirrovaEditorController::CreateInputContractSourceAt(const FName Channel, const FVector2D& GraphPos)
{
	if (Channel.IsNone())
	{
		LastErrorText = TEXT("输入契约条目名称不能为空。");
		return false;
	}
	const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot = GetSnapshot();
	const bool bDeclared = Snapshot.InputContract.ContainsByPredicate(
		[Channel](const FCirrovaInputContractEntry& Entry) { return Entry.Name == Channel; });
	if (!bDeclared)
	{
		LastErrorText = FString::Printf(TEXT("输入契约中不存在通道 %s。"), *Channel.ToString());
		return false;
	}
	const UCirrovaModuleGraph* ModuleGraph = Snapshot.GetModuleGraph();
	if (!ModuleGraph)
	{
		LastErrorText = TEXT("载具定义缺少模块图。");
		return false;
	}
	if (const FCirrovaGraphSource* Existing = ModuleGraph->Sources.FindByPredicate(
		[Channel](const FCirrovaGraphSource& Source) { return Source.Channel == Channel; }))
	{
		if (Existing->StableId > 0)
		{
			SetSelection(MakeSelection(ECirrovaSelectionKind::SourceNode, Existing->StableId));
			RequestFocusSelection();
		}
		LastErrorText = FString::Printf(TEXT("图中已存在通道 %s 的输入源。"), *Channel.ToString());
		return false;
	}
	int64 CreatedId = 0;
	const bool bOk = ExecuteEdit(FText::FromString(TEXT("创建输入源")), [this, Channel, GraphPos, &CreatedId]()
	{
		if (!Session.CreateSource(Channel, 0, &CreatedId))
		{
			return false;
		}
		WriteEditorPlacement(CreatedId, GraphPos);
		RuntimePositions.Add(CreatedId, GraphPos);
		return true;
	});
	if (!bOk)
	{
		return false;
	}
	if (CreatedId > 0)
	{
		SetSelection(MakeSelection(ECirrovaSelectionKind::SourceNode, CreatedId));
	}
	return true;
}

bool FCirrovaEditorController::InitializeDefaultDefinition()
{
	return ExecuteEdit(FText::FromString(TEXT("生成默认四轮模块图")), [this]()
	{
		FString Error;
		if (!CirrovaEditor::BuildDefaultFourWheelGraph(Session, Error))
		{
			LastErrorText = Error;
			return false;
		}
		if (FCirrovaGraphViewState* State = GetMutableEditorViewState())
		{
			State->NodePlacements.Reset();
			State->bHasNodePlacements = false;
		}
		RuntimePositions.Reset();
		return true;
	});
}

bool FCirrovaEditorController::IsDefinitionEmpty() const
{
	const UCirrovaModuleGraph* ModuleGraph = GetModuleGraph();
	if (!ModuleGraph)
	{
		return true;
	}
	return ModuleGraph->Modules.IsEmpty()
		&& ModuleGraph->Sources.IsEmpty()
		&& ModuleGraph->Edges.IsEmpty();
}

bool FCirrovaEditorController::JumpToDiagnostic(const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic)
{
	LastJumpTarget = Session.ResolveJumpTarget(Diagnostic);
	if (!LastJumpTarget.bResolved)
	{
		LastErrorText = TEXT("诊断没有可跳转的图内目标。");
		return false;
	}

	bool bSelected = false;
	const FName Focus = LastJumpTarget.FocusKind;
	if (Focus == FName(TEXT("ModuleNode")))
	{
		if (NodeExists(LastJumpTarget.NodeId))
		{
			SetSelection(MakeSelection(ECirrovaSelectionKind::ModuleNode, LastJumpTarget.NodeId));
			bSelected = true;
		}
	}
	else if (Focus == FName(TEXT("SourceNode")))
	{
		if (NodeExists(LastJumpTarget.NodeId))
		{
			SetSelection(MakeSelection(ECirrovaSelectionKind::SourceNode, LastJumpTarget.NodeId));
			bSelected = true;
		}
	}
	else if (Focus == FName(TEXT("Edge")) || Focus == FName(TEXT("ModuleEdge")))
	{
		if (EdgeExists(LastJumpTarget.EdgeId))
		{
			SetSelection(MakeSelection(ECirrovaSelectionKind::ModuleEdge, LastJumpTarget.EdgeId));
			bSelected = true;
		}
	}
	if (!bSelected && LastJumpTarget.NodeId > 0)
	{
		const ECirrovaSelectionKind Kind = FindNodeSelectionKind(LastJumpTarget.NodeId);
		if (Kind != ECirrovaSelectionKind::None)
		{
			SetSelection(MakeSelection(Kind, LastJumpTarget.NodeId));
			bSelected = true;
		}
	}
	const UCirrovaModuleGraph* ModuleGraph = GetModuleGraph();
	if (!bSelected && !LastJumpTarget.ChannelName.IsNone() && ModuleGraph)
	{
		const FCirrovaGraphSource* Source = ModuleGraph->Sources.FindByPredicate(
			[this](const FCirrovaGraphSource& Candidate) { return Candidate.Channel == LastJumpTarget.ChannelName; });
		if (Source && Source->StableId > 0)
		{
			SetSelection(MakeSelection(ECirrovaSelectionKind::SourceNode, Source->StableId));
			bSelected = true;
		}
	}
	if (!bSelected && !LastJumpTarget.RoleName.IsNone() && ModuleGraph)
	{
		for (const FCirrovaGraphModule& Module : ModuleGraph->Modules)
		{
			if (Module.RoleBindings.ContainsByPredicate(
				[this](const FCirrovaModuleRoleBinding& Binding) { return Binding.RoleName == LastJumpTarget.RoleName; }))
			{
				SetSelection(MakeSelection(ECirrovaSelectionKind::ModuleNode, Module.StableId));
				bSelected = true;
				break;
			}
		}
	}

	OnJumpRequested.Broadcast();
	if (Selection.IsValid())
	{
		RequestFocusSelection();
	}
	LastErrorText.Reset();
	return true;
}

FString FCirrovaEditorController::GetLastErrorText() const
{
	return LastErrorText;
}

bool FCirrovaEditorController::ExecuteEdit(const FText& TransactionName, TFunction<bool()> EditFunc)
{
	UCirrovaVehicleDefinition* Def = Definition.Get();
	if (!Def || !EditFunc)
	{
		LastErrorText = TEXT("没有可编辑的载具定义资产。");
		OnChanged.Broadcast();
		return false;
	}
	LastErrorText.Reset();
	FScopedTransaction Transaction(TransactionName);
	Def->Modify();
	if (!EditFunc())
	{
		Transaction.Cancel();
		if (LastErrorText.IsEmpty())
		{
			const FString DiagnosticsText = JoinLastDiagnostics();
			LastErrorText = DiagnosticsText.IsEmpty() ? TEXT("操作失败。") : DiagnosticsText;
		}
		OnChanged.Broadcast();
		return false;
	}
	CirrovaAuthoring::ApplySnapshotToDefinition(Session.GetSnapshot(), Def);
	Def->MarkPackageDirty();
	LastErrorText.Reset();
	RefreshDerived();
	return true;
}

void FCirrovaEditorController::RequestFocusSelection()
{
	OnFocusRequested.Broadcast();
}

void FCirrovaEditorController::RequestZoomToFit()
{
	OnZoomToFitRequested.Broadcast();
}

void FCirrovaEditorController::RequestCreateNode()
{
	OnCreateNodeRequested.Broadcast();
}

void FCirrovaEditorController::RequestInspectorFocus()
{
	OnInspectorFocusRequested.Broadcast();
}

const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget& FCirrovaEditorController::GetLastJumpTarget() const
{
	return LastJumpTarget;
}

FCirrovaEditorSelection FCirrovaEditorController::MakeSelection(const ECirrovaSelectionKind Kind, const int64 Id)
{
	FCirrovaEditorSelection Result;
	Result.Kind = Kind;
	Result.Id = Id;
	return Result;
}

void FCirrovaEditorController::RebuildLayout()
{
	const TArray<int64> NodeIds = CollectNodeIds();
	const TMap<int64, FVector2D> AutoPositions = ComputeAutoLayoutPositions();

	TMap<int64, FVector2D> PersistedPositions;
#if WITH_EDITORONLY_DATA
	if (const FCirrovaGraphViewState* State = GetEditorViewState())
	{
		for (const FCirrovaEditorNodePlacement& Placement : State->NodePlacements)
		{
			if (Placement.StableId > 0)
			{
				PersistedPositions.Add(Placement.StableId, Placement.Position);
			}
		}
	}
#endif

	TMap<int64, FVector2D> Resolved;
	TArray<FVector2D> NodePositions;
	NodePositions.Reserve(NodeIds.Num());
	for (const int64 NodeId : NodeIds)
	{
		FVector2D Position = FVector2D::ZeroVector;
		if (const FVector2D* Existing = RuntimePositions.Find(NodeId))
		{
			Position = *Existing;
		}
		else if (const FVector2D* Persisted = PersistedPositions.Find(NodeId))
		{
			Position = *Persisted;
		}
		else if (const FVector2D* Auto = AutoPositions.Find(NodeId))
		{
			Position = *Auto;
		}
		Resolved.Add(NodeId, Position);
		NodePositions.Add(Position);
	}
	RuntimePositions = MoveTemp(Resolved);
	Layout.Rebuild(Session.GetSnapshot(), Validation, NodePositions);
}

TArray<int64> FCirrovaEditorController::CollectNodeIds() const
{
	const UCirrovaModuleGraph* ModuleGraph = GetModuleGraph();
	TArray<int64> NodeIds;
	if (!ModuleGraph)
	{
		return NodeIds;
	}
	NodeIds.Reserve(ModuleGraph->Sources.Num() + ModuleGraph->Modules.Num());
	for (const FCirrovaGraphSource& Source : ModuleGraph->Sources)
	{
		NodeIds.Add(Source.StableId);
	}
	for (const FCirrovaGraphModule& Module : ModuleGraph->Modules)
	{
		NodeIds.Add(Module.StableId);
	}
	return NodeIds;
}

TMap<int64, FVector2D> FCirrovaEditorController::ComputeAutoLayoutPositions() const
{
	TMap<int64, FVector2D> Positions;
	const UCirrovaModuleGraph* ModuleGraph = GetModuleGraph();
	if (!ModuleGraph)
	{
		return Positions;
	}
	constexpr double MarginX = 60.0;
	constexpr double MarginY = 60.0;
	constexpr double ColumnGap = 300.0;
	constexpr double RowGap = 30.0;

	struct FModuleEntry
	{
		int64 StableId = 0;
		int32 Depth = 0;
		int32 Order = 0;
		double Height = 79.0;
	};

	TMap<int64, int32> DepthById;
	for (const FCirrovaGraphSource& Source : ModuleGraph->Sources)
	{
		DepthById.Add(Source.StableId, 0);
	}
	TSet<int64> ModuleIds;
	for (const FCirrovaGraphModule& Module : ModuleGraph->Modules)
	{
		DepthById.Add(Module.StableId, 1);
		ModuleIds.Add(Module.StableId);
	}
	for (int32 Iter = 0; Iter <= ModuleGraph->Modules.Num(); ++Iter)
	{
		bool bChanged = false;
		for (const FCirrovaGraphEdge& Edge : ModuleGraph->Edges)
		{
			const int32* SourceDepth = DepthById.Find(Edge.Source.NodeId);
			int32* TargetDepth = DepthById.Find(Edge.Target.NodeId);
			if (!SourceDepth || !TargetDepth || !ModuleIds.Contains(Edge.Target.NodeId))
			{
				continue;
			}
			const int32 Wanted = FMath::Max(1, *SourceDepth + 1);
			if (Wanted > *TargetDepth)
			{
				*TargetDepth = Wanted;
				bChanged = true;
			}
		}
		if (!bChanged)
		{
			break;
		}
	}

	TArray<FModuleEntry> Entries;
	int32 Order = 0;
	for (const FCirrovaGraphSource& Source : ModuleGraph->Sources)
	{
		FModuleEntry& Entry = Entries.AddDefaulted_GetRef();
		Entry.StableId = Source.StableId;
		Entry.Depth = 0;
		Entry.Order = Order++;
		Entry.Height = FCirrovaGraphLayout::NodeSizeForPins(0, 1).Y;
	}
	for (const FCirrovaGraphModule& Module : ModuleGraph->Modules)
	{
		int32 InputPins = 0;
		int32 OutputPins = 0;
		if (Module.Module)
		{
			for (const FCirrovaModulePortDecl& Port : Module.Module->Ports)
			{
				if (Port.Direction == CirrovaSimulation::EDirection::Output)
				{
					++OutputPins;
				}
				else if (Port.Direction == CirrovaSimulation::EDirection::Input)
				{
					++InputPins;
				}
				else
				{
					++InputPins;
					++OutputPins;
				}
			}
		}
		FModuleEntry& Entry = Entries.AddDefaulted_GetRef();
		Entry.StableId = Module.StableId;
		Entry.Depth = DepthById.FindRef(Module.StableId);
		Entry.Order = Order++;
		Entry.Height = FCirrovaGraphLayout::NodeSizeForPins(InputPins, OutputPins).Y;
	}

	TMap<int32, TArray<FModuleEntry>> Columns;
	for (const FModuleEntry& Entry : Entries)
	{
		Columns.FindOrAdd(Entry.Depth).Add(Entry);
	}
	TArray<int32> DepthKeys;
	Columns.GetKeys(DepthKeys);
	DepthKeys.Sort();
	for (const int32 DepthValue : DepthKeys)
	{
		TArray<FModuleEntry>& ColumnEntries = Columns.FindChecked(DepthValue);
		ColumnEntries.Sort([](const FModuleEntry& A, const FModuleEntry& B)
		{
			return A.Order < B.Order;
		});
		double CursorY = MarginY;
		for (const FModuleEntry& Entry : ColumnEntries)
		{
			Positions.Add(Entry.StableId, FVector2D(MarginX + DepthValue * ColumnGap, CursorY));
			CursorY += Entry.Height + RowGap;
		}
	}
	return Positions;
}

const FCirrovaGraphViewState* FCirrovaEditorController::GetEditorViewState() const
{
	return GetMutableEditorViewState();
}

FCirrovaGraphViewState* FCirrovaEditorController::GetMutableEditorViewState() const
{
#if WITH_EDITORONLY_DATA
	UCirrovaVehicleDefinition* Def = Definition.Get();
	if (!Def)
	{
		return nullptr;
	}
	return &Def->EditorData.ModuleGraph;
#else
	return nullptr;
#endif
}

void FCirrovaEditorController::WriteEditorPlacement(const int64 StableId, const FVector2D& Position)
{
#if WITH_EDITORONLY_DATA
	FCirrovaGraphViewState* State = GetMutableEditorViewState();
	if (!State)
	{
		return;
	}
	if (FCirrovaEditorNodePlacement* Existing = State->NodePlacements.FindByPredicate(
		[StableId](const FCirrovaEditorNodePlacement& Placement)
		{
			return Placement.StableId == StableId;
		}))
	{
		Existing->Position = Position;
	}
	else
	{
		FCirrovaEditorNodePlacement Placement;
		Placement.StableId = StableId;
		Placement.Position = Position;
		State->NodePlacements.Add(Placement);
	}
	State->bHasNodePlacements = true;
#else
	(void)StableId;
	(void)Position;
#endif
}

void FCirrovaEditorController::RemoveEditorPlacement(const int64 StableId)
{
#if WITH_EDITORONLY_DATA
	if (FCirrovaGraphViewState* State = GetMutableEditorViewState())
	{
		State->NodePlacements.RemoveAll([StableId](const FCirrovaEditorNodePlacement& Placement)
		{
			return Placement.StableId == StableId;
		});
	}
#endif
	RuntimePositions.Remove(StableId);
}

bool FCirrovaEditorController::NodeExists(const int64 NodeId) const
{
	const UCirrovaModuleGraph* ModuleGraph = GetModuleGraph();
	if (!ModuleGraph)
	{
		return false;
	}
	return ModuleGraph->Sources.ContainsByPredicate(
			[NodeId](const FCirrovaGraphSource& Source) { return Source.StableId == NodeId; })
		|| ModuleGraph->Modules.ContainsByPredicate(
			[NodeId](const FCirrovaGraphModule& Module) { return Module.StableId == NodeId; });
}

bool FCirrovaEditorController::EdgeExists(const int64 EdgeId) const
{
	const UCirrovaModuleGraph* ModuleGraph = GetModuleGraph();
	return ModuleGraph && ModuleGraph->Edges.ContainsByPredicate(
		[EdgeId](const FCirrovaGraphEdge& Edge) { return Edge.StableId == EdgeId; });
}

ECirrovaSelectionKind FCirrovaEditorController::FindNodeSelectionKind(const int64 NodeId) const
{
	const UCirrovaModuleGraph* ModuleGraph = GetModuleGraph();
	if (!ModuleGraph)
	{
		return ECirrovaSelectionKind::None;
	}
	if (ModuleGraph->Sources.ContainsByPredicate(
		[NodeId](const FCirrovaGraphSource& Source) { return Source.StableId == NodeId; }))
	{
		return ECirrovaSelectionKind::SourceNode;
	}
	if (ModuleGraph->Modules.ContainsByPredicate(
		[NodeId](const FCirrovaGraphModule& Module) { return Module.StableId == NodeId; }))
	{
		return ECirrovaSelectionKind::ModuleNode;
	}
	return ECirrovaSelectionKind::None;
}

bool FCirrovaEditorController::SelectionExists(const FCirrovaEditorSelection& Item) const
{
	if (!Item.IsValid())
	{
		return false;
	}
	const UCirrovaModuleGraph* ModuleGraph = GetModuleGraph();
	if (!ModuleGraph)
	{
		return false;
	}
	switch (Item.Kind)
	{
	case ECirrovaSelectionKind::ModuleNode:
		return ModuleGraph->Modules.ContainsByPredicate(
			[&Item](const FCirrovaGraphModule& Module) { return Module.StableId == Item.Id; });
	case ECirrovaSelectionKind::SourceNode:
		return ModuleGraph->Sources.ContainsByPredicate(
			[&Item](const FCirrovaGraphSource& Source) { return Source.StableId == Item.Id; });
	case ECirrovaSelectionKind::ModuleEdge:
		return ModuleGraph->Edges.ContainsByPredicate(
			[&Item](const FCirrovaGraphEdge& Edge) { return Edge.StableId == Item.Id; });
	default:
		return false;
	}
}

void FCirrovaEditorController::PruneSelection()
{
	const FCirrovaEditorSelection PreviousPrimary = Selection;
	bool bChanged = false;
	if (Selected.Num() > 0)
	{
		TArray<FCirrovaEditorSelection> ValidItems;
		ValidItems.Reserve(Selected.Num());
		for (const FCirrovaEditorSelection& Item : Selected)
		{
			if (SelectionExists(Item))
			{
				ValidItems.Add(Item);
			}
		}
		if (ValidItems.Num() != Selected.Num())
		{
			Selected = MoveTemp(ValidItems);
			bChanged = true;
		}
	}
	if (!SelectionExists(Selection))
	{
		const FCirrovaEditorSelection Fallback = Selected.IsEmpty()
			? FCirrovaEditorSelection()
			: Selected.Last();
		if (!(Fallback == Selection))
		{
			Selection = Fallback;
		}
	}
	else if (!Selected.Contains(Selection))
	{
		Selected.Add(Selection);
		bChanged = true;
	}
	if (bChanged || !(PreviousPrimary == Selection))
	{
		OnSelectionChanged.Broadcast();
	}
}

void FCirrovaEditorController::ApplySelectionList(const TArray<FCirrovaEditorSelection>& Items)
{
	Selected.Reset();
	for (const FCirrovaEditorSelection& Item : Items)
	{
		if (Item.IsValid())
		{
			Selected.AddUnique(Item);
		}
	}
	Selection = Selected.IsEmpty() ? FCirrovaEditorSelection() : Selected.Last();
	OnSelectionChanged.Broadcast();
}

FString FCirrovaEditorController::JoinLastDiagnostics() const
{
	return CirrovaAuthoring::Diagnostics::JoinText(Session.GetLastDiagnostics(), TEXT("\n"));
}
