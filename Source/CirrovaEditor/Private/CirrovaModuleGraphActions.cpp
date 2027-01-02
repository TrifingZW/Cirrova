#include "CirrovaModuleGraphActions.h"

#include "CirrovaEditorController.h"
#include "CirrovaEditorGraphUtils.h"
#include "CirrovaGraphLayout.h"
#include "CirrovaModuleGraphEdGraph.h"
#include "CirrovaModuleGraphNode.h"
#include "EdGraph/EdGraph.h"
#include "EdGraph/EdGraphPin.h"

namespace
{
	bool TryConnect(
		UCirrovaModuleGraphEdGraph& Graph,
		FCirrovaEditorController& Controller,
		const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion)
	{
		if (Controller.CreateConnection(
			Suggestion.SourceNodeId,
			Suggestion.SourcePort,
			Suggestion.TargetNodeId,
			Suggestion.TargetPort))
		{
			return true;
		}
		Graph.NotifyMessage(Controller.GetLastErrorText());
		return false;
	}
}

FCirrovaCreateSourceAction::FCirrovaCreateSourceAction(const FName InChannel, FText InTooltip, FText InKeywords)
	: FEdGraphSchemaAction(
		FText::FromString(TEXT("输入源")),
		FText::FromString(InChannel.ToString()),
		MoveTemp(InTooltip),
		0,
		MoveTemp(InKeywords))
	, Channel(InChannel)
{
}

UEdGraphNode* FCirrovaCreateSourceAction::PerformAction(
	UEdGraph* ParentGraph,
	UEdGraphPin* FromPin,
	const FVector2f& Location,
	const bool bSelectNewNode)
{
	(void)bSelectNewNode;
	UCirrovaModuleGraphEdGraph* Graph = Cast<UCirrovaModuleGraphEdGraph>(ParentGraph);
	FCirrovaEditorController* Controller = Graph ? Graph->GetController() : nullptr;
	if (!Graph || !Controller)
	{
		return nullptr;
	}
	int64 NewNodeId = 0;
	if (FromPin && FromPin->Direction == EGPD_Input)
	{
		const UCirrovaModuleGraph* SourceGraph = Controller->GetSnapshot().GetModuleGraph();
		if (SourceGraph)
		{
			if (const FCirrovaGraphSource* Existing = SourceGraph->Sources.FindByPredicate(
				[this](const FCirrovaGraphSource& Source) { return Source.Channel == Channel; }))
			{
				NewNodeId = Existing->StableId;
			}
		}
	}
	if (NewNodeId <= 0)
	{
		if (!Controller->CreateInputContractSourceAt(Channel, FVector2D(Location)))
		{
			Graph->NotifyMessage(Controller->GetLastErrorText());
			return nullptr;
		}
		const FCirrovaEditorSelection Selection = Controller->GetSelection();
		if (Selection.Kind != ECirrovaSelectionKind::SourceNode)
		{
			return nullptr;
		}
		NewNodeId = Selection.Id;
	}
	if (!FromPin || FromPin->Direction != EGPD_Input)
	{
		return nullptr;
	}
	const UCirrovaModuleGraphNode* FromNode = Cast<UCirrovaModuleGraphNode>(FromPin->GetOwningNode());
	if (!FromNode)
	{
		return nullptr;
	}
	const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> Suggestions =
		Controller->GetConnectionSuggestions(NewNodeId, CirrovaEditorGraph::SourceValuePort());
	for (const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion : Suggestions)
	{
		if (!Suggestion.bValid
			|| Suggestion.TargetNodeId != FromNode->StableId
			|| Suggestion.TargetPort != FromPin->PinName)
		{
			continue;
		}
		TryConnect(*Graph, *Controller, Suggestion);
		break;
	}
	return nullptr;
}

FCirrovaCreateModuleAction::FCirrovaCreateModuleAction(
	const FName InTypeId,
	FText InCategory,
	FText InMenuDescription,
	FText InTooltip,
	FText InKeywords)
	: FEdGraphSchemaAction(
		MoveTemp(InCategory),
		MoveTemp(InMenuDescription),
		MoveTemp(InTooltip),
		0,
		MoveTemp(InKeywords))
	, TypeId(InTypeId)
{
}

UEdGraphNode* FCirrovaCreateModuleAction::PerformAction(
	UEdGraph* ParentGraph,
	UEdGraphPin* FromPin,
	const FVector2f& Location,
	const bool bSelectNewNode)
{
	(void)bSelectNewNode;
	UCirrovaModuleGraphEdGraph* Graph = Cast<UCirrovaModuleGraphEdGraph>(ParentGraph);
	FCirrovaEditorController* Controller = Graph ? Graph->GetController() : nullptr;
	if (!Graph || !Controller)
	{
		return nullptr;
	}
	if (!Controller->CreateModuleAt(TypeId, FVector2D(Location)))
	{
		Graph->NotifyMessage(Controller->GetLastErrorText());
		return nullptr;
	}

	const FCirrovaEditorSelection Selection = Controller->GetSelection();
	if (Selection.Kind != ECirrovaSelectionKind::ModuleNode)
	{
		return nullptr;
	}
	const UCirrovaModuleGraphNode* FromNode = FromPin ? Cast<UCirrovaModuleGraphNode>(FromPin->GetOwningNode()) : nullptr;
	if (!FromPin || !FromNode)
	{
		return nullptr;
	}

	const int64 NewNodeId = Selection.Id;
	if (FromPin->Direction == EGPD_Output)
	{
		const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> Suggestions =
			Controller->GetConnectionSuggestions(FromNode->StableId, FromPin->PinName);
		for (const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion : Suggestions)
		{
			if (!Suggestion.bValid || Suggestion.TargetNodeId != NewNodeId)
			{
				continue;
			}
			TryConnect(*Graph, *Controller, Suggestion);
			break;
		}
	}
	else if (FromPin->Direction == EGPD_Input)
	{
		const FCirrovaGraphNodeVisual* NewNode = Controller->GetLayout().FindNode(NewNodeId);
		if (!NewNode)
		{
			return nullptr;
		}
		for (const FCirrovaGraphPinVisual& OutputPin : NewNode->OutputPins)
		{
			const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> Suggestions =
				Controller->GetConnectionSuggestions(NewNodeId, OutputPin.PortName);
			bool bConnected = false;
			for (const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion : Suggestions)
			{
				if (!Suggestion.bValid
					|| Suggestion.TargetNodeId != FromNode->StableId
					|| Suggestion.TargetPort != FromPin->PinName)
				{
					continue;
				}
				bConnected = TryConnect(*Graph, *Controller, Suggestion);
				break;
			}
			if (bConnected)
			{
				break;
			}
		}
	}
	return nullptr;
}
