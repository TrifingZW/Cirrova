#include "CirrovaModuleGraphEdGraph.h"

#include "CirrovaEditorController.h"
#include "CirrovaModuleGraphNode.h"
#include "CirrovaModuleGraphSchema.h"
#include "EdGraph/EdGraphPin.h"
#include "Engine/Texture2D.h"
#include "Logging/TokenizedMessage.h"
#include "Styling/SlateBrush.h"

namespace
{
	void AppendPinModels(UCirrovaModuleGraphNode& Node, const TArray<FCirrovaGraphPinVisual>& Pins)
	{
		for (const FCirrovaGraphPinVisual& Pin : Pins)
		{
			FCirrovaGraphPinModel Model;
			Model.Name = Pin.PortName;
			Model.Domain = Pin.Domain;
			Model.bInput = Pin.bInput;
			Model.bBidirectional = Pin.bBidirectional;
			Model.MaxConnections = Pin.MaxConnections;
			Model.UsedConnections = Pin.UsedConnections;
			Model.bConnected = Pin.bConnected;
			Model.Label = Pin.Label;
			Model.Tooltip = Pin.Tooltip;
			Node.PinModels.Add(MoveTemp(Model));
		}
	}
}

UCirrovaModuleGraphEdGraph::UCirrovaModuleGraphEdGraph()
{
	Schema = UCirrovaModuleGraphSchema::StaticClass();
}

void UCirrovaModuleGraphEdGraph::RebuildFromController()
{
	if (!Controller)
	{
		return;
	}

	bSyncing = true;
	const TArray<TObjectPtr<UEdGraphNode>> OldNodes = Nodes;
	Nodes.Reset();
	for (UEdGraphNode* OldNode : OldNodes)
	{
		if (!OldNode)
		{
			continue;
		}
		OldNode->BreakAllNodeLinks();
		OldNode->DestroyNode();
	}

	const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot = Controller->GetSnapshot();
	const CirrovaAuthoring::FCirrovaDefinitionEditorValidation& Validation = Controller->GetValidation();
	const FCirrovaGraphLayout& Layout = Controller->GetLayout();
	const UCirrovaModuleGraph* Graph = Snapshot.GetModuleGraph();
	if (!Graph)
	{
		NotifyGraphChanged();
		bSyncing = false;
		return;
	}

	TMap<int64, UCirrovaModuleGraphNode*> NodeByStableId;

	const auto CreateNode = [this, &Layout, &Validation](
		const int64 StableId,
		const bool bIsSource,
		const FName TypeId,
		const FName Channel,
		const bool bEnabled,
		const TSoftObjectPtr<UTexture2D>& Icon) -> UCirrovaModuleGraphNode*
	{
		const FCirrovaGraphNodeVisual* Visual = Layout.FindNode(StableId);

		UCirrovaModuleGraphNode* Node = NewObject<UCirrovaModuleGraphNode>(this, NAME_None, RF_Transient);
		Node->StableId = StableId;
		Node->bIsSource = bIsSource;
		Node->TypeId = TypeId;
		Node->Channel = Channel;
		Node->bEnabled = bEnabled;
		Node->ModuleIcon = Icon;

		if (const UTexture2D* Texture = Icon.LoadSynchronous())
		{
			Node->IconBrush = MakeShared<FSlateBrush>();
			Node->IconBrush->SetResourceObject(const_cast<UTexture2D*>(Texture));
			Node->IconBrush->ImageSize = FVector2D(16.0, 16.0);
			Node->IconBrush->DrawAs = ESlateBrushDrawType::Image;
		}

		if (Visual)
		{
			Node->Title = Visual->Title;
			Node->Subtitle = Visual->Subtitle;
			Node->TooltipText = Visual->Tooltip;
			Node->HeaderColor = Visual->HeaderColor;
			Node->bDimmed = Visual->bDimmed;
			AppendPinModels(*Node, Visual->InputPins);
			AppendPinModels(*Node, Visual->OutputPins);
		}
		else
		{
			Node->Title = bIsSource ? Channel.ToString() : TypeId.ToString();
			Node->TooltipText = Node->Title;
		}

		FString DiagnosticText;
		for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Validation.Diagnostics)
		{
			if (Diagnostic.NodeId == StableId)
			{
				DiagnosticText += Diagnostic.ToText();
				DiagnosticText += TEXT("\n");
			}
		}
		if (Visual && Visual->bError)
		{
			Node->bHasCompilerMessage = true;
			Node->ErrorType = EMessageSeverity::Error;
			Node->ErrorMsg = DiagnosticText;
		}
		else if (Visual && Visual->bWarning)
		{
			Node->bHasCompilerMessage = true;
			Node->ErrorType = EMessageSeverity::Warning;
			Node->ErrorMsg = DiagnosticText;
		}

		Node->CreateNewGuid();
		Node->AllocateDefaultPins();

		const FVector2D Position = Controller->GetNodePosition(StableId);
		Node->SetPosition(FVector2f(static_cast<float>(Position.X), static_cast<float>(Position.Y)));

		Nodes.Add(Node);
		return Node;
	};

	for (const FCirrovaGraphSource& Source : Graph->Sources)
	{
		if (UCirrovaModuleGraphNode* Node = CreateNode(
			Source.StableId, true, NAME_None, Source.Channel, true, TSoftObjectPtr<UTexture2D>()))
		{
			NodeByStableId.Add(Source.StableId, Node);
		}
	}
	for (const FCirrovaGraphModule& Module : Graph->Modules)
	{
		const FName TypeId = Module.Module ? Module.Module->TypeId : NAME_None;
		const TSoftObjectPtr<UTexture2D> Icon = Module.Module ? Module.Module->Icon : TSoftObjectPtr<UTexture2D>();
		if (UCirrovaModuleGraphNode* Node = CreateNode(
			Module.StableId, false, TypeId, NAME_None, Module.bEnabled, Icon))
		{
			NodeByStableId.Add(Module.StableId, Node);
		}
	}

	for (const FCirrovaGraphEdge& Edge : Graph->Edges)
	{
		UCirrovaModuleGraphNode* const* SourceNodePtr = NodeByStableId.Find(Edge.Source.NodeId);
		UCirrovaModuleGraphNode* const* TargetNodePtr = NodeByStableId.Find(Edge.Target.NodeId);
		if (!SourceNodePtr || !TargetNodePtr)
		{
			continue;
		}
		UCirrovaModuleGraphNode* SourceNode = *SourceNodePtr;
		UCirrovaModuleGraphNode* TargetNode = *TargetNodePtr;

		UEdGraphPin* SourcePin = SourceNode->FindPortPin(Edge.Source.Port, false);
		if (!SourcePin)
		{
			SourcePin = SourceNode->FindPortPin(Edge.Source.Port, true);
		}
		UEdGraphPin* TargetPin = TargetNode->FindPortPin(Edge.Target.Port, true);
		if (!TargetPin)
		{
			TargetPin = TargetNode->FindPortPin(Edge.Target.Port, false);
		}
		if (SourcePin && TargetPin && SourcePin != TargetPin)
		{
			SourcePin->MakeLinkTo(TargetPin, false);
		}
	}

	NotifyGraphChanged();
	bSyncing = false;
}

UCirrovaModuleGraphNode* UCirrovaModuleGraphEdGraph::FindNodeByStableId(const int64 StableId) const
{
	for (UEdGraphNode* Node : Nodes)
	{
		if (UCirrovaModuleGraphNode* ProjectionNode = Cast<UCirrovaModuleGraphNode>(Node))
		{
			if (ProjectionNode->StableId == StableId)
			{
				return ProjectionNode;
			}
		}
	}
	return nullptr;
}

bool UCirrovaModuleGraphEdGraph::FindEdgeIdByPins(const UEdGraphPin* A, const UEdGraphPin* B, int64& OutEdgeId) const
{
	if (!Controller || !A || !B)
	{
		return false;
	}
	const UEdGraphPin* SourcePin = A;
	const UEdGraphPin* TargetPin = B;
	if (SourcePin->Direction == EGPD_Input && TargetPin->Direction == EGPD_Output)
	{
		Swap(SourcePin, TargetPin);
	}
	if (SourcePin->Direction != EGPD_Output || TargetPin->Direction != EGPD_Input)
	{
		return false;
	}
	const UCirrovaModuleGraphNode* SourceNode = Cast<UCirrovaModuleGraphNode>(SourcePin->GetOwningNode());
	const UCirrovaModuleGraphNode* TargetNode = Cast<UCirrovaModuleGraphNode>(TargetPin->GetOwningNode());
	if (!SourceNode || !TargetNode)
	{
		return false;
	}
	const UCirrovaModuleGraph* Graph = Controller->GetSnapshot().GetModuleGraph();
	if (!Graph)
	{
		return false;
	}
	for (const FCirrovaGraphEdge& Edge : Graph->Edges)
	{
		if (Edge.Source.NodeId == SourceNode->StableId
			&& Edge.Source.Port == SourcePin->PinName
			&& Edge.Target.NodeId == TargetNode->StableId
			&& Edge.Target.Port == TargetPin->PinName)
		{
			OutEdgeId = Edge.StableId;
			return true;
		}
	}
	return false;
}

TArray<int64> UCirrovaModuleGraphEdGraph::FindEdgeIdsOnPin(const UEdGraphPin& Pin) const
{
	TArray<int64> Result;
	if (!Controller)
	{
		return Result;
	}
	const UCirrovaModuleGraphNode* Node = Cast<UCirrovaModuleGraphNode>(Pin.GetOwningNode());
	if (!Node)
	{
		return Result;
	}
	const UCirrovaModuleGraph* Graph = Controller->GetSnapshot().GetModuleGraph();
	if (!Graph)
	{
		return Result;
	}
	for (const FCirrovaGraphEdge& Edge : Graph->Edges)
	{
		if (Pin.Direction == EGPD_Input)
		{
			if (Edge.Target.NodeId == Node->StableId && Edge.Target.Port == Pin.PinName)
			{
				Result.Add(Edge.StableId);
			}
		}
		else if (Edge.Source.NodeId == Node->StableId && Edge.Source.Port == Pin.PinName)
		{
			Result.Add(Edge.StableId);
		}
	}
	return Result;
}

void UCirrovaModuleGraphEdGraph::NotifyMessage(const FString& Message) const
{
	if (OnMessage)
	{
		OnMessage(Message);
	}
}
