#include "CirrovaModuleGraphConnectionDrawingPolicy.h"

#include "CirrovaEditorController.h"
#include "CirrovaEditorStyle.h"
#include "CirrovaModuleGraphEdGraph.h"
#include "CirrovaModuleGraphNode.h"
#include "EdGraph/EdGraphPin.h"
#include "EdGraph/EdGraphSchema.h"

FCirrovaModuleGraphConnectionDrawingPolicy::FCirrovaModuleGraphConnectionDrawingPolicy(
	const int32 InBackLayerID,
	const int32 InFrontLayerID,
	const float InZoomFactor,
	const FSlateRect& InClippingRect,
	FSlateWindowElementList& InDrawElements,
	UCirrovaModuleGraphEdGraph* InGraph
)
	: FConnectionDrawingPolicy(InBackLayerID, InFrontLayerID, InZoomFactor, InClippingRect, InDrawElements)
	, Graph(InGraph)
{
}

void FCirrovaModuleGraphConnectionDrawingPolicy::DetermineWiringStyle(
	UEdGraphPin* OutputPin,
	UEdGraphPin* InputPin,
	FConnectionParams& Params
)
{
	FConnectionDrawingPolicy::DetermineWiringStyle(OutputPin, InputPin, Params);

	const FCirrovaEditorStyle& Style = FCirrovaEditorStyle::Get();
	UCirrovaModuleGraphEdGraph* ProjectionGraph = Graph.Get();
	const UEdGraphSchema* Schema = ProjectionGraph ? ProjectionGraph->GetSchema() : nullptr;
	if (Schema)
	{
		const UEdGraphPin* DomainPin = OutputPin ? OutputPin : InputPin;
		if (DomainPin)
		{
			Params.WireColor = Schema->GetPinTypeColor(DomainPin->PinType);
			Params.WireColor.A = 1.0f;
		}
	}
	Params.WireThickness = 2.0f;

	if (!ProjectionGraph || !OutputPin || !InputPin)
	{
		return;
	}
	FCirrovaEditorController* Controller = ProjectionGraph->GetController();
	if (!Controller)
	{
		return;
	}
	int64 EdgeId = 0;
	if (!ProjectionGraph->FindEdgeIdByPins(OutputPin, InputPin, EdgeId))
	{
		return;
	}

	for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Controller->GetValidation().Diagnostics)
	{
		if (Diagnostic.EdgeId == EdgeId && Diagnostic.IsError())
		{
			Params.WireColor = Style.ErrorColor;
			Params.WireThickness = 2.6f;
			break;
		}
	}

	const FCirrovaEditorSelection& Selection = Controller->GetSelection();
	if (Selection.Kind == ECirrovaSelectionKind::ModuleEdge && Selection.Id == EdgeId)
	{
		Params.WireColor = Style.Selection;
		Params.WireThickness = 3.2f;
	}

	const UCirrovaModuleGraphNode* SourceNode = Cast<UCirrovaModuleGraphNode>(OutputPin->GetOwningNode());
	const UCirrovaModuleGraphNode* TargetNode = Cast<UCirrovaModuleGraphNode>(InputPin->GetOwningNode());
	if ((SourceNode && SourceNode->bDimmed) || (TargetNode && TargetNode->bDimmed))
	{
		Params.WireColor = FLinearColor::LerpUsingHSV(Params.WireColor, FLinearColor(0.2f, 0.2f, 0.22f, 1.0f), 0.55f);
		Params.WireColor.A = 1.0f;
	}
}
