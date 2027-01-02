#include "CirrovaModuleGraphSchema.h"

#include "CirrovaAuthoring.h"
#include "CirrovaEditorController.h"
#include "CirrovaEditorGraphUtils.h"
#include "CirrovaEditorStyle.h"
#include "CirrovaEditorTypes.h"
#include "CirrovaInputContract.h"
#include "CirrovaModuleGraphActions.h"
#include "CirrovaModuleGraphConnectionDrawingPolicy.h"
#include "CirrovaModuleGraphEdGraph.h"
#include "CirrovaModuleGraphNode.h"
#include "EdGraph/EdGraph.h"
#include "EdGraph/EdGraphNode.h"
#include "EdGraph/EdGraphPin.h"
#include "Framework/Commands/UIAction.h"
#include "Styling/AppStyle.h"
#include "ToolMenuSection.h"
#include "ToolMenus.h"

#define LOCTEXT_NAMESPACE "CirrovaModuleGraphSchema"

namespace
{
	struct FPinEndpoint
	{
		const UEdGraphPin* Pin = nullptr;
		int64 NodeId = 0;
		FName Port;
		bool bInput = true;
		bool bBidirectional = false;
	};

	struct FResolvedConnection
	{
		int64 SourceNodeId = 0;
		FName SourcePort;
		int64 TargetNodeId = 0;
		FName TargetPort;
		int64 ReplacementEdgeId = 0;
		bool bValid = false;
		FString Message;
	};

	UCirrovaModuleGraphEdGraph* GetProjectionGraph(const UEdGraph* Graph)
	{
		return const_cast<UCirrovaModuleGraphEdGraph*>(Cast<UCirrovaModuleGraphEdGraph>(Graph));
	}

	bool ResolveEndpoint(const UEdGraphPin* Pin, FPinEndpoint& Out)
	{
		if (!Pin)
		{
			return false;
		}
		const UCirrovaModuleGraphNode* Node = Cast<UCirrovaModuleGraphNode>(Pin->GetOwningNode());
		if (!Node)
		{
			return false;
		}
		Out.Pin = Pin;
		Out.NodeId = Node->StableId;
		Out.Port = Pin->PinName;
		Out.bInput = Pin->Direction == EGPD_Input;
		if (const FCirrovaGraphPinModel* Model = Node->FindPinModel(Pin->PinName, Out.bInput))
		{
			Out.bBidirectional = Model->bBidirectional;
		}
		return true;
	}

	FString SuggestionMessage(const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion)
	{
		const FString Joined = CirrovaAuthoring::Diagnostics::JoinText(Suggestion.Diagnostics, TEXT("；"));
		if (!Joined.IsEmpty())
		{
			return Joined;
		}
		return Suggestion.SummaryText;
	}

	const CirrovaAuthoring::FCirrovaConnectionSuggestion* FindSuggestion(
		const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion>& Suggestions,
		const int64 SourceNodeId,
		const FName SourcePort,
		const int64 TargetNodeId,
		const FName TargetPort
	)
	{
		return Suggestions.FindByPredicate(
			[SourceNodeId, SourcePort, TargetNodeId, TargetPort](const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion)
			{
				return Suggestion.SourceNodeId == SourceNodeId
					&& Suggestion.SourcePort == SourcePort
					&& Suggestion.TargetNodeId == TargetNodeId
					&& Suggestion.TargetPort == TargetPort;
			});
	}

	FResolvedConnection ResolveConnection(
		UCirrovaModuleGraphEdGraph& Graph,
		FCirrovaEditorController& Controller,
		const UEdGraphPin* PinA,
		const UEdGraphPin* PinB
	)
	{
		FResolvedConnection Result;
		FPinEndpoint A;
		FPinEndpoint B;
		if (!ResolveEndpoint(PinA, A) || !ResolveEndpoint(PinB, B))
		{
			Result.Message = TEXT("只能连接载具模块图的端口。");
			return Result;
		}
		if (A.NodeId == B.NodeId)
		{
			Result.Message = TEXT("不能连接同一节点的端口。");
			return Result;
		}

		// 双向端口两侧引脚共享同一个端口：任意一枚都可作源或目标。
		const auto CanBeSource = [](const FPinEndpoint& Endpoint)
		{
			return !Endpoint.bInput || Endpoint.bBidirectional;
		};
		const auto CanBeTarget = [](const FPinEndpoint& Endpoint)
		{
			return Endpoint.bInput || Endpoint.bBidirectional;
		};
		FPinEndpoint Source = A;
		FPinEndpoint Target = B;
		if (!(CanBeSource(Source) && CanBeTarget(Target)))
		{
			Swap(Source, Target);
		}
		if (!(CanBeSource(Source) && CanBeTarget(Target)))
		{
			Result.Message = TEXT("只能从输出端口连接到输入端口。");
			return Result;
		}

		const CirrovaSimulation::EDomain SourceDomain = UCirrovaModuleGraphNode::PinCategoryToDomain(Source.Pin->PinType.PinCategory);
		const CirrovaSimulation::EDomain TargetDomain = UCirrovaModuleGraphNode::PinCategoryToDomain(Target.Pin->PinType.PinCategory);
		if (SourceDomain != TargetDomain)
		{
			Result.Message = FString::Printf(
				TEXT("端口物理域不匹配：源为 %s，目标为 %s。"),
				*UCirrovaModuleGraphNode::DomainDisplayName(SourceDomain),
				*UCirrovaModuleGraphNode::DomainDisplayName(TargetDomain));
			return Result;
		}

		Result.SourceNodeId = Source.NodeId;
		Result.SourcePort = Source.Port;
		Result.TargetNodeId = Target.NodeId;
		Result.TargetPort = Target.Port;

		FString DirectMessage;
		const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> Suggestions =
			Controller.GetConnectionSuggestions(Source.NodeId, Source.Port);
		if (const CirrovaAuthoring::FCirrovaConnectionSuggestion* Suggestion =
			FindSuggestion(Suggestions, Source.NodeId, Source.Port, Target.NodeId, Target.Port))
		{
			if (Suggestion->bValid)
			{
				Result.bValid = true;
				return Result;
			}
			DirectMessage = SuggestionMessage(*Suggestion);
		}
		else
		{
			DirectMessage = TEXT("目标端口不存在或类型不兼容。");
		}

		{
			const TArray<int64> TargetEdges = Graph.FindEdgeIdsOnPin(*Target.Pin);
			if (TargetEdges.Num() == 1)
			{
				const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> Excluded =
					Controller.GetConnectionSuggestionsExcludingEdge(Source.NodeId, Source.Port, TargetEdges[0]);
				if (const CirrovaAuthoring::FCirrovaConnectionSuggestion* Suggestion =
					FindSuggestion(Excluded, Source.NodeId, Source.Port, Target.NodeId, Target.Port))
				{
					if (Suggestion->bValid)
					{
						Result.ReplacementEdgeId = TargetEdges[0];
						Result.bValid = true;
						return Result;
					}
				}
			}

			const TArray<int64> SourceEdges = Graph.FindEdgeIdsOnPin(*Source.Pin);
			if (TargetEdges.IsEmpty() && SourceEdges.Num() == 1)
			{
				const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> Excluded =
					Controller.GetConnectionSuggestionsExcludingEdge(Source.NodeId, Source.Port, SourceEdges[0]);
				if (const CirrovaAuthoring::FCirrovaConnectionSuggestion* Suggestion =
					FindSuggestion(Excluded, Source.NodeId, Source.Port, Target.NodeId, Target.Port))
				{
					if (Suggestion->bValid)
					{
						Result.ReplacementEdgeId = SourceEdges[0];
						Result.bValid = true;
						return Result;
					}
				}
			}
		}

		Result.Message = DirectMessage.IsEmpty() ? FString(TEXT("无法连接该端口。")) : DirectMessage;
		return Result;
	}
}

FLinearColor UCirrovaModuleGraphSchema::GetPinTypeColor(const FEdGraphPinType& PinType) const
{
	return FCirrovaEditorStyle::Get().GetDomainColor(UCirrovaModuleGraphNode::PinCategoryToDomain(PinType.PinCategory));
}

void UCirrovaModuleGraphSchema::GetGraphContextActions(FGraphContextMenuBuilder& ContextMenuBuilder) const
{
	UCirrovaModuleGraphEdGraph* Graph = GetProjectionGraph(ContextMenuBuilder.CurrentGraph);
	FCirrovaEditorController* Controller = Graph ? Graph->GetController() : nullptr;
	if (!Graph || !Controller)
	{
		return;
	}

	for (const FCirrovaInputContractEntry& Entry : Controller->GetSnapshot().InputContract)
	{
		const FString ChannelText = Entry.Name.ToString();
		const FString TypeText = CirrovaEditorGraph::DescribeInputContractValueType(Entry.Type);
		const FString DescriptionText = Entry.Description.ToString();
		const FText Tooltip = FText::FromString(DescriptionText.IsEmpty()
			? FString::Printf(TEXT("输入源 · %s"), *TypeText)
			: FString::Printf(TEXT("输入源 · %s\n%s"), *TypeText, *DescriptionText));
		const FText Keywords = FText::FromString(FString::Printf(
			TEXT("%s %s %s 输入 输入源"),
			*ChannelText,
			*TypeText,
			*DescriptionText));
		ContextMenuBuilder.AddAction(MakeShared<FCirrovaCreateSourceAction>(Entry.Name, Tooltip, Keywords));
	}

	for (const CirrovaAuthoring::FCirrovaModuleTypeInfo& Info : Controller->GetModuleLibrary())
	{
		const FString TypeIdText = Info.TypeId.ToString();
		const FString DisplayNameText = Info.DisplayName.IsEmpty() ? TypeIdText : Info.DisplayName.ToString();
		const FString CategoryText = CirrovaEditorGraph::DescribeModuleCategory(Info.Category);
		const FString DescriptionText = Info.Description.ToString();
		const FText Keywords = FText::FromString(FString::Printf(
			TEXT("%s %s %s %s %s"),
			*TypeIdText,
			*DisplayNameText,
			*DescriptionText,
			*CategoryText,
			*Info.Describe()));
		ContextMenuBuilder.AddAction(MakeShared<FCirrovaCreateModuleAction>(
			Info.TypeId,
			FText::FromString(CategoryText),
			Info.DisplayName.IsEmpty() ? FText::FromString(TypeIdText) : Info.DisplayName,
			Info.Description,
			Keywords));
	}
}

void UCirrovaModuleGraphSchema::GetContextMenuActions(UToolMenu* Menu, UGraphNodeContextMenuContext* Context) const
{
	if (!Menu || !Context)
	{
		return;
	}
	UCirrovaModuleGraphEdGraph* Graph = GetProjectionGraph(Context->Graph.Get());
	FCirrovaEditorController* Controller = Graph ? Graph->GetController() : nullptr;
	if (!Controller)
	{
		return;
	}

	if (Context->Pin)
	{
		FToolMenuSection& Section = Menu->AddSection("CirrovaGraphPinActions", LOCTEXT("PinActions", "端口"));
		UEdGraphPin* Pin = const_cast<UEdGraphPin*>(Context->Pin);
		Section.AddMenuEntry(
			FName(TEXT("Cirrova.DisconnectPin")),
			LOCTEXT("DisconnectPin", "断开该端口全部连接"),
			LOCTEXT("DisconnectPinTooltip", "移除连接在该端口上的全部边"),
			FSlateIcon(FAppStyle::GetAppStyleSetName(), "Icons.Unlink"),
			FExecuteAction::CreateLambda([Pin]()
			{
				if (Pin && Pin->GetOwningNode() && Pin->GetOwningNode()->GetSchema())
				{
					Pin->GetOwningNode()->GetSchema()->BreakPinLinks(*Pin, false);
				}
			}));
	}

	if (Context->Node)
	{
		UCirrovaModuleGraphNode* Node = Cast<UCirrovaModuleGraphNode>(const_cast<UEdGraphNode*>(Context->Node.Get()));
		FToolMenuSection& Section = Menu->AddSection("CirrovaGraphNodeActions", LOCTEXT("NodeActions", "节点"));
		Section.AddMenuEntry(
			FName(TEXT("Cirrova.CopySelection")),
			LOCTEXT("CopySelection", "复制"),
			LOCTEXT("CopySelectionTooltip", "复制所选节点"),
			FSlateIcon(FAppStyle::GetAppStyleSetName(), "Icons.Duplicate"),
			FExecuteAction::CreateLambda([Controller, Graph]()
			{
				if (!Controller->CopySelection())
				{
					Graph->NotifyMessage(Controller->GetLastErrorText());
				}
			}));
		Section.AddMenuEntry(
			FName(TEXT("Cirrova.DeleteSelection")),
			LOCTEXT("DeleteSelection", "删除"),
			LOCTEXT("DeleteSelectionTooltip", "删除所选节点或边"),
			FSlateIcon(FAppStyle::GetAppStyleSetName(), "Icons.Delete"),
			FExecuteAction::CreateLambda([Controller, Graph]()
			{
				if (!Controller->DeleteSelection())
				{
					Graph->NotifyMessage(Controller->GetLastErrorText());
				}
			}));
		if (Node)
		{
			const int64 StableId = Node->StableId;
			Section.AddMenuEntry(
				FName(TEXT("Cirrova.DisconnectNode")),
				LOCTEXT("DisconnectNode", "断开所有边"),
				LOCTEXT("DisconnectNodeTooltip", "移除该节点的全部连接"),
				FSlateIcon(FAppStyle::GetAppStyleSetName(), "Icons.Unlink"),
				FExecuteAction::CreateLambda([Controller, StableId]()
				{
					Controller->DisconnectNodeEdges(StableId);
				}));
			if (!Node->bIsSource)
			{
				const bool bEnabled = Node->bEnabled;
				Section.AddMenuEntry(
					FName(TEXT("Cirrova.ToggleModuleEnabled")),
					bEnabled ? LOCTEXT("DisableModule", "禁用模块") : LOCTEXT("EnableModule", "启用模块"),
					LOCTEXT("ToggleModuleEnabledTooltip", "切换模块启用状态"),
					FSlateIcon(FAppStyle::GetAppStyleSetName(), bEnabled ? "Icons.Hidden" : "Icons.Visible"),
					FExecuteAction::CreateLambda([Controller, StableId, bEnabled]()
					{
						Controller->SetModuleEnabled(StableId, !bEnabled);
					}));
			}
		}
	}
}

const FPinConnectionResponse UCirrovaModuleGraphSchema::CanCreateConnection(const UEdGraphPin* A, const UEdGraphPin* B) const
{
	UCirrovaModuleGraphEdGraph* Graph = A && A->GetOwningNode() ? GetProjectionGraph(A->GetOwningNode()->GetGraph()) : nullptr;
	FCirrovaEditorController* Controller = Graph ? Graph->GetController() : nullptr;
	if (!Graph || !Controller)
	{
		return FPinConnectionResponse(CONNECT_RESPONSE_DISALLOW, TEXT("载具图未初始化。"));
	}
	const FResolvedConnection Resolved = ResolveConnection(*Graph, *Controller, A, B);
	if (Resolved.bValid)
	{
		return FPinConnectionResponse(CONNECT_RESPONSE_MAKE, FString());
	}
	return FPinConnectionResponse(CONNECT_RESPONSE_DISALLOW, Resolved.Message);
}

bool UCirrovaModuleGraphSchema::TryCreateConnection(UEdGraphPin* A, UEdGraphPin* B) const
{
	UCirrovaModuleGraphEdGraph* Graph = A && A->GetOwningNode() ? GetProjectionGraph(A->GetOwningNode()->GetGraph()) : nullptr;
	FCirrovaEditorController* Controller = Graph ? Graph->GetController() : nullptr;
	if (!Graph || !Controller)
	{
		return false;
	}
	const FResolvedConnection Resolved = ResolveConnection(*Graph, *Controller, A, B);
	if (!Resolved.bValid)
	{
		Graph->NotifyMessage(Resolved.Message);
		return false;
	}

	bool bCreated = false;
	if (Resolved.ReplacementEdgeId > 0)
	{
		bCreated = Controller->ReconnectEdge(
			Resolved.ReplacementEdgeId,
			Resolved.SourceNodeId,
			Resolved.SourcePort,
			Resolved.TargetNodeId,
			Resolved.TargetPort);
	}
	else
	{
		bCreated = Controller->CreateConnection(
			Resolved.SourceNodeId,
			Resolved.SourcePort,
			Resolved.TargetNodeId,
			Resolved.TargetPort);
	}
	if (!bCreated)
	{
		const FString Error = Controller->GetLastErrorText();
		Graph->NotifyMessage(Error.IsEmpty() ? Resolved.Message : Error);
	}
	return bCreated;
}

void UCirrovaModuleGraphSchema::BreakPinLinks(UEdGraphPin& TargetPin, bool bSendsNodeNotification) const
{
	(void)bSendsNodeNotification;
	UCirrovaModuleGraphEdGraph* Graph = TargetPin.GetOwningNode() ? GetProjectionGraph(TargetPin.GetOwningNode()->GetGraph()) : nullptr;
	FCirrovaEditorController* Controller = Graph ? Graph->GetController() : nullptr;
	if (!Graph || !Controller)
	{
		return;
	}
	const TArray<UEdGraphPin*> LinkedPins = TargetPin.LinkedTo;
	for (UEdGraphPin* OtherPin : LinkedPins)
	{
		if (!OtherPin)
		{
			continue;
		}
		int64 EdgeId = 0;
		if (Graph->FindEdgeIdByPins(&TargetPin, OtherPin, EdgeId))
		{
			Controller->DeleteEdge(EdgeId);
		}
	}
}

void UCirrovaModuleGraphSchema::BreakSinglePinLink(UEdGraphPin* SourcePin, UEdGraphPin* TargetPin) const
{
	if (!SourcePin || !TargetPin || !SourcePin->GetOwningNode())
	{
		return;
	}
	UCirrovaModuleGraphEdGraph* Graph = GetProjectionGraph(SourcePin->GetOwningNode()->GetGraph());
	FCirrovaEditorController* Controller = Graph ? Graph->GetController() : nullptr;
	if (!Graph || !Controller)
	{
		return;
	}
	int64 EdgeId = 0;
	if (Graph->FindEdgeIdByPins(SourcePin, TargetPin, EdgeId))
	{
		Controller->DeleteEdge(EdgeId);
	}
}

void UCirrovaModuleGraphSchema::OnPinConnectionDoubleCicked(
	UEdGraphPin* PinA,
	UEdGraphPin* PinB,
	const FVector2f& GraphPosition
) const
{
	(void)GraphPosition;
	if (!PinA || !PinA->GetOwningNode())
	{
		return;
	}
	UCirrovaModuleGraphEdGraph* Graph = GetProjectionGraph(PinA->GetOwningNode()->GetGraph());
	FCirrovaEditorController* Controller = Graph ? Graph->GetController() : nullptr;
	if (!Graph || !Controller)
	{
		return;
	}
	int64 EdgeId = 0;
	if (!Graph->FindEdgeIdByPins(PinA, PinB, EdgeId))
	{
		return;
	}
	FCirrovaEditorSelection Selection;
	Selection.Kind = ECirrovaSelectionKind::ModuleEdge;
	Selection.Id = EdgeId;
	Controller->SetSelection(Selection);
}

FConnectionDrawingPolicy* UCirrovaModuleGraphSchema::CreateConnectionDrawingPolicy(
	const int32 InBackLayerID,
	const int32 InFrontLayerID,
	const float InZoomFactor,
	const FSlateRect& InClippingRect,
	FSlateWindowElementList& InDrawElements,
	UEdGraph* InGraphObj
) const
{
	return new FCirrovaModuleGraphConnectionDrawingPolicy(
		InBackLayerID,
		InFrontLayerID,
		InZoomFactor,
		InClippingRect,
		InDrawElements,
		GetProjectionGraph(InGraphObj));
}

#undef LOCTEXT_NAMESPACE
