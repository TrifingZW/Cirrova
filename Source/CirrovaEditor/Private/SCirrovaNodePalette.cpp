#include "SCirrovaNodePalette.h"

#include "CirrovaEditorController.h"
#include "CirrovaEditorGraphUtils.h"
#include "CirrovaEditorStyle.h"
#include "CirrovaGraphLayout.h"
#include "CirrovaInputContract.h"
#include "CirrovaModule.h"
#include "CirrovaModuleClassCatalog.h"
#include "CirrovaModuleGraphEdGraph.h"
#include "CirrovaModuleGraphNode.h"
#include "CirrovaModuleGraphSchema.h"
#include "EdGraph/EdGraph.h"
#include "EdGraph/EdGraphPin.h"
#include "Engine/Texture2D.h"
#include "Framework/Application/SlateApplication.h"
#include "Input/Events.h"
#include "Styling/AppStyle.h"
#include "Styling/SlateBrush.h"
#include "Styling/StyleColors.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SSearchBox.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/SNullWidget.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/SToolTip.h"
#include "Widgets/Text/STextBlock.h"
#include "Widgets/Views/SExpanderArrow.h"
#include "Widgets/Views/STableRow.h"
#include "Widgets/Views/STreeView.h"

#define LOCTEXT_NAMESPACE "SCirrovaNodePalette"

struct FCirrovaPaletteTreeItem
{
	bool bIsCategory = false;
	bool bIsHint = false;
	FString Title;
	bool bInputContract = false;
	FName TypeId;
	FName ContractChannel;
	FString Subtitle;
	FString Tooltip;
	FString SearchText;
	FLinearColor Accent = FLinearColor::White;
	TSharedPtr<FSlateBrush> IconBrush;
	TArray<TSharedPtr<FCirrovaPaletteTreeItem>> Children;
};

TSharedRef<FCirrovaPaletteDragDropOp> FCirrovaPaletteDragDropOp::New(
	const bool bInInputContract,
	const FName InTypeId,
	const FName InContractChannel
)
{
	TSharedRef<FCirrovaPaletteDragDropOp> Op = MakeShared<FCirrovaPaletteDragDropOp>();
	Op->bInputContract = bInInputContract;
	Op->TypeId = InTypeId;
	Op->ContractChannel = InContractChannel;
	Op->Construct();
	return Op;
}

bool FCirrovaPaletteDragDropOp::IsSupportedBySchema(const UEdGraphSchema* Schema) const
{
	return Cast<const UCirrovaModuleGraphSchema>(Schema) != nullptr;
}

FReply FCirrovaPaletteDragDropOp::DroppedOnPanel(
	const TSharedRef<SWidget>& Panel,
	const FVector2f& ScreenPosition,
	const FVector2f& GraphPosition,
	UEdGraph& Graph
)
{
	(void)Panel;
	(void)ScreenPosition;
	UCirrovaModuleGraphEdGraph* ModuleGraph = Cast<UCirrovaModuleGraphEdGraph>(&Graph);
	FCirrovaEditorController* Controller = ModuleGraph ? ModuleGraph->GetController() : nullptr;
	if (!Controller)
	{
		return FReply::Unhandled();
	}

	bool bOk = false;
	if (bInputContract)
	{
		bOk = Controller->CreateInputContractSourceAt(ContractChannel, FVector2D(GraphPosition));
	}
	else if (!TypeId.IsNone())
	{
		bOk = Controller->CreateModuleAt(TypeId, FVector2D(GraphPosition));
	}
	if (!bOk)
	{
		ModuleGraph->NotifyMessage(Controller->GetLastErrorText());
	}
	return FReply::Handled();
}

FReply FCirrovaPaletteDragDropOp::DroppedOnPin(const FVector2f& ScreenPosition, const FVector2f& GraphPosition)
{
	(void)ScreenPosition;
	UEdGraphPin* Pin = GetHoveredPin();
	if (!Pin)
	{
		return FReply::Unhandled();
	}
	UCirrovaModuleGraphNode* TargetNode = Cast<UCirrovaModuleGraphNode>(Pin->GetOwningNode());
	if (!TargetNode)
	{
		return FReply::Unhandled();
	}
	UCirrovaModuleGraphEdGraph* ModuleGraph = Cast<UCirrovaModuleGraphEdGraph>(TargetNode->GetGraph());
	FCirrovaEditorController* Controller = ModuleGraph ? ModuleGraph->GetController() : nullptr;
	if (!Controller)
	{
		return FReply::Unhandled();
	}

	const int64 TargetStableId = TargetNode->StableId;
	const FName TargetPort = Pin->PinName;
	const EEdGraphPinDirection TargetDirection = Pin->Direction;

	if (bInputContract && TargetDirection == EGPD_Input && !TargetNode->bIsSource)
	{
		const FVector2D SourcePos = Controller->AvoidNodeOverlap(
			FVector2D(GraphPosition.X - 260.0, GraphPosition.Y - 36.0),
			FCirrovaGraphLayout::NodeSizeForPins(0, 1));
		if (!Controller->CreateInputContractSourceConnectedAt(ContractChannel, SourcePos, TargetStableId, TargetPort))
		{
			ModuleGraph->NotifyMessage(Controller->GetLastErrorText());
		}
		return FReply::Handled();
	}

	if (TypeId.IsNone())
	{
		return FReply::Unhandled();
	}

	if (!Controller->CreateModuleAt(TypeId, FVector2D(GraphPosition)))
	{
		ModuleGraph->NotifyMessage(Controller->GetLastErrorText());
		return FReply::Handled();
	}

	const FCirrovaEditorSelection Selection = Controller->GetSelection();
	if (Selection.Kind != ECirrovaSelectionKind::ModuleNode)
	{
		return FReply::Handled();
	}
	const int64 NewId = Selection.Id;
	const FCirrovaGraphNodeVisual* NewVisual = Controller->GetLayout().FindNode(NewId);
	if (!NewVisual)
	{
		return FReply::Handled();
	}

	if (TargetDirection == EGPD_Output)
	{
		TArray<FName> NewInputPorts;
		NewInputPorts.Reserve(NewVisual->InputPins.Num());
		for (const FCirrovaGraphPinVisual& NewInput : NewVisual->InputPins)
		{
			NewInputPorts.Add(NewInput.PortName);
		}
		const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> Suggestions =
			Controller->GetConnectionSuggestions(TargetStableId, TargetPort);
		for (const FName NewInputPort : NewInputPorts)
		{
			for (const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion : Suggestions)
			{
				if (!Suggestion.bValid || Suggestion.TargetNodeId != NewId || Suggestion.TargetPort != NewInputPort)
				{
					continue;
				}
				if (Controller->CreateConnection(Suggestion.SourceNodeId, Suggestion.SourcePort, Suggestion.TargetNodeId, Suggestion.TargetPort))
				{
					return FReply::Handled();
				}
			}
		}
		return FReply::Handled();
	}

	if (TargetDirection == EGPD_Input)
	{
		TArray<FName> NewOutputPorts;
		NewOutputPorts.Reserve(NewVisual->OutputPins.Num());
		for (const FCirrovaGraphPinVisual& NewOutput : NewVisual->OutputPins)
		{
			NewOutputPorts.Add(NewOutput.PortName);
		}
		for (const FName NewOutputPort : NewOutputPorts)
		{
			const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> Suggestions =
				Controller->GetConnectionSuggestions(NewId, NewOutputPort);
			for (const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion : Suggestions)
			{
				if (!Suggestion.bValid || Suggestion.TargetNodeId != TargetStableId || Suggestion.TargetPort != TargetPort)
				{
					continue;
				}
				if (Controller->CreateConnection(Suggestion.SourceNodeId, Suggestion.SourcePort, Suggestion.TargetNodeId, Suggestion.TargetPort))
				{
					return FReply::Handled();
				}
			}
		}
		return FReply::Handled();
	}

	return FReply::Unhandled();
}

namespace
{
	TSharedPtr<FSlateBrush> MakeModuleIconBrush(const FName TypeId)
	{
		UClass* ModuleClass = FCirrovaModuleClassCatalog::Get().FindClassByTypeId(TypeId);
		const UCirrovaModule* ClassDefault = ModuleClass ? ModuleClass->GetDefaultObject<UCirrovaModule>() : nullptr;
		const UTexture2D* Texture = ClassDefault ? ClassDefault->Icon.LoadSynchronous() : nullptr;
		if (!Texture)
		{
			return nullptr;
		}
		TSharedPtr<FSlateBrush> Brush = MakeShared<FSlateBrush>();
		Brush->SetResourceObject(const_cast<UTexture2D*>(Texture));
		Brush->ImageSize = FVector2D(16.0, 16.0);
		Brush->DrawAs = ESlateBrushDrawType::Image;
		return Brush;
	}

	void AddPaletteRowAtCenter(
		const TSharedPtr<FCirrovaEditorController>& Controller,
		const bool bInputContract,
		const FName TypeId,
		const FName ContractChannel)
	{
		if (!Controller.IsValid())
		{
			return;
		}
		const FVector2D NodeSize = FCirrovaGraphLayout::NodeSizeForPins(1, 1);
		const FVector2D Position = Controller->SuggestNodePosition(NodeSize);
		bool bOk = false;
		if (bInputContract)
		{
			bOk = Controller->CreateInputContractSourceAt(ContractChannel, Position);
		}
		else if (!TypeId.IsNone())
		{
			bOk = Controller->CreateModuleAt(TypeId, Position);
		}
		if (bOk)
		{
			Controller->RequestFocusSelection();
		}
	}

	/** 可拖拽的节点库条目主体。 */
	class SCirrovaPaletteItemContent final : public SCompoundWidget
	{
	public:
		SLATE_BEGIN_ARGS(SCirrovaPaletteItemContent) {}
			SLATE_ARGUMENT(TSharedPtr<FCirrovaEditorController>, Controller)
			SLATE_ARGUMENT(bool, bInputContract)
			SLATE_ARGUMENT(FName, TypeId)
			SLATE_ARGUMENT(FName, ContractChannel)
			SLATE_ARGUMENT(FString, Title)
			SLATE_ARGUMENT(FString, Subtitle)
			SLATE_ARGUMENT(FString, TooltipText)
			SLATE_ARGUMENT(FLinearColor, Accent)
			SLATE_ARGUMENT(TSharedPtr<FSlateBrush>, IconBrush)
		SLATE_END_ARGS()

		void Construct(const FArguments& InArgs)
		{
			Controller = InArgs._Controller;
			bInputContract = InArgs._bInputContract;
			TypeId = InArgs._TypeId;
			ContractChannel = InArgs._ContractChannel;
			const TSharedPtr<FSlateBrush> IconBrush = InArgs._IconBrush;

			ChildSlot
			[
				SNew(SBorder)
				.BorderImage(FAppStyle::GetBrush("NoBorder"))
				.Padding(FMargin(2.0f, 3.0f, 2.0f, 3.0f))
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot()
					.AutoWidth()
					.VAlign(VAlign_Center)
					.Padding(0.0f, 0.0f, 6.0f, 0.0f)
					[
						SNew(SBox)
						.WidthOverride(3.0f)
						.HeightOverride(26.0f)
						[
							SNew(SImage)
							.Image(FAppStyle::GetBrush("WhiteBrush"))
							.ColorAndOpacity(InArgs._Accent)
						]
					]
					+ SHorizontalBox::Slot()
					.AutoWidth()
					.VAlign(VAlign_Center)
					.Padding(0.0f, 0.0f, 6.0f, 0.0f)
					[
						SNew(SBox)
						.WidthOverride(16.0f)
						.HeightOverride(16.0f)
						.Visibility(IconBrush.IsValid() ? EVisibility::Visible : EVisibility::Collapsed)
						[
							SNew(SImage)
							.Image_Lambda([IconBrush]()
							{
								return IconBrush.IsValid() ? IconBrush.Get() : FAppStyle::GetBrush("WhiteBrush");
							})
						]
					]
					+ SHorizontalBox::Slot()
					.FillWidth(1.0f)
					.VAlign(VAlign_Center)
					[
						SNew(SVerticalBox)
						+ SVerticalBox::Slot()
						.AutoHeight()
						[
							SNew(STextBlock)
							.Font(FAppStyle::Get().GetFontStyle("NormalFont"))
							.Text(FText::FromString(InArgs._Title))
							.ColorAndOpacity(FStyleColors::Foreground)
						]
						+ SVerticalBox::Slot()
						.AutoHeight()
						[
							SNew(STextBlock)
							.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
							.Text(FText::FromString(InArgs._Subtitle))
							.ColorAndOpacity(FSlateColor::UseSubduedForeground())
						]
					]
					+ SHorizontalBox::Slot()
					.AutoWidth()
					.VAlign(VAlign_Center)
					.Padding(6.0f, 0.0f, 0.0f, 0.0f)
					[
						SNew(SButton)
						.ButtonStyle(FAppStyle::Get(), "FlatButton")
						.ContentPadding(FMargin(4.0f, 2.0f))
						.ToolTipText(LOCTEXT("AddToCanvasTooltip", "添加到画布"))
						.OnClicked_Lambda([this]()
						{
							AddPaletteRowAtCenter(Controller, bInputContract, TypeId, ContractChannel);
							return FReply::Handled();
						})
						[
							SNew(SImage)
							.Image(FAppStyle::GetBrush("Icons.Plus"))
							.ColorAndOpacity(FSlateColor::UseSubduedForeground())
						]
					]
				]
			];
			if (!InArgs._TooltipText.IsEmpty())
			{
				SetToolTip(SNew(SToolTip).Text(FText::FromString(InArgs._TooltipText)));
			}
		}

		virtual FReply OnMouseButtonDown(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent) override
		{
			if (MouseEvent.GetEffectingButton() == EKeys::LeftMouseButton)
			{
				return FReply::Handled().DetectDrag(SharedThis(this), EKeys::LeftMouseButton);
			}
			return FReply::Unhandled();
		}

		virtual FReply OnDragDetected(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent) override
		{
			return FReply::Handled().BeginDragDrop(
				FCirrovaPaletteDragDropOp::New(bInputContract, TypeId, ContractChannel));
		}

	private:
		TSharedPtr<FCirrovaEditorController> Controller;
		bool bInputContract = false;
		FName TypeId;
		FName ContractChannel;
	};

	/** 节点库树行：原生 STableRow + SExpanderArrow，承载分类、提示与可拖拽条目。 */
	class SCirrovaPaletteTreeRow final : public STableRow<TSharedPtr<FCirrovaPaletteTreeItem>>
	{
	public:
		SLATE_BEGIN_ARGS(SCirrovaPaletteTreeRow) {}
			SLATE_ARGUMENT(TSharedPtr<FCirrovaPaletteTreeItem>, Item)
			SLATE_ARGUMENT(TSharedPtr<FCirrovaEditorController>, Controller)
		SLATE_END_ARGS()

		void Construct(const FArguments& InArgs, const TSharedRef<STableViewBase>& OwnerTable)
		{
			const TSharedPtr<FCirrovaPaletteTreeItem> Item = InArgs._Item;
			STableRow<TSharedPtr<FCirrovaPaletteTreeItem>>::ConstructInternal(
				STableRow<TSharedPtr<FCirrovaPaletteTreeItem>>::FArguments()
					.ShowSelection(false)
					.Padding(FMargin(0.0f)),
				OwnerTable);

			TSharedRef<SWidget> RowContent = SNullWidget::NullWidget;
			if (Item.IsValid())
			{
				if (Item->bIsCategory)
				{
					RowContent = SNew(STextBlock)
						.Text(FText::FromString(Item->Title))
						.Font(FAppStyle::Get().GetFontStyle("BoldFont"))
						.ColorAndOpacity(FSlateColor::UseSubduedForeground())
						.Margin(FMargin(4.0f, 8.0f, 4.0f, 2.0f));
				}
				else if (Item->bIsHint)
				{
					RowContent = SNew(STextBlock)
						.Text(FText::FromString(Item->Title))
						.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
						.ColorAndOpacity(FSlateColor::UseSubduedForeground())
						.AutoWrapText(true)
						.Margin(FMargin(4.0f, 4.0f, 4.0f, 4.0f));
				}
				else
				{
					RowContent = SNew(SCirrovaPaletteItemContent)
						.Controller(InArgs._Controller)
						.bInputContract(Item->bInputContract)
						.TypeId(Item->TypeId)
						.ContractChannel(Item->ContractChannel)
						.Title(Item->Title)
						.Subtitle(Item->Subtitle)
						.TooltipText(Item->Tooltip)
						.Accent(Item->Accent)
						.IconBrush(Item->IconBrush);
				}
			}

			ChildSlot
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				[
					SNew(SExpanderArrow, SharedThis(this))
					.IndentAmount(12.0f)
				]
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.VAlign(VAlign_Center)
				[
					RowContent
				]
			];
		}
	};
}

void SCirrovaNodePalette::Construct(const FArguments& InArgs)
{
	Controller = InArgs._Controller;
	ChildSlot
	[
		SNew(SBorder)
		.BorderImage(FAppStyle::GetBrush("ToolPanel.GroupBorder"))
		.Padding(FMargin(4.0f))
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 0.0f, 0.0f, 4.0f)
			[
				SAssignNew(SearchBox, SSearchBox)
				.HintText(LOCTEXT("SearchHint", "搜索输入源或模块类型…"))
				.OnTextChanged_Lambda([this](const FText& NewText)
				{
					HandleSearchTextChanged(NewText);
				})
			]
			+ SVerticalBox::Slot()
			.FillHeight(1.0f)
			[
				SAssignNew(TreeView, STreeView<TSharedPtr<FCirrovaPaletteTreeItem>>)
				.TreeItemsSource(&TreeItems)
				.SelectionMode(ESelectionMode::None)
				.OnGenerateRow(this, &SCirrovaNodePalette::GenerateTreeRow)
				.OnGetChildren(this, &SCirrovaNodePalette::HandleGetTreeChildren)
				.OnExpansionChanged(this, &SCirrovaNodePalette::HandleTreeExpansionChanged)
				.OnMouseButtonDoubleClick(this, &SCirrovaNodePalette::HandleTreeRowDoubleClicked)
			]
		]
	];

	if (Controller.IsValid())
	{
		Controller->OnChanged.AddSP(this, &SCirrovaNodePalette::HandleControllerChanged);
	}
	RebuildTree();
}

SCirrovaNodePalette::~SCirrovaNodePalette() = default;

void SCirrovaNodePalette::HandleControllerChanged()
{
	RebuildTree();
}

void SCirrovaNodePalette::HandleSearchTextChanged(const FText& NewText)
{
	SearchText = NewText.ToString();
	RebuildTree();
}

void SCirrovaNodePalette::RebuildTree()
{
	TreeItems.Reset();
	if (!Controller.IsValid())
	{
		if (TreeView.IsValid())
		{
			TreeView->ClearExpandedItems();
			TreeView->RequestTreeRefresh();
		}
		return;
	}

	const FCirrovaEditorStyle& Style = FCirrovaEditorStyle::Get();
	const auto Matches = [this](const FString& Text)
	{
		return SearchText.IsEmpty() || Text.Contains(SearchText, ESearchCase::IgnoreCase);
	};
	const auto MakeCategory = [this](const FString& Title)
	{
		TSharedPtr<FCirrovaPaletteTreeItem> Category = MakeShared<FCirrovaPaletteTreeItem>();
		Category->bIsCategory = true;
		Category->Title = Title;
		TreeItems.Add(Category);
		return Category;
	};

	const TArray<FCirrovaInputContractEntry>& Entries = Controller->GetSnapshot().InputContract;
	if (Entries.IsEmpty())
	{
		if (Matches(TEXT("输入 输入契约 输入条目")))
		{
			TSharedPtr<FCirrovaPaletteTreeItem> Category = MakeCategory(LOCTEXT("InputCategory", "输入").ToString());
			TSharedPtr<FCirrovaPaletteTreeItem> Hint = MakeShared<FCirrovaPaletteTreeItem>();
			Hint->bIsHint = true;
			Hint->Title = LOCTEXT("AddInputHint", "在输入契约页签添加输入条目").ToString();
			Category->Children.Add(Hint);
		}
	}
	else
	{
		TArray<const FCirrovaInputContractEntry*> MatchingEntries;
		for (const FCirrovaInputContractEntry& Entry : Entries)
		{
			const FString Search = FString::Printf(
				TEXT("%s %s %s %s %s"),
				*Entry.Name.ToString(),
				*CirrovaEditorGraph::DescribeInputContractValueType(Entry.Type),
				*CirrovaEditorGraph::DescribeInputContractDefault(Entry),
				*Entry.Unit,
				*Entry.Description.ToString());
			if (Matches(Search))
			{
				MatchingEntries.Add(&Entry);
			}
		}
		if (!MatchingEntries.IsEmpty())
		{
			TSharedPtr<FCirrovaPaletteTreeItem> Category = MakeCategory(LOCTEXT("InputCategory", "输入").ToString());
			for (const FCirrovaInputContractEntry* Entry : MatchingEntries)
			{
				TSharedPtr<FCirrovaPaletteTreeItem> Item = MakeShared<FCirrovaPaletteTreeItem>();
				Item->bInputContract = true;
				Item->ContractChannel = Entry->Name;
				Item->Title = Entry->Name.ToString();
				Item->Subtitle = FString::Printf(TEXT("输入源 · %s"),
					*CirrovaEditorGraph::DescribeInputContractValueType(Entry->Type));
				const FString DescriptionText = Entry->Description.ToString();
				Item->Tooltip = DescriptionText.IsEmpty()
					? FString::Printf(TEXT("输入契约条目：%s"), *Item->Subtitle)
					: FString::Printf(TEXT("%s\n%s"), *Item->Subtitle, *DescriptionText);
				Item->SearchText = Entry->Name.ToString();
				Item->Accent = Style.SignalBlue;
				Category->Children.Add(Item);
			}
		}
	}

	TMap<FString, TArray<const CirrovaAuthoring::FCirrovaModuleTypeInfo*>> Groups;
	TArray<FString> Order;
	for (const CirrovaAuthoring::FCirrovaModuleTypeInfo& Info : Controller->GetModuleLibrary())
	{
		const FString DisplayText = Info.DisplayName.IsEmpty() ? Info.TypeId.ToString() : Info.DisplayName.ToString();
		const FString CategoryText = CirrovaEditorGraph::DescribeModuleCategory(Info.Category);
		const FString DescriptionText = Info.Description.ToString();
		const FString Search = FString::Printf(TEXT("%s %s %s %s %s"),
			*DisplayText, *Info.TypeId.ToString(), *DescriptionText, *CategoryText, *Info.Describe());
		if (!Matches(Search))
		{
			continue;
		}
		const FString GroupName = CategoryText.IsEmpty() ? FString(TEXT("其他")) : CategoryText;
		TArray<const CirrovaAuthoring::FCirrovaModuleTypeInfo*>& Bucket = Groups.FindOrAdd(GroupName);
		if (!Order.Contains(GroupName))
		{
			Order.Add(GroupName);
		}
		Bucket.Add(&Info);
	}
	for (const FString& GroupName : Order)
	{
		TSharedPtr<FCirrovaPaletteTreeItem> Category = MakeCategory(GroupName);
		for (const CirrovaAuthoring::FCirrovaModuleTypeInfo* Info : Groups.FindChecked(GroupName))
		{
			TSharedPtr<FCirrovaPaletteTreeItem> Item = MakeShared<FCirrovaPaletteTreeItem>();
			Item->TypeId = Info->TypeId;
			Item->Title = Info->DisplayName.IsEmpty() ? Info->TypeId.ToString() : Info->DisplayName.ToString();
			Item->Subtitle = FString::Printf(
				TEXT("%s · %d 个端口"),
				*CirrovaEditorGraph::DescribeModuleCategory(Info->Category),
				Info->Ports.Num());
			Item->Tooltip = Info->Describe();
			Item->SearchText = FString::Printf(TEXT("%s %s %s %s %s"),
				*Item->Title,
				*Info->TypeId.ToString(),
				*Info->Description.ToString(),
				*CirrovaEditorGraph::DescribeModuleCategory(Info->Category),
				*Info->Describe());
			Item->Accent = Style.ResolveModuleTypeColor(Info->TypeId, Info->Category);
			Item->IconBrush = MakeModuleIconBrush(Info->TypeId);
			Category->Children.Add(Item);
		}
	}

	if (TreeView.IsValid())
	{
		TGuardValue<bool> Guard(bSuppressTreeExpansionTracking, true);
		TreeView->ClearExpandedItems();
		for (const TSharedPtr<FCirrovaPaletteTreeItem>& Root : TreeItems)
		{
			if (!Root.IsValid() || !Root->bIsCategory)
			{
				continue;
			}
			const bool* SavedExpanded = CategoryExpansionStates.Find(Root->Title);
			const bool bShouldExpand = !SearchText.IsEmpty() || SavedExpanded == nullptr || *SavedExpanded;
			TreeView->SetItemExpansion(Root, bShouldExpand);
		}
		TreeView->RequestTreeRefresh();
	}
}

void SCirrovaNodePalette::HandleGetTreeChildren(
	TSharedPtr<FCirrovaPaletteTreeItem> Item,
	TArray<TSharedPtr<FCirrovaPaletteTreeItem>>& OutChildren)
{
	if (Item.IsValid())
	{
		OutChildren = Item->Children;
	}
}

TSharedRef<ITableRow> SCirrovaNodePalette::GenerateTreeRow(
	TSharedPtr<FCirrovaPaletteTreeItem> Item,
	const TSharedRef<STableViewBase>& OwnerTable)
{
	return SNew(SCirrovaPaletteTreeRow, OwnerTable)
		.Item(Item)
		.Controller(Controller);
}

void SCirrovaNodePalette::HandleTreeRowDoubleClicked(TSharedPtr<FCirrovaPaletteTreeItem> Item)
{
	if (Item.IsValid() && !Item->bIsCategory && !Item->bIsHint)
	{
		AddTreeItemAtCenter(*Item);
	}
}

void SCirrovaNodePalette::HandleTreeExpansionChanged(
	TSharedPtr<FCirrovaPaletteTreeItem> Item,
	const bool bExpanded)
{
	if (bSuppressTreeExpansionTracking || !Item.IsValid() || !Item->bIsCategory)
	{
		return;
	}
	CategoryExpansionStates.Add(Item->Title, bExpanded);
}

void SCirrovaNodePalette::AddTreeItemAtCenter(const FCirrovaPaletteTreeItem& Item)
{
	AddPaletteRowAtCenter(Controller, Item.bInputContract, Item.TypeId, Item.ContractChannel);
}

#undef LOCTEXT_NAMESPACE
