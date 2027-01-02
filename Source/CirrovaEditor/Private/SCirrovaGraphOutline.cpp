#include "SCirrovaGraphOutline.h"

#include "CirrovaEditorController.h"
#include "CirrovaEditorGraphUtils.h"
#include "CirrovaModule.h"
#include "CirrovaModuleGraphDocument.h"
#include "Styling/AppStyle.h"
#include "Styling/StyleColors.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"
#include "Widgets/Views/STableRow.h"
#include "Widgets/Views/STreeView.h"

#define LOCTEXT_NAMESPACE "SCirrovaGraphOutline"

void SCirrovaGraphOutline::Construct(const FArguments& InArgs)
{
	Controller = InArgs._Controller;

	SourceGroup = MakeShared<FCirrovaOutlineTreeItem>();
	SourceGroup->bIsGroup = true;
	SourceGroup->Display = LOCTEXT("SourceGroup", "输入源").ToString();

	ModuleGroup = MakeShared<FCirrovaOutlineTreeItem>();
	ModuleGroup->bIsGroup = true;
	ModuleGroup->Display = LOCTEXT("ModuleGroup", "模块").ToString();

	ChildSlot
	[
		SNew(SBorder)
		.BorderImage(FAppStyle::GetBrush("ToolPanel.GroupBorder"))
		.Padding(FMargin(4.0f))
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(4.0f, 2.0f)
			[
				SNew(STextBlock)
				.Text(this, &SCirrovaGraphOutline::GetSummaryText)
				.Font(FAppStyle::Get().GetFontStyle("BoldFont"))
				.ColorAndOpacity(FStyleColors::Foreground)
			]
			+ SVerticalBox::Slot()
			.FillHeight(1.0f)
			[
				SAssignNew(TreeView, STreeView<TSharedPtr<FCirrovaOutlineTreeItem>>)
				.TreeItemsSource(&RootItems)
				.SelectionMode(ESelectionMode::Single)
				.OnGenerateRow(this, &SCirrovaGraphOutline::GenerateRow)
				.OnGetChildren(this, &SCirrovaGraphOutline::HandleGetChildren)
				.OnSelectionChanged(this, &SCirrovaGraphOutline::HandleRowSelectionChanged)
			]
		]
	];

	if (Controller.IsValid())
	{
		Controller->OnChanged.AddSP(this, &SCirrovaGraphOutline::HandleDataChanged);
		Controller->OnSelectionChanged.AddSP(this, &SCirrovaGraphOutline::HandleControllerSelectionChanged);
		Controller->OnValidationChanged.AddSP(this, &SCirrovaGraphOutline::HandleDataChanged);
	}
	RebuildTree();
}

SCirrovaGraphOutline::~SCirrovaGraphOutline() = default;

void SCirrovaGraphOutline::HandleDataChanged()
{
	RebuildTree();
	Invalidate(EInvalidateWidgetReason::Paint);
}

void SCirrovaGraphOutline::HandleControllerSelectionChanged()
{
	SyncSelection();
}

FText SCirrovaGraphOutline::GetSummaryText() const
{
	if (!Controller.IsValid())
	{
		return FText::GetEmpty();
	}
	const int32 NodeCount = Controller->GetLayout().GetNodes().Num();
	return FText::Format(LOCTEXT("GraphSummary", "载具图 · {0} 节点"), FText::AsNumber(NodeCount));
}

void SCirrovaGraphOutline::RebuildTree()
{
	SourceGroup->Children.Reset();
	ModuleGroup->Children.Reset();
	RootItems.Reset();

	if (!Controller.IsValid())
	{
		if (TreeView.IsValid())
		{
			TreeView->RequestTreeRefresh();
		}
		return;
	}

	const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot = Controller->GetSnapshot();
	const UCirrovaModuleGraph* Graph = Snapshot.GetModuleGraph();
	const CirrovaAuthoring::FCirrovaDefinitionEditorValidation& Validation = Controller->GetValidation();
	const auto HasError = [&Validation](const int64 NodeId)
	{
		return Validation.Diagnostics.ContainsByPredicate(
			[NodeId](const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic)
			{
				return Diagnostic.NodeId == NodeId && Diagnostic.IsError();
			});
	};
	const auto HasWarning = [&Validation](const int64 NodeId)
	{
		return Validation.Diagnostics.ContainsByPredicate(
			[NodeId](const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic)
			{
				return Diagnostic.NodeId == NodeId
					&& Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Warning;
			});
	};
	const auto AddNode = [&HasError, &HasWarning](
		const TSharedPtr<FCirrovaOutlineTreeItem>& Group,
		const ECirrovaSelectionKind Kind,
		const int64 Id,
		const FString& Display)
	{
		TSharedPtr<FCirrovaOutlineTreeItem> Item = MakeShared<FCirrovaOutlineTreeItem>();
		Item->Kind = Kind;
		Item->Id = Id;
		Item->Display = Display;
		Item->bError = HasError(Id);
		Item->bWarning = !Item->bError && HasWarning(Id);
		Group->Children.Add(Item);
	};

	if (Graph)
	{
		for (const FCirrovaGraphSource& Source : Graph->Sources)
		{
			AddNode(
				SourceGroup,
				ECirrovaSelectionKind::SourceNode,
				Source.StableId,
				FString::Printf(TEXT("输入: %s #%lld"), *Source.Channel.ToString(), Source.StableId));
		}
		for (const FCirrovaGraphModule& Module : Graph->Modules)
		{
			const FString Title = CirrovaEditorGraph::GetModuleDisplayName(Module.Module);
			FString Display = FString::Printf(TEXT("%s #%lld"), *Title, Module.StableId);
			if (!Module.bEnabled)
			{
				Display += LOCTEXT("DisabledMarker", "（已禁用）").ToString();
			}
			AddNode(ModuleGroup, ECirrovaSelectionKind::ModuleNode, Module.StableId, Display);
		}
	}

	const bool bHasSources = !SourceGroup->Children.IsEmpty();
	const bool bHasModules = !ModuleGroup->Children.IsEmpty();
	if (bHasSources)
	{
		RootItems.Add(SourceGroup);
	}
	else
	{
		bSourceGroupExpansionInitialized = false;
	}
	if (bHasModules)
	{
		RootItems.Add(ModuleGroup);
	}
	else
	{
		bModuleGroupExpansionInitialized = false;
	}

	if (TreeView.IsValid())
	{
		if (bHasSources && !bSourceGroupExpansionInitialized)
		{
			bSourceGroupExpansionInitialized = true;
			TreeView->SetItemExpansion(SourceGroup, true);
		}
		if (bHasModules && !bModuleGroupExpansionInitialized)
		{
			bModuleGroupExpansionInitialized = true;
			TreeView->SetItemExpansion(ModuleGroup, true);
		}
		TreeView->RequestTreeRefresh();
		SyncSelection();
	}
}

void SCirrovaGraphOutline::SyncSelection()
{
	if (!TreeView.IsValid())
	{
		return;
	}

	TSharedPtr<FCirrovaOutlineTreeItem> Match;
	if (Controller.IsValid())
	{
		const FCirrovaEditorSelection Selection = Controller->GetSelection();
		if (Selection.IsValid())
		{
			const auto FindInGroup = [&Selection](const TSharedPtr<FCirrovaOutlineTreeItem>& Group) -> TSharedPtr<FCirrovaOutlineTreeItem>
			{
				for (const TSharedPtr<FCirrovaOutlineTreeItem>& Child : Group->Children)
				{
					if (Child.IsValid() && Child->Kind == Selection.Kind && Child->Id == Selection.Id)
					{
						return Child;
					}
				}
				return nullptr;
			};
			Match = FindInGroup(SourceGroup);
			if (!Match.IsValid())
			{
				Match = FindInGroup(ModuleGroup);
			}
		}
	}

	bUpdatingSelection = true;
	if (Match.IsValid())
	{
		TreeView->SetSelection(Match);
	}
	else
	{
		TreeView->ClearSelection();
	}
	bUpdatingSelection = false;
}

TSharedRef<ITableRow> SCirrovaGraphOutline::GenerateRow(
	TSharedPtr<FCirrovaOutlineTreeItem> Item,
	const TSharedRef<STableViewBase>& OwnerTable
)
{
	if (!Item.IsValid())
	{
		return SNew(STableRow<TSharedPtr<FCirrovaOutlineTreeItem>>, OwnerTable);
	}
	if (Item->bIsGroup)
	{
		return SNew(STableRow<TSharedPtr<FCirrovaOutlineTreeItem>>, OwnerTable)
			[
				SNew(STextBlock)
				.Text(FText::FromString(Item->Display))
				.Font(FAppStyle::Get().GetFontStyle("BoldFont"))
				.ColorAndOpacity(FSlateColor::UseSubduedForeground())
				.Margin(FMargin(4.0f, 6.0f, 4.0f, 2.0f))
			];
	}

	const FSlateColor Color = Item->bError
		? FStyleColors::Error
		: (Item->bWarning ? FStyleColors::Warning : FStyleColors::Foreground);
	const bool bHasStatusIcon = Item->bError || Item->bWarning;
	const FSlateBrush* IconBrush = Item->bError
		? FAppStyle::Get().GetBrush(TEXT("Icons.Error"))
		: FAppStyle::Get().GetBrush(TEXT("Icons.Warning"));

	return SNew(STableRow<TSharedPtr<FCirrovaOutlineTreeItem>>, OwnerTable)
		.Padding(FMargin(2.0f))
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot()
			.AutoWidth()
			.VAlign(VAlign_Center)
			.Padding(0.0f, 0.0f, 4.0f, 0.0f)
			[
				SNew(SImage)
				.Visibility(bHasStatusIcon ? EVisibility::Visible : EVisibility::Collapsed)
				.Image(IconBrush)
				.ColorAndOpacity(Color)
			]
			+ SHorizontalBox::Slot()
			.FillWidth(1.0f)
			.VAlign(VAlign_Center)
			[
				SNew(STextBlock)
				.Text(FText::FromString(Item->Display))
				.ColorAndOpacity(Color)
			]
		];
}

void SCirrovaGraphOutline::HandleGetChildren(
	TSharedPtr<FCirrovaOutlineTreeItem> Item,
	TArray<TSharedPtr<FCirrovaOutlineTreeItem>>& OutChildren
)
{
	if (Item.IsValid())
	{
		OutChildren = Item->Children;
	}
}

void SCirrovaGraphOutline::HandleRowSelectionChanged(TSharedPtr<FCirrovaOutlineTreeItem> Item, const ESelectInfo::Type SelectInfo)
{
	if (bUpdatingSelection || SelectInfo == ESelectInfo::Direct)
	{
		return;
	}
	HandleRowClicked(Item);
}

void SCirrovaGraphOutline::HandleRowClicked(TSharedPtr<FCirrovaOutlineTreeItem> Item)
{
	if (!Item.IsValid() || Item->bIsGroup || !Controller.IsValid())
	{
		return;
	}
	FCirrovaEditorSelection Selection;
	Selection.Kind = Item->Kind;
	Selection.Id = Item->Id;
	Controller->SetSelection(Selection);
	Controller->RequestFocusSelection();
}

#undef LOCTEXT_NAMESPACE
