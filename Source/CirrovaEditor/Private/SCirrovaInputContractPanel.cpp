#include "SCirrovaInputContractPanel.h"

#include "CirrovaEditorController.h"
#include "CirrovaEditorGraphUtils.h"
#include "CirrovaGraphLayout.h"
#include "SCirrovaNodePalette.h"
#include "Input/Events.h"
#include "Styling/AppStyle.h"
#include "Styling/StyleColors.h"
#include "Types/SlateEnums.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Input/SComboBox.h"
#include "Widgets/Input/SEditableTextBox.h"
#include "Widgets/Input/SNumericEntryBox.h"
#include "Widgets/Input/SSearchBox.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Notifications/SErrorText.h"
#include "Widgets/SNullWidget.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"
#include "Widgets/Views/SListView.h"
#include "Widgets/Views/STableRow.h"

#define LOCTEXT_NAMESPACE "SCirrovaInputContractPanel"

namespace
{
	FString MakeUniqueInputContractName(const TArray<FCirrovaInputContractEntry>& Entries)
	{
		for (int32 Suffix = 1; Suffix < 10000; ++Suffix)
		{
			const FName Candidate(*FString::Printf(TEXT("Input%d"), Suffix));
			const bool bUsed = Entries.ContainsByPredicate(
				[Candidate](const FCirrovaInputContractEntry& Entry) { return Entry.Name == Candidate; });
			if (!bUsed)
			{
				return Candidate.ToString();
			}
		}
		return FString::Printf(TEXT("Input%d"), Entries.Num() + 1);
	}

	bool ValidateEntries(const TArray<FCirrovaInputContractEntry>& Entries, FString& OutError)
	{
		TSet<FName> Seen;
		for (int32 Index = 0; Index < Entries.Num(); ++Index)
		{
			const FCirrovaInputContractEntry& Entry = Entries[Index];
			if (Entry.Name.IsNone() || Entry.Name.ToString().TrimStartAndEnd().IsEmpty())
			{
				OutError = FString::Printf(TEXT("第 %d 个输入契约条目的名称不能为空。"), Index + 1);
				return false;
			}
			if (Seen.Contains(Entry.Name))
			{
				OutError = FString::Printf(TEXT("输入契约条目重名：%s"), *Entry.Name.ToString());
				return false;
			}
			Seen.Add(Entry.Name);
			if (static_cast<uint8>(Entry.Type) > static_cast<uint8>(ECirrovaInputContractValueType::Vector3D))
			{
				OutError = FString::Printf(TEXT("输入契约条目 %s 的类型无效。"), *Entry.Name.ToString());
				return false;
			}
		}
		return true;
	}

	ECirrovaInputContractValueType ParseValueType(const FString& Text)
	{
		if (Text == TEXT("Bool")) { return ECirrovaInputContractValueType::Bool; }
		if (Text == TEXT("Int")) { return ECirrovaInputContractValueType::Int; }
		if (Text == TEXT("Float")) { return ECirrovaInputContractValueType::Float; }
		if (Text == TEXT("Vector2D")) { return ECirrovaInputContractValueType::Vector2D; }
		if (Text == TEXT("Vector3D")) { return ECirrovaInputContractValueType::Vector3D; }
		return ECirrovaInputContractValueType::Float;
	}

	/** 输入契约卡片头的原生拖拽把手。 */
	class SCirrovaInputContractDragHandle final : public SCompoundWidget
	{
	public:
		SLATE_BEGIN_ARGS(SCirrovaInputContractDragHandle) {}
			SLATE_ARGUMENT(FName, ContractChannel)
		SLATE_END_ARGS()

		void Construct(const FArguments& InArgs)
		{
			ContractChannel = InArgs._ContractChannel;
			ChildSlot
			[
				SNew(SBox)
				.WidthOverride(16.0f)
				.HeightOverride(16.0f)
				[
					SNew(SImage)
					.Image(FAppStyle::GetBrush("Icons.DragHandle"))
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
				]
			];
			SetToolTipText(LOCTEXT("DragHandleTooltip", "拖到画布创建输入源，或拖到模块输入端口直接连接"));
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
				FCirrovaPaletteDragDropOp::New(true, NAME_None, ContractChannel));
		}

	private:
		FName ContractChannel;
	};
}

void SCirrovaInputContractPanel::Construct(const FArguments& InArgs)
{
	Controller = InArgs._Controller;
	TypeOptions = {
		MakeShared<FString>(FString(TEXT("Bool"))),
		MakeShared<FString>(FString(TEXT("Int"))),
		MakeShared<FString>(FString(TEXT("Float"))),
		MakeShared<FString>(FString(TEXT("Vector2D"))),
		MakeShared<FString>(FString(TEXT("Vector3D")))
	};

	ChildSlot
	[
		SNew(SBorder)
		.BorderImage(FAppStyle::GetBrush("ToolPanel.GroupBorder"))
		.Padding(FMargin(4.0f))
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(2.0f, 2.0f, 2.0f, 4.0f)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.VAlign(VAlign_Center)
				[
					SAssignNew(SearchBox, SSearchBox)
					.HintText(LOCTEXT("SearchHint", "搜索名称、类型、单位或描述..."))
					.OnTextChanged_Lambda([this](const FText& NewText)
					{
						HandleSearchChanged(NewText);
					})
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.Padding(4.0f, 0.0f, 0.0f, 0.0f)
				[
					SNew(SButton)
					.ContentPadding(FMargin(8.0f, 2.0f))
					.Text(LOCTEXT("AddEntryButton", "添加条目"))
					.OnClicked_Lambda([this]()
					{
						HandleAddClicked();
						return FReply::Handled();
					})
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.Padding(4.0f, 0.0f, 0.0f, 0.0f)
				[
					SNew(SButton)
					.ContentPadding(FMargin(8.0f, 2.0f))
					.Text(LOCTEXT("ExpandAllButton", "全部展开"))
					.OnClicked_Lambda([this]()
					{
						SetAllExpanded(true);
						return FReply::Handled();
					})
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.Padding(4.0f, 0.0f, 0.0f, 0.0f)
				[
					SNew(SButton)
					.ContentPadding(FMargin(8.0f, 2.0f))
					.Text(LOCTEXT("CollapseAllButton", "全部折叠"))
					.OnClicked_Lambda([this]()
					{
						SetAllExpanded(false);
						return FReply::Handled();
					})
				]
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(2.0f, 0.0f, 2.0f, 2.0f)
			[
				SAssignNew(ErrorText, SErrorText)
				.Font(FAppStyle::Get().GetFontStyle("NormalFont"))
				.AutoWrapText(true)
			]
			+ SVerticalBox::Slot()
			.FillHeight(1.0f)
			[
				SNew(SOverlay)
				+ SOverlay::Slot()
				.HAlign(HAlign_Fill)
				.VAlign(VAlign_Fill)
				[
					SAssignNew(ListView, SListView<TSharedPtr<FCirrovaInputContractRow>>)
					.ListItemsSource(&Rows)
					.SelectionMode(ESelectionMode::None)
					.OnGenerateRow(this, &SCirrovaInputContractPanel::GenerateRow)
				]
				+ SOverlay::Slot()
				.HAlign(HAlign_Left)
				.VAlign(VAlign_Top)
				.Padding(FMargin(8.0f, 6.0f))
				[
					SAssignNew(EmptyText, STextBlock)
					.Text(LOCTEXT("EmptyEntries", "（暂无输入契约条目）"))
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
					.AutoWrapText(true)
					.Visibility(EVisibility::Collapsed)
				]
			]
		]
	];

	if (Controller.IsValid())
	{
		Controller->OnChanged.AddSP(this, &SCirrovaInputContractPanel::HandleChanged);
	}
	RefreshFromSnapshot();
}

SCirrovaInputContractPanel::~SCirrovaInputContractPanel() = default;

void SCirrovaInputContractPanel::HandleChanged()
{
	if (bUpdatingUi)
	{
		return;
	}
	RequestRefresh();
}

void SCirrovaInputContractPanel::RequestRefresh()
{
	if (bRefreshPending)
	{
		return;
	}
	bRefreshPending = true;
	RefreshTimer = RegisterActiveTimer(
		0.0f,
		FWidgetActiveTimerDelegate::CreateSP(this, &SCirrovaInputContractPanel::HandleDeferredRefresh));
}

EActiveTimerReturnType SCirrovaInputContractPanel::HandleDeferredRefresh(const double InCurrentTime, const float InDeltaTime)
{
	(void)InCurrentTime;
	(void)InDeltaTime;
	bRefreshPending = false;
	RefreshFromSnapshot();
	return EActiveTimerReturnType::Stop;
}

void SCirrovaInputContractPanel::HandleSearchChanged(const FText& NewText)
{
	SearchText = NewText.ToString();
	RebuildEntries();
}

bool SCirrovaInputContractPanel::IsEntryExpanded(const FName EntryName) const
{
	const bool* Found = ExpandedStates.Find(EntryName);
	return Found ? *Found : false;
}

void SCirrovaInputContractPanel::SetEntryExpanded(const FName EntryName, const bool bExpanded)
{
	ExpandedStates.Add(EntryName, bExpanded);
}

void SCirrovaInputContractPanel::SetAllExpanded(const bool bExpanded)
{
	for (const FCirrovaInputContractEntry& Entry : WorkingEntries)
	{
		ExpandedStates.Add(Entry.Name, bExpanded);
	}
	RebuildEntries();
}

void SCirrovaInputContractPanel::RefreshFromSnapshot()
{
	LocalErrorText.Reset();
	{
		TGuardValue<bool> Guard(bUpdatingUi, true);
		if (Controller.IsValid())
		{
			WorkingEntries = Controller->GetSnapshot().InputContract;
		}
		else
		{
			WorkingEntries.Reset();
		}
		RebuildEntries();
	}
	UpdateErrorText();
}

void SCirrovaInputContractPanel::UpdateErrorText()
{
	if (!ErrorText.IsValid())
	{
		return;
	}
	const FString Text = !LocalErrorText.IsEmpty()
		? LocalErrorText
		: (Controller.IsValid() ? Controller->GetLastErrorText() : FString());
	ErrorText->SetError(FText::FromString(Text));
}

void SCirrovaInputContractPanel::RebuildEntries()
{
	TGuardValue<bool> Guard(bUpdatingUi, true);
	Rows.Reset();
	Rows.Reserve(WorkingEntries.Num());
	for (int32 Index = 0; Index < WorkingEntries.Num(); ++Index)
	{
		const FCirrovaInputContractEntry& Entry = WorkingEntries[Index];
		if (!SearchText.IsEmpty())
		{
			const FString Search = FString::Printf(
				TEXT("%s %s %s %s %s"),
				*Entry.Name.ToString(),
				*CirrovaEditorGraph::DescribeInputContractValueType(Entry.Type),
				*CirrovaEditorGraph::DescribeInputContractDefault(Entry),
				*Entry.Unit,
				*Entry.Description.ToString());
			if (!Search.Contains(SearchText, ESearchCase::IgnoreCase))
			{
				continue;
			}
		}
		TSharedPtr<FCirrovaInputContractRow> Row = MakeShared<FCirrovaInputContractRow>();
		Row->EntryIndex = Index;
		Row->Entry = Entry;
		Rows.Add(Row);
	}
	if (EmptyText.IsValid())
	{
		if (Rows.IsEmpty())
		{
			EmptyText->SetText(WorkingEntries.IsEmpty()
				? LOCTEXT("EmptyEntries", "（暂无输入契约条目）")
				: LOCTEXT("EmptySearchResults", "（没有匹配的输入契约条目）"));
		}
		EmptyText->SetVisibility(Rows.IsEmpty() ? EVisibility::HitTestInvisible : EVisibility::Collapsed);
	}
	if (ListView.IsValid())
	{
		ListView->RequestListRefresh();
	}
}

TSharedRef<ITableRow> SCirrovaInputContractPanel::GenerateRow(
	TSharedPtr<FCirrovaInputContractRow> Item,
	const TSharedRef<STableViewBase>& OwnerTable)
{
	if (!Item.IsValid() || !WorkingEntries.IsValidIndex(Item->EntryIndex))
	{
		return SNew(STableRow<TSharedPtr<FCirrovaInputContractRow>>, OwnerTable);
	}
	return SNew(STableRow<TSharedPtr<FCirrovaInputContractRow>>, OwnerTable)
		.Padding(FMargin(2.0f))
		[
			BuildEntryCard(*Item)
		];
}

TSharedRef<SWidget> SCirrovaInputContractPanel::BuildEntryCard(const FCirrovaInputContractRow& Row)
{
	const int32 Index = Row.EntryIndex;
	const FCirrovaInputContractEntry Entry = Row.Entry;
	const FName EntryName = Entry.Name;
	const bool bExpanded = IsEntryExpanded(EntryName);
	const bool bIsBool = Entry.Type == ECirrovaInputContractValueType::Bool;
	const bool bIsVector = CirrovaEditorGraph::IsVectorContractType(Entry.Type);
	const bool bIsVector2D = Entry.Type == ECirrovaInputContractValueType::Vector2D;
	const bool bIsInt = Entry.Type == ECirrovaInputContractValueType::Int;

	const auto MakeValueRow = [](const FText& Label, TSharedRef<SWidget> Content) -> TSharedRef<SWidget>
	{
		return SNew(SHorizontalBox)
			+ SHorizontalBox::Slot()
			.AutoWidth()
			.VAlign(VAlign_Center)
			.Padding(0.0f, 0.0f, 6.0f, 0.0f)
			[
				SNew(SBox)
				.WidthOverride(84.0f)
				[
					SNew(STextBlock)
					.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
					.Text(Label)
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
				]
			]
			+ SHorizontalBox::Slot()
			.FillWidth(1.0f)
			[
				Content
			];
	};

	const auto MakeNumericBox = [this, Index](
		TFunction<float(const FCirrovaInputContractEntry&)> Getter,
		TFunction<void(FCirrovaInputContractEntry&, float)> Setter) -> TSharedRef<SWidget>
	{
		return SNew(SNumericEntryBox<float>)
			.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
			.Value_Lambda([this, Index, Getter]() -> TOptional<float>
			{
				return WorkingEntries.IsValidIndex(Index)
					? TOptional<float>(Getter(WorkingEntries[Index]))
					: TOptional<float>();
			})
			.MinDesiredValueWidth(64.0f)
			.OnValueCommitted_Lambda([this, Index, Setter = MoveTemp(Setter)](const float NewValue, const ETextCommit::Type CommitType)
			{
				if (bUpdatingUi || !WorkingEntries.IsValidIndex(Index))
				{
					return;
				}
				if (CommitType != ETextCommit::OnEnter && CommitType != ETextCommit::OnUserMovedFocus)
				{
					return;
				}
				if (!FMath::IsFinite(NewValue))
				{
					RequestRefresh();
					return;
				}
				Setter(WorkingEntries[Index], NewValue);
				ApplyEntries();
			});
	};

	const auto MakeIntBox = [this, Index](
		TFunction<int32(const FCirrovaInputContractEntry&)> Getter,
		TFunction<void(FCirrovaInputContractEntry&, int32)> Setter) -> TSharedRef<SWidget>
	{
		return SNew(SNumericEntryBox<int32>)
			.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
			.Value_Lambda([this, Index, Getter]() -> TOptional<int32>
			{
				return WorkingEntries.IsValidIndex(Index)
					? TOptional<int32>(Getter(WorkingEntries[Index]))
					: TOptional<int32>();
			})
			.MinDesiredValueWidth(64.0f)
			.OnValueCommitted_Lambda([this, Index, Setter = MoveTemp(Setter)](const int32 NewValue, const ETextCommit::Type CommitType)
			{
				if (bUpdatingUi || !WorkingEntries.IsValidIndex(Index))
				{
					return;
				}
				if (CommitType != ETextCommit::OnEnter && CommitType != ETextCommit::OnUserMovedFocus)
				{
					return;
				}
				Setter(WorkingEntries[Index], NewValue);
				ApplyEntries();
			});
	};

	int32 TypeIndex = 2;
	switch (Entry.Type)
	{
	case ECirrovaInputContractValueType::Bool: TypeIndex = 0; break;
	case ECirrovaInputContractValueType::Int: TypeIndex = 1; break;
	case ECirrovaInputContractValueType::Float: TypeIndex = 2; break;
	case ECirrovaInputContractValueType::Vector2D: TypeIndex = 3; break;
	case ECirrovaInputContractValueType::Vector3D: TypeIndex = 4; break;
	default: break;
	}
	TSharedPtr<FString> InitialType;
	if (TypeOptions.IsValidIndex(TypeIndex))
	{
		InitialType = TypeOptions[TypeIndex];
	}

	const TSharedRef<SWidget> CollapseArrow = SNew(SImage)
		.Image(FAppStyle::GetBrush(bExpanded ? TEXT("Icons.ChevronDown") : TEXT("Icons.ChevronRight")))
		.ColorAndOpacity(FSlateColor::UseSubduedForeground());

	TSharedRef<SWidget> DefaultValueWidget = SNullWidget::NullWidget;
	if (bIsBool)
	{
		DefaultValueWidget = SNew(SCheckBox)
			.IsChecked(Entry.DefaultScalar != 0.0f ? ECheckBoxState::Checked : ECheckBoxState::Unchecked)
			.OnCheckStateChanged_Lambda([this, Index](const ECheckBoxState NewState)
			{
				if (bUpdatingUi || !WorkingEntries.IsValidIndex(Index))
				{
					return;
				}
				WorkingEntries[Index].DefaultScalar = NewState == ECheckBoxState::Checked ? 1.0f : 0.0f;
				ApplyEntries();
			});
	}
	else if (bIsVector)
	{
		if (bIsVector2D)
		{
			DefaultValueWidget = StaticCastSharedRef<SWidget>(SNew(SHorizontalBox)
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.Padding(0.0f, 0.0f, 4.0f, 0.0f)
				[
					MakeNumericBox(
						[](const FCirrovaInputContractEntry& Target) { return static_cast<float>(Target.DefaultVector.X); },
						[](FCirrovaInputContractEntry& Target, const float NewValue) { Target.DefaultVector.X = NewValue; })
				]
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.Padding(4.0f, 0.0f, 0.0f, 0.0f)
				[
					MakeNumericBox(
						[](const FCirrovaInputContractEntry& Target) { return static_cast<float>(Target.DefaultVector.Y); },
						[](FCirrovaInputContractEntry& Target, const float NewValue) { Target.DefaultVector.Y = NewValue; })
				]);
		}
		else
		{
			DefaultValueWidget = StaticCastSharedRef<SWidget>(SNew(SHorizontalBox)
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.Padding(0.0f, 0.0f, 4.0f, 0.0f)
				[
					MakeNumericBox(
						[](const FCirrovaInputContractEntry& Target) { return static_cast<float>(Target.DefaultVector.X); },
						[](FCirrovaInputContractEntry& Target, const float NewValue) { Target.DefaultVector.X = NewValue; })
				]
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.Padding(4.0f, 0.0f, 4.0f, 0.0f)
				[
					MakeNumericBox(
						[](const FCirrovaInputContractEntry& Target) { return static_cast<float>(Target.DefaultVector.Y); },
						[](FCirrovaInputContractEntry& Target, const float NewValue) { Target.DefaultVector.Y = NewValue; })
				]
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.Padding(4.0f, 0.0f, 0.0f, 0.0f)
				[
					MakeNumericBox(
						[](const FCirrovaInputContractEntry& Target) { return static_cast<float>(Target.DefaultVector.Z); },
						[](FCirrovaInputContractEntry& Target, const float NewValue) { Target.DefaultVector.Z = NewValue; })
				]);
		}
	}
	else if (bIsInt)
	{
		DefaultValueWidget = MakeIntBox(
			[](const FCirrovaInputContractEntry& Target) { return FMath::RoundToInt(Target.DefaultScalar); },
			[](FCirrovaInputContractEntry& Target, const int32 NewValue) { Target.DefaultScalar = static_cast<float>(NewValue); });
	}
	else
	{
		DefaultValueWidget = MakeNumericBox(
			[](const FCirrovaInputContractEntry& Target) { return Target.DefaultScalar; },
			[](FCirrovaInputContractEntry& Target, const float NewValue) { Target.DefaultScalar = NewValue; });
	}

	TSharedRef<SWidget> ExpandedContent = SNullWidget::NullWidget;
	if (bExpanded)
	{
		ExpandedContent = SNew(SVerticalBox)
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 2.0f)
			[
				MakeValueRow(LOCTEXT("TypeLabel", "类型"),
					SNew(SComboBox<TSharedPtr<FString>>)
					.OptionsSource(&TypeOptions)
					.InitiallySelectedItem(InitialType)
					.OnGenerateWidget_Lambda([](TSharedPtr<FString> Item)
					{
						return SNew(STextBlock).Text(FText::FromString(Item.IsValid() ? *Item : FString()));
					})
					.OnSelectionChanged_Lambda([this, Index](TSharedPtr<FString> NewValue, const ESelectInfo::Type SelectInfo)
					{
						if (bUpdatingUi || SelectInfo == ESelectInfo::Direct || !NewValue.IsValid() || !WorkingEntries.IsValidIndex(Index))
						{
							return;
						}
						const ECirrovaInputContractValueType NewType = ParseValueType(*NewValue);
						if (WorkingEntries[Index].Type == NewType)
						{
							return;
						}
						WorkingEntries[Index].Type = NewType;
						ApplyEntries();
					})
					[
						SNew(STextBlock).Text(FText::FromString(CirrovaEditorGraph::DescribeInputContractValueType(Entry.Type)))
					])
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 2.0f)
			[
				MakeValueRow(LOCTEXT("DefaultLabel", "默认值"), DefaultValueWidget)
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 2.0f)
			[
				SNew(SHorizontalBox)
				.Visibility((bIsBool || bIsVector) ? EVisibility::Collapsed : EVisibility::Visible)
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.Padding(0.0f, 0.0f, 4.0f, 0.0f)
				[
					MakeValueRow(LOCTEXT("MinValueLabel", "最小值"), MakeNumericBox(
						[](const FCirrovaInputContractEntry& Target) { return Target.MinValue; },
						[](FCirrovaInputContractEntry& Target, const float NewValue) { Target.MinValue = NewValue; }))
				]
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.Padding(4.0f, 0.0f, 0.0f, 0.0f)
				[
					MakeValueRow(LOCTEXT("MaxValueLabel", "最大值"), MakeNumericBox(
						[](const FCirrovaInputContractEntry& Target) { return Target.MaxValue; },
						[](FCirrovaInputContractEntry& Target, const float NewValue) { Target.MaxValue = NewValue; }))
				]
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 2.0f)
			[
				MakeValueRow(LOCTEXT("UnitLabel", "单位"),
					SNew(SEditableTextBox)
					.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
					.Text(FText::FromString(Entry.Unit))
					.OnTextCommitted_Lambda([this, Index](const FText& NewText, const ETextCommit::Type CommitType)
					{
						if (bUpdatingUi || !WorkingEntries.IsValidIndex(Index))
						{
							return;
						}
						if (CommitType != ETextCommit::OnEnter && CommitType != ETextCommit::OnUserMovedFocus)
						{
							return;
						}
						WorkingEntries[Index].Unit = NewText.ToString();
						ApplyEntries();
					}))
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 2.0f)
			[
				MakeValueRow(LOCTEXT("SemanticsLabel", "语义"),
					SNew(SEditableTextBox)
					.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
					.Text(Entry.Semantics)
					.OnTextCommitted_Lambda([this, Index](const FText& NewText, const ETextCommit::Type CommitType)
					{
						if (bUpdatingUi || !WorkingEntries.IsValidIndex(Index))
						{
							return;
						}
						if (CommitType != ETextCommit::OnEnter && CommitType != ETextCommit::OnUserMovedFocus)
						{
							return;
						}
						WorkingEntries[Index].Semantics = NewText;
						ApplyEntries();
					}))
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 2.0f)
			[
				MakeValueRow(LOCTEXT("DescriptionLabel", "描述"),
					SNew(SEditableTextBox)
					.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
					.Text(Entry.Description)
					.OnTextCommitted_Lambda([this, Index](const FText& NewText, const ETextCommit::Type CommitType)
					{
						if (bUpdatingUi || !WorkingEntries.IsValidIndex(Index))
						{
							return;
						}
						if (CommitType != ETextCommit::OnEnter && CommitType != ETextCommit::OnUserMovedFocus)
						{
							return;
						}
						WorkingEntries[Index].Description = NewText;
						ApplyEntries();
					}))
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 4.0f, 0.0f, 0.0f)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				.Padding(0.0f, 0.0f, 8.0f, 0.0f)
				[
					SNew(SCheckBox)
					.IsChecked(Entry.bOneShot ? ECheckBoxState::Checked : ECheckBoxState::Unchecked)
					.OnCheckStateChanged_Lambda([this, Index](const ECheckBoxState NewState)
					{
						if (bUpdatingUi || !WorkingEntries.IsValidIndex(Index))
						{
							return;
						}
						const bool bValue = NewState == ECheckBoxState::Checked;
						if (WorkingEntries[Index].bOneShot == bValue)
						{
							return;
						}
						WorkingEntries[Index].bOneShot = bValue;
						ApplyEntries();
					})
					[
						SNew(STextBlock).Text(LOCTEXT("OneShotLabel", "单次触发"))
					]
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				.Padding(0.0f, 0.0f, 8.0f, 0.0f)
				[
					SNew(SCheckBox)
					.IsChecked(Entry.bContinuous ? ECheckBoxState::Checked : ECheckBoxState::Unchecked)
					.OnCheckStateChanged_Lambda([this, Index](const ECheckBoxState NewState)
					{
						if (bUpdatingUi || !WorkingEntries.IsValidIndex(Index))
						{
							return;
						}
						const bool bValue = NewState == ECheckBoxState::Checked;
						if (WorkingEntries[Index].bContinuous == bValue)
						{
							return;
						}
						WorkingEntries[Index].bContinuous = bValue;
						ApplyEntries();
					})
					[
						SNew(STextBlock).Text(LOCTEXT("ContinuousLabel", "连续量"))
					]
				]
			];
	}

	const FString DefaultSummary = CirrovaEditorGraph::DescribeInputContractDefault(Entry);
	return SNew(SBorder)
		.BorderImage(FAppStyle::GetBrush("ToolPanel.GroupBorder"))
		.Padding(FMargin(6.0f, 4.0f))
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot()
			.AutoHeight()
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				.Padding(0.0f, 0.0f, 4.0f, 0.0f)
				[
					SNew(SButton)
					.ButtonStyle(FAppStyle::Get(), "FlatButton")
					.ContentPadding(FMargin(2.0f))
					.OnClicked_Lambda([this, EntryName, bExpanded]()
					{
						SetEntryExpanded(EntryName, !bExpanded);
						RebuildEntries();
						return FReply::Handled();
					})
					[
						CollapseArrow
					]
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				.Padding(0.0f, 0.0f, 6.0f, 0.0f)
				[
					SNew(SCirrovaInputContractDragHandle)
					.ContractChannel(EntryName)
				]
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.VAlign(VAlign_Center)
				.Padding(0.0f, 0.0f, 6.0f, 0.0f)
				[
					SNew(SEditableTextBox)
					.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
					.Text(FText::FromName(Entry.Name))
					.ToolTipText(LOCTEXT("NameTooltip", "条目名称；回车提交重命名。"))
					.OnTextCommitted_Lambda([this, Index](const FText& NewText, const ETextCommit::Type CommitType)
					{
						if (bUpdatingUi || !WorkingEntries.IsValidIndex(Index))
						{
							return;
						}
						if (CommitType != ETextCommit::OnEnter && CommitType != ETextCommit::OnUserMovedFocus)
						{
							return;
						}
						const FString Trimmed = NewText.ToString().TrimStartAndEnd();
						if (Trimmed.IsEmpty())
						{
							RequestRefresh();
							return;
						}
						const FName OldName = WorkingEntries[Index].Name;
						const FName NewName(*Trimmed);
						if (NewName == OldName)
						{
							return;
						}
						bool bRenamed = false;
						{
							TGuardValue<bool> Guard(bUpdatingUi, true);
							bRenamed = Controller.IsValid() && Controller->RenameInputContractEntry(OldName, NewName);
						}
						if (bRenamed)
						{
							WorkingEntries[Index].Name = NewName;
							if (const bool* bWasExpanded = ExpandedStates.Find(OldName))
							{
								ExpandedStates.Add(NewName, *bWasExpanded);
								ExpandedStates.Remove(OldName);
							}
						}
						UpdateErrorText();
						RequestRefresh();
					})
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				.Padding(0.0f, 0.0f, 6.0f, 0.0f)
				[
					SNew(STextBlock)
					.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
					.Text(FText::FromString(CirrovaEditorGraph::DescribeInputContractValueType(Entry.Type)))
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				.Padding(0.0f, 0.0f, 6.0f, 0.0f)
				[
					SNew(STextBlock)
					.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
					.Text(FText::FromString(FString::Printf(TEXT("= %s"), *DefaultSummary)))
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				.Padding(0.0f, 0.0f, 4.0f, 0.0f)
				[
					SNew(SButton)
					.ContentPadding(FMargin(6.0f, 1.0f))
					.Text(LOCTEXT("AddToGraphButton", "添加到图"))
					.ToolTipText(LOCTEXT("AddToGraphTooltip", "在载具图中创建该输入契约条目的输入源节点"))
					.OnClicked_Lambda([this, Index]()
					{
						if (Controller.IsValid() && WorkingEntries.IsValidIndex(Index))
						{
							const FVector2D Position = Controller->SuggestNodePosition(FCirrovaGraphLayout::NodeSizeForPins(0, 1));
							if (Controller->CreateInputContractSourceAt(WorkingEntries[Index].Name, Position))
							{
								LocalErrorText.Reset();
							}
							else
							{
								LocalErrorText.Reset();
								UpdateErrorText();
							}
						}
						return FReply::Handled();
					})
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				[
					SNew(SButton)
					.ContentPadding(FMargin(6.0f, 1.0f))
					.Text(LOCTEXT("DeleteEntryButton", "删除"))
					.OnClicked_Lambda([this, Index, EntryName]()
					{
						if (WorkingEntries.IsValidIndex(Index))
						{
							ExpandedStates.Remove(EntryName);
							WorkingEntries.RemoveAt(Index);
							ApplyEntries();
						}
						return FReply::Handled();
					})
				]
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			[
				ExpandedContent
			]
		];
}

void SCirrovaInputContractPanel::ApplyEntries()
{
	if (!Controller.IsValid())
	{
		return;
	}
	FString ValidationError;
	if (!ValidateEntries(WorkingEntries, ValidationError))
	{
		LocalErrorText = ValidationError;
		UpdateErrorText();
		return;
	}
	bool bOk = false;
	{
		TGuardValue<bool> Guard(bUpdatingUi, true);
		bOk = Controller->SetInputContract(WorkingEntries);
	}
	if (!bOk)
	{
		const FString DiagnosticsText = CirrovaAuthoring::Diagnostics::JoinText(
			Controller->GetSession().GetLastDiagnostics(),
			TEXT("\n"));
		if (!DiagnosticsText.IsEmpty())
		{
			LocalErrorText = DiagnosticsText;
		}
	}
	else
	{
		LocalErrorText.Reset();
	}
	UpdateErrorText();
	RequestRefresh();
}

void SCirrovaInputContractPanel::HandleAddClicked()
{
	if (!Controller.IsValid())
	{
		return;
	}
	FCirrovaInputContractEntry Entry;
	Entry.Name = FName(*MakeUniqueInputContractName(WorkingEntries));
	Entry.Type = ECirrovaInputContractValueType::Float;
	Entry.MinValue = 0.0f;
	Entry.MaxValue = 1.0f;
	Entry.DefaultScalar = 0.0f;
	Entry.DefaultVector = FVector::ZeroVector;
	Entry.bOneShot = false;
	Entry.bContinuous = true;
	WorkingEntries.Add(Entry);
	ExpandedStates.Add(Entry.Name, true);
	ApplyEntries();
}

#undef LOCTEXT_NAMESPACE
