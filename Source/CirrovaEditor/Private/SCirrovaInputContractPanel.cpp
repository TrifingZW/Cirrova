#include "SCirrovaInputContractPanel.h"

#include "SCirrovaNodePalette.h"
#include "CirrovaEditorController.h"
#include "Input/Events.h"
#include "Styling/AppStyle.h"
#include "Types/SlateEnums.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Input/SComboBox.h"
#include "Widgets/Input/SEditableTextBox.h"
#include "Widgets/Input/SNumericEntryBox.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Notifications/SErrorText.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/SOverlay.h"
#include "Widgets/Text/STextBlock.h"
#include "Widgets/Views/SListView.h"
#include "Widgets/Views/STableRow.h"

namespace
{
	FString DescribeValueType(const ECirrovaInputContractValueType Type)
	{
		switch (Type)
		{
		case ECirrovaInputContractValueType::Bool: return FString(TEXT("Bool"));
		case ECirrovaInputContractValueType::Int: return FString(TEXT("Int"));
		case ECirrovaInputContractValueType::Float: return FString(TEXT("Float"));
		case ECirrovaInputContractValueType::Vector2D: return FString(TEXT("Vector2D"));
		case ECirrovaInputContractValueType::Vector3D: return FString(TEXT("Vector3D"));
		default: return FString(TEXT("未知类型"));
		}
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

	bool IsVectorType(const ECirrovaInputContractValueType Type)
	{
		return Type == ECirrovaInputContractValueType::Vector2D
			|| Type == ECirrovaInputContractValueType::Vector3D;
	}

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

	/** 整行可拖拽：拖到载具图画布创建输入源节点。 */
	class SCirrovaInputContractEntryRow final : public SCompoundWidget
	{
	public:
		SLATE_BEGIN_ARGS(SCirrovaInputContractEntryRow) {}
		SLATE_END_ARGS()

		void Construct(
			const FArguments& InArgs,
			const FName InContractChannel,
			const TSharedRef<SWidget>& InContent)
		{
			ContractChannel = InContractChannel;
			ChildSlot
			[
				InContent
			];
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
			.Padding(4.0f, 2.0f)
			[
				SNew(STextBlock)
				.Font(FAppStyle::Get().GetFontStyle("NormalFont"))
				.Text(FText::FromString(TEXT("输入契约声明可用的输入源条目。条目可拖入载具图画布创建输入源节点，也可拖到模块输入端口直接建立连接；修改会立即写回资产。")))
				.ColorAndOpacity(FSlateColor::UseSubduedForeground())
				.AutoWrapText(true)
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(4.0f, 0.0f, 4.0f, 2.0f)
			[
				SAssignNew(ErrorText, SErrorText)
				.Font(FAppStyle::Get().GetFontStyle("NormalFont"))
				.AutoWrapText(true)
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(2.0f, 2.0f, 2.0f, 4.0f)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot()
				.AutoWidth()
				[
					SNew(SButton)
					.ContentPadding(FMargin(8.0f, 2.0f))
					.Text(FText::FromString(TEXT("添加条目")))
					.OnClicked_Lambda([this]()
					{
						HandleAddClicked();
						return FReply::Handled();
					})
				]
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.VAlign(VAlign_Center)
				.Padding(8.0f, 0.0f, 0.0f, 0.0f)
				[
					SNew(STextBlock)
					.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
					.Text(FText::FromString(TEXT("拖动条目到画布创建输入源；名称回车提交重命名，其余字段失焦或回车提交。")))
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
					.AutoWrapText(true)
				]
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
					.Text(FText::FromString(TEXT("（暂无输入契约条目；添加条目后可拖入载具图创建输入源）")))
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
		TSharedPtr<FCirrovaInputContractRow> Row = MakeShared<FCirrovaInputContractRow>();
		Row->EntryIndex = Index;
		Row->Entry = WorkingEntries[Index];
		Rows.Add(Row);
	}
	if (EmptyText.IsValid())
	{
		EmptyText->SetVisibility(WorkingEntries.IsEmpty() ? EVisibility::HitTestInvisible : EVisibility::Collapsed);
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

	const auto MakeValueRow = [](const FString& Label, TSharedRef<SWidget> Content) -> TSharedRef<SWidget>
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
					.Text(FText::FromString(Label))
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
	TSharedRef<SWidget> TypeCombo = SNew(SComboBox<TSharedPtr<FString>>)
		.OptionsSource(&TypeOptions)
		.InitiallySelectedItem(InitialType)
		.OnGenerateWidget_Lambda([](TSharedPtr<FString> Item)
		{
			return SNew(STextBlock).Text(FText::FromString(Item.IsValid() ? *Item : FString()));
		})
		.OnSelectionChanged_Lambda([this, Index](TSharedPtr<FString> NewValue, const ESelectInfo::Type SelectInfo)
		{
			(void)SelectInfo;
			if (bUpdatingUi || !NewValue.IsValid() || !WorkingEntries.IsValidIndex(Index))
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
			SNew(STextBlock)
			.Text(FText::FromString(DescribeValueType(Entry.Type)))
		];

	TSharedRef<SWidget> DefaultValueRow = IsVectorType(Entry.Type)
		? StaticCastSharedRef<SWidget>(
			SNew(SHorizontalBox)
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
			])
		: StaticCastSharedRef<SWidget>(
			MakeNumericBox(
				[](const FCirrovaInputContractEntry& Target) { return Target.DefaultScalar; },
				[](FCirrovaInputContractEntry& Target, const float NewValue) { Target.DefaultScalar = NewValue; }));

	TSharedRef<SWidget> Card = SNew(SBorder)
		.BorderImage(FAppStyle::GetBrush("ToolPanel.GroupBorder"))
		.Padding(FMargin(6.0f, 4.0f))
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 1.0f)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				.Padding(0.0f, 0.0f, 6.0f, 0.0f)
				[
					SNew(STextBlock)
					.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
					.Text(FText::FromString(TEXT("≡ 拖动")))
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
					.ToolTipText(FText::FromString(TEXT("拖到载具图画布创建输入源节点，或拖到模块输入端口直接连接")))
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				.Padding(0.0f, 0.0f, 4.0f, 0.0f)
				[
					SNew(SBox)
					.WidthOverride(34.0f)
					[
						SNew(STextBlock)
						.Font(FAppStyle::Get().GetFontStyle("SmallFont"))
						.Text(FText::FromString(TEXT("名称")))
						.ColorAndOpacity(FSlateColor::UseSubduedForeground())
					]
				]
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.VAlign(VAlign_Center)
				[
					SNew(SEditableTextBox)
					.Text(FText::FromName(Entry.Name))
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
						if (Controller.IsValid() && Controller->RenameInputContractEntry(OldName, NewName))
						{
							WorkingEntries[Index].Name = NewName;
						}
						UpdateErrorText();
						RequestRefresh();
					})
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				.Padding(6.0f, 0.0f, 0.0f, 0.0f)
				[
					SNew(SButton)
					.ContentPadding(FMargin(8.0f, 2.0f))
					.Text(FText::FromString(TEXT("添加到图")))
					.ToolTipText(FText::FromString(TEXT("在载具图中创建该输入契约条目的输入源节点")))
					.OnClicked_Lambda([this, Index]()
					{
						if (Controller.IsValid() && WorkingEntries.IsValidIndex(Index))
						{
							const FVector2D Position = Controller->SuggestNodePosition(FVector2D(216.0, 78.0));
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
				.Padding(4.0f, 0.0f, 0.0f, 0.0f)
				[
					SNew(SButton)
					.ContentPadding(FMargin(8.0f, 2.0f))
					.Text(FText::FromString(TEXT("删除")))
					.OnClicked_Lambda([this, Index]()
					{
						if (WorkingEntries.IsValidIndex(Index))
						{
							WorkingEntries.RemoveAt(Index);
							ApplyEntries();
						}
						return FReply::Handled();
					})
				]
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 1.0f)
			[
				MakeValueRow(TEXT("类型"), TypeCombo)
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 1.0f)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.Padding(0.0f, 0.0f, 4.0f, 0.0f)
				[
					MakeValueRow(TEXT("最小值"), MakeNumericBox(
						[](const FCirrovaInputContractEntry& Target) { return Target.MinValue; },
						[](FCirrovaInputContractEntry& Target, const float NewValue) { Target.MinValue = NewValue; }))
				]
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.Padding(4.0f, 0.0f, 0.0f, 0.0f)
				[
					MakeValueRow(TEXT("最大值"), MakeNumericBox(
						[](const FCirrovaInputContractEntry& Target) { return Target.MaxValue; },
						[](FCirrovaInputContractEntry& Target, const float NewValue) { Target.MaxValue = NewValue; }))
				]
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 1.0f)
			[
				MakeValueRow(IsVectorType(Entry.Type) ? TEXT("默认向量") : TEXT("默认值"), DefaultValueRow)
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 1.0f)
			[
				MakeValueRow(TEXT("单位"),
					SNew(SEditableTextBox)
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
			.Padding(0.0f, 1.0f)
			[
				MakeValueRow(TEXT("语义"),
					SNew(SEditableTextBox)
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
			.Padding(0.0f, 1.0f)
			[
				MakeValueRow(TEXT("描述"),
					SNew(SEditableTextBox)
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
			.Padding(0.0f, 2.0f, 0.0f, 0.0f)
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
						SNew(STextBlock).Text(FText::FromString(TEXT("单次触发")))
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
						SNew(STextBlock).Text(FText::FromString(TEXT("连续量")))
					]
				]
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				[
					SNew(STextBlock).Text(FText::GetEmpty())
				]
			]
		];

	return SNew(SCirrovaInputContractEntryRow, Entry.Name, Card);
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
	if (bOk)
	{
		LocalErrorText.Reset();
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
	ApplyEntries();
}
