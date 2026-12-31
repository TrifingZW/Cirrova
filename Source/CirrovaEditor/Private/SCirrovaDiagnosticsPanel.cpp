#include "SCirrovaDiagnosticsPanel.h"

#include "CirrovaEditorController.h"
#include "Styling/AppStyle.h"
#include "Styling/StyleColors.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SComboBox.h"
#include "Widgets/Input/SSearchBox.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Layout/SSpacer.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"
#include "Widgets/Views/SListView.h"
#include "Widgets/Views/STableRow.h"

namespace
{
	FString BuildDiagnosticLocation(const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic)
	{
		TArray<FString> Parts;
		if (Diagnostic.NodeId != 0)
		{
			Parts.Add(FString::Printf(TEXT("节点 #%lld"), Diagnostic.NodeId));
		}
		if (Diagnostic.EdgeId != 0)
		{
			Parts.Add(FString::Printf(TEXT("边 #%lld"), Diagnostic.EdgeId));
		}
		if (!Diagnostic.RoleName.IsNone())
		{
			Parts.Add(FString::Printf(TEXT("角色 %s"), *Diagnostic.RoleName.ToString()));
		}
		if (!Diagnostic.ChannelName.IsNone())
		{
			Parts.Add(FString::Printf(TEXT("通道 %s"), *Diagnostic.ChannelName.ToString()));
		}
		if (Parts.IsEmpty())
		{
			return FString();
		}
		return FString(TEXT("  · ")) + FString::Join(Parts, TEXT(" · "));
	}
}

void SCirrovaDiagnosticsPanel::Construct(const FArguments& InArgs)
{
	Controller = InArgs._Controller;
	SeverityOptions.Reset();
	SeverityOptions.Add(MakeShared<FString>(TEXT("全部")));
	SeverityOptions.Add(MakeShared<FString>(TEXT("错误")));
	SeverityOptions.Add(MakeShared<FString>(TEXT("警告")));
	SeverityOptions.Add(MakeShared<FString>(TEXT("信息")));
	SelectedSeverityOption = SeverityOptions[0];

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
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				[
					SAssignNew(StatusText, STextBlock)
					.Font(FAppStyle::Get().GetFontStyle("NormalFont"))
					.Text(FText::FromString(TEXT("编译状态：—")))
					.ColorAndOpacity(FStyleColors::Foreground)
				]
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				[
					SNew(SSpacer)
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				.Padding(0.0f, 0.0f, 4.0f, 0.0f)
				[
					SAssignNew(SeverityCombo, SComboBox<TSharedPtr<FString>>)
					.OptionsSource(&SeverityOptions)
					.InitiallySelectedItem(SelectedSeverityOption)
					.OnGenerateWidget_Lambda([](TSharedPtr<FString> Option)
					{
						return SNew(STextBlock).Text(FText::FromString(Option.IsValid() ? *Option : FString()));
					})
					.OnSelectionChanged(this, &SCirrovaDiagnosticsPanel::HandleSeverityChanged)
					[
						SNew(SBox)
						.WidthOverride(72.0f)
						[
							SNew(STextBlock)
							.Text_Lambda([this]()
							{
								return SelectedSeverityOption.IsValid()
									? FText::FromString(*SelectedSeverityOption)
									: FText::GetEmpty();
							})
						]
					]
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.Padding(0.0f, 0.0f, 4.0f, 0.0f)
				[
					SNew(SBox)
					.WidthOverride(180.0f)
					[
						SAssignNew(SearchBox, SSearchBox)
						.HintText(FText::FromString(TEXT("过滤代码或消息...")))
						.OnTextChanged_Lambda([this](const FText& NewText)
						{
							HandleSearchChanged(NewText);
						})
					]
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				[
					SNew(SButton)
					.ContentPadding(FMargin(8.0f, 2.0f))
					.Text(FText::FromString(TEXT("校验")))
					.OnClicked_Lambda([this]()
					{
						if (Controller.IsValid())
						{
							Controller->Validate();
						}
						return FReply::Handled();
					})
				]
			]
			+ SVerticalBox::Slot()
			.FillHeight(1.0f)
			[
				SAssignNew(ListView, SListView<TSharedPtr<FCirrovaDiagnosticRow>>)
				.ListItemsSource(&Rows)
				.SelectionMode(ESelectionMode::Single)
				.OnGenerateRow(this, &SCirrovaDiagnosticsPanel::GenerateRow)
				.OnMouseButtonClick(this, &SCirrovaDiagnosticsPanel::HandleRowActivated)
				.OnMouseButtonDoubleClick(this, &SCirrovaDiagnosticsPanel::HandleRowActivated)
			]
			+ SVerticalBox::Slot()
			.AutoHeight()
			.Padding(0.0f, 4.0f, 0.0f, 0.0f)
			[
				SAssignNew(ResolvedModesBox, SBox)
				.Visibility(EVisibility::Collapsed)
				.HeightOverride(72.0f)
				[
					SNew(SScrollBox)
					+ SScrollBox::Slot()
					.Padding(4.0f, 2.0f)
					[
						SAssignNew(ResolvedModesText, STextBlock)
						.Font(FAppStyle::Get().GetFontStyle("NormalFont"))
						.Text(FText::GetEmpty())
						.ColorAndOpacity(FSlateColor::UseSubduedForeground())
						.AutoWrapText(true)
					]
				]
			]
		]
	];

	if (Controller.IsValid())
	{
		Controller->OnValidationChanged.AddSP(this, &SCirrovaDiagnosticsPanel::HandleValidationChanged);
		Controller->OnChanged.AddSP(this, &SCirrovaDiagnosticsPanel::HandleChanged);
		Controller->OnActiveGraphChanged.AddSP(this, &SCirrovaDiagnosticsPanel::HandleActiveGraphChanged);
	}
	RefreshAll();
}

SCirrovaDiagnosticsPanel::~SCirrovaDiagnosticsPanel() = default;

void SCirrovaDiagnosticsPanel::HandleValidationChanged()
{
	RefreshAll();
}

void SCirrovaDiagnosticsPanel::HandleChanged()
{
	RefreshAll();
}

void SCirrovaDiagnosticsPanel::HandleActiveGraphChanged()
{
	RefreshAll();
}

void SCirrovaDiagnosticsPanel::HandleSeverityChanged(TSharedPtr<FString> NewValue, const ESelectInfo::Type SelectInfo)
{
	if (SelectInfo == ESelectInfo::Direct || !NewValue.IsValid())
	{
		return;
	}
	SelectedSeverityOption = NewValue;
	if (*NewValue == TEXT("错误"))
	{
		SeverityFilter = 1;
	}
	else if (*NewValue == TEXT("警告"))
	{
		SeverityFilter = 2;
	}
	else if (*NewValue == TEXT("信息"))
	{
		SeverityFilter = 3;
	}
	else
	{
		SeverityFilter = 0;
	}
	RebuildRows();
}

void SCirrovaDiagnosticsPanel::HandleSearchChanged(const FText& NewText)
{
	SearchText = NewText.ToString();
	RebuildRows();
}

void SCirrovaDiagnosticsPanel::HandleRowActivated(TSharedPtr<FCirrovaDiagnosticRow> Item)
{
	if (!Item.IsValid() || !Controller.IsValid())
	{
		return;
	}
	Controller->JumpToDiagnostic(Item->Diagnostic);
}

void SCirrovaDiagnosticsPanel::RefreshAll()
{
	UpdateStatus();
	RebuildRows();
	UpdateResolvedModes();
}

void SCirrovaDiagnosticsPanel::UpdateStatus()
{
	if (!StatusText.IsValid() || !Controller.IsValid())
	{
		return;
	}
	const CirrovaAuthoring::FCirrovaDefinitionEditorValidation& Validation = Controller->GetValidation();
	int32 Errors = 0;
	int32 Warnings = 0;
	for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Validation.Diagnostics)
	{
		if (Diagnostic.IsError())
		{
			++Errors;
		}
		else if (Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Warning)
		{
			++Warnings;
		}
	}
	FString Text;
	FSlateColor Color = FStyleColors::Success;
	if (Errors > 0)
	{
		Text = FString::Printf(TEXT("编译状态：错误 %d / 警告 %d"), Errors, Warnings);
		Color = FStyleColors::Error;
	}
	else if (Warnings > 0)
	{
		Text = FString::Printf(TEXT("编译状态：警告 %d"), Warnings);
		Color = FStyleColors::Warning;
	}
	else
	{
		Text = TEXT("编译状态：通过");
	}
	StatusText->SetText(FText::FromString(Text));
	StatusText->SetColorAndOpacity(Color);
}

void SCirrovaDiagnosticsPanel::UpdateResolvedModes()
{
	if (!ResolvedModesText.IsValid())
	{
		return;
	}
	if (!Controller.IsValid())
	{
		ResolvedModesText->SetText(FText::GetEmpty());
		if (ResolvedModesBox.IsValid())
		{
			ResolvedModesBox->SetVisibility(EVisibility::Collapsed);
		}
		return;
	}
	const TArray<CirrovaAuthoring::FCirrovaResolvedModuleMode>& Modes = Controller->GetValidation().ResolvedModes;
	if (Modes.IsEmpty())
	{
		ResolvedModesText->SetText(FText::FromString(TEXT("解析模式：无")));
		if (ResolvedModesBox.IsValid())
		{
			ResolvedModesBox->SetVisibility(EVisibility::Collapsed);
		}
		return;
	}
	if (ResolvedModesBox.IsValid())
	{
		ResolvedModesBox->SetVisibility(EVisibility::Visible);
	}
	TArray<FString> Lines;
	Lines.Reserve(Modes.Num());
	for (const CirrovaAuthoring::FCirrovaResolvedModuleMode& Mode : Modes)
	{
		Lines.Add(Mode.Describe());
	}
	ResolvedModesText->SetText(FText::FromString(FString(TEXT("解析模式：\n")) + FString::Join(Lines, TEXT("\n"))));
}

void SCirrovaDiagnosticsPanel::RebuildRows()
{
	Rows.Reset();
	if (Controller.IsValid())
	{
		const CirrovaAuthoring::FCirrovaDefinitionEditorValidation& Validation = Controller->GetValidation();
		for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Validation.Diagnostics)
		{
			if (SeverityFilter == 1 && !Diagnostic.IsError())
			{
				continue;
			}
			if (SeverityFilter == 2 && Diagnostic.Severity != ECirrovaDefinitionDiagnosticSeverity::Warning)
			{
				continue;
			}
			if (SeverityFilter == 3 && Diagnostic.Severity != ECirrovaDefinitionDiagnosticSeverity::Info)
			{
				continue;
			}
			const FString Text = FString::Printf(
				TEXT("%s  %s%s"),
				*Diagnostic.Code.ToString(),
				*Diagnostic.Message,
				*BuildDiagnosticLocation(Diagnostic));
			if (!SearchText.IsEmpty() && !Text.Contains(SearchText, ESearchCase::IgnoreCase))
			{
				continue;
			}
			TSharedPtr<FCirrovaDiagnosticRow> Row = MakeShared<FCirrovaDiagnosticRow>();
			Row->Diagnostic = Diagnostic;
			Row->Text = Text;
			Rows.Add(Row);
		}
	}
	if (ListView.IsValid())
	{
		ListView->RequestListRefresh();
	}
}

TSharedRef<ITableRow> SCirrovaDiagnosticsPanel::GenerateRow(
	TSharedPtr<FCirrovaDiagnosticRow> Item,
	const TSharedRef<STableViewBase>& OwnerTable
)
{
	if (!Item.IsValid())
	{
		return SNew(STableRow<TSharedPtr<FCirrovaDiagnosticRow>>, OwnerTable);
	}
	const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic = Item->Diagnostic;
	FSlateColor Color = FStyleColors::Foreground;
	const FSlateBrush* IconBrush = FAppStyle::GetBrush("Icons.Info");
	if (Diagnostic.IsError())
	{
		Color = FStyleColors::Error;
		IconBrush = FAppStyle::GetBrush("Icons.Error");
	}
	else if (Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Warning)
	{
		Color = FStyleColors::Warning;
		IconBrush = FAppStyle::GetBrush("Icons.Warning");
	}
	return SNew(STableRow<TSharedPtr<FCirrovaDiagnosticRow>>, OwnerTable)
		.Padding(FMargin(4.0f, 2.0f))
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot()
			.AutoWidth()
			.VAlign(VAlign_Top)
			.Padding(0.0f, 1.0f, 6.0f, 0.0f)
			[
				SNew(SImage)
				.Image(IconBrush)
				.ColorAndOpacity(Color)
			]
			+ SHorizontalBox::Slot()
			.FillWidth(1.0f)
			[
				SNew(STextBlock)
				.Font(FAppStyle::Get().GetFontStyle("NormalFont"))
				.Text(FText::FromString(Item->Text))
				.ColorAndOpacity(Color)
				.AutoWrapText(true)
			]
		];
}
