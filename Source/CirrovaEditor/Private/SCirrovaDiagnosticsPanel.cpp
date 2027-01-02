#include "SCirrovaDiagnosticsPanel.h"

#include "CirrovaEditorController.h"
#include "CirrovaModuleGraphDocument.h"
#include "Styling/AppStyle.h"
#include "Styling/StyleColors.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Input/SComboBox.h"
#include "Widgets/Input/SSearchBox.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SExpandableArea.h"
#include "Widgets/Layout/SSpacer.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"
#include "Widgets/Views/SListView.h"
#include "Widgets/Views/STableRow.h"

#define LOCTEXT_NAMESPACE "SCirrovaDiagnosticsPanel"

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
	SeverityOptions.Add(MakeShared<FString>(LOCTEXT("SeverityAll", "全部").ToString()));
	SeverityOptions.Add(MakeShared<FString>(LOCTEXT("SeverityError", "错误").ToString()));
	SeverityOptions.Add(MakeShared<FString>(LOCTEXT("SeverityWarning", "警告").ToString()));
	SeverityOptions.Add(MakeShared<FString>(LOCTEXT("SeverityInfo", "信息").ToString()));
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
				.Padding(0.0f, 0.0f, 4.0f, 0.0f)
				[
					SAssignNew(StatusIcon, SImage)
					.Image(FAppStyle::GetBrush("Icons.Info"))
					.ColorAndOpacity(FStyleColors::Foreground)
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				[
					SAssignNew(StatusText, STextBlock)
					.Font(FAppStyle::Get().GetFontStyle("NormalFont"))
					.Text(LOCTEXT("CompileStatusUnknown", "编译状态：—"))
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
						.HintText(LOCTEXT("SearchHint", "过滤代码或消息..."))
						.OnTextChanged_Lambda([this](const FText& NewText)
						{
							HandleSearchChanged(NewText);
						})
					]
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
				SAssignNew(SummaryArea, SExpandableArea)
				.InitiallyCollapsed(true)
				.BorderImage(FAppStyle::GetBrush("DetailsView.CategoryTop"))
				.AreaTitle(LOCTEXT("GraphSummaryTitle", "模块图摘要"))
				.BodyContent()
				[
					SNew(SBox)
					.Padding(FMargin(4.0f, 2.0f))
					[
						SAssignNew(SummaryText, STextBlock)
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
	if (SeverityOptions.IsValidIndex(1) && NewValue == SeverityOptions[1])
	{
		SeverityFilter = 1;
	}
	else if (SeverityOptions.IsValidIndex(2) && NewValue == SeverityOptions[2])
	{
		SeverityFilter = 2;
	}
	else if (SeverityOptions.IsValidIndex(3) && NewValue == SeverityOptions[3])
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
	UpdateSummary();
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
	FText Text = LOCTEXT("CompileStatusPassed", "编译状态：通过");
	FSlateColor Color = FStyleColors::Success;
	const FSlateBrush* IconBrush = FAppStyle::GetBrush("Icons.Success");
	if (Errors > 0)
	{
		Text = FText::Format(
			LOCTEXT("CompileStatusErrors", "编译状态：错误 {0} / 警告 {1}"),
			FText::AsNumber(Errors),
			FText::AsNumber(Warnings));
		Color = FStyleColors::Error;
		IconBrush = FAppStyle::GetBrush("Icons.Error");
	}
	else if (Warnings > 0)
	{
		Text = FText::Format(
			LOCTEXT("CompileStatusWarnings", "编译状态：警告 {0}"),
			FText::AsNumber(Warnings));
		Color = FStyleColors::Warning;
		IconBrush = FAppStyle::GetBrush("Icons.Warning");
	}
	StatusText->SetText(Text);
	StatusText->SetColorAndOpacity(Color);
	if (StatusIcon.IsValid())
	{
		StatusIcon->SetImage(IconBrush);
		StatusIcon->SetColorAndOpacity(Color);
	}
}

void SCirrovaDiagnosticsPanel::UpdateSummary()
{
	if (!SummaryText.IsValid())
	{
		return;
	}
	if (!Controller.IsValid())
	{
		SummaryText->SetText(FText::GetEmpty());
		return;
	}
	const UCirrovaModuleGraph* Graph = Controller->GetModuleGraph();
	const int32 ModuleCount = Graph ? Graph->Modules.Num() : 0;
	const int32 SourceCount = Graph ? Graph->Sources.Num() : 0;
	const int32 EdgeCount = Graph ? Graph->Edges.Num() : 0;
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
	const FText ValidText = Validation.ModuleGraph.bValid
		? LOCTEXT("GraphValidationPassed", "通过")
		: LOCTEXT("GraphValidationFailed", "失败");
	const FText Text = FText::Format(
		LOCTEXT("GraphSummaryFormat", "模块 {0} · 输入源 {1} · 连线 {2}\n图校验：{3} · 错误 {4} · 警告 {5}"),
		FText::AsNumber(ModuleCount),
		FText::AsNumber(SourceCount),
		FText::AsNumber(EdgeCount),
		ValidText,
		FText::AsNumber(Errors),
		FText::AsNumber(Warnings));
	SummaryText->SetText(Text);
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

#undef LOCTEXT_NAMESPACE
