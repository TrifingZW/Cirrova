#include "CirrovaModuleDefinitionDetails.h"

#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleLibrary.h"
#include "DetailCategoryBuilder.h"
#include "DetailLayoutBuilder.h"
#include "DetailWidgetRow.h"
#include "PropertyHandle.h"
#include "ScopedTransaction.h"
#include "Styling/StyleColors.h"
#include "UObject/Package.h"
#include "Widgets/DeclarativeSyntaxSupport.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SComboBox.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Notifications/SErrorText.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "CirrovaModuleDefinitionDetails"

namespace
{
	void AddInfoRow(
		IDetailCategoryBuilder& Category,
		const FText& Label,
		const FText& Value,
		const FSlateColor& ValueColor
	)
	{
		const FSlateFontInfo DetailFont = IDetailLayoutBuilder::GetDetailFont();
		FDetailWidgetRow& Row = Category.AddCustomRow(Label);
		Row.NameContent()
			.VAlign(VAlign_Center)
			[
				SNew(STextBlock)
				.Text(Label)
				.Font(DetailFont)
				.ColorAndOpacity(FSlateColor::UseSubduedForeground())
			];
		Row.ValueContent()
			.VAlign(VAlign_Center)
			[
				SNew(STextBlock)
				.Text(Value)
				.Font(DetailFont)
				.ColorAndOpacity(ValueColor)
				.AutoWrapText(true)
			];
	}

	void AddStatusRow(
		IDetailCategoryBuilder& Category,
		const FText& Label,
		const FText& StatusText,
		const FSlateColor& BackgroundColor
	)
	{
		const FSlateFontInfo DetailFont = IDetailLayoutBuilder::GetDetailFont();
		FDetailWidgetRow& Row = Category.AddCustomRow(Label);
		Row.NameContent()
			.VAlign(VAlign_Center)
			[
				SNew(STextBlock)
				.Text(Label)
				.Font(DetailFont)
				.ColorAndOpacity(FSlateColor::UseSubduedForeground())
			];
		Row.ValueContent()
			.VAlign(VAlign_Center)
			[
				SNew(SErrorText)
				.ErrorText(StatusText)
				.BackgroundColor(BackgroundColor)
				.Font(DetailFont)
				.AutoWrapText(true)
			];
	}
}

TSharedRef<IDetailCustomization> FCirrovaModuleDefinitionDetails::MakeInstance()
{
	return MakeShared<FCirrovaModuleDefinitionDetails>();
}

void FCirrovaModuleDefinitionDetails::CustomizeDetails(const TSharedPtr<IDetailLayoutBuilder>& DetailBuilder)
{
	if (!DetailBuilder.IsValid())
	{
		return;
	}
	WeakDetailBuilder = DetailBuilder;
	CustomizeDetails(*DetailBuilder);
}

void FCirrovaModuleDefinitionDetails::CustomizeDetails(IDetailLayoutBuilder& DetailBuilder)
{
	UCirrovaModuleDefinition* Definition = nullptr;
	TArray<TWeakObjectPtr<UObject>> Objects;
	DetailBuilder.GetObjectsBeingCustomized(Objects);
	for (const TWeakObjectPtr<UObject>& Object : Objects)
	{
		if (UCirrovaModuleDefinition* Candidate = Cast<UCirrovaModuleDefinition>(Object.Get()))
		{
			Definition = Candidate;
			break;
		}
	}
	EditedDefinition = Definition;

	BuildOverviewCategory(DetailBuilder, Definition);
	BuildTemplateCategory(DetailBuilder, Definition);
	BuildPropertyCategories(DetailBuilder);
}

void FCirrovaModuleDefinitionDetails::BuildOverviewCategory(
	IDetailLayoutBuilder& DetailBuilder,
	const UCirrovaModuleDefinition* Definition
)
{
	IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
		FName(TEXT("CirrovaModuleDefinitionOverview")),
		LOCTEXT("OverviewCategory", "概览与校验"),
		ECategoryPriority::Important);

	if (!Definition)
	{
		AddStatusRow(
			Category,
			LOCTEXT("ResolveStatusLabel", "解析状态"),
			LOCTEXT("NoDefinitionSelected", "未选中模块定义资产。"),
			FSlateColor(FStyleColors::Error));
		return;
	}

	FCirrovaResolvedModuleDefinition Resolved;
	FString ResolveError;
	bool bResolved = false;
	if (Definition->GetOutermost() == GetTransientPackage())
	{
		bResolved = FCirrovaModuleCatalog::Get().ResolveByTypeId(Definition->TypeId, Resolved, &ResolveError);
	}
	else
	{
		FCirrovaModuleDefinitionRef Ref;
		Ref.AssetPath = FSoftObjectPath(Definition);
		bResolved = FCirrovaModuleCatalog::Get().ResolveEffectiveDefinition(
			Ref, Definition->TypeId, Resolved, &ResolveError);
	}

	AddStatusRow(
		Category,
		LOCTEXT("ResolveStatusLabel", "解析状态"),
		bResolved ? LOCTEXT("ResolveSucceeded", "解析成功") : LOCTEXT("ResolveFailed", "解析失败"),
		bResolved ? FSlateColor(FStyleColors::Success) : FSlateColor(FStyleColors::Error));

	if (!bResolved)
	{
		const FText ErrorText = ResolveError.IsEmpty()
			? LOCTEXT("ResolveFailedDefault", "模块定义解析失败。")
			: FText::FromString(ResolveError);
		Category.AddCustomRow(LOCTEXT("ResolveErrorSearch", "解析错误"))
			.WholeRowContent()
			[
				SNew(SErrorText)
				.ErrorText(ErrorText)
				.Font(IDetailLayoutBuilder::GetDetailFont())
				.AutoWrapText(true)
			];
	}

	const FText TypeIdText = bResolved
		? FText::FromName(Resolved.TypeId)
		: FText::FromName(Definition->TypeId);
	AddInfoRow(
		Category,
		LOCTEXT("TypeIdLabel", "TypeId"),
		TypeIdText,
		FSlateColor(FStyleColors::Foreground));

	const FText DisplayNameText = bResolved && !Resolved.DisplayName.IsEmpty()
		? Resolved.DisplayName
		: (Definition->DisplayName.IsEmpty()
			? LOCTEXT("NoDisplayName", "（未设置）")
			: Definition->DisplayName);
	AddInfoRow(
		Category,
		LOCTEXT("DisplayNameLabel", "显示名称"),
		DisplayNameText,
		FSlateColor(FStyleColors::Foreground));

	const FString SourcePathText = bResolved && !Resolved.SourcePath.IsEmpty()
		? Resolved.SourcePath
		: Definition->GetPathName();
	AddInfoRow(
		Category,
		LOCTEXT("SourcePathLabel", "来源路径"),
		FText::FromString(SourcePathText),
		FSlateColor(FStyleColors::Foreground));

	AddInfoRow(
		Category,
		LOCTEXT("BuiltInLabel", "内置定义"),
		bResolved && Resolved.bIsBuiltIn ? LOCTEXT("Yes", "是") : LOCTEXT("No", "否"),
		FSlateColor(FStyleColors::Foreground));

	const FText ExecutorText = bResolved
		? (Resolved.ExecutorId.IsNone()
			? LOCTEXT("NoPhysicsExecutor", "无（仅拓扑/玩法）")
			: FText::FromName(Resolved.ExecutorId))
		: (Definition->ExecutorId.IsNone()
			? LOCTEXT("NoPhysicsExecutor", "无（仅拓扑/玩法）")
			: FText::FromName(Definition->ExecutorId));
	AddInfoRow(
		Category,
		LOCTEXT("ExecutorLabel", "物理执行器"),
		ExecutorText,
		FSlateColor(FStyleColors::Foreground));

	if (bResolved)
	{
		const FText Summary = FText::FromString(FString::Printf(
			TEXT("端口 %d · 模式 %d · 输出 %d · 参数 %d · 角色槽 %d · 行为 %d · 表现规则 %d"),
			Resolved.Ports.Num(),
			Resolved.Modes.Num(),
			Resolved.Outputs.Num(),
			Resolved.Parameters.Num(),
			Resolved.RoleSlots.Num(),
			Resolved.Behaviors.Num(),
			Resolved.PresentationRules.Num()));
		AddInfoRow(
			Category,
			LOCTEXT("SummaryLabel", "内容摘要"),
			Summary,
			FSlateColor::UseSubduedForeground());
	}
}

void FCirrovaModuleDefinitionDetails::BuildTemplateCategory(
	IDetailLayoutBuilder& DetailBuilder,
	UCirrovaModuleDefinition* Definition
)
{
	BuiltInTemplates.Reset();
	SelectedTemplate.Reset();
	TemplateStatusError.Reset();
	if (Definition)
	{
		TArray<FCirrovaResolvedModuleDefinition> Library;
		FCirrovaModuleCatalog::Get().GetEffectiveLibrary(Library);
		for (FCirrovaResolvedModuleDefinition& Entry : Library)
		{
			if (!Entry.bIsBuiltIn)
			{
				continue;
			}
			TSharedPtr<FCirrovaResolvedModuleDefinition> Item =
				MakeShared<FCirrovaResolvedModuleDefinition>(MoveTemp(Entry));
			if (Item->TypeId == Definition->TypeId)
			{
				SelectedTemplate = Item;
			}
			BuiltInTemplates.Add(Item);
		}
	}

	IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
		FName(TEXT("CirrovaModuleDefinitionTemplate")),
		LOCTEXT("TemplateCategory", "内置模板"),
		ECategoryPriority::Important);

	Category.AddCustomRow(LOCTEXT("ApplyTemplateSearch", "从内置定义填充"))
		.NameContent()
		[
			SNew(STextBlock)
			.Text(LOCTEXT("ApplyTemplateLabel", "从内置定义填充"))
			.ColorAndOpacity(FSlateColor::UseSubduedForeground())
		]
		.ValueContent()
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot()
			.AutoWidth()
			.VAlign(VAlign_Center)
			[
				SNew(SBox)
				.WidthOverride(280.0f)
				[
					SNew(SComboBox<TSharedPtr<FCirrovaResolvedModuleDefinition>>)
					.OptionsSource(&BuiltInTemplates)
					.InitiallySelectedItem(SelectedTemplate)
					.IsEnabled(Definition != nullptr)
					.OnGenerateWidget_Lambda([](TSharedPtr<FCirrovaResolvedModuleDefinition> Item)
					{
						return SNew(STextBlock)
							.Text(Item.IsValid()
								? FText::FromString(FString::Printf(
									TEXT("%s (%s)"),
									*Item->DisplayName.ToString(),
									*Item->TypeId.ToString()))
								: FText::GetEmpty());
					})
					.OnSelectionChanged_Lambda(
						[this](TSharedPtr<FCirrovaResolvedModuleDefinition> NewSelection, ESelectInfo::Type)
						{
							SelectedTemplate = NewSelection;
							SetTemplateStatus(FText::GetEmpty(), false);
						})
					[
						SNew(STextBlock)
						.Text_Lambda([this]()
						{
							if (!SelectedTemplate.IsValid())
							{
								return LOCTEXT("SelectBuiltInTemplate", "选择内置模块定义...");
							}
							return FText::FromString(FString::Printf(
								TEXT("%s (%s)"),
								*SelectedTemplate->DisplayName.ToString(),
								*SelectedTemplate->TypeId.ToString()));
						})
					]
				]
			]
			+ SHorizontalBox::Slot()
			.AutoWidth()
			.VAlign(VAlign_Center)
			.Padding(6.0f, 0.0f, 0.0f, 0.0f)
			[
				SNew(SButton)
				.ContentPadding(FMargin(8.0f, 2.0f))
				.Text(LOCTEXT("ApplyTemplateButton", "填充到当前定义"))
				.ToolTipText(LOCTEXT(
					"ApplyTemplateTooltip",
					"用所选内置模块定义的字段覆盖当前资产的身份、拓扑、执行器、端口、模式、输出、参数、角色槽、默认行为、表现规则与拓扑绑定；保留图标、架构版本与表现处理器类。"))
				.IsEnabled_Lambda([this]()
				{
					return SelectedTemplate.IsValid() && EditedDefinition.IsValid();
				})
				.OnClicked_Lambda([this]()
				{
					return HandleApplyTemplate();
				})
			]
		];

	Category.AddCustomRow(LOCTEXT("TemplateStatusSearch", "模板应用状态"))
		.Visibility(TAttribute<EVisibility>::CreateLambda([this]()
		{
			return StatusMessage.IsEmpty() ? EVisibility::Collapsed : EVisibility::Visible;
		}))
		.WholeRowContent()
		[
			SAssignNew(TemplateStatusError, SErrorText)
			.ErrorText(StatusMessage)
			.BackgroundColor_Lambda([this]()
			{
				return bStatusIsError
					? FSlateColor(FStyleColors::Error)
					: FSlateColor(FStyleColors::Success);
			})
			.Font(IDetailLayoutBuilder::GetDetailFont())
			.AutoWrapText(true)
		];
}

void FCirrovaModuleDefinitionDetails::BuildPropertyCategories(IDetailLayoutBuilder& DetailBuilder)
{
	const auto AddProperty = [&DetailBuilder](
		IDetailCategoryBuilder& Category,
		const FName PropertyName,
		const FText& DisplayName
	)
	{
		TSharedRef<IPropertyHandle> Handle =
			DetailBuilder.GetProperty(PropertyName, UCirrovaModuleDefinition::StaticClass());
		if (Handle->IsValidHandle())
		{
			Category.AddProperty(Handle).DisplayName(DisplayName);
		}
	};

	{
		IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
			FName(TEXT("模块定义|身份")),
			LOCTEXT("IdentityCategory", "身份"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, TypeId), LOCTEXT("TypeIdProperty", "类型标识"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, DisplayName), LOCTEXT("DisplayNameProperty", "显示名称"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, Description), LOCTEXT("DescriptionProperty", "描述"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, Category), LOCTEXT("CategoryProperty", "分类"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, Icon), LOCTEXT("IconProperty", "图标"));
	}
	{
		IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
			FName(TEXT("模块定义|版本")),
			LOCTEXT("VersionCategory", "版本"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, SchemaVersion), LOCTEXT("SchemaVersionProperty", "架构版本"));
	}
	{
		IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
			FName(TEXT("模块定义|拓扑")),
			LOCTEXT("TopologyCategory", "拓扑合同"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, ExecutionClass), LOCTEXT("ExecutionClassProperty", "执行类别"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, GraphTypeId), LOCTEXT("GraphTypeIdProperty", "图类型 ID"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, Ports), LOCTEXT("PortsProperty", "端口"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, Modes), LOCTEXT("ModesProperty", "执行模式"));
	}
	{
		IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
			FName(TEXT("模块定义|物理执行")),
			LOCTEXT("PhysicsCategory", "物理执行"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, ExecutorId), LOCTEXT("ExecutorIdProperty", "执行器 ID"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, Outputs), LOCTEXT("OutputsProperty", "输出"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, AnimationContract), LOCTEXT("AnimationContractProperty", "动画契约"));
	}
	{
		IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
			FName(TEXT("模块定义|参数")),
			LOCTEXT("ParametersCategory", "参数"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, Parameters), LOCTEXT("ParametersProperty", "参数"));
	}
	{
		IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
			FName(TEXT("模块定义|角色")),
			LOCTEXT("RolesCategory", "角色"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, RoleSlots), LOCTEXT("RoleSlotsProperty", "角色槽"));
	}
	{
		IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
			FName(TEXT("模块定义|玩法行为")),
			LOCTEXT("BehaviorsCategory", "玩法行为"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, DefaultBehaviors), LOCTEXT("DefaultBehaviorsProperty", "默认玩法行为"));
	}
	{
		IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
			FName(TEXT("模块定义|表现输出")),
			LOCTEXT("PresentationCategory", "表现输出"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, DefaultPresentationRules), LOCTEXT("DefaultPresentationRulesProperty", "默认表现规则"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, PresentationHandlerClass), LOCTEXT("PresentationHandlerClassProperty", "表现处理器类"));
	}
	{
		IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
			FName(TEXT("模块定义|拓扑绑定")),
			LOCTEXT("TopologyBindingCategory", "拓扑绑定"));
		AddProperty(Category, GET_MEMBER_NAME_CHECKED(UCirrovaModuleDefinition, TopologyBinding), LOCTEXT("TopologyBindingProperty", "拓扑绑定"));
	}
}

void FCirrovaModuleDefinitionDetails::SetTemplateStatus(const FText& Message, bool bIsError)
{
	StatusMessage = Message;
	bStatusIsError = bIsError;
	if (TemplateStatusError.IsValid())
	{
		TemplateStatusError->SetError(StatusMessage);
	}
}

FReply FCirrovaModuleDefinitionDetails::HandleApplyTemplate()
{
	UCirrovaModuleDefinition* Definition = EditedDefinition.Get();
	TSharedPtr<IDetailLayoutBuilder> DetailBuilder = WeakDetailBuilder.Pin();
	if (!Definition || !DetailBuilder.IsValid() || !SelectedTemplate.IsValid())
	{
		SetTemplateStatus(LOCTEXT("ApplyTemplateMissing", "请先选择要填充的内置模块定义。"), true);
		return FReply::Handled();
	}

	FScopedTransaction Transaction(LOCTEXT("ApplyTemplateTransaction", "填充内置模块模板"));
	Definition->Modify();
	FString Error;
	if (!CirrovaEditor::ApplyModuleDefinitionTemplate(*Definition, *SelectedTemplate, Error))
	{
		Transaction.Cancel();
		SetTemplateStatus(
			Error.IsEmpty()
				? LOCTEXT("ApplyTemplateFailedDefault", "填充内置模板失败。")
				: FText::FromString(Error),
			true);
		return FReply::Handled();
	}

	SetTemplateStatus(FText::GetEmpty(), false);
	Definition->MarkPackageDirty();
	FCirrovaModuleCatalog::Get().RefreshFromAssetRegistry();
	FCirrovaModuleCatalog::Get().OnCatalogChanged.Broadcast();
	DetailBuilder->ForceRefreshDetails();
	return FReply::Handled();
}

#undef LOCTEXT_NAMESPACE
