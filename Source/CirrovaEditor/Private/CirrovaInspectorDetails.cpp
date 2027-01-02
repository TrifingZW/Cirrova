#include "CirrovaInspectorDetails.h"

#include "CirrovaAuthoring.h"
#include "CirrovaEditorController.h"
#include "CirrovaEditorGraphUtils.h"
#include "CirrovaGameplayBehavior.h"
#include "CirrovaInspectorProxy.h"
#include "CirrovaInputContract.h"
#include "CirrovaModule.h"
#include "CirrovaPhysicsStrategy.h"
#include "CirrovaPresentationRule.h"
#include "CirrovaRoleContract.h"
#include "DetailCategoryBuilder.h"
#include "DetailLayoutBuilder.h"
#include "DetailWidgetRow.h"
#include "IDetailsView.h"
#include "Input/Reply.h"
#include "PropertyCustomizationHelpers.h"
#include "Styling/AppStyle.h"
#include "Styling/SlateColor.h"
#include "Styling/StyleColors.h"
#include "UObject/Class.h"
#include "UObject/StrongObjectPtr.h"
#include "UObject/UObjectGlobals.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SComboBox.h"
#include "Widgets/Input/SEditableTextBox.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "CirrovaInspectorDetails"

namespace
{
	FCirrovaEditorController* GetController(const TWeakObjectPtr<UCirrovaInspectorProxy>& ProxyWeak)
	{
		const UCirrovaInspectorProxy* Proxy = ProxyWeak.Get();
		return Proxy ? Proxy->Controller : nullptr;
	}

	TSharedRef<SWidget> MakeButton(
		const FText& Label,
		TFunction<void()> Action,
		const bool bEnabled = true,
		const EVisibility Visibility = EVisibility::Visible
	)
	{
		return SNew(SButton)
			.ContentPadding(FMargin(8.0f, 2.0f))
			.IsEnabled(bEnabled)
			.Visibility(Visibility)
			.OnClicked_Lambda([Action = MoveTemp(Action)]()
			{
				if (Action)
				{
					Action();
				}
				return FReply::Handled();
			})
			.Content()
			[
				SNew(STextBlock)
				.Font(IDetailLayoutBuilder::GetDetailFont())
				.Text(Label)
			];
	}

	void AddInspectorInfoRow(
		IDetailCategoryBuilder& Category,
		const FText& Label,
		const FText& Value,
		const FSlateColor& ValueColor
	)
	{
		Category.AddCustomRow(Label)
			.NameContent()
			[
				SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
				.Text(Label)
				.ColorAndOpacity(FSlateColor::UseSubduedForeground())
				.AutoWrapText(true)
			]
			.ValueContent()
			[
				SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
				.Text(Value)
				.ColorAndOpacity(ValueColor)
				.AutoWrapText(true)
			];
	}

	void AddNoteRow(
		IDetailCategoryBuilder& Category,
		const FText& FilterText,
		const FText& Text,
		const FSlateColor& Color
	)
	{
		Category.AddCustomRow(FilterText)
			.WholeRowContent()
			[
				SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
				.Text(Text)
				.ColorAndOpacity(Color)
				.AutoWrapText(true)
			];
	}

	void AddSectionHeader(IDetailCategoryBuilder& Category, const FText& Text)
	{
		Category.AddCustomRow(Text)
			.WholeRowContent()
			[
				SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFontBold())
				.Text(Text)
				.ColorAndOpacity(FSlateColor::UseSubduedForeground())
				.Margin(FMargin(0.0f, 4.0f, 0.0f, 1.0f))
			];
	}

	FString ToDisplayString(const FText& Text)
	{
		return Text.ToString();
	}

	FString ToDisplayString(const FString& Text)
	{
		return Text;
	}

	FString ToDisplayString(const FName& Name)
	{
		return Name.ToString();
	}

	FString DescribeRoleType(const ECirrovaRoleType Type)
	{
		if (const FCirrovaRoleTypeDescriptor* Descriptor = CirrovaRoleContract::FindRoleTypeDescriptor(Type))
		{
			if (!Descriptor->DisplayName.IsEmpty())
			{
				return FString::Printf(TEXT("%s（%s）"), *Descriptor->DisplayName, *Descriptor->TypeName.ToString());
			}
			return Descriptor->TypeName.ToString();
		}
		return FString::Printf(TEXT("未注册角色类型（%d）"), static_cast<int32>(Type));
	}

	FString JoinFieldKeys(const TArray<FName>& Keys)
	{
		TArray<FString> Parts;
		Parts.Reserve(Keys.Num());
		for (const FName& Key : Keys)
		{
			Parts.Add(Key.ToString());
		}
		return Parts.IsEmpty() ? FString(TEXT("—")) : FString::Join(Parts, TEXT("、"));
	}

	FString DescribePresentationSourceKind(const ECirrovaPresentationRuleSourceKind Kind)
	{
		switch (Kind)
		{
		case ECirrovaPresentationRuleSourceKind::ModuleOutput: return FString(TEXT("模块输出"));
		case ECirrovaPresentationRuleSourceKind::ModuleAnimation: return FString(TEXT("模块动画"));
		case ECirrovaPresentationRuleSourceKind::GameplayValue: return FString(TEXT("玩法数值"));
		case ECirrovaPresentationRuleSourceKind::Event: return FString(TEXT("玩法事件"));
		default: return FString(TEXT("未知来源"));
		}
	}

	FString DescribePresentationSemantic(const ECirrovaPresentationSemantic Semantic)
	{
		switch (Semantic)
		{
		case ECirrovaPresentationSemantic::SpinAroundAxis: return FString(TEXT("绕轴旋转"));
		case ECirrovaPresentationSemantic::TranslateAlongAxis: return FString(TEXT("沿轴平移"));
		case ECirrovaPresentationSemantic::Visibility: return FString(TEXT("可见性"));
		case ECirrovaPresentationSemantic::AudioScalar: return FString(TEXT("音频标量参数"));
		case ECirrovaPresentationSemantic::SkeletalBone: return FString(TEXT("骨骼变换"));
		case ECirrovaPresentationSemantic::CustomChannel: return FString(TEXT("自定义通道"));
		default: return FString(TEXT("未知语义"));
		}
	}

	FString DescribePortDecl(const FCirrovaModulePortDecl& Port)
	{
		return FString::Printf(
			TEXT("%s · %s · %s · 容量 %d"),
			*Port.Name.ToString(),
			*CirrovaAuthoring::DescribeDomain(Port.Domain),
			*CirrovaAuthoring::DescribeDirection(Port.Direction),
			FMath::Max(1, Port.MaxConnections));
	}

	void BuildModuleCategories(
		IDetailLayoutBuilder& DetailBuilder,
		const TWeakObjectPtr<UCirrovaInspectorProxy>& ProxyWeak,
		FCirrovaEditorController* Controller,
		const int64 ModuleId
	)
	{
		IDetailCategoryBuilder& ModuleCategory = DetailBuilder.EditCategory(
			FName(TEXT("CirrovaInspector.Module")),
			LOCTEXT("ModuleCategory", "模块"),
			ECategoryPriority::Important);

		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot = Controller->GetSnapshot();
		const UCirrovaModuleGraph* Graph = Snapshot.GetModuleGraph();
		const FCirrovaGraphModule* ModuleNode = CirrovaEditorGraph::FindModule(Graph, ModuleId);
		if (!ModuleNode)
		{
			AddNoteRow(
				ModuleCategory,
				LOCTEXT("ModuleMissingFilter", "模块不存在"),
				LOCTEXT("ModuleMissing", "选中的模块不存在。"),
				FSlateColor(FStyleColors::Warning));
			return;
		}
		const UCirrovaModule* Module = ModuleNode->Module.Get();
		const TWeakPtr<IDetailsView> DetailsViewWeak = DetailBuilder.GetDetailsViewSharedPtr();
		const auto RefreshDetailsOnFailure = [DetailsViewWeak](const bool bSucceeded)
		{
			if (bSucceeded)
			{
				return;
			}
			if (const TSharedPtr<IDetailsView> View = DetailsViewWeak.Pin())
			{
				View->RequestForceRefresh();
			}
		};

		const FString DisplayNameText = CirrovaEditorGraph::GetModuleDisplayName(Module);
		const FString TypeIdText = Module ? Module->TypeId.ToString() : FString(TEXT("—"));
		const FString DescriptionText = Module ? Module->Description.ToString() : FString();
		const FString CategoryText = Module
			? CirrovaEditorGraph::DescribeModuleCategory(Module->Category)
			: FString(TEXT("—"));

		ModuleCategory.AddCustomRow(LOCTEXT("ModuleHeaderFilter", "模块"))
			.WholeRowContent()
			[
				SNew(SVerticalBox)
				+ SVerticalBox::Slot()
				.AutoHeight()
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot()
					.FillWidth(1.0f)
					.VAlign(VAlign_Center)
					[
						SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFontBold())
						.Text(FText::FromString(DisplayNameText))
						.ColorAndOpacity(FStyleColors::Foreground)
						.AutoWrapText(true)
					]
					+ SHorizontalBox::Slot()
					.AutoWidth()
					.VAlign(VAlign_Center)
					.Padding(8.0f, 0.0f, 0.0f, 0.0f)
					[
						SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
						.Text(FText::FromString(FString::Printf(TEXT("#%lld"), ModuleId)))
						.ColorAndOpacity(FSlateColor::UseSubduedForeground())
					]
				]
				+ SVerticalBox::Slot()
				.AutoHeight()
				[
					SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
					.Text(FText::FromString(FString::Printf(TEXT("%s · %s"), *TypeIdText, *CategoryText)))
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
				]
				+ SVerticalBox::Slot()
				.AutoHeight()
				.Padding(0.0f, 4.0f, 0.0f, 0.0f)
				[
					SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
					.Text(FText::FromString(DescriptionText))
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
					.AutoWrapText(true)
					.Visibility(DescriptionText.IsEmpty() ? EVisibility::Collapsed : EVisibility::Visible)
				]
			];

		{
			IDetailCategoryBuilder& ClassCategory = DetailBuilder.EditCategory(
				FName(TEXT("CirrovaInspector.ModuleClass")),
				LOCTEXT("ModuleClassCategory", "模块类"));

			UClass* CurrentClass = Module ? Module->GetClass() : nullptr;
			TWeakObjectPtr<UClass> SelectedClass(CurrentClass);
			AddInspectorInfoRow(
				ClassCategory,
				LOCTEXT("CurrentModuleClassLabel", "当前模块类"),
				FText::FromString(CurrentClass ? CurrentClass->GetPathName() : FString(TEXT("—"))),
				FSlateColor(FStyleColors::Foreground));

			ClassCategory.AddCustomRow(LOCTEXT("ReplaceModuleClassFilter", "替换模块类"))
				.NameContent()
				[
					SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
					.Text(LOCTEXT("ReplaceModuleClassLabel", "替换模块类"))
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
					.AutoWrapText(true)
				]
				.ValueContent()
				[
					SNew(SClassPropertyEntryBox)
					.MetaClass(UCirrovaModule::StaticClass())
					.AllowNone(false)
					.AllowAbstract(false)
					.ToolTipText(LOCTEXT("ReplaceModuleClassTooltip", "替换该节点实例的模块类，同名属性按反射值迁移。"))
					.SelectedClass_Lambda([SelectedClass]() -> const UClass*
					{
						return SelectedClass.Get();
					})
					.OnSetClass_Lambda([ProxyWeak, ModuleId, RefreshDetailsOnFailure](const UClass* NewClass)
					{
						FCirrovaEditorController* EditController = GetController(ProxyWeak);
						if (!EditController || !NewClass)
						{
							return;
						}
						if (!EditController->SetModuleClass(ModuleId, const_cast<UClass*>(NewClass)))
						{
							RefreshDetailsOnFailure(false);
						}
					})
				];
		}

		{
			IDetailCategoryBuilder& RoleCategory = DetailBuilder.EditCategory(
				FName(TEXT("CirrovaInspector.Roles")),
				LOCTEXT("RolesCategory", "角色绑定"));

			if (!Module || Module->RoleSlots.IsEmpty())
			{
				AddNoteRow(
					RoleCategory,
					LOCTEXT("RolesEmptyFilter", "无角色"),
					LOCTEXT("RolesEmpty", "（该模块未声明角色槽）"),
					FSlateColor::UseSubduedForeground());
			}
			else
			{
				for (const FCirrovaModuleRoleSlotDecl& Slot : Module->RoleSlots)
				{
					const FString DefaultRoleName = CirrovaEditorGraph::DefaultRoleName(Slot.SlotName, ModuleId).ToString();
					const FCirrovaModuleRoleBinding* Binding = ModuleNode->RoleBindings.FindByPredicate(
						[&Slot](const FCirrovaModuleRoleBinding& Candidate) { return Candidate.SlotName == Slot.SlotName; });
					const FString CurrentRoleName = (Binding && !Binding->RoleName.IsNone())
						? Binding->RoleName.ToString()
						: DefaultRoleName;
					const FString SlotNameText = Slot.SlotName.IsNone() ? FString(TEXT("（未命名槽）")) : Slot.SlotName.ToString();
					const FString SlotDisplay = ToDisplayString(Slot.DisplayName);
					const FString RoleTypeText = DescribeRoleType(Slot.RoleType);
					FString Label = SlotDisplay.IsEmpty() || SlotDisplay == SlotNameText
						? SlotNameText
						: FString::Printf(TEXT("%s（%s）"), *SlotDisplay, *SlotNameText);
					if (!RoleTypeText.IsEmpty()
						&& RoleTypeText != SlotDisplay
						&& RoleTypeText != SlotNameText
						&& !RoleTypeText.StartsWith(SlotDisplay))
					{
						Label += FString::Printf(TEXT(" · %s"), *RoleTypeText);
					}
					const FString Description = ToDisplayString(Slot.Description);
					const FString Fields = JoinFieldKeys(Slot.FieldKeys);
					FString Tooltip = FString::Printf(TEXT("槽位：%s\n角色类型：%s\n字段：%s"), *SlotNameText, *RoleTypeText, *Fields);
					if (!Description.IsEmpty())
					{
						Tooltip = Description + TEXT("\n") + Tooltip;
					}
					const FName SlotName = Slot.SlotName;

					RoleCategory.AddCustomRow(FText::FromString(Label))
						.NameContent()
						[
							SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
							.Text(FText::FromString(Label))
							.ColorAndOpacity(FSlateColor::UseSubduedForeground())
							.AutoWrapText(true)
							.ToolTipText(FText::FromString(Tooltip))
						]
						.ValueContent()
						[
							SNew(SVerticalBox)
							+ SVerticalBox::Slot()
							.AutoHeight()
							[
								SNew(SEditableTextBox).Font(IDetailLayoutBuilder::GetDetailFont())
								.Text(FText::FromString(CurrentRoleName))
								.HintText(FText::FromString(DefaultRoleName))
								.ToolTipText(FText::FromString(Tooltip))
								.OnTextCommitted_Lambda([ProxyWeak, ModuleId, SlotName, RefreshDetailsOnFailure](const FText& NewText, const ETextCommit::Type CommitType)
								{
									if (CommitType != ETextCommit::OnEnter && CommitType != ETextCommit::OnUserMovedFocus)
									{
										return;
									}
									FCirrovaEditorController* EditController = GetController(ProxyWeak);
									if (!EditController)
									{
										return;
									}
									const FString Trimmed = NewText.ToString().TrimStartAndEnd();
									const FName NewRoleName = Trimmed.IsEmpty() ? NAME_None : FName(*Trimmed);
									if (!EditController->SetModuleRoleName(ModuleId, SlotName, NewRoleName))
									{
										RefreshDetailsOnFailure(false);
									}
								})
							]
							+ SVerticalBox::Slot()
							.AutoHeight()
							.Padding(0.0f, 2.0f, 0.0f, 0.0f)
							[
								SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
								.Text(FText::FromString(Description))
								.ColorAndOpacity(FSlateColor::UseSubduedForeground())
								.AutoWrapText(true)
								.Visibility(Description.IsEmpty() ? EVisibility::Collapsed : EVisibility::Visible)
							]
						];
				}
			}
		}

		{
			IDetailCategoryBuilder& AdvancedCategory = DetailBuilder.EditCategory(
				FName(TEXT("CirrovaInspector.Advanced")),
				LOCTEXT("AdvancedCategory", "高级/技术信息"));
			AdvancedCategory.InitiallyCollapsed(true);

			AddInspectorInfoRow(
				AdvancedCategory,
				LOCTEXT("AdvancedTypeIdLabel", "TypeId"),
				FText::FromString(TypeIdText),
				FSlateColor(FStyleColors::Foreground));
			AddInspectorInfoRow(
				AdvancedCategory,
				LOCTEXT("AdvancedNodeIdLabel", "节点 ID"),
				FText::FromString(FString::Printf(TEXT("%lld"), ModuleId)),
				FSlateColor(FStyleColors::Foreground));
			AddInspectorInfoRow(
				AdvancedCategory,
				LOCTEXT("AdvancedCategoryLabel", "分类"),
				FText::FromString(CategoryText),
				FSlateColor(FStyleColors::Foreground));
			if (Module)
			{
				const UClass* PhysicsClass = Module->PhysicsStrategyClass.Get();
				if (!PhysicsClass && Module->Physics)
				{
					PhysicsClass = Module->Physics->GetClass();
				}
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedPhysicsStrategyLabel", "物理策略"),
					FText::FromString(PhysicsClass ? PhysicsClass->GetPathName() : FString(TEXT("—"))),
					FSlateColor(FStyleColors::Foreground));

				FString PortsText;
				for (const FCirrovaModulePortDecl& Port : Module->Ports)
				{
					PortsText += DescribePortDecl(Port) + TEXT("\n");
				}
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedPortsLabel", "端口"),
					FText::FromString(PortsText.IsEmpty() ? FString(TEXT("（无端口）")) : PortsText),
					FSlateColor(FStyleColors::Foreground));

				FString OutputsText;
				for (const FCirrovaModuleOutputDecl& Output : Module->Outputs)
				{
					OutputsText += FString::Printf(
						TEXT("%s · %s · %s\n"),
						*Output.Key.ToString(),
						*CirrovaAuthoring::DescribeOutputUnit(Output.Unit),
						*Output.Semantics);
				}
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedOutputsLabel", "输出"),
					FText::FromString(OutputsText.IsEmpty() ? FString(TEXT("（无输出）")) : OutputsText),
					FSlateColor(FStyleColors::Foreground));

				FString RulesText;
				for (const FCirrovaPresentationRule& Rule : Module->PresentationRules)
				{
					RulesText += FString::Printf(
						TEXT("%s：%s[%s] → %s · %s\n"),
						*Rule.RuleId.ToString(),
						*DescribePresentationSourceKind(Rule.SourceKind),
						*Rule.SourceKey.ToString(),
						*DescribePresentationSemantic(Rule.Semantic),
						*Rule.TargetSlot.ToString());
				}
				if (!RulesText.IsEmpty())
				{
					AddInspectorInfoRow(
						AdvancedCategory,
						LOCTEXT("AdvancedPresentationRulesLabel", "表现规则"),
						FText::FromString(RulesText),
						FSlateColor(FStyleColors::Foreground));
				}
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedBehaviorsLabel", "玩法行为"),
					FText::FromString(FString::Printf(TEXT("%d 个"), Module->GameplayBehaviors.Num())),
					FSlateColor(FStyleColors::Foreground));
			}
		}
	}

	void BuildSourceCategory(
		IDetailLayoutBuilder& DetailBuilder,
		const TWeakObjectPtr<UCirrovaInspectorProxy>& ProxyWeak,
		FCirrovaEditorController* Controller,
		const int64 SourceId
	)
	{
		IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
			FName(TEXT("CirrovaInspector.Source")),
			LOCTEXT("SourceCategory", "输入源"),
			ECategoryPriority::Important);

		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot = Controller->GetSnapshot();
		const FCirrovaGraphSource* Source = CirrovaEditorGraph::FindSource(Snapshot.GetModuleGraph(), SourceId);
		if (!Source)
		{
			AddNoteRow(
				Category,
				LOCTEXT("SourceMissingFilter", "输入源不存在"),
				LOCTEXT("SourceMissing", "选中的输入源不存在。"),
				FSlateColor(FStyleColors::Warning));
			return;
		}

		const FName Channel = Source->Channel;
		const TWeakPtr<IDetailsView> DetailsViewWeak = DetailBuilder.GetDetailsViewSharedPtr();
		const auto RefreshDetailsOnFailure = [DetailsViewWeak](const bool bSucceeded)
		{
			if (bSucceeded)
			{
				return;
			}
			if (const TSharedPtr<IDetailsView> View = DetailsViewWeak.Pin())
			{
				View->RequestForceRefresh();
			}
		};
		Category.AddCustomRow(LOCTEXT("SourceHeaderFilter", "输入源"))
			.WholeRowContent()
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.VAlign(VAlign_Center)
				[
					SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFontBold())
					.Text(LOCTEXT("SourceTitle", "输入源"))
					.ColorAndOpacity(FStyleColors::Foreground)
				]
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				[
					SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
					.Text(FText::FromString(FString::Printf(TEXT("#%lld"), SourceId)))
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
				]
			];
		AddInspectorInfoRow(
			Category,
			LOCTEXT("SourceNodeIdLabel", "节点 ID"),
			FText::FromString(FString::Printf(TEXT("%lld"), SourceId)),
			FSlateColor(FStyleColors::Foreground));

		TSharedPtr<TArray<TSharedPtr<FString>>> ChannelOptions = MakeShared<TArray<TSharedPtr<FString>>>();
		TSharedPtr<FString> SelectedOption;
		for (const FCirrovaInputContractEntry& Entry : Snapshot.InputContract)
		{
			if (Entry.Name.IsNone())
			{
				continue;
			}
			TSharedPtr<FString> Option = MakeShared<FString>(Entry.Name.ToString());
			ChannelOptions->Add(Option);
			if (Entry.Name == Channel)
			{
				SelectedOption = Option;
			}
		}
		TSharedPtr<FString> CurrentChannelText = MakeShared<FString>(Channel.IsNone() ? FString() : Channel.ToString());
		if (ChannelOptions->IsEmpty())
		{
			AddInspectorInfoRow(
				Category,
				LOCTEXT("SourceChannelLabel", "通道"),
				LOCTEXT("NoChannelsAvailable", "输入契约中没有可用通道。"),
				FSlateColor(FStyleColors::Warning));
		}
		else
		{
			Category.AddCustomRow(LOCTEXT("SourceChannelFilter", "通道"))
				.NameContent()
				[
					SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
					.Text(LOCTEXT("SourceChannelLabel", "通道"))
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
					.AutoWrapText(true)
				]
				.ValueContent()
				[
					SNew(SComboBox<TSharedPtr<FString>>)
					.OptionsSource(ChannelOptions.Get())
					.InitiallySelectedItem(SelectedOption)
					.ToolTipText(LOCTEXT("SourceChannelTooltip", "输入源引用的输入契约通道。"))
					.OnGenerateWidget_Lambda([](TSharedPtr<FString> Option)
					{
						return SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont()).Text(FText::FromString(Option.IsValid() ? *Option : FString()));
					})
					.OnSelectionChanged_Lambda([ProxyWeak, SourceId, CurrentChannelText, ChannelOptions, RefreshDetailsOnFailure](TSharedPtr<FString> NewValue, const ESelectInfo::Type SelectInfo)
					{
						if (SelectInfo == ESelectInfo::Direct || !NewValue.IsValid())
						{
							return;
						}
						if (ChannelOptions.IsValid() && !ChannelOptions->Contains(NewValue))
						{
							return;
						}
						FCirrovaEditorController* EditController = GetController(ProxyWeak);
						const bool bApplied = EditController && EditController->SetSourceChannel(SourceId, FName(**NewValue));
						if (bApplied)
						{
							*CurrentChannelText = *NewValue;
						}
						else
						{
							RefreshDetailsOnFailure(false);
						}
					})
					[
						SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont()).Text_Lambda([CurrentChannelText]()
						{
							return FText::FromString(*CurrentChannelText);
						})
					]
				];
		}

		const FCirrovaInputContractEntry* ContractEntry = Snapshot.InputContract.FindByPredicate(
			[Channel](const FCirrovaInputContractEntry& Candidate) { return Candidate.Name == Channel; });
		if (ContractEntry)
		{
			AddSectionHeader(Category, LOCTEXT("InputContractHeader", "输入契约"));
			AddInspectorInfoRow(
				Category,
				LOCTEXT("InputContractTypeLabel", "类型"),
				FText::FromString(CirrovaEditorGraph::DescribeInputContractValueType(ContractEntry->Type)),
				FSlateColor(FStyleColors::Foreground));
			if (ContractEntry->Type != ECirrovaInputContractValueType::Bool
				&& !CirrovaEditorGraph::IsVectorContractType(ContractEntry->Type))
			{
				AddInspectorInfoRow(
					Category,
					LOCTEXT("InputContractRangeLabel", "范围"),
					FText::FromString(FString::Printf(TEXT("%.3f ~ %.3f"), ContractEntry->MinValue, ContractEntry->MaxValue)),
					FSlateColor(FStyleColors::Foreground));
			}
			AddInspectorInfoRow(
				Category,
				LOCTEXT("InputContractDefaultLabel", "默认值"),
				FText::FromString(CirrovaEditorGraph::DescribeInputContractDefault(*ContractEntry)),
				FSlateColor(FStyleColors::Foreground));
			if (!ContractEntry->Unit.IsEmpty())
			{
				AddInspectorInfoRow(
					Category,
					LOCTEXT("InputContractUnitLabel", "单位"),
					FText::FromString(ContractEntry->Unit),
					FSlateColor(FStyleColors::Foreground));
			}
			const FString SemanticsText = ToDisplayString(ContractEntry->Semantics);
			if (!SemanticsText.IsEmpty())
			{
				AddInspectorInfoRow(
					Category,
					LOCTEXT("InputContractSemanticsLabel", "语义"),
					FText::FromString(SemanticsText),
					FSlateColor(FStyleColors::Foreground));
			}
			const FString DescriptionText = ToDisplayString(ContractEntry->Description);
			if (!DescriptionText.IsEmpty())
			{
				AddInspectorInfoRow(
					Category,
					LOCTEXT("InputContractDescriptionLabel", "描述"),
					FText::FromString(DescriptionText),
					FSlateColor(FStyleColors::Foreground));
			}
		}
		else
		{
			AddNoteRow(
				Category,
				LOCTEXT("InputContractMissingFilter", "未声明通道"),
				FText::FromString(
					Channel.IsNone()
						? FString(TEXT("该输入源尚未指定通道。"))
						: FString::Printf(TEXT("当前通道 %s 未在输入契约中声明。"), *Channel.ToString())),
				FSlateColor(FStyleColors::Warning));
		}

		Category.AddCustomRow(LOCTEXT("DeleteSourceFilter", "删除输入源"))
			.WholeRowContent()
			[
				MakeButton(LOCTEXT("DeleteSourceButton", "删除输入源"), [ProxyWeak, SourceId, RefreshDetailsOnFailure]()
				{
					if (FCirrovaEditorController* EditController = GetController(ProxyWeak))
					{
						RefreshDetailsOnFailure(EditController->DeleteNode(SourceId));
					}
				})
			];
	}

	void BuildEdgeCategory(
		IDetailLayoutBuilder& DetailBuilder,
		const TWeakObjectPtr<UCirrovaInspectorProxy>& ProxyWeak,
		FCirrovaEditorController* Controller,
		const int64 EdgeId
	)
	{
		IDetailCategoryBuilder& Category = DetailBuilder.EditCategory(
			FName(TEXT("CirrovaInspector.Edge")),
			LOCTEXT("EdgeCategory", "边"),
			ECategoryPriority::Important);

		const FCirrovaGraphEdge* Edge = CirrovaEditorGraph::FindEdge(Controller->GetSnapshot().GetModuleGraph(), EdgeId);
		if (!Edge)
		{
			AddNoteRow(
				Category,
				LOCTEXT("EdgeMissingFilter", "边不存在"),
				LOCTEXT("EdgeMissing", "选中的边不存在。"),
				FSlateColor(FStyleColors::Warning));
			return;
		}

		Category.AddCustomRow(LOCTEXT("EdgeHeaderFilter", "边"))
			.WholeRowContent()
			[
				SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFontBold())
				.Text(FText::FromString(FString::Printf(TEXT("边 #%lld"), EdgeId)))
				.ColorAndOpacity(FStyleColors::Foreground)
			];
		AddInspectorInfoRow(
			Category,
			LOCTEXT("EdgeSourceLabel", "源端点"),
			FText::FromString(FString::Printf(
				TEXT("%lld（%s）"),
				Edge->Source.NodeId,
				*Edge->Source.Port.ToString())),
			FSlateColor(FStyleColors::Foreground));
		AddInspectorInfoRow(
			Category,
			LOCTEXT("EdgeTargetLabel", "目标端点"),
			FText::FromString(FString::Printf(
				TEXT("%lld（%s）"),
				Edge->Target.NodeId,
				*Edge->Target.Port.ToString())),
			FSlateColor(FStyleColors::Foreground));
		Category.AddCustomRow(LOCTEXT("DeleteEdgeFilter", "删除边"))
			.WholeRowContent()
			[
				MakeButton(LOCTEXT("DeleteEdgeButton", "删除边"), [ProxyWeak, EdgeId, DetailsViewWeak = TWeakPtr<IDetailsView>(DetailBuilder.GetDetailsViewSharedPtr())]()
				{
					FCirrovaEditorController* EditController = GetController(ProxyWeak);
					if (!EditController || EditController->DeleteEdge(EdgeId))
					{
						return;
					}
					if (const TSharedPtr<IDetailsView> View = DetailsViewWeak.Pin())
					{
						View->RequestForceRefresh();
					}
				})
			];
	}
}

TSharedRef<IDetailCustomization> FCirrovaInspectorDetails::MakeInstance()
{
	return MakeShared<FCirrovaInspectorDetails>();
}

void FCirrovaInspectorDetails::CustomizeDetails(IDetailLayoutBuilder& DetailBuilder)
{
	UCirrovaInspectorProxy* Proxy = nullptr;
	TArray<TWeakObjectPtr<UObject>> Objects;
	DetailBuilder.GetObjectsBeingCustomized(Objects);
	for (const TWeakObjectPtr<UObject>& Object : Objects)
	{
		if (UCirrovaInspectorProxy* Candidate = Cast<UCirrovaInspectorProxy>(Object.Get()))
		{
			Proxy = Candidate;
			break;
		}
	}
	if (!Proxy || !Proxy->Controller)
	{
		return;
	}

	const TWeakObjectPtr<UCirrovaInspectorProxy> ProxyWeak(Proxy);
	FCirrovaEditorController* Controller = Proxy->Controller;
	const int64 StableId = Proxy->StableId;
	switch (Proxy->SelectionKind)
	{
	case ECirrovaSelectionKind::ModuleNode:
		BuildModuleCategories(DetailBuilder, ProxyWeak, Controller, StableId);
		break;
	case ECirrovaSelectionKind::SourceNode:
		DetailBuilder.HideCategory(FName(TEXT("节点")));
		BuildSourceCategory(DetailBuilder, ProxyWeak, Controller, StableId);
		break;
	case ECirrovaSelectionKind::ModuleEdge:
		DetailBuilder.HideCategory(FName(TEXT("节点")));
		BuildEdgeCategory(DetailBuilder, ProxyWeak, Controller, StableId);
		break;
	default:
		DetailBuilder.HideCategory(FName(TEXT("节点")));
		break;
	}
}

#undef LOCTEXT_NAMESPACE
