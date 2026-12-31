#include "CirrovaInspectorDetails.h"

#include "CirrovaAuthoring.h"
#include "CirrovaInspectorProxy.h"
#include "CirrovaEditorController.h"
#include "CirrovaInputContract.h"
#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaRoleContract.h"
#include "AssetRegistry/AssetData.h"
#include "DetailCategoryBuilder.h"
#include "DetailLayoutBuilder.h"
#include "DetailWidgetRow.h"
#include "IDetailsView.h"
#include "Input/Reply.h"
#include "Math/NumericLimits.h"
#include "PropertyCustomizationHelpers.h"
#include "PropertyHandle.h"
#include "Styling/AppStyle.h"
#include "Styling/SlateColor.h"
#include "Styling/StyleColors.h"
#include "Types/SlateEnums.h"
#include "UObject/Class.h"
#include "UObject/SoftObjectPath.h"
#include "UObject/StrongObjectPtr.h"
#include "UObject/UObjectGlobals.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Input/SComboBox.h"
#include "Widgets/Input/SEditableTextBox.h"
#include "Widgets/Input/SNumericEntryBox.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"

#define LOCTEXT_NAMESPACE "CirrovaInspectorDetails"

namespace
{
	struct FCirrovaDefinitionRefDraft
	{
		FString AssetPath;
		FString ClassPath;
		TStrongObjectPtr<UClass> SelectedClass;
	};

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

	TSharedRef<SWidget> MakeWrappedText(const FString& Text, const FSlateColor& Color)
	{
		return SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
			.Text(FText::FromString(Text))
			.ColorAndOpacity(Color)
			.AutoWrapText(true);
	}

	TSharedRef<SWidget> MakeFloatEntry(
		const float Value,
		const float MinValue,
		const float MaxValue,
		TFunction<void(float)> OnCommit,
		const int32 FractionalDigits,
		const FText& Tooltip
	)
	{
		return SNew(SNumericEntryBox<float>).Font(IDetailLayoutBuilder::GetDetailFont())
			.Value_Lambda([Value]() { return TOptional<float>(Value); })
			.MinValue_Lambda([MinValue]() { return TOptional<float>(MinValue); })
			.MaxValue_Lambda([MaxValue]() { return TOptional<float>(MaxValue); })
			.MinFractionalDigits_Lambda([FractionalDigits]() { return TOptional<int32>(FractionalDigits); })
			.MaxFractionalDigits_Lambda([FractionalDigits]() { return TOptional<int32>(FractionalDigits); })
			.MinDesiredValueWidth(48.0f)
			.ToolTipText(Tooltip)
			.OnValueCommitted_Lambda([OnCommit = MoveTemp(OnCommit)](const float NewValue, const ETextCommit::Type CommitType)
			{
				if (CommitType != ETextCommit::OnCleared && OnCommit)
				{
					OnCommit(NewValue);
				}
			});
	}

	TSharedRef<SWidget> MakeIntEntry(
		const int32 Value,
		const int32 MinValue,
		const int32 MaxValue,
		TFunction<void(int32)> OnCommit,
		const FText& Tooltip
	)
	{
		return SNew(SNumericEntryBox<int32>).Font(IDetailLayoutBuilder::GetDetailFont())
			.Value_Lambda([Value]() { return TOptional<int32>(Value); })
			.MinValue_Lambda([MinValue]() { return TOptional<int32>(MinValue); })
			.MaxValue_Lambda([MaxValue]() { return TOptional<int32>(MaxValue); })
			.MinDesiredValueWidth(36.0f)
			.ToolTipText(Tooltip)
			.OnValueCommitted_Lambda([OnCommit = MoveTemp(OnCommit)](const int32 NewValue, const ETextCommit::Type CommitType)
			{
				if (CommitType != ETextCommit::OnCleared && OnCommit)
				{
					OnCommit(NewValue);
				}
			});
	}

	TSharedRef<SWidget> MakeVectorEntry(
		const FVector& Values,
		TFunction<void(int32, float)> OnAxisCommit,
		const FText& Tooltip
	)
	{
		const auto MakeAxis = [&](const int32 Axis)
		{
			const float Value = Axis == 0 ? static_cast<float>(Values.X) : (Axis == 1 ? static_cast<float>(Values.Y) : static_cast<float>(Values.Z));
			return MakeFloatEntry(
				Value,
				-1.0e7f,
				1.0e7f,
				[OnAxisCommit, Axis](const float NewValue)
				{
					if (OnAxisCommit)
					{
						OnAxisCommit(Axis, NewValue);
					}
				},
				3,
				Tooltip);
		};
		return SNew(SHorizontalBox)
			+ SHorizontalBox::Slot()
			.FillWidth(1.0f)
			.Padding(0.0f, 0.0f, 2.0f, 0.0f)
			[
				MakeAxis(0)
			]
			+ SHorizontalBox::Slot()
			.FillWidth(1.0f)
			.Padding(2.0f, 0.0f)
			[
				MakeAxis(1)
			]
			+ SHorizontalBox::Slot()
			.FillWidth(1.0f)
			.Padding(2.0f, 0.0f, 0.0f, 0.0f)
			[
				MakeAxis(2)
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
				SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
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

	template <typename KeyType>
	FString JoinFieldKeys(const TArray<KeyType>& Keys)
	{
		TArray<FString> Parts;
		Parts.Reserve(Keys.Num());
		for (const KeyType& Key : Keys)
		{
			Parts.Add(ToDisplayString(Key));
		}
		return Parts.IsEmpty() ? FString(TEXT("—")) : FString::Join(Parts, TEXT("、"));
	}

	FString DescribeParameterValue(const FCirrovaParameterValue& Value)
	{
		switch (Value.Type)
		{
		case ECirrovaParameterValueType::Bool:
			return Value.BoolValue ? FString(TEXT("true")) : FString(TEXT("false"));
		case ECirrovaParameterValueType::Int32:
			return FString::FromInt(Value.IntValue);
		case ECirrovaParameterValueType::Float:
			return FString::Printf(TEXT("%.3f"), Value.FloatValue);
		case ECirrovaParameterValueType::Enum:
			return Value.EnumValue.ToString();
		case ECirrovaParameterValueType::Vector:
			return FString::Printf(TEXT("(%.3f, %.3f, %.3f)"), Value.VectorValue.X, Value.VectorValue.Y, Value.VectorValue.Z);
		case ECirrovaParameterValueType::Curve:
			return FString::Printf(TEXT("曲线（%d 个控制点）"), Value.CurvePoints.Num());
		default:
			return FString();
		}
	}

	FString DescribeInputContractValueType(const ECirrovaInputContractValueType Type)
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

	FString DescribeInputContractDefault(const FCirrovaInputContractEntry& Entry)
	{
		switch (Entry.Type)
		{
		case ECirrovaInputContractValueType::Vector2D:
		case ECirrovaInputContractValueType::Vector3D:
			return Entry.DefaultVector.ToString();
		case ECirrovaInputContractValueType::Bool:
			return Entry.DefaultScalar != 0.0f ? FString(TEXT("true")) : FString(TEXT("false"));
		case ECirrovaInputContractValueType::Int:
			return FString::FromInt(FMath::RoundToInt(Entry.DefaultScalar));
		default:
			return FString::Printf(TEXT("%.3f"), Entry.DefaultScalar);
		}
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
		case ECirrovaPresentationSemantic::AudioScalar: return FString(TEXT("音频标量"));
		case ECirrovaPresentationSemantic::SkeletalBone: return FString(TEXT("骨骼变换"));
		case ECirrovaPresentationSemantic::CustomChannel: return FString(TEXT("自定义通道"));
		default: return FString(TEXT("未知语义"));
		}
	}

	FString JoinNameList(const TArray<FName>& Names)
	{
		TArray<FString> Parts;
		Parts.Reserve(Names.Num());
		for (const FName& Name : Names)
		{
			Parts.Add(Name.ToString());
		}
		return Parts.IsEmpty() ? FString(TEXT("—")) : FString::Join(Parts, TEXT(", "));
	}

	FString JoinNameMap(const TMap<FName, FName>& Map)
	{
		TArray<FString> Parts;
		Parts.Reserve(Map.Num());
		for (const TPair<FName, FName>& Pair : Map)
		{
			Parts.Add(FString::Printf(TEXT("%s→%s"), *Pair.Key.ToString(), *Pair.Value.ToString()));
		}
		Parts.Sort();
		return Parts.IsEmpty() ? FString(TEXT("—")) : FString::Join(Parts, TEXT(", "));
	}

	FString FormatCurvePoints(const TArray<FVector2D>& Points)
	{
		TArray<FString> Parts;
		Parts.Reserve(Points.Num());
		for (const FVector2D& Point : Points)
		{
			Parts.Add(FString::Printf(TEXT("%g,%g"), Point.X, Point.Y));
		}
		return FString::Join(Parts, TEXT(";"));
	}

	bool ParseCurvePoints(const FString& Text, TArray<FVector2D>& OutPoints)
	{
		OutPoints.Reset();
		TArray<FString> Segments;
		Text.ParseIntoArray(Segments, TEXT(";"), true);
		for (const FString& Segment : Segments)
		{
			const FString Trimmed = Segment.TrimStartAndEnd();
			if (Trimmed.IsEmpty())
			{
				continue;
			}
			TArray<FString> Pair;
			Trimmed.ParseIntoArray(Pair, TEXT(","), false);
			if (Pair.Num() != 2)
			{
				OutPoints.Reset();
				return false;
			}
			const FString XText = Pair[0].TrimStartAndEnd();
			const FString YText = Pair[1].TrimStartAndEnd();
			if (XText.IsEmpty() || YText.IsEmpty())
			{
				OutPoints.Reset();
				return false;
			}
			const float X = FCString::Atof(*XText);
			const float Y = FCString::Atof(*YText);
			if (!FMath::IsFinite(X) || !FMath::IsFinite(Y))
			{
				OutPoints.Reset();
				return false;
			}
			OutPoints.Add(FVector2D(X, Y));
		}
		if (OutPoints.Num() < 2)
		{
			OutPoints.Reset();
			return false;
		}
		for (int32 Index = 1; Index < OutPoints.Num(); ++Index)
		{
			if (!(OutPoints[Index].X > OutPoints[Index - 1].X))
			{
				OutPoints.Reset();
				return false;
			}
		}
		return true;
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
			LOCTEXT("ModuleCategory", "模块信息"),
			ECategoryPriority::Important);

		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot = Controller->GetSnapshot();
		const FCirrovaGraphModule* Module = Snapshot.ModuleGraph.Modules.FindByPredicate(
			[ModuleId](const FCirrovaGraphModule& Candidate) { return Candidate.StableId == ModuleId; });
		if (!Module)
		{
			AddNoteRow(
				ModuleCategory,
				LOCTEXT("ModuleMissingFilter", "模块不存在"),
				LOCTEXT("ModuleMissing", "选中的模块不存在。"),
				FSlateColor(FStyleColors::Warning));
			return;
		}

		const FName TypeId = Module->TypeId;
		const FCirrovaModuleNodeOverride* NodeOverride = Snapshot.ModuleNodeOverrides.FindByPredicate(
			[ModuleId](const FCirrovaModuleNodeOverride& Candidate) { return Candidate.ModuleStableId == ModuleId; });
		const FCirrovaModuleDefinitionRef CurrentRef = NodeOverride ? NodeOverride->Definition : FCirrovaModuleDefinitionRef();
		FCirrovaResolvedModuleDefinition ResolvedDefinition;
		FString DefinitionResolveError;
		const bool bDefinitionResolved = FCirrovaModuleCatalog::Get().ResolveEffectiveDefinition(
			CurrentRef, TypeId, ResolvedDefinition, &DefinitionResolveError);
		const CirrovaAuthoring::FCirrovaModuleTypeInfo* TypeInfo = nullptr;
		TOptional<CirrovaAuthoring::FCirrovaModuleTypeInfo> ResolvedTypeInfo;
		if (bDefinitionResolved)
		{
			ResolvedTypeInfo.Emplace(CirrovaAuthoring::BuildModuleTypeInfo(ResolvedDefinition));
			TypeInfo = &ResolvedTypeInfo.GetValue();
		}
		else
		{
			TypeInfo = Controller->FindModuleType(TypeId);
		}
		const TMap<FName, FCirrovaParameterValue> Parameters = Module->Parameters;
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

		FString DisplayNameText;
		if (bDefinitionResolved && !ResolvedDefinition.DisplayName.IsEmpty())
		{
			DisplayNameText = ResolvedDefinition.DisplayName.ToString();
		}
		else if (TypeInfo)
		{
			DisplayNameText = ToDisplayString(TypeInfo->DisplayName);
		}
		if (DisplayNameText.IsEmpty())
		{
			DisplayNameText = TypeId.IsNone() ? FString(TEXT("（未指定模块类型）")) : TypeId.ToString();
		}
		FString ModuleDescriptionText;
		if (bDefinitionResolved && !ResolvedDefinition.Description.IsEmpty())
		{
			ModuleDescriptionText = ResolvedDefinition.Description.ToString();
		}
		else if (TypeInfo)
		{
			ModuleDescriptionText = ToDisplayString(TypeInfo->Description);
		}

		ModuleCategory.AddCustomRow(LOCTEXT("ModuleHeaderFilter", "模块信息"))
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
					.Text(FText::FromString(TypeId.IsNone() ? FString(TEXT("（未指定 TypeId）")) : TypeId.ToString()))
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
				]
				+ SVerticalBox::Slot()
				.AutoHeight()
				.Padding(0.0f, 4.0f, 0.0f, 0.0f)
				[
					SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
					.Text(FText::FromString(ModuleDescriptionText))
					.ColorAndOpacity(FSlateColor::UseSubduedForeground())
					.AutoWrapText(true)
					.Visibility(ModuleDescriptionText.IsEmpty() ? EVisibility::Collapsed : EVisibility::Visible)
				]
			];

		{
			IDetailCategoryBuilder& TransformCategory = DetailBuilder.EditCategory(
				FName(TEXT("CirrovaInspector.Transform")),
				LOCTEXT("TransformCategory", "安装变换"));
			const TSharedRef<IPropertyHandle> TransformHandle = DetailBuilder.GetProperty(
				GET_MEMBER_NAME_CHECKED(UCirrovaInspectorProxy, LocalTransform),
				UCirrovaInspectorProxy::StaticClass());
			if (TransformHandle->IsValidHandle())
			{
				TransformCategory.AddProperty(TransformHandle).DisplayName(LOCTEXT("LocalTransformLabel", "本地变换"));
			}
		}

		{
			IDetailCategoryBuilder& RoleCategory = DetailBuilder.EditCategory(
				FName(TEXT("CirrovaInspector.Roles")),
				LOCTEXT("RolesCategory", "角色"));
			if (!bDefinitionResolved || ResolvedDefinition.RoleSlots.IsEmpty())
			{
				AddNoteRow(
					RoleCategory,
					LOCTEXT("RolesEmptyFilter", "无角色"),
					LOCTEXT("RolesEmpty", "（该模块未声明角色）"),
					FSlateColor::UseSubduedForeground());
			}
			else
			{
				for (const FCirrovaModuleRoleSlotDefinition& Slot : ResolvedDefinition.RoleSlots)
				{
					const FString DefaultRoleName = FString::Printf(TEXT("%s.%lld"), *Slot.SlotName.ToString(), ModuleId);
					const FCirrovaModuleRoleBinding* Binding = Module->RoleBindings.FindByPredicate(
						[&Slot](const FCirrovaModuleRoleBinding& Candidate) { return Candidate.SlotName == Slot.SlotName; });
					const FString CurrentRoleName = (Binding && !Binding->RoleName.IsNone())
						? Binding->RoleName.ToString()
						: DefaultRoleName;
					const FString SlotNameText = Slot.SlotName.IsNone() ? FString(TEXT("（未命名槽）")) : Slot.SlotName.ToString();
					const FString SlotDisplay = ToDisplayString(Slot.DisplayName);
					const FString RoleTypeText = DescribeRoleType(Slot.RoleType);
					const FString Label = (!SlotDisplay.IsEmpty() && SlotDisplay != SlotNameText)
						? FString::Printf(TEXT("%s（%s · %s）"), *SlotDisplay, *SlotNameText, *RoleTypeText)
						: FString::Printf(TEXT("%s（%s）"), *SlotNameText, *RoleTypeText);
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
			IDetailCategoryBuilder& ParameterCategory = DetailBuilder.EditCategory(
				FName(TEXT("CirrovaInspector.Parameters")),
				LOCTEXT("ParametersCategory", "参数"));

			if (!TypeInfo)
			{
				if (bDefinitionResolved)
				{
					AddNoteRow(
						ParameterCategory,
						LOCTEXT("ParametersMetaMissingFilter", "参数元数据"),
						FText::FromString(FString::Printf(
							TEXT("未找到模块类型 %s 的参数元数据。"),
							*TypeId.ToString())),
						FSlateColor::UseSubduedForeground());
				}
				else
				{
					AddNoteRow(
						ParameterCategory,
						LOCTEXT("ParametersDefinitionMissingFilter", "模块定义缺失"),
						FText::FromString(
							DefinitionResolveError.IsEmpty()
								? FString(TEXT("未找到该模块类型的定义。"))
								: FString::Printf(TEXT("未能解析模块定义：%s"), *DefinitionResolveError)),
						FSlateColor(FStyleColors::Warning));
				}
			}
			else if (TypeInfo->Parameters.IsEmpty())
			{
				AddNoteRow(
					ParameterCategory,
					LOCTEXT("ParametersEmptyFilter", "无参数"),
					LOCTEXT("ParametersEmpty", "（无参数）"),
					FSlateColor::UseSubduedForeground());
			}
			else
			{
				TArray<FString> CategoryOrder;
				TMap<FString, TArray<const CirrovaAuthoring::FCirrovaParameterTypeInfo*>> Grouped;
				for (const CirrovaAuthoring::FCirrovaParameterTypeInfo& Parameter : TypeInfo->Parameters)
				{
					const FString Category = Parameter.Category.IsEmpty() ? FString(TEXT("参数")) : Parameter.Category;
					if (!Grouped.Contains(Category))
					{
						CategoryOrder.Add(Category);
					}
					Grouped.FindOrAdd(Category).Add(&Parameter);
				}

				for (const FString& Category : CategoryOrder)
				{
					AddSectionHeader(ParameterCategory, FText::FromString(Category));
					for (const CirrovaAuthoring::FCirrovaParameterTypeInfo* ParameterPtr : Grouped[Category])
					{
						const CirrovaAuthoring::FCirrovaParameterTypeInfo& Parameter = *ParameterPtr;
						const FCirrovaParameterValue* OverrideValue = Parameters.Find(Parameter.Name);
						const FCirrovaParameterValue CurrentValue = OverrideValue ? *OverrideValue : Parameter.DefaultTypedValue;
						const FName ParameterName = Parameter.Name;
						const ECirrovaParameterValueType ValueType = Parameter.ValueType;
						const FString UnitSuffix = Parameter.Unit.IsEmpty() ? FString() : FString::Printf(TEXT(" (%s)"), *Parameter.Unit);
						const FString DisplayName = Parameter.DisplayName.IsEmpty() ? ParameterName.ToString() : Parameter.DisplayName.ToString();
						const FString Label = FString::Printf(TEXT("%s%s%s"), *DisplayName, *UnitSuffix, OverrideValue ? TEXT(" *") : TEXT(""));
						const FString DescriptionText = ToDisplayString(Parameter.Description);
						FString TooltipText = FString::Printf(TEXT("%s\n默认：%s\n范围：%s"),
							*DescriptionText,
							*DescribeParameterValue(Parameter.DefaultTypedValue),
							*Parameter.RangeText());
						if (!Parameter.EnumOptions.IsEmpty())
						{
							TArray<FString> OptionTexts;
							for (const FName& Option : Parameter.EnumOptions)
							{
								OptionTexts.Add(Option.ToString());
							}
							TooltipText += FString::Printf(TEXT("\n可选：%s"), *FString::Join(OptionTexts, TEXT("、")));
						}
						if (ValueType == ECirrovaParameterValueType::Curve)
						{
							TooltipText += TEXT("\n格式：x1,y1;x2,y2;...（至少 2 点，X 严格递增）");
						}
						const FText Tooltip = FText::FromString(TooltipText);

						TSharedRef<SWidget> Editor = MakeWrappedText(DescribeParameterValue(CurrentValue), FSlateColor::UseSubduedForeground());
						if (!Parameter.bReadOnly)
						{
							switch (ValueType)
							{
							case ECirrovaParameterValueType::Float:
							{
								const float CurrentFloat = CurrentValue.GetNumeric(Parameter.DefaultTypedValue.GetNumeric(0.0f));
								float MinValue = Parameter.MinTypedValue.GetNumeric(CurrentFloat);
								float MaxValue = Parameter.MaxTypedValue.GetNumeric(CurrentFloat);
								if (!FMath::IsFinite(MinValue) || !FMath::IsFinite(MaxValue) || MinValue > MaxValue)
								{
									MinValue = -1.0e7f;
									MaxValue = 1.0e7f;
								}
								Editor = MakeFloatEntry(CurrentFloat, MinValue, MaxValue, [ProxyWeak, ModuleId, ParameterName, RefreshDetailsOnFailure](const float NewValue)
								{
									if (FCirrovaEditorController* EditController = GetController(ProxyWeak))
									{
										RefreshDetailsOnFailure(
											EditController->SetModuleTypedParameter(ModuleId, ParameterName, FCirrovaParameterValue::MakeFloat(NewValue)));
									}
								}, 3, Tooltip);
								break;
							}
							case ECirrovaParameterValueType::Int32:
							{
								const int32 CurrentInt = CurrentValue.Type == ECirrovaParameterValueType::Int32
									? CurrentValue.IntValue
									: FMath::RoundToInt(CurrentValue.GetNumeric(0.0f));
								const int32 RawMin = FMath::RoundToInt(Parameter.MinTypedValue.GetNumeric(static_cast<float>(CurrentInt)));
								const int32 RawMax = FMath::RoundToInt(Parameter.MaxTypedValue.GetNumeric(static_cast<float>(CurrentInt)));
								const int32 MinValue = RawMin <= RawMax ? RawMin : TNumericLimits<int32>::Lowest();
								const int32 MaxValue = RawMin <= RawMax ? RawMax : TNumericLimits<int32>::Max();
								Editor = MakeIntEntry(CurrentInt, MinValue, MaxValue, [ProxyWeak, ModuleId, ParameterName, RefreshDetailsOnFailure](const int32 NewValue)
								{
									if (FCirrovaEditorController* EditController = GetController(ProxyWeak))
									{
										RefreshDetailsOnFailure(
											EditController->SetModuleTypedParameter(ModuleId, ParameterName, FCirrovaParameterValue::MakeInt(NewValue)));
									}
								}, Tooltip);
								break;
							}
							case ECirrovaParameterValueType::Bool:
								Editor = SNew(SCheckBox)
									.IsChecked(CurrentValue.BoolValue ? ECheckBoxState::Checked : ECheckBoxState::Unchecked)
									.ToolTipText(Tooltip)
									.OnCheckStateChanged_Lambda([ProxyWeak, ModuleId, ParameterName, RefreshDetailsOnFailure](const ECheckBoxState NewState)
									{
										if (FCirrovaEditorController* EditController = GetController(ProxyWeak))
										{
											RefreshDetailsOnFailure(EditController->SetModuleTypedParameter(
												ModuleId,
												ParameterName,
												FCirrovaParameterValue::MakeBool(NewState == ECheckBoxState::Checked)));
										}
									})
									[
										SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont()).Text(FText::FromString(CurrentValue.BoolValue ? FString(TEXT("true")) : FString(TEXT("false"))))
									];
								break;
							case ECirrovaParameterValueType::Enum:
							{
								if (!Parameter.EnumOptions.IsEmpty())
								{
									TSharedPtr<TArray<TSharedPtr<FString>>> EnumOptionList = MakeShared<TArray<TSharedPtr<FString>>>();
									EnumOptionList->Reserve(Parameter.EnumOptions.Num());
									TSharedPtr<FString> InitialOption;
									for (const FName& Option : Parameter.EnumOptions)
									{
										TSharedPtr<FString> OptionText = MakeShared<FString>(Option.ToString());
										EnumOptionList->Add(OptionText);
										if (Option == CurrentValue.EnumValue)
										{
											InitialOption = OptionText;
										}
									}
									if (!InitialOption.IsValid())
									{
										InitialOption = (*EnumOptionList)[0];
									}
									TSharedPtr<FString> CurrentOptionText = MakeShared<FString>(*InitialOption);
									Editor = SNew(SComboBox<TSharedPtr<FString>>)
										.OptionsSource(EnumOptionList.Get())
										.InitiallySelectedItem(InitialOption)
										.ToolTipText(Tooltip)
										.OnGenerateWidget_Lambda([](TSharedPtr<FString> Option)
										{
											return SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont()).Text(FText::FromString(Option.IsValid() ? *Option : FString()));
										})
										.OnSelectionChanged_Lambda([ProxyWeak, ModuleId, ParameterName, CurrentValue, EnumOptionList, CurrentOptionText, RefreshDetailsOnFailure](TSharedPtr<FString> NewValue, const ESelectInfo::Type SelectInfo)
										{
											if (SelectInfo == ESelectInfo::Direct || !NewValue.IsValid())
											{
												return;
											}
											if (EnumOptionList.IsValid() && !EnumOptionList->Contains(NewValue))
											{
												return;
											}
											const FName NewEnumValue(**NewValue);
											if (CurrentValue.Type == ECirrovaParameterValueType::Enum && CurrentValue.EnumValue == NewEnumValue)
											{
												return;
											}
											FCirrovaEditorController* EditController = GetController(ProxyWeak);
											const bool bApplied = EditController && EditController->SetModuleTypedParameter(
												ModuleId, ParameterName, FCirrovaParameterValue::MakeEnum(NewEnumValue));
											if (bApplied)
											{
												*CurrentOptionText = *NewValue;
											}
											else
											{
												RefreshDetailsOnFailure(false);
											}
										})
										[
											SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont()).Text_Lambda([CurrentOptionText]()
											{
												return FText::FromString(*CurrentOptionText);
											})
										];
								}
								else
								{
									Editor = SNew(SEditableTextBox).Font(IDetailLayoutBuilder::GetDetailFont())
										.Text(FText::FromString(CurrentValue.EnumValue.ToString()))
										.ToolTipText(Tooltip)
										.OnTextCommitted_Lambda([ProxyWeak, ModuleId, ParameterName, RefreshDetailsOnFailure](const FText& NewText, const ETextCommit::Type CommitType)
										{
											if (CommitType != ETextCommit::OnEnter && CommitType != ETextCommit::OnUserMovedFocus)
											{
												return;
											}
											if (FCirrovaEditorController* EditController = GetController(ProxyWeak))
											{
												RefreshDetailsOnFailure(EditController->SetModuleTypedParameter(
													ModuleId,
													ParameterName,
													FCirrovaParameterValue::MakeEnum(FName(*NewText.ToString().TrimStartAndEnd()))));
											}
										});
								}
								break;
							}
							case ECirrovaParameterValueType::Vector:
								Editor = MakeVectorEntry(CurrentValue.VectorValue, [ProxyWeak, ModuleId, ParameterName, RefreshDetailsOnFailure, VectorValue = CurrentValue.VectorValue](const int32 Axis, const float NewValue)
								{
									FVector NewVector = VectorValue;
									if (Axis == 0) { NewVector.X = NewValue; }
									else if (Axis == 1) { NewVector.Y = NewValue; }
									else { NewVector.Z = NewValue; }
									if (FCirrovaEditorController* EditController = GetController(ProxyWeak))
									{
										RefreshDetailsOnFailure(EditController->SetModuleTypedParameter(ModuleId, ParameterName, FCirrovaParameterValue::MakeVector(NewVector)));
									}
								}, Tooltip);
								break;
							case ECirrovaParameterValueType::Curve:
							{
								const TArray<FVector2D> CurrentPoints = CurrentValue.Type == ECirrovaParameterValueType::Curve
									? CurrentValue.CurvePoints
									: TArray<FVector2D>();
								const TWeakPtr<IDetailsView> CurveDetailsViewWeak = DetailBuilder.GetDetailsViewSharedPtr();
								Editor = SNew(SEditableTextBox).Font(IDetailLayoutBuilder::GetDetailFont())
									.Text(FText::FromString(FormatCurvePoints(CurrentPoints)))
									.HintText(FText::FromString(TEXT("x1,y1;x2,y2;...")))
									.ToolTipText(Tooltip)
									.OnTextCommitted_Lambda([ProxyWeak, ModuleId, ParameterName, CurveDetailsViewWeak, RefreshDetailsOnFailure](const FText& NewText, const ETextCommit::Type CommitType)
									{
										if (CommitType != ETextCommit::OnEnter && CommitType != ETextCommit::OnUserMovedFocus)
										{
											return;
										}
										TArray<FVector2D> Points;
										if (!ParseCurvePoints(NewText.ToString(), Points))
										{
											if (const TSharedPtr<IDetailsView> View = CurveDetailsViewWeak.Pin())
											{
												View->RequestForceRefresh();
											}
											return;
										}
										if (FCirrovaEditorController* EditController = GetController(ProxyWeak))
										{
											RefreshDetailsOnFailure(
												EditController->SetModuleTypedParameter(ModuleId, ParameterName, FCirrovaParameterValue::MakeCurve(Points)));
										}
									});
								break;
							}
							default:
								break;
							}
						}

						ParameterCategory.AddCustomRow(FText::FromString(Label))
							.NameContent()
							[
								SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
								.Text(FText::FromString(Label))
								.ColorAndOpacity(FSlateColor::UseSubduedForeground())
								.AutoWrapText(true)
								.ToolTipText(Tooltip)
							]
							.ValueContent()
							[
								SNew(SHorizontalBox)
								+ SHorizontalBox::Slot()
								.FillWidth(1.0f)
								.VAlign(VAlign_Center)
								[
									Editor
								]
								+ SHorizontalBox::Slot()
								.AutoWidth()
								.VAlign(VAlign_Center)
								.Padding(4.0f, 0.0f, 0.0f, 0.0f)
								[
									MakeButton(
										LOCTEXT("ResetParameterButton", "重置"),
										[ProxyWeak, ModuleId, ParameterName, RefreshDetailsOnFailure]()
										{
											if (FCirrovaEditorController* EditController = GetController(ProxyWeak))
											{
												RefreshDetailsOnFailure(EditController->ResetModuleParameter(ModuleId, ParameterName));
											}
										},
										OverrideValue != nullptr,
										OverrideValue ? EVisibility::Visible : EVisibility::Collapsed)
								]
							];
					}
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
				FText::FromString(TypeId.IsNone() ? FString(TEXT("—")) : TypeId.ToString()),
				FSlateColor(FStyleColors::Foreground));
			AddInspectorInfoRow(
				AdvancedCategory,
				LOCTEXT("AdvancedNodeIdLabel", "节点 ID"),
				FText::FromString(FString::Printf(TEXT("%lld"), ModuleId)),
				FSlateColor(FStyleColors::Foreground));
			if (TypeInfo != nullptr)
			{
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedDisplayNameLabel", "显示名"),
					FText::FromString(ToDisplayString(TypeInfo->DisplayName).IsEmpty() ? TypeId.ToString() : ToDisplayString(TypeInfo->DisplayName)),
					FSlateColor(FStyleColors::Foreground));
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedCategoryLabel", "分类"),
					FText::FromString(ToDisplayString(TypeInfo->Category).IsEmpty() ? FString(TEXT("—")) : ToDisplayString(TypeInfo->Category)),
					FSlateColor(FStyleColors::Foreground));
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedExecutorLabel", "执行器"),
					FText::FromString(TypeInfo->ExecutorId.IsNone() ? FString(TEXT("—")) : TypeInfo->ExecutorId.ToString()),
					FSlateColor(FStyleColors::Foreground));
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedPhysicsExecutorLabel", "物理执行器"),
					TypeInfo->bHasPhysicsExecutor ? LOCTEXT("Yes", "是") : LOCTEXT("No", "否"),
					FSlateColor(FStyleColors::Foreground));
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedBuiltInLabel", "内置定义"),
					TypeInfo->bIsBuiltIn ? LOCTEXT("Yes", "是") : LOCTEXT("No", "否"),
					FSlateColor(FStyleColors::Foreground));
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedSourceLabel", "来源"),
					FText::FromString(TypeInfo->SourcePath.IsEmpty() ? FString(TEXT("—")) : TypeInfo->SourcePath),
					FSlateColor(FStyleColors::Foreground));
				const FString DescriptionText = ToDisplayString(TypeInfo->Description);
				if (!DescriptionText.IsEmpty())
				{
					AddInspectorInfoRow(
						AdvancedCategory,
						LOCTEXT("AdvancedDescriptionLabel", "描述"),
						FText::FromString(DescriptionText),
						FSlateColor(FStyleColors::Foreground));
				}
			}
			else if (bDefinitionResolved)
			{
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedBuiltInLabel", "内置定义"),
					ResolvedDefinition.bIsBuiltIn ? LOCTEXT("Yes", "是") : LOCTEXT("No", "否"),
					FSlateColor(FStyleColors::Foreground));
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedSourceLabel", "来源"),
					FText::FromString(ResolvedDefinition.SourcePath.IsEmpty() ? FString(TEXT("—")) : ResolvedDefinition.SourcePath),
					FSlateColor(FStyleColors::Foreground));
			}
			else
			{
				AddNoteRow(
					AdvancedCategory,
					LOCTEXT("AdvancedResolveFailedFilter", "模块定义解析失败"),
					FText::FromString(
						DefinitionResolveError.IsEmpty()
							? FString(TEXT("未找到该模块类型的定义。"))
							: FString::Printf(TEXT("未能解析模块定义：%s"), *DefinitionResolveError)),
					FSlateColor(FStyleColors::Warning));
			}

			{
				const bool bHasDefinitionRef = !CurrentRef.AssetPath.IsNull() || !CurrentRef.ClassPath.IsNull();
				TSharedPtr<FCirrovaDefinitionRefDraft> Draft = MakeShared<FCirrovaDefinitionRefDraft>();
				Draft->AssetPath = CurrentRef.AssetPath.IsNull() ? FString() : CurrentRef.AssetPath.ToString();
				Draft->ClassPath = CurrentRef.ClassPath.IsNull() ? FString() : CurrentRef.ClassPath.ToString();
				if (!Draft->ClassPath.IsEmpty())
				{
					UClass* LoadedClass = LoadClass<UCirrovaModuleDefinition>(nullptr, *Draft->ClassPath);
					Draft->SelectedClass.Reset(LoadedClass);
				}

				AdvancedCategory.AddCustomRow(LOCTEXT("DefinitionAssetFilter", "定义引用（资产）"))
					.NameContent()
					[
						SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
						.Text(LOCTEXT("DefinitionAssetLabel", "定义引用（资产）"))
						.ColorAndOpacity(FSlateColor::UseSubduedForeground())
						.AutoWrapText(true)
					]
					.ValueContent()
					[
						SNew(SObjectPropertyEntryBox)
						.AllowedClass(UCirrovaModuleDefinition::StaticClass())
						.AllowClear(true)
						.DisplayUseSelected(true)
						.DisplayBrowse(true)
						.ToolTipText(LOCTEXT("DefinitionAssetTooltip", "模块定义资产；留空表示不指定。"))
						.ObjectPath_Lambda([Draft]() { return Draft->AssetPath; })
						.OnObjectChanged_Lambda([Draft](const FAssetData& AssetData)
						{
							Draft->AssetPath = AssetData.IsValid() ? AssetData.GetSoftObjectPath().ToString() : FString();
						})
					];
				AdvancedCategory.AddCustomRow(LOCTEXT("DefinitionClassFilter", "定义引用（类）"))
					.NameContent()
					[
						SNew(STextBlock).Font(IDetailLayoutBuilder::GetDetailFont())
						.Text(LOCTEXT("DefinitionClassLabel", "定义引用（类）"))
						.ColorAndOpacity(FSlateColor::UseSubduedForeground())
						.AutoWrapText(true)
					]
					.ValueContent()
					[
						SNew(SClassPropertyEntryBox)
						.MetaClass(UCirrovaModuleDefinition::StaticClass())
						.AllowNone(true)
						.AllowAbstract(true)
						.ToolTipText(LOCTEXT("DefinitionClassTooltip", "模块定义类；留空表示不指定。"))
						.SelectedClass_Lambda([Draft]() -> const UClass*
						{
							return Draft->SelectedClass.Get();
						})
						.OnSetClass_Lambda([Draft](const UClass* NewClass)
						{
							Draft->SelectedClass.Reset(const_cast<UClass*>(NewClass));
							Draft->ClassPath = NewClass ? FSoftClassPath(NewClass).ToString() : FString();
						})
					];
				AdvancedCategory.AddCustomRow(LOCTEXT("DefinitionRefActionsFilter", "定义引用操作"))
					.WholeRowContent()
					[
						SNew(SHorizontalBox)
						+ SHorizontalBox::Slot()
						.AutoWidth()
						.Padding(0.0f, 0.0f, 4.0f, 0.0f)
						[
							MakeButton(LOCTEXT("ApplyDefinitionRefButton", "应用定义引用"), [ProxyWeak, ModuleId, Draft, RefreshDetailsOnFailure]()
							{
								FCirrovaEditorController* EditController = GetController(ProxyWeak);
								if (!EditController)
								{
									return;
								}
								FCirrovaModuleDefinitionRef Ref;
								const FString AssetText = Draft->AssetPath.TrimStartAndEnd();
								if (!AssetText.IsEmpty())
								{
									Ref.AssetPath = FSoftObjectPath(AssetText);
								}
								const FString ClassText = Draft->ClassPath.TrimStartAndEnd();
								if (!ClassText.IsEmpty())
								{
									Ref.ClassPath = FSoftClassPath(ClassText);
								}
								if (!EditController->SetModuleDefinitionRef(ModuleId, Ref))
								{
									RefreshDetailsOnFailure(false);
								}
							})
						]
						+ SHorizontalBox::Slot()
						.AutoWidth()
						[
							MakeButton(LOCTEXT("ClearDefinitionRefButton", "清除定义引用"), [ProxyWeak, ModuleId, Draft, RefreshDetailsOnFailure]()
							{
								FCirrovaEditorController* EditController = GetController(ProxyWeak);
								if (!EditController)
								{
									return;
								}
								Draft->AssetPath.Reset();
								Draft->ClassPath.Reset();
								Draft->SelectedClass.Reset();
								if (!EditController->SetModuleDefinitionRef(ModuleId, FCirrovaModuleDefinitionRef()))
								{
									RefreshDetailsOnFailure(false);
								}
							}, bHasDefinitionRef)
						]
					];
			}

			if (bDefinitionResolved)
			{
				const FCirrovaModuleTopologyBinding& Binding = ResolvedDefinition.TopologyBinding;
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("TopologyNodeLabel", "拓扑节点"),
					Binding.bCreatesTopologyNode ? LOCTEXT("Yes", "是") : LOCTEXT("No", "否"),
					FSlateColor(FStyleColors::Foreground));
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("TopologyNodeKindLabel", "节点种类"),
					FText::FromString(Binding.NodeKind.IsNone() ? FString(TEXT("—")) : Binding.NodeKind.ToString()),
					FSlateColor(FStyleColors::Foreground));
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("TopologyNodePrefixLabel", "节点前缀"),
					FText::FromString(Binding.NodeIdPrefix.IsNone() ? FString(TEXT("—")) : Binding.NodeIdPrefix.ToString()),
					FSlateColor(FStyleColors::Foreground));
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("TopologySpatialSubgraphLabel", "生成空间子图"),
					Binding.bCreatesSpatialSubgraph ? LOCTEXT("Yes", "是") : LOCTEXT("No", "否"),
					FSlateColor(FStyleColors::Foreground));
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("TopologyPortMapLabel", "端口映射"),
					FText::FromString(JoinNameMap(Binding.PortToNodePort)),
					FSlateColor(FStyleColors::Foreground));
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("TopologyParameterMapLabel", "参数映射"),
					FText::FromString(JoinNameMap(Binding.ParameterToNodeField)),
					FSlateColor(FStyleColors::Foreground));
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("TopologyProviderRolesLabel", "提供者角色"),
					FText::FromString(JoinNameList(Binding.ProviderRoles)),
					FSlateColor(FStyleColors::Foreground));
			}

			if (TypeInfo)
			{
				FString PortText;
				for (const CirrovaAuthoring::FCirrovaPortTypeInfo& Port : TypeInfo->Ports)
				{
					PortText += Port.Describe() + TEXT("\n");
				}
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedPortsLabel", "端口"),
					FText::FromString(PortText.IsEmpty() ? FString(TEXT("（无端口）")) : PortText),
					FSlateColor(FStyleColors::Foreground));

				FString ModeText;
				for (const CirrovaAuthoring::FCirrovaModeTypeInfo& Mode : TypeInfo->Modes)
				{
					const bool bResolved = Controller->GetValidation().ResolvedModes.ContainsByPredicate(
						[ModuleId, &Mode](const CirrovaAuthoring::FCirrovaResolvedModuleMode& Resolved)
						{
							return Resolved.StableId == ModuleId && Resolved.ModeId == Mode.ModeId;
						});
					ModeText += FString::Printf(TEXT("%s%s\n"), bResolved ? TEXT("[已解析] ") : TEXT("[未解析] "), *Mode.Describe());
				}
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedModesLabel", "模式"),
					FText::FromString(ModeText.IsEmpty() ? FString(TEXT("（无模式声明）")) : ModeText),
					FSlateColor(FStyleColors::Foreground));

				FString OutputText;
				for (const CirrovaAuthoring::FCirrovaOutputTypeInfo& Output : TypeInfo->Outputs)
				{
					OutputText += Output.Describe() + TEXT("\n");
				}
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedOutputsLabel", "输出"),
					FText::FromString(OutputText.IsEmpty() ? FString(TEXT("（无输出）")) : OutputText),
					FSlateColor(FStyleColors::Foreground));
			}

			if (bDefinitionResolved)
			{
				FString BehaviorText;
				if (ResolvedDefinition.Behaviors.IsEmpty())
				{
					BehaviorText = TEXT("（无）");
				}
				else
				{
					for (const FCirrovaResolvedBehaviorDefault& Behavior : ResolvedDefinition.Behaviors)
					{
						BehaviorText += FString::Printf(TEXT("%s · 类 %s · 顺序 %d%s%s\n"),
							*Behavior.BehaviorId.ToString(),
							Behavior.BehaviorClass.IsNull() ? TEXT("—") : *Behavior.BehaviorClass.ToString(),
							Behavior.Order,
							Behavior.bEnabledByDefault ? TEXT("") : TEXT(" · 默认禁用"),
							Behavior.bRequiresPhysicsModule ? TEXT("") : TEXT(" · 无需物理模块"));
					}
				}
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedBehaviorsLabel", "默认行为"),
					FText::FromString(BehaviorText),
					FSlateColor(FStyleColors::Foreground));

				FString RuleText;
				if (ResolvedDefinition.PresentationRules.IsEmpty())
				{
					RuleText = TEXT("（无）");
				}
				else
				{
					for (const FCirrovaPresentationRule& Rule : ResolvedDefinition.PresentationRules)
					{
						RuleText += FString::Printf(TEXT("%s：%s[%s] → %s · %s（缩放 %.2f，偏移 %.2f）\n"),
							*Rule.RuleId.ToString(),
							*DescribePresentationSourceKind(Rule.SourceKind),
							*Rule.SourceKey.ToString(),
							*DescribePresentationSemantic(Rule.Semantic),
							*Rule.TargetSlot.ToString(),
							Rule.Scale,
							Rule.Offset);
					}
				}
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedPresentationRulesLabel", "默认表现规则"),
					FText::FromString(RuleText),
					FSlateColor(FStyleColors::Foreground));
			}

			if (NodeOverride)
			{
				AddInspectorInfoRow(
					AdvancedCategory,
					LOCTEXT("AdvancedNodeOverrideLabel", "节点覆盖"),
					FText::FromString(FString::Printf(
						TEXT("行为 %d 条 · 表现规则 %d 条"),
						NodeOverride->BehaviorOverrides.Num(),
						NodeOverride->PresentationOverrides.Num())),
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
		const FCirrovaGraphSource* Source = Snapshot.ModuleGraph.Sources.FindByPredicate(
			[SourceId](const FCirrovaGraphSource& Candidate) { return Candidate.StableId == SourceId; });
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
				FText::FromString(DescribeInputContractValueType(ContractEntry->Type)),
				FSlateColor(FStyleColors::Foreground));
			if (ContractEntry->Type != ECirrovaInputContractValueType::Bool)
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
				FText::FromString(DescribeInputContractDefault(*ContractEntry)),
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

		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot = Controller->GetSnapshot();
		const FCirrovaGraphEdge* Edge = Snapshot.ModuleGraph.Edges.FindByPredicate(
			[EdgeId](const FCirrovaGraphEdge& Candidate) { return Candidate.StableId == EdgeId; });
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

	DetailBuilder.HideCategory(FName(TEXT("__CirrovaHidden")));

	const TWeakObjectPtr<UCirrovaInspectorProxy> ProxyWeak(Proxy);
	FCirrovaEditorController* Controller = Proxy->Controller;
	const int64 StableId = Proxy->StableId;
	switch (Proxy->SelectionKind)
	{
	case ECirrovaSelectionKind::ModuleNode:
		BuildModuleCategories(DetailBuilder, ProxyWeak, Controller, StableId);
		break;
	case ECirrovaSelectionKind::SourceNode:
		BuildSourceCategory(DetailBuilder, ProxyWeak, Controller, StableId);
		break;
	case ECirrovaSelectionKind::ModuleEdge:
		BuildEdgeCategory(DetailBuilder, ProxyWeak, Controller, StableId);
		break;
	default:
		break;
	}
}

#undef LOCTEXT_NAMESPACE
