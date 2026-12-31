#include "CirrovaModuleDefinitionAssetTypeActions.h"

#include "CirrovaEditorModule.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleLibrary.h"
#include "Editor.h"
#include "Framework/Commands/UIAction.h"
#include "Framework/MultiBox/MultiBoxBuilder.h"
#include "Misc/PackageName.h"
#include "Textures/SlateIcon.h"
#include "UObject/Package.h"

#define LOCTEXT_NAMESPACE "CirrovaModuleDefinitionAssetTypeActions"

FText FCirrovaModuleDefinitionAssetTypeActions::GetName() const
{
	return LOCTEXT("AssetTypeName", "Cirrova 模块定义");
}

UClass* FCirrovaModuleDefinitionAssetTypeActions::GetSupportedClass() const
{
	return UCirrovaModuleDefinition::StaticClass();
}

FColor FCirrovaModuleDefinitionAssetTypeActions::GetTypeColor() const
{
	return FColor(230, 150, 60);
}

uint32 FCirrovaModuleDefinitionAssetTypeActions::GetCategories()
{
	return EAssetTypeCategories::Misc;
}

void FCirrovaModuleDefinitionAssetTypeActions::GetActions(
	const TArray<UObject*>& InObjects,
	FMenuBuilder& MenuBuilder)
{
	FString PackagePath = TEXT("/Game/Cirrova/Modules");
	for (UObject* Object : InObjects)
	{
		const UCirrovaModuleDefinition* Definition = Cast<UCirrovaModuleDefinition>(Object);
		if (!Definition)
		{
			continue;
		}
		if (const UPackage* Package = Definition->GetPackage())
		{
			const FString PackageName = Package->GetName();
			if (!PackageName.StartsWith(TEXT("/Script/"), ESearchCase::IgnoreCase)
				&& !PackageName.StartsWith(TEXT("/Engine/"), ESearchCase::IgnoreCase)
				&& !PackageName.StartsWith(TEXT("/Temp/"), ESearchCase::IgnoreCase)
				&& !PackageName.StartsWith(TEXT("/Transient"), ESearchCase::IgnoreCase))
			{
				const FString Directory = FPackageName::GetLongPackagePath(PackageName);
				if (!Directory.IsEmpty())
				{
					PackagePath = Directory;
				}
			}
		}
		break;
	}

	TArray<CirrovaEditor::FCirrovaModuleLibraryEntry> BuiltIns;
	for (const CirrovaEditor::FCirrovaModuleLibraryEntry& Entry : CirrovaEditor::BuildModuleLibraryEntries())
	{
		if (Entry.bIsBuiltIn)
		{
			BuiltIns.Add(Entry);
		}
	}
	if (BuiltIns.IsEmpty())
	{
		return;
	}

	MenuBuilder.AddSubMenu(
		LOCTEXT("CreateFromBuiltInTemplate", "从内置模板新建"),
		LOCTEXT("CreateFromBuiltInTemplateTooltip", "在同目录下用内置模块定义模板创建新的模块定义资产。"),
		FNewMenuDelegate::CreateLambda(
			[PackagePath, BuiltIns](FMenuBuilder& SubBuilder)
			{
				for (const CirrovaEditor::FCirrovaModuleLibraryEntry& Entry : BuiltIns)
				{
					const FText Label = FText::FromString(FString::Printf(
						TEXT("%s (%s)"),
						*Entry.DisplayName,
						*Entry.TypeId.ToString()));
					SubBuilder.AddMenuEntry(
						Label,
						FText::FromString(Entry.DescriptionText),
						FSlateIcon(),
						FUIAction(FExecuteAction::CreateLambda(
							[PackagePath, TypeId = Entry.TypeId]()
							{
								const FString SuggestedName =
									CirrovaEditor::SuggestUniqueModuleDefinitionAssetName(PackagePath, TypeId.ToString());
								UCirrovaModuleDefinition* NewAsset = nullptr;
								FString Error;
								if (!CirrovaEditor::CreateModuleDefinitionAsset(
									PackagePath,
									SuggestedName,
									TypeId,
									NewAsset,
									Error))
								{
									UE_LOG(LogCirrovaEditor, Warning, TEXT("从内置模板新建模块定义失败：%s"), *Error);
									return;
								}
								if (GEditor && NewAsset)
								{
									GEditor->EditObject(NewAsset);
								}
							})));
				}
			}));
}

void FCirrovaModuleDefinitionAssetTypeActions::OpenAssetEditor(
	const TArray<UObject*>& InObjects,
	TSharedPtr<IToolkitHost> EditWithinLevelEditor
)
{
	(void)EditWithinLevelEditor;
	if (!GEditor)
	{
		return;
	}
	for (UObject* Object : InObjects)
	{
		if (!Object || !Object->IsA<UCirrovaModuleDefinition>())
		{
			continue;
		}
		GEditor->EditObject(Object);
	}
}

#undef LOCTEXT_NAMESPACE
