#include "CirrovaEditorModule.h"

#include "AssetToolsModule.h"
#include "CirrovaEditorCommands.h"
#include "CirrovaInspectorDetails.h"
#include "CirrovaInspectorProxy.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleDefinitionAssetTypeActions.h"
#include "CirrovaModuleDefinitionDetails.h"
#include "CirrovaVehicleDefinitionAssetTypeActions.h"
#include "Modules/ModuleManager.h"
#include "PropertyEditorModule.h"

DEFINE_LOG_CATEGORY(LogCirrovaEditor);

FCirrovaEditorModule& FCirrovaEditorModule::Get()
{
	return FModuleManager::LoadModuleChecked<FCirrovaEditorModule>(TEXT("CirrovaEditor"));
}

void FCirrovaEditorModule::StartupModule()
{
	FCirrovaEditorCommands::Register();

	FPropertyEditorModule& PropertyEditorModule = FModuleManager::LoadModuleChecked<FPropertyEditorModule>(TEXT("PropertyEditor"));
	PropertyEditorModule.RegisterCustomClassLayout(
		UCirrovaModuleDefinition::StaticClass()->GetFName(),
		FOnGetDetailCustomizationInstance::CreateStatic(&FCirrovaModuleDefinitionDetails::MakeInstance));
	PropertyEditorModule.RegisterCustomClassLayout(
		UCirrovaInspectorProxy::StaticClass()->GetFName(),
		FOnGetDetailCustomizationInstance::CreateStatic(&FCirrovaInspectorDetails::MakeInstance));

	FAssetToolsModule* AssetToolsModule = FModuleManager::GetModulePtr<FAssetToolsModule>(TEXT("AssetTools"));
	if (!AssetToolsModule)
	{
		AssetToolsModule = &FModuleManager::LoadModuleChecked<FAssetToolsModule>(TEXT("AssetTools"));
	}
	if (AssetToolsModule)
	{
		DefinitionActions = MakeShared<FCirrovaVehicleDefinitionAssetTypeActions>();
		ModuleDefinitionActions = MakeShared<FCirrovaModuleDefinitionAssetTypeActions>();
		AssetToolsModule->Get().RegisterAssetTypeActions(DefinitionActions.ToSharedRef());
		AssetToolsModule->Get().RegisterAssetTypeActions(ModuleDefinitionActions.ToSharedRef());
	}

	UE_LOG(LogCirrovaEditor, Log, TEXT("Cirrova Editor 模块已加载（资产类型动作/编辑器命令/Cook 前校验器已注册）。"));
}

void FCirrovaEditorModule::ShutdownModule()
{
	if (FAssetToolsModule* AssetToolsModule = FModuleManager::GetModulePtr<FAssetToolsModule>(TEXT("AssetTools")))
	{
		if (DefinitionActions.IsValid())
		{
			AssetToolsModule->Get().UnregisterAssetTypeActions(DefinitionActions.ToSharedRef());
		}
		if (ModuleDefinitionActions.IsValid())
		{
			AssetToolsModule->Get().UnregisterAssetTypeActions(ModuleDefinitionActions.ToSharedRef());
		}
	}
	DefinitionActions.Reset();
	ModuleDefinitionActions.Reset();
	if (FPropertyEditorModule* PropertyEditorModule = FModuleManager::GetModulePtr<FPropertyEditorModule>(TEXT("PropertyEditor")))
	{
		PropertyEditorModule->UnregisterCustomClassLayout(UCirrovaModuleDefinition::StaticClass()->GetFName());
		PropertyEditorModule->UnregisterCustomClassLayout(UCirrovaInspectorProxy::StaticClass()->GetFName());
	}
	FCirrovaEditorCommands::Unregister();
	UE_LOG(LogCirrovaEditor, Log, TEXT("Cirrova Editor 模块已卸载。"));
}

IMPLEMENT_MODULE(FCirrovaEditorModule, CirrovaEditor)
