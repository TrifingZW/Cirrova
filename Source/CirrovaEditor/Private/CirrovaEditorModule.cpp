#include "CirrovaEditorModule.h"

#include "AssetToolsModule.h"
#include "CirrovaEditorCommands.h"
#include "CirrovaVehicleDefinitionAssetTypeActions.h"
#include "Framework/Application/SlateApplication.h"
#include "Modules/ModuleManager.h"
#include "SCirrovaAuthoringPanel.h"
#include "Widgets/Docking/SDockTab.h"

#define LOCTEXT_NAMESPACE "CirrovaEditorModule"

DEFINE_LOG_CATEGORY(LogCirrovaEditor);

TSharedPtr<SCirrovaAuthoringPanel> FCirrovaEditorModule::ActivePanel;
TWeakObjectPtr<UCirrovaVehicleDefinition> FCirrovaEditorModule::PendingDefinition;

namespace
{
	const FName CirrovaAuthoringTabId(TEXT("CirrovaAuthoringPanel"));
}

FCirrovaEditorModule& FCirrovaEditorModule::Get()
{
	return FModuleManager::LoadModuleChecked<FCirrovaEditorModule>(TEXT("CirrovaEditor"));
}

void FCirrovaEditorModule::StartupModule()
{
	FCirrovaEditorCommands::Register();

	if (FAssetToolsModule* AssetToolsModule = FModuleManager::GetModulePtr<FAssetToolsModule>(TEXT("AssetTools")))
	{
		DefinitionActions = MakeShared<FCirrovaVehicleDefinitionAssetTypeActions>();
		AssetToolsModule->Get().RegisterAssetTypeActions(DefinitionActions.ToSharedRef());
	}
	else if (FAssetToolsModule* LoadedAssetTools = &FModuleManager::LoadModuleChecked<FAssetToolsModule>(TEXT("AssetTools")))
	{
		DefinitionActions = MakeShared<FCirrovaVehicleDefinitionAssetTypeActions>();
		LoadedAssetTools->Get().RegisterAssetTypeActions(DefinitionActions.ToSharedRef());
	}

	if (FSlateApplication::IsInitialized())
	{
		FGlobalTabmanager::Get()->RegisterNomadTabSpawner(
			CirrovaAuthoringTabId,
			FOnSpawnTab::CreateRaw(this, &FCirrovaEditorModule::HandleSpawnAuthoringTab))
			.SetDisplayName(LOCTEXT("AuthoringTabName", "Cirrova 载具编写"))
			.SetTooltipText(LOCTEXT("AuthoringTabTooltip", "Cirrova 模块库、图编辑、检查文本与旧车导入预览"));
		bTabRegistered = true;
	}
	UE_LOG(LogCirrovaEditor, Log, TEXT("Cirrova Editor 模块已加载（资产工厂/类型动作/编写面板/Cook 前校验器已注册）。"));
}

void FCirrovaEditorModule::ShutdownModule()
{
	if (bTabRegistered && FSlateApplication::IsInitialized())
	{
		FGlobalTabmanager::Get()->UnregisterNomadTabSpawner(CirrovaAuthoringTabId);
		bTabRegistered = false;
	}
	if (DefinitionActions.IsValid())
	{
		if (FAssetToolsModule* AssetToolsModule = FModuleManager::GetModulePtr<FAssetToolsModule>(TEXT("AssetTools")))
		{
			AssetToolsModule->Get().UnregisterAssetTypeActions(DefinitionActions.ToSharedRef());
		}
		DefinitionActions.Reset();
	}
	ActivePanel.Reset();
	PendingDefinition.Reset();
	FCirrovaEditorCommands::Unregister();
	UE_LOG(LogCirrovaEditor, Log, TEXT("Cirrova Editor 模块已卸载。"));
}

void FCirrovaEditorModule::OpenDefinitionEditor(UCirrovaVehicleDefinition* Definition)
{
	if (!Definition) { return; }
	FCirrovaEditorModule& Module = FCirrovaEditorModule::Get();
	PendingDefinition = Definition;
	if (ActivePanel.IsValid())
	{
		ActivePanel->SetDefinition(Definition);
	}
	if (FSlateApplication::IsInitialized())
	{
		FGlobalTabmanager::Get()->TryInvokeTab(CirrovaAuthoringTabId);
	}
	else
	{
		UE_LOG(LogCirrovaEditor, Warning, TEXT("无法打开 Cirrova 编写标签：Slate/TabManager 不可用。"));
	}
	(void)Module;
}

TSharedRef<SDockTab> FCirrovaEditorModule::HandleSpawnAuthoringTab(const FSpawnTabArgs& Args)
{
	(void)Args;
	TSharedRef<SDockTab> Tab = SNew(SDockTab)
		.TabRole(ETabRole::NomadTab)
		[
			SAssignNew(ActivePanel, SCirrovaAuthoringPanel)
			.Definition(PendingDefinition.Get())
		];
	return Tab;
}

#undef LOCTEXT_NAMESPACE

IMPLEMENT_MODULE(FCirrovaEditorModule, CirrovaEditor)
