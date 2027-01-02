#include "CirrovaEditorModule.h"

#include "CirrovaEditorCommands.h"
#include "CirrovaInspectorDetails.h"
#include "CirrovaInspectorProxy.h"
#include "CirrovaModule.h"
#include "CirrovaModuleDetails.h"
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
		UCirrovaInspectorProxy::StaticClass()->GetFName(),
		FOnGetDetailCustomizationInstance::CreateStatic(&FCirrovaInspectorDetails::MakeInstance));
	PropertyEditorModule.RegisterCustomClassLayout(
		UCirrovaModule::StaticClass()->GetFName(),
		FOnGetDetailCustomizationInstance::CreateStatic(&FCirrovaModuleDetails::MakeInstance));

	UE_LOG(LogCirrovaEditor, Log, TEXT("Cirrova Editor 模块已加载（编辑器命令/节点细节定制/资产定义）。"));
}

void FCirrovaEditorModule::ShutdownModule()
{
	if (FPropertyEditorModule* PropertyEditorModule = FModuleManager::GetModulePtr<FPropertyEditorModule>(TEXT("PropertyEditor")))
	{
		PropertyEditorModule->UnregisterCustomClassLayout(UCirrovaInspectorProxy::StaticClass()->GetFName());
		PropertyEditorModule->UnregisterCustomClassLayout(UCirrovaModule::StaticClass()->GetFName());
	}
	FCirrovaEditorCommands::Unregister();
	UE_LOG(LogCirrovaEditor, Log, TEXT("Cirrova Editor 模块已卸载。"));
}

IMPLEMENT_MODULE(FCirrovaEditorModule, CirrovaEditor)
