#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleInterface.h"

class FCirrovaVehicleDefinitionAssetTypeActions;
class FCirrovaModuleDefinitionAssetTypeActions;

DECLARE_LOG_CATEGORY_EXTERN(LogCirrovaEditor, Log, All);

/** Cirrova Editor 模块：注册编辑器命令与资产类型动作；校验规则统一转调 Runtime 的 CirrovaAuthoring 层。 */
class FCirrovaEditorModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override;
	virtual void ShutdownModule() override;

	static FCirrovaEditorModule& Get();

private:
	TSharedPtr<FCirrovaVehicleDefinitionAssetTypeActions> DefinitionActions;
	TSharedPtr<FCirrovaModuleDefinitionAssetTypeActions> ModuleDefinitionActions;
};
