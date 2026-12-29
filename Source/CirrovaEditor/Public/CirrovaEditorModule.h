#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleInterface.h"
#include "Framework/Docking/TabManager.h"

class SCirrovaAuthoringPanel;
class FCirrovaVehicleDefinitionAssetTypeActions;
class UCirrovaVehicleDefinition;

DECLARE_LOG_CATEGORY_EXTERN(LogCirrovaEditor, Log, All);

/**
 * Cirrova Editor 模块：仅承载编辑器命令、资产工厂/类型动作、Details 面板与数据校验器；
 * 所有规则转调 Runtime 的 CirrovaAuthoring 层，不进入 Runtime 依赖。
 */
class FCirrovaEditorModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override;
	virtual void ShutdownModule() override;

	/** 打开载具定义的 Slate 编写面板（可停靠 Nomad 标签）并定位到指定定义资产。 */
	static void OpenDefinitionEditor(UCirrovaVehicleDefinition* Definition);

	static FCirrovaEditorModule& Get();

private:
	TSharedRef<SDockTab> HandleSpawnAuthoringTab(const FSpawnTabArgs& Args);

	static TSharedPtr<SCirrovaAuthoringPanel> ActivePanel;
	static TWeakObjectPtr<UCirrovaVehicleDefinition> PendingDefinition;

	TSharedPtr<FCirrovaVehicleDefinitionAssetTypeActions> DefinitionActions;
	bool bTabRegistered = false;
};
