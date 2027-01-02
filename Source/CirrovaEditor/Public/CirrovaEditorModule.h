#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleInterface.h"

DECLARE_LOG_CATEGORY_EXTERN(LogCirrovaEditor, Log, All);

/** Cirrova Editor 模块：注册编辑器命令与节点代理详情定制；资产定义由 UAssetDefinition 注册。 */
class FCirrovaEditorModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override;
	virtual void ShutdownModule() override;

	static FCirrovaEditorModule& Get();
};
