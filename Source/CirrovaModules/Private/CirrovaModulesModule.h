#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleManager.h"

/** CirrovaModules：PT 侧模块执行运行时（命令缓冲、执行器接口与输出契约）。 */
class FCirrovaModulesModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override;
	virtual void ShutdownModule() override;
};
