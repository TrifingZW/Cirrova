#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleManager.h"

/** CirrovaContainer：多域端口图容器与 1D 仿真核心。 */
class FCirrovaContainerModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
