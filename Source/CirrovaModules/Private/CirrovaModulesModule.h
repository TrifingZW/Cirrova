#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleManager.h"

/** CirrovaModules：内置模块类型与宿主效应器。 */
class FCirrovaModulesModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override;
	virtual void ShutdownModule() override;
};
