#pragma once

#include "CoreMinimal.h"
#include "Modules/ModuleManager.h"

/** CirrovaSimulation：运行时物理内核、拓扑编译与 1D 求解。 */
class FCirrovaSimulationModule final : public IModuleInterface
{
public:
	virtual void StartupModule() override {}
	virtual void ShutdownModule() override {}
};
