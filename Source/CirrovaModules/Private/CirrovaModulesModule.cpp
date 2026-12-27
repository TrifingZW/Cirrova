#include "CirrovaModulesModule.h"

#include "CirrovaAerofoilModule.h"
#include "CirrovaBalloonModule.h"
#include "CirrovaFireworkModule.h"
#include "CirrovaModuleRegistry.h"
#include "CirrovaPropellerModule.h"
#include "CirrovaThrusterModule.h"
#include "CirrovaUmbrellaModule.h"

void FCirrovaModulesModule::StartupModule()
{
	FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
	RegisterCirrovaFireworkModule(Registry);
	RegisterCirrovaThrusterModule(Registry);
	RegisterCirrovaBalloonModule(Registry);
	RegisterCirrovaUmbrellaModule(Registry);
	RegisterCirrovaPropellerModule(Registry);
	RegisterCirrovaAerofoilModule(Registry);
}

void FCirrovaModulesModule::ShutdownModule()
{
	FCirrovaModuleRegistry::Get().Reset();
}

IMPLEMENT_MODULE(FCirrovaModulesModule, CirrovaModules)
