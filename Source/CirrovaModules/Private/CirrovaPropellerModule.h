#pragma once

class FCirrovaModuleRegistry;

/** Registers the built-in Propeller module. Only called during CirrovaModules startup. */
void RegisterCirrovaPropellerModule(FCirrovaModuleRegistry& Registry);
