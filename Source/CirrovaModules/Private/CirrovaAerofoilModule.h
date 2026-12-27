#pragma once

class FCirrovaModuleRegistry;

/** 注册内置翼面模块。仅由 CirrovaModules 启动阶段调用。 */
void RegisterCirrovaAerofoilModule(FCirrovaModuleRegistry& Registry);
