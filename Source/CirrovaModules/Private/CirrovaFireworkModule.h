#pragma once

class FCirrovaModuleRegistry;

/** 注册内置烟花模块。仅由 CirrovaModules 启动阶段调用。 */
void RegisterCirrovaFireworkModule(FCirrovaModuleRegistry& Registry);
