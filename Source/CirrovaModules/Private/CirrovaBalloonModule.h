#pragma once

class FCirrovaModuleRegistry;

/** 注册内置气球模块。仅由 CirrovaModules 启动阶段调用。 */
void RegisterCirrovaBalloonModule(FCirrovaModuleRegistry& Registry);
