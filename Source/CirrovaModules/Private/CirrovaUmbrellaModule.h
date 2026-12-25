#pragma once

class FCirrovaModuleRegistry;

/** 注册内置雨伞（空气阻力）模块。仅由 CirrovaModules 启动阶段调用。 */
void RegisterCirrovaUmbrellaModule(FCirrovaModuleRegistry& Registry);
