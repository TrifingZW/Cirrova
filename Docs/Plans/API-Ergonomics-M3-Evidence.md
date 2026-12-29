# Cirrova API 人体工程学｜M3 实施证据

记录日期：2026-12-29。范围：M3（类型化表现绑定计划、默认配方、车轮/接触/声音/仪表表现与物理基线隔离）。本轮未改原车资产、求解器、编辑器模块或网络协议。

## 工作区与运行环境

- 插件：`D:/UnrealProjects/CirrovaExample/Plugins/Cirrova`；仓库 HEAD 为用户文档提交 `9146399`，本轮代码、测试与证据均在工作树，未提交。
- 宿主：`D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject`，地图 `/Game/CirrovaExample/CirrovaExampleLevel`。
- 构建：UE 5.9，Win64 Development Editor（`CirrovaExampleEditor`）。
- 运行：`UnrealEditor-Cmd.exe <uproject> /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=... -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput`。测试子系统固定 60 Hz 逻辑帧；无渲染/音频，未做编辑器可视化交互、双端 PIE、Cook、打包或非 Win64 验证。

## 实际改动

| 文件 | 内容 |
| :--- | :--- |
| `Source/Cirrova/Public/CirrovaPresentationBinding.h` | 类型化表现来源、目标种类、诊断、样本、`ICirrovaPresentationTarget` 蓝图/C++ 目标接口、`FCirrovaPresentationBinding`、默认配方与纯变换计算声明。 |
| `Source/Cirrova/Private/CirrovaPresentationBinding.cpp` | 默认配方（轮胎/制动钳/接触/音频/自定义/组合）；来源与目标兼容校验；车轮静止位姿+偏移+行程+转向+自转组合、轴/反转/局部空间数学与有限值检查。 |
| `Source/Cirrova/Public/CirrovaVehicleComponent.h`、`Private/CirrovaVehicleComponent.cpp` | `PresentationBindings`/`bPresentationEnabled`；`SetPresentationBindings`、`ClearPresentationBindings`、`SetPresentationEnabled`、`ValidatePresentationBindings`、`GetPresentationDiagnostics`、`GetPresentationRoleNames`、`GetPresentationBindingCount`、`TryGetPresentationSample`；GT 计划编译、目标解析、写入冲突检测（含旧视觉绑定冲突）、模拟物理目标拒绝、目标销毁诊断、静止位姿/可见性恢复、音频参数与自定义目标写入；在初始化/重建/EndPlay/输出消费处挂接。 |
| `Source/Cirrova/Private/CirrovaVehicleComponent.cpp`（碰撞通道循环） | 将旧碰撞抑制/恢复/重放循环上限从 `ECC_MAX` 修正为有效响应通道数 `ECC_MAX - 1`，避免访问 `FCollisionResponseContainer` 之外的第 65 项；行为对有效通道不变。 |
| `Source/CirrovaTests/Private/CirrovaTestPresentationTargets.h/.cpp` | 测试用 `UCirrovaTestPresentationTarget`（实现蓝图接口、记录绑定样本/值/计数）及非碰撞视觉/音频/自定义目标创建辅助。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarioPresentation.cpp` | `T120` 单载具表现绑定校验、诊断、轮胎/制动钳/接触、反向/轴/偏移/原始样本、声音/仪表、禁用/清空/替换/目标销毁、旧视觉抑制共存与物理根模拟验证。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarioPresentationSharing.cpp` | `T121` 同一资产短轴距（220 cm）与长轴距（330 cm）普通 Actor 共用表现、无表现/完整/精简/交换/禁用物理基线对照、旧视觉抑制共存。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarios.h/.cpp` | 注册 `T120`、`T121` 名称与工厂。 |
| `Docs/Plans/API-Ergonomics.md` | 回填 M3 清单与 M3 证据链接。 |

## 验证记录

### `T120` · 表现绑定与生命周期

命令：`-CirrovaTest=T120`，报告 `Saved/CirrovaTests/20261229-032213/`

- 结果：PASS（3.35 s）。
- 校验与诊断：`GetPresentationRoleNames` 返回 4 个角色（含 `FrontLeft`）；逐项触发并核对 `Presentation.RoleRequired`、`RoleMissing`、`SourceIncompatible`、`TargetMissing`（场景与音频）、`SimulatingTarget`（指向模拟物理底盘被拒）、`CustomTargetInvalid`（空/普通对象）、`ParameterMissing`、`InvalidValue`（NaN/Inf/零轴）、`DuplicateWriter`（两绑定同目标时目标位移漂移 0）；主绑定与高空绑定无 Error。
- 车轮：`Tire` 直行相对 rest 旋转约 22.63°，`Caliper` 为 0°；两者行程位移一致（约 5.597 cm，位置差 0）；转向后两者转向贡献约 19.11°，`Tire` 叠加约 2.60° 自转；原始/插值样本均与公式一致（位置/旋转差 0）。`TireReverse` 自定义轴/组件偏移/动画偏移/`bReverseSpin=true`/`bUseRawSample=true` 验证方向相反（正向差约 45.84°，反向差 0°）、样本 `bInterpolated=false`。
- 接触/声音/仪表：地面 `DustFL` 可见、反转可见性目标隐藏；高空车辆 `AirDust` 不可见；EngineRPM 同时写入 AudioParameter 与自定义仪表目标（映射值均为 `0.568621`，与 `GetEngineRPM*0.001` 一致；仪表样本持续增长）；VehicleSpeedKmh 映射值与车速一致（约 9.551 km/h）。
- 生命周期：`SetPresentationEnabled(false)` 后轮胎/制动钳/反向目标恢复 rest（位置/旋转差 0）、接触目标恢复原可见性，底盘保持模拟物理并继续运动（位移约 0.947 m、速度约 3.72 m/s），旧视觉碰撞抑制保持；重新启用后恢复更新；清空/替换移除目标恢复 rest 且不产生冲突；临时目标 `DestroyComponent` 后无崩溃、产生 Warning `Presentation.TargetDestroyed`、剩余绑定继续更新；旧 `VisualBindings` 清空后视觉盒恢复原始碰撞配置。

### `T121` · 共享资产双车与物理基线

命令：`-CirrovaTest=T121`，报告 `Saved/CirrovaTests/20261229-032335/`

- 结果：PASS（2.85 s）。
- 短/长轴距：A 安装位姿 `x=±110 cm`（轴距 220 cm），B `x=±165 cm`（轴距 330 cm）= 同一 `UCirrovaVehicleDefinition`（角色/提供者/轮配置一致），绑定各自视觉目标与角色，均无表现诊断 Error。
- 表现驱动：A/B 轮胎相对 rest 旋转约 104.1°/49.9°，制动钳约 9.26°/6.80°（不含自转），轮胎与制动钳旋转差约 103.8°/49.4°；两车 FrontLeft/RearLeft 接地接触目标可见；不同输入下两车位移/车速/RPM 可区分，EngineRPM 同时独立驱动各自 AudioParameter 与自定义仪表目标（A 592.26、B 391.37，互不串写）。
- 物理基线：V0（无表现）、V1（完整轮胎/制动钳/接触）、V2（仅轮胎/后续换外观）及 V1 禁用/重新启用、V2 交换外观与移除可选表现后，物理差值为非零但均在容差内：例如 `v1_v0` 位置差约 `0.000016 m`、速度差约 `0.000025 m/s`、角速度差约 `0.00042°/s`、RPM 差约 `0.0026`、轮速差约 `1e-4 rad/s`；最终比较均 PASS；模块修订、设置哈希、角色稳定标识、轮数、拓扑计数（27 边/63 端口/1 岛）精确不变。
- 旧视觉抑制与无表现：B 的旧 `VisualBindings` 对视觉盒的碰撞抑制在新表现启用/禁用/清空过程中保持不变（不恢复双重碰撞）；底盘 `IsSimulatingPhysics()` 为真且持续运动；清空旧 `VisualBindings` 后视觉盒恢复原始碰撞。

### 回归

- 最终全量 `-CirrovaTest=ALL`，报告 `Saved/CirrovaTests/20261229-032406/`：101/118 通过；新增 `T114–T121` 全部 PASS；17 个失败仍与 M0/M1/M2 基线相同的既有环境问题（关卡旧车导致绝对注册数/约束数 +1 或依赖绝对数超时）：`T0`、`T10`、`T25`、`T27`、`T28`、`T30`、`T31`、`T33`、`T34`、`T35`、`T36`、`T56`、`T62`、`T64`、`T70`、`T77`、`T110`。
- 本轮处理了 `T120` 初始三处失败（场景空引用误指根组件、全通道循环越界到 `ECC_MAX`、旧碰撞恢复比较假设）；修复后复跑通过。

## 双车演示与配置步骤（M3 通过条件记录）

1. **同一份定义资产**：在 `CirrovaExample` 定义 `FrontLeft/FrontRight/RearLeft/RearRight` 四个 `Wheel` 角色，默认提供者映射到轮配置稳定标识 17/18/19/20，轮配置与轴/驱动布局一致；不保存关卡引用。
2. **两种普通 Actor 装配**：短轴距 Actor A（如根 `ChassisA` + 组件 `DriveA`，安装绑定 `x=±110 cm`）与长轴距 Actor B（根 `BodyB` + 中间 `FrameB` + 组件 `VehicleB`，安装绑定 `x=±165 cm`），两者在组件上引用同一资产并各自提供 `RoleMountBindings`；无专用网格体类要求。
3. **每实例表现目标**：A/B 各在自己的 Actor 上挂载非碰撞视觉组件（轮胎、制动钳、接触/扬尘、可选外观组件）与音频组件/自定义仪表目标；通过 `CirrovaPresentation::MakeWheelTireBinding`（Travel+Steer+Spin）、`MakeWheelCaliperBinding`（Travel+Steer）、`MakeWheelContactEffectBinding`（InContact 可见性）、`MakeAudioParameterBinding(EngineRPM)`、`MakeCustomBinding(EngineRPM)` 构造 `PresentationBindings` 并 `SetPresentationBindings`。同一角色可驱动多个目标；同一目标的多个写入器在计划校验阶段被 `Presentation.DuplicateWriter` 拒绝。
4. **运行与验证**：两车以不同油门/转向输入驱动；轮胎自转、制动钳只转向/行程；离地时接触目标隐藏；同一 EngineRPM 同时更新音频参数与仪表目标；切换 `SetPresentationEnabled(false)`、清空/替换表现绑定、交换外观或移除可选目标时，车辆物理基线、拓扑计数与模块修订保持不变；旧 `VisualBindings` 的碰撞抑制不受新表现开关影响。

## 验收对照

- 短轴距与长轴距车辆共用定义：`T121`（220/330 cm，同资产/同角色/各自目标）。
- 轮胎自转而制动钳不自转：`T120`（直行 Caliper 0° / Tire 22.6°）、`T121`。
- 离地不扬尘：`T120`（地面可见、高空不可见、反转可见性）。
- 交换外观 / 删除可选表现 / 无表现环境不改变物理基线：`T121`（V0/V1/V2、外观交换、禁用/启用、差异指标与精确身份断言）。
- 关闭表现不恢复双重碰撞或移动模拟中的物理根：`T120`/`T121` 旧视觉抑制共存、模拟物理目标拒绝、底盘持续模拟与位移。
- 一对多与显式多输入、无重复写入器、蓝图/C++ 扩展：`T120` 诊断与配方/自定义目标、`CirrovaPresentationBinding.h` 蓝图接口。

## 未验证项与下一步

- 无编辑器模块/GUI 资产选择与组件/Socket 可视化拾取器（反射属性 `FComponentReference`/角色名表/校验 API 已提供；编辑器 UI 按方案留待 M7）。M7 已实现可停靠编写面板与诊断列表并随 Editor 编译，但真实编辑器中组件/Socket 可视化拾取与点击交互仍未验证（见 M7 证据未验证项）；M3-3 在方案中已由 API/反射属性与 M7 面板实现覆盖，未冒称真实 GUI 拾取已点击验证。
- 新表现绑定本轮覆盖场景组件变换/可见性、音频参数与自定义目标；骨骼只读快照与既有声音/视图组件保持原路径，未新增基于新表现计划的骨骼动画条目。
- 未做可视化/音频渲染、双端 PIE、Cook、打包、性能基线（M7/M8）。
- 下一步：M4 可编程整车拓扑与通用观测。
