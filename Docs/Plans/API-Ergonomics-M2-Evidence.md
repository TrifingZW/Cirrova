# Cirrova API 人体工程学｜M2 实施证据

记录日期：2026-12-29。范围：M2（定义资产、角色表与实例解析、候选构建数据、安装位姿与诊断）。本轮未修改原车资产、求解器或网络协议，未自动迁移旧资产。

## 工作区与运行环境

- 插件：`D:/UnrealProjects/CirrovaExample/Plugins/Cirrova`；工作期间仓库新增用户文档提交 `9146399`（仅文档与排版），本轮代码、测试与设计改动均在工作树，未提交。
- 宿主：`D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject`，地图 `/Game/CirrovaExample/CirrovaExampleLevel`。
- 构建：UE 5.9，Win64 Development Editor（`CirrovaExampleEditor`）。
- 运行：`UnrealEditor-Cmd.exe <uproject> /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=... -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput`。测试子系统固定 60 Hz 逻辑帧；本环境无渲染/音频，未做编辑器资产操作、双端 PIE、Cook、打包或非 Win64 验证。

## 实际改动

| 文件 | 内容 |
| :--- | :--- |
| `Source/Cirrova/Public/CirrovaRoleContract.h` | 安装来源/空间枚举、`FCirrovaRoleMountBinding`、定义诊断 `FCirrovaDefinitionDiagnostic`、有效绑定来源 `ECirrovaBindingSource`/`FCirrovaEffectiveRoleBinding`。 |
| `Source/Cirrova/Public/CirrovaVehicleDefinition.h` | 可保存 `UDataAsset` 定义：schema/契约版本、预设、角色声明、默认提供者映射、轮配置、轴、驱动布局、模块图与控制图文档；不保存 Actor/组件引用或运行时数据。 |
| `Source/Cirrova/Private/CirrovaDefinitionCompiler.h/.cpp` | 无副作用静态校验、实例解析、资产默认+实例覆盖合并、三种安装源解析（显式底盘局部 / Socket / 场景组件）、世界到含底盘局部转换、诊断聚合与确定性内容签名。 |
| `Source/Cirrova/Public/CirrovaVehicleComponent.h`、`Private/CirrovaVehicleComponent.cpp` | `VehicleDefinition` 资产引用、`RoleMountBindings` 每实例安装绑定；`ValidateVehicleDefinition`、`TryApplyVehicleDefinition`、`TryClearVehicleDefinition`、`GetDefinitionDiagnostics`、`TryGetEffectiveRoleBinding`、`TryGetResolvedRoleMountPose`；应用前旧配置/资产状态快照与回滚；BeginPlay 自动解析资产；安装位姿冻结与重应用重采样；资产模式拒绝旧模块/控制图写入口；角色 API 使用有效资产角色表与实例覆盖。 |
| `Source/Cirrova/Private/CirrovaPhysicsAdapter.cpp` | 为避免 Unity 编译匿名命名空间与车辆异步文件碰撞，将文件内局部辅助重命名（无行为改动）。 |
| `Source/CirrovaTests/CirrovaTests.Build.cs`、`Private/CirrovaTestDefinitionActors.h/.cpp` | 测试模块关闭 Unity 以避免跨场景匿名命名空间碰撞；新增两种不同结构的普通 Actor 夹具（不同根/组件名与层级、非碰撞安装场景组件）及默认定义/安装绑定工厂。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarioDefinition*.cpp` | `T117`（定义校验、应用/清除、幂等、坏资产隔离、控制图）、`T118`（双普通 Actor 共用资产、混合安装源、冻结采样与单侧隔离）、`T119`（资产内模块图正向应用与清除恢复）。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarios.h/.cpp`、`CirrovaTestWorldSubsystem.h` | 注册 `T117`/`T118`/`T119` 名称与工厂；世界子系统头包含完整场景声明以适配非 Unity 编译。 |
| `Docs/Plans/API-Ergonomics.md` | 回填 M2 清单与 M2 证据链接。 |

## 验证记录

### `T117` · 定义契约与生命周期

命令：`-CirrovaTest=T117`（初次报告 `20261229-015916`，与 `T118` 联合运行）

- 结果：PASS（0.72 s）。
- 覆盖：`Definition.Null`/`SchemaVersion`/`DuplicateRoleDeclaration`/`RoleUnbound`/`ProviderNotInPreset`/`DuplicateWheelStableId`/`WheelConfigInvalid`（Radius 0 与 NaN）/`DuplicateAxleStableId`/`ModuleGraphInvalid`/`ControlGraphInvalid`/`DuplicateProviderBinding`/`ProviderStableIdInvalid`/`RoleNameInvalid`；安装诊断 `Mount.BindingMissing`/`DuplicateBinding`/`SpaceMismatch`/`InvalidTransform`/`SourceMissing`/`WrongOwner`/`SocketNameMissing`/`SocketMissing`/`SocketAmbiguous`（验证 Actual 含重复候选）；组件来源合法解析与应用前/清除探针。
- 运行中应用有效定义：旧句柄失效、新角色样本与原始/表现遥测一致、默认映射来源 `AssetDefault`、实例同值覆盖来源 `InstanceOverride`；重复应用幂等（句柄未失效、哈希/模块修订/拓扑计数不变）；资产模式 `TrySetModules`/`TrySetModuleGraph`/`TrySetControlGraph` 拒绝且状态不变；资产内最小控制图应用后 `HasControlGraph` 且输出为 1，清除后恢复无控制图。
- 错误资产不改变运行中车辆：旧配置下非法定义应用失败且旧句柄/哈希不变；资产激活时非法定义（`Radius=0`）应用失败，资产状态/句柄样本/哈希/修订/拓扑不变，车辆继续移动（记录位移约 0.256 m / 速度约 1.01 m/s）。
- 清除恢复：`WheelConfigs` 与旧快照精确一致、设置哈希回到基线、旧角色映射解析有效、资产句柄 `StaleHandle`；重复清除幂等。

### `T118` · 两个不同结构普通 Actor 共用同一资产

命令：`-CirrovaTest=T118`

- 结果：PASS（1.80 s）。
- Actor A：`ACirrovaTestDefinitionActorA` 根 `ChassisA` + 载具组件 `DriveA`；Actor B：`ACirrovaTestDefinitionActorB` 根 `BodyB` + 中间 `FrameB` + 载具组件 `VehicleB`；两者均为普通 `AActor`，无专用网格体类。
- 同一资产经 BeginPlay 自动解析：A 全显式局部安装；B 混合使用两个 `Component` 源（`MountComponentBFL/BFR`）、一个组件 `Sockets` 表 Socket 源（`MountSocketBRL`）与一个显式源。最终四个角色在 A/B 上的底盘局部安装几何逐项一致，设置哈希相同，拓扑计数一致（27 边 / 63 端口 / 1 旋转岛）。
- 冻结采样：修改 B 的安装组件与 Socket 后不调用重应用，B 冻结配置、安装位姿与行为保持不变；再次 `TryApplyVehicleDefinition` 后重新采样，B 的挂点更新、设置哈希变化（因同时改动资产悬挂刚度；单改 `MountLocation` 不进入设置记录哈希，由冻结配置/安装位姿断言观察）、旧句柄 `StaleHandle`、新样本恢复，A 完全不受影响。
- 单侧错误隔离与清除：移除 B 的 `FrontLeft` 安装绑定后 `TryApply` 返回 `Mount.BindingMissing` 且 B 保持原状态、A 不变；`TryClearVehicleDefinition` 使 B 恢复应用前旧配置与哈希、退出资产模式，A 继续使用资产且配置/句柄/读数不变。

### `T119` · 资产内模块图正向应用

命令：`-CirrovaTest=T119`，报告 `Saved/CirrovaTests/20261229-022800/`

- 结果：PASS（0.58 s）。
- 定义资产含最小合法 Thruster 模块图（AssemblyId 119、Source `T119Boost`、Thruster、一条边）与控制图配置；应用后无 Error、旧句柄 `StaleHandle`、新角色样本有效，`TrySaveModuleGraphJson` 成功（397 字节 JSON，包含 `T119Boost`、`Thruster`、`assembly_id` 与 `119`），模块修订可应用。
- 资产模式 `TrySetModuleGraph` 拒绝且模块修订与保存 JSON 不变；车辆短时行驶位移约 0.077 m、遥测/角色样本有限。
- 清除定义恢复旧配置与旧角色映射，`TrySaveModuleGraphJson` 回到旧列表模式失败，旧句柄在清除前失效后新角色样本有效。

### 回归

- 联合命令 `-CirrovaTest=CORE,T29,T114,T115,T116,T117,T118`，报告 `Saved/CirrovaTests/20261229-015959/`：7/7 PASS。
- 最终全量 `-CirrovaTest=ALL`，报告 `Saved/CirrovaTests/20261229-022827/`：99/116 通过；新增 `T114–T119` 全部 PASS；17 个失败与 M0/M1 基线相同（关卡旧车使绝对注册数/约束数 +1 或依赖绝对数超时）：`T0`、`T10`、`T25`、`T27`、`T28`、`T30`、`T31`、`T33`、`T34`、`T35`、`T36`、`T56`、`T62`、`T64`、`T70`、`T77`、`T110`。
- 本轮首次尝试 `T119` 时因测试文件 `FString::Printf` 多写解引用导致 `C7595` 编译失败；命令误用分号继续启动了旧二进制并等待，已手工中断并确认无残留 UE 进程；修复编译后重新构建并通过上述验证。

## 验收对照

- 两个不同结构普通 Actor 使用同一资产，无专用网格体类：`T118`。
- 错误资产不改变运行中车辆：`T117`（旧配置与资产模式两条路径）与 `T118`（单侧隔离）。
- 移除资产并恢复旧配置回到基线：`T117`（哈希/配置/角色/控制图）与 `T118`（单侧清除）。
- 覆盖规则与来源可查询：资产默认提供者映射 < 实例 `RoleProviderBindings` 覆盖；`TryGetEffectiveRoleBinding` 返回 `AssetDefault`/`InstanceOverride`；安装绑定仅来自实例。
- 诊断字段：统一 `FCirrovaDefinitionDiagnostic` 填充错误码、严重度、资产路径、角色、提供者种类/稳定 ID、字段名、预期、实际、建议动作与消息。
- 候选构建数据：`FCirrovaCompiledVehicleDefinition` 在修改组件前完成角色/映射/安装/轮配置/轴/驱动布局/模块与控制文档解析及内容签名；`BuildRuntime` 仍使用既有轮式预设构造同基础图，资产安装与应用通过冻结后的配置驱动。

## 未验证项与下一步

- 未在编辑器中创建/保存/重开 `UCirrovaVehicleDefinition` 资产、Cook 与打包验证；当前为反射 `UDataAsset` 的数据与运行时应用验证。
- 未实现 M3 表现绑定（可见目标、轮胎/制动钳复用、解绑与碰撞抑制分离）。
- 未做专用编辑器模块、资产迁移报告、性能/分配对照（M7/M8）；未改网络协议与权威结算。
- 下一步：M3 表现绑定与双车共用资产工作流。
