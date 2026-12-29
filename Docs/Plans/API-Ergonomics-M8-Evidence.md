# Cirrova API 人体工程学｜M8 实施证据（网络、性能与最终交付）

记录日期：2026-12-29。范围：M8（语义集中验证、单机/权威边界、性能与热路径对照、预算与不变量、最终交付文档）以及 M0 第 3 项（旧车生命周期、配置索引回退、执行器复用、控制图迁移）的闭环验证。本轮未修改 `BP_CirrovaCar` 或任何原车/原始资产、未写入项目 `Content`、未修改求解器数值路径/顺序、未修改网络协议或序列化格式、未新增编辑器模块能力；仅在 `Plugins/Cirrova` 下修改代码、测试与文档，未提交 Git、未建分支。

> 状态摘要：M8 条目 1、3、4、5 已由实测证据支持并勾选；M0 第 3 项已由 `T150` 与既有证据补齐并勾选。M8 条目 2 仍保持未勾选：本轮按决策**只补齐无需协议的“运行态库存与提交游标存档恢复”**（`T151`，不改网络协议/序列化格式），专用服务器、双端 PIE、真实延迟/丢包、客户端预测权威确认与联网结算仍为未验证边界并在 §2/§6 与方案本体记录处理决定（见 `API-Ergonomics.md` M8 条目 2 下回填）。

## 1. 运行环境与测量协议

| 项目 | 记录值 |
| :--- | :--- |
| 引擎 / 平台 | UE 5.9 / Win64 |
| 宿主工程 / 地图 | `D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject` / `/Game/CirrovaExample/CirrovaExampleLevel` |
| 构建目标 | `CirrovaExampleEditor Win64 Development`；日志 `Saved/Logs/build-m8-r11-comments.log`（命名清理后构建，`Result: Succeeded`）、`Saved/Logs/build-m8-r11.log`（第 11 轮构建）；历史日志 `Saved/Logs/build-m8-r10.log`、`build-m8.log` |
| 工具链 | MSVC `14.52.37032`（VS 18 Community `14.52.37025`），Windows SDK `10.0.26100.0`，ISPC 1.24.0 |
| 主机 | 24 物理核 / 24 逻辑核，31.43 GB 物理内存（UBT 日志记录本机可用值） |
| 逻辑帧率 | 测试子系统固定 60 Hz；命令附加 `-ExecCmds="t.MaxFPS 60"` |
| 预测选项 | `Legacy-baseline.json`（历史报告目录中为改名前的 `M0-baseline.json`）：引擎 `network_prediction.engine_is_network_physics_prediction_enabled=false`；旧车 `component_enable_network_physics_prediction=true`、`component_prediction_active=false`；未修改预测设置或协议 |
| 运行命令 | `UnrealEditor-Cmd.exe <uproject> /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=... -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput` |
| 失败判定 | `-CirrovaTest` 失败时进程返回码可能仍为 0；一律以 `report.json`、`summary.txt` 与日志“全部完成，通过 x/y”为准 |

M0 基线（全量重跑产出）：`Saved/CirrovaTests/20261229-100608/M0-baseline.json`（历史产物名，现为 `Legacy-baseline.json`；以及历史 `20261229-094036`、`20261229-085323`），包含地图/构建/平台/固定 60 Hz、旧车 `BP_CirrovaCar_C_0` 设置哈希与完整设置 JSON、预测选项、固定直行/转向/制动/离地/重建输入与物理容差、性能样本与内存快照。T150 另直接记录运行环境指标：`t150_map_is_example_level=1`、`t150_platform_windows=1`、`t150_build_development=1`、`t150_prediction_engine_enabled=0`、`t150_baseline_registered_vehicles=0`（该场景启动前基准）。

## 2. M8 五条目标与 M0 第 3 项的证据分类边界

| 条目 | 可无头 `-CirrovaTest` 验证（已实测） | 仅真实编辑器 / 双端 PIE / 专用服务器 / 打包后（未验证） | 需代码或协议改动（处理决定） |
| :--- | :--- | :--- | :--- |
| M8-1. 布局稳定身份、预测兼容性、不可逆副作用集中验证 | **已验证**：`T145` 修订/布局稳定身份、确认/跳过/过期判定与账本重放幂等；`T146` 跨修订布局稳定与行为/账本连续性；既有 `T127`（修订切换/旧帧）、`T129`（执行器复用）、`T132`/`T133`（伤害/事件至多一次）、`T135`–`T139`（泵/资源幂等与守恒） | 真实网络预测通道下的跨客户端布局一致性与回滚命中 | 预测兼容通道（`PredictionCompatible`）当前宿主不提供，声明即显式拒绝；未新增协议/布局预测字段（`T145` 记录该边界） |
| M8-2. 单机/权威环境/双端 PIE 分开验证；延迟、丢包、重演、加入运行中车辆、跨修订重连、存档恢复 | **部分已验证**：单机无表现权威等价环境（`T145`/`T146`/`T132`/`T133` 全程 `SetPresentationEnabled(false)`）；重演/重送/乱序/幂等（`T145`、`T68`、`T135`/`T136`/`T138`）；加入运行中车辆与跨修订重连（`T146`）；网络状态快照恢复（`T68`）与规范快照保存/重读（`T144`）；**运行态库存与提交游标存档恢复由 `T151` 关闭**（`FCirrovaPumpTankOwner::SaveState`/`RestoreState` 版本化快照、严格拒绝、全有或全无、恢复后重送/取水幂等与守恒、业务代次交互） | **未验证**：专用服务器、双端 PIE、真实延迟/丢包、客户端预测权威确认、联网权威结算、真实多人重连与跨进程网络存档传输 | **保持未勾选**。依据既定决策不改网络协议/序列化；单机/无表现权威等价环境与本地账本存档恢复已验证，联网权威结算与双端验证延后并明确记录影响与处理决定（方案 M8 条目 2 下回填， §6 详述）。`SetNetworkSettlementEnabled(true)` 维持显式拒绝 |
| M8-3. 同场景/输入/机器/帧率/构建的性能对照与热路径禁止事项 | **已验证**：`T147` 六配置耗时/内存/观测/行为/表现/修订指标；`T148` 无订阅不采样、共享字段每帧一次、稳定实例/求值、表现切换不重编物理修订；`T149` GT 阶段计时（`ProcessPlanEvents`/`ProcessOutputEvents`/`Dispatch*`/表现/性能测量）、队列峰值（事件/动作/延迟请求/PT 模块命令）、GT 热点容器重分配计数、每车网络字节 `99/32/151/31`、修订滞留/stale 统计与重置；模块输出订阅改为整数键/订阅索引/缓存排序，稳定步容器重分配为 0；`T80` 每车负载字节；`T110 -CirrovaStressVehicles=16` 多车指标（既定环境失败） | 目标硬件/打包后 profiler、真实传输层带宽统计；`T110` 在既定环境失败清单内 | 不改协议/求解路径；新增仅 GT 只读统计与热路径索引优化（见 §3）。测量口径限制见 §6 |
| M8-4. 预算/测量噪声与不变量 | **已验证（不变量）**：`T148` 不变量预算（无固定百分比）：无订阅查询 0、共享字段查询/帧 1.00、稳定求值增量 0、表现/绑定切换前后物理修订/布局不变、5 轮重建后实例/订阅 3/3、计时器 0、进程物理内存增量 `0.0625 MB`（上界 32 MB）；`T149` 无行为/停用 dispatch 阶段样本、分配样本与队列峰值均为 0；新增 GT 单步观测采样缓存与 `T149` 稳定步零重分配；已回归 M5 全场景 | 真实角色定义变更时的增量布局重建交互 | 无可靠跨运行性能基线，不写“固定百分比通过”；角色定义级增量重建未单独新增场景，以 `T148`/`T127`/`T120`/`T121` 验证表现与绑定切换不改物理修订/布局 |
| M8-5. 交付快速开始、迁移指南、扩展示例、诊断表、构建与测试证据 | **已交付**：`Docs/Guides/DeveloperQuickStart.md`、`LegacyMigrationGuide.md`、`ExtensionExample.md`、`DiagnosticsReference.md`（138 个稳定诊断码）；本文档与构建/测试日志报告；README 技术清单仅加入已交付/验证能力 | 真实编辑器点击、Cook、打包后运行等仍按 M7 证据列为未验证 | — |
| M0-3. 旧车生命周期、配置索引回退、执行器复用、控制图迁移；记录环境/构建/地图/预测选项 | **已验证**：`T150` 在隔离夹具上覆盖四项：默认旧路径（无定义资产）生命周期（轮禁用/启用、`TryRebuildTopology`、销毁与重建、相对注册基准与遥测）；混合配置索引回退（`StableId=-1` 回退至索引 0/1，显式 202/203，重建不漂移）；Propeller 执行器跨修订复用（累计角度 `0.2878→2.6299 rad` 连续）；控制图迁移（Filter/Counter 纯图同配置保留/改配置重置 + 组件热替换输出 `1→2→保持 2→重置 4`）；环境/构建/地图/预测选项指标。既有 `T114` 捕获真实旧车基线，`T115` 覆盖角色生命周期，`T129` 覆盖执行器复用 | `T35`/`T36` 等既有控制图场景仍受地图常驻旧车绝对计数影响（既定失败清单，未改断言）；未在真实编辑器界面操作旧车 | 既有 17 项环境失败不弱化；`T150` 使用相对注册基准，不修改地图/原车资产；四项齐备后勾选 M0 第 3 项 |

## 3. 实际改动

### 首轮（M8 可无头验证与文档）

| 文件 | 内容 |
| :--- | :--- |
| `Source/Cirrova/Private/CirrovaGameplayBehavior.cpp` | 新增 GT 单步观测采样缓存（按步代次缓存，同一 GT 步内每个观测键/提供者只采样一次）；后续第 10 轮进一步索引化与统计化（见下）。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarioRuntimeSemantics.cpp` | 新增 `T145`（修订/布局稳定身份、确认/跳过/过期判定、`PredictionCompatible` 能力边界与账本乱序/重送/幂等取水/业务代次/网络结算拒绝）与 `T146`（运行中加入车辆 B、独立账本、跨修订重连、行为实例复用、旧修订计划保留、窗口重送幂等、无表现连续运行）。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarioPerformance.cpp` | 新增 `T147`（`legacy_no_asset` → `definition_bound` → `multi_observation` → `multi_behavior` → `presentation_on` → `presentation_off` 顺序对照，记录 `t147_<variant>_*`）与 `T148`（无订阅不采样、共享字段单次查询、稳定步实例/求值不变、表现/绑定切换不重编物理修订、重复启停/模板重建计数稳定与内存有界）。 |
| `Docs/Guides/DeveloperQuickStart.md`、`LegacyMigrationGuide.md`、`ExtensionExample.md`、`DiagnosticsReference.md` | 新建开发者快速开始、旧车迁移指南、扩展示例、诊断表（138 个稳定诊断码）。 |
| `Docs/Plans/API-Ergonomics-M7-Evidence.md` | 补记 M8 开工前重跑两阶段 Editor 自测 Commandlet 与产物恢复核对。 |

### 第 10 轮（M8-3 热路径与只读统计、M0-3 闭环）

| 文件 | 内容 |
| :--- | :--- |
| `Source/Cirrova/Public/CirrovaRuntimeStats.h`（新增） | `FCirrovaStageTimingStat` 与 `FCirrovaVehicleRuntimeStats`：GT 阶段耗时（`ProcessPlanEvents`、`ProcessOutputEvents`、`DispatchGameplayBehaviors`、`DispatchSubscriptions/Evaluate/Timers/Events/Control/Actions`、`UpdateVisualAnimations`、`UpdatePresentationBindings`、`UpdatePerformanceMeasure`）、调度命中文数、队列当前/峰值（玩法事件、待处理动作/项目调用、延迟换图/销毁请求、PT 模块命令）、GT 热点容器重分配计数、每车输入/状态全量/增量网络字节、修订滞留/stale 统计与 `Reset()`。纯 C++ 诊断数据，无反射/序列化。 |
| `Source/Cirrova/Private/CirrovaGameplayBehavior.cpp` | 模块输出订阅键改为 `FModuleOutputSubscriptionKey{int64 ModuleStableId, FName Key}`（精确相等 + 哈希组合，无字符串拼接/解析/碰撞误判）；维护观察/模块输出/事件三类“订阅键 → 行为记录下标”索引，以及缓存排序激活下标与唯一订阅键列表；索引仅在激活/迁移/解绑/重建后重建一次，稳定步不扫全表、不按字符串查找、不每步重建排序；事件分发直接消费事件订阅索引；所有阶段复用同一缓存排序数组。新增单步观测采样代次缓存（避免逐步 Reset 释放容量）；新增队列峰值/当前追踪；实现 `CollectGameplayRuntimeStats`/`ResetGameplayRuntimeStats`。诊断码与文本、声明顺序、资源冲突、事件/计时器单次投递语义保持不变。 |
| `Source/Cirrova/Public/CirrovaVehicleComponent.h`、`Private/CirrovaVehicleComponent.cpp` | 新增 `GetRuntimeStats()` 只读快照与 `ResetRuntimeStats()`（重置阶段耗时/队列峰值/容器重分配/网络字节/PT 命令统计/stale 计数）；在 `ConsumeAsyncOutputs` 为计划/输出事件、表现更新（视觉动画 + 表现绑定）、性能测量包裹轻量阶段计时；`DispatchGameplayBehaviors` 在提前返回路径之前不触碰计时/统计，保持无行为/停用零行为开销。 |
| `Source/Cirrova/Public/CirrovaNetworkPhysics.h`、`Private/CirrovaNetworkPhysics.cpp` | `FCirrovaNetworkBridge` 增加网络字节原子计数（输入/状态 × 全量/增量）与 PT 模块命令队列的最近/峰值/样本原子计数；在 `FCirrovaNetworkInputs::NetSerialize` / `FCirrovaNetworkState::NetSerialize` 保存成功路径按 `Ar.Tell()` 字节差累计到 `ImplementationComponent` 所属桥；**未改动 `NetSerialize` 的输出字节、格式、预算或协议版本**，无组件时（如 `T80` 夹具）不累计。 |
| `Source/Cirrova/Private/CirrovaVehicleAsync.cpp` | 在 `PrepareEffectors` 后记录当前 PT `Runtime.CommandBuffer.Num()` 到桥的队列样本/最近值/峰值（原子 max）；不改命令缓冲构造、预算、施加顺序或数值路径。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarioRuntimeStats.cpp`（新增） | 新增 `T149`：无行为/停用零统计开销；整数键/索引化模块输出订阅的多订阅者、重复订阅、跨 StableId/Key 无碰撞、乱序模板注册、模板重送/reconcile 稳定；事件/动作/延迟请求队列峰值上升与回落；PT 模块命令峰值；阶段计时与容器重分配可读；`ResetRuntimeStats` 归零；修订滞留与 stale 与既有 getter 一致；按组件桥执行 T80 夹具验证每车网络字节 `99/32/151/31`。 |
| `Source/CirrovaTests/Private/CirrovaTestGameplayBehaviors.h` | 追加 `UTestModuleOutputBehavior`（模块输出订阅、重复订阅、一次性事件与四类动作请求/重复 RequestId 去重）。未改动既有行为类。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarioLegacyCoverage.cpp`（新增） | 新增 `T150`：旧车（无定义资产）组件生命周期（禁用/启用轮、重建、销毁与重建、相对注册基准）；配置索引回退（`StableId=-1` 回退索引 + 显式 ID 混合，重建不漂移）；Propeller 执行器跨修订复用；Filter/Counter 纯控制图迁移与组件控制图热替换迁移；运行环境/预测选项指标。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarios.h`、`CirrovaTestScenarios.cpp` | 注册 `T145`–`T150` 名称与对应工厂。 |
| `Docs/Plans/API-Ergonomics.md` | 勾选 M8 条目 3 与 M0 第 3 项；M8 条目 2 保持未勾选并给出边界；顶部 M8 证据链接保留。 |
| `Docs/Plans/API-Ergonomics-M0-M1-Evidence.md` | 更新 M0 第 3 项状态说明，指向 `T150` 与 M8 证据补充。 |
| `README.md`、`README.zh-CN.md` | 验证计数/通过数更新为 147 场景、130/147；补充统计/热路径/旧车闭环能力；M8 条目 2 与打包/GUI 等未验证边界如实列明。 |

### 第 11 轮（M8-2 可无需协议闭环项：运行态库存与提交游标存档恢复；文档同步）

| 文件 | 内容 |
| :--- | :--- |
| `Source/CirrovaTests/Private/CirrovaTestPumpExample.h`、`CirrovaTestPumpExample.cpp` | 新增版本化状态结构 `FCirrovaPumpTankOwnerState`（`CurrentVersion=1`，覆盖容量/业务代次/库存/旁通/累计取水/累计入账/窗口游标/已提交窗口/未来缓冲窗口/配额预留/取水回执）与 `FCirrovaPumpTankOwner::SaveState()` / `RestoreState()`。`RestoreState` 校验版本、容量有限正值与当前显式容量兼容、数值有限非负、储水≤容量、游标与窗口记录一致、结算/库存/取水/旁通守恒、预留与容量兼容、回执与累计取水一致等；失败返回 false + 具体原因且目标账本不变（先校验，后经临时账本整体赋值）；空槽默认新账本可采纳快照容量，显式 `Reset` 容量不匹配则拒绝。未改 `SetNetworkSettlementEnabled(true)` 拒绝语义、任何 `NetSerialize` 字节/格式/预算/协议版本或物理路径。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarioTankState.cpp`（新增） | 新增 `T151`：空快照/满载快照边界恢复；生产+预留+缓冲+幂等取水后 `SaveState` → 重建 `FCirrovaPumpTankOwner` → `RestoreState` → 重送已提交窗口/重复取水幂等 → 继续顺序结算与取水守恒；17 个坏快照（版本/零或 NaN 容量/非有限/负值/储水超容量/代次/游标矛盾/窗口记录与游标不一致/窗口结算守恒/未来缓冲游标/预留游标/预留超容量/回执超请求/累计汇总/容量不兼容目标）显式拒绝且目标账本不变、拒绝后仍可继续结算；恢复旧代次快照后切换/同代次幂等行为。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarios.h`、`CirrovaTestScenarios.cpp` | 注册 `T151` 名称与 `CreateTankStateScenario` 工厂。 |
| `Docs/Plans/API-Ergonomics.md` | M8 条目 2 保持 `[ ]` 并在条目下直接回填处理决定与影响（不改网络协议/序列化；专用服务器/双端 PIE/延迟丢包当前不可验证；客户端预测权威确认与联网结算需协议扩展延后；运行态库存与提交游标存档恢复由 `T151` 关闭；M8“遗留限制有明确影响与处理决定”通过条件满足）。 |
| `Docs/Guides/LegacyMigrationGuide.md`、`DeveloperQuickStart.md` | 修正过期表述：仅 M8 条目 2 未勾选（条目 3 已勾选）；场景范围/全量实测更新为 `T114`–`T151`/`131/148`；补充 `T151`；修正样例构建/自测路径为实际留存名称。 |
| `Docs/Plans/API-Ergonomics-M3-Evidence.md`、`API-Ergonomics-M6-Evidence.md`、`API-Ergonomics-M7-Evidence.md` | 补充边界与历史时点说明：M3 可视化拾取器/M7 真实编辑器点击未验证；M6 账本运行态快照恢复由 `T151` 补齐但联网/跨进程持久化仍未验证；M7 的 M0 第 3 项未勾选为当时状态（后由 `T150` 补齐）。 |
| `README.md`、`README.zh-CN.md` | 场景数/通过数更新为 `148`/`131/148`，补充 `T151` 账本快照恢复与 M8-2 未验证边界（网络协议未扩展）。 |

> 未修改：`BP_CirrovaCar`、原车/原始资产、项目 `Content`、求解器数值路径/顺序、网络协议/序列化格式、编辑器模块依赖、既有 17 项失败基线断言、`T121` 断言/容差、`T106` 指标基线。

## 4. 新增场景与实测结果

### 第 10 轮补做场景（`T149`、`T150`）

- 构建：`"C:/Users/TrifingZW/Epic Games/UE_5.9/Engine/Build/BatchFiles/Build.bat" CirrovaExampleEditor Win64 Development -Project="D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -WaitMutex -FromMsBuild > Saved/Logs/build-m8-r10.log 2>&1` → `BUILD_EXIT=0`，`Result: Succeeded`。
- `T149` 命令：`-CirrovaTest=T149`；日志 `Saved/Logs/M8-r10-T149.log`；报告 `Saved/CirrovaTests/20261229-093817/report.json`（PASS，4.02 s）。
- `T150` 命令：`-CirrovaTest=T150`；日志 `Saved/Logs/M8-r10-T150.log`；报告 `Saved/CirrovaTests/20261229-092806/report.json`（PASS，0.82 s）。

#### `T149` GT 热路径、只读统计与网络字节（PASS）

实测关键指标（全部来自 `Saved/CirrovaTests/20261229-093817/report.json`）：

- 无行为/零开销：`t149_nobehavior_dispatch_samples=0`；`ProcessPlanEvents`/`ProcessOutputEvents`/`UpdatePerformanceMeasure`/`UpdateVisualAnimations`/`UpdatePresentationBindings` 均 `SampleCount=19`；`DispatchRunCount=0`、`GtAllocSamples=0`、`SubscriptionIndexRebuildCount=0`、`PeakPending*=0`。
- 索引化模块输出订阅：行为实例 5、订阅 6；`A/B/C` 有效读数/求值均 26（A、B 同键双订阅者，B 含重复订阅条目；C 同 StableId 不同键）；A 值变化 24 次；`D`（未知 StableId）/`E`（未知 Key）有效读数 0、评价次数各 1（仅激活初值）；`t149_eval_order_ok=1`（乱序模板数组按 `Order` 排序后 A/B 求值计数差 ≤1）；模板重送/reconcile 后实例 5、订阅 6、实例指针复用、事件计数仍为 1。
- 阶段计时（ms，仅信息性，不设固定阈值）：`DispatchGameplayBehaviors` 26 样本，均值 `0.0118`、峰值 `0.2179`；`DispatchSubscriptions` 均值 `0.0019`/峰值 `0.0057`；`DispatchEvaluate` 均值 `0.0089`/峰值 `0.2076`；`DispatchTimers` 均值 `0.0001`/峰值 `0.0003`；`DispatchEvents` 均值 `0.00023`/峰值 `0.0029`；`DispatchControl` 均值 `0.00043`/峰值 `0.0009`；`DispatchActions` 均值 `0.00020`/峰值 `0.0009`；全部满足 `avg <= peak` 且 `peak >= last`。
- 容器重分配（9 个 GT 热点复用容器容量变化计数）：`t149_gt_alloc_samples=26`、`t149_gt_last_reallocs=0`、`t149_gt_peak_reallocs=4`、`t149_gt_total_reallocs=5`（仅订阅建立/索引构建阶段发生）；稳定步 `LastGtStepContainerReallocs=0`。
- 队列峰值/回落：事件 `peak=1/current=0`（事件计数 `1`）；动作/项目调用（离散/项目/伤害/冲量，重复 RequestId 去重）`peak=4/current=0`，四类 handler 各调用 1 次；延迟换图请求 `peak=1/current=0`（`UTestReentrantBehavior`，未重入、`RequestCount=1`）；PT 模块命令 `last=2/peak=2/samples=49`。
- 修订滞留/stale：`t149_retained_layouts=2`、`t149_stale_frames=0`，演出/应用修订与组件 getter 一致。
- 重置：`ResetRuntimeStats()` 后立即读取断言阶段样本、队列峰值、模块命令峰值/样本、容器分配样本、四类网络字节、stale 计数均归零（`t149_reset_ok=1`）。
- 每车网络字节：复刻 `T80` 夹具序列化并指向测试组件，夹具字节 `input_full=99`、`input_delta=32`、`state_full=151`、`state_delta=31`；组件桥累计 `t149_net_input_full_bytes=99`、`input_delta_bytes=32`、`state_full_bytes=151`、`state_delta_bytes=31`，与 `T80` 完全一致。
- 语义回归：`T131`–`T134`、`T135`–`T139` 在后续回归中全部通过，未改变诊断码/文本、事件/计时器/动作至多一次、资源冲突与声明顺序语义。

#### `T150` M0 第 3 项隔离场景（PASS）

实测关键指标（`Saved/CirrovaTests/20261229-092806/report.json`）：

- 环境记录：`t150_map_is_example_level=1`、`t150_platform_windows=1`、`t150_build_development=1`、`t150_prediction_engine_enabled=0`、`t150_baseline_registered_vehicles=0`。
- 旧车生命周期：`t150_lifecycle_legacy_ok=1`（默认组件无定义资产路径）；禁用轮后活动轮数 `3`、启用后 `4`；`TryRebuildTopology` 成功（`t150_lifecycle_rebuild_ok=1`）；销毁后注册相对下降 1（`t150_lifecycle_destroy_registered_delta=1`）并重新生成新组件（`t150_lifecycle_respawn_ok=1`），遥测/WheelStates 有限。
- 配置索引回退：`t150_fallback_config_count=2`（两个 `StableId=-1` 轮回退索引 0/1，另两个显式 202/203）；正向/反向映射与未知 ID 拒绝通过（`t150_fallback_resolved_ok=1`）；重建后映射不漂移（`t150_fallback_rebuild_ok=1`）。
- 执行器复用：Propeller 经 `Pto1` 锚点 + `Shaft` 同一 `AssemblyId` 修订重发，累计角度 `t150_executor_reuse_baseline_angle=0.2878` → `t150_executor_reuse_continued_angle=2.6299 rad` 连续未重置，修订 `3`，`t150_executor_reuse_ok=1`。
- 控制图迁移：纯 `Filter`（三步 `0.875`、同配置 `0.9375`、改参重置 `0`）与 `Counter`（两步 `2.0`、同配置保持、改参重置 `3.0`）均通过；组件热替换输出 `1 → 2 → 同配置保持 2 → 改配置重置 4`（`t150_controlgraph_same_swap_preserved=1`、`t150_controlgraph_reset_output=4`、`t150_controlgraph_ok=1`）。测试车辆未使用绝对注册数等待。

### 第 11 轮补做场景（`T151`）

- 构建：`"C:/Users/TrifingZW/Epic Games/UE_5.9/Engine/Build/BatchFiles/Build.bat" CirrovaExampleEditor Win64 Development -Project="D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -WaitMutex -FromMsBuild > Saved/Logs/build-m8-r11.log 2>&1` → `BUILD_EXIT=0`，`Result: Succeeded`。
- `T151` 命令：`-CirrovaTest=T151`；日志 `Saved/Logs/M8-r11-T151.log`；报告 `Saved/CirrovaTests/20261229-100438/report.json`（PASS，0.00 s，纯 C++）。
- `T151` 实测指标：`t151_empty_capacity_m3=0.005`、`t151_full_capacity_m3=0.002`、`t151_full_restored_stored_m3=0.002`、`t151_good_capacity_m3=0.01`、`t151_good_stored_m3=0.004`、`t151_good_committed_windows=1`、`t151_good_pending_windows=1`、`t151_good_reservations=2`、`t151_good_receipts=1`、`t151_continue_stored_m3=0.008`、`t151_continue_produced_m3=0.012`、`t151_rejected_cases=17`、`t151_generation_after_restore=1`、`t151_generation_after_switch=3`。
- 覆盖断言：空/满载快照恢复与 getter/汇总一致；主流程快照（容量 .01、库存 .004、旁通 .001、累计取水 .002、累计入账 .006、Next=2/Confirmed=1、1 个已提交窗口、1 个未来缓冲窗口、2 个预留、1 个取水回执）恢复后重送已提交窗口返回 `Duplicate` 不重复入账、重复 `RequestId` 取水 `bAlreadyApplied=true` 且不重复扣减；继续窗口 2/3/4 与取水后库存 .008、累计取水 .003、旁通 .001、生产 .012 守恒；17 个坏快照全部 `false` + 非空原因（版本/容量/非有限/负值/储水超容量/代次/游标/窗口记录/守恒/缓冲/预留/回执/汇总/容量不兼容）且目标账本逐字段不变，拒绝后仍可继续结算；恢复旧代次快照后 `SetBusinessGeneration(3)` 清空库存/游标/窗口/回执并保留容量，同代次切换幂等。
- 边界：`SetNetworkSettlementEnabled(true)` 仍显式拒绝（`T135` 回归通过）；未改 `NetSerialize` 字节/格式/预算/协议版本；快照为测试扩展账本的内存结构状态（非网络/存档文件格式）。

### 首轮场景（`T145`–`T148`，保持通过）

首轮命令：`-CirrovaTest=T145,T146,T147,T148`；日志 `Saved/Logs/M8-T145-T148.log`；报告 `Saved/CirrovaTests/20261229-085128/report.json`（4/4 PASS；`T145` 0.00 s，`T146` 0.75 s，`T147` 9.57 s，`T148` 1.88 s）。全量中同样全部 PASS。

- `T145`（PASS）：修订/布局稳定身份（3 个布局、5 次过期检查 4 次判 stale、确认修订 3、跳过撤销不泄漏）、`PredictionCompatible` 能力边界文本长度 104、账本乱序/重送/幂等取水/业务代次/网络结算拒绝（`t145_ledger_stored_m3=0.0045`、`extracted_m3=0.0015`、`admitted_m3=0.006`、`extract_replay=1`、`network_rejected=1`）。
- `T146`（PASS）：地图常驻旧车下 A 加入时注册数 2、加入 B 后 3；跨修订 `old_revision=2 → new_revision=3`，布局 ID 保持 `4951909657669723136`；行为实例 1、订阅 2、计时器 0；重送旧窗口返回 `Duplicate`（`t146_resend_outcome=2`）；无表现连续运行，A/B 各 29/25 个已结算窗口（`t146_a_stored_m3=0.0001315`、`t146_b_stored_m3=0.0001016`）。
- `T147`（PASS，信息性）：六配置顺序对照实测：`legacy_no_asset` 均值 `0.2013 ms`/峰值 `0.4139 ms`，`definition_bound` `0.1803/0.3739`，`multi_observation` `0.2094/0.3289`，`multi_behavior` `0.1766/0.3542`，`presentation_on` `0.1984/0.4803`，`presentation_off` `0.2153/0.4732`；内存 delta `0.25–0.40 MB`；观测 21→27、行为/订阅 6/6、表现绑定 2；拓扑 27 边/63 端口/1 岛保持；stale 0。无固定百分比阈值；单次顺序阶段与顺序漂移为测量边界。
- `T148`（PASS）：`t148_no_subscription_queries=0`、`t148_shared_field_queries=37`/`frames=37`（ratio 1.0）、`stable_eval_delta=0`、表现切换前后修订/布局不变、5 轮重建后实例/订阅 3/3、计时器 0、内存 delta `0.0625 MB`。

### 回归与全量

- 受影响范围与相关回归：命令 `-CirrovaTest=T121,CORE,T68,T69,T80,T131,T132,T133,T134,T135,T136,T137,T138,T139,T140,T141,T142,T143,T144,T145,T146,T147,T148,T149,T150`；日志 `Saved/Logs/M8-r10-regression.log`；报告 `Saved/CirrovaTests/20261229-093847/report.json` → **25/25 PASS**。
- 多车对照（M8-3 要求复用 `T110`）：命令 `-CirrovaTest=T110 -CirrovaStressVehicles=16`；日志 `Saved/Logs/M8-r10-T110.log`；报告 `Saved/CirrovaTests/20261229-094012/report.json` → **0/1 FAIL（既定环境失败：`16 车压力场景注册载具数为 17`）**，未改断言；指标与首轮一致：`n16_vehicle_count=16`、`n16_registered_vehicles=17`、`n16_average_step_ms=0.3879`、`n16_peak_step_ms=1.7817`、`n16_active_wheel_constraints=68`、`n16_grounded_vehicles=16`、`n16_finite_vehicles=16`、`n16_mean_speed_mps=9.0083`、`n16_memory_used_mb=1835.07`、`n16_state_hash=3682818820`、`n16_sim_time_s=6.20`。
- 第 11 轮定向回归（M8 收尾）：命令 `-CirrovaTest=T106,T121,CORE,T135,T136,T137,T138,T139,T140,T144,T145,T146,T148,T149,T150,T151`；日志 `Saved/Logs/M8-r11-regression.log`；报告 `Saved/CirrovaTests/20261229-100502/report.json` → **16/16 PASS**。
- 第 11 轮全量回归（最终）：命令 `-CirrovaTest=ALL`；日志 `Saved/Logs/M8-r11-ALL.log`；报告 `Saved/CirrovaTests/20261229-100608/report.json`。
  - 结果：**131/148 通过**（第 10 轮 130/147；新增 `T151` 通过）。
  - 失败恰好为既定 17 项环境失败清单，无新增失败：`T0`、`T10`、`T25`、`T27`、`T28`、`T30`、`T31`、`T33`、`T34`、`T35`、`T36`、`T56`、`T62`、`T64`、`T70`、`T77`、`T110`。
  - `T106` 通过且 `tracked_restore_max_diff = 2.320965528488159` 不变；`T121`、`CORE`（5327 项）、`T131`–`T151` 全部通过；`T68`/`T69`/`T80` 通过。
- 第 10 轮回归与全量（历史）：`Saved/Logs/M8-r10-regression.log`（`20261229-093847`，25/25）、`Saved/Logs/M8-r10-ALL.log`（`20261229-094036`，130/147）、`Saved/Logs/M8-r10-T110.log`（`20261229-094012`，0/1 既定环境失败）。
  - 历史说明：首轮定向回归（`Saved/Logs/M8-regression-m5.log`、`20261229-085157`）曾出现 `T121` 已知临界抖动（累积轮角差 `0.0507–0.0580 rad` 超过 `0.050`，未放宽容差），单跑（`Saved/Logs/M8-T121.log`、`20261229-085228`）与后续各轮最终全量均通过；该波动按 M4 证据已有记录保留。

### 产物路径汇总

- 构建：`Saved/Logs/build-m8.log`（首轮）、`Saved/Logs/build-m8-r10.log`（第 10 轮）、`Saved/Logs/build-m8-r11.log`（第 11 轮最终，`BUILD_EXIT=0`）。
- 场景日志/报告：
  - 第 11 轮 `T151`：`Saved/Logs/M8-r11-T151.log`、`Saved/CirrovaTests/20261229-100438/`。
  - 第 11 轮定向回归：`Saved/Logs/M8-r11-regression.log`、`Saved/CirrovaTests/20261229-100502/`。
  - 第 11 轮全量：`Saved/Logs/M8-r11-ALL.log`、`Saved/CirrovaTests/20261229-100608/`（含 `report.json`、`summary.txt`、`M0-baseline.json`（历史产物名）与各场景 CSV）。
  - 首轮 `T145`–`T148`：`Saved/Logs/M8-T145-T148.log`、`Saved/CirrovaTests/20261229-085128/`。
  - 第 10 轮 `T149`：`Saved/Logs/M8-r10-T149.log`、`Saved/CirrovaTests/20261229-093817/`。
  - 第 10 轮 `T150`：`Saved/Logs/M8-r10-T150.log`、`Saved/CirrovaTests/20261229-092806/`。
  - 定向回归：`Saved/Logs/M8-r10-regression.log`、`Saved/CirrovaTests/20261229-093847/`。
  - 多车：`Saved/Logs/M8-r10-T110.log`、`Saved/CirrovaTests/20261229-094012/`。
  - 全量：`Saved/Logs/M8-r10-ALL.log`、`Saved/CirrovaTests/20261229-094036/`（含 `report.json`、`summary.txt`、`M0-baseline.json`（历史产物名）与各场景 CSV）。
- 首轮回归历史：`Saved/Logs/M8-regression-m5.log`、`M8-T121.log`、`M8-T110.log` 及 `Saved/CirrovaTests/20261229-085157/`、`20261229-085228/`、`20261229-085245/`。

### 命名与文档单向依赖清理复核（本轮）

- 代码与测试源文件名、测试行为/提供者类名、工厂名、Editor 自测 Commandlet 名与测试产物名去除方案阶段/清单痕迹，使源码与文档保持单向依赖：文档可引用代码，代码不引用方案文档。测试场景注册名（`T114`–`T151`）、公共运行时 API、求解器数值路径/顺序、网络协议/序列化格式均未改动；数学变量 `M4`（控制图示例公式）与单位后缀（`AreaM2`、`KgM3` 等）不属于方案引用，未改。
- 清理后构建：`Saved/Logs/build-m8-r11-comments.log` → `Result: Succeeded`。
- Editor 自测 Commandlet 按新名 `-run=CirrovaEditorAssetSelfTest` 两阶段复测：Write `WRITE_EXIT=0`（19 项 PASS）、Reload `RELOAD_EXIT=0`（35 项 PASS）；报告与产物在 `Saved/CirrovaTests/DefinitionAssetSelfTest_CrossProcess/`（`DefinitionAssetSelfTest_Write_report.txt`、`DefinitionAssetSelfTest_Reload_report.txt`、`Mount/PersistDefinition.uasset`、`InvalidDefinition.uasset`、`OldDefinition.uasset`、`PersistDefinitionCopy.uasset`），日志 `Saved/Logs/DefinitionAssetSelfTest-Write.log`、`Saved/Logs/DefinitionAssetSelfTest-Reload.log`；详见 `API-Ergonomics-M7-Evidence.md`。
- 冒烟：`-CirrovaTest=T114,T117,T127,T131,T135,T145,T147,T149,T150,T151` → **10/10 PASS**；日志 `Saved/Logs/M8-r11-rename-smoke.log`，报告 `Saved/CirrovaTests/20261229-133626/report.json`。
- 全量回归：`-CirrovaTest=ALL`；日志 `Saved/Logs/M8-r11-rename-ALL.log`；报告 `Saved/CirrovaTests/20261229-134101/report.json` → **131/148 通过**，失败恰为既定 17 项环境失败清单，无新增失败；`T106` 指标 `tracked_restore_max_diff = 2.320965528488159` 不变，`T121`、`CORE`、`T131`–`T151` 通过；报告内基线产物现为 `Legacy-baseline.json`。
- 文档同步：各阶段证据与指南中的旧源文件名、旧工厂/测试类名、旧 Commandlet 命令与输出路径已更新为新名称；历史日志/产物目录（如 `Saved/CirrovaTests/M7EditorSelfTest_CrossProcess_R8/`、`Saved/CirrovaTests/20261229-100608/`、`Saved/Logs/M8-r11-ALL.log`）及其中历史文件名保留不改，并在引用处注明为历史产物名。

## 5. 验收对照

| 条目/通过条件 | 实测证据 | 未验证/边界 |
| :--- | :--- | :--- |
| M8-1 布局稳定身份/预测兼容边界/不可逆副作用 | `T145`、`T146`；既有 `T127`/`T129`/`T132`/`T133`/`T135`–`T139`；全量通过 | 真实网络预测回滚通道不提供；不改协议 |
| M8-2 单机/权威环境/双端 PIE 与存档恢复 | 单机/无表现权威等价、重演/幂等/加入/跨修订重连（`T145`/`T146`/`T68`/`T135`–`T139`）；运行态账本快照恢复由 `T151` 关闭（版本化、严格拒绝/全有或全无、恢复后幂等/守恒/代次交互） | 条目保持未勾选：专用服务器/双端 PIE/真实延迟丢包/客户端预测权威确认/联网结算/真实多人重连未验证；不改协议；处理决定见方案 M8-2 与 §6 |
| M8-3 性能对照、阶段耗时、分配、队列峰值、修订滞留、每车字节与热路径禁止事项 | `T147`/`T148`/`T149`；`T80` 负载字节；`T110` 指标；`T149` 无行为 0 统计、稳定步 0 重分配、队列峰/当前回落、四类字节 99/32/151/31、索引化订阅与乱序/重复订阅一致；全量 131/148 | `T110` 为既定环境失败（未改断言）；容器重分配只统计 9 个热点复用容器；每车字节统计位于 `NetSerialize` 保存路径，不含引擎帧头/传输层带宽；无独立分配器分配次数；PT 命令队列只统计模块 `CommandBuffer`（不含步骤钩子缓冲）；`T147` 单次顺序测量、无固定百分比阈值 |
| M8-4 预算/噪声与不变量 | `T148` 不变量与内存上界；`T149` 无行为零统计、稳定步零重分配、重置归零；`T131`–`T150` 回归 | 角色定义级增量重建未单独场景；不写固定百分比 |
| M8-5 文档交付 | 4 份指南 + 本证据 + README 更新；诊断表 138 码；构建/测试日志路径齐全 | 真实编辑器 GUI/Cook/打包运行仍按 M7 未验证 |
| M0-3 旧车生命周期/配置索引回退/执行器复用/控制图迁移/环境记录 | `T150` 四项与环境指标；`T114` 旧车基线；`T115` 角色生命周期；`T129` 执行器复用；`Legacy-baseline.json`（历史目录为 `M0-baseline.json`）环境/预测选项 | `T35`/`T36` 仍为既定环境失败（未改断言）；未在真实编辑器点击操作旧车 |

## 6. 未验证项与边界（如实记录）

- **网络/多人（M8-2 保持未勾选）**：未修改网络协议或序列化格式；未执行专用服务器、双端 PIE、真实延迟/丢包、客户端预测权威确认、联网权威结算、跨进程网络存档传输与真实多车网络同步。`T145`/`T146`/`T68`/`T135`–`T139` 仅证明单进程无头、无表现权威等价环境与本地幂等/重连语义；`T151` 已关闭测试扩展账本的运行态库存与提交游标内存快照恢复（`SaveState`/`RestoreState`，版本化、严格拒绝、全有或全无、恢复后重送/取水幂等与守恒、业务代次交互），但该快照不是网络协议/序列化格式，也不包含跨进程持久化文件格式或联网权威区间确认；`SetNetworkSettlementEnabled(true)` 仍显式拒绝，联网结算属后续需协议变更的边界。处理决定：不改协议，不以单进程测试冒充联网权威验证；方案 M8 条目 2 下已回填该处理决定与影响。
- **统计测量口径与局限**：
  - **GT 阶段耗时**：墙钟 `FPlatformTime::Seconds()` 包裹 `ProcessPlanEvents`/`ProcessOutputEvents`/`DispatchGameplayBehaviors`（含六个子阶段）/`UpdateVisualAnimations`/`UpdatePresentationBindings`/`UpdatePerformanceMeasure`；仅 GT、每输出帧样本；`DispatchGameplayBehaviors` 在无模板/无运行态/停用/无确认修订时早退且不记录样本（零行为统计开销）。耗时受主机负载与引擎调度影响，只是信息性测量，不设固定百分比/毫秒通过阈值。
  - **容器重分配计数**：统计 GT 热点中 9 个复用容器（排序下标、观察/模块输出键列表、三类订阅索引、两类订阅值缓存、单步观察缓存）在一次 `DispatchGameplayBehaviors` 内 `GetAllocatedSize()` 发生变化的容器个数，`Last/Peak/Total` 与 `GtAllocSamples` 按步记录；**不是**全局分配器分配次数（UE 未提供可直接读取的每步分配计数 API），局部临时容器（如单次事件/动作缓冲、控制聚合映射）不计入，故不能宣称所有 GT 分配为零。
  - **队列峰值**：玩法事件（`PendingEvents.Num()`）、待处理动作/项目调用（含重复请求去重后的队列计数）、延迟请求（待处理图变更数 + 销毁请求标记）、PT 模块命令（`Runtime.CommandBuffer.Num()`，不含 `HookCommandBuffers`）；按车记录当前与峰值，`ResetRuntimeStats()` 将峰值重置为当前值（`ResetGameplayRuntimeStats`）并清零网络字节/阶段统计/容器统计/stale。PT 命令由 PT 写入桥上的原子计数，GT 只读；状态在模块 `PreSolve` 后采样。
  - **每车网络字节**：仅在 `FCirrovaNetworkInputs/State::NetSerialize` 保存成功且 `ImplementationComponent` 有效并关联到该组件桥时按 `Ar.Tell()` 差累计（输入/状态 × 全量/增量）；`T149` 用与 `T80` 相同夹具在测试组件上验证累计 `99/32/151/31` 与夹具字节一致；**未改变** `NetSerialize` 的序列化字节/格式/预算/协议版本；无组件/无桥（如 `T80` 纯结构测试）不计入；未测量引擎传输层帧头、重传、带宽或真实双端流量。
  - **修订滞留**：`RetainedRevisionLayouts` 来自 `FCirrovaPlanRevisionHistory::Num()`，`StaleOutputFrameCount` 沿用既有计数；`T145`/`T127`/`T146` 覆盖精确修订、旧帧过期与重连语义；`T149` 验证统计与既有 getter 一致及重置。`ResetRuntimeStats()` 会清零 `StaleOutputFrameCount`（与旧 `GetStaleOutputFrameCount` 同步）。
  - **预测兼容性**：`CirrovaGameplayCapability::PredictionCompatible` 当前宿主不提供；`T145` 只验证能力描述文本/位掩码与显式拒绝边界，未新增布局级预测兼容字段或网络预测通道（按约束不改协议）。
- **运行态账本快照边界**：`T151` 验证的是测试扩展 `FCirrovaPumpTankOwner` 的内存结构快照（`FCirrovaPumpTankOwnerState` v1）保存/恢复及拒绝路径，不定义网络协议或磁盘存档文件格式；未接入项目存档系统、跨进程文件重载、服务器同步或真实玩家库存；`SetBusinessGeneration` 对恢复快照会按既有语义重置库存/游标/窗口/回执，同代次幂等；未改动 `NetSerialize` 任何字节/格式/预算/协议版本。
- **性能对比范围**：`T147` 为同一车辆顺序阶段单次运行，无跨运行重复统计与固定阈值；`T110` 在既定环境失败清单内，其多车指标仅作对照记录，不能作为通过的性能验收；打包后/目标硬件 profiler 未验证（沿用 M7 未验证项）。
- **热路径剩余边界**：模块输出订阅已去字符串键并索引化，稳定步不再按订阅者扫全表、不再每步重建排序/不创建行为实例（`T149`/`T148` 验证）；仍存在局部临时容器/事件处理分配未逐项归零，且未对所有非 GT 路径做字符串审计；控制请求聚合仍使用局部 `TMap`。
- **编辑器/打包**：完整项目 GUI 关闭重开、真实 Slate 点击/停靠/快捷键、DataValidation 面板手动触发、Cook commandlet、打包后 Development/Shipping 可执行文件运行仍按 M7 证据列为未验证；本轮仅验证无头测试与 `CirrovaExampleEditor` 构建。M7 的两阶段 Editor 自测 Commandlet 结论只覆盖隔离目录的 `.uasset` 写出/跨进程重载/自动校验发现/AssetTools 复制，不等同于完整项目 GUI 重开或打包运行。
- **M0-3 证据范围**：`T150` 使用隔离夹具（默认组件旧路径）验证旧车生命周期/回退/执行器复用/控制图迁移；`T114` 捕获地图真实旧车（`BP_CirrovaCar_C_0`）配置与基线（未在测试中驾驶或销毁该地图旧车）；`T35`/`T36` 仍受地图旧车绝对注册计数影响并留在既定失败清单。四项与环境记录齐备后勾选 M0 第 3 项，不声称已在真实编辑器界面操作旧车。

## 7. 遗留风险与后续建议

1. **M8-2 网络权威结算与双端验收**：运行态库存与提交游标的内存快照恢复已由 `T151` 关闭；剩余专用服务器/双端 PIE 延迟丢包、业务游标/权威区间确认与联网资源结算需独立协议扩展与评审；按本轮决策未修改网络协议/序列化，当前只能走本地 GT 非回滚权威路径与本地账本快照。
2. **统计进一步精确化**：若需要全局每步分配次数/字节，可接入引擎 allocator/LLM 计数或在可控容器层统一拦截；若需要实时网络带宽/每车传输字节，应在双端环境配合引擎网络统计测量（不应改变序列化格式）。
3. **热路径剩余项**：控制请求聚合与事件循环中的局部临时容器可按需复用；修改后必须重新确认物理基线（`T106`、`T121`、`CORE`、`T131`–`T150`）不变。
4. **编辑器与打包验收**：在带 GUI 的环境中执行 M7 未验证清单（Slate 点击/停靠/快捷键、完整项目关闭重开、Cook commandlet、DataValidation 面板、打包后 Game/Shipping 运行）。
5. **旧车基线清理**：地图常驻旧车导致 17 项既定环境失败；若要消除这些失败，应新增隔离测试地图/测试世界而不是修改原车资产或放宽既有断言。

## 8. 与后续阶段的衔接

- **M8-2**：`T151` 的版本化账本快照（`FCirrovaPumpTankOwner::SaveState`/`RestoreState`）作为后续存档/联网实现的本地基线保留；待具备协议扩展授权与双端测试环境后，实施权威区间确认/业务游标协议、跨进程存档与联网持久化，并补专用服务器/双端 PIE 延迟丢包用例；届时重新评估 `PredictionCompatible` 通道与 `T145`/`T146`/`T151` 边界。
- **M8-3/4**：以 `T147` 六配置数据、`T149` 阶段/队列/分配/字节/修订统计与 `T80` 负载字节为基线；新增统计或优化不得改变求解顺序/网络字节格式，并须重跑受影响回归与全量。
- **M0-3 与旧车**：`T150` 作为四项回归基线保留；如需验证地图真实旧车动态生命周期，应在隔离测试地图或明确授权的临时世界中执行。
- 开发者文档入口：`Docs/Guides/DeveloperQuickStart.md`、`LegacyMigrationGuide.md`、`ExtensionExample.md`、`DiagnosticsReference.md`；设计法则与各阶段证据见 `Docs/Plans/API-Ergonomics.md` 顶部链接。
