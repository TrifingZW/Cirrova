# Cirrova API 人体工程学｜M4 实施证据

记录日期：2026-12-29。范围：M4（可编程拓扑与通用观测：标准预设生成器/显式整车图共用容器编译器、稳定节点/端口与诊断、模块命名端口与多轴写回、GT 计划/PT 采样描述、步后模块输出与螺旋桨累计角度、修订切换/布局配对与迁移）。本轮未改原车资产、求解器、编辑器模块或网络协议。

## 工作区与运行环境

- 插件：`D:/UnrealProjects/CirrovaExample/Plugins/Cirrova`；仓库 HEAD 为用户文档提交 `9146399`，M0–M4 代码、测试与证据均在工作树，未提交。
- 宿主：`D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject`，地图 `/Game/CirrovaExample/CirrovaExampleLevel`。
- 构建：UE 5.9，Win64 Development Editor（`CirrovaExampleEditor`）。构建命令与日志：`Saved/Logs/build-m4.log`（`BUILD_EXIT=0`，`Result: Succeeded`，文件存在）。日志与测试报告保留在本文引用的路径。
- 运行：`MSYS_NO_PATHCONV=1 UnrealEditor-Cmd.exe <uproject> /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=... -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput`。测试子系统以真实帧时间驱动的 60 Hz 逻辑帧；无渲染/音频；未做 PIE、Cook、打包或非 Win64 验证。

## 实际改动

| 文件 | 内容 |
| :--- | :--- |
| `Source/Cirrova/Public/CirrovaVehicleTopology.h` | 可编程拓扑契约：`FCirrovaVehicleTopologySpec`、节点/边/提供者/观测/输出/锚点/旋转别名声明、标准预设参数、`CirrovaTopology::GenerateStandardPreset`、`CompileTopology`、`ValidateTopology`、诊断与 GT 计划/PT 采样绑定、`FCirrovaCompiledTopology`。 |
| `Source/Cirrova/Private/CirrovaVehicleTopology.cpp` | 标准预设生成器（对齐旧 `BuildRuntime` 节点/边创建顺序）、显式拓扑编译、按稳定节点/端口名解析连接、误差域/方向/容量/自连/未知端口诊断、容器编译错误映射、能力门控、主仪表来源解析（多源必须显式主源）、观测/输出/锚点/旋转别名与驱动轮推导。 |
| `Source/Cirrova/Private/CirrovaVehicleComponent.cpp` | 新增 `BuildStandardVehicleTopology`、`TrySetVehicleTopology`、`ClearVehicleTopology`、`GetTopologyDiagnostics`、`TryRebuildTopology` 使用显式拓扑；`BuildRuntime` 从预设/显式规格与同一编译器构建容器图，填充多动力源、主仪表轴、驱动轮、锚点、旋转状态别名、GT 计划基础（含表现项摘要）；GT 观测缓存与模块输出值缓存；按修订历史 `ProcessPlanEvents`、旧帧/布局不匹配过滤、`GetGtPlanForRevision`、`GetAppliedGtPlan`、`GetConfirmedModuleRevision`；拓扑重建重置历史并登记新布局；表现绑定变更/启停只刷新 GT 计划表现摘要，不重编物理图。 |
| `Source/Cirrova/Private/CirrovaPlanRevision.h` | `FCirrovaPlanRevisionHistory`：按精确修订记录布局/GT 计划、确认迁移事件摘要（A→C 跳过 B 不产生 B 事件）、过期帧判定（旧修订、未登记修订、布局不配对）；表现项独立于物理修订，`UpdatePresentation` 同步所有保留布局的 GT 表现摘要。 |
| `Source/Cirrova/Private/CirrovaVehicleRuntime.h` | `FCirrovaPowerSourceRuntime`、`FCirrovaBoundModulePort`；`FCirrovaBoundEffector` 的命名端口绑定/输出声明；`FCirrovaModulePlan::PtSampleBindings/LayoutId`；`FCirrovaModuleOutput::Outputs/bOutputsValid`；`FCirrovaVehicleRuntime` 的多源油门/主仪表轴/驱动注入开关；`FCirrovaVehicleOutput` 的采样阶段、有效性、定长内联观测缓冲。 |
| `Source/Cirrova/Private/CirrovaModuleAssembly.h/.cpp` | 命名端口接线（源边/锚点边按模块端口名与域解析）；不再假设 `Ports[0]`、单个 `Shaft`、`Effector` 位；生成命名端口绑定与输出 schema；实现 `SetBaseTopologyPlan`、修订布局记录、`FindRevisionLayout`、`GetLatestRevision`；在新计划中携带 PT 采样描述与布局 ID。 |
| `Source/Cirrova/Private/CirrovaVehicleAsync.cpp` | 多源油门写入去重、主仪表轴读取（仅单源回退，不取首个匹配）；无变速箱拓扑可关闭传动扭矩注入；`PrepareEffectors` 仅做步前命令求值与触发/动画元数据；求解完成（约束耦合与外力回退两路径均推进模拟器后）由 `SamplePostSolveModuleOutputs` 以真实步后轴速/信号重采模块输出并更新模块步后状态；`ApplyEffectorShaftTorques` 先清零已连接轴端口再按 `TargetShaftSlot` 聚合写回，旧单轴命令保持原义；`FinishVehicle` 声明 `PostSolveResult` 采样阶段并按 PT 绑定采样观测（不支持的角度类型标记无效）。 |
| `Source/CirrovaModules/Public/CirrovaOutputContract.h` | 采样阶段、单位、模块输出 schema 与带有效位输出值类型。 |
| `Source/CirrovaModules/Public/CirrovaModule.h` | `FCirrovaModulePortSample`/`FCirrovaModuleShaftSample` 与命名输入/多轴上下文；执行器 `GetOutputDeclarations`/`GetOutputValues` 与 `SamplePostSolveOutputs` 步后采样虚接口。 |
| `Source/CirrovaModules/Public/CirrovaModuleRegistry.h`、`Private/CirrovaModuleRegistry.cpp` | 模块类型描述符输出 schema 及其校验（键非空/唯一/数量上限）。 |
| `Source/CirrovaModules/Public/CirrovaCommandBuffer.h` | 轴扭矩命令 `TargetShaftSlot`（`INDEX_NONE` 保持旧单轴语义）与 `AddShaftTorqueAt`。 |
| `Source/CirrovaModules/Private/CirrovaPropellerModule.cpp` | 声明并输出：`CumulativeAngleRad`（`PostSolveResult`/Radians）与 `ShaftOmegaRadPerSec`（`PostSolveResult`/RadiansPerSecond）在求解后按真实步后轴速采样，累计角度按步后轴速×步长更新；`ThrustN`（Newtons）与 `LoadTorqueNm`（NewtonMeters）诚实地标为 `PreSolveInput`，表示本步按步前轴速提交的命令；重置清零，不依赖调试字符串或桨叶动画。 |
| `Source/CirrovaModules/Private/CirrovaModuleGraphDocument.cpp` | 边校验泛化为按模块声明端口名与域解析（控制输入可为任意标量输入端口，锚点边可指向任意旋转输入端口），保留旧 `Trigger`/`Shaft` 文档兼容。 |
| `Source/CirrovaContainer/Public/CirrovaContainerCompiler.h`、`Private/CirrovaContainerCompiler.cpp` | 编译错误新增 `UnknownCapability`（填充缺失能力位）、`DomainMismatch`、`CapacityExceeded`、`UnknownPort` 及稳定键/详情字段；模式解析区分能力缺失与端口无匹配；错误文本补充。 |
| `Source/CirrovaTests/Private/CirrovaContainerSelfTests.cpp` | 新增 `TestM4CompileDiagnostics`（能力缺失诊断与模式歧义回归）。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarioTopology.cpp` | 新增 `T122`–`T130` 场景：标准四驱等价与只加观测不变性、离合器前后观测、PTO 改接不动层级、双动力源/共轴耦合与主仪表歧义、诊断矩阵、修订切换/跳过 B/旧帧迟到与 GT 表现项/行为槽位、履带无 PTO 与回归、螺旋桨步后输出阶段/与步后锚点 Omega 一致/累计角度定义/跨修订执行器复用、模块命名端口/输出 schema/命令缓冲。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarios.h/.cpp` | 注册 `T122`–`T130` 名称与工厂。 |
| `Docs/Plans/API-Ergonomics.md` | 勾选 M4 清单并补 M4 证据链接。 |

## 验证记录

### 构建

- 命令（独立构建，确认成功后才启动测试）：
  `"C:/Users/TrifingZW/Epic Games/UE_5.9/Engine/Build/BatchFiles/Build.bat" CirrovaExampleEditor Win64 Development -Project="D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -WaitMutex -FromMsBuild > Saved/Logs/build-m4.log 2>&1`
- 结果：`BUILD_EXIT=0`，`Result: Succeeded`（`Saved/Logs/build-m4.log`）。

### 新增场景（`T122`–`T130`）

- 命令：`-CirrovaTest=T122,T123,T124,T125,T126,T127,T128,T129,T130`
- 日志：`Saved/Logs/M4-T122-T130.log`；报告：`Saved/CirrovaTests/20261229-052232/report.json`（9/9 PASS；最终全量 `20261229-052309` 中同样全部 PASS）。
- 覆盖要点：
  - `T122` 标准四驱等价与只加观测：标准预设与显式整车图同图编译、边/端口/岛计数一致；三种车辆直行动力学一致；额外添加轮轴观测不增加边/端口/岛且不改变运动；观测样本有效非零，GT 计划含额外观测。
  - `T123` 离合器前后观测：显式/标准拓扑含 `Clutch.Input.Omega`/`Clutch.Output.Omega`；空挡分离时输入端转动、输出端近零；挂挡结合后两端角速度与车辆运动一致。
  - `T124` PTO 改接：仅移除 `Pto → Gearbox/Clutch` 连接即令驱动轮拓扑与运动改变，Actor/组件层级与生成数量不变；纯拓扑轴输入移除验证驱动轮隔离。
  - `T125` 双动力源与共轴：两台发动机分别经各自轴驱动轮组并编译成功；`Engine.A/B` 同时接入同一 `Wheel.1.shaft`（容量 2）时驱动岛包含双源与轮轴；缺 `PrimaryPowerSource` 返回 `Topology.AmbiguousPrimarySource`；显式指定主源时主仪表端口跟随指定节点而非首个匹配。
  - `T126` 诊断矩阵：`Topology.DomainMismatch`、`DirectionIncompatible`、`CapacityExceeded`、`UnknownPort`、`Cycle`、`UnknownCapability`、`UnknownPrimarySource`、`AmbiguousPrimarySource` 与容器 `ModeAmbiguous`。
  - `T127` 修订/布局/事件与 GT 计划：纯历史验证 A→C 跳过 B 的增删事件不包含 B 专有模块、`Find(2)` 仍返回 B 布局、旧修订/错误布局判为过期、确认未登记修订被拒、`UpdatePresentation` 同步各布局 GT 表现摘要且行为槽位为空；组件连续提交 B/C 后修订确认达到 C，按精确修订读取各自 GT 计划/模块列表，未产生 B 专有模块事件；已生效 GT 计划含 1 条表现摘要（CustomTarget 绑定）和 0 个行为槽位；仅清空表现绑定后已确认修订/布局保持 C 而表现摘要实时清空。
  - `T128` 履带：标准履带拓扑无 `Pto` 节点/提供者/观测/锚点，编译通过；原履带能力驱动正常；应用显式履带拓扑并重建成功且无 PTO 诊断。
  - `T129` 螺旋桨步后采样与迁移：通过 `Pto1` 锚点轴驱动，`CumulativeAngleRad` 有效、有限、随转向单调累积、无环绕跳变；`ShaftOmegaRadPerSec` 与同一输出帧的步后 `Pto.Anchor.0.Omega` 观测一致（61 次对比，最大差 `0.0`）；每个输出值的 `Phase` 与 GT 计划/注册表 schema 一致（累计角度/轴速为 `PostSolveResult`，推力/负载扭矩为 `PreSolveInput`）；重发相同模块配置的新修订后执行器复用，累计角度继续增长未重置（基线约 154.604 rad → 继续约 207.101 rad）。
  - `T130` 模块命名端口：Propeller 输出 schema 键/阶段/单位/连接需求正确（累计角度与轴速 `PostSolveResult`，推力与负载扭矩 `PreSolveInput`）；模块图文档校验命名 `Trigger`/`Shaft` 端口并拒绝未知端口；`AddShaftTorqueAt` 记录目标槽而旧 `AddShaftTorque` 保持 `INDEX_NONE`。

### 全量回归

- 命令：`-CirrovaTest=ALL`
- 报告：`Saved/CirrovaTests/20261229-052309/report.json`（日志 `Saved/Logs/M4-ALL.log`）。
- 结果：**110/127 通过**。新增 `T122`–`T130` 与 `T114`–`T121` 全部通过；`CORE` 自检 5327 项通过（含新增能力诊断自检）。`T106` 履带快照/恢复/重建指标 `2.320965528488159` 与旧基线一致并通过；`T121` 通过。
- 17 个失败与 M0/M1/M2/M3 既定环境失败清单完全一致（关卡常驻旧车导致绝对注册数/约束数 +1 或依赖绝对数超时），无新增失败：
  `T0`、`T10`、`T25`、`T27`、`T28`、`T30`、`T31`、`T33`、`T34`、`T35`、`T36`、`T56`、`T62`、`T64`、`T70`、`T77`、`T110`。
- 证据一致性：`Saved/Logs/build-m4.log`、`Saved/Logs/M4-T122-T130.log`、`Saved/Logs/M4-ALL.log` 与上述报告文件均实际存在；命令、通过/失败数与失败清单均按本次运行结果记录。

### 实施过程中定位并修复的问题

- 标准预设最初按“分类节点/分类边”排序，导致 1D 求解顺序相对旧 `BuildRuntime` 偏移；改为稳定排序严格复现旧节点创建顺序（轴→中央→驾驶舱→底盘→动力源→PTO→离合→变速箱→逐轮悬挂/转向节/车轮）与旧边连接顺序后，`T121` 数值基线与旧结果一致。
- 履带标准预设最初遗漏旧运行态中 `Wheel.<id>.Shaft` 旋转状态端口（旧路径对履带车也会登记轮轴端口用于网络状态/快照恢复）；补齐后 `T106` 恢复旧基线数值。
- 控制油门写入改为写驾驶舱信号源端口（由容器信号计划分发），无驾驶舱时回退到动力源输入端口；修复多源/标准车发动机不响应油门的问题。
- `FinishVehicle` 观测采样改为定长内联缓冲、GT 观测缓存复用数组，避免逐物理步/逐帧堆分配。
- 模块输出采样时点从 `PrepareEffectors`（步前）移到两个求解路径都完成后的 `FinishVehicle`；螺旋桨累计角度不再用步前轴速积分，而是 `SamplePostSolveOutputs` 用真实步后轴速更新；步前计算的推力/负载扭矩按实际阶段声明为 `PreSolveInput`，GT 计划/注册表/运行时输出/测试四处保持一致。

## 验收对照

- 只改连接改变驱动轮或轴负载，不动 Actor 层级：`T124`（移除 PTO→变速箱连接，Actor/组件数量与层级精确不变，驱动岛与位移变化）；`T125` 纯拓扑改接。
- 只加观测不改变求解：`T122`（额外观测不改变边/端口/岛计数与运动输出）；`T126` 观测/边诊断，观测不消耗端口连接容量。
- 错误域、超容量、环、模式歧义、未知能力、多源歧义诊断：`T126`、`T125`、`CirrovaContainerSelfTests::TestM4CompileDiagnostics`。
- 标准车与履带无回归：最终全量 110/127，仅 17 个既定环境失败；`T106` 数值与旧基线一致，`T114`–`T121` 与履带相关旧场景通过。
- 标准单元逐步接线：标准四驱（`T122`）、离合器前后（`T123`）、PTO 改接（`T124`）、双动力源轮组/共轴（`T125`）、宿主不支持能力诊断（`T126`）、履带独立路径（`T128`）。
- GT/PT 输出契约与螺旋桨连续相位：`T122`/`T123`、`T129`、`T130`，`Output.SamplingPhase=PostSolveResult` 与观测有效位；模块输出 schema/值/GT 计划阶段一致，`ShaftOmegaRadPerSec` 与步后 `Pto.Anchor.0.Omega` 观测一致，累计角度按步后轴速更新。
- GT 计划表现项与行为槽位：`FCirrovaGtPlan::Presentation` 由 M3 表现绑定生成紧凑摘要并随表现绑定变更实时刷新（不重编物理图），`FCirrovaGtPlan::Behaviors` 预留行为槽位；`T127` 验证。
- 修订切换与旧帧：`T127` 纯历史与组件集成（A 已生效、B/C 连续提交、PT 跳过 B、旧帧/错布局判过期）。

## 未验证项与边界

- 显式整车图当前为 C++ 数据接口（`FCirrovaVehicleTopologySpec` + 组件方法），未提供编辑器/蓝图图编辑 UI 或资产序列化（按方案属 M7）；未新增资产类型。
- **GT 行为模板/实例与行为迁移**：M4 GT 计划已包含 `Behaviors` 槽位容器并随修订布局保存，但行为模板、按车辆/模块/行为 ID 实例化、生命周期与订阅/取消订阅属 M5（计划第 6 节 M5 首条），M4 不创建任何行为实例，因此 `Behaviors` 当前恒为空；模块执行器在相同配置的修订间复用已验证（`T129` 累计角度跨修订连续），M5 在此结构上填充行为实例与迁移规则。
- **表现项与 GT 计划**：M4 已将 M3 表现绑定编译为 GT 计划内的无指针摘要（索引/名称/角色/来源/目标种类/启用位），表现目标绑定与运行时写入仍由 M3 组件侧计划负责；未将 UObject 指针或表现采样样本写入 GT 计划（按第 5 节/第 6 节边界，表现不是玩法前置条件）。
- **控制图状态迁移/资产补丁**：M4 未新增控制图或资产覆盖语义（沿用 M2/M3）；本轮验证的迁移为模块修订布局与执行器复用、表现摘要与修订刷新，未涉及 M5/M6 玩法业务游标与跨权威结算。
- 未新增专用 PTO 单元，标准路径仍复用 `FAxle(4)` 与 `Pto1`–`Pto3` 锚点；显式图可自由声明节点/端口与锚点。
- 拓扑层能力门控检查 `Drivetrain1D` 能力位；模块模式的未知能力诊断由容器编译器按各模式 `RequiredCapabilities` 给出。未逐一穷举所有内置模块能力组合的宿主裁剪矩阵（由模块模式声明与 `T126` 代表用例覆盖）。
- 多轴模块的命名端口解析、上下文样本与命令缓冲目标槽已实现并有 schema/命令测试，但除螺旋桨外未新增第二个多轴内置模块作端到端物理示例。
- 观测类型 `RotationalAngle` 当前 PT 无累加角度读接口，采样时显式标记 `bValid=false`，不伪造角度；连续相位由模块输出（螺旋桨 `CumulativeAngleRad`）与轮端 `SpinAngleRad` 提供。
- 未做双端 PIE、专用服务器、Cook/打包、性能基线对比与大规模多车观测吞吐测试（留待 M8 及对应验证阶段）。
- `T121` 的物理基线比较在既有环境中曾出现临界抖动（M3 阶段单独运行亦曾失败一次）；本轮最终全量与 `T121` 单独/组合验证均通过，未放宽任何断言容差。

## 与 M5（玩法行为与显式反馈）的衔接

- GT 计划与修订布局：`FCirrovaModuleAssembly` 按修订保存 `FCirrovaPlanRevisionLayout`（模块身份列表 + `FCirrovaGtPlan`，含观测/输出/模块输出声明与布局 ID）；组件 `GetGtPlanForRevision`/`GetAppliedGtPlan` 可按实际生效修订取对应计划，后续行为实例可按布局绑定并在跳过修订时不创建。
- 可消费的只读样本：`FCirrovaVehicleOutput` 已带 `SamplingPhase`、`bValid` 与按稳定键的耦合观测样本；组件 `TryGetObservationSample`、`TryGetModuleOutputValue` 提供 GT 缓存；M5 行为可直接声明订阅这些键与模块输出，而不读取 PT 模拟器。
- 模块输出契约：`CirrovaOutputContract.h` 的 schema（键、阶段、单位、连续/连接需求）已进入注册表、GT 计划与 PT 执行器输出；M5 行为模板可按模块类型 + 键订阅并检查 `bValid`，不依赖调试字符串。
- 模块执行上下文的命名端口与多轴样本、`AddShaftTorqueAt` 目标槽已就绪，M6 泵模块可直接按轴连接/负载扭矩工作；`FCirrovaModuleAssembly` 不再依赖 `Ports[0]`/单 `Shaft`/`Effector` 位，新增模块类型只需声明端口/模式/参数/输出 schema。
