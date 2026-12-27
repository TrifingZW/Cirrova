# 实施路线图、文件变更地图与测试方案

日期：2026-12-27
配套：`00-Baseline-Capability-Matrix.md`、`01-Architecture-and-Core-Runtime.md`、`02-Vehicle-Subsystems.md`、`03-Presentation-and-Interfaces.md`、`04-Networking-Prediction-and-Replay.md`、`06-Cross-Check-and-Verification-Log.md`

> 缩写约定：优先级 `P0/P1/P2`（能力重要度）；里程碑 `M0..M8`（实施阶段）。能力矩阵中的“阶段”列对应本节里程碑。
>
> 实施状态注记（2026-12-27）：本文件保留原计划结构与验收口径。M0-M7 能力已实现；自动化场景实际注册集合为 T0-T25、T27-T31、T33-T36 与 T40-T82（共 78 个）+ `CORE`（T26/T32 故意空缺）。双端 PIE/延迟丢包、骨骼渲染、音频输出与 Widget 视口等仍按 §6 手工清单待验，不因自动化通过而视为已验证；自动化运行记录见 `06` §9。

## 1. 里程碑总览

| 里程碑 | 范围 | 依赖 | 出口条件 |
|---|---|---|---|
| M0 基础与护栏 | 纯模型头文件与测试脚手架、旧行为默认兼容、基准验证 | 无 | 现有 35 个基线场景（T0-T25、T27-T31、T33-T36）+ CORE 全绿；新增纯函数自检框架可运行 |
| M1 输入与运行时管线 | 输入生产者/命名通道/闸门/平滑/量化、挡位请求接口、调度器输出双缓冲插值、时间膨胀输入、回放/录制基础 | M0 | 旧场景不变；新输入/回放/确定性/量化测试通过 |
| M2 动力域 | 电机、离合接入、变速箱状态机（手动/自动/倒挡/效率/动态换挡点）、任意轴组/多轴驱动、发动机蠕行/限转/超速、传动状态与遥测/事件 | M1 | T43-T49、T57（拓扑构建与校验部分）通过；回归 T3/T7/T8/T12/T15/T16/T17/T19/T21/T22/T24 |
| M3 车轮/轮胎/转向/悬架 | 槽位/轮胎配置拆分、滑移图/滑移角限幅/SlipModifier/力作用点、转向动力学、逐轮制动/辅助/自动手刹、触地/滑移/触底事件、车轮角、最大转速、地面反力、碰撞抑制、悬架力效应/时间膨胀/探测配置 | M1 | T50-T56 通过；回归 T0/T4/T5/T6/T11/T13/T14/T18/T19/T20/T21/T23/T24 |
| M4 气动/推进/模块上下文 | 模块上下文扩展、翼面模块、推进器增强、底盘轴倍率/角阻尼、模块动画输出 | M1 | T58-T61 通过；回归 T9/T25/T27/T28/T29/T30/T31/T33/T34/T35/T36 |
| M5 生命周期、动态拓扑与物理根 | 物理状态生命周期、Cluster Union 根、计划/稳定键/重建、状态保留、轮碰撞抑制生命周期、部件快照 API、视觉基准/动画数据、外部代理覆盖、A4 刚体阻尼/KeepAwake | M1-M3 | T57（完整重建）、T62-T66 与 T82 通过；全部旧场景回归；无生命周期泄漏/悬垂引用 |
| M6 网络物理预测与回放 | 网络输入/状态数据（USTRUCT/StructOps）与序列化安全、NetworkPhysicsComponent 运行时创建/注册与数据历史、Rewind/重演、自描述状态记录、Raycast 缓存、确定性回放与快照 | M1-M5 | T67-T70、T79/T80 中网络部分与 T81 通过（自动化单进程/强制重演路径）；双端 PIE 手工清单（05 §6 M-1..M-4）待验；确定性回放一致 |
| M7 表现、反馈与工具 | 非骨骼/骨骼动画、声音、遥测/视图/控件、点火、事件全套、Socket、ShowDebug/CVar/调试绘制、诊断扩展、性能测量 | M2-M5（部分 M6） | T71-T77（逻辑/数据层）通过；无法自动化的断言由 05 §6 手工项覆盖且待验；全部旧场景回归 |
| M8 硬化与收敛 | 全量交叉核对、边界/fuzz/压力、性能与线程审计、文档/README/Limitations 更新、部署说明 | 全部 | 矩阵全部闭合；文档一致；全量自动化通过并记录；手工项完成或明确记录未验证 |

并行建议：
- M1 完成后，M2/M3/M4 可按文件写范围拆分并行（M2 改 `CirrovaContainer` 动力单元与 `CirrovaDrivetrainRuntime`；M3 改 `CirrovaEngineTire`/`CirrovaVehicleAsync` 轮/悬架/转向；M4 改 `CirrovaModules` 与模块上下文；注意共享文件 `CirrovaVehicleRuntime.h`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleComponent.h/.cpp` 需要串行合并或按子文件拆分后合并，避免并行冲突）。
- M5 依赖 M2/M3 状态模型，建议串行。
- M6 依赖 M5 的生命周期与状态记录基础设施。

---

## 2. 分阶段任务清单

### M0 基础与护栏

| 任务 | 内容 | 验收 |
|---|---|---|
| M0-1 | 记录基线构建与测试命令、现有测试结果快照（写入 06 文档）；确认 UBT/UE 路径与工具链需求 | 命令可复现，记录在案 |
| M0-2 | 新增公共配置类型头（`CirrovaVehicleConfig.h`）与输入类型头（`CirrovaVehicleInput.h`）的空壳结构；所有新字段默认值保持旧行为 | 现有代码编译通过、旧场景通过 |
| M0-3 | 新增 `CirrovaEngine` 纯模型头占位（无 UE 类型；传动/转向/气动/性能测量实现随 M2-M4/M7 完成）并通过 CORE 自检调用；补容器自检占位 | CORE 增加项通过 |
| M0-4 | 扩展测试脚手架：`FCirrovaTestVehicleSetup` 增加新配置字段（默认关闭/旧值）、事件捕获辅助、固定物理步/多子步测试辅助、动态地面/视觉组件/Cluster Union 测试夹具 | 旧场景不回归 |
| M0-5 | 兼容性基线：运行 `CirrovaTest=ALL`，确认实际注册集合（T0-T25、T27-T31、T33-T36 + CORE；T26/T32 空缺）全绿并记录到 06 文档 | 基线报告存档 |
| M0-6 | 编译探针（不实现完整功能）：`UActorComponent::ShouldCreatePhysicsState` 覆写与生命周期时序、`UClusterUnionComponent::GetPhysicsProxy()`/`GetPhysicsObjectHandle()` 与 `CreateSuspension`、`FNetworkPhysicsData`/StructOps NetSerialize/`CreateDataHistory`/`SetIsRelayingLocalInputs`、`ESimCallbackOptions::Rewind`/`InjectInputsExternal`、`FAnimNode_Base`/`FAnimInstanceProxy`、`FCollisionResponse`/`AHUD::OnShowDebugInfo` 签名、`ISoundParameterControllerInterface`；记录可用性与版本差异 | 每个探针可编译并记录结论（写入 06） |

### M1 输入与运行时管线

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| M1-1 | 输入类型/通道常量/量化/平滑/闸门工具；`FCirrovaControlFrame` | `CirrovaVehicleInput.h/.cpp` | 单元测试（CORE）通过 |
| M1-2 | `UCirrovaVehicleInputProducer` + 默认/回放/随机生产者；旧 setter 映射；命名输入 API；`SetGearInput/ResetTransmissionToNeutral` GT 请求队列；控制闸门 API；输入配置默认集 | `CirrovaInputProducer.h/.cpp`、`CirrovaVehicleComponent.h/.cpp` | T40、T41 通过 |
| M1-3 | `FCirrovaVehicleAsyncInput` 扩展：输入时间戳、命名通道有序快照（float 模拟触发/通道）、固定控制（含 Clutch/Boost/EngineEnabled/Reverse/脉冲）、时间膨胀、KeepAwake、本地控制标志、步号提示；脉冲 `ClearAfterConsumed` 多子步语义 | `CirrovaVehicleRuntime.h`、`CirrovaVehicleComponent.cpp` | 编译+旧场景+T79 |
| M1-4 | 调度器输出记录/插值：`CirrovaOutputRecord.h::ComputeInterpolationAlpha`、调度器缓存最近/前帧原始输出时间戳与 Alpha（分母守卫）、原始+插值输出分流（`WheelStates` 原始、`InterpolatedWheels` 插值）、多子步/无新输出处理、事件聚合接口 | `CirrovaOutputRecord.h`、`CirrovaSchedulerSubsystem.h/.cpp`、`CirrovaVehicleComponent.cpp` | CORE Alpha 测试 + T42 运行时 smoke 通过；旧遥测断言不变 |
| M1-5 | 控制图扩展输入集合（Clutch/Boost/Pitch/Roll/Yaw/Reverse 等），Output 模拟值写入命名通道（保留触发通道） | `CirrovaControlGraph.h/.cpp`、`CirrovaVehicleComponent.cpp` | 旧控制图场景 T35/T36 回归；新通道测试 |
| M1-6 | 输入录制/回放基础 API 与确定性测试辅助 | 组件、测试 | T41 通过 |

### M2 动力域

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| M2-1 | 容器：`FMotor` 单元；`FGearbox` 有符号齿比/主减速比/换挡索引；`FDifferential` 权重；`IUnit::MaxAngularVelocity` + 求解器钳制；`FSimulator::WriteOmega`；零惯量/回路保护；`CollectInertia` 锚点修正 | `CirrovaContainer/*` | CORE 容器自检通过；旧物理数值不变（默认路径） |
| M2-2 | 传动效率：运行时期望扭矩补偿（`T_eff_loss = -(1-Efficiency)*T_prime`，挂挡/非过渡/离合接合时经 `AddTorque` 注入；`TransmissionEfficiency` 默认 1.0、校验 (0,1]）；新增 `AddTorque` 累加接口并审计现有 `WriteTorque` 调用点（统一写入顺序） | `CirrovaEngineDrivetrain.*`、`CirrovaDrivetrainRuntime.*`、`CirrovaContainerSimulator.h/.cpp`、`CirrovaVehicleAsync.cpp` | CORE 公式/边界对比 + T49 通过；旧场景 `WriteTorque` 等价 |
| M2-2b | 1D 写入审计：`WriteTorque` 覆盖 vs `AddTorque` 累加；轮端主扭矩、发动机制动曲线、蠕行、效率、轴模块扭矩按固定顺序写入同一端口 | `CirrovaVehicleAsync.cpp`、`CirrovaContainerSimulator.*` | CORE/T22 回归 |
| M2-3 | 原动机运行时：引擎断油/超速制动/自由速率限制/怠速蠕行/净扭矩输出；电动机支持 | `CirrovaVehicleAsync.cpp`、`CirrovaDrivetrainRuntime.*` | T43/T48 通过 |
| M2-4 | 离合器：配置/输入/节点接入/接合量/输出/遥测 | `CirrovaVehicleComponent.*`、`CirrovaVehicleRuntime.h`、`CirrovaVehicleAsync.cpp` | T44 通过 |
| M2-5 | 变速箱状态机：手动/自动/倒挡/挡位请求/空挡复位/换挡时间/滞后/自动倒挡/动态换挡点/挡位钳制/下游残余扭矩；事件与状态查询 | `CirrovaDrivetrainRuntime.*`、`CirrovaEngineDrivetrain.*`、组件 | T45/T46 通过 |
| M2-6 | 任意轴组驱动构建：`FCirrovaAxleConfig`（`DifferentialMaxTorque/AxleInertia/TorqueWeight`）、`Axles` 数组、按 `AxleIndex` 收集、中央差速、旧布局兼容映射；保留零惯量 PTO 轴与 Pto1/Pto2/Pto3 锚点；实际由 `CirrovaVehicleComponent.cpp::BuildRuntime` 从组件配置构建端口图/计划（未单列 `FCirrovaVehicleBuildSpec`/`CirrovaTopologyBuilder` 文件） | `CirrovaVehicleConfig.h`、`CirrovaVehicleComponent.cpp`、`CirrovaContainerGraph.h/.cpp` | T47、T57（拓扑构建/校验部分）通过；T7/T17/T34 回归 |
| M2-7 | 动力遥测输出：挡位/换挡状态/发动机 RPM/扭矩/离合/挡位比/事件 | `CirrovaVehicleRuntime.h`、`CirrovaVehicleAsync.cpp`、组件 | T45/T48 遥测断言 |

### M3 车轮/轮胎/转向/悬架

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| M3-1 | 配置拆分：`FCirrovaWheelTireConfig`、`FCirrovaWheelSlotConfig`、逐轮字段与旧字段映射/校验；`FCirrovaWheelRuntime`/GT状态扩展 | 配置头、组件、runtime | 编译+默认行为一致 |
| M3-2 | 轮胎模型扩展：侧滑图、侧滑角限幅、SlipModifier、曲线采样纯函数；约束模式与回退模式集成；`ForceApplicationPoint` 写入约束与弹簧力施加点 | `CirrovaEngineTire.*`、`CirrovaVehicleAsync.cpp`、`CirrovaWheelFrictionConstraints.*` | T50 通过；T14/T21 等回归 |
| M3-3 | 转向动力学：纯函数（目标角/几何/车速曲线/回正/速率）与逐轮状态积分；`SteeringTypeOverride`/槽位三态；旧兼容模式（新速率/回正未配置时保留参考角限速+Ackermann 瞬态）；转向角重建延续；`SpeedSteeringCurve` 类型/校验 | `CirrovaEngineSteering.*`、`CirrovaVehicleAsync.cpp`、runtime | T51 通过；T19/T21 回归 |
| M3-4 | 制动/ABS/TCS/手刹/自动手刹逐轮配置与运行时（TCS 逐轮参与检测；自动手刹绝对车速/门控；手刹不参与 ABS）；地面材料/`DefaultSurfaceFriction`（默认 1.0）/`ActorsToIgnore`（TObjectPtr，含 Owner）/响应过滤；`SuspensionBottomOutTolerance` 默认 0.005 m | `CirrovaVehicleAsync.cpp`、组件、配置 | T52/T54/T55 通过；T16/T20/T23 回归 |
| M3-5 | 车轮角累积、最大转速、触地/滑移/锁止事件、触底事件与输出；GT 事件边沿检测 | runtime、async、组件、事件 | T54 通过 |
| M3-6 | 轴向/反转/力偏移集成到接触坐标系与动画符号；力偏移约束支持 | `CirrovaVehicleAsync.cpp`、`CirrovaWheelFrictionConstraints.*` | T53 通过 |
| M3-7 | 地面反力（动态地面、缩放、自车排除、可选开关）；车轮视觉件碰撞抑制生命周期（GT） | `CirrovaVehicleAsync.cpp`、组件、`CirrovaVehicleRuntime.h` | T56 通过（默认关不回归） |
| M3-8 | 悬架力效应（`SuspensionForceEffect` 仅缩放轮胎有效法向载荷，输出 `NormalLoad` 不变）与输出扩展（压缩/触底/视觉数据/离地伸张配置）；悬架约束保持仅压缩区间 `[-（Rest-Min）, 0]` | `CirrovaVehicleAsync.cpp`、配置 | T55/T66 局部通过；T8/T11/T18/T24 回归 |

### M4 气动/推进/模块上下文

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| M4-1 | `FCirrovaModuleContext` 扩展（控制集合含 Reverse/ChangeUp/ChangeDown/NeutralReset、float 模拟触发 `TriggerLevel`、本地速度、空气密度、世界位置、重力等由异步输入提供）；`FCirrovaModuleExecutor` 动画状态输出；输出快照携带 `FCirrovaModuleOutput`；`AppliedTriggerLevels`/异步触发数组从 `uint8` 改 `float`（旧 bool 包装） | `CirrovaModules/Public/CirrovaModule.h`、`CirrovaVehicleRuntime.h`、`CirrovaModuleAssembly.*`、`CirrovaVehicleAsync.cpp` | 旧模块场景 T25/T27/T30/T31/T34 回归 |
| M4-2 | 纯翼面模型函数（`CirrovaEngineAero.*`）；内置 `Aerofoil` 模块（参数 schema、类型控制、力/动画提交、AlwaysActive/TriggerLevel）与注册 | 新 `CirrovaAerofoilModule.cpp`、注册模块、`CirrovaEngineAero.*` | T58 通过 |
| M4-3 | 推进器增强（模拟油门/MaxThrustN、Boost、矢量转向、MaxSpeed、动画、参数 schema 扩展）；保留旧 `ThrustN` 路径 | `CirrovaThrusterModule.cpp` | T59 通过；T27 回归 |
| M4-4 | 底盘气动轴倍率、`AeroAngularDamping`（模块扭矩）、`AeroMinSpeed=1.0`、复用 `AirDensity`；力施加与有限保护（物理体 EtherDrag 阻尼属 A4/M5） | 组件、`CirrovaVehicleAsync.cpp` | T60 通过；T9 回归 |
| M4-5 | 模块输出/动画数据接入 GT（原始/插值）+ 调试字段；命令预算超限可观测 | async、scheduler、组件 | T61 通过 |

### M5 生命周期、动态拓扑与物理根

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| M5-1 | 物理状态生命周期：覆写 `ShouldCreatePhysicsState()` 返回 true；`OnCreatePhysicsState/OnDestroyPhysicsState` 幂等初始化与延迟重试（根/调度器未就绪时不永久停用）、注册/注销可重入、约束释放、缓存清理、EndPlay 幂等、外部代理覆盖 `SetPhysicsProxyOverride` 与状态变更事件；保留 BeginPlay 配置校验 | `CirrovaVehicleComponent.cpp`、调度器 | T62 通过 |
| M5-2 | 物理根解析：SingleParticle/ClusterUnion 代理与粒子解析（Cluster Union 实际用 `GetPhysicsObjectById(0)` / `GetPhysicsObjectHandle()`；`GetPhysicsProxy()` 为 protected 不可直接调用）、`FPhysicsObjectHandle`、悬挂约束创建（地面仅单粒子支持判定）、轮胎约束粒子身份校验与重绑、回退策略、根变化重绑、地面引用句柄化（不长期裸代理） | `CirrovaVehicleComponent.*`、`CirrovaVehicleAsync.*`、调度器 | T64 通过（含 Cluster Union 地面回退断言） |
| M5-3 | 计划/发布/切换协议：`FCirrovaModulePlan`（`Private/CirrovaVehicleRuntime.h`：模拟器、效应器、触发电平端口、修订号；PT 可变字段在 `FCirrovaVehicleRuntime`）、`FCirrovaModuleAssembly`（`Private/CirrovaModuleAssembly.h/.cpp`：编译发布/失败不改旧计划/执行器按类型与稳定 ID 复用）、组件 GT 单一权威修订号（初始 1、接受 +1、失败不变）、状态迁移（轮角/转向/挡位/ABS/TCS/边沿/回收表 `WheelRecycleStates`）；`FSimulator::InheritPayloads` 失败保留旧计划 | `Private/CirrovaModuleAssembly.*`、`Private/CirrovaVehicleRuntime.h`、`CirrovaVehicleComponent.cpp`、`CirrovaVehicleAsync.cpp` | T63 通过；T57/T28/T29/T34 修订号回归 |
| M5-4 | 运行时重建 API：`TryRebuildTopology`、`SetWheelEnabled`、轮/模块增删事件、输出映射/GT 快照同步、失败回滚 | 组件、调度器、runtime | T63/T66 通过 |
| M5-5 | 部件快照：`FCirrovaPartSnapshot`、`TryApplyParts`、`UCirrovaClusterUnionPartTracker`（`Public/CirrovaClusterUnionPartTracker.h` + `Private/CirrovaClusterUnionPartTracker.cpp`，监听 Cluster Union 部件增删、按标签/名称前缀映射轮部件）、空快照语义、轮位匹配/自由轮（简化范围）；未做模块角色映射 | 组件、`Public/CirrovaClusterUnionPartTracker.h`、`Private/CirrovaClusterUnionPartTracker.cpp` | T65/T82 通过（T82 覆盖追踪器事件/前缀标签映射/`ApplyPendingParts` 成功与失败保留脏标记/`EndPlay` 解绑） |
| M5-6 | 时间膨胀（输入附带、悬架前瞻补偿）、KeepAwake/唤醒、物理重置/传送请求、A4 物理体阻尼覆盖/NeverSleep；悬架射线缓存的**正常帧采集数据结构**（实际启用与重演查询在 M6-5） | async、runtime、组件 | 相关场景（T62/T64/T70）通过；体阻尼/KeepAwake/NeverSleep 与低 TimeDilation 无专用自动化断言（待补/手工） |
| M5-7 | GT 统一视觉绑定（`FCirrovaVisualBinding`，含 ComponentOffset/CollisionMode/Suppress 配置）+ 静止基准 + 碰撞抑制生命周期（引用计数/外部恢复重放/销毁清理；动画更新在 M7）；实际落于 `CirrovaVehicleComponent.cpp`（`ApplyVisualBindings/RebuildVisualBindingRuntimes/ApplyCollisionSuppression/UpdateVisualAnimations`）与 `CirrovaVehicleConfig.h` | 组件、`CirrovaVehicleConfig.h` | T56/T66/T71 数据层通过；渲染手工 M-8/M-9 待验 |

### M6 网络物理预测与回放

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| M6-1 | `FCirrovaNetworkInputs/State`（USTRUCT + StructOps `WithNetSerializer` + 非虚成员 `NetSerialize`，delta 在内部按 `bIsUsingDeltaSerialization/DeltaSourceData` 处理；实现 `ValidateData/CompareData/InterpolateData/MergeData/DecayData`）、记录布局、边界/安全校验；CORE fuzz 与往返测试 | `Public/CirrovaNetworkPhysics.h`、`Private/CirrovaNetworkPhysics.cpp`、CORE | T67/T80 通过；编译探针结论见 06 §9.2 |
| M6-2 | 组件集成：运行时在 Owner 上创建/注册 `UNetworkPhysicsComponent`（预测开启且非 CDO；复用已有组件；失败告警退回本机）、`CreateDataHistory<FCirrovaNetworkPhysicsTraits>(this)`、`RemoveDataHistory`、`SetIsRelayingLocalInputs`、本地控制优先级与 SimulatedProxy 防误标、物理状态重建重绑 | 组件、runtime | T70 路径通过；双端手工 M-1..M-4 验证 |
| M6-3 | `FCirrovaNetworkBridge` 线程安全槽：PT 输入快照、网络输入/状态待处理槽、当前状态镜像；应用/构建状态记录（容器载荷 + 运行时状态完整清单：换挡状态/离合/轮角转向 ABS/自动手刹/TCS/原动机/脉冲/事件基准/模块持久状态）；`ValidateData` 服务器清洗 | 组件、runtime、async、`Public/CirrovaNetworkPhysics.h`、`Private/CirrovaNetworkPhysics.cpp` | T68/T69/T80 通过 |
| M6-4 | 异步回调新增 `ESimCallbackOptions::Rewind` 与 `InjectInputsExternal`（自有 `OnInjectInputs_External`/`ProcessInputsInternal`；不强转 `FNetworkPhysicsCallback`）；重演判定（`IsResimming`/`Cirrova.Net.DebugForceResimulating`）、重演输出/事件抑制、历史输入回放语义、`CurrentState` 在重演帧更新、对称解绑 | async、scheduler | 单进程强制重演路径 T68/T70/T79/T81 通过；双端手工 M-1..M-4 待验 |
| M6-5 | 悬架射线缓存（正常帧写/重演帧平面求交查询/动态刚体失效/离地/8 帧超时/CVar `Cirrova.Net.ResimRaycastCache` 默认 1、强制重演对照 `Cirrova.Net.DebugForceResimulating` 默认 0）、重演确定性约束检查、本地/非本地控制缓存策略 | async、runtime | T81 通过（`CirrovaTestScenarioRaycast.cpp`）；T68 部分通过 |
| M6-6 | 状态记录自描述映射（不修改引擎内部历史；协议版本整包拒绝、布局哈希/记录版本/未知键记录级跳过）、可选 NetToken/Iris 压缩（未实现）、网络调试 CVar/日志限频（实际实现两 CVar + `DebugData` + 诊断计数，无独立 `Cirrova.Net.Log` 日志开关） | 调度器、组件、`Public/CirrovaNetworkPhysics.h`、`Private/CirrovaNetworkPhysics.cpp` | T69/T77/T81 通过；手工验证 M-9 待验 |
| M6-7 | 回放/录制/状态快照 API 与确定性场景（`FCirrovaStateSnapshot`、`TrySaveStateSnapshot/TryRestoreStateSnapshot`、回放生产者、固定步测试辅助） | 组件、`Public/CirrovaNetworkPhysics.h`、测试 | T68/T79 通过 |

### M7 表现、反馈与工具

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| M7-1 | 非骨骼动画更新：轮滚动/转向/悬挂位移/模块动画，插值、静止基准、禁用开关 | `CirrovaVehicleComponent.cpp`（`UpdateVisualAnimations/RebuildVisualBindingRuntimes/ApplyVisualBindings`）、`Public/CirrovaVehicleConfig.h`（`FCirrovaVisualBinding`） | T66/T71 数据层通过；渲染手工 M-8/M-9 待验 |
| M7-2 | 骨骼动画：`UCirrovaAnimInstance` + `FAnimNode_CirrovaVehicle`，快照线程安全、签名重建、透传兜底 | `Public/CirrovaVehicleAnimation.h`、`Public/CirrovaVehicleAnimationData.h`、`Private/CirrovaVehicleAnimation.cpp` | 编译 + 手工 M-8（自动化无骨骼渲染断言） |
| M7-3 | 声音组件：引用/事件/碰撞阈值/参数差异推送/播放缓存复位（基于 `UAudioComponent` 的 `ISoundParameterControllerInterface` 与 `USoundBase`，不依赖 Metasound 模块）；暴露测试计数 seam | 新声音组件 | T72 通过（测试 seam）；手工 M-6 |
| M7-4 | 遥测结构（含 ClutchEngagement/TCSModulation）、查询 getter、视图/控制接口、Widget 组件（UMG 依赖明确） | `Public/CirrovaVehicleTelemetry.h`、`Public/CirrovaVehicleViewInterface.h`、`Private/CirrovaVehicleViewInterface.cpp`、`Public/CirrovaVehicleWidgetComponent.h`、`Private/CirrovaVehicleWidgetComponent.cpp` | T73（遥测数据层）通过；Widget/视口手工 M-5 待验 |
| M7-5 | 点火组件（状态机/复制/事件/Throttle+EngineEnabled 闸门/客户端请求 RPC/OnRep 前值/EndPlay 恢复闸门） | 新点火组件 | T74 通过；手工 M-7 |
| M7-6 | 事件全套（逐轮触地/换挡/打滑/触底/锁止/模块增删/修订）+ 原生/动态委托 | 组件、runtime | T54/T63 覆盖 |
| M7-7 | Socket 列表与查询 | `CirrovaVehicleSocket.h`、组件 | T75 通过 |
| M7-8 | ShowDebugInfo、CVar 表、调试绘制扩展、`GetWheelDebugText` 新字段、诊断扩展（实际实现调试 CVar 子集，03 §7 全部绘制/分页/CVar 非逐项落地） | `Private/CirrovaVehicleAsync.cpp`（CVar）、`Private/CirrovaVehicleComponent.cpp`（DrawWheelDebug/GetWheelDebugText/LogDebugSnapshot）、`Private/CirrovaSchedulerSubsystem.*`（OnShowDebugInfo）、`Public/CirrovaDiagnostics.h`、`Private/CirrovaDiagnostics.cpp` | T77/T81（可自动化部分）通过；手工 M-9 待验 |
| M7-9 | 性能测量（`FCirrovaPerformanceMeasure` 纯逻辑 + 组件更新/API） | `CirrovaEnginePerformance.*`、组件 | T76 通过 |

### M8 硬化与收敛

| 任务 | 内容 | 验收 |
|---|---|---|
| M8-1 | 逐项矩阵核对与关闭；缺陷修复与回归 | `00` 矩阵全状态更新 |
| M8-2 | 边界/fuzz/压力：多载具、多次重建、长时间运行、无效包/无效配置、空/无物理场景 | 无崩溃/无泄漏迹象/无 NaN |
| M8-3 | 线程/生命周期审计清单逐项核对（GT/PT/动画/网络/延迟释放） | 审计记录在 `06` 文档 |
| M8-4 | 性能测量与回归对比（物理步耗时、内存、序列化大小）；必要时优化 | 记录基线/结果 |
| M8-5 | 文档：README/README.zh-CN Features/Behavior/Limitations 更新；计划状态与代码一致；部署/操作说明 | 文档评审通过 |
| M8-6 | 最终全量构建与测试（Development/Shipping 至少编译检查）、报告归档 | 全部通过或明确记录未验证项 |

---

## 3. 文件变更地图

路径前缀：`Plugins/Cirrova/Source/`（除非另注）。`A`=新增，`M`=修改，`D`=删除（预计无删除）。

### 3.1 CirrovaContainer

| 文件 | 动作 | 内容 | 里程碑 |
|---|---|---|---|
| `CirrovaContainer/Public/CirrovaContainerUnit.h` | M | `IUnit::MaxAngularVelocity()` 默认实现；必要时补充单元状态/损失接口（保持无状态原则） | M2 |
| `CirrovaContainer/Public/CirrovaContainerUnits.h` | M | `FMotor` 声明；`FGearbox` 有符号齿比/主减速比/效率参数；`FDifferential` 权重/构造扩展（保留旧构造签名） | M2 |
| `CirrovaContainer/Public/CirrovaContainerSimulator.h` | M | `WriteOmega`、`ReadPayload/WritePayload`、按键载荷迁移接口（或复用有效载荷表 API）；保持旧 API | M2/M5 |
| `CirrovaContainer/Private/CirrovaContainerSolver1D.cpp` | M | 齿比有符号/权重耦合、最大角速度钳制、惯量锚点、零惯量/回路保护、非有限清洗（效率损失实际在运行时注入，不在求解器内） | M2 |
| `CirrovaContainer/Private/CirrovaContainerUnitsRotational.cpp` | M | `FEngine` 参数扩展（若需要 unit 内硬限速/曲线辅助）、`FClutch` 保持；`FWheel` 保持 | M2 |
| `CirrovaContainer/Private/CirrovaContainerUnitsTransmission.cpp` | M | `FGearbox` 负齿比/主减速比/非法输入退化；`FMotor` 若合并于本文件或新文件 | M2 |
| `CirrovaContainer/Private/CirrovaContainerUnitsMotor.cpp` | A | `FMotor` 实现（亦可放于上文件；实现时择一） | M2 |
| `CirrovaContainer/Private/CirrovaContainerSimulator.cpp` | M | 新增 simulator API 实现；保留 `InheritPayloads` 旧语义 | M2/M5 |
| `CirrovaContainer/Private/CirrovaContainerCompiler.cpp` | M | 若单元/耦合元数据影响编译（一般无需）；保持岛屿编译对负/零比值安全 | M2 |
| `CirrovaContainer/Private/CirrovaContainerGraph.cpp` | 可能 M | 仅当需要按端口/节点稳定键附加元数据（优先不在容器图加入业务键，键表放运行时计划） | 视实现 |

### 3.2 CirrovaEngine

| 文件 | 动作 | 内容 | 里程碑 |
|---|---|---|---|
| `CirrovaEngine/Public/CirrovaEngineTire.h`、`Private/CirrovaEngineTire.cpp` | M | 侧滑图采样、侧滑角限幅、SlipModifier、曲线校验/排序、回退与约束需求预测辅助（纯函数） | M3 |
| `CirrovaEngine/Public/CirrovaEngineSuspension.h`、`Private/CirrovaEngineSuspension.cpp` | M | 悬挂力效应/触底判定/限位辅助纯函数（如有需要） | M3 |
| `CirrovaEngine/Public/CirrovaEngineSteering.h`、`Private/CirrovaEngineSteering.cpp` | A | 转向目标角、几何（Single/AngleRatio/Ackermann）、速度曲线采样、回正、速率步进纯函数 | M3 |
| `CirrovaEngine/Public/CirrovaEngineDrivetrain.h`、`Private/CirrovaEngineDrivetrain.cpp` | A | 换挡点计算器、曲线插值辅助、齿比/效率纯函数、发动机/电机扭矩纯函数（与容器单元实现保持同一公式来源，避免双份漂移） | M2 |
| `CirrovaEngine/Public/CirrovaEngineAero.h`、`Private/CirrovaEngineAero.cpp` | A | 翼面升/阻力系数、攻角、中心升力偏移、气动力计算纯函数（SI）；底盘气动辅助 | M4 |
| `CirrovaEngine/Public/CirrovaEnginePerformance.h`、`Private/CirrovaEnginePerformance.cpp` | A | `FCirrovaPerformanceMeasure` 纯逻辑与状态机 | M7 |
| `CirrovaEngine/CirrovaEngine.Build.cs` | 可能 M | 仅当新增依赖（预计无，保持无 UE 依赖） | — |

### 3.3 Cirrova（运行时）

| 文件 | 动作 | 内容 | 里程碑 |
|---|---|---|---|
| `Cirrova/Public/CirrovaVehicleComponent.h` | M | 现有配置结构扩展、事件委托、全部新属性/API（输入、拓扑、视觉、遥测、Socket、调试、性能测量）；保持既有字段/函数签名 | M1-M7 |
| `Cirrova/Public/CirrovaVehicleConfig.h` | A | 新 USTRUCT/UENUM：轴配置、轮胎配置、槽位配置、转向曲线点、视觉绑定、部件快照、转向/传动枚举（继承三态等） | M0-M3 |
| `Cirrova/Public/CirrovaVehicleInput.h` | A | 输入值/类型/通道常量/`FCirrovaControlFrame` 相关公开类型（USTRUCT 部分） | M1 |
| `Cirrova/Public/CirrovaInputProducer.h`、`Private/CirrovaInputProducer.cpp` | A | 生产者基类 + 默认/回放/随机实现 | M1 |
| `Cirrova/Public/CirrovaVehicleTelemetry.h` | A | `FCirrovaVehicleTelemetry`（USTRUCT） | M7 |
| `Cirrova/Public/CirrovaVehicleViewInterface.h`、`Private/CirrovaVehicleViewInterface.cpp` | A | 视图接口 + 控制接口 | M7 |
| `Cirrova/Public/CirrovaVehicleSocket.h` | A | `FCirrovaVehicleSocket` | M7 |
| `Cirrova/Public/CirrovaVehicleSoundComponent.h`、`Private/CirrovaVehicleSoundComponent.cpp` | A | 声音组件（基于 `UAudioComponent` 参数接口与 `USoundBase`，不强制 MetasoundEngine 模块） | M7 |
| `Cirrova/Public/CirrovaVehicleWidgetComponent.h`、`Private/CirrovaVehicleWidgetComponent.cpp` | A | 控件组件（UMG 依赖） | M7 |
| `Cirrova/Public/CirrovaIgnitionComponent.h`、`Private/CirrovaIgnitionComponent.cpp` | A | 点火组件 | M7 |
| `Cirrova/Public/CirrovaVehicleAnimation.h`、`Public/CirrovaVehicleAnimationData.h`、`Private/CirrovaVehicleAnimation.cpp` | A | `UCirrovaAnimInstance`/`FCirrovaAnimInstanceProxy`/`FAnimNode_CirrovaVehicle` 与 `FCirrovaBoneAnimation` 快照；计划文件 `CirrovaAnimation.h` 未单列 | M7 |
| `Cirrova/Private/CirrovaVehicleComponent.cpp` | M | 生命周期、构建/重建调用、输入管线、事件、视觉绑定、碰撞抑制、Socket、调试/性能、网络接入 | M1-M7 |
| `Cirrova/Private/CirrovaVehicleRuntime.h` | M | 运行态扩展（计划句柄/稳定键、轮/动力/事件/悬挂/网络状态、输出结构新字段）；保持旧字段访问 | M1-M6 |
| `Cirrova/Private/CirrovaVehicleAsync.h` | M | 异步输入/输出结构扩展、Rewind 选项、回调内部状态（pending 网络状态、resim 缓存等） | M1-M6 |
| `Cirrova/Private/CirrovaVehicleAsync.cpp` | M | 所有 PT 逻辑：轮胎/悬架/转向/制动/动力运行时/模块上下文/地面反力/事件状态/网络状态应用与输出 | M2-M6 |
| `Cirrova/Private/CirrovaWheelFrictionConstraints.h`、`Private/CirrovaWheelFrictionConstraints.cpp` | M | `ForceApplicationPoint`、地面反力输出/字段、必要时扩展设置；保持求解算法结构 | M3 |
| `Cirrova/Private/CirrovaSchedulerSubsystem.h`、`Private/CirrovaSchedulerSubsystem.cpp` | M | 输出记录/插值、时间膨胀/步号输入、网络 InjectInputs/NetDriver、ShowDebug 注册、诊断扩展、释放路径 | M1-M7 |
| `Cirrova/Private/CirrovaModuleAssembly.h`、`Private/CirrovaModuleAssembly.cpp` | M | `FCirrovaModuleAssembly` 编译发布/失败保留旧计划/触发模拟电平/执行器按身份复用；桥接 `FCirrovaModulePlan`（定义于 `Private/CirrovaVehicleRuntime.h`）与修订号 | M1/M5 |
| `Cirrova/Private/CirrovaTopologyBuilder.h`、`Private/CirrovaTopologyBuilder.cpp` | 计划文件未单列 | 实际拓扑构建在 `CirrovaVehicleComponent.cpp::BuildRuntime/BuildTopology/TryRebuildTopology`（配置 `FCirrovaWheelConfig/FCirrovaAxleConfig` → 端口图/编译计划），配合 `Private/CirrovaModuleAssembly.*` 与 `Private/CirrovaVehicleRuntime.h` | M0/M2/M5 |
| `Cirrova/Private/CirrovaRuntimePlan.h` | 计划文件未单列 | 计划结构 `FCirrovaModulePlan` 位于 `Private/CirrovaVehicleRuntime.h`；稳定键/状态迁移由 `CirrovaVehicleComponent.cpp`（`CaptureWheelCarryStates/RestoreWheelCarryStates/WheelRecycleStates`）与 `CirrovaVehicleRuntime.h` 承载 | M1/M5 |
| `Cirrova/Private/CirrovaDrivetrainRuntime.h`、`Private/CirrovaDrivetrainRuntime.cpp` | A | 变速箱/原动机运行时状态机与注入逻辑（供 async 调用） | M2 |
| `Cirrova/Public/CirrovaNetworkPhysics.h`、`Private/CirrovaNetworkPhysics.cpp` | A | 网络输入/状态 USTRUCT/StructOps NetSerialize（含 delta/校验/比较/插值/合并/衰减）、记录布局、`FCirrovaNetworkBridge`（输入/状态镜像与待处理槽）、`FCirrovaStateSnapshot`；NetToken/Iris 压缩未实现 | M6 |
| `Cirrova/Public/CirrovaClusterUnionPartTracker.h`、`Private/CirrovaClusterUnionPartTracker.cpp` | A | 可选 Cluster Union 部件快照追踪器（监听部件增删/标签前缀映射/`ApplyPendingParts`/`EndPlay` 解绑） | M5 |
| `Cirrova/Private/CirrovaVehicleDebug.h`、`Private/CirrovaVehicleDebug.cpp` | 计划文件未单列 | 实际拆分：`Private/CirrovaVehicleAsync.cpp`（调试/重演 CVar）、`Private/CirrovaVehicleComponent.cpp`（`DrawWheelDebug/GetWheelDebugText/LogDebugSnapshot`）、`Private/CirrovaSchedulerSubsystem.*`（`OnShowDebugInfo`） | M7 |
| `Cirrova/Private/CirrovaVisualAnimation.h`、`Private/CirrovaVisualAnimation.cpp` | 计划文件未单列 | 实际落于 `Public/CirrovaVehicleConfig.h`（`FCirrovaVisualBinding`）与 `Private/CirrovaVehicleComponent.cpp`（`ApplyVisualBindings/RebuildVisualBindingRuntimes/ApplyCollisionSuppression/UpdateVisualAnimations`）+ `Public/CirrovaVehicleAnimation.h` | M5/M7 |
| `Cirrova/Public/CirrovaControlGraph.h`、`Private/CirrovaControlGraph.cpp` | M | 输入集合扩展（Clutch/Boost/Pitch/Roll/Yaw/Reverse 等）、输出模拟值通道 | M1 |
| `Cirrova/Public/CirrovaDiagnostics.h`、`Private/CirrovaDiagnostics.cpp` | M | 阶段耗时/网络诊断/扩展查询 | M6/M7 |
| `Cirrova/Public/CirrovaTypes.h` | M | 新公共枚举/别名（若不放 Config 头） | M0 |
| `Cirrova/Public/CirrovaLog.h`、`Private/CirrovaLog.cpp` | M | 如需独立日志类别（`LogCirrovaNet`/`LogCirrovaAnim`）或保持 `LogCirrova` | M7 |
| `Cirrova/Public/CirrovaOutputRecord.h` | A | 输出插值 Alpha 纯函数（`ComputeInterpolationAlpha`）；原始/插值分流由调度器与组件实现 | M1 |
| `Cirrova/Cirrova.Build.cs` | M | 已加 `UMG`/`Slate`/`SlateCore`（Widget 组件）与 Chaos/PhysicsCore/EnhancedInput；未加 `NetCore`/`SetupIrisSupport`（NetToken/Iris 未实现），未加 Metasound/AudioExtensions；AnimInstance/AnimNode 使用 Engine 模块（未单列 AnimGraphRuntime 依赖） | M6/M7 |
| `Cirrova.uplugin` | 可能 M | 仅当新增插件依赖需要声明（预计无需新增） | — |

### 3.4 CirrovaModules

| 文件 | 动作 | 内容 | 里程碑 |
|---|---|---|---|
| `CirrovaModules/Public/CirrovaModule.h` | M | 上下文扩展（控制/模拟触发/速度/空气密度/重力）、执行器动画状态输出 | M4 |
| `CirrovaModules/Public/CirrovaModuleConfig.h` | 可能 M | 仅需时增加模块配置字段（保持 JSON 兼容）；优先复用参数 schema | M4 |
| `CirrovaModules/Public/CirrovaModuleRegistry.h` | 可能 M | 若需要参数枚举/类型说明（本计划保持 float-only，预计不改） | M4 |
| `CirrovaModules/Private/CirrovaAerofoilModule.h`、`Private/CirrovaAerofoilModule.cpp` | A | 内置翼面模块（已实现，GraphTypeId=6，参数 schema 注册） | M4 |
| `CirrovaModules/Private/CirrovaThrusterModule.cpp` | M | 模拟油门/Boost/矢量转向/最大速度/动画参数与逻辑 | M4 |
| `CirrovaModules/Private/CirrovaModulesModule.cpp` | M | 启动注册 Aerofoil 与内置模块 | M4 |
| 其它模块源文件（Balloon/Umbrella/Firework/Propeller） | 可能 M | 仅适配上下文接口签名/获取模拟触发级别（保持行为） | M4 |
| `CirrovaModules/CirrovaModules.Build.cs` | M | 已增加 `CirrovaEngine` 依赖（Aerofoil/纯模型共享；`CirrovaEngine` 仍保持无 UE 依赖） | M4 |

### 3.5 CirrovaTests

> 实施状态：原计划按子系统拆分的 `CirrovaTestScenarioInput/Drivetrain2/Wheel2/Aero/Topology/Presentation` 等文件未单独创建，实际按下面文件落地；场景注册以 `CirrovaTestScenarios.cpp::GetScenarioNames` 为准（T0-T25、T27-T31、T33-T36、T40-T82 + CORE；T81/T82 新增）。

| 文件 | 动作 | 内容 | 里程碑 |
|---|---|---|---|
| `CirrovaTests/Private/CirrovaContainerSelfTests.h/.cpp` | M | CORE 容器/纯模型/序列化/输出记录/配置校验自检 | M0-M7 |
| `CirrovaTests/Private/CirrovaTestScenarioCore.cpp` | A | `CORE` 场景工厂（`CreateCoreSelfTestScenario`） | M0 |
| `CirrovaTests/Private/CirrovaTestHarness.h/.cpp` | M | 载具/静态地面/动态箱体生成、采样、CSV/JSON 报告、诊断辅助 | M0-M7 |
| `CirrovaTests/Private/CirrovaTestVehicle.h/.cpp` | M | Setup 新字段（发动机/电机/轴/轮胎/转向/视觉/Cluster Union 等）、输入/事件辅助 | M0-M7 |
| `CirrovaTests/Private/CirrovaTestSupport.h` | M | 统计/断言/曲线对比辅助 | M0-M7 |
| `CirrovaTests/Private/CirrovaTestGround.h/.cpp` | M | `ACirrovaTestGround` 与动态箱体 `ACirrovaTestDynamicBox` | M0-M7 |
| `CirrovaTests/Private/CirrovaTestWorldSubsystem.h/.cpp` | M | 命令行解析、固定 60Hz 逻辑帧率、场景队列、报告与退出 | 全程 |
| `CirrovaTests/Private/CirrovaTestScenarios.h/.cpp` | M | 工厂与注册表（`GetScenarioNames` 注册 T0-T82 与 CORE，T26/T32 空缺） | 各阶段 |
| `CirrovaTests/Private/CirrovaTestScenarioExtended.cpp` | A | T40-T57、T60、T63、T65、T66/T71、T74-T76、T78 | M1-M7 |
| `CirrovaTests/Private/CirrovaTestScenarioExtended2.cpp` | A | T62、T72、T73、T77、T79 | M5-M7 |
| `CirrovaTests/Private/CirrovaTestScenarioModulesExtended.cpp` | A | T58、T59、T61 | M4 |
| `CirrovaTests/Private/CirrovaTestScenarioNetwork.cpp` | A | T67、T80（序列化/fuzz/语义/记录字段覆盖） | M6 |
| `CirrovaTests/Private/CirrovaTestScenarioNetworkRuntime.cpp` | A | T68、T69、T70 | M6 |
| `CirrovaTests/Private/CirrovaTestScenarioCluster.cpp` | A | T64（Cluster Union 根、静态/动态地面与 Cluster Union 地面回退） | M5 |
| `CirrovaTests/Private/CirrovaTestScenarioRaycast.cpp` | A | T81（重演射线缓存命中/动态地面失效/CVar 关闭回退） | M6 |
| `CirrovaTests/Private/CirrovaTestScenarioTracker.cpp` | A | T82（Cluster Union 部件追踪器事件/前缀标签映射/ApplyPendingParts/EndPlay） | M5 |
| 既有场景文件（Static/Slope/Drivetrain/Suspension/Braking/Fallback/Driving/Modules/ModuleEdit/ModuleGraph/ModuleSchema/Distributed/Propeller/ControlGraph/ControlGraph2） | M | 旧集合 T0-T36 回归覆盖 | 基线 |
| `CirrovaTests/CirrovaTests.Build.cs` | — | 依赖 Core/CoreUObject/Engine/Cirrova/CirrovaModules/CirrovaContainer/CirrovaEngine + Json/PhysicsCore/Chaos（未加 UMG/Slate/AnimGraphRuntime） | M7 |

### 3.6 文档

| 文件 | 动作 | 内容 |
|---|---|---|
| `Plugins/Cirrova/Docs/Plans/*.md` | A | 本计划 7 份文档 |
| `Plugins/Cirrova/README.md`、`README.zh-CN.md` | M | Features/Behavior/Limitations 更新（新能力、仍有限制、测试入口、网络要求）；移除已完成限制 |
| `Plugins/Cirrova/Docs/vehicle-physics-routes.md` | 可选 M | 仅在实现影响路线对照结论时更新；否则保持 |

### 3.7 明确不新增/不修改项

- 不新增组件层级拓扑、不新增 GeometryCollection/SimCollection、不引入 `FSimModuleTree`、不新增传统 RPC 复制类；
- 不改变 `CirrovaContainer` 的纯 C++/无 UE 依赖属性；
- 不改变 `CirrovaEngine` 的无 UE 依赖属性；
- 不删除或重命名现有公开文件/属性（除文档标注废弃但不移除）。

---

## 4. 测试场景矩阵（新增）

> 场景编号沿用 `T<n>` 并用 `CirrovaTest=ALL` 自动注册；实际注册集合为 T0-T25、T27-T31、T33-T36 与 T40-T82（共 78 个自动化场景）+ `CORE`（T26/T32 故意空缺，不分配新用途；T81/T82 为新增）。阈值与指标按实测基线在 `06` 文档记录；下表给出必须验证的行为与边界。每个场景在 `CirrovaTestScenarios.cpp` 的 `GetScenarioNames` 列表与工厂注册；实际覆盖以 `CirrovaTests` 源码与 06 §9 为准，表中部分条目含手工或未单独断言说明。

| 编号 | 主题 | 关键输入/操作 | 必须通过的判定（摘要） | 里程碑 |
|---|---|---|---|---|
| T40 | 输入管线/闸门/命名通道 | 旧 setter、命名通道 Bool/Int/Axis1D/2D/3D、缓冲动作 Override/Combine/Average、生产者切换、逐通道禁用、量化/平滑、配置比较（改类型/标志触发重建） | 旧接口等价；禁用通道压中性；自定义通道送达模块/控制图；量化值符合步长；平滑升降速率符合配置；仅改类型/标志会重建输入容器 | M1 |
| T41 | 确定性回放/录制 | 同输入序列双载具/双运行；回放生产者循环/单次与 PT 按步索引；随机生产者固定种子；录制最终帧 | 两次运行最终状态在容差内一致；回放按帧 1:1 复现；无全局随机影响 | M1 |
| T42 | 输出记录/插值 | 多子步/多输出时间戳；无下一输出/仅一帧输出；Alpha 计算（分母 0） | CORE 校验 Alpha/时间戳；GT `WheelStates` 为最新原始输出、`InterpolatedWheels` 独立；无未初始化/跳变；事件不重复 | M1 |
| T43 | 电机 | 纯电载具直线加速；不同转速区间；MaxRPM=0 非法/边界 | 曲线 `(1-0.5(1-2r)^2)*clamp((1-r)/0.1,0,1)` 在 0/0.5/0.9/1.0 处符合；MaxRPM 断油；无发动机怠速蠕行；MaxRPM=0 不除零 | M2 |
| T44 | 离合器 | 默认 Clutch=0 接合；踩下/松开离合、空挡、挂挡滑摩、NaN 输入 | 默认能驱动；分离时引擎自由变化且车辆不动；接合起步；空挡接合不驱动车轮；输出接合量/滑摩；非有限输入按中性 0 | M2 |
| T45 | 自动变速箱 | 油门起步、Reverse 输入切换方向、升挡/降挡、滞后、换挡时间、制动可选倒挡、空挡请求、动态换挡点随 MaxRPM 改变、首次事件基准 | 起步从空挡进入 1 挡；挡位顺序/阈值符合计算；过渡期驱动力中断；事件不含空挡过渡、首次非空挡不广播；换挡点随参数改变；Reverse 输入经空挡切方向 | M2 |
| T46 | 手动变速箱/倒挡/换挡时间 | `SetGear(-1)`（绕开旧 SetInputs 的 Max(Gear,0) 钳制）、`SetGearInput` 逐挡、越界、`ResetTransmissionToNeutral`、GearChangeTime>0 | 倒挡行驶方向正确；逐挡请求收敛；空挡复位切断驱动；越界钳制；换挡耗时期间无驱动扭矩 | M2 |
| T47 | 差速/限滑/驱动布局 | 旧 FWD/RWD/AWD；显式 `Axles` 配置（`DifferentialMaxTorque/AxleInertia/TorqueWeight`）；前后权重；LSD 开/关；多轴下扭矩矢量 | 旧布局数值与旧场景一致；AWD 权重改变前后轴驱动力分配；LSD 限制轮速差；无驱动轴自由滚动；扭矩矢量作用于任意驱动轮 | M2 |
| T48 | 发动机运行态 | 怠速蠕行、制动/手刹/转向取消蠕行；油门自由升/降速率；软限速/超速（显式启用）；硬钳制开关；空挡 vs 挂挡低于怠速；EngineEnabled=false | 挂挡松刹车从怠速蠕动；制动/手刹/空挡停蠕行；自由转速变化率不超限；启用时软限速/超速制动/硬钳制生效且默认不改变旧数值；接合可被拖低于怠速；EngineEnabled=false 无任何驱动/蠕行扭矩 | M2 |
| T49 | 传动效率 | eff=1 vs eff=0.8 同条件加速/滑行；空挡/换挡过渡/离合分离；eff=1 值等于旧行为 | 效率降低驱动加速变慢且不反向；反拖相应减弱；空挡/过渡/分离无补偿；eff=1 与旧结果等价 | M2 |
| T50 | 轮胎曲线/打滑衰减/侧滑角限幅 | 有/无侧滑图急转；SlipAngleLimit 小值；SlipModifier 0.9/0.8/0/1 对比；Fx 需求公式；非法曲线 | 侧向力按曲线平台/衰减；限幅生效；SlipModifier<1 降低滑动时抓地（0 时饱和力为 0，1 不衰减）；默认配置与旧测试一致；乱序/重复曲线配置拒绝 | M3 |
| T51 | 转向动力学 | 阶跃转向；SingleAngle/AngleRatio/Ackermann；车速曲线；回正增益；重建；旧兼容模式（未配新速率/回正） | 新模式下转角按升降速率逼近（`abs(target)>abs(current)` 升速）；内轮/阿克曼关系正确；高速倍率衰减；回正降低转角；重建沿用旧转角；旧模式与 T19/T21 一致 | M3 |
| T52 | 逐轮制动/辅助/自动手刹 | 单轮制动不对称、逐轮手刹、自动手刹斜坡驻车（前进/倒车）、逐轮 ABS/TCS 开关（TCS 参与检测）、手刹与 ABS 组合 | 单轮制动产生预期偏航；自动手刹绝对车速、油门/制动/手刹复归即释放；手刹不受 ABS 调制；实际 T52 自动化覆盖自动手刹静止/释放与逐轮制动容量，逐轮 ABS/TCS 三态开关/手刹与 ABS 组合待补场景 | M3 |
| T53 | 轴向/反转/力偏移/最大转速 | AxisType=Y、ReverseDirection、ForceOffset、`MaxRotationVelocityRadPerSec` 小于/大于/等于动力链折算上限、双 0 | 轴向/反转产生符合定义的滚动与力方向；力偏移在加速/制动下产生偏航力矩；有效上限 = 非零上限的较小者，双 0 不限 | M3 |
| T54 | 车轮事件与轮角 | 落地/离地、催油打滑/恢复（stopRatio=0 与 >0 两种）、急刹触底/锁止、连续滚动、首帧基准、重建新增轮 | 逐轮触地事件首帧按定义、后续翻转一次；滑移事件带滞回且 stopRatio=0 时可停止；触底上升沿一次（容差 0.005m）；锁止事件；轮角增量≈ω·dt；整合落地事件不回归 | M3 |
| T55 | 悬架力效应/时间膨胀/探测配置 | SuspensionForceEffect=0/1；忽略地面 Actor；低时间膨胀（0.5/1/2）下落；默认地面摩擦；忽略集合含 Owner 与销毁对象 | 力效应为 0 无抓地、为 1 正常且 `NormalLoad` 输出物理值；实际 T55 自动化覆盖力效应并调用忽略 Actor 配置；忽略 Actor 不接触/默认摩擦/低时间膨胀补偿断言待补 | M3 |
| T56 | 碰撞抑制/地面反力 | 带碰撞的视觉车轮组件（绑定）；共享组件；开关抑制；外部恢复碰撞后周期重放；EndPlay/轮移除/组件销毁；动态箱体地面 + 静态地面 + 自车 | 视觉车轮碰撞体不形成第二支撑且悬挂射线不命中自身；EndPlay/移除后恢复原始碰撞/模拟；共享组件引用计数正确；外部恢复被重放抑制；实际 T56 自动化覆盖视觉碰撞抑制/外部恢复重放/移除绑定恢复（同时启用地面反力开关）；仅动态地面反力数值/静态无效果/自车排除/1 步延迟待补断言 | M3/M5 |
| T57 | 拓扑通用性/校验 | 2 轮、6 轮 3 轴、混合驱动；旧 FWD/RWD/AWD；无效配置（空齿比、非法行程、负半径、重复 StableId、非法 AxleIndex、斜线曲线、负权重等）；M5 阶段重跑重建/状态延续 | M2：合法拓扑构建并驱动、旧 4 轮一致、非法配置被拒绝且旧计划保留；M5：重建后拓扑与状态保持规则通过 | M2/M5 |
| T58 | 翼面 | 固定翼/机翼/方向舵/升降舵；速度扫描；失速；控制输入；ChordM/升力中心偏移；AlwaysActive/Trigger 模拟电平/零面积 | 升力随速度²增长；超失速降低；控制面影响升力/阻力；阻力随攻角增大；升力中心偏移产生附加力矩；动画输出偏转；触发门控为线性倍率 | M4 |
| T59 | 推进器增强 | MaxThrustN+UseThrottle 油门/Boost/矢量/最大速度；旧 ThrustN（UseThrottle=0）与旧触发阈值 0.5；非法参数 | 推力随油门线性、Gate 乘子、Boost 增益、矢量改变施力方向、最大速度衰减；旧触发定力行为不变 | M4 |
| T60 | 底盘气动/角阻尼 | X/Y 轴倍率不对称；AeroAngularDamping；AeroMinSpeed；密度变化；物理体阻尼覆盖 | 阻力分量按倍率缩放；角阻尼衰减角速度；速度≤AeroMinSpeed(1.0) 无力；实际 T60 自动化覆盖 X 轴倍率/最低速度/角阻尼衰减；密度变化与物理体阻尼覆盖（A4）无专用断言/待补 | M4 |
| T61 | 模块上下文/动画/预算 | 模拟触发电平 0.2/0.5/0.8/NaN；旧模块 `bTriggered` 语义；模块动画输出；命令超预算 | 0.8 触发旧模块、0.2 不触发；新模块读浮点电平；动画输出可达 GT；超预算标志置位且不崩溃 | M4 |
| T62 | 物理状态生命周期 | 销毁/重建物理状态（ShouldCreatePhysicsState=true）；BeginPlay 前/后初始化顺序；EndPlay；重复注册保护；根/调度器未就绪延迟重试；外部代理覆盖与状态变更事件 | 销毁后约束/约束槽/缓存清理；重建后可再次模拟；无崩溃/重复注册；实际 T62 自动化覆盖 ShouldCreatePhysicsState=true/销毁清理/重建；初始化顺序、EndPlay、未就绪延迟重试与外部代理覆盖断言待补（T70 补重复重建幂等） | M5 |
| T63 | 动态拓扑重建 | `SetWheelEnabled`、`TryRebuildTopology`（增删轮/改驱动/换胎槽位）；无效候选；重建期间行驶；移除后加回同 StableId；防倾杆重映射；重挂/限速补丁 | 输出轮数/拓扑同步；状态按 StableId 保留（含回收表恢复与事件基准重置）；无效候选保留旧计划/修订不变；防倾杆按 StableId 重映射；事件正确；无抖动崩溃 | M5 |
| T64 | Cluster Union 根 | 复合底盘（UClusterUnionComponent 物理根，测试夹具创建）驱动；悬挂/轮胎约束；静态单粒子地面、动态盒体单粒子地面与 Cluster Union 地面（非单粒子代理） | 根粒子解析成功；悬挂约束与轮胎约束正常；粒子重建/身份变化后约束重绑；Cluster Union 地面显式断言回退射线弹簧（`bGroundProxyUnsupported`/无原生约束/告警） | M5 |
| T65 | 部件快照 | `TryApplyParts` 移除/添加轮部件；初始空快照幂等；全部移除解体；重组；轮位匹配；同 StableId 状态延续 | 移除后拓扑更新；空快照在已有模块时清空、初始空快照无操作；重新添加恢复；状态按稳定键延续；配置注入正确 | M5 |
| T66 | 视觉基准/重建不漂移/离地伸张 | 绑定视觉组件并播放动画（含悬挂离地伸张）；连续多次重建；绑定移除/组件销毁；碰撞抑制交互 | 静止基准不随动画/重建累积漂移；离地视觉按最大行程伸张、落地回落；绑定移除/清理正确；碰撞抑制与动画共用绑定一致 | M5/M7 |
| T67 | 网络序列化/语义/fuzz | 完整/delta 往返；CompareData/ValidateData/InterpolateData/MergeData/DecayData；截断、超限计数、负索引、重复/乱序键、NaN、长度不一致、协议/布局/记录版本不符 | 合法数据往返一致；非法输入安全失败且不改状态；语义函数结果符合 04 §3；协议拒绝整包、记录级跳过不匹配项 | M6 |
| T68 | 回放/快照/重演确定性 | 录制/重放；`FCirrovaStateSnapshot` 保存/恢复；恢复后同输入重跑；状态覆盖清单（含离合/TCS/bAutoShiftArmed/轮角/转向/ABS/原动机/脉冲/事件基准） | 轨迹与状态在容差内一致；状态记录完整覆盖所有可积分状态；非法协议快照被拒绝 | M6 |
| T69 | 网络状态布局/拓扑重建 | 重建后新帧记录键/布局；旧的未知记录/版本不符跳过；部分应用保护；LayoutHash/协议版本 | 记录映射稳定；不修改引擎内部历史；未知/不匹配记录跳过并计数；非法记录不影响有效记录/不半写 | M6 |
| T70 | 网络集成（单进程） | 预测开关关闭路径；网络组件运行时创建/注册/复用；数据历史创建/移除；本地控制优先级（SimulatedProxy/override/组件判定）；重复注册 | 关闭预测零开销/不创建网络组件；SimulatedProxy 强制非本地；本地控制优先级符合 04 §4.2；网络组件生命周期幂等 | M6 |
| T71 | 非骨骼动画 | 视觉组件绑定、轮滚动/转向/悬架（含离地）/模块动画、插值、禁用、重建 | 视觉组件变换按输出变化且不修改物理组件；插值平滑；禁用后不动；重建不漂移 | M7 |
| T72 | 声音组件（逻辑） | 引用缺失静默；订阅事件；参数差异推送计数（测试 seam）；EndPlay 解绑；碰撞阈值 | 参数仅在变化时推送；事件触发对应参数/触发调用；EndPlay 解绑；引用缺失不崩溃 | M7 |
| T73 | 遥测/视图/Widget | 遥测字段对照实际状态（含 ClutchEngagement/TCSModulation）；视图回调刷新；事件转发；无载具无效遥测 | 字段一致且有限；实际 T73 自动化覆盖遥测字段/插值与组件 getter 一致性；视图回调/事件转发/Widget 视口/无载具场景需手工 M-5/待补 | M7 |
| T74 | 点火组件 | Start/Cancel/Shutdown/重复调用；油门+EngineEnabled 闸门；Off 无蠕行；EndPlay 恢复本组件施加的闸门；OnRep 旧值；客户端请求 RPC | 状态机迁移正确、幂等；Off/Igniting 无驱动/蠕行；Running 放行；实际 T74 自动化覆盖状态机/熄火与油门+EngineEnabled 闸门；EndPlay 恢复/客户端请求 RPC/OnRep 前值需手工 M-7 或待补 | M7 |
| T75 | Socket | 本地列表 Socket/根组件 Socket/同名冲突/世界变换/未知名称/不支持空间 | 列表优先覆盖根；变换正确；未知返回 false 不崩溃 | M7 |
| T76 | 性能测量 | 纯逻辑 0-30/0-60/1/4 英里/30-0/60-0 与重置；组件按物理 dt 更新、多子步 | 阈值计时/完成状态正确；重置清零；非有限速度不破坏；使用物理 dt 而非渲染 dt | M7 |
| T77 | 诊断/调试 | 诊断计数（含重演/序列化失败计数）/耗时接口；LogDebugSnapshot；CVar 默认关闭 | 返回值有限/合理；默认无噪声；无空指针访问 | M7 |
| T78 | 配置全字段非法扫描 | 对所有新增/既有字段注入 NaN/Inf/越界/非法组合（线程/传动/悬挂/轮胎/转向/气动/模块/视觉/Socket 等） | 配置校验统一返回可读错误且不构建计划；运行时非法输入被清洗；实际 T78 自动化覆盖发动机/效率/齿比/软限带宽/悬挂行程/SlipModifier/滑移停止角/转向比/主减速/滑移曲线等关键字段（10 项以上拒绝），其余字段扫描可扩展 | CORE/M0-M7 |
| T79 | 多子步/脉冲消费/固定步 | 启用多物理子步：ChangeUp/ChangeDown/NeutralReset 脉冲仅首个消费子步生效；固定步长下录制回放 | 多子步不重复换挡；固定步回放一致；`ClearAfterConsumed` 状态可在状态记录中恢复 | M1/M6 |
| T80 | 网络数据函数语义 | `ValidateData` 清洗、`CompareData` 触发阈值、`DecayData` 衰减、`MergeData` 平均/OR、记录字段完整性 | 每项函数按 04 §3 输出确定结果；记录字段覆盖 04 §3.3 清单 | M6 |
| T81 | 重演射线缓存 | 静态单粒子地面与动态盒体地面载具；`Cirrova.Net.DebugForceResimulating=1` 强制重演；`Cirrova.Net.ResimRaycastCache=0` 关闭缓存 | 静态地面重演帧命中缓存平面计数增长；动态地面触发失效计数且重演帧不命中、走完整查询回退；重演结束后接触/遥测恢复；关闭 CVar 后静态命中为 0 且未命中增长 | M6 |
| T82 | Cluster Union 部件追踪器 | `UCirrovaClusterUnionPartTracker` 监听 `OnComponentAddedNativeEvent/OnComponentRemovedNativeEvent`；`Cirrova.PartId.<id>` 标签/名称前缀映射；`ApplyPendingParts` 成功/失败；`EndPlay` 解绑 | 事件置脏、轮部件前缀/标签映射与 StableId 解析正确；成功应用清 dirty 与计数；失败保留 dirty/错误信息；`EndPlay` 解绑后不再响应 | M5 |

### 4.1 CORE 自检新增项（摘要）

- 容器：
  - `FMotor` 曲线（0/0.5/0.9/1.0/MaxRPM=0）、`FGearbox` 有符号齿比/主减速比、`FDifferential` 权重约束（含权重和/非法回退）；
  - 最大角速度钳制（含比值折算与共享刚体取最小）、`WriteOmega`、`AddTorque/WriteTorque` 合成顺序、零惯量体、比值不一致回路、载荷按键迁移（先校验后写）；
  - 传动效率 eff=1 等价旧结果 / eff<1 补偿扭矩方向与边界；
- 引擎纯模型：
  - 换挡点计算器边界（RPM 区间异常/空/乱序/单挡/倒挡/最大步长）、侧滑图/限幅/SlipModifier 数学、Fx 需求公式、转向几何/速率/回正/速度曲线、翼面/推进器公式（与解析解对照）、性能测量；
- 输出记录：
  - Alpha 时间戳/分母 0/无下一输出/多步时间戳；
- 序列化：
  - 输入/状态往返/delta/fuzz（T67/T80）；
- 其他：
  - 遥测/事件阈值逻辑（纯状态机可测部分）、点火状态机（抽纯逻辑）、Socket 变换计算、输出记录/配置校验纯函数。

### 4.2 测试辅助能力（Harness 扩展，落地清单）

> 实施状态：以下为计划清单，实际夹具以 `CirrovaTestHarness.*`/`CirrovaTestVehicle.*`/`CirrovaTestGround.*` 为准：动态箱体为 `ACirrovaTestDynamicBox` + `SpawnDynamicBox`；视觉绑定组件在各场景内创建 `UBoxComponent`（无独立 `SpawnVisualWheel`）；事件通过原生委托 `AddLambda` 计数（无 `FCirrovaTestEventLog` 类）；音频/Widget 场景直接 `NewObject<UAudioComponent>`/构造，无独立夹具工厂；固定帧率由 `UCirrovaTestWorldSubsystem::OnWorldBeginPlay` 强制执行 60Hz，多子步场景（T79）通过 `UPhysicsSettings` 临时设置并举 `RestoreSubstepping` 恢复。

- 新增/扩展测试夹具（`CirrovaTestHarness`、`CirrovaTestVehicle`、`CirrovaTestGround` 或新测试文件）：
  - `ACirrovaTestVehicle` 新 Setup 字段：`bUseMotor`/电机参数、`TransmissionType`/前进/倒挡齿比/主减速/换挡时间/滞后/效率、离合参数、轴配置数组、逐轮配置、轮胎滑移图、转向设置、自动手刹、逐轮制动/辅助、视觉绑定、翼面/推进器模块参数、忽略 Actor、`bUseClusterUnionRoot`（测试用 `UClusterUnionComponent` 物理根，子件为盒体）、`bOverrideBodyDamping` 等。
  - `SpawnDynamicGround` / `SpawnDynamicBox`：可模拟物理、可设质量/摩擦材质/初速度的动态箱体（现有 `ACirrovaTestGround` 是 Static、无 Tick，不能直接用于 T56；新增动态模式或独立 Actor）。
  - `SpawnVisualWheel`：在测试 Actor 上生成可绑定视觉组件（无碰撞/带碰撞两种），可查询其相对变换与碰撞状态用于 T56/T66/T71。
  - `SpawnTestAudioComponent`：`UAudioComponent` 子对象（或带计数 seam 的测试声音组件子类），不依赖音频设备输出仍可验证参数/触发调用计数（T72）；音频组件不可用时该场景降级为手工 M-6。
  - 本地玩家/Widget 夹具：测试用 `APlayerController`/Actor 或直接构造 View 接口测试 UObject，验证 `OnRefresh/OnVehicleChanged/事件转发` 与本地玩家解析（T73）；完整视口创建归手工 M-5。
  - `SetInputsEx`：支持离合、Boost、Pitch/Roll/Yaw、EngineEnabled、Reverse、命名通道、控制闸门、`SetGearInput/ResetNeutral`；**不使用旧 `SetInputs` 的 `Max(Gear,0)` 钳制**（旧 API 保持兼容供旧场景）。
  - 原生事件监听：组件事件改为原生 C++ 多播委托（`AddLambda`/对象绑定）供非 UObject 场景捕获；动态委托同步广播供蓝图路径；`FCirrovaTestEventLog` 记录带时间戳事件序列（T54/T63/T74）。
  - 固定步长/多子步：M0 确认可用的无头运行参数（项目物理设置/控制台 CVar；若引擎不支持运行时切换则使用项目配置 + 独立测试 map/命令行），提供 `SetFixedStepSeconds/SetSubstepCount` 或等效测试辅助；测试场景以物理步/模拟时间为基准（当前 `FCirrovaTestScenario::Tick` 为渲染帧时间，事件/多子步断言需读输出时间戳/物理 elapsed）。
  - 采样扩展：`FCirrovaTestVehicleSample` 或独立 helper 采集 `GetVehicleTelemetry()`、新遥测字段、模块输出/动画状态、视觉组件变换、点火星状态；`CirrovaTestSupport.h` 增加曲线/解析对比与事件计数断言。
- 状态快照/回放：`TrySaveStateSnapshot/TryRestoreStateSnapshot` 与 `StartInputRecording/StartPlayback` 在 harness 中的录制/重放封装；`FCirrovaTestHarness::Tick` 保持渲染帧采样不变，确定性测试使用固定物理步与模拟时间比较。

### 4.3 构建与测试命令（基线工具链）

在 `D:\UnrealProjects\CirrovaExample` 下：

```bat
:: 编译 Editor 目标（Development）
"C:\Users\TrifingZW\Epic Games\UE_5.9\Engine\Build\BatchFiles\Build.bat" ^
  CirrovaExampleEditor Win64 Development ^
  -Project="D:\UnrealProjects\CirrovaExample\CirrovaExample.uproject" ^
  -WaitMutex

:: 无头运行自动化场景（示例；具体 Project 地图/参数以实测为准）
"C:\Users\TrifingZW\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe" ^
  "D:\UnrealProjects\CirrovaExample\CirrovaExample.uproject" ^
  /Engine/Maps/Templates/OpenWorld -game -nullrhi -nosplash ^
  -ExecCmds="t.MaxFPS 60" -CirrovaTest=ALL -CirrovaTestExit=1 ^
  -CirrovaTestOut="D:\UnrealProjects\CirrovaExample\Saved\CirrovaTests\run"
```

说明：
- `UCirrovaTestWorldSubsystem` 仅在 `-CirrovaTest=` 非空时创建；有物理场景的游戏世界会实际执行物理。`-CirrovaTest=ALL` 展开 `GetScenarioNames`（T0-T25、T27-T31、T33-T36、T40-T82 + CORE，共 78 个场景 + CORE）。
- 测试运行器在场景运行期间由 `UCirrovaTestWorldSubsystem::OnWorldBeginPlay` 强制 `GEngine->bUseFixedFrameRate=true`、`FixedFrameRate=60`（`Deinitialize` 恢复），避免帧毛刺改变物理步长；`-ExecCmds="t.MaxFPS 60"` 仍建议保留（见 `06` §9.1）。
- 若 `-game -nullrhi` 无法驱动地图，则使用项目实际测试地图/启动方式；实际可用命令与运行结果记录在 `06` §9.1。
- 运行结果查看 `-CirrovaTestOut` 目录的报告/CSV 与日志中 `Cirrova 测试：... PASS/FAIL`。
- 增量子集：`-CirrovaTest=T40,T41,CORE`（顺序执行，逗号分隔；名称大写）。
- 编译验证至少包括 `CirrovaExampleEditor Win64 Development`；若可行加 `-ModuleWithSuffix` 或 Shipping 编译检查（受插件私有 Chaos 头条件编译限制，按现有工程构型范围）。

## 5. 验收标准与风险

### 5.1 阶段验收（Definition of Done）

1. 编译通过（UE 5.9 Win64 Development，Editor 目标），无新增警告错误（既有告警除外）。
2. 受影响的旧场景 + 新增场景全部通过；CORE 通过（自动化覆盖范围见 §4 与 06 §9；§6 手工项仍待验，不计入自动化通过）。
3. 无新增未处理边界/线程问题（对照 01、02 的边界表逐项勾选）。
4. 文档/注释符合项目规范（中文注释风格、无冗余元注释）；新公共 API 有文档注释。
5. 性能不明显退化（物理步耗时增幅 < 10% 或记录原因；默认关闭的新特性零开销）。

### 5.2 关键风险与缓解

| 风险 | 影响 | 缓解 |
|---|---|---|
| 传动效率采用近似补偿模型 | 与真实热力学有差异但可控 | 已定案为原动机轴补偿扭矩（02 §3.5），CORE 验证 eff=1 等价与 eff<1 方向；文档明确近似性质；默认 eff=1 保旧 |
| 1D `WriteTorque` 覆盖写与新注入冲突 | 多子系统互相覆盖 | 新增 `AddTorque` 累加接口并审计全部调用点，统一写入顺序（M2-2b）；旧 `WriteTorque` 语义不变 |
| 改变 1D 求解器惯量归属/权重/钳制影响旧场景 | 旧测试数值回归 | 默认参数走原算法分支；逐步开关；旧测试逐项对比 |
| 轮胎新特性与旧参数组合改变抓地 | 旧场景失败 | 新字段默认保持旧公式恒等（空曲线、limit=0、modifier=1）；单测对照 |
| 输出插值破坏旧测试的 GT 遥测 | 所有场景断言 | `WheelStates` 保持最新原始；插值数据单独存放；事件基于原始；提供兼容开关 |
| 物理状态生命周期迁移与现有 BeginPlay 路径重复注册 | 载具失效/重复模拟 | **必须覆写 `ShouldCreatePhysicsState()` 返回 true**；OnCreate 幂等初始化并在根/调度器未就绪时延迟重试；BeginPlay 仅配置校验/幂等初始化；T62 覆盖；M0-6 编译探针确认顺序 |
| Cluster Union 物理对象/约束 API 在 UE 5.9 的具体可用性 | M5/M6 阻塞 | M0 做编译探针验证 `CreateSuspension`/`SetSuspensionTarget`/ClusterUnion 粒子解析 API；不可用则按轮明确回退弹簧力并在文档声明能力差距 |
| 网络预测引擎接口复杂（线程、历史、重演） | M6 高风险 | 先完成 USTRUCT/StructOps 输入/状态与安全序列化（独立单测）；legacy 数据回调在 PT 调用，使用 `FCirrovaNetworkBridge` 隔离；不访问 `GetStateHistory_Internal`；M0-6 编译探针 + M6-1 单步日志确认调用时序；手工 PIE（M-1..M-4）验证 |
| 动画（AnimNode）与 UHT/模块依赖 | M7 编译问题 | 先用最小 AnimInstance/Proxy 数据通路（可无 AnimNode），再接入 AnimNode；`FAnimNode_Base`/`FAnimInstanceProxy` 位于 Engine，`AnimGraphRuntime` 仅按实际依赖添加；`USTRUCT(BlueprintInternalUseOnly)+FPoseLink` 宏正确；M0-6 探针提前验证 |
| `CirrovaModules` 使用 `CirrovaEngine` 纯模型缺依赖 | 链接失败 | 在 `CirrovaModules.Build.cs` 增加 `CirrovaEngine`；纯模型保持无 UE 类型（POD/std 容器） |
| 新增公共头文件/结构增加编译耦合 | 构建变慢/循环包含 | 头文件分层（Config/Input/Telemetry 不反向依赖 Component）；前置声明；实现包含集中 |
| 测试运行环境/命令不明确 | 无法自动验证 | M0 先确认可执行的无头测试命令与固定物理步配置并记录到 06；必要时使用 `-ExecCmds`/自动化测试框架替代；按 05 §6 手工清单覆盖不可自动化项 |
| 范围过大（20+ 项子系统） | 质量下降 | 严格按里程碑交付，M2-M4 可并行但共享文件串行合并；每阶段完成测试后再进入下一阶段 |

### 5.3 建议执行顺序（若按单次实施顺序）

M0 → M1 → M2 → M3 → M4 → M5 → M6 → M7 → M8；
其中 M4 可在 M2/M3 期间并行准备纯模型与模块代码；M7 的遥测/事件/Socket 基础数据结构可在 M2/M3 完成后先行，动画/声音/UI 留到最后以消费稳定输出；M8 进行全量交叉核对与文档收敛。

## 6. 手工验证清单（无法完全自动化的项目）

> 每条附编号，M7/M8 验收时逐项勾选。具体命令/参数在 M0 确认环境后写入 `06` 文档。网格/音频/动画/UI 需在带渲染的 PIE 或打包构型进行。
>
> 实施状态：以下项目仍待手工验证；单进程自动化与强制重演（`06` §9）不等价于这些项目通过。

| 编号 | 项目 | 前置条件/操作步骤 | 通过判据 |
|---|---|---|---|
| M-1 | 网络预测基本链路 | PIE 监听服务器 + 2 客户端（或独立服务器 + 2 客户端）；进行 60s 驾驶（含加速/转向/制动/换挡）；观察两端表现与日志 | 本地客户端响应及时、远端平滑跟随；无崩溃/NaN/事件风暴；日志无持续序列化错误；见 04 §8 |
| M-2 | 延迟/丢包/重演 | 控制台 `Net PktLag=100`、`Net PktLoss=5`（或等价网络模拟命令）；行驶/急转/制动 60s；观察修正与重演计数 | 位置/朝向误差收敛无明显抖动；重演计数有变化但不逐帧刷屏；重演帧无音频/事件跳变；正常帧输出连续 |
| M-3 | 本地控制与 SimulatedProxy | 客户端 A/B 分别控制载具，切换控制权；对 SimulatedProxy 尝试 `SetLocallyControlled(true)`；观察输入分流 | 仅本地控制方输入生效；远端/SimulatedProxy 输入不被本机覆盖；SimulatedProxy 强制非本地日志/断言通过 |
| M-4 | 联机拓扑重建 | 联机中移除/添加轮或模块（`SetWheelEnabled`/`TryApplyParts`），观察两端输出与状态 | 两端拓扑一致、状态平滑延续；历史帧无崩溃/半更新；日志无布局/协议异常风暴 |
| M-5 | Widget/UI 本地玩家解析 | 在本地玩家 HUD 上挂 Widget 组件并绑定一个实现 View 接口的测试控件；进入/退出载具、切换 Pawn；观察刷新 | 正确解析受控载具（或回退本地 Pawn）；周期刷新与差异抑制生效；无载具时 bValid=false；退出清理无悬垂 |
| M-6 | 声音与碰撞 | 绑定音频组件 + MetaSound（或测试 Sound）与根组件碰撞；驾驶经过换挡/打滑/触底/撞击 | 连续参数（RPM/扭矩/车速/挡位）正确推送且无逐帧冗余；换挡/打滑/触底/碰撞触发参数触发；组件缺失静默无崩溃 |
| M-7 | 点火复制与客户端请求 | 双端联机：客户端调用点火请求 RPC，服务器推进点火计时；观察另一客户端状态/事件；销毁点火组件 | 状态同步一致（Off→Igniting→Running/Shutdown），客户端事件顺序正确；Off 无蠕行；EndPlay/销毁后闸门恢复不残留 |
| M-8 | 骨骼动画/AnimInstance | 将载具视觉绑定到骨骼网格体（轮/悬挂/翼面骨骼名），播放动画与拓扑重建；观察骨骼变形与骨骼绑定重建 | 轮滚动/转向/悬挂位移/翼面偏转正确；重建后骨骼引用更新、无错位漂移；无动画线程竞争崩溃 |
| M-9 | ShowDebug/调试绘制/CVar | 打开 `showdebug Cirrova` 或 `Cirrova.Debug.ShowDebugHUD`；开关调试绘制与物理开关 CVar；多 PIE 世界 | HUD/绘制按 World 过滤、不访问 PT 对象；CVar 开关生效；关闭时无额外开销/日志；无崩溃 |
| M-10 | 多 World/PIE 与生命周期 | 在编辑器 PIE 同时运行多个客户端/服务器；加载/卸载关卡、复制/销毁载具、重建物理状态 | 每个 World 独立调度；销毁/重建无崩溃、无残留约束槽/音频/动画引用；延迟释放路径无泄漏日志 |
| M-11 | 性能回归 | 同场景（单载具 + 多载具队列）对比实现前后物理步耗时/内存；打开/关闭新特性 | 默认关闭新特性性能不退化；常开新特性物理步耗时增幅 <10% 或有记录/后续优化项 |
