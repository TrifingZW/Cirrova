# 实施路线图、文件地图与测试方案

日期：2026-12-27
配套：`00-Jolt-Baseline-Capability-Matrix.md`、`01-Modernization-Design.md`、`02-Gap-Fill-Design.md`。

> 本阶段仅交付设计文档，未修改 Cirrova 源码，未执行编译/运行验证。下列里程碑用于下一阶段实现；场景编号沿用 `T<n>`，现有集合为 T0-T25、T27-T31、T33-T36、T40-T82（78 个）+ `CORE`（T26/T32 保持空缺）。

---

## 1. 里程碑总览

| 里程碑 | 范围 | 依赖 | 出口条件 |
|---|---|---|---|
| **J0 地基与契约** | `MOD-1` 三层模型/`SimulationVersion`/设置记录、`MOD-2` 统一曲线与弹簧参数化；既有场景兼容护栏 | 无 | 现有 78 场景 + `CORE` 在版本 1 下全绿；新增 `CORE` 曲线/弹簧/设置 round-trip/校验通过；`T111` 通过；编译（Editor Development，可及范围）通过 |
| **J1 求解器内稳定性、探针与几何** | `MOD-3` 俯仰/侧倾约束容器、防倾杆入求解器；`MOD-4` 悬挂力点/探针策略/真圆柱/过滤/接触体维护；`MOD-2` 有效质量接入；`GAP-1` 重力覆盖；`GAP-3` 轮基朝向；`MOD-9` 阶段钩子；`J1-0` 引擎 API 探针 | J0 | T86-T91、T100-T102、T112 通过；`J1-0` 探针结论记录（每项 API 可用/回退）；旧场景全绿；版本 1/回退路径数值不变 |
| **J2 轮胎、两体约束、传动与休眠** | `MOD-3` 两体轮胎约束 + 轮端 DOF 组（单轮组退化兼容）；`MOD-5` 摩擦曲线/合成策略/椭圆契约/角阻尼；`MOD-6` 传动阻尼/阶段/升挡门控/LSD 模式/1D 隐式岛求解；`MOD-7` 休眠门控；`GAP-4` 轮胎最大冲量策略 | J0、J1（J1-0 探针） | T92-T99、T113 通过；`CORE` 求解器解析解/策略/阻尼通过；全部旧场景回归；动态地面两体行为与静态回归通过 |
| **J3 接触 LOD、状态记录与性能** | `GAP-2` 接触测试间隔与通用接触预测；`MOD-8` 全量状态记录/确定性契约/哈希；压力与性能基准 `T110` | J1、J2 | T83-T85、T103、T110 通过；网络重演 T67-T69/T79-T81 回归；状态重演等价与布局哈希更新记录 |
| **J4 履带载具** | `GAP-5` `FTrack`/`FTrackPair`/`VelocityRatio` 约束、履带传动运行时、组制动/组轮端 DOF、配置/输入/输出/状态记录；`J4-0` 组约束原型验证 | J0、J2 | T104-T106 通过；`CORE` 比例约束/组求解/履带纯模型通过；全部旧场景回归；履带 `SimulationVersion` 1/2 一致 |
| **J5 摩托车倾角辅助** | `GAP-6` 倾角纯模型、运行时冲量阶段、倾角限转向、配置/遥测/状态记录/调试绘制数据 | J1、J2 | T107-T109 通过；`CORE` 倾角公式边界通过；旧场景（含 T19/T51）回归 |
| **J6 收口、后端边界与硬化** | `MOD-9` `FCirrovaPhysicsAdapter` 私有头收敛；`H3` 调试绘制；`H4` 诊断扩展；全量回归/性能复核/文档（README、限制、本计划状态） | J0-J5 | 46 项矩阵全部有结论（除 G1 不纳入外闭合，9 项保留项以回归闭合）；全量自动化（旧 78 场景 + 新增 31 场景 + `CORE`）通过；源码包含边界检查通过；手工清单完成或显式记录未验证 |

并行建议：
- J0 是公共地基，串行完成。
- J1 与 J2 共享 `CirrovaVehicleAsync.cpp`、`CirrovaVehicleRuntime.h`、`CirrovaWheelFrictionConstraints.*`、`CirrovaVehicleComponent.cpp`，建议按任务顺序串行合并；探针 J1-0 先行，避免阻断两体约束/稳定性容器实现。
- J3、J4、J5 可在 J2 之后按文件写范围并行（J4 改容器单元/求解器/组件构建/履带运行时；J5 改仪表类纯模型与转向/异步阶段；J3 改接触/LOD/状态记录/测试），共享文件须串行合并。

---

## 2. 分阶段任务清单

### J0 地基与契约

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| J0-0 | 记录基线构建/测试命令与 78 场景测试快照；在 `Docs/Plans-Jolt/04-Cross-Check-and-Verification-Log.md` 追加实施记录 | 文档 | 命令可复现，基线记录在案 |
| J0-1 | 新增 `SimulationVersion`、`FCirrovaResolvedVehicleSettings`、不可变设置/运行态 State/输出快照三层；GT 解析与校验器（错误聚合、字段路径）；过渡期访问器；运行时去掉版本分支 | `CirrovaVehicleConfig.h`、新增 `Private/CirrovaVehicleSettings.h/.cpp`、`CirrovaVehicleComponent.h/.cpp`、`Private/CirrovaVehicleRuntime.h`、`CirrovaVehicleAsync.*` | 版本 1 解析逐字段等价旧运行态；旧场景全绿；校验聚合测试通过 |
| J0-2 | 设置记录二进制 + JSON 编码/解码、头部/字段 ID/边界/有限值检查、`LayoutHash/ContentHash`、`BuildSettingsFromRuntime` 重建；UObject 配置→解析设置映射审计 | `Private/CirrovaVehicleSettings.*`、`CirrovaVehicleComponent.*` | `CORE` round-trip/未知字段/未知版本/边界失败；`T111` 通过 |
| J0-3 | `FCirrovaCurve1D` 实现与所有现有曲线迁移（扭矩、制动、侧向力图、转向车速、悬挂渐进等）；空/单点/钳制/零点规则 | 新增 `CirrovaEngineCurve.h/.cpp`；`CirrovaEngineDrivetrain.cpp`、`CirrovaEngineSteering.cpp`、`CirrovaEngineTire.cpp`、`CirrovaVehicleRuntime.h`/`CirrovaVehicleSettings.*`（悬挂渐进曲线） | 旧曲线场景数值一致（T11/T22/T50/T51/T60）；`CORE` 曲线边界通过 |
| J0-4 | `FCirrovaSpringSettings` 三模式、有效质量、几何夹角补偿换算、`PreloadLengthM`；版本 1 默认 Raw 且关闭补偿，版本 2 默认开启几何补偿；解析设置预计算 | 新增 `CirrovaEngineSpring.h/.cpp`、`CirrovaEngineSuspension.*`、`CirrovaVehicleSettings.*` | `CORE` 公式/形状原点无关/退化保护通过；旧 T0/T8/T11/T18/T24/T55 不变 |
| J0-5 | 测试脚手架扩展：`FCirrovaTestVehicleSetup` 增加 `SimulationVersion`、新配置字段默认旧值；测试生成器默认版本 1；`T111` 场景注册 | `CirrovaTestVehicle.h/.cpp`、`CirrovaTestHarness.*`、`CirrovaTestScenarios.h/.cpp` | 旧场景设置不变；T111 注册并可运行 |

**J0 出口**：构建通过；旧场景 + `CORE` 全绿；`CORE` 新增曲线/弹簧/设置记录项；`T111` 通过；设置记录哈希与版本解析日志记录。

### J1 求解器内稳定性、探针与几何

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| J1-0 | **引擎 API 探针**（编译级最小验证 + 记录）：凸包形状扫掠可用性与参数；`FPBDSuspensionSettings` 可写字段/结果与自然长度偏移可行性；自定义约束容器两体粒子句柄、`FSolverBody`、岛管理、求解器回调（稳定性/组 DOF）；求解器重力读取与粒子重力因子修改/恢复；粒子 `AddImpulse/AddAngularImpulse`/力累加器相位；动态地面粒子唤醒/threshold API | 探针文件（临时/测试模块或 `Private/CirrovaPhysicsAdapter` 雏形） | 每项给出可用/不可用结论与采用的回退分支；记录到实施日志 |
| J1-1 | 稳定性约束容器：俯仰/侧倾速度+位置约束行、生命周期、启停、回退后处理开关；移除 `PrepareVehicle` 直接改旋转/角速度（版本 2） | 新增 `Private/CirrovaVehicleStabilityConstraints.h/.cpp`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleRuntime.h` | T87 通过；`CORE`/约束迭代与禁用重建；T62/T64 生命周期回归；版本 1 不变 |
| J1-2 | 防倾杆入求解器：解析有效刚度/预载偏移、原生参数偏移（或引擎探针回退）、显式回退同公式、遥测保持 `AntiRollForce`；校验成对索引 | `CirrovaEngineSuspension.*`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleSettings.*` | T91 通过；T11/T55/T63 回归；回退标志可观测 |
| J1-3 | 悬挂力点模式 + `MOD-2` 接入原生/回退；`FixedBodyPoint` 解析与回退策略/告警 | `CirrovaVehicleConfig.h`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleSettings.*` | T88/T89/T90 通过；T0/T18/T24/T55/T64 回归 |
| J1-4 | 接触探针策略化：逐轮模式覆盖、最大坡角、真圆柱凸包扫掠（或 J1-0 降级链）、凸半径比例/边数（`CylinderConvexSides`）、球/射线参数化、接触体有效性维护 | 新增 `Private/CirrovaVehicleContactProbe.h/.cpp`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleConfig.h` | T100 通过；T4/T13/T53/T64 回归；降级标志与计数正确 |
| J1-5 | 查询过滤 `FCirrovaContactFilter`：通道/响应/忽略 Actor/Owner/Root、逐轮覆盖、GT 解析与稳定键；旧字段映射 | `CirrovaVehicleConfig.h`、`CirrovaVehicleComponent.cpp`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleRuntime.h` | T101 通过；T54/T56/T66 回归；不引入 PT 世界查询 |
| J1-6 | 重力覆盖 `GAP-1`：配置/运行时输入、物理重力读取/覆盖、有效世界 Up、接触坡面/转向/模块上下文/输出；状态记录字段 | `CirrovaVehicleConfig.h`、`CirrovaVehicleInput.h`、`CirrovaVehicleComponent.*`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleRuntime.h` | T86 通过；CORE world up 边界；T9/T51/T55/T64 回归；版本 1 坡面判定不变 |
| J1-7 | 车轮朝向 `GAP-3`：槽位字段/校验、正交基、转向轴、接触坐标系/圆柱支撑/输出字段 | `CirrovaVehicleConfig.h`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleSettings.*` | T102 通过；T14/T51/T53 回归；非法配置拒绝 |
| J1-8 | 阶段钩子 `MOD-9`（G2）：`ICirrovaVehicleStepHook`、调用点顺序、命令缓冲提交预算、GT 注册 API、空列表零开销 | 新增 `Private/CirrovaVehicleStepHook.h`、`CirrovaVehicleComponent.*`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleSettings.h` | T112 通过；旧模块/控制图场景 T25/T27-T36/T61 回归 |

**J1 出口**：探针结论记录；T86-T91、T100-T102、T112 通过；全部旧场景回归；稳定性/悬挂回退开关测试通过。

### J2 轮胎、两体约束、传动与休眠

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| J2-1 | 两体轮胎约束与轮端 DOF 组：`FCirrovaWheelFrictionConstraints` 槽位增加地面第二求解体、DOF 组（默认单轮组）、组制动归属、动态地面激活/唤醒、关闭双计 `ApplyGroundReaction`、粒子身份重绑；`GetConstrainedParticles` 1/2 粒子与岛图重建 | `CirrovaWheelFrictionConstraints.h/.cpp`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleRuntime.h`、`CirrovaPhysicsAdapter`（J1-0 可用部分） | T95 通过；T4/T13/T16/T52/T53/T64/T81 回归；单轮组结果与旧路径数值容差一致 |
| J2-2 | 轮胎 μ 曲线/摩擦合成策略/椭圆与 warm-start 契约：`FCirrovaCurve1D` 接入、优先级解析、`ECirrovaFrictionCombine`、自定义策略接口、累计界迭代一致性、测试 | `CirrovaEngineTire.h/.cpp`、新增 `CirrovaEngineFriction.h/.cpp`、`CirrovaVehicleSettings.*`、`CirrovaWheelFrictionConstraints.cpp`、`CirrovaVehicleAsync.cpp` | T92/T93 通过；CORE 曲线零值/策略/累计界；T3/T14/T15/T21/T50 回归 |
| J2-3 | 轮端/原动机角阻尼（C6、D1）：配置/解析/施加位置/隐式形式/状态；遥测字段 | `CirrovaVehicleConfig.h`、`CirrovaVehicleAsync.cpp`、`CirrovaDrivetrainRuntime.*`、`CirrovaContainerSolver1D.*`（如并入质量矩阵） | T113 通过；CORE 衰减公式；默认 0 时旧场景不变 |
| J2-4 | 变速箱阶段与升挡门控（D2/D6）：三阶段状态机/计时器/输出、`GetWheelSpeedAtClutchRPM`、轮滑/RPM 趋势门控、轮滑检测输入 | `CirrovaDrivetrainRuntime.h/.cpp`、`CirrovaEngineDrivetrain.*`、`CirrovaVehicleRuntime.h`、`CirrovaVehicleAsync.cpp` | T97 通过；CORE 状态机；T45/T46/T47/T49/T57/T78 回归；版本 1 默认等价 |
| J2-5 | 差速/限滑策略（D4）：`LeftRightSplit`、`SpeedRatioMap` 纯函数、`OpenDifferential` 动态权重、跨轴限滑配置、输出因子 | `CirrovaEngineDrivetrain.*`、`CirrovaContainerUnit.h`、`CirrovaContainerUnits.h/.cpp`、`CirrovaContainerSolver1D.*`、`CirrovaVehicleConfig.h`、`CirrovaVehicleComponent.cpp` | T98 通过；CORE 速度比限滑公式；T7/T17/T47 回归 |
| J2-6 | 1D 岛隐式求解（D5）：方程/KKT 组装、等式/摩擦 active-set、阈值回退、确定性消元、与轮胎约束回注顺序、能量/数值保护 | `CirrovaContainerSolver1D.h/.cpp`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleRuntime.h` | T96 通过；CORE 解析解/奇异/阈值/回退；T3/T8/T12/T22/T45/T48 回归；回退计数正确 |
| J2-7 | 休眠门控（A7）：`CanVehicleSleep` 纯函数、状态门控、一次性休眠阈值设置/恢复、动态地面/静态保持衔接、诊断原因码 | `CirrovaVehicleAsync.cpp`、`CirrovaVehicleRuntime.h`、`CirrovaEngineDrivetrain.*`/新增纯函数头、`CirrovaVehicleComponent.cpp` | T99 通过；CORE 门控表；T62/T70 生命周期回归 |
| J2-8 | 轮胎最大冲量策略（C4）：`ICirrovaTireMaxImpulsePolicy` / `FCirrovaDefaultTireMaxImpulsePolicy`、GT 注册、清洗、约束/回退两路径接入、遥测/计数 | `CirrovaEngineTire.*`、`CirrovaVehicleComponent.*`、`CirrovaVehicleSettings.*`、`CirrovaWheelFrictionConstraints.cpp`、`CirrovaVehicleAsync.cpp` | T94 通过；CORE 默认等价与非有限回退 |

**J2 出口**：T92-T99、T113 通过；CORE 公式/求解器/策略通过；旧场景全量回归（重点 T0-T25、T27-T31、T33-T36、T40-T82）；两体约束静态/动态、隐式求解回退记录完整。

### J3 接触 LOD、状态记录与性能

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| J3-1 | 接触测试 LOD 调度（A5）：活跃/非活跃间隔、逐轮相位、强制完整标志、步计数/诊断/输出、与设置变化/重建/传送/复位/禁用轮联动 | `CirrovaVehicleSettings.*`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleRuntime.h`、`CirrovaVehicleConfig.h` | T83/T84 通过；T62/T63/T64/T70 回归；间隔 1 输出与旧路径一致 |
| J3-2 | 通用接触预测（B10）：探针策略内预测公式（射线/球/圆柱）、缓存结构、地面速度刷新/移除失效、与重演缓存分工/统一；状态记录字段 | `CirrovaVehicleContactProbe.*`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleRuntime.h` | T85 通过；T81 重演缓存回归；动态/移除失效与计数正确 |
| J3-3 | 完整状态记录（F2）：§8.1 清单映射到记录键/类型/版本/上限，约束容器累计/warm start、1D 约束行 active-set 状态、接触缓存/LOD、传动/履带/摩托、模块；读写与恢复协议 | `Private/CirrovaVehicleAsync.cpp`（记录构建/应用）、`CirrovaWheelFrictionConstraints.h/.cpp`、`CirrovaContainerSolver1D.*`、`CirrovaVehicleStabilityConstraints.*`、`Public/CirrovaNetworkPhysics.h`、`CirrovaNetworkPhysics.cpp` | T103 通过（轮式）；T67-T69/T79-T81 回归；未知键/版本/字段数/非有限策略测试；网络布局哈希更新记录 |
| J3-4 | 确定性契约（F3）：求解路径无序容器审计、顺序规范、输出/状态哈希辅助、重演等价；模块/控制图/网络记录顺序保持 | `CirrovaContainerSolver1D.cpp`、`CirrovaVehicleAsync.cpp`、`CirrovaSchedulerSubsystem.*`、测试 | T103/T110 哈希一致；CORE 顺序/哈希；T68/T79/T81 回归 |
| J3-5 | 压力/性能基准（H1）与诊断扩展（H4）：多载具场景（默认 64、可配 225）、LOD 间隔对照、完整/预测次数、组/两体/隐式统计；阈值报告 | 新增测试场景（`CirrovaTestScenarioBenchmark.cpp`）、`CirrovaDiagnostics.*`、`CirrovaVehicleRuntime.h` | T110 产生 metrics/报告；性能结果记录（不计硬失败）；诊断字段只追加 |

**J3 出口**：T83-T85、T103、T110 通过；网络/重演旧场景回归；状态 round-trip 与哈希验证通过；压力报告归档。

### J4 履带载具

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| J4-0 | 原型/探针：`VelocityRatio` 约束行与 `FTrackPair` 两端端口到履带体映射；轮端 DOF 组在 Chaos `ApplyVelocityConstraints` 中共享状态的多轮更新顺序与结果反馈；确认设计假设与 J1-0 结论 | `CirrovaContainerSolver1D.cpp`、`CirrovaWheelFrictionConstraints.cpp`、探针测试 | 解析解/原型验证通过并记录；必要时调整组接口（记录设计修订） |
| J4-1 | 容器单元：`FRotationalConstraint::VelocityRatio`、`FTrack`/`FTrackPair`、单元校验、比例耦合/惯量/制动信号；求解器等式/有界支持 | `CirrovaContainerUnit.h`、`CirrovaContainerUnits.h/.cpp`、`CirrovaContainerSolver1D.*` | CORE 纯容器测试（比例约束守恒、符号、pivot、零比清洗、惯量正确） |
| J4-2 | 履带配置/输入/构建：`bTrackedVehicle`、`FCirrovaTrackConfig`、校验（2 履带/轮唯一/主动轮/无混合轴）、默认履带比映射、通道 `LeftTrackRatio/RightTrackRatio`、拓扑构建（履带/轮/FTrackPair 连线）、履带不创建轮式传动容器节点 | `CirrovaVehicleConfig.h`、`CirrovaVehicleInput.h`、`CirrovaVehicleComponent.h/.cpp`、`CirrovaVehicleRuntime.h`、`CirrovaControlGraph.*`（新输出通道可选） | T104（构建/输入/默认映射）通过；非法配置拒绝；旧轮式拓扑不变 |
| J4-3 | 履带传动运行时：`CirrovaEngineTracked` 纯模型、`FCirrovaTrackedDrivetrainRuntime`、发动机 RPM/自由转速/限速复用、扭矩注入与最大轮速门控、转向比/组制动/角阻尼、约束/回退路径切换 | 新增 `CirrovaEngineTracked.h/.cpp`、`Private/CirrovaTrackedDrivetrainRuntime.h/.cpp`、`CirrovaEngineDrivetrain.*` 抽取共享纯函数、`CirrovaVehicleAsync.cpp`、`CirrovaWheelFrictionConstraints.*`（组制动） | T104/T105 通过；CORE 履带纯模型；`bTireConstraintCoupling` 两路径结果一致容差 |
| J4-4 | 履带输出/遥测/状态/诊断/调试数据：`Tracks` 输出、遥测、状态记录（`Track.<StableId>`）、诊断计数、调试文本/绘制数据 | `CirrovaVehicleTelemetry.h`、`CirrovaVehicleRuntime.h`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleComponent.h/.cpp`、`CirrovaDiagnostics.*` | T106 通过；T73/T76 遥测回归；状态哈希/重演一致 |
| J4-5 | 履带专项测试：T104-T106、CORE（比例约束/组求解/履带传动/制动共享/重建）与回归 | 新增 `CirrovaTestScenarioTracked.cpp`、`CirrovaTestScenarios.*`、`CirrovaTestHarness.*` | 全部通过；旧 78 场景回归 |

**J4 出口**：T104-T106 与 J4 CORE 通过；旧场景全绿（单轮 DOF 组退化）；履带配置校验与网络状态记录通过；J4-0 设计假设记录。

### J5 摩托车倾角辅助

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| J5-1 | 配置/校验（`FCirrovaLeanAssistConfig`）与纯模型（目标倾角/平滑/最大倾角、角误差、积分/衰减、辅助角/线冲量、倾角限转向、轴距/前叉角） | `CirrovaVehicleConfig.h`、`CirrovaVehicleSettings.*`、新增 `CirrovaEngineMotorcycle.h/.cpp` | CORE 公式/边界（零速、零重力、NaN、最大倾角、衰减、`atan2` 符号、限转向）通过 |
| J5-2 | 运行时接入：步首目标/积分更新、`UpdateWheelSteering` 限幅（逐轮 cos caster、旧兼容模式）、接触/支撑后全轮接地门控施加角/线冲量、`GAP-1` 重力/`GAP-3` 转向轴联动；禁用/切换重置 | `CirrovaVehicleAsync.cpp`、`CirrovaVehicleRuntime.h`、`CirrovaVehicleComponent.*`、`CirrovaPhysicsAdapter`（冲量接口） | T107/T108 通过；T19/T51/T86 回归；禁用时输出/状态与旧一致 |
| J5-3 | 输出/遥测/状态记录/调试绘制：倾角目标/当前/辅助力矩/积分/限幅标志，轮接触冲量缓存记录；RPM/倾角调试绘制数据（配合 H3） | `CirrovaVehicleTelemetry.h`、`CirrovaVehicleRuntime.h`、`CirrovaVehicleAsync.cpp`、`CirrovaVehicleComponent.cpp` | T109 通过（状态保存恢复一致）；T73/T76 遥测回归 |
| J5-4 | 测试：T107-T109、CORE 倾角模型与回归 | 新增 `CirrovaTestScenarioMotorcycle.cpp`、`CirrovaTestScenarios.*`、`CirrovaTestHarness.*` | 全部通过 |

**J5 出口**：T107-T109 与倾角 CORE 通过；旧场景全绿；倾角辅助禁用默认零影响。

### J6 收口、后端边界与硬化

| 任务 | 内容 | 主要文件 | 验收 |
|---|---|---|---|
| J6-1 | `FCirrovaPhysicsAdapter` 抽取（G4）：粒子/查询/约束容器/悬挂目标/重力/重演/唤醒全部入口，逐步迁移 `CirrovaVehicleAsync.cpp` 现有私有头调用；保留自定义约束实现的 Chaos 适配文件 | 新增 `Private/CirrovaPhysicsAdapter.h/.cpp`（含约束容器适配）、`CirrovaVehicleAsync.cpp`、`CirrovaWheelFrictionConstraints.*`、`CirrovaVehicleStabilityConstraints.*` | 仅 `Private/CirrovaPhysicsAdapter.*`、`Private/CirrovaWheelFrictionConstraints.*`、`Private/CirrovaVehicleStabilityConstraints.*` 可直接包含 `Chaos/...` 私有头；其余插件源与头文件不得包含；全部旧/新场景绿；T110 性能无显著退化（记录） |
| J6-2 | 调试与诊断收口（H3/H4）：RPM 表/倾角/悬挂行程/稳定性/履带调试绘制；LOD、两体、组、隐式、倾角、策略计数 | `CirrovaVehicleComponent.cpp`、`CirrovaDiagnostics.*`、`CirrovaVehicleRuntime.h` | 开发构建可见、生产关闭；`CORE`/诊断场景通过；不参与物理 |
| J6-3 | 文档与矩阵闭合：README/README.zh-CN/Limitations 更新（新能力、测试集合 T83-T113、限制）、各设计文档状态回填、实施日志与验证证据 | `README.md`、`README.zh-CN.md`、`Docs/Plans-Jolt/*` | 矩阵 46 项全部有落点/验证证据；文档计数与源码一致 |
| J6-4 | 全量验收：Editor Development/Game 构建（及 README 现有默认 Game Shipping 如适用）、全量自动化 + `CORE`、T110 压力/性能、手工清单 | 测试输出目录/报告 | 全绿或明确记录未验证项/原因；46 项矩阵全部有结论（45 项实现/保留闭合，G1 明确不纳入；保留项以回归闭合） |

---

## 3. 文件变更地图

| 文件（相对 `Plugins/Cirrova/Source`） | 变更 | 关联 |
|---|---|---|
| `CirrovaEngine/Public/CirrovaEngineCurve.h` + `Private/CirrovaEngineCurve.cpp`（新增） | `FCirrovaCurve1D` 校验/采样/序列化/哈希 | MOD-2、MOD-5、GAP-5/6 |
| `CirrovaEngine/Public/CirrovaEngineSpring.h` + `Private/CirrovaEngineSpring.cpp`（新增） | `FCirrovaSpringSettings`、有效质量、几何补偿、预载换算 | MOD-2 |
| `CirrovaEngine/Public/CirrovaEngineFriction.h` + `Private/CirrovaEngineFriction.cpp`（新增） | 摩擦合成策略接口/默认实现、轮胎最大冲量策略接口/输入输出与默认策略、椭圆/累计契约辅助 | MOD-5、GAP-4 |
| `CirrovaEngine/Public/CirrovaEngineTracked.h` + `Private/CirrovaEngineTracked.cpp`（新增） | 履带传动/门控/默认履带比/比例约束辅助纯函数 | GAP-5 |
| `CirrovaEngine/Public/CirrovaEngineMotorcycle.h` + `Private/CirrovaEngineMotorcycle.cpp`（新增） | 目标倾角、平滑、倾角辅助冲量、倾角限转向（`ComputeLeanSteeringLimitRad`） | GAP-6 |
| `CirrovaEngine/Public/CirrovaEngineTire.h` + `Private/CirrovaEngineTire.cpp` | μ 曲线接入、优先级解析、策略限值应用、有限保护 | MOD-5、GAP-4 |
| `CirrovaEngine/Public/CirrovaEngineDrivetrain.h` + `Private/CirrovaEngineDrivetrain.cpp` | 曲线迁移、状态机阶段/升挡门控/限滑策略纯函数、履带共享扭矩/发动机纯函数抽取 | MOD-2、MOD-6、GAP-5 |
| `CirrovaEngine/Public/CirrovaEngineSuspension.h` + `Private/CirrovaEngineSuspension.cpp` | 防倾杆自然长度偏移、有效刚度/阻尼、预载长度 | MOD-2、MOD-3 |
| `CirrovaEngine/Public/CirrovaEngineSteering.h` + `Private/CirrovaEngineSteering.cpp` | 曲线迁移、轮基兼容 | MOD-2、GAP-3 |
| `CirrovaEngine/Public/CirrovaEngineAero.h` + `Private/CirrovaEngineAero.cpp` | 无变更（不涉及曲线；气动参数不受曲线迁移影响） | — |
| `CirrovaContainer/Public/CirrovaContainerUnit.h` | `FRotationalConstraint::VelocityRatio`、可选 `ESpeedBiasMode`/限滑参数 | GAP-5、MOD-6 |
| `CirrovaContainer/Public/CirrovaContainerUnits.h` + `Private/CirrovaContainerUnits.cpp` | 新增 `FTrack`、`FTrackPair`；`FDifferential` 动态权重/LSD 策略输出 | GAP-5、MOD-6 |
| `CirrovaContainer/Private/CirrovaContainerSolver1D.h/.cpp` | `VelocityRatio` 行、动态权重、1D 岛隐式 KKT/active-set 求解、回退 PGS、组结果写回 | MOD-6、GAP-5 |
| `Cirrova/Public/CirrovaVehicleConfig.h` | `ECirrovaSimulationVersion`、新配置结构（弹簧/探针/LOD/重力/履带/倾角/轮胎策略选项）、独立/扩展 UPROPERTY | J0-J5 |
| `Cirrova/Public/CirrovaVehicleInput.h` | 履带比通道、控制帧字段、重力/输入扩展 | GAP-5、GAP-1 |
| `Cirrova/Public/CirrovaVehicleTelemetry.h` | 新遥测字段（只追加）：履带、倾角、诊断/世界 Up/策略标志等 | J2-J5 |
| `Cirrova/Public/CirrovaVehicleComponent.h/.cpp` | `SimulationVersion`、新配置字段、校验/解析、GT 构建履带/设置发布、钩子/策略/重力覆盖接口、调试绘制 | J0-J5/J6 |
| `Cirrova/Private/CirrovaVehicleSettings.h/.cpp`（新增） | Settings/State/Output 类型、校验器、版本解析、记录编解码、哈希、重建 | J0 |
| `Cirrova/Private/CirrovaVehicleRuntime.h` | State/Output 精简分离、设置共享指针、新状态字段、诊断/组/履带/倾角状态 | J0-J5 |
| `Cirrova/Private/CirrovaVehicleAsync.h/.cpp` | 新相位接入、探针/LOD/预测、悬挂/稳定性/两体/组、传动/履带/倾角、重力、休眠、状态记录、钩子、适配层调用 | J1-J5 |
| `Cirrova/Private/CirrovaVehicleContactProbe.h/.cpp`（新增） | 探针策略实现、真圆柱凸包/降级、预测公式、接触结果/缓存、坡角判定 | J1、J3 |
| `Cirrova/Private/CirrovaVehicleStabilityConstraints.h/.cpp`（新增） | 俯仰/侧倾约束容器 | J1 |
| `Cirrova/Private/CirrovaWheelFrictionConstraints.h/.cpp` | 两体约束、DOF 组（单轮/履带）、组制动、累计/warm start 契约、策略限值、组结果反馈 | J2、J4 |
| `Cirrova/Private/CirrovaDrivetrainRuntime.h/.cpp` | 阶段状态机、升挡门控、限滑辅助、扭矩/角阻尼、履带复用纯函数 | J2、J4 |
| `Cirrova/Private/CirrovaTrackedDrivetrainRuntime.h/.cpp`（新增） | 履带传动运行时/发动机状态/扭矩注入/门控/制动与阻尼/状态 | J4 |
| `Cirrova/Private/CirrovaVehicleStepHook.h`（新增） | 阶段钩子接口/上下文/命令类型 | J1 |
| `Cirrova/Private/CirrovaPhysicsAdapter.h/.cpp` + 约束容器适配（新增） | Chaos 私有头隔离边界/粒子查询/约束注册/冲量/重力/休眠接口 | J1 探针、J2、J6 |
| `Cirrova/Private/CirrovaNetworkPhysics.cpp`、`Public/CirrovaNetworkPhysics.h` | 状态记录字段/版本/布局哈希/校验 | J3 |
| `Cirrova/Private/CirrovaDiagnostics.h/.cpp`、`Cirrova/Private/CirrovaSchedulerSubsystem.*` | LOD/策略/组/隐式/倾角/履带计数与日志，设置/输入传递 | J2-J6 |
| `Cirrova/Private/CirrovaInputProducer.cpp`、`Cirrova/Private/CirrovaControlGraph.cpp` | 履带比命名通道/控制帧/控制图输出（可选） | J4 |
| `CirrovaTests/Private/CirrovaContainerSelfTests.h/.cpp`、`CirrovaTestHarness.*`、`CirrovaTestVehicle.*`、`CirrovaTestScenarios.h/.cpp` | CORE 新增纯模型/设置/求解器/策略/倾角/履带测试；夹具字段/动态地面/地面移除/固定步辅助；场景注册 | J0-J5 |
| 新增测试场景文件：`CirrovaTestScenarioJoltSettings.cpp`（T111）、`...StabilitySuspension.cpp`（T87-T91、T100-T102）、`...TireDrivetrain.cpp`（T92-T99、T113）、`...LodState.cpp`（T83-T86、T103、T110、T112）、`...Tracked.cpp`（T104-T106）、`...Motorcycle.cpp`（T107-T109） | 新增 31 个场景（实现时按最终分组落文件，名称以注册表为准） | 03 §4 |
| `Cirrova/Cirrova.Build.cs`、`CirrovaEngine/CirrovaEngine.Build.cs`、`CirrovaModules/CirrovaModules.Build.cs`、`CirrovaTests/CirrovaTests.Build.cs` | 仅当新增模块/依赖需要时调整；纯模型保持无 UE 类型；默认无需新增模块 | J0 |
| `README.md`、`README.zh-CN.md`、`Docs/Plans-Jolt/*` | 功能、限制、测试清单与验证状态更新；旧 `Docs/Plans/00-06` 不改写为历史记录 | J6 |

> 文件地图为设计指导，实际文件名在实现时可按现有模块边界微调，但分层（`CirrovaEngine` 纯模型、`CirrovaContainer` 图与 1D 求解、`Cirrova` UE/Chaos 运行时）不得打破。

---

## 4. 测试方案

### 4.1 构建与测试命令（沿用现有工具链）

无头全量（Linux/bash 风格环境，Windows 路径；与 `Docs/Plans/06` §9.1 一致）：

```bash
MSYS_NO_PATHCONV=1 "C:\Users\TrifingZW\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe" \
  "D:\UnrealProjects\CirrovaExample\CirrovaExample.uproject" \
  /Engine/Maps/Templates/OpenWorld -game -nullrhi -nosplash -unattended -NoSound \
  -ExecCmds="t.MaxFPS 60" -CirrovaTest=ALL -CirrovaTestExit=1 \
  -CirrovaTestOut="D:\UnrealProjects\CirrovaExample\Saved\CirrovaTests\jolt_all" \
  -abslog="D:\UnrealProjects\CirrovaExample\Saved\CirrovaTests\jolt_all\UnrealEditor.log"
```

- 增量子集：`-CirrovaTest=T83,T84,CORE`（逗号分隔，场景名大写；`ALL` 展开 `GetScenarioNames`）。
- 测试运行器固定 60 Hz 逻辑帧；仍保留 `-ExecCmds="t.MaxFPS 60"`。
- 每里程碑至少运行：新增场景 + 受影响旧场景 + `CORE`；里程碑出口运行全量。
- 编译验证：`CirrovaExampleEditor Win64 Development`；按现有 README 限制，默认 `Game Development/Shipping` 在可用构型下复核（不承诺非 Win64/LTO）。
- 性能基线：单独 `-CirrovaTest=T110`（与 T10 孤立测量方法一致），记录平均/峰值物理步耗时、内存/约束数；不设硬阈值。

### 4.2 新增 CORE 纯模型自检项

| CORE 分组 | 必须覆盖 |
|---|---|
| 曲线 `FCirrovaCurve1D` | 空/单点/升序/重复/非有限拒绝/端点钳制/浮点边界/摩擦曲线降为零无 NaN/序列化 round-trip/哈希 |
| 弹簧 `FCirrovaSpringSettings` | 三模式换算、`m_eff` 平移/转动、形状原点无关、角度补偿 `cos_alpha` clamp、`PreloadLengthM`、非有限/退化保护 |
| 设置记录 `MOD-1` | 二进制/JSON 往返、字段边界/类型/NaN、未知字段/版本、`BuildSettingsFromRuntime` 哈希一致、版本 1/2 解析默认值断言 |
| 轮胎/策略 `MOD-5/GAP-4` | 曲线优先级、合成策略枚举与自定义策略、默认 μ/静态界、累计椭圆界不随迭代放大、非有限策略回退、角阻尼隐式公式 |
| 求解器 `MOD-6/GAP-5` | 解析两体/同比/离合粘着/滑移、开式差速、奇异回退、`VelocityRatio` 正负比/pivot、组惯量反演、无界行与有界行混合、确定性重复调用 |
| 履带/摩托 `GAP-5/GAP-6` | 默认履带比/门控/发动机 RPM 换算；倾角目标、平滑（因子/时间常数）、最大角钳制、积分衰减、辅助冲量、限转向（零速/零重力/前叉角） |
| 重力/轮基/探针 `GAP-1/GAP-2/GAP-3` | world up 派生与零重力保持、轮基正交化/反平行拒绝、各探针预测公式解析值、坡角边界 |
| 状态/哈希 `MOD-8` | 记录字段顺序/长度/版本/未知键策略、输出哈希 FNV 稳定性、确定性顺序（无序容器不进求解） |

### 4.3 新增自动化场景（T83-T113，共 31 个）

| 场景 | 覆盖设计项 | 关键断言与边界 |
|---|---|---|
| T83 `ContactLodIntervals` | GAP-2（A5） | 平路/直线/坡道下间隔 1、2、4 的接地、轮心/悬挂长度、车辆轨迹与间隔 1 误差在设定容差；完整探测/预测/跳过计数符合步数模相位；初始步必完整；间隔 1 与旧路径一致 |
| T84 `ContactLodDynamicGroundAndRemoval` | GAP-2（A5）、MOD-3 | 动态箱体/移动地面接触；地面被移除/离开阻挡集合后接触清除并强制完整探测；不活跃（间隔 0）→活跃/输入唤醒后完整探测；静态地面预测缓存与重演缓存无串扰 |
| T85 `ContactPredictionModes` | GAP-2（B10） | 射线/球/圆柱预测在坡道、旋转车身、悬挂行程上下界与完整探测的一致性；法线反向脱离；自定义轮基；`PredictionMaxAgeSteps` 超限强制完整探测；`PredictionInvalidatedCount` 递增 |
| T86 `GravityOverrideAndWorldUp` | GAP-1（A3） | 覆盖重力下倒置/侧向地面接触与驱动；世界 Up/模块上下文/转向侧向上限一致；关闭覆盖恢复原重力因子与默认行为；零重力保持上一 Up；状态记录重演一致 |
| T87 `PitchRollSolverConstraint` | MOD-3（A4） | 高重心/侧向冲击下倾角受限于 `MaxPitchRollAngle`；版本 2 走约束行（无步前直接 SetR/SetW），版本 1/回退后处理与旧结果一致；约束容器启停/重建幂等；腾空时同样生效 |
| T88 `SuspensionFrequencyAndEffectiveMass` | MOD-2（B2/B3） | 频率/阻尼比模式 vs 原始模式等效刚度/阻尼；不同质量/形状原点（同有效质量）下稳态压缩一致；质量归一化模式；非有限/零参数拒绝；版本 1 Raw 回归 |
| T89 `SuspensionGeometryCompensation` | MOD-2（B3） | 倾斜悬挂轴/坡面下 `cos(alpha)` 补偿使法向弹簧力与理论一致；clamp 下限 0.1；原生与显式回退同公式（容差）；回归 T11/T24 |
| T90 `SuspensionForcePointMode` | MOD-4（B5） | `WheelCenter`/`ContactPoint`/`FixedBodyPoint` 支撑力/轮胎力点输出与应用；原生约束不支持固定点时自动回退标志与告警；非法点拒绝；对静态/动态地面反力影响 |
| T91 `AntiRollBarInSolver` | MOD-3（B6） | 恒定侧倾力矩下左右轮力差与悬挂长度差满足 `F = k·ΔL`；版本 2 约束内偏移 vs 版本 1 显式叠加稳态一致（容差），瞬态无外力和残留；刚度 0/非成对/越界校验 |
| T92 `TireFrictionCurves` | MOD-5（C2） | 纵向滑移率→μ 曲线峰值/下降/零点（无 NaN）、侧向 μ 曲线、与侧向力图优先级、静/动摩擦与载荷敏感叠加；曲线缺失与版本 1 旧结果一致 |
| T93 `FrictionCombinePolicy` | MOD-5（C3） | 各枚举策略数值对比（`LegacySqrt` 保旧）；自定义策略调用轮序、输出清洗/有限回退；静态项处理；遥测摩擦界 |
| T94 `TireMaxImpulsePolicy` | GAP-4（C4） | 0.5 力限策略使纵向/侧向力限与制动距离/加速相应变化；约束/回退路径限值一致；非有限输出回退默认并计数；注册/清除/重建生命周期 |
| T95 `TwoBodyTireConstraintDynamicGround` | MOD-3（C8/A6）、MOD-7 | 车辆在动态箱体上加速推动箱体，箱体速度/反力冲量与动量一致；动态地面进入两体约束且 `ApplyGroundReaction` 不重复施加；静态地面路径不变；地面移除/粒子重绑；休眠/唤醒 |
| T96 `ImplicitIslandSolver` | MOD-6（D5） | 高离合刚度/小惯量/大 dt 下粘着/滑移解析误差与稳定性；开式差速/齿比链；active-set 切换与 PGS 对照；奇异/超阈值回退计数且状态有限；多次调用确定性 |
| T97 `TransmissionPhaseTiming` | MOD-6（D2/D6） | 换挡→离合释放→延迟各计时与输出、零时长等价旧行为；自动升挡在轮滑/RPM 下降时被阻止（门控开启），关闭时同旧；`WheelSpeedAtClutchRPM` 数值 |
| T98 `DifferentialTorqueSplitAndLsdMode` | MOD-6（D4） | `LeftRightSplit` 预分配与速度比 LSD 映射（左右轮速差下扭矩转移比例、`alpha` 边界、零速/NaN 保护）；跨轴限滑；旧摩擦 LSD 场景 T47 回归 |
| T99 `SleepGatingPolicy` | MOD-7（A7） | 静止无输入进入休眠（粒子休眠标志/计数）；玩家 `AllowSleeping=false` 不被覆盖；换挡中/踩油门/轮旋转/KeepAwake 保持唤醒；动态地面接触唤醒；重建/设置切换不遗留阈值修改 |
| T100 `ProbeCylinderConvexAndSlope` | MOD-4（B8） | 真圆柱凸包 vs 旧 3 射线包络在台阶/边缘/斜坡的行为差异与预期；最大坡角配置（如 30°/80°）接触判定；凸半径比例；引擎不支持的降级链与标志 |
| T101 `ProbeFiltersPerWheel` | MOD-4（B9） | 逐轮通道/响应/忽略 Actor/Owner/Root 过滤与覆盖继承；阻挡集合按 GT 过滤结果一致；轮基/接触不受忽略对象误命中；重建后缓存刷新 |
| T102 `WheelOrientationBasis` | GAP-3（B1） | 前束改变直线侧偏/滑移角；外倾改变圆柱支撑点/预测；自定义转向轴；Y 轴/反转兼容 T53/T51 回归；非法平行/零向量拒绝；状态重演一致 |
| T103 `StateRecordRoundTrip` | MOD-8（F2/F3）、MOD-3/5/6 | 轮式载具保存/恢复后继续 N 步与基准输出/位置/ω/挡位/哈希一致（含轮胎约束累计/warm start、1D 约束行 active-set 状态、接触缓存/LOD、传动阶段、ABS/TCS/静态保持/稳定性状态）；空/无效/未知记录策略；版本/布局哈希 |
| T104 `TrackedStraightSteerPivot` | GAP-5（E1） | 履带直线加速/倒车；左右比差速转向；原地转向（显式 -1/1 与 `bEnablePivotTurnSteer` 默认映射对照）；轮角速度比例与履带角速度关系；轮事件/遥测；旧轮式拓扑不受影响 |
| T105 `TrackedBrakeTorqueAndSync` | GAP-5（E1） | 履带制动经组制动行/回退摩擦路径按轮胎摩擦限制；左右比约束守恒（总角动量变化匹配约束冲量）；最大轮速门控与断开离合自由转速；履带角阻尼；RPM/换挡状态 |
| T106 `TrackedStateRoundTripRebuild` | GAP-5、MOD-8、F4 | 履带载具保存/恢复/状态记录重演一致；拓扑重建/轮启用禁用/物理根重绑后履带比例与状态迁移；`SimulationVersion 1/2` 均可用 |
| T107 `MotorcycleLeanAssist` | GAP-6（E2） | 启用时无操作保持直立/受扰回复；关闭时物理倾倒；目标倾角上限、平滑（因子/时间常数）、积分与离地衰减、全轮接地门控；辅助冲量输出有限；版本 1 无影响 |
| T108 `MotorcycleLeanSteeringLimit` | GAP-6（E2） | 不同车速下转向角上限符合 `asin(L·tan(maxLean)·g/(v²·cos caster))`；前叉角/轴距覆盖；关闭限幅恢复满舵；旧转向模式兼容路径同样受限；与 `GAP-1` 重力联动 |
| T109 `MotorcycleStateRoundTrip` | GAP-6、MOD-8 | 倾角辅助启用状态下保存/恢复/重演，目标倾角/积分/辅助冲量轨迹与基准在容差内一致；禁用切换重置 |
| T110 `VehicleStressLodBenchmark` | H1/H4、MOD-8、MOD-4 | 64/225 车（4 轮）间隔 1 vs 2/0 对照；输出平均/峰值物理步耗时、完整/预测次数、活跃约束、状态哈希；无崩溃/非有限；性能报告记录（非硬阈值） |
| T111 `SettingsRoundTripAndMigration` | MOD-1（F1/G5） | 二进制/JSON 设置记录往返/哈希/边界/未知版本拒绝；`SimulationVersion 1/2` 默认值解析与显式覆盖/继承；`BuildSettingsFromRuntime` 一致性；非法配置错误聚合（含履带/倾角/探针校验） |
| T112 `PhaseHooksOrder` | MOD-9（G2） | 钩子按注册序每步一次调用顺序（PreContact/PostContact/PostSolve）；Pre/PostContact 的命令在本步模块命令之后按注册序施加，PostSolve `Commands=nullptr` 只读；空列表零行为；每钩子命令预算与非法值清洗；禁用/重建/销毁释放；无 UObject/蓝图访问（纯接口） |
| T113 `AngularDampingResponse` | MOD-5（C6）、MOD-6（D1） | 车轮/发动机/电机角阻尼衰减曲线（隐式公式）、默认 0 与旧场景一致；遥测/状态记录；隐式求解启用时与对角阻尼项一致 |

### 4.4 Jolt 基线测试对应（H2）

| Jolt 单元测试（`UnitTests/Physics/WheeledVehicleTests.cpp`） | 对应 Cirrova 场景/CORE |
|---|---|
| `TestBasicWheeledVehicle`（接地直行/转向/制动基本行为） | 既有 T0/T1/T3/T8/T9/T12/T15 + T87/T95 回归 |
| `TestLSDifferential` | T98（速度比限滑模式）+ 既有 T7/T17/T47（摩擦 LSD） |
| `TestFrictionCurveFallingToZero` | T92 + CORE 曲线零点无 NaN |
| `TestSuspensionIndependentOfShapeOrigin` | T88 + CORE 形状原点无关 |
| `TestAntiRollBarStiffness` | T91 |
| `TestRemoveBodyUnderWheels` | T84/T95 + T64（Cluster Union/地面重绑） |
| `TestWheeledVehicleSettingsSaveRestore` | T111 + CORE 设置记录 |
| `TestTrackedVehicleSettingsSaveRestore` | T111/T104-T106 |
| `TestMotorcycleSaveRestoreState` | T109 |

### 4.5 回归矩阵（按里程碑重点 + 全量）

| 里程碑 | 重点回归旧场景（每阶段末仍跑全量 T0-T82 + CORE） |
|---|---|
| J0 | T3/T9/T11/T22/T46/T50/T51/T60/T68 + CORE（曲线/设置） |
| J1 | T0/T4/T5/T6/T8/T11/T13/T14/T18/T19/T21/T24/T42/T50/T51/T53/T54/T55/T60/T62/T64/T66/T71 + T25/T27-T36/T61（模块/钩子相位） |
| J2 | T2/T3/T7/T8/T12/T14-T17/T19/T20/T21/T22/T43-T52/T53/T54/T57/T73/T78/T81 + CORE |
| J3 | T62-T64/T67-T70/T79-T82（网络/重演/缓存） |
| J4 | T0-T25/T27-T31/T33-T36/T40-T82 全量（单轮 DOF 组退化必须完全一致） |
| J5 | T19/T51/T86 + 全量 |
| J6 | 全量 78 + 新增 31 + CORE；性能/构建/边界检查 |

### 4.6 手工验证清单（无法自动断言或需目标环境）

| 编号 | 内容 | 验收方法 |
|---|---|---|
| M-1 | 视觉化调试绘制（RPM 表、目标倾角/车体 Up、悬挂行程、约束/稳定性箭头、履带比） | 开发构建 PIE/独立运行目视；不影响物理（关闭时零开销/数值不变） |
| M-2 | 新默认（版本 2）操控手感与调参体验 | 在 CirrovaExample 中创建/切换一辆版本 2 车辆，人工评估悬挂频率/阻尼、防倾杆、俯仰侧倾约束、轮胎曲线、动态地面接触、履带/摩托；记录与版本 1 的差异 |
| M-3 | 双端网络物理预测（含可选 LOD 间隔 >1 时的重演缓存/预测分工） | 按旧 `Plans/05 §6` 的手工 PIE 双端延迟/丢包清单扩展验证；默认间隔 1 下应与旧行为一致 |
| M-4 | 性能与内存（目标硬件、Shipping/Development） | T110 指标 + 引擎 profiler/physics 统计；对比 T10 基线记录 |
| M-5 | 渲染/音频/表现层未变项 | 按旧 `Plans/05 §6` 既有手工清单继续确认（本轮不改表现绑定/音频/动画节点数据层，但输出字段追加需复核） |

> 物理正确性/状态一致性尽量由自动化覆盖；M-1/M-2/M-4 为品质与调参体验项，未执行时应显式记录为未验证，不计作通过。

---

## 5. 风险、决策与开放问题

### 5.1 关键风险与缓解

| 风险 | 影响 | 缓解/回退 |
|---|---|---|
| Chaos 引擎 API 不可用（凸包扫掠、悬挂参数偏移、约束容器两体/单槽访问、粒子冲量相位） | 部分设计无法按首选路径实现 | `J1-0` 先行探针逐项验证；每项在 `01/02` 已定义降级路径与遥测标志；不阻断其余任务 |
| 两体轮胎约束/组 DOF 改动涉及 Chaos 约束容器与回环冲量 | 回归风险、数值不稳定 | 默认单轮组退化映射保持旧公式；先用 `T95`/解析测试验证；约束路径异常自动回退显式力；保留版本 1 开关 |
| 1D 隐式求解矩阵/active-set 复杂 | 性能/确定性回归 | 限定岛规模阈值与迭代上限；失败/奇异整步回退 PGS（不部分写入）；CORE 解析解与旧场景回归 |
| 履带共享 DOF 与传动拓扑复杂 | 物理错误/工作量大 | J4-0 原型先行；履带轮端组求解复用 J2 容器；旧轮式组大小 1 回归；履带模式不创建容器齿轮箱，复用纯传动状态机 |
| 摩托倾角辅助与俯仰/侧倾约束、静态保持/休眠交互 | 辅助互相打架/抖动 | 配置级开关、安全钳制、输出可观测；文档给出参数关系；回归 T87/T99/T107 |
| `SimulationVersion` 解析与旧资产默认 | 旧场景数值漂移 | 版本 1 保持旧值；新增字段默认 0/空/关闭；`T111` + 全量旧场景回归；CDO 默认版本 1 已由 D1 确认，新载具推荐使用版本 2 |
| 状态记录/布局哈希变更影响网络协议/测试夹具 | 旧测试断言/协议不兼容 | 协议版本随不兼容字段递增；未知键跳过/已知键严格校验；T67-T69/T79-T81 与 `T103` 更新记录；旧 `Plans/04` 语义保持 |
| 物理后端适配层迁移范围大 | 回归/性能风险 | 新代码统一经适配层；J6 逐块迁移、每块回归；验收仅允许 adapter 与两类约束容器实现文件直接包含私有 Chaos 头；热路径内联/批量接口与 T110 性能复核 |
| 新增 31 个场景运行时间/维护成本 | CI 时长增加 | 场景紧凑、超时设置；使用子集回归日常、全量里程碑/CI；共享夹具与 CORE 纯模型分解 |
| 物理调参与测试硬编码阈值 | 引擎/平台差异导致脆弱 | 断言以相对容差/物理不变量为主；性能仅报告；容差与记录在实施日志中 |

### 5.2 已确认默认决策（2026-12-27 确认）

| # | 问题 | 已确认决策 |
|---|---|---|
| D1 | `SimulationVersion` 默认值与版本 2 启用范围 | 组件 CDO 默认仍为 1，既有资产与测试零变化；`SimulationVersion=2` 作为新载具推荐值。版本 2 默认启用：俯仰/侧倾约束、防倾杆约束内、两体轮胎约束、隐式岛求解、休眠门控、升挡门控、圆柱模式使用真凸包探针（不改变默认探针模式）、世界 Up 坡面判定、弹簧几何夹角补偿（`bUseGeometryCompensation=true`）；不默认改变轮胎摩擦合成公式（需重新标定）与角阻尼（0） |
| D2 | 真圆柱探针实现与性能 | 12 边凸包（`CylinderConvexSides` 可配、凸半径比例 `CylinderConvexRadiusFraction` 可配）+ 射线回退；若 `ShapeSweep` 不支持凸包则胶囊/加密射线包络降级并显式标志，版本 1 保持 3 射线 |
| D3 | 两体轮胎约束替代显式地面反力 | 版本 2 默认启用两体约束并关闭 `ApplyGroundReaction`；旧开关保留为回退；接受动态物体被车辆明显推动的物理结果 |
| D4 | 履带拓扑与传动方案 | 采用 `FTrack`（比例耦合单元）+ `FTrackPair`（`VelocityRatio` 约束）+ `FCirrovaTrackedDrivetrainRuntime` 扭矩注入，不把履带硬套开式差速器；履带模式不创建容器发动机/离合器/齿轮箱节点（共享纯传动状态机与发动机公式） |
| D5 | 摩托倾角辅助归属 | 车辆级辅助运行态 + `CirrovaEngine` 纯模型（非模块效应器），因需接触冲量、车轮基与转向钳制；提供安全钳制与 `SmoothingTimeConstant` 现代选项 |
| D6 | 物理后端边界范围 | 新代码从 J1 起经 `FCirrovaPhysicsAdapter` 调用；J6 完成既有私有头调用迁移；直接包含私有 Chaos 头的文件仅限 `Private/CirrovaPhysicsAdapter.*`、`Private/CirrovaWheelFrictionConstraints.*`、`Private/CirrovaVehicleStabilityConstraints.*`；其余插件源与头文件经适配层/不透明类型访问；公共头中经适配层的类型按阶段逐步重命名消除 |
| D7 | 状态记录与网络协议 | 新增字段按 schema 版本递增，旧版本记录按现有策略整体拒绝；更新布局哈希与测试夹具；协议升级说明随实现写入 README/Limitations |

> 上述 D1-D7 已由需求方确认并作为本计划实现基线；后续如需调整，须同步修订 `00`、`01`、`02`、`03` 与本记录，并保持矩阵能力项与测试验收不变。

---

## 6. 核对记录（设计阶段）

### 6.1 计数与覆盖核对

- 矩阵 46 行：`已有` 10（A1、B4、B7、C1、C5、C7、C9、D3、F4、H4）、`部分` 25、`缺失` 10（A3、A5、B3、B10、C4、D5、E1、E2、G4、H1）、`不纳入` 1（G1），与 §1 各域小计一致。
- 判定 46 行：`保留` 9、`增强` 15、`新增` 8（A3、A5、B10、C4、E1、E2、G4、H1）、`现代化` 13（A4、A6、B2、B3、B6、B8、C8、C9、D5、F1、F2、G5、G6）、`不纳入` 1（G1）。
- 设计落点覆盖：全部 8 个新增项由 `GAP-1..GAP-6` 与 `MOD-9`/验证计划承接；13 个现代化项由 `MOD-1..MOD-9` 承接；15 个增强项均有对应任务（J1-2/J1-3/J1-5/J1-7/J2-2/J2-3/J2-4/J2-5/J2-7/J2-8/J3-3/J3-5/J5-2 等）；9 个保留项作为回归护栏列入 §4.5。
- 既有 78 场景 + `CORE` 不修改语义；新增场景 T83-T113 共 31 个；无旧编号复用/冲突（T26/T32 仍空缺，T83 起连续）。
- 文档自洽检查：所有 `MOD-*`/`GAP-*` 编号在 00、01、02、03 间可解析；无未决问号占位；版本 1 默认行为与 `SimulationVersion 2` 现代默认值在 `01 §10` 与 `02` 各自章节一致；阶段编号 J0-J6 全局一致。
- 多轮核对与修订记录见 `04-Cross-Check-and-Verification-Log.md`；D1-D7 已于 2026-12-27 确认并回写至 §5.2。
- 路线约束：未引入 Jolt 类层次、RTTI/ObjectStream、`PhysicsSystem` 架构或新后端；未改变端口图唯一真相、求解器内约束优先、原生悬挂为主/显式力回退、模块/控制图线程边界。

### 6.2 待实现阶段确认事项（不影响当前设计交付）

1. `J1-0` 引擎 API 探针结果会决定以下首选实现是否成立：凸包圆柱扫掠、防倾角/ARB 的原生悬挂参数偏移、稳定性/两体/组约束容器的 Chaos 注册细节、粒子冲量相位。
2. `J4-0` 确认组 DOF 在 Chaos 约束容器中的更新/回读方式，必要时按设计文档 §5.3 调整接口但保持 T104-T106 行为验收。
3. D1-D7 默认决策如无覆盖即按本文件执行。
