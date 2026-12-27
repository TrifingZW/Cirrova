# 交叉核对与验证记录

日期：2026-12-27
范围：`Plugins/Cirrova/Docs/Plans/00`–`06` 计划文档的编写、多轮交叉核对与修订记录。本阶段为**计划文档交付**，未修改任何插件源码、未执行编译/运行验证（见 §6）。

## 1. 核对方法与轮次

| 轮次 | 方式 | 覆盖对象 | 产出 |
|---|---|---|---|
| R1 自查 | 逐行对照基线源码与 Cirrova 现有源码检查矩阵/设计初稿 | `00`–`05` | 发现并修正笔误、阶段命名、能力归属错误、内部矛盾（见 §2） |
| R2 独立审阅（3 名只读审阅者） | ① 基线能力覆盖审阅（ChaosModularVehicle/SingularisMorphVehicle/ChaosVehicles 源码逐项对照矩阵）② Cirrova 可行性审阅（现有源码 + UE 5.9 引擎头文件）③ 测试/边界/一致性审阅（计划文档 + CirrovaTests 源码） | `00`–`05` + 源码 | 共报告阻断/高危问题若干（见 §3-§5），已逐项修订或登记 |
| R3 修订后复核 | 修订后重新对照每项审阅意见与计划落点；机械扫描阶段/命名/计数/残留错误；检查各文档交叉引用一致性 | `00`–`06` | 修订完成清单（§3–§5）、残余待验证项（§6）、待用户确认决策（§7） |

> R2 审阅者均为独立只读审阅，未修改文件；R1/R3 的文档修订由主流程完成。

## 2. R1 自查发现与修订

| 问题 | 修订位置 |
|---|---|
| 能力矩阵阶段列使用 `P0-P8` 与优先级 `P0/P1/P2` 混淆 | 统一改为里程碑 `M0-M8`；矩阵 §0.8 与 05 §1 统一 |
| 矩阵总览计数与逐行状态不符（B 域缺失数、总计数） | 按逐行状态重算：合计 93 行 = 已有 15 / 部分 30 / 缺失 45 / 不纳入 3；B 域 = 3/3/4 |
| 引用不存在的参考符号/文件（`VehicleSimEnum.h`、`ResolveRigidParticleHandle` 归属等） | 修正为 `EngineModule.h`、`SingularisMorphVehicleSimulationCU.cpp::CacheRootParticle` + `ChaosSimModuleManagerAsyncCallback.cpp::ResolveRigidParticleHandle` 等 |
| 矩阵 E1 翼面控制输入写为 Steering（基线为 Yaw） | 改为 Wing→Roll、Rudder→Yaw、Elevator→Pitch |
| 现状误判：`AirDensity` 已存在于 Cirrova、角阻尼机制混淆 | A3/A4 拆分气动角阻尼（模块扭矩）与物理体 EtherDrag 阻尼；更正 AirDensity 现状 |
| D1 / 02 §6.1 虚构 `FCirrovaSuspensionConfig`/`FCirrovaSuspensionRuntime` | 统一为现有 `FCirrovaWheelConfig` 悬挂字段 + 新增 `SuspensionForceEffect` |
| 矩阵/文档字段名不一致（MaxRotationVelocity、bSuppressCollisionWhileSimulating/bSuppressWheelCollision、Telemetry 头文件名、ModuleOutput 名称等） | 统一为 `MaxRotationVelocityRadPerSec`、`bSuppressCollisionWhileSimulating`（后进一步统一到 `FCirrovaVisualBinding::CollisionMode`）、`CirrovaVehicleTelemetry.h`、`FCirrovaModuleOutput`；在 02 §0 增加字段字典说明 |
| 多处“？”/未决“或”式表述 | 逐项定案并从正文移除问号（残余问句清理见 R3） |
| 部分测试编号/文档份数描述不一致（T37+、7 份文档、T0-T36） | 统一为新增从 T40 起、旧集合 T0-T25/T27-T31/T33-T36 + CORE、文档 7 份（含本文件） |

## 3. R2 审阅意见：基线能力覆盖（审阅者 1）及处置

| # | 问题摘要 | 严重度 | 处置/落点 |
|---|---|---|---|
| 1 | 未定义 pulse 的 `ClearAfterConsumed` 语义，多子步会重复换挡；缺少缓冲动作/Decay 标志/配置比较 | 高 | 矩阵 F2 更新；01 §2.2/§5.1/§5.3 增加 `ClearAfterConsumed`、缓冲动作、配置比较；02 换挡脉冲；04 状态/录制；T40/T79 覆盖 |
| 2 | 自动倒挡基线实为 `Reverse` 输入而非制动触发；制动触发是新增设计 | 高 | 矩阵 B4/B8、01 §5.4、02 §3.1/§3.3 改为 Reverse 输入驱动、自动挡有效时启用；`bAutoReverseFromBrake` 明确为可选新增默认关闭 |
| 3 | 将 LSD/中央差速/多轴/多原动机误标为基线能力 | 高 | 矩阵 B5/H1 重写：基线仅开式差速 + FWD/RWD/AWD 前后分配 + 单原动机/离合/变速箱/轮轴；Cirrova 现有 LSD/中央差速/多轴作为现代扩展（保留但标注非基线必需） |
| 4 | 模块化基线 `TransmissionEfficiency` 为死参数，仅经典路径使用 | 高 | 矩阵 B9 标注“修正基线缺口”；02 §3.5 定案运行时期望扭矩补偿模型（不再保留求解器约束行方案）；05 M2-2/T49 同步 |
| 5 | 引擎软限速/超速反拖/接合允许低于怠速与计划不符 | 高 | 矩阵 B1 更新；02 §1.1 增加 `EngineRevLimitSoftBand`（默认 0 保旧）/`EngineOverRevBrakeScale`（默认 0）/`bClampEngineMaxOmega`（默认 false 保旧）；§1.2 取消怠速硬下限，注明接合可被拖低 |
| 6 | I3/I5 将转向角列为基线网络状态（基线未复制） | 高 | 矩阵 I3/I5 标注“计划新增，基线未复制”；04 §3.3 明确其为本计划补齐重演确定性的增强项 |
| 7 | A2 引用不存在的 `ResolveRigidParticleHandle`（Singularis 中） | 中 | 矩阵 A2 修正为 `ModularVehicleAsyncCallback.cpp::ResolveRigidParticleHandle` + `SingularisMorphVehicleSimulationCU.cpp::CacheRootParticle` |
| 8 | B1 引用不存在 `VehicleSimEnum.h` | 中 | 矩阵 B1 修正为 `EngineModule.h`/`SingularisMorphVehicleEngineSimModule.cpp` |
| 9 | E1 控制输入写错、升力中心移动细节不足 | 中 | 矩阵 E1 改为 Roll/Yaw/Pitch 并补 `CalcCentreOfLift`；02 §7.3 增加 `ChordM` 参数与升力中心偏移公式（写入 schema） |
| 10 | A3 `AirDensity` 已存在；两套角阻尼机制混淆 | 中 | 矩阵 A3/A4 与 02 §7.1 拆分 `AeroAngularDamping`（模块扭矩）与物理体 EtherDrag 覆盖（A4）；复述 `AirDensity` 已存在 |
| 11 | D7/C13 CVar 名称/默认/缓存启用条件不准确 | 中 | 矩阵 D7/C13 修正；04 §5.4 补缓存启用条件、动态刚体失效、CVar 名称/默认差异；02 §5.8 标注基线条默认 true |
| 12 | G6 休眠/唤醒描述超出基线 | 中 | 矩阵 G6 与 01 §5.1 明确唤醒 = 控制输入非零/KeepAwake/显式模块力（标注为新增扩展） |
| 13 | J10 引用不存在 `ResetMeasurements` | 中 | 矩阵 J10 改为 `FPerformanceMeasure::ResetAll` + 调试参数/CVar；03 §7.5 保持自建 API |
| 14 | E4 混入 Cirrova 自有模块系统能力，遗漏黑board/延迟力标志/状态标志/树处理序/默认态跳过等 | 中 | 矩阵 E4 重写区分基线能力与 Cirrova 现代能力，并注明这些概念以 01/02 上下文/命令缓冲语义表达、不引入 `FSimModuleTree` |
| 15 | 输入回放/配置比较遗漏 PT 帧号缓冲与类型+标志比较 | 中 | 矩阵 F1/F2、01 §5.2、04 §7.1 补充 PT 按步索引回放与配置比较规则 |
| 16 | H2 遗漏 Reparent/原位 WheelSpeedLimit 路径 | 中 | 矩阵 H2、01 §9.1 增补 `TryReparentPart/TrySetWheelSpeedLimit`（同一计划协议/状态迁移）；T63 增加断言 |
| 17 | A1/G4/H3 遗漏外部代理注入、物理状态重建事件、PhysicsAdapter SPI 边界 | 中 | 矩阵 A1/G4/H3、01 §7.1/§7.4 增加 `SetPhysicsProxyOverride` + 状态变更事件；`TryApplyParts` + 可选 tracker 明确为受控替代；不引入完整 PhysicsAdapter/MappingSubsystem |
| 18 | J1/J2/H5 动画细节（BoneName 映射、TeleportPhysics、离地伸张、TransformOffset） | 中 | 矩阵 J1/J2/H5、03 §2.1–2.3 补统一视觉绑定/ComponentOffset/离地伸张/相对变换 vs TeleportPhysics/BoneName/BoneReferenceSignature；02 §6.3 输出补离地语义 |
| 19 | C5/C6/C7 基线 ABS/TC 0.98、手刹并入 BrakeTorque 受 ABS、自动手刹有符号车速等 | 中 | 矩阵 C5–C7、02 §5.5 明确保留 Cirrova 现代模型并逐项标注与基线差异；T52 覆盖 |
| 20 | D1/D2/D3 基线默认值与约束系数差异、trace complex 实际无效 | 中 | 矩阵 D1–D3、02 §6.1–6.3 标注基线默认 100/系数/`bSuspensionTraceComplex=true`；明确 Cirrova 约束仅压缩区间 |
| 21 | C12 基线碰撞抑制构造器默认 Block 与注释冲突 | 中 | 矩阵 C12、01 §9.4、02 §5.9 明确采用 QueryOnly + 全忽略修正；T56 验证自命中 |
| 22 | A5 `ResetVehicleState` 基线销毁重建物理状态，与计划语义不同 | 中 | 矩阵 A5、01 §10 改写为 PT 步边界状态清零（不重建物理状态），文档说明差异 |
| 23 | 基线 Motor/Axle 抽象类无网络状态 | 中 | 矩阵 B2/I3、04 §3.3 增加状态记录（电机/轮轴由自建记录覆盖） |
| 24 | J9 调试物理开关遗漏（SuspensionRaycastsEnabled/DisableForces/ShowForces/ShowMass 等） | 中 | 矩阵 J9、03 §7.1 CVar 表补齐 |
| 25 | D6 悬挂输出字段与离地动画语义不完整 | 中 | 矩阵 D6、03 §2.2 补全离地伸张语义；02 §6.3 输出字段 |
| 26 | 转向速率选择与 SpeedSteeringCurve 归一化与基线不同；符号反转用例遗漏 | 中 | 02 §5.4 更新为 `|target|>|current|` 选升/降速率，定义速度来源（轮地前向速度或底盘前向）、曲线点类型/钳制 [0,2]；明确旧兼容模式保 T19/T21 |
| 27 | 行号漂移与证据措辞（B6 README、E3 延后范围等） | 低 | 矩阵相关行改写（B6 改组件字段、E3 措辞调整、D4 路径补全ChaosVehicles，行号引用避免过度依赖） |
| 28 | 若干边界/默认值不清（触底容差、SlipAngleLimit 修正性质、trace complex 默认、E3 措辞） | 低 | 02 §6.1/§6.3 定 `SuspensionBottomOutTolerance=0.005m`；§5.3 标注 SlipAngleLimit 实现为有意修正；§5.6 `bSuspensionTraceComplex=true`；矩阵 E3 措辞修正 |
| 29 | 场景数量/名称（T26/T32 空缺、T37+） | 低 | 05 M0/M6 与矩阵 K1 写明实际集合与 T40+ 新编号；T37-T39 保留未用 |
| 30 | 空快照语义需与基线一致（初始空快照幂等，已有模块才清空） | 低 | 01 §9.1、矩阵 H3、T65 明确 |

## 4. R2 审阅意见：Cirrova 可行性与引擎接口（审阅者 2）及处置

| # | 问题摘要 | 严重度 | 处置/落点 |
|---|---|---|---|
| 1 | `ShouldCreatePhysicsState()` 默认 false，`OnCreatePhysicsState` 不会触发；生命周期顺序写反 | 阻断 | 01 §7.4 重写：要求覆写 `ShouldCreatePhysicsState` 返回 true，OnCreate 幂等初始化 + 根/调度器就绪重试，BeginPlay 配置校验；矩阵 G4；05 M5-1；T62 |
| 2 | UE 5.9 `FNetworkPhysicsData` 无虚 `NetSerialize/DeltaNetSerialize`；StructOps 回调为非虚成员，delta 在 `NetSerialize` 内处理 | 阻断 | 04 全文重写 §2/§3.2/§3.3/§3.5：USTRUCT/GENERATED_BODY/TStructOpsTypeTraits/非虚 NetSerialize/DeltaSourceData；明确 legacy 数据在 PT 调用 `ApplyData/BuildData`，通过 `FCirrovaNetworkBridge` 隔离 |
| 3 | `UNetworkPhysicsComponent` 构造期条件创建导致 CDO 不一致/初始化未就绪 | 阻断 | 04 §5.1：运行时在 Owner 上创建/注册并等待就绪再 `CreateDataHistory`；失败告警退回本机；T70 |
| 4 | `CirrovaModules` 缺 `CirrovaEngine` 依赖；`CirrovaEngine` 需保持无 UE 类型 | 阻断 | 01 §1.3、05 §3.4 增加 `CirrovaModules -> CirrovaEngine`；02 §0.6 明确纯模型仅标准库/POD；文件地图与 Build.cs 更新 |
| 5 | `WriteTorque` 是覆盖写，新注入互相覆盖 | 阻断 | 01 §8/02 §1.2/§3.5/B7/05 M2-2b：新增 `AddTorque` 累加 + 固定写入顺序审计；保留 `WriteTorque` 语义 |
| 6 | GT 直接访问/修改 PT `GetStateHistory_Internal` 不安全；历史重建无法保证 | 阻断 | 04 §5.1/§3.3 改为自描述记录、不修改引擎历史、旧帧按协议/布局/记录版本跳过；删除历史帧强制重建项（05 M6-6 更新） |
| 7 | 计划对象不可变假设与 `AppliedTriggerLevels` 等 PT 可变字段冲突；修订号权威未定 | 阻断 | 01 §3/§4.2/§5 拆分不可变计划 vs PT 运行态；修订号由组件 GT 单一权威（初始 1、接受 +1、失败不变）；T29/T34/T35 回归风险表更新 |
| 8 | 网络接口细节：`CompareData` 默认 true、`ValidateData` 默认空、`IsDefaultState` 不存在 | 阻断 | 04 §2/§3.2/§3.3 明确实现 `CompareData/ValidateData` 与容差；移除 `IsDefaultState` 引用；M0-6 探针 |
| 9 | `InjectInputsExternal` 不能强转 `GetRewindCallback()`；应用自有 `ESimCallbackOptions::InjectInputsExternal` | 严重 | 01 §6.1、04 §2/§5、矩阵 G2 改为自有回调覆写 `OnInjectInputs_External` + `ProcessInputsInternal`；M0-6 探针 |
| 10 | `GetPhysicsProxyPublic`/`GetBodyInstance` 对 ClusterUnion 不存在；粒子身份变化未重绑；`GroundProxy` 裸指针跨步悬垂 | 严重 | 01 §7.1/§7.2、04、05 M5-2 改用 `UClusterUnionComponent::GetPhysicsProxy()` + `GetPhysicsObjectHandle()`；`BindTireConstraints` 校验粒子身份并重绑；地面引用句柄化/当步使用 |
| 11 | 本地控制权威优先级自相矛盾 | 严重 | 04 §4.2 固定优先级：SimulatedProxy 强制 false > 显式 override > NetworkPhysicsComponent::IsLocallyControlled > 预测关闭单机默认 local |
| 12 | 离合默认 `Clutch=1`（分离）与需求矛盾、非有限输入处理自相矛盾 | 严重 | 02 §2 默认改 `Clutch=0`（接合）；非有限按中性 0；T44/T78 |
| 13 | 滑移停止条件默认永不成立（stopRatio=0） | 严重 | 02 §5.7 改为 `(stopRatio <= 0 || |slipRatio| < stopRatio)`；T54 |
| 14 | SlipModifier=0 在应用条件被排除 | 严重 | 02 §5.3 条件改 `SlipModifier < 1`（含 0）；§8 同步；CORE/T50 |
| 15 | Fx 需求公式量纲错误（`RelaxedSurfaceSpeed/R - GroundSpeed` / R*dt 等） | 严重 | 02 §5.3 改为 `EffectiveInertia * (RelaxedSurfaceSpeed - GroundSpeed) / (R*R*dt)`；CORE 对照 |
| 16 | 转向速率选择与基线不同、SpeedSteeringCurve 归一化未定、车速来源含 `3.6*?` | 严重 | 02 §5.4 重写：`|target|>|current|` 升速否则降速；车速 = 轮地前向速度 m/s×3.6 或底盘前向；曲线点类型/校验/钳制；旧兼容模式；T51 |
| 17 | 气动速度阈值 1e-4 与 1.0 并存 | 严重 | 02 §7.1 定 `AeroMinSpeed=1.0` 保留旧阈值，删除 1e-4 业务阈值；T9/T60 |
| 18 | TCS 逐轮字段与“仅全局调制”冲突 | 严重 | 02 §5.5 定案：全局油门调制 + 逐轮开关仅决定是否参与打滑检测；矩阵 C6、T52 同步 |
| 19 | `EngineEnabled` 通道缺失，点火未关 EngineEnabled、EndPlay 闸门未定义、客户端请求未定义 | 严重 | 01 §5.1 默认通道/API 新增 EngineEnabled/SetEngineEnabled；02 §1.1/§1.2 语义；03 §4.4 点火同时控 Throttle+EngineEnabled、EndPlay 恢复、Server RPC、PreviousStateForRep；T74/M-7 |
| 20 | 时间膨胀补偿与 dt 已膨胀双重换算 | 严重 | 01 §2.2/§10、02 §6.3 固定：积只用 sim dt（已含膨胀）；前瞻补偿仅 TimeDilation<1 时 `|v·axis|*simDt/TimeDilation`，上限 `min(2R, MaxLength)`；T55/CORE |
| 21 | 视觉组件存在两套配置（VisualComponent vs VisualBindings）及命名/默认冲突 | 严重 | 01 §9.4、02 §5.9、03 §2.1 统一为 `FCirrovaVisualBinding`（ComponentOffset/CollisionMode/Auto 默认轮抑制）；T56/T66 |
| 22 | 最大转速“取较大值”语义矛盾、字段名不统一 | 严重 | 02 §5.7、矩阵 C14、T53 改为 min(非零配置上限, 非零动力链折算上限)，双 0 不限；统一 `MaxRotationVelocityRadPerSec` |
| 23 | 翼面/推进器规格未决公式、GraphTypeId 不确定、schema 缺参数 | 严重 | 02 §7.3/§7.4 定案：Aerofoil GraphTypeId=6、`ChordM` 入 schema、Gate/受力公式；Thruster 统一公式与 UseThrottle 优先级；矩阵 E1/E2；T58/T59 |
| 24 | 转向配置字段名/作用域（全局 vs 槽位）不一致 | 严重 | 02 §5.1 与 §5.4 统一字段表与继承关系；01 §11 增加 `SteeringTypeOverride` 避免默认值歧义；T51 |
| 25 | 状态保留矩阵对“移除后同 StableId 重新加入”未定 | 严重 | 01 §3.1/§9.2 增加有界回收表规则（同 StableId 恢复轮角/转向/ABS/TCS，事件基准重置）；T63/T65 |
| 26 | 控制图输出触发语义 01 与 02 不一致（阈值 bool vs 浮点） | 严重 | 01 §5.3/02 §7.2 统一为浮点 TriggerLevel 直写；旧模块 `bTriggered = TriggerLevel>0.5`；T61 |
| 27 | 协议版本 vs 布局哈希拒绝策略矩阵与 04 不一致 | 严重 | 矩阵 I6 与 04 §3.5 统一：协议整包拒绝、布局/记录级跳过；T67/T69/T80 |
| 28 | 阶段出口与测试矩阵不一致、回归列表缺项、T57 归属不明 | 严重 | 05 §1 出口表补全回归清单与 T57 归属（M2 构建 + M5 完整）、M1-M7 出口重写 |
| 29 | T40-T77 覆盖缺口（A4/A5/G1/B6/C9/C12/C13/D4/D7/H4 等）与边界无验证映射 | 严重 | 05 测试矩阵重写并新增 T78-T80；02 §8.1 增加边界→验证映射；T40-T80 全部覆盖 |
| 30 | 无法自动化场景无手工步骤、T42/T70/T72 未定自动化方式 | 严重 | 05 §6 新增手工清单 M-1..M-11；T42 定为 CORE Alpha + 运行时 smoke；T70/T72 增加测试 seam 与手工判据 |
| 31 | 01 §1.3 依赖表与 03/05 无 Metasound 决定冲突 | 严重 | 01 §1.3 删除 Metasound/AudioExtensions，统一使用 `UAudioComponent`/`USoundBase`/`ISoundParameterControllerInterface` |
| 32 | 现有测试兼容风险清单不全（PTO 锚点、转向瞬态、静态摩擦 sqrt、WriteTorque、触发电平类型、GetEngineRPM 符号等） | 严重 | 01 §12 扩充风险表；02 §"0" 兼容策略；05 M2/M3 回归清单 |
| 33 | 字段/结构名引用错误或不统一（FCirrovaSuspensionConfig/FCirrovaWheelTireConfig 归属/FCirrovaNetwork 名称等） | 一般 | 统一到 02 §0.7 与 03/05 最新命名；C1/H4 与 02 §5.1 对齐 |
| 34 | `ExecutionGraph`/模块触发电平 `uint8` 接口变更未列文件 | 严重 | 01 §5/02 §7.2/05 M1-3/M4-1 明确 `TriggerLevels`、`AppliedTriggerLevels`、`Inputs::Levels` 改 float/并行数组并保留 bool 包装 |
| 35 | `FCirrovaModuleContext` 新增字段无 GT→PT 数据来源 | 严重 | 01 §5.1 异步输入附带 `CurrentTimeDilation/AirDensity/Gravity` 等；02 §7.2 标注来源；05 M1-3/M4-1 |
| 36 | `UAudioComponent` 需碰撞通知/ Tick 设置；动画节点 UHT 宏与线程快照；AHUD 签名 | 一般 | 03 §2.3/§3.2/§7.2 补充 |
| 37 | 测试基础设施缺口（Cluster Union、动态地面、固定步、事件捕获、视觉/音频/Audio 测试夹具） | 阻断（对计划可执行性） | 05 §4.2 增补具体夹具/API 清单；M0-4/M0-6；T62-T72 对应 |

## 5. R2 审阅意见：测试/边界/一致性（审阅者 3）及处置

| # | 问题摘要 | 严重度 | 处置/落点 |
|---|---|---|---|
| 1 | `WheelStates` 语义在 01 与 03 矛盾 | 阻断 | 01 §2.1/§6.1/§12 统一：`WheelStates` 保持最新原始输出；`InterpolatedWheels` 单独存放供动画；T42 |
| 2 | 测试辅助不足以实现 T64/T65/T56/T57/T70（静态地面、无 ClusterUnion/视觉/音频夹具、SetInputs 钳负挡、无固定步/事件捕获） | 阻断 | 05 §4.2 全面增补夹具清单与 API；T57/T64/T65/T56 更新；M0-4/M0-6 |
| 3 | 网络状态清单遗漏 Clutch/TCS/bAutoShiftArmed/Initialize 等 | 阻断 | 04 §3.3 权威清单补齐；01 §4.3 对齐；T68/T80 |
| 4 | 传动效率模型未定案/字段范围矛盾/bUseGearEfficiency 幽灵字段 | 阻断 | 02 §3.5 定案运行时期望扭矩补偿；字段 `TransmissionEfficiency` (0,1]；05 M2-2 更新；T49 |
| 5 | 矩阵无逐行优先级导致闭合判据不可执行 | 严重 | 矩阵 §0.7/§4 改为按阶段列 M0-M7 验收；逐行细则见 §4 |
| 6 | 换挡事件首帧规则自相矛盾 | 严重 | 02 §3.3/03 §5.1 统一：首次非空挡仅建基准不广播；空挡不广播；之后变化广播 |
| 7 | 逐轮触地首帧基准含糊/含问号 | 严重 | 03 §5.1 明确：载具首帧按 false→true 广播（保持旧整车行为）；重建新增轮/回收轮初始化为当前输出不广播；T54 |
| 8 | 滑移停止条件默认不成立 | 严重 | 02 §5.7 修复（同审阅者 2 #13） |
| 9 | SlipModifier=0 条件冲突 | 严重 | 02 §5.3/§8 统一（同审阅者 2 #14） |
| 10 | Fx 需求公式量纲错误 | 严重 | 02 §5.3 修正（同审阅者 2 #15） |
| 11 | 转向速度 `3.6*?` 占位符与速度来源未定 | 严重 | 02 §5.4 定案（同审阅者 2 #16） |
| 12 | 触底容差默认未定/多个候选值 | 严重 | 02 §6.1/§6.3 定 `0.005 m`；T54/T55 |
| 13 | 气动速度阈值并存 | 严重 | 02 §7.1 `AeroMinSpeed=1.0`（同审阅者 2 #17） |
| 14 | TCS 逐轮开关与全局调制冲突 | 严重 | 02 §5.5 定案（同审阅者 2 #18） |
| 15 | EngineEnabled 缺失/点火未关引擎/EndPlay 闸门/客户端请求 | 严重 | 01 §5/02 §1/03 §4.4 修复（同审阅者 2 #19） |
| 16 | 时间膨胀补偿与 dt 双重换算 | 严重 | 01 §10/02 §6.3 定案（同审阅者 2 #20） |
| 17 | 视觉组件两套配置冲突 | 严重 | 统一 `FCirrovaVisualBinding`（同审阅者 2 #21） |
| 18 | 最大转速取较大值矛盾 | 严重 | 02 §5.7 改 min 语义（同审阅者 2 #22） |
| 19 | 翼面/推进器未决公式/schema 缺参数/GraphTypeId | 严重 | 02 §7.3/§7.4 定案（同审阅者 2 #23） |
| 20 | 转向配置作用域/字段名不一致 | 严重 | 02 §5.1/§5.4 统一（同审阅者 2 #24） |
| 21 | 离合默认/非有限输入矛盾 | 严重 | 02 §2 默认 Clutch=0，非有限按 0（同审阅者 2 #12） |
| 22 | 被移除轮重新加入状态未定义 | 严重 | 01 §3.1/§9.2 增加回收表规则（同审阅者 2 #25） |
| 23 | 控制图输出触发电平语义冲突 | 严重 | 01 §5.3/02 §7.2 统一（同审阅者 2 #26） |
| 24 | 协议版本/布局哈希拒绝策略不一致 | 严重 | 矩阵 I6/04 §3.5/§4 统一（同审阅者 2 #27） |
| 25 | 阶段出口与测试里程碑/回归清单不一致 | 严重 | 05 §1 更新并补全回归清单；T57 分配 M2（构建）与 M5（完整）；M7 出口含旧场景全量回归 |
| 26 | T40-T77 覆盖缺口与边界无验证追踪 | 严重 | 05 测试矩阵重写 + T78-T80；02 §8.1 验证映射；CORE 列表扩充 |
| 27 | 手工清单缺失/不可自动化项无明确方案 | 严重 | 05 §6 新增 M-1..M-11；T42/T70/T72 明确自动化/手工方式 |
| 28 | 01 依赖表与 03/05 Metasound 冲突 | 严重 | 01 §1.3 已更新无 Metasound 依赖，仅必要 UMG/Slate/AnimGraphRuntime 可选/NetCore 可选 |
| 29 | 06 文档被引用但不存在；文档份数描述不一致 | 一般 | 本 `06-Cross-Check-and-Verification-Log.md` 已创建，7 份文档齐全 |
| 30 | 统计计数口径不一致（B 域） | 一般 | 矩阵总览按逐行重算：B=3/3/4/0，总计 15/30/45/3；§0.7 给出计数/验收口径 |
| 31 | 通用名称/单位/字段字典缺失 | 一般 | 02 §0 新增纯模型边界/字段字典约定；各子系统表统一字段名与单位 |
| 32 | 阶段/测试/文件地图不一致（纯模型头占位阶段、M5-6 缓存归属、M7 依赖等） | 一般 | 05 M0-3/M5-6/M6-5/§3.2/§3.3 更新；依赖关系明确 |
| 33 | 现有类型名 `FCirrovaSuspensionConfig` 不存在、测试辅助与现有 API 差距 | 一般 | 02 §6.1/05 §4.2 修正（同审阅者 2 #33 与审阅者 3 #2） |
| 34 | `bSuspensionTraceComplex` 默认值/行为、`ActorsToIgnore` 类型、响应配置未定 | 一般 | 02 §5.6 定 `bSuspensionTraceComplex=true`（无独立作用）、`TObjectPtr<AActor>`、明确通道/响应过滤规则 |
| 35 | Event 名称/可选性未定（锁止事件等） | 一般 | 03 §5.1 全表定名与委托类型，锁止事件列为交付项 |
| 36 | `Socket` 优先级冲突 | 一般 | 03 §6 统一显式列表优先 |
| 37 | `ShowDebugInfo` AHUD 五参数/绑定归属未定 | 一般 | 03 §7.2 明确签名与对称解绑/按 World 过滤 |
| 38 | 性能测量使用渲染 dt/数据来源未定 | 一般 | 03 §7.5 明确使用输出 `ForwardSpeedMps/ChassisLocationCm` + 物理 dt；输出契约补充字段 |
| 39 | 绑定发射/点火 OnRep/客户端 RPC 无细则 | 一般 | 03 §4.4 补 Server RPC/PreviousStateForRep/EndPlay 恢复；T74/M-7 |

## 6. R3 修订后复核与验证状态

### 6.1 已执行的静态复核

- **文档交叉引用**：7 份文档（`00`–`06`）互相引用的章节/标题均存在；`05 §6` 手工清单编号 M-1..M-11 与 `03`/`04` 中的引用一致；`00` 矩阵阶段列为 M0-M7；优先级说明与闭合判据可执行。
- **机械扫描**：计划文档中已无未决问号占位符（“？”/`?` 仅在 Markdown 问号或字段说明中无害出现；关键实现项无“待定/？”）；无 `MetasoundEngine`/`AudioExtensions` 依赖要求（仅说明不依赖）；无 `Phase 6`/`P0-P8`/`T0-T36` 旧口径；旧错误名 `GetPhysicsProxyPublic`、`FCirrovaSuspensionRuntime`、`bUseGearEfficiency`、`GetStateHistory_Internal` 修改访问等已从设计正文移除或标注为基线差异/禁止项。
- **计数复核**：矩阵 93 行 = 已有 15 / 部分 30 / 缺失 45 / 不纳入 3；各域合计与总览一致（A 0/4/1/0、B 3/3/4/0、C 3/7/6/0、D 4/1/3/0、E 2/2/3/0、F 1/1/5/0、G 1/5/3/2、H 0/1/5/0、I 0/0/7/1、J 0/3/8/0、K 1/3/0/0）。
- **兼容性复核**：现有测试断言点（T3/T7/T9/T14/T16/T17/T19/T21/T22/T25/T27/T29/T34/T35/T36 + CORE 精确值）均列入 01 §12 与 05 §1 回归清单，且对应默认值/兼容模式被明确（PTO 锚点、手动挡换挡时间 0、旧转向兼容模式、气动阈值 1.0、效率 1.0、引擎软限速/钳制默认关闭、`WheelStates` 原始语义）。
- **约束遵守**：未引入参考项目的组件层级拓扑/强引用拓扑、`FSimModuleTree` 作为拓扑源、GeometryCollection/SimCollection、外力路线替代；`CirrovaContainer`/`CirrovaEngine` 无 UE 依赖不变；计划保留端口图/编译计划为唯一拓扑真相。

### 6.2 尚未验证（实施阶段必做）

| 项 | 原因 | 计划落点 |
|---|---|---|
| 编译与 UHT | 计划阶段未修改源码，未执行编译 | M0/M0-6 编译探针 + 各里程碑 |
| 自动化测试执行 | 未生成新测试代码；旧测试基线可在 M0-5 执行并记录到本文件后续章节 | M0-5、各里程碑 |
| 引擎接口实测（`ShouldCreatePhysicsState` 时序、`UNetworkPhysicsComponent` 运行时注册、legacy `BuildData/ApplyData` 调用时机、`CreateSuspension`+ClusterUnion 物理对象、`FAnimNode` 依赖、`AHUD::OnShowDebugInfo`、`ISoundParameterControllerInterface`） | 需编译探针/运行日志 | M0-6 / M6-1（结果追加本文件） |
| 双端 PIE/网络延迟丢包、音频、骨骼动画、Widget 视口、统一 ShowDebug | 需运行环境与渲染 | 05 §6 M-1..M-11 |
| 性能数据与阈值标定 | 需实现后实测 | M8-4 |

## 7. 待确认/已记录的关键决策

以下决策已按现代路线与用户约束定案，请在实施前确认或调整：

1. **传动效率模型**：采用运行时期望扭矩补偿（`T_eff_loss = -(1-Efficiency)*T_prime`）而非求解器内损失约束行；默认 1.0 不改旧行为。理由是保持运动学齿比约束不变、实现简单可测，代价是输入侧负载也被同比例减小（近似而非严格热力学）。若要求严格能量分配，可改回求解器方案并重新评估。
2. **多轴/多驱动/多轴组**：作为 Cirrova 现代扩展保留（配置化轴组、权重），但基线不要求；如希望严格缩小范围，可仅保留单原动机 + 前后轴（仍保留旧布局）。
3. **Widget 组件依赖**：选择放入核心 `Cirrova` 模块并引入 `UMG/Slate/SlateCore`，得到完整能力；如二进制体积敏感，可拆为独立可选模块。
4. **PhysicsAdapter 边界**：不引入参考项目式组件层级/SU；以 `TryApplyParts` + 可选 `UCirrovaClusterUnionPartTracker` + `SetPhysicsProxyOverride` 提供等价能力（自动快照范围受限）。
5. **网络 legacy 数据路径**：先按 UE 5.9 `CreateDataHistory<FCirrovaNetworkPhysicsTraits>(this)` + USTRUCT StructOps 实现；M0-6/M6-1 实测调用时序后若需改走 `TNetworkPhysicsInputState_Internal/External` 接口，仅调整桥的接入层，不改变数据格式/测试目标。
6. **NetToken 压缩**：M6 可选优化，不阻塞功能基线；若需要带宽压测再启用。
7. **默认值差异**：`SuspensionForceEffect=1.0`（基线 100）、`DefaultSurfaceFriction=1.0`（基线默认/material 0.7）、`AutoHandbrake` 默认关闭、`bApplyWheelForceToGroundBody` 默认关闭、`TransmissionEfficiency` 默认 1.0、`EngineRevLimitSoftBand`/`OverRevBrakeScale` 默认 0、`bClampEngineMaxOmega` 默认 false——均以“旧测试/旧行为兼容优先”为原则；如希望对齐基线默认值，可在实施时显式修改并同步更新回归测试/迁移说明。
8. **重置语义**：`ResetVehicleState` 不销毁重建物理状态（保留约束/约束容器），与基线实现不同；`ResetVehicleState` 通过 PT 步边界请求执行。

## 8. 本轮交付清单

- 新增计划文档：`Plugins/Cirrova/Docs/Plans/` 下 `00`–`06` 共 7 份 Markdown。
- 未修改任何插件源码（`Source/`）、配置、资源或测试代码。
- 临时更新脚本仅位于 `Saved/`（已删除）；工作区源代码无改动。

## 9. 实施与验证结果（2026-12-27）

### 9.1 构建与自动化

- 构建：`Build.bat CirrovaExampleEditor Win64 Development` 成功；Game 目标 `CirrovaExample Win64 Development` 与 `CirrovaExample Win64 Shipping` 均成功（详见 §9.4 M8-6）。
- 无头全量测试命令：`MSYS_NO_PATHCONV=1 "C:\Users\TrifingZW\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe" "D:\UnrealProjects\CirrovaExample\CirrovaExample.uproject" /Engine/Maps/Templates/OpenWorld -game -nullrhi -nosplash -unattended -NoSound -ExecCmds="t.MaxFPS 60" -CirrovaTest=ALL -CirrovaTestExit=1 -CirrovaTestOut="D:\UnrealProjects\CirrovaExample\Saved\CirrovaTests\final_all" -abslog="D:\UnrealProjects\CirrovaExample\Saved\CirrovaTests\final_all\UnrealEditor.log"`。
- 结果：`总结果：PASS`，`report.json` 中 `all_passed=true`；**78 个自动化场景 + `CORE`（共 79 条结果）全部 PASS**，共 79 个 CSV 报告（含 `CORE.csv`）；`CORE` 自检 3284 项通过。
  - 真实归档路径：`Saved/CirrovaTests/final_all/`，内含 `summary.txt`（34676 bytes）、`report.json`（47905 bytes）、`UnrealEditor.log`（480709 bytes，由 `-abslog` 直写完整 UE 日志）、`bootstrap_stdout.log`（仅 UBT ValidatePlatforms 启动输出，不能单独作为测试日志）、`command.txt` 与 79 个 CSV（另保留 `UnrealEditor-backup-*.log` 历史日志）。
  - 场景集合：旧集合 `T0-T25、T27-T31、T33-T36` + 新增 `T40-T82`（T26/T32 故意空缺）；全部 78 个场景（加 `CORE` 共 79 条结果）均已纳入并通过。
  - 本轮新增/强化并已通过：T64（Cluster Union 根 + 集群地面回退显式断言）、T67/T80（网络数据序列化/fuzz/语义/记录覆盖）、T68（录制回放/快照确定性）、T69（布局/版本/部分应用保护/拓扑重建）、T70（预测关闭与临时开启路径/本地控制优先级/生命周期/重置）、T79（多子步脉冲仅首步消费 + ClearAfterConsumed 状态记录恢复）、T81（重演射线缓存命中/动态地面失效/CVar 关闭回退）、T82（Cluster Union 部件追踪器事件/前缀标签/ApplyPendingParts/EndPlay）。
  - 修复过程中构建/测试记录：`Saved/build.log`、`Saved/build_game_dev.log`、`Saved/build_game_shipping.log`、`Saved/CirrovaTests/metrics_check/`、`Saved/CirrovaTests/agent_tracker/`。
- T9/T24 偶发失败根因与修复：
  - **T9**：测试运行器未固定帧率，帧毛刺/暖机差异改变物理步长渲染时序，导致采样窗口内的悬架振荡相位变化（孤立运行 T9 的 v0 10 m/s 采样偏高约 100 N，`10 m/s 下压力增量 -8.9 N`）。测试夹具在 `UCirrovaTestWorldSubsystem::OnWorldBeginPlay` 内设置 `GEngine->bUseFixedFrameRate=true, FixedFrameRate=60` 并在 `Deinitialize` 恢复（测试固定 60 Hz 逻辑/物理步；未改任何旧断言）。
  - **T24**：防翻滚回正轴方向取 `Cross(Up, VehicleUp)`，在倾斜时与恢复方向相反（正反馈），偶发把车推至 179° 翻覆；改为 `Cross(VehicleUp, Up)` 并给完全倒置情况提供水平轴回退。修复后限倾车最大倾角约 15.3°（原约 16.7°），无约束车仍约 18.6°，旧断言均通过。
  - 稳定性复验：T9、T24 各 3 次孤立运行全部 `PASS`（`Saved/CirrovaTests/stability/t9_1..3/`、`t24_1..3/`，各含 `summary.txt`、`report.json`、CSV 与完整 `UnrealEditor.log`）；最终完整 `ALL` 也全部通过（`Saved/CirrovaTests/final_all/`）。

### 9.2 引擎接口实测结论（对应 §6.2）

- `UActorComponent::ShouldCreatePhysicsState` 覆写后生命周期回调按预期在 BeginPlay/注册/销毁时触发；重复直接调用 `OnCreatePhysicsState` 会触发引擎内部 `!bPhysicsStateCreated` 断言，因此组件物理状态重建通过销毁后重建或内部幂等路径完成，测试不再重复调用引擎入口。
- UE 5.9 `TNetRewindHistory::NetSerializeData` 只通过 `ScriptStruct` 的 StructOps 调用自定义 `NetSerialize`；`FNetworkPhysicsData::SerializeFrames(Ar)` 需由数据结构自行调用（已在输入/状态 NetSerialize 内完成）。
- Legacy 数据路径：`CreateDataHistory<FCirrovaNetworkPhysicsTraits>(this)` 的 `BuildData/ApplyData` 在 PT 由引擎异步网络物理组件调用，且 `RewindableCallbackObjects` 仅纳入带 `ESimCallbackOptions::Rewind` 的回调；自定义输出/输入处理通过 `ESimCallbackOptions::ProcessInputsInternal` 在常规流程中稳定调用（不依赖 rewind callback 是否存在），`OnInjectInputs_External` 提供空实现。
- `UClusterUnionComponent::GetPhysicsProxy()` 为 protected；生产代码通过 `GetPhysicsObjectById(0)` 获取物理对象/代理。Cluster Union 在首次同步前 `GetMass()` 可能返回占位 1 kg，已改为在组件初始化/校验中汇总子件质量；根物理代理身份变化会在 Tick 检测并重建物理状态重绑约束。
- `UNetworkPhysicsComponent` 可在无 rewind callback（仅临时开启设置）时注册并承载数据历史；关闭预测时不创建网络组件，桥仅用于快照 API。
- 音频/骨骼动画/Widget 视口的真实渲染与双端网络 PIE 延迟丢包场景仍属于手工验证清单（M-1..M-11），无头自动化仅覆盖其逻辑/数据层。

### 9.3 与计划的落地差异与已知限制

- 网络数据头文件放在 `Source/Cirrova/Public/CirrovaNetworkPhysics.h`（计划原写 Private），以便组件公开快照 API 与测试模块复用；数据格式与限制常量遵循 04 §3。
- 组件内新增可选 `UCirrovaClusterUnionPartTracker`（`Public/CirrovaClusterUnionPartTracker.h` / `Private/.cpp`），监听 Cluster Union 部件增删事件并生成轮部件快照；仅按名称/标签前缀映射轮部件（未做模块角色映射），不阻塞核心路径；已补充 T82 自动化覆盖事件置脏、前缀/标签与稳定 ID 映射、`ApplyPendingParts` 成功/失败保留脏标记、`EndPlay` 解绑。
- NetToken/Iris 压缩未实现（计划可选 M6-6）；跨进程状态持久化未实现；网络预测全链路（双端复制/重演）仍需 PIE 手工验证。
- 重演地面缓存 `Cirrova.Net.ResimRaycastCache` 已实现（默认 1，0 关闭），仅缓存静态/非动态地面平面；动态/运动地面使缓存失效，缓存重演帧地面速度按 0 近似。
- 状态应用策略：协议版本不符整包拒绝；未知键、类型哈希不符或记录版本不符按记录跳过；已识别记录的字段数/非有限值校验失败则整包拒绝且不半写（对应 T69 断言）。
- 快照恢复额外重置轮胎松弛/压缩暂态与静止保持基准，以避免恢复前的瞬态继续驱动新轨迹；网络状态记录表仍按 04 §3.3 覆盖旋转端口、Gearbox/Clutch/TCS/PrimeMover/Wheel/Pulses/EventBaseline/持久模块。

### 9.4 M8 硬化收敛记录

#### 9.4.1 测试缺口闭合（对应 §3 指令）

- **T64 Cluster Union 地面回退**：GT 在收集宽相候选时为 Cluster Union 所属组件（根/附加父级）生成 `UnsupportedGroundObjects` 列表，PT `SolveContact` 同时校验 Chaos `ClusterUnionManager::FindClusterUnionFromParticle/IsClusterUnionParticle` 与候选列表，禁止把子体单粒子代理判为受支持地面；`FCirrovaWheelState` 新增 `bGroundProxyUnsupported` 标志并新增 `UCirrovaVehicleComponent::HasGroundProxyFallbackWarning()`。T64 v2 现在显式断言 `v2_native_fraction=0.0`、`v2_ground_proxy_unsupported_wheels=4`、回退告警已记录，且负载/接触/轮胎约束仍正常（`Saved/CirrovaTests/final_all/summary.txt`）。
- **T79 多子步与 ClearAfterConsumed 状态**：T79 开启 `UPhysicsSettings::bSubstepping=true、MaxSubstepDeltaTime=1/120s、MaxSubsteps=4`（退出恢复），在固定 60 Hz 逻辑帧率下验证 `GetSolverDeltaTime()` 为 8.333 ms，依次验证 ChangeUp（1→2）、ChangeDown（2→1）、TransmissionNeutral（1→0）、空挡 ChangeUp 仅升一挡（0→1，多子步不重复步进）；并通过快照记录 `Runtime.Pulses` 置位恢复待消费 ChangeUp，验证恢复后仅升一挡到 2 且消费后 `Runtime.Pulses` 记录清零。输入脉冲与状态恢复改为逻辑或合并，避免同帧无脉冲输入覆盖恢复的待消费脉冲。
- **T81 重演射线缓存**：新增 `Cirrova.Net.DebugForceResimulating` 调试 CVar（默认 0）与桥上的 `ResimGroundCacheHits/Misses/DynamicInvalidations` 诊断计数；T81 验证静态地面强制重演窗口命中缓存 32 次、动态地面车辆重演命中 0 次且走完整查询回退 32 次、动态地面失效计数>0、重演期间输出被抑制且关闭后遥测/接触恢复、关闭 `Cirrova.Net.ResimRaycastCache` 后命中 0/回退 32；并断言 `Cirrova.Net.ResimRaycastCache` 默认值为 1（T77 同步补充）。
- **T82 Cluster Union 部件追踪器**：新增 `Saved/CirrovaTests/final_all` 中 T82 PASS，验证初始脏/2 部件快照/应用后 `WheelConfigs.Num()==2`、失败路径保留脏并可重试、前缀与 `Cirrova.PartId.<n>` 标签稳定 ID 映射（7/42）、部件增删事件置脏及数量 4→3→2、`EndPlay` 后句柄清零且后续增删不再置脏；同时修复追踪器在 `BeginPlay` 初始置脏、只在实际增删/骨骼变化时置脏、重解析后重绑事件、快照按 `StableId/PartName` 排序及 `EndPlay` 后跳过自动应用。

#### 9.4.2 M8-3 线程/生命周期审计清单结论

| 审计项 | 结论与证据 |
|---|---|
| GT/PT 边界 | PT 异步回调只访问 `FCirrovaVehicleRuntime`、`CirrovaContainer::FSimulator`、`FCirrovaCommandBuffer`、`FCirrovaNetworkBridge` 与共享不可变计划，不访问 UWorld/Blueprints；legacy `FCirrovaNetworkInputs/State::ApplyData/BuildData` 仅通过强引用保活的 `UActorComponent` 指针查全局桥注册表（加锁），不读组件反射/成员；其余网络状态应用与输入选择在 PT 步首（`OnProcessInputs_Internal`/`OnPreSimulate_Internal`）完成。
| 锁与原子 | 桥的输入/状态快照/待处理槽由 `FCriticalSection Lock` 保护，`bLocallyControlled/bResimming/PendingStateApplyRevision/SerializationRejectedCount/ApplyFailedCount` 与缓存诊断计数为原子；注册表使用全局临界区；桥由组件与 Runtime `TSharedPtr` 共同持有，数据历史移除后才注销。 |
| 物理状态生命周期 | `ShouldCreatePhysicsState` 覆写 + `TryInitializePhysics/TeardownPhysics` 幂等；`OnDestroyPhysicsState` 注销调度并延迟释放 Runtime，约束在 GT `FPhysicsCommand::ExecuteWrite` 释放；`EndPlay` 移除网络数据历史、注销桥并销毁自有网络组件；T62/T70 重复销毁/重建、注册数/约束数归零恢复均通过。 |
| 根粒子与约束重绑 | 根代理解析统一走 `ResolveActiveRootProxy`（外部覆盖 > Cluster Union > 单粒子）；Cluster Union 质量在初始化汇总子件；Tick 检测根代理身份变化时 Teardown/TryInitialize 重建约束；T64 重建后驱动与负载回归通过。 |
| 动态拓扑/模块与旧运行态 | 候选 Runtime/Assembly 在 GT 编译后由调度器步边界切换；失败保留旧计划（T63/T65/T69/T78）；轮状态按 StableId 迁移与有界回收；T82 追踪器只走 `TryApplyParts`，不直接修改 PT 状态。 |
| 遗留边界说明 | 重演射线缓存仅保存静态地面平面与代理，年龄上限 8 个重演步；假设网络重演立即发生且静态地面在窗口内存活；动态/运动地面（非 Static 粒子）使缓存失效并回退完整查询；这一近似与 04 §5.4 一致。引擎私有头文件依赖固定于 UE 5.9，升级需重新验证。 |

#### 9.4.3 M8-4 性能基线/回归数据与方法

- **测量方法**：`T10` 孤立运行（`Saved/CirrovaTests/perf_t10/`，命令同 §9.1 将 `-CirrovaTest=ALL` 换为 `-CirrovaTest=T10`，固定 60 Hz，`-abslog` 保存日志）读取调度器逐物理步统计（`GetLastPhysicsStepMs`/均值/峰值/约束数）；`T81` 孤立运行（`Saved/CirrovaTests/perf_t81/`）在 OnBegin 与完成时记录 `FPlatformMemory::GetStats()` 的进程物理/虚拟内存；序列化大小由 `T80` 通过 `FMemoryWriter + StructOps NetSerialize` 对典型负载实测（输入 4 通道、状态 5 条代表性记录），并以 `T67` fuzz 与上限（MaxChannels=64/MaxUnits=64/MaxSerializedBytes=32768）约束上界。
- **物理步耗时（Win64 Editor Development，headless，60 Hz，孤立 T10）**：4 车（16 活动轮胎约束）平均 `0.2046 ms`/步，最近 30 步 `0.1933 ms`、此前 30 步 `0.2154 ms`，峰值 `0.8115 ms`（含启动瞬态）；8 车（32 约束）平均 `0.2356 ms`/步，最近 30 步 `0.2435 ms`、此前 30 步 `0.2363 ms`，峰值 `0.4539 ms`；4→8 车约束数 16→32，无逐步增长（`Saved/CirrovaTests/perf_t10/summary.txt`）。
- **内存（孤立 T81，Editor 进程）**：测试起始 `UsedPhysical≈1673.54 MB`（由完成值 `1777.054688 MB` 减增量 `103.511719 MB` 换算），完成/峰值 `1777.054688 MB`、`process_physical_delta_mb=103.511719`（测试期间分配增量），`UsedVirtual=1607.175781 MB`/峰值 `1608.089844 MB`（`Saved/CirrovaTests/perf_t81/summary.txt`）。绝对包含 UE Editor/内容基线；增量涵盖 1 静态地面+动态箱体+2 载具+快照/日志缓存，非泄露结论；完整 ALL 进程绝对值为 `~1846.75 MB`（该进程起始已高，delta≈-0.5 MB，峰值 `1850.04 MB`，见 `Saved/CirrovaTests/final_all/summary.txt` T81 指标）。
- **网络序列化大小（T80）**：典型输入完整包 `99 bytes` / delta `32 bytes`；典型状态完整包 `151 bytes` / delta `31 bytes`（delta 均显著小于完整包；超出上限的计数/键由 `T67/T80` 拒绝或裁剪，完整上限 32 KiB）。
- **回归结论**：最终 `ALL` 79 条结果（78 场景 + CORE）全 PASS；旧场景数值与基线一致（默认参数保持旧行为）；新增 T64/T67–T70/T79–T82 全部通过。

#### 9.4.4 M8-6 构型编译检查

- `CirrovaExampleEditor Win64 Development`：成功（`Saved/build.log`）。
- `CirrovaExample Win64 Development`（Game 目标）：成功，输出 `Binaries/Win64/CirrovaExample.exe`（最后一次增量编译 25.92 s，`Saved/build_game_dev.log`）。
- `CirrovaExample Win64 Shipping`：首次完整编译成功（约 62.25 s）并输出 `Binaries/Win64/CirrovaExample-Win64-Shipping.exe`；最后一次增量检查为 `Target is up to date`/`Result: Succeeded`（`Saved/build_game_shipping.log`）。
- 说明：未单独启用/验证显式 LTO 变体与 Shipping 运行时打包/cook（无资产 cook 流程与运行环境验证）；`Cirrova` 依赖的 Chaos 私有头在 Shipping 下已通过编译。UE 5.9 Win64 以外平台仍未验证。

#### 9.4.5 报告归档路径

- 最终全量测试：`Saved/CirrovaTests/final_all/`（`summary.txt`、`report.json`、`UnrealEditor.log`、79 个 CSV、`command.txt`）。
- T9/T24 稳定性复验：`Saved/CirrovaTests/stability/t9_1..3/`、`Saved/CirrovaTests/stability/t24_1..3/`（各自 `summary.txt`、`report.json`、CSV、`UnrealEditor.log`）。
- 性能/内存/序列化：`Saved/CirrovaTests/perf_t10/`、`Saved/CirrovaTests/perf_t81/`，序列化指标见 `final_all/summary.txt` 的 T80 与 `Saved/CirrovaTests/metrics_check/`。
- 构型构建：`Saved/build.log`、`Saved/build_game_dev.log`、`Saved/build_game_shipping.log`。
- 说明：`Saved/test_*.log` 等旧日志仅为历史 bootstrap stdout（UE 启动器只输出 UBT ValidatePlatforms）；本次已清理旧误导日志，完整日志以 `-abslog` 写入各归档目录的 `UnrealEditor.log`。

#### 9.4.6 手工验证项状态

- M-1..M-4（双端网络预测、延迟/丢包重演、本地控制、联机拓扑重建）、M-5/M-8/M-9（Widget 视口、骨骼渲染、ShowDebug/调试 UI）、M-6/M-7（真实音频/MetaSound、点火复制 RPC）与 M-10/M-11 多 PIE/性能手工项：**未验证/手工待验**。无头自动化覆盖逻辑/数据/单进程集成路径，不将其计作手工通过。
