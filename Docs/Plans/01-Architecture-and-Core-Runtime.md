# 总体架构与核心运行时方案

日期：2026-12-27
配套：`00-Baseline-Capability-Matrix.md`、`02-Vehicle-Subsystems.md`、`03-Presentation-and-Interfaces.md`、`04-Networking-Prediction-and-Replay.md`、`05-Implementation-Roadmap-and-File-Map.md`、`06-Cross-Check-and-Verification-Log.md`

## 1. 目标、约束与不变量

### 1.1 目标

在不改变 Cirrova 既有本质的前提下，把 ChaosModularVehicle 与 SingularisMorphVehicle 的能力基线完整纳入 Cirrova：

1. 仿真能力：动力链、车轮/轮胎/转向/制动、悬挂、气动/推进、驾驶辅助与遥测。
2. 运行时能力：输入管线、调度与输出插值、物理状态生命周期、动态拓扑重建、多部件刚体（Cluster Union）。
3. 联机能力：基于 UE `NetworkPhysicsComponent` 的预测/重演/状态复制。
4. 表现与工具：动画（骨骼/非骨骼）、声音、遥测 UI、点火、事件、Socket、调试 HUD、性能测量。

### 1.2 必须遵守的架构不变量

| 编号 | 不变量 | 说明 |
|---|---|---|
| INV-1 | 多域端口图与编译计划是拓扑唯一真相 | 组件配置只作为构建器的输入；运行态与模块系统只读取编译计划。 |
| INV-2 | 轮胎摩擦/制动走 Chaos 求解器内约束 | 仅在约束容器/求解器不可用时允许显式力回退；回退必须可观测、可告警。 |
| INV-3 | 悬挂以原生 Chaos 悬挂约束为主 | 非单粒子/Cluster Union 等不支持的组合按轮回退到弹簧力，不整体失效。 |
| INV-4 | 1D 传动在容器求解器内以速度级约束求解 | 新增传动模块（电机、离合、变速箱、差速）保持该路线，不引入逐模块显式力耦合。 |
| INV-5 | 模块/效应器只在物理线程执行并只写命令缓冲 | 不访问 UObject/UWorld/Blueprint；模块不能直接改 Chaos 粒子。 |
| INV-6 | PT 状态归物理线程所有，GT 只持有配置、计划发布与只读快照 | 所有跨线程数据要么不可变（计划/输入快照），要么经发布/交换协议；无裸指针跨线程悬垂。 |
| INV-7 | 旧行为与旧 API 默认兼容 | 现有公开属性/方法/测试语义保持不变；新能力默认值不得改变旧行为。 |
| INV-8 | 所有外部输入/配置/物理/网络数据必须校验 | 非有限值、越界、空指针、无效索引、长度不一致一律安全降级并记录。 |
| INV-9 | 失败不破坏已接受状态 | 拓扑编译、模块编辑、网络包应用、控制图更新失败均保留上一份有效状态。 |
| INV-10 | 不照搬基线结构 | 不引入组件层级拓扑、`FSimModuleTree` 作为拓扑源、GeometryCollection 资产、传统 RPC 复制路径。 |

### 1.3 模块边界与依赖

| 模块 | 职责 | 新增依赖（Build.cs） |
|---|---|---|
| `CirrovaContainer` | 端口图、单元、编译、1D 求解器、无 UE 依赖 | 无 |
| `CirrovaEngine` | 纯数学/物理模型：轮胎、悬挂、转向、气动、传动曲线/换挡计算、性能测量 | 无 |
| `CirrovaModules` | 模块类型注册、参数 schema、效应器（推进器/翼面/气球/雨伞/烟花/螺旋桨）、命令缓冲 | 增加 `CirrovaEngine` 依赖（纯模型共享；`CirrovaEngine` 仍无 UE 依赖） |
| `Cirrova` | UE 运行时：组件、输入、调度、物理接入、约束容器、计划/重建、网络预测、动画/声音/UI/调试 | 必需：`UMG`/`Slate`/`SlateCore`（Widget）；`AnimGraphRuntime` 按实际 AnimNode 依赖加入（`FAnimNode_Base/FAnimInstanceProxy` 在 Engine）；`NetCore` + `SetupIrisSupport(Target)` 仅在实现 NetToken/Iris 优化时加入（M6 可选）；不新增 Metasound/AudioExtensions（声音组件用 `UAudioComponent`/`USoundBase`/`ISoundParameterControllerInterface`） |
| `CirrovaTests` | CORE 自检 + 运行时场景 | 视测试需要增加 `UMG`/`SlateCore`/`AnimGraphRuntime` |

## 2. 运行时总体数据流

### 2.1 时间线（单物理 tick 内）

```text
GT TickComponent (可选)
  └─ 兼容旧 API 输入采集 / 周期遥测日志 / 调试绘制（bDrawDebug）

GT OnPhysScenePreTick(PhysScene, DeltaTime)
  ├─ 对每个注册载具: Component->ProduceAsyncInput(Out, DeltaTime)
  │    ├─ [1] 输入生产者产帧输入（默认生产者读旧 setter；自定义生产者可覆盖）
  │    ├─ [2] 控制图求值（GT）+ 输出写入模块触发通道与命名模拟通道
  │    ├─ [3] 应用控制闸门、输入量化 -> FCirrovaControlFrame
  │    ├─ [4] 拷贝当前模块/拓扑计划句柄与修订号、触发/模拟电平快照
  │    ├─ [5] 收集轮候选阻挡物理对象（受通道/响应/忽略列表过滤）
  │    └─ [6] 写时间膨胀、KeepAwake、本地控制标志、步号信息
  └─ AsyncCallback 输入槽替换为本帧快照

PT Chaos SimCallback::OnPreSimulate_Internal（每个求解步/子步）
  ├─ 对每个载具输入:
  │    ├─ [A] 计划切换检查（含模块图/拓扑候选）：修订校验 + 状态/payload 迁移
  │    ├─ [B] 解包输入：ABS/TCS、自动/手动变速箱、离合、怠速/限转、转向状态
  │    ├─ [C] 写 1D 域输入信号（油门/挡位/刹车/转向/离合/扭矩）
  │    ├─ [D] 接触解（射线/球/圆柱、材质、动态地面、时间膨胀补偿）
  │    ├─ [E] 悬挂载荷/防倾/支撑力（原生约束目标更新或回退力）
  │    ├─ [F] 轮胎约束输入（摩擦椭圆/滑移图/SlipModifier/力作用点/制动容量）
  │    ├─ [G] 模块效应器 PreSolve -> 命令缓冲（力/扭矩/轴扭矩/动画状态）
  │    └─ [H] 施加外部力（气动/悬挂回退/滚动阻力/模块力/地面反力）
  └─ Chaos 求解（含轮胎摩擦约束容器、原生悬挂约束）

PT Chaos SimCallback::OnPostSolve_Internal
  ├─ 对每个载具:
  │    ├─ [I] 消费轮胎约束结果 -> 轮端净扭矩回注 1D 域
  │    ├─ [J] 推进 1D 域（传动/差速/制动/发动机制动/能量损失）
  │    ├─ [K] 更新轮角位置、滑移/锁止/触地/触底/换挡等事件状态
  │    ├─ [L] 组装 FCirrovaVehicleOutput（含模块状态/动画数据/修订号）
  │    └─ [M] 若重演帧则不生成外部可见输出（见 04 文档）
  └─ 输出通过 SimCallbackOutput 队列提交

GT OnPhysScenePostTick(ChaosScene)
  ├─ 弹出所有输出（可能有多个子步输出），聚合离散事件
  ├─ 基于求解器结果时间与 AsyncDt 更新 FCirrovaOutputRecord（双缓冲插值）
  ├─ 对每个载具:
  │    ├─ [a] 消费最新原始输出：离散事件边沿检测 -> 事件广播
  │    ├─ [b] 写入最新原始输出（WheelStates/Telemetry/模块状态）与单独存放的插值快照（InterpolatedWheels 等）
  │    ├─ [c] 动画更新（非骨骼组件/骨骼代理数据）
  │    └─ [d] 若修订变化：同步拓扑差异、广播模块增删事件、更新视觉绑定/碰撞抑制
  ├─ 诊断统计更新
  └─ 释放在注销/重建中退役的运行态与计划
```

### 2.2 输入、多子步与重演时序

| 场景 | 输入取值 | 输出行为 |
|---|---|---|
| 单物理步/帧 | PreTick 产生的快照被该步消费；消费后 PE 输入仍保留至下帧 PreTick 替换 | 正常产生并提交 |
| 一帧多子步（substepping） | 同帧所有子步使用同帧控制快照（输入按 GT 频率供给，物理按 PT 频率消费）；带 `ClearAfterConsumed` 的脉冲/一次性输入（ChangeUp/ChangeDown/TransmissionNeutral/SetGearInput 脉冲）在**首个消费它的物理子步后清零**，避免同一帧多子步重复换挡；若通过回调 `InjectInputsExternal` 按步注入，则按步号取对应输入 | 每个子步产生输出；GT 聚合所有事件、按时间戳插值；遥测以最新输出为准 |
| 重演（Resimulation） | `ProcessInputs_Internal(PhysicsStep)` 从输入历史恢复该帧输入；本地控制且非重演时用本机输入，否则用历史/模拟输入 | 重演帧不向 GT 提交输出；状态由历史逐帧回填与重建；结束后正常输出 |
| 时间膨胀 | 输入快照附带有效时间膨胀；1D/轮胎使用求解器实际 dt；悬架查询按膨胀补偿下探 | 无额外缩放重复应用 |

实现约定：
- `FCirrovaVehicleAsyncInput` 增加 `InputTimestamp`（GT 单调计数）与 `PhysicsStepHint`（若可得）；Chaos 回调取 `GetDeltaTime_Internal()` 作为本步真实 sim dt（已受时间膨胀影响，物理积分不再乘/除膨胀）；仅悬挂探测的前瞻补偿按基线使用 `sim dt / TimeDilation`（见 §10、02 §6.3）。
- `ClearAfterConsumed` 的脉冲消费状态保存在 PT 运行态；GT 每帧重新发布脉冲电平/次数，PT 仅在首次消费后清零并把消费结果留到下一步。
- 输出快照使用 `GetSimTime_Internal()`/`GetDeltaTime_Internal()` 推导时间区间，用于 GT 插值。

## 3. 线程与所有权模型

| 数据 | 所有者 | 访问约束 | 生命周期 |
|---|---|---|---|
| `UCirrovaVehicleComponent` 配置（含新旧属性） | GT | 仅 GT 可写；PT 不读取配置 | 组件 |
| `FCirrovaVehicleBuildSpec` | GT（构建期临时） | GT 编译构建器使用 | 每次重建 |
| `FCirrovaRuntimePlan`（编译后的 `FSimulator` + 轮布局 + 模块计划 + 修订号 + 稳定键表 + 执行器集合） | 编译时 GT 创建，发布后按不可变元数据共享 | 仅含不可变元数据；`FSimulator` 的 payload 与执行器内部状态为 PT 在步内修改的运行数据；PT 的应用电平/告警计数/迁移状态不写入计划而写入 `FCirrovaVehicleRuntime` | `TSharedPtr`；运行态持有当前计划；GT 认可修订后释放旧引用；旧计划最终由 PT（或经 `EnqueueCommandImmediate`）安全析构 |
| `FCirrovaVehicleRuntime` | 调度器注册表持有，PT 在步内修改 | GT 只在注册/注销/注册时创建/移交；PT 独占修改；GT 不能读取其成员（除发布前） | 注销后延迟到物理步结束 `EnqueueCommandImmediate` 销毁 |
| 轮胎约束容器 `FCirrovaWheelFrictionConstraints` | 调度器/场景 | PT 在求解中访问；GT 只做注册/注销 | 随物理场景存活，退役延迟回收 |
| 原生悬挂约束 | 场景物理对象持有 | GT 创建/释放；PT 更新目标与读取结果 | 组件注销/物理状态拆除时释放 |
| 输入快照（`FCirrovaVehicleAsyncInput`） | GT 填充 -> PT 消费 | 值语义/深拷贝；不携带 UObject 所有权 | 每次 PreTick 或注入替换 |
| 输出（`FCirrovaVehicleOutput`） | PT 生成 -> GT 消费 | 值语义；不含 GT 对象指针（视觉绑定索引由 GT 映射维护） | 输出队列 |
| 网络输入/状态历史 | 引擎 NetworkPhysics/DataHistory | 引擎在 PT 调用 legacy 数据 `ApplyData/BuildData`；数据通过组件内线程安全 `FCirrovaNetworkBridge`（POD/锁）读写，不访问 GT 对象状态 | 物理状态生命周期 |
| 控制图/输入生产者/视觉绑定/碰撞抑制快照 | GT | 仅 GT 访问 | 组件生命周期 |

### 3.1 计划发布与物理步边界切换协议

本协议统一覆盖「模块图编辑」与「核心拓扑重建」，是并发安全的核心：

1. **GT 构建**：基于已接受配置或 `BuildSpec` 在 GT 上构造候选 `FGraph` → `FSimulator`（纯 C++）→ `FCirrovaRuntimePlan`，编译失败直接返回错误，不发布、不改输入/执行器状态。
2. **GT 发布**：候选计划（不可变元数据 + 新 `FSimulator` + 执行器集合 + 轮布局 + 稳定键表）连同由**组件 GT 侧唯一权威计数器**分配的修订号一起发布到原子替换的 `TSharedPtr` 中。修订规则：初始计划修订号 = 1；每次被接受的模块编辑或拓扑重建（成功编译并发布）恰好 +1；失败不改变；`GetAppliedModuleRevision()` 返回 PT 确认已应用的最大修订号（保持 T29/T34 的 `Before+1` 断言语义）；拓扑重建与模块编辑共用同一计数器。`ProduceAsyncInput` 将当前候选计划句柄、修订号、触发/模拟电平快照写入异步输入。
3. **PT 边界应用**：在 `PreSimulate` 中先于任何动力学代码比较修订号：
   - 若 `Candidate.Revision == Runtime->Plan.Revision`：仅更新本步触发电平（写入 `Runtime`，不写共享计划）。
   - 若 `Candidate.Revision < Runtime->Plan.Revision`：忽略过期快照（不更新电平/计划）。
   - 若 `Candidate.Revision > Runtime->Plan.Revision`：执行迁移：
     1. 校验候选计划完整（非空、模拟器可用、稳定键表自洽、修订号有效）。
     2. 先做完整校验再写入：对旧模拟器/运行态可提供的新旧键交集列出迁移表；若任意声明的必需键映射失败则整次迁移失败（原子回滚），不半写。
     3. 通过稳定键把旧模拟器的状态载荷迁入候选模拟器：旋转端口角速度按键匹配；信号端口不迁移（由本步输入重新写入）；显式标记可持久化的端口按值迁移；非有限值忽略并归 0。
     4. 迁移运行态状态（见 4.2/9.2）：转向角、轮角累积、ABS/TCS 调制、挡位/换挡计时、发动机/离合相关状态、自动挡/手动请求状态等，按稳定键/轮标识对应。
     5. 重建 `Runtime->Wheels` 等数组（采用候选计划的轮布局），迁移每轮旧状态；被移除轮的状态进入 PT 有界回收表（按轮 StableId，上限如 16 项；同 StableId 重新加入时恢复轮角/转向/ABS/TCS，事件基准重置为当前输出不产生虚假边沿；超出上限或不同 StableId 则从初始值开始）。模块执行器由 GT 按 StableId/类型复用。
     6. 原子替换当前计划指针并更新 `Runtime->AppliedRevision = Candidate.Revision`；触发/模拟电平使用该快照。
     7. 任何一步失败：记录一次告警（每修订一次），保留旧计划与旧运行态，不写入输入电平，输出报告当前实际修订号。
4. **GT 确认**：下个 GT 后处理从输出读到 `AppliedRevision`，同步轮状态数组尺寸、视觉绑定与模块增删事件；GT 认可后才释放对旧计划的长期引用。
5. **退役**：旧计划在 PT 不再使用后统一经 `Solver->EnqueueCommandImmediate` 释放（包括模拟器与执行器引用），避免 GT 或 PT 直接析构含非平凡资源的计划。

> 与现有 `FCirrovaModuleAssembly` 的关系：保留其现有模块编辑流程（`Submit`、`GetResolvedMode`、`GetPlan`），`FCirrovaRuntimePlan` 承载编译后的模拟器 + 效应器 + 触发源 + 轮布局 + 稳定键表 + 修订号；`FCirrovaModulePlan` 的 `AppliedTriggerLevels`、`bReportedInheritFailure` 等 PT 可变字段迁出到 `FCirrovaVehicleRuntime`。模块编辑只需重建模拟器（基图不变）并复用执行器；核心拓扑重建重建基图与轮布局，同样走本协议。

### 3.2 稳定键（Stable Key）设计

- 每个构建节点/端口在 GT 构建时分配稳定的字符串键（`FName` 或哈希 ID），例如：
  - `Chassis`
  - `Engine.Main.Shaft` / `Engine.Main.Throttle`
  - `Motor.Main.*`
  - `Clutch.Main.*`
  - `Gearbox.Main.*`
  - `Axle.<AxleStableId>.*`
  - `Wheel.<WheelStableId>.Shaft` / `.Steer` / `.Brake`
  - `Suspension.<WheelStableId>.*`
  - `PTO.<n>`
- 稳定键表由 `FCirrovaRuntimePlan` 保存：`TMap<FName, FPortId>`（键→端口），以及轮/轴/节点结构映射。
- 键的生成规则由构建器统一实现：`Chassis`、`Engine`/`Motor`（唯一原动机槽）、`Clutch`（若启用）、`Gearbox`、`Axle.<StableId>`、`Wheel.<StableId>`、`Suspension.<StableId>`、`PTO.<n>`；每类节点的端口键使用固定后缀（如 `.In`/`.Out<n>`/`.Shaft`/`.Throttle`/`.Gear`/`.Steer`/`.Brake`/`.Top`/`.Bottom`/`.Mount`）。键集合必须唯一且不含重复。
- 轮/轴标识：`WheelStableId`/`AxleStableId` 取自配置扩展字段（未配置则 `-1` → 使用配置索引）；重复显式 StableId 校验失败；新增/替换轮时保持标识即保留状态。
- 端口键由（节点键 + 端口角色）派生；构建器保存节点/端口角色表，不依赖创建顺序之外的隐式状态。

## 4. 配置、构建 Spec 与运行态模型

### 4.1 `FCirrovaVehicleBuildSpec`（GT 内部）

构建器输入（不直接暴露为 UPROPERTY，由组件配置转换）：

```text
FCirrovaVehicleBuildSpec
  Wheels[]:  FCirrovaWheelBuildDesc
      StableId, MountLocation(Cm), 槽位配置(Slot), 轮胎配置(Tire),
      悬挂参数(顶层旧字段+新增 SuspensionForceEffect), AxleIndex, bEnabled, bDriven, bSteerable, ...
  Axles[]:   FCirrovaAxleBuildDesc
      StableId, WheelIndices(由 AxleIndex 收集), bDriven, bUseDifferential,
      DifferentialMaxTorque, AxleInertia, TorqueWeight, ...
  PrimeMover: { Engine | Motor, params }（单原动机槽；多原动机不在基线/本轮范围）
  Clutch:    { bEnabled, MaxTorque, Strength }（可选）
  Gearbox:   { ForwardRatios[], ReverseRatios[], FinalDriveRatio, Inertia,
               TransmissionType, GearChangeTime, GearHysteresisTime,
               TransmissionEfficiency, AutoReverse, ShiftUp/DownRPMRatio,
               AutoStartThrottleThreshold, ... }
  CenterDrive: { 驱动轴列表/权重, 中央差速限滑, 惯量, bUseDifferential }
  PtoTap:     保留零惯量 FAxle(4, 0) 取力轴（Engine→PtoTap→Gearbox），Pto1/Pto2/Pto3 锚点键
  Modules:    现有模块配置/文档与锚点（Pto1/Pto2/Pto3）
  LegacyFlags: 兼容旧属性映射结果
  VisualBindings: 视觉绑定（GT 持有，不进入 PT 拓扑，但通过 StableKey 与节点/轮对应）
```

构建器步骤（`FCirrovaTopologyBuilder`，GT）：
1. 对 Spec 做零信任校验（有限值、范围、唯一 StableId、轮轴索引合法、非空轮集合、比例非零/非负、悬挂 rest/min/max 合法、发射器/离合器参数等）；失败返回可读错误，不构建。
2. 按确定顺序创建节点：Cockpit/Driver 信号源 → Chassis → PrimeMover → Clutch（若有）→ PtoTap → Gearbox → CenterDrive/Axles（按 StableId 排序）→ 每轮 Suspension → Knuckle → Wheel → 信号路由；创建顺序稳定使节点索引与端口键稳定。旧单原动机/前-后轴布局必须生成与当前等价的图连接（含 PtoTap/Pto1-3 锚点）。
3. 连接旋转链、悬挂空间链、信号链；按需求创建常信号源/分发器；注册模块锚点端口（PTO 及新增的轴/轮锚点）；Pto1/Pto2/Pto3 键保持与现有 `FCirrovaModuleAssembly::SetAnchorPort` 名称兼容。
4. 执行 `FCirrovaModuleAssembly`（使用候选 Base 图 + 现有模块配置/图文档）编译；失败则丢弃整个候选。
5. 将编译计划映射为 `FCirrovaRuntimePlan`：模拟器、稳定键表、轮布局（每轮关联轮节点、悬挂节点、转向节节点、轴索引、若干端口句柄、固定参数）、模块效应器、触发源、修订号。
6. 返回候选计划给 GT 发布（不触碰 PT 运行态）。

旧属性到 Spec 的兼容映射：

| 旧属性 | 新 Spec 字段 | 兼容规则 |
|---|---|---|
| `WheelConfigs`（挂点/半径/宽度/悬挂/可转向） | `Wheels[]` 对应字段 | 直接映射；`StableId = WheelConfigs` 索引；`AxleIndex` 默认按 `MountLocation.X >= 0` 分前/后 |
| `DriveLayout`、`*DifferentialMaxTorque`、`*AxleInertia`、`bUseDifferential` | `Axles[]`、`CenterDrive` | 旧布局生成前/后轴；FWD/RWD 仅驱动对应轴；AWD 生成中央差速器（保持现有结构与限滑扭矩） |
| `Engine*` / `EngineTorqueCurve` / `EngineIdleRPM` / `EngineIdleTorque` / `EngineBrakingTorque` / `bUseEngineBrakingCurve` | `PrimeMover.Engine` | 同值迁移，旧字段仍为权威输入；新 `bUseMotor` 切换时用电机字段 |
| `GearRatios` / `GearboxInertia` | `Gearbox.ForwardRatios`/`Inertia` | 旧 `GearRatios` 语义保持为前进挡比；新增 `ReverseGearRatios`、`FinalDriveRatio` 等默认 0/1/手动/0 换挡时间 |
| `DragCoefficient`/`FrontalArea`/`DownforceCoefficient`/`AeroCenterOfPressure`/`bEnableAerodynamics` | 仍由运行时读取（A3） | 不迁移到 Spec，保留为运行时气动配置 |
| `AntiRollBars` 按 WheelConfigs 索引 | 轮索引→StableId 映射 | 重建后按轮 StableId 保留连接；无效索引跳过并告警 |
| `bEnableAckermannSteering`/`SteeringRateLimit`/`MaxHandbrakeTorque`/`bHandbrakeRearOnly`/`MaxBrakeTorque`/`Front/RearBrakeTorqueScale` 等 | 全局默认值 | 逐轮新字段未设置时继承全局值；旧行为完全等价；转向旧兼容模式见 02 §5.4 |
| `AntiRollBars`（按 WheelConfigs 索引） | 轮索引→StableId 映射（不迁移到 PT 拓扑配置） | GT 构建时按轮索引解析为 StableId；重建后按 StableId 重映射；无效/重复对跳过并告警 |

### 4.2 运行态 `FCirrovaVehicleRuntime` 扩展

`FCirrovaRuntimePlan` 只保存不可变元数据（模拟器对象本身、稳定键表、轮/轴布局、模块/效应器集合、修订号）；PT 可变字段（本步应用触发电平、继承失败告警标记、自动变速箱/轮状态/迁移缓存、悬挂/射线缓存、网络桥）全部属于 `FCirrovaVehicleRuntime`。保留现有成员，新增/重组为以下分组（`CirrovaVehicleRuntime.h`）：

| 分组 | 内容 |
|---|---|
| 计划与订阅 | `TSharedPtr<FCirrovaRuntimePlan> Plan`（替代现有 `Graph`）；`AppliedRevision`；`PendingReset`（物理状态重建时重置） |
| 轮运行时 `FCirrovaWheelRuntime` | 现有全部字段 + `StableId`、`WheelAngleRad`、`SteeringState`（目标/当前/速率/初始/回正）、`AutoHandbrakeActive`、`MaxRotationVelocityRadPerSec`、`ForceApplicationPoint`、`bSteeringEnabled`、`bHandbrakeEnabled`、槽位/轮胎配置镜像、`bSwapAxis`、`bReverseDirection`、`LastContact`（事件边沿）、`LastSlip`、`LastBottomOut`、`PendingGroundReaction` |
| 动力运行时 `FCirrovaPowertrainRuntime` | 原动机类型、`EngineOmega`/估计 RPM、`EngineNetTorque`、离合接合度/输入轴跟踪、变速箱状态（`CurrentGear`、`TargetGear`、`ShiftTimer`、`HysteresisTimer`、`LastEngagedGear`、`bNeutralRequested`、`bAutoReverse` 逻辑）、手动换挡脉冲队列、效率参数、当前挡位比（由运行时计算并写回或作为 gear 信号索引） |
| 输入/控制运行时 | 当前与上一帧输入快照（含 `ClearAfterConsumed` 脉冲待消费状态与每步消费次数）、ABS/TCS 调制数组、自动手刹状态、TCS 调制、输入闸门结果（实际值已由 GT 产快照）、本地控制标志（网络用）、本步应用触发电平（`TArray<float>`） |
| 输出/事件运行时 | `bGrounded` 旧值、逐轮触地/滑移/触底边沿集合、换挡前挡位、模块增删待报告列表（由计划差异直出）、最后求解 dt/子步信息、被移除轮的回收状态表（有界） |
| 网络桥 | `FCirrovaNetworkBridge`：PT 最新状态镜像、待应用网络状态/输入槽、当前网络输入快照、重演标志、序列化缓冲；以值语义 POD + 短临界区/原子交换供 PT legacy 数据回调与 GT 通信 |
| 悬挂/约束运行时 | 现有原生约束指针、逐轮约束长度/pushout、悬挂压缩缓存、resim 地面缓存（见 04 文档）、是否约束创建失败标记 |
| 视觉/动画运行时（GT 侧独立结构） | 视觉绑定数组、静止位姿缓存、动画槽位表、骨骼/组件映射（不在 PT 运行态中） |

### 4.3 运行时新增状态（跨重建与网络）

必须可复制/可回滚的状态清单（进入 `FCirrovaNetworkState` 与计划迁移）：

- 原动机：发动机/电机角速度（容器旋转载荷）、怠速/限速内部状态（若有）、输出扭矩。
- 离合器：接合量、输入轴转速（若无独立自由度则由容器载荷导出）。
- 变速箱：`CurrentGear`、`TargetGear`、换挡剩余时间、滞后计时、上次非空挡位、自动倒挡状态、中立请求标志。
- 车轮：角速度（容器载荷）、轮角累积（`WheelAngleRad`）、转向角状态、ABS 调制、TCS 调制、自动手刹激活状态、触地/滑移/触底边沿状态（事件去重，网络状态可不复制边沿但在 GT 去重）。
- 悬挂：压缩量（可由几何推导也可缓存）、约束长度、当前是否接触。
- 模块/效应器：可声明持久状态（通过 `FCirrovaModuleExecutor` 扩展接口序列化），无声明模块不进入网络状态。

内部缓存（不可复制/不需要回滚）：接触候选列表（GT）、阻挡对象、调试、视觉绑定、缓存的网络发送序列化缓冲。

## 5. 输入管线（GT → PT）

### 5.1 数据类型

```text
FCirrovaChannelValue   { EType {Bool, Int, Float(Axis1D), Vector2D, Vector3D}; 联合存储; 有限性/范围规范化 }
FCirrovaControlFrame   {
    // 固定驾驶控制（兼容旧 setter 的默认生产者写入）
    Throttle[0,1], Steering[-1,1], Brake[0,1], Handbrake[0,1], Clutch[0,1],
    Boost[0,1], Pitch[-1,1], Roll[-1,1], Yaw[-1,1],
    Gear int32 (0 空挡, >0 前进挡, <0 倒挡),
    bReverseRequest, ChangeUpPressed, ChangeDownPressed, bNeutralReset,
    bEngineEnabled (默认 true；由 EngineEnabled 通道/点火组件控制),
    // 命名通道表（模块/扩展/状态输入）
    TMap<FName, FCirrovaChannelValue> Channels;
    TMap<FName, FCirrovaChannelValue> States;
    bKeepVehicleAwake;
    // 只读状态由异步输入附加传递（GT 采集）
    float CurrentTimeDilation; float AirDensityKgM3; FVector GravityMps2;
    // 量化位数/步长配置在 GT 侧应用，量化后的浮点进入 PT
}
```

默认通道名（与基线命名对齐，全部为常量 `FName` 集中定义于 `CirrovaVehicleInput.h`）：
`Throttle`、`Steering`、`Brake`、`Handbrake`、`Clutch`、`Boost`、`Pitch`、`Roll`、`Yaw`、`Reverse`、`ChangeUp`、`ChangeDown`、`Gear`、`TransmissionNeutral`、`EngineEnabled`。
固定字段与命名通道的唯一映射：`Throttle`↔Throttle、`Steering`↔Steering、`Brake`↔Brake、`Handbrake`↔Handbrake、`Clutch`↔Clutch、`Boost`↔Boost、`Pitch`↔Pitch、`Roll`↔Roll、`Yaw`↔Yaw、`Reverse`↔bReverseRequest、`ChangeUp`↔ChangeUpPressed、`ChangeDown`↔ChangeDownPressed、`TransmissionNeutral`↔bNeutralReset、`EngineEnabled`↔bEngineEnabled；`Gear` 仅作为固定 int 字段，不另设同名命名通道（若用户 `SetInputInteger("Gear", ...)` 映射到固定 Gear）。

兼容层：
- `SetThrottle/SetSteering/SetBrake/SetHandbrake/SetGear` 保持现有写入行为，写入默认输入生产者的固定字段；若用户设置了自定义 `InputProducer`，这些 setter 仍写入“直写覆盖值”，由生产者决定是否合并（默认生产者直接使用）。
- 新增 `SetClutch/SetBoost/SetPitch/SetRoll/SetYaw/SetReverse/SetEngineEnabled`、`SetGearInput`、`ResetTransmissionToNeutral`、`SetInputBool/Integer/Axis1D/Axis2D/Axis3D`、`SetStateBool/Integer/Float/Vector2D/Vector3D`、`AddInput(FName, Type)`（声明命名通道）。
- 新增 `SetInputProducerClass(TSubclassOf<UCirrovaVehicleInputProducer>)`、`GetInputProducer()`、`SetControlEnabled/SetControlsEnabled/SetAllControlsEnabled/IsControlEnabled/GetDisabledControls`。
- 新增 `SetInputQuantizationSteps(int32)`（0/默认=不量化；>0=按步长量化为 N 个离散级，例如 65535；量化只作用于传入 PT 前的控制值，显示/逻辑读 GT 值不受影响）。
- 输入缓冲动作：`SetInput*` 默认 `Override`；提供 `BufferAction` 参数支持 `Combine`/`Average`；`ClearAfterConsumed` 标志应用于脉冲类通道/`Gear` 请求，在多子步下仅首次消费有效。输入配置比较使用「名称+类型+标志」而非仅名称。

### 5.2 输入生产者抽象（GT）

```text
UCLASS(Abstract, Blueprintable)
class UCirrovaVehicleInputProducer : public UObject
  virtual void Initialize(UCirrovaVehicleComponent* Vehicle);
  virtual void ProduceInput(float DeltaTime, FCirrovaControlFrame& InOutFrame);
```

- `UCirrovaDefaultInputProducer`：以组件旧 setter/新 setter 写入的缓冲值产出帧；支持逐通道平滑（上升/回落速率 + 可选平方曲线/自定义数组，关闭时直通）。
- `UCirrovaPlaybackInputProducer`：给定输入帧序列循环/单次回放；固定种子生成，不依赖全局随机状态；供确定性与回放测试。支持两种模式：GT 逐帧产出，或缓冲以索引由 PT 按输入步号/求解器帧号取值（用于复现多子步确定性）；回放缓冲在 `Initialize` 时重置，禁止运行时单调增长。
- `UCirrovaRandomInputProducer`：按「种子 + 步号分组」确定性生成（类似 Singularis 的做法）；可由组件固定或测试配置。
- 生产者生命周期：由组件创建（Outer=组件）并持有 `UPROPERTY` 引用；`SetInputProducerClass` 时销毁/替换并在重建输入配置后调用 `Initialize`；生产者运行在 GT，不直接触碰 PT 数据；`ProduceInput` 在 `OnPhysScenePreTick` 中调用。回放录制默认记录**原始/最终帧**并在回放时跳过平滑/量化或使用录制值原样回放（二选一固定为：录制最终帧（已闸门/平滑/量化），回放时直接作为最终控制帧不再重复平滑/量化，文档测试覆盖）。

### 5.3 输入处理顺序（每 GT 产帧）

1. 生产者 `ProduceInput` 生成帧（包含直写 setter 的默认值）。
2. 若有控制图：以当前车辆遥测构造 `FCirrovaControlInputs`（扩展输入名），执行 `ControlGraph->Evaluate(DeltaTime, Inputs)`；将 Output 通道值：
   - 写模块命名触发电平（浮点 `TriggerLevel = clamp(value,0,1)`；旧模块上下文按 `>0.5` 生成 `bTriggered` 兼容；现有 `SetModuleTrigger/SetTriggerChannel` 继续写 1/0）；
   - 写命名模拟通道 `Channels[channel] = Float(value)`（若通道名恰为固定通道保留名则同步固定字段并记录一次告警；`Gear` 保留名映射到固定 Gear 并按挡位规则处理）。
3. 应用控制闸门：对每个被禁用的输入名，以类型中性值覆盖（Bool=false, Int=0, 标量/向量=0；`TransmissionNeutral` 系统通道不受闸门影响）；闸门按名称在 GT 保存，输入配置重建后仍有效。
4. 平滑（生产者/组件配置）：按通道对连续输入做升降速率限幅（若启用）。
5. 量化：按配置将浮点控制值量化为离散级（非有限值先按 0 处理；量化后的值范围仍钳制）。
6. 组装异步输入快照：固定字段 + 命名通道排序数组（避免 PT 读取 TMap 顺序差异；键按名称排序、数量上限 64/值类型一致校验）；同时拷贝时间膨胀、KeepAwake、本地控制标志、模块计划/修订/触发与模拟电平、阻挡对象。
7. PT 侧按通道名从快照中查表（快照在 PR 前已排序；只在 PT 缓存名称→下标的一次映射或按名线性查找上限范围内）。

### 5.4 挡位/换挡输入语义

- `Gear`（绝对目标）：
  - 手动挡：目标挡位直接生效（若 `GearChangeTime > 0` 则先经空挡过渡 `GearChangeTime` 秒）；`0` 空挡；正/负对应前进/倒挡索引；越界钳制。
  - 自动挡：除 `0`（空挡请求）外，忽略手动目标（记录一次告警可选）；由自动逻辑控制。
- `SetGearInput(Gear)`：手动逐挡请求（按当前挡位逐挡步进、超时重试、待确认脉冲），自动挡仅接受 `0`；越界按实际挡数钳制。实现参考基线语义但以独立状态机放在 GT；实际挡位变化由输出确认。
- `ResetTransmissionToNeutral()`：持续发送空挡请求脉冲直到输出确认空挡；清除未完成手动请求。
- `bReverseRequest`（`Reverse` 通道）：自动挡方向请求：true 时目标方向为倒挡（若存在倒挡齿比），false 时目标方向为前进挡；由自动换挡状态机经空挡过渡切换并钳制。`bAutoReverseFromBrake` 为新增可选配置（默认关闭），开启后在停车制动时按 02 §3.3 规则请求倒挡。手动挡不使用 `bReverseRequest` 自动换向，方向由 Gear/挡位请求决定。

## 6. 调度器、输出记录与插值

### 6.1 调度器扩展

- **事件绑定**：
  - `PostInitialize`：获取物理场景，若空或非游戏世界记录告警并跳过；绑定 `OnPhysScenePreTick`/`PostTick`；创建异步回调与轮胎约束容器（现状保留）。
  - 新增 `FWorldDelegates::OnNetDriverCreated` / NetTokenStore 就绪回调（见 04 文档）；`Deinitialize`/`UnbindEvent` 对称解绑。
- **输入注入**：
  - 普通帧：`OnPhysScenePreTick` 填充异步输入。
  - 网络/按步输入：在自有 `FCirrovaAsyncCallback` 上启用 `ESimCallbackOptions::InjectInputsExternal`，覆写 `OnInjectInputs_External(int32 PhysicsStep, int32 NumSteps)`；在该回调内按步准备输入（网络输入由 legacy 数据 `ApplyData` 写入桥/待处理槽，或非重演时使用本机最新输入），不直接强转 `FNetworkPhysicsCallback`。PreTick 仍负责产出本机帧输入快照；多子步/网络输入语义见 04 §5.3。
- **输出记录**：
  - 新增 `FCirrovaOutputRecord`：
    - 保存最近两次 `TSimCallbackOutputHandle<FCirrovaAsyncOutput>`；`ConsumeOutput` 顺序同基线双缓冲。
    - `GetInterpolationFactor(resultsTime, asyncDt)`：每个输出带 `InternalTime`（Sim 开始时间）与 `DeltaSeconds`；Alpha = clamp((ResultsTime - AsyncDt - Prev.InternalTime) / (Next.InternalTime - Prev.InternalTime), 0, 1)，分母 <= 0 时 Alpha=0（帧差守卫）。
    - 若输出含多个子步（同一帧产生多个输出），只保留最新两帧的输出用于插值；事件聚合所有弹出的输出（按车辆 ID 配对）。
  - `OnPhysScenePostTick`：
    1. 在 `ResultsTime > LatestOutputResultsTime` 时（或总有新输出时）弹出全部输出，缓存到记录器，聚合各载具 `AppliedRevision`、事件与模块增删列表。
    2. 取上一/下一输出与 Alpha，调用组件 `ConsumeAsyncOutputs(prev, next, alpha)`：GT 端计算插值后的显示数据与原始最新数据；事件仅用最新原始数据边沿检测。
    3. 无下一输出时（仅一帧输出/停步），Alpha=0 使用最新可用数据，不产生未初始化值。
    4. 之后释放待回收运行态。
  - 组件侧保存（与 03 §1 一致，不得混用）：
    - `WheelStates` / `GetWheelStates()`：**最新原始输出**的显示值（保持现有测试与蓝图语义，事件/控制图输入/传感器也读它）；
    - `InterpolatedWheels`（`TArray<FCirrovaInterpolatedWheelState>`）：供动画/表现使用的插值结果（角度/转向/悬挂/模块动画）；
    - `FCirrovaVehicleTelemetry`：由原始最新输出与 GT 物理状态派生；
    - 事件边沿检测只读原始输出；重演帧输出不进入上述状态。
- **诊断**：记录 PreSimulate/PostSolve/StepWall 耗时（既有），新增输出等待/插值耗时；保持接口。
- **`showdebug`**：注册 `AHUD::OnShowDebugInfo`（按 World 查找并只显示该 World 的载具，或经子系统获取）或提供控制台命令；见 03 文档。

### 6.2 多子步与输出一致性

- 每个子步的输出携带该步结束后的快照；GT 展示插值以最新两帧时间戳为准。
- 离散事件（换挡、触地、触底、滑移、锁止、模块增删）在一次 GT 后处理内按车辆合并：同一步内多次触发只广播一次或按状态变化边沿；重演帧不广播。
- 轮角位置/转向角在 PT 每步积分；网络重演时随状态回填。

## 7. 物理接入与约束扩展

### 7.1 物理根解析

新增 `FCirrovaPhysicsRoot`（GT 解析、PT 使用所需句柄）：

| 项 | 获取方式 |
|---|---|
| 根代理 `IPhysicsProxyBase*` | 优先级：① 显式外部注入 `SetPhysicsProxyOverride(IPhysicsProxyBase*)`；② 拥有者根 `UPrimitiveComponent` 的 `BodyInstance->GetPhysicsActor()`；③ 若根为 `UClusterUnionComponent`（或其派生）则调用引擎 `UClusterUnionComponent::GetPhysicsProxy()`（无 BodyInstance）；非受支持类型记录一次告警 |
| 物理对象 `FPhysicsObjectHandle` | 单粒子代理：`FSingleParticlePhysicsProxy::GetPhysicsObject()`；Cluster Union：`FClusterUnionPhysicsProxy::GetPhysicsObjectHandle()` |
| PT 刚体粒子 `FPBDRigidParticleHandle*` | 单粒子：`FSingleParticlePhysicsProxy::GetHandle_LowLevel()->CastToRigidParticle()`；Cluster Union：经 `FClusterUnionPhysicsProxy` 的求解器/`FClusterUnionManager::FindClusterUnion(Index)->InternalCluster`（PT 上下文）解析；解析失败返回空跳过并限频告警 |
| 原生悬挂约束创建 | 在 GT 用 `FPhysicsInterface::CreateSuspension(PhysicsObject, LocalOffset)`，对单粒子与 Cluster Union 对象均尝试；失败则该轮回退弹簧力 |
| 轮胎约束绑定 | 共享容器 `AcquireConstraint(Particle, OwnerId)` 使用解析出的根刚体粒子；若为空则该轮不启用约束（回退显式力子步） |
| 地面代理约束支持判定 | 仅当命中粒子是单个刚体粒子且原生悬挂目标接受其代理时启用；否则该轮回退弹簧力（保持现状），并记录原因一次 |

注意：
- `UClusterUnionComponent` 的物理代理/粒子可能随部件增删而重建/变更（物理状态重建），组件需在 `OnCreatePhysicsState`/`OnDestroyPhysicsState` 或根解析变化时重建约束绑定（见 7.4），并通过 `OnPhysicsStateChanged` 等价事件通知外部。
- 轮胎约束绑定必须校验「槽位已绑定粒子 == 当前根粒子」：`BindTireConstraints` 在根粒子身份变化/槽位所有者不匹配时释放并重新 `AcquireConstraint`，不能仅凭 `IsBoundToOwner` 复用旧粒子。
- `FCirrovaWheelRuntime::GroundProxy` 不长期缓存裸代理指针：接触命中后在同一步使用；跨步地面反力改用可验证的物理对象/粒子句柄 + 动态查询，或记录上一帧的粒子弱校验；销毁/重建时清理，禁止悬垂访问。

### 7.2 轮胎摩擦约束扩展（`FCirrovaWheelFrictionConstraints`）

`FCirrovaWheelFrictionSettings` 增加：
- `ForceApplicationPoint`（世界坐标 cm）：默认等于 `ContactPoint`；配置了 `ForceOffset` 时由运行时在接触坐标系叠加偏移得到。约束的 `Arm` 使用该点而非接触点。
- `SlipModifier`/有效上限由运行时按轮胎模型计算后写入既有 `LongitudinalForceLimit`/`LateralForceLimit`（不改变容器求解算法结构）；若需要两轴独立饱和语义，保持坐标块迭代的椭圆计算不变。
- `GroundReaction` 输出：`FrameResults` 增加对地面的等大反向冲量（由运行时在 PostSolve 后记录并可选施加，见下）；仅在命中动态刚体且非自车时记录。
- 保持 `WheelInverseMass`、`LocalOmega`、制动容量语义与现有测试一致。
- 约束容器生命周期：不新增第二个容器；重演/拓扑重建时只更新槽位设置与粒子绑定；粒子身份变化时释放旧绑定后重新获取槽位。

### 7.3 力决路径（模块/气动/回退）与地面反力

- 模块命令缓冲在 PreSolve 产生，按现有流程在 PreSimulate 施加到根粒子（`Particle.AddForce/AddTorque`）；预算与排序保持。
- 气动/下压力/角阻尼也在 PreSimulate 施加；所有力在施加前做有限性校验与零/极小跳过。
- 轮胎结果在地面反力可选开启时，于 `PostSolve` 将上一物理步的冲量换算为力/力矩施加到动态地面粒子（`AddForce/AddTorque`，仅当命中粒子存在、动态、非自车且有效）；设置 `bApplyWheelForceToGroundBody`（默认 false 保旧行为；基线默认 true，文档注明）与 `GroundForceScale`（默认 1.0，范围 [0,10]）；施加前校验地面粒子仍有效且非自车；非有限/异常缩放归零或钳制。注意施加时机属于下一物理步累积力，记录 1 步延迟语义并在文档说明。
- 悬挂回退力/预载的施加点使用轮心（或按力作用点配置），保持现有一致性。

### 7.4 物理状态生命周期与重绑定

**关键前提**：`UActorComponent::ShouldCreatePhysicsState()` 默认返回 false（UE 5.9 `ActorComponent.h:882`），不覆写时 `OnCreatePhysicsState` 永远不会被调用；且 `OnCreatePhysicsState` 可能早于 `BeginPlay` 与兄弟组件就绪。因此生命周期重新设计如下：

1. **覆写 `virtual bool ShouldCreatePhysicsState() const override { return true; }`**，并在 `OnCreatePhysicsState/OnDestroyPhysicsState` 中调用 `Super`。
2. `BeginPlay`：保留配置读取、静态校验与诊断日志；不再一次性假设物理状态永久存在；可触发一次幂等初始化/重试。
3. `OnCreatePhysicsState`（幂等）：
   - 解析根物理代理/物理对象（含外部 override）；
   - 创建输入生产者与控制图运行环境（若尚未，确保在 GT）；
   - 仅当根物理对象、调度器（已绑定 AsyncCallback）与物理场景均就绪时构建/注册；否则置待初始化标志，在首个有效 GT Tick/PreTick/根物理状态就绪事件中重试，不永久禁用组件；
   - 构建初始拓扑计划（构建 Spec → 候选计划 → 发布为初始修订 = 1）；
   - 注册到调度器（若尚未）；
   - 按视觉绑定应用轮视觉组件碰撞抑制；
   - 若网络预测开启且网络组件已注册/初始化：创建数据历史（04 文档）；
   - 记录 `bPhysicsStateActive=true`。
4. `OnDestroyPhysicsState`（幂等）：
   - 从调度器注销（延后释放 PT 运行态）；
   - 释放原生悬挂约束（GT + 场景写锁）；
   - 恢复全部被抑制的轮视觉碰撞状态；
   - 移除网络数据历史；
   - 清理 GT 缓存（当前修订、遥测、事件状态、待初始化标志）；输入配置/模块文档等可重建状态按 03 组件语义保留；
   - 网络组件/代理覆盖仅在显式销毁时清理；
   - 记录 `bPhysicsStateActive=false`。
5. `EndPlay`：确保以上清理幂等执行（与物理状态销毁可能先后发生）；清理定时器/委托/子系统引用。
6. 重入/根变化保护：`bPhysicsStateActive` 标志防止重复注册/重复初始化；`SetPhysicsProxyOverride` 或根物理对象变更时重绑约束与粒子身份；旧计划引用在 PT 不再使用后通过 `EnqueueCommandImmediate` 释放。
7. 外部物理代理注入：`SetPhysicsProxyOverride(IPhysicsProxyBase*)` 与 `OnVehiclePhysicsStateChanged`（原生+动态）等价提供基线 `SetPhysicsProxy`/`OnPhysicsStateCreatedNativeEvent` 能力；物理状态重建后自动重新解析根并广播。

## 8. 1D 求解器与容器扩展

| 扩展 | 位置 | 设计 |
|---|---|---|
| 有符号齿比与主减速比 | `FGearbox` / 构建器 | 配置的前进/倒挡齿比幅值与主减速比必须 >0；容器内部 `Gear` 信号：0 空挡、正值前进挡索引、负值倒挡索引（映射为负齿比）；非法/越界值退化为空挡（文档区分“配置幅值>0”与“内部有符号比值”） |
| 电动机单元 `FMotor` | `CirrovaContainerUnits.h/.cpp` 新增 | 节流信号输入 + 旋转轴输出；`r=clamp(|ω|/maxOmega,0,1)`；`shape(r)=(1 - 0.5*(1-2r)^2) * clamp((1-r)/0.1, 0, 1)`（r>=1 为 0，最后 10% 平滑收油；r=0 为 0.5）；`Torque = throttle * MaxTorque * max(0,shape)`；油门缩放；转动惯量；非有限安全 |
| 最高转速钳制 | `IUnit`/求解器 | `IUnit::MaxAngularVelocity()`（默认 0=不限）；求解器写回前按端口比值折算：对共享刚体取各端口正上限折算值的**最小**；车轮上限=min(逐轮配置>0，动力链折算>0)；引擎/电机硬钳制默认关闭由独立配置启用（保持旧 CORE 精确值），启用时同机制 |
| 传动损失（效率） | 运行时（非求解器约束行） | **定案**：`FGearbox` 仅保留运动学齿比（默认效率 1）；运行时（`FCirrovaDrivetrainRuntime`）在挂挡且非换挡过渡/非空挡时，于原动机轴注入效率损失补偿扭矩：`T_corr = -(1 - Efficiency) * T_prime_total`（`T_prime_total` 为该步原动机单元扭矩 + 运行时注入的驱动/蠕行/制动净扭矩；效率 ∈ (0,1]，1=无补偿），使传到齿轮箱的净扭矩为 `T_prime_total * Efficiency`；空挡/过渡不施加；非有限或效率无效跳过；不改变求解器比约束与 `EffectiveInertia` 理想结果；见 02 §3.5 |
| 扭矩写入合成 | `FSimulator` | 明确 `WriteTorque` 为覆盖写、`AddTorque` 为**累加写**（新增，校验有限性并限幅）；约定每步写入顺序：先 `WriteTorque` 写轮端主扭矩（轮胎反作用/矢量），再用 `AddTorque` 叠加发动机制动曲线、怠速蠕行、效率损失、限速修正、模块轴扭矩；禁止多个子系统各自覆盖同一端口 |
| 差速分配权重 | `FDifferential`/`FRotationalConstraint` | `OpenDifferential` 约束增加输出权重（默认均分 1/N，权重和归一化为 1）：约束 `ω_in - Σ w_i ω_i = 0`；支持 AWD 前后/多轴扭矩分配；与现有 LSD 摩擦约束叠加；权重非法/和 0 回退均分 |
| 差速器/轴惯量归属 | `CollectInertia` | 明确每个节点惯量归属的锚端口（首个旋转端口或显式指定）；修正当前“多体节点只计入首个端口所在体”的隐患；为 0 惯量体/端口做保护 |
| 图环/比值一致性 | `BuildRotationGraph`/`BuildBodies` | BFS 遇到已访问邻居时校验累计比值一致性；不一致记录并忽略回边（避免非物理回路破坏比值）；保持确定性 |
| 角速度读取/写入 API | `FSimulator` | 增加 `WriteOmega(Port, Omega)`、`ReadPayload/WritePayload`（Payload 有限性校验）；用于轮角回写/网络状态/重建迁移；另加 `AddTorque` |
| 载荷迁移 | `FSimulator` | `InheritPayloadsByKeys(oldSim, keyMap)`（或 UT 侧映射）替代仅指针身份匹配的继承，支持重建；先完整校验全部键与载荷合法性再统一写入（失败不半写）；现有 `InheritPayloads` 保留供模块热编辑 |
| 单元状态扩展点 | `IUnit` | 仅当求解器确实需要时，以 **无状态** 单元 + 输入信号承载状态；不在 `IUnit` 中引入可变成员（状态放 PT 运行时/网络状态） |

> 设计取舍：变速箱/离合/发动机的状态机在 PT 运行时（`FCirrovaPowertrainRuntime`）执行，通过既有信号端口把「当前挡位索引」「离合接合量」等写入容器，再让无状态单元在求解器内完成速度级约束；这样不破坏容器纯粹性与确定性，状态也自然可进入网络复制。

## 9. 动态拓扑重建

### 9.1 触发来源

| 来源 | API | 说明 |
|---|---|---|
| 配置变化（GT 调用） | `TryRebuildTopology()` / `SetWheelEnabled(Index, bEnabled)` / 属性设置后显式重建 | 从当前组件配置生成 Spec → 候选计划走 3.1 协议 |
| 轮/传动部件的增删替换 | `TryApplyParts(const TArray<FCirrovaPartSnapshot>&)` | 由宿主或可选 Cluster Union 追踪器提供快照；映射到 Spec；空快照语义：若当前存在模块/轮则清空拓扑（载具解体），若当前本就为空则无操作（幂等，基线语义）；部件重新添加后重建 |
| 父节点重挂/原位限速 | `TryReparentPart` / `TrySetWheelSpeedLimit`（或合并进 `TryRebuildTopology` 的原子补丁） | 以同一计划发布协议提交；核心实现通过合并到新计划并以稳定键迁移状态，保留积分状态/动画槽位，不依赖树节点原位修改 |
| 物理状态重建 | `OnCreatePhysicsState` / 根代理变化 | 重新绑定约束、重建计划（状态可保留 GT 侧输入/配置；PT 状态以新物理体为起点） |
| 模块编辑 | `TrySetModules/TrySetModuleGraph/TryLoadModuleGraphJson` | 保留现有路径；可共享同一计划机制但仅替换模块图/效应器，保留核心拓扑 |

### 9.2 状态保留矩阵

| 状态 | 重建时策略 |
|---|---|
| 输入（Throttle/Steering/... 与命名通道缓冲） | GT 保留；重建不丢失 |
| 轮角累积 `WheelAngleRad` | 按轮 StableId 保留 |
| 转向角（实际值） | 按轮 StableId 保留并作为新转向状态初值（避免重建瞬间回正） |
| 挡位/换挡计时/滞后/中立请求 | 若新计划包含变速箱，按变速箱 StableId/唯一槽位保留；否则丢弃 |
| 发动机/电机角速度 | 通过 `Shaft` 稳定键的 rotational payload 迁移；若键无匹配则从 0/怠速初始化 |
| 离合接合/输入轴状态 | 由输入与容器载荷自然重建；接合量由输入重算 |
| ABS/TCS 调制 | 按轮 StableId 保留 |
| 事件边沿状态（触地/滑移/触底） | 保留旧状态；重建后第一次输出与新状态比较：保留轮沿用旧边沿状态，新增/重新加入同 StableId 的轮初始化为其首个输出状态（不产生虚假边沿），被移除轮不补发事件（由移除事件通知订阅者）；载具初始首帧按 03 §5 规则处理 |
| 被移除轮的状态 | 轮角/转向/ABS/TCS/自动手刹进入 PT 有界回收表（按 StableId，上限如 16）；同 StableId 重新加入时恢复；超出上限或不同 StableId 从初始值开始 |
| 视觉绑定与静止位姿 | GT 按 StableId 复用；新轮捕获首次静止基准；被移除轮释放 |
| 碰撞抑制快照 | 按视觉组件共享引用计数；重建期间保持，移除轮恢复 |
| 效应器状态 | GT 按 StableId 复用执行器实例；无 StableId/类型变化的执行器重建并 `Reset` |

### 9.3 可选的 Cluster Union 部件快照追踪

- 提供 `UCirrovaClusterUnionPartTracker`（可选组件/对象，不作为核心依赖）：
  - 绑定 `UClusterUnionComponent` 的部件增删事件（引擎公开事件，若可用）；
  - 读取群集子粒子/组件映射构建 `FCirrovaPartSnapshot`（PartId、组件、粒子、相对变换、按标签/名称映射的轮位/轴/模块角色）；
  - 脏标记只在真正取到有效快照后清除（失败保留待下帧重试）；
  - 空快照（全部部件脱离）经 `TryApplyParts` 清空拓扑/模块（载具解体），之后重新添加部件可重建；
  - 组件/粒子查找使用引擎提供的真实粒子索引与组件映射，不按数组下标猜配；
  - 不实现组件层级拓扑，不复制 Singularis 的适配器/SU 体系。

### 9.4 轮视觉件碰撞抑制

- 配置：**唯一来源为 `FCirrovaVisualBinding`**（见 03 §2.1）：绑定 `TargetKey`（轮/模块）、`Component`（FComponentReference，GT 解析缓存）、`bAnimateRotation/bAnimateTranslation`、`bSuppressCollisionWhileSimulating`（默认：绑定目标为轮时 true，模块 false；显式可覆盖）、可选 `SuppressedCollisionMode`（默认 QueryOnly）与响应（默认全忽略）。不另设每轮 `VisualComponent` 字段，碰撞抑制从轮目标的视觉绑定解析组件；同一组件被多个绑定引用时以引用计数/合集管理。
- 抑制流程：
  - GT 注册/重建时，对每个有效视觉组件捕获原始 `CollisionEnabled`、`CollisionResponses`、`bSimulatePhysics` 到 `FSuppressedWheelCollision`（按组件弱引用，共享组件只记录一次/引用计数）；
  - 施加抑制（先停独立模拟，再改碰撞启用与响应）；
  - 每帧/重建时对账：活动轮集合 vs 已记录集合；外部系统可能恢复碰撞（装备系统/物理重建），周期重放抑制；
  - 轮移除/重建/EndPlay/物理状态销毁时恢复原始状态并清理记录；组件销毁后清理弱引用条目；
  - 与 `Owner` 其它碰撞体：检测到未绑定视觉轮的多余碰撞体仍保留诊断日志（不自动禁用用户碰撞体，除非显式配置）。

## 10. 时间膨胀、多子步与数值边界

- **时间膨胀来源**：`World->GetWorldSettings()->GetEffectiveTimeDilation()`（GT 读取，clamp 到 [0.01, 100]，非有限按 1）在输入快照中传入。`GetDeltaTime_Internal()` 为求解器 sim dt（已受膨胀影响）；所有动力学积分只使用 sim dt。悬挂射线/球扫的“运动前瞻补偿”按基线公式：仅当 `TimeDilation < 1` 时沿悬挂轴延长 `|v·axis| * simDt / TimeDilation`（即按未膨胀的真实帧长估计位移），补偿量钳制到 `min(2*Radius, 1.0*MaxLength)` 上限（具体常数在 02 §6.3 固定并有 CORE/T55 断言）；`TimeDilation >= 1` 或非有限时补偿为 0。
- **DeltaTime 边界**：非有限或 <=0 时跳过仿真步（保留状态、不产事件、不推进状态机）；上限可按配置裁剪但默认仅记录（保持测试一致）。
- **Reset/Teleport**：提供 `ResetVehicleState()`（不销毁/重建物理状态，与基线 `ResetVehicleState` 的 ClearRawInput+Destroy/Create 语义不同）：GT 清空驾驶输入与闸门外的输入缓冲（保留配置/模块文档），并向 PT 排队一个重置请求，在 PreSimulate 步边界清零轮角、转向状态、变速箱到配置初值/空挡、ABS/TCS、静态保持状态、事件边沿；`TeleportVehicle(Transform, bSweep)` 调用根组件传送后排队 PT 请求刷新约束/下一物理步重新求解接触；不跨线程直接改 PT 状态。
- **非有限值防线**：所有输入值在 GT 产帧时清洗；PT 读快照再校验；计算输出前过滤；遥测写入 GT 前检测并限频告警（保留现有 `bWarnedNonFiniteTelemetry`）。

## 11. 兼容与迁移

1. 所有既有属性、USTRUCT 字段名与语义保留；新增使用新字段或新嵌套结构。
2. 旧 `Modules` 配置/文档、控制图、外部模块 API 行为不变；新增模拟通道/输出不影响旧解析。
3. 旧测试不修改断言；如新特性默认值造成数值差异，必须调整默认值保持旧行为（例如 `TransmissionType=Manual`、`GearChangeTime=0`、`TransmissionEfficiency=1`、`SuspensionForceEffect=1`、`DefaultSurfaceFriction=1.0`、自动手刹关闭、气动/推进新参数关闭、引擎软限速/超速制动/硬钳制默认关闭、`MaxRotationVelocityRadPerSec` 不限制）。
4. 弃用路径与字段映射：
   - `bEnableAckermannSteering` 保留；全局新增 `ECirrovaSteeringType SteeringTypeOverride { UseLegacyBool, SingleAngle, AngleRatio, Ackermann }` 默认 `UseLegacyBool`（true→Ackermann，false→SingleAngle）；逐轮 `Slot.SteeringType` 使用 `Inherit` 三态/枚举，显式值优先；不存在歧义默认。
   - `SteeringRateLimit` 保留：当新 `SteeringRiseRateDegPerSec/FallRateDegPerSec` 与 `SelfAligningTorqueGainDegPerNs` 均未配置（0）时走旧兼容模式（参考角限速 + Ackermann 瞬态，完全保持 T19/T21）；任一配置 >0 时走逐轮状态模式。
   - `DriveLayout` 在未配置新 `Axles` 时继续生效；配置新 `Axles` 后以新配置为准。
   - `GetEngineRPM()` 保持现有有符号公式 `EngineOmega*60/2π`（T35 等依赖）；新增遥测 `EngineRPM`/`EngineNetTorque` 独立字段，不改变旧方法。
5. 错误信息与日志：新增错误须含可操作上下文（字段、索引、值、期望范围）；同类告警每对象/每修订限频一次。

## 12. 与现有测试的可兼容性风险点（预检）

| 风险 | 现有依赖 | 规避 |
|---|---|---|
| 变速箱新增状态机导致换挡时序变化 | T3 加速、T7 驱动布局等用 `SetGear(1)` 直接挂挡 | 默认 `TransmissionType=Manual`、`GearChangeTime=0`、`GearHysteresisTime=0`；`SetGear(1)` 立即生效；自动逻辑关闭 |
| 轮胎模型扩展改变侧向力 | T14 摩擦椭圆、T21 变道等 | 滑移图默认空、`SlipModifier=1`（不衰减）、`SlipAngleLimit=0`（不截断）；新字段默认保持数学等价 |
| 车轮轴向/反转/力偏移默认值 | 全部场景 | 默认 X 轴、不反转、零偏移；无变化 |
| 转向新状态初值/升降率分离 | T19 转向、T21 变道 | 新速率/回正均未配置时走旧兼容模式（参考角限速+Ackermann 瞬态）；启用新配置时走逐轮状态模式；`SteeringTypeOverride` 默认 UseLegacyBool |
| PTO 取力轴与锚点 | T34 Propeller 依赖 Pto1 锚点；未保留将编译失败 | 新 Builder 保留零惯量 `FAxle(4,0)` PtoTap 与 `Pto1/Pto2/Pto3` 锚点；旧布局图连接保持等价 |
| 模块修订号与 `GetAppliedModuleRevision` | T29/T34 断言 Before+1（初始 1） | 组件 GT 单一权威计数器：初始 1，每次接受模块编辑或拓扑重建 +1，失败不变；PT 应用失败不计入 AppliedRevision |
| 轮胎静态摩擦/默认字段 | T14/T16 依赖静摩擦与地面摩擦比值 | 逐轮 `Tire.StaticFrictionScale` 乘入，地面静/动比保持 `sqrt(GroundStatic/GroundFriction)`；新字段默认 1/中性 |
| 扭矩注入覆盖 | T22 制动曲线；新增蠕行/限速/效率 | 新增 `AddTorque` 累加接口；每端口单一写入顺序见 §8；旧 `WriteTorque` 调用点审计迁移 |
| 触发电平类型 | T25/T27/T30/T31/T34 依赖旧触发 | `ApplyModulePlan`/`TriggerLevels` 从 `uint8` 改为 `float`（或并行 float 数组），旧 `SetModuleTrigger` 写 1/0，`bTriggered = TriggerLevel > 0.5` |
| 引擎转速符号/钳制 | T3/T35 与 CORE 精确值 | `GetEngineRPM()` 原公式不变；新引擎硬钳制/软限速默认关闭；`FEngine` 现有扭矩/怠速语义不变 |
| 输出向量与原始遥测 | 所有场景断言 | `WheelStates` 保持最新原始；插值与动画单独存放 |
| 默认表面摩擦由 1.0 改 0.7 | 物理材质缺失的测试地面 | 默认保持 1.0（可配置）；文档说明基线为 0.7 |
| 输出改为插值后遥测采样变化 | 所有场景断言基于 GT 状态 | 测试读取的 `WheelStates` 保持最新原始输出语义（插值数据单独存放），事件仍基于原始；仅动画使用插值 |
| 物理状态生命周期迁移 | BeginPlay 测试创建车辆 | 覆写 `ShouldCreatePhysicsState=true`；OnCreate 幂等初始化并在根/调度器未就绪时延迟重试；BeginPlay 仍做配置校验；不重复注册 |
| 引擎高速空转/换挡默认 | T3 加速上限；T45 新自动挡 | 引擎软限速/超速制动默认关闭；变速箱默认手动+换挡时间 0；自动挡为显式启用新配置 |
| `GroundForce` 反力 | 静态世界地面无动态粒子 | 默认关闭/只对动态刚体生效，静态地面不受影响 |
| 多子步/时间膨胀 | 默认无膨胀 | 默认时间膨胀=1，行为等价 |
