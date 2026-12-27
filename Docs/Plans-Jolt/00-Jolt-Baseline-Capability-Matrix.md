# JoltPhysics 能力基线对照矩阵

日期：2026-12-27
范围：`Plugins/Cirrova`（当前源码）与本地 `D:\WorkSpace\Vehicle\JoltPhysics`（HEAD `71ce8f55`）的 `Jolt/Physics/Vehicle` 模块、`UnitTests/Physics/WheeledVehicleTests.cpp`、`Samples/Tests/Vehicle` 与 `Docs/ReleaseNotes.md` 的逐项能力对照。
配套文档：
- `01-Modernization-Design.md`
- `02-Gap-Fill-Design.md`
- `03-Roadmap-Test-Plan.md`

## 0. 基线与判定口径

1. **能力基线的含义**：以 JoltPhysics 车辆系统对外可观察的功能、行为语义、参数化方式、数据结构与开发接口为参照，补齐 Cirrova 的能力短板并改进已有实现方式；不要求复制 Jolt 的类结构、文件布局或数值代码。
2. **明确不照搬的部分**：`VehicleControllerSettings::ConstructController` / `WheelSettings` 虚函数派生的控制器与车轮类层次（`VehicleController.h:24-37,60-62`）、Jolt 的 `ObjectStream` RTTI 反射体系、`PhysicsSystem`/`BodyInterface` 架构，以及以独立轮询循环驱动整车的组织方式。Cirrova 继续由端口图容器（`CirrovaContainer`）承载拓扑与 1D 求解、由模块/效应器承载扩展行为。
3. **路线约束**：轮胎摩擦、制动与轮端耦合保持在 Chaos 求解器内约束路线（`FCirrovaWheelFrictionConstraints` 及新增约束容器）；悬挂保持原生 Chaos 悬挂约束为主、显式力为回退；1D 动力流保持在 `CirrovaContainer` 内。引入 Jolt 已验证的参数化、数学公式、状态机语义与数据结构，不引入新物理引擎或外力施加者路线作为主路径。
4. **拓扑形态**：当前允许配置硬编码在 `UCirrovaVehicleComponent` 中，由端口图与编译计划承载；新增履带/摩托能力同样先进入硬编码构建器，不依赖资产，但保留端口图单元表达。
5. **状态图例**：
   - `已有`：当前能力与基线等价或更强，仅需回归与必要的接口补齐。
   - `部分`：当前存在对应能力，但缺少基线中的关键参数、行为、扩展点或正确边界处理。
   - `缺失`：当前无对应能力。
   - `不纳入`：与 Cirrova 路线或现代架构冲突，明确不引入。
6. **判定图例**：
   - `保留`：行为与实现保持，纳入回归。
   - `增强`：在现有能力上补充参数、语义、输出或扩展点，默认保持旧行为。
   - `新增`：新建能力。
   - `现代化`：能力存在或部分存在，但改用更现代的求解方式、参数化、数据模型或状态契约；通常保留旧行为作为兼容/回退路径。
   - `不纳入`：明确不实现。
7. **优先级**：`P0` 为稳定性、正确性或基线主力必需；`P1` 为基线完整度、性能与可维护性；`P2` 为可选增强或工具。阶段 `J0-J6` 见 `03-Roadmap-Test-Plan.md`。
8. **兼容原则**：现有 78 个自动化场景（T0-T25、T27-T31、T33-T36、T40-T82）与 `CORE` 是回归底线。行为发生变化的现代化项通过作者态 `SimulationVersion` 在 GT 构建期解析为不可变设置：版本 1（既有资产默认）保持现状语义，版本 2 启用现代默认值；运行时不按版本分支。新增能力默认关闭或由新配置存在触发。

> 编号空缺（如 A2、G3）为合并/去重后保留的稳定编号，不代表遗漏；设计文档与任务表通过现有编号追踪。

## 1. 总览

| 域 | 基线能力项数 | 已有 | 部分 | 缺失 | 不纳入 | 主要阶段 |
|---|---:|---:|---:|---:|---:|---|
| A 刚体接入、步进与生命周期 | 6 | 1 | 3 | 2 | 0 | J1 / J2 / J3 |
| B 悬挂与车轮接触探针 | 10 | 2 | 6 | 2 | 0 | J1 / J3 |
| C 轮胎、摩擦与制动 | 9 | 4 | 4 | 1 | 0 | J1 / J2 |
| D 动力与传动 | 6 | 1 | 4 | 1 | 0 | J2 |
| E 特殊载具（履带/摩托） | 2 | 0 | 0 | 2 | 0 | J4 / J5 |
| F 状态、序列化与确定性 | 4 | 1 | 3 | 0 | 0 | J0 / J3 |
| G 扩展性与架构接口 | 5 | 0 | 3 | 1 | 1 | J0 / J1 / J6 |
| H 性能、验证与工具 | 4 | 1 | 2 | 1 | 0 | J3 / J6 |
| 合计 | 46 | 10 | 25 | 10 | 1 | — |

判定合计：`保留` 9、`增强` 15、`新增` 8、`现代化` 13、`不纳入` 1。

> 计数口径：每行只归入一个域；“已有/部分/缺失/不纳入”按 Cirrova 当前源码判定；“判定”列给出下一步动作。`CirrovaEngine` 纯模型已有且 Jolt 没有的能力列在 §3，不重复计入上表。

## 2. 能力矩阵明细

### A. 刚体接入、步进与生命周期

| 编号 | Jolt 基线能力 | 基线证据（JoltPhysics） | Cirrova 现状 | 判定与方案 | 设计落点 | 阶段/优先级 |
|---|---|---|---|---|---|---|
| A1 | 单刚体载具 + 车轮接触探针（车轮不是刚体），车辆约束作为步进监听器接入物理系统 | `Jolt/Physics/Vehicle/VehicleConstraint.h`；`VehicleConstraint.cpp:87-113,161-336`；`Wheel.h` | **已有**：`CirrovaVehicleAsync.cpp::ResolveParticle/SolveContact`、`CirrovaVehicleComponent.cpp::BuildRuntime`；`FCirrovaAsyncCallback` 提供 PreSimulate/PostSolve | **保留**：维持单刚体 + 约束内求解，不引入车轮刚体 | — | J0 / P0 |
| A3 | 逐载具重力覆盖（`OverrideGravity`），并由当前重力推导世界 Up（`mWorldUp`）供探针与稳定性使用 | `VehicleConstraint.h:114-117,120-126`；`VehicleConstraint.cpp:173-190`；`ReleaseNotes.md:343-347` | **缺失**：物理重力固定；`FCirrovaVehicleAsyncInput::GravityMps2` 仅进入模块上下文与转向侧向加速度上限（`CirrovaVehicleAsync.cpp::FillModuleContextBase`、`UpdateWheelSteering`）；接触坡面判定使用 `ChassisUp`（`IsGroundContactNormal`） | **新增**：逐载具重力覆盖与有效重力/世界 Up 派生，统一作用于探针坡面、悬挂、稳定性、静态保持、转向侧向加速度与模块上下文；旧行为由默认关闭保持 | `GAP-1` | J1 / P1 |
| A4 | 最大俯仰/侧倾角在速度与位置求解阶段以约束行限制（`AngleConstraintPart`） | `VehicleConstraint.h:33,76-77`；`VehicleConstraint.cpp:410-433,605-607,644-647` | **部分**：`CirrovaVehicleAsync.cpp` 在 `PrepareVehicle` 中直接改写旋转与角速度并清零分量（约 L2842-2871）；能量不守恒、与碰撞/悬挂解耦 | **现代化**：改为 Chaos 速度/位置约束行（独立稳定性约束容器），移除手写旋转修正；旧后处理作为引擎能力不足时的回退开关 | `MOD-3` | J1 / P0 |
| A5 | 活跃/非活跃载具按 N 步执行一次车轮碰撞测试；跳过步复用接触；接触体移除/离开宽相时清除接触并恢复最大悬挂长度；步计数由刚体 ID 播种 | `VehicleConstraint.h:174-183`；`VehicleConstraint.cpp:112,195-282`；`ReleaseNotes.md:50-52,406-408` | **缺失**：`SolveContact` 每个物理步逐轮完整探测；重演射线缓存只服务网络重演（`bResimulating` 分支） | **新增**：活跃/非活跃接触测试 LOD 与逐轮相位错开；初始/重建/传送/复位强制完整测试；接触体有效性维护；保留重演缓存语义 | `GAP-2` | J3 / P1 |
| A6 | 车轮接触的动态刚体被激活并链接进载具岛；车辆约束不参与并行岛切分，保持确定性求解顺序 | `VehicleConstraint.cpp:338-394`（`BuildIslands`/`BuildIslandSplits`） | **部分**：轮胎约束只作用于底盘粒子（`CirrovaWheelFrictionConstraints.h::GetConstrainedParticles`）；动态地面反力为可选的 `ApplyGroundReaction` 一步延迟显式力（`CirrovaVehicleAsync.cpp:2676-2744`） | **现代化**：两体轮胎约束让动态地面直接参与约束求解与岛链接；显式反力保留为回退/兼容开关；动态地面激活策略见 `MOD-7` | `MOD-3` | J2 / P0 |
| A7 | 休眠门控：无驾驶输入、变速箱不在换挡/离合释放/换挡延迟、发动机怠速、车轮角速度低于阈值；不覆写用户 `SetAllowSleeping` | `WheeledVehicleController.cpp:234-239`；`VehicleEngine.h:83`；`VehicleTransmission.h:73`；`VehicleConstraint.cpp:319-332`；`ReleaseNotes.md:266-267,542-545` | **部分**：`bAllowPhysicsSleep/bNeverSleep` 与输入唤醒已存在（`CirrovaVehicleAsync.cpp` L3610-3630）；未按发动机/变速箱/轮速状态门控；每步对粒子写 `SetSleepThresholdMultiplier(0)` | **增强**：`CanVehicleSleep` 纯函数 + 状态门控；保留 NeverSleep/KeepAwake/显式唤醒；避免每步覆盖用户休眠设置 | `MOD-7` | J2 / P1 |

### B. 悬挂与车轮接触探针

| 编号 | Jolt 基线能力 | 基线证据（JoltPhysics） | Cirrova 现状 | 判定与方案 | 设计落点 | 阶段/优先级 |
|---|---|---|---|---|---|---|
| B1 | 车轮几何与方向自由度：挂点、悬挂方向、转向轴、轮上/前向（可表达外倾/前束）、半径/宽度、最大转向角 | `Wheel.h:29-42`；`VehicleConstraint.cpp:125-159`（`GetWheelLocalBasis`、轮变换） | **部分**：`FCirrovaWheelConfig`/`FCirrovaWheelSlotConfig` 已有挂点、悬挂轴、转向轴、半径/宽度、`AxisType`/`bReverseDirection`；轮上/前向由底盘轴推导（`CirrovaVehicleAsync.cpp::SolveContact` L640-650），无外倾/前束 | **增强**：新增可选 `WheelUpLocal`/`WheelForwardLocal` 与轮基向量求解，默认由既有轴类型/反转推导保持旧行为；接触纵向/侧向与滚动轴使用正交化轮基 | `GAP-3` | J1 / P1 |
| B2 | 弹簧参数化：原始刚度/阻尼、频率+阻尼比、质量归一化刚度/阻尼三种模式 | `Wheel.h:38`；Jolt `SpringSettings`（`Jolt/Physics/Constraints/SpringSettings.h`） | **部分**：`FCirrovaWheelConfig` 只有原始刚度/阻尼、压缩/回弹阻尼、预载、渐进曲线、限位 | **现代化**：新增 `FCirrovaSpringSettings` 模式与换算，原生约束与显式回退共用同一换算结果；`SimulationVersion 1` 保持原始刚度/阻尼语义 | `MOD-2` | J1 / P0 |
| B3 | 悬挂有效质量（按力作用点计算刚体平动+转动惯量）与悬挂轴-接触法线夹角补偿（`1/cos(alpha)` 限幅），使参数不随质量/形状原点漂移 | `VehicleConstraint.cpp:450-530`（`effective_mass`、`cos_angle` clamp 0.1、预载） | **缺失**：显式回退路径以刚度/阻尼直接乘压缩量与速度；原生路径由 Chaos 约束参数承担；无统一有效质量与夹角补偿语义（`CirrovaVehicleAsync.cpp::ResolveSuspensionLoad`、`RefreshSuspensionConstraints`） | **现代化**：在纯模型中完成有效质量与几何补偿，原生约束按求解器迭代数折算、回退路径按同一公式求力；遥测输出有效质量/刚度/阻尼 | `MOD-2` | J1 / P0 |
| B4 | 悬挂预载/自然长度/最大上抬与下压行程 | `Wheel.h:35-38`；`VehicleConstraint.cpp:515-536`（预载与硬限位） | **已有**：`RestLength/MinLength/MaxLength/SuspensionPreload`、渐进曲线、原生约束/回退 bump stop | **保留**：回归 T0/T11/T18/T24/T55；与 `MOD-2` 公式对齐 | — | J0 / P0 |
| B5 | 悬挂/轮胎力作用点：默认接触点，可切换固定车体力点（`mEnableSuspensionForcePoint`） | `Wheel.h:30,41`；`VehicleConstraint.cpp:396-408,450-463`；`ReleaseNotes.md:510-511` | **部分**：`FCirrovaWheelSlotConfig::ForceOffsetCm` 仅配置轮胎合力作用点；支撑力固定施加于轮心（`CirrovaVehicleAsync.cpp` L3207-3224）；无悬挂力点模式 | **增强**：新增悬挂力点模式（轮心/接触点/固定车体点）与验证；原生悬挂约束不支持的力点模式自动使用约束内等效目标或显式回退路径并给出遥测标志（见 `MOD-4` 引擎探针） | `MOD-4` | J1 / P1 |
| B6 | 防倾杆：成对车轮刚度，按悬挂长度差在求解器内作为弹簧自然长度偏移生效 | `VehicleAntiRollBar.h:26-31`；`VehicleConstraint.cpp:289-310,517-521`；`ReleaseNotes.md:44-45` | **部分**：`FCirrovaAntiRollBarConfig` + `CirrovaEngine::AntiRollForce` 计算成对法向力并作为显式支撑力叠加（`CirrovaVehicleAsync.cpp::SolveAntiRollBars`、`ResolveWheelSupport`）；未进入悬挂弹簧目标 | **现代化**：按 `F_arb / k_eff` 折算为弹簧自然长度偏移纳入约束求解（原生约束参数/目标、回退公式一致：有效压缩量 = `Compression + ΔRestLength`，其中 `ΔRestLength_A = +F_arb_A / k_A`）；遥测仍输出 `AntiRollForce`；旧显式力路径作回退 | `MOD-3` | J1 / P0 |
| B7 | 最大上抬硬限位在速度与位置求解中生效，约束部件参与 warm start | `VehicleConstraint.cpp:532-536,567-617,623-641` | **已有**：原生 Chaos 悬挂约束处理硬限位；回退路径有 bump stop 与限位 | **保留**：回归 T11/T18/T24；按 `MOD-2` 有效刚度口径校核回退与原生一致性 | — | J0 / P0 |
| B8 | 碰撞探针策略：射线、球扫、圆柱（带凸包半径比例）；可配置 Up 与最大坡面角（默认 80°） | `VehicleCollisionTester.h:84-145`；`VehicleCollisionTester.cpp:17-374`；`Wheel.h:39-40` | **部分**：`ECirrovaWheelProbeMode` 全局选择 Ray/Sphere/Cylinder；Cylinder 实际为 3 条射线包络（`CirrovaVehicleAsync.cpp` L713-752）；坡面阈值固定 `MaxContactSlopeCos`（`IsGroundContactNormal`） | **现代化**：探针策略抽象 + 真圆柱凸包扫掠（凸包半径可配）+ 逐轮模式覆盖 + 最大坡角配置；射线回退保留；不支持的几何路径记录降级原因 | `MOD-4` | J1 / P1 |
| B9 | 探针查询过滤：对象层、宽相层、`BodyFilter`、忽略车辆自身 | `VehicleCollisionTester.h:30-46,61`；`VehicleCollisionTester.cpp:21-28,127-134` | **部分**：已有全局 `WheelTraceChannel`、`ActorsToIgnore`、碰撞响应与 `DefaultSurfaceFriction`；无逐轮查询过滤描述与自定义 BodyFilter 等价能力（GT 收集 `BlockingObjects` 传入 PT） | **增强**：统一 `FCirrovaContactFilter` 描述（通道/响应/忽略 Actor/自车/自定义逻辑体过滤）并在 GT 编译为阻挡集合与每轮掩码；逐轮覆盖；自动校验忽略 Owner | `MOD-4` | J1 / P1 |
| B10 | 跳过完整探测步的接触属性预测：按上次接触平面与探针几何重投影接触点/法线/悬挂长度 | `VehicleCollisionTester.h:63-75`；`VehicleCollisionTester.cpp:105-123,218-239,331-374` | **缺失**：仅网络重演的静态地面缓存（`Wheel.ResimGround*`，`CirrovaVehicleAsync.cpp` L663-704），非通用接触预测 | **新增**：通用接触预测随探针策略实现，保存接触平面/轮基/子形状；动态地面/移除/超时失效规则；与重演缓存统一或明确分工（`GAP-2`） | `GAP-2` | J3 / P1 |

### C. 轮胎、摩擦与制动

| 编号 | Jolt 基线能力 | 基线证据（JoltPhysics） | Cirrova 现状 | 判定与方案 | 设计落点 | 阶段/优先级 |
|---|---|---|---|---|---|---|
| C1 | 接触点相对速度、滑移率与侧偏角定义（含动态地面速度） | `WheeledVehicleController.cpp:111-128,678-681` | **已有**：`CirrovaVehicleAsync.cpp::SolveContact` 已计算相对速度、地面速度、滑移率、侧偏角；`CirrovaEngineTire` 提供纯模型 | **保留**：统一 SI 边界与符号约定文档化 | — | J0 / P0 |
| C2 | 纵向（滑移率→摩擦系数）与侧向（侧偏角→摩擦系数）分段线性摩擦曲线；端点钳制，曲线零值不产生 NaN | `WheeledVehicleController.h:34-35,45-55`；`WheeledVehicleController.cpp:119-128`；`WheeledVehicleTests.cpp:362-414`（`TestFrictionCurveFallingToZero`） | **部分**：`FTireModel` 有侧向力-角度图与侧向刚度（`CirrovaEngineTire.h`），无纵向滑移率摩擦曲线与归一化 μ 曲线；`LinearCurve` 式裁剪由各模型自行处理 | **增强**：用统一 `FCirrovaCurve1D` 增加可选纵/侧向 μ 曲线（空曲线保持现状）；明确发生顺序与优先级：显式侧向力图 > 侧向 μ 曲线 > 线性侧向刚度；默认 v1 空曲线不改变输出 | `MOD-5` | J2 / P1 |
| C3 | 地面/轮胎摩擦合成策略：默认 `sqrt(μ_ground * μ_tire)`，可由用户回调替换（带轮索引、刚体、子形状） | `VehicleConstraint.h:89-90`；`WheeledVehicleController.cpp:129-133`；`ReleaseNotes.md:409-410` | **部分**：合成规则内联在 `MakeTireModel` / `ComputeLateralFrictionCoefficient`（地面 `sqrt` × 轮胎倍率）；无策略枚举/回调，难以试验统一摩擦模型 | **增强**：`ECirrovaFrictionCombine` 枚举（兼容公式、乘积、最小、最大、平均、自定义）+ 纯函数策略；策略输入只含 POD 与稳定键，不含 UObject/Chaos 指针 | `MOD-5` | J2 / P1 |
| C4 | 每轮最大轮胎冲量回调：输入轮索引、悬挂冲量、组合纵/侧摩擦系数、纵/侧滑移、dt；输出纵/侧最大冲量 | `WheeledVehicleController.h:148-151,191-196`；`ReleaseNotes.md:411-412` | **缺失**：`FTireModel::ConstraintForcesWithMotion` 是唯一摩擦界来源，无逐轮/数据驱动的最大冲量覆盖缝 | **新增**：`ICirrovaTireMaxImpulsePolicy` 纯接口与默认 `FCirrovaDefaultTireMaxImpulsePolicy`（等价现有有效界），约束路径与回退路径共用；GT 校验并冻结为不可变共享策略 | `GAP-4` | J2 / P2 |
| C5 | 逐轮制动/手刹扭矩，制动受摩擦界限制；轮端惯量参与锁止判定；锁止时制动冲量余量施加到地面 | `WheeledVehicleController.cpp:533-652,683-719`；`WheeledVehicleController.h:31`；`ReleaseNotes.md:464-466` | **已有且更强**：`FCirrovaWheelFrictionConstraints.cpp::ApplySingle` 将制动作为轮端速度约束行，锁止由容量竞争涌现；逐轮 ABS/TCS/自动手刹/制动容量已具备 | **保留**：回归 T16/T20/T52/T53；与 `MOD-3` 两体约束协同 | — | J0 / P0 |
| C6 | 车轮角速度/转角推进与显式角阻尼（`mAngularDamping`），转角按 `mod 2π` 更新 | `WheeledVehicleController.h:31-32`；`WheeledVehicleController.cpp:94-142` | **部分**：轮角累积在 `CirrovaVehicleAsync.cpp::FinishVehicle` 完成，轮速由 1D 容器推进；无显式车轮角阻尼参数（容器 `FWheel` 摩擦扭矩与滚动阻力不等价） | **增强**：新增 `WheelAngularDamping`（1/s），在轮端自由度以隐式阻尼推进或等效阻尼行施加；默认 0 保持旧行为；输出与状态记录包含阻尼参数 | `MOD-5` | J2 / P2 |
| C7 | 轮胎力作用点：默认接触点，可配置固定偏移 | `Wheel.h:30,41`；`VehicleConstraint.cpp:396-408` | **已有**：`FCirrovaWheelSlotConfig::ForceOffsetCm` 生成 `ForceApplicationPoint`，写入约束输入与回退施加 | **保留**：与 `MOD-4` 悬挂/轮胎力点统一并回归 T53 | — | J0 / P0 |
| C8 | 轮胎接触约束直接作用于动态地面刚体（两体约束解算冲量），无需显式延迟反力 | `Wheel.h:83-91`；`VehicleConstraint.cpp:396-408`（`r1_plus_u` 与 `r2`）；`TrackedVehicleController.cpp:363-406` | **部分**：轮胎约束仅绑定底盘粒子（`CirrovaWheelFrictionConstraints.h:150-151`）；`ApplyGroundReaction` 默认关闭、一步延迟、带缩放（`CirrovaVehicleAsync.cpp:2676-2744`） | **现代化**：动态地面作为约束第二刚体进入同一速度/位置求解与岛，反力即时且能量一致；静态地面退化为单刚体；显式反力仅作兼容/回退 | `MOD-3` | J2 / P0 |
| C9 | 摩擦椭圆/联合滑移约束：各轴冲量界受另一轴占用约束，累计冲量钳制不随迭代/求解次数放大 | `WheeledVehicleController.cpp:673-735`；`ReleaseNotes.md:464-466` | **已有**：`FCirrovaWheelFrictionConstraints.cpp::EllipseAxisBound/ApplySingle` 已实现 3 次坐标块迭代、累计冲量与侧向 warm start | **现代化**：以文档化 2D 摩擦椭圆投影与累计界契约替代启发式迭代顺序；两侧 warm start 配置；确保跨函数多速度迭代的累计界一致；回归 T14/T15/T50 | `MOD-5` | J2 / P1 |

### D. 动力与传动

| 编号 | Jolt 基线能力 | 基线证据（JoltPhysics） | Cirrova 现状 | 判定与方案 | 设计落点 | 阶段/优先级 |
|---|---|---|---|---|---|---|
| D1 | 发动机：最大扭矩、最小/最大 RPM、归一化扭矩曲线、惯量、角阻尼、RPM 钳制、怠速休眠 | `VehicleEngine.h:34-42,53-91`；`VehicleEngine.cpp:53-68`；`ReleaseNotes.md:79-80` | **部分**：Cirrova 已有扭矩曲线/惯量/怠速扭矩/发动机制动/软限速/超速反拖/自由转速速率（`CirrovaDrivetrainRuntime.h`、`CirrovaEngineDrivetrain.h`）；缺显式发动机角阻尼，发动机怠速状态不参与休眠判定 | **增强**：新增发动机角阻尼（默认 0，隐式衰减），接入 `MOD-7` 休眠门控；保留 Cirrova 领先的怠速/限速/制动能力 | `MOD-6/MOD-7` | J2 / P1 |
| D2 | 自动/手动变速箱：前进/倒挡齿比、换挡时间、离合释放时间、换挡延迟、升/降挡 RPM、离合强度；`Update` 状态机、`IsSwitchingGear`、`GetCurrentRatio`、`AllowSleep` | `VehicleTransmission.h:33-41,51-84`；`VehicleTransmission.cpp:51-139` | **部分**：`FCirrovaDrivetrainConfig` 已有手动/自动、齿比、主减速比、换挡时间、滞后、动态换挡点、效率、自动倒挡；缺独立的离合释放阶段与换挡延迟阶段语义；现有 `ClutchStrength` 是接合量倍率（与 Jolt 扭矩增益不同，保留现有语义）；`bShifting` 仅暴露布尔 | **增强**：扩展状态机为换挡→离合释放→延迟三阶段（新参数默认 0，等价旧行为）；输出阶段与剩余时间；`ClutchEngagement = clamp01((1-pedal) × PhaseRamp × Strength)` 与约束容量 `ClutchMaxTorque × ClutchEngagement` 文档化；保留现有自动换挡点/自动倒挡/效率 | `MOD-6` | J2 / P1 |
| D3 | 手动传动直接设置挡位与离合摩擦，并可读写运行态 | `VehicleTransmission.h:47-51`；`WheeledVehicleController.h:123-139` | **已有**：`FCirrovaDrivetrainRuntime` 提供挡位请求状态机、离合踏板/接合量输入、`RestoreState` 与状态输出；接口形态不同但能力等价 | **保留**：不新增平行直接设置接口；状态迁继续使用 `RestoreState` | — | J0 / P0 |
| D4 | 差速器：每个差速器的左右轮、差速比、左右分配（`LeftRightSplit`）、限滑比（`LimitedSlipRatio`）、发动机扭矩比（`EngineTorqueRatio`）；整车跨差速器限滑比按轮速比值重分配扭矩 | `VehicleDifferential.h:31-36`；`VehicleDifferential.cpp:42-79`；`WheeledVehicleController.cpp:293-365,379-410` | **部分**：`FCirrovaAxleConfig`/`FDifferential` 支持轴组权重、摩擦容量 LSD、中央差速；缺左右预分配、速度比导向的连续限滑映射、跨轴速度比限滑 | **增强**：增加可选左右扭矩预分配与速度比限滑策略（`ECirrovaLsdMode`：摩擦容量保留 / 速度比映射新增），跨轴限滑按平均轮速比；默认保持现有摩擦约束模型与输出 | `MOD-6` | J2 / P1 |
| D5 | 发动机-车轮稠密隐式欧拉耦合求解（N+1 矩阵 + 高斯消元），含离合强度、齿比、惯量与上一帧轮胎力矩估计 | `WheeledVehicleController.cpp:411-607`；`ReleaseNotes.md:571` | **缺失/部分**：`CirrovaContainerSolver1D` 采用序列冲量约束迭代；外力回退路径按 2.5 ms 子步（`CirrovaVehicleAsync.cpp` L33-35、L3156-3183），离合/刚性齿比在高刚度或大 dt 下收敛取决于迭代与子步 | **现代化**：1D 岛级隐式求解（刚性/比例簇精确消元 + 离合/原动机隐式耦合块），摩擦约束仍由 PGS 处理；保留现有 PGS + 子步作为回退/对照；`SimulationVersion 2` 默认启用（阈值可配否则回退） | `MOD-6` | J2 / P1 |
| D6 | 驱动轮离合端平均轮速查询；轮胎打滑或 RPM 下降时阻止自动升挡 | `WheeledVehicleController.cpp:217-232,609-620` | **部分**：`FCirrovaDrivetrainOutput` 输出挡位/换挡/RPM，但无离合端轮速诊断；自动升挡未按轮滑/RPM 趋势门控 | **增强**：新增 `WheelSpeedAtClutchRPM` 诊断输出；自动升挡增加 `can_shift_up` 门控（纯函数判定；`SimulationVersion 2` 默认启用，v1 旧行为） | `MOD-6` | J2 / P2 |

### E. 特殊载具

| 编号 | Jolt 基线能力 | 基线证据（JoltPhysics） | Cirrova 现状 | 判定与方案 | 设计落点 | 阶段/优先级 |
|---|---|---|---|---|---|---|
| E1 | 履带载具：双履带、轮组与主动轮、履带惯量/角阻尼/最大制动扭矩/差速比、履带角速度耦合各轮角速度、左右比惯性加权同步、制动按接地轮半径分摊、转向与原地转向 | `TrackedVehicleController.h/.cpp`；`VehicleTrack.h/.cpp`；`Samples/Tests/Vehicle/TankTest.cpp` | **缺失**：容器仅有旋转轴单元与差速器，无履带单元、履带约束与原动机-履带传动；组件配置无履带拓扑 | **新增**：`FTrack` 单元（驱动口+轮口按半径比耦合、履带惯量、制动摩擦约束、角阻尼）+ `FTrackPair` 转向比约束行（容器新约束种类）+ `FCirrovaTrackedDrivetrainRuntime`/纯模型；配置、输入（左右履带比）、遥测、事件、状态记录；制动由轮组约束自然汇聚而非半径分摊近似 | `GAP-5` | J4 / P0 |
| E2 | 摩托车倾角辅助：目标倾角由接地面反冲量得到并平滑；倾角弹簧/阻尼/PID 积分与衰减；最大倾角；由倾角/速度/轴距限制转向；轴距测量与前叉角 | `MotorcycleController.h:24-40,47-87`；`MotorcycleController.cpp:70-261`；`WheeledVehicleTests.cpp:680-744` | **缺失**：无倾角状态机、倾角辅助冲量与倾角限转向 | **新增**：`FCirrovaLeanAssist` 运行态 + `CirrovaEngine` 纯函数（目标倾角、冲量、积分衰减、限转向）；配置 `FCirrovaLeanAssistConfig`；接入稳定性/转向求解顺序与状态记录；仅配置启用时生效 | `GAP-6` | J5 / P1 |

### F. 状态、序列化与确定性

| 编号 | Jolt 基线能力 | 基线证据（JoltPhysics） | Cirrova 现状 | 判定与方案 | 设计落点 | 阶段/优先级 |
|---|---|---|---|---|---|---|
| F1 | 设置二进制/ObjectStream 序列化与恢复；运行态可重建完整设置（`GetConstraintSettings`/`GetSettings`）；测试覆盖轮式/履带/摩托设置 round-trip | `VehicleConstraint.cpp:29-85,720-733`；`WheeledVehicleTests.cpp:623-680`；`ReleaseNotes.md:50-52` | **部分**：`UCirrovaVehicleComponent` 的 UPROPERTY 支持 UE 资产保存，但无统一设置记录契约（版本/布局哈希/校验/二进制与 JSON 双格式）与运行态重建 | **现代化**：`FCirrovaResolvedVehicleSettings` 版本化记录（二进制 + JSON）；`BuildResolvedSettingsFromRuntime` 重建；布局哈希/字段边界/NaN 检查；`SimulationVersion` 与显式覆盖解析在构建期完成；round-trip 测试 | `MOD-1` | J0 / P0 |
| F2 | 运行态完整保存/恢复：车轮 ω/角/接触体/接触点法线/悬挂长度/约束累计与 warm start、发动机 RPM、变速箱计时器、履带角速度、摩托倾角积分/目标、步计数；恢复后继续仿真一致 | `VehicleConstraint.cpp:665-718`；`VehicleEngine.cpp:118-126`；`VehicleTransmission.cpp:141-157`；`VehicleTrack.cpp:42-48`；`MotorcycleController.cpp:263-277`；`WheeledVehicleTests.cpp:680-744` | **部分**：`FCirrovaNetworkState` 记录部分字段（旋转端口、挡位/离合/TCS/原动机、轮角/转向/ABS、脉冲、事件基准、模块持久态）；缺松弛状态、接触缓存/LOD 计数、约束累计与 warm start、倾角积分等完整状态 | **现代化**：显式全量状态记录表（字段顺序、类型、版本、边界校验、布局哈希），覆盖新增能力；保存/恢复与重演等价测试；与网络协议版本和旧记录兼容策略衔接 | `MOD-8` | J3 / P0 |
| F3 | 确定性：车辆约束不进入并行岛切分；固定求解顺序；可选的跨平台确定性构建与状态哈希验证 | `VehicleConstraint.cpp:391-394`；`Docs/ReleaseNotes.md`；`AGENTS.md`（determinism） | **部分**：`FCirrovaAsyncCallback` 按输入数组顺序逐车执行；但容器/运行态存在 `std::unordered_map` 等仅查找结构、未声明确定性顺序契约，无状态/输出哈希与重演等价自动化 | **增强**：显式确定性顺序契约（按稳定 ID/数组顺序，禁止遍历无序容器参与求解）、状态/输出哈希、重演等价测试；不承诺 Chaos 下跨平台位级一致 | `MOD-8` | J3 / P1 |
| F4 | 物理体生命周期安全：车辆不在物理系统时禁用；移除接触物安全；物理状态重建重绑；不把外部非法状态写入求解器 | `ReleaseNotes.md:140-141,50-52`；`VehicleConstraint.cpp:166,221-229` | **已有**：`CirrovaVehicleComponent.cpp::OnCreatePhysicsState/OnDestroyPhysicsState/TryInitializePhysics`、`ResetVehicleState/TeleportVehicle`、Cluster Union 物理根与重绑；T62/T64/T70 覆盖 | **保留**：回归并扩展覆盖 LOD/预测、两体约束、稳定性约束容器的生命周期 | — | J0 / P0 |

### G. 扩展性与架构接口

| 编号 | Jolt 基线能力 | 基线证据（JoltPhysics） | Cirrova 现状 | 判定与方案 | 设计落点 | 阶段/优先级 |
|---|---|---|---|---|---|---|
| G1 | 可插拔控制器与车轮类型多态（`VehicleControllerSettings::ConstructController`、虚 `ConstructWheel`） | `VehicleController.h:24-37,60-62`；`WheeledVehicleController.h:166`；`TrackedVehicleController.h:140`；`MotorcycleController.h:13-14` | **不纳入**：Cirrova 以端口图单元、模块注册表与运行时配置表达载具结构，不引入平行类层次 | **不纳入**：履带/摩托能力由 `GAP-5/GAP-6` 的单元/运行态与既有模块系统承接；不复制 Jolt 类层次 | — | — |
| G2 | 每步阶段回调：`PreStepCallback`（碰撞前）、`PostCollideCallback`（探针后）、`PostStepCallback`（休眠前），可挂接扩展逻辑 | `VehicleConstraint.h:98-111`；`VehicleConstraint.cpp:169-171,285-287,315-317`；`ReleaseNotes.md:510-511` | **部分**：内部相位固定，模块执行器仅有 `PreSolve/PostSolve` 接口（`CirrovaModule.h`，运行时当前只调用 `PreSolve`）；无载具级阶段扩展接口 | **增强**：新增纯接口阶段钩子 `ICirrovaVehicleStepHook`（GT 注册，PT 按注册顺序调用；覆盖 PreContact/PostContact/PostSolve；`Commands` 仅在接触前/后两阶段可提交本步力/扭矩，PostSolve 只读），模块 `PreSolve` 调用位置不变 | `MOD-9` | J1 / P2 |
| G4 | 物理系统接口边界：查询经 `VehicleCollisionTester` 过滤接口，约束只通过 `Body`/`PhysicsSystem` 公共入口访问 | `VehicleCollisionTester.h`；`VehicleConstraint.h` 依赖 `Body`/`PhysicsSystem` | **缺失**：Cirrova 直接包含并调用 Chaos 私有头与内部类型（`CirrovaVehicleAsync.cpp` L9-27；README Limitations 明确记录引擎私有耦合风险） | **新增**：抽取 `FCirrovaPhysicsAdapter` 边界（粒子读写、接触查询、约束容器注册、悬挂目标、求解器时间/重演状态、重力/唤醒），隔离私有头包含面；热路径保持内联或直接调用，不引入每轮虚分发 | `MOD-9` | J6 / P1 |
| G5 | 设置对象与运行态对象分离：`*Settings` 可序列化，`Wheel`/`VehicleEngine`/`VehicleTransmission` 运行态由设置构造，运行态可重建设置 | `Wheel.h:29-42,45-144`；`VehicleEngine.h:20-40` vs `43-91`；`VehicleTransmission.h:22-42` vs `45-85` | **部分**：`FCirrovaWheelRuntime` 混合配置与运行态字段（`Private/CirrovaVehicleRuntime.h:75-316`），构建时整块复制；计划/模块有设置与运行态分离，但车辆子系统未统一 | **现代化**：统一三层模型：不可变 `Settings`（GT 构建、PT 共享只读）、运行态 `State`（PT 可变 POD）、输出快照 `Output`；删除重复的配置副本，状态记录只覆盖 State | `MOD-1` | J0 / P0 |
| G6 | 分段线性曲线基础设施（`LinearCurve`：排序、端点钳制、空/单点规则、序列化；供扭矩曲线、摩擦曲线、悬挂等共用） | `Jolt/Core/LinearCurve.h`；`WheeledVehicleController.h:34-35`；`VehicleEngine.h:37`；`WheeledVehicleController.cpp:121-127`；`WheeledVehicleTests.cpp:362-414` | **部分**：`CirrovaEngineDrivetrain.cpp`、`CirrovaEngineSteering.cpp`、`CirrovaEngineTire.cpp` 及运行态悬挂渐进曲线各自处理 `std::vector<std::pair<float,float>>`/点数组与采样，校验与边界规则重复且不统一 | **现代化**：抽象 `FCirrovaCurve1D`（严格升序点、有限值、端点钳制、单点常值、空曲线策略由调用方声明、二分查找、序列化/哈希/相等比较）；全部曲线类替换或桥接；`LinearCurve` 零值钳制回归纳入 CORE | `MOD-2` | J0 / P1 |

### H. 性能、验证与工具

| 编号 | Jolt 基线能力 | 基线证据（JoltPhysics） | Cirrova 现状 | 判定与方案 | 设计落点 | 阶段/优先级 |
|---|---|---|---|---|---|---|
| H1 | 多载具压力/性能场景：225 车 × 4 轮，碰撞测试降频（active 2 / inactive 0）验证吞吐；确定性哈希 | `Samples/Tests/Vehicle/VehicleStressTest.cpp:92-113`；`UnitTests/Physics/WheeledVehicleTests.cpp`；`AGENTS.md` | **缺失**：现有 78 场景均为单/少量载具功能断言，无批量压力基准与状态哈希对照 | **新增**：多载具压力基准场景（默认 64 车、可配 225；LOD 间隔 1 对照 2/0），输出步耗时、完整探测/预测次数、活跃约束数、状态哈希；阈值报告不作为硬失败（性能机器相关） | `J3-5`（验证场景）+ `H4` 诊断 | J3 / P1 |
| H2 | 车辆模块单元测试专项：基础轮式、LSD、摩擦曲线零值、悬挂形状原点独立性、防倾杆刚度、移除接触体、轮式/履带/摩托设置恢复、摩托状态恢复 | `UnitTests/Physics/WheeledVehicleTests.cpp:164-744`（9 个测试用例） | **部分**：已有 78 场景覆盖既有基线能力；缺 Jolt 对应专项及本计划新增能力断言 | **增强**：`03` 增补 T83+ 场景与 CORE 项；覆盖全部新增/现代化条目及移除接触体/LOD 边界 | — | J1-J6 / P0 |
| H3 | 调试绘制：轮变换/悬挂线、RPM 表、摩托目标倾角、约束可视化 | `VehicleConstraint.cpp:652-663`；`WheeledVehicleController.cpp:743-823`；`MotorcycleController.cpp:279-293` | **部分**：`CirrovaVehicleComponent.cpp::DrawWheelDebug/GetWheelDebugText`、诊断 HUD 已存在；缺 RPM 表、目标倾角/辅助冲量、悬挂行程的调试绘制 | **增强**：在现有 `bDrawDebug` 下补充引擎/变速/倾角/稳定性指示（仅开发构建）；不参与物理与确定性 | `GAP-6/MOD-4` | J6 / P2 |
| H4 | 运行诊断（阶段耗时、活跃约束、重演计数） | Jolt 无对应累计诊断结构；可对照 `PerformanceTest`/profiler | **已有**：`CirrovaDiagnostics.h/.cpp` 提供注册载具数、活跃轮胎约束数、物理步耗时、重演帧计数、网络序列化拒绝计数 | **保留**：补充 LOD 完整探测/预测计数、两体约束比例、隐式求解/回退次数、稳定性约束活跃数；不改变既有诊断 API | — | J6 / P2 |

## 3. Cirrova 超出 Jolt 基线的保留能力

以下能力为 Cirrova 现有或路线特有优势，Jolt 基线不提供或路线不同；后续实现不得回归。

| 能力组 | Cirrova 证据 | 处置 |
|---|---|---|
| 多域端口图、类型化端口、编译计划、稳定 ID、热拓扑重建与载荷迁移 | `CirrovaContainerGraph.h`、`CirrovaContainerCompiler.h`、`CirrovaVehicleComponent.cpp::TryRebuildTopology`、T28/T29/T57/T63 | 保留为唯一拓扑真相与扩展主线 |
| 模块系统：类型注册、执行模式/能力位、参数 schema、严格 JSON、命令缓冲预算、外部模块、动画状态 | `CirrovaModuleRegistry.h`、`CirrovaModuleGraphDocument.h`、`CirrovaCommandBuffer.h`、T27-T36/T61 | 保留；履带/摩托不替换模块系统 |
| 输入管线与控制图：生产者/回放/随机、命名通道、闸门、平滑、量化、录制回放、时间膨胀 | `CirrovaVehicleInput.h`、`CirrovaControlGraph.h`、T40/T41/T79 | 保留；新增输入通道向后兼容 |
| 网络物理预测与重演：`UNetworkPhysicsComponent` 桥、自描述状态记录、静态地面重演射线缓存 | `CirrovaNetworkPhysics.h`、`CirrovaVehicleAsync.cpp`、T67-T69/T79-T81 | 保留；状态记录扩展受版本与布局哈希约束 |
| 差速/轴组扩展：摩擦 LSD、中央差速、任意轴组与权重、零惯量 PTO、传动效率补偿 | `FDifferential/FAxle`、`FCirrovaAxleConfig`、`FCirrovaDrivetrainRuntime.cpp`、T47/T49 | 保留为默认模型；Jolt 风格限滑映射作为可选模式 |
| 原动机增强：怠速蠕行、软限速、超速反拖、自由转速速率、发动机制动曲线、动态换挡点、自动倒挡、电机连续扭矩曲线 | `CirrovaEngineDrivetrain.h`、`CirrovaDrivetrainRuntime.h`、T43-T48/T57 | 保留；不做降级替换 |
| 轮胎增强：载荷敏感、静/动摩擦区分、纵/侧松弛长度、滚动阻力、侧向滑移力图、侧偏角限幅、SlipModifier、车轮最大转速、惯量覆盖 | `CirrovaEngineTire.h`、`CirrovaVehicleAsync.cpp`、T4/T14/T21/T50/T53 | 保留为默认模型；新增 μ 曲线默认空 |
| 驾驶辅助与气动：逐轮 ABS/TCS、自动手刹、扭矩矢量、静态保持、气动阻力/下压力/轴倍率/角阻尼 | `CirrovaVehicleAsync.cpp`、`CirrovaEngineAero.h`、T16/T19/T20/T52/T60 | 保留；新增稳定性约束与辅助不覆盖旧实现 |
| 内置模块与效应器：翼面/推进器/气球/雨伞/烟花/螺旋桨 | `CirrovaModules/Private/*Module.cpp`、T25/T27/T30/T31/T34/T58/T59 | 保留 |
| 事件、遥测、视觉绑定、碰撞抑制、动画/声音/点火/Widget/Socket/性能测量 | `CirrovaVehicleComponent.h`、`CirrovaVehicleTelemetry.h`、T42/T54/T56/T66/T71-T77 | 保留；新增输出字段只追加 |
| 物理根与生命周期：Cluster Union 根、部件快照追踪、外部代理注入、原生悬挂/轮胎回退路径、重演缓存 | `CirrovaVehicleComponent.cpp`、`CirrovaClusterUnionPartTracker.h`、T62/T64/T65/T70/T82 | 保留；适配层与两体约束不得改变既有根解析语义 |
| 探测/回退现有能力：Ray/Sphere/Cylinder 全局模式、时间膨胀前瞻、动态地面速度、触底事件/容差、压缩速度钳制 | `CirrovaVehicleAsync.cpp`、T11/T54/T55/T64 | 保留；现代化实现以等价公式与回归保护 |

## 4. 核对结论

1. **差距分布**：46 项 Jolt 车辆能力中，Cirrova 已有 10 项、部分 25 项、缺失 10 项、架构不纳入 1 项；另有 §3 十二组能力超出 Jolt 基线。
2. **主要缺口**：履带载具、摩托倾角辅助、接触测试 LOD/预测、逐载具重力覆盖、轮胎最大冲量扩展点、真圆柱扫掠、悬挂力点/有效质量、跨轴速度比限滑、完整状态记录与设置序列化。
3. **主要现代化项**：设置/状态/输出分层、统一曲线与弹簧参数化、求解器内俯仰/侧倾与防倾杆、两体轮胎约束、隐式动力耦合、有效质量与几何补偿、探针策略化、状态记录与确定性契约、阶段钩子、物理后端边界。
4. **路线一致性**：所有方案保持端口图唯一真相、求解器内约束优先、原生悬挂约束为主/显式力回退、模块/控制图边界不变；未引入 Jolt 的类层次、RTTI 序列化或新的物理引擎。
5. **兼容性**：46 项中所有行为变化均以 `SimulationVersion` 或新字段/新配置控制；既有 78 个场景与 `CORE` 在版本 1 下必须保持不变。测试与验收映射见 `03-Roadmap-Test-Plan.md`。

## 5. 实施闭合结论（2026-12-28）

46 项矩阵条目全部有结论：45 项实现/保留闭合（G1 明确不纳入）。验证证据列中的测试编号对应 `03-Roadmap-Test-Plan.md` §4 与 `04-Cross-Check-and-Verification-Log.md` §8。

| 编号 | 落地结论 | 验证证据 |
|---|---|---|
| A1 | 保留：单刚体 + 接触探针 + Chaos 约束内求解 | 全量 T0+、T83-T113、`CORE` |
| A3 | 已实现 `GAP-1`：逐载具重力覆盖与有效世界 Up，版本 2 启用坡面/转向/模块联动 | T86、`CORE` world up、T103/T112 |
| A4 | 已实现 `MOD-3`：俯仰/侧倾稳定性约束容器，版本 2 且 `MaxPitchRollAngle>0` 启用，版本 1 旧后处理 | T87、T103 |
| A5 | 已实现 `GAP-2`：接触 LOD、逐轮相位、强制完整探测、有效性维护与计数 | T83/T84、T110（64/225 车） |
| A6 | 已实现 `MOD-3`：动态地面两体轮胎约束与岛链接，显式反力保留为回退 | T95、T3/T4/T13/T52/T53/T64 回归 |
| A7 | 已实现 `MOD-7`：休眠门控纯函数与状态门控、KeepAwake/NeverSleep 保留 | T99、`CORE` 门控表、T62/T70 |
| B1 | 已实现 `GAP-3`：可选轮上/前向轮基与自定义转向轴 | T102、T14/T51/T53 |
| B2 | 已实现 `MOD-2`：三模式弹簧设置与预载长度，版本 1 Raw 不变 | T88、T111、`CORE` 弹簧公式、T0/T8/T11/T18/T24/T55 |
| B3 | 已实现 `MOD-2`：按粒子质量/逆惯量/力臂逐物理步计算有效质量与几何补偿 | T88/T89、`CORE` 公式，旧场景回归 |
| B4 | 保留：预载/自然长度/行程与渐进曲线 | T0/T11/T18/T24/T55 |
| B5 | 已实现 `MOD-4`：`WheelCenter/ContactPoint/FixedBodyPoint` 力点、校验、回退标志 | T90 |
| B6 | 已实现 `MOD-3`：防倾杆进入悬挂目标/长度（回退同公式），遥测保留 `AntiRollForce` | T91、T11/T55/T63 |
| B7 | 保留：原生悬挂硬限位与回退 bump stop | T11/T18/T24 |
| B8 | 已实现 `MOD-4`：真凸包圆柱探针（边数/凸半径比例）、逐轮覆盖、最大坡角、双球降级标志/计数；版本 1 保留 3 射线 | T100、T4/T13/T53/T64 |
| B9 | 已实现 `MOD-4`：`FCirrovaContactFilter` 通道/响应/忽略 Owner/逐轮覆盖 | T101、T54/T56/T66 |
| B10 | 已实现 `GAP-2`：通用接触预测、动态地面/移除失效与重演缓存分工 | T85、T81 |
| C1 | 保留：接触点相对速度、滑移率与侧偏角（含动态地面速度） | T0+、`CORE` |
| C2 | 已实现 `MOD-5`：`FCirrovaCurve1D` 与纵/侧向 μ 曲线，默认空曲线不变 | T92、`CORE` 曲线边界、T3/T14/T15/T21/T50 |
| C3 | 已实现 `MOD-5`：摩擦合成策略枚举与自定义策略接口 | T93、`CORE` 策略、旧场景回归 |
| C4 | 已实现 `GAP-4`：`ICirrovaTireMaxImpulsePolicy` 与默认策略、清洗/拒绝计数 | T94、`CORE` 默认等价与非有限回退 |
| C5 | 保留且更强：制动作为轮端速度约束行，锁止由容量竞争涌现 | T16/T20/T52/T53 |
| C6 | 已实现 `MOD-5`：车轮角速度隐式阻尼，默认 0 不变 | T113、`CORE` 衰减公式 |
| C7 | 保留：轮胎力作用点配置 | T53、T90 |
| C8 | 已实现 `MOD-3`：两体轮胎约束作用于动态地面，默认关闭双计反力 | T95、T103 |
| C9 | 已实现 `MOD-5`：2D 摩擦椭圆/累计界契约化，warm-start 可配 | T92/T93、`CORE` 累计界、T14/T15/T50 |
| D1 | 已实现 `MOD-6`：发动机/电机角阻尼（默认 0） | T113、`CORE` |
| D2 | 已实现 `MOD-6`：变速箱三阶段状态机与计时 | T97、T45/T46/T47/T49/T57/T78 |
| D3 | 保留：直接挡位/离合请求语义 | T45-T49、T78 |
| D4 | 已实现 `MOD-6`：左右预分配与速度比限滑、动态 LSD 权重 | T98、`CORE` 速度比公式、T7/T17/T47 |
| D5 | 已实现 `MOD-6`：1D 岛隐式求解与阈值回退 | T96、`CORE` 解析解/奇异/回退、T3/T8/T12/T22/T45/T48 |
| D6 | 已实现 `MOD-6`：离合端轮速查询与升挡门控 | T97、`CORE` 状态机、T45-T57 |
| E1 | 已实现 `GAP-5`：`FTrack`/`FTrackPair`/共享 DOF 组/履带传动运行时/配置输入输出记录；D4 简化边界已声明 | T104-T106、`CORE` 比例/组/履带模型 |
| E2 | 已实现 `GAP-6`：倾角辅助纯模型、角力矩与线性冲量补偿、限转向、状态记录 | T107-T109、`CORE` 公式/边界、T19/T51/T86 |
| F1 | 已实现 `MOD-1`：版本化解析设置、二进制/JSON、校验聚合、运行态重建；schema 7 | T111、`CORE` round-trip/未知版本/边界、T0-T82 回归 |
| F2 | 已实现 `MOD-8`：完整持久状态记录（轮胎约束 warm-start/组状态、稳定性、1D 求解器行、接触 LOD、传动/履带/倾角）与恢复顺序 | T103、T68/T67/T69/T79-T81、T106/T109 |
| F3 | 已实现 `MOD-8`：确定性顺序契约、状态哈希与重演等价 | T103/T110、`CORE` 顺序/哈希、T68/T79/T81 |
| F4 | 保留：物理体生命周期安全与集群根重绑 | T62/T64/T70/T82、T83-T113 回归 |
| G1 | 明确不纳入：不复制 Jolt 控制器/车轮类层次 | —（架构决策，见 §0 与 §1） |
| G2 | 已实现 `MOD-9`：阶段钩子四阶段、独立命令缓冲、轴扭矩命令与清理 | T112、T25/T27-T36/T61 回归 |
| G4 | 已实现 `MOD-9`：`FCirrovaPhysicsAdapter` 私有头边界；仅 adapter 与两个约束容器包含 Chaos 私有头 | §8.1 边界检查（0 越界包含）、全量测试回归 |
| G5 | 已实现 `MOD-1`：Settings/State/Output 三层模型与不可变解析设置 | T111、`CORE` 设置记录、旧场景回归 |
| G6 | 已实现 `MOD-2`：`FCirrovaCurve1D` 统一曲线基础设施并迁移既有曲线 | `CORE` 曲线边界、T11/T22/T50/T51/T60 回归 |
| H1 | 已实现：多载具压力/LOD 基准（16 默认，支持 64/225 与全量压力开关），记录耗时/计数/哈希/内存 | T110（16/64/225 车指标见 `04` §8.1） |
| H2 | 已实现：31 个新增自动化场景 + `CORE` 自检扩展 + 旧 78 场景回归 | 全量 110 项 + `CORE` 5312 项通过 |
| H3 | 已实现：开发构建调试绘制（RPM/倾角/悬挂/稳定性/履带/降级），Shipping 关闭且不参与物理 | 代码构建（Editor Dev / Game Shipping）、T77、M-1 未目视验证（见 `04` §8.3） |
| H4 | 已实现：诊断统计扩展（LOD/预测/两体/组/隐式/降级/倾角/策略/持久状态）且仅追加字段 | T77、T110、`CORE` 诊断场景 |

闭合统计：46 项中 45 项实现/保留闭合，1 项（G1）明确不纳入；保留项（A1/B4/B7/C1/C5/C7/D3/F4）均由旧场景回归闭合。未验证项仅限 `04` §8.3 所列 M-1..M-5 手工/目标硬件项与凸包降级分支故障注入。
