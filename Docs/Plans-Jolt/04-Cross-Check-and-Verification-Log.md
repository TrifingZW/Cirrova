# 多轮交叉核对记录（设计阶段）

日期：2026-12-27
范围：`Docs/Plans-Jolt/00-03` 与 `README.md` 的内部一致性、矩阵/设计/任务/测试追溯、Jolt 基线证据抽查，以及需求方确认的 D1-D7 决策回写。
结论：**共完成 4 轮核对与修订；46 项能力矩阵、9 项现代化、6 项补缺、J0-J6 任务和 31 个新增场景（T83-T113）均闭环。未修改 Cirrova/CirrovaEngine/CirrovaContainer/CirrovaModules 任何源码，未执行编译或运行测试。**

## 1. 核对方法

| 轮次 | 关注点 | 手段 | 覆盖 |
|---|---|---|---|
| R1 | 结构、计数、追溯 | 脚本统计矩阵行/状态/判定/域小计；抽取设计编号、任务编号、测试编号人工交叉对照；核查文档间引用 | `00`-`03` 全部章节与表格 |
| R2 | 语义与决策一致性 | 对照需求方确认的 D1-D7 与各文档默认值、版本 1/2 行为、回退开关、字段名/类型名；审查 `01 §10` 与 `03 §5.2`、`02` 各节 | `00`-`03` 所有默认值、风险、决策段落 |
| R3 | 技术细节、歧义与措辞 | 逐节阅读 `01/02/03` 公式、阶段顺序、端口/字段定义、状态记录清单、测试断言；搜索草稿残留、占位符、未决“或”和不确定语气 | `01/02/03` 设计正文与测试表 |
| R4 | 基线证据与最终静态检查 | 抽查 JoltPhysics 文件存在性与引用行号；重新运行计数/残留关键字扫描；确认只新增文档未改源码 | `00` 证据列、全部文档、工作区状态 |

## 2. R1 结构、计数与追溯

### 2.1 核对结果

- 矩阵脚本统计：46 行；状态 `已有 10 / 部分 25 / 缺失 10 / 不纳入 1`；判定 `保留 9 / 增强 15 / 新增 8 / 现代化 13 / 不纳入 1`；与 §1 表及各域小计一致。
- 设计落点：所有 `MOD-1..MOD-9`、`GAP-1..GAP-6` 均有对应设计章节与 J0-J6 任务；所有新增测试 T83-T113 共 31 个连续编号，无旧编号冲突（保留 T26/T32 空缺）。
- 测试出口对应：J0→T111；J1→T86-T91、T100-T102、T112；J2→T92-T99、T113；J3→T83-T85、T103、T110；J4→T104-T106；J5→T107-T109；合计 31。
- 保留项（9 个判定为保留 + 12 组超出基线保留能力）全部有回归/护栏落点或列为现状保护。

### 2.2 发现与修订

| # | 发现 | 修订 |
|---|---|---|
| R1-1 | 矩阵 H1 设计落点写作 `MOD-8/MOD-4`，不是可直接执行的设计/任务编号 | 改为 `J3-5`（压力基准场景）+ `H4`（诊断扩展） |
| R1-2 | 矩阵编号存在 A2、G3 空缺，易被误读为遗漏 | §0.5 增加编号空缺说明（合并/去重保留稳定编号） |
| R1-3 | J6 出口条件写“78+31+T113? 见 §4”，与 T113 已含在 31 个内矛盾；J6-4 写“44 项闭合”与 46 行不符 | 统一为“旧 78 + 新增 31 + CORE”；J6-4 改为 46 项全部有结论（45 项实现/保留闭合，G1 不纳入） |
| R1-4 | 文件地图/J4 任务存在 `FFTrackPair` 拼写 | 统一为 `FTrackPair` |
| R1-5 | README 未列核对文档，状态描述滞后 | 新增 `04-Cross-Check-and-Verification-Log.md` 并在 README 引用 |

## 3. R2 语义与决策一致性

### 3.1 D1-D7 决策确认回写

- `README.md` 原“待确认：D1-D7 可在实现前覆盖”改为“D1-D7 已由需求方于 2026-12-27 确认”。
- `03 §5.2` 标题由“默认决策建议（可在实现前覆盖）”改为“已确认默认决策（2026-12-27 确认）”，表头改为“已确认决策”，结语由“若你倾向调整”改为“作为实现基线，如需调整须同步修订 00-03”。
- `03` 风险表“CDO 默认版本切换前需确认”改为“CDO 默认版本 1 已由 D1 确认，新载具推荐版本 2”。

### 3.2 发现与修订

| # | 发现 | 修订 |
|---|---|---|
| R2-1 | D1 所述版本 2 默认启用项遗漏“弹簧几何补偿”，而 `01 §10` 已将其设为版本 2 默认开启 | D1 补充“弹簧几何夹角补偿（`bUseGeometryCompensation=true`）”；同时明确“圆柱模式使用真凸包探针（不改变默认探针模式）”，避免被误解为默认切探针模式 |
| R2-2 | D2 提到“可配多边形边数”，`01 §4.2`/`§10`/`03 J1-4` 无对应字段 | 新增 `CylinderConvexSides = 12`（[6,32]）并同步到 `01 §4.2/§10`、`03 J1-4/D2` |
| R2-3 | D6 对允许直接包含 Chaos 私有头的文件描述在 `01 §9.2` 与 `03 J6-1` 不一致，且 `01` 一处仍称 `CirrovaWheelFrictionConstraints` 依赖通过适配层 | 统一为仅 `Private/CirrovaPhysicsAdapter.*`、`Private/CirrovaWheelFrictionConstraints.*`、`Private/CirrovaVehicleStabilityConstraints.*` 允许直接包含私有 Chaos 头；其余插件源与头文件经适配层/不透明类型访问；风险表同步 |
| R2-4 | 弹簧设置类型名 `FSpringSettings` 可能与 UE 全局类型冲突，且命名未带 Cirrova 前缀 | 全局改名 `FCirrovaSpringSettings`（`00 B2`、`01 §2.2/§2.3/§10`、`03 J0-4/文件地图/CORE`） |
| R2-5 | 轮胎最大冲量策略在 `00 C4` 写作 `FCirrovaTireMaxImpulsePolicy`，在 `02 GAP-4` 定义为 `ICirrovaTireMaxImpulsePolicy`；输出结构含静态界但调用顺序未定义静态/动态混合前后 | 统一接口 `ICirrovaTireMaxImpulsePolicy` + 默认 `FCirrovaDefaultTireMaxImpulsePolicy`；输出改为最终有效纵/侧两项力限，调用固定在静/动摩擦混合之后；同步 `03 J2-8` 与 T94/CORE |
| R2-6 | 离合强度语义混淆：`00 D2` 暗示引入 Jolt 扭矩增益，`01 §6.2` 残留不确定表述（“ClutchEngagement 已乘 Strength？”） | 明确 Cirrova 现有 `ClutchStrength` 是接合量倍率：`ClutchEngagement = clamp01((1-pedal) × PhaseRamp × Strength)`，约束容量 `ClutchMaxTorque × ClutchEngagement`；不改 Jolt 式扭矩增益语义，新增阶段只通过 `PhaseRamp` 生效 |
| R2-7 | 阶段钩子命令语义未定（PostSolve 是否可提交下一物理步命令），且错误声称模块 `PostSolve` 当前被调用 | 固定：`Commands` 仅在 `OnPreContact`/`OnPostContact` 非空、在本步显式力阶段按“模块命令→钩子注册序”施加；`OnPostSolve` 在 1D 步进后/输出定稿前只读（`Commands=nullptr`）；`OnVehicleReset` 签名补全；注明 `FCirrovaModuleExecutor::PostSolve` 当前未被运行时调用，保持现状。同步 `00 G2`、`01 §9.1`、`03 T112` |
| R2-8 | 技能测试表“默认 U 弹/静态界”为录入笔误 | 改为“默认 μ/静态界” |

## 4. R3 技术细节、歧义与措辞

| # | 发现 | 修订 |
|---|---|---|
| R3-1 | `01 §2.3` 含草稿推演句“cos_alpha 补偿仅在显式力回退启用？不对：……”，不符合成品文档 | 重写为确定规则：版本 1 Raw/`bUseGeometryCompensation=false`/PreloadLengthM=0；版本 2 开启补偿；旧字段镜像 Raw |
| R3-2 | `01 §4.2` 使用占位类型 `FInfrastructureGroundKey` 且字段列表残句“face/subshape key” | 定义完整 POD：`FCirrovaContactResult { bHit, ContactPosition, ContactNormal, SuspensionLength, GroundFriction, GroundStaticFriction, GroundObjectKey, GroundSubShapeKey }` |
| R3-3 | `01 §4.2` 探针 Up 留有“可选 OverrideUpLocal 若未来需要倾斜世界”的悬置项 | 取消该可选字段：版本 1 用 `ChassisUp`，版本 2 用 `GAP-1` 有效世界 Up，无额外逐轮 Up 覆盖 |
| R3-4 | `01 §4.1` 力点配置“或放槽位/建议放在轮槽位”不确定 | 固定放在 `FCirrovaWheelSlotConfig`，字段 `SuspensionForcePointMode`、`SuspensionForcePointLocalCm` |
| R3-5 | `01 §6.5` active-set 初始分类写成“先假设…或按…分类”，无法实现 | 固定初始规则：上步 `bStickPrev` + `|v_rel|≤1e-5` + `|λ_prev|<T·dt` 进 KKT；滑移行以截断 λ 作外扭矩；解后越界移出并重解；最多 `ActiveSetIterations=4`；未收敛回退 PGS |
| R3-6 | active-set 所需的 `bStickPrev`/1D 约束累计未进入状态记录，重演会不一致 | `01 §8.1` 新增“1D 约束行”状态行（`Accumulated`/`bStickPrev`/稳定键与顺序）；`03 J3-3` 文件列表与 T103 断言同步 |
| R3-7 | 轮胎约束容器记录栏只列部分字段且写“或标记首步重算” | 明确所有 `Accumulated*(Long/Lat/TireAngular/Brake)`、`WarmStartLateralImpulse`、`LocalOmega`、`WheelInverseMass`、三个 `Max*Impulse` 与组状态均须记录，恢复后无需重算 |
| R3-8 | `02 GAP-2` 中 `PredictionMaxAgeSteps` 描述“强制完整探测或清空接触”二义，且 T85 未覆盖 | 固定：超龄在下一次求解前强制完整探测并清空年龄（地面键失效另行清空）；T85 增加超龄断言 |
| R3-9 | `02 GAP-4` 调用顺序与静摩擦混合/遥测字段关系二义 | 固定：模型 + `EffectiveFrictionLimit` 混合后调用策略；策略仅覆盖最终有效力限；静态遥测字段保持模型值；`bTirePolicyApplied` 标志；两路径 + T94 一致 |
| R3-10 | `02 GAP-5` 含草稿自问“或在构建时创建仅用于扭矩计算？设计选择：…”；含省略号 `FGroupSlot { ..., ... }`、`bAllowPivot` 可选开关、`1.001 余量可选`、`FTrack` 端口号/方向含糊 | 全部定案：履带模式不创建 FEngine/FMotor/FClutch/FGearbox 容器节点；`FTrackPair` 系数 `[-1,1]` 清洗、双系数 <0.05 回退 `1,1` 并计数，负比合法无 `bAllowPivot`；`FTrack` 端口固定（Drive=0 容量 1、Wheel=1+i Output、Brake=1+N Input）；`FGroupSlot` 字段完整列出；组惯量注明 kg·m²×10⁴；`1.001` 数值余量固定；默认原地转向开关命名 `bEnablePivotTurnSteer=false`；T104 增加显式/默认对照 |
| R3-11 | `02 GAP-5` 组轮速读取“或由 GroupOmega 写回”顺序含糊 | 固定：约束路径由 `GroupOmega × ratio` 写回，回退路径由 1D 比例耦合给出，统一以最终端口载荷刷新轮状态 |
| R3-12 | `02 GAP-6` 存在模型文件“或 `CirrovaEngineStability.h`”、`λ_susp`/`λ_lat` 两种换算二选一、`Δω` 或逆惯量二选一、轴距来源二选一、弹力阻尼两处“或” | 固定文件 `CirrovaEngineMotorcycle.h/.cpp`；`λ_susp = NormalLoadN × dt`；`λ_lat` 取上步 `LateralImpulse ×0.01`（不除窗口）；`Δω` 由 adapter `AddAngularImpulse` 前后读出；轴距按挂点 `MountLocation.X` 投影差（不使用轮基）；`J_ang = τ·dt`；积分先 `+= d·dt` 再按需 `exp(-decay·dt)`；`LeanSpringIntegrationCoefficient` 单位 `N·m/(rad·s)`、`LeanSteeringLimitSafety` 范围 `(0,1]` |
| R3-13 | `03` J2-2 主文件“新增 `CirrovaEngineFriction`（或并入 Tire）”、文件地图 Steering“倾角限转向辅助（若放引擎层）”、Aero 行声称迁移曲线，均不确定/不实 | 固定使用 `CirrovaEngineFriction.h/.cpp`；倾角限转向固定放在 `CirrovaEngineMotorcycle`；Aero 无曲线，改为“无变更”并从 J0-3 文件列移除；悬挂渐进曲线加入 J0-3 源文件 |
| R3-14 | `01 §6.2` 发动机角阻尼“（或等价摩擦扭矩行）”、`§6.2` 枚举“（或等价枚举）”、`§6.4` `LimitedSlipRatio` “1.4 或 1e30”含糊 | 固定：发动机/车轮阻尼用隐式 `ω/(1+c·dt)`，隐式求解时并入对角质量项 `M += I·c·dt`，不建额外摩擦行；枚举名固定；`LimitedSlipRatio=1.4f`、`>=1e30` 为开式 |
| R3-15 | `01 §2.1` 空曲线语义“EmptyValue 或 0 由曲线配置声明”，以及 `FTireModel` 曲线参数“或预计算引用”含糊 | 固定 `Evaluate(float X, float EmptyValue=0.0f)` 由调用方传空值；`FTireModel` 接受 Settings 内预校验曲线的 `const FCirrovaCurve1D*`（空指针 = 未配置），PT 不复制/分配 |
| R3-16 | `01 §7` 休眠纯函数归属“CirrovaEngine 或 Private 纯结构”不确定 | 固定定义于 `CirrovaEngineDrivetrain.h/.cpp`（输入 POD，无 UE 依赖） |
| R3-17 | `01 §9.1` 钩子注册“Add/Remove 或构建配置数组”二选一，注册机制未定 | 固定由 `UCirrovaVehicleComponent::AddStepHook/RemoveStepHook` 维护列表，构建/发布时冻结到 Settings 不可变数组；`OnVehicleReset` 签名补全 |
| R3-18 | `00 G6` 将 `CirrovaEngineAero.cpp` 列为曲线处理来源，但气动模型无分段曲线（`03` 已移除迁移项，两处不一致） | `00 G6` 移除 Aero，改为“运行态悬挂渐进曲线”等真实来源；`03` 文件地图 Aero 保持“无变更” |
| R3-19 | `02 GAP-2` 逐轮间隔覆盖未定类型、`GAP-5` 履带侧向字段与数组顺序二义、`GAP-6` 冲量提交表述含糊、`01 §6.3` RPM 趋势“或导数估计”含糊 | 固定：`ProbeIntervalOverride=-1` 继承/`>=0` 覆盖；`ECirrovaTrackSide` 字段必须与数组索引（0 左/1 右）一致；适配层 `AddAngularImpulse/AddImpulse` 无原生接口时由适配层同一步换算；`bRPMIncreasing` 为连续两步离散差分 |

## 5. R4 基线证据与最终静态检查

### 5.1 基线证据抽查

- 本地 Jolt `Jolt/Physics/Constraints/SpringSettings.h` 存在，B2 引用有效。
- 修正证据行：
  - `00 B2`：`Wheel.h:38,41` → `Wheel.h:38`（41 是 `mEnableSuspensionForcePoint`，弹簧参数在 38）。
  - `00 C5`：`Wheel.h:31` → `WheeledVehicleController.h:31`（轮惯量位于 `WheelSettingsWV::mInertia`）。
- 抽查 ReleaseNotes 引用（44-45、50-52、79-80、140-141、266-267、343-347、406-412、464-466、510-511、542-545、571-572）、Vehicle 模块实现区间（`VehicleConstraint.cpp` 87-113/161-336/410-433/435-552/605-650/665-733；`WheeledVehicleController.cpp` 94-142/217-239/266-656/658-739；`MotorcycleController.cpp` 70-261）与 `WheeledVehicleTests.cpp` 测试用例位置，与基线源码一致。
- 测试名称对应表（`03 §4.4`）所列 9 个 Jolt 用例名称与 `UnitTests/Physics/WheeledVehicleTests.cpp` 一致。

### 5.2 最终机械检查（本轮执行）

- `awk` 统计矩阵：`rows=46 status=10/25/10/1 decision=9/15/8/13/1`（与 §1 表、`03 §6.1` 一致）。
- `03` 场景表 `^| T[0-9]` 计数 = 31（T83-T113）。
- 设计章节标题检查：`01` 含 MOD-1..MOD-9 九节；`02` 含 GAP-1..GAP-6 六节；均有对应任务/测试引用。
- 残留检索：`FSpringSettings`、`FFT`、`不对`、中文/全角问号占位、`U 弹`、`若放`、`建议放在`、`face/subshape`、`FInfrastructure`、`T113?`、`44 项`、`待确认`、`可在实现前覆盖`、`设计推荐`、`Original Raw` 等均无残留（代码中的三元 `?` 为正常语法）。
- 文档间链接：`README.md` 指向的 00-04 文件均存在。
- 工作区状态：Cirrova 插件仓库内 `git status --short` 仅显示 `?? Docs/Plans-Jolt/`，未修改任何插件源码或既有文档；主工程既有未提交的 `Content/CirrovaExample/Blueprints/BP_CirrovaCar.uasset` 修改不属于本次操作，未被触碰。

### 5.3 仍然保留的“探针依赖”而非文档未决

以下不是设计二义性，而是实现前必须验证的引擎能力探针，已在 `03 §2` 定义任务、回退与记录要求：
- `J1-0`：凸包形状扫掠可用性、`FPBDSuspensionSettings` 自然长度/参数可写性、自定义约束容器两体/组求解接口、求解器重力读取/粒子重力因子、粒子冲量与相位、动态地面唤醒 API。
- `J4-0`：`VelocityRatio` 行与轮端 DOF 组在 Chaos `ApplyVelocityConstraints` 内的多轮更新/回读验证。

## 6. 决策记录（已确认）

| 决策 | 确认结果 | 落点 |
|---|---|---|
| D1 | CDO 默认版本 1；新载具推荐版本 2；版本 2 默认启用项含俯仰/侧倾约束、防倾杆约束内、两体轮胎约束、隐式岛求解、休眠门控、升挡门控、圆柱模式真凸包探针（不改默认模式）、世界 Up 坡面判定、弹簧几何补偿；不改默认轮胎摩擦合成与角阻尼 | `03 §5.2`、`01 §10`、`02 GAP-1/2` |
| D2 | 12 边凸包（`CylinderConvexSides` 可配、凸半径比例可配）+ 射线回退；不支持凸包时胶囊/加密射线降级并标标志；版本 1 保持 3 射线 | `03 §5.2`、`01 §4.2/§10`、`02 GAP-2` |
| D3 | 版本 2 默认两体轮胎约束并关闭 `ApplyGroundReaction`；保留回退开关 | `03 §5.2`、`01 §3.3/§10` |
| D4 | `FTrack` + `FTrackPair` + `VelocityRatio` + `FCirrovaTrackedDrivetrainRuntime` 扭矩注入；履带模式不创建容器发动机/离合器/齿轮箱；共享纯传动/发动机函数 | `03 §5.2`、`02 GAP-5` |
| D5 | 摩托倾角辅助为车辆级辅助运行态 + `CirrovaEngine` 纯模型；含安全钳制与 `SmoothingTimeConstant` | `03 §5.2`、`02 GAP-6` |
| D6 | 新代码从 J1 经 `FCirrovaPhysicsAdapter` 调用；J6 迁移既有私有头调用；仅三类文件允许直接包含私有 Chaos 头 | `03 §5.2/§2 J6-1`、`01 §9.2` |
| D7 | 状态记录按 schema 版本递增，旧版本整体拒绝；更新布局哈希/夹具；协议升级随实现写入 README/Limitations | `03 §5.2`、`01 §8`、`03 J3-3` |

## 7. 最终验证状态

- **已完成**：文档多轮交叉核对、计数/追溯脚本检查、Jolt 证据抽查与修正、D1-D7 回写、残留关键字扫描、文件存在性检查。
- **未执行（按方案阶段范围）**：C++ 编译、自动化场景运行、性能基准与 PIE 手工验证；这些在 J0 起的实现阶段执行，并在此文件追加实现与验证记录。

## 8. 实施与验证结果（2026-12-28）

### 8.1 构建与自动化

- **Editor Development 构建（最终代码）**：`Build.bat CirrovaExampleEditor Win64 Development -Project=D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject -WaitMutex -NoHotReloadFromIDE` → `Result: Succeeded`。
- **Game Development 构建（最终代码）**：`Build.bat CirrovaExample Win64 Development -Project=... -WaitMutex -NoHotReloadFromIDE` → `Result: Succeeded`（`CirrovaExample.exe` 链接成功）。
- **Game Shipping 构建（最终代码）**：`Build.bat CirrovaExample Win64 Shipping -Project=... -WaitMutex -NoHotReloadFromIDE` → `Result: Succeeded`（`CirrovaExample-Win64-Shipping.exe` 链接成功；H3 调试绘制在 Shipping 下关闭）。
- **全量自动化（最终代码）**：`MSYS_NO_PATHCONV=1 UnrealEditor-Cmd.exe ...CirrovaExample.uproject /Engine/Maps/Templates/OpenWorld -game -nullrhi -nosplash -unattended -NoSound -ExecCmds="t.MaxFPS 60" -CirrovaTest=ALL -CirrovaTestExit=1 -CirrovaTestOut=Saved/CirrovaTests/round4_all` → `EXIT=0`，`all_passed=true`，共 **110 项**（既有 78 个场景 + 新增 `T83-T113` 31 个场景 + `CORE`）；`CORE` 自检 **5312 项通过**（含新增的网络命名通道/履带比 prepared-control 映射与重演隔离断言）。
- **T63 稳定性**：最新全量运行通过（`removed_events=1, carried_angle=4.9447026, final_speed=0.6042175`）；夹具采用状态驱动轮询，不依赖绝对帧号。
- **私有头包含边界检查**：
  - 命令：`grep -rn '^#include "Chaos/\|#include <Chaos/\|#include "Runtime/Experimental/Chaos' Source | grep -v -E "CirrovaPhysicsAdapter\.(h|cpp)|CirrovaWheelFrictionConstraints\.(h|cpp)|CirrovaVehicleStabilityConstraints\.(h|cpp)"`
  - 结果：无匹配；全部 **39 条** Chaos 私有头包含仅分布在允许的 `Private/CirrovaPhysicsAdapter.h/.cpp`、`Private/CirrovaWheelFrictionConstraints.h/.cpp`、`Private/CirrovaVehicleStabilityConstraints.h/.cpp`。
- **T110 压力/性能指标（最终代码，`-CirrovaTest=T110`，固定 60 Hz，`sim_time_s=1.2167`）**：
  - 64 车（`-CirrovaStressVehicles=64`）：`all_passed=true`；`average_step_ms=0.939777`，`peak_step_ms=2.775498`，`active_wheel_constraints=256`，`total_full_probes=13888`，`total_predictions=4544`（LOD 间隔 1 对照 `interval1_full_probes=9216` / `interval2_full_probes=4672` / `interval2_predictions=4544`），`grounded_vehicles=64`，`finite_vehicles=64`，`state_hash=307973421`，`memory_used_mb=1800.18`。
  - 225 车（`-CirrovaStressVehicles=225`）：`all_passed=true`；`average_step_ms=2.741865`，`peak_step_ms=5.148497`，`active_wheel_constraints=900`，`total_full_probes=48896`，`total_predictions=15904`，`grounded_vehicles=225`，`finite_vehicles=225`，`state_hash=3097310874`，`memory_used_mb=1841.67`。
- **说明**：T15 制动力比容差为 **35%**（`CirrovaTestScenarioBraking.cpp` 使用 `Expected * 0.35f`，覆盖后轴偏置下非线性载荷转移与滑移影响）；T68/T106/T109 的跨时刻快照对比仅比较旧稳定记录（轮胎/稳定性/1D 行的步内求解冲量由 T103 确定性重演对比覆盖）；T103 重演结果：位置误差 0.0079 cm、速度误差 0.00067 m/s、RPM 误差 0.15、轮 ω 误差 0.0023 rad/s、重演前后稳定记录最大差 0.0159、新记录最大差 1.601（容差 1.0 + 2% 相对）；稳态恢复后新记录持久字段差 0，未出现物理线程应用失败或序列化拒绝。
- **网络命名通道映射验证**：`CORE` 新增断言覆盖带 `LeftTrackRatio`/`RightTrackRatio` 及通用通道/状态的控制快照经 prepared control 得到相同履带比与排序通道；无通道快照覆盖当帧 GT 通道（不沿用本地履带比）；非有限/越界值与未知通道哈希按中性/忽略规则清洗。全量测试通过。

### 8.2 已实现范围

- **J0**：`SimulationVersion`（1/2）、`FCirrovaSpringSettings` 三模式、`FCirrovaCurve1D`、三层解析设置与二进制/JSON 记录（**schema 7**）、校验聚合、组件导出/解码 API；弹簧几何补偿与预载长度接入原生/回退悬挂。
- **J1**：逐载具重力覆盖与有效世界 Up（版本 2 接触坡面/转向侧向上限/模块上下文）；轮基朝向与自定义转向轴；逐轮探针模式/最大坡角与过滤配置；`SimulationVersion=2` 圆柱探针经 `FCirrovaPhysicsAdapter::ConvexHullCylinderSweep` 按 `CylinderConvexSides`/`CylinderConvexRadiusFraction`（四圈顶点倒角凸包、线程局部缓存）执行真凸包扫掠，异常/退化时明确降级为双球并输出 `bCylinderProbeApproximate`/`CylinderProbeFallbackCount`，版本 1 保持 3 射线；悬挂力点模式 `WheelCenter/ContactPoint/FixedBodyPoint` 与 `SuspensionForcePointLocalCm` 的配置、校验、解析、运行时作用点与 `bNativeSuspensionDisabledByForcePoint` 回退标志（FixedBodyPoint 禁用原生悬挂改显式力，ContactPoint 保持原生悬挂目标为轮心，仅改变支撑力作用点）；弹簧有效质量按物理粒子质量/逆惯量与力臂逐物理步计算（`bSpringMassFromParticle`），原生/回退共用刚度阻尼；稳定性约束容器 `FCirrovaVehicleStabilityConstraints` 接入调度器与物理回调（版本 2 且 `MaxPitchRollAngle>0` 启用、版本 1 回退旧后处理）；阶段钩子 `ICirrovaVehicleStepHook`（Public 头；Pre/PostContact/PostSolve/Reset、独立力缓冲与轴端口命令缓冲、`AddShaftTorque` 按稳定键映射到 1D 轴端口、越界/非有限值清洗、预算 64、PostSolve/Reset 只读、拓扑重建冻结）。
- **J2**：轮胎 μ 曲线与摩擦合成策略/自定义策略；轮胎最大冲量策略与拒绝计数；两体动态地面轮胎约束（结果回读、跳过显式反力双计）；车轮/原动机角阻尼；休眠门控（`EvaluateVehicleSleepGate`）；变速箱阶段/升挡门控/离合端轮速；轴 `LeftRightSplit` 与 `SpeedRatioMap` 动态限滑权重；`FSimulator` 隐式 1D 岛求解开关（版本 2 启用，失败回退 PGS）及 `FCirrovaModuleAssembly` 传播。
- **J3**：接触探测 LOD（活跃/非活跃间隔、逐轮覆盖、强制完整探测、预测年龄、预测 Ray/Sphere/Cylinder、计数）；接触缓存与动态地面失效；完整状态记录扩展：`Wheel.<StableId>.TireState.A`（`Cirrova.TireConstraintState`，11 字段：OwnerId/GroupKey/SlotOrdinal、warm-start、上步累计纵/侧冲量、上步冲量界、共享组 ω/惯量/标志）、`Runtime.Stability`（`Cirrova.StabilityState`）、`Runtime.SolverRows.<i>`（`Cirrova.SolverRows`，每记录 4 行、行键无损拆分编码）；解析校验（类型/版本/字段数/有限值/范围/键连续性/空槽规则）通过后提交 pending，并在轮胎槽绑定与稳定性设置后、1D 求解前恢复；布局哈希加入新记录类型；拓扑重建/复位清理 pending；计数 `PersistentStateRestoredCount/RejectedCount` 输出。
- **J4**：履带配置/输入/校验/拓扑（`FTrack`+`FTrackPair`+`FWheel`，无轮式动力链节点）；共享轮端 DOF 组轮胎约束与组制动；履带传动运行时（怠速下限转速耦合、扭矩注入/最大轮速门控、角阻尼、左右比）；履带输出/遥测/状态记录；修复静止锁死时发动机无载升速问题。D4 设计简化（传动状态位于运行时而非容器节点、无 PTO 锚点/驾驶舱输入节点、命名通道输入）已写入 README/Limitations。
- **J5**：倾角辅助配置/纯模型（目标倾角、平滑、积分与衰减、辅助角力矩、倾角限转向）；运行时目标/积分/力矩施加（每物理步一次）、线性冲量补偿（`LeanAssistLinearImpulseNs`、`bLeanAssistLinearCompensated`，经 adapter 施加冲量）与逐轮限幅（含旧兼容模式）；输出/遥测/状态记录。
- **J6**：`FCirrovaPhysicsAdapter` 边界（粒子/位姿/速度/惯量/力与冲量/求解器信息/重力/重演/接触查询含凸包圆柱/原生悬挂/约束容器注册/生命周期；线程局部句柄缓存无每步堆分配），运行态与测试仅经 adapter 访问 Chaos；H3 调试绘制（RPM/倾角/悬挂/稳定性/履带/降级指示，统一 `#if !UE_BUILD_SHIPPING`，不影响物理）、H4 诊断计数（LOD、两体、组、隐式、降级、倾角、策略、持久状态恢复/拒绝）；测试 T88/T89/T90/T100/T103/T112 升级为真实行为断言（粒子有效质量与解析刚度、几何补偿压缩差、力点三模式与非法配置拒绝、真凸包/版本隔离/坡角门控、状态记录覆盖与确定性重演、阶段钩子顺序/上下文/命令效果/复位与卸载清理）。
- **收尾修复与审查**：网络控制快照 `Channels`/`States` 通过 `CirrovaBuildPreparedNetworkChannels`/`CirrovaApplyPreparedNetworkControl` 映射到物理线程有效输入（含履带左右比推导、内置输入名称回退、有限性/范围清洗、按名称排序；无通道快照清空当帧通道），CORE 增补映射/重演隔离断言；拓扑重建在注销旧状态前增加注册预检 `CanRegisterVehicle`，避免可预见失败丢失旧运行态。另完成全部源码的编码规范与正确性审查（边界防御、状态原子性、生命周期、性能与注释规范清理）。
- **二次全量审查修复**：修正轮胎/摩擦模型极值浮点溢出与轮端/履带半径清洗、轮端冲量与 warm-start 失败保护、速度比限滑端口物理角速度、空间悬挂单元参数清洗、单调/换挡状态机边界与倒挡齿比索引、设置二进制/JSON 规范化哈希与字段校验、网络记录/桥幂等性、组件逐轮辅助开关与显式履带比注入、轴/轮稳定标识冲突校验、LOD 相位取模、复位暂态清理、网络预控制通道上限/去重/类型清洗，以及测试夹具空指针/越界/错误求值与报告一致性；模块持久状态加载返回值现纳入失败判定。
- **补充全量审查修复**：`FSimulator::Step` 校验步长并传播 1D 求解失败；修正引擎摩擦自定义策略分支边界与公开注释契约；设置向量转换 float 范围校验与传动 RPM/换挡阈值溢出保护、悬挂缩放有限检查、轮胎两体冲量原子校验、调度器预检 `IsValid`、网络输入 `BuildData` 协议复位；车辆模块持久状态加载提前到运行态提交前、网络时间戳/挡位序列溢出保护、复位暂态清理补齐、休眠换挡门控使用待处理脉冲、逐轮 TCS 回退修正；测试修正 T57/T74/T75/T76/T78/T84/T18 夹具与断言、CSV 字段转义与命令行解析一致性。
- **历史兼容双轨清理**：按快速迭代策略移除 `SimulationVersion` 字段与全部版本分支（组件/设置记录/运行时/测试夹具/设置 JSON 与二进制头）；设置记录 schema 7 → **8**，二进制头移除 SimulationVersion u16，内容哈希改为仅覆盖规范化载荷。现代默认永久生效：两体轮胎约束、休眠门控、1D 隐式求解、自动升挡门控、弹簧几何补偿均为 `bool=true`；圆柱探针仅保留真凸包+构造失败双球降级；稳定性约束只要 `MaxPitchRollAngle > 0` 启用；删除旧显式地面反力路径（`bApplyWheelForceToGroundBody`/`ApplyGroundReaction`）与无用 `GroundForceScale`；转向统一为 `ECirrovaSteeringGeometryType SteeringType`（默认 Ackermann），删除 `UseLegacyBool`/`bEnableAckermannSteering`；摩擦策略 `LegacySqrt` 重命名为 `TireTimesGroundRoot`。测试同步改为现代行为/显式开关对照，移除版本与旧路径对照。
- **验证代码**：`CirrovaContainerSelfTests` 现有 11 组自检扩展持久状态往返/拒绝/键匹配用例；新增 `CirrovaTestScenarioJolt.cpp`、`CirrovaTestScenarioJoltExtended.cpp`、`CirrovaTestScenarioJoltSupport.h`；测试夹具扩展新配置字段默认保旧。

### 8.3 未验证项（显式保留，不计作通过）

- **M-1 视觉化调试绘制**：开发构建代码已实现并在自动化测试中验证诊断字符串/绘制数据不参与物理，但需在 PIE/独立运行中目视确认（无头代理环境无法目视）。
- **M-2 版本 2 操控手感与调参体验**：需在 CirrovaExample 编辑器 PIE 中由人工评估。
- **M-3 双端网络物理预测（含 LOD>1 重演缓存/预测分工）**：自动化仅单进程确定性重演，双端延迟/丢包需按原手工 PIE 清单验证。
- **M-4 目标硬件性能与内存（Shipping/Development + profiler）**：T110 的 64/225 车指标已归档，但非目标硬件/非 profiler 验收。
- **M-5 表现层既有手工清单**：音频/MetaSound、骨骼动画 AnimNode、Widget/UMG 交互与复制行为未在无头环境验证。
- **凸包降级分支故障注入**：双球降级分支与标志/计数已实现，UE 5.9 正常 API 下凸包可用，自动化覆盖正常凸包路径与约束禁用等行为场景，未做凸包构造失败注入测试。
- **T99 休眠夹具验证边界**：`CirrovaTestHarness` 每帧调用 `KeepAwake()` 唤醒物理体以稳定静态力测量，T99 实际验证休眠门控配置保持、`bAllowPhysicsSleep` 不被覆盖与唤醒响应，不断言 Chaos 物理体真实进入 Sleeping 状态；真实休眠行为需在无夹具唤醒的 PIE/运行时另行验证。
- **轮胎约束槽容量耗尽回退缺失**：共享轮胎摩擦约束容器按需增长/复用槽位（无固定运行容量上限），持久状态捕获上限 1024 槽仅影响快照；若因未来容量约束或约束申请失败出现 `TireConstraintIndex == INDEX_NONE`，约束耦合模式当前没有逐轮显式力回退路径。
- **网络状态记录数量上限**：单载具状态记录上限为 64 条；轮数或模块数极大导致超出时，尾部记录按固定构建顺序确定性省略（不保证所有模块/持久约束记录都被传输）。
- **拓扑重建注册失败回滚限制**：重建已在注销旧运行态前调用 `CanRegisterVehicle` 只读预检，可预见失败保留旧运行态/模块/元数据；预检通过后若注册仍意外失败（理论不可达，如外部调度器状态变化），仍走安全拆除物理状态并等待重建，无法恢复旧运行态。

### 8.4 明确的设计保留与非目标

- **D4 履带简化**：履带模式不创建容器发动机/离合器/齿轮箱节点、无 PTO 锚点与驾驶舱输入节点，倒挡/左右比走命名通道；这是已确认的 D4 拓扑方案，已在 README/Limitations 声明。
- **阶段钩子异常**：UE 默认关闭 C++ 异常，钩子不捕获 C++ 异常，文档要求回调不得抛出；非目标为增加异常捕获层。
- **G1 可插拔控制器/车轮类层次**：按矩阵结论明确不纳入，不复制 Jolt 类层次。
