# 现代化改进设计

日期：2026-12-27
范围：对 Cirrova 当前已有或部分具备的能力进行现代化重构，参照 JoltPhysics 车辆模块已验证的参数化、数值方法与数据契约，同时保持 Cirrova 的端口图、求解器内约束与 Chaos 接入路线。
配套：`00-Jolt-Baseline-Capability-Matrix.md`、`02-Gap-Fill-Design.md`、`03-Roadmap-Test-Plan.md`。

## 0. 范围、总则与对照表

### 0.1 改进项与矩阵映射

| 设计项 | 内容 | 矩阵行 | 优先级 |
|---|---|---|---|
| `MOD-1` | 设置/状态/输出三层分离、构建期解析与版本化设置记录 | A1、F1、G5 | P0 |
| `MOD-2` | 统一分段线性曲线、弹簧参数化、有效质量与几何补偿 | B2、B3、G6 | P0 |
| `MOD-3` | 求解器内俯仰/侧倾约束、防倾杆并入悬挂约束、两体轮胎约束与动态地面 | A4、A6、B6、C8 | P0 |
| `MOD-4` | 悬挂力点模式、接触探针策略化与真圆柱扫掠、查询过滤、接触体维护（供 A5） | B5、B8、B9（接触维护供 A5、H3） | P1 |
| `MOD-5` | 轮胎纵/侧向 μ 曲线、摩擦合成策略、摩擦椭圆与 warm start 契约、轮端角阻尼 | C2、C3、C6、C9 | P1 |
| `MOD-6` | 发动机/车轮角阻尼、变速箱阶段、升挡门控、限滑策略增强、1D 岛隐式求解 | D1、D2、D4、D5、D6 | P1 |
| `MOD-7` | 休眠门控与休眠状态管理 | A7 | P1 |
| `MOD-8` | 全量状态记录、确定性顺序契约与重演等价验证 | F2、F3 | P0/P1 |
| `MOD-9` | 载具阶段钩子与 `FCirrovaPhysicsAdapter` 后端边界 | G2、G4 | P2/P1 |

新增能力（`GAP-1` 至 `GAP-6`）见 `02-Gap-Fill-Design.md`。

### 0.2 总则

1. **三层数据模型**：GT 构建并冻结不可变 `Settings`，PT 只修改 `State`，输出写入 `Output` 快照供 GT 读取。运行态不再持有可从设置推导出的配置副本（`MOD-1`）。
2. **构建期决议**：作者态 `SimulationVersion`、显式字段与继承规则只在 GT 构建期解析；PT 不按版本或继承状态分支。版本 1 为既有资产默认，逐项保持现状输出；版本 2 启用下表的现代默认值。新增能力默认关闭或由新配置触发。
3. **求解器内优先**：能够由约束行表达的动力学（轮胎摩擦、制动、俯仰/侧倾限制、防倾杆、动态地面）进入 Chaos 求解器；显式力只作为引擎能力缺失时的回退并输出遥测标志。
4. **单一公式来源**：力/力矩/曲线/状态机/冲量计算集中在 `CirrovaEngine` 纯模型（无 UE 类型，SI 单位），PT 适配层只负责单位换算与求解器提交。所有纯函数对非有限输入有确定输出并与 CORE 自检一致。
5. **热路径约束**：PT 每步不进行堆分配、不调用 UObject/蓝图、不遍历无序容器决定求解顺序；不可变设置在构建后以共享只读方式挂到运行态。
6. **引擎探针先行**：凡依赖 Chaos 尚未确认 API 的项（自定义约束容器注册与岛管理、悬挂约束自然长度/刚度调整、凸包形状扫掠、求解器重力读取、动态刚体作为第二约束刚体、粒子休眠阈值设置），在 J1-0 用最小探针编译验证；探针失败时按各节回退定义实施，不阻塞其余项。

---

## 1. MOD-1 设置、状态、输出三层与版本化设置记录

对应矩阵：G5、F1（A1 保持接入方式不变）。

### 1.1 数据分层

| 层 | 内容 | 生命周期/线程 | 典型类型 |
|---|---|---|---|
| Settings（不可变） | 载具级解析后配置、逐轮/悬挂/轮胎/转向/制动参数、动力配置、接触/探针配置、辅助配置、履带/摩托配置、钩子与策略引用、`SimulationVersion`、布局哈希 | GT 构建；`TSharedPtr<const FCirrovaResolvedVehicleSettings>` 共享给 PT 与调度器，PT 只读 | 新增 `Private/CirrovaVehicleSettings.h`（POD，不依赖 UObject） |
| State（PT 可变） | 轮端 Ω/角/转向/ABS/TCS/松弛/接触缓存/LOD 计数、传动状态机、发动机/电机状态、辅助状态、倾角状态、模块计划运行态 | 仅 PT 回调期间读写；可序列化（`MOD-8`） | 现有 `FCirrovaVehicleRuntime` 精简后 + 分域状态结构 |
| Output（快照） | 逐轮遥测、动力遥测、事件基准、模块输出、诊断计数 | PT 写入，GT 消费；保持现有 `FCirrovaVehicleOutput`/`FCirrovaWheelOutput`/`FCirrovaVehicleTelemetry` 字段追加 | `Private/CirrovaVehicleRuntime.h`、`Public/CirrovaVehicleTelemetry.h` |

改造要点：

1. **配置字段迁移**：`FCirrovaVehicleRuntime` 与 `FCirrovaWheelRuntime` 当前同时保存配置（如 `SuspensionStiffness`、`Radius`、`SteeringMaxAngleRad`）与运行态（如 `Compression`、`Omega`、`SteeringAngleRad`）；迁移后前者只存在 Settings，后者只保留 State。过渡期以访问器维持旧调用点，J0 完成后删除重复字段；`FCirrovaWheelRuntime` 中的 `ConfigIndex`/`StableId` 保留用于输出映射与诊断。
2. **设置构造**：GT `BuildRuntime` 先按 `SimulationVersion` 与显式字段生成 `FCirrovaResolvedVehicleSettings`，再据此构建端口图拓扑、模块计划与运行态。模块图/控制图计划仍由 `FCirrovaModuleAssembly` 发布；设置不可变对象与计划一同在物理步边界切换。
3. **PT 所有权**：`FCirrovaVehicleAsyncInput` 持有 `TSharedPtr<const FCirrovaResolvedVehicleSettings>`；运行态持有同一指针。保证 PT 使用本步输入对应的设置，拓扑重建/设置变更不会出现新旧混用（与既有模块修订号切换协议一致）。
4. **输出追加规则**：新增字段只追加到输出/遥测结构；旧字段名、单位与语义不变。新增内部状态不通过 `FCirrovaWheelRuntime` 暴露给 GT。

### 1.2 构建期校验与 `SimulationVersion` 解析

1. **版本字段**：`UCirrovaVehicleComponent` 增加 `int32 SimulationVersion = 1`（BlueprintReadOnly 可配置，建议枚举 `ECirrovaSimulationVersion { V1 = 1, V2 = 2 }`）。版本 1 = 既有行为；版本 2 = 本计划定义的现代默认值（§10 汇总）。运行时没有版本分支。
2. **解析顺序**：默认值 → 版本默认值 → 组件显式字段（含三态继承 `ECirrovaInheritBool`）→ 逐轮槽位覆盖 → 派生参数（如最大转速折算、有效刚度/阻尼、阻挡对象集合）。解析结果写入 `FCirrovaResolvedVehicleSettings`，并记录每个字段来源（可选调试表）。
3. **校验聚合**：现有 `ValidateConfiguration/ValidateExtendedConfiguration` 扩展为 `FCirrovaSettingsValidator`，收集全部错误（字段路径 + StableId + 原因）而非首错；构建失败保持当前“保留旧计划/不注册”的原子语义。校验类别：
   - 非有限、越界、非法枚举/组合（如履带配置引用不存在轮、`SimulationVersion` 未知）；
   - 索引/稳定 ID 重复、轴组引用冲突、悬挂行程不满足 `MinLength <= RestLength <= MaxLength`；
   - 曲线严格升序、有限、单调性按类型要求；探针凸半径比例 `[0,1]`；有效性比例 `(0,1]` 等。
4. **清洗与拒绝边界**：构建期非法输入直接拒绝并返回可读错误（不进入 PT）；PT 每步外部输入（网络、模块、地面材质）沿用现有清洗规则，保证有限值，不因运行时外部数据破坏状态。

### 1.3 设置记录、round-trip 与布局哈希

1. **设置记录**：提供独立于 UPROPERTY 的版本化记录读写：
   - `FCirrovaSettingsRecordHeader { uint32 Magic; uint16 SchemaVersion; uint16 SimulationVersion; uint32 PayloadBytes; uint64 LayoutHash; uint64 ContentHash; }`；
   - 载荷按固定小节（车辆级、逐轮、动力、接触、辅助、扩展）顺序写入字段 ID + 固定宽度数据；读取时逐字段检查长度、类型、范围与有限值；未知字段在 `SchemaVersion` 允许范围内跳过，未知版本整包拒绝；
   - 同时提供二进制（紧凑）与 JSON（调试/工具）两种编码；纯模型校验，不依赖 UE 反射或 Jolt ObjectStream。
2. **运行态重建设置**：`FCirrovaResolvedVehicleSettings BuildSettingsFromRuntime(const FCirrovaVehicleRuntime&)` 从 State 与 Settings 中不可变部分重建解析后设置（例如从当前设置与状态生成同哈希记录）；用途为快照、诊断、重建预览。对同一设置执行 `Encode→Decode→Resolved` 必须得到相同 `ContentHash`；逐轮/模块/轴顺序由稳定 ID 排序，保证记录内容与容器顺序无关。
3. **布局哈希**：`LayoutHash` 由字段集合与语义（字段 ID、顺序、版本、特性开关）计算，用于网络/快照兼容校验；新增记录或版本切换时更新。既有多段网络状态记录（`CirrovaNetworkPhysics.h`）的协议版本与哈希语义保持不变，新字段按 `MOD-8` 扩展。
4. **重建一致性**：`GetResolvedSettings` 不修改运行态；设置变更仅通过 GT 重新构建/发布路径。

### 1.4 兼容与文件落点

- 新文件：`Source/Cirrova/Private/CirrovaVehicleSettings.h`（Settings/State/Output 类型与校验器）、`CirrovaVehicleSettings.cpp`（解析/记录/哈希）、`Public/CirrovaVehicleConfig.h` 增加 `ECirrovaSimulationVersion` 与新增配置。
- 修改：`CirrovaVehicleComponent.h/.cpp`（配置字段、构建解析、发布）、`CirrovaVehicleRuntime.h`（分层）、`CirrovaVehicleAsync.*`（只读 Settings）、`CirrovaSchedulerSubsystem.*`（设置随输入/计划传递）。
- 兼容：版本 1 解析结果与原运行态逐字段数值等价；UPROPERTY 名与默认值不变；旧存档缺少 `SimulationVersion` 时按 1 处理。

---

## 2. MOD-2 曲线与弹簧基础设施

对应矩阵：G6、B2、B3。

### 2.1 `FCirrovaCurve1D`

1. **类型定义**（`CirrovaEngine` 纯模型，无 UE 依赖）：
   - 点结构 `{ float X; float Y; }`；校验要求：有限、X 严格递增；空曲线合法（调用方声明空语义）；单点合法（常值）。
   - 采样 `Evaluate(float X, float EmptyValue = 0.0f)`：空曲线或非有限 X 返回 `EmptyValue`（由调用方显式传入，不隐式依赖曲线配置）；范围外钳制端点的 Y（Jolt `LinearCurve::GetValue` 语义，并修复浮点误差导致端点外溢，如 Jolt `TestFrictionCurveFallingToZero`）；范围内分段线性；结果做有限性保护。
   - 可选输出钳制 `MinY/MaxY` 由调用方配置（例如摩擦系数钳制 `[0, 2]`），曲线模型不硬编码业务范围。
   - `Validate(std::string*)`、序列化（二进制记录/JSON）、`ContentHash`、比较。
2. **替换范围**：
   - 发动机扭矩曲线（`FCirrovaEngineCurvePoint` → 内部使用 `FCirrovaCurve1D`，保留现有 SpeedRatio 0→1 语义）；
   - 发动机制动曲线（RPM→N·m）；
   - 侧向滑移力图（deg→N）；
   - 新增纵向/侧向 μ 曲线（`MOD-5`）；转向车速曲线（km/h→倍率，保留 `[0,2]` 钳制）；
   - 悬挂渐进刚度曲线（压缩→刚度倍率）。
3. **边界测试（CORE）**：空、单点、端点外钳制、重复/降序拒绝、非有限 X/Y 拒绝、曲线零点不产生 NaN、浮点相邻点边界、序列化往返一致。对现有所有曲线场景（T11、T22、T50、T51、CORE）保持数值上等价（相同采样规则）。

### 2.2 弹簧参数化与有效质量

1. **`FCirrovaSpringSettings`**（`CirrovaEngine` 纯模型；避免与 UE 全局类型命名冲突）：
   - `ESpringMode { RawStiffnessDamping, FrequencyAndDamping, MassNormalizedStiffnessAndDamping }`；
   - `RawStiffnessDamping`：`StiffnessNPerM`（N/m）、`DampingNsPerM`（N·s/m）；与现有 `SuspensionStiffness/SuspensionDamping` 一一对应；
   - `FrequencyAndDamping`：`FrequencyHz`（>0）、`DampingRatio`（≥0，Jolt 语义：0 无阻尼、1 临界阻尼）；
   - `MassNormalizedStiffnessAndDamping`：单位质量刚度 `StiffnessPerMass`（1/s²，>0）、单位质量阻尼 `DampingPerMass`（1/s，≥0）。
2. **有效质量**（按力作用点）：
   - 设刚体质量 `m`，局部逆惯量 `I⁻¹`，力作用点相对质心 `r`（局部坐标，m），弹簧轴向单位向量 `n`（局部坐标）；
   - `m_eff = 1 / (1/m + (r × n)ᵀ I⁻¹ (r × n))`；无效/非正时分母回退 `1/m`，非有限时取 `m_eff = m`。
   - 力作用点默认取轮心位置；配置为固定车体力点时取该点；有效质量随 Settings 构建时预计算并写入逐轮解析设置（刚体质量/惯量变化不影响质量归一化刚度语义；Jolt `TestSuspensionIndependentOfShapeOrigin` 对应形状原点无关性）。
3. **换算公式**：
   - `FrequencyAndDamping`：`ω = 2π·FrequencyHz`；`k = m_eff·ω²`；`c = 2·m_eff·DampingRatio·ω`；
   - `MassNormalized`：`k = m_eff·StiffnessPerMass`；`c = m_eff·DampingPerMass`；
   - `Raw`：直接使用原值，不做有效质量乘法（保持向后兼容调参）。
4. **几何夹角补偿**：
   - 设世界悬挂轴 `d_s = rotate(suspension_direction)`，接触法线 `n_c`（指向车外）；`cos_alpha = clamp(dot(d_s, -n_c), 0.1, 1.0)`；
   - `k' = k / cos_alpha`、`c' = c / cos_alpha`（Jolt `VehicleConstraint.cpp:511-527`）；垂直接触时 `cos_alpha = 1`，与旧行为相同。
5. **原生与回退一致性**：
   - 原生 Chaos 悬挂约束：按当前 `RefreshSuspensionConstraints` 的迭代折算写入 `SpringStiffness = k' / NumPositionIterations`、`SpringDamping = c'·dt / NumPositionIterations`（与现有适配层换算一致），并记录写入值用于遥测/对比；
   - 显式力回退：`SuspensionNormalForce(k', c', Compression, CompressionVelocity)`（只推不拉），再加渐进曲线/预载/bump stop；
   - 悬挂夹角从 Settings 预计算的世界轴与当步接触法线计算；原生路径中若引擎 API 不接受角度补偿，则在适配层按 `1/cos_alpha` 折算等效参数，或回退显式路径并记录标志（J1-0 探针）。
6. **预载**：保留现有 `SuspensionPreload`（N，显式附加支撑力）语义；新增可选 `PreloadLengthM`（m，按 Jolt 语义自然长度 = `MaxLength + PreloadLengthM`，等效压缩偏移 `c = length - maxLength - preloadLength`）。二者同时配置时按“长度偏移优先 + 力预载叠加”解析并校验；默认 `PreloadLengthM=0` 保持旧结果。原生路径对预载长度按 `k'·PreloadLengthM` 折算到适配层目标/参数（J1-0 验证可写入性），否则使用等效支撑力回退。

### 2.3 兼容与测试

- 版本 1：`Raw` 模式、`PreloadLengthM=0`、`bUseGeometryCompensation=false`（旧回退路径没有角度补偿），原始刚度/阻尼直用，保持旧输出；版本 2 默认 `bUseGeometryCompensation=true`、有效质量语义启用。新增 `FCirrovaSpringSettings` 字段对旧字段是镜像：旧字段仍生成 Raw 模式，保持 UPROPERTY 与工具兼容。
- 测试：CORE 覆盖换算公式、m_eff（平移/转动组合、形状原点无关）、角度补偿、预载；场景 T88（频率模式/有效质量）、T89（倾斜悬挂几何补偿）见 `03`。

---

## 3. MOD-3 求解器内稳定性与两体耦合

对应矩阵：A4、A6、B6、C8。

### 3.1 稳定性约束容器与俯仰/侧倾限制

1. **新约束容器** `FCirrovaVehicleStabilityConstraints`（Chaos `FPBDConstraintContainer`，与 `FCirrovaWheelFrictionConstraints` 同构实现方式：索引句柄、`AddConstraintsToGraph`、`CreateSceneSolver/CreateGroupSolver`、`SetConstraintEnabled`、`SetIslandManager`、`DetachFromSolver`）：
   - 每载具一个槽位；求解体为底盘粒子 + 固定世界（`Body::sFixedToWorld` 等价 Chaos API 见适配层）。
   - 输入：底盘姿态、局部 Up 轴、有效世界 Up（`GAP-1` 派生，默认世界 +Z/重力反方向）、`MaxPitchRollAngleRad`。
   - **速度阶段**：若 `cosθ = dot(vehicleUp, worldUp) < cos(maxAngle)`，计算旋转轴 `axis = normalize(cross(vehicleUp, worldUp))`，对底盘施加单边角速度约束：阻止角速度沿使误差增大的方向（`dot(ω, axis)` 方向按符号约定取使 θ 减小的边界），`lambda ∈ [0, +∞)`；使用与 Jolt `AngleConstraintPart` 等价的广义逆惯量 `I_eff = axisᵀ I⁻¹ axis`（世界坐标转换）。
   - **位置阶段**：误差 `e = cosθ - cos(maxAngle) < 0` 时以 `Baumgarte` 系数做位置修正（与 Chaos 位置迭代一致），禁止直接写 `Particle.SetR`/`SetW`。
   - 超过最大角时同时记录输出 `bPitchRollLimitActive` 与角度误差，便于诊断；不再在 `PrepareVehicle` 清零角速度分量。
2. **生命周期**：容器随调度器/求解器创建，载具注册/注销/拓扑重建/代理重绑时启停槽位；与轮胎约束容器共享 J1-0 探针验证的注册与销毁顺序（先停止步进，再 `DetachFromSolver`）。
3. **回退**：若探针确认自定义 `FPBDConstraintContainer` 无法稳定注册（极低风险，现有轮胎容器已使用同一模式），保留旧 `PrepareVehicle` 后处理仅作为 `bUseStabilityConstraint=false` 回退并每载具告警一次；版本 2 默认启用约束，版本 1 保持旧行为。
4. **与 `MaxPitchRollAngle` 的兼容**：配置字段名/单位（deg，`0` 关闭）不变；仅实现方式改变。版本 1 保持 `PrepareVehicle` 后处理；版本 2 走容器。`GAP-6` 摩托倾角辅助共存时，倾角限制作为独立约束行，二者之和按各自目标独立限制。

### 3.2 防倾杆并入悬挂约束

1. **纯模型**：沿用 `CirrovaEngine::AntiRollForce(Stiffness, CompressionA, CompressionB)`（N）；输出遥测 `AntiRollForce` 不变。
2. **约束内表达**：
   - 按 Jolt 语义，防倾杆等效为两侧弹簧自然长度的反向偏移：`ΔRestLength_A = +F_arb_A / k_A`，`ΔRestLength_B = -F_arb_A / k_B`（`k` 取 `MOD-2` 的角度补偿前刚度，`F_arb` 由 `AntiRollForce` 得到；压缩更大的一侧自然长度增加更多并获得更大支撑力）。有效压缩量 `c_eff = Compression + ΔRestLength = (RestLength - Length) + ΔRestLength` 进入弹簧力计算（`force = k'·c_eff + c'·compressionVelocity`，只推不拉；对应 Jolt 的 `c = length - maxLength; c -= F/k`）；
   - **显式回退路径**：直接在 `ResolveSuspensionLoad` 前以 `c_eff` 计算，等价于在约束方程中修改自然长度，不再在 `ResolveWheelSupport` 外叠加 `AntiRollForce` 力；
   - **原生悬挂约束路径**：J1-0 探针检查 `FPBDSuspensionSettings`/目标接口是否支持自然长度偏移或等效预载参数；若支持，写入按两侧偏移折算后的约束参数；若不支持，则将偏移换算为等效预载力（`F_arb`）作为该轮外部支撑力回退，并输出 `bAntiRollBarInSolver=false`。
   - `AntiRollBar` 计算使用本步前轮压缩量（按轮几何与载荷）与上一求解长度，顺序固定在悬挂求解之前；与 Jolt `OnStep` 中在 `SetupVelocityConstraint` 前计算一致。
3. **版本控制**：版本 1 保持当前显式力叠加；版本 2 启用约束内表达。参数校验补全：刚度 ≥0 有限；非成对/自引用/越界索引拒绝。

### 3.3 两体轮胎摩擦约束与动态地面

1. **约束数据扩展**：`FCirrovaWheelFrictionSettings` 增加地面刚体标识（可空索引）与地面接触点半径；`FCirrovaWheelFrictionConstraints` 槽位保存两个求解体（底盘 `BodyA`、动态地面 `BodyB` 可选）：
   - 静态/世界/单粒子静态地面：`BodyB = null`，行为与原实现一致；
   - 动态地面（阻尼/运动学/动态刚体且非自车）：`BodyB` 为该粒子求解体，`GetConstrainedParticles` 返回 `{底盘, 地面}`，Chaos 图边同时连接两者，约束进入同一岛。
2. **求解公式**（速度迭代，世界坐标；`n` 为接触点作用方向，接触点 `P`）：
   - 相对接触速度 `v_rel = (v_A + ω_A × r_A) - (v_B + ω_B × r_B) - v_ground_kinematic`（`v_ground_kinematic` 仅用于运动学/显式给定位移，动态刚体速度由 `ω_B,v_B` 项自然包含；静态地面为 0）；
   - 广义逆质量 `w_n = invM_A + invM_B + (r_A × n)ᵀ I_A⁻¹ (r_A × n) + (r_B × n)ᵀ I_B⁻¹ (r_B × n)`；在纵向/侧向行加上轮端消元项 `R²/J_wheel`（仅纵向）；
   - 冲量增量 `Δλ = clamp(λ_acc + (v_target - v_rel·n)/w_n, lower - λ_acc, upper - λ_acc)`；对 A 施加 `+Δλ·n`、对 B 施加 `-Δλ·n`，均在接触点/力作用点施加线性冲量与转动冲量；
   - 轮端角速度更新 `ω_wheel -= Δλ_long·R / J_wheel`（仅纵向行）；制动行仍仅作用于轮端自由度（`MOD-5` 统一维护）；
   - 侧向/纵向摩擦椭圆界与累计冲量按 `C9` 契约执行，两体时同样限制总冲量。
3. **动态地面反力与兼容**：
   - 启用两体约束的轮不再调用 `ApplyGroundReaction`（避免双重施加）；输出 `GroundReactionImpulse*` 直接取地面刚体实际收到的反向冲量；
   - 版本 2 在 Chaos 求解器可用时默认启用两体约束；版本 1 保持当前单刚体约束 + `bApplyWheelForceToGroundBody` 显式反力语义；
   - `bApplyWheelForceToGroundBody` 在版本 2 中仅作为约束不可用或显式回退开关；关闭时无地面反力；
   - **休眠与唤醒**：动态地面参与约束岛；若引擎未因约束自动唤醒休眠地面，在接触全集变化或轮胎约束施加有效冲量时请求唤醒（每步最多一次，按稳定 ID 去重），不改变静态地面行为。
4. **求解器生命周期**：`GetConstrainedParticles` 根据槽位动态返回 1 或 2 个粒子；粒子重绑（拓扑重建、Cluster Union 根变化）走现有 `BindTireConstraints` 校验并重建第二刚体关联；`SetSettings` 变更第二粒子时标记图边脏并重建。
5. **测试**：T95（动态箱体被车辆加速推动、地面反力冲量与箱体速度变化一致、静态地面回归、严禁双计）；与 T64/T81 组合覆盖 Cluster Union/重演缓存。

---

## 4. MOD-4 悬挂力点、接触探针策略化与查询过滤

（含矩阵 B5、B8、B9；`GAP-2` 的通用接触预测见 `02`，本章仅定义接口与参数。）

### 4.1 悬挂力点模式

1. 配置（放在 `FCirrovaWheelSlotConfig`，逐轮解析并继承默认）：
   - `ECirrovaSuspensionForcePointMode { WheelCenter, ContactPoint, FixedBodyPoint }`，默认 `WheelCenter`（旧行为：支撑力沿悬挂轴施加于轮心）；
   - `FVector SuspensionForcePointLocalCm`（局部车身坐标，仅 `FixedBodyPoint` 使用），校验有限、与挂点距离上限（如 ≤2×MaxLength）；
   - 与轮胎 `ForceOffsetCm` 独立：悬挂力点控制支撑力/悬挂弹簧力施加位置，轮胎力点控制轮胎摩擦力施加位置；Jolt `mEnableSuspensionForcePoint` 同时作用于两者，本设计保持两个独立字段，默认值组合与旧行为一致。
2. 路径行为：
   - 显式力回退：`ApplyForceAtPosition(SupportForce, SuspensionForcePointWorld)`，随后轮胎力仍按 `ForceApplicationPoint` 施加；
   - 原生悬挂约束：Chaos 悬挂约束的弹簧作用线由约束目标决定（轮心/悬挂轴），`FixedBodyPoint` 无法直接用现有约束表达；构建期若选择 `FixedBodyPoint` 且原生约束开启，则本载具该轮解析为“悬挂约束回退为显式力路径”并输出 `bNativeSuspensionDisabledByForcePoint=true` 与告警（每载具一次）；`WheelCenter`/`ContactPoint` 尽量映射到现有目标（接触点模式与当前 `TargetPosition = bInContact ? WheelCenter : ContactPoint` 匹配，轮心模式沿用当前）并保持原生约束；
   - 后续若需要原生约束支持固定力点，再在 Chaos 悬挂适配层扩展，不纳入本轮。
3. 输出：`FCirrovaWheelState`/`FCirrovaWheelOutput` 增加 `ForceApplicationPoint`（轮胎，已有输出）与 `SuspensionForcePoint` 新字段（只追加）。

### 4.2 探针策略接口与参数

1. **配置结构** `FCirrovaContactProbeSettings`（Settings 内逐轮解析值）：
   - `ECirrovaWheelProbeMode Mode`（Ray / Sphere / Cylinder）；`FCirrovaWheelSlotConfig` 增加三态 `ECirrovaInheritBool bProbeModeInherit = Inherit` 与 `ECirrovaWheelProbeMode ProbeModeOverride`；默认继承全局 `WheelProbeMode`；
   - `float MaxSlopeAngleDeg = 80.0f`（全局 + 逐轮覆盖）；由有效世界 Up 计算 `cos = cos(deg)`；
   - `float CylinderConvexRadiusFraction = 0.1f`（[0,1]；Jolt 语义：取轮半宽与轮半径较小者的比例作为凸包半径）；
   - `int32 CylinderConvexSides = 12`（[6,32]，凸包多棱柱边数；越大越接近圆柱、查询成本越高）；
   - `float SphereProbeMarginCm = 10.0f`（现有行为参数化）；
   - 探针 Up：版本 1 使用 `ChassisUp` 的旧坡面判定（`IsGroundContactNormal`），版本 2 使用 `GAP-1` 派生的有效世界 Up；不做额外逐轮 Up 覆盖。
2. **实现结构**（PT 热路径，无虚函数每轮分配）：
   - `Private/CirrovaVehicleContactProbe.h/.cpp`：自由函数 `SolveWheelContact(const FCirrovaContactProbeSettings&, ...)` 内部按 `Mode` 分支；`PredictContactProperties` 同样按模式分支；
   - 公共 helper：`IsGroundContactNormal(normal, worldUp, cosMaxSlope)`、`ResolveSurfaceFriction`、接触坐标系构建（由 `GAP-3` 轮基计算）；
   - 输出统一 `FCirrovaContactResult { bool bHit; FVector ContactPosition; FVector ContactNormal; float SuspensionLength; float GroundFriction; float GroundStaticFriction; uint64 GroundObjectKey; uint32 GroundSubShapeKey; }`（不包含裸指针或 Chaos 类型）。
3. **真圆柱扫掠**：
   - 当前 Chaos `ShapeSweep` 不接受 `FCylinder`（源码注释，`CirrovaVehicleAsync.cpp` L713-716），改用可被 `ShapeSweep` 接受的凸包多棱柱（边数取 `CylinderConvexSides`，半径 `Radius - r_conv`、高度 `Width - 2 r_conv`，凸包半径 `r_conv = Fraction * min(Radius, WheelWidth/2)`），沿 `-suspensionDirection` 从 `MountWorld + worldUp * padding` 扫至最大行程；命中后按法线筛选坡角；取最先命中。
   - 若引擎凸包扫掠不可用（J1-0 探针），按降级顺序：胶囊/双球近似（两端球心沿轮轴向偏移）→ 现有 3 射线包络增加采样；降级在构建期选择并写遥测 `bCylinderProbeApproximate`，版本 1 保持旧 3 射线行为（数值回归 T53/T64）。
   - 接触点/长度按凸包接触点计算：轮心 = 接触点 + 法线 × 半径，`RaycastLength` 投影到悬挂轴并钳制 `[MinLength, MaxLength]`（与现状一致）；初始重叠/无效法线时回退射线（现有行为保留）。
4. **球扫**：保留当前球扫逻辑，参数化 margin，Up 从有效世界 Up；初始重叠回退射线保留。
5. **射线**：保留现有零厚度射线，作为球/圆柱未命中与降级回退；长度计算按 `MaxLength + Radius / axisVertical` + 时间膨胀前瞻（`ComputeSuspensionLookaheadCm` 保留）。

### 4.3 查询过滤

1. **`FCirrovaContactFilter`**（设置内可序列化描述，逐轮三态继承全局）：
   - `TEnumAsByte<ECollisionChannel> Channel`（旧 `WheelTraceChannel` 映射）；
   - `FCollisionResponseContainer Responses`（逐通道启用/忽略；复用现有响应语义）；
   - `TArray<FName> IgnoreActorTags` / `TArray<TWeakObjectPtr<AActor>> ActorsToIgnore`（GT 解析为稳定对象键，随异步输入传入）；
   - `bool bIgnoreOwner = true`、`bool bIgnoreVehicleRoot = true`；
   - `bool bTraceComplex`（保留 `bSuspensionTraceComplex` 配置但注明仅对复杂碰撞查询路径有意义；对纯物理对象查询无独立作用，见旧矩阵 D3）。
2. **解析执行**：GT 继续收集候选 `BlockingObjects`（按通道/响应/tag/owner 过滤后的物理对象列表），PT 使用该集合进行射线/球/凸包扫掠；不再在 PT 做角色/组件查询。每轮过滤结果按 StableId 与配置指纹缓存，重建/配置变化时刷新。
3. **兼容**：`WheelTraceChannel/ActorsToIgnore/DefaultSurfaceFriction/bSuspensionTraceComplex` 旧字段保留并映射到 `FCirrovaContactFilter`；旧测试行为不变。

### 4.4 接触体有效性维护（与 LOD 共用）

1. 每次完整探测成功后记录地面逻辑键（物理对象代理稳定键/句柄，避免长期持裸粒子指针）与子形状 ID；每步更新接触点地面速度时通过适配层获取当前地面速度；地面对象已移除/失效时清空接触（`bInContact=false`，`ContactLength=MaxLength`）并在下一判断步强制完整探测。
2. 接触体移除时同步清空重演缓存与 LOD 预测缓存（与 T81 动态地面失效规则一致）；接触体从阻挡集合消失（被过滤或离开范围）由下一次完整探测自然处理。

---

## 5. MOD-5 轮胎模型与轮端现代化

对应矩阵：C2、C3、C6、C9。

### 5.1 摩擦曲线与模型优先级

1. **`FCirrovaTireFrictionCurves`**（`CirrovaEngine`）：
   - `FCirrovaCurve1D LongitudinalFriction`：X = 纵向滑移率 `|s|`（无量纲，钳制 ≥0），Y = 纵向摩擦系数 μ_long（默认空曲线 = 由基础摩擦系数决定，保持旧模型）；
   - `FCirrovaCurve1D LateralFriction`：X = 侧偏角 `|α|`（deg），Y = 侧向摩擦系数 μ_lat（默认空曲线 = 旧线性侧偏刚度/滑移力图模型）；
   - 两者输出 Y 统一钳制到 `[0, 2]`（与 `SanitizeFriction` 一致），曲线零点/浮点负值钳制为 0，不产生 NaN。
2. **滑移量定义**（保持与现有/ Jolt 一致）：
   - `s = (ω_wheel·R - v_x) / max(|v_x|, 1.0 m/s)`（现有 `SlipReferenceSpeed=1.0` 保持不变）；
   - `α = atan2(v_y, max(|v_x|, v_ref))`（弧度，deg 转换后采样曲线；现有 `SlipAngleRad` 语义不变）；
   - 动态地面速度计入 `v_x/v_y`（`ContactVelocity` 已扣除地面速度）。
3. **模型解析优先级**（逐轮解析，文档化为唯一规则）：
   - 纵向摩擦界：`LongitudinalFriction` 非空 → μ 曲线；否则沿用 `FTireModel` 现有 `FrictionCoefficient × 载荷敏感 × 静摩擦缩放 × 合成策略`；
   - 侧向目标力/界：`LateralSlipGraph` 非空 → 当前侧向力图（乘 `LateralSlipGraphMultiplier`，再按载荷/摩擦界裁剪）；否则 `LateralFriction` 非空 → μ 曲线 × 有效载荷；否则现有线性侧向刚度模型；
   - 静/动摩擦区分与 `StaticFrictionScale`、载荷敏感、滚动阻力、纵向/侧向松弛、`SlipModifier` 继续生效；静摩擦缩放作用于纵向/侧向静态界（与现状一致）；
   - `FTireModel` 纯模型函数新增 `const FCirrovaCurve1D*` 输入（指向 Settings 内预校验曲线；空指针表示未配置），`ImpulseForces` 与 `ConstraintForces/ConstraintForcesWithMotion` 共用同一曲线求值 helper，确保约束与回退路径一致；PT 不复制/分配曲线。
4. **求解路径**：约束路径由 `WriteTireConstraint` 写入纵/侧向摩擦界及侧向目标力；回退路径由 `SolveTire` 计算等效力，两者必须使用同一个 `FTireModel` 解析结果（`MakeTireModel` 拆分纯函数为 Settings 解析，PT 不再重复构造规则）。
5. **兼容**：版本 1 与版本 2 的默认曲线均为空，数值与现有场景（T3/T4/T8/T9/T12-T16/T21/T22/T50/T53/T55）一致；仅当配置非空时启用新曲线。

### 5.2 摩擦合成策略

1. `ECirrovaFrictionCombine { LegacySqrt, SqrtProduct, Multiply, Minimum, Maximum, Average, Custom }`（逐轮可覆盖，默认 `LegacySqrt`）：
   - `LegacySqrt`：保留现有公式 `μ = TireCoefficient × sqrt(GroundFriction) × FrictionMultiplier`（静态项 `sqrt(GroundStatic/GroundFriction)` 保持）；
   - `SqrtProduct`：`μ = sqrt(μ_ground × μ_tire)`（Jolt 默认语义，需作者重新标定轮胎系数）；
   - `Multiply`：`μ_ground × μ_tire`；`Minimum`/`Maximum` 取两系数极值；`Average` 算术平均；
   - `Custom`：调用纯策略对象（见下），返回有限非负系数；默认回退 `LegacySqrt` 并告警。
2. **纯策略接口**（`CirrovaEngine` 不依赖 UE；PT 可调用）：
   - `struct FCirrovaFrictionCombineInput { float GroundFriction; float GroundStaticFriction; float TireLongitudinalCoefficient; float TireLateralCoefficient; float StaticScale; uint64 GroundSurfaceStableKey; int32 WheelIndex; };`
   - `struct FCirrovaFrictionCombineOutput { float LongitudinalCoefficient; float LateralCoefficient; float StaticScale; };`
   - `class ICirrovaFrictionCombinePolicy { virtual FCirrovaFrictionCombineOutput Combine(const FCirrovaFrictionCombineInput&) const = 0; };`
   - GT 通过 `SetFrictionCombinePolicy(TSharedPtr<const ICirrovaFrictionCombinePolicy>)` 注册；要求实现无状态/线程安全、不得访问 UObject/UWorld（文档与构建期约束）；保存在不可变 Settings 中，随计划版本切换；输出必须在写入约束前清洗为有限 `[0, 2]`。
3. **接入点**：`MakeTireModel` 之后、摩擦椭圆界计算之前；对纵向与侧向系数统一应用；地面静态摩擦系数与 `DefaultSurfaceFriction` 仍按现有方式清洗。测试 T93 对比各策略与自定义策略调用次数/输出。

### 5.3 摩擦椭圆、累计冲量与 warm start 契约

1. **约束不变量**（写进 `CirrovaWheelFrictionConstraints.h` 注释与 CORE 测试）：
   - 纵向、侧向每条轴维护 `Accumulated` 与 `Max*Impulse`（按步长把 N 换算为 kg·cm/s）；每次求解后两轴累计冲量满足摩擦椭圆界（坐标块迭代每次按另一轴当前累计量计算剩余半轴）；
   - 多个 Chaos 速度迭代之间累计值只增不改语义：每次 `ApplyVelocityConstraints` 调用从 `Slot.Accumulated*` 继续，不重新从零开始；`ScatterOutput` 写入本物理步最终累计值；`ResetFrameOutput` 清空；
   - 任一轮 `MaxLongitudinalImpulse`/`MaxLateralImpulse` 变小时，钳制后累计值同步收缩并回退已施加的多余冲量（防止跨迭代超出上界）；对应 Jolt `ReleaseNotes` 累计冲量修复。
2. **warm start**：
   - 保留现有侧向 warm start（系数 0.5，默认），新增可配 `LateralWarmStartFactor`（[0,0.9]，0 关闭）与可选 `LongitudinalWarmStartFactor`（默认 0，保持不 warm start 纵向以免保留发动机/制动力矩）；
   - 状态记录保存 `WarmStartLateralImpulse` / 累计值，重演恢复后保持一致；
   - 测试 T50/CORE：椭圆界不超界、迭代多次不放大、warm start 0 与 0.5 行为差异受控。
3. **制动行**：保持现有“轮端速度约束行 + 摩擦容量预算”设计（比 Jolt 的显式锁止近似更连续）；在 `MOD-6` 隐式岛求解启用时，制动行作为有界摩擦行参与 active-set，不改变锁止涌现语义。

### 5.4 车轮角阻尼

1. 配置：`WheelAngularDamping`（1/s，≥0，默认 0）；`FCirrovaWheelTireConfig` 新增字段并继承到解析设置。
2. 作用方式：轮端自由度上的隐式阻尼，等效 Jolt `WheelWV::Update` 的 `ω *= max(0, 1 - c·dt)`，采用无条件稳定形式 `ω' = ω / (1 + c·dt)`；施加时机在每步 1D 求解之后、轮端角/表面速度刷新之前（`FinishVehicle` 轮状态刷新处），并写入轮端一维容器载荷/输出；若启用 `MOD-6` 隐式求解，作为对角阻尼项并入质量矩阵 `M_j += I_j·c·dt`（与 `Radial/Engine` 阻尼统一实现）。
3. 与 `FWheel` 摩擦扭矩/滚动阻力共存：角阻尼是速度相关连续项，`FWheel` 摩擦是库仑项；遥测可以输出 `AngularDampingTorqueNm`。版本 1 默认 0 保持旧行为；版本 2 默认仍为 0（需作者配置合理值，避免无意改变操控）。

---

## 6. MOD-6 动力与传动现代化

对应矩阵：D1、D2、D4、D5、D6。

### 6.1 发动机与车轮角阻尼

1. 发动机/电机配置增加 `AngularDamping`（1/s，≥0，默认 0；对应 Jolt `VehicleEngineSettings::mAngularDamping`）。
2. 施加：在一维域每步更新发动机自由转速之前，对其角速度应用隐式衰减 `ω' = ω / (1 + c·dt)`；启用隐式求解时作为对角阻尼项并入质量矩阵（`M_j += I_j·c·dt`，与轮端阻尼同一实现），不创建额外摩擦行；纳入状态记录。版本 1 默认 0，保持旧数值。
3. 怠速/蠕行等 Cirrova 既有逻辑顺序不变（阻尼在自由转动状态时生效，接合后由传动约束/离合器决定发动机转速；避免与发动机制动曲线重复叠加）。电机同样支持角阻尼。

### 6.2 变速箱阶段状态机

1. 在 `FCirrovaDrivetrainOutput` 增加：
   - `ECirrovaShiftPhase { Idle, Shifting, ClutchRelease, Latency }`；
   - `ClutchReleaseTimer`、`LatencyTimer`、`bShiftBlockedBySlip` 等诊断字段；保留旧 `bShifting`/`ShiftTimer`/`HysteresisTimer` 语义（兼容输出）。
2. 新配置字段：`ClutchReleaseTime`（s，默认 0）、`ShiftLatencyTime`（s，默认 0）；现有 `GearChangeTime`（换挡时间）、`GearHysteresisTime`（当前换挡滞后/禁止时间）保留。
3. 状态转换（自动挡；手动挡保持现有请求/过渡语义）：
   - `Idle` 满足换挡条件 → `Shifting`：当前挡位脱离为 0（空挡），`ShiftTimer=GearChangeTime`，离合视为分离（`ClutchEngagement=0`），禁止再次换挡；
   - `ShiftTimer≤0` → 进入目标挡位，进入 `ClutchRelease`（若 `ClutchReleaseTime>0`）：`PhaseRamp` 按时间从 0 线性升至 1，期间传递能力随接合量；若 `ClutchReleaseTime=0`，直接 `PhaseRamp=1` 并进入 `Latency`/`Idle`（与旧行为等价）；
   - `ClutchRelease` 完成后进入 `Latency`：`LatencyTimer=ShiftLatencyTime`（默认 0），期间禁止新换挡；随后 `Idle`；
   - `GearHysteresisTime` 现有 RPM 滞回/延迟逻辑保留，与新计时器独立，避免破坏旧自动换挡时序。
4. 离合强度：保持现有 `ClutchStrength` 的接合量倍率语义（不是 Jolt 的扭矩差增益），现有解析/输出公式不变：`ClutchEngagement = clamp01((1 - clamp01(ClutchPedal)) × PhaseRamp × max(ClutchStrength, 0))`；约束最大扭矩 = `ClutchMaxTorque × ClutchEngagement`。新增阶段只通过 `PhaseRamp`（`Shifting` 阶段 0，`ClutchRelease` 阶段按 `ClutchReleaseTime` 线性 0→1，其余为 1；`ClutchReleaseTime=0` 时立即 1）改变接合曲线，非有限值与 0/1 边界按上述 clamp 清洗。
5. 输出/状态记录包含阶段计时器；`AllowSleep` 门控要求处于 `Idle`（`MOD-7`）。

### 6.3 自动升挡门控与离合端轮速

1. 纯函数 `EvaluateAutomaticShift` 扩展输入：
   - 现有输入（RPM、挡位、输入、换挡点、车速、自动倒挡等）不变；
   - 新增 `bAnyDrivenWheelSlipping`（驱动轮 `|slipRatio| > 阈值` 或无接触）与 `bRPMIncreasing`（离散差分：当前物理步 RPM ≥ 上一物理步 RPM，不滤波）；`bCanShiftUp = !bAnyDrivenWheelSlipping && bRPMIncreasing`（Jolt `can_shift_up` 语义）；
   - 新增配置 `ShiftUpSlipGateThreshold`（默认 0.1，与 Jolt 的 0.1 对齐）与 `bUseShiftGates`；版本 1 默认关闭（保持旧场景），版本 2 默认开启；手动升挡不受此门控。
2. `GetWheelSpeedAtClutchRPM` 诊断：从当前一维容器读取驱动轮端角速度（通过轮 StableId → 驱动轴端口映射），按 `avg(ω_wheel × differentialRatio) × gearRatio × 60/(2π)` 计算并输出；无驱动轮/空挡/无效值输出 0；不参与动力学。
3. 打滑判定复用每步轮胎约束/回退输出的滑移状态，在变速箱状态机之前计算，确保确定性顺序。

### 6.4 差速器与限滑策略增强

1. 配置扩展（`FCirrovaAxleConfig` 与解析设置；不破坏旧字段）：
   - `float LeftRightSplit`（0..1，默认由现有 `TorqueWeight`/均分语义解析，显式字段时仅作用于两轮轴，表示机械扭矩预分配比例；旧 `TorqueWeight` 保留用于轴间/权重兼容）；
   - `ECirrovaLsdMode { FrictionCapacity, SpeedRatioMap }`，默认 `FrictionCapacity`（现有 `FDifferential` 摩擦约束 LSD，完全回归旧场景）；
   - `float LimitedSlipRatio = 1.4f`（>1；`>= 1e30` 表示开式；仅 `SpeedRatioMap` 模式使用）；
   - 中央/跨轴配置增加 `bUseSpeedRatioCentralLsd`、`CentralLimitedSlipRatio`（默认沿用现有中心差速摩擦容量模型）。
2. `SpeedRatioMap` 语义（纯函数 `ComputeSpeedRatioTorqueFractions`，`CirrovaEngine`）：
   - 单轴两输出（左右轮平均角速度，取绝对值并下限 `1e-3`）：`α = min((ω_max/ω_min - 1)/(ratio - 1), 1)`；`base = LeftRightSplit`（右轮权）与 `1 - base`；按 Jolt 公式当 `ω_l < ω_r` 时左轮权 `= (1-α)·base_left + α`，右轮 `= (1-α)·base_right`；反之对称；结果归一化和为 1；
   - 多输出/跨轴：按各轴驱动轮平均轮速计算 `f_i = (ω_max - ω_i)/(ω_max - ω_min)`，归一化后与基础权重按 `α` 混合（等效 Jolt `mDifferentialLimitedSlipRatio` 的 `mTempTorqueFactor` 归一化流程）；`ω_max == ω_min` 时保持基础权重；所有速度下限与除零保护，NaN 回退基础权重；
   - 接入方式：`FRotationalConstraint::OpenDifferential` 增加可选 `ESpeedBiasMode { None, SpeedRatio }` 与 `LimitedSlipRatio`；`CirrovaContainerSolver1D::BuildConstraintRow` 在每物理步用当前 body 角速度计算权重并写入约束行（约束行在每步构造时已读取 `FUnitContext`，增加对当前 ω 的只读访问）；权重确定性与主体顺序一致。
3. `FrictionCapacity` 保留：现有 `FDifferential` 的输出间摩擦约束及 `OpenDifferential` 权重兼容；`LeftRightSplit` 在旧模式作为静态权重来源（若显式设置）并保持与 `TorqueWeight` 的映射顺序。
4. 输出/遥测增加各轴扭矩分配因子（可观测限滑生效），状态记录包含动态权重计算所需的轮速（已由轮状态覆盖）。

### 6.5 1D 岛隐式耦合求解

1. **问题**：现有 `CirrovaContainerSolver1D` 以 PGS 迭代求解约束行（`ConstraintIterations=16`）；离合器摩擦、高齿比/大惯量比或大 dt 时刚度高，收敛依赖迭代/子步；Jolt 对发动机+驱动轮使用隐式欧拉线性系统一次求解。Cirrova 已有 `FBody` 分组（刚性/比例簇按惯量聚合、扭矩按传动比折算），无需重做簇消元。
2. **新求解器模式** `bUseImplicitIslandSolve`（默认版本 1 关闭、版本 2 开启；可按岛大小/约束类型阈值自动回退）：
   - **编译/每步输入**：岛内 body 角速度 `ω_j`、惯量 `I_j`、外扭矩 `τ_j`（单位/玩家/轮胎反作用/模块注入）、约束行 `J_c`（摩擦行带上界 `±T_c·dt`，开式差速/离合为等式或摩擦行）；
   - **隐式欧拉系统**：`I_j (ω'_j - ω_j)/dt = τ_j + Σ_c J_{cj} λ_c`；对当前 active 等式行（开式差速、未滑移离合、其它无界耦合）附加 `J_c ω' = target_c`（通常 0），组成 KKT 系统：
     `[diag(I)/dt   Jᵀ;  J   0] [ω'; λ] = [diag(I)/dt·ω + τ; target]`
     用确定性高斯消元/LDLᵀ 求解（规模为岛内 body 数 + 等式约束数；阈值例如 ≤32 body，超出回退 PGS 并记录 `bImplicitSolveFallback`）；
   - **有界摩擦 active-set**：每行记录上一物理步的粘着/滑移状态 `bStickPrev` 与累计冲量（进入状态记录）；初始分类规则固定为：相对速度绝对值 ≤ `1e-5 rad/s` 且 `|λ_prev| < T_c·dt` 的行按等式（粘着）进入 KKT，其余行按滑移行以 `λ_c = clamp(λ_prev, -T_c·dt, T_c·dt)` 作为外扭矩并入右侧；求解后检查每个等式行 `|λ_c|` 是否超过 `T_c·dt` 及方向是否允许粘着：超界则标记为滑移、固定 `λ_c = sign(λ_c)·T_c·dt` 作为外扭矩移出 KKT 并重新求解；每步最多迭代 `ActiveSetIterations=4`；未收敛的摩擦行退回现有 PGS 行求解（与 PGS 结果混合时按同一累计冲量）；
   - **稳定性**：欠阻尼/奇异矩阵检测（行列式/主元阈值）回退 PGS 并保持状态有限；所有输入清洗；矩阵运算使用 `double` 中间精度、结果转回 `float`，顺序固定（body 按 Islands 编译顺序）保证确定性；
   - **与轮胎/制动约束**：轮胎与制动约束通过 `FCirrovaWheelFrictionConstraints` 在 Chaos 侧求解并回注轮端净力矩；1D 隐式求解的 `τ_j` 包含这些外部力矩，与现有 `ApplyDrivetrainStepTorques/ApplyEffectorShaftTorques` 注入顺序一致；求解后写回所有端口 ω 与 `Payload.Torque`（保持载荷语义）。
3. **回退与兼容**：
   - 版本 1 默认 PGS + 现有子步路径完全不变；版本 2 启用隐式求解；`bUseImplicitIslandSolve` 可显式覆盖。
   - 失败/非有限结果立即回退到现有 PGS 一步结果（保留求解前 ω 副本），输出 `ImplicitSolveFallbackCount`；不允许部分写入。
   - 单元测试：解析解（两惯量+离合粘着/滑移、开式差速刚性连接、齿比链）对比误差、PGS 参考回归 T3/T8/T12/T22/T45/T48、非有限输入、矩阵奇异、岛规模阈值、多次调用确定性与状态恢复一致（`MOD-8`）。

---

## 7. MOD-7 休眠门控策略

对应矩阵：A7（并服务 A6、C8、D1、D2、F3）。

1. **纯函数** `CanVehicleSleep(const FCirrovaSleepInput&)`（定义于 `CirrovaEngineDrivetrain.h/.cpp`，输入为 POD，无 UE 依赖）：
   - `bAllowSleep=false` 或 `bNeverSleep=true` 或 `bKeepAwake=true` → false（保持唤醒）；
   - 任一驾驶输入非零（Throttle/Steering/Brake/Handbrake/Clutch/Boost/Gear≠0/Reverse/换挡脉冲/EngineEnabled 变化等待） → false；
   - 发动机/电机：未启用或转速低于怠速阈值（`|ω| ≤ IdleΩ + 允许带宽`；或电机处于自由衰减/怠速区，取配置）；
   - 变速箱处于 `Idle` 阶段且离合完全接合或完全分离稳定状态（`ShiftPhase==Idle`，计时器全 0，无待处理脉冲）；
   - 所有车轮接地状态无关，但轮端角速度 `|ω_wheel| ≤ 10°/s`（阈值可配 `SleepWheelOmegaThresholdRadPerSec`，默认与 Jolt 10°/s 对齐）；履带则以履带角速度换算轮速判定；
   - 倾角辅助/稳定性辅助无未完成积分修正（可选）。
2. **接入运行时**：
   - 计算位置放在 `OnPreSimulate_Internal` 每载具准备阶段、输入与计划切换之后；`CanVehicleSleep==false` 时 `Particle.SetSleepCounter(0)` 并清除休眠标记（保持粒子活跃），`==true` 时**不主动**调用 `SetSleeping`，亦不覆盖粒子 `SetAllowSleeping` 或休眠阈值（修正 Jolt 同类 bug 语义）；由 Chaos 正常休眠逻辑在后续步决定。
   - **一次性设置**：`bNeverSleep`/`bAllowPhysicsSleep=false` 的 `SetSleepThresholdMultiplier(0)` 等配置在绑定/设置切换时应用一次并在销毁/重建时恢复，不再每步写入；`bKeepAwake` 输入仅在为 true 时重置计数器。
   - **静态保持**：`bStaticHoldActive` 时清除残余速度（现有行为）；休眠允许时静态保持先于休眠判定，允许车辆静止后进入休眠；唤醒后从输入/碰撞恢复。
   - **动态地面**：两体约束接入后，约束岛应随 active 地面/载具保持活跃；若 Chaos 未自动唤醒，在接触全集变化（新接触动态地面）或两体约束施加冲量时对一个动态地面粒子请求一次唤醒（按稳定键去重），仅在版本 2 启用两体路径时执行。
3. **输出/诊断**：`bAllowsSleep` 诊断位、最近休眠原因码（`ESleepBlockReason`：输入/发动机/变速箱/轮速/禁用），不改变旧输出字段。测试 T99：静止无输入可休眠（粒子实际休眠标志）、挂挡/踩油门/换挡中/车轮旋转时不休眠、用户关闭 `AllowSleeping` 不被覆盖、重建后状态一致。

---

## 8. MOD-8 状态记录、重演与确定性

对应矩阵：F2、F3（F4 保持）。

### 8.1 状态记录清单

1. **记录原则**：按子系统分键、固定字段顺序、版本化、读取时检查字段数与有限值；未知键跳过、已知键字段数/类型不符整包失败（沿用 `CirrovaNetworkPhysics` 现有记录策略，协议版本升级时整体拒绝）。数值统一 SI 或明确单位注释；指针不进入记录，地面以稳定对象键/缓存平面代替。
2. **State 覆盖表**（实现时以该表为验收清单）：

| 状态域 | 必须记录的字段 | 来源/说明 |
|---|---|---|
| 输入/脉冲 | `LastInputTimestamp`、`LastGearSerial`、`bPendingChangeUp/Down/NeutralReset`、`bGearStateAppliedThisStep`、自动挡输入语义所需状态 | 现有 `Runtime` 字段；脉冲跨子步一次性消费规则保持 |
| 轮端 | `Omega`、`WheelAngleRad`、`SteeringAngleRad`、`SteeringTargetRad`、`ABSModulation`、`TCSModulation`、`RelaxedSlipAngleRad`、`RelaxedSurfaceSpeed`、松弛初始化标志、`bWheelSlip`/`bWheelLocked`/`bSuspensionBottomedOut` 边沿基准 | 新增字段补全现有缺口；输出可核对 |
| 接触缓存 | `bInContact`、`ContactPoint/Normal/Longitudinal/Lateral`、`GroundVelocity`、轮基（`WheelForward/Up/SpinAxis`，`GAP-3`）、地面稳定键/子形状键、`RaycastLength`、`ContactVelocity`、`SuspensionLength`、重演缓存平面与有效期 | 静态地面可完整恢复；动态地面恢复后按规则失效并下一完整探测刷新；LOD 预测缓存含 `LastFullTestStep`、`CurrentProbeStep` |
| 接触 LOD/预测 | 步计数/间隔相位、上次完整探测步、`bPredictedContact` | `GAP-2` 新增；见 `02` |
| 轮胎约束容器 | 每轮 `AccumulatedLongitudinal/Lateral`、`AccumulatedTireAngular/Brake`、`WarmStartLateralImpulse`、`LocalOmega`、`WheelInverseMass`、`MaxLongitudinalImpulse/MaxLateralImpulse/MaxBrakeAngularImpulse`；组槽位 `GroupOmega/GroupInertia/AccumulatedBrake` 等 | `CirrovaWheelFrictionConstraints` 槽位；所有列出的累计/界/预热/组状态均须写入记录，重演恢复后无需重算 |
| 1D 约束行 | 每约束行的累计冲量 `Accumulated`、粘着状态 `bStickPrev`、稳定键与固定顺序（按节点/端口/约束索引）；隐式求解与 PGS 共享同一状态 | `CirrovaContainerSolver1D`（`MOD-6`）；恢复后重演粘着/滑移切换一致 |
| 悬挂约束 | 原生约束求解长度/推离缓存的有效标志；Chaos 悬挂内部 warm start 不在公开状态内，恢复后按现有 `RefreshSuspensionConstraints` 重新写入并在首步不做预测；记录 `bConstraintLengthValid`/`ConstraintPushOut` | J1-0 若确认可读写更多内部状态则纳入记录；否则文档限制为同进程重演（Chaos 同配置） |
| 稳定性/辅助 | 俯仰/侧倾约束容器累计冲量（由稳定性容器暴露可序列化接口）、`bStaticHoldActive`、上次底盘位置、自动手刹激活、TCS 调制、倾角辅助状态（`TargetLean`、`LeanSpringIntegratedDeltaAngle`、`AppliedImpulse`） | `MOD-3`、`MOD-7`、`GAP-6` |
| 传动 | `FCirrovaDrivetrainOutput` 全字段 + 新阶段计时器 + 发动机/电机角速度（从容器端口读取后记录或由容器状态记录覆盖） | `MOD-6`；容器 1D 端口角速度按稳定键记录（现有 `Cirrova.RotationalPort` 机制扩展） |
| 履带 | 每履带角速度、履带驱动稳定键、左右比输入、相位/制动状态 | `GAP-5` |
| 模块 | 现有 `Module.<StableId>` 持久状态记录；新增任何模块状态字段遵循同一键/版本规则 | 保持现有 `FCirrovaModuleExecutor::SavePersistentState/LoadPersistentState` |
| 事件基准 | 现有 `Runtime.EventBaseline` 位掩码；新增轮基/触底/锁止/滑移交由同一掩码扩展（带 schema 版本） | `00`/旧 03 已有事件边沿规则 |

3. **记录编码**：现有 `FCirrovaNetworkState`（键哈希 + 类型哈希 + 字段数组）扩展新类型键；状态结构与 `FCirrovaResolvedVehicleSettings` 的布局哈希绑定；写入与读取都做字段数上限（现有 `FCirrovaNetworkLimits::MaxValuesPerUnit`）与有限检查；未知类型跳过策略保持。
4. **恢复语义**：恢复状态在物理步边界应用（`OnProcessInputs_Internal`/`OnPreSimulate_Internal` 现有顺序）；恢复后清除陈旧接触指针并要求首步对动态/依赖外部对象的地面做完整探测；空快照幂等；快照字段校验失败整包拒绝并计数，不留下部分写入。
5. **网络预测兼容**：新字段记录增加后更新 `ComputeVehicleLayoutHash` 与网络测试夹具；协议版本按不兼容变更递增；旧版本记录按既有策略拒绝；T67-T69/T79-T81 回归（`Cirrova.Net.ResimRaycastCache` 默认行为不变）。

### 8.2 确定性契约与验证

1. **声明范围**：
   - 进程内确定性：相同输入序列、相同状态、相同物理步数 → 相同 PT 输出/状态哈希（单进程顺序执行 `FCirrovaAsyncCallback` 内载具按输入数组顺序；新增约束容器槽位按稳定 ID/创建顺序编号；矩阵求解顺序固定）。
   - 不允许在求解路径遍历 `std::unordered_map`/`TMap`（查找单键允许，遍历用于求和/写入时须先转为稳定排序数组）；随机数/时间/系统线程只能出现在非物理表现层。
   - 不承诺 Chaos 内部跨平台位级一致（UE 物理与浮点/线程实现限制），仅承诺在同一构建与运行环境下的可重演性；如未来需要跨平台确定性，另行评估求解器隔离方案。
2. **验证方法**：
   - 状态哈希：每步对输出关键字段与 State 做确定性 `FNV-1a`/`xxhash` 风格累计哈希（调试/测试模式，生产可关闭）；
   - 重演等价测试：从同一起点运行 N 步得到基准；运行到 K 步保存状态记录→继续运行 M 步对照→再恢复 K 状态覆盖数据运行 M 步，比较 `Position/Rotation/Velocity/Omega/挡位/轮状态/状态哈希` 在容差内一致；
   - 复现 Jolt `Test*SaveRestoreState`：轮式、履带、摩托三种载具分别覆盖；重演缓存/预测需覆盖静态与动态地面；
   - 所有新增约束容器/求解器有“多速度迭代累计一致”“重入/禁用/重建幂等”CORE 测试。

---

## 9. MOD-9 载具阶段钩子与物理后端边界

对应矩阵：G2、G4。

### 9.1 阶段钩子

1. **接口**（纯 C++，PT 安全；定义于 `Private/CirrovaVehicleStepHook.h`，不依赖 UObject）：
   - `struct FCirrovaVehicleStepHookContext { int32 VehicleId; uint64 StepIndex; float DeltaTime; const FCirrovaResolvedVehicleSettings* Settings; const FCirrovaVehicleStateView* State; FCirrovaCommandBuffer* Commands; };`（State 为只读 POD 视图；`Commands` 仅在 `OnPreContact`/`OnPostContact` 非空，在 `OnPostSolve` 为 `nullptr`；不暴露 Chaos 指针/UObject）；
   - `class ICirrovaVehicleStepHook { virtual void OnPreContact(const FCirrovaVehicleStepHookContext&) {} virtual void OnPostContact(const FCirrovaVehicleStepHookContext&) {} virtual void OnPostSolve(const FCirrovaVehicleStepHookContext&) {} virtual void OnVehicleReset(const FCirrovaVehicleStepHookContext&) {} };`
   - 可提交命令复用 `FCirrovaCommandBuffer`（世界力、轴扭矩；来源标识为钩子索引偏移）；每个钩子每物理步使用独立预算（默认共享配置 `HookCommandBudget=64`），命令在 `PrepareVehicle` 的显式力施加阶段与模块命令按“模块命令在前、钩子按注册顺序在后”的固定顺序施加；不允许钩子写入粒子或直接改 Settings。
2. **阶段顺序**（保持现有内部相位）：
   - 每物理步：读取输入/GT 快照 → 应用计划/设置 → 计算辅助输入（ABS/TCS/转向/传动状态准备）→ `PrepareEffectors`（模块 `PreSolve`，现有位置不变）→ **`OnPreContact`**（接触探测之前，可提交本步力/扭矩命令）→ `SolveContact`（探针/LOD/预测）与松弛/悬挂载荷 → **`OnPostContact`**（接触与悬挂力确定后、轮胎约束/传动步进之前，可提交本步力/扭矩命令）→ 显式力与模块/钩子命令施加、轮胎约束写入/1D 求解/回退子步 → **`OnPostSolve`**（1D 步进与状态刷新之后、输出快照定稿之前，只读观察，`Commands=nullptr`）→ 输出快照。模块现有 `PreSolve` 调用位置与顺序不变（`FCirrovaModuleExecutor::PostSolve` 接口当前未被运行时调用，本计划不改变该现状）；内部隐式求解/回退子步不重复触发钩子（每物理步一次）。
3. **注册与生命周期**：GT `UCirrovaVehicleComponent::AddStepHook/RemoveStepHook` 维护组件侧钩子列表；设置发布/构建期冻结为 Settings 中按注册顺序排列的不可变数组（PT 不分配）；拓扑重建/设置发布沿用计划切换边界；钩子析构由 GT/共享指针生命周期管理；空列表零开销（`if (!Hooks.IsEmpty())`）。
4. **错误处理**：钩子抛异常/返回非法命令由适配层清洗（非有限值丢弃）并计数告警一次；钩子不得阻塞物理线程。测试 T112 验证调用顺序、每步一次、禁用/重建后顺序保持、无 UObject 访问。

### 9.2 `FCirrovaPhysicsAdapter` 物理后端边界

1. **目标**：把 Chaos 私有头与内部类型使用收敛到少量 adapter 源文件（`Private/CirrovaPhysicsAdapter.h/.cpp`），车辆运行态、接触探针、状态记录、Settings 仅依赖稳定 POD 与不透明句柄类型；为 UE 升级、单元测试与未来后端留接口。对应 README Limitations 中“依赖 Chaos 私有头”风险。
2. **边界职责**：
   - 粒子解析：`ResolveRootParticle(IPhysicsProxyBase*)`（支持 SingleParticle/ClusterUnion，返回不透明 `FCirrovaParticleRef` 与有效标志/物理身份键）；
   - 位姿/速度/质心/惯性读取与写入、施加力/扭矩/冲量、唤醒/睡眠计数器与阈值设置、活动状态查询；
   - 求解器信息：步长/内部时间、是否重演、重力读取/覆盖实现、物理粒子是否在宽相/物理系统；
   - 接触查询：`LineTrace`、`SphereSweep`、`ConvexSweep`（真圆柱）、形状/物理材质摩擦解析、地面代理类型/动态判定、地面稳定键、接触粒子速度/质心速度；
   - 约束：创建/销毁/重绑原生悬挂约束、`SetSuspensionTarget`、读写悬挂约束设置/结果、注册/注销自定义约束容器与岛管理、构造 `FSolverBody` 访问；
   - 生命周期：物理状态创建/销毁回调、Cluster Union 根与粒子身份变化通知。
3. **实现形态**：具体结构体（非虚基类）静态/内联函数 `FCirrovaPhysicsAdapter`，无每轮堆分配；实现文件包含全部 Chaos 私有头；`CirrovaVehicleAsync` 等业务运行态通过适配层访问 Chaos。自定义约束容器因直接继承 Chaos 约束容器类型，允许保留为独立适配实现文件：`CirrovaWheelFrictionConstraints.*` 与 `CirrovaVehicleStabilityConstraints.*`（含其头文件）是唯一允许直接包含 Chaos 私有头的例外文件；其余插件源码与头文件经 adapter 访问。
4. **迁移策略（J6）**：
   - 先在 J1-J5 新代码中仅经 adapter 调用（例如稳定性容器注册、真圆柱扫掠、两体求解体解析）；J6 将既有 `CirrovaVehicleAsync.cpp` 中直接粒子/查询/悬挂调用逐块迁入 adapter，行为不变；
   - 保持热路径性能：必要时内联简单 getter；批量接口一次传入每步数据，避免逐轮多次跨模块调用；
   - 验收：允许直接 `#include "Chaos/..."` 私有头的文件仅限 `Private/CirrovaPhysicsAdapter.*`、`Private/CirrovaWheelFrictionConstraints.*` 与 `Private/CirrovaVehicleStabilityConstraints.*`；其余 `Cirrova`/`CirrovaModules` 源码与头文件不得包含 Chaos 私有头；现有 T0-T82 回归全绿。

---

## 10. 兼容性与默认值汇总

`SimulationVersion` 为作者态解析开关；下表中“显式字段”对所有版本可用。未列出的既有字段与行为不变。

| 项目 | 版本 1 默认（既有行为） | 版本 2 默认（现代行为） | 显式覆盖/回退 |
|---|---|---|---|
| `MOD-2` 弹簧模式/几何补偿 | `RawStiffnessDamping`；`bUseGeometryCompensation=false`；`PreloadLengthM=0` | `bUseGeometryCompensation=true`；新模式仅在配置选择时启用（Raw 默认不改变既有资产） | `FCirrovaSpringSettings.Mode`、`bUseGeometryCompensation`、`PreloadLengthM` |
| `MOD-3` 俯仰/侧倾限制 | `PrepareVehicle` 后处理修正 | `FCirrovaVehicleStabilityConstraints` 约束行 | `bUseStabilityConstraint`；引擎能力不足自动回退并告警 |
| `MOD-3` 防倾杆 | 显式支撑力叠加 | 弹簧自然长度偏移（原生/回退一致） | `bAntiRollBarInSolver`；原生不支持时回退显式力并输出标志 |
| `MOD-3`/`C8` 两体轮胎约束 | 单刚体轮胎约束 + 可选 `ApplyGroundReaction` | 动态地面进入两体约束、关闭显式反力 | `bUseTwoBodyTireConstraint`、`bApplyWheelForceToGroundBody` 兼容开关 |
| `MOD-4` 悬挂力点 | 轮心/现有行为 | `WheelCenter`（未显式配置时与 v1 相同） | `SuspensionForcePointMode`、`SuspensionForcePointLocalCm`；`FixedBodyPoint` 强制显式力路径并标记 |
| `MOD-4` 探针/坡角 | 全局模式、旧 3 射线圆柱、`ChassisUp` 坡面判定 | 全局模式、真凸包圆柱、有效世界 Up 坡面判定 | 逐轮探针覆盖、`MaxSlopeAngleDeg`、`CylinderConvexRadiusFraction`、`CylinderConvexSides`；凸包不可用时按降级链并标记 |
| `MOD-5` 轮胎摩擦曲线 | 曲线空（现有侧向力图/线性模型） | 曲线空（同 v1；作者按需配置） | `LongitudinalFrictionCurve`、`LateralFrictionCurve` |
| `MOD-5` 摩擦合成策略 | `LegacySqrt` | `LegacySqrt`（切换 `SqrtProduct` 会改变标定，默认不改） | `FrictionCombinePolicy` 枚举/自定义策略 |
| `MOD-5` 摩擦椭圆/warm start | 3 次坐标迭代 + 侧向 0.5 预热 | 同公式契约化；预热系数可配 | `LateralWarmStartFactor`、`LongitudinalWarmStartFactor` |
| `MOD-5` 车轮角阻尼 | 0 | 0（作者配置生效） | `WheelAngularDamping` |
| `MOD-6` 发动机/电机角阻尼 | 0 | 0（作者配置生效） | `AngularDamping` |
| `MOD-6` 变速箱阶段 | 换挡→直接接合（`ClutchReleaseTime=0`、`ShiftLatencyTime=0` 等价旧行为） | 新字段默认 0（时序等价）；可选启用阶段 | `ClutchReleaseTime`、`ShiftLatencyTime` |
| `MOD-6` 自动升挡门控 | 关闭 | 开启（轮滑/ RPM 趋势门控） | `bUseShiftGates`、`ShiftUpSlipGateThreshold` |
| `MOD-6` 差速 LSD 模式 | `FrictionCapacity` | `FrictionCapacity`；速度比限滑需显式选择 | `ECirrovaLsdMode`、`LimitedSlipRatio`、`LeftRightSplit` |
| `MOD-6` 隐式岛求解/子步 | PGS + 回退子步 | `bUseImplicitIslandSolve=true`（大岛/奇异自动回退） | 开关、阈值；失败计数与回退 |
| `MOD-7` 休眠门控 | 输入/KeepAwake/配置开关（现状） | `CanVehicleSleep` 完整状态门控 | `SleepWheelOmegaThresholdRadPerSec`、`bUseSleepGating` |
| `MOD-8` 状态记录 | 旧记录子集（兼容旧协议版本） | 新字段按 schema 版本记录 | 协议版本/布局哈希随发布更新 |
| `MOD-9` 阶段钩子 | 无（空列表零开销） | 无（按注册使用） | `AddStepHook/RemoveStepHook` |
| `MOD-9` 物理边界 | 直接私有头 | 同代码经 adapter；无行为差异 | 无行为开关 |

新增能力 `GAP-1` 至 `GAP-6` 的默认值见 `02-Gap-Fill-Design.md`。
