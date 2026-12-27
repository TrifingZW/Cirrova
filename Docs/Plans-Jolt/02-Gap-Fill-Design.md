# 能力补缺设计

日期：2026-12-27
范围：补齐 JoltPhysics 车辆基线中 Cirrova 当前缺失的能力，保持 Cirrova 端口图、求解器内约束、模块系统与既有兼容策略。
配套：`00-Jolt-Baseline-Capability-Matrix.md`、`01-Modernization-Design.md`、`03-Roadmap-Test-Plan.md`。

## 0. 补缺项与矩阵映射

| 设计项 | 能力 | 矩阵行 | 优先级 | 默认状态 |
|---|---|---|---|---|
| `GAP-1` | 逐载具重力覆盖与由重力推导世界 Up | A3 | P1 | 覆盖关闭（沿用物理系统重力）；世界 Up 用于探针/稳定性受 `SimulationVersion 2` 控制 |
| `GAP-2` | 车轮接触测试 LOD（活跃/非活跃间隔）与通用接触预测 | A5、B10 | P1 | 间隔 1/1（每步完整探测，等价现状） |
| `GAP-3` | 车轮朝向自由度：轮上/前向轴（外倾/前束）与转向轴显式配置 | B1 | P1 | 未配置时由 `AxisType`/底盘轴推导，等价现状 |
| `GAP-4` | 每轮轮胎最大冲量/力限策略扩展点 | C4 | P2 | 无自定义策略（默认模型） |
| `GAP-5` | 履带载具（履带单元、转向比约束、传动与状态） | E1 | P0 | `bTrackedVehicle=false` |
| `GAP-6` | 摩托车倾角辅助（目标倾角、阻尼弹簧/PID、倾角限转向） | E2 | P1 | `bEnabled=false` |

性能压力基准与 Jolt 测试专项的验证落点见 `03-Roadmap-Test-Plan.md`。

---

## 1. GAP-1 重力覆盖与世界 Up

对应矩阵 A3；同时作为 `MOD-3` 稳定性约束、`GAP-2` 坡面判定、`GAP-6` 倾角限转向的公共输入。

### 1.1 配置与输入

1. **配置字段**（`FCirrovaVehicleConfig.h` / 组件属性，建议新增 `FCirrovaGravityOverrideConfig`）：
   - `bool bOverrideGravity = false`；
   - `FVector GravityOverrideMps2 = FVector(0.0, 0.0, -9.8)`（SI，m/s²）；零向量合法（无重力，Up 沿用上一有效值/底盘 Up）。
   - 校验：有限值；`bOverrideGravity=false` 时覆盖值忽略；幅度上限可选（例如 `|G| ≤ 10 000 m/s²`）防止极端数值。
2. **运行时接口**（GT，排队到下一物理步输入）：
   - `SetGravityOverride(const FVector& GravityMps2)`、`ClearGravityOverride()`、`GetGravityOverride()`；组件配置与运行时覆盖统一解析为 `FCirrovaGravitySettings { bool bEnabled; FVector GravityMps2; }`，运行时覆盖优先，`Clear` 回落到组件配置。
   - 异步输入 `FCirrovaVehicleAsyncInput` 附带解析后的最终重力设置，PT 不读取 UObject 配置。
3. **重力来源**：
   - 未覆盖：每步由 `FCirrovaPhysicsAdapter::GetSolverGravityMps2()` 读取当前物理系统重力（适配层按求解器/世界重力换算，失败保留上一有效值，再回退 `(0,0,-9.8)`）。
   - 已覆盖：使用配置/输入向量；同时写入模块上下文 `GravityMps2`，替换当前外部注入值，保证模块/气动/传动看到同一重力。
   - `G_eff`、`WorldUp = Normalize(-G_eff)`（无效/零时沿用上一有效 `WorldUp`，初始 `(0,0,1)`）输出至 `FCirrovaWheelOutput`/载具输出诊断字段 `EffectiveGravityMps2`、`EffectiveWorldUp`（只追加）。

### 1.2 物理解算

1. **重力生效**（优先由适配层实现，J1-0 探针验证 API）：
   - 路径 A（推荐）：记录并临时将载具粒子重力因子置 0，每步对底盘施加 `F = m · G_override`（kg·cm/s² 换算）的持续力；覆盖关闭/销毁时恢复原重力因子（保存原值，不假设默认 1）。
   - 路径 B（适配层不支持重力因子时回退）：保留引擎重力，额外施加差分力 `F = m · (G_override - G_world)`；对用户自定义重力因子的粒子，文档说明覆盖为差分量近似。
   - 重力作为持续力在每个物理步 `PrepareVehicle` 起始施加（泊松/显式力累加器每步清零），不进入轮胎/悬挂约束行；与 `MOD-3` 两体约束无交互。
2. **世界 Up 使用点**（经有效重力派生）：
   - 接触坡面判定：`IsGroundContactNormal` 的参考向量由 `ChassisUp` 改为 `WorldUp`（`SimulationVersion 2` 默认）；版本 1 即使启用重力覆盖仍保留 `ChassisUp` 旧参考以保证输出不漂移（由版本 2 切换）。物理含义：倒置轨道行驶时地面法线指向车辆（与 `WorldUp` 同向）。
   - `MOD-3` 俯仰/侧倾约束：`vehicle_up` 与 `WorldUp` 比较；后者不再写死世界 Z，支持弯道/环形轨道。
   - `UpdateWheelSteering` 侧向加速度上限：`|G_eff|` 替代 `Input.GravityMps2`；`GAP-6` 倾角限转向使用 `|G_eff|`。
   - `FCirrovaModuleContext`：`GravityMps2 = G_eff`；新增 `WorldUp` 字段（只追加，默认 `+Z`）。
   - 时间膨胀前瞻/接触预测中的悬挂轴投影保持使用悬挂轴几何，不依赖世界 Z。
3. **零重力/极端方向**：`|G_eff| < 1e-4` 时 `WorldUp` 沿用上一有效值、俯仰/侧倾约束按相对上一 Up 工作；接触法线筛选仍有界（默认 80°），避免零重力下把侧壁当支撑面。
4. **配置变化与重建**：覆盖设置改变通过 GT 输入发布、在物理步边界生效；不触发拓扑重建。物理状态重建/重新绑定时重新应用路径 A 的重力因子保存/恢复；`EndPlay` 恢复原值。

### 1.3 状态记录与测试

- 状态记录：`GravitySettings`（enabled、向量、原重力因子/当前路径标记）、`WorldUp`；重演帧使用记录值而非重新查询物理系统，保证重演一致。
- 测试：T86（倒置地面/侧向重力：车在带摩擦的“天花板”上靠覆盖重力保持接地并驱动；切换覆盖后恢复默认重力；零重力世界 Up 保持）、CORE（`ComputeWorldUp` 边界/NAN/零向量），回归 T9/T51/T55/T64（默认关闭覆盖时数值不变，版本 1 坡面判定保持不变）。

---

## 2. GAP-2 接触测试 LOD 与接触预测

对应矩阵 A5、B10。

### 2.1 配置与调度

1. **配置**（Settings 内 `FCirrovaContactLodSettings`）：
   - `int32 ActiveProbeInterval = 1`；`int32 InactiveProbeInterval = 1`；
   - 语义与 Jolt 对齐：`Interval == 1` 每步完整探测；`Interval > 1` 每 N 步完整探测，其余步使用预测；`Interval == 0` 在该状态下**不执行**完整探测（仅有缓存接触时预测，否则无接触/最大悬挂长度）。校验负值拒绝、上限（例如 1000）。
   - `int32 PredictionMaxAgeSteps = 0`（默认 0 = 不限年龄，仅随间隔/状态重置；>0 时预测接触年龄超过该步数即在下一次求解前强制完整探测并清空预测年龄，地面键已失效的缓存仍按 §2.2 清空）。
   - 逐轮覆盖：`FCirrovaWheelSlotConfig` 增加 `int32 ProbeIntervalOverride = -1`（-1 继承全局；>=0 覆盖，范围校验同全局），无需额外布尔字段。
2. **活跃判定**：每步起始（输入唤醒之后、接触求解之前）：
   - `bActive = Adapter.IsBodyActive(chassis) || 任一缓存接触体 IsBodyActive(ground)`；
   - 选择 `Interval = bActive ? ActiveProbeInterval : InactiveProbeInterval`；
   - 若区间/状态/间隔发生变化，或步计数为初始、重建/复位/传送/配置变更/轮启用切换/代理重绑后，为所有轮置强制完整探测标志（下一物理步执行完整测试并清空预测缓存）。
3. **逐轮相位与计数**：
   - `StepCounter` 每物理步递增（每载具独立，初始 0）；某轮完整探测条件：`ForceFull || Interval == 1 || (Interval > 0 && (StepCounter + WheelSlotIndex) % Interval == 0)`；
   - `WheelSlotIndex` 取本载具活跃轮数组中的固定索引（编译顺序）；不使用指针/随机种子，重建后确定可复现；
   - 不满足完整探测条件时执行预测路径；`Interval == 0` 且无缓存接触时保持无接触（清空/最大长度），不执行查询；
   - 计数器（输出/诊断）：`FullProbeCount`、`PredictionCount`、`SkippedNoContactCount`、`PredictionInvalidatedCount`；`bPredictedContact` 输出每轮标志。
4. **不活跃与 LOD 共存**：0 间隔用于不活跃/休眠车辆停止查询；车辆被唤醒/输入/约束岛激活后由活跃判定触发强制完整探测，避免旧接触平面在动态地面上长期使用。

### 2.2 通用接触预测

1. **缓存结构**（每轮 State；`FCirrovaWheelRuntime` 扩展现有 `ResimGround*` 字段，统一为 `FCirrovaWheelContactCache`）：
   - 世界接触点 `ContactPoint`、法线 `ContactNormal`、地面稳定键/子形状键、地面代理类型（单粒子/ClusterUnion/静态/动态标记）；
   - 完整探测时的轮基（`WheelUp/Forward/SpinAxis` 与半径/半宽）、`RaycastLength`/投影悬挂长度；
   - 完整探测步号 `LastFullProbeStep`、地面速度采样、结果是否可预测（球/射线/圆柱均为真；初始重叠回退射线的结果可预测）。
2. **预测步骤**（`PredictContactProperties` 与探针策略同文件，按 `Mode` 分支；公式对应 Jolt `VehicleCollisionTester.cpp:105-123,218-239,331-374`，但以 Cirrova 的悬挂轴方向/长度语义表达）：
   - 公共：`origin = MountWorld`；`dir = -WorldSuspensionAxis`（向下单位向量）；`n = CachedContactNormal`；`d = dot(dir, n)`；
   - 若 `d >= -1e-6`（法线不朝向射线）：视为脱离接触，清空接触（长度=MaxLength，`bInContact=false`）；不强制完整探测，下一调度步按间隔处理；
   - 射线：`t = dot(CachedContactPoint - origin, n) / d`；`P = origin + t·dir`；
   - 球扫（半径 R）：`t = (R + dot(CachedContactPoint - origin, n)) / d`；`P = origin + t·dir - R·n`；
   - 圆柱：按缓存轮基将 `-n` 变换到轮局部，按 Jolt `GetSupport` 公式取圆柱支撑点 `(radius·x/o, sign(y)·halfWidth, radius·z/o)`（`o=sqrt(x²+z²)`；`o=0` 时取轴端 `(0, sign(y)·halfWidth, 0)`），旋回世界得到 `origin' = origin + support`，`t = dot(CachedContactPoint - origin', n) / d`，`P = origin' + t·dir`；
   - 所有模式：用与完整探测相同的 `FinalizeWheelContactGeometry(Wheel, P, n, ...)` 生成轮心、投影长度（钳制 `[MinLength, MaxLength]`）、`ContactPoint/Normal`；若 `t` 非有限或长度越界导致接触无效，按脱离接触处理并标记 `PredictionInvalidatedCount++`。
   - 地面速度与材质：地面稳定键仍有效时通过适配层读取该地面对象当前接触点速度（动态地面随动）；静态世界速度为 0；摩擦系数与静态摩擦沿用缓存值（地面对象仍存在时材质变更需等下一次完整探测，文档说明）；若读取失败/对象已移除/不在阻挡集合：清空接触、置 `ForceFullProbe`，`PredictionInvalidatedCount++`。
3. **预测与网络重演缓存边界**：
   - 统一缓存字段供预测与既有 `Cirrova.Net.ResimRaycastCache` 使用：正常帧完整探测写入接触平面与材质（静态地面才标记重演可复用，动态地面使重演缓存失效——保持 T81 行为）；重演帧优先使用重演静态地面平面求交（现有路径，命中/未命中计数不变）；LOD 预测结果（`bPredictedContact=true`）不得作为重演静态平面来源；重演帧同时满足 LOD 跳过条件时，先尝试重演缓存，再按预测，二者都不适用时执行完整查询。
   - 版本 1：`ActiveProbeInterval=1/InactiveProbeInterval=1` 保证完全走完整探测，重演逻辑保持原实现等价；版本 2 默认同值，LOD 需作者配置启用。
4. **地面速度/接触坐标系**：预测完成后仍走现有 `SolveContact` 尾段计算 `ContactVelocity`、地面/轮面相对速度、纵向/侧向轴（使用 `GAP-3` 轮基）、力作用点与滑移角，确保与完整探测一致性。
5. **状态记录**：记录缓存接触字段、`StepCounter`、`LastFullProbeStep`、`bPredictedContact`、强制完整标志；恢复后对动态地面/无有效缓存直接清空并强制完整探测；静态平面可复用（重演测试验证）。
6. **测试**：T83（间隔 1/2/4 在平路直线/坡道/台阶上的接地、悬挂长度与车辆轨迹一致性容差，计数符合 `ceil` 预期）；T84（动态地面移动/移除/离开阻挡集合、非活跃→活跃强制完整探测）；T85（坡道与旋转车身下各探针预测 vs 完整探测误差界、法线反向脱离、0 间隔无查询行为）。

---

## 3. GAP-3 车轮朝向自由度

对应矩阵 B1。

### 3.1 配置与校验

1. **槽位字段**（`FCirrovaWheelSlotConfig`，只追加）：
   - `bool bOverrideWheelBasis = false`；
   - `FVector WheelUpLocal = FVector(0, 0, 1)`；`FVector WheelForwardLocal = FVector(1, 0, 0)`（底盘局部方向；`bOverrideWheelBasis=false` 时忽略）；
   - `FVector SteeringAxisLocal = FVector(0, 0, 1)`（新增显式转向轴；默认 Z 与现有行为一致；若旧代码已有隐式转向轴来源，解析为默认 Z，若与旧运行态不等则用旧值兼容）；
   - 校验（GT 解析）：非零、有限；`|Up × Forward| > 1e-4`（不平行）；归一化后存储；`SteeringAxisLocal` 非零有限且不必与 Up 共线（叉车/车把等），转向轴与轮向上方向点积过零导致奇异时在构建期记录警告并在运行时用轮心坐标系回退（不生成非有限）。
2. **默认解析（版本 1/2 相同）**：
   - `bOverrideWheelBasis=false` 时按 `AxisType` 与 `bReverseDirection` 还原现有基向量：
     - `AxisType=X`：`Forward = +X`（`bReverseDirection` 翻转纵向/滚动符号，既有行为）、`Up=+Z`；
     - `AxisType=Y`：`Forward=+Y`（源码 `ForwardAxis=EAxis::Y`）、`Up=+Z`；保持旧 `SpinAxis=X` 的语义由基向量计算后与旧代码一致（见 §3.2）。
   - 转向轴默认 Z（与现有 `SteeringAxis = ChassisUp` 回退一致）。

### 3.2 基向量与转向

1. **世界基构造**（PT，每步接触前一次）：
   - `Up0 = normalize(rotate(chassis, WheelUpLocal))`；
   - `Forward0 = normalize(rotate(chassis, WheelForwardLocal))`；
   - `Right0 = normalize(cross(Up0, Forward0))`（UE 约定下 `Z × X = Y`）；重新正交化 `Forward0 = normalize(cross(Right0, Up0))`，`Up0 = normalize(cross(Forward0, Right0))`；非法时回退旧轴基。
   - 旧轴类型兼容：`AxisType=Y` 时 `Forward0=+Y`、`Up0=+Z`，通用公式给出 `Right0=cross(Z,Y)=-X`；为保持现有 `ForwardAxis=Y`/`SpinAxis=+X` 的旧符号语义，未显式 `bOverrideWheelBasis` 的旧 Y 轴配置沿用 `SpinAxis=+X`（仅影响旋转轴向符号/可视化/圆柱对称采样，接触纵向/侧向轴仍由正向投影与 `cross(ContactNormal, Longitudinal)` 决定，不改变轮胎力方向）；显式 `bOverrideWheelBasis=true` 时使用通用 `Right0=cross(Up0, Forward0)`；测试 T53/T51 回归并断言两种规则下轮胎力一致。
2. **转向**：`SteeringRotation = Quat(steeringAxisWorld, wheel.SteeringAngleRad)`（绕 `SteeringAxisLocal` 旋转后的世界轴）；
   - `Up = SteeringRotation.RotateVector(Up0)`；`ForwardSteered = SteeringRotation.RotateVector(Forward0)`；`Right = SteeringRotation.RotateVector(Right0)`；
   - 轮向前的接触投影（沿用现有 `SolveContact` 尾段）：`F_proj = normalize(ForwardSteered - n·dot(ForwardSteered, n))`；若 `bReverseDirection` 取反（既有）；`LongitudinalAxis = F_proj`；`LateralAxis = normalize(cross(ContactNormal, LongitudinalAxis))`；回退到 `Right`/底盘轴当退化；
   - 轮滚动/旋转轴用于可视化/圆柱支撑：`SpinAxis = Right`（未转向时即 `Right0`）。
3. **圆柱探针**：`GAP-2` 的真圆柱凸包/预测公式使用 `Up/Forward/Right` 构造轮变换（Jolt `GetWheelWorldTransform` 语义），使外倾/前束改变支撑点；射线/球扫模式仍通过接触平面投影纵向轴获得滑移方向，因此前束改变直线行驶侧偏，外倾主要通过接触几何/未来轮胎模型生效（本计划明确：不新增外倾推力模型，能力为几何朝向自由度）。
4. **力作用点**：`ForceOffsetCm` 仍沿 `LongitudinalAxis/LateralAxis/ContactNormal` 解释（现有顺序）；轮基重定义后自动跟随。
5. **输出/状态**：`FCirrovaWheelOutput` 追加 `WheelForwardWorld/WheelUpWorld/WheelSpinAxisWorld`（只追加；供调试/验证）；轮基由设置+转向状态推导，不单独记入状态记录（转向角已记录）；接触预测缓存保存完整轮基（`GAP-2`）。

### 3.3 兼容与测试

- 未配置时与现有 `SolveContact` 数学等价（默认 Up=Z/Forward=X 或 Y）；现有 T53（Y 轴/反转/力偏移）、T14/T51 回归必须保持。
- 测试 T102：前束（左右轮 Forward 内偏）产生直线侧向力/侧偏角；外倾（Up 倾斜）改变圆柱支撑点与预测；自定义 SteeringAxis 影响转向后的纵向轴；非法平行/零向量在构建期报错；状态保存/重演一致。

---

## 4. GAP-4 轮胎最大冲量/力限策略

对应矩阵 C4。

### 4.1 接口

1. **纯输入/输出**（`CirrovaEngine` 头，无 UE 类型；单位 SI）：
   - `struct FCirrovaTireMaxImpulseInput { int32 WheelIndex; float DeltaTime; float NormalLoadN; float SuspensionImpulseNs; float CombinedLongitudinalFriction; float CombinedLateralFriction; float LongitudinalSlipRatio; float LateralSlipAngleRad; float ModelLongitudinalForceLimitN; float ModelLateralForceLimitN; float ModelStaticLongitudinalForceLimitN; float ModelStaticLateralForceLimitN; bool bBraking; uint64 GroundSurfaceKey; };`
   - `struct FCirrovaTireMaxImpulseOutput { float LongitudinalForceLimitN; float LateralForceLimitN; };`
   - 说明：`SuspensionImpulseNs = NormalLoadN × DeltaTime`（由法向载荷/步长得到，便于 Jolt 风格按悬挂冲量计算的策略）；最大冲量（N·s）与力限（N）的换算为 `Impulse = ForceLimit × DeltaTime`。
2. **策略接口**：
   - `class ICirrovaTireMaxImpulsePolicy { public: virtual ~ICirrovaTireMaxImpulsePolicy() = default; virtual FCirrovaTireMaxImpulseOutput Evaluate(const FCirrovaTireMaxImpulseInput&) const = 0; };`
   - 输出为静/动摩擦与载荷敏感融合后的最终有效力限（`LongitudinalForceLimitN`、`LateralForceLimitN`；对应 Jolt 的每轴最大冲量除以 dt）；模型动态/静态界仅作为输入参考，混合在调用前完成。
   - 无状态/线程安全、PT 可直接调用，禁止访问 UObject/UWorld/蓝图（文档与构建期注释约束）；实现可持有不可变配置数据。
   - GT 注册 API：`UCirrovaVehicleComponent::SetTireMaxImpulsePolicy(TSharedPtr<const ICirrovaTireMaxImpulsePolicy>)`，保存在解析 Settings 中并随计划切换；空指针恢复默认策略。
3. **默认实现**：`FCirrovaDefaultTireMaxImpulsePolicy` 直接回显模型的有效纵/侧力限（等价于无策略）；未配置时无需调用（零开销）。

### 4.2 接入与清洗

1. **调用时机**：在 `MOD-5` 轮胎模型与静/动摩擦混合（`EffectiveFrictionLimit`）完成、写入/施加约束前：
   - 约束路径：`WriteTireConstraint` 中每轮在有效接触且 `NormalLoad>0` 时构造输入（动态/静态模型限仅作参考）并调用策略；输出覆盖最终有效纵/侧力限，写入 Chaos `Settings.LongitudinalForceLimit/LateralForceLimit`（乘以 cm 单位换算及 dt）；输出非负检查后生效。
   - 回退路径：`SolveTire` 使用同一策略输出限制 `TireForces`（`ImpulseForces` 结果）的纵/侧分量，确保两条路径的有效限一致；静摩擦遥测字段保持模型值，新增 `bTirePolicyApplied` 表示最终有效限被覆盖。
2. **清洗规则**：策略输出非有限 → 丢弃并回退默认模型限，计数 `TirePolicyRejectedCount++`，每载具告警一次；输出负值钳制 0；不设人为上限（允许大附着力实验），但结果再经 `SanitizeFriction`/有限检查防止溢出；调用顺序按轮索引升序，保证确定性。
3. **锁定/制动**：策略只覆盖摩擦/力限，不改变制动行容量、锁止判定、静摩擦权重计算顺序（输入已包含 `bBraking`/滑移）。
4. **遥测**：输出已应用标志 `bTirePolicyApplied` 与最终力限（已有 `FrictionForceLimit/LateralForceLimit`），便于验证策略生效。
5. **测试**：T94（0.5 缩放策略使加速/制动减半、策略被调用轮数与顺序、非有限输出回退与计数、约束与回退两条路径限值一致）；CORE 默认策略等价。

---

## 5. GAP-5 履带载具

对应矩阵 E1；能力基线为 Jolt `TrackedVehicleController`/`VehicleTrack` 与 `TankTest` 的可观察行为，实现走 Cirrova 端口图与约束路线。

### 5.1 目标行为映射

| Jolt 基线能力 | Cirrova 设计映射 |
|---|---|
| 两条履带，每条含轮组与主动轮（`mDrivenWheel`、`mWheels`） | `FCirrovaTrackConfig` 两组（左/右），轮组引用轮配置索引，主动轮必须在轮组内 |
| 履带惯量/角阻尼/最大制动扭矩/差速比 | `FTrack` 单元在驱动自由度上的惯量、运行时阻尼扭矩、制动摩擦约束/组制动行、差速比用于传动换算 |
| 履带角速度决定各轮角速度：`ω_wheel = ω_track · r_driven / r_wheel` | `FTrack` 单元比例耦合 `WheelRatio = r_driven / r_wheel`（`FRotationalCoupling::MakeRatios`） |
| 左右履带比（`mLeftRatio/mRightRatio`）输入，惯性同步 | `FTrackPair` 单元 `VelocityRatio` 约束行，比例由左右输入信号热更新；广义雅可比/惯性由容器求解器处理 |
| 发动机 RPM 由最快履带速度 × 传动比得到；离合断开时自由转速 | `FCirrovaTrackedDrivetrainRuntime` 纯模型：接合时由最快履带（带符号 max/min）计算发动机角速度，断开时按现有发动机自由转速/阻尼/怠速逻辑 |
| 变速扭矩按 `diffRatio × sideRatio` 施加到履带；超过发动机可达最大轮速时不施加 | 每 1D 子步前经 `FSimulator::AddTorque(trackDrivePort, ...)` 注入；门控条件与 Jolt 相同（反向或低于最大角速度），全部清洗有限 |
| 制动扭矩作用于履带，由接地轮摩擦界限制 | 约束路径：Chaos 轮胎约束容器新增“组制动行”，容量 ` BrakeInput × MaxBrakeTorque` 作用于履带共享 DOF；回退路径：`FTrack` 单元 `Friction` 约束 |
| 原地转向/差速转向 | 左右比输入可正/负/零；`VelocityRatio` 行在反向比下形成原地旋转约束；默认输入映射提供单舵柄/键盘转向 |
| 轮端滚动角速度/角度 | 轮端口按比例耦合直接得到 `Wheel.Omega`，`WheelAngleRad` 沿用现有累积与输出 |

### 5.2 配置与输入

1. **配置结构**（`CirrovaVehicleConfig.h`，USTRUCT 沿用现有风格）：
   - `bool bTrackedVehicle = false`；
   - `TArray<FCirrovaTrackConfig> Tracks`（启用时恰为 2 条；数组索引 0 = 左、1 = 右，`TrackSide` 字段必须与位置一致并校验）；
   - `FCirrovaTrackConfig` 字段：
     - `int32 StableId = -1`（稳定标识；用于状态记录/输出键）；
     - `TArray<int32> WheelIndices`（轮配置索引；每个轮在启用履带时只能属于一条履带）；
     - `int32 DrivenWheelIndex = -1`（引用轮配置索引；其半径作为 `r_driven`）；
     - `float InertiaKgM2 = 10.0f`（≥0，履带+轮组在驱动自由度上的等效惯量；若传入 0 仅依赖轮组惯量）；
     - `float AngularDamping = 0.5f`（1/s，≥0）；
     - `float MaxBrakeTorqueNm = 15000.0f`（≥0）；
     - `float DifferentialRatio = 6.0f`（>0，齿轮箱到主动轮的附加传动比）；
     - `ECirrovaTrackSide TrackSide = ECirrovaTrackSide::Left`（`Left=0`、`Right=1`；必须与数组位置一致，用于转向语义/遥测/状态键）。
   - 校验：`bTrackedVehicle` 时 `Tracks.Num()==2`；`WheelIndices` 非空、索引唯一且有效；`DrivenWheelIndex` 在列表内；所有活跃轮必须被恰一条履带覆盖（未分配轮在构建期报错，避免 Jolt 的未初始化 trackIndex 隐患）；`Axles` 必须为空（拒绝混合拓扑，避免歧义）；履带轮强制不可转向（`bSteerable=false` 由解析覆盖并保留原配置不改，输出警告一次）；`StableId` 重复拒绝。
   - 动力/传动配置复用现有 `Engine/Motor/Brake/Transmission/DriveLayout` 字段；履带模式忽略 `DriveLayout/FrontDifferential/RearDifferential/CenterDifferential` 字段（校验时提示并解析为不适用）。
2. **输入**：
   - `FCirrovaControlFrame`/`FCirrovaVehicleInput.h` 新增通道 `CirrovaInput::LeftTrackRatio()`、`CirrovaInput::RightTrackRatio()`（float，钳制 `[-1,1]`，非有限回退 1）；`FCirrovaControlFrame` 新增 `LeftTrackRatio/RightTrackRatio` 与 `bHasTrackRatios`；
   - 组件 setter `SetTrackRatios(float Left, float Right)`；命名通道/控制图输出可写入同名通道；
   - 未提供显式履带比时使用默认纯函数 `ComputeDefaultTrackRatios(SteeringInput, Throttle, Brake, ForwardSpeedMps, Settings)`：
     - `Left = clamp(1 - Steering, -1, 1)`、`Right = clamp(1 + Steering, -1, 1)`（驾驶输入正值为左转，与现有转向注释一致）；
     - 原地转向配置 `bEnablePivotTurnSteer=false`（默认关闭，保持简单比例映射；启用时配 `TrackPivotSpeedThresholdMps=1.0`、`TrackPivotRatio=-1.0`）：车速低于阈值、无制动、全转向且油门/输入满足时将内侧比置为 `-1`、外侧 `1`（对应 Jolt/TankTest pivot turn 行为）；显式履带比输入时不应用默认映射；
     - 非有限输入按 0/1 清洗，输出始终在 `[-1,1]`。
   - `FCirrovaVehicleAsyncInput` 携带解析后的 `LeftTrackRatio/RightTrackRatio` 与 `bHasTrackRatios`。

### 5.3 端口图与容器单元

1. **新单元 `FTrack`**（`CirrovaContainerUnits.h/.cpp`；端口布局由构建器固定）：
   - 端口：
     - `DRIVE_PORT = 0`：`Rotational1D`、`Bidirectional`、容量 1（连接 `FTrackPair`；运行时扭矩注入通过 PortId 直接写载荷，无需额外边）；
     - `WHEEL_PORT(i) = 1 + i`（i = 0..N-1）：`Rotational1D`、`Output`、容量 1（连接轮 `FWheel::SHAFT_PORT`，方向校验与现有 `FAxle` 输出一致）；
     - `BRAKE_PORT = 1 + N`：`SignalScalar`、`Input`（回退路径制动信号；约束路径由运行时写 0）；
   - `RotationalCoupling`：`MakeRatios`，基准端口 = `DRIVE_PORT`；每轮 `ratio_i = r_driven / r_wheel_i`（从 Settings 预计算传入构造器，有限且 >0；`r_wheel_i` 为轮配置半径）；
   - `RotationalInertia()`：返回履带等效惯量（计入 `DRIVE_PORT` 所属旋转体；容器现有 `CollectInertia` 对单锚点单元累加一次；测试验证不会在多个端口重复计惯量）；
   - `RotationalConstraints`（回退路径）：`Friction(DRIVE_PORT, nullopt, MaxBrakeTorqueNm × clamp(BrakePortSignal,0,1))`；约束路径下将制动信号写 0（由 Chaos 组制动行承担，避免双制动）；
   - `PortTorque` 不提供常值扭矩（由运行时 `AddTorque` 注入）；`MaxAngularVelocity` 返回 0（由传动门控处理）；端口 `PortMount`/空间关节无（履带轮仍是接触探针，不参与空间运动学树）。
2. **新单元 `FTrackPair`**（配对转向比约束；`CirrovaContainerUnits.h/.cpp`）：
   - 端口：`LEFT_DRIVE=0`（Rotational1D Bidirectional）、`RIGHT_DRIVE=1`（Rotational1D Bidirectional）、`LEFT_RATIO=2`（SignalScalar Input）、`RIGHT_RATIO=3`（SignalScalar Input）；
   - `RotationalCoupling`：`MakeDisconnected()`（左右履带不刚性耦合，各自通过边连接自己的 `FTrack` 驱动端口形成独立旋转岛）；
   - `RotationalConstraints`：返回新约束 `FRotationalConstraint::VelocityRatio(LEFT_DRIVE, RIGHT_DRIVE, CoeffA = -RightRatioSignal, CoeffB = +LeftRatioSignal)`，表达 `LeftRatio·ω_right - RightRatio·ω_left = 0`；系数从信号端口上下文读取并钳制到 `[-1,1]`，负比合法（支持原地转向）；非有限输入或两系数绝对值均 `<0.05` 时回退为 `1,1` 并计数（`TrackRatioFallbackCount`）；`MaxTorque = 0` 表示无界等式行（复用 `MOD-6` 隐式求解的等式约束集/PGS 等式行处理），CORE 测试覆盖符号与惯性守恒。
   - **为何不用差速器**：Jolt 履带不是开路差速约束，左右履带需要独立速度与任意转向比（含原地反向）；`VelocityRatio` 行直接表达速度比例并保留两自由度差异，避免开式平均速度约束把转向锁死。
3. **容器约束扩展**：
   - `FRotationalConstraint::EKind` 增加 `VelocityRatio`，字段 `PortA/PortB/CoeffA/CoeffB/MaxTorque`（纯 POD，校验由节点构造器/编译器进行）；
   - `CirrovaContainerSolver1D::BuildConstraintRow` 支持 `VelocityRatio`：从 `FUnitContext` 读取系数信号，映射两端端口到所属 `FBody`（`AddTerm(Terms, Bodies, PortBody, PortA, CoeffA)` 等），生成等式/有界行；`Bodies` 为 `FTrackPair` 两个端口各自所属的履带体；等式行在 `MOD-6` 隐式求解启用时进入 KKT 等式集，未启用时作为普通无界约束行由 PGS 求解；
   - 容器编译器/图校验：`EDomain` 不变；`FTrackPair` 端口可连接 `FTrack` 驱动端口，边容量按声明；端口方向 `Bidirectional`/`SignalScalar` 匹配；无新增域。
4. **拓扑构建**（`CirrovaVehicleComponent.cpp::BuildRuntime` 的履带分支；先硬编码配置，不依赖资产）：
   - 每条履带：创建 `FTrack` 单元节点；为该履带的每个轮创建/复用现有轮节点（`FWheel` 及其轮轴端口、安装轨迹挂点等），将轮 `ShaftPort` 连接到对应 `FTrack` 的 `WHEEL_PORT(i)`（`Graph.Connect`）；`FTrack` 制动信号端口由运行时 `WriteSignal` 写入；驱动端口连接 `FTrackPair` 对应端口；
   - 传动链：履带模式**不创建** `FEngine/FMotor/FClutch/FGearbox` 容器节点，也不建立齿轮箱输出到差速器/轴的边；发动机与变速箱状态由 `FCirrovaTrackedDrivetrainRuntime` 的纯模型管理，其配置仍复用组件字段与 `FCirrovaDrivetrainRuntime` 状态机逻辑（抽为共享纯函数）；扭矩由运行时向 `FTrackPair` 的左右驱动端口注入（信号端口写入左右履带比）。发动机扭矩曲线/怠速/制动/限速复用 `CirrovaEngine` 抽出的纯函数，保证与轮式容器单元同一公式来源。
   - 旋转端口记录：把两履带 `DRIVE_PORT` 加入 `Runtime.RotationStatePorts`（稳定键 `Track.<StableId>`），轮端口仍通过现有轮 StableId 记录/读取；轮 `ShaftPort` 保持映射到 `WheelRuntime.ShaftPort`，用于轮胎约束回注/轮状态读取；
   - 履带轮位置/挂载仍走现有 `FChassis` 空间挂点与 `FWheel` 安装端口（`MountLocation` 不变），悬挂/接触/视觉绑定沿用轮配置与事件系统。
5. **共享轮端 DOF 的 Chaos 轮胎约束扩展（关键正确性点）**：
   - 普通轮式车轮轮端惯量各不相同，`FCirrovaWheelFrictionConstraints` 目前每槽位维护独立 `LocalOmega` 并把 `WheelInverseMass = R²/J` 消元进纵向约束；履带同一条履带的多轮共享同一个旋转 DOF（`ω_wheel_i = ratio_i·ω_track`），若每个轮约束各自独立消元同一履带惯量会重复计数、导致打滑/锁止错误。
   - **扩展为 DOF 组（DOF Group）**：`FCirrovaWheelFrictionSettings` 增加 `GroupId`（同载具内按 `GroupKey` 稳定 ID，普通轮 = 自己的唯一组）、`GroupRatio`（轮角速度/组参考角速度；普通轮 = 1；履带轮 = `r_driven / r_wheel`）、`GroupInertiaKgCm2`（组参考自由度等效惯量，kg·cm²；履带取 `FSimulator::EffectiveInertia(DrivePort)`（kg·m²）×10⁴；普通轮 = `Wheel.EffectiveInertia`）、`bGroupOwnsBrake`（制动行归属槽位，普通轮 = 自身；履带 = 组内指定槽位，容量 = `BrakeInput × MaxBrakeTorque`，其他槽位容量 0）；
   - 容器槽位维护共享 `FGroupSlot { GroupId, GroupOmega, GroupInertia, AccumulatedBrakeAngularImpulse, MaxBrakeAngularImpulse, bGroupHeld }`，并引用组内各轮行的累计冲量（索引由 `GroupId` 映射，槽位析构/重绑时清理）；`ApplyVelocityConstraints` 在容器层按确定顺序先处理组内各轮纵向行（每个纵向冲量同时更新底盘求解体与 `GroupOmega`：`Δω_group = -Δλ·R_i·ratio_i / GroupInertia`；轮角速度 = `ratio_i·GroupOmega`；轮胎反作用角冲量 = `-λ·R_i·ratio_i` 折算到组参考），再处理侧向行与组制动行（容量在组参考上，边界 `BrakeTorque × dt`）；每轮摩擦椭圆界/累计界保持按轮独立；普通组大小 1 时公式退化为现有实现（回归数值一致）；
   - `ReadTireConstraint` 输出：每轮 `WheelAngularImpulse` 为作用在该轮的轮胎/制动冲量（遥测/轮力矩），另输出组净角冲量换算成组驱动端口扭矩，由 `ReadTireConstraint`/`FinishVehicle` 写入 `FTrack` 驱动端口一次（普通轮组等价写各轮轴端口）；`GroupOmega` 写回各轮 `Wheel.Omega = ratio·GroupOmega`，确保 `FinishVehicle` 轮角/表面速度与 1D 容器一致；
   - 轮胎约束的组内多轮耦合在 Chaos 速度迭代内与底盘/地面显式更新同步：使用与现有容器相同的 `FSolverBody` 访问，不再独立求解每个轮；生命周期/禁用/粒子上/下活动沿用槽位管理；`ApplyGroundReaction`/`bWheelLocked`（组任意轮锁止观测按组 omega 判定并按轮输出）保持一致语义。
   - 回退路径（约束不可用）：不使用 Chaos 组，轮角速度来自 1D 容器比例耦合；`FTrack` 制动摩擦行 + `FWheel`/轮胎显式力按现有子步求解；输出标志 `bTireConstraintCoupling=false`。
6. **履带传动运行时**：
   - 新增纯模型 `CirrovaEngineTracked.h/.cpp`：`FCirrovaTrackedDrivetrainSettings`（复用传动配置）、`ComputeTrackWheelOmega`、`ComputeTrackedEngineOmega`、`ComputeTransmissionTorque`、`ComputeTrackTorque`、`PassesTorqueMaxOmegaGate`、`ComputeDefaultTrackRatios` 等纯函数；
   - `FCirrovaTrackedDrivetrainRuntime`（PT 私有）：
     - 每物理步开始：读取两条履带驱动端口角速度（容器 `ReadOmega`）；根据当前传动状态（`FCirrovaDrivetrainRuntime::UpdateState` 的复用/适配，履带模式复用挡位/自动换挡/效率/倒挡状态机）与 `bEngineEnabled`/离合输入更新发动机角速度（接合：最快履带带符号速度 × 档位齿比 × 履带差速比；断油/断开：按发动机模型自由衰减/怠速/限速）；
     - 施加发动机/传动扭矩：每 1D 子步前（`ApplyDrivetrainStepTorques` 的履带分支）按 `TransmissionTorque × track.DifferentialRatio × sideRatio` 向两履带驱动端口 `AddTorque`，并应用 Jolt 式最大轮速门控（`trackOmega * trackMaxOmega < 0` 或 `|trackOmega| < |trackMaxOmega|`；`trackMaxOmega = engineOmega / (gearRatio × diffRatio × sideRatio)`，`sideRatio` 非零由清洗保证，`|trackOmega| < |trackMaxOmega| × 1.001` 的 1.001 数值余量与 Jolt 一致）；
     - 履带角阻尼：`TorqueDamp = -Damping × J_track_reflected × ω_track`；`J_track_reflected = EffectiveInertia(drivePort)` 每步求解前刷新（非有限清零），在 `ApplyDrivetrainStepTorques` 同一固定顺序中于 1D 求解前注入；
     - 制动：约束路径写 Chaos 组制动容量并令 `FTrack` 制动信号=0；回退路径写 `FTrack` 制动信号（现有 `WriteBrakeSignals` 模式扩展履带）；
     - 转向：将解析后的 `LeftTrackRatio/RightTrackRatio` 写入 `FTrackPair` 信号端口（`WriteSignal`），比例约束行每步读取；同时把相位/计时器/发动机角速度存于运行时状态供输出与状态记录；
     - 轮状态：每步以最终端口载荷刷新 `Wheel.Omega`（约束路径由 `GroupOmega × ratio_i` 写回，回退路径由 1D 比例耦合给出），并刷新 `Wheel.SurfaceSpeed`/滑移/轮角累积；`WheelTorque` 遥测沿用各轮净力矩。
7. **与现有系统的兼容**：
   - 履带模式复用轮悬挂/接触/轮胎配置（每轮可配不同半径、摩擦、悬挂）、事件（触地/滑移/锁底/锁止）、视觉绑定、受损/重建迁移（按轮 StableId）与模块系统（风阻/推进器等不受影响）；
   - 履带拓扑同样由端口图编译计划承载，支持 `TryRebuildTopology`/`TryApplyParts` 如现有轮式（轮启用/禁用需按履带重算比例耦合：禁用轮不接收扭矩但履带仍可转动，禁用轮接触不参与；变更后重新编译拓扑/设置；验收至少支持禁用后重建与状态迁移）；
   - 输出/遥测（只追加）：
     - 载具输出新增 `Tracks` 数组：`StableId、Side、Omega（rad/s）、SurfaceSpeedMps、BrakeTorqueCapacity、BrakeSignal、GroundedWheelCount、WheelCount、RatioInput`；
     - 遥测 `FCirrovaTrackTelemetry`（`EngineRPM/扭矩/挡位` 沿用现有载具遥测字段；`bTrackedVehicle` 标志）；
     - 诊断：履带约束行数、组求解回退计数；
   - 状态记录（`MOD-8`）：履带驱动端口 omega 走 `RotationStatePorts`（新增 `Track.<StableId>` 类型/记录），`FCirrovaTrackedDrivetrainRuntime` 的发动机 omega、传动状态机、左右比、制动信号、已应用模式；重演/保存恢复一致；
   - 版本控制：`bTrackedVehicle` 为显式新配置，版本 1/2 均可使用；不改变轮式路径任何默认值。共享 DOF 组扩展对普通轮为组大小 1，必须保持既有场景数值一致（回归 T0-T82 全部）。

### 5.4 测试

见 `03`：T104（直线/差速转向/原地转向/反向）、T105（制动按轮胎摩擦共享、左右比同步惯性守恒、传动门控）、T106（状态保存恢复与重演一致）、CORE 履带纯模型/比例约束/组求解退化。

---

## 6. GAP-6 摩托车倾角辅助

对应矩阵 E2；对应 Jolt `MotorcycleController`（Jolt 自身标注仍为实验性），在 Cirrova 中作为载具级可配置辅助运行态，不引入新控制器类层次。

### 6.1 配置

`FCirrovaLeanAssistConfig`（`FCirrovaVehicleConfig.h` / 组件属性，仅 `bEnabled=true` 时生效）：

| 字段 | 默认（启用后） | 范围/校验 | 对应 Jolt 参数 |
|---|---|---|---|
| `bool bEnabled` | false | — | 控制器启用/禁用 |
| `bool bEnableLeanController` | true | — | `EnableLeanController` |
| `float MaxLeanAngleDeg` | 45.0 | `(0, 89]` | `mMaxLeanAngle` |
| `float LeanSpringConstant` | 5000.0 | ≥0，N·m/rad | `mLeanSpringConstant` |
| `float LeanSpringDamping` | 1000.0 | ≥0，N·m·s/rad | `mLeanSpringDamping` |
| `float LeanSpringIntegrationCoefficient` | 0.0 | ≥0，N·m/(rad·s) | `mLeanSpringIntegrationCoefficient` |
| `float LeanSpringIntegrationCoefficientDecay` | 4.0 | ≥0，1/s | 同名 Decay |
| `float LeanSmoothingFactor` | 0.8 | [0,1] | `mLeanSmoothingFactor`（每步因子，兼容） |
| `float LeanSmoothingTimeConstant` | 0.0 | ≥0，s；>0 时用指数平滑（按实际 dt 换算）替代因子（现代扩展） | 无 |
| `bool bEnableLeanSteeringLimit` | true | — | `EnableLeanSteeringLimit` |
| `float LeanSteeringLimitSafety` | 1.0 | (0,1]，限幅安全倍率（1 = 不额外收紧） | 无（现代扩展） |
| `float MaxLeanAssistTorqueNm` | 0.0 | 0=不限制；>0 钳制总辅助力矩（安全） | 无（现代扩展） |
| `float LeanWheelBaseOverrideCm` | 0.0 | 0=由轮挂点测量 | 无 |

校验：有限、范围；`bEnabled=false` 时该配置不进入运行态路径（零开销）。启用需至少 2 个轮（或配置 `LeanWheelBaseOverrideCm>0` 且至少 1 轮），否则构建期报错。

### 6.2 纯模型（`CirrovaEngineMotorcycle.h/.cpp`）

所有函数无 UE 类型，SI 单位，明确处理零/非有限：

1. **世界/车体轴**：`u = rotate(q, localUp)`、`f = rotate(q, localForward)`；`W = worldUp`（`GAP-1`）；`g = |G_eff|`。
2. **目标倾角** `ComputeLeanTarget`：
   - 输入每轮：`bInContact`、接触法线（世界）、上一物理步悬挂法向冲量 `λ_susp`（N·s；按 `NormalLoadN × dt` 从法向载荷换算，约束/回退路径同源）、上一物理步侧向轮胎冲量 `λ_lat`（N·s，带符号；取上一步记录的 `LateralImpulse` 换算 `×0.01`，不除以窗口）、接触侧向方向；
   - 原始目标向量 `Raw = Σ_i [ n_i·λ_susp_i + lateral_i·λ_lat_i ]`（对应 Jolt `contactNormal·SuspensionLambda + contactLateral·LateralLambda`）；无非有限值；若无接触或 `|Raw| < 1e-6` 时 `Raw = W`；
   - 归一化 `RawN = normalize(Raw, W)`；
   - 平滑：若 `LeanSmoothingTimeConstant>0`，`s = exp(-dt / tau)`（`s = 1` 时不变）；否则用 `s = clamp(LeanSmoothingFactor,0,1)`；`Target = normalize(s·PrevTarget + (1-s)·RawN, W)`（Jolt 原始平滑公式；旧状态从 `W` 开始，重建/复位时重置为 `W`）；
   - 去除前进方向分量：`Target -= f·dot(Target,f)`；归一化；
   - 最大倾角钳制：以 `f` 为轴，将 `W` 的侧向分量与 `Target` 比较；计算有符号角 `φ = atan2(dot(cross(W_adj, Target), f), dot(W_adj, Target))`（`W_adj = normalize(W - f·dot(W,f), W)`）；若 `|φ| > maxLean`，`Target = rotate(W_adj, f, sign(φ)·maxLean)`；`φ` 非有限或 `|φ|` 近 0 时取 `W_adj`；避免 Jolt `Sign(0)` 与 `Acos` 域外数值问题。
3. **倾角误差**：`d = atan2(dot(cross(u, Target), f), dot(u, Target))`（从当前车体 Up 到目标倾角绕前进轴的带符号角；当 `dot` 与 `cross` 均近 0 时取 0，保证有限）；`ddt = dot(ω, f)`（当前绕前进轴角速度）。
4. **积分项**：每物理步（控制器启用时，非有限或 dt≤0 不更新）按固定顺序执行：先 `Integral += d · dt`，再若求解阶段“并非全部轮接地/载荷>0”按 Jolt 语义衰减，明确采用帧率无关形式 `Integral *= exp(-decay·dt)`（版本 1 不存在此功能，无兼容负担；与 Jolt `max(0, 1 - decay·dt)` 一阶近似的差异在 CORE 记录容差）；总辅助力矩 `τ_total = K_s·d - K_d·ddt + K_i·Integral`（N·m；系数对应表）；`MaxLeanAssistTorqueNm>0` 时钳制 `|τ_total|`；非有限→0；
   - Jolt 的 `AppliedImpulse` 是单步内多次求解去重；Cirrova 每步一次施加，仍保存 `AppliedImpulse` 状态（`τ_total·dt`）并在状态记录中保留；同一步如因回退子步/多次求解被再次调用，则以 `delta = J_total - AppliedImpulse` 更新，避免重复施加。
5. **辅助冲量应用**（在 `PrepareVehicle` 接触/支撑载荷解析之后、显式力施加阶段）：
   - 条件：`bEnableLeanController`、全部轮接地且 `NormalLoad>0`（对应 Jolt `all_in_contact && suspensionLambda>0`）；否则不施加辅助冲量，只按衰减积分；
   - 角冲量 `J_ang = τ_total·dt` 沿 `f` 施加于质心；由适配层 `AddAngularImpulse` 前后读取角速度差 `Δω`（Chaos 求解体已按惯性张量处理角冲量），线性补偿：
     `linear_accel = Σ_i [ λ_susp_i · (Δω × r_i) ]`（`r_i = 接触点 − 质心`，λ 权重同目标计算）；
     `J_lin = - linear_accel / (Σ λ_susp_i · inv_mass)`（Jolt `-linear_acceleration/(total_lambda*inv_mass)`）；分母近 0/非有限时不施加线性补偿并标记降级；
   - 通过适配层 `AddAngularImpulse/AddImpulse` 接口提交（引擎若无原生冲量接口，由适配层在本物理步内以冲量等效的力/力矩与步长换算提交，上层语义不变）；不直接改粒子速度；不产生接触/悬挂载荷之外的 KS 残留；
   - 线性/角冲量限制（可选安全）：非有限丢弃、累计不超过 `MaxLeanAssistTorqueNm` 对应上限。
6. **倾角限转向** `ComputeLeanSteeringLimitRad`（纯函数）：
   - `ω_base = 轴距 L(m) × tan(MaxLean) × g`；`cos_caster = clamp(dot(steeringAxisLocal, localUp), 0, 1)`（来自 `GAP-3` 的转向轴/局部 Up；默认 1）；
   - 当 `speedMps² > 1e-6` 且 `cos_caster > 1e-6`：`max_steer = asin(clamp(ω_base / (speedMps² · cos_caster) · LeanSteeringLimitSafety, -1, 1))`；否则 `max_steer = π/2`（不额外限制）；
   - 轴距优先 `LeanWheelBaseOverrideCm`，否则由轮挂点沿本地前向的 `max-min`（与 Jolt `GetWheelBase` 同思路，使用轮心挂点 X 投影，若力点模式未来可扩展）；无效/非正时禁用限幅；
   - 在 `UpdateWheelSteering` 中对每个可转向轮：先按既有几何/车速曲线/速率计算目标角 `SteeringTargetRad`；若倾角辅助启用且 `bEnableLeanSteeringLimit`，将目标角幅值钳制到 `min(MaxWheelAngle, max_steer)`（逐轮 cos_caster 不同）；随后仍走既有速率限制/回正逻辑；旧兼容模式 `bUsePerWheelSteeringState=false`：在 `SteeringAngleRad` 参考角上先应用限幅，再走旧 Ackermann/分配（保证不绕过）。
7. **轮距/轴距**：轴距按各轮挂点本地前向（`MountLocation.X`）投影的极小/极大值差计算（与 Jolt `GetWheelBase` 使用 `LocalForward` 一致，不使用外倾/前束后的轮基）；轮距字段保留用于调试/扩展。

### 6.3 运行时接入与顺序（每物理步）

1. 步首（`PrepareVehicle` 起始，参数清洗和传动/转向更新之前）：
   - 若 `bEnabled` 且控制器启用：用上一物理步已缓存的轮接触信息/冲量计算 `Raw` 并更新 `TargetLean`、积分项（积分更新条件见上；无接触时 `Target` 趋向世界 Up）；写入 `Wheel/Vehicle` 状态；
   - 若禁用：`TargetLean = WorldUp`，`Integral = 0`（Jolt 禁用时重置）；切换启停不保留旧倾角目标。
2. 转向：`UpdateWheelSteering` 中使用 `TargetLean`/当前车速/有效重力计算限幅并钳制目标（`§6.2.6`）。
3. 接触/悬挂/载荷解析之后、显式力/模块命令施加之前：
   - 记录每轮 `λ_susp = NormalLoadN × dt`（与 `GAP-2` 接触采样同帧的法向载荷换算）与 `λ_lat`（上一物理步侧向冲量换算的 N·s，规则同 §6.2）；
   - 满足全轮接地门控时计算/施加角度与线性辅助冲量（`§6.2.5`），写入输出 `LeanAssistTorqueNm/LeanTargetAngleDeg/LeanActive`；不满足时只衰减积分并输出 `LeanActive=false`。
4. 后续 1D 求解、轮胎约束、输出/事件、状态记录顺序不变；`MOD-8` 记录 `TargetLean`、`LeanIntegral`、`AppliedImpulse`、`bLeanActive` 与所需轮接触/冲量数据（轮状态已记录）。
5. 辅助与 `MOD-3` 俯仰/侧倾约束共存：约束限制物理车体在最大俯仰/侧倾内；倾角辅助的目标倾角不超过 `MaxLeanAngle`；若两者同时启用且数值冲突（例如 MaxPitchRollAngle < MaxLeanAngle），以物理约束限制实际姿态、辅助按实际姿态误差计算，不额外关停；文档注明调参关系。

### 6.4 遥测、调试与测试

- 输出追加：`FCirrovaVehicleOutput`/遥测 `bLeanAssistEnabled`、`LeanTargetAngleDeg`（目标相对于世界 Up 的带符号角）、`LeanCurrentAngleDeg`、`LeanAssistTorqueNm`、`bLeanSteeringLimited`、`LeanIntegral`；不影响旧字段。
- 调试绘制（`H3`）：车体当前位置绘制世界 Up、目标倾角向量、当前车体 Up、辅助力矩箭头（仅开发构建）。
- 编辑态配置与状态：`bEnabled` 关闭时所有输出为 0/默认；`bEnableLeanController=false` 时仍可限转向但无倾角辅助；`bEnableLeanSteeringLimit=false` 时不限幅。
- 测试：T107（无输入静止/行驶轻微扰动下启用保持直立、关闭时按物理倾倒；目标倾角与最大倾角钳制；积分衰减）、T108（高速转向限幅随速度变化；前叉角 cos_caster；关闭限幅恢复满舵）、T109（状态保存/恢复后倾角辅助轨迹一致）、CORE（公式边界：零速/零重力/NaN/`atan2` 符号、积分衰减、线性补偿零权重）。

### 6.5 与 Jolt 的有意差异

1. 用 `atan2` 表达带符号角，去除 Jolt `Sign(0)`/`Acos` 域外风险；`SmoothingTimeConstant` 提供帧率无关选项。
2. 积分衰减采用指数形式（`exp(-decay·dt)`），与 Jolt 一阶近似在 dt 小量下一致；旧 `LeanSmoothingFactor` 兼容保留。
3. 辅助冲量经由适配层冲量接口在 `PrepareVehicle` 固定阶段提交，不直接改粒子/不依赖求解器内部 lambda；目标数据来自上一物理步接触输出（与 Jolt 的上一帧 lambda 语义一致）。
4. 倾角限转向作为现有 `UpdateWheelSteering` 的逐轮最终钳制实现，保留现有 Ackermann/车速曲线/回正/速率状态机，而不是替换整套转向逻辑。
