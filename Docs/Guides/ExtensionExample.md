# Cirrova 扩展示例：轴驱动泵、水箱账本与 GT 行为

本文以 `CirrovaTests` 中的“轴驱动泵 + 调速器 + 水箱/取水”示例说明 Cirrova 的扩展方式，依据 `Source/CirrovaTests/Private/CirrovaTestPumpExample.h/.cpp`、`CirrovaTestGameplayBehaviors.h`、`CirrovaTestScenarioPumpResource.cpp` 以及 M5/M6/M8 证据整理。示例位于测试扩展作用域，**未固化进 Cirrova 内核、`CirrovaModules` 内置模块或原车资产**；项目自己的扩展应复用同一模式，而不是修改内核或原资产（见 M6 Evidence “示例作用域”与“与 M7/M8 的衔接”）。

> 适用边界：本文中的泵、调速器、预算占用模块、水箱账本和管理行为都是 `CirrovaTests/Private` 内的扩展示例。未提供面向使用者的 `.uasset` 示例；真实音频/渲染、联网结算、存档恢复、多车/性能测试仍未验证（见文末“未验证边界”）。

## 1. 注册模块类型

### 1.1 注册入口与描述符

模块类型由 `FCirrovaModuleTypeDescriptor` 声明，并通过 `FCirrovaModuleRegistry::Register(const FCirrovaModuleTypeDescriptor&, FCirrovaModuleFactory)` 注册；`FCirrovaModuleFactory` 签名为：

```cpp
using FCirrovaModuleFactory = TFunction<
    TUniquePtr<FCirrovaModuleExecutor>(const FCirrovaModuleConfig&)
>;
```

描述符字段（`CirrovaModuleRegistry.h`）：

- `TypeId`、`GraphTypeId`、`ExecutionClass`
- `Ports`：`TArray<FCirrovaPortSchema>`，含 `Domain`、`Direction`、`MaxConnections`、`Name`
- `Modes`：`TArray<FCirrovaModeSchema>`，含 `ModeId`、`Priority`、`ClassMask`、`RequiredCapabilities`、`RequiredPorts`、`ForbiddenPorts`
- `Parameters`：`TArray<FCirrovaParameterSchema>`，当前 `Type` 仅 `ECirrovaParameterType::Float`，含 `DefaultValue`、`MinValue`、`MaxValue`、`bExclusiveMin`、`bExclusiveMax`、`Unit`、`Description`
- `Outputs`：`TArray<FCirrovaModuleOutputSchema>`，声明键、采样阶段、单位、连续性与连接依赖

`RegisterTestPumpExampleModules()`（`CirrovaTestPumpExample.cpp:768`）是幂等注册入口：对每个类型先检查 `Registry.IsRegistered(...)`，已注册则跳过；工厂只在参数校验通过后创建执行器。项目扩展可照此在自己模块启动时注册。

示例注册的三个类型：

| TypeId | GraphTypeId | 执行类别 | 端口（按声明顺序） | 模式 | 参数 schema | 工厂行为 |
| :--- | :---: | :--- | :--- | :--- | :--- | :--- |
| `Pump` | `9101` | `Effector` | 0 `Trigger`（`SignalScalar`，Input，容量 1）；1 `Shaft`（`Rotational1D`，Input，容量 1） | `ModeId=1`、`Priority=0`、`ClassMask=Drivetrain1D + Effector`、`RequiredCapabilities=Drivetrain1D`、`RequiredPorts={0,1}` | `DisplacementM3PerRev`（默认 `5e-5`，范围 `1e-9..1e3`，`m^3/rev`）；`PressureDeltaPa`（默认 `100000`，`0..1e9`，`Pa`）；`VolumetricEfficiency`（默认 `1`，`(0,1]`，`bExclusiveMin=true`）；`MechanicalEfficiency`（默认 `1`，`(0,1]`，`bExclusiveMin=true`）；`MinActiveOmegaRadPerSec`（默认 `1e-3`，`0..1e3`，`rad/s`） | `ReadPumpParams(Config)` → `ValidateParams(Params)`，失败返回空；成功 `MakeUnique<FPumpModule>(Config, Params)` |
| `PumpGovernor` | `9102` | `Effector` | 0 `Trigger`（`SignalScalar`，Input）；1 `Shaft`（`Rotational1D`，Input） | 同上，`RequiredPorts={1}`，`RequiredCapabilities=Drivetrain1D` | `TargetOmegaRadPerSec`（默认 `125.663706`，`-10000..10000`，`rad/s`）；`MaxTorqueNm`（默认 `100`，`0..1e5`）；`ProportionalGain`（默认 `20`，`0..1000`）；`IntegralGain`（默认 `5`，`0..1000`） | `MakeUnique<FPumpGovernorModule>(Config)` |
| `PumpBudgetHog` | `9103` | `Effector` | 同上 | 同上，`RequiredPorts={1}` | 无参数 | `MakeUnique<FPumpBudgetHogModule>()` |

要点：

- 泵使用真实连接轴端口 `Shaft` 和 `FCirrovaModuleContext::Shafts`/`ShaftOmegaRad`，**不使用 `EngineRPM`** 代替轴速。
- 模式要求宿主能力 `CirrovaHostCapability::Drivetrain1D`；能力位由宿主/注册表统一提供（`FCirrovaModuleRegistry::GetHostCapabilities()`，默认包含 `Drivetrain1D`）。缺少该能力的拓扑/模块会被明确诊断或模式解析失败。
- 效率参数利用 `bExclusiveMin` 表达 `(0,1]`：`0` 被拒绝，`1` 被允许。非有限值、越界值、未知键由注册表校验拒绝（测试 `T135`）。
- **纯 GT 行为不需要物理执行器或空物理节点**：`UTestPumpTankManagerBehavior` 使用 `TargetModuleType = PumpTankManagerScope`、`TargetModuleStableId = 0`、`bRequiresPhysicsModule = false`、`RequiredCapabilities = 0`，不注册执行器、不生成容器节点/端口/边。M5 `T132` 与 M6 `T139` 均验证纯 GT 行为不改变容器拓扑计数。

## 2. 模块物理与 GT 输出

### 2.1 执行器虚接口

`FCirrovaModuleExecutor`（`CirrovaModule.h`）的核心虚函数签名：

```cpp
virtual void PreSolve(
    const FCirrovaModuleContext& Context,
    FCirrovaCommandBuffer& Commands) = 0;

virtual void OnPhysicsSubstep(
    const FCirrovaModuleSubstepContext& Context);

virtual void SamplePostSolveOutputs(
    FCirrovaModuleContext& Context,
    TArray<FCirrovaModuleOutputValue>& Out);
```

另有 `Reset()`、`GetOutputDeclarations(...)`、`GetOutputValues(...)`、`GetAnimationState(...)`、`IsStatePersistent()`、`SavePersistentState(...)`、`LoadPersistentState(...)`、`GetDebugString()` 等可选接口。`SamplePostSolveOutputs` 的默认实现回退到 `GetOutputValues`。

上下文要点：

- `FCirrovaModuleContext`：`DeltaTime`、`ModuleIndex`、`TriggerLevel`/`bTriggered`、`HostCapabilities`、`bShaftConnected`、`ShaftOmegaRad`、`Shafts`（命名端口样本，含 `Slot`/`Name`/`OmegaRad`/`bConnected`）、`bIsResimulating` 等。
- `FCirrovaModuleSubstepContext`（M6 新增）：`DeltaTime`、`ModuleIndex`、`ShaftPortName`、`ShaftSlot`、`bShaftConnected`、`ShaftOmegaRad`、`bLoadApplied`、`bHostCapable`。宿主在约束主路径与回退子步求解后各调用一次 `OnPhysicsSubstep`（`CirrovaVehicleAsync.cpp` 的 `NotifyEffectorsPhysicsSubstep`），因此泵按**每个物理子步的真实有效转角**累计，而不是用步后轴速乘整步或 GT 插值。

### 2.2 命令缓冲与接纳回执

`FCirrovaCommandBuffer`（`CirrovaCommandBuffer.h`）：

- `AddShaftTorqueChecked(TorqueNm, SourceModule, TargetShaftSlot)` 返回 `FCirrovaCommandReceipt`：
  - `bAccepted`
  - `bBudgetExceeded`（与力命令共享预算，`Forces.Num() + ShaftTorques.Num() >= Budget` 时拒绝）
  - `bRejectedInvalidInput`（非有限、近零扭矩、负目标槽）
  - `CommandIndex`（接纳后的数组索引，未接纳为 `INDEX_NONE`）
- `AddShaftTorque(...)` / `AddShaftTorqueAt(...)` 保留旧入口，返回是否接纳；`AddForceChecked(...)` 提供相同回执语义，`AddForce(...)` 保留旧语义。
- `SetBudget(...)`、`GetBudget()`、`IsOverBudget()`、`Reset()`；默认预算 `256`。

泵的 `PreSolve` 用回执决定是否把本步视为“负载已提交”：`bLoadTorqueValid = Receipt.bAccepted`、`LastLoadTorqueNm = Receipt.bAccepted ? Torque : 0.0f`。被预算拒绝时不会产水。`T135` 覆盖预算 `1` 的首次接纳/第二次 `bBudgetExceeded`、零扭矩/NaN/负目标槽 `bRejectedInvalidInput`，以及旧 `AddShaftTorque` 布尔语义。

### 2.3 泵公式、物理策略与单位

`CirrovaTestPump::FPumpParams` 字段：`DisplacementM3PerRev`、`PressureDeltaPa`、`VolumetricEfficiency`、`MechanicalEfficiency`。示例公式（SI）：

- 负载扭矩：`−Δp·D/(2π·ηm)`，实现 `LoadTorqueNm(Params)`。
- 有效转角对应体积：`ηv·D·Δθ/(2π)`，实现 `EffectiveVolumeM3(Params, DeltaThetaRad)`。
- 立方米转升：`m³ × 1000`，实现 `CubicMetersToLiters`。

`ValidateParams` 拒绝：非有限或非正排量、非有限或负压差、效率非有限或 `<=0` 或 `>1`。

`FPumpModule` 行为：

- `PreSolve`：要求宿主具备 `Drivetrain1D`、`bTriggered`、轴已连接、轴速有限且大于 `MinActiveOmegaRadPerSec`。压差为零（名义负载近零）时不提交命令，但记录 `bStepZeroLoad=true`、`bLoadTorqueValid=true`，正向有效转动仍可产水。否则执行临界停转有界单向策略：`Factor = Clamp((ShaftOmega - MinActiveOmega)/(2.0 - MinActiveOmega), 0, 1)`（`PumpStallRampOmegaRadPerSec = 2.0`），`Torque = NominalLoad * Factor`；极接近停转时低于 `1e-6 N·m` 视为零负载。反向/停转不提交负载，避免阻力矩反向驱动轴。
- `OnPhysicsSubstep`：累计 `CumulativeShaftAngleRad += Omega * DeltaTime`；仅当宿主能力、正向轴速、连接有效且 `(bLoadApplied || (bStepZeroLoad && bLoadTorqueValid))` 时计为有效抽水；计算 `DeltaTheta = Omega * DeltaTime`、`DeltaVolume = ηv·D·DeltaTheta/(2π)`；用 `double` 中间累加 `EffectiveAngleRad`、`CumulativeVolumeM3`、`PendingStepVolumeM3`，拒绝非有限或负增量。
- `SamplePostSolveOutputs`：把 `PendingStepVolumeM3` 交给 `LastStepVolumeM3` 并清零，计算 `FlowM3PerSec = LastStepVolumeM3 / DeltaTime`；机械功率有效条件为有效抽水且负载/轴速有效，`MechanicalPowerW = -LastLoadTorqueNm * LastSubstepOmegaRad`；随后输出值。二次采样不会重复累计。

### 2.4 输出 schema（9 项）

`AddPumpOutputSchemas` 声明全部 `bContinuous=true`：

| 输出键 | 采样阶段 | 单位 | 需连接 | 语义（源码摘要） |
| :--- | :--- | :--- | :---: | :--- |
| `ShaftOmegaRadPerSec` | `PostSolveResult` | `RadiansPerSecond` | 是 | 求解后实际轴角速度（取最后一个子步步后值） |
| `CumulativeShaftAngleRad` | `PostSolveResult` | `Radians` | 是 | 按逐子步步后轴速累计的轴转角（连续不环绕） |
| `EffectiveAngleRad` | `PostSolveResult` | `Radians` | 是 | 有效抽水转角累计；仅计入正向且负载被宿主接纳的子步 |
| `StepProducedVolumeM3` | `PostSolveResult` | `CubicMeters` | 是 | 本物理步逐子步累计有效排量（步后归零） |
| `CumulativeVolumeM3` | `PostSolveResult` | `CubicMeters` | 是 | 模块生命周期累计有效排量 |
| `FlowM3PerSec` | `PostSolveResult` | `CubicMetersPerSecond` | 是 | 本物理步有效流量（步排量 / 步长） |
| `LoadTorqueNm` | `PreSolveInput` | `NewtonMeters` | 是 | 本步提交的负载扭矩命令（接近停转按正向轴速有界衰减） |
| `MechanicalPowerW` | `PostSolveResult` | `Watts` | 是 | 本步泵吸收机械功率（`-LoadTorqueNm × 步后轴速`） |
| `Active` | `PostSolveResult` | `Bool` | 否 | 最后一个物理子步是否处于正向有效抽水状态 |

`T135` 用两次不同轴速子步（`100 rad/s × 1/120 s` 与 `200 rad/s × 1/120 s`）验证累计体积为 `5e-5 × (100/120 + 200/120) / (2π)` ≈ `1.9894e-5 m³`，明确不等于“步后轴速 `200 ×` 整步 `1/60`”的错误值；同时验证 `LoadTorqueNm ≈ -0.7957747 N·m`（`PreSolveInput`）、`MechanicalPowerW ≈ 159.1549 W`、二次采样归零等。无宿主能力、命令被拒、反转、停泵、步后越过零轴速均不累计排量；零压差无负载工况仍按正向有效行程排量且负载输出为有效 `0`。

### 2.5 调速器与预算占用模块

- `FPumpGovernorModule`：`PreSolve` 要求轴已连接、轴速有限且宿主具备 `Drivetrain1D`；对 `TargetOmegaRadPerSec - ShaftOmegaRad` 做 PI（条件积分抗饱和，积分限幅 `MaxTorqueNm / IntegralGain`），输出钳制到 `[-MaxTorqueNm, MaxTorqueNm]`，通过 `AddShaftTorqueChecked` 提交；`Reset` 清零积分。默认目标 `125.663706 rad/s`（约 1200 RPM）。
- `FPumpBudgetHogModule`：在 `PreSolve` 连续提交 `1e-6 N·m` 轴扭矩直到命令预算耗尽/超预算，用于验证“泵轴仍旋转但泵负载命令被拒时不得产水”（`T138`）。

## 3. 行为模板

### 3.1 契约与生命周期

`UCirrovaGameplayBehavior`（`CirrovaGameplayBehavior.h`，`UCLASS(BlueprintType, Blueprintable, Abstract)`）：

- 配置属性：`BehaviorId`、`TargetModuleType`、`TargetModuleStableId`（`0` 表示模块类型内的独立 GT 作用域）、`Order`、`bRequiresPhysicsModule`、`ClaimedResources`、`RequiredCapabilities`。
- 生命周期状态 `ECirrovaBehaviorLifecycleState`：`Declared → Resolved → Active → Deactivated → Released`。
- 虚接口：`GetSubscriptions(TArray<FCirrovaGameplaySubscription>&) const`、`OnResolve`、`OnActivate`、`OnEvaluate`、`OnTimer`、`OnDeactivate`、`OnRelease`、`MigrateStateFrom(const UCirrovaGameplayBehavior&)`、`GetConfigSignature()`。
- 订阅种类：`Observation`（观测键）、`ModuleOutput`（模块稳定 ID + 键）、`Event`（事件键）。
- `FCirrovaGameplayBehaviorContext` 提供只读观测/模块输出、标志、事件、计时器、控制/离散/伤害/冲量/项目调用/换图/销毁请求；请求进入队列，不直接重入物理或计划遍历。
- 模板/CDO/解析阶段不能启动计时器；`OnResolve` 中 `ScheduleTimer` 会被拒绝并产生 `Behavior.TimerNotActive`。计时器仅在 `Active` 允许，单行为上限 32（超限 `Behavior.TimerCapacity`），延迟上限 3600 s；停用/释放取消计时器。

### 3.2 在组件上挂载与实例键

- 通过 `UCirrovaVehicleComponent::SetGameplayBehaviorTemplates(const TArray<UCirrovaGameplayBehavior*>&)` 设置模板；`ClearGameplayBehaviorTemplates()` 清空；`SetGameplayEnabled(bool)` 开关调度。组件按 **(车辆、模块类型、模块稳定 ID、行为 ID)** 复制实例并管理生命周期；同 `(Order, ModuleType, ModuleStableId, BehaviorId)` 排序。
- `GetConfigSignature()` 用于判断同 ID 同类型但配置变化时是否重建实例；子类必须把自有配置纳入签名。`MigrateStateFrom` 仅在同 ID 且同类型配置变化时被调用；类型变化不迁移（`T131` 验证了同 ID 改配置迁移成功、改类型不迁移）。
- 查询接口：`GetGameplayBehaviorState`、`FindGameplayBehaviorInstance`、`GetGameplayBehaviorInstanceCount`、`GetGameplaySubscriptionCount`、`GetGameplayTimerCount`、`GetGameplayDiagnostics`、`GetGameplayEvaluationCount`、`GetLastGameplayBehaviorTransition` 等。
- 纯 GT 示例 `UTestPumpTankManagerBehavior` 的模板配置为 `BehaviorId=PumpTankManager`、`TargetModuleType=PumpTankManagerScope`、`TargetModuleStableId=0`、`bRequiresPhysicsModule=false`。它观察物理模块输出，但自身不占用物理节点。

### 3.3 资源声明与动作原语

- 只读观察：`TryReadObservation(FName, FCirrovaObservationSample&)`、`TryReadModuleOutput(int64 StableId, FName Key, FCirrovaModuleOutputValue&)`；观测提供者通过 `AddGameplayObservationProvider(ProviderId, Owner, Query)` 注册，仅在被订阅时查询。
- 持续控制：`RequestControl(FName Channel, float Value)`、`ClearControl(FName Channel)`；控制请求按行为顺序聚合，写入后续输入快照；同频道多写者后序被拒并产生 `Behavior.ControlWriteConflict`（建议通过 `ClaimedResources` 明确独占写入权或合并行为）。
- 离散动作/项目能力：
  - `RequestDiscreteAction(ActionKey, RequestId, Value)`
  - `RequestRadialDamage(Origin, RadiusCm, BaseDamage, RequestId)`
  - `RequestRadialImpulse(Origin, RadiusCm, Strength, RequestId)`
  - `CallProject(FunctionKey, RequestId, Payload)`
  - `EmitEvent(EventKey, RequestId, Value)`
- 资源声明：`ClaimedResources` 声明独占资源键；同层多个激活行为声明同一资源时，先序者获得写入权，后序激活被拒绝并产生 `Behavior.ResourceConflict`。同 ID/资源冲突的次序由 `Order` 决定。
- 项目处理器：`SetGameplayDamageHandler`、`SetGameplayImpulseHandler`、`SetGameplayDiscreteActionHandler`、`SetGameplayProjectCallHandler`、`ClearGameplayProjectHandlers`。未设置对应处理器时请求被显式拒绝并产生 `Behavior.UnsupportedCapability`；重复 `RequestId` 被忽略并产生 `Behavior.DuplicateRequest`（`bError=false`）；`CallProject` 返回未处理时产生 `Behavior.ProjectCallRejected`（`bError=false`）。
- 延迟请求：`RequestModuleGraphChange(Document)`、`RequestDestroyActor()` 在行为回调中只入队，延迟到下一 `TickComponent` 提交，避免重入（`T134` 验证 `bReentered=false`）。
- 预测兼容通道：`CirrovaGameplayCapability::PredictionCompatible` 当前宿主不提供；声明该能力的模板激活被拒绝并产生 `Behavior.UnsupportedCapability`（`T132`）。预测回滚通道属于 M8 边界，当前无网络协议/重演记录格式。

### 3.4 项目伤害/爆炸示例（M5 测试行为）

`CirrovaTestGameplayBehaviors.h` 中的 `UTestOverheatDamageBehavior` 演示单次提交与幂等 `RequestId`：

- 订阅 `Engine.TemperatureC`（测试观测提供者给出，不暗示内核有热力学模型）。
- 高温时通过 `ScheduleTimer("Fuse", FuseSeconds)` 启动引信；温度回落时 `CancelTimer("Fuse")`。
- 引信到期先读 `Engine.Protected` 标志；若保护生效则 `EmitEvent("Engine.OverheatCancelled")` 且不提交伤害；否则调用 `RequestRadialDamage(FVector::ZeroVector, RadiusCm, BaseDamage, ExplosionRequestId)`，其中 `ExplosionRequestId = 1331`；成功后 `EmitEvent("Engine.Exploded", 1332, 1.0f)` 并置 `bExploded=true`。
- `UTestOverheatProtectionBehavior` 在超阈值且保护开启时设置 `Engine.Protected=true`，并可被外部移除/取消；`UTestEventObserverBehavior` 订阅事件并验证只收到一次 `Engine.Exploded`。
- `T133` 实测：保护取消时伤害调用 0 次、`Engine.Exploded` 0 次；移除保护后引信到期只提交 1 次径向伤害与 1 次事件，持续高温不再重复。项目可把处理器接到现有爆炸/伤害能力（如 `UGameplayStatics` 或项目组件），内核不假设伤害模型。

### 3.5 泵/水箱管理行为示例

`UTestPumpTankManagerBehavior` 展示“声明式订阅 + 窗口配额 + 结算 + 表现数值发布”：

- 配置：`TankOwner`、`PumpStableIds`、`PumpEnableChannels`、`MaxPerPumpPerWindowM3`、`bAllowPumping`。`GetConfigSignature()` 包含父类签名、TankOwner 名称、每泵每窗上限、允许标志、液位键，以及每个泵的 StableId 与 Enable 通道；`MigrateStateFrom` 从同类型旧实例复制 `EvaluateCount`、`CommittedWindowCount`、`LastCommittedWindowId`。
- 订阅：为每个 `PumpStableId` 订阅 `ModuleOutput` 的 `CumulativeVolumeM3` 与 `FlowM3PerSec`。
- `OnActivate`：从模块输出读取初始累计体积；以账本 `GetNextWindowId()` 作为 `ActiveWindowId`，调用 `ReserveNextWindow`；发布初始表现数值。
- `ReserveNextWindow`：对每个泵以 `MaxPerPumpPerWindowM3` 请求配额，调用 `Ledger.ReserveWindow(...)`；`ApplyEnableChannels` 通过 `Context.RequestControl(Channel, GrantedM3 > 0 ? 1 : 0)` 把可用配额反馈到后续物理步输入快照（`bAllowPumping=false` 时统一写 0）。
- `OnEvaluate`：读取每个泵的 `CumulativeVolumeM3` 差值（累加到 `PendingVolumeM3`）、`FlowM3PerSec`、`ShaftOmegaRadPerSec`、`EffectiveAngleRad`；构造 `FPumpProduction` 列表并 `CommitWindow(ActiveWindowId, ...)`；仅 `EIntervalResult::Applied` 时更新 `CommittedWindowCount`/`LastCommittedWindowId`；随后切换到下一窗口、预留下一窗配额，并发布表现数值。
- `OnDeactivate`：清空 `PendingVolumeM3`。
- 该行为不直接改物理或容器图；它只读模块输出并请求命名控制通道，由宿主在后续物理步消费。

## 4. 资源账本：`FCirrovaPumpTankOwner`

`FCirrovaPumpTankOwner`（`CirrovaTestPumpExample.h:98`）是单一所有者的水箱与配额账本；`UTestTankOwner` 是持有 `Ledger` 的 UObject，行为模板共享同一实例，因此替换行为不重置库存（`T139`）。

### 4.1 状态与查询

- 容量/库存：`CapacityM3`、`StoredM3`、`BypassedM3`、`TotalExtractedM3`、`TotalAdmittedM3`。
- 业务游标：`BusinessGeneration`（默认 1）、`NextWindowId`（默认 1）、`ConfirmedWindowId`（默认 0）。
- 查询：`GetCapacityM3`、`GetStoredM3`、`GetFreeM3()`（`max(0, Capacity - Stored - Reserved)`）、`GetReservedM3()`、`GetBypassedM3`、`GetTotalExtractedM3`、`GetTotalAdmittedM3`、`GetNextWindowId`、`GetConfirmedWindowId`、`GetBusinessGeneration`、`GetCommittedWindowCount`、`GetBufferedWindowCount`、`TryGetCommittedWindow`、`TryGetExtractionReceipt`。
- `Reset(CapacityM3)`：`SanitizeCapacity` 把非有限/非正容量归零；清零库存、旁通、累计、窗口/预留/回执，并重置代次 1、`NextWindowId=1`、`ConfirmedWindowId=0`。
- `SetBusinessGeneration(uint64)`：代次变化时重置上述全部状态/窗口/预留/取水回执；同代次为无操作（`T135` 验证同代次不重置库存）。

### 4.2 窗口配额预留 `ReserveWindow`

签名：

```cpp
TArray<FQuotaGrant> ReserveWindow(
    uint64 WindowId,
    const TArray<FQuotaRequest>& Requests,
    bool* bOutAlreadyReserved = nullptr);
```

- `WindowId == 0` 或 `<= ConfirmedWindowId` 返回空；已有同窗口预留时返回既有授予并置 `bOutAlreadyReserved=true`，不重复占用容量（幂等）。
- 可用容量为 `GetFreeM3()`；按各请求 `MaxM3` 总和比例分配：`Available * (MaxM3 / SumRequested)`，再按各请求上限与剩余量裁剪。`T135`：容量 `0.01 m³`、两个请求各 `0.008 m³` → 各授予 `0.005 m³`；重复预留幂等；无可用容量时授予 0。
- 预留记录保存在 `Reservations`，直到对应窗口提交或重置。

### 4.3 区间提交 `CommitWindow` / `CommitProducedVolume`

```cpp
FWindowSettlement CommitWindow(
    uint64 WindowId,
    const TArray<FPumpProduction>& Productions,
    EIntervalResult* OutResult = nullptr);

EIntervalResult CommitProducedVolume(uint64 IntervalIndex, float VolumeM3);
```

`EIntervalResult`：`Applied`、`Buffered`、`Duplicate`、`Stale`、`Invalid`。处理顺序（`CommitWindow`）：

1. `WindowId == 0` → `Invalid`。
2. 已提交窗口 → 返回既有 `FWindowSettlement`，`bApplied=false`、`bAlreadyApplied=true`，结果 `Duplicate`（不重复入账）。
3. `WindowId <= ConfirmedWindowId` → `Stale`。
4. 任何产出体积非有限或为负 → `Invalid`。
5. 已在 `PendingWindows` 中 → 返回 `bAlreadyApplied=true`，结果 `Duplicate`。
6. `WindowId > NextWindowId` → 缓冲到 `PendingWindows`，结果 `Buffered`，不改库存。
7. `WindowId == NextWindowId` → 应用当前窗口、写 `CommittedWindows`（记录 `Generation`）、推进 `ConfirmedWindowId`/`NextWindowId`，然后连续排空后续已缓冲窗口；结果 `Applied`。

`ApplyWindow` 按每个泵的授予上限裁剪产出（`UsedGrants`），再按剩余容量裁剪；未入账部分计入 `BypassedM3`（显式旁通），不吞掉也不凭空产生。结算输出 `FWindowSettlement` 包括 `WindowId`、`bApplied`、`bAlreadyApplied`、`ProducedM3`、`AdmittedM3`、`StoredDeltaM3`、`BypassedM3`、`StoredAfterM3`、`Grants`、`ActualProductions`。守恒关系 `Produced = Admitted + Bypassed`，`Admitted = 存储增量 + 取水`（测试断言 `Stored + Extracted + Bypassed = Produced`）。

`CommitProducedVolume` 是单泵简化入口：校验有限且非负后构造 `PumpStableId=0` 的产出并调用 `CommitWindow`。`T135` 的 ERG-08 用它在 120/60/30 Hz 分批（1/2/4 段合批）与乱序 `3→1→2` 下验证等价守恒与重送不重复。

### 4.4 幂等取水 `Extract`

```cpp
FExtractionReceipt Extract(uint64 RequestId, float RequestedM3);
```

- `RequestId == 0`、请求量非有限或 `<=0` → `bAccepted=false`，`RemainingM3=StoredM3`，不扣减。
- 已存在同 `RequestId` 回执 → 返回同一回执并置 `bAlreadyApplied=true`，不重复扣减。
- 否则 `DispensedM3 = min(RequestedM3, StoredM3)`，扣减库存、累加 `TotalExtractedM3`，`bAccepted=true`、`bAlreadyApplied=false`，保存回执。`T135` 验证部分发放、空箱发放 0、重复 RequestId 幂等、非法请求拒绝、`TryGetExtractionReceipt` 查询。

### 4.5 当前结算边界

- 仅允许**本地 GT 非回滚权威路径**。
- `IsNetworkSettlementEnabled()` 恒返回 `false`；`SetNetworkSettlementEnabled(true, &Error)` 显式返回失败并写入原因：

  > 联网结算需要网络协议与权威区间确认；M6 未接入网络协议，仅允许本地 GT 非回滚权威路径。

  `SetNetworkSettlementEnabled(false, &Error)` 成功并清空错误。
- 业务代次/窗口游标/区间幂等/预留额度已为后续实现预留接口，但**未做**专用服务器、双端 PIE、跨客户端权威区间确认、断线重连结算或存档持久化；这些属于 M8/后续协议扩展边界（见 M6 Evidence 与 M8 衔接）。

## 5. 表现与组合

表现绑定通过 `UCirrovaVehicleComponent::SetPresentationBindings` 配置；M6 新增 `ECirrovaPresentationSource::GameplayValue` 与 `FCirrovaPresentationBinding::DataKey`。行为用 `SetGameplayValue(Key, Value)` 发布数值，绑定端用 `GameplayValue` 源读取。

`T139` 的 `MakePumpBindings` 配置了四条绑定：

| 绑定名 | 来源 | 目标类型 | 数据键 | 参数/目标 | 行为发布值 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `PumpShaft` | `GameplayValue` | `SceneComponentTransform` | `Pump.<PumpId>.AngleRad`（`GetAngleKey`） | 轴视觉组件；`bGameplayValueRotate=true`，`SpinAxisLocal=(0,0,1)`，关闭行程/转向/自转组合 | `EffectiveAngleRad`（rad） |
| `WaterSound` | `GameplayValue` | `AudioParameter` | `Tank.FlowLps`（`GetTankFlowKey`） | 音频组件；`ParameterName=PumpFlow` | 各泵 `FlowM3PerSec` 转升/秒后求和 |
| `TankLevel` | `GameplayValue` | `CustomTarget` | `Tank.Level`（`GetTankLevelKey`） | 实现 `ICirrovaPresentationTarget` 的自定义目标；`ParameterName=TankLevel` | `Clamp(StoredM3 / CapacityM3, 0, 1)` |
| `PumpSpeed` | `GameplayValue` | `CustomTarget` | `Pump.<PumpId>.SpeedRadPerSec`（`GetSpeedKey`） | 自定义目标；`ParameterName=PumpSpeed` | `ShaftOmegaRadPerSec`（rad/s） |

`UTestPumpTankManagerBehavior::PublishPresentationValues` 每轮结算后调用 `Context.Vehicle->SetGameplayValue(...)` 发布上述值；键格式为 `Pump.%lld.SpeedRadPerSec`、`Pump.%lld.FlowLps`、`Pump.%lld.AngleRad`、`Tank.Level`、`Tank.FlowLps`。

`T139` 实测（无头 `-nullrhi -nosound`）：

- 两辆同参数车辆（一辆 `SetPresentationEnabled(false)`，一辆启用表现）：泵累计体积均为 `0.0003698949 m³`、水箱存储均为 `0.0003698949 m³`、负载约 `-0.7958 N·m`、取水发放量一致；无表现车辆轴视觉保持静止。
- 表现车辆：轴视觉由有效累计转角驱动旋转；水声音频参数样本值 `0.23871`；液位自定义目标样本值 `0.03699`；泵速自定义目标样本值 `29.997 rad/s`；绑定计划无错误诊断。
- 清空表现绑定后：泵负载不变，累计体积与水箱入账继续增长，轴视觉恢复静止；重新绑定后表现样本恢复。
- 替换同水箱的管理行为模板后：泵负载不变、库存未重置并继续增长、取水仍成功、新行为实例激活（存储达到 `0.00044097 m³`）。

这说明泵模块、管理行为、表现绑定可分别替换；账本由共享的 `TankOwner` 持有，表现不是玩法前置条件。`ValidatePresentationBindings`/`GetPresentationDiagnostics` 可校验 `Presentation.*` 诊断（见《DiagnosticsReference.md》）。

## 6. 项目接入步骤清单

1. **建立项目扩展模块**：在自己的 Runtime/Plugin 模块中依赖 `Cirrova`、`CirrovaModules`（以及需要时的 `CirrovaContainer`），不要在 `Cirrova`/`CirrovaModules` 内核里添加示例业务。
2. **注册模块类型**：实现自己的 `FPumpParams`/执行器/行为，构造 `FCirrovaModuleTypeDescriptor`（端口、模式、参数 schema、输出 schema），在模块启动时调用 `FCirrovaModuleRegistry::Get().Register(Descriptor, Factory)`；使用 `IsRegistered` 保持幂等并检查返回值。参数校验必须拒绝非有限/非法值；若要复用示例，按 `RegisterTestPumpExampleModules()` 的方式拆出 `Register<YourPump>Modules()`。
3. **准备宿主能力与拓扑**：确认 `GetHostCapabilities()` 含 `Drivetrain1D`；用 `FCirrovaModuleGraphDocument` 声明源、锚点（如 `Pto1`/`Pto2`/`Pto3`）、模块、参数和边：源端口 `CirrovaModuleGraph::SourcePort`（`Level`）接 `Trigger`，锚点端口 `CirrovaModuleGraph::ShaftPort`（`Shaft`）接 `Shaft`。提交前用 `ValidateWithDiagnostic` 或 `CirrovaAuthoring::ValidateModuleGraphForHost` 预检；运行时通过 `TrySetModuleGraph`/`RequestModuleGraphChange` 提交并等待确认修订。
4. **创建行为模板**：继承 `UCirrovaGameplayBehavior`（C++ 虚接口或蓝图子类持有数据），设置 `BehaviorId`、`TargetModuleType`/`TargetModuleStableId`（纯 GT 用非物理作用域名并置 `bRequiresPhysicsModule=false`）、`Order`、`ClaimedResources`、`RequiredCapabilities`；实现 `GetSubscriptions`、生命周期钩子、`GetConfigSignature` 和必要的 `MigrateStateFrom`。通过 `SetGameplayBehaviorTemplates` 挂到组件上，而不是修改模板对象本身的状态。
5. **提供项目能力**：如需外部只读数据，用 `AddGameplayObservationProvider` 注册；如需伤害/冲量/离散动作/项目调用，用对应的 `SetGameplay*Handler` 注册并在处理器中调用项目现有能力；用幂等 `RequestId` 保证重复投递只执行一次。未提供处理器时请求会显式失败并产生诊断。
6. **资源账本与取水**：使用项目自己的 `FCirrovaPumpTankOwner` 同类账本（或复用示例模式）持有业务代次、窗口游标、配额预留、幂等区间与取水回执；所有物理窗口按顺序/乱序可重送处理，容量不足显式旁通。不要在协议层就绪前调用 `SetNetworkSettlementEnabled(true)`。
7. **表现绑定**：通过 `SetPresentationBindings` 绑定 `GameplayValue` 键到场景旋转、音频参数或自定义目标；用 `ValidatePresentationBindings`/`GetPresentationDiagnostics` 确认无 `Presentation.*` 错误；在无表现/清空绑定下验证玩法和账本不受影响。
8. **测试与回归**：先运行自己的模型/账本单元测试和单场景，再跑全量回归；参考 `T135`–`T139` 覆盖边界，并保留 `T131`–`T134` 的行为生命周期/订阅/资源冲突/延迟请求回归。
9. **内核边界**：只有需要新的物理机制（如求解器级有界单向行、新的约束耦合或流体模型）时才进入原生执行器/求解器代码并按原生契约评审；纯 GT 行为不需要 `FCirrovaModuleExecutor`。预测兼容通道当前宿主不提供，声明 `PredictionCompatible` 即被拒绝；需要预测刚体命令时应先在网络协议层新增通道（M8）。

## 7. 测试与回归对照（`T135`–`T139`）

| 场景 | 覆盖内容 | 关键实测/断言 |
| :--- | :--- | :--- |
| `T135` 纯模型、命令回执、子步执行器与水箱账本 | 公式、参数 schema/排他边界、非有限值拒绝；`FCirrovaCommandReceipt` 预算/非法输入；逐子步累计与二次采样；无能力/被拒/反转/停泵/近停转不产水；零压差无负载仍排量；配额/授予裁剪/旁通/乱序/重复/空窗/业务代次/联网拒绝；ERG-08 30/60/120 Hz 与乱序重放 | 公式 `-0.795774715 N·m`、`1.9894e-5 m³`（子步和）、`159.1549 W`；效率 `(0,1]`；9 输出阶段/单位；预算 1 第二次 `bBudgetExceeded`；容量/取水/旁通守恒；三频账本一致；网络结算启用被拒绝并返回原因 |
| `T136` 定速 1200 RPM 10 s | 调速器+泵闭环、定速产水、负载、功率、流量、水箱入账与 GT 计划输出阶段 | 窗口内产水 `10.0161 L`；平均轴速 `125.6575 rad/s`（约 `1199.96 RPM`）；平均负载 `-0.7957747 N·m`；平均功率 `99.9950 W`；平均流量 `0.0009999505 m³/s`；水箱存储与泵产出匹配；`LoadTorqueNm` 为 `PreSolveInput`，角度/体积/流量/功率/轴速为 `PostSolveResult` |
| `T137` 自由转速有/无负载、反转、停泵与取用 | 自由转速负载差；反转不抽；停泵流量 0 库存可取；取水幂等 | 无负载平均轴速 `6.2832 rad/s`、产率 `0.0500 L/s`；带载 `5.8800 rad/s`、`0.0468 L/s`、负载 `-0.7957747 N·m`、功率 `4.6792 W`；反转 `ShaftOmegaRadPerSec` 为负、`FlowM3PerSec=0`、`Active=false`、累计体积/有效角不变；停泵后 `Flow=0`、`Active=false`、累计稳定，重复 `RequestId` 取水幂等 |
| `T138` 满箱、空箱、双泵共享容量与命令被拒 | 满箱关闭 Enable/断取力；容量上限与旁通；单泵/双泵；空箱/重复取水；共享命令预算耗尽时泵不产水 | 单泵容量 `0.5 L`：产 `0.50118 L`、存 `0.50000 L`、旁通 `1.184e-6 m³`，满箱后 Enable=0、流量 0；双泵容量 `0.8 L`：各产 `0.40112 L`、合计 `0.80212 L`、存 `0.80000 L`、旁通 `2.247e-6 m³`；预算占用模块用满预算后泵轴约 `30.40 rad/s` 但 `Active=false`、流量 0、累计体积 0/无效、负载输出无效 |
| `T139` 表现驱动与可组合/可替换 | 有/无表现等价；GameplayValue 驱动轴旋转/水声/液位/泵速；清空/重绑表现；替换管理行为模板 | 两车累计体积/存储均为 `0.0003698949 m³`、负载约 `-0.7958 N·m`、取水一致；水声样本 `0.23871`、液位 `0.03699`、泵速 `29.997 rad/s`；清空表现后负载/账本不变，重绑恢复；替换模板后负载不变、库存继续增至 `0.00044097 m³` |

M5 相关回归 `T131`–`T134` 覆盖行为模板实例化/迁移/重复启停、四类动作与 `PredictionCompatible` 拒绝、过热保护/取消/单次爆炸、修订跳过与延迟换图/销毁。M6 全量回归为 `119/136` PASS，新增 `T135`–`T139` 全部通过，17 个失败仍为既定环境失败清单，无新增失败（详见 `Docs/Plans/API-Ergonomics-M6-Evidence.md`）。

## 8. 未验证边界（如实列出）

- **真实音频/渲染**：无头运行 `-nullrhi -nosound` 只验证表现样本值、绑定计划诊断与场景组件变换；未验证真实声波输出、渲染外观、音频组件资产绑定或编辑器交互。
- **联网与权威结算**：未修改网络协议/序列化格式；`SetNetworkSettlementEnabled(true)` 显式拒绝；仅本地 GT 非回滚权威路径。未验证专用服务器、双端 PIE、跨客户端权威区间确认、延迟/丢包/重演、加入进行中的车辆、断线重连或存档恢复（M8）。
- **示例资产与编辑器**：示例在 `CirrovaTests/Private` 中注册/使用，未固化到 Cirrova 内核、`CirrovaModules` 或原车资产；无面向用户的 `.uasset`/蓝图模板资产选择；M7 编辑器面板交互和 Cook/打包后运行未在本文验证。
- **求解器与流体模型**：未改求解器数值路径/顺序，也未新增求解器级有界单向行；泵在模块侧采用有界单向负载。未实现储水质量反馈、完整流体/管网求解或压力-流量动态曲线；压差为显式参数、效率为常量。约束耦合开启/关闭两种模式未分别重跑全部泵集成场景（共用同一回调实现，`T135` 直接验证子步语义）。
- **容量/取水边界**：未单独覆盖非等参数/动态增删泵的配额组合；最后不足一整步通过有效工作行程与显式旁通处理；未验证分布式网络乱序重放（仅本地乱序缓冲）。取水与容量为浮点结算。
- **命令拒绝覆盖**：集成仅验证共享命令预算被占满导致的泵负载拒绝；未连接轴、无宿主能力、非法/零/非有限扭矩与负目标槽由 `T135` 纯测试覆盖；未逐项集成验证所有非法参数路径（参数 schema 校验已在 `T135` 覆盖）。
- **多车与性能**：`T139` 仅两车表现开关对照；未做多车网络同步、性能预算、长期内存/交易压力测试或大规模并发（M8）。
- **行为蓝图图事件**：行为基类为 UObject（BlueprintType/Blueprintable），但生命周期/订阅/请求接口当前为 C++ 虚函数；未提供蓝图事件图节点或编辑器模板资产选择。项目可用 C++ 子类，蓝图子类仅承载数据。
- **项目爆炸/伤害能力**：内核不含热力学/伤害/爆炸模型；示例通过项目处理器模拟。真实项目需把处理器接到自己的伤害/冲量/爆炸组件，并自行保证 `RequestId` 幂等与单次提交。
