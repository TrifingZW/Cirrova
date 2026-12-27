# 表现、反馈与对外接口方案

日期：2026-12-27
配套：`00-Baseline-Capability-Matrix.md`、`01-Architecture-and-Core-Runtime.md`、`02-Vehicle-Subsystems.md`、`04-Networking-Prediction-and-Replay.md`、`05-Implementation-Roadmap-and-File-Map.md`、`06-Cross-Check-and-Verification-Log.md`

## 1. 输出数据契约（PT → GT）

### 1.1 逐轮输出（扩展现有 `FCirrovaWheelOutput` / `FCirrovaWheelState`）

保留现有全部字段与语义（它们是现有 35 个场景的采样基础）；新增字段：

| 字段 | 单位 | 说明 |
|---|---|---|
| `WheelAngleRad` | rad | 累积滚动角（PT 每步 `+= Omega*dt`，状态迁移/网络复制保留） |
| `SteeringTargetAngleDeg` | deg | 转向目标角（遥测/调参） |
| `bSuspensionBottomedOut` | bool | 触底判定状态（压缩量仍用现有 `Compression` 字段；离地伸张由动画层以配置行程派生，不新增重复字段） |
| `bWheelSlip` | bool | 滑移事件状态（基于阈值判定，与 GT 事件一致） |
| `TCSModulation` | [0,1] | 当前 TCS 调制值（复制到逐轮输出，或运行时全局值也输出） |
| `AutoHandbrakeActive` | bool | 自动手刹是否施加 |
| `bHandbrakeApplied` | bool | 本步该轮是否施加手刹容量 |
| `GroundReactionImpulseN·s`（可选） | N·s | 仅开启地面反力时输出反作用冲量（或拆分为纵向/侧向），用于遥测/调试 |
| `SlipRatio`/`SlipAngleDegrees` 等 | 现有 | 保持 |

约定：
- `FCirrovaWheelOutput`（PT 输出）与 `FCirrovaWheelState`（GT 蓝图/遥测）字段一一映射；
- `FCirrovaWheelState` 是最新**原始**输出的显示值（保持现有测试与蓝图语义）；**插值**后的显示数据单独存放在 `FCirrovaInterpolatedWheelState`（组件内部/动画使用），避免改变既有遥测采样断言；
- 若某新字段在旧路径未计算，填 0/false，不保留未初始化值。

### 1.2 车辆输出（`FCirrovaVehicleOutput`）新增

- `AppliedRevision`（现有 `ModuleRevision` 语义扩展为计划修订号，保持字段名或新增别名，避免破坏测试元数据）。
- `CurrentGear`、`TargetGear`、`bShifting`、`GearRatio`、`EngineRPM`（绝对转速，由 `EngineOmega` 绝对值得出；旧 `GetEngineRPM()` 保持有符号公式）、`EngineTorqueNm`、`MotorRPM`/`MotorTorqueNm`（若使用电机）、`ClutchEngagement`、`TCSModulation`、`VehicleSpeedMps`、`bAutoHandbrakeActive`、`PrimeMoverEnabled`、`bOverRev`、`bIdleCreepActive`。
- 车辆位置/前向速度：输出增加 `FVector ChassisLocationCm`、`float ForwardSpeedMps`（来自 PT 根粒子，用于性能测量与遥测；非有限清洗）。
- `ModuleOutputs[]`：按模块配置顺序（或 StableId 索引）的 `FCirrovaModuleOutput`（唯一命名）：
  - `StableId`、`TypeId`、`AnimationState`（`Flags` None/Rotation/Translation、`FQuat LocalRotation`、`FVector LocalTranslationCm`）、`bTriggered`、`TriggerLevel`、`DebugString`（非 Shipping 可选）；
  - `BoneName` 由 GT 视觉绑定决定，无需从 PT 传回。
- 事件标志/计数（供 GT 做边沿/去重的原始状态也包含在逐轮/车辆字段中；实际事件由 GT 边沿检测生成，不在 PT 直接广播）。

### 1.3 输出与插值在 GT 的落点

- `OnPhysScenePostTick` 更新 `AppliedRevision`、原始输出与插值输出；
- 组件缓存：
  - `WheelStates`（原始最新）；
  - `FCirrovaVehicleTelemetry Telemetry`（原始最新派生）；
  - `TArray<FCirrovaInterpolatedWheelState> InterpolatedWheels`（动画/视觉使用）；
  - `TArray<FCirrovaModuleAnimationState> ModuleAnimationStates`（动画使用，来自插值输出/原始输出中可插值部分）；
  - 离散状态（bInContact、bSlipping、bBottomedOut、CurrentGear 等）以原始最新为准，避免插值造成边沿抖动；
  - 角度/位移类（轮角、转向角、悬挂长度、翼面/推进器偏转）使用插值。
- 若 GT 一帧内收到多个子步输出：事件与离散状态使用最新原始输出；插值使用最后两帧时间戳；`AppliedRevision` 取最大/最新。

## 2. 动画

### 2.1 视觉绑定（GT 配置）

新增 `FCirrovaVisualBinding`（组件 `TArray<FCirrovaVisualBinding> VisualBindings`，UPROPERTY EditAnywhere）：

| 字段 | 说明 |
|---|---|
| `FName TargetKey` | 绑定目标：轮（如 `Wheel.<StableId>` 或按 `WheelIndex`）或模块（`Module.<StableId>`）；提供辅助构造/校验函数 |
| `FComponentReference Component` | 目标场景/静态网格组件（解析缓存弱引用；组件销毁自动失效） |
| `FName BoneName` | 非空时用于骨骼动画（骨骼网格体）；空时驱动组件变换（非骨骼） |
| `FVector AnimationOffset` | 动画基准偏移（cm，视觉组件/骨骼局部） |
| `FTransform ComponentOffset` | 静止变换偏移（等价基线 `TransformOffset`，叠加在绑定解析出的组件基准变换上；默认 Identity） |
| `bool bAnimateRotation` | 是否驱动旋转（轮滚动、转向、模块偏转） |
| `bool bAnimateTranslation` | 是否驱动位移（悬挂压缩/离地伸张） |
| `bool bEnabled` | 总开关 |
| `ECirrovaBindingCollisionMode CollisionMode` | Auto（轮目标默认抑制、模块默认不抑制）/ Suppress / None；与 §2.1 的碰撞抑制统一来源 |
| `ECollisionEnabled::Type SuppressedCollisionMode` | 默认 QueryOnly（仅 CollisionMode=Suppress/Auto 轮） |
| `FCollisionResponseContainer SuppressedCollisionResponses` | 默认全忽略 |
| `FVector CustomRotationAxis` | 默认零=自动（轮按 `Slot.AxisType`，模块按模块动画输出轴） |

附加组件属性：`bDisableAnimation`（CVar 也可覆盖）、`bAnimateNonSkeletal`/`bAnimateSkeletal`（默认按绑定自动）、`bInterpolateAnimation`（默认 true）。

**统一视觉绑定与碰撞抑制**：
- `VisualBindings` 是视觉组件与碰撞抑制的**唯一来源**（不再设每轮 `VisualComponent` 独立字段）；轮/模块的碰撞抑制从目标为轮/模块的绑定解析组件；同一组件被多个绑定引用时以组件弱引用为键做引用计数/合集管理（任一绑定额外要求保留抑制则维持，全部释放/不需要则恢复）。
- 抑制模式默认：轮目标 Auto→QueryOnly + 全忽略响应（修正基线默认 Block 与注释冲突）；记录原始 `CollisionEnabled/Responses/bSimulatePhysics`，在 BeginPlay/绑定生效期间施加，周期对账重放（外部系统可能恢复），重建/轮移除/EndPlay/物理状态销毁时恢复；组件销毁后清理弱引用条目。详见 01 §9.4。

**静止基准（Rest Pose）**：
- 首次成功解析绑定组件时捕获其相对变换（`RestLocal`）与初始视轴，叠加 `ComponentOffset` 作为基准；骨骼动画不持久改写骨骼，AnimNode 在传入 Pose 上应用偏移（参考骨骼位姿来自 Pose）。
- 绑定目标重建时若组件/粒子键不变复用同一基准；组件变化（新对象）或显式重置时重新捕获；重建/动画更新不得把当前动画偏移吸收为静止基准（防漂移）。
- 缓存按 `(TargetKey, Component 弱引用)` 索引；目标移除/组件销毁清理。
- 不修改根/物理组件变换；仅修改视觉组件/骨骼输出。

### 2.2 非骨骼组件动画更新

每 GT 后处理（无输出/暂停时跳过或保持最后值；销毁时可选恢复基准）：

1. 遍历启用的非骨骼绑定，解析目标组件与对应插值状态；
2. 轮绑定：
   - `SpinAngle = InterpolatedWheel.WheelAngleRad * (bReverseDirection ? -1 : 1)`；
   - 滚动旋转轴：`AxisType==X` 时组件本地 `Y` 轴（绕 Y 滚动前进）；`AxisType==Y` 时本地 `X` 轴（保持与规则一致，最终实现需以视觉模型验证并在配置中允许 `CustomRotationAxis` 覆盖）；
   - 转向旋转轴：绑定组件的转向轴（默认本地 `Z`；或来自 `Wheel.SteeringAxis` 转换到组件本地）；
   - 让父组件（如底盘）自动施加车体变换，绑定组件只设置相对变换：
     `NewLocal = RestTranslation + SuspensionOffset(local along suspension axis based on Compression)`, `NewRotation = BaseRotation * SteerRotation * SpinRotation`（顺序：先转向再滚动，组合轴与模型本地轴一致；具体轴见上），再乘 `AnimationOffset` 的位置/旋转基准；
   - 若 `bAnimateTranslation` 且该绑定为轮：接地时按 `CurrentLength - CapturedLength` 沿悬挂轴（转换到组件父空间）移动（`CapturedLength` 为首次捕获基准，重建复用）；**离地时按基线伸张语义**：视觉向下伸到自由/最大行程（位移目标 = `MaxLength - RestLength` 对应 `MaxDrop`，以捕获基准换算），落地时平滑回到接地位移；基准随首次捕获/重置更新，重建不把当前压缩吸收为 0。
3. 模块绑定：读取模块动画状态（插值四元数/位移），在基准变换上叠加；`BoneName` 为空则写组件相对变换。
4. 写回：`SetRelativeTransform`/`SetRelativeLocationAndRotation`（受 `CollisionMode=Suppress` 时先停独立模拟，与碰撞抑制协同）；若需保持与基线一致的可选 TeleportPhysics 行为（对启用了物理但未抑制的视觉组件），仅在显式关闭抑制且组件独立模拟时使用 `TeleportPhysics` 并记录限制；默认不修改模拟组件。
5. 线程：全部在 GT（PostTick 后）；不触达 PT。

### 2.3 骨骼动画

- `UCirrovaAnimInstance : UAnimInstance`：
  - `NativeInitializeAnimation` 中创建/绑定代理；`CreateAnimInstanceProxy`/`DestroyAnimInstanceProxy` 管理 `FCirrovaAnimInstanceProxy`。
  - 绑定目标车辆组件（`TObjectPtr<UCirrovaVehicleComponent> VehicleComponent`，可 Blueprint 赋值或自动从 Owner 查找）。
  - 代理在 `PreUpdate` 从组件拉取线程安全的动画快照（组件在 GT 输出消费后写入双缓冲/受锁保护的 `TArray<FCirrovaSkeletalModuleAnimation>`：`BoneName`、`FQuat RotationOffset`、`FVector LocationOffset`、`uint16 Flags`、`int32 StableId`）。
  - 骨骼名来源：视觉绑定 `BoneName`（按目标 Key 映射）；无绑定时可按模块配置/骨骼约定（文档定义）。
  - 签名（模块数量 + 骨骼名列表）变化时 AnimNode 重建骨骼引用缓存。
- `FAnimNode_CirrovaVehicle : public FAnimNode_Base`（`USTRUCT(BlueprintInternalUseOnly)` + `GENERATED_BODY`；头文件包含 `AnimNodeBase.h`/`AnimInstanceProxy.h` 均来自 Engine，`AnimGraphRuntime` 仅按实际节点依赖引入）：
  - `UPROPERTY(EditAnywhere, Category=Links) FPoseLink SourcePose;` 输入；在 `Evaluate_AnyThread` 中按 `BoneReferenceSignature`（模块数量+骨骼名）重建 `FBoneReference` 缓存，按骨骼名对传入 Pose 叠加偏移（组件空间变换右乘/左乘约定在实现前由 CORE/手工动画测试锁定；默认在组件空间对骨骼变换应用偏移，与基线 `CombinedRotation` 一致；InitialUpdate 中解析 `FBoneReference` 并比较签名）。
  - 无有效动画实例/车辆/快照时透传源 Pose（安全）；`FAnimInstanceProxy::GetAnimInstanceObject()` 类型校验后再取组件（不调用不存在的接口）。
  - 不直接跨线程读组件 `TArray`：Proxy 每帧 `PreUpdate` 在短临界区拷贝组件快照（双缓冲槽），AnimInstance 销毁/重建清理快照与绑定弱引用。
- 兼容/失败：
  - 车辆组件缺失/销毁：代理快照清空，AnimNode 透传；
  - 拓扑重建：StableId 匹配骨骼；新增模块首次骨骼引用以当前签名重建；
  - 并行动画求值：快照双缓冲（GT 写后交换，动画线程读取）或 `FCriticalSection` 短临界区；不读组件 `TArray` 裸数据。

### 2.4 动画数据服务

- 提供 `GetModuleAnimationSetups()` / `GetInterpolatedWheelState()` 等只读接口供自定义动画/表现逻辑使用；
- `bDisableAnimation` 或 CVar `Cirrova.Debug.DisableAnim` 时不更新视觉组件/快照（AnimNode 只透传）；用于性能与对照测试。

## 3. 声音组件

新增 `UCirrovaVehicleSoundComponent : public UActorComponent`（世界作用域观察者）：

### 3.1 配置属性

| 属性 | 默认 | 说明 |
|---|---|---|
| `FComponentReference SimulationComponentReference` | 空 | 指向 `UCirrovaVehicleComponent`（同 Actor 或显式）；空值时组件静默（一次日志） |
| `FComponentReference AudioComponentReference` | 空 | 指向 `UAudioComponent`（承载发声；音源由 `USoundBase`/MetaSound 资产配置在音频组件上） |
| `TObjectPtr<USoundBase> SoundSource` | nullptr | 可选音源（设置到音频组件 `SetSound(SoundSource)`）；不强制依赖 MetasoundEngine/AudioExtensions 模块；MetaSound 资产继承 `USoundBase`，参数通过 `ISoundParameterControllerInterface`（`UAudioComponent` 实现）写入 |
| `bAutoPlay` | true | BeginPlay 自动播放 |
| `FallbackMaxEngineRPM` | 6000 | 取不到最大 RPM 时的归一化上限 |
| `MaxSpeedKmh` | 120 | 车速归一化上限（>0 校验） |
| `CollisionImpulseThreshold` | 1000 | 碰撞触发法向冲量阈值（>0） |
| 参数名表 | 默认 `RPM`、`EngineTorque`、`Speed`、`Gear` | 可配置 `FName` |
| 触发名表 | 默认 `GearShifted`、`WheelSlipStarted`、`WheelSlipStopped`、`SuspensionBottomedOut`、`CollisionImpact`、`ImpactStrength` | 可配置 `FName` |

### 3.2 行为

- 构造函数/组件设置：`PrimaryComponentTick.bCanEverTick = true`（或使用定时器周期 Tick）；默认关闭 Tick 直到 BeginPlay 有有效引用。
- `BeginPlay`：解析引用（`SimulationComponentReference` → 组件；`AudioComponentReference` → 音频组件），绑定组件事件（`OnGearShifted`、`OnWheelSlipStarted/Stopped`、`OnSuspensionBottomedOut`），绑定 Owner 根 PrimitiveComponent 的 `OnComponentHit`（并确保根组件 `SetNotifyRigidBodyCollision(true)` 或记录无法产生碰撞事件的告警一次；不改变其它碰撞语义）；若 `bAutoPlay` 且音频组件有效（`SoundSource` 非空时先 `SetSound`），调用 `Play`。失配（引用空/类型错/组件销毁）时保持静默并记录一次告警，不做全局搜索兜底。
- `TickComponent`（音频组件缺失时仍处理事件并直接跳过参数推送；组件 Tick 启用并有最小间隔/阈值判断）：拉取组件遥测：
  - `RPMRatio = clamp(EngineRPM / max(EngineMaxRPM>0 ? EngineMaxRPM : FallbackMaxEngineRPM, ε), 0, 1)`；
  - `SpeedRatio = clamp(VehicleSpeedKmh / MaxSpeedKmh, 0, 1)`；
  - `EngineTorque`（原始 N·m）；`Gear`（int 原始）。
  - 仅当值与上次推送不同（浮点用容差 / 直接比较；Gear 整数）时调用音频组件 `SetFloatParameter/SetIntParameter`（若接口支持；不支持则安全跳过/日志一次）。
- 离散事件 → 通过 `UAudioComponent` 的 `ISoundParameterControllerInterface` 接口调用 `SetTriggerParameter`（引擎公开接口，无需 Metasound 模块依赖；若组件不支持/为空则静默一次）；参数名/触发名均可配置；
- 碰撞：`NormalImpulse.Size() >= CollisionImpulseThreshold` 时推送 `ImpactStrength = |NormalImpulse|` 并触发 `CollisionImpact`（节流可选：每帧最多一次）。
- `Play()`/`Stop()`：幂等；播放重启后重置推送缓存以强制重新推送全部参数（基线行为）。
- `EndPlay`：解绑全部事件与音频引用；停止播放不强制（由音频组件生命周期决定）；不访问 UObject from PT。
- **不做本地玩家过滤**（AI/远端载具同样发声；听觉裁剪交给音频引擎）；组件静默规则：引用无效/类型不符时一次警告并保持静默，不做全局搜索兜底。

## 4. 遥测、状态查询与 UI 组件

### 4.1 `FCirrovaVehicleTelemetry`（`Public/CirrovaVehicleTelemetry.h`，USTRUCT BlueprintType）

字段（与 Singularis 遥测能力对齐并适配 Cirrova）：

| 字段 | 说明 |
|---|---|
| `bool bValid` | 是否有已注册/运行中的载具数据 |
| `float SpeedKmh` / `SpeedMph` | 由底盘线速度计算（GT 读取 `ChassisPrimitive->GetPhysicsLinearVelocity()` 大小 × cm/s→km/h 0.036；物理速度非有限→0；也可由输出中的速度提供） |
| `int32 Gear` | 当前挡位（0 空挡，负倒挡，正前进） |
| `bool bReversing` | `Gear < 0` |
| `float EngineRPM` / `EngineMaxRPM` / `EngineRPMRatio` | 原动机转速、最大转速（电机或引擎）、归一化 |
| `float EngineTorque` | 原动机净扭矩（N·m，负为制动；遥测结构字段名 `EngineTorque`，物理输出 `FCirrovaVehicleOutput` 使用 `EngineTorqueNm`，二者数值一致） |
| `float ClutchEngagement` | 离合器接合量 [0,1]（未启用时 1） |
| `float TCSModulation` | 全局 TCS 调制 [0,1] |
| `int32 WheelCount` | 轮数 |
| `bool bLocallyControlled` | 本地控制（网络判定/单机 true） |
| `int32 SlippingWheelCount` / `bool bWheelSlip` | 当前打滑轮数与布尔 |
| `int32 CurrentModuleRevision` | 模块/拓扑修订号 |
| `bool bGrounded` | 任一接地 |

### 4.2 组件状态/API 查询

- 保留现有：`GetEngineRPM()`、`GetEngineOmega()`、`GetWheelAngularVelocity(Index)`、`IsGrounded()`、`GetWheelStates()`、`IsTireConstraintCoupling()`、`GetAppliedSubsteps()`、`GetSolverDeltaTime()`、`GetAppliedModuleRevision()` 等。
- 新增：
  - `GetVehicleTelemetry() const`（返回 `FCirrovaVehicleTelemetry`）
  - `GetCurrentGear() const` / `GetTargetGear() const` / `IsReversing() const` / `IsShifting() const`
  - `GetEngineMaxRPM() const`、`GetEngineTorque() const`
  - `GetVehicleSpeedKmh() const` / `GetVehicleSpeedMps() const`
  - `GetInterpolatedWheelStates() const`（动画/表现）
  - `GetWheelStableId(int32 Index) const`、按 StableId 查询轮索引
  - `GetVisualBindings()` / `SetVisualBinding...` 可运行期配置/重建绑定
- C++ 查询直接读 GT 快照（无锁；仅 GT）；跨线程只读由引擎/动画代理内部快照完成。

### 4.3 视图/控件组件（与基线对齐的轻量实现）

- `ICirrovaVehicleControlInterface`（UINTERFACE Blueprintable）：`BlueprintNativeEvent AActor* GetControlledVehicle() const`；供控制层（玩家控制器组件）实现，控件组件通过它找到受控载具（否则回退到本地玩家 Pawn）。
- `ICirrovaVehicleViewInterface`（UINTERFACE Blueprintable）：
  - `OnRefresh(const FCirrovaVehicleTelemetry& Telemetry)`；
  - `OnVehicleChanged(UCirrovaVehicleComponent* OldVehicle, UCirrovaVehicleComponent* NewVehicle)`；
  - `OnGearShifted(int32 OldGear, int32 NewGear)`；
  - `OnWheelSlipChanged(int32 WheelIndex, bool bSlipping)`（使用轮索引或 StableId；为蓝图易懂使用轮索引 + 文档说明）；
  - `OnSuspensionBottomedOut(int32 WheelIndex)`。
- `UCirrovaVehicleWidgetComponent`（HUD 或任意 Actor 上）：
  - 配置：`bAutoCreateView`（默认 true，仅本地玩家）、`TSubclassOf<UUserWidget> VehicleWidgetClass`（须实现 View 接口）、`ViewZOrder`、`TelemetryUpdateInterval`（默认 0.05s，下限 0.01）、`FallbackMaxSpeed` 等；
  - `SetVehicleView(TScriptInterface<ICirrovaVehicleViewInterface>)`、`GetVehicleView()`、`RefreshTelemetry()`、`GetObservedVehicleComponent()`；
  - `BeginPlay`：解析本地玩家控制器；绑定 `PrePossessed`/`PawnChanged` 或控制接口获取受控载具；解析组件并绑定事件；启动定时器（或 Tick）周期构建遥测并推送（差异抑制）；`bAutoCreateView` 时创建控件并加到视口（仅本地玩家）；
  - 载具变更/销毁时清空绑定并推送无效遥测；`EndPlay` 停定时器、移除控件、解绑；
  - 依赖：若使用 `UUserWidget` 需 `UMG`/`Slate`/`SlateCore`；如果希望核心模块不引入 UMG，可把该组件放在独立可选模块（例如 `CirrovaUI`）或仍放 `Cirrova` 并加依赖。计划决定：**放入 `Cirrova` 并添加 UMG/Slate 依赖**（与 Singularis 一致，BinarySize 代价可接受），保留无 Widget 的工程可通过链接器裁剪（UCLASS 引用会保留，可接受）。

### 4.4 点火组件

`UCirrovaIgnitionComponent : public UActorComponent`（可选挂件）：

- 配置：`FComponentReference SimulationComponentReference`、`IgnitionDuration=1.5s`（≥0）。
- 状态：枚举 `ECirrovaIgnitionState { Off, Igniting, Running }`，`ReplicatedUsing=OnRep_IgnitionState`；`SetIsReplicatedByDefault(true)`。
- 生命周期：`BeginPlay` 解析引用并应用初始闸门（Off → `SetControlEnabled("Throttle", false)` 且 `SetEngineEnabled(false)`，即 `EngineEnabled` 控制通道/固定字段为 false；Running → 两通道放行）；`EndPlay` 清计时器、解绑引用，并**恢复本组件曾施加的闸门**（记录 `bAppliedThrottleGate/bAppliedEngineGate` 与旧值；仅恢复自己设置为禁用的通道，避免误开用户主动禁用的通道），保证销毁后不残留闸门。
- API（BlueprintCallable, BlueprintAuthorityOnly）：`StartIgnition()`（仅 Off→Igniting，禁油门/引擎，启动服务端计时器）、`CancelIgnition()`（Igniting→Off）、`Shutdown()`（Running→Off；Igniting 时等价取消）；重复调用按状态机忽略并日志（不抛）。
- 客户端请求：`ServerRequestStartIgnition()`/`ServerRequestShutdown()`（Reliable Server RPC，`BlueprintCallable`，客户端可调用；服务器校验后转调权威 API）；T74 可在单进程直接调用权威 API，双端清单验证 RPC 路径。
- 查询：`GetIgnitionState()`、`IsIgniting()`、`IsRunning()`。
- 计时器结束（仅服务器）：Igniting→Running，放行油门/引擎并广播事件；客户端由复制状态变化应用闸门并广播事件。
- 事件：`OnIgnitionStarted/Succeeded/Cancelled/Shutdown`（动态多播）。
- 复制：`UPROPERTY(ReplicatedUsing=OnRep_IgnitionState)` + `ECirrovaIgnitionState PreviousStateForRep`（服务器在修改前记录，客户端/服务器在状态变化时统一从 `PreviousStateForRep`→New 生成事件并更新闸门；不依赖 RPC 顺序）；`GetLifetimeReplicatedProps` 注册；`SetIsReplicatedByDefault(true)`。
- `EngineEnabled=false` 语义（与 02 §1.2/§1.3 一致）：原动机无驱动/怠速/蠕行/超速制动，车辆不会被怠速蠕行驱动。

## 5. 事件系统

### 5.1 组件事件（原生 + Blueprint 双轨，全部交付）

| 事件 | 原生委托（DECLARE_MULTICAST_DELEGATE） | 蓝图委托（UPROPERTY BlueprintAssignable） | 载荷 | 触发语义（GT，基于最新原始输出边沿） |
|---|---|---|---|---|
| 整车接地 | `FOnVehicleGroundedNative` | `FOnVehicleGroundedSignature OnVehicleGroundedEvent`（现有） | bool bGrounded | 现有：任一接地布尔变化（首帧 false→true 广播一次，保持旧行为） |
| 逐轮触地 | `FOnWheelTouchChangedNative` | `FOnWheelTouchChanged` | int32 WheelIndex, bool bInContact | 单轮接触布尔变化；首帧/加入新轮规则见下 |
| 换挡 | `FOnGearShiftedNative` | `FOnGearShifted` | int32 OldGear, int32 NewGear | 非空挡咬合变化；首次非空挡建立基准不广播；空挡过渡不广播（02 §3.3） |
| 车轮打滑开始 | `FOnWheelSlipStartedNative` | `FOnWheelSlipStarted` | int32 WheelIndex | 02 §5.7 阈值滞回；接地门控 |
| 车轮打滑停止 | `FOnWheelSlipStoppedNative` | `FOnWheelSlipStopped` | int32 WheelIndex | 同上；离地立即停止 |
| 车轮锁止变化 | `FOnWheelLockedChangedNative` | `FOnWheelLockedChanged` | int32 WheelIndex, bool bLocked | 约束锁止观测边沿；重演帧不触发 |
| 悬挂触底 | `FOnSuspensionBottomedOutNative` | `FOnSuspensionBottomedOut` | int32 WheelIndex | 压缩量达最大压缩减容差上升沿，一次 |
| 模块/单元添加/移除 | `FOnModuleAddedNative/FOnModuleRemovedNative` | `FOnModuleAdded/FOnModuleRemoved` | FName ModuleType, int64 StableId, int32 Index | 计划切换在 GT 确认后按差异广播；失败/未应用不广播 |
| 计划修订应用 | `FOnPlanRevisionAppliedNative` | `FOnPlanRevisionApplied` | int64 AppliedRevision | 修订号增加且 PT 确认后（正常帧） |
| 车辆重置/物理状态变化 | `FOnVehicleResetNative/FOnVehiclePhysicsStateChangedNative` | 对应动态委托 | bool bActive | 生命周期/重置接口（可并入 §4 API，按需） |
| 模块状态/调试 | — | — | — | 无事件；查询 API |

事件规则（消除歧义）：
- 仅 GT 广播；PT 不持有 UObject；重演帧不产生事件（PT 不提交重演输出，GT 不消费）。
- **首帧基准**：
  - 载具首次运行：`bWasGrounded` 初始 false → 现有整车接地事件保留“首帧接地即广播 true”；逐轮触地每个轮以 `LastContact=false` 初始化 → 首帧若接地广播一次 true（与整车语义一致，测试显式断言期望次数）；逐轮打滑/触底/锁止以 false 初始化 → 首帧满足条件时按上升沿广播一次。
  - 拓扑重建：保留 StableId 的轮/模块沿用旧边沿状态；**新添加或同 StableId 重新加入的轮**将其边沿状态初始化为其首个输出值，不产生虚假“变化”事件；被移除轮若此前处于打滑/锁止等状态，先广播对应“停止/解除”事件（若适用）再由移除事件通知；移除后旧边沿状态丢弃。
- 事件在输出消费时做边沿检测（使用最新原始输出，不用插值）；同一 GT 后处理内收到多个子步输出时聚合：离散状态以最新原始输出比较，边沿翻转只广播一次；模块增删按修订差异在确认后广播一次。
- 事件回调中可读遥测/查询，但不得直接改 PT 拓扑（编辑 API 走发布流程）；对象销毁时委托由 UE 生命周期清理，不在 EndPlay 后延迟调用。

## 6. Socket 附件点

- `FCirrovaVehicleSocket`（USTRUCT BlueprintType）：`SocketName`、`RelativeLocation`（cm）、`RelativeRotation`（Rotator）。
- 组件属性 `TArray<FCirrovaVehicleSocket> Sockets`（EditAnywhere）。
- 查询 API（组件）：
  - `bool HasSocket(FName SocketName) const`：先查显式列表 `Sockets`（显式优先），再查根组件自身 Socket（若根 `USceneComponent::DoesSocketExist`）；
  - `bool GetSocketTransform(FName SocketName, FTransform& OutWorld, ERelativeTransformSpace Space = RTS_World) const`：列表命中时按根组件世界变换合成（`RootTransform * FTransform(RelativeRotation, RelativeLocation)`）；`RTS_Component` 直接返回本地；`RTS_ParentBoneSpace` 不支持则返回 false/记录一次（不崩溃，比基线更安全）；
  - `void GetSocketNames(TArray<FName>& OutNames) const`；`QuerySupportedSockets` 不可覆盖组件 API，但可提供对应枚举供 UI。
- 同名冲突规则：**显式 `Sockets` 列表优先覆盖根组件 Socket**（文档与测试一致）；`GetSocketTransform` 按命中来源（列表/根）返回对应合成变换；`QuerySupportedSockets` 等价 API 合并去重。

## 7. 调试、HUD、诊断与性能

### 7.1 控制台变量（CVar，全部默认 0/关闭，除显式说明）

| CVar | 默认 | 说明 |
|---|---:|---|
| `Cirrova.LogPhysicsStats` / `Cirrova.LogPhysicsStatsInterval` | 现有（0 / 1.0） | 保留 |
| `Cirrova.LogTelemetry` | 现有 0 | 保留 |
| `Cirrova.SuspensionSlopeAssist` | 现有 0 | 保留 |
| `Cirrova.Debug.Draw` | 0 | 全局开启调试绘制（与组件 `bDrawDebug` 或） |
| `Cirrova.Debug.ShowSuspensionRaycasts` | 0 | 绘制悬挂探针射线/球扫 |
| `Cirrova.Debug.SuspensionRaycastsEnabled` | 1 | 物理开关（非纯显示）：0 时跳过悬挂射线并退化为自由悬挂/不产生接触（对照实验；文档标注会改变物理结果） |
| `Cirrova.Debug.DisableForces` | 0 | 调试：禁用模块/气动/回退显式力（对照约束结果） |
| `Cirrova.Debug.ShowForces` | 0 | 绘制力向量（含缩放） |
| `Cirrova.Debug.ForceDrawScale` | 0.01 | 力绘制缩放 |
| `Cirrova.Debug.ShowMass` | 0 | 显示质量/惯量摘要 |
| `Cirrova.Debug.DumpModuleTree` | 0 | 输出计划/模块表 |
| `Cirrova.Net.EnableStateData` | 1 | 状态复制总开关（调试） |
| `Cirrova.Net.LogSer` | 0 | 网络序列化调试日志（等同 `Cirrova.Net.Log` 细分） |
| `Cirrova.Debug.ShowWheelData` | 0 | 绘制轮心/接触/载荷文字 |
| `Cirrova.Debug.ShowWheelCollisionNormal` | 0 | 绘制接触法线/力矢量 |
| `Cirrova.Debug.ShowRaycastMaterial` | 0 | 命中材质摩擦文字 |
| `Cirrova.Debug.ShowSuspensionLimits` | 0 | 绘制行程限位 |
| `Cirrova.Debug.DisableAnim` | 0 | 禁用动画更新 |
| `Cirrova.Debug.FrictionOverride` | 0 | >0 时覆盖地面摩擦（同时作用于动/静摩擦）；0 关闭 |
| `Cirrova.Debug.ShowDebugHUD` | 0 | 开启 `showdebug` 页面（或依赖引擎 showdebug 名称） |
| `Cirrova.Debug.ForceSingleThread` | 1 | 当前单线程；未来并行开关保留位（未实现并行时忽略） |
| `Cirrova.Net.Log` | 0 | 网络序列化/重演统计日志（见 04） |
| （网络上限） | 常量 | `MaxChannels/MaxUnits/MaxValuesPerUnit/MaxSerializedBytes` 为代码常量，不暴露 CVar |

### 7.2 ShowDebugInfo

- 在模块启动/调度器 `PostInitialize` 时向 `AHUD::OnShowDebugInfo`（静态多播，签名 `void(AHUD*, UCanvas*, const FDebugDisplayInfo&, float& YL, float& YPos)`）绑定/解绑（对称，使用模块/子系统生命周期单一归属，避免每次 World 重复绑定）；按 `HUD->GetWorld()` 过滤到该 World 的调度器，遍历其已注册载具（只读 GT 列表）；当 HUD 显示 debug 名（例如 `showdebug Cirrova`）时输出：
  - 车辆摘要：速度、挡位、RPM、扭矩、接地、修订号、耦合模式、子步/求解器步长、本地控制/网络状态；
  - 逐轮摘要（复用 `GetWheelDebugText`）；
  - 模块效应器调试字符串（来自最新输出，非 PT 直接访问）；
  - 分页/翻页可通过 CVar 或按键扩展（如 F1 切换页：Basic/Wheels/Friction/Suspension/Transmission；实现按阶段）。
- 保留组件 `LogDebugSnapshot` 与 `GetWheelDebugText` 文本输出（更新新字段）。

### 7.3 调试绘制

- 组件 `bDrawDebug` 现有每帧 GT 使用 `WheelStates` 绘制（射线、弹簧长度、接触点、法线、轮胎力）；扩展：
  - 绘制悬挂行程限位/轮心/速度/转向角；
  - 绘制地面反力/防倾力/模块力（若可读输出）；
  - 命中材质摩擦（`GroundFriction`）文本；
  - 受 CVar 开关控制（`Cirrova.Debug.*`）或组件属性。
- PT 侧 `FDebugDrawQueue` 可选：基线在 PT 绘制射线；我们的 GT 绘制已基于同步遥测，足以满足调试；若需零延迟可在 PT 以 `FDebugDrawQueue::GetInstance()` 绘制，标注仅调试构型。计划：GT 绘制为主，PT 队列作为 P2 可选。

### 7.4 诊断扩展（`UCirrovaDiagnostics`）

保留现有静态函数；新增：
- `GetRegisteredVehicleCount`、`GetActiveWheelConstraintCount`、`GetLastPhysicsStepMs`、`GetAveragePhysicsStepMs`、`GetPeakPhysicsStepMs`（现有）；
- `GetLastPreSimulateMs`、`GetLastPostSolveMs`（补充阶段耗时）；
- `GetResimulatedFrameCount` / `GetNetworkSerializationErrorCount`（网络诊断，可经调度器统计）；
- `GetTotalWheelCount`（可选，纯诊断无需暴露）；
- 组件级诊断可经遥测/日志。
- 调度器统计更新线程安全（只 GT 写；读取仅 GT）。

### 7.5 性能测量

新增 `FCirrovaPerformanceMeasure`（纯 C++，置于 `CirrovaEngine` 或 `Cirrova` 工具头，可单元测试）：

- 指标：0→30 mph、0→60 mph、四分之一英里（402.336 m）、30→0 mph、60→0 mph；
- 状态：每项 `bComplete`、时间（s）、距离（m）；运行计时按车辆速度方向阈值触发（从静止/低于阈值开始，达到/超过目标速度停止；减速从 ≥ 起始速度开始，降到 0 停止；四分之一英里从静止到累计前进距离达到时停止）；
- API：`Reset()`、`Update(DeltaTime, SpeedMps, ForwardDistanceM)`（或逐帧位置计算距离）、查询各项；
- 推进：GT 后处理按物理时间步更新：使用原始输出的 `ForwardSpeedMps`/`ChassisLocationCm` 与 `SolverDeltaTime`（多子步时用该帧累计物理步长或逐输出摊分；固定用物理 dt 而非渲染 dt 以保证公平；速度/位置非有限则跳过该次更新）；
- 组件属性 `bMeasurePerformance`、API `GetPerformanceMeasure()`、`ResetPerformanceMeasure()`；Blueprint 只读查询；无效/非有限输入跳过。
- 边界：重复起步/中途数据异常（速度回退）按状态机重置或完成；距离用位移投影到初始前进方向（接地时）；文档说明近似。

## 8. 对外 API 与兼容性

### 8.1 新增/修改组件 API（BlueprintCallable/Pure/Assignable 标注按实现）

- 输入：`SetClutch/SetBoost/SetPitch/SetRoll/SetYaw/SetReverse/SetEngineEnabled`、`SetGearInput`、`ResetTransmissionToNeutral`、`SetInputBool/Integer/Axis1D/Axis2D/Axis3D`（支持 BufferAction）、`SetStateBool/Integer/Float/Vector2D/Vector3D`、`SetInputProducerClass`、`GetInputProducer`、`SetControlEnabled/SetControlsEnabled/SetAllControlsEnabled/IsControlEnabled/GetDisabledControls`、`SetInputQuantizationSteps`、`AddInput`（命名通道声明）、`StartInputRecording/StopInputRecording/StartPlayback/StopPlayback`。
- 拓扑/模块：`TryRebuildTopology(FString& OutError)`、`SetWheelEnabled(int32 WheelIndex, bool bEnabled)`、`TryApplyParts(const TArray<FCirrovaPartSnapshot>&, FString& OutError)`、`GetAppliedModuleRevision`（现有扩展为计划修订）、模块事件委托、`GetModuleExecutionMode`（现有）。
- 状态/遥测：见 4.2；事件见 5；`GetSocketTransform/HasSocket/GetSocketNames`；`GetPerformanceMeasure/ResetPerformanceMeasure`；`ResetVehicleState`、`TeleportVehicle`。
- 视觉：`GetVisualBindings/SetVisualBindings`、`ApplyVisualBindings()`（绑定解析/重置基准）。
- 诊断：`LogDebugSnapshot`、`GetWheelDebugText` 扩展；`GetMaterialDebugText`（可选，非必须）。
- 蓝图事件：全部动态委托（接地、逐轮触地、换挡、打滑、触底、锁止、模块增删、修订应用）。
- 兼容注意：
  - `SetGear(int32)` 继续接受 0/正挡（旧测试）；负值现在支持倒挡；非有限/越界钳制；
  - `SetSteering` 输入正左语义不变；
  - `WheelConfigs` 默认值不变；新字段默认值保持行为不变（见 02 §0.4）；
  - `GetAppliedModuleRevision`：保持返回最大已应用修订；拓扑重建也递增此修订；
  - `SetModuleTrigger`/`SetTriggerChannel` 继续写 0/1（新内部层级支持浮点）；`TrySetModuleGraph`/JSON 结构不变，新参数自动通过 schema；`GetAppliedModuleRevision` 修订规则见 01 §3.1。

### 8.2 序列化/JSON 兼容

- 模块图/控制图 JSON schema 版本字段不变（`SchemaVersion=0`）；新增模块参数 schema 向后兼容（旧文档缺参数用默认值）；
- 若引入新字段（模块动画/视觉绑定不进入 JSON；保留在组件 UPROPERTY，由关卡/蓝图序列化）；
- 新 USTRUCT 属性全部加 UPROPERTY 并给合理默认；不改变已有 UPROPERTY 名称/类型（避免资产破坏）。

### 8.3 编辑器/运行时设置

- 新字段显示在组件分类（`悬架`/`车轮`/`转向`/`轮胎`/`传动`/`气动`/`视觉`/`调试`/`网络`），内容中英文 `DisplayName` 与现有风格一致；
- 校验错误在 BeginPlay/物理状态创建日志给出可读信息；不因编辑器非法中间值崩溃（运行时以校验结果为准；编辑器仅限制 UI）。

## 9. 表现层线程与生命周期清单

| 项 | GT 写 | PT 写 | 跨线程读取 | 清理点 |
|---|---|---|---|---|
| 视觉绑定/基准变换 | ✓ | ✗ | 动画代理快照 | EndPlay / 绑定变更 / 组件重建 Plan |
| WheelStates/Telemetry | ✓（后处理） | ✗（PT 输出值语义） | 无（仅 GT） | EndPlay |
| 插值快照/模块动画数据 | ✓ | ✗ | 动画线程（锁/双缓冲） | 销毁/停用动画 |
| 声音参数/事件缓存 | ✓ | ✗ | 无 | EndPlay（解绑事件/委托） |
| 点火状态 | ✓（权威/复制） | ✗ | 无 | EndPlay 计时器 |
| Widget/View 绑定 | ✓ | ✗ | 无 | EndPlay 定时器/移除控件 |
| 调试绘制、性能测量 | ✓ | ✗ | 无 | EndPlay |
