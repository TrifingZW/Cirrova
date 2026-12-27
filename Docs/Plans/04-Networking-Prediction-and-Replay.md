# 网络物理预测、重演与回放方案

日期：2026-12-27
配套：`00-Baseline-Capability-Matrix.md`、`01-Architecture-and-Core-Runtime.md`、`02-Vehicle-Subsystems.md`、`03-Presentation-and-Interfaces.md`、`05-Implementation-Roadmap-and-File-Map.md`、`06-Cross-Check-and-Verification-Log.md`

## 1. 目标与范围

### 1.1 目标

在 Cirrova 既有确定性求解路线之上，接入 UE 5.9 的 **Chaos Network Physics 预测**（`UNetworkPhysicsComponent`）：

1. 本机玩家控制（本地控制）时输入进入模拟并上报；服务器权威模拟并广播输入/状态；
2. 客户端本地预测；收到服务器状态后比较/回滚重演；
3. 重演期间使用历史输入与状态，输出/事件不泄漏到游戏线程表现层；
4. 状态覆盖所有影响后续积分的单元与运行态，保证重演可复现；
5. 网络数据格式严格有界，损坏/恶意包不会崩溃、越界或静默破坏状态。

### 1.2 范围边界

| 项 | 决策 |
|---|---|
| 传统 RPC 属性复制/非预测联机 | **不纳入**（与 Singularis 决策一致；只实现 Network Physics 预测路径） |
| 独立服务器 + 预测客户端 | 支持；专用服务器无本地控制方，输入来自客户端历史 |
| 监听服务器（客户端兼服务器） | 支持；本地控制按 `UNetworkPhysicsComponent` 判定 |
| 进程重启持久化/存档 | 不在本计划（可由状态快照 API 扩展） |
| 网络带宽极限优化（Iris NetToken 压缩） | 功能实现优先；NetToken 作为可选 M6 优化项（见 §3.6） |
| 非 Physics 物理对象（如骨架多体） | 不支持（单刚体/Cluster Union 根，见 01 文档） |

## 2. 引擎能力与接入点（UE 5.9 实际接口）

核对依据：

- `Engine/Source/Runtime/Engine/Public/Physics/NetworkPhysicsComponent.h`：
  - `FNetworkPhysicsData`（继承 `FNetworkPhysicsPayload`，`GENERATED_USTRUCT_BODY`）；虚函数为 `ApplyData(UActorComponent*)`、`BuildData(const UActorComponent*)`、`InterpolateData(const FNetworkPhysicsData& MinData, const FNetworkPhysicsData& MaxData)`、`DecayData(float)`、`MergeData(const FNetworkPhysicsData&)`、`ValidateData(const UActorComponent*)`、`CompareData(const FNetworkPhysicsData&)`；成员 `DeltaSourceData`、`bIsUsingDeltaSerialization`、`ImplementationComponent`（`TStrongObjectPtr<UActorComponent>`）。
  - **没有** 虚 `NetSerialize`/`DeltaNetSerialize`；序列化由 `TNetRewindHistory::NetSerializeData` 经 `ScriptStruct->StructFlags & STRUCT_NetSerializeNative` 调用 CppStructOps 的**非虚成员** `bool NetSerialize(FArchive& Ar, UPackageMap* Map, bool& bOutSuccess)`；因此数据必须是 `USTRUCT()` + `GENERATED_BODY()`，并特化 `TStructOpsTypeTraits<T>`：`WithNetSerializer = true`；delta 逻辑在 `NetSerialize` 内读取 `bIsUsingDeltaSerialization`/`DeltaSourceData`。
  - `CompareData` 默认返回 `true`（不触发重演）；必须实现值比较；`ValidateData` 默认空实现；`IsDefaultState` 在 5.9 `FNetworkPhysicsData` 中不存在。
  - `UNetworkPhysicsComponent`：`CreateDataHistory<PhysicsTraits>(UActorComponent* HistoryComponent)`（legacy 路径，要求 `PhysicsTraits::InputsType/StatesType` 为上述 USTRUCT）；`CreateDataHistory<Input,State>(TNetworkPhysicsInputState_Internal*, TNetworkPhysicsInputState_External*)`（新接口，可选）；`GetStateHistory_External/Internal`、`GetInputHistory_External/Internal`、`SetIsRelayingLocalInputs`、`IsLocallyControlled`、`SetCompareStateToTriggerRewind`、`SetCompareInputToTriggerRewind`；依赖自身 `OnRegister/InitializeComponent` 建立内部异步组件后才能创建数据历史。
- `Engine/Source/Runtime/Experimental/Chaos/Public/Chaos/SimCallbackObject.h`：
  - `ESimCallbackOptions`：`Presimulate`、`Rewind`、`PostSolve`、`InjectInputsExternal`、`ProcessInputsExternal`、`ProcessInputsInternal` 等；
  - `OnInjectInputs_External(int32 PhysicsStep, int32 NumSteps)`（需启用 `InjectInputsExternal`）、`OnProcessInputs_Internal(int32 PhysicsStep)`（需启用 `ProcessInputsInternal`）；
  - `TSimCallbackObject` 内部线程执行 `OnPreSimulate_Internal`/`OnPostSolve_Internal`，`GetDeltaTime_Internal()`/`GetSimTime_Internal()` 可供时间戳使用。
- 引擎实现调用点（核对用）：
  - `NetworkPhysicsComponent.cpp` 中 legacy 数据在 **PT** 调用 `ApplyData`（`PreProcessInputs_Internal`）与 `BuildData`（`PostProcessInputs_Internal`），参数为 `UActorComponent*`（`ImplementationComponent`）；
  - `GetStateHistory_Internal()` 直接返回 PT 成员 `NetworkPhysicsComponent_Internal->StateHistory` 的引用，**不得在 GT 遍历/修改**；`RemoveDataHistory/AddDataHistory` 是异步标志，不是同步完成；
  - `FPhysicsSolverBase::GetRewindCallback()` 只返回 `IRewindCallback*`，不能强转 `FNetworkPhysicsCallback`。
- 基线能力参照：ChaosModularVehicle `ModularVehicleBaseComponent.cpp`（创建网络组件/数据历史/本地控制/状态历史）、`ChaosSimModuleManagerAsyncCallback.cpp`（`FNetworkModularVehicleInputs/States`、`ProcessInputs_Internal`、`IsResimming` 处理）；Singularis `SingularisMorphVehicleSimulationComponent.cpp`（物理状态生命周期、本地控制、网络状态应用锁）。

接入前提：`Chaos::FPhysicsSolverBase::IsNetworkPhysicsPredictionEnabled()` 为真（且引擎实际安装了 `FNetworkPhysicsCallback`）；未启用时全部网络路径短路，组件保持单机行为。

## 3. 数据类型设计

### 3.1 公共定义（`Private/CirrovaNetworkPhysics.h`）

```text
常量：
  FCirrovaNetworkLimits::MaxChannels = 64
  MaxUnits = 64
  MaxValuesPerUnit = 16
  MaxSerializedBytes = 32 * 1024
  ProtocolVersion = 1

FCirrovaNetworkChannelValue {
  uint32 ChannelId;        // 稳定哈希（FNV-1a 32，基于 FName 字符串 UTF-8；避免发送 FName 表）
  uint8 Type;              // 0 Bool, 1 Int, 2 Float, 3 Vector2
  int32 IntValue; float FloatValue; float Vec[2];
}
FCirrovaNetworkControlSnapshot {
  float Throttle, Steering, Brake, Handbrake, Clutch, Boost, Pitch, Roll, Yaw;
  int32 Gear;
  uint32 Flags;            // bKeepAwake, bReverseRequest, ChangeUp, ChangeDown, bNeutralReset, bEngineEnabled, bIsLocallyControlled?（输入侧）
  TArray<FCirrovaNetworkChannelValue> Channels;   // 上限 MaxChannels，按 ChannelId 严格升序唯一
  TArray<FCirrovaNetworkChannelValue> States;     // 上限 MaxChannels
  uint32 QuantizationSteps; // 0=未量化；>0 量化级数（仅信息/调试）
  int32 InputTimestamp;
}
```

- 哈希通道映射：本地按 `FName`→`ChannelId` 表注册；哈希碰撞注册时拒绝第二个并告警；未知哈希丢弃并计数（限频日志）。输入只承载 GT 产出的**最终帧**（已闸门/平滑/量化）；录制/回放/网络一致。

### 3.2 输入数据 `FCirrovaNetworkInputs : public FNetworkPhysicsData`

**必须**：
```cpp
USTRUCT()
struct FCirrovaNetworkInputs : public FNetworkPhysicsData
{
    GENERATED_BODY()
    // 字段（普通 UPROPERTY 或非反射 POD；序列化在自定义 NetSerialize 中完成）
    FCirrovaNetworkControlSnapshot Control;
    uint32 ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;

    virtual void ApplyData(UActorComponent* NetworkComponent) const override;
    virtual void BuildData(const UActorComponent* NetworkComponent) override;
    virtual void InterpolateData(const FNetworkPhysicsData& MinData, const FNetworkPhysicsData& MaxData) override;
    virtual void MergeData(const FNetworkPhysicsData& FromData) override;
    virtual void DecayData(float DecayAmount) override;
    virtual void ValidateData(const UActorComponent* NetworkComponent) override;
    virtual bool CompareData(const FNetworkPhysicsData& PredictedData) override;

    bool NetSerialize(FArchive& Ar, class UPackageMap* Map, bool& bOutSuccess); // 非虚，StructOps 调用
    const FString DebugData() override;
};
template<> struct TStructOpsTypeTraits<FCirrovaNetworkInputs> : TStructOpsTypeTraitsBase2<FCirrovaNetworkInputs>
{ enum { WithNetSerializer = true }; };
```

方法语义：
- `ApplyData(NetworkComponent)`（**PT 调用**）：`Cast<UCirrovaVehicleComponent>` 失败则静默返回；通过组件稳定指针访问 `FCirrovaNetworkBridge`（见 §5.2）将输入写入 `AppliedNetworkInput` 槽（加锁/原子发布），不访问 GT 侧对象成员；调用后若非重演且本地控制，供本步或历史帧使用。
- `BuildData(NetworkComponent)`（**PT 调用**）：从 `FCirrovaNetworkBridge` 读取当前 PT 输入快照（本机/网络已确定的控制帧），写入 `Control`。
- `InterpolateData(Min, Max)`：连续控制线性插值；离散 int/gear/bool 取较近端（`bIsUsingDeltaSerialization` 与记录顺序按引擎语义）；通道按 `ChannelId` 交集插值、缺失取较近端；`ProtocolVersion` 取 Max；`InputTimestamp` 取 Max。
- `MergeData(From)`：合并相邻输入帧（同一模拟 tick 多帧输入）：连续值取平均 `(a+b)*0.5`、布尔 OR、离散取较新（引擎约定，见 `FNetworkPhysicsData::MergeData` 注释）；同时保留较高 `InputTimestamp` 与脉冲标志 OR。
- `DecayData(DecayAmount)`：连续控制按 `(1 - clamp(DecayAmount,0,1))` 向中性 0 线性缩放；离散/脉冲不衰减；结果有限性校验。
- `ValidateData(NetworkComponent)`（服务器端）：拒绝/钳制越界控制值（Throttle/Brake/Handbrake/Clutch 钳 [0,1]，Steering/Pitch/Roll/Yaw 钳 [-1,1]，Gear 按可用挡位钳制，通道数量/类型/值清洗，非有限归中性）；修改后的数据由服务器回传客户端。
- `CompareData(Predicted)`：逐字段比较连续量绝对误差 ≤ 容差（如控制输入 `1e-3`；状态记录按字段容差），离散/通道比较相等；返回 false 触发重演。
- **NetSerialize**（非虚成员）：
  - `Ar.IsSaving()`：若 `bIsUsingDeltaSerialization && DeltaSourceData`，按 `DeltaSourceData` 计算字段位图/通道差异（新增/删除/修改）写增量；否则写完整数据。
  - `Ar.IsLoading()`：先读版本与压缩标志（delta/full）；若 delta 且 `DeltaSourceData` 存在，从源复制后应用差异；否则完整读取到**局部临时对象**；读取过程逐步校验（见 §4）；全部成功后才 `*this = MoveTemp(Tmp)` 并 `bOutSuccess=true`；失败 `bOutSuccess=false; Ar.SetError();`，不修改已有字段。
  - 编码：计数用 `SerializeIntPacked` 或 `uint16/uint32` 固定宽度；浮点有限性校验；通道按 `ChannelId` 严格升序（读取时检查递增与唯一）；不使用名称表。`DeltaSourceData` 类型必须匹配（`FCirrovaNetworkInputs`），否则按完整数据/失败处理。

### 3.3 状态数据 `FCirrovaNetworkState : public FNetworkPhysicsData`

同一 USTRUCT/StructOps 规则；字段：

```text
FCirrovaNetworkStateRecord {
  uint32 KeyHash;       // 稳定键哈希（构建器 StableKey）
  uint32 TypeHash;      // 记录类型/语义哈希
  uint16 Version;       // 记录结构版本
  uint8  FieldCount;    // <= MaxValuesPerUnit
  float  Values[16];    // 固定上界，按 FieldCount 有效
}
FCirrovaNetworkState {
  uint32 ProtocolVersion;
  uint32 LayoutHash;    // 当前计划稳定键/类型集合哈希（不匹配时按键尽力映射，见 §4）
  TArray<FCirrovaNetworkStateRecord> Records; // 按 KeyHash 严格升序唯一，数量 <= MaxUnits
  // 方法同上：ApplyData/BuildData/InterpolateData/MergeData/DecayData/ValidateData/CompareData/NetSerialize/DebugData
}
```
- `ApplyData`（PT）：验证记录后写入 `FCirrovaNetworkBridge::AppliedNetworkState` 槽；PT 在下个步边界（含重演帧）按稳定键应用，不直接访问模拟器（跨线程安全）。
- `BuildData`（PT）：从 `FCirrovaNetworkBridge` 读取 PT 当前状态记录快照（当前步，重演帧也更新）复制。
- `InterpolateData`：连续字段线性插值、离散字段（挡位/布尔/计时状态取较近端；记录级按 KeyHash 交集匹配，缺失取较近端/保留）；`DecayData` 对状态不衰减（空实现）；`MergeData` 取较新记录（`InputTimestamp`/帧序）；`ValidateData` 清洗/限制数值范围/有限性；`CompareData` 逐记录逐字段容差比较。
- `NetSerialize`：与输入相同的安全读取与 delta（记录级 presence + 变化字段位图；新增/删除/修改）；delta 源类型不匹配则回退完整序列化。

**状态内容权威清单**（与 01 §4.3 一一对应；全部决定后续确定性积分）：

| 记录键 | 字段（Values[]，≤16） | 说明 |
|---|---|---|
| 旋转端口键（`Engine.*`/`Motor.*`/`Clutch.*`/`Gearbox.*`/`Axle.*`/`Wheel.*.Shaft`） | `[AngularVelocityRadPerSec]` | 容器载荷角速度（按稳定键迁移） |
| `Gearbox.Main` | `[CurrentGear, TargetGear, ShiftTimer, ShiftFromGear, HysteresisTimer, LastEngagedGear, bHasGearShiftBaseline, bNeutralRequested, bAutoShiftArmed]`（整数/布尔以 float 存，文档标注） | 手动/自动换挡状态 |
| `Clutch.Main` | `[Engagement, SlipRadPerSec]`（Engagement 可由输入重算，仍保留作一致性检查） | 离合器状态（含在 01 §4.3） |
| `Wheel.<StableId>.Runtime` | `[WheelAngleRad, SteeringCurrentRad, SteeringTargetRad, ABSModulation, AutoHandbrakeActive(0/1)]` | 轮角/转向/ABS/自动手刹 |
| `PrimeMover.Main` | `[Enabled(0/1), IdleCreepActive(0/1), OverRev(0/1), LastTorqueNm, RevRateLimited(0/1)]` | 原动机运行态（总扭矩可由载荷/输入推导，保留净扭矩用于一致性） |
| `Module.<StableId>` | 模块自定义定长值（≤16） | 仅声明持久状态的模块；翼面/推进器无积分状态默认不记录 |
| `Runtime.EventBaseline`（可选） | 逐轮触地/滑移/触底/锁止的上一状态位（打包为 float/位掩码） | 仅用于跨重建/重演后边沿一致性；重演帧不广播事件，可省略；计划保留以支持 GT 连续比较 |

> 不在状态中：接触点/法线（由几何重新解算；重演使用射线缓存）、阻挡对象集合（GT 输入）、视觉/动画数据、调试缓存、事件队列。

### 3.4 Trait 与注册

```cpp
struct FCirrovaNetworkPhysicsTraits {
    using InputsType = FCirrovaNetworkInputs;
    using StatesType = FCirrovaNetworkState;
};
```
组件物理状态就绪且网络组件已注册后调用 `NetworkPhysicsComponent->CreateDataHistory<FCirrovaNetworkPhysicsTraits>(this)`；销毁时 `RemoveDataHistory()`。

### 3.5 序列化安全规范（强制）

| 风险 | 规则 |
|---|---|
| 攻击性计数导致巨额分配 | 所有 `Count` 读取后立即与 `MaxChannels/MaxUnits/MaxValuesPerUnit/MaxSerializedBytes` 比较，超限整包失败；不得按包内计数直接 `SetNum` 无上限；`Reserve(min(Count,Max))` |
| 负索引/越界 | 有符号字段（Gear、枚举）读取后校验范围；所有索引访问前 `IsValidIndex`；负值拒绝或钳中性 |
| 数组长度不一致 | 记录数/字段数/通道数/类型/衰减等需要一致的数组长度校验，不一致整包失败 |
| 键重复/乱序 | 通道/记录 `KeyHash` 必须严格升序（或严格升序 + 唯一）；违反整包失败 |
| 协议/布局/版本 | `ProtocolVersion` 不符整包拒绝（限频告警）；`LayoutHash` 不符按键记录级应用（未知键跳过并计数）；单记录 `Version` 不符跳过该记录；记录 `TypeHash` 不符按未知键处理 |
| 非有限浮点 | 读取后 `FMath::IsFinite` 检查；控制值清洗为中性；状态核心字段非有限整包失败（不传播 NaN） |
| 大包/预算 | 读取按 `MaxSerializedBytes` 递减预算；每条字符串/调试数据（如有）长度受限；预算耗尽失败 |
| 半更新 | 读取到局部临时对象，全部校验通过后一次性赋值；状态应用先验证所有记录可映射/可写（数值有限、字段数匹配）再统一写入，失败保持旧状态 |
| 日志风暴 | 失败/丢弃日志限频（首次 + 计数汇总，每秒最多一次），使用 `LogCirrova`（Verbose/Warning 分级） |
| Archive 状态 | 任何失败 `Ar.SetError()`，`bOutSuccess=false`，调用方停止解析 |

### 3.6 NetToken 集成（可选优化）

第一版以自定义有界序列化为准，功能不依赖 NetToken。若后续需要降低带宽/适配 Iris：
- 增加 `FCirrovaNetworkInputNetTokenData` / `FCirrovaNetworkStateNetTokenData`（`USTRUCT` + `UE_NET_NETTOKEN_GENERATED_BODY` + `UE_NET_DECLARE_NAMED_NETTOKEN_STRUCT_SERIALIZERS`）；
- 调度器监听 `FWorldDelegates::OnNetDriverCreated` 与 `World->GetNetDriver()->OnNetTokenStoreReady`，过滤 `World == GetWorld()`，幂等注册 `TStructNetTokenDataStore`，记录句柄并在 `Uninitialize` 对称解绑；
- `Build.cs` 加 `NetCore` + `SetupIrisSupport(Target)` 时才启用；未启用/无 Iris 时回退完整序列化。

## 4. 网络数据与线程模型

### 4.1 `FCirrovaNetworkBridge`（PT 安全边界）

组件持有唯一桥对象（`TSharedPtr<FCirrovaNetworkBridge>`，在 `CreateDataHistory` 前创建、`RemoveDataHistory` 后释放；指针在数据历史生命周期内稳定，`ApplyData/BuildData` 仅访问桥而不触碰 UObject 其他成员）：

```text
FCirrovaNetworkBridge {
  FCriticalSection Lock;
  // 输入
  FCirrovaNetworkControlSnapshot LatestLocalInput;    // GT -> PT 通过异步输入同步，PT 步首更新
  FCirrovaNetworkControlSnapshot AppliedNetworkInput; // ApplyData（PT）写入
  bool bHasAppliedNetworkInput;
  // 状态（数据镜像）
  FCirrovaNetworkState CurrentState;                  // PT 每步末生成（含重演帧，供 BuildData）
  FCirrovaNetworkState AppliedNetworkState;           // ApplyData（PT/外部）写入
  bool bHasAppliedNetworkState;
  // 控制标志
  std::atomic<bool> bLocallyControlled{false};
  std::atomic<bool> bResimming{false};
  std::atomic<int32> PendingStateApplyRevision{0};
}
```

- **写入者**：GT 在异步输入拷贝时更新 `LatestLocalInput`（或 PT 在 PreSimulate 从 `FCirrovaVehicleAsyncInput` 直接取，不额外存 GT 副本）；PT 的 `ApplyData` 更新 `AppliedNetworkInput`/`AppliedNetworkState`；PT 每步末更新 `CurrentState`；PT `PreSimulate` 消费 `Applied*` 后清标志。
- **读取者**：PT `PreSimulate`/`ProcessInputs` 读以上；`BuildData`（PT）读 `CurrentState`（与输入对应帧）或 `AppliedNetworkInput`（视引擎调用时序，M0 编译探针 + M6-1 集成测试确认具体调用点）；`ApplyData` 读/写桥；GT 只更新标志/异步输入，不直接访问模拟器。
- **GetStateHistory/SetSimState**：不再在 GT 访问 `GetStateHistory_Internal`/`GetStateHistory_External` 做历史帧结构重建（记录自描述，旧帧按 §3.5 规则跳过不匹配项）；`NetworkPhysicsComponent` 自己管理历史与帧序。

### 4.2 本地控制优先级（唯一规则）

`IsLocallyControlled()` 判定顺序（短路）：
1. `Owner` 为 SimulatedProxy（`GetLocalRole() == ROLE_SimulatedProxy` 或 `GetOwnerRole() == ROLE_SimulatedProxy`）→ **false**（强制防误标，覆盖显式声明）；
2. 显式声明 `bHasLocalControlOverride` → 使用声明值；
3. 预测开启且网络组件有效 → `NetworkPhysicsComponent->IsLocallyControlled()`；
4. 预测关闭 → 单机默认 true（或若 Owner 有本地玩家控制器 Possess 的 Pawn 判断，但对普通 Actor 默认本地以兼容旧行为）。

`SetLocallyControlled(bool)`：写入 override（仅非 SimulatedProxy 生效，否则忽略并限频告警一次）；预测开启时同步 `SetIsRelayingLocalInputs(Effective && !SimulatedProxy)`；`SetIsRelayingLocalInputs` 需要 Actor 归属本地客户端（引擎要求），否则记录告警。
- 本地控制变化时同步桥标志与网络组件中继标志。

## 5. 组件、调度器与 PT 接入流程

### 5.1 组件生命周期

1. **创建网络组件**（不要放在 CDO/构造函数按 Solver 运行时状态决定）：
   - 在 `OnRegister`/`BeginPlay`（GT，运行时）检查 `Chaos::FPhysicsSolverBase::IsNetworkPhysicsPredictionEnabled()`；为真时在 Owner 上创建 `UNetworkPhysicsComponent`（`NewObject<UNetworkPhysicsComponent>(GetOwner(), TEXT("CirrovaNetworkPhysics"))`），`SetNetAddressable()`、`SetIsReplicated(true)`，并 `RegisterComponent()`（或 `AddInstanceComponent` 后注册——实现时以 UE 5.9 组件注册时序验证；确保其 `OnRegister/InitializeComponent` 完成、内部异步组件就绪）；赋值给 `TObjectPtr<UNetworkPhysicsComponent> NetworkPhysicsComponent`（UPROPERTY）。
   - 若 Owner 已有适用的 `UNetworkPhysicsComponent` 可复用（显式配置优先），避免重复创建；创建/注册失败 → 告警一次并退回本机路径（不启用数据历史）。
2. `OnCreatePhysicsState`：
   - 先按 01 §7.4 完成模拟注册与根解析；
   - 创建桥对象（若为空）；
   - 若预测开启且 `NetworkPhysicsComponent` 已注册/就绪：`CreateDataHistory<FCirrovaNetworkPhysicsTraits>(this)`；根据本地控制同步 `SetIsRelayingLocalInputs`；设置比较/重演引擎开关（`SetCompareStateToTriggerRewind`/`SetCompareInputToTriggerRewind` 按引擎默认/项目配置）。
3. 拓扑/模块计划重建完成：仅更新桥/计划中的稳定键集合与 `LayoutHash`；**不**遍历修改引擎历史结构；旧历史帧将与新布局按键记录级映射（不匹配跳过并计数）。如未来 NetToken 使用，在 GT 侧按当前布局生成 token，不回溯旧帧。
4. `OnDestroyPhysicsState`：`RemoveDataHistory()`（清理网络资源）；清空桥与网络输入/状态槽；保留/清理标志按 03；不销毁网络组件子对象（组件生命周期管理，EndPlay 时按需销毁/注销）。
5. `EndPlay`：幂等执行以上清理；`NetworkPhysicsComponent` 若由本组件运行时创建且注册则注销（`UnregisterComponent`/`DestroyComponent` 按引擎规范），杜绝重复与悬垂。

### 5.2 输入方向

- GT `OnPhysScenePreTick` 正常产出本机最终 `FCirrovaControlFrame` 进入异步输入（`ProduceAsyncInput`），并写入组件 `PendingLocalInputFrame`（GT 字段或经异步输入传入 PT）。
- PT `PreSimulate`（或 `OnInjectInputs_External` 预处理）：
  - 从异步输入取本机最新帧；
  - 若存在 `AppliedNetworkInput`（来自 `ApplyData`）则缓存为该步的网络输入快照；
  - 决定本步输入：`本地控制 && !IsResimming` → 本机帧；否则 → 网络输入（重演/非本地）；若均无 → 中性输入（不沿用本机旧值）。
  - 将决定后的输入写入 `FCirrovaVehicleRuntime` 输入状态并用于本步所有子系统（包括换挡脉冲 `ClearAfterConsumed`：脉冲消费后清零）。
- `BuildData`：将 `FCirrovaNetworkBridge::LatestLocalInput`（或当前模拟输入 `Runtime` 的当前控制帧）复制到 `Control`；服务器/客户端由引擎决定何时发送。

### 5.3 状态方向与重演

1. **正常步**：
   - `PreSimulate` 消费 `AppliedNetworkState`（若有）：先执行计划切换（01 §3.1），再将记录按稳定键写入候选模拟器载荷（`WriteOmega`）与运行态（挡位状态、轮角/转向/ABS/自动手刹、原动机状态、模块持久状态）；写入前校验全部可映射；失败保留旧状态并计数。
   - 执行输入/动力学；`PostSolve` 完成 1D 域、状态更新与输出；在 PT 锁内用当前状态生成 `FCirrovaNetworkState` 写入 `CurrentState`（供 `BuildData`）。
   - 只有非重演帧才填充 GT 可见输出并提交；重演帧输出标记 `bResimulated=true`，调度器丢弃（不更新 WheelStates/事件/动画/修订）。
2. **重演步**：
   - 引擎在重演前/中调用 `ApplyData` 将历史输入/状态写入桥（PT）；`OnPreSimulate` 检测 `Solver->GetEvolution()->IsResimming()`（失败则不回退猜测，需按引擎实际 API 验证，M0 探针）并设置桥 `bResimming`；
   - 输入使用 `AppliedNetworkInput`（历史帧）而非本机最新输入；
   - 状态按历史帧回填（`ApplyData` 提供的状态或逐帧状态记录），保证确定性；
   - 射线/接触使用缓存（§5.4）；不更新 GT 输出/事件/修订；`PostSolve` 仍更新 `CurrentState`（引擎比较/历史需要），但 `CurrentState` 不用于 GT 表现；
   - 重演结束（首帧非重演）：恢复本机/网络输入来源，输出照常，修订号为当前计划修订。
3. **逐帧状态保存**：`FCirrovaNetworkState::BuildData`（PT 调用）复制 `CurrentState`；引擎在对应时机写入历史。`CurrentState` 的更新在重演帧也必须反映该帧状态（与引擎比较/历史一致）；GT 可见状态与 `CurrentState` 分离，避免重演中间态泄漏到表现。
4. **重演期间禁止**：PT 不访问 UObject、不广播/排队 GT 事件、不更新动画快照、不更新诊断中仅正常帧统计（可累计重演计数）；所有随机/时间来源必须确定性（输入/帧号/种子）。

### 5.4 重演射线缓存

- 结构 `FCirrovaResimCache`（PT，按稳定键/轮索引）：
  - 仅当预测开启且**非本地控制**（与基线一致；本地控制预测使用客户端自身世界查询结果保持一致即可，缓存可选启用）或在必要时启用；
  - 正常帧对每轮保存 `{bValid, GroundHitWorld, GroundNormalWorld, SurfaceFriction, SurfaceStaticFriction, bDynamicGround, TimeStamp}`；每步更新；命中动态刚体/移动地面时置该载具缓存无效（与基线一致：`bAnyDynamicBodyHit` 使整载具缓存失效）；
  - 重演帧：若该轮缓存有效，用当前底盘变换与缓存地面平面做射线-平面求交重算 `RaycastLength`，材质摩擦沿用；动态地面速度置 0（缓存不保存地面速度）并在文档记录近似；若求交失败/无效 → 回退正常查询；
  - 清除条件：拓扑/轮键变化、物理状态销毁、非重演帧离地、缓存时间超过 N 帧（例如 8 帧或 0.25s）、命中动态刚体、CVar 关闭；
  - CVar `Cirrova.Net.ResimRaycastCache`（默认 1 启用，0 关闭用于对照；基线 `p.ModularVehicle.ResimRaycastCache.Enabled` 默认 false，此处按计划默认 1 但注明差异）。
  - 重演输出不产生 `HitProxy` 关联：地面反力在重演帧不施加/缓存（避免悬垂或重复反力）。

### 5.5 重演计数与诊断

- 调度器/组件维护 `ResimulatedStepCount`、`NetworkApplyFailedCount`、`NetworkSerializeRejectedCount`（原子或 PT->GT 镜像计数），经 `UCirrovaDiagnostics` 查询；CVar `Cirrova.Net.Log` 控制限频日志；不逐帧刷屏。

## 6. 本地控制与权威流程

```text
Authority/Server                       Remote Client (Autonomous Proxy)
  ├─ 本地输入（若监听服务器本地玩家）       ├─ 本地输入生产者 -> 预测输入
  │  或接收客户端输入历史                  ├─ 预测模拟（本地控制=true）
  ├─ 模拟（确定）                          ├─ 上报输入（引擎）
  ├─ 生成状态历史                          ├─ 接收服务器状态 -> 比较/触发 Rewind
  └─ 网络复制状态                           └─ 重演：回填历史输入/状态 -> 重模拟
                                               -> 修正后继续（输出仅正常帧）
Simulated Proxy（其他客户端）
  ├─ 本地控制=false
  ├─ 输入来自服务器/远程历史
  └─ 状态由服务器复制/插值
```

- `CompareData` 由引擎在收到服务器输入/状态时调用（CVar `np2.Resim.Compare...` 或 `SetCompareStateToTriggerRewind`/`SetCompareInputToTriggerRewind` 开启）；返回 false 触发重演；容差策略在 04 §3.2/3.3 固定。
- 预测关闭时不创建网络组件、不调用 `CreateDataHistory`、不改变本机输入/输出路径；无传统 RPC 兜底。

## 7. 回放、录制与确定性（非网络）

### 7.1 输入录制/回放

- `UCirrovaPlaybackInputProducer`：
  - 输入帧序列上限（如 `MaxRecordedFrames = 100000`），超过拒绝追加/截断并告警；
  - 循环/单次；单次结束保持最后一帧或中性由配置（默认保持最后一帧，循环测试用循环）；
  - 回放帧为最终控制快照（已闸门/平滑/量化）；回放时直接作为最终帧跳过平滑/量化，逐帧 1:1 复现；
  - 支持 GT 逐帧产出，或按物理步/求解器帧号索引取值（用于多子步确定性）；索引越界回退最后帧/中性；
  - `Initialize` 时重置缓冲，禁止运行时追加增长。
- 组件 API（GT/测试）：
  - `StartInputRecording()` / `StopInputRecording(TArray<FCirrovaRecordedInputFrame>& OutFrames)`；
  - `StartPlayback(const TArray<...>& Frames, bool bLoop)` / `StopPlayback()`（临时切换生产者并在停止时恢复原生产者）。
- `FCirrovaTestHarness` 支持按固定物理步长/子步运行（`-CirrovaTestFixedStep=` 或项目设置/控制台配置；M0 实测记录命令），录制/回放测试使用固定步长保证确定性。

### 7.2 状态快照 API（进程内/未来持久化）

- `FCirrovaStateSnapshot`：与 `FCirrovaNetworkState` 共用自描述记录格式 + `ProtocolVersion`/`LayoutHash`/`SimTime`；
- `bool TrySaveStateSnapshot(FCirrovaStateSnapshot& Out) const`：GT 请求（若 PT 有最新 `FCirrovaNetworkBridge::CurrentState` 可复制；或在下一物理步请求采集后经回调返回；实现固定为同步复制最近一步快照，语义文档写明“最后完成步”）；
- `bool TryRestoreStateSnapshot(const FCirrovaStateSnapshot& In)`：GT 校验后经异步输入/待处理槽排队，PT 在步边界按键应用（与网络状态同一路径），失败保持旧状态并返回 false/OutError；
- 不承诺跨进程版本迁移；M6 仅保证同进程/同版本往返与确定性重演。

## 8. 测试与验证

### 8.1 自动化

1. **CORE/单元（T67 基础 + CORE）**：
   - 输入/状态 StructOps `NetSerialize` 往返（完整/delta、有源/无源、所有字段、通道/记录排序）；
   - fuzz：截断、超限计数、重复键、乱序键、负索引、NaN/Inf、长度不一致、超大字节预算、未知协议/布局/记录版本 → 安全失败且不修改状态；
   - `CompareData/ValidateData/InterpolateData/MergeData/DecayData` 语义测试；
   - 状态记录覆盖清单测试：每个可积分状态写入记录并能应用回容器/运行态（T69/CORE）。
2. **运行时**：
   - T68：确定性回放（同输入两次运行/重放）；状态保存→恢复；分段重演（用快照回退若干步并按相同输入重放）与连续运行结果一致（容差固定，如位置/速度 ≤1e-3）；
   - T69：状态记录键/版本/协议/布局不匹配行为、未知键跳过、拓扑重建后新帧布局、半更新保护；
   - T70：预测关闭零开销/不创建网络组件；`IsLocallyControlled` 优先级与 SimulatedProxy 防误标（通过测试 fixture 设置角色/override）；组件生命周期创建/销毁幂等。
3. **手工 PIE 验证（编号见 05 §6）**：网络清单包含具体控制台命令与判据。

### 8.2 验收指标

- 单机旧测试全绿；预测关闭时物理/表现零变化。
- 双端（监听服务器 + 2 客户端）在 100ms 延迟、5% 丢包下运行 60 秒：无崩溃、无 NaN、无事件风暴、无持续抖动（位置误差收敛），输入延迟符合引擎预期。
- 非法包测试 100% 安全拒绝；单帧序列化不超过 `MaxSerializedBytes`，记录/通道数低于上限。
- 重演帧不更新 GT 可见输出/事件；正常帧恢复后输出连续（无跳变/积压）。
- T68 同输入/快照重演轨迹在容差内一致。

## 9. 已知限制与后续

1. 仅支持 Network Physics 预测路径；不支持传统 RPC/非预测联机。
2. 专用服务器无渲染/动画/声音；客户端表现由正常帧预测/复制状态驱动。
3. 状态按稳定键哈希映射；拓扑变更后不兼容的旧记录跳过（不回溯改历史帧）；不兼容单元状态会重置。
4. 效率为运行时期望扭矩近似（02 §3.5），非严格热力学损失。
5. 重演射线缓存基于地面平面与静态/非动态地面；动态地面/移动平台重演帧置零地面速度并可能偏离连续模拟（缓存关闭可回退世界查询，代价是确定性与性能）。
6. 观察到的引擎 legacy 数据回调线程与 `BuildData/ApplyData` 时序需在 M0/M6-1 用编译探针 + 单步日志确认；若实际调用点与本文假设不同，以引擎实测为准修订桥的同步点（接口保持 USTRUCT/StructOps 不变）。
7. NetToken 压缩、带宽调优、大规模载具性能为 M6 可选优化/后续。
8. 跨进程状态保存/版本迁移不在本轮交付。
