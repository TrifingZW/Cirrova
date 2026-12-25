# Cirrova

面向 Unreal Engine 5 Chaos 载具插件，使用 liminal 通用载具仿真库。

项目级架构路线见 [载具架构演进路线](../../Docs/载具架构演进路线.md)。

## 定位

- liminal：通用载具仿真库，与引擎无关。
- Cirrova：UE5 插件。物理线程每求解器步推进载具；执行接触检测、坐标换算、约束与力施加；提供蓝图接口、状态输出与调试绘制。

## 功能

- 载具组件：挂载于底盘刚体，按车轮列表装配。
- 模块扩展：`CirrovaModules` 提供命令缓冲、带端口/执行模式/参数 schema 的模块注册表，以及 `Firework`、`Thruster`、`Balloon`、`Umbrella`、`Propeller` 效应器；模块在物理线程只写命令缓冲，不直接访问 Chaos 或 UObject。
- 控制图：宿主侧独立控制图文档（Input/Sensor/Constant/Math/Logic/Control/Output，含 PID/Delay/Memory/RateLimit/Filter/StateMachine），游戏线程在物理预步求值，输出映射到既有命名触发通道；与物理图分开存储、编译与序列化。
- 物理线程集成：宽相候选在游戏线程收集，窄相射线/球体/轮宽包络在物理线程执行。
- 悬挂：默认映射为 Chaos 原生悬挂约束，弹簧沿真实悬挂轴作用；支持压缩/回弹分向阻尼、行程刚度曲线、渐进限位与预载；创建失败的轮次回退为射线弹簧力。轮胎求解器约束与悬挂开关解耦。
- 轮胎：求解器约束为主，外力回退为备用。纵向按轮面/地面速度目标求解，侧向按零相对速度求解；两轴共享可配置轴比的载荷敏感摩擦椭圆，低速在动/静摩擦界之间过渡；地面物理材质动/静摩擦参与合并。纵向有效质量包含轮端 `J_eff`，纵/侧向各有一阶松弛。无驱动输入且低速时，适配层以位移残差回退接触平面内位移并清除角速度，保持坡上静止。
- 动力与操控：发动机扭矩曲线、怠速、发动机制动曲线（适配层）、变速箱、差速器限滑（前/后/中央）、阿克曼转向与速率限制、手刹（后轴）、扭矩矢量、ABS/TCS（默认关闭）。
- 空气动力学：速度平方阻力与下压力。
- 防翻滚：限制车身相对世界 up 的最大倾角；默认禁用，开启后速度级抑制继续倾覆的角速度并按小角度回正。
- 输入与查询：油门、转向、制动、挡位；发动机转速、车轮角速度、接地状态。
- 输出：每物理步输出轮速、悬挂行程、法向载荷、接触坐标系、轮胎力、冲量与约束状态；接地状态变化广播事件。
- 休眠：默认允许底盘休眠；驾驶员输入会唤醒并清零休眠计数。`bAllowPhysicsSleep` 可关闭休眠，用于持续静态摩擦/约束测量。
- 调试：悬挂射线、接触点、法向与轮胎力的绘制；`UCirrovaDiagnostics` 提供注册载具、活动轮胎约束与物理步耗时查询。

## 每步流程

游戏线程每帧写入驾驶输入，按车轮扫掠盒收集宽相候选。物理线程每步：

1. 窄相射线/球体/轮宽包络求接触点、法线、轮心、地面速度与地面材质摩擦；
2. 更新原生悬挂约束的目标点与悬挂轴法向；
3. 读取悬挂状态：原生约束可用时读回求解长度，并由 `NetPushOut` 还原真实法向力；
4. 按压缩差计算防倾杆成对附加力；
5. 写入轮胎摩擦约束（纵向/侧向目标与摩擦椭圆界、静/动摩擦过渡）；
6. 求解器速度迭代内求解轮胎冲量；
7. 同一物理步的 PostSolve 消费轮胎冲量，回注轮端力矩并推进一维动力流，读回轮速；纵向冲量的有效质量包含 `R²/J_eff`；
8. 无驱动/转向输入且低速时，回退上一步在接触平面内的位移、清除角速度，并在步末清除残余线速度以触发底盘休眠；
9. 施加力与力矩，输出快照。

模块效应器在同一预求解阶段写入命令缓冲，由宿主统一换算并施加；模块不直接访问 Chaos 粒子或 UObject。

宿主控制图在同一物理预步的游戏线程侧以求值步长 `DeltaTime` 求值：输入含油门/转向/制动/手刹/挡位/发动机转速/车速/接地、由最新 GT 轮端遥测派生的 `WheelSpeed`/`SlipRatio`/`SlipAngle` 与组件主题传感器表；非有限或非正步长跳过并保留状态与输出，非有限输入/输出按 0 处理；Output 节点经既有命名触发通道电平影响下一物理步的模块效应器。控制图不访问物理线程、不在求值中分配，也不访问 liminal；物理线程从不读取传感器表。

## 耦合形态

求解器约束：轮胎以两条标量约束进入物理求解器的速度迭代。纵向目标为轮面线速度与地面速度之和，侧向目标为零相对速度；两轴共享载荷敏感摩擦椭圆限制的冲量界，低速按滑移速度在动/静摩擦界之间过渡。纵向有效质量 `1/m_eff + R²/J_eff` 把轮端自由度消元进约束，冲量在底盘与轮端之间分配；制动扭矩作为第二条作用于轮端的角冲量约束行（界 `T_b·dt`）进入同一迭代，锁止由与轮胎行的容量竞争涌现。本步净角冲量（轮胎反作用 + 制动）在同一物理步的 PostSolve 回注轮端力矩，再推进一维动力流，因此轮速不跨帧滞后。无内部子步。

外力回退：轮胎按本步对齐轮面与地面速度所需冲量输出力，与轮速显式交替，内部子步限制回路增益。用于底盘无法承载原生约束或求解器不开放的场合。

取舍：求解器约束将稳定性负担交给宿主求解器，轮胎与车身速度在求解器内隐式联立；轮端 `J_eff` 消元进纵向约束（P1.1），制动扭矩显式进入轮端 DOF（P1.4），锁止为容量竞争涌现；前后轴制动力分配、ABS/TCS 与前后轴限滑参数化均已提供。

## 控制图

宿主侧控制图是独立于物理图的有向有限数据流文档（`Source/Cirrova/Public/CirrovaControlGraph.h`、`Private/CirrovaControlGraph.cpp`），与物理图分开存储、编译与序列化，不使用物理图 `Edges`，也不把两类边混在同一张图里。当前为第二切片：完整传感器输入（含主题传感器）与 Math/Logic/Control 运算、有限状态机均已在源码中实现；本机无 UE 5.8，控制图与 T35/T36 尚未编译运行，运动/收敛阈值与回归结果待 UE 5.8 实测确认。

- 文档与 JSON：顶层 `schema_version`（0）、`nodes`、`edges`；节点必需字段 `stable_id`（十进制字符串）、`type`、`operation`、`parameters`，可选字段 `channel`（仅 Output）、`sensor`（仅 `Input`/`Sensor` 运算，且必须为有效名称；其它节点含其它 Input 运算携带即拒绝）、`transitions`（仅 StateMachine；元素为 `{from,to,input}` 整数字段的对象数组，上限 32，数组顺序即优先级）。写出端仅在对应值为非空/非 None 时输出可选字段，`transitions` 保持声明顺序；严格读取拒绝未知、缺失与重复字段、非整数字段、非有限数、错误类型与尾随输入。上限为节点 128（`MaxNodes`）、边 256（`MaxEdges`）、参数 16/节点（`MaxParameters`）、名称 128 字符（`MaxNameChars`）、Delay 步数 16（`MaxDelaySteps`）、Sequencer 步数 16（`MaxSequencerSteps`）、状态机状态数 8（`MaxStateMachineStates`）、转移数 32（`MaxTransitions`）、JSON 1 MiB（`MaxJsonChars`）。规范写出可逐字节往返；不携带新可选字段的既有 T35 JSON 仍按原格式解析与写出，语义不变（往返断言待 UE 回归）。
- Input（0 输入）：`Throttle`、`Steer`、`Brake`、`Handbrake`、`Gear`、`EngineRPM`、`Speed`、`Grounded` 取自宿主输入快照；`WheelSpeed` 为最新 GT 轮端遥测有限 `SurfaceSpeed` 的平均值（m/s，无有限车轮时为 0），`SlipRatio` 为 |`SlipRatio`| 最大值，`SlipAngle` 为 |`SlipAngleDegrees`| 最大值（度）。`Sensor` 须设置有效 `sensor` 名称，从组件主题传感器表读取；缺失、表为空指针或值非有限时为 0。
- 节点运算与参数（未给出参数使用默认值；所有 float 参数必须有限并落在范围内，标为整数的参数必须为精确整数）：
  - `Constant`/`Value`：`Value` 默认 0，范围 [-1e6, 1e6]。
  - `Math`：`Add`/`Subtract`/`Multiply`/`Min`/`Max`（A、B）；`Divide`（A、B；|B| ≤ 1e-6 时输出 0）；`Abs`/`Sin`/`Cos`（A）；`Clamp`（A；`Min`=-1、`Max`=1，均 [-1e6, 1e6]，要求 Min ≤ Max）；`Remap`（A；`InMin`=0、`InMax`=1、`OutMin`=0、`OutMax`=1，均 [-1e6, 1e6]，要求 InMin < InMax；输入先钳制到 [InMin, InMax] 再线性映射）；`Curve`（A；`Count`=2 整数 2..7；`X0`..`X6` 默认 0..6、`Y0`..`Y6` 默认 0，均 [-1e6, 1e6]；前 `Count` 个 X 严格递增；输入钳制到 [X0, X(Count-1)]，分段线性，端点外取端点 Y）。
  - `Logic`：`Compare`（A、B；A > B ? 1 : 0）；`Select`（A 条件 > 0.5，B 真值，C 假值）；`And`/`Or`（A、B；输入 > 0.5 判定，输出 0/1）；`Not`（A；> 0.5 输出 0，否则 1）；`Hysteresis`（A；`Low`=0、`High`=1，均 [-1e6, 1e6]，要求 Low < High；初始 0，输入 ≥ High 置 1，≤ Low 清 0）；`Latch`（A 置位、B 复位；复位优先，输入 > 0.5 判定，初始 0）；`Timer`（A；`Duration`=1，范围 [0, 1e4]；A 持续 > 0.5 时累计 `dt` 至 Duration 后输出 1，A ≤ 0.5 时清零）；`Counter`（A 上升沿计数、B 复位；`Min`=0、`Max`=100、`Initial`=0 均为整数 [-1e6, 1e6]，要求 Min ≤ Initial ≤ Max；初始为 Initial，B > 0.5 复位到 Initial 并优先于计数，A 上升沿加 1 并钳制到 Max）；`Sequencer`（A 上升沿推进；`Steps`=2 整数 1..16；按 `Steps` 取模循环，输出当前步）。
  - `Control`：`PID`（A 目标、B 测量；`KP`=1、`KI`=0、`KD`=0，范围 [0, 1000]；`OutputMin`=-1、`OutputMax`=1、`IntegralMin`=-100、`IntegralMax`=100，均 [-1e6, 1e6]；要求 OutputMin ≤ OutputMax、IntegralMin ≤ IntegralMax）；`Delay`（A；`InitialValue`=0 [-1e6, 1e6]、`Steps`=1 整数 1..16；显式反馈断点，输出为前 `Steps` 次求值的缓冲值）；`Memory`（A；无参数；显式反馈断点，输出上一拍输入，初始 0，步末写回本拍输入）；`RateLimit`（A；`RiseRate`=1、`FallRate`=1，范围 [0, 1e6] /秒；状态初始 0，按 `dt` 限速）；`Filter`（A；`TimeConstant`=0.1，范围 [1e-4, 1e4] 且必须 > 0；`alpha = clamp(dt/(tau+dt), 0, 1)`，`y += alpha·(A-y)`）；`StateMachine`（A/B/C 为布尔事件；`States`=1 整数 1..8、`InitialState`=0 整数 0..7 且 InitialState < States；可选 `transitions` 最多 32 条，`from`/`to` 在 [0, States-1]、`input` 为 0/1/2 对应 A/B/C；每次求值从当前状态按数组顺序找第一条匹配且仅应用一条转移，输出当前状态索引；新编译/重置时回到 InitialState）。
  - `Output`/`Channel`：输入 A；`channel` 为物理图既有命名触发通道，节点 `StableId` 即输出 ID。
- 边与校验：边自 `Out`（`PortOut`）连向目标输入端口 `A`/`B`/`C`（`PortA`/`PortB`/`PortC`）；节点 ID 正且在节点内唯一，边 ID 正且在边内唯一；每个节点的输入槽必须恰好绑定一次，输出可扇出；Output 通道重复绑定拒绝；非 Output 不得设置 `channel`，非 `Input`/`Sensor` 运算不得设置 `sensor`，非 StateMachine 不得使用 `transitions`。`FCirrovaControlGraphDocument::Validate` 检查上述静态结构、参数默认值/范围/整数性及跨参数约束（Clamp、PID、Remap、Curve、Hysteresis、Counter、Filter、StateMachine 与转移范围）；反馈环合法性由 `FCirrovaControlGraph::Compile` 检查：每个环必须经过 `Delay` 或 `Memory`，否则编译失败并给出可读的节点/边诊断（含 Memory/Delay 与“环”提示），失败时保留旧编译计划。
- 主题传感器 API（仅游戏线程）：`SetControlSensor(FName, float)` 在名称非法（None、空串、超长、纯空白、控制字符或大小写不敏感的 `None`）或值非有限时返回 false、写入 `GetLastControlGraphError()` 且保留已有值；成功则覆盖写入。`ClearControlSensor(FName)` 仅清除指定键，存在时返回 true，不修改错误状态；`ClearControlSensors()` 清除全部键，不修改错误状态。`EndPlay` 清空传感器表；`ClearControlGraph()` 保留传感器表。物理线程从不读写传感器表。
- 求值时机与隔离：在游戏线程物理预步使用物理 `DeltaTime` 求值；`DeltaTime` 非有限或 ≤ 0 时跳过本步并保留状态与输出；输入快照非有限字段按 0 处理，节点输出非有限值钳制为 0，并按各运算范围钳制（PID 输出、Counter、Sequencer、StateMachine、Curve/Remap 等）；`Delay`/`Memory` 在节点求值后统一写回以闭合反馈；不访问物理线程、不在求值中动态分配，也不访问 liminal。
- 输出映射：Output 节点的 `StableId` 即输出 ID，经组件 `GetControlOutput(OutputStableId, OutValue)` 查询；`Channel` 映射到既有命名物理触发通道，`Value > 0.5` 将电平置真、否则置假；不新增物理图边。`ClearControlGraph()` 会把已映射通道恢复为低电平。当前残余缺口：Output 仍只能映射既有命名触发通道，尚无模拟量/模块参数输出。
- 热替换与迁移：编译失败时保留旧文档、旧编译计划、状态与输出，并记录最近错误（`GetLastControlGraphError`）；成功替换时仅对 `StableId` 与运算相同的节点迁移：`PID` 保留积分/误差历史与上一输出（跨增益改动保留）；`Delay` 仅在 `Steps`（状态长度）未变时保留缓冲、游标与输出，否则重置为新初始值；`Filter` 仅 `TimeConstant` 相等时保留；`RateLimit` 仅速率相等时保留；`Timer` 仅 `Duration` 相等时保留；`Counter` 仅 `Min`/`Max`/`Initial` 相等时保留；`Sequencer` 仅 `Steps` 相等时保留；`Hysteresis` 仅 `Low`/`High` 相等时保留；`StateMachine` 仅 `States`/`InitialState` 与 `transitions` 完全相等（含顺序）时保留，否则回到 InitialState；`Memory`/`Latch` 状态长度匹配时保留；其余匹配节点保留上一输出；不匹配或新增节点按初始值开始；移除节点丢弃状态。
- 组件 API：`TrySetControlGraph(Document, OutError)`、`TryLoadControlGraphJson(Json, OutError)`、`TrySaveControlGraphJson(OutJson, OutError)`、`ClearControlGraph()`、`HasControlGraph()`、`GetLastControlGraphError()`、`GetControlOutput(OutputStableId, OutValue)`，以及上述 `SetControlSensor`/`ClearControlSensor`/`ClearControlSensors`。失败提交均为原子拒绝，不改变已接受图、状态、输出或传感器。

## 配置与接入

- 底盘刚体上添加载具组件，配置车轮挂点、半径、转向、悬挂刚度、阻尼与行程。
- 配置发动机、变速箱、差速器、制动与轮胎参数；初始化时校验，非法值给出失败原因。
- 驱动输入与运行状态经组件公开接口读写；接地变化经事件分发。
- 在 `Modules` 中配置效应器。`TriggerChannel=None` 保留独立输入；同一载具内同名通道共享一个图信号源，最多连接 64 个接收端。`StableId=0` 表示未分配，启用且已注册的实例使用非零 ID 时须为正且唯一。
- 例如让两个 `Thruster` 的 `TriggerChannel` 都为 `Boost`，调用 `SetTriggerChannel("Boost", true)` 同时启动，写 `false` 同时释放。不同载具的同名通道互不影响。`SetModuleTrigger(Index, Level)` 写入该实例绑定的同一通道；`ResetModuleTriggers()` 清所有电平，但不重新装填已经点燃的烟花。
- 模块在电平为真时施加效应：`Thruster` 沿安装坐标 +X 轴持续施力，`Firework` 触发后自主燃尽；`Balloon` 与 `Umbrella` 的方向与公式见下方参数 schema 说明。
- 运行时通过 `TrySetModules(NewModules, OutError)` 提交完整效应器列表。返回 `false` 时保留原图、配置与电平；返回 `true` 表示候选图已编译且游戏线程可以立即操作新通道，物理线程在下一有效步首采用。`GetAppliedModuleRevision()` 返回物理线程已确认的修订；一帧内多次成功提交可能只应用最新版本。
- 同一非零 `StableId` 的模块在类型、安装位姿和参数不变时保留执行器，支持改线、重排；移除后重新添加会创建新执行器。命名电平按名称保留；独立电平随未变的模块保留；新通道默认关闭。
- C++ 扩展使用 `Register(Descriptor, Factory)` 声明端口、执行模式与参数 schema；旧入口 `Register(TypeId, GraphTypeId, Factory)` 保留原有宽松行为（仅校验参数名非空与值为有限 float，不校验键集合与范围）。内置 ID 为 Firework=1、Thruster=2、Balloon=3、Umbrella=4、Propeller=5，0 保留给信号源。空工厂、无效或重复 ID 返回 `false`，不覆盖旧条目。
- 端口带 `Name`（图文档边的端口名）；效应器端口 0 为 `Trigger`（`SignalScalar`/`Input`）。`Propeller` 另声明端口 1 `Shaft`（`Rotational1D`/`Bidirectional`）。控制边固定为 `Level → Trigger`，机械锚点边固定为 `Shaft → Shaft`（锚点最多使用一次，单模块每个端口至多一条边）。
- 宿主能力位唯一来源为 `FCirrovaModuleRegistry::GetHostCapabilities()/SetHostCapabilities()`；默认 `CirrovaHostCapability::Default = EffectorForce | NativeSuspension | TireConstraint | ContactQuery | Drivetrain1D`，`All` 另含 `EffectorImpulse` 与 `NativeConstraint`（二者尚未由宿主提供）。组合体编译向 liminal 同步 `set_capabilities`、`register_module_type` 与 `register_module_mode`，由 liminal 按连接与能力解析每个实例的执行模式；编译失败原因（含 liminal `last_error`，如歧义或未解析模式）写入 `OutError`。`UCirrovaVehicleComponent::GetModuleExecutionMode(StableId, OutModeId, OutClassMask)` 查询最近接受计划中实例解析出的模式 ID 与类别掩码（仅游戏线程）。
- 可选图文档机械锚点：`FCirrovaGraphAnchor { StableId, Anchor }` 与 `FCirrovaModuleGraphDocument::Anchors`（上限 8，名称唯一，ID 与源/模块节点 ID 不相交）。标准车在变速箱前、发动机轴上插入零惯量 PTO 取力轴并注册宿主锚点 `Pto1`、`Pto2`、`Pto3`；锚点名在编译期由宿主解析，未知名称（如 `BogusPto`）编译失败并写入 `OutError`。
- 参数校验：带 schema 的内置类型与 `Descriptor` 注册类型在 `TrySetModules` / `TrySetModuleGraph` 编译前按 schema 校验；参数类型当前均为有限 float（`ECirrovaParameterType::Float`），未知键、非有限值与越界值拒绝，缺失键采用 schema 默认值。`FCirrovaModuleGraphDocument::Validate` 使用同一 schema。直接调用 `FCirrovaModuleRegistry::Create` 时同样按 schema 校验严格类型，非法参数返回空且不调用工厂，缺失键按 schema 默认值补齐后传给工厂；旧 `Register(TypeId, GraphTypeId, Factory)` 注册的宽松条目仍忽略未知键，但拒绝空参数名与非有限值。注册描述符时校验类型、端口、模式与参数范围，非法或重复注册失败且不改动已有条目。

内置模块参数 schema（缺失键采用默认值）：

| 类型 | 参数 | 默认 | 范围 | 单位 |
| --- | --- | --- | --- | --- |
| Firework | `ThrustN` | 0 | [0, 1e7] | N |
| Firework | `DurationSeconds` | 1.0 | [0.01, 60] | s |
| Firework | `StartDelaySeconds` | 0 | [0, 60] | s |
| Firework | `AutoTrigger` | 0 | [0, 1] | - |
| Thruster | `ThrustN` | 0 | [0, 1e7] | N |
| Balloon | `LiftN` | 0 | [0, 1e7] | N |
| Umbrella | `DragAreaM2` | 1.0 | [0, 1e4] | m² |
| Umbrella | `AirDensityKgM3` | 1.225 | [0, 100] | kg/m³ |
| Propeller | `ThrustN` | 0 | [0, 1e7] | N |
| Propeller | `MaxThrustN` | 0 | [0, 1e7] | N |
| Propeller | `ReferenceOmegaRadPerSec` | 100 | [0.01, 1000] | rad/s |
| Propeller | `LoadTorqueCoefficient` | 0 | [0, 1e4] | N·m·s/rad |

- `Firework` 的 `LocalTransform` X 轴为推力方向，Location 为作用点；`Thruster` 电平为真时沿安装坐标 +X 轴持续施力；`Balloon` 方向恒为世界 +Z；`Umbrella` 沿底盘线速度反向施加 `0.5·ρ·A·v²` 二次阻力，低速门限 0.01 m/s。
- `Propeller`（GraphTypeId=5，执行类别 `Effector`）为轴/信号双模式，按连接互斥解析：
  * 模式 1 `ShaftDrive`：需端口 1 `Shaft`、禁止端口 0 `Trigger`；类别 `Drivetrain1D + Effector`；需宿主能力 `Drivetrain1D + EffectorForce`。推力沿本地 +X（随轴转向取符号），大小为 `MaxThrustN · clamp(|ω| / ReferenceOmegaRadPerSec, 0, 1)`，`|ω| ≤ 1e-3 rad/s` 时不施力也不加扭矩；同时向所连轴端口提交负载扭矩 `-LoadTorqueCoefficient · ω`（N·m）。
  * 模式 2 `SignalDrive`：需端口 0 `Trigger`、禁止端口 1 `Shaft`；类别 `Effector`；需宿主能力 `EffectorForce`。触发电平为真时沿本地 +X 施加恒定 `ThrustN`。
  * 同时连接触发源与轴锚点会使两个模式均不满足（各自禁止另一端口），编译期无可用模式而失败；未知锚点名同样在编译期失败。
- 原生悬挂约束的地面体必须是 `SingleParticleProxy`；Landscape/高度场会逐轮回退射线弹簧力。
- 构建顺序：先构建仿真后端的发布静态库，再构建工程。初始化时校验后端版本，不一致时停用组件并说明原因。

## 验证

- P0–P2、Phase 1 第一切片、ABI 7、分布式效应器与控制图验证协议与自动化场景：`Docs/P0-validation.md`
- 后续路线图：`Docs/roadmap.md`
- Jolt 对照评估：`Docs/jolt-tire-evaluation.md`
- 一键运行：`Tools/run-p0-tests.ps1`（PowerShell）或 `Tools/run-p0-tests.sh`（Git Bash）

自动化覆盖 T0–T36：静置、落地冲击、制动、直线驱动、侧向斜坡、制动驻坡、台阶、驱动布局、侧向松弛、空气动力学、多车性能、悬挂模型对比、纵向松弛、地面材质、摩擦椭圆与静摩擦、制动力分配、ABS、限滑参数化、悬挂回退、阿克曼/扭矩矢量、手刹坡起、双移线、发动机制动曲线、横向斜坡长时间静止保持、防翻滚、模块效应器、外部模块 ABI、共享与独立通道、运行时改线与回滚、显式图重连/JSON 重建、气球升力、雨伞阻力、ABI 7 模块契约、模块描述符与参数 schema、螺旋桨轴/信号双模式（含 PTO 锚点、模式互斥、未知锚点拒绝与锚点 JSON 往返）、控制图第一切片（主图逻辑/PID 限幅、Delay 反馈收敛、无 Delay 环拒绝、JSON 往返与非法文档/JSON 原子拒绝、清除 API）与控制图第二切片（新增 Math/Logic/Control/StateMachine 直接求值、WheelSpeed/SlipRatio/SlipAngle 与主题传感器输入 API、Curve/转移校验、迁移与重置、传感器清除、非法文档/JSON 原子拒绝）。测试在空关卡中以固定步长无头运行，输出 CSV、`report.json` 与 `summary.txt`。T33–T36 尚未在装有 UE 5.8 的环境编译运行；T35/T36 的阈值与回归结果待 UE 实测校准。

## 已知限制

- 原生悬挂约束的静态法向力由 `NetPushOut` 还原；旧 `k·compression` 会低报约 15%。
- Chaos 原生悬挂默认带有低速斜坡防滑（法线替换为世界上方）。Cirrova 默认关闭（`Cirrova.SuspensionSlopeAssist 0`，世界启动时读取），悬挂沿真实悬挂轴作用；设为 1 可恢复对照。
- 轮胎摩擦约束为速度级 PGS；适配层在无驱动输入且低速时回退接触平面内的位移并清除角速度，抑制斜坡静摩擦残差累积，同时保持正常行驶不受影响；±2 m/s 压缩速度钳制仅用于外力回退。
- P1.4 的制动扭矩作为第二条轮端角冲量约束行进入同一求解器迭代，锁止由容量竞争涌现；前后轴制动力比例、ABS/TCS（默认关闭）与前后轴限滑容量可配置。平坦摩擦模型无滑移率峰值，ABS 不缩短停止距离（实测约 +1%）。
- P2 提供阿克曼转向/速率限制、手刹、发动机制动曲线与扭矩矢量；阿克曼为自行车模型近似，手刹容量独立于脚刹且默认仅后轴；换挡瞬态与 FluidFuel 尚未实现。
- 防翻滚为适配层姿态限制（默认禁用）：只约束车身 up 与最大倾角，不替代碰撞体、悬挂限位与翻车后的姿态恢复。
- P1.2 的预载由适配层沿悬挂轴外部施加（UE 5.8 不消费 `SpringPreload`）；刚度曲线为倍率曲线，渐进限位为线性附加刚度。
- 等扭矩制动在载荷转移下会使前轮先达到局部摩擦上限；整车力仍与重力分量一致，制动力分配由 `FrontBrakeTorqueScale`/`RearBrakeTorqueScale` 调节。
- Chaos `ShapeSweep` 的几何类型分派只支持 Sphere/Box/Capsule/Convex，不支持 `FCylinder`；圆柱包络以轮宽多射线近似，而非真正的圆柱形状扫掠。
- 车轮接触忽略与底盘上向量夹角超过 80° 的垂直墙面；极陡坡同样不会被车轮支撑。
- 轮胎模型仍非完整瞬态/热模型；纵/侧向松弛均为一阶近似；尚缺 Jolt 式滑移率/滑移角摩擦曲线。摩擦椭圆与地面材质已实现。
- 动态地面反作用只作用于底盘，未回注地面刚体。
- 效应器作为图节点参与编译，宿主契约目前只消费一个标量触发输入。预求解先在步首采用已编译的候选图及匹配的输入，再同步本步信号。ABI 6 新增拓扑分支与运行态载荷迁移；ABI 7 新增执行模式解析、宿主能力位、稳定 ID 唯一性与版本化状态快照；须先重新编译 Rust release 静态库，再链接 UE。
- ABI 7 的执行模式、能力协商与状态快照已由 liminal 测试、T32 与 Cirrova 注册表/组合体编译覆盖；模块描述符（端口、模式、参数 schema）与可选机械锚点在编译时同步到 liminal，模式解析结果经 `GetModuleExecutionMode` 查询，但版本化状态快照尚未接入载具存档流程。`Balloon`/`Umbrella` 仍使用既有的单一标量触发输入；`Propeller` 按连接在单轴/单信号模式间切换。
- `Propeller` 首版限制：`PreSolve` 使用上一步轴角速度预测推力与负载扭矩；负载扭矩在下一物理步由 liminal 一维域消费，外力回退子步在首个子步施加该轴扭矩；尚无无源（Passive）模式，未连接轴与触发时零输出。
- T33（模块描述符与参数 schema）、T34（螺旋桨双模式/PTO 锚点）、T35（控制图第一切片）与 T36（控制图第二切片）待在装有 UE 5.8 的环境执行完整回归；Rust 侧 94 项测试（历史基线）与既有 T0–T32 基线不涵盖本轮新增的 C++ 场景。
- 控制图当前为第二切片：已支持完整输入/主题传感器、Math/Logic/Control 运算与有限状态机；Output 仍只能映射到载具上已存在的命名触发通道（无模拟量/模块参数输出），尚无控制图图形化编辑器、状态机可视化编辑、控制图状态持久化/网络同步或完整状态快照接入；T35/T36 的阈值与回归结果待 UE 实测校准。
- 运行时事务仅编辑宿主效应器与控制通道；固定动力链、轮胎和悬挂配置不随事务重建。
- 未实现网络同步与回放。
- 初装时未知类型跳过并告警；运行时提交遇到未知类型、无效稳定 ID 或通道容量溢出时拒绝候选，不修改当前车辆。
