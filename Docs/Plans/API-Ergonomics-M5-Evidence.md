# Cirrova API 人体工程学｜M5 实施证据

记录日期：2026-12-29。范围：M5（GT 玩法行为模板/实例生命周期、声明式订阅与写入权、动作原语与能力诊断、测试提供者过热保护/损坏示例）。本轮未改原车资产、求解器数值路径、编辑器模块或网络协议。

## 工作区与运行环境

- 插件：`D:/UnrealProjects/CirrovaExample/Plugins/Cirrova`；仓库 HEAD 用户文档提交 `9146399`，M0–M5 代码、测试与证据均在工作树，未提交。
- 宿主：`D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject`，地图 `/Game/CirrovaExample/CirrovaExampleLevel`。
- 构建：UE 5.9，Win64 Development Editor（`CirrovaExampleEditor`），日志 `Saved/Logs/build-m5.log`。
- 运行：`UnrealEditor-Cmd.exe <uproject> /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=... -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput`。测试子系统 60 Hz 逻辑帧；无渲染/音频；未做编辑器 PIE、Cook、打包、多人或非 Win64 验证。

## 实际改动

| 文件 | 内容 |
| :--- | :--- |
| `Source/Cirrova/Public/CirrovaGameplayBehavior.h` | 新增 GT 玩法行为契约：能力位、生命周期、声明式订阅、事件/诊断/请求结构、`FCirrovaGameplayBehaviorContext`、`UCirrovaGameplayBehavior`（配置属性、订阅/生命周期/计时器/迁移虚接口）。 |
| `Source/Cirrova/Private/CirrovaGameplayBehavior.cpp` | 行为运行态与组件实现：模板→实例复制、Resolve/Activate/Evaluate/Timer/Deactivate/Release、按 `(Order, ModuleType, ModuleStableId, BehaviorId)` 排序、独占资源冲突诊断、声明式观测/模块输出/事件订阅变化检测（不逐帧 Tick 行为）、宿主计时器（仅激活态可启动，解绑/停用取消）、四类动作请求队列与去重、项目伤害/冲量/离散/接口回调、预测兼容能力位拒绝、行为增删/迁移摘要、延迟请求队列（换图/销毁下一 TickComponent 处理）、表现/物理图零副作用。 |
| `Source/Cirrova/Public/CirrovaVehicleComponent.h` | 行为模板/开关 UPROPERTY、行为实例 UPROPERTY、模板/能力提供者/回调设置 API、行为查询与诊断 API、观测提供者、项目动作处理器、延迟请求处理/控制请求应用/重建清理声明。 |
| `Source/Cirrova/Private/CirrovaVehicleComponent.cpp` | `BuildRuntime` 将行为槽位写入 GT 计划基础；`ConsumeAsyncOutputs` 在确认修订/事件后调度行为再更新表现；`ProduceAsyncInput` 在闸门/量化前应用持续控制请求；`TickComponent` 处理延迟请求；`TeardownPhysics`、`TryInitializePhysics`、`TryRebuildTopology` 清理/重建行为生命周期。 |
| `Source/Cirrova/Public/CirrovaVehicleTopology.h` | `FCirrovaGtBehaviorSlot` 扩展 `ModuleType`/`Order`/`bRequiresPhysicsModule`；GT 计划行为槽位按修订保存。 |
| `Source/Cirrova/Private/CirrovaPlanRevision.h` | `UpdateBehaviors`：行为模板变化时按各修订模块列表过滤更新 GT 行为槽位。 |
| `Source/Cirrova/Private/CirrovaModuleAssembly.h/.cpp` | `SetBaseBehaviorSlots` 更新后续修订继承槽位；每次修订布局按实际效应器/模块过滤行为槽位（物理模块缺失时纯模块绑定行为不生成实例）。 |
| `Source/CirrovaTests/Private/CirrovaTestGameplayBehaviors.h` | 测试观测提供者、计数行为、动作行为、缺项目能力行为、过热保护/损坏行为、事件观察行为、非重入请求行为。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarioBehavior.cpp` | 新增 `T131`–`T134` 场景与工厂。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarios.h/.cpp` | 注册 `T131`–`T134`。 |
| `Docs/Plans/API-Ergonomics.md` | 勾选 M5 清单并补 M5 证据链接。 |

## 验证记录

### 构建

- 命令：`"C:/Users/TrifingZW/Epic Games/UE_5.9/Engine/Build/BatchFiles/Build.bat" CirrovaExampleEditor Win64 Development -Project="D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -WaitMutex -FromMsBuild > Saved/Logs/build-m5.log 2>&1`
- 结果：`BUILD_EXIT=0`，`Result: Succeeded`（`Saved/Logs/build-m5.log`）。

### 新增 M5 场景（`T131`–`T134`）

- 命令：`-CirrovaTest=T131,T132,T133,T134`
- 日志：`Saved/Logs/M5-T131-T134.log`；报告：`Saved/CirrovaTests/20261229-055506/report.json`（4/4 PASS；最终全量中同样全部 PASS）。
- 覆盖与实测：
  - `T131` 行为生命周期/计划槽位/订阅/资源/迁移/重复启停（0.72 s）：模板对象计数保持 0（模板/CDO 不启动生命周期与计时器）；`OnResolve` 内计时器被拒绝并产生 `Behavior.TimerNotActive`；激活计时器只触发一次且随即取消；订阅值不变期间行为求值次数不变，观测值变化后恰好增加一次求值；GT 计划含行为槽位（Engine/13101/Order10/非物理模块）且加入纯 GT 行为前后容器拓扑计数（边/端口/旋转岛）不变；`Behavior.ResourceConflict` 拒绝同资源后序行为并在前序移除后释放写入权；同 ID 同类型配置变化触发实例重建、旧实例停用/释放一次、显式迁移状态成功（`Migrated=1`、值 42）且无重复订阅；同 ID 不同类型不迁移状态；清除旧长计时器（`GetGameplayTimerCount()==0`）；`SetGameplayEnabled(false/true)` 连续 3 轮后实例数 1、订阅数 1、无多余计时器（指标 `t131_toggle_iterations=3`）。
  - `T132` 四类动作原语/持续控制/能力诊断/纯 GT 作用域（1.68 s）：无表现（`SetPresentationEnabled(false)`）下仍执行玩法；只读观测样本有效；持续 Throttle=0.5/Gear=1 请求驱动车辆达到约 `2.53 m/s`、位移约 `1.65 m`；离散动作、项目接口调用、径向伤害、径向冲量各被接纳一次（重复 `RequestId` 被忽略并产生 `Behavior.DuplicateRequest` 诊断），处理器调用数均为 1；`PredictionCompatible` 需求模板激活被拒绝并产生 `Behavior.UnsupportedCapability`；清除项目处理器后新增行为调用 `CallProject` 被拒绝并定位到 `BehaviorId=MissingCall`、`Key=T132.Late`；纯 GT 行为未改变容器边/端口/岛计数。
  - `T133` 测试提供者过热保护/损坏（1.53 s）：测试观测提供者给出 `Engine.TemperatureC`（被订阅键查询 81 次）；保护行为 Order10 先设置保护标记，损坏行为 Order20 在阈值处仅启动引信（不立即爆炸）；引信到期被保护取消（`Engine.OverheatCancelled` 事件 1 次、项目伤害 0 次、`Engine.Exploded` 0 次）；移除保护模板后损坏/观察行为实例复用不受影响，损坏行为在引信到期后提交一次径向伤害并发出一次 `Engine.Exploded`，事件观察者收到 1 次（来源 `Damage`），随后持续高温 0.45 s 内伤害调用与事件计数仍均为 1（`t133_damage_calls=1`、`t133_exploded_event_count=1`、`t133_cancelled_event_count=1`）。内核不含热力学/伤害模型，均由测试提供者与项目伤害处理器承担。
  - `T134` 跳过修订/重建/非重入（0.83 s）：物理模块绑定行为在无目标模块的修订不生成 GT 槽位/实例；同一 GT tick 提交 B（Thruster 13401）与 C（Propeller 13402）后确认跳到 C，修订 B 的 GT 计划仍可查到其行为槽位而 C 不含，且未创建任何行为实例/迁移事件；提交含 Thruster 的 D 后行为激活并登记 Added；拓扑重建后旧实例释放（`ReleaseCount>=1`）、新实例重新激活且实例/订阅仍各为 1；行为回调内 `RequestModuleGraphChange` 仅被接受一次，延迟到下一 `TickComponent` 提交并确认新修订，行为实例在修订切换中被复用且 `bReentered=false`；行为回调内 `RequestDestroyActor` 延迟执行，Actor 销毁时行为执行释放且无重入（指标 `t134_reentrant_evaluations=1`）。

### 全量回归

- 命令：`-CirrovaTest=ALL`
- 报告：`Saved/CirrovaTests/20261229-055530/report.json`；日志：`Saved/Logs/M5-ALL.log`。
- 结果：**114/131 通过**。新增 `T131`–`T134` 与既有 `T114`–`T130`、`CORE`（5327 项自检）全部通过；`T106`（履带快照/恢复/重建）与 `T121` 保持通过。
- 17 个失败仍恰好为既定环境失败清单（关卡常驻旧车导致绝对注册数/约束数 +1 或依赖绝对数超时），无新增失败：
  `T0`、`T10`、`T25`、`T27`、`T28`、`T30`、`T31`、`T33`、`T34`、`T35`、`T36`、`T56`、`T62`、`T64`、`T70`、`T77`、`T110`。

## 验收对照

| M5 条目/通过条件 | 证据 |
| :--- | :--- |
| 每模块 0..N GT 行为模板、按车辆/模块/行为 ID 实例化、生命周期解析→激活→消费→停用→释放、模板/CDO/解析不启计时器 | `T131`（模板计数 0、生命周期计数、Resolve 计时器拒绝、激活计时器、停用/释放）、`T133`（同模块 4 个行为模板与实例）、`T134`（缺失模块不发槽位/不实例化） |
| 声明式订阅代替每帧 Tick；明确顺序/互斥写入权；解绑取消委托/延迟/计时器；同 ID 配置/类型变更仅迁移明确兼容数据；行为增删/替换与摘要配对修订 | `T131`（信号不变不求值、变化恰好一次；Order+ClaimedResources 冲突诊断；配置变更迁移、类型变更不迁移；旧长计时器取消；重复启停订阅数稳定；迁移/增删摘要）、`T134`（修订跳过/激活摘要、重建释放与重订阅）、`CirrovaGameplayBehavior.cpp`（事件/模块输出/观测订阅与按 Order 排序） |
| 只读观察、持续控制请求、离散动作请求、项目接口调用；调用项目爆炸/伤害能力；不要求实现 `FCirrovaModuleExecutor`；预测命令不双发；未支持能力显式拒绝 | `T132`（四类原语与去重、持续油门驱动、项目接口缺能力诊断、`PredictionCompatible` 模板拒绝、纯 GT 行为无物理节点）、`T133`（项目伤害回调单次提交）；预测回滚通道边界见下节 |
| 测试提供者温度 + 过热保护 + 损坏；阈值只进入判定、保护可取消、引爆只发一次事件 | `T133`（提供者温度、保护标记、引信启动与取消、移除保护后单次伤害与单次 `Engine.Exploded`、持续高温不重复） |
| 无表现仍触发玩法；移除保护不影响其他行为；纯 GT 模块不产生空物理节点；回调请求换图/销毁不重入；重复启停/多次 PIE 无重复订阅 | `T132`/`T133`（禁用表现仍触发）；`T133`（移除保护后损坏/观察实例复用并正常引爆）；`T131`/`T132`（拓扑计数不变）；`T134`（延迟换图/销毁、`bReentered=false`）；`T131`（3 轮启停无重复订阅）+ `T134`（拓扑重建释放/重订阅）；多 PIE 真机边界见下节 |

## 未验证项与边界

- **预测兼容通道**：M5 未新增网络协议/预测回滚记录格式。`CirrovaGameplayCapability::PredictionCompatible` 当前不由宿主提供，声明该能力的模板激活即被显式拒绝并给诊断；径向冲量/伤害等离散动作仅在 GT 通过项目处理器提交一次，不进入 PT 命令缓冲、不产生 GT+PT 双发，但属于非回滚权威路径。若后续需要预测刚体命令，应在 M8 网络阶段新增预测兼容协议/通道并在重演中保持单次提交；本轮不修改网络协议。
- **蓝图行为编写**：行为基类为 `UObject`（BlueprintType/Blueprintable）且可通过蓝图子类承载数据，但生命周期/订阅/请求接口当前为 C++ 虚函数；未提供蓝图事件图节点或编辑器模板资产选择（属 M7）。模板目前通过组件属性/`SetGameplayBehaviorTemplates` C++ 入口配置。
- **多次 PIE**：无头测试无法启动编辑器 PIE 会话；已用 3 轮行为启停、行为模板替换与 `TryRebuildTopology` 卸载/重建验证释放与不重复订阅；真实编辑器多次 PIE 生命周期留待 M8/编辑器验证。
- **多车同时行为隔离**：行为实例为每组件持有（按车辆隐含隔离），但本轮自动化场景为单车行为验证；多车行为隔离与网络同步留待 M8 多车/性能测试。
- **行为模块输出订阅路径**：观测、事件订阅及模块输出缓存在 M4/M5 已有支持；`T131`–`T134` 直接覆盖观测/事件订阅与连续控制/动作，未单独新增“仅模块输出变化触发行为”的场景（共享同一订阅变化检测实现，M4 `T129` 已验证模块输出采样）。
- **持久化与权威游标**：行为状态不写入存档/网络状态，未接入业务代次/确认游标；按 M5 范围留给 M6/M8（资源结算与重演幂等）。
- **项目爆炸组件**：内核未实现爆炸/热力学/伤害模型；测试通过 `SetGameplayDamageHandler`/`SetGameplayProjectCallHandler` 模拟项目能力，实际项目可在处理器中调用现有爆炸组件或 `UGameplayStatics` 等伤害/冲量接口。
- **事件/诊断容量**：事件日志每次运行上限 256 条、诊断上限 128 条、每行为计时器上限 32、单帧事件链上限 256；超出时给出 `Behavior.EventLimit` 等诊断而不无限增长。

## 与 M6（抽水泵）的衔接

- **轴连接与负载提交**：M4 模块命名端口/多轴 `ShaftBindings`、`FCirrovaModuleContext::Shafts` 与 `AddShaftTorqueAt` 已支持泵轴连接与负载扭矩；泵应作为带 `Shaft` 端口的模块注册（参数按 schema 校验），不依赖 `FCirrovaModuleExecutor` 以外的玩法框架，玩法行为可挂在泵/水箱模块作用域上。
- **有效转动量与阶段边界**：`FCirrovaModuleExecutor::SamplePostSolveOutputs` 提供步后采样钩子与真实步后轴速；但 M6 的产水增量要求按每个物理子步的**实际有效转角**结算（约束主路径与回退子步每段恰算一次，不能用末速乘整步或 GT 插值/固定帧时间代替）。M6 需在 PT 命令缓冲/执行器上下文补充逐子步有效转角采样（或由宿主在每子步末记录实际角增量），再利用现有模块输出机制公布 `EffectiveAngleRad`/流量/负载等带阶段、单位、有效位的输出；在提供该逐子步接口前，不应直接复用当前螺旋桨累计角度的整步近似做资源计量。
- **资源与权威结算**：M5 行为上下文已提供只读输出读取、事件/标志、延迟任务、项目接口调用与独占资源写入权；M6 水箱库存、取水交互、容量反馈与重送/乱序应使用项目资源业务游标与幂等请求，在 M5 生命周期（解析→激活→消费→停用→释放）上挂接，行为模板按模块 ID 独立替换；结算区间以权威物理区间确认后再提交，不能用 `bReplaySuppressed` 等同最终确认。
- **命令接纳与停转边界**：现有 `FCirrovaCommandBuffer` 写接口无逐条成功回执，M6 泵在停转/被拒/满箱时不得产水；需要时在命令缓冲补充可核验接纳结果并保留旧入口，且临界停转须防止阻力矩反向驱动轴（使用有界单向求解行或其他有界提交）。
- **项目示例落点**：按计划泵、水箱、取水口示例放在测试/宿主扩展作用域，不把流体/储水规则固化进 Cirrova 内核；温度/伤害等测试提供者模式（M5 T133）可复用于 M6 项目能力注入。
