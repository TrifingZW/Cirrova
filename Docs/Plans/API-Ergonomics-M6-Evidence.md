# Cirrova API 人体工程学｜M6 实施证据

记录日期：2026-12-29。范围：M6（轴驱动抽水泵、逐子步有效转角与负载、命令接纳回执、水箱/取水权威账本、泵速/流量/库存表现）。本轮未修改 `BP_CirrovaCar` 或原车资产、求解器数值路径/求解顺序、编辑器模块或网络协议。

## 工作区与运行环境

- 插件：`D:/UnrealProjects/CirrovaExample/Plugins/Cirrova`；改动均在工作树，未提交 Git、未建分支。
- 宿主：`D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject`，地图 `/Game/CirrovaExample/CirrovaExampleLevel`。
- 构建：UE 5.9，Win64 Development Editor（`CirrovaExampleEditor`），日志 `Saved/Logs/build-m6.log`。
- 运行：`UnrealEditor-Cmd.exe <uproject> /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=... -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput`。无渲染、无音频输出；未做编辑器 PIE、Cook、打包、多人或非 Win64 验证。

## 实际改动

| 文件 | 内容 |
| :--- | :--- |
| `Source/CirrovaModules/Public/CirrovaOutputContract.h` | 新增 `Pascals`、`CubicMeters`、`Liters`、`CubicMetersPerSecond`、`LitersPerSecond`、`Watts` 输出单位。 |
| `Source/CirrovaModules/Public/CirrovaCommandBuffer.h` | 新增 `FCirrovaCommandReceipt`、`AddShaftTorqueChecked`、`AddForceChecked`；`AddShaftTorque`/`AddShaftTorqueAt` 保留旧入口并返回接纳布尔。 |
| `Source/CirrovaModules/Public/CirrovaModule.h` | `FCirrovaModuleContext::HostCapabilities`；新增 `FCirrovaModuleSubstepContext`（逐子步步长、模块索引、轴端口/槽位/连接/步后轴速、负载是否实际施加、宿主能力）与 `OnPhysicsSubstep` 虚接口。 |
| `Source/CirrovaModules/Public/CirrovaModuleRegistry.h`、`Source/CirrovaModules/Private/CirrovaModuleRegistry.cpp` | 参数 schema 新增 `bExclusiveMin`/`bExclusiveMax`（构造器末尾默认 `false` 参数），校验使用排他区间；既有调用与注册行为不变。 |
| `Source/Cirrova/Private/CirrovaVehicleRuntime.h` | `FCirrovaModulePlan::HostCapabilities`；`FCirrovaVehicleRuntime::EffectorShaftLoadApplied` 按效应器记录每子步实际施加的非零轴负载。 |
| `Source/Cirrova/Private/CirrovaModuleAssembly.cpp` | `CompileAndPublish` 将 `Registry.GetHostCapabilities()` 写入模块计划。 |
| `Source/Cirrova/Private/CirrovaVehicleAsync.cpp` | `ApplyEffectorShaftTorques` 重置并标记负载实际施加；新增 `NotifyEffectorsPhysicsSubstep` 并在回退子步与约束主路径求解、阻尼、钳制后各调用一次；`PrepareEffectors` 与 `SamplePostSolveModuleOutputs` 传递宿主能力。 |
| `Source/Cirrova/Public/CirrovaPresentationBinding.h`、`Source/Cirrova/Private/CirrovaPresentationBinding.cpp` | 新增 `ECirrovaPresentationSource::GameplayValue` 与 `DataKey`、旋转/平移选项；支持场景变换旋转、音频参数与自定义目标。 |
| `Source/Cirrova/Public/CirrovaVehicleComponent.h`、`Source/Cirrova/Private/CirrovaVehicleComponent.cpp` | `SetGameplayValue`/`TryGetGameplayValue`；玩法数值表现校验（`DataKeyMissing`、免 Wheel 角色要求）、更新与音频/自定义目标分派。 |
| `Source/Cirrova/Private/CirrovaGameplayBehavior.cpp` | 玩法数值存储与重置；`ApplyGameplayControlRequests` 除写入控制帧外同步命名控制通道到模块触发电平，使行为启停请求进入后续物理步输入快照。 |
| `Source/CirrovaTests/Private/CirrovaTestPumpExample.h/.cpp` | 测试扩展：泵参数/公式/校验、泵执行器（逐子步有效转角与体积、排量/单位/阶段输出、临界停转有界单向负载）、调速器与预算占用测试模块、水箱/配额/业务代次账本（预留、顺序/乱序/重复窗口、显式旁通、幂等取水、业务代次、联网结算拒绝；M8 收尾补 `FCirrovaPumpTankOwnerState` 版本化快照与 `SaveState`/`RestoreState` 严格全有或全无恢复，见 `T151`）、资源管理行为（声明式订阅、配额反馈、结算、表现数值发布）。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarioPumpResource.cpp` | 新增 `T135`–`T139` 场景。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarios.h/.cpp` | 注册 `T135`–`T139` 与工厂 `CreatePumpResourceScenario`。 |
| `Docs/Plans/API-Ergonomics.md` | 勾选 M6 五项并补 M6 证据链接。 |

## 验证记录

### 构建

- 命令：`"C:/Users/TrifingZW/Epic Games/UE_5.9/Engine/Build/BatchFiles/Build.bat" CirrovaExampleEditor Win64 Development -Project="D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -WaitMutex -FromMsBuild > Saved/Logs/build-m6.log 2>&1`
- 结果：`BUILD_EXIT=0`，`Result: Succeeded`（`Saved/Logs/build-m6.log`）。

### 新增 M6 场景（`T135`–`T139`）

- 命令：`-CirrovaTest=T135,T136,T137,T138,T139`
- 日志：`Saved/Logs/M6-T135-T139.log`；报告：`Saved/CirrovaTests/20261229-063742/report.json`（5/5 PASS）。
- 覆盖与实测：
  - `T135` 纯模型、命令回执、执行器子步与水箱账本（0.00 s）：
    - 公式与参数：`-Δp·D/(2π·ηm)`、`ηv·D·Δθ/(2π)`、m³→L（×1000）；效率 `(0,1]` 排他下界、非有限值、非正排量、负压差、未知参数均被拒绝；`ηv`/`ηm` 线性缩放体积/负载；schema 含 9 个输出及正确阶段/单位。
    - 命令回执：预算 1 时首条接受、次条 `bBudgetExceeded`；零扭矩、NaN、负目标槽 `bRejectedInvalidInput`；旧 `AddShaftTorque` 保留布尔语义。
    - 逐子步采样：两次不同轴速子步（100 rad/s × 1/120 s + 200 rad/s × 1/120 s）累计体积与 `5e-5 × (100/120 + 200/120) / 2π` 一致（`1.9894e-5 m³`），不等于“步后轴速 200 × 整步 1/60”的错误值；`StepProducedVolumeM3`、`FlowM3PerSec`、`EffectiveAngleRad`、`CumulativeShaftAngleRad`、`ShaftOmegaRadPerSec`、`LoadTorqueNm`（`-0.7957747 N·m`，`PreSolveInput`）、`MechanicalPowerW`（159.1549 W）、`Active` 与二次采样不重复均验证。
    - 不产水边界：命令预算拒绝、宿主无 `Drivetrain1D` 能力、反转、停泵均不提交负载且不产水/流量为 0；`Δp=0` 无负载工况仍按正向有效行程产水且 `LoadTorqueNm` 为有效 0；临界停转时负载随正向轴速有界衰减（0.01 rad/s 时扭矩幅值约 `3.58e-3 N·m`，远小于额定值），负轴速不提交扭矩，步后越过零轴速即使负载标记为已施加也不累计排量。
    - 账本：配额按可用容量比例分配且重复预留幂等；按泵授予上限裁剪并记旁通（产出 0.012、授予 0.010、旁通 0.002）；重复/重送窗口 `Duplicate` 不重复入账；未来窗口 `Buffered` 并在缺口补齐后连续排空；负/非有限窗口 `Invalid`；空窗有效；取水返回实际发放量、重复 `RequestId` 幂等、空箱返回 0；超容量显式旁通并满足 `Stored + Extracted + Bypassed = Produced`；业务代次切换重置窗口/库存/回执，同代次幂等；联网结算启用被拒绝并返回原因。
    - ERG-08：同一 120 段物理记录（总 10 L）以 120 Hz 逐段、60 Hz 两段合批、30 Hz 四段合批分别消费，三账本存储/旁通/取水一致；乱序 3→1→2 缓冲后连续入账且重送不重复；容量 4 L 时三账本均为存储 4 L、旁通 6 L，取水 3 L 后余 1 L，守恒成立。
  - `T136` 定速 1200 RPM 10 s 工况（11.20 s）：
    - 轴速由调速器与泵负载闭环稳定；实测 10.0167 s 窗口内产水 **10.0161 L**（换算自泵累计体积），平均轴速 **125.6575 rad/s**（约 1199.96 RPM），平均负载扭矩 **−0.7957747 N·m**，平均机械功率 **99.9950 W**，平均流量 **0.0009999505 m³/s**（约 0.99995 L/s），与 `−Δp·D/(2π)` 和 1 L/s×10 s 期望一致。
    - 水箱结算：测量窗口内存储增量 **10.0161 L** 与泵产出相等；测量结束时水箱累计 **10.4973 L**（包含测量前调速器/泵稳定阶段的约 0.48 L 入账）；容量 20 L 未满。
    - GT 计划中泵输出阶段/单位与注册 schema 一致（`LoadTorqueNm` 为 `PreSolveInput`，角度/体积/流量/功率/轴速均为 `PostSolveResult`）。
  - `T137` 自由转速有/无负载差异、反转、停泵与取用（10.68 s）：
    - 自由转速电动机（2 N·m、60 RPM、节流 1、空挡）分别驱动零压差泵与 100 kPa 泵：零压差平均轴速 **6.2832 rad/s**、产率 **0.0500 L/s**；带载平均轴速 **5.8800 rad/s**、产率 **0.0468 L/s**、平均负载 **−0.7957747 N·m**、平均功率 **4.6792 W**；带载轴速与产率显著低于无负载（测试断言差值 > 0.25 rad/s 且带载低于空载 3% 以上），未把定速 10 L 当作自由转速结论。
    - 反转：调速器将轴驱动为负向后泵 `ShaftOmegaRadPerSec` 为负、`FlowM3PerSec` 为 0、`Active` 为 false，累计体积与有效角度均不变。
    - 停泵：泵产出被写入测试库存后关闭触发；`FlowM3PerSec = 0`、`Active = false`，随后 0.2 s 内累计体积不变；库存 `Extract` 返回实际发放量并在重复请求时幂等。
  - `T138` 满箱断开取力、空箱取水、双泵共享容量与命令被拒（5.77 s）：
    - 单泵满箱：水箱容量 0.5 L；产水 **0.50118 L**，存储 **0.50000 L**，旁通 **1.184e-6 m³**；达到容量后管理行为将 Enable 请求置 0，泵流量为 0、停转后 0.25 s 累计体积稳定不变；守恒 `Stored + Bypassed = Produced`（容差内）。
    - 取水：首次取 40% 容量返回实际量并保持余量；同 `RequestId` 重送不重复扣减；再取剩余量至空；空箱再取返回 0。
    - 双泵共享：容量 0.8 L；泵 A/B 各产 **0.40112 L**，合计 **0.80212 L**；存储 **0.80000 L**，旁通 **2.247e-6 m³**；两泵同时被公平配额驱动且满箱后两者 Enable 请求均置 0、流量为 0、累计稳定；未重复入账。
    - 空箱/无容量：配额预留为 0 时泵被关闭；空箱取水已在单泵阶段覆盖。
    - 命令被拒：预算占用模块先用满共享命令预算，泵轴仍以约 **30.40 rad/s** 旋转，但泵负载命令被拒，`Active = false`、流量 0、累计体积为 0/无效、负载输出无效，确认不凭轴速或计时器产水。
  - `T139` 表现驱动与可组合/可替换（2.65 s）：
    - 两辆同参数车辆（无表现 vs 启用表现）实测泵累计体积均为 **0.0003698949 m³**、水箱存储均为 **0.0003698949 m³**、负载均约 −0.7958 N·m、取水发放量一致（容差内完全相等）；无表现车辆轴视觉组件保持静止姿态。
    - 表现车辆：轴视觉组件被玩法数值（有效累计转角）驱动旋转；水声音频参数样本值 **0.23871**（L/s 流量映射）；液位自定义目标样本值 **0.03699**（库存/容量）；泵速自定义目标样本值 **29.997 rad/s**；绑定计划无错误诊断。
    - 清空表现绑定后泵负载不变、累计体积与水箱入账继续增长、轴视觉恢复静止位；重新绑定后表现样本恢复；更换同水箱的管理行为模板后泵负载不变、库存未重置并继续增长、取水仍成功、新行为实例激活（存储达 **0.00044097 m³**）。泵模块、管理行为、表现绑定可分别替换，账本由共享水箱所有者持有。

### 全量回归

- 命令：`-CirrovaTest=ALL`
- 报告：`Saved/CirrovaTests/20261229-063829/report.json`；日志：`Saved/Logs/M6-ALL.log`。
- 结果：**119/136 通过**（上一轮 M5 为 114/131；新增 5 个场景全部通过）。`T106`（履带快照/恢复/重建，指标 `tracked_restore_max_diff = 2.320965528488159` 不变）、`T121`、`CORE`、`T131`–`T134`、`T135`–`T139` 均通过。
- 17 个失败仍恰好为既定环境失败清单，无新增失败：
  `T0`、`T10`、`T25`、`T27`、`T28`、`T30`、`T31`、`T33`、`T34`、`T35`、`T36`、`T56`、`T62`、`T64`、`T70`、`T77`、`T110`。

## 验收对照

| M6 条目/通过条件 | 证据 |
| :--- | :--- |
| 示例扩展轴驱动泵（真实 `Shaft` 端口，不用 `EngineRPM`）；正转抽水、反转不抽、失去动力/停泵/满箱策略 | `CirrovaTestPumpExample.cpp`（`Pump` 模块只从 `Context.Shafts`/`ShaftOmegaRad` 与逐子步步后轴速取值；端口 0 `Trigger`、端口 1 `Shaft`，模式要求两者连接且宿主具 `Drivetrain1D`）；`T135`（反转/停泵/无能力/负载拒绝不产水、零压差无负载仍按正向行程排量）、`T137`（反转与停泵集成）、`T138`（满箱置 Enable=0 断取力）。 |
| 同一模型产生负载扭矩与实际泵送量；公式、效率 `(0,1]` 有限、SI 与升换算 | `CirrovaTestPump::ValidateParams/LoadTorqueNm/EffectiveVolumeM3/CubicMetersToLiters`；注册 schema 排他下界；`T135` 公式与边界断言、`T136` 实测 −0.7957747 N·m / 10.0161 L / 99.995 W、`T137` 自由转速负载差。 |
| PT 依据可工作条件提交负载；按求解后逐子步实际工作行程产生增量；无能力/被拒/失连/停转不产水；命令接纳回执；临界停转防反向驱动；输出带阶段/单位/有效性 | `CirrovaCommandBuffer.h` 接纳回执；`CirrovaVehicleAsync.cpp` `NotifyEffectorsPhysicsSubstep` 在约束主路径与回退子步各调用一次；`Pump` 的 `OnPhysicsSubstep` 仅在宿主能力、负载实际施加、连接与正向轴速条件下累计，`SamplePostSolveOutputs` 输出带阶段/单位/有效位；`T135` 逐子步两段采样（区分整步错误值）、预算拒绝/无能力/反转/停泵/临界停转有界单向断言；`T136`/`T137`/`T138` 集成验证；GT 计划阶段核对。 |
| 水箱按权威区间入账、取水返回实际发放量、容量/启停反馈后续输入快照、多泵共享有界额度、不足整步显式旁通、重复取水/重送幂等、业务游标/区间确认 | `FCirrovaPumpTankOwner` 账本与 `UTestPumpTankManagerBehavior`（模块输出订阅→窗口配额预留→`RequestControl` 同步到模块触发电平）；`T135` 配额/比例分配/授予裁剪/旁通/乱序/重复/业务代次/联网拒绝与 ERG-08 30/60/120 Hz；`T138` 满箱关闭 Enable、双泵共享容量、空箱/重复取水；`T151`（M8 收尾）覆盖版本化账本快照保存/恢复、17 个非法/结构矛盾/容量不兼容快照拒绝且全有或全无、恢复后重送/取水幂等、继续结算守恒与业务代次交互（仍不改网络协议/序列化，`SetNetworkSettlementEnabled(true)` 维持拒绝）。 |
| 泵速驱动轴动画、流量驱动水声、库存驱动液面；泵/库存/取水口可组合可独立替换；关闭表现不影响负载/库存/取水 | `GameplayValue` 表现来源（场景变换旋转、音频参数、自定义目标）；`T139` 两车对照（产出/存储/负载/取水完全一致）、轴视觉/水声值/液位值/泵速值有效、清空/重绑表现与替换管理模板不影响物理与账本。 |
| 通过条件：定速 1200 RPM、0.05 L/rev、η=1、100 kPa、10 s → 10 L、−0.796 N·m、100 W；自由转速有/无负载差异；反转/满箱/空箱/双泵/重复取水/重送同一区间；停泵流量 0 库存可取 | `T136` 实测 10.0161 L、−0.7957747 N·m、99.995 W、125.6575 rad/s；`T137` 自由转速负载差（6.283→5.880 rad/s，0.0500→0.0468 L/s）、反转与停泵取水；`T138` 满/空/双泵/重复取水/重送；`T135` 重送窗口与 ERG-08；`T138` 命令被拒。 |
| 标准车与履带无回归；不改资产/求解器/编辑器/网络协议 | 全量报告 119/136，失败恰为既定 17 项；`T106` 指标不变、`CORE`/`T121`/旧场景通过；改动仅插件源码、测试与文档。 |

## 未验证项与边界

- **网络协议与联网结算**：未修改网络协议/序列化格式。账本实现了本地业务代次、窗口序列、预留额度与区间幂等确认（业务游标/区间机制），但 `SetNetworkSettlementEnabled(true)` 显式返回失败并说明原因，仅走本地 GT 非回滚权威路径；未做专用服务器、双端 PIE、跨客户端权威区间确认、运行态存档持久化或断线重连结算，留待 M8。M8 收尾已由测试扩展 `T151` 补齐账本版本化内存快照 `SaveState`/`RestoreState`（严格拒绝/全有或全无/恢复后幂等与守恒，见 M8 证据），不改网络协议/序列化，联网结算与跨进程场景仍保持未验证。
- **求解器与临界停转策略**：未改求解器数值路径或求解顺序，也未新增求解器“有界单向行”。泵在模块侧采用有界单向负载：仅正向轴速超过最小值时提交，接近停转时负载随正向轴速线性衰减到零，反向/停转不提交；`T135` 验证近停转扭矩幅值有界、负轴速无命令、步后越过零不计排量，`T137` 验证反转不抽。若后续需要求解器级单向行，可在不改本阶段外部契约的前提下替换该模块策略。
- **逐子步路径覆盖**：约束主路径与回退子步两处均已在 `CirrovaVehicleAsync.cpp` 调用逐子步通知；`T135` 用两次不同轴速子步直接验证累计语义，`T135`–`T139` 集成场景运行正常宿主路径，未单独强制锁定“约束耦合开启/关闭”两种模式分别重跑全部泵集成场景；两种路径共享同一回调实现。
- **表现真实性**：无头运行（`-nullrhi -nosound`）下音频参数与自定义目标只验证样本值与绑定计划诊断，未验证真实声波输出、渲染外观与资产绑定；未实现/验证编辑器交互、蓝图资产选择或 PIE（属 M7）。表现目标绑定通过测试夹具构造，未修改原车蓝图或资产。
- **示例作用域**：泵、调速器、预算占用模块、水箱账本与管理行为均放在 `CirrovaTests/Private` 测试扩展中注册/使用，未固化进 Cirrova 内核、`CirrovaModules` 内置模块或原车资产；尚未提供面向使用者的 .uasset 示例（属后续编辑器/资产工作）。
- **资源与观点边界**：未实现储水质量反馈、完整流体/管网求解或压力-流量动态曲线；压差为显式输入参数，效率为常量；自由转速测试使用低速电动机（60 RPM、2 N·m）验证负载差，不代表通用动力总成标定。
- **取水/容量边界**：账本按浮点容量与窗口配额结算，超容量/超授予以显式旁通累计；多泵配额按请求比例分配（`T138` 验证等参数双泵各半并共同关闭），非等参数/动态增删泵的组合未单独覆盖；最后不足一整步通过有效工作行程与旁通记录处理，未验证分布式网络乱序重放（仅本地乱序缓冲）。
- **命令拒绝边界**：集成仅验证共享命令预算被占满导致的泵负载拒绝；纯测试覆盖未连接轴、无宿主能力、非法/零/非有限扭矩与负目标槽；未逐项集成验证所有非法参数路径（参数 schema 校验已在 `T135` 覆盖）。
- **多车与性能**：`T139` 用两车验证表现开关等价性；未做多车网络同步、性能预算、长期内存/交易压力测试（M8）。

## 与 M7/M8 的衔接

- **M7（编辑器/诊断/迁移）**：当前泵/水箱/管理行为与资源账本在测试扩展中，`GameplayValue` 表现绑定为 C++ 夹具配置；M7 可将其提升为可选示例资产/蓝图与编辑器端口/表现检查，复用现有模块 schema、图校验与行为模板配置，不改变本阶段 GT/PT 契约。
- **M8（网络/性能/最终交付）**：本地业务代次/窗口游标与幂等取水接口已预留；M8 已由 `T151` 关闭运行态账本快照保存/恢复（版本化 `FCirrovaPumpTankOwnerState`、拒绝非法/矛盾/容量不兼容、全有或全无、恢复后重送/取水幂等与守恒、业务代次交互），但未修改网络协议/序列化，联网权威区间确认、专用服务器、双端 PIE、真实延迟/丢包与 `SetNetworkSettlementEnabled(true)` 受支持路径仍按 M8 决策保持未验证；同时保留 `T135`–`T139` 作为回归基线。
