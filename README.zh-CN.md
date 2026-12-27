[English](README.md) | 简体中文

<!-- PROJECT LOGO -->
<br />
<div align="center">
  <a href="https://github.com/TrifingZW/Cirrova">
    <img src="Resources/Icon.png" alt="Logo" width="128" height="128">
  </a>

  <h1 align="center">Cirrova</h1>
</div>

## 关于

Cirrova 是一个面向 Unreal Engine 5 的 C++ 载具仿真插件。它以类型化多域端口图描述载具结构，求解一维传动并实现轮胎与悬挂模型，再通过 Chaos 的接触查询、约束系统与刚体积分完成载具动力学。

Cirrova 最初是 liminal 的 Unreal Engine 5 实现，原先由 liminal 提供的端口图容器与仿真运行时现已由本仓库维护；插件运行时不依赖 liminal，liminal 已冻结。

各条载具仿真路线的机制与取舍对比，见[载具物理仿真路线研究报告](Docs/vehicle-physics-routes.md)。Cirrova 采用路线二「求解器内约束（冲量驱动）」：轮胎摩擦与制动扭矩以约束行进入 Chaos 求解器，悬挂使用原生 Chaos 悬挂约束；路线一「外力施加者」保留为回退路径。

## 哲学

载具不被限定为固定的汽车拓扑。它是由单元与模块通过类型化多域端口图连接而成的组合体：底盘、车轮和悬挂是单元，履带、螺旋桨、推进器、升力面以及主题专属部件也可以是单元或模块。图只记录部件之间的连接及其共享关系，不枚举载具类型；标准车只是由同一张图拼装出的一个预设，不是单独的代码路径。

组合关系与求解方式按耦合边界划分。必须共同求解才能共享状态、保持能量守恒或竞争约束的关系（传动转速与扭矩平衡、摩擦与锁止、硬运动学约束）由集中式求解器处理：`CirrovaContainer` 中的一维求解器以及 Unreal 运行时中的 Chaos 约束。可独立求值并作为效果施加的部件使用分布式模块：烟花、推进器、气球和雨伞模块保有自身状态，通过命令缓冲提交力、扭矩或轴扭矩。只传递信息的关系使用信号域与控制图。图始终是组合与关系的唯一真源，连接决定执行方式：模块接上传动轴后进入一维解算，同一个模块只接入触发信号时作为效应器运行，未接线时保持惰性。模块契约声明端口、能力与执行模式；编译器依据实际连接和宿主能力选择模式，模块产生的物理变更统一经过命令缓冲。

因此，新主题通过增加带新端口与新模式的单元、模块或效应器扩展载具，而不是向中心化载具类增加分支或单纯提高数值。主题专属规则留在各自的模块执行器内，不改变核心语义。

## 特性

- **端口图容器**（`CirrovaContainer`）：端口带有物理域、方向与连接容量；节点、端口与边使用世代 ID；支持连接校验、脏标记与运行时拓扑修改。域包括 `Rotational1D`、`Spatial6DoF` 与 `SignalScalar`。尚未实现流体/燃料域。
- **图编译**：将编辑态图拍平为信号指令序列、旋转动力岛与速度级约束、带静止位姿与关节描述的空间运动学树，以及编译后的模块列表。信号环、空间环、空间连接未接到根节点、重复稳定 ID、无法解析或存在歧义的执行模式都会导致编译失败。
- **一维传动求解**：具有刚性或传动比耦合的旋转体、等效惯量查询、发动机扭矩曲线、怠速控制与发动机制动；变速箱、带可选摩擦限滑的开式差速器、离合器、制动器、车轮摩擦与开式差速约束；顺序冲量求解。
- **轮胎与悬挂模型**（`CirrovaEngine`）：带摩擦椭圆的纵向冲量对齐、独立的纵向/侧向摩擦系数、载荷敏感附着、静摩擦倍率、低速侧向阻尼、滚动阻力、只推不拉的悬挂法向力和防倾杆力。
- **载具运行时**（`Cirrova`）：车轮配置、驱动布局（`RWD`、`FWD`、`AWD`）、可配置轴组与中央差速器、原生 Chaos 悬挂约束及弹簧力回退、轮胎约束接入 Chaos 求解器及显式子步回退，另外支持 ABS、TCS、阿克曼转向与转向速率限制、手刹、扭矩矢量、发动机制动曲线、空气动力学、防翻滚、静止保持与逐轮遥测。扩展能力包括电动机原动机、离合器、手动/自动变速箱状态机（换挡时间、滞后、动态换挡点、倒挡处理）、传动效率补偿、逐轮轮胎/槽位配置、滑移图、侧偏角限幅、滑移修正、力作用点、逐轮制动/辅助、自动手刹、转向动力学、悬架力效应、轮速上限、轮角累积与载具事件。
- **现代仿真基线（参考 JoltPhysics，`SimulationVersion=2` 按需启用）**：版本化不可变解析设置与二进制/JSON 导出、校验聚合与运行态重建；弹簧三模式、基于粒子惯量的有效质量与几何补偿；俯仰/侧倾稳定性约束容器、求解器内防倾杆与动态地面两体轮胎约束；轮胎 μ 曲线、摩擦合成策略与自定义最大冲量策略；1D 岛隐式求解、变速箱阶段/升挡门控与速度比限滑；车轮/原动机角阻尼；休眠门控；接触 LOD 与预测；真凸包圆柱探针；悬挂力点模式；重力覆盖与有效世界 Up；带角力矩与线性冲量补偿的倾角辅助；履带载具（`FTrack`/`FTrackPair`、共享轮端 DOF 组与履带传动运行时）；阶段钩子（`ICirrovaVehicleStepHook` 阶段回调与轴扭矩命令）；完整持久状态记录（轮胎约束 warm-start/组状态、稳定性状态、1D 求解器行；设置 schema 7）。Chaos 私有头边界收敛于 `FCirrovaPhysicsAdapter` 与两个自定义约束容器。
- **输入、录制与确定性**：默认/回放/随机输入生产者、类型化命名通道与缓冲动作、控制闸门、平滑、量化、输入录制/回放、带一次性脉冲的挡位请求状态机、时间膨胀输入与多子步脉冲消费语义。
- **拓扑生命周期与物理根**：物理状态生命周期管理、Cluster Union 物理根（地面不是受支持的单粒子代理时回退到射线弹簧悬挂）、运行时拓扑重建、车轮启停、部件快照应用、部件重挂、原位车轮限速更新、可选 Cluster Union 部件追踪器、状态快照保存/恢复、复位与传送 API，以及视觉件碰撞抑制生命周期。
- **网络物理预测**：可选的 UE 5.9 Chaos Network Physics 预测接入：运行时创建/复用 `UNetworkPhysicsComponent`，有界 USTRUCT 输入/状态与 StructOps `NetSerialize`，有界 delta 序列化与校验/fuzz 加固，自描述状态记录，重演期间输入覆盖，重演输出抑制以及可选地面平面重演缓存（`Cirrova.Net.ResimRaycastCache`）。
- **表现与反馈**：非骨骼组件动画、骨骼动画辅助、声音组件、Widget 组件、点火组件与闸门、Socket 查询、遥测/视图接口、性能测量（0-30/0-60/四分之一英里/制动）、事件与调试 HUD/CVar 工具。
- **接触探针**：射线、球体扫掠与圆柱模式。`SimulationVersion=2` 的圆柱模式按 `CylinderConvexSides` 与 `CylinderConvexRadiusFraction` 扫掠真凸包圆柱；凸包构造失败时降级为双球扫掠并输出 `bCylinderProbeApproximate` 与 `CylinderProbeFallbackCount`。版本 1 保持旧 3 射线包络。支持逐轮探针覆盖、最大坡角与接触过滤。车轮接触通过对阻挡对象进行探针查询求解；车轮不是物理世界中的刚体。
- **模块**（`CirrovaModules`）：类型注册表支持端口声明、执行模式、宿主能力需求与参数 schema；严格且有界的 JSON 图文档；带预算的单物理步命令缓冲；内置 `Firework`、`Thruster`、`Balloon`、`Umbrella` 与 `Propeller` 效应器。螺旋桨具有信号驱动与轴驱动两种模式。
- **外部模块**：宿主可注册模块类型，并按稳定 ID、端口与模式添加实例。执行器运行在物理线程，通过命令缓冲提交力或轴扭矩，不访问 UObject、UWorld 或蓝图。
- **控制图**：独立的游戏线程有限数据流图，包含输入、常量、数学、逻辑、控制与输出节点。反馈环必须经过 `Delay` 或 `Memory`。文档支持校验、编译、JSON 序列化，并在原位替换时迁移状态。
- **验证**：核心 C++ 自检（`CORE`，5262 项）加 110 个 Unreal 自动化场景（既有 78 个场景 + 31 个 Jolt 基线场景 `T83-T113` + `CORE`），可通过命令行选择（`-CirrovaTest=ALL` 展开全部集合）；测试运行器内部固定 60 Hz 逻辑帧率（仍建议加 `-ExecCmds="t.MaxFPS 60"`）。`T110` 为多载具 LOD/压力基准，可用 `-CirrovaStressVehicles=N`（默认 16）或 `-CirrovaStressAll=1` 配置；64 车与 225 车指标记录在 `Docs/Plans-Jolt/04-Cross-Check-and-Verification-Log.md` §8.1。覆盖包括 T81 重演射线缓存、T82 Cluster Union 部件追踪器、T100 真凸包探针、T103 状态记录重演一致性与 T112 阶段钩子顺序/命令/清理。网络预测数据/快照测试为单进程运行；双端延迟/丢包行为需按手工 PIE 清单验证（见 [Plans/05](Docs/Plans/05-Implementation-Roadmap-and-File-Map.md) §4.3 与 §6）。

## 行为

1. **编辑与计划发布**：`UCirrovaVehicleComponent` 在开始游戏时根据车轮与传动配置构建固定载具拓扑，并把运行时注册到 `UCirrovaSchedulerSubsystem`。通过 `TrySetModules`、`TrySetModuleGraph` 或 JSON 进行模块编辑时，会复制基础图、在游戏线程编译候选，并作为计划修订发布。编译失败不会改变已接受的计划与输入。
2. **编译**：容器编译器（`CompileWithCapabilities`）将图转换为扁平运行计划。外部模块执行模式按已连接端口与宿主能力位选择；特异度优先于优先级，并列或无匹配都会导致编译失败。物理线程只在物理步边界切换计划，并尽可能从旧计划继承共享端口载荷。
3. **物理步**：在 Chaos 预仿真阶段，调度器收集输入，组件求值控制图并快照触发电平、阻挡对象与当前计划。物理回调解析车轮接触、悬挂载荷与模块命令，写入轮胎约束设置或回退力，并施加命令缓冲中的力。后求解阶段消费轮胎冲量，将车轮反作用力矩回注一维域，推进传动系统并产出载具输出。
4. **悬挂与轮胎路径**：为受支持的单粒子地面代理创建原生悬挂约束；不受支持或强制回退时改用射线弹簧力。共享轮胎摩擦约束容器与求解器可用时，轮胎摩擦与制动扭矩作为 Chaos 约束求解；否则回退路径以显式子步积分轮胎力，目标子步长 2.5 ms、最多 32 步，并在步长过大时标记预算超限。
5. **模块与控制**：模块效应器在 `PreSolve` 阶段运行，读取当前模块上下文，只写入 `FCirrovaCommandBuffer`。控制图在游戏线程运行，把输出通道映射为触发电平；它不直接修改载具图，也不访问物理线程。
6. **遥测与诊断**：游戏线程在每次物理步后接收逐轮遥测快照，包含接触、悬挂、轮胎与冲量状态。`UCirrovaDiagnostics` 暴露已注册载具数量、活动轮胎约束数量、物理步耗时、重演帧计数与网络序列化拒绝计数。
7. **拓扑与状态变更**：拓扑重建在游戏线程编译候选计划，按稳定标识迁移逐轮/传动状态，并只在物理步边界切换。`ResetVehicleState` 在物理边界清空输入与运行态而不重建物理约束；`TeleportVehicle` 移动物理根并刷新下一物理步接触。
8. **网络预测与回放**：项目设置开启 Physics Prediction 时，`UCirrovaVehicleComponent` 在拥有者上创建或复用 `UNetworkPhysicsComponent`，注册 `FCirrovaNetworkPhysicsTraits` 数据历史，并通过加锁的 `FCirrovaNetworkBridge` 桥接 GT/PT 数据。输入记录为有界快照，状态记录为自描述稳定键记录；重演帧消费历史输入/状态、更新状态镜像，并抑制 GT 可见输出/事件直到恢复正常模拟。状态快照可进程内保存并排队恢复；预测关闭时除维护快照桥外不执行网络路径。

## 限制

- **成熟度**：Cirrova 是版本 `0.0.1` 的测试/实验软件，尚未达到生产可用状态，API、序列化格式与行为可能变化。
- **平台与引擎耦合**：当前只在 UE 5.9 Win64 上完成构建与测试；Development Editor/Game 与 Game Shipping 构型编译成功（2026-12-28），显式 LTO 配置与非 Win64 平台尚未验证。Chaos 私有头文件仅由 `Private/CirrovaPhysicsAdapter.*`、`Private/CirrovaWheelFrictionConstraints.*` 与 `Private/CirrovaVehicleStabilityConstraints.*` 包含；插件其余源码通过 `FCirrovaPhysicsAdapter` 与不透明句柄访问 Chaos。Chaos 内部实现或上述头文件变化时仍可能需要修改适配层并重新验证。
- **模拟范围**：只存在 `Rotational1D`、`Spatial6DoF` 与 `SignalScalar` 三个域。流体/燃料、电气系统、轮胎磨损、热模型与软体载具均未实现。
- **车轮接触**：车轮是接触探针，不是碰撞体。探针精度取决于所选模式与阻挡对象集合；原生悬挂约束要求受支持的单粒子地面代理。不受支持的地面（含 Cluster Union 子粒子地面）会回退为弹簧力悬挂，轮胎力回退路径有固定子步预算。
- **稳定性辅助**：`SimulationVersion=2` 且 `MaxPitchRollAngle > 0` 时，俯仰/侧倾限制由求解器约束容器承担，防倾杆进入悬挂目标/长度计算；`SimulationVersion=1` 保留旧后处理修正与显式防倾杆力。静止保持与防翻滚仍是显式运行时行为，会修改速度或旋转以抑制漂移。
- **网络与持久化**：仅支持 Chaos Network Physics 预测路径；不提供传统 RPC 复制或非预测联机，且未实现 NetToken/Iris 压缩。网络物理需开启引擎 Physics Prediction 项目设置，自动化验证覆盖单进程测试与确定性快照/回放检查；双端延迟/丢包行为需在 PIE 中手工验证。重演地面缓存只适用于静态地面平面，缓存重演帧中将动态地面速度近似为零；动态/运动地面会使缓存失效。设置记录在二进制与 JSON 中均使用 schema 版本 7，旧版本或未知版本整体拒绝。除既有字段外，状态记录还包含轮胎摩擦持久槽（warm-start、上步累计冲量与共享组状态）、稳定性约束槽与 1D 求解器行；步内求解冲量一并记录，但跨时刻快照比较只要求跨步持久字段保持不变。载具、模块与控制图的运行态不会跨进程重启保存或恢复；状态快照与模块/控制图状态迁移仅限进程内。
- **履带载具**：履带模式是 D4 明确设计选择，而非缺失能力。它使用 `FTrack`、`FTrackPair` 与 `FWheel` 容器单元及共享轮端 DOF 组与组制动，刻意不创建容器发动机/离合器/齿轮箱节点；发动机、离合器与变速箱状态位于 `FCirrovaTrackedDrivetrainRuntime`，履带扭矩在驱动口注入；不创建 PTO 锚点与驾驶舱输入节点，倒挡/左右比请求经命名输入通道传入。
- **阶段钩子与扩展**：在下一次拓扑重建前注册的 `ICirrovaVehicleStepHook` 回调会冻结进解析设置。由于 UE 默认关闭 C++ 异常，钩子不得抛出异常；钩子与模块命令均经过清洗并受预算限制（每个钩子默认 64 条），`OnPostSolve`/`OnVehicleReset` 的命令指针为空（只读）。
- **手工验证**：无头代理环境无法验证可视化/交互目标。`Docs/Plans-Jolt/03-Roadmap-Test-Plan.md` §4.6 的 M-1..M-5 仍标记为未验证：视觉化调试绘制（M-1）、编辑器 PIE 中版本 2 操控与调参体验（M-2）、双端网络预测延迟/丢包（M-3）、目标硬件/Shipping profiler 性能（M-4）以及既有表现/音频/动画绑定手工清单（M-5）。T110 压力/LOD 指标已归档，但不能替代 M-4。
- **表现与接口**：自动化场景只覆盖视觉动画变换、声音参数/触发布线、点火状态逻辑与遥测的逻辑/数据层；视图/Widget 回调接线、音频输出（含 MetaSound）、骨骼动画渲染/AnimNode 行为、Widget 视口/UMG 交互以及点火复制/RPC 行为需在 PIE 中手工验证（见 Plans/05 §6）。
- **配置限制**：模块图与控制图都有固定的大小、扇出、参数与转移数量上限，超限文档会在校验阶段被拒绝。控制图反馈必须经过 `Delay` 或 `Memory`，且控制图只在游戏线程运行。
- **模块**：仅提供列出的内置模块类型。外部模块执行器属于物理线程代码，必须遵守命令缓冲与线程安全规则；插件不会自动让任意蓝图逻辑在物理线程上安全执行。`UCirrovaClusterUnionPartTracker` 是可选便利辅助，只把带轮名称/标签前缀的 Cluster Union 子件映射为轮部件快照；不做模块角色映射，也不是核心仿真路径所必需。

## 参与贡献

欢迎参与改进。功能建议、问题反馈与代码改动都可以通过 Issue 或 Pull Request 提出；参与前请阅读仓库的 [`CODE_OF_CONDUCT.md`](CODE_OF_CONDUCT.md)。

1. 复刻（Fork）本仓库
2. 创建功能分支（`git checkout -b feature/your-feature`）
3. 提交改动（`git commit -m 'Add your feature'`）
4. 推送分支（`git push origin feature/your-feature`）
5. 发起 Pull Request

如果只是想提出建议，也可以直接创建带 `enhancement` 标签的 Issue。

### 贡献者

<a href="https://github.com/TrifingZW/Cirrova/graphs/contributors">
  <img src="https://contrib.rocks/image?repo=TrifingZW/Cirrova" alt="贡献者" />
</a>

## 许可

本项目采用 MIT 许可。仓库根目录的 [`LICENSE.md`](LICENSE.md) 包含许可文本。

## 联系

维护者：TrifingZW

- 邮箱：<TrifingZW@gmail.com>
- 仓库：[https://github.com/TrifingZW/Cirrova](https://github.com/TrifingZW/Cirrova)
- 问题反馈：优先使用仓库的 Issues
