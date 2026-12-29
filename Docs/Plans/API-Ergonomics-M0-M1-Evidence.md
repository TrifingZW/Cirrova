# Cirrova API 人体工程学｜M0 与 M1 实施证据

记录日期：2026-12-29。范围：首个评审包 M0（旧车基线与测试夹具）与 M1（只读 `FrontLeft : Wheel` 角色契约）。本轮未修改原车资产、求解器、编辑器模块或网络协议，未自动迁移旧资产。

## 工作区与运行环境

- 插件：`D:/UnrealProjects/CirrovaExample/Plugins/Cirrova`，基线提交 `a48d76c`；工作期间仓库新增用户提交 `9146399`（`Docs/Plans/API-Ergonomics-Handoff.md` 与文档排版，无代码改动），本轮代码与测试改动均在工作树，未提交。
- 宿主：`D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject`，地图 `/Game/CirrovaExample/CirrovaExampleLevel`。
- 构建：UE 5.9，Win64 Development Editor（`CirrovaExampleEditor`），MSVC 14.52。
- 运行：`UnrealEditor-Cmd.exe <uproject> /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=... -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput`。测试子系统固定 60 Hz 逻辑帧；本环境无渲染/音频，未做编辑器交互、多人 PIE、Cook、打包或 Shipping 验证。
- 注意：失败场景的报告/日志判定为 FAIL，但该命令行进程返回码仍为 0；验收以 `report.json`、`summary.txt` 与日志中的“全部完成，通过 x/y”为准。

## 实际改动

| 文件 | 内容 |
| :--- | :--- |
| `Source/Cirrova/Public/CirrovaRoleContract.h`、`Private/CirrovaRoleContract.cpp` | 最小角色契约：`Wheel` 类型、声明、提供者映射、字段/单位/时间语义描述；`Travel` 自由长度为零位、压缩为正。 |
| `Source/Cirrova/Public/CirrovaObservation.h` | 角色句柄、只读样本、查询结果状态、诊断条目与拓扑计数快照。 |
| `Source/Cirrova/Private/CirrovaBindingResolver.h/.cpp` | 无状态解析与诊断：角色/映射校验、按稳定标识解析布局槽位、句柄代次/布局/绑定校验、布局哈希。 |
| `Source/Cirrova/Public/CirrovaVehicleComponent.h`、`Private/CirrovaVehicleComponent.cpp` | 组件角色声明/映射属性与只读查询 API；实例 ID、物理代次、注册实例 ID、布局 ID、原始样本缓存、数据身份诊断；重建/启停/销毁时失效旧样本；按实体与布局限制前后样本插值；GT 缓存拓扑计数。 |
| `Source/Cirrova/Private/CirrovaVehicleRuntime.h`、`Private/CirrovaVehicleAsync.cpp` | 运行态轮布局 ID；轮输出附加稳定 ID 与自由长度；车辆输出附加布局 ID。 |
| `Source/Cirrova/Private/CirrovaSchedulerSubsystem.h/.cpp` | `RegisterVehicle` 回传分配的车辆实例 ID，供组件绑定到输出身份。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarioLegacyBaseline.cpp` | `T114` M0 旧车基线场景与 `Legacy-baseline.json` 产物。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarioRole.cpp` | `T115` 双实例与生命周期、`T116` 0/1/多观察者零负载对照。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarios.h/.cpp` | 注册 `T114`、`T115`、`T116` 名称与工厂。 |

## 验证记录

### 改动前基线（M0）

命令：`-CirrovaTest=CORE,T28,T29,T34`

- 报告：宿主 `Saved/CirrovaTests/20261229-001504/`；日志：宿主 `Saved/Logs/M0-baseline-CORE-T28-T29-T34.log`。
- 结果：2/4 通过。`CORE` 5312 项通过；`T29` 通过；`T28` 超时（12 s）；`T34` 报“vehicles were not registered”。
- 既有失败归因：该地图常驻一辆关卡旧车（`BP_CirrovaCar_C_0`）并始终占用一个调度器注册名额。CSV 显示 `T28` 的 `registered_vehicles=2`（期望 1）、`T34` 为 4（期望 3）；两者按绝对注册数等待，故失败。未通过修改断言掩盖。

### M0：`T114`

命令：`-CirrovaTest=T114`

- 报告：`Saved/CirrovaTests/20261229-003858/`（含 `M0-baseline.json`（历史产物名，现为 `Legacy-baseline.json`）、`T114.csv`、`report.json`、`summary.txt`）。
- 结果：PASS（约 4.4 s）。
- 产物记录：地图/构建配置/平台/固定 60 Hz；旧车 `BP_CirrovaCar_C_0`（根 `ChassisBox` BoxComponent，1200 kg，QueryAndPhysics；组件 `CirrovaVehicle`；4 轮 StableId 0–3、挂点与可转向；视觉绑定 `Wheel.0`–`Wheel.3`；解析设置哈希 `8185517427599707470` 与完整设置 JSON；模块列表、控制图、预测选项）；隔离夹具物理根、轮序、显式 StableId 101–104/201–204、固定输入、事件顺序（5 条）、分阶段直行/转向/制动/离地/重建测量、物理步耗时与内存快照。
- 固定输入与物理数值容差写入场景顶部常量；身份字段（StableId、轮序、挂点、组件身份、事件时间单调）使用精确断言，动力学量使用独立容差常量。重建后轮序精确变为 `102,101,103,104` 对应交换后的配置；重建阶段未产生新的轮增删事件（稳定 ID 集合未变）。

### M1：`T115`（双实例、生命周期与只读查询）

命令：`-CirrovaTest=T115`（首次运行报告 `20261229-005115`，修正测试等待时序后通过报告 `20261229-005217`）

- 结果：PASS（约 1.6 s）。
- 装配：A 默认轮序 StableId 17–20，B 整项反转轮序（StableId 44/43/41/42）；两车 Actor 名与装配标记组件名不同（`RoleMarkerA`/`RoleMarkerB`）；A `FrontLeft -> 17`，B `FrontLeft -> 42`，输入可区分（A 0.45/+0.35，B 0.65/−0.40）。
- 覆盖断言：初始 `PendingSample`（A/B 均记录为 1）；未声明角色 `RoleNotDeclared`、无映射角色 `Unbound`、默认句柄 `InvalidHandle`；原始样本逐字段对照 `GetWheelStates()`（转向/自转/接地精确一致，行程为 `RestLength-SuspensionLength`），表现样本对照 `GetInterpolatedWheelStates()`；A/B 读数明显不同（转向差约 26.1 deg、自转差约 2.32 rad、行程差约 0.0029 m）；跨实例句柄 `StaleHandle`；失败重建保留旧有效句柄与代次/布局；禁用稳定 ID 17 后旧句柄 `StaleHandle`、解析 `ProviderUnavailable`、诊断含 `Role.ProviderUnavailable`；重新启用后立即 `PendingSample`、旧句柄失效、新样本恢复对应原始遥测；重排后槽位 0→1、立即 `PendingSample`、新槽位对应稳定 ID 17；销毁 A 后重建 A2（不同组件实例 ID/代次），旧 A 句柄在 A2/B 上均为 `StaleHandle`，A2 新句柄样本有效；B 全程句柄、代次、布局与读数保持有效且与原始遥测一致；高空静止载具验证合法零值（`SampleValid`，转向角/自转角为 0、不接地、行程 = −0.150 m，即自由长度减弹簧长度）。
- 未覆盖：重复声明/重复映射/非法稳定 ID 的诊断文本与查询返回未单独场景化断言（由解析器实现与诊断码提供）。

### M1：`T116`（0/1/多观察者零负载对照）

命令：`-CirrovaTest=T116`

- 结果：PASS（约 1.8 s）。
- 装配：3 辆同装配、同输入（0.60/0.25）、同 StableId 17–20，横向错开。V0 零查询；V1 每帧解析并读 `FrontLeft` 原始/表现；V2 每帧重新解析并读取 `FrontLeft`、`FrontLeftGauge`（均映射 17，共享提供者）与 `RearRight`（20）。
- 结果：三车最终位移/线速度/角速度/转速/悬架长度/轮角在数值容差内一致；最大位移差约 0.0021 m、线速度差约 0.0012 m/s、轮 Omega 差约 0.0034 rad/s（均在场景容差内）；三车拓扑计数均精确为 27 条图边、63 个端口、1 个旋转岛，首尾与观察级别间不变。各观察级别的角色样本有效且与自身原始/表现遥测一致。

### 回归

- 联合命令：`-CirrovaTest=CORE,T28,T29,T34,T114,T115,T116`，报告 `Saved/CirrovaTests/20261229-005244/`：5/7 通过；仅 `T28`、`T34` 与改动前基线相同的既有失败，`CORE`、`T29`、`T114`、`T115`、`T116` 通过。
- 最终定向命令：`-CirrovaTest=CORE,T29,T114,T115,T116`，报告 `Saved/CirrovaTests/20261229-010522/`：5/5 通过。
- 全量命令：`-CirrovaTest=ALL`，最终报告 `Saved/CirrovaTests/20261229-010556/`：96/113 通过；17 个失败均指向同一环境事实（关卡旧车使绝对注册数/约束数 +1，或依赖绝对数的场景超时）：`T0`、`T10`、`T25`、`T27`、`T28`、`T30`、`T31`、`T33`、`T34`、`T35`、`T36`、`T56`、`T62`、`T64`、`T70`、`T77`、`T110`。新增 `T114/T115/T116` 在全量中均 PASS。本轮未在无关卡旧车的地图上重跑全量，也未对同一未改提交运行全量 ALL 作为严格对照。

## 验收对照

- M1 通过条件对应：双实例身份隔离与轮序无关（`T115`）；原始/插值读数与组件已接纳结果一致（`T115`）；无数据、角色错误、失效句柄、合法零值可区分（`T115`）；0/1/多观察者下物理结果、图边数、端口计数与旋转岛不变（`T116`）；未改原车资产与求解顺序。
- 未验证项（本文记录时点）：无渲染/交互行为；双端 PIE 与延迟/丢包；Cook/打包；非 Win64 平台；完整 M2–M8 能力（资产定义/装配解析、表现绑定、通用整车拓扑、玩法行为、水泵资源、编辑器、网络权威）。旧车配置索引回退与控制图迁移未做新的独立场景验证，M0 第三条主清单项当时保持未勾选。
- **M8 阶段补记（2026-12-29）**：M0 第 3 项已通过隔离场景 `T150` 补齐并由 `API-Ergonomics-M8-Evidence.md` 归档证据（旧车无定义资产路径生命周期、配置索引回退、Propeller 执行器跨修订复用、Filter/Counter 控制图迁移与环境/构建/地图/预测选项指标），与既有 `T114`/`T115`/`T129` 和 `Legacy-baseline.json`（历史报告目录中为改名前的 `M0-baseline.json`）一并勾选；`T35`/`T36` 仍按既有环境失败清单保留、未改断言。

## 下一步

M2：新增可保存定义与角色表、实例覆盖/解析、诊断聚合与候选构建输入分离；随后按计划推进 M3 双车共用资产与表现绑定。
