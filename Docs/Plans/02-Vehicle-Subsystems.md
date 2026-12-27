# 车辆子系统详细设计

日期：2026-12-27
配套：`00-Baseline-Capability-Matrix.md`、`01-Architecture-and-Core-Runtime.md`、`03-Presentation-and-Interfaces.md`、`04-Networking-Prediction-and-Replay.md`、`05-Implementation-Roadmap-and-File-Map.md`、`06-Cross-Check-and-Verification-Log.md`

## 0. 通用约定

1. **单位**：组件/配置/世界位姿使用 UE 习惯（位置 cm、角度 deg、扭矩 N·m、速度按字段名标注）；`CirrovaEngine` 与容器使用 SI（m、rad、kg、N、N·m、s）与容器内部基（X 右、Y 上、Z 前）。所有跨边界换算集中在一处（现有 `CirrovaVehicleComponent.cpp` 的 `CoreToUE`/`CorePoseToUE` 与 `CirrovaVehicleAsync.cpp` 的 cm/m 常量）。
2. **符号**：驾驶输入 `Steering` 正值为左转；容器转向节信号正值为右转；因此内部参考转向角取反（现有约定保留）。轮位横向符号：UE 中 `+Y` 为右；左转时左侧轮（`Y < 0`）为内侧轮。
3. **有限性**：所有浮点输入/计算在进入下一层前使用 `IsFinite` 守卫；非有限配置在 `ValidateConfiguration` 阶段拒绝并给出可读原因；运行时遇到非有限值时按 0/跳过处理并限频告警。
4. **配置兼容**：新配置项默认值必须保持旧行为；旧属性仍是权威输入，除非显式切换到新模型（例：`bUseMotor`、`Axles` 非空、`TransmissionType != Manual` 或非零换挡时间、逐轮显式覆盖）。
5. **稳定键**：轮/轴/传动部件均带 `StableId`（未显式配置时由配置索引/约定生成），用于计划迁移、网络状态、视觉绑定与事件载荷。
6. **纯模型边界**：`CirrovaEngine` 保持无 UE 类型依赖（仅标准库/POD/定长数组/`std::vector`）；`CirrovaContainer` 保持无 UE 依赖。UE 类型（`FVector/FTransform/TArray/FName` 等）只出现在 `Cirrova`、`CirrovaModules` 与测试模块；纯模型所需数据以普通 POD/定长参数传入。
7. **字段字典**：本计划中的 `FCirrova*` 新结构前缀为新增类型；`F*`/`E*` 旧名保留；所有字段首次出现处标注单位、默认值、范围与是否进入遥测/网络状态（详见各表与 04 §3.3）；同一概念仅使用一个名称（如 `MaxRotationVelocityRadPerSec`、`SuspensionBottomOutTolerance`、`SteeringRiseRateDegPerSec`、`SteeringFallRateDegPerSec`、`SelfAligningTorqueGainDegPerNs`、`SteeringAngleRatio`、`EngineTorqueNm`、`FCirrovaModuleOutput`）。

## 1. 动力原动机

### 1.1 内燃机配置（保留旧属性并扩展）

| 配置项 | 旧属性 | 默认 | 单位/范围 | 说明 |
|---|---|---:|---|---|
| 最大扭矩 | `EngineMaxTorque` | 300 | N·m, ≥0 | 扭矩曲线峰值基准 |
| 最大角速度 | `EngineMaxAngularVelocity` | 600 | rad/s, >0 | 硬上限与曲线横轴归一化 |
| 转动惯量 | `EngineInertia` | 0.5 | kg·m², >0 | 1D 求解器使用 |
| 扭矩曲线 | `EngineTorqueCurve` | 空（线性衰减） | RPM≥0, Scale≥0 | 归一化转速比→扭矩比例；空时 `scale = 1 - r` |
| 怠速转速/扭矩 | `EngineIdleRPM`/`EngineIdleTorque` | 0/40 | RPM≥0, N·m≥0 | 怠速补偿扭矩上限；保持现有逻辑 |
| 发动机制动扭矩 | `EngineBrakingTorque` | 0 | N·m≥0 | 线性随转速比制动；曲线模式关闭 |
| 制动曲线 | `bUseEngineBrakingCurve`/`EngineBrakingCurve` | false/默认三点 | RPM→N·m | 现有实现保留 |
| **怠速蠕行比例** | 新增 `EngineIdleCreepTorqueRatio` | 0 | [0,1] | 0 关闭（保持旧行为） |
| **自由升速速率** | 新增 `EngineRevUpRateRPM` | 0 | RPM/s≥0 | 0 不限；仅空挡/离合分离时生效 |
| **自由降速速率** | 新增 `EngineRevDownRateRPM` | 0 | RPM/s≥0 | 0 不限；仅空挡/离合分离时生效 |
| **软限速带宽** | 新增 `EngineRevLimitSoftBand` | 0 | [0,0.5] | 最大角速度前按该比例带宽线性收油（基线 0.1）；0=关闭（保旧行为） |
| **超速制动比例** | 新增 `EngineOverRevBrakeScale` | 0 | ≥0 | 超出最大角速度时的反拖扭矩 = `EngineOverRevBrakeScale * MaxTorque`；0=关闭（保旧行为） |
| **引擎硬钳制** | 新增 `bClampEngineMaxOmega` | false | Bool | true 时求解器硬钳制 `|ω| ≤ MaxAngularVelocity`；默认关闭以保旧 CORE 精确值 |
| 引擎启用 | 复用控制通道 `EngineEnabled`（默认开） | true | Bool | 控制通道/点火组件禁用油门并置此通道；`false` 时无驱动/怠速/蠕行/超速制动，可自由停转 |

### 1.2 内燃机行为

1. **角速度来源**：从容器 `Engine.Shaft` 端口读取上一步角速度 `ω`（PT 每步读前值与步后写回）。
2. **扭矩曲线**：`r = clamp(ω / maxOmega, 0, 1)`；`scale(r)` 对 `EngineTorqueCurve` 按 RPM→`r = RPM*2π/60 / maxOmega` 排序插值（端点钳制）；空曲线时 `scale = clamp(1-r, 0, 1)`。`T_drive = Throttle * MaxTorque * scale`；若 `EngineEnabled=false` 或 `ω >= maxOmega` 则 `T_drive = 0`（断油）。若 `EngineRevLimitSoftBand > 0` 且 `ω > (1 - band) * maxOmega`，再乘 `clamp((maxOmega - ω) / (band * maxOmega), 0, 1)`（软限速线性收油，基线语义，默认关闭）。
3. **怠速控制**：保持现有容器 `FEngine` 语义：当 `ω < idleOmega` 时附加怠速扭矩 `IdleTorqueLimit * clamp((idleOmega - ω)/(0.2*idleOmega), 0, 1)`，`T = max(T_drive, T_idle)`；`IdleRPM=0` 或 `EngineEnabled=false` 时关闭。
4. **发动机制动**：油门 < 0.02 且 `ω > idleOmega` 时：
   - 未启用制动曲线：容器单元摩擦约束（现有 `EngineBrakingTorque` 随转速比）保持；
   - 启用制动曲线：运行时按 RPM 插值曲线，调用 `AddTorque(Engine.Shaft, -sign(ω)*T_brake)` 注入（统一加法扭矩，避免覆盖其他注入）；两种模式互斥。
5. **超速保护**：默认不硬钳制（`bClampEngineMaxOmega=false`，保旧测试）；`EngineEnabled=false` 或 `ω >= maxOmega` 时断油；若 `EngineOverRevBrakeScale > 0` 且 `ω > maxOmega`，注入 `-sign(ω) * EngineOverRevBrakeScale * MaxTorque * clamp((|ω|-maxOmega)/maxOmega, 0, 1)`；启用 `bClampEngineMaxOmega` 时额外经求解器把 `|ω|` 钳制到 `maxOmega`；断油与超速制动不能产生驱动扭矩。
6. **自由转速速率限制**：仅当动力链断开（当前挡位=0 或离合接合量 < 断开阈值 0.05）且速率 > 0 时生效：
   - 预测无限制下一步：`Δω_drive = T_engine_total * dt / I_engine`（`T_engine_total` 包括单元扭矩与运行时注入的怠速/蠕行/制动扭矩，不含外部负载）；
   - 允许变化 `Δω_max = +RateUpRadPerSec*dt`（加速）或 `-RateDownRadPerSec*dt`（减速）；
   - 注入修正扭矩 `T_corr = I_engine * (Δω_allowed - Δω_drive) / dt`，经 `AddTorque(Engine.Shaft, T_corr)` 累加；若 `I_engine<=0` 跳过并告警一次。
   - **不设置怠速硬下限**：与基线一致，引擎在离合接合/挂挡时可被传动系拖到怠速以下；空挡或分离时仅由怠速扭矩维持（怠速扭矩在 `ω < idleOmega` 时按现有公式施加）。
7. **怠速蠕行**：当 `EngineEnabled && CurrentGear != 0 && 挡位无换挡过渡 && 离合接合量 ≥ 0.5 && Throttle < 0.02 && Brake < 0.02 && Handbrake < 0.02` 时，注入引擎轴蠕行扭矩：
   - `band = max(0.2 * idleOmega, ε)`；`fade = clamp((idleOmega - ω)/band, 0, 1)`；`T_creep = IdleCreepTorqueRatio * MaxTorque * fade * (1 - clamp(Throttle,0,1))`；
   - 若 `ω ≥ idleOmega` 时 `T_creep = 0`；与自动/手动无关；制动/手刹/油门任一超过阈值立即归零；`IdleCreepTorqueRatio=0` 时完全关闭。
   - 蠕行扭矩通过引擎轴进入，经离合/齿比/差速自然放大到轮端。
8. **与扭矩写入合成**：所有运行时注入（制动曲线、蠕行、超速制动、速率修正、效率补偿）统一经新增 `AddTorque(Shaft, T)` 累加，不覆盖容器单元扭矩/其他注入；写入顺序见 01 §8。
9. **输出**：`GetEngineRPM()` 保持现有有符号公式 `EngineOmega*60/(2π)`（兼容 T35）；新增遥测 `EngineRPM = |ω|*60/(2π)`、`EngineNetTorqueNm = T_drive + T_idle + T_creep - T_brake - T_overrev`（含运行时注入部分，按符号规则合成）；`bOverRev`、`bIdleCreepActive` 写入遥测。

### 1.3 电动机配置与行为

| 配置项 | 默认 | 说明 |
|---|---:|---|
| `bUseMotor` | false | true 时原动机槽使用电机（不使用内燃机） |
| `MotorMaxTorque` | 200 | N·m, ≥0 |
| `MotorMaxRPM` | 6000 | RPM, ≥0 → `maxOmega = RPM*2π/60` |
| `MotorInertia` | 0.2 | kg·m², >0 |

- 容器新增 `FMotor` 单元：端口 0 `throttle`（Signal 输入），端口 1 `shaft`（Rotational 输出）；`PortTorque = clamp(throttle,0,1) * MaxTorque * Shape(r)`；`RotationalInertia = Inertia`。
- `Shape(r)` 定义为连续函数：`r = clamp(|ω| / maxOmega, 0, 1)`；`Shape(r) = (r >= 1 || maxOmega <= 0) ? 0 : max(0, (1 - 0.5 * (1 - 2r)^2) * clamp((1 - r) / 0.1, 0, 1))`。即 0 速 0.5 倍、中段峰值 1 倍、最后 10% 转速线性收油至 0（无跳变）；`maxOmega<=0` 时零扭矩不除零。
- 反向由变速箱负齿比实现；电机自身不反转。
- 硬钳制由 `bClampEngineMaxOmega` 统一控制（默认关闭）；`EngineEnabled` 控制通道同时控制电机使能；怠速/蠕行/制动曲线仅对内燃机生效（可选后续扩展动能回收，本轮不做）。
- 输出：`MotorRPM = |ω|*60/(2π)`、`MotorNetTorqueNm`（或与引擎共用 `PrimeMoverRPM/PrimeMoverTorqueNm` 语义，字段名在 03 统一）。

## 2. 离合器

| 配置项 | 默认 | 说明 |
|---|---:|---|
| `bUseClutch` | false | true 时在动力链插入 `FClutch` 节点 |
| `ClutchMaxTorque` | 500 | N·m, ≥0；离合摩擦约束扭矩上限 |
| `ClutchStrength` | 1.0 | ≥0 的强度系数（基线 `ClutchStrength` 语义） |
| 输入 `Clutch` | 0.0 | 踏板 [0,1]；0=完全接合（默认），1=完全分离（与基线一致） |

- 接合量：`Engagement = clamp((1 - Clutch) * ClutchStrength, 0, 1)`；GT 输入清洗时非有限 `Clutch` 按中性值 0（与所有控制通道一致，等价“松踏板=接合”）；`ClutchStrength` 校验 ≥0。`bUseClutch=false` 时忽略该输入。
- 容器 `FClutch`：内部耦合断开 + 摩擦约束 `(Input, Output, Engagement * ClutchMaxTorque)`；`Engagement=0` 时约束不产生。
- 行为：
  - 分离时引擎侧与变速箱侧解耦：引擎自由升/降速（受 1.2 节速率限制）；变速箱输入轴独立随下游转动（若下游有惯性/挡位）或静止。
  - 接合且有空挡/换挡过渡：动力链输入侧自由；引擎与变速箱输入轴通过摩擦约束趋于同步（接合量决定最大滑摩扭矩）。
  - 接合且挂挡：正常传递扭矩；大油门/低挡可发生滑摩（由约束扭矩上限与惯性自然涌现，不额外判据）。
  - `bUseClutch=false`：保持现有直连（发动机轴通过 PTO 轴刚性接变速箱）。
- 输出：`ClutchEngagement`、`ClutchSlipRadPerSec = ω_engine - ω_gearbox_input`；进入遥测。
- 边界：最大扭矩 0 视为永久分离；`ClutchStrength=0` 同上；非有限配置拒绝；运行时非有限输入已在 GT 清洗为 0（接合），若 PT 再遇非有限按 0 处理。

## 3. 变速箱与换挡

### 3.1 配置

| 配置项 | 来源/默认 | 说明 |
|---|---|---|
| 前进挡齿比 | `GearRatios`（旧）/ 默认 `{0.15,0.25,0.4,0.6}` | 全部 >0 有限值；保持旧默认与旧语义 |
| 倒挡齿比 | 新增 `ReverseGearRatios`，默认空 | 空表示无倒挡；全部 >0 |
| 主减速比 | 新增 `FinalDriveRatio`，默认 1.0 | >0；并入齿比 |
| 变速箱惯量 | `GearboxInertia` | ≥0 |
| 类型 | 新增 `ECirrovaTransmissionType {Manual, Automatic}`，默认 `Manual` | 兼容旧直接挡位行为 |
| 自动换挡比例 | 新增 `ShiftUpRPMRatio=0.9`、`ShiftDownRPMRatio=0.55` | (0,1] / [0,1] |
| 换挡时间 | 新增 `GearChangeTime=0`（旧行为无延迟） | ≥0 s；从当前挡到目标挡经空挡过渡的时间 |
| 滞后时间 | 新增 `GearHysteresisTime=0` | ≥0 s；自动换挡后禁止再次换挡的时间 |
| 传动效率 | 新增 `TransmissionEfficiency=1.0` | (0,1]；1 无损失；0 或越界校验失败（见 3.5） |
| 自动方向响应 | 新增 `bAutoReverse=true` | 自动挡响应 `Reverse` 输入切换前进/倒挡方向（基线行为；有有效倒挡与主减速比时生效）；手动挡固定禁用本项 |
| 制动自动倒挡（可选新增） | 新增 `bAutoReverseFromBrake=false` | 关闭保基线行为；开启时停车制动请求倒挡（需 `bAutoReverse` 且存在倒挡） |
| 自动起步油门阈值 | 新增 `AutoStartThrottleThreshold=0.05` | [0,1] |
| 制动自动倒挡速度阈值 | 新增 `AutoReverseSpeedThreshold=1.0` | m/s，≥0；仅 `bAutoReverseFromBrake` 使用 |

校验：齿比/主减速比必须有限且 >0；倒挡允许空；效率必须 `0<eff≤1`；换挡/滞后/阈值 ≥0 有限；`ShiftDownRPMRatio < ShiftUpRPMRatio`（否则钳制并告警或校验失败；建议校验失败并给可读错误）。

### 3.2 挡位编号与容器映射

- 挡位编号：`0` 空挡；`1..F` 前进挡（`GearRatios[g-1]`）；`-1..-R` 倒挡（`ReverseGearRatios[|g|-1]`）；越界值钳制到对应方向极限；无倒挡时负请求钳制为 0。
- 有效齿比：
  - `g > 0`：`ForwardRatios[g-1] * FinalDriveRatio`；
  - `g < 0`：`-ReverseRatios[|g|-1] * FinalDriveRatio`；
  - `g == 0`：0（容器 `FGearbox` 断开耦合）。
- 容器 `FGearbox` 的 `gear` 信号承载**运行时当前实际啮合挡位**（不是 GT 原始请求）；换挡过渡期运行时写 0，使 1D 域断开驱动力。
- 容器 `FGearbox::RotationalCoupling` 支持负齿比与主减速比是否已在构建时合并（由构建器决定：建议把所有齿比预先乘主减速比后传入，容器只做有符号查表；但为独立单元测试，也可在 `FGearbox` 保存 `FinalDriveRatio` 并计算）。
- 齿比非法/零值节点保持断开并日志一次。

### 3.3 变速箱运行时状态机（PT）

状态字段：`CurrentGear`（实际啮合，过渡期 0）、`TargetGear`、`ShiftTimer`（剩余换挡时间）、`ShiftFromGear`、`HysteresisTimer`、`LastEngagedGear`、`bHasGearShiftBaseline`、`bNeutralRequested`、`bAutoShiftArmed`、`Initialized`（均进入网络状态，见 04 §3.3）。

初始状态（`Initialized=false` 的首个有效步按 `Input.Gear` 初始化）：
- Manual：`TargetGear = clamp(Input.Gear, -R, F)`；`CurrentGear = TargetGear`（若 `GearChangeTime<=0`）否则 `0` 并 `ShiftTimer = GearChangeTime`。组件默认 `GearInput=1`，旧测试首帧即 1 挡等价旧直接映射；若 GT 首帧前设置 0 则空挡开始。
- Automatic：`CurrentGear = TargetGear = 0`（空挡）；等待油门/倒挡方向请求（Singularis 语义；自动模式为显式启用）。

每步逻辑（`dt > 0` 时；状态转移全表由 CORE 纯函数测试覆盖）：
1. **空挡请求**：若 `Input.bNeutralReset` 或（自动挡且 `Input.Gear == 0` 且该帧为绝对空挡请求）→ `TargetGear=0`、`bNeutralRequested=true`、取消换挡计时、`CurrentGear=0`、`ShiftTimer=0`；`bNeutralRequested` 在请求撤销且（油门 ≤ 阈值且无 Reverse 方向请求）时清除；`bAutoShiftArmed` 同步清 false。
2. **手动方向**：
   - `TargetGear = Clamp(Input.Gear, -R, F)`（绝对目标）；
   - 若 GT 使用 ChangeUp/ChangeDown 脉冲，则由 GT 换算为新的绝对目标（或由运行时按当前目标 ±1 步进，两种方式择一固定：运行时接受脉冲，按 `TargetGear±1` 步进并钳制，一次只处理一挡，脉冲消费后清零）；
   - 若 `TargetGear != CurrentGear && ShiftTimer <= 0`：
     - `GearChangeTime <= 0` → `CurrentGear = TargetGear`；
     - 否则 `ShiftFromGear = CurrentGear`、`CurrentGear = 0`、`ShiftTimer = GearChangeTime`；
   - `ShiftTimer` 递减至 0 时 `CurrentGear = TargetGear`；若为非空挡更新 `LastEngagedGear` 并置 `bHasGearShiftBaseline`（见事件规则）。
3. **自动模式**（非空挡请求状态 `!bNeutralRequested`）：
   - **方向请求**：`bWantReverse = bReverseRequest || (bAutoReverseFromBrake && Brake > 0.5 && Throttle < AutoStartThrottleThreshold && 车速 < AutoReverseSpeedThreshold)`；`bAutoReverseFromBrake` 需同时满足 `bAutoReverse` 且倒挡存在才生效。
   - **空挡起步**：若 `CurrentGear == 0 && ShiftTimer <= 0 && TargetGear == 0`：
     - 当 `Throttle > AutoStartThrottleThreshold` 或 `bWantReverse`：
       - 目标方向 = `bWantReverse && R > 0 && bAutoReverse` ? 倒挡 : 前进（F>0 时）；
       - `TargetGear = 倒挡 ? -1 : +1`；`bAutoShiftArmed = true`；启动换挡过渡（若 `GearChangeTime>0` 置 Timer，否则立即生效）。
     - 若倒挡/前进不可用则保持空挡。
   - **方向切换**：当 `bAutoReverse && CurrentGear != 0 && ShiftTimer <= 0 && HysteresisTimer <= 0`：
     - 当前为正挡且 `bWantReverse` → `TargetGear = -1`；
     - 当前为负挡且 `!bWantReverse` → `TargetGear = +1`；
     - 切换走正常换挡计时；过渡期 `CurrentGear=0`。
   - **动态换挡点**：按 3.4 计算（输入原动机 MaxRPM/IdleRPM 与齿比）；计算无效时保留上一组有效值；初次无旧值时用安全边界（up=MaxRPM, down=IdleRPM，MaxRPM<=0 则不自动换挡）。
   - **自动换挡判定**：仅当 `CurrentGear != 0 && ShiftTimer <= 0 && HysteresisTimer <= 0 && bAutoShiftArmed`：
     - `RPM = |ω_engine| * 60 / (2π)`；`r = clamp(RPM, 0, maxRPM)`；
     - 升挡（绝对值减小）：正挡 `min(CurrentGear+1, F)`；倒挡 `min(CurrentGear+1, -1)`；
     - 降挡（绝对值增大）：正挡 `max(CurrentGear-1, 1)`；倒挡 `max(CurrentGear-1, -R)`；
     - 若 `r >= ChangeUpRPM` 且处于可升挡范围：`TargetGear = 升挡结果`；
     - 否则若 `r <= ChangeDownRPM` 且 `|CurrentGear| > 1`：`TargetGear = 降挡结果`；
     - 执行换挡：若 `GearChangeTime <= 0` 立即切换，否则 `ShiftTimer = GearChangeTime` 且 `CurrentGear = 0`；换挡开始时 `HysteresisTimer = GearHysteresisTime`（基线的滞后在升挡后设置；本计划统一在每次自动换挡执行后设置，并记录为对齐决策）。
   - **滞后计时**：`HysteresisTimer` 每步递减至 0；期间禁止自动换挡（方向切换同样受其限）。
   - **过渡结束**：`ShiftTimer` 减至 0 时 `CurrentGear = TargetGear`；若切到非空挡，更新 `LastEngagedGear`。
4. **始终执行的输出**：把 `CurrentGear` 写入容器 `Gear` 信号（空挡/过渡=0）；`bShifting = (ShiftTimer > 0)`；`GearRatio = GetGearRatio(CurrentGear)`；输出 `CurrentGear`、`TargetGear`、`bShifting`、`GearRatio`、`EffectiveGear` 遥测。
5. **换挡事件规则（统一，无歧义）**：
   - 仅当 `CurrentGear != 0` 且 `CurrentGear != LastEngagedGear` 时产生 `GearShifted(Old=LastEngagedGear, New=CurrentGear)`，随后 `LastEngagedGear = CurrentGear`；
   - `CurrentGear = 0`（换挡过渡/空挡）不广播；空挡过渡不产生事件；
   - **首次非空挡输出仅建立基准（`bHasGearShiftBaseline=false→true`，记录 `LastEngagedGear`），不广播**；之后的变化才广播；
   - 重建迁移保留 `LastEngagedGear` 与 `bHasGearShiftBaseline`，新加入的轮/壳不产生虚假换挡事件。

### 3.4 自动换挡点计算（纯函数，置于 `CirrovaEngine`）

输入：`ShiftUpRPMRatio`、`ShiftDownRPMRatio`、`ForwardRatios[]`、`ReverseRatios[]`、`MaxRPM`、`IdleRPM`。
规则（与基线计算器等价的能力，实现独立书写）：
1. 非有限 Max/Idle 或 Max≤0 → 计算失败（`bValid=false`）。
2. `max = max(MaxRPM, 0)`；`idle = clamp(IdleRPM, 0, max)`；`band = max - idle`。
3. `band <= 100` → `up = max`，`down = idle`，`valid = max > ε`。
4. `upRatio = clamp(ShiftUpRPMRatio, 0.1, 1.0)`；`up = lerp(idle, max, upRatio)`。
5. 最大齿比步长：分别对前进与倒挡的齿比序列计算 `maxStep(dir)`（仅当齿比幅值严格递减（升挡方向）时统计相邻比值 `prev/cur`，否则 1）；`maxStep = max(maxStep(forward), maxStep(reverse))`（换挡点两方向共用，取较大步长保证降挡后不越升挡点）；若 `maxStep > 1`：`ratioBound = 0.9 / maxStep`，否则 1。
6. `downRatio = clamp(min(ShiftDownRPMRatio, ratioBound), 0, 1)`；`minHysteresis = max(band * 0.05, 1)`；`down = clamp(up * downRatio, idle, max(up - minHysteresis, idle))`。
7. 返回 `up/down/valid`。
（数值单位 RPM；结果与基线 `FSingularisMorphTransmissionShiftCalculator` 等价；相关边界含空数组/乱序/零齿比均安全。）

### 3.5 传动效率模型（定案：运行时期望扭矩补偿）

基线模块化路径的 `TransmissionEfficiency` 未生效（死参数），经典路径在传递扭矩上乘效率；Cirrova 采用在**原动机轴注入效率补偿**的近似模型，保持 1D 运动学齿比约束不变：

1. **语义**：`TransmissionEfficiency ∈ (0,1]`（默认 1.0，1 表示无损失；0 或越界由配置校验拒绝）。当变速箱处于挂挡啮合状态（`CurrentGear != 0` 且 `ShiftTimer <= 0` 且若启用离合器则 `Engagement >= 0.5`）时生效；空挡/换挡过渡/离合器分离/原动机禁用时不施加。
2. **计算**：令 `T_prime` 为该步原动机的总净输出扭矩（由纯函数 `CirrovaEngineDrivetrain` 计算：单元驱动/制动扭矩 + 运行时注入的怠速/蠕行/超速/制动曲线修正，不含效率自身）；效率补偿扭矩 `T_eff_loss = -(1 - Efficiency) * T_prime`，经 `AddTorque(PrimeMover.Shaft, T_eff_loss)` 累加。
   - 效果：进入齿轮箱的净扭矩为 `T_prime * Efficiency`；正驱动时减少输出、负制动/反拖时减少制动强度，始终向零缩放、不改变符号；不会产生额外能量。
   - 等价于在齿比后缩放传递扭矩（能量向上游少发/少收），但输入侧负载也相应减小；**这是明确记录的近似**（非严格“输入多耗、输出少得”的发热模型），用于能力基线的可配置效率行为；不改变运动学齿比与 `EffectiveInertia` 理想查询。
3. **数值/边界**：`T_prime` 非有限 → 跳过补偿并记录；`Efficiency` 非法 → 配置拒绝；空挡/过渡/离合器分离跳过；`Efficiency==1` 时补偿为 0（与旧行为逐值一致）；补偿扭矩与其它注入一样经 `AddTorque` 合成，不覆盖。
4. **测试**：T49 比较 eff=1 与 eff=0.8 同输入加速/滑行；CORE 校验 `T_eff_loss` 公式与边界（0/负/非有限效率、空挡不施加、ev=1 无补偿）。

### 3.6 边界与异常

| 场景 | 处理 |
|---|---|
| 齿比数组为空 | 校验失败（旧属性 `GearRatios` 空即已拒绝）；倒挡空允许仅前进 |
| 齿比幅值/主减速比非法 | 配置校验拒绝（必须有限且 >0）；容器内部有符号齿比由运行时映射，非法 `Gear` 信号退化为 0（空挡） |
| 目标挡位越界 | 钳制到 `[-R, F]` |
| 快速连续请求 | 仅一次一个目标；手动脉冲逐挡；自动换挡中忽略新自动请求（保留目标） |
| 倒挡请求同时前进挡 | `Reverse` 请求优先决定自动方向；方向切换经空挡过渡；手动以最近一次目标挡为准 |
| 发动机 RPM 区间非法（Max=0） | 自动换挡点计算失败，保留旧阈值；初次退回安全边界；无有效原动机时不自动换挡 |
| 换挡计时<=0 | 立即切换（兼容旧手动） |
| 输入非有限 | GT 清洗为 0/中性；PT 再校验 |
| 网络重演 | 所有变速箱字段在网络状态中，按状态回填/插值；不依赖 GT 缓存 |

## 4. 差速器、轮轴与驱动布局

### 4.1 配置扩展

- 每轮 `AxleIndex`（-1 自动）：自动模式下按旧规则 `MountLocation.X >= 0` 归前轴，`< 0` 归后轴；两轴以上需要显式索引（0..N-1）并通过 `Axles` 配置。
- `FCirrovaAxleConfig`（数组；新增扩展，基线无多轴/自定义轴组）：
  - `StableId`（默认索引）
  - `WheelIndices`（可选显式列表；为空由各轮 `AxleIndex` 收集）
  - `bDriven`（是否接驱动力）
  - `bUseDifferential`（true 用开式差速 + 限滑；false 用刚性 `FAxle`）
  - `DifferentialMaxTorque`（LSD 摩擦限滑扭矩，N·m；0 纯开式；默认继承旧对应轴值）
  - `AxleInertia`（kg·m²；默认继承旧 `AxleInertia`）
  - `TorqueWeight`（中央分配权重；默认 1）
- 旧安装字段兼容：
  - `Axles` 为空 → 由 `DriveLayout` + `Front/RearDifferentialMaxTorque` + `AxleInertia` 生成旧前后轴配置，行为与当前一致（含前后轮以 X 符号分组）；保留零惯量 PTO 轴与 Pto1/Pto2/Pto3 锚点。
  - `Axles` 非空 → 以新配置为准，`DriveLayout` 不参与；重复 `AxleIndex`/未覆盖的轮按校验规则处理（轮 `AxleIndex` 非法或未分配 → 该轮自由轮并告警一次）。
- 中央驱动：所有 `bDriven` 轴参与。N=1 直接连；N>1 生成 `FDifferential`（若任一驱动轴需要中央限滑/或 `bUseDifferential`）或 `FAxle` 刚锁：沿用旧属性 `CenterDifferentialMaxTorque`/`CenterAxleInertia`（新字段可选扩展 `bCenterUseDifferential` 默认跟随 `bUseDifferential`）。
- 开式差速约束权重：`omega_in - Σ w_i * omega_i = 0`，`Σ w_i = 1`；`w_i` 由 `TorqueWeight` 归一化（负/非有限权重钳 0，全 0 回退均分）；单一驱动轴无差速器直接刚性连接。
- 差速输出数 0 → 不创建驱动节点；轴无轮且被驱动 → 校验/告警并忽略该驱动轴。
- 非驱动轮：不连接差速器，仅由轮轴（转向节）制动与轴承摩擦构成独立 1D 岛；与旧行为一致。

### 4.2 差速/限滑语义

- 开式差速：保持速度约束 `in - mean(weighted outputs) = 0`；输出扭矩按权重分配。
- 限滑：输出对之间（以第一个输出为基准）摩擦约束 `MaxTorque`（旧代码对每个输出 vs 输出 0 添加摩擦约束；保留），当轮速差超过可锁止扭矩时自然产生差速滑转。
- 每轮制动/驱动力矩由 1D 求解统一求解；轮端惯量与有效惯量查询保持。

### 4.3 驱动布局验证矩阵

| 配置 | 生成结构 | 期望 |
|---|---|---|
| 旧 FWD/RWD/AWD 四轮 | 与当前代码等价的节点/边（仅节点顺序可能改变） | 现有 T7/T17 等回归一致 |
| 2 轮（两轮同轴/前后各一） | 每轴 1 轮 → 该轴无需差速或差速 1 输出退化为直接连接 | 摩托车/两轮车可驱动 |
| 6 轮 3 轴，全驱 | 3 轴，每轴 2 轮差速，中央差速 3 输出 | 任意轮数/轴数 |
| 部分轴驱动 | 仅 `bDriven` 轴接入中央驱动；其余轴自由 | 可配置 |
| 无驱动轴 | 无动力链，仅车轮/制动 | 拖车模式可模拟 |

## 5. 车轮、轮胎、转向与制动

### 5.1 轮位/轮胎配置拆分

保留 `FCirrovaWheelConfig` 原有的全部顶层字段与默认值（`MountLocation`、`Radius`、`WheelWidth`、`bSteerable`、悬挂全部字段），它们继续作为权威旧输入。新增字段通过 `FCirrovaWheelConfig` 的两个嵌套结构提供（**不重复已有顶层字段**，避免新旧双份语义）：

```text
FCirrovaWheelConfig（旧字段保持，新增）
  int32 StableId = -1;                  // -1 = 自动（使用 WheelConfigs 索引）
  int32 AxleIndex = -1;                 // -1 = 自动（按 MountLocation.X 符号）
  FCirrovaWheelTireConfig Tire;         // 新增字段，默认全部保持旧行为
  FCirrovaWheelSlotConfig Slot;         // 新增字段，默认全部继承旧行为
```

`FCirrovaWheelTireConfig`（轮胎本体新增字段；几何 `Radius/WheelWidth` 仍在顶层旧字段）：

| 字段 | 默认 | 单位/范围 | 说明 |
|---|---:|---|---|
| `FrictionMultiplier` | 1.0 | ≥0 | 乘到全局 `TireFriction` / 侧向系数 |
| `LateralFrictionScale` | 1.0 | [0,2] | 乘到全局侧向系数（与全局 `TireLateralFrictionScale` 相乘） |
| `StaticFrictionScale` | 1.0 | (0,2] | 乘到全局静摩擦系数 |
| `LateralStiffnessOverride` | 0 | N/rad, ≥0 | 0=用全局 `TireLateralStiffness` |
| `LateralSlipGraph[]` | 空 | `AngleDeg` 严格递增、`ForceN` 有限 | 空=使用侧偏刚度线性模型；非空=分段线性直接侧向力曲线（详见 5.3） |
| `LateralSlipGraphMultiplier` | 1.0 | ≥0 | 曲线输出倍率 |
| `SlipAngleLimitDeg` | 0 | ≥0 | 0=不额外限制；>0 限制线性/曲线使用的侧滑角幅值 |
| `SlipModifier` | 1.0 | [0,1] | 摩擦椭圆饱和时的有效附着缩减系数；1=不缩减（旧行为） |
| `MaxRotationVelocityRadPerSec` | 0 | ≥0 | 0=不额外限制；与动力链折算上限取非零较小值作为硬上限，双 0 不限（见 5.7） |
| `WheelInertiaOverride` | 0 | kg·m², ≥0 | 0=用全局 `WheelInertia` |

`FCirrovaWheelSlotConfig`（轮位属性，可被多个轮复用；新增字段均带“继承”默认）：

| 字段 | 默认 | 说明 |
|---|---|---|
| `AxisType` | X | 滚动轴：X=轮前向沿底盘 X；Y=沿底盘 Y（轴向交换） |
| `bReverseDirection` | false | 反转滚动/纵向力方向 |
| `ForceOffsetCm` | 0 | 轮局部坐标系（前进/侧向/上）偏移，轮胎合力作用点 |
| `MaxBrakeTorque` | -1（继承全局×前后比例） | N·m |
| `bHandbrakeEnabled` | 继承旧规则（仅后轴） | 使用三态 `ECirrovaInheritBool {Inherit, False, True}` |
| `HandbrakeTorque` | -1（继承全局 `MaxHandbrakeTorque`） | N·m |
| `bAutoHandbrakeEnabled` | Inherit（全局默认关） | 自动驻车（见 5.5） |
| `AutoHandbrakeTorque` | -1（继承手刹扭矩/全局） | N·m |
| `bABSEnabled` | Inherit | ABS 逐轮开关 |
| `bTCSEnabled` | Inherit | TCS 逐轮开关 |
| `SteeringType` | Inherit | SingleAngle/AngleRatio/Ackermann |
| `SteeringMaxAngleDeg` | 0=global | 覆盖（0 时用顶层 `/全局 MaxSteeringAngle`） |
| `SteeringRiseRateDegPerS` / `SteeringFallRateDegPerS` | 0=legacy | 0 时使用旧 `SteeringRateLimit`（升/降同值）；若均为 0 且旧值也为 0 → 瞬时 |
| `SteeringAngleRatio` | Inherit(0.7) | AngleRatio 用 |
| `SelfAligningTorqueGainDegPerNs` | Inherit(0) | 回正力矩增益 |
| `SteeringWheelBaseCm` / `SteeringTrackWidthCm` | 0=自动 | Ackermann 几何参数；0 由车轮布局计算 |

> 省略了部分重复继承项；实现时定义完整结构并在文档注释写明单位与默认。所有“Inherit”均映射到旧全局属性，保证旧配置行为不变。

### 5.2 接触坐标系、轴向与反转

- 悬挂轴世界方向 `S` 来自底盘变换后的本地轴（与旧一致）；轮心与探测同旧（射线/球/圆柱）。
- 转向轴 `Z_steer` 来自空间链（旧 `SteeringAxis`）；转向角施加到轮前向：
  - 若 `AxisType == X`：基础轮前向 = 底盘前向 `X`；若 `Y`：基础轮前向 = 底盘右向 `Y`（轴向交换；滚动轴随之）。
  - 经转向旋转（绕 `Z_steer` 施加当前转向角）后投影到接触平面得到 `LongitudinalAxis`；`LateralAxis = normalize(Cross(ContactNormal, LongitudinalAxis))`；若 `bReverseDirection` 则 `LongitudinalAxis = -LongitudinalAxis`、`LateralAxis = -LateralAxis`（或翻转力的符号；统一约定：反转仅翻转纵向轴方向与滚动角符号，侧向轴方向由右旋关系决定）。
- 轮胎侧向滑移角与力符号按接触坐标系重新推导，确保与旧行为在默认配置（X 轴、不反转）下完全一致。
- 车轮滚动角增量：默认 `ω * dt`；`bReverseDirection` 时输出动画符号取反。

### 5.3 轮胎模型（约束路线与回退路线）

沿用 `CirrovaEngine::FTireModel` 现有字段与算法（`ImpulseForces` 用于回退与需求预测；`ConstraintForces` 用于约束输入），新增：

每轮构造的 `FTireModel`：
- `FrictionCoefficient = 全局 TireFriction * sqrt(max(GroundFriction,0)) * Tire.FrictionMultiplier`
- `LateralFrictionCoefficient = 全局 TireFriction * clamp(全局 TireLateralFrictionScale,0,2) * sqrt(max(GroundFriction,0)) * Tire.FrictionMultiplier * Tire.LateralFrictionScale`
- `StaticFrictionScale = 全局 TireStaticFrictionScale * sqrt(GroundStatic / max(GroundFriction,eps)) * Tire.StaticFrictionScale`（与现有 104-117 行公式一致，并乘逐轮 `Tire.StaticFrictionScale`）
- `LateralStiffness = Tire.LateralStiffnessOverride > 0 ? Tire.LateralStiffnessOverride : 全局 TireLateralStiffness`
- `LoadSensitivity/ReferenceLoad/RollingResistance/Relaxation` 沿用全局字段（逐轮扩展留待后续）。
- 载荷敏感/参考载荷/滚阻/松弛；沿用现有几何平均地面材料合并。

新增 `LateralSlipGraph`（纯数据结构，置于 `CirrovaEngineTire.h`，**唯一采用直接力曲线**）：
- 点结构：`FCirrovaSlipPoint { float AngleDeg; float ForceN; }`；数组按 `AngleDeg` **严格升序**（重复/乱序/非有限配置校验拒绝）；单点常值；范围外钳制端点；空数组回退线性刚度模型。
- 语义：在给定侧偏角 `AngleDeg` 采样得到带符号侧向力 `F_curve`（约定：正侧偏角产生负向恢复力，与现有 `-LateralStiffness * slipAngle` 符号一致），再乘 `Tire.LateralSlipGraphMultiplier`（默认 1）得到 `F_lat_raw`。
- 若 `SlipAngleLimitDeg > 0`，线性/曲线模式的采样角度均先钳制到 `±SlipAngleLimitDeg`（对曲线等价于端点/限幅处取值）；该行为标注为对基线“SlipAngleLimit 声明未使用”缺陷的有意修正。
- 无曲线时：`F_lat_raw = clamp(-LateralStiffness * slipAngle, -Limit, +Limit)`；若 `SlipAngleLimitDeg > 0`，先对 slipAngle 钳制到 `±rad(SlipAngleLimit)` 再计算（等价于线性刚度下侧向力上限 `LateralStiffness * angleLimit`；基线该上限声明未使用，此处按意图实现并在文档说明为修正）。
- 低速侧向阻尼项（现有 `- LateralStiffness/LowSpeedRef * LateralSpeed * LowSpeedWeight`）保留；对曲线模式同样叠加，但钳制总量在侧向摩擦上限内（经椭圆/限幅）。
- 横向目标力符号：现有 `-LateralStiffness * SlipAngle`，其中 `SlipAngle = atan2(LateralSpeed, max(|LongSpeed|, ref))`；保持符号，仅替换刚度项为曲线采样（曲线负值对应与侧滑角反向的恢复力：定义曲线角度→力方向为正侧滑产生负侧向力；曲线数据按该约定；测试覆盖）。
- 摩擦椭圆与打滑衰减：
  - 由 `{μ_long*F_N, μ_lat*F_N}` 形成椭圆两半轴；
  - 约束模式预测纵向需求：`F_x_demand = clamp(EffectiveInertia * (RelaxedSurfaceSpeed - GroundSpeed) / (R * R * dt), ±μ_long*F_N)`（与 `ImpulseForces` 的 `Impulse = Inertia * (ωR - GroundSpeed) / R²` 等价，`RelaxedSurfaceSpeed` 为 m/s 线速度）；与 `F_lat_target` 归一化距离 `u = sqrt((Fx_demand/μ_longFN)^2 + (F_lat_target/μ_latFN)^2)`；
  - 若 `u > 1` 且 `SlipModifier < 1`（含 0）：将写入约束的 `LongitudinalForceLimit`/`LateralForceLimit` 乘以 `SlipModifier`（`SlipModifier=0` 表示饱和时可用力为 0；`SlipModifier=1` 不衰减）；`u <= 1` 不变；回退路径沿用 `ImpulseForces` 裁剪后再乘 `SlipModifier`（现有代码已有裁剪，追加乘法）；`SlipModifier` 越界钳制到 [0,1]。
  - `StaticFrictionScale` / 低速静摩擦混合（`ComputeStictionWeight`）保持现状；约束输入中的静态/动态界与有效界按现有逻辑传递。
- 回退路径 `ImpulseForces` 同步使用曲线与 `SlipModifier`，保证两种路径行为接近；回退子步预算保持 2.5 ms×32 与越界标记。
- 打滑衰减对 ABS/TCS 的影响：限值缩减后 ABS/TCS 调制逻辑不变（仍按滑移率调制制动/油门）。

### 5.4 转向动力学

配置（全局默认 + 槽位覆盖；保留旧 `bEnableAckermannSteering`、`SteeringRateLimit`、`MaxSteeringAngle`）：

| 字段 | 位置 | 默认 | 说明 |
|---|---|---|---|
| `ECirrovaSteeringTypeOverride { UseLegacyBool, SingleAngle, AngleRatio, Ackermann } SteeringTypeOverride` | 组件全局 | UseLegacyBool | 全局几何：UseLegacyBool 时 true→Ackermann，false→SingleAngle |
| `SteeringAngleRatio` | 组件全局 | 0.7 | AngleRatio 用，clamp [0.01,1] |
| `SteeringRiseRateDegPerSec` / `SteeringFallRateDegPerSec` | 组件全局 | 0 / 0 | >0 启用逐轮状态模式；0 时旧兼容模式用 `SteeringRateLimit` |
| `SelfAligningTorqueGainDegPerNs` | 组件全局 | 0 | >0 启用回正力矩（deg/(N·s)），0 关闭 |
| `SpeedSteeringCurve` | 组件全局 | 空 | `TArray<FCirrovaSpeedSteeringPoint { SpeedKmh, Scale }>`；X 严格升序、Y 有限并钳制 [0,2]；空=1 |
| `Slot.SteeringType` | 槽位 | Inherit | SingleAngle/AngleRatio/Ackermann 或 Inherit 用全局 |
| `Slot.SteeringMaxAngleDeg` | 槽位 | 0 | 0 用全局 MaxSteeringAngle |
| `Slot.SteeringRiseRateDegPerSec` / `FallRateDegPerSec` | 槽位 | 0 | 0 继承全局 |
| `Slot.SteeringAngleRatio` / `SelfAligningTorqueGainDegPerNs` / `SteeringWheelBaseCm` / `SteeringTrackWidthCm` | 槽位 | Inherit/0 | 覆盖全局；几何参数 0 自动由车轮布局计算 |

**两种执行模式（由配置决定，互斥）**：
- **旧兼容模式**：当全局与槽位的 `SteeringRiseRateDegPerSec/FallRateDegPerSec` 均为 0 且 `SelfAligningTorqueGainDegPerNs` 均为 0 时，完全沿用现有实现：参考角以 `SteeringRateLimit` 限速，再逐轮计算 Ackermann/Single，保证 T19/T21 等旧测试数值一致。
- **逐轮状态模式**：任一新速率/回正配置 > 0 时启用（或显式配置 `bUsePerWheelSteeringState`，由接口内置；不新增名称冲突字段）。每轮保存 `CurrentAngleRad`/`TargetAngleRad` 状态。

每物理步（逐轮状态模式）：
1. **参考目标角**：`input = clamp(Input.Steering, -1, 1)`；
   - 车速来源固定为：若轮接地，`speedMps = |ContactLongitudinalSpeed|`（轮心相对地面前向速度，m/s）；否则用底盘质心速度在底盘前向的投影绝对值（m/s）；`speedKmh = speedMps * 3.6`。
   - `scale = 曲线空 ? 1 : sample(SpeedSteeringCurve, speedKmh)`（端点钳制，结果钳制 [0,2]）。
   - `reference = -input * DegToRad(MaxSteeringAngle) * scale`（UE 中左转为负角；与现有代码一致）。
2. **逐轮目标角**（使用该轮有效 `maxWheel` = 槽位覆盖或全局 MaxSteeringAngle；有效 `SteeringType` = 槽位覆盖或全局）：
   - 非可转向轮：`target = 0`，状态归零。
   - SingleAngle：`target = clamp(reference, -maxWheel, +maxWheel)`。
   - AngleRatio：内轮判据 `inner = (reference * MountLocation.Y) > 0`（左转 reference<0、左侧 Y<0 为内轮）；内轮 `target = clamp(reference / clamp(AngleRatio,0.01,1), ±maxWheel)`，外轮 `target = clamp(reference, ±maxWheel)`。
   - Ackermann（旧公式保留）：`Sign = Sign(reference)`；`AbsR = WheelBase / |tan(reference)|`；`Denom = AbsR - Sign * MountLocation.Y`（cm 单位一致）；`target = clamp(Sign * atan(Longitudinal / Denom), ±maxWheel)`，其中 `WheelBase = FrontX - RearX`（全部可转向/所有轮 X 极值，或槽位覆盖 `SteeringWheelBaseCm/TrackWidthCm` 时用覆盖值）、`Longitudinal = MountLocation.X - RearX`；`WheelBase<=ε` 或 `Denom<=ε` 或非有限 → 回退 SingleAngle；该简化对多轴记录于文档。
3. **回正力矩**：若 `GainDegPerNs > 0`：`Δ = GainDegPerNs * |上一步侧向轮胎力 F_y(N)| * dt`（deg→rad）；`CurrentAngleRad -= sign(CurrentAngleRad) * min(|CurrentAngleRad|, Δ)`（不跨零）；在速率限幅前执行；非有限跳过。
4. **速率限幅**（与基线 Singularis 一致）：`isBuilding = |target| > |current|`；`rate = isBuilding ? rise : fall`（rise/fall 为 deg/s→rad/s；0 时使用旧 `SteeringRateLimit`；仍为 0 → 瞬时）；`current += clamp(target - current, -rate*dt, +rate*dt)`；再钳制 `±maxWheel`（机械限位）。
5. **状态延续**：`current` 初始 0（可配置 `SteeringInitialAngleDeg` 默认 0）；拓扑重建/轮替换按 StableId 保留旧 `current` 作为新初值（见 01 §9.2）。
6. **输出**：逐轮 `SteeringAngleRad = current`、`SteeringTargetRad = target`；写容器转向端口；接触坐标系使用 `current`；`CurrentAngleRad` 进入网络状态。
7. **旧兼容性**：旧字段 `bEnableAckermannSteering` 仍生效（默认 true → UseLegacyBool 映射 Ackermann）；旧 `SteeringRateLimit` 在旧模式完全按旧参考角限速顺序执行（`UpdateSteeringAngle` → `ComputeWheelSteeringAngle`）。

### 5.5 制动、ABS、TCS、手刹、自动驻车

- **逐轮制动容量**：
  - 脚刹容量 `= MaxBrakeTorque * (前后轴比例，旧规则按挂点 X 或新轮槽覆盖) * BrakeInput * ABSModulation[轮]`；
  - 手刹容量 `= ((逐轮启用/旧后轴规则) ? HandbrakeTorque(逐轮或全局) * HandbrakeInput : 0)`；手刹不受 ABS 调制（Cirrova 旧行为；基线将手刹并入 BrakeTorque 且受 ABS 限幅，文档标注差异）；
  - 自动手刹：若全局 `bEnableAutoHandbrake`（默认 false）且该轮 `Slot.bAutoHandbrakeEnabled` 非 False，则当 `|车速| < AutoHandbrakeVelocityThresholdMps`（组件全局字段，默认 0.1 m/s，≥0）且 `Throttle < 0.02 && Brake < 0.02 && Handbrake < 0.02` 时加入手刹容量（逐轮 `AutoHandbrakeTorque` 或手刹扭矩，取非负）；任一条件不满足立即撤销；无状态记忆；绝对车速修正基线有符号车速缺陷。
  - `BrakeTorqueCapacity = max(脚刹, 手刹, 自动手刹)`（保留现有取 max 语义）；`BrakeSignal = clamp(capacity / KnuckleCapacity, 0, 1)`（求解器约束所有权时写 0）。
  - 逐轮 `MaxBrakeTorque` 有效性校验非负有限；容量非有限→0。
- **ABS**：保留现有逐轮滑移率滞回/速率调制；启用判定改为逐轮有效开关（三态继承全局）；`ABSMinSpeed` 等沿用；输出 `ABSModulation`；锁止观测沿用约束容器 `IsWheelLocked`。
- **TCS**：保留现有全局油门调制（`TCSModulation`）；驱动轮判定来自新构建；逐轮 `Slot.bTCSEnabled` 决定该轮是否**参与打滑检测**（禁用该轮打滑不触发全局削减；全局 `bEnableTCS` 仍为总开关）；输出 `TCSModulation`（全局）与逐轮是否参与标志/滑移率。逐轮独立扭矩削减不在本轮范围（标注为后续）。
- **扭矩矢量**：保持现有侧向符号与油门/转向权重；适配任意驱动轮（`DrivenWheels[轮]`），并对每轮轮轴符号/侧向布局使用轮 `MountLocation.Y`（旧）；扭矩上限不超过轮侧可用摩擦（可选；当前无，保留）。
- **制动容量与约束**：求解器约束模式仍将制动容量作为轮端角冲量行；一维域制动信号在求解器接手时写 0；保持现有语义与测试。

### 5.6 接触探针与查询配置

- `ECirrovaWheelProbeMode { Ray, Sphere, Cylinder }` 保持全局（可扩展逐轮覆盖字段，默认继承）；现有 `Cylinder` 多射线包络保留。
- 新增组件配置：
  - `WheelTraceChannel`（已有）；
  - `DefaultSurfaceFriction = 1.0`（新字段默认保持旧值；命中无物理材质时使用动/静摩擦均取该值；可配置为 0.7 对齐基线）；
  - `bSuspensionTraceComplex = true`（默认与基线一致；说明：物理对象碰撞查询使用物理形状集合，复杂碰撞标志对 `FPhysicsObjectCollisionInterface` 路径无独立影响；保留字段用于兼容/未来扩展，文档注明不改变结果）；
  - `ActorsToIgnore`：`UPROPERTY TArray<TObjectPtr<AActor>>`（自动包含/永久忽略 Owner；GT 收集候选时排除忽略 Actor 及其子组件并过滤已销毁对象）；提供 `AddActorsToIgnore/RemoveActorsToIgnore`（不移除 Owner 自忽略）；
  - 障碍过滤：沿用 `WheelTraceChannel` 通道（GT `GeomOverlapMulti` 已按该通道过滤），并在收集时显式跳过 `GetCollisionResponseToChannel(WheelTraceChannel) == ECR_Ignore` 的分量、仅保留阻挡命中对象（`bBlockingHit`）；不新增独立响应容器字段（如需按通道细调，直接配置对象碰撞响应/通道即可，文档说明）。
- 候选收集包围盒按当前探针长度和车速扩张（现有扩张 50+speed*0.1 cm 保留；对时间膨胀/超高速可增大，参数化上限）；空结果安全。
- 动态地面速度保留；地面法线过滤（`MaxContactSlopeCos`）保留；自命中排除保留。
- 圆柱/球扫/射线未命中回退顺序保留（Sphere/Cylinder 失败回退射线）。

### 5.7 车轮角位置、最大转速与事件

- `WheelAngleRad`：每物理步结束后 `+= Omega * dt`（约束/回退一致）；非有限时保持旧值；输出到遥测与动画；网络状态包含该值。
- 最大转速：有效最大角速度 = min(非零的轮自身 `MaxRotationVelocityRadPerSec`，非零的动力链最高转速折算值)；两者均为 0 则不限（语义与基线取 max 不同，标注为修正以防轮速上限被绕过）。动力链折算：`maxWheelOmega = maxPrimeOmega * max(|ratio_g|)`（遍历全部可用前进/倒挡与主减速比，取最大绝对齿比；无可用挡位=0）。求解器按共享刚体的各端口正上限折算值取最小钳制。
- 事件（GT 消费原始输出时边沿检测，重演帧不产生）：
  - `WheelTouchChanged(WheelIndex, bInContact)`：接触布尔变化时广播；
  - `WheelSlipStarted/Stopped(WheelIndex)`：配置 `SlipStartAngleDeg=6`、`SlipStopAngleDeg=3`（校验 0≤stop≤start，否则配置错误）、`SlipStartRatio=0`、`SlipStopRatio=0`（0 表示该比例条件禁用；≥0）。
    - 开始：`bInContact && (|slipAngle| >= startAngle || (startRatio > 0 && |slipRatio| >= startRatio))`；
    - 停止：`!bInContact || (|slipAngle| < stopAngle && (stopRatio <= 0 || |slipRatio| < stopRatio))`；
    - 状态按轮保存（重建/回收表规则见 01 §9.2）；阈值字段位于组件全局配置（或槽位可覆盖，默认继承）。
  - `WheelLockedChanged(WheelIndex, bLocked)`：锁止观测（约束容器 `IsWheelLocked`）翻转事件，交付（非可选）。
- 逐轮触地变化同时汇总到旧 `OnVehicleGroundedEvent`（保持旧语义：任一接地状态变化才广播）。

### 5.8 地面反力

- 配置：`bApplyWheelForceToGroundBody=false`（新默认关，保旧测试；文档注明基线默认 true）、`GroundForceScale=1.0`（[0,10]，越界钳制）。
- 约束/回退路径均记录每轮本步对轮/车体的地面冲量（约束结果 `LongitudinalImpulse/LateralImpulse` 换算或回退力×dt）；PostSolve/后续 PT 步对动态地面粒子施加反向力/力矩（施加点在接触点/地面质心臂）；仅当命中粒子仍有效、动态、非自车根粒子（自车根粒子比较用当前根物理对象/粒子身份，不能用缓存的旧代理）；量级缩放并限幅（单轮力/力矩上限例如由 `GroundForceScale` 与刚体质量相关常数，防异常爆炸）；非有限忽略。记录 1 步延迟语义。
- 自车排除：命中粒子 == 根粒子时跳过（现有已排除自命中；仍防御）。

### 5.9 车轮视觉组件碰撞抑制

- 配置统一在 `FCirrovaVisualBinding`（03 §2.1）：`TargetKey` 指向轮/模块、`Component`（FComponentReference）、`bSuppressCollisionWhileSimulating`（轮目标默认 true、模块默认 false，显式可覆盖）、可选 `SuppressedCollisionMode`（默认 QueryOnly）、`SuppressedCollisionResponses`（默认全忽略）；无每轮独立 `VisualComponent` 字段。
- 流程与边界见 `01-Architecture-and-Core-Runtime.md` §9.4；经批准的基线缺陷修正：模拟期默认 QueryOnly + 全忽略，验证悬挂射线/交互射线不命中自身车轮；共享组件引用计数、外部恢复后周期重放、重建/移除/销毁恢复必须测试（T56/T66）。

## 6. 悬挂

### 6.1 参数与兼容

悬挂字段继续位于既有 `FCirrovaWheelConfig`（组件内，不新建 `FCirrovaSuspensionConfig`）：既有字段 `SuspensionStiffness`（N/m）、`SuspensionDamping`（N·s/m）、`CompressionDamping`、`ReboundDamping`、`SuspensionPreload`（N）、`BumpStopStiffness`、`BumpStopStart`（m）、`SuspensionCurve`（Compression m→StiffnessScale）、`SuspensionRestLength`、`SuspensionMinLength`、`SuspensionMaxLength`；新增：
- `SuspensionForceEffect`（默认 1.0，[0,10]）：仅缩放传给轮胎模型的法向载荷（`NormalLoad_effective = NormalLoad * SuspensionForceEffect`），不改变支撑力/悬挂求解；`FCirrovaWheelOutput.NormalLoad` 保持物理法向载荷值，轮胎模型输入使用有效载荷；为 0 时轮胎无抓地（边界测试）；基线默认值为 100，本计划默认 1.0 保持 Cirrova 旧行为（文档注明）。
- `SuspensionBottomOutTolerance`（组件级，默认 0.005 m = 0.5 cm，≥0）：触底判定容差；仅影响事件/标志，不改物理。

语义定义（与现有实现一致，写入代码注释/文档）：
- `Length` 为安装点到轮心沿悬挂轴的距离（m），范围 `[MinLength, MaxLength]`；`RestLength` 为自由长度（零压缩）；
- `Compression = max(RestLength - Length, 0)`；静止时弹簧压缩量由载荷/刚度决定；
- 静态平衡、悬挂轴退化（零向量）、`MinLength<=0` 等校验保持并补齐新字段；
- 基线 MaxRaise/MaxDrop 映射说明：`MaxRaise（压缩行程）= RestLength - MinLength`、`MaxDrop（伸张行程）= MaxLength - RestLength`（若配置源使用 MaxRaise/MaxDrop，可据此换算；不新增同名旧字段）。

### 6.2 力模型与约束路径

- 保持现有：
  - 原生 Chaos 悬挂约束：轮心静止位姿 = Mount - Axis*RestLength；**实际约束行程仅为压缩区间 `[-(RestLength-MinLength), 0]`**（`SetMaxLength(0)`、`SetMinLength(-(RestLength-MinLength))`；自由长度以上不产生伸展力——“悬挂只推不拉”；不要实现为 `[-(Rest-Min), Max-Rest]`，否则会改变旧行为）。基线约束系数（stiffness×0.25、damping×5、hardstop 1）仅作对照，Cirrova 保留现有按位置迭代数折算的系数（文档记录差异）。
  - 每物理步 `RefreshSuspensionConstraints`：按位置迭代数折算刚度/阻尼；压缩量由约束长度或射线长度得出；`ResolveSuspensionLoad` 通过 `NetPushOut` 换算力（现有公式保留）；预载外部叠加。
  - 回退路径：`SuspensionNormalForce(NodeStiffness × Curve, SelectDamping, Compression, CompressionVelocity)` + bump stop + preload；压缩速度钳制 ±2 m/s 并标记；原生路径使用 ±20 m/s 数值防护。
  - 防倾杆：双方接地才产生等量反向力；输出逐轮 `AntiRollForce`；重建后按轮 StableId 重映射 `AntiRollBars`。
- 判别与回退：
  - 地面代理不是受支持的单个刚体粒子（或物理对象为不支持类型）→ 该轮 `bGroundSupportsConstraint=false`，回退力路径，记录原因一次（保留现有告警）；
  - 底盘根为 Cluster Union：`CreateSuspension(PhysicsObject, ...)` 使用物理对象句柄（见 01 §7.1）；失败则逐轮回退；
  - 地面约束仅支持单个刚体粒子代理（`SetSuspensionTarget` 对单粒子地面有效；Cluster Union/静态复杂代理地面按现有判据回退力路径并告警一次）；
  - 约束创建失败/句柄无效或根粒子身份变化：该轮/全部轮回退或重建约束并在日志汇总；重建/根变化时重新尝试。
- `SuspensionForceEffect` 在 `ResolveWheelSupport`/轮胎输入处应用，防倾与悬挂力物理不变。

### 6.3 探测配置与时间膨胀

- 探针轴：底盘变换后的悬挂轴；`TraceLength = (MaxLength + Radius / max(|dot(Axis, ChassisUp)|, 0.25)) * 100`（cm），保留。
- 时间膨胀补偿（基线公式，仅前瞻补偿，不用于积分）：`simDt = GetDeltaTime_Internal()`（已膨胀）；若 `TimeDilation > 0 && < 1`，沿悬挂轴额外下探 `min(max(|dot(Axis, ChassisVelocity_cm_s)| * simDt / clamp(TimeDilation,0.01,1), 0), MaxTraceExpansionCm)`，`MaxTraceExpansionCm = min(2 * RadiusCm, MaxLengthCm)`；`TimeDilation>=1` 或非有限时补偿 0；此补偿同时用于射线/球/圆柱探针终点（以及回退射线）与候选包围盒扩张。
- 候选对象收集见 5.6（共享同一通道/响应/忽略列表；时间膨胀下包围盒扩张也考虑该补偿）。
- 触底事件：`bSuspensionBottomedOut = bInContact && Compression >= (RestLength - MinLength) - clamp(SuspensionBottomOutTolerance,0,RestLength-MinLength)`（`SuspensionBottomOutTolerance` 默认 0.005 m）；状态翻转的上升沿广播 `OnSuspensionBottomedOut(WheelIndex)`（仅事件/遥测，不影响力）。
- 视觉输出：输出 `SuspensionLength`、`Compression`、`SuspensionAxis`、`bInContact`、`bBottomedOut`，动画层使用。

## 7. 空气动力学、推进器与底盘

### 7.1 整车气动与阻尼（组件配置）

保留现有：`bEnableAerodynamics`、`AirDensity`（kg/m³，已存在）、`DragCoefficient`、`FrontalArea`（m²）、`DownforceCoefficient`、`AeroCenterOfPressure`（cm，底盘本地）；新增：
- `AeroXAxisMultiplier`、`AeroYAxisMultiplier`（默认 1.0，≥0）：按底盘本地 X/Y 方向缩放阻力分量（基线 ChassisModule 语义）；Z 不缩放。
- `AeroAngularDamping`（默认 0，≥0，N·m·s/rad）：气动角阻尼扭矩 `Torque_world = R * (-AngularVelocity_local * AeroAngularDamping)`（实现为本地角速度各分量乘阻尼后转世界施加；与物理体 EtherDrag 的 `LinearDamping/AngularDamping` 是两套不同机制，见 A4）。
- `AeroMinSpeed`（默认 1.0 m/s，≥0）：保留现有 `Speed > 1.0f` 阈值（兼容 T9；仅在未配置新值时使用）；内部零/非有限保护。
- 物理体阻尼覆盖（A4）：`bOverrideBodyDamping`（默认 false）、`BodyLinearDamping`、`BodyAngularDamping`（默认不覆盖物理资产）；`bKeepVehicleAwake` 输入/属性；`bNeverSleep` 可选。
- 公式（SI）：
  - `V_local = R^T * V_world`（m/s）；`speed = |V_local|`；若 `!finite(speed) || speed <= AeroMinSpeed` 跳过气动力；`q = 0.5 * rho * speed^2`（rho 非有限/<=0 → 跳过）。
  - `Drag_local = -normalize(V_local) * q * Cd * Area`；`Drag_local.X *= AeroXAxisMultiplier; Drag_local.Y *= AeroYAxisMultiplier`；`Force_world = R * Drag_local`，作用点 = 质心。
  - 下压力 `Force_down = -Up_world * q * DownforceCoefficient * Area`，作用于 `ChassisToWorld.TransformPosition(AeroCenterOfPressure)`。
  - 阻力/下压力/角阻尼全部有限性校验、零跳过。
  - （基线无 `AeroMinSpeed` 阈值；`AeroMinSpeed=1.0` 为保持旧测试/行为，可在组件配置）。
- 全部力有限性校验与零跳过。

### 7.2 模块上下文扩展（`FCirrovaModuleContext`）

新增字段（PT 可用，无 UObject 访问）：

| 字段 | 说明 |
|---|---|
| `TriggerLevel` | 模块触发/控制输入模拟值 [0,1]（取代仅 bool；`bTriggered = TriggerLevel > 0.5` 保留兼容） |
| `Control` 集合 | `Throttle` [0,1]、`Steering` [-1,1]、`Brake` [0,1]、`Handbrake` [0,1]、`Clutch` [0,1]（踏板）、`Boost` [0,1]、`Pitch/Roll/Yaw` [-1,1]、`Gear` int、`CurrentGear`、`EngineRPM`、`VehicleSpeedMps`、`bReverseRequest`、`bEngineEnabled`、`ChangeUp/ChangeDown/NeutralReset`（脉冲，首个消费步有效） |
| `ChassisToWorld` | 底盘变换（已有） |
| `CenterOfMassWorld`、`LinearVelocityCm`、`AngularVelocityRad` | 已有 |
| `LocalLinearVelocityCm`、`LocalAngularVelocityRad` | 底盘本地速度（供翼面/推进器计算） |
| `WorldLocation`、`AltitudeM`、`AirDensityKgM3` | 世界位置/海拔/当前空气密度（由 GT 异步输入附带：组件气动配置缺省 1.225；Altitude 由根粒子世界 Z 换算；`AirDensity` 变化经输入/计划配置同步） |
| `GravityMps2` | 世界重力（由 GT 异步输入附带；非有限回退 (0,0,-981) cm/s² 的 SI 值） |
| `bIsResimulating` | 重演标志（模块应输出确定性状态，禁止依赖 GT；仅调试用） |

模块输出扩展（`FCirrovaModuleExecutor`）：
- `virtual void GetAnimationState(FCirrovaModuleAnimationState& Out) const {}`：`Flags`（Rotate/Translate）、`LocalRotation`（四元数/欧拉）、`LocalTranslationOffset`（cm）、可选 `Scalar`（偏转角 deg 等）。
- `virtual bool IsStatePersistent() const { return false; }`；`SerializeState(FArchive&)`/`DeserializeState(FArchive&)` 供网络状态（模块执行器运行在 PT，需线程安全设计；第一版对无状态模块不做，翼面/推进器偏转本身由输入决定无需持久化）。
- 执行器 `GetDebugString` 保留；输出结构 `FCirrovaModuleOutput`（含 `StableId`、`TypeId`、`AnimationState`、`bTriggered`、`TriggerLevel`、调试串）按模块配置序保存于物理输出快照（上限=模块数）。

模块触发/输入语义：
- 现有 `FCirrovaModuleConfig::TriggerChannel` 与图文档 Source 通道仍映射为 SignalScalar 输入端口 0；GT 触发级别改为 **浮点层级**（0..1），不再仅 bool；旧 `SetModuleTrigger(bool)` 写 1/0；控制图 Output 模拟值直接作为 channel level 写入。
- 命名模拟通道与控制图/输入通道共享名称空间：`ModuleAssembly` 触发源可绑定到通道名（现有）；当前 schema 要求端口 0 为标量输入、端口列表可多，但运行时只绑定端口 0 的触发；新模块的翼面/推进器控制直接读 `Control` 集合，不需要额外端口；按模块输入端口映射的模拟值（端口 1+）留待后续扩展。
- 参数 schema 保持 float-only 的当前设计；枚举/布尔以数值参数（0/1 或索引）声明并在描述中写明，避免本阶段扩展 schema 类型；`ValidateDescriptor` 不变（端口 0 必须 SignalScalar Input）。

### 7.3 翼面模块（`Aerofoil`，内置注册）

注册为 `FCirrovaModuleTypeDescriptor`：TypeId `"Aerofoil"`，GraphTypeId = 6（现有唯一：Firework=1, Thruster=2, Balloon=3, Umbrella=4, Propeller=5），ExecutionClass=Effector，端口 0 `Trigger`（SignalScalar 输入）。`TriggerLevel ∈ [0,1]` 作为使能/倍率：`Gate = AlwaysActive ? 1 : TriggerLevel`（未连接/0 时力为 0）；力乘 `Gate`；`AlwaysActive` 参数允许忽略触发由控制输入驱动。
参数（全部 float，范围/默认/单位写入 schema）：

| 参数 | 默认 | 单位/范围 | 说明 |
|---|---:|---|---|
| `Type` | 0 | 0=Fixed,1=Wing,2=Rudder,3=Elevator | 控制输入选择：Wing→Roll，Rudder→Yaw，Elevator→Pitch（Fixed 无控制） |
| `Area` | 5.0 | m², ≥0 | 翼面积 |
| `CamberDeg` | 0 | deg | 弯度角（叠加到总攻角） |
| `MaxControlAngleDeg` | 30 | deg, ≥0 | 控制面最大偏转 |
| `StallAngleDeg` | 16 | deg, >0 | 失速角（除零保护） |
| `LiftMultiplier` | 1 | ≥0 | 升力倍率 |
| `DragMultiplier` | 1 | ≥0 | 阻力倍率 |
| `AnimationMultiplier` | 1 | ≥0 | 动画偏转倍率 |
| `AirDensityKgM3` | 0 | 0=用车辆 AirDensity | 覆盖密度 |
| `AlwaysActive` | 0 | 0/1 | 1=忽略 TriggerLevel 直接用控制输入使能 |
| `ChordM` | 1.0 | m, >0 | 机翼升力中心前后移动参考弦长（仅 Wing 类型） |

物理（每步，PT，位于模块效应器 PreSolve；命令缓冲提交力）：
1. 取模块 LocalTransform（配置的安装位姿，位于底盘本地）：`OffsetLocalCm = LocalTransform.Location`；`ForceAxisLocal = LocalTransform.GetUnitAxis(EAxis::X)`（约定模块本地 +X 为升力作用轴）；`ControlRotationAxisLocal = LocalTransform.GetUnitAxis(EAxis::Z)`（约定 +Z 为控制面旋转轴；旋转轴用于动画；与基线可配置轴对齐转换为模块本地约定，文档注明）。
2. 控制面角：`ctrl = 0`；`Type==Wing → Roll`；`Rudder → Yaw`；`Elevator → Pitch`；`ControlAngleDeg = ctrl * MaxControlAngleDeg`（符号约定：正控制输入产生正偏转/正总攻角；力轴向上时正升力向上；测试覆盖）。
3. 相对气流速度：取翼面作用点的相对空气速度（底盘质心线速度 + ω×r；无风模型），转换到底盘本地/世界：`V_point_cm = LinearVelocityCm + Cross(AngularVelocityRad, OffsetWorldCm)`；`V_ms = V_point_cm * 0.01`；`speed2 = |V_ms|²`；若 `speed2 < ε` 或非有限 → 无力、控制偏转动画仍输出。
4. `airflow = -normalize(V_ms)`（世界）；转本地 `AirflowLocal = R^T * airflow`。
5. `AoA_deg = asin(clamp(dot(ForceAxisLocal, AirflowLocal), -1, 1)) * 180/π`。
6. `TotalDeg = AoA_deg + CamberDeg + ControlAngleDeg`。
7. 升力系数：若 `|TotalDeg| > 2 * StallAngleDeg` → 0；否则 `Cl = 2 * sin((TotalDeg / StallAngleDeg) * π/2) * LiftMultiplier`（与基线公式等价；StallAngleDeg>0 校验）。
8. 阻力系数：把 `AoA_deg` 折到 [-90,90]（`if >90: 180-a; if <-90: -180-a`）；`Cd = (0.05 + ((AoA_deg + ControlAngleDeg) / (StallAngleDeg + |ControlAngleDeg|))^2) * DragMultiplier`。
9. `q = 0.5 * rho * speed2`；`ForceWorld = R * (ForceAxisLocal * (q * Area * Cl) + AirflowLocal * (q * Area * Cd))`（阻力沿气流方向=反向速度；升力沿 ForceAxis 方向；验证世界力方向）。
10. 作用点：`PosLocal = OffsetLocalCm`；若 `Type == Wing`，按基线 `CalcCentreOfLift` 语义叠加沿模块本地 X 的前后偏移：以 `ChordM` 归一化 `shift = ((|AoA| > Stall) ? (|AoA| - Stall) * 10.0 : (Stall - |AoA|) * 20.0 / Stall)`（cm，按基线公式比例缩放 `ChordM/1m`），转世界后 `Pos = ChassisToWorld.TransformPosition(PosLocal + X_local * shift)`；非 Wing 类型 shift=0。
11. `Commands.AddForce(ForceWorld, Pos, ModuleIndex)`；力上限（例如 1e6 N）与有限校验；超预算由命令缓冲拒绝并置超预算标志。
12. 动画：`LocalRotation = Quat(ControlRotationAxisLocal, DegToRad(ControlAngleDeg * AnimationMultiplier))`；输出到模块动画状态（GT 应用）。

边界：`AlwaysActive=0` 时 `Force *= Gate(TriggerLevel)`（0 为无力，线性倍率）；`AlwaysActive=1` 时 Gate=1；控制角始终按控制输入与 `MaxControlAngleDeg`；参数校验（StallAngleDeg>0、Area≥0、ChordM>0）；零面积/零密度 → 零力；非有限 → 跳过并限频告警。

### 7.4 推进器模块增强

保留旧 `Thruster` 参数 `ThrustN` 与旧行为：`Trigger` 触发时在 LocalTransform 安装点沿 LocalTransform +X 施加恒力 `ThrustN`（旧测试 T27 兼容；T27 检查触发通道驱动）。新增参数（同一类型 schema 追加，不新建类型）：

| 参数 | 默认 | 单位/范围 | 说明 |
|---|---:|---|---|
| `MaxThrustN` | 0 | N, ≥0 | 模拟油门模式的基准最大推力（`UseThrottle=1` 时使用）；0 且 `ThrustN>0` 时保留旧触发恒力模式 |
| `UseThrottle` | 0 | 0/1 | 0=旧模式（`BaseThrust=ThrustN`，按 `bTriggered` 阈值判定）；1=模拟油门模式（`BaseThrust=MaxThrustN * clamp(Throttle,0,1)`） |
| `BoostMultiplier` | 2.0 | ≥0 | `Thrust *= (1 + clamp(Boost,0,1) * BoostMultiplier)`（两模式均可用，Boost 默认 0 时系数 1） |
| `SteeringEnabled` | 0 | 0/1 | 矢量推力开关 |
| `MaxSteeringAngleDeg` | 0 | deg, ≥0 | 矢量转角上限（`SteerAngle = Steering * MaxSteeringAngleDeg`） |
| `SteeringForceEffect` | 1.0 | ≥0 | 矢量转角生效系数（`EffAngle = SteerAngle * SteeringForceEffect`） |
| `MaxSpeedMps` | 0 | ≥0 | 0=不限；>0 时超过该速度的推力按 `clamp((MaxSpeed - Speed)/MaxSpeed,0,1)` 衰减（基线字段未用；作为可选能力） |
| `AnimationMultiplier` | 1.0 | ≥0 | 矢量偏转动画倍率 |

- **统一公式**：
  - 旧模式（`UseThrottle=0`）：`BaseThrust = ThrustN`；`Gate = (bTriggered ? 1 : 0)`（`bTriggered = TriggerLevel > 0.5`，与现有完全一致）；`Thrust = BaseThrust * Gate * BoostFactor`。
  - 模拟油门模式（`UseThrottle=1`）：`BaseThrust = MaxThrustN * clamp(Throttle,0,1)`；`Gate = TriggerLevel`（浮点）；`Thrust = BaseThrust * Gate * BoostFactor`。
  - `BoostFactor = 1 + clamp(Boost,0,1) * BoostMultiplier`。
  - 若 `MaxSpeedMps > 0`：`Thrust *= clamp((MaxSpeedMps - VehicleSpeedMps) / MaxSpeedMps, 0, 1)`（超过时衰减至 0）；`Thrust` 非有限/BaseThrust<=0 → 0。
- 转向轴：LocalTransform 本地 Z 轴（约定）；`SteerAngleDeg = (SteeringEnabled ? Steering * MaxSteeringAngleDeg : 0)`；`EffAngle = SteerAngleDeg * SteeringForceEffect`；`DirWorld = R * Quat(LocalZ, DegToRad(EffAngle)) * LocalX`；`Force = DirWorld * Thrust`；作用点 `ChassisToWorld.TransformPosition(LocalTransform.Location)`。
- `GetAnimationState`：绕本地 Z 旋转 `EffAngle * AnimationMultiplier`（与基线 Yaw 动画对应）。
- 旧语义保持：`UseThrottle=0` 且 `ThrustN` 设置时精确与当前一致（同常量力/轴/安装点/触发阈值/阈值 >0.5）；新参数默认 0/关闭不影响旧测试；`Steering`/`Boost` 取自控制集合；参数 schema 校验。

### 7.5 其他内置模块

Firework/Balloon/Umbrella/Propeller 保持现有行为与参数；它们从新 `FCirrovaModuleContext` 可获得模拟触发值（行为不变：旧触发阈值 `>0.5`；Propeller 的 `Trigger` 仍为布尔判断）与速度/姿态（代码可复用）；Propeller 轴模式加载扭矩等保持。新增模块动画输出可选（Propeller 旋转角可后续添加，非基线）。

### 7.6 静态数据/逃生规则

- 所有模块参数 schema 校验范围（`CirrovaModuleRegistry` 已严格校验）；新增参数必须声明 schema 否则旧式宽松校验不覆盖。
- 每个模块每步命令数受 `FCirrovaCommandBuffer` 预算限制；超预算标记随遥测/诊断暴露（现有）。
- 模块不访问 UObject/UWorld；模块上下文按值拷贝（固定 POD/数组），禁止持有组件指针。

## 8. 数值稳定性与边界清单

| 子系统 | 边界 | 处理 |
|---|---|---|
| 引擎 | 最大角速度 0/非有限 | 配置校验拒绝或回退 ε；运行时 0 扭矩；软限速带宽 [0,0.5] |
| 引擎 | 怠速 > 最大转速 | 构建时钳制/校验；怠速扭矩 band 防除零 |
| 引擎 | 曲线乱序/重复/非有限 | 排序、过滤非有限/越界点；空曲线回退线性 |
| 电机 | MaxRPM=0 | 零扭矩、不除零；shape 首尾 10% 收油平滑 |
| 离合 | 输入非有限 | GT 清洗按中性 0（接合）+ PT 再校验；配置 `ClutchStrength/MaxTorque=0` 永久分离 |
| 变速箱 | 配置齿比 0/负/非有限 | 配置校验拒绝（幅值必须 >0）；容器内部有符号映射由运行时挡位号决定；非法 `Gear` 信号退化为 0 |
| 变速箱 | 自动换挡点 invalid | 保留旧值/安全边界；不抖动（滞后+最小间隔） |
| 变速箱 | 换挡请求风暴 | 一次一目标；换挡计时中忽略新自动请求；手动可覆盖目标 |
| 差速 | 输出 0 个/权重和 0 | 不创建/权重归一化失败回退均分；无输出给 log |
| 轮胎 | 载荷 0/负/非有限 | 摩擦界 0，无力；有限性清洗 |
| 轮胎 | 侧滑图乱序/重复/非有限/单点 | 配置校验严格升序/有限，违反返回可读错误拒绝；空=线性；单点常值；端点钳制 |
| 轮胎 | SlipModifier 越界 | 钳制 [0,1]；0 表示饱和时可用力为 0（条件 `SlipModifier < 1`）；1 不衰减（边界测试） |
| 轮胎 | 静/动摩擦与逐轮倍率 | 公式含逐轮 `StaticFrictionScale` 与地面 `sqrt(GroundStatic/GroundFriction)`（保 T14/T16 数值） |
| 转向 | MaxSteeringAngle 0 或极大 | 0=不转；非有限拒绝；极大经机械限位与三角函数保护 |
| 转向 | 速率 0/极大 dt | 0 且旧速率 0=瞬时；dt<=0 跳过；极大速率钳制到目标 |
| 转向 | 阿克曼分母近零/轴距 0 | 回退 SingleAngle；结果 clamp；`reference=0` 时 target=0 |
| 转向 | 车速曲线乱序/非有限/越界 | X 严格递增校验；Y 有限且钳制 [0,2]；空曲线=1 |
| 悬架 | Rest/Min/Max 非法 | 配置拒绝（现规则）；轴零向量回退 Up；压缩速度为 0/非有限保护；`SuspensionForceEffect` 钳制 [0,10] |
| 悬架 | 触底容差 | 默认 0.005 m，钳制 [0, RestLength-MinLength]；仅事件/标志 |
| 悬架 | 时间膨胀/运动前瞻 | TimeDilation 钳制 [0.01,100] 非有限→1；仅 <1 时补偿 `|v·axis|*dt/TimeDilation`，上限 `min(2R, MaxLength)` |
| 探针 | 阻挡集合空/命中自身/法线竖直墙/位置非有限 | 排除，视为离地；忽略 Actor 集合含 Owner 且过滤已销毁对象 |
| 气动 | 速度 0/非有限、密度 0、面积 0 | `speed <= AeroMinSpeed(默认1.0)` 或非有限无力；有限清洗 |
| 翼面 | StallAngleDeg 0/负 | 校验拒绝或默认；除零保护 |
| 推进器 | 力轴退化/参数非有限 | 跳过；校验拒绝；MaxThrustN/ThrustN 优先级见 7.4 |
| 翼面 | StallAngleDeg 0/负 | 配置校验拒绝；零面积/零密度无力 |
| 模块 | 触发层级越界/NaN | 钳制 [0,1]，NaN→0；旧模块 `bTriggered = TriggerLevel>0.5` |
| 1D 求解 | 惯量 0 的体 | 不参与约束行/跳过自由积分；警告限频 |
| 1D 求解 | 比值不一致回路 | BFS 回边忽略并日志限频 |
| 1D 求解 | 端口角速度非有限 | 读取时归 0；写回前清洗 |
| 全局 | dt 非有限/<=0 | PreSimulate 直接返回（不推进/不产生事件） |


### 8.1 边界验证映射（摘要）

| 边界类别 | 验证方式 |
|---|---|
| 引擎/电机/离合/变速箱/差速参数校验与曲线边界 | CORE 纯模型自检 + T43/T44/T45/T46/T47/T48/T49 + 通用非法配置扫描（每字段 NaN/Inf/负值/越界返回可读错误） |
| 轮胎滑移图/限幅/SlipModifier/静摩擦公式/Fx 需求 | CORE（`FTireModel` 数值对照）+ T50 + T14/T16 回归 |
| 转向目标/几何/速度曲线/速率/回正/重建初值 | CORE（`CirrovaEngineSteering`）+ T51 + T19/T21 回归 |
| 探针空/自命中/法线/忽略/默认摩擦/时间膨胀 | T55/T56 + T13/T18 回归；时间膨胀 0.5/1/2 数值由 CORE 辅助 |
| 悬架行程/力效应/触底/离地伸张/约束回退 | T11/T18/T24 回归 + T55/T54 + T64/T65 |
| 模块参数/触发电平/预算/动画 | T58-T61 + T25/T27/T30/T31/T33/T34/T35/T36 回归 |
| 1D 零惯量/回路/端口非有限/最大转速/扭矩写入 | CORE 容器自检 + T53/T57 |
| 全局 dt<=0/非有限、多 World/无物理场景、生命周期重入 | CORE 纯逻辑 + T62 + M8 手工清单（05 §6） |
| 网络序列化/协议/布局/未知键/半更新/上限 | T67/T69/T80（CORE fuzz + 往返）+ 05 §6 M-1..M-4 手工联机验证 |
