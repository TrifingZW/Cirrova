# Cirrova 诊断参考表

**用途**：诊断面向人与工具定位问题，通常由**稳定机器码（`Code`）+ 定位字段**组成；定位字段依诊断种类包含角色/提供者、模块/节点/端口、资产路径、图节点/边、行为 ID、键、期望（`Expected`）、实际（`Actual`）与建议动作（`SuggestedAction`）。本表列出当前源码中实际存在的诊断码、来源、严重度、触发条件/含义与建议动作。

**扫描快照**：2026-12-29，扫描范围 `Plugins/Cirrova/Source`（生产代码；测试专用 `Diag.*` 名称不计入诊断码）。共 **138 个**唯一稳定诊断码，分属下表各节。源码新增或改名诊断码时，请同步更新本表。

**注意区分**：

- `Tire.*`、`Slot.*`、`MountPose.*` 等是 `Definition.WheelConfigInvalid` / `Mount.*` 的 `FieldName` 子字段，不是独立诊断码。
- `Action.*`、`Subscription.*` 是 `CirrovaAuthoring` 类型目录中的玩法关联条目，不是诊断码。
- 容器编译器 `ECompileErrorKind`、模块注册表参数错误、控制图 `OutError` 是文本/枚举诊断，不含稳定字符串码；见“无稳定码的诊断通道”。
- `Diag.*` 仅出现在 `CirrovaTests` 的测试夹具命名中，不是运行时诊断码。

## 1. 如何程序化读取诊断

### 1.1 组件侧诊断

`UCirrovaVehicleComponent`（`Source/Cirrova/Public/CirrovaVehicleComponent.h`）提供：

| API | 返回/结构 | 结构定义头文件 | 主要字段 |
| :--- | :--- | :--- | :--- |
| `GetRoleDiagnostics()` | `TArray<FCirrovaRoleDiagnostic>` | `CirrovaObservation.h` | `Severity`（`Info`/`Warning`/`Error`）、`Code`、`RoleName`、`RoleType`、`ProviderKind`、`StableId`、`Message`（该结构无 `Expected`/`Actual`/`SuggestedAction`） |
| `GetDefinitionDiagnostics()`；`ValidateVehicleDefinition(Definition)`；`TryApplyVehicleDefinition` / `TryClearVehicleDefinition` 的 `OutDiagnostics` | `TArray<FCirrovaDefinitionDiagnostic>` | `CirrovaRoleContract.h` | `Severity`、`Code`、`AssetPath`、`RoleName`、`ProviderKind`、`ProviderStableId`、`FieldName`、`Expected`、`Actual`、`SuggestedAction`、`Message` |
| `GetGameplayDiagnostics()` | `TArray<FCirrovaGameplayDiagnostic>` | `CirrovaGameplayBehavior.h` | `bError`（默认 `true`；`IsError()`）、`Code`、`BehaviorId`、`ModuleType`、`ModuleStableId`、`Key`、`Channel`、`Expected`、`Actual`、`Message`、`SuggestedAction`；组件侧容量上限 128 |
| `GetTopologyDiagnostics()` | `TArray<FCirrovaTopologyDiagnostic>` | `CirrovaVehicleTopology.h` | `Severity`（`Info`/`Warning`/`Error`）、`Code`、`Node`、`Port`、`OtherNode`、`OtherPort`、`Expected`、`Actual`、`Message`、`SuggestedAction` |
| `GetPresentationDiagnostics()`；`ValidatePresentationBindings()` | `TArray<FCirrovaPresentationDiagnostic>` | `CirrovaPresentationBinding.h` | `Severity`、`Code`、`BindingIndex`、`BindingName`、`RoleName`、`Source`、`TargetKind`、`Expected`、`Actual`、`SuggestedAction`、`Message` |

其他相关组件查询：`GetLastControlGraphError()`（控制图文本错误）、`TryGetObservationSample`/`TryGetModuleOutputValue`（读取样本，不直接返回诊断）、`GetPresentationSample` 相关查询等。

### 1.2 Authoring / Cook 诊断

`Source/Cirrova/Public/CirrovaAuthoring.h`：

- `CirrovaAuthoring::FCirrovaAuthoringDiagnostic`：`Severity`（`ECirrovaDefinitionDiagnosticSeverity`）、`Code`、`Message`、`Expected`、`Actual`、`SuggestedAction`、`AssetPath`、`NodeId`、`EdgeId`、`PortName`、`RoleName`、`ChannelName`；`ToText()` 生成可读文本；`IsError()`。
- `FCirrovaModuleGraphValidationResult`：`bValid`、`PreviewRevision`、`RuntimeCompileError`、`Diagnostics`（`TArray<FCirrovaAuthoringDiagnostic>`）、`ResolvedModes`；由 `ValidateModuleGraphForHost(Document, HostAnchors)` 返回，与运行时 `FCirrovaModuleAssembly::Submit` 共用编译校验。
- `FCirrovaAuthoringSession`：编辑操作失败时 `GetLastDiagnostics()` 返回 `LastDiagnostics`；`ResolveJumpTarget(Diagnostic)` 返回 `FCirrovaDiagnosticJumpTarget`（`bResolved`、`FocusKind`、`NodeId`、`EdgeId`、`PortName`、`RoleName`、`ChannelName`、`Label`）。
- `FCirrovaLegacyImportPreview`：`Diagnostics`、`Items`、`Diff`、`ManualFollowUps`、`UnmatchedKeys`、`bCandidateValid`、`CandidateValidation`；由 `PreviewLegacyVehicleImport(LegacyComponent)` 返回；`SaveLegacyImportExplicit(...)` 仅在显式调用时写盘。
- `FCirrovaPreCookReport`：`bPassed`、`bMigrationRequired`、`CanonicalHash`、`CheckedCategories`、`Diagnostics`；`ValidateSnapshotForCook(Input)` / `ValidateDefinitionForCook(Definition, BehaviorClassPaths, SoftReferences)`。`CheckedCategories` 包含 `Version`、`ModuleTypes`、`ModuleGraph`、`ControlGraph`、`Definition`、`BehaviorClasses`、`SoftReferences`、`SerializationGuard`。
- `MigrateSnapshotToCurrent`、`ScanForbiddenRuntimeReferences`、`FindForbiddenSerializedProperties` 通过 `OutDiagnostics`/返回值提供迁移与序列化守卫诊断。

### 1.3 编辑器侧校验器

`Source/CirrovaEditor/Public/CirrovaVehicleDefinitionValidator.h` 的 `UCirrovaVehicleDefinitionValidator : UEditorValidatorBase`：

- 只调用 `CirrovaAuthoring::ValidateDefinitionForCook(Definition, 空行为类, 空软引用)`，不复制规则。
- 将 `Diagnostic.IsError()` 写入 `FDataValidationContext::AddError`，将 `Severity == Warning` 写入 `AddWarning`，`Info` 不写入上下文；返回 `Report.bPassed ? EDataValidationResult::Valid : EDataValidationResult::Invalid`。
- 自动资产校验路径实际覆盖 `Version`/`ModuleTypes`/`ModuleGraph`/`ControlGraph`/`Definition`/`SerializationGuard` 与迁移/禁用标记检查；`BehaviorClasses` 与 `SoftReferences` 只通过显式 API 输入校验（M7 证据明确记录，自动路径不猜测路径）。

### 1.4 容器/模块/命令/控制图

- 容器编译：`CirrovaContainer::FCompileError`（`CirrovaContainerCompiler.h`）包含 `ECompileErrorKind Kind` 与 `Ports`/`Node`/`ModuleType`/`ModeIds`/`StableId`/`First`/`Second`/`MissingCapabilities`/`StableKey`/`Detail`；`ToString()` 输出中文文本。无独立字符串码；拓扑层映射为 `Topology.*`（见 2.1 与 8.1）。
- 模块注册表：`FCirrovaModuleRegistry::ValidateParameters` / `ValidateConfig` 返回 `FString OutError`；`Register` 返回 `bool`。无稳定诊断码（见 8.2）。
- 命令缓冲：`FCirrovaCommandReceipt`（`bAccepted`/`bBudgetExceeded`/`bRejectedInvalidInput`/`CommandIndex`）与旧入口布尔返回值；无诊断码（见 8.2）。
- 控制图：`FCirrovaControlGraphDocument::Validate`、`FromJson`、`FCirrovaControlGraph::Compile` 返回 `FString OutError`（英文文本），无稳定码；上层包装为 `Definition.ControlGraphInvalid`、`Cook.ControlGraphInvalid`、`Cook.ControlGraphCompileFailed` 等（见 8.4）。
- 网络/物理：未发现结构化诊断码；通过 `UE_LOG(LogCirrova, ...)`、`UCirrovaDiagnostics` 指标与布尔/计数器暴露状态（见 8.5）。

## 2. 拓扑与容器诊断

### 2.1 `Topology.*`（18 个，全部 Error）

来源：`Source/Cirrova/Private/CirrovaVehicleTopology.cpp`（`CompileTopology` 的 `AddDiagnostic`，统一设置 `Severity = Error`；第 5 步将容器编译错误映射为同一组码）。建议动作引用源码 `SuggestedAction` 文本。

| 诊断码 | 来源文件/位置（函数） | 严重度/类型 | 触发条件/含义 | 建议动作 |
| :--- | :--- | :--- | :--- | :--- |
| `Topology.DuplicateStableId` | `CirrovaVehicleTopology.cpp:915,929`（节点 ID 空/重复）；`:1480`（边 ID 重复）；`:1733-1734`（容器 `DuplicateStableId` 映射） | Error | 节点缺少/重复 `StableId`；边 `StableId` 重复；或容器编译报告稳定 ID 重复 | 节点：“为每个拓扑节点设置唯一 StableId。”；边：“为每条边设置唯一 StableId，或留空。”；编译映射：“为重复稳定 ID 的节点分配唯一值。” |
| `Topology.InvalidParameter` | `CirrovaVehicleTopology.cpp:956,980,1051,1069,1103` | Error | 节点数值参数非有限（含挂点坐标、悬挂/轮/动力源/轴/差速器/履带/扭矩曲线等）或 `OutputCount`/`SignalOutputCount` 为负 | “为该参数提供有限数值。” / “修正 OutputCount。” / “修正 SignalOutputCount。” |
| `Topology.UnknownNode` | `CirrovaVehicleTopology.cpp:1117`（不支持 `ENodeKind`）；`:1159`（提供者引用不存在节点）；`:1380`（容器节点创建失败） | Error | 节点种类不受支持、提供者 `Node` 不存在，或节点无法创建 | “使用标准节点种类。” / “检查提供者 Node 字段。” / “检查节点参数与种类。” |
| `Topology.DuplicateProvider` | `CirrovaVehicleTopology.cpp:1137` | Error | 提供者 `Role` 为空或重复 | “保证提供者 Role 非空且唯一。” |
| `Topology.ProviderKindMismatch` | `CirrovaVehicleTopology.cpp:1176` | Error | 提供者 `Kind` 与目标节点 `Kind` 不匹配 | “让提供者种类与节点种类保持一致。” |
| `Topology.UnknownCapability` | `CirrovaVehicleTopology.cpp:1195`（规格含旋转动力节点但宿主缺少 `Drivetrain1D`）；`:1740`（容器 `UnknownCapability` 映射） | Error | 拓扑含旋转动力节点但宿主无 `Drivetrain1D`；或模块模式要求的能力缺失 | “为宿主启用 Drivetrain1D 能力位，或移除旋转动力节点。” / “为宿主启用缺失的能力位。” |
| `Topology.UnknownPort` | `CirrovaVehicleTopology.cpp:1437,1453`（边端点）；`:1998`（主仪表回退 `shaft` 端口）；`:2042`（观测）；`:2082`（锚点）；`:2109`（旋转别名）；`:1760`（容器映射） | Error | 引用了不存在的 `node.port`（边、主仪表回退、观测、锚点、旋转别名或容器编译） | “检查节点 StableId 与端口名，或补齐节点/端口定义。” / “为动力源节点提供 shaft 端口，或添加主仪表观测。” / “检查观测的 Node/Port 字段。” / “检查锚点的 Node/Port 字段。” / “检查旋转别名的 Node/Port 字段。” / “检查端口引用。” |
| `Topology.SelfConnection` | `CirrovaVehicleTopology.cpp:1511` | Error | 边源节点与目标节点相同 | “把源或目标改到不同节点。” |
| `Topology.DomainMismatch` | `CirrovaVehicleTopology.cpp:1534`；`:1748`（容器 `DomainMismatch` 映射） | Error | 源/目标端口物理域不匹配 | “连接相同物理域的端口。” |
| `Topology.DirectionIncompatible` | `CirrovaVehicleTopology.cpp:1562,1581` | Error | 源端口非 `Output`/`Bidirectional`，或目标端口非 `Input`/`Bidirectional` | “从 Output 或 Bidirectional 端口发起连接。” / “连接到 Input 或 Bidirectional 端口。” |
| `Topology.CapacityExceeded` | `CirrovaVehicleTopology.cpp:1606,1625`；`:1754`（容器映射） | Error | 源或目标端口连接数超过 `MaxConnections`，或容器编译容量超限 | “减少该端口连接，或增加端口容量声明。” / “减少端口连接或增加端口容量。” |
| `Topology.ConnectionRejected` | `CirrovaVehicleTopology.cpp:1672`（`Graph.Connect` 失败）；`:1701`（容器编译失败但未映射到具体码） | Error | 容器图拒绝连接（端口不存在/方向/域/容量）或本地编译失败 | “修正该连接的节点/端口、域、方向或容量。” / “修正拓扑图的连接或能力声明。” |
| `Topology.Cycle` | `CirrovaVehicleTopology.cpp:1708-1710` | Error | 容器编译报告 `SignalCycle` 或 `SpatialCycle` | “移除信号域/空间域中的环。” |
| `Topology.SpatialDisconnected` | `CirrovaVehicleTopology.cpp:1716` | Error | 容器编译报告 `SpatialDisconnected`（空间连接未连到根） | “把未连通的空间链连接到 Chassis 根节点。” |
| `Topology.ModeUnresolved` | `CirrovaVehicleTopology.cpp:1722` | Error | 容器编译报告 `ModeUnresolved`（无匹配执行模式） | “检查模块端口连接与宿主能力位。” |
| `Topology.ModeAmbiguous` | `CirrovaVehicleTopology.cpp:1728` | Error | 容器编译报告 `ModeAmbiguous`（多个模式并列最优） | “消除模块执行模式的歧义。” |
| `Topology.AmbiguousPrimarySource` | `CirrovaVehicleTopology.cpp:1845,1861`（多动力源无/错 `PrimaryPowerSource`）；`:1934`（多个主仪表观测）；`:1954`（主仪表节点与主动力源不一致） | Error | 多动力源且未显式指定/指定无效主源；多个 `bPrimaryTachometer`；主仪表观测节点不是主动力源 | “在拓扑规格中设置 PrimaryPowerSource 为候选节点之一。” / “把 PrimaryPowerSource 设置为某个 PowerSource 提供者节点。” / “只保留一个 bPrimaryTachometer 观测。” / “让主仪表观测引用主动力源节点，或调整 PrimaryPowerSource。” |
| `Topology.UnknownPrimarySource` | `CirrovaVehicleTopology.cpp:1886`（单动力源但 `PrimaryPowerSource` 指向别处）；`:1908`（无动力源但显式指定 `PrimaryPowerSource`） | Error | 显式主源与唯一/不存在的动力源不一致 | “留空 PrimaryPowerSource 以自动解析，或指向唯一动力源。” / “添加对应 PowerSource 提供者，或留空 PrimaryPowerSource。” |

> 说明：源码中不存在名为 `TypeMismatch` 的字符串码；端口类型域不匹配的稳定码是 `Topology.DomainMismatch`，方向不匹配是 `Topology.DirectionIncompatible`。

### 2.2 容器编译器 `ECompileErrorKind` 映射

`CirrovaContainer/FCompileError` 无字符串码，`IsError()` 等价于 `Kind != None`；`ToString()` 为中文文本。拓扑层在 `CirrovaVehicleTopology.cpp:1706-1768` 按 `Kind` 映射：

| `ECompileErrorKind` | 映射的 `Topology.*` 码 | 含义（`ToString` 文本摘要） |
| :--- | :--- | :--- |
| `SignalCycle` | `Topology.Cycle` | 信号域有向环，未能排序端口 |
| `SpatialCycle` | `Topology.Cycle` | 空间域存在环，无法展开运动学树 |
| `SpatialDisconnected` | `Topology.SpatialDisconnected` | 空间连接未连接到根节点 |
| `ModeUnresolved` | `Topology.ModeUnresolved` | 模块执行模式无法解析 |
| `ModeAmbiguous` | `Topology.ModeAmbiguous` | 模块执行模式存在歧义 |
| `DuplicateStableId` | `Topology.DuplicateStableId` | 稳定 ID 重复（报告 First/Second 节点） |
| `UnknownCapability` | `Topology.UnknownCapability` | 模块执行模式所需宿主能力缺失（报告 `MissingCapabilities` 与模式） |
| `DomainMismatch` | `Topology.DomainMismatch` | 端口域与边语义不匹配 |
| `CapacityExceeded` | `Topology.CapacityExceeded` | 端口连接数超过声明容量 |
| `UnknownPort` | `Topology.UnknownPort` | 引用的节点或端口不存在 |

## 3. 定义与装配诊断

### 3.1 `Definition.*`（27 个，全部 Error）

来源：`CirrovaDefinitionCompiler.cpp`（`ValidateStatic`、`ValidateWheelConfigFields`、`ResolveForInstance`，`AddDiagnostic` 固定 Error）与 `CirrovaVehicleComponent.cpp`（`ApplyVehicleDefinitionInternal`/`ClearVehicleDefinitionInternal` 的 `AddError`）。`FCirrovaDefinitionDiagnostic` 含 `FieldName`/`Expected`/`Actual`/`SuggestedAction`。

| 诊断码 | 来源文件/位置（函数） | 严重度/类型 | 触发条件/含义 | 建议动作 |
| :--- | :--- | :--- | :--- | :--- |
| `Definition.Null` | `CirrovaDefinitionCompiler.cpp:1667`；`CirrovaVehicleComponent.cpp:6115` | Error | 定义为空 | “指定有效的 UCirrovaVehicleDefinition 资产”；应用路径：“指定有效的载具定义资产或清除定义。” |
| `Definition.SchemaVersion` | `CirrovaDefinitionCompiler.cpp:1682` | Error | `SchemaVersion != 1` | “将 SchemaVersion 设为 1” |
| `Definition.ContractVersion` | `CirrovaDefinitionCompiler.cpp:1695` | Error | `ContractVersion < 1` | “将 ContractVersion 设为不小于 1 的版本” |
| `Definition.PresetUnsupported` | `CirrovaDefinitionCompiler.cpp:1708` | Error | `Preset != Wheeled` | “把预设切换为轮式预设或移除不支持的预设值” |
| `Definition.RoleTableEmpty` | `CirrovaDefinitionCompiler.cpp:1724` | Error | `RoleDeclarations` 为空 | “在定义资产中声明至少一个角色” |
| `Definition.RoleNameInvalid` | `CirrovaDefinitionCompiler.cpp:1750` | Error | 角色声明的 `RoleName` 为空 | “为角色声明填写非空且唯一的角色名” |
| `Definition.DuplicateRoleDeclaration` | `CirrovaDefinitionCompiler.cpp:1764` | Error | 角色声明重复 | “移除重复的角色声明或改用唯一角色名” |
| `Definition.RoleTypeUnsupported` | `CirrovaDefinitionCompiler.cpp:1786` | Error | 角色类型不是 `Wheel` | “把角色类型设为 Wheel” |
| `Definition.WheelConfigsEmpty` | `CirrovaDefinitionCompiler.cpp:1808` | Error | `WheelConfigs` 为空 | “在定义资产中至少配置一个车轮” |
| `Definition.WheelStableIdInvalid` | `CirrovaDefinitionCompiler.cpp:1829` | Error | 轮 `StableId < -1` | “把轮 StableId 设为 -1（使用索引）或非负唯一值” |
| `Definition.DuplicateWheelStableId` | `CirrovaDefinitionCompiler.cpp:1868` | Error | 有效轮稳定标识重复 | “为每个轮配置分配唯一的稳定标识” |
| `Definition.WheelConfigInvalid` | `CirrovaDefinitionCompiler.cpp:596`（`ValidateWheelConfigFields`，`FieldName` 指定具体子字段如 `MountLocation`、`Radius`、`Suspension*`、`Tire.*`、`Slot.*`） | Error | 轮配置字段非有限/越界/枚举非法/曲线不合法等（`FieldName` 指明具体字段） | “修正该轮配置字段或使用预设默认值” |
| `Definition.ProviderBindingWithoutDeclaration` | `CirrovaDefinitionCompiler.cpp:1922,1940`（资产默认映射）；`:2286`（实例覆盖） | Error | 默认或实例提供者映射引用未声明/空角色名 | “为默认提供者映射填写已声明的角色名” / “先声明该角色或修正提供者映射的角色名” / “确保实例覆盖条目指向资产中已声明的角色” |
| `Definition.DuplicateProviderBinding` | `CirrovaDefinitionCompiler.cpp:1959` | Error | 同角色存在多条默认提供者映射 | “移除同角色多余的默认提供者映射” |
| `Definition.ProviderKindUnsupported` | `CirrovaDefinitionCompiler.cpp:1987,2338` | Error | 提供者种类不是 `Wheel`（默认或实例覆盖） | “把提供者种类设为 Wheel” |
| `Definition.ProviderStableIdInvalid` | `CirrovaDefinitionCompiler.cpp:2006,2357` | Error | 提供者 `StableId` 不在 `[0, 2147483647]` | “把提供者稳定标识设为非负 32 位整数” |
| `Definition.ProviderNotInPreset` | `CirrovaDefinitionCompiler.cpp:2025,2602` | Error | 提供者稳定标识未匹配任何有效轮配置 | “修正提供者绑定或添加对应稳定标识的轮配置” |
| `Definition.RoleUnbound` | `CirrovaDefinitionCompiler.cpp:2046,2434` | Error | 角色已声明但没有默认/最终提供者绑定 | “在资产默认提供者映射中为该角色添加绑定” / “在资产默认映射或实例组件中为该角色提供提供者绑定” |
| `Definition.AxleConfigInvalid` | `CirrovaDefinitionCompiler.cpp:2073,2134` | Error | 轴 `StableId < -1`，或 `WheelIndices` 越界 | “把轴 StableId 设为 -1（使用索引）或非负唯一值” / “修正轴配置中的车轮索引，使其指向已存在的轮配置” |
| `Definition.DuplicateAxleStableId` | `CirrovaDefinitionCompiler.cpp:2095` | Error | 轴稳定标识重复 | “为每个轴配置分配唯一的稳定标识” |
| `Definition.ModuleGraphInvalid` | `CirrovaDefinitionCompiler.cpp:2159` | Error | `bUseModuleGraph` 且 `ModuleGraph.Validate` 失败 | “修正模块图节点、端口、参数或接线” |
| `Definition.ControlGraphInvalid` | `CirrovaDefinitionCompiler.cpp:2180,2200`；`CirrovaVehicleComponent.cpp:6159,6276` | Error | 控制图结构校验或编译失败，或应用/恢复控制图失败 | “修正控制图节点、参数、端口或转移表” / “消除未经过 Delay/Memory 的反馈环或修正控制图接线” / “修正定义内控制图后重新应用。” / “检查旧控制图配置后重试。” |
| `Definition.InstanceProviderDuplicate` | `CirrovaDefinitionCompiler.cpp:2319` | Error | 同角色有多条实例提供者覆盖 | “移除同角色多余的实例提供者覆盖” |
| `Definition.WheelConfigUnused` | `CirrovaDefinitionCompiler.cpp:2664` | Error | 轮配置未被任何角色提供者绑定 | “移除未使用轮配置或为角色绑定其稳定标识” |
| `Definition.Thread` | `CirrovaVehicleComponent.cpp:6109,6238` | Error | 非游戏线程调用定义应用/清除 | “在游戏线程应用载具定义。” / “在游戏线程清除载具定义。” |
| `Definition.ClearWithoutBaseline` | `CirrovaVehicleComponent.cpp:6249` | Error | 清除定义时缺少应用前的旧配置基线快照 | “在应用定义前存在旧组件配置后才能恢复基线。” |
| `Definition.RebuildFailed` | `CirrovaVehicleComponent.cpp:6202,6303` | Error | 应用/恢复定义后的拓扑重建失败（已回滚运行时快照） | “检查定义与当前 Actor 的结构兼容性后重试。” / “检查旧组件配置后重试。” |

### 3.2 `Mount.*`（13 个，全部 Error）

来源：`CirrovaDefinitionCompiler.cpp` 的 `ResolveMountBinding` / `ResolveForInstance`（`AddMountDiagnostic`/`AddDiagnostic` 固定 Error）。`FieldName` 常为 `MountPose.*` 或 `MountLocation`。

| 诊断码 | 来源文件/位置（函数） | 严重度/类型 | 触发条件/含义 | 建议动作 |
| :--- | :--- | :--- | :--- | :--- |
| `Mount.SpaceMismatch` | `CirrovaDefinitionCompiler.cpp:1233` | Error | `ExplicitLocal` 安装空间不是 `ChassisLocal` | “将显式安装空间设为 ChassisLocal 或改用 Socket/Component 安装源” |
| `Mount.InvalidTransform` | `CirrovaDefinitionCompiler.cpp:1251,1348,1410,1504,1568,2483` | Error | 显式位姿/Socket/插槽/组件/底盘根变换含非有限分量 | “把显式安装位姿的位置、旋转与缩放改为有限值” / “修正来源组件或 Socket 的变换，使其分量为有限值” / “把该插槽的相对位置与旋转改为有限值” / “修正来源组件的变换，使其分量为有限值” / “把底盘根组件的世界变换修正为有限值” |
| `Mount.SocketNameMissing` | `CirrovaDefinitionCompiler.cpp:1278` | Error | Socket 安装源未填 `SocketName` | “为 Socket 安装源填写有效的 Socket 名称” |
| `Mount.WrongOwner` | `CirrovaDefinitionCompiler.cpp:1301,1546` | Error | 来源组件不属于载具组件所在 Actor | “让来源组件与载具组件属于同一个 Actor，或改用 Owner 内的 Socket” / “让来源组件与载具组件属于同一个 Actor” |
| `Mount.SocketMissing` | `CirrovaDefinitionCompiler.cpp:1319,1476` | Error | 来源组件/组件插槽/Owner 场景组件上找不到 Socket | “在来源组件上创建同名 Socket 或修正 Socket 名称” / “在组件 Sockets 或 Owner 场景组件上创建同名 Socket，或显式指定 SourceComponent” |
| `Mount.SocketAmbiguous` | `CirrovaDefinitionCompiler.cpp:1387,1458` | Error | 组件 `Sockets` 或 Owner 场景组件中存在多个同名 Socket 候选 | “显式指定 SourceComponent 或移除重复插槽” |
| `Mount.SourceMissing` | `CirrovaDefinitionCompiler.cpp:1527` | Error | `Component` 安装源未指定来源组件 | “为 Component 安装源指定有效的来源场景组件” |
| `Mount.UnsupportedSourceKind` | `CirrovaDefinitionCompiler.cpp:1587` | Error | 安装来源种类不受支持 | “把安装来源改为 ExplicitLocal、Socket 或 Component” |
| `Mount.InstanceMissing` | `CirrovaDefinitionCompiler.cpp:2231,2453` | Error | 实例组件为空，或组件没有所属 Actor | “把载具定义解析到有效的载具组件实例” / “把载具组件挂载到包含底盘根组件的 Actor” |
| `Mount.ChassisMissing` | `CirrovaDefinitionCompiler.cpp:2468` | Error | Actor 缺少根场景组件 | “为载具 Actor 指定底盘根场景组件” |
| `Mount.BindingMissing` | `CirrovaDefinitionCompiler.cpp:2531` | Error | 角色在组件 `RoleMountBindings` 中缺少安装绑定 | “在组件 RoleMountBindings 中为该角色提供显式位姿、Socket 或组件安装源” |
| `Mount.DuplicateBinding` | `CirrovaDefinitionCompiler.cpp:2551` | Error | 同角色存在多个安装绑定 | “移除重复的角色安装绑定” |
| `Mount.ProviderConflict` | `CirrovaDefinitionCompiler.cpp:2633` | Error | 多个角色复用同一轮配置但安装位置不一致 | “为共享同一轮配置的角色提供一致安装位姿或为每个角色分配独立轮配置” |

### 3.3 `Role.*`（17 个，全部 Error）

来源：`CirrovaBindingResolver.cpp`（`FCirrovaRoleDiagnostic`，Error，无 `SuggestedAction` 字段）、`CirrovaAuthoring.cpp`（`FCirrovaAuthoringDiagnostic`，Error）、`CirrovaVehicleComponent.cpp`（运行时 `AppendRoleRuntimeDiagnostic`，Error）。

| 诊断码 | 来源文件/位置（函数） | 严重度/类型 | 触发条件/含义 | 建议动作 |
| :--- | :--- | :--- | :--- | :--- |
| `Role.DuplicateDeclaration` | `CirrovaBindingResolver.cpp:233,373` | Error | 角色声明重复，无法唯一解析 | 未设置（该结构无 `SuggestedAction`）；消息说明移除重复声明 |
| `Role.DuplicateBinding` | `CirrovaBindingResolver.cpp:281,374` | Error | 同角色存在多个提供者映射 | 未设置 |
| `Role.BindingWithoutDeclaration` | `CirrovaBindingResolver.cpp:295,375` | Error | 提供者映射没有对应角色声明 | 未设置 |
| `Role.Unbound` | `CirrovaBindingResolver.cpp:360,376` | Error | 角色已声明但没有提供者映射 | 未设置 |
| `Role.InvalidName` | `CirrovaBindingResolver.cpp:220,265,377` | Error | 角色声明或提供者映射的角色名为空 | 未设置 |
| `Role.InvalidStableId` | `CirrovaBindingResolver.cpp:321,378` | Error | 车轮稳定标识超出有效范围 | 未设置 |
| `Role.UnsupportedProvider` | `CirrovaBindingResolver.cpp:248,308,379` | Error | 角色类型或提供者种类不受支持 | 未设置 |
| `Role.ProviderUnavailable` | `CirrovaBindingResolver.cpp:340,380` | Error | 角色映射的车轮稳定标识不在当前活动轮布局中 | 未设置 |
| `Role.NameInvalid` | `CirrovaAuthoring.cpp:1548`（`RenameRole`） | Error | 重命名角色时旧/新角色名为空 | 未设置 |
| `Role.NotFound` | `CirrovaAuthoring.cpp:1557` | Error | 重命名目标角色未声明 | 未设置 |
| `Role.Duplicate` | `CirrovaAuthoring.cpp:1562` | Error | 重命名的新角色名已存在 | 未设置 |
| `Role.SampleIdentityMismatch` | `CirrovaVehicleComponent.cpp:5609,5661` | Error | 原始/表现样本槽位与句柄提供者稳定标识或布局不匹配 | 未设置；消息说明槽位/表现样本与句柄身份不匹配 |
| `Role.VehicleInstanceMismatch` | `CirrovaVehicleComponent.cpp:5804`（`UpdateRoleRawSamplesFromOutput`） | Error | 输出 `VehicleId` 与当前注册实例不一致 | 未设置 |
| `Role.LayoutMismatch` | `CirrovaVehicleComponent.cpp:5813` | Error | 输出 `WheelLayoutId` 与当前布局不一致 | 未设置 |
| `Role.WheelCountMismatch` | `CirrovaVehicleComponent.cpp:5822` | Error | 输出车轮数量与当前布局不一致 | 未设置 |
| `Role.WheelIdentityMismatch` | `CirrovaVehicleComponent.cpp:5836` | Error | 输出槽位稳定标识与当前布局不一致 | 未设置 |
| `Role.NonFiniteSample` | `CirrovaVehicleComponent.cpp:5848` | Error | 输出车轮角色字段包含非有限值 | 未设置 |

## 4. Authoring / Graph / Import / Cook 诊断

### 4.1 模块图/编写诊断（`Graph.*`、`Module.*`、`Host.*`、`Compile.*`：13 个，全部 Error）

`Graph.*` 结构校验核心在 `CirrovaModules/Private/CirrovaModuleGraphDocument.cpp` 的 `ValidateWithDiagnostic`（`FailAt` 返回码和节点/端口/边定位）；`CirrovaAuthoring.cpp` 的 `ValidateModuleGraphForHost` 将结构码包装为 `Diagnostics::MakeError`，结构错误统一带建议“按诊断定位修改节点/端口/边，或使用连接建议查看冲突原因”。编辑会话的 `Graph.SourceInvalid`/`Graph.AnchorInvalid` 来自 `CreateSource`/`CreateAnchor`。

| 诊断码 | 来源文件/位置（函数） | 严重度/类型 | 触发条件/含义 | 建议动作 |
| :--- | :--- | :--- | :--- | :--- |
| `Graph.SchemaInvalid` | `CirrovaModuleGraphDocument.cpp:103` | Error | `SchemaVersion != 0` 或 `AssemblyId <= 0` | 包装路径：“按诊断定位修改节点/端口/边，或使用连接建议查看冲突原因” |
| `Graph.Limit` | `CirrovaModuleGraphDocument.cpp:108,112` | Error | 源/模块/边超过上限，或锚点超过 `MaxAnchors` | 包装路径同上 |
| `Graph.AnchorInvalid` | `CirrovaModuleGraphDocument.cpp:121,127`；`CirrovaAuthoring.cpp:1322,1327` | Error | 锚点 ID 无效/重复、锚点名非法/重复，或创建锚点时名称为空/已存在 | 包装路径同上；编辑会话未设置动作 |
| `Graph.SourceInvalid` | `CirrovaModuleGraphDocument.cpp:141,147`；`CirrovaAuthoring.cpp:1299,1304` | Error | 控制源 ID 无效/重复、通道名非法/重复，或创建源时通道为空/已存在 | 包装路径同上；编辑会话未设置动作 |
| `Graph.ModuleInvalid` | `CirrovaModuleGraphDocument.cpp:163,171,178` | Error | 模块 ID 无效/重复；类型/版本不受支持；本地变换非法或参数过多 | 包装路径同上 |
| `Graph.ParameterInvalid` | `CirrovaModuleGraphDocument.cpp:186,194` | Error | 参数名非法/值非有限，或未通过注册表参数 schema 校验 | 包装路径同上 |
| `Graph.EdgeInvalid` | `CirrovaModuleGraphDocument.cpp:209,220,241,258` | Error | 边 ID 无效/重复；源/目标端口或类型不匹配；边无法绑定到源/锚点与模块输入 | 包装路径同上 |
| `Graph.EdgeConflict` | `CirrovaModuleGraphDocument.cpp:227,248` | Error | 超过源扇出上限、锚点复用，或目标输入已被占用 | 包装路径同上 |
| `Graph.Invalid` | `CirrovaAuthoring.cpp:719` | Error | `ValidateWithDiagnostic` 返回失败但未给出结构码时的回退码 | “按诊断定位修改节点/端口/边，或使用连接建议查看冲突原因” |
| `Module.UnknownType` | `CirrovaAuthoring.cpp:1346`（`CreateModule`） | Error | 模块类型未在 `FCirrovaModuleRegistry` 注册 | 未设置；消息说明模块类型未注册 |
| `Host.AnchorMissing` | `CirrovaAuthoring.cpp:738` | Error | 模块图锚点不在宿主可用锚点列表中 | “选择宿主提供的锚点（例如 Pto1/Pto2/Pto3）或先在车体拓扑注册该锚点” |
| `Compile.PreviewSetupFailed` | `CirrovaAuthoring.cpp:764` | Error | 预览校验时无法创建临时锚点节点 | “检查容器模块状态” |
| `Compile.Failed` | `CirrovaAuthoring.cpp:785` | Error | 预览装配 `Submit` 编译失败（锚点/模式/能力/参数） | “检查端口方向/类型域、模式要求与禁止端口、宿主能力及参数范围；使用连接建议查看冲突原因” |

### 4.2 旧车导入 `Import.*`（9 个）

来源：`CirrovaAuthoring.cpp` 的 `PreviewLegacyVehicleImport`（及 `Scan` 前导检查）。`FCirrovaAuthoringDiagnostic`；多数为 Warning，`Import.SourceMissing` 与 `Import.ModuleParameterInvalid` 为 Error。

| 诊断码 | 来源文件/位置（函数） | 严重度/类型 | 触发条件/含义 | 建议动作 |
| :--- | :--- | :--- | :--- | :--- |
| `Import.SourceMissing` | `CirrovaAuthoring.cpp:1688` | Error | 传入的旧车组件为空，无法导入预览 | 未设置 |
| `Import.AcceptedModuleGraphParseFailed` | `CirrovaAuthoring.cpp:1741` | Warning | 组件已接受模块图无法解析，导入候选跳过该图 | 未设置 |
| `Import.ModuleStableIdAssigned` | `CirrovaAuthoring.cpp:1783-1786` | Warning | 旧模块缺少唯一稳定 ID，候选为其分配新 ID | 未设置 |
| `Import.UnmatchedModuleType` | `CirrovaAuthoring.cpp:1796-1798` | Warning | 旧模块类型未注册，未加入候选模块图 | 未设置；列入 `UnmatchedKeys` |
| `Import.ModuleParameterInvalid` | `CirrovaAuthoring.cpp:1829-1832` | Error | 旧模块参数未通过注册表 schema 校验 | 未设置 |
| `Import.ControlGraphParseFailed` | `CirrovaAuthoring.cpp:1915` | Warning | 组件已接受控制图无法解析，导入候选跳过 | 未设置 |
| `Import.ControlChannelUnmatched` | `CirrovaAuthoring.cpp:1942-1944` | Warning | 控制图 Output 通道没有对应模块触发源 | 未设置；列入 `UnmatchedKeys` |
| `Import.RoleUnresolved` | `CirrovaAuthoring.cpp:2009-2011` | Warning | 视觉键对应的车轮提供者没有角色映射 | 未设置；加入 `ManualFollowUps`：“为 <key> 补充角色声明与提供者映射” |
| `Import.UnmatchedVisualKey` | `CirrovaAuthoring.cpp:2019-2021,2036-2038,2045-2047` | Warning | 视觉键未匹配轮配置/已转换模块，或格式不是 `Wheel.<id>/Module.<id>` | 未设置；列入 `UnmatchedKeys` |

### 4.3 Cook 前校验 `Cook.*`（18 个）

来源：`CirrovaAuthoring.cpp` 的 `ValidateSnapshotForCook`、`ValidateDefinitionForCook`、`MigrateSnapshotToCurrent`、`ScanForbiddenRuntimeReferences`；`Cook.DefinitionNull` 在 `ValidateDefinitionForCook`。`Severity`：`Error`/`Warning`/`Info` 按 `MakeError`/`MakeWarning`/`MakeInfo`。

| 诊断码 | 来源文件/位置（函数） | 严重度/类型 | 触发条件/含义 | 建议动作 |
| :--- | :--- | :--- | :--- | :--- |
| `Cook.VersionUnsupported` | `CirrovaAuthoring.cpp:2305` | Error | 定义 `SchemaVersion > 1` | “升级 Cirrova 插件或移除不支持的版本字段” |
| `Cook.MigrationApplied` | `CirrovaAuthoring.cpp:2318,2327,2342` | Info | 显式迁移把旧 `SchemaVersion`/`ContractVersion`/模块 `TypeVersion` 提升到当前版本 | 未设置 |
| `Cook.ModuleVersionUnsupported` | `CirrovaAuthoring.cpp:2349` | Error | 模块 `TypeVersion` 高于当前支持版本 | “升级插件或迁移模块版本” |
| `Cook.ControlGraphVersionUnsupported` | `CirrovaAuthoring.cpp:2366` | Error | 控制图 `SchemaVersion` 高于当前支持版本 | 未设置 |
| `Cook.MigrationRequired` | `CirrovaAuthoring.cpp:2419` | Warning | 规范数据是旧版本，Cook 前应显式迁移并重存（`bMigrationRequired=true`） | 未设置 |
| `Cook.MigrationPreviewOk` | `CirrovaAuthoring.cpp:2424` | Info | 旧版本副本可按当前规范迁移；原输入未被隐式修改 | 未设置 |
| `Cook.MissingModuleType` | `CirrovaAuthoring.cpp:2435` | Error | 模块引用的插件/项目类型缺失或未注册 | “启用提供该模块类型的插件/模块，或在迁移报告中替换/移除该模块” |
| `Cook.ModuleParameterInvalid` | `CirrovaAuthoring.cpp:2446` | Error | 模块参数不符合注册表 schema | “修正参数或使用模块参数默认值” |
| `Cook.ModuleGraphCompileFailed` | `CirrovaAuthoring.cpp:2476` | Error | 模块图验证失败且没有更具体 Error 诊断时的回退错误 | 未设置；优先查看随附的 `Graph.*`/`Host.*`/`Compile.*` 诊断 |
| `Cook.ControlGraphInvalid` | `CirrovaAuthoring.cpp:2489` | Error | 控制图文档结构校验失败 | 未设置 |
| `Cook.ControlGraphCompileFailed` | `CirrovaAuthoring.cpp:2497` | Error | 控制图结构有效但编译失败（如未经过 Delay/Memory 的反馈环） | 未设置 |
| `Cook.MissingBehaviorClass` | `CirrovaAuthoring.cpp:2527,2533` | Error | 显式传入的行为类路径为空，或 `UClass` 无法加载 | 路径非空时：“启用对应插件/模块、修复类引用或重新指定行为类”；空路径未设置 |
| `Cook.InvalidBehaviorClass` | `CirrovaAuthoring.cpp:2542` | Error | 行为引用加载出的类不是 `UObject` 类 | 未设置 |
| `Cook.InvalidSoftReference` | `CirrovaAuthoring.cpp:2552` | Error | 显式传入的软引用路径为空或非法 | 未设置 |
| `Cook.MissingSoftReference` | `CirrovaAuthoring.cpp:2562` | Error | 软引用无法解析/加载 | “检查资产路径、Cook 目录与依赖插件是否启用” |
| `Cook.ForbiddenRuntimeReference` | `CirrovaAuthoring.cpp:2287-2292` | Error | 规范序列化文本含禁止的 PT 指针/运行时句柄/编辑器图节点标记 | “从保存数据中移除 PT 指针、运行时句柄或编辑器图节点；只保存稳定 ID 与规范字段” |
| `Cook.ForbiddenRuntimeProperty` | `CirrovaAuthoring.cpp:2607-2611` | Error | 定义 USTRUCT/UCLASS 属性包含禁止序列化的运行时/编辑器字段 | “移除 PT 指针/编辑器图节点字段或改为稳定 ID/软引用” |
| `Cook.DefinitionNull` | `CirrovaAuthoring.cpp:2633` | Error | 传递给 `ValidateDefinitionForCook` 的定义为空 | 未设置 |

## 5. 表现诊断 `Presentation.*`（14 个）

来源：`CirrovaVehicleComponent.cpp` 的 `PreparePresentationRuntimes`（校验，全部 Error）与 `UpdatePresentationBindings`（运行时，Warning）。`FCirrovaPresentationDiagnostic` 含 `BindingIndex`/`BindingName`/`Source`/`TargetKind` 等定位字段。

| 诊断码 | 来源文件/位置（函数） | 严重度/类型 | 触发条件/含义 | 建议动作 |
| :--- | :--- | :--- | :--- | :--- |
| `Presentation.InvalidValue` | `CirrovaVehicleComponent.cpp:6486,6495,6503,6690` | Error | 绑定数值/轴/偏移/`ComponentOffset` 非法或非有限；转向/自转轴为零；`TargetKind` 无效 | “修正绑定数值与偏移后重试。” / “设置有效的转向轴或关闭转向动画。” / “设置有效的自定义自转轴或关闭自转动画。” / “设置受支持的表现目标类型。” |
| `Presentation.DataKeyMissing` | `CirrovaVehicleComponent.cpp:6512` | Error | `GameplayValue` 来源的 `DataKey` 为空 | “为玩法数值表现绑定设置 DataKey。” |
| `Presentation.SourceIncompatible` | `CirrovaVehicleComponent.cpp:6521` | Error | 来源与目标类型不兼容（如车轮来源用于非法目标） | “更换来源或目标类型。” |
| `Presentation.RoleRequired` | `CirrovaVehicleComponent.cpp:6534` | Error | 车轮来源/变换绑定需要角色但 `RoleName` 为空 | “设置 RoleName 为资产或旧角色声明中的车轮角色。” |
| `Presentation.RoleMissing` | `CirrovaVehicleComponent.cpp:6551,6558` | Error | 绑定角色未声明或存在重复声明 | “在资产角色表或组件角色声明中添加该角色。” / “移除重复角色声明。” |
| `Presentation.RoleUnsupported` | `CirrovaVehicleComponent.cpp:6565` | Error | 绑定引用的角色不是 `Wheel` 类型 | “为车轮表现绑定选择 Wheel 类型角色。” |
| `Presentation.ProviderUnavailable` | `CirrovaVehicleComponent.cpp:6576` | Error | 角色解析结果不是 `HandleResolved`（提供者不可用/布局不匹配） | “检查角色提供者映射与当前活动轮布局。” |
| `Presentation.TargetMissing` | `CirrovaVehicleComponent.cpp:6594,6645` | Error | 场景或音频目标缺失/失效/引用无法解析 | “设置场景目标组件或组件引用。” / “设置音频目标组件或组件引用。” |
| `Presentation.SimulatingTarget` | `CirrovaVehicleComponent.cpp:6602` | Error | 场景目标正在模拟物理，拒绝驱动以避免移动物理根 | “绑定到非模拟物理的视觉子组件，避免移动物理根。” |
| `Presentation.DuplicateWriter` | `CirrovaVehicleComponent.cpp:6613,6714` | Error | 目标已被旧 `VisualBindings` 占用，或多个表现绑定写同一目标属性 | “移除旧视觉绑定或改用同一表现绑定计划。” / “为同一属性保留一个表现绑定写入器。” |
| `Presentation.ParameterMissing` | `CirrovaVehicleComponent.cpp:6653` | Error | 音频参数绑定缺少 `ParameterName` | “设置音频参数名。” |
| `Presentation.CustomTargetInvalid` | `CirrovaVehicleComponent.cpp:6672` | Error | 自定义目标为空或未实现 `ICirrovaPresentationTarget` | “指定实现 ICirrovaPresentationTarget 的蓝图或 C++ 对象。” |
| `Presentation.TargetDestroyed` | `CirrovaVehicleComponent.cpp:6933,7081,7196` | Warning | 运行中场景/音频/自定义目标已销毁，本绑定暂停更新（仅报告一次） | “重新绑定有效目标或移除该表现绑定。” / “重新绑定有效音频目标或移除该表现绑定。” / “重新绑定有效自定义目标或移除该表现绑定。” |
| `Presentation.InvalidPose` | `CirrovaVehicleComponent.cpp:7025` | Warning | 车轮表现变换计算失败或结果非有限，跳过本帧写入 | “检查位姿偏移、轴向与车轮输入。” |

## 6. 玩法行为诊断 `Behavior.*`（9 个）

来源：`CirrovaGameplayBehavior.cpp`。`FCirrovaGameplayDiagnostic::bError` 默认 `true`；仅 `Behavior.DuplicateRequest` 与 `Behavior.ProjectCallRejected` 显式 `bError=false`。诊断数组由 `AddGameplayDiagnostic` 限制为 128 条；事件/行为容量见各条。

| 诊断码 | 来源文件/位置（函数） | 严重度/类型 | 触发条件/含义 | 建议动作 |
| :--- | :--- | :--- | :--- | :--- |
| `Behavior.DuplicateRequest` | `CirrovaGameplayBehavior.cpp:341`（`MakeDuplicateGameplayRequestDiagnostic`，用于离散/伤害/冲量/项目调用重复 RequestId） | 非 Error（`bError=false`） | 重复的 `RequestId` 请求被忽略 | “为每次新的离散请求分配新的 RequestId。” |
| `Behavior.UnsupportedCapability` | `CirrovaGameplayBehavior.cpp:363,405,454,502`（动作处理器缺失）；`:1299`（模板激活能力不足）；`CirrovaGameplayBehavior.cpp` 中 `RequestDiscreteAction`/`RequestRadialDamage`/`RequestRadialImpulse`/`CallProject` | Error | 宿主未提供对应离散/伤害/冲量/项目接口能力；或激活时模板所需能力位未被宿主提供（含 `PredictionCompatible`） | 激活：“提供对应项目能力/接口或移除不需要的能力声明。”；离散：“通过 SetGameplayDiscreteActionHandler 提供项目离散动作能力。”；伤害：“通过 SetGameplayDamageHandler 提供项目伤害能力。”；冲量：“通过 SetGameplayImpulseHandler 提供项目冲量/爆炸能力。”；项目调用：“通过 SetGameplayProjectCallHandler 提供项目接口。” |
| `Behavior.TimerNotActive` | `CirrovaGameplayBehavior.cpp:567` | Error | 在非 `Active` 状态（含 `OnResolve`）安排计时器 | “在 OnActivate 或后续事件回调中安排计时器。” |
| `Behavior.TimerCapacity` | `CirrovaGameplayBehavior.cpp:591` | Error | 单行为计时器数量达到上限 32 | 未设置 |
| `Behavior.ResourceConflict` | `CirrovaGameplayBehavior.cpp:1339` | Error | 同层激活行为声明相同 `ClaimedResources`，后序未获独占写入权 | “调整 ClaimedResources、Order 或移除冲突行为。” |
| `Behavior.EventLimit` | `CirrovaGameplayBehavior.cpp:1622` | Error | 单帧玩法事件链超过上限（256），剩余事件被丢弃 | 未设置 |
| `Behavior.ControlWriteConflict` | `CirrovaGameplayBehavior.cpp:1644` | Error | 多个行为写同一控制频道，后序写入被拒 | “通过 ClaimedResources 明确独占写入权或合并行为。” |
| `Behavior.ProjectCallRejected` | `CirrovaGameplayBehavior.cpp:1733` | 非 Error（`bError=false`） | 项目接口调用返回未处理（`false`） | 未设置 |
| `Behavior.DeferredRequestFailed` | `CirrovaGameplayBehavior.cpp:1811` | Error | 行为回调请求的延迟模块图变更在安全边界失败 | “检查模块图/锚点/修订状态后重试。” |

> 相关但非 `Behavior.*` 的玩法错误：行为实例数/订阅/计时器/事件摘要通过组件查询 API 获取；`Behavior.ControlWriteConflict` 与 `Behavior.ResourceConflict` 配合 `ClaimedResources`/`Order` 使用。

## 7. 其他域与无稳定码的诊断通道

### 7.1 模块注册表/参数校验（文本错误）

`CirrovaModules/Private/CirrovaModuleRegistry.cpp` 通过 `FString OutError` 返回文本，不产生稳定诊断码。主要消息包括：“模块类型 ID 不能为空。”、“模块类型 … 的 GraphTypeId 不能为 0。”、“执行类别无效。”、“端口数量必须在 1..N。”、模式 `ModeId` 为 0/重复、参数 schema 校验失败（未知键/非有限/越界/类型不匹配）、`模块类型 … 未注册。`、`模块配置缺少 TypeId。`。`Module.UnknownType` / `Graph.ModuleInvalid` / `Cook.MissingModuleType` 等上层诊断会在图/定义/Cook 路径中包装这些失败。

### 7.2 命令缓冲（回执/布尔）

`FCirrovaCommandBuffer` 无诊断码；通过 `FCirrovaCommandReceipt` 的 `bAccepted`/`bBudgetExceeded`/`bRejectedInvalidInput`/`CommandIndex` 与 `IsOverBudget()` 报告。拒绝条件：非有限向量/扭矩、近零力/扭矩、`TargetShaftSlot < INDEX_NONE`，或 `Forces.Num() + ShaftTorques.Num() >= Budget`。旧 `AddForce`/`AddShaftTorque`/`AddShaftTorqueAt` 保留布尔语义。

### 7.3 容器图连接（`FGraph::Connect` 文本错误）

`CirrovaContainerGraph.cpp:122-163` 返回 `OutError` 文本：“端口不存在或已失效”“禁止同一节点内的端口自连”“端口物理域不匹配”“端口方向不兼容”“源端口连接数已达上限 N”“目标端口连接数已达上限 N”。拓扑层会包装为 `Topology.UnknownPort`/`SelfConnection`/`DomainMismatch`/`DirectionIncompatible`/`CapacityExceeded`/`ConnectionRejected`。

### 7.4 控制图（文本 `OutError`）

`CirrovaControlGraph.cpp` 的 `Validate`/`FromJson`/`Compile` 返回英文 `OutError`（如 `Expected schema_version 0.`、节点/边 ID 重复、参数越界、缺失输入、反馈环未经过 Delay/Memory 等），无稳定码。上层映射：`Definition.ControlGraphInvalid`（定义静态校验/应用失败）、`Cook.ControlGraphInvalid`、`Cook.ControlGraphCompileFailed`；`Topology.*` 不涵盖控制图（控制图独立于物理图）。

### 7.5 网络/物理（日志与指标，无诊断码）

- `CirrovaNetworkPhysics.cpp`、`CirrovaPhysicsAdapter.cpp`、`CirrovaSchedulerSubsystem.cpp` 未发现结构化诊断码；使用 `UE_LOG(LogCirrova, ...)`、`UCirrovaDiagnostics` 指标和布尔/计数器。
- `UCirrovaDiagnostics`（`CirrovaDiagnostics.h`）提供只读指标：注册载具数、活动轮胎/稳定性约束数、完整探测/预测/无接触跳过/预测失效/圆柱探针降级/轮胎策略拒绝次数、最近/平均/峰值物理步耗时、`PreSimulate`/`PostSolve` 耗时、重演帧数、网络序列化错误数。这些是计数/耗时，不是诊断码。
- 模块执行器 `GetDebugString()`（如泵输出体积/流量/负载/active）是调试字符串，不是稳定诊断码。

## 8. 快照统计与维护

- 扫描日期：**2026-12-29**；范围：`Plugins/Cirrova/Source` 生产源码（含 `Cirrova`、`CirrovaContainer`、`CirrovaModules`、`CirrovaEditor`、`CirrovaEngine`；测试夹具名称不计入）。
- 稳定诊断码总数：**138**。分节计数：拓扑与容器映射 18；定义 27；装配 `Mount.*` 13；角色 `Role.*` 17；Authoring/Graph/Module/Host/Compile 13；旧车导入 9；Cook 前校验 18；表现 14；玩法行为 9。
- 另有 10 个容器 `ECompileErrorKind`（不含 `None`）作为内部枚举诊断源，映射到 `Topology.*`，不计入上述 138 个字符串码。
- 维护约定：新增/重命名诊断码时同步更新本表与对应 `SuggestedAction`；若新增诊断结构或修改 `Get*Diagnostics` 返回类型，同步更新“如何程序化读取诊断”。无法确认严重度的调用点应在表中注明“未标注/按调用点”，不要臆造。
