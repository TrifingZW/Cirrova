# Cirrova 旧车迁移指南

[设计法则](../api-ergonomics.md) · [实施方案](../Plans/API-Ergonomics.md) · [开发者快速开始](DeveloperQuickStart.md) · [M2 实施证据](../Plans/API-Ergonomics-M2-Evidence.md) · [M7 实施证据](../Plans/API-Ergonomics-M7-Evidence.md)

本文面向已有旧车（如 `BP_CirrovaCar`，或组件上已有 `WheelConfigs` / `Modules` / `RoleDeclarations` / `RoleProviderBindings` / `VisualBindings` / 已接受模块图与控制图配置的普通 Actor）的迁移流程。目标是在**不改原车资产、不隐式落盘、不猜测缺失项**的前提下，生成候选定义与转换报告，再由开发者显式确认、另存、应用到定义资产并完成 Cook 前校验。

> 迁移能力在 M2/M7 实现并由 `T142`（旧车只读导入预览、差异报告与显式另存）、`T143`（Cook 前校验、迁移与序列化守卫）、`T144`（规范快照持久化往返）以及 M7 Editor 进程自测 Commandlet 验证。真实编辑器 UI 点击、完整项目 GUI 关闭重开、Cook commandlet 与打包后运行**未验证**，见 §6。M8 已留下实现证据（见 [M8 证据](../Plans/API-Ergonomics-M8-Evidence.md)）：仅 M8 条目 2（专用服务器/双端 PIE/真实延迟丢包/联网权威结算）保持未勾选；条目 3 已勾选，打包/GUI 等属未验证边界。

## 1. 迁移流程总览

```text
旧车（BP_CirrovaCar / 组件现有配置）
        │
        ▼
[1] 只读预览 PreviewLegacyVehicleImport
        │  生成候选 FCirrovaAuthoringSnapshot + 转换报告/差异/未匹配/人工跟进
        │  （不改 Actor、不改资产、不写盘）
        ▼
[2] 人工审阅报告、未匹配项与需实例侧处理项
        │
        ├─ 需要留档 ──▶ SaveLegacyImportExplicit（仅显式调用时写出 candidate.txt / report.txt）
        │
        ▼
[3] 显式应用候选到定义对象（ApplySnapshotToDefinition / 会话 ApplyToDefinition）
        │  需要时先 MigrateSnapshotToCurrent 或 MigrateDefinitionCopy
        ▼
[4] Cook 前校验 ValidateDefinitionForCook / ValidateSnapshotForCook
        │  以及自动资产校验器 UCirrovaVehicleDefinitionValidator
        ▼
[5] 在实例上提供安装绑定并 TryApplyVehicleDefinition
        │  逐项检查诊断、角色读数、模块图/控制图与观测
        ▼
[6] 验证通过后显式保存定义资产；失败可 TryClearVehicleDefinition 回退旧路径
```

核心原则（对应[实施方案](../Plans/API-Ergonomics.md) §4.3 与 M7 验收）：

- **无资产时旧路径继续生效**：不设置 `VehicleDefinition` 时，组件原有 `WheelConfigs`、`Modules`、已接受模块图/控制图与 `VisualBindings` 继续运行；不会自动生成定义资产、改写 `StableId` 或触发内容重存。
- **预览只读**：`PreviewLegacyVehicleImport` 只读取组件配置；不改变 Actor/资产，不创建目录或文件。
- **显式落盘**：只有显式调用 `SaveLegacyImportExplicit` 才写文件；只有显式调用 `ApplySnapshotToDefinition`（或编译层显式动作）才修改定义对象；只有显式保存动作才写 `.uasset`。
- **不猜测**：未注册模块类型、未匹配视觉键/控制通道列入未匹配项；无法唯一映射的视觉键/骨骼/碰撞策略保留在实例侧并列入人工跟进项，不编造映射。
- **格式共用**：编写层复用现有 `UCirrovaVehicleDefinition` / `FCirrovaModuleGraphDocument` / `FCirrovaControlGraphDocument` 结构与运行时校验器，不另建一套迁移格式。

## 2. 第一步：只读预览

### 2.1 入口

| 入口 | 位置 | 说明 |
| :--- | :--- | :--- |
| `CirrovaAuthoring::PreviewLegacyVehicleImport(const UCirrovaVehicleComponent* LegacyComponent)` | [CirrovaAuthoring.h](../../Source/Cirrova/Public/CirrovaAuthoring.h) | Runtime 纯 C++ 入口；返回 `FCirrovaLegacyImportPreview`。 |
| `UCirrovaAuthoringLibrary::PreviewLegacyVehicleImportReport(const UCirrovaVehicleComponent* LegacyComponent, bool& bOutCandidateValid)` | [CirrovaAuthoringBlueprintLibrary.h](../../Source/Cirrova/Public/CirrovaAuthoringBlueprintLibrary.h) | 普通蓝图函数库；只返回 `BuildReportText()` 文本与候选有效标记，不返回候选快照本体。 |
| `FCirrovaEditorGraphController::PreviewLegacyImport(const UCirrovaVehicleComponent* LegacyComponent)` | [CirrovaEditorGraphController.h](../../Source/CirrovaEditor/Public/CirrovaEditorGraphController.h) | 编辑器胶水，转发到 Runtime `PreviewLegacyVehicleImport`。 |
| `SCirrovaAuthoringPanel` 旧车预览/报告视图 | [SCirrovaAuthoringPanel.h](../../Source/CirrovaEditor/Public/SCirrovaAuthoringPanel.h) | 可停靠 Slate 面板中的预览/报告/显式另存按钮；已实现并随 Editor 目标编译，未在真实编辑器中点击验证。 |

`UCirrovaAuthoringSessionObject`（`CirrovaAuthoringSessionBlueprint.h`）面向**图编辑会话**（模块图创建/删除/复制粘贴/撤销重做/重连/角色重命名/共享校验/诊断跳转/规范 JSON），**不提供**旧车预览入口；旧车预览请使用上表的函数或编辑器面板。

预览返回结构 `CirrovaAuthoring::FCirrovaLegacyImportPreview`（[CirrovaAuthoring.h](../../Source/Cirrova/Public/CirrovaAuthoring.h)）：

| 成员 | 含义 |
| :--- | :--- |
| `Candidate` | 候选 `FCirrovaAuthoringSnapshot`，与 `UCirrovaVehicleDefinition` 字段一一对应，不持有 UObject/运行时指针。 |
| `Diagnostics` | `TArray<FCirrovaAuthoringDiagnostic>`：严重度、错误码、消息、预期/实际、建议动作、定位（角色/通道/节点/边等）。 |
| `Items` | `TArray<FCirrovaLegacyImportItem>`：类别、键、状态、细节的转换条目。 |
| `Diff` | `TArray<FCirrovaDefinitionDiffEntry>`：路径、变更类型、旧值、候选值。 |
| `ManualFollowUps` | 需人工/实例侧处理的项（骨骼、碰撞策略、轴端口接线、角色映射等）。 |
| `RoleLinkLines` | “提供者 -> 已解析角色 -> 消费者 / 字段可用性”文本行。 |
| `UnmatchedKeys` | 未匹配的模块类型、视觉键、控制通道等键列表。 |
| `SourceActorPath` / `SourceComponentPath` | 源 Actor/组件路径。 |
| `bCandidateValid` | 候选是否通过校验：`!HasErrors()` 且（使用模块图时）共享模块图编译校验通过。 |
| `CandidateValidation` | `FCirrovaModuleGraphValidationResult`：模块图预览编译结果与诊断。 |
| `BuildReportText()` / `BuildCandidateCanonicalText()` / `ToJsonText()` | 报告文本 / 候选规范文本 / 摘要 JSON。 |

最小只读预览代码：

```cpp
#include "CirrovaAuthoring.h"
#include "CirrovaVehicleComponent.h"

void PreviewLegacyVehicle(UCirrovaVehicleComponent* LegacyComponent)
{
    const CirrovaAuthoring::FCirrovaLegacyImportPreview Preview =
        CirrovaAuthoring::PreviewLegacyVehicleImport(LegacyComponent);

    // 只读检查：此时没有目录/文件被创建，组件字段与已接受控制图未被修改。
    const FString Report = Preview.BuildReportText();
    for (const FString& Line : Report.Split(TEXT("\n")))
    {
        UE_LOG(LogTemp, Log, TEXT("%s"), *Line);
    }

    if (Preview.HasErrors())
    {
        // 候选存在 Error（例如 Import.ModuleParameterInvalid / Import.SourceMissing）
    }
    for (const FName& Key : Preview.UnmatchedKeys)
    {
        // 未匹配项：模块类型、视觉键、控制通道
    }
}
```

### 2.2 预览检查的内容

`PreviewLegacyVehicleImport` 读取组件以下内容（源码 `Source/Cirrova/Private/CirrovaAuthoring.cpp`）：

1. **定义基础字段**：复制 `RoleDeclarations`、`RoleProviderBindings`、`WheelConfigs`、`Axles`、`DriveLayout`；候选设置 `SchemaVersion = 1`、`ContractFamily = "Cirrova.Default"`、`ContractVersion = 1`、`Preset = Wheeled`。
2. **模块配置 / 已接受模块图**：
   - 若组件 `TrySaveModuleGraphJson` 返回可解析的已接受显式模块图，优先使用该图作为候选 `ModuleGraph`（`bUseModuleGraph = true`），条目状态 `ModuleGraph/Accepted/Converted`；解析失败报 `Import.AcceptedModuleGraphParseFailed`。
   - 否则由组件 `Modules` 列表转换为候选 `ModuleGraph`：
     - 缺少唯一正 `StableId` 的模块由候选分配新 ID 并报 `Import.ModuleStableIdAssigned`（Warning）。
     - 模块类型未注册时报 `Import.UnmatchedModuleType`（Warning），在报告中标为未匹配，**不加入候选模块图**，并计入 `UnmatchedKeys`。
     - 参数的每个键按模块参数 schema 校验：合法记 `ModuleParameter/Valid`，越界/非有限记 `ModuleParameter/Invalid` 并报 `Import.ModuleParameterInvalid`（Error），候选 `bCandidateValid` 变为 false；未覆写参数记 `Defaults`。T142 用 `ThrustN = -10` 验证该路径。
     - 模块 `TriggerChannel` 为命名通道时记 `Named`；缺失时生成 `LegacyTrigger.<StableId>` 并记 `Synthesized`，随后为每个通道创建控制源和到模块 `Trigger`（模块描述符端口 0 名称）的边。
     - 模块声明了 `Rotational1D`（机械轴）端口时记 `MechanicalPort/ManualWiringRequired` 并加入 `ManualFollowUps`：旧模块列表不携带锚点接线，需要在新模块图中手动连接宿主锚点。
3. **已接受控制图**：读取组件 `TrySaveControlGraphJson`；能解析则复制为候选 `ControlGraph`（`bUseControlGraph = true`，条目 `ControlGraph/Accepted/Converted`）；解析失败报 `Import.ControlGraphParseFailed`；无控制图记 `ControlGraph/None/Absent`。
4. **命名控制通道检查**：
   - 控制图 `TypeOutput` 节点的 `Channel` 与模块图控制源通道匹配：记 `MatchedControlGraph`；不匹配记 `UnmatchedControlGraph`、报 `Import.ControlChannelUnmatched`（Warning）并加入 `UnmatchedKeys`。
   - 无控制图时，旧命名通道作为模块触发源记 `NamedModuleTrigger`。
   - 模块触发源没有被控制图输出驱动时记 `NoControlGraphOutput`（由宿主输入/行为直接写入）。
5. **旧视觉键、骨骼与碰撞策略**：只读取组件 `GetVisualBindings()`，**不会**转换任意 Actor 蓝图层级、骨骼组件引用或生成表现资产。
   - `Wheel.<id>`：稳定 ID 命中候选轮配置则记 `MatchedWheel`，并尝试建立提供者 → 角色 → `VisualBinding[i]` 链；没有角色映射时报 `Import.RoleUnresolved` 并列入 `ManualFollowUps`。未命中记 `Unmatched`、报 `Import.UnmatchedVisualKey` 并加入 `UnmatchedKeys`。
   - `Module.<id>`：命中已转换候选模块记 `MatchedModule`，否则记 `Unmatched` 并报 `Import.UnmatchedVisualKey`。
   - 非 `Wheel.<id>` / `Module.<id>` 格式的旧视觉键记 `Unmatched` 并报 `Import.UnmatchedVisualKey`。
   - 视觉绑定带 `BoneName` 时，记 `Bone/PreservedOnInstance` 并加入 `ManualFollowUps`（定义资产不保存表现目标/骨骼引用）。
   - 每条视觉绑定都会记录碰撞策略 `CollisionPolicy/PreservedOnInstance`（描述碰撞模式与抑制启用模式）并加入 `ManualFollowUps`；旧绑定被禁用时额外记 `VisualBindingState/DisabledOnInstance`。
6. **角色链与字段可用性**：生成“提供者 → 已解析角色 → 消费者（`VisualBinding[i]:Wheel.<id>` 或 `RoleBinding`）”文本行，并给出该角色类型的字段可用性（如 `SteerAngle(度)`）。没有提供者映射的声明角色输出“字段不可用：无提供者映射”。
7. **差异报告**：输出 `SchemaVersion`、`Preset`、`DriveLayout`、`RoleDeclarations`、`RoleProviderBindings`、`WheelConfigs`、`Axles`、`Modules`（`Converted`）、`ControlChannels`（`Converted`）、`ControlGraph`（`Checked`）、`VisualBindings`（`NotPersistedInDefinition`）、`BoneReferences`/`CollisionPolicies`（`PreservedOnInstance`）、`Unmatched`（`Reported`）等条目。
8. **候选校验**：
   - 若 `bUseModuleGraph`，调用 `ValidateModuleGraphForHost(Candidate.ModuleGraph, GetStandardHostAnchors())`，与运行时 `FCirrovaModuleAssembly::Submit` 共用预览编译路径（含宿主锚点、模式、能力与参数）。
   - 把候选临时套用到瞬态 `UCirrovaVehicleDefinition` 并调用定义静态校验（`FCirrovaDefinitionCompiler::ValidateStatic`），将定义诊断合并进 `Preview.Diagnostics`。
   - `bCandidateValid = 无 Error 且（若使用模块图）模块图校验通过`。

### 2.3 `T142` 实测结果（只读预览与报告）

M7 证据中的 `T142` 使用夹具（`Source/CirrovaTests/Private/CirrovaTestScenarioAuthoring.cpp`）：

- 2 个轮配置（`StableId` 10/11）、2 个角色声明/提供者映射；
- 2 个共享命名通道 `ThrustChannel` 的 `Thruster` 模块、1 个未注册模块类型；
- 已接受控制图含 `ThrustChannel`（匹配）与 `UnusedChannel`（未匹配）；
- 4 个视觉绑定：`Wheel.10`（骨骼 `WheelFL_Bone` + `Suppress`）、`Module.20`（`Auto`）、`Wheel.999`（未匹配 + `GhostBone` + `None`）、`BadKey`（格式不匹配且禁用）。

实测指标与断言：

- `t142_items=20`、`t142_diag_count=4`、`t142_unmatched_keys=4`；
- 候选有效；候选模块图 2 模块 / 1 控制源 / 2 边；控制图 3 节点；
- 诊断包含 `Import.UnmatchedModuleType`、`Import.ControlChannelUnmatched`、`Import.UnmatchedVisualKey`；
- 差异报告包含 `Modules/ControlChannels/VisualBindings/BoneReferences/CollisionPolicies/Unmatched`；
- 报告文本包含 `WheelFL_Bone`、`GhostBone`、`Suppress`、`ThrustChannel`、`Wheel.10`、`FrontLeft`、`SteerAngle`、`度`、`Unmatched`、`VisualBinding[0]`，角色链行含“提供者 → 角色 → 字段”；
- **只读性**：预览后组件 `WheelConfigs`/`RoleDeclarations`/`RoleProviderBindings`/`Modules`/`VisualBindings` 数量与关键字段不变，`TrySaveControlGraphJson` 输出与预览前完全一致；输出目录尚不存在；没有创建任何目录或文件；
- 非法参数夹具（`ThrustN = -10`）产生 `ModuleParameter/Invalid` 与 `Import.ModuleParameterInvalid` Error，且 `bCandidateValid == false`。

### 2.4 如何审阅报告

建议按以下顺序阅读 `Preview.BuildReportText()`：

1. **诊断**：先看 Error（必须修复后才能成为候选），再看 Warning（未匹配项与人工跟进，不必然阻止候选有效，但需要确认处理方式）。
2. **转换条目**：核对 `Module` / `ModuleParameter` / `ControlChannel` / `ModuleGraph` / `ControlGraph` / `Wheel` / `VisualKey` / `Bone` / `CollisionPolicy` / `VisualBindingState` / `MechanicalPort` 的类别与状态。
3. **差异报告**：确认哪些字段是复制（`Copied`）、哪些是转换（`Converted`）、哪些**不会进入定义资产**（`VisualBindings: NotPersistedInDefinition`）而保留在实例侧（`PreservedOnInstance`）。
4. **提供者 → 已解析角色 → 消费者 / 字段可用性**：核对每个角色是否解析到正确稳定 ID，字段是否可用。
5. **未匹配项 `UnmatchedKeys`**：逐项决定——补注册模块类型/插件、修正轮或模块稳定 ID、修正/删除失效视觉绑定或通道，或确认其仅需保留在实例侧。
6. **需人工/实例侧处理 `ManualFollowUps`**：轴端口接线、骨骼名、碰撞策略、角色映射补充等；这些项不会由定义资产承载。

## 3. 第二步：显式另存

### 3.1 `SaveLegacyImportExplicit`

只有显式调用以下函数才创建目录并写出文件：

```cpp
bool SaveLegacyImportExplicit(
    const FCirrovaLegacyImportPreview& Preview,
    const FString& OutputDirectory,
    FString& OutCandidatePath,
    FString& OutReportPath,
    FString& OutError
);
```

行为（源码与 `T142` 实测）：

- `OutputDirectory` 为空时返回 false 并给出错误；否则创建目录（`MakeDirectory`）。
- 写出两个 UTF-8（无 BOM）文件：
  - `<OutputDirectory>/candidate.txt`：候选规范文本（`BuildCandidateCanonicalText`），包含 `cirrova_snapshot_v1` 标记、定义字段、`module_graph_begin` 模块图 JSON 与 `control_graph_begin` 控制图 JSON；
  - `<OutputDirectory>/report.txt`：完整预览报告（诊断、转换条目、差异报告、角色链与字段可用性、未匹配项、人工/实例侧处理项）。
- 返回 `OutCandidatePath` / `OutReportPath`；失败时返回 false 并填 `OutError`。
- `T142` 实测：调用前不存在输出目录/文件；调用后 `candidate.txt` 与 `report.txt` 存在且可读；内容包含 `cirrova_snapshot_v1`、`module_graph_begin`、`Thruster`、`control_graph_begin`、`WheelFL_Bone`、`Unmatched`、“差异报告”；原组件仍未被修改。测试输出位于 `Saved/CirrovaTests/ImportPreview_<guid>/`。

```cpp
FString CandidatePath;
FString ReportPath;
FString SaveError;
const FString OutputDir = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("CirrovaTests"), TEXT("LegacyImportPreview"));
if (!CirrovaAuthoring::SaveLegacyImportExplicit(
        Preview, OutputDir, CandidatePath, ReportPath, SaveError))
{
    UE_LOG(LogTemp, Warning, TEXT("显式另存失败：%s"), *SaveError);
}
```

### 3.2 编辑器显式保存路径

- `SCirrovaAuthoringPanel` 提供旧车只读预览/报告视图与显式另存按钮；`FCirrovaEditorGraphController::SavePreviewExplicit` 转发到 runtime 版本。
- `FCirrovaEditorGraphController::SaveDefinitionAssetExplicit(Snapshot, PackagePath, AssetName, OutObjectPath, OutError)`：显式另存为 `.uasset` 包。
- `FCirrovaEditorGraphController::SaveOpenedDefinitionExplicit(Definition, OutError)`：显式把当前会话快照应用到已打开定义并保存其包。
- M7 Editor 自测 Commandlet（`-run=CirrovaEditorAssetSelfTest -SelfTestPhase=Write|Reload|All -SelfTestRoot=<隔离根>`）在 `Saved/CirrovaTests/DefinitionAssetSelfTest_CrossProcess/Mount/` 下写出并跨独立进程重载了 `PersistDefinition.uasset`、`InvalidDefinition.uasset`、`OldDefinition.uasset`，并用 `IAssetTools::DuplicateAsset` 复制/保存/重载 `PersistDefinitionCopy.uasset`；**没有写入项目 `Content`，没有修改原车资产**。命名统一前的历史产物保留于 `Saved/CirrovaTests/M7EditorSelfTest_CrossProcess_R8/`（旧文件名 `M7PersistDefinition*.uasset` 等，仅作历史留存）。

> 候选不会自动提升为资产或改名/覆盖现有内容。候选写出位置由调用方显式给出的 `OutputDirectory` 决定；`.uasset` 写出只发生在显式保存动作。编辑器按钮点击链路与 Content Browser 交互未在真实 GUI 中验证（§6）。

### 3.3 把候选显式应用到定义对象

预览与另存都不修改定义资产；以下操作才会写入对象：

```cpp
#include "CirrovaAuthoring.h"
#include "CirrovaVehicleDefinition.h"

void ApplyPreviewToNewDefinition(const CirrovaAuthoring::FCirrovaLegacyImportPreview& Preview, UObject* Outer)
{
    // 需要先迁移旧版本时：显式迁移副本，不隐式修改 Preview.Candidate
    CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot = Preview.Candidate;
    CirrovaAuthoring::MigrateSnapshotToCurrent(Snapshot);

    UCirrovaVehicleDefinition* Definition = NewObject<UCirrovaVehicleDefinition>(Outer);
    CirrovaAuthoring::ApplySnapshotToDefinition(Snapshot, Definition);
    // 此时仅修改内存对象；保存 .uasset 需要编辑器显式保存动作。
}
```

蓝图/会话侧：

- `UCirrovaAuthoringLibrary::MigrateDefinitionCopy(Definition, OutReport)`：创建迁移后的**瞬态定义副本**，不直接修改输入资产。
- `UCirrovaAuthoringSessionObject::InitializeFromSnapshotJson` / `GetSnapshotJson` / `ApplyToDefinition`：用于规范 JSON 往返与显式应用到定义；`ApplyToDefinition` 不隐式保存资产。
- `CirrovaAuthoring::SerializeSnapshotToJson` / `DeserializeSnapshotFromJson`：完整规范快照 JSON 往返（`T144` 验证保存/读回后角色、提供者、轮配置、模块图/控制图与哈希无漂移，重载后再次 `ValidateSnapshotForCook` 通过）。

## 4. 第三步：Cook 前校验与版本迁移

### 4.1 入口与输入

| 入口 | 说明 |
| :--- | :--- |
| `CirrovaAuthoring::ValidateSnapshotForCook(const FCirrovaPreCookInput& Input)` | 对规范快照执行完整 Cook 前校验。 |
| `CirrovaAuthoring::ValidateDefinitionForCook(const UCirrovaVehicleDefinition* Definition, const TArray<FString>& BehaviorClassPaths = {}, const TArray<FSoftObjectPath>& SoftReferences = {})` | 捕获定义快照并转调 `ValidateSnapshotForCook`；定义资产为空时报 `Cook.DefinitionNull`。 |
| `UCirrovaAuthoringLibrary::BuildCookValidationReport(Definition, BehaviorClassPaths, SoftReferences, bOutPassed)` | 蓝图函数库文本报告入口。 |
| `CirrovaAuthoring::MigrateSnapshotToCurrent(FCirrovaAuthoringSnapshot& InOutSnapshot, TArray<FCirrovaAuthoringDiagnostic>* OutDiagnostics = nullptr)` | 显式迁移调用方提供的副本；**不隐式修改资产或输入**。 |
| `UCirrovaVehicleDefinitionValidator`（`CirrovaEditor`） | `UEditorValidatorBase`：`CanValidateAsset_Implementation` 仅匹配 `UCirrovaVehicleDefinition`；`ValidateLoadedAsset_Implementation` 以空行为类/软引用列表调用 `ValidateDefinitionForCook` 并写入 `FDataValidationContext`。 |

`FCirrovaPreCookInput` 字段：

| 字段 | 说明 |
| :--- | :--- |
| `Snapshot` | 待校验的 `FCirrovaAuthoringSnapshot`。 |
| `AssetPath` | 诊断路径定位。 |
| `BehaviorClassPaths` | 行为类路径（如 `/Script/CoreUObject.Object`、项目/插件行为类路径）；仅显式 API 输入。 |
| `SoftReferences` | 软引用资产/类路径；仅显式 API 输入。 |
| `ExtraSerializedJson` | 额外序列化 JSON 文本的禁用标记扫描。 |

返回 `FCirrovaPreCookReport`：`bPassed`、`bMigrationRequired`、`CanonicalHash`（规范哈希）、`CheckedCategories`、`Diagnostics`、`Describe()`。

### 4.2 校验类别与实际覆盖范围

`ValidateSnapshotForCook` 依次检查以下 8 类（`T143` 实测全部出现在 `CheckedCategories`）：

| 类别 | 检查内容 |
| :--- | :--- |
| `Version` | 快照 Schema/Contract 版本与模块 `TypeVersion`；旧版本警告并要求显式迁移，未来版本报错并拒绝迁移预览。 |
| `ModuleTypes` | 模块图引用的模块类型是否已在 `FCirrovaModuleRegistry` 注册（含插件/项目扩展类型）；缺失报 `Cook.MissingModuleType`（带节点 ID 与建议动作）；已注册则按 schema 校验参数，非法报 `Cook.ModuleParameterInvalid`。 |
| `ModuleGraph` | 与运行时共用的 `ValidateModuleGraphForHost` 预览编译（含宿主锚点、端口/模式/能力/参数）；失败产生对应图诊断或 `Cook.ModuleGraphCompileFailed`。 |
| `ControlGraph` | `FCirrovaControlGraphDocument::Validate`（`Cook.ControlGraphInvalid`）与 `FCirrovaControlGraph::Compile`（`Cook.ControlGraphCompileFailed`，含反馈环必须经过 `Delay`/`Memory`）。 |
| `Definition` | 把快照套用到瞬态 `UCirrovaVehicleDefinition` 并执行定义静态校验（角色/提供者/轮/轴/驱动布局/模块图与控制图结构等，诊断码如 `Definition.*`）。 |
| `BehaviorClasses` | 对每个 `BehaviorClassPaths` 调用 `LoadObject<UClass>`；空路径或无法加载报 `Cook.MissingBehaviorClass`；非 `UObject` 类报 `Cook.InvalidBehaviorClass`。 |
| `SoftReferences` | 对每个 `SoftReferences` 校验路径有效（空/非法报 `Cook.InvalidSoftReference`）并解析/加载（失败报 `Cook.MissingSoftReference`）。 |
| `SerializationGuard` | 对模块图 JSON、控制图 JSON、规范快照文本与 `ExtraSerializedJson` 调用 `ScanForbiddenRuntimeReferences`；扫描定义类的反射字段 `FindForbiddenSerializedProperties`；发现禁止的 PT/运行时/编辑器图节点标记报 `Cook.ForbiddenRuntimeReference` 或 `Cook.ForbiddenRuntimeProperty`。 |

`T143` 实测（`Source/CirrovaTests/Private/CirrovaTestScenarioAuthoring.cpp`）：

- 有效夹具通过校验，8 个类别齐全，规范哈希非零；复制快照与规范序列化/模块图 JSON 往返后哈希与校验结果一致。
- 缺失插件模块类型：`Cook.MissingModuleType`（节点 10，带建议动作）。
- 缺失行为类：`Cook.MissingBehaviorClass`；缺失/非法软引用：`Cook.MissingSoftReference` / `Cook.InvalidSoftReference`。
- 旧版本（`SchemaVersion = 0`、`ContractVersion = 0`、模块 `TypeVersion = 0`）：报 `Cook.MigrationRequired`（Warning）且 `bMigrationRequired = true`，并给出可迁移预览 `Cook.MigrationPreviewOk`（Info）；原输入未被隐式修改。显式 `MigrateSnapshotToCurrent` 后版本变为 `1`/`1`/`CirrovaModuleGraph::EffectorTypeVersion`，再次校验通过且不再要求迁移。
- 未来版本（`SchemaVersion = 9`、模块 `TypeVersion = 99`）：`Cook.VersionUnsupported` / `Cook.ModuleVersionUnsupported`，迁移失败。
- 非法控制图：`Cook.ControlGraphInvalid` 或 `Cook.ControlGraphCompileFailed`。
- 序列化守卫：字符串 `module_plan`、`EdGraphNode`、`ExtraSerializedJson` 中的 `FCirrovaModulePlan` 均触发 `Cook.ForbiddenRuntimeReference`；干净 JSON 不误报；`UCirrovaVehicleDefinition` 与 `FCirrovaModuleGraphDocument` 的属性扫描无禁用字段。
- 定义入口：`ValidateDefinitionForCook` 通过；传入不存在的 `/Script/Missing.MissingBehavior` 时报 `Cook.MissingBehaviorClass`。

### 4.3 自动校验器覆盖边界（M7 证据明确记录）

`UCirrovaVehicleDefinitionValidator` 由引擎 `UEditorValidatorSubsystem::ValidateAssetsWithSettings` 自动发现并运行（M7 自测 Commandlet 实测：`requested=3 checked=3 valid=2 invalid=1 warnings=1`，`Results.ValidatorStatistics` 含 `UCirrovaVehicleDefinitionValidator` 且 `AssetsValidated=3`，与直接调用校验器结果一致）。

但自动资产路径**只覆盖**：

- `Version`、`ModuleTypes`、`ModuleGraph`、`ControlGraph`、`Definition`、`SerializationGuard`，以及迁移/禁用标记类检查。

**不覆盖**：

- `BehaviorClasses` 与 `SoftReferences`。原因：`UCirrovaVehicleDefinition` 按设计不保存行为类路径或软引用，自动校验器无法从定义资产推断这些输入，也不会猜测或伪造路径；这两类检查只通过 `ValidateDefinitionForCook`（或 `ValidateSnapshotForCook`）的显式输入参数进行（`T143` 已验证显式输入路径）。

### 4.4 版本迁移

- 校验只对**副本**做迁移预览：`ValidateSnapshotForCook` 内部复制 `Input.Snapshot`，对副本调用 `MigrateSnapshotToCurrent`；原输入不被修改（`T143` 断言旧输入三个版本字段保持 0）。
- 旧版本（Schema/Contract 或模块 TypeVersion 低于当前）产生 `Cook.MigrationRequired` Warning 并标记 `bMigrationRequired`；若副本可迁移，再给出 `Cook.MigrationPreviewOk` Info。
- 显式迁移：`CirrovaAuthoring::MigrateSnapshotToCurrent(Snapshot, &OutDiagnostics)` 会将 Schema/Contract 迁移到 `1`、模块 `TypeVersion` 迁移到 `CirrovaModuleGraph::EffectorTypeVersion`，并产生 `Cook.MigrationApplied` Info 诊断；控制图 Schema 高于当前支持版本报 `Cook.ControlGraphVersionUnsupported`；未来版本无法回退，迁移返回 false。
- 迁移后需要重新显式保存定义/规范数据；`Cook.MigrationRequired` 不会在 Cook 期间自动修复内容。
- 规范数据持久化：`T144` 用 `SerializeSnapshotToJson` 写文件、`DeserializeSnapshotFromJson` 读回，重载前后规范哈希一致（`5864259026634734460`，`5085` 字节），角色/提供者/轮配置/模块图/控制图无漂移；重新应用为定义对象后哈希仍一致并通过 `ValidateSnapshotForCook`。

## 5. 第四步：应用到实例、兼容旧路径与回退

### 5.1 在实例上应用定义

导入候选应用为定义对象后，还需在每个 Actor 的 `UCirrovaVehicleComponent` 上提供资产引用与**每实例安装绑定**（定义资产不保存组件或安装几何）。完整字段说明与安装源格式见[开发者快速开始](DeveloperQuickStart.md)步骤 2；最小流程：

```cpp
// 1) 设置四轮安装绑定（示例：显式底盘局部 cm）
// 2) 可先静态校验（不修改运行中车辆）
TArray<FCirrovaDefinitionDiagnostic> ValidateDiags = VehicleComponent->ValidateVehicleDefinition(Definition);

// 3) 显式应用
TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
if (VehicleComponent->TryApplyVehicleDefinition(Definition, ApplyDiags))
{
    // 4) 检查角色读数、观测、GT 计划与诊断
}
else
{
    // 失败保留原运行中车辆与旧配置
}
```

应用规则：

- **安装位姿在应用时采样并冻结**为底盘局部；之后修改场景组件位置或 Socket 不自动生效，需再次显式应用（`T118` 验证冻结采样与单侧重新应用）。
- 资产模式下 `RoleProviderBindings` 作为实例覆盖；有效绑定来源可经 `TryGetEffectiveRoleBinding` 查询（`AssetDefault` / `InstanceOverride`）。
- 资产模式下 `TrySetModules` / `TrySetModuleGraph` / `TrySetControlGraph` 被拒绝且状态不变（`T117`/`T119`）；模块图/控制图应在定义资产中配置后整体应用。
- 运行中应用失败不改变车辆；`TryClearVehicleDefinition` 清除后恢复到应用前的旧配置（`T117`/`T118`）。

### 5.2 旧路径兼容与回退

- **不设置资产**：`VehicleDefinition == nullptr` 时旧 `WheelConfigs`、`Modules`、已接受模块图/控制图与 `VisualBindings` 继续生效；M0 基线 `T114` 持续通过，回归中无自动资产生成或 `StableId` 改写。
- **移除资产/清除定义**：`TryClearVehicleDefinition(OutDiagnostics)` 移除定义并恢复应用前捕获的旧组件配置快照（轮配置、旧角色声明/映射、模块列表、已接受模块图/控制图状态、设置哈希），旧路径重新可用；重复清除幂等；清除失败保留当前定义与车辆（源码与 `T117`/`T118`/`T119` 证据）。
- **直接移除引用**：若从未调用 `TryApplyVehicleDefinition`，把 `VehicleDefinition` 设为 `nullptr`（或在 BeginPlay 前不设置）即走旧路径；已在运行中应用过的组件建议用 `TryClearVehicleDefinition` 取得明确诊断并确保旧配置恢复。
- **实例侧保留项**：旧视觉绑定、骨骼名、碰撞策略没有写入定义资产（差异报告标注 `VisualBindings: NotPersistedInDefinition`、`BoneReferences`/`CollisionPolicies: PreservedOnInstance`）；它们在原组件/ Actor 上继续存在，切换回旧路径不需要重建这些引用。注意资产模式使用新的 `PresentationBindings` 时，旧 `VisualBindings` 的碰撞抑制仍由原路径维护（`T120`/`T121`）。
- **失败隔离**：定义校验/应用/ControlGraph 编译失败保留旧计划与旧车辆状态；`T118` 验证单侧安装缺失只影响该实例，另一实例继续使用资产；`T119` 验证清除定义后 `TrySaveModuleGraphJson` 等旧行为恢复。

### 5.3 常见诊断码与处理建议

#### 导入预览诊断（`Import.*`）

| 诊断码 | 严重度 | 触发条件 | 处理建议 |
| :--- | :--- | :--- | :--- |
| `Import.SourceMissing` | Error | 传入的旧车组件为空 | 确认选中了带 `UCirrovaVehicleComponent` 的 Actor。 |
| `Import.AcceptedModuleGraphParseFailed` | Warning | 组件已接受模块图 JSON 解析失败 | 检查组件模块图来源；回退到 `Modules` 列表转换，或先修复已接受图。 |
| `Import.ModuleStableIdAssigned` | Warning | 旧模块缺少唯一正 `StableId`，候选分配了新 ID | 核对报告中的新 ID 与视觉绑定 `Module.<id>` 是否仍对应；必要时在旧配置中显式设置稳定 ID 后重新预览。 |
| `Import.UnmatchedModuleType` | Warning | 模块 `TypeId` 未在 `FCirrovaModuleRegistry` 注册 | 启用提供该类型的插件/模块，或注册扩展类型；否则该模块被跳过并列入未匹配项，需在候选/定义中手动替换或移除，并同步处理相关 `Module.<id>` 视觉键。 |
| `Import.ModuleParameterInvalid` | Error | 模块参数不符合 schema（未知键、非有限、越界） | 修正旧模块参数或改用默认值后重新预览；候选会保持 `bCandidateValid == false`。 |
| `Import.ControlGraphParseFailed` | Warning | 已接受控制图 JSON 解析失败 | 修复控制图文档；否则候选可能不含控制图。 |
| `Import.ControlChannelUnmatched` | Warning | 控制图 `Output` 节点的 `Channel` 没有匹配的模块图控制源 | 补对应控制源/模块触发通道，或删除失效控制输出；该通道列入 `UnmatchedKeys`。 |
| `Import.RoleUnresolved` | Warning | `Wheel.<id>` 视觉键对应的轮提供者没有角色映射 | 为该轮补充角色声明与提供者映射（`RoleDeclarations`/`RoleProviderBindings`），或确认该视觉绑定不再需要角色。 |
| `Import.UnmatchedVisualKey` | Warning | 视觉键未匹配轮/模块，或不是 `Wheel.<id>`/`Module.<id>` 格式 | 核对稳定 ID；失效/格式不符的旧视觉键会保留在实例侧报告，不会进入定义资产。 |

#### Cook 前校验与迁移诊断（`Cook.*`）

| 诊断码 | 严重度 | 触发条件 | 处理建议 |
| :--- | :--- | :--- | :--- |
| `Cook.DefinitionNull` | Error | `ValidateDefinitionForCook` 收到空定义 | 检查资产引用。 |
| `Cook.VersionUnsupported` | Error | 定义 `SchemaVersion`/`ContractVersion` 高于当前支持值 | 升级插件，或移除/修正不支持的版本字段。 |
| `Cook.ModuleVersionUnsupported` | Error | 模块 `TypeVersion` 高于当前支持值 | 升级插件或迁移模块版本。 |
| `Cook.ControlGraphVersionUnsupported` | Error | 控制图 Schema 版本高于当前支持值 | 升级插件或重新生成控制图。 |
| `Cook.MigrationRequired` | Warning | 规范数据版本偏旧 | 调用 `MigrateSnapshotToCurrent`（或蓝图 `MigrateDefinitionCopy`）后重新显式保存并再次校验。 |
| `Cook.MigrationPreviewOk` | Info | 旧版本副本可迁移；原输入未被修改 | 按上一条执行显式迁移。 |
| `Cook.MigrationApplied` | Info | 显式迁移已更新版本字段 | 重新校验并保存副本。 |
| `Cook.MissingModuleType` | Error | 模块图引用未注册类型（节点 ID 见诊断） | 启用插件/注册模块类型，或替换/移除该模块并修正图边。 |
| `Cook.ModuleParameterInvalid` | Error | 模块参数不符合 schema | 修正参数或使用默认值。 |
| `Cook.ModuleGraphCompileFailed` | Error | 模块图预览编译失败且无更细图诊断 | 使用 `ValidateModuleGraphForHost`/连接建议定位模式、锚点、能力或接线问题。 |
| `Cook.ControlGraphInvalid` / `Cook.ControlGraphCompileFailed` | Error | 控制图文档校验或编译失败（如反馈环缺少 `Delay`/`Memory`） | 修正控制图节点/边/参数或使用合法反馈节点。 |
| `Cook.MissingBehaviorClass` / `Cook.InvalidBehaviorClass` | Error | 显式输入的行为类无法加载或不是 `UObject` 类 | 修正行为类路径、启用对应插件/模块；注意自动资产校验不检查此类。 |
| `Cook.MissingSoftReference` / `Cook.InvalidSoftReference` | Error | 显式输入的软引用无法解析/加载，或路径非法/为空 | 修正资产路径、启用依赖插件并确认 Cook 目录；注意自动资产校验不检查此类。 |
| `Cook.ForbiddenRuntimeReference` | Error | 序列化文本含 `module_plan`、`EdGraphNode`、`FCirrovaModulePlan` 等禁用标记 | 移除残留运行时/编辑器图节点序列化数据，只保存稳定 ID/规范文档。 |
| `Cook.ForbiddenRuntimeProperty` | Error | 定义 USTRUCT 反射属性包含禁止的 PT 指针/编辑器图节点类型 | 改为稳定 ID/软引用。 |

#### 定义、安装与角色诊断（应用阶段）

| 诊断码 | 处理建议 |
| :--- | :--- |
| `Definition.DuplicateRoleDeclaration` / `Definition.RoleUnbound` / `Definition.ProviderBindingWithoutDeclaration` / `Definition.DuplicateProviderBinding` | 去重角色/提供者，确保每个角色都有有效提供者映射。 |
| `Definition.ProviderStableIdInvalid` / `Definition.WheelStableIdInvalid` / `Definition.DuplicateWheelStableId` | 提供者稳定 ID 必须为非负且对应轮配置；轮配置 `StableId` 允许 `-1`（按索引）或非负唯一生效 ID；非法/重复值拒绝（不会收窄或猜测）。 |
| `Definition.WheelConfigInvalid` / `Definition.WheelConfigsEmpty` / `Definition.AxleConfigInvalid` / `Definition.ModuleGraphInvalid` / `Definition.ControlGraphInvalid` | 按诊断消息修正轮/轴/图文档。 |
| `Mount.BindingMissing` / `Mount.DuplicateBinding` | 每个角色提供恰好一个安装绑定。 |
| `Mount.SocketMissing` / `Mount.SocketAmbiguous` / `Mount.SourceMissing` / `Mount.WrongOwner` | 显式指定安装源组件/Socket 或改用显式局部安装；多候选不会自动取第一个。 |
| `Mount.SpaceMismatch` / `Mount.InvalidTransform` | 使用 `ChassisLocal` 与有限位姿数值。 |
| `Role.DuplicateDeclaration` / `Role.DuplicateBinding` / `Role.Unbound` / `Role.ProviderUnavailable` / `Role.InvalidName` | 修正角色表/有效映射；角色未声明或提供者不可用时查询返回 `RoleNotDeclared`/`Unbound`/`ProviderUnavailable`。 |

> 所有 `FCirrovaDefinitionDiagnostic` 均带 `Severity`、`Code`、`AssetPath`、`RoleName`、`ProviderKind`、`ProviderStableId`、`FieldName`、`Expected`、`Actual`、`SuggestedAction`、`Message`，可直接用于定位。编写层诊断（`FCirrovaAuthoringDiagnostic`）额外提供 `NodeId`/`EdgeId`/`PortName`/`ChannelName` 与 `ToText()`。

## 6. 迁移后验证清单与已知未验证项

### 6.1 建议验证清单（对应已有自动化证据）

- [ ] 预览只读：调用 `PreviewLegacyVehicleImport` 前后组件字段与已接受控制图 JSON 无变化，输出目录不存在、无文件写出（`T142`）。
- [ ] 候选有效且无 Error：`Preview.HasErrors() == false`；若有 `Import.ModuleParameterInvalid` 必须先修正。
- [ ] 已审阅 `Items` / `Diff` / `RoleLinkLines` / `UnmatchedKeys` / `ManualFollowUps`：未注册模块类型、未匹配视觉键/控制通道、骨骼/碰撞策略与轴端口人工项都有明确处理决定（`T142` 报告项与实测）。
- [ ] 显式另存：仅在调用 `SaveLegacyImportExplicit` 后产生 `candidate.txt` 与 `report.txt`，内容含 `cirrova_snapshot_v1` 与模块图/控制图 JSON（`T142`）。
- [ ] 候选应用：仅显式 `ApplySnapshotToDefinition`（或会话 `ApplyToDefinition`）后才修改定义对象；需要时显式 `MigrateSnapshotToCurrent`。
- [ ] Cook 前校验：`ValidateDefinitionForCook` / `ValidateSnapshotForCook` 通过（`bPassed == true`、`bMigrationRequired == false`），`CheckedCategories` 含 8 个类别；若使用行为类/软引用，通过显式参数传入并确认对应错误码（`T143`）。
- [ ] 自动校验器：在编辑器 DataValidation/Cook 前对定义资产运行 `UCirrovaVehicleDefinitionValidator`；自动路径只覆盖 `Version/ModuleTypes/ModuleGraph/ControlGraph/Definition/SerializationGuard`（`T143` + M7 Editor 自测 Commandlet 的无头 `ValidateAssetsWithSettings` 已验证自动发现与有效/无效/旧版本结果）。
- [ ] 规范持久化：如使用 JSON 规范数据文件，`SerializeSnapshotToJson`/`DeserializeSnapshotFromJson` 或规范哈希前后一致；重载后再次 Cook 校验通过（`T144`）。
- [ ] 实例应用：每个目标 Actor 提供 `RoleMountBindings`（显式/ Socket / Component），`TryApplyVehicleDefinition` 返回 true 且 `GetDefinitionDiagnostics` 无 Error；错误安装源会返回 `Mount.*` 且不改变运行中车辆（`T117`–`T119`）。
- [ ] 角色与观测：`ResolveWheelRole`/`ReadWheelRoleRaw` 与原始轮态一致；`TryGetObservationSample`/`TryGetModuleOutputValue` 带有效位；`GetRoleDiagnostics`/`GetTopologyDiagnostics` 无 Error（`T115`/`T122`–`T130`）。
- [ ] 行为与表现：如配置了流程行为模板/表现绑定，确认 `SetGameplayBehaviorTemplates`/`SetPresentationBindings` 后诊断无 Error；关闭表现（`SetPresentationEnabled(false)`）不改变物理与玩法结果（`T132`/`T139`）。
- [ ] 旧路径回归：清除定义或对未应用定义的车运行基线；`TryClearVehicleDefinition` 后旧配置/哈希恢复、旧角色映射有效（`T117`–`T119`），且 `T114` 旧车基线保持通过。
- [ ] 隔离原则：迁移试验使用隔离 Actor/夹具或副本；不修改 `BP_CirrovaCar` 与项目 `Content`（M7 各证据均遵守）。

### 6.2 已知未验证项（M7 证据如实记录，不得写成已验证）

- **真实编辑器 UI 交互未验证**：`SCirrovaAuthoringPanel` 的旧车预览视图、报告文本区域、显式另存按钮、定义资产保存/另存为按钮已实现并随 Editor 目标编译，但无头 `-game`/`-nullrhi` 环境无法点击；未验证 Slate 布局/字体排版/滚动/选中/键盘快捷键真实表现；从真实编辑器选中 Actor 组件并执行 `ResolveLegacyComponent` 的选择逻辑未验证。
- **`.uasset` 保存/重载范围**：M7 Editor 自测 Commandlet 在两个独立 `UnrealEditor-Cmd.exe` 进程（Write → Reload）中写出了隔离目录下的 `.uasset` 并重载比对哈希/图/校验结果（Write 19 项 PASS、Reload 35 项 PASS；跨进程重载有效资产哈希 `477719307466419171` 一致），并用 `IAssetTools::DuplicateAsset` 复制保存重载副本；但**未验证**完整 Unreal 项目（带 GUI）关闭并重新打开、Content Browser 中真实资产点击保存/重开、资产重定向、打包后引用；`SaveDefinitionAssetExplicit` 未在编辑器 UI 中执行。两个独立进程重载不等同于完整项目 GUI 重开。
- **Cook / 打包 / Shipping 运行未验证**：已通过 `UEditorValidatorSubsystem::ValidateAssetsWithSettings` 实测自动发现并运行 `UCirrovaVehicleDefinitionValidator`；但真实 Cook commandlet（`-run=Cook` / DataValidation commandlet）、DataValidation 编辑器面板手动触发、打包后的 Development Game/Shipping 可执行文件运行均未执行。Game/Shipping 目标编译成功且日志无 `CirrovaEditor`/`UnrealEd`/`DataValidation` 仅证明编译/链接期边界。
- **校验器覆盖边界**：自动资产校验路径不覆盖 `BehaviorClasses` 与 `SoftReferences`（定义资产不保存这两类输入）；它们只通过 `ValidateDefinitionForCook`/`ValidateSnapshotForCook` 的显式输入验证（`T143`）。
- **旧车导入范围**：检查的是 `UCirrovaVehicleComponent` 属性中的旧视觉键/骨骼/碰撞策略/命名控制通道/模块参数/已接受控制图；**不转换**任意 Actor 蓝图层级或骨骼组件引用，**不自动生成**表现/骨骼资产，**不自动提升**候选为定义资产；旧未注册模块类型被跳过并列为未匹配项；骨骼/碰撞策略/视觉键以报告与实例侧人工跟进项形式保留（`T142`）。
- **蓝图函数库调用**：`UCirrovaAuthoringLibrary` 与 `UCirrovaAuthoringSessionObject` 已通过 UHT/编译，`T141` 由 C++ 直接调用验证其委托到 Runtime `FCirrovaAuthoringSession`；未在蓝图图表 VM 中实际连线调用 UFUNCTION。
- **控制图编辑与角色重命名范围**：编辑会话支持模块图创建/删除/复制粘贴/撤销重做/重连/角色重命名；控制图文档随规范快照序列化/校验/迁移，但没有独立控制图节点编辑命令；角色重命名只更新定义的角色声明与提供者映射，不修改实例 `VisualBindings`/表现绑定或旧组件字符串。
- **表现与真实输出**：无头运行下音频参数/自定义目标只验证样本值与绑定计划诊断，未验证真实声波、渲染外观与资产绑定；旧车迁移不自动创建这些资产。
- **M8 与网络/多人**：网络协议、权威区间确认、跨端重演/加入进行中的游戏与打包后性能/多车预算仍未验证（见 [M8 证据](../Plans/API-Ergonomics-M8-Evidence.md) 的未验证边界；**仅 M8 条目 2 保持未勾选，条目 3 已勾选**）；单进程无头下已补充 `T145`（修订/幂等）、`T146`（加入运行中车辆/跨修订重连）与 `T151`（`FCirrovaPumpTankOwner` 版本化快照保存/恢复、严格校验与恢复后幂等；不含网络协议/序列化格式扩展）验证。M6 泵/水箱账本 `SetNetworkSettlementEnabled(true)` 当前显式拒绝并说明原因。M7 的规范快照哈希、Cook 校验与 `T142`–`T144` 可作为后续打包/CI/协议版本基线，但本文档不宣称已交付稳定版。
- **非 Win64 平台**：所有构建与测试均在 UE 5.9 Win64 上进行，未验证其他平台。

> 按[实施方案](../Plans/API-Ergonomics.md) §6 M8 的要求，后续仍需在真实编辑器执行：从 Content Browser 用工厂创建 `UCirrovaVehicleDefinition`、打开面板完成编辑/预览/显式另存、手动触发 DataValidation 面板、Cook 与打包后的 Development Game/Shipping 运行，以及完整项目 GUI 关闭重开验收。M7 已实现并验证的共享校验、检查文本、`ValidateDefinitionForCook` 报告、两阶段 Editor 自测 Commandlet 与规范快照哈希可直接复用。
