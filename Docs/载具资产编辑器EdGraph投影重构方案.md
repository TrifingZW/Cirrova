# 载具资产编辑器 EdGraph 投影重构方案

> 状态：已实施（v1，2026-12-31）。
> 范围：仅 `CirrovaEditor` 编辑器层的图视图；不改动 `CirrovaContainer`、`Cirrova` 运行时、`CirrovaModules` 与模块图数据模型。
> 相关：[载具资产编辑器 UI 原生重构方案](载具资产编辑器UI原生重构方案.md) · [载具资产与编辑器重构方案](载具资产编辑器重构方案.md) · [模块形态规范](模块形态规范.md)

## 一、目标

把载具资产编辑器里自绘的图编辑画布替换为 UE 官方图编辑框架（EdGraph + `SGraphEditor`），让图成为 `FCirrovaModuleGraphDocument` 的**编辑器投影**：

- 模块图文档仍是唯一数据源；EdGraph 对象是 Transient 的编辑器表示，不写入资产。
- 编辑图仍然全部走 `FCirrovaEditorController` / `FCirrovaAuthoringSession` 的事务、校验与撤销栈。
- 保留节点库、图大纲、检查器、编译结果、输入契约面板与运行时行为。
- 使用官方能力：`UEdGraph`、`UEdGraphNode`、`UEdGraphPin`、`UEdGraphSchema`、`SGraphEditor`、`SGraphEditorActionMenu`、`FGraphEditorDragDropAction`、`FConnectionDrawingPolicy`。

非目标：不把载具资产改成 `UBlueprint`；不引入 EdGraph 持久化；不改模块图 schema；不迁移资产注册方式（`UAssetDefinition` 属另一条独立路线）。

## 二、重构前现状（历史）

- 数据：`UCirrovaVehicleDefinition` 持有 `FCirrovaModuleGraphDocument`（Sources / Modules / Edges）、`ModuleNodeOverrides`、`InputContract`、`EditorData`。
- 控制：`FCirrovaEditorController` 持有 `FCirrovaAuthoringSession`、选择（`ModuleNode` / `SourceNode` / `ModuleEdge`）、`FCirrovaGraphLayout`（纯 C++ 几何与工具提示）、视图状态与节点位置。
- 视图：图区为自绘画布（自绘节点、边、端口、网格、拖放、右键搜索菜单、连接建议），另有自写工具栏、空状态卡片与临时消息浮层。
- 拖放：`FCirrovaPaletteDragDropOp`（普通 `FDragDropOperation`），画布自行 `OnDrop` 处理。
- 其他面板只依赖控制器选择与快照，不依赖画布。

## 三、当前架构

```text
FCirrovaModuleGraphDocument（唯一数据源）
        │ CaptureDefinitionSnapshot / ValidateAll / RebuildLayout（节点级定义覆盖优先解析）
        ▼
FCirrovaAuthoringSnapshot + FCirrovaDefinitionEditorValidation + FCirrovaGraphLayout
        │ RebuildFromController（Transient，节点销毁重建，延迟到下一次计时器刷新）
        ▼
UCirrovaModuleGraphEdGraph（UEdGraph）
  ├─ UCirrovaModuleGraphNode（UEdGraphNode；模块节点 / 输入源节点；双向端口双引脚）
  └─ UCirrovaModuleGraphSchema（UEdGraphSchema；校验、连接、断开、菜单、引脚配色、连线策略）
        │ SGraphEditor（官方图编辑控件）+ SGraphEditorActionMenu（原生创建菜单）
        ▼
SCirrovaGraphArea（选择同步、位置/视图同步、原生通知；无自建工具栏/空状态卡片/临时消息）
        │ 所有编辑
        ▼
FCirrovaEditorController → FCirrovaAuthoringSession → 事务 → ApplySnapshotToDefinition
```

### 3.1 投影层类

| 类 | 职责 |
| :--- | :--- |
| `UCirrovaModuleGraphEdGraph : UEdGraph` | Transient 投影图；持有控制器裸指针（生命周期由控制器/编辑器保证）；`RebuildFromController()` 从快照/布局重建节点、引脚与连线（见 3.2）；按引脚对查边 ID；转发消息到图区（`NotifyMessage` → 原生通知）。 |
| `UCirrovaModuleGraphNode : UEdGraphNode` | 模块节点与输入源节点共用一个类（`bIsSource` 区分）；保存 `StableId`、`TypeId`、`Channel`、`bEnabled`、`bDimmed`、`Title`、`Subtitle`、`TooltipText`、`HeaderColor` 与端口描述 `TArray<FCirrovaGraphPinModel>`（名称、域、方向、双向、容量、已用连接、已连接、标签、提示）。实现 `AllocateDefaultPins`、`GetNodeTitle`（含副标题 FullTitle）、`GetNodeTitleColor`、`GetNodeTitleTextColor`、`GetNodeBodyTintColor`、`GetTooltipText`、`GetPinHoverText`。 |
| `UCirrovaModuleGraphSchema : UEdGraphSchema` | 引脚类型颜色（按物理域）；`GetGraphContextActions` 按输入契约与模块目录生成 `FCirrovaCreateSourceAction`/`FCirrovaCreateModuleAction`；`CanCreateConnection` 复用 `Controller->GetConnectionSuggestions` 并给出中文原因；`TryCreateConnection` 走控制器创建连接或替换现有边；`BreakPinLinks` / `BreakSinglePinLink` 按引脚对查边并调用 `Controller->DeleteEdge`；节点/引脚上下文菜单（`UToolMenu`）；`CreateConnectionDrawingPolicy` 返回域配色连线策略；隐藏默认值编辑。 |
| `FCirrovaModuleGraphConnectionDrawingPolicy : FConnectionDrawingPolicy` | 连线按域着色；选中边高亮；错误边标红；禁用端点淡化。 |
| `FCirrovaCreateSourceAction` / `FCirrovaCreateModuleAction`（`CirrovaModuleGraphActions.h/.cpp`） | `FEdGraphSchemaAction` 子类；`PerformAction` 调用控制器创建输入源/模块，在拖出引脚时尝试自动连接；由原生 `SGraphEditorActionMenu` 与 `GetGraphContextActions` 驱动。 |

### 3.2 数据与同步

- **重建（节点销毁重建）**：`UCirrovaModuleGraphEdGraph::RebuildFromController()` 每次调用都先 `Nodes.Reset()`，再用 `NewObject<UCirrovaModuleGraphNode>(this, NAME_None, RF_Transient)` 逐个重建节点（不复用旧节点对象，也不写回资产），随后重新 `AllocateDefaultPins()`、按 `Controller->GetNodePosition` 设置节点位置，并按快照重建全部连线（源/目标端口按方向回退 `FindPortPin` 查找，以兼容双向端口双引脚）。控制器 `OnChanged` / `OnValidationChanged` 后图区只置 `bPendingRebuild`；图区计时器在鼠标未按下时执行 `RebuildGraphFromController()`，避免在 `SGraphEditor` 回调/手势中销毁节点。
- **双向端口双引脚**：`FCirrovaGraphLayout` 对 `Direction == Bidirectional` 的模块端口标记 `bBidirectional`，并把同一端口同时写入该节点的输入侧与输出侧；`AppendPinModels` 把两侧引脚都带入 `PinModels`，`AllocateDefaultPins` 因而为同名端口生成输入、输出两枚 `UEdGraphPin`，两侧都可参与连线。
- **节点级定义覆盖显示**：`FCirrovaGraphLayout` 对模块节点优先解析 `Snapshot.ModuleNodeOverrides` 中匹配 `ModuleStableId` 的 `FCirrovaModuleDefinitionRef`（`FCirrovaModuleCatalog::ResolveEffectiveDefinition` → `BuildModuleTypeInfo`），覆盖优先于全局模块目录；节点标题、副标题、端口、HeaderColor 与工具提示均按解析后的定义显示。
- **选择**：图区监听控制器 `OnSelectionChanged`，在防重入保护下把节点选择写回 `SGraphEditor`；`SGraphEditor::FGraphEditorEvents::OnSelectionChanged` 在防重入保护下写回控制器。边选择（来自大纲/编译结果）不选节点，由连线策略高亮。
- **位置**：`SGraphEditor` 拖动只改 `UEdGraphNode::NodePosX/Y`（节点是 Transient）；图区计时器在鼠标空闲时对比节点位置与控制器位置，批量调用 `Controller->SetNodePlacements` 形成一次文档事务。
- **视图**：`SGraphEditor::GetViewLocation` 的视图偏移与 `FCirrovaGraphViewState` 的 `Pan` 互转；首次进入恢复，之后在计时器里保存变化。
- **错误/警告**：用 `UEdGraphNode::bHasCompilerMessage` / `ErrorType` / `ErrorMsg` 复用 `SGraphNode` 的官方错误角标与提示；诊断文本来自 `FCirrovaDefinitionEditorValidation`。
- **工具提示**：节点与引脚直接复用 `FCirrovaGraphLayout` 已生成的标题、提示与连接计数，避免重复逻辑。

### 3.3 编辑行为

- **连线校验**：`CanCreateConnection` 解析两端引脚方向/节点/端口，同节点直接拒绝；调用 `Controller->GetConnectionSuggestions` 找到目标建议；有效返回 `CONNECT_RESPONSE_MAKE`，无效时尝试“替换现有边”（目标输入或源输出仅有一条占用且排除后有效），仍无效返回 `CONNECT_RESPONSE_DISALLOW` 并附带建议诊断文本。
- **连线创建**：`TryCreateConnection` 直接调用 `Controller->CreateConnection`，或替换时调用 `Controller->ReconnectEdge`；失败通过 `Graph->NotifyMessage` 交给图区显示为原生通知。
- **断开**：`BreakPinLinks` / `BreakSinglePinLink` 不直接改引脚，而是按引脚对查边并调用 `Controller->DeleteEdge`；官方 “Break Link To…” 与 Alt 切片自动复用。
- **删除/复制/粘贴/校验/聚焦/适应/全选/编译**：继续使用 `FCirrovaEditorCommands` 与 `FCirrovaVehicleDefinitionEditor` 的 `ToolkitCommands`，作为 `SGraphEditor::AdditionalCommands` 传入，保证图获得焦点时快捷键生效。
- **上下文菜单**：节点菜单含复制、删除、断开所有边、启用/禁用模块；引脚菜单含断开该端口全部连接（官方 “Break Link To…” 与 “Break Pin Links” 同时保留）。
- **节点创建菜单**：空白区右键、双击空白、工具栏“添加节点”与拖线松手都通过 `SCirrovaGraphArea::HandleCreateActionMenuAtLocation` 返回原生 `SGraphEditorActionMenu`（由 Schema `GetGraphContextActions` 提供动作），不再使用自写搜索菜单。
- **拖放**：`FCirrovaPaletteDragDropOp` 继承 `FGraphEditorDragDropAction`；`DroppedOnPanel` 在画布位置创建输入源或模块；`DroppedOnPin` 支持把输入契约条目拖到模块输入端口并自动创建输入源与连线；模块拖到引脚时创建模块并尝试自动连接。
- **节点双击**：选中节点并请求检查器聚焦。
- **消息反馈**：图区不再有自写浮层；`NotifyMessage` 与诊断跳转使用原生 `FSlateNotificationManager` 通知。

### 3.4 视觉

- 节点标题背景色取布局的 `HeaderColor`（执行类配色）；禁用模块体色变暗、标题文字变暗。
- 引脚颜色由 `GetPinTypeColor` 按 `SignalScalar` / `Rotational1D` / `Spatial6DoF` 映射到 `FCirrovaEditorStyle::GetDomainColor`。
- 连线颜色由连线策略按域着色，选中边使用 `Style.Selection`，错误边使用 `Style.ErrorColor`。
- 错误/警告角标、工具提示、缩放/平移、框选、节点吸附、连线切片等由 `SGraphEditor` 原生提供；空图/空定义提示使用 `FGraphAppearanceInfo::InstructionText`。

## 四、不变的部分

- `FCirrovaModuleGraphDocument`、`FCirrovaAuthoringSnapshot`、`FCirrovaAuthoringSession`、校验与诊断、JSON 快照格式。
- `FCirrovaEditorController` 的编辑 API 与 `OnChanged` / `OnSelectionChanged` 等事件语义。
- `FCirrovaGraphLayout` 的几何、工具提示与命中测试（继续被控制器、大纲、图区与投影节点复用）。
- `SCirrovaNodePalette`、`SCirrovaGraphOutline`、`SCirrovaInspectorPanel`、`SCirrovaDiagnosticsPanel`（编译结果）、`SCirrovaInputContractPanel` 的既有交互（UI 原生重构后的形态见 UI 原生重构方案）。
- `CirrovaContainer` 及以下全部运行时。

## 五、文件清单

新增：

- `Source/CirrovaEditor/Private/CirrovaModuleGraphEdGraph.h/.cpp`
- `Source/CirrovaEditor/Private/CirrovaModuleGraphNode.h/.cpp`
- `Source/CirrovaEditor/Private/CirrovaModuleGraphSchema.h/.cpp`
- `Source/CirrovaEditor/Private/CirrovaModuleGraphConnectionDrawingPolicy.h/.cpp`
- `Source/CirrovaEditor/Private/CirrovaModuleGraphActions.h/.cpp`

修改：

- `Source/CirrovaEditor/Private/SCirrovaGraphArea.h/.cpp`：改用 `SGraphEditor`、计时器、选择/位置/视图同步、`SGraphEditorActionMenu`、原生通知与 `InstructionText`。
- `Source/CirrovaEditor/Private/CirrovaEditorController.h/.cpp`：持有投影图（`TStrongObjectPtr`）、`GetGraph()`、`SelectAllNodes()`。
- `Source/CirrovaEditor/Private/SCirrovaNodePalette.h/.cpp`：拖放操作继承 `FGraphEditorDragDropAction` 并实现画布/引脚落点逻辑。
- `Source/CirrovaEditor/Private/CirrovaVehicleDefinitionEditor.cpp`：把 `ToolkitCommands` 传入图区；绑定全选与编译命令；原生工具栏。
- `Source/CirrovaEditor/Public/CirrovaEditorCommands.h`、`Private/CirrovaEditorCommands.cpp`：新增全选（Ctrl+A）、编译（F7）等命令。
- `Source/CirrovaEditor/CirrovaEditor.Build.cs`：增加 `GraphEditor`、`ToolMenus` 私有依赖。

## 六、实施结果

1. 新增投影层类与连线策略；控制器持有投影图并提供 `GetGraph()` / `SelectAllNodes()`。
2. `SCirrovaGraphArea` 使用 `SGraphEditor` 替换自绘画布，接入选择、位置、视图同步与计时器刷新。
3. 接入 schema 的连接/断开/菜单/配色与连线策略；支持双向端口双引脚与节点级定义覆盖显示。
4. 节点创建改用原生 `SGraphEditorActionMenu` + `FEdGraphSchemaAction` 子类；节点库拖放改为 `FGraphEditorDragDropAction`。
5. 用原生通知替代图内临时消息；空状态改用 `InstructionText`。
6. 清理自绘画布与旧搜索菜单引用；更新编辑器命令与依赖。
7. 编译、编辑器自测 Commandlet、自动化测试与编辑器走查。

## 七、验证

- 单文件编译与完整构建（`CirrovaExampleEditor Win64 Development`）：通过。
- `CirrovaEditorAssetSelfTest` Commandlet：120 PASS / 0 FAIL。
- 编辑器与作者相关自动化场景 `T153`–`T166`：14/14 通过。
- 全量自动化场景 `-CirrovaTest=ALL`：157/157 通过。
- 编辑器走查（空资产生成默认四轮图、拖入模块与输入源、连线/替换/断开、双向端口连接、节点级定义覆盖显示、框选多选、拖动节点、复制粘贴、撤销重做、诊断跳转、检查器联动、节点禁用、右键菜单与原生创建菜单、保存重开后的位置与视图恢复）仍需在真实编辑器中人工执行。

## 八、风险与缓解

- **重建时机与 `SGraphEditor` 生命周期**：`RebuildFromController` 会销毁并重建全部节点；所有重建延迟到计时器且鼠标空闲时执行，重建期间置同步标志，重建后恢复选择与视图。
- **节点销毁重建与选中态**：每次重建都会产生新的 `UEdGraphNode`/`UEdGraphPin` 对象，旧引脚对不可缓存；边 ID 通过引脚所属节点的 `StableId` 与端口名回查，选择按 `StableId` 恢复。
- **原生撤销/事务**：投影节点为 Transient，`SGraphEditor` 的节点移动事务因无变更被事务缓冲自动丢弃；位置与编辑事务由文档会话统一记录。
- **双向端口**：同一端口名存在输入/输出两枚引脚，查边与落点逻辑必须按引脚方向与端口名共同匹配。
- **边选择**：EdGraph 没有可选择的边对象；边选择保留在大纲/编译结果/检查器路径，图中由连线策略高亮，删除走控制器命令。
- **复制粘贴**：不依赖 EdGraph 原生节点序列化，继续走 `FCirrovaAuthoringSession` 剪贴板。
- **构建环境**：编辑器正在运行，完整链接可能被 DLL 占用；优先用 Live Coding 或单文件编译验证，必要时请关闭编辑器后完整构建。
