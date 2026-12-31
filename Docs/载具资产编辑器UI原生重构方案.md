# 载具资产编辑器 UI 原生重构方案

> 状态：已实施（v1，2026-12-31）。
> 范围：仅 `CirrovaEditor` 编辑器 UI 与编辑器注册；不改动 `CirrovaContainer`、`Cirrova` 运行时、`CirrovaModules`、模块图数据模型与校验规则。
> 阶段：0.0.1 快速迭代，无向下兼容负担。
> 相关：[载具资产编辑器 EdGraph 投影重构方案](载具资产编辑器EdGraph投影重构方案.md) · [载具资产与编辑器重构方案](载具资产编辑器重构方案.md) · [模块形态规范](模块形态规范.md)

## 一、目标

把载具资产编辑器从“使用 UE 配色的自定义 Slate 编辑器”收敛为“UE 原生编辑器外壳 + 领域个性化内容”：

- **外壳、标准编辑控件、系统反馈走原生**：资产编辑器工具栏/菜单/状态、`IDetailsView`、`SGraphEditor` 原生创建菜单、`STreeView`/`SListView` 原生容器、原生输入控件、原生通知、原生页签图标与样式。
- **领域语义与图形表达保留个性化**：节点/引脚/连线的域配色与状态、输入契约条目字段与拖放、角色槽绑定行、参数行语义、高级技术摘要、中文诊断与跳转、内置模板填充、空状态引导、中文领域术语。
- 大多数面板目标形态为“原生容器 + 个性化内容”，不做全盘自绘，也不做全盘原生化。

## 二、原则与约束

- 0.0.1 阶段：可以删除/重写现有 UI 实现，不保留旧控件与旧入口。
- 代码不引用本方案文档或任何文档路径。
- 单向依赖：UI 面板依赖 `FCirrovaEditorController` 与投影层；控制器不依赖 UI 面板；不引入循环包含。
- 优先现代原生方式重写，不做补丁式叠加。
- 编码阶段不逐项验证，全部完成后统一构建、自测与场景回归。
- 领域行为不因 UI 原生化而改变：选择同步、撤销/重做、事务、校验、诊断跳转、拖放连接、输入契约编辑语义、角色/参数编辑语义全部保留。

## 三、重构前现状（历史）

- 编辑器外壳为原生 `FAssetEditorToolkit` + `SDockTab`，但图区另建一条自写工具栏，未接入原生工具栏/菜单/通知。
- 图区为自写画布，节点创建菜单、空状态卡片、临时消息、图区工具栏均为自写 Slate。
- 检查器是自写 Slate 面板，不是 `IDetailsView`。
- 节点库、图大纲、输入契约、诊断均为原生基础控件 + 自定义行/布局；诊断页签原名“诊断”，并另有资产设置面板与模块定义库入口。
- 模块定义资产已使用原生 `IDetailsView` + 自定义 `IDetailCustomization`（`FCirrovaModuleDefinitionDetails`）。

## 四、当前实现形态

### 4.1 编辑器外壳、工具栏与系统反馈

- 编辑器仍为 `FAssetEditorToolkit` + `SDockTab`；页签为六个：**节点库、图大纲、图、检查器、编译结果、输入契约**。页签图标统一使用 `FAppStyle`，标签文字保留中文领域名。
- 通过 `FAssetEditorToolkit::AddToolbarExtender` 把载具命令挂入原生资产编辑器工具栏（`FCirrovaVehicleDefinitionEditor::FillToolbar`）：
  - **编译（`Compile`，F7）**：使用 Blueprint 编译状态图标（`Blueprint.CompileStatus.Background` + `Blueprint.CompileStatus.Overlay.Good/Warning/Error/Unknown`）与错误/警告计数工具提示，点击执行校验并刷新诊断；按钮使用 `CalloutToolbar` 样式。
  - **添加节点（`AddNode`）**：在画布中心打开原生节点创建菜单。
  - **重置布局（`ResetLayout`）**：清除手动位置并按拓扑自动布局。
  - **适应画布（`ZoomToFit`，Home）**。
  - **生成默认四轮模块图（`GenerateDefaultGraph`）**：仅空定义可用。
- `FCirrovaEditorCommands` 命令集合：撤销、重做、复制、粘贴、删除、全选、编译（F7）、校验（F5）、聚焦选择（F）、适应画布（Home）、添加节点、重置布局、生成默认四轮模块图。
- 图内消息反馈（如连线被拒、创建失败）与诊断跳转使用原生通知（`FSlateNotificationManager`）；连线被拒同时由 `SGraphEditor` 原生提示承担；不再有图区自建工具栏、图内临时消息浮层与空状态卡片。
- `FCirrovaEditorStyle` 仅保留领域颜色（节点执行类、引脚域、连线），其余 chrome 使用 `FAppStyle`。

### 4.2 图区

- 使用原生 `SGraphEditor` 与 EdGraph 投影层（`UCirrovaModuleGraphEdGraph`、`UCirrovaModuleGraphNode`、`UCirrovaModuleGraphSchema`、`FCirrovaModuleGraphConnectionDrawingPolicy`），详见 [载具资产编辑器 EdGraph 投影重构方案](载具资产编辑器EdGraph投影重构方案.md)。
- 保留个性化图形表达：节点执行类标题色/副标题/禁用淡化/错误警告角标；引脚域颜色、已连接状态与双向形态；连线域颜色、选中高亮、错误边；节点/引脚工具提示。
- 双向端口投影：`FCirrovaGraphLayout` 为 `Direction == Bidirectional` 的端口标记 `bBidirectional`，并把同一端口同时放入输入侧与输出侧；`UCirrovaModuleGraphNode::AllocateDefaultPins` 据此生成同名输入/输出两枚引脚，连线重建与 schema 解析按方向回退查找。
- 节点级定义覆盖显示：`FCirrovaGraphLayout` 对模块节点优先解析 `Snapshot.ModuleNodeOverrides` 中的 `FCirrovaModuleDefinitionRef`（`FCirrovaModuleCatalog::ResolveEffectiveDefinition` → `CirrovaAuthoring::BuildModuleTypeInfo`），标题、副标题、端口与工具提示随覆盖后的定义刷新。
- 节点创建菜单使用原生 `SGraphEditorActionMenu`：`SCirrovaGraphArea` 在 `OnCreateActionMenuAtLocation` 中返回原生搜索/分类/拖线菜单，工具栏“添加节点”、双击/右键空白与拖线松手共用；动作由 `UCirrovaModuleGraphSchema::GetGraphContextActions` 生成（`FCirrovaCreateSourceAction`、`FCirrovaCreateModuleAction`）。
- 空状态：使用 `FGraphAppearanceInfo::InstructionText` 显示空图/空定义引导；空定义时由原生工具栏命令“生成默认四轮模块图”提供入口。
- 拖放：`FCirrovaPaletteDragDropOp` 继承原生 `FGraphEditorDragDropAction`，支持画布落点创建与引脚落点自动连接；选择/位置/视图同步由图区计时器与控制器完成。

### 4.3 检查器

- `SCirrovaInspectorPanel` 为薄封装：原生 `IDetailsView`（`FPropertyEditorModule::CreateDetailView`，隐藏名称区与搜索/选项按钮）+ 原生 `SErrorText` 错误行 + `UCirrovaInspectorProxy`（Transient 代理对象）。
- `FCirrovaInspectorDetails : IDetailCustomization` 在 `FCirrovaEditorModule::StartupModule` 注册类布局、卸载时注销；字体统一使用 `IDetailLayoutBuilder::GetDetailFont()`（原生 Details 字体）。
- 模块选择时的分类：
  - **模块信息**：名称、`#ID`、TypeId、描述（不提供启用复选框与删除模块按钮）。
  - **安装变换**：`LocalTransform` 原生属性行。
  - **角色**：按模块定义角色槽逐行编辑角色名。
  - **参数**：按模块定义参数元数据分组，保留中文显示名、单位、范围、默认值、覆盖 `*`、重置与 Curve 文本。
  - **高级/技术信息**：节点级定义引用（资产路径/类路径的应用与清除）、解析状态、模式/输出等只读摘要。
- 输入源：通道（ComboBox）、契约类型与默认值信息、删除按钮；边：边 ID、源/目标端点、域与删除按钮。
- 刷新语义：控制器 `OnSelectionChanged`/`OnChanged`/`OnValidationChanged` 触发计时器延迟刷新；仅选择变化时 `SetObject`，其余走 `ForceRefresh`；聚焦首个可编辑项由面板遍历 `IDetailsView` 内首个可编辑文本/可聚焦控件实现。

### 4.4 节点库

- 仅保留顶部搜索框（`SSearchBox`，“搜索输入源或模块类型…”）与原生 `STreeView` 分类树，不再有底部“模块定义库”与顶部提示说明。
- 分类：
  - **输入**：来自输入契约的条目；无条目时显示提示行“在输入契约页签添加输入条目”。
  - **模块分类**：按模块定义的 `Category` 分组（缺省回退执行类中文名，空值归入“其他”）。
- 条目行保留：强调色条、显示名、副标题（输入源类型 / 分类 · 端口数）、`+` 按钮、工具提示、拖拽与双击创建；分类展开状态按标题记忆，搜索时自动展开。
- 搜索匹配显示名、类型说明、单位、语义、描述与 `TypeId/Describe`。
- 拖放使用 `FCirrovaPaletteDragDropOp`（原生 `FGraphEditorDragDropAction` 派生）。

### 4.5 图大纲

- 使用原生 `STreeView` 承载“输入源/模块”分组，使用原生展开箭头与行容器。
- 行内容保留：错误/警告图标（`Icons.Error`/`Icons.Warning`）、名称 `#ID`、已禁用标记；与控制器选择同步、点击聚焦。
- 边不设独立行；边通过诊断跳转、图内连线高亮与检查器访问。

### 4.6 输入契约

- 说明文字、原生 `SErrorText` 错误行、“添加条目”按钮、提示文字与原生 `SListView` 条目卡片。
- 条目字段保留：拖动把手“≡ 拖动”、名称输入框、添加到图、删除、类型 ComboBox、最小/最大 NumericEntryBox、默认值/默认向量、单位/语义/描述输入框、单次触发/连续量复选框。
- 条目可拖入画布创建输入源、拖到模块输入端口自动建立连接（`FCirrovaPaletteDragDropOp`）。

### 4.7 资产设置（已移除 UI）

- 不再提供资产设置面板；资产设置清单分析 `CirrovaAssetSettingsAnalysis` 保留为纯分析代码，仅由编辑器自测 Commandlet 使用。

### 4.8 编译结果

- 原“诊断”页签改名“编译结果”（`DiagnosticsTabId`），页签图标 `Icons.Warning`。
- 原生 `SSearchBox`（过滤代码或消息）、严重级 ComboBox、校验按钮与 `SListView` 原生行；严重级使用 `Icons.Error`/`Icons.Warning`/`Icons.Info` 图标。
- 行内容保留：代码、消息、位置与单击/双击跳转；`ResolvedModes` 摘要与状态文本保留。

### 4.9 模块定义资产详情

- 保持原生 `IDetailsView` + `FCirrovaModuleDefinitionDetails`：概览与校验、内置模板（下拉选择 + 填充，走事务并刷新模块目录）、以及拓扑/物理/参数/角色/玩法行为/表现输出/拓扑绑定等原生属性分类。
- 状态与错误使用原生 `SErrorText`/只读文本行，字体与原生 Details 一致。

### 4.10 命令、菜单与快捷键

- 命令见 4.1，全部通过 `FUICommandInfo`/`ToolkitCommands` 映射。
- 节点/引脚右键菜单使用原生 `UToolMenu`：复制、删除、断开所有边、启用/禁用模块、断开该端口全部连接；官方 “Break Link To…” 与 Alt 切片同时保留。
- 图区焦点下由 `SGraphEditor::AdditionalCommands` 处理 `ToolkitCommands` 快捷键。

### 4.11 资产注册

- 资产类型动作保持 `FCirrovaVehicleDefinitionAssetTypeActions` 与 `FCirrovaModuleDefinitionAssetTypeActions`（`FAssetTypeActions_Base`）注册方式；迁移为 `UAssetDefinition` 属独立后续路线，不阻塞本方案。

## 五、文件清单

新增：

- `Source/CirrovaEditor/Private/CirrovaInspectorProxy.h/.cpp`
- `Source/CirrovaEditor/Private/CirrovaInspectorDetails.h/.cpp`
- `Source/CirrovaEditor/Private/CirrovaModuleGraphActions.h/.cpp`（`FEdGraphSchemaAction` 子类）

修改：

- `Source/CirrovaEditor/Private/SCirrovaGraphArea.h/.cpp`：接入 `SGraphEditor`、`SGraphEditorActionMenu`、`InstructionText`、原生通知与选择/位置/视图同步。
- `Source/CirrovaEditor/Private/SCirrovaInspectorPanel.h/.cpp`：`IDetailsView` 薄封装 + 代理 + 延迟刷新。
- `Source/CirrovaEditor/Private/SCirrovaNodePalette.h/.cpp`：搜索框 + `STreeView` 分类树；移除模块定义库 UI。
- `Source/CirrovaEditor/Private/SCirrovaGraphOutline.h/.cpp`：`STreeView` 分组与原生状态图标。
- `Source/CirrovaEditor/Private/SCirrovaInputContractPanel.h/.cpp`：原生列表容器、原生控件与 `SErrorText`。
- `Source/CirrovaEditor/Private/SCirrovaDiagnosticsPanel.h/.cpp`：编译结果页签、原生列表/搜索/严重级过滤与图标。
- `Source/CirrovaEditor/Private/CirrovaModuleDefinitionDetails.h/.cpp`：概览/校验与内置模板分类、原生属性分类。
- `Source/CirrovaEditor/Private/CirrovaModuleGraphSchema.h/.cpp`：`GetGraphContextActions`、原生右键菜单与连线/断开。
- `Source/CirrovaEditor/Public/CirrovaVehicleDefinitionEditor.h`、`Private/CirrovaVehicleDefinitionEditor.cpp`：续接页签、工具栏 Extender、命令绑定、页签图标与编译状态图标/提示。
- `Source/CirrovaEditor/Public/CirrovaEditorCommands.h`、`Private/CirrovaEditorCommands.cpp`：命令集合（含新的编译命令）。
- `Source/CirrovaEditor/Private/CirrovaEditorModule.cpp`：注册/注销 `FCirrovaModuleDefinitionDetails` 与 `FCirrovaInspectorDetails` 类布局。
- `Source/CirrovaEditor/CirrovaEditor.Build.cs`：`PropertyEditor`、`AssetTools`、`GraphEditor`、`ToolMenus` 等依赖。

## 六、实施结果

1. 检查器：新增 `UCirrovaInspectorProxy` 与 `FCirrovaInspectorDetails`；`SCirrovaInspectorPanel` 改为 `IDetailsView` 薄封装与计时器延迟刷新；模块分类收敛到模块信息/安装变换/角色/参数/高级技术信息。
2. 节点创建菜单：新增 `FCirrovaCreateSourceAction`/`FCirrovaCreateModuleAction`，Schema `GetGraphContextActions` 按输入契约与模块目录生成动作；图区返回原生 `SGraphEditorActionMenu`，移除旧搜索菜单实现。
3. 编辑器外壳：原生工具栏 Extender 与“编译（F7）”状态按钮；页签图标使用 `FAppStyle`；移除图区自建工具栏。
4. 通知与空状态：移除图内临时消息与空状态卡片，改用原生通知与 `InstructionText`。
5. 节点库：改为搜索框 + `STreeView` 分类树，移除模块定义库 UI；拖放保持原生 `FGraphEditorDragDropAction` 派生。
6. 图大纲、输入契约、编译结果：原生树/列表/行容器与原生输入控件，保留领域内容与跳转语义；原“诊断”页签改名“编译结果”。
7. 模块定义资产详情：原生 Details 分类与 `SErrorText`；保留内置模板填充（走事务并刷新模块目录）。
8. 清理旧入口与自测/场景回归，见下节。

## 七、验证

- 完整构建 `CirrovaExampleEditor Win64 Development`：通过。
- `CirrovaEditorAssetSelfTest` Commandlet：120 PASS / 0 FAIL。
- 编辑器与作者相关自动化场景 `T153`–`T166`：14/14 通过。
- 全量自动化场景 `-CirrovaTest=ALL`：157/157 通过。
- 真实编辑器走查（空资产引导与生成默认图命令、节点库与输入契约拖放、连线替换/断开、检查器原生 Details 编辑、编译结果跳转与工具栏编译状态、保存重开后的位置与视图恢复）仍需人工执行。

## 八、风险与缓解

- **DetailsView 刷新与编辑冲突**：代理属性编辑通过 `PostEditChangeProperty` 写回控制器；控制器回调触发延迟刷新，仅选择变化时替换对象，避免重建 DetailsView 导致焦点丢失。
- **DetailsView 动态参数/角色**：使用 `IDetailCategoryBuilder::AddCustomRow` 保留领域编辑器；不使用通用属性表强行表达动态参数。
- **原生节点创建菜单与拖线自动连接**：`FEdGraphSchemaAction::PerformAction` 走控制器创建；拖出引脚信息通过动作的 `FromPin` 传递，节点由投影在下一次刷新显示。
- **模板填充与模块目录**：模板填充在事务内应用，失败保留原字段与错误文本；成功后刷新模块目录，避免编辑器与运行时读到旧定义。
- **STreeView 复杂度**：仅替换容器与展开行为，条目数据与选择同步逻辑保持现有语义。
- **原生通知替代临时消息**：连接被拒保留 `SGraphEditor` 原生提示；其余失败与跳转用原生通知，避免丢失失败原因。
- **构建环境**：编辑器运行时需 Live Coding 或关闭编辑器后完整构建；统一验证阶段处理。
