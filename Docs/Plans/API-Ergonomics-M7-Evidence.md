# Cirrova API 人体工程学｜M7 实施证据

记录日期：2026-12-29。范围：M7（模块库与端口类型信息、图编辑会话与共享校验、旧车只读导入预览/报告/显式另存、Cook 前校验与版本迁移，以及 Editor 模块的编辑器表面实现）。本轮未修改 `BP_CirrovaCar` 或任何原车/原始资产、未写入项目 `Content`、未修改求解器数值路径/顺序或网络协议；仅在 `Plugins/Cirrova` 下修改，未提交 Git、未建分支。

## 工作区与运行环境

- 插件：`D:/UnrealProjects/CirrovaExample/Plugins/Cirrova`。
- 宿主：`D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject`，地图 `/Game/CirrovaExample/CirrovaExampleLevel`。
- 构建：UE 5.9，Win64 Development Editor（`CirrovaExampleEditor`），日志 `Saved/Logs/build-m7.log`；`CirrovaEditor` 为 `Type: "Editor"` 模块，随 Editor 目标编译。
- 运行：`UnrealEditor-Cmd.exe <uproject> /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=... -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput`。测试只运行 Runtime 编写层与场景逻辑；无渲染、无音频、无编辑器图形界面；未做真实点击交互、编辑器 PIE、项目关闭重开、Cook commandlet、打包或 Shipping/Development Game 独立运行验证。

## 实际改动

### Runtime 编写层与共享校验（继续复用，不另建格式）

| 文件 | 内容 |
| :--- | :--- |
| `Source/Cirrova/Public/CirrovaAuthoring.h`、`Private/CirrovaAuthoring.cpp` | Runtime 纯 C++ 编写层：结构化诊断、端口/模式/参数/输出/模块类型信息、类型目录（端口/角色字段/控制通道/控制图类型/观测/玩法能力与关联）、共享校验结果与连接建议、可序列化规范快照、角色链与字段可用性、`BuildInspectionText`（采用修订/执行模式/提供者→角色→消费者/字段可用性）、图编辑会话（创建/删除/复制粘贴/撤销重做/端口重连/角色重命名/诊断跳转）、旧车导入预览/差异/显式保存、Cook 前校验/迁移/序列化守卫、完整规范快照 JSON 往返（`SerializeSnapshotToJson`/`DeserializeSnapshotFromJson`，用于持久化不漂移验证）、`CirrovaControlGraph::CanonicalParameterName` 使用。 |
| `Source/Cirrova/Public/CirrovaAuthoringBlueprintLibrary.h`、`Private/CirrovaAuthoringBlueprintLibrary.cpp` | `UCirrovaAuthoringLibrary` 普通蓝图函数库，转调上述 Runtime 实现（模块库描述、图 JSON 校验、定义检查文本、旧车预览报告、Cook 报告、迁移副本、创建蓝图编写会话）。 |
| `Source/Cirrova/Public/CirrovaAuthoringSessionBlueprint.h`、`Private/CirrovaAuthoringSessionBlueprint.cpp` | `UCirrovaAuthoringSessionObject` 蓝图可调用编写会话对象：包装 `FCirrovaAuthoringSession`，BlueprintCallable 暴露初始化/规范 JSON 读写/应用定义、创建源/锚点/模块/边、删除节点/边、重连、复制粘贴、角色重命名、撤销重做、共享图校验、连接建议、检查文本、诊断文本与按索引跳转；不复制规则。 |
| `Source/CirrovaModules/Public/CirrovaModuleGraphDocument.h`、`Private/CirrovaModuleGraphDocument.cpp` | `ValidateWithDiagnostic`：与 `Validate` 共用同一实现，返回错误码与节点/端口/边定位；运行时编译沿用同一校验入口。 |
| `Source/Cirrova/Public/CirrovaControlGraph.h`、`Private/CirrovaControlGraph.cpp` | 新增公开 `CanonicalParameterName`，供规范快照 JSON 重载时恢复控制图参数规范大小写；不改变控制图求值/校验规则。 |
| `Source/Cirrova/Cirrova.Build.cs` | 增加 `JsonUtilities` 私有依赖（仅用于定义规范快照 JSON 往返）。 |
| `Source/Cirrova/Private/CirrovaVehicleAsync.cpp` | 仅将匿名命名空间局部辅助 `IsFiniteVector` 重命名为 `IsFiniteVector3`，避免加入新翻译单元后的 Unity 编译冲突；不改变数值路径/顺序。 |

### Editor 类型模块（仅 Editor 目标加载）

| 文件 | 内容 |
| :--- | :--- |
| `Cirrova.uplugin` | 注册 `CirrovaEditor`（`Type: "Editor"`）并显式启用 `DataValidation` 编辑器插件；Runtime/Tests 不依赖 Editor 模块。 |
| `Source/CirrovaEditor/CirrovaEditor.Build.cs` | Editor 依赖仅在本模块：`UnrealEd`、`AssetTools`、`AssetRegistry`、`DataValidation`、`Slate`、`SlateCore`、`InputCore`、`Json`、`JsonUtilities`（Runtime 模块不引用）。 |
| `Source/CirrovaEditor/Public/CirrovaVehicleDefinitionFactory.h`、`Private/CirrovaVehicleDefinitionFactory.cpp` | `UCirrovaVehicleDefinitionFactory : UFactory`，使 `UCirrovaVehicleDefinition` 可从内容浏览器/编辑器工厂创建并编辑。 |
| `Source/CirrovaEditor/Public/CirrovaVehicleDefinitionAssetTypeActions.h`、`Private/CirrovaVehicleDefinitionAssetTypeActions.cpp` | 注册 `UCirrovaVehicleDefinition` 资产类型动作（中文类型名、颜色、Misc 分类），打开编写面板；随模块启动/关闭注册/注销。 |
| `Source/CirrovaEditor/Public/CirrovaEditorCommands.h`、`Private/CirrovaEditorCommands.cpp` | `FCirrovaEditorCommands`（`TCommands`）注册撤销/重做/复制/粘贴/删除/校验命令及 Ctrl+Z/Ctrl+Y/Ctrl+C/Ctrl+V/Delete/F5 默认快捷键。 |
| `Source/CirrovaEditor/Public/SCirrovaAuthoringPanel.h`、`Private/SCirrovaAuthoringPanel.cpp` | 可停靠 Slate 资产编辑面板：模块库列表与端口/模式/参数/输出文本详情；图编辑控件（创建源/锚点/模块/边、删除节点/边、复制/粘贴、撤销/重做、重连边、角色重命名）；连接建议列表（有效/冲突与文本原因）与应用按钮；检查文本区；诊断列表与点击跳转；旧车只读导入预览/报告与显式另存按钮；定义资产显式保存/另存为与规范快照文本导出；命令列表与键盘处理映射到同一 `FCirrovaAuthoringSession`。 |
| `Source/CirrovaEditor/Public/CirrovaEditorGraphController.h`、`Private/CirrovaEditorGraphController.cpp` | 编辑器命令胶水：图操作/检查文本/诊断跳转消息日志/旧车预览与显式文件另存；新增 `SaveOpenedDefinitionExplicit`（应用快照到已打开定义并保存其包）和原有 `SaveDefinitionAssetExplicit`（显式另存 `.uasset` 包）；均只在显式动作调用。 |
| `Source/CirrovaEditor/Public/CirrovaVehicleDefinitionValidator.h`、`Private/CirrovaVehicleDefinitionValidator.cpp` | `UCirrovaVehicleDefinitionValidator : UEditorValidatorBase`：`CanValidateAsset_Implementation` 仅匹配 `UCirrovaVehicleDefinition`；`ValidateLoadedAsset_Implementation` 显式传入空行为类/软引用列表调用 Runtime `ValidateDefinitionForCook`，把 Error/Warning 写入 `FDataValidationContext`。定义资产按设计不保存行为类路径或软引用，自动资产校验实际覆盖 Version/ModuleTypes/ModuleGraph/ControlGraph/Definition/SerializationGuard 与迁移/禁用标记类别；行为类加载与软引用仅通过显式 API 输入验证（见未验证项）。 |
| `Source/CirrovaEditor/Public/CirrovaEditorModule.h`、`Private/CirrovaEditorModule.cpp` | 模块启动注册命令、资产类型动作与可停靠 Nomad 标签（`CirrovaAuthoring`）；`OpenDefinitionEditor` 由资产类型动作调用，切换/打开定义面板；关闭时注销。 |
| `Source/CirrovaEditor/Public/CirrovaEditorAssetSelfTestCommandlet.h`、`Private/CirrovaEditorAssetSelfTestCommandlet.cpp` | 仅在 Editor 进程运行的两阶段自测 Commandlet `-run=CirrovaEditorAssetSelfTest -SelfTestPhase=Write|Reload|All -SelfTestRoot=<隔离根>`：注册指向 `Saved/CirrovaTests/.../Mount/` 的临时挂载点；用工厂创建有效/无效/旧版本定义资产并由 `SaveOpenedDefinitionExplicit` 写出 `.uasset`；Reload 阶段由独立进程从磁盘重载三条资产并比对规范哈希/角色/提供者/模块图/控制图/`ValidateDefinitionForCook`；通过 `UEditorValidatorSubsystem::ValidateAssetsWithSettings` 验证自动发现与有效/无效/旧版本结果，并与直接校验器调用对照；通过 `IAssetTools::DuplicateAsset` 复制定义资产到隔离目录、显式保存并重载副本验证；设置 `UseCommandletResultAsExitCode=true` 以 Check 结果作为退出码（无效定义校验会按预期记录 Error 日志）。 |

### 测试与文档

| 文件 | 内容 |
| :--- | :--- |
| `Source/CirrovaTests/Private/CirrovaTestScenarioAuthoring.cpp` | 新增 `T140`–`T144` 无头场景（含规范快照文件保存/重载哈希与角色/提供者/图一致性验证）。 |
| `Source/CirrovaTests/Private/CirrovaTestScenarios.h/.cpp` | 注册 `T140`–`T144` 与 `CreateAuthoringScenario`。 |
| `Docs/Plans/API-Ergonomics.md` | M7 四项勾选与顶部 M7 证据链接；M0 第 3 项在本阶段时点未勾选（后由 M8 `T150` 补齐并勾选，见 M8 证据）；`T121` 未改动。 |

> 注：蓝图库实际类/文件名为 `UCirrovaAuthoringLibrary` / `CirrovaAuthoringBlueprintLibrary`（此前证据中的 `CirrovaBlueprintLibrary` 简称已修正）；编辑会话包装为 `UCirrovaAuthoringSessionObject` / `CirrovaAuthoringSessionBlueprint`。

## 验证记录

### 构建

- 命令：`"C:/Users/TrifingZW/Epic Games/UE_5.9/Engine/Build/BatchFiles/Build.bat" CirrovaExampleEditor Win64 Development -Project="D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -WaitMutex -FromMsBuild > Saved/Logs/build-m7.log 2>&1`
- 结果：`BUILD_EXIT=0`，`Result: Succeeded`（含 `Cirrova`/`CirrovaModules`/`CirrovaTests`/`CirrovaEditor` 与 UHT）；`Saved/Logs/build-m7.log`。

### Editor 进程自测 Commandlet

- 隔离根：`D:/UnrealProjects/CirrovaExample/Saved/CirrovaTests/DefinitionAssetSelfTest_CrossProcess`（运行前清空；挂载点 `/CirrovaEditorSelfTest/` 指向其 `Mount/`）。
- Write 阶段（独立进程）：
  - 命令：`MSYS_NO_PATHCONV=1 "C:/Users/TrifingZW/Epic Games/UE_5.9/Engine/Binaries/Win64/UnrealEditor-Cmd.exe" "D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -run=CirrovaEditorAssetSelfTest -SelfTestPhase=Write -SelfTestRoot=D:/UnrealProjects/CirrovaExample/Saved/CirrovaTests/DefinitionAssetSelfTest_CrossProcess -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput > Saved/Logs/DefinitionAssetSelfTest-Write.log 2>&1`
  - 结果：`WRITE_EXIT=0`；报告 `Saved/CirrovaTests/DefinitionAssetSelfTest_CrossProcess/DefinitionAssetSelfTest_Write_report.txt`（**19 项 PASS，0 失败，Result: PASS**）；日志 `Saved/Logs/DefinitionAssetSelfTest-Write.log`。
  - 写出隔离资产：`PersistDefinition.uasset`、`InvalidDefinition.uasset`、`OldDefinition.uasset`（均在 `Saved/CirrovaTests/DefinitionAssetSelfTest_CrossProcess/Mount/`，未写入项目 `Content`）。
- Reload 阶段（第二个独立 `UnrealEditor-Cmd.exe` 进程，复用同一隔离根）：
  - 命令：`MSYS_NO_PATHCONV=1 "C:/Users/TrifingZW/Epic Games/UE_5.9/Engine/Binaries/Win64/UnrealEditor-Cmd.exe" "D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -run=CirrovaEditorAssetSelfTest -SelfTestPhase=Reload -SelfTestRoot=D:/UnrealProjects/CirrovaExample/Saved/CirrovaTests/DefinitionAssetSelfTest_CrossProcess -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput > Saved/Logs/DefinitionAssetSelfTest-Reload.log 2>&1`
  - 结果：`RELOAD_EXIT=0`；报告 `Saved/CirrovaTests/DefinitionAssetSelfTest_CrossProcess/DefinitionAssetSelfTest_Reload_report.txt`（**35 项 PASS，0 失败，Result: PASS**）；日志 `Saved/Logs/DefinitionAssetSelfTest-Reload.log`。
  - 跨进程重载：三个 `.uasset` 由第二个进程从磁盘 `LoadPackage` 加载；有效资产快照哈希 `477719307466419171 == 477719307466419171`，角色声明、提供者映射、模块图 JSON、控制图 JSON 无漂移；`ValidateDefinitionForCook` 通过且哈希一致。
  - 校验子系统自动发现：`GEditor->GetEditorSubsystem<UEditorValidatorSubsystem>()->ValidateAssetsWithSettings` 对有效/无效/旧版本三份 `FAssetData` 执行校验；返回 `requested=3 checked=3 valid=2 invalid=1 warnings=1`，`Results.ValidatorStatistics` 含 `UCirrovaVehicleDefinitionValidator` 且 `AssetsValidated=3`（全部统计 14 个 validator）；有效资产 `Valid` 无错误、无效资产 `Invalid` 且 `Cook.MissingModuleType` Error（3 条 Error）、旧版本资产 `Valid` 且 `Cook.MigrationRequired` Warning（1 条 Warning）；与直接调用 `UCirrovaVehicleDefinitionValidator::ValidateLoadedAsset` 的结果一致。日志中无效/旧版本资产的 `AssetCheck: Error/Warning` 是校验器的预期产出；Commandlet 使用 `UseCommandletResultAsExitCode=true` 以 Check 结果返回退出码 0。
  - AssetTools 复制与重载：`IAssetTools::DuplicateAsset(TEXT("PersistDefinitionCopy"), TEXT("/CirrovaEditorSelfTest"), ReloadedValid)` 生成副本 `/CirrovaEditorSelfTest/PersistDefinitionCopy`，经 `SaveOpenedDefinitionExplicit` 保存到 `Saved/CirrovaTests/DefinitionAssetSelfTest_CrossProcess/Mount/PersistDefinitionCopy.uasset`，卸载后重载副本：哈希 `477719307466419171` 一致，模块图/控制图 JSON 无漂移，`ValidateDefinitionForCook` 通过，模块图共享编译校验通过，校验子系统验证副本有效（`NumInvalid=0`）。
  - 注：`SaveOpenedDefinitionExplicit` 已修正为允许 AssetTools 新建/复制生成的未保存包（仅拒绝 `/Temp/`、`/Script/`、编译/保存中/重载中的包），确保编辑器复制资产可显式保存。

### 产物留存复核

- 源码与自测 Commandlet 名称统一（`CirrovaEditorAssetSelfTestCommandlet` / `-run=CirrovaEditorAssetSelfTest`，资产名 `PersistDefinition`/`InvalidDefinition`/`OldDefinition`/`PersistDefinitionCopy`）后，重新以两个独立进程执行 Write 与 Reload：`WRITE_EXIT=0`、`RELOAD_EXIT=0`，报告 `Saved/CirrovaTests/DefinitionAssetSelfTest_CrossProcess/DefinitionAssetSelfTest_Write_report.txt`（19 项 PASS）与 `DefinitionAssetSelfTest_Reload_report.txt`（35 项 PASS），日志 `Saved/Logs/DefinitionAssetSelfTest-Write.log`、`Saved/Logs/DefinitionAssetSelfTest-Reload.log`。
- 产物确认：`Saved/CirrovaTests/DefinitionAssetSelfTest_CrossProcess/Mount/PersistDefinition.uasset`、`InvalidDefinition.uasset`、`OldDefinition.uasset`、`PersistDefinitionCopy.uasset`（均位于 `Saved/` 隔离目录，未写入项目 `Content`）。
- 历史记录：命名统一前的 R8 产物仍保留于 `Saved/CirrovaTests/M7EditorSelfTest_CrossProcess_R8/`（文件名为当时命名的 `M7PersistDefinition.uasset`、`M7InvalidDefinition.uasset`、`M7OldDefinition.uasset`、`M7PersistDefinitionCopy.uasset` 与报告 `M7EditorSelfTest_Write_report.txt`/`M7EditorSelfTest_Reload_report.txt`），历史日志 `Saved/Logs/M7-EditorSelfTest-Write.log`、`Saved/Logs/M7-EditorSelfTest-Reload.log` 保留不改；当前命令与产物以本节 `DefinitionAssetSelfTest_CrossProcess` 为准。

### 非 Editor 目标编译边界

- Game 目标：`Build.bat CirrovaExample Win64 Development -Project="D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -WaitMutex -FromMsBuild > Saved/Logs/build-m7-game.log 2>&1` → `BUILD_EXIT=0`，`Result: Succeeded`；日志中 `CirrovaEditor`/`UnrealEd`/`DataValidation` 出现次数为 **0**。
- Shipping 目标：`Build.bat CirrovaExample Win64 Shipping -Project="D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -WaitMutex -FromMsBuild > Saved/Logs/build-m7-shipping.log 2>&1` → `BUILD_EXIT=0`，`Result: Succeeded`；日志中 `CirrovaEditor`/`UnrealEd`/`DataValidation` 出现次数为 **0**。
- 上述仅证明 **编译/链接期** 非 Editor 目标不包含 Editor 模块与相关 Editor 依赖；未运行打包后的 Development/Shipping 可执行文件，也不冒充运行时验证。

### 新增 M7 场景（`T140`–`T144`）

- 命令：`-CirrovaTest=T140,T141,T142,T143,T144`
- 日志：`Saved/Logs/M7-T140-T144.log`；报告：`Saved/CirrovaTests/20261229-081427/report.json`（5/5 PASS）。
- 覆盖与实测：
  - `T140` 模块库、端口/角色/控制通道/观测/玩法类型与共享校验（0.00 s）：运行时注册表模块库含 `Thruster`/`Propeller`；端口信息输出方向/类型域/容量/单位/必需/禁止文本；类型目录含 RoleType/RoleField（`SteerAngle` 单位“度”）、ControlChannel（默认驾驶通道+模块命名触发通道）、ControlGraphType、Observation（`RotationalOmega` rad/s 等）、GameplayCapability/GameplayLink；有效 Thruster 图通过共享校验并返回执行模式与预览修订 1；未知模块类型 `Graph.ModuleInvalid`（节点 10、预期/实际/建议文本）、输入占用 `Graph.EdgeConflict`（节点 10/端口 Trigger/边 2）、非法参数 `Graph.ParameterInvalid`、缺宿主锚点 `Host.AnchorMissing`（节点 102，含 `Pto9`）、Propeller 同时连 Trigger/Shaft 的运行时编译模式冲突 `Compile.Failed`；连接建议给出有效/冲突文本（方向、类型域、单位、必需）且有效建议应用后通过共享校验。
  - `T141` 图编辑会话、共享校验、撤销重做、复制粘贴、端口重连、角色重命名、诊断跳转与蓝图会话包装（0.00 s）：创建源/模块/边成功；模式冲突边被共享校验拒绝且不改变图/撤销计数；诊断跳转定位模块节点/边/通道/角色；源→Trigger 边重连为锚点→Shaft 后图通过校验并解析模式，撤销/重做恢复；创建/删除节点/边、级联删除与撤销；复制含控制源+模块+内部边并粘贴生成新模块、复用控制源、共享校验通过、撤销/重做；角色重命名同步声明与提供者映射，重名拒绝、撤销/重做；角色链 `Wheel.10 -> FrontLeftRenamed -> VisualBinding[0]:Wheel.10` 与字段可用性文本；检查文本含“采用修订：7”、执行模式、字段可用性。新增 `UCirrovaAuthoringSessionObject` 蓝图包装验证：InitializeFromDefinition、CreateSource（ID 从 1 开始）、CreateModule、CreateEdge、ValidateGraph、GetConnectionSuggestions、BuildInspectionText、CreateAnchor、ReconnectEdge、Undo/Redo、CopyNodes/PasteClipboard、RenameRole、占用输入拒绝诊断、GetDiagnosticCount/JumpToDiagnosticIndex、GetSnapshotJson/InitializeFromSnapshotJson 往返、DeleteNode/DeleteEdge 均通过。
  - `T142` 旧车只读导入预览、转换/差异报告与显式另存（0.00 s）：夹具含 2 轮（StableId 10/11）、2 角色/提供者、2 个共享命名通道 `ThrustChannel` 的 `Thruster`、1 个未注册模块类型、已接受控制图（`ThrustChannel` 匹配 + `UnusedChannel` 未匹配）、4 个视觉绑定（`Wheel.10` 骨骼 `WheelFL_Bone` + `Suppress`、`Module.20` `Auto`、`Wheel.999` 未匹配+`GhostBone`+`None`、`BadKey` 格式未匹配且禁用）。预览指标 `t142_items=20`、`t142_diag_count=4`、`t142_unmatched_keys=4`；候选有效，候选模块图 2 模块/1 控制源/2 边，控制图 3 节点；诊断 `Import.UnmatchedModuleType`/`Import.ControlChannelUnmatched`/`Import.UnmatchedVisualKey`；差异报告含 Modules/ControlChannels/VisualBindings/BoneReferences/CollisionPolicies/Unmatched；报告文本含骨骼/碰撞策略/命名通道/角色链/字段可用性（`SteerAngle(度)`）/未匹配项；预览不改组件字段与已接受控制图 JSON、不创建目录或文件；显式 `SaveLegacyImportExplicit` 才写出 `candidate.txt` 与 `report.txt`（`Saved/CirrovaTests/ImportPreview_<guid>/`），内容含 `cirrova_snapshot_v1`/模块图与控制图 JSON；候选仅显式 `ApplySnapshotToDefinition` 才写入定义对象；非法参数夹具（`ThrustN=-10`）报 `Import.ModuleParameterInvalid` Error 且候选无效。
  - `T143` Cook 前校验、迁移与序列化守卫（0.00 s）：有效夹具通过 Cook 校验（Version/ModuleTypes/ModuleGraph/ControlGraph/Definition/BehaviorClasses/SoftReferences/SerializationGuard 类别齐全，哈希非零）；复制快照哈希/校验一致；规范序列化与模块图 JSON 往返有效；缺失插件模块类型 `Cook.MissingModuleType`（节点 10）、缺失行为类 `Cook.MissingBehaviorClass`、缺失/非法软引用 `Cook.MissingSoftReference`/`Cook.InvalidSoftReference`；旧 schema/模块版本仅报 `Cook.MigrationRequired` 且不隐式修改输入，显式迁移后通过；未来 schema/模块版本 `Cook.VersionUnsupported`/`Cook.ModuleVersionUnsupported` 且迁移失败；非法控制图被 `Cook.ControlGraphInvalid`/`Cook.ControlGraphCompileFailed` 拒绝；`module_plan`、`EdGraphNode`、额外 JSON 的 `FCirrovaModulePlan` 产生 `Cook.ForbiddenRuntimeReference`，干净 JSON 不误报；`UCirrovaVehicleDefinition` 与 `FCirrovaModuleGraphDocument` 反射属性扫描无禁用运行时/编辑器图节点字段；`ValidateDefinitionForCook` 定义入口通过且缺失行为类时报错。
  - `T144` 规范快照持久化往返（0.00 s）：使用有效定义（角色/提供者/轮/模块图/控制图）经 `SerializeSnapshotToJson` 写入 `Saved/CirrovaTests/Persistence_<guid>/snapshot.json`，读回后 `DeserializeSnapshotFromJson` 重载；`t144_snapshot_bytes=5085`，重载前后规范哈希均为 `5864259026634734460`（`t144_original_hash`/`t144_reloaded_hash`）；角色声明/提供者绑定/轮配置（StableId、挂点）/模块图 JSON/控制图 JSON/版本与使用标志均无漂移；重新应用为定义对象后捕获哈希一致；重载快照再次通过 `ValidateSnapshotForCook` 且哈希一致。验证了规范数据文件保存/重载不漂移（未涉及项目 Content 或原车资产）。

### 全量回归

- 命令：`-CirrovaTest=ALL`
- 报告：`Saved/CirrovaTests/20261229-081517/report.json`；日志：`Saved/Logs/M7-ALL.log`。
- 结果：**124/141 通过**（上一轮 123/140；新增 `T144` 持久化场景通过，`T140`–`T143` 保持通过）。
- `T106` 通过且 `tracked_restore_max_diff = 2.320965528488159` 不变；`T121`、`CORE`、`T131`–`T139`、`T140`–`T144` 全部通过。
- 17 个失败仍恰好为既定环境失败清单，无新增失败：
  `T0`、`T10`、`T25`、`T27`、`T28`、`T30`、`T31`、`T33`、`T34`、`T35`、`T36`、`T56`、`T62`、`T64`、`T70`、`T77`、`T110`。

## 验收对照

| M7 条目/通过条件 | 已实现/已验证证据 | 仍受环境限制未验证 |
| :--- | :--- | :--- |
| 暴露模块库和端口类型；文本标识方向/单位/必需/冲突原因；编辑器建议与运行时编译共用校验 | `CirrovaAuthoring` 类型目录/模块信息/连接建议/`ValidateModuleGraphForHost`；`T140` 覆盖文本、诊断码、建议、共享校验；`CirrovaModuleGraphDocument::ValidateWithDiagnostic` 与运行时 `Submit` 共用入口；Editor 面板模块库/详情/建议列表已实现并编译。 | 真实编辑器中的字体排版/颜色外文本可读性、点击/滚动/停靠交互未实测；`CirrovaEditor` 随 Editor 目标编译通过，未在编辑器中点击按钮验证。 |
| 图编辑创建/删除/复制粘贴/撤销重做/端口重连/角色重命名/诊断跳转；显示提供者→角色→消费者、执行模式、采用修订、字段可用性；复用蓝图函数/行为策略/现有文档 | `FCirrovaAuthoringSession` + `FCirrovaEditorGraphController` + `SCirrovaAuthoringPanel` + `FCirrovaEditorCommands`（命令/快捷键映射同一会话）；`CirrovaAuthoringBlueprintLibrary` 的 `UCirrovaAuthoringLibrary` 与 `CirrovaAuthoringSessionBlueprint` 的 `UCirrovaAuthoringSessionObject`（BlueprintCallable 编辑操作/连接建议/检查文本/诊断跳转/规范 JSON）；`T141` 覆盖全部编辑操作/共享校验/跳转/检查文本及蓝图会话包装；`T140` 类型文本；`T144` 规范快照保存/重载。 | Slate 面板尚未接入编辑器菜单/工具栏/Graph Editor 图形画布；键盘快捷键、按钮点击、数值显示与撤销/重做实际 UI 交互未在运行编辑器中点击验证；蓝图函数仅通过 C++ 调用验证，未在蓝图图表 VM 中实际连线调用；没有独立控制图节点编辑会话（控制图沿用现有文档能力）。 |
| 旧车只读导入预览、转换报告、显式另存；检查旧视觉键/骨骼/碰撞策略/命名控制通道/模块参数/未匹配项；不修改 Actor/资产、不覆盖资产，必须显式保存才落盘 | `PreviewLegacyVehicleImport`/`SaveLegacyImportExplicit`；`SCirrovaAuthoringPanel` 旧车预览/报告视图与显式另存按钮；`T142` 覆盖只读/不写盘/报告/差异/未匹配/非法参数/显式另存文件；编辑器 `SaveDefinitionAssetExplicit`/`SaveOpenedDefinitionExplicit` 为显式动作；Editor 自测 Commandlet 验证 `SaveOpenedDefinitionExplicit` 实际写出 `.uasset` 到 `Saved/CirrovaTests/` 隔离目录并重载。 | 从真实编辑器选中 Actor 组件的交互路径（`ResolveLegacyComponent` 选择逻辑）未点击验证；`SaveDefinitionAssetExplicit` 未在编辑器 UI 中执行；候选自动提升为表现/骨骼资产未实现（报告为实例侧保留与人工跟进）；未做关闭整个项目再重开。 |
| Cook 前验证缺失插件类型、行为类加载、软引用与版本迁移；重新打开/复制/打包后按相同规范数据重新编译；不序列化 PT 指针/编辑器图节点 | `ValidateDefinitionForCook`/`ValidateSnapshotForCook`/迁移/序列化守卫；`UCirrovaVehicleDefinitionValidator : UEditorValidatorBase` 调用同一实现（自动资产路径覆盖 Version/ModuleTypes/ModuleGraph/ControlGraph/Definition/SerializationGuard；行为类/软引用仅显式 API 输入）；`T143` 覆盖全部检查类别与禁用标记/属性反射；`T144` 规范快照文件保存/重载无漂移；两阶段 Editor 自测 Commandlet 通过 `UEditorValidatorSubsystem::ValidateAssetsWithSettings` 自动发现校验器并验证有效/无效/旧版本（`AssetsValidated=3`），跨独立进程重载 `.uasset` 无漂移，`AssetTools::DuplicateAsset` 复制/保存/重载副本无漂移且通过共享编译校验与校验子系统；Game/Shipping 目标编译成功且日志无 `CirrovaEditor`/`UnrealEd`/`DataValidation`。 | 真实 Cook commandlet、打包后的 Development/Shipping 可执行文件运行、完整 Unreal 项目 GUI 关闭并重新打开、Content Browser 点击交互、DataValidation 编辑器面板手动触发未执行；未在 Slate UI 点击操作；自动校验路径不覆盖行为类/软引用（定义资产不保存，需显式 API 输入）；`.uasset` 重载仅覆盖自测夹具/副本，不覆盖真实资产重定向/打包后引用。 |

## 未验证项与边界（如实记录）

- **编辑器 UI 交互未验证**：`CirrovaEditor` 已实现可停靠 Slate 面板、工具栏/按钮、命令与快捷键、列表选择与诊断跳转、模块库/详情、连接建议、检查文本、旧车预览报告、显式另存按钮，但无头 `-game` 环境无法启动编辑器界面并点击操作；未验证 Slate 布局在真实分辨率/停靠布局下的显示、键盘焦点与快捷键实际触发、消息日志跳转联动、下拉/列表选中行为。
- **`.uasset` 保存/重载范围**：Editor 自测 Commandlet 已通过两个独立 `UnrealEditor-Cmd.exe` 进程（Write → Reload）在 `Saved/CirrovaTests/DefinitionAssetSelfTest_CrossProcess/Mount/` 写出并重载 `PersistDefinition.uasset`、`InvalidDefinition.uasset`、`OldDefinition.uasset`，并通过 `IAssetTools::DuplicateAsset` 复制/保存/重载 `PersistDefinitionCopy.uasset`；命名统一前的 R8 产物保留于 `Saved/CirrovaTests/M7EditorSelfTest_CrossProcess_R8/`（旧文件名 `M7PersistDefinition*.uasset` 等，仅作历史留存）。项目 `Content` 未被写入，原车资产未触碰。仍 **未验证** 完整 Unreal 项目（带 GUI）关闭并重新打开、Content Browser 中真实资产点击保存/重开、资产重定向/打包后引用，以及 `SaveDefinitionAssetExplicit` 在编辑器 UI 点击链路上的执行；两个独立进程重载不等同于完整项目 GUI 重开。
- **Cook/打包/Shipping 运行未验证**：已通过 `UEditorValidatorSubsystem::ValidateAssetsWithSettings` 实测自动发现 `UCirrovaVehicleDefinitionValidator` 并实际运行；但 DataValidation 编辑器面板手动触发、Cook commandlet（`-run=Cook`/DataValidation commandlet）、打包后的 Development Game/Shipping 可执行文件运行仍未执行。Game 与 Shipping 目标编译成功且日志无 `CirrovaEditor`/`UnrealEd`/`DataValidation`，仅证明编译/链接期依赖边界，不冒称打包后运行验证。
- **校验器实际覆盖类别**：`UCirrovaVehicleDefinitionValidator` 自动路径只覆盖 Version/ModuleTypes/ModuleGraph/ControlGraph/Definition/SerializationGuard（行为类与软引用输入为空）。`UCirrovaVehicleDefinition` 按设计不保存行为类路径或软引用，因此行为类加载（`Cook.MissingBehaviorClass`）与软引用（`Cook.MissingSoftReference`/`Cook.InvalidSoftReference`）仅通过 `ValidateDefinitionForCook` 的显式输入参数由 `T143` 验证，不由自动资产校验路径覆盖；未猜测或伪造任何路径。
- **蓝图函数库调用**：`UCirrovaAuthoringLibrary` 与 `UCirrovaAuthoringSessionObject` 已通过 UHT/编译；`T141` 由 C++ 直接调用 `UCirrovaAuthoringSessionObject` 的全部编辑/检查/诊断入口验证其委托到 `FCirrovaAuthoringSession`，但未在蓝图图表 VM 中实际连线调用 UFUNCTION。
- **控制图编辑与角色重命名范围**：模块图编辑会话支持创建/删除/复制粘贴/撤销重做/端口重连/角色重命名；控制图文档随规范快照序列化/校验/迁移，但未提供独立控制图节点编辑命令；角色重命名更新定义的角色声明与提供者映射，不修改实例 `VisualBindings`/表现绑定或旧组件字符串。
- **旧车导入范围**：检查 `UCirrovaVehicleComponent` 属性中的旧视觉键/骨骼/碰撞策略/命名控制通道/模块参数/已接受控制图；不转换任意 Actor 蓝图层级/骨骼组件引用，不自动生成表现资产；旧模块未知类型被列为未匹配并跳过；视觉键/骨骼/碰撞策略以报告与实例侧人工跟进项形式保留。
- **`CirrovaVehicleAsync.cpp` 变更**：仅重命名匿名命名空间局部辅助以避免 Unity 编译冲突，不改变求解器数值路径/顺序；全量回归与基线保持不变。

## 与 M8（网络、性能与最终交付）的衔接

- **真实编辑器与打包验收**：M8 最终交付阶段应在真实编辑器执行：从 Content Browser 用工厂创建 `UCirrovaVehicleDefinition`，打开面板完成创建/删除/复制粘贴/撤销重做/重连/角色重命名/诊断跳转点击测试，执行旧车预览与显式另存，手动触发 DataValidation 面板与 Cook/打包后的 Development Game/Shipping 可执行文件与完整项目 GUI 关闭重开验证（`UEditorValidatorSubsystem` 自动发现/校验路径已由 M7 自测 Commandlet 实测）。M7 的共享运行时校验、检查文本、`ValidateDefinitionForCook` 报告、两阶段 Editor 自测 Commandlet 与规范快照哈希可直接复用，不需另写规则。
- **规范数据与网络/持久化**：`SerializeSnapshotToJson`/`DeserializeSnapshotFromJson`、`SerializeSnapshotCanonical`/`ComputeSnapshotHash` 与序列化守卫（`ScanForbiddenRuntimeReferences`/`FindForbiddenSerializedProperties`）可作为 M8 打包 CI、存档恢复与网络协议版本的基线；扩展协议/存档时需保持规范数据无 PT 指针/编辑器图节点，并把协议/版本迁移纳入 `MigrateSnapshotToCurrent`/Cook 校验。
- **性能与多车**：M8 性能/多车验证可复用 M7 图校验与连接建议在编辑期完成编译预检，避免运行时扫描/编译失败；Editor 面板与资产动作的 UI 性能、撤销栈容量（64 步）和大型图渲染留待真实编辑器评估。
