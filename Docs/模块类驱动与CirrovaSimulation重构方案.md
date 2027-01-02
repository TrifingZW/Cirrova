# 模块类驱动与 CirrovaSimulation 重构方案

> 状态：已交叉核对（v1.1，2026-01-02），待实施。
> 阶段：0.0.1 快速迭代；无向下兼容负担，不保留旧模型兼容层。
> 范围：`CirrovaContainer` 改名并收敛为 `CirrovaSimulation`；删除隔离图语义层；模块定义从数据资产改为类驱动；物理策略与运行内核统一契约、模块与内核一对一；模块图直接编译为运行节点/端口表与执行数据；编辑器与测试随模型重写。
> 相关：[模块形态规范](模块形态规范.md) · [载具资产编辑器 UI 原生重构方案](载具资产编辑器UI原生重构方案.md) · [载具资产编辑器 EdGraph 投影重构方案](载具资产编辑器EdGraph投影重构方案.md) · [API 人体工学的意义](<API 人体工学的意义.md>)

## 一、结论

1. **作者层唯一事实**：载具资产图里的每个模块节点是一个模块实例对象——模块类型是 `UClass`（C++ 类或蓝图类），参数是实例上的 `UPROPERTY` 字段，物理参数统一放在它的物理策略对象上。
2. **只有一张语义图**：只保留 UE 模块图。删除隔离容器图（`FGraph`）作为第二套语义层，删除“图容器 → 编译执行数据”的第二段编译。
3. **直接编译**：UE 模块图（GT 校验）→ 运行时拓扑（节点/端口表 + 内核实例）→ 执行数据（信号指令、旋转岛、空间树、模块表）→ PT 计划。`CirrovaContainer` 改名为 `CirrovaSimulation`，成为纯 C++ 运行时内核模块；`CirrovaEngine` 保持纯公式库不变。
4. **一个契约、一对一**：一个模块实例对应一个运行时内核节点（`FCirrovaPhysicsKernel` 实例）；不存在隐藏展开。悬挂、转向节、车轮、车体、发动机、变速箱、差速器、离合器、制动器等全部是显式模块，可任意取舍与组合。
5. **物理线程边界不变**：蓝图模块可以做参数、配置原生策略、写玩法/表现逻辑；不能在物理线程执行蓝图代码。
6. **UI 结论并入本方案**：之前拍板的 UI 原生化、命名、颜色、输入契约折叠等，全部按类驱动模型落地，不在旧模型上单独改动。

## 二、已拍板决策

| 主题 | 决策 |
| :--- | :--- |
| 模块模型 | 模块类型 = C++ / 蓝图类；节点 = 实例对象；参数 = `UPROPERTY` 字段 |
| 旧模块定义 | 删除 `UCirrovaModuleDefinition` 资产及其目录、模板、注册表、校验与相关编辑器 UI；不做兼容迁移 |
| 物理参数位置 | 统一放在物理策略对象（`UCirrovaPhysicsStrategy` 子类）的 `UPROPERTY` 上，由模块实例持有可编辑实例 |
| 模块 ↔ 内核 | 一对一；一个模块编译为一个运行时节点；不再把“车轮模块”偷偷展开成悬挂 + 转向节 + 车轮 |
| 隐藏生成 | 车体挂点、驾驶舱、信号分线、悬挂/转向节全部显式化：要么是独立模块，要么是模块自身端口/能力 |
| 玩法 / 表现 | 并存：模块类自身的蓝图原生事件契约 + 可挂的玩法/表现策略对象（GT） |
| 内核模块 | `CirrovaContainer` 改名 `CirrovaSimulation`；`CirrovaEngine` 保持纯公式库，不合并、不另立第三个物理模块 |
| 删除项 | `FGraph` 图容器 API（连接/校验/脏标记/lineage/fork）、图→执行数据编译、`FExternalModule`、旧模块定义链路、旧资产兼容路径 |
| 资产名 | 统一为“Cirrova 载具”；模块资产类型消失，模块即蓝图类或 C++ 类 |
| 编辑器页签 | 六页签：节点库 / 图大纲 / 图 / 细节 / 编译结果 / 输入契约；“检查器”改名“细节” |
| 编译命令 | 工具栏“编译”(F7) 为唯一入口，面板“校验”按钮与 F5 重复命令移除 |
| 输入契约 | 保留卡片工作流；加折叠（默认折叠、新加自动展开、记住状态、全部展开/折叠）、搜索、真实拖拽图标、按类型自适应字段、原生行样式 |
| 细节面板 | 原生 `IDetailsView` 直接编辑模块实例对象；参数/曲线/向量/枚举/布尔全部原生行；节点级信息（StableId、LocalTransform、启用、角色绑定、替换类）薄包装显示；开启原生搜索/选项/原生重置箭头 |
| 曲线 | 使用引擎内置 `FRuntimeFloatCurve`（原生曲线编辑器随 Details 出现），不自定义文本输入；资产保持自包含 |
| 颜色 | 单一色表：信号蓝、旋转橙、空间/关节统一紫、执行器橙红、约束赭、物质绿、表现洋红；删除旧画布遗留颜色与重复硬编码 |
| 资产注册 | 迁移到 `UAssetDefinition` + `UToolMenus`；车辆资产归入 Cirrova 资产分类 |
| 本地化 | 面板文案统一 `LOCTEXT`；领域术语保留中文 |
| 兼容 | 不保留旧数据模型、旧快照、旧资产兼容；默认示例载具图由内置类模板重新生成 |

## 三、依赖关系与顺序（为什么上层不能先不动）

当前“模块定义资产 → 节点参数 Map → 拓扑映射表 / 执行器 → 容器图 → 执行数据”的链路同时跨越上、下两层：

- 下层删除隔离图、直接编译执行数据的**前提**是上层改为一对一的类驱动模块与物理策略；否则现有数据资产定义与 `TopologyBinding` 映射没有落点。
- 上层“原生 Details 自动行”的**前提**是参数成为反射 `UPROPERTY`（类驱动模块），与下层改名/内核收敛可以同步用同一份模块模型完成。
- 先前拍板的 UI 改动若独立在旧模型上做，第二次会被类驱动重写推翻；因此统一按一个重构方案、分阶段实施，不并行维护旧模型。

## 四、目标架构

```text
作者层（UE / GT）
  UCirrovaVehicleDefinition（UDataAsset）
    ModuleGraph：模块实例节点（UClass + UPROPERTY 字段 + 物理策略对象）
    InputContract / EditorData
  UCirrovaModule（抽象基类）
    ├─ 身份：TypeId / DisplayName / Description / Category / Icon
    ├─ 契约：Ports / RoleSlots / Outputs（类默认值）
    ├─ 物理：UCirrovaPhysicsStrategy 实例（物理参数全在此）
    └─ 玩法 / 表现：蓝图原生事件契约 + 策略对象 / 表现规则（GT）
        │
        │ 编译（GT，一段）
        ▼
运行时内核（纯 C++，CirrovaSimulation 模块）
  模块实例 1:1 → 运行节点（节点表 + 端口表 + 物理内核实例）
  输入源 → 轻量信号源节点；执行器类模块 → 执行器内核节点
        │
        │ 编译执行数据（同一段编译的收尾）
        ▼
执行数据：信号指令表、旋转岛、空间树、模块表
        │
        ▼
FSimulator 步进（信号 + 1D 传动）+ UE/Chaos 宿主（空间、轮胎、悬挂、力）
```

### 4.1 模块基类 `UCirrovaModule`

- 类型：`UCLASS(Abstract, Blueprintable, BlueprintType, EditInlineNew, DefaultToInstanced)`，实例作为载具定义资产的子对象。
- 身份字段（`EditDefaultsOnly`，写在类默认值）：`FName TypeId`（稳定唯一，类改名不影响存档）、`FText DisplayName`、`FText Description`、`FName Category`、`TSoftObjectPtr<UTexture2D> Icon`。
- 契约字段（类默认值，C++ 构造函数或蓝图类默认值设置）：
  - `Ports`：反射结构声明（名称、域、方向、最大连接数）；索引即端口槽位。
  - `RoleSlots`：角色槽声明（槽名、角色类型、显示名、字段键、说明）。
  - `Outputs`：对外输出声明（键、单位、采样阶段、连续性、是否需要连接、语义）。
- 物理策略：`UPROPERTY(EditDefaultsOnly/EditAnywhere, Instanced) TObjectPtr<UCirrovaPhysicsStrategy> Physics`。类默认值是策略模板；创建节点实例时复制为实例自己的策略对象，节点上的编辑落在实例策略上。策略类由模块类默认值指定；蓝图模块可在类默认值选原生成品策略并编辑其字段。
- 玩法 / 表现：
  - 模块类可声明 `BlueprintNativeEvent` 玩法契约函数（GT）；类默认值携带 `DefaultGameplayBehaviors`（`UCirrovaGameplayBehavior` 等 UObject 策略模板）、`DefaultPresentationRules`、`PresentationHandlerClass`。
  - 模块实例携带可编辑的 `GameplayBehaviors`（Instanced 策略对象，可增删/替换/调顺序）与 `PresentationRules` 数组；创建节点实例时从类默认值复制，节点级差异直接编辑实例字段。
  - 因此删除旧的节点覆盖表结构：`FCirrovaModuleNodeOverride`（原同时承载定义引用、`BehaviorOverrides`、`PresentationOverrides`）、`FCirrovaModuleBehaviorOverride`、`FCirrovaPresentationRuleOverride`、`FCirrovaModuleDefinitionRef`，以及 `UCirrovaVehicleDefinition::ModuleNodeOverrides`；行为/表现本次确认的混合模式不变。
- 原生契约（C++）：端口/输出描述解析、运行时物理编译委托给 `UCirrovaPhysicsStrategy`；类可提供原生校验钩子。
- 端口声明不依赖字符串映射表；模块与内核的参数传递由物理策略的原生编译函数直接完成。

### 4.2 模块图文档与节点

交叉核对后采用 **UObject 图容器**持有实例对象（避免在 USTRUCT 值拷贝里携带 `Instanced` 子对象）：

```cpp
UCLASS()
class UCirrovaModuleGraph : public UObject
{
    GENERATED_BODY()
public:
    UPROPERTY(EditAnywhere) TArray<FCirrovaGraphSource> Sources;
    UPROPERTY(EditAnywhere) TArray<FCirrovaGraphModule> Modules;
    UPROPERTY(EditAnywhere) TArray<FCirrovaGraphEdge> Edges;
};

USTRUCT()
struct FCirrovaGraphModule
{
    UPROPERTY() int64 StableId = 0;
    UPROPERTY() bool bEnabled = true;
    UPROPERTY() FTransform LocalTransform = FTransform::Identity;
    UPROPERTY(Instanced, EditAnywhere) TObjectPtr<UCirrovaModule> Module;
    UPROPERTY() TArray<FCirrovaModuleRoleBinding> RoleBindings;
};
```

- `UCirrovaVehicleDefinition` 持有 `UPROPERTY(Instanced) TObjectPtr<UCirrovaModuleGraph> ModuleGraph`（可见子对象），由模块图子对象拥有模块实例；不再在值拷贝的结构里携带 `Instanced` 对象。
- 纯数据快照/校验/JSON 使用独立快照结构（模块类路径 + 反射属性值 + 源/边数据）；旧 `FCirrovaModuleGraphDocument` 作为作者层值类型退场，按新模型与快照格式重写。
- 节点不再存 `TypeId + TMap Parameters`；`ModuleNodeOverrides` 与旧节点覆盖结构删除（行为/表现改由实例字段承载，见 4.1）；替换类型 = 替换节点实例的类（保留端口匹配的重名属性值或按类默认值重建，由控制器事务完成）。
- 快照/哈希：`snapshotVersion` 升版；模块节点按“类路径 + 端口/契约顺序 + 类默认值/实例值的反射属性导出”规范序列化；旧版本整体拒绝。
- 默认四轮图模板生成显式链路：`Chassis + 发动机/传动 + 4×(Suspension + SteeringKnuckle + Wheel)`；无悬挂场景可直接 `Chassis → Wheel`。

### 4.3 物理策略 `UCirrovaPhysicsStrategy`

- `UCLASS(Abstract, BlueprintType, EditInlineNew, DefaultToInstanced)`，物理参数全部是策略子类的 `UPROPERTY`：
  - 数值/范围/单位/枚举/向量/布尔走原生 Details 行与元数据；曲线直接使用 `FRuntimeFloatCurve`。
- 原生编译契约（C++，`BlueprintNativeEvent` 不暴露给物理编译）：
  `virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const`。
  产出**一个**运行时节点规格：内核种类 + 强类型参数 + 端口实例 + 输出声明；不允许产出多个隐藏节点。
- 内置策略（均与模块类 1:1）：
  - `UChassisPhysicsStrategy`、`USuspensionPhysicsStrategy`、`USteeringKnucklePhysicsStrategy`、`UWheelPhysicsStrategy`
  - `UEnginePhysicsStrategy`、`UMotorPhysicsStrategy`、`UAxlePhysicsStrategy`（含传动轴/取力器变体）、`UDifferentialPhysicsStrategy`、`UGearboxPhysicsStrategy`、`UClutchPhysicsStrategy`、`UBrakePhysicsStrategy`
  - `UExecutorPhysicsStrategy` 基类及效应器子类（`UPropellerPhysicsStrategy`、`UThrusterPhysicsStrategy`、`UFireworkPhysicsStrategy`、`UAerofoilPhysicsStrategy`、`UBalloonPhysicsStrategy`、`UUmbrellaPhysicsStrategy`）：参数是策略自身的 `UPROPERTY`；编译期由策略构造强类型的 `FCirrovaModuleExecutor` 运行对象，不再走作者层通用参数 `TMap`。其他外部模块由宿主按同一模式注册模块类 + 物理策略，不再有特殊“外部模块”壳。
  - `UShaftLoadPhysicsStrategy`（通用轴负载：负载曲线、效率、受控负载端口；发电机类模块由蓝图子类配置本策略）
  - `USignalSplitterPhysicsStrategy`（如需显式分线模块）
- 一个策略内可以实现多条物理规律（例如发动机策略内部包含扭矩曲线、惯量、怠速、发动机制动），但只产生一个运行时节点。
- 蓝图边界：蓝图可以**选择**原生策略并编辑其 `UPROPERTY`；**不能**新增策略类或重写 `BuildRuntime`。新增物理规律 = C++ 新策略类。

### 4.4 显式模块化与一对一规则

- 删除所有隐藏生成与隐式展开：
  - `Wheel` 模块不再生成 Suspension/Knuckle/Wheel 三节点；三者是独立模块类。
  - `Chassis` 不再按车轮 `LocalTransform` 生成挂点；改为显式空间挂载端口（可多连接）+ 子模块 `LocalTransform` 给定安装位姿。
  - `Gearbox` 不再隐式生成 Cockpit；驾驶输入/挡位为显式输入契约或显式模块。
  - 信号分叉由端口多连接能力或显式分线模块承担。
- 模块与运行时内核 1:1；模块是唯一事实。
- 组合示例：
  - 带悬挂：`Chassis → Suspension → SteeringKnuckle → Wheel`（空间口逐级连接，旋转/信号端口连接各自语义）。
  - 无悬挂：`Chassis → Wheel`（空间口直连）。
  - 发电机（蓝图模块）：`Shaft` 旋转端口接传动系；物理策略 `UShaftLoadPhysicsStrategy` 的负载扭矩进入 1D 求解，与轮端负载同场分配；模块输出 + 蓝图玩法行为负责电量与玩家扭矩分配。

### 4.5 物理线程边界（蓝图能做 / 不能做）

| 能做 | 不能做 |
| :--- | :--- |
| 新建蓝图模块类并加变量（自动成为原生 Details 字段） | 在物理线程执行蓝图函数 |
| 选择并配置原生物理策略及其 `UPROPERTY` 参数与曲线 | 新建物理策略类、重写物理编译契约 |
| 写玩法行为与表现规则（GT，策略对象或模块蓝图事件） | 直接在求解器/空间树/1D 方程中注入自定义规律 |
| 通过控制端口/输入契约控制策略（如负载请求、接合信号） | 把蓝图计算结果直接写入物理约束 |

## 五、`CirrovaContainer` → `CirrovaSimulation`

### 5.1 模块定位

- `CirrovaContainer` 改名 `CirrovaSimulation`；`CirrovaEngine` 保持纯公式库，不改名、不合并。
- `CirrovaSimulation` 是纯 C++ 运行时内核（只依赖 `Core`，可 public 依赖 `CirrovaEngine` 使用公式）：有状态、可无头测试、不碰 UObject/Chaos。
- 文件与命名：`Source/CirrovaContainer` → `Source/CirrovaSimulation`；`CirrovaContainer*.h/.cpp` → `CirrovaSimulation*.h/.cpp`；导出宏 `CIRROVACONTAINER_API` → `CIRROVASIMULATION_API`；命名空间 `CirrovaContainer` → `CirrovaSimulation`；更新 `.uplugin`、所有依赖方 `Build.cs` 与测试。

### 5.2 保留并收敛的内容

- 物理内核接口与实现：由旧 `IUnit` 派生类收敛为运行时 `FCirrovaPhysicsKernel` 内核（发动机、车轮、悬挂、转向节、车体、变速箱、离合器、差速器、轴、制动器、履带、信号分线、执行器内核等）；行为规则保持现有仿真语义，参数改为强类型构造/配置，不再读 `FUnitContext` 端口表声明以外的通用参数。
- 1D 求解器（`Step1D` 及耦合/约束/惯量/载荷逻辑）。
- 执行数据：信号指令表、旋转岛、空间树（父子、关节、静止位姿、控制端口）、模块表；由 `CirrovaSimulation` 提供构建 API（从模块图编译产物输入）。
- 端口载荷、`FSimulator` 步进（信号同步 + 1D）、状态快照/恢复、有效惯量查询；步进 API 与 PT 计划切换语义保留。
- 基础类型：端口描述、帧、关节、执行类别、端口载荷等。

### 5.3 删除的内容

- `FGraph` 通用图容器：节点/端口/边槽位与世代 ID 管理中的编辑能力、`Connect/Disconnect/RemoveNode` 校验、`IsDirty`、`SameLineage`、`ForkTopology`、按图编译 `Compile/CompileWithCapabilities`、`FCompileError` 图错误。
- `FExternalModule` 通用外部模块壳与 `FModuleMetadata`/模式解析的图内路径。
- 图→执行数据第二段编译；替换为从模块图编译产物直接构建执行数据（`FSimulationTopology` 内部节点/端口表为编译产物，不是可编辑容器图）。
- 运行时拓扑候选校验由 UE 编写层/编译器承担；运行时只接受已验证的强类型构建输入。

### 5.4 运行节点/端口表

- 编译产物内部仍需稳定的节点/端口标识（供端口载荷、求解器、执行器绑定与快照使用）：采用编译期分配的紧凑句柄与 `StableId` 映射（模块实例 `StableId` 决定跨修订/跨快照身份）。
- 计划重建/重编译时按稳定身份迁移端口载荷与执行器状态（替代旧 `InheritPayloads`/`ForkTopology` 语义），保持现有计算与计划切换行为。

### 5.5 受影响公共接口（交叉核对补充）

- `CirrovaVehicleComponent.h` 目前公开暴露 `CirrovaContainer::FGraph`、`FNodeId`、`FPortId`（`ReadSpatialLinks`、`PortOf(FGraph&)`、`Connect(FGraph&)` 等辅助接口），`CirrovaVehicleRuntime.h` / `CirrovaVehicleAsync.cpp` 使用 `FPortId`、`FSimulator`、`InheritPayloads`/`EInheritResult`；改名后全部改为编译产物句柄/端口表 API，载荷迁移改按模块 `StableId` 映射重建。
- 运行时模块图编辑接口需随新模型改造：`UCirrovaVehicleComponent::TrySetModuleGraph`、`TryLoadModuleGraphJson`、`TrySaveModuleGraphJson`、`AcceptedModuleGraph`，以及 `UCirrovaGameplayBehavior::RequestModuleGraphChange` 与 `UCirrovaGameplayBehaviorBlueprintLibrary`。C++/编辑器使用实例对象图；蓝图运行时编辑统一走规范 JSON（`ModuleClass` + 反射属性导出，快照版本 +1），不把实例对象图直接传给蓝图。

## 六、编译管线

```text
UCirrovaVehicleDefinition.ModuleGraph（模块实例）
        │
  1. GT 校验：模块类契约、端口域/方向/容量、边连接、输入契约、模块策略合法性
        │
  2. 运行拓扑构建（GT 编译，CirrovaSimulation 数据结构）：
       - 输入契约 → 信号源节点
       - 每个启用模块实例 → 物理策略.BuildRuntime → 一个运行节点（内核种类 + 强类型参数 + 端口 + 输出）
       - 边 → 直接按端口名/槽位连接运行端口
       - 模块玩法/表现从模块实例/策略收集为 GT 计划数据
        │
  3. 执行数据生成（CirrovaSimulation）：
       信号指令表 / 旋转岛 / 空间树 / 模块表
        │
  4. 发布计划修订 → 物理线程在步边界切换（保留现有计划修订、重演、网络预测桥接与快照语义）
```

- 删除：`CirrovaTopologyFromModules`（NodeSpec 翻译、`TopologyBinding`、`ParameterToNodeField`）、`CirrovaVehicleTopology` 旧建图路径、`FCirrovaModuleAssembly` 旧编译、`FCirrovaModuleGraphDocument` 的 `TypeId + TMap` 模型、`FCirrovaModuleConfig` 作为作者层参数载体的路径（执行器内核可用自己的强类型配置）。
- 新增：`FCirrovaModuleGraphCompiler`（模块图 → 运行拓扑/执行数据/GT 计划）、模块类目录、策略 `BuildRuntime`、运行内核注册/工厂、执行数据构建器。
- 载具级编译保留并重写：`FCirrovaDefinitionCompiler` / `FCirrovaCompiledVehicleDefinition`（现位于 `Cirrova/Private/CirrovaDefinitionCompiler.*`，被 `CirrovaAuthoring` 与 `UCirrovaVehicleComponent` 使用）改为从模块实例与策略派生 `WheelConfigs`、`Axles`、`ECirrovaDriveLayout`、角色声明/提供者、安装位姿、输入契约与诊断；不再依赖 `FCirrovaResolvedModuleDefinition`、`FCirrovaModuleTypeInfo`、`FCirrovaModuleNodeOverride`。与模块图编译共用同一 GT 编译入口。
- 编写层重写：`CirrovaAuthoring` 的 `FCirrovaModuleTypeInfo`/`FCirrovaParameterTypeInfo`/`FCirrovaPortTypeInfo`/`FCirrovaRoleSlotTypeInfo` 等改为从模块类 CDO 与物理策略 `FProperty` 生成；`GetModuleLibrary` 扫模块类目录；`FCirrovaAuthoringSnapshot` 携带模块类路径与反射属性值；`SetModuleNodeDefinition` 改为替换实例类；`ValidateModuleGraphForHost`/`ValidateModuleGraphJson`/`BuildInspectionText` 等接口随新图模型与 JSON 格式更新；`CirrovaAuthoringSessionBlueprint` 的模块参数/定义设置接口同步调整。
- `CirrovaModules` 去留：保留为 PT 侧模块执行运行时（`FCirrovaCommandBuffer`、`FCirrovaModuleExecutor` 接口、输出契约、执行器辅助类型）；删除模块定义资产体系（`UCirrovaModuleDefinition`、目录、模板、旧注册表与校验）与作者层通用参数载体。`UCirrovaModule`/`UCirrovaPhysicsStrategy`/内置模块类与策略放在 `Cirrova` 主模块——它们绑定玩法策略、表现规则、角色契约等 `Cirrova` 类型，这样依赖方向保持 `CirrovaSimulation`（公式+内核）← `CirrovaModules`（PT 执行器运行时）← `Cirrova`（模块/策略/编译器/组件）← `CirrovaEditor`，无循环。旧 `CirrovaModuleRegistry` 的内置效应器注册改为 `Cirrova` 内置模块类/策略注册；Built-in effector 执行器实现随策略迁入 `Cirrova`。
- `Cirrova` 插件主模块：载具组件、Chaos 适配、编译器、资产、编辑器投影接口；依赖 `CirrovaSimulation`、`CirrovaModules`、`CirrovaEngine`。

## 七、编辑器与 UI 最终形态

### 7.1 外壳与资产

- 资产类型显示名统一“Cirrova 载具”；`FAssetEditorToolkit` 六页签保留；页签图标使用 `FAppStyle`。
- 工具栏：保留原生 Extender 与编译状态图标；唯一“编译”(F7)；移除“校验”按钮与 F5 重复命令；按语义修正工具图标（生成默认四轮图）。
- 资产注册迁移 `UAssetDefinition`（`OpenAssets` 打开现有编辑器）+ `UToolMenus`；车辆资产进入 Cirrova 内容分类；不再有模块定义资产类型。
- 删除：模块定义详情定制、模块定义工厂/资产类型动作/校验器、模板填充 UI、模块定义库构建器、节点级定义引用 UI。

### 7.2 节点库与图

- 节点库：原生 `SSearchBox` + `STreeView`；数据源为模块类目录（原生 C++ 类 + 蓝图子类），按 `Category` 分组；保留领域色条与两行文本；模块类设置的 `Icon` 可用则显示；拖放创建实例，双击/`+` 在画布中心创建；`FGraphEditorDragDropAction` 拖放保留。
- 图：原生 `SGraphEditor` + EdGraph 投影；节点创建菜单按模块类目录生成 `FEdGraphSchemaAction`；节点标题/副标题/颜色统一色表；端口从模块实例类契约读取；删除节点级定义覆盖显示；双向端口双引脚、禁用变暗、错误/警告角标、连线域色/选中/错误/禁用样式保留。
- 图大纲：原生 `STreeView`、选中同步、错误/警告图标、`#ID`、已禁用标记保留；`Wheel` 等显式模块按实例列出。
- 默认四轮图：由内置模块类生成显式图（Chassis、传动、四组 Suspension/SteeringKnuckle/Wheel），生成后可自由删改；不再调用隐藏展开。

### 7.3 细节（原检查器）

- `SCirrovaInspectorPanel`：原生 `IDetailsView`，开启原生搜索框与选项；选中模块节点时将模块实例对象直接交给 Details（参数、物理策略字段、蓝图变量自动生成原生行，包括 `FRuntimeFloatCurve` 原生曲线编辑器、向量、枚举、布尔）。
- 节点级字段（StableId、LocalTransform、启用、角色绑定、替换模块类）以 `UCirrovaInspectorProxy` 薄包装对象显示（保留代理，但只承载节点级字段，不再承载参数值）；角色绑定行保留逐槽编辑；不支持动态参数行生成器（删除 `CirrovaInspectorDetails` 中参数 schema 行构建）。
- 定义引用/高级技术摘要按新模型保留只读信息（TypeId、模块类路径、物理策略类、端口/输出摘要、角色槽）。
- 输入源/边选择仍使用原生 Details 薄封装。

### 7.4 输入契约

- 保留卡片工作流（原地编辑、拖入画布创建输入源、拖到模块端口连接、添加到图、删除）。
- 新增折叠：每卡头部含折叠箭头、拖拽图标把手、名称、类型、默认值摘要、操作按钮；展开显示其余字段；默认折叠，新条目自动展开，记住折叠状态；顶部“全部展开/全部折叠”。
- 新增搜索框；拖拽把手使用原生图标；字段按类型自适应（Bool 用复选框默认值、隐藏范围；Vector2D 隐藏 Z；Float/Int 显示范围）；行样式对齐原生 Details；按钮/边框收敛为原生样式。

### 7.5 编译结果

- 保留原生搜索、严重级筛选、`SListView`、单击/双击诊断跳转；移除重复“校验”按钮；状态行用图标+文本；解析模式摘要收进可折叠次级区；页签图标随编译状态。

### 7.6 颜色、文案与本地化

- 单一色表：信号蓝、旋转橙、空间/关节紫、执行器橙红、约束赭、物质绿、表现洋红；删除 `FCirrovaEditorStyle` 旧画布遗留字段与 `CirrovaGraphLayout`/`SCirrovaNodePalette` 的重复硬编码色表；能取 `EStyleColor` 的取主题色。
- 全部界面文案 `LOCTEXT`；统一副标题、分隔符、标点；领域术语保留中文。
- 资产/页签/工具栏文案统一：“Cirrova 载具”“细节”“编译”。

## 八、文件与模块清单

### 8.1 模块级

- 新增：`Source/CirrovaSimulation`（由 `Source/CirrovaContainer` 改名与瘦身）。
- 保留：`CirrovaEngine`（纯公式，不改名）；`CirrovaModules`（收窄为模块类与策略库）；`Cirrova`、`CirrovaEditor`、`CirrovaTests` 适配。
- 删除：`Source/CirrovaContainer` 旧目录名及旧图容器/图编译文件。

### 8.2 删除 / 废弃（旧模型）

- 内核：`FGraph`/`FNode`/`FPort`/`FEdge` 编辑与世代槽位 API、`ForkTopology`/`InheritPayloads`/`EInheritResult`、图校验错误、`CirrovaContainerGraph.*`、旧 `CirrovaContainerCompiler.*`（替换为执行数据构建）、`CirrovaContainerUnitsExternal.*`、`FExternalModule`。
- 模块定义：`Cirrova/Public/CirrovaModuleDefinition.h`（含 `UCirrovaModuleDefinition`、`FCirrovaModuleDefinitionRef`、`FCirrovaModuleNodeOverride`、`FCirrovaModuleBehaviorOverride`、`FCirrovaPresentationRuleOverride`）、`CirrovaModuleDefinition.cpp`、`CirrovaModuleDefinitionValidation.*`、`Cirrova/Public/CirrovaModuleClassCatalog.h`、`CirrovaModuleCatalog.cpp`、`CirrovaBuiltInModuleDefaults.*`、`CirrovaModules/Public/CirrovaModuleRegistry.h`、`CirrovaModuleRegistry.cpp`（由模块类目录 + 策略注册替代）、`CirrovaModuleParameterValue.h`（作者层不再使用通用参数值）、旧 `CirrovaModuleGraphDocument.*` 值类型模型（按 UObject 图 + 快照重写）。
- 运行时：`CirrovaTopologyFromModules.*`（Public 头 + Private 实现）、`CirrovaVehicleTopology.*`（改写为直接编译内核规格）、`CirrovaModuleAssembly.*`（由模块图编译器替代）、`CirrovaDefinitionCompiler` 旧定义解析路径（重写，见 8.3）、`CirrovaVehicleComponent`/`CirrovaVehicleAsync` 中旧拓扑/模块图装配路径（适配新 API）。
- 公开接口：`CirrovaAuthoring.h` 中旧 `ModuleNodeOverrides`/`FCirrovaResolvedModuleDefinition` 相关参数与快照字段、`CirrovaAuthoringBlueprintLibrary.*` 与 `CirrovaAuthoringSessionBlueprint.*` 的旧模块定义/参数设置接口、`CirrovaGameplayBehaviorBlueprintLibrary.h` 的旧图文档签名、`CirrovaGameplayBehavior.h` 对旧 `CirrovaVehicleTopology.h` 的包含、`CirrovaPresentationBinding.h` 对 `CirrovaModuleDefinition.h` 的包含、`CirrovaVehicleComponent.h` 中暴露的 `CirrovaContainer::FGraph`/`FNodeId`/`FPortId` 辅助接口与 `AcceptedModuleGraph`/模块图 JSON 接口（按新运行时句柄与 JSON 格式重写）。
- 编辑器：`CirrovaModuleDefinitionDetails.*`、`CirrovaModuleDefinitionFactory.*`、`CirrovaModuleDefinitionValidator.*`、`CirrovaModuleDefinitionAssetTypeActions.*`（Public 头 + Private 实现）、`CirrovaModuleDefinitionAssetUtils.*`、`CirrovaModuleLibrary.*`、`FCirrovaInspectorDetails` 动态参数行部分、节点级定义覆盖 UI、旧模板填充；`CirrovaEditorModule.cpp` 中模块定义类布局/资产类型注册；`CirrovaEditorAssetSelfTestCommandlet.*` 重写；`CirrovaAssetSettingsAnalysis.*` 与 `CirrovaEditorAssetUtils.*` 去除模块定义依赖后保留/改造。
- 测试：旧模型相关场景整体重写，不保留双路径兼容测试：`CirrovaContainerSelfTests.*`（CORE）、`CirrovaTestScenarioModuleDefinition.cpp`、`CirrovaTestScenarioModuleSchema.cpp`、`CirrovaTestScenarioTopology.cpp`、`CirrovaTestScenarioAuthoring.cpp`、`CirrovaTestScenarioPhase4.cpp`、`CirrovaTestScenarioRuntimeModuleRefresh.cpp`、`CirrovaTestScenarioPresentationHandler.cpp`、`CirrovaTestScenarioPumpResource.cpp`、`CirrovaTestScenarioPropeller.cpp`、`CirrovaTestScenarioRuntimeStats.cpp`、`CirrovaTestScenarioDefinition*.cpp`、`CirrovaTestScenarioModuleGraph.cpp`、`CirrovaTestScenarioModules*.cpp`、`CirrovaTestScenarioRuntimeSemantics.cpp`、`CirrovaTestDefinitionActors.*`、`CirrovaTestPumpExample.*`、`CirrovaTestVehicle.*`、`CirrovaTestGameplayBehaviors.h`、`CirrovaTestScenarios.*`。
- 示例内容：`Content/CirrovaExample/Blueprints/NewCirrovaVehicleDefinition.uasset` 用新模板重建；`BP_CirrovaCar.uasset` 重新指向新载具资产并检验组件引用（仓库内容中无独立模块定义资产，16 个内置模块由 C++ 内置默认生成）。

### 8.3 新增 / 改写（类驱动）

- `CirrovaModules`：保留并收窄为 PT 侧模块执行运行时：`FCirrovaCommandBuffer`、`FCirrovaModuleExecutor` 接口、`FCirrovaOutputContract.h`、执行器辅助；删除旧注册表/配置/内置效应器的作者层参数机制（内置效应器执行器实现随策略迁入 `Cirrova`）。
- `CirrovaSimulation`：运行节点/端口表、物理内核接口与内置内核（由旧 Unit 迁移）、执行数据与构建器、1D 求解器、`FSimulator`、载荷与状态快照、基础类型。
- `Cirrova`：`UCirrovaModule`、模块端口/角色槽/输出声明结构、`UCirrovaPhysicsStrategy`、内置策略类（见 4.3）、内置模块类（Chassis/Suspension/SteeringKnuckle/Wheel/Engine/Motor/Axle/PtoTap/Differential/Gearbox/Clutch/Brake/Propeller/Thruster/Firework/Balloon/Umbrella/Aerofoil 等）、模块类目录、玩法策略基类与输出契约、`FCirrovaModuleGraphCompiler`；`FCirrovaDefinitionCompiler.*` / `FCirrovaCompiledVehicleDefinition` 重写（从模块实例派生轮/轴/驱动布局/角色/提供者/安装位姿/输入契约）；`CirrovaAuthoring.*`、`CirrovaAuthoringBlueprintLibrary.*`、`CirrovaAuthoringSessionBlueprint.*` 重写类型信息与校验/快照；`CirrovaGameplayBehavior.*` / `CirrovaGameplayBehaviorBlueprintLibrary.*` 运行时图修改走 JSON；`UCirrovaVehicleDefinition` 新图文档；`CirrovaVehicleComponent.h/.cpp`、`CirrovaVehicleRuntime.h`、`CirrovaVehicleAsync.cpp` 适配新内核 API 与公开句柄；默认四轮图模板。
- `CirrovaEditor`：`FCirrovaVehicleDefinitionAssetDefinition`（`UAssetDefinition` 注册替代 `FAssetTypeActions_Base`）；类目录面板数据；`CirrovaModuleGraphEdGraph.*`/`CirrovaModuleGraphNode.*`/`CirrovaModuleGraphSchema.*`/`CirrovaModuleGraphActions.*`/`CirrovaModuleGraphConnectionDrawingPolicy.*`、`CirrovaGraphLayout.*`、`CirrovaEditorController.*` 按实例契约改造；`SCirrovaNodePalette.*`/`SCirrovaGraphOutline.*`/`SCirrovaInputContractPanel.*`/`SCirrovaDiagnosticsPanel.*`/`SCirrovaGraphArea.*`/`SCirrovaInspectorPanel.*` 实现 UI 最终形态；`CirrovaInspectorProxy.*` 保留为节点级薄包装；`CirrovaEditorStyle.*` 单色表与清理；`CirrovaEditorModule.cpp` 注册清理；`CirrovaVehicleDefinitionValidator.*` 适配新模型。
- 示例/文档：`Content/CirrovaExample/Blueprints/NewCirrovaVehicleDefinition.uasset` 重建；README、README.zh-CN、`模块形态规范`、`api-ergonomics`、`载具资产编辑器*` 方案与 UI 文档中的 `CirrovaContainer`/模块定义/测试数量（157/5327/120 等）同步更新。

## 九、实施阶段

### Phase 0：方案定稿与本方案冻结

- 输出：本方案文档；确认实施顺序（不改代码）。

### Phase 1：模块改名与内核瘦身（`CirrovaSimulation`）

- `CirrovaContainer` → `CirrovaSimulation`：目录改名、`.uplugin`、`Build.cs` 依赖、导出宏、命名空间、文件名、include 全面更新。
- 拆除图容器与图编译：删除 `FGraph`/图校验/`ForkTopology`/`FExternalModule`；定义运行节点/端口表与执行数据构建 API；旧 Unit 先收敛为运行时内核类型，求解器与 `FSimulator` 保留。
- 适配 `Cirrova` 运行时直接使用内核数据结构（暂以上层旧模块图编译产物构造内核输入，保证可编译）。
- 验收：目标构建通过；内核/求解器可无头运行。

### Phase 2：类驱动模块与直接编译

- 新增 `UCirrovaModule` 基类、物理策略基类与全部内置策略/模块类、模块图实例节点存储、模块类目录。
- 删除 `UCirrovaModuleDefinition` 体系与旧 `CirrovaModules` 类型/注册表/内置效应器机制；执行器收敛到内核策略。
- 实现 `FCirrovaModuleGraphCompiler`：GT 校验 + 模块实例→运行节点/执行数据 + 玩法/表现计划。
- 显式模块化：悬挂/转向节/车轮/车体挂点/驾驶舱/分线全部显式；默认四轮图模板；一对一规则落地。
- 适配 `UCirrovaVehicleComponent`、载具异步、计划修订、网络预测桥接、快照与状态迁移；重写 `FCirrovaDefinitionCompiler` 与作者/运行时图编辑 JSON 格式。
- 验收：编辑器内新资产可创建、生成默认四轮图、编译并在 PIE 中驱动；无头核心测试通过。

### Phase 3：编辑器与 UI 最终形态

- EdGraph 投影按模块实例类契约生成引脚/标题/菜单；节点库与创建菜单改为模块类目录；移除定义覆盖 UI。
- 细节面板直显模块实例 + 节点薄包装；输入契约折叠/搜索/自适应字段；编译结果合并校验；资产注册 `UAssetDefinition`；颜色单表；LOCTEXT 清理；删除模块定义相关 UI/资产。
- 自测 Commandlet 重写适配新模型；编辑器走查默认四轮图、拖入模块、连线、替换类、蓝图模块、细节编辑、编译结果跳转、保存重开。
- 验收：编辑器自测通过；编辑器交互走查通过。

### Phase 4：测试、文档与清理

- 重写自动化场景（原 T115–T166 中依赖旧定义资产/容器图/外部模块的部分改为新模块契约场景，测试文件清单见 8.2）；`CORE` 自检（`CirrovaContainerSelfTests`）重写为 `CirrovaSimulation` 内核与直编测试；更新测试项数与检查数（README 当前记录为 156 场景 + CORE = 157/157、CORE 5327、编辑器自测 120）。
- 清理示例内容：用新模板重建 `NewCirrovaVehicleDefinition.uasset` 并验证 `BP_CirrovaCar.uasset`；更新 README、README.zh-CN、模块形态规范、api-ergonomics、编辑器三份方案文档及引用旧模块名/旧测试数量的说明文档。
- 验收：目标构建通过；`-CirrovaTest=ALL` 全通过；编辑器自测 Commandlet 通过；文档与新模型一致。

## 十、风险与处理

- **实例对象序列化/事务/撤销**：模块实例由 `UCirrovaModuleGraph` UObject 子对象持有（见 4.2），载具定义通过 `Instanced` 子对象引用；尽早验证保存/重开、复制粘贴、撤销重做、蓝图类替换与实例策略对象复制（`DuplicateObject`）；纯数据快照与 JSON 独立生成，不依赖 UObject 图值拷贝。
- **运行时图编辑与蓝图**：实例对象图不直接跨蓝图边界；`TrySetModuleGraph`（C++）走对象图，`TryLoadModuleGraphJson`/`TrySaveModuleGraphJson`/`RequestModuleGraphChange` 走规范 JSON（`ModuleClass` + 反射属性导出），快照版本 +1 并整份拒绝旧版本。
- **蓝图子类发现与 TypeId 稳定**：模块类目录需缓存；`TypeId` 在类默认值中显式声明并唯一校验；类改名不影响存档。
- **蓝图边界误用**：物理策略编译函数不暴露 `BlueprintNativeEvent`；校验阶段报错提示“蓝图只能配置原生物理策略”；自动化测试覆盖。
- **直接编译后的计划重建与重演**：删除图 fork/继承后，用稳定模块 `StableId` 重建执行数据并迁移载荷/执行器状态；以现有计划修订、重演、网络测试回归。
- **一次性改动面大**：按 Phase 分步提交，每阶段保持可构建；UE 编辑器占用 DLL 时使用 Live Coding 或关闭后完整构建。
- **旧内容资产**：不迁移；示例资产用模板重建，避免半旧半新数据。

## 十一、验证清单

- 构建：`CirrovaExampleEditor Win64 Development`（必要时先关闭编辑器）。
- 自动化：`UnrealEditor-Cmd.exe CirrovaExample.uproject -ExecCmds="Automation RunTests Cirrova;quit" -Unattended -NullRHI`（具体前缀按现有测试约定）；`-CirrovaTest=ALL`。
- 编辑器自测 Commandlet 与默认图生成、核心编辑操作。
- 真实编辑器走查：创建资产、节点库拖入模块类（含蓝图模块）、连接/断开/替换类、细节原生参数与物理策略曲线编辑、输入契约折叠搜索拖放、编译结果跳转、保存重开、PIE 驱动；发电机类蓝图模块挂轴负载验证发动机被拖。

## 十二、交叉核对记录（2026-01-02）

- 方案类名 `UCirrovaModule`、`UCirrovaPhysicsStrategy`、`FCirrovaModuleGraphCompiler`、`FCirrovaPhysicsKernel`、`FCirrovaModuleRuntimeSpec` 在当前源码中无同名冲突。
- 原方案遗漏 `CirrovaDefinitionCompiler.*` / `FCirrovaCompiledVehicleDefinition`（被 `CirrovaAuthoring` 与 `UCirrovaVehicleComponent` 使用）；已补入 Phase 2 与 8.3 的重写范围。
- `FCirrovaModuleNodeOverride` 不仅承载定义引用，还承载 `BehaviorOverrides` / `PresentationOverrides`；已按实例字段方案承接并列入删除。
- 公开头中 `CirrovaVehicleComponent.h` 暴露 `CirrovaContainer::FGraph`/`FNodeId`/`FPortId` 辅助 API，`CirrovaGameplayBehavior.h` 依赖旧 `CirrovaVehicleTopology.h` 与旧图文档，`CirrovaAuthoring*.h` 与 `CirrovaGameplayBehaviorBlueprintLibrary.h` 暴露旧图/旧模块定义签名；均已补入受影响接口与 8.2 清单。
- 运行时图编辑 API（`TrySetModuleGraph` / `TryLoadModuleGraphJson` / `TrySaveModuleGraphJson` / `RequestModuleGraphChange`）与 `FCirrovaModuleAssembly`/`FCirrovaBoundEffector` 计划结构需随新编译产物迁移；蓝图侧统一走 JSON。
- 内容资产核对：`Content/` 下无独立模块定义资产，仅 `NewCirrovaVehicleDefinition.uasset` 与 `BP_CirrovaCar.uasset` 需要重建/重指向；16 个内置模块来自 C++ 合成默认定义。
- 测试与文档核对：`CirrovaTests` 约 40 个场景源文件、`CirrovaContainerSelfTests.*` 与 `CirrovaEditorAssetSelfTestCommandlet.cpp` 需重写；`CirrovaEditorAssetSelfTestCommandlet.cpp` / `CirrovaAssetSettingsAnalysis.cpp` / `CirrovaEditorAssetUtils.*` 对模块定义有直接依赖；README 与既有方案文档中的 `CirrovaContainer`、旧定义资产、157/5327/120 等数字需同步更新。
- 依赖核对：`Cirrova.uplugin`、`Cirrova.Build.cs`、`CirrovaModules.Build.cs`、`CirrovaTests.Build.cs` 中的 `CirrovaContainer` 引用与 `CIRROVACONTAINER_API`/命名空间引用随改名更新；`CirrovaGameplayBehavior.h` 包含路径随新类型归属调整（`CirrovaModules` 依赖 `CirrovaSimulation` + `CirrovaEngine`，`Cirrova` 依赖 `CirrovaModules`/`CirrovaSimulation`/`CirrovaEngine`，无环）。
