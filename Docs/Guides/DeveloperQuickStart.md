# Cirrova 开发者快速开始

[设计法则](../api-ergonomics.md) · [实施方案](../Plans/API-Ergonomics.md) · [M8 实施证据](../Plans/API-Ergonomics-M8-Evidence.md) · [旧车迁移指南](LegacyMigrationGuide.md) · [M5 实施证据](../Plans/API-Ergonomics-M5-Evidence.md) · [M6 实施证据](../Plans/API-Ergonomics-M6-Evidence.md) · [M7 实施证据](../Plans/API-Ergonomics-M7-Evidence.md)

本文面向在 `CirrovaExample` 项目中首次使用 Cirrova 的开发者：从定义资产、实例绑定、模块与图、玩法行为、表现绑定到只读观测与诊断，给出按源码实际 API 编写的最小路径。文中区分**已实现并测试验证**与**受环境限制未验证**两部分；后者按 M7 证据如实列出，不把未执行的真实编辑器/Cook/打包流程写成已验证。

> 本文以 UE 5.9、Win64、`CirrovaExampleEditor` Development 构建和现有无头 `CirrovaTests` 场景为验证环境。API 人体工程学 M0–M7 已实现并留有实施证据；M8 已补充实现证据与文档（运行态水箱账本版本化快照保存/恢复由 `T151` 关闭；GT 阶段/队列/容器重分配/网络负载字节统计由 `T149` 覆盖），但 M8 条目 2 仍保持未勾选：专用服务器/双端 PIE 延迟丢包、客户端预测权威确认、联网结算与打包后运行等未验证，见 [M8 实施证据](../Plans/API-Ergonomics-M8-Evidence.md)。

## 1. 环境、构建目标与模块划分

### 1.1 项目与验证环境

| 项目 | 值 |
| :--- | :--- |
| 插件目录 | `D:/UnrealProjects/CirrovaExample/Plugins/Cirrova` |
| 宿主工程 | `D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject` |
| 验证地图 | `/Game/CirrovaExample/CirrovaExampleLevel` |
| 引擎与平台 | UE 5.9，Win64 |
| 开发目标 | `CirrovaExampleEditor` Win64 Development |

以下命令为当前构建入口（本机 UE 路径按实际安装位置替换）；最近留存的 Editor 构建日志为 `Saved/Logs/build-m8-r11-comments.log`（命名清理后构建，成功）：

```text
"C:/Users/TrifingZW/Epic Games/UE_5.9/Engine/Build/BatchFiles/Build.bat" CirrovaExampleEditor Win64 Development -Project="D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -WaitMutex -FromMsBuild > Saved/Logs/build-m8-r11.log 2>&1
```

M7 证据验证了非 Editor 目标可在**编译/链接期**排除 `CirrovaEditor` 与 `UnrealEd`/`DataValidation` 依赖（留存日志 `Saved/Logs/build-m7-game.log`、`Saved/Logs/build-m7-shipping.log`）：

```text
"C:/Users/TrifingZW/Epic Games/UE_5.9/Engine/Build/BatchFiles/Build.bat" CirrovaExample Win64 Development -Project="D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -WaitMutex -FromMsBuild > Saved/Logs/build-m7-game.log 2>&1
"C:/Users/TrifingZW/Epic Games/UE_5.9/Engine/Build/BatchFiles/Build.bat" CirrovaExample Win64 Shipping -Project="D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -WaitMutex -FromMsBuild > Saved/Logs/build-m7-shipping.log 2>&1
```

> 编译成功只证明依赖边界；**打包后的 Development/Shipping 可执行文件运行未验证**，见 §6。

### 1.2 插件模块划分

`Cirrova.uplugin` 当前注册的模块如下（`CirrovaEditor` 为 `Editor` 类型，`CirrovaTests` 为 `DeveloperTool` 类型）：

| 模块 | 类型 | 职责与边界 | 关键文件 |
| :--- | :--- | :--- | :--- |
| `CirrovaContainer` | Runtime | 纯 C++ 端口图、编译器与仿真容器；不持有 UObject、角色或表现策略。 | `Source/CirrovaContainer/Public/CirrovaContainerGraph.h`、`CirrovaContainerCompiler.h` |
| `CirrovaEngine` | Runtime | 纯 C++ 物理模型（轮胎、悬挂、传动、转向、气动等），可独立测试。 | `Source/CirrovaEngine/Public/CirrovaEngine*.h` |
| `CirrovaModules` | Runtime | 模块类型注册表、模块执行器契约、命令缓冲、模块图文档与内置模块；不反向依赖 `Cirrova`。 | `Source/CirrovaModules/Public/CirrovaModuleRegistry.h`、`CirrovaModule.h`、`CirrovaModuleGraphDocument.h`、`CirrovaOutputContract.h` |
| `Cirrova` | Runtime | UObject 载具层：`UCirrovaVehicleComponent`、`UCirrovaVehicleDefinition`、角色契约、观测、玩法行为、表现绑定、纯 C++ 编写层与诊断。 | `Source/Cirrova/Public/CirrovaVehicleComponent.h`、`CirrovaVehicleDefinition.h`、`CirrovaRoleContract.h`、`CirrovaAuthoring.h`、`CirrovaDiagnostics.h` |
| `CirrovaEditor` | Editor | 仅编辑器目标加载：定义资产工厂、资产类型动作、可停靠 Slate 编辑面板、命令与校验器。依赖 `UnrealEd`/`DataValidation`/`Slate` 等。 | `Source/CirrovaEditor/Public/CirrovaVehicleDefinitionFactory.h`、`SCirrovaAuthoringPanel.h`、`CirrovaVehicleDefinitionValidator.h` |
| `CirrovaTests` | DeveloperTool | 无头测试场景（`T114`–`T151`）、测试夹具、测试用模块/行为扩展与水箱账本快照存档恢复（`T151`）。 | `Source/CirrovaTests/Private/CirrovaTestScenario*.cpp`、`CirrovaTestDefinitionActors.h` |

运行时代码不要依赖 `CirrovaEditor`；编写/校验逻辑在 `Cirrova` 的 `CirrovaAuthoring` 纯 C++ 命名空间中，编辑器模块与无头测试复用同一实现（见 `Source/Cirrova/Public/CirrovaAuthoring.h`）。

### 1.3 无头验证入口

现有测试通过 `CirrovaTests` 的测试世界子系统运行，只在 Game/PIE 世界且带 `CirrovaTest` 参数时启用，固定 60 Hz 逻辑帧。M7 证据中的启动形式：

```text
UnrealEditor-Cmd.exe "D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=T140,T141,T142,T143,T144 -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput
```

- 输出报告默认在 `Saved/CirrovaTests/<时间戳>/`（`report.json`、`summary.txt` 等），日志在 `Saved/Logs/`。
- `-CirrovaTest=ALL` 运行全量。当前（命名清理后复跑，含 `T145`–`T151`）实测 **131/148 通过**，17 个失败为既定环境失败清单（关卡常驻旧车导致绝对注册数/约束数 +1 或依赖绝对数超时）：`T0`、`T10`、`T25`、`T27`、`T28`、`T30`、`T31`、`T33`、`T34`、`T35`、`T36`、`T56`、`T62`、`T64`、`T70`、`T77`、`T110`；`T106` 指标 `2.320965528488159`、`T121`、`CORE`、`T131`–`T151` 通过。日志/报告见 `Saved/Logs/M8-r11-rename-ALL.log` 与 `Saved/CirrovaTests/20261229-134101/report.json`。
- 无头运行没有渲染、音频与编辑器图形界面；失败场景是否通过以报告/日志中的统计为准（M0/M1 证据指出该命令行返回码可能仍为 0）。逐场景覆盖见 §5。

## 2. 从零到可运行的两个最小路径

Cirrova 同时支持两条入口：

1. **旧组件配置路径**：不设置 `VehicleDefinition`，继续使用组件上的 `WheelConfigs`、`Modules`、已接受模块图/控制图与旧 `VisualBindings`。该路径在 M0–M7 回归中保持可用。
2. **定义资产路径**：在载具蓝图资产中声明角色、默认提供者、轮配置、可选模块图/控制图；每个 Actor 组件只提供资产引用、安装绑定与合法覆盖。

两条路径共享校验器与运行时入口。**禁止**把定义资产与旧组件的完整拓扑静默叠加；资产模式下旧的 `TrySetModules`/`TrySetModuleGraph`/`TrySetControlGraph` 只允许显式开放的无损子图，否则返回冲突诊断（M2/M7 实测）。

## 3. 步骤化快速开始

### 步骤 1：准备或创建 `UCirrovaVehicleDefinition`

`UCirrovaVehicleDefinition` 是 `UDataAsset`（[CirrovaVehicleDefinition.h](../../Source/Cirrova/Public/CirrovaVehicleDefinition.h)），保存：

| 字段 | 说明 |
| :--- | :--- |
| `SchemaVersion` | 定义 schema 版本；当前仅支持 `1`。 |
| `ContractFamily` / `ContractVersion` | 契约族与版本，用于跨资产复用兼容诊断。 |
| `Preset` | 拓扑预设；当前仅 `ECirrovaVehiclePreset::Wheeled`。 |
| `RoleDeclarations` | `TArray<FCirrovaRoleDeclaration>`：角色名与角色类型（当前 `ECirrovaRoleType::Wheel`）。 |
| `RoleProviderBindings` | `TArray<FCirrovaRoleProviderBinding>`：角色 → 提供者种类 + 稳定 ID（轮为 `StableId` 非负整数，对应 `FCirrovaWheelConfig::StableId`）。 |
| `WheelConfigs` | `TArray<FCirrovaWheelConfig>`：轮参数；`MountLocation` 由实例安装绑定在应用时覆盖并冻结。 |
| `Axles` / `DriveLayout` | 轴配置与驱动布局（`ECirrovaDriveLayout`，如 `AWD`）。 |
| `bUseModuleGraph` / `ModuleGraph` | 可选模块图文档 `FCirrovaModuleGraphDocument`。 |
| `bUseControlGraph` / `ControlGraph` | 可选控制图文档 `FCirrovaControlGraphDocument`。 |

资产**不保存**关卡 Actor 引用、组件指针、安装几何、运行时转速、库存或句柄。角色名是稳定语义名，显示名与角色 ID 分离；禁止按同名或同为 `float` 自动兼容不同字段语义。

编辑器侧已实现并编译 `UCirrovaVehicleDefinitionFactory`（使资产可从内容浏览器/工厂创建）与 `UCirrovaVehicleDefinitionAssetTypeActions`（注册资产类型动作并打开编写面板）。真实编辑器点击创建流程未验证（见 §6）；在 C++ 或测试中可直接 `NewObject<UCirrovaVehicleDefinition>(Outer)` 构造并赋值。最小构造方式如下：

```cpp
#include "CirrovaVehicleDefinition.h"

UCirrovaVehicleDefinition* CreateFrontWheelDefinition(UObject* Outer)
{
    UCirrovaVehicleDefinition* Definition = NewObject<UCirrovaVehicleDefinition>(Outer);
    Definition->SchemaVersion = 1;
    Definition->ContractFamily = FName(TEXT("Cirrova.Default"));
    Definition->ContractVersion = 1;
    Definition->Preset = ECirrovaVehiclePreset::Wheeled;
    Definition->DriveLayout = ECirrovaDriveLayout::AWD;

    const FName RoleNames[] = {
        FName(TEXT("FrontLeft")), FName(TEXT("FrontRight")),
        FName(TEXT("RearLeft")),  FName(TEXT("RearRight"))
    };

    for (int32 Index = 0; Index < UE_ARRAY_COUNT(RoleNames); ++Index)
    {
        FCirrovaRoleDeclaration Declaration;
        Declaration.RoleName = RoleNames[Index];
        Declaration.Type = ECirrovaRoleType::Wheel;
        Definition->RoleDeclarations.Add(Declaration);

        FCirrovaRoleProviderBinding Provider;
        Provider.RoleName = RoleNames[Index];
        Provider.ProviderKind = ECirrovaRoleProviderKind::Wheel;
        Provider.StableId = 17 + Index; // 与 WheelConfigs[i].StableId 保持一致
        Definition->RoleProviderBindings.Add(Provider);

        FCirrovaWheelConfig Wheel;
        Wheel.StableId = 17 + Index;
        Wheel.bSteerable = (Index < 2);
        Definition->WheelConfigs.Add(Wheel);
    }
    return Definition;
}
```

> 规则：角色名不得重复、提供者映射必须指向已声明角色、提供者稳定 ID 必须为非负且对应轮配置；`RoleDeclarations` 中的角色都必须有提供者映射或由实例覆盖。轮 `WheelConfigs[i].StableId` 允许 `-1`（按配置索引解析）或非负值，生效 ID 必须唯一。完整诊断码见 `CirrovaDefinitionCompiler.cpp`（如 `Definition.DuplicateRoleDeclaration`、`Definition.RoleUnbound`、`Definition.DuplicateWheelStableId`、`Definition.ProviderStableIdInvalid` 等）。

### 步骤 2：在 Actor 组件上绑定定义与每实例安装绑定

`UCirrovaVehicleComponent`（[CirrovaVehicleComponent.h](../../Source/Cirrova/Public/CirrovaVehicleComponent.h)）持有：

| 属性 | 用途 |
| :--- | :--- |
| `VehicleDefinition` | 可选定义资产；为空时继续旧组件配置。 |
| `RoleMountBindings` | 每实例安装绑定 `FCirrovaRoleMountBinding`：来源可为显式底盘局部 `ExplicitLocal`、`Socket` 或 `Component`（场景组件）。**安装位姿只在应用定义时采样并冻结为底盘局部**，之后移动挂点不会自动改变除非重新应用。 |
| `RoleProviderBindings` | 无定义时为旧映射；有定义时作为同角色的实例覆盖。 |
| `RoleDeclarations` | 无定义时为旧声明；有定义时以资产为准。 |

三种安装源字段：

- `SourceKind = ECirrovaRoleMountSourceKind::ExplicitLocal` 且 `Space = ECirrovaRoleMountSpace::ChassisLocal`：使用 `LocalTransform`（cm）。
- `SourceKind = Socket`：使用 `SocketName` 与可选 `SourceComponent` 在 Owner 内解析；多候选/缺失报 `Mount.SocketAmbiguous`/`Mount.SocketMissing`，不会随便取第一个。
- `SourceKind = Component`：使用 `SourceComponent`；失效/错误 Owner/错误空间分别有 `Mount.SourceMissing`/`Mount.WrongOwner`/`Mount.SpaceMismatch` 等诊断。

应用与诊断入口（均为源码实际声明）：

```cpp
// 静态校验 + 当前实例安装解析；不修改组件或运行中的车辆
TArray<FCirrovaDefinitionDiagnostic> ValidateVehicleDefinition(UCirrovaVehicleDefinition* Definition) const;

// 应用定义；失败不改变运行中车辆
bool TryApplyVehicleDefinition(UCirrovaVehicleDefinition* Definition, TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics);

// 移除定义并恢复应用前的旧组件配置；失败保留当前定义与车辆
bool TryClearVehicleDefinition(TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics);

// 最近一次校验/应用/清除诊断；是否处于资产模式；当前生效资产
TArray<FCirrovaDefinitionDiagnostic> GetDefinitionDiagnostics() const;
bool HasActiveVehicleDefinition() const;
UCirrovaVehicleDefinition* GetActiveVehicleDefinition() const;

// 有效提供者绑定及其来源（AssetDefault / InstanceOverride / ComponentLegacy）
bool TryGetEffectiveRoleBinding(FName RoleName, FCirrovaEffectiveRoleBinding& OutBinding) const;
// 已冻结的安装位姿（底盘局部 cm）
bool TryGetResolvedRoleMountPose(FName RoleName, FTransform& OutChassisLocal) const;
```

两种应用时机：

- **BeginPlay 前**：在 Actor 组件上直接设置 `VehicleComponent->VehicleDefinition = MyDefinition;` 并填好 `RoleMountBindings`，组件初始化时自动解析。
- **运行中**：调用 `TryApplyVehicleDefinition`。失败时保留旧配置与运行状态（T117 验证旧句柄、哈希与模块修订不变）；同一资产重复应用具有幂等性；`TryClearVehicleDefinition` 清除后回到应用前的旧路径配置。

最小应用代码（完整四轮绑定示例见 §4 整合的最小 C++ 示例）：

```cpp
TArray<FCirrovaDefinitionDiagnostic> Diagnostics;
if (!VehicleComponent->TryApplyVehicleDefinition(Definition, Diagnostics))
{
    for (const FCirrovaDefinitionDiagnostic& Diag : Diagnostics)
    {
        UE_LOG(LogTemp, Warning, TEXT("[%s] role=%s field=%s expected=%s actual=%s suggestion=%s %s"),
            *Diag.Code.ToString(), *Diag.RoleName.ToString(), *Diag.FieldName.ToString(),
            *Diag.Expected, *Diag.Actual, *Diag.SuggestedAction, *Diag.Message);
    }
}
```

常见定义/安装诊断（源码 `CirrovaDefinitionCompiler.cpp`/`CirrovaBindingResolver.cpp` 定义）：

| 诊断码 | 触发场景 | 处理建议 |
| :--- | :--- | :--- |
| `Definition.Null` | 传入空定义 | 检查资产引用。 |
| `Definition.SchemaVersion` / `Definition.ContractVersion` | 版本不受支持或非法 | 用显式迁移或修正资产版本。 |
| `Definition.RoleTableEmpty` / `Definition.RoleNameInvalid` | 角色表缺失或角色名非法 | 补齐角色声明。 |
| `Definition.DuplicateRoleDeclaration` / `Definition.RoleUnbound` | 重复角色或角色无提供者 | 去重并补提供者或实例覆盖。 |
| `Definition.ProviderNotInPreset` / `Definition.ProviderStableIdInvalid` | 提供者不在当前预设或稳定 ID 非法 | 让 `StableId` 对齐轮配置中的非负 ID。 |
| `Mount.BindingMissing` / `Mount.DuplicateBinding` | 角色缺少/重复安装绑定 | 每个必需角色提供恰好一个安装源。 |
| `Mount.SocketMissing` / `Mount.SocketAmbiguous` | Socket 缺失或命中多个候选 | 显式指定 `SourceComponent`/`SocketName` 或改用其他安装源。 |
| `Mount.SourceMissing` / `Mount.WrongOwner` | 来源组件缺失或不属于该 Actor | 检查引用与 Owner。 |
| `Mount.SpaceMismatch` | 显式位姿使用了不支持的 `Space` | `ExplicitLocal` 使用 `ChassisLocal`。 |
| `Mount.InvalidTransform` | 位姿非有限值 | 修正数值。 |
| `Role.DuplicateDeclaration` / `Role.InvalidStableId` | 角色表自身非法 | 修正声明/提供者。 |

覆盖优先级（M2 实测）：资产默认值 < 合法实例覆盖 < 已接受的运行时补丁；同层冲突拒绝，来源可经 `TryGetEffectiveRoleBinding` 查询。资产模式下的旧写入口 `TrySetModules`/`TrySetModuleGraph`/`TrySetControlGraph` 被拒绝（T117），避免资产与旧组件拓扑静默叠加。

### 步骤 3：注册或复用模块类型，配置模块图/控制图

#### 3.1 模块注册表

`FCirrovaModuleRegistry` 位于 `CirrovaModules`（[CirrovaModuleRegistry.h](../../Source/CirrovaModules/Public/CirrovaModuleRegistry.h)），在游戏线程注册，内置模块随 `CirrovaModules` 启动注册（见 `CirrovaModulesModule.cpp`）。当前实际注册的内置模块类型为：

| 模块类型 | 来源 |
| :--- | :--- |
| `Firework` | `RegisterCirrovaFireworkModule` |
| `Thruster` | `RegisterCirrovaThrusterModule`（`SignalEffector`，端口 0 `Trigger`） |
| `Balloon` | `RegisterCirrovaBalloonModule` |
| `Umbrella` | `RegisterCirrovaUmbrellaModule` |
| `Propeller` | `RegisterCirrovaPropellerModule`（命名端口 `Trigger` / `Shaft`，多模式） |
| `Aerofoil` | `RegisterCirrovaAerofoilModule` |

> 注意：`Engine` 在标准拓扑中是内置动力源节点（`CirrovaTopology::ENodeKind::Engine`），**不是**已注册的模块类型。模块图中的 `TypeId` 必须是注册表中存在的类型；M5 测试里的 `TargetModuleType = "Engine"` 仅用于纯 GT 行为作用域（`bRequiresPhysicsModule = false`）。`CirrovaTests` 另外注册 `Pump` / `PumpGovernor` / `PumpBudgetHog` 作为测试扩展示例，不进入内核或内置模块列表。

注册入口：

```cpp
bool Register(const FCirrovaModuleTypeDescriptor& Descriptor, FCirrovaModuleFactory Factory);
bool IsRegistered(FName TypeId) const;
bool GetDescriptor(FName TypeId, FCirrovaModuleTypeDescriptor& OutDescriptor) const;
bool ValidateParameters(FName TypeId, const TMap<FName, float>& Parameters, FString& OutError) const;
void GetRegisteredTypes(TArray<FName>& OutTypes) const;
```

描述符 `FCirrovaModuleTypeDescriptor` 声明：`TypeId`、`GraphTypeId`（非零且唯一）、`ExecutionClass`、`Ports`（端口 0 必须是名为 `Trigger` 的标量信号输入，其余端口用 `Name` 供图文档命名连接）、`Modes`（`ModeId`、`Priority`、`ClassMask`、`RequiredCapabilities`、`RequiredPorts`/`ForbiddenPorts`）、`Parameters`（当前仅有限 `float`，支持默认值、范围与排他边界）、`Outputs`（键、采样阶段 `ECirrovaSamplePhase`、单位 `ECirrovaOutputUnit`、连续性、连接需求、语义）。参数 schema 之外的键、非有限值、越界值会被拒绝。

最小注册示例（工厂需返回 `TUniquePtr<FCirrovaModuleExecutor>`；执行器为物理线程对象，不得访问 UObject/UWorld）：

```cpp
#include "CirrovaModuleRegistry.h"
#include "CirrovaModule.h"
#include "CirrovaCommandBuffer.h"

class FMyGainExecutor final : public FCirrovaModuleExecutor
{
public:
    explicit FMyGainExecutor(const FCirrovaModuleConfig& Config)
        : Gain(Config.GetParameter(FName(TEXT("Gain")), 1.0f))
    {
    }

    virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
    {
        (void)Context;
        (void)Commands;
        // 示例：在此读取 Context.Shafts / Context.SignalInputs，并提交力/轴扭矩等命令。
    }

    virtual void GetOutputDeclarations(TArray<FCirrovaModuleOutputSchema>& Out) const override
    {
        FCirrovaModuleOutputSchema Schema;
        Schema.Key = FName(TEXT("LastGain"));
        Schema.Phase = ECirrovaSamplePhase::PostSolveResult;
        Schema.Unit = ECirrovaOutputUnit::None;
        Out.Add(Schema);
    }

private:
    float Gain = 1.0f;
};

void RegisterMyGainModule()
{
    FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
    if (Registry.IsRegistered(FName(TEXT("MyGain")))) { return; }

    FCirrovaModuleTypeDescriptor Descriptor =
        FCirrovaModuleTypeDescriptor::SignalEffector(FName(TEXT("MyGain")), 9901);
    Descriptor.Parameters.Add(FCirrovaParameterSchema(
        FName(TEXT("Gain")), 1.0f, 0.0f, 10.0f, TEXT(""), TEXT("示例增益")));

    Registry.Register(
        Descriptor,
        [](const FCirrovaModuleConfig& Config) -> TUniquePtr<FCirrovaModuleExecutor>
        {
            return MakeUnique<FMyGainExecutor>(Config);
        });
}
```

> 模块注册必须在运行态创建模块实例前完成（`CirrovaModules` 在自身模块启动时注册内置类型；项目扩展可在自己的模块启动时追加）。更多参考实现见 `Source/CirrovaTests/Private/CirrovaTestPumpExample.cpp` 中的 `RegisterTestPumpExampleModules()`。

#### 3.2 模块图文档 `FCirrovaModuleGraphDocument`

`FCirrovaModuleGraphDocument`（[CirrovaModuleGraphDocument.h](../../Source/CirrovaModules/Public/CirrovaModuleGraphDocument.h)）保存：

- `SchemaVersion`（`CirrovaModuleGraph::SchemaVersion`）、`AssemblyId`。
- `Sources`：`StableId` + 命名控制通道 `Channel`。
- `Modules`：`StableId`、`TypeId`、`TypeVersion`（`CirrovaModuleGraph::EffectorTypeVersion`）、`bEnabled`、`LocalTransform`、`Parameters`。
- `Edges`：`Source`/`Target` 节点 ID + `Port` 名；控制边为 `SourcePort`（`"Level"`）到模块 `SinkPort`（`"Trigger"`），机械边为宿主锚点到模块的 `ShaftPort`（`"Shaft"`）。
- `Anchors`：宿主机械锚点名（标准宿主可用锚点为 `Pto1`、`Pto2`、`Pto3`，见 `CirrovaAuthoring::GetStandardHostAnchors()`）。

约束：`MaxFanout = 64`、`MaxAnchors = 8`；节点 ID 在文档内唯一；类型未注册、端口未知、模式冲突（如 `Propeller` 同时接 `Trigger` 与 `Shaft`）、缺宿主锚点、参数越界均产生诊断。结构校验入口 `ValidateWithDiagnostic` 与运行时 `Submit` 共享实现；编写层 `CirrovaAuthoring::ValidateModuleGraphForHost(Document, HostAnchors)` 还会用与运行时相同的预览编译路径返回端口/模式/执行类别/预览修订，`SuggestModuleConnections` 返回逐条有效/冲突文本原因（T140 实测）。

在定义资产上使用：

```cpp
Definition->bUseModuleGraph = true;
Definition->ModuleGraph = MyModuleGraph; // Define->ModuleGraph.ValidateWithDiagnostic 可先自查
```

在组件上（无资产或允许的旧写入口）：

```cpp
FString Error;
if (!VehicleComponent->TrySetModuleGraph(ModuleGraph, Error))
{
    UE_LOG(LogTemp, Warning, TEXT("模块图被拒绝：%s"), *Error);
}
```

`TrySetModuleGraph` 成功仅表示 GT 接受，不表示 PT 已切换；用 `GetAppliedModuleRevision()`（已生效修订）和 `GetConfirmedModuleRevision()`（GT 已确认修订）区分。`TrySaveModuleGraphJson` / `TryLoadModuleGraphJson` 用于 GT 最近接受文档的 JSON 读写；资产模式下旧写入口会按冲突规则拒绝。

#### 3.3 控制图文档 `FCirrovaControlGraphDocument`

`FCirrovaControlGraphDocument`（[CirrovaControlGraph.h](../../Source/Cirrova/Public/CirrovaControlGraph.h)）独立于物理图，只在游戏线程编译与求值，输出通过命名通道映射到物理图触发输入：

- 节点 `FCirrovaControlGraphNode`：`StableId`、`Type`、`Operation`、`Parameters`、仅 Output 节点使用的 `Channel`、仅 Input/Sensor 使用的 `Sensor`、仅 StateMachine 使用的 `Transitions`。
- 节点类型常量：`CirrovaControlGraph::TypeInput`、`TypeConstant`、`TypeMath`、`TypeLogic`、`TypeControl`、`TypeOutput`。
- 端口名：`PortOut` 唯一输出；输入 `PortA`/`PortB`/`PortC`。
- 尺寸上限：`MaxNodes = 128`、`MaxEdges = 256`、`MaxParameters = 16` 等；反馈环必须经过 `Delay` 或 `Memory` 节点，`FCirrovaControlGraph::Compile` 检查该合法性。
- 热替换时 `FCirrovaControlGraph::MigrateStateFrom` 只对同 `StableId` 且同运算节点保留兼容状态（PID 积分历史、Delay 缓冲等），其余按确定性规则重置。

在定义资产上设置 `bUseControlGraph` 与 `ControlGraph`；或在组件上调用 `TrySetControlGraph` / `TryLoadControlGraphJson` / `TrySaveControlGraphJson`。控制图校验/编译失败时保留上一份文档、状态与输出（对应 `LastControlGraphError`）。控制图负责持续数据流与命名通道，带副作用的交互/库存/伤害仍应放在玩法行为中。

### 步骤 4：编写 GT 玩法行为

`UCirrovaGameplayBehavior`（[CirrovaGameplayBehavior.h](../../Source/Cirrova/Public/CirrovaGameplayBehavior.h)）是游戏线程行为策略基类。模板只保存配置；组件按（车辆、模块、行为 ID）复制实例并管理生命周期：

```text
解析 OnResolve → 激活 OnActivate → 消费 OnEvaluate / OnTimer → 停用 OnDeactivate → 释放 OnRelease
```

关键配置属性：

| 属性 | 说明 |
| :--- | :--- |
| `BehaviorId` | 行为稳定 ID；与目标模块组合成实例键。 |
| `TargetModuleType` | 目标模块类型或纯 GT 作用域类型。 |
| `TargetModuleStableId` | 目标模块稳定 ID；`0` 表示模块类型内的独立 GT 作用域。 |
| `Order` | 同模块内确定性顺序（越小越先）。 |
| `bRequiresPhysicsModule` | `true` 时只在修订包含目标物理模块时生成槽位；`false` 为纯 GT 作用域，不生成物理节点。 |
| `ClaimedResources` | 独占资源键；同层后序冲突行为激活被拒绝并诊断 `Behavior.ResourceConflict`。 |
| `RequiredCapabilities` | 所需能力位（`CirrovaGameplayCapability::Observation`、`ContinuousControl`、`DiscreteAction`、`ProjectCall`、`RadialDamage`、`RadialImpulse`、`PredictionCompatible`）；不足时拒绝并诊断。 |

声明式订阅（代替每帧 Tick）：重写 `GetSubscriptions`，添加 `FCirrovaGameplaySubscription`，`Kind` 为 `Observation`/`ModuleOutput`/`Event`，`Key` 为观测键/模块输出键/事件键，模块输出可带 `ModuleStableId`。宿主只在订阅源变化、首次激活或事件到达时调用 `OnEvaluate`（T131 实测值不变时求值次数不增加）。

行为上下文 `FCirrovaGameplayBehaviorContext` 提供：

- 只读：`TryReadObservation(Key, OutSample)`、`TryReadModuleOutput(ModuleStableId, Key, OutValue)`、`TryGetGameplayFlag`/`SetGameplayFlag`。
- 持续控制：`RequestControl(Channel, Value)`、`ClearControl(Channel)`（在后续输入步生效；也支持 `CirrovaInput::Throttle()`/`CirrovaInput::Gear()` 等标准通道）。
- 离散动作/项目能力：`RequestDiscreteAction(ActionKey, RequestId, Value)`、`RequestRadialDamage(Origin, RadiusCm, BaseDamage, RequestId)`、`RequestRadialImpulse(Origin, RadiusCm, Strength, RequestId)`、`CallProject(FunctionKey, RequestId, Payload)`；同一 `RequestId` 重复请求被去重（`Behavior.DuplicateRequest`）。
- 事件与计时：`EmitEvent(EventKey, RequestId, Value)`、`ScheduleTimer(TaskId, DelaySeconds)`、`CancelTimer(TaskId)`；模板/CDO/`OnResolve` 阶段禁止启动计时器（`Behavior.TimerNotActive`），计时器只在激活态由宿主管理。
- 延迟请求：`RequestModuleGraphChange(Document)`、`RequestDestroyActor()` 进入队列，在下一安全边界处理，不重入当前遍历（T134 `bReentered=false`）。

宿主侧配置入口（[CirrovaVehicleComponent.h](../../Source/Cirrova/Public/CirrovaVehicleComponent.h)）：

```cpp
// 模板（不会在模板上启动计时器）
void SetGameplayBehaviorTemplates(const TArray<UCirrovaGameplayBehavior*>& Templates);
void ClearGameplayBehaviorTemplates();
TArray<UCirrovaGameplayBehavior*> GetGameplayBehaviorTemplates() const;
void SetGameplayEnabled(bool bEnabled);

// 实例/订阅/计时器/诊断查询
int32 GetGameplayBehaviorInstanceCount() const;
int32 GetGameplaySubscriptionCount() const;
int32 GetGameplayTimerCount() const;
TArray<FCirrovaGameplayDiagnostic> GetGameplayDiagnostics() const;
bool GetGameplayBehaviorState(FName ModuleType, int64 ModuleStableId, FName BehaviorId, ECirrovaBehaviorLifecycleState& OutState) const;
class UCirrovaGameplayBehavior* FindGameplayBehaviorInstance(FName ModuleType, int64 ModuleStableId, FName BehaviorId) const;
TArray<FCirrovaGameplayEvent> GetGameplayEvents() const;
TMap<FName, float> GetGameplayControlRequests() const;
void SetGameplayValue(FName Key, float Value);
bool TryGetGameplayValue(FName Key, float& OutValue) const;

// 项目能力注入
void AddGameplayObservationProvider(FName ProviderId, UObject* Owner, TFunction<bool(FName Key, float& OutValue)> Query);
void SetGameplayDamageHandler(TFunction<void(const FCirrovaGameplayDamageRequest&)> Handler);
void SetGameplayImpulseHandler(TFunction<void(const FCirrovaGameplayImpulseRequest&)> Handler);
void SetGameplayDiscreteActionHandler(TFunction<void(const FCirrovaGameplayDiscreteActionRequest&)> Handler);
void SetGameplayProjectCallHandler(TFunction<bool(const FCirrovaGameplayProjectCall&)> Handler);
void ClearGameplayProjectHandlers();
```

最小行为示例（与 `T133` 过热保护思路一致，使用项目提供的 `Engine.TemperatureC` 观测键）：

```cpp
#include "CirrovaGameplayBehavior.h"

UCLASS()
class UMyOverheatProtectionBehavior : public UCirrovaGameplayBehavior
{
    GENERATED_BODY()

public:
    UPROPERTY(EditAnywhere, Category = "Example")
    float ThresholdC = 100.0f;

    virtual void GetSubscriptions(TArray<FCirrovaGameplaySubscription>& OutSubscriptions) const override
    {
        FCirrovaGameplaySubscription Subscription;
        Subscription.Kind = ECirrovaGameplaySubscriptionKind::Observation;
        Subscription.Key = FName(TEXT("Engine.TemperatureC"));
        OutSubscriptions.Add(Subscription);
    }

    virtual void OnActivate(FCirrovaGameplayBehaviorContext& Context) override
    {
        Context.SetGameplayFlag(FName(TEXT("Engine.Protected")), false);
        bWasHot = false;
    }

    virtual void OnEvaluate(FCirrovaGameplayBehaviorContext& Context) override
    {
        FCirrovaObservationSample Sample;
        const bool bValid = Context.TryReadObservation(FName(TEXT("Engine.TemperatureC")), Sample)
            && Sample.bValid;
        const bool bHot = bValid && Sample.Value >= ThresholdC;
        Context.SetGameplayFlag(FName(TEXT("Engine.Protected")), bHot);
        if (bHot && !bWasHot)
        {
            Context.EmitEvent(FName(TEXT("Engine.OverheatCondition")), 0, Sample.Value);
        }
        bWasHot = bHot;
    }

    virtual void OnDeactivate(FCirrovaGameplayBehaviorContext& Context) override
    {
        Context.SetGameplayFlag(FName(TEXT("Engine.Protected")), false);
        bWasHot = false;
    }

private:
    bool bWasHot = false;
};
```

安装模板与项目观测提供者：

```cpp
UMyOverheatProtectionBehavior* Template = NewObject<UMyOverheatProtectionBehavior>(VehicleComponent);
Template->BehaviorId = FName(TEXT("OverheatProtection"));
Template->TargetModuleType = FName(TEXT("Engine"));
Template->TargetModuleStableId = 0;
Template->bRequiresPhysicsModule = false; // 纯 GT 作用域，不生成物理节点
Template->Order = 10;

VehicleComponent->AddGameplayObservationProvider(
    FName(TEXT("Project.Engine")),
    VehicleComponent,
    [](FName Key, float& OutValue)
    {
        if (Key != FName(TEXT("Engine.TemperatureC"))) { return false; }
        OutValue = 80.0f; // 项目实际应返回当前发动机温度
        return true;
    });

VehicleComponent->SetGameplayBehaviorTemplates({ Template });
```

边界：

- 行为基类的生命周期/订阅/请求为 C++ 虚函数；蓝图子类可承载配置数据，但没有蓝图事件图生命周期节点（M5 证据），模板通过组件属性/`SetGameplayBehaviorTemplates` 等 C++ 入口配置。
- `CirrovaGameplayCapability::PredictionCompatible` 当前不由宿主提供，声明该能力的模板激活会被显式拒绝并产生 `Behavior.UnsupportedCapability`；径向伤害/冲量/离散动作只在 GT 经项目处理器提交一次，属于非回滚权威路径（M5 证据）。
- 缺少项目处理器时，对应请求被显式拒绝并产生诊断；项目可在处理器中调用现有爆炸组件/伤害接口，无需实现 `FCirrovaModuleExecutor`。
- 事件/诊断有容量上限（事件日志每次运行 256 条、诊断 128 条、每行为计时器 32 个、单帧事件链 256），超出产生 `Behavior.EventLimit` 等诊断。

### 步骤 5：配置表现绑定

`FCirrovaPresentationBinding`（[CirrovaPresentationBinding.h](../../Source/Cirrova/Public/CirrovaPresentationBinding.h)）把只读结果映射到表现目标：

- 来源 `ECirrovaPresentationSource`：`WheelTravel`、`WheelSteerAngle`、`WheelSpinAngle`、`WheelInContact`、`WheelContactPoint`、`WheelSlipRatio`、`WheelOmega`、`EngineRPM`、`VehicleSpeedKmh`、`GameplayValue`（`DataKey` 指定键）。
- 目标 `ECirrovaPresentationTargetKind`：`SceneComponentTransform`、`SceneComponentVisibility`、`AudioParameter`、`CustomTarget`（实现 `ICirrovaPresentationTarget::OnPresentationSample` 的 UObject/蓝图）。
- 角色来源（车轮类）必须指向已声明角色；同一目标被多个绑定写入会以 `Presentation.DuplicateWriter` 拒绝；指向模拟物理底盘等目标会以 `Presentation.SimulatingTarget` 拒绝。
- 表现与碰撞抑制分离：表现只操作非物理模拟场景组件、音频参数或自定义目标；旧 `VisualBindings` 仍单独负责视觉与碰撞抑制，关闭表现不会恢复双重碰撞或移动模拟物理根。

可用工厂函数（`namespace CirrovaPresentation`）：

```cpp
FCirrovaPresentationBinding MakeWheelTireBinding(FName RoleName, USceneComponent* Target, FName BindingName = NAME_None);
FCirrovaPresentationBinding MakeWheelCaliperBinding(FName RoleName, USceneComponent* Target, FName BindingName = NAME_None);
FCirrovaPresentationBinding MakeWheelContactEffectBinding(FName RoleName, USceneComponent* Target, FName BindingName = NAME_None);
FCirrovaPresentationBinding MakeAudioParameterBinding(FName BindingName, ECirrovaPresentationSource Source, FName RoleName,
    UAudioComponent* Audio, FName ParameterName, float Scale = 1.0f, float Offset = 0.0f);
FCirrovaPresentationBinding MakeCustomBinding(FName BindingName, ECirrovaPresentationSource Source, FName RoleName,
    UObject* CustomTarget, FName ParameterName = NAME_None, float Scale = 1.0f, float Offset = 0.0f);
TArray<FCirrovaPresentationBinding> MakeDefaultWheelPresentations(FName RoleName, USceneComponent* Tire,
    USceneComponent* Caliper = nullptr, USceneComponent* ContactEffect = nullptr);
```

组件入口：

```cpp
void SetPresentationBindings(const TArray<FCirrovaPresentationBinding>& Bindings);
void ClearPresentationBindings();
void SetPresentationEnabled(bool bEnabled);
bool IsPresentationEnabled() const;
TArray<FCirrovaPresentationDiagnostic> ValidatePresentationBindings() const;
TArray<FCirrovaPresentationDiagnostic> GetPresentationDiagnostics() const;
TArray<FName> GetPresentationRoleNames() const;
int32 GetPresentationBindingCount() const;
bool TryGetPresentationSample(int32 BindingIndex, FCirrovaPresentationSample& OutSample) const;
```

示例：

```cpp
TArray<FCirrovaPresentationBinding> Bindings;
Bindings.Add(CirrovaPresentation::MakeWheelTireBinding(
    FName(TEXT("FrontLeft")), TireComponent, FName(TEXT("FL_Tire"))));
Bindings.Add(CirrovaPresentation::MakeWheelCaliperBinding(
    FName(TEXT("FrontLeft")), CaliperComponent, FName(TEXT("FL_Caliper"))));
Bindings.Add(CirrovaPresentation::MakeWheelContactEffectBinding(
    FName(TEXT("FrontLeft")), DustComponent, FName(TEXT("FL_Dust"))));
Bindings.Add(CirrovaPresentation::MakeAudioParameterBinding(
    FName(TEXT("EngineRPMAudio")), ECirrovaPresentationSource::EngineRPM, NAME_None,
    EngineAudioComponent, FName(TEXT("RPM")), 0.001f, 0.0f));

VehicleComponent->SetPresentationBindings(Bindings);

// 只调试/无表现环境：不改变物理、玩法、碰撞抑制或模块负载
VehicleComponent->SetPresentationEnabled(false);
```

`GameplayValue` 示例（M6 泵/水箱表现）：行为用 `SetGameplayValue` 发布键（如 `Tank.Level`、`Tank.FlowLps`、泵速），绑定设置 `Source = ECirrovaPresentationSource::GameplayValue`、`DataKey`，选择 `SceneComponentTransform`（配合 `bGameplayValueRotate` / `GameplayValueAxis`）、`AudioParameter` 或 `CustomTarget`。T139 实测同一泵参数下关闭/清空/替换表现不影响累计体积、负载与库存，关闭表现时轴视觉保持静止姿态。

### 步骤 6：只读观测与诊断

#### 6.1 角色只读查询

```cpp
FCirrovaRoleHandle Handle;
FCirrovaWheelRoleSample Raw;
ECirrovaRoleQueryResult Result = VehicleComponent->ResolveWheelRole(FName(TEXT("FrontLeft")), Handle);
if (Result == ECirrovaRoleQueryResult::HandleResolved
    && VehicleComponent->ReadWheelRoleRaw(Handle, Raw) == ECirrovaRoleQueryResult::SampleValid)
{
    // Raw.TravelM（m，自由长度零位、压缩为正）、Raw.SteerAngleDegrees、Raw.SpinAngleRad、Raw.bInContact
}
// 表现插值视图与原始物理步样本分离
VehicleComponent->ReadWheelRolePresentation(Handle, Raw);
```

查询结果区分 `SampleValid`、`HandleResolved`、`Unbound`、`RoleNotDeclared`、`RoleInvalid`、`ProviderUnavailable`、`PendingSample`、`StaleHandle`、`InvalidHandle`、`Unavailable`；句柄绑定组件实例、车辆代次、布局 ID 与提供者，布局变化/重建/销毁后旧句柄失效，不能跨车读取。诊断由 `GetRoleDiagnostics()` 返回（`FCirrovaRoleDiagnostic`，含 `Role.ProviderUnavailable` 等）。`GetRoleTopologySnapshot()` 返回 GT 缓存的边/端口/旋转岛计数，不读取物理线程状态。

#### 6.2 通用观测与模块输出

```cpp
// 只读观测：键由 GT 计划/拓扑声明，如标准拓扑上的 Pto.Anchor.0.Omega
FCirrovaObservationSample Observation;
if (VehicleComponent->TryGetObservationSample(FName(TEXT("Pto.Anchor.0.Omega")), Observation)
    && Observation.bValid)
{
    // Observation.Value、Observation.Phase、Observation.Unit
}

// 模块输出：按模块稳定 ID + 输出键查询，如 Propeller 的 CumulativeAngleRad / ShaftOmegaRadPerSec / ThrustN / LoadTorqueNm
FCirrovaModuleOutputValue Output;
if (VehicleComponent->TryGetModuleOutputValue(PropellerStableId, FName(TEXT("CumulativeAngleRad")), Output)
    && Output.bValid)
{
    // Output.Value、Output.Phase、Output.Unit
}

// GT 计划：按精确修订查询，不用最新计划解释更早输出
FCirrovaGtPlan Plan;
if (VehicleComponent->GetAppliedGtPlan(Plan))
{
    for (const FCirrovaGtObservation& Item : Plan.Observations) { /* Item.StableKey */ }
    for (const FCirrovaGtModuleOutput& Item : Plan.ModuleOutputs) { /* Item.ModuleType / Item.Key */ }
    for (const FCirrovaGtBehaviorSlot& Slot : Plan.Behaviors) { /* Slot.BehaviorId / Slot.TemplateId */ }
}
// 精确修订版本：VehicleComponent->GetGtPlanForRevision(Revision, PlanOut)
// 因旧修订/布局不匹配被丢弃的帧数：GetStaleOutputFrameCount()
```

观测关键是**有效位**语义：查询返回 `false` 表示未声明该键；返回 `true` 但 `bValid == false` 表示当前步无有效样本（如未接地/无连接），不能当零使用。模块输出带 `Phase`，区分步前输入（如推力/负载扭矩 `PreSolveInput`）与步后结果（如累计角度/轴速 `PostSolveResult`）。

#### 6.3 诊断查询与聚合

| API | 返回 | 用途 |
| :--- | :--- | :--- |
| `ValidateVehicleDefinition(Definition)` | `TArray<FCirrovaDefinitionDiagnostic>` | 不修改车辆地校验定义与实例安装。 |
| `GetDefinitionDiagnostics()` | `TArray<FCirrovaDefinitionDiagnostic>` | 最近一次校验/应用/清除诊断。 |
| `GetTopologyDiagnostics()` | `TArray<FCirrovaTopologyDiagnostic>` | 显式拓扑校验/构建诊断（`TrySetVehicleTopology`/`BuildStandardVehicleTopology`）。 |
| `GetRoleDiagnostics()` | `TArray<FCirrovaRoleDiagnostic>` | 角色声明/映射/布局/数据身份诊断。 |
| `GetPresentationDiagnostics()` | `TArray<FCirrovaPresentationDiagnostic>` | 表现计划/运行期诊断。 |
| `ValidatePresentationBindings()` | `TArray<FCirrovaPresentationDiagnostic>` | 逐项校验当前表现绑定，不修改状态。 |
| `GetGameplayDiagnostics()` | `TArray<FCirrovaGameplayDiagnostic>` | 行为生命周期/能力/资源冲突/请求诊断。 |
| `GetLastControlGraphError()` | `FString` | 最近一次控制图编译/接受错误。 |
| `UCirrovaDiagnostics` 静态函数 | 标量 | 全局/世界级运行时诊断（见下）。 |

`UCirrovaDiagnostics`（[CirrovaDiagnostics.h](../../Source/Cirrova/Public/CirrovaDiagnostics.h)）是 `UBlueprintFunctionLibrary`，常用静态查询（均带 `WorldContextObject`）：

- `GetRegisteredVehicleCount`、`GetActiveWheelConstraintCount`、`GetActiveStabilityConstraintCount`；
- `GetTotalFullProbeCount`、`GetTotalPredictionCount`、`GetTotalSkippedNoContactCount`、`GetTotalPredictionInvalidatedCount`；
- `GetLastPhysicsStepMs`、`GetAveragePhysicsStepMs`、`GetPeakPhysicsStepMs`、`GetLastPreSimulateMs`、`GetLastPostSolveMs`；
- `GetResimulatedFrameCount`、`GetNetworkSerializationErrorCount`；
- `GetTotalCylinderProbeFallbackCount`、`GetTotalTirePolicyRejectedCount`。

编写层还提供文本/诊断检查入口（`CirrovaAuthoring` 与蓝图库）：

```cpp
// 模块库与类型目录（端口方向/类型域/单位/必需与禁止、执行模式、参数范围、输出阶段）
FString ModuleLibraryText = UCirrovaAuthoringLibrary::DescribeModuleLibrary();
CirrovaAuthoring::FCirrovaTypeCatalog Catalog = CirrovaAuthoring::BuildTypeCatalog();

// 模块图 JSON 按宿主锚点校验（与运行时编译共享）
FString Report;
bool bOk = UCirrovaAuthoringLibrary::ValidateModuleGraphJson(ModuleGraphJson, HostAnchors, Report);

// 图检查文本：采用修订、执行模式、提供者->角色->消费者、字段可用性
FString Inspection = UCirrovaAuthoringLibrary::BuildDefinitionInspectionText(Definition, AdoptedRevision);

// 会话对象：创建/删除/复制粘贴/撤销重做/重连/角色重命名/诊断跳转/规范 JSON
UCirrovaAuthoringSessionObject* Session = UCirrovaAuthoringLibrary::CreateAuthoringSession(Definition);
```

`FCirrovaAuthoringSession` 与 `UCirrovaAuthoringSessionObject` 的完整编辑能力（`CreateSource`/`CreateAnchor`/`CreateModule`/`CreateEdge`/`DeleteNode`/`DeleteEdge`/`ReconnectEdge`/`CopyNodes`/`PasteClipboard`/`RenameRole`/`Undo`/`Redo`/`ValidateGraph`/`GetConnectionSuggestions`/`BuildInspectionText`/`JumpToDiagnosticIndex`/`GetSnapshotJson`/`InitializeFromSnapshotJson`）由 `T141` 通过 C++ 调用验证；蓝图图表 VM 内实际连线调用未验证（M7 证据）。

## 4. 整合的最小 C++ 示例（示意）

> 以下代码按源码公开 API 风格编写，用于展示调用顺序与类型；它不是完整插件模块文件，`UMyOverheatProtectionBehavior` 需要放在带 UHT 生成的头文件中并自行注册模块依赖（`Cirrova`、`CirrovaModules`、`CirrovaContainer`、`CirrovaEngine`）。省略了项目自己的初始化和日志策略。

```cpp
// ==== 示意：QuickStartExample.cpp ====
#include "CoreMinimal.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaObservation.h"
#include "CirrovaGameplayBehavior.h"
#include "CirrovaPresentationBinding.h"
#include "CirrovaVehicleTopology.h"
#include "CirrovaDiagnostics.h"
#include "CirrovaAuthoring.h"
#include "CirrovaAuthoringBlueprintLibrary.h"
#include "Components/AudioComponent.h"
#include "Components/SceneComponent.h"

void SetupExampleVehicle(
    UCirrovaVehicleComponent* Vehicle,
    USceneComponent* TireFL,
    USceneComponent* CaliperFL,
    USceneComponent* DustFL,
    UAudioComponent* EngineAudio,
    UObject* Outer)
{
    if (!Vehicle) { return; }

    UCirrovaVehicleDefinition* Definition = NewObject<UCirrovaVehicleDefinition>(Outer);
    Definition->SchemaVersion = 1;
    Definition->ContractFamily = FName(TEXT("Cirrova.Default"));
    Definition->ContractVersion = 1;
    Definition->Preset = ECirrovaVehiclePreset::Wheeled;
    Definition->DriveLayout = ECirrovaDriveLayout::AWD;

    const FName Roles[] = {
        FName(TEXT("FrontLeft")), FName(TEXT("FrontRight")),
        FName(TEXT("RearLeft")),  FName(TEXT("RearRight"))
    };
    for (int32 Index = 0; Index < UE_ARRAY_COUNT(Roles); ++Index)
    {
        FCirrovaRoleDeclaration Declaration;
        Declaration.RoleName = Roles[Index];
        Declaration.Type = ECirrovaRoleType::Wheel;
        Definition->RoleDeclarations.Add(Declaration);

        FCirrovaRoleProviderBinding Provider;
        Provider.RoleName = Roles[Index];
        Provider.ProviderKind = ECirrovaRoleProviderKind::Wheel;
        Provider.StableId = 17 + Index;
        Definition->RoleProviderBindings.Add(Provider);

        FCirrovaWheelConfig Wheel;
        Wheel.StableId = 17 + Index;
        Wheel.bSteerable = (Index < 2);
        Definition->WheelConfigs.Add(Wheel);
    }

    // 每实例安装绑定：显式底盘局部（cm）；也可换成 Socket / Component 来源。
    struct FMountSpec { const TCHAR* Role; FVector LocationCm; };
    const FMountSpec MountSpecs[] = {
        { TEXT("FrontLeft"),  FVector(140.0f, -80.0f, 0.0f) },
        { TEXT("FrontRight"), FVector(140.0f,  80.0f, 0.0f) },
        { TEXT("RearLeft"),   FVector(-140.0f, -80.0f, 0.0f) },
        { TEXT("RearRight"),  FVector(-140.0f, 80.0f, 0.0f) }
    };
    Vehicle->RoleMountBindings.Reset();
    for (const FMountSpec& Spec : MountSpecs)
    {
        FCirrovaRoleMountBinding Mount;
        Mount.RoleName = FName(Spec.Role);
        Mount.SourceKind = ECirrovaRoleMountSourceKind::ExplicitLocal;
        Mount.Space = ECirrovaRoleMountSpace::ChassisLocal;
        Mount.LocalTransform = FTransform(FRotator::ZeroRotator, Spec.LocationCm);
        Vehicle->RoleMountBindings.Add(Mount);
    }

    TArray<FCirrovaDefinitionDiagnostic> Diags;
    if (!Vehicle->TryApplyVehicleDefinition(Definition, Diags))
    {
        for (const FCirrovaDefinitionDiagnostic& Diag : Diags)
        {
            UE_LOG(LogTemp, Warning, TEXT("[%s] %s"), *Diag.Code.ToString(), *Diag.Message);
        }
        return;
    }

    // 表现绑定：轮胎/制动钳/接触 + 发动机声音；关闭表现不影响物理与玩法
    TArray<FCirrovaPresentationBinding> Bindings;
    Bindings.Add(CirrovaPresentation::MakeWheelTireBinding(FName(TEXT("FrontLeft")), TireFL));
    Bindings.Add(CirrovaPresentation::MakeWheelCaliperBinding(FName(TEXT("FrontLeft")), CaliperFL));
    Bindings.Add(CirrovaPresentation::MakeWheelContactEffectBinding(FName(TEXT("FrontLeft")), DustFL));
    if (EngineAudio)
    {
        Bindings.Add(CirrovaPresentation::MakeAudioParameterBinding(
            FName(TEXT("EngineRPMAudio")), ECirrovaPresentationSource::EngineRPM, NAME_None,
            EngineAudio, FName(TEXT("RPM")), 0.001f, 0.0f));
    }
    Vehicle->SetPresentationBindings(Bindings);

    // 玩法行为模板（纯 GT 作用域）与项目观测提供者；UMyOverheatProtectionBehavior 见步骤 4 示例
    UMyOverheatProtectionBehavior* Overheat = NewObject<UMyOverheatProtectionBehavior>(Outer);
    Overheat->BehaviorId = FName(TEXT("OverheatProtection"));
    Overheat->TargetModuleType = FName(TEXT("Engine"));
    Overheat->TargetModuleStableId = 0;
    Overheat->bRequiresPhysicsModule = false;
    Overheat->Order = 10;
    Vehicle->SetGameplayBehaviorTemplates({ Overheat });

    Vehicle->AddGameplayObservationProvider(
        FName(TEXT("Project.Engine")),
        Outer,
        [](FName Key, float& OutValue)
        {
            if (Key != FName(TEXT("Engine.TemperatureC"))) { return false; }
            OutValue = 80.0f; // 示意占位：项目应返回实际温度
            return true;
        });

    // 只读观测示例
    FCirrovaObservationSample Sample;
    if (Vehicle->TryGetObservationSample(FName(TEXT("Pto.Anchor.0.Omega")), Sample) && Sample.bValid)
    {
        UE_LOG(LogTemp, Verbose, TEXT("PTO omega = %f rad/s"), Sample.Value);
    }

    // 检查/编写层文本
    const FString Inspection = UCirrovaAuthoringLibrary::BuildDefinitionInspectionText(
        Vehicle->GetActiveVehicleDefinition(), static_cast<int32>(Vehicle->GetAppliedModuleRevision()));
    UE_LOG(LogTemp, Verbose, TEXT("%s"), *Inspection);
}
```

模块图与控制图文档示例（示意；模块类型必须在注册表中存在）：

```cpp
FCirrovaModuleGraphDocument MakeThrusterGraph()
{
    FCirrovaModuleGraphDocument Doc;
    Doc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
    Doc.AssemblyId = 1001;

    FCirrovaGraphSource Source;
    Source.StableId = 1;
    Source.Channel = FName(TEXT("ThrustChannel"));
    Doc.Sources.Add(Source);

    FCirrovaGraphModule Module;
    Module.StableId = 10;
    Module.TypeId = FName(TEXT("Thruster"));
    Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
    Module.LocalTransform = FTransform::Identity;
    Module.Parameters.Add(FName(TEXT("ThrustN")), 100.0f);
    Doc.Modules.Add(Module);

    FCirrovaGraphEdge Edge;
    Edge.StableId = 1;
    Edge.Source.NodeId = Source.StableId;
    Edge.Source.Port = CirrovaModuleGraph::SourcePort;
    Edge.Target.NodeId = Module.StableId;
    Edge.Target.Port = CirrovaModuleGraph::SinkPort;
    Doc.Edges.Add(Edge);
    return Doc;
}

// 使用：
// Definition->bUseModuleGraph = true;
// Definition->ModuleGraph = MakeThrusterGraph();
// 或组件旧入口：FString Error; Vehicle->TrySetModuleGraph(MakeThrusterGraph(), Error);
```

> 说明：上例只演示模块图文档结构。若模块接轴端口，需要在 `Anchors`/`Edges` 中从宿主锚点（`Pto1`/`Pto2`/`Pto3`）连到模块 `Shaft` 端口，并确保 `Mode.RequiredCapabilities`/宿主能力满足；请用 `ValidateModuleGraphForHost` 或 `ValidateModuleGraphJson` 先验证再应用。

## 5. 相关测试场景与常用验证命令

场景名注册在 `Source/CirrovaTests/Private/CirrovaTestScenarios.cpp`，入口参数为 `-CirrovaTest=<逗号分隔场景名>`。下表总结与本文相关的场景（覆盖内容取自 M0–M7 证据文档）：

| 场景 | 阶段 | 覆盖要点 |
| :--- | :--- | :--- |
| `T114` | M0 | 旧车基线：`BP_CirrovaCar`、物理根、轮序/StableId、固定输入与事件顺序、解析设置哈希、隔离夹具基线。 |
| `T115`–`T116` | M1 | 角色契约：双实例身份隔离/句柄失效/合法零值；0/1/多观察者零负载对照（图边/端口/旋转岛不变）。 |
| `T117`–`T119` | M2 | 定义资产校验/应用/清除/幂等/错误资产不改变车辆/覆盖来源；两个不同结构普通 Actor 共用资产与冻结安装位姿；资产内模块图正向应用。 |
| `T120`–`T121` | M3 | 表现绑定校验/诊断/轮胎与制动钳/接触/声音/仪表/禁用与清空；共享资产短长轴距双车与物理基线对照。 |
| `T122`–`T130` | M4 | 可编程拓扑与观测：标准四驱等价、离合器前后观测、PTO 改接、双动力源/共轴、诊断矩阵、修订切换/GT 计划、履带、螺旋桨步后采样与迁移、模块命名端口。 |
| `T131`–`T134` | M5 | 玩法行为生命周期/订阅/资源冲突/迁移；四类动作原语与能力诊断/纯 GT 作用域；测试提供者过热保护/损坏；跳过修订/重建/非重入请求。 |
| `T135`–`T139` | M6 | 泵公式与命令回执/逐子步有效转角/水箱账本；定速 1200 RPM 10 s 工况；自由转速负载差/反转/停泵/取水；满箱/空箱/双泵/命令拒绝；泵速/流量/库存表现与关闭表现对照。 |
| `T140`–`T144` | M7 | 模块库/端口类型/共享校验；图编辑会话与蓝图会话包装；旧车只读导入预览/差异/显式另存；Cook 前校验/迁移/序列化守卫；规范快照 JSON 保存重载无漂移。 |

常用命令示例（每行单独运行；路径按本机 UE 安装位置替换）：

```text
UnrealEditor-Cmd.exe "D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=T114,T117,T118,T119,T120,T121 -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput
UnrealEditor-Cmd.exe "D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=T122,T123,T124,T125,T126,T127,T128,T129,T130 -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput
UnrealEditor-Cmd.exe "D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=T131,T132,T133,T134,T135,T136,T137,T138,T139 -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput
UnrealEditor-Cmd.exe "D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=T140,T141,T142,T143,T144 -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput
UnrealEditor-Cmd.exe "D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" /Game/CirrovaExample/CirrovaExampleLevel -game -CirrovaTest=ALL -ExecCmds="t.MaxFPS 60" -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput
```

编辑器自测 Commandlet（M7 证据：Write/Reload 两阶段，隔离目录，不写项目 `Content`）：

```text
UnrealEditor-Cmd.exe "D:/UnrealProjects/CirrovaExample/CirrovaExample.uproject" -run=CirrovaEditorAssetSelfTest -SelfTestPhase=All -unattended -nullrhi -nosound -stdout -FullStdOutLogOutput
```

> `-CirrovaTestExit=0` 只在需要保留会话时使用（见[实施方案](../Plans/API-Ergonomics.md) §7）。场景成功与否以 `Saved/CirrovaTests/` 报告和日志统计为准。M7 自测 Commandlet 已以 `Write`/`Reload` 两个独立进程复测通过（Write 19 项 PASS、Reload 35 项 PASS；日志 `Saved/Logs/DefinitionAssetSelfTest-Write.log`、`Saved/Logs/DefinitionAssetSelfTest-Reload.log`，报告与 `.uasset` 产物位于 `Saved/CirrovaTests/DefinitionAssetSelfTest_CrossProcess/`）；`-SelfTestPhase=All` 单进程形式未另行运行。

## 6. 已实现/已验证与未验证边界

### 6.1 已实现并测试验证（M0–M7 证据）

- **定义与实例绑定**：`UCirrovaVehicleDefinition` 静态校验；`ValidateVehicleDefinition`/`TryApplyVehicleDefinition`/`TryClearVehicleDefinition`/`GetDefinitionDiagnostics`；资产默认 + 实例覆盖；显式/Socket/Component 三种安装源与冻结采样；错误资产不改变运行中车辆；清除恢复旧配置；资产模式拒绝旧写入口（`T117`–`T119`）。
- **表现绑定**：`FCirrovaPresentationBinding` 校验、诊断、轮胎/制动钳/接触/声音/仪表/自定义目标、`SetPresentationBindings`/`SetPresentationEnabled`/`TryGetPresentationSample`；关闭/清空/替换表现不改变物理与角色稳定身份（`T120`/`T121`/`T139`）。
- **可编程拓扑与观测**：`BuildStandardVehicleTopology`/`TrySetVehicleTopology`、显式模块图/控制图、命名端口、观测、模块输出、GT 计划、诊断矩阵（`T122`–`T130`）。
- **玩法行为**：继承 `UCirrovaGameplayBehavior`、声明式订阅、生命周期/资源冲突/迁移/计时器、四类动作原语与能力拒绝、纯 GT 作用域（`T131`–`T134`）；测试提供者过热保护/损坏与泵/水箱示例（`T133`、`T135`–`T139`）。
- **编写层与编辑器模块编译**：`CirrovaAuthoring` 纯 C++ 编写层、`UCirrovaAuthoringLibrary`、`UCirrovaAuthoringSessionObject`；`CirrovaEditor` 随 Editor 目标编译；图编辑会话/共享校验/规范快照 `T140`–`T144`；Editor 自测 Commandlet 在隔离目录写出并跨进程重载 `.uasset`，`UEditorValidatorSubsystem` 自动发现 `UCirrovaVehicleDefinitionValidator`（M7 证据）。
- **非 Editor 编译边界**：`CirrovaExample` Game 与 Shipping 目标编译成功，日志中无 `CirrovaEditor`/`UnrealEd`/`DataValidation` 依赖（M7 证据，仅编译/链接期）。

### 6.2 受环境限制未验证（不得当作已验证）

| 未验证项 | 说明与当前边界 |
| :--- | :--- |
| 真实编辑器 UI / Slate 交互 | `SCirrovaAuthoringPanel`、命令、快捷键、模块库/建议/诊断跳转列表已实现并编译，但无头 `-game` 环境无法启动编辑器界面；未验证真实分辨率/停靠布局、键盘焦点、按钮点击、滚动与消息日志跳转联动。 |
| Content Browser 与资产保存点击链路 | `UCirrovaVehicleDefinitionFactory`、资产类型动作、`SaveDefinitionAssetExplicit`/`SaveOpenedDefinitionExplicit` 已实现；未在编辑器 UI 中点击创建/保存/重开；`.uasset` 只在 M7 自测的 `Saved/CirrovaTests/.../Mount/` 隔离根跨进程重载，不覆盖完整项目 GUI 关闭重开、真实资产重定向/打包后引用。 |
| 蓝图图表 VM 实际调用 | `UCirrovaAuthoringLibrary` 与 `UCirrovaAuthoringSessionObject` 已通过 UHT/编译并由 `T141` 从 C++ 直接调用，但未在蓝图图表 VM 中实际连线执行 UFUNCTION；玩法行为生命周期/订阅接口目前是 C++ 虚函数，没有蓝图事件图节点。 |
| Cook / DataValidation 面板 / 打包运行 | 自动校验器已由 `ValidateAssetsWithSettings` 在无头 Commandlet 中实测（有效/无效/旧版本共 3 份，`AssetsValidated=3`）；未执行真实 Cook commandlet（`-run=Cook`）、DataValidation 编辑器面板手动触发、打包后的 Development Game/Shipping 可执行文件运行。 |
| 真实渲染/音频/表现资产 | 测试在 `-nullrhi -nosound` 下只验证样本值、绑定计划与诊断；未验证真实声波输出、视觉效果、骨骼动画表现条目或真实资产绑定。 |
| 多次 PIE 与多车网络 | 无头测试用启停循环、模板替换与重建验证释放/不重复订阅，并新增 `T146` 单进程加入运行中车辆/跨修订重连、`T147`/`T148` 性能与热路径测量、`T149` 只读统计/整数键订阅、`T150` 旧车闭环与 `T151` 运行态水箱账本版本化快照保存/恢复（含严格拒绝与恢复后幂等/守恒/代次交互）；但未做编辑器多次 PIE、专用服务器、双端 PIE、延迟/丢包、客户端预测权威确认、联网结算与打包后运行；这些在 M8 证据中列为未验证边界，M8 条目 2 保持未勾选（M6 账本 `SetNetworkSettlementEnabled(true)` 当前显式拒绝）。 |
| 其他平台 | 仅 UE 5.9 Win64 验证；未验证 Linux/主机/移动等平台。 |

> 关于旧车迁移的只读预览、显式另存与 Cook 前校验细节，参见[旧车迁移指南](LegacyMigrationGuide.md)与 [M7 实施证据](../Plans/API-Ergonomics-M7-Evidence.md)。
