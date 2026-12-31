#pragma once

#include "CoreMinimal.h"
#include "CirrovaContainerTypes.h"
#include "CirrovaModuleParameterValue.h"
#include "CirrovaOutputContract.h"
#include "CirrovaRoleContract.h"
#include "Engine/DataAsset.h"
#include "UObject/SoftObjectPath.h"
#include "UObject/SoftObjectPtr.h"

#include "CirrovaModuleDefinition.generated.h"

class UCirrovaGameplayBehavior;
class UCirrovaPresentationHandler;
class UTexture2D;

/** 模块分类：用于目录展示与筛选。 */
UENUM(BlueprintType)
enum class ECirrovaModuleCategory : uint8
{
	Chassis UMETA(DisplayName = "车体"),
	Powertrain UMETA(DisplayName = "动力"),
	Drivetrain UMETA(DisplayName = "传动"),
	RunningGear UMETA(DisplayName = "行走"),
	Aerodynamics UMETA(DisplayName = "空气动力"),
	GameplayDevice UMETA(DisplayName = "玩法装置"),
	Sensor UMETA(DisplayName = "仪表与观测"),
	Other UMETA(DisplayName = "其他"),
};

/** 端口物理域镜像；值必须与 CirrovaContainer::EDomain 一致。 */
UENUM(BlueprintType)
enum class ECirrovaModulePortDomain : uint8
{
	Rotational1D UMETA(DisplayName = "一维旋转"),
	Spatial6DoF UMETA(DisplayName = "空间六自由度"),
	SignalScalar UMETA(DisplayName = "标量信号"),
};

/** 端口方向镜像；值必须与 CirrovaContainer::EDirection 一致。 */
UENUM(BlueprintType)
enum class ECirrovaModulePortDirection : uint8
{
	Input UMETA(DisplayName = "输入"),
	Output UMETA(DisplayName = "输出"),
	Bidirectional UMETA(DisplayName = "双向"),
};

/** 执行类别镜像；值必须与 CirrovaContainer::EExecutionClass 一致。 */
UENUM(BlueprintType)
enum class ECirrovaModuleExecutionClass : uint8
{
	Signal UMETA(DisplayName = "信号"),
	Drivetrain1D UMETA(DisplayName = "一维传动"),
	SpatialJoint UMETA(DisplayName = "空间关节"),
	Effector UMETA(DisplayName = "效应器"),
	Constraint UMETA(DisplayName = "约束"),
	Substance UMETA(DisplayName = "物质"),
	Presentation UMETA(DisplayName = "表现"),
	Composite UMETA(DisplayName = "组合"),
};

/** 采样阶段镜像；值必须与 ECirrovaSamplePhase 一致。 */
UENUM(BlueprintType)
enum class ECirrovaModuleSamplePhase : uint8
{
	PreSolveInput UMETA(DisplayName = "步前输入"),
	PostSolveResult UMETA(DisplayName = "步后结果"),
	PresentationInterpolated UMETA(DisplayName = "表现插值"),
};

/** 输出单位镜像；值必须与 ECirrovaOutputUnit 一致。 */
UENUM(BlueprintType)
enum class ECirrovaModuleOutputUnit : uint8
{
	None UMETA(DisplayName = "无"),
	Radians UMETA(DisplayName = "弧度"),
	RadiansPerSecond UMETA(DisplayName = "弧度/秒"),
	Degrees UMETA(DisplayName = "度"),
	DegreesPerSecond UMETA(DisplayName = "度/秒"),
	Meters UMETA(DisplayName = "米"),
	MetersPerSecond UMETA(DisplayName = "米/秒"),
	Newtons UMETA(DisplayName = "牛顿"),
	NewtonMeters UMETA(DisplayName = "牛·米"),
	Bool UMETA(DisplayName = "布尔"),
	Pascals UMETA(DisplayName = "帕斯卡"),
	CubicMeters UMETA(DisplayName = "立方米"),
	Liters UMETA(DisplayName = "升"),
	CubicMetersPerSecond UMETA(DisplayName = "立方米/秒"),
	LitersPerSecond UMETA(DisplayName = "升/秒"),
	Watts UMETA(DisplayName = "瓦特"),
};

/** 模块端口定义（反射镜像）。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaModulePortDefinition
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|端口")
	FName Name;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|端口")
	ECirrovaModulePortDomain Domain = ECirrovaModulePortDomain::SignalScalar;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|端口")
	ECirrovaModulePortDirection Direction = ECirrovaModulePortDirection::Input;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|端口")
	int32 MaxConnections = 1;
};

/** 模块执行模式定义（反射镜像）。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaModuleModeDefinition
{
	GENERATED_BODY()

	// 无符号整型不支持蓝图暴露，仅保留编辑器可编辑。
	UPROPERTY(EditAnywhere, Category = "模块定义|模式")
	uint32 ModeId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|模式")
	int32 Priority = 0;

	UPROPERTY(EditAnywhere, Category = "模块定义|模式")
	uint32 ClassMask = 0;

	UPROPERTY(EditAnywhere, Category = "模块定义|模式")
	uint64 RequiredCapabilities = 0;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|模式")
	TArray<int32> RequiredPorts;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|模式")
	TArray<int32> ForbiddenPorts;
};

/** 模块输出声明（反射镜像）。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaModuleOutputDeclaration
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|输出")
	FName Key;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|输出")
	ECirrovaModuleSamplePhase Phase = ECirrovaModuleSamplePhase::PostSolveResult;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|输出")
	ECirrovaModuleOutputUnit Unit = ECirrovaModuleOutputUnit::None;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|输出")
	bool bContinuous = true;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|输出")
	bool bRequiresConnection = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|输出")
	FString Semantics;
};

/** 模块参数 schema：支持 Bool/Int32/Float/Enum/Vector/Curve。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaDefinitionParameterSchema
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数")
	FName Name;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数")
	ECirrovaParameterValueType Type = ECirrovaParameterValueType::Float;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数")
	FCirrovaParameterValue DefaultValue;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数")
	FCirrovaParameterValue MinValue;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数")
	FCirrovaParameterValue MaxValue;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数")
	bool bExclusiveMin = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数")
	bool bExclusiveMax = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数")
	bool bReadOnly = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数")
	FString Unit;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数")
	FText Description;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数", meta = (DisplayName = "显示名"))
	FText DisplayName;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数", meta = (DisplayName = "参数分类"))
	FString Category;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数")
	TArray<FName> EnumOptions;
};

/** 模块默认玩法行为：模板声明，GT 实例化时按行为 ID 复制并过滤。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaModuleBehaviorDefault
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|玩法行为")
	FName BehaviorId;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|玩法行为")
	TSoftClassPtr<UCirrovaGameplayBehavior> BehaviorClass;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|玩法行为")
	int32 Order = 0;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|玩法行为")
	bool bEnabledByDefault = true;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|玩法行为")
	bool bRequiresPhysicsModule = true;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|玩法行为")
	TArray<FName> ClaimedResources;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|玩法行为")
	int32 RequiredCapabilities = 0;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|玩法行为")
	FString ConfigJson;
};

/** 表现规则来源种类。 */
UENUM(BlueprintType)
enum class ECirrovaPresentationRuleSourceKind : uint8
{
	ModuleOutput UMETA(DisplayName = "模块输出"),
	ModuleAnimation UMETA(DisplayName = "模块动画"),
	GameplayValue UMETA(DisplayName = "玩法数值"),
	Event UMETA(DisplayName = "玩法事件"),
};

/** 表现规则语义。 */
UENUM(BlueprintType)
enum class ECirrovaPresentationSemantic : uint8
{
	SpinAroundAxis UMETA(DisplayName = "绕轴旋转"),
	TranslateAlongAxis UMETA(DisplayName = "沿轴平移"),
	Visibility UMETA(DisplayName = "可见性"),
	AudioScalar UMETA(DisplayName = "音频标量参数"),
	SkeletalBone UMETA(DisplayName = "骨骼变换"),
	CustomChannel UMETA(DisplayName = "自定义通道"),
};

/** 默认表现规则：把模块输出/动画/玩法值/事件映射到表现语义目标槽。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaPresentationRule
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|表现输出")
	FName RuleId;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|表现输出")
	ECirrovaPresentationRuleSourceKind SourceKind = ECirrovaPresentationRuleSourceKind::ModuleOutput;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|表现输出")
	FName SourceKey;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|表现输出")
	ECirrovaPresentationSemantic Semantic = ECirrovaPresentationSemantic::SpinAroundAxis;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|表现输出")
	FName TargetSlot;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|表现输出")
	FVector AxisLocal = FVector(0.0f, 1.0f, 0.0f);

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|表现输出")
	float Scale = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|表现输出")
	float Offset = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|表现输出")
	FText Description;
};

/** 拓扑绑定：Phase 4 模块化拓扑使用的稳定映射声明。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaModuleTopologyBinding
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|拓扑绑定")
	bool bCreatesTopologyNode = false;

	/** 拓扑节点种类稳定名（如 "Engine"）。 */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|拓扑绑定")
	FName NodeKind;

	/** 节点 ID 前缀（如 "Engine" -> "Engine.<StableId>"）。 */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|拓扑绑定")
	FName NodeIdPrefix;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|拓扑绑定")
	TMap<FName, FName> PortToNodePort;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|拓扑绑定")
	TMap<FName, FName> ParameterToNodeField;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|拓扑绑定")
	bool bCreatesSpatialSubgraph = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|拓扑绑定")
	TArray<FName> ProviderRoles;
};

/** 模块角色槽：声明模块可提供的语义角色、显示名与字段键。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaModuleRoleSlotDefinition
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|角色", meta = (DisplayName = "槽名称"))
	FName SlotName;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|角色", meta = (DisplayName = "角色类型"))
	ECirrovaRoleType RoleType = ECirrovaRoleType::Module;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|角色", meta = (DisplayName = "显示名"))
	FText DisplayName;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|角色", meta = (DisplayName = "字段键"))
	TArray<FName> FieldKeys;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|角色", meta = (DisplayName = "说明"))
	FText Description;
};

/** 模块定义引用：资产路径优先，其次蓝图/原生类默认对象。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaModuleDefinitionRef
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|引用")
	FSoftObjectPath AssetPath;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|引用")
	FSoftClassPath ClassPath;
};

/** 节点级默认行为覆盖。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaModuleBehaviorOverride
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	FName BehaviorId;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	bool bRemoved = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	FSoftClassPath ReplacementClassPath;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	FString ConfigJson;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	int32 OrderDelta = 0;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	bool bOverrideEnabled = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	bool bEnabledOverride = true;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	bool bAddIfMissing = false;
};

/** 节点级默认表现规则覆盖。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaPresentationRuleOverride
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	FName RuleId;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	bool bRemoved = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	bool bOverrideEnabled = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	bool bEnabledOverride = true;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	bool bOverrideSourceKey = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	FName SourceKeyOverride;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	bool bOverrideSemantic = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	ECirrovaPresentationSemantic SemanticOverride = ECirrovaPresentationSemantic::SpinAroundAxis;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	bool bOverrideScale = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	float Scale = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	bool bOverrideOffset = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	float Offset = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	bool bAddIfMissing = false;
};

/** 节点级定义引用与行为/表现覆盖。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaModuleNodeOverride
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	int64 ModuleStableId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	FCirrovaModuleDefinitionRef Definition;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	TArray<FCirrovaModuleBehaviorOverride> BehaviorOverrides;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|覆盖")
	TArray<FCirrovaPresentationRuleOverride> PresentationOverrides;
};

/**
 * 模块定义资产：声明模块身份、拓扑合同、物理执行、参数、默认行为与表现输出。
 *
 * 目录解析与校验在 GT 完成；定义只保存值数据与软引用，不持有关卡对象。
 */
UCLASS(BlueprintType, Blueprintable)
class CIRROVA_API UCirrovaModuleDefinition : public UDataAsset
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|身份")
	FName TypeId;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|身份")
	FText DisplayName;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|身份")
	FText Description;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|身份")
	ECirrovaModuleCategory Category = ECirrovaModuleCategory::Other;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|身份")
	TSoftObjectPtr<UTexture2D> Icon;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "模块定义|版本")
	int32 SchemaVersion = 1;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|拓扑")
	ECirrovaModuleExecutionClass ExecutionClass = ECirrovaModuleExecutionClass::Effector;

	// 无符号整型不支持蓝图暴露，仅保留编辑器可编辑。
	UPROPERTY(EditAnywhere, Category = "模块定义|拓扑")
	uint64 GraphTypeId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|拓扑")
	TArray<FCirrovaModulePortDefinition> Ports;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|拓扑")
	TArray<FCirrovaModuleModeDefinition> Modes;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|物理执行")
	FName ExecutorId;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|物理执行")
	TArray<FCirrovaModuleOutputDeclaration> Outputs;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|物理执行")
	FText AnimationContract;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|参数")
	TArray<FCirrovaDefinitionParameterSchema> Parameters;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|角色")
	TArray<FCirrovaModuleRoleSlotDefinition> RoleSlots;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|玩法行为")
	TArray<FCirrovaModuleBehaviorDefault> DefaultBehaviors;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|表现输出")
	TArray<FCirrovaPresentationRule> DefaultPresentationRules;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|表现输出")
	TSoftClassPtr<UCirrovaPresentationHandler> PresentationHandlerClass;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块定义|拓扑绑定")
	FCirrovaModuleTopologyBinding TopologyBinding;
};

/** 反射枚举到核心值枚举的转换；保证镜像定义与核心契约一致。 */
namespace CirrovaModuleDefinitionConvert
{
	CIRROVA_API CirrovaContainer::EDomain ToCorePortDomain(ECirrovaModulePortDomain Value);
	CIRROVA_API CirrovaContainer::EDirection ToCorePortDirection(ECirrovaModulePortDirection Value);
	CIRROVA_API CirrovaContainer::EExecutionClass ToCoreExecutionClass(ECirrovaModuleExecutionClass Value);
	CIRROVA_API ECirrovaSamplePhase ToCoreSamplePhase(ECirrovaModuleSamplePhase Value);
	CIRROVA_API ECirrovaOutputUnit ToCoreOutputUnit(ECirrovaModuleOutputUnit Value);

	CIRROVA_API CirrovaContainer::EDomain ToCore(ECirrovaModulePortDomain Value);
	CIRROVA_API CirrovaContainer::EDirection ToCore(ECirrovaModulePortDirection Value);
	CIRROVA_API CirrovaContainer::EExecutionClass ToCore(ECirrovaModuleExecutionClass Value);
	CIRROVA_API ECirrovaSamplePhase ToCore(ECirrovaModuleSamplePhase Value);
	CIRROVA_API ECirrovaOutputUnit ToCore(ECirrovaModuleOutputUnit Value);
}
