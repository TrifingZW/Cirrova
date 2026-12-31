#pragma once

#include "CoreMinimal.h"

#include "CirrovaRoleContract.generated.h"

class USceneComponent;

/** 角色类型：角色逻辑身份的稳定类别。 */
UENUM(BlueprintType)
enum class ECirrovaRoleType : uint8
{
	Wheel UMETA(DisplayName = "车轮"),
	Shaft UMETA(DisplayName = "传动轴"),
	Signal UMETA(DisplayName = "信号"),
	Module UMETA(DisplayName = "模块"),
	Chassis UMETA(DisplayName = "车体"),
	Engine UMETA(DisplayName = "发动机"),
};

/** 提供者种类：角色映射解析到哪一类仿真对象。 */
UENUM(BlueprintType)
enum class ECirrovaRoleProviderKind : uint8
{
	Wheel UMETA(DisplayName = "车轮实例"),
	Module UMETA(DisplayName = "模块"),
};

/** 车轮角色字段标识。 */
UENUM(BlueprintType)
enum class ECirrovaRoleField : uint8
{
	Validity UMETA(DisplayName = "有效性"),
	SteerAngle UMETA(DisplayName = "转向角"),
	SpinAngle UMETA(DisplayName = "自转角"),
	Travel UMETA(DisplayName = "悬挂行程"),
	InContact UMETA(DisplayName = "接地"),
};

/** 角色字段的数值单位。 */
UENUM(BlueprintType)
enum class ECirrovaRoleValueUnit : uint8
{
	None UMETA(DisplayName = "无"),
	Degrees UMETA(DisplayName = "度"),
	Radians UMETA(DisplayName = "弧度"),
	Meters UMETA(DisplayName = "米"),
	Bool UMETA(DisplayName = "布尔"),
};

/** 角色字段公开描述：类型、单位与时间语义。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaRoleFieldDescriptor
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	ECirrovaRoleField Field = ECirrovaRoleField::Validity;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	FName Name;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	ECirrovaRoleValueUnit Unit = ECirrovaRoleValueUnit::None;

	// 连续量可按时间插值；离散值保持最近一次有效样本，不做数值插值。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	bool bContinuous = false;

	// 零位、正方向、坐标空间与有效性语义。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	FString Semantics;
};

/** 通用角色字段描述：字段键、显示名、单位与时间语义。 */
struct CIRROVA_API FCirrovaRoleFieldInfo
{
	FName Name;
	FString DisplayName;
	ECirrovaRoleValueUnit Unit = ECirrovaRoleValueUnit::None;
	bool bContinuous = true;
	FString Semantics;
};

/** 角色类型注册项：类型身份、显示名、字段与允许的提供者种类。 */
struct CIRROVA_API FCirrovaRoleTypeDescriptor
{
	ECirrovaRoleType Type = ECirrovaRoleType::Wheel;
	FName TypeName;
	FString DisplayName;
	TArray<FCirrovaRoleFieldInfo> Fields;
	TArray<ECirrovaRoleProviderKind> AllowedProviders;
	// Module 类型：字段由具体模块输出键动态决定。
	bool bDynamicFields = false;
};

/** 角色安装位姿来源。 */
UENUM(BlueprintType)
enum class ECirrovaRoleMountSourceKind : uint8
{
	ExplicitLocal UMETA(DisplayName = "显式底盘局部位姿"),
	Socket UMETA(DisplayName = "Socket"),
	Component UMETA(DisplayName = "场景组件"),
};

/** 显式安装位姿的解释空间（仅 ExplicitLocal 使用）。 */
UENUM(BlueprintType)
enum class ECirrovaRoleMountSpace : uint8
{
	ChassisLocal UMETA(DisplayName = "底盘局部"),
	World UMETA(DisplayName = "世界"),
};

/** 角色安装绑定：把角色安装基准解析到实例提供的底盘局部静止位姿。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaRoleMountBinding
{
	GENERATED_BODY()

	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova角色",
		meta = (DisplayName = "角色名")
	)
	FName RoleName;

	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova角色",
		meta = (DisplayName = "安装来源")
	)
	ECirrovaRoleMountSourceKind SourceKind = ECirrovaRoleMountSourceKind::ExplicitLocal;

	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova角色",
		meta = (DisplayName = "显式空间")
	)
	ECirrovaRoleMountSpace Space = ECirrovaRoleMountSpace::ChassisLocal;

	// Socket 名称；SourceKind 为 Socket 时使用。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova角色",
		meta = (DisplayName = "Socket 名称")
	)
	FName SocketName;

	// 显式底盘局部静止位姿（cm）；仅 ExplicitLocal 且 Space=ChassisLocal 时使用。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova角色",
		meta = (DisplayName = "显式安装位姿")
	)
	FTransform LocalTransform = FTransform::Identity;

	// Socket / Component 来源组件；为空时按 Owner 内候选解析。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova角色",
		meta = (DisplayName = "来源组件")
	)
	TObjectPtr<USceneComponent> SourceComponent = nullptr;
};

/** 定义诊断严重度。 */
UENUM(BlueprintType)
enum class ECirrovaDefinitionDiagnosticSeverity : uint8
{
	Info UMETA(DisplayName = "信息"),
	Warning UMETA(DisplayName = "警告"),
	Error UMETA(DisplayName = "错误"),
};

/** 定义与装配解析诊断：定位资产、角色、字段、预期/实际与建议动作。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaDefinitionDiagnostic
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova定义")
	ECirrovaDefinitionDiagnosticSeverity Severity = ECirrovaDefinitionDiagnosticSeverity::Error;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova定义")
	FName Code;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova定义")
	FString AssetPath;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova定义")
	FName RoleName;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova定义")
	ECirrovaRoleProviderKind ProviderKind = ECirrovaRoleProviderKind::Wheel;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova定义")
	int64 ProviderStableId = -1;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova定义")
	FName FieldName;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova定义")
	FString Expected;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova定义")
	FString Actual;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova定义")
	FString SuggestedAction;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova定义")
	FString Message;

	bool IsError() const { return Severity == ECirrovaDefinitionDiagnosticSeverity::Error; }
};

/** 角色声明：把语义角色名绑定到稳定的角色类型。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaRoleDeclaration
{
	GENERATED_BODY()

	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova角色",
		meta = (DisplayName = "角色名")
	)
	FName RoleName;

	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova角色",
		meta = (DisplayName = "角色类型")
	)
	ECirrovaRoleType Type = ECirrovaRoleType::Wheel;
};

/** 提供者映射：把角色解析到具体仿真对象的稳定标识。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaRoleProviderBinding
{
	GENERATED_BODY()

	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova角色",
		meta = (DisplayName = "角色名")
	)
	FName RoleName;

	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova角色",
		meta = (DisplayName = "提供者种类")
	)
	ECirrovaRoleProviderKind ProviderKind = ECirrovaRoleProviderKind::Wheel;

	// 提供者稳定标识；Kind 为 Wheel 时须为可表示为轮 StableId 的非负整数。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova角色",
		meta = (DisplayName = "提供者稳定标识")
	)
	int64 StableId = -1;
};

/** 有效角色提供者绑定的来源。 */
UENUM(BlueprintType)
enum class ECirrovaBindingSource : uint8
{
	None UMETA(DisplayName = "无"),
	AssetDefault UMETA(DisplayName = "资产默认"),
	InstanceOverride UMETA(DisplayName = "实例覆盖"),
};

/** 有效角色提供者绑定及其来源。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaEffectiveRoleBinding
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	FName RoleName;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	ECirrovaRoleType RoleType = ECirrovaRoleType::Wheel;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	FCirrovaRoleProviderBinding Binding;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	ECirrovaBindingSource Source = ECirrovaBindingSource::None;
};

namespace CirrovaRoleContract
{
	/** 车轮角色契约的字段描述表。 */
	CIRROVA_API const TArray<FCirrovaRoleFieldDescriptor>& GetWheelFieldDescriptors();

	/** 全部内置角色类型注册表。 */
	CIRROVA_API const TArray<FCirrovaRoleTypeDescriptor>& GetRoleTypeDescriptors();

	/** 按类型查找注册项；未注册返回空。 */
	CIRROVA_API const FCirrovaRoleTypeDescriptor* FindRoleTypeDescriptor(ECirrovaRoleType Type);

	/** 按类型取字段描述；未注册返回空静态数组。 */
	CIRROVA_API const TArray<FCirrovaRoleFieldInfo>& GetRoleFieldInfos(ECirrovaRoleType Type);

	/** 角色类型是否已注册。 */
	CIRROVA_API bool IsRoleTypeSupported(ECirrovaRoleType Type);

	/** 提供者种类是否被该角色类型允许。 */
	CIRROVA_API bool IsProviderKindAllowed(ECirrovaRoleType Type, ECirrovaRoleProviderKind Kind);

	/** 角色类型名是否有效（已注册且名称非空）。 */
	CIRROVA_API bool IsRoleTypeNameValid(ECirrovaRoleType Type);

	/** 按类型与字段查找描述；不存在返回空。 */
	CIRROVA_API const FCirrovaRoleFieldDescriptor* FindField(ECirrovaRoleType Type, ECirrovaRoleField Field);

	/** 角色类型名称（用于诊断）。 */
	CIRROVA_API FName GetRoleTypeName(ECirrovaRoleType Type);

	/** 提供者种类名称（用于诊断）。 */
	CIRROVA_API FName GetProviderKindName(ECirrovaRoleProviderKind Kind);
}
