#pragma once

#include "CoreMinimal.h"
#include "CirrovaOutputContract.h"
#include "CirrovaRoleContract.h"

#include "CirrovaObservation.generated.h"

/** GT 消费的观测样本：带有效位、采样阶段与单位；缺失不等于零。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaObservationSample
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Observation")
	FName StableKey;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Observation")
	float Value = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Observation")
	bool bValid = false;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Observation")
	ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Observation")
	ECirrovaOutputUnit Unit = ECirrovaOutputUnit::None;
};

/** 角色解析与只读查询结果状态。 */
UENUM(BlueprintType)
enum class ECirrovaRoleQueryResult : uint8
{
	// 读取：本代次与布局存在有效样本，数值可为合法零值。
	SampleValid UMETA(DisplayName = "有效样本"),
	// 解析：角色与提供者在当前布局中已解析为句柄。
	HandleResolved UMETA(DisplayName = "句柄已解析"),
	// 角色已声明但没有提供者映射。
	Unbound UMETA(DisplayName = "未绑定"),
	// 角色未在契约中声明。
	RoleNotDeclared UMETA(DisplayName = "角色未声明"),
	// 声明或映射重复、类型或提供者种类不受支持、稳定标识非法。
	RoleInvalid UMETA(DisplayName = "角色或映射非法"),
	// 提供者稳定标识不在当前活动布局中（例如车轮已禁用）。
	ProviderUnavailable UMETA(DisplayName = "提供者不可用"),
	// 已绑定且提供者存在，但本代次尚无已接纳的物理步样本。
	PendingSample UMETA(DisplayName = "等待本代次样本"),
	// 句柄属于更早的车辆代次、布局、绑定或其他组件实例。
	StaleHandle UMETA(DisplayName = "句柄已失效"),
	// 未初始化或重复使用的默认句柄。
	InvalidHandle UMETA(DisplayName = "句柄无效"),
	// 组件未激活、非游戏线程，或无法证明输出数据身份。
	Unavailable UMETA(DisplayName = "当前不可用"),
};

/** 角色诊断严重度。 */
UENUM(BlueprintType)
enum class ECirrovaRoleDiagnosticSeverity : uint8
{
	Info UMETA(DisplayName = "信息"),
	Warning UMETA(DisplayName = "警告"),
	Error UMETA(DisplayName = "错误"),
};

/** 角色诊断条目：声明、映射、布局或数据身份问题。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaRoleDiagnostic
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	ECirrovaRoleDiagnosticSeverity Severity = ECirrovaRoleDiagnosticSeverity::Error;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	FName Code;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	FName RoleName;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	ECirrovaRoleType RoleType = ECirrovaRoleType::Wheel;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	ECirrovaRoleProviderKind ProviderKind = ECirrovaRoleProviderKind::Wheel;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int64 StableId = -1;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	FString Message;
};

/** 运行时只读角色句柄：绑定组件实例、车辆代次、实际轮布局与提供者身份。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaRoleHandle
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	FName RoleName;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	ECirrovaRoleType RoleType = ECirrovaRoleType::Wheel;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	ECirrovaRoleProviderKind ProviderKind = ECirrovaRoleProviderKind::Wheel;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int64 ProviderStableId = -1;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int32 ComponentInstanceId = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int32 VehicleGeneration = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int64 LayoutId = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int32 WheelSlot = INDEX_NONE;

	/** 句柄是否已填充（不表示其代次仍然有效）。 */
	bool IsSet() const
	{
		return ComponentInstanceId != 0 && VehicleGeneration > 0 && !RoleName.IsNone();
	}
};

/** 车轮角色的一次只读样本。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaWheelRoleSample
{
	GENERATED_BODY()

	// 悬挂有符号行程（m）：自由长度为零位，压缩为正。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色", meta = (DisplayName = "悬挂行程 (m)"))
	float TravelM = 0.0f;

	// 转向角（deg，容器约定正值为右转）。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色", meta = (DisplayName = "转向角 (deg)"))
	float SteerAngleDegrees = 0.0f;

	// 自转角累计相位（rad）。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色", meta = (DisplayName = "自转角 (rad)"))
	float SpinAngleRad = 0.0f;

	// 本步是否接地（离散值，不插值）。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色", meta = (DisplayName = "接地"))
	bool bInContact = false;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	FName RoleName;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int64 ProviderStableId = -1;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int32 WheelSlot = INDEX_NONE;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int32 VehicleGeneration = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int64 LayoutId = 0;

	// 样本来源物理步的内部时间戳（s）。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	float SampleTimeSeconds = 0.0f;

	// true 表示来自表现插值视图；false 表示原始物理步样本。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	bool bPresentation = false;
};

/** 通用角色字段样本的值类型。 */
UENUM(BlueprintType)
enum class ECirrovaRoleSampleValueType : uint8
{
	Bool UMETA(DisplayName = "布尔"),
	Int UMETA(DisplayName = "整数"),
	Float UMETA(DisplayName = "浮点"),
	Vector3D UMETA(DisplayName = "三维向量"),
};

/** 通用角色字段的一次只读样本。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaRoleFieldSample
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	FName RoleName;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	FName FieldName;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	ECirrovaRoleSampleValueType ValueType = ECirrovaRoleSampleValueType::Float;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	bool bBoolValue = false;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int32 IntValue = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	float FloatValue = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	FVector VectorValue = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	bool bValid = false;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	float SampleTimeSeconds = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int32 VehicleGeneration = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int64 LayoutId = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	bool bPresentation = false;
};

/** 载具 GT 缓存的拓扑计数诊断（不读取物理线程运行态）。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaRoleTopologySnapshot
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int32 GraphEdgeCount = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int32 GraphPortCount = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova角色")
	int32 RotationalIslandCount = 0;
};
