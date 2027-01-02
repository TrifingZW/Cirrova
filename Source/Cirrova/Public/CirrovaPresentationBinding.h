#pragma once

#include "CoreMinimal.h"
#include "Engine/EngineTypes.h"
#include "UObject/Interface.h"
#include "CirrovaPresentationRule.h"

#include "CirrovaPresentationBinding.generated.h"

class USceneComponent;
class UAudioComponent;
class UObject;

/** 表现绑定的数据来源。 */
UENUM(BlueprintType)
enum class ECirrovaPresentationSource : uint8
{
	WheelTravel UMETA(DisplayName = "车轮行程"),
	WheelSteerAngle UMETA(DisplayName = "车轮转向角"),
	WheelSpinAngle UMETA(DisplayName = "车轮自转角"),
	WheelInContact UMETA(DisplayName = "车轮接地"),
	WheelContactPoint UMETA(DisplayName = "车轮接触点"),
	WheelSlipRatio UMETA(DisplayName = "轮胎滑移率"),
	WheelOmega UMETA(DisplayName = "车轮角速度"),
	EngineRPM UMETA(DisplayName = "发动机转速"),
	VehicleSpeedKmh UMETA(DisplayName = "车速"),
	/** 通用 GT 玩法数值来源（泵速/流量/库存等）；由 DataKey 指定键。 */
	GameplayValue UMETA(DisplayName = "玩法数值"),
	/** 模块输出动画状态来源；由 ModuleStableId 指定模块。 */
	ModuleAnimation UMETA(DisplayName = "模块动画"),
	/** 模块输出标量来源；由 ModuleStableId 指定模块、DataKey 指定输出键。 */
	ModuleOutput UMETA(DisplayName = "模块输出"),
};

/** 表现输出目标类型。 */
UENUM(BlueprintType)
enum class ECirrovaPresentationTargetKind : uint8
{
	SceneComponentTransform UMETA(DisplayName = "场景组件变换"),
	SceneComponentVisibility UMETA(DisplayName = "场景组件可见性"),
	AudioParameter UMETA(DisplayName = "音频参数"),
	CustomTarget UMETA(DisplayName = "自定义目标"),
	SkeletalBoneTransform UMETA(DisplayName = "骨骼变换"),
};

/** 表现诊断严重度。 */
UENUM(BlueprintType)
enum class ECirrovaPresentationDiagnosticSeverity : uint8
{
	Info UMETA(DisplayName = "信息"),
	Warning UMETA(DisplayName = "警告"),
	Error UMETA(DisplayName = "错误"),
};

/** 表现绑定诊断条目。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaPresentationDiagnostic
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	ECirrovaPresentationDiagnosticSeverity Severity = ECirrovaPresentationDiagnosticSeverity::Error;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	FName Code;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	int32 BindingIndex = INDEX_NONE;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	FName BindingName;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	FName RoleName;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	ECirrovaPresentationSource Source = ECirrovaPresentationSource::WheelTravel;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	ECirrovaPresentationTargetKind TargetKind = ECirrovaPresentationTargetKind::SceneComponentTransform;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	FString Expected;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	FString Actual;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	FString SuggestedAction;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	FString Message;

	bool IsError() const { return Severity == ECirrovaPresentationDiagnosticSeverity::Error; }
};

/** 一次表现更新样本；供自定义目标、调试与测试读取。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaPresentationSample
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	FName BindingName;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	FName RoleName;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	ECirrovaPresentationSource Source = ECirrovaPresentationSource::WheelTravel;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	ECirrovaPresentationTargetKind TargetKind = ECirrovaPresentationTargetKind::SceneComponentTransform;

	// 标量输出（已应用 ValueScale/ValueOffset；布尔来源映射为 0/1）。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	float Value = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	FVector VectorValue = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	FQuat RotationValue = FQuat::Identity;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	FVector LocationValue = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	bool bBoolValue = false;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	bool bValid = false;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	bool bInterpolated = false;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	int32 VehicleGeneration = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova表现")
	float TimeSeconds = 0.0f;
};

/** 可选自定义表现目标接口：蓝图或 C++ 均可实现；组件在 GT 直接调用，无需每帧 Actor 轮询。 */
UINTERFACE(Blueprintable, BlueprintType)
class CIRROVA_API UCirrovaPresentationTarget : public UInterface
{
	GENERATED_BODY()
};

class CIRROVA_API ICirrovaPresentationTarget
{
	GENERATED_BODY()

public:
	UFUNCTION(
		BlueprintNativeEvent,
		BlueprintCallable,
		Category = "Cirrova表现",
		meta = (DisplayName = "接收表现样本")
	)
	void OnPresentationSample(const FCirrovaPresentationSample& Sample);
};

/** 单条类型化表现绑定：来源、目标、显式转换与多输入组合选项。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaPresentationBinding
{
	GENERATED_BODY()

	// 绑定名称（调试与自定义目标通道用；空时使用绑定索引）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "绑定名称")
	)
	FName BindingName;

	// 角色名；车轮来源与变换绑定必须指向已声明的 Wheel 角色。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "角色名")
	)
	FName RoleName;

	// 模块动画来源使用的模块稳定 ID（必须 > 0）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "模块稳定 ID")
	)
	int64 ModuleStableId = 0;

	// 定义规则绑定：非空时结合 ModuleStableId 在有效表现规则中查找对应 RuleId。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "规则 ID")
	)
	FName RuleId;

	// 骨骼变换目标使用的骨骼名称（必须非空）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "骨骼名称")
	)
	FName BoneName = NAME_None;

	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "数据来源")
	)
	ECirrovaPresentationSource Source = ECirrovaPresentationSource::WheelTravel;

	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "目标类型")
	)
	ECirrovaPresentationTargetKind TargetKind = ECirrovaPresentationTargetKind::SceneComponentTransform;

	// 场景目标直接引用（优先于 FComponentReference）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "场景目标组件")
	)
	TObjectPtr<USceneComponent> SceneTarget = nullptr;

	// 场景目标组件引用（可从 Actor 组件拾取）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "场景目标引用")
	)
	FComponentReference SceneTargetReference{};

	// 音频目标直接引用（优先于 FComponentReference）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "音频目标组件")
	)
	TObjectPtr<UAudioComponent> AudioTarget = nullptr;

	// 音频目标组件引用。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "音频目标引用")
	)
	FComponentReference AudioTargetReference{};

	// 自定义目标（实现 ICirrovaPresentationTarget）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "自定义目标")
	)
	TObjectPtr<UObject> CustomTarget = nullptr;

	// 通用玩法数值键（Source 为 GameplayValue 时读取组件发布的值）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "玩法数值键")
	)
	FName DataKey = NAME_None;

	// GameplayValue + SceneComponentTransform：true 绕 SpinAxisLocal 旋转（值=弧度）；false 沿 GameplayValueAxis 平移（值=cm）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "玩法数值驱动旋转")
	)
	bool bGameplayValueRotate = false;

	// 玩法数值驱动平移时的局部轴。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "玩法数值平移轴")
	)
	FVector GameplayValueAxis = FVector(0.0f, 0.0f, 1.0f);

	// 音频参数名或自定义目标通道名（用于写入冲突判断）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "目标参数/通道名")
	)
	FName ParameterName;

	// 变换绑定：显式选择参与组合的车轮输入。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova表现", meta = (DisplayName = "组合行程"))
	bool bAnimateTravel = true;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova表现", meta = (DisplayName = "组合转向"))
	bool bAnimateSteer = true;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova表现", meta = (DisplayName = "组合自转"))
	bool bAnimateSpin = true;

	// 使用原始物理步样本而非插值视图；离散接地始终取最新原始样本。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova表现", meta = (DisplayName = "使用原始样本"))
	bool bUseRawSample = false;

	// 反转自转方向（与轮配置方向异或）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova表现", meta = (DisplayName = "反转自转"))
	bool bReverseSpin = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova表现", meta = (DisplayName = "使用自定义自转轴"))
	bool bUseCustomSpinAxis = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova表现", meta = (DisplayName = "自转轴 (本地)"))
	FVector SpinAxisLocal = FVector(0.0f, 1.0f, 0.0f);

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova表现", meta = (DisplayName = "转向轴 (本地)"))
	FVector SteerAxisLocal = FVector(0.0f, 0.0f, 1.0f);

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova表现", meta = (DisplayName = "动画偏移 (cm)"))
	FVector AnimationOffset = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova表现", meta = (DisplayName = "组件偏移"))
	FTransform ComponentOffset = FTransform::Identity;

	// 可见性绑定：输出 = 来源布尔值异或反转。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova表现", meta = (DisplayName = "反转可见性来源"))
	bool bInvertVisibilitySource = false;

	// 音频/自定义标量映射：Value = Source * ValueScale + ValueOffset。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova表现", meta = (DisplayName = "数值倍率"))
	float ValueScale = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova表现", meta = (DisplayName = "数值偏移"))
	float ValueOffset = 0.0f;
};

/** 合并定义默认与资产覆盖后的有效表现规则（按模块实例）。 */
struct CIRROVA_API FCirrovaEffectivePresentationRule
{
	int64 ModuleStableId = 0;
	FCirrovaPresentationRule Rule;
	bool bEnabled = true;
};

/** 碰撞抑制绑定：按目标组件显式覆盖碰撞启用模式与响应。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaCollisionBinding
{
	GENERATED_BODY()

	FCirrovaCollisionBinding();

	// 目标场景组件直接引用（优先于 Component）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "目标场景组件")
	)
	TObjectPtr<USceneComponent> SceneTarget = nullptr;

	// 目标组件引用（从 Actor 组件拾取）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "目标组件")
	)
	FComponentReference Component{};

	// 绑定总开关。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "启用")
	)
	bool bEnabled = true;

	// false 表示不抑制并恢复原状态。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "抑制碰撞")
	)
	bool bSuppress = true;

	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "抑制碰撞模式")
	)
	TEnumAsByte<ECollisionEnabled::Type> SuppressedCollisionMode = ECollisionEnabled::QueryOnly;

	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova表现",
		meta = (DisplayName = "抑制碰撞响应")
	)
	FCollisionResponseContainer SuppressedCollisionResponses{};
};

/** 车轮表现位姿组合输入；轴与自由长度均在绑定语义下显式给出。 */
struct FCirrovaPresentationWheelPoseInputs
{
	// 有符号悬挂行程（m，压缩为正）。
	float TravelM = 0.0f;
	// 转向角（deg）。
	float SteerAngleDegrees = 0.0f;
	// 自转角（rad）。
	float SpinAngleRad = 0.0f;
	// 悬挂轴（目标父组件局部空间）。
	FVector SuspensionAxisLocal = FVector::UpVector;
	// 默认自转轴（目标父组件局部空间）。
	FVector DefaultSpinAxisLocal = FVector(0.0f, 1.0f, 0.0f);
	// 轮配置自带的默认反转方向。
	bool bDefaultReverseSpin = false;
};

namespace CirrovaPresentation
{
	CIRROVA_API FCirrovaPresentationBinding MakeWheelTireBinding(
		FName RoleName,
		USceneComponent* Target,
		FName BindingName = NAME_None
	);

	CIRROVA_API FCirrovaPresentationBinding MakeWheelCaliperBinding(
		FName RoleName,
		USceneComponent* Target,
		FName BindingName = NAME_None
	);

	CIRROVA_API FCirrovaPresentationBinding MakeWheelContactEffectBinding(
		FName RoleName,
		USceneComponent* Target,
		FName BindingName = NAME_None
	);

	CIRROVA_API FCirrovaPresentationBinding MakeAudioParameterBinding(
		FName BindingName,
		ECirrovaPresentationSource Source,
		FName RoleName,
		UAudioComponent* Audio,
		FName ParameterName,
		float Scale = 1.0f,
		float Offset = 0.0f
	);

	CIRROVA_API FCirrovaPresentationBinding MakeCustomBinding(
		FName BindingName,
		ECirrovaPresentationSource Source,
		FName RoleName,
		UObject* CustomTarget,
		FName ParameterName = NAME_None,
		float Scale = 1.0f,
		float Offset = 0.0f
	);

	CIRROVA_API TArray<FCirrovaPresentationBinding> MakeDefaultWheelPresentations(
		FName RoleName,
		USceneComponent* Tire,
		USceneComponent* Caliper = nullptr,
		USceneComponent* ContactEffect = nullptr
	);

	CIRROVA_API bool IsWheelRoleSource(ECirrovaPresentationSource Source);
	CIRROVA_API bool IsBooleanSource(ECirrovaPresentationSource Source);
	CIRROVA_API bool IsVectorSource(ECirrovaPresentationSource Source);
	CIRROVA_API bool IsSourceCompatible(
		ECirrovaPresentationSource Source,
		ECirrovaPresentationTargetKind TargetKind,
		FString* OutReason = nullptr
	);
	CIRROVA_API FString DescribeSource(ECirrovaPresentationSource Source);
	CIRROVA_API FString DescribeTargetKind(ECirrovaPresentationTargetKind TargetKind);

	/** 组合静止位姿、显式偏移、行程、转向与自转，输出目标相对变换；输入非法时返回 false。 */
	CIRROVA_API bool ComputeWheelPresentationTransform(
		const FCirrovaPresentationBinding& Binding,
		const FTransform& RestRelative,
		const FCirrovaPresentationWheelPoseInputs& Inputs,
		FTransform& OutLocalTransform
	);
}
