#pragma once

#include "CoreMinimal.h"

#include "CirrovaPresentationRule.generated.h"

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

/** 表现规则：把模块输出/动画/玩法值/事件映射到表现语义目标槽。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaPresentationRule
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|表现输出")
	FName RuleId;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|表现输出")
	ECirrovaPresentationRuleSourceKind SourceKind = ECirrovaPresentationRuleSourceKind::ModuleOutput;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|表现输出")
	FName SourceKey;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|表现输出")
	ECirrovaPresentationSemantic Semantic = ECirrovaPresentationSemantic::SpinAroundAxis;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|表现输出")
	FName TargetSlot;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|表现输出")
	FVector AxisLocal = FVector(0.0f, 1.0f, 0.0f);

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|表现输出")
	float Scale = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|表现输出")
	float Offset = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|表现输出")
	FText Description;
};
