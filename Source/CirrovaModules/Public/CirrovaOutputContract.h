#pragma once

#include "CoreMinimal.h"

#include "CirrovaOutputContract.generated.h"

/** 采样阶段：区分步前输入、步后结果与 GT 表现插值。 */
UENUM(BlueprintType)
enum class ECirrovaSamplePhase : uint8
{
	PreSolveInput UMETA(DisplayName = "步前输入"),
	PostSolveResult UMETA(DisplayName = "步后结果"),
	PresentationInterpolated UMETA(DisplayName = "表现插值"),
};

/** 公开输出的数值单位；相同浮点类型不表示语义可互换。 */
UENUM(BlueprintType)
enum class ECirrovaOutputUnit : uint8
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

/** 模块输出声明：类型级 schema，GT 计划与 PT 采样描述共用。 */
struct CIRROVAMODULES_API FCirrovaModuleOutputSchema
{
	FName Key;
	ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;
	ECirrovaOutputUnit Unit = ECirrovaOutputUnit::None;
	bool bContinuous = true;
	bool bRequiresConnection = false;
	FString Semantics;
};

/** 模块输出值：与 schema 键对应，带有效位；无效值不伪装为零。 */
USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaModuleOutputValue
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|ModuleOutput")
	FName Key;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|ModuleOutput")
	float Value = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|ModuleOutput")
	ECirrovaOutputUnit Unit = ECirrovaOutputUnit::None;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|ModuleOutput")
	ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|ModuleOutput")
	bool bValid = false;
};
