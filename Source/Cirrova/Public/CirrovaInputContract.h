#pragma once

#include "CoreMinimal.h"

#include "CirrovaInputContract.generated.h"

/** 输入契约条目的值类型。 */
UENUM(BlueprintType)
enum class ECirrovaInputContractValueType : uint8
{
	Bool,
	Int,
	Float,
	Vector2D,
	Vector3D,
};

/** 反射输入契约条目：声明输入名称、类型、范围与默认值。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaInputContractEntry
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="输入契约")
	FName Name;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="输入契约")
	ECirrovaInputContractValueType Type = ECirrovaInputContractValueType::Float;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="输入契约")
	float MinValue = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="输入契约")
	float MaxValue = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="输入契约")
	float DefaultScalar = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="输入契约")
	FVector DefaultVector = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="输入契约")
	FString Unit;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="输入契约")
	FText Semantics;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="输入契约")
	bool bOneShot = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="输入契约")
	bool bContinuous = true;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="输入契约")
	FText Description;
};

namespace CirrovaInputContract
{
	/** 构造默认的 17 个内置输入契约条目（与运行时内置输入一致）。 */
	CIRROVA_API TArray<FCirrovaInputContractEntry> BuildDefaultContract();
}
