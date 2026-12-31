#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleParameterValue.generated.h"

/** 模块参数值类型标签。 */
UENUM(BlueprintType)
enum class ECirrovaParameterValueType : uint8
{
	Bool,
	Int32,
	Float,
	Enum,
	Vector,
	Curve
};

/** 类型化模块参数值；仅 Type 对应的字段有效。 */
USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaParameterValue
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Parameter")
	ECirrovaParameterValueType Type = ECirrovaParameterValueType::Float;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Parameter")
	bool BoolValue = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Parameter")
	int32 IntValue = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Parameter")
	float FloatValue = 0.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Parameter")
	FName EnumValue;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Parameter")
	FVector VectorValue = FVector::ZeroVector;

	/** 曲线控制点：X 严格递增，端点外钳制。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Parameter")
	TArray<FVector2D> CurvePoints;

	FCirrovaParameterValue() = default;

	FCirrovaParameterValue(const float InValue)
		: Type(ECirrovaParameterValueType::Float)
		, FloatValue(InValue)
	{
	}

	FCirrovaParameterValue(const int32 InValue)
		: Type(ECirrovaParameterValueType::Int32)
		, IntValue(InValue)
	{
	}

	FCirrovaParameterValue(const bool bInValue)
		: Type(ECirrovaParameterValueType::Bool)
		, BoolValue(bInValue)
	{
	}

	static FCirrovaParameterValue MakeFloat(const float InValue)
	{
		FCirrovaParameterValue Value;
		Value.Type = ECirrovaParameterValueType::Float;
		Value.FloatValue = InValue;
		return Value;
	}

	static FCirrovaParameterValue MakeInt(const int32 InValue)
	{
		FCirrovaParameterValue Value;
		Value.Type = ECirrovaParameterValueType::Int32;
		Value.IntValue = InValue;
		return Value;
	}

	static FCirrovaParameterValue MakeBool(const bool bInValue)
	{
		FCirrovaParameterValue Value;
		Value.Type = ECirrovaParameterValueType::Bool;
		Value.BoolValue = bInValue;
		return Value;
	}

	static FCirrovaParameterValue MakeEnum(const FName InValue)
	{
		FCirrovaParameterValue Value;
		Value.Type = ECirrovaParameterValueType::Enum;
		Value.EnumValue = InValue;
		return Value;
	}

	static FCirrovaParameterValue MakeVector(const FVector& InValue)
	{
		FCirrovaParameterValue Value;
		Value.Type = ECirrovaParameterValueType::Vector;
		Value.VectorValue = InValue;
		return Value;
	}

	static FCirrovaParameterValue MakeCurve(const TArray<FVector2D>& InPoints)
	{
		FCirrovaParameterValue Value;
		Value.Type = ECirrovaParameterValueType::Curve;
		Value.CurvePoints = InPoints;
		return Value;
	}

	/** 仅判断当前类型对应字段是否有限；不检查曲线形状。 */
	bool IsFinite() const
	{
		switch (Type)
		{
		case ECirrovaParameterValueType::Bool:
		case ECirrovaParameterValueType::Int32:
		case ECirrovaParameterValueType::Enum:
			return true;
		case ECirrovaParameterValueType::Float:
			return FMath::IsFinite(FloatValue);
		case ECirrovaParameterValueType::Vector:
			return FMath::IsFinite(VectorValue.X)
				&& FMath::IsFinite(VectorValue.Y)
				&& FMath::IsFinite(VectorValue.Z);
		case ECirrovaParameterValueType::Curve:
			for (const FVector2D& Point : CurvePoints)
			{
				if (!FMath::IsFinite(Point.X) || !FMath::IsFinite(Point.Y))
				{
					return false;
				}
			}
			return true;
		default:
			return false;
		}
	}

	/** 转为数值；仅 Float/Int32/Bool 有效，Float 非有限时返回 Default。 */
	float GetNumeric(const float Default) const
	{
		switch (Type)
		{
		case ECirrovaParameterValueType::Float:
			return FMath::IsFinite(FloatValue) ? FloatValue : Default;
		case ECirrovaParameterValueType::Int32:
			return static_cast<float>(IntValue);
		case ECirrovaParameterValueType::Bool:
			return BoolValue ? 1.0f : 0.0f;
		default:
			return Default;
		}
	}

	/** 类型与对应字段逐值比较，用于确定性签名与比较。 */
	bool Equals(const FCirrovaParameterValue& Other) const
	{
		if (Type != Other.Type)
		{
			return false;
		}
		switch (Type)
		{
		case ECirrovaParameterValueType::Bool:
			return BoolValue == Other.BoolValue;
		case ECirrovaParameterValueType::Int32:
			return IntValue == Other.IntValue;
		case ECirrovaParameterValueType::Float:
			return FloatValue == Other.FloatValue;
		case ECirrovaParameterValueType::Enum:
			return EnumValue == Other.EnumValue;
		case ECirrovaParameterValueType::Vector:
			return VectorValue.X == Other.VectorValue.X
				&& VectorValue.Y == Other.VectorValue.Y
				&& VectorValue.Z == Other.VectorValue.Z;
		case ECirrovaParameterValueType::Curve:
			if (CurvePoints.Num() != Other.CurvePoints.Num())
			{
				return false;
			}
			for (int32 Index = 0; Index < CurvePoints.Num(); ++Index)
			{
				if (CurvePoints[Index].X != Other.CurvePoints[Index].X
					|| CurvePoints[Index].Y != Other.CurvePoints[Index].Y)
				{
					return false;
				}
			}
			return true;
		default:
			return false;
		}
	}
};
