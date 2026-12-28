#pragma once

#include "CoreMinimal.h"

/** 命名通道值类型。 */
enum class ECirrovaChannelType : uint8
{
	Bool,
	Int,
	Float,
	Vector2D,
	Vector3D
};

/** 输入写入缓冲动作：覆盖、数值叠加或平均。 */
enum class ECirrovaInputBufferAction : uint8
{
	Override,
	Combine,
	Average
};

/** 命名通道值：按类型解释的统一存储。 */
struct CIRROVA_API FCirrovaChannelValue
{
	ECirrovaChannelType Type = ECirrovaChannelType::Float;
	bool BoolValue = false;
	int32 IntValue = 0;
	float FloatValue = 0.0f;
	FVector VectorValue = FVector::ZeroVector;

	static FCirrovaChannelValue MakeBool(const bool Value)
	{
		FCirrovaChannelValue Result;
		Result.Type = ECirrovaChannelType::Bool;
		Result.BoolValue = Value;
		return Result;
	}

	static FCirrovaChannelValue MakeInt(const int32 Value)
	{
		FCirrovaChannelValue Result;
		Result.Type = ECirrovaChannelType::Int;
		Result.IntValue = Value;
		return Result;
	}

	static FCirrovaChannelValue MakeFloat(const float Value)
	{
		FCirrovaChannelValue Result;
		Result.Type = ECirrovaChannelType::Float;
		Result.FloatValue = FMath::IsFinite(Value) ? Value : 0.0f;
		return Result;
	}

	static FCirrovaChannelValue MakeVector2D(const FVector2D& Value)
	{
		FCirrovaChannelValue Result;
		Result.Type = ECirrovaChannelType::Vector2D;
		Result.VectorValue = FVector(
			FMath::IsFinite(Value.X) ? Value.X : 0.0f,
			FMath::IsFinite(Value.Y) ? Value.Y : 0.0f,
			0.0f
		);
		return Result;
	}

	static FCirrovaChannelValue MakeVector3D(const FVector& Value)
	{
		FCirrovaChannelValue Result;
		Result.Type = ECirrovaChannelType::Vector3D;
		Result.VectorValue = FVector(
			FMath::IsFinite(Value.X) ? Value.X : 0.0f,
			FMath::IsFinite(Value.Y) ? Value.Y : 0.0f,
			FMath::IsFinite(Value.Z) ? Value.Z : 0.0f
		);
		return Result;
	}

	/** 类型中性值：Bool=false、Int=0、标量/向量=0。 */
	static FCirrovaChannelValue MakeNeutral(const ECirrovaChannelType InType)
	{
		FCirrovaChannelValue Result;
		Result.Type = InType;
		return Result;
	}

	float GetFloat() const
	{
		return Type == ECirrovaChannelType::Float ? FloatValue : 0.0f;
	}

	bool GetBool() const
	{
		return Type == ECirrovaChannelType::Bool ? BoolValue : false;
	}

	int32 GetInt() const
	{
		return Type == ECirrovaChannelType::Int ? IntValue : 0;
	}

	/** 按 BufferAction 合并新值；类型不一致时覆盖。 */
	void Apply(const FCirrovaChannelValue& NewValue, const ECirrovaInputBufferAction Action)
	{
		if (Action == ECirrovaInputBufferAction::Override || NewValue.Type != Type)
		{
			*this = NewValue;
			return;
		}
		const bool bAverage = Action == ECirrovaInputBufferAction::Average;
		const float Scale = bAverage ? 0.5f : 1.0f;
		switch (Type)
		{
		case ECirrovaChannelType::Bool:
			// 布尔通道 Combine/Average 均按逻辑或合并。
			BoolValue = BoolValue || NewValue.BoolValue;
			break;
		case ECirrovaChannelType::Int:
		{
			const double Combined = (static_cast<double>(IntValue) + static_cast<double>(NewValue.IntValue))
				* static_cast<double>(Scale);
			const double Clamped = FMath::Clamp(
				FMath::RoundToDouble(Combined),
				static_cast<double>(MIN_int32),
				static_cast<double>(MAX_int32)
			);
			IntValue = static_cast<int32>(Clamped);
			break;
		}
		case ECirrovaChannelType::Float:
			FloatValue = (FloatValue + NewValue.FloatValue) * Scale;
			if (!FMath::IsFinite(FloatValue)) { FloatValue = 0.0f; }
			break;
		case ECirrovaChannelType::Vector2D:
			VectorValue.X = (VectorValue.X + NewValue.VectorValue.X) * Scale;
			VectorValue.Y = (VectorValue.Y + NewValue.VectorValue.Y) * Scale;
			VectorValue.Z = 0.0f;
			if (!FMath::IsFinite(VectorValue.X) || !FMath::IsFinite(VectorValue.Y)) { VectorValue = FVector::ZeroVector; }
			break;
		case ECirrovaChannelType::Vector3D:
			VectorValue = (VectorValue + NewValue.VectorValue) * Scale;
			if (!FMath::IsFinite(VectorValue.X) || !FMath::IsFinite(VectorValue.Y) || !FMath::IsFinite(VectorValue.Z))
			{
				VectorValue = FVector::ZeroVector;
			}
			break;
		}
	}
};

/** 默认输入通道名（集中定义，避免各处拼写漂移）。 */
namespace CirrovaInput
{
	inline FName Throttle() { static const FName Name(TEXT("Throttle")); return Name; }
	inline FName Steering() { static const FName Name(TEXT("Steering")); return Name; }
	inline FName Brake() { static const FName Name(TEXT("Brake")); return Name; }
	inline FName Handbrake() { static const FName Name(TEXT("Handbrake")); return Name; }
	inline FName Clutch() { static const FName Name(TEXT("Clutch")); return Name; }
	inline FName Boost() { static const FName Name(TEXT("Boost")); return Name; }
	inline FName Pitch() { static const FName Name(TEXT("Pitch")); return Name; }
	inline FName Roll() { static const FName Name(TEXT("Roll")); return Name; }
	inline FName Yaw() { static const FName Name(TEXT("Yaw")); return Name; }
	inline FName Gear() { static const FName Name(TEXT("Gear")); return Name; }
	inline FName Reverse() { static const FName Name(TEXT("Reverse")); return Name; }
	inline FName ChangeUp() { static const FName Name(TEXT("ChangeUp")); return Name; }
	inline FName ChangeDown() { static const FName Name(TEXT("ChangeDown")); return Name; }
	inline FName TransmissionNeutral() { static const FName Name(TEXT("TransmissionNeutral")); return Name; }
	inline FName EngineEnabled() { static const FName Name(TEXT("EngineEnabled")); return Name; }
	inline FName LeftTrackRatio() { static const FName Name(TEXT("LeftTrackRatio")); return Name; }
	inline FName RightTrackRatio() { static const FName Name(TEXT("RightTrackRatio")); return Name; }

	/** 将标量量化到 Steps 个离散级；Steps<=0 时直通。 */
	inline float Quantize(const float Value, const int32 Steps)
	{
		if (!FMath::IsFinite(Value)) { return 0.0f; }
		if (Steps <= 0) { return Value; }
		const float Scale = static_cast<float>(Steps);
		const float Scaled = Value * Scale;
		if (!FMath::IsFinite(Scaled)) { return Value > 0.0f ? 1.0f : -1.0f; }
		return FMath::Clamp(FMath::RoundToFloat(Scaled) / Scale, -1.0f, 1.0f);
	}
}

/** 单个 GT 物理预步输出的控制帧。 */
struct CIRROVA_API FCirrovaControlFrame
{
	float Throttle = 0.0f;
	float Steering = 0.0f;
	float Brake = 0.0f;
	float Handbrake = 0.0f;
	float Clutch = 0.0f;
	float Boost = 0.0f;
	float Pitch = 0.0f;
	float Roll = 0.0f;
	float Yaw = 0.0f;
	int32 Gear = 1;
	bool bReverseRequest = false;
	bool bChangeUpPressed = false;
	bool bChangeDownPressed = false;
	bool bNeutralReset = false;
	bool bEngineEnabled = true;
	bool bKeepVehicleAwake = false;
	/** 履带左右比输入；bHasTrackRatios=false 时使用默认映射。 */
	float LeftTrackRatio = 1.0f;
	float RightTrackRatio = 1.0f;
	bool bHasTrackRatios = false;
	/** 录制帧标记：回放时跳过闸门/平滑/量化。 */
	bool bFinalFrame = false;
	TMap<FName, FCirrovaChannelValue> Channels;
	TMap<FName, FCirrovaChannelValue> States;

	void ResetValues()
	{
		Throttle = 0.0f;
		Steering = 0.0f;
		Brake = 0.0f;
		Handbrake = 0.0f;
		Clutch = 0.0f;
		Boost = 0.0f;
		Pitch = 0.0f;
		Roll = 0.0f;
		Yaw = 0.0f;
		Gear = 1;
		bReverseRequest = false;
		bChangeUpPressed = false;
		bChangeDownPressed = false;
		bNeutralReset = false;
		bEngineEnabled = true;
		bKeepVehicleAwake = false;
		LeftTrackRatio = 1.0f;
		RightTrackRatio = 1.0f;
		bHasTrackRatios = false;
		Channels.Reset();
		States.Reset();
	}
};
