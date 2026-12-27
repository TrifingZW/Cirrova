#include "CirrovaInputProducer.h"

#include "CirrovaVehicleComponent.h"

namespace
{
	ECirrovaChannelType BuiltinChannelType(const FName Name)
	{
		if (Name == CirrovaInput::Gear()) { return ECirrovaChannelType::Int; }
		if (Name == CirrovaInput::Reverse()
			|| Name == CirrovaInput::ChangeUp()
			|| Name == CirrovaInput::ChangeDown()
			|| Name == CirrovaInput::TransmissionNeutral()
			|| Name == CirrovaInput::EngineEnabled())
		{
			return ECirrovaChannelType::Bool;
		}
		return ECirrovaChannelType::Float;
	}

	FCirrovaChannelValue BuiltinChannelDefault(const FName Name)
	{
		const ECirrovaChannelType Type = BuiltinChannelType(Name);
		if (Type == ECirrovaChannelType::Bool)
		{
			return FCirrovaChannelValue::MakeBool(Name == CirrovaInput::EngineEnabled());
		}
		if (Type == ECirrovaChannelType::Int)
		{
			return FCirrovaChannelValue::MakeInt(1);
		}
		return FCirrovaChannelValue::MakeFloat(0.0f);
	}

	FCirrovaChannelValue SanitizeChannelValue(const FCirrovaChannelValue& Value)
	{
		switch (Value.Type)
		{
		case ECirrovaChannelType::Bool:
			return FCirrovaChannelValue::MakeBool(Value.BoolValue);
		case ECirrovaChannelType::Int:
			return FCirrovaChannelValue::MakeInt(Value.IntValue);
		case ECirrovaChannelType::Float:
			return FCirrovaChannelValue::MakeFloat(Value.FloatValue);
		case ECirrovaChannelType::Vector2D:
			return FCirrovaChannelValue::MakeVector2D(FVector2D(Value.VectorValue.X, Value.VectorValue.Y));
		case ECirrovaChannelType::Vector3D:
			return FCirrovaChannelValue::MakeVector3D(Value.VectorValue);
		default:
			return FCirrovaChannelValue::MakeFloat(0.0f);
		}
	}
}

void UCirrovaVehicleInputProducer::Initialize(UCirrovaVehicleComponent* InVehicle)
{
	Vehicle = InVehicle;
}

void UCirrovaVehicleInputProducer::ProduceInput(float, FCirrovaControlFrame&)
{
}

void UCirrovaDefaultInputProducer::Initialize(UCirrovaVehicleComponent* InVehicle)
{
	Super::Initialize(InVehicle);
	Channels.Reset();

	const FName Builtins[] = {
		CirrovaInput::Throttle(),
		CirrovaInput::Steering(),
		CirrovaInput::Brake(),
		CirrovaInput::Handbrake(),
		CirrovaInput::Clutch(),
		CirrovaInput::Boost(),
		CirrovaInput::Pitch(),
		CirrovaInput::Roll(),
		CirrovaInput::Yaw(),
		CirrovaInput::Gear(),
		CirrovaInput::Reverse(),
		CirrovaInput::ChangeUp(),
		CirrovaInput::ChangeDown(),
		CirrovaInput::TransmissionNeutral(),
		CirrovaInput::EngineEnabled()
	};
	for (const FName Name : Builtins)
	{
		DeclareChannel(Name, BuiltinChannelType(Name));
	}
}

void UCirrovaDefaultInputProducer::DeclareChannel(const FName Name, const ECirrovaChannelType Type)
{
	if (Name.IsNone()) { return; }
	if (FChannelState* Existing = Channels.Find(Name))
	{
		if (Existing->Type != Type)
		{
			Existing->Type = Type;
			Existing->Target = FCirrovaChannelValue::MakeNeutral(Type);
			Existing->Smoothed = FCirrovaChannelValue::MakeNeutral(Type);
		}
		Existing->bDeclared = true;
		return;
	}
	FChannelState& State = Channels.Add(Name);
	State.Type = Type;
	const FCirrovaChannelValue DefaultValue = BuiltinChannelDefault(Name);
	State.Target = DefaultValue.Type == Type ? DefaultValue : FCirrovaChannelValue::MakeNeutral(Type);
	State.Smoothed = State.Target;
	State.bDeclared = true;
}

void UCirrovaDefaultInputProducer::SetChannelValue(
	const FName Name,
	const FCirrovaChannelValue& Value,
	const ECirrovaInputBufferAction Action
)
{
	if (Name.IsNone()) { return; }
	const FCirrovaChannelValue SafeValue = SanitizeChannelValue(Value);
	FChannelState* State = Channels.Find(Name);
	if (!State)
	{
		DeclareChannel(Name, SafeValue.Type);
		State = Channels.Find(Name);
	}
	if (!State) { return; }
	if (State->Type != SafeValue.Type)
	{
		State->Type = SafeValue.Type;
		State->Target = FCirrovaChannelValue::MakeNeutral(SafeValue.Type);
		State->Smoothed = FCirrovaChannelValue::MakeNeutral(SafeValue.Type);
	}
	State->Target.Apply(SafeValue, Action);
}

bool UCirrovaDefaultInputProducer::GetChannelValue(
	const FName Name,
	FCirrovaChannelValue& OutValue
) const
{
	const FChannelState* State = Channels.Find(Name);
	if (!State) { return false; }
	OutValue = State->Target;
	return true;
}

void UCirrovaDefaultInputProducer::SetChannelSmoothing(
	const FName Name,
	const float RiseRatePerSec,
	const float FallRatePerSec
)
{
	if (Name.IsNone()) { return; }
	FChannelState* State = Channels.Find(Name);
	if (!State)
	{
		DeclareChannel(Name, BuiltinChannelType(Name));
		State = Channels.Find(Name);
	}
	if (!State) { return; }
	State->RiseRate = FMath::IsFinite(RiseRatePerSec) ? FMath::Max(RiseRatePerSec, 0.0f) : 0.0f;
	State->FallRate = FMath::IsFinite(FallRatePerSec) ? FMath::Max(FallRatePerSec, 0.0f) : 0.0f;
}

void UCirrovaDefaultInputProducer::ClearBuffers()
{
	for (TPair<FName, FChannelState>& Pair : Channels)
	{
		FChannelState& State = Pair.Value;
		const FCirrovaChannelValue DefaultValue = BuiltinChannelDefault(Pair.Key);
		State.Target = DefaultValue.Type == State.Type ? DefaultValue : FCirrovaChannelValue::MakeNeutral(State.Type);
		State.Smoothed = State.Target;
	}
}

void UCirrovaDefaultInputProducer::ResetState()
{
	for (TPair<FName, FChannelState>& Pair : Channels)
	{
		FChannelState& State = Pair.Value;
		State.Smoothed = FCirrovaChannelValue::MakeNeutral(State.Type);
		State.Target = FCirrovaChannelValue::MakeNeutral(State.Type);
	}
}

float UCirrovaDefaultInputProducer::MoveToward(
	const float Current,
	const float Target,
	const float RiseRate,
	const float FallRate,
	const float DeltaTime
)
{
	if (!FMath::IsFinite(Current)) { return FMath::IsFinite(Target) ? Target : 0.0f; }
	if (!FMath::IsFinite(Target)) { return Current; }
	if (RiseRate <= 0.0f && FallRate <= 0.0f) { return Target; }
	const float Rate = FMath::Abs(Target) > FMath::Abs(Current) ? RiseRate : FallRate;
	if (Rate <= 0.0f) { return Target; }
	const float MaxDelta = Rate * FMath::Max(DeltaTime, 0.0f);
	if (MaxDelta <= 0.0f) { return Current; }
	return FMath::Clamp(Target, Current - MaxDelta, Current + MaxDelta);
}

FVector UCirrovaDefaultInputProducer::MoveVectorToward(
	const FVector& Current,
	const FVector& Target,
	const float RiseRate,
	const float FallRate,
	const float DeltaTime
)
{
	return FVector(
		MoveToward(Current.X, Target.X, RiseRate, FallRate, DeltaTime),
		MoveToward(Current.Y, Target.Y, RiseRate, FallRate, DeltaTime),
		MoveToward(Current.Z, Target.Z, RiseRate, FallRate, DeltaTime)
	);
}

void UCirrovaDefaultInputProducer::ProduceInput(
	const float DeltaTime,
	FCirrovaControlFrame& InOutFrame
)
{
	const float SafeDeltaTime = FMath::IsFinite(DeltaTime) && DeltaTime > 0.0f ? DeltaTime : 0.0f;
	for (TPair<FName, FChannelState>& Pair : Channels)
	{
		FChannelState& State = Pair.Value;
		switch (State.Type)
		{
		case ECirrovaChannelType::Bool:
			State.Smoothed.BoolValue = State.Target.BoolValue;
			break;
		case ECirrovaChannelType::Int:
			State.Smoothed.IntValue = State.Target.IntValue;
			break;
		case ECirrovaChannelType::Float:
			State.Smoothed.FloatValue = MoveToward(
				State.Smoothed.FloatValue,
				State.Target.FloatValue,
				State.RiseRate,
				State.FallRate,
				SafeDeltaTime
			);
			break;
		case ECirrovaChannelType::Vector2D:
			State.Smoothed.VectorValue = MoveVectorToward(
				State.Smoothed.VectorValue,
				FVector(State.Target.VectorValue.X, State.Target.VectorValue.Y, 0.0f),
				State.RiseRate,
				State.FallRate,
				SafeDeltaTime
			);
			break;
		case ECirrovaChannelType::Vector3D:
			State.Smoothed.VectorValue = MoveVectorToward(
				State.Smoothed.VectorValue,
				State.Target.VectorValue,
				State.RiseRate,
				State.FallRate,
				SafeDeltaTime
			);
			break;
		}
	}

	const auto ReadFloat = [this](const FName Name) -> float
	{
		const FChannelState* State = Channels.Find(Name);
		return State ? State->Smoothed.FloatValue : 0.0f;
	};
	const auto ReadInt = [this](const FName Name) -> int32
	{
		const FChannelState* State = Channels.Find(Name);
		return State ? State->Smoothed.IntValue : 0;
	};
	const auto ReadBool = [this](const FName Name) -> bool
	{
		const FChannelState* State = Channels.Find(Name);
		return State ? State->Smoothed.BoolValue : false;
	};

	InOutFrame.ResetValues();
	InOutFrame.bFinalFrame = false;
	InOutFrame.Throttle = ReadFloat(CirrovaInput::Throttle());
	InOutFrame.Steering = ReadFloat(CirrovaInput::Steering());
	InOutFrame.Brake = ReadFloat(CirrovaInput::Brake());
	InOutFrame.Handbrake = ReadFloat(CirrovaInput::Handbrake());
	InOutFrame.Clutch = ReadFloat(CirrovaInput::Clutch());
	InOutFrame.Boost = ReadFloat(CirrovaInput::Boost());
	InOutFrame.Pitch = ReadFloat(CirrovaInput::Pitch());
	InOutFrame.Roll = ReadFloat(CirrovaInput::Roll());
	InOutFrame.Yaw = ReadFloat(CirrovaInput::Yaw());
	InOutFrame.Gear = ReadInt(CirrovaInput::Gear());
	InOutFrame.bReverseRequest = ReadBool(CirrovaInput::Reverse());
	InOutFrame.bChangeUpPressed = ReadBool(CirrovaInput::ChangeUp());
	InOutFrame.bChangeDownPressed = ReadBool(CirrovaInput::ChangeDown());
	InOutFrame.bNeutralReset = ReadBool(CirrovaInput::TransmissionNeutral());
	InOutFrame.bEngineEnabled = ReadBool(CirrovaInput::EngineEnabled());
	const bool bHasLeftTrack = Channels.Contains(CirrovaInput::LeftTrackRatio());
	const bool bHasRightTrack = Channels.Contains(CirrovaInput::RightTrackRatio());
	if (bHasLeftTrack || bHasRightTrack)
	{
		InOutFrame.bHasTrackRatios = true;
		if (bHasLeftTrack)
		{
			InOutFrame.LeftTrackRatio = FMath::Clamp(ReadFloat(CirrovaInput::LeftTrackRatio()), -1.0f, 1.0f);
		}
		if (bHasRightTrack)
		{
			InOutFrame.RightTrackRatio = FMath::Clamp(ReadFloat(CirrovaInput::RightTrackRatio()), -1.0f, 1.0f);
		}
	}

	// 脉冲类通道：消费后清零，避免同一帧多物理子步或后续帧重复换挡。
	const FName PulseNames[] = {
		CirrovaInput::ChangeUp(),
		CirrovaInput::ChangeDown(),
		CirrovaInput::TransmissionNeutral()
	};
	for (const FName Pulse : PulseNames)
	{
		if (FChannelState* State = Channels.Find(Pulse))
		{
			State->Target.BoolValue = false;
			State->Smoothed.BoolValue = false;
		}
	}

	for (const TPair<FName, FChannelState>& Pair : Channels)
	{
		if (Pair.Key == CirrovaInput::Throttle()
			|| Pair.Key == CirrovaInput::Steering()
			|| Pair.Key == CirrovaInput::Brake()
			|| Pair.Key == CirrovaInput::Handbrake()
			|| Pair.Key == CirrovaInput::Clutch()
			|| Pair.Key == CirrovaInput::Boost()
			|| Pair.Key == CirrovaInput::Pitch()
			|| Pair.Key == CirrovaInput::Roll()
			|| Pair.Key == CirrovaInput::Yaw()
			|| Pair.Key == CirrovaInput::Gear()
			|| Pair.Key == CirrovaInput::Reverse()
			|| Pair.Key == CirrovaInput::ChangeUp()
			|| Pair.Key == CirrovaInput::ChangeDown()
			|| Pair.Key == CirrovaInput::TransmissionNeutral()
			|| Pair.Key == CirrovaInput::EngineEnabled())
		{
			continue;
		}
		InOutFrame.Channels.Add(Pair.Key, Pair.Value.Smoothed);
	}
}

void UCirrovaPlaybackInputProducer::SetFrames(
	const TArray<FCirrovaControlFrame>& InFrames,
	const bool bInLoop,
	const bool bInHoldLast
)
{
	Frames = InFrames;
	bLoop = bInLoop;
	bHoldLast = bInHoldLast;
	NextIndex = 0;
	ProducedCount = 0;
}

void UCirrovaPlaybackInputProducer::ResetState()
{
	NextIndex = 0;
	ProducedCount = 0;
}

void UCirrovaPlaybackInputProducer::ProduceInput(
	float,
	FCirrovaControlFrame& InOutFrame
)
{
	if (Frames.IsEmpty()) { return; }
	if (NextIndex >= Frames.Num())
	{
		if (bLoop) { NextIndex = 0; }
		else if (bHoldLast)
		{
			InOutFrame = Frames.Last();
			InOutFrame.bFinalFrame = true;
			++ProducedCount;
			return;
		}
		else
		{
			return;
		}
	}
	const FCirrovaControlFrame& Source = Frames[FMath::Max(NextIndex, 0)];
	InOutFrame = Source;
	InOutFrame.bFinalFrame = true;
	++NextIndex;
	++ProducedCount;
}

void UCirrovaRandomInputProducer::SetSeed(const int32 InSeed)
{
	Seed = InSeed;
	FrameCounter = 0;
}

void UCirrovaRandomInputProducer::SetAmplitude(
	const float InMaxThrottle,
	const float InSteeringRange,
	const float InBrakeProbability
)
{
	MaxThrottle = FMath::IsFinite(InMaxThrottle) ? FMath::Clamp(InMaxThrottle, 0.0f, 1.0f) : 1.0f;
	SteeringRange = FMath::IsFinite(InSteeringRange) ? FMath::Clamp(InSteeringRange, 0.0f, 1.0f) : 1.0f;
	BrakeProbability = FMath::IsFinite(InBrakeProbability)
		? FMath::Clamp(InBrakeProbability, 0.0f, 1.0f)
		: 0.1f;
}

void UCirrovaRandomInputProducer::ResetState()
{
	FrameCounter = 0;
}

void UCirrovaRandomInputProducer::ProduceInput(
	float,
	FCirrovaControlFrame& InOutFrame
)
{
	// 由种子与帧号构造独立随机流，不读取全局随机状态。
	const uint32 Key = static_cast<uint32>(Seed) * 2654435761u
		+ static_cast<uint32>(FrameCounter) * 40503u
		+ 0x9e3779b9u;
	FRandomStream Stream(static_cast<int32>(Key));
	++FrameCounter;

	InOutFrame.ResetValues();
	InOutFrame.bFinalFrame = false;
	InOutFrame.Throttle = FMath::Clamp(Stream.FRandRange(0.0f, MaxThrottle), 0.0f, 1.0f);
	InOutFrame.Steering = FMath::Clamp(Stream.FRandRange(-SteeringRange, SteeringRange), -1.0f, 1.0f);
	InOutFrame.Brake = Stream.FRand() < BrakeProbability ? FMath::Clamp(Stream.FRand(), 0.0f, 1.0f) : 0.0f;
	InOutFrame.Gear = 1;
}
