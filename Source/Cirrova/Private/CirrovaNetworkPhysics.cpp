#include "CirrovaNetworkPhysics.h"

#include "CirrovaLog.h"
#include "CirrovaVehicleComponent.h"
#include "Containers/StringConv.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"
#include "Templates/Function.h"
#include "UObject/Class.h"

#include <atomic>
#include <limits>

namespace CirrovaNetworkPrivate
{
	std::atomic<int32> GSerializeRejectedCount{0};

	FCriticalSection& GetBridgeRegistryLock()
	{
		static FCriticalSection* Lock = new FCriticalSection();
		return *Lock;
	}

	TMap<const UActorComponent*, TSharedPtr<FCirrovaNetworkBridge>>& GetBridgeRegistry()
	{
		static TMap<const UActorComponent*, TSharedPtr<FCirrovaNetworkBridge>>* Registry =
			new TMap<const UActorComponent*, TSharedPtr<FCirrovaNetworkBridge>>();
		return *Registry;
	}

	uint32 ComputeFnv1a32(const uint8* Data, const int32 Num)
	{
		uint32 Hash = 2166136261u;
		for (int32 Index = 0; Index < Num; ++Index)
		{
			Hash ^= static_cast<uint32>(Data[Index]);
			Hash *= 16777619u;
		}
		return Hash;
	}

	uint32 Fnv1aString(const FString& Text)
	{
		const FTCHARToUTF8 Utf8(*Text);
		const uint8* Bytes = reinterpret_cast<const uint8*>(Utf8.Get());
		return ComputeFnv1a32(Bytes, static_cast<int32>(Utf8.Length()));
	}

	struct FChannelNameRegistry
	{
		FCriticalSection Lock;
		TMap<uint32, FName> HashToName;
		TSet<uint32> WarnedCollisionHashes;
	};

	FChannelNameRegistry& GetChannelNameRegistry()
	{
		static FChannelNameRegistry* Registry = new FChannelNameRegistry();
		return *Registry;
	}

	void RegisterChannelName(const uint32 Hash, const FName& Name)
	{
		FChannelNameRegistry& Registry = GetChannelNameRegistry();
		FScopeLock Lock(&Registry.Lock);
		if (const FName* Existing = Registry.HashToName.Find(Hash))
		{
			if (*Existing != Name && !Registry.WarnedCollisionHashes.Contains(Hash))
			{
				Registry.WarnedCollisionHashes.Add(Hash);
				UE_LOG(LogCirrova, Warning, TEXT("Cirrova 网络通道哈希碰撞：%s 与 %s（0x%08X），保留前者"),
					*Existing->ToString(), *Name.ToString(), Hash);
			}
			return;
		}
		Registry.HashToName.Add(Hash, Name);
	}

	// FNetworkPhysicsData 没有运行时类型查询；使用单一继承下首个指针槽（vptr）比较派生类型，
	// 不依赖 RTTI。
	const FCirrovaNetworkInputs& GetInputsTypeProbe()
	{
		static const FCirrovaNetworkInputs Probe;
		return Probe;
	}

	const FCirrovaNetworkState& GetStateTypeProbe()
	{
		static const FCirrovaNetworkState Probe;
		return Probe;
	}

	bool MatchesTypeProbe(const FNetworkPhysicsData* Data, const FNetworkPhysicsData& Probe)
	{
		if (Data == nullptr)
		{
			return false;
		}
		const void* DataVTable = nullptr;
		const void* ProbeVTable = nullptr;
		FMemory::Memcpy(&DataVTable, Data, sizeof(void*));
		FMemory::Memcpy(&ProbeVTable, &Probe, sizeof(void*));
		return DataVTable == ProbeVTable;
	}

	bool IsInputsData(const FNetworkPhysicsData* Data)
	{
		return MatchesTypeProbe(Data, GetInputsTypeProbe());
	}

	bool IsStateData(const FNetworkPhysicsData* Data)
	{
		return MatchesTypeProbe(Data, GetStateTypeProbe());
	}

	void RejectSerialization(const FNetworkPhysicsData& Data, FArchive& Ar, bool& bOutSuccess)
	{
		bOutSuccess = false;
		Ar.SetError();
		GSerializeRejectedCount.fetch_add(1, std::memory_order_relaxed);
		const UActorComponent* Component = Data.ImplementationComponent.Get();
		if (Component != nullptr)
		{
			if (const TSharedPtr<FCirrovaNetworkBridge> Bridge = FindCirrovaNetworkBridge(Component))
			{
				Bridge->SerializationRejectedCount.fetch_add(1, std::memory_order_relaxed);
			}
		}
	}

	// 有界字节编解码（固定宽度原语；预算不含引擎帧头）。

	struct FNetworkCodec
	{
		explicit FNetworkCodec(FArchive& InAr) : Ar(InAr) {}

		FArchive& Ar;
		int32 BytesUsed = 0;
		bool bFailed = false;

		bool Fail()
		{
			bFailed = true;
			return false;
		}

		bool Reserve(const int32 Size)
		{
			const int32 Budget = static_cast<int32>(FCirrovaNetworkLimits::MaxSerializedBytes);
			if (bFailed || Size < 0 || Size > Budget - BytesUsed)
			{
				bFailed = true;
				return false;
			}
			BytesUsed += Size;
			return true;
		}

		template <typename T>
		bool Write(const T Value)
		{
			if (!Reserve(static_cast<int32>(sizeof(T))))
			{
				return false;
			}
			T Temp = Value;
			Ar << Temp;
			if (Ar.IsError())
			{
				bFailed = true;
				return false;
			}
			return true;
		}

		template <typename T>
		bool Read(T& OutValue)
		{
			if (!Reserve(static_cast<int32>(sizeof(T))))
			{
				return false;
			}
			T Temp{};
			Ar << Temp;
			if (Ar.IsError())
			{
				bFailed = true;
				return false;
			}
			OutValue = Temp;
			return true;
		}

		bool WriteFloat(const float Value)
		{
			if (!FMath::IsFinite(Value))
			{
				return Fail();
			}
			return Write<float>(Value);
		}

		bool ReadFloat(float& OutValue)
		{
			float Value = 0.0f;
			if (!Read<float>(Value))
			{
				return false;
			}
			if (!FMath::IsFinite(Value))
			{
				return Fail();
			}
			OutValue = Value;
			return true;
		}
	};

	constexpr uint8 WireFlag_Delta = 0x01;
	constexpr uint8 WireFlag_Known = WireFlag_Delta;

	constexpr uint32 InputField_Throttle = 1u << 0;
	constexpr uint32 InputField_Steering = 1u << 1;
	constexpr uint32 InputField_Brake = 1u << 2;
	constexpr uint32 InputField_Handbrake = 1u << 3;
	constexpr uint32 InputField_Clutch = 1u << 4;
	constexpr uint32 InputField_Boost = 1u << 5;
	constexpr uint32 InputField_Pitch = 1u << 6;
	constexpr uint32 InputField_Roll = 1u << 7;
	constexpr uint32 InputField_Yaw = 1u << 8;
	constexpr uint32 InputField_Gear = 1u << 9;
	constexpr uint32 InputField_Flags = 1u << 10;
	constexpr uint32 InputField_QuantizationSteps = 1u << 11;
	constexpr uint32 InputField_InputTimestamp = 1u << 12;
	constexpr uint32 InputField_Known = (1u << 13) - 1u;

	// 通道编码。

	bool IsValidChannelValueForWire(const FCirrovaNetworkChannelValue& Value)
	{
		switch (Value.Type)
		{
		case CirrovaNetworkChannelType::Bool:
			return Value.IntValue == 0 || Value.IntValue == 1;
		case CirrovaNetworkChannelType::Int:
			return true;
		case CirrovaNetworkChannelType::Float:
			return FMath::IsFinite(Value.FloatValue);
		case CirrovaNetworkChannelType::Vector2:
			return FMath::IsFinite(Value.VecX) && FMath::IsFinite(Value.VecY);
		default:
			return false;
		}
	}

	bool IsSortedUniqueChannels(const TArray<FCirrovaNetworkChannelValue>& Array)
	{
		if (Array.Num() > static_cast<int32>(FCirrovaNetworkLimits::MaxChannels))
		{
			return false;
		}
		for (int32 Index = 0; Index < Array.Num(); ++Index)
		{
			if (!IsValidChannelValueForWire(Array[Index]))
			{
				return false;
			}
			if (Index > 0 && Array[Index].ChannelId <= Array[Index - 1].ChannelId)
			{
				return false;
			}
		}
		return true;
	}

	bool ChannelValuesEqualExact(const FCirrovaNetworkChannelValue& A, const FCirrovaNetworkChannelValue& B)
	{
		if (A.ChannelId != B.ChannelId || A.Type != B.Type)
		{
			return false;
		}
		switch (A.Type)
		{
		case CirrovaNetworkChannelType::Bool:
			return (A.IntValue != 0) == (B.IntValue != 0);
		case CirrovaNetworkChannelType::Int:
			return A.IntValue == B.IntValue;
		case CirrovaNetworkChannelType::Float:
			return A.FloatValue == B.FloatValue;
		case CirrovaNetworkChannelType::Vector2:
			return A.VecX == B.VecX && A.VecY == B.VecY;
		default:
			return false;
		}
	}

	bool WriteChannelValue(FNetworkCodec& Codec, const FCirrovaNetworkChannelValue& Value)
	{
		if (!IsValidChannelValueForWire(Value))
		{
			return Codec.Fail();
		}
		if (!Codec.Write<uint32>(Value.ChannelId) || !Codec.Write<uint8>(Value.Type))
		{
			return false;
		}
		switch (Value.Type)
		{
		case CirrovaNetworkChannelType::Bool:
			return Codec.Write<uint8>(static_cast<uint8>(Value.IntValue));
		case CirrovaNetworkChannelType::Int:
			return Codec.Write<int32>(Value.IntValue);
		case CirrovaNetworkChannelType::Float:
			return Codec.WriteFloat(Value.FloatValue);
		case CirrovaNetworkChannelType::Vector2:
			return Codec.WriteFloat(Value.VecX) && Codec.WriteFloat(Value.VecY);
		default:
			return Codec.Fail();
		}
	}

	bool ReadChannelValue(FNetworkCodec& Codec, FCirrovaNetworkChannelValue& OutValue)
	{
		FCirrovaNetworkChannelValue Value;
		if (!Codec.Read<uint32>(Value.ChannelId) || !Codec.Read<uint8>(Value.Type))
		{
			return false;
		}
		switch (Value.Type)
		{
		case CirrovaNetworkChannelType::Bool:
		{
			uint8 BoolByte = 0;
			if (!Codec.Read<uint8>(BoolByte))
			{
				return false;
			}
			if (BoolByte > 1)
			{
				return Codec.Fail();
			}
			Value.IntValue = static_cast<int32>(BoolByte);
			break;
		}
		case CirrovaNetworkChannelType::Int:
			if (!Codec.Read<int32>(Value.IntValue))
			{
				return false;
			}
			break;
		case CirrovaNetworkChannelType::Float:
			if (!Codec.ReadFloat(Value.FloatValue))
			{
				return false;
			}
			break;
		case CirrovaNetworkChannelType::Vector2:
			if (!Codec.ReadFloat(Value.VecX) || !Codec.ReadFloat(Value.VecY))
			{
				return false;
			}
			break;
		default:
			return Codec.Fail();
		}
		OutValue = Value;
		return true;
	}

	bool WriteChannelArray(FNetworkCodec& Codec, const TArray<FCirrovaNetworkChannelValue>& Array)
	{
		if (!IsSortedUniqueChannels(Array))
		{
			return Codec.Fail();
		}
		if (!Codec.Write<uint16>(static_cast<uint16>(Array.Num())))
		{
			return false;
		}
		for (const FCirrovaNetworkChannelValue& Value : Array)
		{
			if (!WriteChannelValue(Codec, Value))
			{
				return false;
			}
		}
		return true;
	}

	bool ReadChannelArray(FNetworkCodec& Codec, TArray<FCirrovaNetworkChannelValue>& OutArray)
	{
		uint16 Count = 0;
		if (!Codec.Read<uint16>(Count))
		{
			return false;
		}
		if (Count > FCirrovaNetworkLimits::MaxChannels)
		{
			return Codec.Fail();
		}
		TArray<FCirrovaNetworkChannelValue> Result;
		Result.Reserve(static_cast<int32>(Count));
		uint32 PreviousId = 0;
		for (uint16 Index = 0; Index < Count; ++Index)
		{
			FCirrovaNetworkChannelValue Value;
			if (!ReadChannelValue(Codec, Value))
			{
				return false;
			}
			if (Index > 0 && Value.ChannelId <= PreviousId)
			{
				return Codec.Fail();
			}
			PreviousId = Value.ChannelId;
			Result.Add(Value);
		}
		OutArray = MoveTemp(Result);
		return true;
	}

	int32 LowerBoundChannel(const TArray<FCirrovaNetworkChannelValue>& Sorted, const uint32 ChannelId)
	{
		int32 Low = 0;
		int32 High = Sorted.Num();
		while (Low < High)
		{
			const int32 Mid = Low + (High - Low) / 2;
			if (Sorted[Mid].ChannelId < ChannelId)
			{
				Low = Mid + 1;
			}
			else
			{
				High = Mid;
			}
		}
		return Low;
	}

	int32 FindChannelIndex(const TArray<FCirrovaNetworkChannelValue>& Sorted, const uint32 ChannelId)
	{
		const int32 Index = LowerBoundChannel(Sorted, ChannelId);
		return (Index < Sorted.Num() && Sorted[Index].ChannelId == ChannelId) ? Index : INDEX_NONE;
	}

	bool SortedChannelIdsContain(const TArray<uint32>& Sorted, const uint32 ChannelId)
	{
		int32 Low = 0;
		int32 High = Sorted.Num();
		while (Low < High)
		{
			const int32 Mid = Low + (High - Low) / 2;
			if (Sorted[Mid] < ChannelId)
			{
				Low = Mid + 1;
			}
			else
			{
				High = Mid;
			}
		}
		return Low < Sorted.Num() && Sorted[Low] == ChannelId;
	}

	bool WriteChannelDelta(FNetworkCodec& Codec, const TArray<FCirrovaNetworkChannelValue>& Source, const TArray<FCirrovaNetworkChannelValue>& Target)
	{
		if (!IsSortedUniqueChannels(Source) || !IsSortedUniqueChannels(Target))
		{
			return Codec.Fail();
		}
		TArray<uint32> Removed;
		TArray<FCirrovaNetworkChannelValue> Changed;
		int32 SourceIndex = 0;
		int32 TargetIndex = 0;
		while (SourceIndex < Source.Num() || TargetIndex < Target.Num())
		{
			if (TargetIndex >= Target.Num() || (SourceIndex < Source.Num() && Source[SourceIndex].ChannelId < Target[TargetIndex].ChannelId))
			{
				Removed.Add(Source[SourceIndex].ChannelId);
				++SourceIndex;
			}
			else if (SourceIndex >= Source.Num() || Target[TargetIndex].ChannelId < Source[SourceIndex].ChannelId)
			{
				Changed.Add(Target[TargetIndex]);
				++TargetIndex;
			}
			else
			{
				if (!ChannelValuesEqualExact(Source[SourceIndex], Target[TargetIndex]))
				{
					Changed.Add(Target[TargetIndex]);
				}
				++SourceIndex;
				++TargetIndex;
			}
		}
		if (!Codec.Write<uint16>(static_cast<uint16>(Removed.Num())))
		{
			return false;
		}
		for (const uint32 ChannelId : Removed)
		{
			if (!Codec.Write<uint32>(ChannelId))
			{
				return false;
			}
		}
		if (!Codec.Write<uint16>(static_cast<uint16>(Changed.Num())))
		{
			return false;
		}
		for (const FCirrovaNetworkChannelValue& Value : Changed)
		{
			if (!WriteChannelValue(Codec, Value))
			{
				return false;
			}
		}
		return true;
	}

	bool ReadChannelDelta(FNetworkCodec& Codec, const TArray<FCirrovaNetworkChannelValue>& Source, TArray<FCirrovaNetworkChannelValue>& OutArray)
	{
		if (!IsSortedUniqueChannels(Source))
		{
			return Codec.Fail();
		}
		uint16 RemovedCount = 0;
		if (!Codec.Read<uint16>(RemovedCount))
		{
			return false;
		}
		if (RemovedCount > FCirrovaNetworkLimits::MaxChannels)
		{
			return Codec.Fail();
		}
		TArray<uint32> Removed;
		Removed.Reserve(static_cast<int32>(RemovedCount));
		uint32 PreviousId = 0;
		for (uint16 Index = 0; Index < RemovedCount; ++Index)
		{
			uint32 ChannelId = 0;
			if (!Codec.Read<uint32>(ChannelId))
			{
				return false;
			}
			if (Index > 0 && ChannelId <= PreviousId)
			{
				return Codec.Fail();
			}
			PreviousId = ChannelId;
			if (FindChannelIndex(Source, ChannelId) == INDEX_NONE)
			{
				return Codec.Fail();
			}
			Removed.Add(ChannelId);
		}
		uint16 ChangedCount = 0;
		if (!Codec.Read<uint16>(ChangedCount))
		{
			return false;
		}
		if (ChangedCount > FCirrovaNetworkLimits::MaxChannels)
		{
			return Codec.Fail();
		}
		TArray<FCirrovaNetworkChannelValue> Changed;
		Changed.Reserve(static_cast<int32>(ChangedCount));
		PreviousId = 0;
		for (uint16 Index = 0; Index < ChangedCount; ++Index)
		{
			FCirrovaNetworkChannelValue Value;
			if (!ReadChannelValue(Codec, Value))
			{
				return false;
			}
			if (Index > 0 && Value.ChannelId <= PreviousId)
			{
				return Codec.Fail();
			}
			PreviousId = Value.ChannelId;
			if (SortedChannelIdsContain(Removed, Value.ChannelId))
			{
				return Codec.Fail();
			}
			Changed.Add(Value);
		}
		TArray<FCirrovaNetworkChannelValue> Result;
		Result.Reserve(FMath::Min(Source.Num() + Changed.Num(), static_cast<int32>(FCirrovaNetworkLimits::MaxChannels)));
		for (const FCirrovaNetworkChannelValue& Value : Source)
		{
			if (!SortedChannelIdsContain(Removed, Value.ChannelId))
			{
				Result.Add(Value);
			}
		}
		for (const FCirrovaNetworkChannelValue& Value : Changed)
		{
			const int32 ExistingIndex = LowerBoundChannel(Result, Value.ChannelId);
			if (ExistingIndex < Result.Num() && Result[ExistingIndex].ChannelId == Value.ChannelId)
			{
				Result[ExistingIndex] = Value;
			}
			else
			{
				if (Result.Num() >= static_cast<int32>(FCirrovaNetworkLimits::MaxChannels))
				{
					return Codec.Fail();
				}
				Result.Insert(Value, ExistingIndex);
			}
		}
		OutArray = MoveTemp(Result);
		return true;
	}

	// 输入数值/校验辅助。

	bool IsFiniteControlFloats(const FCirrovaNetworkControlSnapshot& Control)
	{
		return FMath::IsFinite(Control.Throttle)
			&& FMath::IsFinite(Control.Steering)
			&& FMath::IsFinite(Control.Brake)
			&& FMath::IsFinite(Control.Handbrake)
			&& FMath::IsFinite(Control.Clutch)
			&& FMath::IsFinite(Control.Boost)
			&& FMath::IsFinite(Control.Pitch)
			&& FMath::IsFinite(Control.Roll)
			&& FMath::IsFinite(Control.Yaw);
	}

	bool IsValidInputSemantics(const FCirrovaNetworkControlSnapshot& Control)
	{
		if (!IsFiniteControlFloats(Control))
		{
			return false;
		}
		if (Control.Gear < -FCirrovaNetworkLimits::MaxGear || Control.Gear > FCirrovaNetworkLimits::MaxGear)
		{
			return false;
		}
		if (Control.QuantizationSteps > FCirrovaNetworkLimits::MaxQuantizationSteps)
		{
			return false;
		}
		return true;
	}

	float InterpolateFinite(const float A, const float B, const float Alpha)
	{
		const float SafeA = FMath::IsFinite(A) ? A : 0.0f;
		const float SafeB = FMath::IsFinite(B) ? B : 0.0f;
		const float Result = SafeA + (SafeB - SafeA) * Alpha;
		return FMath::IsFinite(Result) ? Result : 0.0f;
	}

	float AverageFinite(const float A, const float B)
	{
		const float SafeA = FMath::IsFinite(A) ? A : 0.0f;
		const float SafeB = FMath::IsFinite(B) ? B : 0.0f;
		const float Result = SafeA * 0.5f + SafeB * 0.5f;
		return FMath::IsFinite(Result) ? Result : 0.0f;
	}

	float ScaleFinite(const float Value, const float Scale)
	{
		if (!FMath::IsFinite(Value))
		{
			return 0.0f;
		}
		const float Result = Value * Scale;
		return FMath::IsFinite(Result) ? Result : 0.0f;
	}

	float ComputeInterpolationAlpha(const FNetworkPhysicsData& This, const FNetworkPhysicsData& MinData, const FNetworkPhysicsData& MaxData)
	{
		const int64 FrameSpan = static_cast<int64>(MaxData.LocalFrame) - static_cast<int64>(MinData.LocalFrame);
		if (FrameSpan == 0)
		{
			return 0.5f;
		}
		const int64 FrameOffset = static_cast<int64>(This.LocalFrame) - static_cast<int64>(MinData.LocalFrame);
		const double Alpha = static_cast<double>(FrameOffset) / static_cast<double>(FrameSpan);
		return FMath::IsFinite(Alpha) ? static_cast<float>(FMath::Clamp(Alpha, 0.0, 1.0)) : 0.5f;
	}

	void SanitizeChannelArray(TArray<FCirrovaNetworkChannelValue>& Array)
	{
		TArray<FCirrovaNetworkChannelValue> Clean;
		Clean.Reserve(FMath::Min(Array.Num(), static_cast<int32>(FCirrovaNetworkLimits::MaxChannels)));
		for (const FCirrovaNetworkChannelValue& Raw : Array)
		{
			FCirrovaNetworkChannelValue Value = Raw;
			switch (Value.Type)
			{
			case CirrovaNetworkChannelType::Bool:
				Value.IntValue = Value.IntValue != 0 ? 1 : 0;
				Value.FloatValue = 0.0f;
				Value.VecX = 0.0f;
				Value.VecY = 0.0f;
				break;
			case CirrovaNetworkChannelType::Int:
				Value.FloatValue = 0.0f;
				Value.VecX = 0.0f;
				Value.VecY = 0.0f;
				break;
			case CirrovaNetworkChannelType::Float:
				Value.FloatValue = FMath::IsFinite(Value.FloatValue) ? Value.FloatValue : 0.0f;
				Value.IntValue = 0;
				Value.VecX = 0.0f;
				Value.VecY = 0.0f;
				break;
			case CirrovaNetworkChannelType::Vector2:
				Value.VecX = FMath::IsFinite(Value.VecX) ? Value.VecX : 0.0f;
				Value.VecY = FMath::IsFinite(Value.VecY) ? Value.VecY : 0.0f;
				Value.IntValue = 0;
				Value.FloatValue = 0.0f;
				break;
			default:
				// 未知类型丢弃。
				continue;
			}
			Clean.Add(Value);
		}
		Clean.StableSort([](const FCirrovaNetworkChannelValue& A, const FCirrovaNetworkChannelValue& B)
		{
			return A.ChannelId < B.ChannelId;
		});
		Array.Reset();
		Array.Reserve(FMath::Min(Clean.Num(), static_cast<int32>(FCirrovaNetworkLimits::MaxChannels)));
		for (const FCirrovaNetworkChannelValue& Value : Clean)
		{
			if (Array.Num() > 0 && Array.Last().ChannelId == Value.ChannelId)
			{
				continue;
			}
			if (Array.Num() >= static_cast<int32>(FCirrovaNetworkLimits::MaxChannels))
			{
				break;
			}
			Array.Add(Value);
		}
	}

	void InterpolateChannelArrays(
		const TArray<FCirrovaNetworkChannelValue>& RawMin,
		const TArray<FCirrovaNetworkChannelValue>& RawMax,
		const float Alpha,
		const bool bUseMax,
		TArray<FCirrovaNetworkChannelValue>& OutArray)
	{
		TArray<FCirrovaNetworkChannelValue> MinChannels = RawMin;
		TArray<FCirrovaNetworkChannelValue> MaxChannels = RawMax;
		SanitizeChannelArray(MinChannels);
		SanitizeChannelArray(MaxChannels);
		OutArray.Reset();
		OutArray.Reserve(FMath::Min(static_cast<int32>(FCirrovaNetworkLimits::MaxChannels), FMath::Max(MinChannels.Num(), MaxChannels.Num())));
		int32 MinIndex = 0;
		int32 MaxIndex = 0;
		while ((MinIndex < MinChannels.Num() || MaxIndex < MaxChannels.Num())
			&& OutArray.Num() < static_cast<int32>(FCirrovaNetworkLimits::MaxChannels))
		{
			if (MaxIndex >= MaxChannels.Num()
				|| (MinIndex < MinChannels.Num() && MinChannels[MinIndex].ChannelId < MaxChannels[MaxIndex].ChannelId))
			{
				// 仅 Min 有：较近端为 Min 时保留。
				if (!bUseMax)
				{
					OutArray.Add(MinChannels[MinIndex]);
				}
				++MinIndex;
			}
			else if (MinIndex >= MinChannels.Num() || MaxChannels[MaxIndex].ChannelId < MinChannels[MinIndex].ChannelId)
			{
				// 仅 Max 有：较近端为 Max 时保留。
				if (bUseMax)
				{
					OutArray.Add(MaxChannels[MaxIndex]);
				}
				++MaxIndex;
			}
			else
			{
				const FCirrovaNetworkChannelValue& MinValue = MinChannels[MinIndex];
				const FCirrovaNetworkChannelValue& MaxValue = MaxChannels[MaxIndex];
				FCirrovaNetworkChannelValue Result;
				if (MinValue.Type != MaxValue.Type)
				{
					Result = bUseMax ? MaxValue : MinValue;
				}
				else
				{
					Result.ChannelId = MinValue.ChannelId;
					Result.Type = MinValue.Type;
					switch (MinValue.Type)
					{
					case CirrovaNetworkChannelType::Bool:
					case CirrovaNetworkChannelType::Int:
						Result = bUseMax ? MaxValue : MinValue;
						break;
					case CirrovaNetworkChannelType::Float:
						Result.FloatValue = InterpolateFinite(MinValue.FloatValue, MaxValue.FloatValue, Alpha);
						break;
					case CirrovaNetworkChannelType::Vector2:
						Result.VecX = InterpolateFinite(MinValue.VecX, MaxValue.VecX, Alpha);
						Result.VecY = InterpolateFinite(MinValue.VecY, MaxValue.VecY, Alpha);
						break;
					default:
						Result = bUseMax ? MaxValue : MinValue;
						break;
					}
				}
				OutArray.Add(Result);
				++MinIndex;
				++MaxIndex;
			}
		}
	}

	void MergeChannelArrays(
		const TArray<FCirrovaNetworkChannelValue>& RawNewer,
		const TArray<FCirrovaNetworkChannelValue>& RawOlder,
		TArray<FCirrovaNetworkChannelValue>& OutArray)
	{
		TArray<FCirrovaNetworkChannelValue> Newer = RawNewer;
		TArray<FCirrovaNetworkChannelValue> Older = RawOlder;
		SanitizeChannelArray(Newer);
		SanitizeChannelArray(Older);
		OutArray.Reset();
		OutArray.Reserve(FMath::Min(
			static_cast<int32>(FCirrovaNetworkLimits::MaxChannels),
			Newer.Num() + Older.Num()));
		int32 NewerIndex = 0;
		int32 OlderIndex = 0;
		while ((NewerIndex < Newer.Num() || OlderIndex < Older.Num())
			&& OutArray.Num() < static_cast<int32>(FCirrovaNetworkLimits::MaxChannels))
		{
			if (OlderIndex >= Older.Num()
				|| (NewerIndex < Newer.Num() && Newer[NewerIndex].ChannelId < Older[OlderIndex].ChannelId))
			{
				OutArray.Add(Newer[NewerIndex]);
				++NewerIndex;
			}
			else if (NewerIndex >= Newer.Num() || Older[OlderIndex].ChannelId < Newer[NewerIndex].ChannelId)
			{
				OutArray.Add(Older[OlderIndex]);
				++OlderIndex;
			}
			else
			{
				const FCirrovaNetworkChannelValue& NewerValue = Newer[NewerIndex];
				const FCirrovaNetworkChannelValue& OlderValue = Older[OlderIndex];
				FCirrovaNetworkChannelValue Result = NewerValue;
				if (NewerValue.Type == OlderValue.Type)
				{
					switch (NewerValue.Type)
					{
					case CirrovaNetworkChannelType::Bool:
						Result.IntValue = (NewerValue.IntValue != 0 || OlderValue.IntValue != 0) ? 1 : 0;
						break;
					case CirrovaNetworkChannelType::Int:
						// 离散值保留较新帧。
						break;
					case CirrovaNetworkChannelType::Float:
						Result.FloatValue = AverageFinite(NewerValue.FloatValue, OlderValue.FloatValue);
						break;
					case CirrovaNetworkChannelType::Vector2:
						Result.VecX = AverageFinite(NewerValue.VecX, OlderValue.VecX);
						Result.VecY = AverageFinite(NewerValue.VecY, OlderValue.VecY);
						break;
					default:
						break;
					}
				}
				OutArray.Add(Result);
				++NewerIndex;
				++OlderIndex;
			}
		}
	}

	bool CompareFloatWithinTolerance(const float A, const float B, const float Tolerance = FCirrovaNetworkLimits::CompareTolerance)
	{
		if (!FMath::IsFinite(A) || !FMath::IsFinite(B))
		{
			return false;
		}
		return FMath::Abs(A - B) <= Tolerance + 1e-6f;
	}

	bool CompareChannelArrays(const TArray<FCirrovaNetworkChannelValue>& A, const TArray<FCirrovaNetworkChannelValue>& B)
	{
		if (A.Num() != B.Num())
		{
			return false;
		}
		for (int32 Index = 0; Index < A.Num(); ++Index)
		{
			const FCirrovaNetworkChannelValue& ValueA = A[Index];
			const FCirrovaNetworkChannelValue& ValueB = B[Index];
			if (ValueA.ChannelId != ValueB.ChannelId || ValueA.Type != ValueB.Type)
			{
				return false;
			}
			switch (ValueA.Type)
			{
			case CirrovaNetworkChannelType::Bool:
				if ((ValueA.IntValue != 0) != (ValueB.IntValue != 0))
				{
					return false;
				}
				break;
			case CirrovaNetworkChannelType::Int:
				if (ValueA.IntValue != ValueB.IntValue)
				{
					return false;
				}
				break;
			case CirrovaNetworkChannelType::Float:
				if (!CompareFloatWithinTolerance(ValueA.FloatValue, ValueB.FloatValue))
				{
					return false;
				}
				break;
			case CirrovaNetworkChannelType::Vector2:
				if (!CompareFloatWithinTolerance(ValueA.VecX, ValueB.VecX)
					|| !CompareFloatWithinTolerance(ValueA.VecY, ValueB.VecY))
				{
					return false;
				}
				break;
			default:
				return false;
			}
		}
		return true;
	}

	// 状态记录编码/辅助。

	bool IsValidStateRecordWire(const FCirrovaNetworkStateRecord& Record)
	{
		if (Record.FieldCount > FCirrovaNetworkLimits::MaxValuesPerUnit)
		{
			return false;
		}
		for (int32 Index = 0; Index < static_cast<int32>(Record.FieldCount); ++Index)
		{
			if (!FMath::IsFinite(Record.Values[Index]))
			{
				return false;
			}
		}
		return true;
	}

	bool IsSortedUniqueStateRecords(const TArray<FCirrovaNetworkStateRecord>& Records)
	{
		if (Records.Num() > static_cast<int32>(FCirrovaNetworkLimits::MaxUnits))
		{
			return false;
		}
		for (int32 Index = 0; Index < Records.Num(); ++Index)
		{
			if (!IsValidStateRecordWire(Records[Index]))
			{
				return false;
			}
			if (Index > 0 && Records[Index].KeyHash <= Records[Index - 1].KeyHash)
			{
				return false;
			}
		}
		return true;
	}

	bool AreStateRecordVersionsCurrent(const TArray<FCirrovaNetworkStateRecord>& Records)
	{
		for (const FCirrovaNetworkStateRecord& Record : Records)
		{
			if (Record.Version != FCirrovaNetworkLimits::StateRecordVersion)
			{
				return false;
			}
		}
		return true;
	}

	void SanitizeStateRecords(TArray<FCirrovaNetworkStateRecord>& Records)
	{
		TArray<FCirrovaNetworkStateRecord> Clean;
		Clean.Reserve(FMath::Min(Records.Num(), static_cast<int32>(FCirrovaNetworkLimits::MaxUnits)));
		for (const FCirrovaNetworkStateRecord& Raw : Records)
		{
			FCirrovaNetworkStateRecord Record = Raw;
			const int32 FieldCount = FMath::Clamp(
				static_cast<int32>(Record.FieldCount),
				0,
				static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit));
			Record.FieldCount = static_cast<uint8>(FieldCount);
			for (int32 Index = 0; Index < 16; ++Index)
			{
				if (Index >= FieldCount || !FMath::IsFinite(Record.Values[Index]))
				{
					Record.Values[Index] = 0.0f;
				}
			}
			Clean.Add(Record);
		}
		Clean.StableSort([](const FCirrovaNetworkStateRecord& A, const FCirrovaNetworkStateRecord& B)
		{
			return A.KeyHash < B.KeyHash;
		});
		Records.Reset();
		Records.Reserve(FMath::Min(Clean.Num(), static_cast<int32>(FCirrovaNetworkLimits::MaxUnits)));
		for (const FCirrovaNetworkStateRecord& Record : Clean)
		{
			if (Records.Num() > 0 && Records.Last().KeyHash == Record.KeyHash)
			{
				continue;
			}
			if (Records.Num() >= static_cast<int32>(FCirrovaNetworkLimits::MaxUnits))
			{
				break;
			}
			Records.Add(Record);
		}
	}

	bool StateRecordsPayloadEqualExact(const FCirrovaNetworkStateRecord& A, const FCirrovaNetworkStateRecord& B)
	{
		if (A.TypeHash != B.TypeHash || A.Version != B.Version || A.FieldCount != B.FieldCount)
		{
			return false;
		}
		for (int32 Index = 0; Index < static_cast<int32>(A.FieldCount); ++Index)
		{
			if (A.Values[Index] != B.Values[Index])
			{
				return false;
			}
		}
		return true;
	}

	int32 LowerBoundStateRecord(const TArray<FCirrovaNetworkStateRecord>& Sorted, const uint32 KeyHash)
	{
		int32 Low = 0;
		int32 High = Sorted.Num();
		while (Low < High)
		{
			const int32 Mid = Low + (High - Low) / 2;
			if (Sorted[Mid].KeyHash < KeyHash)
			{
				Low = Mid + 1;
			}
			else
			{
				High = Mid;
			}
		}
		return Low;
	}

	bool WriteStateRecord(FNetworkCodec& Codec, const FCirrovaNetworkStateRecord& Record)
	{
		if (!IsValidStateRecordWire(Record))
		{
			return Codec.Fail();
		}
		if (!Codec.Write<uint32>(Record.KeyHash)
			|| !Codec.Write<uint32>(Record.TypeHash)
			|| !Codec.Write<uint16>(Record.Version)
			|| !Codec.Write<uint8>(Record.FieldCount))
		{
			return false;
		}
		for (int32 Index = 0; Index < static_cast<int32>(Record.FieldCount); ++Index)
		{
			if (!Codec.WriteFloat(Record.Values[Index]))
			{
				return false;
			}
		}
		return true;
	}

	bool ReadStateRecord(FNetworkCodec& Codec, FCirrovaNetworkStateRecord& OutRecord, const bool bRequireCurrentVersion)
	{
		FCirrovaNetworkStateRecord Record;
		if (!Codec.Read<uint32>(Record.KeyHash)
			|| !Codec.Read<uint32>(Record.TypeHash)
			|| !Codec.Read<uint16>(Record.Version)
			|| !Codec.Read<uint8>(Record.FieldCount))
		{
			return false;
		}
		if (Record.FieldCount > FCirrovaNetworkLimits::MaxValuesPerUnit)
		{
			return Codec.Fail();
		}
		if (bRequireCurrentVersion && Record.Version != FCirrovaNetworkLimits::StateRecordVersion)
		{
			return Codec.Fail();
		}
		for (int32 Index = 0; Index < static_cast<int32>(Record.FieldCount); ++Index)
		{
			if (!Codec.ReadFloat(Record.Values[Index]))
			{
				return false;
			}
		}
		for (int32 Index = static_cast<int32>(Record.FieldCount); Index < 16; ++Index)
		{
			Record.Values[Index] = 0.0f;
		}
		OutRecord = Record;
		return true;
	}

	bool WriteStateFullBody(FNetworkCodec& Codec, const FCirrovaNetworkState& Data)
	{
		if (!Codec.Write<uint16>(static_cast<uint16>(Data.Records.Num())))
		{
			return false;
		}
		for (const FCirrovaNetworkStateRecord& Record : Data.Records)
		{
			if (!WriteStateRecord(Codec, Record))
			{
				return false;
			}
		}
		return true;
	}

	bool ReadStateFullBody(FNetworkCodec& Codec, FCirrovaNetworkState& OutData)
	{
		uint16 Count = 0;
		if (!Codec.Read<uint16>(Count))
		{
			return false;
		}
		if (Count > FCirrovaNetworkLimits::MaxUnits)
		{
			return Codec.Fail();
		}
		TArray<FCirrovaNetworkStateRecord> Result;
		Result.Reserve(static_cast<int32>(Count));
		uint32 PreviousKey = 0;
		for (uint16 Index = 0; Index < Count; ++Index)
		{
			FCirrovaNetworkStateRecord Record;
			if (!ReadStateRecord(Codec, Record, true))
			{
				return false;
			}
			if (Index > 0 && Record.KeyHash <= PreviousKey)
			{
				return Codec.Fail();
			}
			PreviousKey = Record.KeyHash;
			Result.Add(Record);
		}
		OutData.Records = MoveTemp(Result);
		return true;
	}

	bool WriteStateDeltaBody(FNetworkCodec& Codec, const FCirrovaNetworkState& Target, const FCirrovaNetworkState& Source)
	{
		TArray<uint32> Removed;
		TArray<const FCirrovaNetworkStateRecord*> Changed;
		int32 SourceIndex = 0;
		int32 TargetIndex = 0;
		while (SourceIndex < Source.Records.Num() || TargetIndex < Target.Records.Num())
		{
			if (TargetIndex >= Target.Records.Num()
				|| (SourceIndex < Source.Records.Num() && Source.Records[SourceIndex].KeyHash < Target.Records[TargetIndex].KeyHash))
			{
				Removed.Add(Source.Records[SourceIndex].KeyHash);
				++SourceIndex;
			}
			else if (SourceIndex >= Source.Records.Num()
				|| Target.Records[TargetIndex].KeyHash < Source.Records[SourceIndex].KeyHash)
			{
				Changed.Add(&Target.Records[TargetIndex]);
				++TargetIndex;
			}
			else
			{
				if (!StateRecordsPayloadEqualExact(Source.Records[SourceIndex], Target.Records[TargetIndex]))
				{
					Changed.Add(&Target.Records[TargetIndex]);
				}
				++SourceIndex;
				++TargetIndex;
			}
		}
		if (!Codec.Write<uint16>(static_cast<uint16>(Removed.Num())))
		{
			return false;
		}
		for (const uint32 KeyHash : Removed)
		{
			if (!Codec.Write<uint32>(KeyHash))
			{
				return false;
			}
		}
		if (!Codec.Write<uint16>(static_cast<uint16>(Changed.Num())))
		{
			return false;
		}
		for (const FCirrovaNetworkStateRecord* Record : Changed)
		{
			if (!WriteStateRecord(Codec, *Record))
			{
				return false;
			}
		}
		return true;
	}

	bool ReadStateDeltaBody(FNetworkCodec& Codec, const FCirrovaNetworkState& Source, TArray<FCirrovaNetworkStateRecord>& OutRecords)
	{
		uint16 RemovedCount = 0;
		if (!Codec.Read<uint16>(RemovedCount))
		{
			return false;
		}
		if (RemovedCount > FCirrovaNetworkLimits::MaxUnits)
		{
			return Codec.Fail();
		}
		TArray<uint32> Removed;
		Removed.Reserve(static_cast<int32>(RemovedCount));
		uint32 PreviousKey = 0;
		for (uint16 Index = 0; Index < RemovedCount; ++Index)
		{
			uint32 KeyHash = 0;
			if (!Codec.Read<uint32>(KeyHash))
			{
				return false;
			}
			if (Index > 0 && KeyHash <= PreviousKey)
			{
				return Codec.Fail();
			}
			PreviousKey = KeyHash;
			bool bFound = false;
			for (const FCirrovaNetworkStateRecord& Record : Source.Records)
			{
				if (Record.KeyHash == KeyHash)
				{
					bFound = true;
					break;
				}
			}
			if (!bFound)
			{
				return Codec.Fail();
			}
			Removed.Add(KeyHash);
		}
		uint16 ChangedCount = 0;
		if (!Codec.Read<uint16>(ChangedCount))
		{
			return false;
		}
		if (ChangedCount > FCirrovaNetworkLimits::MaxUnits)
		{
			return Codec.Fail();
		}
		TArray<FCirrovaNetworkStateRecord> Changed;
		Changed.Reserve(static_cast<int32>(ChangedCount));
		PreviousKey = 0;
		for (uint16 Index = 0; Index < ChangedCount; ++Index)
		{
			FCirrovaNetworkStateRecord Record;
			if (!ReadStateRecord(Codec, Record, true))
			{
				return false;
			}
			if (Index > 0 && Record.KeyHash <= PreviousKey)
			{
				return Codec.Fail();
			}
			PreviousKey = Record.KeyHash;
			if (Removed.Contains(Record.KeyHash))
			{
				return Codec.Fail();
			}
			Changed.Add(Record);
		}
		TArray<FCirrovaNetworkStateRecord> Result;
		Result.Reserve(FMath::Min(Source.Records.Num() + Changed.Num(), static_cast<int32>(FCirrovaNetworkLimits::MaxUnits)));
		for (const FCirrovaNetworkStateRecord& Record : Source.Records)
		{
			if (!Removed.Contains(Record.KeyHash))
			{
				Result.Add(Record);
			}
		}
		for (const FCirrovaNetworkStateRecord& Record : Changed)
		{
			const int32 ExistingIndex = LowerBoundStateRecord(Result, Record.KeyHash);
			if (ExistingIndex < Result.Num() && Result[ExistingIndex].KeyHash == Record.KeyHash)
			{
				Result[ExistingIndex] = Record;
			}
			else
			{
				if (Result.Num() >= static_cast<int32>(FCirrovaNetworkLimits::MaxUnits))
				{
					return Codec.Fail();
				}
				Result.Insert(Record, ExistingIndex);
			}
		}
		if (!IsSortedUniqueStateRecords(Result) || !AreStateRecordVersionsCurrent(Result))
		{
			return Codec.Fail();
		}
		OutRecords = MoveTemp(Result);
		return true;
	}

	bool WriteInputFullBody(FNetworkCodec& Codec, const FCirrovaNetworkInputs& Data)
	{
		const FCirrovaNetworkControlSnapshot& Control = Data.Control;
		if (!Codec.WriteFloat(Control.Throttle)
			|| !Codec.WriteFloat(Control.Steering)
			|| !Codec.WriteFloat(Control.Brake)
			|| !Codec.WriteFloat(Control.Handbrake)
			|| !Codec.WriteFloat(Control.Clutch)
			|| !Codec.WriteFloat(Control.Boost)
			|| !Codec.WriteFloat(Control.Pitch)
			|| !Codec.WriteFloat(Control.Roll)
			|| !Codec.WriteFloat(Control.Yaw))
		{
			return false;
		}
		if (!Codec.Write<int32>(Control.Gear)
			|| !Codec.Write<uint32>(Control.Flags)
			|| !Codec.Write<uint32>(Control.QuantizationSteps)
			|| !Codec.Write<int32>(Control.InputTimestamp))
		{
			return false;
		}
		return WriteChannelArray(Codec, Control.Channels) && WriteChannelArray(Codec, Control.States);
	}

	bool ReadInputFullBody(FNetworkCodec& Codec, FCirrovaNetworkInputs& OutData)
	{
		FCirrovaNetworkControlSnapshot Control;
		if (!Codec.ReadFloat(Control.Throttle)
			|| !Codec.ReadFloat(Control.Steering)
			|| !Codec.ReadFloat(Control.Brake)
			|| !Codec.ReadFloat(Control.Handbrake)
			|| !Codec.ReadFloat(Control.Clutch)
			|| !Codec.ReadFloat(Control.Boost)
			|| !Codec.ReadFloat(Control.Pitch)
			|| !Codec.ReadFloat(Control.Roll)
			|| !Codec.ReadFloat(Control.Yaw))
		{
			return false;
		}
		if (!Codec.Read<int32>(Control.Gear)
			|| !Codec.Read<uint32>(Control.Flags)
			|| !Codec.Read<uint32>(Control.QuantizationSteps)
			|| !Codec.Read<int32>(Control.InputTimestamp))
		{
			return false;
		}
		if (Control.Gear < -FCirrovaNetworkLimits::MaxGear || Control.Gear > FCirrovaNetworkLimits::MaxGear)
		{
			return Codec.Fail();
		}
		if (Control.QuantizationSteps > FCirrovaNetworkLimits::MaxQuantizationSteps)
		{
			return Codec.Fail();
		}
		if (!ReadChannelArray(Codec, Control.Channels) || !ReadChannelArray(Codec, Control.States))
		{
			return false;
		}
		OutData.Control = MoveTemp(Control);
		return true;
	}

	bool WriteInputDeltaBody(FNetworkCodec& Codec, const FCirrovaNetworkInputs& Target, const FCirrovaNetworkInputs& Source)
	{
		const FCirrovaNetworkControlSnapshot& NewControl = Target.Control;
		const FCirrovaNetworkControlSnapshot& OldControl = Source.Control;
		uint32 Mask = 0;
		if (NewControl.Throttle != OldControl.Throttle) { Mask |= InputField_Throttle; }
		if (NewControl.Steering != OldControl.Steering) { Mask |= InputField_Steering; }
		if (NewControl.Brake != OldControl.Brake) { Mask |= InputField_Brake; }
		if (NewControl.Handbrake != OldControl.Handbrake) { Mask |= InputField_Handbrake; }
		if (NewControl.Clutch != OldControl.Clutch) { Mask |= InputField_Clutch; }
		if (NewControl.Boost != OldControl.Boost) { Mask |= InputField_Boost; }
		if (NewControl.Pitch != OldControl.Pitch) { Mask |= InputField_Pitch; }
		if (NewControl.Roll != OldControl.Roll) { Mask |= InputField_Roll; }
		if (NewControl.Yaw != OldControl.Yaw) { Mask |= InputField_Yaw; }
		if (NewControl.Gear != OldControl.Gear) { Mask |= InputField_Gear; }
		if (NewControl.Flags != OldControl.Flags) { Mask |= InputField_Flags; }
		if (NewControl.QuantizationSteps != OldControl.QuantizationSteps) { Mask |= InputField_QuantizationSteps; }
		if (NewControl.InputTimestamp != OldControl.InputTimestamp) { Mask |= InputField_InputTimestamp; }
		if (!Codec.Write<uint32>(Mask))
		{
			return false;
		}
		if ((Mask & InputField_Throttle) && !Codec.WriteFloat(NewControl.Throttle)) { return false; }
		if ((Mask & InputField_Steering) && !Codec.WriteFloat(NewControl.Steering)) { return false; }
		if ((Mask & InputField_Brake) && !Codec.WriteFloat(NewControl.Brake)) { return false; }
		if ((Mask & InputField_Handbrake) && !Codec.WriteFloat(NewControl.Handbrake)) { return false; }
		if ((Mask & InputField_Clutch) && !Codec.WriteFloat(NewControl.Clutch)) { return false; }
		if ((Mask & InputField_Boost) && !Codec.WriteFloat(NewControl.Boost)) { return false; }
		if ((Mask & InputField_Pitch) && !Codec.WriteFloat(NewControl.Pitch)) { return false; }
		if ((Mask & InputField_Roll) && !Codec.WriteFloat(NewControl.Roll)) { return false; }
		if ((Mask & InputField_Yaw) && !Codec.WriteFloat(NewControl.Yaw)) { return false; }
		if ((Mask & InputField_Gear) && !Codec.Write<int32>(NewControl.Gear)) { return false; }
		if ((Mask & InputField_Flags) && !Codec.Write<uint32>(NewControl.Flags)) { return false; }
		if ((Mask & InputField_QuantizationSteps) && !Codec.Write<uint32>(NewControl.QuantizationSteps)) { return false; }
		if ((Mask & InputField_InputTimestamp) && !Codec.Write<int32>(NewControl.InputTimestamp)) { return false; }
		return WriteChannelDelta(Codec, OldControl.Channels, NewControl.Channels)
			&& WriteChannelDelta(Codec, OldControl.States, NewControl.States);
	}

	bool ReadInputDeltaBody(FNetworkCodec& Codec, const FCirrovaNetworkInputs& Source, FCirrovaNetworkInputs& OutData)
	{
		uint32 Mask = 0;
		if (!Codec.Read<uint32>(Mask))
		{
			return false;
		}
		if ((Mask & ~InputField_Known) != 0)
		{
			return Codec.Fail();
		}
		FCirrovaNetworkControlSnapshot Control = Source.Control;
		if ((Mask & InputField_Throttle) && !Codec.ReadFloat(Control.Throttle)) { return false; }
		if ((Mask & InputField_Steering) && !Codec.ReadFloat(Control.Steering)) { return false; }
		if ((Mask & InputField_Brake) && !Codec.ReadFloat(Control.Brake)) { return false; }
		if ((Mask & InputField_Handbrake) && !Codec.ReadFloat(Control.Handbrake)) { return false; }
		if ((Mask & InputField_Clutch) && !Codec.ReadFloat(Control.Clutch)) { return false; }
		if ((Mask & InputField_Boost) && !Codec.ReadFloat(Control.Boost)) { return false; }
		if ((Mask & InputField_Pitch) && !Codec.ReadFloat(Control.Pitch)) { return false; }
		if ((Mask & InputField_Roll) && !Codec.ReadFloat(Control.Roll)) { return false; }
		if ((Mask & InputField_Yaw) && !Codec.ReadFloat(Control.Yaw)) { return false; }
		if ((Mask & InputField_Gear) && !Codec.Read<int32>(Control.Gear)) { return false; }
		if ((Mask & InputField_Flags) && !Codec.Read<uint32>(Control.Flags)) { return false; }
		if ((Mask & InputField_QuantizationSteps) && !Codec.Read<uint32>(Control.QuantizationSteps)) { return false; }
		if ((Mask & InputField_InputTimestamp) && !Codec.Read<int32>(Control.InputTimestamp)) { return false; }
		if (!ReadChannelDelta(Codec, Source.Control.Channels, Control.Channels))
		{
			return false;
		}
		if (!ReadChannelDelta(Codec, Source.Control.States, Control.States))
		{
			return false;
		}
		OutData.Control = MoveTemp(Control);
		return true;
	}

	FCirrovaNetworkStateRecord InterpolateStateRecord(
		const FCirrovaNetworkStateRecord& MinRecord,
		const FCirrovaNetworkStateRecord& MaxRecord,
		const float Alpha,
		const bool bUseMax)
	{
		if (MinRecord.TypeHash != MaxRecord.TypeHash
			|| MinRecord.Version != MaxRecord.Version
			|| MinRecord.FieldCount != MaxRecord.FieldCount)
		{
			return bUseMax ? MaxRecord : MinRecord;
		}
		FCirrovaNetworkStateRecord Result;
		Result.KeyHash = MinRecord.KeyHash;
		Result.TypeHash = MinRecord.TypeHash;
		Result.Version = MinRecord.Version;
		Result.FieldCount = MinRecord.FieldCount;
		const int32 FieldCount = FMath::Min(
			static_cast<int32>(MinRecord.FieldCount),
			static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit));
		for (int32 Index = 0; Index < FieldCount; ++Index)
		{
			const float ValueA = MinRecord.Values[Index];
			const float ValueB = MaxRecord.Values[Index];
			if (!FMath::IsFinite(ValueA) || !FMath::IsFinite(ValueB))
			{
				Result.Values[Index] = FMath::IsFinite(ValueA) ? ValueA : (FMath::IsFinite(ValueB) ? ValueB : 0.0f);
				continue;
			}
			const float RoundedA = FMath::RoundToFloat(ValueA);
			const float RoundedB = FMath::RoundToFloat(ValueB);
			const bool bIntegerA = FMath::Abs(ValueA - RoundedA) <= 1e-6f;
			const bool bIntegerB = FMath::Abs(ValueB - RoundedB) <= 1e-6f;
			if (bIntegerA && bIntegerB && RoundedA != RoundedB)
			{
				// 端点均为整数值且不同：视为离散字段（挡位/布尔/计时），取较近端。
				Result.Values[Index] = bUseMax ? ValueB : ValueA;
			}
			else
			{
				const float Interpolated = ValueA + (ValueB - ValueA) * Alpha;
				Result.Values[Index] = FMath::IsFinite(Interpolated) ? Interpolated : (bUseMax ? ValueB : ValueA);
			}
		}
		return Result;
	}
}

// 桥注册表与组件数据接口。

void RegisterCirrovaNetworkBridge(const UActorComponent* Owner, const TSharedPtr<FCirrovaNetworkBridge>& Bridge)
{
	if (Owner == nullptr || !Bridge.IsValid())
	{
		return;
	}
	FScopeLock Lock(&CirrovaNetworkPrivate::GetBridgeRegistryLock());
	TMap<const UActorComponent*, TSharedPtr<FCirrovaNetworkBridge>>& Registry =
		CirrovaNetworkPrivate::GetBridgeRegistry();
	if (TSharedPtr<FCirrovaNetworkBridge>* Existing = Registry.Find(Owner))
	{
		*Existing = Bridge;
	}
	else
	{
		Registry.Add(Owner, Bridge);
	}
}

void UnregisterCirrovaNetworkBridge(const UActorComponent* Owner)
{
	if (Owner == nullptr)
	{
		return;
	}
	FScopeLock Lock(&CirrovaNetworkPrivate::GetBridgeRegistryLock());
	CirrovaNetworkPrivate::GetBridgeRegistry().Remove(Owner);
}

TSharedPtr<FCirrovaNetworkBridge> FindCirrovaNetworkBridge(const UActorComponent* Owner)
{
	if (Owner == nullptr)
	{
		return nullptr;
	}
	FScopeLock Lock(&CirrovaNetworkPrivate::GetBridgeRegistryLock());
	const TSharedPtr<FCirrovaNetworkBridge>* Found = CirrovaNetworkPrivate::GetBridgeRegistry().Find(Owner);
	return Found != nullptr ? *Found : TSharedPtr<FCirrovaNetworkBridge>();
}

void FCirrovaNetworkInputs::ApplyData(UActorComponent* NetworkComponent) const
{
	if (NetworkComponent == nullptr)
	{
		return;
	}
	// PT 只允许访问线程安全桥，不读取组件其他成员。
	if (Cast<UCirrovaVehicleComponent>(NetworkComponent) == nullptr)
	{
		return;
	}
	const TSharedPtr<FCirrovaNetworkBridge> Bridge = FindCirrovaNetworkBridge(NetworkComponent);
	if (!Bridge.IsValid())
	{
		return;
	}
	FScopeLock Lock(&Bridge->Lock);
	Bridge->AppliedNetworkInput = Control;
	Bridge->bHasAppliedNetworkInput = true;
}

void FCirrovaNetworkInputs::BuildData(const UActorComponent* NetworkComponent)
{
	FCirrovaNetworkControlSnapshot Snapshot;
	if (NetworkComponent != nullptr)
	{
		const TSharedPtr<FCirrovaNetworkBridge> Bridge = FindCirrovaNetworkBridge(NetworkComponent);
		if (Bridge.IsValid())
		{
			FScopeLock Lock(&Bridge->Lock);
			if (Bridge->bHasLatestLocalInput)
			{
				Snapshot = Bridge->LatestLocalInput;
			}
		}
	}
	ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
	Control = MoveTemp(Snapshot);
}

void FCirrovaNetworkState::ApplyData(UActorComponent* NetworkComponent) const
{
	if (NetworkComponent == nullptr)
	{
		return;
	}
	const TSharedPtr<FCirrovaNetworkBridge> Bridge = FindCirrovaNetworkBridge(NetworkComponent);
	if (!Bridge.IsValid())
	{
		return;
	}
	FScopeLock Lock(&Bridge->Lock);
	// 避免在 PT 复制 TStrongObjectPtr 引用计数；复制数据与帧信息并清空对象/增量源指针。
	FCirrovaNetworkState& Target = Bridge->AppliedNetworkState;
	Target.ProtocolVersion = ProtocolVersion;
	Target.LayoutHash = LayoutHash;
	Target.Records = Records;
	Target.ServerFrame = ServerFrame;
	Target.LocalFrame = LocalFrame;
	Target.bDataAltered = bDataAltered;
	Target.bReceivedData = bReceivedData;
	Target.bImportant = bImportant;
	Target.ClearImplementationComponent();
	Target.ClearDeltaSourceData();
	Bridge->bHasAppliedNetworkState = true;
}

void FCirrovaNetworkState::BuildData(const UActorComponent* NetworkComponent)
{
	uint32 NewProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
	uint32 NewLayoutHash = 0;
	TArray<FCirrovaNetworkStateRecord> NewRecords;
	if (NetworkComponent != nullptr)
	{
		const TSharedPtr<FCirrovaNetworkBridge> Bridge = FindCirrovaNetworkBridge(NetworkComponent);
		if (Bridge.IsValid())
		{
			FScopeLock Lock(&Bridge->Lock);
			if (Bridge->bHasCurrentState)
			{
				NewProtocolVersion = Bridge->CurrentState.ProtocolVersion;
				NewLayoutHash = Bridge->CurrentState.LayoutHash;
				NewRecords = Bridge->CurrentState.Records;
			}
		}
	}
	ProtocolVersion = NewProtocolVersion;
	LayoutHash = NewLayoutHash;
	Records = MoveTemp(NewRecords);
}

// 输入语义。

void FCirrovaNetworkInputs::InterpolateData(const FNetworkPhysicsData& MinData, const FNetworkPhysicsData& MaxData)
{
	using namespace CirrovaNetworkPrivate;
	if (!IsInputsData(&MinData) || !IsInputsData(&MaxData))
	{
		return;
	}
	const FCirrovaNetworkInputs& Min = static_cast<const FCirrovaNetworkInputs&>(MinData);
	const FCirrovaNetworkInputs& Max = static_cast<const FCirrovaNetworkInputs&>(MaxData);
	const float Alpha = ComputeInterpolationAlpha(*this, Min, Max);
	const bool bUseMax = Alpha >= 0.5f;
	const FCirrovaNetworkInputs& Near = bUseMax ? Max : Min;

	ProtocolVersion = FMath::Max(Min.ProtocolVersion, Max.ProtocolVersion);
	Control.Throttle = InterpolateFinite(Min.Control.Throttle, Max.Control.Throttle, Alpha);
	Control.Steering = InterpolateFinite(Min.Control.Steering, Max.Control.Steering, Alpha);
	Control.Brake = InterpolateFinite(Min.Control.Brake, Max.Control.Brake, Alpha);
	Control.Handbrake = InterpolateFinite(Min.Control.Handbrake, Max.Control.Handbrake, Alpha);
	Control.Clutch = InterpolateFinite(Min.Control.Clutch, Max.Control.Clutch, Alpha);
	Control.Boost = InterpolateFinite(Min.Control.Boost, Max.Control.Boost, Alpha);
	Control.Pitch = InterpolateFinite(Min.Control.Pitch, Max.Control.Pitch, Alpha);
	Control.Roll = InterpolateFinite(Min.Control.Roll, Max.Control.Roll, Alpha);
	Control.Yaw = InterpolateFinite(Min.Control.Yaw, Max.Control.Yaw, Alpha);
	Control.Gear = FMath::Clamp(
		Near.Control.Gear,
		-FCirrovaNetworkLimits::MaxGear,
		FCirrovaNetworkLimits::MaxGear
	);
	Control.Flags = Near.Control.Flags & CirrovaNetworkControlFlags::KnownMask;
	Control.QuantizationSteps = FMath::Min(Near.Control.QuantizationSteps, FCirrovaNetworkLimits::MaxQuantizationSteps);
	Control.InputTimestamp = FMath::Max(Min.Control.InputTimestamp, Max.Control.InputTimestamp);
	InterpolateChannelArrays(Min.Control.Channels, Max.Control.Channels, Alpha, bUseMax, Control.Channels);
	InterpolateChannelArrays(Min.Control.States, Max.Control.States, Alpha, bUseMax, Control.States);
}

void FCirrovaNetworkInputs::MergeData(const FNetworkPhysicsData& FromData)
{
	using namespace CirrovaNetworkPrivate;
	if (!IsInputsData(&FromData))
	{
		return;
	}
	const FCirrovaNetworkInputs& From = static_cast<const FCirrovaNetworkInputs&>(FromData);
	// 连续量取平均；布尔标志 OR；离散量（Gear/QuantizationSteps）保留较新的 *this。
	Control.Throttle = AverageFinite(Control.Throttle, From.Control.Throttle);
	Control.Steering = AverageFinite(Control.Steering, From.Control.Steering);
	Control.Brake = AverageFinite(Control.Brake, From.Control.Brake);
	Control.Handbrake = AverageFinite(Control.Handbrake, From.Control.Handbrake);
	Control.Clutch = AverageFinite(Control.Clutch, From.Control.Clutch);
	Control.Boost = AverageFinite(Control.Boost, From.Control.Boost);
	Control.Pitch = AverageFinite(Control.Pitch, From.Control.Pitch);
	Control.Roll = AverageFinite(Control.Roll, From.Control.Roll);
	Control.Yaw = AverageFinite(Control.Yaw, From.Control.Yaw);
	Control.Gear = FMath::Clamp(Control.Gear, -FCirrovaNetworkLimits::MaxGear, FCirrovaNetworkLimits::MaxGear);
	Control.Flags = (Control.Flags | From.Control.Flags) & CirrovaNetworkControlFlags::KnownMask;
	Control.QuantizationSteps = FMath::Min(Control.QuantizationSteps, FCirrovaNetworkLimits::MaxQuantizationSteps);
	Control.InputTimestamp = FMath::Max(Control.InputTimestamp, From.Control.InputTimestamp);
	MergeChannelArrays(Control.Channels, From.Control.Channels, Control.Channels);
	MergeChannelArrays(Control.States, From.Control.States, Control.States);
}

void FCirrovaNetworkInputs::DecayData(const float DecayAmount)
{
	using namespace CirrovaNetworkPrivate;
	if (!FMath::IsFinite(DecayAmount) || DecayAmount <= 0.0f) { return; }
	const float Scale = 1.0f - FMath::Clamp(DecayAmount, 0.0f, 1.0f);
	Control.Throttle = ScaleFinite(Control.Throttle, Scale);
	Control.Steering = ScaleFinite(Control.Steering, Scale);
	Control.Brake = ScaleFinite(Control.Brake, Scale);
	Control.Handbrake = ScaleFinite(Control.Handbrake, Scale);
	Control.Clutch = ScaleFinite(Control.Clutch, Scale);
	Control.Boost = ScaleFinite(Control.Boost, Scale);
	Control.Pitch = ScaleFinite(Control.Pitch, Scale);
	Control.Roll = ScaleFinite(Control.Roll, Scale);
	Control.Yaw = ScaleFinite(Control.Yaw, Scale);
	auto DecayChannels = [Scale](TArray<FCirrovaNetworkChannelValue>& Channels)
	{
		for (FCirrovaNetworkChannelValue& Value : Channels)
		{
			switch (Value.Type)
			{
			case CirrovaNetworkChannelType::Float:
				Value.FloatValue = ScaleFinite(Value.FloatValue, Scale);
				break;
			case CirrovaNetworkChannelType::Vector2:
				Value.VecX = ScaleFinite(Value.VecX, Scale);
				Value.VecY = ScaleFinite(Value.VecY, Scale);
				break;
			default:
				break;
			}
		}
	};
	DecayChannels(Control.Channels);
	DecayChannels(Control.States);
}

void FCirrovaNetworkInputs::ValidateData(const UActorComponent* NetworkComponent)
{
	using namespace CirrovaNetworkPrivate;
	ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
	auto ClampFinite = [](float& Value, const float Min, const float Max)
	{
		const float Safe = FMath::IsFinite(Value) ? Value : 0.0f;
		Value = FMath::Clamp(Safe, Min, Max);
	};
	ClampFinite(Control.Throttle, 0.0f, 1.0f);
	ClampFinite(Control.Steering, -1.0f, 1.0f);
	ClampFinite(Control.Brake, 0.0f, 1.0f);
	ClampFinite(Control.Handbrake, 0.0f, 1.0f);
	ClampFinite(Control.Clutch, 0.0f, 1.0f);
	ClampFinite(Control.Boost, 0.0f, 1.0f);
	ClampFinite(Control.Pitch, -1.0f, 1.0f);
	ClampFinite(Control.Roll, -1.0f, 1.0f);
	ClampFinite(Control.Yaw, -1.0f, 1.0f);

	const UCirrovaVehicleComponent* Vehicle = NetworkComponent != nullptr
		? Cast<UCirrovaVehicleComponent>(const_cast<UActorComponent*>(NetworkComponent))
		: nullptr;
	if (Vehicle != nullptr)
	{
		const int32 ForwardCount = FMath::Clamp(
			Vehicle->GearRatios.Num(),
			0,
			FCirrovaNetworkLimits::MaxGear);
		const int32 ReverseCount = FMath::Clamp(
			Vehicle->ReverseGearRatios.Num(),
			0,
			FCirrovaNetworkLimits::MaxGear);
		Control.Gear = FMath::Clamp(Control.Gear, -ReverseCount, ForwardCount);
	}
	else
	{
		Control.Gear = FMath::Clamp(Control.Gear, -FCirrovaNetworkLimits::MaxGear, FCirrovaNetworkLimits::MaxGear);
	}
	Control.Flags &= CirrovaNetworkControlFlags::KnownMask;
	Control.QuantizationSteps = FMath::Min(Control.QuantizationSteps, FCirrovaNetworkLimits::MaxQuantizationSteps);
	SanitizeChannelArray(Control.Channels);
	SanitizeChannelArray(Control.States);
}

bool FCirrovaNetworkInputs::CompareData(const FNetworkPhysicsData& PredictedData)
{
	using namespace CirrovaNetworkPrivate;
	if (!IsInputsData(&PredictedData))
	{
		return false;
	}
	const FCirrovaNetworkInputs& Other = static_cast<const FCirrovaNetworkInputs&>(PredictedData);
	if (ProtocolVersion != Other.ProtocolVersion)
	{
		return false;
	}
	const FCirrovaNetworkControlSnapshot& A = Control;
	const FCirrovaNetworkControlSnapshot& B = Other.Control;
	if (!CompareFloatWithinTolerance(A.Throttle, B.Throttle)
		|| !CompareFloatWithinTolerance(A.Steering, B.Steering)
		|| !CompareFloatWithinTolerance(A.Brake, B.Brake)
		|| !CompareFloatWithinTolerance(A.Handbrake, B.Handbrake)
		|| !CompareFloatWithinTolerance(A.Clutch, B.Clutch)
		|| !CompareFloatWithinTolerance(A.Boost, B.Boost)
		|| !CompareFloatWithinTolerance(A.Pitch, B.Pitch)
		|| !CompareFloatWithinTolerance(A.Roll, B.Roll)
		|| !CompareFloatWithinTolerance(A.Yaw, B.Yaw))
	{
		return false;
	}
	if (A.Gear != B.Gear
		|| A.Flags != B.Flags
		|| A.QuantizationSteps != B.QuantizationSteps
		|| A.InputTimestamp != B.InputTimestamp)
	{
		return false;
	}
	return CompareChannelArrays(A.Channels, B.Channels) && CompareChannelArrays(A.States, B.States);
}

const FString FCirrovaNetworkInputs::DebugData()
{
	return FString::Printf(
		TEXT("FCirrovaNetworkInputs v%u ts=%d gear=%d flags=0x%X quant=%u thr=%.2f steer=%.2f brk=%.2f ch=%d st=%d sf=%d"),
		ProtocolVersion,
		Control.InputTimestamp,
		Control.Gear,
		Control.Flags,
		Control.QuantizationSteps,
		Control.Throttle,
		Control.Steering,
		Control.Brake,
		Control.Channels.Num(),
		Control.States.Num(),
		ServerFrame);
}

// 状态语义。

void FCirrovaNetworkState::InterpolateData(const FNetworkPhysicsData& MinData, const FNetworkPhysicsData& MaxData)
{
	using namespace CirrovaNetworkPrivate;
	if (!IsStateData(&MinData) || !IsStateData(&MaxData))
	{
		return;
	}
	const FCirrovaNetworkState& Min = static_cast<const FCirrovaNetworkState&>(MinData);
	const FCirrovaNetworkState& Max = static_cast<const FCirrovaNetworkState&>(MaxData);
	const float Alpha = ComputeInterpolationAlpha(*this, Min, Max);
	const bool bUseMax = Alpha >= 0.5f;
	const FCirrovaNetworkState& Near = bUseMax ? Max : Min;

	TArray<FCirrovaNetworkStateRecord> MinRecords = Min.Records;
	TArray<FCirrovaNetworkStateRecord> MaxRecords = Max.Records;
	SanitizeStateRecords(MinRecords);
	SanitizeStateRecords(MaxRecords);

	ProtocolVersion = FMath::Max(Min.ProtocolVersion, Max.ProtocolVersion);
	LayoutHash = Near.LayoutHash;
	TArray<FCirrovaNetworkStateRecord> Result;
	Result.Reserve(FMath::Min(
		static_cast<int32>(FCirrovaNetworkLimits::MaxUnits),
		MinRecords.Num() + MaxRecords.Num()));
	int32 MinIndex = 0;
	int32 MaxIndex = 0;
	while ((MinIndex < MinRecords.Num() || MaxIndex < MaxRecords.Num())
		&& Result.Num() < static_cast<int32>(FCirrovaNetworkLimits::MaxUnits))
	{
		if (MaxIndex >= MaxRecords.Num()
			|| (MinIndex < MinRecords.Num() && MinRecords[MinIndex].KeyHash < MaxRecords[MaxIndex].KeyHash))
		{
			if (!bUseMax)
			{
				Result.Add(MinRecords[MinIndex]);
			}
			++MinIndex;
		}
		else if (MinIndex >= MinRecords.Num()
			|| MaxRecords[MaxIndex].KeyHash < MinRecords[MinIndex].KeyHash)
		{
			if (bUseMax)
			{
				Result.Add(MaxRecords[MaxIndex]);
			}
			++MaxIndex;
		}
		else
		{
			Result.Add(InterpolateStateRecord(MinRecords[MinIndex], MaxRecords[MaxIndex], Alpha, bUseMax));
			++MinIndex;
			++MaxIndex;
		}
	}
	Records = MoveTemp(Result);
}

void FCirrovaNetworkState::MergeData(const FNetworkPhysicsData& FromData)
{
	using namespace CirrovaNetworkPrivate;
	if (!IsStateData(&FromData))
	{
		return;
	}
	const FCirrovaNetworkState& From = static_cast<const FCirrovaNetworkState&>(FromData);
	TArray<FCirrovaNetworkStateRecord> Newer = Records;
	TArray<FCirrovaNetworkStateRecord> Older = From.Records;
	SanitizeStateRecords(Newer);
	SanitizeStateRecords(Older);
	TArray<FCirrovaNetworkStateRecord> Result;
	Result.Reserve(FMath::Min(
		static_cast<int32>(FCirrovaNetworkLimits::MaxUnits),
		Newer.Num() + Older.Num()));
	int32 NewerIndex = 0;
	int32 OlderIndex = 0;
	while ((NewerIndex < Newer.Num() || OlderIndex < Older.Num())
		&& Result.Num() < static_cast<int32>(FCirrovaNetworkLimits::MaxUnits))
	{
		if (OlderIndex >= Older.Num()
			|| (NewerIndex < Newer.Num() && Newer[NewerIndex].KeyHash < Older[OlderIndex].KeyHash))
		{
			Result.Add(Newer[NewerIndex]);
			++NewerIndex;
		}
		else if (NewerIndex >= Newer.Num() || Older[OlderIndex].KeyHash < Newer[NewerIndex].KeyHash)
		{
			Result.Add(Older[OlderIndex]);
			++OlderIndex;
		}
		else
		{
			// 同一记录较新帧胜出。
			Result.Add(Newer[NewerIndex]);
			++NewerIndex;
			++OlderIndex;
		}
	}
	Records = MoveTemp(Result);
}

void FCirrovaNetworkState::DecayData(float DecayAmount)
{
	// 状态不衰减。
	(void)DecayAmount;
}

void FCirrovaNetworkState::ValidateData(const UActorComponent* NetworkComponent)
{
	using namespace CirrovaNetworkPrivate;
	(void)NetworkComponent;
	ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
	SanitizeStateRecords(Records);
}

bool FCirrovaNetworkState::CompareData(const FNetworkPhysicsData& PredictedData)
{
	using namespace CirrovaNetworkPrivate;
	if (!IsStateData(&PredictedData))
	{
		return false;
	}
	const FCirrovaNetworkState& Other = static_cast<const FCirrovaNetworkState&>(PredictedData);
	if (ProtocolVersion != Other.ProtocolVersion || LayoutHash != Other.LayoutHash)
	{
		return false;
	}
	if (Records.Num() != Other.Records.Num())
	{
		return false;
	}
	for (int32 Index = 0; Index < Records.Num(); ++Index)
	{
		const FCirrovaNetworkStateRecord& A = Records[Index];
		const FCirrovaNetworkStateRecord& B = Other.Records[Index];
		if (A.KeyHash != B.KeyHash
			|| A.TypeHash != B.TypeHash
			|| A.Version != B.Version
			|| A.FieldCount != B.FieldCount)
		{
			return false;
		}
		const int32 FieldCount = FMath::Min(static_cast<int32>(A.FieldCount), static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit));
		for (int32 FieldIndex = 0; FieldIndex < FieldCount; ++FieldIndex)
		{
			if (!CompareFloatWithinTolerance(A.Values[FieldIndex], B.Values[FieldIndex]))
			{
				return false;
			}
		}
	}
	return true;
}

const FString FCirrovaNetworkState::DebugData()
{
	if (Records.Num() > 0)
	{
		const FCirrovaNetworkStateRecord& First = Records[0];
		return FString::Printf(
			TEXT("FCirrovaNetworkState v%u layout=0x%08X records=%d first(key=0x%08X type=0x%08X ver=%u fields=%u value0=%.3f) sf=%d"),
			ProtocolVersion,
			LayoutHash,
			Records.Num(),
			First.KeyHash,
			First.TypeHash,
			static_cast<uint32>(First.Version),
			static_cast<uint32>(First.FieldCount),
			First.FieldCount > 0 ? First.Values[0] : 0.0f,
			ServerFrame);
	}
	return FString::Printf(
		TEXT("FCirrovaNetworkState v%u layout=0x%08X records=0 sf=%d"),
		ProtocolVersion,
		LayoutHash,
		ServerFrame);
}

namespace
{
	/** 在不改变序列化输出的前提下，按组件归属累计每车 NetSerialize 负载字节。 */
	void AccumulateCirrovaNetworkBytes(
		FNetworkPhysicsData& Data,
		const int64 Bytes,
		const bool bDelta,
		const bool bState
	)
	{
		if (Bytes <= 0) { return; }
		const UActorComponent* Component = Data.ImplementationComponent.Get();
		if (!Component) { return; }
		const TSharedPtr<FCirrovaNetworkBridge> Bridge = FindCirrovaNetworkBridge(Component);
		if (!Bridge.IsValid()) { return; }
		const uint64 ByteCount = static_cast<uint64>(Bytes);
		if (bState)
		{
			if (bDelta) { Bridge->NetworkStateDeltaBytes.fetch_add(ByteCount, std::memory_order_relaxed); }
			else { Bridge->NetworkStateFullBytes.fetch_add(ByteCount, std::memory_order_relaxed); }
		}
		else
		{
			if (bDelta) { Bridge->NetworkInputDeltaBytes.fetch_add(ByteCount, std::memory_order_relaxed); }
			else { Bridge->NetworkInputFullBytes.fetch_add(ByteCount, std::memory_order_relaxed); }
		}
	}
}

// NetSerialize。

bool FCirrovaNetworkInputs::NetSerialize(FArchive& Ar, UPackageMap* Map, bool& bOutSuccess)
{
	using namespace CirrovaNetworkPrivate;
	(void)Map;
	bOutSuccess = false;
	if (Ar.IsError())
	{
		RejectSerialization(*this, Ar, bOutSuccess);
		return false;
	}

	if (Ar.IsSaving())
	{
		FNetworkCodec Codec(Ar);
		if (!IsFiniteControlFloats(Control)
			|| !IsSortedUniqueChannels(Control.Channels)
			|| !IsSortedUniqueChannels(Control.States))
		{
			RejectSerialization(*this, Ar, bOutSuccess);
			return false;
		}
		const FCirrovaNetworkInputs* DeltaSource = nullptr;
		if (bIsUsingDeltaSerialization && IsInputsData(DeltaSourceData))
		{
			const FCirrovaNetworkInputs* Candidate = static_cast<const FCirrovaNetworkInputs*>(DeltaSourceData);
			if (Candidate->ProtocolVersion == ProtocolVersion
				&& IsValidInputSemantics(Candidate->Control)
				&& IsSortedUniqueChannels(Candidate->Control.Channels)
				&& IsSortedUniqueChannels(Candidate->Control.States))
			{
				DeltaSource = Candidate;
			}
		}
		// 引擎帧头必须先于自定义负载写入。
		const int64 SerializeStartOffset = Ar.Tell();
		SerializeFrames(Ar);
		if (Ar.IsError())
		{
			RejectSerialization(*this, Ar, bOutSuccess);
			return false;
		}
		const uint8 WireFlags = DeltaSource != nullptr ? WireFlag_Delta : 0;
		bool bOk = Codec.Write<uint8>(WireFlags) && Codec.Write<uint32>(ProtocolVersion);
		if (bOk)
		{
			bOk = DeltaSource != nullptr
				? WriteInputDeltaBody(Codec, *this, *DeltaSource)
				: WriteInputFullBody(Codec, *this);
		}
		if (!bOk || Codec.bFailed || Ar.IsError())
		{
			RejectSerialization(*this, Ar, bOutSuccess);
			return false;
		}
		AccumulateCirrovaNetworkBytes(*this, Ar.Tell() - SerializeStartOffset, DeltaSource != nullptr, false);
		bOutSuccess = true;
		return true;
	}

	// 读取帧头到临时对象，负载解析失败时不修改当前对象。
	FNetworkPhysicsData FrameData;
	if (DeltaSourceData != nullptr)
	{
		FrameData.SetDeltaSourceData(DeltaSourceData);
	}
	FrameData.ServerFrame = ServerFrame;
	FrameData.LocalFrame = LocalFrame;
	FrameData.SerializeFrames(Ar);
	if (Ar.IsError())
	{
		RejectSerialization(*this, Ar, bOutSuccess);
		return false;
	}

	FNetworkCodec Codec(Ar);
	uint8 WireFlags = 0;
	uint32 WireProtocol = 0;
	if (!Codec.Read<uint8>(WireFlags) || !Codec.Read<uint32>(WireProtocol))
	{
		RejectSerialization(*this, Ar, bOutSuccess);
		return false;
	}
	FCirrovaNetworkInputs Temp;
	bool bOk = true;
	if ((WireFlags & ~WireFlag_Known) != 0 || WireProtocol != FCirrovaNetworkLimits::ProtocolVersion)
	{
		bOk = false;
	}
	else
	{
		Temp.ProtocolVersion = WireProtocol;
		if ((WireFlags & WireFlag_Delta) != 0)
		{
			if (!IsInputsData(DeltaSourceData))
			{
				bOk = false;
			}
			else
			{
				const FCirrovaNetworkInputs* Source = static_cast<const FCirrovaNetworkInputs*>(DeltaSourceData);
				if (Source->ProtocolVersion != WireProtocol
					|| !IsValidInputSemantics(Source->Control)
					|| !IsSortedUniqueChannels(Source->Control.Channels)
					|| !IsSortedUniqueChannels(Source->Control.States))
				{
					bOk = false;
				}
				else
				{
					bOk = ReadInputDeltaBody(Codec, *Source, Temp);
				}
			}
		}
		else
		{
			bOk = ReadInputFullBody(Codec, Temp);
		}
		if (bOk)
		{
			bOk = IsValidInputSemantics(Temp.Control)
				&& IsSortedUniqueChannels(Temp.Control.Channels)
				&& IsSortedUniqueChannels(Temp.Control.States);
		}
	}
	if (!bOk || Codec.bFailed || Ar.IsError())
	{
		RejectSerialization(*this, Ar, bOutSuccess);
		return false;
	}
	ProtocolVersion = Temp.ProtocolVersion;
	Control = MoveTemp(Temp.Control);
	ServerFrame = FrameData.ServerFrame;
	LocalFrame = FrameData.LocalFrame;
	bOutSuccess = true;
	return true;
}

bool FCirrovaNetworkState::NetSerialize(FArchive& Ar, UPackageMap* Map, bool& bOutSuccess)
{
	using namespace CirrovaNetworkPrivate;
	(void)Map;
	bOutSuccess = false;
	if (Ar.IsError())
	{
		RejectSerialization(*this, Ar, bOutSuccess);
		return false;
	}

	if (Ar.IsSaving())
	{
		FNetworkCodec Codec(Ar);
		if (!IsSortedUniqueStateRecords(Records))
		{
			RejectSerialization(*this, Ar, bOutSuccess);
			return false;
		}
		const FCirrovaNetworkState* DeltaSource = nullptr;
		if (bIsUsingDeltaSerialization && IsStateData(DeltaSourceData) && AreStateRecordVersionsCurrent(Records))
		{
			const FCirrovaNetworkState* Candidate = static_cast<const FCirrovaNetworkState*>(DeltaSourceData);
			if (Candidate->ProtocolVersion == ProtocolVersion
				&& Candidate->LayoutHash == LayoutHash
				&& IsSortedUniqueStateRecords(Candidate->Records)
				&& AreStateRecordVersionsCurrent(Candidate->Records))
			{
				DeltaSource = Candidate;
			}
		}
		const int64 SerializeStartOffset = Ar.Tell();
		SerializeFrames(Ar);
		if (Ar.IsError())
		{
			RejectSerialization(*this, Ar, bOutSuccess);
			return false;
		}
		const uint8 WireFlags = DeltaSource != nullptr ? WireFlag_Delta : 0;
		bool bOk = Codec.Write<uint8>(WireFlags)
			&& Codec.Write<uint32>(ProtocolVersion)
			&& Codec.Write<uint32>(LayoutHash);
		if (bOk)
		{
			bOk = DeltaSource != nullptr
				? WriteStateDeltaBody(Codec, *this, *DeltaSource)
				: WriteStateFullBody(Codec, *this);
		}
		if (!bOk || Codec.bFailed || Ar.IsError())
		{
			RejectSerialization(*this, Ar, bOutSuccess);
			return false;
		}
		AccumulateCirrovaNetworkBytes(*this, Ar.Tell() - SerializeStartOffset, DeltaSource != nullptr, true);
		bOutSuccess = true;
		return true;
	}

	FNetworkPhysicsData FrameData;
	if (DeltaSourceData != nullptr)
	{
		FrameData.SetDeltaSourceData(DeltaSourceData);
	}
	FrameData.ServerFrame = ServerFrame;
	FrameData.LocalFrame = LocalFrame;
	FrameData.SerializeFrames(Ar);
	if (Ar.IsError())
	{
		RejectSerialization(*this, Ar, bOutSuccess);
		return false;
	}

	FNetworkCodec Codec(Ar);
	uint8 WireFlags = 0;
	uint32 WireProtocol = 0;
	uint32 WireLayout = 0;
	if (!Codec.Read<uint8>(WireFlags) || !Codec.Read<uint32>(WireProtocol) || !Codec.Read<uint32>(WireLayout))
	{
		RejectSerialization(*this, Ar, bOutSuccess);
		return false;
	}
	FCirrovaNetworkState Temp;
	bool bOk = true;
	if ((WireFlags & ~WireFlag_Known) != 0 || WireProtocol != FCirrovaNetworkLimits::ProtocolVersion)
	{
		bOk = false;
	}
	else
	{
		Temp.ProtocolVersion = WireProtocol;
		Temp.LayoutHash = WireLayout;
		if ((WireFlags & WireFlag_Delta) != 0)
		{
			if (!IsStateData(DeltaSourceData))
			{
				bOk = false;
			}
			else
			{
				const FCirrovaNetworkState* Source = static_cast<const FCirrovaNetworkState*>(DeltaSourceData);
				if (Source->ProtocolVersion != WireProtocol
					|| Source->LayoutHash != WireLayout
					|| !IsSortedUniqueStateRecords(Source->Records)
					|| !AreStateRecordVersionsCurrent(Source->Records))
				{
					bOk = false;
				}
				else
				{
					bOk = ReadStateDeltaBody(Codec, *Source, Temp.Records);
				}
			}
		}
		else
		{
			bOk = ReadStateFullBody(Codec, Temp);
		}
		if (bOk)
		{
			bOk = IsSortedUniqueStateRecords(Temp.Records) && AreStateRecordVersionsCurrent(Temp.Records);
		}
	}
	if (!bOk || Codec.bFailed || Ar.IsError())
	{
		RejectSerialization(*this, Ar, bOutSuccess);
		return false;
	}
	ProtocolVersion = Temp.ProtocolVersion;
	LayoutHash = Temp.LayoutHash;
	Records = MoveTemp(Temp.Records);
	ServerFrame = FrameData.ServerFrame;
	LocalFrame = FrameData.LocalFrame;
	bOutSuccess = true;
	return true;
}

// 公开辅助函数。

uint32 CirrovaNetworkChannelId(const FName& Name)
{
	const FString NameString = Name.ToString();
	return CirrovaNetworkPrivate::Fnv1aString(NameString);
}

uint32 CirrovaNetworkStableKeyHash(const FString& Key)
{
	return CirrovaNetworkPrivate::Fnv1aString(Key);
}

uint32 CirrovaNetworkTypeHash(const FString& TypeName)
{
	return CirrovaNetworkPrivate::Fnv1aString(TypeName);
}

FCirrovaNetworkChannelValue CirrovaNetworkChannelValueFromInput(const FName& Name, const FCirrovaChannelValue& Value)
{
	using namespace CirrovaNetworkPrivate;
	FCirrovaNetworkChannelValue Result;
	Result.ChannelId = CirrovaNetworkChannelId(Name);
	RegisterChannelName(Result.ChannelId, Name);
	switch (Value.Type)
	{
	case ECirrovaChannelType::Bool:
		Result.Type = CirrovaNetworkChannelType::Bool;
		Result.IntValue = Value.BoolValue ? 1 : 0;
		break;
	case ECirrovaChannelType::Int:
		Result.Type = CirrovaNetworkChannelType::Int;
		Result.IntValue = Value.IntValue;
		break;
	case ECirrovaChannelType::Float:
		Result.Type = CirrovaNetworkChannelType::Float;
		Result.FloatValue = FMath::IsFinite(Value.FloatValue) ? Value.FloatValue : 0.0f;
		break;
	case ECirrovaChannelType::Vector2D:
		Result.Type = CirrovaNetworkChannelType::Vector2;
		Result.VecX = FMath::IsFinite(Value.VectorValue.X) ? Value.VectorValue.X : 0.0f;
		Result.VecY = FMath::IsFinite(Value.VectorValue.Y) ? Value.VectorValue.Y : 0.0f;
		break;
	case ECirrovaChannelType::Vector3D:
		// 网络通道仅支持 Vector2 类型；Vector3D 取 X/Y，Z 丢弃。
		Result.Type = CirrovaNetworkChannelType::Vector2;
		Result.VecX = FMath::IsFinite(Value.VectorValue.X) ? Value.VectorValue.X : 0.0f;
		Result.VecY = FMath::IsFinite(Value.VectorValue.Y) ? Value.VectorValue.Y : 0.0f;
		break;
	default:
		Result.Type = CirrovaNetworkChannelType::Float;
		break;
	}
	return Result;
}

bool CirrovaNetworkChannelValueToInput(const FCirrovaNetworkChannelValue& NetValue, ECirrovaChannelType& OutType, FCirrovaChannelValue& OutValue)
{
	using namespace CirrovaNetworkPrivate;
	OutType = ECirrovaChannelType::Float;
	OutValue = FCirrovaChannelValue();
	switch (NetValue.Type)
	{
	case CirrovaNetworkChannelType::Bool:
		OutType = ECirrovaChannelType::Bool;
		OutValue = FCirrovaChannelValue::MakeBool(NetValue.IntValue != 0);
		return true;
	case CirrovaNetworkChannelType::Int:
		OutType = ECirrovaChannelType::Int;
		OutValue = FCirrovaChannelValue::MakeInt(NetValue.IntValue);
		return true;
	case CirrovaNetworkChannelType::Float:
		OutType = ECirrovaChannelType::Float;
		OutValue = FCirrovaChannelValue::MakeFloat(NetValue.FloatValue);
		return true;
	case CirrovaNetworkChannelType::Vector2:
		OutType = ECirrovaChannelType::Vector2D;
		OutValue = FCirrovaChannelValue::MakeVector2D(FVector2D(NetValue.VecX, NetValue.VecY));
		return true;
	default:
		return false;
	}
}

bool CirrovaNetworkChannelValueToInput(const FCirrovaNetworkChannelValue& NetValue, FName& OutName, FCirrovaChannelValue& OutValue)
{
	using namespace CirrovaNetworkPrivate;
	OutName = NAME_None;
	OutValue = FCirrovaChannelValue();
	FName ResolvedName = NAME_None;
	{
		FChannelNameRegistry& Registry = GetChannelNameRegistry();
		FScopeLock Lock(&Registry.Lock);
		const FName* Found = Registry.HashToName.Find(NetValue.ChannelId);
		if (Found == nullptr)
		{
			return false;
		}
		ResolvedName = *Found;
	}
	ECirrovaChannelType ConvertedType = ECirrovaChannelType::Float;
	FCirrovaChannelValue ConvertedValue;
	if (!CirrovaNetworkChannelValueToInput(NetValue, ConvertedType, ConvertedValue))
	{
		return false;
	}
	OutName = ResolvedName;
	OutValue = ConvertedValue;
	return true;
}

FCirrovaNetworkStateRecord CirrovaMakeNetworkStateRecord(
	const FString& StableKey,
	const FString& TypeName,
	const uint16 Version,
	const TConstArrayView<float> Values)
{
	FCirrovaNetworkStateRecord Record;
	Record.KeyHash = CirrovaNetworkStableKeyHash(StableKey);
	Record.TypeHash = CirrovaNetworkTypeHash(TypeName);
	Record.Version = Version;
	const int32 Count = FMath::Min(
		static_cast<int32>(Values.Num()),
		static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit));
	Record.FieldCount = static_cast<uint8>(Count);
	for (int32 Index = 0; Index < Count; ++Index)
	{
		const float Value = Values[Index];
		Record.Values[Index] = FMath::IsFinite(Value) ? Value : 0.0f;
	}
	for (int32 Index = Count; Index < 16; ++Index)
	{
		Record.Values[Index] = 0.0f;
	}
	return Record;
}

bool CirrovaFindNetworkStateRecord(const FCirrovaNetworkState& State, const uint32 KeyHash, FCirrovaNetworkStateRecord& OutRecord)
{
	for (const FCirrovaNetworkStateRecord& Record : State.Records)
	{
		if (Record.KeyHash == KeyHash)
		{
			OutRecord = Record;
			return true;
		}
	}
	return false;
}

void CirrovaSetNetworkStateRecord(FCirrovaNetworkState& State, const FCirrovaNetworkStateRecord& Record)
{
	CirrovaNetworkPrivate::SanitizeStateRecords(State.Records);
	FCirrovaNetworkStateRecord Cleaned = Record;
	const int32 FieldCount = FMath::Clamp(
		static_cast<int32>(Cleaned.FieldCount),
		0,
		static_cast<int32>(FCirrovaNetworkLimits::MaxValuesPerUnit));
	Cleaned.FieldCount = static_cast<uint8>(FieldCount);
	for (int32 Index = 0; Index < 16; ++Index)
	{
		if (Index >= FieldCount || !FMath::IsFinite(Cleaned.Values[Index]))
		{
			Cleaned.Values[Index] = 0.0f;
		}
	}
	for (int32 Index = 0; Index < State.Records.Num(); ++Index)
	{
		const uint32 ExistingKey = State.Records[Index].KeyHash;
		if (ExistingKey == Cleaned.KeyHash)
		{
			State.Records[Index] = Cleaned;
			return;
		}
		if (ExistingKey > Cleaned.KeyHash)
		{
			if (State.Records.Num() >= static_cast<int32>(FCirrovaNetworkLimits::MaxUnits))
			{
				return;
			}
			State.Records.Insert(Cleaned, Index);
			return;
		}
	}
	if (State.Records.Num() >= static_cast<int32>(FCirrovaNetworkLimits::MaxUnits))
	{
		return;
	}
	State.Records.Add(Cleaned);
}

int32 CirrovaNetworkGetSerializeRejectedCount()
{
	return CirrovaNetworkPrivate::GSerializeRejectedCount.load(std::memory_order_relaxed);
}

void CirrovaNetworkResetSerializeRejectedCount()
{
	CirrovaNetworkPrivate::GSerializeRejectedCount.store(0, std::memory_order_relaxed);
}

// 纯自检。

namespace CirrovaNetworkPrivate
{
	struct FSelfTestContext
	{
		FCirrovaNetworkSelfTestResult Result;

		void Check(const bool bCondition, const TCHAR* Expression, const int32 Line)
		{
			++Result.Checks;
			if (!bCondition)
			{
				Result.Failures.Add(FString::Printf(TEXT("CirrovaNetworkPhysics.cpp:%d: %s"), Line, Expression));
			}
		}

		void CheckNear(const float Actual, const float Expected, const float Tolerance, const TCHAR* Expression, const int32 Line)
		{
			++Result.Checks;
			if (!FMath::IsFinite(Actual) || !FMath::IsFinite(Expected) || FMath::Abs(Actual - Expected) > Tolerance)
			{
				Result.Failures.Add(FString::Printf(TEXT("CirrovaNetworkPhysics.cpp:%d: %s (%.6f vs %.6f)"), Line, Expression, Actual, Expected));
			}
		}
	};
}

#define NET_TEST_CHECK(Ctx, Cond) (Ctx).Check(static_cast<bool>(Cond), TEXT(#Cond), __LINE__)
#define NET_TEST_NEAR(Ctx, A, B, Tol) (Ctx).CheckNear((A), (B), (Tol), TEXT(#A " ~= " #B), __LINE__)

namespace CirrovaNetworkPrivate
{

	FCirrovaNetworkChannelValue MakeBoolChannel(const TCHAR* Name, const bool Value)
	{
		return CirrovaNetworkChannelValueFromInput(FName(Name), FCirrovaChannelValue::MakeBool(Value));
	}

	FCirrovaNetworkChannelValue MakeIntChannel(const TCHAR* Name, const int32 Value)
	{
		return CirrovaNetworkChannelValueFromInput(FName(Name), FCirrovaChannelValue::MakeInt(Value));
	}

	FCirrovaNetworkChannelValue MakeFloatChannel(const TCHAR* Name, const float Value)
	{
		return CirrovaNetworkChannelValueFromInput(FName(Name), FCirrovaChannelValue::MakeFloat(Value));
	}

	FCirrovaNetworkChannelValue MakeVector2Channel(const TCHAR* Name, const float X, const float Y)
	{
		return CirrovaNetworkChannelValueFromInput(FName(Name), FCirrovaChannelValue::MakeVector2D(FVector2D(X, Y)));
	}

	void SortChannelList(TArray<FCirrovaNetworkChannelValue>& Array)
	{
		Array.Sort([](const FCirrovaNetworkChannelValue& A, const FCirrovaNetworkChannelValue& B)
		{
			return A.ChannelId < B.ChannelId;
		});
	}

	bool IsStrictlySortedChannels(const TArray<FCirrovaNetworkChannelValue>& Array)
	{
		for (int32 Index = 1; Index < Array.Num(); ++Index)
		{
			if (Array[Index].ChannelId <= Array[Index - 1].ChannelId)
			{
				return false;
			}
		}
		return true;
	}

	bool IsStrictlySortedStateRecords(const TArray<FCirrovaNetworkStateRecord>& Array)
	{
		for (int32 Index = 1; Index < Array.Num(); ++Index)
		{
			if (Array[Index].KeyHash <= Array[Index - 1].KeyHash)
			{
				return false;
			}
		}
		return true;
	}

	bool FindChannelById(const TArray<FCirrovaNetworkChannelValue>& Array, const uint32 ChannelId, FCirrovaNetworkChannelValue& OutValue)
	{
		for (const FCirrovaNetworkChannelValue& Value : Array)
		{
			if (Value.ChannelId == ChannelId)
			{
				OutValue = Value;
				return true;
			}
		}
		return false;
	}

	bool ChannelArraysEqualExact(const TArray<FCirrovaNetworkChannelValue>& A, const TArray<FCirrovaNetworkChannelValue>& B)
	{
		if (A.Num() != B.Num())
		{
			return false;
		}
		for (int32 Index = 0; Index < A.Num(); ++Index)
		{
			if (!ChannelValuesEqualExact(A[Index], B[Index]))
			{
				return false;
			}
		}
		return true;
	}

	bool StateRecordsMatchForTest(const FCirrovaNetworkStateRecord& A, const FCirrovaNetworkStateRecord& B)
	{
		if (A.KeyHash != B.KeyHash
			|| A.TypeHash != B.TypeHash
			|| A.Version != B.Version
			|| A.FieldCount != B.FieldCount)
		{
			return false;
		}
		for (int32 Index = 0; Index < static_cast<int32>(A.FieldCount); ++Index)
		{
			if (A.Values[Index] != B.Values[Index])
			{
				return false;
			}
		}
		return true;
	}

	bool InputsPayloadEqualExact(const FCirrovaNetworkInputs& A, const FCirrovaNetworkInputs& B)
	{
		if (A.ProtocolVersion != B.ProtocolVersion)
		{
			return false;
		}
		const FCirrovaNetworkControlSnapshot& CA = A.Control;
		const FCirrovaNetworkControlSnapshot& CB = B.Control;
		return CA.Throttle == CB.Throttle
			&& CA.Steering == CB.Steering
			&& CA.Brake == CB.Brake
			&& CA.Handbrake == CB.Handbrake
			&& CA.Clutch == CB.Clutch
			&& CA.Boost == CB.Boost
			&& CA.Pitch == CB.Pitch
			&& CA.Roll == CB.Roll
			&& CA.Yaw == CB.Yaw
			&& CA.Gear == CB.Gear
			&& CA.Flags == CB.Flags
			&& CA.QuantizationSteps == CB.QuantizationSteps
			&& CA.InputTimestamp == CB.InputTimestamp
			&& ChannelArraysEqualExact(CA.Channels, CB.Channels)
			&& ChannelArraysEqualExact(CA.States, CB.States);
	}

	bool StatesPayloadEqualExact(const FCirrovaNetworkState& A, const FCirrovaNetworkState& B)
	{
		if (A.ProtocolVersion != B.ProtocolVersion || A.LayoutHash != B.LayoutHash || A.Records.Num() != B.Records.Num())
		{
			return false;
		}
		for (int32 Index = 0; Index < A.Records.Num(); ++Index)
		{
			if (!StateRecordsMatchForTest(A.Records[Index], B.Records[Index]))
			{
				return false;
			}
		}
		return true;
	}

	FCirrovaNetworkInputs MakeTestInputs()
	{
		FCirrovaNetworkInputs Data;
		Data.ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
		Data.ServerFrame = 12;
		Data.LocalFrame = 12;
		Data.Control.Throttle = 0.75f;
		Data.Control.Steering = -0.25f;
		Data.Control.Brake = 0.1f;
		Data.Control.Handbrake = 0.05f;
		Data.Control.Clutch = 0.4f;
		Data.Control.Boost = 0.6f;
		Data.Control.Pitch = 0.2f;
		Data.Control.Roll = -0.3f;
		Data.Control.Yaw = 0.05f;
		Data.Control.Gear = 3;
		Data.Control.Flags =
			CirrovaNetworkControlFlags::KeepAwake
			| CirrovaNetworkControlFlags::ReverseRequest
			| CirrovaNetworkControlFlags::ChangeUp
			| CirrovaNetworkControlFlags::ChangeDown
			| CirrovaNetworkControlFlags::NeutralReset
			| CirrovaNetworkControlFlags::EngineEnabled;
		Data.Control.QuantizationSteps = 100;
		Data.Control.InputTimestamp = 4242;
		Data.Control.Channels = {
			MakeBoolChannel(TEXT("Test.Bool"), true),
			MakeIntChannel(TEXT("Test.Int"), -77),
			MakeFloatChannel(TEXT("Test.Float"), 1.25f),
			MakeVector2Channel(TEXT("Test.Vec2"), 2.5f, -3.5f)
		};
		SortChannelList(Data.Control.Channels);
		Data.Control.States = {
			MakeBoolChannel(TEXT("State.Bool"), false),
			MakeFloatChannel(TEXT("State.Float"), 9.5f)
		};
		SortChannelList(Data.Control.States);
		return Data;
	}

	FCirrovaNetworkInputs MakeSentinelInputs()
	{
		FCirrovaNetworkInputs Data = MakeTestInputs();
		Data.Control.Throttle = 0.33f;
		Data.Control.Steering = 0.11f;
		Data.Control.Gear = 2;
		Data.Control.InputTimestamp = 777;
		Data.ServerFrame = 99;
		Data.LocalFrame = 99;
		return Data;
	}

	FCirrovaNetworkState MakeTestState()
	{
		FCirrovaNetworkState State;
		State.ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
		State.LayoutHash = 0x1234ABCDu;
		State.ServerFrame = 42;
		State.LocalFrame = 42;
		const TArray<float> ValuesA = { 12.5f, -3.25f };
		const TArray<float> ValuesB = { 3.0f, 4.0f, 0.25f, 1.0f, 2.5f, 1.0f, 0.0f, 0.0f, 1.0f };
		const TArray<float> ValuesC = { 0.0f, 1.0f, 0.5f, 2.0f, 0.0f };
		CirrovaSetNetworkStateRecord(State, CirrovaMakeNetworkStateRecord(TEXT("Engine.Crank.Shaft"), TEXT("RotationPort"), 1, MakeArrayView(ValuesA)));
		CirrovaSetNetworkStateRecord(State, CirrovaMakeNetworkStateRecord(TEXT("Gearbox.Main"), TEXT("GearboxState"), 1, MakeArrayView(ValuesB)));
		CirrovaSetNetworkStateRecord(State, CirrovaMakeNetworkStateRecord(TEXT("Wheel.1.Runtime"), TEXT("WheelRuntime"), 1, MakeArrayView(ValuesC)));
		return State;
	}

	FCirrovaNetworkState MakeSentinelState()
	{
		FCirrovaNetworkState State = MakeTestState();
		State.LayoutHash = 0xDEADBEEFu;
		const TArray<float> Values = { 7.0f };
		CirrovaSetNetworkStateRecord(State, CirrovaMakeNetworkStateRecord(TEXT("Sentinel.Key"), TEXT("SentinelType"), 1, MakeArrayView(Values)));
		State.ServerFrame = 77;
		State.LocalFrame = 77;
		return State;
	}

	TArray<uint8> SaveInputsForTest(
		const FCirrovaNetworkInputs& Source,
		FNetworkPhysicsData* DeltaSource,
		bool& bOutSuccess,
		bool* bOutArError = nullptr)
	{
		TArray<uint8> Bytes;
		FMemoryWriter Writer(Bytes);
		FCirrovaNetworkInputs Copy = Source;
		if (DeltaSource != nullptr)
		{
			Copy.SetDeltaSourceData(DeltaSource);
		}
		else
		{
			Copy.ClearDeltaSourceData();
		}
		Copy.ClearImplementationComponent();
		bool bSuccess = false;
		Copy.NetSerialize(Writer, nullptr, bSuccess);
		bOutSuccess = bSuccess;
		if (bOutArError != nullptr)
		{
			*bOutArError = Writer.IsError();
		}
		return Bytes;
	}

	TArray<uint8> SaveStateForTest(
		const FCirrovaNetworkState& Source,
		FNetworkPhysicsData* DeltaSource,
		bool& bOutSuccess,
		bool* bOutArError = nullptr)
	{
		TArray<uint8> Bytes;
		FMemoryWriter Writer(Bytes);
		FCirrovaNetworkState Copy = Source;
		if (DeltaSource != nullptr)
		{
			Copy.SetDeltaSourceData(DeltaSource);
		}
		else
		{
			Copy.ClearDeltaSourceData();
		}
		Copy.ClearImplementationComponent();
		bool bSuccess = false;
		Copy.NetSerialize(Writer, nullptr, bSuccess);
		bOutSuccess = bSuccess;
		if (bOutArError != nullptr)
		{
			*bOutArError = Writer.IsError();
		}
		return Bytes;
	}

	void LoadInputsForTest(
		const TArray<uint8>& Bytes,
		FCirrovaNetworkInputs& Target,
		FNetworkPhysicsData* DeltaSource,
		bool& bOutSuccess,
		bool* bOutArError = nullptr)
	{
		FMemoryReader Reader(Bytes);
		if (DeltaSource != nullptr)
		{
			Target.SetDeltaSourceData(DeltaSource);
		}
		else
		{
			Target.ClearDeltaSourceData();
		}
		bool bSuccess = false;
		Target.NetSerialize(Reader, nullptr, bSuccess);
		bOutSuccess = bSuccess;
		if (bOutArError != nullptr)
		{
			*bOutArError = Reader.IsError();
		}
	}

	void LoadStateForTest(
		const TArray<uint8>& Bytes,
		FCirrovaNetworkState& Target,
		FNetworkPhysicsData* DeltaSource,
		bool& bOutSuccess,
		bool* bOutArError = nullptr)
	{
		FMemoryReader Reader(Bytes);
		if (DeltaSource != nullptr)
		{
			Target.SetDeltaSourceData(DeltaSource);
		}
		else
		{
			Target.ClearDeltaSourceData();
		}
		bool bSuccess = false;
		Target.NetSerialize(Reader, nullptr, bSuccess);
		bOutSuccess = bSuccess;
		if (bOutArError != nullptr)
		{
			*bOutArError = Reader.IsError();
		}
	}

	bool PeekWireFlags(const TArray<uint8>& Bytes, FNetworkPhysicsData* DeltaSource, uint8& OutFlags)
	{
		FMemoryReader Reader(Bytes);
		FNetworkPhysicsData Frame;
		if (DeltaSource != nullptr)
		{
			Frame.SetDeltaSourceData(DeltaSource);
		}
		Frame.SerializeFrames(Reader);
		if (Reader.IsError())
		{
			return false;
		}
		uint8 Flags = 0;
		Reader << Flags;
		if (Reader.IsError())
		{
			return false;
		}
		OutFlags = Flags;
		return true;
	}

	void WriteRawInputScalars(
		FNetworkCodec& Codec,
		const float Throttle = 0.0f,
		const float Steering = 0.0f,
		const float Brake = 0.0f,
		const int32 Gear = 1,
		const uint32 Flags = 0,
		const uint32 QuantizationSteps = 0,
		const int32 InputTimestamp = 0)
	{
		Codec.Write<float>(Throttle);
		Codec.Write<float>(Steering);
		Codec.Write<float>(Brake);
		for (int32 Index = 3; Index < 9; ++Index)
		{
			Codec.Write<float>(0.0f);
		}
		Codec.Write<int32>(Gear);
		Codec.Write<uint32>(Flags);
		Codec.Write<uint32>(QuantizationSteps);
		Codec.Write<int32>(InputTimestamp);
	}

	TArray<uint8> BuildRawInputPacket(const uint8 WireFlags, const uint32 WireProtocol, const TFunctionRef<void(FNetworkCodec&)> WriteBody)
	{
		TArray<uint8> Bytes;
		FMemoryWriter Writer(Bytes);
		FNetworkPhysicsData Frame;
		Frame.SerializeFrames(Writer);
		FNetworkCodec Codec(Writer);
		Codec.Write<uint8>(WireFlags);
		Codec.Write<uint32>(WireProtocol);
		WriteBody(Codec);
		return Bytes;
	}

	TArray<uint8> BuildRawStatePacket(
		const uint8 WireFlags,
		const uint32 WireProtocol,
		const uint32 WireLayout,
		const TFunctionRef<void(FNetworkCodec&)> WriteBody)
	{
		TArray<uint8> Bytes;
		FMemoryWriter Writer(Bytes);
		FNetworkPhysicsData Frame;
		Frame.SerializeFrames(Writer);
		FNetworkCodec Codec(Writer);
		Codec.Write<uint8>(WireFlags);
		Codec.Write<uint32>(WireProtocol);
		Codec.Write<uint32>(WireLayout);
		WriteBody(Codec);
		return Bytes;
	}

	void WriteRawStateRecord(
		FNetworkCodec& Codec,
		const uint32 KeyHash,
		const uint32 TypeHash,
		const uint16 Version,
		const uint8 FieldCount,
		const float FirstValue = 0.0f)
	{
		Codec.Write<uint32>(KeyHash);
		Codec.Write<uint32>(TypeHash);
		Codec.Write<uint16>(Version);
		Codec.Write<uint8>(FieldCount);
		if (FieldCount <= FCirrovaNetworkLimits::MaxValuesPerUnit)
		{
			for (int32 Index = 0; Index < static_cast<int32>(FieldCount); ++Index)
			{
				Codec.Write<float>(Index == 0 ? FirstValue : 0.0f);
			}
		}
	}

	void CheckInputsRejected(
		FSelfTestContext& Ctx,
		const TArray<uint8>& Bytes,
		FNetworkPhysicsData* DeltaSource,
		const TCHAR* Label)
	{
		FCirrovaNetworkInputs Guard = MakeSentinelInputs();
		const FCirrovaNetworkInputs Before = Guard;
		bool bSuccess = true;
		bool bArError = false;
		LoadInputsForTest(Bytes, Guard, DeltaSource, bSuccess, &bArError);
		const bool bUnchanged = InputsPayloadEqualExact(Guard, Before)
			&& Guard.ServerFrame == Before.ServerFrame
			&& Guard.LocalFrame == Before.LocalFrame;
		Ctx.Check(!bSuccess && bArError && bUnchanged, Label, __LINE__);
		if (bSuccess || !bArError || !bUnchanged)
		{
			Ctx.Result.Failures.Last() += FString::Printf(
				TEXT(" [%s ok=%d err=%d unchanged=%d]"),
				Label,
				bSuccess ? 1 : 0,
				bArError ? 1 : 0,
				bUnchanged ? 1 : 0);
		}
	}

	void CheckStateRejected(
		FSelfTestContext& Ctx,
		const TArray<uint8>& Bytes,
		FNetworkPhysicsData* DeltaSource,
		const TCHAR* Label)
	{
		FCirrovaNetworkState Guard = MakeSentinelState();
		const FCirrovaNetworkState Before = Guard;
		bool bSuccess = true;
		bool bArError = false;
		LoadStateForTest(Bytes, Guard, DeltaSource, bSuccess, &bArError);
		const bool bUnchanged = StatesPayloadEqualExact(Guard, Before)
			&& Guard.ServerFrame == Before.ServerFrame
			&& Guard.LocalFrame == Before.LocalFrame;
		Ctx.Check(!bSuccess && bArError && bUnchanged, Label, __LINE__);
		if (bSuccess || !bArError || !bUnchanged)
		{
			Ctx.Result.Failures.Last() += FString::Printf(
				TEXT(" [%s ok=%d err=%d unchanged=%d]"),
				Label,
				bSuccess ? 1 : 0,
				bArError ? 1 : 0,
				bUnchanged ? 1 : 0);
		}
	}

	void CheckInputsTruncation(FSelfTestContext& Ctx, const TArray<uint8>& FullBytes, FNetworkPhysicsData* DeltaSource)
	{
		for (int32 Cut = 0; Cut < FullBytes.Num(); ++Cut)
		{
			TArray<uint8> Prefix;
			Prefix.Append(FullBytes.GetData(), Cut);
			CheckInputsRejected(Ctx, Prefix, DeltaSource, TEXT("truncated inputs rejected"));
		}
	}

	void CheckStateTruncation(FSelfTestContext& Ctx, const TArray<uint8>& FullBytes, FNetworkPhysicsData* DeltaSource)
	{
		for (int32 Cut = 0; Cut < FullBytes.Num(); ++Cut)
		{
			TArray<uint8> Prefix;
			Prefix.Append(FullBytes.GetData(), Cut);
			CheckStateRejected(Ctx, Prefix, DeltaSource, TEXT("truncated state rejected"));
		}
	}

	void CheckInputsSaveRejected(FSelfTestContext& Ctx, const FCirrovaNetworkInputs& Data, const TCHAR* Label)
	{
		bool bSuccess = true;
		bool bArError = false;
		const TArray<uint8> Bytes = SaveInputsForTest(Data, nullptr, bSuccess, &bArError);
		Ctx.Check(!bSuccess && bArError && Bytes.Num() == 0, Label, __LINE__);
		if (bSuccess || !bArError || Bytes.Num() != 0)
		{
			Ctx.Result.Failures.Last() += FString::Printf(
				TEXT(" [%s ok=%d err=%d bytes=%d]"),
				Label,
				bSuccess ? 1 : 0,
				bArError ? 1 : 0,
				Bytes.Num());
		}
	}

	void CheckStateSaveRejected(FSelfTestContext& Ctx, const FCirrovaNetworkState& Data, const TCHAR* Label)
	{
		bool bSuccess = true;
		bool bArError = false;
		const TArray<uint8> Bytes = SaveStateForTest(Data, nullptr, bSuccess, &bArError);
		Ctx.Check(!bSuccess && bArError && Bytes.Num() == 0, Label, __LINE__);
		if (bSuccess || !bArError || Bytes.Num() != 0)
		{
			Ctx.Result.Failures.Last() += FString::Printf(
				TEXT(" [%s ok=%d err=%d bytes=%d]"),
				Label,
				bSuccess ? 1 : 0,
				bArError ? 1 : 0,
				Bytes.Num());
		}
	}

	void TestNetworkSerialization(FSelfTestContext& Ctx)
	{
		const float NaN = std::numeric_limits<float>::quiet_NaN();
		const float Inf = std::numeric_limits<float>::infinity();

		// 哈希与 StructOps 注册
		NET_TEST_CHECK(Ctx, CirrovaNetworkStableKeyHash(TEXT("foobar")) == 0xBF9CF968u);
		NET_TEST_CHECK(Ctx, CirrovaNetworkChannelId(FName(TEXT("foobar"))) == 0xBF9CF968u);
		NET_TEST_CHECK(Ctx, CirrovaNetworkTypeHash(TEXT("foobar")) == 0xBF9CF968u);
		NET_TEST_CHECK(Ctx, CirrovaNetworkStableKeyHash(TEXT("")) == 0x811C9DC5u);
		NET_TEST_CHECK(Ctx, (FCirrovaNetworkInputs::StaticStruct()->StructFlags & STRUCT_NetSerializeNative) != 0);
		NET_TEST_CHECK(Ctx, (FCirrovaNetworkState::StaticStruct()->StructFlags & STRUCT_NetSerializeNative) != 0);

		// 通道值双向转换
		{
			const FCirrovaNetworkChannelValue BoolNet = MakeBoolChannel(TEXT("Conv.Bool"), true);
			NET_TEST_CHECK(Ctx, BoolNet.Type == CirrovaNetworkChannelType::Bool && BoolNet.IntValue == 1);
			ECirrovaChannelType OutType = ECirrovaChannelType::Float;
			FCirrovaChannelValue OutValue;
			NET_TEST_CHECK(Ctx, CirrovaNetworkChannelValueToInput(BoolNet, OutType, OutValue));
			NET_TEST_CHECK(Ctx, OutType == ECirrovaChannelType::Bool && OutValue.Type == ECirrovaChannelType::Bool && OutValue.BoolValue);
			FName OutName = NAME_None;
			FCirrovaChannelValue NamedValue;
			NET_TEST_CHECK(Ctx, CirrovaNetworkChannelValueToInput(BoolNet, OutName, NamedValue));
			NET_TEST_CHECK(Ctx, OutName == FName(TEXT("Conv.Bool")) && NamedValue.BoolValue);

			const FCirrovaNetworkChannelValue IntNet = MakeIntChannel(TEXT("Conv.Int"), -77);
			NET_TEST_CHECK(Ctx, CirrovaNetworkChannelValueToInput(IntNet, OutType, OutValue));
			NET_TEST_CHECK(Ctx, OutType == ECirrovaChannelType::Int && OutValue.IntValue == -77);

			const FCirrovaNetworkChannelValue FloatNet = MakeFloatChannel(TEXT("Conv.Float"), 2.5f);
			NET_TEST_CHECK(Ctx, CirrovaNetworkChannelValueToInput(FloatNet, OutType, OutValue));
			NET_TEST_CHECK(Ctx, OutType == ECirrovaChannelType::Float && OutValue.FloatValue == 2.5f);

			const FCirrovaNetworkChannelValue Vec2Net = MakeVector2Channel(TEXT("Conv.Vec2"), 1.5f, -2.5f);
			NET_TEST_CHECK(Ctx, CirrovaNetworkChannelValueToInput(Vec2Net, OutType, OutValue));
			NET_TEST_CHECK(Ctx, OutType == ECirrovaChannelType::Vector2D
				&& OutValue.VectorValue.X == 1.5f && OutValue.VectorValue.Y == -2.5f);

			const FCirrovaNetworkChannelValue Vec3Net = CirrovaNetworkChannelValueFromInput(
				FName(TEXT("Conv.Vec3")),
				FCirrovaChannelValue::MakeVector3D(FVector(1.0f, 2.0f, 3.0f)));
			NET_TEST_CHECK(Ctx, Vec3Net.Type == CirrovaNetworkChannelType::Vector2 && Vec3Net.VecX == 1.0f && Vec3Net.VecY == 2.0f);

			FCirrovaNetworkChannelValue Unknown = FloatNet;
			Unknown.ChannelId = 0xDEADBEEFu;
			NET_TEST_CHECK(Ctx, !CirrovaNetworkChannelValueToInput(Unknown, OutName, NamedValue));
			FCirrovaNetworkChannelValue InvalidType = FloatNet;
			InvalidType.Type = 9;
			NET_TEST_CHECK(Ctx, !CirrovaNetworkChannelValueToInput(InvalidType, OutType, OutValue));
		}

		// 完整输入往返
		FCirrovaNetworkInputs FullInputsReference = MakeTestInputs();
		FullInputsReference.LocalFrame = 7;
		TArray<uint8> FullInputsBytes;
		{
			bool bSaveOk = false;
			bool bSaveError = true;
			FullInputsBytes = SaveInputsForTest(FullInputsReference, nullptr, bSaveOk, &bSaveError);
			NET_TEST_CHECK(Ctx, bSaveOk && !bSaveError && FullInputsBytes.Num() > 0);
			FCirrovaNetworkInputs Loaded = MakeSentinelInputs();
			Loaded.bReceivedData = true;
			bool bLoadOk = false;
			bool bLoadError = true;
			LoadInputsForTest(FullInputsBytes, Loaded, nullptr, bLoadOk, &bLoadError);
			NET_TEST_CHECK(Ctx, bLoadOk && !bLoadError);
			NET_TEST_CHECK(Ctx, InputsPayloadEqualExact(Loaded, FullInputsReference));
			NET_TEST_CHECK(Ctx, Loaded.ServerFrame == FullInputsReference.ServerFrame);
			NET_TEST_CHECK(Ctx, Loaded.LocalFrame == Loaded.ServerFrame);
			NET_TEST_CHECK(Ctx, Loaded.bReceivedData);
		}

		// 完整状态往返
		FCirrovaNetworkState FullStateReference = MakeTestState();
		FullStateReference.LocalFrame = 17;
		TArray<uint8> FullStateBytes;
		{
			bool bSaveOk = false;
			bool bSaveError = true;
			FullStateBytes = SaveStateForTest(FullStateReference, nullptr, bSaveOk, &bSaveError);
			NET_TEST_CHECK(Ctx, bSaveOk && !bSaveError && FullStateBytes.Num() > 0);
			FCirrovaNetworkState Loaded = MakeSentinelState();
			Loaded.bImportant = true;
			bool bLoadOk = false;
			bool bLoadError = true;
			LoadStateForTest(FullStateBytes, Loaded, nullptr, bLoadOk, &bLoadError);
			NET_TEST_CHECK(Ctx, bLoadOk && !bLoadError);
			NET_TEST_CHECK(Ctx, StatesPayloadEqualExact(Loaded, FullStateReference));
			NET_TEST_CHECK(Ctx, Loaded.ServerFrame == FullStateReference.ServerFrame);
			NET_TEST_CHECK(Ctx, Loaded.LocalFrame == Loaded.ServerFrame);
			NET_TEST_CHECK(Ctx, Loaded.bImportant);
		}

		// delta 输入往返
		FCirrovaNetworkInputs DeltaInputsSource = MakeTestInputs();
		TArray<uint8> DeltaInputsBytes;
		{
			FCirrovaNetworkInputs Target = DeltaInputsSource;
			Target.ServerFrame = DeltaInputsSource.ServerFrame + 1;
			Target.LocalFrame = Target.ServerFrame;
			Target.Control.Throttle = 0.9f;
			Target.Control.Gear = 4;
			Target.Control.Flags |= CirrovaNetworkControlFlags::ChangeDown;
			Target.Control.InputTimestamp += 10;
			const uint32 FloatId = CirrovaNetworkChannelId(FName(TEXT("Test.Float")));
			const uint32 IntId = CirrovaNetworkChannelId(FName(TEXT("Test.Int")));
			for (FCirrovaNetworkChannelValue& Value : Target.Control.Channels)
			{
				if (Value.ChannelId == FloatId)
				{
					Value.FloatValue = 2.5f;
				}
			}
			Target.Control.Channels.RemoveAll([IntId](const FCirrovaNetworkChannelValue& Value)
			{
				return Value.ChannelId == IntId;
			});
			Target.Control.Channels.Add(MakeIntChannel(TEXT("Test.Added"), 5));
			SortChannelList(Target.Control.Channels);
			Target.Control.States.Add(MakeBoolChannel(TEXT("State.Added"), true));
			SortChannelList(Target.Control.States);

			bool bFullOk = false;
			bool bFullError = true;
			const TArray<uint8> FullTargetBytes = SaveInputsForTest(Target, nullptr, bFullOk, &bFullError);
			NET_TEST_CHECK(Ctx, bFullOk && !bFullError);

			bool bDeltaOk = false;
			bool bDeltaError = true;
			DeltaInputsBytes = SaveInputsForTest(Target, &DeltaInputsSource, bDeltaOk, &bDeltaError);
			NET_TEST_CHECK(Ctx, bDeltaOk && !bDeltaError);
			NET_TEST_CHECK(Ctx, DeltaInputsBytes.Num() < FullTargetBytes.Num());
			uint8 WireFlags = 0;
			NET_TEST_CHECK(Ctx, PeekWireFlags(DeltaInputsBytes, &DeltaInputsSource, WireFlags) && (WireFlags & 1) != 0);

			FCirrovaNetworkInputs Loaded = MakeSentinelInputs();
			bool bLoadOk = false;
			bool bLoadError = true;
			LoadInputsForTest(DeltaInputsBytes, Loaded, &DeltaInputsSource, bLoadOk, &bLoadError);
			NET_TEST_CHECK(Ctx, bLoadOk && !bLoadError);
			NET_TEST_CHECK(Ctx, InputsPayloadEqualExact(Loaded, Target));
			NET_TEST_CHECK(Ctx, Loaded.ServerFrame == Target.ServerFrame);
		}

		// delta 状态往返
		FCirrovaNetworkState DeltaStateSource = MakeTestState();
		TArray<uint8> DeltaStateBytes;
		{
			FCirrovaNetworkState Target = DeltaStateSource;
			Target.ServerFrame = DeltaStateSource.ServerFrame + 1;
			Target.LocalFrame = Target.ServerFrame;
			const uint32 GearboxKey = CirrovaNetworkStableKeyHash(TEXT("Gearbox.Main"));
			const uint32 WheelKey = CirrovaNetworkStableKeyHash(TEXT("Wheel.1.Runtime"));
			for (FCirrovaNetworkStateRecord& Record : Target.Records)
			{
				if (Record.KeyHash == GearboxKey)
				{
					Record.Values[0] = 5.0f;
					Record.Values[4] = 3.5f;
				}
			}
			Target.Records.RemoveAll([WheelKey](const FCirrovaNetworkStateRecord& Record)
			{
				return Record.KeyHash == WheelKey;
			});
			const TArray<float> AddedValues = { 9.0f, 8.0f };
			CirrovaSetNetworkStateRecord(Target, CirrovaMakeNetworkStateRecord(TEXT("Clutch.Main"), TEXT("ClutchState"), 1, MakeArrayView(AddedValues)));

			bool bFullOk = false;
			bool bFullError = true;
			const TArray<uint8> FullTargetBytes = SaveStateForTest(Target, nullptr, bFullOk, &bFullError);
			NET_TEST_CHECK(Ctx, bFullOk && !bFullError);

			bool bDeltaOk = false;
			bool bDeltaError = true;
			DeltaStateBytes = SaveStateForTest(Target, &DeltaStateSource, bDeltaOk, &bDeltaError);
			NET_TEST_CHECK(Ctx, bDeltaOk && !bDeltaError);
			NET_TEST_CHECK(Ctx, DeltaStateBytes.Num() < FullTargetBytes.Num());
			uint8 WireFlags = 0;
			NET_TEST_CHECK(Ctx, PeekWireFlags(DeltaStateBytes, &DeltaStateSource, WireFlags) && (WireFlags & 1) != 0);

			FCirrovaNetworkState Loaded = MakeSentinelState();
			bool bLoadOk = false;
			bool bLoadError = true;
			LoadStateForTest(DeltaStateBytes, Loaded, &DeltaStateSource, bLoadOk, &bLoadError);
			NET_TEST_CHECK(Ctx, bLoadOk && !bLoadError);
			NET_TEST_CHECK(Ctx, StatesPayloadEqualExact(Loaded, Target));
			NET_TEST_CHECK(Ctx, Loaded.ServerFrame == Target.ServerFrame);
		}

		// delta 源类型不匹配 → 保存回退完整数据
		{
			FCirrovaNetworkInputs Target = MakeTestInputs();
			Target.Control.Throttle = 0.42f;
			FNetworkPhysicsData WrongSource;
			WrongSource.ServerFrame = Target.ServerFrame;
			WrongSource.LocalFrame = Target.LocalFrame;
			bool bSaveOk = false;
			bool bSaveError = true;
			const TArray<uint8> Bytes = SaveInputsForTest(Target, &WrongSource, bSaveOk, &bSaveError);
			NET_TEST_CHECK(Ctx, bSaveOk && !bSaveError);
			uint8 WireFlags = 0xFF;
			NET_TEST_CHECK(Ctx, PeekWireFlags(Bytes, &WrongSource, WireFlags) && (WireFlags & 1) == 0);
			FCirrovaNetworkInputs Loaded = MakeSentinelInputs();
			bool bLoadOk = false;
			bool bLoadError = true;
			LoadInputsForTest(Bytes, Loaded, &WrongSource, bLoadOk, &bLoadError);
			NET_TEST_CHECK(Ctx, bLoadOk && !bLoadError);
			NET_TEST_CHECK(Ctx, InputsPayloadEqualExact(Loaded, Target));
		}
		{
			FCirrovaNetworkState Target = MakeTestState();
			Target.Records[0].Values[0] += 1.0f;
			FNetworkPhysicsData WrongSource;
			WrongSource.ServerFrame = Target.ServerFrame;
			WrongSource.LocalFrame = Target.LocalFrame;
			bool bSaveOk = false;
			bool bSaveError = true;
			const TArray<uint8> Bytes = SaveStateForTest(Target, &WrongSource, bSaveOk, &bSaveError);
			NET_TEST_CHECK(Ctx, bSaveOk && !bSaveError);
			uint8 WireFlags = 0xFF;
			NET_TEST_CHECK(Ctx, PeekWireFlags(Bytes, &WrongSource, WireFlags) && (WireFlags & 1) == 0);
			FCirrovaNetworkState Loaded = MakeSentinelState();
			bool bLoadOk = false;
			bool bLoadError = true;
			LoadStateForTest(Bytes, Loaded, &WrongSource, bLoadOk, &bLoadError);
			NET_TEST_CHECK(Ctx, bLoadOk && !bLoadError);
			NET_TEST_CHECK(Ctx, StatesPayloadEqualExact(Loaded, Target));
		}

		// delta 源缺失/类型不符/协议或布局不符
		{
			CheckInputsRejected(Ctx, DeltaInputsBytes, nullptr, TEXT("delta inputs without source rejected"));
			FNetworkPhysicsData WrongTypeSource;
			WrongTypeSource.ServerFrame = DeltaInputsSource.ServerFrame;
			WrongTypeSource.LocalFrame = DeltaInputsSource.LocalFrame;
			CheckInputsRejected(Ctx, DeltaInputsBytes, &WrongTypeSource, TEXT("delta inputs wrong source type rejected"));
			FCirrovaNetworkInputs WrongProtocolSource = DeltaInputsSource;
			WrongProtocolSource.ProtocolVersion = 2;
			CheckInputsRejected(Ctx, DeltaInputsBytes, &WrongProtocolSource, TEXT("delta inputs source protocol mismatch rejected"));

			CheckStateRejected(Ctx, DeltaStateBytes, nullptr, TEXT("delta state without source rejected"));
			CheckStateRejected(Ctx, DeltaStateBytes, &WrongTypeSource, TEXT("delta state wrong source type rejected"));
			FCirrovaNetworkState WrongLayoutSource = DeltaStateSource;
			WrongLayoutSource.LayoutHash ^= 0x55AA55AAu;
			CheckStateRejected(Ctx, DeltaStateBytes, &WrongLayoutSource, TEXT("delta state layout mismatch rejected"));
			FCirrovaNetworkState WrongProtocolState = DeltaStateSource;
			WrongProtocolState.ProtocolVersion = 2;
			CheckStateRejected(Ctx, DeltaStateBytes, &WrongProtocolState, TEXT("delta state source protocol mismatch rejected"));
		}

		// 未知协议/记录版本（保存端允许写出非法语义字段，读取端整包拒绝）
		{
			FCirrovaNetworkInputs BadInputs = MakeTestInputs();
			BadInputs.ProtocolVersion = 2;
			bool bSaveOk = false;
			bool bSaveError = true;
			const TArray<uint8> Bytes = SaveInputsForTest(BadInputs, nullptr, bSaveOk, &bSaveError);
			NET_TEST_CHECK(Ctx, bSaveOk && !bSaveError);
			CheckInputsRejected(Ctx, Bytes, nullptr, TEXT("unknown input protocol rejected"));

			FCirrovaNetworkState BadState = MakeTestState();
			BadState.ProtocolVersion = 2;
			bSaveOk = false;
			bSaveError = true;
			const TArray<uint8> BadStateBytes = SaveStateForTest(BadState, nullptr, bSaveOk, &bSaveError);
			NET_TEST_CHECK(Ctx, bSaveOk && !bSaveError);
			CheckStateRejected(Ctx, BadStateBytes, nullptr, TEXT("unknown state protocol rejected"));

			FCirrovaNetworkState BadVersion = MakeTestState();
			BadVersion.Records[0].Version = 2;
			bSaveOk = false;
			bSaveError = true;
			const TArray<uint8> BadVersionBytes = SaveStateForTest(BadVersion, nullptr, bSaveOk, &bSaveError);
			NET_TEST_CHECK(Ctx, bSaveOk && !bSaveError);
			CheckStateRejected(Ctx, BadVersionBytes, nullptr, TEXT("unknown state record version rejected"));
		}

		// 截断：所有前缀都安全失败且不改目标
		CheckInputsTruncation(Ctx, FullInputsBytes, nullptr);
		CheckInputsTruncation(Ctx, DeltaInputsBytes, &DeltaInputsSource);
		CheckStateTruncation(Ctx, FullStateBytes, nullptr);
		CheckStateTruncation(Ctx, DeltaStateBytes, &DeltaStateSource);

		// 原始字节 fuzz：输入
		{
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0, 99, [](FNetworkCodec&) {}),
				nullptr,
				TEXT("raw unknown input protocol rejected"));
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0x80, 1, [](FNetworkCodec& Codec)
				{
					WriteRawInputScalars(Codec);
					Codec.Write<uint16>(0);
					Codec.Write<uint16>(0);
				}),
				nullptr,
				TEXT("raw unknown input wire flags rejected"));
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0, 1, [](FNetworkCodec& Codec)
				{
					WriteRawInputScalars(Codec);
					Codec.Write<uint16>(static_cast<uint16>(FCirrovaNetworkLimits::MaxChannels + 1));
					Codec.Write<uint16>(0);
				}),
				nullptr,
				TEXT("oversized channel count rejected"));
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0, 1, [](FNetworkCodec& Codec)
				{
					WriteRawInputScalars(Codec);
					Codec.Write<uint16>(0);
					Codec.Write<uint16>(static_cast<uint16>(FCirrovaNetworkLimits::MaxChannels + 1));
				}),
				nullptr,
				TEXT("oversized state channel count rejected"));
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0, 1, [](FNetworkCodec& Codec)
				{
					WriteRawInputScalars(Codec);
					Codec.Write<uint16>(2);
					Codec.Write<uint32>(100);
					Codec.Write<uint8>(CirrovaNetworkChannelType::Float);
					Codec.Write<float>(1.0f);
					Codec.Write<uint32>(50);
					Codec.Write<uint8>(CirrovaNetworkChannelType::Float);
					Codec.Write<float>(2.0f);
					Codec.Write<uint16>(0);
				}),
				nullptr,
				TEXT("unsorted channel ids rejected"));
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0, 1, [](FNetworkCodec& Codec)
				{
					WriteRawInputScalars(Codec);
					Codec.Write<uint16>(2);
					Codec.Write<uint32>(100);
					Codec.Write<uint8>(CirrovaNetworkChannelType::Float);
					Codec.Write<float>(1.0f);
					Codec.Write<uint32>(100);
					Codec.Write<uint8>(CirrovaNetworkChannelType::Float);
					Codec.Write<float>(2.0f);
					Codec.Write<uint16>(0);
				}),
				nullptr,
				TEXT("duplicate channel ids rejected"));
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0, 1, [](FNetworkCodec& Codec)
				{
					WriteRawInputScalars(Codec);
					Codec.Write<uint16>(1);
					Codec.Write<uint32>(7);
					Codec.Write<uint8>(9);
					Codec.Write<uint16>(0);
				}),
				nullptr,
				TEXT("invalid channel type rejected"));
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0, 1, [](FNetworkCodec& Codec)
				{
					WriteRawInputScalars(Codec);
					Codec.Write<uint16>(1);
					Codec.Write<uint32>(7);
					Codec.Write<uint8>(CirrovaNetworkChannelType::Bool);
					Codec.Write<uint8>(2);
					Codec.Write<uint16>(0);
				}),
				nullptr,
				TEXT("invalid bool channel byte rejected"));
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0, 1, [NaN](FNetworkCodec& Codec)
				{
					WriteRawInputScalars(Codec, NaN);
					Codec.Write<uint16>(0);
					Codec.Write<uint16>(0);
				}),
				nullptr,
				TEXT("NaN control value rejected"));
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0, 1, [Inf](FNetworkCodec& Codec)
				{
					WriteRawInputScalars(Codec, 0.0f, Inf);
					Codec.Write<uint16>(0);
					Codec.Write<uint16>(0);
				}),
				nullptr,
				TEXT("Inf control value rejected"));
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0, 1, [NaN](FNetworkCodec& Codec)
				{
					WriteRawInputScalars(Codec);
					Codec.Write<uint16>(1);
					Codec.Write<uint32>(7);
					Codec.Write<uint8>(CirrovaNetworkChannelType::Float);
					Codec.Write<float>(NaN);
					Codec.Write<uint16>(0);
				}),
				nullptr,
				TEXT("NaN channel value rejected"));
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0, 1, [](FNetworkCodec& Codec)
				{
					WriteRawInputScalars(Codec, 0.0f, 0.0f, 0.0f, 100);
					Codec.Write<uint16>(0);
					Codec.Write<uint16>(0);
				}),
				nullptr,
				TEXT("large positive gear rejected"));
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0, 1, [](FNetworkCodec& Codec)
				{
					WriteRawInputScalars(Codec, 0.0f, 0.0f, 0.0f, -100);
					Codec.Write<uint16>(0);
					Codec.Write<uint16>(0);
				}),
				nullptr,
				TEXT("large negative gear rejected"));
			CheckInputsRejected(Ctx,
				BuildRawInputPacket(0, 1, [](FNetworkCodec& Codec)
				{
					WriteRawInputScalars(Codec, 0.0f, 0.0f, 0.0f, 1, 0, 65536u);
					Codec.Write<uint16>(0);
					Codec.Write<uint16>(0);
				}),
				nullptr,
				TEXT("oversized quantization steps rejected"));
		}

		// 原始字节 fuzz：状态
		{
			CheckStateRejected(Ctx,
				BuildRawStatePacket(0, 99, 1, [](FNetworkCodec&) {}),
				nullptr,
				TEXT("raw unknown state protocol rejected"));
			CheckStateRejected(Ctx,
				BuildRawStatePacket(0, 1, 1, [](FNetworkCodec& Codec)
				{
					Codec.Write<uint16>(static_cast<uint16>(FCirrovaNetworkLimits::MaxUnits + 1));
				}),
				nullptr,
				TEXT("oversized state record count rejected"));
			CheckStateRejected(Ctx,
				BuildRawStatePacket(0, 1, 1, [](FNetworkCodec& Codec)
				{
					Codec.Write<uint16>(2);
					WriteRawStateRecord(Codec, 100, 1, 1, 1, 1.0f);
					WriteRawStateRecord(Codec, 50, 1, 1, 1, 2.0f);
				}),
				nullptr,
				TEXT("unsorted state record keys rejected"));
			CheckStateRejected(Ctx,
				BuildRawStatePacket(0, 1, 1, [](FNetworkCodec& Codec)
				{
					Codec.Write<uint16>(2);
					WriteRawStateRecord(Codec, 100, 1, 1, 1, 1.0f);
					WriteRawStateRecord(Codec, 100, 1, 1, 1, 2.0f);
				}),
				nullptr,
				TEXT("duplicate state record keys rejected"));
			CheckStateRejected(Ctx,
				BuildRawStatePacket(0, 1, 1, [](FNetworkCodec& Codec)
				{
					Codec.Write<uint16>(1);
					WriteRawStateRecord(Codec, 7, 1, 1, 17, 1.0f);
				}),
				nullptr,
				TEXT("oversized state record field count rejected"));
			CheckStateRejected(Ctx,
				BuildRawStatePacket(0, 1, 1, [NaN](FNetworkCodec& Codec)
				{
					Codec.Write<uint16>(1);
					WriteRawStateRecord(Codec, 7, 1, 1, 1, NaN);
				}),
				nullptr,
				TEXT("NaN state record value rejected"));
			CheckStateRejected(Ctx,
				BuildRawStatePacket(0, 1, 1, [](FNetworkCodec& Codec)
				{
					Codec.Write<uint16>(1);
					WriteRawStateRecord(Codec, 7, 1, 2, 1, 1.0f);
				}),
				nullptr,
				TEXT("unknown raw state record version rejected"));
			const TArray<uint8> ValidRawState = BuildRawStatePacket(0, 1, 1, [](FNetworkCodec& Codec)
			{
				Codec.Write<uint16>(1);
				WriteRawStateRecord(Codec, 7, 1, 1, 1, 1.5f);
			});
			{
				FCirrovaNetworkState Target = MakeSentinelState();
				bool bOk = false;
				bool bError = true;
				LoadStateForTest(ValidRawState, Target, nullptr, bOk, &bError);
				NET_TEST_CHECK(Ctx, bOk && !bError && Target.Records.Num() == 1 && Target.Records[0].KeyHash == 7);
			}
		}

		// 保存端结构非法直接失败
		{
			FCirrovaNetworkInputs Bad = MakeTestInputs();
			Bad.Control.Throttle = NaN;
			CheckInputsSaveRejected(Ctx, Bad, TEXT("save NaN control rejected"));

			Bad = MakeTestInputs();
			Bad.Control.Channels.Swap(0, 1);
			CheckInputsSaveRejected(Ctx, Bad, TEXT("save unsorted channels rejected"));

			Bad = MakeTestInputs();
			Bad.Control.Channels[1].ChannelId = Bad.Control.Channels[0].ChannelId;
			CheckInputsSaveRejected(Ctx, Bad, TEXT("save duplicate channels rejected"));

			Bad = MakeTestInputs();
			Bad.Control.Channels.Reset();
			for (int32 Index = 0; Index < static_cast<int32>(FCirrovaNetworkLimits::MaxChannels) + 1; ++Index)
			{
				FCirrovaNetworkChannelValue Value;
				Value.ChannelId = 1000u + static_cast<uint32>(Index);
				Value.Type = CirrovaNetworkChannelType::Int;
				Value.IntValue = Index;
				Bad.Control.Channels.Add(Value);
			}
			CheckInputsSaveRejected(Ctx, Bad, TEXT("save oversized channel count rejected"));

			Bad = MakeTestInputs();
			Bad.Control.Channels[0].Type = 9;
			CheckInputsSaveRejected(Ctx, Bad, TEXT("save invalid channel type rejected"));

			Bad = MakeTestInputs();
			const uint32 BoolId = CirrovaNetworkChannelId(FName(TEXT("Test.Bool")));
			for (FCirrovaNetworkChannelValue& Value : Bad.Control.Channels)
			{
				if (Value.ChannelId == BoolId)
				{
					Value.IntValue = 2;
				}
			}
			CheckInputsSaveRejected(Ctx, Bad, TEXT("save invalid bool channel rejected"));

			FCirrovaNetworkState BadState = MakeTestState();
			BadState.Records[0].Values[0] = NaN;
			CheckStateSaveRejected(Ctx, BadState, TEXT("save NaN state value rejected"));

			BadState = MakeTestState();
			BadState.Records[0].FieldCount = 17;
			CheckStateSaveRejected(Ctx, BadState, TEXT("save oversized field count rejected"));

			BadState = MakeTestState();
			BadState.Records.Swap(0, 1);
			CheckStateSaveRejected(Ctx, BadState, TEXT("save unsorted state records rejected"));

			BadState = MakeTestState();
			BadState.Records[1].KeyHash = BadState.Records[0].KeyHash;
			CheckStateSaveRejected(Ctx, BadState, TEXT("save duplicate state records rejected"));

			BadState = MakeTestState();
			while (BadState.Records.Num() <= static_cast<int32>(FCirrovaNetworkLimits::MaxUnits))
			{
				FCirrovaNetworkStateRecord Record;
				Record.KeyHash = BadState.Records.Last().KeyHash + 1;
				Record.TypeHash = 1;
				Record.Version = FCirrovaNetworkLimits::StateRecordVersion;
				Record.FieldCount = 1;
				BadState.Records.Add(Record);
			}
			CheckStateSaveRejected(Ctx, BadState, TEXT("save oversized state record count rejected"));
		}

		// 失败计数
		CirrovaNetworkResetSerializeRejectedCount();
		NET_TEST_CHECK(Ctx, CirrovaNetworkGetSerializeRejectedCount() == 0);
		{
			const TArray<uint8> Empty;
			FCirrovaNetworkInputs Target;
			bool bOk = true;
			bool bError = false;
			LoadInputsForTest(Empty, Target, nullptr, bOk, &bError);
			NET_TEST_CHECK(Ctx, !bOk && bError);
			NET_TEST_CHECK(Ctx, CirrovaNetworkGetSerializeRejectedCount() == 1);
		}
	}

	void TestNetworkSemantics(FSelfTestContext& Ctx)
	{
		const float NaN = std::numeric_limits<float>::quiet_NaN();
		const float Inf = std::numeric_limits<float>::infinity();

		// 输入 ValidateData
		{
			FCirrovaNetworkInputs Data;
			Data.ProtocolVersion = 123;
			Data.Control.Throttle = 2.0f;
			Data.Control.Steering = -5.0f;
			Data.Control.Brake = -1.0f;
			Data.Control.Handbrake = 5.0f;
			Data.Control.Clutch = -2.0f;
			Data.Control.Boost = 3.0f;
			Data.Control.Pitch = 7.0f;
			Data.Control.Roll = -7.0f;
			Data.Control.Yaw = 9.0f;
			Data.Control.Gear = 100;
			Data.Control.Flags = 0xFFFFFFFFu;
			Data.Control.QuantizationSteps = 1000000u;
			FCirrovaNetworkChannelValue C1;
			C1.ChannelId = 9;
			C1.Type = CirrovaNetworkChannelType::Float;
			C1.FloatValue = NaN;
			FCirrovaNetworkChannelValue C2;
			C2.ChannelId = 3;
			C2.Type = CirrovaNetworkChannelType::Bool;
			C2.IntValue = 5;
			FCirrovaNetworkChannelValue C3;
			C3.ChannelId = 3;
			C3.Type = CirrovaNetworkChannelType::Int;
			C3.IntValue = 11;
			FCirrovaNetworkChannelValue C4;
			C4.ChannelId = 5;
			C4.Type = 9;
			Data.Control.Channels = { C1, C2, C3, C4 };
			Data.Control.States = { C1, C2 };
			Data.ValidateData(nullptr);

			NET_TEST_CHECK(Ctx, Data.ProtocolVersion == FCirrovaNetworkLimits::ProtocolVersion);
			NET_TEST_NEAR(Ctx, Data.Control.Throttle, 1.0f, 1e-6f);
			NET_TEST_NEAR(Ctx, Data.Control.Steering, -1.0f, 1e-6f);
			NET_TEST_NEAR(Ctx, Data.Control.Brake, 0.0f, 1e-6f);
			NET_TEST_NEAR(Ctx, Data.Control.Handbrake, 1.0f, 1e-6f);
			NET_TEST_NEAR(Ctx, Data.Control.Clutch, 0.0f, 1e-6f);
			NET_TEST_NEAR(Ctx, Data.Control.Boost, 1.0f, 1e-6f);
			NET_TEST_NEAR(Ctx, Data.Control.Pitch, 1.0f, 1e-6f);
			NET_TEST_NEAR(Ctx, Data.Control.Roll, -1.0f, 1e-6f);
			NET_TEST_NEAR(Ctx, Data.Control.Yaw, 1.0f, 1e-6f);
			NET_TEST_CHECK(Ctx, Data.Control.Gear == FCirrovaNetworkLimits::MaxGear);
			NET_TEST_CHECK(Ctx, Data.Control.Flags == CirrovaNetworkControlFlags::KnownMask);
			NET_TEST_CHECK(Ctx, Data.Control.QuantizationSteps == FCirrovaNetworkLimits::MaxQuantizationSteps);
			NET_TEST_CHECK(Ctx, Data.Control.Channels.Num() == 2);
			NET_TEST_CHECK(Ctx, IsStrictlySortedChannels(Data.Control.Channels));
			if (Data.Control.Channels.Num() == 2)
			{
				NET_TEST_CHECK(Ctx, Data.Control.Channels[0].ChannelId == 3
					&& Data.Control.Channels[0].Type == CirrovaNetworkChannelType::Bool
					&& Data.Control.Channels[0].IntValue == 1);
				NET_TEST_CHECK(Ctx, Data.Control.Channels[1].ChannelId == 9
					&& Data.Control.Channels[1].Type == CirrovaNetworkChannelType::Float
					&& Data.Control.Channels[1].FloatValue == 0.0f);
			}
			NET_TEST_CHECK(Ctx, Data.Control.States.Num() == 2 && Data.Control.States[0].ChannelId == 3);
		}
		{
			FCirrovaNetworkInputs Data;
			Data.Control.Throttle = NaN;
			Data.Control.Steering = Inf;
			Data.Control.Brake = NaN;
			Data.Control.Gear = -100;
			Data.ValidateData(nullptr);
			NET_TEST_CHECK(Ctx, Data.Control.Throttle == 0.0f && Data.Control.Steering == 0.0f && Data.Control.Brake == 0.0f);
			NET_TEST_CHECK(Ctx, Data.Control.Gear == -FCirrovaNetworkLimits::MaxGear);
		}
		{
			FCirrovaNetworkInputs Many;
			Many.Control.Channels.Reserve(70);
			for (int32 Index = 0; Index < 70; ++Index)
			{
				FCirrovaNetworkChannelValue Value;
				Value.ChannelId = 1000u + static_cast<uint32>(Index);
				Value.Type = CirrovaNetworkChannelType::Int;
				Value.IntValue = Index;
				Many.Control.Channels.Add(Value);
			}
			Many.ValidateData(nullptr);
			NET_TEST_CHECK(Ctx, Many.Control.Channels.Num() == static_cast<int32>(FCirrovaNetworkLimits::MaxChannels));
			if (Many.Control.Channels.Num() == static_cast<int32>(FCirrovaNetworkLimits::MaxChannels))
			{
				NET_TEST_CHECK(Ctx, Many.Control.Channels[0].ChannelId == 1000u);
				NET_TEST_CHECK(Ctx, Many.Control.Channels.Last().ChannelId == 1063u);
			}
		}

		// 输入 InterpolateData
		{
			FCirrovaNetworkInputs MinData;
			FCirrovaNetworkInputs MaxData;
			MinData.LocalFrame = 0;
			MaxData.LocalFrame = 100;
			MinData.ProtocolVersion = 1;
			MaxData.ProtocolVersion = 2;
			MinData.Control.Throttle = 0.0f;
			MaxData.Control.Throttle = 1.0f;
			MinData.Control.Steering = -1.0f;
			MaxData.Control.Steering = 1.0f;
			MinData.Control.Brake = 0.2f;
			MaxData.Control.Brake = 0.6f;
			MinData.Control.Gear = 2;
			MaxData.Control.Gear = 4;
			MinData.Control.Flags = CirrovaNetworkControlFlags::KeepAwake;
			MaxData.Control.Flags = CirrovaNetworkControlFlags::ChangeUp;
			MinData.Control.QuantizationSteps = 10;
			MaxData.Control.QuantizationSteps = 20;
			MinData.Control.InputTimestamp = 100;
			MaxData.Control.InputTimestamp = 200;
			const uint32 IdA = CirrovaNetworkChannelId(FName(TEXT("Interp.A")));
			const uint32 IdB = CirrovaNetworkChannelId(FName(TEXT("Interp.B")));
			const uint32 IdC = CirrovaNetworkChannelId(FName(TEXT("Interp.C")));
			const uint32 IdD = CirrovaNetworkChannelId(FName(TEXT("Interp.D")));
			const uint32 IdE = CirrovaNetworkChannelId(FName(TEXT("Interp.E")));
			const uint32 IdF = CirrovaNetworkChannelId(FName(TEXT("Interp.F")));
			MinData.Control.Channels = {
				MakeFloatChannel(TEXT("Interp.A"), 0.0f),
				MakeIntChannel(TEXT("Interp.B"), 10),
				MakeVector2Channel(TEXT("Interp.C"), 0.0f, 0.0f),
				MakeBoolChannel(TEXT("Interp.D"), false),
				MakeFloatChannel(TEXT("Interp.E"), 5.0f)
			};
			MaxData.Control.Channels = {
				MakeFloatChannel(TEXT("Interp.A"), 10.0f),
				MakeIntChannel(TEXT("Interp.B"), 20),
				MakeVector2Channel(TEXT("Interp.C"), 10.0f, 20.0f),
				MakeBoolChannel(TEXT("Interp.D"), true),
				MakeFloatChannel(TEXT("Interp.F"), 7.0f)
			};
			SortChannelList(MinData.Control.Channels);
			SortChannelList(MaxData.Control.Channels);

			FCirrovaNetworkInputs Result;
			Result.LocalFrame = 25;
			Result.InterpolateData(MinData, MaxData);
			NET_TEST_NEAR(Ctx, Result.Control.Throttle, 0.25f, 1e-6f);
			NET_TEST_NEAR(Ctx, Result.Control.Steering, -0.5f, 1e-6f);
			NET_TEST_NEAR(Ctx, Result.Control.Brake, 0.3f, 1e-6f);
			NET_TEST_CHECK(Ctx, Result.Control.Gear == 2);
			NET_TEST_CHECK(Ctx, Result.Control.Flags == CirrovaNetworkControlFlags::KeepAwake);
			NET_TEST_CHECK(Ctx, Result.Control.QuantizationSteps == 10);
			NET_TEST_CHECK(Ctx, Result.Control.InputTimestamp == 200);
			NET_TEST_CHECK(Ctx, Result.ProtocolVersion == 2);
			NET_TEST_CHECK(Ctx, IsStrictlySortedChannels(Result.Control.Channels));
			NET_TEST_CHECK(Ctx, Result.Control.Channels.Num() == 5);
			FCirrovaNetworkChannelValue Value;
			NET_TEST_CHECK(Ctx, FindChannelById(Result.Control.Channels, IdA, Value)
				&& Value.Type == CirrovaNetworkChannelType::Float && FMath::IsNearlyEqual(Value.FloatValue, 2.5f, 1e-5f));
			NET_TEST_CHECK(Ctx, FindChannelById(Result.Control.Channels, IdB, Value) && Value.IntValue == 10);
			NET_TEST_CHECK(Ctx, FindChannelById(Result.Control.Channels, IdC, Value)
				&& FMath::IsNearlyEqual(Value.VecX, 2.5f, 1e-5f) && FMath::IsNearlyEqual(Value.VecY, 5.0f, 1e-5f));
			NET_TEST_CHECK(Ctx, FindChannelById(Result.Control.Channels, IdD, Value) && Value.IntValue == 0);
			NET_TEST_CHECK(Ctx, FindChannelById(Result.Control.Channels, IdE, Value) && FMath::IsNearlyEqual(Value.FloatValue, 5.0f, 1e-5f));
			FCirrovaNetworkChannelValue Unused;
			NET_TEST_CHECK(Ctx, !FindChannelById(Result.Control.Channels, IdF, Unused));

			Result.LocalFrame = 75;
			Result.InterpolateData(MinData, MaxData);
			NET_TEST_NEAR(Ctx, Result.Control.Throttle, 0.75f, 1e-6f);
			NET_TEST_NEAR(Ctx, Result.Control.Steering, 0.5f, 1e-6f);
			NET_TEST_NEAR(Ctx, Result.Control.Brake, 0.5f, 1e-6f);
			NET_TEST_CHECK(Ctx, Result.Control.Gear == 4);
			NET_TEST_CHECK(Ctx, Result.Control.Flags == CirrovaNetworkControlFlags::ChangeUp);
			NET_TEST_CHECK(Ctx, Result.Control.QuantizationSteps == 20);
			NET_TEST_CHECK(Ctx, Result.Control.InputTimestamp == 200);
			NET_TEST_CHECK(Ctx, Result.Control.Channels.Num() == 5);
			NET_TEST_CHECK(Ctx, FindChannelById(Result.Control.Channels, IdA, Value) && FMath::IsNearlyEqual(Value.FloatValue, 7.5f, 1e-5f));
			NET_TEST_CHECK(Ctx, FindChannelById(Result.Control.Channels, IdB, Value) && Value.IntValue == 20);
			NET_TEST_CHECK(Ctx, FindChannelById(Result.Control.Channels, IdC, Value)
				&& FMath::IsNearlyEqual(Value.VecX, 7.5f, 1e-5f) && FMath::IsNearlyEqual(Value.VecY, 15.0f, 1e-5f));
			NET_TEST_CHECK(Ctx, FindChannelById(Result.Control.Channels, IdD, Value) && Value.IntValue == 1);
			NET_TEST_CHECK(Ctx, FindChannelById(Result.Control.Channels, IdF, Value) && FMath::IsNearlyEqual(Value.FloatValue, 7.0f, 1e-5f));
			NET_TEST_CHECK(Ctx, !FindChannelById(Result.Control.Channels, IdE, Unused));

			MinData.LocalFrame = 0;
			MaxData.LocalFrame = 0;
			Result.LocalFrame = 0;
			Result.InterpolateData(MinData, MaxData);
			NET_TEST_CHECK(Ctx, Result.Control.Gear == 4);
			NET_TEST_CHECK(Ctx, FindChannelById(Result.Control.Channels, IdA, Value) && FMath::IsNearlyEqual(Value.FloatValue, 5.0f, 1e-5f));
		}

		// 输入 MergeData
		{
			FCirrovaNetworkInputs Newer = MakeTestInputs();
			FCirrovaNetworkInputs Older = MakeTestInputs();
			Newer.LocalFrame = 20;
			Older.LocalFrame = 19;
			Newer.Control.Throttle = 0.8f;
			Older.Control.Throttle = 0.2f;
			Newer.Control.Steering = 0.4f;
			Older.Control.Steering = -0.2f;
			Newer.Control.Gear = 3;
			Older.Control.Gear = 1;
			Newer.Control.Flags = CirrovaNetworkControlFlags::KeepAwake;
			Older.Control.Flags = CirrovaNetworkControlFlags::ReverseRequest | CirrovaNetworkControlFlags::ChangeUp;
			Newer.Control.InputTimestamp = 50;
			Older.Control.InputTimestamp = 80;
			Newer.Control.QuantizationSteps = 100;
			Older.Control.QuantizationSteps = 50;
			const uint32 IdA = CirrovaNetworkChannelId(FName(TEXT("Merge.A")));
			const uint32 IdB = CirrovaNetworkChannelId(FName(TEXT("Merge.B")));
			const uint32 IdC = CirrovaNetworkChannelId(FName(TEXT("Merge.C")));
			const uint32 IdD = CirrovaNetworkChannelId(FName(TEXT("Merge.D")));
			const uint32 IdE = CirrovaNetworkChannelId(FName(TEXT("Merge.E")));
			Newer.Control.Channels = {
				MakeFloatChannel(TEXT("Merge.A"), 1.0f),
				MakeIntChannel(TEXT("Merge.B"), 5),
				MakeBoolChannel(TEXT("Merge.C"), false),
				MakeIntChannel(TEXT("Merge.D"), 7)
			};
			Older.Control.Channels = {
				MakeFloatChannel(TEXT("Merge.A"), 3.0f),
				MakeIntChannel(TEXT("Merge.B"), 99),
				MakeBoolChannel(TEXT("Merge.C"), true),
				MakeIntChannel(TEXT("Merge.E"), 8)
			};
			SortChannelList(Newer.Control.Channels);
			SortChannelList(Older.Control.Channels);
			Newer.MergeData(Older);
			NET_TEST_NEAR(Ctx, Newer.Control.Throttle, 0.5f, 1e-6f);
			NET_TEST_NEAR(Ctx, Newer.Control.Steering, 0.1f, 1e-6f);
			NET_TEST_CHECK(Ctx, Newer.Control.Gear == 3);
			NET_TEST_CHECK(Ctx, Newer.Control.Flags == (CirrovaNetworkControlFlags::KeepAwake | CirrovaNetworkControlFlags::ReverseRequest | CirrovaNetworkControlFlags::ChangeUp));
			NET_TEST_CHECK(Ctx, Newer.Control.InputTimestamp == 80);
			NET_TEST_CHECK(Ctx, Newer.Control.QuantizationSteps == 100);
			NET_TEST_CHECK(Ctx, Newer.Control.Channels.Num() == 5);
			NET_TEST_CHECK(Ctx, IsStrictlySortedChannels(Newer.Control.Channels));
			FCirrovaNetworkChannelValue Value;
			NET_TEST_CHECK(Ctx, FindChannelById(Newer.Control.Channels, IdA, Value) && FMath::IsNearlyEqual(Value.FloatValue, 2.0f, 1e-5f));
			NET_TEST_CHECK(Ctx, FindChannelById(Newer.Control.Channels, IdB, Value) && Value.IntValue == 5);
			NET_TEST_CHECK(Ctx, FindChannelById(Newer.Control.Channels, IdC, Value) && Value.IntValue == 1);
			NET_TEST_CHECK(Ctx, FindChannelById(Newer.Control.Channels, IdD, Value) && Value.IntValue == 7);
			NET_TEST_CHECK(Ctx, FindChannelById(Newer.Control.Channels, IdE, Value) && Value.IntValue == 8);
		}

		// 输入 DecayData
		{
			FCirrovaNetworkInputs Data = MakeTestInputs();
			const uint32 IdFloat = CirrovaNetworkChannelId(FName(TEXT("Test.Float")));
			const uint32 IdInt = CirrovaNetworkChannelId(FName(TEXT("Test.Int")));
			const uint32 IdBool = CirrovaNetworkChannelId(FName(TEXT("Test.Bool")));
			const uint32 IdVec = CirrovaNetworkChannelId(FName(TEXT("Test.Vec2")));
			const uint32 OriginalFlags = Data.Control.Flags;
			Data.DecayData(0.75f);
			NET_TEST_NEAR(Ctx, Data.Control.Throttle, 0.75f * 0.25f, 1e-6f);
			NET_TEST_NEAR(Ctx, Data.Control.Steering, -0.25f * 0.25f, 1e-6f);
			NET_TEST_NEAR(Ctx, Data.Control.Brake, 0.1f * 0.25f, 1e-6f);
			NET_TEST_CHECK(Ctx, Data.Control.Gear == 3);
			NET_TEST_CHECK(Ctx, Data.Control.Flags == OriginalFlags);
			NET_TEST_CHECK(Ctx, Data.Control.InputTimestamp == 4242);
			FCirrovaNetworkChannelValue Value;
			NET_TEST_CHECK(Ctx, FindChannelById(Data.Control.Channels, IdFloat, Value) && FMath::IsNearlyEqual(Value.FloatValue, 1.25f * 0.25f, 1e-6f));
			NET_TEST_CHECK(Ctx, FindChannelById(Data.Control.Channels, IdVec, Value)
				&& FMath::IsNearlyEqual(Value.VecX, 2.5f * 0.25f, 1e-6f) && FMath::IsNearlyEqual(Value.VecY, -3.5f * 0.25f, 1e-6f));
			NET_TEST_CHECK(Ctx, FindChannelById(Data.Control.Channels, IdInt, Value) && Value.IntValue == -77);
			NET_TEST_CHECK(Ctx, FindChannelById(Data.Control.Channels, IdBool, Value) && Value.IntValue == 1);

			const FCirrovaNetworkInputs BeforeNoDecay = Data;
			Data.DecayData(-3.0f);
			NET_TEST_CHECK(Ctx, InputsPayloadEqualExact(Data, BeforeNoDecay));

			Data.DecayData(2.0f);
			NET_TEST_CHECK(Ctx, Data.Control.Throttle == 0.0f && Data.Control.Steering == 0.0f && Data.Control.Brake == 0.0f);
			NET_TEST_CHECK(Ctx, FindChannelById(Data.Control.Channels, IdFloat, Value) && Value.FloatValue == 0.0f);
			NET_TEST_CHECK(Ctx, FindChannelById(Data.Control.Channels, IdVec, Value) && Value.VecX == 0.0f && Value.VecY == 0.0f);
			NET_TEST_CHECK(Ctx, FindChannelById(Data.Control.Channels, IdInt, Value) && Value.IntValue == -77);
			NET_TEST_CHECK(Ctx, FindChannelById(Data.Control.Channels, IdBool, Value) && Value.IntValue == 1);

			FCirrovaNetworkInputs NaNData = MakeTestInputs();
			const FCirrovaNetworkInputs NaNBefore = NaNData;
			NaNData.DecayData(NaN);
			NET_TEST_CHECK(Ctx, InputsPayloadEqualExact(NaNData, NaNBefore));
		}

		// 输入 CompareData
		{
			FCirrovaNetworkInputs A = MakeTestInputs();
			FCirrovaNetworkInputs B = A;
			NET_TEST_CHECK(Ctx, A.CompareData(B));
			B.Control.Throttle += 5e-4f;
			NET_TEST_CHECK(Ctx, A.CompareData(B));
			B.Control.Throttle = A.Control.Throttle + 2e-3f;
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			B.Control.Gear += 1;
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			B.Control.Flags ^= CirrovaNetworkControlFlags::KeepAwake;
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			B.Control.InputTimestamp += 1;
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			B.ProtocolVersion += 1;
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			const uint32 FloatId = CirrovaNetworkChannelId(FName(TEXT("Test.Float")));
			const uint32 IntId = CirrovaNetworkChannelId(FName(TEXT("Test.Int")));
			const uint32 BoolId = CirrovaNetworkChannelId(FName(TEXT("Test.Bool")));
			for (FCirrovaNetworkChannelValue& Value : B.Control.Channels)
			{
				if (Value.ChannelId == FloatId)
				{
					Value.FloatValue += 5e-4f;
				}
			}
			NET_TEST_CHECK(Ctx, A.CompareData(B));
			for (FCirrovaNetworkChannelValue& Value : B.Control.Channels)
			{
				if (Value.ChannelId == FloatId)
				{
					Value.FloatValue = 1.25f + 2e-3f;
				}
			}
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			for (FCirrovaNetworkChannelValue& Value : B.Control.Channels)
			{
				if (Value.ChannelId == IntId)
				{
					Value.IntValue += 1;
				}
			}
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			for (FCirrovaNetworkChannelValue& Value : B.Control.Channels)
			{
				if (Value.ChannelId == BoolId)
				{
					Value.IntValue = 0;
				}
			}
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			B.Control.Channels.Pop();
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			B.Control.Channels.Swap(0, 1);
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			FCirrovaNetworkState WrongType;
			NET_TEST_CHECK(Ctx, !A.CompareData(WrongType));
		}

		// 状态 ValidateData
		{
			FCirrovaNetworkState Data;
			Data.ProtocolVersion = 99;
			Data.LayoutHash = 0xAABBCCDDu;
			const TArray<float> V1 = { 1.0f, 2.0f };
			FCirrovaNetworkStateRecord R1 = CirrovaMakeNetworkStateRecord(TEXT("Val.B"), TEXT("T"), 1, MakeArrayView(V1));
			FCirrovaNetworkStateRecord R2 = CirrovaMakeNetworkStateRecord(TEXT("Val.A"), TEXT("T"), 1, MakeArrayView(V1));
			FCirrovaNetworkStateRecord R3 = R2;
			R3.Values[0] = 9.0f;
			R3.Values[1] = 9.0f;
			FCirrovaNetworkStateRecord R4 = CirrovaMakeNetworkStateRecord(TEXT("Val.D"), TEXT("T"), 1, MakeArrayView(V1));
			R4.FieldCount = 20;
			R4.Values[0] = NaN;
			R4.Values[1] = -Inf;
			R4.Values[2] = 5.0f;
			FCirrovaNetworkStateRecord R5 = CirrovaMakeNetworkStateRecord(TEXT("Val.C"), TEXT("T"), 1, MakeArrayView(V1));
			R5.FieldCount = 1;
			R5.Values[0] = 7.0f;
			R5.Values[5] = 99.0f;
			Data.Records = { R1, R2, R3, R4, R5 };
			Data.ValidateData(nullptr);
			NET_TEST_CHECK(Ctx, Data.ProtocolVersion == FCirrovaNetworkLimits::ProtocolVersion);
			NET_TEST_CHECK(Ctx, Data.LayoutHash == 0xAABBCCDDu);
			NET_TEST_CHECK(Ctx, Data.Records.Num() == 4);
			NET_TEST_CHECK(Ctx, IsStrictlySortedStateRecords(Data.Records));
			FCirrovaNetworkStateRecord Found;
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Data, CirrovaNetworkStableKeyHash(TEXT("Val.A")), Found)
				&& Found.FieldCount == 2 && Found.Values[0] == 1.0f && Found.Values[1] == 2.0f);
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Data, CirrovaNetworkStableKeyHash(TEXT("Val.B")), Found)
				&& Found.FieldCount == 2 && Found.Values[0] == 1.0f && Found.Values[1] == 2.0f);
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Data, CirrovaNetworkStableKeyHash(TEXT("Val.D")), Found)
				&& Found.FieldCount == static_cast<uint8>(FCirrovaNetworkLimits::MaxValuesPerUnit)
				&& Found.Values[0] == 0.0f && Found.Values[1] == 0.0f && Found.Values[2] == 5.0f);
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Data, CirrovaNetworkStableKeyHash(TEXT("Val.C")), Found)
				&& Found.FieldCount == 1 && Found.Values[0] == 7.0f && Found.Values[5] == 0.0f);
		}
		{
			FCirrovaNetworkState Many;
			Many.Records.Reserve(70);
			for (int32 Index = 0; Index < 70; ++Index)
			{
				FCirrovaNetworkStateRecord Record;
				Record.KeyHash = 1000u + static_cast<uint32>(Index);
				Record.TypeHash = 1;
				Record.Version = 1;
				Record.FieldCount = 1;
				Record.Values[0] = static_cast<float>(Index);
				Many.Records.Add(Record);
			}
			Many.ValidateData(nullptr);
			NET_TEST_CHECK(Ctx, Many.Records.Num() == static_cast<int32>(FCirrovaNetworkLimits::MaxUnits));
			if (Many.Records.Num() == static_cast<int32>(FCirrovaNetworkLimits::MaxUnits))
			{
				NET_TEST_CHECK(Ctx, Many.Records[0].KeyHash == 1000u && Many.Records.Last().KeyHash == 1063u);
			}
		}

		// 状态 InterpolateData
		{
			FCirrovaNetworkState MinData;
			FCirrovaNetworkState MaxData;
			MinData.LocalFrame = 0;
			MaxData.LocalFrame = 100;
			MinData.ProtocolVersion = 1;
			MaxData.ProtocolVersion = 2;
			MinData.LayoutHash = 111;
			MaxData.LayoutHash = 222;
			FCirrovaNetworkStateRecord K1Min;
			K1Min.KeyHash = 10;
			K1Min.TypeHash = 100;
			K1Min.Version = 1;
			K1Min.FieldCount = 2;
			K1Min.Values[0] = 0.5f;
			K1Min.Values[1] = 2.25f;
			FCirrovaNetworkStateRecord K1Max = K1Min;
			K1Max.Values[0] = 10.5f;
			K1Max.Values[1] = 6.25f;
			FCirrovaNetworkStateRecord K2Min;
			K2Min.KeyHash = 20;
			K2Min.TypeHash = 200;
			K2Min.Version = 1;
			K2Min.FieldCount = 2;
			K2Min.Values[0] = 1.0f;
			K2Min.Values[1] = 5.0f;
			FCirrovaNetworkStateRecord K2Max = K2Min;
			K2Max.Values[0] = 4.0f;
			K2Max.Values[1] = 8.0f;
			FCirrovaNetworkStateRecord K3Min;
			K3Min.KeyHash = 30;
			K3Min.TypeHash = 300;
			K3Min.Version = 1;
			K3Min.FieldCount = 1;
			K3Min.Values[0] = 3.5f;
			FCirrovaNetworkStateRecord K4Max;
			K4Max.KeyHash = 40;
			K4Max.TypeHash = 400;
			K4Max.Version = 1;
			K4Max.FieldCount = 1;
			K4Max.Values[0] = 4.5f;
			FCirrovaNetworkStateRecord K5Min;
			K5Min.KeyHash = 50;
			K5Min.TypeHash = 500;
			K5Min.Version = 1;
			K5Min.FieldCount = 1;
			K5Min.Values[0] = 1.5f;
			FCirrovaNetworkStateRecord K5Max = K5Min;
			K5Max.TypeHash = 501;
			K5Max.Values[0] = 2.5f;
			MinData.Records = { K1Min, K2Min, K3Min, K5Min };
			MaxData.Records = { K1Max, K2Max, K4Max, K5Max };

			FCirrovaNetworkState Result;
			Result.LocalFrame = 25;
			Result.InterpolateData(MinData, MaxData);
			NET_TEST_CHECK(Ctx, Result.ProtocolVersion == 2);
			NET_TEST_CHECK(Ctx, Result.LayoutHash == 111);
			NET_TEST_CHECK(Ctx, Result.Records.Num() == 4);
			NET_TEST_CHECK(Ctx, IsStrictlySortedStateRecords(Result.Records));
			FCirrovaNetworkStateRecord Found;
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Result, 10, Found) && Found.FieldCount == 2
				&& FMath::IsNearlyEqual(Found.Values[0], 3.0f, 1e-5f) && FMath::IsNearlyEqual(Found.Values[1], 3.25f, 1e-5f));
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Result, 20, Found)
				&& Found.Values[0] == 1.0f && Found.Values[1] == 5.0f);
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Result, 30, Found) && Found.Values[0] == 3.5f);
			NET_TEST_CHECK(Ctx, !CirrovaFindNetworkStateRecord(Result, 40, Found));
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Result, 50, Found) && Found.TypeHash == 500 && Found.Values[0] == 1.5f);

			Result.LocalFrame = 75;
			Result.InterpolateData(MinData, MaxData);
			NET_TEST_CHECK(Ctx, Result.LayoutHash == 222);
			NET_TEST_CHECK(Ctx, Result.Records.Num() == 4);
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Result, 10, Found)
				&& FMath::IsNearlyEqual(Found.Values[0], 8.0f, 1e-5f) && FMath::IsNearlyEqual(Found.Values[1], 5.25f, 1e-5f));
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Result, 20, Found)
				&& Found.Values[0] == 4.0f && Found.Values[1] == 8.0f);
			NET_TEST_CHECK(Ctx, !CirrovaFindNetworkStateRecord(Result, 30, Found));
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Result, 40, Found) && Found.Values[0] == 4.5f);
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Result, 50, Found) && Found.TypeHash == 501 && Found.Values[0] == 2.5f);
		}

		// 状态 MergeData
		{
			FCirrovaNetworkState Newer = MakeTestState();
			FCirrovaNetworkState Older = MakeTestState();
			Newer.LayoutHash = 0x11112222u;
			Older.LayoutHash = 0x33334444u;
			Newer.ProtocolVersion = 1;
			Older.ProtocolVersion = 3;
			const uint32 GearboxKey = CirrovaNetworkStableKeyHash(TEXT("Gearbox.Main"));
			const uint32 EngineKey = CirrovaNetworkStableKeyHash(TEXT("Engine.Crank.Shaft"));
			const uint32 ClutchKey = CirrovaNetworkStableKeyHash(TEXT("Clutch.Main"));
			const uint32 WheelKey = CirrovaNetworkStableKeyHash(TEXT("Wheel.1.Runtime"));
			for (FCirrovaNetworkStateRecord& Record : Newer.Records)
			{
				if (Record.KeyHash == GearboxKey)
				{
					Record.Values[0] = 4.0f;
				}
			}
			for (FCirrovaNetworkStateRecord& Record : Older.Records)
			{
				if (Record.KeyHash == GearboxKey)
				{
					Record.Values[0] = 1.0f;
				}
			}
			Newer.Records.RemoveAll([EngineKey](const FCirrovaNetworkStateRecord& Record)
			{
				return Record.KeyHash == EngineKey;
			});
			const TArray<float> ClutchValues = { 0.8f, -2.0f };
			CirrovaSetNetworkStateRecord(Older, CirrovaMakeNetworkStateRecord(TEXT("Clutch.Main"), TEXT("ClutchState"), 1, MakeArrayView(ClutchValues)));
			Newer.MergeData(Older);
			NET_TEST_CHECK(Ctx, Newer.ProtocolVersion == 1);
			NET_TEST_CHECK(Ctx, Newer.LayoutHash == 0x11112222u);
			NET_TEST_CHECK(Ctx, Newer.Records.Num() == 4);
			NET_TEST_CHECK(Ctx, IsStrictlySortedStateRecords(Newer.Records));
			FCirrovaNetworkStateRecord Found;
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Newer, GearboxKey, Found) && Found.Values[0] == 4.0f);
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Newer, EngineKey, Found) && Found.Values[0] == 12.5f);
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Newer, ClutchKey, Found)
				&& Found.TypeHash == CirrovaNetworkTypeHash(TEXT("ClutchState")) && Found.FieldCount == 2
				&& Found.Values[0] == 0.8f && Found.Values[1] == -2.0f);
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Newer, WheelKey, Found) && Found.FieldCount == 5);
		}

		// 状态 DecayData / CompareData
		{
			FCirrovaNetworkState Data = MakeTestState();
			const FCirrovaNetworkState Before = Data;
			Data.DecayData(0.5f);
			NET_TEST_CHECK(Ctx, StatesPayloadEqualExact(Data, Before));

			FCirrovaNetworkState A = MakeTestState();
			FCirrovaNetworkState B = A;
			NET_TEST_CHECK(Ctx, A.CompareData(B));
			B.Records[0].Values[0] += 5e-4f;
			NET_TEST_CHECK(Ctx, A.CompareData(B));
			B.Records[0].Values[0] = A.Records[0].Values[0] + 2e-3f;
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			B.Records[0].TypeHash += 1;
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			B.Records[0].Version = 2;
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			B.Records[0].KeyHash += 1;
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			B.Records.Pop();
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			B.LayoutHash ^= 1u;
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			B = A;
			B.ProtocolVersion += 1;
			NET_TEST_CHECK(Ctx, !A.CompareData(B));
			FCirrovaNetworkInputs WrongType;
			NET_TEST_CHECK(Ctx, !A.CompareData(WrongType));
		}

		// 状态记录辅助函数
		{
			TArray<float> ManyValues;
			for (int32 Index = 0; Index < 20; ++Index)
			{
				ManyValues.Add(static_cast<float>(Index + 1));
			}
			ManyValues[2] = NaN;
			const FCirrovaNetworkStateRecord Record = CirrovaMakeNetworkStateRecord(
				TEXT("Gearbox.Main"),
				TEXT("GearboxState"),
				1,
				MakeArrayView(ManyValues));
			NET_TEST_CHECK(Ctx, Record.KeyHash == CirrovaNetworkStableKeyHash(TEXT("Gearbox.Main")));
			NET_TEST_CHECK(Ctx, Record.TypeHash == CirrovaNetworkTypeHash(TEXT("GearboxState")));
			NET_TEST_CHECK(Ctx, Record.Version == 1 && Record.FieldCount == 16);
			NET_TEST_CHECK(Ctx, Record.Values[0] == 1.0f && Record.Values[2] == 0.0f && Record.Values[15] == 16.0f);

			const TArray<float> FewValues = { 3.0f };
			const FCirrovaNetworkStateRecord Small = CirrovaMakeNetworkStateRecord(
				TEXT("Wheel.1.Runtime"), TEXT("WheelRuntime"), 1, MakeArrayView(FewValues));
			NET_TEST_CHECK(Ctx, Small.FieldCount == 1 && Small.Values[0] == 3.0f && Small.Values[1] == 0.0f && Small.Values[15] == 0.0f);

			FCirrovaNetworkState State;
			FCirrovaNetworkStateRecord R30;
			R30.KeyHash = 30;
			R30.TypeHash = 1;
			R30.Version = 1;
			R30.FieldCount = 1;
			R30.Values[0] = 30.0f;
			FCirrovaNetworkStateRecord R10 = R30;
			R10.KeyHash = 10;
			R10.Values[0] = 10.0f;
			FCirrovaNetworkStateRecord R20 = R30;
			R20.KeyHash = 20;
			R20.Values[0] = 20.0f;
			CirrovaSetNetworkStateRecord(State, R30);
			CirrovaSetNetworkStateRecord(State, R10);
			CirrovaSetNetworkStateRecord(State, R20);
			NET_TEST_CHECK(Ctx, State.Records.Num() == 3);
			if (State.Records.Num() == 3)
			{
				NET_TEST_CHECK(Ctx, State.Records[0].KeyHash == 10 && State.Records[1].KeyHash == 20 && State.Records[2].KeyHash == 30);
			}
			FCirrovaNetworkStateRecord R20B = R20;
			R20B.Values[0] = 25.0f;
			R20B.TypeHash = 2;
			CirrovaSetNetworkStateRecord(State, R20B);
			NET_TEST_CHECK(Ctx, State.Records.Num() == 3 && State.Records[1].KeyHash == 20
				&& State.Records[1].TypeHash == 2 && State.Records[1].Values[0] == 25.0f);
			FCirrovaNetworkStateRecord Found;
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(State, 30, Found) && Found.Values[0] == 30.0f);
			NET_TEST_CHECK(Ctx, !CirrovaFindNetworkStateRecord(State, 99, Found));

			FCirrovaNetworkStateRecord Dirty = R30;
			Dirty.KeyHash = 40;
			Dirty.FieldCount = 20;
			Dirty.Values[0] = NaN;
			Dirty.Values[1] = 5.0f;
			Dirty.Values[2] = 7.0f;
			CirrovaSetNetworkStateRecord(State, Dirty);
			FCirrovaNetworkStateRecord Unused = R30;
			Unused.KeyHash = 41;
			Unused.FieldCount = 1;
			Unused.Values[5] = 9.0f;
			CirrovaSetNetworkStateRecord(State, Unused);
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(State, 40, Found)
				&& Found.FieldCount == 16 && Found.Values[0] == 0.0f && Found.Values[1] == 5.0f && Found.Values[2] == 7.0f);
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(State, 41, Found)
				&& Found.FieldCount == 1 && Found.Values[0] == 30.0f && Found.Values[5] == 0.0f);
			NET_TEST_CHECK(Ctx, IsStrictlySortedStateRecords(State.Records));

			FCirrovaNetworkState Full;
			for (int32 Index = 0; Index < 70; ++Index)
			{
				FCirrovaNetworkStateRecord FullRecord;
				FullRecord.KeyHash = 1000u + static_cast<uint32>(Index);
				FullRecord.TypeHash = 1;
				FullRecord.Version = 1;
				FullRecord.FieldCount = 1;
				FullRecord.Values[0] = static_cast<float>(Index);
				CirrovaSetNetworkStateRecord(Full, FullRecord);
			}
			NET_TEST_CHECK(Ctx, Full.Records.Num() == static_cast<int32>(FCirrovaNetworkLimits::MaxUnits));
			NET_TEST_CHECK(Ctx, IsStrictlySortedStateRecords(Full.Records));
			FCirrovaNetworkStateRecord Overflow = R30;
			Overflow.KeyHash = 5000;
			CirrovaSetNetworkStateRecord(Full, Overflow);
			NET_TEST_CHECK(Ctx, Full.Records.Num() == static_cast<int32>(FCirrovaNetworkLimits::MaxUnits));
			NET_TEST_CHECK(Ctx, !CirrovaFindNetworkStateRecord(Full, 5000, Found));
			FCirrovaNetworkStateRecord Replace = R10;
			Replace.KeyHash = 1000;
			Replace.Values[0] = 99.0f;
			CirrovaSetNetworkStateRecord(Full, Replace);
			NET_TEST_CHECK(Ctx, Full.Records.Num() == static_cast<int32>(FCirrovaNetworkLimits::MaxUnits));
			NET_TEST_CHECK(Ctx, CirrovaFindNetworkStateRecord(Full, 1000, Found) && Found.Values[0] == 99.0f);
		}

		// 桥与注册表
		{
			const TSharedPtr<FCirrovaNetworkBridge> Bridge = MakeShared<FCirrovaNetworkBridge>();
			NET_TEST_CHECK(Ctx, Bridge.IsValid());
			NET_TEST_CHECK(Ctx, !Bridge->bHasLatestLocalInput && !Bridge->bHasAppliedNetworkInput
				&& !Bridge->bHasCurrentState && !Bridge->bHasAppliedNetworkState);
			NET_TEST_CHECK(Ctx, !Bridge->bLocallyControlled.load() && !Bridge->bResimming.load()
				&& Bridge->PendingStateApplyRevision.load() == 0
				&& Bridge->SerializationRejectedCount.load() == 0
				&& Bridge->ApplyFailedCount.load() == 0);
			const UActorComponent* FakeOwner = reinterpret_cast<const UActorComponent*>(static_cast<UPTRINT>(0x1000));
			RegisterCirrovaNetworkBridge(FakeOwner, Bridge);
			NET_TEST_CHECK(Ctx, FindCirrovaNetworkBridge(FakeOwner).Get() == Bridge.Get());
			UnregisterCirrovaNetworkBridge(FakeOwner);
			NET_TEST_CHECK(Ctx, !FindCirrovaNetworkBridge(FakeOwner).IsValid());

			FCirrovaNetworkInputs Inputs;
			Inputs.Control.Throttle = 0.5f;
			Inputs.BuildData(nullptr);
			NET_TEST_CHECK(Ctx, Inputs.Control.Throttle == 0.0f && Inputs.Control.Gear == 1
				&& Inputs.Control.Flags == CirrovaNetworkControlFlags::EngineEnabled);
			Inputs.ApplyData(nullptr);
			FCirrovaNetworkState State;
			State.BuildData(nullptr);
			NET_TEST_CHECK(Ctx, State.Records.Num() == 0 && State.LayoutHash == 0);
			State.ApplyData(nullptr);
			RegisterCirrovaNetworkBridge(nullptr, Bridge);
			NET_TEST_CHECK(Ctx, !FindCirrovaNetworkBridge(nullptr).IsValid());
		}
	}

	FCirrovaNetworkSelfTestResult RunSerializationSelfTests()
	{
		FSelfTestContext Ctx;
		TestNetworkSerialization(Ctx);
		return MoveTemp(Ctx.Result);
	}

	FCirrovaNetworkSelfTestResult RunSemanticsSelfTests()
	{
		FSelfTestContext Ctx;
		TestNetworkSemantics(Ctx);
		return MoveTemp(Ctx.Result);
	}
}

FCirrovaNetworkSelfTestResult RunCirrovaNetworkSerializationSelfTests()
{
	return CirrovaNetworkPrivate::RunSerializationSelfTests();
}

FCirrovaNetworkSelfTestResult RunCirrovaNetworkSemanticsSelfTests()
{
	return CirrovaNetworkPrivate::RunSemanticsSelfTests();
}

#undef NET_TEST_CHECK
#undef NET_TEST_NEAR
