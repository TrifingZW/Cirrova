#include "CirrovaTestScenarios.h"

#include "CirrovaNetworkPhysics.h"
#include "Containers/ArrayView.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"

#include <limits>

namespace CirrovaNetworkScenarioPrivate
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

	void SortChannels(TArray<FCirrovaNetworkChannelValue>& Channels)
	{
		Channels.Sort([](const FCirrovaNetworkChannelValue& A, const FCirrovaNetworkChannelValue& B)
		{
			return A.ChannelId < B.ChannelId;
		});
	}

	bool IsStrictlySortedChannels(const TArray<FCirrovaNetworkChannelValue>& Channels)
	{
		for (int32 Index = 1; Index < Channels.Num(); ++Index)
		{
			if (Channels[Index].ChannelId <= Channels[Index - 1].ChannelId)
			{
				return false;
			}
		}
		return true;
	}

	bool IsStrictlySortedRecords(const TArray<FCirrovaNetworkStateRecord>& Records)
	{
		for (int32 Index = 1; Index < Records.Num(); ++Index)
		{
			if (Records[Index].KeyHash <= Records[Index - 1].KeyHash)
			{
				return false;
			}
		}
		return true;
	}

	FCirrovaNetworkStateRecord MakeRawRecord(const uint32 KeyHash, const float Value, const uint8 FieldCount = 1)
	{
		FCirrovaNetworkStateRecord Record;
		Record.KeyHash = KeyHash;
		Record.TypeHash = 1;
		Record.Version = FCirrovaNetworkLimits::StateRecordVersion;
		Record.FieldCount = FieldCount;
		Record.Values[0] = Value;
		return Record;
	}

	bool RoundtripInputs(const FCirrovaNetworkInputs& Source, FCirrovaNetworkInputs& Loaded)
	{
		TArray<uint8> Bytes;
		FMemoryWriter Writer(Bytes);
		FCirrovaNetworkInputs Copy = Source;
		Copy.ClearImplementationComponent();
		Copy.ClearDeltaSourceData();
		bool bSaveSuccess = false;
		Copy.NetSerialize(Writer, nullptr, bSaveSuccess);
		if (!bSaveSuccess)
		{
			return false;
		}
		FMemoryReader Reader(Bytes);
		bool bLoadSuccess = false;
		Loaded.NetSerialize(Reader, nullptr, bLoadSuccess);
		return bLoadSuccess;
	}

	bool RoundtripState(const FCirrovaNetworkState& Source, FCirrovaNetworkState& Loaded)
	{
		TArray<uint8> Bytes;
		FMemoryWriter Writer(Bytes);
		FCirrovaNetworkState Copy = Source;
		Copy.ClearImplementationComponent();
		Copy.ClearDeltaSourceData();
		bool bSaveSuccess = false;
		Copy.NetSerialize(Writer, nullptr, bSaveSuccess);
		if (!bSaveSuccess)
		{
			return false;
		}
		FMemoryReader Reader(Bytes);
		bool bLoadSuccess = false;
		Loaded.NetSerialize(Reader, nullptr, bLoadSuccess);
		return bLoadSuccess;
	}

	bool FindChannel(const TArray<FCirrovaNetworkChannelValue>& Channels, const uint32 ChannelId, FCirrovaNetworkChannelValue& OutValue)
	{
		for (const FCirrovaNetworkChannelValue& Value : Channels)
		{
			if (Value.ChannelId == ChannelId)
			{
				OutValue = Value;
				return true;
			}
		}
		return false;
	}

	/** T67：复用纯自检（序列化/fuzz/语义）。 */
	class FT67NetworkScenario final : public FCirrovaTestScenario
	{
	public:
		FT67NetworkScenario() : FCirrovaTestScenario(TEXT("T67"), 10.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness&) override {}

		void OnTick(FCirrovaTestHarness&, const float) override
		{
			if (bRan)
			{
				return;
			}
			bRan = true;
			const FCirrovaNetworkSelfTestResult Serialization = RunCirrovaNetworkSerializationSelfTests();
			const FCirrovaNetworkSelfTestResult Semantics = RunCirrovaNetworkSemanticsSelfTests();
			for (const FString& Failure : Serialization.Failures)
			{
				AddFailure(Failure);
			}
			for (const FString& Failure : Semantics.Failures)
			{
				AddFailure(Failure);
			}
			const int32 TotalChecks = Serialization.Checks + Semantics.Checks;
			AddMetric(TEXT("Checks"), TotalChecks);
			AddMetric(TEXT("Failures"), Serialization.Failures.Num() + Semantics.Failures.Num());
			Complete(FString::Printf(TEXT("网络序列化/语义/fuzz 自检 %d 项"), TotalChecks));
		}

	private:
		bool bRan = false;
	};

	/** T80：网络数据函数语义与状态记录字段覆盖/辅助函数。 */
	class FT80NetworkScenario final : public FCirrovaTestScenario
	{
	public:
		FT80NetworkScenario() : FCirrovaTestScenario(TEXT("T80"), 10.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness&) override {}

		void OnTick(FCirrovaTestHarness&, const float) override
		{
			if (bRan)
			{
				return;
			}
			bRan = true;
			RunChecks();
			AddPayloadSizeMetrics();
			AddMetric(TEXT("Checks"), Checks);
			AddMetric(TEXT("Failures"), Failures);
			Complete(FString::Printf(TEXT("网络数据语义/记录覆盖 %d 项检查"), Checks));
		}

	private:
		void Check(const bool bCondition, const FString& FailureReason)
		{
			++Checks;
			if (!bCondition)
			{
				++Failures;
				AddFailure(FailureReason);
			}
		}

		void CheckFloat(const float Actual, const float Expected, const float Tolerance, const TCHAR* Label)
		{
			++Checks;
			if (!FMath::IsFinite(Actual) || !FMath::IsFinite(Expected) || FMath::Abs(Actual - Expected) > Tolerance)
			{
				++Failures;
				AddFailure(FString::Printf(TEXT("%s：%.6f 与期望 %.6f 不符"), Label, Actual, Expected));
			}
		}

		TArray<FCirrovaNetworkChannelValue> MakeTestChannels()
		{
			TArray<FCirrovaNetworkChannelValue> Channels = {
				MakeBoolChannel(TEXT("T80.Bool"), true),
				MakeIntChannel(TEXT("T80.Int"), 7),
				MakeFloatChannel(TEXT("T80.Float"), 1.5f),
				MakeVector2Channel(TEXT("T80.Vec2"), 1.0f, 2.0f)
			};
			SortChannels(Channels);
			return Channels;
		}

		FCirrovaNetworkInputs MakeTestInputs()
		{
			FCirrovaNetworkInputs Inputs;
			Inputs.ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
			Inputs.Control.Throttle = 0.5f;
			Inputs.Control.Steering = 0.25f;
			Inputs.Control.Gear = 2;
			Inputs.Control.Flags = CirrovaNetworkControlFlags::KeepAwake | CirrovaNetworkControlFlags::EngineEnabled;
			Inputs.Control.InputTimestamp = 10;
			Inputs.Control.Channels = MakeTestChannels();
			return Inputs;
		}

		void TestValidateData()
		{
			FCirrovaNetworkInputs Input;
			Input.ProtocolVersion = 42;
			Input.Control.Throttle = -0.5f;
			Input.Control.Steering = 2.0f;
			Input.Control.Brake = 5.0f;
			Input.Control.Handbrake = -2.0f;
			Input.Control.Clutch = 1.5f;
			Input.Control.Boost = -1.0f;
			Input.Control.Pitch = -4.0f;
			Input.Control.Roll = 4.0f;
			Input.Control.Yaw = -3.0f;
			Input.Control.Gear = 20;
			Input.Control.Flags = 0xFFFFFFFFu;
			Input.Control.QuantizationSteps = 1000000u;

			FCirrovaNetworkChannelValue FloatNaN;
			FloatNaN.ChannelId = 20;
			FloatNaN.Type = CirrovaNetworkChannelType::Float;
			FloatNaN.FloatValue = std::numeric_limits<float>::quiet_NaN();
			FCirrovaNetworkChannelValue BoolWeird;
			BoolWeird.ChannelId = 10;
			BoolWeird.Type = CirrovaNetworkChannelType::Bool;
			BoolWeird.IntValue = 7;
			FCirrovaNetworkChannelValue Duplicate = BoolWeird;
			Duplicate.Type = CirrovaNetworkChannelType::Int;
			Duplicate.IntValue = 4;
			FCirrovaNetworkChannelValue InvalidType;
			InvalidType.ChannelId = 30;
			InvalidType.Type = 8;
			FCirrovaNetworkChannelValue IntValue;
			IntValue.ChannelId = 5;
			IntValue.Type = CirrovaNetworkChannelType::Int;
			IntValue.IntValue = -9;
			Input.Control.Channels = { FloatNaN, BoolWeird, Duplicate, InvalidType, IntValue };

			Input.ValidateData(nullptr);
			Check(Input.ProtocolVersion == FCirrovaNetworkLimits::ProtocolVersion, TEXT("ValidateData 应恢复协议版本"));
			CheckFloat(Input.Control.Throttle, 0.0f, 1e-6f, TEXT("Throttle 下钳"));
			CheckFloat(Input.Control.Steering, 1.0f, 1e-6f, TEXT("Steering 上钳"));
			CheckFloat(Input.Control.Brake, 1.0f, 1e-6f, TEXT("Brake 上钳"));
			CheckFloat(Input.Control.Handbrake, 0.0f, 1e-6f, TEXT("Handbrake 下钳"));
			CheckFloat(Input.Control.Clutch, 1.0f, 1e-6f, TEXT("Clutch 上钳"));
			CheckFloat(Input.Control.Boost, 0.0f, 1e-6f, TEXT("Boost 下钳"));
			CheckFloat(Input.Control.Pitch, -1.0f, 1e-6f, TEXT("Pitch 下钳"));
			CheckFloat(Input.Control.Roll, 1.0f, 1e-6f, TEXT("Roll 上钳"));
			CheckFloat(Input.Control.Yaw, -1.0f, 1e-6f, TEXT("Yaw 下钳"));
			Check(Input.Control.Gear == FCirrovaNetworkLimits::MaxGear, TEXT("ValidateData 应钳制 Gear 到 MaxGear"));
			Check(Input.Control.Flags == CirrovaNetworkControlFlags::KnownMask, TEXT("ValidateData 应清除未知 Flags 位"));
			Check(Input.Control.QuantizationSteps == FCirrovaNetworkLimits::MaxQuantizationSteps, TEXT("ValidateData 应钳制 QuantizationSteps"));
			Check(Input.Control.Channels.Num() == 3, TEXT("ValidateData 应清洗/去重/排序通道"));
			Check(IsStrictlySortedChannels(Input.Control.Channels), TEXT("ValidateData 输出通道应严格升序"));
			if (Input.Control.Channels.Num() == 3)
			{
				Check(Input.Control.Channels[0].ChannelId == 5 && Input.Control.Channels[0].IntValue == -9, TEXT("通道 id=5 应保留"));
				Check(Input.Control.Channels[1].ChannelId == 10 && Input.Control.Channels[1].Type == CirrovaNetworkChannelType::Bool
					&& Input.Control.Channels[1].IntValue == 1, TEXT("重复 id=10 保留先出现的布尔并归一化"));
				Check(Input.Control.Channels[2].ChannelId == 20 && Input.Control.Channels[2].Type == CirrovaNetworkChannelType::Float
					&& Input.Control.Channels[2].FloatValue == 0.0f, TEXT("NaN 浮点通道应归零"));
			}

			Input.Control.Throttle = std::numeric_limits<float>::quiet_NaN();
			Input.Control.Steering = std::numeric_limits<float>::infinity();
			Input.Control.Gear = -100;
			Input.ValidateData(nullptr);
			Check(Input.Control.Throttle == 0.0f && Input.Control.Steering == 0.0f, TEXT("ValidateData 应清洗非有限控制值"));
			Check(Input.Control.Gear == -FCirrovaNetworkLimits::MaxGear, TEXT("ValidateData 应钳制负 Gear"));

			FCirrovaNetworkState State;
			State.ProtocolVersion = 7;
			State.LayoutHash = 0x1234u;
			FCirrovaNetworkStateRecord NaNRecord = MakeRawRecord(10, std::numeric_limits<float>::quiet_NaN());
			FCirrovaNetworkStateRecord DuplicateRecord = MakeRawRecord(10, 4.0f);
			FCirrovaNetworkStateRecord LargeRecord = MakeRawRecord(20, 1.0f, 25);
			LargeRecord.Values[1] = std::numeric_limits<float>::infinity();
			LargeRecord.Values[2] = 2.0f;
			FCirrovaNetworkStateRecord LowRecord = MakeRawRecord(30, 3.0f);
			State.Records = { LowRecord, LargeRecord, NaNRecord, DuplicateRecord };
			State.ValidateData(nullptr);
			Check(State.ProtocolVersion == FCirrovaNetworkLimits::ProtocolVersion, TEXT("State ValidateData 应恢复协议版本"));
			Check(State.LayoutHash == 0x1234u, TEXT("State ValidateData 不应改变 LayoutHash"));
			Check(State.Records.Num() == 3 && IsStrictlySortedRecords(State.Records), TEXT("State ValidateData 应排序去重"));
			FCirrovaNetworkStateRecord Found;
			Check(CirrovaFindNetworkStateRecord(State, 10, Found) && Found.FieldCount == 1 && Found.Values[0] == 0.0f,
				TEXT("State ValidateData 重复记录保留先出现项并清洗 NaN"));
			Check(CirrovaFindNetworkStateRecord(State, 20, Found) && Found.FieldCount == 16
				&& Found.Values[0] == 1.0f && Found.Values[1] == 0.0f && Found.Values[2] == 2.0f,
				TEXT("State ValidateData 应钳制 FieldCount 并清洗非有限值"));
			Check(CirrovaFindNetworkStateRecord(State, 30, Found) && Found.Values[0] == 3.0f, TEXT("State ValidateData 保留合法记录"));
		}

		void TestCompareData()
		{
			FCirrovaNetworkInputs A = MakeTestInputs();
			FCirrovaNetworkInputs B = A;
			Check(A.CompareData(B), TEXT("Input CompareData 相同数据应返回 true"));
			B.Control.Throttle = A.Control.Throttle + 5e-4f;
			Check(A.CompareData(B), TEXT("Input CompareData 容差内连续量应返回 true"));
			B.Control.Throttle = A.Control.Throttle + 2e-3f;
			Check(!A.CompareData(B), TEXT("Input CompareData 超容差应返回 false"));
			B = A;
			B.Control.Gear += 1;
			Check(!A.CompareData(B), TEXT("Input CompareData 离散 Gear 精确比较"));
			B = A;
			B.Control.Flags ^= CirrovaNetworkControlFlags::KeepAwake;
			Check(!A.CompareData(B), TEXT("Input CompareData Flags 精确比较"));
			B = A;
			B.Control.InputTimestamp += 1;
			Check(!A.CompareData(B), TEXT("Input CompareData InputTimestamp 精确比较"));
			B = A;
			B.ProtocolVersion += 1;
			Check(!A.CompareData(B), TEXT("Input CompareData 协议版本不同应返回 false"));

			const uint32 FloatId = CirrovaNetworkChannelId(FName(TEXT("T80.Float")));
			const uint32 IntId = CirrovaNetworkChannelId(FName(TEXT("T80.Int")));
			const uint32 BoolId = CirrovaNetworkChannelId(FName(TEXT("T80.Bool")));
			const uint32 VecId = CirrovaNetworkChannelId(FName(TEXT("T80.Vec2")));
			B = A;
			for (FCirrovaNetworkChannelValue& Value : B.Control.Channels)
			{
				if (Value.ChannelId == FloatId) { Value.FloatValue += 5e-4f; }
			}
			Check(A.CompareData(B), TEXT("Input CompareData 通道浮点容差内应返回 true"));
			for (FCirrovaNetworkChannelValue& Value : B.Control.Channels)
			{
				if (Value.ChannelId == FloatId) { Value.FloatValue = 1.5f + 2e-3f; }
			}
			Check(!A.CompareData(B), TEXT("Input CompareData 通道浮点超容差应返回 false"));
			B = A;
			for (FCirrovaNetworkChannelValue& Value : B.Control.Channels)
			{
				if (Value.ChannelId == IntId) { Value.IntValue += 1; }
			}
			Check(!A.CompareData(B), TEXT("Input CompareData 整数通道精确比较"));
			B = A;
			for (FCirrovaNetworkChannelValue& Value : B.Control.Channels)
			{
				if (Value.ChannelId == BoolId) { Value.IntValue = 0; }
			}
			Check(!A.CompareData(B), TEXT("Input CompareData 布尔通道精确比较"));
			B = A;
			for (FCirrovaNetworkChannelValue& Value : B.Control.Channels)
			{
				if (Value.ChannelId == VecId) { Value.VecX += 5e-4f; }
			}
			Check(A.CompareData(B), TEXT("Input CompareData 向量通道容差内应返回 true"));
			B = A;
			for (FCirrovaNetworkChannelValue& Value : B.Control.Channels)
			{
				if (Value.ChannelId == VecId) { Value.VecY += 2e-3f; }
			}
			Check(!A.CompareData(B), TEXT("Input CompareData 向量通道超容差应返回 false"));
			B = A;
			B.Control.Channels.Pop();
			Check(!A.CompareData(B), TEXT("Input CompareData 通道数量不同应返回 false"));
			B = A;
			B.Control.Channels.Swap(0, 1);
			Check(!A.CompareData(B), TEXT("Input CompareData 通道顺序不同应返回 false"));

			FCirrovaNetworkState SA;
			SA.ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
			SA.LayoutHash = 0x55u;
			SA.Records = { MakeRawRecord(1, 1.5f, 2), MakeRawRecord(2, 2.5f, 1) };
			FCirrovaNetworkState SB = SA;
			Check(SA.CompareData(SB), TEXT("State CompareData 相同数据应返回 true"));
			SB.Records[0].Values[0] = 1.5f + 5e-4f;
			Check(SA.CompareData(SB), TEXT("State CompareData 字段容差内应返回 true"));
			SB.Records[0].Values[0] = 1.5f + 2e-3f;
			Check(!SA.CompareData(SB), TEXT("State CompareData 字段超容差应返回 false"));
			SB = SA;
			SB.Records[0].TypeHash += 1;
			Check(!SA.CompareData(SB), TEXT("State CompareData TypeHash 不同应返回 false"));
			SB = SA;
			SB.LayoutHash ^= 1u;
			Check(!SA.CompareData(SB), TEXT("State CompareData LayoutHash 不同应返回 false"));
			SB = SA;
			SB.ProtocolVersion += 1;
			Check(!SA.CompareData(SB), TEXT("State CompareData 协议版本不同应返回 false"));
			SB = SA;
			SB.Records.Pop();
			Check(!SA.CompareData(SB), TEXT("State CompareData 记录数量不同应返回 false"));
		}

		void TestDecayData()
		{
			FCirrovaNetworkInputs Data;
			Data.Control.Throttle = 0.8f;
			Data.Control.Steering = -0.4f;
			Data.Control.Brake = 0.2f;
			Data.Control.Handbrake = 0.4f;
			Data.Control.Clutch = 0.6f;
			Data.Control.Boost = 0.5f;
			Data.Control.Pitch = 0.3f;
			Data.Control.Roll = -0.2f;
			Data.Control.Yaw = 0.1f;
			Data.Control.Gear = 2;
			Data.Control.Flags = CirrovaNetworkControlFlags::KeepAwake | CirrovaNetworkControlFlags::EngineEnabled;
			Data.Control.InputTimestamp = 55;
			Data.Control.Channels = {
				MakeFloatChannel(TEXT("T80.Decay.Float"), 2.0f),
				MakeVector2Channel(TEXT("T80.Decay.Vec2"), 4.0f, -2.0f),
				MakeIntChannel(TEXT("T80.Decay.Int"), 9),
				MakeBoolChannel(TEXT("T80.Decay.Bool"), true)
			};
			SortChannels(Data.Control.Channels);

			const FCirrovaNetworkInputs BeforeNegative = Data;
			Data.DecayData(-1.0f);
			Check(Data.Control.Throttle == BeforeNegative.Control.Throttle, TEXT("DecayData 负衰减量视为不衰减"));
			Data.DecayData(std::numeric_limits<float>::quiet_NaN());
			Check(Data.Control.Throttle == BeforeNegative.Control.Throttle, TEXT("DecayData NaN 衰减量视为不衰减"));

			FCirrovaNetworkInputs Decayed = MakeTestInputs();
			Decayed.Control.Throttle = 0.8f;
			Decayed.Control.Steering = -0.4f;
			Decayed.Control.Gear = 2;
			Decayed.Control.InputTimestamp = 55;
			Decayed.DecayData(0.25f);
			CheckFloat(Decayed.Control.Throttle, 0.6f, 1e-6f, TEXT("DecayData Throttle"));
			CheckFloat(Decayed.Control.Steering, -0.3f, 1e-6f, TEXT("DecayData Steering"));
			Check(Decayed.Control.Gear == 2, TEXT("DecayData 离散 Gear 不衰减"));
			Check(Decayed.Control.InputTimestamp == 55, TEXT("DecayData 时间戳不变"));
			FCirrovaNetworkChannelValue Value;
			Check(FindChannel(Decayed.Control.Channels, CirrovaNetworkChannelId(FName(TEXT("T80.Float"))), Value)
				&& FMath::IsNearlyEqual(Value.FloatValue, 1.5f * 0.75f, 1e-5f), TEXT("DecayData 浮点通道衰减"));
			Check(FindChannel(Decayed.Control.Channels, CirrovaNetworkChannelId(FName(TEXT("T80.Vec2"))), Value)
				&& FMath::IsNearlyEqual(Value.VecX, 1.0f * 0.75f, 1e-5f)
				&& FMath::IsNearlyEqual(Value.VecY, 2.0f * 0.75f, 1e-5f), TEXT("DecayData 向量通道衰减"));
			Check(FindChannel(Decayed.Control.Channels, CirrovaNetworkChannelId(FName(TEXT("T80.Int"))), Value)
				&& Value.IntValue == 7, TEXT("DecayData 整数通道不衰减"));
			Check(FindChannel(Decayed.Control.Channels, CirrovaNetworkChannelId(FName(TEXT("T80.Bool"))), Value)
				&& Value.IntValue == 1, TEXT("DecayData 布尔通道不衰减"));

			Decayed.DecayData(2.0f);
			Check(Decayed.Control.Throttle == 0.0f && Decayed.Control.Steering == 0.0f, TEXT("DecayData 衰减量 >=1 归零连续控制"));
			Check(FindChannel(Decayed.Control.Channels, CirrovaNetworkChannelId(FName(TEXT("T80.Float"))), Value)
				&& Value.FloatValue == 0.0f, TEXT("DecayData 衰减量 >=1 归零浮点通道"));

			FCirrovaNetworkState State;
			State.Records = { MakeRawRecord(1, 4.0f) };
			const FCirrovaNetworkState StateBefore = State;
			State.DecayData(0.5f);
			Check(State.Records.Num() == 1 && State.Records[0].Values[0] == 4.0f && State.Records[0].KeyHash == 1,
				TEXT("State DecayData 不衰减"));
		}

		void TestMergeData()
		{
			FCirrovaNetworkInputs Newer;
			FCirrovaNetworkInputs Older;
			Newer.Control.Throttle = 0.6f;
			Older.Control.Throttle = 0.2f;
			Newer.Control.Steering = -0.1f;
			Older.Control.Steering = 0.5f;
			Newer.Control.Brake = 0.4f;
			Older.Control.Brake = 0.0f;
			Newer.Control.Gear = 3;
			Older.Control.Gear = 1;
			Newer.Control.Flags = CirrovaNetworkControlFlags::KeepAwake;
			Older.Control.Flags = CirrovaNetworkControlFlags::ReverseRequest | CirrovaNetworkControlFlags::NeutralReset;
			Newer.Control.InputTimestamp = 30;
			Older.Control.InputTimestamp = 90;
			Newer.Control.QuantizationSteps = 20;
			Older.Control.QuantizationSteps = 10;
			Newer.Control.Channels = {
				MakeFloatChannel(TEXT("T80.Merge.FloatA"), 2.0f),
				MakeIntChannel(TEXT("T80.Merge.IntB"), 5),
				MakeBoolChannel(TEXT("T80.Merge.BoolC"), false),
				MakeIntChannel(TEXT("T80.Merge.IntD"), 9)
			};
			Older.Control.Channels = {
				MakeFloatChannel(TEXT("T80.Merge.FloatA"), 4.0f),
				MakeIntChannel(TEXT("T80.Merge.IntB"), 99),
				MakeBoolChannel(TEXT("T80.Merge.BoolC"), true),
				MakeFloatChannel(TEXT("T80.Merge.FloatE"), 6.0f)
			};
			SortChannels(Newer.Control.Channels);
			SortChannels(Older.Control.Channels);
			Newer.MergeData(Older);
			CheckFloat(Newer.Control.Throttle, 0.4f, 1e-6f, TEXT("MergeData 连续量平均 Throttle"));
			CheckFloat(Newer.Control.Steering, 0.2f, 1e-6f, TEXT("MergeData 连续量平均 Steering"));
			CheckFloat(Newer.Control.Brake, 0.2f, 1e-6f, TEXT("MergeData 连续量平均 Brake"));
			Check(Newer.Control.Gear == 3, TEXT("MergeData 离散 Gear 保留较新"));
			Check(Newer.Control.Flags == (CirrovaNetworkControlFlags::KeepAwake | CirrovaNetworkControlFlags::ReverseRequest | CirrovaNetworkControlFlags::NeutralReset),
				TEXT("MergeData Flags OR"));
			Check(Newer.Control.InputTimestamp == 90, TEXT("MergeData InputTimestamp 取最大"));
			Check(Newer.Control.QuantizationSteps == 20, TEXT("MergeData QuantizationSteps 保留较新"));
			Check(Newer.Control.Channels.Num() == 5 && IsStrictlySortedChannels(Newer.Control.Channels),
				TEXT("MergeData 通道并集应有序"));
			FCirrovaNetworkChannelValue Value;
			Check(FindChannel(Newer.Control.Channels, CirrovaNetworkChannelId(FName(TEXT("T80.Merge.FloatA"))), Value)
				&& FMath::IsNearlyEqual(Value.FloatValue, 3.0f, 1e-5f), TEXT("MergeData 匹配浮点通道取平均"));
			Check(FindChannel(Newer.Control.Channels, CirrovaNetworkChannelId(FName(TEXT("T80.Merge.IntB"))), Value)
				&& Value.IntValue == 5, TEXT("MergeData 匹配整数通道保留较新"));
			Check(FindChannel(Newer.Control.Channels, CirrovaNetworkChannelId(FName(TEXT("T80.Merge.BoolC"))), Value)
				&& Value.IntValue == 1, TEXT("MergeData 匹配布尔通道 OR"));
			Check(FindChannel(Newer.Control.Channels, CirrovaNetworkChannelId(FName(TEXT("T80.Merge.FloatE"))), Value)
				&& FMath::IsNearlyEqual(Value.FloatValue, 6.0f, 1e-5f), TEXT("MergeData 仅旧帧通道保留"));

			FCirrovaNetworkState StateNewer;
			StateNewer.ProtocolVersion = 1;
			StateNewer.LayoutHash = 111;
			StateNewer.Records = { MakeRawRecord(20, 2.0f), MakeRawRecord(30, 3.0f) };
			FCirrovaNetworkState StateOlder;
			StateOlder.ProtocolVersion = 3;
			StateOlder.LayoutHash = 222;
			StateOlder.Records = { MakeRawRecord(10, 1.0f), MakeRawRecord(20, 9.5f), MakeRawRecord(40, 4.0f) };
			StateNewer.MergeData(StateOlder);
			Check(StateNewer.ProtocolVersion == 1 && StateNewer.LayoutHash == 111, TEXT("State MergeData 元数据保留较新"));
			Check(StateNewer.Records.Num() == 4 && IsStrictlySortedRecords(StateNewer.Records), TEXT("State MergeData 记录并集有序"));
			FCirrovaNetworkStateRecord Record;
			Check(CirrovaFindNetworkStateRecord(StateNewer, 20, Record) && Record.Values[0] == 2.0f, TEXT("State MergeData 同键较新胜出"));
			Check(CirrovaFindNetworkStateRecord(StateNewer, 10, Record) && Record.Values[0] == 1.0f, TEXT("State MergeData 仅旧帧记录保留"));
			Check(CirrovaFindNetworkStateRecord(StateNewer, 40, Record) && Record.Values[0] == 4.0f, TEXT("State MergeData 仅旧帧记录保留 2"));
		}

		void TestRecordCoverage()
		{
			FCirrovaNetworkState State;
			State.ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
			State.LayoutHash = 0x00440001u;
			State.ServerFrame = 8;

			auto AddRecord = [&State](const TCHAR* Key, const TCHAR* Type, const TArray<float>& Values)
			{
				CirrovaSetNetworkStateRecord(State, CirrovaMakeNetworkStateRecord(Key, Type, FCirrovaNetworkLimits::StateRecordVersion, MakeArrayView(Values)));
			};

			const TArray<float> RotationA = { 10.5f };
			const TArray<float> RotationB = { -3.25f };
			const TArray<float> Clutch = { 0.75f, -2.5f };
			const TArray<float> Gearbox = { 3.0f, 4.0f, 0.15f, 2.0f, 0.0f, 2.0f, 1.0f, 0.0f, 1.0f };
			const TArray<float> Wheel1 = { 1.25f, -0.1f, -0.1f, 0.2f, 1.0f };
			const TArray<float> Wheel2 = { 2.5f, -0.2f, -0.15f, 0.0f, 0.0f };
			const TArray<float> PrimeMover = { 1.0f, 1.0f, 0.0f, 120.5f, 0.0f };
			TArray<float> Module;
			for (int32 Index = 0; Index < 16; ++Index)
			{
				Module.Add(static_cast<float>(Index) + 0.5f);
			}
			const TArray<float> EventBaseline = { 0.0f, 1.0f, 0.0f, 1.0f };

			AddRecord(TEXT("Engine.Crank.Shaft"), TEXT("RotationPort"), RotationA);
			AddRecord(TEXT("Motor.Output.Shaft"), TEXT("RotationPort"), RotationB);
			AddRecord(TEXT("Clutch.Main"), TEXT("ClutchState"), Clutch);
			AddRecord(TEXT("Gearbox.Main"), TEXT("GearboxState"), Gearbox);
			AddRecord(TEXT("Wheel.1.Runtime"), TEXT("WheelRuntime"), Wheel1);
			AddRecord(TEXT("Wheel.2.Runtime"), TEXT("WheelRuntime"), Wheel2);
			AddRecord(TEXT("PrimeMover.Main"), TEXT("PrimeMoverState"), PrimeMover);
			AddRecord(TEXT("Module.Propeller.1"), TEXT("ModuleState"), Module);
			AddRecord(TEXT("Runtime.EventBaseline"), TEXT("EventBaseline"), EventBaseline);

			Check(State.Records.Num() == 9 && IsStrictlySortedRecords(State.Records), TEXT("记录覆盖应写入 9 条有序记录"));

			struct FExpectedRecord
			{
				const TCHAR* Key;
				const TCHAR* Type;
				const TArray<float>* Values;
			};
			const FExpectedRecord Expected[] = {
				{ TEXT("Engine.Crank.Shaft"), TEXT("RotationPort"), &RotationA },
				{ TEXT("Motor.Output.Shaft"), TEXT("RotationPort"), &RotationB },
				{ TEXT("Clutch.Main"), TEXT("ClutchState"), &Clutch },
				{ TEXT("Gearbox.Main"), TEXT("GearboxState"), &Gearbox },
				{ TEXT("Wheel.1.Runtime"), TEXT("WheelRuntime"), &Wheel1 },
				{ TEXT("Wheel.2.Runtime"), TEXT("WheelRuntime"), &Wheel2 },
				{ TEXT("PrimeMover.Main"), TEXT("PrimeMoverState"), &PrimeMover },
				{ TEXT("Module.Propeller.1"), TEXT("ModuleState"), &Module },
				{ TEXT("Runtime.EventBaseline"), TEXT("EventBaseline"), &EventBaseline }
			};
			for (const FExpectedRecord& Entry : Expected)
			{
				FCirrovaNetworkStateRecord Found;
				const bool bFound = CirrovaFindNetworkStateRecord(State, CirrovaNetworkStableKeyHash(Entry.Key), Found);
				Check(bFound, FString::Printf(TEXT("应可按键找到记录 %s"), Entry.Key));
				if (!bFound)
				{
					continue;
				}
				Check(Found.TypeHash == CirrovaNetworkTypeHash(Entry.Type), FString::Printf(TEXT("记录 %s TypeHash 应为 %s"), Entry.Key, Entry.Type));
				Check(Found.Version == FCirrovaNetworkLimits::StateRecordVersion, FString::Printf(TEXT("记录 %s 版本应为当前"), Entry.Key));
				Check(Found.FieldCount == Entry.Values->Num(), FString::Printf(TEXT("记录 %s FieldCount 不符"), Entry.Key));
				const int32 FieldCount = FMath::Min(static_cast<int32>(Found.FieldCount), Entry.Values->Num());
				for (int32 FieldIndex = 0; FieldIndex < FieldCount; ++FieldIndex)
				{
					Check(Found.Values[FieldIndex] == (*Entry.Values)[FieldIndex], FString::Printf(TEXT("记录 %s 字段 %d 值不符"), Entry.Key, FieldIndex));
				}
			}

			FCirrovaNetworkState Loaded;
			Check(RoundtripState(State, Loaded), TEXT("覆盖状态应可完整 NetSerialize 往返"));
			Check(Loaded.ProtocolVersion == State.ProtocolVersion && Loaded.LayoutHash == State.LayoutHash, TEXT("覆盖状态往返元数据一致"));
			Check(Loaded.Records.Num() == State.Records.Num() && IsStrictlySortedRecords(Loaded.Records), TEXT("覆盖状态往返记录数量/顺序一致"));
			Check(State.CompareData(Loaded), TEXT("覆盖状态往返 CompareData 应为 true"));
			for (const FExpectedRecord& Entry : Expected)
			{
				FCirrovaNetworkStateRecord Found;
				const bool bFound = CirrovaFindNetworkStateRecord(Loaded, CirrovaNetworkStableKeyHash(Entry.Key), Found);
				Check(bFound && Found.FieldCount == Entry.Values->Num(), FString::Printf(TEXT("往返后记录 %s 完整"), Entry.Key));
			}

			// 辅助函数：裁剪 16 字段、清零未使用槽、排序唯一、替换、上限
			TArray<float> Overflow;
			for (int32 Index = 0; Index < 20; ++Index)
			{
				Overflow.Add(static_cast<float>(Index + 1));
			}
			const FCirrovaNetworkStateRecord Clamped = CirrovaMakeNetworkStateRecord(
				TEXT("T80.Overflow"), TEXT("OverflowType"), 1, MakeArrayView(Overflow));
			Check(Clamped.FieldCount == 16 && Clamped.Values[15] == 16.0f, TEXT("MakeNetworkStateRecord 应裁剪到 16 字段"));

			FCirrovaNetworkState HelperState;
			FCirrovaNetworkStateRecord Small = MakeRawRecord(501, 5.0f);
			Small.FieldCount = 1;
			Small.Values[4] = 77.0f;
			CirrovaSetNetworkStateRecord(HelperState, Small);
			FCirrovaNetworkStateRecord SmallStored;
			Check(CirrovaFindNetworkStateRecord(HelperState, 501, SmallStored) && SmallStored.FieldCount == 1 && SmallStored.Values[4] == 0.0f,
				TEXT("SetNetworkStateRecord 应清零未使用槽"));

			FCirrovaNetworkStateRecord Raw = MakeRawRecord(500, 1.0f);
			Raw.FieldCount = 20;
			Raw.Values[0] = 1.0f;
			Raw.Values[15] = 9.0f;
			CirrovaSetNetworkStateRecord(HelperState, Raw);
			FCirrovaNetworkStateRecord Stored;
			Check(CirrovaFindNetworkStateRecord(HelperState, 500, Stored) && Stored.FieldCount == 16 && Stored.Values[15] == 9.0f,
				TEXT("SetNetworkStateRecord 应钳制 FieldCount 并保留有效槽"));

			FCirrovaNetworkStateRecord Replacement = MakeRawRecord(500, 3.0f);
			CirrovaSetNetworkStateRecord(HelperState, Replacement);
			Check(HelperState.Records.Num() == 2 && CirrovaFindNetworkStateRecord(HelperState, 500, Stored) && Stored.Values[0] == 3.0f,
				TEXT("SetNetworkStateRecord 应替换同键记录"));

			// 通道辅助与失败计数
			const FCirrovaNetworkChannelValue FloatNet = MakeFloatChannel(TEXT("T80.Helper.Float"), 2.5f);
			FName OutName = NAME_None;
			FCirrovaChannelValue OutInput;
			Check(CirrovaNetworkChannelValueToInput(FloatNet, OutName, OutInput)
				&& OutName == FName(TEXT("T80.Helper.Float"))
				&& OutInput.Type == ECirrovaChannelType::Float && OutInput.FloatValue == 2.5f,
				TEXT("通道反向转换应解析名称与浮点值"));
			ECirrovaChannelType OutType = ECirrovaChannelType::Float;
			Check(CirrovaNetworkChannelValueToInput(MakeBoolChannel(TEXT("T80.Helper.Bool"), true), OutType, OutInput)
				&& OutType == ECirrovaChannelType::Bool && OutInput.BoolValue,
				TEXT("通道反向转换布尔值"));
			Check(CirrovaNetworkStableKeyHash(TEXT("foobar")) == 0xBF9CF968u && CirrovaNetworkChannelId(FName(TEXT("foobar"))) == 0xBF9CF968u,
				TEXT("FNV-1a 32 哈希稳定"));

			CirrovaNetworkResetSerializeRejectedCount();
			const TArray<uint8> EmptyBytes;
			{
				FMemoryReader Reader(EmptyBytes);
				FCirrovaNetworkInputs Target;
				bool bSuccess = true;
				Target.NetSerialize(Reader, nullptr, bSuccess);
				Check(!bSuccess && Reader.IsError(), TEXT("空负载读取应失败并置错误"));
			}
			Check(CirrovaNetworkGetSerializeRejectedCount() == 1, TEXT("序列化失败计数应累加"));
		}

		void RunChecks()
		{
			TestValidateData();
			TestCompareData();
			TestDecayData();
			TestMergeData();
			TestRecordCoverage();
		}

		int32 SerializeInputsSize(FCirrovaNetworkInputs& Data, FCirrovaNetworkInputs* DeltaSource)
		{
			Data.ClearImplementationComponent();
			if (DeltaSource) { Data.SetDeltaSourceData(DeltaSource); }
			else { Data.ClearDeltaSourceData(); }
			TArray<uint8> Bytes;
			FMemoryWriter Writer(Bytes);
			bool bSuccess = false;
			Data.NetSerialize(Writer, nullptr, bSuccess);
			Data.ClearDeltaSourceData();
			Data.ClearImplementationComponent();
			return bSuccess ? Bytes.Num() : -1;
		}

		int32 SerializeStateSize(FCirrovaNetworkState& Data, FCirrovaNetworkState* DeltaSource)
		{
			Data.ClearImplementationComponent();
			if (DeltaSource) { Data.SetDeltaSourceData(DeltaSource); }
			else { Data.ClearDeltaSourceData(); }
			TArray<uint8> Bytes;
			FMemoryWriter Writer(Bytes);
			bool bSuccess = false;
			Data.NetSerialize(Writer, nullptr, bSuccess);
			Data.ClearDeltaSourceData();
			Data.ClearImplementationComponent();
			return bSuccess ? Bytes.Num() : -1;
		}

		void AddPayloadSizeMetrics()
		{
			FCirrovaNetworkInputs BaseInput = MakeTestInputs();
			FCirrovaNetworkInputs NextInput = BaseInput;
			NextInput.Control.Throttle = 0.625f;
			NextInput.Control.Steering = -0.125f;
			NextInput.Control.InputTimestamp = 11;
			const int32 InputFull = SerializeInputsSize(BaseInput, nullptr);
			const int32 InputDelta = SerializeInputsSize(NextInput, &BaseInput);

			FCirrovaNetworkState StateA;
			StateA.ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
			StateA.LayoutHash = 0x12345678u;
			auto AddRecord = [&StateA](const TCHAR* Key, const TCHAR* Type, std::initializer_list<float> Values)
			{
				TArray<float> Array(Values);
				CirrovaSetNetworkStateRecord(
					StateA,
					CirrovaMakeNetworkStateRecord(Key, Type, FCirrovaNetworkLimits::StateRecordVersion, Array)
				);
			};
			AddRecord(TEXT("Gearbox.Main"), TEXT("Cirrova.Gearbox"), { 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f });
			AddRecord(TEXT("PrimeMover.Main"), TEXT("Cirrova.PrimeMover"), { 1.0f, 0.0f, 0.0f, 120.0f, 0.0f });
			AddRecord(TEXT("Wheel.0.Runtime"), TEXT("Cirrova.WheelRuntime"), { 12.5f, 0.1f, 0.1f, 1.0f, 0.0f });
			AddRecord(TEXT("Engine.Main.Shaft"), TEXT("Cirrova.RotationalPort"), { 95.0f });
			AddRecord(TEXT("Wheel.0.Shaft"), TEXT("Cirrova.RotationalPort"), { 22.5f });
			FCirrovaNetworkState StateB = StateA;
			if (StateB.Records.Num() > 0) { StateB.Records[0].Values[0] = 2.0f; }
			const int32 StateFull = SerializeStateSize(StateA, nullptr);
			const int32 StateDelta = SerializeStateSize(StateB, &StateA);

			AddMetric(TEXT("input_full_bytes"), InputFull);
			AddMetric(TEXT("input_delta_bytes"), InputDelta);
			AddMetric(TEXT("state_full_bytes"), StateFull);
			AddMetric(TEXT("state_delta_bytes"), StateDelta);
			Check(InputFull > 0 && InputDelta > 0 && InputDelta < InputFull, TEXT("输入序列化大小有效且 delta 小于完整包"));
			Check(StateFull > 0 && StateDelta > 0 && StateDelta < StateFull, TEXT("状态序列化大小有效且 delta 小于完整包"));
		}

		bool bRan = false;
		int32 Checks = 0;
		int32 Failures = 0;
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateNetworkScenario(const FString& Name)
{
	if (Name == TEXT("T67"))
	{
		return MakeUnique<CirrovaNetworkScenarioPrivate::FT67NetworkScenario>();
	}
	if (Name == TEXT("T80"))
	{
		return MakeUnique<CirrovaNetworkScenarioPrivate::FT80NetworkScenario>();
	}
	return nullptr;
}
