#include "CirrovaVehicleSettings.h"

#include "CirrovaVehicleComponent.h"
#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

struct FCirrovaSettingsAccess
{
	static float GetChassisMassKg(const UCirrovaVehicleComponent& Vehicle)
	{
		return Vehicle.ResolveSettingsChassisMassKg();
	}

	static const TArray<TSharedPtr<ICirrovaVehicleStepHook>>& GetStepHooks(const UCirrovaVehicleComponent& Vehicle)
	{
		return Vehicle.StepHooks;
	}
};

namespace
{
	constexpr uint32 CirrovaSettingsMagicValue = 0x52494346u; // 'FCIR'（小端字节 46 43 49 52）
	constexpr uint16 CirrovaSettingsSchemaVersionValue = 7;

	constexpr uint16 CirrovaSettingsVehicleFieldChassisMass = 1;
	constexpr uint16 CirrovaSettingsVehicleFieldWheelCount = 2;
	constexpr uint16 CirrovaSettingsVehicleFieldTorqueCurve = 3;
	constexpr uint16 CirrovaSettingsVehicleFieldBrakingCurve = 4;
	constexpr uint16 CirrovaSettingsVehicleFieldSteeringCurve = 5;
	constexpr uint16 CirrovaSettingsVehicleFieldOverrideGravity = 6;
	constexpr uint16 CirrovaSettingsVehicleFieldGravityOverride = 7;
	constexpr uint16 CirrovaSettingsVehicleFieldMaxSlopeAngle = 8;
	constexpr uint16 CirrovaSettingsVehicleFieldCylinderConvexFraction = 9;
	constexpr uint16 CirrovaSettingsVehicleFieldCylinderConvexSides = 10;
	constexpr uint16 CirrovaSettingsVehicleFieldFrictionCombine = 11;
	constexpr uint16 CirrovaSettingsVehicleFieldTwoBodyTire = 12;
	constexpr uint16 CirrovaSettingsVehicleFieldSleepGating = 13;
	constexpr uint16 CirrovaSettingsVehicleFieldSleepWheelOmega = 14;
	constexpr uint16 CirrovaSettingsVehicleFieldImplicitIsland = 15;
	constexpr uint16 CirrovaSettingsVehicleFieldClutchReleaseTime = 16;
	constexpr uint16 CirrovaSettingsVehicleFieldShiftLatencyTime = 17;
	constexpr uint16 CirrovaSettingsVehicleFieldShiftGates = 18;
	constexpr uint16 CirrovaSettingsVehicleFieldShiftSlipThreshold = 19;
	constexpr uint16 CirrovaSettingsVehicleFieldEngineAngularDamping = 20;
	constexpr uint16 CirrovaSettingsVehicleFieldAxleCount = 21;
	constexpr uint16 CirrovaSettingsVehicleFieldActiveProbeInterval = 22;
	constexpr uint16 CirrovaSettingsVehicleFieldInactiveProbeInterval = 23;
	constexpr uint16 CirrovaSettingsVehicleFieldPredictionMaxAgeSteps = 24;
	constexpr uint16 CirrovaSettingsVehicleFieldLeanEnabled = 25;
	constexpr uint16 CirrovaSettingsVehicleFieldLeanControllerEnabled = 26;
	constexpr uint16 CirrovaSettingsVehicleFieldLeanMaxAngleDeg = 27;
	constexpr uint16 CirrovaSettingsVehicleFieldLeanSpringConstant = 28;
	constexpr uint16 CirrovaSettingsVehicleFieldLeanSpringDamping = 29;
	constexpr uint16 CirrovaSettingsVehicleFieldLeanIntegrationCoefficient = 30;
	constexpr uint16 CirrovaSettingsVehicleFieldLeanIntegrationDecay = 31;
	constexpr uint16 CirrovaSettingsVehicleFieldLeanSmoothingFactor = 32;
	constexpr uint16 CirrovaSettingsVehicleFieldLeanSmoothingTimeConstant = 33;
	constexpr uint16 CirrovaSettingsVehicleFieldLeanSteeringLimitEnabled = 34;
	constexpr uint16 CirrovaSettingsVehicleFieldLeanSteeringLimitSafety = 35;
	constexpr uint16 CirrovaSettingsVehicleFieldLeanMaxAssistTorque = 36;
	constexpr uint16 CirrovaSettingsVehicleFieldLeanWheelBaseOverride = 37;
	constexpr uint16 CirrovaSettingsVehicleFieldTrackedVehicle = 38;
	constexpr uint16 CirrovaSettingsVehicleFieldTrackPivotEnabled = 39;
	constexpr uint16 CirrovaSettingsVehicleFieldTrackPivotSpeedThreshold = 40;
	constexpr uint16 CirrovaSettingsVehicleFieldTrackPivotRatio = 41;
	constexpr uint16 CirrovaSettingsVehicleFieldTrackCount = 42;

	constexpr uint16 CirrovaSettingsTrackFieldStableId = 1;
	constexpr uint16 CirrovaSettingsTrackFieldDrivenWheelIndex = 2;
	constexpr uint16 CirrovaSettingsTrackFieldWheelIndices = 3;
	constexpr uint16 CirrovaSettingsTrackFieldInertia = 4;
	constexpr uint16 CirrovaSettingsTrackFieldAngularDamping = 5;
	constexpr uint16 CirrovaSettingsTrackFieldMaxBrakeTorque = 6;
	constexpr uint16 CirrovaSettingsTrackFieldDifferentialRatio = 7;
	constexpr uint16 CirrovaSettingsTrackFieldTrackSide = 8;

	constexpr uint16 CirrovaSettingsWheelFieldIndex = 1;
	constexpr uint16 CirrovaSettingsWheelFieldConfigIndex = 2;
	constexpr uint16 CirrovaSettingsWheelFieldStableId = 3;
	constexpr uint16 CirrovaSettingsWheelFieldSpringMode = 4;
	constexpr uint16 CirrovaSettingsWheelFieldStiffness = 5;
	constexpr uint16 CirrovaSettingsWheelFieldDamping = 6;
	constexpr uint16 CirrovaSettingsWheelFieldFrequencyHz = 7;
	constexpr uint16 CirrovaSettingsWheelFieldDampingRatio = 8;
	constexpr uint16 CirrovaSettingsWheelFieldStiffnessPerMass = 9;
	constexpr uint16 CirrovaSettingsWheelFieldDampingPerMass = 10;
	constexpr uint16 CirrovaSettingsWheelFieldGeometrySetting = 11;
	constexpr uint16 CirrovaSettingsWheelFieldUseGeometry = 12;
	constexpr uint16 CirrovaSettingsWheelFieldPreloadLength = 13;
	constexpr uint16 CirrovaSettingsWheelFieldPreloadN = 14;
	constexpr uint16 CirrovaSettingsWheelFieldEffectiveMass = 15;
	constexpr uint16 CirrovaSettingsWheelFieldBaseStiffness = 16;
	constexpr uint16 CirrovaSettingsWheelFieldBaseDamping = 17;
	constexpr uint16 CirrovaSettingsWheelFieldCompressionDamping = 18;
	constexpr uint16 CirrovaSettingsWheelFieldReboundDamping = 19;
	constexpr uint16 CirrovaSettingsWheelFieldBumpStopStiffness = 20;
	constexpr uint16 CirrovaSettingsWheelFieldBumpStopStart = 21;
	constexpr uint16 CirrovaSettingsWheelFieldWheelAngularDamping = 22;
	constexpr uint16 CirrovaSettingsWheelFieldRestLength = 23;
	constexpr uint16 CirrovaSettingsWheelFieldMinLength = 24;
	constexpr uint16 CirrovaSettingsWheelFieldMaxLength = 25;
	constexpr uint16 CirrovaSettingsWheelFieldEnabled = 26;
	constexpr uint16 CirrovaSettingsWheelFieldSuspensionCurve = 27;
	constexpr uint16 CirrovaSettingsWheelFieldOverrideBasis = 28;
	constexpr uint16 CirrovaSettingsWheelFieldWheelUpLocal = 29;
	constexpr uint16 CirrovaSettingsWheelFieldWheelForwardLocal = 30;
	constexpr uint16 CirrovaSettingsWheelFieldSteeringAxisLocal = 31;
	constexpr uint16 CirrovaSettingsWheelFieldProbeModeInherit = 32;
	constexpr uint16 CirrovaSettingsWheelFieldProbeModeOverride = 33;
	constexpr uint16 CirrovaSettingsWheelFieldEffectiveProbeMode = 34;
	constexpr uint16 CirrovaSettingsWheelFieldMaxSlopeOverride = 35;
	constexpr uint16 CirrovaSettingsWheelFieldMaxSlopeAngle = 36;
	constexpr uint16 CirrovaSettingsWheelFieldMaxSlopeCos = 37;
	constexpr uint16 CirrovaSettingsWheelFieldLongitudinalFrictionCurve = 38;
	constexpr uint16 CirrovaSettingsWheelFieldLateralFrictionCurve = 39;
	constexpr uint16 CirrovaSettingsWheelFieldProbeIntervalOverride = 40;
	constexpr uint16 CirrovaSettingsWheelFieldSuspensionForcePointMode = 41;
	constexpr uint16 CirrovaSettingsWheelFieldSuspensionForcePointLocal = 42;

	constexpr uint16 CirrovaSettingsAxleFieldIndex = 1;
	constexpr uint16 CirrovaSettingsAxleFieldStableId = 2;
	constexpr uint16 CirrovaSettingsAxleFieldDriven = 3;
	constexpr uint16 CirrovaSettingsAxleFieldUseDifferential = 4;
	constexpr uint16 CirrovaSettingsAxleFieldDifferentialMaxTorque = 5;
	constexpr uint16 CirrovaSettingsAxleFieldAxleInertia = 6;
	constexpr uint16 CirrovaSettingsAxleFieldTorqueWeight = 7;
	constexpr uint16 CirrovaSettingsAxleFieldLsdMode = 8;
	constexpr uint16 CirrovaSettingsAxleFieldLimitedSlipRatio = 9;
	constexpr uint16 CirrovaSettingsAxleFieldLeftRightSplit = 10;
	constexpr uint16 CirrovaSettingsAxleFieldWheelIndices = 11;

	constexpr int32 CirrovaSettingsMaxCurvePoints = 8191; // 8 字节/点，字段长度上限 65535
	constexpr int32 CirrovaSettingsMaxWheelIndices = 16383; // 4 字节/项，字段长度上限 65535
	constexpr int32 CirrovaSettingsMaxWheels = 4096;
	constexpr int32 CirrovaSettingsMaxAxles = 256;
	constexpr int32 CirrovaSettingsMaxTracks = 16;

	struct FCirrovaDecodedSettingsGuard
	{
		FCirrovaResolvedVehicleSettings& Target;
		bool bCommitted = false;

		explicit FCirrovaDecodedSettingsGuard(FCirrovaResolvedVehicleSettings& InTarget)
			: Target(InTarget)
		{
		}

		~FCirrovaDecodedSettingsGuard()
		{
			if (!bCommitted) { Target = FCirrovaResolvedVehicleSettings(); }
		}
	};

	/** 小端字节写入器（确定性输出，不依赖平台字节序）。 */
	struct FCirrovaSettingsRecordWriter
	{
		TArray<uint8>& Bytes;

		explicit FCirrovaSettingsRecordWriter(TArray<uint8>& InBytes)
			: Bytes(InBytes)
		{
		}

		void WriteU8(const uint8 Value)
		{
			Bytes.Add(Value);
		}

		void WriteU16(const uint16 Value)
		{
			Bytes.Add(static_cast<uint8>(Value & 0xFFu));
			Bytes.Add(static_cast<uint8>((Value >> 8) & 0xFFu));
		}

		void WriteU32(const uint32 Value)
		{
			Bytes.Add(static_cast<uint8>(Value & 0xFFu));
			Bytes.Add(static_cast<uint8>((Value >> 8) & 0xFFu));
			Bytes.Add(static_cast<uint8>((Value >> 16) & 0xFFu));
			Bytes.Add(static_cast<uint8>((Value >> 24) & 0xFFu));
		}

		void WriteU64(const uint64 Value)
		{
			for (int32 Shift = 0; Shift < 64; Shift += 8)
			{
				Bytes.Add(static_cast<uint8>((Value >> Shift) & 0xFFull));
			}
		}

		void WriteI32(const int32 Value)
		{
			WriteU32(static_cast<uint32>(Value));
		}

		void WriteFloat(const float Value)
		{
			// ±0 归一化为同一载荷表示，与 JSON 文本规范化一致。
			const float Canonical = (Value == 0.0f) ? 0.0f : Value;
			uint32 Bits = 0;
			FMemory::Memcpy(&Bits, &Canonical, sizeof(Bits));
			WriteU32(Bits);
		}
	};

	/** 小端字节读取器，任何越界读取返回 false，不越界访问。 */
	struct FCirrovaSettingsRecordReader
	{
		const uint8* Data = nullptr;
		int32 Size = 0;
		int32 Offset = 0;

		FCirrovaSettingsRecordReader() = default;

		FCirrovaSettingsRecordReader(const uint8* InData, const int32 InSize)
			: Data(InData)
			, Size(InSize)
		{
		}

		int32 Remaining() const
		{
			return Size - Offset;
		}

		bool ReadU8(uint8& Out)
		{
			if (!Data || Remaining() < 1) { return false; }
			Out = Data[Offset++];
			return true;
		}

		bool ReadU16(uint16& Out)
		{
			if (!Data || Remaining() < 2) { return false; }
			Out = static_cast<uint16>(Data[Offset])
				| static_cast<uint16>(static_cast<uint16>(Data[Offset + 1]) << 8);
			Offset += 2;
			return true;
		}

		bool ReadU32(uint32& Out)
		{
			if (!Data || Remaining() < 4) { return false; }
			Out = static_cast<uint32>(Data[Offset])
				| (static_cast<uint32>(Data[Offset + 1]) << 8)
				| (static_cast<uint32>(Data[Offset + 2]) << 16)
				| (static_cast<uint32>(Data[Offset + 3]) << 24);
			Offset += 4;
			return true;
		}

		bool ReadU64(uint64& Out)
		{
			if (!Data || Remaining() < 8) { return false; }
			uint64 Value = 0;
			for (int32 Index = 0; Index < 8; ++Index)
			{
				Value |= static_cast<uint64>(Data[Offset + Index]) << (Index * 8);
			}
			Offset += 8;
			Out = Value;
			return true;
		}

		bool ReadI32(int32& Out)
		{
			uint32 Bits = 0;
			if (!ReadU32(Bits)) { return false; }
			Out = static_cast<int32>(Bits);
			return true;
		}

		bool ReadFloat(float& Out)
		{
			uint32 Bits = 0;
			if (!ReadU32(Bits)) { return false; }
			FMemory::Memcpy(&Out, &Bits, sizeof(Out));
			return true;
		}
	};

	bool CirrovaSettingsPatchU32(TArray<uint8>& Bytes, const int32 Offset, const uint32 Value)
	{
		if (Offset < 0 || Offset + 4 > Bytes.Num()) { return false; }
		Bytes[Offset] = static_cast<uint8>(Value & 0xFFu);
		Bytes[Offset + 1] = static_cast<uint8>((Value >> 8) & 0xFFu);
		Bytes[Offset + 2] = static_cast<uint8>((Value >> 16) & 0xFFu);
		Bytes[Offset + 3] = static_cast<uint8>((Value >> 24) & 0xFFu);
		return true;
	}

	bool CirrovaSettingsWriteFieldHeader(
		FCirrovaSettingsRecordWriter& Writer,
		const uint16 FieldId,
		const int32 FieldBytes
	)
	{
		if (FieldBytes < 0 || FieldBytes > 65535) { return false; }
		Writer.WriteU16(FieldId);
		Writer.WriteU16(static_cast<uint16>(FieldBytes));
		return true;
	}

	uint64 CirrovaSettingsFnv1a64(const uint8* Data, const int32 Size, const uint64 Seed = 0xcbf29ce484222325ull)
	{
		uint64 Hash = Seed;
		const uint64 Prime = 0x100000001b3ull;
		if (!Data || Size <= 0) { return Hash; }
		for (int32 Index = 0; Index < Size; ++Index)
		{
			Hash ^= static_cast<uint64>(Data[Index]);
			Hash *= Prime;
		}
		return Hash;
	}

	/** 内容哈希：覆盖 SimulationVersion 与规范化载荷字节的 FNV-1a 64。 */
	uint64 CirrovaSettingsComputeContentHash(
		const uint16 SimulationVersion,
		const uint8* PayloadData,
		const int32 PayloadSize
	)
	{
		const uint8 Prefix[2] = {
			static_cast<uint8>(SimulationVersion & 0xFFu),
			static_cast<uint8>((SimulationVersion >> 8) & 0xFFu)
		};
		const uint64 SeedHash = CirrovaSettingsFnv1a64(Prefix, 2);
		return CirrovaSettingsFnv1a64(PayloadData, PayloadSize, SeedHash);
	}

	uint64 CirrovaSettingsComputeContentHash(const uint16 SimulationVersion, const TArray<uint8>& Payload)
	{
		return CirrovaSettingsComputeContentHash(SimulationVersion, Payload.GetData(), Payload.Num());
	}

	bool CirrovaSettingsWriteVector(
		FCirrovaSettingsRecordWriter& Writer,
		const uint16 FieldId,
		const FVector& Vector
	)
	{
		if (!CirrovaSettingsWriteFieldHeader(Writer, FieldId, 12)) { return false; }
		Writer.WriteFloat(static_cast<float>(Vector.X));
		Writer.WriteFloat(static_cast<float>(Vector.Y));
		Writer.WriteFloat(static_cast<float>(Vector.Z));
		return true;
	}

	bool CirrovaSettingsReadVector(
		FCirrovaSettingsRecordReader& Reader,
		const uint16 ExpectedFieldId,
		FVector& OutVector,
		FString& OutError,
		const FString& Context
	)
	{
		uint16 FieldId = 0;
		uint16 FieldSize = 0;
		float X = 0.0f;
		float Y = 0.0f;
		float Z = 0.0f;
		if (!Reader.ReadU16(FieldId) || !Reader.ReadU16(FieldSize)
			|| FieldId != ExpectedFieldId || FieldSize != 12
			|| !Reader.ReadFloat(X) || !Reader.ReadFloat(Y) || !Reader.ReadFloat(Z))
		{
			OutError = FString::Printf(TEXT("%s: 读取向量字段失败"), *Context);
			return false;
		}
		OutVector = FVector(X, Y, Z);
		return true;
	}

	bool CirrovaSettingsWriteCurve(
		FCirrovaSettingsRecordWriter& Writer,
		const uint16 FieldId,
		const CirrovaEngine::FCirrovaCurve1D& Curve
	)
	{
		if (Curve.Points.size() > static_cast<size_t>(CirrovaSettingsMaxCurvePoints)) { return false; }
		const int32 PointCount = static_cast<int32>(Curve.Points.size());
		if (!CirrovaSettingsWriteFieldHeader(Writer, FieldId, PointCount * 8)) { return false; }
		for (const CirrovaEngine::FCirrovaCurvePoint& Point : Curve.Points)
		{
			Writer.WriteFloat(Point.X);
			Writer.WriteFloat(Point.Y);
		}
		return true;
	}

	bool CirrovaSettingsReadCurve(
		FCirrovaSettingsRecordReader& Reader,
		const uint16 ExpectedFieldId,
		CirrovaEngine::FCirrovaCurve1D& OutCurve,
		FString& OutError,
		const FString& Context
	)
	{
		uint16 FieldId = 0;
		uint16 FieldBytes = 0;
		if (!Reader.ReadU16(FieldId) || !Reader.ReadU16(FieldBytes))
		{
			OutError = FString::Printf(TEXT("%s: 读取曲线字段头失败"), *Context);
			return false;
		}
		if (FieldId != ExpectedFieldId)
		{
			OutError = FString::Printf(TEXT("%s: 字段 ID %u 未知或顺序错误（期望 %u）"), *Context, FieldId, ExpectedFieldId);
			return false;
		}
		if (FieldBytes % 8 != 0)
		{
			OutError = FString::Printf(TEXT("%s: 曲线字段长度 %u 非法"), *Context, FieldBytes);
			return false;
		}
		if (Reader.Remaining() < static_cast<int32>(FieldBytes))
		{
			OutError = FString::Printf(TEXT("%s: 曲线字段越界"), *Context);
			return false;
		}
		const int32 PointCount = FieldBytes / 8;
		OutCurve.Points.clear();
		OutCurve.Points.reserve(static_cast<size_t>(PointCount));
		for (int32 Index = 0; Index < PointCount; ++Index)
		{
			CirrovaEngine::FCirrovaCurvePoint Point;
			if (!Reader.ReadFloat(Point.X) || !Reader.ReadFloat(Point.Y))
			{
				OutError = FString::Printf(TEXT("%s: 曲线点 %d 读取失败"), *Context, Index);
				return false;
			}
			if (!FMath::IsFinite(Point.X) || !FMath::IsFinite(Point.Y))
			{
				OutError = FString::Printf(TEXT("%s: 曲线点 %d 非有限"), *Context, Index);
				return false;
			}
			OutCurve.Points.push_back(Point);
		}
		return true;
	}

	bool CirrovaSettingsEncodePayload(
		const FCirrovaResolvedVehicleSettings& Settings,
		TArray<uint8>& OutPayload,
		FString& OutError
	)
	{
		OutPayload.Reset();
		FCirrovaSettingsRecordWriter Writer(OutPayload);

		const int32 VehicleSizeOffset = OutPayload.Num();
		Writer.WriteU32(0);
		const int32 VehicleSectionStart = OutPayload.Num();

		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldChassisMass, 4))
		{
			OutError = TEXT("写入底盘质量字段失败");
			return false;
		}
		Writer.WriteFloat(Settings.ChassisMassKg);

		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldWheelCount, 4))
		{
			OutError = TEXT("写入车轮数量字段失败");
			return false;
		}
		Writer.WriteU32(static_cast<uint32>(Settings.Wheels.Num()));

		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldOverrideGravity, 1))
		{
			OutError = TEXT("写入重力覆盖开关字段失败");
			return false;
		}
		Writer.WriteU8(Settings.bOverrideGravity ? 1 : 0);
		if (!CirrovaSettingsWriteVector(Writer, CirrovaSettingsVehicleFieldGravityOverride, Settings.GravityOverrideMps2))
		{
			OutError = TEXT("写入重力覆盖向量字段失败");
			return false;
		}
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldMaxSlopeAngle, 4))
		{
			OutError = TEXT("写入最大坡角字段失败");
			return false;
		}
		Writer.WriteFloat(Settings.MaxSlopeAngleDeg);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldCylinderConvexFraction, 4))
		{
			OutError = TEXT("写入圆柱凸半径比例字段失败");
			return false;
		}
		Writer.WriteFloat(Settings.CylinderConvexRadiusFraction);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldCylinderConvexSides, 4))
		{
			OutError = TEXT("写入圆柱凸包边数字段失败");
			return false;
		}
		Writer.WriteI32(Settings.CylinderConvexSides);

		if (!CirrovaSettingsWriteCurve(Writer, CirrovaSettingsVehicleFieldTorqueCurve, Settings.EngineTorqueCurve)
			|| !CirrovaSettingsWriteCurve(Writer, CirrovaSettingsVehicleFieldBrakingCurve, Settings.EngineBrakingCurve)
			|| !CirrovaSettingsWriteCurve(Writer, CirrovaSettingsVehicleFieldSteeringCurve, Settings.SpeedSteeringCurve))
		{
			OutError = TEXT("写入车辆曲线字段失败");
			return false;
		}
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldFrictionCombine, 1)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteU8(static_cast<uint8>(Settings.FrictionCombinePolicy));
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldTwoBodyTire, 1)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteU8(Settings.bUseTwoBodyTireConstraint ? 1 : 0);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldSleepGating, 1)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteU8(Settings.bUseSleepGating ? 1 : 0);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldSleepWheelOmega, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.SleepWheelOmegaThresholdRadPerSec);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldImplicitIsland, 1)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteU8(Settings.bUseImplicitIslandSolve ? 1 : 0);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldClutchReleaseTime, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.ClutchReleaseTime);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldShiftLatencyTime, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.ShiftLatencyTime);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldShiftGates, 1)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteU8(Settings.bUseShiftGates ? 1 : 0);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldShiftSlipThreshold, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.ShiftUpSlipGateThreshold);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldEngineAngularDamping, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.EngineAngularDamping);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldActiveProbeInterval, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteI32(Settings.ActiveProbeInterval);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldInactiveProbeInterval, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteI32(Settings.InactiveProbeInterval);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldPredictionMaxAgeSteps, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteI32(Settings.PredictionMaxAgeSteps);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldLeanEnabled, 1)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteU8(Settings.LeanAssist.bEnabled ? 1 : 0);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldLeanControllerEnabled, 1)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteU8(Settings.LeanAssist.bEnableLeanController ? 1 : 0);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldLeanMaxAngleDeg, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.LeanAssist.MaxLeanAngleDeg);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldLeanSpringConstant, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.LeanAssist.LeanSpringConstant);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldLeanSpringDamping, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.LeanAssist.LeanSpringDamping);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldLeanIntegrationCoefficient, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.LeanAssist.LeanSpringIntegrationCoefficient);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldLeanIntegrationDecay, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.LeanAssist.LeanSpringIntegrationCoefficientDecay);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldLeanSmoothingFactor, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.LeanAssist.LeanSmoothingFactor);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldLeanSmoothingTimeConstant, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.LeanAssist.LeanSmoothingTimeConstant);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldLeanSteeringLimitEnabled, 1)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteU8(Settings.LeanAssist.bEnableLeanSteeringLimit ? 1 : 0);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldLeanSteeringLimitSafety, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.LeanAssist.LeanSteeringLimitSafety);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldLeanMaxAssistTorque, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.LeanAssist.MaxLeanAssistTorqueNm);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldLeanWheelBaseOverride, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.LeanAssist.LeanWheelBaseOverrideCm);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldTrackedVehicle, 1)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteU8(Settings.bTrackedVehicle ? 1 : 0);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldTrackPivotEnabled, 1)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteU8(Settings.bEnablePivotTurnSteer ? 1 : 0);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldTrackPivotSpeedThreshold, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.TrackPivotSpeedThresholdMps);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldTrackPivotRatio, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteFloat(Settings.TrackPivotRatio);
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldTrackCount, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteU32(static_cast<uint32>(Settings.Tracks.Num()));
		if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsVehicleFieldAxleCount, 4)) { OutError = TEXT("写入车辆字段失败"); return false; }
		Writer.WriteU32(static_cast<uint32>(Settings.Axles.Num()));

		const int32 VehicleSectionBytes = OutPayload.Num() - VehicleSectionStart;
		if (!CirrovaSettingsPatchU32(OutPayload, VehicleSizeOffset, static_cast<uint32>(VehicleSectionBytes)))
		{
			OutError = TEXT("回填车辆小节长度失败");
			return false;
		}

		for (int32 AxleIndex = 0; AxleIndex < Settings.Axles.Num(); ++AxleIndex)
		{
			const FCirrovaResolvedAxleSettings& Axle = Settings.Axles[AxleIndex];
			const int32 AxleSizeOffset = OutPayload.Num();
			Writer.WriteU32(0);
			const int32 AxleSectionStart = OutPayload.Num();
			if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsAxleFieldIndex, 4)) { OutError = TEXT("写入轴字段失败"); return false; }
			Writer.WriteI32(Axle.Index);
			if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsAxleFieldStableId, 4)) { OutError = TEXT("写入轴字段失败"); return false; }
			Writer.WriteI32(Axle.StableId);
			if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsAxleFieldDriven, 1)) { OutError = TEXT("写入轴字段失败"); return false; }
			Writer.WriteU8(Axle.bDriven ? 1 : 0);
			if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsAxleFieldUseDifferential, 1)) { OutError = TEXT("写入轴字段失败"); return false; }
			Writer.WriteU8(Axle.bUseDifferential ? 1 : 0);
			if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsAxleFieldDifferentialMaxTorque, 4)) { OutError = TEXT("写入轴字段失败"); return false; }
			Writer.WriteFloat(Axle.DifferentialMaxTorque);
			if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsAxleFieldAxleInertia, 4)) { OutError = TEXT("写入轴字段失败"); return false; }
			Writer.WriteFloat(Axle.AxleInertia);
			if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsAxleFieldTorqueWeight, 4)) { OutError = TEXT("写入轴字段失败"); return false; }
			Writer.WriteFloat(Axle.TorqueWeight);
			if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsAxleFieldLsdMode, 1)) { OutError = TEXT("写入轴字段失败"); return false; }
			Writer.WriteU8(static_cast<uint8>(Axle.LsdMode));
			if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsAxleFieldLimitedSlipRatio, 4)) { OutError = TEXT("写入轴字段失败"); return false; }
			Writer.WriteFloat(Axle.LimitedSlipRatio);
			if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsAxleFieldLeftRightSplit, 4)) { OutError = TEXT("写入轴字段失败"); return false; }
			Writer.WriteFloat(Axle.LeftRightSplit);
			if (Axle.WheelIndices.Num() > CirrovaSettingsMaxWheelIndices) { OutError = TEXT("轴车轮索引过多"); return false; }
			if (!CirrovaSettingsWriteFieldHeader(Writer, CirrovaSettingsAxleFieldWheelIndices, Axle.WheelIndices.Num() * 4)) { OutError = TEXT("写入轴字段失败"); return false; }
			for (const int32 WheelIndexValue : Axle.WheelIndices) { Writer.WriteI32(WheelIndexValue); }
			const int32 AxleSectionBytes = OutPayload.Num() - AxleSectionStart;
			if (!CirrovaSettingsPatchU32(OutPayload, AxleSizeOffset, static_cast<uint32>(AxleSectionBytes))) { OutError = TEXT("回填轴小节长度失败"); return false; }
		}

		for (int32 TrackIndex = 0; TrackIndex < Settings.Tracks.Num(); ++TrackIndex)
		{
			const FCirrovaTrackConfig& Track = Settings.Tracks[TrackIndex];
			const int32 TrackSizeOffset = OutPayload.Num();
			Writer.WriteU32(0);
			const int32 TrackSectionStart = OutPayload.Num();
			auto WriteTrackField = [&Writer](const uint16 FieldId, const int32 FieldBytes) -> bool
			{
				return CirrovaSettingsWriteFieldHeader(Writer, FieldId, FieldBytes);
			};
			if (!WriteTrackField(CirrovaSettingsTrackFieldStableId, 4)) { OutError = TEXT("写入履带字段失败"); return false; }
			Writer.WriteI32(Track.StableId);
			if (!WriteTrackField(CirrovaSettingsTrackFieldDrivenWheelIndex, 4)) { OutError = TEXT("写入履带字段失败"); return false; }
			Writer.WriteI32(Track.DrivenWheelIndex);
			if (Track.WheelIndices.Num() > CirrovaSettingsMaxWheelIndices) { OutError = TEXT("履带车轮索引过多"); return false; }
			if (!WriteTrackField(CirrovaSettingsTrackFieldWheelIndices, Track.WheelIndices.Num() * 4)) { OutError = TEXT("写入履带字段失败"); return false; }
			for (const int32 WheelIndexValue : Track.WheelIndices) { Writer.WriteI32(WheelIndexValue); }
			if (!WriteTrackField(CirrovaSettingsTrackFieldInertia, 4)) { OutError = TEXT("写入履带字段失败"); return false; }
			Writer.WriteFloat(Track.InertiaKgM2);
			if (!WriteTrackField(CirrovaSettingsTrackFieldAngularDamping, 4)) { OutError = TEXT("写入履带字段失败"); return false; }
			Writer.WriteFloat(Track.AngularDamping);
			if (!WriteTrackField(CirrovaSettingsTrackFieldMaxBrakeTorque, 4)) { OutError = TEXT("写入履带字段失败"); return false; }
			Writer.WriteFloat(Track.MaxBrakeTorqueNm);
			if (!WriteTrackField(CirrovaSettingsTrackFieldDifferentialRatio, 4)) { OutError = TEXT("写入履带字段失败"); return false; }
			Writer.WriteFloat(Track.DifferentialRatio);
			if (!WriteTrackField(CirrovaSettingsTrackFieldTrackSide, 1)) { OutError = TEXT("写入履带字段失败"); return false; }
			Writer.WriteU8(static_cast<uint8>(Track.TrackSide));
			const int32 TrackSectionBytes = OutPayload.Num() - TrackSectionStart;
			if (!CirrovaSettingsPatchU32(OutPayload, TrackSizeOffset, static_cast<uint32>(TrackSectionBytes))) { OutError = TEXT("回填履带小节长度失败"); return false; }
		}

		for (int32 WheelIndex = 0; WheelIndex < Settings.Wheels.Num(); ++WheelIndex)
		{
			const FCirrovaResolvedWheelSettings& Wheel = Settings.Wheels[WheelIndex];
			const int32 WheelSizeOffset = OutPayload.Num();
			Writer.WriteU32(0);
			const int32 WheelSectionStart = OutPayload.Num();

			auto WriteField = [&Writer](const uint16 FieldId, const int32 FieldBytes) -> bool
			{
				return CirrovaSettingsWriteFieldHeader(Writer, FieldId, FieldBytes);
			};

			if (!WriteField(CirrovaSettingsWheelFieldIndex, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteI32(Wheel.Index);

			if (!WriteField(CirrovaSettingsWheelFieldConfigIndex, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteI32(Wheel.ConfigIndex);

			if (!WriteField(CirrovaSettingsWheelFieldStableId, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteI32(Wheel.StableId);

			if (!WriteField(CirrovaSettingsWheelFieldSpringMode, 1)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteU8(static_cast<uint8>(Wheel.SpringSettings.Mode));

			if (!WriteField(CirrovaSettingsWheelFieldStiffness, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.SpringSettings.StiffnessNPerM);

			if (!WriteField(CirrovaSettingsWheelFieldDamping, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.SpringSettings.DampingNsPerM);

			if (!WriteField(CirrovaSettingsWheelFieldFrequencyHz, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.SpringSettings.FrequencyHz);

			if (!WriteField(CirrovaSettingsWheelFieldDampingRatio, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.SpringSettings.DampingRatio);

			if (!WriteField(CirrovaSettingsWheelFieldStiffnessPerMass, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.SpringSettings.StiffnessPerMass);

			if (!WriteField(CirrovaSettingsWheelFieldDampingPerMass, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.SpringSettings.DampingPerMass);

			if (!WriteField(CirrovaSettingsWheelFieldGeometrySetting, 1)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteU8(static_cast<uint8>(Wheel.GeometryCompensationSetting));

			if (!WriteField(CirrovaSettingsWheelFieldUseGeometry, 1)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteU8(Wheel.bUseGeometryCompensation ? 1 : 0);

			if (!WriteField(CirrovaSettingsWheelFieldPreloadLength, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.SuspensionPreloadLengthM);

			if (!WriteField(CirrovaSettingsWheelFieldPreloadN, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.SuspensionPreloadN);

			if (!WriteField(CirrovaSettingsWheelFieldEffectiveMass, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.EffectiveMassKg);

			if (!WriteField(CirrovaSettingsWheelFieldBaseStiffness, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.BaseStiffnessNPerM);

			if (!WriteField(CirrovaSettingsWheelFieldBaseDamping, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.BaseDampingNsPerM);

			if (!WriteField(CirrovaSettingsWheelFieldCompressionDamping, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.CompressionDampingNsPerM);

			if (!WriteField(CirrovaSettingsWheelFieldReboundDamping, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.ReboundDampingNsPerM);

			if (!WriteField(CirrovaSettingsWheelFieldBumpStopStiffness, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.BumpStopStiffnessNPerM);

			if (!WriteField(CirrovaSettingsWheelFieldBumpStopStart, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.BumpStopStartM);

			if (!WriteField(CirrovaSettingsWheelFieldWheelAngularDamping, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.WheelAngularDamping);

			if (!WriteField(CirrovaSettingsWheelFieldRestLength, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.RestLengthM);

			if (!WriteField(CirrovaSettingsWheelFieldMinLength, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.MinLengthM);

			if (!WriteField(CirrovaSettingsWheelFieldMaxLength, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.MaxLengthM);

			if (!WriteField(CirrovaSettingsWheelFieldEnabled, 1)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteU8(Wheel.bEnabled ? 1 : 0);

			if (!CirrovaSettingsWriteCurve(Writer, CirrovaSettingsWheelFieldSuspensionCurve, Wheel.SuspensionCurve))
			{
				OutError = FString::Printf(TEXT("写入车轮 %d 悬挂曲线失败（点数过多或字段溢出）"), WheelIndex);
				return false;
			}

			if (!WriteField(CirrovaSettingsWheelFieldOverrideBasis, 1)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteU8(Wheel.bOverrideWheelBasis ? 1 : 0);
			if (!CirrovaSettingsWriteVector(Writer, CirrovaSettingsWheelFieldWheelUpLocal, Wheel.WheelUpLocal)) { OutError = TEXT("写入车轮上方向失败"); return false; }
			if (!CirrovaSettingsWriteVector(Writer, CirrovaSettingsWheelFieldWheelForwardLocal, Wheel.WheelForwardLocal)) { OutError = TEXT("写入车轮前向失败"); return false; }
			if (!CirrovaSettingsWriteVector(Writer, CirrovaSettingsWheelFieldSteeringAxisLocal, Wheel.SteeringAxisLocal)) { OutError = TEXT("写入转向轴失败"); return false; }
			if (!WriteField(CirrovaSettingsWheelFieldProbeModeInherit, 1)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteU8(static_cast<uint8>(Wheel.ProbeModeInherit));
			if (!WriteField(CirrovaSettingsWheelFieldProbeModeOverride, 1)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteU8(static_cast<uint8>(Wheel.ProbeModeOverride));
			if (!WriteField(CirrovaSettingsWheelFieldEffectiveProbeMode, 1)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteU8(static_cast<uint8>(Wheel.EffectiveProbeMode));
			if (!WriteField(CirrovaSettingsWheelFieldMaxSlopeOverride, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.MaxSlopeAngleOverrideDeg);
			if (!WriteField(CirrovaSettingsWheelFieldMaxSlopeAngle, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.MaxSlopeAngleDeg);
			if (!WriteField(CirrovaSettingsWheelFieldMaxSlopeCos, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteFloat(Wheel.MaxSlopeCos);
			if (!CirrovaSettingsWriteCurve(Writer, CirrovaSettingsWheelFieldLongitudinalFrictionCurve, Wheel.LongitudinalFrictionCurve))
			{
				OutError = FString::Printf(TEXT("写入车轮 %d 纵向摩擦曲线失败"), WheelIndex);
				return false;
			}
			if (!CirrovaSettingsWriteCurve(Writer, CirrovaSettingsWheelFieldLateralFrictionCurve, Wheel.LateralFrictionCurve))
			{
				OutError = FString::Printf(TEXT("写入车轮 %d 侧向摩擦曲线失败"), WheelIndex);
				return false;
			}
			if (!WriteField(CirrovaSettingsWheelFieldProbeIntervalOverride, 4)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteI32(Wheel.ProbeIntervalOverride);
			if (!WriteField(CirrovaSettingsWheelFieldSuspensionForcePointMode, 1)) { OutError = TEXT("写入车轮字段失败"); return false; }
			Writer.WriteU8(static_cast<uint8>(Wheel.SuspensionForcePointMode));
			if (!CirrovaSettingsWriteVector(Writer, CirrovaSettingsWheelFieldSuspensionForcePointLocal, Wheel.SuspensionForcePointLocalCm)) { OutError = TEXT("写入悬挂支撑力固定点失败"); return false; }

			const int32 WheelSectionBytes = OutPayload.Num() - WheelSectionStart;
			if (!CirrovaSettingsPatchU32(OutPayload, WheelSizeOffset, static_cast<uint32>(WheelSectionBytes)))
			{
				OutError = FString::Printf(TEXT("回填车轮 %d 小节长度失败"), WheelIndex);
				return false;
			}
		}

		return true;
	}

	FString CirrovaSettingsFormatFloat(const float Value)
	{
		if (!FMath::IsFinite(Value)) { return TEXT("0"); }
		FString Text = FString::Printf(TEXT("%.9g"), static_cast<double>(Value));
		Text.ReplaceInline(TEXT(","), TEXT("."));
		if (Text == TEXT("-0")) { Text = TEXT("0"); }
		return Text;
	}

	FString CirrovaSettingsFormatU64(uint64 Value)
	{
		if (Value == 0) { return TEXT("0"); }
		TArray<TCHAR> Digits;
		Digits.Reserve(20);
		while (Value > 0)
		{
			Digits.Add(static_cast<TCHAR>(TEXT('0') + static_cast<int32>(Value % 10)));
			Value /= 10;
		}
		FString Result;
		Result.Reserve(Digits.Num());
		for (int32 Index = Digits.Num() - 1; Index >= 0; --Index)
		{
			Result += Digits[Index];
		}
		return Result;
	}

	void CirrovaSettingsAppendJsonCurve(FString& Out, const CirrovaEngine::FCirrovaCurve1D& Curve)
	{
		Out += TEXT("[");
		for (int32 Index = 0; Index < static_cast<int32>(Curve.Points.size()); ++Index)
		{
			if (Index > 0) { Out += TEXT(","); }
			const CirrovaEngine::FCirrovaCurvePoint& Point = Curve.Points[static_cast<size_t>(Index)];
			Out += FString::Printf(
				TEXT("{\"x\":%s,\"y\":%s}"),
				*CirrovaSettingsFormatFloat(Point.X),
				*CirrovaSettingsFormatFloat(Point.Y)
			);
		}
		Out += TEXT("]");
	}

	void CirrovaSettingsAppendJsonVector(FString& Out, const FVector& Vector)
	{
		Out += FString::Printf(
			TEXT("[%s,%s,%s]"),
			*CirrovaSettingsFormatFloat(static_cast<float>(Vector.X)),
			*CirrovaSettingsFormatFloat(static_cast<float>(Vector.Y)),
			*CirrovaSettingsFormatFloat(static_cast<float>(Vector.Z))
		);
	}

	float CirrovaSettingsComputeMaxSlopeCos(const float AngleDeg)
	{
		if (!FMath::IsFinite(AngleDeg)) { return 0.173648f; }
		if (FMath::IsNearlyEqual(AngleDeg, 80.0f, 1.0e-4f)) { return 0.173648f; }
		const float ClampedDeg = FMath::Clamp(AngleDeg, 0.0f, 90.0f);
		const float Cos = FMath::Cos(FMath::DegreesToRadians(ClampedDeg));
		return FMath::IsFinite(Cos) ? FMath::Clamp(Cos, 0.0f, 1.0f) : 0.173648f;
	}

	bool CirrovaSettingsIsFiniteVector(const FVector& Vector)
	{
		// 记录与 JSON 均按 float 存储向量分量，double 侧还需保证转换后仍为有限 float。
		return FMath::IsFinite(Vector.X) && FMath::IsFinite(static_cast<float>(Vector.X))
			&& FMath::IsFinite(Vector.Y) && FMath::IsFinite(static_cast<float>(Vector.Y))
			&& FMath::IsFinite(Vector.Z) && FMath::IsFinite(static_cast<float>(Vector.Z));
	}

	float CirrovaSettingsVectorLength(const FVector& Vector)
	{
		return static_cast<float>(Vector.Size());
	}

	bool CirrovaSettingsIsValidProbeMode(const ECirrovaWheelProbeMode Mode)
	{
		return static_cast<uint8>(Mode) <= 2;
	}

	bool CirrovaSettingsIsValidInheritBool(const ECirrovaInheritBool Value)
	{
		return static_cast<uint8>(Value) <= 2;
	}

	bool CirrovaSettingsEncodeJsonInternal(
		const FCirrovaResolvedVehicleSettings& Settings,
		const uint32 PayloadBytes,
		const uint64 LayoutHash,
		const uint64 ContentHash,
		FString& OutJson,
		FString& OutError
	)
	{
		FString Json;
		Json.Reserve(512 + Settings.Wheels.Num() * 512);

		Json += TEXT("{\"magic\":\"FCIR\"");
		Json += FString::Printf(TEXT(",\"schemaVersion\":%u"), static_cast<uint32>(CirrovaSettingsSchemaVersionValue));
		Json += FString::Printf(TEXT(",\"simulationVersion\":%d"), Settings.SimulationVersion);
		Json += FString::Printf(TEXT(",\"payloadBytes\":%u"), PayloadBytes);
		Json += FString::Printf(TEXT(",\"layoutHash\":\"%s\""), *CirrovaSettingsFormatU64(LayoutHash));
		Json += FString::Printf(TEXT(",\"contentHash\":\"%s\""), *CirrovaSettingsFormatU64(ContentHash));
		Json += FString::Printf(TEXT(",\"chassisMassKg\":%s"), *CirrovaSettingsFormatFloat(Settings.ChassisMassKg));
		Json += FString::Printf(TEXT(",\"overrideGravity\":%s"), Settings.bOverrideGravity ? TEXT("true") : TEXT("false"));
		Json += TEXT(",\"gravityOverrideMps2\":");
		CirrovaSettingsAppendJsonVector(Json, Settings.GravityOverrideMps2);
		Json += FString::Printf(TEXT(",\"maxSlopeAngleDeg\":%s"), *CirrovaSettingsFormatFloat(Settings.MaxSlopeAngleDeg));
		Json += FString::Printf(TEXT(",\"cylinderConvexRadiusFraction\":%s"), *CirrovaSettingsFormatFloat(Settings.CylinderConvexRadiusFraction));
		Json += FString::Printf(TEXT(",\"cylinderConvexSides\":%d"), Settings.CylinderConvexSides);
		Json += FString::Printf(TEXT(",\"frictionCombinePolicy\":%u"), static_cast<uint32>(static_cast<uint8>(Settings.FrictionCombinePolicy)));
		Json += FString::Printf(TEXT(",\"useTwoBodyTireConstraint\":%s"), Settings.bUseTwoBodyTireConstraint ? TEXT("true") : TEXT("false"));
		Json += FString::Printf(TEXT(",\"useSleepGating\":%s"), Settings.bUseSleepGating ? TEXT("true") : TEXT("false"));
		Json += FString::Printf(TEXT(",\"sleepWheelOmegaThresholdRadPerSec\":%s"), *CirrovaSettingsFormatFloat(Settings.SleepWheelOmegaThresholdRadPerSec));
		Json += FString::Printf(TEXT(",\"useImplicitIslandSolve\":%s"), Settings.bUseImplicitIslandSolve ? TEXT("true") : TEXT("false"));
		Json += FString::Printf(TEXT(",\"clutchReleaseTime\":%s"), *CirrovaSettingsFormatFloat(Settings.ClutchReleaseTime));
		Json += FString::Printf(TEXT(",\"shiftLatencyTime\":%s"), *CirrovaSettingsFormatFloat(Settings.ShiftLatencyTime));
		Json += FString::Printf(TEXT(",\"useShiftGates\":%s"), Settings.bUseShiftGates ? TEXT("true") : TEXT("false"));
		Json += FString::Printf(TEXT(",\"shiftUpSlipGateThreshold\":%s"), *CirrovaSettingsFormatFloat(Settings.ShiftUpSlipGateThreshold));
		Json += FString::Printf(TEXT(",\"engineAngularDamping\":%s"), *CirrovaSettingsFormatFloat(Settings.EngineAngularDamping));
		Json += FString::Printf(TEXT(",\"activeProbeInterval\":%d"), Settings.ActiveProbeInterval);
		Json += FString::Printf(TEXT(",\"inactiveProbeInterval\":%d"), Settings.InactiveProbeInterval);
		Json += FString::Printf(TEXT(",\"predictionMaxAgeSteps\":%d"), Settings.PredictionMaxAgeSteps);
		Json += FString::Printf(TEXT(",\"leanAssistEnabled\":%s"), Settings.LeanAssist.bEnabled ? TEXT("true") : TEXT("false"));
		Json += FString::Printf(TEXT(",\"leanAssistControllerEnabled\":%s"), Settings.LeanAssist.bEnableLeanController ? TEXT("true") : TEXT("false"));
		Json += FString::Printf(TEXT(",\"leanMaxAngleDeg\":%s"), *CirrovaSettingsFormatFloat(Settings.LeanAssist.MaxLeanAngleDeg));
		Json += FString::Printf(TEXT(",\"leanSpringConstant\":%s"), *CirrovaSettingsFormatFloat(Settings.LeanAssist.LeanSpringConstant));
		Json += FString::Printf(TEXT(",\"leanSpringDamping\":%s"), *CirrovaSettingsFormatFloat(Settings.LeanAssist.LeanSpringDamping));
		Json += FString::Printf(TEXT(",\"leanIntegrationCoefficient\":%s"), *CirrovaSettingsFormatFloat(Settings.LeanAssist.LeanSpringIntegrationCoefficient));
		Json += FString::Printf(TEXT(",\"leanIntegrationDecay\":%s"), *CirrovaSettingsFormatFloat(Settings.LeanAssist.LeanSpringIntegrationCoefficientDecay));
		Json += FString::Printf(TEXT(",\"leanSmoothingFactor\":%s"), *CirrovaSettingsFormatFloat(Settings.LeanAssist.LeanSmoothingFactor));
		Json += FString::Printf(TEXT(",\"leanSmoothingTimeConstant\":%s"), *CirrovaSettingsFormatFloat(Settings.LeanAssist.LeanSmoothingTimeConstant));
		Json += FString::Printf(TEXT(",\"leanSteeringLimitEnabled\":%s"), Settings.LeanAssist.bEnableLeanSteeringLimit ? TEXT("true") : TEXT("false"));
		Json += FString::Printf(TEXT(",\"leanSteeringLimitSafety\":%s"), *CirrovaSettingsFormatFloat(Settings.LeanAssist.LeanSteeringLimitSafety));
		Json += FString::Printf(TEXT(",\"leanMaxAssistTorqueNm\":%s"), *CirrovaSettingsFormatFloat(Settings.LeanAssist.MaxLeanAssistTorqueNm));
		Json += FString::Printf(TEXT(",\"leanWheelBaseOverrideCm\":%s"), *CirrovaSettingsFormatFloat(Settings.LeanAssist.LeanWheelBaseOverrideCm));
		Json += FString::Printf(TEXT(",\"trackedVehicle\":%s"), Settings.bTrackedVehicle ? TEXT("true") : TEXT("false"));
		Json += FString::Printf(TEXT(",\"enablePivotTurnSteer\":%s"), Settings.bEnablePivotTurnSteer ? TEXT("true") : TEXT("false"));
		Json += FString::Printf(TEXT(",\"trackPivotSpeedThresholdMps\":%s"), *CirrovaSettingsFormatFloat(Settings.TrackPivotSpeedThresholdMps));
		Json += FString::Printf(TEXT(",\"trackPivotRatio\":%s"), *CirrovaSettingsFormatFloat(Settings.TrackPivotRatio));
		Json += TEXT(",\"axles\":[");
		for (int32 AxleIndex = 0; AxleIndex < Settings.Axles.Num(); ++AxleIndex)
		{
			if (AxleIndex > 0) { Json += TEXT(","); }
			const FCirrovaResolvedAxleSettings& Axle = Settings.Axles[AxleIndex];
			Json += TEXT("{");
			Json += FString::Printf(TEXT("\"index\":%d"), Axle.Index);
			Json += FString::Printf(TEXT(",\"stableId\":%d"), Axle.StableId);
			Json += FString::Printf(TEXT(",\"driven\":%s"), Axle.bDriven ? TEXT("true") : TEXT("false"));
			Json += FString::Printf(TEXT(",\"useDifferential\":%s"), Axle.bUseDifferential ? TEXT("true") : TEXT("false"));
			Json += FString::Printf(TEXT(",\"differentialMaxTorque\":%s"), *CirrovaSettingsFormatFloat(Axle.DifferentialMaxTorque));
			Json += FString::Printf(TEXT(",\"axleInertia\":%s"), *CirrovaSettingsFormatFloat(Axle.AxleInertia));
			Json += FString::Printf(TEXT(",\"torqueWeight\":%s"), *CirrovaSettingsFormatFloat(Axle.TorqueWeight));
			Json += FString::Printf(TEXT(",\"lsdMode\":%u"), static_cast<uint32>(static_cast<uint8>(Axle.LsdMode)));
			Json += FString::Printf(TEXT(",\"limitedSlipRatio\":%s"), *CirrovaSettingsFormatFloat(Axle.LimitedSlipRatio));
			Json += FString::Printf(TEXT(",\"leftRightSplit\":%s"), *CirrovaSettingsFormatFloat(Axle.LeftRightSplit));
			Json += TEXT(",\"wheelIndices\":[");
			for (int32 WheelIndexValue = 0; WheelIndexValue < Axle.WheelIndices.Num(); ++WheelIndexValue)
			{
				if (WheelIndexValue > 0) { Json += TEXT(","); }
				Json += FString::Printf(TEXT("%d"), Axle.WheelIndices[WheelIndexValue]);
			}
			Json += TEXT("]}");
		}
		Json += TEXT("]");
		Json += TEXT(",\"tracks\":[");
		for (int32 TrackIndex = 0; TrackIndex < Settings.Tracks.Num(); ++TrackIndex)
		{
			if (TrackIndex > 0) { Json += TEXT(","); }
			const FCirrovaTrackConfig& Track = Settings.Tracks[TrackIndex];
			Json += TEXT("{");
			Json += FString::Printf(TEXT("\"stableId\":%d"), Track.StableId);
			Json += TEXT(",\"wheelIndices\":[");
			for (int32 WheelIndexValue = 0; WheelIndexValue < Track.WheelIndices.Num(); ++WheelIndexValue)
			{
				if (WheelIndexValue > 0) { Json += TEXT(","); }
				Json += FString::Printf(TEXT("%d"), Track.WheelIndices[WheelIndexValue]);
			}
			Json += TEXT("]");
			Json += FString::Printf(TEXT(",\"drivenWheelIndex\":%d"), Track.DrivenWheelIndex);
			Json += FString::Printf(TEXT(",\"inertiaKgM2\":%s"), *CirrovaSettingsFormatFloat(Track.InertiaKgM2));
			Json += FString::Printf(TEXT(",\"angularDamping\":%s"), *CirrovaSettingsFormatFloat(Track.AngularDamping));
			Json += FString::Printf(TEXT(",\"maxBrakeTorqueNm\":%s"), *CirrovaSettingsFormatFloat(Track.MaxBrakeTorqueNm));
			Json += FString::Printf(TEXT(",\"differentialRatio\":%s"), *CirrovaSettingsFormatFloat(Track.DifferentialRatio));
			Json += FString::Printf(TEXT(",\"trackSide\":%u"), static_cast<uint32>(static_cast<uint8>(Track.TrackSide)));
			Json += TEXT("}");
		}
		Json += TEXT("]");

		Json += TEXT(",\"wheels\":[");
		for (int32 WheelIndex = 0; WheelIndex < Settings.Wheels.Num(); ++WheelIndex)
		{
			if (WheelIndex > 0) { Json += TEXT(","); }
			const FCirrovaResolvedWheelSettings& Wheel = Settings.Wheels[WheelIndex];
			Json += TEXT("{");
			Json += FString::Printf(TEXT("\"index\":%d"), Wheel.Index);
			Json += FString::Printf(TEXT(",\"configIndex\":%d"), Wheel.ConfigIndex);
			Json += FString::Printf(TEXT(",\"stableId\":%d"), Wheel.StableId);
			Json += FString::Printf(TEXT(",\"springMode\":%u"), static_cast<uint32>(static_cast<uint8>(Wheel.SpringSettings.Mode)));
			Json += FString::Printf(TEXT(",\"stiffnessNPerM\":%s"), *CirrovaSettingsFormatFloat(Wheel.SpringSettings.StiffnessNPerM));
			Json += FString::Printf(TEXT(",\"dampingNsPerM\":%s"), *CirrovaSettingsFormatFloat(Wheel.SpringSettings.DampingNsPerM));
			Json += FString::Printf(TEXT(",\"frequencyHz\":%s"), *CirrovaSettingsFormatFloat(Wheel.SpringSettings.FrequencyHz));
			Json += FString::Printf(TEXT(",\"dampingRatio\":%s"), *CirrovaSettingsFormatFloat(Wheel.SpringSettings.DampingRatio));
			Json += FString::Printf(TEXT(",\"stiffnessPerMass\":%s"), *CirrovaSettingsFormatFloat(Wheel.SpringSettings.StiffnessPerMass));
			Json += FString::Printf(TEXT(",\"dampingPerMass\":%s"), *CirrovaSettingsFormatFloat(Wheel.SpringSettings.DampingPerMass));
			Json += FString::Printf(TEXT(",\"geometryCompensationSetting\":%u"),
				static_cast<uint32>(static_cast<uint8>(Wheel.GeometryCompensationSetting)));
			Json += FString::Printf(TEXT(",\"useGeometryCompensation\":%s"),
				Wheel.bUseGeometryCompensation ? TEXT("true") : TEXT("false"));
			Json += FString::Printf(TEXT(",\"suspensionPreloadLengthM\":%s"),
				*CirrovaSettingsFormatFloat(Wheel.SuspensionPreloadLengthM));
			Json += FString::Printf(TEXT(",\"suspensionPreloadN\":%s"),
				*CirrovaSettingsFormatFloat(Wheel.SuspensionPreloadN));
			Json += FString::Printf(TEXT(",\"effectiveMassKg\":%s"),
				*CirrovaSettingsFormatFloat(Wheel.EffectiveMassKg));
			Json += FString::Printf(TEXT(",\"baseStiffnessNPerM\":%s"),
				*CirrovaSettingsFormatFloat(Wheel.BaseStiffnessNPerM));
			Json += FString::Printf(TEXT(",\"baseDampingNsPerM\":%s"),
				*CirrovaSettingsFormatFloat(Wheel.BaseDampingNsPerM));
			Json += FString::Printf(TEXT(",\"compressionDampingNsPerM\":%s"),
				*CirrovaSettingsFormatFloat(Wheel.CompressionDampingNsPerM));
			Json += FString::Printf(TEXT(",\"reboundDampingNsPerM\":%s"),
				*CirrovaSettingsFormatFloat(Wheel.ReboundDampingNsPerM));
			Json += FString::Printf(TEXT(",\"bumpStopStiffnessNPerM\":%s"),
				*CirrovaSettingsFormatFloat(Wheel.BumpStopStiffnessNPerM));
			Json += FString::Printf(TEXT(",\"bumpStopStartM\":%s"),
				*CirrovaSettingsFormatFloat(Wheel.BumpStopStartM));
			Json += FString::Printf(TEXT(",\"wheelAngularDamping\":%s"),
				*CirrovaSettingsFormatFloat(Wheel.WheelAngularDamping));
			Json += FString::Printf(TEXT(",\"restLengthM\":%s"), *CirrovaSettingsFormatFloat(Wheel.RestLengthM));
			Json += FString::Printf(TEXT(",\"minLengthM\":%s"), *CirrovaSettingsFormatFloat(Wheel.MinLengthM));
			Json += FString::Printf(TEXT(",\"maxLengthM\":%s"), *CirrovaSettingsFormatFloat(Wheel.MaxLengthM));
			Json += FString::Printf(TEXT(",\"enabled\":%s"), Wheel.bEnabled ? TEXT("true") : TEXT("false"));
			Json += TEXT(",\"suspensionCurve\":");
			CirrovaSettingsAppendJsonCurve(Json, Wheel.SuspensionCurve);
			Json += FString::Printf(TEXT(",\"overrideWheelBasis\":%s"), Wheel.bOverrideWheelBasis ? TEXT("true") : TEXT("false"));
			Json += TEXT(",\"wheelUpLocal\":");
			CirrovaSettingsAppendJsonVector(Json, Wheel.WheelUpLocal);
			Json += TEXT(",\"wheelForwardLocal\":");
			CirrovaSettingsAppendJsonVector(Json, Wheel.WheelForwardLocal);
			Json += TEXT(",\"steeringAxisLocal\":");
			CirrovaSettingsAppendJsonVector(Json, Wheel.SteeringAxisLocal);
			Json += FString::Printf(TEXT(",\"probeModeInherit\":%u"), static_cast<uint32>(static_cast<uint8>(Wheel.ProbeModeInherit)));
			Json += FString::Printf(TEXT(",\"probeModeOverride\":%u"), static_cast<uint32>(static_cast<uint8>(Wheel.ProbeModeOverride)));
			Json += FString::Printf(TEXT(",\"effectiveProbeMode\":%u"), static_cast<uint32>(static_cast<uint8>(Wheel.EffectiveProbeMode)));
			Json += FString::Printf(TEXT(",\"maxSlopeAngleOverrideDeg\":%s"), *CirrovaSettingsFormatFloat(Wheel.MaxSlopeAngleOverrideDeg));
			Json += FString::Printf(TEXT(",\"maxSlopeAngleDeg\":%s"), *CirrovaSettingsFormatFloat(Wheel.MaxSlopeAngleDeg));
			Json += FString::Printf(TEXT(",\"maxSlopeCos\":%s"), *CirrovaSettingsFormatFloat(Wheel.MaxSlopeCos));
			Json += TEXT(",\"longitudinalFrictionCurve\":");
			CirrovaSettingsAppendJsonCurve(Json, Wheel.LongitudinalFrictionCurve);
			Json += TEXT(",\"lateralFrictionCurve\":");
			CirrovaSettingsAppendJsonCurve(Json, Wheel.LateralFrictionCurve);
			Json += FString::Printf(TEXT(",\"probeIntervalOverride\":%d"), Wheel.ProbeIntervalOverride);
			Json += FString::Printf(TEXT(",\"suspensionForcePointMode\":%u"), static_cast<uint32>(static_cast<uint8>(Wheel.SuspensionForcePointMode)));
			Json += TEXT(",\"suspensionForcePointLocalCm\":");
			CirrovaSettingsAppendJsonVector(Json, Wheel.SuspensionForcePointLocalCm);
			Json += TEXT("}");
		}
		Json += TEXT("]");

		Json += TEXT(",\"torqueCurve\":");
		CirrovaSettingsAppendJsonCurve(Json, Settings.EngineTorqueCurve);
		Json += TEXT(",\"brakingCurve\":");
		CirrovaSettingsAppendJsonCurve(Json, Settings.EngineBrakingCurve);
		Json += TEXT(",\"steeringSpeedCurve\":");
		CirrovaSettingsAppendJsonCurve(Json, Settings.SpeedSteeringCurve);
		Json += TEXT("}");

		OutJson = MoveTemp(Json);
		OutError.Reset();
		return true;
	}

	// JSON 读取辅助

	bool CirrovaSettingsJsonGetValue(
		const TSharedPtr<FJsonObject>& Object,
		const TCHAR* Key,
		EJson JsonType,
		FString& OutError,
		const FString& Context,
		TSharedPtr<FJsonValue>& OutValue
	)
	{
		if (!Object.IsValid())
		{
			OutError = FString::Printf(TEXT("%s: 对象为空"), *Context);
			return false;
		}
		if (!Object->HasField(FString(Key)))
		{
			OutError = FString::Printf(TEXT("%s.%s: 缺少字段"), *Context, Key);
			return false;
		}
		OutValue = Object->TryGetField(FStringView(Key));
		if (!OutValue.IsValid())
		{
			OutError = FString::Printf(TEXT("%s.%s: 字段为空"), *Context, Key);
			return false;
		}
		if (OutValue->Type != JsonType)
		{
			OutError = FString::Printf(TEXT("%s.%s: 字段类型错误"), *Context, Key);
			return false;
		}
		return true;
	}

	bool CirrovaSettingsJsonGetNumber(
		const TSharedPtr<FJsonObject>& Object,
		const TCHAR* Key,
		double& OutNumber,
		FString& OutError,
		const FString& Context
	)
	{
		TSharedPtr<FJsonValue> Value;
		if (!CirrovaSettingsJsonGetValue(Object, Key, EJson::Number, OutError, Context, Value)) { return false; }
		OutNumber = Value->AsNumber();
		if (!FMath::IsFinite(OutNumber))
		{
			OutError = FString::Printf(TEXT("%s.%s: 数值非有限"), *Context, Key);
			return false;
		}
		return true;
	}

	bool CirrovaSettingsJsonGetFloat(
		const TSharedPtr<FJsonObject>& Object,
		const TCHAR* Key,
		float& OutValue,
		FString& OutError,
		const FString& Context
	)
	{
		double Number = 0.0;
		if (!CirrovaSettingsJsonGetNumber(Object, Key, Number, OutError, Context)) { return false; }
		const float Value = static_cast<float>(Number);
		if (!FMath::IsFinite(Value))
		{
			OutError = FString::Printf(TEXT("%s.%s: 浮点溢出"), *Context, Key);
			return false;
		}
		OutValue = Value;
		return true;
	}

	bool CirrovaSettingsJsonGetInt32(
		const TSharedPtr<FJsonObject>& Object,
		const TCHAR* Key,
		int32& OutValue,
		FString& OutError,
		const FString& Context
	)
	{
		double Number = 0.0;
		if (!CirrovaSettingsJsonGetNumber(Object, Key, Number, OutError, Context)) { return false; }
		if (Number < static_cast<double>(MIN_int32) || Number > static_cast<double>(MAX_int32))
		{
			OutError = FString::Printf(TEXT("%s.%s: 整数溢出"), *Context, Key);
			return false;
		}
		const int32 Truncated = static_cast<int32>(Number);
		if (static_cast<double>(Truncated) != Number)
		{
			OutError = FString::Printf(TEXT("%s.%s: 必须为整数"), *Context, Key);
			return false;
		}
		OutValue = Truncated;
		return true;
	}

	bool CirrovaSettingsJsonGetBool(
		const TSharedPtr<FJsonObject>& Object,
		const TCHAR* Key,
		bool& OutValue,
		FString& OutError,
		const FString& Context
	)
	{
		TSharedPtr<FJsonValue> Value;
		if (!CirrovaSettingsJsonGetValue(Object, Key, EJson::Boolean, OutError, Context, Value)) { return false; }
		OutValue = Value->AsBool();
		return true;
	}

	bool CirrovaSettingsJsonGetString(
		const TSharedPtr<FJsonObject>& Object,
		const TCHAR* Key,
		FString& OutValue,
		FString& OutError,
		const FString& Context
	)
	{
		TSharedPtr<FJsonValue> Value;
		if (!CirrovaSettingsJsonGetValue(Object, Key, EJson::String, OutError, Context, Value)) { return false; }
		OutValue = Value->AsString();
		return true;
	}

	bool CirrovaSettingsJsonGetU64(
		const TSharedPtr<FJsonObject>& Object,
		const TCHAR* Key,
		uint64& OutValue,
		FString& OutError,
		const FString& Context
	)
	{
		FString Text;
		if (!CirrovaSettingsJsonGetString(Object, Key, Text, OutError, Context)) { return false; }
		if (Text.IsEmpty() || Text.Len() > 20)
		{
			OutError = FString::Printf(TEXT("%s.%s: 无符号整数字符串长度非法"), *Context, Key);
			return false;
		}
		uint64 Parsed = 0;
		for (int32 Index = 0; Index < Text.Len(); ++Index)
		{
			const TCHAR Ch = Text[Index];
			if (Ch < TEXT('0') || Ch > TEXT('9'))
			{
				OutError = FString::Printf(TEXT("%s.%s: 无符号整数包含非法字符"), *Context, Key);
				return false;
			}
			const uint64 Digit = static_cast<uint64>(Ch - TEXT('0'));
			if (Parsed > (TNumericLimits<uint64>::Max() - Digit) / 10ull)
			{
				OutError = FString::Printf(TEXT("%s.%s: 无符号整数溢出"), *Context, Key);
				return false;
			}
			Parsed = Parsed * 10ull + Digit;
		}
		OutValue = Parsed;
		return true;
	}

	bool CirrovaSettingsJsonCheckKeys(
		const TSharedPtr<FJsonObject>& Object,
		const TArray<FString>& AllowedKeys,
		const FString& Context,
		FString& OutError
	)
	{
		if (!Object.IsValid())
		{
			OutError = FString::Printf(TEXT("%s: 对象为空"), *Context);
			return false;
		}
		for (const auto& Pair : Object->Values)
		{
			const FStringView KeyView = Pair.Key.ToView();
			const bool bKnown = AllowedKeys.ContainsByPredicate(
				[KeyView](const FString& Allowed)
				{
					return FStringView(Allowed) == KeyView;
				}
			);
			if (!bKnown)
			{
				OutError = FString::Printf(TEXT("%s: 未知字段 '%s'"), *Context, *FString(KeyView));
				return false;
			}
		}
		return true;
	}

	bool CirrovaSettingsJsonGetCurve(
		const TSharedPtr<FJsonObject>& Object,
		const TCHAR* Key,
		CirrovaEngine::FCirrovaCurve1D& OutCurve,
		FString& OutError,
		const FString& Context
	)
	{
		TSharedPtr<FJsonValue> Value;
		if (!CirrovaSettingsJsonGetValue(Object, Key, EJson::Array, OutError, Context, Value)) { return false; }
		const TArray<TSharedPtr<FJsonValue>>& Points = Value->AsArray();
		if (Points.Num() > CirrovaSettingsMaxCurvePoints)
		{
			OutError = FString::Printf(TEXT("%s.%s: 曲线点数 %d 超出上限"), *Context, Key, Points.Num());
			return false;
		}
		OutCurve.Points.clear();
		OutCurve.Points.reserve(Points.Num());
		for (int32 Index = 0; Index < Points.Num(); ++Index)
		{
			const TSharedPtr<FJsonValue>& PointValue = Points[Index];
			if (!PointValue.IsValid() || PointValue->Type != EJson::Object)
			{
				OutError = FString::Printf(TEXT("%s.%s[%d]: 曲线点必须为对象"), *Context, Key, Index);
				return false;
			}
			const TSharedPtr<FJsonObject> PointObject = PointValue->AsObject();
			const FString PointContext = FString::Printf(TEXT("%s.%s[%d]"), *Context, Key, Index);
			const TArray<FString> PointKeys = { TEXT("x"), TEXT("y") };
			if (!CirrovaSettingsJsonCheckKeys(PointObject, PointKeys, PointContext, OutError)) { return false; }
			CirrovaEngine::FCirrovaCurvePoint Point;
			if (!CirrovaSettingsJsonGetFloat(PointObject, TEXT("x"), Point.X, OutError, PointContext)
				|| !CirrovaSettingsJsonGetFloat(PointObject, TEXT("y"), Point.Y, OutError, PointContext))
			{
				return false;
			}
			OutCurve.Points.push_back(Point);
		}
		return true;
	}

	bool CirrovaSettingsJsonGetVector(
		const TSharedPtr<FJsonObject>& Object,
		const TCHAR* Key,
		FVector& OutVector,
		FString& OutError,
		const FString& Context
	)
	{
		TSharedPtr<FJsonValue> Value;
		if (!CirrovaSettingsJsonGetValue(Object, Key, EJson::Array, OutError, Context, Value)) { return false; }
		const TArray<TSharedPtr<FJsonValue>>& Items = Value->AsArray();
		if (Items.Num() != 3)
		{
			OutError = FString::Printf(TEXT("%s.%s: 向量必须包含 3 个分量"), *Context, Key);
			return false;
		}
		float Components[3] = { 0.0f, 0.0f, 0.0f };
		for (int32 Index = 0; Index < 3; ++Index)
		{
			if (!Items[Index].IsValid() || Items[Index]->Type != EJson::Number)
			{
				OutError = FString::Printf(TEXT("%s.%s[%d]: 必须为数字"), *Context, Key, Index);
				return false;
			}
			const double Number = Items[Index]->AsNumber();
			if (!FMath::IsFinite(Number))
			{
				OutError = FString::Printf(TEXT("%s.%s[%d]: 数值非有限"), *Context, Key, Index);
				return false;
			}
			Components[Index] = static_cast<float>(Number);
			if (!FMath::IsFinite(Components[Index]))
			{
				OutError = FString::Printf(TEXT("%s.%s[%d]: 浮点溢出"), *Context, Key, Index);
				return false;
			}
		}
		OutVector = FVector(Components[0], Components[1], Components[2]);
		return true;
	}

	bool CirrovaSettingsJsonGetIntArray(
		const TSharedPtr<FJsonObject>& Object,
		const TCHAR* Key,
		TArray<int32>& OutValues,
		FString& OutError,
		const FString& Context
	)
	{
		TSharedPtr<FJsonValue> Value;
		if (!CirrovaSettingsJsonGetValue(Object, Key, EJson::Array, OutError, Context, Value)) { return false; }
		const TArray<TSharedPtr<FJsonValue>>& Items = Value->AsArray();
		if (Items.Num() > CirrovaSettingsMaxWheelIndices)
		{
			OutError = FString::Printf(TEXT("%s.%s: 数量 %d 超出上限"), *Context, Key, Items.Num());
			return false;
		}
		OutValues.Reset();
		OutValues.Reserve(Items.Num());
		for (int32 Index = 0; Index < Items.Num(); ++Index)
		{
			if (!Items[Index].IsValid() || Items[Index]->Type != EJson::Number)
			{
				OutError = FString::Printf(TEXT("%s.%s[%d]: 必须为整数"), *Context, Key, Index);
				return false;
			}
			const double Number = Items[Index]->AsNumber();
			if (!FMath::IsFinite(Number)
				|| Number < static_cast<double>(MIN_int32) || Number > static_cast<double>(MAX_int32)
				|| static_cast<double>(static_cast<int32>(Number)) != Number)
			{
				OutError = FString::Printf(TEXT("%s.%s[%d]: 整数溢出或非法"), *Context, Key, Index);
				return false;
			}
			OutValues.Add(static_cast<int32>(Number));
		}
		return true;
	}

	bool CirrovaSettingsJsonReadAxle(
		const TSharedPtr<FJsonObject>& Object,
		const int32 AxleIndex,
		FCirrovaResolvedAxleSettings& OutAxle,
		FString& OutError
	)
	{
		const FString Context = FString::Printf(TEXT("axles[%d]"), AxleIndex);
		const TArray<FString> AllowedKeys = {
			TEXT("index"), TEXT("stableId"), TEXT("driven"), TEXT("useDifferential"),
			TEXT("differentialMaxTorque"), TEXT("axleInertia"), TEXT("torqueWeight"),
			TEXT("lsdMode"), TEXT("limitedSlipRatio"), TEXT("leftRightSplit"), TEXT("wheelIndices")
		};
		if (!CirrovaSettingsJsonCheckKeys(Object, AllowedKeys, Context, OutError)) { return false; }
		int32 LsdModeValue = 0;
		if (!CirrovaSettingsJsonGetInt32(Object, TEXT("index"), OutAxle.Index, OutError, Context)
			|| !CirrovaSettingsJsonGetInt32(Object, TEXT("stableId"), OutAxle.StableId, OutError, Context)
			|| !CirrovaSettingsJsonGetBool(Object, TEXT("driven"), OutAxle.bDriven, OutError, Context)
			|| !CirrovaSettingsJsonGetBool(Object, TEXT("useDifferential"), OutAxle.bUseDifferential, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("differentialMaxTorque"), OutAxle.DifferentialMaxTorque, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("axleInertia"), OutAxle.AxleInertia, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("torqueWeight"), OutAxle.TorqueWeight, OutError, Context)
			|| !CirrovaSettingsJsonGetInt32(Object, TEXT("lsdMode"), LsdModeValue, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("limitedSlipRatio"), OutAxle.LimitedSlipRatio, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("leftRightSplit"), OutAxle.LeftRightSplit, OutError, Context)
			|| !CirrovaSettingsJsonGetIntArray(Object, TEXT("wheelIndices"), OutAxle.WheelIndices, OutError, Context))
		{
			return false;
		}
		if (LsdModeValue < 0 || LsdModeValue > 1)
		{
			OutError = FString::Printf(TEXT("%s.lsdMode: 枚举值 %d 无效"), *Context, LsdModeValue);
			return false;
		}
		OutAxle.LsdMode = static_cast<ECirrovaLsdMode>(static_cast<uint8>(LsdModeValue));
		return true;
	}

	bool CirrovaSettingsJsonReadWheel(
		const TSharedPtr<FJsonObject>& Object,
		const int32 WheelIndex,
		FCirrovaResolvedWheelSettings& OutWheel,
		FString& OutError
	)
	{
		const FString Context = FString::Printf(TEXT("wheels[%d]"), WheelIndex);
		const TArray<FString> AllowedKeys = {
			TEXT("index"),
			TEXT("configIndex"),
			TEXT("stableId"),
			TEXT("springMode"),
			TEXT("stiffnessNPerM"),
			TEXT("dampingNsPerM"),
			TEXT("frequencyHz"),
			TEXT("dampingRatio"),
			TEXT("stiffnessPerMass"),
			TEXT("dampingPerMass"),
			TEXT("geometryCompensationSetting"),
			TEXT("useGeometryCompensation"),
			TEXT("suspensionPreloadLengthM"),
			TEXT("suspensionPreloadN"),
			TEXT("effectiveMassKg"),
			TEXT("baseStiffnessNPerM"),
			TEXT("baseDampingNsPerM"),
			TEXT("compressionDampingNsPerM"),
			TEXT("reboundDampingNsPerM"),
			TEXT("bumpStopStiffnessNPerM"),
			TEXT("bumpStopStartM"),
			TEXT("wheelAngularDamping"),
			TEXT("restLengthM"),
			TEXT("minLengthM"),
			TEXT("maxLengthM"),
			TEXT("enabled"),
			TEXT("suspensionCurve"),
			TEXT("overrideWheelBasis"),
			TEXT("wheelUpLocal"),
			TEXT("wheelForwardLocal"),
			TEXT("steeringAxisLocal"),
			TEXT("probeModeInherit"),
			TEXT("probeModeOverride"),
			TEXT("effectiveProbeMode"),
			TEXT("maxSlopeAngleOverrideDeg"),
			TEXT("maxSlopeAngleDeg"),
			TEXT("maxSlopeCos"),
			TEXT("longitudinalFrictionCurve"),
			TEXT("lateralFrictionCurve"),
			TEXT("probeIntervalOverride"),
			TEXT("suspensionForcePointMode"),
			TEXT("suspensionForcePointLocalCm")
		};
		if (!CirrovaSettingsJsonCheckKeys(Object, AllowedKeys, Context, OutError)) { return false; }

		int32 ModeValue = 0;
		int32 GeometryValue = 0;
		int32 ProbeInheritValue = 0;
		int32 ProbeOverrideValue = 0;
		int32 ProbeEffectiveValue = 0;
		int32 ForcePointModeValue = 0;
		if (!CirrovaSettingsJsonGetInt32(Object, TEXT("index"), OutWheel.Index, OutError, Context)
			|| !CirrovaSettingsJsonGetInt32(Object, TEXT("configIndex"), OutWheel.ConfigIndex, OutError, Context)
			|| !CirrovaSettingsJsonGetInt32(Object, TEXT("stableId"), OutWheel.StableId, OutError, Context)
			|| !CirrovaSettingsJsonGetInt32(Object, TEXT("springMode"), ModeValue, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("stiffnessNPerM"), OutWheel.SpringSettings.StiffnessNPerM, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("dampingNsPerM"), OutWheel.SpringSettings.DampingNsPerM, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("frequencyHz"), OutWheel.SpringSettings.FrequencyHz, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("dampingRatio"), OutWheel.SpringSettings.DampingRatio, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("stiffnessPerMass"), OutWheel.SpringSettings.StiffnessPerMass, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("dampingPerMass"), OutWheel.SpringSettings.DampingPerMass, OutError, Context)
			|| !CirrovaSettingsJsonGetInt32(Object, TEXT("geometryCompensationSetting"), GeometryValue, OutError, Context)
			|| !CirrovaSettingsJsonGetBool(Object, TEXT("useGeometryCompensation"), OutWheel.bUseGeometryCompensation, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("suspensionPreloadLengthM"), OutWheel.SuspensionPreloadLengthM, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("suspensionPreloadN"), OutWheel.SuspensionPreloadN, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("effectiveMassKg"), OutWheel.EffectiveMassKg, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("baseStiffnessNPerM"), OutWheel.BaseStiffnessNPerM, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("baseDampingNsPerM"), OutWheel.BaseDampingNsPerM, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("compressionDampingNsPerM"), OutWheel.CompressionDampingNsPerM, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("reboundDampingNsPerM"), OutWheel.ReboundDampingNsPerM, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("bumpStopStiffnessNPerM"), OutWheel.BumpStopStiffnessNPerM, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("bumpStopStartM"), OutWheel.BumpStopStartM, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("wheelAngularDamping"), OutWheel.WheelAngularDamping, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("restLengthM"), OutWheel.RestLengthM, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("minLengthM"), OutWheel.MinLengthM, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("maxLengthM"), OutWheel.MaxLengthM, OutError, Context)
			|| !CirrovaSettingsJsonGetBool(Object, TEXT("enabled"), OutWheel.bEnabled, OutError, Context)
			|| !CirrovaSettingsJsonGetCurve(Object, TEXT("suspensionCurve"), OutWheel.SuspensionCurve, OutError, Context)
			|| !CirrovaSettingsJsonGetBool(Object, TEXT("overrideWheelBasis"), OutWheel.bOverrideWheelBasis, OutError, Context)
			|| !CirrovaSettingsJsonGetVector(Object, TEXT("wheelUpLocal"), OutWheel.WheelUpLocal, OutError, Context)
			|| !CirrovaSettingsJsonGetVector(Object, TEXT("wheelForwardLocal"), OutWheel.WheelForwardLocal, OutError, Context)
			|| !CirrovaSettingsJsonGetVector(Object, TEXT("steeringAxisLocal"), OutWheel.SteeringAxisLocal, OutError, Context)
			|| !CirrovaSettingsJsonGetInt32(Object, TEXT("probeModeInherit"), ProbeInheritValue, OutError, Context)
			|| !CirrovaSettingsJsonGetInt32(Object, TEXT("probeModeOverride"), ProbeOverrideValue, OutError, Context)
			|| !CirrovaSettingsJsonGetInt32(Object, TEXT("effectiveProbeMode"), ProbeEffectiveValue, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("maxSlopeAngleOverrideDeg"), OutWheel.MaxSlopeAngleOverrideDeg, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("maxSlopeAngleDeg"), OutWheel.MaxSlopeAngleDeg, OutError, Context)
			|| !CirrovaSettingsJsonGetFloat(Object, TEXT("maxSlopeCos"), OutWheel.MaxSlopeCos, OutError, Context)
			|| !CirrovaSettingsJsonGetCurve(Object, TEXT("longitudinalFrictionCurve"), OutWheel.LongitudinalFrictionCurve, OutError, Context)
			|| !CirrovaSettingsJsonGetCurve(Object, TEXT("lateralFrictionCurve"), OutWheel.LateralFrictionCurve, OutError, Context)
			|| !CirrovaSettingsJsonGetInt32(Object, TEXT("probeIntervalOverride"), OutWheel.ProbeIntervalOverride, OutError, Context)
			|| !CirrovaSettingsJsonGetInt32(Object, TEXT("suspensionForcePointMode"), ForcePointModeValue, OutError, Context)
			|| !CirrovaSettingsJsonGetVector(Object, TEXT("suspensionForcePointLocalCm"), OutWheel.SuspensionForcePointLocalCm, OutError, Context))
		{
			return false;
		}

		if (ModeValue < 0 || ModeValue > 2)
		{
			OutError = FString::Printf(TEXT("%s.springMode: 枚举值 %d 无效"), *Context, ModeValue);
			return false;
		}
		if (GeometryValue < 0 || GeometryValue > 2)
		{
			OutError = FString::Printf(TEXT("%s.geometryCompensationSetting: 枚举值 %d 无效"), *Context, GeometryValue);
			return false;
		}
		if (ProbeInheritValue < 0 || ProbeInheritValue > 2
			|| ProbeOverrideValue < 0 || ProbeOverrideValue > 2
			|| ProbeEffectiveValue < 0 || ProbeEffectiveValue > 2)
		{
			OutError = FString::Printf(TEXT("%s: 探针模式枚举值无效"), *Context);
			return false;
		}
		if (ForcePointModeValue < 0 || ForcePointModeValue > 2)
		{
			OutError = FString::Printf(TEXT("%s.suspensionForcePointMode: 枚举值 %d 无效"), *Context, ForcePointModeValue);
			return false;
		}
		OutWheel.SpringSettings.Mode = static_cast<CirrovaEngine::ECirrovaSpringMode>(static_cast<uint8>(ModeValue));
		OutWheel.GeometryCompensationSetting = static_cast<ECirrovaInheritBool>(static_cast<uint8>(GeometryValue));
		OutWheel.ProbeModeInherit = static_cast<ECirrovaInheritBool>(static_cast<uint8>(ProbeInheritValue));
		OutWheel.ProbeModeOverride = static_cast<ECirrovaWheelProbeMode>(static_cast<uint8>(ProbeOverrideValue));
		OutWheel.EffectiveProbeMode = static_cast<ECirrovaWheelProbeMode>(static_cast<uint8>(ProbeEffectiveValue));
		OutWheel.SuspensionForcePointMode = static_cast<ECirrovaSuspensionForcePointMode>(static_cast<uint8>(ForcePointModeValue));
		return true;
	}

	bool CirrovaSettingsParseWheelSection(
		FCirrovaSettingsRecordReader& SectionReader,
		FCirrovaResolvedWheelSettings& OutWheel,
		FString& OutError
	)
	{
		auto ReadField = [&SectionReader, &OutError](const uint16 ExpectedId, const uint16 ExpectedSize) -> bool
		{
			uint16 FieldId = 0;
			uint16 FieldSize = 0;
			if (!SectionReader.ReadU16(FieldId) || !SectionReader.ReadU16(FieldSize))
			{
				OutError = TEXT("读取车轮设置字段头失败");
				return false;
			}
			if (FieldId != ExpectedId)
			{
				OutError = FString::Printf(TEXT("字段 ID %u 未知或顺序错误（期望 %u）"), FieldId, ExpectedId);
				return false;
			}
			if (FieldSize != ExpectedSize)
			{
				OutError = FString::Printf(TEXT("字段 %u 长度错误（实际 %u，期望 %u）"), FieldId, FieldSize, ExpectedSize);
				return false;
			}
			return true;
		};

		uint8 ValueU8 = 0;
		if (!ReadField(CirrovaSettingsWheelFieldIndex, 4) || !SectionReader.ReadI32(OutWheel.Index)) { OutError = TEXT("读取车轮 Index 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldConfigIndex, 4) || !SectionReader.ReadI32(OutWheel.ConfigIndex)) { OutError = TEXT("读取车轮 ConfigIndex 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldStableId, 4) || !SectionReader.ReadI32(OutWheel.StableId)) { OutError = TEXT("读取车轮 StableId 失败"); return false; }

		if (!ReadField(CirrovaSettingsWheelFieldSpringMode, 1) || !SectionReader.ReadU8(ValueU8)) { OutError = TEXT("读取 SpringMode 失败"); return false; }
		OutWheel.SpringSettings.Mode = static_cast<CirrovaEngine::ECirrovaSpringMode>(ValueU8);

		if (!ReadField(CirrovaSettingsWheelFieldStiffness, 4) || !SectionReader.ReadFloat(OutWheel.SpringSettings.StiffnessNPerM)) { OutError = TEXT("读取 StiffnessNPerM 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldDamping, 4) || !SectionReader.ReadFloat(OutWheel.SpringSettings.DampingNsPerM)) { OutError = TEXT("读取 DampingNsPerM 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldFrequencyHz, 4) || !SectionReader.ReadFloat(OutWheel.SpringSettings.FrequencyHz)) { OutError = TEXT("读取 FrequencyHz 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldDampingRatio, 4) || !SectionReader.ReadFloat(OutWheel.SpringSettings.DampingRatio)) { OutError = TEXT("读取 DampingRatio 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldStiffnessPerMass, 4) || !SectionReader.ReadFloat(OutWheel.SpringSettings.StiffnessPerMass)) { OutError = TEXT("读取 StiffnessPerMass 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldDampingPerMass, 4) || !SectionReader.ReadFloat(OutWheel.SpringSettings.DampingPerMass)) { OutError = TEXT("读取 DampingPerMass 失败"); return false; }

		if (!ReadField(CirrovaSettingsWheelFieldGeometrySetting, 1) || !SectionReader.ReadU8(ValueU8)) { OutError = TEXT("读取 GeometryCompensationSetting 失败"); return false; }
		OutWheel.GeometryCompensationSetting = static_cast<ECirrovaInheritBool>(ValueU8);

		if (!ReadField(CirrovaSettingsWheelFieldUseGeometry, 1) || !SectionReader.ReadU8(ValueU8)) { OutError = TEXT("读取 bUseGeometryCompensation 失败"); return false; }
		if (ValueU8 > 1) { OutError = TEXT("bUseGeometryCompensation 布尔值非法"); return false; }
		OutWheel.bUseGeometryCompensation = ValueU8 != 0;

		if (!ReadField(CirrovaSettingsWheelFieldPreloadLength, 4) || !SectionReader.ReadFloat(OutWheel.SuspensionPreloadLengthM)) { OutError = TEXT("读取 SuspensionPreloadLengthM 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldPreloadN, 4) || !SectionReader.ReadFloat(OutWheel.SuspensionPreloadN)) { OutError = TEXT("读取 SuspensionPreloadN 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldEffectiveMass, 4) || !SectionReader.ReadFloat(OutWheel.EffectiveMassKg)) { OutError = TEXT("读取 EffectiveMassKg 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldBaseStiffness, 4) || !SectionReader.ReadFloat(OutWheel.BaseStiffnessNPerM)) { OutError = TEXT("读取 BaseStiffnessNPerM 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldBaseDamping, 4) || !SectionReader.ReadFloat(OutWheel.BaseDampingNsPerM)) { OutError = TEXT("读取 BaseDampingNsPerM 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldCompressionDamping, 4) || !SectionReader.ReadFloat(OutWheel.CompressionDampingNsPerM)) { OutError = TEXT("读取 CompressionDampingNsPerM 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldReboundDamping, 4) || !SectionReader.ReadFloat(OutWheel.ReboundDampingNsPerM)) { OutError = TEXT("读取 ReboundDampingNsPerM 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldBumpStopStiffness, 4) || !SectionReader.ReadFloat(OutWheel.BumpStopStiffnessNPerM)) { OutError = TEXT("读取 BumpStopStiffnessNPerM 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldBumpStopStart, 4) || !SectionReader.ReadFloat(OutWheel.BumpStopStartM)) { OutError = TEXT("读取 BumpStopStartM 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldWheelAngularDamping, 4) || !SectionReader.ReadFloat(OutWheel.WheelAngularDamping)) { OutError = TEXT("读取 WheelAngularDamping 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldRestLength, 4) || !SectionReader.ReadFloat(OutWheel.RestLengthM)) { OutError = TEXT("读取 RestLengthM 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldMinLength, 4) || !SectionReader.ReadFloat(OutWheel.MinLengthM)) { OutError = TEXT("读取 MinLengthM 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldMaxLength, 4) || !SectionReader.ReadFloat(OutWheel.MaxLengthM)) { OutError = TEXT("读取 MaxLengthM 失败"); return false; }

		if (!ReadField(CirrovaSettingsWheelFieldEnabled, 1) || !SectionReader.ReadU8(ValueU8)) { OutError = TEXT("读取 bEnabled 失败"); return false; }
		if (ValueU8 > 1) { OutError = TEXT("bEnabled 布尔值非法"); return false; }
		OutWheel.bEnabled = ValueU8 != 0;

		if (!CirrovaSettingsReadCurve(SectionReader, CirrovaSettingsWheelFieldSuspensionCurve, OutWheel.SuspensionCurve, OutError, TEXT("suspensionCurve")))
		{
			return false;
		}

		if (!ReadField(CirrovaSettingsWheelFieldOverrideBasis, 1) || !SectionReader.ReadU8(ValueU8)) { OutError = TEXT("读取 bOverrideWheelBasis 失败"); return false; }
		if (ValueU8 > 1) { OutError = TEXT("bOverrideWheelBasis 布尔值非法"); return false; }
		OutWheel.bOverrideWheelBasis = ValueU8 != 0;
		if (!CirrovaSettingsReadVector(SectionReader, CirrovaSettingsWheelFieldWheelUpLocal, OutWheel.WheelUpLocal, OutError, TEXT("wheelUpLocal"))) { return false; }
		if (!CirrovaSettingsReadVector(SectionReader, CirrovaSettingsWheelFieldWheelForwardLocal, OutWheel.WheelForwardLocal, OutError, TEXT("wheelForwardLocal"))) { return false; }
		if (!CirrovaSettingsReadVector(SectionReader, CirrovaSettingsWheelFieldSteeringAxisLocal, OutWheel.SteeringAxisLocal, OutError, TEXT("steeringAxisLocal"))) { return false; }

		uint8 ProbeInherit = 0;
		uint8 ProbeOverride = 0;
		uint8 ProbeEffective = 0;
		if (!ReadField(CirrovaSettingsWheelFieldProbeModeInherit, 1) || !SectionReader.ReadU8(ProbeInherit)) { OutError = TEXT("读取 ProbeModeInherit 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldProbeModeOverride, 1) || !SectionReader.ReadU8(ProbeOverride)) { OutError = TEXT("读取 ProbeModeOverride 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldEffectiveProbeMode, 1) || !SectionReader.ReadU8(ProbeEffective)) { OutError = TEXT("读取 EffectiveProbeMode 失败"); return false; }
		OutWheel.ProbeModeInherit = static_cast<ECirrovaInheritBool>(ProbeInherit);
		OutWheel.ProbeModeOverride = static_cast<ECirrovaWheelProbeMode>(ProbeOverride);
		OutWheel.EffectiveProbeMode = static_cast<ECirrovaWheelProbeMode>(ProbeEffective);
		if (!ReadField(CirrovaSettingsWheelFieldMaxSlopeOverride, 4) || !SectionReader.ReadFloat(OutWheel.MaxSlopeAngleOverrideDeg)) { OutError = TEXT("读取 MaxSlopeAngleOverrideDeg 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldMaxSlopeAngle, 4) || !SectionReader.ReadFloat(OutWheel.MaxSlopeAngleDeg)) { OutError = TEXT("读取 MaxSlopeAngleDeg 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldMaxSlopeCos, 4) || !SectionReader.ReadFloat(OutWheel.MaxSlopeCos)) { OutError = TEXT("读取 MaxSlopeCos 失败"); return false; }
		if (!CirrovaSettingsReadCurve(SectionReader, CirrovaSettingsWheelFieldLongitudinalFrictionCurve, OutWheel.LongitudinalFrictionCurve, OutError, TEXT("longitudinalFrictionCurve"))) { return false; }
		if (!CirrovaSettingsReadCurve(SectionReader, CirrovaSettingsWheelFieldLateralFrictionCurve, OutWheel.LateralFrictionCurve, OutError, TEXT("lateralFrictionCurve"))) { return false; }
		if (!ReadField(CirrovaSettingsWheelFieldProbeIntervalOverride, 4) || !SectionReader.ReadI32(OutWheel.ProbeIntervalOverride)) { OutError = TEXT("读取 ProbeIntervalOverride 失败"); return false; }
		if (!ReadField(CirrovaSettingsWheelFieldSuspensionForcePointMode, 1) || !SectionReader.ReadU8(ValueU8)) { OutError = TEXT("读取 SuspensionForcePointMode 失败"); return false; }
		if (ValueU8 > 2) { OutError = TEXT("SuspensionForcePointMode 枚举值无效"); return false; }
		OutWheel.SuspensionForcePointMode = static_cast<ECirrovaSuspensionForcePointMode>(ValueU8);
		if (!CirrovaSettingsReadVector(SectionReader, CirrovaSettingsWheelFieldSuspensionForcePointLocal, OutWheel.SuspensionForcePointLocalCm, OutError, TEXT("suspensionForcePointLocalCm"))) { return false; }

		if (SectionReader.Remaining() != 0)
		{
			OutError = TEXT("车轮小节存在多余字节");
			return false;
		}
		return true;
	}
}

const FCirrovaResolvedWheelSettings* FindResolvedWheelSettingsByConfigIndex(
	const FCirrovaResolvedVehicleSettings& Settings,
	const int32 ConfigIndex
)
{
	for (const FCirrovaResolvedWheelSettings& Wheel : Settings.Wheels)
	{
		if (Wheel.ConfigIndex == ConfigIndex) { return &Wheel; }
	}
	return nullptr;
}

uint64 ComputeSettingsLayoutHash()
{
	static const char LayoutSchema[] =
		"FCIR;schema=7;vehicle_fields=1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,41,42;track_fields=1,2,3,4,5,6,7,8;axle_fields=1,2,3,4,5,6,7,8,9,10,11;wheel_fields=1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,41,42";
	return CirrovaSettingsFnv1a64(
		reinterpret_cast<const uint8*>(LayoutSchema),
		static_cast<int32>(sizeof(LayoutSchema) - 1)
	);
}

FCirrovaResolvedVehicleSettings BuildResolvedVehicleSettings(const UCirrovaVehicleComponent& Vehicle)
{
	FCirrovaResolvedVehicleSettings Resolved;
	Resolved.SchemaVersion = CirrovaSettingsSchemaVersionValue;
	Resolved.SimulationVersion = Vehicle.SimulationVersion;
	Resolved.bOverrideGravity = Vehicle.bOverrideGravity;
	Resolved.GravityOverrideMps2 = Vehicle.GravityOverrideMps2;
	Resolved.MaxSlopeAngleDeg = Vehicle.MaxSlopeAngleDeg;
	Resolved.CylinderConvexRadiusFraction = Vehicle.CylinderConvexRadiusFraction;
	Resolved.CylinderConvexSides = Vehicle.CylinderConvexSides;
	Resolved.FrictionCombinePolicy = Vehicle.FrictionCombinePolicy;
	Resolved.FrictionCombinePolicyObject = Vehicle.GetFrictionCombinePolicy();
	Resolved.TireMaxImpulsePolicyObject = Vehicle.GetTireMaxImpulsePolicy();
	const auto ResolveVersionInherit = [&Resolved](const ECirrovaInheritBool Value) -> bool
	{
		if (Value == ECirrovaInheritBool::Enabled) { return true; }
		if (Value == ECirrovaInheritBool::Disabled) { return false; }
		return Resolved.SimulationVersion >= 2;
	};
	Resolved.bUseTwoBodyTireConstraint = ResolveVersionInherit(Vehicle.bUseTwoBodyTireConstraint);
	Resolved.bUseSleepGating = ResolveVersionInherit(Vehicle.bUseSleepGating);
	Resolved.bUseImplicitIslandSolve = ResolveVersionInherit(Vehicle.bUseImplicitIslandSolve);
	Resolved.bUseShiftGates = ResolveVersionInherit(Vehicle.bUseShiftGates);
	Resolved.SleepWheelOmegaThresholdRadPerSec = Vehicle.SleepWheelOmegaThresholdRadPerSec;
	Resolved.ClutchReleaseTime = Vehicle.ClutchReleaseTime;
	Resolved.ShiftLatencyTime = Vehicle.ShiftLatencyTime;
	Resolved.ShiftUpSlipGateThreshold = Vehicle.ShiftUpSlipGateThreshold;
	Resolved.EngineAngularDamping = Vehicle.EngineAngularDamping;
	Resolved.ActiveProbeInterval = Vehicle.ActiveProbeInterval;
	Resolved.InactiveProbeInterval = Vehicle.InactiveProbeInterval;
	Resolved.PredictionMaxAgeSteps = Vehicle.PredictionMaxAgeSteps;
	Resolved.LeanAssist = Vehicle.LeanAssist;
	Resolved.bTrackedVehicle = Vehicle.bTrackedVehicle;
	Resolved.bEnablePivotTurnSteer = Vehicle.bEnablePivotTurnSteer;
	Resolved.TrackPivotSpeedThresholdMps = Vehicle.TrackPivotSpeedThresholdMps;
	Resolved.TrackPivotRatio = Vehicle.TrackPivotRatio;
	Resolved.Tracks = Vehicle.Tracks;
	Resolved.StepHooks = FCirrovaSettingsAccess::GetStepHooks(Vehicle);
	Resolved.Axles.Reserve(Vehicle.Axles.Num());
	for (int32 AxleIndex = 0; AxleIndex < Vehicle.Axles.Num(); ++AxleIndex)
	{
		const FCirrovaAxleConfig& Source = Vehicle.Axles[AxleIndex];
		FCirrovaResolvedAxleSettings Axle;
		Axle.Index = AxleIndex;
		Axle.StableId = Source.StableId >= 0 ? Source.StableId : AxleIndex;
		Axle.WheelIndices = Source.WheelIndices;
		Axle.bDriven = Source.bDriven;
		Axle.bUseDifferential = Source.bUseDifferential;
		Axle.DifferentialMaxTorque = Source.DifferentialMaxTorque;
		Axle.AxleInertia = Source.AxleInertia;
		Axle.TorqueWeight = Source.TorqueWeight;
		Axle.LsdMode = Source.LsdMode;
		Axle.LimitedSlipRatio = Source.LimitedSlipRatio;
		Axle.LeftRightSplit = Source.LeftRightSplit;
		Resolved.Axles.Add(MoveTemp(Axle));
	}

	const float RawChassisMass = FCirrovaSettingsAccess::GetChassisMassKg(Vehicle);
	Resolved.ChassisMassKg = FMath::IsFinite(RawChassisMass) ? FMath::Max(RawChassisMass, 0.0f) : 0.0f;

	const int32 WheelCount = Vehicle.WheelConfigs.Num();
	int32 EnabledWheelCount = 0;
	for (int32 WheelIndex = 0; WheelIndex < WheelCount; ++WheelIndex)
	{
		if (Vehicle.IsWheelEnabled(WheelIndex)) { ++EnabledWheelCount; }
	}
	const int32 EffectiveWheelDivisor = FMath::Max(EnabledWheelCount > 0 ? EnabledWheelCount : WheelCount, 1);
	const float EffectiveMassKg = (Resolved.ChassisMassKg > 0.0f && FMath::IsFinite(Resolved.ChassisMassKg))
		? Resolved.ChassisMassKg / static_cast<float>(EffectiveWheelDivisor)
		: 1.0f;

	Resolved.Wheels.Reserve(WheelCount);
	for (int32 WheelIndex = 0; WheelIndex < WheelCount; ++WheelIndex)
	{
		const FCirrovaWheelConfig& Config = Vehicle.WheelConfigs[WheelIndex];
		FCirrovaResolvedWheelSettings Wheel;
		Wheel.Index = WheelIndex;
		Wheel.ConfigIndex = WheelIndex;
		Wheel.StableId = Config.StableId >= 0 ? Config.StableId : WheelIndex;
		Wheel.bEnabled = Vehicle.IsWheelEnabled(WheelIndex);

		Wheel.SpringSettings.Mode =
			static_cast<CirrovaEngine::ECirrovaSpringMode>(static_cast<uint8>(Config.SpringMode));
		Wheel.SpringSettings.StiffnessNPerM = Config.SuspensionStiffness;
		Wheel.SpringSettings.DampingNsPerM = Config.SuspensionDamping;
		Wheel.SpringSettings.FrequencyHz = Config.SuspensionFrequencyHz;
		Wheel.SpringSettings.DampingRatio = Config.SuspensionDampingRatio;
		Wheel.SpringSettings.StiffnessPerMass = Config.SuspensionStiffnessPerMass;
		Wheel.SpringSettings.DampingPerMass = Config.SuspensionDampingPerMass;

		Wheel.GeometryCompensationSetting = Config.bUseGeometryCompensation;
		if (Config.bUseGeometryCompensation == ECirrovaInheritBool::Enabled)
		{
			Wheel.bUseGeometryCompensation = true;
		}
		else if (Config.bUseGeometryCompensation == ECirrovaInheritBool::Disabled)
		{
			Wheel.bUseGeometryCompensation = false;
		}
		else
		{
			Wheel.bUseGeometryCompensation = Resolved.SimulationVersion >= 2;
		}

		Wheel.SuspensionPreloadLengthM = Config.SuspensionPreloadLengthM;
		Wheel.SuspensionPreloadN = Config.SuspensionPreload;
		Wheel.EffectiveMassKg = EffectiveMassKg;
		CirrovaEngine::ConvertSpringToStiffnessDamping(
			Wheel.SpringSettings,
			EffectiveMassKg,
			Wheel.BaseStiffnessNPerM,
			Wheel.BaseDampingNsPerM
		);
		Wheel.CompressionDampingNsPerM = Config.CompressionDamping;
		Wheel.ReboundDampingNsPerM = Config.ReboundDamping;
		Wheel.BumpStopStiffnessNPerM = Config.BumpStopStiffness;
		Wheel.BumpStopStartM = Config.BumpStopStart;
		Wheel.WheelAngularDamping = Config.WheelAngularDamping;
		Wheel.RestLengthM = Config.SuspensionRestLength;
		Wheel.MinLengthM = Config.SuspensionMinLength;
		Wheel.MaxLengthM = Config.SuspensionMaxLength;

		Wheel.SuspensionCurve.Points.reserve(static_cast<size_t>(Config.SuspensionCurve.Num()));
		for (const FCirrovaSuspensionCurvePoint& Point : Config.SuspensionCurve)
		{
			CirrovaEngine::FCirrovaCurvePoint CurvePoint;
			CurvePoint.X = Point.Compression;
			CurvePoint.Y = Point.StiffnessScale;
			Wheel.SuspensionCurve.Points.push_back(CurvePoint);
		}
		Wheel.LongitudinalFrictionCurve.Points.reserve(static_cast<size_t>(Config.Tire.LongitudinalFrictionCurve.Num()));
		for (const FCirrovaFrictionCurvePoint& Point : Config.Tire.LongitudinalFrictionCurve)
		{
			CirrovaEngine::FCirrovaCurvePoint CurvePoint;
			CurvePoint.X = Point.X;
			CurvePoint.Y = Point.Y;
			Wheel.LongitudinalFrictionCurve.Points.push_back(CurvePoint);
		}
		Wheel.LateralFrictionCurve.Points.reserve(static_cast<size_t>(Config.Tire.LateralFrictionCurve.Num()));
		for (const FCirrovaFrictionCurvePoint& Point : Config.Tire.LateralFrictionCurve)
		{
			CirrovaEngine::FCirrovaCurvePoint CurvePoint;
			CurvePoint.X = Point.X;
			CurvePoint.Y = Point.Y;
			Wheel.LateralFrictionCurve.Points.push_back(CurvePoint);
		}

		Wheel.bOverrideWheelBasis = Config.Slot.bOverrideWheelBasis;
		Wheel.WheelUpLocal = Config.Slot.WheelUpLocal;
		Wheel.WheelForwardLocal = Config.Slot.WheelForwardLocal;
		Wheel.SteeringAxisLocal = Config.Slot.SteeringAxisLocal;
		Wheel.ProbeModeInherit = Config.Slot.bProbeModeInherit;
		Wheel.ProbeModeOverride = Config.Slot.ProbeModeOverride;
		Wheel.EffectiveProbeMode = Config.Slot.bProbeModeInherit == ECirrovaInheritBool::Inherit
			? Vehicle.WheelProbeMode
			: Config.Slot.ProbeModeOverride;
		Wheel.MaxSlopeAngleOverrideDeg = Config.Slot.MaxSlopeAngleOverrideDeg;
		Wheel.MaxSlopeAngleDeg = (FMath::IsFinite(Config.Slot.MaxSlopeAngleOverrideDeg)
			&& Config.Slot.MaxSlopeAngleOverrideDeg > 0.0f)
			? Config.Slot.MaxSlopeAngleOverrideDeg
			: Vehicle.MaxSlopeAngleDeg;
		Wheel.MaxSlopeCos = CirrovaSettingsComputeMaxSlopeCos(Wheel.MaxSlopeAngleDeg);
		Wheel.ProbeIntervalOverride = Config.Slot.ProbeIntervalOverride;
		Wheel.SuspensionForcePointMode = Config.Slot.SuspensionForcePointMode;
		Wheel.SuspensionForcePointLocalCm = Config.Slot.SuspensionForcePointLocalCm;

		Resolved.Wheels.Add(MoveTemp(Wheel));
	}

	Resolved.EngineTorqueCurve.Points.reserve(static_cast<size_t>(Vehicle.EngineTorqueCurve.Num()));
	for (const FCirrovaEngineCurvePoint& Point : Vehicle.EngineTorqueCurve)
	{
		CirrovaEngine::FCirrovaCurvePoint CurvePoint;
		CurvePoint.X = Point.RPM;
		CurvePoint.Y = Point.TorqueScale;
		Resolved.EngineTorqueCurve.Points.push_back(CurvePoint);
	}
	Resolved.EngineBrakingCurve.Points.reserve(static_cast<size_t>(Vehicle.EngineBrakingCurve.Num()));
	for (const FCirrovaEngineBrakingPoint& Point : Vehicle.EngineBrakingCurve)
	{
		CirrovaEngine::FCirrovaCurvePoint CurvePoint;
		CurvePoint.X = Point.RPM;
		CurvePoint.Y = Point.Torque;
		Resolved.EngineBrakingCurve.Points.push_back(CurvePoint);
	}
	Resolved.SpeedSteeringCurve.Points.reserve(static_cast<size_t>(Vehicle.SpeedSteeringCurve.Num()));
	for (const FCirrovaSpeedSteeringPoint& Point : Vehicle.SpeedSteeringCurve)
	{
		CirrovaEngine::FCirrovaCurvePoint CurvePoint;
		CurvePoint.X = Point.SpeedKmh;
		CurvePoint.Y = Point.Scale;
		Resolved.SpeedSteeringCurve.Points.push_back(CurvePoint);
	}

	Resolved.LayoutHash = ComputeSettingsLayoutHash();
	TArray<uint8> Payload;
	FString PayloadError;
	if (CirrovaSettingsEncodePayload(Resolved, Payload, PayloadError))
	{
		Resolved.ContentHash = CirrovaSettingsComputeContentHash(
			static_cast<uint16>(Resolved.SimulationVersion),
			Payload
		);
		FString JsonError;
		FString Json;
		if (CirrovaSettingsEncodeJsonInternal(
			Resolved,
			static_cast<uint32>(Payload.Num()),
			Resolved.LayoutHash,
			Resolved.ContentHash,
			Json,
			JsonError))
		{
			Resolved.CanonicalJson = MoveTemp(Json);
		}
	}
	return Resolved;
}

bool ValidateResolvedSettings(const FCirrovaResolvedVehicleSettings& Settings, FString& OutError)
{
	TArray<FString> Errors;

	auto AddError = [&Errors](const FString& Message)
	{
		Errors.Add(Message);
	};

	if (Settings.SchemaVersion != CirrovaSettingsSchemaVersionValue)
	{
		AddError(FString::Printf(
			TEXT("Vehicle.SchemaVersion: 必须为 %u（当前 %u）"),
			static_cast<uint32>(CirrovaSettingsSchemaVersionValue),
			static_cast<uint32>(Settings.SchemaVersion)
		));
	}
	if (Settings.SimulationVersion != 1 && Settings.SimulationVersion != 2)
	{
		AddError(FString::Printf(
			TEXT("Vehicle.SimulationVersion: 必须为 1 或 2（当前 %d）"),
			Settings.SimulationVersion
		));
	}
	if (!FMath::IsFinite(Settings.ChassisMassKg) || Settings.ChassisMassKg < 0.0f)
	{
		AddError(TEXT("Vehicle.ChassisMassKg: 必须为非负有限值"));
	}
	if (!CirrovaSettingsIsFiniteVector(Settings.GravityOverrideMps2))
	{
		AddError(TEXT("Vehicle.GravityOverrideMps2: 必须为有限向量"));
	}
	else if (Settings.bOverrideGravity && CirrovaSettingsVectorLength(Settings.GravityOverrideMps2) > 10000.0f)
	{
		AddError(TEXT("Vehicle.GravityOverrideMps2: 幅度不得超限 10000 m/s²"));
	}
	if (!FMath::IsFinite(Settings.MaxSlopeAngleDeg) || Settings.MaxSlopeAngleDeg < 0.0f || Settings.MaxSlopeAngleDeg > 90.0f)
	{
		AddError(TEXT("Vehicle.MaxSlopeAngleDeg: 必须在 [0, 90] 度内"));
	}
	if (!FMath::IsFinite(Settings.CylinderConvexRadiusFraction)
		|| Settings.CylinderConvexRadiusFraction < 0.0f || Settings.CylinderConvexRadiusFraction > 1.0f)
	{
		AddError(TEXT("Vehicle.CylinderConvexRadiusFraction: 必须在 [0, 1] 内"));
	}
	if (Settings.CylinderConvexSides < 6 || Settings.CylinderConvexSides > 32)
	{
		AddError(TEXT("Vehicle.CylinderConvexSides: 必须在 [6, 32] 内"));
	}
	if (static_cast<uint8>(Settings.FrictionCombinePolicy) > 6)
	{
		AddError(TEXT("Vehicle.FrictionCombinePolicy: 枚举值无效"));
	}
	if (!FMath::IsFinite(Settings.SleepWheelOmegaThresholdRadPerSec) || Settings.SleepWheelOmegaThresholdRadPerSec < 0.0f)
	{
		AddError(TEXT("Vehicle.SleepWheelOmegaThresholdRadPerSec: 必须为非负有限值"));
	}
	if (!FMath::IsFinite(Settings.ClutchReleaseTime) || Settings.ClutchReleaseTime < 0.0f)
	{
		AddError(TEXT("Vehicle.ClutchReleaseTime: 必须为非负有限值"));
	}
	if (!FMath::IsFinite(Settings.ShiftLatencyTime) || Settings.ShiftLatencyTime < 0.0f)
	{
		AddError(TEXT("Vehicle.ShiftLatencyTime: 必须为非负有限值"));
	}
	if (!FMath::IsFinite(Settings.ShiftUpSlipGateThreshold) || Settings.ShiftUpSlipGateThreshold < 0.0f)
	{
		AddError(TEXT("Vehicle.ShiftUpSlipGateThreshold: 必须为非负有限值"));
	}
	if (!FMath::IsFinite(Settings.EngineAngularDamping) || Settings.EngineAngularDamping < 0.0f)
	{
		AddError(TEXT("Vehicle.EngineAngularDamping: 必须为非负有限值"));
	}
	if (Settings.ActiveProbeInterval < 0 || Settings.ActiveProbeInterval > 1000)
	{
		AddError(TEXT("Vehicle.ActiveProbeInterval: 必须在 [0, 1000] 内"));
	}
	if (Settings.InactiveProbeInterval < 0 || Settings.InactiveProbeInterval > 1000)
	{
		AddError(TEXT("Vehicle.InactiveProbeInterval: 必须在 [0, 1000] 内"));
	}
	if (Settings.PredictionMaxAgeSteps < 0)
	{
		AddError(TEXT("Vehicle.PredictionMaxAgeSteps: 必须为非负整数"));
	}
	{
		const FCirrovaLeanAssistConfig& Lean = Settings.LeanAssist;
		if (!FMath::IsFinite(Lean.MaxLeanAngleDeg) || Lean.MaxLeanAngleDeg <= 0.0f || Lean.MaxLeanAngleDeg > 89.0f)
		{
			AddError(TEXT("Vehicle.LeanAssist.MaxLeanAngleDeg: 必须在 (0, 89] 度内"));
		}
		if (!FMath::IsFinite(Lean.LeanSpringConstant) || Lean.LeanSpringConstant < 0.0f)
		{
			AddError(TEXT("Vehicle.LeanAssist.LeanSpringConstant: 必须为非负有限值"));
		}
		if (!FMath::IsFinite(Lean.LeanSpringDamping) || Lean.LeanSpringDamping < 0.0f)
		{
			AddError(TEXT("Vehicle.LeanAssist.LeanSpringDamping: 必须为非负有限值"));
		}
		if (!FMath::IsFinite(Lean.LeanSpringIntegrationCoefficient) || Lean.LeanSpringIntegrationCoefficient < 0.0f)
		{
			AddError(TEXT("Vehicle.LeanAssist.LeanSpringIntegrationCoefficient: 必须为非负有限值"));
		}
		if (!FMath::IsFinite(Lean.LeanSpringIntegrationCoefficientDecay) || Lean.LeanSpringIntegrationCoefficientDecay < 0.0f)
		{
			AddError(TEXT("Vehicle.LeanAssist.LeanSpringIntegrationCoefficientDecay: 必须为非负有限值"));
		}
		if (!FMath::IsFinite(Lean.LeanSmoothingFactor) || Lean.LeanSmoothingFactor < 0.0f || Lean.LeanSmoothingFactor > 1.0f)
		{
			AddError(TEXT("Vehicle.LeanAssist.LeanSmoothingFactor: 必须在 [0, 1] 内"));
		}
		if (!FMath::IsFinite(Lean.LeanSmoothingTimeConstant) || Lean.LeanSmoothingTimeConstant < 0.0f)
		{
			AddError(TEXT("Vehicle.LeanAssist.LeanSmoothingTimeConstant: 必须为非负有限值"));
		}
		if (!FMath::IsFinite(Lean.LeanSteeringLimitSafety) || Lean.LeanSteeringLimitSafety <= 0.0f || Lean.LeanSteeringLimitSafety > 1.0f)
		{
			AddError(TEXT("Vehicle.LeanAssist.LeanSteeringLimitSafety: 必须在 (0, 1] 内"));
		}
		if (!FMath::IsFinite(Lean.MaxLeanAssistTorqueNm) || Lean.MaxLeanAssistTorqueNm < 0.0f)
		{
			AddError(TEXT("Vehicle.LeanAssist.MaxLeanAssistTorqueNm: 必须为非负有限值"));
		}
		if (!FMath::IsFinite(Lean.LeanWheelBaseOverrideCm) || Lean.LeanWheelBaseOverrideCm < 0.0f)
		{
			AddError(TEXT("Vehicle.LeanAssist.LeanWheelBaseOverrideCm: 必须为非负有限值"));
		}
		if (Lean.bEnabled)
		{
			int32 LeanWheelCount = 0;
			for (const FCirrovaResolvedWheelSettings& Wheel : Settings.Wheels)
			{
				if (Wheel.bEnabled) { ++LeanWheelCount; }
			}
			if (Lean.LeanWheelBaseOverrideCm > 0.0f)
			{
				if (LeanWheelCount < 1)
				{
					AddError(TEXT("Vehicle.LeanAssist: 启用倾角辅助至少需要 1 个启用车轮"));
				}
			}
			else if (LeanWheelCount < 2)
			{
				AddError(TEXT("Vehicle.LeanAssist: 启用倾角辅助至少需要 2 个车轮（或配置轴距覆盖）"));
			}
		}
	}
	TSet<int32> ResolvedWheelConfigIndices;
	TSet<int32> ResolvedAxleStableIds;
	for (const FCirrovaResolvedWheelSettings& Wheel : Settings.Wheels)
	{
		if (Wheel.ConfigIndex >= 0 && ResolvedWheelConfigIndices.Contains(Wheel.ConfigIndex))
		{
			AddError(FString::Printf(TEXT("Wheel ConfigIndex: %d 重复"), Wheel.ConfigIndex));
		}
		if (Wheel.ConfigIndex >= 0) { ResolvedWheelConfigIndices.Add(Wheel.ConfigIndex); }
	}
	if (Settings.Axles.Num() > CirrovaSettingsMaxAxles)
	{
		AddError(FString::Printf(TEXT("Vehicle.Axles: 轴数量 %d 超出上限"), Settings.Axles.Num()));
	}
	for (int32 AxleIndex = 0; AxleIndex < Settings.Axles.Num(); ++AxleIndex)
	{
		const FCirrovaResolvedAxleSettings& Axle = Settings.Axles[AxleIndex];
		if (Axle.StableId < 0)
		{
			AddError(FString::Printf(TEXT("Axle[%d].StableId: 必须为非负整数"), AxleIndex));
		}
		else if (ResolvedAxleStableIds.Contains(Axle.StableId))
		{
			AddError(FString::Printf(TEXT("Axle[%d].StableId: 稳定标识 %d 重复"), AxleIndex, Axle.StableId));
		}
		else
		{
			ResolvedAxleStableIds.Add(Axle.StableId);
		}
		if (Axle.WheelIndices.Num() > CirrovaSettingsMaxWheelIndices)
		{
			AddError(FString::Printf(TEXT("Axle[%d].WheelIndices: 数量 %d 超出上限"),
				AxleIndex, Axle.WheelIndices.Num()));
		}
		for (const int32 ConfigIndex : Axle.WheelIndices)
		{
			if (!ResolvedWheelConfigIndices.Contains(ConfigIndex))
			{
				AddError(FString::Printf(TEXT("Axle[%d].WheelIndices: 配置索引 %d 不存在"), AxleIndex, ConfigIndex));
			}
		}
		if (Axle.Index != AxleIndex)
		{
			AddError(FString::Printf(TEXT("Axle[%d].Index: 索引与顺序不一致"), AxleIndex));
		}
		if (static_cast<uint8>(Axle.LsdMode) > 1)
		{
			AddError(FString::Printf(TEXT("Axle[%d].LsdMode: 枚举值无效"), AxleIndex));
		}
		if (!FMath::IsFinite(Axle.LimitedSlipRatio) || Axle.LimitedSlipRatio <= 1.0f)
		{
			AddError(FString::Printf(TEXT("Axle[%d].LimitedSlipRatio: 必须为大于 1 的有限值"), AxleIndex));
		}
		if (!FMath::IsFinite(Axle.LeftRightSplit) || Axle.LeftRightSplit < 0.0f || Axle.LeftRightSplit > 1.0f)
		{
			AddError(FString::Printf(TEXT("Axle[%d].LeftRightSplit: 必须在 [0, 1] 内"), AxleIndex));
		}
		if (!FMath::IsFinite(Axle.DifferentialMaxTorque) || Axle.DifferentialMaxTorque < 0.0f
			|| !FMath::IsFinite(Axle.AxleInertia) || Axle.AxleInertia < 0.0f
			|| !FMath::IsFinite(Axle.TorqueWeight) || Axle.TorqueWeight < 0.0f)
		{
			AddError(FString::Printf(TEXT("Axle[%d]: 限滑扭矩/惯量/权重必须为非负有限值"), AxleIndex));
		}
	}
	if (!FMath::IsFinite(Settings.TrackPivotSpeedThresholdMps) || Settings.TrackPivotSpeedThresholdMps < 0.0f
		|| !FMath::IsFinite(Settings.TrackPivotRatio) || Settings.TrackPivotRatio < -1.0f || Settings.TrackPivotRatio > 1.0f)
	{
		AddError(TEXT("Vehicle.TrackPivot: 阈值须为非负有限值，履带比须在 [-1, 1] 内"));
	}
	if (Settings.Tracks.Num() > CirrovaSettingsMaxTracks)
	{
		AddError(FString::Printf(TEXT("Vehicle.Tracks: 履带数量 %d 超出上限"), Settings.Tracks.Num()));
	}
	TSet<int32> TrackStableIds;
	TSet<int32> CoveredConfigIndices;
	for (int32 TrackIndex = 0; TrackIndex < Settings.Tracks.Num(); ++TrackIndex)
	{
		const FCirrovaTrackConfig& Track = Settings.Tracks[TrackIndex];
		const int32 StableId = Track.StableId >= 0 ? Track.StableId : TrackIndex;
		if (TrackStableIds.Contains(StableId))
		{
			AddError(FString::Printf(TEXT("Vehicle.Tracks[%d].StableId: 稳定标识 %d 重复"), TrackIndex, StableId));
		}
		TrackStableIds.Add(StableId);
		if (static_cast<uint8>(Track.TrackSide) > 1)
		{
			AddError(FString::Printf(TEXT("Vehicle.Tracks[%d].TrackSide: 枚举值无效"), TrackIndex));
		}
		if (Track.WheelIndices.Num() > CirrovaSettingsMaxWheelIndices)
		{
			AddError(FString::Printf(TEXT("Vehicle.Tracks[%d].WheelIndices: 数量 %d 超出上限"),
				TrackIndex, Track.WheelIndices.Num()));
		}
		if (!FMath::IsFinite(Track.InertiaKgM2) || Track.InertiaKgM2 < 0.0f
			|| !FMath::IsFinite(Track.AngularDamping) || Track.AngularDamping < 0.0f
			|| !FMath::IsFinite(Track.MaxBrakeTorqueNm) || Track.MaxBrakeTorqueNm < 0.0f
			|| !FMath::IsFinite(Track.DifferentialRatio) || Track.DifferentialRatio <= 0.0f)
		{
			AddError(FString::Printf(TEXT("Vehicle.Tracks[%d]: 惯量/阻尼/制动/差速比参数无效"), TrackIndex));
		}
		const ECirrovaTrackSide ExpectedSide = TrackIndex == 0
			? ECirrovaTrackSide::Left : ECirrovaTrackSide::Right;
		if (Settings.bTrackedVehicle)
		{
			if (Track.TrackSide != ExpectedSide)
			{
				AddError(FString::Printf(TEXT("Vehicle.Tracks[%d].TrackSide: 与数组位置不一致"), TrackIndex));
			}
			if (Track.WheelIndices.IsEmpty())
			{
				AddError(FString::Printf(TEXT("Vehicle.Tracks[%d].WheelIndices: 不能为空"), TrackIndex));
			}
		}
		bool bDrivenInList = false;
		for (const int32 ConfigIndex : Track.WheelIndices)
		{
			if (Settings.Wheels.IndexOfByPredicate([ConfigIndex](const FCirrovaResolvedWheelSettings& Wheel)
				{ return Wheel.ConfigIndex == ConfigIndex; }) == INDEX_NONE)
			{
				AddError(FString::Printf(TEXT("Vehicle.Tracks[%d].WheelIndices: 配置索引 %d 不存在"), TrackIndex, ConfigIndex));
			}
			if (CoveredConfigIndices.Contains(ConfigIndex))
			{
				AddError(FString::Printf(TEXT("Vehicle.Tracks[%d].WheelIndices: 配置索引 %d 被重复引用"), TrackIndex, ConfigIndex));
			}
			CoveredConfigIndices.Add(ConfigIndex);
			if (ConfigIndex == Track.DrivenWheelIndex) { bDrivenInList = true; }
		}
		if (Settings.bTrackedVehicle && !bDrivenInList)
		{
			AddError(FString::Printf(TEXT("Vehicle.Tracks[%d].DrivenWheelIndex: 主动轮不在 WheelIndices 内"), TrackIndex));
		}
	}
	if (Settings.bTrackedVehicle)
	{
		if (!Settings.Axles.IsEmpty())
		{
			AddError(TEXT("Vehicle.Axles: 履带载具模式下 Axles 必须为空"));
		}
		if (Settings.Tracks.Num() != 2)
		{
			AddError(FString::Printf(TEXT("Vehicle.Tracks: 履带载具需要恰好 2 条履带（当前 %d）"), Settings.Tracks.Num()));
		}
		for (const FCirrovaResolvedWheelSettings& Wheel : Settings.Wheels)
		{
			if (Wheel.bEnabled && !CoveredConfigIndices.Contains(Wheel.ConfigIndex))
			{
				AddError(FString::Printf(TEXT("Vehicle.Tracks: 活跃车轮配置索引 %d 未被履带覆盖"), Wheel.ConfigIndex));
			}
		}
	}
	if (Settings.Wheels.IsEmpty())
	{
		AddError(TEXT("Vehicle.Wheels: 至少需要一个车轮配置"));
	}
	else if (Settings.Wheels.Num() > CirrovaSettingsMaxWheels)
	{
		AddError(FString::Printf(TEXT("Vehicle.Wheels: 车轮数量 %d 超出上限"), Settings.Wheels.Num()));
	}

	TSet<int32> SeenStableIds;
	for (int32 WheelIndex = 0; WheelIndex < Settings.Wheels.Num(); ++WheelIndex)
	{
		const FCirrovaResolvedWheelSettings& Wheel = Settings.Wheels[WheelIndex];
		const FString Prefix = FString::Printf(
			TEXT("Wheel[%d] (StableId=%d, ConfigIndex=%d)"),
			WheelIndex,
			Wheel.StableId,
			Wheel.ConfigIndex
		);

		if (Wheel.Index != WheelIndex)
		{
			AddError(FString::Printf(
				TEXT("%s.Index: 索引与顺序不一致（记录值 %d，期望 %d）"),
				*Prefix,
				Wheel.Index,
				WheelIndex
			));
		}
		if (Wheel.ConfigIndex < 0)
		{
			AddError(FString::Printf(TEXT("%s.ConfigIndex: 必须为非负整数"), *Prefix));
		}
		else if (Wheel.ConfigIndex >= Settings.Wheels.Num())
		{
			AddError(FString::Printf(TEXT("%s.ConfigIndex: 超出车轮数量 %d"), *Prefix, Settings.Wheels.Num()));
		}
		if (Wheel.StableId < 0)
		{
			AddError(FString::Printf(TEXT("%s.StableId: 必须为非负整数"), *Prefix));
		}
		else if (SeenStableIds.Contains(Wheel.StableId))
		{
			AddError(FString::Printf(TEXT("%s.StableId: 稳定标识 %d 重复"), *Prefix, Wheel.StableId));
		}
		else
		{
			SeenStableIds.Add(Wheel.StableId);
		}

		if (!FMath::IsFinite(Wheel.SpringSettings.StiffnessNPerM)
			|| !FMath::IsFinite(Wheel.SpringSettings.DampingNsPerM)
			|| !FMath::IsFinite(Wheel.SpringSettings.FrequencyHz)
			|| !FMath::IsFinite(Wheel.SpringSettings.DampingRatio)
			|| !FMath::IsFinite(Wheel.SpringSettings.StiffnessPerMass)
			|| !FMath::IsFinite(Wheel.SpringSettings.DampingPerMass))
		{
			AddError(FString::Printf(TEXT("%s.SpringSettings: 弹簧各模式参数字段必须为有限值"), *Prefix));
		}
		else if (Wheel.SpringSettings.StiffnessNPerM < 0.0f || Wheel.SpringSettings.DampingNsPerM < 0.0f)
		{
			AddError(FString::Printf(TEXT("%s.SpringSettings: 刚度与阻尼必须为非负值"), *Prefix));
		}

		const int32 ModeValue = static_cast<int32>(static_cast<uint8>(Wheel.SpringSettings.Mode));
		switch (ModeValue)
		{
		case 0: // RawStiffnessDamping
			if (!FMath::IsFinite(Wheel.SpringSettings.StiffnessNPerM) || Wheel.SpringSettings.StiffnessNPerM <= 0.0f)
			{
				AddError(FString::Printf(
					TEXT("%s.SpringSettings.StiffnessNPerM: Raw 模式刚度必须为有限正数（当前 %f）"),
					*Prefix,
					Wheel.SpringSettings.StiffnessNPerM
				));
			}
			if (!FMath::IsFinite(Wheel.SpringSettings.DampingNsPerM) || Wheel.SpringSettings.DampingNsPerM < 0.0f)
			{
				AddError(FString::Printf(
					TEXT("%s.SpringSettings.DampingNsPerM: Raw 模式阻尼必须为非负有限值（当前 %f）"),
					*Prefix,
					Wheel.SpringSettings.DampingNsPerM
				));
			}
			break;
		case 1: // FrequencyAndDamping
			if (!FMath::IsFinite(Wheel.SpringSettings.FrequencyHz) || Wheel.SpringSettings.FrequencyHz <= 0.0f)
			{
				AddError(FString::Printf(
					TEXT("%s.SpringSettings.FrequencyHz: 频率必须为有限正数（当前 %f）"),
					*Prefix,
					Wheel.SpringSettings.FrequencyHz
				));
			}
			if (!FMath::IsFinite(Wheel.SpringSettings.DampingRatio) || Wheel.SpringSettings.DampingRatio < 0.0f)
			{
				AddError(FString::Printf(
					TEXT("%s.SpringSettings.DampingRatio: 阻尼比必须为非负有限值（当前 %f）"),
					*Prefix,
					Wheel.SpringSettings.DampingRatio
				));
			}
			break;
		case 2: // MassNormalizedStiffnessAndDamping
			if (!FMath::IsFinite(Wheel.SpringSettings.StiffnessPerMass) || Wheel.SpringSettings.StiffnessPerMass <= 0.0f)
			{
				AddError(FString::Printf(
					TEXT("%s.SpringSettings.StiffnessPerMass: 单位质量刚度必须为有限正数（当前 %f）"),
					*Prefix,
					Wheel.SpringSettings.StiffnessPerMass
				));
			}
			if (!FMath::IsFinite(Wheel.SpringSettings.DampingPerMass) || Wheel.SpringSettings.DampingPerMass < 0.0f)
			{
				AddError(FString::Printf(
					TEXT("%s.SpringSettings.DampingPerMass: 单位质量阻尼必须为非负有限值（当前 %f）"),
					*Prefix,
					Wheel.SpringSettings.DampingPerMass
				));
			}
			break;
		default:
			AddError(FString::Printf(TEXT("%s.SpringSettings.Mode: 弹簧模式枚举值 %d 无效"), *Prefix, ModeValue));
			break;
		}

		const int32 GeometrySettingValue =
			static_cast<int32>(static_cast<uint8>(Wheel.GeometryCompensationSetting));
		if (GeometrySettingValue < 0 || GeometrySettingValue > 2)
		{
			AddError(FString::Printf(
				TEXT("%s.GeometryCompensationSetting: 三态枚举值 %d 无效"),
				*Prefix,
				GeometrySettingValue
			));
		}

		if (!FMath::IsFinite(Wheel.SuspensionPreloadLengthM) || Wheel.SuspensionPreloadLengthM < 0.0f)
		{
			AddError(FString::Printf(
				TEXT("%s.SuspensionPreloadLengthM: 预载长度必须为非负有限值（当前 %f）"),
				*Prefix,
				Wheel.SuspensionPreloadLengthM
			));
		}
		if (!FMath::IsFinite(Wheel.SuspensionPreloadN) || Wheel.SuspensionPreloadN < 0.0f)
		{
			AddError(FString::Printf(
				TEXT("%s.SuspensionPreloadN: 预载力必须为非负有限值（当前 %f）"),
				*Prefix,
				Wheel.SuspensionPreloadN
			));
		}
		if (!FMath::IsFinite(Wheel.WheelAngularDamping) || Wheel.WheelAngularDamping < 0.0f)
		{
			AddError(FString::Printf(
				TEXT("%s.WheelAngularDamping: 车轮角阻尼必须为非负有限值（当前 %f）"),
				*Prefix,
				Wheel.WheelAngularDamping
			));
		}
		if (!FMath::IsFinite(Wheel.CompressionDampingNsPerM) || Wheel.CompressionDampingNsPerM < 0.0f
			|| !FMath::IsFinite(Wheel.ReboundDampingNsPerM) || Wheel.ReboundDampingNsPerM < 0.0f)
		{
			AddError(FString::Printf(TEXT("%s.CompressionDampingNsPerM/ReboundDampingNsPerM: 必须为非负有限值"), *Prefix));
		}
		if (!FMath::IsFinite(Wheel.BumpStopStiffnessNPerM) || Wheel.BumpStopStiffnessNPerM < 0.0f
			|| !FMath::IsFinite(Wheel.BumpStopStartM) || Wheel.BumpStopStartM < 0.0f)
		{
			AddError(FString::Printf(TEXT("%s.BumpStopStiffnessNPerM/BumpStopStartM: 必须为非负有限值"), *Prefix));
		}
		if (!FMath::IsFinite(Wheel.RestLengthM) || !FMath::IsFinite(Wheel.MinLengthM) || !FMath::IsFinite(Wheel.MaxLengthM))
		{
			AddError(FString::Printf(TEXT("%s.RestLengthM/MinLengthM/MaxLengthM: 必须为有限值"), *Prefix));
		}
		else if (Wheel.MinLengthM <= 0.0f || Wheel.MaxLengthM < Wheel.MinLengthM
			|| Wheel.RestLengthM < Wheel.MinLengthM || Wheel.RestLengthM > Wheel.MaxLengthM)
		{
			AddError(FString::Printf(
				TEXT("%s.RestLengthM/MinLengthM/MaxLengthM: 须满足 0 < min ≤ rest ≤ max"),
				*Prefix
			));
		}
		if (!FMath::IsFinite(Wheel.EffectiveMassKg) || Wheel.EffectiveMassKg <= 0.0f)
		{
			AddError(FString::Printf(
				TEXT("%s.EffectiveMassKg: 有效质量必须为有限正数（当前 %f）"),
				*Prefix,
				Wheel.EffectiveMassKg
			));
		}
		if (!FMath::IsFinite(Wheel.BaseStiffnessNPerM) || Wheel.BaseStiffnessNPerM < 0.0f
			|| !FMath::IsFinite(Wheel.BaseDampingNsPerM) || Wheel.BaseDampingNsPerM < 0.0f)
		{
			AddError(FString::Printf(TEXT("%s.BaseStiffnessNPerM/BaseDampingNsPerM: 必须为非负有限值"), *Prefix));
		}

		if (!CirrovaSettingsIsFiniteVector(Wheel.WheelUpLocal)
			|| !CirrovaSettingsIsFiniteVector(Wheel.WheelForwardLocal)
			|| !CirrovaSettingsIsFiniteVector(Wheel.SteeringAxisLocal))
		{
			AddError(FString::Printf(TEXT("%s: 车轮基向量/转向轴必须为有限向量"), *Prefix));
		}
		else if (Wheel.bOverrideWheelBasis)
		{
			if (CirrovaSettingsVectorLength(Wheel.WheelUpLocal) <= 1.0e-4f)
			{
				AddError(FString::Printf(TEXT("%s.WheelUpLocal: 不能为零向量"), *Prefix));
			}
			if (CirrovaSettingsVectorLength(Wheel.WheelForwardLocal) <= 1.0e-4f)
			{
				AddError(FString::Printf(TEXT("%s.WheelForwardLocal: 不能为零向量"), *Prefix));
			}
			if (CirrovaSettingsVectorLength(Wheel.SteeringAxisLocal) <= 1.0e-4f)
			{
				AddError(FString::Printf(TEXT("%s.SteeringAxisLocal: 不能为零向量"), *Prefix));
			}
			const FVector Cross = FVector::CrossProduct(Wheel.WheelUpLocal, Wheel.WheelForwardLocal);
			if (CirrovaSettingsVectorLength(Cross) <= 1.0e-4f)
			{
				AddError(FString::Printf(TEXT("%s.WheelUpLocal/WheelForwardLocal: 不可平行"), *Prefix));
			}
		}

		if (!CirrovaSettingsIsValidInheritBool(Wheel.ProbeModeInherit))
		{
			AddError(FString::Printf(TEXT("%s.ProbeModeInherit: 继承枚举值无效"), *Prefix));
		}
		if (!CirrovaSettingsIsValidProbeMode(Wheel.ProbeModeOverride))
		{
			AddError(FString::Printf(TEXT("%s.ProbeModeOverride: 探针模式枚举值无效"), *Prefix));
		}
		if (!CirrovaSettingsIsValidProbeMode(Wheel.EffectiveProbeMode))
		{
			AddError(FString::Printf(TEXT("%s.EffectiveProbeMode: 探针模式枚举值无效"), *Prefix));
		}
		if (!FMath::IsFinite(Wheel.MaxSlopeAngleOverrideDeg)
			|| Wheel.MaxSlopeAngleOverrideDeg < 0.0f || Wheel.MaxSlopeAngleOverrideDeg > 90.0f)
		{
			AddError(FString::Printf(TEXT("%s.MaxSlopeAngleOverrideDeg: 必须在 [0, 90] 度内"), *Prefix));
		}
		if (!FMath::IsFinite(Wheel.MaxSlopeAngleDeg)
			|| Wheel.MaxSlopeAngleDeg < 0.0f || Wheel.MaxSlopeAngleDeg > 90.0f)
		{
			AddError(FString::Printf(TEXT("%s.MaxSlopeAngleDeg: 必须在 [0, 90] 度内"), *Prefix));
		}
		if (!FMath::IsFinite(Wheel.MaxSlopeCos)
			|| Wheel.MaxSlopeCos < 0.0f || Wheel.MaxSlopeCos > 1.0f)
		{
			AddError(FString::Printf(TEXT("%s.MaxSlopeCos: 必须在 [0, 1] 内"), *Prefix));
		}
		if (Wheel.ProbeIntervalOverride < -1 || Wheel.ProbeIntervalOverride > 1000)
		{
			AddError(FString::Printf(TEXT("%s.ProbeIntervalOverride: 必须在 [-1, 1000] 内"), *Prefix));
		}
		if (static_cast<uint8>(Wheel.SuspensionForcePointMode) > 2)
		{
			AddError(FString::Printf(TEXT("%s.SuspensionForcePointMode: 枚举值无效"), *Prefix));
		}
		if (!CirrovaSettingsIsFiniteVector(Wheel.SuspensionForcePointLocalCm))
		{
			AddError(FString::Printf(TEXT("%s.SuspensionForcePointLocalCm: 必须为有限向量"), *Prefix));
		}

		if (Wheel.SuspensionCurve.Points.size() > static_cast<size_t>(CirrovaSettingsMaxCurvePoints))
		{
			AddError(FString::Printf(TEXT("%s.SuspensionCurve: 曲线点数 %d 超出上限"),
				*Prefix, static_cast<int32>(Wheel.SuspensionCurve.Points.size())));
		}
		for (int32 PointIndex = 0; PointIndex < static_cast<int32>(Wheel.SuspensionCurve.Points.size()); ++PointIndex)
		{
			const CirrovaEngine::FCirrovaCurvePoint& Point = Wheel.SuspensionCurve.Points[static_cast<size_t>(PointIndex)];
			if (!FMath::IsFinite(Point.X) || Point.X < 0.0f || !FMath::IsFinite(Point.Y) || Point.Y < 0.0f)
			{
				AddError(FString::Printf(
					TEXT("%s.SuspensionCurve[%d]: 曲线点必须为有限非负值"),
					*Prefix,
					PointIndex
				));
			}
		}
		auto ValidateTireFrictionCurve = [&AddError, &Prefix](
			const TCHAR* FieldName,
			const CirrovaEngine::FCirrovaCurve1D& Curve)
		{
			if (Curve.Points.size() > static_cast<size_t>(CirrovaSettingsMaxCurvePoints))
			{
				AddError(FString::Printf(TEXT("%s.%s: 曲线点数 %d 超出上限"),
					*Prefix, FieldName, static_cast<int32>(Curve.Points.size())));
			}
			for (int32 PointIndex = 0; PointIndex < static_cast<int32>(Curve.Points.size()); ++PointIndex)
			{
				const CirrovaEngine::FCirrovaCurvePoint& Point = Curve.Points[static_cast<size_t>(PointIndex)];
				if (!FMath::IsFinite(Point.X) || Point.X < 0.0f || !FMath::IsFinite(Point.Y))
				{
					AddError(FString::Printf(TEXT("%s.%s[%d]: 曲线点必须为有限值且 X 非负"), *Prefix, FieldName, PointIndex));
					continue;
				}
				if (PointIndex > 0)
				{
					const CirrovaEngine::FCirrovaCurvePoint& Prev = Curve.Points[static_cast<size_t>(PointIndex - 1)];
					if (!(Point.X > Prev.X))
					{
						AddError(FString::Printf(TEXT("%s.%s[%d]: X 必须严格递增"), *Prefix, FieldName, PointIndex));
					}
				}
			}
		};
		ValidateTireFrictionCurve(TEXT("LongitudinalFrictionCurve"), Wheel.LongitudinalFrictionCurve);
		ValidateTireFrictionCurve(TEXT("LateralFrictionCurve"), Wheel.LateralFrictionCurve);
	}

	auto ValidateCurvePoints = [&AddError](const TCHAR* FieldName, const CirrovaEngine::FCirrovaCurve1D& Curve)
	{
		if (Curve.Points.size() > static_cast<size_t>(CirrovaSettingsMaxCurvePoints))
		{
			AddError(FString::Printf(TEXT("Vehicle.%s: 曲线点数 %d 超出上限"),
				FieldName, static_cast<int32>(Curve.Points.size())));
		}
		for (int32 PointIndex = 0; PointIndex < static_cast<int32>(Curve.Points.size()); ++PointIndex)
		{
			const CirrovaEngine::FCirrovaCurvePoint& Point = Curve.Points[static_cast<size_t>(PointIndex)];
			if (!FMath::IsFinite(Point.X) || !FMath::IsFinite(Point.Y))
			{
				AddError(FString::Printf(
					TEXT("Vehicle.%s[%d]: 曲线点必须为有限值"),
					FieldName,
					PointIndex
				));
			}
		}
	};
	ValidateCurvePoints(TEXT("EngineTorqueCurve"), Settings.EngineTorqueCurve);
	ValidateCurvePoints(TEXT("EngineBrakingCurve"), Settings.EngineBrakingCurve);
	ValidateCurvePoints(TEXT("SpeedSteeringCurve"), Settings.SpeedSteeringCurve);
	for (int32 PointIndex = 1; PointIndex < static_cast<int32>(Settings.SpeedSteeringCurve.Points.size()); ++PointIndex)
	{
		if (!(Settings.SpeedSteeringCurve.Points[static_cast<size_t>(PointIndex)].X
			> Settings.SpeedSteeringCurve.Points[static_cast<size_t>(PointIndex - 1)].X))
		{
			AddError(FString::Printf(TEXT("Vehicle.SpeedSteeringCurve[%d]: X 必须严格递增"), PointIndex));
		}
	}

	if (Errors.IsEmpty())
	{
		OutError.Reset();
		return true;
	}
	OutError = FString::Join(Errors, TEXT("\n"));
	return false;
}

bool EncodeSettingsRecord(
	const FCirrovaResolvedVehicleSettings& Settings,
	TArray<uint8>& OutBinary,
	FString& OutJson,
	uint64& OutHash,
	FString& OutError
)
{
	OutBinary.Reset();
	OutJson.Reset();
	OutHash = 0;
	OutError.Reset();

	FString ValidationError;
	if (!ValidateResolvedSettings(Settings, ValidationError))
	{
		OutError = FString::Printf(TEXT("设置校验失败：%s"), *ValidationError);
		return false;
	}

	TArray<uint8> Payload;
	if (!CirrovaSettingsEncodePayload(Settings, Payload, OutError)) { return false; }

	const uint64 LayoutHash = ComputeSettingsLayoutHash();
	const uint64 ContentHash = CirrovaSettingsComputeContentHash(
		static_cast<uint16>(Settings.SimulationVersion),
		Payload
	);

	TArray<uint8> Binary;
	FCirrovaSettingsRecordWriter Writer(Binary);
	Writer.WriteU32(CirrovaSettingsMagicValue);
	Writer.WriteU16(CirrovaSettingsSchemaVersionValue);
	Writer.WriteU16(static_cast<uint16>(Settings.SimulationVersion));
	Writer.WriteU32(static_cast<uint32>(Payload.Num()));
	Writer.WriteU64(LayoutHash);
	Writer.WriteU64(ContentHash);
	Binary.Append(Payload);

	FString Json;
	FString JsonError;
	if (!CirrovaSettingsEncodeJsonInternal(
		Settings,
		static_cast<uint32>(Payload.Num()),
		LayoutHash,
		ContentHash,
		Json,
		JsonError))
	{
		OutError = JsonError;
		return false;
	}

	OutBinary = MoveTemp(Binary);
	OutJson = MoveTemp(Json);
	OutHash = ContentHash;
	return true;
}

bool DecodeSettingsRecord(
	const TArray<uint8>& InBinary,
	FCirrovaResolvedVehicleSettings& OutSettings,
	FString& OutJson,
	uint64& OutHash,
	FString& OutError
)
{
	OutSettings = FCirrovaResolvedVehicleSettings();
	FCirrovaDecodedSettingsGuard DecodedGuard(OutSettings);
	OutJson.Reset();
	OutHash = 0;
	OutError.Reset();

	if (InBinary.Num() < 28)
	{
		OutError = TEXT("设置记录长度不足（缺少头部）");
		return false;
	}

	FCirrovaSettingsRecordReader Reader(InBinary.GetData(), InBinary.Num());
	FCirrovaSettingsRecordHeader Header;
	if (!Reader.ReadU32(Header.Magic)
		|| !Reader.ReadU16(Header.SchemaVersion)
		|| !Reader.ReadU16(Header.SimulationVersion)
		|| !Reader.ReadU32(Header.PayloadBytes)
		|| !Reader.ReadU64(Header.LayoutHash)
		|| !Reader.ReadU64(Header.ContentHash))
	{
		OutError = TEXT("设置记录头部读取失败");
		return false;
	}
	if (Header.Magic != CirrovaSettingsMagicValue)
	{
		OutError = FString::Printf(TEXT("设置记录魔数无效：0x%08x"), Header.Magic);
		return false;
	}
	if (Header.SchemaVersion != CirrovaSettingsSchemaVersionValue)
	{
		OutError = FString::Printf(
			TEXT("未知的设置记录 schema 版本 %u（仅支持 %u）"),
			static_cast<uint32>(Header.SchemaVersion),
			static_cast<uint32>(CirrovaSettingsSchemaVersionValue)
		);
		return false;
	}
	if (Header.SimulationVersion != 1 && Header.SimulationVersion != 2)
	{
		OutError = FString::Printf(
			TEXT("设置记录 SimulationVersion %u 无效（仅支持 1 或 2）"),
			static_cast<uint32>(Header.SimulationVersion)
		);
		return false;
	}
	if (Header.PayloadBytes > static_cast<uint32>(MAX_int32))
	{
		OutError = FString::Printf(TEXT("设置记录载荷长度 %u 超出上限"), Header.PayloadBytes);
		return false;
	}
	if (Reader.Remaining() != static_cast<int32>(Header.PayloadBytes))
	{
		OutError = FString::Printf(
			TEXT("设置记录载荷长度不匹配（头部 %u，实际余 %d）"),
			Header.PayloadBytes,
			Reader.Remaining()
		);
		return false;
	}

	const uint64 ExpectedLayoutHash = ComputeSettingsLayoutHash();
	if (Header.LayoutHash != ExpectedLayoutHash)
	{
		OutError = FString::Printf(
			TEXT("设置记录布局哈希不匹配（记录 %s，期望 %s）"),
			*CirrovaSettingsFormatU64(Header.LayoutHash),
			*CirrovaSettingsFormatU64(ExpectedLayoutHash)
		);
		return false;
	}

	const uint8* PayloadData = InBinary.GetData() + Reader.Offset;
	const uint64 ComputedHash = CirrovaSettingsComputeContentHash(
		Header.SimulationVersion,
		PayloadData,
		static_cast<int32>(Header.PayloadBytes)
	);
	if (Header.ContentHash != ComputedHash)
	{
		OutError = FString::Printf(
			TEXT("设置记录内容哈希不匹配（记录 %s，计算 %s）"),
			*CirrovaSettingsFormatU64(Header.ContentHash),
			*CirrovaSettingsFormatU64(ComputedHash)
		);
		return false;
	}

	FCirrovaSettingsRecordReader PayloadReader(PayloadData, static_cast<int32>(Header.PayloadBytes));
	OutSettings.SchemaVersion = Header.SchemaVersion;
	OutSettings.SimulationVersion = static_cast<int32>(Header.SimulationVersion);

	uint32 VehicleSectionBytes = 0;
	if (!PayloadReader.ReadU32(VehicleSectionBytes))
	{
		OutError = TEXT("读取车辆小节长度失败");
		return false;
	}
	if (static_cast<int64>(VehicleSectionBytes) > static_cast<int64>(PayloadReader.Remaining()))
	{
		OutError = TEXT("车辆小节长度越界");
		return false;
	}
	FCirrovaSettingsRecordReader VehicleReader(
		PayloadReader.Data + PayloadReader.Offset,
		static_cast<int32>(VehicleSectionBytes)
	);
	PayloadReader.Offset += static_cast<int32>(VehicleSectionBytes);

	uint16 FieldId = 0;
	uint16 FieldSize = 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldChassisMass || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.ChassisMassKg))
	{
		OutError = TEXT("读取车辆底盘质量字段失败");
		return false;
	}
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldWheelCount || FieldSize != 4)
	{
		OutError = TEXT("读取车辆车轮数量字段失败");
		return false;
	}
	uint32 WheelCount = 0;
	if (!VehicleReader.ReadU32(WheelCount))
	{
		OutError = TEXT("读取车辆车轮数量值失败");
		return false;
	}
	if (WheelCount > static_cast<uint32>(CirrovaSettingsMaxWheels))
	{
		OutError = FString::Printf(TEXT("设置记录车轮数量 %u 超出上限"), WheelCount);
		return false;
	}
	uint8 OverrideGravityByte = 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldOverrideGravity || FieldSize != 1
		|| !VehicleReader.ReadU8(OverrideGravityByte))
	{
		OutError = TEXT("读取车辆重力覆盖开关字段失败");
		return false;
	}
	if (OverrideGravityByte > 1) { OutError = TEXT("重力覆盖开关布尔值非法"); return false; }
	OutSettings.bOverrideGravity = OverrideGravityByte != 0;
	if (!CirrovaSettingsReadVector(VehicleReader, CirrovaSettingsVehicleFieldGravityOverride, OutSettings.GravityOverrideMps2, OutError, TEXT("GravityOverrideMps2")))
	{
		return false;
	}
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldMaxSlopeAngle || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.MaxSlopeAngleDeg)
		|| !VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldCylinderConvexFraction || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.CylinderConvexRadiusFraction)
		|| !VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldCylinderConvexSides || FieldSize != 4
		|| !VehicleReader.ReadI32(OutSettings.CylinderConvexSides))
	{
		OutError = TEXT("读取车辆探针参数字段失败");
		return false;
	}
	if (!CirrovaSettingsReadCurve(VehicleReader, CirrovaSettingsVehicleFieldTorqueCurve, OutSettings.EngineTorqueCurve, OutError, TEXT("EngineTorqueCurve"))
		|| !CirrovaSettingsReadCurve(VehicleReader, CirrovaSettingsVehicleFieldBrakingCurve, OutSettings.EngineBrakingCurve, OutError, TEXT("EngineBrakingCurve"))
		|| !CirrovaSettingsReadCurve(VehicleReader, CirrovaSettingsVehicleFieldSteeringCurve, OutSettings.SpeedSteeringCurve, OutError, TEXT("SpeedSteeringCurve")))
	{
		return false;
	}
	uint8 FlagByte = 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldFrictionCombine || FieldSize != 1
		|| !VehicleReader.ReadU8(FlagByte)) { OutError = TEXT("读取摩擦合成策略失败"); return false; }
	OutSettings.FrictionCombinePolicy = static_cast<ECirrovaFrictionCombinePolicy>(FlagByte);
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldTwoBodyTire || FieldSize != 1
		|| !VehicleReader.ReadU8(FlagByte)) { OutError = TEXT("读取两体轮胎开关失败"); return false; }
	if (FlagByte > 1) { OutError = TEXT("两体轮胎开关非法"); return false; }
	OutSettings.bUseTwoBodyTireConstraint = FlagByte != 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldSleepGating || FieldSize != 1
		|| !VehicleReader.ReadU8(FlagByte)) { OutError = TEXT("读取休眠门控开关失败"); return false; }
	if (FlagByte > 1) { OutError = TEXT("休眠门控开关非法"); return false; }
	OutSettings.bUseSleepGating = FlagByte != 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldSleepWheelOmega || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.SleepWheelOmegaThresholdRadPerSec)) { OutError = TEXT("读取休眠轮速阈值失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldImplicitIsland || FieldSize != 1
		|| !VehicleReader.ReadU8(FlagByte)) { OutError = TEXT("读取隐式求解开关失败"); return false; }
	if (FlagByte > 1) { OutError = TEXT("隐式求解开关非法"); return false; }
	OutSettings.bUseImplicitIslandSolve = FlagByte != 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldClutchReleaseTime || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.ClutchReleaseTime)) { OutError = TEXT("读取离合释放时间失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldShiftLatencyTime || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.ShiftLatencyTime)) { OutError = TEXT("读取换挡延迟时间失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldShiftGates || FieldSize != 1
		|| !VehicleReader.ReadU8(FlagByte)) { OutError = TEXT("读取升挡门控开关失败"); return false; }
	if (FlagByte > 1) { OutError = TEXT("升挡门控开关非法"); return false; }
	OutSettings.bUseShiftGates = FlagByte != 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldShiftSlipThreshold || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.ShiftUpSlipGateThreshold)) { OutError = TEXT("读取升挡打滑阈值失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldEngineAngularDamping || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.EngineAngularDamping)) { OutError = TEXT("读取原动机角阻尼失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldActiveProbeInterval || FieldSize != 4
		|| !VehicleReader.ReadI32(OutSettings.ActiveProbeInterval)) { OutError = TEXT("读取活跃探测间隔失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldInactiveProbeInterval || FieldSize != 4
		|| !VehicleReader.ReadI32(OutSettings.InactiveProbeInterval)) { OutError = TEXT("读取非活跃探测间隔失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldPredictionMaxAgeSteps || FieldSize != 4
		|| !VehicleReader.ReadI32(OutSettings.PredictionMaxAgeSteps)) { OutError = TEXT("读取预测最大年龄失败"); return false; }
	uint8 LeanBoolByte = 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldLeanEnabled || FieldSize != 1
		|| !VehicleReader.ReadU8(LeanBoolByte)) { OutError = TEXT("读取倾角辅助开关失败"); return false; }
	if (LeanBoolByte > 1) { OutError = TEXT("倾角辅助开关非法"); return false; }
	OutSettings.LeanAssist.bEnabled = LeanBoolByte != 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldLeanControllerEnabled || FieldSize != 1
		|| !VehicleReader.ReadU8(LeanBoolByte)) { OutError = TEXT("读取倾角控制器开关失败"); return false; }
	if (LeanBoolByte > 1) { OutError = TEXT("倾角控制器开关非法"); return false; }
	OutSettings.LeanAssist.bEnableLeanController = LeanBoolByte != 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldLeanMaxAngleDeg || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.LeanAssist.MaxLeanAngleDeg)) { OutError = TEXT("读取倾角最大角度失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldLeanSpringConstant || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.LeanAssist.LeanSpringConstant)) { OutError = TEXT("读取倾角弹簧刚度失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldLeanSpringDamping || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.LeanAssist.LeanSpringDamping)) { OutError = TEXT("读取倾角弹簧阻尼失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldLeanIntegrationCoefficient || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.LeanAssist.LeanSpringIntegrationCoefficient)) { OutError = TEXT("读取倾角积分系数失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldLeanIntegrationDecay || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.LeanAssist.LeanSpringIntegrationCoefficientDecay)) { OutError = TEXT("读取倾角积分衰减失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldLeanSmoothingFactor || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.LeanAssist.LeanSmoothingFactor)) { OutError = TEXT("读取倾角平滑因子失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldLeanSmoothingTimeConstant || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.LeanAssist.LeanSmoothingTimeConstant)) { OutError = TEXT("读取倾角平滑时间常数失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldLeanSteeringLimitEnabled || FieldSize != 1
		|| !VehicleReader.ReadU8(LeanBoolByte)) { OutError = TEXT("读取倾角限转向开关失败"); return false; }
	if (LeanBoolByte > 1) { OutError = TEXT("倾角限转向开关非法"); return false; }
	OutSettings.LeanAssist.bEnableLeanSteeringLimit = LeanBoolByte != 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldLeanSteeringLimitSafety || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.LeanAssist.LeanSteeringLimitSafety)) { OutError = TEXT("读取倾角限转向安全倍率失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldLeanMaxAssistTorque || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.LeanAssist.MaxLeanAssistTorqueNm)) { OutError = TEXT("读取最大辅助力矩失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldLeanWheelBaseOverride || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.LeanAssist.LeanWheelBaseOverrideCm)) { OutError = TEXT("读取轴距覆盖失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldTrackedVehicle || FieldSize != 1
		|| !VehicleReader.ReadU8(LeanBoolByte)) { OutError = TEXT("读取履带开关失败"); return false; }
	if (LeanBoolByte > 1) { OutError = TEXT("履带开关非法"); return false; }
	OutSettings.bTrackedVehicle = LeanBoolByte != 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldTrackPivotEnabled || FieldSize != 1
		|| !VehicleReader.ReadU8(LeanBoolByte)) { OutError = TEXT("读取原地转向开关失败"); return false; }
	if (LeanBoolByte > 1) { OutError = TEXT("原地转向开关非法"); return false; }
	OutSettings.bEnablePivotTurnSteer = LeanBoolByte != 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldTrackPivotSpeedThreshold || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.TrackPivotSpeedThresholdMps)) { OutError = TEXT("读取原地转向速度阈值失败"); return false; }
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldTrackPivotRatio || FieldSize != 4
		|| !VehicleReader.ReadFloat(OutSettings.TrackPivotRatio)) { OutError = TEXT("读取原地转向履带比失败"); return false; }
	uint32 TrackCount = 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldTrackCount || FieldSize != 4
		|| !VehicleReader.ReadU32(TrackCount)) { OutError = TEXT("读取履带数量失败"); return false; }
	if (TrackCount > static_cast<uint32>(CirrovaSettingsMaxTracks)) { OutError = TEXT("履带数量超出上限"); return false; }
	uint32 AxleCount = 0;
	if (!VehicleReader.ReadU16(FieldId) || !VehicleReader.ReadU16(FieldSize)
		|| FieldId != CirrovaSettingsVehicleFieldAxleCount || FieldSize != 4
		|| !VehicleReader.ReadU32(AxleCount)) { OutError = TEXT("读取轴数量失败"); return false; }
	if (AxleCount > static_cast<uint32>(CirrovaSettingsMaxAxles)) { OutError = TEXT("轴数量超出上限"); return false; }
	OutSettings.Axles.Reserve(static_cast<int32>(AxleCount));
	for (int32 AxleIndex = 0; AxleIndex < static_cast<int32>(AxleCount); ++AxleIndex)
	{
		uint32 AxleSectionBytes = 0;
		if (!PayloadReader.ReadU32(AxleSectionBytes) || static_cast<int64>(AxleSectionBytes) > static_cast<int64>(PayloadReader.Remaining()))
		{
			OutError = FString::Printf(TEXT("读取轴 %d 小节失败"), AxleIndex);
			return false;
		}
		FCirrovaSettingsRecordReader AxleReader(PayloadReader.Data + PayloadReader.Offset, static_cast<int32>(AxleSectionBytes));
		PayloadReader.Offset += static_cast<int32>(AxleSectionBytes);
		FCirrovaResolvedAxleSettings Axle;
		auto ReadAxleField = [&AxleReader, &OutError](const uint16 ExpectedId, const uint16 ExpectedSize) -> bool
		{
			uint16 Id = 0; uint16 Size = 0;
			if (!AxleReader.ReadU16(Id) || !AxleReader.ReadU16(Size) || Id != ExpectedId || Size != ExpectedSize)
			{
				OutError = FString::Printf(TEXT("轴字段 %u 无效"), ExpectedId);
				return false;
			}
			return true;
		};
		uint8 AxleByte = 0;
		if (!ReadAxleField(CirrovaSettingsAxleFieldIndex, 4) || !AxleReader.ReadI32(Axle.Index)) { return false; }
		if (!ReadAxleField(CirrovaSettingsAxleFieldStableId, 4) || !AxleReader.ReadI32(Axle.StableId)) { return false; }
		if (!ReadAxleField(CirrovaSettingsAxleFieldDriven, 1) || !AxleReader.ReadU8(AxleByte)) { return false; }
		if (AxleByte > 1) { OutError = TEXT("轴驱动布尔值非法"); return false; }
		Axle.bDriven = AxleByte != 0;
		if (!ReadAxleField(CirrovaSettingsAxleFieldUseDifferential, 1) || !AxleReader.ReadU8(AxleByte)) { return false; }
		if (AxleByte > 1) { OutError = TEXT("轴差速布尔值非法"); return false; }
		Axle.bUseDifferential = AxleByte != 0;
		if (!ReadAxleField(CirrovaSettingsAxleFieldDifferentialMaxTorque, 4) || !AxleReader.ReadFloat(Axle.DifferentialMaxTorque)) { return false; }
		if (!ReadAxleField(CirrovaSettingsAxleFieldAxleInertia, 4) || !AxleReader.ReadFloat(Axle.AxleInertia)) { return false; }
		if (!ReadAxleField(CirrovaSettingsAxleFieldTorqueWeight, 4) || !AxleReader.ReadFloat(Axle.TorqueWeight)) { return false; }
		if (!ReadAxleField(CirrovaSettingsAxleFieldLsdMode, 1) || !AxleReader.ReadU8(AxleByte)) { return false; }
		Axle.LsdMode = static_cast<ECirrovaLsdMode>(AxleByte);
		if (!ReadAxleField(CirrovaSettingsAxleFieldLimitedSlipRatio, 4) || !AxleReader.ReadFloat(Axle.LimitedSlipRatio)) { return false; }
		if (!ReadAxleField(CirrovaSettingsAxleFieldLeftRightSplit, 4) || !AxleReader.ReadFloat(Axle.LeftRightSplit)) { return false; }
		uint16 IndicesFieldSize = 0; uint16 IndicesFieldId = 0;
		if (!AxleReader.ReadU16(IndicesFieldId) || !AxleReader.ReadU16(IndicesFieldSize)
			|| IndicesFieldId != CirrovaSettingsAxleFieldWheelIndices || (IndicesFieldSize % 4) != 0)
		{ OutError = TEXT("轴车轮索引字段无效"); return false; }
		const int32 IndexCount = IndicesFieldSize / 4;
		Axle.WheelIndices.SetNum(IndexCount);
		for (int32 Index = 0; Index < IndexCount; ++Index)
		{
			if (!AxleReader.ReadI32(Axle.WheelIndices[Index])) { OutError = TEXT("读取轴车轮索引失败"); return false; }
		}
		if (AxleReader.Remaining() != 0) { OutError = TEXT("轴小节存在多余字节"); return false; }
		OutSettings.Axles.Add(MoveTemp(Axle));
	}
	OutSettings.Tracks.Reserve(static_cast<int32>(TrackCount));
	for (int32 TrackIndex = 0; TrackIndex < static_cast<int32>(TrackCount); ++TrackIndex)
	{
		uint32 TrackSectionBytes = 0;
		if (!PayloadReader.ReadU32(TrackSectionBytes) || static_cast<int64>(TrackSectionBytes) > static_cast<int64>(PayloadReader.Remaining()))
		{
			OutError = FString::Printf(TEXT("读取履带 %d 小节失败"), TrackIndex);
			return false;
		}
		FCirrovaSettingsRecordReader TrackReader(PayloadReader.Data + PayloadReader.Offset, static_cast<int32>(TrackSectionBytes));
		PayloadReader.Offset += static_cast<int32>(TrackSectionBytes);
		FCirrovaTrackConfig Track;
		auto ReadTrackField = [&TrackReader, &OutError](const uint16 ExpectedId, const uint16 ExpectedSize) -> bool
		{
			uint16 Id = 0; uint16 Size = 0;
			if (!TrackReader.ReadU16(Id) || !TrackReader.ReadU16(Size) || Id != ExpectedId || Size != ExpectedSize)
			{
				OutError = FString::Printf(TEXT("履带字段 %u 无效"), ExpectedId);
				return false;
			}
			return true;
		};
		if (!ReadTrackField(CirrovaSettingsTrackFieldStableId, 4) || !TrackReader.ReadI32(Track.StableId)) { return false; }
		if (!ReadTrackField(CirrovaSettingsTrackFieldDrivenWheelIndex, 4) || !TrackReader.ReadI32(Track.DrivenWheelIndex)) { return false; }
		uint16 TrackIndicesId = 0; uint16 TrackIndicesSize = 0;
		if (!TrackReader.ReadU16(TrackIndicesId) || !TrackReader.ReadU16(TrackIndicesSize)
			|| TrackIndicesId != CirrovaSettingsTrackFieldWheelIndices || (TrackIndicesSize % 4) != 0)
		{
			OutError = TEXT("履带车轮索引字段无效");
			return false;
		}
		const int32 TrackIndexCount = TrackIndicesSize / 4;
		Track.WheelIndices.SetNum(TrackIndexCount);
		for (int32 Index = 0; Index < TrackIndexCount; ++Index)
		{
			if (!TrackReader.ReadI32(Track.WheelIndices[Index])) { OutError = TEXT("读取履带车轮索引失败"); return false; }
		}
		if (!ReadTrackField(CirrovaSettingsTrackFieldInertia, 4) || !TrackReader.ReadFloat(Track.InertiaKgM2)) { return false; }
		if (!ReadTrackField(CirrovaSettingsTrackFieldAngularDamping, 4) || !TrackReader.ReadFloat(Track.AngularDamping)) { return false; }
		if (!ReadTrackField(CirrovaSettingsTrackFieldMaxBrakeTorque, 4) || !TrackReader.ReadFloat(Track.MaxBrakeTorqueNm)) { return false; }
		if (!ReadTrackField(CirrovaSettingsTrackFieldDifferentialRatio, 4) || !TrackReader.ReadFloat(Track.DifferentialRatio)) { return false; }
		uint8 TrackSideByte = 0;
		if (!ReadTrackField(CirrovaSettingsTrackFieldTrackSide, 1) || !TrackReader.ReadU8(TrackSideByte)) { return false; }
		if (TrackSideByte > 1) { OutError = TEXT("履带侧别布尔值非法"); return false; }
		Track.TrackSide = static_cast<ECirrovaTrackSide>(TrackSideByte);
		if (TrackReader.Remaining() != 0) { OutError = TEXT("履带小节存在多余字节"); return false; }
		OutSettings.Tracks.Add(MoveTemp(Track));
	}
	if (VehicleReader.Remaining() != 0)
	{
		OutError = TEXT("车辆小节存在多余字节");
		return false;
	}

	OutSettings.Wheels.Reserve(static_cast<int32>(WheelCount));
	for (int32 WheelIndex = 0; WheelIndex < static_cast<int32>(WheelCount); ++WheelIndex)
	{
		uint32 WheelSectionBytes = 0;
		if (!PayloadReader.ReadU32(WheelSectionBytes))
		{
			OutError = FString::Printf(TEXT("读取车轮 %d 小节长度失败"), WheelIndex);
			return false;
		}
		if (static_cast<int64>(WheelSectionBytes) > static_cast<int64>(PayloadReader.Remaining()))
		{
			OutError = FString::Printf(TEXT("车轮 %d 小节长度越界"), WheelIndex);
			return false;
		}
		FCirrovaSettingsRecordReader WheelReader(
			PayloadReader.Data + PayloadReader.Offset,
			static_cast<int32>(WheelSectionBytes)
		);
		PayloadReader.Offset += static_cast<int32>(WheelSectionBytes);

		FCirrovaResolvedWheelSettings Wheel;
		FString WheelError;
		if (!CirrovaSettingsParseWheelSection(WheelReader, Wheel, WheelError))
		{
			OutError = FString::Printf(TEXT("车轮 %d 小节解码失败：%s"), WheelIndex, *WheelError);
			return false;
		}
		OutSettings.Wheels.Add(MoveTemp(Wheel));
	}
	if (PayloadReader.Remaining() != 0)
	{
		OutError = TEXT("设置记录载荷存在多余字节");
		return false;
	}

	FString ValidationError;
	if (!ValidateResolvedSettings(OutSettings, ValidationError))
	{
		OutError = FString::Printf(TEXT("设置记录校验失败：%s"), *ValidationError);
		return false;
	}

	// 规范性复核：重新编码解析后的设置，必须得到与记录一致的载荷哈希。
	TArray<uint8> ReencodedPayload;
	FString ReencodeError;
	if (!CirrovaSettingsEncodePayload(OutSettings, ReencodedPayload, ReencodeError))
	{
		OutError = FString::Printf(TEXT("设置记录规范化失败：%s"), *ReencodeError);
		return false;
	}
	const uint64 ReencodedHash = CirrovaSettingsComputeContentHash(
		static_cast<uint16>(OutSettings.SimulationVersion),
		ReencodedPayload
	);
	if (ReencodedHash != Header.ContentHash)
	{
		OutError = FString::Printf(
			TEXT("设置记录非规范内容（重编码哈希 %s，记录哈希 %s）"),
			*CirrovaSettingsFormatU64(ReencodedHash),
			*CirrovaSettingsFormatU64(Header.ContentHash)
		);
		return false;
	}
	if (ReencodedPayload.Num() != static_cast<int32>(Header.PayloadBytes))
	{
		OutError = TEXT("设置记录重编码载荷长度不一致");
		return false;
	}

	OutSettings.LayoutHash = Header.LayoutHash;
	OutSettings.ContentHash = Header.ContentHash;

	FString Json;
	FString JsonError;
	if (!CirrovaSettingsEncodeJsonInternal(
		OutSettings,
		Header.PayloadBytes,
		Header.LayoutHash,
		Header.ContentHash,
		Json,
		JsonError))
	{
		OutError = JsonError;
		return false;
	}
	OutSettings.CanonicalJson = Json;
	OutJson = MoveTemp(Json);
	OutHash = Header.ContentHash;
	DecodedGuard.bCommitted = true;
	return true;
}

bool EncodeSettingsJson(const FCirrovaResolvedVehicleSettings& Settings, FString& OutJson, FString& OutError)
{
	OutJson.Reset();
	OutError.Reset();
	FString ValidationError;
	if (!ValidateResolvedSettings(Settings, ValidationError))
	{
		OutError = FString::Printf(TEXT("设置校验失败：%s"), *ValidationError);
		return false;
	}
	TArray<uint8> Payload;
	if (!CirrovaSettingsEncodePayload(Settings, Payload, OutError)) { return false; }
	const uint64 LayoutHash = ComputeSettingsLayoutHash();
	const uint64 ContentHash = CirrovaSettingsComputeContentHash(
		static_cast<uint16>(Settings.SimulationVersion),
		Payload
	);
	return CirrovaSettingsEncodeJsonInternal(
		Settings,
		static_cast<uint32>(Payload.Num()),
		LayoutHash,
		ContentHash,
		OutJson,
		OutError
	);
}

bool DecodeSettingsJson(const FString& Json, FCirrovaResolvedVehicleSettings& OutSettings, FString& OutError)
{
	OutSettings = FCirrovaResolvedVehicleSettings();
	FCirrovaDecodedSettingsGuard DecodedGuard(OutSettings);
	OutError.Reset();
	if (Json.IsEmpty())
	{
		OutError = TEXT("设置 JSON 为空");
		return false;
	}

	const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Json);
	TSharedPtr<FJsonObject> Root;
	if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid())
	{
		OutError = TEXT("设置 JSON 解析失败");
		return false;
	}

	const TArray<FString> RootKeys = {
		TEXT("magic"),
		TEXT("schemaVersion"),
		TEXT("simulationVersion"),
		TEXT("payloadBytes"),
		TEXT("layoutHash"),
		TEXT("contentHash"),
		TEXT("chassisMassKg"),
		TEXT("overrideGravity"),
		TEXT("gravityOverrideMps2"),
		TEXT("maxSlopeAngleDeg"),
		TEXT("cylinderConvexRadiusFraction"),
		TEXT("cylinderConvexSides"),
		TEXT("frictionCombinePolicy"),
		TEXT("useTwoBodyTireConstraint"),
		TEXT("useSleepGating"),
		TEXT("sleepWheelOmegaThresholdRadPerSec"),
		TEXT("useImplicitIslandSolve"),
		TEXT("clutchReleaseTime"),
		TEXT("shiftLatencyTime"),
		TEXT("useShiftGates"),
		TEXT("shiftUpSlipGateThreshold"),
		TEXT("engineAngularDamping"),
		TEXT("activeProbeInterval"),
		TEXT("inactiveProbeInterval"),
		TEXT("predictionMaxAgeSteps"),
		TEXT("leanAssistEnabled"),
		TEXT("leanAssistControllerEnabled"),
		TEXT("leanMaxAngleDeg"),
		TEXT("leanSpringConstant"),
		TEXT("leanSpringDamping"),
		TEXT("leanIntegrationCoefficient"),
		TEXT("leanIntegrationDecay"),
		TEXT("leanSmoothingFactor"),
		TEXT("leanSmoothingTimeConstant"),
		TEXT("leanSteeringLimitEnabled"),
		TEXT("leanSteeringLimitSafety"),
		TEXT("leanMaxAssistTorqueNm"),
		TEXT("leanWheelBaseOverrideCm"),
		TEXT("trackedVehicle"),
		TEXT("enablePivotTurnSteer"),
		TEXT("trackPivotSpeedThresholdMps"),
		TEXT("trackPivotRatio"),
		TEXT("axles"),
		TEXT("tracks"),
		TEXT("wheels"),
		TEXT("torqueCurve"),
		TEXT("brakingCurve"),
		TEXT("steeringSpeedCurve")
	};
	if (!CirrovaSettingsJsonCheckKeys(Root, RootKeys, TEXT("root"), OutError)) { return false; }

	FString Magic;
	int32 SchemaVersion = 0;
	int32 SimulationVersion = 0;
	int32 PayloadBytes = 0;
	int32 FrictionCombineValue = 0;
	uint64 LayoutHash = 0;
	uint64 ContentHash = 0;
	if (!CirrovaSettingsJsonGetString(Root, TEXT("magic"), Magic, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetInt32(Root, TEXT("schemaVersion"), SchemaVersion, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetInt32(Root, TEXT("simulationVersion"), SimulationVersion, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetInt32(Root, TEXT("payloadBytes"), PayloadBytes, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetU64(Root, TEXT("layoutHash"), LayoutHash, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetU64(Root, TEXT("contentHash"), ContentHash, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("chassisMassKg"), OutSettings.ChassisMassKg, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetBool(Root, TEXT("overrideGravity"), OutSettings.bOverrideGravity, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetVector(Root, TEXT("gravityOverrideMps2"), OutSettings.GravityOverrideMps2, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("maxSlopeAngleDeg"), OutSettings.MaxSlopeAngleDeg, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("cylinderConvexRadiusFraction"), OutSettings.CylinderConvexRadiusFraction, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetInt32(Root, TEXT("cylinderConvexSides"), OutSettings.CylinderConvexSides, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetInt32(Root, TEXT("frictionCombinePolicy"), FrictionCombineValue, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetBool(Root, TEXT("useTwoBodyTireConstraint"), OutSettings.bUseTwoBodyTireConstraint, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetBool(Root, TEXT("useSleepGating"), OutSettings.bUseSleepGating, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("sleepWheelOmegaThresholdRadPerSec"), OutSettings.SleepWheelOmegaThresholdRadPerSec, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetBool(Root, TEXT("useImplicitIslandSolve"), OutSettings.bUseImplicitIslandSolve, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("clutchReleaseTime"), OutSettings.ClutchReleaseTime, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("shiftLatencyTime"), OutSettings.ShiftLatencyTime, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetBool(Root, TEXT("useShiftGates"), OutSettings.bUseShiftGates, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("shiftUpSlipGateThreshold"), OutSettings.ShiftUpSlipGateThreshold, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("engineAngularDamping"), OutSettings.EngineAngularDamping, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetInt32(Root, TEXT("activeProbeInterval"), OutSettings.ActiveProbeInterval, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetInt32(Root, TEXT("inactiveProbeInterval"), OutSettings.InactiveProbeInterval, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetInt32(Root, TEXT("predictionMaxAgeSteps"), OutSettings.PredictionMaxAgeSteps, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetBool(Root, TEXT("leanAssistEnabled"), OutSettings.LeanAssist.bEnabled, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetBool(Root, TEXT("leanAssistControllerEnabled"), OutSettings.LeanAssist.bEnableLeanController, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("leanMaxAngleDeg"), OutSettings.LeanAssist.MaxLeanAngleDeg, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("leanSpringConstant"), OutSettings.LeanAssist.LeanSpringConstant, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("leanSpringDamping"), OutSettings.LeanAssist.LeanSpringDamping, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("leanIntegrationCoefficient"), OutSettings.LeanAssist.LeanSpringIntegrationCoefficient, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("leanIntegrationDecay"), OutSettings.LeanAssist.LeanSpringIntegrationCoefficientDecay, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("leanSmoothingFactor"), OutSettings.LeanAssist.LeanSmoothingFactor, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("leanSmoothingTimeConstant"), OutSettings.LeanAssist.LeanSmoothingTimeConstant, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetBool(Root, TEXT("leanSteeringLimitEnabled"), OutSettings.LeanAssist.bEnableLeanSteeringLimit, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("leanSteeringLimitSafety"), OutSettings.LeanAssist.LeanSteeringLimitSafety, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("leanMaxAssistTorqueNm"), OutSettings.LeanAssist.MaxLeanAssistTorqueNm, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("leanWheelBaseOverrideCm"), OutSettings.LeanAssist.LeanWheelBaseOverrideCm, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetBool(Root, TEXT("trackedVehicle"), OutSettings.bTrackedVehicle, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetBool(Root, TEXT("enablePivotTurnSteer"), OutSettings.bEnablePivotTurnSteer, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("trackPivotSpeedThresholdMps"), OutSettings.TrackPivotSpeedThresholdMps, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetFloat(Root, TEXT("trackPivotRatio"), OutSettings.TrackPivotRatio, OutError, TEXT("root")))
	{
		return false;
	}
	if (FrictionCombineValue < 0 || FrictionCombineValue > 6)
	{
		OutError = FString::Printf(TEXT("root.frictionCombinePolicy: 枚举值 %d 无效"), FrictionCombineValue);
		return false;
	}
	OutSettings.FrictionCombinePolicy = static_cast<ECirrovaFrictionCombinePolicy>(static_cast<uint8>(FrictionCombineValue));
	if (Magic != TEXT("FCIR"))
	{
		OutError = FString::Printf(TEXT("root.magic: 魔数无效 '%s'"), *Magic);
		return false;
	}
	if (SchemaVersion != static_cast<int32>(CirrovaSettingsSchemaVersionValue))
	{
		OutError = FString::Printf(TEXT("root.schemaVersion: 未知 schema 版本 %d"), SchemaVersion);
		return false;
	}
	if (SimulationVersion != 1 && SimulationVersion != 2)
	{
		OutError = FString::Printf(TEXT("root.simulationVersion: 版本 %d 无效"), SimulationVersion);
		return false;
	}
	if (PayloadBytes < 0)
	{
		OutError = TEXT("root.payloadBytes: 不能为负");
		return false;
	}
	OutSettings.SchemaVersion = static_cast<uint16>(SchemaVersion);
	OutSettings.SimulationVersion = SimulationVersion;

	TSharedPtr<FJsonValue> AxlesValue;
	if (!CirrovaSettingsJsonGetValue(Root, TEXT("axles"), EJson::Array, OutError, TEXT("root"), AxlesValue))
	{
		return false;
	}
	const TArray<TSharedPtr<FJsonValue>>& AxlesArray = AxlesValue->AsArray();
	if (AxlesArray.Num() > CirrovaSettingsMaxAxles)
	{
		OutError = TEXT("root.axles: 轴数量超出上限");
		return false;
	}
	OutSettings.Axles.Reserve(AxlesArray.Num());
	for (int32 AxleIndex = 0; AxleIndex < AxlesArray.Num(); ++AxleIndex)
	{
		const TSharedPtr<FJsonValue>& AxleValue = AxlesArray[AxleIndex];
		if (!AxleValue.IsValid() || AxleValue->Type != EJson::Object)
		{
			OutError = FString::Printf(TEXT("root.axles[%d]: 必须为对象"), AxleIndex);
			return false;
		}
		FCirrovaResolvedAxleSettings Axle;
		if (!CirrovaSettingsJsonReadAxle(AxleValue->AsObject(), AxleIndex, Axle, OutError)) { return false; }
		OutSettings.Axles.Add(MoveTemp(Axle));
	}

	TSharedPtr<FJsonValue> TracksValue;
	if (!CirrovaSettingsJsonGetValue(Root, TEXT("tracks"), EJson::Array, OutError, TEXT("root"), TracksValue))
	{
		return false;
	}
	const TArray<TSharedPtr<FJsonValue>>& TracksArray = TracksValue->AsArray();
	if (TracksArray.Num() > CirrovaSettingsMaxTracks)
	{
		OutError = TEXT("root.tracks: 履带数量超出上限");
		return false;
	}
	OutSettings.Tracks.Reserve(TracksArray.Num());
	for (int32 TrackIndex = 0; TrackIndex < TracksArray.Num(); ++TrackIndex)
	{
		const TSharedPtr<FJsonValue>& TrackValue = TracksArray[TrackIndex];
		if (!TrackValue.IsValid() || TrackValue->Type != EJson::Object)
		{
			OutError = FString::Printf(TEXT("root.tracks[%d]: 必须为对象"), TrackIndex);
			return false;
		}
		const TSharedPtr<FJsonObject> TrackObject = TrackValue->AsObject();
		const FString TrackContext = FString::Printf(TEXT("root.tracks[%d]"), TrackIndex);
		const TArray<FString> TrackKeys = {
			TEXT("stableId"), TEXT("wheelIndices"), TEXT("drivenWheelIndex"),
			TEXT("inertiaKgM2"), TEXT("angularDamping"), TEXT("maxBrakeTorqueNm"),
			TEXT("differentialRatio"), TEXT("trackSide")
		};
		if (!CirrovaSettingsJsonCheckKeys(TrackObject, TrackKeys, TrackContext, OutError)) { return false; }
		FCirrovaTrackConfig Track;
		int32 TrackSideValue = 0;
		if (!CirrovaSettingsJsonGetInt32(TrackObject, TEXT("stableId"), Track.StableId, OutError, TrackContext)
			|| !CirrovaSettingsJsonGetInt32(TrackObject, TEXT("drivenWheelIndex"), Track.DrivenWheelIndex, OutError, TrackContext)
			|| !CirrovaSettingsJsonGetFloat(TrackObject, TEXT("inertiaKgM2"), Track.InertiaKgM2, OutError, TrackContext)
			|| !CirrovaSettingsJsonGetFloat(TrackObject, TEXT("angularDamping"), Track.AngularDamping, OutError, TrackContext)
			|| !CirrovaSettingsJsonGetFloat(TrackObject, TEXT("maxBrakeTorqueNm"), Track.MaxBrakeTorqueNm, OutError, TrackContext)
			|| !CirrovaSettingsJsonGetFloat(TrackObject, TEXT("differentialRatio"), Track.DifferentialRatio, OutError, TrackContext)
			|| !CirrovaSettingsJsonGetInt32(TrackObject, TEXT("trackSide"), TrackSideValue, OutError, TrackContext))
		{
			return false;
		}
		if (TrackSideValue < 0 || TrackSideValue > 1)
		{
			OutError = FString::Printf(TEXT("%s.trackSide: 枚举值 %d 无效"), *TrackContext, TrackSideValue);
			return false;
		}
		Track.TrackSide = static_cast<ECirrovaTrackSide>(static_cast<uint8>(TrackSideValue));
		TSharedPtr<FJsonValue> IndicesValue;
		if (!CirrovaSettingsJsonGetValue(TrackObject, TEXT("wheelIndices"), EJson::Array, OutError, TrackContext, IndicesValue))
		{
			return false;
		}
		const TArray<TSharedPtr<FJsonValue>>& IndicesArray = IndicesValue->AsArray();
		if (IndicesArray.Num() > CirrovaSettingsMaxWheelIndices)
		{
			OutError = FString::Printf(TEXT("%s.wheelIndices: 数量超出上限"), *TrackContext);
			return false;
		}
		for (int32 Index = 0; Index < IndicesArray.Num(); ++Index)
		{
			if (!IndicesArray[Index].IsValid() || IndicesArray[Index]->Type != EJson::Number)
			{
				OutError = FString::Printf(TEXT("%s.wheelIndices[%d]: 必须为整数"), *TrackContext, Index);
				return false;
			}
			const double Number = IndicesArray[Index]->AsNumber();
			if (!FMath::IsFinite(Number)
				|| Number < static_cast<double>(MIN_int32)
				|| Number > static_cast<double>(MAX_int32))
			{
				OutError = FString::Printf(TEXT("%s.wheelIndices[%d]: 非法整数"), *TrackContext, Index);
				return false;
			}
			const int32 Value = static_cast<int32>(Number);
			if (static_cast<double>(Value) != Number)
			{
				OutError = FString::Printf(TEXT("%s.wheelIndices[%d]: 必须为整数"), *TrackContext, Index);
				return false;
			}
			Track.WheelIndices.Add(Value);
		}
		OutSettings.Tracks.Add(MoveTemp(Track));
	}

	TSharedPtr<FJsonValue> WheelsValue;
	if (!CirrovaSettingsJsonGetValue(Root, TEXT("wheels"), EJson::Array, OutError, TEXT("root"), WheelsValue))
	{
		return false;
	}
	const TArray<TSharedPtr<FJsonValue>>& WheelsArray = WheelsValue->AsArray();
	if (WheelsArray.Num() > CirrovaSettingsMaxWheels)
	{
		OutError = TEXT("root.wheels: 车轮数量超出上限");
		return false;
	}
	OutSettings.Wheels.Reserve(WheelsArray.Num());
	for (int32 WheelIndex = 0; WheelIndex < WheelsArray.Num(); ++WheelIndex)
	{
		const TSharedPtr<FJsonValue>& WheelValue = WheelsArray[WheelIndex];
		if (!WheelValue.IsValid() || WheelValue->Type != EJson::Object)
		{
			OutError = FString::Printf(TEXT("root.wheels[%d]: 必须为对象"), WheelIndex);
			return false;
		}
		FCirrovaResolvedWheelSettings Wheel;
		if (!CirrovaSettingsJsonReadWheel(WheelValue->AsObject(), WheelIndex, Wheel, OutError))
		{
			return false;
		}
		OutSettings.Wheels.Add(MoveTemp(Wheel));
	}

	if (!CirrovaSettingsJsonGetCurve(Root, TEXT("torqueCurve"), OutSettings.EngineTorqueCurve, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetCurve(Root, TEXT("brakingCurve"), OutSettings.EngineBrakingCurve, OutError, TEXT("root"))
		|| !CirrovaSettingsJsonGetCurve(Root, TEXT("steeringSpeedCurve"), OutSettings.SpeedSteeringCurve, OutError, TEXT("root")))
	{
		return false;
	}

	FString ValidationError;
	if (!ValidateResolvedSettings(OutSettings, ValidationError))
	{
		OutError = FString::Printf(TEXT("设置 JSON 校验失败：%s"), *ValidationError);
		return false;
	}

	TArray<uint8> Payload;
	if (!CirrovaSettingsEncodePayload(OutSettings, Payload, OutError)) { return false; }
	const uint64 ComputedLayoutHash = ComputeSettingsLayoutHash();
	const uint64 ComputedContentHash = CirrovaSettingsComputeContentHash(
		static_cast<uint16>(OutSettings.SimulationVersion),
		Payload
	);
	if (LayoutHash != ComputedLayoutHash)
	{
		OutError = TEXT("root.layoutHash: 与当前布局不匹配");
		return false;
	}
	if (ContentHash != ComputedContentHash)
	{
		OutError = TEXT("root.contentHash: 与内容不匹配");
		return false;
	}
	if (PayloadBytes != Payload.Num())
	{
		OutError = FString::Printf(
			TEXT("root.payloadBytes: 声明 %d 与实际 %d 不匹配"),
			PayloadBytes,
			Payload.Num()
		);
		return false;
	}

	OutSettings.LayoutHash = ComputedLayoutHash;
	OutSettings.ContentHash = ComputedContentHash;
	FString Canonical;
	if (!CirrovaSettingsEncodeJsonInternal(
		OutSettings,
		static_cast<uint32>(Payload.Num()),
		ComputedLayoutHash,
		ComputedContentHash,
		Canonical,
		OutError))
	{
		return false;
	}
	OutSettings.CanonicalJson = MoveTemp(Canonical);
	DecodedGuard.bCommitted = true;
	return true;
}
