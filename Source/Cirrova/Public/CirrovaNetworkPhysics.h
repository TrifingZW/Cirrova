#pragma once

#include "CoreMinimal.h"
#include "Containers/ArrayView.h"
#include "CirrovaVehicleInput.h"
#include "Physics/NetworkPhysicsComponent.h"

#include <atomic>

#include "CirrovaNetworkPhysics.generated.h"

/** 网络物理数据边界常量。 */
struct CIRROVA_API FCirrovaNetworkLimits
{
	/** 控制快照 Channels/States 数组各自上限。 */
	static constexpr uint32 MaxChannels = 64;
	/** 状态记录数量上限。 */
	static constexpr uint32 MaxUnits = 64;
	/** 单条状态记录字段上限。 */
	static constexpr uint32 MaxValuesPerUnit = 16;
	/** 单个 NetSerialize 负载字节预算（不含引擎帧头）。 */
	static constexpr uint32 MaxSerializedBytes = 32 * 1024;
	/** 协议版本；读取时不匹配整包拒绝。 */
	static constexpr uint32 ProtocolVersion = 1;
	/** 当前状态记录结构版本；读取时不匹配整包拒绝。 */
	static constexpr uint16 StateRecordVersion = 1;
	/** 挡位合法范围 [-MaxGear, MaxGear]。 */
	static constexpr int32 MaxGear = 8;
	/** QuantizationSteps 上限（仅信息/调试字段）。 */
	static constexpr uint32 MaxQuantizationSteps = 65535;
	/** CompareData 连续量绝对误差容差。 */
	static constexpr float CompareTolerance = 1e-3f;
};

/** 网络通道线类型标签：0 Bool、1 Int、2 Float、3 Vector2。 */
namespace CirrovaNetworkChannelType
{
	constexpr uint8 Bool = 0;
	constexpr uint8 Int = 1;
	constexpr uint8 Float = 2;
	constexpr uint8 Vector2 = 3;
}

/** 控制快照 Flags 位定义。 */
namespace CirrovaNetworkControlFlags
{
	constexpr uint32 KeepAwake = 1u << 0;
	constexpr uint32 ReverseRequest = 1u << 1;
	constexpr uint32 ChangeUp = 1u << 2;
	constexpr uint32 ChangeDown = 1u << 3;
	constexpr uint32 NeutralReset = 1u << 4;
	constexpr uint32 EngineEnabled = 1u << 5;
	/** 全部有效标志位；未知位在 ValidateData 中清除。 */
	constexpr uint32 RedundantMask = KeepAwake | ReverseRequest | ChangeUp | ChangeDown | NeutralReset | EngineEnabled;
	constexpr uint32 KnownMask = RedundantMask;
}

/** 单个命名通道的网络传输形式：稳定通道哈希 + 紧凑类型化值。 */
USTRUCT()
struct CIRROVA_API FCirrovaNetworkChannelValue
{
	GENERATED_BODY()

	uint32 ChannelId = 0;
	uint8 Type = 0;
	int32 IntValue = 0;
	float FloatValue = 0.0f;
	float VecX = 0.0f;
	float VecY = 0.0f;
};

/** 一帧输入控制快照：连续控制 + 离散挡位/标志 + 命名通道/状态通道。 */
USTRUCT()
struct CIRROVA_API FCirrovaNetworkControlSnapshot
{
	GENERATED_BODY()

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
	uint32 Flags = CirrovaNetworkControlFlags::EngineEnabled;
	/** 按 ChannelId 严格升序唯一，数量 <= MaxChannels。 */
	TArray<FCirrovaNetworkChannelValue> Channels;
	/** 按 ChannelId 严格升序唯一，数量 <= MaxChannels。 */
	TArray<FCirrovaNetworkChannelValue> States;
	uint32 QuantizationSteps = 0;
	int32 InputTimestamp = 0;

	/** 恢复中性控制：连续量 0、Gear=1、仅保留 EngineEnabled 标志。 */
	void ResetToNeutral()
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
		Flags = CirrovaNetworkControlFlags::EngineEnabled;
		Channels.Reset();
		States.Reset();
		QuantizationSteps = 0;
		InputTimestamp = 0;
	}
};

/** 自描述状态记录：稳定键/类型哈希、版本、定长字段值（Values 固定 16 槽，有效项见 FieldCount）。 */
USTRUCT()
struct CIRROVA_API FCirrovaNetworkStateRecord
{
	GENERATED_BODY()

	FCirrovaNetworkStateRecord()
	{
		FMemory::Memzero(Values, sizeof(Values));
	}

	uint32 KeyHash = 0;
	uint32 TypeHash = 0;
	uint16 Version = 0;
	uint8 FieldCount = 0;
	float Values[16];
};

/** 输入历史帧数据（USTRUCT + StructOps NetSerialize）。 */
USTRUCT()
struct CIRROVA_API FCirrovaNetworkInputs : public FNetworkPhysicsData
{
	GENERATED_BODY()

	uint32 ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
	FCirrovaNetworkControlSnapshot Control;

	virtual void ApplyData(UActorComponent* NetworkComponent) const override;
	virtual void BuildData(const UActorComponent* NetworkComponent) override;
	virtual void InterpolateData(const FNetworkPhysicsData& MinData, const FNetworkPhysicsData& MaxData) override;
	virtual void MergeData(const FNetworkPhysicsData& FromData) override;
	virtual void DecayData(float DecayAmount) override;
	virtual void ValidateData(const UActorComponent* NetworkComponent) override;
	virtual bool CompareData(const FNetworkPhysicsData& PredictedData) override;
	virtual const FString DebugData() override;

	/** 非虚 NetSerialize；由 TStructOpsTypeTraits 的 WithNetSerializer 接入引擎 StructOps。 */
	bool NetSerialize(FArchive& Ar, class UPackageMap* Map, bool& bOutSuccess);
};

template<>
struct TStructOpsTypeTraits<FCirrovaNetworkInputs> : public TStructOpsTypeTraitsBase2<FCirrovaNetworkInputs>
{
	enum
	{
		WithNetSerializer = true,
	};
};

/** 状态历史帧数据：当前计划布局哈希 + 按 KeyHash 严格升序唯一的记录数组。 */
USTRUCT()
struct CIRROVA_API FCirrovaNetworkState : public FNetworkPhysicsData
{
	GENERATED_BODY()

	uint32 ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
	uint32 LayoutHash = 0;
	/** 按 KeyHash 严格升序唯一，数量 <= MaxUnits。 */
	TArray<FCirrovaNetworkStateRecord> Records;

	virtual void ApplyData(UActorComponent* NetworkComponent) const override;
	virtual void BuildData(const UActorComponent* NetworkComponent) override;
	virtual void InterpolateData(const FNetworkPhysicsData& MinData, const FNetworkPhysicsData& MaxData) override;
	virtual void MergeData(const FNetworkPhysicsData& FromData) override;
	virtual void DecayData(float DecayAmount) override;
	virtual void ValidateData(const UActorComponent* NetworkComponent) override;
	virtual bool CompareData(const FNetworkPhysicsData& PredictedData) override;
	virtual const FString DebugData() override;

	/** 非虚 NetSerialize；由 TStructOpsTypeTraits 的 WithNetSerializer 接入引擎 StructOps。 */
	bool NetSerialize(FArchive& Ar, class UPackageMap* Map, bool& bOutSuccess);
};

template<>
struct TStructOpsTypeTraits<FCirrovaNetworkState> : public TStructOpsTypeTraitsBase2<FCirrovaNetworkState>
{
	enum
	{
		WithNetSerializer = true,
	};
};

/** 进程内状态快照：与网络状态共用自描述记录，并附带底盘位姿用于确定性回放。 */
USTRUCT()
struct CIRROVA_API FCirrovaStateSnapshot
{
	GENERATED_BODY()

	uint32 ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
	uint32 LayoutHash = 0;
	float SimTime = 0.0f;
	TArray<FCirrovaNetworkStateRecord> Records;
	bool bHasChassisPose = false;
	FVector ChassisLocationCm = FVector::ZeroVector;
	FQuat ChassisRotation = FQuat::Identity;
	FVector LinearVelocityCmPerSec = FVector::ZeroVector;
	FVector AngularVelocityRadPerSec = FVector::ZeroVector;
};

/** 引擎 UNetworkPhysicsComponent::CreateDataHistory<FCirrovaNetworkPhysicsTraits>() 接入类型。 */
struct FCirrovaNetworkPhysicsTraits
{
	using InputsType = FCirrovaNetworkInputs;
	using StatesType = FCirrovaNetworkState;
};

/** PT/GT 线程安全数据桥：数据对象只通过桥交换快照，不访问组件其他成员。 */
struct CIRROVA_API FCirrovaNetworkBridge
{
	mutable FCriticalSection Lock;
	/** GT -> PT 本机最新控制快照。 */
	FCirrovaNetworkControlSnapshot LatestLocalInput;
	bool bHasLatestLocalInput = false;
	/** PT ApplyData 写入的网络输入槽。 */
	FCirrovaNetworkControlSnapshot AppliedNetworkInput;
	bool bHasAppliedNetworkInput = false;
	/** PT 每步末生成/重演帧更新的当前状态镜像。 */
	FCirrovaNetworkState CurrentState;
	bool bHasCurrentState = false;
	/** 当前状态对应的模拟时间与底盘物理位姿（快照 API 使用）。 */
	float CurrentSimTime = 0.0f;
	bool bHasCurrentChassisPose = false;
	FVector CurrentChassisLocationCm = FVector::ZeroVector;
	FQuat CurrentChassisRotation = FQuat::Identity;
	FVector CurrentChassisLinearVelocityCmPerSec = FVector::ZeroVector;
	FVector CurrentChassisAngularVelocityRadPerSec = FVector::ZeroVector;
	/** PT ApplyData 写入的待应用网络状态槽。 */
	FCirrovaNetworkState AppliedNetworkState;
	bool bHasAppliedNetworkState = false;
	/** GT 排队的状态快照恢复（PT 步边界消费；消费后清零）。 */
	FCirrovaStateSnapshot PendingRestoreSnapshot;
	bool bHasPendingRestoreSnapshot = false;
	std::atomic<bool> bLocallyControlled{false};
	std::atomic<bool> bResimming{false};
	std::atomic<int32> PendingStateApplyRevision{0};
	std::atomic<int32> SerializationRejectedCount{0};
	std::atomic<int32> ApplyFailedCount{0};
	/** 每车网络负载字节累计（NetSerialize 保存路径统计；不改变输出字节或格式）。 */
	std::atomic<uint64> NetworkInputFullBytes{0};
	std::atomic<uint64> NetworkInputDeltaBytes{0};
	std::atomic<uint64> NetworkStateFullBytes{0};
	std::atomic<uint64> NetworkStateDeltaBytes{0};
	/** PT 模块命令缓冲队列的只读统计（每步更新；budget/格式不变）。 */
	std::atomic<int32> ModuleCommandLast{0};
	std::atomic<int32> ModuleCommandPeak{0};
	std::atomic<int64> ModuleCommandSamples{0};
	/** 重演地面缓存诊断计数（PT 更新，GT 只读）。 */
	std::atomic<int32> ResimGroundCacheHits{0};
	std::atomic<int32> ResimGroundCacheMisses{0};
	std::atomic<int32> ResimGroundDynamicInvalidations{0};
};

/** 注册组件拥有者的网络桥（线程安全；同一 Owner 重复注册覆盖旧桥）。 */
CIRROVA_API void RegisterCirrovaNetworkBridge(const UActorComponent* Owner, const TSharedPtr<FCirrovaNetworkBridge>& Bridge);

/** 注销组件拥有者的网络桥。 */
CIRROVA_API void UnregisterCirrovaNetworkBridge(const UActorComponent* Owner);

/** 查找组件拥有者的网络桥；不存在返回空。 */
CIRROVA_API TSharedPtr<FCirrovaNetworkBridge> FindCirrovaNetworkBridge(const UActorComponent* Owner);

/** FNV-1a 32（UTF-8）命名通道哈希；与 StableKeyHash 共用算法。 */
CIRROVA_API uint32 CirrovaNetworkChannelId(const FName& Name);

/** FNV-1a 32（UTF-8）稳定键哈希。 */
CIRROVA_API uint32 CirrovaNetworkStableKeyHash(const FString& Key);

/** FNV-1a 32（UTF-8）类型名哈希。 */
CIRROVA_API uint32 CirrovaNetworkTypeHash(const FString& TypeName);

/** 本地命名通道值转换为网络通道值（同时登记名称以便反向解析）。 */
CIRROVA_API FCirrovaNetworkChannelValue CirrovaNetworkChannelValueFromInput(const FName& Name, const FCirrovaChannelValue& Value);

/** 网络通道值转回输入值并解析本地名称；名称未登记时返回 false（输出置默认）。 */
CIRROVA_API bool CirrovaNetworkChannelValueToInput(const FCirrovaNetworkChannelValue& NetValue, FName& OutName, FCirrovaChannelValue& OutValue);

/** 网络通道值转回输入类型与值（不需要名称表）；类型非法时返回 false。 */
CIRROVA_API bool CirrovaNetworkChannelValueToInput(const FCirrovaNetworkChannelValue& NetValue, ECirrovaChannelType& OutType, FCirrovaChannelValue& OutValue);

/** 构造状态记录：哈希稳定键/类型名，裁剪到 MaxValuesPerUnit，非有限值归零并清零未使用槽。 */
CIRROVA_API FCirrovaNetworkStateRecord CirrovaMakeNetworkStateRecord(const FString& StableKey, const FString& TypeName, uint16 Version, TConstArrayView<float> Values);

/** 按键哈希查找状态记录（线性扫描，不要求数组有序）；未找到返回 false。 */
CIRROVA_API bool CirrovaFindNetworkStateRecord(const FCirrovaNetworkState& State, uint32 KeyHash, FCirrovaNetworkStateRecord& OutRecord);

/** 插入或替换状态记录，保持按 KeyHash 升序唯一；清洗 FieldCount/非有限值/未使用槽，满额时拒绝新键。 */
CIRROVA_API void CirrovaSetNetworkStateRecord(FCirrovaNetworkState& State, const FCirrovaNetworkStateRecord& Record);

/** 全局 NetSerialize 失败计数（含保存/读取失败；桥存在时同步累加其 SerializationRejectedCount）。 */
CIRROVA_API int32 CirrovaNetworkGetSerializeRejectedCount();

/** 清零全局 NetSerialize 失败计数。 */
CIRROVA_API void CirrovaNetworkResetSerializeRejectedCount();

/** 网络数据纯自检结果（供 CORE 与网络自检复用，不访问世界/UObject）。 */
struct FCirrovaNetworkSelfTestResult
{
	int32 Checks = 0;
	TArray<FString> Failures;
};

/** 完整/delta 往返与 fuzz（截断、超限、NaN/Inf、重复/乱序键、版本/协议/布局）自检。 */
CIRROVA_API FCirrovaNetworkSelfTestResult RunCirrovaNetworkSerializationSelfTests();

/** 输入/状态 ValidateData/CompareData/Interpolate/Merge/Decay/记录辅助函数/桥注册表自检。 */
CIRROVA_API FCirrovaNetworkSelfTestResult RunCirrovaNetworkSemanticsSelfTests();
