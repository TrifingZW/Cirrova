#pragma once

#include "CoreMinimal.h"
#include "CirrovaCommandBuffer.h"
#include "CirrovaGameplayBehavior.h"
#include "CirrovaModule.h"
#include "CirrovaModuleRuntime.h"
#include "CirrovaTestPumpExample.generated.h"

namespace CirrovaTestPump
{
	/** 泵模型参数：SI 单位（m³/rev、Pa；效率无量纲）。 */
	struct FPumpParams
	{
		float DisplacementM3PerRev = 5.0e-5f;
		float PressureDeltaPa = 100000.0f;
		float VolumetricEfficiency = 1.0f;
		float MechanicalEfficiency = 1.0f;
	};

	bool ValidateParams(const FPumpParams& Params, FString* OutError = nullptr);

	/** 构造测试泵/调速/预算耗尽执行器。 */
	TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreatePumpExecutor(
		const FPumpParams& Params,
		float MinActiveOmegaRadPerSec = 1.0e-3f
	);
	TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreatePumpGovernorExecutor(
		float TargetOmegaRadPerSec,
		float MaxTorqueNm,
		float ProportionalGain,
		float IntegralGain
	);
	TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreatePumpBudgetHogExecutor();
	/** 正向抽水负载扭矩（N·m）：-Δp·D/(2π·ηm)。 */
	float LoadTorqueNm(const FPumpParams& Params);
	/** 有效转角 Δθ(rad) 对应体积（m³）：ηv·D·Δθ/(2π)。 */
	float EffectiveVolumeM3(const FPumpParams& Params, float DeltaThetaRad);
	/** 入账时显式换算升：1 m³ = 1000 L。 */
	float CubicMetersToLiters(float CubicMeters);

	/** 单次窗口内单台泵的产出增量。 */
	struct FPumpProduction
	{
		int64 PumpStableId = 0;
		float VolumeM3 = 0.0f;
	};

	/** 窗口配额请求。 */
	struct FQuotaRequest
	{
		int64 PumpStableId = 0;
		float MaxM3 = 0.0f;
	};

	/** 窗口配额授予结果。 */
	struct FQuotaGrant
	{
		int64 PumpStableId = 0;
		float GrantedM3 = 0.0f;
	};

	enum class EIntervalResult : uint8
	{
		Applied = 0,
		Buffered = 1,
		Duplicate = 2,
		Stale = 3,
		Invalid = 4,
	};

	/** 窗口结算结果；重送时 bAlreadyApplied=true 且不重复入账。 */
	struct FWindowSettlement
	{
		uint64 WindowId = 0;
		bool bApplied = false;
		bool bAlreadyApplied = false;
		float ProducedM3 = 0.0f;
		float AdmittedM3 = 0.0f;
		float StoredDeltaM3 = 0.0f;
		float BypassedM3 = 0.0f;
		float StoredAfterM3 = 0.0f;
		TArray<FQuotaGrant> Grants;
		TArray<FPumpProduction> ActualProductions;
	};

	/** 取水回执：返回实际发放量；重复 RequestId 幂等返回同一发放量且不再扣减。 */
	struct FExtractionReceipt
	{
		bool bAccepted = false;
		bool bAlreadyApplied = false;
		uint64 RequestId = 0;
		float RequestedM3 = 0.0f;
		float DispensedM3 = 0.0f;
		float RemainingM3 = 0.0f;
	};

	struct FCommittedWindowRecord
	{
		uint64 WindowId = 0;
		uint64 Generation = 1;
		FWindowSettlement Settlement;
	};

	/** 未来缓冲窗口快照记录。 */
	struct FPendingWindowRecord
	{
		uint64 WindowId = 0;
		TArray<FPumpProduction> Productions;
	};

	/** 尚未消费的配额预留快照记录。 */
	struct FReservationRecord
	{
		uint64 WindowId = 0;
		TArray<FQuotaGrant> Grants;
	};

	/**
	 * 水箱/配额账本的可保存状态（版本化纯数据结构，不包含 PT/网络指针）。
	 *
	 * 覆盖库存、业务代次、提交游标、已提交/缓冲窗口、配额预留与取水回执；
	 * 用于运行态存档恢复，不改变网络协议或序列化格式。
	 */
	struct FCirrovaPumpTankOwnerState
	{
		static constexpr uint32 CurrentVersion = 1;

		uint32 Version = CurrentVersion;
		float CapacityM3 = 0.01f;
		float StoredM3 = 0.0f;
		float BypassedM3 = 0.0f;
		float TotalExtractedM3 = 0.0f;
		float TotalAdmittedM3 = 0.0f;
		uint64 BusinessGeneration = 1;
		uint64 NextWindowId = 1;
		uint64 ConfirmedWindowId = 0;
		TArray<FCommittedWindowRecord> CommittedWindows;
		TArray<FPendingWindowRecord> PendingWindows;
		TArray<FReservationRecord> Reservations;
		TArray<FExtractionReceipt> ExtractionReceipts;
	};

	/**
	 * 单一所有者的水箱与配额账本。
	 *
	 * 负责权威区间入账、有界配额预留、显式旁通损耗、幂等取水与按业务代次/窗口游标确认。
	 * 未接入网络协议：仅允许单机 GT 权威路径结算，网络结算显式拒绝。
	 */
	class FCirrovaPumpTankOwner
	{
	public:
		FCirrovaPumpTankOwner() = default;
		explicit FCirrovaPumpTankOwner(const float InCapacityM3) { Reset(InCapacityM3); }

		void Reset(float InCapacityM3);
		void SetBusinessGeneration(uint64 InGeneration);

		float GetCapacityM3() const { return CapacityM3; }
		float GetStoredM3() const { return StoredM3; }
		float GetFreeM3() const;
		float GetReservedM3() const;
		float GetBypassedM3() const { return BypassedM3; }
		float GetTotalExtractedM3() const { return TotalExtractedM3; }
		float GetTotalAdmittedM3() const { return TotalAdmittedM3; }
		uint64 GetNextWindowId() const { return NextWindowId; }
		uint64 GetConfirmedWindowId() const { return ConfirmedWindowId; }
		uint64 GetBusinessGeneration() const { return BusinessGeneration; }
		int32 GetCommittedWindowCount() const { return CommittedWindows.Num(); }
		int32 GetBufferedWindowCount() const { return PendingWindows.Num(); }
		bool IsNetworkSettlementEnabled() const { return false; }
		bool SetNetworkSettlementEnabled(bool bEnable, FString* OutError = nullptr);

		/** 为窗口预留有界配额；同窗口重复预留返回既有授予且不重复占用容量。 */
		TArray<FQuotaGrant> ReserveWindow(
			uint64 WindowId,
			const TArray<FQuotaRequest>& Requests,
			bool* bOutAlreadyReserved = nullptr
		);

		/** 提交窗口产出；按窗口顺序入账、容量裁剪并记录明确旁通；重送幂等、未来窗口缓冲。 */
		FWindowSettlement CommitWindow(
			uint64 WindowId,
			const TArray<FPumpProduction>& Productions,
			EIntervalResult* OutResult = nullptr
		);

		/** 单泵简单区间提交（ERG-08 规则消费/分批重排用），无显式预留时仅受容量限制。 */
		EIntervalResult CommitProducedVolume(uint64 IntervalIndex, float VolumeM3);

		/** 幂等取水：同 RequestId 重复请求返回相同发放量且不重复扣减；空箱/dispense 为实际量。 */
		FExtractionReceipt Extract(uint64 RequestId, float RequestedM3);

		bool TryGetCommittedWindow(uint64 WindowId, FWindowSettlement& OutSettlement) const;
		bool TryGetExtractionReceipt(uint64 RequestId, FExtractionReceipt& OutReceipt) const;

		/** 保存当前完整账本状态（版本化快照；确定性排序，不修改账本）。 */
		FCirrovaPumpTankOwnerState SaveState() const;

		/**
		 * 从版本化快照恢复完整账本状态（全有或全无）。
		 * 拒绝不匹配版本、非法/负/非有限数值、储水量超容量、容量与当前配置不兼容、
		 * 预留/回执/窗口与游标矛盾或守恒不一致；失败时保持原账本不变并返回原因。
		 */
		bool RestoreState(const FCirrovaPumpTankOwnerState& State, FString* OutError = nullptr);

	private:
		struct FReservation
		{
			uint64 WindowId = 0;
			TArray<FQuotaGrant> Grants;
		};

		void ApplyWindow(
			uint64 WindowId,
			const TArray<FPumpProduction>& Productions,
			const TArray<FQuotaGrant>* Grants,
			FWindowSettlement& OutSettlement
		);

		float CapacityM3 = 0.01f;
		// 记录容量是否由 Reset/带容量构造显式配置；默认构造成员可用于恢复容量不兼容检查。
		bool bCapacityConfigured = false;
		float StoredM3 = 0.0f;
		float BypassedM3 = 0.0f;
		float TotalExtractedM3 = 0.0f;
		float TotalAdmittedM3 = 0.0f;
		uint64 BusinessGeneration = 1;
		uint64 NextWindowId = 1;
		uint64 ConfirmedWindowId = 0;
		TMap<uint64, FCommittedWindowRecord> CommittedWindows;
		TMap<uint64, TArray<FPumpProduction>> PendingWindows;
		TMap<uint64, FReservation> Reservations;
		TMap<uint64, FExtractionReceipt> ExtractionReceipts;
	};
}

/** 测试扩展 UObject 水箱所有者；行为模板共享同一实例。 */
UCLASS()
class UTestTankOwner : public UObject
{
	GENERATED_BODY()

public:
	CirrovaTestPump::FCirrovaPumpTankOwner Ledger;

	void Initialize(const float CapacityM3)
	{
		Ledger.Reset(CapacityM3);
	}
};

/**
 * 水箱/泵资源管理行为（测试扩展）：
 * 声明式订阅所有泵的模块输出，按窗口预留配额并回写 Enable 通道到后续物理步输入快照；
 * 结算泵输出到水箱账本并发布通用玩法数值供表现绑定读取。
 */
UCLASS()
class UTestPumpTankManagerBehavior : public UCirrovaGameplayBehavior
{
	GENERATED_BODY()

public:
	UPROPERTY() TObjectPtr<UTestTankOwner> TankOwner;
	UPROPERTY() TArray<int64> PumpStableIds;
	UPROPERTY() TArray<FName> PumpEnableChannels;
	UPROPERTY() float MaxPerPumpPerWindowM3 = 1.0f;
	UPROPERTY() bool bAllowPumping = true;

	int32 EvaluateCount = 0;
	int32 CommittedWindowCount = 0;
	uint64 LastCommittedWindowId = 0;
	bool bLastCommandFlag = false;

	FName GetSpeedKey(int64 PumpStableId) const;
	FName GetFlowKey(int64 PumpStableId) const;
	FName GetAngleKey(int64 PumpStableId) const;
	static FName GetTankLevelKey() { return FName(TEXT("Tank.Level")); }
	static FName GetTankFlowKey() { return FName(TEXT("Tank.FlowLps")); }

	virtual FString GetConfigSignature_Implementation() const override;
	virtual void MigrateStateFrom_Implementation(UCirrovaGameplayBehavior* Previous) override;
	virtual void GetSubscriptions_Implementation(TArray<FCirrovaGameplaySubscription>& OutSubscriptions) const override;
	virtual void OnActivate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override;
	virtual void OnEvaluate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override;
	virtual void OnDeactivate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override;

private:
	void ReserveNextWindow(const FCirrovaGameplayBehaviorContext& Context);
	void ApplyEnableChannels(const FCirrovaGameplayBehaviorContext& Context, const TArray<CirrovaTestPump::FQuotaGrant>& Grants);
	void PublishPresentationValues(const FCirrovaGameplayBehaviorContext& Context, float TotalVolumeM3);

	uint64 ActiveWindowId = 0;
	TArray<float> LastCumulativeM3;
	TArray<float> PendingVolumeM3;
	TArray<float> LastFlowM3PerSec;
	TArray<float> LastSpeedRadPerSec;
	TArray<float> LastEffectiveAngleRad;
};

/** 刷新模块类目录（测试扩展模块类为原生类，目录自动发现）。 */
void RegisterTestPumpExampleModules();
