#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaObservation.h"
#include "CirrovaOutputContract.h"
#include "CirrovaVehicleTopology.h"
#include "CirrovaGameplayBehavior.generated.h"

class AActor;
class UCirrovaVehicleComponent;

/** 玩法行为能力位：模板声明所需能力，宿主按实际提供的频道/项目接口计算可用能力。 */
namespace CirrovaGameplayCapability
{
	inline constexpr uint32 Observation = 1u << 0;
	inline constexpr uint32 ContinuousControl = 1u << 1;
	inline constexpr uint32 DiscreteAction = 1u << 2;
	inline constexpr uint32 ProjectCall = 1u << 3;
	inline constexpr uint32 RadialDamage = 1u << 4;
	inline constexpr uint32 RadialImpulse = 1u << 5;
	/** 可回滚预测兼容通道；当前宿主不提供该能力。 */
	inline constexpr uint32 PredictionCompatible = 1u << 6;
	inline constexpr uint32 All = Observation | ContinuousControl | DiscreteAction | ProjectCall
		| RadialDamage | RadialImpulse | PredictionCompatible;

	CIRROVA_API FString DescribeCapabilities(uint32 Capabilities);
	CIRROVA_API FString DescribeMissingCapabilities(uint32 Required, uint32 Available);
}

/** 玩法行为生命周期：解析 → 激活 → 消费结果/交互 → 停用 → 释放。 */
UENUM(BlueprintType)
enum class ECirrovaBehaviorLifecycleState : uint8
{
	Declared UMETA(DisplayName = "已声明"),
	Resolved UMETA(DisplayName = "已解析"),
	Active UMETA(DisplayName = "已激活"),
	Deactivated UMETA(DisplayName = "已停用"),
	Released UMETA(DisplayName = "已释放"),
};

/** 声明式订阅种类：只读观测键、模块输出键或玩法事件键。 */
UENUM(BlueprintType)
enum class ECirrovaGameplaySubscriptionKind : uint8
{
	Observation UMETA(DisplayName = "观测键"),
	ModuleOutput UMETA(DisplayName = "模块输出键"),
	Event UMETA(DisplayName = "事件键"),
};

/** 单一订阅项：键 + 可选模块稳定 ID；行为仅在订阅源变化或事件到达时求值。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaGameplaySubscription
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Behavior")
	ECirrovaGameplaySubscriptionKind Kind = ECirrovaGameplaySubscriptionKind::Observation;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Behavior")
	FName Key;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Behavior")
	int64 ModuleStableId = 0;
};

/** 玩法事件：由行为发出，交付给同修订内订阅该键的其他行为并记录摘要。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaGameplayEvent
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	FName Key;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	FName SourceBehaviorId;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	FName ModuleType;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	int64 ModuleStableId = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	int64 RequestId = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	float Value = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	bool bValid = true;
};

/** 玩法诊断：定位行为、模块、键/频道、预期/实际与建议动作。 */
struct CIRROVA_API FCirrovaGameplayDiagnostic
{
	bool bError = true;
	FName Code;
	FName BehaviorId;
	FName ModuleType;
	int64 ModuleStableId = 0;
	FName Key;
	FName Channel;
	FString Expected;
	FString Actual;
	FString Message;
	FString SuggestedAction;

	bool IsError() const { return bError; }
};

/** 径向伤害请求：由项目伤害能力执行，内核不假设热力学或伤害模型。 */
struct CIRROVA_API FCirrovaGameplayDamageRequest
{
	FVector Origin = FVector::ZeroVector;
	float RadiusCm = 0.0f;
	float BaseDamage = 0.0f;
	FName SourceBehaviorId;
	FName ModuleType;
	int64 ModuleStableId = 0;
	int64 RequestId = 0;
};

/** 径向冲量请求：由项目冲量/爆炸能力执行；当前无回滚预测通道，仅在 GT 权威路径提交一次。 */
struct CIRROVA_API FCirrovaGameplayImpulseRequest
{
	FVector Origin = FVector::ZeroVector;
	float RadiusCm = 0.0f;
	float Strength = 0.0f;
	FName SourceBehaviorId;
	FName ModuleType;
	int64 ModuleStableId = 0;
	int64 RequestId = 0;
};

/** 通用离散动作请求；由项目离散动作能力执行。 */
struct CIRROVA_API FCirrovaGameplayDiscreteActionRequest
{
	FName ActionKey;
	float Value = 0.0f;
	FName SourceBehaviorId;
	FName ModuleType;
	int64 ModuleStableId = 0;
	int64 RequestId = 0;
};

/** 项目接口调用请求；用于调用现有爆炸组件或项目现有能力，无需实现 FCirrovaModuleExecutor。 */
struct CIRROVA_API FCirrovaGameplayProjectCall
{
	FName FunctionKey;
	FString Payload;
	FName SourceBehaviorId;
	FName ModuleType;
	int64 ModuleStableId = 0;
	int64 RequestId = 0;
};

/** 行为迁移/增删摘要：按已生效修订记录行为实例变化。 */
struct CIRROVA_API FCirrovaGameplayBehaviorTransition
{
	uint64 PreviousRevision = 0;
	uint64 Revision = 0;
	TArray<FName> Added;
	TArray<FName> Removed;
	TArray<FName> Migrated;
};

/** 项目观测提供者绑定：仅在行为订阅相应键时查询。 */
struct CIRROVA_API FCirrovaGameplayObservationProviderBinding
{
	FName ProviderId;
	TWeakObjectPtr<UObject> Owner;
	TFunction<bool(FName Key, float& OutValue)> Query;
};

/** 单次行为回调的 GT 上下文；请求只进入队列，不直接重入物理/计划遍历或创建物理节点。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaGameplayBehaviorContext
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	TObjectPtr<UCirrovaVehicleComponent> Vehicle = nullptr;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	int32 InstanceSlot = INDEX_NONE;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	FName ModuleType;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	int64 ModuleStableId = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	FName BehaviorId;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	float DeltaTime = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Behavior")
	TArray<FCirrovaGameplayEvent> TriggeredEvents;

	bool TryReadObservation(FName Key, FCirrovaObservationSample& OutSample) const;

	bool TryReadModuleOutput(int64 InModuleStableId, FName Key, FCirrovaModuleOutputValue& OutValue) const;

	bool TryGetGameplayFlag(FName Key, bool& bOutValue) const;

	void SetGameplayFlag(FName Key, bool bValue) const;

	bool RequestControl(FName Channel, float Value) const;

	bool ClearControl(FName Channel) const;

	bool RequestDiscreteAction(FName ActionKey, int64 RequestId, float Value) const;

	bool RequestRadialDamage(const FVector& Origin, float RadiusCm, float BaseDamage, int64 RequestId) const;

	bool RequestRadialImpulse(const FVector& Origin, float RadiusCm, float Strength, int64 RequestId) const;

	bool CallProject(FName FunctionKey, int64 RequestId, const FString& Payload) const;

	bool EmitEvent(FName EventKey, int64 RequestId, float Value) const;

	bool ScheduleTimer(FName TaskId, float DelaySeconds) const;

	bool CancelTimer(FName TaskId) const;

	bool RequestModuleGraphChange(const FCirrovaModuleGraphDocument& Document) const;

	bool RequestDestroyActor() const;

	TArray<FCirrovaGameplayEvent> GetTriggeredEvents() const;

	bool TryGetTriggeredEvent(FName EventKey, FCirrovaGameplayEvent& OutEvent) const;
};

/**
 * GT 玩法行为策略基类。
 *
 * 模板只保存配置；组件按（车辆、模块、行为 ID）复制实例并管理生命周期。
 * 模板/CDO/解析阶段不启动计时器；计时器只在激活状态由宿主管理并在停用/释放时取消。
 * 所有回调均为 BlueprintNativeEvent：蓝图子类可覆盖，C++ 子类实现对应 `_Implementation`。
 */
UCLASS(BlueprintType, Blueprintable, Abstract)
class CIRROVA_API UCirrovaGameplayBehavior : public UObject
{
	GENERATED_BODY()

public:
	/** 行为稳定 ID（与目标模块组合构成实例键）。 */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova|Behavior")
	FName BehaviorId;

	/** 目标模块类型或纯 GT 模块作用域类型。 */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova|Behavior")
	FName TargetModuleType;

	/** 目标模块稳定 ID；0 表示模块类型内的独立 GT 作用域。 */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova|Behavior")
	int64 TargetModuleStableId = 0;

	/** 同一模块内多个行为的确定性执行顺序（越小越先）。 */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova|Behavior")
	int32 Order = 0;

	/** true 时仅在该修订包含目标物理模块时生成槽位；false 表示纯 GT 作用域，不生成物理节点。 */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova|Behavior")
	bool bRequiresPhysicsModule = true;

	/** 独占资源键：同层多个激活行为声明相同资源时，先序者获得写入权，后者激活被拒绝并诊断。 */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova|Behavior")
	TArray<FName> ClaimedResources;

	/** 所需宿主/项目能力位（见 CirrovaGameplayCapability）；不足时激活被拒绝并返回能力诊断。 */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova|Behavior")
	int32 RequiredCapabilities = 0;

	/** 声明订阅；宿主仅在这些源变化或事件到达时调用 OnEvaluate。 */
	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Cirrova|Behavior")
	void GetSubscriptions(TArray<FCirrovaGameplaySubscription>& OutSubscriptions) const;

	/** 解析：只读取配置与上下文，不得启动计时器。 */
	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Cirrova|Behavior")
	void OnResolve(const FCirrovaGameplayBehaviorContext& Context);

	/** 激活：此刻起允许声明计时器与请求动作。 */
	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Cirrova|Behavior")
	void OnActivate(const FCirrovaGameplayBehaviorContext& Context);

	/** 消费结果/交互：仅在订阅源变化、首次激活或事件到达时调用。 */
	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Cirrova|Behavior")
	void OnEvaluate(const FCirrovaGameplayBehaviorContext& Context);

	/** 宿主计时器到期回调；取消后不再触发。 */
	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Cirrova|Behavior")
	void OnTimer(const FCirrovaGameplayBehaviorContext& Context, FName TaskId);

	/** 停用：宿主已撤销订阅、计时器与控制请求。 */
	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Cirrova|Behavior")
	void OnDeactivate(const FCirrovaGameplayBehaviorContext& Context);

	/** 释放：实例即将丢弃。 */
	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Cirrova|Behavior")
	void OnRelease(const FCirrovaGameplayBehaviorContext& Context);

	/** 同 ID 且同类型但配置变化时，显式决定迁移哪些兼容数据；类型变化不调用。 */
	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Cirrova|Behavior")
	void MigrateStateFrom(UCirrovaGameplayBehavior* Previous);

	/** 配置签名：相同人员/配置除外的变化用于判定是否需要重新实例化；子类应包含自有配置字段。 */
	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Cirrova|Behavior")
	FString GetConfigSignature() const;
};
