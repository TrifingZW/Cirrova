#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Engine/EngineTypes.h"
#include "CirrovaIgnitionComponent.generated.h"

class UCirrovaVehicleComponent;

/** 点火状态迁移事件（无载荷）。 */
DECLARE_DYNAMIC_MULTICAST_DELEGATE(FOnIgnitionEventSignature);

/** 点火状态。 */
UENUM(BlueprintType)
enum class ECirrovaIgnitionState : uint8
{
	/** 熄火：油门与原动机禁用。 */
	Off UMETA(DisplayName = "熄火"),

	/** 点火中：油门与原动机禁用，等待点火完成。 */
	Igniting UMETA(DisplayName = "点火中"),

	/** 运行中：油门与原动机放行。 */
	Running UMETA(DisplayName = "运行中")
};

/**
 * Cirrova 载具点火组件。
 *
 * 服务器权威维护点火状态机（熄火 → 点火中 → 运行中/熄火），状态复制到各端。
 * 非运行状态禁用 Throttle 与 EngineEnabled 闸门；计时仅服务器推进，客户端由复制状态驱动
 * 同一套闸门与事件。EndPlay 仅恢复本组件曾禁用的通道，避免误开用户主动禁用的通道。
 */
UCLASS(
	Blueprintable,
	BlueprintType,
	ClassGroup = ("Cirrova"),
	meta = (BlueprintSpawnableComponent, DisplayName = "Cirrova载具点火组件")
)
class CIRROVA_API UCirrovaIgnitionComponent : public UActorComponent
{
	GENERATED_BODY()

public:
#pragma region Parameter

	// 关联的仿真组件引用；引用无效时点火闸门无操作。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadWrite,
		Category = "Cirrova载具点火组件",
		meta = (
			DisplayName = "仿真组件引用",
			UseComponentPicker,
			AllowedClasses = "/Script/Cirrova.CirrovaVehicleComponent"
		)
	)
	FComponentReference SimulationComponentReference{};

	// 点火时长（秒）：从开始点火到进入运行中的等待时间。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadWrite,
		Category = "Cirrova载具点火组件",
		meta = (DisplayName = "点火时长 (s)", ClampMin = "0.0", UIMin = "0.0")
	)
	float IgnitionDuration = 1.5f;

#pragma endregion

#pragma region Event Dispatcher

	// 开始点火时广播（熄火 → 点火中）。
	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具点火组件|事件分发器",
		meta = (DisplayName = "开始点火")
	)
	FOnIgnitionEventSignature OnIgnitionStarted{};

	// 点火成功时广播（点火中 → 运行中）。
	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具点火组件|事件分发器",
		meta = (DisplayName = "点火成功")
	)
	FOnIgnitionEventSignature OnIgnitionSucceeded{};

	// 点火取消时广播（点火中 → 熄火）。
	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具点火组件|事件分发器",
		meta = (DisplayName = "点火取消")
	)
	FOnIgnitionEventSignature OnIgnitionCancelled{};

	// 熄火时广播（运行中 → 熄火）。
	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具点火组件|事件分发器",
		meta = (DisplayName = "熄火")
	)
	FOnIgnitionEventSignature OnIgnitionShutdown{};

#pragma endregion

private:
#pragma region State

	// 缓存的仿真组件（弱引用，引用无效时为空）。
	TWeakObjectPtr<UCirrovaVehicleComponent> SimulationComponent = nullptr;

	// 当前点火状态（复制）。
	UPROPERTY(ReplicatedUsing = OnRep_IgnitionState)
	ECirrovaIgnitionState IgnitionState = ECirrovaIgnitionState::Off;

	// 服务器在修改状态前记录的前值；随状态复制，客户端据此生成事件而不依赖 RPC 顺序。
	UPROPERTY(Replicated)
	ECirrovaIgnitionState PreviousStateForRep = ECirrovaIgnitionState::Off;

	// 点火计时句柄（仅服务器）。
	FTimerHandle IgnitionTimer{};

	// 本组件施加的闸门状态与施加前旧值。
	bool bThrottleGateApplied = false;
	bool bEngineGateApplied = false;
	bool bSavedThrottleEnabled = true;
	bool bSavedEngineEnabled = true;

	// 告警一次标记。
	bool bWarnedMissingSimulation = false;

#pragma endregion

public:
#pragma region Constructors

	UCirrovaIgnitionComponent();

#pragma endregion

#pragma region ActorComponent Interface

	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;

#pragma endregion

#pragma region API

	/** 获取当前点火状态。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具点火组件|API",
		meta = (DisplayName = "获取点火状态")
	)
	ECirrovaIgnitionState GetIgnitionState() const { return IgnitionState; }

	/** 是否处于点火中。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具点火组件|API",
		meta = (DisplayName = "是否点火中")
	)
	bool IsIgniting() const { return IgnitionState == ECirrovaIgnitionState::Igniting; }

	/** 是否处于运行中。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具点火组件|API",
		meta = (DisplayName = "是否运行中")
	)
	bool IsRunning() const { return IgnitionState == ECirrovaIgnitionState::Running; }

	/**
	 * 开始点火。
	 *
	 * 服务器权威，仅熄火状态可调用；进入点火中后禁用油门与原动机，
	 * 经过 IgnitionDuration 秒进入运行中并放行。
	 */
	UFUNCTION(
		BlueprintCallable,
		BlueprintAuthorityOnly,
		Category = "Cirrova载具点火组件|API",
		meta = (DisplayName = "开始点火")
	)
	void StartIgnition();

	/**
	 * 取消点火。
	 *
	 * 服务器权威，仅点火中可调用；停止计时并回到熄火，闸门保持禁用。
	 */
	UFUNCTION(
		BlueprintCallable,
		BlueprintAuthorityOnly,
		Category = "Cirrova载具点火组件|API",
		meta = (DisplayName = "取消点火")
	)
	void CancelIgnition();

	/**
	 * 熄火。
	 *
	 * 服务器权威；运行中回到熄火，点火中调用等价于取消点火。
	 */
	UFUNCTION(
		BlueprintCallable,
		BlueprintAuthorityOnly,
		Category = "Cirrova载具点火组件|API",
		meta = (DisplayName = "熄火")
	)
	void Shutdown();

	/** 客户端请求开始点火（服务器校验后转调 StartIgnition）。 */
	UFUNCTION(
		Server,
		Reliable,
		BlueprintCallable,
		Category = "Cirrova载具点火组件|API",
		meta = (DisplayName = "请求开始点火")
	)
	void ServerRequestStartIgnition();

	/** 客户端请求熄火（服务器校验后转调 Shutdown）。 */
	UFUNCTION(
		Server,
		Reliable,
		BlueprintCallable,
		Category = "Cirrova载具点火组件|API",
		meta = (DisplayName = "请求熄火")
	)
	void ServerRequestShutdown();

	/**
	 * IgnitionState 复制回调。
	 *
	 * 客户端收到复制值后应用闸门并广播状态迁移事件；状态未变化时跳过。
	 *
	 * @param OldState 复制前的旧状态。
	 */
	UFUNCTION()
	void OnRep_IgnitionState(ECirrovaIgnitionState OldState);

#pragma endregion

private:
#pragma region Internal Function

	/** 解析 SimulationComponentReference 并缓存仿真组件。 */
	void ResolveSimulationComponent();

	/** 是否拥有权威。 */
	bool HasAuthority() const;

	/** 服务器权威地设置点火状态并应用闸门与事件。 */
	void SetIgnitionState(ECirrovaIgnitionState NewState);

	/** 应用状态变化：更新闸门并按迁移广播事件。 */
	void ApplyState(ECirrovaIgnitionState OldState, ECirrovaIgnitionState NewState);

	/** 按状态应用油门与原动机闸门。 */
	void ApplyGate(ECirrovaIgnitionState State);

	/** 恢复本组件施加的闸门。 */
	void RestoreAppliedGates();

	/** 按状态迁移广播对应事件。 */
	void BroadcastTransition(ECirrovaIgnitionState OldState, ECirrovaIgnitionState NewState);

	/** 点火计时结束：点火中 → 运行中。 */
	void FinishIgnition();

#pragma endregion
};
