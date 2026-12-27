#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Engine/EngineTypes.h"
#include "Engine/HitResult.h"
#include "Math/NumericLimits.h"
#include "CirrovaVehicleSoundComponent.generated.h"

class AActor;
class UAudioComponent;
class UPrimitiveComponent;
class USoundBase;
class UCirrovaVehicleComponent;

/**
 * Cirrova 载具声音组件。
 *
 * 世界作用域观察者：显式引用仿真组件与音频组件，拉取连续遥测（RPM/车速/扭矩/挡位）写入
 * UAudioComponent 的 ISoundParameterControllerInterface 参数，订阅离散事件（换挡/打滑/触底）
 * 与底盘根组件碰撞事件推送触发参数。
 * 不做本地玩家过滤，AI 与远端载具同样发声；引用缺失或类型不符时保持静默并只告警一次。
 */
UCLASS(
	Blueprintable,
	BlueprintType,
	ClassGroup = ("Cirrova"),
	meta = (BlueprintSpawnableComponent, DisplayName = "Cirrova载具声音组件")
)
class CIRROVA_API UCirrovaVehicleSoundComponent : public UActorComponent
{
	GENERATED_BODY()

public:
#pragma region Parameter

	// 关联的仿真组件引用（观察对象：拉取连续状态、订阅离散事件）。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件",
		meta = (
			DisplayName = "仿真组件引用",
			UseComponentPicker,
			AllowedClasses = "/Script/Cirrova.CirrovaVehicleComponent"
		)
	)
	FComponentReference SimulationComponentReference{};

	// 承载发声的音频组件引用。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件",
		meta = (
			DisplayName = "音频组件引用",
			UseComponentPicker,
			AllowedClasses = "/Script/Engine.AudioComponent"
		)
	)
	FComponentReference AudioComponentReference{};

	// 可选音源资产（设置到音频组件；留空时沿用音频组件自身配置的音源）。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件",
		meta = (DisplayName = "音源资产")
	)
	TObjectPtr<USoundBase> SoundSource = nullptr;

	// BeginPlay 时自动开始播放。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件",
		meta = (DisplayName = "自动播放")
	)
	bool bAutoPlay = true;

	// RPM 归一化上限回退值：遥测取不到最大转速时使用。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件",
		meta = (DisplayName = "RPM 归一回退上限", ClampMin = "1.0", UIMin = "1.0")
	)
	float FallbackMaxEngineRPM = 6000.0f;

	// 车速归一化上限（km/h）。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件",
		meta = (DisplayName = "车速归一化上限 (km/h)", ClampMin = "1.0", UIMin = "1.0")
	)
	float MaxSpeedKmh = 120.0f;

	// 碰撞触发阈值：法向冲量模长低于该值的接触不触发碰撞事件。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件",
		meta = (DisplayName = "碰撞触发阈值", ClampMin = "0.0", UIMin = "0.0")
	)
	float CollisionImpulseThreshold = 1000.0f;

	// RPM 参数名：归一化原动机转速 [0, 1]。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件|参数名",
		meta = (DisplayName = "RPM 参数名")
	)
	FName RPMParameterName = TEXT("RPM");

	// 原动机净扭矩参数名：N·m 原始值直传（负值为制动方向）。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件|参数名",
		meta = (DisplayName = "引擎扭矩参数名")
	)
	FName EngineTorqueParameterName = TEXT("EngineTorque");

	// 车速参数名：归一化车速 [0, 1]。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件|参数名",
		meta = (DisplayName = "车速参数名")
	)
	FName SpeedParameterName = TEXT("Speed");

	// 挡位参数名：整数直传（0 空挡，负值倒挡）。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件|参数名",
		meta = (DisplayName = "挡位参数名")
	)
	FName GearParameterName = TEXT("Gear");

	// 换挡触发参数名。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件|触发名",
		meta = (DisplayName = "换挡触发名")
	)
	FName GearShiftedTriggerName = TEXT("GearShifted");

	// 车轮打滑开始触发参数名。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件|触发名",
		meta = (DisplayName = "打滑开始触发名")
	)
	FName WheelSlipStartedTriggerName = TEXT("WheelSlipStarted");

	// 车轮打滑停止触发参数名。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件|触发名",
		meta = (DisplayName = "打滑停止触发名")
	)
	FName WheelSlipStoppedTriggerName = TEXT("WheelSlipStopped");

	// 悬挂触底触发参数名。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件|触发名",
		meta = (DisplayName = "悬挂触底触发名")
	)
	FName SuspensionBottomedOutTriggerName = TEXT("SuspensionBottomedOut");

	// 碰撞触发参数名。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件|触发名",
		meta = (DisplayName = "碰撞触发名")
	)
	FName CollisionImpactTriggerName = TEXT("CollisionImpact");

	// 碰撞强度参数名：法向冲量模长原始值直传。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具声音组件|参数名",
		meta = (DisplayName = "碰撞强度参数名")
	)
	FName ImpactStrengthParameterName = TEXT("ImpactStrength");

#pragma endregion

private:
#pragma region State

	// 运行时解析的仿真组件缓存（弱引用，引用无效时为空）。
	TWeakObjectPtr<UCirrovaVehicleComponent> SimulationComponent = nullptr;

	// 运行时解析的音频组件缓存（外部装配，不持有生命周期所有权）。
	UPROPERTY(Transient)
	TObjectPtr<UAudioComponent> AudioComponent = nullptr;

	// 已订阅碰撞事件的底盘根图元组件。
	TWeakObjectPtr<UPrimitiveComponent> CollisionRoot = nullptr;

	// 最近一次写入的参数缓存，用于变更检测。
	float LastPushedRPM = -1.0f;
	float LastPushedSpeed = -1.0f;
	float LastPushedTorque = TNumericLimits<float>::Lowest();
	int32 LastPushedGear = INDEX_NONE;

	// 最近一次碰撞触发的所在帧，用于每帧最多触发一次。
	uint64 LastCollisionFrame = TNumericLimits<uint64>::Max();

	// 测试计数 seam：累计推送次数。
	int32 FloatPushCount = 0;
	int32 IntPushCount = 0;
	int32 TriggerPushCount = 0;

	// 是否已绑定有效的仿真组件。
	bool bObserving = false;

	// 告警一次标记。
	bool bWarnedSimulationReference = false;
	bool bWarnedAudioReference = false;
	bool bWarnedCollisionSource = false;

#pragma endregion

public:
#pragma region Constructors

	UCirrovaVehicleSoundComponent();

#pragma endregion

#pragma region ActorComponent Interface

	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual void TickComponent(
		float DeltaTime,
		ELevelTick TickType,
		FActorComponentTickFunction* ThisTickFunction
	) override;

#pragma endregion

#pragma region API

	/** 开始播放（幂等：播放中不重启；播放后重置参数缓存以强制重推）。 */
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具声音组件|API",
		meta = (DisplayName = "播放")
	)
	void Play();

	/** 停止播放（幂等）。 */
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具声音组件|API",
		meta = (DisplayName = "停止")
	)
	void Stop();

	/** 是否已绑定仿真组件并处于观察状态。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具声音组件|调试",
		meta = (DisplayName = "是否正在观察")
	)
	bool IsObserving() const { return bObserving; }

	/** 浮点参数累计推送次数。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具声音组件|调试",
		meta = (DisplayName = "浮点参数推送次数")
	)
	int32 GetFloatPushCount() const { return FloatPushCount; }

	/** 整数参数累计推送次数。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具声音组件|调试",
		meta = (DisplayName = "整数参数推送次数")
	)
	int32 GetIntPushCount() const { return IntPushCount; }

	/** 触发参数累计推送次数。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具声音组件|调试",
		meta = (DisplayName = "触发参数推送次数")
	)
	int32 GetTriggerCount() const { return TriggerPushCount; }

#pragma endregion

private:
#pragma region Callback

	/** 换挡事件响应：推送换挡触发参数。 */
	UFUNCTION()
	void HandleGearShifted(int32 OldGear, int32 NewGear);

	/** 车轮开始打滑响应：推送打滑开始触发参数。 */
	UFUNCTION()
	void HandleWheelSlipStarted(int32 WheelIndex);

	/** 车轮停止打滑响应：推送打滑停止触发参数。 */
	UFUNCTION()
	void HandleWheelSlipStopped(int32 WheelIndex);

	/** 悬挂触底响应：推送触底触发参数。 */
	UFUNCTION()
	void HandleSuspensionBottomedOut(int32 WheelIndex);

	/** 底盘碰撞响应：达到阈值时推送碰撞强度与碰撞触发参数。 */
	UFUNCTION()
	void HandleCollisionHit(
		UPrimitiveComponent* HitComponent,
		AActor* OtherActor,
		UPrimitiveComponent* OtherComp,
		FVector NormalImpulse,
		const FHitResult& Hit
	);

#pragma endregion

#pragma region Internal Function

	/** 解析仿真组件与音频组件引用；引用无效时告警一次并保持静默。 */
	void ResolveReferences();

	/** 绑定仿真组件的离散事件。 */
	void BindSimulationEvents(UCirrovaVehicleComponent* Simulation);

	/** 解绑仿真组件的离散事件。 */
	void UnbindSimulationEvents();

	/** 绑定底盘根组件的碰撞事件，并开启碰撞通知。 */
	void BindCollisionEvents();

	/** 解绑底盘根组件的碰撞事件。 */
	void UnbindCollisionEvents();

	/** 拉路线：读取遥测并按变更检测推送连续参数。 */
	void PushContinuousParameters();

	/** 推送一次性触发参数。 */
	void PushTrigger(FName TriggerName);

	/** 复位参数写入缓存以强制重推全部参数。 */
	void ResetPushCaches();

	/** 输出一次告警。 */
	void WarnOnce(bool& bWarned, const TCHAR* Message);

#pragma endregion
};
