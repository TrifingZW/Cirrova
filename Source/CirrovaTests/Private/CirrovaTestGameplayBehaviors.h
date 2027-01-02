#pragma once

#include "CoreMinimal.h"
#include "CirrovaGameplayBehavior.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaBuiltInModules.h"
#include "UObject/StrongObjectPtr.h"
#include "CirrovaVehicleInput.h"
#include "CirrovaTestGameplayBehaviors.generated.h"

/** 测试用观测提供者：只保存测试数值与查询计数，不引入内核热力学模型。 */
UCLASS()
class UTestObservationProvider : public UObject
{
	GENERATED_BODY()

public:
	float Signal = 1.0f;
	float TemperatureC = 80.0f;
	int32 QueryCount = 0;
};

/** 生命周期/订阅/计时器/资源/迁移计数行为。 */
UCLASS()
class UTestCounterBehavior : public UCirrovaGameplayBehavior
{
	GENERATED_BODY()

public:
	UPROPERTY() FName ObservationKey = FName(TEXT("T131.Signal"));
	UPROPERTY() float TimerDelay = 0.08f;
	UPROPERTY() bool bScheduleDuringResolve = false;
	UPROPERTY() bool bScheduleOnActivate = false;
	UPROPERTY() FName TimerTaskId = FName(TEXT("ActivateTimer"));
	UPROPERTY() FString ConfigTag = TEXT("v1");

	int32 ResolveCount = 0;
	int32 ActivateCount = 0;
	int32 DeactivateCount = 0;
	int32 ReleaseCount = 0;
	int32 EvaluateCount = 0;
	int32 TimerCount = 0;
	int32 ResolveTimerFailures = 0;
	int32 ValidReadCount = 0;
	int32 Migrated = 0;
	int32 RuntimeValue = 0;
	float LastValue = 0.0f;

	virtual FString GetConfigSignature_Implementation() const override
	{
		return FString::Printf(
			TEXT("%s|%s|%d|%d|%s"),
			*Super::GetConfigSignature_Implementation(),
			*ConfigTag,
			bScheduleDuringResolve ? 1 : 0,
			bScheduleOnActivate ? 1 : 0,
			*TimerTaskId.ToString()
		);
	}

	virtual void GetSubscriptions_Implementation(TArray<FCirrovaGameplaySubscription>& OutSubscriptions) const override
	{
		if (!ObservationKey.IsNone())
		{
			FCirrovaGameplaySubscription Subscription;
			Subscription.Kind = ECirrovaGameplaySubscriptionKind::Observation;
			Subscription.Key = ObservationKey;
			OutSubscriptions.Add(Subscription);
		}
	}

	virtual void OnResolve_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		++ResolveCount;
		if (bScheduleDuringResolve)
		{
			if (!Context.ScheduleTimer(FName(TEXT("ResolveTimer")), TimerDelay))
			{
				++ResolveTimerFailures;
			}
		}
	}

	virtual void OnActivate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		++ActivateCount;
		if (bScheduleOnActivate)
		{
			Context.ScheduleTimer(TimerTaskId, TimerDelay);
		}
	}

	virtual void OnEvaluate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		++EvaluateCount;
		FCirrovaObservationSample Sample;
		if (Context.TryReadObservation(ObservationKey, Sample) && Sample.bValid)
		{
			LastValue = Sample.Value;
			++ValidReadCount;
		}
	}

	virtual void OnTimer_Implementation(const FCirrovaGameplayBehaviorContext& Context, FName TaskId) override
	{
		(void)Context;
		(void)TaskId;
		++TimerCount;
	}

	virtual void OnDeactivate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		(void)Context;
		++DeactivateCount;
	}

	virtual void OnRelease_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		(void)Context;
		++ReleaseCount;
	}

	virtual void MigrateStateFrom_Implementation(UCirrovaGameplayBehavior* Previous) override
	{
		const UTestCounterBehavior* Prev = Cast<UTestCounterBehavior>(Previous);
		if (!Prev) { return; }
		Migrated = Prev->Migrated + 1;
		RuntimeValue = Prev->RuntimeValue;
	}
};

/** 同 ID 但类型替换的对照行为。 */
UCLASS()
class UTestReplacementBehavior : public UCirrovaGameplayBehavior
{
	GENERATED_BODY()

public:
	int32 ActivateCount = 0;
	int32 ReleaseCount = 0;
	int32 Migrated = 0;

	virtual void GetSubscriptions_Implementation(TArray<FCirrovaGameplaySubscription>& OutSubscriptions) const override
	{
		FCirrovaGameplaySubscription Subscription;
		Subscription.Kind = ECirrovaGameplaySubscriptionKind::Observation;
		Subscription.Key = FName(TEXT("T131.Signal"));
		OutSubscriptions.Add(Subscription);
	}

	virtual void OnActivate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		(void)Context;
		++ActivateCount;
	}

	virtual void OnRelease_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		(void)Context;
		++ReleaseCount;
	}

	virtual void MigrateStateFrom_Implementation(UCirrovaGameplayBehavior* Previous) override
	{
		(void)Previous;
		++Migrated;
	}
};

/** 四类动作原语与持续控制请求行为。 */
UCLASS()
class UTestActionBehavior : public UCirrovaGameplayBehavior
{
	GENERATED_BODY()

public:
	UPROPERTY() FName ObservationKey = FName(TEXT("Engine.Main.Shaft.Omega"));
	UPROPERTY() bool bRequestActions = true;
	UPROPERTY() bool bRequestControl = true;
	UPROPERTY() float ThrottleValue = 0.5f;

	int32 EvaluateCount = 0;
	int32 ValidObservationCount = 0;
	bool bActionsDone = false;
	bool bDiscreteFirst = false;
	bool bDiscreteDuplicate = false;
	bool bProjectFirst = false;
	bool bProjectDuplicate = false;
	bool bDamageFirst = false;
	bool bDamageDuplicate = false;
	bool bImpulseFirst = false;
	bool bImpulseDuplicate = false;

	virtual void GetSubscriptions_Implementation(TArray<FCirrovaGameplaySubscription>& OutSubscriptions) const override
	{
		FCirrovaGameplaySubscription Subscription;
		Subscription.Kind = ECirrovaGameplaySubscriptionKind::Observation;
		Subscription.Key = ObservationKey;
		OutSubscriptions.Add(Subscription);
	}

	virtual void OnActivate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		if (bRequestControl)
		{
			Context.RequestControl(CirrovaInput::Throttle(), ThrottleValue);
			Context.RequestControl(CirrovaInput::Gear(), 1.0f);
		}
	}

	virtual void OnEvaluate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		++EvaluateCount;
		FCirrovaObservationSample Sample;
		if (Context.TryReadObservation(ObservationKey, Sample) && Sample.bValid)
		{
			++ValidObservationCount;
		}
		if (!bRequestActions || bActionsDone) { return; }
		bActionsDone = true;
		bDiscreteFirst = Context.RequestDiscreteAction(FName(TEXT("T132.Click")), 21, 1.5f);
		bDiscreteDuplicate = Context.RequestDiscreteAction(FName(TEXT("T132.Click")), 21, 1.5f);
		bProjectFirst = Context.CallProject(FName(TEXT("T132.Project")), 22, TEXT("hello"));
		bProjectDuplicate = Context.CallProject(FName(TEXT("T132.Project")), 22, TEXT("hello"));
		bDamageFirst = Context.RequestRadialDamage(FVector(10.0f, 20.0f, 30.0f), 500.0f, 25.0f, 23);
		bDamageDuplicate = Context.RequestRadialDamage(FVector(10.0f, 20.0f, 30.0f), 500.0f, 25.0f, 23);
		bImpulseFirst = Context.RequestRadialImpulse(FVector(10.0f, 20.0f, 30.0f), 600.0f, 100.0f, 24);
		bImpulseDuplicate = Context.RequestRadialImpulse(FVector(10.0f, 20.0f, 30.0f), 600.0f, 100.0f, 24);
	}
};

/** 缺少项目接口能力时的显式拒绝行为。 */
UCLASS()
class UTestMissingProjectCallBehavior : public UCirrovaGameplayBehavior
{
	GENERATED_BODY()

public:
	UPROPERTY() FName ObservationKey = FName(TEXT("T132.Signal"));

	int32 EvaluateCount = 0;
	int32 Attempts = 0;
	int32 SuccessCount = 0;

	virtual void GetSubscriptions_Implementation(TArray<FCirrovaGameplaySubscription>& OutSubscriptions) const override
	{
		FCirrovaGameplaySubscription Subscription;
		Subscription.Kind = ECirrovaGameplaySubscriptionKind::Observation;
		Subscription.Key = ObservationKey;
		OutSubscriptions.Add(Subscription);
	}

	virtual void OnEvaluate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		++EvaluateCount;
		++Attempts;
		if (Context.CallProject(FName(TEXT("T132.Late")), 31, TEXT("late")))
		{
			++SuccessCount;
		}
	}
};

/** 过热保护行为：仅读取项目温度并提供可取消的保护标记。 */
UCLASS()
class UTestOverheatProtectionBehavior : public UCirrovaGameplayBehavior
{
	GENERATED_BODY()

public:
	UPROPERTY() float ThresholdC = 100.0f;
	UPROPERTY() bool bProtectionEnabled = true;

	int32 EvaluateCount = 0;
	int32 ConditionCount = 0;
	bool bWasHot = false;
	bool bLastHot = false;

	void SetProtectionEnabled(const bool bEnabled) { bProtectionEnabled = bEnabled; }

	virtual void GetSubscriptions_Implementation(TArray<FCirrovaGameplaySubscription>& OutSubscriptions) const override
	{
		FCirrovaGameplaySubscription Subscription;
		Subscription.Kind = ECirrovaGameplaySubscriptionKind::Observation;
		Subscription.Key = FName(TEXT("Engine.TemperatureC"));
		OutSubscriptions.Add(Subscription);
	}

	virtual void OnEvaluate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		++EvaluateCount;
		FCirrovaObservationSample Sample;
		const bool bValid = Context.TryReadObservation(FName(TEXT("Engine.TemperatureC")), Sample) && Sample.bValid;
		const bool bHot = bValid && Sample.Value >= ThresholdC;
		bLastHot = bHot;
		if (bHot && bProtectionEnabled)
		{
			Context.SetGameplayFlag(FName(TEXT("Engine.Protected")), true);
			if (!bWasHot)
			{
				++ConditionCount;
				Context.EmitEvent(FName(TEXT("Engine.OverheatCondition")), 0, Sample.Value);
			}
		}
		else
		{
			Context.SetGameplayFlag(FName(TEXT("Engine.Protected")), false);
		}
		bWasHot = bHot;
	}

	virtual void OnDeactivate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		Context.SetGameplayFlag(FName(TEXT("Engine.Protected")), false);
		bWasHot = false;
	}
};

/** 过热损坏行为：阈值只进入判定/引信，保护可取消，引爆只提交一次。 */
UCLASS()
class UTestOverheatDamageBehavior : public UCirrovaGameplayBehavior
{
	GENERATED_BODY()

public:
	UPROPERTY() float ThresholdC = 100.0f;
	UPROPERTY() float FuseSeconds = 0.2f;
	UPROPERTY() float RadiusCm = 500.0f;
	UPROPERTY() float BaseDamage = 25.0f;

	int32 EvaluateCount = 0;
	int32 FuseStartedCount = 0;
	int32 CancelCount = 0;
	int32 ExplodedCount = 0;
	bool bFuseScheduled = false;
	bool bExploded = false;

	static constexpr int64 ExplosionRequestId = 1331;

	virtual void GetSubscriptions_Implementation(TArray<FCirrovaGameplaySubscription>& OutSubscriptions) const override
	{
		FCirrovaGameplaySubscription Subscription;
		Subscription.Kind = ECirrovaGameplaySubscriptionKind::Observation;
		Subscription.Key = FName(TEXT("Engine.TemperatureC"));
		OutSubscriptions.Add(Subscription);
	}

	virtual void OnEvaluate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		++EvaluateCount;
		FCirrovaObservationSample Sample;
		const bool bValid = Context.TryReadObservation(FName(TEXT("Engine.TemperatureC")), Sample) && Sample.bValid;
		const bool bHot = bValid && Sample.Value >= ThresholdC;
		if (bHot)
		{
			if (!bExploded && !bFuseScheduled)
			{
				if (Context.ScheduleTimer(FName(TEXT("Fuse")), FuseSeconds))
				{
					bFuseScheduled = true;
					++FuseStartedCount;
				}
			}
		}
		else if (bFuseScheduled)
		{
			Context.CancelTimer(FName(TEXT("Fuse")));
			bFuseScheduled = false;
		}
	}

	virtual void OnTimer_Implementation(const FCirrovaGameplayBehaviorContext& Context, FName TaskId) override
	{
		if (TaskId != FName(TEXT("Fuse"))) { return; }
		bFuseScheduled = false;
		if (bExploded) { return; }
		bool bProtected = false;
		Context.TryGetGameplayFlag(FName(TEXT("Engine.Protected")), bProtected);
		if (bProtected)
		{
			++CancelCount;
			Context.EmitEvent(FName(TEXT("Engine.OverheatCancelled")), 0, 0.0f);
			return;
		}
		if (Context.RequestRadialDamage(FVector::ZeroVector, RadiusCm, BaseDamage, ExplosionRequestId))
		{
			bExploded = true;
			++ExplodedCount;
			Context.EmitEvent(FName(TEXT("Engine.Exploded")), 1332, 1.0f);
		}
	}

	virtual void OnDeactivate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		(void)Context;
		bFuseScheduled = false;
	}
};

/** 事件订阅观察行为：验证一次性事件消费次数。 */
UCLASS()
class UTestEventObserverBehavior : public UCirrovaGameplayBehavior
{
	GENERATED_BODY()

public:
	UPROPERTY() FName EventKey = FName(TEXT("Engine.Exploded"));

	int32 EvaluateCount = 0;
	int32 ReceivedCount = 0;
	int64 LastRequestId = 0;
	FName LastSourceBehaviorId;

	virtual void GetSubscriptions_Implementation(TArray<FCirrovaGameplaySubscription>& OutSubscriptions) const override
	{
		FCirrovaGameplaySubscription Subscription;
		Subscription.Kind = ECirrovaGameplaySubscriptionKind::Event;
		Subscription.Key = EventKey;
		OutSubscriptions.Add(Subscription);
	}

	virtual void OnEvaluate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		++EvaluateCount;
		FCirrovaGameplayEvent Event;
		if (Context.TryGetTriggeredEvent(EventKey, Event))
		{
			++ReceivedCount;
			LastRequestId = Event.RequestId;
			LastSourceBehaviorId = Event.SourceBehaviorId;
		}
	}
};

/** 回调内请求换图/销毁的非重入验证行为。 */
UCLASS()
class UTestReentrantBehavior : public UCirrovaGameplayBehavior
{
	GENERATED_BODY()

public:
	UPROPERTY() int32 Mode = 0;
	UPROPERTY() FString ConfigTag = TEXT("g0");
	UPROPERTY() FName ObservationKey = FName(TEXT("T134.Signal"));
	UPROPERTY() int64 GraphModuleStableId = 13420;

	int32 EvaluateCount = 0;
	int32 RequestCount = 0;
	int32 ReleaseCount = 0;
	bool bRequested = false;
	bool bRequestResult = false;
	bool bInEvaluate = false;
	bool bReentered = false;

	virtual FString GetConfigSignature_Implementation() const override
	{
		return FString::Printf(TEXT("%s|%d|%s|%s"), *Super::GetConfigSignature_Implementation(), Mode, *ConfigTag, *ObservationKey.ToString());
	}

	virtual void GetSubscriptions_Implementation(TArray<FCirrovaGameplaySubscription>& OutSubscriptions) const override
	{
		if (!ObservationKey.IsNone())
		{
			FCirrovaGameplaySubscription Subscription;
			Subscription.Kind = ECirrovaGameplaySubscriptionKind::Observation;
			Subscription.Key = ObservationKey;
			OutSubscriptions.Add(Subscription);
		}
	}

	virtual void OnEvaluate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		if (bInEvaluate)
		{
			bReentered = true;
			return;
		}
		bInEvaluate = true;
		++EvaluateCount;
		if (!bRequested)
		{
			bRequested = true;
			++RequestCount;
			if (Mode == 0)
			{
				UCirrovaModuleGraph* Graph = NewObject<UCirrovaModuleGraph>(GetTransientPackage());
				UCirrovaModule* Propeller = CreateModuleInstance(Graph, UPropellerModule::StaticClass());
				FCirrovaGraphModule& Module = Graph->Modules.AddDefaulted_GetRef();
				Module.StableId = GraphModuleStableId;
				Module.LocalTransform = FTransform::Identity;
				Module.Module = Propeller;
				FString Json;
				FString SerializeError;
				if (SerializeModuleGraphJson(*Graph, Json, SerializeError))
				{
					bRequestResult = Context.RequestModuleGraphChange(Json);
				}
				Graph->MarkAsGarbage();
			}
			else if (Mode == 1)
			{
				bRequestResult = Context.RequestDestroyActor();
			}
		}
		bInEvaluate = false;
	}

	virtual void OnRelease_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		(void)Context;
		++ReleaseCount;
	}
};

/** T149 模块输出订阅行为：订阅 (ModuleStableId, OutputKey)，验证整数键/订阅索引语义与事件/动作队列峰值。 */
UCLASS()
class UTestModuleOutputBehavior : public UCirrovaGameplayBehavior
{
	GENERATED_BODY()

public:
	UPROPERTY() int64 ModuleStableId = 0;
	UPROPERTY() FName OutputKey;
	UPROPERTY() bool bSubscribeTwice = false;
	UPROPERTY() bool bEmitEventOnce = false;
	UPROPERTY() FName EventKey = FName(TEXT("T149.Event"));
	UPROPERTY() bool bRequestActionsOnce = false;

	int32 ResolveCount = 0;
	int32 ActivateCount = 0;
	int32 EvaluateCount = 0;
	int32 ValidReadCount = 0;
	float LastValue = 0.0f;
	int32 EventEmitCount = 0;
	bool bEventEmitted = false;
	bool bActionsRequested = false;
	bool bDiscreteFirst = false;
	bool bDiscreteDuplicate = false;
	bool bProjectFirst = false;
	bool bProjectDuplicate = false;
	bool bDamageFirst = false;
	bool bDamageDuplicate = false;
	bool bImpulseFirst = false;
	bool bImpulseDuplicate = false;

	virtual FString GetConfigSignature_Implementation() const override
	{
		return FString::Printf(
			TEXT("%s|%lld|%s|%d|%d|%s|%d"),
			*Super::GetConfigSignature_Implementation(),
			ModuleStableId,
			*OutputKey.ToString(),
			bSubscribeTwice ? 1 : 0,
			bEmitEventOnce ? 1 : 0,
			*EventKey.ToString(),
			bRequestActionsOnce ? 1 : 0
		);
	}

	virtual void GetSubscriptions_Implementation(TArray<FCirrovaGameplaySubscription>& OutSubscriptions) const override
	{
		if (OutputKey.IsNone()) { return; }
		FCirrovaGameplaySubscription Subscription;
		Subscription.Kind = ECirrovaGameplaySubscriptionKind::ModuleOutput;
		Subscription.Key = OutputKey;
		Subscription.ModuleStableId = ModuleStableId;
		OutSubscriptions.Add(Subscription);
		if (bSubscribeTwice) { OutSubscriptions.Add(Subscription); }
	}

	virtual void OnResolve_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		(void)Context;
		++ResolveCount;
	}

	virtual void OnActivate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		(void)Context;
		++ActivateCount;
	}

	virtual void OnEvaluate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		++EvaluateCount;
		FCirrovaModuleOutputValue Value;
		if (Context.TryReadModuleOutput(ModuleStableId, OutputKey, Value)
			&& Value.bValid && FMath::IsFinite(Value.Value))
		{
			LastValue = Value.Value;
			++ValidReadCount;
		}
		if (bEmitEventOnce && !bEventEmitted)
		{
			bEventEmitted = true;
			if (Context.EmitEvent(EventKey, 0, 0.0f)) { ++EventEmitCount; }
		}
		if (bRequestActionsOnce && !bActionsRequested)
		{
			bActionsRequested = true;
			bDiscreteFirst = Context.RequestDiscreteAction(FName(TEXT("T149.Discrete")), 1491, 1.5f);
			bDiscreteDuplicate = Context.RequestDiscreteAction(FName(TEXT("T149.Discrete")), 1491, 1.5f);
			bProjectFirst = Context.CallProject(FName(TEXT("T149.Project")), 1492, TEXT("t149"));
			bProjectDuplicate = Context.CallProject(FName(TEXT("T149.Project")), 1492, TEXT("t149"));
			bDamageFirst = Context.RequestRadialDamage(FVector(10.0f, 20.0f, 30.0f), 500.0f, 25.0f, 1493);
			bDamageDuplicate = Context.RequestRadialDamage(FVector(10.0f, 20.0f, 30.0f), 500.0f, 25.0f, 1493);
			bImpulseFirst = Context.RequestRadialImpulse(FVector(10.0f, 20.0f, 30.0f), 600.0f, 100.0f, 1494);
			bImpulseDuplicate = Context.RequestRadialImpulse(FVector(10.0f, 20.0f, 30.0f), 600.0f, 100.0f, 1494);
		}
	}
};

/** T164 UHT 入口派发验证行为：覆盖全部 BlueprintNativeEvent 实现入口与请求入队路径。 */
UCLASS()
class UTestBlueprintDispatchBehavior : public UCirrovaGameplayBehavior
{
	GENERATED_BODY()

public:
	UPROPERTY() FName ObservationKey = FName(TEXT("T164.Signal"));
	UPROPERTY() FName TimerTaskId = FName(TEXT("T164.Timer"));
	UPROPERTY() float TimerDelay = 0.06f;
	UPROPERTY() FString ConfigTag = TEXT("v1");
	UPROPERTY() bool bRequestActions = true;

	int32 ResolveCount = 0;
	int32 ActivateCount = 0;
	int32 EvaluateCount = 0;
	int32 TimerCount = 0;
	int32 DeactivateCount = 0;
	int32 ReleaseCount = 0;
	int32 ValidReadCount = 0;
	int32 Migrated = 0;
	int32 RuntimeValue = 0;
	float LastValue = 0.0f;
	bool bActionsRequested = false;
	bool bControlResult = false;
	bool bEventResult = false;
	bool bDiscreteFirst = false;
	bool bDiscreteDuplicate = false;
	bool bImpulseFirst = false;
	bool bImpulseDuplicate = false;

	virtual FString GetConfigSignature_Implementation() const override
	{
		return FString::Printf(
			TEXT("%s|%s|%s|%d"),
			*Super::GetConfigSignature_Implementation(),
			*ConfigTag,
			*TimerTaskId.ToString(),
			bRequestActions ? 1 : 0
		);
	}

	virtual void GetSubscriptions_Implementation(TArray<FCirrovaGameplaySubscription>& OutSubscriptions) const override
	{
		if (!ObservationKey.IsNone())
		{
			FCirrovaGameplaySubscription Subscription;
			Subscription.Kind = ECirrovaGameplaySubscriptionKind::Observation;
			Subscription.Key = ObservationKey;
			OutSubscriptions.Add(Subscription);
		}
	}

	virtual void OnResolve_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		(void)Context;
		++ResolveCount;
	}

	virtual void OnActivate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		++ActivateCount;
		Context.ScheduleTimer(TimerTaskId, TimerDelay);
	}

	virtual void OnEvaluate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		++EvaluateCount;
		FCirrovaObservationSample Sample;
		if (Context.TryReadObservation(ObservationKey, Sample) && Sample.bValid)
		{
			LastValue = Sample.Value;
			++ValidReadCount;
		}
		if (!bRequestActions || bActionsRequested) { return; }
		bActionsRequested = true;
		bControlResult = Context.RequestControl(FName(TEXT("T164.Throttle")), 0.35f);
		bEventResult = Context.EmitEvent(FName(TEXT("T164.Event")), 1642, 1.0f);
		bDiscreteFirst = Context.RequestDiscreteAction(FName(TEXT("T164.Click")), 1641, 1.5f);
		bDiscreteDuplicate = Context.RequestDiscreteAction(FName(TEXT("T164.Click")), 1641, 1.5f);
		bImpulseFirst = Context.RequestRadialImpulse(FVector(10.0f, 20.0f, 30.0f), 600.0f, 100.0f, 1643);
		bImpulseDuplicate = Context.RequestRadialImpulse(FVector(10.0f, 20.0f, 30.0f), 600.0f, 100.0f, 1643);
	}

	virtual void OnTimer_Implementation(const FCirrovaGameplayBehaviorContext& Context, FName TaskId) override
	{
		(void)Context;
		if (TaskId == TimerTaskId) { ++TimerCount; }
	}

	virtual void OnDeactivate_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		(void)Context;
		++DeactivateCount;
	}

	virtual void OnRelease_Implementation(const FCirrovaGameplayBehaviorContext& Context) override
	{
		(void)Context;
		++ReleaseCount;
	}

	virtual void MigrateStateFrom_Implementation(UCirrovaGameplayBehavior* Previous) override
	{
		const UTestBlueprintDispatchBehavior* Prev = Cast<UTestBlueprintDispatchBehavior>(Previous);
		if (!Prev) { return; }
		Migrated = Prev->Migrated + 1;
		RuntimeValue = Prev->RuntimeValue;
	}
};
