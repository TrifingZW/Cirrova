#include "CirrovaGameplayBehavior.h"

#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleAssembly.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleInput.h"
#include "CirrovaVehicleRuntime.h"
#include "CirrovaVehicleTopology.h"
#include "Dom/JsonObject.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/PlatformTime.h"
#include "JsonObjectConverter.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "UObject/UObjectGlobals.h"

namespace
{
	struct FCirrovaGameplayTimerState
	{
		FName TaskId;
		float Remaining = 0.0f;
	};

	enum class ECirrovaPendingActionKind : uint8
	{
		DiscreteAction = 0,
		RadialDamage = 1,
		RadialImpulse = 2,
		ProjectCall = 3,
	};

	struct FCirrovaGameplayPendingAction
	{
		ECirrovaPendingActionKind Kind = ECirrovaPendingActionKind::DiscreteAction;
		FName Key;
		int64 RequestId = 0;
		FVector Origin = FVector::ZeroVector;
		float Radius = 0.0f;
		float Numeric = 0.0f;
		FString Payload;
	};

	struct FCirrovaGameplayRecord
	{
		int32 Slot = INDEX_NONE;
		FName BehaviorId;
		FName ModuleType;
		int64 ModuleStableId = 0;
		int32 Order = 0;
		FString ConfigSignature;
		ECirrovaBehaviorLifecycleState State = ECirrovaBehaviorLifecycleState::Declared;
		TArray<FName> ClaimedResources;
		TArray<FCirrovaGameplaySubscription> Subscriptions;
		TArray<FCirrovaGameplayTimerState> Timers;
		TMap<FName, float> ControlRequests;
		TArray<FCirrovaGameplayPendingAction> PendingActions;
		TSet<FString> ProcessedRequestKeys;
		int32 EvaluationCount = 0;
		bool bDirty = true;
	};

	FString MakeBehaviorKey(const FName ModuleType, const int64 StableId, const FName BehaviorId)
	{
		return FString::Printf(TEXT("%s|%lld|%s"), *ModuleType.ToString(), StableId, *BehaviorId.ToString());
	}

	FString MakeRequestKey(const TCHAR* Kind, const FName Key, const int64 RequestId)
	{
		return FString::Printf(TEXT("%s|%s|%lld"), Kind, *Key.ToString(), RequestId);
	}

	FString CapabilityListText(const uint32 Capabilities)
	{
		TArray<FString> Names;
		if ((Capabilities & CirrovaGameplayCapability::Observation) != 0) { Names.Add(TEXT("Observation")); }
		if ((Capabilities & CirrovaGameplayCapability::ContinuousControl) != 0) { Names.Add(TEXT("ContinuousControl")); }
		if ((Capabilities & CirrovaGameplayCapability::DiscreteAction) != 0) { Names.Add(TEXT("DiscreteAction")); }
		if ((Capabilities & CirrovaGameplayCapability::ProjectCall) != 0) { Names.Add(TEXT("ProjectCall")); }
		if ((Capabilities & CirrovaGameplayCapability::RadialDamage) != 0) { Names.Add(TEXT("RadialDamage")); }
		if ((Capabilities & CirrovaGameplayCapability::RadialImpulse) != 0) { Names.Add(TEXT("RadialImpulse")); }
		if ((Capabilities & CirrovaGameplayCapability::PredictionCompatible) != 0)
		{
			Names.Add(TEXT("PredictionCompatible"));
		}
		return Names.IsEmpty() ? FString(TEXT("None")) : FString::Join(Names, TEXT("|"));
	}


	FCirrovaGameplayBehaviorContext MakeBehaviorContext(
		UCirrovaVehicleComponent* Component,
		const FCirrovaGameplayRecord& Record,
		const float DeltaTime,
		const TArray<FCirrovaGameplayEvent>* TriggeredEvents = nullptr
	)
	{
		FCirrovaGameplayBehaviorContext Context;
		Context.Vehicle = Component;
		Context.InstanceSlot = Record.Slot;
		Context.ModuleType = Record.ModuleType;
		Context.ModuleStableId = Record.ModuleStableId;
		Context.BehaviorId = Record.BehaviorId;
		Context.DeltaTime = DeltaTime;
		if (TriggeredEvents) { Context.TriggeredEvents = *TriggeredEvents; }
		return Context;
	}

	bool SameSample(const FCirrovaObservationSample& A, const FCirrovaObservationSample& B)
	{
		if (A.bValid != B.bValid || A.Phase != B.Phase || A.Unit != B.Unit) { return false; }
		if (!A.bValid) { return true; }
		return FMath::IsNearlyEqual(A.Value, B.Value, 1.0e-6f);
	}

	bool SameModuleOutput(const FCirrovaModuleOutputValue& A, const FCirrovaModuleOutputValue& B)
	{
		if (A.bValid != B.bValid || A.Phase != B.Phase || A.Unit != B.Unit) { return false; }
		if (!A.bValid) { return true; }
		return FMath::IsNearlyEqual(A.Value, B.Value, 1.0e-6f);
	}

	bool IsFiniteVector(const FVector& Value)
	{
		return FMath::IsFinite(Value.X) && FMath::IsFinite(Value.Y) && FMath::IsFinite(Value.Z);
	}

	/** 模块输出订阅键：整数模块身份 + FName 精确匹配，无字符串拼接与解析。 */
	struct FModuleOutputSubscriptionKey
	{
		int64 ModuleStableId = 0;
		FName Key;

		bool operator==(const FModuleOutputSubscriptionKey& Other) const
		{
			return ModuleStableId == Other.ModuleStableId && Key == Other.Key;
		}

		friend uint32 GetTypeHash(const FModuleOutputSubscriptionKey& Key)
		{
			return HashCombine(GetTypeHash(static_cast<uint64>(Key.ModuleStableId)), GetTypeHash(Key.Key));
		}
	};
}

/** GT 玩法运行态（仅组件持有，所有访问发生在游戏线程）。 */
struct FCirrovaGameplayRuntime
{
	TArray<FCirrovaGameplayRecord> Records;
	TMap<FName, FCirrovaObservationSample> SubscribedObservationValues;
	TMap<FModuleOutputSubscriptionKey, FCirrovaModuleOutputValue> SubscribedModuleOutputValues;
	// 单步观测采样缓存：同一 GT 步内每个字段只查询一次，多订阅者共享结果。
	struct FStepObservationCacheEntry
	{
		FCirrovaObservationSample Sample;
		bool bResolved = false;
		uint64 Generation = 0;
	};
	TMap<FName, FStepObservationCacheEntry> StepObservationCache;
	uint64 StepObservationGeneration = 0;
	bool bStepObservationCacheActive = false;
	// 订阅键到激活行为记录下标的索引；仅在激活/迁移/解绑/重建时更新。
	TMap<FName, TArray<int32>> ObservationSubscribers;
	TMap<FModuleOutputSubscriptionKey, TArray<int32>> ModuleOutputSubscribers;
	TMap<FName, TArray<int32>> EventSubscribers;
	TArray<FName> CachedObservationKeys;
	TArray<FModuleOutputSubscriptionKey> CachedModuleOutputKeys;
	TArray<int32> CachedSortedActive;
	bool bSubscriptionIndexDirty = true;
	int32 CurrentPendingActions = 0;
	int32 PeakPendingActions = 0;
	int32 PeakPendingEvents = 0;
	int32 PeakPendingDeferredRequests = 0;
	TMap<FName, bool> Flags;
	TMap<FName, float> Values;
	TArray<FCirrovaGameplayEvent> PendingEvents;
	TArray<FCirrovaGameplayEvent> EventLog;
	TMap<FName, int32> EventCounts;
	TArray<FCirrovaGameplayDiagnostic> Diagnostics;
	TMap<FName, float> ControlRequests;
	TArray<FCirrovaModuleGraphDocument> PendingGraphChanges;
	bool bDestroyRequested = false;
	bool bDispatching = false;
	bool bReleasing = false;
	bool bPendingReleaseAll = false;
	bool bPendingReset = false;
	uint64 AppliedRevision = 0;
	bool bReconcilePending = true;
	int64 NextRequestId = 1;
	FCirrovaGameplayBehaviorTransition LastTransition;
};

namespace
{
	FCirrovaGameplayRecord* FindRecordBySlot(FCirrovaGameplayRuntime& Runtime, const int32 Slot)
	{
		for (FCirrovaGameplayRecord& Record : Runtime.Records)
		{
			if (Record.Slot == Slot) { return &Record; }
		}
		return nullptr;
	}

	const FCirrovaGameplayRecord* FindRecordBySlot(const FCirrovaGameplayRuntime& Runtime, const int32 Slot)
	{
		for (const FCirrovaGameplayRecord& Record : Runtime.Records)
		{
			if (Record.Slot == Slot) { return &Record; }
		}
		return nullptr;
	}

	int32 FindRecordIndexByKey(
		const FCirrovaGameplayRuntime& Runtime,
		const FName ModuleType,
		const int64 ModuleStableId,
		const FName BehaviorId
	)
	{
		for (int32 Index = 0; Index < Runtime.Records.Num(); ++Index)
		{
			const FCirrovaGameplayRecord& Record = Runtime.Records[Index];
			if (Record.BehaviorId == BehaviorId
				&& Record.ModuleType == ModuleType
				&& Record.ModuleStableId == ModuleStableId)
			{
				return Index;
			}
		}
		return INDEX_NONE;
	}

	void QueuePendingGameplayAction(
		FCirrovaGameplayRuntime& Runtime,
		FCirrovaGameplayRecord* Record,
		FCirrovaGameplayPendingAction&& Pending
	)
	{
		if (!Record) { return; }
		Record->PendingActions.Add(MoveTemp(Pending));
		++Runtime.CurrentPendingActions;
		Runtime.PeakPendingActions = FMath::Max(Runtime.PeakPendingActions, Runtime.CurrentPendingActions);
	}

	void UpdatePeakDeferredRequests(FCirrovaGameplayRuntime& Runtime)
	{
		const int32 Current = Runtime.PendingGraphChanges.Num() + (Runtime.bDestroyRequested ? 1 : 0);
		Runtime.PeakPendingDeferredRequests = FMath::Max(Runtime.PeakPendingDeferredRequests, Current);
	}
}

FString CirrovaGameplayCapability::DescribeCapabilities(const uint32 Capabilities)
{
	return CapabilityListText(Capabilities);
}

FString CirrovaGameplayCapability::DescribeMissingCapabilities(const uint32 Required, const uint32 Available)
{
	return CapabilityListText(Required & ~Available);
}

void UCirrovaGameplayBehavior::GetSubscriptions_Implementation(
	TArray<FCirrovaGameplaySubscription>& OutSubscriptions
) const
{
	(void)OutSubscriptions;
}

void UCirrovaGameplayBehavior::OnResolve_Implementation(const FCirrovaGameplayBehaviorContext& Context)
{
	(void)Context;
}

void UCirrovaGameplayBehavior::OnActivate_Implementation(const FCirrovaGameplayBehaviorContext& Context)
{
	(void)Context;
}

void UCirrovaGameplayBehavior::OnEvaluate_Implementation(const FCirrovaGameplayBehaviorContext& Context)
{
	(void)Context;
}

void UCirrovaGameplayBehavior::OnTimer_Implementation(
	const FCirrovaGameplayBehaviorContext& Context,
	FName TaskId
)
{
	(void)Context;
	(void)TaskId;
}

void UCirrovaGameplayBehavior::OnDeactivate_Implementation(const FCirrovaGameplayBehaviorContext& Context)
{
	(void)Context;
}

void UCirrovaGameplayBehavior::OnRelease_Implementation(const FCirrovaGameplayBehaviorContext& Context)
{
	(void)Context;
}

void UCirrovaGameplayBehavior::MigrateStateFrom_Implementation(UCirrovaGameplayBehavior* Previous)
{
	(void)Previous;
}

FString UCirrovaGameplayBehavior::GetConfigSignature_Implementation() const
{
	TArray<FString> Resources;
	Resources.Reserve(ClaimedResources.Num());
	for (const FName Resource : ClaimedResources)
	{
		if (!Resource.IsNone()) { Resources.Add(Resource.ToString()); }
	}
	Resources.Sort();
	return FString::Printf(
		TEXT("%s|%s|%s|%lld|%d|%d|%d|%s"),
		*GetClass()->GetName(),
		*BehaviorId.ToString(),
		*TargetModuleType.ToString(),
		TargetModuleStableId,
		Order,
		bRequiresPhysicsModule ? 1 : 0,
		RequiredCapabilities,
		*FString::Join(Resources, TEXT(","))
	);
}

bool FCirrovaGameplayBehaviorContext::TryReadObservation(
	const FName Key,
	FCirrovaObservationSample& OutSample
) const
{
	OutSample = FCirrovaObservationSample();
	OutSample.StableKey = Key;
	if (!Vehicle || Key.IsNone()) { return false; }
	auto CacheInStep = [this, Key](const FCirrovaObservationSample& Sample, const bool bResolved)
	{
		if (!Vehicle->GameplayRuntime.IsValid() || !Vehicle->GameplayRuntime->bStepObservationCacheActive) { return; }
		FCirrovaGameplayRuntime& Runtime = *Vehicle->GameplayRuntime;
		FCirrovaGameplayRuntime::FStepObservationCacheEntry& Entry = Runtime.StepObservationCache.FindOrAdd(Key);
		Entry.Sample = Sample;
		Entry.bResolved = bResolved;
		Entry.Generation = Runtime.StepObservationGeneration;
	};
	if (Vehicle->GameplayRuntime.IsValid() && Vehicle->GameplayRuntime->bStepObservationCacheActive)
	{
		if (const FCirrovaGameplayRuntime::FStepObservationCacheEntry* Cached =
			Vehicle->GameplayRuntime->StepObservationCache.Find(Key))
		{
			if (Cached->Generation == Vehicle->GameplayRuntime->StepObservationGeneration)
			{
				OutSample = Cached->Sample;
				return Cached->bResolved;
			}
		}
	}
	for (const FCirrovaObservationSample& Sample : Vehicle->ObservationCache)
	{
		if (Sample.StableKey == Key)
		{
			OutSample = Sample;
			CacheInStep(OutSample, true);
			return true;
		}
	}
	for (const FCirrovaGameplayObservationProviderBinding& Provider : Vehicle->GameplayObservationProviders)
	{
		if (!Provider.Owner.IsValid() || !Provider.Query) { continue; }
		float Value = 0.0f;
		if (!Provider.Query(Key, Value)) { continue; }
		const bool bFinite = FMath::IsFinite(Value);
		OutSample.Value = bFinite ? Value : 0.0f;
		OutSample.bValid = bFinite;
		OutSample.Phase = ECirrovaSamplePhase::PostSolveResult;
		OutSample.Unit = ECirrovaOutputUnit::None;
		CacheInStep(OutSample, true);
		return true;
	}
	CacheInStep(OutSample, false);
	return false;
}

bool FCirrovaGameplayBehaviorContext::TryReadModuleOutput(
	const int64 InModuleStableId,
	const FName Key,
	FCirrovaModuleOutputValue& OutValue
) const
{
	OutValue = FCirrovaModuleOutputValue();
	OutValue.Key = Key;
	if (!Vehicle || Key.IsNone()) { return false; }
	const TArray<FCirrovaModuleOutputValue>* Values = Vehicle->ModuleOutputValueCache.Find(InModuleStableId);
	if (!Values) { return false; }
	for (const FCirrovaModuleOutputValue& Value : *Values)
	{
		if (Value.Key == Key)
		{
			OutValue = Value;
			return true;
		}
	}
	return false;
}

bool FCirrovaGameplayBehaviorContext::TryGetGameplayFlag(const FName Key, bool& bOutValue) const
{
	if (!Vehicle || !Vehicle->GameplayRuntime.IsValid() || Key.IsNone()) { return false; }
	const bool* Found = Vehicle->GameplayRuntime->Flags.Find(Key);
	if (!Found) { return false; }
	bOutValue = *Found;
	return true;
}

void FCirrovaGameplayBehaviorContext::SetGameplayFlag(const FName Key, const bool bValue) const
{
	if (!Vehicle || Key.IsNone()) { return; }
	if (!Vehicle->GameplayRuntime.IsValid())
	{
		Vehicle->GameplayRuntime = MakeShared<FCirrovaGameplayRuntime>();
	}
	Vehicle->GameplayRuntime->Flags.Add(Key, bValue);
}

bool FCirrovaGameplayBehaviorContext::RequestControl(const FName Channel, const float Value) const
{
	if (!Vehicle || !Vehicle->GameplayRuntime.IsValid() || Channel.IsNone()) { return false; }
	if (!FMath::IsFinite(Value)) { return false; }
	FCirrovaGameplayRecord* Record = FindRecordBySlot(*Vehicle->GameplayRuntime, InstanceSlot);
	if (!Record || Record->State != ECirrovaBehaviorLifecycleState::Active) { return false; }
	Record->ControlRequests.Add(Channel, Value);
	return true;
}

bool FCirrovaGameplayBehaviorContext::ClearControl(const FName Channel) const
{
	if (!Vehicle || !Vehicle->GameplayRuntime.IsValid() || Channel.IsNone()) { return false; }
	FCirrovaGameplayRecord* Record = FindRecordBySlot(*Vehicle->GameplayRuntime, InstanceSlot);
	if (!Record || Record->State != ECirrovaBehaviorLifecycleState::Active) { return false; }
	return Record->ControlRequests.Remove(Channel) > 0;
}

namespace
{
	enum class EGameplayQueueResult : uint8
	{
		Queued,
		Duplicate,
		Invalid,
	};

	EGameplayQueueResult QueueGameplayActionKey(
		FCirrovaGameplayRuntime& Runtime,
		FCirrovaGameplayRecord* Record,
		const TCHAR* Kind,
		const FName Key,
		int64& InOutRequestId
	)
	{
		if (!Record || Record->State != ECirrovaBehaviorLifecycleState::Active || Key.IsNone())
		{
			return EGameplayQueueResult::Invalid;
		}
		if (InOutRequestId == 0) { InOutRequestId = Runtime.NextRequestId++; }
		const FString RequestKey = MakeRequestKey(Kind, Key, InOutRequestId);
		if (Record->ProcessedRequestKeys.Contains(RequestKey)) { return EGameplayQueueResult::Duplicate; }
		Record->ProcessedRequestKeys.Add(RequestKey);
		return EGameplayQueueResult::Queued;
	}

	FCirrovaGameplayDiagnostic MakeDuplicateGameplayRequestDiagnostic(const FCirrovaGameplayRecord& Record, const FName Key, const int64 RequestId)
	{
		FCirrovaGameplayDiagnostic Diagnostic;
		Diagnostic.bError = false;
		Diagnostic.Code = FName(TEXT("Behavior.DuplicateRequest"));
		Diagnostic.BehaviorId = Record.BehaviorId;
		Diagnostic.ModuleType = Record.ModuleType;
		Diagnostic.ModuleStableId = Record.ModuleStableId;
		Diagnostic.Key = Key;
		Diagnostic.Expected = TEXT("unique RequestId");
		Diagnostic.Actual = FString::Printf(TEXT("%lld"), RequestId);
		Diagnostic.Message = TEXT("重复的离散动作请求已忽略。");
		Diagnostic.SuggestedAction = TEXT("为每次新的离散请求分配新的 RequestId。");
		return Diagnostic;
	}
}

bool FCirrovaGameplayBehaviorContext::RequestDiscreteAction(
	const FName ActionKey,
	const int64 RequestId,
	const float Value
) const
{
	if (!Vehicle || !Vehicle->GameplayRuntime.IsValid() || !Vehicle->GameplayDiscreteActionHandler)
	{
		FCirrovaGameplayDiagnostic Diagnostic;
		Diagnostic.Code = FName(TEXT("Behavior.UnsupportedCapability"));
		Diagnostic.BehaviorId = BehaviorId;
		Diagnostic.ModuleType = ModuleType;
		Diagnostic.ModuleStableId = ModuleStableId;
		Diagnostic.Key = ActionKey;
		Diagnostic.Expected = TEXT("DiscreteAction");
		Diagnostic.Actual = TEXT("None");
		Diagnostic.Message = TEXT("宿主未提供离散动作能力，请求被拒绝。");
		Diagnostic.SuggestedAction = TEXT("通过 SetGameplayDiscreteActionHandler 提供项目离散动作能力。");
		if (Vehicle) { Vehicle->AddGameplayDiagnostic(Diagnostic); }
		return false;
	}
	if (!FMath::IsFinite(Value)) { return false; }
	FCirrovaGameplayRuntime& Runtime = *Vehicle->GameplayRuntime;
	FCirrovaGameplayRecord* Record = FindRecordBySlot(Runtime, InstanceSlot);
	int64 ResolvedId = RequestId;
	const EGameplayQueueResult Result = QueueGameplayActionKey(Runtime, Record, TEXT("Discrete"), ActionKey, ResolvedId);
	if (Result == EGameplayQueueResult::Duplicate)
	{
		Vehicle->AddGameplayDiagnostic(MakeDuplicateGameplayRequestDiagnostic(*Record, ActionKey, ResolvedId));
		return false;
	}
	if (Result != EGameplayQueueResult::Queued) { return false; }
	FCirrovaGameplayPendingAction Pending;
	Pending.Kind = ECirrovaPendingActionKind::DiscreteAction;
	Pending.Key = ActionKey;
	Pending.RequestId = ResolvedId;
	Pending.Numeric = Value;
	QueuePendingGameplayAction(Runtime, Record, MoveTemp(Pending));
	return true;
}

bool FCirrovaGameplayBehaviorContext::RequestRadialDamage(
	const FVector& Origin,
	const float RadiusCm,
	const float BaseDamage,
	const int64 RequestId
) const
{
	if (!Vehicle || !Vehicle->GameplayDamageHandler)
	{
		FCirrovaGameplayDiagnostic Diagnostic;
		Diagnostic.Code = FName(TEXT("Behavior.UnsupportedCapability"));
		Diagnostic.BehaviorId = BehaviorId;
		Diagnostic.ModuleType = ModuleType;
		Diagnostic.ModuleStableId = ModuleStableId;
		Diagnostic.Key = FName(TEXT("RadialDamage"));
		Diagnostic.Expected = TEXT("RadialDamage");
		Diagnostic.Actual = TEXT("None");
		Diagnostic.Message = TEXT("宿主未提供径向伤害能力，请求被拒绝。");
		Diagnostic.SuggestedAction = TEXT("通过 SetGameplayDamageHandler 提供项目伤害能力。");
		if (Vehicle) { Vehicle->AddGameplayDiagnostic(Diagnostic); }
		return false;
	}
	if (!Vehicle->GameplayRuntime.IsValid()
		|| !IsFiniteVector(Origin) || !FMath::IsFinite(RadiusCm) || !FMath::IsFinite(BaseDamage)
		|| RadiusCm < 0.0f || BaseDamage < 0.0f)
	{
		return false;
	}
	FCirrovaGameplayRuntime& Runtime = *Vehicle->GameplayRuntime;
	FCirrovaGameplayRecord* Record = FindRecordBySlot(Runtime, InstanceSlot);
	int64 ResolvedId = RequestId;
	const EGameplayQueueResult Result = QueueGameplayActionKey(Runtime, Record, TEXT("RadialDamage"), FName(TEXT("RadialDamage")), ResolvedId);
	if (Result == EGameplayQueueResult::Duplicate)
	{
		Vehicle->AddGameplayDiagnostic(MakeDuplicateGameplayRequestDiagnostic(*Record, FName(TEXT("RadialDamage")), ResolvedId));
		return false;
	}
	if (Result != EGameplayQueueResult::Queued) { return false; }
	FCirrovaGameplayPendingAction Pending;
	Pending.Kind = ECirrovaPendingActionKind::RadialDamage;
	Pending.Key = FName(TEXT("RadialDamage"));
	Pending.RequestId = ResolvedId;
	Pending.Origin = Origin;
	Pending.Radius = RadiusCm;
	Pending.Numeric = BaseDamage;
	QueuePendingGameplayAction(Runtime, Record, MoveTemp(Pending));
	return true;
}

bool FCirrovaGameplayBehaviorContext::RequestRadialImpulse(
	const FVector& Origin,
	const float RadiusCm,
	const float Strength,
	const int64 RequestId
) const
{
	if (!Vehicle || !Vehicle->GameplayImpulseHandler)
	{
		FCirrovaGameplayDiagnostic Diagnostic;
		Diagnostic.Code = FName(TEXT("Behavior.UnsupportedCapability"));
		Diagnostic.BehaviorId = BehaviorId;
		Diagnostic.ModuleType = ModuleType;
		Diagnostic.ModuleStableId = ModuleStableId;
		Diagnostic.Key = FName(TEXT("RadialImpulse"));
		Diagnostic.Expected = TEXT("RadialImpulse");
		Diagnostic.Actual = TEXT("None");
		Diagnostic.Message = TEXT("宿主未提供径向冲量能力，请求被拒绝。");
		Diagnostic.SuggestedAction = TEXT("通过 SetGameplayImpulseHandler 提供项目冲量/爆炸能力。");
		if (Vehicle) { Vehicle->AddGameplayDiagnostic(Diagnostic); }
		return false;
	}
	if (!Vehicle->GameplayRuntime.IsValid()
		|| !IsFiniteVector(Origin) || !FMath::IsFinite(RadiusCm) || !FMath::IsFinite(Strength)
		|| RadiusCm < 0.0f)
	{
		return false;
	}
	FCirrovaGameplayRuntime& Runtime = *Vehicle->GameplayRuntime;
	FCirrovaGameplayRecord* Record = FindRecordBySlot(Runtime, InstanceSlot);
	int64 ResolvedId = RequestId;
	const EGameplayQueueResult Result = QueueGameplayActionKey(Runtime, Record, TEXT("RadialImpulse"), FName(TEXT("RadialImpulse")), ResolvedId);
	if (Result == EGameplayQueueResult::Duplicate)
	{
		Vehicle->AddGameplayDiagnostic(MakeDuplicateGameplayRequestDiagnostic(*Record, FName(TEXT("RadialImpulse")), ResolvedId));
		return false;
	}
	if (Result != EGameplayQueueResult::Queued) { return false; }
	FCirrovaGameplayPendingAction Pending;
	Pending.Kind = ECirrovaPendingActionKind::RadialImpulse;
	Pending.Key = FName(TEXT("RadialImpulse"));
	Pending.RequestId = ResolvedId;
	Pending.Origin = Origin;
	Pending.Radius = RadiusCm;
	Pending.Numeric = Strength;
	QueuePendingGameplayAction(Runtime, Record, MoveTemp(Pending));
	return true;
}

bool FCirrovaGameplayBehaviorContext::CallProject(
	const FName FunctionKey,
	const int64 RequestId,
	const FString& Payload
) const
{
	if (!Vehicle || !Vehicle->GameplayProjectCallHandler)
	{
		FCirrovaGameplayDiagnostic Diagnostic;
		Diagnostic.Code = FName(TEXT("Behavior.UnsupportedCapability"));
		Diagnostic.BehaviorId = BehaviorId;
		Diagnostic.ModuleType = ModuleType;
		Diagnostic.ModuleStableId = ModuleStableId;
		Diagnostic.Key = FunctionKey;
		Diagnostic.Expected = TEXT("ProjectCall");
		Diagnostic.Actual = TEXT("None");
		Diagnostic.Message = TEXT("宿主未提供项目接口调用能力，请求被拒绝。");
		Diagnostic.SuggestedAction = TEXT("通过 SetGameplayProjectCallHandler 提供项目接口。");
		if (Vehicle) { Vehicle->AddGameplayDiagnostic(Diagnostic); }
		return false;
	}
	if (!Vehicle->GameplayRuntime.IsValid()) { return false; }
	FCirrovaGameplayRuntime& Runtime = *Vehicle->GameplayRuntime;
	FCirrovaGameplayRecord* Record = FindRecordBySlot(Runtime, InstanceSlot);
	int64 ResolvedId = RequestId;
	const EGameplayQueueResult Result = QueueGameplayActionKey(Runtime, Record, TEXT("ProjectCall"), FunctionKey, ResolvedId);
	if (Result == EGameplayQueueResult::Duplicate)
	{
		Vehicle->AddGameplayDiagnostic(MakeDuplicateGameplayRequestDiagnostic(*Record, FunctionKey, ResolvedId));
		return false;
	}
	if (Result != EGameplayQueueResult::Queued) { return false; }
	FCirrovaGameplayPendingAction Pending;
	Pending.Kind = ECirrovaPendingActionKind::ProjectCall;
	Pending.Key = FunctionKey;
	Pending.RequestId = ResolvedId;
	Pending.Payload = Payload;
	QueuePendingGameplayAction(Runtime, Record, MoveTemp(Pending));
	return true;
}

bool FCirrovaGameplayBehaviorContext::EmitEvent(
	const FName EventKey,
	const int64 RequestId,
	const float Value
) const
{
	if (!Vehicle || !Vehicle->GameplayRuntime.IsValid() || EventKey.IsNone()) { return false; }
	FCirrovaGameplayRuntime& Runtime = *Vehicle->GameplayRuntime;
	const FCirrovaGameplayRecord* Record = FindRecordBySlot(Runtime, InstanceSlot);
	if (!Record || Record->State != ECirrovaBehaviorLifecycleState::Active) { return false; }
	FCirrovaGameplayEvent Event;
	Event.Key = EventKey;
	Event.SourceBehaviorId = Record->BehaviorId;
	Event.ModuleType = Record->ModuleType;
	Event.ModuleStableId = Record->ModuleStableId;
	Event.RequestId = RequestId == 0 ? Runtime.NextRequestId++ : RequestId;
	Event.Value = FMath::IsFinite(Value) ? Value : 0.0f;
	Event.bValid = FMath::IsFinite(Value);
	Runtime.PendingEvents.Add(Event);
	Runtime.PeakPendingEvents = FMath::Max(Runtime.PeakPendingEvents, Runtime.PendingEvents.Num());
	Runtime.EventCounts.FindOrAdd(EventKey) += 1;
	if (Runtime.EventLog.Num() < 256) { Runtime.EventLog.Add(Event); }
	return true;
}

bool FCirrovaGameplayBehaviorContext::ScheduleTimer(const FName TaskId, const float DelaySeconds) const
{
	if (!Vehicle || !Vehicle->GameplayRuntime.IsValid() || TaskId.IsNone()) { return false; }
	FCirrovaGameplayRuntime& Runtime = *Vehicle->GameplayRuntime;
	FCirrovaGameplayRecord* Record = FindRecordBySlot(Runtime, InstanceSlot);
	if (!Record) { return false; }
	if (Record->State != ECirrovaBehaviorLifecycleState::Active)
	{
		FCirrovaGameplayDiagnostic Diagnostic;
		Diagnostic.Code = FName(TEXT("Behavior.TimerNotActive"));
		Diagnostic.BehaviorId = Record->BehaviorId;
		Diagnostic.ModuleType = Record->ModuleType;
		Diagnostic.ModuleStableId = Record->ModuleStableId;
		Diagnostic.Key = TaskId;
		Diagnostic.Expected = TEXT("Active behavior instance");
		Diagnostic.Actual = TEXT("Resolved/Deactivated");
		Diagnostic.Message = TEXT("非激活状态不允许启动计时器。");
		Diagnostic.SuggestedAction = TEXT("在 OnActivate 或后续事件回调中安排计时器。");
		Vehicle->AddGameplayDiagnostic(Diagnostic);
		return false;
	}
	if (!FMath::IsFinite(DelaySeconds) || DelaySeconds < 0.0f) { return false; }
	for (FCirrovaGameplayTimerState& Timer : Record->Timers)
	{
		if (Timer.TaskId == TaskId)
		{
			Timer.Remaining = FMath::Min(DelaySeconds, 3600.0f);
			return true;
		}
	}
	if (Record->Timers.Num() >= 32)
	{
		FCirrovaGameplayDiagnostic Diagnostic;
		Diagnostic.Code = FName(TEXT("Behavior.TimerCapacity"));
		Diagnostic.BehaviorId = Record->BehaviorId;
		Diagnostic.ModuleType = Record->ModuleType;
		Diagnostic.ModuleStableId = Record->ModuleStableId;
		Diagnostic.Key = TaskId;
		Diagnostic.Expected = TEXT("<= 32 timers per behavior");
		Diagnostic.Actual = TEXT("32");
		Diagnostic.Message = TEXT("行为计时器数量超限。");
		Vehicle->AddGameplayDiagnostic(Diagnostic);
		return false;
	}
	FCirrovaGameplayTimerState Timer;
	Timer.TaskId = TaskId;
	Timer.Remaining = FMath::Min(DelaySeconds, 3600.0f);
	Record->Timers.Add(Timer);
	return true;
}

bool FCirrovaGameplayBehaviorContext::CancelTimer(const FName TaskId) const
{
	if (!Vehicle || !Vehicle->GameplayRuntime.IsValid() || TaskId.IsNone()) { return false; }
	FCirrovaGameplayRecord* Record = FindRecordBySlot(*Vehicle->GameplayRuntime, InstanceSlot);
	if (!Record) { return false; }
	for (int32 Index = Record->Timers.Num() - 1; Index >= 0; --Index)
	{
		if (Record->Timers[Index].TaskId == TaskId)
		{
			Record->Timers.RemoveAt(Index);
			return true;
		}
	}
	return false;
}

bool FCirrovaGameplayBehaviorContext::RequestModuleGraphChange(const FCirrovaModuleGraphDocument& Document) const
{
	if (!Vehicle || !Vehicle->GameplayRuntime.IsValid()) { return false; }
	FCirrovaGameplayRuntime& Runtime = *Vehicle->GameplayRuntime;
	Runtime.PendingGraphChanges.Add(Document);
	UpdatePeakDeferredRequests(Runtime);
	return true;
}

bool FCirrovaGameplayBehaviorContext::RequestDestroyActor() const
{
	if (!Vehicle || !Vehicle->GameplayRuntime.IsValid()) { return false; }
	FCirrovaGameplayRuntime& Runtime = *Vehicle->GameplayRuntime;
	Runtime.bDestroyRequested = true;
	UpdatePeakDeferredRequests(Runtime);
	return true;
}

TArray<FCirrovaGameplayEvent> FCirrovaGameplayBehaviorContext::GetTriggeredEvents() const
{
	return TriggeredEvents;
}

bool FCirrovaGameplayBehaviorContext::TryGetTriggeredEvent(
	const FName EventKey,
	FCirrovaGameplayEvent& OutEvent
) const
{
	for (const FCirrovaGameplayEvent& Event : TriggeredEvents)
	{
		if (Event.Key == EventKey)
		{
			OutEvent = Event;
			return true;
		}
	}
	return false;
}

namespace
{
	void ApplyChannelToFrame(FCirrovaControlFrame& Frame, const FName Channel, const float RawValue, const int32 ResolvedGear)
	{
		const float Value = FMath::IsFinite(RawValue) ? RawValue : 0.0f;
		const float Level = FMath::Clamp(Value, 0.0f, 1.0f);
		if (Channel == CirrovaInput::Throttle()) { Frame.Throttle = Level; }
		else if (Channel == CirrovaInput::Steering()) { Frame.Steering = FMath::Clamp(Value, -1.0f, 1.0f); }
		else if (Channel == CirrovaInput::Brake()) { Frame.Brake = Level; }
		else if (Channel == CirrovaInput::Handbrake()) { Frame.Handbrake = Level; }
		else if (Channel == CirrovaInput::Clutch()) { Frame.Clutch = Level; }
		else if (Channel == CirrovaInput::Boost()) { Frame.Boost = Level; }
		else if (Channel == CirrovaInput::Pitch()) { Frame.Pitch = FMath::Clamp(Value, -1.0f, 1.0f); }
		else if (Channel == CirrovaInput::Roll()) { Frame.Roll = FMath::Clamp(Value, -1.0f, 1.0f); }
		else if (Channel == CirrovaInput::Yaw()) { Frame.Yaw = FMath::Clamp(Value, -1.0f, 1.0f); }
		else if (Channel == CirrovaInput::Gear())
		{
			Frame.Gear = ResolvedGear;
		}
		else if (Channel == CirrovaInput::Reverse()) { Frame.bReverseRequest = Level > 0.5f; }
		else if (Channel == CirrovaInput::ChangeUp()) { Frame.bChangeUpPressed = Level > 0.5f; }
		else if (Channel == CirrovaInput::ChangeDown()) { Frame.bChangeDownPressed = Level > 0.5f; }
		else if (Channel == CirrovaInput::TransmissionNeutral()) { Frame.bNeutralReset = Level > 0.5f; }
		else if (Channel == CirrovaInput::EngineEnabled()) { Frame.bEngineEnabled = Level > 0.5f; }
		else if (Channel == CirrovaInput::LeftTrackRatio())
		{
			Frame.LeftTrackRatio = FMath::Clamp(Value, -1.0f, 1.0f);
			Frame.bHasTrackRatios = true;
		}
		else if (Channel == CirrovaInput::RightTrackRatio())
		{
			Frame.RightTrackRatio = FMath::Clamp(Value, -1.0f, 1.0f);
			Frame.bHasTrackRatios = true;
		}
		Frame.Channels.Add(Channel, FCirrovaChannelValue::MakeFloat(Value));
	}

	/**
	 * 重建激活记录排序与订阅索引。
	 * 排序键与旧 SortedActiveRecordIndices 完全一致；只在激活/迁移/解绑/重建后调用一次，
	 * 稳定步直接复用 CachedSortedActive 与键索引，不再按订阅者扫描全表。
	 */
	void RebuildGameplaySubscriptionIndex(FCirrovaGameplayRuntime& Runtime)
	{
		Runtime.CachedSortedActive.Reset();
		Runtime.CachedSortedActive.Reserve(Runtime.Records.Num());
		for (int32 Index = 0; Index < Runtime.Records.Num(); ++Index)
		{
			if (Runtime.Records[Index].State == ECirrovaBehaviorLifecycleState::Active)
			{
				Runtime.CachedSortedActive.Add(Index);
			}
		}
		Runtime.CachedSortedActive.Sort([&Runtime](const int32 Left, const int32 Right)
		{
			const FCirrovaGameplayRecord& A = Runtime.Records[Left];
			const FCirrovaGameplayRecord& B = Runtime.Records[Right];
			if (A.Order != B.Order) { return A.Order < B.Order; }
			const int32 ModuleCompare = A.ModuleType.ToString().Compare(B.ModuleType.ToString());
			if (ModuleCompare != 0) { return ModuleCompare < 0; }
			if (A.ModuleStableId != B.ModuleStableId) { return A.ModuleStableId < B.ModuleStableId; }
			return A.BehaviorId.ToString() < B.BehaviorId.ToString();
		});

		Runtime.CachedObservationKeys.Reset();
		Runtime.CachedModuleOutputKeys.Reset();
		Runtime.ObservationSubscribers.Reset();
		Runtime.ModuleOutputSubscribers.Reset();
		Runtime.EventSubscribers.Reset();
		auto AddSubscriberIndex = [](TArray<int32>& Subscribers, const int32 Index)
		{
			if (Subscribers.IsEmpty() || Subscribers.Last() != Index) { Subscribers.Add(Index); }
		};

		for (const int32 Index : Runtime.CachedSortedActive)
		{
			const FCirrovaGameplayRecord& Record = Runtime.Records[Index];
			for (const FCirrovaGameplaySubscription& Subscription : Record.Subscriptions)
			{
				if (Subscription.Kind == ECirrovaGameplaySubscriptionKind::Observation)
				{
					if (!Runtime.ObservationSubscribers.Contains(Subscription.Key))
					{
						Runtime.CachedObservationKeys.Add(Subscription.Key);
					}
					AddSubscriberIndex(Runtime.ObservationSubscribers.FindOrAdd(Subscription.Key), Index);
				}
				else if (Subscription.Kind == ECirrovaGameplaySubscriptionKind::ModuleOutput)
				{
					FModuleOutputSubscriptionKey Key;
					Key.ModuleStableId = Subscription.ModuleStableId;
					Key.Key = Subscription.Key;
					if (!Runtime.ModuleOutputSubscribers.Contains(Key))
					{
						Runtime.CachedModuleOutputKeys.Add(Key);
					}
					AddSubscriberIndex(Runtime.ModuleOutputSubscribers.FindOrAdd(Key), Index);
				}
				else if (Subscription.Kind == ECirrovaGameplaySubscriptionKind::Event)
				{
					AddSubscriberIndex(Runtime.EventSubscribers.FindOrAdd(Subscription.Key), Index);
				}
			}
		}
		Runtime.bSubscriptionIndexDirty = false;
	}

	/** GT 热点复用容器的容量快照：用于统计每步发生重分配的容器个数。 */
	struct FGtScratchCapacitySnapshot
	{
		SIZE_T CachedSortedActive = 0;
		SIZE_T CachedObservationKeys = 0;
		SIZE_T CachedModuleOutputKeys = 0;
		SIZE_T ObservationSubscribers = 0;
		SIZE_T ModuleOutputSubscribers = 0;
		SIZE_T EventSubscribers = 0;
		SIZE_T SubscribedObservationValues = 0;
		SIZE_T SubscribedModuleOutputValues = 0;
		SIZE_T StepObservationCache = 0;

		int32 CountChangedContainers(const FGtScratchCapacitySnapshot& Other) const
		{
			int32 Count = 0;
			Count += CachedSortedActive != Other.CachedSortedActive ? 1 : 0;
			Count += CachedObservationKeys != Other.CachedObservationKeys ? 1 : 0;
			Count += CachedModuleOutputKeys != Other.CachedModuleOutputKeys ? 1 : 0;
			Count += ObservationSubscribers != Other.ObservationSubscribers ? 1 : 0;
			Count += ModuleOutputSubscribers != Other.ModuleOutputSubscribers ? 1 : 0;
			Count += EventSubscribers != Other.EventSubscribers ? 1 : 0;
			Count += SubscribedObservationValues != Other.SubscribedObservationValues ? 1 : 0;
			Count += SubscribedModuleOutputValues != Other.SubscribedModuleOutputValues ? 1 : 0;
			Count += StepObservationCache != Other.StepObservationCache ? 1 : 0;
			return Count;
		}
	};

	FGtScratchCapacitySnapshot CaptureGtScratchCapacities(const FCirrovaGameplayRuntime& Runtime)
	{
		FGtScratchCapacitySnapshot Snapshot;
		Snapshot.CachedSortedActive = Runtime.CachedSortedActive.GetAllocatedSize();
		Snapshot.CachedObservationKeys = Runtime.CachedObservationKeys.GetAllocatedSize();
		Snapshot.CachedModuleOutputKeys = Runtime.CachedModuleOutputKeys.GetAllocatedSize();
		Snapshot.ObservationSubscribers = Runtime.ObservationSubscribers.GetAllocatedSize();
		Snapshot.ModuleOutputSubscribers = Runtime.ModuleOutputSubscribers.GetAllocatedSize();
		Snapshot.EventSubscribers = Runtime.EventSubscribers.GetAllocatedSize();
		Snapshot.SubscribedObservationValues = Runtime.SubscribedObservationValues.GetAllocatedSize();
		Snapshot.SubscribedModuleOutputValues = Runtime.SubscribedModuleOutputValues.GetAllocatedSize();
		Snapshot.StepObservationCache = Runtime.StepObservationCache.GetAllocatedSize();
		return Snapshot;
	}

	uint32 AvailableGameplayCapabilities(
		const bool bHasDiscreteHandler,
		const bool bHasProjectCallHandler,
		const bool bHasDamageHandler,
		const bool bHasImpulseHandler
	)
	{
		uint32 Capabilities = CirrovaGameplayCapability::Observation | CirrovaGameplayCapability::ContinuousControl;
		if (bHasDiscreteHandler) { Capabilities |= CirrovaGameplayCapability::DiscreteAction; }
		if (bHasProjectCallHandler) { Capabilities |= CirrovaGameplayCapability::ProjectCall; }
		if (bHasDamageHandler) { Capabilities |= CirrovaGameplayCapability::RadialDamage; }
		if (bHasImpulseHandler) { Capabilities |= CirrovaGameplayCapability::RadialImpulse; }
		return Capabilities;
	}

}

void UCirrovaVehicleComponent::AddGameplayDiagnostic(const FCirrovaGameplayDiagnostic& Diagnostic)
{
	if (!GameplayRuntime.IsValid())
	{
		GameplayRuntime = MakeShared<FCirrovaGameplayRuntime>();
	}
	if (GameplayRuntime->Diagnostics.Num() < 128)
	{
		GameplayRuntime->Diagnostics.Add(Diagnostic);
	}
}

namespace
{
	/** 合并行为条目的复合键：模块类型 + 模块实例 + 行为 ID。 */
	struct FCirrovaEffectiveBehaviorKey
	{
		FName ModuleType;
		int64 ModuleStableId = 0;
		FName BehaviorId;

		bool operator==(const FCirrovaEffectiveBehaviorKey& Other) const
		{
			return ModuleType == Other.ModuleType
				&& ModuleStableId == Other.ModuleStableId
				&& BehaviorId == Other.BehaviorId;
		}

		friend uint32 GetTypeHash(const FCirrovaEffectiveBehaviorKey& Key)
		{
			return HashCombine(
				HashCombine(GetTypeHash(Key.ModuleType), GetTypeHash(static_cast<uint64>(Key.ModuleStableId))),
				GetTypeHash(Key.BehaviorId));
		}
	};

	struct FCirrovaEffectiveBehaviorEntry
	{
		FCirrovaEffectiveBehaviorKey Key;
		FSoftClassPath BehaviorClass;
		int32 Order = 0;
		bool bEnabled = true;
		bool bRequiresPhysicsModule = true;
		TArray<FName> ClaimedResources;
		int32 RequiredCapabilities = 0;
		FString ConfigJson;
		bool bRemoved = false;
	};
}

void UCirrovaVehicleComponent::RebuildEffectiveBehaviorTemplates()
{
	EffectiveBehaviorTemplates.Reset();
	if (EffectiveModuleBehaviorSources.IsEmpty() && GameplayBehaviorTemplates.IsEmpty()) { return; }

	TArray<FCirrovaEffectiveBehaviorEntry> Entries;
	TMap<FCirrovaEffectiveBehaviorKey, int32> EntryIndices;
	for (const FCirrovaEffectiveModuleBehaviorSource& Source : EffectiveModuleBehaviorSources)
	{
		for (const FCirrovaResolvedBehaviorDefault& DefaultBehavior : Source.DefaultBehaviors)
		{
			FCirrovaEffectiveBehaviorEntry Entry;
			Entry.Key.ModuleType = Source.ModuleType;
			Entry.Key.ModuleStableId = Source.ModuleStableId;
			Entry.Key.BehaviorId = DefaultBehavior.BehaviorId;
			Entry.BehaviorClass = DefaultBehavior.BehaviorClass;
			Entry.Order = DefaultBehavior.Order;
			Entry.bEnabled = DefaultBehavior.bEnabledByDefault;
			Entry.bRequiresPhysicsModule = DefaultBehavior.bRequiresPhysicsModule;
			Entry.ClaimedResources = DefaultBehavior.ClaimedResources;
			Entry.RequiredCapabilities = DefaultBehavior.RequiredCapabilities;
			Entry.ConfigJson = DefaultBehavior.ConfigJson;
			if (const int32* ExistingIndex = EntryIndices.Find(Entry.Key))
			{
				Entries[*ExistingIndex] = MoveTemp(Entry);
			}
			else
			{
				EntryIndices.Add(Entry.Key, Entries.Add(MoveTemp(Entry)));
			}
		}

		for (const FCirrovaModuleBehaviorOverride& Override : Source.BehaviorOverrides)
		{
			FCirrovaEffectiveBehaviorKey Key;
			Key.ModuleType = Source.ModuleType;
			Key.ModuleStableId = Source.ModuleStableId;
			Key.BehaviorId = Override.BehaviorId;
			if (const int32* ExistingIndex = EntryIndices.Find(Key))
			{
				FCirrovaEffectiveBehaviorEntry& Entry = Entries[*ExistingIndex];
				if (Override.bRemoved)
				{
					Entry.bRemoved = true;
					EntryIndices.Remove(Key);
					continue;
				}
				if (!Override.ReplacementClassPath.IsNull()) { Entry.BehaviorClass = Override.ReplacementClassPath; }
				if (!Override.ConfigJson.IsEmpty()) { Entry.ConfigJson = Override.ConfigJson; }
				Entry.Order += Override.OrderDelta;
				if (Override.bOverrideEnabled) { Entry.bEnabled = Override.bEnabledOverride; }
				continue;
			}
			if (Override.bRemoved || !Override.bAddIfMissing || Override.ReplacementClassPath.IsNull())
			{
				continue;
			}
			FCirrovaEffectiveBehaviorEntry Entry;
			Entry.Key = Key;
			Entry.BehaviorClass = Override.ReplacementClassPath;
			Entry.Order = Override.OrderDelta;
			Entry.bEnabled = Override.bOverrideEnabled ? Override.bEnabledOverride : true;
			Entry.bRequiresPhysicsModule = true;
			Entry.ConfigJson = Override.ConfigJson;
			EntryIndices.Add(Key, Entries.Add(MoveTemp(Entry)));
		}
	}

	TArray<TObjectPtr<UCirrovaGameplayBehavior>> BuiltTemplates;
	TMap<FCirrovaEffectiveBehaviorKey, int32> TemplateIndices;
	for (const FCirrovaEffectiveBehaviorEntry& Entry : Entries)
	{
		if (Entry.bRemoved || !Entry.bEnabled || Entry.BehaviorClass.IsNull()) { continue; }
		UClass* LoadedClass = LoadClass<UCirrovaGameplayBehavior>(nullptr, *Entry.BehaviorClass.ToString());
		if (!LoadedClass
			|| LoadedClass->HasAnyClassFlags(CLASS_Abstract)
			|| !LoadedClass->GetDefaultObject())
		{
			continue;
		}
		auto CreateTemplate = [this, LoadedClass, &Entry]() -> UCirrovaGameplayBehavior*
		{
			UCirrovaGameplayBehavior* Template = NewObject<UCirrovaGameplayBehavior>(this, LoadedClass);
			if (!Template) { return nullptr; }
			Template->BehaviorId = Entry.Key.BehaviorId;
			Template->TargetModuleType = Entry.Key.ModuleType;
			Template->TargetModuleStableId = Entry.Key.ModuleStableId;
			Template->Order = Entry.Order;
			Template->bRequiresPhysicsModule = Entry.bRequiresPhysicsModule;
			Template->ClaimedResources = Entry.ClaimedResources;
			Template->RequiredCapabilities = Entry.RequiredCapabilities;
			return Template;
		};
		UCirrovaGameplayBehavior* Template = CreateTemplate();
		if (!Template) { continue; }
		if (!Entry.ConfigJson.IsEmpty())
		{
			TSharedPtr<FJsonObject> JsonObject;
			const TSharedRef<TJsonReader<>> JsonReader = TJsonReaderFactory<>::Create(Entry.ConfigJson);
			bool bConfigApplied = false;
			if (FJsonSerializer::Deserialize(JsonReader, JsonObject) && JsonObject.IsValid())
			{
				bConfigApplied = FJsonObjectConverter::JsonObjectToUStruct(
					JsonObject.ToSharedRef(),
					Template->GetClass(),
					Template,
					0,
					0,
					false);
			}
			if (!bConfigApplied)
			{
				// 解析或属性转换失败时回退到类默认值 + 基础公共属性。
				Template = CreateTemplate();
				if (!Template) { continue; }
			}
		}
		if (const int32* ExistingIndex = TemplateIndices.Find(Entry.Key))
		{
			BuiltTemplates[*ExistingIndex] = Template;
		}
		else
		{
			TemplateIndices.Add(Entry.Key, BuiltTemplates.Add(Template));
		}
	}

	for (const TObjectPtr<UCirrovaGameplayBehavior>& TemplateObject : GameplayBehaviorTemplates)
	{
		UCirrovaGameplayBehavior* Template = TemplateObject.Get();
		if (!IsValid(Template)) { continue; }
		FCirrovaEffectiveBehaviorKey Key;
		Key.ModuleType = Template->TargetModuleType;
		Key.ModuleStableId = Template->TargetModuleStableId;
		Key.BehaviorId = Template->BehaviorId;
		if (const int32* ExistingIndex = TemplateIndices.Find(Key))
		{
			BuiltTemplates[*ExistingIndex] = Template;
		}
		else
		{
			TemplateIndices.Add(Key, BuiltTemplates.Add(Template));
		}
	}
	EffectiveBehaviorTemplates = MoveTemp(BuiltTemplates);
}

TArray<FCirrovaGtBehaviorSlot> UCirrovaVehicleComponent::BuildGameplayBehaviorSlots() const
{
	TArray<FCirrovaGtBehaviorSlot> Slots;
	const TArray<TObjectPtr<UCirrovaGameplayBehavior>>& Templates =
		(!EffectiveBehaviorTemplates.IsEmpty() || GameplayBehaviorTemplates.IsEmpty())
			? EffectiveBehaviorTemplates
			: GameplayBehaviorTemplates;
	for (const TObjectPtr<UCirrovaGameplayBehavior>& TemplateObject : Templates)
	{
		const UCirrovaGameplayBehavior* Template = TemplateObject.Get();
		if (!IsValid(Template) || Template->BehaviorId.IsNone()) { continue; }
		FCirrovaGtBehaviorSlot Slot;
		Slot.BehaviorId = Template->BehaviorId;
		Slot.TemplateId = FName(*Template->GetClass()->GetName());
		Slot.ModuleType = Template->TargetModuleType;
		Slot.ModuleStableId = Template->TargetModuleStableId;
		Slot.Order = Template->Order;
		Slot.bRequiresPhysicsModule = Template->bRequiresPhysicsModule;
		Slot.bActive = false;
		bool bReplaced = false;
		for (FCirrovaGtBehaviorSlot& Existing : Slots)
		{
			if (Existing.BehaviorId == Slot.BehaviorId
				&& Existing.ModuleType == Slot.ModuleType
				&& Existing.ModuleStableId == Slot.ModuleStableId)
			{
				Existing = Slot;
				bReplaced = true;
				break;
			}
		}
		if (!bReplaced) { Slots.Add(Slot); }
	}
	Slots.Sort([](const FCirrovaGtBehaviorSlot& A, const FCirrovaGtBehaviorSlot& B)
	{
		if (A.Order != B.Order) { return A.Order < B.Order; }
		const int32 ModuleCompare = A.ModuleType.ToString().Compare(B.ModuleType.ToString());
		if (ModuleCompare != 0) { return ModuleCompare < 0; }
		if (A.ModuleStableId != B.ModuleStableId) { return A.ModuleStableId < B.ModuleStableId; }
		return A.BehaviorId.ToString() < B.BehaviorId.ToString();
	});
	return Slots;
}

void UCirrovaVehicleComponent::RefreshGameplayBehaviorPlan()
{
	RebuildEffectiveBehaviorTemplates();
	const TArray<FCirrovaGtBehaviorSlot> Slots = BuildGameplayBehaviorSlots();
	if (ModuleAssembly) { ModuleAssembly->SetBaseBehaviorSlots(Slots); }
	if (PlanRevisionHistory.IsValid()) { PlanRevisionHistory->UpdateBehaviors(Slots); }
	if (GameplayRuntime.IsValid()) { GameplayRuntime->bReconcilePending = true; }
}

void UCirrovaVehicleComponent::SetGameplayBehaviorTemplates(
	const TArray<UCirrovaGameplayBehavior*>& Templates
)
{
	if (!IsInGameThread()) { return; }
	TArray<TObjectPtr<UCirrovaGameplayBehavior>> Copy;
	Copy.Reserve(Templates.Num());
	for (UCirrovaGameplayBehavior* Template : Templates)
	{
		if (IsValid(Template)) { Copy.Add(Template); }
	}
	if (GameplayRuntime.IsValid() && GameplayRuntime->bDispatching)
	{
		PendingGameplayBehaviorTemplates = MoveTemp(Copy);
		bHasPendingGameplayTemplateUpdate = true;
		return;
	}
	GameplayBehaviorTemplates = MoveTemp(Copy);
	RefreshGameplayBehaviorPlan();
}

void UCirrovaVehicleComponent::ClearGameplayBehaviorTemplates()
{
	SetGameplayBehaviorTemplates({});
}

TArray<UCirrovaGameplayBehavior*> UCirrovaVehicleComponent::GetGameplayBehaviorTemplates() const
{
	TArray<UCirrovaGameplayBehavior*> Result;
	Result.Reserve(GameplayBehaviorTemplates.Num());
	for (const TObjectPtr<UCirrovaGameplayBehavior>& Template : GameplayBehaviorTemplates)
	{
		if (IsValid(Template)) { Result.Add(Template.Get()); }
	}
	return Result;
}

void UCirrovaVehicleComponent::SetGameplayEnabled(const bool bEnabled)
{
	if (!IsInGameThread()) { return; }
	if (bGameplayEnabled == bEnabled)
	{
		if (!bEnabled) { ReleaseAllGameplayBehaviors(); }
		return;
	}
	bGameplayEnabled = bEnabled;
	if (!bEnabled)
	{
		ReleaseAllGameplayBehaviors();
		if (GameplayRuntime.IsValid()) { GameplayRuntime->ControlRequests.Reset(); }
	}
	else if (GameplayRuntime.IsValid())
	{
		GameplayRuntime->bReconcilePending = true;
	}
}

int32 UCirrovaVehicleComponent::GetGameplayBehaviorInstanceCount() const
{
	if (!GameplayRuntime.IsValid()) { return 0; }
	int32 Count = 0;
	for (const FCirrovaGameplayRecord& Record : GameplayRuntime->Records)
	{
		if (Record.State == ECirrovaBehaviorLifecycleState::Active
			|| Record.State == ECirrovaBehaviorLifecycleState::Resolved)
		{
			++Count;
		}
	}
	return Count;
}

int32 UCirrovaVehicleComponent::GetGameplaySubscriptionCount() const
{
	if (!GameplayRuntime.IsValid()) { return 0; }
	int32 Count = 0;
	for (const FCirrovaGameplayRecord& Record : GameplayRuntime->Records)
	{
		if (Record.State == ECirrovaBehaviorLifecycleState::Active) { Count += Record.Subscriptions.Num(); }
	}
	return Count;
}

int32 UCirrovaVehicleComponent::GetGameplayTimerCount() const
{
	if (!GameplayRuntime.IsValid()) { return 0; }
	int32 Count = 0;
	for (const FCirrovaGameplayRecord& Record : GameplayRuntime->Records)
	{
		if (Record.State == ECirrovaBehaviorLifecycleState::Active) { Count += Record.Timers.Num(); }
	}
	return Count;
}

TArray<FCirrovaGameplayDiagnostic> UCirrovaVehicleComponent::GetGameplayDiagnostics() const
{
	return GameplayRuntime.IsValid() ? GameplayRuntime->Diagnostics : TArray<FCirrovaGameplayDiagnostic>();
}

bool UCirrovaVehicleComponent::GetGameplayBehaviorState(
	const FName ModuleType,
	const int64 ModuleStableId,
	const FName BehaviorId,
	ECirrovaBehaviorLifecycleState& OutState
) const
{
	OutState = ECirrovaBehaviorLifecycleState::Released;
	if (!GameplayRuntime.IsValid()) { return false; }
	const int32 Index = FindRecordIndexByKey(*GameplayRuntime, ModuleType, ModuleStableId, BehaviorId);
	if (Index == INDEX_NONE) { return false; }
	OutState = GameplayRuntime->Records[Index].State;
	return true;
}

UCirrovaGameplayBehavior* UCirrovaVehicleComponent::FindGameplayBehaviorInstance(
	const FName ModuleType,
	const int64 ModuleStableId,
	const FName BehaviorId
) const
{
	if (!GameplayRuntime.IsValid()) { return nullptr; }
	const int32 Index = FindRecordIndexByKey(*GameplayRuntime, ModuleType, ModuleStableId, BehaviorId);
	if (Index == INDEX_NONE) { return nullptr; }
	const int32 Slot = GameplayRuntime->Records[Index].Slot;
	return GameplayBehaviorInstances.IsValidIndex(Slot) ? GameplayBehaviorInstances[Slot].Get() : nullptr;
}

bool UCirrovaVehicleComponent::TryGetGameplayFlag(const FName Key, bool& bOutValue) const
{
	bOutValue = false;
	if (!GameplayRuntime.IsValid() || Key.IsNone()) { return false; }
	const bool* Found = GameplayRuntime->Flags.Find(Key);
	if (!Found) { return false; }
	bOutValue = *Found;
	return true;
}

void UCirrovaVehicleComponent::SetGameplayFlag(const FName Key, const bool bValue)
{
	if (!IsInGameThread() || Key.IsNone()) { return; }
	if (!GameplayRuntime.IsValid()) { GameplayRuntime = MakeShared<FCirrovaGameplayRuntime>(); }
	GameplayRuntime->Flags.Add(Key, bValue);
}

void UCirrovaVehicleComponent::SetGameplayValue(const FName Key, const float Value)
{
	if (!IsInGameThread() || Key.IsNone()) { return; }
	if (!GameplayRuntime.IsValid()) { GameplayRuntime = MakeShared<FCirrovaGameplayRuntime>(); }
	GameplayRuntime->Values.Add(Key, FMath::IsFinite(Value) ? Value : 0.0f);
}

bool UCirrovaVehicleComponent::TryGetGameplayValue(const FName Key, float& OutValue) const
{
	OutValue = 0.0f;
	if (!GameplayRuntime.IsValid() || Key.IsNone()) { return false; }
	const float* Found = GameplayRuntime->Values.Find(Key);
	if (!Found) { return false; }
	OutValue = *Found;
	return true;
}

TMap<FName, float> UCirrovaVehicleComponent::GetGameplayControlRequests() const
{
	return GameplayRuntime.IsValid() ? GameplayRuntime->ControlRequests : TMap<FName, float>();
}

TArray<FCirrovaGameplayEvent> UCirrovaVehicleComponent::GetGameplayEvents() const
{
	return GameplayRuntime.IsValid() ? GameplayRuntime->EventLog : TArray<FCirrovaGameplayEvent>();
}

int32 UCirrovaVehicleComponent::GetGameplayEventCount(const FName Key) const
{
	if (!GameplayRuntime.IsValid()) { return 0; }
	const int32* Count = GameplayRuntime->EventCounts.Find(Key);
	return Count ? *Count : 0;
}

FCirrovaGameplayBehaviorTransition UCirrovaVehicleComponent::GetLastGameplayBehaviorTransition() const
{
	return GameplayRuntime.IsValid() ? GameplayRuntime->LastTransition : FCirrovaGameplayBehaviorTransition();
}

int32 UCirrovaVehicleComponent::GetGameplayEvaluationCount(
	const FName ModuleType,
	const int64 ModuleStableId,
	const FName BehaviorId
) const
{
	if (!GameplayRuntime.IsValid()) { return 0; }
	const int32 Index = FindRecordIndexByKey(*GameplayRuntime, ModuleType, ModuleStableId, BehaviorId);
	return Index != INDEX_NONE ? GameplayRuntime->Records[Index].EvaluationCount : 0;
}

void UCirrovaVehicleComponent::CollectGameplayRuntimeStats(FCirrovaVehicleRuntimeStats& OutStats) const
{
	if (!GameplayRuntime.IsValid()) { return; }
	const FCirrovaGameplayRuntime& Runtime = *GameplayRuntime;
	OutStats.CurrentPendingGameplayEvents = Runtime.PendingEvents.Num();
	OutStats.PeakPendingGameplayEvents = FMath::Max(Runtime.PeakPendingEvents, OutStats.CurrentPendingGameplayEvents);
	OutStats.CurrentPendingGameplayActions = FMath::Max(0, Runtime.CurrentPendingActions);
	OutStats.PeakPendingGameplayActions = FMath::Max(Runtime.PeakPendingActions, OutStats.CurrentPendingGameplayActions);
	OutStats.CurrentPendingDeferredRequests = Runtime.PendingGraphChanges.Num() + (Runtime.bDestroyRequested ? 1 : 0);
	OutStats.PeakPendingDeferredRequests = FMath::Max(Runtime.PeakPendingDeferredRequests, OutStats.CurrentPendingDeferredRequests);
}

void UCirrovaVehicleComponent::ResetGameplayRuntimeStats()
{
	if (!GameplayRuntime.IsValid()) { return; }
	FCirrovaGameplayRuntime& Runtime = *GameplayRuntime;
	Runtime.PeakPendingEvents = Runtime.PendingEvents.Num();
	Runtime.PeakPendingActions = FMath::Max(0, Runtime.CurrentPendingActions);
	Runtime.PeakPendingDeferredRequests = Runtime.PendingGraphChanges.Num() + (Runtime.bDestroyRequested ? 1 : 0);
}

void UCirrovaVehicleComponent::AddGameplayObservationProvider(
	const FName ProviderId,
	UObject* Owner,
	TFunction<bool(FName Key, float& OutValue)> Query
)
{
	if (!IsInGameThread() || !Query) { return; }
	FCirrovaGameplayObservationProviderBinding Binding;
	Binding.ProviderId = ProviderId;
	Binding.Owner = Owner;
	Binding.Query = MoveTemp(Query);
	for (FCirrovaGameplayObservationProviderBinding& Existing : GameplayObservationProviders)
	{
		if (Existing.ProviderId == ProviderId)
		{
			Existing = MoveTemp(Binding);
			return;
		}
	}
	GameplayObservationProviders.Add(MoveTemp(Binding));
}

void UCirrovaVehicleComponent::ClearGameplayObservationProviders()
{
	GameplayObservationProviders.Reset();
}

void UCirrovaVehicleComponent::SetGameplayDamageHandler(TFunction<void(const FCirrovaGameplayDamageRequest&)> Handler)
{
	GameplayDamageHandler = MoveTemp(Handler);
}

void UCirrovaVehicleComponent::SetGameplayImpulseHandler(TFunction<void(const FCirrovaGameplayImpulseRequest&)> Handler)
{
	GameplayImpulseHandler = MoveTemp(Handler);
}

void UCirrovaVehicleComponent::SetGameplayDiscreteActionHandler(
	TFunction<void(const FCirrovaGameplayDiscreteActionRequest&)> Handler
)
{
	GameplayDiscreteActionHandler = MoveTemp(Handler);
}

void UCirrovaVehicleComponent::SetGameplayProjectCallHandler(
	TFunction<bool(const FCirrovaGameplayProjectCall&)> Handler
)
{
	GameplayProjectCallHandler = MoveTemp(Handler);
}

void UCirrovaVehicleComponent::ClearGameplayProjectHandlers()
{
	GameplayDamageHandler = nullptr;
	GameplayImpulseHandler = nullptr;
	GameplayDiscreteActionHandler = nullptr;
	GameplayProjectCallHandler = nullptr;
}

void UCirrovaVehicleComponent::DeactivateGameplayRecord(const int32 RecordIndex, const bool bRelease)
{
	if (!GameplayRuntime.IsValid() || !GameplayRuntime->Records.IsValidIndex(RecordIndex)) { return; }
	FCirrovaGameplayRuntime& Runtime = *GameplayRuntime;
	FCirrovaGameplayRecord& Record = Runtime.Records[RecordIndex];
	UCirrovaGameplayBehavior* Instance = GameplayBehaviorInstances.IsValidIndex(Record.Slot)
		? GameplayBehaviorInstances[Record.Slot].Get()
		: nullptr;
	const float DeltaTime = 0.0f;
	if (Record.State == ECirrovaBehaviorLifecycleState::Active)
	{
		Record.State = ECirrovaBehaviorLifecycleState::Deactivated;
		Record.Timers.Reset();
		Record.ControlRequests.Reset();
		if (Instance)
		{
			FCirrovaGameplayBehaviorContext Context = MakeBehaviorContext(this, Record, DeltaTime);
			Instance->OnDeactivate(Context);
		}
	}
	Runtime.bSubscriptionIndexDirty = true;
	if (bRelease)
	{
		Record.State = ECirrovaBehaviorLifecycleState::Released;
		Runtime.CurrentPendingActions = FMath::Max(0, Runtime.CurrentPendingActions - Record.PendingActions.Num());
		Record.Subscriptions.Reset();
		Record.Timers.Reset();
		Record.ControlRequests.Reset();
		Record.PendingActions.Reset();
		if (Instance)
		{
			FCirrovaGameplayBehaviorContext Context = MakeBehaviorContext(this, Record, DeltaTime);
			Instance->OnRelease(Context);
			if (GameplayBehaviorInstances.IsValidIndex(Record.Slot))
			{
				GameplayBehaviorInstances[Record.Slot] = nullptr;
			}
		}
		Runtime.Records.RemoveAt(RecordIndex);
	}
}

void UCirrovaVehicleComponent::ReleaseAllGameplayBehaviors()
{
	if (GameplayRuntime.IsValid())
	{
		if (GameplayRuntime->bDispatching || GameplayRuntime->bReleasing)
		{
			GameplayRuntime->bPendingReleaseAll = true;
			return;
		}
		GameplayRuntime->bReleasing = true;
		for (int32 Index = GameplayRuntime->Records.Num() - 1; Index >= 0; --Index)
		{
			if (!GameplayRuntime->Records.IsValidIndex(Index)) { continue; }
			DeactivateGameplayRecord(Index, true);
		}
		GameplayRuntime->PendingEvents.Reset();
		GameplayRuntime->ControlRequests.Reset();
		GameplayRuntime->PendingGraphChanges.Reset();
		GameplayRuntime->bDestroyRequested = false;
		GameplayRuntime->AppliedRevision = 0;
		GameplayRuntime->bReconcilePending = true;
		GameplayRuntime->CurrentPendingActions = 0;
		GameplayRuntime->SubscribedObservationValues.Reset();
		GameplayRuntime->SubscribedModuleOutputValues.Reset();
		GameplayRuntime->bSubscriptionIndexDirty = true;
		GameplayRuntime->bReleasing = false;
	}
	GameplayBehaviorInstances.Reset();
	if (GameplayRuntime.IsValid() && GameplayRuntime->bPendingReset)
	{
		GameplayRuntime->bPendingReset = false;
		ResetGameplayForRebuild();
	}
}

void UCirrovaVehicleComponent::ResetGameplayForRebuild()
{
	if (!IsInGameThread()) { return; }
	if (GameplayRuntime.IsValid() && (GameplayRuntime->bDispatching || GameplayRuntime->bReleasing))
	{
		GameplayRuntime->bPendingReset = true;
		return;
	}
	ReleaseAllGameplayBehaviors();
	if (GameplayRuntime.IsValid())
	{
		GameplayRuntime->Flags.Reset();
		GameplayRuntime->Values.Reset();
		GameplayRuntime->Records.Reset();
		GameplayRuntime->ControlRequests.Reset();
		GameplayRuntime->PendingGraphChanges.Reset();
		GameplayRuntime->bDestroyRequested = false;
		GameplayRuntime->bReconcilePending = true;
		GameplayRuntime->AppliedRevision = 0;
		GameplayRuntime->CurrentPendingActions = 0;
		GameplayRuntime->bSubscriptionIndexDirty = true;
	}
	bHasPendingGameplayTemplateUpdate = false;
	PendingGameplayBehaviorTemplates.Reset();
}

void UCirrovaVehicleComponent::ReconcileGameplayBehaviors(
	const uint64 Revision,
	const TArray<FCirrovaGtBehaviorSlot>& Slots
)
{
	if (!GameplayRuntime.IsValid()) { GameplayRuntime = MakeShared<FCirrovaGameplayRuntime>(); }
	FCirrovaGameplayRuntime& Runtime = *GameplayRuntime;
	const uint64 PreviousRevision = Runtime.AppliedRevision;
	Runtime.LastTransition = FCirrovaGameplayBehaviorTransition();
	Runtime.LastTransition.PreviousRevision = PreviousRevision;
	Runtime.LastTransition.Revision = Revision;

	struct FDesiredBehavior
	{
		FCirrovaGtBehaviorSlot Slot;
		UCirrovaGameplayBehavior* Template = nullptr;
		FString Signature;
	};
	TArray<FDesiredBehavior> Desired;
	auto FindTemplate = [this](const FName ModuleType, const int64 StableId, const FName BehaviorId) -> UCirrovaGameplayBehavior*
	{
		const TArray<TObjectPtr<UCirrovaGameplayBehavior>>& Templates =
			(!EffectiveBehaviorTemplates.IsEmpty() || GameplayBehaviorTemplates.IsEmpty())
				? EffectiveBehaviorTemplates
				: GameplayBehaviorTemplates;
		for (int32 TemplateIndex = Templates.Num() - 1; TemplateIndex >= 0; --TemplateIndex)
		{
			const TObjectPtr<UCirrovaGameplayBehavior>& Template = Templates[TemplateIndex];
			if (IsValid(Template)
				&& Template->BehaviorId == BehaviorId
				&& Template->TargetModuleType == ModuleType
				&& Template->TargetModuleStableId == StableId)
			{
				return Template.Get();
			}
		}
		return nullptr;
	};
	for (const FCirrovaGtBehaviorSlot& Slot : Slots)
	{
		UCirrovaGameplayBehavior* Template = FindTemplate(Slot.ModuleType, Slot.ModuleStableId, Slot.BehaviorId);
		if (!Template) { continue; }
		FDesiredBehavior Entry;
		Entry.Slot = Slot;
		Entry.Template = Template;
		Entry.Signature = Template->GetConfigSignature();
		Desired.Add(MoveTemp(Entry));
	}
	Desired.Sort([](const FDesiredBehavior& A, const FDesiredBehavior& B)
	{
		if (A.Slot.Order != B.Slot.Order) { return A.Slot.Order < B.Slot.Order; }
		const int32 ModuleCompare = A.Slot.ModuleType.ToString().Compare(B.Slot.ModuleType.ToString());
		if (ModuleCompare != 0) { return ModuleCompare < 0; }
		if (A.Slot.ModuleStableId != B.Slot.ModuleStableId) { return A.Slot.ModuleStableId < B.Slot.ModuleStableId; }
		return A.Slot.BehaviorId.ToString() < B.Slot.BehaviorId.ToString();
	});

	// 1) 释放不再属于目标修订/模板集合的记录。
	for (int32 Index = Runtime.Records.Num() - 1; Index >= 0; --Index)
	{
		const FCirrovaGameplayRecord& Record = Runtime.Records[Index];
		const bool bDesired = Desired.ContainsByPredicate([&Record](const FDesiredBehavior& Entry)
		{
			return Entry.Slot.BehaviorId == Record.BehaviorId
				&& Entry.Slot.ModuleType == Record.ModuleType
				&& Entry.Slot.ModuleStableId == Record.ModuleStableId;
		});
		if (!bDesired)
		{
			Runtime.LastTransition.Removed.AddUnique(Record.BehaviorId);
			DeactivateGameplayRecord(Index, true);
		}
	}

	const uint32 AvailableCapabilities = AvailableGameplayCapabilities(
		GameplayDiscreteActionHandler != nullptr,
		GameplayProjectCallHandler != nullptr,
		GameplayDamageHandler != nullptr,
		GameplayImpulseHandler != nullptr
	);
	TMap<FName, FName> ResourceOwners;
	for (const FCirrovaGameplayRecord& Record : Runtime.Records)
	{
		if (Record.State != ECirrovaBehaviorLifecycleState::Active) { continue; }
		for (const FName Resource : Record.ClaimedResources)
		{
			ResourceOwners.Add(Resource, Record.BehaviorId);
		}
	}

	auto AllocateInstanceSlot = [this]() -> int32
	{
		for (int32 Index = 0; Index < GameplayBehaviorInstances.Num(); ++Index)
		{
			if (!IsValid(GameplayBehaviorInstances[Index])) { return Index; }
		}
		return GameplayBehaviorInstances.Add(nullptr);
	};
	auto AddDiagnostic = [this](
		const FName Code,
		const FName BehaviorId,
		const FName ModuleType,
		const int64 ModuleStableId,
		const FName Key,
		const FString& Expected,
		const FString& Actual,
		const FString& Message,
		const FString& SuggestedAction)
	{
		FCirrovaGameplayDiagnostic Diagnostic;
		Diagnostic.Code = Code;
		Diagnostic.BehaviorId = BehaviorId;
		Diagnostic.ModuleType = ModuleType;
		Diagnostic.ModuleStableId = ModuleStableId;
		Diagnostic.Key = Key;
		Diagnostic.Expected = Expected;
		Diagnostic.Actual = Actual;
		Diagnostic.Message = Message;
		Diagnostic.SuggestedAction = SuggestedAction;
		AddGameplayDiagnostic(Diagnostic);
	};
	auto ActivateInstance = [this, &Runtime, &ResourceOwners, &AddDiagnostic, &AllocateInstanceSlot](
		UCirrovaGameplayBehavior* Instance,
		const FDesiredBehavior& Entry,
		const bool bMigrated)
	{
		const int32 SlotIndex = AllocateInstanceSlot();
		GameplayBehaviorInstances[SlotIndex] = Instance;
		FCirrovaGameplayRecord Record;
		Record.Slot = SlotIndex;
		Record.BehaviorId = Entry.Slot.BehaviorId;
		Record.ModuleType = Entry.Slot.ModuleType;
		Record.ModuleStableId = Entry.Slot.ModuleStableId;
		Record.Order = Entry.Slot.Order;
		Record.ConfigSignature = Entry.Signature;
		Record.ClaimedResources = Instance->ClaimedResources;
		Record.State = ECirrovaBehaviorLifecycleState::Resolved;
		Runtime.Records.Add(Record);
		FCirrovaGameplayRecord& AddedRecord = Runtime.Records.Last();
		FCirrovaGameplayBehaviorContext Context = MakeBehaviorContext(this, AddedRecord, 0.0f);
		Instance->OnResolve(Context);
		Instance->GetSubscriptions(AddedRecord.Subscriptions);
		for (int32 SubIndex = AddedRecord.Subscriptions.Num() - 1; SubIndex >= 0; --SubIndex)
		{
			if (AddedRecord.Subscriptions[SubIndex].Key.IsNone())
			{
				AddedRecord.Subscriptions.RemoveAt(SubIndex);
			}
		}
		AddedRecord.State = ECirrovaBehaviorLifecycleState::Active;
		AddedRecord.bDirty = true;
		Context = MakeBehaviorContext(this, AddedRecord, 0.0f);
		Instance->OnActivate(Context);
		for (const FName Resource : AddedRecord.ClaimedResources)
		{
			ResourceOwners.Add(Resource, AddedRecord.BehaviorId);
		}
		if (bMigrated) { Runtime.LastTransition.Migrated.AddUnique(AddedRecord.BehaviorId); }
		else { Runtime.LastTransition.Added.AddUnique(AddedRecord.BehaviorId); }
		(void)AddDiagnostic;
	};

	for (const FDesiredBehavior& Entry : Desired)
	{
		UCirrovaGameplayBehavior* Template = Entry.Template;
		const uint32 Required = static_cast<uint32>(Template->RequiredCapabilities);
		const uint32 Missing = Required & ~AvailableCapabilities;
		const int32 ExistingIndex = FindRecordIndexByKey(
			Runtime, Entry.Slot.ModuleType, Entry.Slot.ModuleStableId, Entry.Slot.BehaviorId);
		if (Missing != 0)
		{
			AddDiagnostic(TEXT("Behavior.UnsupportedCapability"), Entry.Slot.BehaviorId,
				Entry.Slot.ModuleType, Entry.Slot.ModuleStableId, NAME_None,
				CirrovaGameplayCapability::DescribeMissingCapabilities(Required, AvailableCapabilities),
				CirrovaGameplayCapability::DescribeCapabilities(AvailableCapabilities),
				TEXT("行为模板所需能力未被宿主提供，激活被拒绝。"),
				TEXT("提供对应项目能力/接口或移除不需要的能力声明。"));
			if (ExistingIndex != INDEX_NONE)
			{
				Runtime.LastTransition.Removed.AddUnique(Entry.Slot.BehaviorId);
				DeactivateGameplayRecord(ExistingIndex, true);
			}
			continue;
		}

		bool bSameClass = false;
		UCirrovaGameplayBehavior* PreparedInstance = nullptr;
		if (ExistingIndex != INDEX_NONE)
		{
			const FCirrovaGameplayRecord& Existing = Runtime.Records[ExistingIndex];
			UCirrovaGameplayBehavior* ExistingInstance = GameplayBehaviorInstances.IsValidIndex(Existing.Slot)
				? GameplayBehaviorInstances[Existing.Slot].Get()
				: nullptr;
			if (Existing.ConfigSignature == Entry.Signature
				&& ExistingInstance && ExistingInstance->GetClass() == Template->GetClass())
			{
				if (PreviousRevision != Revision) { Runtime.Records[ExistingIndex].bDirty = true; }
				continue;
			}
			bSameClass = ExistingInstance && ExistingInstance->GetClass() == Template->GetClass();
		}

		// 资源写入权：同层先序行为持有后，后者拒绝激活。
		bool bResourceConflict = false;
		for (const FName Resource : Template->ClaimedResources)
		{
			if (Resource.IsNone()) { continue; }
			const FName* Owner = ResourceOwners.Find(Resource);
			if (Owner && *Owner != Entry.Slot.BehaviorId)
			{
				bResourceConflict = true;
				AddDiagnostic(TEXT("Behavior.ResourceConflict"), Entry.Slot.BehaviorId,
					Entry.Slot.ModuleType, Entry.Slot.ModuleStableId, Resource,
					TEXT("exclusive resource owner"), Owner->ToString(),
					TEXT("多个激活行为声明了同一独占资源，后序行为未获写入权。"),
					TEXT("调整 ClaimedResources、Order 或移除冲突行为。"));
				break;
			}
		}
		if (bResourceConflict)
		{
			if (ExistingIndex != INDEX_NONE)
			{
				Runtime.LastTransition.Removed.AddUnique(Entry.Slot.BehaviorId);
				DeactivateGameplayRecord(ExistingIndex, true);
			}
			continue;
		}

		UCirrovaGameplayBehavior* OldInstance = nullptr;
		if (ExistingIndex != INDEX_NONE)
		{
			const FCirrovaGameplayRecord& Existing = Runtime.Records[ExistingIndex];
			OldInstance = GameplayBehaviorInstances.IsValidIndex(Existing.Slot)
				? GameplayBehaviorInstances[Existing.Slot].Get()
				: nullptr;
			PreparedInstance = DuplicateObject<UCirrovaGameplayBehavior>(Template, this);
			if (PreparedInstance && bSameClass && OldInstance)
			{
				PreparedInstance->MigrateStateFrom(OldInstance);
			}
			for (const FName Resource : Existing.ClaimedResources)
			{
				const FName* Owner = ResourceOwners.Find(Resource);
				if (Owner && *Owner == Existing.BehaviorId) { ResourceOwners.Remove(Resource); }
			}
			DeactivateGameplayRecord(ExistingIndex, true);
			if (!bSameClass) { Runtime.LastTransition.Removed.AddUnique(Entry.Slot.BehaviorId); }
		}
		else
		{
			PreparedInstance = DuplicateObject<UCirrovaGameplayBehavior>(Template, this);
		}
		if (!PreparedInstance) { continue; }
		ActivateInstance(PreparedInstance, Entry, ExistingIndex != INDEX_NONE && bSameClass);
	}

	Runtime.AppliedRevision = Revision;
	Runtime.bReconcilePending = false;
	Runtime.bSubscriptionIndexDirty = true;
	const bool bBehaviorSetChanged = PreviousRevision != Revision
		|| !Runtime.LastTransition.Added.IsEmpty()
		|| !Runtime.LastTransition.Removed.IsEmpty()
		|| !Runtime.LastTransition.Migrated.IsEmpty();
	if (bBehaviorSetChanged)
	{
		for (FCirrovaGameplayRecord& Record : Runtime.Records)
		{
			if (Record.State == ECirrovaBehaviorLifecycleState::Active) { Record.bDirty = true; }
		}
	}
}

void UCirrovaVehicleComponent::DispatchGameplayBehaviors(const FCirrovaVehicleOutput& Output)
{
	LastFrameGameplayEvents.Reset();
	if (!bGameplayEnabled || bEndedPlay) { return; }
	// 无模板且无运行态实例时保持旧路径零行为开销。
	if (EffectiveBehaviorTemplates.IsEmpty()
		&& GameplayBehaviorTemplates.IsEmpty()
		&& (!GameplayRuntime.IsValid() || GameplayRuntime->Records.IsEmpty())) { return; }
	if (!PlanRevisionHistory.IsValid() || !PlanRevisionHistory->HasConfirmation()) { return; }
	const uint64 ConfirmedRevision = PlanRevisionHistory->GetConfirmedRevision();
	const FCirrovaPlanRevisionLayout* Layout = PlanRevisionHistory->Find(ConfirmedRevision);
	if (!Layout) { return; }
	if (!GameplayRuntime.IsValid()) { GameplayRuntime = MakeShared<FCirrovaGameplayRuntime>(); }
	FCirrovaGameplayRuntime& Runtime = *GameplayRuntime;
	if (Runtime.bDispatching) { return; }
	Runtime.bDispatching = true;

	if (Runtime.bReconcilePending || Runtime.AppliedRevision != ConfirmedRevision)
	{
		ReconcileGameplayBehaviors(ConfirmedRevision, Layout->GtPlan.Behaviors);
	}

	const double DispatchStartTime = FPlatformTime::Seconds();
	++GtRuntimeStats.DispatchRunCount;
	const FGtScratchCapacitySnapshot ScratchBefore = CaptureGtScratchCapacities(Runtime);
	double PhaseStartTime = DispatchStartTime;
	if (Runtime.bSubscriptionIndexDirty)
	{
		RebuildGameplaySubscriptionIndex(Runtime);
		++GtRuntimeStats.SortedActiveBuildCount;
		++GtRuntimeStats.SubscriptionIndexRebuildCount;
	}
	auto CompleteDispatchPhase = [this, &PhaseStartTime](FCirrovaStageTimingStat& Stat)
	{
		const double Now = FPlatformTime::Seconds();
		Stat.AddMilliseconds((Now - PhaseStartTime) * 1000.0);
		PhaseStartTime = Now;
	};

	float DeltaTime = Output.StepDeltaSeconds;
	if (!FMath::IsFinite(DeltaTime) || DeltaTime <= 0.0f) { DeltaTime = Output.SolverDeltaTime; }
	if (!FMath::IsFinite(DeltaTime) || DeltaTime <= 0.0f) { DeltaTime = 0.0f; }

	const TArray<int32>& SortedIndices = Runtime.CachedSortedActive;

	// 1) 声明式订阅源变化检测：仅对订阅键比较，变化才触发对应行为求值。
	++Runtime.StepObservationGeneration;
	if (Runtime.StepObservationGeneration == 0)
	{
		Runtime.StepObservationCache.Reset();
		Runtime.StepObservationGeneration = 1;
	}
	FCirrovaGameplayBehaviorContext ReadContext;
	ReadContext.Vehicle = this;
	Runtime.bStepObservationCacheActive = true;
	auto MarkSubscribersDirty = [&Runtime](const TArray<int32>& Subscribers)
	{
		for (const int32 Index : Subscribers)
		{
			if (Runtime.Records.IsValidIndex(Index)
				&& Runtime.Records[Index].State == ECirrovaBehaviorLifecycleState::Active)
			{
				Runtime.Records[Index].bDirty = true;
			}
		}
	};
	for (const FName Key : Runtime.CachedObservationKeys)
	{
		FCirrovaObservationSample NewSample;
		if (!ReadContext.TryReadObservation(Key, NewSample))
		{
			NewSample = FCirrovaObservationSample();
			NewSample.StableKey = Key;
			NewSample.bValid = false;
		}
		bool bChanged = false;
		if (const FCirrovaObservationSample* Previous = Runtime.SubscribedObservationValues.Find(Key))
		{
			bChanged = !SameSample(*Previous, NewSample);
		}
		else
		{
			bChanged = NewSample.bValid;
		}
		Runtime.SubscribedObservationValues.Add(Key, NewSample);
		if (bChanged)
		{
			if (const TArray<int32>* Subscribers = Runtime.ObservationSubscribers.Find(Key))
			{
				MarkSubscribersDirty(*Subscribers);
			}
		}
	}
	for (const FModuleOutputSubscriptionKey& Key : Runtime.CachedModuleOutputKeys)
	{
		FCirrovaModuleOutputValue NewValue;
		NewValue.Key = Key.Key;
		bool bFound = false;
		if (const TArray<FCirrovaModuleOutputValue>* Values = ModuleOutputValueCache.Find(Key.ModuleStableId))
		{
			for (const FCirrovaModuleOutputValue& Candidate : *Values)
			{
				if (Candidate.Key == Key.Key)
				{
					NewValue = Candidate;
					bFound = true;
					break;
				}
			}
		}
		if (!bFound) { NewValue.bValid = false; }
		bool bChanged = false;
		if (const FCirrovaModuleOutputValue* Previous = Runtime.SubscribedModuleOutputValues.Find(Key))
		{
			bChanged = !SameModuleOutput(*Previous, NewValue);
		}
		else
		{
			bChanged = NewValue.bValid;
		}
		Runtime.SubscribedModuleOutputValues.Add(Key, NewValue);
		if (bChanged)
		{
			if (const TArray<int32>* Subscribers = Runtime.ModuleOutputSubscribers.Find(Key))
			{
				MarkSubscribersDirty(*Subscribers);
			}
		}
	}
	CompleteDispatchPhase(GtRuntimeStats.DispatchSubscriptions);

	// 2) 仅求值脏行为，按声明顺序确定性执行。
	for (const int32 Index : SortedIndices)
	{
		if (!Runtime.Records.IsValidIndex(Index)) { continue; }
		FCirrovaGameplayRecord& Record = Runtime.Records[Index];
		if (Record.State != ECirrovaBehaviorLifecycleState::Active || !Record.bDirty) { continue; }
		Record.bDirty = false;
		++Record.EvaluationCount;
		UCirrovaGameplayBehavior* Instance = GameplayBehaviorInstances.IsValidIndex(Record.Slot)
			? GameplayBehaviorInstances[Record.Slot].Get()
			: nullptr;
		if (!Instance) { continue; }
		FCirrovaGameplayBehaviorContext Context = MakeBehaviorContext(this, Record, DeltaTime);
		Instance->OnEvaluate(Context);
	}
	CompleteDispatchPhase(GtRuntimeStats.DispatchEvaluate);

	// 3) 宿主计时器：到期回调一次；取消/停用后不再触发。
	for (const int32 Index : SortedIndices)
	{
		if (!Runtime.Records.IsValidIndex(Index)) { continue; }
		FCirrovaGameplayRecord& Record = Runtime.Records[Index];
		if (Record.State != ECirrovaBehaviorLifecycleState::Active) { continue; }
		TArray<FName> DueTasks;
		for (int32 TimerIndex = Record.Timers.Num() - 1; TimerIndex >= 0; --TimerIndex)
		{
			FCirrovaGameplayTimerState& Timer = Record.Timers[TimerIndex];
			Timer.Remaining -= DeltaTime;
			if (Timer.Remaining <= 0.0f)
			{
				DueTasks.Add(Timer.TaskId);
				Record.Timers.RemoveAt(TimerIndex);
			}
		}
		for (int32 DueIndex = DueTasks.Num() - 1; DueIndex >= 0; --DueIndex)
		{
			FCirrovaGameplayRecord* Current = FindRecordBySlot(Runtime, Record.Slot);
			if (!Current || Current->State != ECirrovaBehaviorLifecycleState::Active) { break; }
			UCirrovaGameplayBehavior* Instance = GameplayBehaviorInstances.IsValidIndex(Current->Slot)
				? GameplayBehaviorInstances[Current->Slot].Get()
				: nullptr;
			if (!Instance) { continue; }
			FCirrovaGameplayBehaviorContext Context = MakeBehaviorContext(this, *Current, DeltaTime);
			Instance->OnTimer(Context, DueTasks[DueIndex]);
		}
	}
	CompleteDispatchPhase(GtRuntimeStats.DispatchTimers);

	// 4) 事件分发：仅调用订阅该事件键的激活行为；每事件按确定性顺序消费一次。
	int32 EventGuard = 0;
	while (!Runtime.PendingEvents.IsEmpty() && EventGuard < 256)
	{
		const FCirrovaGameplayEvent Event = Runtime.PendingEvents[0];
		Runtime.PendingEvents.RemoveAt(0);
		LastFrameGameplayEvents.Add(Event);
		++EventGuard;
		TArray<FCirrovaGameplayEvent> OneEvent;
		OneEvent.Add(Event);
		if (const TArray<int32>* Subscribers = Runtime.EventSubscribers.Find(Event.Key))
		{
			for (const int32 Index : *Subscribers)
			{
				if (!Runtime.Records.IsValidIndex(Index)) { continue; }
				FCirrovaGameplayRecord& Record = Runtime.Records[Index];
				if (Record.State != ECirrovaBehaviorLifecycleState::Active) { continue; }
				UCirrovaGameplayBehavior* Instance = GameplayBehaviorInstances.IsValidIndex(Record.Slot)
					? GameplayBehaviorInstances[Record.Slot].Get()
					: nullptr;
				if (!Instance) { continue; }
				++Record.EvaluationCount;
				FCirrovaGameplayBehaviorContext Context = MakeBehaviorContext(this, Record, DeltaTime, &OneEvent);
				Instance->OnEvaluate(Context);
			}
		}
	}
	if (EventGuard >= 256)
	{
		FCirrovaGameplayDiagnostic Diagnostic;
		Diagnostic.Code = FName(TEXT("Behavior.EventLimit"));
		Diagnostic.Message = TEXT("单帧玩法事件链超过上限，剩余事件被丢弃。");
		AddGameplayDiagnostic(Diagnostic);
		Runtime.PendingEvents.Reset();
	}
	CompleteDispatchPhase(GtRuntimeStats.DispatchEvents);

	// 5) 控制请求聚合：同频道多个写者按声明顺序确定唯一写入者并诊断。
	{
		TMap<FName, float> Aggregated;
		TMap<FName, FName> Writers;
		for (const int32 Index : SortedIndices)
		{
			if (!Runtime.Records.IsValidIndex(Index)) { continue; }
			const FCirrovaGameplayRecord& Record = Runtime.Records[Index];
			for (const TPair<FName, float>& Entry : Record.ControlRequests)
			{
				if (const FName* ExistingWriter = Writers.Find(Entry.Key))
				{
					if (*ExistingWriter != Record.BehaviorId)
					{
						FCirrovaGameplayDiagnostic Diagnostic;
						Diagnostic.Code = FName(TEXT("Behavior.ControlWriteConflict"));
						Diagnostic.BehaviorId = Record.BehaviorId;
						Diagnostic.ModuleType = Record.ModuleType;
						Diagnostic.ModuleStableId = Record.ModuleStableId;
						Diagnostic.Channel = Entry.Key;
						Diagnostic.Expected = ExistingWriter->ToString();
						Diagnostic.Actual = Record.BehaviorId.ToString();
						Diagnostic.Message = TEXT("多个行为请求同一控制频道，后序写入被拒绝。");
						Diagnostic.SuggestedAction = TEXT("通过 ClaimedResources 明确独占写入权或合并行为。");
						AddGameplayDiagnostic(Diagnostic);
					}
					continue;
				}
				Writers.Add(Entry.Key, Record.BehaviorId);
				Aggregated.Add(Entry.Key, Entry.Value);
			}
		}
		Runtime.ControlRequests = MoveTemp(Aggregated);
	}
	CompleteDispatchPhase(GtRuntimeStats.DispatchControl);

	// 6) 离散动作/项目接口调用：在所有行为回调结束后按声明顺序执行一次。
	{
		for (const int32 Index : SortedIndices)
		{
			if (!Runtime.Records.IsValidIndex(Index)) { continue; }
			FCirrovaGameplayRecord& Record = Runtime.Records[Index];
			if (Record.State != ECirrovaBehaviorLifecycleState::Active) { continue; }
			TArray<FCirrovaGameplayPendingAction> Actions = MoveTemp(Record.PendingActions);
			Record.PendingActions.Reset();
			Runtime.CurrentPendingActions = FMath::Max(0, Runtime.CurrentPendingActions - Actions.Num());
			for (const FCirrovaGameplayPendingAction& Action : Actions)
			{
				switch (Action.Kind)
				{
				case ECirrovaPendingActionKind::DiscreteAction:
					if (GameplayDiscreteActionHandler)
					{
						FCirrovaGameplayDiscreteActionRequest Request;
						Request.ActionKey = Action.Key;
						Request.Value = Action.Numeric;
						Request.SourceBehaviorId = Record.BehaviorId;
						Request.ModuleType = Record.ModuleType;
						Request.ModuleStableId = Record.ModuleStableId;
						Request.RequestId = Action.RequestId;
						GameplayDiscreteActionHandler(Request);
					}
					break;
				case ECirrovaPendingActionKind::RadialDamage:
					if (GameplayDamageHandler)
					{
						FCirrovaGameplayDamageRequest Request;
						Request.Origin = Action.Origin;
						Request.RadiusCm = Action.Radius;
						Request.BaseDamage = Action.Numeric;
						Request.SourceBehaviorId = Record.BehaviorId;
						Request.ModuleType = Record.ModuleType;
						Request.ModuleStableId = Record.ModuleStableId;
						Request.RequestId = Action.RequestId;
						GameplayDamageHandler(Request);
					}
					break;
				case ECirrovaPendingActionKind::RadialImpulse:
					if (GameplayImpulseHandler)
					{
						FCirrovaGameplayImpulseRequest Request;
						Request.Origin = Action.Origin;
						Request.RadiusCm = Action.Radius;
						Request.Strength = Action.Numeric;
						Request.SourceBehaviorId = Record.BehaviorId;
						Request.ModuleType = Record.ModuleType;
						Request.ModuleStableId = Record.ModuleStableId;
						Request.RequestId = Action.RequestId;
						GameplayImpulseHandler(Request);
					}
					break;
				case ECirrovaPendingActionKind::ProjectCall:
					if (GameplayProjectCallHandler)
					{
						FCirrovaGameplayProjectCall Call;
						Call.FunctionKey = Action.Key;
						Call.Payload = Action.Payload;
						Call.SourceBehaviorId = Record.BehaviorId;
						Call.ModuleType = Record.ModuleType;
						Call.ModuleStableId = Record.ModuleStableId;
						Call.RequestId = Action.RequestId;
						if (!GameplayProjectCallHandler(Call))
						{
							FCirrovaGameplayDiagnostic Diagnostic;
							Diagnostic.bError = false;
							Diagnostic.Code = FName(TEXT("Behavior.ProjectCallRejected"));
							Diagnostic.BehaviorId = Record.BehaviorId;
							Diagnostic.ModuleType = Record.ModuleType;
							Diagnostic.ModuleStableId = Record.ModuleStableId;
							Diagnostic.Key = Action.Key;
							Diagnostic.Message = TEXT("项目接口调用返回未处理。");
							AddGameplayDiagnostic(Diagnostic);
						}
					}
					break;
				default:
					break;
				}
			}
		}
	}

	CompleteDispatchPhase(GtRuntimeStats.DispatchActions);
	Runtime.bStepObservationCacheActive = false;
	Runtime.bDispatching = false;
	if (bHasPendingGameplayTemplateUpdate)
	{
		TArray<TObjectPtr<UCirrovaGameplayBehavior>> PendingTemplates = MoveTemp(PendingGameplayBehaviorTemplates);
		bHasPendingGameplayTemplateUpdate = false;
		TArray<UCirrovaGameplayBehavior*> RawTemplates;
		RawTemplates.Reserve(PendingTemplates.Num());
		for (const TObjectPtr<UCirrovaGameplayBehavior>& Entry : PendingTemplates)
		{
			if (IsValid(Entry)) { RawTemplates.Add(Entry.Get()); }
		}
		SetGameplayBehaviorTemplates(RawTemplates);
	}
	if (Runtime.bPendingReset)
	{
		Runtime.bPendingReset = false;
		Runtime.bPendingReleaseAll = false;
		ResetGameplayForRebuild();
	}
	else if (Runtime.bPendingReleaseAll)
	{
		Runtime.bPendingReleaseAll = false;
		ReleaseAllGameplayBehaviors();
	}
	const FGtScratchCapacitySnapshot ScratchAfter = CaptureGtScratchCapacities(Runtime);
	const int32 ChangedContainers = ScratchBefore.CountChangedContainers(ScratchAfter);
	GtRuntimeStats.LastGtStepContainerReallocs = ChangedContainers;
	GtRuntimeStats.PeakGtStepContainerReallocs = FMath::Max(GtRuntimeStats.PeakGtStepContainerReallocs, ChangedContainers);
	GtRuntimeStats.TotalGtContainerReallocs += ChangedContainers;
	++GtRuntimeStats.GtAllocSamples;
	GtRuntimeStats.DispatchGameplayBehaviors.AddMilliseconds((FPlatformTime::Seconds() - DispatchStartTime) * 1000.0);
}

void UCirrovaVehicleComponent::ApplyGameplayControlRequests(FCirrovaControlFrame& Frame) const
{
	if (!GameplayRuntime.IsValid() || GameplayRuntime->ControlRequests.IsEmpty()) { return; }
	for (const TPair<FName, float>& Request : GameplayRuntime->ControlRequests)
	{
		int32 ResolvedGear = 0;
		if (Request.Key == CirrovaInput::Gear())
		{
			ResolvedGear = ClampGearRequest(FMath::RoundToInt(
				FMath::Clamp(Request.Value, -1000000.0f, 1000000.0f)));
		}
		ApplyChannelToFrame(Frame, Request.Key, Request.Value, ResolvedGear);
		// 行为控制请求同步到模块命名触发通道，使启停等指令进入后续步输入快照。
		if (ModuleAssembly)
		{
			const float Level = FMath::IsFinite(Request.Value)
				? FMath::Clamp(Request.Value, 0.0f, 1.0f)
				: 0.0f;
			ModuleAssembly->SetTriggerLevel(Request.Key, Level);
		}
	}
}

void UCirrovaVehicleComponent::ProcessDeferredGameplayRequests()
{
	if (!IsInGameThread() || bEndedPlay || !GameplayRuntime.IsValid()) { return; }
	TArray<FCirrovaModuleGraphDocument> Changes = MoveTemp(GameplayRuntime->PendingGraphChanges);
	GameplayRuntime->PendingGraphChanges.Reset();
	const bool bDestroyRequested = GameplayRuntime->bDestroyRequested;
	GameplayRuntime->bDestroyRequested = false;
	TArray<TObjectPtr<UCirrovaGameplayBehavior>> PendingTemplates;
	const bool bHasPendingTemplates = bHasPendingGameplayTemplateUpdate;
	if (bHasPendingTemplates)
	{
		PendingTemplates = MoveTemp(PendingGameplayBehaviorTemplates);
		bHasPendingGameplayTemplateUpdate = false;
	}
	for (const FCirrovaModuleGraphDocument& Document : Changes)
	{
		if (bDestroyRequested) { break; }
		FString Error;
		if (!TrySetModuleGraph(Document, Error))
		{
			if (GameplayRuntime.IsValid())
			{
				FCirrovaGameplayDiagnostic Diagnostic;
				Diagnostic.Code = FName(TEXT("Behavior.DeferredRequestFailed"));
				Diagnostic.Expected = TEXT("accepted module graph");
				Diagnostic.Actual = Error;
				Diagnostic.Message = TEXT("行为回调请求的模块图变更在安全边界失败。");
				Diagnostic.SuggestedAction = TEXT("检查模块图/修订状态后重试。");
				AddGameplayDiagnostic(Diagnostic);
			}
		}
	}
	if (bHasPendingTemplates && !bDestroyRequested)
	{
		TArray<UCirrovaGameplayBehavior*> RawTemplates;
		for (const TObjectPtr<UCirrovaGameplayBehavior>& Template : PendingTemplates)
		{
			if (IsValid(Template)) { RawTemplates.Add(Template.Get()); }
		}
		SetGameplayBehaviorTemplates(RawTemplates);
	}
	if (bDestroyRequested)
	{
		if (AActor* Owner = GetOwner())
		{
			if (IsValid(Owner) && !Owner->HasAnyFlags(RF_ClassDefaultObject))
			{
				Owner->Destroy();
			}
		}
	}
}
