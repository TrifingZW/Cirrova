#include "CirrovaGameplayBehaviorBlueprintLibrary.h"

bool UCirrovaGameplayBehaviorBlueprintLibrary::TryReadObservation(
	const FCirrovaGameplayBehaviorContext& Context,
	const FName Key,
	FCirrovaObservationSample& OutSample
)
{
	return Context.TryReadObservation(Key, OutSample);
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::TryReadModuleOutput(
	const FCirrovaGameplayBehaviorContext& Context,
	const int64 InModuleStableId,
	const FName Key,
	FCirrovaModuleOutputValue& OutValue
)
{
	return Context.TryReadModuleOutput(InModuleStableId, Key, OutValue);
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::TryGetGameplayFlag(
	const FCirrovaGameplayBehaviorContext& Context,
	const FName Key,
	bool& bOutValue
)
{
	return Context.TryGetGameplayFlag(Key, bOutValue);
}

void UCirrovaGameplayBehaviorBlueprintLibrary::SetGameplayFlag(
	const FCirrovaGameplayBehaviorContext& Context,
	const FName Key,
	const bool bValue
)
{
	Context.SetGameplayFlag(Key, bValue);
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::RequestControl(
	const FCirrovaGameplayBehaviorContext& Context,
	const FName Channel,
	const float Value
)
{
	return Context.RequestControl(Channel, Value);
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::ClearControl(
	const FCirrovaGameplayBehaviorContext& Context,
	const FName Channel
)
{
	return Context.ClearControl(Channel);
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::RequestDiscreteAction(
	const FCirrovaGameplayBehaviorContext& Context,
	const FName ActionKey,
	const int64 RequestId,
	const float Value
)
{
	return Context.RequestDiscreteAction(ActionKey, RequestId, Value);
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::RequestRadialDamage(
	const FCirrovaGameplayBehaviorContext& Context,
	const FVector& Origin,
	const float RadiusCm,
	const float BaseDamage,
	const int64 RequestId
)
{
	return Context.RequestRadialDamage(Origin, RadiusCm, BaseDamage, RequestId);
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::RequestRadialImpulse(
	const FCirrovaGameplayBehaviorContext& Context,
	const FVector& Origin,
	const float RadiusCm,
	const float Strength,
	const int64 RequestId
)
{
	return Context.RequestRadialImpulse(Origin, RadiusCm, Strength, RequestId);
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::CallProject(
	const FCirrovaGameplayBehaviorContext& Context,
	const FName FunctionKey,
	const int64 RequestId,
	const FString& Payload
)
{
	return Context.CallProject(FunctionKey, RequestId, Payload);
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::EmitEvent(
	const FCirrovaGameplayBehaviorContext& Context,
	const FName EventKey,
	const int64 RequestId,
	const float Value
)
{
	return Context.EmitEvent(EventKey, RequestId, Value);
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::ScheduleTimer(
	const FCirrovaGameplayBehaviorContext& Context,
	const FName TaskId,
	const float DelaySeconds
)
{
	return Context.ScheduleTimer(TaskId, DelaySeconds);
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::CancelTimer(
	const FCirrovaGameplayBehaviorContext& Context,
	const FName TaskId
)
{
	return Context.CancelTimer(TaskId);
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::RequestModuleGraphChange(
	const FCirrovaGameplayBehaviorContext& Context,
	const FCirrovaModuleGraphDocument& Document
)
{
	return Context.RequestModuleGraphChange(Document);
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::RequestDestroyActor(
	const FCirrovaGameplayBehaviorContext& Context
)
{
	return Context.RequestDestroyActor();
}

TArray<FCirrovaGameplayEvent> UCirrovaGameplayBehaviorBlueprintLibrary::GetTriggeredEvents(
	const FCirrovaGameplayBehaviorContext& Context
)
{
	return Context.GetTriggeredEvents();
}

bool UCirrovaGameplayBehaviorBlueprintLibrary::TryGetTriggeredEvent(
	const FCirrovaGameplayBehaviorContext& Context,
	const FName EventKey,
	FCirrovaGameplayEvent& OutEvent
)
{
	return Context.TryGetTriggeredEvent(EventKey, OutEvent);
}
