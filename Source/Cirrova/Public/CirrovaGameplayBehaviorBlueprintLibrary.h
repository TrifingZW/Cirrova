#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "CirrovaGameplayBehavior.h"
#include "CirrovaGameplayBehaviorBlueprintLibrary.generated.h"

/** 玩法行为上下文能力的蓝图函数库：将 const 上下文操作暴露给蓝图行为子类。 */
UCLASS()
class CIRROVA_API UCirrovaGameplayBehaviorBlueprintLibrary : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()

public:
	UFUNCTION(BlueprintPure, Category = "Cirrova|Behavior")
	static bool TryReadObservation(
		const FCirrovaGameplayBehaviorContext& Context,
		FName Key,
		FCirrovaObservationSample& OutSample
	);

	UFUNCTION(BlueprintPure, Category = "Cirrova|Behavior")
	static bool TryReadModuleOutput(
		const FCirrovaGameplayBehaviorContext& Context,
		int64 InModuleStableId,
		FName Key,
		FCirrovaModuleOutputValue& OutValue
	);

	UFUNCTION(BlueprintPure, Category = "Cirrova|Behavior")
	static bool TryGetGameplayFlag(
		const FCirrovaGameplayBehaviorContext& Context,
		FName Key,
		bool& bOutValue
	);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Behavior")
	static void SetGameplayFlag(const FCirrovaGameplayBehaviorContext& Context, FName Key, bool bValue);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Behavior")
	static bool RequestControl(const FCirrovaGameplayBehaviorContext& Context, FName Channel, float Value);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Behavior")
	static bool ClearControl(const FCirrovaGameplayBehaviorContext& Context, FName Channel);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Behavior")
	static bool RequestDiscreteAction(
		const FCirrovaGameplayBehaviorContext& Context,
		FName ActionKey,
		int64 RequestId,
		float Value
	);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Behavior")
	static bool RequestRadialDamage(
		const FCirrovaGameplayBehaviorContext& Context,
		const FVector& Origin,
		float RadiusCm,
		float BaseDamage,
		int64 RequestId
	);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Behavior")
	static bool RequestRadialImpulse(
		const FCirrovaGameplayBehaviorContext& Context,
		const FVector& Origin,
		float RadiusCm,
		float Strength,
		int64 RequestId
	);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Behavior")
	static bool CallProject(
		const FCirrovaGameplayBehaviorContext& Context,
		FName FunctionKey,
		int64 RequestId,
		const FString& Payload
	);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Behavior")
	static bool EmitEvent(
		const FCirrovaGameplayBehaviorContext& Context,
		FName EventKey,
		int64 RequestId,
		float Value
	);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Behavior")
	static bool ScheduleTimer(const FCirrovaGameplayBehaviorContext& Context, FName TaskId, float DelaySeconds);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Behavior")
	static bool CancelTimer(const FCirrovaGameplayBehaviorContext& Context, FName TaskId);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Behavior")
	static bool RequestModuleGraphChange(
		const FCirrovaGameplayBehaviorContext& Context,
		const FCirrovaModuleGraphDocument& Document
	);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Behavior")
	static bool RequestDestroyActor(const FCirrovaGameplayBehaviorContext& Context);

	UFUNCTION(BlueprintPure, Category = "Cirrova|Behavior")
	static TArray<FCirrovaGameplayEvent> GetTriggeredEvents(const FCirrovaGameplayBehaviorContext& Context);

	UFUNCTION(BlueprintPure, Category = "Cirrova|Behavior")
	static bool TryGetTriggeredEvent(
		const FCirrovaGameplayBehaviorContext& Context,
		FName EventKey,
		FCirrovaGameplayEvent& OutEvent
	);
};
