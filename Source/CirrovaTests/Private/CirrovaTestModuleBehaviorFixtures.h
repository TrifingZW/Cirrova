#pragma once

#include "CoreMinimal.h"
#include "CirrovaGameplayBehavior.h"
#include "CirrovaTestModuleBehaviorFixtures.generated.h"

/** 模块定义/覆盖测试用标记行为：记录生命周期计数，并提供可被 ConfigJson 覆盖的 Tag。 */
UCLASS()
class UT154MarkerBehavior : public UCirrovaGameplayBehavior
{
	GENERATED_BODY()

public:
	UPROPERTY()
	FString Tag = TEXT("default");

	int32 ResolveCount = 0;
	int32 ActivateCount = 0;
	int32 EvaluateCount = 0;
	int32 DeactivateCount = 0;
	int32 ReleaseCount = 0;

	virtual FString GetConfigSignature_Implementation() const override
	{
		return FString::Printf(TEXT("%s|%s"), *Super::GetConfigSignature_Implementation(), *Tag);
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
		(void)Context;
		++EvaluateCount;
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
};

/** 同键 Actor 实例模板替换测试行为。 */
UCLASS()
class UT155ReplacementBehavior : public UCirrovaGameplayBehavior
{
	GENERATED_BODY()

public:
	int32 ActivateCount = 0;
	int32 ReleaseCount = 0;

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
};
