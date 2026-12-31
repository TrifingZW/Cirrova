#pragma once

#include "CoreMinimal.h"
#include "CirrovaPresentationHandler.h"
#include "CirrovaTestPresentationHandlerFixtures.generated.h"

class UCirrovaVehicleComponent;

/** 表现处理器测试夹具：记录生命周期计数与最近一次上下文内容。 */
UCLASS()
class UTestPresentationHandlerFixture : public UCirrovaPresentationHandler
{
	GENERATED_BODY()

public:
	int32 ResolveCount = 0;
	int32 EvaluateCount = 0;
	int32 ReleaseCount = 0;
	float LastDeltaTime = 0.0f;
	int64 LastModuleStableId = 0;
	FName LastModuleType = NAME_None;
	bool bLastPresentationEnabled = false;
	bool bLastResimulating = true;
	TObjectPtr<UCirrovaVehicleComponent> LastVehicle = nullptr;

	virtual FString GetConfigSignature() const override
	{
		return TEXT("TestPresentationHandlerFixture");
	}

	virtual void OnResolve_Implementation(const FCirrovaPresentationHandlerContext& Context) override
	{
		++ResolveCount;
		RecordContext(Context);
	}

	virtual void OnEvaluate_Implementation(const FCirrovaPresentationHandlerContext& Context) override
	{
		++EvaluateCount;
		RecordContext(Context);
	}

	virtual void OnRelease_Implementation(const FCirrovaPresentationHandlerContext& Context) override
	{
		++ReleaseCount;
		RecordContext(Context);
	}

private:
	void RecordContext(const FCirrovaPresentationHandlerContext& Context)
	{
		LastDeltaTime = Context.DeltaTime;
		LastModuleStableId = Context.ModuleStableId;
		LastModuleType = Context.ModuleType;
		bLastPresentationEnabled = Context.bPresentationEnabled;
		bLastResimulating = Context.bResimulating;
		LastVehicle = Context.Vehicle;
	}
};
