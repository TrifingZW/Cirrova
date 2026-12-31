#pragma once

#include "CoreMinimal.h"
#include "UObject/Object.h"

#include "CirrovaPresentationHandler.generated.h"

class AActor;
class UCirrovaVehicleComponent;

/** 表现处理器上下文：GT 表现层传给处理器的只读快照。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaPresentationHandlerContext
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Presentation")
	UCirrovaVehicleComponent* Vehicle = nullptr;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Presentation")
	AActor* Owner = nullptr;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Presentation")
	int64 ModuleStableId = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Presentation")
	FName ModuleType;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Presentation")
	float DeltaTime = 0.0f;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Presentation")
	int32 VehicleGeneration = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Presentation")
	bool bPresentationEnabled = true;

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova|Presentation")
	bool bResimulating = false;
};

/** 可选 GT 表现处理器基类：规则无法表达时的模块级表现扩展点，仅由游戏线程驱动。 */
UCLASS(BlueprintType, Blueprintable, Abstract)
class CIRROVA_API UCirrovaPresentationHandler : public UObject
{
	GENERATED_BODY()

public:
	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Cirrova|Presentation")
	void OnResolve(const FCirrovaPresentationHandlerContext& Context);

	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Cirrova|Presentation")
	void OnEvaluate(const FCirrovaPresentationHandlerContext& Context);

	UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Cirrova|Presentation")
	void OnRelease(const FCirrovaPresentationHandlerContext& Context);

	/** 配置签名：类路径与签名都未变化时复用已有实例。 */
	virtual FString GetConfigSignature() const;
};
