#pragma once

#include "CoreMinimal.h"
#include "CirrovaPresentationBinding.h"
#include "Math/Transform.h"
#include "UObject/Object.h"
#include "CirrovaTestPresentationTargets.generated.h"

class AActor;
class UAudioComponent;
class USceneComponent;

/** 表现绑定测试用自定义目标：记录每次收到的样本、计数与首末时间。 */
UCLASS()
class UCirrovaTestPresentationTarget : public UObject, public ICirrovaPresentationTarget
{
	GENERATED_BODY()

public:
	virtual void OnPresentationSample_Implementation(const FCirrovaPresentationSample& Sample) override;

	// 清空全部记录并复位计数与末样本。
	void ResetSamples();

	// 按绑定名读取最近一次样本；不存在时返回 false 且不写入 Out。
	bool GetSample(FName BindingName, FCirrovaPresentationSample& Out) const;

	// 按绑定名读取最近一次标量值；不存在时返回 Fallback。
	float GetValue(FName BindingName, float Fallback = 0.0f) const;

	// 返回累计接收样本次数（含所有绑定）。
	int32 GetSampleCount() const;

	int32 SampleCount = 0;
	FName LastBindingName;
	FCirrovaPresentationSample LastSample;

	TMap<FName, FCirrovaPresentationSample> SamplesByBinding;
	TMap<FName, float> ValuesByBinding;
	TMap<FName, int32> CountsByBinding;
	TMap<FName, float> FirstSampleTimeByBinding;
	TMap<FName, float> LastSampleTimeByBinding;
};

/** 表现绑定测试夹具构造辅助：在指定 Owner 下创建并注册场景/音频目标，或创建自定义目标。 */
namespace CirrovaTestPresentation
{
	USceneComponent* AddVisualTarget(
		AActor* Owner,
		USceneComponent* Parent,
		FName Name,
		const FTransform& RelativeTransform = FTransform::Identity
	);

	UAudioComponent* AddAudioTarget(AActor* Owner, USceneComponent* Parent, FName Name);

	UCirrovaTestPresentationTarget* AddCustomTarget(AActor* Owner, FName Name);
}
