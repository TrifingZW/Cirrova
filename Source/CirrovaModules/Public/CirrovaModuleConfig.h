#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleConfig.generated.h"

/**
 * 组合体上的一个模块实例配置。
 *
 * TypeId 决定模块类型；LocalTransform 是模块相对底盘本地系的安装位姿；
 * Parameters 是类型自定义的数值参数。注册表按模块类型参数 schema 校验数值并补齐缺失默认值；
 * 未声明 schema 的旧注册保持宽松校验。
 */
USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaModuleConfig
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Module")
	FName TypeId = NAME_None;

	/** 组合体内的实例标识。0 表示不持久化；非零值须为正且唯一。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Module", meta = (ClampMin = "0"))
	int64 StableId = 0;

	/** 同名通道共享一个信号源；None 为当前模块创建独立输入。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Module")
	FName TriggerChannel = NAME_None;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Module")
	bool bEnabled = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Module")
	FTransform LocalTransform = FTransform::Identity;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Module")
	TMap<FName, float> Parameters;

	/** 读取数值参数；缺失或非有限值时返回默认值。 */
	float GetParameter(const FName Key, const float Default) const
	{
		const float* Value = Parameters.Find(Key);
		return Value && FMath::IsFinite(*Value) ? *Value : Default;
	}
};
