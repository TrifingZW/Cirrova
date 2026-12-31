#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleParameterValue.h"
#include "CirrovaModuleConfig.generated.h"

/**
 * 组合体上的一个模块实例配置。
 *
 * TypeId 决定模块类型；ExecutorId 指定原生执行器（为空时回退 TypeId）；
 * LocalTransform 是模块相对底盘本地系的安装位姿；Parameters 是类型化参数值。
 * 注册表按模块类型参数 schema 校验参数并补齐缺失默认值。
 */
USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaModuleConfig
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Module")
	FName TypeId = NAME_None;

	/** 原生执行器 ID；为空时按 TypeId 查找。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Module")
	FName ExecutorId = NAME_None;

	/** 组合体内的实例标识。0 表示不持久化；非零值须为正且唯一。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Module", meta = (ClampMin = "0"))
	int64 StableId = 0;


	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Module")
	bool bEnabled = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Module")
	FTransform LocalTransform = FTransform::Identity;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Module")
	TMap<FName, FCirrovaParameterValue> Parameters;

	/** 读取数值参数；缺失、非数值类型或非有限值时返回默认值。 */
	float GetParameter(const FName Key, const float Default) const
	{
		const FCirrovaParameterValue* Value = Parameters.Find(Key);
		if (!Value)
		{
			return Default;
		}
		const float Numeric = Value->GetNumeric(Default);
		return FMath::IsFinite(Numeric) ? Numeric : Default;
	}

	/** 查询类型化参数；缺失返回空。 */
	const FCirrovaParameterValue* FindParameter(const FName Key) const
	{
		return Parameters.Find(Key);
	}
};
