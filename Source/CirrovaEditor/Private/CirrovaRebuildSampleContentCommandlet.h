#pragma once

#include "CoreMinimal.h"
#include "Commandlets/Commandlet.h"
#include "CirrovaRebuildSampleContentCommandlet.generated.h"

/** 示例内容重建命令：按当前默认四轮模块图重建载具定义资产并修正示例蓝图引用；带 -VerifyOnly 时只校验。 */
UCLASS()
class CIRROVAEDITOR_API UCirrovaRebuildSampleContentCommandlet : public UCommandlet
{
	GENERATED_BODY()

public:
	UCirrovaRebuildSampleContentCommandlet();

	virtual int32 Main(const FString& Params) override;
};
