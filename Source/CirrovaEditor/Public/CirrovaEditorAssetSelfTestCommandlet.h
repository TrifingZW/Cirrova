#pragma once

#include "CoreMinimal.h"
#include "Commandlets/Commandlet.h"
#include "CirrovaEditorAssetSelfTestCommandlet.generated.h"

/**
 * 仅在 Editor 进程运行的无头自测 Commandlet。
 *
 * 验证工厂创建定义资产、写入 Saved/CirrovaTests 隔离挂载点的 .uasset 保存、卸载后重新加载、
 * 规范快照/哈希不漂移，以及 UCirrovaVehicleDefinitionValidator 的 FDataValidationContext 输出。
 * 不写项目 Content，不修改原车资产，不依赖 Runtime 模块。
 */
UCLASS()
class CIRROVAEDITOR_API UCirrovaEditorAssetSelfTestCommandlet : public UCommandlet
{
	GENERATED_BODY()

public:
	UCirrovaEditorAssetSelfTestCommandlet();

	virtual int32 Main(const FString& Params) override;
};
