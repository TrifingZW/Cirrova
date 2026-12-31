#pragma once

#include "CoreMinimal.h"
#include "EditorValidatorBase.h"
#include "CirrovaModuleDefinitionValidator.generated.h"

/**
 * 引擎数据校验/Cook 前触发的模块定义资产校验器。
 *
 * 通过 FCirrovaModuleCatalog 解析资产并回报目录/定义校验错误，不复制规则。
 */
UCLASS()
class CIRROVAEDITOR_API UCirrovaModuleDefinitionValidator : public UEditorValidatorBase
{
	GENERATED_BODY()

protected:
	virtual bool CanValidateAsset_Implementation(
		const FAssetData& InAssetData,
		UObject* InObject,
		FDataValidationContext& InContext
	) const override;

	virtual EDataValidationResult ValidateLoadedAsset_Implementation(
		const FAssetData& InAssetData,
		UObject* InAsset,
		FDataValidationContext& InContext
	) override;
};
