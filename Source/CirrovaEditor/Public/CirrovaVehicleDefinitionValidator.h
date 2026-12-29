#pragma once

#include "CoreMinimal.h"
#include "EditorValidatorBase.h"
#include "CirrovaVehicleDefinitionValidator.generated.h"

/**
 * 引擎数据校验/Cook 前触发的载具定义校验器。
 *
 * 只调用 Runtime 的 CirrovaAuthoring::ValidateDefinitionForCook；不复制规则。
 *
 * 覆盖范围说明：载具定义资产按设计只保存角色/轮/轴/模块图/控制图等规范数据，
 * 不保存行为类路径与软引用；因此自动资产校验实际覆盖 Version/ModuleTypes/ModuleGraph/
 * ControlGraph/Definition/SerializationGuard 以及迁移/禁用标记检查。行为类加载与软引用
 * 检查仅通过显式 ValidateDefinitionForCook 输入的 BehaviorClassPaths/SoftReferences 验证，
 * 不在自动资产校验路径内猜测或伪造引用。
 */
UCLASS()
class CIRROVAEDITOR_API UCirrovaVehicleDefinitionValidator : public UEditorValidatorBase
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
