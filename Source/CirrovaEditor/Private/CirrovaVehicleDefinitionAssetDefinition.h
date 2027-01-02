#pragma once

#include "CoreMinimal.h"
#include "AssetDefinitionDefault.h"
#include "CirrovaVehicleDefinitionAssetDefinition.generated.h"

/** 内容浏览器中的 Cirrova 载具资产定义：打开载具定义编辑器。 */
UCLASS()
class UCirrovaVehicleDefinitionAssetDefinition : public UAssetDefinitionDefault
{
	GENERATED_BODY()

public:
	virtual FText GetAssetDisplayName() const override;
	virtual FLinearColor GetAssetColor() const override;
	virtual TSoftClassPtr<UObject> GetAssetClass() const override;
	virtual TConstArrayView<FAssetCategoryPath> GetAssetCategories() const override;
	virtual FAssetOpenSupport GetAssetOpenSupport(const FAssetOpenSupportArgs& OpenSupportArgs) const override;
	virtual EAssetCommandResult OpenAssets(const FAssetOpenArgs& OpenArgs) const override;
};
