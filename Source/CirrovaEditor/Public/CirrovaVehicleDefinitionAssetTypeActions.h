#pragma once

#include "CoreMinimal.h"
#include "AssetTypeActions_Base.h"

/** 内容浏览器中 UCirrovaVehicleDefinition 的打开/定位动作，打开 Cirrova 编写面板。 */
class FCirrovaVehicleDefinitionAssetTypeActions final : public FAssetTypeActions_Base
{
public:
	virtual FText GetName() const override;
	virtual UClass* GetSupportedClass() const override;
	virtual FColor GetTypeColor() const override;
	virtual uint32 GetCategories() override;
	virtual void OpenAssetEditor(
		const TArray<UObject*>& InObjects,
		TSharedPtr<IToolkitHost> EditWithinLevelEditor = TSharedPtr<IToolkitHost>()
	) override;
};
