#pragma once

#include "CoreMinimal.h"
#include "AssetTypeActions_Base.h"

class FMenuBuilder;

/** 内容浏览器中 UCirrovaModuleDefinition 的打开/定位动作。 */
class FCirrovaModuleDefinitionAssetTypeActions final : public FAssetTypeActions_Base
{
public:
	virtual FText GetName() const override;
	virtual UClass* GetSupportedClass() const override;
	virtual FColor GetTypeColor() const override;
	virtual uint32 GetCategories() override;
	virtual void GetActions(const TArray<UObject*>& InObjects, FMenuBuilder& MenuBuilder) override;
	virtual void OpenAssetEditor(
		const TArray<UObject*>& InObjects,
		TSharedPtr<IToolkitHost> EditWithinLevelEditor = TSharedPtr<IToolkitHost>()
	) override;
};
