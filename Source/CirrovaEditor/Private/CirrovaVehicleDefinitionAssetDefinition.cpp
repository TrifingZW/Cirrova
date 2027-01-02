#include "CirrovaVehicleDefinitionAssetDefinition.h"

#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleDefinitionEditor.h"

#define LOCTEXT_NAMESPACE "CirrovaVehicleDefinitionAssetDefinition"

FText UCirrovaVehicleDefinitionAssetDefinition::GetAssetDisplayName() const
{
	return LOCTEXT("AssetDisplayName", "Cirrova 载具");
}

FLinearColor UCirrovaVehicleDefinitionAssetDefinition::GetAssetColor() const
{
	return FLinearColor(0.20f, 0.45f, 0.85f, 1.0f);
}

TSoftClassPtr<UObject> UCirrovaVehicleDefinitionAssetDefinition::GetAssetClass() const
{
	return UCirrovaVehicleDefinition::StaticClass();
}

TConstArrayView<FAssetCategoryPath> UCirrovaVehicleDefinitionAssetDefinition::GetAssetCategories() const
{
	static const FAssetCategoryPath Categories[] = {
		FAssetCategoryPath(LOCTEXT("AssetCategory", "Cirrova"))
	};
	return Categories;
}

FAssetOpenSupport UCirrovaVehicleDefinitionAssetDefinition::GetAssetOpenSupport(
	const FAssetOpenSupportArgs& OpenSupportArgs
) const
{
	return FAssetOpenSupport(
		OpenSupportArgs.OpenMethod,
		OpenSupportArgs.OpenMethod == EAssetOpenMethod::Edit);
}

EAssetCommandResult UCirrovaVehicleDefinitionAssetDefinition::OpenAssets(const FAssetOpenArgs& OpenArgs) const
{
	const EToolkitMode::Type Mode = OpenArgs.GetToolkitMode();
	for (UCirrovaVehicleDefinition* Definition : OpenArgs.LoadObjects<UCirrovaVehicleDefinition>())
	{
		if (!Definition)
		{
			continue;
		}
		TSharedRef<FCirrovaVehicleDefinitionEditor> Editor = MakeShared<FCirrovaVehicleDefinitionEditor>();
		Editor->Initialize(Definition, Mode, OpenArgs.ToolkitHost);
	}
	return EAssetCommandResult::Handled;
}

#undef LOCTEXT_NAMESPACE
