#include "CirrovaVehicleDefinitionAssetTypeActions.h"

#include "CirrovaEditorModule.h"
#include "CirrovaVehicleDefinition.h"

#define LOCTEXT_NAMESPACE "CirrovaVehicleDefinitionAssetTypeActions"

FText FCirrovaVehicleDefinitionAssetTypeActions::GetName() const
{
	return LOCTEXT("AssetTypeName", "Cirrova 载具定义");
}

UClass* FCirrovaVehicleDefinitionAssetTypeActions::GetSupportedClass() const
{
	return UCirrovaVehicleDefinition::StaticClass();
}

FColor FCirrovaVehicleDefinitionAssetTypeActions::GetTypeColor() const
{
	return FColor(80, 140, 220);
}

uint32 FCirrovaVehicleDefinitionAssetTypeActions::GetCategories()
{
	return EAssetTypeCategories::Misc;
}

void FCirrovaVehicleDefinitionAssetTypeActions::OpenAssetEditor(
	const TArray<UObject*>& InObjects,
	TSharedPtr<IToolkitHost> EditWithinLevelEditor
)
{
	(void)EditWithinLevelEditor;
	for (UObject* Object : InObjects)
	{
		if (UCirrovaVehicleDefinition* Definition = Cast<UCirrovaVehicleDefinition>(Object))
		{
			FCirrovaEditorModule::OpenDefinitionEditor(Definition);
		}
	}
}

#undef LOCTEXT_NAMESPACE
