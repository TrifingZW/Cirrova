#include "CirrovaVehicleDefinitionAssetTypeActions.h"

#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleDefinitionEditor.h"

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
	for (UObject* Object : InObjects)
	{
		UCirrovaVehicleDefinition* Definition = Cast<UCirrovaVehicleDefinition>(Object);
		if (!Definition)
		{
			continue;
		}
		TSharedRef<FCirrovaVehicleDefinitionEditor> Editor = MakeShared<FCirrovaVehicleDefinitionEditor>();
		const EToolkitMode::Type Mode = EditWithinLevelEditor.IsValid()
			? EToolkitMode::WorldCentric
			: EToolkitMode::Standalone;
		Editor->Initialize(Definition, Mode, EditWithinLevelEditor);
	}
}

#undef LOCTEXT_NAMESPACE
