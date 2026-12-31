#include "CirrovaVehicleDefinitionValidator.h"

#include "CirrovaAuthoring.h"
#include "CirrovaVehicleDefinition.h"
#include "Misc/DataValidation.h"

bool UCirrovaVehicleDefinitionValidator::CanValidateAsset_Implementation(
	const FAssetData& InAssetData,
	UObject* InObject,
	FDataValidationContext& InContext
) const
{
	(void)InAssetData;
	(void)InContext;
	return InObject && InObject->IsA<UCirrovaVehicleDefinition>();
}

EDataValidationResult UCirrovaVehicleDefinitionValidator::ValidateLoadedAsset_Implementation(
	const FAssetData& InAssetData,
	UObject* InAsset,
	FDataValidationContext& InContext
)
{
	(void)InAssetData;
	const UCirrovaVehicleDefinition* Definition = Cast<UCirrovaVehicleDefinition>(InAsset);
	if (!Definition)
	{
		return EDataValidationResult::NotValidated;
	}
	const CirrovaAuthoring::FCirrovaPreCookReport Report =
		CirrovaAuthoring::ValidateDefinitionForCook(Definition);
	for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Report.Diagnostics)
	{
		const FText Text = FText::FromString(Diagnostic.ToText());
		if (Diagnostic.IsError())
		{
			InContext.AddError(Text);
		}
		else if (Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Warning)
		{
			InContext.AddWarning(Text);
		}
	}
	return Report.HasErrors() ? EDataValidationResult::Invalid : EDataValidationResult::Valid;
}
