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
	// 定义资产不保存行为类/软引用；自动校验不猜测路径，显式空输入仅检查可自动发现的规范数据类别。
	const TArray<FString> NoBehaviorClassPaths;
	const TArray<FSoftObjectPath> NoSoftReferences;
	const CirrovaAuthoring::FCirrovaPreCookReport Report =
		CirrovaAuthoring::ValidateDefinitionForCook(Definition, NoBehaviorClassPaths, NoSoftReferences);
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
	return Report.bPassed ? EDataValidationResult::Valid : EDataValidationResult::Invalid;
}
