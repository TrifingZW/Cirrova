#include "CirrovaModuleDefinitionValidator.h"

#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinition.h"
#include "Misc/DataValidation.h"

bool UCirrovaModuleDefinitionValidator::CanValidateAsset_Implementation(
	const FAssetData& InAssetData,
	UObject* InObject,
	FDataValidationContext& InContext
) const
{
	(void)InAssetData;
	(void)InContext;
	return InObject && InObject->IsA<UCirrovaModuleDefinition>();
}

EDataValidationResult UCirrovaModuleDefinitionValidator::ValidateLoadedAsset_Implementation(
	const FAssetData& InAssetData,
	UObject* InAsset,
	FDataValidationContext& InContext
)
{
	(void)InAssetData;
	const UCirrovaModuleDefinition* Definition = Cast<UCirrovaModuleDefinition>(InAsset);
	if (!Definition)
	{
		return EDataValidationResult::NotValidated;
	}

	FCirrovaModuleDefinitionRef Ref;
	Ref.AssetPath = FSoftObjectPath(Definition);
	FCirrovaResolvedModuleDefinition Resolved;
	FString Error;
	if (!FCirrovaModuleCatalog::Get().ResolveEffectiveDefinition(Ref, Definition->TypeId, Resolved, &Error))
	{
		InContext.AddError(FText::FromString(Error.IsEmpty() ? FString(TEXT("模块定义解析失败。")) : Error));
		return EDataValidationResult::Invalid;
	}
	if (Resolved.TypeId != Definition->TypeId)
	{
		InContext.AddError(FText::FromString(FString::Printf(
			TEXT("模块定义解析结果 TypeId 不一致：资产 %s，解析 %s。"),
			*Definition->TypeId.ToString(),
			*Resolved.TypeId.ToString())));
		return EDataValidationResult::Invalid;
	}
	return EDataValidationResult::Valid;
}
