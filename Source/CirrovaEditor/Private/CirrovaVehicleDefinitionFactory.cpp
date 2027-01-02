#include "CirrovaVehicleDefinitionFactory.h"

#include "CirrovaInputContract.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaVehicleDefinition.h"

UCirrovaVehicleDefinitionFactory::UCirrovaVehicleDefinitionFactory()
{
	SupportedClass = UCirrovaVehicleDefinition::StaticClass();
	bCreateNew = true;
	bEditAfterNew = true;
	bEditorImport = false;
	bText = false;
}

UObject* UCirrovaVehicleDefinitionFactory::FactoryCreateNew(
	UClass* InClass,
	UObject* InParent,
	FName InName,
	EObjectFlags Flags,
	UObject* Context,
	FFeedbackContext* Warn
)
{
	(void)Context;
	(void)Warn;
	UClass* ClassToUse = InClass ? InClass : SupportedClass.Get();
	UCirrovaVehicleDefinition* Definition = NewObject<UCirrovaVehicleDefinition>(InParent, ClassToUse, InName, Flags);
	if (!Definition)
	{
		return nullptr;
	}

	if (UCirrovaModuleGraph* Graph = Definition->GetModuleGraph())
	{
		Graph->Clear();
	}
	Definition->InputContract = CirrovaInputContract::BuildDefaultContract();
	return Definition;
}
