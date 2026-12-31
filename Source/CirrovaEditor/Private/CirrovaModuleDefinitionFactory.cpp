#include "CirrovaModuleDefinitionFactory.h"

#include "CirrovaModuleDefinition.h"

UCirrovaModuleDefinitionFactory::UCirrovaModuleDefinitionFactory()
{
	SupportedClass = UCirrovaModuleDefinition::StaticClass();
	bCreateNew = true;
	bEditAfterNew = true;
	bEditorImport = false;
	bText = false;
}

UObject* UCirrovaModuleDefinitionFactory::FactoryCreateNew(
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
	UCirrovaModuleDefinition* Definition = NewObject<UCirrovaModuleDefinition>(InParent, ClassToUse, InName, Flags);
	if (!Definition)
	{
		return nullptr;
	}

	Definition->TypeId = InName;
	Definition->DisplayName = FText::FromName(InName);
	Definition->Category = ECirrovaModuleCategory::Other;
	Definition->SchemaVersion = 1;
	uint64 GraphTypeId = 1000000ULL + (static_cast<uint64>(GetTypeHash(InName)) & 0x3FFFFFFFULL);
	if (GraphTypeId == 0)
	{
		GraphTypeId = 1000001ULL;
	}
	Definition->GraphTypeId = GraphTypeId;
	return Definition;
}
