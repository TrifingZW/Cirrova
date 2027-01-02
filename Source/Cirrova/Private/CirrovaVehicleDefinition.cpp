#include "CirrovaVehicleDefinition.h"

#include "UObject/UObjectGlobals.h"

UCirrovaVehicleDefinition::UCirrovaVehicleDefinition()
{
	ModuleGraph = CreateDefaultSubobject<UCirrovaModuleGraph>(TEXT("ModuleGraph"));
}

void UCirrovaVehicleDefinition::PostInitProperties()
{
	Super::PostInitProperties();
	if (!HasAnyFlags(RF_ClassDefaultObject) && !ModuleGraph)
	{
		ModuleGraph = NewObject<UCirrovaModuleGraph>(this, TEXT("ModuleGraph"));
	}
}

void UCirrovaVehicleDefinition::PostLoad()
{
	Super::PostLoad();
	if (!ModuleGraph)
	{
		ModuleGraph = NewObject<UCirrovaModuleGraph>(this, TEXT("ModuleGraph"));
	}
}

UCirrovaModuleGraph* UCirrovaVehicleDefinition::GetModuleGraph() const
{
	if (!ModuleGraph)
	{
		UCirrovaVehicleDefinition* MutableThis = const_cast<UCirrovaVehicleDefinition*>(this);
		MutableThis->ModuleGraph = NewObject<UCirrovaModuleGraph>(MutableThis, TEXT("ModuleGraph"));
	}
	return ModuleGraph.Get();
}
