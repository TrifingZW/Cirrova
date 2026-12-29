#pragma once

#include "CoreMinimal.h"
#include "Factories/Factory.h"
#include "CirrovaVehicleDefinitionFactory.generated.h"

/** 在内容浏览器/编辑器工厂菜单中创建 UCirrovaVehicleDefinition 资产。 */
UCLASS()
class CIRROVAEDITOR_API UCirrovaVehicleDefinitionFactory : public UFactory
{
	GENERATED_BODY()

public:
	UCirrovaVehicleDefinitionFactory();

	virtual UObject* FactoryCreateNew(
		UClass* InClass,
		UObject* InParent,
		FName InName,
		EObjectFlags Flags,
		UObject* Context,
		FFeedbackContext* Warn
	) override;
};
