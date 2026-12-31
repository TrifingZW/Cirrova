#pragma once

#include "CoreMinimal.h"
#include "Factories/Factory.h"
#include "CirrovaModuleDefinitionFactory.generated.h"

/** 在内容浏览器/编辑器工厂菜单中创建 UCirrovaModuleDefinition 资产。 */
UCLASS()
class CIRROVAEDITOR_API UCirrovaModuleDefinitionFactory : public UFactory
{
	GENERATED_BODY()

public:
	UCirrovaModuleDefinitionFactory();

	virtual UObject* FactoryCreateNew(
		UClass* InClass,
		UObject* InParent,
		FName InName,
		EObjectFlags Flags,
		UObject* Context,
		FFeedbackContext* Warn
	) override;
};
