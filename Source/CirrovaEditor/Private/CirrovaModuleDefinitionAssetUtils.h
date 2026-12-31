#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleCatalog.h"

class UCirrovaModuleDefinition;

namespace CirrovaEditor
{
	/** 按 TypeId 查找有效库中的内置模块定义模板。 */
	bool FindBuiltInModuleTemplate(FName TypeId, FCirrovaResolvedModuleDefinition& Out);

	/** 把内置解析定义填充为可独立解析的模块定义覆盖；失败时返回中文错误。 */
	bool ApplyBuiltInModuleTemplate(
		UCirrovaModuleDefinition& Target,
		const FCirrovaResolvedModuleDefinition& BuiltIn,
		FString& OutError
	);
}
