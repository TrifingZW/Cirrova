#pragma once

#include "CoreMinimal.h"

class UCirrovaVehicleDefinition;

namespace CirrovaEditor
{
	/** 显式保存已打开定义资产所在包；不修改资产规范数据，保存失败恢复原脏标记。 */
	bool SaveOpenedDefinitionExplicit(UCirrovaVehicleDefinition* Definition, FString& OutError);
}
