#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleCatalog.h"

/** 内置模块默认展示与分类表；不依赖 .uasset 存在。 */
namespace CirrovaBuiltInModuleDefaults
{
	bool IsBuiltInType(FName TypeId);
	void GetBuiltInTypes(TArray<FName>& OutTypes);
	/** 填充显示名/分类/描述；TypeId 不识别时不修改 InOut。 */
	void ApplyBuiltInDefaults(FName TypeId, FCirrovaResolvedModuleDefinition& InOut);
	/** 构造拓扑模块的内置有效定义（Chassis/Engine/Motor/Driveshaft/Clutch/Gearbox/Axle/Differential/PtoTap/Wheel）；非拓扑类型返回 false。 */
	bool TryBuildBuiltInDefinition(FName TypeId, FCirrovaResolvedModuleDefinition& Out);
}
