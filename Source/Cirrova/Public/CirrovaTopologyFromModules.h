#pragma once

#include "CoreMinimal.h"
#include "CirrovaVehicleTopology.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleCatalog.h"

namespace CirrovaTopologyFromModules
{
	struct FCirrovaModularTopologyInput
	{
		const FCirrovaModuleGraphDocument* Document = nullptr;
		const TArray<FCirrovaResolvedModuleDefinition>* ResolvedDefinitions = nullptr; // 按 TypeId 查找，可不与 Document.Modules 等长
	};

	/** 将模块图编译为拓扑规格；失败返回 false 并填充 OutDiagnostics（含错误码/消息）。 */
	CIRROVA_API bool BuildTopologySpec(
		const FCirrovaModularTopologyInput& Input,
		FCirrovaVehicleTopologySpec& OutSpec,
		TArray<FCirrovaTopologyDiagnostic>& OutDiagnostics);
}
