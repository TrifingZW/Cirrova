#pragma once

#include "CirrovaSimulationExecution.h"
#include "CirrovaSimulationSimulator.h"

#include <optional>
#include <vector>

namespace CirrovaSimulation
{
	namespace Detail
	{
		/** 推进一步 1D 动力流；OutRows 非空时写入本步全部约束行的持久状态。成功返回 true。 */
		bool Step1D(
			const FTopology& Topology,
			const FCompiledVehicle& Compiled,
			FPortPayloads& Payloads,
			float DeltaTime,
			bool bImplicitIslandSolve = false,
			std::vector<FCirrovaSolverPersistentRow>* OutRows = nullptr
		);

		/** 按当前拓扑/载荷确定性地枚举全部约束行稳定键（固定顺序，不修改任何状态）。 */
		void CollectSolverRowKeys(
			const FTopology& Topology,
			const FCompiledVehicle& Compiled,
			const FPortPayloads& Payloads,
			std::vector<uint32_t>& OutKeys
		);

		std::optional<float> PortEffectiveInertia(
			const FTopology& Topology,
			const FCompiledVehicle& Compiled,
			const FPortPayloads& Payloads,
			FPortId Port
		);
	}
}
