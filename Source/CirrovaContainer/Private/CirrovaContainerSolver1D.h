#pragma once

#include "CirrovaContainerCompiler.h"

#include <optional>

namespace CirrovaContainer
{
	namespace Detail
	{
		void Step1D(const FGraph& Graph, const FCompiledVehicle& Compiled, FPortPayloads& Payloads, float DeltaTime);

		std::optional<float> PortEffectiveInertia(
			const FGraph& Graph,
			const FCompiledVehicle& Compiled,
			const FPortPayloads& Payloads,
			FPortId Port
		);
	}
}
