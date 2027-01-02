#include "CirrovaSimulationKernels.h"
#include "CirrovaSimulationKernelHelpers.h"

#include <string>

namespace CirrovaSimulation
{
	std::vector<FPortDescriptor> FCockpitInputKernel::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("throttle", EDomain::SignalScalar, EDirection::Output),
			Detail::MakePortDescriptor("steering", EDomain::SignalScalar, EDirection::Output),
			Detail::MakePortDescriptor("gear", EDomain::SignalScalar, EDirection::Output),
			Detail::MakePortDescriptor("brake", EDomain::SignalScalar, EDirection::Output),
		};
	}

	FSignalSplitterKernel::FSignalSplitterKernel(const size_t InOutputCount)
		: OutputCount(InOutputCount)
	{
	}

	std::vector<FPortDescriptor> FSignalSplitterKernel::PortDescriptors() const
	{
		std::vector<FPortDescriptor> Descriptors;
		Descriptors.reserve(OutputCount + 1);
		Descriptors.push_back(Detail::MakePortDescriptor("in", EDomain::SignalScalar, EDirection::Input));
		for (size_t Index = 0; Index < OutputCount; ++Index)
		{
			const std::string Name = "out" + std::to_string(Index);
			Descriptors.push_back(Detail::MakePortDescriptor(Name.c_str(), EDomain::SignalScalar, EDirection::Output));
		}
		return Descriptors;
	}

	std::vector<std::pair<size_t, size_t>> FSignalSplitterKernel::SignalRoutes() const
	{
		std::vector<std::pair<size_t, size_t>> Routes;
		Routes.reserve(OutputCount);
		for (size_t Index = 0; Index < OutputCount; ++Index)
		{
			Routes.emplace_back(INPUT_PORT, OutputPort(Index));
		}
		return Routes;
	}

	FModuleKernel::FModuleKernel(std::vector<FPortDescriptor> InPorts)
		: PortValues(std::move(InPorts))
	{
	}

	std::vector<FPortDescriptor> FModuleKernel::PortDescriptors() const
	{
		return PortValues;
	}
}
