#include "CirrovaContainerUnits.h"

#include <string>

namespace CirrovaContainer
{
	namespace
	{
		FPortDescriptor MakeDescriptor(
			const char* Name,
			const EDomain Domain,
			const EDirection Direction,
			const uint32_t MaxConnections = 1
		)
		{
			FPortDescriptor Descriptor;
			Descriptor.Name = Name;
			Descriptor.Domain = Domain;
			Descriptor.Direction = Direction;
			Descriptor.MaxConnections = MaxConnections;
			return Descriptor;
		}
	}

	std::vector<FPortDescriptor> FCockpitInput::PortDescriptors() const
	{
		return {
			MakeDescriptor("throttle", EDomain::SignalScalar, EDirection::Output),
			MakeDescriptor("steering", EDomain::SignalScalar, EDirection::Output),
			MakeDescriptor("gear", EDomain::SignalScalar, EDirection::Output),
			MakeDescriptor("brake", EDomain::SignalScalar, EDirection::Output),
		};
	}

	FSignalSplitter::FSignalSplitter(const size_t InOutputCount)
		: OutputCount(InOutputCount)
	{
	}

	std::vector<FPortDescriptor> FSignalSplitter::PortDescriptors() const
	{
		std::vector<FPortDescriptor> Descriptors;
		Descriptors.reserve(OutputCount + 1);
		Descriptors.push_back(MakeDescriptor("in", EDomain::SignalScalar, EDirection::Input));
		for (size_t Index = 0; Index < OutputCount; ++Index)
		{
			const std::string Name = "out" + std::to_string(Index);
			Descriptors.push_back(MakeDescriptor(Name.c_str(), EDomain::SignalScalar, EDirection::Output));
		}
		return Descriptors;
	}

	std::vector<std::pair<size_t, size_t>> FSignalSplitter::SignalRoutes() const
	{
		std::vector<std::pair<size_t, size_t>> Routes;
		Routes.reserve(OutputCount);
		for (size_t Index = 0; Index < OutputCount; ++Index)
		{
			Routes.emplace_back(INPUT_PORT, OutputPort(Index));
		}
		return Routes;
	}
}
