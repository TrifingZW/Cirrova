#include "CirrovaContainerUnits.h"

namespace CirrovaContainer
{
	FExternalModule::FExternalModule(const uint64_t InModuleType, std::vector<FPortDescriptor> InPorts)
		: FExternalModule(WithMetadata(InModuleType, 0, EExecutionClass::Effector, std::move(InPorts)))
	{
	}

	FExternalModule FExternalModule::WithMetadata(
		const uint64_t InModuleType,
		const uint64_t InStableId,
		const EExecutionClass InExecutionClass,
		std::vector<FPortDescriptor> InPorts
	)
	{
		return WithMetadataAndModes(InModuleType, InStableId, InExecutionClass, std::move(InPorts), {});
	}

	FExternalModule FExternalModule::WithMetadataAndModes(
		const uint64_t InModuleType,
		const uint64_t InStableId,
		const EExecutionClass InExecutionClass,
		std::vector<FPortDescriptor> InPorts,
		std::vector<FExecutionModeDesc> InModes
	)
	{
		FExternalModule Module;
		Module.ModuleTypeValue = InModuleType;
		Module.StableIdValue = InStableId;
		Module.ExecutionClassValue = InExecutionClass;
		Module.PortValues = std::move(InPorts);
		Module.ModeValues = std::move(InModes);
		return Module;
	}

	std::vector<FPortDescriptor> FExternalModule::PortDescriptors() const
	{
		return PortValues;
	}

	std::optional<FModuleMetadata> FExternalModule::ModuleMetadata() const
	{
		FModuleMetadata Metadata;
		Metadata.ModuleType = ModuleTypeValue;
		Metadata.StableId = StableIdValue;
		Metadata.ExecutionClass = ExecutionClassValue;
		return Metadata;
	}

	std::vector<FExecutionModeDesc> FExternalModule::ModuleModes() const
	{
		return ModeValues;
	}
}
