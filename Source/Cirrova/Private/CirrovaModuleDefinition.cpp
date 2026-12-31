#include "CirrovaModuleDefinition.h"

namespace CirrovaModuleDefinitionConvert
{
	static_assert(
		static_cast<int32>(ECirrovaModulePortDomain::Rotational1D) == static_cast<int32>(CirrovaContainer::EDomain::Rotational1D)
		&& static_cast<int32>(ECirrovaModulePortDomain::Spatial6DoF) == static_cast<int32>(CirrovaContainer::EDomain::Spatial6DoF)
		&& static_cast<int32>(ECirrovaModulePortDomain::SignalScalar) == static_cast<int32>(CirrovaContainer::EDomain::SignalScalar),
		"ECirrovaModulePortDomain 必须与 CirrovaContainer::EDomain 值一致。"
	);

	static_assert(
		static_cast<int32>(ECirrovaModulePortDirection::Input) == static_cast<int32>(CirrovaContainer::EDirection::Input)
		&& static_cast<int32>(ECirrovaModulePortDirection::Output) == static_cast<int32>(CirrovaContainer::EDirection::Output)
		&& static_cast<int32>(ECirrovaModulePortDirection::Bidirectional) == static_cast<int32>(CirrovaContainer::EDirection::Bidirectional),
		"ECirrovaModulePortDirection 必须与 CirrovaContainer::EDirection 值一致。"
	);

	static_assert(
		static_cast<int32>(ECirrovaModuleExecutionClass::Signal) == static_cast<int32>(CirrovaContainer::EExecutionClass::Signal)
		&& static_cast<int32>(ECirrovaModuleExecutionClass::Drivetrain1D) == static_cast<int32>(CirrovaContainer::EExecutionClass::Drivetrain1D)
		&& static_cast<int32>(ECirrovaModuleExecutionClass::SpatialJoint) == static_cast<int32>(CirrovaContainer::EExecutionClass::SpatialJoint)
		&& static_cast<int32>(ECirrovaModuleExecutionClass::Effector) == static_cast<int32>(CirrovaContainer::EExecutionClass::Effector)
		&& static_cast<int32>(ECirrovaModuleExecutionClass::Constraint) == static_cast<int32>(CirrovaContainer::EExecutionClass::Constraint)
		&& static_cast<int32>(ECirrovaModuleExecutionClass::Substance) == static_cast<int32>(CirrovaContainer::EExecutionClass::Substance)
		&& static_cast<int32>(ECirrovaModuleExecutionClass::Presentation) == static_cast<int32>(CirrovaContainer::EExecutionClass::Presentation)
		&& static_cast<int32>(ECirrovaModuleExecutionClass::Composite) == static_cast<int32>(CirrovaContainer::EExecutionClass::Composite),
		"ECirrovaModuleExecutionClass 必须与 CirrovaContainer::EExecutionClass 值一致。"
	);

	static_assert(
		static_cast<int32>(ECirrovaModuleSamplePhase::PreSolveInput) == static_cast<int32>(ECirrovaSamplePhase::PreSolveInput)
		&& static_cast<int32>(ECirrovaModuleSamplePhase::PostSolveResult) == static_cast<int32>(ECirrovaSamplePhase::PostSolveResult)
		&& static_cast<int32>(ECirrovaModuleSamplePhase::PresentationInterpolated) == static_cast<int32>(ECirrovaSamplePhase::PresentationInterpolated),
		"ECirrovaModuleSamplePhase 必须与 ECirrovaSamplePhase 值一致。"
	);

	static_assert(
		static_cast<int32>(ECirrovaModuleOutputUnit::None) == static_cast<int32>(ECirrovaOutputUnit::None)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::Radians) == static_cast<int32>(ECirrovaOutputUnit::Radians)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::RadiansPerSecond) == static_cast<int32>(ECirrovaOutputUnit::RadiansPerSecond)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::Degrees) == static_cast<int32>(ECirrovaOutputUnit::Degrees)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::DegreesPerSecond) == static_cast<int32>(ECirrovaOutputUnit::DegreesPerSecond)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::Meters) == static_cast<int32>(ECirrovaOutputUnit::Meters)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::MetersPerSecond) == static_cast<int32>(ECirrovaOutputUnit::MetersPerSecond)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::Newtons) == static_cast<int32>(ECirrovaOutputUnit::Newtons)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::NewtonMeters) == static_cast<int32>(ECirrovaOutputUnit::NewtonMeters)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::Bool) == static_cast<int32>(ECirrovaOutputUnit::Bool)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::Pascals) == static_cast<int32>(ECirrovaOutputUnit::Pascals)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::CubicMeters) == static_cast<int32>(ECirrovaOutputUnit::CubicMeters)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::Liters) == static_cast<int32>(ECirrovaOutputUnit::Liters)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::CubicMetersPerSecond) == static_cast<int32>(ECirrovaOutputUnit::CubicMetersPerSecond)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::LitersPerSecond) == static_cast<int32>(ECirrovaOutputUnit::LitersPerSecond)
		&& static_cast<int32>(ECirrovaModuleOutputUnit::Watts) == static_cast<int32>(ECirrovaOutputUnit::Watts),
		"ECirrovaModuleOutputUnit 必须与 ECirrovaOutputUnit 值一致。"
	);

	CirrovaContainer::EDomain ToCorePortDomain(const ECirrovaModulePortDomain Value)
	{
		return static_cast<CirrovaContainer::EDomain>(static_cast<uint8>(Value));
	}

	CirrovaContainer::EDirection ToCorePortDirection(const ECirrovaModulePortDirection Value)
	{
		return static_cast<CirrovaContainer::EDirection>(static_cast<uint8>(Value));
	}

	CirrovaContainer::EExecutionClass ToCoreExecutionClass(const ECirrovaModuleExecutionClass Value)
	{
		return static_cast<CirrovaContainer::EExecutionClass>(static_cast<uint8>(Value));
	}

	ECirrovaSamplePhase ToCoreSamplePhase(const ECirrovaModuleSamplePhase Value)
	{
		return static_cast<ECirrovaSamplePhase>(static_cast<uint8>(Value));
	}

	ECirrovaOutputUnit ToCoreOutputUnit(const ECirrovaModuleOutputUnit Value)
	{
		return static_cast<ECirrovaOutputUnit>(static_cast<uint8>(Value));
	}

	CirrovaContainer::EDomain ToCore(const ECirrovaModulePortDomain Value)
	{
		return ToCorePortDomain(Value);
	}

	CirrovaContainer::EDirection ToCore(const ECirrovaModulePortDirection Value)
	{
		return ToCorePortDirection(Value);
	}

	CirrovaContainer::EExecutionClass ToCore(const ECirrovaModuleExecutionClass Value)
	{
		return ToCoreExecutionClass(Value);
	}

	ECirrovaSamplePhase ToCore(const ECirrovaModuleSamplePhase Value)
	{
		return ToCoreSamplePhase(Value);
	}

	ECirrovaOutputUnit ToCore(const ECirrovaModuleOutputUnit Value)
	{
		return ToCoreOutputUnit(Value);
	}
}
