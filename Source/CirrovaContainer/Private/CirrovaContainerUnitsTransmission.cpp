#include "CirrovaContainerUnits.h"

#include <algorithm>
#include <cmath>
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

	FGearbox::FGearbox(std::vector<float> InRatios, const float InInertia)
		: Ratios(std::move(InRatios))
		, InertiaValue(std::fmax(InInertia, 0.0f))
	{
	}

	std::vector<FPortDescriptor> FGearbox::PortDescriptors() const
	{
		return {
			MakeDescriptor("gear", EDomain::SignalScalar, EDirection::Input),
			MakeDescriptor("in", EDomain::Rotational1D, EDirection::Input),
			MakeDescriptor("out", EDomain::Rotational1D, EDirection::Output),
		};
	}

	FRotationalCoupling FGearbox::RotationalCoupling(const FUnitContext& Context) const
	{
		size_t Gear = 0;
		const FPortPayload* Payload = Context.Read(GEAR_PORT);
		if (Payload && Payload->Domain == EDomain::SignalScalar)
		{
			const float Value = std::fmax(Payload->Signal, 0.0f);
			if (!std::isfinite(Value)) { return FRotationalCoupling::MakeDisconnected(); }
			const float Rounded = std::round(Value);
			if (Rounded > 0.0f && Rounded <= static_cast<float>(Ratios.size()))
			{
				Gear = static_cast<size_t>(Rounded);
			}
		}

		if (Gear == 0 || Gear > Ratios.size()) { return FRotationalCoupling::MakeDisconnected(); }
		return FRotationalCoupling::MakeRatios({{OUTPUT_PORT, Ratios[Gear - 1]}});
	}

	FClutch::FClutch(const float InMaxTorque, const float InInertia)
		: MaxTorqueValue(std::fmax(InMaxTorque, 0.0f))
		, InertiaValue(std::fmax(InInertia, 0.0f))
	{
	}

	std::vector<FPortDescriptor> FClutch::PortDescriptors() const
	{
		return {
			MakeDescriptor("engage", EDomain::SignalScalar, EDirection::Input),
			MakeDescriptor("in", EDomain::Rotational1D, EDirection::Input),
			MakeDescriptor("out", EDomain::Rotational1D, EDirection::Output),
		};
	}

	FRotationalCoupling FClutch::RotationalCoupling(const FUnitContext&) const
	{
		return FRotationalCoupling::MakeDisconnected();
	}

	float FClutch::Engagement(const FUnitContext& Context) const
	{
		const FPortPayload* Payload = Context.Read(ENGAGE_PORT);
		if (Payload && Payload->Domain == EDomain::SignalScalar)
		{
			return std::clamp(Payload->Signal, 0.0f, 1.0f);
		}
		return 0.0f;
	}

	std::vector<FRotationalConstraint> FClutch::RotationalConstraints(const FUnitContext& Context) const
	{
		const float Value = Engagement(Context);
		if (Value <= 0.0f) { return {}; }
		return {FRotationalConstraint::Friction(INPUT_PORT, OUTPUT_PORT, Value * MaxTorqueValue)};
	}

	FBrake::FBrake(const float InMaxTorque)
		: MaxTorqueValue(std::fmax(InMaxTorque, 0.0f))
	{
	}

	std::vector<FPortDescriptor> FBrake::PortDescriptors() const
	{
		return {
			MakeDescriptor("brake", EDomain::SignalScalar, EDirection::Input),
			MakeDescriptor("shaft", EDomain::Rotational1D, EDirection::Bidirectional, 2),
		};
	}

	float FBrake::Engagement(const FUnitContext& Context) const
	{
		const FPortPayload* Payload = Context.Read(BRAKE_PORT);
		if (Payload && Payload->Domain == EDomain::SignalScalar)
		{
			return std::clamp(Payload->Signal, 0.0f, 1.0f);
		}
		return 0.0f;
	}

	std::vector<FRotationalConstraint> FBrake::RotationalConstraints(const FUnitContext& Context) const
	{
		const float Value = Engagement(Context);
		if (Value <= 0.0f) { return {}; }
		return {FRotationalConstraint::Friction(SHAFT_PORT, std::nullopt, Value * MaxTorqueValue)};
	}
}
