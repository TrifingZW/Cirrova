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

	FChassis::FChassis(std::vector<FFrame> InMounts)
		: Mounts(std::move(InMounts))
	{
	}

	std::vector<FPortDescriptor> FChassis::PortDescriptors() const
	{
		std::vector<FPortDescriptor> Descriptors;
		Descriptors.reserve(Mounts.size());
		for (size_t Index = 0; Index < Mounts.size(); ++Index)
		{
			const std::string Name = "mount" + std::to_string(Index);
			Descriptors.push_back(MakeDescriptor(Name.c_str(), EDomain::Spatial6DoF, EDirection::Bidirectional));
		}
		return Descriptors;
	}

	std::optional<FFrame> FChassis::PortMount(const size_t PortIndex) const
	{
		if (PortIndex >= Mounts.size()) { return std::nullopt; }
		return Mounts[PortIndex];
	}

	FSuspension::FSuspension(
		const float InStiffness,
		const float InDamping,
		const float InRestLength,
		const float InMinLength,
		const float InMaxLength
	)
		: StiffnessValue(InStiffness)
		, DampingValue(InDamping)
		, RestLengthValue(InRestLength)
		, MinLengthValue(InMinLength)
		, MaxLengthValue(InMaxLength)
	{
	}

	std::vector<FPortDescriptor> FSuspension::PortDescriptors() const
	{
		return {
			MakeDescriptor("top", EDomain::Spatial6DoF, EDirection::Bidirectional),
			MakeDescriptor("bottom", EDomain::Spatial6DoF, EDirection::Bidirectional),
		};
	}

	std::optional<FFrame> FSuspension::PortMount(const size_t PortIndex) const
	{
		if (PortIndex != BOTTOM_PORT) { return std::nullopt; }
		const float Translation[3] = {0.0f, -RestLengthValue, 0.0f};
		return FFrame::FromTranslation(Translation);
	}

	FJointDesc FSuspension::SpatialJoint() const
	{
		return FJointDesc::PrismaticSpring(
			0.0f,
			1.0f,
			0.0f,
			StiffnessValue,
			DampingValue,
			RestLengthValue,
			MinLengthValue,
			MaxLengthValue
		);
	}

	FSteeringKnuckle::FSteeringKnuckle(const float InMaxBrakeTorque)
		: MaxBrakeTorqueValue(std::fmax(InMaxBrakeTorque, 0.0f))
	{
	}

	std::vector<FPortDescriptor> FSteeringKnuckle::PortDescriptors() const
	{
		return {
			MakeDescriptor("top", EDomain::Spatial6DoF, EDirection::Bidirectional),
			MakeDescriptor("bottom", EDomain::Spatial6DoF, EDirection::Bidirectional),
			MakeDescriptor("steering", EDomain::SignalScalar, EDirection::Input),
			MakeDescriptor("brake", EDomain::SignalScalar, EDirection::Input),
			MakeDescriptor("shaft", EDomain::Rotational1D, EDirection::Bidirectional),
		};
	}

	FJointDesc FSteeringKnuckle::SpatialJoint() const
	{
		return FJointDesc::Revolute(0.0f, 1.0f, 0.0f);
	}

	float FSteeringKnuckle::Signal(const FUnitContext& Context, const size_t Index) const
	{
		const FPortPayload* Payload = Context.Read(Index);
		if (Payload && Payload->Domain == EDomain::SignalScalar)
		{
			return std::clamp(Payload->Signal, 0.0f, 1.0f);
		}
		return 0.0f;
	}

	std::vector<FRotationalConstraint> FSteeringKnuckle::RotationalConstraints(const FUnitContext& Context) const
	{
		const float Engagement = Signal(Context, BRAKE_PORT);
		if (Engagement <= 0.0f) { return {}; }
		return {FRotationalConstraint::Friction(SHAFT_PORT, std::nullopt, Engagement * MaxBrakeTorqueValue)};
	}
}
