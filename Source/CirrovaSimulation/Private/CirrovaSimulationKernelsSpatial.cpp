#include "CirrovaSimulationKernels.h"
#include "CirrovaSimulationKernelHelpers.h"

#include <algorithm>
#include <cmath>

namespace CirrovaSimulation
{
	FChassisKernel::FChassisKernel(std::vector<FFrame> InMounts)
	{
		(void)InMounts;
	}

	std::vector<FPortDescriptor> FChassisKernel::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("mount", EDomain::Spatial6DoF, EDirection::Bidirectional, 8),
		};
	}

	FSuspensionKernel::FSuspensionKernel(
		const float InStiffness,
		const float InDamping,
		const float InRestLength,
		const float InMinLength,
		const float InMaxLength
	)
		: StiffnessValue(Detail::SanitizeNonNegativeFinite(InStiffness))
		, DampingValue(Detail::SanitizeNonNegativeFinite(InDamping))
		, RestLengthValue(Detail::SanitizeNonNegativeFinite(InRestLength))
		, MinLengthValue(Detail::SanitizeNonNegativeFinite(InMinLength))
		, MaxLengthValue(Detail::SanitizeNonNegativeFinite(InMaxLength))
	{
	}

	std::vector<FPortDescriptor> FSuspensionKernel::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("top", EDomain::Spatial6DoF, EDirection::Bidirectional),
			Detail::MakePortDescriptor("bottom", EDomain::Spatial6DoF, EDirection::Bidirectional),
		};
	}

	FJointDesc FSuspensionKernel::SpatialJoint() const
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

	FSteeringKnuckleKernel::FSteeringKnuckleKernel(const float InMaxBrakeTorque)
		: MaxBrakeTorqueValue(Detail::SanitizeNonNegativeFinite(InMaxBrakeTorque))
	{
	}

	std::vector<FPortDescriptor> FSteeringKnuckleKernel::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("top", EDomain::Spatial6DoF, EDirection::Bidirectional),
			Detail::MakePortDescriptor("bottom", EDomain::Spatial6DoF, EDirection::Bidirectional),
			Detail::MakePortDescriptor("steering", EDomain::SignalScalar, EDirection::Input),
			Detail::MakePortDescriptor("brake", EDomain::SignalScalar, EDirection::Input),
			Detail::MakePortDescriptor("shaft", EDomain::Rotational1D, EDirection::Bidirectional),
		};
	}

	FJointDesc FSteeringKnuckleKernel::SpatialJoint() const
	{
		return FJointDesc::Revolute(0.0f, 1.0f, 0.0f);
	}

	float FSteeringKnuckleKernel::Signal(const FKernelContext& Context, const size_t Index) const
	{
		const FPortPayload* Payload = Context.Read(Index);
		if (Payload && Payload->Domain == EDomain::SignalScalar && std::isfinite(Payload->Signal))
		{
			return std::clamp(Payload->Signal, 0.0f, 1.0f);
		}
		return 0.0f;
	}

	std::vector<FRotationalConstraint> FSteeringKnuckleKernel::RotationalConstraints(const FKernelContext& Context) const
	{
		const float Engagement = Signal(Context, BRAKE_PORT);
		if (Engagement <= 0.0f) { return {}; }
		return {FRotationalConstraint::Friction(SHAFT_PORT, std::nullopt, Engagement * MaxBrakeTorqueValue)};
	}
}
