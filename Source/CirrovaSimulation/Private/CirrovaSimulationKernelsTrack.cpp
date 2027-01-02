#include "CirrovaSimulationKernels.h"
#include "CirrovaSimulationKernelHelpers.h"

#include <algorithm>
#include <cmath>
#include <string>

namespace CirrovaSimulation
{
	FTrackKernel::FTrackKernel(std::vector<float> WheelRatios, const float InInertia, const float InMaxBrakeTorque)
	{
		WheelRatiosValue.reserve(WheelRatios.size());
		for (const float Ratio : WheelRatios)
		{
			// 每轮比例非法（非有限或非正）时回退 1，保持端口数量与轮数一致。
			WheelRatiosValue.push_back(std::isfinite(Ratio) && Ratio > 0.0f ? Ratio : 1.0f);
		}
		if (WheelRatiosValue.empty()) { WheelRatiosValue.push_back(1.0f); }

		InertiaValue = std::isfinite(InInertia) ? std::fmax(InInertia, 0.0f) : 0.0f;
		MaxBrakeTorqueValue = (std::isfinite(InMaxBrakeTorque) && InMaxBrakeTorque > 0.0f)
			? InMaxBrakeTorque
			: 0.0f;
	}

	std::vector<FPortDescriptor> FTrackKernel::PortDescriptors() const
	{
		std::vector<FPortDescriptor> Descriptors;
		Descriptors.reserve(WheelRatiosValue.size() + 2);
		Descriptors.push_back(Detail::MakePortDescriptor("drive", EDomain::Rotational1D, EDirection::Bidirectional, 1));
		for (size_t Index = 0; Index < WheelRatiosValue.size(); ++Index)
		{
			const std::string Name = "wheel" + std::to_string(Index);
			Descriptors.push_back(Detail::MakePortDescriptor(
				Name.c_str(), EDomain::Rotational1D, EDirection::Output, 1));
		}
		Descriptors.push_back(Detail::MakePortDescriptor("brake", EDomain::SignalScalar, EDirection::Input, 1));
		return Descriptors;
	}

	FRotationalCoupling FTrackKernel::RotationalCoupling(const FKernelContext&) const
	{
		std::vector<std::pair<size_t, float>> Ratios;
		Ratios.reserve(WheelRatiosValue.size());
		for (size_t Index = 0; Index < WheelRatiosValue.size(); ++Index)
		{
			Ratios.emplace_back(WheelPort(Index), WheelRatiosValue[Index]);
		}
		return FRotationalCoupling::MakeRatios(std::move(Ratios));
	}

	float FTrackKernel::Engagement(const FKernelContext& Context) const
	{
		const FPortPayload* Payload = Context.Read(BrakePort());
		if (Payload && Payload->Domain == EDomain::SignalScalar && std::isfinite(Payload->Signal))
		{
			return std::clamp(Payload->Signal, 0.0f, 1.0f);
		}
		return 0.0f;
	}

	std::vector<FRotationalConstraint> FTrackKernel::RotationalConstraints(const FKernelContext& Context) const
	{
		if (!(MaxBrakeTorqueValue > 0.0f)) { return {}; }
		const float BrakeTorque = MaxBrakeTorqueValue * Engagement(Context);
		return {FRotationalConstraint::Friction(DRIVE_PORT, std::nullopt, BrakeTorque)};
	}

	std::vector<FPortDescriptor> FTrackPairKernel::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("left_drive", EDomain::Rotational1D, EDirection::Bidirectional, 1),
			Detail::MakePortDescriptor("right_drive", EDomain::Rotational1D, EDirection::Bidirectional, 1),
			Detail::MakePortDescriptor("left_ratio", EDomain::SignalScalar, EDirection::Input, 1),
			Detail::MakePortDescriptor("right_ratio", EDomain::SignalScalar, EDirection::Input, 1),
		};
	}

	FRotationalCoupling FTrackPairKernel::RotationalCoupling(const FKernelContext&) const
	{
		return FRotationalCoupling::MakeDisconnected();
	}

	std::vector<FRotationalConstraint> FTrackPairKernel::RotationalConstraints(const FKernelContext& Context) const
	{
		auto ReadRatio = [&Context](const size_t PortIndex, const float DefaultValue)
		{
			const FPortPayload* Payload = Context.Read(PortIndex);
			if (Payload && Payload->Domain == EDomain::SignalScalar && std::isfinite(Payload->Signal))
			{
				return std::clamp(Payload->Signal, -1.0f, 1.0f);
			}
			return DefaultValue;
		};

		float LeftRatio = ReadRatio(LEFT_RATIO, 1.0f);
		float RightRatio = ReadRatio(RIGHT_RATIO, 1.0f);
		if (std::fabs(LeftRatio) < 0.05f && std::fabs(RightRatio) < 0.05f)
		{
			LeftRatio = 1.0f;
			RightRatio = 1.0f;
		}

		// 表达 LeftRatio * ω_right - RightRatio * ω_left = 0；MaxTorque=0 为无界等式行。
		return {FRotationalConstraint::VelocityRatio(LEFT_DRIVE, RIGHT_DRIVE, -RightRatio, LeftRatio, 0.0f)};
	}
}
