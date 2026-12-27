#include "CirrovaContainerUnits.h"
#include "CirrovaContainerUnitHelpers.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace CirrovaContainer
{
	FGearbox::FGearbox(std::vector<float> InRatios, const float InInertia)
		: FGearbox(std::move(InRatios), std::vector<float>{}, 1.0f, InInertia)
	{
	}

	FGearbox::FGearbox(
		std::vector<float> InForwardRatios,
		std::vector<float> InReverseRatios,
		const float InFinalDriveRatio,
		const float InInertia
	)
		: ForwardRatiosValue(std::move(InForwardRatios))
		, ReverseRatiosValue(std::move(InReverseRatios))
		, FinalDriveValue(
			std::isfinite(InFinalDriveRatio) && InFinalDriveRatio > 0.0f ? InFinalDriveRatio : 0.0f)
		, InertiaValue(Detail::SanitizeNonNegativeFinite(InInertia))
	{
	}

	std::vector<FPortDescriptor> FGearbox::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("gear", EDomain::SignalScalar, EDirection::Input),
			Detail::MakePortDescriptor("in", EDomain::Rotational1D, EDirection::Input),
			Detail::MakePortDescriptor("out", EDomain::Rotational1D, EDirection::Output),
		};
	}

	float FGearbox::GearRatio(const int32_t Gear) const
	{
		if (Gear == 0) { return 0.0f; }
		if (!std::isfinite(FinalDriveValue) || FinalDriveValue <= 0.0f) { return 0.0f; }

		float Magnitude = 0.0f;
		if (Gear > 0)
		{
			const size_t Index = static_cast<size_t>(Gear - 1);
			if (Index >= ForwardRatiosValue.size()) { return 0.0f; }
			const float Ratio = ForwardRatiosValue[Index];
			if (!std::isfinite(Ratio) || Ratio <= 0.0f) { return 0.0f; }
			Magnitude = Ratio * FinalDriveValue;
			if (!std::isfinite(Magnitude) || Magnitude <= 0.0f) { return 0.0f; }
			return Magnitude;
		}

		const int64_t ReverseGear = -static_cast<int64_t>(Gear);
		if (ReverseGear <= 0 || static_cast<uint64_t>(ReverseGear) > ReverseRatiosValue.size()) { return 0.0f; }
		const size_t Index = static_cast<size_t>(ReverseGear - 1);
		const float Ratio = ReverseRatiosValue[Index];
		if (!std::isfinite(Ratio) || Ratio <= 0.0f) { return 0.0f; }
		Magnitude = Ratio * FinalDriveValue;
		if (!std::isfinite(Magnitude) || Magnitude <= 0.0f) { return 0.0f; }
		return -Magnitude;
	}

	FRotationalCoupling FGearbox::RotationalCoupling(const FUnitContext& Context) const
	{
		const FPortPayload* Payload = Context.Read(GEAR_PORT);
		if (!Payload || Payload->Domain != EDomain::SignalScalar || !std::isfinite(Payload->Signal))
		{
			return FRotationalCoupling::MakeDisconnected();
		}

		const float Rounded = std::round(Payload->Signal);
		if (!std::isfinite(Rounded) || Rounded == 0.0f) { return FRotationalCoupling::MakeDisconnected(); }

		// 齿轮信号取整后映射：正值前进挡、负值倒挡；越界或非法齿比退化为空挡。
		int32_t Gear = 0;
		if (Rounded > 0.0f)
		{
			if (Rounded > static_cast<float>(ForwardRatiosValue.size())) { return FRotationalCoupling::MakeDisconnected(); }
			Gear = static_cast<int32_t>(Rounded);
		}
		else
		{
			const float Magnitude = -Rounded;
			if (Magnitude > static_cast<float>(ReverseRatiosValue.size())) { return FRotationalCoupling::MakeDisconnected(); }
			Gear = -static_cast<int32_t>(Magnitude);
		}

		const float Ratio = GearRatio(Gear);
		if (!std::isfinite(Ratio) || Ratio == 0.0f) { return FRotationalCoupling::MakeDisconnected(); }
		return FRotationalCoupling::MakeRatios({{OUTPUT_PORT, Ratio}});
	}

	FClutch::FClutch(const float InMaxTorque, const float InInertia)
		: MaxTorqueValue(Detail::SanitizeNonNegativeFinite(InMaxTorque))
		, InertiaValue(Detail::SanitizeNonNegativeFinite(InInertia))
	{
	}

	std::vector<FPortDescriptor> FClutch::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("engage", EDomain::SignalScalar, EDirection::Input),
			Detail::MakePortDescriptor("in", EDomain::Rotational1D, EDirection::Input),
			Detail::MakePortDescriptor("out", EDomain::Rotational1D, EDirection::Output),
		};
	}

	FRotationalCoupling FClutch::RotationalCoupling(const FUnitContext&) const
	{
		return FRotationalCoupling::MakeDisconnected();
	}

	float FClutch::Engagement(const FUnitContext& Context) const
	{
		const FPortPayload* Payload = Context.Read(ENGAGE_PORT);
		if (Payload && Payload->Domain == EDomain::SignalScalar && std::isfinite(Payload->Signal))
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
		: MaxTorqueValue(Detail::SanitizeNonNegativeFinite(InMaxTorque))
	{
	}

	std::vector<FPortDescriptor> FBrake::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("brake", EDomain::SignalScalar, EDirection::Input),
			Detail::MakePortDescriptor("shaft", EDomain::Rotational1D, EDirection::Bidirectional, 2),
		};
	}

	float FBrake::Engagement(const FUnitContext& Context) const
	{
		const FPortPayload* Payload = Context.Read(BRAKE_PORT);
		if (Payload && Payload->Domain == EDomain::SignalScalar && std::isfinite(Payload->Signal))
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
