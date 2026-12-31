#include "CirrovaContainerUnits.h"
#include "CirrovaContainerUnitHelpers.h"

#include <algorithm>
#include <cmath>

namespace CirrovaContainer
{
	namespace
	{
		/** 连续电机扭矩形状：0 速 0.5、中段峰值 1、最后 10% 转速平滑收油至 0。 */
		float MotorShape(const float RpmRatio)
		{
			const float Ratio = std::isfinite(RpmRatio) ? std::clamp(RpmRatio, 0.0f, 1.0f) : 0.0f;
			const float Delta = 1.0f - 2.0f * Ratio;
			const float Peak = 1.0f - 0.5f * Delta * Delta;
			const float Taper = std::clamp((1.0f - Ratio) / 0.1f, 0.0f, 1.0f);
			const float Shape = Peak * Taper;
			return (std::isfinite(Shape) && Shape > 0.0f) ? Shape : 0.0f;
		}
	}

	FMotor::FMotor(const float InMaxTorque, const float InMaxRPM, const float InInertia)
	{
		MaxTorqueValue = std::isfinite(InMaxTorque) ? std::fmax(InMaxTorque, 0.0f) : 0.0f;
		MaxRPMValue = std::isfinite(InMaxRPM) ? std::fmax(InMaxRPM, 0.0f) : 0.0f;
		const float MaxOmega = MaxRPMValue * (2.0f * 3.14159265358979323846f / 60.0f);
		MaxOmegaValue = (std::isfinite(MaxOmega) && MaxOmega > 0.0f) ? MaxOmega : 0.0f;
		InertiaValue = std::isfinite(InInertia) ? std::fmax(InInertia, 0.0f) : 0.0f;
	}

	float FMotor::TorqueScale(const float SpeedRatio) const
	{
		if (MaxOmegaValue <= 0.0f) { return 0.0f; }
		return MotorShape(SpeedRatio);
	}

	float FMotor::Torque(const float Throttle, const float AngularVelocity) const
	{
		if (MaxOmegaValue <= 0.0f) { return 0.0f; }
		const float ClampedThrottle = std::isfinite(Throttle) ? std::clamp(Throttle, 0.0f, 1.0f) : 0.0f;
		const float Omega = std::isfinite(AngularVelocity) ? AngularVelocity : 0.0f;
		const float SpeedRatio = std::clamp(std::fabs(Omega) / MaxOmegaValue, 0.0f, 1.0f);
		const float Result = ClampedThrottle * MaxTorqueValue * TorqueScale(SpeedRatio);
		return (std::isfinite(Result) && Result > 0.0f) ? Result : 0.0f;
	}

	float FMotor::Signal(const FUnitContext& Context, const size_t Index) const
	{
		const FPortPayload* Payload = Context.Read(Index);
		if (Payload && Payload->Domain == EDomain::SignalScalar && std::isfinite(Payload->Signal))
		{
			return std::clamp(Payload->Signal, 0.0f, 1.0f);
		}
		return 0.0f;
	}

	float FMotor::ShaftAngularVelocity(const FUnitContext& Context) const
	{
		const FPortPayload* Payload = Context.Read(SHAFT_PORT);
		if (Payload && Payload->Domain == EDomain::Rotational1D && std::isfinite(Payload->AngularVelocity))
		{
			return Payload->AngularVelocity;
		}
		return 0.0f;
	}

	std::vector<FPortDescriptor> FMotor::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("throttle", EDomain::SignalScalar, EDirection::Input),
			Detail::MakePortDescriptor("shaft", EDomain::Rotational1D, EDirection::Output, 8),
		};
	}

	float FMotor::PortTorque(const FUnitContext& Context, const size_t PortIndex) const
	{
		if (PortIndex != SHAFT_PORT) { return 0.0f; }
		return Torque(Signal(Context, THROTTLE_PORT), ShaftAngularVelocity(Context));
	}
}
