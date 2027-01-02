#include "CirrovaSimulationKernels.h"
#include "CirrovaSimulationKernelHelpers.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

namespace CirrovaSimulation
{
	FEngineKernel::FEngineKernel(const float InMaxTorque, const float InMaxAngularVelocity, const float Inertia)
		: FEngineKernel(FEngineParams::Make(InMaxTorque, InMaxAngularVelocity, Inertia))
	{
	}

	FEngineKernel::FEngineKernel(const FEngineParams& Params)
	{
		const float Epsilon = std::numeric_limits<float>::epsilon();
		MaxAngularVelocityValue = std::isfinite(Params.MaxAngularVelocity)
			? std::fmax(Params.MaxAngularVelocity, Epsilon)
			: Epsilon;
		MaxTorqueValue = std::isfinite(Params.MaxTorque) ? std::fmax(Params.MaxTorque, 0.0f) : 0.0f;
		Curve = Detail::SanitizeTorqueCurve(Params.Curve);

		IdleAngularVelocity = std::isfinite(Params.IdleAngularVelocity)
			? std::clamp(Params.IdleAngularVelocity, 0.0f, MaxAngularVelocityValue)
			: 0.0f;
		IdleTorqueLimit = std::isfinite(Params.IdleTorqueLimit)
			? std::clamp(Params.IdleTorqueLimit, 0.0f, MaxTorqueValue)
			: 0.0f;
		EngineBrakingTorque = std::isfinite(Params.EngineBrakingTorque)
			? std::fmax(Params.EngineBrakingTorque, 0.0f)
			: 0.0f;
		InertiaValue = std::isfinite(Params.Inertia) ? std::fmax(Params.Inertia, 0.0f) : 0.0f;
	}

	float FEngineKernel::TorqueScale(const float SpeedRatio) const
	{
		const float Ratio = std::isfinite(SpeedRatio) ? std::clamp(SpeedRatio, 0.0f, 1.0f) : 0.0f;
		if (Curve.empty()) { return std::clamp(1.0f - Ratio, 0.0f, 1.0f); }
		return Detail::SampleTorqueCurve(Curve, Ratio);
	}

	float FEngineKernel::Torque(const float Throttle, const float AngularVelocity) const
	{
		const float Epsilon = std::numeric_limits<float>::epsilon();
		const float ClampedThrottle = std::isfinite(Throttle) ? std::clamp(Throttle, 0.0f, 1.0f) : 0.0f;
		const float Omega = std::isfinite(AngularVelocity) ? AngularVelocity : 0.0f;
		const float SpeedRatio = std::clamp(Omega / MaxAngularVelocityValue, 0.0f, 1.0f);
		const float Full = MaxTorqueValue * TorqueScale(SpeedRatio) * ClampedThrottle;

		float Idle = 0.0f;
		if (IdleAngularVelocity > 0.0f && IdleTorqueLimit > 0.0f && Omega < IdleAngularVelocity)
		{
			const float Band = std::fmax(IdleAngularVelocity * 0.2f, Epsilon);
			const float Error = (IdleAngularVelocity - Omega) / Band;
			Idle = IdleTorqueLimit * std::clamp(Error, 0.0f, 1.0f);
		}
		return std::fmax(Full, Idle);
	}

	float FEngineKernel::BrakingTorque(const float AngularVelocity) const
	{
		if (EngineBrakingTorque <= 0.0f || !std::isfinite(AngularVelocity)) { return 0.0f; }
		const float SpeedRatio = std::clamp(AngularVelocity / MaxAngularVelocityValue, 0.0f, 1.0f);
		return EngineBrakingTorque * SpeedRatio;
	}

	float FEngineKernel::Signal(const FKernelContext& Context, const size_t Index) const
	{
		const FPortPayload* Payload = Context.Read(Index);
		if (Payload && Payload->Domain == EDomain::SignalScalar && std::isfinite(Payload->Signal))
		{
			return std::clamp(Payload->Signal, 0.0f, 1.0f);
		}
		return 0.0f;
	}

	float FEngineKernel::ShaftAngularVelocity(const FKernelContext& Context) const
	{
		const FPortPayload* Payload = Context.Read(SHAFT_PORT);
		if (Payload && Payload->Domain == EDomain::Rotational1D && std::isfinite(Payload->AngularVelocity))
		{
			return Payload->AngularVelocity;
		}
		return 0.0f;
	}

	std::vector<FPortDescriptor> FEngineKernel::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("throttle", EDomain::SignalScalar, EDirection::Input),
			Detail::MakePortDescriptor("shaft", EDomain::Rotational1D, EDirection::Output, 8),
		};
	}

	float FEngineKernel::RotationalInertia() const
	{
		return InertiaValue;
	}

	float FEngineKernel::PortTorque(const FKernelContext& Context, const size_t PortIndex) const
	{
		if (PortIndex != SHAFT_PORT) { return 0.0f; }
		const float Throttle = Signal(Context, THROTTLE_PORT);
		const float AngularVelocity = ShaftAngularVelocity(Context);
		return Torque(Throttle, AngularVelocity);
	}

	std::vector<FRotationalConstraint> FEngineKernel::RotationalConstraints(const FKernelContext& Context) const
	{
		const float Throttle = Signal(Context, THROTTLE_PORT);
		if (Throttle > 0.01f) { return {}; }
		const float AngularVelocity = ShaftAngularVelocity(Context);
		if (AngularVelocity <= IdleAngularVelocity) { return {}; }
		const float Braking = BrakingTorque(AngularVelocity);
		if (Braking <= 0.0f) { return {}; }
		return {FRotationalConstraint::Friction(SHAFT_PORT, std::nullopt, Braking)};
	}

	FAxleKernel::FAxleKernel(const size_t InOutputCount, const float InInertia)
		: OutputCount(InOutputCount)
		, InertiaValue(Detail::SanitizeNonNegativeFinite(InInertia))
	{
	}

	std::vector<FPortDescriptor> FAxleKernel::PortDescriptors() const
	{
		std::vector<FPortDescriptor> Descriptors;
		Descriptors.reserve(OutputCount + 1);
		// 允许两个动力源并入同一刚性输入轴，例如双引擎共享传动轴。
		Descriptors.push_back(Detail::MakePortDescriptor("in", EDomain::Rotational1D, EDirection::Input, 2));
		for (size_t Index = 0; Index < OutputCount; ++Index)
		{
			Descriptors.push_back(Detail::MakePortDescriptor(
				("out" + std::to_string(Index)).c_str(), EDomain::Rotational1D, EDirection::Output));
		}
		return Descriptors;
	}

	FDifferentialKernel::FDifferentialKernel(const size_t InOutputCount, const float InMaxTorque, const float InInertia)
		: OutputCount(InOutputCount)
		, MaxTorqueValue(Detail::SanitizeNonNegativeFinite(InMaxTorque))
		, InertiaValue(Detail::SanitizeNonNegativeFinite(InInertia))
	{
	}

	void FDifferentialKernel::SetSpeedRatioMode(const bool bEnable, const float InLimitedSlipRatio)
	{
		bSpeedRatioMode = bEnable;
		LimitedSlipRatioValue = std::isfinite(InLimitedSlipRatio) ? InLimitedSlipRatio : 1.4f;
	}

	std::vector<FPortDescriptor> FDifferentialKernel::PortDescriptors() const
	{
		std::vector<FPortDescriptor> Descriptors;
		Descriptors.reserve(OutputCount + 1);
		Descriptors.push_back(Detail::MakePortDescriptor("in", EDomain::Rotational1D, EDirection::Input));
		for (size_t Index = 0; Index < OutputCount; ++Index)
		{
			Descriptors.push_back(Detail::MakePortDescriptor(
				("out" + std::to_string(Index)).c_str(), EDomain::Rotational1D, EDirection::Output));
		}
		return Descriptors;
	}

	FRotationalCoupling FDifferentialKernel::RotationalCoupling(const FKernelContext&) const
	{
		return FRotationalCoupling::MakeDisconnected();
	}

	std::vector<FRotationalConstraint> FDifferentialKernel::RotationalConstraints(const FKernelContext&) const
	{
		if (OutputCount == 0) { return {}; }

		std::vector<size_t> Outputs;
		Outputs.reserve(OutputCount);
		for (size_t Index = 0; Index < OutputCount; ++Index) { Outputs.push_back(OutputPort(Index)); }

		std::vector<FRotationalConstraint> Constraints;
		FRotationalConstraint Open = FRotationalConstraint::OpenDifferential(INPUT_PORT, Outputs, OutputWeightsValue);
		if (bSpeedRatioMode)
		{
			Open.bSpeedRatioWeights = true;
			Open.LimitedSlipRatio = LimitedSlipRatioValue;
		}
		Constraints.push_back(std::move(Open));
		if (MaxTorqueValue > 0.0f)
		{
			for (size_t Index = 1; Index < OutputCount; ++Index)
			{
				Constraints.push_back(FRotationalConstraint::Friction(
					OutputPort(0), OutputPort(Index), MaxTorqueValue));
			}
		}
		return Constraints;
	}

	FWheelKernel::FWheelKernel(
		const float InInertia,
		const float InFrictionTorque,
		const float InRadius,
		const float InMaxAngularVelocity
	)
		: InertiaValue(Detail::SanitizeNonNegativeFinite(InInertia))
		, FrictionTorqueValue(Detail::SanitizeNonNegativeFinite(InFrictionTorque))
		, RadiusValue(Detail::SanitizeNonNegativeFinite(InRadius))
		, MaxAngularVelocityValue(
			std::isfinite(InMaxAngularVelocity) && InMaxAngularVelocity > 0.0f ? InMaxAngularVelocity : 0.0f)
	{
	}

	std::vector<FPortDescriptor> FWheelKernel::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("shaft", EDomain::Rotational1D, EDirection::Bidirectional, 2),
			Detail::MakePortDescriptor("mount", EDomain::Spatial6DoF, EDirection::Bidirectional),
		};
	}

	FJointDesc FWheelKernel::SpatialJoint() const
	{
		return FJointDesc::Revolute(1.0f, 0.0f, 0.0f);
	}

	std::vector<FRotationalConstraint> FWheelKernel::RotationalConstraints(const FKernelContext&) const
	{
		if (FrictionTorqueValue <= 0.0f) { return {}; }
		return {FRotationalConstraint::Friction(SHAFT_PORT, std::nullopt, FrictionTorqueValue)};
	}

	FShaftLoadKernel::FShaftLoadKernel(
		std::vector<FTorqueCurvePoint> InLoadCurve,
		const float InMaxLoadTorqueNm,
		const float InReferenceOmegaRadPerSec
	)
		: Curve(Detail::SanitizeTorqueCurve(std::move(InLoadCurve)))
		, MaxLoadTorqueNm(Detail::SanitizeNonNegativeFinite(InMaxLoadTorqueNm))
		, ReferenceOmegaRadPerSec(std::isfinite(InReferenceOmegaRadPerSec) ? std::fabs(InReferenceOmegaRadPerSec) : 0.0f)
	{
	}

	float FShaftLoadKernel::TorqueScale(const float SpeedRatio) const
	{
		if (Curve.empty()) { return 1.0f; }
		return Detail::SampleTorqueCurve(Curve, SpeedRatio);
	}

	float FShaftLoadKernel::LoadTorque(const float AngularVelocity, const float LoadSignal) const
	{
		if (!(MaxLoadTorqueNm > 0.0f)) { return 0.0f; }
		if (!std::isfinite(AngularVelocity) || AngularVelocity == 0.0f) { return 0.0f; }
		const float SignalValue = std::isfinite(LoadSignal) ? std::clamp(LoadSignal, 0.0f, 1.0f) : 1.0f;
		if (SignalValue <= 0.0f) { return 0.0f; }
		const float Ratio = ReferenceOmegaRadPerSec > 0.0f
			? std::fabs(AngularVelocity) / ReferenceOmegaRadPerSec
			: 0.0f;
		const float Magnitude = TorqueScale(Ratio) * MaxLoadTorqueNm * SignalValue;
		if (!std::isfinite(Magnitude) || Magnitude <= 0.0f) { return 0.0f; }
		return AngularVelocity > 0.0f ? -Magnitude : Magnitude;
	}

	float FShaftLoadKernel::Signal(const FKernelContext& Context, const size_t Index, bool& bOutValid) const
	{
		const FPortPayload* Payload = Context.Read(Index);
		if (!Payload || Payload->Domain != EDomain::SignalScalar || !std::isfinite(Payload->Signal))
		{
			bOutValid = false;
			return 1.0f;
		}
		bOutValid = true;
		return std::clamp(Payload->Signal, 0.0f, 1.0f);
	}

	std::vector<FPortDescriptor> FShaftLoadKernel::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("shaft", EDomain::Rotational1D, EDirection::Bidirectional),
			Detail::MakePortDescriptor("load", EDomain::SignalScalar, EDirection::Input),
		};
	}

	float FShaftLoadKernel::PortTorque(const FKernelContext& Context, const size_t PortIndex) const
	{
		if (PortIndex != SHAFT_PORT) { return 0.0f; }
		const FPortPayload* Shaft = Context.Read(SHAFT_PORT);
		if (!Shaft || Shaft->Domain != EDomain::Rotational1D || !std::isfinite(Shaft->AngularVelocity))
		{
			return 0.0f;
		}
		float LoadSignal = 1.0f;
		if (Context.IsConnected(LOAD_PORT))
		{
			bool bValid = false;
			const float Value = Signal(Context, LOAD_PORT, bValid);
			LoadSignal = bValid ? Value : 1.0f;
		}
		return LoadTorque(Shaft->AngularVelocity, LoadSignal);
	}
}
