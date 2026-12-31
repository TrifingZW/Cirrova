#include "CirrovaContainerUnits.h"
#include "CirrovaContainerUnitHelpers.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace CirrovaContainer
{
	FEngine::FEngine(const float InMaxTorque, const float InMaxAngularVelocity, const float Inertia)
		: FEngine(FEngineParams::Make(InMaxTorque, InMaxAngularVelocity, Inertia))
	{
	}

	FEngine::FEngine(const FEngineParams& Params)
	{
		const float Epsilon = std::numeric_limits<float>::epsilon();
		MaxAngularVelocityValue = std::isfinite(Params.MaxAngularVelocity)
			? std::fmax(Params.MaxAngularVelocity, Epsilon)
			: Epsilon;
		MaxTorqueValue = std::isfinite(Params.MaxTorque) ? std::fmax(Params.MaxTorque, 0.0f) : 0.0f;

		for (FTorqueCurvePoint Point : Params.Curve)
		{
			if (!std::isfinite(Point.SpeedRatio) || !std::isfinite(Point.TorqueScale)) { continue; }
			Point.SpeedRatio = std::clamp(Point.SpeedRatio, 0.0f, 1.0f);
			Point.TorqueScale = std::clamp(Point.TorqueScale, 0.0f, 1.0f);
			Curve.push_back(Point);
		}
		std::stable_sort(Curve.begin(), Curve.end(), [](const FTorqueCurvePoint& Left, const FTorqueCurvePoint& Right)
		{
			return Left.SpeedRatio < Right.SpeedRatio;
		});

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

	float FEngine::TorqueScale(const float SpeedRatio) const
	{
		const float Epsilon = std::numeric_limits<float>::epsilon();
		const float Ratio = std::isfinite(SpeedRatio) ? std::clamp(SpeedRatio, 0.0f, 1.0f) : 0.0f;
		if (Curve.empty()) { return std::clamp(1.0f - Ratio, 0.0f, 1.0f); }
		if (Curve.size() == 1) { return Curve[0].TorqueScale; }

		FTorqueCurvePoint Previous = Curve[0];
		for (size_t Index = 1; Index < Curve.size(); ++Index)
		{
			const FTorqueCurvePoint& Point = Curve[Index];
			if (Ratio <= Point.SpeedRatio)
			{
				const float Width = Point.SpeedRatio - Previous.SpeedRatio;
				if (Width <= Epsilon) { return Point.TorqueScale; }
				const float T = std::clamp((Ratio - Previous.SpeedRatio) / Width, 0.0f, 1.0f);
				return Previous.TorqueScale + (Point.TorqueScale - Previous.TorqueScale) * T;
			}
			Previous = Point;
		}
		return Curve.back().TorqueScale;
	}

	float FEngine::Torque(const float Throttle, const float AngularVelocity) const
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

	float FEngine::BrakingTorque(const float AngularVelocity) const
	{
		if (EngineBrakingTorque <= 0.0f || !std::isfinite(AngularVelocity)) { return 0.0f; }
		const float SpeedRatio = std::clamp(AngularVelocity / MaxAngularVelocityValue, 0.0f, 1.0f);
		return EngineBrakingTorque * SpeedRatio;
	}

	float FEngine::Signal(const FUnitContext& Context, const size_t Index) const
	{
		const FPortPayload* Payload = Context.Read(Index);
		if (Payload && Payload->Domain == EDomain::SignalScalar && std::isfinite(Payload->Signal))
		{
			return std::clamp(Payload->Signal, 0.0f, 1.0f);
		}
		return 0.0f;
	}

	float FEngine::ShaftAngularVelocity(const FUnitContext& Context) const
	{
		const FPortPayload* Payload = Context.Read(SHAFT_PORT);
		if (Payload && Payload->Domain == EDomain::Rotational1D && std::isfinite(Payload->AngularVelocity))
		{
			return Payload->AngularVelocity;
		}
		return 0.0f;
	}

	std::vector<FPortDescriptor> FEngine::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("throttle", EDomain::SignalScalar, EDirection::Input),
			Detail::MakePortDescriptor("shaft", EDomain::Rotational1D, EDirection::Output, 8),
		};
	}

	float FEngine::RotationalInertia() const
	{
		return InertiaValue;
	}

	float FEngine::PortTorque(const FUnitContext& Context, const size_t PortIndex) const
	{
		if (PortIndex != SHAFT_PORT) { return 0.0f; }
		const float Throttle = Signal(Context, THROTTLE_PORT);
		const float AngularVelocity = ShaftAngularVelocity(Context);
		return Torque(Throttle, AngularVelocity);
	}

	std::vector<FRotationalConstraint> FEngine::RotationalConstraints(const FUnitContext& Context) const
	{
		const float Throttle = Signal(Context, THROTTLE_PORT);
		if (Throttle > 0.01f) { return {}; }
		const float AngularVelocity = ShaftAngularVelocity(Context);
		if (AngularVelocity <= IdleAngularVelocity) { return {}; }
		const float Braking = BrakingTorque(AngularVelocity);
		if (Braking <= 0.0f) { return {}; }
		return {FRotationalConstraint::Friction(SHAFT_PORT, std::nullopt, Braking)};
	}

	FAxle::FAxle(const size_t InOutputCount, const float InInertia)
		: OutputCount(InOutputCount)
		, InertiaValue(Detail::SanitizeNonNegativeFinite(InInertia))
	{
	}

	std::vector<FPortDescriptor> FAxle::PortDescriptors() const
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

	FDifferential::FDifferential(const size_t InOutputCount, const float InMaxTorque, const float InInertia)
		: OutputCount(InOutputCount)
		, MaxTorqueValue(Detail::SanitizeNonNegativeFinite(InMaxTorque))
		, InertiaValue(Detail::SanitizeNonNegativeFinite(InInertia))
	{
	}

	void FDifferential::SetSpeedRatioMode(const bool bEnable, const float InLimitedSlipRatio)
	{
		bSpeedRatioMode = bEnable;
		LimitedSlipRatioValue = std::isfinite(InLimitedSlipRatio) ? InLimitedSlipRatio : 1.4f;
	}

	std::vector<FPortDescriptor> FDifferential::PortDescriptors() const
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

	FRotationalCoupling FDifferential::RotationalCoupling(const FUnitContext&) const
	{
		return FRotationalCoupling::MakeDisconnected();
	}

	std::vector<FRotationalConstraint> FDifferential::RotationalConstraints(const FUnitContext&) const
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

	FWheel::FWheel(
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

	std::vector<FPortDescriptor> FWheel::PortDescriptors() const
	{
		return {
			Detail::MakePortDescriptor("shaft", EDomain::Rotational1D, EDirection::Input, 2),
			Detail::MakePortDescriptor("mount", EDomain::Spatial6DoF, EDirection::Bidirectional),
		};
	}

	FJointDesc FWheel::SpatialJoint() const
	{
		return FJointDesc::Revolute(1.0f, 0.0f, 0.0f);
	}

	std::vector<FRotationalConstraint> FWheel::RotationalConstraints(const FUnitContext&) const
	{
		if (FrictionTorqueValue <= 0.0f) { return {}; }
		return {FRotationalConstraint::Friction(SHAFT_PORT, std::nullopt, FrictionTorqueValue)};
	}
}
