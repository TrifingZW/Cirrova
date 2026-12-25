#include "CirrovaPropellerModule.h"

#include "CirrovaMountedForce.h"
#include "CirrovaModuleRegistry.h"

namespace
{
	// Parameters: ThrustN (N), MaxThrustN (N), ReferenceOmegaRadPerSec (rad/s),
	// LoadTorqueCoefficient (N*m*s/rad).

	const FName ThrustParameter(TEXT("ThrustN"));
	const FName MaxThrustParameter(TEXT("MaxThrustN"));
	const FName ReferenceOmegaParameter(TEXT("ReferenceOmegaRadPerSec"));
	const FName LoadTorqueParameter(TEXT("LoadTorqueCoefficient"));

	constexpr float ThrustDefaultN = 0.0f;
	constexpr float MaxThrustDefaultN = 0.0f;
	constexpr float ThrustRangeMaxN = 1.0e7f;
	constexpr float ReferenceOmegaDefault = 100.0f;
	constexpr float ReferenceOmegaMin = 0.01f;
	constexpr float ReferenceOmegaMax = 1000.0f;
	constexpr float LoadTorqueDefault = 0.0f;
	constexpr float LoadTorqueMax = 1.0e4f;
	constexpr float MinShaftSpeedRadPerSec = 1.0e-3f;
	constexpr float MinLoadTorqueNm = 1.0e-6f;

	/**
	 * Dual-mode propeller.
	 *
	 * With a connected shaft port it runs in shaft mode: thrust along local +X scales with
	 * shaft speed up to MaxThrustN at ReferenceOmegaRadPerSec, and a viscous load torque
	 * opposes rotation. Without a shaft it runs in signal mode: a triggered constant ThrustN.
	 * Only writes the command buffer; no UObject access in PreSolve.
	 */
	class FPropellerModule final : public FCirrovaModuleExecutor
	{
	public:
		explicit FPropellerModule(const FCirrovaModuleConfig& Config)
			: Mount(Config)
			, Axis(Config.LocalTransform.GetUnitAxis(EAxis::X))
			, ThrustN(FCirrovaMountedForce::ClampParameter(
				Config, ThrustParameter, ThrustDefaultN, 0.0f, ThrustRangeMaxN))
			, MaxThrustN(FCirrovaMountedForce::ClampParameter(
				Config, MaxThrustParameter, MaxThrustDefaultN, 0.0f, ThrustRangeMaxN))
			, ReferenceOmegaRadPerSec(FCirrovaMountedForce::ClampParameter(
				Config, ReferenceOmegaParameter, ReferenceOmegaDefault, ReferenceOmegaMin, ReferenceOmegaMax))
			, LoadTorqueCoefficient(FCirrovaMountedForce::ClampParameter(
				Config, LoadTorqueParameter, LoadTorqueDefault, 0.0f, LoadTorqueMax))
		{
		}

		virtual void PreSolve(
			const FCirrovaModuleContext& Context,
			FCirrovaCommandBuffer& Commands
		) override
		{
			if (!FCirrovaMountedForce::IsUsableStep(Context))
			{
				return;
			}

			bLastShaftDrive = Context.bShaftConnected;
			LastThrustN = 0.0f;
			LastLoadTorqueNm = 0.0f;
			LastOmegaRad = Context.bShaftConnected ? Context.ShaftOmegaRad : 0.0f;

			if (Context.bShaftConnected)
			{
				const float Omega = Context.ShaftOmegaRad;
				if (!FMath::IsFinite(Omega))
				{
					return;
				}
				const float Speed = FMath::Abs(Omega);
				if (Speed <= MinShaftSpeedRadPerSec || ReferenceOmegaRadPerSec <= 0.0f)
				{
					return;
				}

				const float Factor = FMath::Clamp(Speed / ReferenceOmegaRadPerSec, 0.0f, 1.0f);
				const float Thrust = MaxThrustN * Factor;
				const float DirectionSign = Omega >= 0.0f ? 1.0f : -1.0f;
				if (FMath::IsFinite(Thrust) && Thrust > 0.0f)
				{
					const FVector WorldAxis =
						Context.ChassisToWorld.TransformVectorNoScale(Axis).GetSafeNormal();
					if (!WorldAxis.IsNearlyZero())
					{
						if (Mount.TrySubmit(Context, Commands, WorldAxis * (DirectionSign * Thrust)))
						{
							LastThrustN = Thrust;
						}
					}
				}

				const float LoadTorque = -LoadTorqueCoefficient * Omega;
				if (FMath::IsFinite(LoadTorque) && FMath::Abs(LoadTorque) > MinLoadTorqueNm)
				{
					Commands.AddShaftTorque(LoadTorque, Context.ModuleIndex);
					LastLoadTorqueNm = LoadTorque;
				}
				return;
			}

			if (Context.bTriggered && ThrustN > 0.0f && FMath::IsFinite(ThrustN))
			{
				const FVector WorldAxis =
					Context.ChassisToWorld.TransformVectorNoScale(Axis).GetSafeNormal();
				if (!WorldAxis.IsNearlyZero())
				{
					if (Mount.TrySubmit(Context, Commands, WorldAxis * ThrustN))
					{
						LastThrustN = ThrustN;
					}
				}
			}
		}

		virtual void Reset() override
		{
			LastOmegaRad = 0.0f;
			LastThrustN = 0.0f;
			LastLoadTorqueNm = 0.0f;
			bLastShaftDrive = false;
		}

		virtual FString GetDebugString() const override
		{
			if (bLastShaftDrive)
			{
				return FString::Printf(
					TEXT("propeller shaft omega %.2f rad/s thrust %.0f N load %.2f Nm"),
					LastOmegaRad,
					LastThrustN,
					LastLoadTorqueNm
				);
			}
			return FString::Printf(TEXT("propeller signal thrust %.0f N"), LastThrustN);
		}

	private:
		FCirrovaMountedForce Mount;
		FVector Axis = FVector::ForwardVector;
		float ThrustN = 0.0f;
		float MaxThrustN = 0.0f;
		float ReferenceOmegaRadPerSec = 100.0f;
		float LoadTorqueCoefficient = 0.0f;

		float LastOmegaRad = 0.0f;
		float LastThrustN = 0.0f;
		float LastLoadTorqueNm = 0.0f;
		bool bLastShaftDrive = false;
	};
}

void RegisterCirrovaPropellerModule(FCirrovaModuleRegistry& Registry)
{
	constexpr uint32 EffectorBit = 1u << static_cast<uint32>(CirrovaContainer::EExecutionClass::Effector);
	constexpr uint32 DrivetrainBit = 1u << static_cast<uint32>(CirrovaContainer::EExecutionClass::Drivetrain1D);

	FCirrovaModuleTypeDescriptor Descriptor;
	Descriptor.TypeId = FName(TEXT("Propeller"));
	Descriptor.GraphTypeId = 5;
	Descriptor.ExecutionClass = CirrovaContainer::EExecutionClass::Effector;

	// Declared order: port 0 Trigger (SignalScalar/Input), port 1 Shaft (Rotational1D/Bidirectional).
	FCirrovaPortSchema TriggerPort;
	TriggerPort.Name = FName(TEXT("Trigger"));
	TriggerPort.Domain = CirrovaContainer::EDomain::SignalScalar;
	TriggerPort.Direction = CirrovaContainer::EDirection::Input;
	TriggerPort.MaxConnections = 1;
	Descriptor.Ports.Add(TriggerPort);

	FCirrovaPortSchema ShaftPort;
	ShaftPort.Name = FName(TEXT("Shaft"));
	ShaftPort.Domain = CirrovaContainer::EDomain::Rotational1D;
	ShaftPort.Direction = CirrovaContainer::EDirection::Bidirectional;
	ShaftPort.MaxConnections = 1;
	Descriptor.Ports.Add(ShaftPort);

	// Mode 1: ShaftDrive requires port 1 and forbids port 0.
	FCirrovaModeSchema ShaftDrive;
	ShaftDrive.ModeId = 1;
	ShaftDrive.Priority = 0;
	ShaftDrive.ClassMask = DrivetrainBit | EffectorBit;
	ShaftDrive.RequiredCapabilities =
		CirrovaHostCapability::Drivetrain1D | CirrovaHostCapability::EffectorForce;
	ShaftDrive.RequiredPorts.Add(1);
	ShaftDrive.ForbiddenPorts.Add(0);
	Descriptor.Modes.Add(ShaftDrive);

	// Mode 2: SignalDrive requires port 0 and forbids port 1.
	FCirrovaModeSchema SignalDrive;
	SignalDrive.ModeId = 2;
	SignalDrive.Priority = 0;
	SignalDrive.ClassMask = EffectorBit;
	SignalDrive.RequiredCapabilities = CirrovaHostCapability::EffectorForce;
	SignalDrive.RequiredPorts.Add(0);
	SignalDrive.ForbiddenPorts.Add(1);
	Descriptor.Modes.Add(SignalDrive);

	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		ThrustParameter,
		ThrustDefaultN,
		0.0f,
		ThrustRangeMaxN,
		TEXT("N"),
		TEXT("SignalDrive constant thrust")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		MaxThrustParameter,
		MaxThrustDefaultN,
		0.0f,
		ThrustRangeMaxN,
		TEXT("N"),
		TEXT("ShaftDrive thrust at reference shaft speed")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		ReferenceOmegaParameter,
		ReferenceOmegaDefault,
		ReferenceOmegaMin,
		ReferenceOmegaMax,
		TEXT("rad/s"),
		TEXT("Shaft speed at which ShaftDrive thrust saturates")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		LoadTorqueParameter,
		LoadTorqueDefault,
		0.0f,
		LoadTorqueMax,
		TEXT("N\u00B7m\u00B7s/rad"),
		TEXT("ShaftDrive viscous load torque opposing rotation")));

	Registry.Register(
		Descriptor,
		[](const FCirrovaModuleConfig& Config) -> TUniquePtr<FCirrovaModuleExecutor>
		{
			return MakeUnique<FPropellerModule>(Config);
		}
	);
}
