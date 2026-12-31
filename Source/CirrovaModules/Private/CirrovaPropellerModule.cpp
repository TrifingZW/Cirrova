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

	const FName CumulativeAngleOutput(TEXT("CumulativeAngleRad"));
	const FName ShaftOmegaOutput(TEXT("ShaftOmegaRadPerSec"));
	const FName ThrustOutput(TEXT("ThrustN"));
	const FName LoadTorqueOutput(TEXT("LoadTorqueNm"));

	bool IsPropellerTriggered(const FCirrovaModuleContext& Context)
	{
		const FCirrovaModulePortSample* Sample = Context.FindSignalInput(FName(TEXT("Trigger")));
		if (!Sample || !Sample->bValid || !FMath::IsFinite(Sample->Value)) { return false; }
		return FMath::Clamp(Sample->Value, 0.0f, 1.0f) > 0.5f;
	}

	const FCirrovaModuleShaftSample* FindPropellerShaft(const FCirrovaModuleContext& Context)
	{
		for (const FCirrovaModuleShaftSample& Sample : Context.Shafts)
		{
			if (Sample.Name == FName(TEXT("Shaft"))) { return &Sample; }
		}
		return Context.FindShaft(0);
	}

	void AddPropellerOutputSchemas(TArray<FCirrovaModuleOutputSchema>& Out)
	{
		FCirrovaModuleOutputSchema CumulativeAngle;
		CumulativeAngle.Key = CumulativeAngleOutput;
		CumulativeAngle.Phase = ECirrovaSamplePhase::PostSolveResult;
		CumulativeAngle.Unit = ECirrovaOutputUnit::Radians;
		CumulativeAngle.bContinuous = true;
		CumulativeAngle.bRequiresConnection = true;
		CumulativeAngle.Semantics = TEXT("按步后轴角速度累计的轴转角（rad，连续不环绕）");
		Out.Add(MoveTemp(CumulativeAngle));

		FCirrovaModuleOutputSchema ShaftOmega;
		ShaftOmega.Key = ShaftOmegaOutput;
		ShaftOmega.Phase = ECirrovaSamplePhase::PostSolveResult;
		ShaftOmega.Unit = ECirrovaOutputUnit::RadiansPerSecond;
		ShaftOmega.bContinuous = true;
		ShaftOmega.bRequiresConnection = true;
		ShaftOmega.Semantics = TEXT("求解后实际轴角速度（rad/s）");
		Out.Add(MoveTemp(ShaftOmega));

		FCirrovaModuleOutputSchema Thrust;
		Thrust.Key = ThrustOutput;
		Thrust.Phase = ECirrovaSamplePhase::PreSolveInput;
		Thrust.Unit = ECirrovaOutputUnit::Newtons;
		Thrust.bContinuous = true;
		Thrust.bRequiresConnection = false;
		Thrust.Semantics = TEXT("本步按步前轴速提交的推力命令（N）");
		Out.Add(MoveTemp(Thrust));

		FCirrovaModuleOutputSchema LoadTorque;
		LoadTorque.Key = LoadTorqueOutput;
		LoadTorque.Phase = ECirrovaSamplePhase::PreSolveInput;
		LoadTorque.Unit = ECirrovaOutputUnit::NewtonMeters;
		LoadTorque.bContinuous = true;
		LoadTorque.bRequiresConnection = false;
		LoadTorque.Semantics = TEXT("本步按步前轴速提交的负载扭矩命令（N·m）");
		Out.Add(MoveTemp(LoadTorque));
	}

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
	// 端口声明顺序：0 Trigger，1 Shaft。
	constexpr int32 PropellerShaftPortSlot = 1;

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
			const bool bUsableStep = FCirrovaMountedForce::IsUsableStep(Context);
			bLastStepUsable = bUsableStep;
			if (!bUsableStep)
			{
				return;
			}

			const FCirrovaModuleShaftSample* ShaftSample = FindPropellerShaft(Context);
			const bool bShaftConnected = ShaftSample && ShaftSample->bConnected;
			const float ShaftOmegaRad = bShaftConnected ? ShaftSample->OmegaRad : 0.0f;
			bLastShaftDrive = bShaftConnected;
			LastThrustN = 0.0f;
			LastLoadTorqueNm = 0.0f;
			LastOmegaRad = ShaftOmegaRad;

			if (bShaftConnected)
			{
				const float Omega = ShaftOmegaRad;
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
					if (Commands.AddShaftTorqueChecked(LoadTorque, Context.ModuleIndex, PropellerShaftPortSlot).bAccepted)
					{
						LastLoadTorqueNm = LoadTorque;
					}
				}
				return;
			}

			if (IsPropellerTriggered(Context) && ThrustN > 0.0f && FMath::IsFinite(ThrustN))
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
			PostSolveOmegaRad = 0.0f;
			LastThrustN = 0.0f;
			LastLoadTorqueNm = 0.0f;
			bLastShaftDrive = false;
			bLastPostShaftConnected = false;
			CumulativeAngleRad = 0.0f;
			bCumulativeAngleValid = false;
			bLastStepUsable = false;
		}

		virtual void GetOutputDeclarations(TArray<FCirrovaModuleOutputSchema>& Out) const override
		{
			Out.Reset();
			AddPropellerOutputSchemas(Out);
		}

		virtual void GetOutputValues(TArray<FCirrovaModuleOutputValue>& Out) const override
		{
			Out.Reset();

			FCirrovaModuleOutputValue CumulativeAngle;
			CumulativeAngle.Key = CumulativeAngleOutput;
			CumulativeAngle.Value = CumulativeAngleRad;
			CumulativeAngle.Unit = ECirrovaOutputUnit::Radians;
			CumulativeAngle.Phase = ECirrovaSamplePhase::PostSolveResult;
			CumulativeAngle.bValid = bCumulativeAngleValid && bLastPostShaftConnected;
			Out.Add(CumulativeAngle);

			FCirrovaModuleOutputValue ShaftOmega;
			ShaftOmega.Key = ShaftOmegaOutput;
			ShaftOmega.Value = bLastPostShaftConnected ? PostSolveOmegaRad : 0.0f;
			ShaftOmega.Unit = ECirrovaOutputUnit::RadiansPerSecond;
			ShaftOmega.Phase = ECirrovaSamplePhase::PostSolveResult;
			ShaftOmega.bValid = bLastStepUsable && bLastPostShaftConnected && FMath::IsFinite(PostSolveOmegaRad);
			Out.Add(ShaftOmega);

			FCirrovaModuleOutputValue Thrust;
			Thrust.Key = ThrustOutput;
			Thrust.Value = LastThrustN;
			Thrust.Unit = ECirrovaOutputUnit::Newtons;
			Thrust.Phase = ECirrovaSamplePhase::PreSolveInput;
			Thrust.bValid = bLastStepUsable;
			Out.Add(Thrust);

			FCirrovaModuleOutputValue LoadTorque;
			LoadTorque.Key = LoadTorqueOutput;
			LoadTorque.Value = LastLoadTorqueNm;
			LoadTorque.Unit = ECirrovaOutputUnit::NewtonMeters;
			LoadTorque.Phase = ECirrovaSamplePhase::PreSolveInput;
			LoadTorque.bValid = bLastStepUsable;
			Out.Add(LoadTorque);
		}

		virtual void SamplePostSolveOutputs(
			FCirrovaModuleContext& Context,
			TArray<FCirrovaModuleOutputValue>& Out
		) override
		{
			bool bConnected = false;
			float Omega = 0.0f;
			if (const FCirrovaModuleShaftSample* ShaftSample = FindPropellerShaft(Context))
			{
				bConnected = ShaftSample->bConnected;
				Omega = bConnected ? ShaftSample->OmegaRad : 0.0f;
			}
			bConnected = bConnected && FMath::IsFinite(Omega);
			bLastPostShaftConnected = bConnected;
			PostSolveOmegaRad = bConnected ? Omega : 0.0f;
			if (bConnected && FMath::IsFinite(Context.DeltaTime) && Context.DeltaTime > 0.0f)
			{
				const double NextAngle = static_cast<double>(CumulativeAngleRad)
					+ static_cast<double>(Omega) * static_cast<double>(Context.DeltaTime);
				const float NextAngleFloat = static_cast<float>(NextAngle);
				if (FMath::IsFinite(NextAngleFloat)
					&& FMath::Abs(NextAngle) <= static_cast<double>(TNumericLimits<float>::Max()))
				{
					CumulativeAngleRad = NextAngleFloat;
					bCumulativeAngleValid = true;
				}
				else
				{
					bCumulativeAngleValid = false;
				}
			}
			else
			{
				bCumulativeAngleValid = false;
			}
			LastOmegaRad = bConnected ? Omega : 0.0f;
			GetOutputValues(Out);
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
		float PostSolveOmegaRad = 0.0f;
		float LastThrustN = 0.0f;
		float LastLoadTorqueNm = 0.0f;
		float CumulativeAngleRad = 0.0f;
		bool bLastShaftDrive = false;
		bool bLastPostShaftConnected = false;
		bool bCumulativeAngleValid = false;
		bool bLastStepUsable = false;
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

	AddPropellerOutputSchemas(Descriptor.Outputs);

	Registry.Register(
		Descriptor,
		[](const FCirrovaModuleConfig& Config) -> TUniquePtr<FCirrovaModuleExecutor>
		{
			return MakeUnique<FPropellerModule>(Config);
		}
	);
}
