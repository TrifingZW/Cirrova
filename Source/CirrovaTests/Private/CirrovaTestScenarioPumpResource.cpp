#include "CirrovaTestScenarios.h"

#include "CirrovaModuleRegistry.h"
#include "CirrovaPresentationBinding.h"
#include "CirrovaTestPresentationTargets.h"
#include "CirrovaTestPumpExample.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "Components/AudioComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SceneComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/StrongObjectPtr.h"

#include <limits>

namespace
{
	constexpr float PumpExpectedLoadTorqueNm = -0.795774715f;
	constexpr float PumpTargetOmegaRadPerSec = 125.663706f;

	const FName PumpParamDisplacement(TEXT("DisplacementM3PerRev"));
	const FName PumpParamPressureDelta(TEXT("PressureDeltaPa"));
	const FName PumpParamVolumetricEfficiency(TEXT("VolumetricEfficiency"));
	const FName PumpParamMechanicalEfficiency(TEXT("MechanicalEfficiency"));
	const FName GoParamTargetOmega(TEXT("TargetOmegaRadPerSec"));
	const FName GoParamMaxTorque(TEXT("MaxTorqueNm"));
	const FName GoParamProportionalGain(TEXT("ProportionalGain"));
	const FName GoParamIntegralGain(TEXT("IntegralGain"));

	FCirrovaGraphModule MakePumpGraphModule(
		const int64 StableId,
		const float PressureDeltaPa,
		const float DisplacementM3PerRev = 5.0e-5f,
		const float VolumetricEfficiency = 1.0f,
		const float MechanicalEfficiency = 1.0f
	)
	{
		FCirrovaGraphModule Module;
		Module.StableId = StableId;
		Module.TypeId = FName(TEXT("Pump"));
		Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
		Module.LocalTransform = FTransform::Identity;
		Module.Parameters.Add(PumpParamDisplacement, DisplacementM3PerRev);
		Module.Parameters.Add(PumpParamPressureDelta, PressureDeltaPa);
		Module.Parameters.Add(PumpParamVolumetricEfficiency, VolumetricEfficiency);
		Module.Parameters.Add(PumpParamMechanicalEfficiency, MechanicalEfficiency);
		return Module;
	}

	FCirrovaGraphModule MakeGovernorGraphModule(
		const int64 StableId,
		const float TargetOmegaRadPerSec,
		const float ProportionalGain,
		const float IntegralGain,
		const float MaxTorqueNm
	)
	{
		FCirrovaGraphModule Module;
		Module.StableId = StableId;
		Module.TypeId = FName(TEXT("PumpGovernor"));
		Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
		Module.LocalTransform = FTransform::Identity;
		Module.Parameters.Add(GoParamTargetOmega, TargetOmegaRadPerSec);
		Module.Parameters.Add(GoParamMaxTorque, MaxTorqueNm);
		Module.Parameters.Add(GoParamProportionalGain, ProportionalGain);
		Module.Parameters.Add(GoParamIntegralGain, IntegralGain);
		return Module;
	}

	FCirrovaGraphModule MakeHogGraphModule(const int64 StableId)
	{
		FCirrovaGraphModule Module;
		Module.StableId = StableId;
		Module.TypeId = FName(TEXT("PumpBudgetHog"));
		Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
		Module.LocalTransform = FTransform::Identity;
		return Module;
	}

	void AddSource(FCirrovaModuleGraphDocument& Doc, const int64 StableId, const FName Channel)
	{
		FCirrovaGraphSource& Source = Doc.Sources.AddDefaulted_GetRef();
		Source.StableId = StableId;
		Source.Channel = Channel;
	}

	void AddAnchor(FCirrovaModuleGraphDocument& Doc, const int64 StableId, const FName Anchor)
	{
		FCirrovaGraphAnchor& Entry = Doc.Anchors.AddDefaulted_GetRef();
		Entry.StableId = StableId;
		Entry.Anchor = Anchor;
	}

	void AddEdge(
		FCirrovaModuleGraphDocument& Doc,
		const int64 EdgeId,
		const int64 SourceNodeId,
		const FName SourcePort,
		const int64 TargetNodeId,
		const FName TargetPort
	)
	{
		FCirrovaGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
		Edge.StableId = EdgeId;
		Edge.Source.NodeId = SourceNodeId;
		Edge.Source.Port = SourcePort;
		Edge.Target.NodeId = TargetNodeId;
		Edge.Target.Port = TargetPort;
	}

	FCirrovaModuleGraphDocument MakeSinglePumpDocument(
		const int64 AssemblyId,
		const int64 PumpId,
		const float PressureDeltaPa,
		const FName SourceChannel,
		const bool bWithGovernor = false,
		const int64 GovernorId = 0,
		const float GovernorTargetOmega = PumpTargetOmegaRadPerSec,
		const float GovernorKp = 20.0f,
		const float GovernorKi = 5.0f,
		const float GovernorMaxTorque = 100.0f
	)
	{
		FCirrovaModuleGraphDocument Doc;
		Doc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
		Doc.AssemblyId = AssemblyId;
		AddSource(Doc, 1, SourceChannel);
		AddAnchor(Doc, 101, FName(TEXT("Pto1")));
		if (bWithGovernor) { AddAnchor(Doc, 102, FName(TEXT("Pto2"))); }
		Doc.Modules.Add(MakePumpGraphModule(PumpId, PressureDeltaPa));
		if (bWithGovernor) { Doc.Modules.Add(MakeGovernorGraphModule(GovernorId, GovernorTargetOmega, GovernorKp, GovernorKi, GovernorMaxTorque)); }
		AddEdge(Doc, 1, 1, CirrovaModuleGraph::SourcePort, PumpId, FName(TEXT("Trigger")));
		AddEdge(Doc, 2, 101, CirrovaModuleGraph::ShaftPort, PumpId, FName(TEXT("Shaft")));
		if (bWithGovernor)
		{
			AddEdge(Doc, 3, 102, CirrovaModuleGraph::ShaftPort, GovernorId, FName(TEXT("Shaft")));
		}
		return Doc;
	}

	FCirrovaModuleGraphDocument MakeDualPumpDocument(
		const int64 AssemblyId,
		const int64 PumpAId,
		const int64 PumpBId,
		const int64 GovernorId,
		const FName ChannelA,
		const FName ChannelB
	)
	{
		FCirrovaModuleGraphDocument Doc;
		Doc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
		Doc.AssemblyId = AssemblyId;
		AddSource(Doc, 1, ChannelA);
		AddSource(Doc, 2, ChannelB);
		AddAnchor(Doc, 101, FName(TEXT("Pto1")));
		AddAnchor(Doc, 102, FName(TEXT("Pto2")));
		AddAnchor(Doc, 103, FName(TEXT("Pto3")));
		Doc.Modules.Add(MakePumpGraphModule(PumpAId, 100000.0f));
		Doc.Modules.Add(MakePumpGraphModule(PumpBId, 100000.0f));
		Doc.Modules.Add(MakeGovernorGraphModule(GovernorId, 30.0f, 20.0f, 5.0f, 100.0f));
		AddEdge(Doc, 1, 1, CirrovaModuleGraph::SourcePort, PumpAId, FName(TEXT("Trigger")));
		AddEdge(Doc, 2, 101, CirrovaModuleGraph::ShaftPort, PumpAId, FName(TEXT("Shaft")));
		AddEdge(Doc, 3, 2, CirrovaModuleGraph::SourcePort, PumpBId, FName(TEXT("Trigger")));
		AddEdge(Doc, 4, 102, CirrovaModuleGraph::ShaftPort, PumpBId, FName(TEXT("Shaft")));
		AddEdge(Doc, 5, 103, CirrovaModuleGraph::ShaftPort, GovernorId, FName(TEXT("Shaft")));
		return Doc;
	}

	ACirrovaTestVehicle* SpawnPumpVehicle(
		FCirrovaTestHarness& Harness,
		const float MotorMaxTorque,
		const float MotorMaxRPM,
		const float MotorInertia,
		const FVector& HorizontalOffset = FVector::ZeroVector
	)
	{
		FCirrovaTestVehicleSetup Setup;
		Setup.bEnableAerodynamics = false;
		Setup.bUseNativeSuspension = false;
		Setup.ChassisMassKg = 1000.0f;
		Setup.CustomizeComponent = [MotorMaxTorque, MotorMaxRPM, MotorInertia](UCirrovaVehicleComponent& Vehicle)
		{
			Vehicle.bUseMotor = true;
			Vehicle.MotorMaxTorque = MotorMaxTorque;
			Vehicle.MotorMaxRPM = MotorMaxRPM;
			Vehicle.MotorInertia = MotorInertia;
			Vehicle.bUseClutch = false;
			Vehicle.bUseEngineBrakingCurve = false;
			Vehicle.bEnableAerodynamics = false;
		};
		const FTransform Pose(Harness.GetTestOrigin() + HorizontalOffset + FVector(0.0f, 0.0f, 5000.0f));
		ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
		if (Rig)
		{
			if (UPrimitiveComponent* Chassis = Rig->GetChassis())
			{
				Chassis->SetEnableGravity(false);
			}
			Rig->ZeroMotion();
			Rig->KeepAwake();
			Rig->SetInputs(0.0f, 0.0f, 0.0f, 0);
		}
		return Rig;
	}

	UTestTankOwner* CreateTankOwner(AActor* Outer, const float CapacityM3, const TCHAR* Name)
	{
		UTestTankOwner* Tank = NewObject<UTestTankOwner>(Outer, Name);
		if (Tank) { Tank->Initialize(CapacityM3); }
		return Tank;
	}

	UTestPumpTankManagerBehavior* CreateManagerTemplate(
		AActor* Outer,
		UTestTankOwner* Tank,
		const TArray<int64>& PumpStableIds,
		const TArray<FName>& PumpEnableChannels,
		const float MaxPerPumpPerWindowM3
	)
	{
		UTestPumpTankManagerBehavior* Manager = NewObject<UTestPumpTankManagerBehavior>(Outer);
		if (!Manager) { return nullptr; }
		Manager->BehaviorId = FName(TEXT("PumpTankManager"));
		Manager->TargetModuleType = FName(TEXT("PumpTankManagerScope"));
		Manager->TargetModuleStableId = 0;
		Manager->Order = 0;
		Manager->bRequiresPhysicsModule = false;
		Manager->RequiredCapabilities = 0;
		Manager->TankOwner = Tank;
		Manager->PumpStableIds = PumpStableIds;
		Manager->PumpEnableChannels = PumpEnableChannels;
		Manager->MaxPerPumpPerWindowM3 = MaxPerPumpPerWindowM3;
		return Manager;
	}

	bool ReadValidOutput(
		UCirrovaVehicleComponent* Component,
		const int64 StableId,
		const TCHAR* Key,
		FCirrovaModuleOutputValue& OutValue
	)
	{
		FCirrovaModuleOutputValue Value;
		if (!Component || !Component->TryGetModuleOutputValue(StableId, FName(Key), Value)) { return false; }
		if (!Value.bValid) { return false; }
		OutValue = Value;
		return true;
	}

	const FCirrovaGtModuleOutput* FindPlanModuleOutput(
		const FCirrovaGtPlan& Plan,
		const FName ModuleType,
		const FName Key
	)
	{
		for (const FCirrovaGtModuleOutput& Output : Plan.ModuleOutputs)
		{
			if (Output.ModuleType == ModuleType && Output.Key == Key) { return &Output; }
		}
		return nullptr;
	}

	const FCirrovaModuleOutputSchema* FindDescriptorOutput(
		const FCirrovaModuleTypeDescriptor& Descriptor,
		const TCHAR* Key
	)
	{
		for (const FCirrovaModuleOutputSchema& Schema : Descriptor.Outputs)
		{
			if (Schema.Key == FName(Key)) { return &Schema; }
		}
		return nullptr;
	}

	const FCirrovaModuleOutputValue* FindValue(
		const TArray<FCirrovaModuleOutputValue>& Outputs,
		const FName Key
	)
	{
		for (const FCirrovaModuleOutputValue& Value : Outputs)
		{
			if (Value.Key == Key) { return &Value; }
		}
		return nullptr;
	}

	float ReadOutputOrZero(
		UCirrovaVehicleComponent* Component,
		const int64 StableId,
		const TCHAR* Key,
		bool* bOutValid = nullptr
	)
	{
		FCirrovaModuleOutputValue Value;
		const bool bValid = ReadValidOutput(Component, StableId, Key, Value);
		if (bOutValid) { *bOutValid = bValid; }
		return bValid ? Value.Value : 0.0f;
	}

	bool HasPresentationError(const TArray<FCirrovaPresentationDiagnostic>& Diagnostics)
	{
		for (const FCirrovaPresentationDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { return true; }
		}
		return false;
	}

	FString DescribePresentationErrors(const TArray<FCirrovaPresentationDiagnostic>& Diagnostics)
	{
		FString Text;
		for (const FCirrovaPresentationDiagnostic& Diagnostic : Diagnostics)
		{
			if (!Diagnostic.IsError()) { continue; }
			if (!Text.IsEmpty()) { Text += TEXT("; "); }
			Text += FString::Printf(TEXT("%s(%s)"), *Diagnostic.Code.ToString(), *Diagnostic.Message);
		}
		return Text;
	}

#pragma region T135 Pump Model, Command Receipts, Executor Substep and Tank Ledger

	class FT135PumpModelLedgerScenario final : public FCirrovaTestScenario
	{
	public:
		FT135PumpModelLedgerScenario() : FCirrovaTestScenario(TEXT("T135"), 10.0f) {}

	private:
		static FCirrovaModuleContext MakeContext(
			const float Omega,
			const float DeltaTime,
			const bool bTriggered = true,
			const bool bShaftConnected = true,
			const uint64 HostCapabilities = CirrovaHostCapability::Default
		)
		{
			FCirrovaModuleContext Context;
			Context.DeltaTime = DeltaTime;
			Context.ModuleIndex = 0;
			Context.bTriggered = bTriggered;
			Context.TriggerLevel = bTriggered ? 1.0f : 0.0f;
			Context.HostCapabilities = HostCapabilities;
			Context.bShaftConnected = bShaftConnected;
			Context.ShaftOmegaRad = Omega;
			FCirrovaModuleShaftSample Sample;
			Sample.Name = FName(TEXT("Shaft"));
			Sample.Slot = 1;
			Sample.bConnected = bShaftConnected;
			Sample.OmegaRad = Omega;
			Context.Shafts.Add(Sample);
			return Context;
		}

		static FCirrovaModuleSubstepContext MakeSubstep(
			const float Omega,
			const float DeltaTime,
			const bool bLoadApplied,
			const bool bHostCapable = true,
			const bool bShaftConnected = true
		)
		{
			FCirrovaModuleSubstepContext Context;
			Context.DeltaTime = DeltaTime;
			Context.ModuleIndex = 0;
			Context.ShaftPortName = FName(TEXT("Shaft"));
			Context.ShaftSlot = 1;
			Context.bShaftConnected = bShaftConnected;
			Context.ShaftOmegaRad = Omega;
			Context.bLoadApplied = bLoadApplied;
			Context.bHostCapable = bHostCapable;
			return Context;
		}

		void CheckModelAndSchema()
		{
			CirrovaTestPump::FPumpParams Params;
			FString Error;
			AddCheck(CirrovaTestPump::ValidateParams(Params, &Error), TEXT("T135 default pump params invalid: ") + Error);
			AddCheck(FMath::Abs(CirrovaTestPump::LoadTorqueNm(Params) - PumpExpectedLoadTorqueNm) < 1.0e-5f,
				TEXT("T135 load torque formula mismatch"));
			AddCheck(FMath::Abs(CirrovaTestPump::EffectiveVolumeM3(Params, 2.0f * PI) - 5.0e-5f) < 1.0e-8f,
				TEXT("T135 effective volume formula mismatch"));
			AddCheck(FMath::Abs(CirrovaTestPump::CubicMetersToLiters(0.001f) - 1.0f) < 1.0e-6f,
				TEXT("T135 cubic meters to liters conversion mismatch"));

			CirrovaTestPump::FPumpParams HalfVolumetric = Params;
			HalfVolumetric.VolumetricEfficiency = 0.5f;
			AddCheck(FMath::Abs(CirrovaTestPump::EffectiveVolumeM3(HalfVolumetric, 2.0f * PI) - 2.5e-5f) < 1.0e-8f,
				TEXT("T135 volumetric efficiency did not scale volume"));
			CirrovaTestPump::FPumpParams HalfMechanical = Params;
			HalfMechanical.MechanicalEfficiency = 0.5f;
			AddCheck(FMath::Abs(CirrovaTestPump::LoadTorqueNm(HalfMechanical)
				- 2.0f * PumpExpectedLoadTorqueNm) < 1.0e-5f,
				TEXT("T135 mechanical efficiency did not scale load torque"));

			const float NaN = std::numeric_limits<float>::quiet_NaN();
			CirrovaTestPump::FPumpParams Invalid = Params;
			Invalid.DisplacementM3PerRev = 0.0f;
			AddCheck(!CirrovaTestPump::ValidateParams(Invalid), TEXT("T135 rejected zero displacement"));
			Invalid = Params; Invalid.PressureDeltaPa = -1.0f;
			AddCheck(!CirrovaTestPump::ValidateParams(Invalid), TEXT("T135 rejected negative pressure delta"));
			Invalid = Params; Invalid.VolumetricEfficiency = 0.0f;
			AddCheck(!CirrovaTestPump::ValidateParams(Invalid), TEXT("T135 rejected zero volumetric efficiency"));
			Invalid = Params; Invalid.VolumetricEfficiency = 1.0001f;
			AddCheck(!CirrovaTestPump::ValidateParams(Invalid), TEXT("T135 rejected volumetric efficiency above 1"));
			Invalid = Params; Invalid.MechanicalEfficiency = 0.0f;
			AddCheck(!CirrovaTestPump::ValidateParams(Invalid), TEXT("T135 rejected zero mechanical efficiency"));
			Invalid = Params; Invalid.MechanicalEfficiency = 1.0001f;
			AddCheck(!CirrovaTestPump::ValidateParams(Invalid), TEXT("T135 rejected mechanical efficiency above 1"));
			Invalid = Params; Invalid.VolumetricEfficiency = NaN;
			AddCheck(!CirrovaTestPump::ValidateParams(Invalid), TEXT("T135 rejected NaN volumetric efficiency"));
			Invalid = Params; Invalid.MechanicalEfficiency = std::numeric_limits<float>::infinity();
			AddCheck(!CirrovaTestPump::ValidateParams(Invalid), TEXT("T135 rejected infinite mechanical efficiency"));

			RegisterTestPumpExampleModules();
			FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
			FCirrovaModuleTypeDescriptor Descriptor;
			AddCheck(Registry.GetDescriptor(FName(TEXT("Pump")), Descriptor),
				TEXT("T135 Pump descriptor not registered"));
			bool bHasTrigger = false;
			bool bHasShaft = false;
			for (const FCirrovaPortSchema& Port : Descriptor.Ports)
			{
				if (Port.Name == FName(TEXT("Trigger"))
					&& Port.Domain == CirrovaContainer::EDomain::SignalScalar
					&& Port.Direction == CirrovaContainer::EDirection::Input)
				{
					bHasTrigger = true;
				}
				if (Port.Name == FName(TEXT("Shaft"))
					&& Port.Domain == CirrovaContainer::EDomain::Rotational1D)
				{
					bHasShaft = true;
				}
			}
			AddCheck(bHasTrigger && bHasShaft, TEXT("T135 Pump ports missing Trigger/Shaft"));
			AddCheck(Descriptor.Outputs.Num() == 9,
				TEXT("T135 Pump output schema count mismatch: ") + FString::FromInt(Descriptor.Outputs.Num()));
			const auto CheckSchema = [this, &Descriptor](
				const TCHAR* Key,
				const ECirrovaSamplePhase Phase,
				const ECirrovaOutputUnit Unit,
				const bool bRequiresConnection)
			{
				const FCirrovaModuleOutputSchema* Schema = FindDescriptorOutput(Descriptor, Key);
				AddCheck(Schema && Schema->Phase == Phase && Schema->Unit == Unit
					&& Schema->bRequiresConnection == bRequiresConnection,
					FString::Printf(TEXT("T135 Pump output schema mismatch for %s"), Key));
			};
			CheckSchema(TEXT("ShaftOmegaRadPerSec"), ECirrovaSamplePhase::PostSolveResult,
				ECirrovaOutputUnit::RadiansPerSecond, true);
			CheckSchema(TEXT("CumulativeShaftAngleRad"), ECirrovaSamplePhase::PostSolveResult,
				ECirrovaOutputUnit::Radians, true);
			CheckSchema(TEXT("EffectiveAngleRad"), ECirrovaSamplePhase::PostSolveResult,
				ECirrovaOutputUnit::Radians, true);
			CheckSchema(TEXT("StepProducedVolumeM3"), ECirrovaSamplePhase::PostSolveResult,
				ECirrovaOutputUnit::CubicMeters, true);
			CheckSchema(TEXT("CumulativeVolumeM3"), ECirrovaSamplePhase::PostSolveResult,
				ECirrovaOutputUnit::CubicMeters, true);
			CheckSchema(TEXT("FlowM3PerSec"), ECirrovaSamplePhase::PostSolveResult,
				ECirrovaOutputUnit::CubicMetersPerSecond, true);
			CheckSchema(TEXT("LoadTorqueNm"), ECirrovaSamplePhase::PreSolveInput,
				ECirrovaOutputUnit::NewtonMeters, true);
			CheckSchema(TEXT("MechanicalPowerW"), ECirrovaSamplePhase::PostSolveResult,
				ECirrovaOutputUnit::Watts, true);
			CheckSchema(TEXT("Active"), ECirrovaSamplePhase::PostSolveResult,
				ECirrovaOutputUnit::Bool, false);

			FCirrovaParameterSchema EfficiencySchema;
			AddCheck(Registry.GetParameterSchema(FName(TEXT("Pump")), PumpParamVolumetricEfficiency, EfficiencySchema)
				&& EfficiencySchema.bExclusiveMin && !EfficiencySchema.bExclusiveMax,
				TEXT("T135 VolumetricEfficiency schema must be exclusive-min"));
			const auto CheckParameters = [this, &Registry](const float PressureDelta, const float Displacement,
				const float Volumetric, const float Mechanical, const bool bExpected, const TCHAR* Label)
			{
				TMap<FName, float> Parameters;
				Parameters.Add(PumpParamPressureDelta, PressureDelta);
				Parameters.Add(PumpParamDisplacement, Displacement);
				Parameters.Add(PumpParamVolumetricEfficiency, Volumetric);
				Parameters.Add(PumpParamMechanicalEfficiency, Mechanical);
				FString Error;
				const bool bResult = Registry.ValidateParameters(FName(TEXT("Pump")), Parameters, Error);
				AddCheck(bResult == bExpected, FString::Printf(TEXT("T135 %s parameter validation mismatch: %s"),
					Label, *Error));
			};
			CheckParameters(100000.0f, 5.0e-5f, 1.0f, 1.0f, true, TEXT("valid"));
			CheckParameters(100000.0f, 5.0e-5f, 0.0f, 1.0f, false, TEXT("eta_v=0"));
			CheckParameters(100000.0f, 5.0e-5f, 1.0001f, 1.0f, false, TEXT("eta_v>1"));
			CheckParameters(100000.0f, 5.0e-5f, 1.0f, 0.0f, false, TEXT("eta_m=0"));
			CheckParameters(100000.0f, 5.0e-5f, 1.0f, 1.0001f, false, TEXT("eta_m>1"));
			CheckParameters(100000.0f, 0.0f, 1.0f, 1.0f, false, TEXT("D=0"));
			CheckParameters(-1.0f, 5.0e-5f, 1.0f, 1.0f, false, TEXT("dp<0"));
			CheckParameters(100000.0f, 5.0e-5f, NaN, 1.0f, false, TEXT("eta_v=NaN"));
			{
				TMap<FName, float> Parameters;
				Parameters.Add(PumpParamDisplacement, 5.0e-5f);
				Parameters.Add(FName(TEXT("UnknownKey")), 1.0f);
				FString UnknownError;
				AddCheck(!Registry.ValidateParameters(FName(TEXT("Pump")), Parameters, UnknownError),
					TEXT("T135 unknown parameter should be rejected"));
			}
		}

		void CheckCommandReceipts()
		{
			FCirrovaCommandBuffer Buffer;
			Buffer.SetBudget(1);
			const FCirrovaCommandReceipt First = Buffer.AddShaftTorqueChecked(-1.0f, 3, INDEX_NONE);
			AddCheck(First.bAccepted && !First.bBudgetExceeded && !First.bRejectedInvalidInput
				&& First.CommandIndex == 0, TEXT("T135 first shaft torque command not accepted"));
			const FCirrovaCommandReceipt Second = Buffer.AddShaftTorqueChecked(-1.0f, 3, INDEX_NONE);
			AddCheck(!Second.bAccepted && Second.bBudgetExceeded && !Second.bRejectedInvalidInput
				&& Second.CommandIndex == INDEX_NONE, TEXT("T135 budget exceeded receipt mismatch"));
			AddCheck(Buffer.IsOverBudget() && Buffer.GetShaftTorques().Num() == 1,
				TEXT("T135 command buffer state after budget rejection mismatch"));

			FCirrovaCommandBuffer LegacyBuffer;
			LegacyBuffer.SetBudget(1);
			AddCheck(LegacyBuffer.AddShaftTorque(-2.0f, 0), TEXT("T135 legacy AddShaftTorque first call rejected"));
			AddCheck(!LegacyBuffer.AddShaftTorque(-2.0f, 0), TEXT("T135 legacy AddShaftTorque second call should fail"));

			FCirrovaCommandBuffer InvalidBuffer;
			const float NaN = std::numeric_limits<float>::quiet_NaN();
			const FCirrovaCommandReceipt Zero = InvalidBuffer.AddShaftTorqueChecked(0.0f, 0, INDEX_NONE);
			AddCheck(!Zero.bAccepted && Zero.bRejectedInvalidInput && !Zero.bBudgetExceeded,
				TEXT("T135 zero torque should be rejected as invalid input"));
			const FCirrovaCommandReceipt NonFinite = InvalidBuffer.AddShaftTorqueChecked(NaN, 0, INDEX_NONE);
			AddCheck(!NonFinite.bAccepted && NonFinite.bRejectedInvalidInput,
				TEXT("T135 NaN torque should be rejected as invalid input"));
			const FCirrovaCommandReceipt BadSlot = InvalidBuffer.AddShaftTorqueChecked(-1.0f, 0, -2);
			AddCheck(!BadSlot.bAccepted && BadSlot.bRejectedInvalidInput,
				TEXT("T135 negative target shaft slot should be rejected as invalid input"));
			AddCheck(InvalidBuffer.Num() == 0, TEXT("T135 invalid commands were enqueued"));
		}

		void CheckPumpExecutor()
		{
			FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
			const auto CreateExecutor = [this, &Registry](const float PressureDelta)
			{
				FCirrovaModuleConfig Config;
				Config.TypeId = FName(TEXT("Pump"));
				Config.StableId = 1;
				Config.Parameters.Add(PumpParamDisplacement, 5.0e-5f);
				Config.Parameters.Add(PumpParamPressureDelta, PressureDelta);
				Config.Parameters.Add(PumpParamVolumetricEfficiency, 1.0f);
				Config.Parameters.Add(PumpParamMechanicalEfficiency, 1.0f);
				TUniquePtr<FCirrovaModuleExecutor> Executor = Registry.Create(Config);
				AddCheck(Executor.IsValid(), TEXT("T135 failed to create Pump executor"));
				return Executor;
			};

			{
				FCirrovaModuleConfig InvalidConfig;
				InvalidConfig.TypeId = FName(TEXT("Pump"));
				InvalidConfig.Parameters.Add(PumpParamVolumetricEfficiency, 0.0f);
				AddCheck(!Registry.Create(InvalidConfig).IsValid(),
					TEXT("T135 invalid pump parameters should not create executor"));
			}

			// 1) 正常逐子步采样：两次不同轴速子步之和，不等于“步后轴速 × 整步”。
			{
				TUniquePtr<FCirrovaModuleExecutor> Executor = CreateExecutor(100000.0f);
				if (!Executor.IsValid()) { return; }
				FCirrovaCommandBuffer Commands;
				const FCirrovaModuleContext Context = MakeContext(PumpTargetOmegaRadPerSec, 1.0f / 60.0f);
				Executor->PreSolve(Context, Commands);
				AddCheck(Commands.GetShaftTorques().Num() == 1,
					TEXT("T135 Pump PreSolve did not submit one load torque"));
				if (Commands.GetShaftTorques().Num() == 1)
				{
					AddCheck(FMath::Abs(Commands.GetShaftTorques()[0].TorqueNm - PumpExpectedLoadTorqueNm) < 1.0e-5f,
						TEXT("T135 Submitted load torque does not match formula"));
				}
				Executor->OnPhysicsSubstep(MakeSubstep(100.0f, 1.0f / 120.0f, true));
				Executor->OnPhysicsSubstep(MakeSubstep(200.0f, 1.0f / 120.0f, true));
				FCirrovaModuleContext SampleContext = Context;
				SampleContext.DeltaTime = 1.0f / 60.0f;
				TArray<FCirrovaModuleOutputValue> Outputs;
				Executor->SamplePostSolveOutputs(SampleContext, Outputs);
				const float ExpectedVolume = 5.0e-5f * (100.0f / 120.0f + 200.0f / 120.0f) / (2.0f * PI);
				const float WrongWholeStepVolume = 5.0e-5f * 200.0f / 60.0f / (2.0f * PI);
				const FCirrovaModuleOutputValue* Cumulative = FindValue(Outputs, FName(TEXT("CumulativeVolumeM3")));
				const FCirrovaModuleOutputValue* StepVolume = FindValue(Outputs, FName(TEXT("StepProducedVolumeM3")));
				const FCirrovaModuleOutputValue* Flow = FindValue(Outputs, FName(TEXT("FlowM3PerSec")));
				const FCirrovaModuleOutputValue* Effective = FindValue(Outputs, FName(TEXT("EffectiveAngleRad")));
				const FCirrovaModuleOutputValue* ShaftAngle = FindValue(Outputs, FName(TEXT("CumulativeShaftAngleRad")));
				const FCirrovaModuleOutputValue* Omega = FindValue(Outputs, FName(TEXT("ShaftOmegaRadPerSec")));
				const FCirrovaModuleOutputValue* Load = FindValue(Outputs, FName(TEXT("LoadTorqueNm")));
				const FCirrovaModuleOutputValue* Power = FindValue(Outputs, FName(TEXT("MechanicalPowerW")));
				const FCirrovaModuleOutputValue* Active = FindValue(Outputs, FName(TEXT("Active")));
				AddCheck(Cumulative && Cumulative->bValid
					&& FMath::Abs(Cumulative->Value - ExpectedVolume) < 1.0e-7f,
					TEXT("T135 per-substep cumulative volume mismatch"));
				AddCheck(Cumulative && FMath::Abs(Cumulative->Value - WrongWholeStepVolume) > 5.0e-6f,
					TEXT("T135 cumulative volume unexpectedly equals wrong whole-step value"));
				AddCheck(StepVolume && StepVolume->bValid && FMath::Abs(StepVolume->Value - ExpectedVolume) < 1.0e-7f,
					TEXT("T135 step produced volume mismatch"));
				AddCheck(Flow && Flow->bValid && FMath::Abs(Flow->Value - ExpectedVolume / (1.0f / 60.0f)) < 1.0e-6f,
					TEXT("T135 flow mismatch"));
				AddCheck(Effective && Effective->bValid && FMath::Abs(Effective->Value - 2.5f) < 1.0e-4f,
					TEXT("T135 effective angle mismatch"));
				AddCheck(ShaftAngle && ShaftAngle->bValid && FMath::Abs(ShaftAngle->Value - 2.5f) < 1.0e-4f,
					TEXT("T135 cumulative shaft angle mismatch"));
				AddCheck(Omega && Omega->bValid && FMath::Abs(Omega->Value - 200.0f) < 1.0e-3f,
					TEXT("T135 post-solve shaft omega mismatch"));
				AddCheck(Load && Load->bValid && Load->Phase == ECirrovaSamplePhase::PreSolveInput
					&& FMath::Abs(Load->Value - PumpExpectedLoadTorqueNm) < 1.0e-5f,
					TEXT("T135 load torque output mismatch"));
				AddCheck(Power && Power->bValid && FMath::Abs(Power->Value - 159.15494f) < 1.0e-2f,
					TEXT("T135 mechanical power mismatch"));
				AddCheck(Active && Active->bValid && FMath::Abs(Active->Value - 1.0f) < 1.0e-6f,
					TEXT("T135 active output not true"));

				// 再次采样不得重复累计。
				TArray<FCirrovaModuleOutputValue> SecondOutputs;
				Executor->SamplePostSolveOutputs(SampleContext, SecondOutputs);
				const FCirrovaModuleOutputValue* SecondCumulative = FindValue(SecondOutputs, FName(TEXT("CumulativeVolumeM3")));
				const FCirrovaModuleOutputValue* SecondStep = FindValue(SecondOutputs, FName(TEXT("StepProducedVolumeM3")));
				AddCheck(SecondCumulative && FMath::Abs(SecondCumulative->Value - ExpectedVolume) < 1.0e-7f,
					TEXT("T135 second sample changed cumulative volume"));
				AddCheck(SecondStep && FMath::Abs(SecondStep->Value) < 1.0e-9f,
					TEXT("T135 second sample step volume should be zero"));
			}

			// 2) 命令预算拒绝：不得产水。
			{
				TUniquePtr<FCirrovaModuleExecutor> Executor = CreateExecutor(100000.0f);
				if (!Executor.IsValid()) { return; }
				FCirrovaCommandBuffer Commands;
				Commands.SetBudget(0);
				FCirrovaModuleContext Context = MakeContext(PumpTargetOmegaRadPerSec, 1.0f / 60.0f);
				Executor->PreSolve(Context, Commands);
				AddCheck(Commands.GetShaftTorques().IsEmpty() && Commands.IsOverBudget(),
					TEXT("T135 zero-budget buffer should reject pump load command"));
				Executor->OnPhysicsSubstep(MakeSubstep(PumpTargetOmegaRadPerSec, 1.0f / 60.0f, false));
				TArray<FCirrovaModuleOutputValue> Outputs;
				Executor->SamplePostSolveOutputs(Context, Outputs);
				const FCirrovaModuleOutputValue* Cumulative = FindValue(Outputs, FName(TEXT("CumulativeVolumeM3")));
				const FCirrovaModuleOutputValue* Flow = FindValue(Outputs, FName(TEXT("FlowM3PerSec")));
				const FCirrovaModuleOutputValue* Active = FindValue(Outputs, FName(TEXT("Active")));
				const FCirrovaModuleOutputValue* Load = FindValue(Outputs, FName(TEXT("LoadTorqueNm")));
				AddCheck(!Cumulative || !Cumulative->bValid || FMath::Abs(Cumulative->Value) < 1.0e-9f,
					TEXT("T135 rejected load command produced volume"));
				AddCheck(Flow && FMath::Abs(Flow->Value) < 1.0e-9f, TEXT("T135 rejected load command produced flow"));
				AddCheck(Active && Active->Value < 0.5f, TEXT("T135 rejected load command marked pump active"));
				AddCheck(Load && !Load->bValid, TEXT("T135 rejected load command reported valid load"));
			}

			// 3) 宿主无负载提交能力：不得产水。
			{
				TUniquePtr<FCirrovaModuleExecutor> Executor = CreateExecutor(100000.0f);
				if (!Executor.IsValid()) { return; }
				FCirrovaCommandBuffer Commands;
				FCirrovaModuleContext Context = MakeContext(
					PumpTargetOmegaRadPerSec, 1.0f / 60.0f, true, true, CirrovaHostCapability::None);
				Executor->PreSolve(Context, Commands);
				AddCheck(Commands.GetShaftTorques().IsEmpty(), TEXT("T135 no-capability host submitted torque"));
				Executor->OnPhysicsSubstep(MakeSubstep(PumpTargetOmegaRadPerSec, 1.0f / 60.0f, false, false));
				TArray<FCirrovaModuleOutputValue> Outputs;
				Executor->SamplePostSolveOutputs(Context, Outputs);
				const FCirrovaModuleOutputValue* Cumulative = FindValue(Outputs, FName(TEXT("CumulativeVolumeM3")));
				AddCheck(!Cumulative || !Cumulative->bValid || FMath::Abs(Cumulative->Value) < 1.0e-9f,
					TEXT("T135 host without Drivetrain1D capability produced volume"));
			}

			// 4) 反转与停泵：不抽水；反向不提交正扭矩驱动。
			{
				TUniquePtr<FCirrovaModuleExecutor> Executor = CreateExecutor(100000.0f);
				if (!Executor.IsValid()) { return; }
				FCirrovaCommandBuffer Commands;
				FCirrovaModuleContext ReverseContext = MakeContext(-PumpTargetOmegaRadPerSec, 1.0f / 60.0f);
				Executor->PreSolve(ReverseContext, Commands);
				AddCheck(Commands.GetShaftTorques().IsEmpty(), TEXT("T135 reverse rotation submitted load torque"));
				Executor->OnPhysicsSubstep(MakeSubstep(-PumpTargetOmegaRadPerSec, 1.0f / 60.0f, false));
				TArray<FCirrovaModuleOutputValue> Outputs;
				Executor->SamplePostSolveOutputs(ReverseContext, Outputs);
				const FCirrovaModuleOutputValue* Cumulative = FindValue(Outputs, FName(TEXT("CumulativeVolumeM3")));
				const FCirrovaModuleOutputValue* Active = FindValue(Outputs, FName(TEXT("Active")));
				AddCheck(!Cumulative || !Cumulative->bValid || FMath::Abs(Cumulative->Value) < 1.0e-9f,
					TEXT("T135 reverse rotation produced volume"));
				AddCheck(Active && Active->Value < 0.5f, TEXT("T135 reverse rotation marked pump active"));

				FCirrovaCommandBuffer StopCommands;
				FCirrovaModuleContext StopContext = MakeContext(
					PumpTargetOmegaRadPerSec, 1.0f / 60.0f, false, true);
				Executor->PreSolve(StopContext, StopCommands);
				AddCheck(StopCommands.GetShaftTorques().IsEmpty(), TEXT("T135 stopped pump submitted load torque"));
				Executor->OnPhysicsSubstep(MakeSubstep(PumpTargetOmegaRadPerSec, 1.0f / 60.0f, false));
				TArray<FCirrovaModuleOutputValue> StopOutputs;
				Executor->SamplePostSolveOutputs(StopContext, StopOutputs);
				const FCirrovaModuleOutputValue* StopFlow = FindValue(StopOutputs, FName(TEXT("FlowM3PerSec")));
				AddCheck(StopFlow && FMath::Abs(StopFlow->Value) < 1.0e-9f, TEXT("T135 stopped pump produced flow"));
			}

			// 5) 临界停转：负载有界衰减且不反向驱动轴，后步子即使轴速越过零也不计排量。
			{
				TUniquePtr<FCirrovaModuleExecutor> Executor = CreateExecutor(100000.0f);
				if (!Executor.IsValid()) { return; }
				FCirrovaCommandBuffer Commands;
				FCirrovaModuleContext NearStallContext = MakeContext(0.01f, 1.0f / 60.0f);
				Executor->PreSolve(NearStallContext, Commands);
				const float NominalAbs = FMath::Abs(PumpExpectedLoadTorqueNm);
				AddCheck(Commands.GetShaftTorques().Num() == 1, TEXT("T135 near-stall pump did not submit bounded load"));
				if (Commands.GetShaftTorques().Num() == 1)
				{
					const float Torque = Commands.GetShaftTorques()[0].TorqueNm;
					AddCheck(Torque < 0.0f && FMath::Abs(Torque) <= NominalAbs * 0.02f
						&& FMath::Abs(Torque) < NominalAbs * 0.5f,
						TEXT("T135 near-stall torque not bounded toward zero: ") + FString::SanitizeFloat(Torque));
				}
				Executor->OnPhysicsSubstep(MakeSubstep(-0.001f, 1.0f / 60.0f, true));
				TArray<FCirrovaModuleOutputValue> Outputs;
				Executor->SamplePostSolveOutputs(NearStallContext, Outputs);
				const FCirrovaModuleOutputValue* Cumulative = FindValue(Outputs, FName(TEXT("CumulativeVolumeM3")));
				const FCirrovaModuleOutputValue* Active = FindValue(Outputs, FName(TEXT("Active")));
				AddCheck(!Cumulative || !Cumulative->bValid || FMath::Abs(Cumulative->Value) < 1.0e-9f,
					TEXT("T135 post-step negative omega produced volume while load flag was applied"));
				AddCheck(Active && Active->Value < 0.5f, TEXT("T135 post-step negative omega marked pump active"));

				FCirrovaCommandBuffer ReverseCommands;
				const FCirrovaModuleContext ReverseContext = MakeContext(-1.0f, 1.0f / 60.0f);
				Executor->PreSolve(ReverseContext, ReverseCommands);
				AddCheck(ReverseCommands.GetShaftTorques().IsEmpty(),
					TEXT("T135 negative omega submitted torque that could drive reverse"));
			}

			// 6) 零压差无负载工况仍按正向有效转动排量，且不提交零扭矩命令。
			{
				TUniquePtr<FCirrovaModuleExecutor> Executor = CreateExecutor(0.0f);
				if (!Executor.IsValid()) { return; }
				FCirrovaCommandBuffer Commands;
				FCirrovaModuleContext UnloadedContext = MakeContext(100.0f, 1.0f / 60.0f);
				Executor->PreSolve(UnloadedContext, Commands);
				AddCheck(Commands.GetShaftTorques().IsEmpty(), TEXT("T135 zero pressure delta submitted torque command"));
				Executor->OnPhysicsSubstep(MakeSubstep(100.0f, 1.0f / 60.0f, false));
				TArray<FCirrovaModuleOutputValue> Outputs;
				Executor->SamplePostSolveOutputs(UnloadedContext, Outputs);
				const float Expected = 5.0e-5f * 100.0f / 60.0f / (2.0f * PI);
				const FCirrovaModuleOutputValue* Cumulative = FindValue(Outputs, FName(TEXT("CumulativeVolumeM3")));
				const FCirrovaModuleOutputValue* Load = FindValue(Outputs, FName(TEXT("LoadTorqueNm")));
				const FCirrovaModuleOutputValue* Active = FindValue(Outputs, FName(TEXT("Active")));
				AddCheck(Cumulative && Cumulative->bValid && FMath::Abs(Cumulative->Value - Expected) < 1.0e-7f,
					TEXT("T135 zero pressure delta unloaded production mismatch"));
				AddCheck(Load && Load->bValid && FMath::Abs(Load->Value) < 1.0e-9f,
					TEXT("T135 zero pressure delta load output should be valid zero"));
				AddCheck(Active && Active->Value > 0.5f, TEXT("T135 zero pressure delta pump not active"));
			}
		}

		void CheckLedger()
		{
			const float NaN = std::numeric_limits<float>::quiet_NaN();
			const float Inf = std::numeric_limits<float>::infinity();
			const auto Approx = [](const float A, const float B, const float Tolerance = 1.0e-6f)
			{
				return FMath::Abs(A - B) <= Tolerance;
			};

			// 1) 参数效率边界与公式已由 CheckModelAndSchema 覆盖；账本配额预留与有界分配。
			{
				CirrovaTestPump::FCirrovaPumpTankOwner Quota;
				Quota.Reset(0.01f);
				TArray<CirrovaTestPump::FQuotaRequest> Requests;
				CirrovaTestPump::FQuotaRequest Request;
				Request.PumpStableId = 101; Request.MaxM3 = 0.008f; Requests.Add(Request);
				Request.PumpStableId = 102; Request.MaxM3 = 0.008f; Requests.Add(Request);
				bool bAlready = false;
				const TArray<CirrovaTestPump::FQuotaGrant> Grants = Quota.ReserveWindow(1, Requests, &bAlready);
				AddCheck(!bAlready && Grants.Num() == 2, TEXT("T135 quota reservation shape mismatch"));
				AddCheck(Approx(Grants[0].GrantedM3 + Grants[1].GrantedM3, 0.01f),
					TEXT("T135 quota grants not bounded by free capacity"));
				AddCheck(Approx(Grants[0].GrantedM3, 0.005f) && Approx(Grants[1].GrantedM3, 0.005f),
					TEXT("T135 quota grants not proportionally distributed"));
				AddCheck(Approx(Quota.GetReservedM3(), 0.01f), TEXT("T135 reserved total mismatch"));
				AddCheck(Quota.GetFreeM3() < 1.0e-6f, TEXT("T135 free capacity not reduced by reservation"));
				const TArray<CirrovaTestPump::FQuotaGrant> Repeated = Quota.ReserveWindow(1, Requests, &bAlready);
				AddCheck(bAlready && Repeated.Num() == 2 && Approx(Repeated[0].GrantedM3, Grants[0].GrantedM3),
					TEXT("T135 repeated reservation for same window was not idempotent"));
				AddCheck(Approx(Quota.GetReservedM3(), 0.01f), TEXT("T135 repeated reservation double-counted"));

				TArray<CirrovaTestPump::FQuotaRequest> SecondRequests;
				CirrovaTestPump::FQuotaRequest Second;
				Second.PumpStableId = 103; Second.MaxM3 = 0.005f; SecondRequests.Add(Second);
				const TArray<CirrovaTestPump::FQuotaGrant> NoGrant = Quota.ReserveWindow(2, SecondRequests);
				AddCheck(NoGrant.Num() == 1 && Approx(NoGrant[0].GrantedM3, 0.0f),
					TEXT("T135 second window should receive zero grant when capacity reserved"));

				TArray<CirrovaTestPump::FPumpProduction> Productions;
				CirrovaTestPump::FPumpProduction Production;
				Production.PumpStableId = 101; Production.VolumeM3 = 0.006f; Productions.Add(Production);
				Production.PumpStableId = 102; Production.VolumeM3 = 0.006f; Productions.Add(Production);
				CirrovaTestPump::EIntervalResult IntervalResult = CirrovaTestPump::EIntervalResult::Invalid;
				const CirrovaTestPump::FWindowSettlement Settlement =
					Quota.CommitWindow(1, Productions, &IntervalResult);
				AddCheck(IntervalResult == CirrovaTestPump::EIntervalResult::Applied,
					TEXT("T135 quota window commit not applied"));
				AddCheck(Approx(Settlement.ProducedM3, 0.012f) && Approx(Settlement.AdmittedM3, 0.01f)
					&& Approx(Settlement.BypassedM3, 0.002f) && Approx(Settlement.StoredAfterM3, 0.01f),
					TEXT("T135 quota settlement mismatch"));
				AddCheck(Settlement.ActualProductions.Num() == 2
					&& Approx(Settlement.ActualProductions[0].VolumeM3, 0.005f)
					&& Approx(Settlement.ActualProductions[1].VolumeM3, 0.005f),
					TEXT("T135 per-pump grant cap not applied"));
				AddCheck(Settlement.Grants.Num() == 2, TEXT("T135 settlement missing grants"));
				AddCheck(Approx(Quota.GetStoredM3(), 0.01f) && Approx(Quota.GetBypassedM3(), 0.002f),
					TEXT("T135 quota ledger totals mismatch"));
				AddCheck(Approx(Quota.GetReservedM3(), 0.0f), TEXT("T135 reservation not released after commit"));

				CirrovaTestPump::FWindowSettlement Duplicate;
				IntervalResult = CirrovaTestPump::EIntervalResult::Invalid;
				Duplicate = Quota.CommitWindow(1, Productions, &IntervalResult);
				AddCheck(IntervalResult == CirrovaTestPump::EIntervalResult::Duplicate
					&& Duplicate.bAlreadyApplied && !Duplicate.bApplied
					&& Approx(Quota.GetStoredM3(), 0.01f) && Approx(Quota.GetBypassedM3(), 0.002f),
					TEXT("T135 duplicate quota window changed ledger"));

				CirrovaTestPump::FCirrovaPumpTankOwner ValidCheck;
				ValidCheck.Reset(0.01f);
				TArray<CirrovaTestPump::FPumpProduction> Negative;
				CirrovaTestPump::FPumpProduction Bad;
				Bad.PumpStableId = 1; Bad.VolumeM3 = -1.0f; Negative.Add(Bad);
				IntervalResult = CirrovaTestPump::EIntervalResult::Applied;
				ValidCheck.CommitWindow(1, Negative, &IntervalResult);
				AddCheck(IntervalResult == CirrovaTestPump::EIntervalResult::Invalid
					&& Approx(ValidCheck.GetStoredM3(), 0.0f),
					TEXT("T135 negative production should be invalid without state change"));
				IntervalResult = CirrovaTestPump::EIntervalResult::Applied;
				ValidCheck.CommitWindow(0, Negative, &IntervalResult);
				AddCheck(IntervalResult == CirrovaTestPump::EIntervalResult::Invalid,
					TEXT("T135 zero window id should be invalid"));
				IntervalResult = CirrovaTestPump::EIntervalResult::Invalid;
				ValidCheck.CommitWindow(1, TArray<CirrovaTestPump::FPumpProduction>(), &IntervalResult);
				AddCheck(IntervalResult == CirrovaTestPump::EIntervalResult::Applied,
					TEXT("T135 zero-volume window should be accepted"));
			}

			// 2) 重送与乱序缓冲：一次入账，不重复。
			{
				CirrovaTestPump::FCirrovaPumpTankOwner Owner;
				Owner.Reset(0.02f);
				TArray<CirrovaTestPump::FPumpProduction> P;
				CirrovaTestPump::FPumpProduction Entry;
				Entry.PumpStableId = 5; Entry.VolumeM3 = 0.001f; P.Add(Entry);
				CirrovaTestPump::EIntervalResult IntervalResult = CirrovaTestPump::EIntervalResult::Invalid;
				Owner.CommitWindow(2, P, &IntervalResult);
				AddCheck(IntervalResult == CirrovaTestPump::EIntervalResult::Buffered
					&& Approx(Owner.GetStoredM3(), 0.0f) && Owner.GetBufferedWindowCount() == 1,
					TEXT("T135 out-of-order window not buffered"));
				Owner.CommitWindow(2, P, &IntervalResult);
				AddCheck(IntervalResult == CirrovaTestPump::EIntervalResult::Duplicate
					&& Owner.GetBufferedWindowCount() == 1,
					TEXT("T135 duplicate buffered window not rejected"));
				Owner.CommitWindow(1, P, &IntervalResult);
				AddCheck(IntervalResult == CirrovaTestPump::EIntervalResult::Applied,
					TEXT("T135 gap-filling window not applied"));
				AddCheck(Approx(Owner.GetStoredM3(), 0.002f) && Approx(Owner.GetBypassedM3(), 0.0f)
					&& Owner.GetCommittedWindowCount() == 2 && Owner.GetBufferedWindowCount() == 0
					&& Owner.GetConfirmedWindowId() == 2,
					TEXT("T135 drained pending window totals mismatch"));
				CirrovaTestPump::FWindowSettlement Second;
				AddCheck(Owner.TryGetCommittedWindow(2, Second) && Approx(Second.StoredDeltaM3, 0.001f),
					TEXT("T135 drained window settlement missing"));
				Owner.CommitWindow(2, P, &IntervalResult);
				AddCheck(IntervalResult == CirrovaTestPump::EIntervalResult::Duplicate
					&& Approx(Owner.GetStoredM3(), 0.002f),
					TEXT("T135 re-sent committed window double-counted"));
			}

			// 3) 幂等取水、空箱、部分发放、重复 RequestId。
			{
				CirrovaTestPump::FCirrovaPumpTankOwner Owner;
				Owner.Reset(0.001f);
				Owner.CommitProducedVolume(1, 0.0005f);
				CirrovaTestPump::FExtractionReceipt Receipt = Owner.Extract(7, 0.0004f);
				AddCheck(Receipt.bAccepted && !Receipt.bAlreadyApplied
					&& Approx(Receipt.DispensedM3, 0.0004f) && Approx(Receipt.RemainingM3, 0.0001f),
					TEXT("T135 extraction receipt mismatch"));
				Receipt = Owner.Extract(7, 0.0004f);
				AddCheck(Receipt.bAccepted && Receipt.bAlreadyApplied
					&& Approx(Receipt.DispensedM3, 0.0004f) && Approx(Receipt.RemainingM3, 0.0001f)
					&& Approx(Owner.GetStoredM3(), 0.0001f),
					TEXT("T135 duplicate extraction was not idempotent"));
				Receipt = Owner.Extract(8, 0.0005f);
				AddCheck(Receipt.bAccepted && Approx(Receipt.DispensedM3, 0.0001f)
					&& Approx(Receipt.RemainingM3, 0.0f), TEXT("T135 partial extraction mismatch"));
				Receipt = Owner.Extract(9, 0.0001f);
				AddCheck(Receipt.bAccepted && Approx(Receipt.DispensedM3, 0.0f)
					&& Approx(Receipt.RemainingM3, 0.0f), TEXT("T135 empty tank extraction should dispense zero"));
				Receipt = Owner.Extract(9, 0.0001f);
				AddCheck(Receipt.bAlreadyApplied && Approx(Receipt.DispensedM3, 0.0f),
					TEXT("T135 repeated empty extraction not idempotent"));
				Receipt = Owner.Extract(10, 0.0f);
				AddCheck(!Receipt.bAccepted, TEXT("T135 zero extraction request should be rejected"));
				Receipt = Owner.Extract(11, NaN);
				AddCheck(!Receipt.bAccepted, TEXT("T135 NaN extraction request should be rejected"));
				CirrovaTestPump::FExtractionReceipt Stored;
				AddCheck(Owner.TryGetExtractionReceipt(8, Stored) && Approx(Stored.DispensedM3, 0.0001f),
					TEXT("T135 extraction receipt lookup failed"));
				AddCheck(Approx(Owner.GetStoredM3(), 0.0f) && Approx(Owner.GetTotalExtractedM3(), 0.0005f),
					TEXT("T135 extraction conservation mismatch"));
			}

			// 4) 容量裁剪与守恒：超容量显式旁通。
			{
				CirrovaTestPump::FCirrovaPumpTankOwner Owner;
				Owner.Reset(0.0002f);
				AddCheck(Owner.CommitProducedVolume(1, 0.0005f) == CirrovaTestPump::EIntervalResult::Applied,
					TEXT("T135 capacity-limited commit not applied"));
				AddCheck(Approx(Owner.GetStoredM3(), 0.0002f) && Approx(Owner.GetBypassedM3(), 0.0003f)
					&& Approx(Owner.GetTotalAdmittedM3(), 0.0002f),
					TEXT("T135 capacity clipping/bypass mismatch"));
				CirrovaTestPump::FExtractionReceipt Receipt = Owner.Extract(1, 0.0003f);
				AddCheck(Approx(Receipt.DispensedM3, 0.0002f) && Approx(Receipt.RemainingM3, 0.0f),
					TEXT("T135 capacity extraction clamp mismatch"));
				AddCheck(Approx(Owner.GetStoredM3() + Owner.GetTotalExtractedM3() + Owner.GetBypassedM3(), 0.0005f),
					TEXT("T135 storage/extraction/bypass conservation failed"));
			}

			// 5) ERG-08：同一物理记录的 30/60/120 Hz 等价结算，无重复，容量与取水守恒。
			{
				constexpr int32 IntervalCount = 120;
				constexpr float TotalProducedM3 = 0.01f;
				TArray<float> Recorded;
				Recorded.Reserve(IntervalCount);
				for (int32 Index = 0; Index < IntervalCount; ++Index)
				{
					Recorded.Add(TotalProducedM3 / static_cast<float>(IntervalCount));
				}
				const auto FeedAt = [this, &Recorded, &Approx](const int32 GroupSize, const float CapacityM3,
					const TCHAR* Label, const bool bCheckRate)
				{
					CirrovaTestPump::FCirrovaPumpTankOwner Owner;
					Owner.Reset(CapacityM3);
					int32 WindowId = 1;
					for (int32 Start = 0; Start < IntervalCount; Start += GroupSize)
					{
						double Sum = 0.0;
						for (int32 Offset = 0; Offset < GroupSize; ++Offset) { Sum += Recorded[Start + Offset]; }
						const float Volume = static_cast<float>(Sum);
						const CirrovaTestPump::EIntervalResult Outcome =
							Owner.CommitProducedVolume(static_cast<uint64>(WindowId), Volume);
						AddCheck(Outcome == CirrovaTestPump::EIntervalResult::Applied,
							FString::Printf(TEXT("T135 ERG-08 %s window %d not applied"), Label, WindowId));
						++WindowId;
					}
					const float ExpectedStored = FMath::Min(TotalProducedM3, CapacityM3);
					const float ExpectedBypassed = TotalProducedM3 - ExpectedStored;
					AddCheck(Approx(Owner.GetStoredM3(), ExpectedStored, 1.0e-5f),
						FString::Printf(TEXT("T135 ERG-08 %s stored mismatch: actual=%.9g expected=%.9g cap=%.9g"),
							Label, Owner.GetStoredM3(), ExpectedStored, CapacityM3));
					AddCheck(Approx(Owner.GetBypassedM3(), ExpectedBypassed, 1.0e-5f),
						FString::Printf(TEXT("T135 ERG-08 %s bypass mismatch"), Label));
					AddCheck(Approx(Owner.GetTotalAdmittedM3(), ExpectedStored, 1.0e-5f),
						FString::Printf(TEXT("T135 ERG-08 %s admitted mismatch"), Label));
					const uint64 LastWindow = static_cast<uint64>(WindowId - 1);
					const float StoredBeforeDuplicate = Owner.GetStoredM3();
					AddCheck(Owner.CommitProducedVolume(LastWindow, 0.0001f) == CirrovaTestPump::EIntervalResult::Duplicate,
						FString::Printf(TEXT("T135 ERG-08 %s duplicate resend not detected"), Label));
					AddCheck(Approx(Owner.GetStoredM3(), StoredBeforeDuplicate, 1.0e-7f),
						FString::Printf(TEXT("T135 ERG-08 %s duplicate resend changed stored"), Label));
					if (bCheckRate)
					{
						const float ExtractRequest = ExpectedStored * 0.75f;
						const CirrovaTestPump::FExtractionReceipt Receipt = Owner.Extract(1, ExtractRequest);
						AddCheck(Receipt.bAccepted && Approx(Receipt.DispensedM3, ExtractRequest, 1.0e-5f),
							FString::Printf(TEXT("T135 ERG-08 %s extraction not returned actual amount"), Label));
						AddCheck(Approx(Owner.GetStoredM3() + Owner.GetTotalExtractedM3() + Owner.GetBypassedM3(),
							TotalProducedM3, 1.0e-5f),
							FString::Printf(TEXT("T135 ERG-08 %s conservation failed"), Label));
					}
					return Owner;
				};
				const CirrovaTestPump::FCirrovaPumpTankOwner Owner120 = FeedAt(1, 0.02f, TEXT("120Hz"), true);
				const CirrovaTestPump::FCirrovaPumpTankOwner Owner60 = FeedAt(2, 0.02f, TEXT("60Hz"), true);
				const CirrovaTestPump::FCirrovaPumpTankOwner Owner30 = FeedAt(4, 0.02f, TEXT("30Hz"), true);
				AddCheck(Approx(Owner120.GetStoredM3(), Owner60.GetStoredM3(), 1.0e-7f)
					&& Approx(Owner60.GetStoredM3(), Owner30.GetStoredM3(), 1.0e-7f),
					TEXT("T135 ERG-08 frequency equivalence mismatch"));

				const CirrovaTestPump::FCirrovaPumpTankOwner Limited120 = FeedAt(1, 0.004f, TEXT("120Hz-limited"), true);
				const CirrovaTestPump::FCirrovaPumpTankOwner Limited60 = FeedAt(2, 0.004f, TEXT("60Hz-limited"), true);
				const CirrovaTestPump::FCirrovaPumpTankOwner Limited30 = FeedAt(4, 0.004f, TEXT("30Hz-limited"), true);
				// FeedAt 已按 75% 发放验证取水（0.004 - 0.003 = 0.001 剩余）。
				AddCheck(Approx(Limited120.GetStoredM3(), 0.001f, 1.0e-5f),
					FString::Printf(TEXT("T135 ERG-08 120Hz limited remaining storage mismatch: stored=%.9g admitted=%.9g bypass=%.9g"),
						Limited120.GetStoredM3(), Limited120.GetTotalAdmittedM3(), Limited120.GetBypassedM3()));
				AddCheck(Approx(Limited60.GetStoredM3(), 0.001f, 1.0e-5f),
					FString::Printf(TEXT("T135 ERG-08 60Hz limited remaining storage mismatch: stored=%.9g admitted=%.9g bypass=%.9g"),
						Limited60.GetStoredM3(), Limited60.GetTotalAdmittedM3(), Limited60.GetBypassedM3()));
				AddCheck(Approx(Limited30.GetStoredM3(), 0.001f, 1.0e-5f),
					FString::Printf(TEXT("T135 ERG-08 30Hz limited remaining storage mismatch: stored=%.9g admitted=%.9g bypass=%.9g"),
						Limited30.GetStoredM3(), Limited30.GetTotalAdmittedM3(), Limited30.GetBypassedM3()));
				AddCheck(Approx(Limited120.GetBypassedM3(), 0.006f, 1.0e-5f)
					&& Approx(Limited60.GetBypassedM3(), 0.006f, 1.0e-5f)
					&& Approx(Limited30.GetBypassedM3(), 0.006f, 1.0e-5f),
					TEXT("T135 ERG-08 limited bypass mismatch"));

				// 乱序重排：3 先到，再 1、2；无重复入账。
				CirrovaTestPump::FCirrovaPumpTankOwner Shuffled;
				Shuffled.Reset(0.02f);
				const float FirstPair = Recorded[0] + Recorded[1];
				const float SecondPair = Recorded[2] + Recorded[3];
				AddCheck(Shuffled.CommitProducedVolume(3, SecondPair) == CirrovaTestPump::EIntervalResult::Buffered,
					TEXT("T135 shuffled window 3 not buffered"));
				AddCheck(Shuffled.CommitProducedVolume(1, FirstPair) == CirrovaTestPump::EIntervalResult::Applied,
					TEXT("T135 shuffled window 1 not applied"));
				AddCheck(Shuffled.CommitProducedVolume(2, FirstPair) == CirrovaTestPump::EIntervalResult::Applied,
					TEXT("T135 shuffled window 2 not applied"));
				AddCheck(Shuffled.GetCommittedWindowCount() == 3 && Shuffled.GetConfirmedWindowId() == 3,
					TEXT("T135 shuffled drain count mismatch"));
				AddCheck(Approx(Shuffled.GetStoredM3(), FirstPair * 2.0f + SecondPair, 1.0e-6f),
					TEXT("T135 shuffled stored mismatch"));
				AddCheck(Shuffled.CommitProducedVolume(3, SecondPair) == CirrovaTestPump::EIntervalResult::Duplicate,
					TEXT("T135 shuffled resend not duplicate"));
				AddCheck(Approx(Shuffled.GetStoredM3(), FirstPair * 2.0f + SecondPair, 1.0e-6f),
					TEXT("T135 shuffled resend changed stored"));
			}

			// 6) 业务代次切换重置窗口/库存/回执序列；同代次为幂等无操作。
			{
				CirrovaTestPump::FCirrovaPumpTankOwner Owner;
				Owner.Reset(0.01f);
				Owner.CommitProducedVolume(1, 0.001f);
				AddCheck(Approx(Owner.GetStoredM3(), 0.001f), TEXT("T135 generation test setup failed"));
				Owner.SetBusinessGeneration(2);
				AddCheck(Owner.GetBusinessGeneration() == 2 && Approx(Owner.GetStoredM3(), 0.0f)
					&& Owner.GetConfirmedWindowId() == 0 && Owner.GetNextWindowId() == 1
					&& Owner.GetCommittedWindowCount() == 0,
					TEXT("T135 business generation reset mismatch"));
				AddCheck(Owner.CommitProducedVolume(1, 0.0005f) == CirrovaTestPump::EIntervalResult::Applied,
					TEXT("T135 new business generation window not applied"));
				AddCheck(Approx(Owner.GetStoredM3(), 0.0005f), TEXT("T135 new generation stored mismatch"));
				Owner.SetBusinessGeneration(2);
				AddCheck(Approx(Owner.GetStoredM3(), 0.0005f), TEXT("T135 same generation reset stored"));
				const CirrovaTestPump::EIntervalResult Duplicate = Owner.CommitProducedVolume(1, 0.0005f);
				AddCheck(Duplicate == CirrovaTestPump::EIntervalResult::Duplicate,
					TEXT("T135 same generation resend not duplicate"));
				AddCheck(Approx(Owner.GetStoredM3(), 0.0005f), TEXT("T135 same generation resend changed stored"));
			}

			// 7) 联网结算显式拒绝；非本地权威路径不被暗示支持。
			{
				CirrovaTestPump::FCirrovaPumpTankOwner Owner;
				Owner.Reset(0.01f);
				FString Error;
				AddCheck(!Owner.SetNetworkSettlementEnabled(true, &Error) && !Error.IsEmpty(),
					TEXT("T135 network settlement enable should be rejected with explanation"));
				AddCheck(!Owner.IsNetworkSettlementEnabled(), TEXT("T135 network settlement should stay disabled"));
				AddCheck(Owner.SetNetworkSettlementEnabled(false, &Error) && Error.IsEmpty(),
					TEXT("T135 network settlement disable should succeed"));
				AddCheck(Owner.CommitProducedVolume(1, NaN) == CirrovaTestPump::EIntervalResult::Invalid,
					TEXT("T135 NaN production should be invalid"));
				AddCheck(Owner.CommitProducedVolume(1, Inf) == CirrovaTestPump::EIntervalResult::Invalid,
					TEXT("T135 infinite production should be invalid"));
			}
		}

	protected:
		void OnBegin(FCirrovaTestHarness&) override
		{
			CheckModelAndSchema();
			CheckCommandReceipts();
			CheckPumpExecutor();
			CheckLedger();
			Complete(TEXT("T135 pump model, command receipts, substep executor and tank ledger invariants passed"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T136 Fixed-Speed 1200 RPM Pumping (10 s)

	class FT136PumpFixedSpeedScenario final : public FCirrovaTestScenario
	{
	public:
		FT136PumpFixedSpeedScenario() : FCirrovaTestScenario(TEXT("T136"), 45.0f) {}

	private:
		enum class EPhase
		{
			Warmup,
			AcceptWait,
			Settle,
			Measure,
			Done,
		};

		static constexpr int64 PumpId = 13601;
		static constexpr int64 GovernorId = 13602;
		const FName SourceChannel = FName(TEXT("T136PumpEnable"));

		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		int32 ExpectedRevision = 0;
		TStrongObjectPtr<UTestTankOwner> TankOwner;
		TStrongObjectPtr<UTestPumpTankManagerBehavior> ManagerTemplate;
		double MeasureStart = 0.0;
		float StartCumulativeM3 = 0.0f;
		double SumOmega = 0.0;
		double SumLoad = 0.0;
		double SumPower = 0.0;
		double SumFlow = 0.0;
		int32 SampleCount = 0;
		int32 ValidLoadSamples = 0;
		int32 ValidPowerSamples = 0;
		bool bSawActive = false;
		float LastCumulativeM3 = 0.0f;
		float StartStoredM3 = 0.0f;
		bool bPlanChecked = false;
		bool bPlanOk = false;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			RegisterTestPumpExampleModules();
			ACirrovaTestVehicle* Rig = SpawnPumpVehicle(Harness, 0.0f, 6000.0f, 0.5f);
			if (!IsValid(Rig) || !IsValid(Rig->GetVehicleComponent()))
			{
				Fail(TEXT("T136 vehicle spawn failed"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("pump_fixed_speed"));
			TankOwner.Reset(CreateTankOwner(Rig, 0.02f, TEXT("T136Tank")));
			ManagerTemplate.Reset(CreateManagerTemplate(
				Rig,
				TankOwner.Get(),
				{ PumpId },
				{ SourceChannel },
				0.01f));
			if (!TankOwner.IsValid() || !ManagerTemplate.IsValid())
			{
				Fail(TEXT("T136 tank/manager creation failed"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
			if (!Rig || !Component)
			{
				Fail(TEXT("T136 lost vehicle or component"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				if (Harness.GetRegisteredVehicleCount() < 1) { return; }
				if (Component->GetAppliedModuleRevision() <= 0)
				{
					if (Elapsed > 3.0f) { Fail(TEXT("T136 startup revision not applied")); }
					return;
				}
				const FCirrovaModuleGraphDocument Doc = MakeSinglePumpDocument(
					13601, PumpId, 100000.0f, SourceChannel, true, GovernorId,
					PumpTargetOmegaRadPerSec, 20.0f, 5.0f, 100.0f);
				FString ValidateError;
				AddCheck(Doc.Validate(ValidateError), TEXT("T136 graph invalid: ") + ValidateError);
				ExpectedRevision = Component->GetAppliedModuleRevision() + 1;
				FString Error;
				if (!Component->TrySetModuleGraph(Doc, Error))
				{
					Fail(TEXT("T136 graph rejected: ") + Error);
					return;
				}
				Component->SetGameplayBehaviorTemplates({ ManagerTemplate.Get() });
				Phase = EPhase::AcceptWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::AcceptWait)
			{
				if (Component->GetAppliedModuleRevision() != ExpectedRevision
					|| Component->GetConfirmedModuleRevision() < ExpectedRevision)
				{
					if (Now - PhaseStart > 4.0) { Fail(TEXT("T136 graph revision not confirmed")); }
					return;
				}
				if (!bPlanChecked)
				{
					bPlanChecked = true;
					FCirrovaGtPlan AppliedPlan;
					const bool bPlanOkBase = Component->GetAppliedGtPlan(AppliedPlan)
						&& AppliedPlan.Revision == static_cast<uint64>(ExpectedRevision);
					const FCirrovaGtModuleOutput* PlanOmega = FindPlanModuleOutput(
						AppliedPlan, FName(TEXT("Pump")), FName(TEXT("ShaftOmegaRadPerSec")));
					const FCirrovaGtModuleOutput* PlanVol = FindPlanModuleOutput(
						AppliedPlan, FName(TEXT("Pump")), FName(TEXT("CumulativeVolumeM3")));
					const FCirrovaGtModuleOutput* PlanStepVol = FindPlanModuleOutput(
						AppliedPlan, FName(TEXT("Pump")), FName(TEXT("StepProducedVolumeM3")));
					const FCirrovaGtModuleOutput* PlanFlow = FindPlanModuleOutput(
						AppliedPlan, FName(TEXT("Pump")), FName(TEXT("FlowM3PerSec")));
					const FCirrovaGtModuleOutput* PlanLoad = FindPlanModuleOutput(
						AppliedPlan, FName(TEXT("Pump")), FName(TEXT("LoadTorqueNm")));
					const FCirrovaGtModuleOutput* PlanPower = FindPlanModuleOutput(
						AppliedPlan, FName(TEXT("Pump")), FName(TEXT("MechanicalPowerW")));
					const FCirrovaGtModuleOutput* PlanEffective = FindPlanModuleOutput(
						AppliedPlan, FName(TEXT("Pump")), FName(TEXT("EffectiveAngleRad")));
					bPlanOk = bPlanOkBase
						&& PlanOmega && PlanOmega->Phase == ECirrovaSamplePhase::PostSolveResult
						&& PlanOmega->Unit == ECirrovaOutputUnit::RadiansPerSecond
						&& PlanVol && PlanVol->Phase == ECirrovaSamplePhase::PostSolveResult
						&& PlanVol->Unit == ECirrovaOutputUnit::CubicMeters
						&& PlanStepVol && PlanStepVol->Phase == ECirrovaSamplePhase::PostSolveResult
						&& PlanStepVol->Unit == ECirrovaOutputUnit::CubicMeters
						&& PlanFlow && PlanFlow->Phase == ECirrovaSamplePhase::PostSolveResult
						&& PlanFlow->Unit == ECirrovaOutputUnit::CubicMetersPerSecond
						&& PlanLoad && PlanLoad->Phase == ECirrovaSamplePhase::PreSolveInput
						&& PlanLoad->Unit == ECirrovaOutputUnit::NewtonMeters
						&& PlanPower && PlanPower->Phase == ECirrovaSamplePhase::PostSolveResult
						&& PlanPower->Unit == ECirrovaOutputUnit::Watts
						&& PlanEffective && PlanEffective->Phase == ECirrovaSamplePhase::PostSolveResult
						&& PlanEffective->Unit == ECirrovaOutputUnit::Radians;
					AddCheck(bPlanOk, TEXT("T136 GT plan pump output phases/units mismatch"));
				}
				Phase = EPhase::Settle;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::Settle)
			{
				FCirrovaModuleOutputValue OmegaValue;
				FCirrovaModuleOutputValue VolumeValue;
				const bool bOmegaOk = ReadValidOutput(Component, PumpId, TEXT("ShaftOmegaRadPerSec"), OmegaValue);
				const bool bVolumeOk = ReadValidOutput(Component, PumpId, TEXT("CumulativeVolumeM3"), VolumeValue);
				const bool bManagerActive = Component->FindGameplayBehaviorInstance(
					FName(TEXT("PumpTankManagerScope")), 0, FName(TEXT("PumpTankManager"))) != nullptr;
				if (!bManagerActive || !bOmegaOk || !bVolumeOk
					|| FMath::Abs(OmegaValue.Value - PumpTargetOmegaRadPerSec) > 0.5f
					|| VolumeValue.Value <= 0.0f)
				{
					if (Now - PhaseStart > 5.0)
					{
						Fail(FString::Printf(
							TEXT("T136 settle timeout: manager=%d omegaValid=%d omega=%.3f volumeValid=%d volume=%.6f"),
							bManagerActive ? 1 : 0, bOmegaOk ? 1 : 0, OmegaValue.Value,
							bVolumeOk ? 1 : 0, VolumeValue.Value));
					}
					return;
				}
				StartCumulativeM3 = VolumeValue.Value;
				StartStoredM3 = TankOwner->Ledger.GetStoredM3();
				MeasureStart = Now;
				SumOmega = 0.0;
				SumLoad = 0.0;
				SumPower = 0.0;
				SumFlow = 0.0;
				SampleCount = 0;
				ValidLoadSamples = 0;
				ValidPowerSamples = 0;
				bSawActive = false;
				LastCumulativeM3 = VolumeValue.Value;
				Phase = EPhase::Measure;
				return;
			}

			if (Phase == EPhase::Measure)
			{
				FCirrovaModuleOutputValue Value;
				if (ReadValidOutput(Component, PumpId, TEXT("ShaftOmegaRadPerSec"), Value))
				{
					SumOmega += Value.Value;
				}
				if (ReadValidOutput(Component, PumpId, TEXT("LoadTorqueNm"), Value))
				{
					SumLoad += Value.Value;
					++ValidLoadSamples;
				}
				if (ReadValidOutput(Component, PumpId, TEXT("MechanicalPowerW"), Value))
				{
					SumPower += Value.Value;
					++ValidPowerSamples;
				}
				if (ReadValidOutput(Component, PumpId, TEXT("FlowM3PerSec"), Value))
				{
					SumFlow += Value.Value;
				}
				if (ReadValidOutput(Component, PumpId, TEXT("Active"), Value) && Value.Value > 0.5f)
				{
					bSawActive = true;
				}
				if (ReadValidOutput(Component, PumpId, TEXT("CumulativeVolumeM3"), Value))
				{
					LastCumulativeM3 = Value.Value;
				}
				++SampleCount;

				const double MeasureElapsed = Now - MeasureStart;
				if (MeasureElapsed < 10.0) { return; }

				const float DeltaM3 = LastCumulativeM3 - StartCumulativeM3;
				const float ProducedLiters = CirrovaTestPump::CubicMetersToLiters(DeltaM3);
				const float AvgOmega = SampleCount > 0 ? static_cast<float>(SumOmega / SampleCount) : 0.0f;
				const float AvgLoad = ValidLoadSamples > 0 ? static_cast<float>(SumLoad / ValidLoadSamples) : 0.0f;
				const float AvgPower = ValidPowerSamples > 0 ? static_cast<float>(SumPower / ValidPowerSamples) : 0.0f;
				const float AvgFlow = SampleCount > 0 ? static_cast<float>(SumFlow / SampleCount) : 0.0f;
				const float StoredLiters = CirrovaTestPump::CubicMetersToLiters(TankOwner->Ledger.GetStoredM3());
				const float StoredDeltaLiters = CirrovaTestPump::CubicMetersToLiters(
					TankOwner->Ledger.GetStoredM3() - StartStoredM3);

				AddCheck(SampleCount > 300, TEXT("T136 too few measurement samples"));
				AddCheck(bSawActive, TEXT("T136 pump never reported Active"));
				AddCheck(ValidLoadSamples > SampleCount * 9 / 10,
					TEXT("T136 LoadTorqueNm output not valid throughout measurement"));
				AddCheck(ValidPowerSamples > SampleCount * 9 / 10,
					TEXT("T136 MechanicalPowerW output not valid throughout measurement"));
				AddCheck(MeasureElapsed >= 9.8 && MeasureElapsed <= 10.4,
					TEXT("T136 measurement duration out of bounds: ") + FString::SanitizeFloat(static_cast<float>(MeasureElapsed)));
				AddCheck(FMath::Abs(AvgOmega - PumpTargetOmegaRadPerSec) < 2.5f,
					TEXT("T136 settled shaft omega mismatch: ") + FString::SanitizeFloat(AvgOmega));
				AddCheck(FMath::Abs(ProducedLiters - 10.0f) < 0.3f,
					TEXT("T136 produced liters mismatch: ") + FString::SanitizeFloat(ProducedLiters));
				AddCheck(FMath::Abs(ProducedLiters - static_cast<float>(MeasureElapsed)) < 0.3f,
					TEXT("T136 produced liters do not match elapsed seconds at 1 L/s: ")
						+ FString::SanitizeFloat(ProducedLiters));
				AddCheck(FMath::Abs(AvgLoad - PumpExpectedLoadTorqueNm) < 1.0e-3f,
					TEXT("T136 load torque mismatch: ") + FString::SanitizeFloat(AvgLoad));
				AddCheck(FMath::Abs(AvgPower - 100.0f) < 1.5f,
					TEXT("T136 mechanical power mismatch: ") + FString::SanitizeFloat(AvgPower));
				AddCheck(FMath::Abs(AvgPower - (-PumpExpectedLoadTorqueNm) * AvgOmega) < 1.0f,
					TEXT("T136 mechanical power does not equal absorbed load times omega"));
				AddCheck(FMath::Abs(AvgFlow - 0.001f) < 5.0e-5f,
					TEXT("T136 flow M3/s mismatch: ") + FString::SanitizeFloat(AvgFlow));
				AddCheck(StoredLiters > 0.0f && StoredLiters <= 20.0f + 1.0e-3f,
					TEXT("T136 tank stored liters out of bounds: ") + FString::SanitizeFloat(StoredLiters));
				AddCheck(FMath::Abs(StoredDeltaLiters - ProducedLiters) < 0.35f,
					TEXT("T136 tank stored delta does not match pump production: delta=")
						+ FString::SanitizeFloat(StoredDeltaLiters) + TEXT(" produced=")
						+ FString::SanitizeFloat(ProducedLiters));

				AddMetric(TEXT("t136_elapsed_s"), MeasureElapsed);
				AddMetric(TEXT("t136_produced_liters"), ProducedLiters);
				AddMetric(TEXT("t136_stored_liters"), StoredLiters);
				AddMetric(TEXT("t136_stored_delta_liters"), StoredDeltaLiters);
				AddMetric(TEXT("t136_avg_omega_rad_s"), AvgOmega);
				AddMetric(TEXT("t136_avg_load_nm"), AvgLoad);
				AddMetric(TEXT("t136_avg_power_w"), AvgPower);
				AddMetric(TEXT("t136_avg_flow_m3_s"), AvgFlow);
				AddMetric(TEXT("t136_samples"), SampleCount);
				Phase = EPhase::Done;
				Complete(TEXT("T136 fixed-speed 1200 RPM pump: 10 L, -0.796 N·m, 100 W and tank accounting verified"));
			}
		}
	};

#pragma endregion

#pragma region T137 Free-Speed Load Difference, Reverse, Stop and Critical Stall

	class FT137PumpFreeSpeedStopScenario final : public FCirrovaTestScenario
	{
	public:
		FT137PumpFreeSpeedStopScenario() : FCirrovaTestScenario(TEXT("T137"), 35.0f) {}

	private:
		enum class EPhase
		{
			Warmup,
			UnloadedAccept,
			UnloadedSettle,
			UnloadedMeasure,
			LoadedAccept,
			LoadedSettle,
			LoadedMeasure,
			ReverseAccept,
			ReverseSettle,
			ReverseMeasure,
			StopAccept,
			StopSettle,
			StopVerify,
			Done,
		};

		static constexpr int64 AssemblyId = 13701;
		static constexpr int64 PumpUnloadedId = 13710;
		static constexpr int64 PumpLoadedId = 13711;
		static constexpr int64 PumpReverseId = 13712;
		static constexpr int64 GovernorReverseId = 13713;
		static constexpr int64 PumpStopId = 13714;
		static constexpr int64 GovernorStopId = 13715;
		const FName UnloadedChannel = FName(TEXT("T137UnloadedEnable"));
		const FName LoadedChannel = FName(TEXT("T137LoadedEnable"));
		const FName ReverseChannel = FName(TEXT("T137ReverseEnable"));
		const FName StopChannel = FName(TEXT("T137StopEnable"));

		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		int32 ExpectedRevision = 0;
		double MeasureStart = 0.0;
		float StartCumulativeM3 = 0.0f;
		double SumOmega = 0.0;
		double SumLoad = 0.0;
		double SumPower = 0.0;
		int32 SampleCount = 0;
		int32 ValidLoadCount = 0;
		float LastCumulativeM3 = 0.0f;
		float UnloadedAvgOmega = 0.0f;
		float UnloadedRateLps = 0.0f;
		float LoadedAvgOmega = 0.0f;
		float LoadedRateLps = 0.0f;
		float LoadedAvgLoad = 0.0f;
		float LoadedAvgPower = 0.0f;
		float ReverseStartEffective = 0.0f;
		float ReverseStartCumulative = 0.0f;
		float StopBaselineCumulative = 0.0f;
		float StopFirstFlow = 0.0f;
		TStrongObjectPtr<UTestTankOwner> StockOwner;

		static bool SubmitPhaseGraph(
			UCirrovaVehicleComponent* Component,
			const FCirrovaModuleGraphDocument& Doc,
			int32& OutExpectedRevision
		)
		{
			FString ValidateError;
			if (!Doc.Validate(ValidateError)) { return false; }
			OutExpectedRevision = Component->GetAppliedModuleRevision() + 1;
			FString Error;
			return Component->TrySetModuleGraph(Doc, Error);
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			RegisterTestPumpExampleModules();
			ACirrovaTestVehicle* Rig = SpawnPumpVehicle(Harness, 2.0f, 60.0f, 0.1f);
			if (!IsValid(Rig) || !IsValid(Rig->GetVehicleComponent()))
			{
				Fail(TEXT("T137 vehicle spawn failed"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("pump_free_speed_stop"));
			StockOwner.Reset(CreateTankOwner(Rig, 0.01f, TEXT("T137Stock")));
		}

		void StartMeasure(const double Now)
		{
			MeasureStart = Now;
			StartCumulativeM3 = LastCumulativeM3;
			SumOmega = 0.0;
			SumLoad = 0.0;
			SumPower = 0.0;
			SampleCount = 0;
			ValidLoadCount = 0;
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
			if (!Rig || !Component)
			{
				Fail(TEXT("T137 lost vehicle or component"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				if (Harness.GetRegisteredVehicleCount() < 1) { return; }
				if (Component->GetAppliedModuleRevision() <= 0)
				{
					if (Elapsed > 3.0f) { Fail(TEXT("T137 startup revision not applied")); }
					return;
				}
				const FCirrovaModuleGraphDocument Doc = MakeSinglePumpDocument(
					AssemblyId, PumpUnloadedId, 0.0f, UnloadedChannel, false);
				if (!SubmitPhaseGraph(Component, Doc, ExpectedRevision))
				{
					Fail(TEXT("T137 unloaded graph rejected"));
					return;
				}
				Phase = EPhase::UnloadedAccept;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::UnloadedAccept)
			{
				if (Component->GetAppliedModuleRevision() != ExpectedRevision)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T137 unloaded revision not applied")); }
					return;
				}
				Rig->SetInputs(1.0f, 0.0f, 0.0f, 0);
				Component->SetTriggerChannel(UnloadedChannel, true);
				Phase = EPhase::UnloadedSettle;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::UnloadedSettle)
			{
				if (Now - PhaseStart < 2.5) { return; }
				FCirrovaModuleOutputValue VolumeValue;
				if (!ReadValidOutput(Component, PumpUnloadedId, TEXT("CumulativeVolumeM3"), VolumeValue))
				{
					Fail(TEXT("T137 unloaded pump output not valid after settle"));
					return;
				}
				LastCumulativeM3 = VolumeValue.Value;
				StartMeasure(Now);
				Phase = EPhase::UnloadedMeasure;
				return;
			}

			if (Phase == EPhase::UnloadedMeasure)
			{
				FCirrovaModuleOutputValue Value;
				if (ReadValidOutput(Component, PumpUnloadedId, TEXT("ShaftOmegaRadPerSec"), Value))
				{
					SumOmega += Value.Value;
				}
				if (ReadValidOutput(Component, PumpUnloadedId, TEXT("CumulativeVolumeM3"), Value))
				{
					LastCumulativeM3 = Value.Value;
				}
				++SampleCount;
				const double Duration = Now - MeasureStart;
				if (Duration < 1.0) { return; }
				const float DeltaLiters = CirrovaTestPump::CubicMetersToLiters(LastCumulativeM3 - StartCumulativeM3);
				UnloadedAvgOmega = SampleCount > 0 ? static_cast<float>(SumOmega / SampleCount) : 0.0f;
				UnloadedRateLps = DeltaLiters / static_cast<float>(Duration);
				AddCheck(SampleCount > 20, TEXT("T137 unloaded measurement too few samples"));
				AddCheck(UnloadedAvgOmega > 4.0f,
					TEXT("T137 unloaded free-speed omega too small: ") + FString::SanitizeFloat(UnloadedAvgOmega));
				AddCheck(UnloadedRateLps > 0.02f,
					TEXT("T137 unloaded pump did not produce: ") + FString::SanitizeFloat(UnloadedRateLps));
				AddMetric(TEXT("t137_unloaded_omega_rad_s"), UnloadedAvgOmega);
				AddMetric(TEXT("t137_unloaded_rate_lps"), UnloadedRateLps);

				const FCirrovaModuleGraphDocument LoadedDoc = MakeSinglePumpDocument(
					AssemblyId, PumpLoadedId, 100000.0f, LoadedChannel, false);
				if (!SubmitPhaseGraph(Component, LoadedDoc, ExpectedRevision))
				{
					Fail(TEXT("T137 loaded graph rejected"));
					return;
				}
				Phase = EPhase::LoadedAccept;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::LoadedAccept)
			{
				if (Component->GetAppliedModuleRevision() != ExpectedRevision)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T137 loaded revision not applied")); }
					return;
				}
				Rig->SetInputs(1.0f, 0.0f, 0.0f, 0);
				Component->SetTriggerChannel(LoadedChannel, true);
				Phase = EPhase::LoadedSettle;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::LoadedSettle)
			{
				if (Now - PhaseStart < 2.5) { return; }
				FCirrovaModuleOutputValue VolumeValue;
				if (!ReadValidOutput(Component, PumpLoadedId, TEXT("CumulativeVolumeM3"), VolumeValue))
				{
					Fail(TEXT("T137 loaded pump output not valid after settle"));
					return;
				}
				LastCumulativeM3 = VolumeValue.Value;
				StartMeasure(Now);
				Phase = EPhase::LoadedMeasure;
				return;
			}

			if (Phase == EPhase::LoadedMeasure)
			{
				FCirrovaModuleOutputValue Value;
				if (ReadValidOutput(Component, PumpLoadedId, TEXT("ShaftOmegaRadPerSec"), Value))
				{
					SumOmega += Value.Value;
				}
				if (ReadValidOutput(Component, PumpLoadedId, TEXT("LoadTorqueNm"), Value))
				{
					SumLoad += Value.Value;
					++ValidLoadCount;
				}
				if (ReadValidOutput(Component, PumpLoadedId, TEXT("MechanicalPowerW"), Value))
				{
					SumPower += Value.Value;
				}
				if (ReadValidOutput(Component, PumpLoadedId, TEXT("CumulativeVolumeM3"), Value))
				{
					LastCumulativeM3 = Value.Value;
				}
				++SampleCount;
				const double Duration = Now - MeasureStart;
				if (Duration < 1.0) { return; }
				const float DeltaLiters = CirrovaTestPump::CubicMetersToLiters(LastCumulativeM3 - StartCumulativeM3);
				LoadedAvgOmega = SampleCount > 0 ? static_cast<float>(SumOmega / SampleCount) : 0.0f;
				LoadedRateLps = DeltaLiters / static_cast<float>(Duration);
				LoadedAvgLoad = ValidLoadCount > 0 ? static_cast<float>(SumLoad / ValidLoadCount) : 0.0f;
				LoadedAvgPower = SampleCount > 0 ? static_cast<float>(SumPower / SampleCount) : 0.0f;
				AddCheck(LoadedRateLps > 0.01f,
					TEXT("T137 loaded pump did not produce: ") + FString::SanitizeFloat(LoadedRateLps));
				AddCheck(UnloadedAvgOmega - LoadedAvgOmega > 0.25f,
					TEXT("T137 loaded free-speed omega was not lower than unloaded: unloaded=")
						+ FString::SanitizeFloat(UnloadedAvgOmega) + TEXT(" loaded=")
						+ FString::SanitizeFloat(LoadedAvgOmega));
				AddCheck(LoadedAvgOmega < UnloadedAvgOmega * 0.97f,
					TEXT("T137 loaded free-speed omega not at least 3% lower than unloaded"));
				AddCheck(LoadedRateLps < UnloadedRateLps * 0.97f,
					TEXT("T137 loaded production rate was not lower than unloaded"));
				AddCheck(ValidLoadCount > SampleCount * 9 / 10,
					TEXT("T137 LoadTorqueNm not valid throughout loaded measurement"));
				AddCheck(FMath::Abs(LoadedAvgLoad - PumpExpectedLoadTorqueNm) < 1.0e-3f,
					TEXT("T137 loaded load torque mismatch: ") + FString::SanitizeFloat(LoadedAvgLoad));
				AddCheck(LoadedAvgPower > 2.0f
					&& FMath::Abs(LoadedAvgPower - (-PumpExpectedLoadTorqueNm) * LoadedAvgOmega) < 1.0f,
					TEXT("T137 loaded mechanical power mismatch: ") + FString::SanitizeFloat(LoadedAvgPower));
				AddMetric(TEXT("t137_loaded_omega_rad_s"), LoadedAvgOmega);
				AddMetric(TEXT("t137_loaded_rate_lps"), LoadedRateLps);
				AddMetric(TEXT("t137_loaded_load_nm"), LoadedAvgLoad);
				AddMetric(TEXT("t137_loaded_power_w"), LoadedAvgPower);

				Rig->SetInputs(0.0f, 0.0f, 0.0f, 0);
				const FCirrovaModuleGraphDocument ReverseDoc = MakeSinglePumpDocument(
					AssemblyId, PumpReverseId, 100000.0f, ReverseChannel, true, GovernorReverseId,
					-12.0f, 4.0f, 1.0f, 10.0f);
				if (!SubmitPhaseGraph(Component, ReverseDoc, ExpectedRevision))
				{
					Fail(TEXT("T137 reverse graph rejected"));
					return;
				}
				Phase = EPhase::ReverseAccept;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ReverseAccept)
			{
				if (Component->GetAppliedModuleRevision() != ExpectedRevision)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T137 reverse revision not applied")); }
					return;
				}
				Component->SetTriggerChannel(ReverseChannel, true);
				Phase = EPhase::ReverseSettle;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ReverseSettle)
			{
				if (Now - PhaseStart < 1.2) { return; }
				FCirrovaModuleOutputValue OmegaValue;
				if (!ReadValidOutput(Component, PumpReverseId, TEXT("ShaftOmegaRadPerSec"), OmegaValue)
					|| OmegaValue.Value > -5.0f)
				{
					if (Now - PhaseStart > 3.0)
					{
						Fail(TEXT("T137 reverse shaft omega not reached: ")
							+ FString::SanitizeFloat(OmegaValue.Value));
					}
					return;
				}
				FCirrovaModuleOutputValue Value;
				ReverseStartCumulative = ReadValidOutput(Component, PumpReverseId, TEXT("CumulativeVolumeM3"), Value)
					? Value.Value : 0.0f;
				ReverseStartEffective = ReadValidOutput(Component, PumpReverseId, TEXT("EffectiveAngleRad"), Value)
					? Value.Value : 0.0f;
				MeasureStart = Now;
				Phase = EPhase::ReverseMeasure;
				return;
			}

			if (Phase == EPhase::ReverseMeasure)
			{
				if (Now - MeasureStart < 0.5) { return; }
				FCirrovaModuleOutputValue OmegaValue;
				FCirrovaModuleOutputValue FlowValue;
				FCirrovaModuleOutputValue ActiveValue;
				FCirrovaModuleOutputValue VolumeValue;
				FCirrovaModuleOutputValue EffectiveValue;
				const bool bOmegaOk = ReadValidOutput(Component, PumpReverseId, TEXT("ShaftOmegaRadPerSec"), OmegaValue);
				const bool bFlowOk = ReadValidOutput(Component, PumpReverseId, TEXT("FlowM3PerSec"), FlowValue);
				const bool bActiveOk = ReadValidOutput(Component, PumpReverseId, TEXT("Active"), ActiveValue);
				const float CurrentCumulative = ReadValidOutput(Component, PumpReverseId, TEXT("CumulativeVolumeM3"), VolumeValue)
					? VolumeValue.Value : 0.0f;
				const float CurrentEffective = ReadValidOutput(Component, PumpReverseId, TEXT("EffectiveAngleRad"), EffectiveValue)
					? EffectiveValue.Value : 0.0f;
				AddCheck(bOmegaOk && OmegaValue.Value < -5.0f,
					TEXT("T137 reverse shaft omega lost negative rotation"));
				AddCheck(bFlowOk && FMath::Abs(FlowValue.Value) < 1.0e-9f,
					TEXT("T137 reverse rotation produced non-zero flow"));
				AddCheck(bActiveOk && ActiveValue.Value < 0.5f,
					TEXT("T137 reverse rotation marked Active"));
				AddCheck(FMath::Abs(CurrentCumulative - ReverseStartCumulative) < 1.0e-9f,
					TEXT("T137 reverse rotation increased cumulative volume"));
				AddCheck(FMath::Abs(CurrentEffective - ReverseStartEffective) < 1.0e-9f,
					TEXT("T137 reverse rotation increased effective angle"));

				const FCirrovaModuleGraphDocument StopDoc = MakeSinglePumpDocument(
					AssemblyId, PumpStopId, 100000.0f, StopChannel, true, GovernorStopId,
					12.0f, 4.0f, 1.0f, 10.0f);
				if (!SubmitPhaseGraph(Component, StopDoc, ExpectedRevision))
				{
					Fail(TEXT("T137 stop graph rejected"));
					return;
				}
				Phase = EPhase::StopAccept;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::StopAccept)
			{
				if (Component->GetAppliedModuleRevision() != ExpectedRevision)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T137 stop revision not applied")); }
					return;
				}
				Rig->SetInputs(0.0f, 0.0f, 0.0f, 0);
				Component->SetTriggerChannel(StopChannel, true);
				Phase = EPhase::StopSettle;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::StopSettle)
			{
				if (Now - PhaseStart < 0.8) { return; }
				FCirrovaModuleOutputValue VolumeValue;
				FCirrovaModuleOutputValue FlowValue;
				if (!ReadValidOutput(Component, PumpStopId, TEXT("CumulativeVolumeM3"), VolumeValue)
					|| VolumeValue.Value < 1.0e-5f
					|| !ReadValidOutput(Component, PumpStopId, TEXT("FlowM3PerSec"), FlowValue)
					|| FlowValue.Value < 1.0e-5f)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T137 stop phase pump did not start producing")); }
					return;
				}
				StockOwner->Ledger.CommitProducedVolume(1, VolumeValue.Value);
				Component->SetTriggerChannel(StopChannel, false);
				MeasureStart = Now;
				Phase = EPhase::StopVerify;
				return;
			}

			if (Phase == EPhase::StopVerify)
			{
				if (Now - MeasureStart < 0.5) { return; }
				FCirrovaModuleOutputValue FlowValue;
				FCirrovaModuleOutputValue ActiveValue;
				FCirrovaModuleOutputValue VolumeValue;
				const bool bFlowOk = ReadValidOutput(Component, PumpStopId, TEXT("FlowM3PerSec"), FlowValue);
				const bool bActiveOk = ReadValidOutput(Component, PumpStopId, TEXT("Active"), ActiveValue);
				if (!bFlowOk || !bActiveOk)
				{
					if (Now - MeasureStart > 2.0) { Fail(TEXT("T137 stop pump outputs not valid")); }
					return;
				}
				if (StopBaselineCumulative <= 0.0f)
				{
					StopBaselineCumulative = ReadValidOutput(Component, PumpStopId, TEXT("CumulativeVolumeM3"), VolumeValue)
						? VolumeValue.Value : 0.0f;
					StopFirstFlow = FlowValue.Value;
					PhaseStart = Now;
					return;
				}
				if (Now - PhaseStart < 0.2) { return; }
				const float CurrentCumulative = ReadValidOutput(Component, PumpStopId, TEXT("CumulativeVolumeM3"), VolumeValue)
					? VolumeValue.Value : 0.0f;
				AddCheck(StopFirstFlow < 1.0e-6f && FlowValue.Value < 1.0e-6f,
					TEXT("T137 stopped pump still reports flow: ") + FString::SanitizeFloat(FlowValue.Value));
				AddCheck(ActiveValue.Value < 0.5f, TEXT("T137 stopped pump still Active"));
				AddCheck(FMath::Abs(CurrentCumulative - StopBaselineCumulative) < 1.0e-9f,
					TEXT("T137 stopped pump kept producing volume"));
				const float StoredBefore = StockOwner->Ledger.GetStoredM3();
				const CirrovaTestPump::FExtractionReceipt Receipt =
					StockOwner->Ledger.Extract(10, 0.0001f);
				AddCheck(Receipt.bAccepted && Receipt.DispensedM3 > 0.0f
					&& Receipt.RemainingM3 < StoredBefore,
					TEXT("T137 stopped pump inventory not extractable"));
				const CirrovaTestPump::FExtractionReceipt Duplicate =
					StockOwner->Ledger.Extract(10, 0.0001f);
				AddCheck(Duplicate.bAlreadyApplied
					&& FMath::Abs(Duplicate.DispensedM3 - Receipt.DispensedM3) < 1.0e-9f,
					TEXT("T137 repeated extraction from stopped inventory was not idempotent"));
				AddMetric(TEXT("t137_stopped_flow_m3_s"), FlowValue.Value);
				AddMetric(TEXT("t137_stop_inventory_extracted_m3"), Receipt.DispensedM3);
				Phase = EPhase::Done;
				Complete(TEXT("T137 free-speed load difference, reverse no-pumping and stopped-pump inventory verified"));
			}
		}
	};

#pragma endregion

#pragma region T138 Full Tank Cut, Empty Extraction, Dual Pump Sharing and Command Rejection

	class FT138PumpTankSharedScenario final : public FCirrovaTestScenario
	{
	public:
		FT138PumpTankSharedScenario() : FCirrovaTestScenario(TEXT("T138"), 40.0f) {}

	private:
		enum class EPhase
		{
			Warmup,
			FullAccept,
			FullRun,
			DualAccept,
			DualRun,
			RejectAccept,
			RejectRun,
			Done,
		};

		static constexpr int64 AssemblyId = 13801;
		static constexpr int64 PumpFullId = 13802;
		static constexpr int64 GovernorFullId = 13803;
		static constexpr int64 PumpDualA = 13811;
		static constexpr int64 PumpDualB = 13812;
		static constexpr int64 GovernorDual = 13813;
		static constexpr int64 HogId = 13821;
		static constexpr int64 PumpRejectId = 13822;
		const FName FullChannel = FName(TEXT("T138FullEnable"));
		const FName DualChannelA = FName(TEXT("T138DualEnableA"));
		const FName DualChannelB = FName(TEXT("T138DualEnableB"));
		const FName RejectChannel = FName(TEXT("T138RejectEnable"));
		static constexpr float FullCapacityM3 = 0.0005f;
		static constexpr float DualCapacityM3 = 0.0008f;

		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		int32 ExpectedRevision = 0;
		TStrongObjectPtr<UTestTankOwner> TankFull;
		TStrongObjectPtr<UTestPumpTankManagerBehavior> ManagerFull;
		TStrongObjectPtr<UTestTankOwner> TankDual;
		TStrongObjectPtr<UTestPumpTankManagerBehavior> ManagerDual;
		double StableStart = -1.0;
		float StableCumulative = 0.0f;

		static bool ReadControlRequest(
			UCirrovaVehicleComponent* Component,
			const FName Channel,
			float& OutValue
		)
		{
			const TMap<FName, float> Requests = Component->GetGameplayControlRequests();
			if (const float* Found = Requests.Find(Channel))
			{
				OutValue = *Found;
				return true;
			}
			return false;
		}

		static bool SubmitPhaseGraph(
			UCirrovaVehicleComponent* Component,
			const FCirrovaModuleGraphDocument& Doc,
			int32& OutExpectedRevision
		)
		{
			FString ValidateError;
			if (!Doc.Validate(ValidateError)) { return false; }
			OutExpectedRevision = Component->GetAppliedModuleRevision() + 1;
			FString Error;
			return Component->TrySetModuleGraph(Doc, Error);
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			RegisterTestPumpExampleModules();
			ACirrovaTestVehicle* Rig = SpawnPumpVehicle(Harness, 1.2f, 300.0f, 0.5f);
			if (!IsValid(Rig) || !IsValid(Rig->GetVehicleComponent()))
			{
				Fail(TEXT("T138 vehicle spawn failed"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("pump_tank_shared"));
			TankFull.Reset(CreateTankOwner(Rig, FullCapacityM3, TEXT("T138TankFull")));
			ManagerFull.Reset(CreateManagerTemplate(Rig, TankFull.Get(), { PumpFullId }, { FullChannel }, 0.01f));
			TankDual.Reset(CreateTankOwner(Rig, DualCapacityM3, TEXT("T138TankDual")));
			ManagerDual.Reset(CreateManagerTemplate(
				Rig, TankDual.Get(), { PumpDualA, PumpDualB }, { DualChannelA, DualChannelB }, 0.01f));
			if (!TankFull.IsValid() || !ManagerFull.IsValid() || !TankDual.IsValid() || !ManagerDual.IsValid())
			{
				Fail(TEXT("T138 tank/manager creation failed"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
			if (!Rig || !Component)
			{
				Fail(TEXT("T138 lost vehicle or component"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				if (Harness.GetRegisteredVehicleCount() < 1) { return; }
				if (Component->GetAppliedModuleRevision() <= 0)
				{
					if (Elapsed > 3.0f) { Fail(TEXT("T138 startup revision not applied")); }
					return;
				}
				const FCirrovaModuleGraphDocument Doc = MakeSinglePumpDocument(
					AssemblyId, PumpFullId, 100000.0f, FullChannel, true, GovernorFullId,
					30.0f, 20.0f, 5.0f, 100.0f);
				if (!SubmitPhaseGraph(Component, Doc, ExpectedRevision))
				{
					Fail(TEXT("T138 full graph rejected"));
					return;
				}
				Component->SetGameplayBehaviorTemplates({ ManagerFull.Get() });
				Rig->SetInputs(0.0f, 0.0f, 0.0f, 0);
				Phase = EPhase::FullAccept;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::FullAccept)
			{
				if (Component->GetAppliedModuleRevision() != ExpectedRevision
					|| Component->GetConfirmedModuleRevision() < ExpectedRevision)
				{
					if (Now - PhaseStart > 4.0) { Fail(TEXT("T138 full revision not confirmed")); }
					return;
				}
				Phase = EPhase::FullRun;
				PhaseStart = Now;
				StableStart = -1.0;
				return;
			}

			if (Phase == EPhase::FullRun)
			{
				FCirrovaModuleOutputValue FlowValue;
				FCirrovaModuleOutputValue ActiveValue;
				FCirrovaModuleOutputValue VolumeValue;
				const bool bFlowOk = ReadValidOutput(Component, PumpFullId, TEXT("FlowM3PerSec"), FlowValue);
				const bool bActiveOk = ReadValidOutput(Component, PumpFullId, TEXT("Active"), ActiveValue);
				const bool bVolumeOk = ReadValidOutput(Component, PumpFullId, TEXT("CumulativeVolumeM3"), VolumeValue);
				float EnableRequest = 1.0f;
				const bool bHasEnable = ReadControlRequest(Component, FullChannel, EnableRequest);
				const bool bFull = TankFull->Ledger.GetStoredM3() >= FullCapacityM3 - 1.0e-7f;
				const bool bIdle = bFlowOk && bActiveOk && FlowValue.Value < 1.0e-6f && ActiveValue.Value < 0.5f;
				const bool bDisabled = bHasEnable && EnableRequest < 0.5f;
				if (bFull && bIdle && bDisabled && bVolumeOk)
				{
					if (StableStart < 0.0)
					{
						StableStart = Now;
						StableCumulative = VolumeValue.Value;
						return;
					}
					if (Now - StableStart < 0.25) { return; }
					const float CurrentCumulative = VolumeValue.Value;
					const float Stored = TankFull->Ledger.GetStoredM3();
					const float Bypassed = TankFull->Ledger.GetBypassedM3();
					AddCheck(Stored <= FullCapacityM3 + 1.0e-7f,
						TEXT("T138 full tank exceeded capacity"));
					AddCheck(FMath::Abs(Stored - FullCapacityM3) < 1.0e-7f,
						TEXT("T138 full tank did not reach capacity"));
					AddCheck(Bypassed >= 0.0f && Bypassed < 5.0e-5f,
						TEXT("T138 full tank bypass out of bounds: ") + FString::SanitizeFloat(Bypassed));
					AddCheck(FMath::Abs((Stored + Bypassed) - CurrentCumulative) < 2.0e-5f,
						TEXT("T138 full tank conservation mismatch"));
					AddCheck(FMath::Abs(CurrentCumulative - StableCumulative) < 1.0e-9f,
						TEXT("T138 full tank pump still producing after cut"));
					AddCheck(EnableRequest < 0.5f, TEXT("T138 full tank did not cut pump enable request"));

					const CirrovaTestPump::FExtractionReceipt First =
						TankFull->Ledger.Extract(1, FullCapacityM3 * 0.4f);
					AddCheck(First.bAccepted && FMath::Abs(First.DispensedM3 - FullCapacityM3 * 0.4f) < 1.0e-7f
						&& FMath::Abs(First.RemainingM3 - FullCapacityM3 * 0.6f) < 1.0e-7f,
						TEXT("T138 extraction from full tank mismatch"));
					const CirrovaTestPump::FExtractionReceipt Duplicate =
						TankFull->Ledger.Extract(1, FullCapacityM3 * 0.4f);
					AddCheck(Duplicate.bAlreadyApplied
						&& FMath::Abs(Duplicate.RemainingM3 - First.RemainingM3) < 1.0e-7f,
						TEXT("T138 duplicate extraction changed tank"));
					const CirrovaTestPump::FExtractionReceipt Second =
						TankFull->Ledger.Extract(2, FullCapacityM3);
					AddCheck(Second.bAccepted
						&& FMath::Abs(Second.DispensedM3 - FullCapacityM3 * 0.6f) < 1.0e-7f
						&& Second.RemainingM3 < 1.0e-9f,
						TEXT("T138 partial extraction to empty mismatch"));
					const CirrovaTestPump::FExtractionReceipt Empty =
						TankFull->Ledger.Extract(3, 0.0001f);
					AddCheck(Empty.bAccepted && Empty.DispensedM3 < 1.0e-9f && Empty.RemainingM3 < 1.0e-9f,
						TEXT("T138 empty extraction should dispense zero"));
					AddMetric(TEXT("t138_full_stored_m3"), Stored);
					AddMetric(TEXT("t138_full_bypass_m3"), Bypassed);
					AddMetric(TEXT("t138_full_produced_m3"), CurrentCumulative);

					const FCirrovaModuleGraphDocument DualDoc = MakeDualPumpDocument(
						AssemblyId, PumpDualA, PumpDualB, GovernorDual, DualChannelA, DualChannelB);
					if (!SubmitPhaseGraph(Component, DualDoc, ExpectedRevision))
					{
						Fail(TEXT("T138 dual graph rejected"));
						return;
					}
					Component->SetGameplayBehaviorTemplates({ ManagerDual.Get() });
					Rig->SetInputs(0.0f, 0.0f, 0.0f, 0);
					Phase = EPhase::DualAccept;
					PhaseStart = Now;
					StableStart = -1.0;
					return;
				}
				if (Now - PhaseStart > 8.0)
				{
					Fail(FString::Printf(
						TEXT("T138 full tank timeout: stored=%.7f flowValid=%d flow=%.8f activeValid=%d active=%.2f enableOk=%d enable=%.2f volumeValid=%d"),
						TankFull->Ledger.GetStoredM3(), bFlowOk ? 1 : 0, FlowValue.Value,
						bActiveOk ? 1 : 0, ActiveValue.Value, bHasEnable ? 1 : 0, EnableRequest,
						bVolumeOk ? 1 : 0));
				}
				return;
			}

			if (Phase == EPhase::DualAccept)
			{
				if (Component->GetAppliedModuleRevision() != ExpectedRevision
					|| Component->GetConfirmedModuleRevision() < ExpectedRevision)
				{
					if (Now - PhaseStart > 4.0) { Fail(TEXT("T138 dual revision not confirmed")); }
					return;
				}
				Phase = EPhase::DualRun;
				PhaseStart = Now;
				StableStart = -1.0;
				return;
			}

			if (Phase == EPhase::DualRun)
			{
				FCirrovaModuleOutputValue FlowA, ActiveA, VolumeA, FlowB, ActiveB, VolumeB;
				const bool bFlowAOk = ReadValidOutput(Component, PumpDualA, TEXT("FlowM3PerSec"), FlowA);
				const bool bActiveAOk = ReadValidOutput(Component, PumpDualA, TEXT("Active"), ActiveA);
				const bool bVolumeAOk = ReadValidOutput(Component, PumpDualA, TEXT("CumulativeVolumeM3"), VolumeA);
				const bool bFlowBOk = ReadValidOutput(Component, PumpDualB, TEXT("FlowM3PerSec"), FlowB);
				const bool bActiveBOk = ReadValidOutput(Component, PumpDualB, TEXT("Active"), ActiveB);
				const bool bVolumeBOk = ReadValidOutput(Component, PumpDualB, TEXT("CumulativeVolumeM3"), VolumeB);
				float EnableA = 1.0f;
				float EnableB = 1.0f;
				const bool bHasEnableA = ReadControlRequest(Component, DualChannelA, EnableA);
				const bool bHasEnableB = ReadControlRequest(Component, DualChannelB, EnableB);
				const bool bFull = TankDual->Ledger.GetStoredM3() >= DualCapacityM3 - 1.0e-7f;
				const bool bIdle = bFlowAOk && bActiveAOk && FlowA.Value < 1.0e-6f && ActiveA.Value < 0.5f
					&& bFlowBOk && bActiveBOk && FlowB.Value < 1.0e-6f && ActiveB.Value < 0.5f;
				const bool bDisabled = bHasEnableA && bHasEnableB && EnableA < 0.5f && EnableB < 0.5f;
				if (bFull && bIdle && bDisabled && bVolumeAOk && bVolumeBOk)
				{
					if (StableStart < 0.0)
					{
						StableStart = Now;
						StableCumulative = VolumeA.Value + VolumeB.Value;
						return;
					}
					if (Now - StableStart < 0.25) { return; }
					const float TotalProduced = VolumeA.Value + VolumeB.Value;
					const float Stored = TankDual->Ledger.GetStoredM3();
					const float Bypassed = TankDual->Ledger.GetBypassedM3();
					AddCheck(VolumeA.Value > 1.0e-5f && VolumeB.Value > 1.0e-5f,
						TEXT("T138 dual pumps did not both produce"));
					AddCheck(Stored <= DualCapacityM3 + 1.0e-7f
						&& FMath::Abs(Stored - DualCapacityM3) < 1.0e-7f,
						TEXT("T138 dual shared capacity not reached or exceeded"));
					AddCheck(FMath::Abs((Stored + Bypassed) - TotalProduced) < 3.0e-5f,
						TEXT("T138 dual conservation mismatch"));
					AddCheck(FMath::Abs(TotalProduced - StableCumulative) < 1.0e-9f,
						TEXT("T138 dual pumps kept producing after full cut"));
					AddMetric(TEXT("t138_dual_produced_a_m3"), VolumeA.Value);
					AddMetric(TEXT("t138_dual_produced_b_m3"), VolumeB.Value);
					AddMetric(TEXT("t138_dual_stored_m3"), Stored);
					AddMetric(TEXT("t138_dual_bypass_m3"), Bypassed);

					Component->ClearGameplayBehaviorTemplates();
					FCirrovaModuleGraphDocument RejectDoc;
					RejectDoc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
					RejectDoc.AssemblyId = AssemblyId;
					AddSource(RejectDoc, 1, RejectChannel);
					AddAnchor(RejectDoc, 101, FName(TEXT("Pto1")));
					AddAnchor(RejectDoc, 102, FName(TEXT("Pto2")));
					RejectDoc.Modules.Add(MakeHogGraphModule(HogId));
					RejectDoc.Modules.Add(MakePumpGraphModule(PumpRejectId, 100000.0f));
					AddEdge(RejectDoc, 1, 1, CirrovaModuleGraph::SourcePort, PumpRejectId, FName(TEXT("Trigger")));
					AddEdge(RejectDoc, 2, 101, CirrovaModuleGraph::ShaftPort, HogId, FName(TEXT("Shaft")));
					AddEdge(RejectDoc, 3, 102, CirrovaModuleGraph::ShaftPort, PumpRejectId, FName(TEXT("Shaft")));
					if (!SubmitPhaseGraph(Component, RejectDoc, ExpectedRevision))
					{
						Fail(TEXT("T138 reject graph rejected"));
						return;
					}
					Rig->SetInputs(0.0f, 0.0f, 0.0f, 0);
					Phase = EPhase::RejectAccept;
					PhaseStart = Now;
					return;
				}
				if (Now - PhaseStart > 8.0)
				{
					Fail(FString::Printf(
						TEXT("T138 dual timeout: stored=%.7f a=%.6f b=%.6f flowA=%.7f flowB=%.7f enableA=%.2f enableB=%.2f"),
						TankDual->Ledger.GetStoredM3(), VolumeA.Value, VolumeB.Value,
						FlowA.Value, FlowB.Value, EnableA, EnableB));
				}
				return;
			}

			if (Phase == EPhase::RejectAccept)
			{
				if (Component->GetAppliedModuleRevision() != ExpectedRevision)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T138 reject revision not applied")); }
					return;
				}
				Rig->SetInputs(1.0f, 0.0f, 0.0f, 0);
				Component->SetTriggerChannel(RejectChannel, true);
				PhaseStart = Now;
				Phase = EPhase::RejectRun;
				return;
			}

			if (Phase == EPhase::RejectRun)
			{
				if (Now - PhaseStart < 1.0) { return; }
				FCirrovaModuleOutputValue OmegaValue;
				FCirrovaModuleOutputValue ActiveValue;
				FCirrovaModuleOutputValue FlowValue;
				FCirrovaModuleOutputValue VolumeValue;
				FCirrovaModuleOutputValue LoadValue;
				const bool bOmegaOk = ReadValidOutput(Component, PumpRejectId, TEXT("ShaftOmegaRadPerSec"), OmegaValue);
				const bool bActiveOk = ReadValidOutput(Component, PumpRejectId, TEXT("Active"), ActiveValue);
				const bool bFlowOk = ReadValidOutput(Component, PumpRejectId, TEXT("FlowM3PerSec"), FlowValue);
				const bool bVolumeOk = ReadValidOutput(Component, PumpRejectId, TEXT("CumulativeVolumeM3"), VolumeValue);
				const bool bLoadOk = ReadValidOutput(Component, PumpRejectId, TEXT("LoadTorqueNm"), LoadValue);
				AddCheck(bOmegaOk && OmegaValue.Value > 0.05f,
					TEXT("T138 rejection test shaft did not spin: ")
						+ FString::SanitizeFloat(OmegaValue.Value));
				AddCheck(bActiveOk && ActiveValue.Value < 0.5f,
					TEXT("T138 pump with rejected load command reported Active"));
				AddCheck(bFlowOk && FMath::Abs(FlowValue.Value) < 1.0e-9f,
					TEXT("T138 pump with rejected load command produced flow"));
				AddCheck(!bVolumeOk || FMath::Abs(VolumeValue.Value) < 1.0e-9f,
					TEXT("T138 pump with rejected load command produced volume"));
				AddCheck(!bLoadOk, TEXT("T138 rejected load command still reported valid load output"));
				AddMetric(TEXT("t138_reject_omega_rad_s"), bOmegaOk ? OmegaValue.Value : 0.0f);
				AddMetric(TEXT("t138_reject_flow_m3_s"), bFlowOk ? FlowValue.Value : 0.0f);
				Phase = EPhase::Done;
				Complete(TEXT("T138 full tank cut, empty/duplicate extraction, dual pump sharing and rejected command behavior verified"));
			}
		}
	};

#pragma endregion

#pragma region T139 Presentation and Independent Composition

	class FT139PumpPresentationScenario final : public FCirrovaTestScenario
	{
	public:
		FT139PumpPresentationScenario() : FCirrovaTestScenario(TEXT("T139"), 30.0f) {}

	private:
		enum class EPhase
		{
			Warmup,
			AcceptWait,
			Measure,
			AfterClear,
			AfterReplace,
			Done,
		};

		static constexpr int64 PumpId = 13901;
		static constexpr int64 GovernorId = 13902;
		const FName Channel0 = FName(TEXT("T139Enable0"));
		const FName Channel1 = FName(TEXT("T139Enable1"));

		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		int32 ExpectedRevision0 = 0;
		int32 ExpectedRevision1 = 0;
		TStrongObjectPtr<UTestTankOwner> Tank0;
		TStrongObjectPtr<UTestTankOwner> Tank1;
		TStrongObjectPtr<UTestPumpTankManagerBehavior> Manager0;
		TStrongObjectPtr<UTestPumpTankManagerBehavior> Manager1;
		TStrongObjectPtr<UTestPumpTankManagerBehavior> Manager1Replacement;
		TStrongObjectPtr<UCirrovaTestPresentationTarget> LevelTarget0;
		TStrongObjectPtr<UCirrovaTestPresentationTarget> SpeedTarget0;
		TStrongObjectPtr<UCirrovaTestPresentationTarget> LevelTarget1;
		TStrongObjectPtr<UCirrovaTestPresentationTarget> SpeedTarget1;
		USceneComponent* ShaftVisual0 = nullptr;
		USceneComponent* ShaftVisual1 = nullptr;
		TArray<FCirrovaPresentationBinding> BindingsV1;
		float StoredBeforeClear = 0.0f;
		float StoredBeforeReplace = 0.0f;
		float ClearBaselineCumulative = 0.0f;

		static bool SubmitPhaseGraph(
			UCirrovaVehicleComponent* Component,
			const FCirrovaModuleGraphDocument& Doc,
			int32& OutExpectedRevision
		)
		{
			FString ValidateError;
			if (!Doc.Validate(ValidateError)) { return false; }
			OutExpectedRevision = Component->GetAppliedModuleRevision() + 1;
			FString Error;
			return Component->TrySetModuleGraph(Doc, Error);
		}

		static TArray<FCirrovaPresentationBinding> MakePumpBindings(
			ACirrovaTestVehicle* Rig,
			UTestPumpTankManagerBehavior* Manager,
			USceneComponent*& OutShaftVisual,
			TStrongObjectPtr<UCirrovaTestPresentationTarget>& OutLevelTarget,
			TStrongObjectPtr<UCirrovaTestPresentationTarget>& OutSpeedTarget
		)
		{
			TArray<FCirrovaPresentationBinding> Bindings;
			if (!IsValid(Rig) || !Manager) { return Bindings; }
			AActor* Actor = Rig;
			USceneComponent* Root = Actor->GetRootComponent();
			OutShaftVisual = CirrovaTestPresentation::AddVisualTarget(
				Actor, Root, FName(*FString::Printf(TEXT("%sPumpShaft"), *Actor->GetName())));
			UAudioComponent* Audio = CirrovaTestPresentation::AddAudioTarget(
				Actor, Root, FName(*FString::Printf(TEXT("%sPumpAudio"), *Actor->GetName())));
			UCirrovaTestPresentationTarget* Level = CirrovaTestPresentation::AddCustomTarget(
				Actor, FName(*FString::Printf(TEXT("%sLevel"), *Actor->GetName())));
			UCirrovaTestPresentationTarget* Speed = CirrovaTestPresentation::AddCustomTarget(
				Actor, FName(*FString::Printf(TEXT("%sSpeed"), *Actor->GetName())));
			OutLevelTarget.Reset(Level);
			OutSpeedTarget.Reset(Speed);

			FCirrovaPresentationBinding Shaft;
			Shaft.BindingName = FName(TEXT("PumpShaft"));
			Shaft.Source = ECirrovaPresentationSource::GameplayValue;
			Shaft.TargetKind = ECirrovaPresentationTargetKind::SceneComponentTransform;
			Shaft.SceneTarget = OutShaftVisual;
			Shaft.DataKey = Manager->GetAngleKey(PumpId);
			Shaft.bGameplayValueRotate = true;
			Shaft.SpinAxisLocal = FVector(0.0f, 0.0f, 1.0f);
			Shaft.bAnimateTravel = false;
			Shaft.bAnimateSteer = false;
			Shaft.bAnimateSpin = false;
			Bindings.Add(Shaft);

			FCirrovaPresentationBinding Sound;
			Sound.BindingName = FName(TEXT("WaterSound"));
			Sound.Source = ECirrovaPresentationSource::GameplayValue;
			Sound.TargetKind = ECirrovaPresentationTargetKind::AudioParameter;
			Sound.AudioTarget = Audio;
			Sound.DataKey = Manager->GetTankFlowKey();
			Sound.ParameterName = FName(TEXT("PumpFlow"));
			Bindings.Add(Sound);

			FCirrovaPresentationBinding LevelBinding;
			LevelBinding.BindingName = FName(TEXT("TankLevel"));
			LevelBinding.Source = ECirrovaPresentationSource::GameplayValue;
			LevelBinding.TargetKind = ECirrovaPresentationTargetKind::CustomTarget;
			LevelBinding.CustomTarget = Level;
			LevelBinding.DataKey = UTestPumpTankManagerBehavior::GetTankLevelKey();
			LevelBinding.ParameterName = FName(TEXT("TankLevel"));
			Bindings.Add(LevelBinding);

			FCirrovaPresentationBinding SpeedBinding;
			SpeedBinding.BindingName = FName(TEXT("PumpSpeed"));
			SpeedBinding.Source = ECirrovaPresentationSource::GameplayValue;
			SpeedBinding.TargetKind = ECirrovaPresentationTargetKind::CustomTarget;
			SpeedBinding.CustomTarget = Speed;
			SpeedBinding.DataKey = Manager->GetSpeedKey(PumpId);
			SpeedBinding.ParameterName = FName(TEXT("PumpSpeed"));
			Bindings.Add(SpeedBinding);
			return Bindings;
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			RegisterTestPumpExampleModules();
			ACirrovaTestVehicle* Rig0 = SpawnPumpVehicle(Harness, 0.0f, 6000.0f, 0.5f, FVector(0.0f, 0.0f, 0.0f));
			ACirrovaTestVehicle* Rig1 = SpawnPumpVehicle(Harness, 0.0f, 6000.0f, 0.5f, FVector(0.0f, 3000.0f, 0.0f));
			if (!IsValid(Rig0) || !IsValid(Rig1) || !IsValid(Rig0->GetVehicleComponent())
				|| !IsValid(Rig1->GetVehicleComponent()))
			{
				Fail(TEXT("T139 vehicle spawn failed"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("pump_presentation_off"));
			Harness.SetVehicleLabel(1, TEXT("pump_presentation_on"));

			Tank0.Reset(CreateTankOwner(Rig0, 0.01f, TEXT("T139Tank0")));
			Tank1.Reset(CreateTankOwner(Rig1, 0.01f, TEXT("T139Tank1")));
			Manager0.Reset(CreateManagerTemplate(Rig0, Tank0.Get(), { PumpId }, { Channel0 }, 0.01f));
			Manager1.Reset(CreateManagerTemplate(Rig1, Tank1.Get(), { PumpId }, { Channel1 }, 0.01f));
			Manager1Replacement.Reset(CreateManagerTemplate(Rig1, Tank1.Get(), { PumpId }, { Channel1 }, 0.02f));
			if (!Tank0.IsValid() || !Tank1.IsValid() || !Manager0.IsValid() || !Manager1.IsValid()
				|| !Manager1Replacement.IsValid())
			{
				Fail(TEXT("T139 tank/manager creation failed"));
				return;
			}

			USceneComponent* TempShaft0 = nullptr;
			USceneComponent* TempShaft1 = nullptr;
			const TArray<FCirrovaPresentationBinding> Bindings0 = MakePumpBindings(
				Rig0, Manager0.Get(), TempShaft0, LevelTarget0, SpeedTarget0);
			ShaftVisual0 = TempShaft0;
			BindingsV1 = MakePumpBindings(Rig1, Manager1.Get(), TempShaft1, LevelTarget1, SpeedTarget1);
			ShaftVisual1 = TempShaft1;
			if (Bindings0.Num() != 4 || BindingsV1.Num() != 4)
			{
				Fail(TEXT("T139 presentation binding construction failed"));
				return;
			}
			UCirrovaVehicleComponent* Component0 = Rig0->GetVehicleComponent();
			UCirrovaVehicleComponent* Component1 = Rig1->GetVehicleComponent();
			Component0->SetPresentationBindings(Bindings0);
			Component1->SetPresentationBindings(BindingsV1);
			const bool bErrors0 = HasPresentationError(Component0->GetPresentationDiagnostics());
			const bool bErrors1 = HasPresentationError(Component1->GetPresentationDiagnostics());
			AddCheck(!bErrors0, TEXT("T139 presentation-off bindings invalid: ")
				+ DescribePresentationErrors(Component0->GetPresentationDiagnostics()));
			AddCheck(!bErrors1, TEXT("T139 presentation-on bindings invalid: ")
				+ DescribePresentationErrors(Component1->GetPresentationDiagnostics()));
			Component0->SetPresentationEnabled(false);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Rig0 = Harness.GetVehicle(0);
			ACirrovaTestVehicle* Rig1 = Harness.GetVehicle(1);
			UCirrovaVehicleComponent* Component0 = IsValid(Rig0) ? Rig0->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* Component1 = IsValid(Rig1) ? Rig1->GetVehicleComponent() : nullptr;
			if (!Component0 || !Component1)
			{
				Fail(TEXT("T139 lost vehicle components"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				if (Harness.GetRegisteredVehicleCount() < 2) { return; }
				if (Component0->GetAppliedModuleRevision() <= 0 || Component1->GetAppliedModuleRevision() <= 0)
				{
					if (Elapsed > 3.0f) { Fail(TEXT("T139 startup revisions not applied")); }
					return;
				}
				const FCirrovaModuleGraphDocument Doc0 = MakeSinglePumpDocument(
					13901, PumpId, 100000.0f, Channel0, true, GovernorId, 30.0f, 20.0f, 5.0f, 100.0f);
				const FCirrovaModuleGraphDocument Doc1 = MakeSinglePumpDocument(
					13902, PumpId, 100000.0f, Channel1, true, GovernorId, 30.0f, 20.0f, 5.0f, 100.0f);
				if (!SubmitPhaseGraph(Component0, Doc0, ExpectedRevision0)
					|| !SubmitPhaseGraph(Component1, Doc1, ExpectedRevision1))
				{
					Fail(TEXT("T139 graph rejected"));
					return;
				}
				Component0->SetGameplayBehaviorTemplates({ Manager0.Get() });
				Component1->SetGameplayBehaviorTemplates({ Manager1.Get() });
				Phase = EPhase::AcceptWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::AcceptWait)
			{
				if (Component0->GetAppliedModuleRevision() != ExpectedRevision0
					|| Component0->GetConfirmedModuleRevision() < ExpectedRevision0
					|| Component1->GetAppliedModuleRevision() != ExpectedRevision1
					|| Component1->GetConfirmedModuleRevision() < ExpectedRevision1)
				{
					if (Now - PhaseStart > 4.0) { Fail(TEXT("T139 graph revisions not confirmed")); }
					return;
				}
				FCirrovaModuleOutputValue Volume0, Volume1;
				if (!ReadValidOutput(Component0, PumpId, TEXT("CumulativeVolumeM3"), Volume0)
					|| !ReadValidOutput(Component1, PumpId, TEXT("CumulativeVolumeM3"), Volume1)
					|| Volume0.Value <= 1.0e-5f || Volume1.Value <= 1.0e-5f)
				{
					if (Now - PhaseStart > 5.0) { Fail(TEXT("T139 pumps did not start producing")); }
					return;
				}
				Phase = EPhase::Measure;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::Measure)
			{
				if (Now - PhaseStart < 1.5) { return; }
				FCirrovaModuleOutputValue Volume0, Volume1, Flow0, Flow1, Load0, Load1;
				const bool bVolume0 = ReadValidOutput(Component0, PumpId, TEXT("CumulativeVolumeM3"), Volume0);
				const bool bVolume1 = ReadValidOutput(Component1, PumpId, TEXT("CumulativeVolumeM3"), Volume1);
				const bool bFlow0 = ReadValidOutput(Component0, PumpId, TEXT("FlowM3PerSec"), Flow0);
				const bool bFlow1 = ReadValidOutput(Component1, PumpId, TEXT("FlowM3PerSec"), Flow1);
				const bool bLoad0 = ReadValidOutput(Component0, PumpId, TEXT("LoadTorqueNm"), Load0);
				const bool bLoad1 = ReadValidOutput(Component1, PumpId, TEXT("LoadTorqueNm"), Load1);
				if (!bVolume0 || !bVolume1 || !bFlow0 || !bFlow1 || !bLoad0 || !bLoad1)
				{
					Fail(TEXT("T139 pump outputs invalid during comparison"));
					return;
				}
				const float Stored0 = Tank0->Ledger.GetStoredM3();
				const float Stored1 = Tank1->Ledger.GetStoredM3();
				const float CumTolerance = FMath::Max(6.0e-5f, 0.15f * FMath::Max(Volume0.Value, Volume1.Value));
				const float StoredTolerance = FMath::Max(6.0e-5f, 0.15f * FMath::Max(Stored0, Stored1));
				AddCheck(Volume0.Value > 0.0002f && Volume1.Value > 0.0002f,
					TEXT("T139 pump cumulative volume too small"));
				AddCheck(Flow0.Value > 0.0001f && Flow1.Value > 0.0001f,
					TEXT("T139 pump flow too small"));
				AddCheck(FMath::Abs(Volume0.Value - Volume1.Value) < CumTolerance,
					FString::Printf(TEXT("T139 presentation on/off changed pump volume: off=%.7f on=%.7f"),
						Volume0.Value, Volume1.Value));
				AddCheck(FMath::Abs(Stored0 - Stored1) < StoredTolerance,
					FString::Printf(TEXT("T139 presentation on/off changed tank stored: off=%.7f on=%.7f"),
						Stored0, Stored1));
				AddCheck(FMath::Abs(Load0.Value - PumpExpectedLoadTorqueNm) < 1.0e-3f
					&& FMath::Abs(Load1.Value - PumpExpectedLoadTorqueNm) < 1.0e-3f,
					TEXT("T139 presentation on/off changed pump load torque"));
				AddCheck(!Component0->IsPresentationEnabled() && Component1->IsPresentationEnabled(),
					TEXT("T139 presentation enabled flags unexpected"));
				AddCheck(ShaftVisual0 && ShaftVisual0->GetRelativeTransform().GetRotation().IsIdentity(1.0e-3f),
					TEXT("T139 presentation-off shaft visual was not at rest"));

				const float ExtractRequest = 5.0e-5f;
				const CirrovaTestPump::FExtractionReceipt Extract0 = Tank0->Ledger.Extract(500, ExtractRequest);
				const CirrovaTestPump::FExtractionReceipt Extract1 = Tank1->Ledger.Extract(500, ExtractRequest);
				AddCheck(Extract0.bAccepted && Extract1.bAccepted
					&& FMath::Abs(Extract0.DispensedM3 - Extract1.DispensedM3) < 1.0e-6f
					&& Extract0.DispensedM3 > 0.0f,
					TEXT("T139 presentation on/off changed extraction"));

				FCirrovaPresentationSample ShaftSample, SoundSample, LevelSample, SpeedSample;
				const bool bShaftSample = Component1->TryGetPresentationSample(0, ShaftSample);
				const bool bSoundSample = Component1->TryGetPresentationSample(1, SoundSample);
				const bool bLevelSample = Component1->TryGetPresentationSample(2, LevelSample);
				const bool bSpeedSample = Component1->TryGetPresentationSample(3, SpeedSample);
				AddCheck(bShaftSample && ShaftSample.bValid
					&& ShaftVisual1 && !ShaftVisual1->GetRelativeTransform().GetRotation().IsIdentity(1.0e-3f),
					TEXT("T139 presentation shaft animation not rotating"));
				AddCheck(bSoundSample && SoundSample.bValid && SoundSample.Value > 0.05f,
					TEXT("T139 water sound flow value not driven by pump flow: ")
						+ FString::SanitizeFloat(SoundSample.Value));
				AddCheck(bLevelSample && LevelSample.bValid && LevelSample.Value > 0.001f && LevelSample.Value <= 1.0f,
					TEXT("T139 tank level value not driven by inventory: ")
						+ FString::SanitizeFloat(LevelSample.Value));
				AddCheck(bSpeedSample && SpeedSample.bValid && SpeedSample.Value > 1.0f,
					TEXT("T139 pump speed value missing: ") + FString::SanitizeFloat(SpeedSample.Value));
				AddCheck(LevelTarget1.IsValid() && LevelTarget1->GetSampleCount() > 0
					&& SpeedTarget1.IsValid() && SpeedTarget1->GetSampleCount() > 0,
					TEXT("T139 custom presentation targets received no samples"));
				AddMetric(TEXT("t139_off_volume_m3"), Volume0.Value);
				AddMetric(TEXT("t139_on_volume_m3"), Volume1.Value);
				AddMetric(TEXT("t139_off_stored_m3"), Stored0);
				AddMetric(TEXT("t139_on_stored_m3"), Stored1);
				AddMetric(TEXT("t139_sound_value"), SoundSample.Value);
				AddMetric(TEXT("t139_level_value"), LevelSample.Value);
				AddMetric(TEXT("t139_speed_value"), SpeedSample.Value);

				StoredBeforeClear = Tank1->Ledger.GetStoredM3();
				FCirrovaModuleOutputValue BaselineVolume;
				ClearBaselineCumulative = ReadValidOutput(Component1, PumpId, TEXT("CumulativeVolumeM3"), BaselineVolume)
					? BaselineVolume.Value : 0.0f;
				Component1->SetPresentationBindings({});
				Phase = EPhase::AfterClear;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::AfterClear)
			{
				if (Now - PhaseStart < 0.3) { return; }
				FCirrovaModuleOutputValue Load1, Volume1;
				const bool bLoad1 = ReadValidOutput(Component1, PumpId, TEXT("LoadTorqueNm"), Load1);
				const bool bVolume1 = ReadValidOutput(Component1, PumpId, TEXT("CumulativeVolumeM3"), Volume1);
				AddCheck(bLoad1 && FMath::Abs(Load1.Value - PumpExpectedLoadTorqueNm) < 1.0e-3f,
					TEXT("T139 clearing presentation affected pump load"));
				AddCheck(bVolume1 && Volume1.Value > ClearBaselineCumulative + 1.0e-5f,
					TEXT("T139 clearing presentation stopped pump production"));
				AddCheck(Tank1->Ledger.GetStoredM3() > StoredBeforeClear + 1.0e-5f,
					TEXT("T139 clearing presentation stopped tank settlement"));
				AddCheck(ShaftVisual1 && ShaftVisual1->GetRelativeTransform().GetRotation().IsIdentity(1.0e-3f),
					TEXT("T139 clearing bindings did not restore shaft visual rest pose"));

				Component1->SetPresentationBindings(BindingsV1);
				Component1->SetGameplayBehaviorTemplates({ Manager1Replacement.Get() });
				AddCheck(!HasPresentationError(Component1->GetPresentationDiagnostics()),
					TEXT("T139 re-applied presentation bindings invalid: ")
						+ DescribePresentationErrors(Component1->GetPresentationDiagnostics()));
				StoredBeforeReplace = Tank1->Ledger.GetStoredM3();
				Phase = EPhase::AfterReplace;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::AfterReplace)
			{
				if (Now - PhaseStart < 0.4) { return; }
				FCirrovaModuleOutputValue Load1, Volume1;
				const bool bLoad1 = ReadValidOutput(Component1, PumpId, TEXT("LoadTorqueNm"), Load1);
				const bool bVolume1 = ReadValidOutput(Component1, PumpId, TEXT("CumulativeVolumeM3"), Volume1);
				AddCheck(bLoad1 && FMath::Abs(Load1.Value - PumpExpectedLoadTorqueNm) < 1.0e-3f,
					TEXT("T139 replacing manager presentation affected pump load"));
				AddCheck(bVolume1 && Volume1.Value > ClearBaselineCumulative,
					TEXT("T139 replacing manager stopped pump production"));
				AddCheck(Tank1->Ledger.GetStoredM3() > StoredBeforeReplace + 1.0e-5f,
					TEXT("T139 replacing manager template reset/lost tank inventory"));
				const CirrovaTestPump::FExtractionReceipt Receipt = Tank1->Ledger.Extract(501, 5.0e-5f);
				AddCheck(Receipt.bAccepted && Receipt.DispensedM3 > 0.0f,
					TEXT("T139 extraction failed after presentation/manager replacement"));
				FCirrovaPresentationSample ShaftSample;
				AddCheck(Component1->TryGetPresentationSample(0, ShaftSample) && ShaftSample.bValid,
					TEXT("T139 presentation samples did not resume after re-binding"));
				AddCheck(Component1->FindGameplayBehaviorInstance(
					FName(TEXT("PumpTankManagerScope")), 0, FName(TEXT("PumpTankManager"))) != nullptr,
					TEXT("T139 replacement manager behavior not active"));
				AddMetric(TEXT("t139_after_replace_stored_m3"), Tank1->Ledger.GetStoredM3());
				Phase = EPhase::Done;
				Complete(TEXT("T139 pump/tank presentation drivers and independent composition verified"));
			}
		}
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreatePumpResourceScenario(const FString& Name)
{
	if (Name == TEXT("T135")) { return MakeUnique<FT135PumpModelLedgerScenario>(); }
	if (Name == TEXT("T136")) { return MakeUnique<FT136PumpFixedSpeedScenario>(); }
	if (Name == TEXT("T137")) { return MakeUnique<FT137PumpFreeSpeedStopScenario>(); }
	if (Name == TEXT("T138")) { return MakeUnique<FT138PumpTankSharedScenario>(); }
	if (Name == TEXT("T139")) { return MakeUnique<FT139PumpPresentationScenario>(); }
	return nullptr;
}
