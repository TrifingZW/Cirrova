#include "CirrovaTestModuleFixtures.h"

#include "CirrovaSimulationKernels.h"
#include "CirrovaTestPumpExample.h"

#include <memory>
#include <string>
#include <vector>

namespace
{
	std::string PortNameUtf8(const FName Name)
	{
		const FString Text = Name.ToString();
		return std::string(TCHAR_TO_UTF8(*Text));
	}

	CirrovaSimulation::FPortDescriptor MakeDescriptor(
		const FName Name,
		const CirrovaSimulation::EDomain Domain,
		const CirrovaSimulation::EDirection Direction,
		const int32 MaxConnections
	)
	{
		CirrovaSimulation::FPortDescriptor Descriptor;
		Descriptor.Name = PortNameUtf8(Name);
		Descriptor.Domain = Domain;
		Descriptor.Direction = Direction;
		Descriptor.MaxConnections = static_cast<uint32>(FMath::Max(MaxConnections, 1));
		return Descriptor;
	}

	std::vector<CirrovaSimulation::FPortDescriptor> ToKernelPorts(const UCirrovaModule& Owner)
	{
		std::vector<CirrovaSimulation::FPortDescriptor> Ports;
		Ports.reserve(static_cast<size_t>(Owner.Ports.Num()));
		for (const FCirrovaModulePortDecl& Port : Owner.Ports)
		{
			Ports.push_back(MakeDescriptor(Port.Name, Port.Domain, Port.Direction, Port.MaxConnections));
		}
		return Ports;
	}

	void AddInputPort(UCirrovaModule& Module, const TCHAR* Name, const CirrovaSimulation::EDomain Domain)
	{
		FCirrovaModulePortDecl Port;
		Port.Name = FName(Name);
		Port.Domain = Domain;
		Port.Direction = CirrovaSimulation::EDirection::Input;
		Port.MaxConnections = 1;
		Module.Ports.Add(Port);
	}

	void AddOutput(
		UCirrovaModule& Module,
		const TCHAR* Key,
		const ECirrovaSamplePhase Phase,
		const ECirrovaOutputUnit Unit,
		const bool bRequiresConnection,
		const TCHAR* Semantics
	)
	{
		FCirrovaModuleOutputDecl Output;
		Output.Key = FName(Key);
		Output.Phase = Phase;
		Output.Unit = Unit;
		Output.bContinuous = true;
		Output.bRequiresConnection = bRequiresConnection;
		Output.Semantics = Semantics;
		Module.Outputs.Add(Output);
	}

	/** 上下文探针执行器：把物理线程收到的上下文编码进动画状态供 GT 断言。 */
	class FTestContextProbeExecutor final : public FCirrovaModuleExecutor
	{
	public:
		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer&) override
		{
			const FCirrovaModulePortSample* TriggerSample = Context.FindSignalInput(FName(TEXT("trigger")));
			if (!TriggerSample) { TriggerSample = Context.FindSignalInput(FName(TEXT("Trigger"))); }
			const float Level = TriggerSample && TriggerSample->bValid && FMath::IsFinite(TriggerSample->Value)
				? FMath::Clamp(TriggerSample->Value, 0.0f, 1.0f)
				: 0.0f;
			TriggerLevel = Level;
			Throttle = Context.Throttle;
			Steering = Context.Steering;
			VehicleSpeed = Context.VehicleSpeedMps;
			bTriggered = Level > 0.5f;
			bEngineEnabled = Context.bEngineEnabled;
			Gear = Context.CurrentGear;
			EngineRPM = Context.EngineRPM;
		}

		virtual void GetAnimationState(FCirrovaModuleAnimationState& Out) const override
		{
			Out = FCirrovaModuleAnimationState();
			Out.bTranslate = true;
			Out.LocalTranslation = FVector(TriggerLevel, Throttle, VehicleSpeed);
			Out.bRotate = true;
			Out.LocalRotation = FQuat(FVector::UpVector, bTriggered ? PI : 0.0f);
			Out.Scalar = (bEngineEnabled ? 1.0f : -1.0f)
				+ static_cast<float>(Gear) * 0.001f + Steering * 0.0001f;
		}

	private:
		float TriggerLevel = -1.0f;
		float Throttle = 0.0f;
		float Steering = 0.0f;
		float VehicleSpeed = 0.0f;
		bool bTriggered = false;
		bool bEngineEnabled = true;
		int32 Gear = 0;
		float EngineRPM = 0.0f;
	};
}

UTestContextProbeModule::UTestContextProbeModule()
{
	TypeId = FName(TEXT("ContextProbe"));
	DisplayName = FText::FromString(TEXT("上下文探针"));
	Description = FText::FromString(TEXT("测试用上下文探针模块"));
	Category = FName(TEXT("Test"));
	AddInputPort(*this, TEXT("trigger"), CirrovaSimulation::EDomain::SignalScalar);
	PhysicsStrategyClass = UTestContextProbePhysicsStrategy::StaticClass();
}

void UTestContextProbePhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	Out.Kernel = std::make_shared<CirrovaSimulation::FModuleKernel>(ToKernelPorts(Owner));
	Out.Executor = MakeShared<FTestContextProbeExecutor, ESPMode::ThreadSafe>();
}

UTestPumpModule::UTestPumpModule()
{
	TypeId = FName(TEXT("Pump"));
	DisplayName = FText::FromString(TEXT("测试泵"));
	Description = FText::FromString(TEXT("测试用水泵模块"));
	Category = FName(TEXT("Test"));
	AddInputPort(*this, TEXT("trigger"), CirrovaSimulation::EDomain::SignalScalar);
	AddInputPort(*this, TEXT("shaft"), CirrovaSimulation::EDomain::Rotational1D);
	AddOutput(*this, TEXT("ShaftOmegaRadPerSec"), ECirrovaSamplePhase::PostSolveResult,
		ECirrovaOutputUnit::RadiansPerSecond, true, TEXT("求解后实际轴角速度（rad/s）"));
	AddOutput(*this, TEXT("CumulativeShaftAngleRad"), ECirrovaSamplePhase::PostSolveResult,
		ECirrovaOutputUnit::Radians, true, TEXT("按逐子步步后轴速累计的轴转角（rad）"));
	AddOutput(*this, TEXT("EffectiveAngleRad"), ECirrovaSamplePhase::PostSolveResult,
		ECirrovaOutputUnit::Radians, true, TEXT("有效抽水转角累计（rad）"));
	AddOutput(*this, TEXT("StepProducedVolumeM3"), ECirrovaSamplePhase::PostSolveResult,
		ECirrovaOutputUnit::CubicMeters, true, TEXT("本物理步逐子步累计的有效排量（m³）"));
	AddOutput(*this, TEXT("CumulativeVolumeM3"), ECirrovaSamplePhase::PostSolveResult,
		ECirrovaOutputUnit::CubicMeters, true, TEXT("模块生命周期累计有效排量（m³）"));
	AddOutput(*this, TEXT("FlowM3PerSec"), ECirrovaSamplePhase::PostSolveResult,
		ECirrovaOutputUnit::CubicMetersPerSecond, true, TEXT("本物理步有效流量（m³/s）"));
	AddOutput(*this, TEXT("LoadTorqueNm"), ECirrovaSamplePhase::PreSolveInput,
		ECirrovaOutputUnit::NewtonMeters, true, TEXT("本步提交的负载扭矩命令（N·m）"));
	AddOutput(*this, TEXT("MechanicalPowerW"), ECirrovaSamplePhase::PostSolveResult,
		ECirrovaOutputUnit::Watts, true, TEXT("本步泵吸收机械功率（W）"));
	AddOutput(*this, TEXT("Active"), ECirrovaSamplePhase::PostSolveResult,
		ECirrovaOutputUnit::Bool, false, TEXT("最后一个物理子步是否处于正向有效抽水状态"));
	PhysicsStrategyClass = UTestPumpPhysicsStrategy::StaticClass();
}

void UTestPumpPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	CirrovaTestPump::FPumpParams Params;
	Params.DisplacementM3PerRev = DisplacementM3PerRev;
	Params.PressureDeltaPa = PressureDeltaPa;
	Params.VolumetricEfficiency = VolumetricEfficiency;
	Params.MechanicalEfficiency = MechanicalEfficiency;
	const TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> Executor =
		CirrovaTestPump::CreatePumpExecutor(Params, MinActiveOmegaRadPerSec);
	if (!Executor)
	{
		Out.Error = TEXT("测试泵参数无效。");
		return;
	}
	Out.Kernel = std::make_shared<CirrovaSimulation::FModuleKernel>(ToKernelPorts(Owner));
	Out.Executor = Executor;
}

UTestPumpGovernorModule::UTestPumpGovernorModule()
{
	TypeId = FName(TEXT("PumpGovernor"));
	DisplayName = FText::FromString(TEXT("测试泵调速"));
	Description = FText::FromString(TEXT("测试用泵转速调节模块"));
	Category = FName(TEXT("Test"));
	AddInputPort(*this, TEXT("trigger"), CirrovaSimulation::EDomain::SignalScalar);
	AddInputPort(*this, TEXT("shaft"), CirrovaSimulation::EDomain::Rotational1D);
	PhysicsStrategyClass = UTestPumpGovernorPhysicsStrategy::StaticClass();
}

void UTestPumpGovernorPhysicsStrategy::BuildRuntime(
	const UCirrovaModule& Owner,
	FCirrovaModuleRuntimeSpec& Out
) const
{
	Out.Kernel = std::make_shared<CirrovaSimulation::FModuleKernel>(ToKernelPorts(Owner));
	Out.Executor = CirrovaTestPump::CreatePumpGovernorExecutor(
		TargetOmegaRadPerSec, MaxTorqueNm, ProportionalGain, IntegralGain);
	if (!Out.Executor.IsValid())
	{
		Out.Error = TEXT("测试泵调速执行器创建失败。");
	}
}

UTestPumpBudgetHogModule::UTestPumpBudgetHogModule()
{
	TypeId = FName(TEXT("PumpBudgetHog"));
	DisplayName = FText::FromString(TEXT("测试命令预算耗尽"));
	Description = FText::FromString(TEXT("填满命令预算的测试模块"));
	Category = FName(TEXT("Test"));
	AddInputPort(*this, TEXT("trigger"), CirrovaSimulation::EDomain::SignalScalar);
	AddInputPort(*this, TEXT("shaft"), CirrovaSimulation::EDomain::Rotational1D);
	PhysicsStrategyClass = UTestPumpBudgetHogPhysicsStrategy::StaticClass();
}

void UTestPumpBudgetHogPhysicsStrategy::BuildRuntime(
	const UCirrovaModule& Owner,
	FCirrovaModuleRuntimeSpec& Out
) const
{
	Out.Kernel = std::make_shared<CirrovaSimulation::FModuleKernel>(ToKernelPorts(Owner));
	Out.Executor = CirrovaTestPump::CreatePumpBudgetHogExecutor();
}
