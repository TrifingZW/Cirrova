#include "CirrovaTestScenarios.h"

#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaModuleGraphCompiler.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaPlanRevision.h"
#include "CirrovaVehicleRuntime.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	constexpr int64 T34SignalModuleId = 5002;
	constexpr int64 T34WheelStableId = 11;
	constexpr float T34SignalThrustN = 6000.0f;
	constexpr float T34MassKg = 1000.0f;
	constexpr double T34Accel = T34SignalThrustN / T34MassKg;
	const FName T34SignalChannel(TEXT("T34Signal"));

	FCirrovaTestModuleConfig MakePropellerConfig(
		const int64 StableId,
		const float ThrustN,
		const float MaxThrustN,
		const float LoadCoefficient,
		const FName Channel)
	{
		FCirrovaTestModuleConfig Config;
		Config.TypeId = FName(TEXT("Propeller"));
		Config.StableId = StableId;
		Config.Channel = Channel;
		Config.LocalTransform = FTransform::Identity;
		Config.Parameters.Add(FName(TEXT("ThrustN")), ThrustN);
		Config.Parameters.Add(FName(TEXT("MaxThrustN")), MaxThrustN);
		Config.Parameters.Add(FName(TEXT("ReferenceOmegaRadPerSec")), 100.0f);
		Config.Parameters.Add(FName(TEXT("LoadTorqueCoefficient")), LoadCoefficient);
		return Config;
	}

	/** Propeller 信号模式运行时、模块图校验/拒绝与轴模式编译契约。 */
	class FT34PropellerScenario final : public FCirrovaTestScenario
	{
	public:
		FT34PropellerScenario() : FCirrovaTestScenario(TEXT("T34"), 20.0f) {}

	private:
		TWeakObjectPtr<ACirrovaTestVehicle> RigRef;
		bool bTriggered = false;
		bool bWindowStarted = false;
		double WindowStart = 0.0;
		int32 Samples = 0;
		FVector WindowVelocity = FVector::ZeroVector;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = T34MassKg;
			Setup.Modules.Add(MakePropellerConfig(
				T34SignalModuleId, T34SignalThrustN, 0.0f, 0.0f, T34SignalChannel));
			const FTransform Pose(Harness.GetTestOrigin() + FVector(0.0, 0.0, 5000.0));
			ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
			if (!Rig || !Rig->GetChassis() || !Rig->GetVehicleComponent())
			{
				Fail(TEXT("T34 测试载具创建失败"));
				return;
			}
			RigRef = Rig;
			Rig->GetChassis()->SetEnableGravity(false);
			Rig->ZeroMotion();
			Rig->KeepAwake();
			Harness.SetVehicleLabel(0, TEXT("signal_propeller"));

			// 轴模式：Engine -> PtoTap -> Propeller.shaft 显式连线编译。
			TStrongObjectPtr<UCirrovaModuleGraph> ShaftGraph(
				NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
			UCirrovaModule* Engine = CreateModuleInstance(ShaftGraph.Get(), UEngineModule::StaticClass());
			UCirrovaModule* PtoTap = CreateModuleInstance(ShaftGraph.Get(), UPtoTapModule::StaticClass());
			UCirrovaModule* Propeller = CreateModuleInstance(ShaftGraph.Get(), UPropellerModule::StaticClass());
			if (UPropellerPhysicsStrategy* Strategy = Propeller
				? Cast<UPropellerPhysicsStrategy>(Propeller->GetPhysics()) : nullptr)
			{
				Strategy->ThrustN = 0.0f;
				Strategy->MaxThrustN = 6000.0f;
				Strategy->ReferenceOmegaRadPerSec = 100.0f;
				Strategy->LoadTorqueCoefficient = 0.5f;
			}
			auto AddNode = [&ShaftGraph](const int64 Id, UCirrovaModule* Module)
			{
				FCirrovaGraphModule& Node = ShaftGraph->Modules.AddDefaulted_GetRef();
				Node.StableId = Id;
				Node.bEnabled = true;
				Node.LocalTransform = FTransform::Identity;
				Node.Module = Module;
			};
			AddNode(5102, Engine);
			AddNode(5104, PtoTap);
			AddNode(5105, Propeller);
			auto AddEdge = [&ShaftGraph](const int64 Id, const int64 SourceId, const FName SourcePort, const int64 TargetId, const FName TargetPort)
			{
				FCirrovaGraphEdge& Edge = ShaftGraph->Edges.AddDefaulted_GetRef();
				Edge.StableId = Id;
				Edge.Source.NodeId = SourceId;
				Edge.Source.Port = SourcePort;
				Edge.Target.NodeId = TargetId;
				Edge.Target.Port = TargetPort;
			};
			AddEdge(5106, 5102, FName(TEXT("shaft")), 5104, FName(TEXT("in")));
			AddEdge(5107, 5104, FName(TEXT("out0")), 5105, FName(TEXT("shaft")));
			FCirrovaModuleGraphCompiler Compiler;
			FString CompileError;
			AddCheck(Compiler.Compile(*ShaftGraph, TArray<FCirrovaInputContractEntry>(), true, CompileError),
				TEXT("T34 轴模式 Propeller 图编译失败：") + CompileError);
			if (Compiler.GetPlan().IsValid())
			{
				bool bFoundExecutor = false;
				for (const FCirrovaBoundEffector& Effector : Compiler.GetPlan()->Effectors)
				{
					if (Effector.StableId == 5105 && Effector.Executor.IsValid())
					{
						bFoundExecutor = true;
					}
				}
				AddCheck(bFoundExecutor, TEXT("T34 轴模式 Propeller 执行器未绑定"));
			}

			// 非法目标端口拒绝。
			FString Error;
			if (UCirrovaModuleGraph* Graph = Rig->BuildModuleGraph(Setup.Modules))
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Bad(Graph);
				for (FCirrovaGraphEdge& Edge : Bad->Edges)
				{
					if (Edge.Target.NodeId == T34SignalModuleId) { Edge.Target.Port = FName(TEXT("NotAPort")); }
				}
				const bool bAccepted = Rig->GetVehicleComponent()->TrySetModuleGraph(Bad.Get(), Error);
				AddCheck(!bAccepted && !Error.IsEmpty(), TEXT("T34 非法目标端口未被拒绝"));
			}
			// 未知模块类型拒绝（模块实例为空）。
			{
				FCirrovaTestModuleConfig Bogus = MakePropellerConfig(T34WheelStableId + 100, 1.0f, 0.0f, 0.0f, FName(TEXT("T34Bogus")));
				Bogus.TypeId = FName(TEXT("T34UnknownType"));
				TArray<FCirrovaTestModuleConfig> Configs;
				Configs.Add(Bogus);
				UCirrovaModuleGraph* BadGraph = Rig->BuildModuleGraph(Configs);
				TStrongObjectPtr<UCirrovaModuleGraph> BadRef(BadGraph);
				FString BogusError;
				AddCheck(!Rig->GetVehicleComponent()->TrySetModuleGraph(BadGraph, BogusError)
					&& !BogusError.IsEmpty(), TEXT("T34 未知模块类型未被拒绝"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Rig = RigRef.Get();
			const FCirrovaTestVehicleSample* Sample = Harness.GetLatest(0);
			if (!IsValid(Rig) || !Rig->GetVehicleComponent() || !Sample || !Sample->IsFinite())
			{
				Fail(TEXT("T34 遥测丢失"));
				return;
			}
			UCirrovaVehicleComponent* Component = Rig->GetVehicleComponent();
			if (!bTriggered)
			{
				if (Elapsed < 0.25f || Component->GetAppliedModuleRevision() <= 0) { return; }
				Component->SetTriggerChannel(T34SignalChannel, true);
				Component->SetInputAxis1D(T34SignalChannel, 1.0f);
				bTriggered = true;
				return;
			}
			if (!bWindowStarted)
			{
				if (Elapsed < 0.6f) { return; }
				bWindowStarted = true;
				WindowStart = Now;
				WindowVelocity = Sample->Velocity * 0.01;
				return;
			}
			if (++Samples < 6 || Now - WindowStart < 0.4) { return; }
			const FVector Velocity = Sample->Velocity * 0.01;
			const FVector LocalDeltaV = Sample->Rotation.UnrotateVector(Velocity - WindowVelocity);
			const double Duration = Now - WindowStart;
			const FVector LocalAccel = LocalDeltaV / Duration;
			AddMetric(TEXT("propeller_dvx"), LocalDeltaV.X);
			AddMetric(TEXT("propeller_ax"), LocalAccel.X);
			AddCheck(FMath::Abs(LocalAccel.X - T34Accel) < 1.5,
				FString::Printf(TEXT("T34 Propeller 信号模式加速度 %.2f 期望 %.2f"), LocalAccel.X, T34Accel));
			AddCheck(FMath::Abs(LocalAccel.Y) < 1.0, TEXT("T34 Propeller 横向加速度异常"));

			FString Json;
			FString Error;
			if (Component->TrySaveModuleGraphJson(Json, Error))
			{
				AddCheck(Json.Contains(TEXT("\"Version\":4")), TEXT("T34 保存 JSON 版本不是 4"));
				AddCheck(Json.Contains(TEXT("Propeller"), ESearchCase::CaseSensitive),
					TEXT("T34 保存 JSON 缺少 Propeller 模块类"));
				AddCheck(Json.Contains(TEXT("ThrustN"), ESearchCase::CaseSensitive),
					TEXT("T34 保存 JSON 缺少 Propeller 物理参数"));
				FString LoadError;
				AddCheck(Component->TrySetModuleGraphJson(Json, LoadError),
					TEXT("T34 JSON 重新提交失败：") + LoadError);
			}
			else
			{
				AddFailure(TEXT("T34 模块图 JSON 保存失败：") + Error);
			}
			Complete(TEXT("T34 Propeller 信号模式/轴模式编译/拒绝/JSON 往返通过"));
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreatePropellerScenario(const FString& Name)
{
	if (Name == TEXT("T34")) { return MakeUnique<FT34PropellerScenario>(); }
	return nullptr;
}
