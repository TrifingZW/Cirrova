#include "CirrovaTestScenarios.h"

#include "CirrovaControlGraph.h"
#include "CirrovaEngineAero.h"
#include "CirrovaModule.h"
#include "CirrovaModuleRegistry.h"
#include "CirrovaTestSupport.h"

using namespace CirrovaTestSupport;

namespace
{
#pragma region 测试模块

	/** 上下文探针执行器：把物理线程收到的上下文编码进动画状态供 GT 断言。 */
	class FContextProbeExecutor final : public FCirrovaModuleExecutor
	{
	public:
		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer&) override
		{
			TriggerLevel = FMath::IsFinite(Context.TriggerLevel) ? Context.TriggerLevel : -1.0f;
			Throttle = Context.Throttle;
			Steering = Context.Steering;
			VehicleSpeed = Context.VehicleSpeedMps;
			bTriggered = Context.bTriggered;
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

	void EnsureContextProbeRegistered()
	{
		static bool bRegistered = false;
		if (bRegistered) { return; }
		bRegistered = true;
		FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
		if (Registry.IsRegistered(FName(TEXT("ContextProbe")))) { return; }
		const FCirrovaModuleTypeDescriptor Descriptor =
			FCirrovaModuleTypeDescriptor::SignalEffector(FName(TEXT("ContextProbe")), 99ULL);
		Registry.Register(
			Descriptor,
			[](const FCirrovaModuleConfig&) -> TUniquePtr<FCirrovaModuleExecutor>
			{
				return MakeUnique<FContextProbeExecutor>();
			}
		);
	}

	FCirrovaModuleConfig MakeWingConfig(const float AreaM2, const float CamberDeg)
	{
		FCirrovaModuleConfig Config;
		Config.TypeId = FName(TEXT("Aerofoil"));
		Config.StableId = 1;
		// 模块本地 +X 转为世界 +Z（升力向上）。
		Config.LocalTransform = FTransform(FQuat(FVector(0.0f, 1.0f, 0.0f), FMath::DegreesToRadians(-90.0f)));
		// Wing 类型：控制输入取 Roll，动画与控制角可观测。
		Config.Parameters.Add(FName(TEXT("Type")), 1.0f);
		Config.Parameters.Add(FName(TEXT("Area")), AreaM2);
		Config.Parameters.Add(FName(TEXT("CamberDeg")), CamberDeg);
		Config.Parameters.Add(FName(TEXT("StallAngleDeg")), 16.0f);
		Config.Parameters.Add(FName(TEXT("AlwaysActive")), 1.0f);
		return Config;
	}

	FCirrovaModuleConfig MakeThrusterConfig(const float MaxThrustN, const float ThrustN, const bool bUseThrottle)
	{
		FCirrovaModuleConfig Config;
		Config.TypeId = FName(TEXT("Thruster"));
		Config.StableId = 2;
		Config.LocalTransform = FTransform(FQuat(FVector(0.0f, 1.0f, 0.0f), FMath::DegreesToRadians(-90.0f)));
		Config.Parameters.Add(FName(TEXT("ThrustN")), ThrustN);
		Config.Parameters.Add(FName(TEXT("MaxThrustN")), MaxThrustN);
		Config.Parameters.Add(FName(TEXT("UseThrottle")), bUseThrottle ? 1.0f : 0.0f);
		Config.Parameters.Add(FName(TEXT("BoostMultiplier")), 2.0f);
		Config.Parameters.Add(FName(TEXT("SteeringEnabled")), 1.0f);
		Config.Parameters.Add(FName(TEXT("MaxSteeringAngleDeg")), 30.0f);
		return Config;
	}

	FCirrovaModuleConfig MakeProbeConfig(const FName TriggerChannel)
	{
		FCirrovaModuleConfig Config;
		Config.TypeId = FName(TEXT("ContextProbe"));
		Config.StableId = 5;
		Config.TriggerChannel = TriggerChannel;
		return Config;
	}

	float VerticalSpeedMps(FCirrovaTestHarness& Harness, const int32 VehicleIndex)
	{
		const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(VehicleIndex);
		return Latest ? static_cast<float>(Latest->Velocity.Z * 0.01) : 0.0f;
	}

#pragma endregion

#pragma region T58 翼面

	class FT58AerofoilScenario final : public FCirrovaTestScenario
	{
	public:
		FT58AerofoilScenario() : FCirrovaTestScenario(TEXT("T58"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			EnsureContextProbeRegistered();

			// 纯模型公式检查。
			CirrovaEngine::FAerofoilParams Params;
			Params.Type = CirrovaEngine::ECirrovaAerofoilType::Fixed;
			Params.AreaM2 = 5.0f;
			Params.CamberDeg = 10.0f;
			Params.StallAngleDeg = 16.0f;
			Params.AirDensityKgM3 = 1.225f;
			Params.ChordM = 1.0f;
			CirrovaEngine::FAerofoilInput Input;
			Input.LocalVelocityMps[0] = 10.0f;
			Input.ForceAxisLocal[0] = 0.0f;
			Input.ForceAxisLocal[2] = 1.0f;
			Input.TriggerLevel = 1.0f;
			const auto Base = CirrovaEngine::EvaluateAerofoil(Params, Input);
			const float Q = 0.5f * 1.225f * 100.0f;
			const float Cl = 2.0f * FMath::Sin((10.0f / 16.0f) * PI * 0.5f);
			const float ExpectedLift = Q * 5.0f * Cl;
			AddMetric(TEXT("pure_lift_n"), Base.LocalForceN[2]);
			AddCheck(Base.bApplied && FMath::Abs(Base.LocalForceN[2] - ExpectedLift) < 5.0f, TEXT("翼面升力公式不符"));
			AddCheck(Base.LocalForceN[0] < 0.0f, TEXT("翼面阻力方向应逆向气流"));

			Input.TriggerLevel = 0.5f;
			const auto HalfGate = CirrovaEngine::EvaluateAerofoil(Params, Input);
			AddCheck(FMath::Abs(HalfGate.LocalForceN[2] - Base.LocalForceN[2] * 0.5f) < 3.0f, TEXT("翼面触发门控非线性"));

			Params.bAlwaysActive = true;
			Input.TriggerLevel = 0.0f;
			const auto Always = CirrovaEngine::EvaluateAerofoil(Params, Input);
			AddCheck(FMath::Abs(Always.LocalForceN[2] - Base.LocalForceN[2]) < 3.0f, TEXT("AlwaysActive 未忽略触发"));

			CirrovaEngine::FAerofoilParams Stalled = Params;
			Stalled.bAlwaysActive = false;
			Stalled.CamberDeg = 40.0f;
			Input.TriggerLevel = 1.0f;
			const auto StallResult = CirrovaEngine::EvaluateAerofoil(Stalled, Input);
			AddCheck(FMath::Abs(StallResult.LocalForceN[2]) < 5.0f, TEXT("超失速应无升力"));

			Params.Type = CirrovaEngine::ECirrovaAerofoilType::Wing;
			Params.ChordM = 1.0f;
			const auto Wing1 = CirrovaEngine::EvaluateAerofoil(Params, Input);
			Params.ChordM = 2.0f;
			const auto Wing2 = CirrovaEngine::EvaluateAerofoil(Params, Input);
			AddCheck(FMath::Abs(Wing2.LocalCenterShiftM) > FMath::Abs(Wing1.LocalCenterShiftM) * 1.5f, TEXT("ChordM 未缩放升力中心偏移"));

			AddCheck(FCirrovaModuleRegistry::Get().IsRegistered(FName(TEXT("Aerofoil"))), TEXT("Aerofoil 未注册"));
			AddCheck(FCirrovaModuleRegistry::Get().GetGraphTypeId(FName(TEXT("Aerofoil"))) == 6ULL, TEXT("Aerofoil GraphTypeId 应为 6"));

			// 运行时：空中带速载具，翼面升力使下落明显慢于对照。
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 800.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup WingSetup;
			WingSetup.bEnableAerodynamics = false;
			WingSetup.Modules.Add(MakeWingConfig(20.0f, 10.0f));
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 60.0f, 0.0f, -12.0f), WingSetup);

			FCirrovaTestVehicleSetup Baseline;
			Baseline.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 60.0f, 0.0f, 12.0f), Baseline);

			for (int32 Index = 0; Index < 2; ++Index)
			{
				ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index);
				if (UPrimitiveComponent* Chassis = Vehicle ? Vehicle->GetChassis() : nullptr)
				{
					Chassis->SetPhysicsLinearVelocity(FVector(2500.0f, 0.0f, 0.0f));
					Chassis->WakeRigidBody();
				}
			}
			ACirrovaTestVehicle* WingActor = Harness.GetVehicle(0);
			if (UCirrovaVehicleComponent* WingVehicle = WingActor ? WingActor->GetVehicleComponent() : nullptr)
			{
				// 控制偏转 9°：总攻角 19° 仍未进入深度失速，同时可观测动画偏转。
				WingVehicle->SetRoll(0.3f);
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 0.5f) { return; }
			const float WingVz = VerticalSpeedMps(Harness, 0);
			const float BaseVz = VerticalSpeedMps(Harness, 1);
			AddMetric(TEXT("wing_vz"), WingVz);
			AddMetric(TEXT("base_vz"), BaseVz);
			AddCheck(WingVz > BaseVz + 1.0f, FString::Printf(TEXT("翼面升力未减缓下落：%.2f / %.2f"), WingVz, BaseVz));
			ACirrovaTestVehicle* WingActor = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = WingActor ? WingActor->GetVehicleComponent() : nullptr;
			if (!Vehicle)
			{
				AddFailure(TEXT("翼面测试载具组件丢失"));
			}
			else
			{
				FCirrovaModuleAnimationState Anim;
				const bool bHasAnim = Vehicle->GetModuleAnimationState(1, Anim);
				AddCheck(bHasAnim && Anim.bRotate, TEXT("翼面动画输出未到达 GT"));
				AddCheck(FMath::Abs(Anim.Scalar) > 1.0f, FString::Printf(TEXT("翼面控制偏转未产生（%.2f）"), Anim.Scalar));
			}
			Complete(TEXT("翼面公式/门控/失速/ChordM/运行时升力与动画通过"));
		}
	};

#pragma endregion

#pragma region T59 推进器增强

	class FT59ThrusterEnhancedScenario final : public FCirrovaTestScenario
	{
	public:
		FT59ThrusterEnhancedScenario() : FCirrovaTestScenario(TEXT("T59"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			CirrovaEngine::FThrusterParams OldParams;
			OldParams.ThrustN = 100.0f;
			CirrovaEngine::FThrusterInput OldInput;
			OldInput.bTriggered = true;
			OldInput.TriggerLevel = 1.0f;
			const auto OldOn = CirrovaEngine::EvaluateThruster(OldParams, OldInput);
			OldInput.bTriggered = false;
			const auto OldOff = CirrovaEngine::EvaluateThruster(OldParams, OldInput);
			AddCheck(FMath::IsNearlyEqual(OldOn.ThrustN, 100.0f, 0.01f) && OldOn.bApplied, TEXT("旧推进模式开触发错误"));
			AddCheck(!OldOff.bApplied || FMath::IsNearlyZero(OldOff.ThrustN), TEXT("旧推进模式关触发未归零"));

			CirrovaEngine::FThrusterParams NewParams;
			NewParams.MaxThrustN = 1000.0f;
			NewParams.bUseThrottle = true;
			NewParams.BoostMultiplier = 2.0f;
			NewParams.bSteeringEnabled = true;
			NewParams.MaxSteeringAngleDeg = 30.0f;
			NewParams.SteeringForceEffect = 1.0f;
			NewParams.MaxSpeedMps = 100.0f;
			CirrovaEngine::FThrusterInput NewInput;
			NewInput.TriggerLevel = 0.8f;
			NewInput.Throttle = 0.5f;
			NewInput.Boost = 0.5f;
			NewInput.Steering = 1.0f;
			NewInput.VehicleSpeedMps = 50.0f;
			const auto Thrust = CirrovaEngine::EvaluateThruster(NewParams, NewInput);
			const float Expected = 1000.0f * 0.5f * 0.8f * 2.0f * 0.5f;
			AddMetric(TEXT("pure_thrust"), Thrust.ThrustN);
			AddCheck(FMath::Abs(Thrust.ThrustN - Expected) < 1.0f, FString::Printf(TEXT("油门模式推力 %.2f 期望 %.2f"), Thrust.ThrustN, Expected));
			AddCheck(FMath::Abs(Thrust.EffectiveAngleDeg - 30.0f) < 0.1f, TEXT("矢量转向角错误"));

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 800.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup ThrusterSetup;
			ThrusterSetup.bEnableAerodynamics = false;
			ThrusterSetup.ChassisMassKg = 1000.0f;
			ThrusterSetup.Modules.Add(MakeThrusterConfig(15000.0f, 0.0f, true));
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 60.0f, 0.0f, -10.0f), ThrusterSetup);

			FCirrovaTestVehicleSetup Baseline;
			Baseline.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 60.0f, 0.0f, 10.0f), Baseline);

			ACirrovaTestVehicle* ThrusterActor = Harness.GetVehicle(0);
			if (UCirrovaVehicleComponent* ThrusterVehicle = ThrusterActor ? ThrusterActor->GetVehicleComponent() : nullptr)
			{
				ThrusterVehicle->SetModuleTrigger(0, true);
				ThrusterVehicle->SetThrottle(1.0f);
				ThrusterVehicle->SetSteering(0.5f);
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 0.5f) { return; }
			const float ThrusterVz = VerticalSpeedMps(Harness, 0);
			const float BaseVz = VerticalSpeedMps(Harness, 1);
			AddMetric(TEXT("thruster_vz"), ThrusterVz);
			AddMetric(TEXT("base_vz"), BaseVz);
			AddCheck(ThrusterVz > BaseVz + 3.0f, FString::Printf(TEXT("增强推进器未产生预期推力：%.2f / %.2f"), ThrusterVz, BaseVz));
			FCirrovaModuleAnimationState Anim;
			ACirrovaTestVehicle* ThrusterActor = Harness.GetVehicle(0);
			if (UCirrovaVehicleComponent* Vehicle = ThrusterActor ? ThrusterActor->GetVehicleComponent() : nullptr)
			{
				AddCheck(Vehicle->GetModuleAnimationState(2, Anim) && Anim.bRotate, TEXT("推进器动画未到达 GT"));
			}
			else
			{
				AddFailure(TEXT("推进器测试载具组件丢失"));
			}
			Complete(TEXT("推进器增强：油门/Boost/矢量/最大速度公式与运行时推力通过"));
		}
	};

#pragma endregion

#pragma region T61 模块上下文与触发电平

	class FT61ModuleContextScenario final : public FCirrovaTestScenario
	{
	public:
		FT61ModuleContextScenario() : FCirrovaTestScenario(TEXT("T61"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			EnsureContextProbeRegistered();
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.Modules.Add(MakeProbeConfig(TEXT("WingGate")));
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -8.0f), Setup);
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 8.0f), Setup);

			// 控制图常量 0.8 / 0.2 写入模块触发通道。
			const auto ApplyControlGraph = [&](const int32 VehicleIndex, const float Level)
			{
				FCirrovaControlGraphDocument Doc;
				Doc.SchemaVersion = CirrovaControlGraph::SchemaVersion;
				FCirrovaControlGraphNode& Constant = Doc.Nodes.AddDefaulted_GetRef();
				Constant.StableId = 1;
				Constant.Type = CirrovaControlGraph::TypeConstant;
				Constant.Operation = FName(TEXT("Value"));
				Constant.Parameters.Add(FName(TEXT("Value")), Level);
				FCirrovaControlGraphNode& Output = Doc.Nodes.AddDefaulted_GetRef();
				Output.StableId = 2;
				Output.Type = CirrovaControlGraph::TypeOutput;
				Output.Operation = FName(TEXT("Channel"));
				Output.Channel = FName(TEXT("WingGate"));
				FCirrovaControlGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
				Edge.StableId = 1;
				Edge.SourceNode = 1;
				Edge.SourcePort = CirrovaControlGraph::PortOut;
				Edge.TargetNode = 2;
				Edge.TargetPort = CirrovaControlGraph::PortA;
				FString Error;
				ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(VehicleIndex);
				if (UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr)
				{
					const bool bOk = Vehicle->TrySetControlGraph(Doc, Error);
					if (!bOk) { AddFailure(FString::Printf(TEXT("控制图设置失败：%s"), *Error)); }
					Vehicle->SetThrottle(0.6f);
					Vehicle->SetSteering(0.25f);
				}
				else
				{
					AddFailure(FString::Printf(TEXT("探针测试载具 %d 组件丢失"), VehicleIndex));
				}
			};
			ApplyControlGraph(0, 0.8f);
			ApplyControlGraph(1, 0.2f);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 0.6f) { return; }
			for (int32 Index = 0; Index < 2; ++Index)
			{
				ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(Index);
				UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
				FCirrovaModuleAnimationState State;
				const bool bHas = Vehicle && Vehicle->GetModuleAnimationState(5, State);
				AddCheck(bHas, TEXT("探针模块动画/上下文输出未到达 GT"));
				if (!bHas) { continue; }
				const float ExpectedLevel = Index == 0 ? 0.8f : 0.2f;
				AddMetric(Index == 0 ? TEXT("v0_trigger_level") : TEXT("v1_trigger_level"), State.LocalTranslation.X);
				AddMetric(Index == 0 ? TEXT("v0_triggered") : TEXT("v1_triggered"), State.LocalRotation.GetAngle());
				AddCheck(FMath::Abs(State.LocalTranslation.X - ExpectedLevel) < 0.03f,
					FString::Printf(TEXT("模拟触发电平 %.3f 期望 %.2f"), State.LocalTranslation.X, ExpectedLevel));
				AddCheck(FMath::Abs(State.LocalTranslation.Y - 0.6f) < 0.05f, TEXT("上下文油门未传递"));
				const float Triggered = State.bRotate ? State.LocalRotation.GetAngle() : 0.0f;
				AddCheck((Triggered > 0.09f) == (Index == 0), TEXT("bTriggered 阈值语义（>0.5）不符"));
				AddCheck(State.Scalar >= 0.0f, TEXT("上下文挡位/转速编码异常"));
			}
			Complete(TEXT("模块上下文：浮点触发电平/阈值/油门传递与动画输出通过"));
		}
	};

#pragma endregion
}

namespace CirrovaTest
{
	TUniquePtr<FCirrovaTestScenario> CreateModulesExtendedScenario(const FString& Name)
	{
		if (Name == TEXT("T58")) { return MakeUnique<FT58AerofoilScenario>(); }
		if (Name == TEXT("T59")) { return MakeUnique<FT59ThrusterEnhancedScenario>(); }
		if (Name == TEXT("T61")) { return MakeUnique<FT61ModuleContextScenario>(); }
		return nullptr;
	}
}
