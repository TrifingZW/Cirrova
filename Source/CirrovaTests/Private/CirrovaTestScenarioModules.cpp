#include "CirrovaTestScenarios.h"

#include "CirrovaTestSupport.h"

using namespace CirrovaTestSupport;

namespace
{
	/** T25：空中触发烟花模块，验证模块命令缓冲把推力施加到刚体。 */
	class FT25FireworkScenario final : public FCirrovaTestScenario
	{
	public:
		FT25FireworkScenario() : FCirrovaTestScenario(TEXT("T25"), 20.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin());
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;

			FCirrovaModuleConfig Firework;
			Firework.TypeId = TEXT("Firework");
			// 本地 X 轴旋转到世界上方，作为推力方向。
			Firework.LocalTransform = FTransform(
				FRotator(90.0f, 0.0f, 0.0f),
				FVector::ZeroVector
			);
			Firework.Parameters.Add(TEXT("ThrustN"), 30000.0f);
			Firework.Parameters.Add(TEXT("DurationSeconds"), 0.6f);
			Firework.Parameters.Add(TEXT("StartDelaySeconds"), 0.0f);
			Firework.Parameters.Add(TEXT("AutoTrigger"), 0.0f);
			Setup.Modules.Add(Firework);

			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 5.0f),
				Setup
			);
			if (Vehicle)
			{
				Vehicle->ZeroMotion();
				Vehicle->KeepAwake();
			}
			Harness.SetVehicleLabel(0, TEXT("firework"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (!bTriggered && Elapsed >= 0.2f)
			{
				ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
				UCirrovaVehicleComponent* Component = Vehicle ? Vehicle->GetVehicleComponent() : nullptr;
				if (Component)
				{
					Component->SetModuleTrigger(0, true);
					bTriggered = true;
				}
			}

			if (Elapsed < 1.2f) { return; }

			const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(0);
			if (Samples.IsEmpty())
			{
				AddFailure(TEXT("没有采集到载具遥测"));
				Complete(TEXT(""));
				return;
			}

			const double StartZ = Samples[0].Location.Z;
			double PeakZ = StartZ;
			double PeakVerticalSpeed = 0.0;
			bool bAllFinite = true;
			for (const FCirrovaTestVehicleSample& Sample : Samples)
			{
				bAllFinite &= Sample.IsFinite();
				PeakZ = FMath::Max(PeakZ, Sample.Location.Z);
				PeakVerticalSpeed = FMath::Max(PeakVerticalSpeed, Sample.Velocity.Z);
			}

			const double PeakHeightGainM = (PeakZ - StartZ) * 0.01;
			const double PeakVerticalSpeedMps = PeakVerticalSpeed * 0.01;

			AddCheck(bAllFinite, TEXT("遥测出现非有限值"));
			AddCheck(PeakVerticalSpeedMps > 2.0, FString::Printf(
				TEXT("烟花峰值垂直速度 %.3f m/s 过低"),
				PeakVerticalSpeedMps
			));
			AddCheck(PeakHeightGainM > 1.0, FString::Printf(
				TEXT("烟花峰值高度增量 %.3f m 过低"),
				PeakHeightGainM
			));
			AddCheck(bTriggered, TEXT("模块触发 API 未被调用"));
			AddCheck(Harness.GetRegisteredVehicleCount() == 1, TEXT("调度器注册载具数量不是 1"));

			AddMetric(TEXT("peak_height_gain_m"), PeakHeightGainM);
			AddMetric(TEXT("peak_vertical_speed_m_s"), PeakVerticalSpeedMps);
			AddMetric(TEXT("samples"), Samples.Num());
			Complete(FString::Printf(
				TEXT("烟花峰值垂直速度 %.2f m/s，高度增量 %.2f m"),
				PeakVerticalSpeedMps,
				PeakHeightGainM
			));
		}

	private:
		bool bTriggered = false;
	};

	/** T26：C++ 通过 liminal ABI 4 注册外部模块类型、实例化并读取编译计划。 */
	class FT26ExternalModuleAbiScenario final : public FCirrovaTestScenario
	{
	public:
		FT26ExternalModuleAbiScenario() : FCirrovaTestScenario(TEXT("T26"), 10.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			(void)Harness;
			FLiminalVehicleHandle Vehicle = liminal_vehicle_new();
			if (!Vehicle)
			{
				AddFailure(TEXT("liminal 句柄创建失败"));
				Complete(TEXT(""));
				return;
			}

			const FLiminalPortDescriptor Descriptors[2] = {
				{ELiminalPortDomain::Rotational1D, ELiminalPortDirection::Bidirectional, 1},
				{ELiminalPortDomain::Rotational1D, ELiminalPortDirection::Bidirectional, 1}
			};

			ELiminalStatus Status = liminal_vehicle_register_module_type(
				Vehicle,
				1001,
				ELiminalExecutionClass::Drivetrain1D,
				Descriptors,
				2
			);
			AddCheck(Status == ELiminalStatus::Ok, TEXT("注册模块类型失败"));

			uint64 External = 0;
			if (Status == ELiminalStatus::Ok)
			{
				Status = liminal_vehicle_add_module(Vehicle, 1001, 9001, &External);
			}
			AddCheck(Status == ELiminalStatus::Ok, TEXT("按类型添加模块失败"));

			uint64 Engine = 0;
			uint64 Wheel = 0;
			if (Status == ELiminalStatus::Ok)
			{
				Status = liminal_vehicle_add_engine(Vehicle, 100.0f, 100.0f, 1.0f, &Engine);
			}
			AddCheck(Status == ELiminalStatus::Ok, TEXT("添加发动机失败"));
			if (Status == ELiminalStatus::Ok)
			{
				Status = liminal_vehicle_add_wheel(Vehicle, 1.0f, 0.0f, 0.3f, &Wheel);
			}
			AddCheck(Status == ELiminalStatus::Ok, TEXT("添加车轮失败"));

			auto Port = [Vehicle](const uint64 Node, const uint32 Index, uint64& OutPort) -> bool
			{
				return liminal_vehicle_port(Vehicle, Node, Index, &OutPort) == ELiminalStatus::Ok;
			};

			uint64 EngineShaft = 0;
			uint64 WheelShaft = 0;
			uint64 InputPort = 0;
			uint64 OutputPort = 0;
			AddCheck(Port(Engine, 1, EngineShaft), TEXT("读取发动机轴端口失败"));
			AddCheck(Port(Wheel, 0, WheelShaft), TEXT("读取车轮轴端口失败"));
			AddCheck(Port(External, 0, InputPort), TEXT("读取外部模块输入端口失败"));
			AddCheck(Port(External, 1, OutputPort), TEXT("读取外部模块输出端口失败"));

			AddCheck(
				liminal_vehicle_connect(Vehicle, EngineShaft, InputPort, nullptr) == ELiminalStatus::Ok,
				TEXT("连接发动机与外部模块失败")
			);
			AddCheck(
				liminal_vehicle_connect(Vehicle, OutputPort, WheelShaft, nullptr) == ELiminalStatus::Ok,
				TEXT("连接外部模块与车轮失败")
			);
			AddCheck(liminal_vehicle_recompile(Vehicle) == ELiminalStatus::Ok, TEXT("重新编译失败"));

			size_t ModuleCount = 0;
			AddCheck(
				liminal_vehicle_module_count(Vehicle, &ModuleCount) == ELiminalStatus::Ok,
				TEXT("读取模块数量失败")
			);
			AddCheck(
				ModuleCount == 1,
				FString::Printf(TEXT("模块数量 %d，期望 1"), static_cast<int32>(ModuleCount))
			);

			FLiminalModuleInfo Info{};
			AddCheck(
				liminal_vehicle_module(Vehicle, 0, &Info) == ELiminalStatus::Ok,
				TEXT("读取模块元数据失败")
			);
			AddCheck(Info.Node == External, TEXT("模块节点不匹配"));
			AddCheck(Info.ModuleType == 1001, TEXT("模块类型不匹配"));
			AddCheck(Info.StableId == 9001, TEXT("模块稳定 ID 不匹配"));
			AddCheck(
				Info.ExecutionClass == ELiminalExecutionClass::Drivetrain1D,
				TEXT("模块执行类别不匹配")
			);
			AddCheck(Info.PortCount == 2, TEXT("模块端口数量不匹配"));

			uint64 Throttle = 0;
			AddCheck(Port(Engine, 0, Throttle), TEXT("读取发动机油门端口失败"));
			AddCheck(
				liminal_vehicle_write_signal(Vehicle, Throttle, 1.0f) == ELiminalStatus::Ok,
				TEXT("写入油门信号失败")
			);
			AddCheck(liminal_vehicle_step(Vehicle, 0.01f) == ELiminalStatus::Ok, TEXT("推进失败"));

			float Omega = 0.0f;
			AddCheck(
				liminal_vehicle_read_omega(Vehicle, WheelShaft, &Omega) == ELiminalStatus::Ok,
				TEXT("读取轮速失败")
			);
			AddCheck(Omega > 0.0f, FString::Printf(TEXT("轮速 %.4f 未增长"), Omega));

			uint64 Missing = 0;
			AddCheck(
				liminal_vehicle_add_module(Vehicle, 9999, 0, &Missing) == ELiminalStatus::ModuleTypeNotFound,
				TEXT("未知模块类型未返回 ModuleTypeNotFound")
			);

			liminal_vehicle_free(Vehicle);
			AddMetric(TEXT("module_count"), static_cast<double>(ModuleCount));
			Complete(FString::Printf(TEXT("外部模块编译计划通过，轮速 %.2f rad/s"), Omega));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	class FT27ThrusterChannelsScenario final : public FCirrovaTestScenario
	{
	public:
		FT27ThrusterChannelsScenario() : FCirrovaTestScenario(TEXT("T27"), 15.0f) {}

	private:
		enum class EPhase { Warmup, Shared, Released, BothChannels, Reset };
		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		int32 SampleCount = 0;
		double FirstTime = 0.0;
		FVector FirstTestVelocity, FirstControlVelocity;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = 1000.0f;

			FCirrovaModuleConfig Forward;
			Forward.TypeId = TEXT("Thruster");
			Forward.TriggerChannel = TEXT("Boost");
			Forward.LocalTransform = FTransform::Identity;
			Forward.Parameters.Add(TEXT("ThrustN"), 6000.0f);
			FCirrovaModuleConfig Side = Forward;
			Side.TriggerChannel = TEXT("Strafe");
			Side.LocalTransform.SetRotation(FRotator(0.0f, 90.0f, 0.0f).Quaternion());
			Setup.Modules = {Forward, Side, Forward};
			// 编译顺序与配置索引故意不同，以检验端口是按节点身份绑定的。
			Setup.Modules[0].StableId = 30;
			Setup.Modules[1].StableId = 10;
			Setup.Modules[2].StableId = 20;

			for (int32 Index = 0; Index < 2; ++Index)
			{
				const FVector Location = Harness.GetTestOrigin() + FVector(0, Index * 2000, 5000);
				ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(FTransform(Location), Setup);
				if (!Rig || !Rig->GetChassis() || !Rig->GetVehicleComponent())
				{
					Fail(TEXT("Could not spawn both thruster rigs"));
					return;
				}
				Rig->GetChassis()->SetEnableGravity(false);
				Rig->ZeroMotion();
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("channel_test") : TEXT("one_thruster_control"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			ACirrovaTestVehicle* ControlRig = Harness.GetVehicle(1);
			if (!IsValid(Rig) || !IsValid(ControlRig)) { Fail(TEXT("Lost a thruster rig")); return; }
			UCirrovaVehicleComponent* Test = Rig->GetVehicleComponent();
			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f || Harness.GetRegisteredVehicleCount() != 2) { return; }
				ControlRig->GetVehicleComponent()->SetModuleTrigger(1, true);
				Test->SetModuleTrigger(0, true);
				Phase = EPhase::Shared;
				PhaseStart = Now;
				return;
			}

			// Exclude the async input/snapshot transition; measure delta-v, not absolute speed (off means coast).
			if (Now - PhaseStart < 0.25) { return; }
			const FCirrovaTestVehicleSample* A = Harness.GetLatest(0);
			const FCirrovaTestVehicleSample* B = Harness.GetLatest(1);
			if (!A || !B || A->Time != Now || B->Time != Now || !A->IsFinite() || !B->IsFinite()
				|| A->bGrounded || B->bGrounded)
			{
				Fail(TEXT("Expected fresh, finite airborne samples from both rigs"));
				return;
			}
			if (++SampleCount == 1)
			{
				FirstTime = Now;
				FirstTestVelocity = A->Velocity;
				FirstControlVelocity = B->Velocity;
			}
			if (Now - FirstTime < 0.75 || SampleCount < 4) { return; }

			const FVector TestDv = (A->Velocity - FirstTestVelocity) * 0.01;
			const FVector ControlDv = (B->Velocity - FirstControlVelocity) * 0.01;
			const bool bSharedOn = Phase == EPhase::Shared || Phase == EPhase::BothChannels;
			const bool bSideOn = Phase == EPhase::BothChannels;
			const TCHAR* Label = Phase == EPhase::Shared ? TEXT("shared") : Phase == EPhase::Released ? TEXT("released")
				: bSideOn ? TEXT("both") : TEXT("reset");
			const FString Prefix = FString(Label) + TEXT("_");
			AddMetric(Prefix + TEXT("paired_samples"), SampleCount);
			AddMetric(Prefix + TEXT("window_s"), Now - FirstTime);
			AddMetric(Prefix + TEXT("control_dvy_m_s"), ControlDv.Y);
			AddMetric(Prefix + TEXT("test_dvx_m_s"), TestDv.X);
			AddMetric(Prefix + TEXT("test_dvy_m_s"), TestDv.Y);

			// The identical control continuously fires one +Y effector, even across the test rig's reset.
			const double Unit = ControlDv.Y;
			const double Tolerance = 0.2 * Unit;
			AddCheck(Unit > 1.0 && FMath::Abs(ControlDv.X) <= Tolerance, FString::Printf(
				TEXT("%s: expected a live one-thruster control, got delta-v (%.2f, %.2f) m/s"), Label, ControlDv.X, Unit));
			AddCheck(FMath::Abs(TestDv.X - (bSharedOn ? 2.0 * Unit : 0.0)) <= Tolerance
				&& FMath::Abs(TestDv.Y - (bSideOn ? Unit : 0.0)) <= Tolerance, FString::Printf(
				TEXT("%s: expected (%d, %d) thrusters, got delta-v (%.2f, %.2f) m/s; one thruster = %.2f m/s"),
				Label, bSharedOn ? 2 : 0, bSideOn ? 1 : 0, TestDv.X, TestDv.Y, Unit));

			switch (Phase)
			{
			case EPhase::Shared:
				Test->SetModuleTrigger(2, false); // Release Boost through its other binding.
				Phase = EPhase::Released;
				break;
			case EPhase::Released:
				Test->SetModuleTrigger(2, true);
				AddCheck(!Test->SetTriggerChannel(NAME_None, true), TEXT("None 不能作为命名通道"));
				AddCheck(!Test->SetTriggerChannel(TEXT("Missing"), true), TEXT("不存在的通道应拒绝写入"));
				AddCheck(Test->SetTriggerChannel(TEXT("Strafe"), true), TEXT("按名称触发 Strafe 失败"));
				Phase = EPhase::BothChannels;
				break;
			case EPhase::BothChannels:
				Test->ResetModuleTriggers();
				Phase = EPhase::Reset;
				break;
			case EPhase::Reset:
				Complete(TEXT("Shared thrusters followed either binding; independent thrust and reset verified"));
				return;
			default: break;
			}
			PhaseStart = Now;
			SampleCount = 0;
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateModuleScenario(const FString& Name)
{
	if (Name == TEXT("T25")) { return MakeUnique<FT25FireworkScenario>(); }
	if (Name == TEXT("T26")) { return MakeUnique<FT26ExternalModuleAbiScenario>(); }
	if (Name == TEXT("T27")) { return MakeUnique<FT27ThrusterChannelsScenario>(); }
	return nullptr;
}
