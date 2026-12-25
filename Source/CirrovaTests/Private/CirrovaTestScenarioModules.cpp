#include "CirrovaTestScenarios.h"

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
			UCirrovaVehicleComponent* Control = ControlRig->GetVehicleComponent();
			if (!Test || !Control) { Fail(TEXT("Thruster rig is missing its vehicle component")); return; }
			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f || Harness.GetRegisteredVehicleCount() != 2) { return; }
				Control->SetModuleTrigger(1, true);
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
	if (Name == TEXT("T27")) { return MakeUnique<FT27ThrusterChannelsScenario>(); }
	return nullptr;
}
