#include "CirrovaTestScenarios.h"

namespace
{
	namespace CirrovaTestT30
	{
		constexpr float MassKg = 1000.0f;
		constexpr float LiftN = 6000.0f;
		constexpr double ExpectedLiftAccel = LiftN / MassKg;
		constexpr double InputSettleSeconds = 0.25;
		constexpr double WindowSeconds = 0.45;
		constexpr double LiftAccelTolerance = 1.5;
		constexpr double LateralAccelTolerance = 0.5;
		constexpr double CoastAccelTolerance = 0.25;
	}

	/** T30：空中触发气球模块，验证世界 +Z 升力与释放后的滑行。 */
	class FT30BalloonScenario final : public FCirrovaTestScenario
	{
	public:
		FT30BalloonScenario() : FCirrovaTestScenario(TEXT("T30"), 15.0f) {}

	private:
		enum class EPhase { Warmup, LiftWait, LiftWindow, CoastWait, CoastWindow };
		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		double WindowStart = 0.0;
		int32 Samples = 0;
		FVector WindowVelocity = FVector::ZeroVector;
		double MeasuredLiftAccelZ = 0.0;
		bool bTriggered = false;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = CirrovaTestT30::MassKg;

			FCirrovaModuleConfig Balloon;
			Balloon.TypeId = TEXT("Balloon");
			Balloon.LocalTransform = FTransform::Identity;
			Balloon.Parameters.Add(TEXT("LiftN"), CirrovaTestT30::LiftN);
			Setup.Modules.Add(Balloon);

			const FTransform Pose(
				FRotator(25.0, 40.0, 20.0),
				Harness.GetTestOrigin() + FVector(0.0, 0.0, 5000.0)
			);
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(Pose, Setup);
			if (!Vehicle || !Vehicle->GetChassis() || !Vehicle->GetVehicleComponent())
			{
				Fail(TEXT("Could not spawn T30 balloon vehicle"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("balloon"));
			Vehicle->GetChassis()->SetEnableGravity(false);
			Vehicle->ZeroMotion();
			Vehicle->KeepAwake();
		}

		bool AccumulateWindow(const double Now, const FVector& VelocityMs, double& OutDuration)
		{
			if (++Samples == 1)
			{
				WindowStart = Now;
				WindowVelocity = VelocityMs;
			}
			OutDuration = Now - WindowStart;
			return OutDuration >= CirrovaTestT30::WindowSeconds && Samples >= 4;
		}

		void CheckTelemetry(FCirrovaTestHarness& Harness)
		{
			const TArray<FCirrovaTestVehicleSample>& History = Harness.GetSamples(0);
			bool bAllFinite = true;
			for (const FCirrovaTestVehicleSample& Recorded : History)
			{
				bAllFinite &= Recorded.IsFinite();
			}
			AddMetric(TEXT("samples"), History.Num());
			AddCheck(bAllFinite, TEXT("Telemetry contained non-finite values"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
			if (!IsValid(Vehicle) || !Vehicle->GetVehicleComponent())
			{
				Fail(TEXT("Lost T30 balloon vehicle"));
				return;
			}
			if (Elapsed < 0.25f || Harness.GetRegisteredVehicleCount() != 1) { return; }

			const FCirrovaTestVehicleSample* Sample = Harness.GetLatest(0);
			if (!Sample || Sample->Time != Now || !Sample->IsFinite() || Sample->bGrounded)
			{
				Fail(TEXT("Expected fresh, finite airborne telemetry"));
				return;
			}

			UCirrovaVehicleComponent& Component = *Vehicle->GetVehicleComponent();
			const FVector V = Sample->Velocity * 0.01;

			switch (Phase)
			{
			case EPhase::Warmup:
				Component.SetModuleTrigger(0, true);
				bTriggered = true;
				Phase = EPhase::LiftWait;
				PhaseStart = Now;
				return;
			case EPhase::LiftWait:
				if (Now - PhaseStart < CirrovaTestT30::InputSettleSeconds) { return; }
				Phase = EPhase::LiftWindow;
				Samples = 0;
				return;
			case EPhase::LiftWindow:
			{
				double Duration = 0.0;
				if (!AccumulateWindow(Now, V, Duration)) { return; }

				const FVector DeltaV = V - WindowVelocity;
				const FVector Accel = DeltaV / Duration;
				MeasuredLiftAccelZ = Accel.Z;
				AddMetric(TEXT("lift_window_s"), Duration);
				AddMetric(TEXT("lift_dv_z_m_s"), DeltaV.Z);
				AddMetric(TEXT("lift_accel_z_m_s2"), Accel.Z);
				AddMetric(TEXT("lift_accel_xy_m_s2"), FMath::Sqrt(Accel.X * Accel.X + Accel.Y * Accel.Y));
				AddCheck(
					FMath::Abs(Accel.Z - CirrovaTestT30::ExpectedLiftAccel) <= CirrovaTestT30::LiftAccelTolerance,
					FString::Printf(
						TEXT("Balloon lift acceleration %.3f m/s^2, expected %.3f m/s^2"),
						Accel.Z,
						CirrovaTestT30::ExpectedLiftAccel
					)
				);
				AddCheck(
					FMath::Abs(Accel.X) <= CirrovaTestT30::LateralAccelTolerance
					&& FMath::Abs(Accel.Y) <= CirrovaTestT30::LateralAccelTolerance,
					FString::Printf(TEXT("Balloon lateral acceleration (%.3f, %.3f) m/s^2"), Accel.X, Accel.Y)
				);

				Component.SetModuleTrigger(0, false);
				Phase = EPhase::CoastWait;
				PhaseStart = Now;
				Samples = 0;
				return;
			}
			case EPhase::CoastWait:
				if (Now - PhaseStart < CirrovaTestT30::InputSettleSeconds) { return; }
				Phase = EPhase::CoastWindow;
				Samples = 0;
				return;
			case EPhase::CoastWindow:
			{
				double Duration = 0.0;
				if (!AccumulateWindow(Now, V, Duration)) { return; }

				const FVector Accel = (V - WindowVelocity) / Duration;
				AddMetric(TEXT("coast_window_s"), Duration);
				AddMetric(TEXT("coast_dv_m_s"), (V - WindowVelocity).Size());
				AddMetric(TEXT("coast_accel_m_s2"), Accel.Size());
				AddCheck(
					Accel.Size() <= CirrovaTestT30::CoastAccelTolerance,
					FString::Printf(TEXT("Balloon coast acceleration %s m/s^2, expected near zero"), *Accel.ToString())
				);
				CheckTelemetry(Harness);
				AddCheck(bTriggered, TEXT("Module trigger API was not called"));
				AddCheck(Harness.GetRegisteredVehicleCount() == 1, TEXT("Expected one registered vehicle"));
				Complete(FString::Printf(
					TEXT("Balloon lift acceleration %.2f m/s^2, coast acceleration %.3f m/s^2"),
					MeasuredLiftAccelZ,
					Accel.Size()
				));
				return;
			}
			default:
				return;
			}
		}
	};

	namespace CirrovaTestT31
	{
		constexpr float MassKg = 1000.0f;
		constexpr float DragAreaM2 = 2.0f;
		constexpr float AirDensityKgM3 = 1.225f;
		constexpr double HighSpeedMps = 30.0;
		constexpr double LowSpeedMps = 15.0;
		constexpr double InputSettleSeconds = 0.25;
		constexpr double WindowSeconds = 0.45;
		constexpr double CoastVelocityTolerance = 0.15;
		constexpr double SpeedMatchTolerance = 0.5;
		constexpr double DecelRelativeTolerance = 0.25;
		constexpr double DecelAbsoluteTolerance = 0.03;
		constexpr double MonotonicTolerance = 0.05;
		constexpr double LateralVelocityTolerance = 0.25;
		constexpr double DragK =
			0.5 * static_cast<double>(AirDensityKgM3) * static_cast<double>(DragAreaM2)
			/ static_cast<double>(MassKg);
	}

	/** T31：两个空中载具以不同初速触发雨伞模块，验证二次阻力减速与比例。 */
	class FT31UmbrellaScenario final : public FCirrovaTestScenario
	{
	public:
		FT31UmbrellaScenario() : FCirrovaTestScenario(TEXT("T31"), 15.0f) {}

	private:
		enum class EPhase { Warmup, CoastWait, CoastWindow, DragWait, DragWindow };
		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		double WindowStart = 0.0;
		int32 Samples = 0;
		FVector HighWindowVelocity = FVector::ZeroVector;
		FVector LowWindowVelocity = FVector::ZeroVector;
		bool bTriggered = false;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = CirrovaTestT31::MassKg;

			FCirrovaModuleConfig Umbrella;
			Umbrella.TypeId = TEXT("Umbrella");
			Umbrella.LocalTransform = FTransform::Identity;
			Umbrella.Parameters.Add(TEXT("DragAreaM2"), CirrovaTestT31::DragAreaM2);
			Umbrella.Parameters.Add(TEXT("AirDensityKgM3"), CirrovaTestT31::AirDensityKgM3);
			Setup.Modules.Add(Umbrella);

			const FVector Origin = Harness.GetTestOrigin() + FVector(0.0, 0.0, 5000.0);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				const FTransform Pose(Origin + FVector(0.0, Index * 3000.0, 0.0));
				ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
				if (!Rig || !Rig->GetChassis() || !Rig->GetVehicleComponent())
				{
					Fail(TEXT("Could not spawn T31 umbrella vehicles"));
					return;
				}
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("fast_umbrella") : TEXT("slow_umbrella"));
				Rig->GetChassis()->SetEnableGravity(false);
				Rig->ZeroMotion();
				Rig->KeepAwake();
			}
		}

		bool AccumulateWindow(
			const double Now,
			const FVector& HighVelocityMs,
			const FVector& LowVelocityMs,
			double& OutDuration
		)
		{
			if (++Samples == 1)
			{
				WindowStart = Now;
				HighWindowVelocity = HighVelocityMs;
				LowWindowVelocity = LowVelocityMs;
			}
			OutDuration = Now - WindowStart;
			return OutDuration >= CirrovaTestT31::WindowSeconds && Samples >= 4;
		}

		bool IsSpeedMonotonic(
			const TArray<FCirrovaTestVehicleSample>& History,
			const double StartSpeed,
			const double EndTime
		) const
		{
			double PreviousSpeed = StartSpeed;
			for (const FCirrovaTestVehicleSample& Recorded : History)
			{
				if (Recorded.Time < WindowStart || Recorded.Time > EndTime) { continue; }
				const double Speed = Recorded.Velocity.Size() * 0.01;
				if (!FMath::IsFinite(Speed) || Speed > PreviousSpeed + CirrovaTestT31::MonotonicTolerance)
				{
					return false;
				}
				PreviousSpeed = Speed;
			}
			return true;
		}

		void CheckTelemetry(FCirrovaTestHarness& Harness)
		{
			bool bAllFinite = true;
			int32 Count = 0;
			for (int32 Index = 0; Index < 2; ++Index)
			{
				const TArray<FCirrovaTestVehicleSample>& History = Harness.GetSamples(Index);
				Count += History.Num();
				for (const FCirrovaTestVehicleSample& Recorded : History)
				{
					bAllFinite &= Recorded.IsFinite();
				}
			}
			AddMetric(TEXT("samples"), Count);
			AddCheck(bAllFinite, TEXT("Telemetry contained non-finite values"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* HighRig = Harness.GetVehicle(0);
			ACirrovaTestVehicle* LowRig = Harness.GetVehicle(1);
			if (!IsValid(HighRig) || !IsValid(LowRig)
				|| !HighRig->GetVehicleComponent() || !LowRig->GetVehicleComponent())
			{
				Fail(TEXT("Lost T31 umbrella vehicles"));
				return;
			}
			if (Elapsed < 0.25f || Harness.GetRegisteredVehicleCount() != 2) { return; }

			const FCirrovaTestVehicleSample* HighSample = Harness.GetLatest(0);
			const FCirrovaTestVehicleSample* LowSample = Harness.GetLatest(1);
			if (!HighSample || !LowSample
				|| HighSample->Time != Now || LowSample->Time != Now
				|| !HighSample->IsFinite() || !LowSample->IsFinite()
				|| HighSample->bGrounded || LowSample->bGrounded)
			{
				Fail(TEXT("Expected fresh, finite airborne telemetry from both rigs"));
				return;
			}

			UCirrovaVehicleComponent& HighVehicle = *HighRig->GetVehicleComponent();
			UCirrovaVehicleComponent& LowVehicle = *LowRig->GetVehicleComponent();
			const FVector HighV = HighSample->Velocity * 0.01;
			const FVector LowV = LowSample->Velocity * 0.01;

			switch (Phase)
			{
			case EPhase::Warmup:
				HighRig->SetHorizontalVelocity(FVector(CirrovaTestT31::HighSpeedMps * 100.0, 0.0, 0.0));
				LowRig->SetHorizontalVelocity(FVector(CirrovaTestT31::LowSpeedMps * 100.0, 0.0, 0.0));
				Phase = EPhase::CoastWait;
				PhaseStart = Now;
				Samples = 0;
				return;
			case EPhase::CoastWait:
				if (Now - PhaseStart < CirrovaTestT31::InputSettleSeconds) { return; }
				Phase = EPhase::CoastWindow;
				Samples = 0;
				return;
			case EPhase::CoastWindow:
			{
				double Duration = 0.0;
				if (!AccumulateWindow(Now, HighV, LowV, Duration)) { return; }

				const FVector HighDeltaV = HighV - HighWindowVelocity;
				const FVector LowDeltaV = LowV - LowWindowVelocity;
				const double HighSpeed = HighV.Size();
				const double LowSpeed = LowV.Size();
				AddMetric(TEXT("coast_window_s"), Duration);
				AddMetric(TEXT("coast_high_speed_m_s"), HighSpeed);
				AddMetric(TEXT("coast_low_speed_m_s"), LowSpeed);
				AddMetric(TEXT("coast_high_dv_m_s"), HighDeltaV.Size());
				AddMetric(TEXT("coast_low_dv_m_s"), LowDeltaV.Size());
				AddCheck(
					FMath::Abs(HighSpeed - CirrovaTestT31::HighSpeedMps) <= CirrovaTestT31::SpeedMatchTolerance
					&& FMath::Abs(LowSpeed - CirrovaTestT31::LowSpeedMps) <= CirrovaTestT31::SpeedMatchTolerance,
					FString::Printf(
						TEXT("Expected launch speeds %.1f/%.1f m/s, got %.3f/%.3f m/s"),
						CirrovaTestT31::HighSpeedMps,
						CirrovaTestT31::LowSpeedMps,
						HighSpeed,
						LowSpeed
					)
				);
				AddCheck(
					HighDeltaV.Size() <= CirrovaTestT31::CoastVelocityTolerance
					&& LowDeltaV.Size() <= CirrovaTestT31::CoastVelocityTolerance,
					FString::Printf(
						TEXT("Untriggered umbrella coasted: high dV %.3f, low dV %.3f m/s"),
						HighDeltaV.Size(),
						LowDeltaV.Size()
					)
				);

				HighVehicle.SetModuleTrigger(0, true);
				LowVehicle.SetModuleTrigger(0, true);
				bTriggered = true;
				Phase = EPhase::DragWait;
				PhaseStart = Now;
				Samples = 0;
				return;
			}
			case EPhase::DragWait:
				if (Now - PhaseStart < CirrovaTestT31::InputSettleSeconds) { return; }
				Phase = EPhase::DragWindow;
				Samples = 0;
				return;
			case EPhase::DragWindow:
			{
				double Duration = 0.0;
				if (!AccumulateWindow(Now, HighV, LowV, Duration)) { return; }
				if (Duration <= 0.0) { return; }

				const FVector HighDeltaV = HighV - HighWindowVelocity;
				const FVector LowDeltaV = LowV - LowWindowVelocity;
				const double HighStartSpeed = HighWindowVelocity.Size();
				const double LowStartSpeed = LowWindowVelocity.Size();
				const double HighEndSpeed = HighV.Size();
				const double LowEndSpeed = LowV.Size();
				const double HighDrop = HighStartSpeed - HighEndSpeed;
				const double LowDrop = LowStartSpeed - LowEndSpeed;
				const double HighDecel = HighDrop / Duration;
				const double LowDecel = LowDrop / Duration;
				const double HighExpectedDecel = (
					HighStartSpeed - HighStartSpeed / (1.0 + CirrovaTestT31::DragK * HighStartSpeed * Duration)
				) / Duration;
				const double LowExpectedDecel = (
					LowStartSpeed - LowStartSpeed / (1.0 + CirrovaTestT31::DragK * LowStartSpeed * Duration)
				) / Duration;
				const double MeasuredRatio = LowDecel > 0.0 ? HighDecel / LowDecel : 0.0;
				const double ExpectedRatio = LowExpectedDecel > 0.0 ? HighExpectedDecel / LowExpectedDecel : 0.0;

				AddMetric(TEXT("drag_window_s"), Duration);
				AddMetric(TEXT("high_start_speed_m_s"), HighStartSpeed);
				AddMetric(TEXT("low_start_speed_m_s"), LowStartSpeed);
				AddMetric(TEXT("high_drop_m_s"), HighDrop);
				AddMetric(TEXT("low_drop_m_s"), LowDrop);
				AddMetric(TEXT("high_decel_m_s2"), HighDecel);
				AddMetric(TEXT("low_decel_m_s2"), LowDecel);
				AddMetric(TEXT("high_expected_decel_m_s2"), HighExpectedDecel);
				AddMetric(TEXT("low_expected_decel_m_s2"), LowExpectedDecel);
				AddMetric(TEXT("decel_ratio"), MeasuredRatio);
				AddMetric(TEXT("expected_decel_ratio"), ExpectedRatio);

				AddCheck(
					HighDrop > 0.25 && LowDrop > 0.05,
					FString::Printf(
						TEXT("Umbrella drag too small: high drop %.3f, low drop %.3f m/s"),
						HighDrop,
						LowDrop
					)
				);
				AddCheck(
					FMath::Abs(HighDecel - HighExpectedDecel)
						<= CirrovaTestT31::DecelRelativeTolerance * HighExpectedDecel
						+ CirrovaTestT31::DecelAbsoluteTolerance,
					FString::Printf(
						TEXT("High-speed drag deceleration %.3f m/s^2, expected %.3f m/s^2"),
						HighDecel,
						HighExpectedDecel
					)
				);
				AddCheck(
					FMath::Abs(LowDecel - LowExpectedDecel)
						<= CirrovaTestT31::DecelRelativeTolerance * LowExpectedDecel
						+ CirrovaTestT31::DecelAbsoluteTolerance,
					FString::Printf(
						TEXT("Low-speed drag deceleration %.3f m/s^2, expected %.3f m/s^2"),
						LowDecel,
						LowExpectedDecel
					)
				);
				AddCheck(
					ExpectedRatio > 0.0
					&& FMath::Abs(MeasuredRatio - ExpectedRatio)
						<= CirrovaTestT31::DecelRelativeTolerance * ExpectedRatio,
					FString::Printf(
						TEXT("Drag deceleration ratio %.3f, expected quadratic ratio %.3f"),
						MeasuredRatio,
						ExpectedRatio
					)
				);
				AddCheck(
					HighDeltaV.X < 0.0 && LowDeltaV.X < 0.0,
					FString::Printf(
						TEXT("Drag did not oppose +X motion: high dVx %.3f, low dVx %.3f m/s"),
						HighDeltaV.X,
						LowDeltaV.X
					)
				);
				AddCheck(
					FMath::Abs(HighV.Y) <= CirrovaTestT31::LateralVelocityTolerance
					&& FMath::Abs(HighV.Z) <= CirrovaTestT31::LateralVelocityTolerance
					&& FMath::Abs(LowV.Y) <= CirrovaTestT31::LateralVelocityTolerance
					&& FMath::Abs(LowV.Z) <= CirrovaTestT31::LateralVelocityTolerance,
					FString::Printf(
						TEXT("Drag introduced lateral velocity: high (%.3f, %.3f), low (%.3f, %.3f) m/s"),
						HighV.Y,
						HighV.Z,
						LowV.Y,
						LowV.Z
					)
				);
				AddCheck(
					IsSpeedMonotonic(Harness.GetSamples(0), HighStartSpeed, Now)
					&& IsSpeedMonotonic(Harness.GetSamples(1), LowStartSpeed, Now),
					TEXT("Speed increased during triggered drag window")
				);

				CheckTelemetry(Harness);
				AddCheck(bTriggered, TEXT("Module trigger API was not called"));
				AddCheck(Harness.GetRegisteredVehicleCount() == 2, TEXT("Expected two registered vehicles"));
				Complete(FString::Printf(
					TEXT("Umbrella drag decelerated %.1f m/s rig by %.2f m/s (%.2f m/s^2), %.1f m/s rig by %.2f m/s (%.2f m/s^2), ratio %.2f"),
					CirrovaTestT31::HighSpeedMps,
					HighDrop,
					HighDecel,
					CirrovaTestT31::LowSpeedMps,
					LowDrop,
					LowDecel,
					MeasuredRatio
				));
				return;
			}
			default:
				return;
			}
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateDistributedScenario(const FString& Name)
{
	if (Name == TEXT("T30")) { return MakeUnique<FT30BalloonScenario>(); }
	if (Name == TEXT("T31")) { return MakeUnique<FT31UmbrellaScenario>(); }
	return nullptr;
}
