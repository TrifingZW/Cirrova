#include "CirrovaTestScenarios.h"

#include "CirrovaEngineAero.h"
#include "CirrovaEngineDrivetrain.h"
#include "CirrovaEnginePerformance.h"
#include "CirrovaEngineSteering.h"
#include "CirrovaEngineTire.h"
#include "CirrovaIgnitionComponent.h"
#include "CirrovaOutputRecord.h"
#include "CirrovaPresentationBinding.h"
#include "CirrovaTestSupport.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleSoundComponent.h"
#include "CirrovaVehicleWidgetComponent.h"
#include "Components/AudioComponent.h"
#include "Components/BoxComponent.h"
#include "GameFramework/WorldSettings.h"

using namespace CirrovaTestSupport;

namespace
{
	float LatestSpeedMps(FCirrovaTestHarness& Harness, const int32 VehicleIndex)
	{
		const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(VehicleIndex);
		return Latest ? static_cast<float>(Latest->Velocity.Size() * 0.01) : 0.0f;
	}

	float DisplacementM(FCirrovaTestHarness& Harness, const int32 VehicleIndex, const FVector& Direction)
	{
		const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(VehicleIndex);
		if (Samples.Num() < 2) { return 0.0f; }
		return static_cast<float>(FVector::DotProduct(
			Samples.Last().Location - Samples[0].Location,
			Direction.GetSafeNormal()
		) * 0.01);
	}

#pragma region T40 输入管线

	class FT40InputPipelineScenario final : public FCirrovaTestScenario
	{
	public:
		FT40InputPipelineScenario() : FCirrovaTestScenario(TEXT("T40"), 20.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup Base;
			Base.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -16.0f), Base);

			FCirrovaTestVehicleSetup Gated = Base;
			Gated.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.SetControlEnabled(TEXT("Throttle"), false);
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 24.0f, -8.0f), Gated);

			FCirrovaTestVehicleSetup Quantized = Base;
			Quantized.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.SetInputQuantizationSteps(1);
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 24.0f, 0.0f), Quantized);

			FCirrovaTestVehicleSetup Smoothed = Base;
			Smoothed.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.SetInputSmoothing(TEXT("Throttle"), 0.5f, 0.5f);
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 16.0f), Smoothed);

			for (int32 Index = 0; Index < Harness.GetVehicleCount(); ++Index)
			{
				ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index);
				if (!Vehicle) { continue; }
				Vehicle->SetInputs(Index == 0 ? 1.0f : 0.2f, 0.0f, 0.0f, 1);
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.3f) { return; }
			const float Full = LatestSpeedMps(Harness, 0);
			const float Gated = LatestSpeedMps(Harness, 1);
			const float Quantized = LatestSpeedMps(Harness, 2);
			const float Smoothed = LatestSpeedMps(Harness, 3);
			AddMetric(TEXT("v0_full_speed"), Full);
			AddMetric(TEXT("v1_gated_speed"), Gated);
			AddMetric(TEXT("v2_quantized_speed"), Quantized);
			AddMetric(TEXT("v3_smoothed_speed"), Smoothed);

			AddCheck(Full > 2.0f, FString::Printf(TEXT("全油门速度过低 %.2f"), Full));
			AddCheck(Gated < 0.1f, FString::Printf(TEXT("禁用油门仍然驱动 %.2f"), Gated));
			AddCheck(Quantized < 0.1f, FString::Printf(TEXT("量化后应为 0 油门，实际速度 %.2f"), Quantized));
			AddCheck(Smoothed > 0.2f && Smoothed < Full * 0.8f,
				FString::Printf(TEXT("平滑后速度 %.2f 应低于全油门 %.2f"), Smoothed, Full));

			// 命名通道/状态与缓冲动作 API 可调用且不崩溃。
			if (UCirrovaVehicleComponent* Vehicle = Harness.GetVehicle(0)
				? Harness.GetVehicle(0)->GetVehicleComponent() : nullptr)
			{
				Vehicle->AddInput(TEXT("CustomAxis"), ECirrovaChannelType::Float);
				Vehicle->SetInputAxis1D(TEXT("CustomAxis"), 0.25f);
				Vehicle->SetInputAxis1D(TEXT("CustomAxis"), 0.25f, ECirrovaInputBufferAction::Combine);
				Vehicle->SetInputBool(TEXT("CustomFlag"), true);
				Vehicle->SetStateFloat(TEXT("Sensor"), 1.5f);
				Vehicle->SetInputQuantizationSteps(0);
				AddCheck(Vehicle->GetInputProducer() != nullptr, TEXT("输入生产者未创建"));
				AddCheck(Vehicle->GetDisabledControls().Num() == 0, TEXT("禁用控制列表非空"));
			}
			Complete(TEXT("控制闸门/量化/平滑与命名通道 API 验证通过"));
		}
	};

#pragma endregion

#pragma region T41 确定性录制回放

	class FT41DeterminismScenario final : public FCirrovaTestScenario
	{
	public:
		FT41DeterminismScenario() : FCirrovaTestScenario(TEXT("T41"), 20.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -16.0f), Setup);
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 0.0f), Setup);
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 16.0f), Setup);

			ACirrovaTestVehicle* Vehicle0 = Harness.GetVehicle(0);
			ACirrovaTestVehicle* Vehicle1 = Harness.GetVehicle(1);
			ACirrovaTestVehicle* Vehicle2 = Harness.GetVehicle(2);
			if (!Vehicle0 || !Vehicle1 || !Vehicle2) { Fail(TEXT("确定性测试载具创建失败")); return; }
			if (UCirrovaVehicleComponent* Component0 = Vehicle0->GetVehicleComponent())
			{
				Component0->StartInputRecording();
			}
			Vehicle0->SetInputs(0.6f, 0.15f, 0.0f, 1);
			Vehicle1->SetInputs(0.6f, 0.15f, 0.0f, 1);
			Vehicle2->SetInputs(0.0f, 0.0f, 0.0f, 1);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (!bPlaybackStarted && Elapsed >= 1.0f)
			{
				bPlaybackStarted = true;
				ACirrovaTestVehicle* Vehicle0Actor = Harness.GetVehicle(0);
				ACirrovaTestVehicle* Vehicle2Actor = Harness.GetVehicle(2);
				UCirrovaVehicleComponent* Vehicle0 = Vehicle0Actor ? Vehicle0Actor->GetVehicleComponent() : nullptr;
				UCirrovaVehicleComponent* Vehicle2 = Vehicle2Actor ? Vehicle2Actor->GetVehicleComponent() : nullptr;
				if (!Vehicle0 || !Vehicle2) { Fail(TEXT("确定性测试载具组件丢失")); return; }
				Vehicle0->StopInputRecording();
				RecordedCount = Vehicle0->GetRecordedFrameCount();
				AddCheck(RecordedCount > 20, FString::Printf(TEXT("录制帧数过少 %d"), RecordedCount));

				TArray<FCirrovaControlFrame> Frames;
				Frames.SetNum(60);
				for (FCirrovaControlFrame& Frame : Frames)
				{
					Frame.ResetValues();
					Frame.Throttle = 1.0f;
					Frame.Gear = 1;
					Frame.bFinalFrame = true;
				}
				Vehicle2->StartPlaybackFrames(Frames, true);
				AddCheck(Vehicle2->IsPlaybackActive(), TEXT("回放未启动"));
			}

			if (Elapsed < 1.8f) { return; }

			const float Speed0 = LatestSpeedMps(Harness, 0);
			const float Speed1 = LatestSpeedMps(Harness, 1);
			const float Speed2 = LatestSpeedMps(Harness, 2);
			AddMetric(TEXT("v0_speed"), Speed0);
			AddMetric(TEXT("v1_speed"), Speed1);
			AddMetric(TEXT("v2_playback_speed"), Speed2);
			AddMetric(TEXT("recorded_frames"), RecordedCount);

			AddCheck(FMath::Abs(Speed0 - Speed1) < 0.15f,
				FString::Printf(TEXT("双载具同输入速度不一致 %.3f / %.3f"), Speed0, Speed1));
			AddCheck(Speed0 > 1.0f, TEXT("参照载具未加速"));
			AddCheck(Speed2 > 0.5f, FString::Printf(TEXT("回放推进未驱动载具 %.3f"), Speed2));
			Complete(TEXT("同输入双载具一致，录制与回放链路可用"));
		}

	private:
		bool bPlaybackStarted = false;
		int32 RecordedCount = 0;
	};

#pragma endregion

#pragma region T42 输出插值

	class FT42OutputRecordScenario final : public FCirrovaTestScenario
	{
	public:
		FT42OutputRecordScenario() : FCirrovaTestScenario(TEXT("T42"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			if (ACirrovaTestVehicle* TestVehicle = Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup))
			{
				TestVehicle->SetInputs(0.8f, 0.0f, 0.0f, 1);
			}

			// 纯函数：分母守卫与时间戳插值。
			AddCheck(FMath::IsNearlyEqual(CirrovaOutput::ComputeInterpolationAlpha(0.0f, 0.0f, 0.02f, 0.016f), 0.0f), TEXT("分母 0 未返回 0"));
			AddCheck(FMath::IsNearlyEqual(CirrovaOutput::ComputeInterpolationAlpha(0.0f, 0.02f, 0.03f, 0.02f), 0.5f, 0.001f), TEXT("Alpha 计算不符合预期"));
			AddCheck(FMath::IsNearlyZero(CirrovaOutput::ComputeInterpolationAlpha(0.0f, 0.02f, 0.01f, 0.016f)), TEXT("Alpha 下界未钳制"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 0.5f) { return; }
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle) { Fail(TEXT("输出插值测试载具组件丢失")); return; }
			const TArray<FCirrovaInterpolatedWheelState>& Interp = Vehicle->GetInterpolatedWheelStates();
			const TArray<FCirrovaWheelState>& Raw = Vehicle->GetWheelStates();
			AddCheck(Raw.Num() == 4, TEXT("原始轮状态数量不为 4"));
			AddCheck(Interp.Num() == 4, TEXT("插值轮状态数量不为 4"));
			if (Interp.Num() == 4)
			{
				AddCheck(FMath::IsFinite(Interp[0].Omega) && FMath::IsFinite(Interp[0].WheelAngleRad)
					&& FMath::IsFinite(Interp[0].SuspensionLength) && FMath::IsFinite(Interp[0].SteeringAngleDegrees),
					TEXT("插值状态非有限"));
				AddMetric(TEXT("interp_angle_rad"), Interp[0].WheelAngleRad);
				AddMetric(TEXT("raw_angle_rad"), Raw.IsValidIndex(0) ? Raw[0].WheelAngleRad : 0.0f);
				AddCheck(Interp[0].WheelAngleRad > 0.5f, TEXT("行驶后插值轮角未累积"));
			}
			Complete(TEXT("输出插值结构与 Alpha 守卫验证通过"));
		}
	};

#pragma endregion

#pragma region T43 电机

	class FT43MotorScenario final : public FCirrovaTestScenario
	{
	public:
		FT43MotorScenario() : FCirrovaTestScenario(TEXT("T43"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			AddCheck(FMath::IsNearlyEqual(CirrovaEngine::EvaluateMotorShape(0.0f), 0.5f, 0.001f), TEXT("电机形状 0 应为 0.5"));
			AddCheck(FMath::IsNearlyEqual(CirrovaEngine::EvaluateMotorShape(0.5f), 1.0f, 0.001f), TEXT("电机形状 0.5 应为 1"));
			AddCheck(FMath::IsNearlyEqual(CirrovaEngine::EvaluateMotorShape(1.0f), 0.0f, 0.001f), TEXT("电机形状 1 应为 0"));

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup Motor;
			Motor.bEnableAerodynamics = false;
			Motor.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.bUseMotor = true;
				Vehicle.MotorMaxTorque = 250.0f;
				Vehicle.MotorMaxRPM = 6000.0f;
				Vehicle.MotorInertia = 0.2f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -8.0f), Motor);

			FCirrovaTestVehicleSetup ZeroRPM = Motor;
			ZeroRPM.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.bUseMotor = true;
				Vehicle.MotorMaxTorque = 250.0f;
				Vehicle.MotorMaxRPM = 0.0f;
				Vehicle.MotorInertia = 0.2f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 8.0f), ZeroRPM);

			for (int32 Index = 0; Index < 2; ++Index)
			{
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
				{
					Vehicle->SetInputs(1.0f, 0.0f, 0.0f, 1);
				}
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.2f) { return; }
			ACirrovaTestVehicle* MotorActor = Harness.GetVehicle(0);
			ACirrovaTestVehicle* ZeroActor = Harness.GetVehicle(1);
			UCirrovaVehicleComponent* MotorVehicle = MotorActor ? MotorActor->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* ZeroVehicle = ZeroActor ? ZeroActor->GetVehicleComponent() : nullptr;
			if (!MotorVehicle) { Fail(TEXT("电机测试载具组件丢失")); return; }
			const float MotorSpeed = LatestSpeedMps(Harness, 0);
			const float ZeroSpeed = LatestSpeedMps(Harness, 1);
			AddMetric(TEXT("motor_speed"), MotorSpeed);
			AddMetric(TEXT("zero_rpm_speed"), ZeroSpeed);
			AddMetric(TEXT("motor_max_rpm"), MotorVehicle->GetEngineMaxRPM());
			AddCheck(MotorSpeed > 1.0f, FString::Printf(TEXT("电机未驱动 %.3f"), MotorSpeed));
			AddCheck(FMath::Abs(MotorVehicle->GetEngineMaxRPM() - 6000.0f) < 5.0f, TEXT("电机最大 RPM 查询错误"));
			AddCheck(ZeroSpeed < 0.1f, FString::Printf(TEXT("MaxRPM=0 仍产生驱动 %.3f"), ZeroSpeed));
			AddCheck(ZeroVehicle && FMath::IsFinite(ZeroVehicle->GetVehicleTelemetry().EngineRPM), TEXT("MaxRPM=0 遥测非有限"));
			Complete(TEXT("电机形状/驱动与 MaxRPM=0 边界通过"));
		}
	};

#pragma endregion

#pragma region T44 离合器

	class FT44ClutchScenario final : public FCirrovaTestScenario
	{
	public:
		FT44ClutchScenario() : FCirrovaTestScenario(TEXT("T44"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Clutch;
			Clutch.bEnableAerodynamics = false;
			Clutch.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.bUseClutch = true;
				Vehicle.ClutchMaxTorque = 500.0f;
				Vehicle.ClutchStrength = 1.0f;
			};
			for (int32 Index = 0; Index < 4; ++Index)
			{
				Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 1.5f) * 8.0f),
					Clutch
				);
			}
			// v0 默认接合；v1 踩下离合分离；v2 先分离后接合；v3 离合 NaN。
			for (int32 Index = 0; Index < 4; ++Index)
			{
				ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index);
				if (!Vehicle || !Vehicle->GetVehicleComponent())
				{
					Fail(TEXT("离合测试载具创建失败"));
					return;
				}
				Vehicle->SetInputs(1.0f, 0.0f, 0.0f, 1);
				if (Index == 1 || Index == 2) { Vehicle->GetVehicleComponent()->SetClutch(1.0f); }
				if (Index == 3) { Vehicle->GetVehicleComponent()->SetClutch(FMath::Sqrt(-1.0f)); }
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* EngagedActor = Harness.GetVehicle(0);
			ACirrovaTestVehicle* DisengagedActor = Harness.GetVehicle(1);
			ACirrovaTestVehicle* ReleasedActor = Harness.GetVehicle(2);
			UCirrovaVehicleComponent* Engaged = EngagedActor ? EngagedActor->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* Disengaged = DisengagedActor ? DisengagedActor->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* Released = ReleasedActor ? ReleasedActor->GetVehicleComponent() : nullptr;
			if (!Engaged || !Disengaged || !Released) { Fail(TEXT("离合测试载具组件丢失")); return; }
			if (!bEngaged && Elapsed >= 0.6f)
			{
				bEngaged = true;
				Released->SetClutch(0.0f);
			}
			if (Elapsed < 1.6f) { return; }

			const float EngagedSpeed = LatestSpeedMps(Harness, 0);
			const float DisengagedSpeed = LatestSpeedMps(Harness, 1);
			const float ReleasedSpeed = LatestSpeedMps(Harness, 2);
			const float NaNSpeed = LatestSpeedMps(Harness, 3);
			AddMetric(TEXT("engaged_speed"), EngagedSpeed);
			AddMetric(TEXT("disengaged_speed"), DisengagedSpeed);
			AddMetric(TEXT("released_speed"), ReleasedSpeed);
			AddMetric(TEXT("nan_clutch_speed"), NaNSpeed);
			AddMetric(TEXT("disengaged_rpm"), Disengaged->GetVehicleTelemetry().EngineRPM);
			AddMetric(TEXT("engaged_clutch"), Engaged->GetClutchEngagement());

			AddCheck(EngagedSpeed > 1.0f, FString::Printf(TEXT("默认接合未驱动 %.3f"), EngagedSpeed));
			AddCheck(DisengagedSpeed < 0.1f, FString::Printf(TEXT("分离后车辆仍移动 %.3f"), DisengagedSpeed));
			AddCheck(Disengaged->GetVehicleTelemetry().EngineRPM > 1000.0f, TEXT("分离后引擎未自由升速"));
			AddCheck(Disengaged->GetClutchEngagement() < 0.05f, TEXT("分离时接合量未降低"));
			AddCheck(FMath::IsNearlyEqual(Engaged->GetClutchEngagement(), 1.0f, 0.01f), TEXT("默认接合量不是 1"));
			AddCheck(ReleasedSpeed > 0.5f, FString::Printf(TEXT("重新接合未驱动 %.3f"), ReleasedSpeed));
			AddCheck(NaNSpeed > 0.5f && FMath::IsFinite(NaNSpeed), TEXT("NaN 离合输入未按中性值处理"));
			Complete(TEXT("离合器接合/分离/NaN 清洗通过"));
		}

	private:
		bool bEngaged = false;
	};

#pragma endregion

#pragma region T45 自动变速箱

	class FT45AutomaticTransmissionScenario final : public FCirrovaTestScenario
	{
	public:
		FT45AutomaticTransmissionScenario() : FCirrovaTestScenario(TEXT("T45"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Auto;
			Auto.bEnableAerodynamics = false;
			Auto.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.TransmissionType = ECirrovaTransmissionType::Automatic;
				Vehicle.ReverseGearRatios = {0.08f};
				Vehicle.GearRatios = {0.08f, 0.12f, 0.18f};
				Vehicle.FinalDriveRatio = 1.0f;
				Vehicle.EngineMaxTorque = 400.0f;
				Vehicle.EngineMaxAngularVelocity = 200.0f;
				Vehicle.EngineInertia = 0.5f;
				Vehicle.ShiftUpRPMRatio = 0.8f;
				Vehicle.ShiftDownRPMRatio = 0.4f;
				Vehicle.GearChangeTime = 0.1f;
				Vehicle.bAutoReverse = true;
			};
			ACirrovaTestVehicle* AutoVehicle0 = Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -10.0f), Auto);
			ACirrovaTestVehicle* AutoVehicle1 = Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 10.0f), Auto);
			if (!AutoVehicle0 || !AutoVehicle1) { Fail(TEXT("自动变速箱测试载具创建失败")); return; }

			AutoVehicle0->SetInputs(1.0f, 0.0f, 0.0f, 1);
			AutoVehicle1->SetInputs(0.0f, 0.0f, 0.0f, 1);
			if (UCirrovaVehicleComponent* Vehicle1 = AutoVehicle1->GetVehicleComponent())
			{
				Vehicle1->SetReverse(true);
			}

			if (UCirrovaVehicleComponent* Vehicle0 = AutoVehicle0->GetVehicleComponent())
			{
				Vehicle0->OnGearShiftedNative.AddLambda([this](const int32 OldGear, const int32 NewGear)
				{
					ShiftEvents.Add(TPair<int32, int32>(OldGear, NewGear));
				});
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* AutoActor0 = Harness.GetVehicle(0);
			ACirrovaTestVehicle* AutoActor1 = Harness.GetVehicle(1);
			UCirrovaVehicleComponent* Vehicle0 = AutoActor0 ? AutoActor0->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* Vehicle1 = AutoActor1 ? AutoActor1->GetVehicleComponent() : nullptr;
			if (!Vehicle0 || !Vehicle1) { Fail(TEXT("自动变速箱测试载具组件丢失")); return; }
			MaxGear = FMath::Max(MaxGear, Vehicle0->GetCurrentGear());
			bSawShifting |= Vehicle0->IsShifting();
			AddMetric(TEXT("max_gear"), MaxGear);

			if (Elapsed < 2.5f) { return; }

			AddMetric(TEXT("v0_gear"), Vehicle0->GetCurrentGear());
			AddMetric(TEXT("v1_gear"), Vehicle1->GetCurrentGear());
			AddMetric(TEXT("v0_speed"), LatestSpeedMps(Harness, 0));
			AddCheck(MaxGear >= 2, FString::Printf(TEXT("自动升挡未达 2 挡（最高 %d）"), MaxGear));
			AddCheck(bSawShifting, TEXT("未观察到换挡过渡状态"));
			bool bSawFirstToSecond = false;
			for (const TPair<int32, int32>& Event : ShiftEvents)
			{
				if (Event.Key >= 1 && Event.Value > Event.Key) { bSawFirstToSecond = true; }
			}
			AddCheck(bSawFirstToSecond, TEXT("未收到升挡事件（或首个非空挡误广播）"));
			AddCheck(Vehicle1->GetCurrentGear() < 0, FString::Printf(TEXT("Reverse 请求未进入倒挡：%d"), Vehicle1->GetCurrentGear()));
			Complete(TEXT("自动挡起步/升挡/滞后/倒挡方向验证通过"));
		}

	private:
		int32 MaxGear = 0;
		bool bSawShifting = false;
		TArray<TPair<int32, int32>> ShiftEvents;
	};

#pragma endregion

#pragma region T46 手动变速箱/倒挡/换挡时间/空挡复位

	class FT46ManualTransmissionScenario final : public FCirrovaTestScenario
	{
	public:
		FT46ManualTransmissionScenario() : FCirrovaTestScenario(TEXT("T46"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup ReverseSetup;
			ReverseSetup.bEnableAerodynamics = false;
			ReverseSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.ReverseGearRatios = {0.3f};
			};
			ACirrovaTestVehicle* ReverseActor = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -12.0f), ReverseSetup);

			FCirrovaTestVehicleSetup ShiftSetup;
			ShiftSetup.bEnableAerodynamics = false;
			ShiftSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.GearChangeTime = 0.3f;
			};
			ACirrovaTestVehicle* ShiftActor = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 0.0f), ShiftSetup);

			FCirrovaTestVehicleSetup NeutralSetup;
			NeutralSetup.bEnableAerodynamics = false;
			ACirrovaTestVehicle* NeutralActor = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 12.0f), NeutralSetup);

			ACirrovaTestVehicle* ClampedActor = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 24.0f), ShiftSetup);
			if (!ReverseActor || !ShiftActor || !NeutralActor || !ClampedActor)
			{
				Fail(TEXT("手动变速箱测试载具创建失败"));
				return;
			}
			ReverseActor->SetInputs(0.8f, 0.0f, 0.0f, 0);
			if (UCirrovaVehicleComponent* Reverse = ReverseActor->GetVehicleComponent()) { Reverse->SetGearInput(-1); }
			if (UCirrovaVehicleComponent* Shift = ShiftActor->GetVehicleComponent()) { Shift->SetGearInput(2); }
			NeutralActor->SetInputs(0.8f, 0.0f, 0.0f, 1);
			if (UCirrovaVehicleComponent* Clamped = ClampedActor->GetVehicleComponent()) { Clamped->SetGearInput(99); }
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* ReverseActor = Harness.GetVehicle(0);
			ACirrovaTestVehicle* ShiftActor = Harness.GetVehicle(1);
			ACirrovaTestVehicle* NeutralActor = Harness.GetVehicle(2);
			ACirrovaTestVehicle* ClampedActor = Harness.GetVehicle(3);
			UCirrovaVehicleComponent* ReverseVehicle = ReverseActor ? ReverseActor->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* Shifting = ShiftActor ? ShiftActor->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* NeutralVehicle = NeutralActor ? NeutralActor->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* ClampedVehicle = ClampedActor ? ClampedActor->GetVehicleComponent() : nullptr;
			if (!ReverseVehicle || !Shifting || !NeutralVehicle || !ClampedVehicle)
			{
				Fail(TEXT("手动变速箱测试载具组件丢失"));
				return;
			}
			if (!bNeutralRequested && Elapsed >= 0.8f)
			{
				bNeutralRequested = true;
				SpeedBeforeNeutral = LatestSpeedMps(Harness, 2);
				NeutralVehicle->ResetTransmissionToNeutral();
			}
			if (!bEarlyChecked && Elapsed >= 0.12f)
			{
				bEarlyChecked = true;
				AddCheck(Shifting->IsShifting(), TEXT("换挡过渡期未报告换挡中"));
				AddCheck(Shifting->GetCurrentGear() == 0, TEXT("换挡过渡期当前挡位应为空挡"));
			}
			if (!bLateChecked && Elapsed >= 0.7f)
			{
				bLateChecked = true;
				AddCheck(Shifting->GetCurrentGear() == 2, TEXT("换挡过渡结束未进入 2 挡"));
			}
			if (Elapsed < 1.6f) { return; }

			const float ReverseDisp = DisplacementM(
				Harness, 0, ReverseVehicle->GetOwner() ? ReverseVehicle->GetOwner()->GetActorForwardVector() : FVector::ForwardVector);
			AddMetric(TEXT("reverse_disp_m"), ReverseDisp);
			AddMetric(TEXT("reverse_gear"), ReverseVehicle->GetCurrentGear());
			AddCheck(ReverseVehicle->GetCurrentGear() == -1, TEXT("手动倒挡未进入 -1"));
			AddCheck(ReverseVehicle->IsReversing(), TEXT("倒挡 IsReversing 为假"));
			AddCheck(ReverseDisp < -0.3f, FString::Printf(TEXT("倒挡行驶方向错误：%.3f m"), ReverseDisp));

			AddMetric(TEXT("neutral_gear"), NeutralVehicle->GetCurrentGear());
			AddCheck(NeutralVehicle->GetCurrentGear() == 0, FString::Printf(TEXT("空挡复位未回到空挡：%d"), NeutralVehicle->GetCurrentGear()));
			AddCheck(LatestSpeedMps(Harness, 2) <= SpeedBeforeNeutral + 0.05f,
				FString::Printf(TEXT("空挡后仍持续加速 %.2f -> %.2f"), SpeedBeforeNeutral, LatestSpeedMps(Harness, 2)));

			AddMetric(TEXT("clamped_gear"), ClampedVehicle->GetCurrentGear());
			AddCheck(ClampedVehicle->GetCurrentGear() <= 4 && ClampedVehicle->GetCurrentGear() >= 1, TEXT("越界挡位未钳制到有效范围"));
			Complete(TEXT("手动倒挡/换挡时间/空挡复位/越界钳制通过"));
		}

	private:
		bool bNeutralRequested = false;
		bool bEarlyChecked = false;
		bool bLateChecked = false;
		float SpeedBeforeNeutral = 0.0f;
	};

#pragma endregion

#pragma region T47 轴配置与权重

	class FT47AxlesScenario final : public FCirrovaTestScenario
	{
	public:
		FT47AxlesScenario() : FCirrovaTestScenario(TEXT("T47"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.CustomizeDefinition = [](FCirrovaTestPresetConfig& Definition)
			{
				Definition.Axles.SetNum(2);
				Definition.Axles[0].bDriven = true;
				Definition.Axles[0].bUseDifferential = true;
				Definition.Axles[0].DifferentialMaxTorque = 0.0f;
				Definition.Axles[0].AxleInertia = 0.2f;
				Definition.Axles[0].TorqueWeight = 3.0f;
				Definition.Axles[1].bDriven = true;
				Definition.Axles[1].bUseDifferential = true;
				Definition.Axles[1].DifferentialMaxTorque = 0.0f;
				Definition.Axles[1].AxleInertia = 0.2f;
				Definition.Axles[1].TorqueWeight = 1.0f;
				for (int32 Index = 0; Index < Definition.WheelConfigs.Num(); ++Index)
				{
					Definition.WheelConfigs[Index].AxleIndex = Index < 2 ? 0 : 1;
				}
			};
			Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.CenterDifferentialMaxTorque = 0.0f;
			};
			ACirrovaTestVehicle* TestVehicle = Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			if (TestVehicle) { TestVehicle->SetInputs(0.25f, 0.0f, 0.0f, 1); }
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.2f) { return; }
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle) { Fail(TEXT("轴配置测试载具组件丢失")); return; }
			const TArray<FCirrovaWheelState>& Wheels = Vehicle->GetWheelStates();
			if (Wheels.Num() != 4)
			{
				AddFailure(TEXT("轴配置载具轮数不为 4"));
				Complete(TEXT(""));
				return;
			}
			const float FrontForce = Wheels[0].TireLongitudinalForce + Wheels[1].TireLongitudinalForce;
			const float RearForce = Wheels[2].TireLongitudinalForce + Wheels[3].TireLongitudinalForce;
			AddMetric(TEXT("front_force"), FrontForce);
			AddMetric(TEXT("rear_force"), RearForce);
			AddMetric(TEXT("ratio"), FMath::Abs(RearForce) > 1.0f ? FrontForce / RearForce : 0.0f);
			AddCheck(FrontForce > 100.0f && RearForce > 10.0f, TEXT("未产生驱动力"));
			AddCheck(FrontForce > RearForce * 1.5f, FString::Printf(TEXT("扭矩权重 3:1 未体现：前 %.1f 后 %.1f"), FrontForce, RearForce));
			Complete(TEXT("自定义轴组与中央差速权重分配验证通过"));
		}
	};

#pragma endregion

#pragma region T48 发动机运行态

	class FT48EngineRuntimeScenario final : public FCirrovaTestScenario
	{
	public:
		FT48EngineRuntimeScenario() : FCirrovaTestScenario(TEXT("T48"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Creep;
			Creep.bEnableAerodynamics = false;
			Creep.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.EngineIdleRPM = 800.0f;
				Vehicle.EngineIdleTorque = 0.0f;
				Vehicle.EngineIdleCreepTorqueRatio = 0.5f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -20.0f), Creep);

			FCirrovaTestVehicleSetup NoCreep = Creep;
			NoCreep.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.EngineIdleRPM = 800.0f;
				Vehicle.EngineIdleTorque = 0.0f;
				Vehicle.EngineIdleCreepTorqueRatio = 0.0f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -12.0f), NoCreep);
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -4.0f), Creep);

			FCirrovaTestVehicleSetup Disabled = Creep;
			Disabled.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.EngineIdleRPM = 800.0f;
				Vehicle.EngineIdleTorque = 0.0f;
				Vehicle.EngineIdleCreepTorqueRatio = 0.5f;
				Vehicle.SetEngineEnabled(false);
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 4.0f), Disabled);
			if (ACirrovaTestVehicle* DisabledVehicle = Harness.GetVehicle(3))
			{
				DisabledVehicle->SetInputs(1.0f, 0.0f, 0.0f, 1);
			}

			FCirrovaTestVehicleSetup RevRate;
			RevRate.bEnableAerodynamics = false;
			RevRate.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.EngineIdleRPM = 0.0f;
				Vehicle.EngineRevUpRateRPM = 1000.0f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 12.0f), RevRate);
			if (ACirrovaTestVehicle* RevVehicle = Harness.GetVehicle(4))
			{
				RevVehicle->SetInputs(1.0f, 0.0f, 0.0f, 0);
			}

			FCirrovaTestVehicleSetup Clamped;
			Clamped.bEnableAerodynamics = false;
			Clamped.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.EngineMaxAngularVelocity = 200.0f;
				Vehicle.EngineIdleRPM = 0.0f;
				Vehicle.EngineRevLimitSoftBand = 0.2f;
				Vehicle.EngineOverRevBrakeScale = 1.0f;
				Vehicle.bClampEngineMaxOmega = true;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 20.0f), Clamped);
			if (ACirrovaTestVehicle* ClampedVehicle = Harness.GetVehicle(5))
			{
				ClampedVehicle->SetInputs(1.0f, 0.0f, 0.0f, 0);
			}

			for (int32 Index = 0; Index < 4; ++Index)
			{
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
				{
					Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 1);
				}
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (!bBrakeApplied && Elapsed >= 0.8f)
			{
				bBrakeApplied = true;
				if (ACirrovaTestVehicle* BrakeVehicle = Harness.GetVehicle(2))
				{
					BrakeVehicle->SetInputs(0.0f, 0.0f, 1.0f, 1);
				}
			}
			if (Elapsed < 2.0f) { return; }

			ACirrovaTestVehicle* RevActor = Harness.GetVehicle(4);
			ACirrovaTestVehicle* ClampActor = Harness.GetVehicle(5);
			UCirrovaVehicleComponent* RevVehicle = RevActor ? RevActor->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* ClampedVehicle = ClampActor ? ClampActor->GetVehicleComponent() : nullptr;
			if (!RevVehicle || !ClampedVehicle) { Fail(TEXT("发动机运行态测试载具组件丢失")); return; }
			const float CreepSpeed = LatestSpeedMps(Harness, 0);
			const float NoCreepSpeed = LatestSpeedMps(Harness, 1);
			const float BrakeSpeed = LatestSpeedMps(Harness, 2);
			const float DisabledSpeed = LatestSpeedMps(Harness, 3);
			const float RevRPM = RevVehicle->GetVehicleTelemetry().EngineRPM;
			const float ClampedOmega = FMath::Abs(ClampedVehicle->GetEngineOmega());
			AddMetric(TEXT("creep_speed"), CreepSpeed);
			AddMetric(TEXT("no_creep_speed"), NoCreepSpeed);
			AddMetric(TEXT("brake_speed"), BrakeSpeed);
			AddMetric(TEXT("disabled_speed"), DisabledSpeed);
			AddMetric(TEXT("rev_rate_rpm"), RevRPM);
			AddMetric(TEXT("clamped_omega"), ClampedOmega);

			AddCheck(CreepSpeed > 0.15f, FString::Printf(TEXT("怠速蠕行未驱动 %.3f"), CreepSpeed));
			AddCheck(NoCreepSpeed < CreepSpeed * 0.5f, FString::Printf(TEXT("关闭蠕行仍移动 %.3f"), NoCreepSpeed));
			AddCheck(BrakeSpeed < 0.15f, FString::Printf(TEXT("制动未阻止蠕行 %.3f"), BrakeSpeed));
			AddCheck(DisabledSpeed < 0.05f, FString::Printf(TEXT("EngineEnabled=false 仍在驱动 %.3f"), DisabledSpeed));
			AddCheck(RevRPM > 500.0f && RevRPM < 1800.0f, FString::Printf(TEXT("自由升速速率限制不符：%.0f RPM"), RevRPM));
			AddCheck(ClampedOmega <= 205.0f, FString::Printf(TEXT("硬钳制未生效：%.1f rad/s"), ClampedOmega));
			Complete(TEXT("蠕行/制动取消/引擎禁用/自由速率/硬钳制通过"));
		}

	private:
		bool bBrakeApplied = false;
	};

#pragma endregion

#pragma region T49 传动效率

	class FT49EfficiencyScenario final : public FCirrovaTestScenario
	{
	public:
		FT49EfficiencyScenario() : FCirrovaTestScenario(TEXT("T49"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Full;
			Full.bEnableAerodynamics = false;
			Full.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.GearRatios = {0.3f, 0.5f};
				Vehicle.TransmissionEfficiency = 1.0f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -8.0f), Full);

			FCirrovaTestVehicleSetup Efficient = Full;
			Efficient.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.GearRatios = {0.3f, 0.5f};
				Vehicle.TransmissionEfficiency = 0.8f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 8.0f), Efficient);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
				{
					Vehicle->SetInputs(1.0f, 0.0f, 0.0f, 1);
				}
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.8f) { return; }
			const float FullSpeed = LatestSpeedMps(Harness, 0);
			const float EffSpeed = LatestSpeedMps(Harness, 1);
			AddMetric(TEXT("full_speed"), FullSpeed);
			AddMetric(TEXT("eff08_speed"), EffSpeed);
			AddCheck(FullSpeed > 1.0f && EffSpeed > 0.3f, TEXT("效率载具未正向加速"));
			AddCheck(EffSpeed < FullSpeed * 0.95f, FString::Printf(TEXT("效率 0.8 未降低输出：%.3f / %.3f"), EffSpeed, FullSpeed));
			Complete(TEXT("传动效率补偿方向与幅度验证通过"));
		}
	};

#pragma endregion

#pragma region T50 轮胎曲线/限幅/滑移衰减

	class FT50TireModelScenario final : public FCirrovaTestScenario
	{
	public:
		FT50TireModelScenario() : FCirrovaTestScenario(TEXT("T50"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			CirrovaEngine::FTireModel Base = CirrovaEngine::FTireModel::New(1.0f, 12000.0f);
			Base.LateralFrictionCoefficient = 1.0f;
			Base.LoadSensitivity = 0.0f;
			Base.ReferenceLoad = 4000.0f;
			Base.RollingResistance = 0.0f;
			Base.StaticFrictionScale = 1.0f;

			const float NormalForce = 4000.0f;
			const float LimitDeg = 5.0f;
			const auto C0 = Base.ConstraintForces(10.0f, 0.5f, 0.0f, NormalForce);
			AddCheck(FMath::IsNearlyEqual(C0.LateralLimit, 4000.0f, 1.0f), TEXT("侧向摩擦界应为 4000 N"));

			Base.SlipAngleLimitDeg = LimitDeg;
			const auto Limited = Base.ConstraintForces(10.0f, 0.5f, 0.0f, NormalForce);
			const float ExpectedLateral = 12000.0f * FMath::DegreesToRadians(LimitDeg);
			AddMetric(TEXT("limited_lateral"), Limited.LateralForce);
			AddCheck(FMath::Abs(FMath::Abs(Limited.LateralForce) - ExpectedLateral) < 50.0f,
				FString::Printf(TEXT("侧偏角限幅侧向力 %.1f 期望 %.1f"), Limited.LateralForce, ExpectedLateral));

			CirrovaEngine::FTireModel GraphModel = Base;
			GraphModel.SlipAngleLimitDeg = 0.0f;
			GraphModel.LateralStiffness = 12000.0f;
			GraphModel.LateralSlipGraph = { {0.0f, 0.0f}, {10.0f, -3000.0f} };
			const auto Graphed = GraphModel.ConstraintForces(10.0f, FMath::DegreesToRadians(5.0f), 0.0f, NormalForce);
			AddMetric(TEXT("graph_lateral"), Graphed.LateralForce);
			AddCheck(FMath::Abs(Graphed.LateralForce + 1500.0f) < 100.0f,
				FString::Printf(TEXT("侧滑曲线采样 %.1f 期望 -1500"), Graphed.LateralForce));

			CirrovaEngine::FTireModel Modified = Base;
			Modified.LateralSlipGraph.clear();
			Modified.SlipAngleLimitDeg = 0.0f;
			Modified.SlipModifier = 0.5f;
			const CirrovaEngine::FWheelMotion Motion{ 10.0f, 0.0f, 0.35f, 1.5f };
			const auto UnmodifiedWithMotion = Modified.ConstraintForcesWithMotion(Motion, 0.3f, 0.0f, NormalForce, 0.016f);
			CirrovaEngine::FTireModel Unmodified = Modified;
			Unmodified.SlipModifier = 1.0f;
			const auto Original = Unmodified.ConstraintForcesWithMotion(Motion, 0.3f, 0.0f, NormalForce, 0.016f);
			AddMetric(TEXT("orig_long_limit"), Original.LongitudinalLimit);
			AddMetric(TEXT("mod_long_limit"), UnmodifiedWithMotion.LongitudinalLimit);
			AddCheck(UnmodifiedWithMotion.LongitudinalLimit < Original.LongitudinalLimit * 0.75f + 1.0f,
				TEXT("SlipModifier 未在饱和时缩放摩擦界"));

			std::string GraphError;
			const std::vector<CirrovaEngine::FCirrovaSlipPoint> BadGraph = { {5.0f, -1.0f}, {2.0f, -2.0f} };
			AddCheck(!CirrovaEngine::ValidateSlipGraph(BadGraph, &GraphError), TEXT("乱序侧滑曲线应被拒绝"));

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.CustomizeDefinition = [](FCirrovaTestPresetConfig& Definition)
			{
				for (FCirrovaWheelConfig& Config : Definition.WheelConfigs)
				{
					Config.Tire.LateralSlipGraph = {
						FCirrovaTireSlipPoint{ 0.0f, 0.0f },
						FCirrovaTireSlipPoint{ 10.0f, -2000.0f },
						FCirrovaTireSlipPoint{ 20.0f, -1800.0f }
					};
					Config.Tire.SlipAngleLimitDeg = 15.0f;
					Config.Tire.SlipModifier = 0.9f;
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0))
			{
				Vehicle->SetInputs(0.6f, 0.0f, 0.0f, 1);
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.2f) { return; }
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
			AddCheck(Latest && Latest->IsFinite() && LatestSpeedMps(Harness, 0) > 1.0f,
				TEXT("曲线轮胎配置载具行驶异常"));
			Complete(TEXT("侧滑曲线/侧偏角限幅/SlipModifier/校验通过"));
		}
	};

#pragma endregion

#pragma region T51 转向动力学

	class FT51SteeringScenario final : public FCirrovaTestScenario
	{
	public:
		FT51SteeringScenario() : FCirrovaTestScenario(TEXT("T51"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			// 纯函数验证。
			const std::vector<CirrovaEngine::FCirrovaSpeedSteeringPoint> Curve = { {0.0f, 1.0f}, {100.0f, 0.5f} };
			AddCheck(FMath::IsNearlyEqual(CirrovaEngine::EvaluateSpeedSteeringCurve(Curve, 50.0f), 0.75f, 0.001f), TEXT("车速曲线线性插值错误"));
			AddCheck(FMath::IsNearlyEqual(CirrovaEngine::EvaluateSpeedSteeringCurve(Curve, 200.0f), 0.5f, 0.001f), TEXT("车速曲线端点钳制错误"));

			CirrovaEngine::FCirrovaSteeringGeometryInput Geometry;
			Geometry.Type = CirrovaEngine::ECirrovaSteeringType::AngleRatio;
			Geometry.ReferenceAngleRad = -0.3f;
			Geometry.MaxWheelAngleRad = 0.6f;
			Geometry.AngleRatio = 0.5f;
			Geometry.WheelMountYCm = -80.0f;
			const float Inner = CirrovaEngine::ComputeWheelSteeringTargetRad(Geometry);
			Geometry.WheelMountYCm = 80.0f;
			const float Outer = CirrovaEngine::ComputeWheelSteeringTargetRad(Geometry);
			AddCheck(FMath::IsNearlyEqual(Inner, -0.6f, 0.001f), TEXT("角度比例内轮转角错误"));
			AddCheck(FMath::IsNearlyEqual(Outer, -0.3f, 0.001f), TEXT("角度比例外轮转角错误"));

			const float Stepped = CirrovaEngine::StepSteeringAngleRad(0.0f, 1.0f, 1.0f, 2.0f, 0.0f, 0.0f, 0.1f, 2.0f);
			AddCheck(FMath::IsNearlyEqual(Stepped, 0.1f, 0.001f), TEXT("升速限幅错误"));
			const float Reduced = CirrovaEngine::StepSteeringAngleRad(0.3f, -0.3f, 1.0f, 2.0f, 0.0f, 0.0f, 0.1f, 2.0f);
			AddCheck(FMath::IsNearlyEqual(Reduced, 0.1f, 0.001f), TEXT("降速限幅错误"));

			const float LateralLimited = CirrovaEngine::LimitSteeringByLateralAcceleration(0.6f, 0.6f, 10.0f, 3.0f, 5.0f);
			AddCheck(FMath::IsNearlyEqual(LateralLimited, FMath::Atan(0.15f), 0.001f), TEXT("侧向加速度转向限幅错误"));
			AddCheck(FMath::IsNearlyEqual(
				CirrovaEngine::LimitSteeringByLateralAcceleration(-0.6f, 0.6f, 10.0f, 3.0f, 5.0f),
				-FMath::Atan(0.15f),
				0.001f), TEXT("负向侧向加速度转向限幅错误"));
			AddCheck(FMath::IsNearlyEqual(
				CirrovaEngine::LimitSteeringByLateralAcceleration(0.3f, 0.6f, 10.0f, 3.0f, 5.0f),
				FMath::Atan(0.075f),
				0.001f), TEXT("部分转向应按比例限幅"));
			AddCheck(FMath::IsNearlyEqual(
				CirrovaEngine::LimitSteeringByLateralAcceleration(0.5f, 0.6f, 1.0f, 3.0f, 5.0f),
				0.5f,
				0.001f), TEXT("低速应保留原参考转向角"));
			AddCheck(FMath::IsNearlyEqual(
				CirrovaEngine::LimitSteeringByLateralAcceleration(0.6f, 0.6f, 10.0f, 3.0f, 0.0f),
				0.6f,
				0.001f), TEXT("限幅关闭时应原样返回参考转向角"));

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup RateSetup;
			RateSetup.bEnableAerodynamics = false;
			RateSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.SteeringType = ECirrovaSteeringGeometryType::SingleAngle;
				Vehicle.SteeringRiseRateDegPerSec = 60.0f;
				Vehicle.SteeringFallRateDegPerSec = 180.0f;
				Vehicle.MaxSteeringAngle = 30.0f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -8.0f), RateSetup);

			FCirrovaTestVehicleSetup RatioSetup;
			RatioSetup.bEnableAerodynamics = false;
			RatioSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.SteeringRiseRateDegPerSec = 600.0f;
				Vehicle.SteeringFallRateDegPerSec = 600.0f;
				Vehicle.SteeringType = ECirrovaSteeringGeometryType::AngleRatio;
				Vehicle.SteeringAngleRatio = 0.5f;
				Vehicle.MaxSteeringAngle = 30.0f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 8.0f), RatioSetup);

			if (ACirrovaTestVehicle* RateActor = Harness.GetVehicle(0))
			{
				if (UCirrovaVehicleComponent* RateComp = RateActor->GetVehicleComponent()) { RateComp->SetSteering(1.0f); }
			}
			if (ACirrovaTestVehicle* RatioActor = Harness.GetVehicle(1))
			{
				if (UCirrovaVehicleComponent* RatioComp = RatioActor->GetVehicleComponent()) { RatioComp->SetSteering(0.5f); }
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* RateVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Rate = RateVehicle ? RateVehicle->GetVehicleComponent() : nullptr;
			if (!Rate) { Fail(TEXT("未找到转向测试载具")); return; }
			const TArray<FCirrovaWheelState>& RateWheels = Rate->GetWheelStates();
			if (!RateWheels.IsValidIndex(0))
			{
				if (Elapsed >= 0.2f) { Fail(TEXT("转向测试车轮状态缺失")); }
				return;
			}
			if (!bEarly && Elapsed >= 0.12f)
			{
				bEarly = true;
				EarlyAngle = FMath::Abs(RateWheels[0].SteeringAngleDegrees);
				AddMetric(TEXT("early_angle"), EarlyAngle);
				AddCheck(EarlyAngle > 2.0f && EarlyAngle < 10.0f, FString::Printf(TEXT("升速阶段转角 %.2f 不符"), EarlyAngle));
			}
			if (!bReleased && Elapsed >= 0.65f)
			{
				bReleased = true;
				BeforeReleaseAngle = FMath::Abs(RateWheels[0].SteeringAngleDegrees);
				Rate->SetSteering(0.0f);
			}
			if (!bFallChecked && Elapsed >= 0.8f)
			{
				bFallChecked = true;
				const float AfterAngle = FMath::Abs(RateWheels[0].SteeringAngleDegrees);
				AddMetric(TEXT("before_release_angle"), BeforeReleaseAngle);
				AddMetric(TEXT("after_fall_angle"), AfterAngle);
				AddCheck(BeforeReleaseAngle > 20.0f, FString::Printf(TEXT("升速到位角度 %.2f 过低"), BeforeReleaseAngle));
				AddCheck(AfterAngle < BeforeReleaseAngle * 0.75f, FString::Printf(TEXT("回正降速过慢 %.2f -> %.2f"), BeforeReleaseAngle, AfterAngle));
			}
			if (Elapsed < 0.7f) { return; }
			ACirrovaTestVehicle* RatioVehicle = Harness.GetVehicle(1);
			UCirrovaVehicleComponent* Ratio = RatioVehicle ? RatioVehicle->GetVehicleComponent() : nullptr;
			if (!Ratio) { Fail(TEXT("未找到角度比例测试载具")); return; }
			const TArray<FCirrovaWheelState>& Wheels = Ratio->GetWheelStates();
			if (Wheels.Num() == 4)
			{
				const float LeftAngle = FMath::Abs(Wheels[0].SteeringAngleDegrees);
				const float RightAngle = FMath::Abs(Wheels[1].SteeringAngleDegrees);
				AddMetric(TEXT("angle_ratio_left"), LeftAngle);
				AddMetric(TEXT("angle_ratio_right"), RightAngle);
				AddCheck(LeftAngle > RightAngle * 1.3f, TEXT("角度比例内外轮差未体现"));
			}
			if (Elapsed >= 0.85f && !bFinishedChecks)
			{
				bFinishedChecks = true;
				Complete(TEXT("转向目标/速率/回正/角度比例验证通过"));
			}
		}

	private:
		bool bEarly = false;
		bool bReleased = false;
		bool bFallChecked = false;
		bool bFinishedChecks = false;
		float EarlyAngle = 0.0f;
		float BeforeReleaseAngle = 0.0f;
	};

#pragma endregion

#pragma region T52 逐轮制动与自动手刹

	class FT52BrakeAssistScenario final : public FCirrovaTestScenario
	{
	public:
		FT52BrakeAssistScenario() : FCirrovaTestScenario(TEXT("T52"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup AutoBrake;
			AutoBrake.bEnableAerodynamics = false;
			AutoBrake.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.bEnableAutoHandbrake = true;
				Vehicle.AutoHandbrakeVelocityThresholdMps = 0.5f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -8.0f), AutoBrake);

			FCirrovaTestVehicleSetup BrakeBias;
			BrakeBias.bEnableAerodynamics = false;
			BrakeBias.CustomizeDefinition = [](FCirrovaTestPresetConfig& Definition)
			{
				for (int32 Index = 0; Index < Definition.WheelConfigs.Num(); ++Index)
				{
					Definition.WheelConfigs[Index].Slot.MaxBrakeTorque = Index == 0 ? 4000.0f : 500.0f;
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 8.0f), BrakeBias);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* AutoActor = Harness.GetVehicle(0);
			ACirrovaTestVehicle* BiasActor = Harness.GetVehicle(1);
			UCirrovaVehicleComponent* Auto = AutoActor ? AutoActor->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* Bias = BiasActor ? BiasActor->GetVehicleComponent() : nullptr;
			if (!Auto || !Bias || !BiasActor) { Fail(TEXT("制动辅助测试载具组件丢失")); return; }
			if (!bCheckedAutoRest && Elapsed >= 0.5f)
			{
				bCheckedAutoRest = true;
				bool bAnyAuto = false;
				for (const FCirrovaWheelState& Wheel : Auto->GetWheelStates())
				{
					bAnyAuto |= Wheel.bAutoHandbrakeActive;
				}
				AddCheck(bAnyAuto, TEXT("静止时自动手刹未激活"));
				Auto->SetThrottle(0.3f);
			}
			if (!bCheckedAutoRelease && Elapsed >= 0.8f)
			{
				bCheckedAutoRelease = true;
				bool bAnyAuto = false;
				for (const FCirrovaWheelState& Wheel : Auto->GetWheelStates())
				{
					bAnyAuto |= Wheel.bAutoHandbrakeActive;
				}
				AddCheck(!bAnyAuto, TEXT("踩油门后自动手刹未释放"));
			}

			if (!bBrakeApplied && Elapsed >= 0.8f)
			{
				bBrakeApplied = true;
				SetHeldVelocity(BiasActor, FVector::ForwardVector, 15.0f);
				Bias->SetBrake(1.0f);
			}
			if (Elapsed >= 1.0f && !bBiasChecked)
			{
				bBiasChecked = true;
				const TArray<FCirrovaWheelState>& Wheels = Bias->GetWheelStates();
				if (Wheels.Num() == 4)
				{
					AddMetric(TEXT("w0_brake_capacity"), Wheels[0].BrakeTorqueCapacity);
					AddMetric(TEXT("w1_brake_capacity"), Wheels[1].BrakeTorqueCapacity);
					AddCheck(Wheels[0].BrakeTorqueCapacity > Wheels[1].BrakeTorqueCapacity * 2.0f,
						TEXT("逐轮制动容量覆盖未生效"));
				}
			}
			if (Elapsed < 1.6f) { return; }
			AddCheck(LatestSpeedMps(Harness, 0) > 0.3f, TEXT("自动手刹释放后未移动"));
			Complete(TEXT("自动手刹/逐轮制动配置验证通过"));
		}

	private:
		bool bCheckedAutoRest = false;
		bool bCheckedAutoRelease = false;
		bool bBrakeApplied = false;
		bool bBiasChecked = false;
	};

#pragma endregion

#pragma region T53 轴向/反转/最大转速

	class FT53WheelAxisScenario final : public FCirrovaTestScenario
	{
	public:
		FT53WheelAxisScenario() : FCirrovaTestScenario(TEXT("T53"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup AxisY;
			AxisY.bEnableAerodynamics = false;
			AxisY.CustomizeDefinition = [](FCirrovaTestPresetConfig& Definition)
			{
				for (FCirrovaWheelConfig& Config : Definition.WheelConfigs)
				{
					Config.Slot.bOverrideWheelBasis = true;
					Config.Slot.WheelUpLocal = FVector(0.0f, 0.0f, 1.0f);
					Config.Slot.WheelForwardLocal = FVector(0.0f, 1.0f, 0.0f);
					Config.Slot.SteeringAxisLocal = FVector(0.0f, 0.0f, 1.0f);
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -16.0f), AxisY);
			if (ACirrovaTestVehicle* AxisVehicle = Harness.GetVehicle(0))
			{
				AxisVehicle->SetInputs(0.3f, 0.0f, 0.0f, 1);
			}

			FCirrovaTestVehicleSetup Reversed;
			Reversed.bEnableAerodynamics = false;
			Reversed.CustomizeDefinition = [](FCirrovaTestPresetConfig& Definition)
			{
				Definition.WheelConfigs[0].Slot.bReverseDirection = true;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -8.0f), Reversed);

			FCirrovaTestVehicleSetup Capped;
			Capped.bEnableAerodynamics = false;
			Capped.CustomizeDefinition = [](FCirrovaTestPresetConfig& Definition)
			{
				for (FCirrovaWheelConfig& Config : Definition.WheelConfigs)
				{
					Config.Tire.MaxRotationVelocityRadPerSec = 5.0f;
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 0.0f), Capped);
			if (ACirrovaTestVehicle* CappedActor = Harness.GetVehicle(2))
			{
				CappedActor->SetInputs(1.0f, 0.0f, 0.0f, 1);
			}

			FCirrovaTestVehicleSetup Unlimited;
			Unlimited.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 8.0f), Unlimited);
			if (ACirrovaTestVehicle* UnlimitedActor = Harness.GetVehicle(3))
			{
				UnlimitedActor->SetInputs(1.0f, 0.0f, 0.0f, 1);
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 0.4f) { return; }
			if (!bAxisChecked && Elapsed >= 0.4f)
			{
				bAxisChecked = true;
				ACirrovaTestVehicle* AxisVehicle = Harness.GetVehicle(0);
				UCirrovaVehicleComponent* Axis = AxisVehicle ? AxisVehicle->GetVehicleComponent() : nullptr;
				if (!Axis) { AddFailure(TEXT("Y 轴车轮测试载具组件丢失")); }
				else if (Axis->GetWheelStates().Num() == 4)
				{
					const FVector Longitudinal = Axis->GetWheelStates()[0].LongitudinalAxis;
					const FVector ChassisX = Axis->GetOwner()->GetActorForwardVector();
					const FVector ChassisY = Axis->GetOwner()->GetActorRightVector();
					AddMetric(TEXT("axisY_dot"), FVector::DotProduct(Longitudinal, ChassisY));
					AddCheck(FVector::DotProduct(Longitudinal, ChassisY) > 0.9f, TEXT("Y 轴车轮前向未沿底盘 Y"));
					AddCheck(FMath::Abs(FVector::DotProduct(Longitudinal, ChassisX)) < 0.2f, TEXT("Y 轴车轮前向混入底盘 X"));
				}
				ACirrovaTestVehicle* ReversedActor = Harness.GetVehicle(1);
				UCirrovaVehicleComponent* ReversedVehicle = ReversedActor ? ReversedActor->GetVehicleComponent() : nullptr;
				if (!ReversedVehicle) { AddFailure(TEXT("反转车轮测试载具组件丢失")); }
				else if (ReversedVehicle->GetWheelStates().Num() == 4)
				{
					const FVector Forward = ReversedVehicle->GetOwner()->GetActorForwardVector();
					const float Dot0 = FVector::DotProduct(ReversedVehicle->GetWheelStates()[0].LongitudinalAxis, Forward);
					const float Dot1 = FVector::DotProduct(ReversedVehicle->GetWheelStates()[1].LongitudinalAxis, Forward);
					AddCheck(Dot0 < -0.9f && Dot1 > 0.9f, TEXT("反转方向未翻转纵向轴"));
				}
			}
			if (Elapsed < 1.3f) { return; }
			ACirrovaTestVehicle* CappedActor = Harness.GetVehicle(2);
			ACirrovaTestVehicle* UnlimitedActor = Harness.GetVehicle(3);
			UCirrovaVehicleComponent* CappedVehicle = CappedActor ? CappedActor->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* UnlimitedVehicle = UnlimitedActor ? UnlimitedActor->GetVehicleComponent() : nullptr;
			if (!CappedVehicle || !UnlimitedVehicle) { Fail(TEXT("车轮轴测试载具组件丢失")); return; }
			float MaxCappedOmega = 0.0f;
			for (const FCirrovaWheelState& Wheel : CappedVehicle->GetWheelStates())
			{
				MaxCappedOmega = FMath::Max(MaxCappedOmega, FMath::Abs(Wheel.Omega));
			}
			float MaxUnlimitedOmega = 0.0f;
			for (const FCirrovaWheelState& Wheel : UnlimitedVehicle->GetWheelStates())
			{
				MaxUnlimitedOmega = FMath::Max(MaxUnlimitedOmega, FMath::Abs(Wheel.Omega));
			}
			AddMetric(TEXT("capped_max_omega"), MaxCappedOmega);
			AddMetric(TEXT("unlimited_max_omega"), MaxUnlimitedOmega);
			AddCheck(MaxCappedOmega > 4.0f && MaxCappedOmega <= 5.3f,
				FString::Printf(TEXT("车轮最大角速度钳制不符：%.2f"), MaxCappedOmega));
			AddCheck(MaxUnlimitedOmega > 6.0f, FString::Printf(TEXT("未配置上限时未自由加速：%.2f"), MaxUnlimitedOmega));
			Complete(TEXT("轴向交换/反转方向/最大角速度钳制通过"));
		}

	private:
		bool bAxisChecked = false;
	};

#pragma endregion

#pragma region T54 车轮事件与轮角

	class FT54WheelEventsScenario final : public FCirrovaTestScenario
	{
	public:
		FT54WheelEventsScenario() : FCirrovaTestScenario(TEXT("T54"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground, 0.4f, 0.5f);

			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.EngineMaxTorque = 3000.0f;
				Vehicle.GearRatios = {1.0f};
				Vehicle.MaxBrakeTorque = 3000.0f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 1.5f, 0.0f, -8.0f), Setup);

			ACirrovaTestVehicle* MainVehicle = Harness.GetVehicle(0);
			if (UCirrovaVehicleComponent* Vehicle = MainVehicle ? MainVehicle->GetVehicleComponent() : nullptr)
			{
				Vehicle->OnWheelTouchChangedNative.AddLambda([this](int32, bool)
				{
					++TouchEvents;
				});
				Vehicle->OnWheelSlipStartedNative.AddLambda([this](int32)
				{
					++SlipStartedEvents;
				});
				Vehicle->OnWheelSlipStoppedNative.AddLambda([this](int32)
				{
					++SlipStoppedEvents;
				});
				Vehicle->OnSuspensionBottomedOutNative.AddLambda([this](int32)
				{
					++BottomOutEvents;
				});
				Vehicle->OnWheelLockedChangedNative.AddLambda([this](int32, bool)
				{
					++LockEvents;
				});
				Vehicle->OnVehicleGroundedNative.AddLambda([this](bool bGrounded)
				{
					if (bGrounded) { ++GroundedEvents; }
				});
			}

			FCirrovaTestVehicleSetup GearSetup;
			GearSetup.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 12.0f), GearSetup);
			ACirrovaTestVehicle* GearActor = Harness.GetVehicle(1);
			if (UCirrovaVehicleComponent* GearVehicle = GearActor ? GearActor->GetVehicleComponent() : nullptr)
			{
				GearVehicle->OnGearShiftedNative.AddLambda([this](int32 OldGear, int32 NewGear)
				{
					GearShiftEvents.Add(TPair<int32, int32>(OldGear, NewGear));
				});
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* MainVehicle = Harness.GetVehicle(0);
			ACirrovaTestVehicle* GearActor = Harness.GetVehicle(1);
			UCirrovaVehicleComponent* Vehicle = MainVehicle ? MainVehicle->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* GearVehicle = GearActor ? GearActor->GetVehicleComponent() : nullptr;
			if (!Vehicle || !GearVehicle) { Fail(TEXT("车轮事件测试载具组件丢失")); return; }
			if (!bLaunched && Elapsed >= 1.2f)
			{
				bLaunched = true;
				Vehicle->SetThrottle(1.0f);
				Vehicle->SetGear(1);
			}
			if (!bGearRequested && Elapsed >= 1.0f)
			{
				bGearRequested = true;
				GearVehicle->SetGearInput(2);
			}
			if (!bBraking && Elapsed >= 2.2f)
			{
				bBraking = true;
				Vehicle->SetThrottle(0.0f);
				Vehicle->SetBrake(1.0f);
			}
			if (Elapsed < 2.8f) { return; }
			AddMetric(TEXT("touch_events"), TouchEvents);
			AddMetric(TEXT("slip_started"), SlipStartedEvents);
			AddMetric(TEXT("slip_stopped"), SlipStoppedEvents);
			AddMetric(TEXT("bottom_out"), BottomOutEvents);
			AddMetric(TEXT("lock_events"), LockEvents);
			AddMetric(TEXT("grounded_events"), GroundedEvents);
			AddMetric(TEXT("wheel_angle_rad"), Vehicle->GetWheelStates().IsValidIndex(0) ? Vehicle->GetWheelStates()[0].WheelAngleRad : 0.0f);

			AddCheck(TouchEvents >= 4, FString::Printf(TEXT("落地触地事件不足 %d"), TouchEvents));
			AddCheck(GroundedEvents >= 1, TEXT("未收到接地事件"));
			AddCheck(BottomOutEvents >= 1, TEXT("未收到悬挂触底事件"));
			AddCheck(SlipStartedEvents >= 1, TEXT("未收到打滑开始事件"));
			AddCheck(LockEvents >= 1, TEXT("未收到锁止变化事件"));
			if (Vehicle->GetWheelStates().IsValidIndex(0))
			{
				AddCheck(FMath::Abs(Vehicle->GetWheelStates()[0].WheelAngleRad) > 0.5f, TEXT("轮角未累积"));
			}

			bool bGearEvent = false;
			for (const TPair<int32, int32>& Event : GearShiftEvents)
			{
				if (Event.Key == 1 && Event.Value == 2) { bGearEvent = true; }
			}
			AddMetric(TEXT("gear_shift_events"), GearShiftEvents.Num());
			AddCheck(bGearEvent, TEXT("未收到 1→2 换挡事件"));
			Complete(TEXT("触地/滑移/触底/锁止/换挡事件与轮角累积通过"));
		}

	private:
		bool bLaunched = false;
		bool bGearRequested = false;
		bool bBraking = false;
		int32 TouchEvents = 0;
		int32 SlipStartedEvents = 0;
		int32 SlipStoppedEvents = 0;
		int32 BottomOutEvents = 0;
		int32 LockEvents = 0;
		int32 GroundedEvents = 0;
		TArray<TPair<int32, int32>> GearShiftEvents;
	};

#pragma endregion

#pragma region T55 悬挂力效应

	class FT55SuspensionForceEffectScenario final : public FCirrovaTestScenario
	{
	public:
		FT55SuspensionForceEffectScenario() : FCirrovaTestScenario(TEXT("T55"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup ZeroEffect;
			ZeroEffect.bEnableAerodynamics = false;
			ZeroEffect.CustomizeDefinition = [](FCirrovaTestPresetConfig& Definition)
			{
				for (FCirrovaWheelConfig& Config : Definition.WheelConfigs)
				{
					Config.SuspensionForceEffect = 0.0f;
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -8.0f), ZeroEffect);

			FCirrovaTestVehicleSetup FullEffect;
			FullEffect.bEnableAerodynamics = false;
			FullEffect.CustomizeDefinition = [](FCirrovaTestPresetConfig& Definition)
			{
				for (FCirrovaWheelConfig& Config : Definition.WheelConfigs)
				{
					Config.SuspensionForceEffect = 1.0f;
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 8.0f), FullEffect);
			if (ACirrovaTestVehicle* ZeroActor = Harness.GetVehicle(0))
			{
				ZeroActor->SetInputs(0.8f, 0.0f, 0.0f, 1);
			}
			if (ACirrovaTestVehicle* FullActor = Harness.GetVehicle(1))
			{
				FullActor->SetInputs(0.8f, 0.0f, 0.0f, 1);
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.2f) { return; }
			const float ZeroSpeed = LatestSpeedMps(Harness, 0);
			const float FullSpeed = LatestSpeedMps(Harness, 1);
			ACirrovaTestVehicle* ZeroActor = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* ZeroVehicle = ZeroActor ? ZeroActor->GetVehicleComponent() : nullptr;
			if (!ZeroVehicle) { Fail(TEXT("悬挂力效应测试载具组件丢失")); return; }
			float MeanLoad = 0.0f;
			for (const FCirrovaWheelState& Wheel : ZeroVehicle->GetWheelStates()) { MeanLoad += Wheel.NormalLoad; }
			MeanLoad /= FMath::Max(ZeroVehicle->GetWheelStates().Num(), 1);
			AddMetric(TEXT("zero_effect_speed"), ZeroSpeed);
			AddMetric(TEXT("full_effect_speed"), FullSpeed);
			AddMetric(TEXT("zero_effect_mean_load"), MeanLoad);
			AddCheck(ZeroSpeed < 0.1f, FString::Printf(TEXT("SuspensionForceEffect=0 仍有抓地 %.3f"), ZeroSpeed));
			AddCheck(FullSpeed > 1.0f, FString::Printf(TEXT("SuspensionForceEffect=1 驱动不足 %.3f"), FullSpeed));
			AddCheck(MeanLoad > 2000.0f, FString::Printf(TEXT("法向载荷输出应保持物理值 %.0f"), MeanLoad));
			Complete(TEXT("悬挂力效应仅缩放轮胎有效法向载荷验证通过"));
		}
	};

#pragma endregion

#pragma region T56 视觉碰撞抑制

	class FT56VisualSuppressionScenario final : public FCirrovaTestScenario
	{
	public:
		FT56VisualSuppressionScenario() : FCirrovaTestScenario(TEXT("T56"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!TestVehicle || !Component) { Fail(TEXT("视觉碰撞测试载具组件丢失")); return; }

			VisualBox = NewObject<UBoxComponent>(TestVehicle, TEXT("CirrovaVisualWheel0"));
			VisualBox->SetupAttachment(TestVehicle->GetRootComponent());
			VisualBox->SetMobility(EComponentMobility::Movable);
			VisualBox->SetBoxExtent(FVector(10.0f, 10.0f, 10.0f));
			VisualBox->SetRelativeLocation(FVector(140.0f, -80.0f, -35.0f));
			VisualBox->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
			VisualBox->SetCollisionResponseToAllChannels(ECR_Block);
			VisualBox->RegisterComponent();

			OriginalMode = VisualBox->GetCollisionEnabled();
			ApplyBinding(Component);
		}

		void ApplyBinding(UCirrovaVehicleComponent* Component)
		{
			FCirrovaCollisionBinding Binding;
			Binding.SceneTarget = VisualBox;
			Component->SetCollisionBindings({ Binding });
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Component || !VisualBox) { return; }

			if (!bCheckedSuppress && Elapsed >= 0.3f)
			{
				bCheckedSuppress = true;
				AddCheck(VisualBox->GetCollisionEnabled() == ECollisionEnabled::QueryOnly,
					FString::Printf(TEXT("抑制后碰撞模式 %d"), static_cast<int32>(VisualBox->GetCollisionEnabled())));
				AddCheck(VisualBox->GetCollisionResponseToChannel(ECC_Visibility) == ECR_Ignore,
					TEXT("抑制后响应未忽略"));
				AddCheck(Harness.GetActiveWheelConstraintCount() == 4, TEXT("碰撞抑制影响轮胎约束数量"));

				// 外部恢复碰撞后，下一帧应被重放抑制。
				VisualBox->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
				VisualBox->SetCollisionResponseToAllChannels(ECR_Block);
			}
			if (!bCheckedReplay && Elapsed >= 0.6f)
			{
				bCheckedReplay = true;
				AddCheck(VisualBox->GetCollisionEnabled() == ECollisionEnabled::QueryOnly, TEXT("外部恢复后未重放抑制"));
				AddCheck(VisualBox->GetCollisionResponseToChannel(ECC_Visibility) == ECR_Ignore, TEXT("外部恢复响应后未重放抑制"));

				// 移除绑定应恢复原始碰撞状态。
				Component->ClearCollisionBindings();
				AddCheck(VisualBox->GetCollisionEnabled() == OriginalMode, TEXT("移除绑定后未恢复原碰撞模式"));
				AddCheck(VisualBox->GetCollisionResponseToChannel(ECC_Visibility) == ECR_Block, TEXT("移除绑定后未恢复原响应"));
				Complete(TEXT("视觉碰撞抑制/外部恢复重放/绑定移除恢复通过"));
			}
		}

	private:
		UBoxComponent* VisualBox = nullptr;
		ECollisionEnabled::Type OriginalMode = ECollisionEnabled::QueryAndPhysics;
		bool bCheckedSuppress = false;
		bool bCheckedReplay = false;
	};

#pragma endregion

#pragma region T57 拓扑通用性与校验

	class FT57TopologyScenario final : public FCirrovaTestScenario
	{
	public:
		FT57TopologyScenario() : FCirrovaTestScenario(TEXT("T57"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup TwoWheel;
			TwoWheel.bEnableAerodynamics = false;
			TwoWheel.WheelConfigs.SetNum(2);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				TwoWheel.WheelConfigs[Index].StableId = Index;
				TwoWheel.WheelConfigs[Index].bSteerable = true;
			}
			TwoWheel.WheelConfigs[0].MountLocation = FVector(140.0f, 0.0f, 0.0f);
			TwoWheel.WheelConfigs[1].MountLocation = FVector(-140.0f, 0.0f, 0.0f);
			TwoWheel.DriveLayout = ECirrovaDriveLayout::AWD;
			TwoWheel.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.EngineMaxTorque = 1200.0f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -12.0f), TwoWheel);
			if (ACirrovaTestVehicle* TwoWheelActor = Harness.GetVehicle(0))
			{
				TwoWheelActor->SetInputs(0.8f, 0.0f, 0.0f, 1);
			}

			FCirrovaTestVehicleSetup SixWheel;
			SixWheel.bEnableAerodynamics = false;
			SixWheel.WheelConfigs.SetNum(6);
			for (int32 Index = 0; Index < 6; ++Index)
			{
				const int32 Axle = Index / 2;
				const float X = 150.0f - Axle * 150.0f;
				const float Y = (Index % 2 == 0) ? -80.0f : 80.0f;
				SixWheel.WheelConfigs[Index].StableId = Index;
				SixWheel.WheelConfigs[Index].bSteerable = Index < 2;
				SixWheel.WheelConfigs[Index].MountLocation = FVector(X, Y, 0.0f);
				SixWheel.WheelConfigs[Index].AxleIndex = Axle;
			}
			SixWheel.Axles.SetNum(3);
			for (int32 Axle = 0; Axle < 3; ++Axle)
			{
				SixWheel.Axles[Axle].bDriven = true;
				SixWheel.Axles[Axle].bUseDifferential = true;
				SixWheel.Axles[Axle].DifferentialMaxTorque = 0.0f;
				SixWheel.Axles[Axle].TorqueWeight = 1.0f;
			}
			SixWheel.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.EngineMaxTorque = 1200.0f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 0.0f), SixWheel);
			if (ACirrovaTestVehicle* SixWheelActor = Harness.GetVehicle(1))
			{
				SixWheelActor->SetInputs(0.8f, 0.0f, 0.0f, 1);
			}

			FCirrovaTestVehicleSetup Base;
			Base.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 12.0f), Base);
			if (ACirrovaTestVehicle* BaseActor = Harness.GetVehicle(2))
			{
				BaseActor->SetInputs(0.6f, 0.0f, 0.0f, 1);
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			UCirrovaVehicleComponent* Base = Harness.GetVehicle(2) ? Harness.GetVehicle(2)->GetVehicleComponent() : nullptr;
			if (!bValidated && Elapsed >= 0.6f && Base)
			{
				bValidated = true;
				const int32 BeforeWheels = Base->GetWheelStates().Num();
				const TArray<FCirrovaWheelConfig> OriginalWheels = Base->GetActiveWheelConfigs();
				const TArray<FCirrovaAxleConfig> OriginalAxles = Base->GetActiveAxles();
				const ECirrovaDriveLayout OriginalLayout = Base->GetActiveDriveLayout();
				if (OriginalWheels.Num() < 3)
				{
					AddFailure(TEXT("拓扑测试缺少生效车轮配置"));
				}
				else
				{
					FCirrovaTestPresetConfig Roles;
					Roles.WheelConfigs = OriginalWheels;
					Roles.Axles = OriginalAxles;
					Roles.DriveLayout = OriginalLayout;
					FillDefaultTestPresetRoles(Roles);
					auto ExpectRejected = [&](const TCHAR* Label, TFunctionRef<void(TArray<FCirrovaWheelConfig>&)> Mutate)
					{
						TArray<FCirrovaWheelConfig> Mutated = OriginalWheels;
						Mutate(Mutated);
						FString RebuildError;
						const bool bRebuilt = ApplyTestPresetWithModuleGraph(*Base, Mutated, OriginalAxles, OriginalLayout,
							Roles.RoleDeclarations, Roles.RoleProviderBindings, &RebuildError);
						AddCheck(!bRebuilt, FString::Printf(TEXT("%s 未被拒绝"), Label));
						ApplyTestPresetWithModuleGraph(*Base, OriginalWheels, OriginalAxles, OriginalLayout,
							Roles.RoleDeclarations, Roles.RoleProviderBindings);
					};
					ExpectRejected(TEXT("非法半径配置"),
						[](TArray<FCirrovaWheelConfig>& Wheels) { Wheels[0].Radius = -1.0f; });
					ExpectRejected(TEXT("重复 StableId"),
						[](TArray<FCirrovaWheelConfig>& Wheels)
						{
							Wheels[0].StableId = 7;
							Wheels[1].StableId = 7;
						});
					ExpectRejected(TEXT("非法轴索引"),
						[](TArray<FCirrovaWheelConfig>& Wheels) { Wheels[2].AxleIndex = 5; });
				}
				AddCheck(Base->GetWheelStates().Num() == BeforeWheels, TEXT("失败重建改变了轮数"));
			}
			if (Elapsed < 1.3f) { return; }
			ACirrovaTestVehicle* TwoWheelActor = Harness.GetVehicle(0);
			ACirrovaTestVehicle* SixWheelActor = Harness.GetVehicle(1);
			UCirrovaVehicleComponent* TwoWheel = TwoWheelActor ? TwoWheelActor->GetVehicleComponent() : nullptr;
			UCirrovaVehicleComponent* SixWheel = SixWheelActor ? SixWheelActor->GetVehicleComponent() : nullptr;
			if (!TwoWheel || !SixWheel) { Fail(TEXT("拓扑测试载具组件丢失")); return; }
			AddMetric(TEXT("two_wheel_count"), TwoWheel->GetWheelStates().Num());
			AddMetric(TEXT("six_wheel_count"), SixWheel->GetWheelStates().Num());
			AddMetric(TEXT("two_wheel_speed"), LatestSpeedMps(Harness, 0));
			AddMetric(TEXT("six_wheel_speed"), LatestSpeedMps(Harness, 1));
			AddCheck(TwoWheel->GetWheelStates().Num() == 2, TEXT("两轮拓扑轮数错误"));
			AddCheck(SixWheel->GetWheelStates().Num() == 6, TEXT("六轮三轴拓扑轮数错误"));
			AddCheck(LatestSpeedMps(Harness, 0) > 0.5f, FString::Printf(TEXT("两轮载具未驱动 %.3f"), LatestSpeedMps(Harness, 0)));
			AddCheck(LatestSpeedMps(Harness, 1) > 0.5f, FString::Printf(TEXT("六轮载具未驱动 %.3f"), LatestSpeedMps(Harness, 1)));
			Complete(TEXT("两轮/六轮三轴通用构建与非法配置回滚通过"));
		}

	private:
		bool bValidated = false;
	};

#pragma endregion

#pragma region T60 气动扩展

	class FT60AerodynamicsScenario final : public FCirrovaTestScenario
	{
	public:
		FT60AerodynamicsScenario() : FCirrovaTestScenario(TEXT("T60"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const float LocalVelocity[3] = { 10.0f, 0.0f, 0.0f };
			const CirrovaEngine::FChassisDragResult BaseDrag = CirrovaEngine::ComputeChassisDragLocal(
				LocalVelocity, 1.225f, 0.35f, 2.2f, 1.0f, 1.0f, 1.0f);
			AddCheck(BaseDrag.bApplied && BaseDrag.LocalForceN[0] < -10.0f, TEXT("底盘阻力基准未施加"));
			const CirrovaEngine::FChassisDragResult HalfX = CirrovaEngine::ComputeChassisDragLocal(
				LocalVelocity, 1.225f, 0.35f, 2.2f, 0.5f, 1.0f, 1.0f);
			AddCheck(FMath::IsNearlyEqual(HalfX.LocalForceN[0], BaseDrag.LocalForceN[0] * 0.5f, 1.0f), TEXT("X 轴倍率未缩放阻力"));
			const CirrovaEngine::FChassisDragResult ZeroDrag = CirrovaEngine::ComputeChassisDragLocal(
				LocalVelocity, 1.225f, 0.35f, 2.2f, 1.0f, 1.0f, 15.0f);
			AddCheck(!ZeroDrag.bApplied, TEXT("低于最低速度仍施加阻力"));

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 400.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = true;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 6.0f, 0.0f, -10.0f), Setup);

			FCirrovaTestVehicleSetup Damped = Setup;
			Damped.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.bEnableAerodynamics = true;
				Vehicle.AeroAngularDamping = 20000.0f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 6.0f, 0.0f, 10.0f), Damped);

			for (int32 Index = 0; Index < 2; ++Index)
			{
				ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index);
				if (UPrimitiveComponent* Chassis = Vehicle ? Vehicle->GetChassis() : nullptr)
				{
					Chassis->SetPhysicsLinearVelocity(FVector(0.0f, 0.0f, 0.0f));
					Chassis->SetPhysicsAngularVelocityInDegrees(FVector(0.0f, 0.0f, 200.0f));
				}
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 0.5f) { return; }
			ACirrovaTestVehicle* BaseVehicle = Harness.GetVehicle(0);
			ACirrovaTestVehicle* DampedVehicle = Harness.GetVehicle(1);
			UPrimitiveComponent* BaseChassis = BaseVehicle ? BaseVehicle->GetChassis() : nullptr;
			UPrimitiveComponent* DampedChassis = DampedVehicle ? DampedVehicle->GetChassis() : nullptr;
			if (!BaseChassis || !DampedChassis) { Fail(TEXT("气动测试底盘缺失")); return; }
			const float BaseAngular = static_cast<float>(BaseChassis->GetPhysicsAngularVelocityInDegrees().Size());
			const float DampedAngular = static_cast<float>(DampedChassis->GetPhysicsAngularVelocityInDegrees().Size());
			AddMetric(TEXT("base_angular"), BaseAngular);
			AddMetric(TEXT("damped_angular"), DampedAngular);
			AddCheck(DampedAngular < BaseAngular * 0.6f, FString::Printf(TEXT("气动角阻尼未衰减角速度 %.1f / %.1f"), DampedAngular, BaseAngular));
			Complete(TEXT("底盘气动轴倍率/最低速度/角阻尼验证通过"));
		}
	};

#pragma endregion

#pragma region T63 动态拓扑重建

	class FT63RebuildScenario final : public FCirrovaTestScenario
	{
	public:
		FT63RebuildScenario() : FCirrovaTestScenario(TEXT("T63"), 20.0f) {}

	protected:
		enum class EPhase : uint8
		{
			WaitInitial,
			WaitDisabled,
			WaitReenableDelay,
			WaitReenabled,
			WaitInvalidStable,
			WaitLimit,
			WaitFinalSpeed
		};

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			ACirrovaTestVehicle* TestVehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 0.0f), Setup);
			if (!TestVehicle)
			{
				Fail(TEXT("测试载具创建失败"));
				return;
			}
			TestVehicle->SetInputs(0.6f, 0.0f, 0.0f, 1);
			UCirrovaVehicleComponent* Vehicle = TestVehicle->GetVehicleComponent();
			if (!Vehicle)
			{
				Fail(TEXT("载具组件不存在"));
				return;
			}
			Vehicle->OnWheelRemovedNative.AddLambda([this](int32, int64) { ++RemovedEvents; });
			Vehicle->OnWheelAddedNative.AddLambda([this](int32, int64) { ++AddedEvents; });
			Phase = EPhase::WaitInitial;
			PhaseStartTime = 0.0f;
			NextActionTime = 0.0f;
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle) { return; }

			switch (Phase)
			{
			case EPhase::WaitInitial:
			{
				const TArray<FCirrovaWheelState>& Wheels = Vehicle->GetWheelStates();
				if (Elapsed >= 0.8f && Wheels.Num() == 4 && FMath::Abs(Wheels[0].WheelAngleRad) > 0.05f)
				{
					PreAngle = Wheels[0].WheelAngleRad;
					AddCheck(Vehicle->SetWheelEnabled(1, false), TEXT("禁用轮失败"));
					PhaseStartTime = Elapsed;
					Phase = EPhase::WaitDisabled;
				}
				else if (Elapsed - PhaseStartTime > 3.0f)
				{
					Fail(TEXT("等待初始轮状态/轮角就绪超时"));
				}
				return;
			}
			case EPhase::WaitDisabled:
			{
				const TArray<FCirrovaWheelState>& Wheels = Vehicle->GetWheelStates();
				if (Wheels.Num() == 3 && RemovedEvents >= 1)
				{
					AddMetric(TEXT("removed_events"), RemovedEvents);
					NextActionTime = Elapsed + 0.15f;
					Phase = EPhase::WaitReenableDelay;
					return;
				}
				if (Elapsed - PhaseStartTime > 2.0f)
				{
					AddMetric(TEXT("removed_events"), RemovedEvents);
					Fail(FString::Printf(TEXT("等待禁用轮拓扑/移除事件就绪超时（轮数 %d，事件 %d）"),
						Wheels.Num(), RemovedEvents));
				}
				return;
			}
			case EPhase::WaitReenableDelay:
			{
				if (Elapsed < NextActionTime) { return; }
				const TArray<FCirrovaWheelState>& Wheels = Vehicle->GetWheelStates();
				const float CarriedAngle = Wheels.IsValidIndex(0) ? Wheels[0].WheelAngleRad : 0.0f;
				AddMetric(TEXT("carried_angle"), CarriedAngle);
				AddCheck(Wheels.IsValidIndex(0)
					&& FMath::Abs(CarriedAngle) > FMath::Abs(PreAngle) * 0.5f,
					TEXT("重建后保留轮角被重置"));
				AddCheck(Vehicle->SetWheelEnabled(1, true), TEXT("重新启用轮失败"));
				PhaseStartTime = Elapsed;
				Phase = EPhase::WaitReenabled;
				return;
			}
			case EPhase::WaitReenabled:
			{
				const TArray<FCirrovaWheelState>& Wheels = Vehicle->GetWheelStates();
				if (Wheels.Num() == 4 && AddedEvents >= 1)
				{
					const TArray<FCirrovaWheelConfig>& ActiveConfigs = Vehicle->GetActiveWheelConfigs();
					if (ActiveConfigs.IsValidIndex(0))
					{
						FString Error;
						TArray<FCirrovaPartSnapshot> BadParts;
						for (int32 Index = 0; Index < ActiveConfigs.Num(); ++Index)
						{
							FCirrovaPartSnapshot& Part = BadParts.AddDefaulted_GetRef();
							Part.StableId = 10 + Index;
							Part.bIsWheel = true;
							Part.Wheel = ActiveConfigs[Index];
							Part.MountLocation = ActiveConfigs[Index].MountLocation;
						}
						BadParts[0].Wheel.Radius = 0.0f;
						AddCheck(!Vehicle->TryApplyParts(BadParts, Error), TEXT("非法候选重建未被拒绝"));
					}
					else
					{
						AddFailure(TEXT("缺少车轮配置"));
					}
					NextActionTime = Elapsed + 0.25f;
					Phase = EPhase::WaitInvalidStable;
					return;
				}
				if (Elapsed - PhaseStartTime > 2.0f)
				{
					Fail(FString::Printf(TEXT("等待重新启用拓扑/添加事件就绪超时（轮数 %d，事件 %d）"),
						Wheels.Num(), AddedEvents));
				}
				return;
			}
			case EPhase::WaitInvalidStable:
			{
				if (Elapsed < NextActionTime) { return; }
				AddCheck(Vehicle->GetWheelStates().Num() == 4, TEXT("非法候选改变了当前拓扑"));
				FString Error;
				const bool bLimitOk = Vehicle->TrySetWheelSpeedLimit(0, 2.0f, Error);
				AddCheck(bLimitOk, FString::Printf(TEXT("轮限速更新失败：%s"), *Error));
				PhaseStartTime = Elapsed;
				Phase = bLimitOk ? EPhase::WaitLimit : EPhase::WaitFinalSpeed;
				return;
			}
			case EPhase::WaitLimit:
			{
				const float ElapsedSinceStart = Elapsed - PhaseStartTime;
				const TArray<FCirrovaWheelState>& Wheels = Vehicle->GetWheelStates();
				const float Omega0 = Wheels.IsValidIndex(0) ? FMath::Abs(Wheels[0].Omega) : 0.0f;
				if (ElapsedSinceStart >= 0.05f && Omega0 <= 2.5f)
				{
					PhaseStartTime = Elapsed;
					Phase = EPhase::WaitFinalSpeed;
					return;
				}
				if (ElapsedSinceStart > 2.0f)
				{
					AddCheck(Omega0 <= 2.5f, FString::Printf(TEXT("轮限速未生效 %.2f"), Omega0));
					PhaseStartTime = Elapsed;
					Phase = EPhase::WaitFinalSpeed;
				}
				return;
			}
			case EPhase::WaitFinalSpeed:
			{
				const float Speed = LatestSpeedMps(Harness, 0);
				const bool bTimedOut = Elapsed - PhaseStartTime > 3.0f;
				if (Speed > 0.5f || bTimedOut)
				{
					AddMetric(TEXT("final_speed"), Speed);
					AddCheck(Speed > 0.5f, TEXT("多次重建后载具停止行驶"));
					Complete(TEXT("动态拓扑重建：禁用/启用、状态延续、非法回滚、限速补丁通过"));
				}
				return;
			}
			}
		}

	private:
		EPhase Phase = EPhase::WaitInitial;
		float PhaseStartTime = 0.0f;
		float NextActionTime = 0.0f;
		float PreAngle = 0.0f;
		int32 RemovedEvents = 0;
		int32 AddedEvents = 0;
	};

#pragma endregion

#pragma region T65 部件快照

	class FT65PartsScenario final : public FCirrovaTestScenario
	{
	public:
		FT65PartsScenario() : FCirrovaTestScenario(TEXT("T65"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			InitialTransform = Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 0.0f);
			Harness.SpawnVehicle(InitialTransform, Setup);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle) { Fail(TEXT("部件快照测试载具组件丢失")); return; }

			if (!bSetup && Elapsed >= 0.3f)
			{
				bSetup = true;
				FString Error;
				const TArray<FCirrovaWheelConfig>& ActiveConfigs = Vehicle->GetActiveWheelConfigs();
				for (int32 Index = 0; Index < 4 && ActiveConfigs.IsValidIndex(Index); ++Index)
				{
					FCirrovaPartSnapshot& Part = SavedParts.AddDefaulted_GetRef();
					Part.StableId = 10 + Index;
					Part.bIsWheel = true;
					Part.Wheel = ActiveConfigs[Index];
					Part.Wheel.StableId = 10 + Index;
					Part.MountLocation = Part.Wheel.MountLocation;
				}
				const bool bApplied = Vehicle->TryApplyParts(SavedParts, Error);
				AddCheck(bApplied, FString::Printf(TEXT("应用部件快照失败：%s"), *Error));
				if (bApplied)
				{
					AddCheck(Vehicle->GetWheelStates().Num() == 4, TEXT("应用 4 部件后轮数不为 4"));
					Vehicle->SetThrottle(0.6f);
				}
			}
			if (!bCleared && Elapsed >= 0.9f)
			{
				bCleared = true;
				FString Error;
				AddCheck(Vehicle->TryApplyParts({}, Error), TEXT("空快照清空失败"));
				AddCheck(Vehicle->GetWheelStates().Num() == 0, TEXT("清空后轮数应为 0"));
				AddCheck(!Vehicle->GetVehicleTelemetry().bValid, TEXT("解体后遥测应无效"));
				if (TestVehicle) { TestVehicle->ZeroMotion(); }
			}
			if (!bReadded && Elapsed >= 1.1f)
			{
				bReadded = true;
				Vehicle->TeleportVehicle(InitialTransform, false);
				if (TestVehicle) { TestVehicle->ZeroMotion(); }
				FString Error;
				const bool bApplied = Vehicle->TryApplyParts(SavedParts, Error);
				AddCheck(bApplied, FString::Printf(TEXT("重新应用部件失败：%s"), *Error));
				if (bApplied)
				{
					AddCheck(Vehicle->GetWheelStates().Num() == 4, TEXT("重组后轮数不为 4"));
					Vehicle->SetThrottle(0.6f);
				}
			}
			if (Elapsed < 2.0f) { return; }
			AddMetric(TEXT("final_wheels"), Vehicle->GetWheelStates().Num());
			AddCheck(LatestSpeedMps(Harness, 0) > 0.5f, TEXT("重组后未正常行驶"));
			Complete(TEXT("部件快照：空快照幂等/应用/解体/重组通过"));
		}

	private:
		TArray<FCirrovaPartSnapshot> SavedParts;
		FTransform InitialTransform = FTransform::Identity;
		bool bSetup = false;
		bool bCleared = false;
		bool bReadded = false;
	};

#pragma endregion

#pragma region T66/T71 视觉基准与动画

	class FT71VisualAnimationScenario final : public FCirrovaTestScenario
	{
	public:
		FT71VisualAnimationScenario() : FCirrovaTestScenario(TEXT("T71"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.SteeringRiseRateDegPerSec = 360.0f;
				Vehicle.SteeringFallRateDegPerSec = 360.0f;
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!TestVehicle || !Component) { Fail(TEXT("视觉动画测试载具组件丢失")); return; }

			VisualBox = NewObject<UBoxComponent>(TestVehicle, TEXT("CirrovaVisualWheel0"));
			VisualBox->SetupAttachment(TestVehicle->GetRootComponent());
			VisualBox->SetMobility(EComponentMobility::Movable);
			VisualBox->SetBoxExtent(FVector(8.0f, 8.0f, 8.0f));
			VisualBox->SetRelativeLocation(FVector(140.0f, -80.0f, -35.0f));
			VisualBox->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
			VisualBox->RegisterComponent();
			RestRelative = VisualBox->GetRelativeTransform();

			FCirrovaCollisionBinding CollisionBinding;
			CollisionBinding.SceneTarget = VisualBox;
			Component->SetCollisionBindings({ CollisionBinding });
			const FCirrovaPresentationBinding Binding = CirrovaPresentation::MakeWheelTireBinding(
				FName(TEXT("FrontLeft")), VisualBox);
			Component->SetPresentationBindings({ Binding });
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Component || !VisualBox) { return; }

			if (!bDriveStarted && Elapsed >= 0.3f)
			{
				bDriveStarted = true;
				Component->SetThrottle(0.8f);
				Component->SetSteering(0.5f);
			}
			if (!bRotationChecked && Elapsed >= 1.0f)
			{
				bRotationChecked = true;
				const FQuat Delta = RestRelative.GetRotation().Inverse() * VisualBox->GetRelativeTransform().GetRotation();
				AddMetric(TEXT("visual_angle_deg"), FMath::RadiansToDegrees(Delta.GetAngle()));
				AddCheck(Delta.GetAngle() > 0.05f, TEXT("视觉组件旋转未随轮/转向更新"));

				// 重建两次不漂移：静止基准保持。
				Component->SetThrottle(0.0f);
				Component->SetSteering(0.0f);
				Component->SetBrake(1.0f);
			}
			if (!bRebuild1 && Elapsed >= 1.4f)
			{
				bRebuild1 = true;
				if (TestVehicle) { TestVehicle->ZeroMotion(); }
				FString Error;
				const bool bRebuilt = Component->TryRebuildTopology(Error);
				AddCheck(bRebuilt, FString::Printf(TEXT("视觉重建失败：%s"), *Error));
			}
			if (!bRebuild2 && Elapsed >= 1.6f)
			{
				bRebuild2 = true;
				FString Error;
				const bool bRebuilt = Component->TryRebuildTopology(Error);
				AddCheck(bRebuilt, FString::Printf(TEXT("第二次视觉重建失败：%s"), *Error));
				Component->SetSteering(0.0f);
				Component->SetThrottle(0.0f);
				Component->SetBrake(0.0f);
				// 禁用动画后视觉组件保持不动。
				Component->bDisableAnimation = true;
				FrozenTransform = VisualBox->GetRelativeTransform();
				Component->SetSteering(1.0f);
			}
			if (!bDisabledChecked && Elapsed >= 1.9f)
			{
				bDisabledChecked = true;
				const FVector LocNow = VisualBox->GetRelativeTransform().GetLocation();
				AddCheck(FVector::Dist(LocNow, FrozenTransform.GetLocation()) < 0.05f && FMath::IsNearlyEqual(VisualBox->GetRelativeLocation().Z, FrozenTransform.GetLocation().Z, 0.5f),
					TEXT("禁用动画后视觉组件仍变化"));

				// 离地伸张：传送抬升后悬挂应伸张到最大行程。
				Component->bDisableAnimation = false;
				Component->SetSteering(0.0f);
				if (TestVehicle) { TestVehicle->ZeroMotion(); }
				FTransform Lift = TestVehicle ? TestVehicle->GetActorTransform() : FTransform::Identity;
				Lift.AddToTranslation(FVector(0.0f, 0.0f, 400.0f));
				Component->TeleportVehicle(Lift, false);
			}
			if (!bAirborneChecked && Elapsed >= 2.4f)
			{
				bAirborneChecked = true;
				const float RestZ = RestRelative.GetLocation().Z;
				const float AirZ = VisualBox->GetRelativeLocation().Z;
				AddMetric(TEXT("airborne_visual_dz_cm"), AirZ - RestZ);
				AddCheck(AirZ < RestZ - 3.0f, FString::Printf(TEXT("离地视觉未伸张（dz %.1f cm）"), AirZ - RestZ));
				Complete(TEXT("非骨骼动画旋转/禁用/重建不漂移/离地伸张通过"));
			}
		}

	private:
		UBoxComponent* VisualBox = nullptr;
		FTransform RestRelative = FTransform::Identity;
		FTransform FrozenTransform = FTransform::Identity;
		bool bDriveStarted = false;
		bool bRotationChecked = false;
		bool bRebuild1 = false;
		bool bRebuild2 = false;
		bool bDisabledChecked = false;
		bool bAirborneChecked = false;
	};

#pragma endregion

#pragma region T74 点火组件

	class FT74IgnitionScenario final : public FCirrovaTestScenario
	{
	public:
		FT74IgnitionScenario() : FCirrovaTestScenario(TEXT("T74"), 20.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!TestVehicle || !Vehicle) { Fail(TEXT("点火测试载具组件丢失")); return; }

			Ignition = NewObject<UCirrovaIgnitionComponent>(TestVehicle, TEXT("CirrovaIgnition"));
			Ignition->SimulationComponentReference.OverrideComponent = Vehicle;
			Ignition->IgnitionDuration = 0.6f;
			Ignition->RegisterComponent();
			Vehicle->SetThrottle(1.0f);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle || !Ignition) { return; }
			if (!bStarted && Elapsed >= 0.5f)
			{
				bStarted = true;
				AddCheck(!Vehicle->IsControlEnabled(TEXT("Throttle")), TEXT("熄火状态未禁用油门闸门"));
				AddCheck(LatestSpeedMps(Harness, 0) < 0.05f, TEXT("熄火状态车辆仍移动"));
				Ignition->StartIgnition();
				AddCheck(Ignition->IsIgniting(), TEXT("StartIgnition 后未进入点火中"));
				AddCheck(!Vehicle->IsControlEnabled(TEXT("EngineEnabled")), TEXT("点火中未禁用原动机"));
			}
			if (!bRunningChecked && Elapsed >= 0.5f + 0.3f)
			{
				bRunningChecked = true;
				AddCheck(Ignition->IsIgniting(), TEXT("点火中状态异常"));
				AddCheck(LatestSpeedMps(Harness, 0) < 0.05f, TEXT("点火中车辆移动"));
			}
			if (!bRunningChecked2 && Elapsed >= 0.5f + 0.75f)
			{
				bRunningChecked2 = true;
				AddCheck(Ignition->IsRunning(), TEXT("点火时长结束未进入运行中"));
				AddCheck(Vehicle->IsControlEnabled(TEXT("Throttle")), TEXT("运行中油门闸门未放行"));
				AddCheck(Vehicle->IsControlEnabled(TEXT("EngineEnabled")), TEXT("运行中原动机闸门未放行"));
			}
			if (!bShutdownChecked && Elapsed >= 2.4f)
			{
				bShutdownChecked = true;
				const float RunningSpeed = LatestSpeedMps(Harness, 0);
				AddCheck(RunningSpeed > 0.3f, FString::Printf(TEXT("点火后车辆未移动 %.3f"), RunningSpeed));
				Ignition->Shutdown();
				AddCheck(!Ignition->IsRunning(), TEXT("Shutdown 后仍运行"));
				AddCheck(!Vehicle->IsControlEnabled(TEXT("Throttle")), TEXT("熄火后油门闸门未关闭"));
				AddCheck(!Vehicle->IsControlEnabled(TEXT("EngineEnabled")), TEXT("熄火后原动机闸门未关闭"));
				Complete(TEXT("点火状态机/闸门验证通过"));
			}
		}

	private:
		UCirrovaIgnitionComponent* Ignition = nullptr;
		bool bStarted = false;
		bool bRunningChecked = false;
		bool bRunningChecked2 = false;
		bool bShutdownChecked = false;
	};

#pragma endregion

#pragma region T75 Socket

	class FT75SocketScenario final : public FCirrovaTestScenario
	{
	public:
		FT75SocketScenario() : FCirrovaTestScenario(TEXT("T75"), 10.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 50.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			ACirrovaTestVehicle* TestVehicle = Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!TestVehicle || !Vehicle) { Fail(TEXT("Socket 测试载具组件丢失")); return; }

			FCirrovaVehicleSocket Socket;
			Socket.SocketName = TEXT("Hood");
			Socket.RelativeLocation = FVector(100.0f, 0.0f, 40.0f);
			Socket.RelativeRotation = FRotator(0.0f, 90.0f, 0.0f);
			Vehicle->Sockets.Add(Socket);

			AddCheck(Vehicle->HasSocket(TEXT("Hood")), TEXT("显式 Socket 未命中"));
			AddCheck(!Vehicle->HasSocket(TEXT("Missing")), TEXT("未知 Socket 不应命中"));
			FTransform World;
			AddCheck(Vehicle->GetSocketTransform(TEXT("Hood"), World, RTS_World), TEXT("Socket 世界变换查询失败"));
			FTransform Local;
			AddCheck(Vehicle->GetSocketTransform(TEXT("Hood"), Local, RTS_Component), TEXT("Socket 本地变换查询失败"));
			AddCheck(FVector::Dist(Local.GetLocation(), FVector(100.0f, 0.0f, 40.0f)) < 0.01f, TEXT("Socket 本地位置错误"));
			AddCheck(!Vehicle->GetSocketTransform(TEXT("Hood"), World, RTS_ParentBoneSpace), TEXT("不支持的 Socket 空间应返回 false"));
			AddCheck(!Vehicle->GetSocketTransform(TEXT("Missing"), World, RTS_World), TEXT("未知 Socket 变换应返回 false"));
			TArray<FName> Names;
			Vehicle->GetSocketNames(Names);
			AddCheck(Names.Contains(TEXT("Hood")), TEXT("GetSocketNames 缺少显式 Socket"));

			// 世界变换与根组件合成一致。
			const FTransform Root = Vehicle->GetOwner()->GetRootComponent()->GetComponentTransform();
			const FTransform Expected = FTransform(FRotator(0.0f, 90.0f, 0.0f), FVector(100.0f, 0.0f, 40.0f)) * Root;
			AddCheck(World.Equals(Expected, 0.1f), TEXT("Socket 世界变换合成不一致"));
			Complete(TEXT("Socket 列表/变换/未知名称/不支持空间验证通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T76 性能测量

	class FT76PerformanceScenario final : public FCirrovaTestScenario
	{
	public:
		FT76PerformanceScenario() : FCirrovaTestScenario(TEXT("T76"), 20.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			// 纯逻辑：恒定加速度 5 m/s²，0-30 mph(13.4112 m/s) 应约 2.682 s。
			CirrovaEngine::FCirrovaPerformanceMeasure Measure;
			float Speed = 0.0f;
			const float Dt = 0.01f;
			for (int32 Step = 0; Step < 800; ++Step)
			{
				const float NextSpeed = Speed + 5.0f * Dt;
				Measure.Update(Dt, NextSpeed, 0.5f * (Speed + NextSpeed) * Dt);
				Speed = NextSpeed;
			}
			const auto To30 = Measure.GetZeroTo30Mph();
			const auto To60 = Measure.GetZeroTo60Mph();
			const float Expected30 = 13.4112f / 5.0f;
			const float Expected60 = 26.8224f / 5.0f;
			AddMetric(TEXT("pure_0_30"), To30.TimeSeconds);
			AddMetric(TEXT("pure_0_60"), To60.TimeSeconds);
			AddCheck(To30.bComplete && FMath::Abs(To30.TimeSeconds - Expected30) < 0.1f, TEXT("0-30 mph 计时错误"));
			AddCheck(To60.bComplete && FMath::Abs(To60.TimeSeconds - Expected60) < 0.1f, TEXT("0-60 mph 计时错误"));

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 400.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.bMeasurePerformance = true;
				Vehicle.EngineMaxTorque = 3000.0f;
				Vehicle.EngineMaxAngularVelocity = 800.0f;
				Vehicle.GearRatios = {0.8f, 1.0f, 1.2f, 1.5f};
			};
			Setup.ChassisMassKg = 400.0f;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle) { Fail(TEXT("性能测量测试载具组件丢失")); return; }
			if (!bAccelerating && Elapsed >= 0.3f)
			{
				bAccelerating = true;
				Vehicle->SetThrottle(1.0f);
			}
			if (Elapsed < 2.5f) { return; }
			const auto To30Result = Vehicle->GetPerformanceMeasure().GetZeroTo30Mph();
			AddMetric(TEXT("vehicle_0_30_complete"), To30Result.bComplete ? 1.0 : 0.0);
			AddMetric(TEXT("vehicle_0_30_time"), To30Result.TimeSeconds);
			AddMetric(TEXT("vehicle_speed"), LatestSpeedMps(Harness, 0));
			const CirrovaEngine::FCirrovaPerformanceMeasureResult QuarterMile = Vehicle->GetPerformanceMeasure().GetQuarterMile();
			AddMetric(TEXT("vehicle_quarter_mile_m"), QuarterMile.DistanceM);
			AddCheck(FMath::IsFinite(QuarterMile.DistanceM) && QuarterMile.DistanceM > 0.0f, TEXT("性能测量距离非法"));
			AddCheck(To30Result.bComplete && To30Result.TimeSeconds > 0.1f, TEXT("组件性能测量未完成或时间异常"));
			Vehicle->ResetPerformanceMeasure();
			AddCheck(!Vehicle->GetPerformanceMeasure().GetZeroTo30Mph().bComplete, TEXT("性能测量重置失败"));
			Complete(TEXT("性能测量纯逻辑与组件物理 dt 更新通过"));
		}

	private:
		bool bAccelerating = false;
	};

#pragma endregion

#pragma region T78 配置扫描

	class FT78ConfigValidationScenario final : public FCirrovaTestScenario
	{
	public:
		FT78ConfigValidationScenario() : FCirrovaTestScenario(TEXT("T78"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 100.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 0.4f) { return; }
			ACirrovaTestVehicle* TestVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Vehicle = TestVehicle ? TestVehicle->GetVehicleComponent() : nullptr;
			if (!Vehicle) { Fail(TEXT("配置扫描测试载具组件丢失")); return; }
			if (bDone) { return; }
			bDone = true;

			FString Error;
			int32 Rejected = 0;
			const int32 WheelsBefore = Vehicle->GetWheelStates().Num();
			const TArray<FCirrovaWheelConfig> OriginalWheels = Vehicle->GetActiveWheelConfigs();
			const TArray<FCirrovaAxleConfig> OriginalAxles = Vehicle->GetActiveAxles();
			const ECirrovaDriveLayout OriginalLayout = Vehicle->GetActiveDriveLayout();
			FCirrovaTestPresetConfig Roles;
			Roles.WheelConfigs = OriginalWheels;
			Roles.Axles = OriginalAxles;
			Roles.DriveLayout = OriginalLayout;
			FillDefaultTestPresetRoles(Roles);
			const auto ApplyWheels = [&](const TArray<FCirrovaWheelConfig>& Wheels)
			{
				FString ApplyError;
				ApplyTestPresetWithModuleGraph(*Vehicle, Wheels, OriginalAxles, OriginalLayout,
					Roles.RoleDeclarations, Roles.RoleProviderBindings, &ApplyError);
			};
			auto ExpectReject = [&](const TCHAR* Label, TFunctionRef<void()> Mutate, TFunctionRef<void()> Restore)
			{
				Mutate();
				Error.Reset();
				const bool bRejected = !Vehicle->TryRebuildTopology(Error);
				if (bRejected)
				{
					++Rejected;
					AddCheck(!Error.IsEmpty(), FString::Printf(TEXT("%s 拒绝未返回错误信息"), Label));
					AddCheck(Vehicle->GetWheelStates().Num() == WheelsBefore,
						FString::Printf(TEXT("%s 拒绝后改变了旧拓扑（轮数 %d -> %d）"),
							Label, WheelsBefore, Vehicle->GetWheelStates().Num()));
				}
				else { AddFailure(FString::Printf(TEXT("非法配置未被拒绝：%s"), Label)); }
				Restore();
			};
			auto ExpectRejectWheels = [&](const TCHAR* Label, TFunctionRef<void(TArray<FCirrovaWheelConfig>&)> Mutate)
			{
				TArray<FCirrovaWheelConfig> Wheels = OriginalWheels;
				Mutate(Wheels);
				ExpectReject(Label, [&]() { ApplyWheels(Wheels); }, [&]() { ApplyWheels(OriginalWheels); });
			};

			const float OldTorque = Vehicle->EngineMaxTorque;
			ExpectReject(TEXT("EngineMaxTorque<0"), [&]() { Vehicle->EngineMaxTorque = -1.0f; },
				[&]() { Vehicle->EngineMaxTorque = OldTorque; });
			const float OldEfficiency = Vehicle->TransmissionEfficiency;
			ExpectReject(TEXT("Efficiency=0"), [&]() { Vehicle->TransmissionEfficiency = 0.0f; },
				[&]() { Vehicle->TransmissionEfficiency = OldEfficiency; });
			const float OldGear0 = Vehicle->GearRatios[0];
			ExpectReject(TEXT("GearRatio<=0"), [&]() { Vehicle->GearRatios[0] = 0.0f; },
				[&]() { Vehicle->GearRatios[0] = OldGear0; });
			const float OldSoftBand = Vehicle->EngineRevLimitSoftBand;
			ExpectReject(TEXT("SoftBand>0.5"), [&]() { Vehicle->EngineRevLimitSoftBand = 0.8f; },
				[&]() { Vehicle->EngineRevLimitSoftBand = OldSoftBand; });

			ExpectRejectWheels(TEXT("Rest<Min"),
				[](TArray<FCirrovaWheelConfig>& Wheels) { Wheels[0].SuspensionRestLength = 0.05f; });
			ExpectRejectWheels(TEXT("SlipModifier>1"),
				[](TArray<FCirrovaWheelConfig>& Wheels) { Wheels[0].Tire.SlipModifier = 2.0f; });
			const float OldStopAngle = Vehicle->SlipStopAngleDeg;
			ExpectReject(TEXT("StopAngle>StartAngle"), [&]() { Vehicle->SlipStopAngleDeg = Vehicle->SlipStartAngleDeg + 1.0f; },
				[&]() { Vehicle->SlipStopAngleDeg = OldStopAngle; });
			const float OldSteerRatio = Vehicle->SteeringAngleRatio;
			ExpectReject(TEXT("SteeringAngleRatio>1"), [&]() { Vehicle->SteeringAngleRatio = 2.0f; },
				[&]() { Vehicle->SteeringAngleRatio = OldSteerRatio; });
			const float OldFinalDrive = Vehicle->FinalDriveRatio;
			ExpectReject(TEXT("FinalDrive<=0"), [&]() { Vehicle->FinalDriveRatio = 0.0f; },
				[&]() { Vehicle->FinalDriveRatio = OldFinalDrive; });

			ExpectRejectWheels(TEXT("SlipGraph unsorted"),
				[](TArray<FCirrovaWheelConfig>& Wheels)
				{
					Wheels[0].Tire.LateralSlipGraph = {
						FCirrovaTireSlipPoint{ 10.0f, -2000.0f },
						FCirrovaTireSlipPoint{ 5.0f, -1000.0f }
					};
				});

			AddMetric(TEXT("rejected_configs"), Rejected);
			AddCheck(Rejected >= 10, FString::Printf(TEXT("配置扫描拒绝项不足 %d"), Rejected));
			Complete(TEXT("配置非法字段扫描均返回可读错误且保留旧拓扑"));
		}

	private:
		bool bDone = false;
	};

#pragma endregion

}

namespace CirrovaTest
{
#pragma region 工厂

	TUniquePtr<FCirrovaTestScenario> CreateExtendedScenario(const FString& Name)
	{
		if (Name == TEXT("T40")) { return MakeUnique<FT40InputPipelineScenario>(); }
		if (Name == TEXT("T41")) { return MakeUnique<FT41DeterminismScenario>(); }
		if (Name == TEXT("T42")) { return MakeUnique<FT42OutputRecordScenario>(); }
		if (Name == TEXT("T43")) { return MakeUnique<FT43MotorScenario>(); }
		if (Name == TEXT("T44")) { return MakeUnique<FT44ClutchScenario>(); }
		if (Name == TEXT("T45")) { return MakeUnique<FT45AutomaticTransmissionScenario>(); }
		if (Name == TEXT("T46")) { return MakeUnique<FT46ManualTransmissionScenario>(); }
		if (Name == TEXT("T47")) { return MakeUnique<FT47AxlesScenario>(); }
		if (Name == TEXT("T48")) { return MakeUnique<FT48EngineRuntimeScenario>(); }
		if (Name == TEXT("T49")) { return MakeUnique<FT49EfficiencyScenario>(); }
		if (Name == TEXT("T50")) { return MakeUnique<FT50TireModelScenario>(); }
		if (Name == TEXT("T51")) { return MakeUnique<FT51SteeringScenario>(); }
		if (Name == TEXT("T52")) { return MakeUnique<FT52BrakeAssistScenario>(); }
		if (Name == TEXT("T53")) { return MakeUnique<FT53WheelAxisScenario>(); }
		if (Name == TEXT("T54")) { return MakeUnique<FT54WheelEventsScenario>(); }
		if (Name == TEXT("T55")) { return MakeUnique<FT55SuspensionForceEffectScenario>(); }
		if (Name == TEXT("T56")) { return MakeUnique<FT56VisualSuppressionScenario>(); }
		if (Name == TEXT("T57")) { return MakeUnique<FT57TopologyScenario>(); }
		if (Name == TEXT("T60")) { return MakeUnique<FT60AerodynamicsScenario>(); }
		if (Name == TEXT("T63")) { return MakeUnique<FT63RebuildScenario>(); }
		if (Name == TEXT("T65")) { return MakeUnique<FT65PartsScenario>(); }
		if (Name == TEXT("T71") || Name == TEXT("T66")) { return MakeUnique<FT71VisualAnimationScenario>(); }
		if (Name == TEXT("T74")) { return MakeUnique<FT74IgnitionScenario>(); }
		if (Name == TEXT("T75")) { return MakeUnique<FT75SocketScenario>(); }
		if (Name == TEXT("T76")) { return MakeUnique<FT76PerformanceScenario>(); }
		if (Name == TEXT("T78")) { return MakeUnique<FT78ConfigValidationScenario>(); }
		return nullptr;
	}

#pragma endregion
}
