#include "CirrovaTestScenarios.h"

#include "CirrovaEngineFriction.h"
#include "CirrovaTestGround.h"
#include "CirrovaTestScenarioJoltSupport.h"
#include "CirrovaTestSupport.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "Components/BoxComponent.h"
#include "Engine/World.h"

#include <atomic>
#include <cmath>
#include <limits>

namespace
{
	using namespace CirrovaTestSupport;
	using namespace CirrovaJoltTest;

	class FJoltTireScalingPolicy final : public CirrovaEngine::ICirrovaTireMaxImpulsePolicy
	{
	public:
		float Scale = 0.5f;
		bool bReturnNonFinite = false;
		mutable std::atomic<int32> Calls{0};

		CirrovaEngine::FCirrovaTireMaxImpulseOutput Evaluate(
			const CirrovaEngine::FCirrovaTireMaxImpulseInput& Input
		) const override
		{
			Calls.fetch_add(1, std::memory_order_relaxed);
			CirrovaEngine::FCirrovaTireMaxImpulseOutput Output;
			if (bReturnNonFinite)
			{
				Output.LongitudinalForceLimitN = std::numeric_limits<float>::quiet_NaN();
				Output.LateralForceLimitN = std::numeric_limits<float>::quiet_NaN();
				return Output;
			}
			Output.LongitudinalForceLimitN = Input.ModelLongitudinalForceLimitN * Scale;
			Output.LateralForceLimitN = Input.ModelLateralForceLimitN * Scale;
			return Output;
		}
	};

#pragma region T83 ContactLodIntervals
	/** 探测间隔 1/2/4 的接触 LOD 轨迹与计数验证。 */
	class FJoltT83Scenario final : public FScenarioBase
	{
	public:
		FJoltT83Scenario() : FScenarioBase(TEXT("T83"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			const int32 Intervals[3] = {1, 2, 4};
			for (int32 Index = 0; Index < 3; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.ActiveProbeInterval = Intervals[Index];
				Setup.InactiveProbeInterval = Intervals[Index];
				Setup.PredictionMaxAgeSteps = 0;
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 1) * 24.0f),
					Setup);
				if (Vehicle) { Vehicle->SetInputs(0.55f, 0.0f, 0.0f, 1); }
				Harness.SetVehicleLabel(Index, FString::Printf(TEXT("lod_%d"), Intervals[Index]));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.5f) { return; }

			int32 FullCounts[3] = {0, 0, 0};
			float Distances[3] = {0.0f, 0.0f, 0.0f};
			for (int32 Index = 0; Index < 3; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				FCirrovaVehicleTelemetry Telemetry;
				const bool bCommon = CheckLatestAndTelemetry(Harness, Index, Label, &Telemetry);
				const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(Index);
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
				if (!Latest || Samples.IsEmpty()) { continue; }
				AddCheck(bCommon, Label + TEXT(": 基础遥测检查失败"));
				Distances[Index] = static_cast<float>(FVector::Dist(Latest->Location, Samples[0].Location) * 0.01);
				AddCheck(Distances[Index] > 0.2f, FString::Printf(TEXT("%s 直线位移不足 %.3f m"), *Label, Distances[Index]));
				AddCheck(LatestContactCount(Harness, Index) >= 3, FString::Printf(TEXT("%s 接地轮数不足"), *Label));
				AddCheck(Latest->bGrounded, Label + TEXT(" 采样未接地"));
				AddCheck(Telemetry.bGrounded, Label + TEXT(" 遥测未接地"));

				int32 PredictedWheels = 0;
				for (const FCirrovaWheelState& Wheel : Latest->Wheels)
				{
					PredictedWheels += Wheel.bPredictedContact ? 1 : 0;
				}
				AddMetric(VehicleMetricName(Index, TEXT("full_probe_count")), Telemetry.FullProbeCount);
				AddMetric(VehicleMetricName(Index, TEXT("prediction_count")), Telemetry.PredictionCount);
				AddMetric(VehicleMetricName(Index, TEXT("predicted_wheels")), PredictedWheels);
				AddCheck(Telemetry.FullProbeCount > 0, Label + TEXT(" 无完整探测计数"));
				if (Index == 0)
				{
					AddCheck(Telemetry.PredictionCount == 0, Label + TEXT(" 间隔 1 不应走预测"));
					AddCheck(PredictedWheels == 0, Label + TEXT(" 间隔 1 出现预测接触"));
				}
				else
				{
					AddCheck(Telemetry.PredictionCount > 0, Label + TEXT(" 间隔>1 未发生预测"));
					AddCheck(PredictedWheels > 0, Label + TEXT(" 最新采样无预测接触轮"));
				}
				FullCounts[Index] = Telemetry.FullProbeCount;

				const FVehicleStat Stat = ComputeVehicleStat(Samples, 0.2, Latest->Time, FVector::UpVector);
				AddCheck(Stat.bAllFinite, Label + TEXT(" 窗口采样非有限"));
				const FWheelStat WheelStat = ComputeWheelStat(Samples, 0, 0.4, Latest->Time);
				AddCheck(WheelStat.Count > 0 && WheelStat.MeanSpring > 0.1f && WheelStat.MeanSpring < 0.5f,
					Label + TEXT(" 悬挂长度异常"));
				AddMetric(VehicleMetricName(Index, TEXT("distance_m")), Distances[Index]);
				AddMetric(VehicleMetricName(Index, TEXT("mean_spring_m")), WheelStat.MeanSpring);
			}

			AddCheck(FullCounts[0] > FullCounts[1],
				FString::Printf(TEXT("间隔 1 完整探测次数少于间隔 2（%d vs %d）"), FullCounts[0], FullCounts[1]));
			AddCheck(FullCounts[1] > FullCounts[2],
				FString::Printf(TEXT("间隔 2 完整探测次数少于间隔 4（%d vs %d）"), FullCounts[1], FullCounts[2]));
			for (int32 Index = 1; Index < 3; ++Index)
			{
				const float Tolerance = 0.35f * FMath::Max(Distances[0], 0.5f) + 0.3f;
				AddCheck(FMath::Abs(Distances[Index] - Distances[0]) < Tolerance,
					FString::Printf(TEXT("间隔 %d 轨迹与间隔 1 偏差过大 %.3f vs %.3f"),
						Index == 1 ? 2 : 4, Distances[Index], Distances[0]));
			}
			Complete(TEXT("接触 LOD 间隔 1/2/4 接地/轨迹/计数验证通过"));
		}
	};
#pragma endregion

#pragma region T84 ContactLodDynamicGroundAndRemoval
	/** 动态地面接触、移除下落与预测失效验证。 */
	class FJoltT84Scenario final : public FScenarioBase
	{
	public:
		FJoltT84Scenario() : FScenarioBase(TEXT("T84"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FVector Origin = Harness.GetTestOrigin();
			const FTransform Ground = Harness.MakeFlatGround(Origin, 400.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup StaticSetup;
			StaticSetup.bEnableAerodynamics = false;
			StaticSetup.ActiveProbeInterval = 2;
			StaticSetup.InactiveProbeInterval = 2;
			ACirrovaTestVehicle* V0 = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -30.0f), StaticSetup);
			if (V0) { V0->SetInputs(0.3f, 0.0f, 0.0f, 1); }
			Harness.SetVehicleLabel(0, TEXT("static_interval2"));

			FCirrovaTestVehicleSetup IntervalZeroSetup = StaticSetup;
			IntervalZeroSetup.ActiveProbeInterval = 0;
			IntervalZeroSetup.InactiveProbeInterval = 0;
			ACirrovaTestVehicle* V1 = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 30.0f), IntervalZeroSetup);
			if (V1) { V1->SetInputs(0.0f, 0.0f, 0.0f, 0); }
			Harness.SetVehicleLabel(1, TEXT("static_interval0"));

			const FVector BoxCenter = Origin + FVector(4500.0f, 0.0f, 25.0f);
			const FVector BoxHalfExtent(400.0f, 300.0f, 25.0f);
			DynamicBox = Harness.SpawnDynamicBox(
				FTransform(FQuat::Identity, BoxCenter), BoxHalfExtent, 8000.0f, 1.0f, 1.0f);
			FCirrovaTestVehicleSetup DynamicSetup = StaticSetup;
			DynamicSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.ActiveProbeInterval = 2;
				Vehicle.InactiveProbeInterval = 2;
			};
			ACirrovaTestVehicle* V2 = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(MakeBoxTopGround(BoxCenter, BoxHalfExtent), 0.02f),
				DynamicSetup);
			if (V2) { V2->SetInputs(0.0f, 0.0f, 0.0f, 0); }
			Harness.SetVehicleLabel(2, TEXT("dynamic_box_removed"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (!bBoxDestroyed && Elapsed >= 0.7f)
			{
				bBoxDestroyed = true;
				DestroyTime = Elapsed;
				FCirrovaVehicleTelemetry Before;
				bool bFiniteBefore = false;
				if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, 2))
				{
					Before = Component->GetVehicleTelemetry();
					bFiniteBefore = Before.bValid && IsFiniteTelemetry(Before);
				}
				InvalidatedBefore = Before.PredictionInvalidatedCount;
				SkippedBefore = Before.SkippedNoContactCount;
				AddCheck(bFiniteBefore, TEXT("动态地面销毁前遥测无效/非有限"));
				AddCheck(LatestContactCount(Harness, 2) >= 2, TEXT("动态地面销毁前未接触"));
				if (DynamicBox.IsValid()) { DynamicBox->Destroy(); }
			}
			if (Elapsed < 1.5f) { return; }

			FCirrovaVehicleTelemetry T0;
			FCirrovaVehicleTelemetry T1;
			FCirrovaVehicleTelemetry T2;
			CheckLatestAndTelemetry(Harness, 0, TEXT("v0"), &T0);
			CheckLatestAndTelemetry(Harness, 1, TEXT("v1"), &T1);
			CheckLatestAndTelemetry(Harness, 2, TEXT("v2"), &T2);
			AddCheck(LatestContactCount(Harness, 0) >= 2, TEXT("v0 静态地面未接触"));
			AddCheck(LatestContactCount(Harness, 1) >= 2, TEXT("v1 间隔 0 预测未维持接触"));
			AddCheck(T0.FullProbeCount > 0 && T0.PredictionCount > 0, TEXT("v0 间隔 2 计数异常"));
			AddCheck(T1.PredictionCount > 0, TEXT("v1 间隔 0 无预测计数"));

			const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(2);
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(2);
			if (Latest && !Samples.IsEmpty())
			{
				const FVehicleStat After = ComputeVehicleStat(Samples, DestroyTime, Latest->Time, FVector::UpVector);
				AddCheck(After.bAllFinite, TEXT("动态地面移除后采样非有限"));
				AddMetric(TEXT("removed_max_vertical_speed_mps"), After.MaxAbsVerticalSpeed);
				AddCheck(After.MaxAbsVerticalSpeed > 0.05f,
					FString::Printf(TEXT("动态地面移除后车辆未下落（%.3f m/s）"), After.MaxAbsVerticalSpeed));
			}
			AddMetric(TEXT("v0_full"), T0.FullProbeCount);
			AddMetric(TEXT("v0_pred"), T0.PredictionCount);
			AddMetric(TEXT("v1_full"), T1.FullProbeCount);
			AddMetric(TEXT("v1_pred"), T1.PredictionCount);
			AddMetric(TEXT("v2_full"), T2.FullProbeCount);
			AddMetric(TEXT("v2_pred"), T2.PredictionCount);
			AddMetric(TEXT("v2_invalidated_before"), InvalidatedBefore);
			AddMetric(TEXT("v2_invalidated_after"), T2.PredictionInvalidatedCount);
			AddMetric(TEXT("v2_skipped_before"), SkippedBefore);
			AddMetric(TEXT("v2_skipped_after"), T2.SkippedNoContactCount);
			AddCheck(T2.PredictionInvalidatedCount > InvalidatedBefore,
				FString::Printf(TEXT("v2 动态地面移除后预测失效计数未增长（%d -> %d）"),
					InvalidatedBefore, T2.PredictionInvalidatedCount));
			Complete(TEXT("接触 LOD 动态地面接触/移除/间隔 0 预测稳定通过"));
		}

	private:
		TWeakObjectPtr<ACirrovaTestDynamicBox> DynamicBox;
		bool bBoxDestroyed = false;
		float DestroyTime = 0.0f;
		int32 InvalidatedBefore = 0;
		int32 SkippedBefore = 0;
	};
#pragma endregion

#pragma region T85 ContactPredictionModes
	/** 射线/球/圆柱/坡面探针与自定义轮基预测模式验证。 */
	class FJoltT85Scenario final : public FScenarioBase
	{
	public:
		FJoltT85Scenario() : FScenarioBase(TEXT("T85"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FVector Origin = Harness.GetTestOrigin();
			const FTransform FlatGround = Harness.MakeFlatGround(Origin, 200.0f);
			Harness.SpawnGround(FlatGround);
			const FVector SlopeCenter = Origin + FVector(40000.0f, 0.0f, 0.0f);
			const FTransform SlopeGround = Harness.MakeSlopedGround(SlopeCenter, 0.0f, 4.0f);
			Harness.SpawnGround(SlopeGround);

			for (int32 Index = 0; Index < 5; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.ActiveProbeInterval = 2;
				Setup.InactiveProbeInterval = 2;
				Setup.PredictionMaxAgeSteps = 2;
				Setup.SimulationVersion = 2;
				FTransform SpawnTransform = FTransform::Identity;
				if (Index == 0)
				{
					Setup.ProbeMode = ECirrovaWheelProbeMode::Ray;
					SpawnTransform = Harness.MakeVehicleOnGround(FlatGround, 0.02f, 0.0f, -24.0f);
				}
				else if (Index == 1)
				{
					Setup.ProbeMode = ECirrovaWheelProbeMode::Sphere;
					SpawnTransform = Harness.MakeVehicleOnGround(FlatGround, 0.02f, 0.0f, -12.0f);
				}
				else if (Index == 2)
				{
					Setup.ProbeMode = ECirrovaWheelProbeMode::Cylinder;
					SpawnTransform = Harness.MakeVehicleOnGround(FlatGround, 0.02f, 0.0f, 0.0f);
				}
				else if (Index == 3)
				{
					Setup.ProbeMode = ECirrovaWheelProbeMode::Cylinder;
					SpawnTransform = Harness.MakeVehicleOnGround(SlopeGround, 0.02f);
				}
				else
				{
					Setup.ProbeMode = ECirrovaWheelProbeMode::Cylinder;
					Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
					{
						for (FCirrovaWheelConfig& Config : Vehicle.WheelConfigs)
						{
							Config.Slot.bOverrideWheelBasis = true;
							Config.Slot.WheelUpLocal = FVector(0.08f, 0.0f, 0.996f);
							Config.Slot.WheelForwardLocal = FVector(0.985f, 0.17f, 0.0f);
							Config.Slot.SteeringAxisLocal = FVector(0.0f, 0.0f, 1.0f);
						}
					};
					SpawnTransform = Harness.MakeVehicleOnGround(FlatGround, 0.02f, 0.0f, 12.0f);
				}
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(SpawnTransform, Setup);
				if (Vehicle) { Vehicle->SetInputs(0.15f, 0.0f, 0.0f, 1); }
				Harness.SetVehicleLabel(Index, FString::Printf(TEXT("probe_%d"), Index));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.3f) { return; }
			for (int32 Index = 0; Index < 5; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				FCirrovaVehicleTelemetry Telemetry;
				CheckLatestAndTelemetry(Harness, Index, Label, &Telemetry);
				AddCheck(LatestContactCount(Harness, Index) >= 2, Label + TEXT(" 接地轮数不足"));
				AddCheck(Telemetry.FullProbeCount > 0, Label + TEXT(" 无完整探测计数"));
				AddCheck(Telemetry.PredictionCount > 0, Label + TEXT(" 无预测计数"));
				AddMetric(VehicleMetricName(Index, TEXT("full_probe")), Telemetry.FullProbeCount);
				AddMetric(VehicleMetricName(Index, TEXT("prediction")), Telemetry.PredictionCount);
				AddMetric(VehicleMetricName(Index, TEXT("contact_wheels")), LatestContactCount(Harness, Index));
				if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index))
				{
					FString Error;
					const bool bValidSettings = Component->ValidateResolvedSettings(Error);
					AddCheck(bValidSettings,
						FString::Printf(TEXT("%s 解析设置无效：%s"), *Label, *Error));
					if (Index == 4)
					{
						const TArray<FCirrovaWheelState>& Wheels = Component->GetWheelStates();
						if (Wheels.Num() > 0)
						{
							const FCirrovaWheelState& Wheel = Wheels[0];
							const bool bBasisFinite = IsFiniteJoltVector(Wheel.WheelUpWorld)
								&& IsFiniteJoltVector(Wheel.WheelForwardWorld)
								&& IsFiniteJoltVector(Wheel.WheelSpinAxisWorld);
							AddCheck(bBasisFinite, TEXT("自定义轮基输出非有限"));
							AddCheck(FMath::Abs(Wheel.WheelUpWorld.Size() - 1.0f) < 0.1f, TEXT("自定义轮基上方向未归一"));
							AddCheck(FMath::Abs(Wheel.WheelForwardWorld.Size() - 1.0f) < 0.1f, TEXT("自定义轮基前向未归一"));
							AddCheck(FMath::Abs(FVector::DotProduct(Wheel.WheelUpWorld, Wheel.WheelForwardWorld)) < 0.2f,
								TEXT("自定义轮基上方向与前向未正交"));
							AddMetric(TEXT("custom_basis_up_dot_chassis_up"),
								FMath::Abs(FVector::DotProduct(
									Wheel.WheelUpWorld,
									Harness.GetVehicle(4) ? Harness.GetVehicle(4)->GetActorUpVector() : FVector::UpVector)));
						}
					}
				}
			}
			Complete(TEXT("射线/球/圆柱/坡面/自定义轮基预测模式验证通过"));
		}
	};
#pragma endregion

#pragma region T86 GravityOverrideAndWorldUp
	/** 配置/运行时/倒置重力覆盖与世界 Up 验证。 */
	class FJoltT86Scenario final : public FScenarioBase
	{
	public:
		FJoltT86Scenario() : FScenarioBase(TEXT("T86"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			WorldGravityZ = Harness.GetWorld() ? Harness.GetWorld()->GetGravityZ() * 0.01f : -9.8f;

			FCirrovaTestVehicleSetup ConfigSetup;
			ConfigSetup.bEnableAerodynamics = false;
			ConfigSetup.bOverrideGravity = true;
			ConfigSetup.GravityOverrideMps2 = FVector(0.0f, 0.0f, -9.8f);
			ACirrovaTestVehicle* V0 = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -12.0f), ConfigSetup);
			if (V0) { V0->SetInputs(0.0f, 0.0f, 0.0f, 0); }
			Harness.SetVehicleLabel(0, TEXT("config_gravity"));

			FCirrovaTestVehicleSetup RuntimeSetup;
			RuntimeSetup.bEnableAerodynamics = false;
			ACirrovaTestVehicle* V1 = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 0.0f), RuntimeSetup);
			if (V1) { V1->SetInputs(0.0f, 0.0f, 0.0f, 0); }
			Harness.SetVehicleLabel(1, TEXT("runtime_gravity"));

			FCirrovaTestVehicleSetup InvertedSetup = ConfigSetup;
			InvertedSetup.GravityOverrideMps2 = FVector(0.0f, 0.0f, 9.8f);
			ACirrovaTestVehicle* V2 = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 12.0f), InvertedSetup);
			if (V2) { V2->SetInputs(0.0f, 0.0f, 0.0f, 0); }
			Harness.SetVehicleLabel(2, TEXT("inverted_gravity"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			UCirrovaVehicleComponent* Runtime = GetTestComponent(Harness, 1);
			if (!bRuntimeOverrideSet && Elapsed >= 0.25f && Runtime)
			{
				bRuntimeOverrideSet = true;
				Runtime->SetGravityOverride(FVector(0.0f, 0.0f, -5.0f));
				AddCheck(Runtime->HasGravityOverride(), TEXT("运行时重力覆盖未生效标志"));
				RuntimeOverrideTime = Elapsed;
			}
			if (bRuntimeOverrideSet && !bRuntimeOverrideChecked && Elapsed >= RuntimeOverrideTime + 0.3f && Runtime)
			{
				bRuntimeOverrideChecked = true;
				FCirrovaVehicleTelemetry Telemetry;
				CheckLatestAndTelemetry(Harness, 1, TEXT("runtime_override"), &Telemetry);
				AddMetric(TEXT("runtime_override_gz"), Telemetry.EffectiveGravityMps2.Z);
				AddCheck(FMath::Abs(Telemetry.EffectiveGravityMps2.Z + 5.0f) < 0.3f,
					FString::Printf(TEXT("运行时重力覆盖未生效：%.3f"), Telemetry.EffectiveGravityMps2.Z));
				AddCheck(Runtime->GetGravityOverride().Z < -4.5f && Runtime->GetGravityOverride().Z > -5.5f,
					TEXT("GetGravityOverride 返回未覆盖值"));
				Runtime->ClearGravityOverride();
				AddCheck(!Runtime->HasGravityOverride(), TEXT("清除运行时重力覆盖后标志仍为真"));
				ClearTime = Elapsed;
			}
			if (bRuntimeOverrideChecked && !bClearedChecked && Elapsed >= ClearTime + 0.35f)
			{
				bClearedChecked = true;
				FCirrovaVehicleTelemetry Telemetry;
				CheckLatestAndTelemetry(Harness, 1, TEXT("runtime_cleared"), &Telemetry);
				AddMetric(TEXT("runtime_cleared_gz"), Telemetry.EffectiveGravityMps2.Z);
				AddCheck(FMath::Abs(Telemetry.EffectiveGravityMps2.Z - WorldGravityZ) < 0.5f,
					FString::Printf(TEXT("清除覆盖后未恢复世界重力：%.3f vs %.3f"),
						Telemetry.EffectiveGravityMps2.Z, WorldGravityZ));
			}

			if (Elapsed >= 0.85f && !bConfigChecked)
			{
				bConfigChecked = true;
				FCirrovaVehicleTelemetry T0;
				FCirrovaVehicleTelemetry T2;
				CheckLatestAndTelemetry(Harness, 0, TEXT("config_gravity"), &T0);
				CheckLatestAndTelemetry(Harness, 2, TEXT("inverted_gravity"), &T2);
				AddMetric(TEXT("config_gz"), T0.EffectiveGravityMps2.Z);
				AddMetric(TEXT("inverted_gz"), T2.EffectiveGravityMps2.Z);
				AddCheck(FMath::Abs(T0.EffectiveGravityMps2.Z + 9.8f) < 0.15f, TEXT("配置重力覆盖未生效"));
				AddCheck(T0.EffectiveWorldUp.Z > 0.99f, TEXT("正常重力 WorldUp 异常"));
				AddCheck(LatestContactCount(Harness, 0) >= 2, TEXT("正常重力车辆未保持接地"));
				AddCheck(FMath::Abs(T2.EffectiveGravityMps2.Z - 9.8f) < 0.15f, TEXT("倒置重力覆盖未生效"));
				AddCheck(T2.EffectiveWorldUp.Z < -0.95f,
					FString::Printf(TEXT("倒置重力 WorldUp 未翻转：%.3f"), T2.EffectiveWorldUp.Z));
			}

			if (bConfigChecked && bClearedChecked)
			{
				Complete(TEXT("配置/运行时/倒置重力覆盖与 WorldUp 验证通过"));
			}
		}

	private:
		float WorldGravityZ = -9.8f;
		bool bRuntimeOverrideSet = false;
		bool bRuntimeOverrideChecked = false;
		bool bClearedChecked = false;
		bool bConfigChecked = false;
		float RuntimeOverrideTime = 0.0f;
		float ClearTime = 0.0f;
	};
#pragma endregion

#pragma region T87 PitchRollSolverConstraint
	/** 俯仰/侧倾求解约束激活与版本回退验证。 */
	class FJoltT87Scenario final : public FScenarioBase
	{
	public:
		FJoltT87Scenario() : FScenarioBase(TEXT("T87"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 600.0f);
			Harness.SpawnGround(Ground);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.MaxPitchRollAngle = 15.0f;
				Setup.SimulationVersion = Index == 0 ? 2 : 1;
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 0.5f) * 12.0f),
					Setup);
				if (!Vehicle) { continue; }
				if (UPrimitiveComponent* Chassis = Vehicle->GetChassis())
				{
					Chassis->BodyInstance.COMNudge = FVector(0.0f, 0.0f, 120.0f);
					Chassis->BodyInstance.UpdateMassProperties();
					Chassis->WakeRigidBody();
				}
				Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("v2_constraint") : TEXT("v1_fallback"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (!bLaunched && Elapsed >= 0.8f)
			{
				bLaunched = true;
				LaunchTime = Elapsed;
				for (int32 Index = 0; Index < 2; ++Index)
				{
					if (UPrimitiveComponent* Chassis = Harness.GetVehicle(Index) ? Harness.GetVehicle(Index)->GetChassis() : nullptr)
					{
						Chassis->SetPhysicsAngularVelocityInDegrees(FVector(500.0f, 0.0f, 0.0f));
					}
				}
			}
			if (Elapsed < 2.2f) { return; }

			FCirrovaVehicleTelemetry T0;
			FCirrovaVehicleTelemetry T1;
			CheckLatestAndTelemetry(Harness, 0, TEXT("v2"), &T0);
			CheckLatestAndTelemetry(Harness, 1, TEXT("v1"), &T1);
			AddCheck(T0.bStabilityConstraintActive, TEXT("版本 2 稳定性约束未激活"));
			AddCheck(!T1.bStabilityConstraintActive, TEXT("版本 1 不应启用稳定性约束"));
			for (int32 Index = 0; Index < 2; ++Index)
			{
				const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(Index);
				if (Samples.IsEmpty()) { continue; }
				const FVehicleStat Stat = ComputeVehicleStat(Samples, LaunchTime, Samples.Last().Time, FVector::UpVector);
				AddCheck(Stat.bAllFinite, FString::Printf(TEXT("v%d 采样非有限"), Index));
				AddMetric(VehicleMetricName(Index, TEXT("max_tilt_deg")), Stat.MaxTiltDegrees);
				AddCheck(Stat.MaxTiltDegrees < 22.0f,
					FString::Printf(TEXT("v%d 倾角未受限：%.1f 度"), Index, Stat.MaxTiltDegrees));
			}
			Complete(TEXT("版本 2 稳定性约束激活、版本 1 回退且倾角受控"));
		}

	private:
		bool bLaunched = false;
		float LaunchTime = 0.0f;
	};
#pragma endregion

#pragma region T88 SuspensionFrequencyAndEffectiveMass
	/** 悬挂频率/阻尼换算与粒子有效质量验证。 */
	class FJoltT88Scenario final : public FScenarioBase
	{
	public:
		FJoltT88Scenario() : FScenarioBase(TEXT("T88"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			const float Omega = 2.0f * PI * 1.5f;
			const float StiffnessPerMass = Omega * Omega;
			const float DampingPerMass = 2.0f * 0.5f * Omega;

			FCirrovaTestVehicleSetup RawSetup;
			RawSetup.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -18.0f), RawSetup);
			Harness.SetVehicleLabel(0, TEXT("raw"));

			FCirrovaTestVehicleSetup FreqSetup;
			FreqSetup.bEnableAerodynamics = false;
			FreqSetup.SimulationVersion = 2;
			FreqSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (FCirrovaWheelConfig& Config : Vehicle.WheelConfigs)
				{
					Config.SpringMode = ECirrovaSuspensionSpringMode::FrequencyAndDamping;
					Config.SuspensionFrequencyHz = 1.5f;
					Config.SuspensionDampingRatio = 0.5f;
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -6.0f), FreqSetup);
			Harness.SetVehicleLabel(1, TEXT("frequency"));

			FCirrovaTestVehicleSetup MassNormSetup;
			MassNormSetup.bEnableAerodynamics = false;
			MassNormSetup.SimulationVersion = 2;
			MassNormSetup.CustomizeComponent = [StiffnessPerMass, DampingPerMass](UCirrovaVehicleComponent& Vehicle)
			{
				for (FCirrovaWheelConfig& Config : Vehicle.WheelConfigs)
				{
					Config.SpringMode = ECirrovaSuspensionSpringMode::MassNormalizedStiffnessAndDamping;
					Config.SuspensionStiffnessPerMass = StiffnessPerMass;
					Config.SuspensionDampingPerMass = DampingPerMass;
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 6.0f), MassNormSetup);
			Harness.SetVehicleLabel(2, TEXT("mass_normalized"));

			FCirrovaTestVehicleSetup HeavierSetup = FreqSetup;
			HeavierSetup.ChassisMassKg = 2000.0f;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 18.0f), HeavierSetup);
			Harness.SetVehicleLabel(3, TEXT("frequency_heavier"));

			for (int32 Index = 0; Index < 4; ++Index)
			{
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
				{
					Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
				}
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 2.2f) { return; }
			float MeanCompressions[4] = {0.0f, 0.0f, 0.0f, 0.0f};
			float MeanEffectiveMass[4] = {0.0f, 0.0f, 0.0f, 0.0f};
			for (int32 Index = 0; Index < 4; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				CheckLatestAndTelemetry(Harness, Index, Label);
				AnnotateWheelStatMean(Harness, Index, MeanCompressions[Index], Label);
				UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index);
				if (!Component)
				{
					AddFailure(Label + TEXT(" 组件不存在"));
					continue;
				}
				FString Error;
				const bool bValidSettings = Component->ValidateResolvedSettings(Error);
				AddCheck(bValidSettings,
					FString::Printf(TEXT("%s 配置校验失败：%s"), *Label, *Error));
				const TArray<FCirrovaWheelState>& WheelStates = Component->GetWheelStates();
				AddCheck(WheelStates.Num() == 4,
					FString::Printf(TEXT("%s 轮数 %d != 4"), *Label, WheelStates.Num()));
				ACirrovaTestVehicle* TestVehicle = GetTestVehicle(Harness, Index);
				const float ChassisMassKg = TestVehicle ? TestVehicle->GetChassisMass() : 0.0f;
				AddCheck(FMath::IsFinite(ChassisMassKg) && ChassisMassKg > 0.0f,
					FString::Printf(TEXT("%s 底盘质量无效 %.3f kg"), *Label, ChassisMassKg));
				const float QuarterMassKg = ChassisMassKg / 4.0f;
				for (int32 WheelIndex = 0; WheelIndex < WheelStates.Num(); ++WheelIndex)
				{
					const FCirrovaWheelState& Wheel = WheelStates[WheelIndex];
					const FString WheelLabel = FString::Printf(TEXT("%s.w%d"), *Label, WheelIndex);
					AddCheck(FMath::IsFinite(Wheel.EffectiveMassKg) && Wheel.EffectiveMassKg > 0.0f,
						FString::Printf(TEXT("%s 有效质量无效 %.4f kg"), *WheelLabel, Wheel.EffectiveMassKg));
					AddCheck(FMath::IsFinite(Wheel.EffectiveMassKg) && QuarterMassKg > 0.0f
						&& FMath::Abs(Wheel.EffectiveMassKg - QuarterMassKg) > 1.0f,
						FString::Printf(TEXT("%s 有效质量 %.3f kg 与粗略四分之一质量 %.3f kg 相同"),
							*WheelLabel, Wheel.EffectiveMassKg, QuarterMassKg));
					AddCheck(Wheel.bSpringMassFromParticle,
						WheelLabel + TEXT(" 弹簧质量未来自粒子惯量路径"));
					AddCheck(FMath::IsFinite(Wheel.SpringStiffnessNPerM) && Wheel.SpringStiffnessNPerM > 0.0f,
						FString::Printf(TEXT("%s 弹簧刚度无效 %.3f N/m"), *WheelLabel, Wheel.SpringStiffnessNPerM));
					AddCheck(FMath::IsFinite(Wheel.SpringDampingNsPerM) && Wheel.SpringDampingNsPerM > 0.0f,
						FString::Printf(TEXT("%s 弹簧阻尼无效 %.3f N·s/m"), *WheelLabel, Wheel.SpringDampingNsPerM));
					MeanEffectiveMass[Index] += Wheel.EffectiveMassKg;

					if (!Component->WheelConfigs.IsValidIndex(WheelIndex))
					{
						AddFailure(FString::Printf(TEXT("%s 缺少车轮配置"), *WheelLabel));
						continue;
					}
					const FCirrovaWheelConfig& Config = Component->WheelConfigs[WheelIndex];
					float ExpectedStiffness = 0.0f;
					float ExpectedDamping = 0.0f;
					if (Index == 0)
					{
						ExpectedStiffness = Config.SuspensionStiffness;
						ExpectedDamping = Config.SuspensionDamping;
					}
					else if (Index == 1 || Index == 3)
					{
						const float Omega = 2.0f * PI * Config.SuspensionFrequencyHz;
						ExpectedStiffness = Omega * Omega * Wheel.EffectiveMassKg;
						ExpectedDamping = 2.0f * Config.SuspensionDampingRatio * Omega * Wheel.EffectiveMassKg;
					}
					else
					{
						ExpectedStiffness = Config.SuspensionStiffnessPerMass * Wheel.EffectiveMassKg;
						ExpectedDamping = Config.SuspensionDampingPerMass * Wheel.EffectiveMassKg;
					}
					if (ExpectedStiffness > 0.0f)
					{
						AddCheck(FMath::IsFinite(Wheel.SpringStiffnessNPerM)
							&& FMath::Abs(Wheel.SpringStiffnessNPerM - ExpectedStiffness) <= 0.01f * ExpectedStiffness,
							FString::Printf(TEXT("%s 刚度 %.1f 与解析值 %.1f 不符"),
								*WheelLabel, Wheel.SpringStiffnessNPerM, ExpectedStiffness));
					}
					if (ExpectedDamping > 0.0f)
					{
						AddCheck(FMath::IsFinite(Wheel.SpringDampingNsPerM)
							&& FMath::Abs(Wheel.SpringDampingNsPerM - ExpectedDamping) <= 0.01f * ExpectedDamping,
							FString::Printf(TEXT("%s 阻尼 %.1f 与解析值 %.1f 不符"),
								*WheelLabel, Wheel.SpringDampingNsPerM, ExpectedDamping));
					}
				}
				if (WheelStates.Num() > 0)
				{
					MeanEffectiveMass[Index] /= static_cast<float>(WheelStates.Num());
					AddMetric(VehicleMetricName(Index, TEXT("base_stiffness_npm")), WheelStates[0].SpringStiffnessNPerM);
					AddMetric(VehicleMetricName(Index, TEXT("base_damping_ns_m")), WheelStates[0].SpringDampingNsPerM);
				}
				AddMetric(VehicleMetricName(Index, TEXT("mean_effective_mass_kg")), MeanEffectiveMass[Index]);
			}
			AddMetric(TEXT("raw_compression_m"), MeanCompressions[0]);
			AddMetric(TEXT("freq_compression_m"), MeanCompressions[1]);
			AddMetric(TEXT("mass_norm_compression_m"), MeanCompressions[2]);
			AddMetric(TEXT("heavier_freq_compression_m"), MeanCompressions[3]);
			AddCheck(FMath::Abs(MeanCompressions[0] - MeanCompressions[1]) > 0.01f,
				TEXT("频率模式与 Raw 模式静态压缩无差异"));
			AddCheck(FMath::Abs(MeanCompressions[1] - MeanCompressions[2]) < 0.03f,
				FString::Printf(TEXT("频率与质量归一化静态压缩不一致 %.4f vs %.4f"),
					MeanCompressions[1], MeanCompressions[2]));
			AddCheck(FMath::Abs(MeanCompressions[1] - MeanCompressions[3]) < 0.03f,
				FString::Printf(TEXT("质量变化后频率模式静态压缩不一致 %.4f vs %.4f"),
					MeanCompressions[1], MeanCompressions[3]));
			AddCheck(MeanEffectiveMass[1] > 0.0f && MeanEffectiveMass[3] > 0.0f,
				TEXT("频率/加重车有效质量均值无效"));
			if (MeanEffectiveMass[1] > 0.0f)
			{
				const float MassRatio = MeanEffectiveMass[3] / MeanEffectiveMass[1];
				AddMetric(TEXT("heavier_over_light_effective_mass_ratio"), MassRatio);
				AddCheck(MassRatio > 1.5f && MassRatio < 2.5f,
					FString::Printf(TEXT("2000kg/1000kg 有效质量比 %.3f 不在 [1.5, 2.5]"), MassRatio));
			}
			Complete(TEXT("悬挂粒子有效质量/解析刚度阻尼/静态压缩与质量比例验证通过"));
		}

	private:
		void AnnotateWheelStatMean(
			FCirrovaTestHarness& Harness,
			const int32 VehicleIndex,
			float& OutMeanCompression,
			const FString& Label
		)
		{
			const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(VehicleIndex);
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(VehicleIndex);
			if (!Latest || Samples.IsEmpty()) { return; }
			const double End = Latest->Time;
			const double Start = FMath::Max(0.0, End - 0.6);
			double Sum = 0.0;
			int32 Count = 0;
			bool bAnyContact = false;
			for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
			{
				const FWheelStat Stat = ComputeWheelStat(Samples, WheelIndex, Start, End);
				if (Stat.Count <= 0) { continue; }
				Sum += Stat.MeanCompression;
				++Count;
				bAnyContact |= Stat.ContactFraction > 0.8f;
			}
			OutMeanCompression = Count > 0 ? static_cast<float>(Sum / Count) : 0.0f;
			AddCheck(Count == 4, Label + TEXT(" 四轮统计不足"));
			AddCheck(bAnyContact, Label + TEXT(" 静态未保持接地"));
			AddCheck(OutMeanCompression > 0.01f && OutMeanCompression < 0.2f,
				FString::Printf(TEXT("%s 压缩量异常 %.4f m"), *Label, OutMeanCompression));
		}
	};
#pragma endregion

	#pragma region T89 SuspensionGeometryCompensation
	/** 悬挂几何补偿解析输出与坡面压缩差异验证。 */
	class FJoltT89Scenario final : public FScenarioBase
	{
	public:
		FJoltT89Scenario() : FScenarioBase(TEXT("T89"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FVector Origin = Harness.GetTestOrigin();
			const FTransform Ground = Harness.MakeFlatGround(Origin, 200.0f);
			Harness.SpawnGround(Ground);
			const FVector SlopeCenter = Origin + FVector(50000.0f, 0.0f, 0.0f);
			const FTransform SlopeGround = Harness.MakeSlopedGround(SlopeCenter, 3.0f, 0.0f);
			Harness.SpawnGround(SlopeGround);
			SlopeNormal = SlopeGround.GetRotation().GetAxisZ();

			for (int32 Index = 0; Index < 3; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.SimulationVersion = Index == 0 ? 1 : 2;
				if (Index == 2)
				{
					Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
					{
						for (FCirrovaWheelConfig& Config : Vehicle.WheelConfigs)
						{
							Config.bUseGeometryCompensation = ECirrovaInheritBool::Disabled;
						}
					};
				}
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 1) * 12.0f),
					Setup);
				if (Vehicle) { Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0); }
				Harness.SetVehicleLabel(Index, FString::Printf(TEXT("geom_%d"), Index));
			}

			// 坡面对照：用前后轮半径差制造持续静态俯仰角，使悬挂轴与坡面法线形成真实夹角。
			// 两车配置完全相同，仅 v4 显式关闭几何补偿，用于检验 1/cosAlpha 刚度补偿的实际输出。
			const float TiltTrackHalfCm = 55.0f;
			const float TiltWheelBaseHalfCm = 120.0f;
			const float FrontRadiusCm = 15.0f;
			const float RearRadiusCm = 80.0f;
			const float TiltStiffness = 12000.0f;
			const float TiltRestLengthM = 0.50f;
			const float DeltaRadiusM = (RearRadiusCm - FrontRadiusCm) * 0.01f;
			const float HalfWheelbaseM = TiltWheelBaseHalfCm * 0.01f;
			const float TiltAngleRad = FMath::Atan2(DeltaRadiusM, 2.0f * HalfWheelbaseM);
			const float TiltCos = FMath::Cos(TiltAngleRad);
			const float TiltSin = FMath::Sin(TiltAngleRad);
			// 按静止自由长度出生，避免初始穿地；重力压缩后自然进入静态平衡。
			const float ChassisCenterHeightM =
				TiltRestLengthM * TiltCos + RearRadiusCm * 0.01f - HalfWheelbaseM * TiltSin + 0.02f;

			auto ApplyTiltedWheels = [TiltTrackHalfCm, TiltWheelBaseHalfCm, FrontRadiusCm, RearRadiusCm, TiltStiffness, TiltRestLengthM](
				UCirrovaVehicleComponent& Vehicle)
			{
				for (int32 WheelIndex = 0; WheelIndex < Vehicle.WheelConfigs.Num(); ++WheelIndex)
				{
					FCirrovaWheelConfig& Config = Vehicle.WheelConfigs[WheelIndex];
					const bool bFront = WheelIndex < 2;
					Config.MountLocation = FVector(
						bFront ? TiltWheelBaseHalfCm : -TiltWheelBaseHalfCm,
						(WheelIndex % 2 == 0) ? -TiltTrackHalfCm : TiltTrackHalfCm,
						0.0f);
					// FCirrovaWheelConfig::Radius 以厘米为单位。
					Config.Radius = bFront ? FrontRadiusCm : RearRadiusCm;
					Config.SpringMode = ECirrovaSuspensionSpringMode::RawStiffnessDamping;
					Config.SuspensionStiffness = TiltStiffness;
					Config.SuspensionDamping = 3000.0f;
					Config.CompressionDamping = 3000.0f;
					Config.ReboundDamping = 4500.0f;
					Config.SuspensionPreload = 0.0f;
					Config.SuspensionRestLength = TiltRestLengthM;
					Config.SuspensionMinLength = 0.15f;
					Config.SuspensionMaxLength = 0.60f;
					Config.BumpStopStiffness = 0.0f;
					Config.SuspensionCurve.Reset();
				}
			};

			const FQuat GroundRotation = SlopeGround.GetRotation();
			const FVector GroundTopCenter = SlopeGround.TransformPosition(FVector(0.0f, 0.0f, 50.0f));
			const FQuat LocalTilt(FVector(0.0f, 1.0f, 0.0f), TiltAngleRad);
			const FQuat TiltedRotation = GroundRotation * LocalTilt;
			const float SpawnHeightCm = ChassisCenterHeightM * 100.0f;

			for (int32 Index = 3; Index < 5; ++Index)
			{
				const bool bEnableGeometryCompensation = Index == 3;
				FCirrovaTestVehicleSetup TiltSetup;
				TiltSetup.bEnableAerodynamics = false;
				TiltSetup.SimulationVersion = 2;
				TiltSetup.ChassisExtentCm = FVector(120.0f, 60.0f, 15.0f);
				TiltSetup.CustomizeComponent = [ApplyTiltedWheels, bEnableGeometryCompensation](
					UCirrovaVehicleComponent& Vehicle)
				{
					ApplyTiltedWheels(Vehicle);
					if (!bEnableGeometryCompensation)
					{
						for (FCirrovaWheelConfig& Config : Vehicle.WheelConfigs)
						{
							Config.bUseGeometryCompensation = ECirrovaInheritBool::Disabled;
						}
					}
				};
				const float AlongSlopeCm = Index == 3 ? -1200.0f : 1200.0f;
				const FVector SpawnLocation = GroundTopCenter
					+ GroundRotation.RotateVector(FVector(AlongSlopeCm, 0.0f, SpawnHeightCm));
				ACirrovaTestVehicle* SlopeVehicle = Harness.SpawnVehicle(
					FTransform(TiltedRotation, SpawnLocation), TiltSetup);
				if (SlopeVehicle) { SlopeVehicle->SetInputs(0.0f, 0.0f, 0.0f, 0); }
				Harness.SetVehicleLabel(Index,
					Index == 3 ? TEXT("geom_slope_tilted_v2") : TEXT("geom_slope_tilted_v2_disabled"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 2.2f) { return; }
			float SlopeCompression[2] = {0.0f, 0.0f};
			for (int32 Index = 0; Index < 5; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				CheckLatestAndTelemetry(Harness, Index, Label);
				AddCheck(LatestContactCount(Harness, Index) >= 2, Label + TEXT(" 未保持接地"));
				UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index);
				if (!Component)
				{
					AddFailure(Label + TEXT(" 组件不存在"));
					continue;
				}
				FString Error;
				const bool bValidSettings = Component->ValidateResolvedSettings(Error);
				AddCheck(bValidSettings,
					FString::Printf(TEXT("%s 解析设置无效：%s"), *Label, *Error));
				const FString Json = Component->GetResolvedSettingsJson();
				const bool bExpectedGeometry = Index == 1 || Index == 3;
				AddCheck(Json.Contains(bExpectedGeometry ? TEXT("\"useGeometryCompensation\":true")
					: TEXT("\"useGeometryCompensation\":false")),
					FString::Printf(TEXT("%s 几何补偿解析值与预期不符"), *Label));
				AddMetric(VehicleMetricName(Index, TEXT("json_len")), Json.Len());

				const TArray<FCirrovaWheelState>& WheelStates = Component->GetWheelStates();
				AddCheck(WheelStates.Num() == 4, FString::Printf(TEXT("%s 轮数 %d != 4"), *Label, WheelStates.Num()));
				float MeanMass = 0.0f;
				for (int32 WheelIndex = 0; WheelIndex < WheelStates.Num(); ++WheelIndex)
				{
					const FCirrovaWheelState& Wheel = WheelStates[WheelIndex];
					const FString WheelLabel = FString::Printf(TEXT("%s.w%d"), *Label, WheelIndex);
					AddCheck(FMath::IsFinite(Wheel.EffectiveMassKg) && Wheel.EffectiveMassKg > 0.0f,
						FString::Printf(TEXT("%s 有效质量无效 %.4f kg"), *WheelLabel, Wheel.EffectiveMassKg));
					AddCheck(Wheel.bSpringMassFromParticle,
						WheelLabel + TEXT(" 弹簧质量未来自粒子"));
					AddCheck(FMath::IsFinite(Wheel.SpringStiffnessNPerM) && Wheel.SpringStiffnessNPerM > 0.0f,
						FString::Printf(TEXT("%s 弹簧刚度无效 %.3f N/m"), *WheelLabel, Wheel.SpringStiffnessNPerM));
					MeanMass += Wheel.EffectiveMassKg;
				}
				if (WheelStates.Num() > 0)
				{
					MeanMass /= static_cast<float>(WheelStates.Num());
					AddMetric(VehicleMetricName(Index, TEXT("mean_effective_mass_kg")), MeanMass);
					AddMetric(VehicleMetricName(Index, TEXT("base_stiffness_npm")), WheelStates[0].SpringStiffnessNPerM);
				}

				const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(Index);
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
				if (Latest && !Samples.IsEmpty())
				{
					const FVector PlaneNormal = Index >= 3 ? SlopeNormal : FVector::UpVector;
					const FVehicleStat Stat = ComputeVehicleStat(Samples, 0.3, Latest->Time, PlaneNormal);
					AddCheck(Stat.bAllFinite, Label + TEXT(" 采样非有限"));
					AddCheck(Stat.MeanSumLoad > 100.0f,
						FString::Printf(TEXT("%s 总轮载异常 %.1f N"), *Label, Stat.MeanSumLoad));
					AddMetric(VehicleMetricName(Index, TEXT("mean_load")), Stat.MeanSumLoad);
					AddMetric(VehicleMetricName(Index, TEXT("max_tilt_deg")), Stat.MaxTiltDegrees);
					if (Index >= 3)
					{
						AddCheck(Stat.MaxTiltDegrees > 8.0f && Stat.MaxTiltDegrees < 40.0f,
							FString::Printf(TEXT("%s 静态俯仰角异常 %.2f deg"), *Label, Stat.MaxTiltDegrees));
						const double End = Latest->Time;
						const double Start = FMath::Max(0.0, End - 0.5);
						float Sum = 0.0f;
						int32 Count = 0;
						for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
						{
							const FWheelStat WheelStat = ComputeWheelStat(Samples, WheelIndex, Start, End);
							if (WheelStat.Count <= 0) { continue; }
							Sum += WheelStat.MeanCompression;
							++Count;
						}
						SlopeCompression[Index - 3] = Count > 0 ? Sum / static_cast<float>(Count) : 0.0f;
						AddMetric(VehicleMetricName(Index, TEXT("mean_compression_m")), SlopeCompression[Index - 3]);
					}
				}
			}
			AddMetric(TEXT("slope_enabled_compression_m"), SlopeCompression[0]);
			AddMetric(TEXT("slope_disabled_compression_m"), SlopeCompression[1]);
			AddCheck(SlopeCompression[1] - SlopeCompression[0] > 0.002f,
				FString::Printf(TEXT("坡面几何补偿关闭应产生更大压缩：开 %.4f m / 关 %.4f m"),
					SlopeCompression[0], SlopeCompression[1]));
			Complete(TEXT("悬挂几何补偿解析输出、真实夹角下刚度压缩差异与静态/坡面稳定验证通过"));
		}

	private:
		FVector SlopeNormal = FVector::UpVector;
	};
#pragma endregion

	#pragma region T90 SuspensionForcePointMode
	/** 悬挂支撑力作用点模式与非法配置拒绝验证。 */
	class FJoltT90Scenario final : public FScenarioBase
	{
	public:
		FJoltT90Scenario() : FScenarioBase(TEXT("T90"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 220.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup WheelCenterSetup;
			WheelCenterSetup.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -28.0f), WheelCenterSetup);
			Harness.SetVehicleLabel(0, TEXT("force_point_wheel_center"));

			FCirrovaTestVehicleSetup FixedSetup;
			FixedSetup.bEnableAerodynamics = false;
			FixedSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (FCirrovaWheelConfig& Config : Vehicle.WheelConfigs)
				{
					Config.Slot.SuspensionForcePointMode = ECirrovaSuspensionForcePointMode::FixedBodyPoint;
					// 仅在悬挂轴向偏移，保持左右/前后合力线仍过质心，避免额外静力矩导致车辆倾斜。
					Config.Slot.SuspensionForcePointLocalCm = Config.MountLocation + FVector(0.0f, 0.0f, 10.0f);
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -14.0f), FixedSetup);
			Harness.SetVehicleLabel(1, TEXT("force_point_fixed_body"));

			FCirrovaTestVehicleSetup ContactSetup;
			ContactSetup.bEnableAerodynamics = false;
			ContactSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (FCirrovaWheelConfig& Config : Vehicle.WheelConfigs)
				{
					Config.Slot.SuspensionForcePointMode = ECirrovaSuspensionForcePointMode::ContactPoint;
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 0.0f), ContactSetup);
			Harness.SetVehicleLabel(2, TEXT("force_point_contact"));

			// 非法对照：FixedBodyPoint 但无有效固定点（零向量相对挂点超限），应被配置校验拒绝。
			FCirrovaTestVehicleSetup MissingPointSetup;
			MissingPointSetup.bEnableAerodynamics = false;
			MissingPointSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (FCirrovaWheelConfig& Config : Vehicle.WheelConfigs)
				{
					Config.Slot.SuspensionForcePointMode = ECirrovaSuspensionForcePointMode::FixedBodyPoint;
					Config.Slot.SuspensionForcePointLocalCm = FVector::ZeroVector;
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 14.0f), MissingPointSetup);
			Harness.SetVehicleLabel(3, TEXT("force_point_fixed_missing"));

			const float QuietNaN = std::numeric_limits<float>::quiet_NaN();
			FCirrovaTestVehicleSetup NanPointSetup;
			NanPointSetup.bEnableAerodynamics = false;
			NanPointSetup.CustomizeComponent = [QuietNaN](UCirrovaVehicleComponent& Vehicle)
			{
				for (FCirrovaWheelConfig& Config : Vehicle.WheelConfigs)
				{
					Config.Slot.SuspensionForcePointMode = ECirrovaSuspensionForcePointMode::FixedBodyPoint;
					Config.Slot.SuspensionForcePointLocalCm = FVector(QuietNaN, 0.0f, 0.0f);
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 28.0f), NanPointSetup);
			Harness.SetVehicleLabel(4, TEXT("force_point_fixed_nan"));

			for (int32 Index = 0; Index < 3; ++Index)
			{
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
				{
					Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
				}
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 2.0f) { return; }
			for (int32 Index = 0; Index < 3; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				FCirrovaVehicleTelemetry Telemetry;
				CheckLatestAndTelemetry(Harness, Index, Label, &Telemetry);
				AddCheck(LatestContactCount(Harness, Index) >= 3, Label + TEXT(" 未稳定接地"));
				AddCheck(LatestSpeedMps(Harness, Index) < 1.0f,
					FString::Printf(TEXT("%s 静态漂移过大 %.3f m/s"), *Label, LatestSpeedMps(Harness, Index)));
				UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index);
				ACirrovaTestVehicle* TestVehicle = GetTestVehicle(Harness, Index);
				if (!Component || !TestVehicle)
				{
					AddFailure(Label + TEXT(" 组件/车辆不存在"));
					continue;
				}
				FString Error;
				const bool bValidSettings = Component->ValidateResolvedSettings(Error);
				AddCheck(bValidSettings,
					FString::Printf(TEXT("%s 解析设置无效：%s"), *Label, *Error));
				AddCheck(Telemetry.bNativeSuspensionDisabledByForcePoint == (Index == 1),
					FString::Printf(TEXT("%s 固定点禁用原生悬挂遥测标志与预期不符"), *Label));

				const TArray<FCirrovaWheelState>& WheelStates = Component->GetWheelStates();
				AddCheck(WheelStates.Num() >= 4, Label + TEXT(" 车轮状态不足"));
				const FTransform ChassisTransform = TestVehicle->GetActorTransform();
				int32 ContactPointChecked = 0;
				for (int32 WheelIndex = 0; WheelIndex < WheelStates.Num(); ++WheelIndex)
				{
					const FCirrovaWheelState& Wheel = WheelStates[WheelIndex];
					const FString WheelLabel = FString::Printf(TEXT("%s.w%d"), *Label, WheelIndex);
					AddCheck(!Wheel.SuspensionForcePointWorld.ContainsNaN(),
						WheelLabel + TEXT(" 支撑力作用点非有限"));
					const FVector WheelCenterWorld = Wheel.ContactPoint + Wheel.ContactNormal * (Wheel.Radius * 100.0f);
					const float PointToCenterCm = static_cast<float>(
						FVector::Dist(Wheel.SuspensionForcePointWorld, WheelCenterWorld));
					AddMetric(FString::Printf(TEXT("v%d_w%d_force_point_to_wheel_center_cm"), Index, WheelIndex),
						PointToCenterCm);
					if (Index == 0)
					{
						AddCheck(!Wheel.bNativeSuspensionDisabledByForcePoint,
							WheelLabel + TEXT(" WheelCenter 不应禁用原生悬挂"));
						if (Wheel.bInContact)
						{
							AddCheck(PointToCenterCm < 2.0f,
								FString::Printf(TEXT("%s WheelCenter 作用点偏离轮心 %.2f cm"),
									*WheelLabel, PointToCenterCm));
						}
					}
					else if (Index == 1)
					{
						AddCheck(Wheel.bNativeSuspensionDisabledByForcePoint,
							WheelLabel + TEXT(" FixedBodyPoint 未标记禁用原生悬挂"));
						AddCheck(PointToCenterCm > 10.0f,
							FString::Printf(TEXT("%s FixedBodyPoint 作用点与轮心几乎重合 %.2f cm"),
								*WheelLabel, PointToCenterCm));
						if (Component->WheelConfigs.IsValidIndex(WheelIndex))
						{
							const FVector ConfiguredLocal =
								Component->WheelConfigs[WheelIndex].Slot.SuspensionForcePointLocalCm;
							const FVector ActualLocal =
								ChassisTransform.InverseTransformPosition(Wheel.SuspensionForcePointWorld);
							const float LocalErrorCm = static_cast<float>(FVector::Dist(ActualLocal, ConfiguredLocal));
							AddMetric(FString::Printf(TEXT("v%d_w%d_force_point_local_error_cm"), Index, WheelIndex),
								LocalErrorCm);
							AddCheck(LocalErrorCm < 10.0f,
								FString::Printf(TEXT("%s FixedBodyPoint 本地位置与配置偏差 %.2f cm"),
									*WheelLabel, LocalErrorCm));
						}
					}
					else
					{
						AddCheck(!Wheel.bNativeSuspensionDisabledByForcePoint,
							WheelLabel + TEXT(" ContactPoint 不应禁用原生悬挂"));
						if (Wheel.bInContact)
						{
							const float ContactErrorCm = static_cast<float>(
								FVector::Dist(Wheel.SuspensionForcePointWorld, Wheel.ContactPoint));
							AddCheck(ContactErrorCm < 2.0f,
								FString::Printf(TEXT("%s ContactPoint 作用点偏离接触点 %.2f cm"),
									*WheelLabel, ContactErrorCm));
							AddCheck(PointToCenterCm > 5.0f,
								FString::Printf(TEXT("%s ContactPoint 作用点未区别于轮心 %.2f cm"),
									*WheelLabel, PointToCenterCm));
							++ContactPointChecked;
						}
					}
				}
				if (Index == 2)
				{
					AddCheck(ContactPointChecked >= 3,
						FString::Printf(TEXT("ContactPoint 模式仅校验了 %d 个接地轮"), ContactPointChecked));
				}
				const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(Index);
				const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(Index);
				if (Latest && !Samples.IsEmpty())
				{
					const FWheelStat Stat = ComputeWheelStat(Samples, 0, 0.4, Latest->Time);
					AddCheck(Stat.Count > 0 && std::isfinite(Stat.MeanLoad) && Stat.MeanLoad > 10.0f,
						Label + TEXT(" 悬挂载荷无效"));
					AddMetric(VehicleMetricName(Index, TEXT("mean_load")), Stat.MeanLoad);
					const FVehicleStat VehicleStat = ComputeVehicleStat(Samples, 0.4, Latest->Time, FVector::UpVector);
					AddCheck(VehicleStat.bAllFinite && VehicleStat.MaxTiltDegrees < 25.0f,
						FString::Printf(TEXT("%s 静态姿态异常 tilt=%.2f deg"), *Label, VehicleStat.MaxTiltDegrees));
					AddMetric(VehicleMetricName(Index, TEXT("max_tilt_deg")), VehicleStat.MaxTiltDegrees);
				}
			}

			// 非法配置拒绝行为（FixedBodyPoint 无有效点 / NaN 点）。
			const bool bInvalidExpected[2] = {true, true};
			for (int32 Index = 3; Index < 5; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index);
				if (!Component)
				{
					AddFailure(Label + TEXT(" 组件不存在"));
					continue;
				}
				FString Error;
				const bool bValid = Component->ValidateResolvedSettings(Error);
				AddCheck(bInvalidExpected[Index - 3] && !bValid && !Error.IsEmpty(),
					FString::Printf(TEXT("%s 非法使用点未被拒绝（valid=%d error=%s）"),
						*Label, bValid ? 1 : 0, *Error));
				AddCheck(Error.Contains(TEXT("SuspensionForcePointLocalCm")),
					FString::Printf(TEXT("%s 拒绝错误未指向 SuspensionForcePointLocalCm：%s"), *Label, *Error));
				AddMetric(VehicleMetricName(Index, TEXT("invalid_rejected")), bValid ? 0.0 : 1.0);
			}

			Complete(TEXT("悬挂支撑力作用点 WheelCenter/FixedBodyPoint/ContactPoint 输出行为与非法配置拒绝验证通过"));
		}
	};
#pragma endregion

#pragma region T91 AntiRollBarInSolver
	/** 防倾杆力在求解器中生效与版本对照验证。 */
	class FJoltT91Scenario final : public FScenarioBase
	{
	public:
		FJoltT91Scenario() : FScenarioBase(TEXT("T91"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.SimulationVersion = Index == 0 ? 2 : 1;
				Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
				{
					Vehicle.AntiRollBars.Reset();
					FCirrovaAntiRollBarConfig Front;
					Front.WheelA = 0;
					Front.WheelB = 1;
					Front.Stiffness = 15000.0f;
					Vehicle.AntiRollBars.Add(Front);
					FCirrovaAntiRollBarConfig Rear;
					Rear.WheelA = 2;
					Rear.WheelB = 3;
					Rear.Stiffness = 15000.0f;
					Vehicle.AntiRollBars.Add(Rear);
				};
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 0.5f) * 12.0f),
					Setup);
				if (Vehicle) { Vehicle->SetInputs(0.25f, 0.0f, 0.0f, 1); }
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("antiroll_v2") : TEXT("antiroll_v1"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (!bLaunched && Elapsed >= 0.6f)
			{
				bLaunched = true;
				LaunchTime = Elapsed;
				for (int32 Index = 0; Index < 2; ++Index)
				{
					if (UPrimitiveComponent* Chassis = Harness.GetVehicle(Index) ? Harness.GetVehicle(Index)->GetChassis() : nullptr)
					{
						Chassis->SetPhysicsAngularVelocityInDegrees(FVector(100.0f, 0.0f, 0.0f));
					}
				}
			}
			if (Elapsed < 1.5f) { return; }
			for (int32 Index = 0; Index < 2; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				CheckLatestAndTelemetry(Harness, Index, Label);
				AddCheck(LatestContactCount(Harness, Index) >= 2, Label + TEXT(" 车轮未接地"));
				float MaxAbsAntiRoll = 0.0f;
				for (const FCirrovaTestVehicleSample& Sample : Harness.GetSamples(Index))
				{
					if (Sample.Time < LaunchTime) { continue; }
					for (const FCirrovaWheelState& Wheel : Sample.Wheels)
					{
						MaxAbsAntiRoll = FMath::Max(MaxAbsAntiRoll, FMath::Abs(Wheel.AntiRollForce));
					}
				}
				AddMetric(VehicleMetricName(Index, TEXT("max_abs_antiroll_n")), MaxAbsAntiRoll);
				AddCheck(std::isfinite(MaxAbsAntiRoll) && MaxAbsAntiRoll > 0.01f,
					FString::Printf(TEXT("%s 防倾杆力未观测到或非有限：%.3f"), *Label, MaxAbsAntiRoll));
				if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index))
				{
					FString Error;
					AddCheck(Component->ValidateResolvedSettings(Error), Label + TEXT(" 解析设置无效"));
				}
			}
			Complete(TEXT("版本 2/1 防倾杆力有限且侧倾工况下生效验证通过"));
		}

	private:
		bool bLaunched = false;
		float LaunchTime = 0.0f;
	};
#pragma endregion

#pragma region T92 TireFrictionCurves
	/** 轮胎纵向/侧向摩擦曲线与零值曲线验证。 */
	class FJoltT92Scenario final : public FScenarioBase
	{
	public:
		FJoltT92Scenario() : FScenarioBase(TEXT("T92"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 250.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup EmptySetup;
			EmptySetup.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -12.0f), EmptySetup);

			FCirrovaTestVehicleSetup CurveSetup;
			CurveSetup.bEnableAerodynamics = false;
			CurveSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (FCirrovaWheelConfig& Config : Vehicle.WheelConfigs)
				{
					Config.Tire.LongitudinalFrictionCurve.Reset();
					FCirrovaFrictionCurvePoint Long0;
					Long0.X = 0.0f;
					Long0.Y = 1.5f;
					Config.Tire.LongitudinalFrictionCurve.Add(Long0);
					FCirrovaFrictionCurvePoint Long1;
					Long1.X = 1.0f;
					Long1.Y = 1.5f;
					Config.Tire.LongitudinalFrictionCurve.Add(Long1);
					Config.Tire.LateralFrictionCurve.Reset();
					FCirrovaFrictionCurvePoint Lat0;
					Lat0.X = 0.0f;
					Lat0.Y = 0.8f;
					Config.Tire.LateralFrictionCurve.Add(Lat0);
					FCirrovaFrictionCurvePoint Lat1;
					Lat1.X = 20.0f;
					Lat1.Y = 0.8f;
					Config.Tire.LateralFrictionCurve.Add(Lat1);
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 0.0f), CurveSetup);

			FCirrovaTestVehicleSetup ZeroSetup;
			ZeroSetup.bEnableAerodynamics = false;
			ZeroSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (FCirrovaWheelConfig& Config : Vehicle.WheelConfigs)
				{
					Config.Tire.LongitudinalFrictionCurve.Reset();
					FCirrovaFrictionCurvePoint Zero0;
					Zero0.X = 0.0f;
					Zero0.Y = 0.0f;
					Config.Tire.LongitudinalFrictionCurve.Add(Zero0);
					FCirrovaFrictionCurvePoint Zero1;
					Zero1.X = 1.0f;
					Zero1.Y = 0.0f;
					Config.Tire.LongitudinalFrictionCurve.Add(Zero1);
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 12.0f), ZeroSetup);

			for (int32 Index = 0; Index < 3; ++Index)
			{
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
				{
					Vehicle->SetInputs(Index == 2 ? 0.0f : 0.4f, 0.0f, 0.0f, 1);
				}
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("empty_curves")
					: (Index == 1 ? TEXT("mu_curves") : TEXT("zero_long_curve")));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.2f) { return; }
			float LongLimit[3] = {0.0f, 0.0f, 0.0f};
			float LatLimit[3] = {0.0f, 0.0f, 0.0f};
			for (int32 Index = 0; Index < 3; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				CheckLatestAndTelemetry(Harness, Index, Label);
				AddCheck(LatestContactCount(Harness, Index) >= 2, Label + TEXT(" 未接地"));
				LongLimit[Index] = MeanWheelLimit(Harness, Index, 0.5, Elapsed, false);
				LatLimit[Index] = MeanWheelLimit(Harness, Index, 0.5, Elapsed, true);
				AddMetric(VehicleMetricName(Index, TEXT("mean_long_limit_n")), LongLimit[Index]);
				AddMetric(VehicleMetricName(Index, TEXT("mean_lat_limit_n")), LatLimit[Index]);
				// 零 μ 纵向曲线下纵向力限允许为 0；其余配置必须为正。
				if (Index == 2)
				{
					AddCheck(std::isfinite(LongLimit[Index]) && LongLimit[Index] >= 0.0f, Label + TEXT(" 零曲线纵向力限非有限"));
				}
				else
				{
					AddCheck(std::isfinite(LongLimit[Index]) && LongLimit[Index] > 0.0f, Label + TEXT(" 纵向力限异常"));
				}
				AddCheck(std::isfinite(LatLimit[Index]) && LatLimit[Index] > 0.0f, Label + TEXT(" 侧向力限异常"));
				if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index))
				{
					FString Error;
					AddCheck(Component->ValidateResolvedSettings(Error), Label + TEXT(" 曲线配置校验失败"));
				}
			}
			AddCheck(LongLimit[1] > LongLimit[0] * 1.25f,
				FString::Printf(TEXT("纵向 μ 曲线未提高力限 %.1f vs %.1f"), LongLimit[1], LongLimit[0]));
			AddCheck(LatLimit[1] < LatLimit[0] * 0.95f,
				FString::Printf(TEXT("侧向 μ 曲线未改变力限 %.1f vs %.1f"), LatLimit[1], LatLimit[0]));
			AddCheck(LongLimit[2] < LongLimit[0] * 0.2f,
				FString::Printf(TEXT("零 μ 曲线未降低纵向力限 %.1f vs %.1f"), LongLimit[2], LongLimit[0]));
			Complete(TEXT("轮胎纵向/侧向 μ 曲线与零 μ 曲线有限行为验证通过"));
		}
	};
#pragma endregion

#pragma region T93 FrictionCombinePolicy
	/** 六种摩擦合成策略数值比例验证。 */
	class FJoltT93Scenario final : public FScenarioBase
	{
	public:
		FJoltT93Scenario() : FScenarioBase(TEXT("T93"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 250.0f);
			Harness.SpawnGround(Ground, 0.25f, 0.25f);
			const ECirrovaFrictionCombinePolicy Policies[6] = {
				ECirrovaFrictionCombinePolicy::LegacySqrt,
				ECirrovaFrictionCombinePolicy::SqrtProduct,
				ECirrovaFrictionCombinePolicy::Multiply,
				ECirrovaFrictionCombinePolicy::Minimum,
				ECirrovaFrictionCombinePolicy::Maximum,
				ECirrovaFrictionCombinePolicy::Average,
			};
			for (int32 Index = 0; Index < 6; ++Index)
			{
				const ECirrovaFrictionCombinePolicy Policy = Policies[Index];
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.CustomizeComponent = [Policy](UCirrovaVehicleComponent& Vehicle)
				{
					Vehicle.FrictionCombinePolicy = Policy;
				};
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 2.5f) * 12.0f),
					Setup);
				if (Vehicle) { Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0); }
				Harness.SetVehicleLabel(Index, FString::Printf(TEXT("combine_%d"), Index));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.2f) { return; }
			const float ExpectedRatios[6] = {1.0f, 1.0f, 0.5f, 0.5f, 2.0f, 1.25f};
			float Limits[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
			for (int32 Index = 0; Index < 6; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				FCirrovaVehicleTelemetry Telemetry;
				CheckLatestAndTelemetry(Harness, Index, Label, &Telemetry);
				AddCheck(LatestContactCount(Harness, Index) >= 2, Label + TEXT(" 未接地"));
				Limits[Index] = MeanWheelLimit(Harness, Index, 0.5, Elapsed, false);
				AddMetric(VehicleMetricName(Index, TEXT("mean_friction_limit")), Limits[Index]);
				AddCheck(std::isfinite(Limits[Index]) && Limits[Index] > 10.0f, Label + TEXT(" 摩擦限异常"));
			}
			for (int32 Index = 1; Index < 6; ++Index)
			{
				const float Ratio = Limits[Index] / FMath::Max(Limits[0], 1.0f);
				AddMetric(VehicleMetricName(Index, TEXT("limit_ratio_vs_legacy")), Ratio);
				AddCheck(FMath::Abs(Ratio - ExpectedRatios[Index]) < 0.25f,
					FString::Printf(TEXT("策略 %d 摩擦限比例 %.2f 与预期 %.2f 不符"),
						Index, Ratio, ExpectedRatios[Index]));
			}
			Complete(TEXT("六种摩擦合成策略数值排序与比例验证通过"));
		}
	};
#pragma endregion

#pragma region T94 TireMaxImpulsePolicy
	/** 自定义轮胎力限策略调用、缩放与非有限回退验证。 */
	class FJoltT94Scenario final : public FScenarioBase
	{
	public:
		FJoltT94Scenario() : FScenarioBase(TEXT("T94"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			HalfPolicy = MakeShared<FJoltTireScalingPolicy>();
			HalfPolicy->Scale = 0.5f;
			BadPolicy = MakeShared<FJoltTireScalingPolicy>();
			BadPolicy->bReturnNonFinite = true;
			TSharedPtr<const CirrovaEngine::ICirrovaTireMaxImpulsePolicy> HalfConst = HalfPolicy;
			TSharedPtr<const CirrovaEngine::ICirrovaTireMaxImpulsePolicy> BadConst = BadPolicy;

			FCirrovaTestVehicleSetup HalfSetup;
			HalfSetup.bEnableAerodynamics = false;
			HalfSetup.CustomizeComponent = [HalfConst](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.SetTireMaxImpulsePolicy(HalfConst);
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -10.0f), HalfSetup);

			FCirrovaTestVehicleSetup BadSetup;
			BadSetup.bEnableAerodynamics = false;
			BadSetup.CustomizeComponent = [BadConst](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.SetTireMaxImpulsePolicy(BadConst);
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 0.0f), BadSetup);

			FCirrovaTestVehicleSetup BaseSetup;
			BaseSetup.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 10.0f), BaseSetup);
			for (int32 Index = 0; Index < 3; ++Index)
			{
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
				{
					Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
				}
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("policy_half")
					: (Index == 1 ? TEXT("policy_invalid") : TEXT("policy_none")));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.2f) { return; }
			float Limits[3] = {0.0f, 0.0f, 0.0f};
			for (int32 Index = 0; Index < 3; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				FCirrovaVehicleTelemetry Telemetry;
				CheckLatestAndTelemetry(Harness, Index, Label, &Telemetry);
				Limits[Index] = MeanWheelLimit(Harness, Index, 0.5, Elapsed, false);
				AddMetric(VehicleMetricName(Index, TEXT("mean_limit")), Limits[Index]);
				AddMetric(VehicleMetricName(Index, TEXT("policy_rejected")), Telemetry.TirePolicyRejectedCount);
				AddCheck(std::isfinite(Limits[Index]) && Limits[Index] > 0.0f, Label + TEXT(" 力限异常"));
				UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index);
				if (Index == 0)
				{
					AddCheck(Telemetry.TirePolicyRejectedCount == 0, TEXT("合法策略被拒绝"));
					bool bApplied = false;
					if (Component)
					{
						for (const FCirrovaWheelState& Wheel : Component->GetWheelStates())
						{
							bApplied |= Wheel.bTirePolicyApplied;
						}
					}
					AddCheck(bApplied, TEXT("0.5 力限策略未标记生效"));
				}
				else if (Index == 1)
				{
					AddCheck(Telemetry.TirePolicyRejectedCount > 0, TEXT("非有限策略未被计数拒绝"));
					if (Component)
					{
						for (const FCirrovaWheelState& Wheel : Component->GetWheelStates())
						{
							AddCheck(!Wheel.bTirePolicyApplied, TEXT("非有限策略不应标记生效"));
						}
					}
				}
			}
			AddMetric(TEXT("half_policy_calls"), HalfPolicy.IsValid() ? HalfPolicy->Calls.load() : 0);
			AddMetric(TEXT("bad_policy_calls"), BadPolicy.IsValid() ? BadPolicy->Calls.load() : 0);
			AddCheck(HalfPolicy.IsValid() && HalfPolicy->Calls.load() > 0, TEXT("0.5 策略未被调用"));
			AddCheck(BadPolicy.IsValid() && BadPolicy->Calls.load() > 0, TEXT("非有限策略未被调用"));
			const float HalfRatio = Limits[0] / FMath::Max(Limits[2], 1.0f);
			AddMetric(TEXT("half_policy_limit_ratio"), HalfRatio);
			AddCheck(HalfRatio > 0.3f && HalfRatio < 0.7f,
				FString::Printf(TEXT("0.5 策略力限比例异常 %.2f"), HalfRatio));
			AddCheck(FMath::Abs(Limits[1] - Limits[2]) < FMath::Max(50.0f, Limits[2] * 0.25f),
				TEXT("非有限策略回退力限与基线偏差过大"));
			Complete(TEXT("自定义轮胎力限策略调用/限值/非有限回退验证通过"));
		}

	private:
		TSharedPtr<FJoltTireScalingPolicy> HalfPolicy;
		TSharedPtr<FJoltTireScalingPolicy> BadPolicy;
	};
#pragma endregion

#pragma region T95 TwoBodyTireConstraintDynamicGround
	/** 两体轮胎约束推动动态地面与版本 1 对照验证。 */
	class FJoltT95Scenario final : public FScenarioBase
	{
	public:
		FJoltT95Scenario() : FScenarioBase(TEXT("T95"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FVector Origin = Harness.GetTestOrigin();
			const FTransform Ground = Harness.MakeFlatGround(Origin, 400.0f);
			Harness.SpawnGround(Ground);
			const FVector HalfExtent(400.0f, 300.0f, 25.0f);
			for (int32 Index = 0; Index < 3; ++Index)
			{
				// 箱体禁用重力后由载具重量推动自由下落；抬高到 1.0s 检查时刻仍未触地。
				const FVector BoxCenter = Origin + FVector(3000.0f, (Index - 1) * 9000.0f, 150.0f);
				ACirrovaTestDynamicBox* Box = Harness.SpawnDynamicBox(
					FTransform(FQuat::Identity, BoxCenter), HalfExtent, 5000.0f, 1.0f, 1.0f);
				Boxes[Index] = Box;
				if (Box && Box->GetCollision())
				{
					Box->GetCollision()->SetEnableGravity(false);
					Box->GetCollision()->SetPhysicsLinearVelocity(FVector::ZeroVector);
					Box->GetCollision()->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
				}
				BoxStarts[Index] = Box ? Box->GetActorLocation() : BoxCenter;

				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.SimulationVersion = Index == 1 ? 1 : 2;
				if (Index == 2)
				{
					Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
					{
						Vehicle.bApplyWheelForceToGroundBody = true;
					};
				}
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(MakeBoxTopGround(BoxCenter, HalfExtent), 0.02f),
					Setup);
				if (Vehicle) { Vehicle->SetInputs(0.7f, 0.0f, 0.0f, 1); }
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("two_body_v2")
					: (Index == 1 ? TEXT("single_body_v1") : TEXT("two_body_explicit_ground_force")));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.0f) { return; }
			float Displacements[3] = {0.0f, 0.0f, 0.0f};
			for (int32 Index = 0; Index < 3; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				CheckLatestAndTelemetry(Harness, Index, Label);
				AddCheck(LatestContactCount(Harness, Index) >= 2, Label + TEXT(" 未接触箱体"));
				AddCheck(LatestSpeedMps(Harness, Index) > 0.1f, Label + TEXT(" 未驱动"));
				if (Boxes[Index].IsValid())
				{
					const FVector Delta = Boxes[Index]->GetActorLocation() - BoxStarts[Index];
					Displacements[Index] = static_cast<float>(FVector(Delta.X, Delta.Y, 0.0).Size() * 0.01);
				}
				AddMetric(VehicleMetricName(Index, TEXT("box_displacement_m")), Displacements[Index]);
				AddCheck(std::isfinite(Displacements[Index]), Label + TEXT(" 箱体位移非有限"));
			}
			AddCheck(Displacements[0] > 0.01f,
				FString::Printf(TEXT("版本 2 两体约束未推动动态地面：%.4f m"), Displacements[0]));
			// 版本 1 悬挂约束仍可能以微小俯仰分量轻推箱体，但应显著小于两体轮胎水平反力。
			AddCheck(Displacements[1] < Displacements[0] * 0.5f + 0.005f,
				FString::Printf(TEXT("版本 1 无轮胎地面反力却大幅移动箱体：%.4f m（v2 %.4f m）"),
					Displacements[1], Displacements[0]));
			AddCheck(Displacements[2] > 0.01f,
				FString::Printf(TEXT("显式地面力标志下两体约束未推动箱体：%.4f m"), Displacements[2]));
			AddCheck(Displacements[2] < Displacements[0] * 2.5f + 0.05f,
				TEXT("两体约束与显式地面反力疑似重复施加"));
			Complete(TEXT("两体轮胎约束推动动态地面、版本 1 无影响且无双重反力验证通过"));
		}

	private:
		TWeakObjectPtr<ACirrovaTestDynamicBox> Boxes[3];
		FVector BoxStarts[3] = {FVector::ZeroVector, FVector::ZeroVector, FVector::ZeroVector};
	};
#pragma endregion

#pragma region T96 ImplicitIslandSolver
	/** 隐式岛求解与 PGS 加速响应对照验证。 */
	class FJoltT96Scenario final : public FScenarioBase
	{
	public:
		FJoltT96Scenario() : FScenarioBase(TEXT("T96"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.SimulationVersion = Index == 0 ? 2 : 1;
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 0.5f) * 12.0f),
					Setup);
				if (Vehicle) { Vehicle->SetInputs(0.8f, 0.0f, 0.0f, 1); }
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("implicit_v2") : TEXT("pgs_v1"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.2f) { return; }
			CheckLatestAndTelemetry(Harness, 0, TEXT("implicit"));
			CheckLatestAndTelemetry(Harness, 1, TEXT("pgs"));
			const float Speed0 = LatestSpeedMps(Harness, 0);
			const float Speed1 = LatestSpeedMps(Harness, 1);
			AddMetric(TEXT("implicit_speed_mps"), Speed0);
			AddMetric(TEXT("pgs_speed_mps"), Speed1);
			AddCheck(Speed0 > 0.4f && Speed1 > 0.4f, TEXT("隐式/PGS 载具未加速"));
			const float Tolerance = 0.5f + 0.25f * Speed1;
			AddCheck(FMath::Abs(Speed0 - Speed1) < Tolerance,
				FString::Printf(TEXT("隐式与 PGS 速度偏差过大 %.3f vs %.3f"), Speed0, Speed1));
			AddCheck(LatestContactCount(Harness, 0) >= 3, TEXT("隐式载具未接地"));
			AddCheck(LatestContactCount(Harness, 1) >= 3, TEXT("PGS 载具未接地"));
			Complete(TEXT("1D 隐式岛开关与 version1 PGS 加速响应接近且有限"));
		}
	};
#pragma endregion

#pragma region T97 TransmissionPhaseTiming
	/** 换挡阶段时序与零时长等价验证。 */
	class FJoltT97Scenario final : public FScenarioBase
	{
	public:
		FJoltT97Scenario() : FScenarioBase(TEXT("T97"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 250.0f);
			Harness.SpawnGround(Ground);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.CustomizeComponent = [Index](UCirrovaVehicleComponent& Vehicle)
				{
					Vehicle.TransmissionType = ECirrovaTransmissionType::Manual;
					Vehicle.GearChangeTime = 0.15f;
					Vehicle.ClutchReleaseTime = Index == 0 ? 0.2f : 0.0f;
					Vehicle.ShiftLatencyTime = Index == 0 ? 0.15f : 0.0f;
					Vehicle.bUseClutch = true;
					Vehicle.ClutchMaxTorque = 500.0f;
					Vehicle.ClutchStrength = 1.0f;
					Vehicle.bUseShiftGates = ECirrovaInheritBool::Disabled;
				};
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 0.5f) * 12.0f),
					Setup);
				if (Vehicle) { Vehicle->SetInputs(0.3f, 0.0f, 0.0f, 1); }
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("phased") : TEXT("zero_duration"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (!bShiftRequested && Elapsed >= 0.3f)
			{
				bShiftRequested = true;
				for (int32 Index = 0; Index < 2; ++Index)
				{
					if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index))
					{
						Component->SetGear(2);
					}
				}
			}
			for (int32 Index = 0; Index < 2; ++Index)
			{
				if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index))
				{
					const FCirrovaVehicleTelemetry Telemetry = Component->GetVehicleTelemetry();
					const int32 Phase = FMath::Clamp(Telemetry.ShiftPhase, 0, 3);
					SeenPhase[Index][Phase] = true;
					MaxClutchTimer[Index] = FMath::Max(MaxClutchTimer[Index], Telemetry.ClutchReleaseTimer);
					MaxLatencyTimer[Index] = FMath::Max(MaxLatencyTimer[Index], Telemetry.LatencyTimer);
				}
			}
			if (Elapsed < 1.3f) { return; }
			for (int32 Index = 0; Index < 2; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				FCirrovaVehicleTelemetry Telemetry;
				CheckLatestAndTelemetry(Harness, Index, Label, &Telemetry);
				AddCheck(SeenPhase[Index][1], Label + TEXT(" 未观察到换挡阶段"));
				AddMetric(VehicleMetricName(Index, TEXT("max_clutch_release_timer")), MaxClutchTimer[Index]);
				AddMetric(VehicleMetricName(Index, TEXT("max_latency_timer")), MaxLatencyTimer[Index]);
				if (Index == 0)
				{
					AddCheck(SeenPhase[0][2], TEXT("分阶段换挡未观察到离合释放阶段"));
					AddCheck(SeenPhase[0][3], TEXT("分阶段换挡未观察到延迟阶段"));
					AddCheck(MaxClutchTimer[0] > 0.05f, TEXT("离合释放计时未推进"));
					AddCheck(MaxLatencyTimer[0] > 0.05f, TEXT("换挡延迟计时未推进"));
				}
				else
				{
					AddCheck(!SeenPhase[1][2], TEXT("零时长配置不应出现离合释放阶段"));
					AddCheck(!SeenPhase[1][3], TEXT("零时长配置不应出现延迟阶段"));
				}
				if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index))
				{
					AddCheck(Component->GetCurrentGear() == 2, Label + TEXT(" 换挡未完成到 2 挡"));
				}
				AddCheck(Telemetry.ShiftPhase == 0, Label + TEXT(" 最终未回到 Idle 阶段"));
			}
			Complete(TEXT("换挡阶段时序与零时长等价旧行为验证通过"));
		}

	private:
		bool bShiftRequested = false;
		bool SeenPhase[2][4] = {{false, false, false, false}, {false, false, false, false}};
		float MaxClutchTimer[2] = {0.0f, 0.0f};
		float MaxLatencyTimer[2] = {0.0f, 0.0f};
	};
#pragma endregion

#pragma region T98 DifferentialTorqueSplitAndLsdMode
	/** 差速器限滑模式与预分配配置运行验证。 */
	class FJoltT98Scenario final : public FScenarioBase
	{
	public:
		FJoltT98Scenario() : FScenarioBase(TEXT("T98"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.SimulationVersion = 2;
				Setup.CustomizeComponent = [Index](UCirrovaVehicleComponent& Vehicle)
				{
					Vehicle.Axles.SetNum(2);
					for (int32 AxleIndex = 0; AxleIndex < 2; ++AxleIndex)
					{
						FCirrovaAxleConfig& Axle = Vehicle.Axles[AxleIndex];
						Axle.StableId = AxleIndex;
						Axle.WheelIndices = {AxleIndex * 2, AxleIndex * 2 + 1};
						Axle.bDriven = true;
						Axle.bUseDifferential = true;
						Axle.DifferentialMaxTorque = 120.0f;
						Axle.AxleInertia = 0.5f;
						Axle.TorqueWeight = 1.0f;
						Axle.LsdMode = Index == 0 ? ECirrovaLsdMode::SpeedRatioMap
							: ECirrovaLsdMode::FrictionCapacity;
						Axle.LimitedSlipRatio = AxleIndex == 0 ? 2.0f : 1.6f;
						Axle.LeftRightSplit = Index == 0 ? (AxleIndex == 0 ? 0.3f : 0.65f) : 0.5f;
					}
				};
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 0.5f) * 12.0f),
					Setup);
				if (Vehicle) { Vehicle->SetInputs(0.7f, 0.5f, 0.0f, 1); }
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("speed_ratio_lsd") : TEXT("friction_lsd"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.5f) { return; }
			for (int32 Index = 0; Index < 2; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				CheckLatestAndTelemetry(Harness, Index, Label);
				AddCheck(LatestContactCount(Harness, Index) >= 2, Label + TEXT(" 未接地"));
				AddCheck(LatestSpeedMps(Harness, Index) > 0.15f, Label + TEXT(" 未驱动"));
				if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index))
				{
					FString Error;
					const bool bValidSettings = Component->ValidateResolvedSettings(Error);
					AddCheck(bValidSettings,
						FString::Printf(TEXT("%s 轴配置校验失败：%s"), *Label, *Error));
					AddCheck(Component->GetWheelStates().Num() == 4, Label + TEXT(" 轮数不为 4"));
				}
				AddMetric(VehicleMetricName(Index, TEXT("speed_mps")), LatestSpeedMps(Harness, Index));
			}
			Complete(TEXT("速度比限滑/左右预分配与波形摩擦限滑配置运行验证通过"));
		}
	};
#pragma endregion

#pragma region T99 SleepGatingPolicy
	/** 休眠门控配置保持与唤醒响应验证。 */
	class FJoltT99Scenario final : public FScenarioBase
	{
	public:
		FJoltT99Scenario() : FScenarioBase(TEXT("T99"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 250.0f);
			Harness.SpawnGround(Ground);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				FCirrovaTestVehicleSetup Setup;
				Setup.bEnableAerodynamics = false;
				Setup.SimulationVersion = 2;
				Setup.bAllowPhysicsSleep = Index == 0;
				Setup.CustomizeComponent = [Index](UCirrovaVehicleComponent& Vehicle)
				{
					Vehicle.bUseSleepGating = ECirrovaInheritBool::Enabled;
					Vehicle.bAllowPhysicsSleep = Index == 0;
				};
				ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, (Index - 0.5f) * 12.0f),
					Setup);
				if (Vehicle) { Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0); }
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("sleep_allowed") : TEXT("sleep_disabled"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (!bCheckedRest && Elapsed >= 1.0f)
			{
				bCheckedRest = true;
				for (int32 Index = 0; Index < 2; ++Index)
				{
					const FString Label = FString::Printf(TEXT("v%d"), Index);
					FCirrovaVehicleTelemetry Telemetry;
					CheckLatestAndTelemetry(Harness, Index, Label, &Telemetry);
					AddCheck(LatestSpeedMps(Harness, Index) < 0.25f, Label + TEXT(" 静止速度过大"));
					if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index))
					{
						AddCheck(Component->bAllowPhysicsSleep == (Index == 0),
							Label + TEXT(" bAllowPhysicsSleep 被意外覆盖"));
						AddCheck(Component->bUseSleepGating == ECirrovaInheritBool::Enabled,
							Label + TEXT(" sleep gating 开关丢失"));
						FString Error;
						AddCheck(Component->ValidateResolvedSettings(Error), Label + TEXT(" 解析设置无效"));
					}
					AddMetric(VehicleMetricName(Index, TEXT("rest_speed_mps")), LatestSpeedMps(Harness, Index));
				}
				for (int32 Index = 0; Index < 2; ++Index)
				{
					if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
					{
						Vehicle->SetInputs(0.6f, 0.0f, 0.0f, 1);
					}
				}
			}
			if (Elapsed < 1.8f) { return; }
			for (int32 Index = 0; Index < 2; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				CheckLatestAndTelemetry(Harness, Index, Label);
				AddCheck(LatestSpeedMps(Harness, Index) > 0.1f, Label + TEXT(" 唤醒/油门后未移动"));
				AddMetric(VehicleMetricName(Index, TEXT("wake_speed_mps")), LatestSpeedMps(Harness, Index));
			}
			Complete(TEXT("休眠门控静止/唤醒响应与 bAllowPhysicsSleep 保持验证通过"));
		}

	private:
		bool bCheckedRest = false;
	};
#pragma endregion

	#pragma region T100 ProbeCylinderConvexAndSlope
	/** 圆柱真凸包探针、版本隔离与坡角门控验证。 */
	class FJoltT100Scenario final : public FScenarioBase
	{
	public:
		FJoltT100Scenario() : FScenarioBase(TEXT("T100"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FVector Origin = Harness.GetTestOrigin();
			const FTransform Ground = Harness.MakeFlatGround(Origin, 200.0f);
			Harness.SpawnGround(Ground);
			const FTransform SlopeGround = Harness.MakeSlopedGround(Origin + FVector(40000.0f, 0.0f, 0.0f), 0.0f, 8.0f);
			Harness.SpawnGround(SlopeGround);
			const FTransform GateSlopeGround = Harness.MakeSlopedGround(Origin + FVector(80000.0f, 0.0f, 0.0f), 0.0f, 8.0f);
			Harness.SpawnGround(GateSlopeGround);

			FCirrovaTestVehicleSetup FlatSetup;
			FlatSetup.bEnableAerodynamics = false;
			FlatSetup.SimulationVersion = 2;
			FlatSetup.ProbeMode = ECirrovaWheelProbeMode::Cylinder;
			FlatSetup.MaxSlopeAngleDeg = 45.0f;
			FlatSetup.CylinderConvexRadiusFraction = 0.25f;
			FlatSetup.CylinderConvexSides = 16;
			FlatSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (int32 Index = 1; Index <= 2 && Index < Vehicle.WheelConfigs.Num(); ++Index)
				{
					Vehicle.WheelConfigs[Index].Slot.MaxSlopeAngleOverrideDeg = 30.0f;
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -14.0f), FlatSetup);
			Harness.SetVehicleLabel(0, TEXT("cylinder_v2_flat"));

			FCirrovaTestVehicleSetup SlopeSetup = FlatSetup;
			SlopeSetup.MaxSlopeAngleDeg = 60.0f;
			SlopeSetup.CylinderConvexRadiusFraction = 0.15f;
			SlopeSetup.CylinderConvexSides = 20;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(SlopeGround, 0.02f), SlopeSetup);
			Harness.SetVehicleLabel(1, TEXT("cylinder_v2_slope"));

			// 版本 1 对照：旧三射线圆柱包络不应被标记为近似或降级。
			FCirrovaTestVehicleSetup V1Setup;
			V1Setup.bEnableAerodynamics = false;
			V1Setup.SimulationVersion = 1;
			V1Setup.ProbeMode = ECirrovaWheelProbeMode::Cylinder;
			V1Setup.MaxSlopeAngleDeg = 80.0f;
			V1Setup.CylinderConvexRadiusFraction = 0.1f;
			V1Setup.CylinderConvexSides = 12;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 18.0f), V1Setup);
			Harness.SetVehicleLabel(2, TEXT("cylinder_v1_flat_control"));

			// 坡角门控对照：8° 坡面上限制 2°，所有车轮接触都应被拒绝。
			FCirrovaTestVehicleSetup GateSetup;
			GateSetup.bEnableAerodynamics = false;
			GateSetup.SimulationVersion = 2;
			GateSetup.ProbeMode = ECirrovaWheelProbeMode::Cylinder;
			GateSetup.MaxSlopeAngleDeg = 2.0f;
			GateSetup.CylinderConvexRadiusFraction = 0.1f;
			GateSetup.CylinderConvexSides = 16;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(GateSlopeGround, 0.02f), GateSetup);
			Harness.SetVehicleLabel(3, TEXT("cylinder_v2_slope_gated"));

			for (int32 Index = 0; Index < 4; ++Index)
			{
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
				{
					Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
				}
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.5f) { return; }
			const int32 ExpectedSides[4] = {16, 20, 12, 16};
			const float ExpectedRadiusFraction[4] = {0.25f, 0.15f, 0.1f, 0.1f};
			const float ExpectedMaxSlopeDeg[4] = {45.0f, 60.0f, 80.0f, 2.0f};
			for (int32 Index = 0; Index < 4; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				FCirrovaVehicleTelemetry Telemetry;
				CheckLatestAndTelemetry(Harness, Index, Label, &Telemetry);
				UCirrovaVehicleComponent* Component = GetTestComponent(Harness, Index);
				if (!Component)
				{
					AddFailure(Label + TEXT(" 组件不存在"));
					continue;
				}
				FString Error;
				const bool bValidSettings = Component->ValidateResolvedSettings(Error);
				AddCheck(bValidSettings,
					FString::Printf(TEXT("%s 探针参数校验失败：%s"), *Label, *Error));
				AddCheck(Component->CylinderConvexSides == ExpectedSides[Index],
					FString::Printf(TEXT("%s 凸包边数 %d != %d"), *Label, Component->CylinderConvexSides, ExpectedSides[Index]));
				AddCheck(FMath::IsNearlyEqual(Component->CylinderConvexRadiusFraction, ExpectedRadiusFraction[Index], 1.0e-4f),
					FString::Printf(TEXT("%s 凸半径比例 %.4f 未保留"), *Label, Component->CylinderConvexRadiusFraction));
				AddCheck(FMath::IsNearlyEqual(Component->MaxSlopeAngleDeg, ExpectedMaxSlopeDeg[Index], 1.0e-4f),
					FString::Printf(TEXT("%s MaxSlopeAngleDeg %.2f 与预期 %.2f 不符"),
						*Label, Component->MaxSlopeAngleDeg, ExpectedMaxSlopeDeg[Index]));
				AddMetric(VehicleMetricName(Index, TEXT("convex_sides")), Component->CylinderConvexSides);
				AddMetric(VehicleMetricName(Index, TEXT("convex_radius_fraction")), Component->CylinderConvexRadiusFraction);
				AddMetric(VehicleMetricName(Index, TEXT("max_slope_deg")), Component->MaxSlopeAngleDeg);
				AddMetric(VehicleMetricName(Index, TEXT("fallback_count")), Telemetry.CylinderProbeFallbackCount);
				AddMetric(VehicleMetricName(Index, TEXT("approximate")), Telemetry.bCylinderProbeApproximate ? 1.0 : 0.0);

				if (Index == 0 || Index == 1)
				{
					const FString Json = Component->GetResolvedSettingsJson();
					AddCheck(Json.Contains(TEXT("\"maxSlopeAngleDeg\":30")),
						Label + TEXT(" 未保留逐轮最大坡角覆盖 30°"));
					AddCheck(Json.Contains(Index == 0 ? TEXT("\"maxSlopeAngleDeg\":45") : TEXT("\"maxSlopeAngleDeg\":60")),
						Label + TEXT(" 未保留全局最大坡角"));
				}
				else if (Index == 3)
				{
					AddCheck(Component->GetResolvedSettingsJson().Contains(TEXT("\"maxSlopeAngleDeg\":2")),
						Label + TEXT(" 未保留门控坡角 2°"));
				}

				const TArray<FCirrovaWheelState>& WheelStates = Component->GetWheelStates();
				AddCheck(WheelStates.Num() == 4, FString::Printf(TEXT("%s 轮数 %d != 4"), *Label, WheelStates.Num()));
				for (int32 WheelIndex = 0; WheelIndex < WheelStates.Num(); ++WheelIndex)
				{
					const FCirrovaWheelState& Wheel = WheelStates[WheelIndex];
					AddCheck(!Wheel.bCylinderProbeApproximate,
						FString::Printf(TEXT("%s.w%d 圆柱探针被标记为近似降级"), *Label, WheelIndex));
				}
				AddCheck(!Telemetry.bCylinderProbeApproximate, Label + TEXT(" 圆柱探针遥测为近似"));
				AddCheck(Telemetry.CylinderProbeFallbackCount == 0,
					FString::Printf(TEXT("%s 圆柱探针降级计数 %d != 0"), *Label, Telemetry.CylinderProbeFallbackCount));

				const int32 ContactCount = LatestContactCount(Harness, Index);
				AddMetric(VehicleMetricName(Index, TEXT("contact_count")), ContactCount);
				if (Index == 3)
				{
					AddCheck(ContactCount == 0,
						FString::Printf(TEXT("%s 超坡角车辆仍有 %d 个车轮接地"), *Label, ContactCount));
				}
				else
				{
					AddCheck(ContactCount >= 2,
						FString::Printf(TEXT("%s 未正常接地（%d）"), *Label, ContactCount));
				}
			}
			Complete(TEXT("圆柱真凸包无降级输出、版本隔离与坡角门控行为验证通过"));
		}
	};
#pragma endregion

#pragma region T101 ProbeFiltersPerWheel
	/** 逐轮探针模式覆盖与接触过滤/忽略 Actor 验证。 */
	class FJoltT101Scenario final : public FScenarioBase
	{
	public:
		FJoltT101Scenario() : FScenarioBase(TEXT("T101"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FVector Origin = Harness.GetTestOrigin();
			const FTransform Ground = Harness.MakeFlatGround(Origin, 200.0f);
			Harness.SpawnGround(Ground);
			ACirrovaTestDynamicBox* Decoy = Harness.SpawnDynamicBox(
				FTransform(FQuat::Identity, Origin + FVector(2500.0f, 2500.0f, 25.0f)),
				FVector(50.0f, 50.0f, 25.0f),
				200.0f,
				1.0f,
				1.0f);

			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.ProbeMode = ECirrovaWheelProbeMode::Cylinder;
			Setup.CustomizeComponent = [Decoy](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.WheelTraceChannel = ECC_Visibility;
				if (Decoy) { Vehicle.AddActorToIgnore(Decoy); }
				for (int32 Index = 0; Index < Vehicle.WheelConfigs.Num(); ++Index)
				{
					FCirrovaWheelSlotConfig& Slot = Vehicle.WheelConfigs[Index].Slot;
					if (Index == 0)
					{
						Slot.bProbeModeInherit = ECirrovaInheritBool::Disabled;
						Slot.ProbeModeOverride = ECirrovaWheelProbeMode::Ray;
					}
					else if (Index == 1)
					{
						Slot.bProbeModeInherit = ECirrovaInheritBool::Disabled;
						Slot.ProbeModeOverride = ECirrovaWheelProbeMode::Sphere;
					}
					else
					{
						Slot.bProbeModeInherit = ECirrovaInheritBool::Inherit;
					}
				}
			};
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			if (Vehicle) { Vehicle->SetInputs(0.2f, 0.0f, 0.0f, 1); }
			Harness.SetVehicleLabel(0, TEXT("probe_filters"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.2f) { return; }
			CheckLatestAndTelemetry(Harness, 0, TEXT("filtered"));
			AddCheck(LatestContactCount(Harness, 0) >= 3, TEXT("过滤配置下未稳定接地"));
			if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, 0))
			{
				FString Error;
				AddCheck(Component->ValidateResolvedSettings(Error), TEXT("过滤/逐轮探针配置校验失败"));
				AddCheck(Component->WheelTraceChannel == ECC_Visibility, TEXT("车轮接触通道未保留"));
				AddCheck(Component->ActorsToIgnore.Num() == 1, TEXT("忽略 Actor 列表未保留"));
				AddCheck(Component->GetWheelStates().Num() == 4, TEXT("轮数不为 4"));
				AddMetric(TEXT("ignored_actor_count"), Component->ActorsToIgnore.Num());
			}
			Complete(TEXT("逐轮探针模式覆盖与接触过滤/忽略 Actor 验证通过"));
		}
	};
#pragma endregion

#pragma region T102 WheelOrientationBasis
	/** 显式车轮基向量与正交化输出验证。 */
	class FJoltT102Scenario final : public FScenarioBase
	{
	public:
		FJoltT102Scenario() : FScenarioBase(TEXT("T102"), 15.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup BaseSetup;
			BaseSetup.bEnableAerodynamics = false;
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -8.0f), BaseSetup);

			FCirrovaTestVehicleSetup BasisSetup;
			BasisSetup.bEnableAerodynamics = false;
			BasisSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (FCirrovaWheelConfig& Config : Vehicle.WheelConfigs)
				{
					Config.Slot.bOverrideWheelBasis = true;
					Config.Slot.WheelUpLocal = FVector(0.08f, 0.0f, 0.996f);
					Config.Slot.WheelForwardLocal = FVector(0.985f, 0.17f, 0.0f);
					Config.Slot.SteeringAxisLocal = FVector(0.0f, 0.0f, 1.0f);
				}
			};
			Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 8.0f), BasisSetup);
			for (int32 Index = 0; Index < 2; ++Index)
			{
				if (ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index))
				{
					Vehicle->SetInputs(0.4f, 0.0f, 0.0f, 1);
				}
				Harness.SetVehicleLabel(Index, Index == 0 ? TEXT("legacy_basis") : TEXT("explicit_basis"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Elapsed < 1.2f) { return; }
			for (int32 Index = 0; Index < 2; ++Index)
			{
				const FString Label = FString::Printf(TEXT("v%d"), Index);
				CheckLatestAndTelemetry(Harness, Index, Label);
				AddCheck(LatestContactCount(Harness, Index) >= 2, Label + TEXT(" 未接地"));
			}
			if (UCirrovaVehicleComponent* Component = GetTestComponent(Harness, 1))
			{
				FString Error;
				AddCheck(Component->ValidateResolvedSettings(Error), TEXT("显式轮基配置校验失败"));
				const TArray<FCirrovaWheelState>& Wheels = Component->GetWheelStates();
				if (Wheels.Num() > 0)
				{
					const FCirrovaWheelState& Wheel = Wheels[0];
					const FVector ActorUp = Harness.GetVehicle(1) ? Harness.GetVehicle(1)->GetActorUpVector() : FVector::UpVector;
					const bool bBasisFinite = IsFiniteJoltVector(Wheel.WheelUpWorld)
						&& IsFiniteJoltVector(Wheel.WheelForwardWorld)
						&& IsFiniteJoltVector(Wheel.WheelSpinAxisWorld)
						&& IsFiniteJoltVector(Wheel.LongitudinalAxis)
						&& IsFiniteJoltVector(Wheel.LateralAxis);
					AddCheck(bBasisFinite, TEXT("显式轮基输出非有限"));
					AddCheck(FMath::Abs(Wheel.WheelUpWorld.Size() - 1.0f) < 0.1f, TEXT("显式上方向未归一"));
					AddCheck(FMath::Abs(Wheel.WheelForwardWorld.Size() - 1.0f) < 0.1f, TEXT("显式前向未归一"));
					AddCheck(FMath::Abs(FVector::DotProduct(Wheel.WheelUpWorld, Wheel.WheelForwardWorld)) < 0.2f,
						TEXT("显式轮基未正交化"));
					const float UpDot = FMath::Abs(FVector::DotProduct(Wheel.WheelUpWorld, ActorUp));
					AddMetric(TEXT("basis_up_dot_actor_up"), UpDot);
					AddCheck(UpDot < 0.9995f, TEXT("外倾覆盖未反映到轮上方向"));
				}
			}
			Complete(TEXT("显式车轮基向量/前束外倾运行有限且输出反映覆盖"));
		}
	};
#pragma endregion

} // namespace

namespace CirrovaTest
{
	TUniquePtr<FCirrovaTestScenario> CreateJoltScenarioPart1(const FString& Name)
	{
		if (Name == TEXT("T83")) { return MakeUnique<FJoltT83Scenario>(); }
		if (Name == TEXT("T84")) { return MakeUnique<FJoltT84Scenario>(); }
		if (Name == TEXT("T85")) { return MakeUnique<FJoltT85Scenario>(); }
		if (Name == TEXT("T86")) { return MakeUnique<FJoltT86Scenario>(); }
		if (Name == TEXT("T87")) { return MakeUnique<FJoltT87Scenario>(); }
		if (Name == TEXT("T88")) { return MakeUnique<FJoltT88Scenario>(); }
		if (Name == TEXT("T89")) { return MakeUnique<FJoltT89Scenario>(); }
		if (Name == TEXT("T90")) { return MakeUnique<FJoltT90Scenario>(); }
		if (Name == TEXT("T91")) { return MakeUnique<FJoltT91Scenario>(); }
		if (Name == TEXT("T92")) { return MakeUnique<FJoltT92Scenario>(); }
		if (Name == TEXT("T93")) { return MakeUnique<FJoltT93Scenario>(); }
		if (Name == TEXT("T94")) { return MakeUnique<FJoltT94Scenario>(); }
		if (Name == TEXT("T95")) { return MakeUnique<FJoltT95Scenario>(); }
		if (Name == TEXT("T96")) { return MakeUnique<FJoltT96Scenario>(); }
		if (Name == TEXT("T97")) { return MakeUnique<FJoltT97Scenario>(); }
		if (Name == TEXT("T98")) { return MakeUnique<FJoltT98Scenario>(); }
		if (Name == TEXT("T99")) { return MakeUnique<FJoltT99Scenario>(); }
		if (Name == TEXT("T100")) { return MakeUnique<FJoltT100Scenario>(); }
		if (Name == TEXT("T101")) { return MakeUnique<FJoltT101Scenario>(); }
		if (Name == TEXT("T102")) { return MakeUnique<FJoltT102Scenario>(); }
		return nullptr;
	}
}
