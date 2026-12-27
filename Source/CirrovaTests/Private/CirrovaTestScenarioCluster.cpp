#include "CirrovaTestScenarios.h"

#include "CirrovaTestGround.h"
#include "CirrovaTestSupport.h"
#include "CirrovaTestVehicle.h"
#include "Components/BoxComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "PhysicsEngine/BodyInstance.h"

using namespace CirrovaTestSupport;

namespace
{
	float ClusterLatestSpeedMps(FCirrovaTestHarness& Harness, const int32 VehicleIndex)
	{
		const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(VehicleIndex);
		return Latest ? static_cast<float>(Latest->Velocity.Size() * 0.01) : 0.0f;
	}

	/**
	 * 生成 Cluster Union 运动学锚定地面：根为 UClusterUnionComponent，盒体子件加入集群后锁定。
	 * 该地面不是单粒子物理代理，用于验证地面原生悬挂约束回退到射线弹簧力。
	 */
	AActor* SpawnClusterUnionGround(UWorld* World, const FTransform& Transform, const FVector& HalfExtentCm)
	{
		if (!World) { return nullptr; }

		AActor* Actor = World->SpawnActorDeferred<AActor>(
			AActor::StaticClass(),
			Transform,
			nullptr,
			nullptr,
			ESpawnActorCollisionHandlingMethod::AlwaysSpawn
		);
		if (!Actor) { return nullptr; }

		UCirrovaTestClusterUnionComponent* Root = NewObject<UCirrovaTestClusterUnionComponent>(
			Actor,
			TEXT("ClusterGroundRoot")
		);
		Root->SetMobility(EComponentMobility::Movable);
		Root->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
		Root->SetCollisionObjectType(ECC_WorldStatic);
		Root->SetCollisionResponseToAllChannels(ECR_Block);
		Root->SetGenerateOverlapEvents(false);
		Root->SetCanEverAffectNavigation(false);
		Root->SetReportedMassKg(100.0f);
		Actor->SetRootComponent(Root);
		Root->SetWorldTransform(Transform, false, nullptr, ETeleportType::ResetPhysics);
		Root->RegisterComponent();

		UBoxComponent* Box = NewObject<UBoxComponent>(Actor, TEXT("ClusterGroundBox"));
		Box->SetMobility(EComponentMobility::Movable);
		Box->SetupAttachment(Root);
		Box->SetBoxExtent(HalfExtentCm);
		Box->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
		Box->SetCollisionObjectType(ECC_WorldStatic);
		Box->SetCollisionResponseToAllChannels(ECR_Block);
		Box->SetGenerateOverlapEvents(false);
		Box->SetCanEverAffectNavigation(false);
		Box->BodyInstance.LinearDamping = 0.0f;
		Box->BodyInstance.AngularDamping = 0.0f;
		Box->BodyInstance.SetMassOverride(100.0f, true);
		Box->SetSimulatePhysics(true);
		Box->RegisterComponent();
		Actor->FinishSpawning(Transform);

		// 物理状态已创建：子盒体加入集群后锁定为锚定运动学地面。
		Root->AddComponentToCluster(Box, {}, true);
		Root->SetSimulatePhysics(false);
		Root->SetGravityEnabled(false);
		return Actor;
	}

#pragma region T64 Cluster Union 物理根

	/**
	 * Cluster Union 复合底盘作为物理根。
	 *
	 * v0 在静态单粒子地面上验证静置载荷、原生悬挂/轮胎约束、驱动、物理根粒子重建后的
	 * 约束重绑与二次驱动；v1 停放在动态盒体地面，验证动态单粒子地面；v2 停放在
	 * Cluster Union 地面上，验证非单粒子地面的射线弹簧回退。
	 */
	class FT64ClusterUnionRootScenario final : public FCirrovaTestScenario
	{
	public:
		FT64ClusterUnionRootScenario() : FCirrovaTestScenario(TEXT("T64"), 20.0f) {}

		~FT64ClusterUnionRootScenario() override
		{
			if (ClusterGroundActor.IsValid())
			{
				ClusterGroundActor->Destroy();
				ClusterGroundActor.Reset();
			}
			RestoreClusterOverrideCvar();
		}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			// 引擎默认关闭：单粒子粒子提升为 Cluster 类型后才能通过 AddComponentToCluster 加入集群。
			if (IConsoleVariable* OverrideCvar = IConsoleManager::Get().FindConsoleVariable(
				TEXT("p.Chaos.EnableOverrideSingleParticleTypeToCluster")))
			{
				bOverrideCvarCaptured = true;
				OriginalOverrideCvar = OverrideCvar->GetInt();
				OverrideCvar->Set(1, ECVF_SetByCode);
			}

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			const FVector Origin = Harness.GetTestOrigin();

			FCirrovaTestVehicleSetup ClusterSetup;
			ClusterSetup.bUseClusterUnionRoot = true;
			ClusterSetup.bEnableAerodynamics = false;

			// v0：静态单粒子地面上的 Cluster Union 复合底盘。
			ACirrovaTestVehicle* V0 = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 0.0f), ClusterSetup);
			AddCheck(V0 != nullptr, TEXT("v0 Cluster Union 载具创建失败"));
			Harness.SetVehicleLabel(0, TEXT("cluster_root_static"));

			// v1：动态盒体地面（半尺寸 400×300×25 cm，质量 8000 kg，底面贴地、顶面 Z=50 cm）。
			const FVector BoxCenter(Origin.X + 3000.0f, Origin.Y, 25.0f);
			const FVector BoxHalfExtent(400.0f, 300.0f, 25.0f);
			Harness.SpawnDynamicBox(FTransform(FQuat::Identity, BoxCenter), BoxHalfExtent, 8000.0f, 1.0f, 1.0f);
			const FTransform DynamicTop(
				FQuat::Identity,
				FVector(BoxCenter.X, BoxCenter.Y, BoxCenter.Z + BoxHalfExtent.Z - 50.0f)
			);
			ACirrovaTestVehicle* V1 = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(DynamicTop, 0.02f), ClusterSetup);
			AddCheck(V1 != nullptr, TEXT("v1 动态盒体地面载具创建失败"));
			Harness.SetVehicleLabel(1, TEXT("dynamic_box_ground"));

			// v2：Cluster Union 地面（运动学锚定，顶面 Z=40 cm）。
			const FVector ClusterGroundCenter(Origin.X - 3000.0f, Origin.Y, 20.0f);
			const FVector ClusterGroundHalfExtent(500.0f, 400.0f, 20.0f);
			AActor* GroundActor = SpawnClusterUnionGround(
				Harness.GetWorld(),
				FTransform(FQuat::Identity, ClusterGroundCenter),
				ClusterGroundHalfExtent
			);
			ClusterGroundActor = GroundActor;
			AddCheck(GroundActor != nullptr, TEXT("v2 Cluster Union 地面创建失败"));
			if (GroundActor)
			{
				const FTransform ClusterTop(
					FQuat::Identity,
					FVector(ClusterGroundCenter.X, ClusterGroundCenter.Y,
						ClusterGroundCenter.Z + ClusterGroundHalfExtent.Z - 50.0f)
				);
				ACirrovaTestVehicle* V2 = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(ClusterTop, 0.02f), ClusterSetup);
				AddCheck(V2 != nullptr, TEXT("v2 Cluster Union 地面载具创建失败"));
				Harness.SetVehicleLabel(2, TEXT("cluster_ground_fallback"));
			}
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* MainVehicle = Harness.GetVehicle(0);
			if (!MainVehicle)
			{
				AddFailure(TEXT("v0 载具创建失败"));
				Complete(TEXT(""));
				return;
			}
			const int32 VehicleCount = Harness.GetVehicleCount();

			// 首个物理步同步后把集群根质量固定为 1000 kg（子件质量之和已为 1000 kg 时无变化）。
			if (!bMassApplied && Elapsed >= 0.25f)
			{
				bMassApplied = true;
				for (int32 Index = 0; Index < VehicleCount; ++Index)
				{
					ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(Index);
					if (UClusterUnionComponent* Root = Vehicle ? Vehicle->GetClusterUnionRoot() : nullptr)
					{
						if (Index == 0)
						{
							if (const UCirrovaTestClusterUnionComponent* TestRoot =
								Cast<UCirrovaTestClusterUnionComponent>(Root))
							{
								AddMetric(TEXT("v0_physics_particle_mass_before_override_kg"), TestRoot->GetPhysicsObjectMassKg());
							}
						}
						Root->SetMassOverrideInKg(NAME_None, 1000.0f, true);
					}
				}
			}

			if (!bStaticChecked && Elapsed >= 3.0f)
			{
				bStaticChecked = true;
				TickStaticChecks(Harness, MainVehicle, VehicleCount);
			}

			if (bStaticChecked && !bDriveChecked && Elapsed >= DriveStartTime + 1.4f)
			{
				bDriveChecked = true;
				TickDriveChecks(Harness, MainVehicle);
				MainVehicle->SetInputs(0.0f, 0.0f, 1.0f, 0);
			}

			if (bDriveChecked && !bRebindDone && Elapsed >= DriveStartTime + 1.6f)
			{
				bRebindDone = true;
				MainVehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
				MainVehicle->RecreateClusterUnionPhysics();
				MainVehicle->ZeroMotion();
				RebindDoneTime = Elapsed;
				AddMetric(TEXT("rebind_triggered"), 1.0);
			}

			if (bRebindDone && !bRebindSettleChecked && Elapsed >= RebindDoneTime + 1.8f)
			{
				bRebindSettleChecked = true;
				TickRebindChecks(Harness, MainVehicle, VehicleCount);
			}

			if (bRebindSettleChecked && !bRebindDriveChecked && Elapsed >= RebindDriveStartTime + 1.2f)
			{
				bRebindDriveChecked = true;
				TickRebindDriveChecks(Harness, MainVehicle);
				FinalizeScenario();
			}
		}

	private:
		void TickStaticChecks(FCirrovaTestHarness& Harness, ACirrovaTestVehicle* MainVehicle, const int32 VehicleCount)
		{
			const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(0);
			AddCheck(!Samples.IsEmpty(), TEXT("v0 未采集到遥测"));
			if (Samples.IsEmpty())
			{
				Complete(TEXT(""));
				return;
			}

			const double End = Samples.Last().Time;
			const double Start = FMath::Max(0.0, End - 1.0);
			const FVehicleStat Stat = ComputeVehicleStat(Samples, Start, End, FVector::UpVector);
			AddCheck(Stat.Count >= 30, FString::Printf(TEXT("v0 静置测量窗口样本不足：%d"), Stat.Count));
			AddCheck(Stat.bAllFinite, TEXT("v0 静置遥测出现非有限值"));
			AddCheck(Stat.MeanSpeed < 0.1f, FString::Printf(TEXT("v0 静置平均速度 %.3f m/s 过大"), Stat.MeanSpeed));
			AddCheck(Stat.MaxAbsVerticalSpeed < 0.06f, FString::Printf(TEXT("v0 静置垂直速度 %.3f m/s 过大"), Stat.MaxAbsVerticalSpeed));
			AddCheck(Stat.MaxTiltDegrees < 3.0f, FString::Printf(TEXT("v0 静置最大倾角 %.2f 度"), Stat.MaxTiltDegrees));

			const float DriftXy = static_cast<float>((Stat.EndLocation - Stat.StartLocation).Size2D()) * 0.01f;
			const float DriftZ = FMath::Abs(Stat.EndLocation.Z - Stat.StartLocation.Z) * 0.01f;
			AddCheck(DriftXy < 0.05f, FString::Printf(TEXT("v0 静置水平漂移 %.3f m 过大"), DriftXy));
			AddCheck(DriftZ < 0.02f, FString::Printf(TEXT("v0 静置垂直漂移 %.3f m 过大"), DriftZ));

			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
			AddCheck(Latest != nullptr, TEXT("v0 缺少最新采样"));
			AddCheck(Latest && Latest->bGrounded, TEXT("v0 静置未接地"));
			AddCheck(Latest && Latest->bTireCoupling, TEXT("v0 轮胎未以求解器约束耦合"));
			AddCheck(Latest && Latest->Wheels.Num() == 4, TEXT("v0 车轮遥测数量不是 4"));

			UCirrovaVehicleComponent* Component = MainVehicle->GetVehicleComponent();
			const UClusterUnionComponent* Root = MainVehicle->GetClusterUnionRoot();
			AddCheck(MainVehicle->UsesClusterUnionRoot(), TEXT("v0 未启用 Cluster Union 根"));
			AddCheck(MainVehicle->GetRootComponent() == Root, TEXT("v0 根组件不是 Cluster Union 组件"));
			AddCheck(Root && Root->HasValidPhysicsState(), TEXT("v0 Cluster Union 根物理状态无效"));
			AddCheck(Root && Root->GetPhysicsObjectById(0) != nullptr, TEXT("v0 Cluster Union 根物理对象未解析"));
			AddCheck(Component && Component->GetVehicleTelemetry().bValid, TEXT("v0 组件遥测无效（根粒子未初始化）"));
			AddCheck(Component && Component->GetVehicleTelemetry().bGrounded, TEXT("v0 组件遥测未接地"));

			const float ChassisMass = MainVehicle->GetChassisMass();
			const float BodyMass = MainVehicle->GetBodyMass();
			AddMetric(TEXT("v0_chassis_mass_kg"), ChassisMass);
			AddMetric(TEXT("v0_body_mass_kg"), BodyMass);
			AddCheck(ChassisMass > 900.0f && ChassisMass < 1100.0f,
				FString::Printf(TEXT("v0 底盘质量 %.1f kg 偏离 1000 kg"), ChassisMass));
			AddCheck(BodyMass > 900.0f && BodyMass < 1100.0f,
				FString::Printf(TEXT("v0 物理体质量 %.1f kg 偏离 1000 kg"), BodyMass));
			if (const UCirrovaTestClusterUnionComponent* TestRoot = Cast<UCirrovaTestClusterUnionComponent>(Root))
			{
				const float ParticleMass = TestRoot->GetPhysicsObjectMassKg();
				AddMetric(TEXT("v0_physics_particle_mass_kg"), ParticleMass);
				AddCheck(ParticleMass > 900.0f && ParticleMass < 1100.0f,
					FString::Printf(TEXT("v0 集群粒子质量 %.1f kg 偏离 1000 kg"), ParticleMass));
			}
			AddCheck(Harness.GetRegisteredVehicleCount() == VehicleCount,
				FString::Printf(TEXT("调度器注册载具数量 %d != %d"), Harness.GetRegisteredVehicleCount(), VehicleCount));
			AddCheck(Harness.GetActiveWheelConstraintCount() == 4 * VehicleCount,
				FString::Printf(TEXT("活动轮胎约束数量 %d != %d"), Harness.GetActiveWheelConstraintCount(), 4 * VehicleCount));

			float LoadSum = 0.0f;
			float SpringSum = 0.0f;
			float NativeSum = 0.0f;
			float AppliedSum = 0.0f;
			for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
			{
				const FWheelStat WheelStat = ComputeWheelStat(Samples, WheelIndex, Start, End);
				AddCheck(WheelStat.Count > 0, WheelMetricName(WheelIndex, TEXT("no_samples")));
				if (WheelStat.Count <= 0) { continue; }

				AddCheck(WheelStat.ContactFraction > 0.95f,
					FString::Printf(TEXT("v0 车轮 %d 接地比例 %.3f"), WheelIndex, WheelStat.ContactFraction));
				AddCheck(WheelStat.NativeFraction > 0.95f,
					FString::Printf(TEXT("v0 车轮 %d 原生悬挂生效比例 %.3f"), WheelIndex, WheelStat.NativeFraction));
				AddCheck(WheelStat.ConstraintFraction > 0.95f,
					FString::Printf(TEXT("v0 车轮 %d 约束长度使用比例 %.3f"), WheelIndex, WheelStat.ConstraintFraction));
				AddCheck(WheelStat.AppliedFraction > 0.95f,
					FString::Printf(TEXT("v0 车轮 %d 轮胎约束启用比例 %.3f"), WheelIndex, WheelStat.AppliedFraction));
				AddCheck(WheelStat.ClampFraction < 0.05f,
					FString::Printf(TEXT("v0 车轮 %d 压缩速度钳制比例 %.3f"), WheelIndex, WheelStat.ClampFraction));
				AddCheck(WheelStat.MeanLoad > 1900.0f && WheelStat.MeanLoad < 3100.0f,
					FString::Printf(TEXT("v0 车轮 %d 平均法向载荷 %.1f N"), WheelIndex, WheelStat.MeanLoad));
				AddCheck(WheelStat.MeanSpring > 0.24f && WheelStat.MeanSpring < 0.33f,
					FString::Printf(TEXT("v0 车轮 %d 平均弹簧长度 %.4f m"), WheelIndex, WheelStat.MeanSpring));

				AddMetric(WheelMetricName(WheelIndex, TEXT("mean_load_n")), WheelStat.MeanLoad);
				AddMetric(WheelMetricName(WheelIndex, TEXT("mean_spring_m")), WheelStat.MeanSpring);
				LoadSum += WheelStat.MeanLoad;
				SpringSum += WheelStat.MeanSpring;
				NativeSum += WheelStat.NativeFraction;
				AppliedSum += WheelStat.AppliedFraction;
			}

			StaticLoadSum = LoadSum;
			AddCheck(LoadSum > 8500.0f && LoadSum < 11500.0f,
				FString::Printf(TEXT("v0 总法向载荷 %.0f N 未支撑 1000 kg"), LoadSum));
			AddMetric(TEXT("v0_mean_load_total_n"), LoadSum);
			AddMetric(TEXT("v0_mean_spring_avg_m"), SpringSum / 4.0f);
			AddMetric(TEXT("v0_native_fraction"), NativeSum / 4.0f);
			AddMetric(TEXT("v0_tire_constraint_fraction"), AppliedSum / 4.0f);
			AddMetric(TEXT("v0_drift_xy_m"), DriftXy);
			AddMetric(TEXT("v0_drift_z_m"), DriftZ);
			AddMetric(TEXT("registered_vehicles"), Harness.GetRegisteredVehicleCount());
			AddMetric(TEXT("active_wheel_constraints"), Harness.GetActiveWheelConstraintCount());

			if (VehicleCount >= 2)
			{
				CheckParkedGroundVehicle(Harness, 1, TEXT("v1"), ESavedGroundExpectation::NativeSupported);
			}
			if (VehicleCount >= 3)
			{
				// Cluster Union 地面由单粒子子盒体组成：子体属于集群层级，不能作为原生悬挂支持地面，
				// 必须走射线弹簧回退并给出告警/标志。
				CheckParkedGroundVehicle(Harness, 2, TEXT("v2"), ESavedGroundExpectation::UnsupportedFallback);
			}

			MainVehicle->SetInputs(0.7f, 0.0f, 0.0f, 1);
			DriveStartTime = Elapsed;
			const FCirrovaTestVehicleSample& StartSample = Samples.Last();
			DriveStartLocation = StartSample.Location;
			DriveStartRotation = StartSample.Rotation;
			DriveStartWheelAngles.Reset();
			for (const FCirrovaWheelState& Wheel : StartSample.Wheels)
			{
				DriveStartWheelAngles.Add(Wheel.WheelAngleRad);
			}
		}

		enum class ESavedGroundExpectation
		{
			NativeSupported,
			UnsupportedFallback,
			AnyFinite,
		};

		void CheckParkedGroundVehicle(
			FCirrovaTestHarness& Harness,
			const int32 VehicleIndex,
			const TCHAR* Label,
			const ESavedGroundExpectation Expectation
		)
		{
			const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(VehicleIndex);
			AddCheck(!Samples.IsEmpty(), FString::Printf(TEXT("%s 未采集到遥测"), Label));
			if (Samples.IsEmpty()) { return; }

			const double End = Samples.Last().Time;
			const double Start = FMath::Max(0.0, End - 1.0);
			const FVehicleStat Stat = ComputeVehicleStat(Samples, Start, End, FVector::UpVector);
			AddCheck(Stat.Count >= 30, FString::Printf(TEXT("%s 静置测量窗口样本不足：%d"), Label, Stat.Count));
			AddCheck(Stat.bAllFinite, FString::Printf(TEXT("%s 遥测出现非有限值"), Label));
			AddCheck(Stat.MeanSpeed < 0.2f, FString::Printf(TEXT("%s 静置平均速度 %.3f m/s 过大"), Label, Stat.MeanSpeed));
			AddCheck(Stat.MaxTiltDegrees < 5.0f, FString::Printf(TEXT("%s 最大倾角 %.2f 度"), Label, Stat.MaxTiltDegrees));

			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(VehicleIndex);
			AddCheck(Latest && Latest->bGrounded, FString::Printf(TEXT("%s 未接地"), Label));
			AddCheck(Latest && Latest->bTireCoupling, FString::Printf(TEXT("%s 轮胎未以求解器约束耦合"), Label));
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(VehicleIndex);
			UCirrovaVehicleComponent* Component = Vehicle ? Vehicle->GetVehicleComponent() : nullptr;
			AddCheck(Component && Component->GetVehicleTelemetry().bValid, FString::Printf(TEXT("%s 组件遥测无效"), Label));

			float LoadSum = 0.0f;
			float NativeAvg = 0.0f;
			float AppliedAvg = 0.0f;
			float ContactAvg = 0.0f;
			int32 WheelSamples = 0;
			int32 UnsupportedWheelCount = 0;
			for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
			{
				const FWheelStat WheelStat = ComputeWheelStat(Samples, WheelIndex, Start, End);
				AddCheck(WheelStat.Count > 0, FString::Printf(TEXT("%s 车轮 %d 无采样"), Label, WheelIndex));
				if (WheelStat.Count <= 0) { continue; }
				AddCheck(FMath::IsFinite(WheelStat.MeanLoad) && FMath::IsFinite(WheelStat.MeanSpring),
					FString::Printf(TEXT("%s 车轮 %d 载荷或弹簧非有限"), Label, WheelIndex));
				AddCheck(WheelStat.ContactFraction > 0.85f,
					FString::Printf(TEXT("%s 车轮 %d 接地比例 %.3f"), Label, WheelIndex, WheelStat.ContactFraction));
				AddCheck(WheelStat.AppliedFraction > 0.85f,
					FString::Printf(TEXT("%s 车轮 %d 轮胎约束启用比例 %.3f"), Label, WheelIndex, WheelStat.AppliedFraction));
				if (Latest && Latest->Wheels.IsValidIndex(WheelIndex)
					&& Latest->Wheels[WheelIndex].bGroundProxyUnsupported
					&& !Latest->Wheels[WheelIndex].bNativeSuspensionActive)
				{
					++UnsupportedWheelCount;
				}
				LoadSum += WheelStat.MeanLoad;
				NativeAvg += WheelStat.NativeFraction;
				AppliedAvg += WheelStat.AppliedFraction;
				ContactAvg += WheelStat.ContactFraction;
				++WheelSamples;
			}

			if (WheelSamples > 0)
			{
				const float InvSamples = 1.0f / static_cast<float>(WheelSamples);
				NativeAvg *= InvSamples;
				AppliedAvg *= InvSamples;
				ContactAvg *= InvSamples;
			}
			AddCheck(LoadSum > 8000.0f && LoadSum < 12500.0f,
				FString::Printf(TEXT("%s 总法向载荷 %.0f N 异常"), Label, LoadSum));
			if (Expectation == ESavedGroundExpectation::NativeSupported)
			{
				AddCheck(NativeAvg > 0.85f,
					FString::Printf(TEXT("%s 原生悬挂生效比例 %.3f 应接近 1"), Label, NativeAvg));
			}
			else if (Expectation == ESavedGroundExpectation::UnsupportedFallback)
			{
				AddCheck(NativeAvg < 0.05f,
					FString::Printf(TEXT("%s 非单粒子/集群地面不应使用原生悬挂：%.3f"), Label, NativeAvg));
				AddCheck(UnsupportedWheelCount == 4,
					FString::Printf(TEXT("%s 未对所有车轮标记地面代理不支持回退：%d/4"), Label, UnsupportedWheelCount));
				AddCheck(Component && Component->HasGroundProxyFallbackWarning(),
					FString::Printf(TEXT("%s 未记录不支持地面代理回退告警"), Label));
			}

			AddMetric(FString::Printf(TEXT("%s_load_sum_n"), Label), LoadSum);
			AddMetric(FString::Printf(TEXT("%s_native_fraction"), Label), NativeAvg);
			AddMetric(FString::Printf(TEXT("%s_tire_constraint_fraction"), Label), AppliedAvg);
			AddMetric(FString::Printf(TEXT("%s_contact_fraction"), Label), ContactAvg);
			AddMetric(FString::Printf(TEXT("%s_ground_proxy_unsupported_wheels"), Label), UnsupportedWheelCount);
		}

		void TickDriveChecks(FCirrovaTestHarness& Harness, ACirrovaTestVehicle* MainVehicle)
		{
			const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(0);
			AddCheck(!Samples.IsEmpty(), TEXT("v0 驱动阶段无采样"));
			if (Samples.IsEmpty()) { return; }

			const FCirrovaTestVehicleSample& Latest = Samples.Last();
			const double End = Latest.Time;
			const double WindowStart = DriveStartTime + 0.2;
			const FVector Forward = DriveStartRotation.GetAxisX().GetSafeNormal2D();
			const float Displacement = static_cast<float>(
				FVector::DotProduct(Latest.Location - DriveStartLocation, Forward) * 0.01
			);
			const float Speed = ClusterLatestSpeedMps(Harness, 0);

			DriveDisplacementM = Displacement;
			AddCheck(Displacement > 1.0f,
				FString::Printf(TEXT("v0 油门 1.4 s 前向位移 %.3f m 过小"), Displacement));
			AddCheck(FMath::IsFinite(Speed) && Speed > 1.0f,
				FString::Printf(TEXT("v0 驱动速度 %.3f m/s 过低或非有限"), Speed));
			AddCheck(Latest.bGrounded, TEXT("v0 驱动阶段未接地"));
			AddCheck(Latest.bTireCoupling, TEXT("v0 驱动阶段轮胎未以求解器约束耦合"));
			AddCheck(Latest.Wheels.Num() == 4, TEXT("v0 驱动阶段车轮遥测数量不是 4"));

			const FVehicleStat Stat = ComputeVehicleStat(Samples, WindowStart, End, FVector::UpVector);
			AddCheck(Stat.bAllFinite, TEXT("v0 驱动阶段出现非有限值"));
			AddCheck(Stat.MaxTiltDegrees < 10.0f, FString::Printf(TEXT("v0 驱动最大倾角 %.2f 度"), Stat.MaxTiltDegrees));
			AddCheck(Stat.MaxAbsVerticalSpeed < 1.0f,
				FString::Printf(TEXT("v0 驱动最大垂直速度 %.2f m/s"), Stat.MaxAbsVerticalSpeed));

			float NativeSum = 0.0f;
			float AppliedSum = 0.0f;
			float ContactSum = 0.0f;
			for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
			{
				const FWheelStat WheelStat = ComputeWheelStat(Samples, WheelIndex, WindowStart, End);
				AddCheck(WheelStat.Count > 0, WheelMetricName(WheelIndex, TEXT("drive_no_samples")));
				if (WheelStat.Count <= 0) { continue; }

				AddCheck(WheelStat.ContactFraction > 0.85f,
					FString::Printf(TEXT("v0 驱动车轮 %d 接地比例 %.3f"), WheelIndex, WheelStat.ContactFraction));
				AddCheck(WheelStat.NativeFraction > 0.85f,
					FString::Printf(TEXT("v0 驱动车轮 %d 原生悬挂比例 %.3f"), WheelIndex, WheelStat.NativeFraction));
				AddCheck(WheelStat.AppliedFraction > 0.85f,
					FString::Printf(TEXT("v0 驱动车轮 %d 轮胎约束比例 %.3f"), WheelIndex, WheelStat.AppliedFraction));
				NativeSum += WheelStat.NativeFraction;
				AppliedSum += WheelStat.AppliedFraction;
				ContactSum += WheelStat.ContactFraction;

				if (Latest.Wheels.IsValidIndex(WheelIndex) && DriveStartWheelAngles.IsValidIndex(WheelIndex))
				{
					const float DeltaAngle = FMath::Abs(
						Latest.Wheels[WheelIndex].WheelAngleRad - DriveStartWheelAngles[WheelIndex]
					);
					AddCheck(DeltaAngle > 0.5f,
						FString::Printf(TEXT("v0 驱动车轮 %d 轮角累积 %.3f rad 过小"), WheelIndex, DeltaAngle));
					AddMetric(WheelMetricName(WheelIndex, TEXT("drive_angle_delta_rad")), DeltaAngle);
				}
			}

			AddMetric(TEXT("v0_drive_displacement_m"), Displacement);
			AddMetric(TEXT("v0_drive_speed_mps"), Speed);
			AddMetric(TEXT("v0_drive_max_tilt_deg"), Stat.MaxTiltDegrees);
			AddMetric(TEXT("v0_drive_native_fraction"), NativeSum * 0.25f);
			AddMetric(TEXT("v0_drive_tire_constraint_fraction"), AppliedSum * 0.25f);
			AddMetric(TEXT("v0_drive_contact_fraction"), ContactSum * 0.25f);
		}

		void TickRebindChecks(FCirrovaTestHarness& Harness, ACirrovaTestVehicle* MainVehicle, const int32 VehicleCount)
		{
			const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(0);
			AddCheck(!Samples.IsEmpty(), TEXT("v0 重建后无采样"));
			if (Samples.IsEmpty()) { return; }

			const double End = Samples.Last().Time;
			const double Start = FMath::Max(RebindDoneTime + 0.2, End - 0.8);
			const FVehicleStat Stat = ComputeVehicleStat(Samples, Start, End, FVector::UpVector);
			AddCheck(Stat.Count >= 15, FString::Printf(TEXT("v0 重建后测量窗口样本不足：%d"), Stat.Count));
			AddCheck(Stat.bAllFinite, TEXT("v0 重建后遥测出现非有限值"));
			AddCheck(Stat.MeanSpeed < 0.2f, FString::Printf(TEXT("v0 重建后平均速度 %.3f m/s 过大"), Stat.MeanSpeed));
			AddCheck(Stat.MaxAbsVerticalSpeed < 0.1f,
				FString::Printf(TEXT("v0 重建后垂直速度 %.3f m/s 过大"), Stat.MaxAbsVerticalSpeed));
			AddCheck(Stat.MaxTiltDegrees < 4.0f, FString::Printf(TEXT("v0 重建后最大倾角 %.2f 度"), Stat.MaxTiltDegrees));

			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
			AddCheck(Latest && Latest->bGrounded, TEXT("v0 重建后未接地"));
			AddCheck(Latest && Latest->bTireCoupling, TEXT("v0 重建后轮胎未以求解器约束耦合"));
			AddCheck(Latest && Latest->Wheels.Num() == 4, TEXT("v0 重建后车轮遥测数量不是 4"));

			UCirrovaVehicleComponent* Component = MainVehicle->GetVehicleComponent();
			const UClusterUnionComponent* Root = MainVehicle->GetClusterUnionRoot();
			AddCheck(Root && Root->HasValidPhysicsState(), TEXT("v0 重建后 Cluster Union 根物理状态无效"));
			AddCheck(Root && Root->GetPhysicsObjectById(0) != nullptr, TEXT("v0 重建后 Cluster Union 根物理对象未解析"));
			AddCheck(Component && Component->GetVehicleTelemetry().bValid, TEXT("v0 重建后组件遥测无效"));
			AddCheck(Component && Component->GetVehicleTelemetry().bGrounded, TEXT("v0 重建后组件遥测未接地"));
			AddCheck(Harness.GetRegisteredVehicleCount() == VehicleCount,
				FString::Printf(TEXT("重建后调度器注册载具数量 %d != %d"), Harness.GetRegisteredVehicleCount(), VehicleCount));
			AddCheck(Harness.GetActiveWheelConstraintCount() == 4 * VehicleCount,
				FString::Printf(TEXT("重建后活动轮胎约束数量 %d != %d"), Harness.GetActiveWheelConstraintCount(), 4 * VehicleCount));

			const float ChassisMass = MainVehicle->GetChassisMass();
			AddMetric(TEXT("v0_rebind_chassis_mass_kg"), ChassisMass);
			AddCheck(ChassisMass > 900.0f && ChassisMass < 1100.0f,
				FString::Printf(TEXT("v0 重建后底盘质量 %.1f kg 偏离 1000 kg"), ChassisMass));

			float LoadSum = 0.0f;
			float NativeSum = 0.0f;
			float AppliedSum = 0.0f;
			for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
			{
				const FWheelStat WheelStat = ComputeWheelStat(Samples, WheelIndex, Start, End);
				AddCheck(WheelStat.Count > 0, WheelMetricName(WheelIndex, TEXT("rebind_no_samples")));
				if (WheelStat.Count <= 0) { continue; }

				AddCheck(WheelStat.ContactFraction > 0.9f,
					FString::Printf(TEXT("v0 重建后车轮 %d 接地比例 %.3f"), WheelIndex, WheelStat.ContactFraction));
				AddCheck(WheelStat.NativeFraction > 0.9f,
					FString::Printf(TEXT("v0 重建后车轮 %d 原生悬挂比例 %.3f"), WheelIndex, WheelStat.NativeFraction));
				AddCheck(WheelStat.ConstraintFraction > 0.9f,
					FString::Printf(TEXT("v0 重建后车轮 %d 约束长度使用比例 %.3f"), WheelIndex, WheelStat.ConstraintFraction));
				AddCheck(WheelStat.AppliedFraction > 0.9f,
					FString::Printf(TEXT("v0 重建后车轮 %d 轮胎约束比例 %.3f"), WheelIndex, WheelStat.AppliedFraction));
				AddCheck(WheelStat.MeanLoad > 1900.0f && WheelStat.MeanLoad < 3100.0f,
					FString::Printf(TEXT("v0 重建后车轮 %d 平均法向载荷 %.1f N"), WheelIndex, WheelStat.MeanLoad));
				AddCheck(WheelStat.MeanSpring > 0.24f && WheelStat.MeanSpring < 0.33f,
					FString::Printf(TEXT("v0 重建后车轮 %d 平均弹簧长度 %.4f m"), WheelIndex, WheelStat.MeanSpring));

				AddMetric(WheelMetricName(WheelIndex, TEXT("rebind_mean_load_n")), WheelStat.MeanLoad);
				LoadSum += WheelStat.MeanLoad;
				NativeSum += WheelStat.NativeFraction;
				AppliedSum += WheelStat.AppliedFraction;
			}

			AddCheck(LoadSum > 8500.0f && LoadSum < 11500.0f,
				FString::Printf(TEXT("v0 重建后总法向载荷 %.0f N 异常"), LoadSum));
			AddMetric(TEXT("v0_rebind_mean_load_total_n"), LoadSum);
			AddMetric(TEXT("v0_rebind_native_fraction"), NativeSum * 0.25f);
			AddMetric(TEXT("v0_rebind_tire_constraint_fraction"), AppliedSum * 0.25f);

			MainVehicle->SetInputs(0.7f, 0.0f, 0.0f, 1);
			RebindDriveStartTime = Elapsed;
			if (Latest)
			{
				RebindDriveStartLocation = Latest->Location;
				RebindDriveStartRotation = Latest->Rotation;
				RebindDriveStartWheelAngles.Reset();
				for (const FCirrovaWheelState& Wheel : Latest->Wheels)
				{
					RebindDriveStartWheelAngles.Add(Wheel.WheelAngleRad);
				}
			}
		}

		void TickRebindDriveChecks(FCirrovaTestHarness& Harness, ACirrovaTestVehicle* MainVehicle)
		{
			const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(0);
			AddCheck(!Samples.IsEmpty(), TEXT("v0 重建后驱动阶段无采样"));
			if (Samples.IsEmpty()) { return; }

			const FCirrovaTestVehicleSample& Latest = Samples.Last();
			const double End = Latest.Time;
			const double WindowStart = RebindDriveStartTime + 0.2;
			const FVector Forward = RebindDriveStartRotation.GetAxisX().GetSafeNormal2D();
			const float Displacement = static_cast<float>(
				FVector::DotProduct(Latest.Location - RebindDriveStartLocation, Forward) * 0.01
			);
			const float Speed = ClusterLatestSpeedMps(Harness, 0);

			RebindDriveDisplacementM = Displacement;
			AddCheck(Displacement > 0.5f,
				FString::Printf(TEXT("v0 重建后油门 1.2 s 前向位移 %.3f m 过小"), Displacement));
			AddCheck(FMath::IsFinite(Speed) && Speed > 0.5f,
				FString::Printf(TEXT("v0 重建后驱动速度 %.3f m/s 过低或非有限"), Speed));
			AddCheck(Latest.bGrounded, TEXT("v0 重建后驱动阶段未接地"));
			AddCheck(Latest.bTireCoupling, TEXT("v0 重建后驱动阶段轮胎未以求解器约束耦合"));
			AddCheck(Latest.Wheels.Num() == 4, TEXT("v0 重建后驱动阶段车轮遥测数量不是 4"));

			const FVehicleStat Stat = ComputeVehicleStat(Samples, WindowStart, End, FVector::UpVector);
			AddCheck(Stat.bAllFinite, TEXT("v0 重建后驱动阶段出现非有限值"));
			AddCheck(Stat.MaxTiltDegrees < 10.0f,
				FString::Printf(TEXT("v0 重建后驱动最大倾角 %.2f 度"), Stat.MaxTiltDegrees));

			float NativeSum = 0.0f;
			float AppliedSum = 0.0f;
			float ContactSum = 0.0f;
			for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
			{
				const FWheelStat WheelStat = ComputeWheelStat(Samples, WheelIndex, WindowStart, End);
				AddCheck(WheelStat.Count > 0, WheelMetricName(WheelIndex, TEXT("rebind_drive_no_samples")));
				if (WheelStat.Count <= 0) { continue; }

				AddCheck(WheelStat.ContactFraction > 0.85f,
					FString::Printf(TEXT("v0 重建后驱动车轮 %d 接地比例 %.3f"), WheelIndex, WheelStat.ContactFraction));
				AddCheck(WheelStat.NativeFraction > 0.85f,
					FString::Printf(TEXT("v0 重建后驱动车轮 %d 原生悬挂比例 %.3f"), WheelIndex, WheelStat.NativeFraction));
				AddCheck(WheelStat.AppliedFraction > 0.85f,
					FString::Printf(TEXT("v0 重建后驱动车轮 %d 轮胎约束比例 %.3f"), WheelIndex, WheelStat.AppliedFraction));
				NativeSum += WheelStat.NativeFraction;
				AppliedSum += WheelStat.AppliedFraction;
				ContactSum += WheelStat.ContactFraction;

				if (Latest.Wheels.IsValidIndex(WheelIndex) && RebindDriveStartWheelAngles.IsValidIndex(WheelIndex))
				{
					const float DeltaAngle = FMath::Abs(
						Latest.Wheels[WheelIndex].WheelAngleRad - RebindDriveStartWheelAngles[WheelIndex]
					);
					AddCheck(DeltaAngle > 0.3f,
						FString::Printf(TEXT("v0 重建后驱动车轮 %d 轮角累积 %.3f rad 过小"), WheelIndex, DeltaAngle));
					AddMetric(WheelMetricName(WheelIndex, TEXT("rebind_drive_angle_delta_rad")), DeltaAngle);
				}
			}

			AddMetric(TEXT("v0_rebind_drive_displacement_m"), Displacement);
			AddMetric(TEXT("v0_rebind_drive_speed_mps"), Speed);
			AddMetric(TEXT("v0_rebind_drive_max_tilt_deg"), Stat.MaxTiltDegrees);
			AddMetric(TEXT("v0_rebind_drive_native_fraction"), NativeSum * 0.25f);
			AddMetric(TEXT("v0_rebind_drive_tire_constraint_fraction"), AppliedSum * 0.25f);
			AddMetric(TEXT("v0_rebind_drive_contact_fraction"), ContactSum * 0.25f);
		}

		void FinalizeScenario()
		{
			// 清理本场景额外生成的集群地面 Actor，避免影响同一进程中的后续场景。
			if (ClusterGroundActor.IsValid())
			{
				ClusterGroundActor->Destroy();
				ClusterGroundActor.Reset();
			}
			Complete(FString::Printf(
				TEXT("Cluster Union 复合根静置总载荷 %.0f N，驱动位移 %.2f m，重建后驱动位移 %.2f m"),
				StaticLoadSum,
				DriveDisplacementM,
				RebindDriveDisplacementM
			));
		}

		void RestoreClusterOverrideCvar()
		{
			if (!bOverrideCvarCaptured) { return; }
			bOverrideCvarCaptured = false;
			if (IConsoleVariable* OverrideCvar = IConsoleManager::Get().FindConsoleVariable(
				TEXT("p.Chaos.EnableOverrideSingleParticleTypeToCluster")))
			{
				OverrideCvar->Set(OriginalOverrideCvar, ECVF_SetByCode);
			}
		}

	private:
		TWeakObjectPtr<AActor> ClusterGroundActor;
		bool bMassApplied = false;
		bool bStaticChecked = false;
		bool bDriveChecked = false;
		bool bRebindDone = false;
		bool bRebindSettleChecked = false;
		bool bRebindDriveChecked = false;
		double DriveStartTime = 0.0;
		double RebindDoneTime = 0.0;
		double RebindDriveStartTime = 0.0;
		FVector DriveStartLocation = FVector::ZeroVector;
		FQuat DriveStartRotation = FQuat::Identity;
		FVector RebindDriveStartLocation = FVector::ZeroVector;
		FQuat RebindDriveStartRotation = FQuat::Identity;
		TArray<float> DriveStartWheelAngles;
		TArray<float> RebindDriveStartWheelAngles;
		float StaticLoadSum = 0.0f;
		float DriveDisplacementM = 0.0f;
		float RebindDriveDisplacementM = 0.0f;
		bool bOverrideCvarCaptured = false;
		int32 OriginalOverrideCvar = 0;
	};

#pragma endregion
}

namespace CirrovaTest
{
	TUniquePtr<FCirrovaTestScenario> CreateClusterScenario(const FString& Name)
	{
		if (Name == TEXT("T64")) { return MakeUnique<FT64ClusterUnionRootScenario>(); }
		return nullptr;
	}
}
