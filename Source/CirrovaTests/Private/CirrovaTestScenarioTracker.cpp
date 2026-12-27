#include "CirrovaTestScenarios.h"

#include "CirrovaClusterUnionPartTracker.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "Components/BoxComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "PhysicsEngine/BodyInstance.h"
#include "Runtime/Experimental/Chaos/Private/Chaos/PhysicsObjectInternal.h"

namespace
{
	bool TrackerIsFiniteVector(const FVector& Vector)
	{
		return FMath::IsFinite(Vector.X) && FMath::IsFinite(Vector.Y) && FMath::IsFinite(Vector.Z);
	}

	const FCirrovaPartSnapshot* TrackerFindPart(const TArray<FCirrovaPartSnapshot>& Parts, const FName Name)
	{
		for (const FCirrovaPartSnapshot& Part : Parts)
		{
			if (Part.PartName == Name) { return &Part; }
		}
		return nullptr;
	}

	bool TrackerSnapshotsMatch(const TArray<FCirrovaPartSnapshot>& A, const TArray<FCirrovaPartSnapshot>& B)
	{
		if (A.Num() != B.Num()) { return false; }
		for (int32 Index = 0; Index < A.Num(); ++Index)
		{
			if (A[Index].PartName != B[Index].PartName
				|| A[Index].StableId != B[Index].StableId
				|| A[Index].bIsWheel != B[Index].bIsWheel
				|| !A[Index].MountLocation.Equals(B[Index].MountLocation, 0.01f))
			{
				return false;
			}
		}
		return true;
	}

	/**
	 * 创建并注册一个动态集群子盒体，按 T64 夹具模式设置模拟、质量与物理对象后加入集群。
	 */
	UBoxComponent* SpawnClusterHelperBox(
		ACirrovaTestVehicle* Vehicle,
		UClusterUnionComponent* Root,
		const FName Name,
		const FVector& LocalLocation,
		const TArray<FName>& Tags
	)
	{
		if (!Vehicle || !Root) { return nullptr; }

		const FTransform RootTM = Root->GetComponentTransform();
		UBoxComponent* Box = NewObject<UBoxComponent>(Vehicle, Name);
		Box->SetMobility(EComponentMobility::Movable);
		Box->ComponentTags = Tags;
		Box->SetBoxExtent(FVector(10.0f, 10.0f, 10.0f));
		Box->SetWorldTransform(
			FTransform(RootTM.GetRotation(), RootTM.TransformPosition(LocalLocation)),
			false,
			nullptr,
			ETeleportType::ResetPhysics
		);
		Box->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
		Box->SetCollisionObjectType(ECC_Vehicle);
		Box->SetCollisionResponseToAllChannels(ECR_Block);
		Box->SetGenerateOverlapEvents(false);
		Box->SetCanEverAffectNavigation(false);
		Box->BodyInstance.LinearDamping = 0.0f;
		Box->BodyInstance.AngularDamping = 0.0f;
		Box->BodyInstance.SleepFamily = ESleepFamily::Custom;
		Box->BodyInstance.CustomSleepThresholdMultiplier = 0.0f;
		Box->BodyInstance.SetMassOverride(1.0f, true);
		Vehicle->AddInstanceComponent(Box);
		Box->SetSimulatePhysics(true);
		Box->RegisterComponent();
		Box->SetPhysicsLinearVelocity(FVector::ZeroVector);
		Box->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
		// 单粒子物理对象的 BodyIndex 默认为 INDEX_NONE；AddComponentToCluster 按该索引归档子件。
		if (Chaos::FPhysicsObject* Object = Box->GetPhysicsObjectById(0))
		{
			Object->SetBodyIndex(0);
		}
		Root->AddComponentToCluster(Box, {0}, true);
		return Box;
	}

#pragma region T82 Cluster Union 部件追踪器

	/**
	 * T82：UCirrovaClusterUnionPartTracker 自动化覆盖。
	 *
	 * 验证初始脏标记与事件绑定、集群根本地空间快照、名称/标签前缀与稳定标识映射、
	 * 应用快照更新载具轮拓扑、失败保留脏标记并可重试、集群子件增删事件置脏，
	 * 以及 EndPlay 后解绑事件不再置脏。
	 */
	class FT82ClusterUnionPartTrackerScenario final : public FCirrovaTestScenario
	{
	public:
		FT82ClusterUnionPartTrackerScenario() : FCirrovaTestScenario(TEXT("T82"), 20.0f) {}

		~FT82ClusterUnionPartTrackerScenario() override
		{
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

			FCirrovaTestVehicleSetup Setup;
			Setup.bUseClusterUnionRoot = true;
			Setup.bEnableAerodynamics = false;
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(Harness.MakeVehicleOnGround(Ground, 0.02f), Setup);
			Harness.SetVehicleLabel(0, TEXT("cluster_tracker"));
			if (!Vehicle) { return; }

			UClusterUnionComponent* Root = Vehicle->GetClusterUnionRoot();
			UCirrovaVehicleComponent* VehicleComponent = Vehicle->GetVehicleComponent();
			if (!Root || !VehicleComponent) { return; }

			UCirrovaClusterUnionPartTracker* NewTracker = NewObject<UCirrovaClusterUnionPartTracker>(
				Vehicle,
				TEXT("PartTracker")
			);
			NewTracker->bAutoApply = false;
			NewTracker->WheelTagPrefix = FName(TEXT("ClusterBox"));
			Vehicle->AddInstanceComponent(NewTracker);
			NewTracker->RegisterComponent();
			NewTracker->SetClusterUnion(Root);
			NewTracker->SetTargetVehicle(VehicleComponent);
			Tracker = NewTracker;
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
			UCirrovaClusterUnionPartTracker* TrackerPtr = Tracker.Get();
			if (!Vehicle || !Vehicle->UsesClusterUnionRoot() || !Vehicle->GetClusterUnionRoot()
				|| !Vehicle->GetVehicleComponent() || !TrackerPtr)
			{
				AddCheck(false, TEXT("T82 夹具创建失败（集群根/载具组件/追踪器缺失）"));
				RestoreClusterOverrideCvar();
				Complete(TEXT(""));
				return;
			}

			switch (Phase)
			{
			case EPhase::WaitSettle:
				if (Elapsed >= 0.25f)
				{
					RunInitialChecks(Vehicle, TrackerPtr);
					PhaseStart = Elapsed;
					Phase = EPhase::WaitPostApply;
				}
				break;

			case EPhase::WaitPostApply:
				if (Elapsed >= PhaseStart + 0.25f)
				{
					RunPostApplyChecks(Harness, Vehicle, TrackerPtr);
					PhaseStart = Elapsed;
					Phase = EPhase::WaitBeforeAdd;
				}
				break;

			case EPhase::WaitBeforeAdd:
				if (Elapsed >= PhaseStart + 0.15f)
				{
					AddCheck(!TrackerPtr->IsDirty(), TEXT("T82 添加子件前应无脏标记"));
					UClusterUnionComponent* Root = Vehicle->GetClusterUnionRoot();
					TArray<FName> TaggedTags;
					TaggedTags.Add(FName(TEXT("ClusterBox.Tagged")));
					// 仅靠标签前缀匹配（名称不以 ClusterBox 开头），尾部数字给出 StableId=7。
					TaggedBox = SpawnClusterHelperBox(
						Vehicle,
						Root,
						FName(TEXT("Wheel_7")),
						FVector(0.0f, -80.0f, 0.0f),
						TaggedTags
					);
					TArray<FName> IdTags;
					IdTags.Add(FName(TEXT("ClusterBox.Tagged")));
					IdTags.Add(FName(TEXT("Cirrova.PartId.42")));
					// 显式 PartId 标签优先于尾部数字 9。
					IdBox = SpawnClusterHelperBox(
						Vehicle,
						Root,
						FName(TEXT("Wheel_9")),
						FVector(0.0f, 80.0f, 0.0f),
						IdTags
					);
					AddCheck(TaggedBox.IsValid(), TEXT("T82 添加标签前缀辅助盒体失败"));
					AddCheck(IdBox.IsValid(), TEXT("T82 添加 PartId 辅助盒体失败"));
					PhaseStart = Elapsed;
					Phase = EPhase::WaitAddDirty;
				}
				break;

			case EPhase::WaitAddDirty:
			{
				const bool bDirty = TrackerPtr->IsDirty();
				const bool bTimedOut = Elapsed - PhaseStart >= 1.0f;
				if (bDirty || bTimedOut)
				{
					AddCheck(bDirty, TEXT("T82 向集群添加子件后未置脏"));
					AddMetric(TEXT("add_event_dirty"), bDirty ? 1.0 : 0.0);
					if (!bDirty) { TrackerPtr->MarkPartsDirty(); }
					RunAddedSnapshotChecks(Vehicle, TrackerPtr);
					PhaseStart = Elapsed;
					Phase = EPhase::WaitBeforeRemoveTagged;
				}
				break;
			}

			case EPhase::WaitBeforeRemoveTagged:
				if (Elapsed >= PhaseStart + 0.2f)
				{
					AddCheck(!TrackerPtr->IsDirty(), TEXT("T82 移除子件前应无脏标记"));
					UClusterUnionComponent* Root = Vehicle->GetClusterUnionRoot();
					UBoxComponent* Box = IdBox.Get();
					if (Root && Box)
					{
						Root->RemoveComponentFromCluster(Box);
						PhaseStart = Elapsed;
						Phase = EPhase::WaitRemoveTaggedDirty;
					}
					else
					{
						AddCheck(false, TEXT("T82 PartId 辅助盒体无效，无法移除"));
						PhaseStart = Elapsed;
						Phase = EPhase::WaitBeforeRemoveDigit;
					}
				}
				break;

			case EPhase::WaitRemoveTaggedDirty:
			{
				const bool bDirty = TrackerPtr->IsDirty();
				const bool bTimedOut = Elapsed - PhaseStart >= 1.0f;
				if (bDirty || bTimedOut)
				{
					AddCheck(bDirty, TEXT("T82 从集群移除 PartId 子件后未置脏"));
					AddMetric(TEXT("remove_id_event_dirty"), bDirty ? 1.0 : 0.0);
					if (!bDirty) { TrackerPtr->MarkPartsDirty(); }
					RunRemovedSnapshotChecks(
						Vehicle,
						TrackerPtr,
						3,
						FName(TEXT("Wheel_7")),
						FName(TEXT("Wheel_9")),
						TEXT("parts_after_remove_id_box")
					);
					PhaseStart = Elapsed;
					Phase = EPhase::WaitBeforeRemoveDigit;
				}
				break;
			}

			case EPhase::WaitBeforeRemoveDigit:
				if (Elapsed >= PhaseStart + 0.2f)
				{
					AddCheck(!TrackerPtr->IsDirty(), TEXT("T82 第二次移除子件前应无脏标记"));
					UClusterUnionComponent* Root = Vehicle->GetClusterUnionRoot();
					UBoxComponent* Box = TaggedBox.Get();
					if (Root && Box)
					{
						Root->RemoveComponentFromCluster(Box);
						PhaseStart = Elapsed;
						Phase = EPhase::WaitRemoveDigitDirty;
					}
					else
					{
						AddCheck(false, TEXT("T82 标签前缀辅助盒体无效，无法移除"));
						PhaseStart = Elapsed;
						Phase = EPhase::WaitBeforeEndPlay;
					}
				}
				break;

			case EPhase::WaitRemoveDigitDirty:
			{
				const bool bDirty = TrackerPtr->IsDirty();
				const bool bTimedOut = Elapsed - PhaseStart >= 1.0f;
				if (bDirty || bTimedOut)
				{
					AddCheck(bDirty, TEXT("T82 从集群移除标签前缀子件后未置脏"));
					AddMetric(TEXT("remove_tagged_event_dirty"), bDirty ? 1.0 : 0.0);
					if (!bDirty) { TrackerPtr->MarkPartsDirty(); }
					RunRemovedSnapshotChecks(
						Vehicle,
						TrackerPtr,
						2,
						FName(TEXT("ClusterBoxFront")),
						FName(TEXT("Wheel_7")),
						TEXT("parts_after_remove_tagged_box")
					);
					PhaseStart = Elapsed;
					Phase = EPhase::WaitBeforeEndPlay;
				}
				break;
			}

			case EPhase::WaitBeforeEndPlay:
				if (Elapsed >= PhaseStart + 0.2f)
				{
					AddCheck(!TrackerPtr->IsDirty(), TEXT("T82 EndPlay 前应无脏标记"));
					UClusterUnionComponent* Root = Vehicle->GetClusterUnionRoot();
					TrackerPtr->EndPlay(EEndPlayReason::LevelTransition);
					AddCheck(!TrackerPtr->IsListeningToCluster(), TEXT("T82 EndPlay 后仍监听集群事件"));
					AddCheck(TrackerPtr->GetBoundClusterHandleCount() == 0,
						TEXT("T82 EndPlay 后事件句柄应全部清除"));
					AddMetric(TEXT("bound_cluster_handles_after_endplay"), TrackerPtr->GetBoundClusterHandleCount());
					AddCheck(!TrackerPtr->HasBegunPlay(), TEXT("T82 EndPlay 后组件应结束播放"));

					TArray<FName> Tags;
					Tags.Add(FName(TEXT("ClusterBox.Tagged")));
					PostEndBox = SpawnClusterHelperBox(
						Vehicle,
						Root,
						FName(TEXT("ClusterBoxPostEnd")),
						FVector(0.0f, 0.0f, 20.0f),
						Tags
					);
					AddCheck(PostEndBox.IsValid(), TEXT("T82 EndPlay 后添加测试盒体失败"));
					PhaseStart = Elapsed;
					Phase = EPhase::WaitPostEndEvent;
				}
				break;

			case EPhase::WaitPostEndEvent:
				if (Elapsed >= PhaseStart + 0.35f)
				{
					AddCheck(!TrackerPtr->IsDirty(), TEXT("T82 EndPlay 后集群添加事件不应再置脏"));
					AddMetric(TEXT("dirty_after_endplay_add"), TrackerPtr->IsDirty() ? 1.0 : 0.0);
					AddCheck(TrackerPtr->GetAppliedPartCount() == 2,
						TEXT("T82 EndPlay 后已应用快照不应改变"));
					if (UClusterUnionComponent* Root = Vehicle->GetClusterUnionRoot())
					{
						if (UBoxComponent* Box = PostEndBox.Get())
						{
							Root->RemoveComponentFromCluster(Box);
						}
					}
					PhaseStart = Elapsed;
					Phase = EPhase::WaitPostEndRemoveEvent;
				}
				break;

			case EPhase::WaitPostEndRemoveEvent:
				if (Elapsed >= PhaseStart + 0.3f)
				{
					AddCheck(!TrackerPtr->IsDirty(), TEXT("T82 EndPlay 后集群移除事件不应再置脏"));
					AddCheck(!TrackerPtr->IsListeningToCluster(), TEXT("T82 EndPlay 后不应重新监听集群"));
					AddMetric(TEXT("dirty_after_endplay_remove"), TrackerPtr->IsDirty() ? 1.0 : 0.0);
					Phase = EPhase::Done;
					RestoreClusterOverrideCvar();
					Complete(TEXT(
						"Cluster Union 部件追踪器通过：初始快照与应用、失败保留脏可重试、"
						"前缀/标签匹配与稳定标识映射、增删事件置脏、EndPlay 解绑"
					));
				}
				break;

			default:
				break;
			}
		}

	private:
		enum class EPhase : uint8
		{
			WaitSettle,
			WaitPostApply,
			WaitBeforeAdd,
			WaitAddDirty,
			WaitBeforeRemoveTagged,
			WaitRemoveTaggedDirty,
			WaitBeforeRemoveDigit,
			WaitRemoveDigitDirty,
			WaitBeforeEndPlay,
			WaitPostEndEvent,
			WaitPostEndRemoveEvent,
			Done
		};

		void RunInitialChecks(ACirrovaTestVehicle* Vehicle, UCirrovaClusterUnionPartTracker* TrackerPtr)
		{
			UCirrovaVehicleComponent* VehicleComponent = Vehicle->GetVehicleComponent();

			AddCheck(TrackerPtr->HasBegunPlay(), TEXT("T82 追踪器未进入 BeginPlay"));
			AddCheck(TrackerPtr->IsDirty(), TEXT("T82 追踪器初始应为脏标记"));
			AddMetric(TEXT("initial_dirty"), TrackerPtr->IsDirty() ? 1.0 : 0.0);
			AddCheck(TrackerPtr->IsListeningToCluster(), TEXT("T82 追踪器未绑定集群增删事件"));
			AddCheck(TrackerPtr->GetBoundClusterHandleCount() == 2,
				TEXT("T82 追踪器应绑定 2 个集群事件句柄"));
			AddMetric(TEXT("bound_cluster_handles_initial"), TrackerPtr->GetBoundClusterHandleCount());

			TrackerPtr->MarkPartsDirty();
			AddCheck(TrackerPtr->IsDirty(), TEXT("T82 MarkPartsDirty 后应为脏"));

			TArray<FCirrovaPartSnapshot> Parts;
			FString BuildError;
			const bool bBuilt = TrackerPtr->BuildPartSnapshots(Parts, &BuildError);
			AddCheck(bBuilt, FString::Printf(TEXT("T82 初始快照构建失败：%s"), *BuildError));
			AddMetric(TEXT("initial_part_count"), Parts.Num());
			AddCheck(Parts.Num() == 2, FString::Printf(TEXT("T82 初始应构建 2 个轮部件，实际 %d"), Parts.Num()));

			const FCirrovaPartSnapshot* Front = TrackerFindPart(Parts, FName(TEXT("ClusterBoxFront")));
			const FCirrovaPartSnapshot* Rear = TrackerFindPart(Parts, FName(TEXT("ClusterBoxRear")));
			bool bAllWheelsFinite = true;
			int32 ZeroStableIdCount = 0;
			for (const FCirrovaPartSnapshot& Part : Parts)
			{
				bAllWheelsFinite &= Part.bIsWheel && TrackerIsFiniteVector(Part.MountLocation)
					&& TrackerIsFiniteVector(Part.Wheel.MountLocation);
				if (Part.StableId == 0) { ++ZeroStableIdCount; }
			}
			AddCheck(Front != nullptr, TEXT("T82 快照缺少 ClusterBoxFront"));
			AddCheck(Rear != nullptr, TEXT("T82 快照缺少 ClusterBoxRear"));
			AddCheck(bAllWheelsFinite && Parts.Num() == 2, TEXT("T82 初始部件均应为轮部件且挂点有限"));
			if (Front)
			{
				AddCheck(Front->bIsWheel, TEXT("T82 ClusterBoxFront 未标记为轮部件"));
				AddCheck(FMath::Abs(Front->MountLocation.X - 100.0f) <= 25.0f
					&& FMath::Abs(Front->MountLocation.Y) <= 25.0f
					&& FMath::Abs(Front->MountLocation.Z) <= 25.0f,
					FString::Printf(TEXT("T82 ClusterBoxFront 挂点不在集群根本地空间：%s"),
						*Front->MountLocation.ToString()));
				AddMetric(TEXT("front_mount_x"), Front->MountLocation.X);
				AddMetric(TEXT("front_mount_y"), Front->MountLocation.Y);
				AddMetric(TEXT("front_mount_z"), Front->MountLocation.Z);
				AddCheck(FMath::Abs(Front->Wheel.MountLocation.X - Front->MountLocation.X) <= 0.01f,
					TEXT("T82 轮模板挂点未同步快照挂点"));
			}
			if (Rear)
			{
				AddCheck(Rear->bIsWheel, TEXT("T82 ClusterBoxRear 未标记为轮部件"));
				AddCheck(FMath::Abs(Rear->MountLocation.X + 100.0f) <= 25.0f
					&& FMath::Abs(Rear->MountLocation.Y) <= 25.0f
					&& FMath::Abs(Rear->MountLocation.Z) <= 25.0f,
					FString::Printf(TEXT("T82 ClusterBoxRear 挂点不在集群根本地空间：%s"),
						*Rear->MountLocation.ToString()));
				AddMetric(TEXT("rear_mount_x"), Rear->MountLocation.X);
			}
			AddCheck(ZeroStableIdCount == Parts.Num(),
				TEXT("T82 默认命名无数字时 StableId 应为 0（按快照顺序分配）"));

			const bool bApplied = TrackerPtr->ApplyPendingParts();
			AddCheck(bApplied, FString::Printf(TEXT("T82 首次应用快照失败：%s"), *TrackerPtr->GetLastError()));
			AddCheck(!TrackerPtr->IsDirty(), TEXT("T82 应用成功后应清除脏标记"));
			AddCheck(TrackerPtr->GetLastError().IsEmpty(), TEXT("T82 应用成功后错误应清空"));
			AddMetric(TEXT("applied_part_count_initial"), TrackerPtr->GetAppliedPartCount());
			AddCheck(TrackerPtr->GetAppliedPartCount() == Parts.Num(),
				FString::Printf(TEXT("T82 已应用部件数应为 %d，实际 %d"),
					Parts.Num(), TrackerPtr->GetAppliedPartCount()));
			AddCheck(TrackerSnapshotsMatch(TrackerPtr->GetLastSnapshot(), Parts),
				TEXT("T82 最近快照与构建快照不一致"));
			AddCheck(VehicleComponent->WheelConfigs.Num() == Parts.Num(),
				FString::Printf(TEXT("T82 载具 WheelConfigs 应为 %d，实际 %d"),
					Parts.Num(), VehicleComponent->WheelConfigs.Num()));
			AddMetric(TEXT("wheel_configs_after_initial_apply"), VehicleComponent->WheelConfigs.Num());
		}

		void RunPostApplyChecks(
			FCirrovaTestHarness& Harness,
			ACirrovaTestVehicle* Vehicle,
			UCirrovaClusterUnionPartTracker* TrackerPtr
		)
		{
			UCirrovaVehicleComponent* VehicleComponent = Vehicle->GetVehicleComponent();

			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
			AddCheck(Latest != nullptr && Latest->IsFinite(), TEXT("T82 应用快照后载具采样非有限"));
			if (Latest)
			{
				const float SpeedMps = static_cast<float>(Latest->Velocity.Size() * 0.01);
				AddMetric(TEXT("post_apply_speed_mps"), SpeedMps);
				AddCheck(SpeedMps < 30.0f,
					FString::Printf(TEXT("T82 应用快照后物理异常（速度 %.2f m/s）"), SpeedMps));
				AddCheck(Latest->Wheels.Num() == 2,
					FString::Printf(TEXT("T82 采样轮数应为 2，实际 %d"), Latest->Wheels.Num()));
			}
			AddMetric(TEXT("wheel_states_after_apply"), VehicleComponent->GetWheelStates().Num());
			AddCheck(VehicleComponent->GetWheelStates().Num() == 2,
				FString::Printf(TEXT("T82 步进后 WheelStates 应为 2，实际 %d"),
					VehicleComponent->GetWheelStates().Num()));

			// 失败保留脏：前缀不匹配任何集群子件。
			TrackerPtr->WheelTagPrefix = FName(TEXT("NoSuchWheelPrefix_"));
			TrackerPtr->MarkPartsDirty();
			const bool bFailed = TrackerPtr->ApplyPendingParts();
			AddCheck(!bFailed, TEXT("T82 前缀不匹配时 ApplyPendingParts 应失败"));
			AddCheck(TrackerPtr->IsDirty(), TEXT("T82 应用失败后应保留脏标记"));
			AddCheck(!TrackerPtr->GetLastError().IsEmpty(), TEXT("T82 应用失败后错误信息不应为空"));
			AddCheck(TrackerPtr->GetAppliedPartCount() == 2, TEXT("T82 应用失败不应覆盖已应用快照"));
			AddMetric(TEXT("failure_retained_dirty"), TrackerPtr->IsDirty() ? 1.0 : 0.0);

			// 恢复前缀；脏标记仍在，直接重试应成功并清除脏标记。
			TrackerPtr->WheelTagPrefix = FName(TEXT("ClusterBox"));
			const bool bRetried = TrackerPtr->ApplyPendingParts();
			AddCheck(bRetried, FString::Printf(TEXT("T82 恢复前缀后重试应用失败：%s"), *TrackerPtr->GetLastError()));
			AddCheck(!TrackerPtr->IsDirty(), TEXT("T82 重试成功后应清除脏标记"));
			AddCheck(TrackerPtr->GetLastError().IsEmpty(), TEXT("T82 重试成功后错误应清空"));
			AddCheck(TrackerPtr->GetAppliedPartCount() == 2, TEXT("T82 重试后应用部件数应仍为 2"));
		}

		void RunAddedSnapshotChecks(ACirrovaTestVehicle* Vehicle, UCirrovaClusterUnionPartTracker* TrackerPtr)
		{
			UCirrovaVehicleComponent* VehicleComponent = Vehicle->GetVehicleComponent();
			TArray<FCirrovaPartSnapshot> Parts;
			FString BuildError;
			const bool bBuilt = TrackerPtr->BuildPartSnapshots(Parts, &BuildError);
			AddCheck(bBuilt, FString::Printf(TEXT("T82 添加辅助子件后快照构建失败：%s"), *BuildError));
			AddMetric(TEXT("parts_after_add"), Parts.Num());
			AddCheck(Parts.Num() == 4,
				FString::Printf(TEXT("T82 添加辅助子件后应有 4 个轮部件，实际 %d"), Parts.Num()));

			const FCirrovaPartSnapshot* Tagged = TrackerFindPart(Parts, FName(TEXT("Wheel_7")));
			const FCirrovaPartSnapshot* Explicit = TrackerFindPart(Parts, FName(TEXT("Wheel_9")));
			AddCheck(Tagged != nullptr, TEXT("T82 标签前缀辅助盒体未进入快照"));
			AddCheck(Explicit != nullptr, TEXT("T82 PartId 辅助盒体未进入快照"));
			if (Tagged)
			{
				AddCheck(Tagged->bIsWheel, TEXT("T82 标签前缀匹配的子件未标记为轮部件"));
				AddCheck(Tagged->StableId == 7,
					FString::Printf(TEXT("T82 Wheel_7 尾部数字应解析 StableId 7，实际 %lld"), Tagged->StableId));
				AddCheck(TrackerIsFiniteVector(Tagged->MountLocation), TEXT("T82 Wheel_7 挂点非有限"));
				AddMetric(TEXT("wheel_7_stable_id"), static_cast<double>(Tagged->StableId));
			}
			if (Explicit)
			{
				AddCheck(Explicit->StableId == 42,
					FString::Printf(TEXT("T82 Cirrova.PartId.42 应优先于尾部数字，实际 %lld"), Explicit->StableId));
				AddCheck(TrackerIsFiniteVector(Explicit->MountLocation), TEXT("T82 Wheel_9 挂点非有限"));
				AddMetric(TEXT("wheel_9_stable_id"), static_cast<double>(Explicit->StableId));
			}

			const bool bApplied = TrackerPtr->ApplyPendingParts();
			AddCheck(bApplied, FString::Printf(TEXT("T82 添加后应用快照失败：%s"), *TrackerPtr->GetLastError()));
			AddCheck(!TrackerPtr->IsDirty(), TEXT("T82 添加后应用成功应清除脏标记"));
			AddCheck(TrackerPtr->GetAppliedPartCount() == 4, TEXT("T82 添加后已应用部件数应为 4"));
			AddCheck(TrackerSnapshotsMatch(TrackerPtr->GetLastSnapshot(), Parts), TEXT("T82 添加后最近快照不一致"));
			AddCheck(VehicleComponent->WheelConfigs.Num() == 4,
				FString::Printf(TEXT("T82 添加后载具 WheelConfigs 应为 4，实际 %d"), VehicleComponent->WheelConfigs.Num()));
		}

		void RunRemovedSnapshotChecks(
			ACirrovaTestVehicle* Vehicle,
			UCirrovaClusterUnionPartTracker* TrackerPtr,
			const int32 ExpectedCount,
			const FName PresentName,
			const FName AbsentName,
			const TCHAR* MetricName
		)
		{
			UCirrovaVehicleComponent* VehicleComponent = Vehicle->GetVehicleComponent();
			TArray<FCirrovaPartSnapshot> Parts;
			FString BuildError;
			const bool bBuilt = TrackerPtr->BuildPartSnapshots(Parts, &BuildError);
			AddCheck(bBuilt, FString::Printf(TEXT("T82 移除子件后快照构建失败：%s"), *BuildError));
			AddMetric(MetricName, Parts.Num());
			AddCheck(Parts.Num() == ExpectedCount,
				FString::Printf(TEXT("T82 移除子件后应有 %d 个轮部件，实际 %d"), ExpectedCount, Parts.Num()));
			if (!PresentName.IsNone())
			{
				AddCheck(TrackerFindPart(Parts, PresentName) != nullptr,
					FString::Printf(TEXT("T82 移除后应保留部件 %s"), *PresentName.ToString()));
			}
			if (!AbsentName.IsNone())
			{
				AddCheck(TrackerFindPart(Parts, AbsentName) == nullptr,
					FString::Printf(TEXT("T82 移除后不应存在部件 %s"), *AbsentName.ToString()));
			}

			const bool bApplied = TrackerPtr->ApplyPendingParts();
			AddCheck(bApplied, FString::Printf(TEXT("T82 移除后应用快照失败：%s"), *TrackerPtr->GetLastError()));
			AddCheck(!TrackerPtr->IsDirty(), TEXT("T82 移除后应用成功应清除脏标记"));
			AddCheck(TrackerPtr->GetAppliedPartCount() == ExpectedCount, TEXT("T82 移除后已应用部件数不符"));
			AddCheck(TrackerSnapshotsMatch(TrackerPtr->GetLastSnapshot(), Parts), TEXT("T82 移除后最近快照不一致"));
			AddCheck(VehicleComponent->WheelConfigs.Num() == ExpectedCount,
				FString::Printf(TEXT("T82 移除后载具 WheelConfigs 应为 %d，实际 %d"),
					ExpectedCount, VehicleComponent->WheelConfigs.Num()));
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
		TWeakObjectPtr<UCirrovaClusterUnionPartTracker> Tracker;
		TWeakObjectPtr<UBoxComponent> TaggedBox;
		TWeakObjectPtr<UBoxComponent> IdBox;
		TWeakObjectPtr<UBoxComponent> PostEndBox;
		EPhase Phase = EPhase::WaitSettle;
		double PhaseStart = 0.0;
		bool bOverrideCvarCaptured = false;
		int32 OriginalOverrideCvar = 0;
	};

#pragma endregion
}

namespace CirrovaTest
{
	TUniquePtr<FCirrovaTestScenario> CreateTrackerScenario(const FString& Name)
	{
		if (Name == TEXT("T82")) { return MakeUnique<FT82ClusterUnionPartTrackerScenario>(); }
		return nullptr;
	}
}
