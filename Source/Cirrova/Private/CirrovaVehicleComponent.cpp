#include "CirrovaVehicleComponent.h"

#include "CirrovaLog.h"
#include "CirrovaContainerUnits.h"
#include "CirrovaModuleAssembly.h"
#include "CirrovaModuleRegistry.h"
#include "CirrovaPlanRevision.h"
#include "CirrovaSchedulerSubsystem.h"
#include "CirrovaVehicleRuntime.h"
#include "CirrovaTopologyFromModules.h"
#include "CirrovaPhysicsAdapter.h"
#include "CirrovaVehicleSettings.h"
#include "CirrovaEngineMotorcycle.h"
#include "CirrovaBindingResolver.h"
#include "CirrovaDefinitionCompiler.h"
#include "CirrovaVehicleDefinition.h"
#include "Audio/SoundParameterControllerInterface.h"
#include "Components/AudioComponent.h"
#include "Containers/StringConv.h"
#include <atomic>
#include <string>
#include "CollisionQueryParams.h"
#include "CollisionShape.h"
#include "DrawDebugHelpers.h"
#include "HAL/IConsoleManager.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/OverlapResult.h"
#include "Engine/World.h"
#include "CirrovaInputProducer.h"
#include "CirrovaVehicleInput.h"
#include "GameFramework/Actor.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/WorldSettings.h"
#include "Components/SceneComponent.h"
#include "Physics/GenericPhysicsInterface.h"
#include "PhysicsEngine/ClusterUnionComponent.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "PhysicsEngine/BodyInstance.h"
#include "HAL/PlatformTime.h"

namespace
{
	std::atomic<int32> GNextComponentInstanceId{ 1 };

	/** 仅 GT 诊断用的阶段计时域；不分配、不触碰物理路径。 */
	struct FCirrovaStageTimingScope
	{
		FCirrovaStageTimingStat& Stat;
		double StartSeconds = 0.0;

		explicit FCirrovaStageTimingScope(FCirrovaStageTimingStat& InStat)
			: Stat(InStat), StartSeconds(FPlatformTime::Seconds()) {}

		~FCirrovaStageTimingScope()
		{
			Stat.AddMilliseconds((FPlatformTime::Seconds() - StartSeconds) * 1000.0);
		}
	};

	bool IsFinitePresentationVector(const FVector& Value)
	{
		return FMath::IsFinite(Value.X) && FMath::IsFinite(Value.Y) && FMath::IsFinite(Value.Z);
	}

	bool IsFinitePresentationQuat(const FQuat& Value)
	{
		return FMath::IsFinite(Value.X) && FMath::IsFinite(Value.Y)
			&& FMath::IsFinite(Value.Z) && FMath::IsFinite(Value.W);
	}

	bool IsFinitePresentationTransform(const FTransform& Value)
	{
		return IsFinitePresentationVector(Value.GetLocation())
			&& IsFinitePresentationQuat(Value.GetRotation())
			&& IsFinitePresentationVector(Value.GetScale3D());
	}

	// 底盘质量解析：Cluster Union 在首步同步前 GetMass 可能返回占位 1 kg，此时汇总子件质量。
	float ResolveChassisMassKg(const UPrimitiveComponent* Root)
	{
		if (!Root) { return 0.0f; }
		if (const UClusterUnionComponent* Cluster = Cast<UClusterUnionComponent>(Root))
		{
			float Sum = 0.0f;
			Cluster->VisitAllCurrentChildComponents([&Sum](UPrimitiveComponent* Child)
			{
				if (Child)
				{
					const float ChildMass = Child->GetMass();
					if (FMath::IsFinite(ChildMass) && ChildMass > 0.0f) { Sum += ChildMass; }
				}
				return true;
			});
			if (Sum > 0.0f) { return Sum; }
		}
		return Root->GetMass();
	}

	// 调试：全局开启调试绘制（与组件 bDrawDebug 或）。
	static TAutoConsoleVariable<int32> CVarCirrovaDebugDraw(
		TEXT("Cirrova.Debug.Draw"),
		0,
		TEXT("1 = 全局开启 Cirrova 车轮调试图元。"),
		ECVF_Default
	);

	// 调试：禁用全部视觉动画更新（只读 CVar，默认关闭）。
	static TAutoConsoleVariable<int32> CVarCirrovaDisableAnim(
		TEXT("Cirrova.Debug.DisableAnim"),
		0,
		TEXT("1 = 禁用 Cirrova 视觉动画更新（视觉组件保持静止基准）。"),
		ECVF_Default
	);

	// 验证：为无头测试强制周期输出遥测。
	static TAutoConsoleVariable<int32> CVarCirrovaLogTelemetry(
		TEXT("Cirrova.LogTelemetry"),
		0,
		TEXT("1 = 周期输出载具遥测（验证）。"),
		ECVF_Default
	);

	// 容器基（X 右，Y 上，Z 前）→ UE 基（X 前，Y 右，Z 上）的循环置换。
	const FQuat CoreToUE(0.5f, 0.5f, 0.5f, 0.5f);

	// 方向向量基变换（不缩放）。
	FVector CoreDirectionToUE(const float (&Vector)[3])
	{
		return CoreToUE.RotateVector(FVector(Vector[0], Vector[1], Vector[2]));
	}

	FVector UEDirectionToCore(const FVector& Vector) { return CoreToUE.Inverse().RotateVector(Vector); }

	// 容器位姿（m）→ UE 位姿（cm）。
	FTransform CorePoseToUE(const CirrovaContainer::FFrame& Pose)
	{
		FTransform Result = FTransform::Identity;
		Result.SetTranslation(CoreDirectionToUE(Pose.Translation) * 100.0f);
		Result.SetRotation(
			CoreToUE * FQuat(Pose.Rotation[0], Pose.Rotation[1], Pose.Rotation[2], Pose.Rotation[3])
		);
		return Result;
	}

	/** 判断组件是否属于 Cluster Union（自身、根组件或祖先链）。 */
	bool IsClusterUnionOwnedComponent(const UPrimitiveComponent* Component)
	{
		if (!Component) { return false; }
		if (Cast<UClusterUnionComponent>(Component)) { return true; }
		const AActor* Owner = Component->GetOwner();
		if (Owner && Cast<UClusterUnionComponent>(Owner->GetRootComponent())) { return true; }
		for (const USceneComponent* Parent = Component->GetAttachParent(); Parent; Parent = Parent->GetAttachParent())
		{
			if (Cast<UClusterUnionComponent>(Parent)) { return true; }
		}
		return false;
	}

	/** 在游戏线程收集车轮射线扫掠盒内的宽相候选（含忽略 Actor、响应过滤与时间膨胀扩张）。 */
	void GatherWheelCandidates(
		const UWorld* World,
		const UPrimitiveComponent* Chassis,
		const AActor* Owner,
		const TArray<TObjectPtr<AActor>>& IgnoredActors,
		const ECollisionChannel TraceChannel,
		const TArray<FCirrovaWheelState>& WheelStates,
		const TArray<FVector>& WheelMountLocations,
		const float ExtraExpansionCm,
		TArray<FCirrovaPhysicsObjectRef>& OutObjects,
		TArray<FCirrovaPhysicsObjectRef>& OutUnsupportedObjects
	)
	{
		if (!World || !Chassis || WheelStates.IsEmpty()) { return; }

		const FTransform ChassisToWorld = Chassis->GetComponentTransform();
		const FVector ChassisUp = ChassisToWorld.GetUnitAxis(EAxis::Z);
		FBox TraceBox(ForceInit);
		for (int32 Index = 0; Index < WheelStates.Num(); ++Index)
		{
			if (!WheelMountLocations.IsValidIndex(Index)) { continue; }

			const FCirrovaWheelState& State = WheelStates[Index];
			const FVector Mount = ChassisToWorld.TransformPosition(WheelMountLocations[Index]);
			FVector Axis = ChassisToWorld.TransformVectorNoScale(State.SuspensionAxis).GetSafeNormal();
			if (Axis.IsNearlyZero()) { Axis = ChassisUp; }

			// 沿悬挂轴下探；轴越倾斜，轮心沿射线方向半径补偿越长。
			const float AxisVertical = FMath::Max(FMath::Abs(FVector::DotProduct(Axis, ChassisUp)), 0.25f);
			const float TraceLength = (State.MaxLength + State.Radius / AxisVertical) * 100.0f;
			TraceBox += Mount;
			TraceBox += Mount - Axis * TraceLength;
		}
		if (!TraceBox.IsValid || TraceBox.GetSize().Length() <= KINDA_SMALL_NUMBER) { return; }

		// 候选集允许一帧的位姿滞后：按车速扩张包围盒，避免高速时漏掉新进入的对象。
		const float Speed = Chassis->GetComponentVelocity().Size();
		const float Margin = (FMath::IsFinite(Speed) ? 50.0f + Speed * 0.1f : 200.0f)
			+ (FMath::IsFinite(ExtraExpansionCm) ? FMath::Max(ExtraExpansionCm, 0.0f) : 0.0f);
		TraceBox = TraceBox.ExpandBy(Margin);

		TArray<FOverlapResult> Overlaps;
		FCollisionQueryParams TraceParams(
			SCENE_QUERY_STAT(CirrovaWheelCandidates),
			false,
			Owner
		);
		FGenericPhysicsInterface::GeomOverlapMulti(
			World,
			FCollisionShape::MakeBox(TraceBox.GetExtent()),
			TraceBox.GetCenter(),
			FQuat::Identity,
			Overlaps,
			TraceChannel,
			TraceParams,
			FCollisionResponseParams::DefaultResponseParam,
			FCollisionObjectQueryParams::DefaultObjectQueryParam
		);

		TSet<FCirrovaPhysicsObjectRef> Seen;
		Seen.Reserve(Overlaps.Num());
		for (const FOverlapResult& Overlap : Overlaps)
		{
			const FCirrovaPhysicsObjectRef PhysicsObject(Overlap.PhysicsObject);
			if (!Overlap.bBlockingHit || !PhysicsObject.IsValid()) { continue; }
			const AActor* OverlapActor = Overlap.GetActor();
			if (OverlapActor == Owner) { continue; }
			bool bIgnored = false;
			for (const TObjectPtr<AActor>& Ignored : IgnoredActors)
			{
				if (Ignored.Get() == OverlapActor) { bIgnored = true; break; }
			}
			if (bIgnored) { continue; }
			const UPrimitiveComponent* OverlapComponent = Overlap.GetComponent();
			if (OverlapComponent
				&& OverlapComponent->GetCollisionResponseToChannel(TraceChannel) == ECR_Ignore)
			{
				continue;
			}
			if (Seen.Contains(PhysicsObject)) { continue; }
			Seen.Add(PhysicsObject);
			OutObjects.Add(PhysicsObject);
			if (IsClusterUnionOwnedComponent(OverlapComponent))
			{
				OutUnsupportedObjects.Add(PhysicsObject);
			}
		}
	}

	FName ControlThrottleName() { static const FName Name(TEXT("Throttle")); return Name; }
	FName ControlSteeringName() { static const FName Name(TEXT("Steering")); return Name; }
	FName ControlBrakeName() { static const FName Name(TEXT("Brake")); return Name; }
	FName ControlHandbrakeName() { static const FName Name(TEXT("Handbrake")); return Name; }
	FName ControlClutchName() { static const FName Name(TEXT("Clutch")); return Name; }
	FName ControlBoostName() { static const FName Name(TEXT("Boost")); return Name; }
	FName ControlPitchName() { static const FName Name(TEXT("Pitch")); return Name; }
	FName ControlRollName() { static const FName Name(TEXT("Roll")); return Name; }
	FName ControlYawName() { static const FName Name(TEXT("Yaw")); return Name; }
	FName ControlGearName() { static const FName Name(TEXT("Gear")); return Name; }
	FName ControlReverseName() { static const FName Name(TEXT("Reverse")); return Name; }
	FName ControlChangeUpName() { static const FName Name(TEXT("ChangeUp")); return Name; }
	FName ControlChangeDownName() { static const FName Name(TEXT("ChangeDown")); return Name; }
	FName ControlNeutralName() { static const FName Name(TEXT("TransmissionNeutral")); return Name; }
}

UCirrovaVehicleComponent::UCirrovaVehicleComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;

	ComponentInstanceId = GNextComponentInstanceId.fetch_add(1, std::memory_order_relaxed);

	// 默认发动机制动曲线（启用时覆盖容器的线性制动）。
	EngineBrakingCurve.Reset();
	{
		FCirrovaEngineBrakingPoint Point;
		Point.RPM = 0.0f;
		Point.Torque = 0.0f;
		EngineBrakingCurve.Add(Point);
		Point.RPM = 3000.0f;
		Point.Torque = 80.0f;
		EngineBrakingCurve.Add(Point);
		Point.RPM = 6000.0f;
		Point.Torque = 140.0f;
		EngineBrakingCurve.Add(Point);
	}
}

bool UCirrovaVehicleComponent::ShouldCreatePhysicsState() const
{
	// UActorComponent 默认返回 false；载具必须拥有物理状态生命周期回调。
	return true;
}

void UCirrovaVehicleComponent::OnCreatePhysicsState()
{
	Super::OnCreatePhysicsState();
	bHasPhysicsState = true;
	if (bBeginPlayCalled && !bEndedPlay && !bInitializationFailed)
	{
		TryInitializePhysics();
	}
}

void UCirrovaVehicleComponent::OnDestroyPhysicsState()
{
	TeardownPhysics(true);
	bHasPhysicsState = false;
	Super::OnDestroyPhysicsState();
}

bool UCirrovaVehicleComponent::ResolveChassisPrimitive()
{
	const AActor* Owner = GetOwner();
	if (!IsValid(Owner)) { return false; }
	UPrimitiveComponent* Root = Cast<UPrimitiveComponent>(Owner->GetRootComponent());
	if (!Root) { return false; }
	ChassisPrimitive = Root;
	if (PhysicsProxyOverride) { return true; }
	if (Cast<UClusterUnionComponent>(Root) != nullptr) { return true; }
	return Root->IsSimulatingPhysics();
}

void UCirrovaVehicleComponent::TryInitializePhysics()
{
	if (bEndedPlay || bInitializationFailed || bDisassembled || !bBeginPlayCalled || !bHasPhysicsState || bPhysicsStateActive)
	{
		return;
	}

	if (!ResolveChassisPrimitive() || !ChassisPrimitive.IsValid())
	{
		if (!bWarnedNoPhysicsRoot)
		{
			bWarnedNoPhysicsRoot = true;
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：拥有者根组件尚未就绪或不是模拟物理的图元组件，等待重试。")
			);
		}
		return;
	}

	UCirrovaSchedulerSubsystem* Scheduler = GetWorld()
		? GetWorld()->GetSubsystem<UCirrovaSchedulerSubsystem>()
		: nullptr;
	if (!Scheduler)
	{
		if (!bWarnedPendingInit)
		{
			bWarnedPendingInit = true;
			UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：调度器子系统尚未就绪，等待重试。"));
		}
		return;
	}

	FString ConfigurationError;
	if (!ValidateConfiguration(ConfigurationError) || !ValidateExtendedConfiguration(ConfigurationError))
	{
		bInitializationFailed = true;
		UE_LOG(
			LogCirrova,
			Error,
			TEXT("Cirrova 载具组件配置无效：%s。组件已停用。"),
			*ConfigurationError
		);
		SetComponentTickEnabled(false);
		return;
	}

	EnsureNetworkBridge();
	InitializeNetworkPhysics();

	UPrimitiveComponent* Root = ChassisPrimitive.Get();
	const float ChassisMass = ResolveChassisMassKg(Root);
	LogInitializationDiagnostics(ChassisMass);

	// 双重支撑诊断：其它带碰撞的挂载体会与解析悬挂争夺接地来源。
	TArray<UPrimitiveComponent*> PrimitiveComponents;
	GetOwner()->GetComponents(PrimitiveComponents);
	for (const UPrimitiveComponent* Primitive : PrimitiveComponents)
	{
		if (!Primitive || Primitive == Root) { continue; }
		if (Primitive->GetCollisionEnabled() == ECollisionEnabled::NoCollision) { continue; }
		UE_LOG(
			LogCirrova,
			Log,
			TEXT("Cirrova 载具组件：检测到额外碰撞组件 %s（配置 %s）。若为车轮视觉件，请设为 NoCollision，避免与解析悬挂构成双重支撑。"),
			*Primitive->GetName(),
			*Primitive->GetCollisionProfileName().ToString()
		);
	}

	if (WheelEnabled.Num() != ActiveWheelConfigs.Num())
	{
		WheelEnabled.Init(true, ActiveWheelConfigs.Num());
	}

	if (bOverrideBodyDamping)
	{
		Root->SetLinearDamping(FMath::IsFinite(BodyLinearDamping) ? FMath::Max(BodyLinearDamping, 0.0f) : 0.0f);
		Root->SetAngularDamping(FMath::IsFinite(BodyAngularDamping) ? FMath::Max(BodyAngularDamping, 0.0f) : 0.0f);
	}

	bWarnedNativeSuspensionForcePoint = false;
	TSharedPtr<FCirrovaModuleAssembly> CandidateAssembly;
	TUniquePtr<FCirrovaVehicleRuntime> Runtime = MakeUnique<FCirrovaVehicleRuntime>();
	FString BuildError;
	if (!BuildRuntime(*Runtime, CandidateAssembly, BuildError, false, true))
	{
		bInitializationFailed = true;
		SetComponentTickEnabled(false);
		PendingWheelCarryStates.Reset();
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件初始化失败：%s。"), *BuildError);
		return;
	}

	const int32 WheelCount = Runtime->Wheels.Num();
	ActiveWheelConfigIndices.SetNum(WheelCount);
	WheelStates.SetNum(WheelCount);
	InterpolatedWheels.SetNum(WheelCount);
	WheelStableIds.SetNum(WheelCount);
	WheelMountLocations.SetNum(WheelCount);
	WheelTouchPrev.Init(0, WheelCount);
	WheelSlipPrev.Init(0, WheelCount);
	WheelLockedPrev.Init(0, WheelCount);
	WheelBottomedPrev.Init(0, WheelCount);
	WheelBaselinePending.Init(0, WheelCount);
	for (int32 Index = 0; Index < WheelCount; ++Index)
	{
		const FCirrovaWheelRuntime& Wheel = Runtime->Wheels[Index];
		ActiveWheelConfigIndices[Index] = Wheel.ConfigIndex;
		WheelStableIds[Index] = Wheel.StableId;
		WheelMountLocations[Index] = Wheel.MountLocation;

		FCirrovaWheelState& State = WheelStates[Index];
		State = FCirrovaWheelState();
		State.MaxLength = Wheel.MaxLength;
		State.Radius = Wheel.Radius;
		State.SuspensionAxis = Wheel.SuspensionAxis;

		FCirrovaInterpolatedWheelState& Interp = InterpolatedWheels[Index];
		Interp = FCirrovaInterpolatedWheelState();
		Interp.Radius = Wheel.Radius;
		Interp.MaxLength = Wheel.MaxLength;
		Interp.RestLength = Wheel.RestLength;
		Interp.MinLength = Wheel.MinLength;
		Interp.bReverseDirection = Wheel.bReverseDirection;
		Interp.SuspensionAxis = Wheel.SuspensionAxis;
	}

	const int64 CandidateLayoutId = static_cast<int64>(Runtime->WheelLayoutId);
	if (Runtime->Graph) { RefreshCachedTopologyCounts(*Runtime->Graph); }

	ModuleAssembly = MoveTemp(CandidateAssembly);
	PendingWheelCarryStates.Reset();
	ResetGameplayForRebuild();
	ResetPlanRevisionHistory();
	ObservationCache.Reset();
	ModuleOutputValueCache.Reset();
	StaleOutputFrameCount = 0;
	if (ModuleAssembly && ModuleAssembly->GetPlan())
	{
		PlanRevisionBase = FMath::Max(PlanRevisionBase, ModuleAssembly->GetPlan()->Revision);
		RegisterAcceptedPlanLayout(ModuleAssembly->GetPlan()->Revision);
	}
	AppliedModuleRevision = 0;
	LastConfirmedRevision = 0;
	LastConfirmedModules.Reset();
	bHasReceivedOutput = false;
	CurrentGearState = 1;
	TargetGearState = 1;
	bShiftingState = false;
	LastGearOutput = 0;
	bGearEventBaselineValid = false;
	LastEngineTorqueNm = 0.0f;
	LastClutchEngagement = 1.0f;
	LastTCSModulation = 1.0f;
	LastVehicleSpeedMps = 0.0f;
	LastForwardSpeedMps = 0.0f;

	Runtime->NetworkBridge = NetworkBridge;
	int32 RegisteredVehicleId = INDEX_NONE;
	if (!Scheduler->RegisterVehicle(this, MoveTemp(Runtime), &RegisteredVehicleId))
	{
		ModuleAssembly.Reset();
		WheelStates.Reset();
		InterpolatedWheels.Reset();
		WheelStableIds.Reset();
		WheelMountLocations.Reset();
		ActiveWheelConfigIndices.Reset();
		WheelTouchPrev.Reset();
		WheelSlipPrev.Reset();
		WheelLockedPrev.Reset();
		WheelBottomedPrev.Reset();
		WheelBaselinePending.Reset();
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：注册到调度器失败，将在后续帧重试。"));
		return;
	}

	++PhysicsGeneration;
	ActiveRegisteredVehicleId = RegisteredVehicleId;
	ActiveWheelLayoutId = CandidateLayoutId;
	ActiveWheelStableIds = WheelStableIds;
	ResetRoleObservationState(false);
	bWarnedRoleIdentityMismatch = false;

	ActiveRootProxy = ResolveActiveRootProxy();
	bPhysicsStateActive = true;
	bWarnedNoPhysicsRoot = false;
	bWarnedPendingInit = false;
	bWarnedSubstepBudget = false;
	bWarnedCouplingFallback = false;
	NoSuspensionLoadSeconds = 0.0f;
	bWarnedNoSuspensionLoad = false;
	bWarnedGroundProxyFallback = false;
	bWarnedNonFiniteTelemetry = false;
	bWarnedNativeSuspensionInactive = false;
	bWarnedNativeSuspensionForcePoint = false;

	// 网络数据历史绑定：桥与网络组件就绪时创建（已创建则复用）。
	if (NetworkPhysicsComponent && NetworkBridge.IsValid()
		&& !bNetworkDataHistoryCreated && ResolveEngineNetworkPredictionEnabled())
	{
		NetworkPhysicsComponent->CreateDataHistory<FCirrovaNetworkPhysicsTraits>(this);
		bNetworkDataHistoryCreated = true;
		bNetworkPhysicsPredictionActive = true;
		UpdateLocalControlRelay();
	}

	ApplyCollisionBindings();
	RebuildPresentationPlan();
	OnVehiclePhysicsStateChangedEvent.Broadcast(true);
	OnVehiclePhysicsStateChangedNative.Broadcast(true);
}

void UCirrovaVehicleComponent::TeardownPhysics(const bool bBroadcast)
{
	if (NetworkPhysicsComponent && bNetworkDataHistoryCreated)
	{
		NetworkPhysicsComponent->RemoveDataHistory();
		bNetworkDataHistoryCreated = false;
	}
	bNetworkPhysicsPredictionActive = false;
	ClearNetworkBridgeState();

	if (UCirrovaSchedulerSubsystem* Scheduler = GetWorld()
		? GetWorld()->GetSubsystem<UCirrovaSchedulerSubsystem>()
		: nullptr)
	{
		Scheduler->UnregisterVehicle(this);
	}

	const bool bWasActive = bPhysicsStateActive;
	bPhysicsStateActive = false;
	ActiveRootProxy = nullptr;
	ActiveRegisteredVehicleId = INDEX_NONE;
	ActiveWheelLayoutId = 0;
	ActiveWheelStableIds.Reset();
	ResetRoleObservationState(false);
	bWarnedRoleIdentityMismatch = false;
	GraphEdgeCount = 0;
	GraphPortCount = 0;
	RotationalIslandCount = 0;

	ResetGameplayForRebuild();
	RestorePresentationTargets();
	RestoreCollisionSuppression();
	ObservationCache.Reset();
	ModuleOutputValueCache.Reset();
	StaleOutputFrameCount = 0;
	if (PlanRevisionHistory.IsValid()) { PlanRevisionHistory->Reset(); }
	SuppressedComponents.Reset();
	ModuleAssembly.Reset();
	WheelRecycleStates.Reset();
	WheelRecycleOrder.Reset();
	PendingWheelCarryStates.Reset();

	WheelStates.Reset();
	InterpolatedWheels.Reset();
	WheelStableIds.Reset();
	WheelMountLocations.Reset();
	ActiveWheelConfigIndices.Reset();
	WheelTouchPrev.Reset();
	WheelSlipPrev.Reset();
	WheelLockedPrev.Reset();
	WheelBottomedPrev.Reset();
	WheelBaselinePending.Reset();

	AppliedModuleRevision = 0;
	LastConfirmedRevision = 0;
	LastConfirmedModules.Reset();
	bHasReceivedOutput = false;
	LastGearOutput = 0;
	bGearEventBaselineValid = false;
	bNeutralResetActive = false;
	bResetPending = false;
	bTeleportPending = false;
	LastEngineTorqueNm = 0.0f;
	LastClutchEngagement = 1.0f;
	LastTCSModulation = 1.0f;
	LastVehicleSpeedMps = 0.0f;
	LastForwardSpeedMps = 0.0f;

	if (bBroadcast && bWasActive)
	{
		OnVehiclePhysicsStateChangedEvent.Broadcast(false);
		OnVehiclePhysicsStateChangedNative.Broadcast(false);
	}
}

void UCirrovaVehicleComponent::LogInitializationDiagnostics(const float ChassisMass) const
{
	UE_LOG(
		LogCirrova,
		Log,
		TEXT("Cirrova 载具组件初始化：底盘质量 %.1f kg，车轮 %d 个。"),
		ChassisMass,
		ActiveWheelConfigs.Num()
	);
	if (ChassisMass < 100.0f)
	{
		UE_LOG(
			LogCirrova,
			Warning,
			TEXT("Cirrova 载具组件：底盘质量 %.1f kg 远低于默认参数适用区间（约 1000 kg），请按质量缩放悬挂刚度与阻尼。"),
			ChassisMass
		);
	}

	const float WheelCount = static_cast<float>(FMath::Max(ActiveWheelConfigs.Num(), 1));
	const float StaticLoadPerWheel = ChassisMass * 9.8f / WheelCount;
	const float QuarterMass = ChassisMass / WheelCount;
	for (int32 Index = 0; Index < ActiveWheelConfigs.Num(); ++Index)
	{
		const FCirrovaWheelConfig& Config = ActiveWheelConfigs[Index];
		const float Travel = Config.SuspensionRestLength - Config.SuspensionMinLength;
		const float StaticCompression = StaticLoadPerWheel
			/ FMath::Max(Config.SuspensionStiffness, KINDA_SMALL_NUMBER);
		const float NaturalFrequency = FMath::Sqrt(
			FMath::Max(Config.SuspensionStiffness / QuarterMass, 0.0f)
		) / (2.0f * PI);
		const float DiagnosticCompressionDamping = Config.CompressionDamping > 0.0f
			? Config.CompressionDamping
			: Config.SuspensionDamping;
		const float DiagnosticReboundDamping = Config.ReboundDamping > 0.0f
			? Config.ReboundDamping
			: Config.SuspensionDamping;
		const float DiagnosticDamping = 0.5f
		 * (DiagnosticCompressionDamping + DiagnosticReboundDamping);
		const float DampingRatio = DiagnosticDamping / (
			2.0f * FMath::Sqrt(FMath::Max(Config.SuspensionStiffness * QuarterMass, KINDA_SMALL_NUMBER))
		);
		const float SagPercent = Travel > KINDA_SMALL_NUMBER
			? StaticCompression / Travel * 100.0f
			: 0.0f;

		UE_LOG(
			LogCirrova,
			Log,
			TEXT("Cirrova 载具组件：车轮 %d 悬挂诊断：静态压缩 %.3f m（占行程 %.1f%%），固有频率 %.2f Hz，阻尼比 %.2f。"),
			Index,
			StaticCompression,
			SagPercent,
			NaturalFrequency,
			DampingRatio
		);
		if (Travel > KINDA_SMALL_NUMBER && StaticCompression > Travel * 0.9f)
		{
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：车轮 %d 的静平衡压缩超过行程 90%%，悬挂过软或底盘过重。"),
				Index
			);
		}
		if (DampingRatio < 0.2f)
		{
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：车轮 %d 的阻尼比 %.2f 偏低，落地与冲击后会出现往复振荡。"),
				Index,
				DampingRatio
			);
		}
		else if (DampingRatio > 1.2f)
		{
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：车轮 %d 的阻尼比 %.2f 偏高，路面跟随与吸收变差。"),
				Index,
				DampingRatio
			);
		}
	}
}

void UCirrovaVehicleComponent::BeginPlay()
{
	Super::BeginPlay();
	bBeginPlayCalled = true;
	bEndedPlay = false;
	bInitializationFailed = false;
	SubscribeModuleCatalogChanges();

	ChassisPrimitive = Cast<UPrimitiveComponent>(GetOwner() ? GetOwner()->GetRootComponent() : nullptr);

	if (VehicleDefinition && !bDefinitionActive)
	{
		TArray<FCirrovaDefinitionDiagnostic> DefinitionDiags;
		if (!ApplyVehicleDefinitionInternal(VehicleDefinition, false, DefinitionDiags))
		{
			StoreDefinitionDiagnostics(MoveTemp(DefinitionDiags));
			bInitializationFailed = true;
			UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：载具定义解析失败，组件已停用。"));
			SetComponentTickEnabled(false);
			return;
		}
		StoreDefinitionDiagnostics(MoveTemp(DefinitionDiags));
	}

	if (!bDefinitionActive && !IsTestPresetConfiguration())
	{
		bInitializationFailed = true;
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：未指定有效的载具定义资产，组件已停用。"));
		SetComponentTickEnabled(false);
		return;
	}

	FString ConfigurationError;
	if (!ValidateConfiguration(ConfigurationError) || !ValidateExtendedConfiguration(ConfigurationError))
	{
		bInitializationFailed = true;
		UE_LOG(
			LogCirrova,
			Error,
			TEXT("Cirrova 载具组件配置无效：%s。组件已停用。"),
			*ConfigurationError
		);
		SetComponentTickEnabled(false);
		return;
	}

	EnsureInputProducer();
	InitializeNetworkPhysics();
	TryInitializePhysics();
}

void UCirrovaVehicleComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	UnsubscribeModuleCatalogChanges();
	bEndedPlay = true;
	RestorePresentationTargets();
	PresentationRuntimes.Reset();
	ReleaseAllPresentationHandlers();
	PresentationDiagnostics.Reset();
	TeardownPhysics(true);
	ShutdownNetworkPhysics(true);
	ModuleAssembly.Reset();
	ResetTestPresetConfiguration();
	bBeginPlayCalled = false;
	Super::EndPlay(EndPlayReason);
}

IPhysicsProxyBase* UCirrovaVehicleComponent::ResolveActiveRootProxy() const
{
	if (PhysicsProxyOverride) { return PhysicsProxyOverride; }
	const UPrimitiveComponent* Chassis = ChassisPrimitive.Get();
	if (!Chassis) { return nullptr; }
	if (const UClusterUnionComponent* ClusterUnion = Cast<UClusterUnionComponent>(Chassis))
	{
		return FCirrovaPhysicsAdapter::GetClusterUnionRootProxy(ClusterUnion);
	}
	if (const FBodyInstance* BodyInstance = Chassis->GetBodyInstance())
	{
		return FCirrovaPhysicsAdapter::GetBodyInstancePhysicsProxy(BodyInstance);
	}
	return nullptr;
}

void UCirrovaVehicleComponent::TickComponent(
	float DeltaTime,
	ELevelTick TickType,
	FActorComponentTickFunction* ThisTickFunction
)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	if (!bEndedPlay) { ProcessDeferredGameplayRequests(); }

	if (!bPhysicsStateActive && !bEndedPlay && bBeginPlayCalled && !bInitializationFailed)
	{
		TryInitializePhysics();
	}
	if (bPhysicsStateActive && !bEndedPlay)
	{
		// 根物理对象身份变化（如 Cluster Union 根重建）时重绑悬挂/轮胎约束。
		IPhysicsProxyBase* CurrentProxy = ResolveActiveRootProxy();
		if (CurrentProxy && CurrentProxy != ActiveRootProxy)
		{
			if (ActiveRootProxy)
			{
				UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：物理根对象身份变化，重建载具物理状态并重绑约束。"));
			}
			TeardownPhysics(true);
			TryInitializePhysics();
			return;
		}
		if (CurrentProxy) { ActiveRootProxy = CurrentProxy; }
		ReapplySuppressionIfNeeded();
	}

	// 驾驶员输入或保持唤醒期间保持刚体唤醒。
	if (ChassisPrimitive.IsValid()
		&& (ThrottleInput > 0.0f || BrakeInput > 0.0f || HandbrakeInput > 0.0f
			|| !FMath::IsNearlyZero(SteeringInput) || bKeepVehicleAwake))
	{
		ChassisPrimitive->WakeRigidBody();
	}

	// 验证：周期输出遥测，无需手动按快照键。
	const bool bLogTelemetry = bLogTelemetryPeriodically
		|| CVarCirrovaLogTelemetry.GetValueOnGameThread() != 0;
	if (bLogTelemetry && TelemetryLogIntervalSeconds > KINDA_SMALL_NUMBER)
	{
		TelemetryLogAccumulator += DeltaTime;
		while (TelemetryLogAccumulator >= TelemetryLogIntervalSeconds)
		{
			TelemetryLogAccumulator -= TelemetryLogIntervalSeconds;
			LogDebugSnapshot();
		}
	}

#if !UE_BUILD_SHIPPING
	const bool bDrawDebugNow = bDrawDebug || CVarCirrovaDebugDraw.GetValueOnGameThread() != 0;
	if (!bDrawDebugNow || !ChassisPrimitive.IsValid()) { return; }

	const FTransform ChassisToWorld = ChassisPrimitive->GetComponentTransform();
	for (int32 Index = 0; Index < WheelStates.Num(); ++Index)
	{
		const FVector MountWorld = WheelMountLocations.IsValidIndex(Index)
			? ChassisToWorld.TransformPosition(WheelMountLocations[Index])
			: ChassisToWorld.GetLocation();
		DrawWheelDebug(WheelStates[Index], MountWorld, ChassisToWorld);
	}
	// 车辆级调试文本（RPM 表/倾角/接触 LOD/降级标志）与倾角辅助力矩/世界 Up 箭头。
	if (UWorld* DebugWorld = GetWorld())
	{
		const FString DiagText = GetDebugDiagnosticsString();
		if (!DiagText.IsEmpty())
		{
			const FVector TextAnchor = ChassisToWorld.TransformPosition(FVector(0.0f, 0.0f, 160.0f));
			DrawDebugString(DebugWorld, TextAnchor, DiagText, nullptr, FColor::White, 0.0f, false, 1.0f);
		}
		const FVector ChassisLocation = ChassisToWorld.GetLocation();
		const FVector ChassisUp = ChassisToWorld.GetUnitAxis(EAxis::Z);
		if (!LastEffectiveWorldUp.IsNearlyZero())
		{
			DrawDebugDirectionalArrow(
				DebugWorld,
				ChassisLocation,
				ChassisLocation + LastEffectiveWorldUp.GetSafeNormal() * 150.0f,
				60.0f,
				FColor::Green,
				false,
				-1.0f,
				0,
				2.0f
			);
		}
		if (bLastLeanAssistEnabled && !LastLeanTargetWorld.IsNearlyZero())
		{
			DrawDebugDirectionalArrow(
				DebugWorld,
				ChassisLocation,
				ChassisLocation + LastLeanTargetWorld.GetSafeNormal() * 120.0f,
				50.0f,
				FColor::Cyan,
				false,
				-1.0f,
				0,
				1.5f
			);
		}
		if (bLastLeanAssistActive && FMath::IsFinite(LastLeanAssistTorqueNm)
			&& !FMath::IsNearlyZero(LastLeanAssistTorqueNm))
		{
			const FVector Forward = ChassisToWorld.GetUnitAxis(EAxis::X);
			const FVector ArrowStart = ChassisLocation + ChassisUp * 50.0f;
			const float ArrowLength = FMath::Clamp(LastLeanAssistTorqueNm * 0.02f, -300.0f, 300.0f);
			DrawDebugDirectionalArrow(
				DebugWorld,
				ArrowStart,
				ArrowStart + Forward * ArrowLength,
				80.0f,
				FColor::Orange,
				false,
				-1.0f,
				0,
				2.0f
			);
		}
	}
#endif
}

void UCirrovaVehicleComponent::SetThrottle(float Value)
{
	ThrottleInput = Value;
	WriteInputValue(CirrovaInput::Throttle(), FCirrovaChannelValue::MakeFloat(Value));
	if (ChassisPrimitive.IsValid() && Value > 0.0f) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetSteering(float Value)
{
	SteeringInput = Value;
	WriteInputValue(CirrovaInput::Steering(), FCirrovaChannelValue::MakeFloat(Value));
	if (ChassisPrimitive.IsValid() && !FMath::IsNearlyZero(Value)) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetBrake(float Value)
{
	BrakeInput = Value;
	WriteInputValue(CirrovaInput::Brake(), FCirrovaChannelValue::MakeFloat(Value));
	if (ChassisPrimitive.IsValid() && Value > 0.0f) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetHandbrake(float Value)
{
	HandbrakeInput = Value;
	WriteInputValue(CirrovaInput::Handbrake(), FCirrovaChannelValue::MakeFloat(Value));
	if (ChassisPrimitive.IsValid() && Value > 0.0f) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetGear(int32 Gear)
{
	// 旧绝对目标接口：取消未完成的逐挡请求，保持既有逐帧绝对语义。
	bHasGearRequest = false;
	bGearRequestAwaitingConfirm = false;
	GearInput = Gear;
	WriteInputValue(CirrovaInput::Gear(), FCirrovaChannelValue::MakeInt(Gear));
	if (ChassisPrimitive.IsValid() && Gear != 0) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetClutch(float Value)
{
	WriteInputValue(CirrovaInput::Clutch(), FCirrovaChannelValue::MakeFloat(Value));
	if (ChassisPrimitive.IsValid()) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetBoost(float Value)
{
	WriteInputValue(CirrovaInput::Boost(), FCirrovaChannelValue::MakeFloat(Value));
	if (ChassisPrimitive.IsValid() && Value > 0.0f) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetPitch(float Value)
{
	WriteInputValue(CirrovaInput::Pitch(), FCirrovaChannelValue::MakeFloat(Value));
	if (ChassisPrimitive.IsValid() && !FMath::IsNearlyZero(Value)) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetRoll(float Value)
{
	WriteInputValue(CirrovaInput::Roll(), FCirrovaChannelValue::MakeFloat(Value));
	if (ChassisPrimitive.IsValid() && !FMath::IsNearlyZero(Value)) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetYaw(float Value)
{
	WriteInputValue(CirrovaInput::Yaw(), FCirrovaChannelValue::MakeFloat(Value));
	if (ChassisPrimitive.IsValid() && !FMath::IsNearlyZero(Value)) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetReverse(bool bReverse)
{
	WriteInputValue(CirrovaInput::Reverse(), FCirrovaChannelValue::MakeBool(bReverse));
	if (ChassisPrimitive.IsValid() && bReverse) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetGearInput(int32 Gear)
{
	if (TransmissionType != ECirrovaTransmissionType::Manual)
	{
		// 自动挡仅接受空挡请求（非 0 请求忽略）。
		if (Gear == 0) { ResetTransmissionToNeutral(); }
		return;
	}
	const int32 Clamped = ClampGearRequest(Gear);
	const int32 CurrentTarget = bHasReceivedOutput ? TargetGearState : GearInput;
	GearRequestTarget = Clamped;
	GearRequestSteppedGear = CurrentTarget;
	bHasGearRequest = true;
	bGearRequestAwaitingConfirm = false;
	GearRequestConfirmTimer = 0.0f;
	if (ChassisPrimitive.IsValid() && Clamped != 0) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::ResetTransmissionToNeutral()
{
	bHasGearRequest = false;
	bGearRequestAwaitingConfirm = false;
	GearRequestConfirmTimer = 0.0f;
	GearInput = 0;
	WriteInputValue(CirrovaInput::Gear(), FCirrovaChannelValue::MakeInt(0));
	bNeutralResetActive = true;
	if (ChassisPrimitive.IsValid()) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::AddInput(FName Name, ECirrovaChannelType Type)
{
	if (Name.IsNone()) { return; }
	NamedChannelTypes.Add(Name, Type);
	EnsureInputProducer();
	if (UCirrovaDefaultInputProducer* Default = Cast<UCirrovaDefaultInputProducer>(DefaultInputProducer))
	{
		Default->DeclareChannel(Name, Type);
	}
}

void UCirrovaVehicleComponent::SetInputBool(FName Name, bool Value, ECirrovaInputBufferAction Action)
{
	WriteInputValue(Name, FCirrovaChannelValue::MakeBool(Value), Action);
}

void UCirrovaVehicleComponent::SetInputInteger(FName Name, int32 Value, ECirrovaInputBufferAction Action)
{
	WriteInputValue(Name, FCirrovaChannelValue::MakeInt(Value), Action);
}

void UCirrovaVehicleComponent::SetInputAxis1D(FName Name, float Value, ECirrovaInputBufferAction Action)
{
	WriteInputValue(Name, FCirrovaChannelValue::MakeFloat(Value), Action);
}

void UCirrovaVehicleComponent::SetInputAxis2D(FName Name, const FVector2D& Value, ECirrovaInputBufferAction Action)
{
	WriteInputValue(Name, FCirrovaChannelValue::MakeVector2D(Value), Action);
}

void UCirrovaVehicleComponent::SetInputAxis3D(FName Name, const FVector& Value, ECirrovaInputBufferAction Action)
{
	WriteInputValue(Name, FCirrovaChannelValue::MakeVector3D(Value), Action);
}

void UCirrovaVehicleComponent::SetStateBool(FName Name, bool Value)
{
	if (!Name.IsNone()) { ControlStates.Add(Name, FCirrovaChannelValue::MakeBool(Value)); }
}

void UCirrovaVehicleComponent::SetStateInteger(FName Name, int32 Value)
{
	if (!Name.IsNone()) { ControlStates.Add(Name, FCirrovaChannelValue::MakeInt(Value)); }
}

void UCirrovaVehicleComponent::SetStateFloat(FName Name, float Value)
{
	if (!Name.IsNone()) { ControlStates.Add(Name, FCirrovaChannelValue::MakeFloat(Value)); }
}

void UCirrovaVehicleComponent::SetStateVector2D(FName Name, const FVector2D& Value)
{
	if (!Name.IsNone()) { ControlStates.Add(Name, FCirrovaChannelValue::MakeVector2D(Value)); }
}

void UCirrovaVehicleComponent::SetStateVector3D(FName Name, const FVector& Value)
{
	if (!Name.IsNone()) { ControlStates.Add(Name, FCirrovaChannelValue::MakeVector3D(Value)); }
}

void UCirrovaVehicleComponent::SetModuleTrigger(const int32 ModuleIndex, const bool bTriggered)
{
	if (ModuleAssembly && ModuleAssembly->SetTrigger(ModuleIndex, bTriggered)
		&& bTriggered && ChassisPrimitive.IsValid()) { ChassisPrimitive->WakeRigidBody(); }
}

bool UCirrovaVehicleComponent::SetTriggerChannel(const FName Channel, const bool bTriggered)
{
	if (!ModuleAssembly || !ModuleAssembly->SetTrigger(Channel, bTriggered)) { return false; }
	if (bTriggered && ChassisPrimitive.IsValid()) { ChassisPrimitive->WakeRigidBody(); }
	return true;
}

void UCirrovaVehicleComponent::ResetModuleTriggers()
{
	if (ModuleAssembly) { ModuleAssembly->ResetLevels(); }
}

bool UCirrovaVehicleComponent::CanSubmitModuleEdit(FString& OutError) const
{
	if (!IsInGameThread() || !ModuleAssembly)
	{
		OutError = TEXT("只能在游戏线程编辑已注册载具的模块。");
		return false;
	}
	return true;
}

bool UCirrovaVehicleComponent::ResolveModuleDefinitions(
	const FCirrovaModuleGraphDocument& Document,
	TArray<FCirrovaResolvedModuleDefinition>& OutDefinitions,
	FString& OutError
) const
{
	OutDefinitions.Reset();
	OutError.Reset();
	OutDefinitions.Reserve(Document.Modules.Num());
	for (const FCirrovaGraphModule& Module : Document.Modules)
	{
		FCirrovaModuleDefinitionRef Ref;
		for (const FCirrovaModuleNodeOverride& NodeOverride : ActiveModuleNodeOverrides)
		{
			if (NodeOverride.ModuleStableId == Module.StableId)
			{
				Ref = NodeOverride.Definition;
				break;
			}
		}
		FCirrovaResolvedModuleDefinition Resolved;
		FString DefError;
		if (!FCirrovaModuleCatalog::Get().ResolveEffectiveDefinition(Ref, Module.TypeId, Resolved, &DefError))
		{
			OutError = FString::Printf(TEXT("模块定义解析失败：%s"), *DefError);
			return false;
		}
		OutDefinitions.Add(MoveTemp(Resolved));
	}
	return true;
}

void UCirrovaVehicleComponent::BuildModuleDerivedRuntimeState(
	const FCirrovaModuleGraphDocument& Document,
	const TArray<FCirrovaResolvedModuleDefinition>& ResolvedDefinitions,
	TArray<FCirrovaEffectiveModuleBehaviorSource>& OutBehaviorSources,
	TArray<FCirrovaEffectivePresentationRule>& OutPresentationRules,
	TArray<FCirrovaPresentationHandlerBinding>& OutHandlerBindings
) const
{
	OutBehaviorSources.Reset();
	OutPresentationRules.Reset();
	OutHandlerBindings.Reset();
	OutBehaviorSources.Reserve(Document.Modules.Num());
	for (int32 ModuleIndex = 0; ModuleIndex < Document.Modules.Num(); ++ModuleIndex)
	{
		if (!ResolvedDefinitions.IsValidIndex(ModuleIndex)) { break; }
		const FCirrovaGraphModule& Module = Document.Modules[ModuleIndex];
		const FCirrovaResolvedModuleDefinition& Definition = ResolvedDefinitions[ModuleIndex];
		const FCirrovaModuleNodeOverride* NodeOverride = nullptr;
		for (const FCirrovaModuleNodeOverride& Override : ActiveModuleNodeOverrides)
		{
			if (Override.ModuleStableId == Module.StableId)
			{
				NodeOverride = &Override;
				break;
			}
		}

		if (!Definition.PresentationHandlerClass.IsNull())
		{
			FCirrovaPresentationHandlerBinding& HandlerBinding =
				OutHandlerBindings.AddDefaulted_GetRef();
			HandlerBinding.ModuleStableId = Module.StableId;
			HandlerBinding.ModuleType = Module.TypeId;
			HandlerBinding.HandlerClassPath = Definition.PresentationHandlerClass;
		}

		FCirrovaEffectiveModuleBehaviorSource& BehaviorSource =
			OutBehaviorSources.AddDefaulted_GetRef();
		BehaviorSource.ModuleStableId = Module.StableId;
		BehaviorSource.ModuleType = Module.TypeId;
		BehaviorSource.DefaultBehaviors = Definition.Behaviors;
		if (NodeOverride) { BehaviorSource.BehaviorOverrides = NodeOverride->BehaviorOverrides; }

		TArray<FCirrovaEffectivePresentationRule> InstanceRules;
		const TArray<FCirrovaPresentationRuleOverride>* Overrides =
			NodeOverride ? &NodeOverride->PresentationOverrides : nullptr;
		InstanceRules.Reserve(Definition.PresentationRules.Num() + (Overrides ? Overrides->Num() : 0));
		for (const FCirrovaPresentationRule& Rule : Definition.PresentationRules)
		{
			FCirrovaEffectivePresentationRule& EffectiveRule = InstanceRules.AddDefaulted_GetRef();
			EffectiveRule.ModuleStableId = Module.StableId;
			EffectiveRule.Rule = Rule;
			EffectiveRule.bEnabled = true;
		}
		if (Overrides)
		{
			for (const FCirrovaPresentationRuleOverride& RuleOverride : *Overrides)
			{
				if (RuleOverride.RuleId.IsNone()) { continue; }
				int32 ExistingIndex = INDEX_NONE;
				for (int32 RuleIndex = 0; RuleIndex < InstanceRules.Num(); ++RuleIndex)
				{
					if (InstanceRules[RuleIndex].Rule.RuleId == RuleOverride.RuleId)
					{
						ExistingIndex = RuleIndex;
						break;
					}
				}
				if (RuleOverride.bRemoved)
				{
					if (ExistingIndex != INDEX_NONE) { InstanceRules.RemoveAt(ExistingIndex); }
					continue;
				}
				if (ExistingIndex != INDEX_NONE)
				{
					FCirrovaEffectivePresentationRule& Existing = InstanceRules[ExistingIndex];
					if (RuleOverride.bOverrideSourceKey) { Existing.Rule.SourceKey = RuleOverride.SourceKeyOverride; }
					if (RuleOverride.bOverrideSemantic) { Existing.Rule.Semantic = RuleOverride.SemanticOverride; }
					if (RuleOverride.bOverrideScale) { Existing.Rule.Scale = RuleOverride.Scale; }
					if (RuleOverride.bOverrideOffset) { Existing.Rule.Offset = RuleOverride.Offset; }
					if (RuleOverride.bOverrideEnabled) { Existing.bEnabled = RuleOverride.bEnabledOverride; }
				}
				else if (RuleOverride.bAddIfMissing)
				{
					FCirrovaEffectivePresentationRule& Added = InstanceRules.AddDefaulted_GetRef();
					Added.ModuleStableId = Module.StableId;
					Added.Rule.RuleId = RuleOverride.RuleId;
					Added.Rule.SourceKind = ECirrovaPresentationRuleSourceKind::ModuleOutput;
					Added.Rule.SourceKey = RuleOverride.SourceKeyOverride;
					Added.Rule.Semantic = RuleOverride.SemanticOverride;
					Added.Rule.TargetSlot = RuleOverride.RuleId;
					Added.Rule.AxisLocal = FVector(0.0f, 1.0f, 0.0f);
					Added.Rule.Scale = RuleOverride.Scale;
					Added.Rule.Offset = RuleOverride.Offset;
					Added.bEnabled = RuleOverride.bOverrideEnabled ? RuleOverride.bEnabledOverride : true;
				}
			}
		}
		OutPresentationRules.Append(MoveTemp(InstanceRules));
	}
}

bool UCirrovaVehicleComponent::CommitModuleGraphAndDerivedState(
	const FCirrovaModuleGraphDocument& Document,
	const TArray<FCirrovaResolvedModuleDefinition>& ResolvedDefinitions,
	FString& OutError
)
{
	if (!ModuleAssembly)
	{
		OutError = TEXT("载具尚未初始化。");
		return false;
	}

	TArray<FCirrovaEffectiveModuleBehaviorSource> NewBehaviorSources;
	TArray<FCirrovaEffectivePresentationRule> NewPresentationRules;
	TArray<FCirrovaPresentationHandlerBinding> NewHandlerBindings;
	BuildModuleDerivedRuntimeState(
		Document,
		ResolvedDefinitions,
		NewBehaviorSources,
		NewPresentationRules,
		NewHandlerBindings);

	const TArray<FCirrovaGtBehaviorSlot> OldBaseSlots = BuildGameplayBehaviorSlots();
	TArray<FCirrovaEffectiveModuleBehaviorSource> OldBehaviorSources = MoveTemp(EffectiveModuleBehaviorSources);
	TArray<FCirrovaEffectivePresentationRule> OldPresentationRules = MoveTemp(EffectivePresentationRules);
	TArray<FCirrovaPresentationHandlerBinding> OldHandlerBindings = MoveTemp(ActivePresentationHandlerBindings);
	TArray<TObjectPtr<UCirrovaGameplayBehavior>> OldBehaviorTemplates = MoveTemp(EffectiveBehaviorTemplates);

	EffectiveModuleBehaviorSources = MoveTemp(NewBehaviorSources);
	EffectivePresentationRules = MoveTemp(NewPresentationRules);
	ActivePresentationHandlerBindings = MoveTemp(NewHandlerBindings);
	RebuildEffectiveBehaviorTemplates();
	ModuleAssembly->SetBaseBehaviorSlots(BuildGameplayBehaviorSlots());

	if (!ModuleAssembly->Submit(Document, ResolvedDefinitions, false, OutError))
	{
		EffectiveModuleBehaviorSources = MoveTemp(OldBehaviorSources);
		EffectivePresentationRules = MoveTemp(OldPresentationRules);
		ActivePresentationHandlerBindings = MoveTemp(OldHandlerBindings);
		EffectiveBehaviorTemplates = MoveTemp(OldBehaviorTemplates);
		ModuleAssembly->SetBaseBehaviorSlots(OldBaseSlots);
		return false;
	}

	AcceptedModuleGraph = Document;
	AppliedModuleDefinitions = ResolvedDefinitions;
	if (const TSharedPtr<FCirrovaModulePlan, ESPMode::ThreadSafe>& Plan = ModuleAssembly->GetPlan())
	{
		PlanRevisionBase = Plan->Revision;
		RefreshGtPresentationPlan();
		RegisterAcceptedPlanLayout(PlanRevisionBase);
		RefreshGameplayBehaviorPlan();
	}
	ReconcilePresentationHandlers();
	return true;
}

bool UCirrovaVehicleComponent::TrySetModuleGraph(const FCirrovaModuleGraphDocument& Document, FString& OutError)
{
	if (!CanSubmitModuleEdit(OutError)) { return false; }
	TArray<FCirrovaResolvedModuleDefinition> ResolvedDefinitions;
	if (!ResolveModuleDefinitions(Document, ResolvedDefinitions, OutError)) { return false; }
	return CommitModuleGraphAndDerivedState(Document, ResolvedDefinitions, OutError);
}

void UCirrovaVehicleComponent::SubscribeModuleCatalogChanges()
{
	if (!IsInGameThread() || ModuleCatalogChangedHandle.IsValid()) { return; }
	ModuleCatalogChangedHandle = FCirrovaModuleCatalog::Get().OnCatalogChanged.AddUObject(
		this,
		&UCirrovaVehicleComponent::HandleModuleCatalogChanged);
}

void UCirrovaVehicleComponent::UnsubscribeModuleCatalogChanges()
{
	if (!ModuleCatalogChangedHandle.IsValid()) { return; }
	FCirrovaModuleCatalog::Get().OnCatalogChanged.Remove(ModuleCatalogChangedHandle);
	ModuleCatalogChangedHandle.Reset();
}

void UCirrovaVehicleComponent::AppendModuleHotUpdateDiagnostic(const FString& Error)
{
	const FName Code(TEXT("Definition.ModuleDefinitionHotUpdateFailed"));
	for (const FCirrovaDefinitionDiagnostic& Existing : DefinitionDiagnostics)
	{
		if (Existing.Code == Code && Existing.Actual == Error) { return; }
	}
	FCirrovaDefinitionDiagnostic Diagnostic;
	Diagnostic.Severity = ECirrovaDefinitionDiagnosticSeverity::Error;
	Diagnostic.Code = Code;
	Diagnostic.AssetPath = VehicleDefinition ? VehicleDefinition->GetPathName() : TEXT("<null>");
	Diagnostic.FieldName = FName(TEXT("ModuleGraph"));
	Diagnostic.Expected = TEXT("可解析并编译的模块定义");
	Diagnostic.Actual = Error;
	Diagnostic.SuggestedAction = TEXT("修正或重新注册被引用的模块定义，确认模块图仍可编译后重试。");
	Diagnostic.Message = FString::Printf(TEXT("模块定义热更新失败，保留原有模块图计划：%s"), *Error);
	DefinitionDiagnostics.Add(MoveTemp(Diagnostic));
	StoreDefinitionDiagnostics(DefinitionDiagnostics);
}

void UCirrovaVehicleComponent::ClearModuleHotUpdateDiagnostics()
{
	const FName Code(TEXT("Definition.ModuleDefinitionHotUpdateFailed"));
	const int32 Removed = DefinitionDiagnostics.RemoveAll(
		[Code](const FCirrovaDefinitionDiagnostic& Diagnostic)
		{
			return Diagnostic.Code == Code;
		});
	if (Removed > 0) { StoreDefinitionDiagnostics(DefinitionDiagnostics); }
}

void UCirrovaVehicleComponent::HandleModuleCatalogChanged()
{
	if (!IsInGameThread() || !bBeginPlayCalled || bEndedPlay || !bDefinitionActive) { return; }
	if (!ModuleAssembly || !ModuleAssembly->GetPlan()) { return; }
	if (!AcceptedModuleGraph.IsSet()) { return; }
	const FCirrovaModuleGraphDocument Document = AcceptedModuleGraph.GetValue();
	if (Document.Modules.IsEmpty()) { return; }

	TArray<FCirrovaResolvedModuleDefinition> ResolvedDefinitions;
	FString ResolveError;
	if (!ResolveModuleDefinitions(Document, ResolvedDefinitions, ResolveError))
	{
		AppendModuleHotUpdateDiagnostic(FString::Printf(
			TEXT("模块定义解析失败：%s"), *ResolveError));
		return;
	}

	bool bChanged = ResolvedDefinitions.Num() != AppliedModuleDefinitions.Num();
	if (!bChanged)
	{
		for (int32 Index = 0; Index < ResolvedDefinitions.Num(); ++Index)
		{
			const FCirrovaResolvedModuleDefinition& Next = ResolvedDefinitions[Index];
			const FCirrovaResolvedModuleDefinition& Applied = AppliedModuleDefinitions[Index];
			if (Next.TypeId != Applied.TypeId
				|| Next.ContentSignature != Applied.ContentSignature)
			{
				bChanged = true;
				break;
			}
		}
	}
	if (!bChanged) { return; }

	FString SubmitError;
	if (!CommitModuleGraphAndDerivedState(Document, ResolvedDefinitions, SubmitError))
	{
		AppendModuleHotUpdateDiagnostic(FString::Printf(
			TEXT("模块定义热更新编译发布失败：%s"), *SubmitError));
		return;
	}
	ClearModuleHotUpdateDiagnostics();
}

bool UCirrovaVehicleComponent::TryLoadModuleGraphJson(const FString& Json, FString& OutError)
{
	if (!CanSubmitModuleEdit(OutError)) { return false; }
	FCirrovaModuleGraphDocument Document;
	const CirrovaModuleGraph::FCirrovaModuleValidationResolver Resolver =
		FCirrovaModuleCatalog::Get().MakeValidationResolver();
	return FCirrovaModuleGraphDocument::FromJson(Json, Document, OutError, &Resolver) && TrySetModuleGraph(Document, OutError);
}

bool UCirrovaVehicleComponent::TrySaveModuleGraphJson(FString& OutJson, FString& OutError) const
{
	if (!IsInGameThread() || !AcceptedModuleGraph.IsSet())
	{
		OutError = TEXT("只能在游戏线程保存最近接受的显式模块图；当前没有已接受的模块图。");
		return false;
	}
	const CirrovaModuleGraph::FCirrovaModuleValidationResolver Resolver =
		FCirrovaModuleCatalog::Get().MakeValidationResolver();
	return AcceptedModuleGraph->ToJson(OutJson, OutError, &Resolver);
}

bool UCirrovaVehicleComponent::GetModuleExecutionMode(
	const int64 StableId,
	uint32& OutModeId,
	uint32& OutClassMask
) const
{
	if (!IsInGameThread() || !ModuleAssembly) { return false; }
	return ModuleAssembly->GetResolvedMode(StableId, OutModeId, OutClassMask);
}

float UCirrovaVehicleComponent::GetEngineRPM() const
{
	return FMath::IsFinite(EngineOmega)
		? EngineOmega * 60.0f / static_cast<float>(2.0 * PI)
		: 0.0f;
}

float UCirrovaVehicleComponent::GetEngineMaxRPM() const
{
	if (bUseMotor)
	{
		if (!FMath::IsFinite(MotorMaxRPM) || MotorMaxRPM <= 0.0f) { return 0.0f; }
		return MotorMaxRPM;
	}
	if (!FMath::IsFinite(EngineMaxAngularVelocity) || EngineMaxAngularVelocity <= 0.0f) { return 0.0f; }
	return EngineMaxAngularVelocity * 60.0f / static_cast<float>(2.0 * PI);
}

float UCirrovaVehicleComponent::GetVehicleSpeedKmh() const
{
	if (!ChassisPrimitive.IsValid()) { return 0.0f; }
	const float SpeedCmPerSec = ChassisPrimitive->GetComponentVelocity().Size();
	if (!FMath::IsFinite(SpeedCmPerSec) || SpeedCmPerSec < 0.0f) { return 0.0f; }
	return SpeedCmPerSec * 0.036f;
}

int32 UCirrovaVehicleComponent::GetCurrentGear() const
{
	return bHasReceivedOutput ? CurrentGearState : GearInput;
}

bool UCirrovaVehicleComponent::IsReversing() const { return GetCurrentGear() < 0; }

bool UCirrovaVehicleComponent::IsLocallyControlled() const
{
	const AActor* Owner = GetOwner();
	if (!IsValid(Owner)) { return false; }
	// 1) SimulatedProxy 恒为非本地，覆盖显式声明。
	if (Owner->GetLocalRole() == ROLE_SimulatedProxy) { return false; }
	// 2) 显式声明覆盖。
	if (bHasLocallyControlledOverride) { return bLocallyControlledOverride; }
	// 3) 网络物理组件判定（Pawn 保留控制器判定）。
	if (const APawn* Pawn = Cast<APawn>(Owner))
	{
		if (Pawn->GetController() != nullptr) { return Pawn->IsLocallyControlled(); }
	}
	if (NetworkPhysicsComponent && (bNetworkPhysicsPredictionActive || ResolveEngineNetworkPredictionEnabled()))
	{
		return NetworkPhysicsComponent->IsLocallyControlled();
	}
	// 4) 预测关闭：普通 Actor 默认本地以兼容单机行为。
	return true;
}

bool UCirrovaVehicleComponent::ComputeDesiredLocalControl() const
{
	const AActor* Owner = GetOwner();
	if (!IsValid(Owner)) { return false; }
	if (Owner->GetLocalRole() == ROLE_SimulatedProxy) { return false; }
	if (bHasLocallyControlledOverride) { return bLocallyControlledOverride; }
	if (const APawn* Pawn = Cast<APawn>(Owner))
	{
		if (Pawn->GetController() != nullptr) { return Pawn->IsLocallyControlled(); }
	}
	if (NetworkPhysicsComponent && ResolveEngineNetworkPredictionEnabled())
	{
		const UWorld* World = GetWorld();
		if (World && World->IsNetMode(NM_DedicatedServer)) { return false; }
		const ENetRole Role = Owner->GetLocalRole();
		// 非 Pawn 的本地 Actor：Authority（监听服务器/单机）与 AutonomousProxy（本地客户端）。
		return Role == ROLE_Authority || Role == ROLE_AutonomousProxy;
	}
	return true;
}

bool UCirrovaVehicleComponent::ResolveEngineNetworkPredictionEnabled() const
{
	return bEnableNetworkPhysicsPrediction
		&& FCirrovaPhysicsAdapter::IsNetworkPhysicsPredictionEnabled();
}

void UCirrovaVehicleComponent::EnsureNetworkBridge()
{
	if (!NetworkBridge.IsValid())
	{
		NetworkBridge = MakeShared<FCirrovaNetworkBridge>();
	}
	RegisterCirrovaNetworkBridge(this, NetworkBridge);
}

void UCirrovaVehicleComponent::ClearNetworkBridgeState()
{
	if (!NetworkBridge.IsValid()) { return; }
	FScopeLock Lock(&NetworkBridge->Lock);
	NetworkBridge->LatestLocalInput.ResetToNeutral();
	NetworkBridge->bHasLatestLocalInput = false;
	NetworkBridge->AppliedNetworkInput.ResetToNeutral();
	NetworkBridge->bHasAppliedNetworkInput = false;
	NetworkBridge->CurrentState = FCirrovaNetworkState{};
	NetworkBridge->bHasCurrentState = false;
	NetworkBridge->CurrentSimTime = 0.0f;
	NetworkBridge->bHasCurrentChassisPose = false;
	NetworkBridge->AppliedNetworkState = FCirrovaNetworkState{};
	NetworkBridge->bHasAppliedNetworkState = false;
	NetworkBridge->PendingRestoreSnapshot = FCirrovaStateSnapshot{};
	NetworkBridge->bHasPendingRestoreSnapshot = false;
	NetworkBridge->bResimming.store(false);
}

void UCirrovaVehicleComponent::UpdateLocalControlRelay()
{
	const bool bDesiredLocal = ComputeDesiredLocalControl();
	if (NetworkBridge.IsValid())
	{
		NetworkBridge->bLocallyControlled.store(bDesiredLocal);
	}
	if (!NetworkPhysicsComponent || !ResolveEngineNetworkPredictionEnabled()) { return; }
	bool bCanRelay = false;
	if (const AActor* Owner = GetOwner())
	{
		const ENetRole Role = Owner->GetLocalRole();
		UWorld* World = GetWorld();
		const bool bDedicatedServer = World && World->IsNetMode(NM_DedicatedServer);
		bCanRelay = Role != ROLE_SimulatedProxy && !bDedicatedServer;
	}
	NetworkPhysicsComponent->SetIsRelayingLocalInputs(bCanRelay && bDesiredLocal);
}

void UCirrovaVehicleComponent::InitializeNetworkPhysics()
{
	if (bEndedPlay || !GetOwner() || GetOwner()->HasAnyFlags(RF_ClassDefaultObject)) { return; }
	EnsureNetworkBridge();
	if (!ResolveEngineNetworkPredictionEnabled())
	{
		bNetworkPhysicsPredictionActive = false;
		return;
	}

	if (!NetworkPhysicsComponent)
	{
		if (UNetworkPhysicsComponent* Existing = GetOwner()->FindComponentByClass<UNetworkPhysicsComponent>())
		{
			NetworkPhysicsComponent = Existing;
			bOwnsNetworkPhysicsComponent = false;
		}
	}
	if (!NetworkPhysicsComponent)
	{
		UNetworkPhysicsComponent* Created = NewObject<UNetworkPhysicsComponent>(
			GetOwner(),
			TEXT("CirrovaNetworkPhysics")
		);
		if (!Created)
		{
			if (!bNetworkCreationWarned)
			{
				bNetworkCreationWarned = true;
				UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：无法创建 UNetworkPhysicsComponent，退回本机路径。"));
			}
			bNetworkPhysicsPredictionActive = false;
			return;
		}
		Created->SetNetAddressable();
		Created->SetIsReplicated(true);
		GetOwner()->AddInstanceComponent(Created);
		Created->RegisterComponent();
		NetworkPhysicsComponent = Created;
		bOwnsNetworkPhysicsComponent = true;
	}

	UpdateLocalControlRelay();
	bNetworkPhysicsPredictionActive = NetworkPhysicsComponent != nullptr;
	if (!bNetworkInitLogged)
	{
		bNetworkInitLogged = true;
		UE_LOG(
			LogCirrova,
			Log,
			TEXT("Cirrova 载具组件：Network Physics 预测已启用（%s，本地控制=%s）。"),
			bOwnsNetworkPhysicsComponent ? TEXT("新建组件") : TEXT("复用组件"),
			IsLocallyControlled() ? TEXT("是") : TEXT("否")
		);
	}
}

void UCirrovaVehicleComponent::ShutdownNetworkPhysics(const bool bDestroyOwnedComponent)
{
	if (NetworkPhysicsComponent && bNetworkDataHistoryCreated)
	{
		NetworkPhysicsComponent->RemoveDataHistory();
		bNetworkDataHistoryCreated = false;
	}
	if (bDestroyOwnedComponent && bOwnsNetworkPhysicsComponent && NetworkPhysicsComponent)
	{
		NetworkPhysicsComponent->UnregisterComponent();
		NetworkPhysicsComponent->DestroyComponent();
	}
	NetworkPhysicsComponent = nullptr;
	bOwnsNetworkPhysicsComponent = false;
	bNetworkPhysicsPredictionActive = false;
	bNetworkInitLogged = false;
	UnregisterCirrovaNetworkBridge(this);
	NetworkBridge.Reset();
}

bool UCirrovaVehicleComponent::TrySaveStateSnapshot(FCirrovaStateSnapshot& OutSnapshot) const
{
	if (!NetworkBridge.IsValid()) { return false; }
	FScopeLock Lock(&NetworkBridge->Lock);
	if (!NetworkBridge->bHasCurrentState) { return false; }
	OutSnapshot = FCirrovaStateSnapshot{};
	OutSnapshot.ProtocolVersion = NetworkBridge->CurrentState.ProtocolVersion;
	OutSnapshot.LayoutHash = NetworkBridge->CurrentState.LayoutHash;
	OutSnapshot.SimTime = NetworkBridge->CurrentSimTime;
	OutSnapshot.Records = NetworkBridge->CurrentState.Records;
	if (NetworkBridge->bHasCurrentChassisPose)
	{
		OutSnapshot.bHasChassisPose = true;
		OutSnapshot.ChassisLocationCm = NetworkBridge->CurrentChassisLocationCm;
		OutSnapshot.ChassisRotation = NetworkBridge->CurrentChassisRotation;
		OutSnapshot.LinearVelocityCmPerSec = NetworkBridge->CurrentChassisLinearVelocityCmPerSec;
		OutSnapshot.AngularVelocityRadPerSec = NetworkBridge->CurrentChassisAngularVelocityRadPerSec;
	}
	return true;
}

bool UCirrovaVehicleComponent::TryRestoreStateSnapshot(
	const FCirrovaStateSnapshot& InSnapshot,
	FString* OutError
)
{
	auto Fail = [OutError](const FString& Reason)
	{
		if (OutError) { *OutError = Reason; }
		return false;
	};
	if (InSnapshot.ProtocolVersion != FCirrovaNetworkLimits::ProtocolVersion)
	{
		return Fail(TEXT("快照协议版本不匹配。"));
	}
	if (!FMath::IsFinite(InSnapshot.SimTime))
	{
		return Fail(TEXT("快照时间非有限。"));
	}
	if (InSnapshot.Records.Num() > static_cast<int32>(FCirrovaNetworkLimits::MaxUnits))
	{
		return Fail(TEXT("快照状态记录数量超限。"));
	}
	for (int32 Index = 0; Index < InSnapshot.Records.Num(); ++Index)
	{
		const FCirrovaNetworkStateRecord& Record = InSnapshot.Records[Index];
		if (Record.FieldCount > FCirrovaNetworkLimits::MaxValuesPerUnit)
		{
			return Fail(TEXT("快照状态记录字段数量超限。"));
		}
		for (int32 ValueIndex = 0; ValueIndex < Record.FieldCount; ++ValueIndex)
		{
			if (!FMath::IsFinite(Record.Values[ValueIndex]))
			{
				return Fail(TEXT("快照包含非有限值。"));
			}
		}
		if (Index > 0 && Record.KeyHash <= InSnapshot.Records[Index - 1].KeyHash)
		{
			return Fail(TEXT("快照记录键未严格升序或重复。"));
		}
	}
	const auto IsFiniteVec = [](const FVector& Value)
	{
		return FMath::IsFinite(Value.X) && FMath::IsFinite(Value.Y) && FMath::IsFinite(Value.Z);
	};
	if (InSnapshot.bHasChassisPose)
	{
		const FQuat& Rotation = InSnapshot.ChassisRotation;
		const bool bRotationFinite = FMath::IsFinite(Rotation.X) && FMath::IsFinite(Rotation.Y)
			&& FMath::IsFinite(Rotation.Z) && FMath::IsFinite(Rotation.W);
		if (!IsFiniteVec(InSnapshot.ChassisLocationCm)
			|| !IsFiniteVec(InSnapshot.LinearVelocityCmPerSec)
			|| !IsFiniteVec(InSnapshot.AngularVelocityRadPerSec)
			|| !bRotationFinite
			|| Rotation.SizeSquared() <= 1.0e-12f)
		{
			return Fail(TEXT("快照底盘位姿包含非有限值或无效旋转。"));
		}
	}
	if (!NetworkBridge.IsValid())
	{
		return Fail(TEXT("载具网络桥尚未初始化。"));
	}
	{
		FScopeLock Lock(&NetworkBridge->Lock);
		NetworkBridge->PendingRestoreSnapshot = InSnapshot;
		NetworkBridge->bHasPendingRestoreSnapshot = true;
		NetworkBridge->PendingStateApplyRevision.fetch_add(1);
	}
	if (OutError) { OutError->Reset(); }
	return true;
}

void UCirrovaVehicleComponent::SetLocallyControlled(const bool bInLocallyControlled)
{
	if (const AActor* Owner = GetOwner())
	{
		if (Owner->GetLocalRole() == ROLE_SimulatedProxy)
		{
			if (!bWarnedLocallyControlledOverride)
			{
				bWarnedLocallyControlledOverride = true;
				UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：SimulatedProxy 不能声明本地控制，已忽略。"));
			}
			return;
		}
	}
	bHasLocallyControlledOverride = true;
	bLocallyControlledOverride = bInLocallyControlled;
	UpdateLocalControlRelay();
}

void UCirrovaVehicleComponent::ClearLocallyControlledOverride()
{
	bHasLocallyControlledOverride = false;
	bLocallyControlledOverride = false;
	UpdateLocalControlRelay();
}

void UCirrovaVehicleComponent::SetControlEnabled(const FName Name, const bool bEnabled)
{
	if (Name.IsNone()) { return; }
	if (bEnabled) { DisabledControls.Remove(Name); }
	else { DisabledControls.Add(Name); }
}

bool UCirrovaVehicleComponent::IsControlEnabled(const FName Name) const
{
	if (Name.IsNone()) { return false; }
	return !DisabledControls.Contains(Name);
}

void UCirrovaVehicleComponent::SetEngineEnabled(const bool bEnabled)
{
	SetControlEnabled(CirrovaInput::EngineEnabled(), bEnabled);
}

void UCirrovaVehicleComponent::SetGravityOverride(const FVector& GravityMps2)
{
	if (!FMath::IsFinite(GravityMps2.X) || !FMath::IsFinite(GravityMps2.Y)
		|| !FMath::IsFinite(GravityMps2.Z) || GravityMps2.Size() > 10000.0)
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：重力覆盖向量无效或幅度超限，已忽略。"));
		return;
	}
	bHasRuntimeGravityOverride = true;
	RuntimeGravityOverrideMps2 = GravityMps2;
}

void UCirrovaVehicleComponent::ClearGravityOverride()
{
	bHasRuntimeGravityOverride = false;
}

FVector UCirrovaVehicleComponent::GetGravityOverride() const
{
	return bHasRuntimeGravityOverride ? RuntimeGravityOverrideMps2 : GravityOverrideMps2;
}

bool UCirrovaVehicleComponent::HasGravityOverride() const
{
	return bHasRuntimeGravityOverride || bOverrideGravity;
}

void UCirrovaVehicleComponent::SetFrictionCombinePolicy(
	TSharedPtr<const CirrovaEngine::ICirrovaFrictionCombinePolicy> InPolicy
)
{
	if (!IsInGameThread()) { return; }
	FrictionCombinePolicyObject = MoveTemp(InPolicy);
}

TSharedPtr<const CirrovaEngine::ICirrovaFrictionCombinePolicy> UCirrovaVehicleComponent::GetFrictionCombinePolicy() const
{
	return FrictionCombinePolicyObject;
}

void UCirrovaVehicleComponent::SetTireMaxImpulsePolicy(
	TSharedPtr<const CirrovaEngine::ICirrovaTireMaxImpulsePolicy> InPolicy
)
{
	if (!IsInGameThread()) { return; }
	TireMaxImpulsePolicyObject = MoveTemp(InPolicy);
}

TSharedPtr<const CirrovaEngine::ICirrovaTireMaxImpulsePolicy> UCirrovaVehicleComponent::GetTireMaxImpulsePolicy() const
{
	return TireMaxImpulsePolicyObject;
}

void UCirrovaVehicleComponent::AddStepHook(TSharedPtr<ICirrovaVehicleStepHook> Hook)
{
	if (!IsInGameThread() || !Hook.IsValid()) { return; }
	StepHooks.Add(MoveTemp(Hook));
}

void UCirrovaVehicleComponent::RemoveStepHook(TSharedPtr<ICirrovaVehicleStepHook> Hook)
{
	if (!IsInGameThread() || !Hook.IsValid()) { return; }
	const ICirrovaVehicleStepHook* Target = Hook.Get();
	for (int32 Index = StepHooks.Num() - 1; Index >= 0; --Index)
	{
		if (StepHooks[Index].Get() == Target)
		{
			StepHooks.RemoveAt(Index);
		}
	}
}

void UCirrovaVehicleComponent::ClearStepHooks()
{
	if (!IsInGameThread()) { return; }
	StepHooks.Reset();
}

void UCirrovaVehicleComponent::SetTrackRatios(const float Left, const float Right)
{
	bHasExplicitTrackRatios = true;
	ExplicitLeftTrackRatio = FMath::IsFinite(Left) ? FMath::Clamp(Left, -1.0f, 1.0f) : 1.0f;
	ExplicitRightTrackRatio = FMath::IsFinite(Right) ? FMath::Clamp(Right, -1.0f, 1.0f) : 1.0f;
	if (ChassisPrimitive.IsValid()) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::ClearTrackRatios()
{
	bHasExplicitTrackRatios = false;
	ExplicitLeftTrackRatio = 1.0f;
	ExplicitRightTrackRatio = 1.0f;
}

FCirrovaVehicleTelemetry UCirrovaVehicleComponent::GetVehicleTelemetry() const
{
	FCirrovaVehicleTelemetry Telemetry;
	if (!ChassisPrimitive.IsValid() || !ModuleAssembly.IsValid()) { return Telemetry; }

	Telemetry.bValid = true;
	Telemetry.SpeedKmh = GetVehicleSpeedKmh();
	Telemetry.SpeedMph = Telemetry.SpeedKmh * 0.621371f;
	Telemetry.Gear = GetCurrentGear();
	Telemetry.bReversing = Telemetry.Gear < 0;
	Telemetry.EngineRPM = FMath::IsFinite(EngineOmega)
		? FMath::Abs(EngineOmega) * 60.0f / static_cast<float>(2.0 * PI)
		: 0.0f;
	Telemetry.EngineMaxRPM = GetEngineMaxRPM();
	Telemetry.EngineRPMRatio = Telemetry.EngineMaxRPM > KINDA_SMALL_NUMBER
		? FMath::Clamp(Telemetry.EngineRPM / Telemetry.EngineMaxRPM, 0.0f, 1.0f)
		: 0.0f;
	Telemetry.EngineTorque = LastEngineTorqueNm;
	Telemetry.ClutchEngagement = LastClutchEngagement;
	Telemetry.TCSModulation = LastTCSModulation;
	Telemetry.WheelCount = WheelStates.Num();
	Telemetry.bLocallyControlled = IsLocallyControlled();
	Telemetry.CurrentModuleRevision = AppliedModuleRevision;
	Telemetry.bGrounded = bWasGrounded;

	int32 SlippingCount = 0;
	for (const FCirrovaWheelState& Wheel : WheelStates)
	{
		if (Wheel.bInContact && Wheel.bWheelSlip) { ++SlippingCount; }
	}
	Telemetry.SlippingWheelCount = SlippingCount;
	Telemetry.bWheelSlip = SlippingCount > 0;
	Telemetry.EffectiveGravityMps2 = LastEffectiveGravityMps2;
	Telemetry.EffectiveWorldUp = LastEffectiveWorldUp;
	Telemetry.bStabilityConstraintActive = bLastStabilityConstraintActive;
	Telemetry.bPitchRollLimitActive = bLastPitchRollLimitActive;
	Telemetry.ShiftPhase = LastShiftPhase;
	Telemetry.ClutchReleaseTimer = LastClutchReleaseTimer;
	Telemetry.LatencyTimer = LastLatencyTimer;
	Telemetry.WheelSpeedAtClutchRPM = LastWheelSpeedAtClutchRPM;
	Telemetry.bShiftBlockedBySlip = bLastShiftBlockedBySlip;
	Telemetry.TirePolicyRejectedCount = LastTirePolicyRejectedCount;
	Telemetry.FullProbeCount = LastFullProbeCount;
	Telemetry.PredictionCount = LastPredictionCount;
	Telemetry.SkippedNoContactCount = LastSkippedNoContactCount;
	Telemetry.PredictionInvalidatedCount = LastPredictionInvalidatedCount;
	Telemetry.CylinderProbeFallbackCount = LastCylinderProbeFallbackCount;
	Telemetry.bCylinderProbeApproximate = bLastCylinderProbeApproximate;
	Telemetry.bNativeSuspensionDisabledByForcePoint = bLastNativeSuspensionDisabledByForcePoint;
	Telemetry.bUseImplicitIslandSolve = bLastUseImplicitIslandSolve;
	Telemetry.StepHookCount = LastStepHookCount;
	Telemetry.PersistentStateRestoredCount = LastPersistentStateRestoredCount;
	Telemetry.PersistentStateRejectedCount = LastPersistentStateRejectedCount;
	Telemetry.bLeanAssistEnabled = bLastLeanAssistEnabled;
	Telemetry.bLeanAssistActive = bLastLeanAssistActive;
	Telemetry.LeanTargetAngleDeg = LastLeanTargetAngleDeg;
	Telemetry.LeanCurrentAngleDeg = LastLeanCurrentAngleDeg;
	Telemetry.LeanAssistTorqueNm = LastLeanAssistTorqueNm;
	Telemetry.bLeanSteeringLimited = bLastLeanSteeringLimited;
	Telemetry.LeanIntegralRadS = LastLeanIntegralRadS;
	Telemetry.LeanTargetWorld = LastLeanTargetWorld;
	Telemetry.LeanAssistLinearImpulseNs = LastLeanAssistLinearImpulseNs;
	Telemetry.bLeanAssistLinearCompensated = bLastLeanAssistLinearCompensated;
	Telemetry.bTrackedVehicle = bLastTrackedVehicle;
	Telemetry.LeftTrackOmega = LastLeftTrackOmega;
	Telemetry.RightTrackOmega = LastRightTrackOmega;
	Telemetry.Tracks = LastTrackTelemetry;
	return Telemetry;
}

FString UCirrovaVehicleComponent::GetWheelDebugText(int32 WheelIndex) const
{
	if (!WheelStates.IsValidIndex(WheelIndex)) { return TEXT("无效车轮索引"); }

	const FCirrovaWheelState& State = WheelStates[WheelIndex];
	const TCHAR* ContactText = State.bInContact ? TEXT("接地") : TEXT("离地");
	const TCHAR* CouplingText = bDebugTireConstraintCoupling
		? (State.bTireConstraintApplied ? TEXT("约束/启用") : TEXT("约束/本步未启用"))
		: TEXT("外力回退");
	const TCHAR* SuspensionText = State.bNativeSuspensionActive
		? (State.bUsingConstraintLength ? TEXT("原生约束/约束长度") : TEXT("原生约束/射线长度"))
		: TEXT("弹簧力");
	const TCHAR* ClampText = State.bCompressionVelocityClamped ? TEXT("  [钳制]") : TEXT("");
	const TCHAR* LockText = State.bWheelLocked ? TEXT("锁止") : TEXT("未锁止");

	FString Result = FString::Printf(
		TEXT("轮 %d %s  耦合:%s  悬挂:%s  制动:%s ABS %.2f 容量 %.0f N·m\n")
		TEXT("弹簧 %.3f m  约束 %.3f m  压缩 %.3f m  压缩速度 %.2f m/s%s\n")
		TEXT("法向载荷 %.0f N  悬挂力 %.0f N  防倾 %.0f N  摩擦椭圆 有效 %.0f/%.0f N（静 %.0f/%.0f，动 %.0f/%.0f）\n")
		TEXT("地面摩擦 %.2f/%.2f  滑移率 %.3f  侧偏角 %.1f°（松弛 %.1f°） 轮面 %.2f m/s  惯量 %.2f kg·m²\n")
		TEXT("轮胎力 纵 %.0f N 侧 %.0f N  力矩 %.0f N·m  滚动 %.0f N\n")
		TEXT("摩擦利用 %.2f  冲量 纵 %.2f / 侧 %.2f N·s（窗口 %.1f ms）"),
		WheelIndex,
		ContactText,
		CouplingText,
		SuspensionText,
		LockText,
		State.ABSModulation,
		State.BrakeTorqueCapacity,
		State.SuspensionLength,
		State.SuspensionConstraintLength,
		State.Compression,
		State.CompressionVelocity,
		ClampText,
		State.NormalLoad,
		State.SuspensionForce,
		State.AntiRollForce,
		State.FrictionForceLimit,
		State.LateralForceLimit,
		State.StaticFrictionForceLimit,
		State.StaticLateralForceLimit,
		State.KineticFrictionForceLimit,
		State.KineticLateralForceLimit,
		State.GroundFriction,
		State.GroundStaticFriction,
		State.SlipRatio,
		State.SlipAngleDegrees,
		State.RelaxedSlipAngleDegrees,
		State.SurfaceSpeed,
		State.EffectiveInertia,
		State.TireLongitudinalForce,
		State.TireLateralForce,
		State.WheelTorque,
		State.RollingResistance,
		State.FrictionUtilization,
		State.LongitudinalImpulse,
		State.LateralImpulse,
		State.ImpulseWindow * 1000.0f
	);
	if (State.bPredictedContact)
	{
		Result += TEXT("\n[LOD 预测接触]");
	}
	if (State.bCylinderProbeApproximate)
	{
		Result += TEXT("\n[圆柱探针降级近似]");
	}
	if (State.bNativeSuspensionDisabledByForcePoint)
	{
		Result += TEXT("\n[FixedBodyPoint 禁用原生悬挂]");
	}
	Result += FString::Printf(
		TEXT("\n有效质量 %.1f kg  基础 k %.0f N/m  c %.0f N·s/m  支撑点 (%.1f, %.1f, %.1f)"),
		State.EffectiveMassKg,
		State.SpringStiffnessNPerM,
		State.SpringDampingNsPerM,
		State.SuspensionForcePointWorld.X,
		State.SuspensionForcePointWorld.Y,
		State.SuspensionForcePointWorld.Z
	);
	return Result;
}

FString UCirrovaVehicleComponent::GetDebugDiagnosticsString() const
{
#if UE_BUILD_SHIPPING
	return FString();
#else
	FString Out;
	Out += FString::Printf(
		TEXT("RPM %.0f  Gear %d  Phase %d  Clutch %.2f  TCS %.2f\n"),
		GetEngineRPM(),
		GetCurrentGear(),
		LastShiftPhase,
		LastClutchEngagement,
		LastTCSModulation
	);
	Out += FString::Printf(
		TEXT("重力 (%.2f, %.2f, %.2f)  WorldUp (%.2f, %.2f, %.2f)\n"),
		LastEffectiveGravityMps2.X, LastEffectiveGravityMps2.Y, LastEffectiveGravityMps2.Z,
		LastEffectiveWorldUp.X, LastEffectiveWorldUp.Y, LastEffectiveWorldUp.Z
	);
	Out += FString::Printf(
		TEXT("倾角 目标 %.1f° 当前 %.1f° 辅助 %.0f N·m 限转向 %s 线性补偿 %s (%.1f, %.1f, %.1f) N·s\n"),
		LastLeanTargetAngleDeg,
		LastLeanCurrentAngleDeg,
		LastLeanAssistTorqueNm,
		bLastLeanSteeringLimited ? TEXT("是") : TEXT("否"),
		bLastLeanAssistLinearCompensated ? TEXT("是") : TEXT("否"),
		LastLeanAssistLinearImpulseNs.X,
		LastLeanAssistLinearImpulseNs.Y,
		LastLeanAssistLinearImpulseNs.Z
	);
	Out += FString::Printf(
		TEXT("接触LOD 完整 %d 预测 %d 跳过 %d 失效 %d  圆柱降级 %d  轮胎约束 %s  隐式 %s\n"),
		LastFullProbeCount,
		LastPredictionCount,
		LastSkippedNoContactCount,
		LastPredictionInvalidatedCount,
		LastCylinderProbeFallbackCount,
		bDebugTireConstraintCoupling ? TEXT("约束") : TEXT("回退"),
		bLastUseImplicitIslandSolve ? TEXT("是") : TEXT("否")
	);
	Out += FString::Printf(
		TEXT("稳定性 约束 %s 限位 %s  FixedBodyPoint禁用原生 %s  履带 %s L %.2f R %.2f\n"),
		bLastStabilityConstraintActive ? TEXT("是") : TEXT("否"),
		bLastPitchRollLimitActive ? TEXT("是") : TEXT("否"),
		bLastNativeSuspensionDisabledByForcePoint ? TEXT("是") : TEXT("否"),
		bLastTrackedVehicle ? TEXT("是") : TEXT("否"),
		LastLeftTrackOmega,
		LastRightTrackOmega
	);
	Out += FString::Printf(
		TEXT("持久状态 恢复 %d 拒绝 %d\n"),
		LastPersistentStateRestoredCount,
		LastPersistentStateRejectedCount
	);
	for (int32 Index = 0; Index < WheelStates.Num(); ++Index)
	{
		const FCirrovaWheelState& Wheel = WheelStates[Index];
		Out += FString::Printf(
			TEXT("W%d %s 行程 %.3f/%.3f m F %.0f N 载荷 %.0f N 预测 %s 近似 %s\n"),
			Index,
			Wheel.bInContact ? TEXT("接地") : TEXT("离地"),
			Wheel.SuspensionLength,
			Wheel.MaxLength,
			Wheel.SuspensionForce,
			Wheel.NormalLoad,
			Wheel.bPredictedContact ? TEXT("是") : TEXT("否"),
			Wheel.bCylinderProbeApproximate ? TEXT("是") : TEXT("否")
		);
	}
	return Out;
#endif
}

void UCirrovaVehicleComponent::LogDebugSnapshot() const
{
	UE_LOG(
		LogCirrova,
		Log,
		TEXT("Cirrova 遥测：耦合=%s，子步=%d，求解器步长=%.3f ms，接地=%s，发动机=%.0f RPM。"),
		bDebugTireConstraintCoupling ? TEXT("求解器约束") : TEXT("外力回退"),
		DebugAppliedSubsteps,
		DebugSolverDeltaTime * 1000.0f,
		bWasGrounded ? TEXT("是") : TEXT("否"),
		GetEngineRPM()
	);
	for (int32 Index = 0; Index < WheelStates.Num(); ++Index)
	{
		UE_LOG(LogCirrova, Log, TEXT("%s"), *GetWheelDebugText(Index));
	}
}

float UCirrovaVehicleComponent::GetWheelAngularVelocity(int32 WheelIndex) const
{
	return WheelStates.IsValidIndex(WheelIndex) ? WheelStates[WheelIndex].Omega : 0.0f;
}

bool UCirrovaVehicleComponent::IsGrounded() const { return bWasGrounded; }

void UCirrovaVehicleComponent::ProduceAsyncInput(FCirrovaVehicleAsyncInput& Out, const float DeltaTime)
{
	EnsureInputProducer();

	// 1) 输入生产者产出帧；回放时直接使用已录制的最终帧。
	FCirrovaControlFrame Frame;
	Frame.ResetValues();
	bool bFinalFrame = false;
	if (PlaybackInputProducer)
	{
		PlaybackInputProducer->ProduceInput(DeltaTime, Frame);
		bFinalFrame = Frame.bFinalFrame;
	}
	else if (InputProducer)
	{
		InputProducer->ProduceInput(DeltaTime, Frame);
	}

	if (!bFinalFrame)
	{
		// 行为持续控制请求作为 GT 玩法输入，进入闸门/量化前的控制帧。
		ApplyGameplayControlRequests(Frame);
		// 2) 控制闸门：被禁用的通道以类型中性值覆盖。
		ApplyControlGates(Frame);
		// 3) 量化：控制值量化为离散级（显示/逻辑读 GT 值不受影响）。
		ApplyQuantization(Frame);
		// 4) 手动挡逐挡请求：按确认结果注入一次性升/降挡脉冲。
		ServiceGearRequest(Frame, DeltaTime);
	}

	// 显式履带比优先于输入生产者通道，并同步到命名通道与有效输入。
	if (bHasExplicitTrackRatios)
	{
		Frame.LeftTrackRatio = ExplicitLeftTrackRatio;
		Frame.RightTrackRatio = ExplicitRightTrackRatio;
		Frame.bHasTrackRatios = true;
		Frame.Channels.Add(
			CirrovaInput::LeftTrackRatio(),
			FCirrovaChannelValue::MakeFloat(ExplicitLeftTrackRatio)
		);
		Frame.Channels.Add(
			CirrovaInput::RightTrackRatio(),
			FCirrovaChannelValue::MakeFloat(ExplicitRightTrackRatio)
		);
	}

	// 输入契约标量：内置通道 + 契约条目；缺失或非有限回退默认值，并直连模块图输入源。
	const auto ClampFiniteValue = [](const float Value, const float Min, const float Max) -> float
	{
		return FMath::IsFinite(Value) ? FMath::Clamp(Value, Min, Max) : 0.0f;
	};
	const float EngineRPMValue = GetEngineRPM();
	float SpeedValue = 0.0f;
	if (ChassisPrimitive.IsValid())
	{
		const float SpeedMps = static_cast<float>(ChassisPrimitive->GetPhysicsLinearVelocity().Size() * 0.01);
		SpeedValue = FMath::IsFinite(SpeedMps) ? FMath::Max(SpeedMps, 0.0f) : 0.0f;
	}
	const float GroundedValue = IsGrounded() ? 1.0f : 0.0f;
	float SurfaceSpeedSum = 0.0f;
	int32 SurfaceSpeedCount = 0;
	float MaxAbsSlipRatio = 0.0f;
	float MaxAbsSlipAngle = 0.0f;
	for (const FCirrovaWheelState& Wheel : WheelStates)
	{
		if (FMath::IsFinite(Wheel.SurfaceSpeed))
		{
			SurfaceSpeedSum += Wheel.SurfaceSpeed;
			++SurfaceSpeedCount;
		}
		if (FMath::IsFinite(Wheel.SlipRatio))
		{
			MaxAbsSlipRatio = FMath::Max(MaxAbsSlipRatio, FMath::Abs(Wheel.SlipRatio));
		}
		if (FMath::IsFinite(Wheel.SlipAngleDegrees))
		{
			MaxAbsSlipAngle = FMath::Max(MaxAbsSlipAngle, FMath::Abs(Wheel.SlipAngleDegrees));
		}
	}
	const float WheelSpeedValue = SurfaceSpeedCount > 0
		? SurfaceSpeedSum / static_cast<float>(SurfaceSpeedCount)
		: 0.0f;
	const float SlipRatioValue = FMath::IsFinite(MaxAbsSlipRatio) ? MaxAbsSlipRatio : 0.0f;
	const float SlipAngleValue = FMath::IsFinite(MaxAbsSlipAngle) ? MaxAbsSlipAngle : 0.0f;

	TMap<FName, float> ContractInputScalars;
	ContractInputScalars.Reserve(24 + ActiveInputContract.Num());
	ContractInputScalars.Add(FName(TEXT("Throttle")), ClampFiniteValue(Frame.Throttle, 0.0f, 1.0f));
	ContractInputScalars.Add(FName(TEXT("Steer")), ClampFiniteValue(Frame.Steering, -1.0f, 1.0f));
	ContractInputScalars.Add(FName(TEXT("Brake")), ClampFiniteValue(Frame.Brake, 0.0f, 1.0f));
	ContractInputScalars.Add(FName(TEXT("Handbrake")), ClampFiniteValue(Frame.Handbrake, 0.0f, 1.0f));
	ContractInputScalars.Add(FName(TEXT("Gear")), static_cast<float>(Frame.Gear));
	ContractInputScalars.Add(FName(TEXT("EngineRPM")), EngineRPMValue);
	ContractInputScalars.Add(FName(TEXT("Speed")), SpeedValue);
	ContractInputScalars.Add(FName(TEXT("Grounded")), GroundedValue);
	ContractInputScalars.Add(FName(TEXT("WheelSpeed")), WheelSpeedValue);
	ContractInputScalars.Add(FName(TEXT("SlipRatio")), SlipRatioValue);
	ContractInputScalars.Add(FName(TEXT("SlipAngle")), SlipAngleValue);

	const auto ReadBuiltInFrameScalar = [&](const FName Name, float& OutValue) -> bool
	{
		if (Name == FName(TEXT("Throttle"))) { OutValue = Frame.Throttle; return true; }
		if (Name == FName(TEXT("Steering")) || Name == FName(TEXT("Steer"))) { OutValue = Frame.Steering; return true; }
		if (Name == FName(TEXT("Brake"))) { OutValue = Frame.Brake; return true; }
		if (Name == FName(TEXT("Handbrake"))) { OutValue = Frame.Handbrake; return true; }
		if (Name == FName(TEXT("Clutch"))) { OutValue = Frame.Clutch; return true; }
		if (Name == FName(TEXT("Boost"))) { OutValue = Frame.Boost; return true; }
		if (Name == FName(TEXT("Pitch"))) { OutValue = Frame.Pitch; return true; }
		if (Name == FName(TEXT("Roll"))) { OutValue = Frame.Roll; return true; }
		if (Name == FName(TEXT("Yaw"))) { OutValue = Frame.Yaw; return true; }
		if (Name == FName(TEXT("Gear"))) { OutValue = static_cast<float>(Frame.Gear); return true; }
		if (Name == FName(TEXT("Reverse"))) { OutValue = Frame.bReverseRequest ? 1.0f : 0.0f; return true; }
		if (Name == FName(TEXT("ChangeUp"))) { OutValue = Frame.bChangeUpPressed ? 1.0f : 0.0f; return true; }
		if (Name == FName(TEXT("ChangeDown"))) { OutValue = Frame.bChangeDownPressed ? 1.0f : 0.0f; return true; }
		if (Name == FName(TEXT("TransmissionNeutral"))) { OutValue = Frame.bNeutralReset ? 1.0f : 0.0f; return true; }
		if (Name == FName(TEXT("EngineEnabled"))) { OutValue = Frame.bEngineEnabled ? 1.0f : 0.0f; return true; }
		if (Name == FName(TEXT("LeftTrackRatio"))) { OutValue = Frame.LeftTrackRatio; return true; }
		if (Name == FName(TEXT("RightTrackRatio"))) { OutValue = Frame.RightTrackRatio; return true; }
		if (Name == FName(TEXT("EngineRPM"))) { OutValue = EngineRPMValue; return true; }
		if (Name == FName(TEXT("Speed"))) { OutValue = SpeedValue; return true; }
		if (Name == FName(TEXT("Grounded"))) { OutValue = GroundedValue; return true; }
		if (Name == FName(TEXT("WheelSpeed"))) { OutValue = WheelSpeedValue; return true; }
		if (Name == FName(TEXT("SlipRatio"))) { OutValue = SlipRatioValue; return true; }
		if (Name == FName(TEXT("SlipAngle"))) { OutValue = SlipAngleValue; return true; }
		return false;
	};
	const auto ReadChannelScalar = [&](const FName Name, float& OutValue) -> bool
	{
		if (const FCirrovaChannelValue* Channel = Frame.Channels.Find(Name))
		{
			switch (Channel->Type)
			{
			case ECirrovaChannelType::Bool:
				OutValue = Channel->BoolValue ? 1.0f : 0.0f;
				return true;
			case ECirrovaChannelType::Int:
				OutValue = static_cast<float>(Channel->IntValue);
				return true;
			case ECirrovaChannelType::Float:
				OutValue = Channel->FloatValue;
				return true;
			default:
				return false;
			}
		}
		if (const float* Scalar = ContractInputScalars.Find(Name))
		{
			OutValue = *Scalar;
			return true;
		}
		return ReadBuiltInFrameScalar(Name, OutValue);
	};

	bool bAnyTriggerHigh = false;
	const auto PushTriggerLevel = [&](const FName Name, const float Value)
	{
		if (Name.IsNone() || !FMath::IsFinite(Value)) { return; }
		if (ModuleAssembly) { ModuleAssembly->SetTriggerLevel(Name, Value); }
		bAnyTriggerHigh |= Value > 0.5f;
	};
	for (const FCirrovaInputContractEntry& Entry : ActiveInputContract)
	{
		if (Entry.Name.IsNone()) { continue; }
		if (Entry.Type == ECirrovaInputContractValueType::Vector2D
			|| Entry.Type == ECirrovaInputContractValueType::Vector3D)
		{
			continue;
		}
		const float DefaultValue = FMath::IsFinite(Entry.DefaultScalar) ? Entry.DefaultScalar : 0.0f;
		float Value = DefaultValue;
		bool bResolved = ReadBuiltInFrameScalar(Entry.Name, Value);
		if (!bResolved)
		{
			if (const FCirrovaChannelValue* Channel = Frame.Channels.Find(Entry.Name))
			{
				switch (Channel->Type)
				{
				case ECirrovaChannelType::Bool:
					Value = Channel->BoolValue ? 1.0f : 0.0f;
					bResolved = true;
					break;
				case ECirrovaChannelType::Int:
					Value = static_cast<float>(Channel->IntValue);
					bResolved = true;
					break;
				case ECirrovaChannelType::Float:
					Value = Channel->FloatValue;
					bResolved = true;
					break;
				default:
					break;
				}
			}
		}
		if (!bResolved || !FMath::IsFinite(Value)) { Value = DefaultValue; }
		ContractInputScalars.Add(Entry.Name, Value);
		PushTriggerLevel(Entry.Name, Value);
		if (Entry.Type == ECirrovaInputContractValueType::Bool)
		{
			Frame.Channels.Add(Entry.Name, FCirrovaChannelValue::MakeBool(Value > 0.5f));
		}
		else if (Entry.Type == ECirrovaInputContractValueType::Int)
		{
			Frame.Channels.Add(Entry.Name, FCirrovaChannelValue::MakeInt(FMath::RoundToInt(Value)));
		}
		else
		{
			Frame.Channels.Add(Entry.Name, FCirrovaChannelValue::MakeFloat(Value));
		}
	}
	if (AcceptedModuleGraph.IsSet())
	{
		for (const FCirrovaGraphSource& Source : AcceptedModuleGraph->Sources)
		{
			if (Source.Channel.IsNone()) { continue; }
			const FCirrovaChannelValue* Channel = Frame.Channels.Find(Source.Channel);
			if (!Channel) { continue; }
			float Value = 0.0f;
			switch (Channel->Type)
			{
			case ECirrovaChannelType::Bool:
				Value = Channel->BoolValue ? 1.0f : 0.0f;
				break;
			case ECirrovaChannelType::Int:
				Value = static_cast<float>(Channel->IntValue);
				break;
			case ECirrovaChannelType::Float:
				Value = Channel->FloatValue;
				break;
			default:
				continue;
			}
			if (FMath::IsFinite(Value)) { PushTriggerLevel(Source.Channel, Value); }
		}
	}
	if (bAnyTriggerHigh && ChassisPrimitive.IsValid()) { ChassisPrimitive->WakeRigidBody(); }

	// 录制最终控制帧（已闸门/平滑/量化）。
	if (bRecordingInput && !PlaybackInputProducer)
	{
		FCirrovaControlFrame RecordedFrame = Frame;
		RecordedFrame.bFinalFrame = true;
		RecordedFrames.Add(MoveTemp(RecordedFrame));
	}

	// 5) 组装异步输入快照。
	Out.Throttle = Frame.Throttle;
	Out.PowerSourceThrottles.Reset();
	if (const FCirrovaVehicleRuntime* VehicleRuntime = Out.Runtime)
	{
		if (VehicleRuntime->PowerSources.Num() > 0)
		{
			const float GlobalThrottle = ClampFiniteValue(Out.Throttle, 0.0f, 1.0f);
			Out.PowerSourceThrottles.SetNum(VehicleRuntime->PowerSources.Num());
			for (int32 SourceIndex = 0; SourceIndex < VehicleRuntime->PowerSources.Num(); ++SourceIndex)
			{
				const FCirrovaPowerSourceRuntime& Source = VehicleRuntime->PowerSources[SourceIndex];
				float Value = GlobalThrottle;
				if (!Source.ThrottleChannel.IsNone()
					&& Source.ThrottleChannel != CirrovaInput::Throttle())
				{
					Value = 0.0f;
					if (const FCirrovaChannelValue* Channel = Frame.Channels.Find(Source.ThrottleChannel))
					{
						switch (Channel->Type)
						{
						case ECirrovaChannelType::Bool:
							Value = Channel->BoolValue ? 1.0f : 0.0f;
							break;
						case ECirrovaChannelType::Int:
							Value = static_cast<float>(Channel->IntValue);
							break;
						case ECirrovaChannelType::Float:
							Value = Channel->FloatValue;
							break;
						default:
							Value = 0.0f;
							break;
						}
					}
					else if (const float* Scalar = ContractInputScalars.Find(Source.ThrottleChannel))
					{
						Value = *Scalar;
					}
					else
					{
						ReadBuiltInFrameScalar(Source.ThrottleChannel, Value);
					}
				}
				if (!Source.EnableChannel.IsNone())
				{
					const FCirrovaChannelValue* EnableChannel = Frame.Channels.Find(Source.EnableChannel);
					if (!EnableChannel && Source.EnableChannel == CirrovaInput::EngineEnabled())
					{
						if (!Frame.bEngineEnabled) { Value = 0.0f; }
					}
					else if (EnableChannel)
					{
						bool bEnabled = true;
						switch (EnableChannel->Type)
						{
						case ECirrovaChannelType::Bool:
							bEnabled = EnableChannel->BoolValue;
							break;
						case ECirrovaChannelType::Int:
							bEnabled = static_cast<float>(EnableChannel->IntValue) > 0.5f;
							break;
						case ECirrovaChannelType::Float:
							bEnabled = EnableChannel->FloatValue > 0.5f;
							break;
						default:
							break;
						}
						if (!bEnabled) { Value = 0.0f; }
					}
					else if (const float* EnableScalar = ContractInputScalars.Find(Source.EnableChannel))
					{
						if (!(*EnableScalar > 0.5f)) { Value = 0.0f; }
					}
				}
				Out.PowerSourceThrottles[SourceIndex] = FMath::IsFinite(Value)
					? FMath::Clamp(Value, 0.0f, 1.0f)
					: 0.0f;
				if (!VehicleRuntime->bPerPowerSourceThrottle)
				{
					Out.Throttle = FMath::Max(Out.Throttle, Out.PowerSourceThrottles[SourceIndex]);
				}
			}
		}
	}
	Out.Steering = Frame.Steering;
	Out.Brake = Frame.Brake;
	Out.Handbrake = Frame.Handbrake;
	Out.LeftTrackRatio = FMath::IsFinite(Frame.LeftTrackRatio)
		? FMath::Clamp(Frame.LeftTrackRatio, -1.0f, 1.0f)
		: 1.0f;
	Out.RightTrackRatio = FMath::IsFinite(Frame.RightTrackRatio)
		? FMath::Clamp(Frame.RightTrackRatio, -1.0f, 1.0f)
		: 1.0f;
	Out.bHasTrackRatios = Frame.bHasTrackRatios;
	Out.Clutch = Frame.Clutch;
	Out.Boost = Frame.Boost;
	Out.Pitch = Frame.Pitch;
	Out.Roll = Frame.Roll;
	Out.Yaw = Frame.Yaw;
	if (Frame.Gear != LastProducedGearValue)
	{
		LastProducedGearValue = Frame.Gear;
		++GearInputSerialCounter;
		if (GearInputSerialCounter == 0) { GearInputSerialCounter = 1; }
	}
	Out.Gear = Frame.Gear;
	Out.GearSerial = GearInputSerialCounter;
	Out.bReverseRequest = Frame.bReverseRequest;
	Out.bChangeUp = Frame.bChangeUpPressed;
	Out.bChangeDown = Frame.bChangeDownPressed;
	Out.bNeutralReset = Frame.bNeutralReset;
	Out.bEngineEnabled = Frame.bEngineEnabled && IsControlEnabled(CirrovaInput::EngineEnabled());

	// 持续发送空挡请求脉冲，直到输出确认已回到空挡。
	if (bNeutralResetActive)
	{
		Out.bNeutralReset = true;
		Out.Gear = 0;
	}
	const int32 CurrentInputTimestamp = InputTimestampCounter;
	InputTimestampCounter = InputTimestampCounter >= MAX_int32 ? 1 : InputTimestampCounter + 1;
	Out.InputTimestamp = CurrentInputTimestamp;
	Out.bResetRequested = bResetPending;
	Out.bTeleportRequested = bTeleportPending;
	bResetPending = false;
	bTeleportPending = false;

	UWorld* World = GetWorld();
	const float WorldDilation = World && World->GetWorldSettings()
		? World->GetWorldSettings()->GetEffectiveTimeDilation()
		: 1.0f;
	Out.TimeDilation = FMath::IsFinite(WorldDilation) ? FMath::Clamp(WorldDilation, 0.01f, 100.0f) : 1.0f;
	Out.bLocalControl = IsLocallyControlled();
	Out.bKeepAwake = bKeepVehicleAwake || Frame.bKeepVehicleAwake;

	if (NetworkBridge.IsValid())
	{
		FCirrovaNetworkControlSnapshot Snapshot;
		auto ClampFinite = [](const float Value, const float Min, const float Max)
		{
			return FMath::IsFinite(Value) ? FMath::Clamp(Value, Min, Max) : 0.0f;
		};
		Snapshot.Throttle = ClampFinite(Out.Throttle, 0.0f, 1.0f);
		Snapshot.Steering = ClampFinite(Out.Steering, -1.0f, 1.0f);
		Snapshot.Brake = ClampFinite(Out.Brake, 0.0f, 1.0f);
		Snapshot.Handbrake = ClampFinite(Out.Handbrake, 0.0f, 1.0f);
		Snapshot.Clutch = ClampFinite(Out.Clutch, 0.0f, 1.0f);
		Snapshot.Boost = ClampFinite(Out.Boost, 0.0f, 1.0f);
		Snapshot.Pitch = ClampFinite(Out.Pitch, -1.0f, 1.0f);
		Snapshot.Roll = ClampFinite(Out.Roll, -1.0f, 1.0f);
		Snapshot.Yaw = ClampFinite(Out.Yaw, -1.0f, 1.0f);
		Snapshot.Gear = Out.Gear;
		Snapshot.QuantizationSteps = static_cast<uint32>(FMath::Clamp(InputQuantizationSteps, 0, static_cast<int32>(FCirrovaNetworkLimits::MaxQuantizationSteps)));
		Snapshot.InputTimestamp = Out.InputTimestamp;
		uint32 Flags = 0;
		if (Out.bKeepAwake) { Flags |= CirrovaNetworkControlFlags::KeepAwake; }
		if (Out.bReverseRequest) { Flags |= CirrovaNetworkControlFlags::ReverseRequest; }
		if (Out.bChangeUp) { Flags |= CirrovaNetworkControlFlags::ChangeUp; }
		if (Out.bChangeDown) { Flags |= CirrovaNetworkControlFlags::ChangeDown; }
		if (Out.bNeutralReset) { Flags |= CirrovaNetworkControlFlags::NeutralReset; }
		if (Out.bEngineEnabled) { Flags |= CirrovaNetworkControlFlags::EngineEnabled; }
		Snapshot.Flags = Flags;
		auto BuildChannels = [](const TMap<FName, FCirrovaChannelValue>& Source, TArray<FCirrovaNetworkChannelValue>& OutChannels)
		{
			TArray<TPair<FName, FCirrovaNetworkChannelValue>> Temp;
			Temp.Reserve(Source.Num());
			for (const TPair<FName, FCirrovaChannelValue>& Pair : Source)
			{
				if (Pair.Key.IsNone()) { continue; }
				Temp.Emplace(Pair.Key, CirrovaNetworkChannelValueFromInput(Pair.Key, Pair.Value));
			}
			Temp.Sort([](const TPair<FName, FCirrovaNetworkChannelValue>& A, const TPair<FName, FCirrovaNetworkChannelValue>& B)
			{
				if (A.Value.ChannelId != B.Value.ChannelId) { return A.Value.ChannelId < B.Value.ChannelId; }
				return A.Key.ToString() < B.Key.ToString();
			});
			OutChannels.Reset();
			uint32 LastId = 0;
			bool bHasLast = false;
			for (const TPair<FName, FCirrovaNetworkChannelValue>& Entry : Temp)
			{
				if (bHasLast && Entry.Value.ChannelId == LastId) { continue; }
				if (OutChannels.Num() >= static_cast<int32>(FCirrovaNetworkLimits::MaxChannels)) { break; }
				OutChannels.Add(Entry.Value);
				LastId = Entry.Value.ChannelId;
				bHasLast = true;
			}
		};
		BuildChannels(Frame.Channels, Snapshot.Channels);
		BuildChannels(ControlStates, Snapshot.States);
		{
			FScopeLock Lock(&NetworkBridge->Lock);
			NetworkBridge->LatestLocalInput = MoveTemp(Snapshot);
			NetworkBridge->bHasLatestLocalInput = true;
		}
		NetworkBridge->bLocallyControlled.store(Out.bLocalControl);
	}
	Out.AirDensityKgM3 = FMath::IsFinite(AirDensity) && AirDensity > 0.0f ? AirDensity : 1.225f;
	Out.GravityMps2 = FCirrovaPhysicsAdapter::GetWorldGravityMps2(World);
	const bool bRuntimeOverrideActive = bHasRuntimeGravityOverride
		&& FMath::IsFinite(RuntimeGravityOverrideMps2.X)
		&& FMath::IsFinite(RuntimeGravityOverrideMps2.Y)
		&& FMath::IsFinite(RuntimeGravityOverrideMps2.Z)
		&& RuntimeGravityOverrideMps2.Size() <= 10000.0;
	const bool bConfigOverrideActive = bOverrideGravity
		&& FMath::IsFinite(GravityOverrideMps2.X)
		&& FMath::IsFinite(GravityOverrideMps2.Y)
		&& FMath::IsFinite(GravityOverrideMps2.Z)
		&& GravityOverrideMps2.Size() <= 10000.0;
	Out.bHasGravityOverride = bRuntimeOverrideActive || bConfigOverrideActive;
	Out.GravityOverrideMps2 = bRuntimeOverrideActive
		? RuntimeGravityOverrideMps2
		: (bConfigOverrideActive ? GravityOverrideMps2 : FVector(0.0f, 0.0f, -9.8f));

	// 命名通道与只读状态按名称排序，保证 PT 索引稳定。
	Out.Channels.Reset();
	{
		TArray<FName> Keys;
		Frame.Channels.GetKeys(Keys);
		Keys.Sort([](const FName& A, const FName& B) { return A.ToString() < B.ToString(); });
		for (const FName Key : Keys)
		{
			FCirrovaNamedChannel Channel;
			Channel.Name = Key;
			Channel.Value = Frame.Channels[Key];
			Channel.bState = false;
			Out.Channels.Add(MoveTemp(Channel));
		}
	}
	Out.States.Reset();
	{
		TArray<FName> Keys;
		ControlStates.GetKeys(Keys);
		Keys.Sort([](const FName& A, const FName& B) { return A.ToString() < B.ToString(); });
		for (const FName Key : Keys)
		{
			FCirrovaNamedChannel Channel;
			Channel.Name = Key;
			Channel.Value = ControlStates[Key];
			Channel.bState = true;
			Out.States.Add(MoveTemp(Channel));
		}
	}
	Out.BlockingObjects.Reset();
	Out.UnsupportedGroundObjects.Reset();

	// 模块计划与触发电平快照。
	if (ModuleAssembly)
	{
		ModuleAssembly->Snapshot(Out);
	}
	else
	{
		Out.ModulePlan.Reset();
		Out.TriggerLevels.Reset();
	}

	// 物理根代理（外部覆盖优先；Cluster Union 根使用其物理代理）。
	const UPrimitiveComponent* Chassis = ChassisPrimitive.Get();
	if (!Chassis) { return; }
	if (PhysicsProxyOverride)
	{
		Out.Proxy = PhysicsProxyOverride;
	}
	else if (const UClusterUnionComponent* ClusterUnion = Cast<UClusterUnionComponent>(Chassis))
	{
		Out.Proxy = FCirrovaPhysicsAdapter::GetClusterUnionRootProxy(ClusterUnion);
	}
	else if (const FBodyInstance* BodyInstance = Chassis->GetBodyInstance())
	{
		Out.Proxy = FCirrovaPhysicsAdapter::GetBodyInstancePhysicsProxy(BodyInstance);
	}

	float ExtraExpansionCm = 0.0f;
	if (Out.TimeDilation < 1.0f)
	{
		const float Speed = Chassis->GetComponentVelocity().Size();
		if (FMath::IsFinite(Speed))
		{
			ExtraExpansionCm = FMath::Min(Speed * DeltaTime / Out.TimeDilation, 500.0f);
		}
	}
	GatherWheelCandidates(
		World,
		Chassis,
		GetOwner(),
		ActorsToIgnore,
		WheelTraceChannel.GetValue(),
		WheelStates,
		WheelMountLocations,
		ExtraExpansionCm,
		Out.BlockingObjects,
		Out.UnsupportedGroundObjects
	);
}

void UCirrovaVehicleComponent::InitializeSuspensionConstraints(FCirrovaVehicleRuntime& Runtime)
{
	Runtime.bNativeSuspensionDisabledByForcePoint = false;
	if (!bUseNativeSuspension) { return; }

	// 物理根代理：外部覆盖 > Cluster Union 物理代理 > 单粒子根。
	IPhysicsProxyBase* Proxy = PhysicsProxyOverride;
	FCirrovaPhysicsObjectRef PhysicsObject;
	FVector ChassisCenter = FVector::ZeroVector;
	const UPrimitiveComponent* Chassis = ChassisPrimitive.Get();
	if (!Proxy && Chassis)
	{
		if (const UClusterUnionComponent* ClusterUnion = Cast<UClusterUnionComponent>(Chassis))
		{
			PhysicsObject = FCirrovaPhysicsAdapter::GetClusterUnionRootPhysicsObject(ClusterUnion);
			Proxy = FCirrovaPhysicsAdapter::GetPhysicsObjectProxy(PhysicsObject);
		}
		else if (const FBodyInstance* BodyInstance = Chassis->GetBodyInstance())
		{
			Proxy = FCirrovaPhysicsAdapter::GetBodyInstancePhysicsProxy(BodyInstance);
		}
		ChassisCenter = Chassis->GetComponentLocation();
	}
	if (!Proxy)
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：无法解析底盘物理代理，悬挂回退为弹簧力施加。"));
		return;
	}

	if (!PhysicsObject.IsValid())
	{
		PhysicsObject = FCirrovaPhysicsAdapter::GetPhysicsObjectFromProxy(Proxy);
	}
	if (!PhysicsObject.IsValid())
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：物理对象不可用（代理类型 %d），悬挂回退为弹簧力施加。"), FCirrovaPhysicsAdapter::GetPhysicsProxyType(Proxy));
		return;
	}

	const FCirrovaSolverRef Solver = FCirrovaPhysicsAdapter::GetSolverFromProxy(Proxy);
	if (!Solver.IsValid())
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：求解器不可用，悬挂回退为弹簧力施加。"));
		return;
	}

	float SolverDeltaTime = FCirrovaPhysicsAdapter::GetSolverAsyncDeltaTime(Solver);
	if (SolverDeltaTime <= KINDA_SMALL_NUMBER) { SolverDeltaTime = 1.0f / 60.0f; }
	SolverDeltaTime = FMath::Clamp(SolverDeltaTime, 1.0f / 1000.0f, 0.1f);

	int32 NativeCount = 0;
	const ECirrovaPhysicsLockResult LockResult = FCirrovaPhysicsAdapter::LockPhysicsObjectWrite(
		PhysicsObject,
		[&]()
		{
			for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
			{
				FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
				Wheel.bNativeSuspensionDisabledByForcePoint = false;
				Wheel.SuspensionConstraint = FCirrovaSuspensionConstraintRef();
				Wheel.bUseSuspensionConstraint = false;
				if (Wheel.SuspensionForcePointMode == ECirrovaSuspensionForcePointMode::FixedBodyPoint)
				{
					// 原生悬挂约束无法在固定底盘点施加支撑力：本载具该轮回退显式力路径，避免双计。
					Wheel.SuspensionConstraint = FCirrovaSuspensionConstraintRef();
					Wheel.bUseSuspensionConstraint = false;
					Wheel.bNativeSuspensionDisabledByForcePoint = true;
					Runtime.bNativeSuspensionDisabledByForcePoint = true;
					if (!bWarnedNativeSuspensionForcePoint)
					{
						bWarnedNativeSuspensionForcePoint = true;
						UE_LOG(
							LogCirrova,
							Warning,
							TEXT("Cirrova 载具组件：车轮 %d 使用 FixedBodyPoint 支撑力作用点，原生悬挂约束已禁用并回退显式力路径。"),
							Index
						);
					}
					continue;
				}
				if (Wheel.RestLength <= Wheel.MinLength)
				{
					UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：车轮 %d 的自由长度不大于行程下限，悬挂回退为弹簧力施加。"), Index);
					continue;
				}

				const FVector Axis = Wheel.SuspensionAxis.IsNearlyZero() ? FVector::UpVector : Wheel.SuspensionAxis;
				const FVector WheelRestLocation = Wheel.MountLocation - Axis * (Wheel.RestLength * 100.0f);

				FCirrovaSuspensionConstraintRef Constraint;
				if (!FCirrovaPhysicsAdapter::CreateSuspensionConstraint(PhysicsObject, WheelRestLocation, Constraint))
				{
					UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：车轮 %d 悬挂约束创建失败，回退为弹簧力施加。"), Index);
					continue;
				}

				if (!FCirrovaPhysicsAdapter::IsValidSuspensionConstraint(Constraint))
				{
					UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：车轮 %d 悬挂约束类型无效，回退为弹簧力施加。"), Index);
					continue;
				}
				Wheel.SuspensionConstraint = Constraint;

				const float CompressionTravel = FMath::Max(Wheel.RestLength - Wheel.MinLength, 0.0f) * 100.0f;
				FCirrovaPhysicsAdapter::ConfigureSuspensionConstraint(
					Solver,
					Constraint,
					EvaluateSuspensionStiffness(Wheel, Wheel.Compression),
					SelectSuspensionDamping(Wheel, 0.0f),
					SolverDeltaTime,
					CompressionTravel,
					Axis
				);

				Wheel.bUseSuspensionConstraint = true;
				++NativeCount;
			}
		}
	);
	if (LockResult == ECirrovaPhysicsLockResult::NoScene)
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：无法获取物理场景，悬挂回退为弹簧力施加。"));
		return;
	}
	if (LockResult == ECirrovaPhysicsLockResult::NotReady)
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：物理对象未就绪（或暂不可写），悬挂回退为弹簧力施加。"));
		return;
	}

	UE_LOG(LogCirrova, Log, TEXT("Cirrova 载具组件：原生悬挂约束启用 %d/%d 轮（根中心 %.1f, %.1f, %.1f）。"),
		NativeCount, Runtime.Wheels.Num(), ChassisCenter.X, ChassisCenter.Y, ChassisCenter.Z);
}

void UCirrovaVehicleComponent::ConsumeAsyncOutput(const FCirrovaVehicleOutput& In)
{
	ConsumeAsyncOutputs(nullptr, In, 1.0f);
}

void UCirrovaVehicleComponent::RefreshWheelStatesFromOutput(const FCirrovaVehicleOutput& In)
{
	if (WheelStates.Num() != In.Wheels.Num()) { WheelStates.SetNum(In.Wheels.Num()); }
	if (InterpolatedWheels.Num() != In.Wheels.Num()) { InterpolatedWheels.SetNum(In.Wheels.Num()); }
	if (WheelStableIds.Num() != In.Wheels.Num()) { WheelStableIds.SetNum(In.Wheels.Num()); }

	for (int32 Index = 0; Index < In.Wheels.Num(); ++Index)
	{
		const FCirrovaWheelOutput& Source = In.Wheels[Index];
		FCirrovaWheelState& Target = WheelStates[Index];
		Target.bInContact = Source.bInContact;
		Target.Omega = Source.Omega;
		Target.SurfaceSpeed = Source.SurfaceSpeed;
		Target.EffectiveInertia = Source.EffectiveInertia;
		Target.ConstraintWheelInverseMass = Source.ConstraintWheelInverseMass;
		Target.SuspensionLength = Source.SuspensionLength;
		Target.SuspensionForce = Source.SuspensionForce;
		Target.AntiRollForce = Source.AntiRollForce;
		Target.NormalLoad = Source.NormalLoad;
		Target.Compression = Source.Compression;
		Target.CompressionVelocity = Source.CompressionVelocity;
		Target.bCompressionVelocityClamped = Source.bCompressionVelocityClamped;
		Target.bNativeSuspensionActive = Source.bNativeSuspensionActive;
		Target.bGroundProxyUnsupported = Source.bGroundProxyUnsupported;
		Target.bUsingConstraintLength = Source.bUsingConstraintLength;
		Target.SuspensionConstraintLength = Source.SuspensionConstraintLength;
		Target.TireLongitudinalForce = Source.TireLongitudinalForce;
		Target.TireLateralForce = Source.TireLateralForce;
		Target.WheelTorque = Source.WheelTorque;
		Target.RollingResistance = Source.RollingResistance;
		Target.FrictionForceLimit = Source.FrictionForceLimit;
		Target.LateralForceLimit = Source.LateralForceLimit;
		Target.StaticFrictionForceLimit = Source.StaticFrictionForceLimit;
		Target.StaticLateralForceLimit = Source.StaticLateralForceLimit;
		Target.KineticFrictionForceLimit = Source.KineticFrictionForceLimit;
		Target.KineticLateralForceLimit = Source.KineticLateralForceLimit;
		Target.GroundFriction = Source.GroundFriction;
		Target.GroundStaticFriction = Source.GroundStaticFriction;
		Target.RelaxedSurfaceSpeed = Source.RelaxedSurfaceSpeed;
		Target.FrictionUtilization = Source.FrictionUtilization;
		Target.bTireConstraintApplied = Source.bTireConstraintApplied;
		Target.bTirePolicyApplied = Source.bTirePolicyApplied;
		Target.bPredictedContact = Source.bPredictedContact;
		Target.bWheelLocked = Source.bWheelLocked;
		Target.BrakeTorqueCapacity = Source.BrakeTorqueCapacity;
		Target.ABSModulation = Source.ABSModulation;
		Target.SteeringAngleDegrees = Source.SteeringAngleDegrees;
		Target.LongitudinalImpulse = Source.LongitudinalImpulse;
		Target.LateralImpulse = Source.LateralImpulse;
		Target.ImpulseWindow = Source.ImpulseWindow;
		Target.ContactLongitudinalSpeed = Source.ContactLongitudinalSpeed;
		Target.ContactLateralSpeed = Source.ContactLateralSpeed;
		Target.SlipRatio = Source.SlipRatio;
		Target.SlipAngleDegrees = Source.SlipAngleDegrees;
		Target.RelaxedSlipAngleDegrees = Source.RelaxedSlipAngleDegrees;
		Target.SuspensionAxis = Source.SuspensionAxis;
		Target.ContactPoint = Source.ContactPoint;
		Target.ContactNormal = Source.ContactNormal;
		Target.LongitudinalAxis = Source.LongitudinalAxis;
		Target.LateralAxis = Source.LateralAxis;
		Target.ContactVelocity = Source.ContactVelocity;
		Target.GroundVelocity = Source.GroundVelocity;
		Target.WheelAngleRad = Source.WheelAngleRad;
		Target.WheelUpWorld = Source.WheelUpWorld;
		Target.WheelForwardWorld = Source.WheelForwardWorld;
		Target.WheelSpinAxisWorld = Source.WheelSpinAxisWorld;
		Target.SteeringTargetAngleDegrees = Source.SteeringTargetAngleDegrees;
		Target.bSuspensionBottomedOut = Source.bSuspensionBottomedOut;
		Target.bWheelSlip = Source.bWheelSlip;
		Target.TCSModulation = Source.TCSModulation;
		Target.bAutoHandbrakeActive = Source.bAutoHandbrakeActive;
		Target.bHandbrakeApplied = Source.bHandbrakeApplied;
		Target.bCylinderProbeApproximate = Source.bCylinderProbeApproximate;
		Target.EffectiveMassKg = Source.EffectiveMassKg;
		Target.SpringStiffnessNPerM = Source.SpringStiffnessNPerM;
		Target.SpringDampingNsPerM = Source.SpringDampingNsPerM;
		Target.SuspensionForcePointWorld = Source.SuspensionForcePointWorld;
		Target.bNativeSuspensionDisabledByForcePoint = Source.bNativeSuspensionDisabledByForcePoint;
		Target.bTwoBodyTireConstraintActive = Source.bTwoBodyTireConstraintActive;
		Target.bSpringMassFromParticle = Source.bSpringMassFromParticle;

		if (!WheelStableIds.IsValidIndex(Index) || WheelStableIds[Index] == -1)
		{
			WheelStableIds[Index] = Index;
		}
	}
}

void UCirrovaVehicleComponent::UpdateInterpolatedWheels(
	const FCirrovaWheelOutput* Prev,
	const FCirrovaWheelOutput& Next,
	const float Alpha,
	const int32 Index
)
{
	if (!InterpolatedWheels.IsValidIndex(Index)) { return; }
	FCirrovaInterpolatedWheelState& Out = InterpolatedWheels[Index];
	const float T = FMath::IsFinite(Alpha) ? FMath::Clamp(Alpha, 0.0f, 1.0f) : 1.0f;

	Out.Omega = Prev ? FMath::Lerp(Prev->Omega, Next.Omega, T) : Next.Omega;
	Out.SurfaceSpeed = Prev ? FMath::Lerp(Prev->SurfaceSpeed, Next.SurfaceSpeed, T) : Next.SurfaceSpeed;
	Out.SteeringAngleDegrees = Prev
		? FMath::Lerp(Prev->SteeringAngleDegrees, Next.SteeringAngleDegrees, T)
		: Next.SteeringAngleDegrees;
	Out.WheelAngleRad = Prev ? FMath::Lerp(Prev->WheelAngleRad, Next.WheelAngleRad, T) : Next.WheelAngleRad;
	Out.SuspensionLength = Prev ? FMath::Lerp(Prev->SuspensionLength, Next.SuspensionLength, T) : Next.SuspensionLength;
	Out.Compression = Prev ? FMath::Lerp(Prev->Compression, Next.Compression, T) : Next.Compression;
	Out.bInContact = Next.bInContact;
	Out.bSuspensionBottomedOut = Next.bSuspensionBottomedOut;
	Out.SuspensionAxis = Next.SuspensionAxis;
	Out.LongitudinalAxis = Next.LongitudinalAxis;
	Out.LateralAxis = Next.LateralAxis;
	Out.ContactPoint = Next.ContactPoint;
	Out.ContactNormal = Next.ContactNormal;

	if (ActiveWheelConfigIndices.IsValidIndex(Index)
		&& ActiveWheelConfigs.IsValidIndex(ActiveWheelConfigIndices[Index]))
	{
		const FCirrovaWheelConfig& Config = ActiveWheelConfigs[ActiveWheelConfigIndices[Index]];
		Out.Radius = Config.Radius * 0.01f;
		Out.MaxLength = Config.SuspensionMaxLength;
		Out.RestLength = Config.SuspensionRestLength;
		Out.MinLength = Config.SuspensionMinLength;
		Out.bReverseDirection = Config.Slot.bReverseDirection;
	}
}

void UCirrovaVehicleComponent::ProcessOutputEvents(const FCirrovaVehicleOutput& Output)
{
	const int32 WheelCount = Output.Wheels.Num();
	if (WheelTouchPrev.Num() != WheelCount) { WheelTouchPrev.Init(0, WheelCount); }
	if (WheelSlipPrev.Num() != WheelCount) { WheelSlipPrev.Init(0, WheelCount); }
	if (WheelLockedPrev.Num() != WheelCount) { WheelLockedPrev.Init(0, WheelCount); }
	if (WheelBottomedPrev.Num() != WheelCount) { WheelBottomedPrev.Init(0, WheelCount); }
	if (WheelBaselinePending.Num() != WheelCount) { WheelBaselinePending.Init(0, WheelCount); }

	for (int32 Index = 0; Index < WheelCount; ++Index)
	{
		const FCirrovaWheelOutput& Wheel = Output.Wheels[Index];
		if (WheelBaselinePending[Index] != 0)
		{
			// 重建新增/重新加入的轮：初始化边沿基准，不产生虚假事件。
			WheelBaselinePending[Index] = 0;
			WheelTouchPrev[Index] = Wheel.bInContact ? 1 : 0;
			WheelSlipPrev[Index] = Wheel.bWheelSlip ? 1 : 0;
			WheelLockedPrev[Index] = Wheel.bWheelLocked ? 1 : 0;
			WheelBottomedPrev[Index] = Wheel.bSuspensionBottomedOut ? 1 : 0;
			continue;
		}

		const bool bPrevTouch = WheelTouchPrev[Index] != 0;
		if (Wheel.bInContact != bPrevTouch)
		{
			WheelTouchPrev[Index] = Wheel.bInContact ? 1 : 0;
			OnWheelTouchChangedEvent.Broadcast(Index, Wheel.bInContact);
			OnWheelTouchChangedNative.Broadcast(Index, Wheel.bInContact);
		}

		const bool bPrevSlip = WheelSlipPrev[Index] != 0;
		if (Wheel.bWheelSlip != bPrevSlip)
		{
			WheelSlipPrev[Index] = Wheel.bWheelSlip ? 1 : 0;
			if (Wheel.bWheelSlip)
			{
				OnWheelSlipStartedEvent.Broadcast(Index);
				OnWheelSlipStartedNative.Broadcast(Index);
			}
			else
			{
				OnWheelSlipStoppedEvent.Broadcast(Index);
				OnWheelSlipStoppedNative.Broadcast(Index);
			}
		}

		const bool bPrevLocked = WheelLockedPrev[Index] != 0;
		if (Wheel.bWheelLocked != bPrevLocked)
		{
			WheelLockedPrev[Index] = Wheel.bWheelLocked ? 1 : 0;
			OnWheelLockedChangedEvent.Broadcast(Index, Wheel.bWheelLocked);
			OnWheelLockedChangedNative.Broadcast(Index, Wheel.bWheelLocked);
		}

		const bool bPrevBottomed = WheelBottomedPrev[Index] != 0;
		if (Wheel.bSuspensionBottomedOut && !bPrevBottomed)
		{
			OnSuspensionBottomedOutEvent.Broadcast(Index);
			OnSuspensionBottomedOutNative.Broadcast(Index);
		}
		WheelBottomedPrev[Index] = Wheel.bSuspensionBottomedOut ? 1 : 0;
	}

	// 换挡事件：首次非空挡仅建立基准；空挡/过渡不广播。
	if (Output.CurrentGear != 0)
	{
		if (!bGearEventBaselineValid)
		{
			bGearEventBaselineValid = true;
			LastGearOutput = Output.CurrentGear;
		}
		else if (Output.CurrentGear != LastGearOutput)
		{
			const int32 OldGear = LastGearOutput;
			LastGearOutput = Output.CurrentGear;
			OnGearShiftedEvent.Broadcast(OldGear, Output.CurrentGear);
			OnGearShiftedNative.Broadcast(OldGear, Output.CurrentGear);
		}
	}
}

void UCirrovaVehicleComponent::ProcessPlanEvents()
{
	if (LastConfirmedRevision == AppliedModuleRevision) { return; }
	FCirrovaPlanRevisionHistory& History = GetPlanRevisionHistory();
	FCirrovaPlanTransition Transition;
	const uint64 ActiveLayoutId = ActiveWheelLayoutId > 0 ? static_cast<uint64>(ActiveWheelLayoutId) : 0;
	if (AppliedModuleRevision <= 0
		|| !History.Confirm(static_cast<uint64>(AppliedModuleRevision), ActiveLayoutId, Transition))
	{
		// 未登记的修订不猜测最新计划，也不创建玩法/模块事件。
		return;
	}
	LastConfirmedRevision = AppliedModuleRevision;

	TArray<TPair<FName, int64>> NewModules;
	if (const FCirrovaPlanRevisionLayout* Layout = History.Find(static_cast<uint64>(AppliedModuleRevision)))
	{
		NewModules.Reserve(Layout->Modules.Num());
		for (const FCirrovaPlanModuleRef& Module : Layout->Modules)
		{
			NewModules.Add(TPair<FName, int64>(Module.TypeId, Module.StableId));
		}
	}

	if (Transition.bFirstConfirmation)
	{
		// 初始计划作为参照：不广播模块新增，仅广播修订确认。
		LastConfirmedModules = MoveTemp(NewModules);
	}
	else
	{
		for (const FCirrovaPlanModuleRef& Removed : Transition.Removed)
		{
			const int32 OldIndex = LastConfirmedModules.IndexOfByPredicate(
				[&Removed](const TPair<FName, int64>& Entry)
				{
					return Entry.Value == Removed.StableId && Entry.Key == Removed.TypeId;
				}
			);
			if (OldIndex != INDEX_NONE)
			{
				OnModuleRemovedEvent.Broadcast(Removed.TypeId, Removed.StableId, OldIndex);
				OnModuleRemovedNative.Broadcast(Removed.TypeId, Removed.StableId, OldIndex);
			}
		}
		for (const FCirrovaPlanModuleRef& Added : Transition.Added)
		{
			const int32 NewIndex = NewModules.IndexOfByPredicate(
				[&Added](const TPair<FName, int64>& Entry)
				{
					return Entry.Value == Added.StableId && Entry.Key == Added.TypeId;
				}
			);
			if (NewIndex != INDEX_NONE)
			{
				OnModuleAddedEvent.Broadcast(Added.TypeId, Added.StableId, NewIndex);
				OnModuleAddedNative.Broadcast(Added.TypeId, Added.StableId, NewIndex);
			}
		}
		LastConfirmedModules = MoveTemp(NewModules);
	}

	OnPlanRevisionAppliedEvent.Broadcast(static_cast<int64>(AppliedModuleRevision));
	OnPlanRevisionAppliedNative.Broadcast(static_cast<int64>(AppliedModuleRevision));
}

void UCirrovaVehicleComponent::UpdatePerformanceMeasure(const FCirrovaVehicleOutput& Output)
{
	if (!bMeasurePerformance) { return; }
	float Dt = Output.StepDeltaSeconds;
	if (!FMath::IsFinite(Dt) || Dt <= 0.0f) { Dt = Output.SolverDeltaTime; }
	if (!FMath::IsFinite(Dt) || Dt <= 0.0f) { return; }
	const float ForwardSpeed = FMath::IsFinite(Output.ForwardSpeedMps) ? Output.ForwardSpeedMps : 0.0f;
	PerformanceMeasure.Update(Dt, ForwardSpeed, ForwardSpeed * Dt);
}

void UCirrovaVehicleComponent::ConsumeAsyncOutputs(
	const FCirrovaVehicleOutput* Previous,
	const FCirrovaVehicleOutput& In,
	const float Alpha
)
{
	if (In.bReplaySuppressed) { return; }
	const uint64 ActiveLayoutId = ActiveWheelLayoutId > 0 ? static_cast<uint64>(ActiveWheelLayoutId) : 0;
	bool bStaleFrame = false;
	if (PlanRevisionHistory.IsValid())
	{
		bStaleFrame = In.ModuleRevision != 0
			&& PlanRevisionHistory->IsStaleOutput(In.ModuleRevision, In.WheelLayoutId, ActiveLayoutId);
	}
	else
	{
		bStaleFrame = In.ModuleRevision != 0 && AppliedModuleRevision > 0
			&& In.ModuleRevision < static_cast<uint64>(AppliedModuleRevision);
	}
	if (bStaleFrame)
	{
		++StaleOutputFrameCount;
		return;
	}
	AppliedModuleRevision = FMath::Max(AppliedModuleRevision, static_cast<int64>(In.ModuleRevision));
	EngineOmega = FMath::IsFinite(In.EngineOmega) ? In.EngineOmega : 0.0f;
	bHasReceivedOutput = true;
	ObservationCache.SetNum(In.ObservationCount, EAllowShrinking::No);
	for (int32 ObservationIndex = 0; ObservationIndex < In.ObservationCount; ++ObservationIndex)
	{
		ObservationCache[ObservationIndex] = In.ObservationSamples[ObservationIndex];
	}
	ModuleOutputValueCache.Reset();
	for (const FCirrovaModuleOutput& ModuleOutput : In.ModuleOutputs)
	{
		ModuleOutputValueCache.Add(ModuleOutput.StableId, ModuleOutput.Outputs);
	}

	RefreshWheelStatesFromOutput(In);
	UpdateRoleRawSamplesFromOutput(In);
	const bool bPreviousMatches = CanInterpolateFromPrevious(Previous, In);
	for (int32 Index = 0; Index < In.Wheels.Num(); ++Index)
	{
		const FCirrovaWheelOutput* PrevWheel =
			bPreviousMatches && Previous->Wheels.IsValidIndex(Index) ? &Previous->Wheels[Index] : nullptr;
		UpdateInterpolatedWheels(PrevWheel, In.Wheels[Index], Alpha, Index);
	}

	CurrentGearState = In.CurrentGear;
	TargetGearState = In.TargetGear;
	bShiftingState = In.bShifting;
	bLastNeutralRequested = In.bNeutralRequested;
	bLastAutoShiftArmed = In.bAutoShiftArmed;
	LastWheelBaseShiftTimer = In.ShiftTimer;
	LastWheelBaseHysteresisTimer = In.HysteresisTimer;
	bLastHasGearBaseline = In.bHasGearShiftBaseline;
	LastEngagedGearState = In.LastEngagedGear;
	LastChangeUpRPM = In.ChangeUpRPM;
	LastChangeDownRPM = In.ChangeDownRPM;
	GearRatioState = In.GearRatio;
	LastEngineTorqueNm = FMath::IsFinite(In.EngineTorqueNm) ? In.EngineTorqueNm : 0.0f;
	LastClutchEngagement = FMath::IsFinite(In.ClutchEngagement) ? In.ClutchEngagement : 1.0f;
	LastTCSModulation = FMath::IsFinite(In.TCSModulation) ? In.TCSModulation : 1.0f;
	LastVehicleSpeedMps = FMath::IsFinite(In.VehicleSpeedMps) ? In.VehicleSpeedMps : 0.0f;
	LastForwardSpeedMps = FMath::IsFinite(In.ForwardSpeedMps) ? In.ForwardSpeedMps : 0.0f;
	LastEffectiveGravityMps2 = FMath::IsFinite(In.EffectiveGravityMps2.X)
		&& FMath::IsFinite(In.EffectiveGravityMps2.Y)
		&& FMath::IsFinite(In.EffectiveGravityMps2.Z)
		? In.EffectiveGravityMps2 : FVector(0.0f, 0.0f, -9.8f);
	LastEffectiveWorldUp = FMath::IsFinite(In.EffectiveWorldUp.X)
		&& FMath::IsFinite(In.EffectiveWorldUp.Y)
		&& FMath::IsFinite(In.EffectiveWorldUp.Z)
		? In.EffectiveWorldUp : FVector(0.0f, 0.0f, 1.0f);
	bLastStabilityConstraintActive = In.bStabilityConstraintActive;
	bLastPitchRollLimitActive = In.bPitchRollLimitActive;
	LastShiftPhase = In.ShiftPhase;
	LastClutchReleaseTimer = In.ClutchReleaseTimer;
	LastLatencyTimer = In.LatencyTimer;
	LastWheelSpeedAtClutchRPM = In.WheelSpeedAtClutchRPM;
	bLastShiftBlockedBySlip = In.bShiftBlockedBySlip;
	LastTirePolicyRejectedCount = In.TirePolicyRejectedCount;
	LastFullProbeCount = In.FullProbeCount;
	LastPredictionCount = In.PredictionCount;
	LastSkippedNoContactCount = In.SkippedNoContactCount;
	LastPredictionInvalidatedCount = In.PredictionInvalidatedCount;
	LastCylinderProbeFallbackCount = In.CylinderProbeFallbackCount;
	bLastCylinderProbeApproximate = In.bCylinderProbeApproximate;
	bLastNativeSuspensionDisabledByForcePoint = In.bNativeSuspensionDisabledByForcePoint;
	bLastUseImplicitIslandSolve = In.bUseImplicitIslandSolve;
	LastStepHookCount = In.StepHookCount;
	LastPersistentStateRestoredCount = In.PersistentStateRestoredCount;
	LastPersistentStateRejectedCount = In.PersistentStateRejectedCount;
	LastLeanAssistLinearImpulseNs = In.LeanAssistLinearImpulseNs;
	bLastLeanAssistLinearCompensated = In.bLeanAssistLinearCompensated;
	bLastLeanAssistEnabled = In.bLeanAssistEnabled;
	bLastLeanAssistActive = In.bLeanAssistActive;
	LastLeanTargetAngleDeg = In.LeanTargetAngleDeg;
	LastLeanCurrentAngleDeg = In.LeanCurrentAngleDeg;
	LastLeanAssistTorqueNm = In.LeanAssistTorqueNm;
	bLastLeanSteeringLimited = In.bLeanSteeringLimited;
	LastLeanIntegralRadS = In.LeanIntegralRadS;
	LastLeanTargetWorld = In.LeanTargetWorld;
	bLastTrackedVehicle = In.bTrackedVehicle;
	LastLeftTrackOmega = In.Tracks.Num() > 0 ? In.Tracks[0].Omega : 0.0f;
	LastRightTrackOmega = In.Tracks.Num() > 1 ? In.Tracks[1].Omega : 0.0f;
	LastTrackTelemetry.Reset();
	LastTrackTelemetry.Reserve(In.Tracks.Num());
	for (const FCirrovaTrackOutput& TrackOut : In.Tracks)
	{
		FCirrovaTrackTelemetry& TrackTelemetry = LastTrackTelemetry.AddDefaulted_GetRef();
		TrackTelemetry.StableId = TrackOut.StableId;
		TrackTelemetry.Side = TrackOut.Side;
		TrackTelemetry.Omega = TrackOut.Omega;
		TrackTelemetry.SurfaceSpeedMps = TrackOut.SurfaceSpeedMps;
		TrackTelemetry.BrakeTorqueCapacity = TrackOut.BrakeTorqueCapacity;
		TrackTelemetry.BrakeSignal = TrackOut.BrakeSignal;
		TrackTelemetry.GroundedWheelCount = TrackOut.GroundedWheelCount;
		TrackTelemetry.WheelCount = TrackOut.WheelCount;
		TrackTelemetry.RatioInput = TrackOut.RatioInput;
	}
	if (bNeutralResetActive && In.CurrentGear == 0 && !In.bShifting) { bNeutralResetActive = false; }

	{
		FCirrovaStageTimingScope Timing(GtRuntimeStats.ProcessPlanEvents);
		ProcessPlanEvents();
	}
	{
		FCirrovaStageTimingScope Timing(GtRuntimeStats.ProcessOutputEvents);
		ProcessOutputEvents(In);
	}
	DispatchGameplayBehaviors(In);
	{
		FCirrovaStageTimingScope Timing(GtRuntimeStats.UpdatePerformanceMeasure);
		UpdatePerformanceMeasure(In);
	}
	ModuleAnimationCache.Reset();
	for (const FCirrovaModuleOutput& ModuleOutput : In.ModuleOutputs)
	{
		ModuleAnimationCache.Add(ModuleOutput.StableId, ModuleOutput.AnimationState);
	}
	{
		FCirrovaStageTimingScope Timing(GtRuntimeStats.UpdateVisualAnimations);
		RebuildSkeletalAnimationSnapshot();
	}
	{
		FCirrovaStageTimingScope Timing(GtRuntimeStats.UpdatePresentationBindings);
		UpdatePresentationBindings();
	}
	{
		float PresentationDeltaTime = In.StepDeltaSeconds;
		if (!FMath::IsFinite(PresentationDeltaTime) || PresentationDeltaTime <= 0.0f)
		{
			PresentationDeltaTime = In.SolverDeltaTime;
		}
		if (!FMath::IsFinite(PresentationDeltaTime) || PresentationDeltaTime <= 0.0f)
		{
			PresentationDeltaTime = 0.0f;
		}
		const bool bPresentationResimulating = In.bReplaySuppressed
			|| (NetworkBridge.IsValid() && NetworkBridge->bResimming.load(std::memory_order_relaxed));
		UpdatePresentationHandlers(PresentationDeltaTime, bPresentationResimulating);
	}

	// 不变量：遥测非有限值，以及原生悬挂请求与生效状态的一致性。
	if (!bWarnedNonFiniteTelemetry)
	{
		for (int32 Index = 0; Index < In.Wheels.Num(); ++Index)
		{
			const FCirrovaWheelOutput& Wheel = In.Wheels[Index];
			if (!FMath::IsFinite(Wheel.Omega)
				|| !FMath::IsFinite(Wheel.SuspensionLength)
				|| !FMath::IsFinite(Wheel.NormalLoad)
				|| !FMath::IsFinite(Wheel.TireLongitudinalForce)
				|| !FMath::IsFinite(Wheel.TireLateralForce)
				|| !FMath::IsFinite(Wheel.FrictionForceLimit)
				|| !FMath::IsFinite(Wheel.LateralForceLimit)
				|| !FMath::IsFinite(Wheel.StaticFrictionForceLimit)
				|| !FMath::IsFinite(Wheel.StaticLateralForceLimit)
				|| !FMath::IsFinite(Wheel.KineticFrictionForceLimit)
				|| !FMath::IsFinite(Wheel.KineticLateralForceLimit)
				|| !FMath::IsFinite(Wheel.GroundFriction)
				|| !FMath::IsFinite(Wheel.GroundStaticFriction)
				|| !FMath::IsFinite(Wheel.RelaxedSurfaceSpeed)
				|| !FMath::IsFinite(Wheel.FrictionUtilization)
				|| !FMath::IsFinite(Wheel.SlipRatio)
				|| !FMath::IsFinite(Wheel.SlipAngleDegrees)
				|| !FMath::IsFinite(Wheel.SteeringAngleDegrees)
				|| !FMath::IsFinite(Wheel.BrakeTorqueCapacity)
				|| !FMath::IsFinite(Wheel.ABSModulation))
			{
				bWarnedNonFiniteTelemetry = true;
				UE_LOG(
					LogCirrova,
					Error,
					TEXT("Cirrova：车轮 %d 遥测出现非有限值，物理链路存在 NaN/Inf。"),
					Index
				);
				break;
			}
		}
	}
	if (bUseNativeSuspension && In.bTireConstraintCoupling && !bWarnedNativeSuspensionInactive)
	{
		for (int32 Index = 0; Index < In.Wheels.Num(); ++Index)
		{
			const FCirrovaWheelOutput& Wheel = In.Wheels[Index];
			if (Wheel.bInContact
				&& !Wheel.bNativeSuspensionActive
				&& !Wheel.bGroundProxyUnsupported
				&& !Wheel.bNativeSuspensionDisabledByForcePoint)
			{
				bWarnedNativeSuspensionInactive = true;
				UE_LOG(
					LogCirrova,
					Warning,
					TEXT("Cirrova：车轮 %d 接地但原生悬挂未生效，且地面代理类型兼容；请检查约束创建与目标更新日志。"),
					Index
				);
				break;
			}
		}
	}

	bDebugTireConstraintCoupling = In.bTireConstraintCoupling;
	DebugAppliedSubsteps = In.AppliedSubsteps;
	DebugSolverDeltaTime = In.SolverDeltaTime;
	bDebugSubstepBudgetExceeded = In.bSubstepBudgetExceeded;

	if (!bWarnedGroundProxyFallback && !bForceSuspensionFallback)
	{
		for (int32 Index = 0; Index < In.Wheels.Num(); ++Index)
		{
			if (!In.Wheels[Index].bGroundProxyUnsupported) { continue; }
			bWarnedGroundProxyFallback = true;
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：车轮 %d 的地面不是单粒子物理代理，原生悬挂约束无法作用，已改用射线弹簧力（轮胎仍为求解器约束）。"),
				Index
			);
			break;
		}
	}

	bool bAnyWheelLoaded = false;
	for (const FCirrovaWheelOutput& Wheel : In.Wheels)
	{
		if (Wheel.bInContact && Wheel.NormalLoad > 100.0f) { bAnyWheelLoaded = true; break; }
	}
	if (In.bGrounded && !bAnyWheelLoaded)
	{
		NoSuspensionLoadSeconds += In.SolverDeltaTime;
		if (NoSuspensionLoadSeconds > 0.5f && !bWarnedNoSuspensionLoad)
		{
			bWarnedNoSuspensionLoad = true;
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：车辆接地但四轮法向载荷持续低于 100 N（%.1f s），悬挂未承载。请检查是否有车轮/车身碰撞体在支撑车体（双重支撑）。"),
				NoSuspensionLoadSeconds
			);
		}
	}
	else
	{
		NoSuspensionLoadSeconds = 0.0f;
	}

	if (!In.bTireConstraintCoupling && !bWarnedCouplingFallback)
	{
		bWarnedCouplingFallback = true;
		UE_LOG(
			LogCirrova,
			Warning,
			TEXT("Cirrova 载具组件：轮胎未进入求解器约束，已回退外力耦合（子步 %d，求解器步长 %.2f ms）。请检查约束容器与调度器日志。"),
			In.AppliedSubsteps,
			In.SolverDeltaTime * 1000.0f
		);
	}

	if (In.bSubstepBudgetExceeded && !bWarnedSubstepBudget)
	{
		bWarnedSubstepBudget = true;
		UE_LOG(
			LogCirrova,
			Warning,
			TEXT("Cirrova 载具组件：求解器步长超过内部子步预算（2.5 ms × 32），轮胎显式耦合的数值稳定性会退化。")
		);
	}

	if (In.bGrounded != bWasGrounded)
	{
		bWasGrounded = In.bGrounded;
		OnVehicleGroundedEvent.Broadcast(bWasGrounded);
		OnVehicleGroundedNative.Broadcast(bWasGrounded);
	}
}

bool UCirrovaVehicleComponent::ValidateConfiguration(FString& OutError) const
{
	auto Fail = [&OutError](const FString& Message)
	{
		OutError = Message;
		return false;
	};

	if (!bDefinitionActive && !IsTestPresetConfiguration()) { return Fail(TEXT("未激活有效的载具定义")); }
	if (ActiveWheelConfigs.IsEmpty()) { return Fail(TEXT("未配置车轮")); }
	if (GearRatios.IsEmpty()) { return Fail(TEXT("未配置变速箱传动比")); }
	if (!FMath::IsFinite(GravityOverrideMps2.X) || !FMath::IsFinite(GravityOverrideMps2.Y)
		|| !FMath::IsFinite(GravityOverrideMps2.Z))
	{
		return Fail(TEXT("重力覆盖向量必须为有限值"));
	}
	if (bOverrideGravity && GravityOverrideMps2.Size() > 10000.0)
	{
		return Fail(TEXT("重力覆盖向量幅度不得超限 10000 m/s²"));
	}
	if (!FMath::IsFinite(MaxSlopeAngleDeg) || MaxSlopeAngleDeg < 0.0f || MaxSlopeAngleDeg > 90.0f)
	{
		return Fail(TEXT("最大坡角必须在 [0, 90] 度内"));
	}
	if (!FMath::IsFinite(CylinderConvexRadiusFraction)
		|| CylinderConvexRadiusFraction < 0.0f || CylinderConvexRadiusFraction > 1.0f)
	{
		return Fail(TEXT("圆柱凸半径比例必须在 [0, 1] 内"));
	}
	if (CylinderConvexSides < 6 || CylinderConvexSides > 32)
	{
		return Fail(TEXT("圆柱凸包边数必须在 [6, 32] 内"));
	}
	if (static_cast<uint8>(WheelProbeMode) > 2)
	{
		return Fail(TEXT("全局车轮接触探针模式枚举值无效"));
	}
	if (static_cast<uint8>(FrictionCombinePolicy) > 6)
	{
		return Fail(TEXT("摩擦合成策略枚举值无效"));
	}
	if (!FMath::IsFinite(TrackPivotSpeedThresholdMps) || TrackPivotSpeedThresholdMps < 0.0f
		|| !FMath::IsFinite(TrackPivotRatio) || TrackPivotRatio < -1.0f || TrackPivotRatio > 1.0f)
	{
		return Fail(TEXT("履带原地转向参数无效：阈值须为非负有限值，内侧比须在 [-1, 1] 内"));
	}
	if (bTrackedVehicle)
	{
		if (!ActiveAxles.IsEmpty())
		{
			return Fail(TEXT("履带载具模式下 Axles 必须为空（拒绝混合拓扑）"));
		}
		if (Tracks.Num() != 2)
		{
			return Fail(FString::Printf(TEXT("履带载具需要恰好 2 条履带（当前 %d）"), Tracks.Num()));
		}
		TSet<int32> TrackStableIds;
		TSet<int32> TrackWheelIndices;
		for (int32 TrackIndex = 0; TrackIndex < Tracks.Num(); ++TrackIndex)
		{
			const FCirrovaTrackConfig& Track = Tracks[TrackIndex];
			if (Track.StableId < -1)
			{
				return Fail(FString::Printf(TEXT("履带 %d 的稳定标识不得小于 -1"), TrackIndex));
			}
			const int32 StableId = Track.StableId >= 0 ? Track.StableId : TrackIndex;
			if (TrackStableIds.Contains(StableId))
			{
				return Fail(FString::Printf(TEXT("履带 %d 的 StableId %d 重复"), TrackIndex, StableId));
			}
			TrackStableIds.Add(StableId);
			const ECirrovaTrackSide ExpectedSide = TrackIndex == 0
				? ECirrovaTrackSide::Left
				: ECirrovaTrackSide::Right;
			if (Track.TrackSide != ExpectedSide)
			{
				return Fail(FString::Printf(TEXT("履带 %d 的 TrackSide 与数组位置不一致"), TrackIndex));
			}
			if (Track.WheelIndices.IsEmpty())
			{
				return Fail(FString::Printf(TEXT("履带 %d 未配置车轮"), TrackIndex));
			}
			bool bDrivenInList = false;
			for (const int32 WheelConfigIndex : Track.WheelIndices)
			{
				if (!ActiveWheelConfigs.IsValidIndex(WheelConfigIndex))
				{
					return Fail(FString::Printf(
						TEXT("履带 %d 的车轮配置索引 %d 越界"), TrackIndex, WheelConfigIndex));
				}
				if (TrackWheelIndices.Contains(WheelConfigIndex))
				{
					return Fail(FString::Printf(
						TEXT("车轮配置索引 %d 被多条履带重复引用"), WheelConfigIndex));
				}
				TrackWheelIndices.Add(WheelConfigIndex);
				if (WheelConfigIndex == Track.DrivenWheelIndex) { bDrivenInList = true; }
			}
			if (!bDrivenInList)
			{
				return Fail(FString::Printf(
					TEXT("履带 %d 的主动轮索引 %d 不在 WheelIndices 内"),
					TrackIndex, Track.DrivenWheelIndex));
			}
			if (!FMath::IsFinite(Track.InertiaKgM2) || Track.InertiaKgM2 < 0.0f
				|| !FMath::IsFinite(Track.AngularDamping) || Track.AngularDamping < 0.0f
				|| !FMath::IsFinite(Track.MaxBrakeTorqueNm) || Track.MaxBrakeTorqueNm < 0.0f
				|| !FMath::IsFinite(Track.DifferentialRatio) || Track.DifferentialRatio <= 0.0f)
			{
				return Fail(FString::Printf(
					TEXT("履带 %d 的惯量/阻尼/制动/差速比参数无效"), TrackIndex));
			}
		}
		for (int32 WheelIndex = 0; WheelIndex < ActiveWheelConfigs.Num(); ++WheelIndex)
		{
			const bool bEnabled = !WheelEnabled.IsValidIndex(WheelIndex) || WheelEnabled[WheelIndex];
			if (bEnabled && !TrackWheelIndices.Contains(WheelIndex))
			{
				return Fail(FString::Printf(
					TEXT("活跃车轮配置索引 %d 未被任何履带覆盖"), WheelIndex));
			}
		}
	}
	if (!FMath::IsFinite(SleepWheelOmegaThresholdRadPerSec) || SleepWheelOmegaThresholdRadPerSec < 0.0f)
	{
		return Fail(TEXT("休眠门控轮速阈值必须为非负有限值"));
	}
	if (!FMath::IsFinite(ClutchReleaseTime) || ClutchReleaseTime < 0.0f
		|| !FMath::IsFinite(ShiftLatencyTime) || ShiftLatencyTime < 0.0f
		|| !FMath::IsFinite(ShiftUpSlipGateThreshold) || ShiftUpSlipGateThreshold < 0.0f
		|| !FMath::IsFinite(EngineAngularDamping) || EngineAngularDamping < 0.0f)
	{
		return Fail(TEXT("传动阶段/升挡门控/原动机角阻尼参数必须为非负有限值"));
	}
	if (ActiveProbeInterval < 0 || ActiveProbeInterval > 1000)
	{
		return Fail(TEXT("活跃接触探测间隔必须在 [0, 1000] 内"));
	}
	if (InactiveProbeInterval < 0 || InactiveProbeInterval > 1000)
	{
		return Fail(TEXT("非活跃接触探测间隔必须在 [0, 1000] 内"));
	}
	if (PredictionMaxAgeSteps < 0)
	{
		return Fail(TEXT("接触预测最大年龄必须为非负整数"));
	}
	{
		const CirrovaEngine::FCirrovaLeanAssistSettings LeanSettings =
			CirrovaLeanAssistToEngineSettings(LeanAssist);
		std::string LeanError;
		if (!LeanSettings.Validate(&LeanError))
		{
			return Fail(FString::Printf(
				TEXT("倾角辅助配置无效：%s"),
				*FString(UTF8_TO_TCHAR(LeanError.c_str()))
			));
		}
		if (LeanSettings.bEnabled)
		{
			int32 EnabledWheelCount = 0;
			for (int32 Index = 0; Index < ActiveWheelConfigs.Num(); ++Index)
			{
				if (!WheelEnabled.IsValidIndex(Index) || WheelEnabled[Index]) { ++EnabledWheelCount; }
			}
			if (LeanSettings.LeanWheelBaseOverrideCm > 0.0f)
			{
				if (EnabledWheelCount < 1)
				{
					return Fail(TEXT("启用倾角辅助至少需要 1 个启用车轮"));
				}
			}
			else if (EnabledWheelCount < 2)
			{
				return Fail(TEXT("启用倾角辅助至少需要 2 个车轮（或配置轴距覆盖）"));
			}
		}
	}
	for (int32 AxleIndex = 0; AxleIndex < ActiveAxles.Num(); ++AxleIndex)
	{
		const FCirrovaAxleConfig& Axle = ActiveAxles[AxleIndex];
		if (static_cast<uint8>(Axle.LsdMode) > 1)
		{
			return Fail(FString::Printf(TEXT("轴 %d 的限滑模式枚举值无效"), AxleIndex));
		}
		if (!FMath::IsFinite(Axle.LimitedSlipRatio) || Axle.LimitedSlipRatio <= 1.0f)
		{
			return Fail(FString::Printf(TEXT("轴 %d 的限滑比必须为大于 1 的有限值"), AxleIndex));
		}
		if (!FMath::IsFinite(Axle.LeftRightSplit) || Axle.LeftRightSplit < 0.0f || Axle.LeftRightSplit > 1.0f)
		{
			return Fail(FString::Printf(TEXT("轴 %d 的左右分配比例必须在 [0, 1] 内"), AxleIndex));
		}
		if (!FMath::IsFinite(Axle.DifferentialMaxTorque) || Axle.DifferentialMaxTorque < 0.0f
			|| !FMath::IsFinite(Axle.AxleInertia) || Axle.AxleInertia < 0.0f
			|| !FMath::IsFinite(Axle.TorqueWeight) || Axle.TorqueWeight < 0.0f)
		{
			return Fail(FString::Printf(TEXT("轴 %d 的限滑扭矩/惯量/权重必须为非负有限值"), AxleIndex));
		}
	}

	const float ChassisMass = ResolveChassisMassKg(ChassisPrimitive.Get());
	if (!FMath::IsFinite(ChassisMass) || ChassisMass <= 0.0f) { return Fail(TEXT("底盘质量必须为正有限值")); }
	if (static_cast<uint8>(SteeringType) > 2)
	{
		return Fail(TEXT("全局转向几何类型枚举值无效"));
	}

	if (!FMath::IsFinite(EngineMaxTorque) || EngineMaxTorque < 0.0f) { return Fail(TEXT("发动机最大扭矩必须为非负有限值")); }
	if (!FMath::IsFinite(EngineMaxAngularVelocity) || EngineMaxAngularVelocity <= 0.0f)
	{
		return Fail(TEXT("发动机最大角速度必须为正有限值"));
	}
	if (!FMath::IsFinite(EngineInertia) || EngineInertia <= 0.0f) { return Fail(TEXT("发动机转动惯量必须为正有限值")); }
	if (!FMath::IsFinite(EngineIdleRPM) || EngineIdleRPM < 0.0f
		|| !FMath::IsFinite(EngineIdleTorque) || EngineIdleTorque < 0.0f
		|| !FMath::IsFinite(EngineBrakingTorque) || EngineBrakingTorque < 0.0f)
	{
		return Fail(TEXT("发动机怠速与制动参数必须为非负有限值"));
	}
	for (int32 Index = 0; Index < EngineTorqueCurve.Num(); ++Index)
	{
		const FCirrovaEngineCurvePoint& Point = EngineTorqueCurve[Index];
		if (!FMath::IsFinite(Point.RPM) || Point.RPM < 0.0f
			|| !FMath::IsFinite(Point.TorqueScale) || Point.TorqueScale < 0.0f)
		{
			return Fail(FString::Printf(TEXT("扭矩曲线采样点 %d 无效"), Index));
		}
	}

	for (int32 Index = 0; Index < GearRatios.Num(); ++Index)
	{
		if (!FMath::IsFinite(GearRatios[Index]) || GearRatios[Index] <= 0.0f)
		{
			return Fail(FString::Printf(TEXT("变速箱传动比 %d 必须为正有限值"), Index));
		}
	}
	if (!FMath::IsFinite(GearboxInertia) || GearboxInertia < 0.0f
		|| !FMath::IsFinite(AxleInertia) || AxleInertia < 0.0f
		|| !FMath::IsFinite(FrontDifferentialMaxTorque) || FrontDifferentialMaxTorque < 0.0f
		|| !FMath::IsFinite(RearDifferentialMaxTorque) || RearDifferentialMaxTorque < 0.0f
		|| !FMath::IsFinite(WheelInertia) || WheelInertia <= 0.0f
		|| !FMath::IsFinite(WheelFrictionTorque) || WheelFrictionTorque < 0.0f
		|| !FMath::IsFinite(MaxBrakeTorque) || MaxBrakeTorque < 0.0f)
	{
		return Fail(TEXT("传动系惯量、限滑、摩擦与制动参数必须为非负有限值，车轮惯量必须为正"));
	}

	if (!FMath::IsFinite(TireFriction) || TireFriction < 0.0f
		|| !FMath::IsFinite(TireLateralFrictionScale) || TireLateralFrictionScale <= 0.0f
		|| TireLateralFrictionScale > 2.0f
		|| !FMath::IsFinite(TireStaticFrictionScale) || TireStaticFrictionScale <= 0.0f
		|| TireStaticFrictionScale > 2.0f
		|| !FMath::IsFinite(TireLateralStiffness) || TireLateralStiffness < 0.0f
		|| !FMath::IsFinite(TireLoadSensitivity) || TireLoadSensitivity < 0.0f
		|| !FMath::IsFinite(TireReferenceLoad) || TireReferenceLoad <= 0.0f
		|| !FMath::IsFinite(TireRollingResistance) || TireRollingResistance < 0.0f)
	{
		return Fail(TEXT("轮胎附着、侧向/静摩擦倍率、侧向刚度、载荷敏感、参考载荷与滚动阻力参数无效"));
	}

	if (!FMath::IsFinite(TireRelaxationLength) || TireRelaxationLength < 0.0f
		|| !FMath::IsFinite(CenterDifferentialMaxTorque) || CenterDifferentialMaxTorque < 0.0f
		|| !FMath::IsFinite(CenterAxleInertia) || CenterAxleInertia < 0.0f
		|| !FMath::IsFinite(AirDensity) || AirDensity <= 0.0f
		|| !FMath::IsFinite(DragCoefficient) || DragCoefficient < 0.0f
		|| !FMath::IsFinite(FrontalArea) || FrontalArea < 0.0f
		|| !FMath::IsFinite(DownforceCoefficient) || DownforceCoefficient < 0.0f
		|| !FMath::IsFinite(AeroCenterOfPressure.X)
		|| !FMath::IsFinite(AeroCenterOfPressure.Y)
		|| !FMath::IsFinite(AeroCenterOfPressure.Z))
	{
		return Fail(TEXT("轮胎松弛、中央差速与空气动力学参数无效"));
	}

	if (!FMath::IsFinite(MaxSteeringAngle) || MaxSteeringAngle < 0.0f) { return Fail(TEXT("最大转向角必须为非负有限值")); }
	if (!FMath::IsFinite(MaxPitchRollAngle) || MaxPitchRollAngle < 0.0f || MaxPitchRollAngle > 180.0f)
	{
		return Fail(TEXT("防翻滚最大倾角必须在 [0, 180] 度内（0 表示禁用）"));
	}
	if (!FMath::IsFinite(SteeringRateLimit) || SteeringRateLimit < 0.0f)
	{
		return Fail(TEXT("转向速率限制必须为非负有限值（0 表示不限）"));
	}
	if (!FMath::IsFinite(MaxHandbrakeTorque) || MaxHandbrakeTorque < 0.0f)
	{
		return Fail(TEXT("手刹最大扭矩必须为非负有限值"));
	}
	if (!FMath::IsFinite(TorqueVectoringStrength) || TorqueVectoringStrength < 0.0f)
	{
		return Fail(TEXT("扭矩矢量强度必须为非负有限值"));
	}
	for (int32 Index = 0; Index < EngineBrakingCurve.Num(); ++Index)
	{
		const FCirrovaEngineBrakingPoint& Point = EngineBrakingCurve[Index];
		if (!FMath::IsFinite(Point.RPM) || Point.RPM < 0.0f
			|| !FMath::IsFinite(Point.Torque) || Point.Torque < 0.0f)
		{
			return Fail(FString::Printf(TEXT("发动机制动曲线采样点 %d 无效"), Index));
		}
	}

	if (!FMath::IsFinite(FrontBrakeTorqueScale) || FrontBrakeTorqueScale < 0.0f
		|| !FMath::IsFinite(RearBrakeTorqueScale) || RearBrakeTorqueScale < 0.0f)
	{
		return Fail(TEXT("前后轴制动扭矩比例必须为非负有限值"));
	}
	if (!FMath::IsFinite(ABSSlipThreshold) || ABSSlipThreshold <= 0.0f
		|| !FMath::IsFinite(ABSReleaseThreshold) || ABSReleaseThreshold <= 0.0f
		|| ABSReleaseThreshold >= ABSSlipThreshold
		|| !FMath::IsFinite(ABSReleaseRate) || ABSReleaseRate <= 0.0f
		|| !FMath::IsFinite(ABSApplyRate) || ABSApplyRate <= 0.0f
		|| !FMath::IsFinite(ABSMinSpeed) || ABSMinSpeed < 0.0f)
	{
		return Fail(TEXT("ABS 参数无效：需满足 0 < 退出滑移阈值 < 进入滑移阈值，速率与最低车速为非负有限值"));
	}
	if (!FMath::IsFinite(TCSSlipThreshold) || TCSSlipThreshold <= 0.0f
		|| !FMath::IsFinite(TCSReleaseRate) || TCSReleaseRate <= 0.0f)
	{
		return Fail(TEXT("TCS 参数必须为正有限值"));
	}

	for (int32 Index = 0; Index < ActiveWheelConfigs.Num(); ++Index)
	{
		const FCirrovaWheelConfig& Config = ActiveWheelConfigs[Index];
		if (!FMath::IsFinite(Config.MountLocation.X)
			|| !FMath::IsFinite(Config.MountLocation.Y)
			|| !FMath::IsFinite(Config.MountLocation.Z))
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的挂点位置必须为有限值"), Index));
		}
		if (!FMath::IsFinite(Config.Radius) || Config.Radius <= 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的半径必须为正有限值"), Index));
		}
		if (!FMath::IsFinite(Config.WheelWidth) || Config.WheelWidth <= 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的宽度必须为正有限值"), Index));
		}
		const uint8 SpringModeValue = static_cast<uint8>(Config.SpringMode);
		if (SpringModeValue > 2)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的悬挂弹簧模式枚举值 %u 无效"), Index, static_cast<uint32>(SpringModeValue)));
		}
		if (Config.SpringMode == ECirrovaSuspensionSpringMode::RawStiffnessDamping)
		{
			if (!FMath::IsFinite(Config.SuspensionStiffness) || Config.SuspensionStiffness <= 0.0f
				|| !FMath::IsFinite(Config.SuspensionDamping) || Config.SuspensionDamping < 0.0f)
			{
				return Fail(FString::Printf(TEXT("车轮 %d 的悬挂刚度必须为正、阻尼必须为非负有限值"), Index));
			}
		}
		else if (!FMath::IsFinite(Config.SuspensionStiffness)
			|| !FMath::IsFinite(Config.SuspensionDamping)
			|| Config.SuspensionStiffness < 0.0f
			|| Config.SuspensionDamping < 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的悬挂刚度与阻尼必须为非负有限值"), Index));
		}
		if (!FMath::IsFinite(Config.SuspensionFrequencyHz) || !FMath::IsFinite(Config.SuspensionDampingRatio)
			|| !FMath::IsFinite(Config.SuspensionStiffnessPerMass) || !FMath::IsFinite(Config.SuspensionDampingPerMass))
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的悬挂弹簧参数字段必须为有限值"), Index));
		}
		if (Config.SpringMode == ECirrovaSuspensionSpringMode::FrequencyAndDamping
			&& (Config.SuspensionFrequencyHz <= 0.0f || Config.SuspensionDampingRatio < 0.0f))
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的频率模式要求频率为正、阻尼比非负"), Index));
		}
		if (Config.SpringMode == ECirrovaSuspensionSpringMode::MassNormalizedStiffnessAndDamping
			&& (Config.SuspensionStiffnessPerMass <= 0.0f || Config.SuspensionDampingPerMass < 0.0f))
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的质量归一化模式要求单位质量刚度为正、阻尼非负"), Index));
		}
		if (!FMath::IsFinite(Config.SuspensionPreloadLengthM) || Config.SuspensionPreloadLengthM < 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的悬挂预载长度必须为非负有限值"), Index));
		}
		if (!FMath::IsFinite(Config.WheelAngularDamping) || Config.WheelAngularDamping < 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的车轮角阻尼必须为非负有限值"), Index));
		}
		const FCirrovaWheelSlotConfig& SlotConfig = Config.Slot;
		if (static_cast<uint8>(SlotConfig.bHandbrakeEnabled) > 2
			|| static_cast<uint8>(SlotConfig.bAutoHandbrakeEnabled) > 2
			|| static_cast<uint8>(SlotConfig.bABSEnabled) > 2
			|| static_cast<uint8>(SlotConfig.bTCSEnabled) > 2
			|| static_cast<uint8>(SlotConfig.bSteeringTypeInherit) > 2)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的槽位三态继承枚举值无效"), Index));
		}
		if (!FMath::IsFinite(SlotConfig.WheelUpLocal.X) || !FMath::IsFinite(SlotConfig.WheelUpLocal.Y)
			|| !FMath::IsFinite(SlotConfig.WheelUpLocal.Z)
			|| !FMath::IsFinite(SlotConfig.WheelForwardLocal.X) || !FMath::IsFinite(SlotConfig.WheelForwardLocal.Y)
			|| !FMath::IsFinite(SlotConfig.WheelForwardLocal.Z)
			|| !FMath::IsFinite(SlotConfig.SteeringAxisLocal.X) || !FMath::IsFinite(SlotConfig.SteeringAxisLocal.Y)
			|| !FMath::IsFinite(SlotConfig.SteeringAxisLocal.Z))
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的车轮基向量/转向轴必须为有限向量"), Index));
		}
		if (SlotConfig.bOverrideWheelBasis)
		{
			if (SlotConfig.WheelUpLocal.Size() <= 1.0e-4f
				|| SlotConfig.WheelForwardLocal.Size() <= 1.0e-4f
				|| SlotConfig.SteeringAxisLocal.Size() <= 1.0e-4f)
			{
				return Fail(FString::Printf(TEXT("车轮 %d 的显式基向量/转向轴不能为零向量"), Index));
			}
			if (FVector::CrossProduct(SlotConfig.WheelUpLocal, SlotConfig.WheelForwardLocal).Size() <= 1.0e-4f)
			{
				return Fail(FString::Printf(TEXT("车轮 %d 的显式车轮上方向与前向不可平行"), Index));
			}
		}
		if (static_cast<uint8>(SlotConfig.bProbeModeInherit) > 2)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的探针模式继承枚举值无效"), Index));
		}
		if (static_cast<uint8>(SlotConfig.ProbeModeOverride) > 2)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的探针模式覆盖枚举值无效"), Index));
		}
		if (!FMath::IsFinite(SlotConfig.MaxSlopeAngleOverrideDeg)
			|| SlotConfig.MaxSlopeAngleOverrideDeg < 0.0f || SlotConfig.MaxSlopeAngleOverrideDeg > 90.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的最大坡角覆盖必须在 [0, 90] 度内"), Index));
		}
		if (SlotConfig.ProbeIntervalOverride < -1 || SlotConfig.ProbeIntervalOverride > 1000)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的探测间隔覆盖必须在 [-1, 1000] 内"), Index));
		}
		if (static_cast<uint8>(SlotConfig.SuspensionForcePointMode) > 2)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的悬挂支撑力作用点模式枚举值无效"), Index));
		}
		if (!FMath::IsFinite(SlotConfig.SuspensionForcePointLocalCm.X)
			|| !FMath::IsFinite(SlotConfig.SuspensionForcePointLocalCm.Y)
			|| !FMath::IsFinite(SlotConfig.SuspensionForcePointLocalCm.Z))
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的悬挂支撑力固定点必须为有限向量"), Index));
		}
		if (SlotConfig.SuspensionForcePointMode == ECirrovaSuspensionForcePointMode::FixedBodyPoint)
		{
			const float MaxOffsetCm = 2.0f * FMath::Max(Config.SuspensionMaxLength, 0.0f) * 100.0f;
			const float OffsetCm = static_cast<float>(
				(SlotConfig.SuspensionForcePointLocalCm - Config.MountLocation).Size());
			if (MaxOffsetCm > 0.0f && OffsetCm > MaxOffsetCm)
			{
				return Fail(FString::Printf(
					TEXT("车轮 %d 的悬挂支撑力固定点距挂点不得超限 2×MaxLength（%.1f cm）"),
					Index, MaxOffsetCm));
			}
		}
		if (!FMath::IsFinite(Config.CompressionDamping) || Config.CompressionDamping < 0.0f
			|| !FMath::IsFinite(Config.ReboundDamping) || Config.ReboundDamping < 0.0f
			|| !FMath::IsFinite(Config.SuspensionPreload) || Config.SuspensionPreload < 0.0f
			|| !FMath::IsFinite(Config.BumpStopStiffness) || Config.BumpStopStiffness < 0.0f
			|| !FMath::IsFinite(Config.BumpStopStart) || Config.BumpStopStart < 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的压缩/回弹阻尼、预载或渐进限位参数无效"), Index));
		}
		for (int32 PointIndex = 0; PointIndex < Config.SuspensionCurve.Num(); ++PointIndex)
		{
			const FCirrovaSuspensionCurvePoint& Point = Config.SuspensionCurve[PointIndex];
			if (!FMath::IsFinite(Point.Compression) || Point.Compression < 0.0f
				|| !FMath::IsFinite(Point.StiffnessScale) || Point.StiffnessScale < 0.0f)
			{
				return Fail(FString::Printf(TEXT("车轮 %d 的悬挂刚度曲线采样点 %d 无效"), Index, PointIndex));
			}
		}
		auto ValidateTireCurveConfig = [&Fail, Index](
			const TCHAR* FieldName,
			const TArray<FCirrovaFrictionCurvePoint>& Curve) -> bool
		{
			for (int32 PointIndex = 0; PointIndex < Curve.Num(); ++PointIndex)
			{
				const FCirrovaFrictionCurvePoint& Point = Curve[PointIndex];
				if (!FMath::IsFinite(Point.X) || Point.X < 0.0f || !FMath::IsFinite(Point.Y))
				{
					return Fail(FString::Printf(
						TEXT("车轮 %d 的%s采样点 %d 必须为有限值且 X 非负"),
						Index, FieldName, PointIndex));
				}
				if (PointIndex > 0 && !(Point.X > Curve[PointIndex - 1].X))
				{
					return Fail(FString::Printf(TEXT("车轮 %d 的%s X 必须严格递增"), Index, FieldName));
				}
			}
			return true;
		};
		if (!ValidateTireCurveConfig(TEXT("纵向摩擦曲线"), Config.Tire.LongitudinalFrictionCurve)
			|| !ValidateTireCurveConfig(TEXT("侧向摩擦曲线"), Config.Tire.LateralFrictionCurve))
		{
			return false;
		}
		if (!FMath::IsFinite(Config.SuspensionRestLength) || !FMath::IsFinite(Config.SuspensionMinLength)
			|| !FMath::IsFinite(Config.SuspensionMaxLength)
			|| Config.SuspensionMinLength <= 0.0f
			|| Config.SuspensionMaxLength < Config.SuspensionMinLength
			|| Config.SuspensionRestLength < Config.SuspensionMinLength
			|| Config.SuspensionRestLength > Config.SuspensionMaxLength)
		{
			return Fail(
				FString::Printf(
					TEXT("车轮 %d 的悬挂行程无效：须满足 0 < min ≤ rest ≤ max"),
					Index
				)
			);
		}
	}

	return true;
}

void UCirrovaVehicleComponent::BuildAntiRollBars(
	FCirrovaVehicleRuntime& Runtime,
	const TArray<int32>& ActiveWheelIndices
) const
{
	Runtime.AntiRollBars.Reset();
	TArray<uint64> RegisteredPairs;

	for (int32 Index = 0; Index < AntiRollBars.Num(); ++Index)
	{
		const FCirrovaAntiRollBarConfig& Config = AntiRollBars[Index];
		const int32 IndexA = ActiveWheelIndices.IndexOfByKey(Config.WheelA);
		const int32 IndexB = ActiveWheelIndices.IndexOfByKey(Config.WheelB);
		if (IndexA == INDEX_NONE || IndexB == INDEX_NONE || IndexA == IndexB)
		{
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：防倾杆 %d 的车轮索引无效或不在当前拓扑中，已跳过。"),
				Index
			);
			continue;
		}
		if (!FMath::IsFinite(Config.Stiffness) || Config.Stiffness < 0.0f)
		{
			UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：防倾杆 %d 的刚度无效，已跳过。"), Index);
			continue;
		}
		if (Config.Stiffness <= 0.0f) { continue; }

		const int32 Low = FMath::Min(IndexA, IndexB);
		const int32 High = FMath::Max(IndexA, IndexB);
		const uint64 PairKey = (static_cast<uint64>(High) << 32) | static_cast<uint32>(Low);
		if (RegisteredPairs.Contains(PairKey))
		{
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：防倾杆 %d 重复连接车轮 %d 与 %d，已跳过。"),
				Index,
				Low,
				High
			);
			continue;
		}
		RegisteredPairs.Add(PairKey);

		FCirrovaAntiRollBarRuntime& Bar = Runtime.AntiRollBars.AddDefaulted_GetRef();
		Bar.WheelA = IndexA;
		Bar.WheelB = IndexB;
		Bar.Stiffness = Config.Stiffness;
	}
}


FCirrovaStandardPresetParams UCirrovaVehicleComponent::BuildStandardPresetParams(
	const FCirrovaResolvedVehicleSettings& ResolvedSettings,
	TArray<int32>& OutActiveWheelIndices
) const
{
	FCirrovaStandardPresetParams PresetParams;
	OutActiveWheelIndices.Reset();
	for (int32 ConfigIndex = 0; ConfigIndex < ActiveWheelConfigs.Num(); ++ConfigIndex)
	{
		const bool bEnabled = WheelEnabled.IsValidIndex(ConfigIndex) ? WheelEnabled[ConfigIndex] : true;
		if (bEnabled) { OutActiveWheelIndices.Add(ConfigIndex); }
	}
	const int32 WheelCount = OutActiveWheelIndices.Num();
	if (WheelCount == 0 || ActiveWheelConfigs.IsEmpty() || GearRatios.IsEmpty()) { return PresetParams; }

	constexpr float RpmToRadPerSec = 2.0f * static_cast<float>(PI) / 60.0f;

	struct FAxleBuild
	{
		int32 ConfigIndex = INDEX_NONE;
		TArray<int32> ActiveIndices;
		bool bDriven = false;
		bool bUseDifferential = true;
		float DifferentialMaxTorque = 100.0f;
		float Inertia = 0.5f;
		float TorqueWeight = 1.0f;
		ECirrovaLsdMode LsdMode = ECirrovaLsdMode::FrictionCapacity;
		float LimitedSlipRatio = 1.4f;
		float LeftRightSplit = 0.5f;
	};

	TArray<FAxleBuild> AxleBuilds;
	if (!bTrackedVehicle)
	{
		if (!ActiveAxles.IsEmpty())
		{
			AxleBuilds.SetNum(ActiveAxles.Num());
			for (int32 AxleIndex = 0; AxleIndex < ActiveAxles.Num(); ++AxleIndex)
			{
				const FCirrovaAxleConfig& Config = ActiveAxles[AxleIndex];
				FAxleBuild& Build = AxleBuilds[AxleIndex];
				Build.ConfigIndex = Config.StableId >= 0 ? Config.StableId : AxleIndex;
				Build.bDriven = Config.bDriven;
				Build.bUseDifferential = Config.bUseDifferential;
				Build.DifferentialMaxTorque = Config.DifferentialMaxTorque;
				Build.Inertia = Config.AxleInertia;
				Build.TorqueWeight = Config.TorqueWeight;
				Build.LsdMode = Config.LsdMode;
				Build.LimitedSlipRatio = Config.LimitedSlipRatio;
				Build.LeftRightSplit = Config.LeftRightSplit;
			}
			for (int32 AxleIndex = 0; AxleIndex < ActiveAxles.Num(); ++AxleIndex)
			{
				for (const int32 ConfigIndex : ActiveAxles[AxleIndex].WheelIndices)
				{
					const int32 ActiveIndex = OutActiveWheelIndices.IndexOfByKey(ConfigIndex);
					if (ActiveIndex != INDEX_NONE && !AxleBuilds[AxleIndex].ActiveIndices.Contains(ActiveIndex))
					{
						AxleBuilds[AxleIndex].ActiveIndices.Add(ActiveIndex);
					}
				}
			}
			for (int32 ActiveIndex = 0; ActiveIndex < WheelCount; ++ActiveIndex)
			{
				const FCirrovaWheelConfig& Config = ActiveWheelConfigs[OutActiveWheelIndices[ActiveIndex]];
				if (Config.AxleIndex < 0 || Config.AxleIndex >= AxleBuilds.Num()) { continue; }
				FAxleBuild& Build = AxleBuilds[Config.AxleIndex];
				if (!Build.ActiveIndices.Contains(ActiveIndex)) { Build.ActiveIndices.Add(ActiveIndex); }
			}
		}
		else
		{
			TArray<int32> FrontActive;
			TArray<int32> RearActive;
			for (int32 ActiveIndex = 0; ActiveIndex < WheelCount; ++ActiveIndex)
			{
				const FCirrovaWheelConfig& Config = ActiveWheelConfigs[OutActiveWheelIndices[ActiveIndex]];
				if (Config.MountLocation.X >= 0.0f) { FrontActive.Add(ActiveIndex); }
				else { RearActive.Add(ActiveIndex); }
			}
			bool bDriveFront = ActiveDriveLayout != ECirrovaDriveLayout::RWD && !FrontActive.IsEmpty();
			bool bDriveRear = ActiveDriveLayout != ECirrovaDriveLayout::FWD && !RearActive.IsEmpty();
			if (!bDriveFront && !bDriveRear)
			{
				bDriveFront = !FrontActive.IsEmpty();
				bDriveRear = !RearActive.IsEmpty();
			}
			if (bDriveFront)
			{
				FAxleBuild Build;
				Build.ConfigIndex = 0;
				Build.bDriven = true;
				Build.ActiveIndices = FrontActive;
				Build.bUseDifferential = bUseDifferential;
				Build.DifferentialMaxTorque = FrontDifferentialMaxTorque;
				Build.Inertia = AxleInertia;
				Build.TorqueWeight = 1.0f;
				AxleBuilds.Add(MoveTemp(Build));
			}
			if (bDriveRear)
			{
				FAxleBuild Build;
				Build.ConfigIndex = 1;
				Build.bDriven = true;
				Build.ActiveIndices = RearActive;
				Build.bUseDifferential = bUseDifferential;
				Build.DifferentialMaxTorque = RearDifferentialMaxTorque;
				Build.Inertia = AxleInertia;
				Build.TorqueWeight = 1.0f;
				AxleBuilds.Add(MoveTemp(Build));
			}
		}
	}

	TArray<bool> DrivenWheels;
	DrivenWheels.Init(false, WheelCount);
	if (bTrackedVehicle)
	{
		for (int32 TrackIndex = 0; TrackIndex < Tracks.Num(); ++TrackIndex)
		{
			const FCirrovaTrackConfig& TrackConfig = Tracks[TrackIndex];
			CirrovaTopology::FCirrovaPresetTrack PresetTrack;
			PresetTrack.StableId = TrackConfig.StableId >= 0 ? TrackConfig.StableId : TrackIndex;
			PresetTrack.Side = TrackConfig.TrackSide == ECirrovaTrackSide::Left ? 0 : 1;
			PresetTrack.DifferentialRatio = TrackConfig.DifferentialRatio;
			PresetTrack.InertiaKgM2 = TrackConfig.InertiaKgM2;
			PresetTrack.AngularDamping = TrackConfig.AngularDamping;
			PresetTrack.MaxBrakeTorqueNm = TrackConfig.MaxBrakeTorqueNm;
			const float DrivenRadiusM = ActiveWheelConfigs.IsValidIndex(TrackConfig.DrivenWheelIndex)
				? ActiveWheelConfigs[TrackConfig.DrivenWheelIndex].Radius * 0.01f
				: 0.35f;
			PresetTrack.DrivenRadiusM = FMath::IsFinite(DrivenRadiusM) && DrivenRadiusM > 0.0f
				? DrivenRadiusM
				: 0.35f;
			for (const int32 ConfigIndex : TrackConfig.WheelIndices)
			{
				const int32 ActiveIndex = OutActiveWheelIndices.IndexOfByKey(ConfigIndex);
				if (ActiveIndex == INDEX_NONE) { continue; }
				PresetTrack.ActiveWheelIndices.Add(ActiveIndex);
				const float WheelRadiusM = ActiveWheelConfigs.IsValidIndex(ConfigIndex)
					? ActiveWheelConfigs[ConfigIndex].Radius * 0.01f
					: 0.0f;
				const float Ratio = (FMath::IsFinite(WheelRadiusM) && WheelRadiusM > 0.0f)
					? PresetTrack.DrivenRadiusM / WheelRadiusM
					: 1.0f;
				const float SafeRatio = FMath::IsFinite(Ratio) && Ratio > 0.0f ? Ratio : 1.0f;
				PresetTrack.WheelRatios.Add(SafeRatio);
				if (DrivenWheels.IsValidIndex(ActiveIndex)) { DrivenWheels[ActiveIndex] = true; }
			}
			PresetParams.Tracks.Add(MoveTemp(PresetTrack));
		}
	}
	else
	{
		for (const FAxleBuild& Axle : AxleBuilds)
		{
			if (!Axle.bDriven) { continue; }
			for (const int32 ActiveIndex : Axle.ActiveIndices)
			{
				if (DrivenWheels.IsValidIndex(ActiveIndex)) { DrivenWheels[ActiveIndex] = true; }
			}
		}
	}

	float MaxPrimeOmega = 0.0f;
	if (bUseMotor)
	{
		MaxPrimeOmega = FMath::IsFinite(MotorMaxRPM) && MotorMaxRPM > 0.0f
			? MotorMaxRPM * RpmToRadPerSec
			: 0.0f;
	}
	else
	{
		MaxPrimeOmega = FMath::IsFinite(EngineMaxAngularVelocity)
			? FMath::Max(EngineMaxAngularVelocity, 0.0f)
			: 0.0f;
	}

	for (int32 ActiveIndex = 0; ActiveIndex < WheelCount; ++ActiveIndex)
	{
		const int32 ConfigIndex = OutActiveWheelIndices[ActiveIndex];
		const FCirrovaWheelConfig& Config = ActiveWheelConfigs[ConfigIndex];
		const FCirrovaResolvedWheelSettings* ResolvedWheel = FindResolvedWheelSettingsByConfigIndex(ResolvedSettings, ConfigIndex);
		const float BaseStiffness = ResolvedWheel ? ResolvedWheel->BaseStiffnessNPerM : Config.SuspensionStiffness;
		const float BaseDamping = ResolvedWheel ? ResolvedWheel->BaseDampingNsPerM : Config.SuspensionDamping;
		const float Inertia = Config.Tire.WheelInertiaOverride > 0.0f
			? Config.Tire.WheelInertiaOverride
			: WheelInertia;
		const float OwnLimit = Config.Tire.MaxRotationVelocityRadPerSec > 0.0f
			&& FMath::IsFinite(Config.Tire.MaxRotationVelocityRadPerSec)
			? Config.Tire.MaxRotationVelocityRadPerSec
			: 0.0f;
		float ChainLimit = 0.0f;
		if (DrivenWheels[ActiveIndex])
		{
			float MaxAbsRatio = 0.0f;
			for (const float Ratio : GearRatios)
			{
				if (FMath::IsFinite(Ratio))
				{
					MaxAbsRatio = FMath::Max(MaxAbsRatio, FMath::Abs(Ratio * FinalDriveRatio));
				}
			}
			for (const float Ratio : ReverseGearRatios)
			{
				if (FMath::IsFinite(Ratio))
				{
					MaxAbsRatio = FMath::Max(MaxAbsRatio, FMath::Abs(Ratio * FinalDriveRatio));
				}
			}
			if (MaxPrimeOmega > 0.0f && MaxAbsRatio > 0.0f) { ChainLimit = MaxPrimeOmega * MaxAbsRatio; }
		}
		float EffectiveLimit = 0.0f;
		if (OwnLimit > 0.0f && ChainLimit > 0.0f) { EffectiveLimit = FMath::Min(OwnLimit, ChainLimit); }
		else if (OwnLimit > 0.0f) { EffectiveLimit = OwnLimit; }
		else { EffectiveLimit = ChainLimit; }

		const bool bRear = Config.MountLocation.X < 0.0f;
		const float AxisScale = bRear
			? FMath::Max(RearBrakeTorqueScale, 0.0f)
			: FMath::Max(FrontBrakeTorqueScale, 0.0f);
		const float FootCapacity = Config.Slot.MaxBrakeTorque >= 0.0f
			? Config.Slot.MaxBrakeTorque
			: MaxBrakeTorque * AxisScale;
		const float HandbrakeTorqueRaw = Config.Slot.HandbrakeTorque >= 0.0f
			? Config.Slot.HandbrakeTorque
			: MaxHandbrakeTorque;
		const bool bHandbrakeEnabled = Config.Slot.bHandbrakeEnabled == ECirrovaInheritBool::Inherit
			? (!bHandbrakeRearOnly || bRear)
			: Config.Slot.bHandbrakeEnabled == ECirrovaInheritBool::Enabled;
		const float KnuckleBrakeTorque = bHandbrakeEnabled
			? FMath::Max(FMath::Max(FootCapacity, 0.0f), FMath::Max(HandbrakeTorqueRaw, 0.0f))
			: FMath::Max(FootCapacity, 0.0f);

		CirrovaTopology::FCirrovaPresetWheel Wheel;
		Wheel.ActiveIndex = ActiveIndex;
		Wheel.ConfigIndex = ConfigIndex;
		Wheel.StableId = ResolveConfiguredWheelStableId(ConfigIndex);
		const FVector CoreMount = UEDirectionToCore(Config.MountLocation) * 0.01f;
		Wheel.MountTranslationM = FVector(CoreMount.X, CoreMount.Y, CoreMount.Z);
		Wheel.RadiusM = Config.Radius * 0.01f;
		Wheel.WheelInertia = FMath::Max(Inertia, 0.0f);
		Wheel.FrictionTorque = WheelFrictionTorque;
		Wheel.MaxOmegaRadPerSec = EffectiveLimit;
		Wheel.KnuckleBrakeTorque = KnuckleBrakeTorque;
		Wheel.SuspensionStiffness = BaseStiffness;
		Wheel.SuspensionDamping = BaseDamping;
		Wheel.SuspensionRestLength = Config.SuspensionRestLength;
		Wheel.SuspensionMinLength = Config.SuspensionMinLength;
		Wheel.SuspensionMaxLength = Config.SuspensionMaxLength;
		Wheel.bSteerable = Config.bSteerable;
		PresetParams.Wheels.Add(MoveTemp(Wheel));
	}

	for (const FAxleBuild& Axle : AxleBuilds)
	{
		if (!Axle.bDriven || Axle.ActiveIndices.IsEmpty()) { continue; }
		CirrovaTopology::FCirrovaPresetAxle PresetAxle;
		PresetAxle.StableId = Axle.ConfigIndex;
		PresetAxle.ConfigIndex = Axle.ConfigIndex;
		PresetAxle.bDriven = true;
		PresetAxle.bDifferential = Axle.bUseDifferential;
		PresetAxle.DifferentialMaxTorque = Axle.DifferentialMaxTorque;
		PresetAxle.AxleInertia = Axle.Inertia;
		PresetAxle.TorqueWeight = Axle.TorqueWeight;
		PresetAxle.bSpeedRatioMode = Axle.LsdMode == ECirrovaLsdMode::SpeedRatioMap;
		PresetAxle.LimitedSlipRatio = Axle.LimitedSlipRatio;
		PresetAxle.LeftRightSplit = Axle.LeftRightSplit;
		PresetAxle.ActiveWheelIndices = Axle.ActiveIndices;
		PresetParams.DrivenAxles.Add(MoveTemp(PresetAxle));
	}

	CirrovaTopology::FCirrovaPresetPowerSource PowerSource;
	PowerSource.bUseMotor = bUseMotor;
	PowerSource.EngineMaxTorque = EngineMaxTorque;
	PowerSource.EngineMaxAngularVelocity = EngineMaxAngularVelocity;
	PowerSource.EngineInertia = EngineInertia;
	PowerSource.IdleAngularVelocity = EngineIdleRPM * RpmToRadPerSec;
	PowerSource.IdleTorqueLimit = EngineIdleTorque;
	PowerSource.EngineBrakingTorque = bUseEngineBrakingCurve ? 0.0f : EngineBrakingTorque;
	for (const FCirrovaEngineCurvePoint& Point : EngineTorqueCurve)
	{
		CirrovaTopology::FCirrovaNodeSpec::FTorqueCurvePoint Converted;
		Converted.SpeedRatio = EngineMaxAngularVelocity > KINDA_SMALL_NUMBER
			? Point.RPM * RpmToRadPerSec / EngineMaxAngularVelocity
			: 0.0f;
		Converted.TorqueScale = Point.TorqueScale;
		PowerSource.TorqueCurve.Add(Converted);
	}
	PowerSource.MotorMaxTorque = MotorMaxTorque;
	PowerSource.MotorMaxRPM = MotorMaxRPM;
	PowerSource.MotorInertia = MotorInertia;
	PresetParams.PowerSource = MoveTemp(PowerSource);
	PresetParams.bUseClutch = bUseClutch;
	PresetParams.ClutchMaxTorque = ClutchMaxTorque;
	PresetParams.ForwardRatios = GearRatios;
	PresetParams.ReverseRatios = ReverseGearRatios;
	PresetParams.FinalDriveRatio = FinalDriveRatio;
	PresetParams.GearboxInertia = GearboxInertia;
	PresetParams.bUseCenterDifferential = bUseDifferential;
	PresetParams.CenterDifferentialMaxTorque = CenterDifferentialMaxTorque;
	PresetParams.CenterAxleInertia = CenterAxleInertia;
	PresetParams.bTracked = bTrackedVehicle;
	return PresetParams;
}

FCirrovaVehicleTopologySpec UCirrovaVehicleComponent::BuildStandardVehicleTopology() const
{
	if (bHasExplicitVehicleTopology) { return ExplicitVehicleTopology; }
	if (bDefinitionActive && !IsTestPresetConfiguration() && AcceptedModuleGraph.IsSet())
	{
		TArray<FCirrovaResolvedModuleDefinition> ResolvedDefinitions;
		FString ResolveError;
		if (ResolveModuleDefinitions(*AcceptedModuleGraph, ResolvedDefinitions, ResolveError))
		{
			CirrovaTopologyFromModules::FCirrovaModularTopologyInput Input;
			Input.Document = &AcceptedModuleGraph.GetValue();
			Input.ResolvedDefinitions = &ResolvedDefinitions;
			FCirrovaVehicleTopologySpec ModularSpec;
			TArray<FCirrovaTopologyDiagnostic> Diagnostics;
			if (CirrovaTopologyFromModules::BuildTopologySpec(Input, ModularSpec, Diagnostics))
			{
				return ModularSpec;
			}
		}
	}
	const FCirrovaResolvedVehicleSettings ResolvedSettings = BuildResolvedVehicleSettings(*this);
	TArray<int32> ActiveIndices;
	const FCirrovaStandardPresetParams Params = BuildStandardPresetParams(ResolvedSettings, ActiveIndices);
	return CirrovaTopology::GenerateStandardPreset(Params);
}

bool UCirrovaVehicleComponent::TrySetVehicleTopology(const FCirrovaVehicleTopologySpec& Topology, FString& OutError)
{
	OutError.Reset();
	if (!IsInGameThread())
	{
		OutError = TEXT("只能在游戏线程设置显式拓扑。");
		return false;
	}
	if (Topology.bTracked != bTrackedVehicle)
	{
		OutError = TEXT("显式拓扑的履带标志与组件配置不一致。");
		return false;
	}
	if (Topology.Nodes.IsEmpty())
	{
		OutError = TEXT("显式拓扑为空。");
		return false;
	}
	FCirrovaCompiledTopology Validation;
	const bool bValid = CirrovaTopology::ValidateTopology(
		Topology,
		FCirrovaModuleRegistry::Get().GetHostCapabilities(),
		Validation
	);
	TopologyDiagnostics = Validation.Diagnostics;
	if (!bValid || Validation.HasErrors())
	{
		const FCirrovaTopologyDiagnostic* FirstError = Validation.FirstError();
		OutError = FirstError ? FirstError->Message : FString(TEXT("拓扑校验失败。"));
		if (OutError.IsEmpty()) { OutError = TEXT("拓扑校验失败。"); }
		return false;
	}
	ExplicitVehicleTopology = Topology;
	bHasExplicitVehicleTopology = true;
	return true;
}

void UCirrovaVehicleComponent::ClearVehicleTopology()
{
	ExplicitVehicleTopology = FCirrovaVehicleTopologySpec();
	bHasExplicitVehicleTopology = false;
}

bool UCirrovaVehicleComponent::GetGtPlanForRevision(int64 Revision, FCirrovaGtPlan& OutPlan) const
{
	if (!PlanRevisionHistory.IsValid() || Revision <= 0) { return false; }
	const FCirrovaPlanRevisionLayout* Layout = PlanRevisionHistory->Find(static_cast<uint64>(Revision));
	if (!Layout) { return false; }
	OutPlan = Layout->GtPlan;
	return true;
}

bool UCirrovaVehicleComponent::GetAppliedGtPlan(FCirrovaGtPlan& OutPlan) const
{
	if (!PlanRevisionHistory.IsValid() || !PlanRevisionHistory->HasConfirmation()) { return false; }
	const FCirrovaPlanRevisionLayout* Layout = PlanRevisionHistory->Find(PlanRevisionHistory->GetConfirmedRevision());
	if (!Layout) { return false; }
	OutPlan = Layout->GtPlan;
	return true;
}

int64 UCirrovaVehicleComponent::GetConfirmedModuleRevision() const
{
	return PlanRevisionHistory.IsValid()
		? static_cast<int64>(PlanRevisionHistory->GetConfirmedRevision())
		: 0;
}

bool UCirrovaVehicleComponent::TryGetObservationSample(FName StableKey, FCirrovaObservationSample& OutSample) const
{
	for (const FCirrovaObservationSample& Sample : ObservationCache)
	{
		if (Sample.StableKey == StableKey)
		{
			OutSample = Sample;
			return true;
		}
	}
	return false;
}

bool UCirrovaVehicleComponent::TryGetModuleOutputValue(
	int64 StableId,
	FName Key,
	FCirrovaModuleOutputValue& OutValue
) const
{
	const TArray<FCirrovaModuleOutputValue>* Values = ModuleOutputValueCache.Find(StableId);
	if (!Values) { return false; }
	for (const FCirrovaModuleOutputValue& Value : *Values)
	{
		if (Value.Key == Key)
		{
			OutValue = Value;
			return true;
		}
	}
	return false;
}

FCirrovaPlanRevisionHistory& UCirrovaVehicleComponent::GetPlanRevisionHistory()
{
	if (!PlanRevisionHistory.IsValid())
	{
		PlanRevisionHistory = MakeShared<FCirrovaPlanRevisionHistory>();
		PlanRevisionHistory->SetCapacity(32);
	}
	return *PlanRevisionHistory;
}

void UCirrovaVehicleComponent::ResetPlanRevisionHistory()
{
	GetPlanRevisionHistory().Reset();
}

bool UCirrovaVehicleComponent::RegisterAcceptedPlanLayout(const uint64 Revision)
{
	if (!ModuleAssembly) { return false; }
	FCirrovaPlanRevisionLayout Layout;
	if (!ModuleAssembly->FindRevisionLayout(Revision, Layout)) { return false; }
	Layout.GtPlan.Presentation = GtPresentationEntries;
	GetPlanRevisionHistory().Register(Layout);
	return true;
}

TArray<FCirrovaGtPresentationEntry> UCirrovaVehicleComponent::BuildGtPresentationEntries() const
{
	TArray<FCirrovaGtPresentationEntry> Entries;
	Entries.Reserve(PresentationBindings.Num());
	for (int32 Index = 0; Index < PresentationBindings.Num(); ++Index)
	{
		const FCirrovaPresentationBinding& Binding = PresentationBindings[Index];
		FCirrovaGtPresentationEntry& Entry = Entries.AddDefaulted_GetRef();
		Entry.BindingIndex = Index;
		Entry.BindingName = Binding.BindingName;
		Entry.RoleName = Binding.RoleName;
		Entry.Source = static_cast<uint8>(Binding.Source);
		Entry.TargetKind = static_cast<uint8>(Binding.TargetKind);
		Entry.bEnabled = bPresentationEnabled;
	}
	return Entries;
}

void UCirrovaVehicleComponent::RefreshGtPresentationPlan()
{
	GtPresentationEntries = BuildGtPresentationEntries();
	if (PlanRevisionHistory.IsValid())
	{
		PlanRevisionHistory->UpdatePresentation(GtPresentationEntries);
	}
}

bool UCirrovaVehicleComponent::BuildRuntime(
	FCirrovaVehicleRuntime& Runtime,
	TSharedPtr<FCirrovaModuleAssembly>& OutAssembly,
	FString& OutError,
	const bool bRebuild,
	const bool bLogDiagnostics
)
{
	OutError.Reset();
	if (ActiveWheelConfigs.IsEmpty()) { OutError = TEXT("未配置车轮"); return false; }
	if (GearRatios.IsEmpty()) { OutError = TEXT("未配置变速箱传动比"); return false; }

	// 活跃轮集（WheelEnabled 缺省或越界视为启用）。
	TArray<int32> ActiveWheelIndices;
	for (int32 ConfigIndex = 0; ConfigIndex < ActiveWheelConfigs.Num(); ++ConfigIndex)
	{
		const bool bEnabled = WheelEnabled.IsValidIndex(ConfigIndex) ? WheelEnabled[ConfigIndex] : true;
		if (bEnabled) { ActiveWheelIndices.Add(ConfigIndex); }
	}
	const int32 WheelCount = ActiveWheelIndices.Num();
	if (WheelCount == 0)
	{
		OutError = TEXT("当前没有启用的车轮");
		return false;
	}

	auto Assembly = MakeShared<FCirrovaModuleAssembly>();
	if (!Assembly->GetBase())
	{
		OutError = TEXT("仿真器创建失败");
		return false;
	}
	Assembly->SetInitialRevision(PlanRevisionBase + 1);
	CirrovaContainer::FGraph& Graph = Assembly->GetBase()->Graph();

	constexpr float RpmToRadPerSec = 2.0f * static_cast<float>(PI) / 60.0f;

#pragma region 全局运行态

	Runtime.ChassisMass = ResolveChassisMassKg(ChassisPrimitive.Get());
	if (!FMath::IsFinite(Runtime.ChassisMass) || Runtime.ChassisMass <= 0.0f)
	{
		OutError = TEXT("底盘质量必须为正有限值");
		return false;
	}

	const TSharedPtr<FCirrovaResolvedVehicleSettings> ResolvedSettings =
		MakeShared<FCirrovaResolvedVehicleSettings>(BuildResolvedVehicleSettings(*this));
	FString ResolvedSettingsError;
	if (!::ValidateResolvedSettings(*ResolvedSettings, ResolvedSettingsError))
	{
		OutError = FString::Printf(TEXT("设置解析校验失败：%s"), *ResolvedSettingsError);
		return false;
	}
	Runtime.ResolvedSettings = TSharedPtr<const FCirrovaResolvedVehicleSettings>(ResolvedSettings);
	Runtime.CylinderConvexRadiusFraction = ResolvedSettings->CylinderConvexRadiusFraction;
	Runtime.CylinderConvexSides = ResolvedSettings->CylinderConvexSides;
	Runtime.FrictionCombineMode = static_cast<CirrovaEngine::ECirrovaFrictionCombine>(
		static_cast<uint8>(ResolvedSettings->FrictionCombinePolicy));
	Runtime.FrictionCombinePolicy = ResolvedSettings->FrictionCombinePolicyObject;
	Runtime.TireMaxImpulsePolicy = ResolvedSettings->TireMaxImpulsePolicyObject;
	Runtime.bUseTwoBodyTireConstraint = ResolvedSettings->bUseTwoBodyTireConstraint;
	Runtime.bUseSleepGating = ResolvedSettings->bUseSleepGating;
	Runtime.SleepWheelOmegaThresholdRadPerSec = ResolvedSettings->SleepWheelOmegaThresholdRadPerSec;
	Runtime.bUseImplicitIslandSolve = ResolvedSettings->bUseImplicitIslandSolve;
	Runtime.ActiveProbeInterval = ResolvedSettings->ActiveProbeInterval;
	Runtime.InactiveProbeInterval = ResolvedSettings->InactiveProbeInterval;
	Runtime.PredictionMaxAgeSteps = ResolvedSettings->PredictionMaxAgeSteps;
	Runtime.LeanAssistSettings = CirrovaLeanAssistToEngineSettings(ResolvedSettings->LeanAssist);
	Runtime.LeanTargetWorld = FVector::UpVector;
	Runtime.LeanIntegralRadS = 0.0f;
	Runtime.LeanSampleScratch.reserve(static_cast<size_t>(WheelCount));
	Runtime.LeanMountForwardScratch.reserve(static_cast<size_t>(WheelCount));
	Runtime.AppliedImpulseNmS = FVector::ZeroVector;
	Runtime.LeanAssistTorqueNm = 0.0f;
	Runtime.LeanTargetAngleDeg = 0.0f;
	Runtime.LeanCurrentAngleDeg = 0.0f;
	Runtime.bLeanActive = false;
	Runtime.bLeanSteeringLimited = false;
	Runtime.bLeanControllerEnabled = Runtime.LeanAssistSettings.bEnabled
		&& Runtime.LeanAssistSettings.bEnableLeanController;
	Runtime.bTrackedVehicle = bTrackedVehicle;
	// 动力源构建后按是否存在独立油门通道重新设置。
	Runtime.PowerSourceThrottleValues.Reset();
	Runtime.bEnablePivotTurnSteer = bEnablePivotTurnSteer;
	Runtime.TrackPivotSpeedThresholdMps = TrackPivotSpeedThresholdMps;
	Runtime.TrackPivotRatio = TrackPivotRatio;
	Runtime.TrackLeftRatio = 1.0f;
	Runtime.TrackRightRatio = 1.0f;
	Runtime.bHasTrackRatios = false;
	Runtime.TrackedEngineOmega = 0.0f;
	Runtime.TrackedEngineRPM = 0.0f;
	Runtime.Tracks.Reset();
	Runtime.TrackPairLeftRatioPort = CirrovaContainer::FPortId{};
	Runtime.TrackPairRightRatioPort = CirrovaContainer::FPortId{};
	Runtime.HookStepIndex = 0;
	Runtime.HookCommandBuffers.SetNum(ResolvedSettings->StepHooks.Num());
	for (FCirrovaCommandBuffer& Buffer : Runtime.HookCommandBuffers)
	{
		Buffer.SetBudget(64);
	}
	Runtime.ProbeStepCounter = 0;
	Runtime.bProbeActive = true;
	Runtime.bHasProbeSchedulerState = false;
	Runtime.bPreviousProbeActive = true;
	Runtime.PreviousActiveProbeInterval = Runtime.ActiveProbeInterval;
	Runtime.PreviousInactiveProbeInterval = Runtime.InactiveProbeInterval;
	Runtime.FullProbeCount = 0;
	Runtime.PredictionCount = 0;
	Runtime.SkippedNoContactCount = 0;
	Runtime.PredictionInvalidatedCount = 0;
	Runtime.CylinderProbeFallbackCount = 0;
	Runtime.PendingConstraintState.Reset();
	Runtime.PersistentStateRestoredCount = 0;
	Runtime.PersistentStateRejectedCount = 0;
	Runtime.bNativeSuspensionDisabledByForcePoint = false;
	Runtime.LeanAssistLinearImpulseNs = FVector::ZeroVector;
	Runtime.bLeanAssistLinearCompensated = false;
	Runtime.HookShaftCommandBuffers.SetNum(ResolvedSettings->StepHooks.Num());
	for (FCirrovaVehicleStepHookShaftCommands& Buffer : Runtime.HookShaftCommandBuffers)
	{
		Buffer.SetBudget(64);
	}
	Assembly->SetImplicitIslandSolveEnabled(Runtime.bUseImplicitIslandSolve);
	Runtime.TirePolicyRejectedCount = 0;
	Runtime.LastShiftGateEngineRPM = 0.0f;
	Runtime.bHasLastShiftGateEngineRPM = false;
	Runtime.EffectiveWorldUp = FVector(0.0f, 0.0f, 1.0f);
	Runtime.bGravityOverrideActive = false;
	Runtime.bHasRecordedGravityState = false;
	Runtime.bUseStabilityConstraint = false;
	Runtime.StabilityConstraintIndex = INDEX_NONE;

	Runtime.MaxSteeringAngle = FMath::DegreesToRadians(MaxSteeringAngle);
	Runtime.MaxPitchRollCos = MaxPitchRollAngle > 0.0f
		? FMath::Cos(FMath::DegreesToRadians(FMath::Clamp(MaxPitchRollAngle, 1.0f, 179.0f)))
		: -1.0f;
	Runtime.TireFriction = TireFriction;
	Runtime.TireLateralFrictionScale = TireLateralFrictionScale;
	Runtime.TireStaticFrictionScale = TireStaticFrictionScale;
	Runtime.TireLateralStiffness = TireLateralStiffness;
	Runtime.TireLoadSensitivity = TireLoadSensitivity;
	Runtime.TireReferenceLoad = TireReferenceLoad;
	Runtime.TireRollingResistance = TireRollingResistance;
	Runtime.WheelInertia = WheelInertia;
	Runtime.bEnableABS = bEnableABS;
	Runtime.bEnableTCS = bEnableTCS;
	Runtime.SteeringType = SteeringType;
	Runtime.SteeringAngleRatio = FMath::IsFinite(SteeringAngleRatio) ? SteeringAngleRatio : 0.7f;
	Runtime.SteeringRiseRateRad = FMath::DegreesToRadians(FMath::Max(SteeringRiseRateDegPerSec, 0.0f));
	Runtime.SteeringFallRateRad = FMath::DegreesToRadians(FMath::Max(SteeringFallRateDegPerSec, 0.0f));
	Runtime.SelfAligningGainDegPerNs = FMath::Max(SelfAligningTorqueGainDegPerNs, 0.0f);
	Runtime.SteeringRateLimitRad = FMath::DegreesToRadians(FMath::Max(SteeringRateLimit, 0.0f));
	Runtime.SpeedSteeringCurve.clear();
	Runtime.SpeedSteeringCurve.reserve(static_cast<size_t>(SpeedSteeringCurve.Num()));
	for (const FCirrovaSpeedSteeringPoint& Point : SpeedSteeringCurve)
	{
		CirrovaEngine::FCirrovaSpeedSteeringPoint Converted;
		Converted.SpeedKmh = Point.SpeedKmh;
		Converted.Scale = FMath::Clamp(Point.Scale, 0.0f, 2.0f);
		Runtime.SpeedSteeringCurve.push_back(Converted);
	}
	Runtime.ABSSlipThreshold = ABSSlipThreshold;
	Runtime.ABSReleaseThreshold = ABSReleaseThreshold;
	Runtime.ABSReleaseRate = ABSReleaseRate;
	Runtime.ABSApplyRate = ABSApplyRate;
	Runtime.ABSMinSpeed = ABSMinSpeed;
	Runtime.TCSSlipThreshold = TCSSlipThreshold;
	Runtime.TCSReleaseRate = TCSReleaseRate;
	Runtime.MaxHandbrakeTorque = FMath::Max(MaxHandbrakeTorque, 0.0f);
	Runtime.bHandbrakeRearOnly = bHandbrakeRearOnly;
	Runtime.AutoHandbrakeVelocityThresholdMps = FMath::Max(AutoHandbrakeVelocityThresholdMps, 0.0f);
	Runtime.DefaultSurfaceFriction = FMath::Clamp(DefaultSurfaceFriction, 0.0f, 2.0f);
	Runtime.SuspensionBottomOutTolerance = FMath::Max(SuspensionBottomOutTolerance, 0.0f);
	Runtime.SlipStartAngleRad = FMath::DegreesToRadians(FMath::Max(SlipStartAngleDeg, 0.0f));
	Runtime.SlipStopAngleRad = FMath::DegreesToRadians(FMath::Max(SlipStopAngleDeg, 0.0f));
	Runtime.SlipStartRatio = FMath::Max(SlipStartRatio, 0.0f);
	Runtime.SlipStopRatio = FMath::Max(SlipStopRatio, 0.0f);
	Runtime.bUseEngineBrakingCurve = bUseEngineBrakingCurve;
	Runtime.EngineIdleAngularVelocity = EngineIdleRPM * RpmToRadPerSec;
	Runtime.bEnableTorqueVectoring = bEnableTorqueVectoring;
	Runtime.TorqueVectoringStrength = FMath::Max(TorqueVectoringStrength, 0.0f);
	Runtime.EngineBrakingCurve.Reset(EngineBrakingCurve.Num());
	for (const FCirrovaEngineBrakingPoint& Point : EngineBrakingCurve)
	{
		FCirrovaEngineBrakingRuntimePoint& RuntimePoint = Runtime.EngineBrakingCurve.AddDefaulted_GetRef();
		RuntimePoint.RPM = Point.RPM;
		RuntimePoint.Torque = Point.Torque;
	}
	Runtime.EngineBrakingCurve.Sort(
		[](const FCirrovaEngineBrakingRuntimePoint& A, const FCirrovaEngineBrakingRuntimePoint& B)
		{
			return A.RPM < B.RPM;
		}
	);
	Runtime.bAllowPhysicsSleep = bAllowPhysicsSleep;
	Runtime.bForceSuspensionFallback = bForceSuspensionFallback;
	Runtime.TireRelaxationLength = TireRelaxationLength;
	Runtime.bEnableAerodynamics = bEnableAerodynamics;
	Runtime.AeroAirDensity = AirDensity;
	Runtime.AeroDragCoefficient = DragCoefficient;
	Runtime.AeroFrontalArea = FrontalArea;
	Runtime.AeroDownforceCoefficient = DownforceCoefficient;
	Runtime.AeroCenterOfPressure = AeroCenterOfPressure;
	Runtime.AeroXAxisMultiplier = FMath::Max(AeroXAxisMultiplier, 0.0f);
	Runtime.AeroYAxisMultiplier = FMath::Max(AeroYAxisMultiplier, 0.0f);
	Runtime.AeroAngularDamping = FMath::Max(AeroAngularDamping, 0.0f);
	Runtime.AeroMinSpeed = FMath::Max(AeroMinSpeed, 0.0f);
	Runtime.bOverrideBodyDamping = bOverrideBodyDamping;
	Runtime.BodyLinearDamping = FMath::Max(BodyLinearDamping, 0.0f);
	Runtime.BodyAngularDamping = FMath::Max(BodyAngularDamping, 0.0f);
	Runtime.bNeverSleep = bNeverSleep;
	Runtime.bKeepAwake = bKeepVehicleAwake;
	Runtime.TimeDilation = 1.0f;
	Runtime.AppliedRevision = 0;
	Runtime.CommandBuffer.Reserve(Runtime.CommandBuffer.GetBudget());

#pragma endregion

#pragma region 传动配置

	FCirrovaDrivetrainConfig Drivetrain;
	Drivetrain.bUseMotor = bUseMotor;
	Drivetrain.EngineMaxTorque = EngineMaxTorque;
	Drivetrain.EngineMaxOmega = EngineMaxAngularVelocity;
	Drivetrain.EngineInertia = bUseMotor ? FMath::Max(MotorInertia, 0.0001f) : EngineInertia;
	Drivetrain.EngineIdleOmega = Runtime.EngineIdleAngularVelocity;
	Drivetrain.EngineIdleTorque = EngineIdleTorque;
	Drivetrain.bUseEngineBrakingCurve = bUseEngineBrakingCurve;
	Drivetrain.IdleCreepTorqueRatio = FMath::Clamp(EngineIdleCreepTorqueRatio, 0.0f, 1.0f);
	Drivetrain.RevUpRateRadPerSec2 = FMath::Max(EngineRevUpRateRPM, 0.0f) * RpmToRadPerSec;
	Drivetrain.RevDownRateRadPerSec2 = FMath::Max(EngineRevDownRateRPM, 0.0f) * RpmToRadPerSec;
	Drivetrain.RevLimitSoftBand = FMath::Clamp(EngineRevLimitSoftBand, 0.0f, 0.5f);
	Drivetrain.OverRevBrakeScale = FMath::Max(EngineOverRevBrakeScale, 0.0f);
	Drivetrain.bClampEngineMaxOmega = bClampEngineMaxOmega;
	for (const FCirrovaEngineCurvePoint& Point : EngineTorqueCurve)
	{
		const float Ratio = EngineMaxAngularVelocity > KINDA_SMALL_NUMBER
			? Point.RPM * RpmToRadPerSec / EngineMaxAngularVelocity
			: 0.0f;
		Drivetrain.TorqueCurve.emplace_back(Ratio, Point.TorqueScale);
	}
	for (const FCirrovaEngineBrakingPoint& Point : EngineBrakingCurve)
	{
		Drivetrain.EngineBrakingCurve.emplace_back(Point.RPM, Point.Torque);
	}
	Drivetrain.MotorMaxTorque = MotorMaxTorque;
	Drivetrain.MotorMaxRPM = MotorMaxRPM;
	Drivetrain.MotorInertia = MotorInertia;
	Drivetrain.bUseClutch = bUseClutch;
	Drivetrain.ClutchMaxTorque = ClutchMaxTorque;
	Drivetrain.ClutchStrength = ClutchStrength;
	Drivetrain.ForwardRatios.assign(GearRatios.GetData(), GearRatios.GetData() + GearRatios.Num());
	Drivetrain.ReverseRatios.assign(ReverseGearRatios.GetData(), ReverseGearRatios.GetData() + ReverseGearRatios.Num());
	Drivetrain.FinalDriveRatio = FinalDriveRatio;
	Drivetrain.TransmissionType = TransmissionType == ECirrovaTransmissionType::Automatic ? 1 : 0;
	Drivetrain.ShiftUpRPMRatio = ShiftUpRPMRatio;
	Drivetrain.ShiftDownRPMRatio = ShiftDownRPMRatio;
	Drivetrain.GearChangeTime = GearChangeTime;
	Drivetrain.GearHysteresisTime = GearHysteresisTime;
	Drivetrain.ClutchReleaseTime = ResolvedSettings->ClutchReleaseTime;
	Drivetrain.ShiftLatencyTime = ResolvedSettings->ShiftLatencyTime;
	Drivetrain.bUseShiftGates = ResolvedSettings->bUseShiftGates;
	Drivetrain.ShiftUpSlipGateThreshold = ResolvedSettings->ShiftUpSlipGateThreshold;
	Drivetrain.EngineAngularDamping = ResolvedSettings->EngineAngularDamping;
	Drivetrain.TransmissionEfficiency = TransmissionEfficiency;
	Drivetrain.bAutoReverse = bAutoReverse;
	Drivetrain.bAutoReverseFromBrake = bAutoReverseFromBrake;
	Drivetrain.AutoStartThrottleThreshold = AutoStartThrottleThreshold;
	Drivetrain.AutoReverseSpeedThreshold = AutoReverseSpeedThreshold;
	Runtime.Drivetrain.Configure(Drivetrain);

#pragma endregion

#pragma region 逐轮预计算

	Runtime.MaxBrakeTorquePerWheel.SetNum(WheelCount);
	Runtime.KnuckleBrakeTorquePerWheel.SetNum(WheelCount);
	Runtime.HandbrakeTorquePerWheel.SetNum(WheelCount);
	Runtime.AutoHandbrakeTorquePerWheel.SetNum(WheelCount);
	Runtime.HandbrakeEnabledPerWheel.SetNum(WheelCount);
	Runtime.AutoHandbrakeEnabledPerWheel.SetNum(WheelCount);
	Runtime.ABSEnabledPerWheel.SetNum(WheelCount);
	Runtime.TCSEnabledPerWheel.SetNum(WheelCount);
	Runtime.BrakeSignalPorts.SetNum(WheelCount);
	Runtime.SteeringSignalPorts.SetNum(WheelCount);
	Runtime.ABSModulation.Init(1.0f, WheelCount);
	Runtime.DrivenWheels.Init(false, WheelCount);

	const auto ResolveInheritBool = [](const ECirrovaInheritBool Value, const bool bGlobal) -> bool
	{
		if (Value == ECirrovaInheritBool::Inherit) { return bGlobal; }
		return Value == ECirrovaInheritBool::Enabled;
	};

	bool bPerWheelSteeringState = SteeringRiseRateDegPerSec > 0.0f
		|| SteeringFallRateDegPerSec > 0.0f
		|| SelfAligningTorqueGainDegPerNs > 0.0f;

	for (int32 ActiveIndex = 0; ActiveIndex < WheelCount; ++ActiveIndex)
	{
		const FCirrovaWheelConfig& Config = ActiveWheelConfigs[ActiveWheelIndices[ActiveIndex]];
		const bool bRear = Config.MountLocation.X < 0.0f;
		const float AxisScale = bRear
			? FMath::Max(RearBrakeTorqueScale, 0.0f)
			: FMath::Max(FrontBrakeTorqueScale, 0.0f);
		const float FootCapacity = Config.Slot.MaxBrakeTorque >= 0.0f
			? Config.Slot.MaxBrakeTorque
			: MaxBrakeTorque * AxisScale;
		Runtime.MaxBrakeTorquePerWheel[ActiveIndex] = FMath::Max(FootCapacity, 0.0f);

		const bool bHandbrakeEnabled = Config.Slot.bHandbrakeEnabled == ECirrovaInheritBool::Inherit
			? (!bHandbrakeRearOnly || bRear)
			: Config.Slot.bHandbrakeEnabled == ECirrovaInheritBool::Enabled;
		Runtime.HandbrakeEnabledPerWheel[ActiveIndex] = bHandbrakeEnabled ? 1 : 0;
		const float HandbrakeTorque = Config.Slot.HandbrakeTorque >= 0.0f
			? Config.Slot.HandbrakeTorque
			: MaxHandbrakeTorque;
		Runtime.HandbrakeTorquePerWheel[ActiveIndex] = FMath::Max(HandbrakeTorque, 0.0f);
		Runtime.KnuckleBrakeTorquePerWheel[ActiveIndex] = bHandbrakeEnabled
			? FMath::Max(FootCapacity, Runtime.HandbrakeTorquePerWheel[ActiveIndex])
			: FMath::Max(FootCapacity, 0.0f);

		const bool bAutoEnabled = ResolveInheritBool(Config.Slot.bAutoHandbrakeEnabled, bEnableAutoHandbrake);
		Runtime.AutoHandbrakeEnabledPerWheel[ActiveIndex] = bAutoEnabled ? 1 : 0;
		const float AutoTorque = Config.Slot.AutoHandbrakeTorque >= 0.0f
			? Config.Slot.AutoHandbrakeTorque
			: (Config.Slot.HandbrakeTorque >= 0.0f ? Config.Slot.HandbrakeTorque : MaxHandbrakeTorque);
		Runtime.AutoHandbrakeTorquePerWheel[ActiveIndex] = FMath::Max(AutoTorque, 0.0f);

		Runtime.ABSEnabledPerWheel[ActiveIndex] =
			ResolveInheritBool(Config.Slot.bABSEnabled, bEnableABS) ? 1 : 0;
		Runtime.TCSEnabledPerWheel[ActiveIndex] =
			ResolveInheritBool(Config.Slot.bTCSEnabled, bEnableTCS) ? 1 : 0;

		if (Config.Slot.SteeringRiseRateDegPerS > 0.0f
			|| Config.Slot.SteeringFallRateDegPerS > 0.0f
			|| Config.Slot.SelfAligningTorqueGainDegPerNs > 0.0f)
		{
			bPerWheelSteeringState = true;
		}
	}
	Runtime.bUsePerWheelSteeringState = bPerWheelSteeringState;

#pragma endregion

#pragma region 拓扑与动力布局

	TArray<int32> PresetActiveIndices;
	FCirrovaStandardPresetParams PresetParams;
	if (IsTestPresetConfiguration())
	{
		PresetParams = BuildStandardPresetParams(*ResolvedSettings, PresetActiveIndices);
		if (PresetActiveIndices.Num() != WheelCount)
		{
			OutError = TEXT("活跃轮配置不一致");
			return false;
		}
	}
	if (bTrackedVehicle)
	{
		if (PresetParams.Tracks.Num() != 2)
		{
			OutError = TEXT("履带载具需要恰好 2 条履带");
			return false;
		}
		Runtime.Tracks.Reset();
		Runtime.Tracks.Reserve(PresetParams.Tracks.Num());
		for (int32 TrackIndex = 0; TrackIndex < PresetParams.Tracks.Num(); ++TrackIndex)
		{
			const CirrovaTopology::FCirrovaPresetTrack& PresetTrack = PresetParams.Tracks[TrackIndex];
			FCirrovaTrackRuntime TrackRt;
			TrackRt.StableId = PresetTrack.StableId;
			TrackRt.Side = PresetTrack.Side == 0 ? ECirrovaTrackSide::Left : ECirrovaTrackSide::Right;
			TrackRt.ConfigIndex = TrackIndex;
			TrackRt.DifferentialRatio = PresetTrack.DifferentialRatio;
			TrackRt.InertiaKgM2 = PresetTrack.InertiaKgM2;
			TrackRt.AngularDamping = PresetTrack.AngularDamping;
			TrackRt.MaxBrakeTorqueNm = PresetTrack.MaxBrakeTorqueNm;
			TrackRt.DrivenRadiusM = PresetTrack.DrivenRadiusM;
			TrackRt.ActiveWheelIndices = PresetTrack.ActiveWheelIndices;
			TrackRt.WheelRatios = PresetTrack.WheelRatios;
			if (TrackRt.ActiveWheelIndices.IsEmpty())
			{
				OutError = FString::Printf(TEXT("履带 %d 没有活跃车轮"), TrackIndex);
				return false;
			}
			Runtime.Tracks.Add(MoveTemp(TrackRt));
		}
	}

	TArray<int32> PresetWheelStableIds;
	PresetWheelStableIds.SetNum(WheelCount);
	for (int32 ActiveIndex = 0; ActiveIndex < WheelCount; ++ActiveIndex)
	{
		PresetWheelStableIds[ActiveIndex] = ResolveConfiguredWheelStableId(ActiveWheelIndices[ActiveIndex]);
	}

	FCirrovaModuleGraphDocument EmptyGraphDocument;
	EmptyGraphDocument.AssemblyId = 1;
	const FCirrovaModuleGraphDocument& ModuleDocument = AcceptedModuleGraph.IsSet()
		? AcceptedModuleGraph.GetValue()
		: EmptyGraphDocument;
	TArray<FCirrovaResolvedModuleDefinition> ResolvedDefinitions;
	FString Error;
	if (!ResolveModuleDefinitions(ModuleDocument, ResolvedDefinitions, Error))
	{
		OutError = Error.StartsWith(TEXT("模块定义解析失败"))
			? Error
			: FString::Printf(TEXT("模块定义解析失败：%s"), *Error);
		return false;
	}

	const bool bAppendTopologyDiagnostics = !bHasExplicitVehicleTopology && !IsTestPresetConfiguration();
	FCirrovaVehicleTopologySpec TopologySpec;
	if (bHasExplicitVehicleTopology)
	{
		TopologySpec = ExplicitVehicleTopology;
	}
	else if (IsTestPresetConfiguration())
	{
		TopologySpec = CirrovaTopology::GenerateStandardPreset(PresetParams);
	}
	else
	{
		CirrovaTopologyFromModules::FCirrovaModularTopologyInput TopologyInput;
		TopologyInput.Document = &ModuleDocument;
		TopologyInput.ResolvedDefinitions = &ResolvedDefinitions;
		FCirrovaVehicleTopologySpec GeneratedSpec;
		TArray<FCirrovaTopologyDiagnostic> GeneratedDiagnostics;
		if (!CirrovaTopologyFromModules::BuildTopologySpec(TopologyInput, GeneratedSpec, GeneratedDiagnostics))
		{
			TopologyDiagnostics = MoveTemp(GeneratedDiagnostics);
			OutError.Reset();
			for (const FCirrovaTopologyDiagnostic& Diagnostic : TopologyDiagnostics)
			{
				if (Diagnostic.IsError())
				{
					OutError = Diagnostic.Message;
					break;
				}
			}
			if (OutError.IsEmpty()) { OutError = TEXT("模块化拓扑编译失败"); }
			return false;
		}
		TopologySpec = MoveTemp(GeneratedSpec);
		TopologyDiagnostics = MoveTemp(GeneratedDiagnostics);
	}
	if (bHasExplicitVehicleTopology && TopologySpec.bTracked != bTrackedVehicle)
	{
		OutError = TEXT("显式拓扑的履带标志与组件配置不一致");
		return false;
	}

	FCirrovaCompiledTopology Compiled;
	const uint64 HostCapabilities = FCirrovaModuleRegistry::Get().GetHostCapabilities();
	// BuildRuntime 的模块装配随后会在同一图上完整编译；此处不重复编译以保持构建耗时与旧路径一致。
	if (!CirrovaTopology::CompileTopology(TopologySpec, Graph, HostCapabilities, Compiled, false) || !Compiled.bSuccess)
	{
		if (bAppendTopologyDiagnostics)
		{
			TopologyDiagnostics.Append(Compiled.Diagnostics);
		}
		else
		{
			TopologyDiagnostics = Compiled.Diagnostics;
		}
		const FCirrovaTopologyDiagnostic* FirstError = Compiled.FirstError();
		OutError = FirstError && !FirstError->Message.IsEmpty()
			? FString::Printf(TEXT("拓扑编译失败：%s"), *FirstError->Message)
			: FString(TEXT("拓扑编译失败"));
		return false;
	}
	if (bAppendTopologyDiagnostics)
	{
		TopologyDiagnostics.Append(Compiled.Diagnostics);
	}
	else
	{
		TopologyDiagnostics = Compiled.Diagnostics;
	}
	Assembly->SetTopologyPorts(Compiled.PortIds);

	Runtime.ThrottleSignalPort = Compiled.Port(FName(TEXT("Cockpit")), FName(TEXT("throttle")));
	Runtime.GearSignalPort = Compiled.Port(FName(TEXT("Cockpit")), FName(TEXT("gear")));
	Runtime.ClutchEngagePort = Compiled.Port(FName(TEXT("Clutch")), FName(TEXT("engage")));
	Runtime.EngineShaftPort = Compiled.PrimaryTachometerPort;
	Runtime.PowerSources.Reset();
	Runtime.ThrottleSignalPorts.Reset();
	for (int32 SourceIndex = 0; SourceIndex < Compiled.PowerSourceNodes.Num(); ++SourceIndex)
	{
		const FName NodeName = Compiled.PowerSourceNodes[SourceIndex];
		bool bMotorSource = false;
		FName ControlChannel = NAME_None;
		FName EnableChannel = NAME_None;
		for (const CirrovaTopology::FCirrovaNodeSpec& NodeSpec : TopologySpec.Nodes)
		{
			if (NodeSpec.StableId == NodeName)
			{
				bMotorSource = NodeSpec.Kind == CirrovaTopology::ENodeKind::Motor;
				ControlChannel = NodeSpec.ControlChannel;
				EnableChannel = NodeSpec.EnableChannel;
				break;
			}
		}
		FCirrovaPowerSourceRuntime Source;
		Source.NodeStableId = NodeName;
		Source.Role = Compiled.PowerSourceRoles.IsValidIndex(SourceIndex)
			? Compiled.PowerSourceRoles[SourceIndex]
			: NAME_None;
		Source.bMotor = bMotorSource;
		Source.ShaftPort = Compiled.Port(NodeName, FName(TEXT("shaft")));
		Source.ThrottlePort = Compiled.Port(NodeName, FName(TEXT("throttle")));
		Source.ThrottleChannel = ControlChannel;
		Source.EnableChannel = EnableChannel;
		if (Source.ThrottlePort.IsValid()) { Runtime.ThrottleSignalPorts.Add(Source.ThrottlePort); }
		Runtime.PowerSources.Add(Source);
	}
	Runtime.bPerPowerSourceThrottle = Runtime.PowerSources.ContainsByPredicate([](const FCirrovaPowerSourceRuntime& Source)
	{
		return !Source.ThrottleChannel.IsNone() && Source.ThrottleChannel != CirrovaInput::Throttle();
	});
	Runtime.bDrivetrainTorqueInjectionEnabled = Compiled.bHasGearbox;
	// 全局油门写入各动力源输入；驾驶舱油门端口存在时一并写入。
	if (!Runtime.bPerPowerSourceThrottle && Runtime.ThrottleSignalPort.IsValid()
		&& !Runtime.ThrottleSignalPorts.Contains(Runtime.ThrottleSignalPort))
	{
		Runtime.ThrottleSignalPorts.Add(Runtime.ThrottleSignalPort);
	}

	Runtime.DrivenWheels.Init(false, WheelCount);
	for (int32 ActiveIndex = 0; ActiveIndex < WheelCount; ++ActiveIndex)
	{
		const FName WheelNodeName(*FString::Printf(TEXT("Wheel.%d"), PresetWheelStableIds[ActiveIndex]));
		Runtime.DrivenWheels[ActiveIndex] = Compiled.DrivenWheelNodes.Contains(WheelNodeName);
	}
	if (!bTrackedVehicle)
	{
		for (int32 ActiveIndex = 0; ActiveIndex < WheelCount; ++ActiveIndex)
		{
			const FName KnuckleNodeName(*FString::Printf(TEXT("Knuckle.%d"), PresetWheelStableIds[ActiveIndex]));
			Runtime.SteeringSignalPorts[ActiveIndex] = Compiled.Port(KnuckleNodeName, FName(TEXT("steering")));
			Runtime.BrakeSignalPorts[ActiveIndex] = Compiled.Port(KnuckleNodeName, FName(TEXT("brake")));
		}
	}
	if (bTrackedVehicle)
	{
		Runtime.TrackPairLeftRatioPort = Compiled.Port(FName(TEXT("TrackPair")), FName(TEXT("left_ratio")));
		Runtime.TrackPairRightRatioPort = Compiled.Port(FName(TEXT("TrackPair")), FName(TEXT("right_ratio")));
		for (FCirrovaTrackRuntime& Track : Runtime.Tracks)
		{
			const FName TrackNodeName(*FString::Printf(TEXT("Track.%d"), Track.StableId));
			Track.DrivePort = Compiled.Port(TrackNodeName, FName(TEXT("drive")));
			Track.BrakePort = Compiled.Port(TrackNodeName, FName(TEXT("brake")));
			Track.WheelPorts.Reset();
			for (int32 WheelPortIndex = 0; WheelPortIndex < Track.ActiveWheelIndices.Num(); ++WheelPortIndex)
			{
				const FName WheelPortName(*FString::Printf(TEXT("wheel%d"), WheelPortIndex));
				Track.WheelPorts.Add(Compiled.Port(TrackNodeName, WheelPortName));
			}
			if (!Track.DrivePort.IsValid() || !Track.BrakePort.IsValid()
				|| Track.WheelPorts.Num() != Track.ActiveWheelIndices.Num())
			{
				OutError = FString::Printf(TEXT("履带 %d 端口读取失败"), Track.StableId);
				return false;
			}
		}
	}

	const uint64 PlannedWheelLayoutId = FCirrovaRoleBindingResolver::ComputeWheelLayoutId(
		PresetWheelStableIds,
		ActiveWheelIndices
	);

	RebuildEffectiveBehaviorTemplates();

	FCirrovaGtPlan BaseGtPlan;
	BaseGtPlan.LayoutId = PlannedWheelLayoutId;
	BaseGtPlan.Observations = Compiled.Observations;
	BaseGtPlan.Outputs = Compiled.Outputs;
	BaseGtPlan.Presentation = BuildGtPresentationEntries();
	BaseGtPlan.Behaviors = BuildGameplayBehaviorSlots();
	Assembly->SetBaseTopologyPlan(BaseGtPlan, Compiled.PtSampleBindings);

	TArray<CirrovaContainer::FNodeId> SuspensionNodes;
	TArray<CirrovaContainer::FNodeId> KnuckleNodes;
	TArray<CirrovaContainer::FNodeId> WheelNodes;
	SuspensionNodes.Reserve(WheelCount);
	KnuckleNodes.Reserve(WheelCount);
	WheelNodes.Reserve(WheelCount);
	for (int32 ActiveIndex = 0; ActiveIndex < WheelCount; ++ActiveIndex)
	{
		const FName SuspensionName(*FString::Printf(TEXT("Suspension.%d"), PresetWheelStableIds[ActiveIndex]));
		const FName KnuckleName(*FString::Printf(TEXT("Knuckle.%d"), PresetWheelStableIds[ActiveIndex]));
		const FName WheelName(*FString::Printf(TEXT("Wheel.%d"), PresetWheelStableIds[ActiveIndex]));
		const CirrovaContainer::FNodeId SuspensionNode = Compiled.Node(SuspensionName);
		const CirrovaContainer::FNodeId KnuckleNode = Compiled.Node(KnuckleName);
		const CirrovaContainer::FNodeId WheelNode = Compiled.Node(WheelName);
		if (!SuspensionNode.IsValid() || !KnuckleNode.IsValid() || !WheelNode.IsValid())
		{
			OutError = FString::Printf(TEXT("车轮 %d 的空间节点缺失"), PresetWheelStableIds[ActiveIndex]);
			return false;
		}
		SuspensionNodes.Add(SuspensionNode);
		KnuckleNodes.Add(KnuckleNode);
		WheelNodes.Add(WheelNode);
	}

	Runtime.RotationStatePorts.Reset();
	for (const CirrovaTopology::FCirrovaRotationAliasSpec& Alias : Compiled.RotationAliases)
	{
		const CirrovaContainer::FPortId AliasPort = Compiled.Port(Alias.Node, Alias.Port);
		if (!AliasPort.IsValid()) { continue; }
		FCirrovaRotationStatePort Binding;
		Binding.StableKey = Alias.StableKey;
		Binding.Port = AliasPort;
		Runtime.RotationStatePorts.Add(MoveTemp(Binding));
	}

#pragma endregion

	const bool bStartup = !bRebuild;
	const bool bAccepted = Assembly->Submit(ModuleDocument, ResolvedDefinitions, bStartup, Error);
	if (!bAccepted)
	{
		OutError = FString::Printf(TEXT("模块装配失败：%s"), *Error);
		return false;
	}
	Runtime.Graph = Assembly->GetPlan();
	if (!Runtime.Graph || !Runtime.Graph->Simulator)
	{
		OutError = TEXT("编译计划无效");
		return false;
	}
	Runtime.Graph->Simulator->SetImplicitIslandSolveEnabled(Runtime.bUseImplicitIslandSolve);
	Runtime.AppliedRevision = Runtime.Graph->Revision;
	Runtime.AppliedTriggerLevels.Init(0.0f, Runtime.Graph->TriggerSourcePorts.Num());
	Runtime.CommandBuffer.Reserve(Runtime.Graph->Effectors.Num());
	if (!ReadSpatialLinks(Runtime, SuspensionNodes, KnuckleNodes, WheelNodes, ActiveWheelIndices)
		|| Runtime.Wheels.Num() != WheelCount)
	{
		OutError = TEXT("空间装配读取失败");
		return false;
	}
	{
		TArray<int32> LayoutStableIds;
		TArray<int32> LayoutConfigIndices;
		LayoutStableIds.Reserve(Runtime.Wheels.Num());
		LayoutConfigIndices.Reserve(Runtime.Wheels.Num());
		for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
		{
			LayoutStableIds.Add(Wheel.StableId);
			LayoutConfigIndices.Add(Wheel.ConfigIndex);
		}
		Runtime.WheelLayoutId = FCirrovaRoleBindingResolver::ComputeWheelLayoutId(
			LayoutStableIds,
			LayoutConfigIndices
		);
	}
	if (Runtime.bTrackedVehicle)
	{
		for (int32 TrackIndex = 0; TrackIndex < Runtime.Tracks.Num(); ++TrackIndex)
		{
			FCirrovaTrackRuntime& Track = Runtime.Tracks[TrackIndex];
			for (int32 LocalIndex = 0; LocalIndex < Track.ActiveWheelIndices.Num(); ++LocalIndex)
			{
				const int32 ActiveIndex = Track.ActiveWheelIndices[LocalIndex];
				if (!Runtime.Wheels.IsValidIndex(ActiveIndex)) { continue; }
				FCirrovaWheelRuntime& Wheel = Runtime.Wheels[ActiveIndex];
				Wheel.TrackRuntimeIndex = TrackIndex;
				Wheel.TrackGroupRatio = Track.WheelRatios.IsValidIndex(LocalIndex)
					? Track.WheelRatios[LocalIndex]
					: 1.0f;
				Wheel.bTrackOwnsBrake = LocalIndex == 0;
				Wheel.bSteerable = false;
			}
		}
	}

	Runtime.HookShaftPorts.Reset();
	Runtime.HookShaftPorts.Reserve(Runtime.RotationStatePorts.Num());
	for (const FCirrovaRotationStatePort& PortBinding : Runtime.RotationStatePorts)
	{
		FCirrovaVehicleStepHookShaftPort HookPort;
		HookPort.StableKey = PortBinding.StableKey;
		Runtime.HookShaftPorts.Add(MoveTemp(HookPort));
	}
	Runtime.NetworkLayoutHash = 0;
	BuildAntiRollBars(Runtime, ActiveWheelIndices);
	OutAssembly = MoveTemp(Assembly);

	if (bLogDiagnostics)
	{
		UE_LOG(
			LogCirrova,
			Log,
			TEXT("Cirrova 载具组件：接触检测=%s，轮胎松弛长度 %.2f m，空气动力学=%s，原动机=%s，变速箱=%s，活跃轮 %d。"),
			WheelProbeMode == ECirrovaWheelProbeMode::Cylinder
				? TEXT("圆柱包络")
				: (WheelProbeMode == ECirrovaWheelProbeMode::Sphere ? TEXT("球体扫掠") : TEXT("零厚度射线")),
			TireRelaxationLength,
			bEnableAerodynamics ? TEXT("启用") : TEXT("关闭"),
			bUseMotor ? TEXT("电动机") : TEXT("内燃机"),
			TransmissionType == ECirrovaTransmissionType::Automatic ? TEXT("自动") : TEXT("手动"),
			WheelCount
		);
	}
	return true;
}

#pragma endregion

bool UCirrovaVehicleComponent::ReadSpatialLinks(
	FCirrovaVehicleRuntime& Runtime,
	const TArray<CirrovaContainer::FNodeId>& SuspensionNodes,
	const TArray<CirrovaContainer::FNodeId>& KnuckleNodes,
	const TArray<CirrovaContainer::FNodeId>& WheelNodes,
	const TArray<int32>& ActiveWheelIndices
)
{
	if (ActiveWheelIndices.Num() != WheelNodes.Num())
	{
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：活跃车轮数量与拓扑车轮节点数量不一致。"));
		return false;
	}

	Runtime.Wheels.SetNum(WheelNodes.Num());

	TArray<bool> SuspensionSeen;
	TArray<bool> KnuckleSeen;
	TArray<bool> WheelSeen;
	SuspensionSeen.Init(false, WheelNodes.Num());
	KnuckleSeen.Init(false, WheelNodes.Num());
	WheelSeen.Init(false, WheelNodes.Num());

	if (!Runtime.Graph || !Runtime.Graph->Simulator) { return false; }
	for (const CirrovaContainer::FSpatialLink& Link : Runtime.Graph->Simulator->Compiled().SpatialLinks())
	{
		int32 WheelIndex = SuspensionNodes.IndexOfByKey(Link.Child);
		if (WheelIndex != INDEX_NONE)
		{
			if (!ActiveWheelIndices.IsValidIndex(WheelIndex)
				|| !ActiveWheelConfigs.IsValidIndex(ActiveWheelIndices[WheelIndex]))
			{
				return false;
			}
			const FCirrovaWheelConfig& Config = ActiveWheelConfigs[ActiveWheelIndices[WheelIndex]];
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[WheelIndex];
			const FTransform Pose = CorePoseToUE(Link.PoseInRoot);
			const FVector PoseTranslation = Pose.GetTranslation();
			if (!FMath::IsFinite(PoseTranslation.X) || !FMath::IsFinite(PoseTranslation.Y)
				|| !FMath::IsFinite(PoseTranslation.Z))
			{
				UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：车轮 %d 的悬挂挂点位姿无效。"), WheelIndex);
				return false;
			}
			const FCirrovaResolvedWheelSettings* ResolvedWheel = Runtime.ResolvedSettings.IsValid()
				? FindResolvedWheelSettingsByConfigIndex(*Runtime.ResolvedSettings, ActiveWheelIndices[WheelIndex])
				: nullptr;
			Wheel.SuspensionStiffness = ResolvedWheel ? ResolvedWheel->BaseStiffnessNPerM : Link.Joint.Stiffness;
			Wheel.SuspensionDamping = ResolvedWheel ? ResolvedWheel->BaseDampingNsPerM : Link.Joint.Damping;
			Wheel.CompressionDamping = Config.CompressionDamping;
			Wheel.ReboundDamping = Config.ReboundDamping;
			Wheel.SuspensionPreload = FMath::Max(Config.SuspensionPreload, 0.0f);
			Wheel.BumpStopStiffness = FMath::Max(Config.BumpStopStiffness, 0.0f);
			Wheel.BumpStopStart = FMath::Max(Config.BumpStopStart, 0.0f);
			if (ResolvedWheel)
			{
				Wheel.SpringSettings = ResolvedWheel->SpringSettings;
				Wheel.bUseGeometryCompensation = ResolvedWheel->bUseGeometryCompensation;
				Wheel.SuspensionPreloadLengthM = ResolvedWheel->SuspensionPreloadLengthM;
				Wheel.WheelAngularDamping = ResolvedWheel->WheelAngularDamping;
				Wheel.bOverrideWheelBasis = ResolvedWheel->bOverrideWheelBasis;
				Wheel.WheelUpLocal = ResolvedWheel->WheelUpLocal;
				Wheel.WheelForwardLocal = ResolvedWheel->WheelForwardLocal;
				Wheel.SteeringAxisLocal = ResolvedWheel->SteeringAxisLocal;
				Wheel.EffectiveProbeMode = ResolvedWheel->EffectiveProbeMode;
				Wheel.MaxSlopeAngleDeg = ResolvedWheel->MaxSlopeAngleDeg;
				Wheel.MaxSlopeCos = ResolvedWheel->MaxSlopeCos;
				Wheel.ProbeIntervalOverride = ResolvedWheel->ProbeIntervalOverride;
				Wheel.SuspensionForcePointMode = ResolvedWheel->SuspensionForcePointMode;
				Wheel.SuspensionForcePointLocalCm = ResolvedWheel->SuspensionForcePointLocalCm;
				Wheel.EffectiveMassKg = ResolvedWheel->EffectiveMassKg;
			}
			Wheel.SuspensionCurve.Reset(Config.SuspensionCurve.Num());
			for (const FCirrovaSuspensionCurvePoint& Point : Config.SuspensionCurve)
			{
				FCirrovaSuspensionCurveRuntimePoint RuntimePoint;
				RuntimePoint.Compression = Point.Compression;
				RuntimePoint.StiffnessScale = Point.StiffnessScale;
				Wheel.SuspensionCurve.Add(RuntimePoint);
			}
			Wheel.SuspensionCurve.Sort(
				[](const FCirrovaSuspensionCurveRuntimePoint& A, const FCirrovaSuspensionCurveRuntimePoint& B)
				{
					return A.Compression < B.Compression;
				}
			);

			Wheel.RestLength = Link.Joint.RestLength;
			Wheel.MinLength = Link.Joint.MinLength;
			Wheel.MaxLength = Link.Joint.MaxLength;
			Wheel.MountLocation = Pose.GetTranslation();
			const FVector AxisCore(Link.Joint.Axis[0], Link.Joint.Axis[1], Link.Joint.Axis[2]);
			Wheel.SuspensionAxis = Pose.GetRotation().RotateVector(AxisCore).GetSafeNormal();
			if (!FMath::IsFinite(Wheel.SuspensionAxis.X)
				|| !FMath::IsFinite(Wheel.SuspensionAxis.Y)
				|| !FMath::IsFinite(Wheel.SuspensionAxis.Z))
			{
				UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：车轮 %d 的悬挂轴无效。"), WheelIndex);
				return false;
			}
			if (Wheel.SuspensionAxis.IsNearlyZero()) { Wheel.SuspensionAxis = FVector::UpVector; }
			SuspensionSeen[WheelIndex] = true;
			continue;
		}

		WheelIndex = KnuckleNodes.IndexOfByKey(Link.Child);
		if (WheelIndex != INDEX_NONE)
		{
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[WheelIndex];
			const FTransform Pose = CorePoseToUE(Link.PoseInRoot);
			const FVector AxisCore(Link.Joint.Axis[0], Link.Joint.Axis[1], Link.Joint.Axis[2]);
			Wheel.SteeringAxis = Pose.GetRotation().RotateVector(AxisCore).GetSafeNormal();
			if (!FMath::IsFinite(Wheel.SteeringAxis.X)
				|| !FMath::IsFinite(Wheel.SteeringAxis.Y)
				|| !FMath::IsFinite(Wheel.SteeringAxis.Z))
			{
				UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：车轮 %d 的转向轴无效。"), WheelIndex);
				return false;
			}
			if (Wheel.SteeringAxis.IsNearlyZero()) { Wheel.SteeringAxis = FVector::UpVector; }
			KnuckleSeen[WheelIndex] = true;
			continue;
		}

		WheelIndex = WheelNodes.IndexOfByKey(Link.Child);
		if (WheelIndex != INDEX_NONE) { WheelSeen[WheelIndex] = true; }
	}

	const ECirrovaSteeringGeometryType GlobalSteeringType = SteeringType;

	const auto ToEngineSteeringType = [](const ECirrovaSteeringGeometryType Type) -> CirrovaEngine::ECirrovaSteeringType
	{
		switch (Type)
		{
		case ECirrovaSteeringGeometryType::AngleRatio: return CirrovaEngine::ECirrovaSteeringType::AngleRatio;
		case ECirrovaSteeringGeometryType::Ackermann: return CirrovaEngine::ECirrovaSteeringType::Ackermann;
		default: return CirrovaEngine::ECirrovaSteeringType::SingleAngle;
		}
	};

	for (int32 Index = 0; Index < WheelNodes.Num(); ++Index)
	{
		if (!SuspensionSeen[Index] || !KnuckleSeen[Index] || !WheelSeen[Index])
		{
			UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：车轮 %d 的空间链不完整，无法读取装配参数。"), Index);
			return false;
		}
		if (!ActiveWheelIndices.IsValidIndex(Index) || !ActiveWheelConfigs.IsValidIndex(ActiveWheelIndices[Index]))
		{
			return false;
		}
		const int32 ConfigIndex = ActiveWheelIndices[Index];
		const FCirrovaWheelConfig& Config = ActiveWheelConfigs[ConfigIndex];
		FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
		if (!Runtime.Graph || !Runtime.Graph->Simulator) { return false; }

		Wheel.ShaftPort = PortOf(Runtime.Graph->Simulator->Graph(), WheelNodes[Index], 0);
		if (!Wheel.ShaftPort.IsValid())
		{
			UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：车轮 %d 的旋转端口读取失败。"), Index);
			return false;
		}
		Wheel.Radius = Config.Radius * 0.01f;
		Wheel.WheelWidth = Config.WheelWidth;
		Wheel.bSteerable = Config.bSteerable && !Runtime.bTrackedVehicle;
		if (Runtime.bTrackedVehicle)
		{
			Wheel.SteeringAngleRad = 0.0f;
			Wheel.SteeringTargetRad = 0.0f;
		}
		if (Wheel.bOverrideWheelBasis)
		{
			const FVector ExplicitSteeringAxis = Wheel.SteeringAxisLocal.GetSafeNormal();
			if (!ExplicitSteeringAxis.IsNearlyZero() && !ExplicitSteeringAxis.ContainsNaN())
			{
				Wheel.SteeringAxis = ExplicitSteeringAxis;
			}
		}
		Wheel.CurrentLength = Wheel.RestLength;
		Wheel.RaycastLength = Wheel.RestLength;
		Wheel.bConstraintLengthValid = false;
		Wheel.EffectiveInertia = Config.Tire.WheelInertiaOverride > 0.0f
			? Config.Tire.WheelInertiaOverride
			: Runtime.WheelInertia;

		Wheel.ConfigIndex = ConfigIndex;
		Wheel.StableId = ResolveConfiguredWheelStableId(ConfigIndex);
		Wheel.ProbeIntervalOverride = Config.Slot.ProbeIntervalOverride;
		Wheel.SuspensionForcePointMode = Config.Slot.SuspensionForcePointMode;
		Wheel.SuspensionForcePointLocalCm = Config.Slot.SuspensionForcePointLocalCm;
		Wheel.SuspensionForcePointWorld = FVector::ZeroVector;
		Wheel.bNativeSuspensionDisabledByForcePoint = false;
		Wheel.bCylinderProbeApproximate = false;
		Wheel.SpringStiffnessNPerM = Wheel.SuspensionStiffness;
		Wheel.SpringDampingNsPerM = Wheel.SuspensionDamping;
		Wheel.bSpringMassFromParticle = false;
		Wheel.LastFullProbeStep = -1;
		Wheel.bPredictedContact = false;
		Wheel.bForceFullProbe = true;
		Wheel.bContactCacheValid = false;
		Wheel.CachedContactPoint = FVector::ZeroVector;
		Wheel.CachedContactNormal = FVector::UpVector;
		Wheel.CachedWheelUpWorld = FVector(0.0f, 0.0f, 1.0f);
		Wheel.CachedWheelForwardWorld = FVector(1.0f, 0.0f, 0.0f);
		Wheel.CachedWheelSpinAxisWorld = FVector(0.0f, 1.0f, 0.0f);
		Wheel.CachedGroundProxy = nullptr;
		Wheel.CachedGroundParticle = FCirrovaParticleRef();
		Wheel.bCachedDynamicGround = false;
		Wheel.CachedGroundFriction = 1.0f;
		Wheel.CachedGroundStaticFriction = 1.0f;
		Wheel.bCachedGroundSupportsConstraint = false;
		Wheel.bLeanSampleValid = false;
		Wheel.LeanSampleContactNormal = FVector::UpVector;
		Wheel.LeanSampleContactLateral = FVector::RightVector;
		Wheel.LeanSampleSuspensionImpulseNs = 0.0f;
		Wheel.LeanSampleLateralImpulseNs = 0.0f;
		Wheel.bReverseDirection = Config.Slot.bReverseDirection;
		Wheel.ForceOffsetCm = Config.Slot.ForceOffsetCm;
		Wheel.SuspensionForceEffect = FMath::Clamp(Config.SuspensionForceEffect, 0.0f, 10.0f);

		Wheel.FrictionMultiplier = Config.Tire.FrictionMultiplier;
		Wheel.LateralFrictionScale = Config.Tire.LateralFrictionScale;
		Wheel.StaticFrictionScale = Config.Tire.StaticFrictionScale;
		Wheel.LateralStiffnessOverride = Config.Tire.LateralStiffnessOverride;
		Wheel.LateralSlipGraphMultiplier = Config.Tire.LateralSlipGraphMultiplier;
		Wheel.SlipAngleLimitDeg = Config.Tire.SlipAngleLimitDeg;
		Wheel.SlipModifier = FMath::Clamp(Config.Tire.SlipModifier, 0.0f, 1.0f);
		Wheel.MaxRotationVelocityRadPerSec = Config.Tire.MaxRotationVelocityRadPerSec;
		Wheel.WheelInertia = Wheel.EffectiveInertia;
		Wheel.LateralSlipGraph.clear();
		Wheel.LateralSlipGraph.reserve(static_cast<size_t>(Config.Tire.LateralSlipGraph.Num()));
		for (const FCirrovaTireSlipPoint& Point : Config.Tire.LateralSlipGraph)
		{
			CirrovaEngine::FCirrovaSlipPoint Converted;
			Converted.AngleDeg = Point.AngleDeg;
			Converted.ForceN = Point.ForceN;
			Wheel.LateralSlipGraph.push_back(Converted);
		}

		Wheel.bHandbrakeEnabled = Runtime.HandbrakeEnabledPerWheel.IsValidIndex(Index)
			&& Runtime.HandbrakeEnabledPerWheel[Index] != 0;
		Wheel.bAutoHandbrakeEnabled = Runtime.AutoHandbrakeEnabledPerWheel.IsValidIndex(Index)
			&& Runtime.AutoHandbrakeEnabledPerWheel[Index] != 0;
		Wheel.bABSEnabled = Runtime.ABSEnabledPerWheel.IsValidIndex(Index)
			&& Runtime.ABSEnabledPerWheel[Index] != 0;
		Wheel.bTCSEnabled = Runtime.TCSEnabledPerWheel.IsValidIndex(Index)
			&& Runtime.TCSEnabledPerWheel[Index] != 0;

		const ECirrovaSteeringGeometryType WheelType = Config.Slot.bSteeringTypeInherit == ECirrovaInheritBool::Inherit
			? GlobalSteeringType
			: Config.Slot.SteeringType;
		Wheel.SteeringType = ToEngineSteeringType(WheelType);
		Wheel.SteeringMaxAngleRad = Config.Slot.SteeringMaxAngleDeg > 0.0f
			? FMath::DegreesToRadians(Config.Slot.SteeringMaxAngleDeg)
			: Runtime.MaxSteeringAngle;
		const float SlotRise = Config.Slot.SteeringRiseRateDegPerS;
		Wheel.SteeringRiseRateRad = SlotRise > 0.0f
			? FMath::DegreesToRadians(SlotRise)
			: (Runtime.SteeringRiseRateRad > 0.0f ? Runtime.SteeringRiseRateRad : Runtime.SteeringRateLimitRad);
		const float SlotFall = Config.Slot.SteeringFallRateDegPerS;
		Wheel.SteeringFallRateRad = SlotFall > 0.0f
			? FMath::DegreesToRadians(SlotFall)
			: (Runtime.SteeringFallRateRad > 0.0f ? Runtime.SteeringFallRateRad : Runtime.SteeringRateLimitRad);
		Wheel.SteeringAngleRatio = Config.Slot.SteeringAngleRatio >= 0.0f
			? Config.Slot.SteeringAngleRatio
			: Runtime.SteeringAngleRatio;
		Wheel.SelfAligningGainDegPerNs = Config.Slot.SelfAligningTorqueGainDegPerNs >= 0.0f
			? Config.Slot.SelfAligningTorqueGainDegPerNs
			: Runtime.SelfAligningGainDegPerNs;
		Wheel.SteeringWheelBaseCm = Config.Slot.SteeringWheelBaseCm;
		Wheel.SteeringTrackWidthCm = Config.Slot.SteeringTrackWidthCm;

		const float InitialSteeringRad = FMath::Clamp(
			FMath::DegreesToRadians(Config.Slot.SteeringInitialAngleDeg),
			-Wheel.SteeringMaxAngleRad,
			Wheel.SteeringMaxAngleRad
		);
		Wheel.SteeringAngleRad = InitialSteeringRad;
		Wheel.SteeringTargetRad = InitialSteeringRad;

		// 重建迁移：按 StableId 恢复轮角/转向/ABS 调制；新轮从初始值开始。
		for (const FCirrovaWheelCarryState& Carry : PendingWheelCarryStates)
		{
			if (!Carry.bValid || Carry.StableId != Wheel.StableId) { continue; }
			Wheel.WheelAngleRad = FMath::IsFinite(Carry.WheelAngleRad) ? Carry.WheelAngleRad : 0.0f;
			Wheel.SteeringAngleRad = FMath::IsFinite(Carry.SteeringAngleRad)
				? FMath::Clamp(Carry.SteeringAngleRad, -Wheel.SteeringMaxAngleRad, Wheel.SteeringMaxAngleRad)
				: InitialSteeringRad;
			Wheel.SteeringTargetRad = Wheel.SteeringAngleRad;
			if (Runtime.ABSModulation.IsValidIndex(Index) && FMath::IsFinite(Carry.ABSModulation))
			{
				Runtime.ABSModulation[Index] = FMath::Clamp(Carry.ABSModulation, 0.0f, 1.0f);
			}
			break;
		}
	}
	return true;
}

void UCirrovaVehicleComponent::DrawWheelDebug(
	const FCirrovaWheelState& WheelState,
	const FVector& MountWorld,
	const FTransform& ChassisToWorld
) const
{
#if UE_BUILD_SHIPPING
	(void)WheelState;
	(void)MountWorld;
	(void)ChassisToWorld;
	return;
#else
	UWorld* World = GetWorld();
	if (!World) { return; }

	const FVector ChassisUp = ChassisToWorld.GetUnitAxis(EAxis::Z);
	FVector Axis = ChassisToWorld.TransformVectorNoScale(WheelState.SuspensionAxis).GetSafeNormal();
	if (Axis.IsNearlyZero()) { Axis = ChassisUp; }
	const float AxisVertical = FMath::Max(FMath::Abs(FVector::DotProduct(Axis, ChassisUp)), 0.25f);
	const float TraceLength = (WheelState.MaxLength + WheelState.Radius / AxisVertical) * 100.0f;
	const FVector TraceEnd = MountWorld - Axis * TraceLength;
	DrawDebugLine(
		World,
		MountWorld,
		TraceEnd,
		WheelState.bInContact ? FColor::Green : FColor::Red,
		false,
		-1.0f,
		0,
		1.0f
	);

	// 弹簧长度与射线行程同时绘制，便于对照约束求解值与射线估计。
	const FVector SpringEnd = MountWorld - Axis * (WheelState.SuspensionLength * 100.0f);
	DrawDebugLine(World, MountWorld, SpringEnd, FColor::White, false, -1.0f, 0, 1.5f);
	DrawDebugPoint(World, SpringEnd, 6.0f, FColor::Silver, false, -1.0f);

	if (!WheelState.SuspensionForcePointWorld.IsNearlyZero())
	{
		DrawDebugPoint(World, WheelState.SuspensionForcePointWorld, 7.0f, FColor::Orange, false, -1.0f);
	}
	if (WheelState.bInContact)
	{
		DrawDebugPoint(World, WheelState.ContactPoint, 8.0f,
			WheelState.bPredictedContact ? FColor::Cyan : FColor::Yellow, false, -1.0f);
		DrawDebugDirectionalArrow(
			World,
			WheelState.ContactPoint,
			WheelState.ContactPoint + WheelState.ContactNormal * WheelState.NormalLoad * 0.01f,
			100.0f,
			FColor::Cyan,
			false,
			-1.0f
		);
		const FVector TireForce =
			WheelState.LongitudinalAxis * WheelState.TireLongitudinalForce
			+ WheelState.LateralAxis * WheelState.TireLateralForce;
		DrawDebugDirectionalArrow(
			World,
			WheelState.ContactPoint,
			WheelState.ContactPoint + TireForce * 0.01f,
			100.0f,
			FColor::Magenta,
			false,
			-1.0f
		);
	}
#endif
}

CirrovaContainer::FPortId UCirrovaVehicleComponent::PortOf(
	CirrovaContainer::FGraph& Graph,
	CirrovaContainer::FNodeId Node,
	const uint32 Index
) const
{
	const CirrovaContainer::FPortId Port = Graph.GetNodePort(Node, Index);
	if (!Port.IsValid())
	{
		UE_LOG(
			LogCirrova,
			Error,
			TEXT("Cirrova 载具组件读取端口失败：节点 %llu 索引 %u。"),
			Node.Raw(),
			Index
		);
	}
	return Port;
}

bool UCirrovaVehicleComponent::Connect(
	CirrovaContainer::FGraph& Graph,
	const CirrovaContainer::FPortId SourcePort,
	const CirrovaContainer::FPortId TargetPort
) const
{
	std::string Error;
	if (!Graph.Connect(SourcePort, TargetPort, nullptr, &Error))
	{
		UE_LOG(
			LogCirrova,
			Error,
			TEXT("Cirrova 载具组件拓扑连接失败：%s"),
			*FString(UTF8_TO_TCHAR(Error.c_str()))
		);
		return false;
	}
	return true;
}


#pragma region 输入生产者与闸门

void UCirrovaVehicleComponent::EnsureInputProducer()
{
	if (!DefaultInputProducer)
	{
		DefaultInputProducer = NewObject<UCirrovaDefaultInputProducer>(this, TEXT("CirrovaDefaultInputProducer"));
		if (UCirrovaDefaultInputProducer* Default = Cast<UCirrovaDefaultInputProducer>(DefaultInputProducer))
		{
			Default->Initialize(this);
			for (const TPair<FName, ECirrovaChannelType>& Pair : NamedChannelTypes)
			{
				Default->DeclareChannel(Pair.Key, Pair.Value);
			}
			Default->SetChannelValue(CirrovaInput::Throttle(), FCirrovaChannelValue::MakeFloat(ThrottleInput));
			Default->SetChannelValue(CirrovaInput::Steering(), FCirrovaChannelValue::MakeFloat(SteeringInput));
			Default->SetChannelValue(CirrovaInput::Brake(), FCirrovaChannelValue::MakeFloat(BrakeInput));
			Default->SetChannelValue(CirrovaInput::Handbrake(), FCirrovaChannelValue::MakeFloat(HandbrakeInput));
			Default->SetChannelValue(CirrovaInput::Gear(), FCirrovaChannelValue::MakeInt(GearInput));
			Default->SetChannelValue(
				CirrovaInput::EngineEnabled(),
				FCirrovaChannelValue::MakeBool(IsControlEnabled(CirrovaInput::EngineEnabled()))
			);
		}
	}
	if (!InputProducer)
	{
		if (InputProducerClass && InputProducerClass != UCirrovaDefaultInputProducer::StaticClass())
		{
			InputProducer = NewObject<UCirrovaVehicleInputProducer>(this, InputProducerClass);
			if (InputProducer) { InputProducer->Initialize(this); }
		}
		if (!InputProducer) { InputProducer = DefaultInputProducer; }
	}
}

void UCirrovaVehicleComponent::ResetInputProducer()
{
	if (PlaybackInputProducer) { StopPlayback(); }
	InputProducer = nullptr;
	DefaultInputProducer = nullptr;
	EnsureInputProducer();
}

void UCirrovaVehicleComponent::WriteInputValue(
	const FName Name,
	const FCirrovaChannelValue& Value,
	const ECirrovaInputBufferAction Action
)
{
	if (Name.IsNone()) { return; }
	if (Name == CirrovaInput::Gear())
	{
		++GearInputSerialCounter;
		if (GearInputSerialCounter == 0) { GearInputSerialCounter = 1; }
	}
	EnsureInputProducer();
	if (UCirrovaDefaultInputProducer* Default = Cast<UCirrovaDefaultInputProducer>(DefaultInputProducer))
	{
		Default->SetChannelValue(Name, Value, Action);
	}
}

void UCirrovaVehicleComponent::SetInputProducerClass(TSubclassOf<UCirrovaVehicleInputProducer> ProducerClass)
{
	if (!IsInGameThread()) { return; }
	if (InputProducerClass == ProducerClass && InputProducer) { return; }
	InputProducerClass = ProducerClass;
	ResetInputProducer();
}

void UCirrovaVehicleComponent::SetControlsEnabled(const TArray<FName>& Names, const bool bEnabled)
{
	for (const FName& Name : Names) { SetControlEnabled(Name, bEnabled); }
}

void UCirrovaVehicleComponent::SetAllControlsEnabled(const bool bEnabled)
{
	if (bEnabled)
	{
		DisabledControls.Reset();
		return;
	}
	const FName Controls[] = {
		CirrovaInput::Throttle(),
		CirrovaInput::Steering(),
		CirrovaInput::Brake(),
		CirrovaInput::Handbrake(),
		CirrovaInput::Clutch(),
		CirrovaInput::Boost(),
		CirrovaInput::Pitch(),
		CirrovaInput::Roll(),
		CirrovaInput::Yaw(),
		CirrovaInput::Gear(),
		CirrovaInput::Reverse(),
		CirrovaInput::ChangeUp(),
		CirrovaInput::ChangeDown(),
		CirrovaInput::TransmissionNeutral(),
		CirrovaInput::LeftTrackRatio(),
		CirrovaInput::RightTrackRatio(),
		CirrovaInput::EngineEnabled()
	};
	for (const FName Name : Controls) { SetControlEnabled(Name, false); }
}

TArray<FName> UCirrovaVehicleComponent::GetDisabledControls() const
{
	TArray<FName> Result;
	Result.Reserve(DisabledControls.Num());
	for (const FName Name : DisabledControls) { Result.Add(Name); }
	return Result;
}

void UCirrovaVehicleComponent::SetInputQuantizationSteps(const int32 Steps)
{
	InputQuantizationSteps = FMath::Max(Steps, 0);
}

void UCirrovaVehicleComponent::SetInputSmoothing(
	const FName Name,
	const float RiseRatePerSecond,
	const float FallRatePerSecond
)
{
	EnsureInputProducer();
	if (UCirrovaDefaultInputProducer* Default = Cast<UCirrovaDefaultInputProducer>(DefaultInputProducer))
	{
		Default->SetChannelSmoothing(Name, RiseRatePerSecond, FallRatePerSecond);
	}
}

void UCirrovaVehicleComponent::StartInputRecording()
{
	if (!IsInGameThread()) { return; }
	RecordedFrames.Reset();
	bRecordingInput = true;
}

void UCirrovaVehicleComponent::StopInputRecording()
{
	bRecordingInput = false;
}

void UCirrovaVehicleComponent::StartPlayback(const bool bLoop)
{
	StartPlaybackFrames(RecordedFrames, bLoop);
}

void UCirrovaVehicleComponent::StartPlaybackFrames(const TArray<FCirrovaControlFrame>& Frames, const bool bLoop)
{
	if (!IsInGameThread() || Frames.IsEmpty()) { return; }
	if (!PlaybackInputProducer)
	{
		PlaybackInputProducer = NewObject<UCirrovaPlaybackInputProducer>(this, TEXT("CirrovaPlaybackInputProducer"));
		if (PlaybackInputProducer) { PlaybackInputProducer->Initialize(this); }
	}
	if (UCirrovaPlaybackInputProducer* Playback = Cast<UCirrovaPlaybackInputProducer>(PlaybackInputProducer))
	{
		Playback->SetFrames(Frames, bLoop, true);
	}
}

void UCirrovaVehicleComponent::StopPlayback()
{
	PlaybackInputProducer = nullptr;
}

void UCirrovaVehicleComponent::ApplyControlGates(FCirrovaControlFrame& Frame) const
{
	const auto Disabled = [this](const FName Name) { return !IsControlEnabled(Name); };
	if (Disabled(CirrovaInput::Throttle())) { Frame.Throttle = 0.0f; }
	if (Disabled(CirrovaInput::Steering())) { Frame.Steering = 0.0f; }
	if (Disabled(CirrovaInput::Brake())) { Frame.Brake = 0.0f; }
	if (Disabled(CirrovaInput::Handbrake())) { Frame.Handbrake = 0.0f; }
	if (Disabled(CirrovaInput::Clutch())) { Frame.Clutch = 0.0f; }
	if (Disabled(CirrovaInput::Boost())) { Frame.Boost = 0.0f; }
	if (Disabled(CirrovaInput::Pitch())) { Frame.Pitch = 0.0f; }
	if (Disabled(CirrovaInput::Roll())) { Frame.Roll = 0.0f; }
	if (Disabled(CirrovaInput::Yaw())) { Frame.Yaw = 0.0f; }
	if (Disabled(CirrovaInput::Gear())) { Frame.Gear = 0; }
	if (Disabled(CirrovaInput::Reverse())) { Frame.bReverseRequest = false; }
	if (Disabled(CirrovaInput::ChangeUp())) { Frame.bChangeUpPressed = false; }
	if (Disabled(CirrovaInput::ChangeDown())) { Frame.bChangeDownPressed = false; }
	if (Disabled(CirrovaInput::TransmissionNeutral())) { Frame.bNeutralReset = false; }
	if (Disabled(CirrovaInput::LeftTrackRatio())) { Frame.LeftTrackRatio = 1.0f; }
	if (Disabled(CirrovaInput::RightTrackRatio())) { Frame.RightTrackRatio = 1.0f; }
	if (!IsControlEnabled(CirrovaInput::EngineEnabled())) { Frame.bEngineEnabled = false; }

	for (TPair<FName, FCirrovaChannelValue>& Pair : Frame.Channels)
	{
		if (Disabled(Pair.Key))
		{
			Pair.Value = FCirrovaChannelValue::MakeNeutral(Pair.Value.Type);
		}
	}
}

void UCirrovaVehicleComponent::ApplyQuantization(FCirrovaControlFrame& Frame) const
{
	const int32 Steps = InputQuantizationSteps;
	if (Steps <= 0) { return; }
	Frame.Throttle = FMath::Clamp(CirrovaInput::Quantize(Frame.Throttle, Steps), 0.0f, 1.0f);
	Frame.Steering = CirrovaInput::Quantize(FMath::Clamp(Frame.Steering, -1.0f, 1.0f), Steps);
	Frame.Brake = FMath::Clamp(CirrovaInput::Quantize(Frame.Brake, Steps), 0.0f, 1.0f);
	Frame.Handbrake = FMath::Clamp(CirrovaInput::Quantize(Frame.Handbrake, Steps), 0.0f, 1.0f);
	Frame.Clutch = FMath::Clamp(CirrovaInput::Quantize(Frame.Clutch, Steps), 0.0f, 1.0f);
	Frame.Boost = FMath::Clamp(CirrovaInput::Quantize(Frame.Boost, Steps), 0.0f, 1.0f);
	Frame.Pitch = CirrovaInput::Quantize(FMath::Clamp(Frame.Pitch, -1.0f, 1.0f), Steps);
	Frame.Roll = CirrovaInput::Quantize(FMath::Clamp(Frame.Roll, -1.0f, 1.0f), Steps);
	Frame.Yaw = CirrovaInput::Quantize(FMath::Clamp(Frame.Yaw, -1.0f, 1.0f), Steps);
	if (Frame.bHasTrackRatios)
	{
		Frame.LeftTrackRatio = CirrovaInput::Quantize(FMath::Clamp(Frame.LeftTrackRatio, -1.0f, 1.0f), Steps);
		Frame.RightTrackRatio = CirrovaInput::Quantize(FMath::Clamp(Frame.RightTrackRatio, -1.0f, 1.0f), Steps);
	}
	for (TPair<FName, FCirrovaChannelValue>& Pair : Frame.Channels)
	{
		FCirrovaChannelValue& Value = Pair.Value;
		switch (Value.Type)
		{
		case ECirrovaChannelType::Float:
			Value.FloatValue = CirrovaInput::Quantize(Value.FloatValue, Steps);
			break;
		case ECirrovaChannelType::Vector2D:
			Value.VectorValue.X = CirrovaInput::Quantize(Value.VectorValue.X, Steps);
			Value.VectorValue.Y = CirrovaInput::Quantize(Value.VectorValue.Y, Steps);
			Value.VectorValue.Z = 0.0f;
			break;
		case ECirrovaChannelType::Vector3D:
			Value.VectorValue.X = CirrovaInput::Quantize(Value.VectorValue.X, Steps);
			Value.VectorValue.Y = CirrovaInput::Quantize(Value.VectorValue.Y, Steps);
			Value.VectorValue.Z = CirrovaInput::Quantize(Value.VectorValue.Z, Steps);
			break;
		default:
			break;
		}
	}
}

int32 UCirrovaVehicleComponent::ClampGearRequest(const int32 Gear) const
{
	const int32 ForwardCount = GearRatios.Num();
	const int32 ReverseCount = ReverseGearRatios.Num();
	return FMath::Clamp(Gear, -ReverseCount, ForwardCount);
}

void UCirrovaVehicleComponent::ServiceGearRequest(FCirrovaControlFrame& Frame, const float DeltaTime)
{
	if (!bHasGearRequest) { return; }
	if (TransmissionType != ECirrovaTransmissionType::Manual)
	{
		bHasGearRequest = false;
		bGearRequestAwaitingConfirm = false;
		return;
	}

	const float SafeDeltaTime = FMath::IsFinite(DeltaTime) && DeltaTime > 0.0f ? DeltaTime : 0.0f;
	const int32 ConfirmedTarget = bHasReceivedOutput ? TargetGearState : GearInput;
	const bool bShiftingNow = bHasReceivedOutput && bShiftingState;

	if (bGearRequestAwaitingConfirm)
	{
		const bool bReached = ConfirmedTarget == GearRequestSteppedGear;
		if (!bShiftingNow && bReached)
		{
			bGearRequestAwaitingConfirm = false;
			GearRequestConfirmTimer = 0.0f;
		}
		else
		{
			GearRequestConfirmTimer += SafeDeltaTime;
			const float SafeChangeTime = FMath::IsFinite(GearChangeTime)
				? FMath::Max(GearChangeTime, 0.0f)
				: 0.0f;
			const float Timeout = FMath::Max(0.5f, SafeChangeTime + 0.25f);
			if (GearRequestConfirmTimer >= Timeout)
			{
				// 超时重试：以当前确认目标为基准重新步进，避免脉冲丢失后请求卡死。
				GearRequestSteppedGear = ConfirmedTarget;
				bGearRequestAwaitingConfirm = false;
				GearRequestConfirmTimer = 0.0f;
			}
		}
	}
	if (bGearRequestAwaitingConfirm) { return; }

	if (GearRequestSteppedGear == GearRequestTarget)
	{
		if (!bShiftingNow && ConfirmedTarget == GearRequestTarget)
		{
			bHasGearRequest = false;
			GearRequestConfirmTimer = 0.0f;
			return;
		}
		// 目标已下达，等待当前换挡过渡完成。
		bGearRequestAwaitingConfirm = true;
		GearRequestConfirmTimer = 0.0f;
		return;
	}

	// 一次只前进一步；实际换挡由 PT 在首个消费子步执行。
	if (GearRequestTarget > GearRequestSteppedGear)
	{
		Frame.bChangeUpPressed = true;
		++GearRequestSteppedGear;
	}
	else
	{
		Frame.bChangeDownPressed = true;
		--GearRequestSteppedGear;
	}
	bGearRequestAwaitingConfirm = true;
	GearRequestConfirmTimer = 0.0f;
}

int32 UCirrovaVehicleComponent::ResolveConfiguredWheelStableId(const int32 ConfigIndex) const
{
	if (!ActiveWheelConfigs.IsValidIndex(ConfigIndex)) { return -1; }
	const int32 Configured = ActiveWheelConfigs[ConfigIndex].StableId;
	return Configured >= 0 ? Configured : ConfigIndex;
}

float UCirrovaVehicleComponent::ResolveSettingsChassisMassKg() const
{
	const float PrimaryMass = ResolveChassisMassKg(ChassisPrimitive.Get());
	if (FMath::IsFinite(PrimaryMass) && PrimaryMass > 0.0f) { return PrimaryMass; }

	const AActor* Owner = GetOwner();
	const UPrimitiveComponent* Root = Owner ? Cast<UPrimitiveComponent>(Owner->GetRootComponent()) : nullptr;
	const float FallbackMass = ResolveChassisMassKg(Root);
	return FMath::IsFinite(FallbackMass) && FallbackMass > 0.0f ? FallbackMass : 0.0f;
}

bool UCirrovaVehicleComponent::ValidateResolvedSettings(FString& OutError) const
{
	OutError.Reset();
	const FCirrovaResolvedVehicleSettings Resolved = BuildResolvedVehicleSettings(*this);
	FString ResolvedError;
	const bool bResolvedValid = ::ValidateResolvedSettings(Resolved, ResolvedError);
	TArray<FString> ExtraErrors;
	for (int32 Index = 0; Index < ActiveWheelConfigs.Num(); ++Index)
	{
		const FCirrovaWheelConfig& Config = ActiveWheelConfigs[Index];
		if (Config.Slot.SuspensionForcePointMode != ECirrovaSuspensionForcePointMode::FixedBodyPoint) { continue; }
		const float MaxOffsetCm = 2.0f * FMath::Max(Config.SuspensionMaxLength, 0.0f) * 100.0f;
		const float OffsetCm = static_cast<float>(
			(Config.Slot.SuspensionForcePointLocalCm - Config.MountLocation).Size());
		if (!FMath::IsFinite(OffsetCm) || (MaxOffsetCm > 0.0f && OffsetCm > MaxOffsetCm))
		{
			ExtraErrors.Add(FString::Printf(
				TEXT("Wheel[%d].SuspensionForcePointLocalCm: 距挂点超出 2×MaxLength 上限或非有限"),
				Index));
		}
	}
	if (bResolvedValid && ExtraErrors.IsEmpty())
	{
		return true;
	}
	OutError = ResolvedError;
	for (const FString& Error : ExtraErrors)
	{
		if (!OutError.IsEmpty()) { OutError += TEXT("\n"); }
		OutError += Error;
	}
	return false;
}

bool UCirrovaVehicleComponent::ExportSettingsRecord(
	TArray<uint8>& OutBinary,
	FString& OutJson,
	uint64& OutHash,
	FString& OutError
) const
{
	OutBinary.Reset();
	OutJson.Reset();
	OutHash = 0;
	OutError.Reset();
	const FCirrovaResolvedVehicleSettings Resolved = BuildResolvedVehicleSettings(*this);
	return ::EncodeSettingsRecord(Resolved, OutBinary, OutJson, OutHash, OutError);
}

bool UCirrovaVehicleComponent::DecodeSettingsRecord(
	const TArray<uint8>& InBinary,
	FString& OutJson,
	uint64& OutHash,
	FString& OutError
)
{
	OutJson.Reset();
	OutHash = 0;
	OutError.Reset();
	FCirrovaResolvedVehicleSettings Decoded;
	return ::DecodeSettingsRecord(InBinary, Decoded, OutJson, OutHash, OutError);
}

uint64 UCirrovaVehicleComponent::GetResolvedSettingsHash() const
{
	const FCirrovaResolvedVehicleSettings Resolved = BuildResolvedVehicleSettings(*this);
	TArray<uint8> Binary;
	FString Json;
	FString Error;
	uint64 Hash = 0;
	if (!::EncodeSettingsRecord(Resolved, Binary, Json, Hash, Error)) { return 0; }
	return Hash;
}

FString UCirrovaVehicleComponent::GetResolvedSettingsJson() const
{
	const FCirrovaResolvedVehicleSettings Resolved = BuildResolvedVehicleSettings(*this);
	TArray<uint8> Binary;
	FString Json;
	FString Error;
	uint64 Hash = 0;
	if (!::EncodeSettingsRecord(Resolved, Binary, Json, Hash, Error)) { return FString(); }
	return Json;
}

#pragma endregion

#pragma region 状态与重建

int32 UCirrovaVehicleComponent::GetWheelStableId(const int32 WheelIndex) const
{
	return WheelStableIds.IsValidIndex(WheelIndex) ? WheelStableIds[WheelIndex] : -1;
}

int32 UCirrovaVehicleComponent::FindWheelIndexByStableId(const int64 StableId) const
{
	for (int32 Index = 0; Index < WheelStableIds.Num(); ++Index)
	{
		if (WheelStableIds[Index] == StableId) { return Index; }
	}
	return INDEX_NONE;
}

ECirrovaRoleQueryResult UCirrovaVehicleComponent::ResolveWheelRole(
	const FName RoleName,
	FCirrovaRoleHandle& OutHandle
) const
{
	OutHandle = FCirrovaRoleHandle();
	if (!IsInGameThread()) { return ECirrovaRoleQueryResult::Unavailable; }
	return FCirrovaRoleBindingResolver::ResolveWheelRole(
		GetActiveRoleDeclarations(),
		GetActiveRoleProviderBindings(),
		RoleName,
		BuildRoleLayoutContext(),
		OutHandle
	);
}

ECirrovaRoleQueryResult UCirrovaVehicleComponent::ReadRoleField(
	const FName RoleName,
	const FName Field,
	FCirrovaRoleFieldSample& OutSample
) const
{
	OutSample = FCirrovaRoleFieldSample();
	OutSample.RoleName = RoleName;
	OutSample.FieldName = Field;
	if (!IsInGameThread()) { return ECirrovaRoleQueryResult::Unavailable; }
	if (RoleName.IsNone() || Field.IsNone()) { return ECirrovaRoleQueryResult::RoleInvalid; }

	const FCirrovaRoleLayoutContext Layout = BuildRoleLayoutContext();
	FCirrovaRoleHandle Handle;
	const ECirrovaRoleQueryResult HandleResult = FCirrovaRoleBindingResolver::ResolveRoleHandle(
		GetActiveRoleDeclarations(),
		GetActiveRoleProviderBindings(),
		RoleName,
		Layout,
		Handle
	);
	if (HandleResult != ECirrovaRoleQueryResult::HandleResolved) { return HandleResult; }
	if (!bPhysicsStateActive || ActiveRegisteredVehicleId == INDEX_NONE) { return ECirrovaRoleQueryResult::Unavailable; }
	if (bRoleIdentityRejected) { return ECirrovaRoleQueryResult::Unavailable; }

	if (Handle.ProviderKind == ECirrovaRoleProviderKind::Wheel)
	{
		FCirrovaWheelRoleSample WheelSample;
		ECirrovaRoleQueryResult SampleResult = ReadWheelRolePresentation(Handle, WheelSample);
		if (SampleResult != ECirrovaRoleQueryResult::SampleValid
			&& (SampleResult == ECirrovaRoleQueryResult::PendingSample
				|| SampleResult == ECirrovaRoleQueryResult::Unavailable))
		{
			SampleResult = ReadWheelRoleRaw(Handle, WheelSample);
		}
		if (SampleResult != ECirrovaRoleQueryResult::SampleValid) { return SampleResult; }

		const FCirrovaRoleFieldDescriptor* Descriptor = nullptr;
		for (const FCirrovaRoleFieldDescriptor& Candidate : CirrovaRoleContract::GetWheelFieldDescriptors())
		{
			if (Candidate.Name == Field)
			{
				Descriptor = &Candidate;
				break;
			}
		}
		if (!Descriptor) { return ECirrovaRoleQueryResult::RoleInvalid; }

		OutSample.ValueType = ECirrovaRoleSampleValueType::Float;
		switch (Descriptor->Field)
		{
		case ECirrovaRoleField::Travel:
			OutSample.FloatValue = WheelSample.TravelM;
			break;
		case ECirrovaRoleField::SteerAngle:
			OutSample.FloatValue = WheelSample.SteerAngleDegrees;
			break;
		case ECirrovaRoleField::SpinAngle:
			OutSample.FloatValue = WheelSample.SpinAngleRad;
			break;
		case ECirrovaRoleField::InContact:
			OutSample.ValueType = ECirrovaRoleSampleValueType::Bool;
			OutSample.bBoolValue = WheelSample.bInContact;
			OutSample.FloatValue = WheelSample.bInContact ? 1.0f : 0.0f;
			break;
		case ECirrovaRoleField::Validity:
			OutSample.FloatValue = 1.0f;
			break;
		default:
			return ECirrovaRoleQueryResult::RoleInvalid;
		}
		OutSample.bValid = true;
		OutSample.SampleTimeSeconds = WheelSample.SampleTimeSeconds;
		OutSample.VehicleGeneration = Handle.VehicleGeneration;
		OutSample.LayoutId = Handle.LayoutId;
		OutSample.bPresentation = WheelSample.bPresentation;
		return ECirrovaRoleQueryResult::SampleValid;
	}

	if (Handle.ProviderKind == ECirrovaRoleProviderKind::Module)
	{
		OutSample.ValueType = ECirrovaRoleSampleValueType::Float;
		OutSample.VehicleGeneration = Handle.VehicleGeneration;
		OutSample.LayoutId = Handle.LayoutId;
		OutSample.bPresentation = false;
		OutSample.SampleTimeSeconds =
			(bRoleSampleValid && RoleSampleGeneration == PhysicsGeneration) ? RoleSampleTimeSeconds : 0.0f;

		FCirrovaModuleOutputValue OutputValue;
		bool bFound = TryGetModuleOutputValue(Handle.ProviderStableId, Field, OutputValue);
		if (!bFound)
		{
			FName AlternateKey;
			if (Field == FName(TEXT("OmegaRadPerSec"))) { AlternateKey = FName(TEXT("ShaftOmegaRadPerSec")); }
			else if (Field == FName(TEXT("AngleRad"))) { AlternateKey = FName(TEXT("CumulativeAngleRad")); }
			else if (Field == FName(TEXT("TorqueNm"))) { AlternateKey = FName(TEXT("LoadTorqueNm")); }
			if (!AlternateKey.IsNone())
			{
				bFound = TryGetModuleOutputValue(Handle.ProviderStableId, AlternateKey, OutputValue);
			}
		}

		if (!bFound)
		{
			float GameplayValue = 0.0f;
			if (TryGetGameplayValue(Field, GameplayValue) && FMath::IsFinite(GameplayValue))
			{
				OutSample.FloatValue = GameplayValue;
				OutSample.bValid = true;
				return ECirrovaRoleQueryResult::SampleValid;
			}
			OutSample.bValid = false;
			return ECirrovaRoleQueryResult::PendingSample;
		}

		if (!OutputValue.bValid || !FMath::IsFinite(OutputValue.Value))
		{
			OutSample.bValid = false;
			return ECirrovaRoleQueryResult::PendingSample;
		}
		OutSample.FloatValue = OutputValue.Value;
		OutSample.bValid = true;
		return ECirrovaRoleQueryResult::SampleValid;
	}

	return ECirrovaRoleQueryResult::Unavailable;
}

ECirrovaRoleQueryResult UCirrovaVehicleComponent::ReadWheelRoleRaw(
	const FCirrovaRoleHandle& Handle,
	FCirrovaWheelRoleSample& OutSample
) const
{
	OutSample = FCirrovaWheelRoleSample();
	if (!IsInGameThread()) { return ECirrovaRoleQueryResult::Unavailable; }

	int32 Slot = INDEX_NONE;
	const ECirrovaRoleQueryResult HandleResult = FCirrovaRoleBindingResolver::ValidateWheelHandle(
		GetActiveRoleDeclarations(),
		GetActiveRoleProviderBindings(),
		Handle,
		BuildRoleLayoutContext(),
		Slot
	);
	if (HandleResult != ECirrovaRoleQueryResult::HandleResolved) { return HandleResult; }
	if (bRoleIdentityRejected) { return ECirrovaRoleQueryResult::Unavailable; }
	if (!bRoleSampleValid
		|| RoleSampleGeneration != PhysicsGeneration
		|| RoleSampleVehicleId != ActiveRegisteredVehicleId
		|| RoleSampleLayoutId != ActiveWheelLayoutId)
	{
		return ECirrovaRoleQueryResult::PendingSample;
	}
	if (!RoleRawSamples.IsValidIndex(Slot)
		|| RoleRawSamples[Slot].StableId != static_cast<int32>(Handle.ProviderStableId))
	{
		AppendRoleRuntimeDiagnostic(
			TEXT("Role.SampleIdentityMismatch"),
			Handle.RoleName,
			TEXT("槽位原始样本与句柄提供者稳定标识不匹配。")
		);
		return ECirrovaRoleQueryResult::Unavailable;
	}

	const FCirrovaRoleRawWheelCache& Cache = RoleRawSamples[Slot];
	OutSample.TravelM = Cache.TravelM;
	OutSample.SteerAngleDegrees = Cache.SteerAngleDegrees;
	OutSample.SpinAngleRad = Cache.SpinAngleRad;
	OutSample.bInContact = Cache.bInContact;
	OutSample.RoleName = Handle.RoleName;
	OutSample.ProviderStableId = Handle.ProviderStableId;
	OutSample.WheelSlot = Slot;
	OutSample.VehicleGeneration = Handle.VehicleGeneration;
	OutSample.LayoutId = Handle.LayoutId;
	OutSample.SampleTimeSeconds = RoleSampleTimeSeconds;
	OutSample.bPresentation = false;
	return ECirrovaRoleQueryResult::SampleValid;
}

ECirrovaRoleQueryResult UCirrovaVehicleComponent::ReadWheelRolePresentation(
	const FCirrovaRoleHandle& Handle,
	FCirrovaWheelRoleSample& OutSample
) const
{
	OutSample = FCirrovaWheelRoleSample();
	if (!IsInGameThread()) { return ECirrovaRoleQueryResult::Unavailable; }

	int32 Slot = INDEX_NONE;
	const ECirrovaRoleQueryResult HandleResult = FCirrovaRoleBindingResolver::ValidateWheelHandle(
		GetActiveRoleDeclarations(),
		GetActiveRoleProviderBindings(),
		Handle,
		BuildRoleLayoutContext(),
		Slot
	);
	if (HandleResult != ECirrovaRoleQueryResult::HandleResolved) { return HandleResult; }
	if (bRoleIdentityRejected) { return ECirrovaRoleQueryResult::Unavailable; }
	if (!bRoleSampleValid
		|| RoleSampleGeneration != PhysicsGeneration
		|| RoleSampleVehicleId != ActiveRegisteredVehicleId
		|| RoleSampleLayoutId != ActiveWheelLayoutId)
	{
		return ECirrovaRoleQueryResult::PendingSample;
	}
	if (!RoleRawSamples.IsValidIndex(Slot)
		|| RoleRawSamples[Slot].StableId != static_cast<int32>(Handle.ProviderStableId)
		|| !InterpolatedWheels.IsValidIndex(Slot))
	{
		AppendRoleRuntimeDiagnostic(
			TEXT("Role.SampleIdentityMismatch"),
			Handle.RoleName,
			TEXT("表现样本与句柄提供者身份或布局不匹配。")
		);
		return ECirrovaRoleQueryResult::Unavailable;
	}

	const FCirrovaInterpolatedWheelState& Wheel = InterpolatedWheels[Slot];
	OutSample.TravelM = Wheel.RestLength - Wheel.SuspensionLength;
	OutSample.SteerAngleDegrees = Wheel.SteeringAngleDegrees;
	OutSample.SpinAngleRad = Wheel.WheelAngleRad;
	OutSample.bInContact = Wheel.bInContact;
	OutSample.RoleName = Handle.RoleName;
	OutSample.ProviderStableId = Handle.ProviderStableId;
	OutSample.WheelSlot = Slot;
	OutSample.VehicleGeneration = Handle.VehicleGeneration;
	OutSample.LayoutId = Handle.LayoutId;
	OutSample.SampleTimeSeconds = RoleSampleTimeSeconds;
	OutSample.bPresentation = true;
	return ECirrovaRoleQueryResult::SampleValid;
}

TArray<FCirrovaRoleDiagnostic> UCirrovaVehicleComponent::GetRoleDiagnostics() const
{
	TArray<FCirrovaRoleDiagnostic> Diagnostics;
	FCirrovaRoleBindingResolver::CollectDiagnostics(
		GetActiveRoleDeclarations(),
		GetActiveRoleProviderBindings(),
		BuildRoleLayoutContext(),
		Diagnostics
	);
	Diagnostics.Append(RoleRuntimeDiagnostics);
	return Diagnostics;
}

FCirrovaRoleTopologySnapshot UCirrovaVehicleComponent::GetRoleTopologySnapshot() const
{
	FCirrovaRoleTopologySnapshot Snapshot;
	Snapshot.GraphEdgeCount = GraphEdgeCount;
	Snapshot.GraphPortCount = GraphPortCount;
	Snapshot.RotationalIslandCount = RotationalIslandCount;
	return Snapshot;
}

void UCirrovaVehicleComponent::ResetRoleObservationState(const bool bIdentityRejected)
{
	bRoleSampleValid = false;
	bRoleIdentityRejected = bIdentityRejected;
	RoleSampleGeneration = 0;
	RoleSampleVehicleId = INDEX_NONE;
	RoleSampleLayoutId = 0;
	RoleSampleTimeSeconds = 0.0f;
	RoleRawSamples.Reset();
	if (!bIdentityRejected) { RoleRuntimeDiagnostics.Reset(); }
}

void UCirrovaVehicleComponent::AppendRoleRuntimeDiagnostic(
	const FName Code,
	const FName RoleName,
	FString Message
) const
{
	for (const FCirrovaRoleDiagnostic& Existing : RoleRuntimeDiagnostics)
	{
		if (Existing.Code == Code && Existing.RoleName == RoleName && Existing.Message == Message)
		{
			return;
		}
	}
	if (RoleRuntimeDiagnostics.Num() >= 32) { RoleRuntimeDiagnostics.RemoveAt(0); }

	FCirrovaRoleDiagnostic Diagnostic;
	Diagnostic.Severity = ECirrovaRoleDiagnosticSeverity::Error;
	Diagnostic.Code = Code;
	Diagnostic.RoleName = RoleName;
	Diagnostic.Message = MoveTemp(Message);
	RoleRuntimeDiagnostics.Add(MoveTemp(Diagnostic));
}

void UCirrovaVehicleComponent::RefreshCachedTopologyCounts(const FCirrovaModulePlan& Plan)
{
	if (!Plan.Simulator)
	{
		GraphEdgeCount = 0;
		GraphPortCount = 0;
		RotationalIslandCount = 0;
		return;
	}
	const CirrovaContainer::FSimulator& Simulator = *Plan.Simulator;
	GraphEdgeCount = static_cast<int32>(Simulator.Graph().EdgeIds().size());
	GraphPortCount = static_cast<int32>(Simulator.Graph().PortIds().size());
	RotationalIslandCount = static_cast<int32>(Simulator.Compiled().DrivetrainIslands().size());
}

FCirrovaRoleLayoutContext UCirrovaVehicleComponent::BuildRoleLayoutContext() const
{
	RoleLayoutModuleStableIds.Reset();
	if (AcceptedModuleGraph.IsSet())
	{
		for (const FCirrovaGraphModule& Module : AcceptedModuleGraph->Modules)
		{
			if (Module.bEnabled && Module.StableId > 0) { RoleLayoutModuleStableIds.Add(Module.StableId); }
		}
	}
	else
	{
		for (const FCirrovaEffectiveModuleBehaviorSource& Source : EffectiveModuleBehaviorSources)
		{
			if (Source.ModuleStableId > 0) { RoleLayoutModuleStableIds.Add(Source.ModuleStableId); }
		}
	}

	FCirrovaRoleLayoutContext Context;
	Context.bPhysicsActive = bPhysicsStateActive && ActiveRegisteredVehicleId != INDEX_NONE;
	Context.ComponentInstanceId = ComponentInstanceId;
	Context.VehicleGeneration = PhysicsGeneration;
	Context.LayoutId = ActiveWheelLayoutId;
	Context.WheelStableIds = &ActiveWheelStableIds;
	Context.ModuleStableIds = &RoleLayoutModuleStableIds;
	return Context;
}

bool UCirrovaVehicleComponent::CanInterpolateFromPrevious(
	const FCirrovaVehicleOutput* Previous,
	const FCirrovaVehicleOutput& Current
) const
{
	if (!Previous) { return false; }
	if (Previous->VehicleId != Current.VehicleId
		|| Previous->WheelLayoutId != Current.WheelLayoutId
		|| Current.WheelLayoutId != static_cast<uint64>(ActiveWheelLayoutId)
		|| Current.Wheels.Num() != ActiveWheelStableIds.Num()
		|| Previous->Wheels.Num() != Current.Wheels.Num())
	{
		return false;
	}
	for (int32 Index = 0; Index < Current.Wheels.Num(); ++Index)
	{
		const int32 ExpectedStableId = ActiveWheelStableIds[Index];
		if (Current.Wheels[Index].StableId != ExpectedStableId
			|| Previous->Wheels[Index].StableId != ExpectedStableId)
		{
			return false;
		}
	}
	return true;
}

void UCirrovaVehicleComponent::UpdateRoleRawSamplesFromOutput(const FCirrovaVehicleOutput& Output)
{
	if (!bPhysicsStateActive || ActiveRegisteredVehicleId == INDEX_NONE)
	{
		ResetRoleObservationState(false);
		return;
	}

	FName MismatchCode;
	FString MismatchMessage;
	if (Output.VehicleId != ActiveRegisteredVehicleId)
	{
		MismatchCode = TEXT("Role.VehicleInstanceMismatch");
		MismatchMessage = FString::Printf(
			TEXT("输出车辆实例 %d 与当前注册实例 %d 不一致。"),
			Output.VehicleId,
			ActiveRegisteredVehicleId
		);
	}
	else if (Output.WheelLayoutId != static_cast<uint64>(ActiveWheelLayoutId))
	{
		MismatchCode = TEXT("Role.LayoutMismatch");
		MismatchMessage = FString::Printf(
			TEXT("输出轮布局标识 %llu 与当前布局 %lld 不一致。"),
			Output.WheelLayoutId,
			ActiveWheelLayoutId
		);
	}
	else if (Output.Wheels.Num() != ActiveWheelStableIds.Num())
	{
		MismatchCode = TEXT("Role.WheelCountMismatch");
		MismatchMessage = FString::Printf(
			TEXT("输出车轮数量 %d 与当前布局 %d 不一致。"),
			Output.Wheels.Num(),
			ActiveWheelStableIds.Num()
		);
	}
	else
	{
		for (int32 Index = 0; Index < Output.Wheels.Num(); ++Index)
		{
			const FCirrovaWheelOutput& Wheel = Output.Wheels[Index];
			if (Wheel.StableId != ActiveWheelStableIds[Index])
			{
				MismatchCode = TEXT("Role.WheelIdentityMismatch");
				MismatchMessage = FString::Printf(
					TEXT("输出槽位 %d 的稳定标识 %d 与当前布局 %d 不一致。"),
					Index,
					Wheel.StableId,
					ActiveWheelStableIds[Index]
				);
				break;
			}
			if (!FMath::IsFinite(Wheel.SuspensionLength) || !FMath::IsFinite(Wheel.RestLength)
				|| !FMath::IsFinite(Wheel.SteeringAngleDegrees) || !FMath::IsFinite(Wheel.WheelAngleRad))
			{
				MismatchCode = TEXT("Role.NonFiniteSample");
				MismatchMessage = FString::Printf(
					TEXT("输出槽位 %d（稳定标识 %d）的角色字段包含非有限值。"),
					Index,
					Wheel.StableId
				);
				break;
			}
		}
	}

	if (!MismatchCode.IsNone())
	{
		bRoleSampleValid = false;
		bRoleIdentityRejected = true;
		RoleRawSamples.Reset();
		RoleSampleGeneration = 0;
		RoleSampleVehicleId = INDEX_NONE;
		RoleSampleLayoutId = 0;
		RoleSampleTimeSeconds = 0.0f;
		AppendRoleRuntimeDiagnostic(MismatchCode, NAME_None, MismatchMessage);
		if (!bWarnedRoleIdentityMismatch)
		{
			bWarnedRoleIdentityMismatch = true;
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 角色观测：无法证明输出数据身份（%s），角色读取返回不可用。"),
				*MismatchMessage
			);
		}
		return;
	}

	RoleRawSamples.SetNum(Output.Wheels.Num());
	for (int32 Index = 0; Index < Output.Wheels.Num(); ++Index)
	{
		const FCirrovaWheelOutput& Wheel = Output.Wheels[Index];
		FCirrovaRoleRawWheelCache& Cache = RoleRawSamples[Index];
		Cache.StableId = Wheel.StableId;
		Cache.TravelM = Wheel.RestLength - Wheel.SuspensionLength;
		Cache.SteerAngleDegrees = Wheel.SteeringAngleDegrees;
		Cache.SpinAngleRad = Wheel.WheelAngleRad;
		Cache.bInContact = Wheel.bInContact;
	}
	bRoleSampleValid = true;
	bRoleIdentityRejected = false;
	RoleSampleGeneration = PhysicsGeneration;
	RoleSampleVehicleId = Output.VehicleId;
	RoleSampleLayoutId = static_cast<int64>(Output.WheelLayoutId);
	RoleSampleTimeSeconds = Output.InternalTime;
	bWarnedRoleIdentityMismatch = false;
}

const TArray<FCirrovaWheelConfig>& UCirrovaVehicleComponent::GetActiveWheelConfigs() const
{
	static const TArray<FCirrovaWheelConfig> EmptyConfigs;
	return (bDefinitionActive || IsTestPresetConfiguration()) ? ActiveWheelConfigs : EmptyConfigs;
}

const TArray<FCirrovaAxleConfig>& UCirrovaVehicleComponent::GetActiveAxles() const
{
	static const TArray<FCirrovaAxleConfig> EmptyAxles;
	return (bDefinitionActive || IsTestPresetConfiguration()) ? ActiveAxles : EmptyAxles;
}

ECirrovaDriveLayout UCirrovaVehicleComponent::GetActiveDriveLayout() const
{
	return (bDefinitionActive || IsTestPresetConfiguration()) ? ActiveDriveLayout : ECirrovaDriveLayout::AWD;
}

const TArray<FCirrovaRoleDeclaration>& UCirrovaVehicleComponent::GetActiveRoleDeclarations() const
{
	return EffectiveRoleDeclarations;
}

const TArray<FCirrovaRoleProviderBinding>& UCirrovaVehicleComponent::GetActiveRoleProviderBindings() const
{
	return EffectiveRoleProviderBindings;
}

bool UCirrovaVehicleComponent::TryGetEffectiveRoleBinding(
	const FName RoleName,
	FCirrovaEffectiveRoleBinding& OutBinding
) const
{
	OutBinding = FCirrovaEffectiveRoleBinding();
	if ((!bDefinitionActive && !IsTestPresetConfiguration()) || RoleName.IsNone()) { return false; }

	const TArray<FCirrovaRoleDeclaration>& Declarations = GetActiveRoleDeclarations();
	const FCirrovaRoleDeclaration* Declaration = Declarations.FindByPredicate(
		[RoleName](const FCirrovaRoleDeclaration& Candidate)
		{
			return Candidate.RoleName == RoleName;
		}
	);
	if (!Declaration) { return false; }

	OutBinding.RoleName = RoleName;
	OutBinding.RoleType = Declaration->Type;

	const FCirrovaRoleProviderBinding* InstanceBinding = RoleProviderBindings.FindByPredicate(
		[RoleName](const FCirrovaRoleProviderBinding& Candidate)
		{
			return Candidate.RoleName == RoleName;
		}
	);
	if (InstanceBinding)
	{
		OutBinding.Binding = *InstanceBinding;
		OutBinding.Source = ECirrovaBindingSource::InstanceOverride;
		return true;
	}

	const FCirrovaRoleProviderBinding* EffectiveBinding = EffectiveRoleProviderBindings.FindByPredicate(
		[RoleName](const FCirrovaRoleProviderBinding& Candidate)
		{
			return Candidate.RoleName == RoleName;
		}
	);
	if (!EffectiveBinding) { return false; }
	OutBinding.Binding = *EffectiveBinding;
	OutBinding.Source = ECirrovaBindingSource::AssetDefault;
	return true;
}

bool UCirrovaVehicleComponent::TryGetResolvedRoleMountPose(
	const FName RoleName,
	FTransform& OutChassisLocal
) const
{
	if ((!bDefinitionActive && !IsTestPresetConfiguration()) || RoleName.IsNone()) { return false; }
	const FTransform* Pose = ResolvedRoleMountPoses.Find(RoleName);
	if (!Pose) { return false; }
	OutChassisLocal = *Pose;
	return true;
}

TArray<FCirrovaDefinitionDiagnostic> UCirrovaVehicleComponent::ValidateVehicleDefinition(
	UCirrovaVehicleDefinition* Definition
) const
{
	FCirrovaCompiledVehicleDefinition Compiled;
	FCirrovaDefinitionCompiler::ResolveForInstance(Definition, this, Compiled);
	return Compiled.Diagnostics;
}

void UCirrovaVehicleComponent::StoreDefinitionDiagnostics(
	TArray<FCirrovaDefinitionDiagnostic> Diagnostics
)
{
	DefinitionDiagnostics = MoveTemp(Diagnostics);
}

UCirrovaVehicleComponent::FCirrovaDefinitionRuntimeSnapshot
UCirrovaVehicleComponent::CaptureDefinitionRuntimeSnapshot() const
{
	FCirrovaDefinitionRuntimeSnapshot Snapshot;
	Snapshot.VehicleDefinition = VehicleDefinition;
	Snapshot.bDefinitionActive = bDefinitionActive;
	Snapshot.AppliedDefinitionSignature = AppliedDefinitionSignature;
	Snapshot.EffectiveRoleDeclarations = EffectiveRoleDeclarations;
	Snapshot.EffectiveRoleProviderBindings = EffectiveRoleProviderBindings;
	Snapshot.ResolvedRoleMountPoses = ResolvedRoleMountPoses;
	Snapshot.ActiveWheelConfigs = ActiveWheelConfigs;
	Snapshot.ActiveAxles = ActiveAxles;
	Snapshot.ActiveDriveLayout = ActiveDriveLayout;
	Snapshot.WheelEnabled = WheelEnabled;
	Snapshot.InputContract = ActiveInputContract;
	Snapshot.ModuleNodeOverrides = ActiveModuleNodeOverrides;
	Snapshot.EffectiveModuleBehaviorSources = EffectiveModuleBehaviorSources;
	Snapshot.EffectivePresentationRules = EffectivePresentationRules;
	Snapshot.AppliedModuleDefinitions = AppliedModuleDefinitions;
	Snapshot.EffectiveBehaviorTemplates = EffectiveBehaviorTemplates;
	Snapshot.bHadAcceptedModuleGraph = AcceptedModuleGraph.IsSet();
	if (AcceptedModuleGraph.IsSet()) { Snapshot.AcceptedModuleGraph = AcceptedModuleGraph.GetValue(); }
#if WITH_DEV_AUTOMATION_TESTS
	Snapshot.bTestPresetConfiguration = bTestPresetConfiguration;
#endif
	Snapshot.DefinitionDiagnostics = DefinitionDiagnostics;
	return Snapshot;
}

void UCirrovaVehicleComponent::RestoreDefinitionRuntimeSnapshot(
	const FCirrovaDefinitionRuntimeSnapshot& Snapshot
)
{
	VehicleDefinition = Snapshot.VehicleDefinition;
	bDefinitionActive = Snapshot.bDefinitionActive;
	AppliedDefinitionSignature = Snapshot.AppliedDefinitionSignature;
	EffectiveRoleDeclarations = Snapshot.EffectiveRoleDeclarations;
	EffectiveRoleProviderBindings = Snapshot.EffectiveRoleProviderBindings;
	ResolvedRoleMountPoses = Snapshot.ResolvedRoleMountPoses;
	ActiveWheelConfigs = Snapshot.ActiveWheelConfigs;
	ActiveAxles = Snapshot.ActiveAxles;
	ActiveDriveLayout = Snapshot.ActiveDriveLayout;
	WheelEnabled = Snapshot.WheelEnabled;
	ActiveInputContract = Snapshot.InputContract;
	ActiveModuleNodeOverrides = Snapshot.ModuleNodeOverrides;
	EffectiveModuleBehaviorSources = Snapshot.EffectiveModuleBehaviorSources;
	EffectivePresentationRules = Snapshot.EffectivePresentationRules;
	AppliedModuleDefinitions = Snapshot.AppliedModuleDefinitions;
	EffectiveBehaviorTemplates = Snapshot.EffectiveBehaviorTemplates;
	if (Snapshot.bHadAcceptedModuleGraph) { AcceptedModuleGraph = Snapshot.AcceptedModuleGraph; }
	else { AcceptedModuleGraph.Reset(); }
#if WITH_DEV_AUTOMATION_TESTS
	bTestPresetConfiguration = Snapshot.bTestPresetConfiguration;
#endif
	DefinitionDiagnostics = Snapshot.DefinitionDiagnostics;
}

bool UCirrovaVehicleComponent::ApplyVehicleDefinitionInternal(
	UCirrovaVehicleDefinition* Definition,
	const bool bActiveRuntime,
	TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics
)
{
	OutDiagnostics.Reset();
	const FString AssetPath = Definition ? Definition->GetPathName() : TEXT("<null>");
	const auto AddError = [&OutDiagnostics, &AssetPath](
		const FName Code,
		const FName FieldName,
		FString Expected,
		FString Actual,
		FString SuggestedAction,
		FString Message)
	{
		FCirrovaDefinitionDiagnostic Diagnostic;
		Diagnostic.Severity = ECirrovaDefinitionDiagnosticSeverity::Error;
		Diagnostic.Code = Code;
		Diagnostic.AssetPath = AssetPath;
		Diagnostic.FieldName = FieldName;
		Diagnostic.Expected = MoveTemp(Expected);
		Diagnostic.Actual = MoveTemp(Actual);
		Diagnostic.SuggestedAction = MoveTemp(SuggestedAction);
		Diagnostic.Message = MoveTemp(Message);
		OutDiagnostics.Add(MoveTemp(Diagnostic));
	};

	if (!IsInGameThread())
	{
		AddError(TEXT("Definition.Thread"), NAME_None, TEXT("game thread"), TEXT("non-game thread"),
			TEXT("在游戏线程应用载具定义。"), TEXT("载具定义只能在游戏线程解析。"));
		return false;
	}
	if (!Definition)
	{
		AddError(TEXT("Definition.Null"), NAME_None, TEXT("valid definition asset"), TEXT("null"),
			TEXT("指定有效的载具定义资产或清除定义。"), TEXT("载具定义资产为空。"));
		return false;
	}

	FCirrovaCompiledVehicleDefinition Compiled;
	if (!FCirrovaDefinitionCompiler::ResolveForInstance(Definition, this, Compiled) || Compiled.HasErrors())
	{
		OutDiagnostics = MoveTemp(Compiled.Diagnostics);
		return false;
	}
	OutDiagnostics = Compiled.Diagnostics;

	if (bDefinitionActive && VehicleDefinition == Definition
		&& AppliedDefinitionSignature == Compiled.ContentSignature)
	{
		return true;
	}

	const FCirrovaDefinitionRuntimeSnapshot Previous = CaptureDefinitionRuntimeSnapshot();

	// 先切换到编译后的输入契约/节点覆盖，确保后续构建使用一致状态。
	ActiveInputContract = Compiled.InputContract;
	ActiveModuleNodeOverrides = Compiled.ModuleNodeOverrides;
#if WITH_DEV_AUTOMATION_TESTS
	bTestPresetConfiguration = false;
#endif

	VehicleDefinition = Definition;
	bDefinitionActive = true;
	AppliedDefinitionSignature = Compiled.ContentSignature;
	EffectiveRoleDeclarations = MoveTemp(Compiled.RoleDeclarations);
	EffectiveRoleProviderBindings = MoveTemp(Compiled.RoleProviderBindings);
	ResolvedRoleMountPoses = MoveTemp(Compiled.ResolvedRoleMountPoses);
	ActiveWheelConfigs = MoveTemp(Compiled.WheelConfigs);
	ActiveAxles = MoveTemp(Compiled.Axles);
	ActiveDriveLayout = Compiled.DriveLayout;
	WheelEnabled.Init(true, ActiveWheelConfigs.Num());
	AcceptedModuleGraph = Compiled.ModuleGraph;

	TArray<FCirrovaResolvedModuleDefinition> ResolvedDefinitions;
	ResolvedDefinitions.Reserve(Compiled.ResolvedModules.Num());
	for (const FCirrovaResolvedModuleInstance& Instance : Compiled.ResolvedModules)
	{
		ResolvedDefinitions.Add(Instance.Definition);
	}
	AppliedModuleDefinitions = ResolvedDefinitions;

	TArray<FCirrovaEffectiveModuleBehaviorSource> NewBehaviorSources;
	TArray<FCirrovaEffectivePresentationRule> NewPresentationRules;
	TArray<FCirrovaPresentationHandlerBinding> NewPresentationHandlerBindings;
	BuildModuleDerivedRuntimeState(
		Compiled.ModuleGraph,
		ResolvedDefinitions,
		NewBehaviorSources,
		NewPresentationRules,
		NewPresentationHandlerBindings);
	EffectiveModuleBehaviorSources = MoveTemp(NewBehaviorSources);
	EffectivePresentationRules = MoveTemp(NewPresentationRules);
	EffectiveBehaviorTemplates.Reset();

	if (bActiveRuntime && bPhysicsStateActive)
	{
		FString RebuildError;
		if (!TryRebuildTopology(RebuildError))
		{
			RestoreDefinitionRuntimeSnapshot(Previous);
			AddError(TEXT("Definition.RebuildFailed"), TEXT("Topology"),
				TEXT("successful topology rebuild"), RebuildError,
				TEXT("检查定义与当前 Actor 的结构兼容性后重试。"), TEXT("定义应用后的拓扑重建失败。"));
			return false;
		}
	}
	else if (bActiveRuntime && bBeginPlayCalled && !bEndedPlay)
	{
		// 组件在 BeginPlay 时因无定义而停用，或清除定义后处于闲置：重新尝试初始化。
		bInitializationFailed = false;
		SetComponentTickEnabled(true);
		TryInitializePhysics();
		if (bInitializationFailed)
		{
			RestoreDefinitionRuntimeSnapshot(Previous);
			AddError(TEXT("Definition.InitializeFailed"), TEXT("Topology"),
				TEXT("successful physics initialization"), TEXT("failed"),
				TEXT("检查定义与当前 Actor 的结构兼容性后重试。"), TEXT("定义应用后的组件初始化失败。"));
			return false;
		}
	}
	ActivePresentationHandlerBindings = MoveTemp(NewPresentationHandlerBindings);
	ReconcilePresentationHandlers();
	if (bBeginPlayCalled && !bEndedPlay) { SubscribeModuleCatalogChanges(); }
	return true;
}

bool UCirrovaVehicleComponent::ClearVehicleDefinitionInternal(
	const bool bActiveRuntime,
	TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics
)
{
	OutDiagnostics.Reset();
	const auto AddError = [&OutDiagnostics](
		const FName Code,
		const FName FieldName,
		FString Expected,
		FString Actual,
		FString SuggestedAction,
		FString Message)
	{
		FCirrovaDefinitionDiagnostic Diagnostic;
		Diagnostic.Severity = ECirrovaDefinitionDiagnosticSeverity::Error;
		Diagnostic.Code = Code;
		Diagnostic.FieldName = FieldName;
		Diagnostic.Expected = MoveTemp(Expected);
		Diagnostic.Actual = MoveTemp(Actual);
		Diagnostic.SuggestedAction = MoveTemp(SuggestedAction);
		Diagnostic.Message = MoveTemp(Message);
		OutDiagnostics.Add(MoveTemp(Diagnostic));
	};

	if (!IsInGameThread())
	{
		AddError(TEXT("Definition.Thread"), NAME_None, TEXT("game thread"), TEXT("non-game thread"),
			TEXT("在游戏线程清除载具定义。"), TEXT("清除定义只能在游戏线程执行。"));
		return false;
	}
	UnsubscribeModuleCatalogChanges();
#if WITH_DEV_AUTOMATION_TESTS
	bTestPresetConfiguration = false;
#endif
	if (!bDefinitionActive)
	{
		VehicleDefinition = nullptr;
		ActiveInputContract.Reset();
		ActiveModuleNodeOverrides.Reset();
		EffectiveModuleBehaviorSources.Reset();
		EffectivePresentationRules.Reset();
		AppliedModuleDefinitions.Reset();
		EffectiveBehaviorTemplates.Reset();
		ReleaseAllPresentationHandlers();
		DefinitionDiagnostics.Reset();
		OutDiagnostics.Reset();
		return true;
	}

	VehicleDefinition = nullptr;
	bDefinitionActive = false;
	AppliedDefinitionSignature = 0;
	EffectiveRoleDeclarations.Reset();
	EffectiveRoleProviderBindings.Reset();
	ResolvedRoleMountPoses.Reset();
	ActiveWheelConfigs.Reset();
	ActiveAxles.Reset();
	ActiveDriveLayout = ECirrovaDriveLayout::AWD;
	WheelEnabled.Reset();
	ActiveInputContract.Reset();
	ActiveModuleNodeOverrides.Reset();
	EffectiveModuleBehaviorSources.Reset();
	EffectivePresentationRules.Reset();
	AppliedModuleDefinitions.Reset();
	EffectiveBehaviorTemplates.Reset();
	ReleaseAllPresentationHandlers();
	AcceptedModuleGraph.Reset();

	if (bActiveRuntime && bPhysicsStateActive)
	{
		TeardownPhysics(true);
	}
	if (bActiveRuntime)
	{
		// 清除后组件处于未配置闲置状态：停用 tick，避免自动重试产生无定义初始化诊断。
		bInitializationFailed = true;
		SetComponentTickEnabled(false);
	}

	DefinitionDiagnostics.Reset();
	OutDiagnostics.Reset();
	return true;
}

bool UCirrovaVehicleComponent::TryApplyVehicleDefinition(
	UCirrovaVehicleDefinition* Definition,
	TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics
)
{
	TArray<FCirrovaDefinitionDiagnostic> Diagnostics;
	const bool bApplied = ApplyVehicleDefinitionInternal(Definition, true, Diagnostics);
	OutDiagnostics = Diagnostics;
	StoreDefinitionDiagnostics(MoveTemp(Diagnostics));
	return bApplied;
}

bool UCirrovaVehicleComponent::TryClearVehicleDefinition(
	TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics
)
{
	TArray<FCirrovaDefinitionDiagnostic> Diagnostics;
	const bool bCleared = ClearVehicleDefinitionInternal(true, Diagnostics);
	OutDiagnostics = Diagnostics;
	if (bCleared) { DefinitionDiagnostics.Reset(); }
	else { StoreDefinitionDiagnostics(MoveTemp(Diagnostics)); }
	return bCleared;
}

bool UCirrovaVehicleComponent::IsTestPresetConfiguration() const
{
#if WITH_DEV_AUTOMATION_TESTS
	return bTestPresetConfiguration;
#else
	return false;
#endif
}

void UCirrovaVehicleComponent::ResetTestPresetConfiguration()
{
#if WITH_DEV_AUTOMATION_TESTS
	if (!bTestPresetConfiguration) { return; }
	bTestPresetConfiguration = false;
	bDefinitionActive = false;
	AppliedDefinitionSignature = 0;
	ActiveWheelConfigs.Reset();
	ActiveAxles.Reset();
	ActiveDriveLayout = ECirrovaDriveLayout::AWD;
	EffectiveRoleDeclarations.Reset();
	EffectiveRoleProviderBindings.Reset();
	ResolvedRoleMountPoses.Reset();
	WheelEnabled.Reset();
	AcceptedModuleGraph.Reset();
	ActiveInputContract.Reset();
	ActiveModuleNodeOverrides.Reset();
	AppliedModuleDefinitions.Reset();
	EffectiveModuleBehaviorSources.Reset();
	EffectivePresentationRules.Reset();
	EffectiveBehaviorTemplates.Reset();
#endif
}

#if WITH_DEV_AUTOMATION_TESTS
void UCirrovaVehicleComponent::SetTestPresetConfiguration(
	const TArray<FCirrovaWheelConfig>& InWheelConfigs,
	const TArray<FCirrovaAxleConfig>& InAxles,
	const ECirrovaDriveLayout InDriveLayout,
	const TArray<FCirrovaRoleDeclaration>& InRoleDeclarations,
	const TArray<FCirrovaRoleProviderBinding>& InRoleProviderBindings
)
{
	if (!IsInGameThread()) { return; }
	ActiveWheelConfigs = InWheelConfigs;
	ActiveAxles = InAxles;
	ActiveDriveLayout = InDriveLayout;
	EffectiveRoleDeclarations = InRoleDeclarations;
	EffectiveRoleProviderBindings = InRoleProviderBindings;
	WheelEnabled.Init(true, ActiveWheelConfigs.Num());
	bTestPresetConfiguration = true;
	bDefinitionActive = true;
	VehicleDefinition = nullptr;
	AppliedDefinitionSignature = 0;
	ResolvedRoleMountPoses.Reset();
	AcceptedModuleGraph.Reset();
	ActiveInputContract.Reset();
	ActiveModuleNodeOverrides.Reset();
	AppliedModuleDefinitions.Reset();
	EffectiveModuleBehaviorSources.Reset();
	EffectivePresentationRules.Reset();
	EffectiveBehaviorTemplates.Reset();
	ReleaseAllPresentationHandlers();
	DefinitionDiagnostics.Reset();
	if (bBeginPlayCalled && !bEndedPlay)
	{
		bInitializationFailed = false;
		SetComponentTickEnabled(true);
		TryInitializePhysics();
	}
}
#endif

void UCirrovaVehicleComponent::SetPresentationBindings(
	const TArray<FCirrovaPresentationBinding>& Bindings
)
{
	if (!IsInGameThread()) { return; }
	RestorePresentationTargets();
	PresentationRuntimes.Reset();
	PresentationDiagnostics.RemoveAll([](const FCirrovaPresentationDiagnostic& Diagnostic)
	{
		return !Diagnostic.BindingName.ToString().StartsWith(TEXT("Handler:"));
	});
	PresentationBindings = Bindings;
	RebuildPresentationPlan();
}

void UCirrovaVehicleComponent::ClearPresentationBindings()
{
	if (!IsInGameThread()) { return; }
	RestorePresentationTargets();
	PresentationRuntimes.Reset();
	PresentationBindings.Reset();
	PresentationDiagnostics.RemoveAll([](const FCirrovaPresentationDiagnostic& Diagnostic)
	{
		return !Diagnostic.BindingName.ToString().StartsWith(TEXT("Handler:"));
	});
	RefreshGtPresentationPlan();
}

void UCirrovaVehicleComponent::SetPresentationEnabled(const bool bEnabled)
{
	if (!IsInGameThread()) { return; }
	if (bPresentationEnabled == bEnabled)
	{
		if (!bEnabled) { RestorePresentationTargets(); }
		return;
	}
	bPresentationEnabled = bEnabled;
	if (bPresentationEnabled) { RebuildPresentationPlan(); }
	else
	{
		RestorePresentationTargets();
		RefreshGtPresentationPlan();
	}
}

TArray<FName> UCirrovaVehicleComponent::GetPresentationRoleNames() const
{
	TArray<FName> Names;
	for (const FCirrovaRoleDeclaration& Declaration : GetActiveRoleDeclarations())
	{
		if (!Declaration.RoleName.IsNone()) { Names.AddUnique(Declaration.RoleName); }
	}
	return Names;
}

bool UCirrovaVehicleComponent::TryGetPresentationSample(
	const int32 BindingIndex,
	FCirrovaPresentationSample& OutSample
) const
{
	OutSample = FCirrovaPresentationSample();
	if (!PresentationRuntimes.IsValidIndex(BindingIndex)) { return false; }
	const FCirrovaPresentationRuntime& Runtime = PresentationRuntimes[BindingIndex];
	if (!Runtime.bValid || !Runtime.LastSample.bValid) { return false; }
	OutSample = Runtime.LastSample;
	return true;
}

int32 UCirrovaVehicleComponent::GetPresentationHandlerInstanceCount() const
{
	if (!IsInGameThread()) { return 0; }
	return PresentationHandlerRuntimes.Num();
}

UCirrovaPresentationHandler* UCirrovaVehicleComponent::FindPresentationHandlerInstance(
	const int64 ModuleStableId
) const
{
	if (!IsInGameThread()) { return nullptr; }
	for (const FCirrovaPresentationHandlerRuntime& Runtime : PresentationHandlerRuntimes)
	{
		if (Runtime.ModuleStableId != ModuleStableId) { continue; }
		UCirrovaPresentationHandler* Instance = Runtime.Instance.Get();
		return Instance && IsValid(Instance) ? Instance : nullptr;
	}
	return nullptr;
}

TArray<FCirrovaPresentationDiagnostic> UCirrovaVehicleComponent::ValidatePresentationBindings() const
{
	TArray<FCirrovaPresentationRuntime> TempRuntimes;
	TArray<FCirrovaPresentationDiagnostic> Diagnostics;
	PreparePresentationRuntimes(TempRuntimes, Diagnostics, false);
	return Diagnostics;
}

bool UCirrovaVehicleComponent::PreparePresentationRuntimes(
	TArray<FCirrovaPresentationRuntime>& OutRuntimes,
	TArray<FCirrovaPresentationDiagnostic>& OutDiagnostics,
	const bool bCaptureRest
) const
{
	OutRuntimes.Reset();
	OutDiagnostics.Reset();
	OutRuntimes.SetNum(PresentationBindings.Num());
	if (PresentationBindings.IsEmpty()) { return true; }

	const auto AddDiag = [this, &OutDiagnostics](
		const int32 BindingIndex,
		const ECirrovaPresentationDiagnosticSeverity Severity,
		const FName Code,
		FString Expected,
		FString Actual,
		FString SuggestedAction,
		FString Message)
	{
		if (!PresentationBindings.IsValidIndex(BindingIndex)) { return; }
		const FCirrovaPresentationBinding& Binding = PresentationBindings[BindingIndex];
		FCirrovaPresentationDiagnostic Diagnostic;
		Diagnostic.Severity = Severity;
		Diagnostic.Code = Code;
		Diagnostic.BindingIndex = BindingIndex;
		Diagnostic.BindingName = Binding.BindingName.IsNone()
			? FName(*FString::FromInt(BindingIndex))
			: Binding.BindingName;
		Diagnostic.RoleName = Binding.RoleName;
		Diagnostic.Source = Binding.Source;
		Diagnostic.TargetKind = Binding.TargetKind;
		Diagnostic.Expected = MoveTemp(Expected);
		Diagnostic.Actual = MoveTemp(Actual);
		Diagnostic.SuggestedAction = MoveTemp(SuggestedAction);
		Diagnostic.Message = MoveTemp(Message);
		OutDiagnostics.Add(MoveTemp(Diagnostic));
	};

	TArray<FString> WriterKeys;
	WriterKeys.SetNum(PresentationBindings.Num());
	const TArray<FCirrovaRoleDeclaration>& Declarations = GetActiveRoleDeclarations();
	const FCirrovaRoleLayoutContext LayoutContext = BuildRoleLayoutContext();
	const auto ReferenceIsExplicit = [](const FComponentReference& Reference)
	{
		return Reference.OverrideComponent.IsValid()
			|| !Reference.ComponentProperty.IsNone()
			|| !Reference.PathToComponent.IsEmpty()
			|| Reference.OtherActor.IsValid();
	};
	const auto ResolveSceneReference = [this, &ReferenceIsExplicit](const FComponentReference& Reference) -> USceneComponent*
	{
		if (!ReferenceIsExplicit(Reference)) { return nullptr; }
		return Cast<USceneComponent>(Reference.GetComponent(const_cast<AActor*>(GetOwner())));
	};
	const auto ResolveAudioReference = [this, &ReferenceIsExplicit](const FComponentReference& Reference) -> UAudioComponent*
	{
		if (!ReferenceIsExplicit(Reference)) { return nullptr; }
		return Cast<UAudioComponent>(Reference.GetComponent(const_cast<AActor*>(GetOwner())));
	};
	const auto FindEffectiveRule = [this](
		const int64 ModuleStableId,
		const FName RuleId
	) -> const FCirrovaEffectivePresentationRule*
	{
		for (const FCirrovaEffectivePresentationRule& Entry : EffectivePresentationRules)
		{
			if (Entry.ModuleStableId == ModuleStableId && Entry.Rule.RuleId == RuleId)
			{
				return &Entry;
			}
		}
		return nullptr;
	};

	for (int32 Index = 0; Index < PresentationBindings.Num(); ++Index)
	{
		const FCirrovaPresentationBinding& Binding = PresentationBindings[Index];
		FCirrovaPresentationRuntime& Runtime = OutRuntimes[Index];
		Runtime.TargetKind = Binding.TargetKind;
		bool bBindingValid = true;
		const bool bRuleBinding = !Binding.RuleId.IsNone();
		const FCirrovaEffectivePresentationRule* ResolvedRule = nullptr;
		if (bRuleBinding)
		{
			if (Binding.ModuleStableId <= 0)
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.ModuleMissing"),
					TEXT("ModuleStableId > 0"), FString::Printf(TEXT("%lld"), static_cast<long long>(Binding.ModuleStableId)),
					TEXT("设置有效的模块稳定 ID。"), TEXT("规则表现绑定缺少有效模块稳定 ID。"));
				bBindingValid = false;
			}
			else
			{
				ResolvedRule = FindEffectiveRule(Binding.ModuleStableId, Binding.RuleId);
				if (!ResolvedRule)
				{
					AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.RuleMissing"),
						TEXT("effective presentation rule"),
						FString::Printf(TEXT("RuleId=%s ModuleStableId=%lld"), *Binding.RuleId.ToString(), static_cast<long long>(Binding.ModuleStableId)),
						TEXT("检查模块定义的默认表现规则与节点级覆盖。"), TEXT("规则表现绑定引用的有效规则不存在。"));
					bBindingValid = false;
				}
				else if (!FMath::IsFinite(ResolvedRule->Rule.Scale)
					|| !FMath::IsFinite(ResolvedRule->Rule.Offset)
					|| !IsFinitePresentationVector(ResolvedRule->Rule.AxisLocal))
				{
					AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.InvalidValue"),
						TEXT("finite rule scale/offset/axis"), TEXT("non-finite rule values"),
						TEXT("修正表现规则数值与轴向。"), TEXT("有效表现规则包含非法数值。"));
					bBindingValid = false;
				}
			}
		}

		if (!FMath::IsFinite(Binding.ValueScale) || !FMath::IsFinite(Binding.ValueOffset)
			|| !IsFinitePresentationVector(Binding.AnimationOffset)
			|| !IsFinitePresentationVector(Binding.SpinAxisLocal)
			|| !IsFinitePresentationVector(Binding.SteerAxisLocal)
			|| !IsFinitePresentationTransform(Binding.ComponentOffset)
			|| Binding.ComponentOffset.GetRotation().SizeSquared() <= KINDA_SMALL_NUMBER)
		{
			AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.InvalidValue"),
				TEXT("finite scale/offset/axes and valid ComponentOffset"), TEXT("non-finite or invalid binding values"),
				TEXT("修正绑定数值与偏移后重试。"), TEXT("表现绑定包含非法数值或无效变换。"));
			bBindingValid = false;
		}
		if (Binding.TargetKind == ECirrovaPresentationTargetKind::SceneComponentTransform)
		{
			if (Binding.bAnimateSteer && Binding.SteerAxisLocal.SizeSquared() <= KINDA_SMALL_NUMBER)
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.InvalidValue"),
					TEXT("non-zero SteerAxisLocal"), Binding.SteerAxisLocal.ToString(),
					TEXT("设置有效的转向轴或关闭转向动画。"), TEXT("变换绑定的转向轴为零向量。"));
				bBindingValid = false;
			}
			if (Binding.bAnimateSpin && Binding.bUseCustomSpinAxis
				&& Binding.SpinAxisLocal.SizeSquared() <= KINDA_SMALL_NUMBER)
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.InvalidValue"),
					TEXT("non-zero SpinAxisLocal"), Binding.SpinAxisLocal.ToString(),
					TEXT("设置有效的自转轴或关闭自转动画。"), TEXT("变换绑定的自定义自转轴为零向量。"));
				bBindingValid = false;
			}
		}

		if (!bRuleBinding)
		{
			if (Binding.Source == ECirrovaPresentationSource::GameplayValue && Binding.DataKey.IsNone())
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.DataKeyMissing"),
					TEXT("non-empty DataKey"), TEXT("None"),
					TEXT("为玩法数值表现绑定设置 DataKey。"), TEXT("玩法数值来源缺少键名。"));
				bBindingValid = false;
			}
			if (Binding.Source == ECirrovaPresentationSource::ModuleAnimation && Binding.ModuleStableId <= 0)
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.ModuleMissing"),
					TEXT("ModuleStableId > 0"), FString::Printf(TEXT("%lld"), static_cast<long long>(Binding.ModuleStableId)),
					TEXT("设置有效的模块稳定 ID。"), TEXT("模块动画来源缺少有效模块稳定 ID。"));
				bBindingValid = false;
			}
			if (Binding.Source == ECirrovaPresentationSource::ModuleOutput)
			{
				if (Binding.ModuleStableId <= 0)
				{
					AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.ModuleMissing"),
						TEXT("ModuleStableId > 0"), FString::Printf(TEXT("%lld"), static_cast<long long>(Binding.ModuleStableId)),
						TEXT("设置有效的模块稳定 ID。"), TEXT("模块输出来源缺少有效模块稳定 ID。"));
					bBindingValid = false;
				}
				if (Binding.DataKey.IsNone())
				{
					AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.DataKeyMissing"),
						TEXT("non-empty DataKey"), TEXT("None"),
						TEXT("为模块输出来源设置输出键。"), TEXT("模块输出来源缺少输出键。"));
					bBindingValid = false;
				}
			}

			FString CompatReason;
			if (!CirrovaPresentation::IsSourceCompatible(Binding.Source, Binding.TargetKind, &CompatReason))
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.SourceIncompatible"),
					TEXT("source compatible with target kind"), CompatReason,
					TEXT("更换来源或目标类型。"), TEXT("表现来源与目标类型不兼容。"));
				bBindingValid = false;
			}
		}

		const bool bNeedsRole = !bRuleBinding
			&& ((Binding.TargetKind == ECirrovaPresentationTargetKind::SceneComponentTransform
				&& Binding.Source != ECirrovaPresentationSource::GameplayValue
				&& Binding.Source != ECirrovaPresentationSource::ModuleAnimation
				&& Binding.Source != ECirrovaPresentationSource::ModuleOutput)
				|| CirrovaPresentation::IsWheelRoleSource(Binding.Source));
		if (bNeedsRole)
		{
			if (Binding.RoleName.IsNone())
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.RoleRequired"),
					TEXT("declared Wheel role"), TEXT("None"),
					TEXT("设置 RoleName 为资产或旧角色声明中的车轮角色。"), TEXT("车轮来源未指定角色。"));
				bBindingValid = false;
			}
			else
			{
				int32 DeclarationIndex = INDEX_NONE;
				int32 DeclarationCount = 0;
				for (int32 DeclIndex = 0; DeclIndex < Declarations.Num(); ++DeclIndex)
				{
					if (Declarations[DeclIndex].RoleName != Binding.RoleName) { continue; }
					DeclarationCount += 1;
					DeclarationIndex = DeclIndex;
				}
				if (DeclarationCount == 0)
				{
					AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.RoleMissing"),
						TEXT("declared role"), Binding.RoleName.ToString(),
						TEXT("在资产角色表或组件角色声明中添加该角色。"), TEXT("表现绑定引用了未声明角色。"));
					bBindingValid = false;
				}
				else if (DeclarationCount > 1)
				{
					AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.RoleMissing"),
						TEXT("unique role declaration"), FString::Printf(TEXT("%d declarations"), DeclarationCount),
						TEXT("移除重复角色声明。"), TEXT("表现绑定引用的角色存在重复声明。"));
					bBindingValid = false;
				}
				else if (Declarations[DeclarationIndex].Type != ECirrovaRoleType::Wheel)
				{
					AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.RoleUnsupported"),
						TEXT("Wheel role"), TEXT("other role type"),
						TEXT("为车轮表现绑定选择 Wheel 类型角色。"), TEXT("表现绑定要求 Wheel 角色。"));
					bBindingValid = false;
				}
				else if (LayoutContext.bPhysicsActive)
				{
					FCirrovaRoleHandle Handle;
					const ECirrovaRoleQueryResult RoleResult = ResolveWheelRole(Binding.RoleName, Handle);
					if (RoleResult != ECirrovaRoleQueryResult::HandleResolved)
					{
						AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.ProviderUnavailable"),
							TEXT("HandleResolved"), FString::Printf(TEXT("result=%d"), static_cast<int32>(RoleResult)),
							TEXT("检查角色提供者映射与当前活动轮布局。"), TEXT("角色提供者在当前布局不可用。"));
						bBindingValid = false;
					}
				}
			}
		}

		switch (Binding.TargetKind)
		{
		case ECirrovaPresentationTargetKind::SceneComponentTransform:
		case ECirrovaPresentationTargetKind::SceneComponentVisibility:
		{
			USceneComponent* SceneTarget = Binding.SceneTarget.Get();
			if (!SceneTarget) { SceneTarget = ResolveSceneReference(Binding.SceneTargetReference); }
			if (!SceneTarget || !IsValid(SceneTarget))
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.TargetMissing"),
					TEXT("valid USceneComponent target"), TEXT("none"),
					TEXT("设置场景目标组件或组件引用。"), TEXT("场景表现目标缺失或已失效。"));
				bBindingValid = false;
				break;
			}
			if (SceneTarget->IsSimulatingPhysics())
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.SimulatingTarget"),
					TEXT("non-simulating scene component"), SceneTarget->GetName(),
					TEXT("绑定到非模拟物理的视觉子组件，避免移动物理根。"), TEXT("表现目标正在模拟物理，已拒绝。"));
				bBindingValid = false;
				break;
			}
			if (!bBindingValid) { break; }
			Runtime.SceneTarget = SceneTarget;
			if (bCaptureRest)
			{
				Runtime.RestRelative = SceneTarget->GetRelativeTransform();
				Runtime.bRestCaptured = true;
				if (Binding.TargetKind == ECirrovaPresentationTargetKind::SceneComponentVisibility)
				{
					Runtime.bOriginalVisible = SceneTarget->IsVisible();
					Runtime.bVisibilityCaptured = true;
				}
			}
			WriterKeys[Index] = FString::Printf(
				TEXT("Scene:%llu:%d"),
				static_cast<uint64>(reinterpret_cast<UPTRINT>(SceneTarget)),
				static_cast<int32>(Binding.TargetKind)
			);
			break;
		}
		case ECirrovaPresentationTargetKind::SkeletalBoneTransform:
		{
			USceneComponent* SceneTarget = Binding.SceneTarget.Get();
			if (!SceneTarget) { SceneTarget = ResolveSceneReference(Binding.SceneTargetReference); }
			if (!SceneTarget || !IsValid(SceneTarget))
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.TargetMissing"),
					TEXT("valid USceneComponent target"), TEXT("none"),
					TEXT("设置骨骼所在场景组件或组件引用。"), TEXT("骨骼表现目标缺失或已失效。"));
				bBindingValid = false;
				break;
			}
			if (Binding.BoneName.IsNone())
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.BoneNameMissing"),
					TEXT("non-empty BoneName"), TEXT("None"),
					TEXT("设置骨骼名称。"), TEXT("骨骼变换绑定缺少骨骼名称。"));
				bBindingValid = false;
				break;
			}
			Runtime.SceneTarget = SceneTarget;
			WriterKeys[Index] = FString::Printf(
				TEXT("Bone:%llu:%s"),
				static_cast<uint64>(reinterpret_cast<UPTRINT>(SceneTarget)),
				*Binding.BoneName.ToString()
			);
			break;
		}
		case ECirrovaPresentationTargetKind::AudioParameter:
		{
			UAudioComponent* AudioTarget = Binding.AudioTarget.Get();
			if (!AudioTarget) { AudioTarget = ResolveAudioReference(Binding.AudioTargetReference); }
			if (!AudioTarget || !IsValid(AudioTarget))
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.TargetMissing"),
					TEXT("valid UAudioComponent target"), TEXT("none"),
					TEXT("设置音频目标组件或组件引用。"), TEXT("音频表现目标缺失或已失效。"));
				bBindingValid = false;
				break;
			}
			const FName EffectiveParameterName = !Binding.ParameterName.IsNone()
				? Binding.ParameterName
				: (ResolvedRule ? ResolvedRule->Rule.TargetSlot : NAME_None);
			if (EffectiveParameterName.IsNone())
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.ParameterMissing"),
					TEXT("non-empty ParameterName"), TEXT("None"),
					TEXT("设置音频参数名。"), TEXT("音频表现绑定缺少参数名。"));
				bBindingValid = false;
				break;
			}
			Runtime.AudioTarget = AudioTarget;
			WriterKeys[Index] = FString::Printf(
				TEXT("Audio:%llu:%s"),
				static_cast<uint64>(reinterpret_cast<UPTRINT>(AudioTarget)),
				*EffectiveParameterName.ToString()
			);
			break;
		}
		case ECirrovaPresentationTargetKind::CustomTarget:
		{
			UObject* CustomTarget = Binding.CustomTarget.Get();
			if (!CustomTarget || !CustomTarget->GetClass()->ImplementsInterface(UCirrovaPresentationTarget::StaticClass()))
			{
				AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.CustomTargetInvalid"),
					TEXT("ICirrovaPresentationTarget object"), CustomTarget ? CustomTarget->GetName() : TEXT("none"),
					TEXT("指定实现 ICirrovaPresentationTarget 的蓝图或 C++ 对象。"), TEXT("自定义表现目标无效。"));
				bBindingValid = false;
				break;
			}
			Runtime.CustomTarget = CustomTarget;
			const FName Channel = !Binding.ParameterName.IsNone()
				? Binding.ParameterName
				: Binding.BindingName;
			WriterKeys[Index] = FString::Printf(
				TEXT("Custom:%llu:%s"),
				static_cast<uint64>(reinterpret_cast<UPTRINT>(CustomTarget)),
				*Channel.ToString()
			);
			break;
		}
		default:
			AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.InvalidValue"),
				TEXT("valid TargetKind"), FString::FromInt(static_cast<int32>(Binding.TargetKind)),
				TEXT("设置受支持的表现目标类型。"), TEXT("表现目标类型无效。"));
			bBindingValid = false;
			break;
		}

		Runtime.bValid = bBindingValid;
	}

	TMap<FString, TArray<int32>> WriterKeyIndices;
	for (int32 Index = 0; Index < WriterKeys.Num(); ++Index)
	{
		if (!WriterKeys[Index].IsEmpty())
		{
			WriterKeyIndices.FindOrAdd(WriterKeys[Index]).Add(Index);
		}
	}
	for (const TPair<FString, TArray<int32>>& Pair : WriterKeyIndices)
	{
		if (Pair.Value.Num() <= 1) { continue; }
		for (const int32 Index : Pair.Value)
		{
			if (OutRuntimes.IsValidIndex(Index)) { OutRuntimes[Index].bValid = false; }
			AddDiag(Index, ECirrovaPresentationDiagnosticSeverity::Error, TEXT("Presentation.DuplicateWriter"),
				TEXT("single writer per target property"),
				FString::Printf(TEXT("%d bindings share target property"), Pair.Value.Num()),
				TEXT("为同一属性保留一个表现绑定写入器。"), TEXT("多个表现绑定争用同一目标属性。"));
		}
	}

	for (const FCirrovaPresentationDiagnostic& Diagnostic : OutDiagnostics)
	{
		if (Diagnostic.IsError()) { return false; }
	}
	return true;
}

bool UCirrovaVehicleComponent::RestorePresentationRuntime(const FCirrovaPresentationRuntime& Runtime) const
{
	USceneComponent* SceneTarget = Runtime.SceneTarget.Get();
	if (!SceneTarget || !IsValid(SceneTarget)) { return false; }
	if (Runtime.TargetKind == ECirrovaPresentationTargetKind::SceneComponentTransform && Runtime.bRestCaptured)
	{
		SceneTarget->SetRelativeTransform(Runtime.RestRelative, false, nullptr, ETeleportType::None);
		return true;
	}
	if (Runtime.TargetKind == ECirrovaPresentationTargetKind::SceneComponentVisibility && Runtime.bVisibilityCaptured)
	{
		SceneTarget->SetVisibility(Runtime.bOriginalVisible, true);
		return true;
	}
	return false;
}

void UCirrovaVehicleComponent::RestorePresentationTargets()
{
	if (!IsInGameThread()) { return; }
	for (FCirrovaPresentationRuntime& Runtime : PresentationRuntimes)
	{
		if (!Runtime.bApplied) { continue; }
		RestorePresentationRuntime(Runtime);
		Runtime.bApplied = false;
	}
}

void UCirrovaVehicleComponent::AppendPresentationRuntimeDiagnostic(
	const ECirrovaPresentationDiagnosticSeverity Severity,
	const FName Code,
	const int32 BindingIndex,
	FString Expected,
	FString Actual,
	FString SuggestedAction,
	FString Message
)
{
	for (const FCirrovaPresentationDiagnostic& Existing : PresentationDiagnostics)
	{
		if (Existing.Code == Code && Existing.BindingIndex == BindingIndex && Existing.Message == Message)
		{
			return;
		}
	}
	FCirrovaPresentationDiagnostic Diagnostic;
	Diagnostic.Severity = Severity;
	Diagnostic.Code = Code;
	Diagnostic.BindingIndex = BindingIndex;
	if (PresentationBindings.IsValidIndex(BindingIndex))
	{
		const FCirrovaPresentationBinding& Binding = PresentationBindings[BindingIndex];
		Diagnostic.BindingName = Binding.BindingName.IsNone()
			? FName(*FString::FromInt(BindingIndex))
			: Binding.BindingName;
		Diagnostic.RoleName = Binding.RoleName;
		Diagnostic.Source = Binding.Source;
		Diagnostic.TargetKind = Binding.TargetKind;
	}
	Diagnostic.Expected = MoveTemp(Expected);
	Diagnostic.Actual = MoveTemp(Actual);
	Diagnostic.SuggestedAction = MoveTemp(SuggestedAction);
	Diagnostic.Message = MoveTemp(Message);
	PresentationDiagnostics.Add(MoveTemp(Diagnostic));
}

void UCirrovaVehicleComponent::AppendPresentationHandlerDiagnostic(
	const ECirrovaPresentationDiagnosticSeverity Severity,
	const FName Code,
	const int64 ModuleStableId,
	FString Expected,
	FString Actual,
	FString SuggestedAction,
	FString Message
)
{
	for (const FCirrovaPresentationDiagnostic& Existing : PresentationDiagnostics)
	{
		if (Existing.Code == Code && Existing.BindingIndex == INDEX_NONE && Existing.Message == Message)
		{
			return;
		}
	}
	FCirrovaPresentationDiagnostic Diagnostic;
	Diagnostic.Severity = Severity;
	Diagnostic.Code = Code;
	Diagnostic.BindingIndex = INDEX_NONE;
	Diagnostic.BindingName = FName(*FString::Printf(
		TEXT("Handler:%lld"), static_cast<long long>(ModuleStableId)));
	Diagnostic.Expected = MoveTemp(Expected);
	Diagnostic.Actual = MoveTemp(Actual);
	Diagnostic.SuggestedAction = MoveTemp(SuggestedAction);
	Diagnostic.Message = MoveTemp(Message);
	PresentationDiagnostics.Add(MoveTemp(Diagnostic));
}

void UCirrovaVehicleComponent::RemovePresentationHandlerDiagnostics()
{
	PresentationDiagnostics.RemoveAll([](const FCirrovaPresentationDiagnostic& Diagnostic)
	{
		return Diagnostic.BindingName.ToString().StartsWith(TEXT("Handler:"));
	});
}

FCirrovaPresentationHandlerContext UCirrovaVehicleComponent::BuildPresentationHandlerContext(
	const int64 ModuleStableId,
	const FName ModuleType,
	const float DeltaTime,
	const bool bResimulating
)
{
	FCirrovaPresentationHandlerContext Context;
	Context.Vehicle = this;
	Context.Owner = GetOwner();
	Context.ModuleStableId = ModuleStableId;
	Context.ModuleType = ModuleType;
	Context.DeltaTime = DeltaTime;
	Context.VehicleGeneration = PhysicsGeneration;
	Context.bPresentationEnabled = bPresentationEnabled;
	Context.bResimulating = bResimulating;
	return Context;
}

void UCirrovaVehicleComponent::ReleasePresentationHandlerRuntime(FCirrovaPresentationHandlerRuntime& Runtime)
{
	UCirrovaPresentationHandler* Instance = Runtime.Instance.Get();
	Runtime.Instance = nullptr;
	if (!Instance || !IsValid(Instance)) { return; }
	const FCirrovaPresentationHandlerContext Context =
		BuildPresentationHandlerContext(Runtime.ModuleStableId, Runtime.ModuleType, 0.0f, false);
	Instance->OnRelease(Context);
}

void UCirrovaVehicleComponent::ReleaseAllPresentationHandlers()
{
	if (!IsInGameThread()) { return; }
	for (FCirrovaPresentationHandlerRuntime& Runtime : PresentationHandlerRuntimes)
	{
		ReleasePresentationHandlerRuntime(Runtime);
	}
	PresentationHandlerRuntimes.Reset();
	PresentationHandlerInstances.Reset();
	ActivePresentationHandlerBindings.Reset();
	RemovePresentationHandlerDiagnostics();
}

void UCirrovaVehicleComponent::ReconcilePresentationHandlers()
{
	if (!IsInGameThread()) { return; }
	RemovePresentationHandlerDiagnostics();

	TArray<FCirrovaPresentationHandlerRuntime> OldRuntimes = MoveTemp(PresentationHandlerRuntimes);
	PresentationHandlerRuntimes.Reset();
	PresentationHandlerRuntimes.Reserve(ActivePresentationHandlerBindings.Num());

	for (const FCirrovaPresentationHandlerBinding& Binding : ActivePresentationHandlerBindings)
	{
		if (Binding.HandlerClassPath.IsNull()) { continue; }

		int32 OldIndex = INDEX_NONE;
		for (int32 Index = 0; Index < OldRuntimes.Num(); ++Index)
		{
			if (OldRuntimes[Index].ModuleStableId == Binding.ModuleStableId)
			{
				OldIndex = Index;
				break;
			}
		}
		if (OldIndex != INDEX_NONE)
		{
			FCirrovaPresentationHandlerRuntime Old = MoveTemp(OldRuntimes[OldIndex]);
			OldRuntimes.RemoveAt(OldIndex);
			UCirrovaPresentationHandler* OldInstance = Old.Instance.Get();
			if (OldInstance && IsValid(OldInstance)
				&& Old.ModuleType == Binding.ModuleType
				&& Old.HandlerClassPath == Binding.HandlerClassPath
				&& Old.ConfigSignature == OldInstance->GetConfigSignature())
			{
				PresentationHandlerRuntimes.Add(MoveTemp(Old));
				continue;
			}
			// 类路径、模块类型或配置签名变化：先释放旧实例。
			ReleasePresentationHandlerRuntime(Old);
		}

		const FString ClassPathString = Binding.HandlerClassPath.ToString();
		UClass* LoadedClass = LoadClass<UObject>(nullptr, *ClassPathString);
		if (!LoadedClass)
		{
			AppendPresentationHandlerDiagnostic(
				ECirrovaPresentationDiagnosticSeverity::Warning,
				TEXT("Presentation.HandlerClassMissing"),
				Binding.ModuleStableId,
				TEXT("可加载的表现处理器类"),
				ClassPathString,
				TEXT("修正模块定义的 PresentationHandlerClass 类路径，并确认类已编译且可加载。"),
				FString::Printf(TEXT("模块 %lld 的表现处理器类无法加载：%s。"),
					static_cast<long long>(Binding.ModuleStableId), *ClassPathString));
			continue;
		}
		if (!LoadedClass->IsChildOf(UCirrovaPresentationHandler::StaticClass())
			|| LoadedClass->HasAnyClassFlags(CLASS_Abstract)
			|| !LoadedClass->GetDefaultObject())
		{
			AppendPresentationHandlerDiagnostic(
				ECirrovaPresentationDiagnosticSeverity::Error,
				TEXT("Presentation.HandlerClassInvalid"),
				Binding.ModuleStableId,
				TEXT("UCirrovaPresentationHandler 的非抽象子类"),
				LoadedClass->GetPathName(),
				TEXT("将 PresentationHandlerClass 指向 UCirrovaPresentationHandler 的具体子类。"),
				FString::Printf(TEXT("模块 %lld 的表现处理器类无效：%s。"),
					static_cast<long long>(Binding.ModuleStableId), *LoadedClass->GetName()));
			continue;
		}

		UCirrovaPresentationHandler* Instance = NewObject<UCirrovaPresentationHandler>(this, LoadedClass);
		if (!Instance)
		{
			AppendPresentationHandlerDiagnostic(
				ECirrovaPresentationDiagnosticSeverity::Error,
				TEXT("Presentation.HandlerInstantiateFailed"),
				Binding.ModuleStableId,
				TEXT("成功创建的表现处理器实例"),
				TEXT("nullptr"),
				TEXT("检查处理器构造与对象创建条件后重试。"),
				FString::Printf(TEXT("模块 %lld 的表现处理器实例创建失败：%s。"),
					static_cast<long long>(Binding.ModuleStableId), *LoadedClass->GetName()));
			continue;
		}

		FCirrovaPresentationHandlerRuntime NewRuntime;
		NewRuntime.ModuleStableId = Binding.ModuleStableId;
		NewRuntime.ModuleType = Binding.ModuleType;
		NewRuntime.HandlerClassPath = Binding.HandlerClassPath;
		NewRuntime.ConfigSignature = Instance->GetConfigSignature();
		NewRuntime.Instance = Instance;
		PresentationHandlerInstances.Add(Instance);
		PresentationHandlerRuntimes.Add(MoveTemp(NewRuntime));
		const FCirrovaPresentationHandlerContext Context =
			BuildPresentationHandlerContext(Binding.ModuleStableId, Binding.ModuleType, 0.0f, false);
		Instance->OnResolve(Context);
	}

	for (FCirrovaPresentationHandlerRuntime& Old : OldRuntimes)
	{
		ReleasePresentationHandlerRuntime(Old);
	}

	TArray<TObjectPtr<UCirrovaPresentationHandler>> LiveInstances;
	LiveInstances.Reserve(PresentationHandlerRuntimes.Num());
	for (const FCirrovaPresentationHandlerRuntime& Runtime : PresentationHandlerRuntimes)
	{
		if (Runtime.Instance) { LiveInstances.Add(Runtime.Instance); }
	}
	PresentationHandlerInstances = MoveTemp(LiveInstances);
}

void UCirrovaVehicleComponent::UpdatePresentationHandlers(
	const float DeltaTime,
	const bool bResimulating
)
{
	if (!IsInGameThread()) { return; }
	if (!bPresentationEnabled) { return; }
	if (!bPhysicsStateActive || bEndedPlay) { return; }
	if (PresentationHandlerRuntimes.IsEmpty()) { return; }
	for (FCirrovaPresentationHandlerRuntime& Runtime : PresentationHandlerRuntimes)
	{
		UCirrovaPresentationHandler* Instance = Runtime.Instance.Get();
		if (!Instance || !IsValid(Instance)) { continue; }
		const FCirrovaPresentationHandlerContext Context = BuildPresentationHandlerContext(
			Runtime.ModuleStableId, Runtime.ModuleType, DeltaTime, bResimulating);
		Instance->OnEvaluate(Context);
	}
}

void UCirrovaVehicleComponent::RebuildPresentationPlan()
{
	if (!IsInGameThread()) { return; }
	const TArray<FCirrovaPresentationRuntime> OldRuntimes = PresentationRuntimes;
	TArray<FCirrovaPresentationRuntime> NewRuntimes;
	TArray<FCirrovaPresentationDiagnostic> NewDiagnostics;
	PreparePresentationRuntimes(NewRuntimes, NewDiagnostics, true);

	for (FCirrovaPresentationRuntime& Runtime : NewRuntimes)
	{
		USceneComponent* SceneTarget = Runtime.SceneTarget.Get();
		if (!SceneTarget) { continue; }
		for (const FCirrovaPresentationRuntime& Old : OldRuntimes)
		{
			if (Old.SceneTarget.Get() != SceneTarget || Old.TargetKind != Runtime.TargetKind) { continue; }
			if (Old.bRestCaptured)
			{
				Runtime.RestRelative = Old.RestRelative;
				Runtime.bRestCaptured = true;
			}
			if (Old.bVisibilityCaptured)
			{
				Runtime.bOriginalVisible = Old.bOriginalVisible;
				Runtime.bVisibilityCaptured = true;
			}
			if (Old.bApplied)
			{
				if (Runtime.bValid) { Runtime.bApplied = true; }
				else { RestorePresentationRuntime(Old); }
			}
			break;
		}
	}
	for (const FCirrovaPresentationRuntime& Old : OldRuntimes)
	{
		if (!Old.bApplied) { continue; }
		const bool bReused = NewRuntimes.ContainsByPredicate(
			[&Old](const FCirrovaPresentationRuntime& Runtime)
			{
				return Runtime.SceneTarget.Get() == Old.SceneTarget.Get()
					&& Runtime.TargetKind == Old.TargetKind;
			}
		);
		if (!bReused) { RestorePresentationRuntime(Old); }
	}

	TArray<FCirrovaPresentationDiagnostic> PreservedHandlerDiagnostics;
	for (FCirrovaPresentationDiagnostic& Diagnostic : PresentationDiagnostics)
	{
		if (Diagnostic.BindingName.ToString().StartsWith(TEXT("Handler:")))
		{
			PreservedHandlerDiagnostics.Add(MoveTemp(Diagnostic));
		}
	}
	PresentationRuntimes = MoveTemp(NewRuntimes);
	PresentationDiagnostics = MoveTemp(NewDiagnostics);
	PresentationDiagnostics.Append(MoveTemp(PreservedHandlerDiagnostics));
	RefreshGtPresentationPlan();
	if (!bPresentationEnabled) { RestorePresentationTargets(); }
	else if (!bDisableAnimation) { UpdatePresentationBindings(); }
}

const FCirrovaGameplayEvent* UCirrovaVehicleComponent::FindFrameGameplayEvent(const FName Key) const
{
	if (Key.IsNone()) { return nullptr; }
	const FCirrovaGameplayEvent* Found = nullptr;
	for (const FCirrovaGameplayEvent& Event : LastFrameGameplayEvents)
	{
		if (Event.Key == Key) { Found = &Event; }
	}
	return Found;
}

void UCirrovaVehicleComponent::UpdatePresentationBindings()
{
	if (!IsInGameThread()) { return; }
	if (!bPresentationEnabled)
	{
		RestorePresentationTargets();
		return;
	}
	if (bDisableAnimation) { return; }
	if (!bPhysicsStateActive) { return; }
	if (PresentationRuntimes.Num() != PresentationBindings.Num())
	{
		RebuildPresentationPlan();
		return;
	}
	if (PresentationRuntimes.IsEmpty()) { return; }

	const FTransform ChassisWorld = ChassisPrimitive.IsValid()
		? ChassisPrimitive->GetComponentTransform()
		: FTransform::Identity;

	const auto ResolveRoleSlot = [this](
		const FName RoleName,
		FCirrovaRoleHandle& OutHandle,
		int32& OutSlot
	) -> bool
	{
		OutSlot = INDEX_NONE;
		if (ResolveWheelRole(RoleName, OutHandle) != ECirrovaRoleQueryResult::HandleResolved) { return false; }
		const int32 Slot = FindWheelIndexByStableId(OutHandle.ProviderStableId);
		if (Slot == INDEX_NONE || Slot != OutHandle.WheelSlot) { return false; }
		if (!ActiveWheelStableIds.IsValidIndex(Slot)
			|| ActiveWheelStableIds[Slot] != static_cast<int32>(OutHandle.ProviderStableId))
		{
			return false;
		}
		OutSlot = Slot;
		return true;
	};

	const auto ReadRoleSample = [this](
		const FCirrovaRoleHandle& Handle,
		const bool bRaw,
		FCirrovaWheelRoleSample& OutSample
	) -> bool
	{
		const ECirrovaRoleQueryResult Result = bRaw
			? ReadWheelRoleRaw(Handle, OutSample)
			: ReadWheelRolePresentation(Handle, OutSample);
		return Result == ECirrovaRoleQueryResult::SampleValid;
	};

	const auto InitSample = [this](
		const FCirrovaPresentationBinding& Binding,
		const int32 BindingIndex,
		const bool bInterpolated,
		FCirrovaPresentationSample& OutSample)
	{
		OutSample = FCirrovaPresentationSample();
		OutSample.BindingName = Binding.BindingName.IsNone()
			? FName(*FString::FromInt(BindingIndex))
			: Binding.BindingName;
		OutSample.RoleName = Binding.RoleName;
		OutSample.Source = Binding.Source;
		OutSample.TargetKind = Binding.TargetKind;
		OutSample.bInterpolated = bInterpolated;
		OutSample.VehicleGeneration = PhysicsGeneration;
		OutSample.TimeSeconds = RoleSampleTimeSeconds;
	};

	const auto FindEffectiveRule = [this](
		const int64 ModuleStableId,
		const FName RuleId
	) -> const FCirrovaEffectivePresentationRule*
	{
		for (const FCirrovaEffectivePresentationRule& Entry : EffectivePresentationRules)
		{
			if (Entry.ModuleStableId == ModuleStableId && Entry.Rule.RuleId == RuleId)
			{
				return &Entry;
			}
		}
		return nullptr;
	};
	const auto ApplyRuleSourceToSample = [](
		const FCirrovaPresentationRule& Rule,
		FCirrovaPresentationSample& Sample)
	{
		switch (Rule.SourceKind)
		{
		case ECirrovaPresentationRuleSourceKind::ModuleOutput:
			Sample.Source = ECirrovaPresentationSource::ModuleOutput;
			break;
		case ECirrovaPresentationRuleSourceKind::ModuleAnimation:
			Sample.Source = ECirrovaPresentationSource::ModuleAnimation;
			break;
		case ECirrovaPresentationRuleSourceKind::GameplayValue:
			Sample.Source = ECirrovaPresentationSource::GameplayValue;
			break;
		default:
			break;
		}
	};
	const auto ReadRuleScalar = [this](
		const FCirrovaEffectivePresentationRule& Entry,
		float& OutValue) -> bool
	{
		switch (Entry.Rule.SourceKind)
		{
		case ECirrovaPresentationRuleSourceKind::ModuleOutput:
		{
			FCirrovaModuleOutputValue Output;
			if (!TryGetModuleOutputValue(Entry.ModuleStableId, Entry.Rule.SourceKey, Output)
				|| !Output.bValid || !FMath::IsFinite(Output.Value))
			{
				return false;
			}
			OutValue = Output.Value;
			return true;
		}
		case ECirrovaPresentationRuleSourceKind::GameplayValue:
		{
			float Value = 0.0f;
			if (!TryGetGameplayValue(Entry.Rule.SourceKey, Value) || !FMath::IsFinite(Value))
			{
				return false;
			}
			OutValue = Value;
			return true;
		}
		case ECirrovaPresentationRuleSourceKind::Event:
		{
			const FCirrovaGameplayEvent* Event = FindFrameGameplayEvent(Entry.Rule.SourceKey);
			if (!Event) { return false; }
			OutValue = Event->bValid ? (Event->Value != 0.0f ? Event->Value : 1.0f) : 0.0f;
			return true;
		}
		default:
			return false;
		}
	};

	for (int32 Index = 0; Index < PresentationRuntimes.Num(); ++Index)
	{
		FCirrovaPresentationRuntime& Runtime = PresentationRuntimes[Index];
		if (!Runtime.bValid || !PresentationBindings.IsValidIndex(Index)) { continue; }
		const FCirrovaPresentationBinding& Binding = PresentationBindings[Index];
		const FCirrovaEffectivePresentationRule* RuleBinding = nullptr;
		if (!Binding.RuleId.IsNone())
		{
			RuleBinding = FindEffectiveRule(Binding.ModuleStableId, Binding.RuleId);
			if (!RuleBinding || !RuleBinding->bEnabled) { continue; }
		}
		if (Binding.TargetKind == ECirrovaPresentationTargetKind::SkeletalBoneTransform)
		{
			if (RuleBinding)
			{
				const FCirrovaPresentationRule& Rule = RuleBinding->Rule;
				float Value = 0.0f;
				if (Rule.SourceKind == ECirrovaPresentationRuleSourceKind::ModuleAnimation)
				{
					const FCirrovaModuleAnimationState* State = ModuleAnimationCache.Find(Binding.ModuleStableId);
					if (!State || Rule.SourceKey != FName(TEXT("Scalar"))) { continue; }
					Value = State->Scalar;
				}
				else if (!ReadRuleScalar(*RuleBinding, Value))
				{
					continue;
				}
				const float Mapped = Value * Rule.Scale + Rule.Offset;
				if (!FMath::IsFinite(Mapped)) { continue; }
				FCirrovaPresentationSample Sample;
				InitSample(Binding, Index, false, Sample);
				ApplyRuleSourceToSample(Rule, Sample);
				Sample.Value = Mapped;
				Sample.bValid = true;
				Runtime.LastSample = Sample;
				Runtime.bApplied = true;
			}
			continue;
		}

		if (Binding.TargetKind == ECirrovaPresentationTargetKind::SceneComponentTransform
			|| Binding.TargetKind == ECirrovaPresentationTargetKind::SceneComponentVisibility)
		{
			USceneComponent* SceneTarget = Runtime.SceneTarget.Get();
			if (!SceneTarget || !IsValid(SceneTarget))
			{
				if (!Runtime.bReportedTargetDestroyed)
				{
					Runtime.bReportedTargetDestroyed = true;
					AppendPresentationRuntimeDiagnostic(
						ECirrovaPresentationDiagnosticSeverity::Warning,
						TEXT("Presentation.TargetDestroyed"),
						Index,
						TEXT("valid scene target"),
						TEXT("destroyed"),
						TEXT("重新绑定有效目标或移除该表现绑定。"),
						TEXT("场景表现目标已销毁，本绑定暂停更新。")
					);
				}
				continue;
			}
			if (SceneTarget->IsSimulatingPhysics()) { continue; }
			if (Binding.TargetKind == ECirrovaPresentationTargetKind::SceneComponentTransform
				&& (!bAnimateNonSkeletal || CVarCirrovaDisableAnim.GetValueOnGameThread() != 0))
			{
				continue;
			}

			if (RuleBinding)
			{
				const FCirrovaPresentationRule& Rule = RuleBinding->Rule;
				const FTransform RestRelative = Runtime.bRestCaptured
					? Runtime.RestRelative
					: SceneTarget->GetRelativeTransform();
				float Value = 0.0f;
				if (Rule.SourceKind == ECirrovaPresentationRuleSourceKind::ModuleAnimation)
				{
					const FCirrovaModuleAnimationState* State = ModuleAnimationCache.Find(Binding.ModuleStableId);
					if (!State) { continue; }
					if (Rule.SourceKey == FName(TEXT("Rotation")))
					{
						if (Binding.TargetKind != ECirrovaPresentationTargetKind::SceneComponentTransform
							|| !State->bRotate)
						{
							continue;
						}
						const FTransform Base = RestRelative * Binding.ComponentOffset;
						if (!IsFinitePresentationTransform(Base)) { continue; }
						FTransform OutLocal = Base;
						OutLocal.SetLocation(Base.GetTranslation() + Binding.AnimationOffset);
						OutLocal.SetRotation((Base.GetRotation() * State->LocalRotation).GetNormalized());
						if (!IsFinitePresentationTransform(OutLocal)) { continue; }
						SceneTarget->SetRelativeTransform(OutLocal, false, nullptr, ETeleportType::None);
						Runtime.bApplied = true;
						FCirrovaPresentationSample Sample;
						InitSample(Binding, Index, false, Sample);
						ApplyRuleSourceToSample(Rule, Sample);
						Sample.LocationValue = OutLocal.GetLocation();
						Sample.RotationValue = OutLocal.GetRotation();
						Sample.bValid = true;
						Runtime.LastSample = Sample;
						continue;
					}
					if (Rule.SourceKey == FName(TEXT("Translation")))
					{
						if (Binding.TargetKind != ECirrovaPresentationTargetKind::SceneComponentTransform
							|| !State->bTranslate)
						{
							continue;
						}
						const FTransform Base = RestRelative * Binding.ComponentOffset;
						if (!IsFinitePresentationTransform(Base)) { continue; }
						FTransform OutLocal = Base;
						OutLocal.SetLocation(Base.GetTranslation() + State->LocalTranslation + Binding.AnimationOffset);
						if (!IsFinitePresentationTransform(OutLocal)) { continue; }
						SceneTarget->SetRelativeTransform(OutLocal, false, nullptr, ETeleportType::None);
						Runtime.bApplied = true;
						FCirrovaPresentationSample Sample;
						InitSample(Binding, Index, false, Sample);
						ApplyRuleSourceToSample(Rule, Sample);
						Sample.LocationValue = OutLocal.GetLocation();
						Sample.RotationValue = OutLocal.GetRotation();
						Sample.bValid = true;
						Runtime.LastSample = Sample;
						continue;
					}
					if (Rule.SourceKey == FName(TEXT("Scalar")))
					{
						Value = State->Scalar;
					}
					else
					{
						continue;
					}
				}
				else if (!ReadRuleScalar(*RuleBinding, Value))
				{
					continue;
				}

				const float Mapped = Value * Rule.Scale + Rule.Offset;
				if (!FMath::IsFinite(Mapped)) { continue; }

				if (Binding.TargetKind == ECirrovaPresentationTargetKind::SceneComponentVisibility
					|| Rule.Semantic == ECirrovaPresentationSemantic::Visibility)
				{
					const bool bVisible = (Mapped != 0.0f) != Binding.bInvertVisibilitySource;
					SceneTarget->SetVisibility(bVisible, true);
					Runtime.bApplied = true;
					FCirrovaPresentationSample Sample;
					InitSample(Binding, Index, false, Sample);
					ApplyRuleSourceToSample(Rule, Sample);
					Sample.bBoolValue = bVisible;
					Sample.Value = bVisible ? 1.0f : 0.0f;
					Sample.bValid = true;
					Runtime.LastSample = Sample;
					continue;
				}
				if (Binding.TargetKind != ECirrovaPresentationTargetKind::SceneComponentTransform)
				{
					continue;
				}
				if (Rule.Semantic == ECirrovaPresentationSemantic::SpinAroundAxis)
				{
					FVector Axis = Rule.AxisLocal.GetSafeNormal();
					if (Axis.IsNearlyZero()) { Axis = FVector(0.0f, 1.0f, 0.0f); }
					const FTransform Base = RestRelative * Binding.ComponentOffset;
					if (!IsFinitePresentationTransform(Base)) { continue; }
					FTransform OutLocal = Base;
					OutLocal.SetLocation(Base.GetTranslation() + Binding.AnimationOffset);
					const FQuat NewRotation = (Base.GetRotation() * FQuat(Axis, Mapped)).GetNormalized();
					OutLocal.SetRotation(NewRotation);
					if (!IsFinitePresentationTransform(OutLocal)) { continue; }
					SceneTarget->SetRelativeTransform(OutLocal, false, nullptr, ETeleportType::None);
					Runtime.bApplied = true;
					FCirrovaPresentationSample Sample;
					InitSample(Binding, Index, false, Sample);
					ApplyRuleSourceToSample(Rule, Sample);
					Sample.Value = Mapped;
					Sample.LocationValue = OutLocal.GetLocation();
					Sample.RotationValue = OutLocal.GetRotation();
					Sample.bValid = true;
					Runtime.LastSample = Sample;
					continue;
				}
				if (Rule.Semantic == ECirrovaPresentationSemantic::TranslateAlongAxis)
				{
					FVector Axis = Rule.AxisLocal.GetSafeNormal();
					if (Axis.IsNearlyZero()) { Axis = FVector(0.0f, 1.0f, 0.0f); }
					const FTransform Base = RestRelative * Binding.ComponentOffset;
					if (!IsFinitePresentationTransform(Base)) { continue; }
					FTransform OutLocal = Base;
					OutLocal.SetLocation(Base.GetTranslation() + Axis * Mapped + Binding.AnimationOffset);
					if (!IsFinitePresentationTransform(OutLocal)) { continue; }
					SceneTarget->SetRelativeTransform(OutLocal, false, nullptr, ETeleportType::None);
					Runtime.bApplied = true;
					FCirrovaPresentationSample Sample;
					InitSample(Binding, Index, false, Sample);
					ApplyRuleSourceToSample(Rule, Sample);
					Sample.Value = Mapped;
					Sample.LocationValue = OutLocal.GetLocation();
					Sample.RotationValue = OutLocal.GetRotation();
					Sample.bValid = true;
					Runtime.LastSample = Sample;
					continue;
				}
				continue;
			}

			if (Binding.TargetKind == ECirrovaPresentationTargetKind::SceneComponentTransform
				&& (Binding.Source == ECirrovaPresentationSource::GameplayValue
					|| Binding.Source == ECirrovaPresentationSource::ModuleOutput))
			{
				float Value = 0.0f;
				bool bHaveValue = false;
				if (Binding.Source == ECirrovaPresentationSource::GameplayValue)
				{
					bHaveValue = TryGetGameplayValue(Binding.DataKey, Value);
				}
				else
				{
					FCirrovaModuleOutputValue ModuleOutputValue;
					bHaveValue = TryGetModuleOutputValue(Binding.ModuleStableId, Binding.DataKey, ModuleOutputValue)
						&& ModuleOutputValue.bValid;
					if (bHaveValue) { Value = ModuleOutputValue.Value; }
				}
				if (!bHaveValue || !FMath::IsFinite(Value)) { continue; }
				const float MappedValue = Value * Binding.ValueScale + Binding.ValueOffset;
				if (!FMath::IsFinite(MappedValue)) { continue; }
				const FTransform RestRelative = Runtime.bRestCaptured
					? Runtime.RestRelative
					: SceneTarget->GetRelativeTransform();
				const FTransform Base = RestRelative * Binding.ComponentOffset;
				if (!IsFinitePresentationTransform(Base)) { continue; }
				FTransform OutLocal = Base;
				if (Binding.bGameplayValueRotate)
				{
					FVector Axis = Binding.SpinAxisLocal.GetSafeNormal();
					if (Axis.IsNearlyZero()) { Axis = FVector::UpVector; }
					OutLocal.SetLocation(Base.GetTranslation() + Binding.AnimationOffset);
					OutLocal.SetRotation(Base.GetRotation() * FQuat(Axis, MappedValue));
				}
				else
				{
					FVector Axis = Binding.GameplayValueAxis.GetSafeNormal();
					if (Axis.IsNearlyZero()) { Axis = FVector::UpVector; }
					OutLocal.SetLocation(Base.GetTranslation() + Axis * MappedValue + Binding.AnimationOffset);
				}
				if (!IsFinitePresentationTransform(OutLocal)) { continue; }
				SceneTarget->SetRelativeLocationAndRotation(
					OutLocal.GetLocation(),
					OutLocal.GetRotation(),
					false,
					nullptr,
					ETeleportType::None
				);
				Runtime.bApplied = true;
				FCirrovaPresentationSample Sample;
				InitSample(Binding, Index, false, Sample);
				Sample.Value = MappedValue;
				Sample.LocationValue = OutLocal.GetLocation();
				Sample.RotationValue = OutLocal.GetRotation();
				Sample.bValid = true;
				Runtime.LastSample = Sample;
				continue;
			}
			if (Binding.TargetKind == ECirrovaPresentationTargetKind::SceneComponentTransform
				&& Binding.Source == ECirrovaPresentationSource::ModuleAnimation)
			{
				const FCirrovaModuleAnimationState* State = ModuleAnimationCache.Find(Binding.ModuleStableId);
				if (!State) { continue; }
				const FTransform RestRelative = Runtime.bRestCaptured
					? Runtime.RestRelative
					: SceneTarget->GetRelativeTransform();
				const FTransform Base = RestRelative * Binding.ComponentOffset;
				if (!IsFinitePresentationTransform(Base)) { continue; }
				FVector NewLocation = Base.GetTranslation() + Binding.AnimationOffset;
				FQuat NewRotation = Base.GetRotation();
				if (State->bRotate)
				{
					NewRotation = Base.GetRotation() * State->LocalRotation;
				}
				if (State->bTranslate)
				{
					NewLocation += State->LocalTranslation;
				}
				NewRotation.Normalize();
				if (!IsFinitePresentationVector(NewLocation)
					|| !IsFinitePresentationQuat(NewRotation)
					|| NewRotation.SizeSquared() <= KINDA_SMALL_NUMBER)
				{
					continue;
				}
				SceneTarget->SetRelativeLocationAndRotation(
					NewLocation,
					NewRotation,
					false,
					nullptr,
					ETeleportType::None
				);
				Runtime.bApplied = true;
				FCirrovaPresentationSample Sample;
				InitSample(Binding, Index, false, Sample);
				Sample.LocationValue = NewLocation;
				Sample.RotationValue = NewRotation;
				Sample.bValid = true;
				Runtime.LastSample = Sample;
				continue;
			}
			if (Binding.TargetKind == ECirrovaPresentationTargetKind::SceneComponentTransform)
			{
				FCirrovaRoleHandle Handle;
				int32 Slot = INDEX_NONE;
				if (!ResolveRoleSlot(Binding.RoleName, Handle, Slot)) { continue; }
				if (!InterpolatedWheels.IsValidIndex(Slot) || !WheelStates.IsValidIndex(Slot)) { continue; }
				FCirrovaWheelRoleSample RoleSample;
				if (!ReadRoleSample(Handle, Binding.bUseRawSample, RoleSample)) { continue; }

				const FCirrovaInterpolatedWheelState& Interp = InterpolatedWheels[Slot];
				const FCirrovaWheelState& Raw = WheelStates[Slot];
				FCirrovaPresentationWheelPoseInputs Inputs;
				Inputs.TravelM = RoleSample.TravelM;
				Inputs.SteerAngleDegrees = RoleSample.SteerAngleDegrees;
				Inputs.SpinAngleRad = RoleSample.SpinAngleRad;

				FVector AxisChassis = (Binding.bUseRawSample ? Raw.SuspensionAxis : Interp.SuspensionAxis).GetSafeNormal();
				if (AxisChassis.IsNearlyZero()) { AxisChassis = FVector::UpVector; }
				const FVector AxisWorld = ChassisWorld.GetRotation().RotateVector(AxisChassis);
				const FQuat ParentRotation = SceneTarget->GetAttachParent()
					? SceneTarget->GetAttachParent()->GetComponentTransform().GetRotation()
					: FQuat::Identity;
				FVector AxisParent = ParentRotation.UnrotateVector(AxisWorld).GetSafeNormal();
				if (AxisParent.IsNearlyZero()) { AxisParent = FVector::UpVector; }
				Inputs.SuspensionAxisLocal = AxisParent;
				Inputs.DefaultSpinAxisLocal = FVector(0.0f, 1.0f, 0.0f);
				Inputs.bDefaultReverseSpin = Interp.bReverseDirection;

				const FTransform RestRelative = Runtime.bRestCaptured
					? Runtime.RestRelative
					: SceneTarget->GetRelativeTransform();
				FTransform OutLocal;
				if (!CirrovaPresentation::ComputeWheelPresentationTransform(Binding, RestRelative, Inputs, OutLocal)
					|| !IsFinitePresentationTransform(OutLocal))
				{
					AppendPresentationRuntimeDiagnostic(
						ECirrovaPresentationDiagnosticSeverity::Warning,
						TEXT("Presentation.InvalidPose"),
						Index,
						TEXT("finite presentation transform"),
						TEXT("non-finite"),
						TEXT("检查位姿偏移、轴向与车轮输入。"),
						TEXT("表现变换计算失败，跳过本帧写入。")
					);
					continue;
				}
				SceneTarget->SetRelativeLocationAndRotation(
					OutLocal.GetLocation(),
					OutLocal.GetRotation(),
					false,
					nullptr,
					ETeleportType::None
				);
				Runtime.bApplied = true;
				FCirrovaPresentationSample Sample;
				InitSample(Binding, Index, !Binding.bUseRawSample, Sample);
				Sample.LocationValue = OutLocal.GetLocation();
				Sample.RotationValue = OutLocal.GetRotation();
				Sample.bBoolValue = RoleSample.bInContact;
				Sample.bValid = true;
				Runtime.LastSample = Sample;
				continue;
			}

			if (Binding.TargetKind == ECirrovaPresentationTargetKind::SceneComponentVisibility
				&& Binding.Source == ECirrovaPresentationSource::ModuleOutput)
			{
				FCirrovaModuleOutputValue ModuleOutputValue;
				if (!TryGetModuleOutputValue(Binding.ModuleStableId, Binding.DataKey, ModuleOutputValue)
					|| !ModuleOutputValue.bValid
					|| !FMath::IsFinite(ModuleOutputValue.Value))
				{
					continue;
				}
				const float MappedValue = ModuleOutputValue.Value * Binding.ValueScale + Binding.ValueOffset;
				if (!FMath::IsFinite(MappedValue)) { continue; }
				const bool bVisible = (MappedValue != 0.0f) != Binding.bInvertVisibilitySource;
				SceneTarget->SetVisibility(bVisible, true);
				Runtime.bApplied = true;
				FCirrovaPresentationSample Sample;
				InitSample(Binding, Index, false, Sample);
				Sample.bBoolValue = bVisible;
				Sample.Value = bVisible ? 1.0f : 0.0f;
				Sample.bValid = true;
				Runtime.LastSample = Sample;
				continue;
			}

			FCirrovaRoleHandle Handle;
			int32 Slot = INDEX_NONE;
			if (!ResolveRoleSlot(Binding.RoleName, Handle, Slot)) { continue; }
			FCirrovaWheelRoleSample RoleSample;
			if (!ReadRoleSample(Handle, true, RoleSample)) { continue; }
			const bool bVisible = Binding.bInvertVisibilitySource ? !RoleSample.bInContact : RoleSample.bInContact;
			SceneTarget->SetVisibility(bVisible, true);
			Runtime.bApplied = true;

			FCirrovaPresentationSample Sample;
			InitSample(Binding, Index, false, Sample);
			Sample.bBoolValue = bVisible;
			Sample.Value = bVisible ? 1.0f : 0.0f;
			Sample.bValid = true;
			Runtime.LastSample = Sample;
			continue;
		}

		if (Binding.TargetKind == ECirrovaPresentationTargetKind::AudioParameter)
		{
			UAudioComponent* AudioTarget = Runtime.AudioTarget.Get();
			if (!AudioTarget || !IsValid(AudioTarget))
			{
				if (!Runtime.bReportedTargetDestroyed)
				{
					Runtime.bReportedTargetDestroyed = true;
					AppendPresentationRuntimeDiagnostic(
						ECirrovaPresentationDiagnosticSeverity::Warning,
						TEXT("Presentation.TargetDestroyed"),
						Index,
						TEXT("valid audio target"),
						TEXT("destroyed"),
						TEXT("重新绑定有效音频目标或移除该表现绑定。"),
						TEXT("音频表现目标已销毁，本绑定暂停更新。")
					);
				}
				continue;
			}

			if (RuleBinding)
			{
				const FCirrovaPresentationRule& Rule = RuleBinding->Rule;
				float Value = 0.0f;
				if (Rule.SourceKind == ECirrovaPresentationRuleSourceKind::ModuleAnimation)
				{
					const FCirrovaModuleAnimationState* State = ModuleAnimationCache.Find(Binding.ModuleStableId);
					if (!State || Rule.SourceKey != FName(TEXT("Scalar"))) { continue; }
					Value = State->Scalar;
				}
				else if (!ReadRuleScalar(*RuleBinding, Value))
				{
					continue;
				}
				const float MappedValue = Value * Rule.Scale + Rule.Offset;
				if (!FMath::IsFinite(MappedValue)) { continue; }
				const FName ParameterName = !Binding.ParameterName.IsNone()
					? Binding.ParameterName
					: Rule.TargetSlot;
				if (ParameterName.IsNone()) { continue; }
				ISoundParameterControllerInterface* Parameters = static_cast<ISoundParameterControllerInterface*>(AudioTarget);
				if (!Parameters) { continue; }
				Parameters->SetFloatParameter(ParameterName, MappedValue);
				Runtime.bApplied = true;
				FCirrovaPresentationSample Sample;
				InitSample(Binding, Index, false, Sample);
				ApplyRuleSourceToSample(Rule, Sample);
				Sample.Value = MappedValue;
				Sample.bValid = true;
				Runtime.LastSample = Sample;
				continue;
			}

			float ScalarValue = 0.0f;
			FVector VectorValue = FVector::ZeroVector;
			bool bBoolValue = false;
			bool bHaveValue = false;
			bool bInterpolated = false;
			switch (Binding.Source)
			{
			case ECirrovaPresentationSource::EngineRPM:
				ScalarValue = GetEngineRPM();
				bHaveValue = FMath::IsFinite(ScalarValue);
				break;
			case ECirrovaPresentationSource::VehicleSpeedKmh:
				ScalarValue = GetVehicleSpeedKmh();
				bHaveValue = FMath::IsFinite(ScalarValue);
				break;
			case ECirrovaPresentationSource::GameplayValue:
				if (TryGetGameplayValue(Binding.DataKey, ScalarValue))
				{
					bHaveValue = FMath::IsFinite(ScalarValue);
				}
				break;
			case ECirrovaPresentationSource::ModuleOutput:
			{
				FCirrovaModuleOutputValue ModuleOutputValue;
				if (TryGetModuleOutputValue(Binding.ModuleStableId, Binding.DataKey, ModuleOutputValue)
					&& ModuleOutputValue.bValid)
				{
					ScalarValue = ModuleOutputValue.Value;
					bHaveValue = FMath::IsFinite(ScalarValue);
				}
				break;
			}
			case ECirrovaPresentationSource::WheelInContact:
			case ECirrovaPresentationSource::WheelContactPoint:
			case ECirrovaPresentationSource::WheelSlipRatio:
			case ECirrovaPresentationSource::WheelOmega:
			case ECirrovaPresentationSource::WheelTravel:
			case ECirrovaPresentationSource::WheelSteerAngle:
			case ECirrovaPresentationSource::WheelSpinAngle:
			{
				FCirrovaRoleHandle Handle;
				int32 Slot = INDEX_NONE;
				if (!ResolveRoleSlot(Binding.RoleName, Handle, Slot)) { break; }
				if (!WheelStates.IsValidIndex(Slot) || !InterpolatedWheels.IsValidIndex(Slot)) { break; }
				const FCirrovaWheelState& Raw = WheelStates[Slot];
				const FCirrovaInterpolatedWheelState& Interp = InterpolatedWheels[Slot];
				if (Binding.Source == ECirrovaPresentationSource::WheelInContact)
				{
					FCirrovaWheelRoleSample RoleSample;
					if (!ReadRoleSample(Handle, true, RoleSample)) { break; }
					bBoolValue = RoleSample.bInContact;
					ScalarValue = bBoolValue ? 1.0f : 0.0f;
					bHaveValue = true;
					break;
				}
				if (Binding.Source == ECirrovaPresentationSource::WheelContactPoint)
				{
					VectorValue = Binding.bUseRawSample ? Raw.ContactPoint : Interp.ContactPoint;
					bHaveValue = IsFinitePresentationVector(VectorValue);
					bInterpolated = !Binding.bUseRawSample;
					break;
				}
				if (Binding.Source == ECirrovaPresentationSource::WheelSlipRatio)
				{
					ScalarValue = Raw.SlipRatio;
					bHaveValue = FMath::IsFinite(ScalarValue);
					break;
				}
				if (Binding.Source == ECirrovaPresentationSource::WheelOmega)
				{
					ScalarValue = Binding.bUseRawSample ? Raw.Omega : Interp.Omega;
					bHaveValue = FMath::IsFinite(ScalarValue);
					bInterpolated = !Binding.bUseRawSample;
					break;
				}
				FCirrovaWheelRoleSample RoleSample;
				if (!ReadRoleSample(Handle, Binding.bUseRawSample, RoleSample)) { break; }
				if (Binding.Source == ECirrovaPresentationSource::WheelTravel) { ScalarValue = RoleSample.TravelM; }
				else if (Binding.Source == ECirrovaPresentationSource::WheelSteerAngle) { ScalarValue = RoleSample.SteerAngleDegrees; }
				else if (Binding.Source == ECirrovaPresentationSource::WheelSpinAngle) { ScalarValue = RoleSample.SpinAngleRad; }
				bHaveValue = FMath::IsFinite(ScalarValue);
				bInterpolated = !Binding.bUseRawSample;
				break;
			}
			default:
				break;
			}
			if (!bHaveValue) { continue; }
			const float MappedValue = ScalarValue * Binding.ValueScale + Binding.ValueOffset;
			if (!FMath::IsFinite(MappedValue)) { continue; }
			ISoundParameterControllerInterface* Parameters = static_cast<ISoundParameterControllerInterface*>(AudioTarget);
			if (!Parameters) { continue; }
			Parameters->SetFloatParameter(Binding.ParameterName, MappedValue);
			Runtime.bApplied = true;

			FCirrovaPresentationSample Sample;
			InitSample(Binding, Index, bInterpolated, Sample);
			Sample.Value = MappedValue;
			Sample.VectorValue = VectorValue;
			Sample.bBoolValue = bBoolValue;
			Sample.bValid = true;
			Runtime.LastSample = Sample;
			continue;
		}

		if (Binding.TargetKind == ECirrovaPresentationTargetKind::CustomTarget)
		{
			UObject* CustomTarget = Runtime.CustomTarget.Get();
			if (!CustomTarget || !IsValid(CustomTarget))
			{
				if (!Runtime.bReportedTargetDestroyed)
				{
					Runtime.bReportedTargetDestroyed = true;
					AppendPresentationRuntimeDiagnostic(
						ECirrovaPresentationDiagnosticSeverity::Warning,
						TEXT("Presentation.TargetDestroyed"),
						Index,
						TEXT("valid custom target"),
						TEXT("destroyed"),
						TEXT("重新绑定有效自定义目标或移除该表现绑定。"),
						TEXT("自定义表现目标已销毁，本绑定暂停更新。")
					);
				}
				continue;
			}

			if (RuleBinding)
			{
				const FCirrovaPresentationRule& Rule = RuleBinding->Rule;
				float Value = 0.0f;
				if (Rule.SourceKind == ECirrovaPresentationRuleSourceKind::ModuleAnimation)
				{
					const FCirrovaModuleAnimationState* State = ModuleAnimationCache.Find(Binding.ModuleStableId);
					if (!State || Rule.SourceKey != FName(TEXT("Scalar"))) { continue; }
					Value = State->Scalar;
				}
				else if (!ReadRuleScalar(*RuleBinding, Value))
				{
					continue;
				}
				const float MappedValue = Value * Rule.Scale + Rule.Offset;
				if (!FMath::IsFinite(MappedValue)) { continue; }
				FCirrovaPresentationSample Sample;
				InitSample(Binding, Index, false, Sample);
				ApplyRuleSourceToSample(Rule, Sample);
				Sample.Value = MappedValue;
				Sample.bBoolValue = Rule.Semantic == ECirrovaPresentationSemantic::Visibility
					? (MappedValue != 0.0f)
					: false;
				Sample.bValid = true;
				ICirrovaPresentationTarget::Execute_OnPresentationSample(CustomTarget, Sample);
				Runtime.LastSample = Sample;
				Runtime.bApplied = true;
				continue;
			}

			float ScalarValue = 0.0f;
			FVector VectorValue = FVector::ZeroVector;
			bool bBoolValue = false;
			bool bHaveValue = false;
			bool bInterpolated = false;
			switch (Binding.Source)
			{
			case ECirrovaPresentationSource::EngineRPM:
				ScalarValue = GetEngineRPM();
				bHaveValue = FMath::IsFinite(ScalarValue);
				break;
			case ECirrovaPresentationSource::VehicleSpeedKmh:
				ScalarValue = GetVehicleSpeedKmh();
				bHaveValue = FMath::IsFinite(ScalarValue);
				break;
			case ECirrovaPresentationSource::GameplayValue:
				if (TryGetGameplayValue(Binding.DataKey, ScalarValue))
				{
					bHaveValue = FMath::IsFinite(ScalarValue);
				}
				break;
			case ECirrovaPresentationSource::ModuleOutput:
			{
				FCirrovaModuleOutputValue ModuleOutputValue;
				if (TryGetModuleOutputValue(Binding.ModuleStableId, Binding.DataKey, ModuleOutputValue)
					&& ModuleOutputValue.bValid)
				{
					ScalarValue = ModuleOutputValue.Value;
					bHaveValue = FMath::IsFinite(ScalarValue);
				}
				break;
			}
			case ECirrovaPresentationSource::WheelInContact:
				{
					FCirrovaRoleHandle Handle;
					int32 Slot = INDEX_NONE;
					if (!ResolveRoleSlot(Binding.RoleName, Handle, Slot)) { break; }
					FCirrovaWheelRoleSample RoleSample;
					if (!ReadRoleSample(Handle, true, RoleSample)) { break; }
					bBoolValue = RoleSample.bInContact;
					ScalarValue = bBoolValue ? 1.0f : 0.0f;
					bHaveValue = true;
					break;
				}
			case ECirrovaPresentationSource::WheelContactPoint:
				{
					FCirrovaRoleHandle Handle;
					int32 Slot = INDEX_NONE;
					if (!ResolveRoleSlot(Binding.RoleName, Handle, Slot)) { break; }
					if (!WheelStates.IsValidIndex(Slot) || !InterpolatedWheels.IsValidIndex(Slot)) { break; }
					VectorValue = Binding.bUseRawSample
						? WheelStates[Slot].ContactPoint
						: InterpolatedWheels[Slot].ContactPoint;
					bHaveValue = IsFinitePresentationVector(VectorValue);
					bInterpolated = !Binding.bUseRawSample;
					break;
				}
			case ECirrovaPresentationSource::WheelSlipRatio:
				{
					FCirrovaRoleHandle Handle;
					int32 Slot = INDEX_NONE;
					if (!ResolveRoleSlot(Binding.RoleName, Handle, Slot)) { break; }
					if (!WheelStates.IsValidIndex(Slot)) { break; }
					ScalarValue = WheelStates[Slot].SlipRatio;
					bHaveValue = FMath::IsFinite(ScalarValue);
					break;
				}
			case ECirrovaPresentationSource::WheelOmega:
				{
					FCirrovaRoleHandle Handle;
					int32 Slot = INDEX_NONE;
					if (!ResolveRoleSlot(Binding.RoleName, Handle, Slot)) { break; }
					if (!WheelStates.IsValidIndex(Slot) || !InterpolatedWheels.IsValidIndex(Slot)) { break; }
					ScalarValue = Binding.bUseRawSample
						? WheelStates[Slot].Omega
						: InterpolatedWheels[Slot].Omega;
					bHaveValue = FMath::IsFinite(ScalarValue);
					bInterpolated = !Binding.bUseRawSample;
					break;
				}
			case ECirrovaPresentationSource::WheelTravel:
			case ECirrovaPresentationSource::WheelSteerAngle:
			case ECirrovaPresentationSource::WheelSpinAngle:
				{
					FCirrovaRoleHandle Handle;
					int32 Slot = INDEX_NONE;
					if (!ResolveRoleSlot(Binding.RoleName, Handle, Slot)) { break; }
					FCirrovaWheelRoleSample RoleSample;
					if (!ReadRoleSample(Handle, Binding.bUseRawSample, RoleSample)) { break; }
					if (Binding.Source == ECirrovaPresentationSource::WheelTravel) { ScalarValue = RoleSample.TravelM; }
					else if (Binding.Source == ECirrovaPresentationSource::WheelSteerAngle) { ScalarValue = RoleSample.SteerAngleDegrees; }
					else { ScalarValue = RoleSample.SpinAngleRad; }
					bHaveValue = FMath::IsFinite(ScalarValue);
					bInterpolated = !Binding.bUseRawSample;
					break;
				}
			default:
				break;
			}
			if (!bHaveValue) { continue; }
			const float MappedValue = Binding.Source == ECirrovaPresentationSource::WheelContactPoint
				? 0.0f
				: ScalarValue * Binding.ValueScale + Binding.ValueOffset;
			if (!FMath::IsFinite(MappedValue)) { continue; }

			FCirrovaPresentationSample Sample;
			InitSample(Binding, Index, bInterpolated, Sample);
			Sample.Value = MappedValue;
			Sample.VectorValue = VectorValue;
			Sample.bBoolValue = bBoolValue;
			Sample.bValid = true;
			ICirrovaPresentationTarget::Execute_OnPresentationSample(CustomTarget, Sample);
			Runtime.LastSample = Sample;
			continue;
		}
	}
}

void UCirrovaVehicleComponent::ResetVehicleState()
{
	if (!IsInGameThread()) { return; }
	ThrottleInput = 0.0f;
	SteeringInput = 0.0f;
	BrakeInput = 0.0f;
	HandbrakeInput = 0.0f;
	GearInput = 0;
	WriteInputValue(CirrovaInput::Throttle(), FCirrovaChannelValue::MakeFloat(0.0f));
	WriteInputValue(CirrovaInput::Steering(), FCirrovaChannelValue::MakeFloat(0.0f));
	WriteInputValue(CirrovaInput::Brake(), FCirrovaChannelValue::MakeFloat(0.0f));
	WriteInputValue(CirrovaInput::Handbrake(), FCirrovaChannelValue::MakeFloat(0.0f));
	WriteInputValue(CirrovaInput::Gear(), FCirrovaChannelValue::MakeInt(0));
	if (UCirrovaDefaultInputProducer* Default = Cast<UCirrovaDefaultInputProducer>(DefaultInputProducer))
	{
		Default->ClearBuffers();
		Default->SetChannelValue(CirrovaInput::Gear(), FCirrovaChannelValue::MakeInt(0));
	}
	ControlStates.Reset();
	ClearTrackRatios();
	bNeutralResetActive = false;
	bHasGearRequest = false;
	bGearRequestAwaitingConfirm = false;
	GearRequestTarget = 0;
	GearRequestSteppedGear = 0;
	GearRequestConfirmTimer = 0.0f;
	bResetPending = true;
	bHasReceivedOutput = false;
	CurrentGearState = 0;
	TargetGearState = 0;
	bShiftingState = false;
	LastGearOutput = 0;
	bGearEventBaselineValid = false;
	bWasGrounded = false;
	WheelTouchPrev.Init(0, WheelTouchPrev.Num());
	WheelSlipPrev.Init(0, WheelSlipPrev.Num());
	WheelLockedPrev.Init(0, WheelLockedPrev.Num());
	WheelBottomedPrev.Init(0, WheelBottomedPrev.Num());
	WheelRecycleStates.Reset();
	WheelRecycleOrder.Reset();
	PerformanceMeasure.Reset();
	OnVehicleResetEvent.Broadcast();
	OnVehicleResetNative.Broadcast();
}

void UCirrovaVehicleComponent::TeleportVehicle(const FTransform& Transform, const bool bSweep)
{
	if (!IsInGameThread()) { return; }
	const FVector Location = Transform.GetLocation();
	const FQuat Rotation = Transform.GetRotation();
	if (!FMath::IsFinite(Location.X) || !FMath::IsFinite(Location.Y) || !FMath::IsFinite(Location.Z)
		|| !FMath::IsFinite(Rotation.X) || !FMath::IsFinite(Rotation.Y)
		|| !FMath::IsFinite(Rotation.Z) || !FMath::IsFinite(Rotation.W)
		|| Rotation.SizeSquared() <= 1.0e-12f)
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：传送变换含非有限值或无效旋转，已忽略。"));
		return;
	}
	if (!ChassisPrimitive.IsValid()) { ResolveChassisPrimitive(); }
	if (UPrimitiveComponent* Root = ChassisPrimitive.Get())
	{
		Root->SetWorldLocationAndRotation(
			Location,
			Rotation.GetNormalized(),
			bSweep,
			nullptr,
			ETeleportType::TeleportPhysics
		);
		Root->SetPhysicsLinearVelocity(FVector::ZeroVector);
		Root->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
		Root->WakeRigidBody();
	}
	bTeleportPending = true;
}

void UCirrovaVehicleComponent::SetPhysicsProxyOverride(IPhysicsProxyBase* Proxy)
{
	if (!IsInGameThread() || PhysicsProxyOverride == Proxy) { return; }
	PhysicsProxyOverride = Proxy;
	if (bPhysicsStateActive)
	{
		TeardownPhysics(true);
		bInitializationFailed = false;
		SetComponentTickEnabled(true);
		TryInitializePhysics();
	}
}

void UCirrovaVehicleComponent::ClearPhysicsProxyOverride()
{
	SetPhysicsProxyOverride(nullptr);
}

void UCirrovaVehicleComponent::CaptureWheelCarryStates(TArray<FCirrovaWheelCarryState>& OutStates) const
{
	OutStates.Reset();
	for (int32 Index = 0; Index < WheelStableIds.Num(); ++Index)
	{
		FCirrovaWheelCarryState State;
		State.StableId = WheelStableIds[Index];
		if (WheelStates.IsValidIndex(Index))
		{
			State.WheelAngleRad = WheelStates[Index].WheelAngleRad;
			State.SteeringAngleRad = FMath::DegreesToRadians(WheelStates[Index].SteeringAngleDegrees);
			State.ABSModulation = WheelStates[Index].ABSModulation;
			State.TCSModulation = WheelStates[Index].TCSModulation;
		}
		State.bValid = true;
		OutStates.Add(State);
	}
	for (const TPair<int32, FCirrovaWheelCarryState>& Pair : WheelRecycleStates)
	{
		const bool bExists = OutStates.ContainsByPredicate(
			[&Pair](const FCirrovaWheelCarryState& State) { return State.StableId == Pair.Key; }
		);
		if (!bExists) { OutStates.Add(Pair.Value); }
	}
}


void UCirrovaVehicleComponent::RememberRemovedWheelState(const FCirrovaWheelCarryState& State)
{
	if (WheelRecycleStates.Contains(State.StableId))
	{
		WheelRecycleOrder.Remove(State.StableId);
	}
	WheelRecycleStates.Add(State.StableId, State);
	WheelRecycleOrder.Add(State.StableId);
	while (WheelRecycleOrder.Num() > 16)
	{
		const int32 Evict = WheelRecycleOrder[0];
		WheelRecycleOrder.RemoveAt(0);
		WheelRecycleStates.Remove(Evict);
	}
}

bool UCirrovaVehicleComponent::TryRebuildTopology(FString& OutError)
{
	OutError.Reset();
	if (!IsInGameThread())
	{
		OutError = TEXT("只能在游戏线程重建拓扑。");
		return false;
	}
	if (!bPhysicsStateActive || !ModuleAssembly)
	{
		OutError = TEXT("载具尚未激活，无法重建拓扑。");
		return false;
	}
	UCirrovaSchedulerSubsystem* Scheduler = GetWorld()
		? GetWorld()->GetSubsystem<UCirrovaSchedulerSubsystem>()
		: nullptr;
	if (!Scheduler)
	{
		OutError = TEXT("调度器不可用。");
		return false;
	}

	FString ConfigurationError;
	if (!ValidateConfiguration(ConfigurationError) || !ValidateExtendedConfiguration(ConfigurationError))
	{
		OutError = ConfigurationError;
		return false;
	}

	// 采集旧拓扑状态（GT 快照 + 回收表）。
	CaptureWheelCarryStates(PendingWheelCarryStates);

	TUniquePtr<FCirrovaVehicleRuntime> CandidateRuntime = MakeUnique<FCirrovaVehicleRuntime>();
	TSharedPtr<FCirrovaModuleAssembly> CandidateAssembly;
	FString BuildError;
	if (!BuildRuntime(*CandidateRuntime, CandidateAssembly, BuildError, true, false))
	{
		PendingWheelCarryStates.Reset();
		OutError = BuildError;
		return false;
	}

	if (!Scheduler->CanRegisterVehicle(this, CandidateRuntime.Get()))
	{
		PendingWheelCarryStates.Reset();
		OutError = TEXT("调度器当前无法注册新拓扑，已保留当前拓扑。");
		return false;
	}

	const int64 CandidateLayoutId = static_cast<int64>(CandidateRuntime->WheelLayoutId);
	if (CandidateRuntime->Graph) { RefreshCachedTopologyCounts(*CandidateRuntime->Graph); }

	// 驱动状态迁移（来自最近输出）。
	if (bHasReceivedOutput)
	{
		FCirrovaDrivetrainOutput State;
		State.bInitialized = true;
		State.CurrentGear = CurrentGearState;
		State.TargetGear = TargetGearState;
		State.ShiftTimer = LastWheelBaseShiftTimer;
		State.HysteresisTimer = LastWheelBaseHysteresisTimer;
		State.LastEngagedGear = LastEngagedGearState;
		State.bHasGearShiftBaseline = bLastHasGearBaseline;
		State.bNeutralRequested = bLastNeutralRequested;
		State.bAutoShiftArmed = bLastAutoShiftArmed;
		State.ChangeUpRPM = LastChangeUpRPM;
		State.ChangeDownRPM = LastChangeDownRPM;
		State.GearRatio = GearRatioState;
		State.ClutchEngagement = LastClutchEngagement;
		State.bShifting = State.ShiftTimer > 0.0f;
		State.ShiftPhase = static_cast<CirrovaEngine::ECirrovaShiftPhase>(
			FMath::Clamp(LastShiftPhase, 0, 3)
		);
		State.ClutchReleaseTimer = FMath::IsFinite(LastClutchReleaseTimer) ? FMath::Max(LastClutchReleaseTimer, 0.0f) : 0.0f;
		State.LatencyTimer = FMath::IsFinite(LastLatencyTimer) ? FMath::Max(LastLatencyTimer, 0.0f) : 0.0f;
		State.WheelSpeedAtClutchRPM = FMath::IsFinite(LastWheelSpeedAtClutchRPM)
			? FMath::Max(LastWheelSpeedAtClutchRPM, 0.0f)
			: 0.0f;
		State.bShiftBlockedBySlip = bLastShiftBlockedBySlip;
		CandidateRuntime->Drivetrain.RestoreState(State);
		CandidateRuntime->DrivetrainOutput = State;
	}

	const int32 NewCount = CandidateRuntime->Wheels.Num();
	TArray<int32> NewStableIds;
	TArray<int32> NewConfigIndices;
	NewStableIds.SetNum(NewCount);
	NewConfigIndices.SetNum(NewCount);
	for (int32 Index = 0; Index < NewCount; ++Index)
	{
		NewStableIds[Index] = CandidateRuntime->Wheels[Index].StableId;
		NewConfigIndices[Index] = CandidateRuntime->Wheels[Index].ConfigIndex;
	}
	const TArray<int32> OldStableIds = WheelStableIds;

	// 在移交运行态前采集 GT 元数据快照。
	TArray<FVector> NewMountLocations;
	TArray<FCirrovaWheelState> NewWheelStates;
	TArray<FCirrovaInterpolatedWheelState> NewInterpolated;
	NewMountLocations.SetNum(NewCount);
	NewWheelStates.SetNum(NewCount);
	NewInterpolated.SetNum(NewCount);
	for (int32 Index = 0; Index < NewCount; ++Index)
	{
		const FCirrovaWheelRuntime& Wheel = CandidateRuntime->Wheels[Index];
		NewMountLocations[Index] = Wheel.MountLocation;
		FCirrovaWheelState& State = NewWheelStates[Index];
		State = FCirrovaWheelState();
		State.MaxLength = Wheel.MaxLength;
		State.Radius = Wheel.Radius;
		State.SuspensionAxis = Wheel.SuspensionAxis;
		State.WheelAngleRad = Wheel.WheelAngleRad;
		State.SteeringAngleDegrees = FMath::RadiansToDegrees(Wheel.SteeringAngleRad);
		FCirrovaInterpolatedWheelState& Interp = NewInterpolated[Index];
		Interp = FCirrovaInterpolatedWheelState();
		Interp.Radius = Wheel.Radius;
		Interp.MaxLength = Wheel.MaxLength;
		Interp.RestLength = Wheel.RestLength;
		Interp.MinLength = Wheel.MinLength;
		Interp.bReverseDirection = Wheel.bReverseDirection;
		Interp.SuspensionAxis = Wheel.SuspensionAxis;
		Interp.bInContact = Wheel.bInContact;
		Interp.SuspensionLength = Wheel.CurrentLength;
		Interp.Compression = Wheel.Compression;
		Interp.SteeringAngleDegrees = FMath::RadiansToDegrees(Wheel.SteeringAngleRad);
		Interp.WheelAngleRad = Wheel.WheelAngleRad;
	}

	// 提交：注销旧运行态（延迟释放），注册新运行态。
	Scheduler->UnregisterVehicle(this);
	ResetGameplayForRebuild();
	ModuleAssembly = MoveTemp(CandidateAssembly);
	if (ModuleAssembly && ModuleAssembly->GetPlan())
	{
		PlanRevisionBase = ModuleAssembly->GetPlan()->Revision;
	}
	ResetPlanRevisionHistory();
	ObservationCache.Reset();
	ModuleOutputValueCache.Reset();
	StaleOutputFrameCount = 0;
	AppliedModuleRevision = 0;
	LastConfirmedRevision = 0;
	LastConfirmedModules.Reset();
	if (ModuleAssembly && ModuleAssembly->GetPlan())
	{
		RegisterAcceptedPlanLayout(ModuleAssembly->GetPlan()->Revision);
	}
	CandidateRuntime->NetworkBridge = NetworkBridge;
	int32 RegisteredVehicleId = INDEX_NONE;
	if (!Scheduler->RegisterVehicle(this, MoveTemp(CandidateRuntime), &RegisteredVehicleId))
	{
		PendingWheelCarryStates.Reset();
		OutError = TEXT("新拓扑注册到调度器失败。");
		UE_LOG(
			LogCirrova,
			Error,
			TEXT("Cirrova 载具组件：拓扑重建预检通过但新运行态注册失败，已拆除物理状态。")
		);
		TeardownPhysics(true);
		return false;
	}

	// 更新 GT 元数据与事件基准，并广播轮增删事件。
	TArray<uint8> NewTouch;
	TArray<uint8> NewSlip;
	TArray<uint8> NewLocked;
	TArray<uint8> NewBottomed;
	TArray<uint8> NewBaseline;
	NewTouch.Init(0, NewCount);
	NewSlip.Init(0, NewCount);
	NewLocked.Init(0, NewCount);
	NewBottomed.Init(0, NewCount);
	NewBaseline.Init(0, NewCount);
	for (int32 Index = 0; Index < NewCount; ++Index)
	{
		const int32 OldIndex = OldStableIds.IndexOfByKey(NewStableIds[Index]);
		if (OldIndex != INDEX_NONE)
		{
			NewTouch[Index] = WheelTouchPrev.IsValidIndex(OldIndex) ? WheelTouchPrev[OldIndex] : 0;
			NewSlip[Index] = WheelSlipPrev.IsValidIndex(OldIndex) ? WheelSlipPrev[OldIndex] : 0;
			NewLocked[Index] = WheelLockedPrev.IsValidIndex(OldIndex) ? WheelLockedPrev[OldIndex] : 0;
			NewBottomed[Index] = WheelBottomedPrev.IsValidIndex(OldIndex) ? WheelBottomedPrev[OldIndex] : 0;
		}
		else
		{
			NewBaseline[Index] = 1;
		}
	}

	struct FRemovedWheelEvent
	{
		int32 OldIndex = INDEX_NONE;
		int32 StableId = 0;
		bool bWasSlip = false;
		bool bWasLocked = false;
		bool bHasCarry = false;
		FCirrovaWheelCarryState Carry;
	};
	TArray<FRemovedWheelEvent> RemovedWheelEvents;
	for (int32 OldIndex = 0; OldIndex < OldStableIds.Num(); ++OldIndex)
	{
		const int32 StableId = OldStableIds[OldIndex];
		if (NewStableIds.Contains(StableId)) { continue; }
		FRemovedWheelEvent Event;
		Event.OldIndex = OldIndex;
		Event.StableId = StableId;
		Event.bWasSlip = WheelSlipPrev.IsValidIndex(OldIndex) && WheelSlipPrev[OldIndex] != 0;
		Event.bWasLocked = WheelLockedPrev.IsValidIndex(OldIndex) && WheelLockedPrev[OldIndex] != 0;
		if (WheelStates.IsValidIndex(OldIndex))
		{
			Event.Carry.StableId = StableId;
			Event.Carry.WheelAngleRad = WheelStates[OldIndex].WheelAngleRad;
			Event.Carry.SteeringAngleRad = FMath::DegreesToRadians(WheelStates[OldIndex].SteeringAngleDegrees);
			Event.Carry.ABSModulation = WheelStates[OldIndex].ABSModulation;
			Event.Carry.TCSModulation = WheelStates[OldIndex].TCSModulation;
			Event.Carry.bValid = true;
			Event.bHasCarry = true;
		}
		RemovedWheelEvents.Add(Event);
	}
	TArray<int32> AddedWheelIndices;
	for (int32 NewIndex = 0; NewIndex < NewCount; ++NewIndex)
	{
		if (!OldStableIds.Contains(NewStableIds[NewIndex])) { AddedWheelIndices.Add(NewIndex); }
	}

	++PhysicsGeneration;
	ActiveRegisteredVehicleId = RegisteredVehicleId;
	ActiveWheelLayoutId = CandidateLayoutId;
	ActiveWheelStableIds = NewStableIds;
	ResetRoleObservationState(false);
	bWarnedRoleIdentityMismatch = false;

	WheelStableIds = MoveTemp(NewStableIds);
	ActiveWheelConfigIndices = MoveTemp(NewConfigIndices);
	WheelTouchPrev = MoveTemp(NewTouch);
	WheelSlipPrev = MoveTemp(NewSlip);
	WheelLockedPrev = MoveTemp(NewLocked);
	WheelBottomedPrev = MoveTemp(NewBottomed);
	WheelBaselinePending = MoveTemp(NewBaseline);

	WheelStates = MoveTemp(NewWheelStates);
	InterpolatedWheels = MoveTemp(NewInterpolated);
	WheelMountLocations = MoveTemp(NewMountLocations);
	if (IPhysicsProxyBase* CurrentProxy = ResolveActiveRootProxy()) { ActiveRootProxy = CurrentProxy; }

	for (const FRemovedWheelEvent& Event : RemovedWheelEvents)
	{
		if (Event.bWasSlip)
		{
			OnWheelSlipStoppedEvent.Broadcast(Event.OldIndex);
			OnWheelSlipStoppedNative.Broadcast(Event.OldIndex);
		}
		if (Event.bWasLocked)
		{
			OnWheelLockedChangedEvent.Broadcast(Event.OldIndex, false);
			OnWheelLockedChangedNative.Broadcast(Event.OldIndex, false);
		}
		if (Event.bHasCarry) { RememberRemovedWheelState(Event.Carry); }
		OnWheelRemovedEvent.Broadcast(Event.OldIndex, static_cast<int64>(Event.StableId));
		OnWheelRemovedNative.Broadcast(Event.OldIndex, static_cast<int64>(Event.StableId));
	}
	for (const int32 NewIndex : AddedWheelIndices)
	{
		if (!WheelStableIds.IsValidIndex(NewIndex)) { continue; }
		OnWheelAddedEvent.Broadcast(NewIndex, static_cast<int64>(WheelStableIds[NewIndex]));
		OnWheelAddedNative.Broadcast(NewIndex, static_cast<int64>(WheelStableIds[NewIndex]));
	}

	for (const int32 StableId : WheelStableIds)
	{
		WheelRecycleStates.Remove(StableId);
		WheelRecycleOrder.Remove(StableId);
	}

	PendingWheelCarryStates.Reset();
	ApplyCollisionBindings();
	RebuildPresentationPlan();
	return true;
}

bool UCirrovaVehicleComponent::SetWheelEnabled(const int32 WheelIndex, const bool bEnabled)
{
	if (!IsInGameThread() || !ActiveWheelConfigs.IsValidIndex(WheelIndex)) { return false; }
	if (WheelEnabled.Num() != ActiveWheelConfigs.Num()) { WheelEnabled.Init(true, ActiveWheelConfigs.Num()); }
	if (WheelEnabled[WheelIndex] == bEnabled) { return true; }
	if (!bPhysicsStateActive)
	{
		WheelEnabled[WheelIndex] = bEnabled;
		return true;
	}

	WheelEnabled[WheelIndex] = bEnabled;
	int32 ActiveCount = 0;
	for (const bool bActive : WheelEnabled) { if (bActive) { ++ActiveCount; } }
	if (ActiveCount == 0)
	{
		WheelEnabled[WheelIndex] = !bEnabled;
		return false;
	}

	FString Error;
	if (!TryRebuildTopology(Error))
	{
		WheelEnabled[WheelIndex] = !bEnabled;
		return false;
	}
	return true;
}

bool UCirrovaVehicleComponent::IsWheelEnabled(const int32 WheelIndex) const
{
	if (!ActiveWheelConfigs.IsValidIndex(WheelIndex)) { return false; }
	return WheelEnabled.IsValidIndex(WheelIndex) ? WheelEnabled[WheelIndex] : true;
}

bool UCirrovaVehicleComponent::TryApplyParts(const TArray<FCirrovaPartSnapshot>& Parts, FString& OutError)
{
	OutError.Reset();
	if (!IsInGameThread())
	{
		OutError = TEXT("只能在游戏线程应用部件快照。");
		return false;
	}

	if (Parts.IsEmpty())
	{
		// 空快照：已有拓扑时清空（载具解体）；本就没有拓扑时幂等标记为已解体。
		if (ActiveWheelConfigs.IsEmpty() && !bPhysicsStateActive)
		{
			bDisassembled = true;
			return true;
		}
		if (bPhysicsStateActive) { TeardownPhysics(true); }
		ActiveWheelConfigs.Reset();
		WheelEnabled.Reset();
		AcceptedModuleGraph.Reset();
		bDisassembled = true;
		++PlanRevisionBase;
		return true;
	}

	TArray<FCirrovaWheelConfig> NewConfigs;
	TSet<int32> SeenStableIds;
	for (int32 PartIndex = 0; PartIndex < Parts.Num(); ++PartIndex)
	{
		const FCirrovaPartSnapshot& Part = Parts[PartIndex];
		if (!Part.bIsWheel)
		{
			OutError = FString::Printf(TEXT("部件 %d (%s) 不是车轮部件，当前仅支持车轮部件。"), PartIndex, *Part.PartName.ToString());
			return false;
		}
		FCirrovaWheelConfig Config = Part.Wheel;
		if (Part.StableId < 0)
		{
			OutError = FString::Printf(TEXT("部件 %d 的稳定标识不得为负。"), PartIndex);
			return false;
		}
		if (Part.StableId > 0)
		{
			if (Part.StableId > MAX_int32)
			{
				OutError = FString::Printf(TEXT("部件 %d 的稳定标识超出范围。"), PartIndex);
				return false;
			}
			Config.StableId = static_cast<int32>(Part.StableId);
		}
		else
		{
			Config.StableId = -1;
		}
		if (Config.StableId >= 0)
		{
			if (SeenStableIds.Contains(Config.StableId))
			{
				OutError = FString::Printf(TEXT("部件 %d 的稳定标识 %d 重复。"), PartIndex, Config.StableId);
				return false;
			}
			SeenStableIds.Add(Config.StableId);
		}
		if (!Part.MountLocation.IsNearlyZero())
		{
			Config.MountLocation = Part.MountLocation;
		}
		NewConfigs.Add(MoveTemp(Config));
	}

	const TArray<FCirrovaWheelConfig> OldConfigs = ActiveWheelConfigs;
	const TArray<bool> OldEnabled = WheelEnabled;
	const bool bWasDisassembled = bDisassembled;
	const bool bWasActive = bPhysicsStateActive;

	ActiveWheelConfigs = MoveTemp(NewConfigs);
	WheelEnabled.Init(true, ActiveWheelConfigs.Num());
	bDisassembled = false;

	if (bWasActive)
	{
		FString RebuildError;
		if (!TryRebuildTopology(RebuildError))
		{
			ActiveWheelConfigs = OldConfigs;
			WheelEnabled = OldEnabled;
			bDisassembled = bWasDisassembled;
			OutError = RebuildError;
			return false;
		}
		return true;
	}

	bInitializationFailed = false;
	bHasReceivedOutput = false;
	SetComponentTickEnabled(true);
	TryInitializePhysics();
	if (bInitializationFailed)
	{
		ActiveWheelConfigs = OldConfigs;
		WheelEnabled = OldEnabled;
		bDisassembled = bWasDisassembled;
		bInitializationFailed = false;
		SetComponentTickEnabled(true);
		OutError = TEXT("应用部件快照后初始化拓扑失败。");
		return false;
	}
	return true;
}

bool UCirrovaVehicleComponent::TryReparentPart(const int64 WheelStableId, const int32 NewAxleIndex, FString& OutError)
{
	OutError.Reset();
	if (!IsInGameThread()) { OutError = TEXT("只能在游戏线程重挂部件。"); return false; }
	int32 ConfigIndex = INDEX_NONE;
	for (int32 Index = 0; Index < ActiveWheelConfigs.Num(); ++Index)
	{
		if (ResolveConfiguredWheelStableId(Index) == WheelStableId) { ConfigIndex = Index; break; }
	}
	if (ConfigIndex == INDEX_NONE)
	{
		OutError = FString::Printf(TEXT("未找到稳定标识 %lld 的车轮部件。"), WheelStableId);
		return false;
	}
	if (NewAxleIndex < -1 || NewAxleIndex >= FMath::Max(ActiveAxles.Num(), 1))
	{
		OutError = TEXT("目标轴索引无效。");
		return false;
	}
	if (NewAxleIndex >= 0 && ActiveAxles.IsEmpty())
	{
		OutError = TEXT("尚未配置轴列表，不能通过轴索引重挂。");
		return false;
	}
	const int32 OldAxleIndex = ActiveWheelConfigs[ConfigIndex].AxleIndex;
	if (NewAxleIndex == OldAxleIndex) { return true; }

	// 轴显式列表与 Config.AxleIndex 双轨并存：重挂时同步旧/新轴列表，失败时完整回滚。
	const bool bHasOldAxle = ActiveAxles.IsValidIndex(OldAxleIndex);
	const bool bHasNewAxle = ActiveAxles.IsValidIndex(NewAxleIndex);
	TArray<int32> OldAxleWheels = bHasOldAxle
		? ActiveAxles[OldAxleIndex].WheelIndices
		: TArray<int32>();
	TArray<int32> NewAxleWheels = bHasNewAxle
		? ActiveAxles[NewAxleIndex].WheelIndices
		: TArray<int32>();
	if (bHasOldAxle) { ActiveAxles[OldAxleIndex].WheelIndices.Remove(ConfigIndex); }
	if (bHasNewAxle) { ActiveAxles[NewAxleIndex].WheelIndices.AddUnique(ConfigIndex); }
	ActiveWheelConfigs[ConfigIndex].AxleIndex = NewAxleIndex;
	if (bPhysicsStateActive)
	{
		if (!TryRebuildTopology(OutError))
		{
			ActiveWheelConfigs[ConfigIndex].AxleIndex = OldAxleIndex;
			if (bHasOldAxle) { ActiveAxles[OldAxleIndex].WheelIndices = MoveTemp(OldAxleWheels); }
			if (bHasNewAxle) { ActiveAxles[NewAxleIndex].WheelIndices = MoveTemp(NewAxleWheels); }
			return false;
		}
	}
	return true;
}

bool UCirrovaVehicleComponent::TrySetWheelSpeedLimit(
	const int64 WheelStableId,
	const float LimitRadPerSec,
	FString& OutError
)
{
	OutError.Reset();
	if (!IsInGameThread()) { OutError = TEXT("只能在游戏线程更新车轮限速。"); return false; }
	if (!FMath::IsFinite(LimitRadPerSec) || LimitRadPerSec < 0.0f)
	{
		OutError = TEXT("车轮最大角速度必须为非负有限值。");
		return false;
	}
	int32 ConfigIndex = INDEX_NONE;
	for (int32 Index = 0; Index < ActiveWheelConfigs.Num(); ++Index)
	{
		if (ResolveConfiguredWheelStableId(Index) == WheelStableId) { ConfigIndex = Index; break; }
	}
	if (ConfigIndex == INDEX_NONE)
	{
		OutError = FString::Printf(TEXT("未找到稳定标识 %lld 的车轮部件。"), WheelStableId);
		return false;
	}
	const float OldLimit = ActiveWheelConfigs[ConfigIndex].Tire.MaxRotationVelocityRadPerSec;
	if (OldLimit == LimitRadPerSec) { return true; }
	ActiveWheelConfigs[ConfigIndex].Tire.MaxRotationVelocityRadPerSec = LimitRadPerSec;
	if (bPhysicsStateActive)
	{
		if (!TryRebuildTopology(OutError))
		{
			ActiveWheelConfigs[ConfigIndex].Tire.MaxRotationVelocityRadPerSec = OldLimit;
			return false;
		}
	}
	return true;
}

#pragma endregion

#pragma region 配置校验扩展

bool UCirrovaVehicleComponent::ValidateExtendedConfiguration(FString& OutError) const
{
	auto Fail = [&OutError](const FString& Message) { OutError = Message; return false; };

	if (static_cast<uint8>(TransmissionType) > 1)
	{
		return Fail(TEXT("变速箱类型枚举值无效"));
	}
	if (!FMath::IsFinite(MotorMaxTorque) || MotorMaxTorque < 0.0f) { return Fail(TEXT("电动机最大扭矩必须为非负有限值")); }
	if (!FMath::IsFinite(MotorMaxRPM) || MotorMaxRPM < 0.0f) { return Fail(TEXT("电动机最大转速必须为非负有限值")); }
	if (!FMath::IsFinite(MotorInertia) || MotorInertia <= 0.0f) { return Fail(TEXT("电动机转动惯量必须为正有限值")); }
	if (!FMath::IsFinite(EngineIdleCreepTorqueRatio) || EngineIdleCreepTorqueRatio < 0.0f || EngineIdleCreepTorqueRatio > 1.0f)
	{
		return Fail(TEXT("怠速蠕行比例必须在 [0, 1]"));
	}
	if (!FMath::IsFinite(EngineRevUpRateRPM) || EngineRevUpRateRPM < 0.0f)
	{
		return Fail(TEXT("发动机自由升速速率必须为非负有限值"));
	}
	if (!FMath::IsFinite(EngineRevDownRateRPM) || EngineRevDownRateRPM < 0.0f)
	{
		return Fail(TEXT("发动机自由降速速率必须为非负有限值"));
	}
	if (!FMath::IsFinite(EngineRevLimitSoftBand) || EngineRevLimitSoftBand < 0.0f || EngineRevLimitSoftBand > 0.5f)
	{
		return Fail(TEXT("发动机软限速带宽必须在 [0, 0.5]"));
	}
	if (!FMath::IsFinite(EngineOverRevBrakeScale) || EngineOverRevBrakeScale < 0.0f)
	{
		return Fail(TEXT("发动机超速制动比例必须为非负有限值"));
	}
	if (!FMath::IsFinite(ClutchMaxTorque) || ClutchMaxTorque < 0.0f)
	{
		return Fail(TEXT("离合器最大扭矩必须为非负有限值"));
	}
	if (!FMath::IsFinite(ClutchStrength) || ClutchStrength < 0.0f)
	{
		return Fail(TEXT("离合器强度必须为非负有限值"));
	}
	if (!FMath::IsFinite(FinalDriveRatio) || FinalDriveRatio <= 0.0f)
	{
		return Fail(TEXT("主减速比必须为正有限值"));
	}
	for (int32 Index = 0; Index < ReverseGearRatios.Num(); ++Index)
	{
		if (!FMath::IsFinite(ReverseGearRatios[Index]) || ReverseGearRatios[Index] <= 0.0f)
		{
			return Fail(FString::Printf(TEXT("倒挡齿比 %d 必须为正有限值"), Index));
		}
	}
	if (!FMath::IsFinite(ShiftUpRPMRatio) || ShiftUpRPMRatio <= 0.0f || ShiftUpRPMRatio > 1.0f)
	{
		return Fail(TEXT("升挡转速比例必须在 (0, 1]"));
	}
	if (!FMath::IsFinite(ShiftDownRPMRatio) || ShiftDownRPMRatio < 0.0f || ShiftDownRPMRatio > 1.0f)
	{
		return Fail(TEXT("降挡转速比例必须在 [0, 1]"));
	}
	if (ShiftDownRPMRatio >= ShiftUpRPMRatio)
	{
		return Fail(TEXT("降挡转速比例必须小于升挡转速比例"));
	}
	if (!FMath::IsFinite(GearChangeTime) || GearChangeTime < 0.0f)
	{
		return Fail(TEXT("换挡时间必须为非负有限值"));
	}
	if (!FMath::IsFinite(GearHysteresisTime) || GearHysteresisTime < 0.0f)
	{
		return Fail(TEXT("换挡滞后时间必须为非负有限值"));
	}
	if (!FMath::IsFinite(TransmissionEfficiency) || TransmissionEfficiency <= 0.0f || TransmissionEfficiency > 1.0f)
	{
		return Fail(TEXT("传动效率必须在 (0, 1]"));
	}
	if (!FMath::IsFinite(AutoStartThrottleThreshold) || AutoStartThrottleThreshold < 0.0f || AutoStartThrottleThreshold > 1.0f)
	{
		return Fail(TEXT("自动起步油门阈值必须在 [0, 1]"));
	}
	if (!FMath::IsFinite(AutoReverseSpeedThreshold) || AutoReverseSpeedThreshold < 0.0f)
	{
		return Fail(TEXT("自动倒挡车速阈值必须为非负有限值"));
	}

	TSet<int32> ResolvedAxleIds;
	for (int32 AxleIndex = 0; AxleIndex < ActiveAxles.Num(); ++AxleIndex)
	{
		const FCirrovaAxleConfig& Axle = ActiveAxles[AxleIndex];
		if (Axle.StableId < -1)
		{
			return Fail(FString::Printf(TEXT("轴 %d 的稳定标识不得小于 -1"), AxleIndex));
		}
		const int32 ResolvedStableId = Axle.StableId >= 0 ? Axle.StableId : AxleIndex;
		if (ResolvedAxleIds.Contains(ResolvedStableId))
		{
			return Fail(FString::Printf(TEXT("轴稳定标识 %d 重复"), ResolvedStableId));
		}
		ResolvedAxleIds.Add(ResolvedStableId);
		if (!FMath::IsFinite(Axle.DifferentialMaxTorque) || Axle.DifferentialMaxTorque < 0.0f
			|| !FMath::IsFinite(Axle.AxleInertia) || Axle.AxleInertia < 0.0f
			|| !FMath::IsFinite(Axle.TorqueWeight) || Axle.TorqueWeight < 0.0f)
		{
			return Fail(FString::Printf(TEXT("轴 %d 的限滑扭矩、惯量与分配权重必须为非负有限值"), AxleIndex));
		}
		if (static_cast<uint8>(Axle.LsdMode) > 1)
		{
			return Fail(FString::Printf(TEXT("轴 %d 的限滑模式枚举值无效"), AxleIndex));
		}
		if (!FMath::IsFinite(Axle.LimitedSlipRatio) || Axle.LimitedSlipRatio <= 1.0f)
		{
			return Fail(FString::Printf(TEXT("轴 %d 的限滑比必须为大于 1 的有限值"), AxleIndex));
		}
		if (!FMath::IsFinite(Axle.LeftRightSplit) || Axle.LeftRightSplit < 0.0f || Axle.LeftRightSplit > 1.0f)
		{
			return Fail(FString::Printf(TEXT("轴 %d 的左右分配比例必须在 [0, 1] 内"), AxleIndex));
		}
		for (const int32 WheelIndex : Axle.WheelIndices)
		{
			if (!ActiveWheelConfigs.IsValidIndex(WheelIndex))
			{
				return Fail(FString::Printf(TEXT("轴 %d 引用了无效车轮索引 %d"), AxleIndex, WheelIndex));
			}
		}
	}

	TSet<int32> ResolvedWheelIds;
	for (int32 Index = 0; Index < ActiveWheelConfigs.Num(); ++Index)
	{
		const FCirrovaWheelConfig& Config = ActiveWheelConfigs[Index];
		if (Config.StableId < -1)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的稳定标识不得小于 -1"), Index));
		}
		const int32 ResolvedStableId = Config.StableId >= 0 ? Config.StableId : Index;
		if (ResolvedWheelIds.Contains(ResolvedStableId))
		{
			return Fail(FString::Printf(TEXT("车轮稳定标识 %d 重复"), ResolvedStableId));
		}
		ResolvedWheelIds.Add(ResolvedStableId);
		if (Config.AxleIndex < -1)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的轴索引不得小于 -1"), Index));
		}
		if (Config.AxleIndex >= 0)
		{
			if (ActiveAxles.IsEmpty() || Config.AxleIndex >= ActiveAxles.Num())
			{
				return Fail(FString::Printf(TEXT("车轮 %d 的轴索引 %d 超出已配置的轴列表"), Index, Config.AxleIndex));
			}
		}
		if (!FMath::IsFinite(Config.SuspensionForceEffect)
			|| Config.SuspensionForceEffect < 0.0f || Config.SuspensionForceEffect > 10.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的悬挂力效应必须在 [0, 10]"), Index));
		}

		const FCirrovaWheelTireConfig& Tire = Config.Tire;
		if (!FMath::IsFinite(Tire.FrictionMultiplier) || Tire.FrictionMultiplier < 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的轮胎附着倍率必须为非负有限值"), Index));
		}
		if (!FMath::IsFinite(Tire.LateralFrictionScale) || Tire.LateralFrictionScale < 0.0f || Tire.LateralFrictionScale > 2.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的轮胎侧向附着倍率必须在 [0, 2]"), Index));
		}
		if (!FMath::IsFinite(Tire.StaticFrictionScale) || Tire.StaticFrictionScale <= 0.0f || Tire.StaticFrictionScale > 2.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的轮胎静摩擦倍率必须在 (0, 2]"), Index));
		}
		if (!FMath::IsFinite(Tire.LateralStiffnessOverride) || Tire.LateralStiffnessOverride < 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的轮胎侧向刚度覆盖必须为非负有限值"), Index));
		}
		if (!FMath::IsFinite(Tire.LateralSlipGraphMultiplier) || Tire.LateralSlipGraphMultiplier < 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的侧滑曲线倍率必须为非负有限值"), Index));
		}
		if (!FMath::IsFinite(Tire.SlipAngleLimitDeg) || Tire.SlipAngleLimitDeg < 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的侧偏角限幅必须为非负有限值"), Index));
		}
		if (!FMath::IsFinite(Tire.SlipModifier) || Tire.SlipModifier < 0.0f || Tire.SlipModifier > 1.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的打滑附着缩减必须在 [0, 1]"), Index));
		}
		if (!FMath::IsFinite(Tire.MaxRotationVelocityRadPerSec) || Tire.MaxRotationVelocityRadPerSec < 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的最大角速度必须为非负有限值"), Index));
		}
		if (!FMath::IsFinite(Tire.WheelInertiaOverride) || Tire.WheelInertiaOverride < 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的转动惯量覆盖必须为非负有限值"), Index));
		}
		for (int32 PointIndex = 0; PointIndex < Tire.LateralSlipGraph.Num(); ++PointIndex)
		{
			const FCirrovaTireSlipPoint& Point = Tire.LateralSlipGraph[PointIndex];
			if (!FMath::IsFinite(Point.AngleDeg) || !FMath::IsFinite(Point.ForceN))
			{
				return Fail(FString::Printf(TEXT("车轮 %d 的侧滑曲线点 %d 非有限"), Index, PointIndex));
			}
			if (PointIndex > 0 && Point.AngleDeg <= Tire.LateralSlipGraph[PointIndex - 1].AngleDeg)
			{
				return Fail(FString::Printf(TEXT("车轮 %d 的侧滑曲线角度必须严格递增"), Index));
			}
		}

		const FCirrovaWheelSlotConfig& Slot = Config.Slot;
		if (static_cast<uint8>(Slot.SteeringType) > 2)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的槽位转向几何枚举值无效"), Index));
		}
		if (!FMath::IsFinite(Slot.ForceOffsetCm.X)
			|| !FMath::IsFinite(Slot.ForceOffsetCm.Y)
			|| !FMath::IsFinite(Slot.ForceOffsetCm.Z))
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的力作用点偏移必须为有限值"), Index));
		}
		if (!FMath::IsFinite(Slot.MaxBrakeTorque) || (Slot.MaxBrakeTorque != -1.0f && Slot.MaxBrakeTorque < 0.0f))
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的脚刹最大扭矩必须为 -1 或非负有限值"), Index));
		}
		if (!FMath::IsFinite(Slot.HandbrakeTorque) || (Slot.HandbrakeTorque != -1.0f && Slot.HandbrakeTorque < 0.0f))
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的手刹扭矩必须为 -1 或非负有限值"), Index));
		}
		if (!FMath::IsFinite(Slot.AutoHandbrakeTorque) || (Slot.AutoHandbrakeTorque != -1.0f && Slot.AutoHandbrakeTorque < 0.0f))
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的自动手刹扭矩必须为 -1 或非负有限值"), Index));
		}
		if (!FMath::IsFinite(Slot.SteeringMaxAngleDeg) || Slot.SteeringMaxAngleDeg < 0.0f
			|| !FMath::IsFinite(Slot.SteeringRiseRateDegPerS) || Slot.SteeringRiseRateDegPerS < 0.0f
			|| !FMath::IsFinite(Slot.SteeringFallRateDegPerS) || Slot.SteeringFallRateDegPerS < 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的槽位转向角与速率参数必须为非负有限值"), Index));
		}
		if (!FMath::IsFinite(Slot.SteeringAngleRatio)
			|| (Slot.SteeringAngleRatio >= 0.0f && (Slot.SteeringAngleRatio < 0.01f || Slot.SteeringAngleRatio > 1.0f))
			|| (Slot.SteeringAngleRatio < 0.0f && Slot.SteeringAngleRatio != -1.0f))
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的槽位转向角度比例须为 -1 或 [0.01, 1]"), Index));
		}
		if (!FMath::IsFinite(Slot.SelfAligningTorqueGainDegPerNs)
			|| (Slot.SelfAligningTorqueGainDegPerNs < 0.0f && Slot.SelfAligningTorqueGainDegPerNs != -1.0f))
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的槽位回正增益无效"), Index));
		}
		if (!FMath::IsFinite(Slot.SteeringWheelBaseCm) || Slot.SteeringWheelBaseCm < 0.0f
			|| !FMath::IsFinite(Slot.SteeringTrackWidthCm) || Slot.SteeringTrackWidthCm < 0.0f
			|| !FMath::IsFinite(Slot.SteeringInitialAngleDeg))
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的槽位转向几何/初始角参数无效"), Index));
		}
	}

	if (!FMath::IsFinite(SteeringAngleRatio) || SteeringAngleRatio < 0.01f || SteeringAngleRatio > 1.0f)
	{
		return Fail(TEXT("转向角度比例必须在 [0.01, 1]"));
	}
	if (!FMath::IsFinite(SteeringRiseRateDegPerSec) || SteeringRiseRateDegPerSec < 0.0f
		|| !FMath::IsFinite(SteeringFallRateDegPerSec) || SteeringFallRateDegPerSec < 0.0f
		|| !FMath::IsFinite(SelfAligningTorqueGainDegPerNs) || SelfAligningTorqueGainDegPerNs < 0.0f)
	{
		return Fail(TEXT("转向速率与回正增益必须为非负有限值"));
	}
	for (int32 Index = 0; Index < SpeedSteeringCurve.Num(); ++Index)
	{
		const FCirrovaSpeedSteeringPoint& Point = SpeedSteeringCurve[Index];
		if (!FMath::IsFinite(Point.SpeedKmh) || !FMath::IsFinite(Point.Scale))
		{
			return Fail(FString::Printf(TEXT("车速转向曲线点 %d 非有限"), Index));
		}
		if (Index > 0 && Point.SpeedKmh <= SpeedSteeringCurve[Index - 1].SpeedKmh)
		{
			return Fail(TEXT("车速转向曲线的车速必须严格递增"));
		}
	}
	if (!FMath::IsFinite(AutoHandbrakeVelocityThresholdMps) || AutoHandbrakeVelocityThresholdMps < 0.0f)
	{
		return Fail(TEXT("自动手刹车速阈值必须为非负有限值"));
	}
	if (!FMath::IsFinite(DefaultSurfaceFriction) || DefaultSurfaceFriction < 0.0f || DefaultSurfaceFriction > 2.0f)
	{
		return Fail(TEXT("默认表面摩擦必须在 [0, 2]"));
	}
	if (!FMath::IsFinite(SuspensionBottomOutTolerance) || SuspensionBottomOutTolerance < 0.0f)
	{
		return Fail(TEXT("悬挂触底容差必须为非负有限值"));
	}
	if (!FMath::IsFinite(SlipStartAngleDeg) || SlipStartAngleDeg < 0.0f
		|| !FMath::IsFinite(SlipStopAngleDeg) || SlipStopAngleDeg < 0.0f
		|| SlipStopAngleDeg > SlipStartAngleDeg)
	{
		return Fail(TEXT("打滑事件侧偏角阈值须满足 0 <= 停止角 <= 开始角"));
	}
	if (!FMath::IsFinite(SlipStartRatio) || SlipStartRatio < 0.0f
		|| !FMath::IsFinite(SlipStopRatio) || SlipStopRatio < 0.0f)
	{
		return Fail(TEXT("打滑事件滑移率阈值必须为非负有限值"));
	}
	if (SlipStartRatio > 0.0f && SlipStopRatio > SlipStartRatio)
	{
		return Fail(TEXT("打滑停止滑移率不得超过开始滑移率"));
	}
	if (!FMath::IsFinite(AeroXAxisMultiplier) || AeroXAxisMultiplier < 0.0f
		|| !FMath::IsFinite(AeroYAxisMultiplier) || AeroYAxisMultiplier < 0.0f)
	{
		return Fail(TEXT("气动轴倍率必须为非负有限值"));
	}
	if (!FMath::IsFinite(AeroAngularDamping) || AeroAngularDamping < 0.0f
		|| !FMath::IsFinite(AeroMinSpeed) || AeroMinSpeed < 0.0f)
	{
		return Fail(TEXT("气动角阻尼与最低速度必须为非负有限值"));
	}
	if (!FMath::IsFinite(BodyLinearDamping) || BodyLinearDamping < 0.0f
		|| !FMath::IsFinite(BodyAngularDamping) || BodyAngularDamping < 0.0f)
	{
		return Fail(TEXT("覆盖物理体阻尼必须为非负有限值"));
	}
	if (InputQuantizationSteps < 0)
	{
		return Fail(TEXT("输入量化级数不得为负"));
	}
	for (int32 Index = 0; Index < Sockets.Num(); ++Index)
	{
		const FCirrovaVehicleSocket& Socket = Sockets[Index];
		if (!FMath::IsFinite(Socket.RelativeLocation.X)
			|| !FMath::IsFinite(Socket.RelativeLocation.Y)
			|| !FMath::IsFinite(Socket.RelativeLocation.Z)
			|| !FMath::IsFinite(Socket.RelativeRotation.Pitch)
			|| !FMath::IsFinite(Socket.RelativeRotation.Yaw)
			|| !FMath::IsFinite(Socket.RelativeRotation.Roll))
		{
			return Fail(FString::Printf(TEXT("附件点 %d 的相对变换非有限"), Index));
		}
	}
	return true;
}

#pragma endregion

#pragma region 碰撞抑制

void UCirrovaVehicleComponent::SetCollisionBindings(const TArray<FCirrovaCollisionBinding>& Bindings)
{
	if (!IsInGameThread()) { return; }
	CollisionBindings = Bindings;
	ApplyCollisionBindings();
}

void UCirrovaVehicleComponent::ClearCollisionBindings()
{
	if (!IsInGameThread()) { return; }
	CollisionBindings.Reset();
	ApplyCollisionBindings();
}

void UCirrovaVehicleComponent::ApplyCollisionBindings()
{
	if (!IsInGameThread()) { return; }

	struct FDesiredSuppression
	{
		TWeakObjectPtr<UPrimitiveComponent> Component;
		ECollisionEnabled::Type Mode = ECollisionEnabled::QueryOnly;
		FCollisionResponseContainer Responses{};
	};
	TArray<FDesiredSuppression> Desired;
	for (const FCirrovaCollisionBinding& Binding : CollisionBindings)
	{
		if (!Binding.bEnabled || !Binding.bSuppress) { continue; }
		USceneComponent* SceneComponent = Binding.SceneTarget.Get();
		if (!SceneComponent)
		{
			const bool bReferenceSet = Binding.Component.OverrideComponent.IsValid()
				|| !Binding.Component.ComponentProperty.IsNone()
				|| !Binding.Component.PathToComponent.IsEmpty()
				|| Binding.Component.OtherActor.IsValid();
			if (bReferenceSet)
			{
				SceneComponent = Cast<USceneComponent>(
					Binding.Component.GetComponent(const_cast<AActor*>(GetOwner())));
			}
		}
		UPrimitiveComponent* Primitive = Cast<UPrimitiveComponent>(SceneComponent);
		if (!Primitive) { continue; }

		const bool bAlready = Desired.ContainsByPredicate(
			[Primitive](const FDesiredSuppression& Entry) { return Entry.Component.Get() == Primitive; }
		);
		if (bAlready) { continue; }
		FDesiredSuppression& Entry = Desired.AddDefaulted_GetRef();
		Entry.Component = Primitive;
		Entry.Mode = Binding.SuppressedCollisionMode.GetValue();
		Entry.Responses = Binding.SuppressedCollisionResponses;
	}

	const auto ApplySuppression = [](UPrimitiveComponent& Primitive, const FCirrovaSuppressedComponentState& State)
	{
		if (State.bOriginalSimulatePhysics && Primitive.IsSimulatingPhysics())
		{
			Primitive.SetSimulatePhysics(false);
		}
		Primitive.SetCollisionEnabled(State.AppliedCollisionEnabled);
		for (int32 Channel = 0; Channel < static_cast<int32>(ECC_MAX) - 1; ++Channel)
		{
			const ECollisionChannel CollisionChannel = static_cast<ECollisionChannel>(Channel);
			Primitive.SetCollisionResponseToChannel(
				CollisionChannel,
				State.AppliedResponses.GetResponse(CollisionChannel)
			);
		}
	};

	// 清理不再需要或被销毁的组件并恢复。
	for (int32 EntryIndex = SuppressedComponents.Num() - 1; EntryIndex >= 0; --EntryIndex)
	{
		FCirrovaSuppressedComponentState& State = SuppressedComponents[EntryIndex];
		UPrimitiveComponent* Primitive = State.Component.Get();
		if (!Primitive)
		{
			SuppressedComponents.RemoveAtSwap(EntryIndex);
			continue;
		}
		const FDesiredSuppression* Match = Desired.FindByPredicate(
			[Primitive](const FDesiredSuppression& Entry) { return Entry.Component.Get() == Primitive; }
		);
		if (!Match)
		{
			if (State.bSuppressed)
			{
				Primitive->SetCollisionEnabled(State.OriginalCollisionEnabled);
				for (int32 Channel = 0; Channel < static_cast<int32>(ECC_MAX) - 1; ++Channel)
				{
					const ECollisionChannel CollisionChannel = static_cast<ECollisionChannel>(Channel);
					Primitive->SetCollisionResponseToChannel(
						CollisionChannel,
						State.OriginalResponses.GetResponse(CollisionChannel)
					);
				}
				if (State.bOriginalSimulatePhysics && !Primitive->IsSimulatingPhysics())
				{
					Primitive->SetSimulatePhysics(true);
				}
			}
			SuppressedComponents.RemoveAtSwap(EntryIndex);
			continue;
		}
		State.AppliedCollisionEnabled = Match->Mode;
		State.AppliedResponses = Match->Responses;
		if (!State.bSuppressed)
		{
			State.bOriginalSimulatePhysics = Primitive->IsSimulatingPhysics();
			State.OriginalCollisionEnabled = Primitive->GetCollisionEnabled();
			State.OriginalResponses = Primitive->GetCollisionResponseToChannels();
			State.bSuppressed = true;
		}
		ApplySuppression(*Primitive, State);
	}

	for (const FDesiredSuppression& Entry : Desired)
	{
		UPrimitiveComponent* Primitive = Entry.Component.Get();
		if (!Primitive) { continue; }
		const bool bExisting = SuppressedComponents.ContainsByPredicate(
			[Primitive](const FCirrovaSuppressedComponentState& State) { return State.Component.Get() == Primitive; }
		);
		if (bExisting) { continue; }
		FCirrovaSuppressedComponentState State;
		State.Component = Primitive;
		State.bOriginalSimulatePhysics = Primitive->IsSimulatingPhysics();
		State.OriginalCollisionEnabled = Primitive->GetCollisionEnabled();
		State.OriginalResponses = Primitive->GetCollisionResponseToChannels();
		State.AppliedCollisionEnabled = Entry.Mode;
		State.AppliedResponses = Entry.Responses;
		State.bSuppressed = true;
		ApplySuppression(*Primitive, State);
		SuppressedComponents.Add(State);
	}
}

void UCirrovaVehicleComponent::RestoreCollisionSuppression()
{
	for (int32 Index = SuppressedComponents.Num() - 1; Index >= 0; --Index)
	{
		FCirrovaSuppressedComponentState& State = SuppressedComponents[Index];
		if (UPrimitiveComponent* Primitive = State.Component.Get())
		{
			if (State.bSuppressed)
			{
				Primitive->SetCollisionEnabled(State.OriginalCollisionEnabled);
				for (int32 Channel = 0; Channel < static_cast<int32>(ECC_MAX) - 1; ++Channel)
				{
					const ECollisionChannel CollisionChannel = static_cast<ECollisionChannel>(Channel);
					Primitive->SetCollisionResponseToChannel(
						CollisionChannel,
						State.OriginalResponses.GetResponse(CollisionChannel)
					);
				}
				if (State.bOriginalSimulatePhysics && !Primitive->IsSimulatingPhysics())
				{
					Primitive->SetSimulatePhysics(true);
				}
			}
		}
	}
	SuppressedComponents.Reset();
	LastSuppressionCheckFrame = TNumericLimits<uint64>::Max();
}


void UCirrovaVehicleComponent::ReapplySuppressionIfNeeded()
{
	if (SuppressedComponents.IsEmpty()) { return; }
	if (LastSuppressionCheckFrame == GFrameCounter) { return; }
	LastSuppressionCheckFrame = GFrameCounter;

	for (FCirrovaSuppressedComponentState& State : SuppressedComponents)
	{
		UPrimitiveComponent* Primitive = State.Component.Get();
		if (!Primitive)
		{
			continue;
		}
		if (!State.bSuppressed) { continue; }
		const bool bCollisionMatches = Primitive->GetCollisionEnabled() == State.AppliedCollisionEnabled;
		bool bResponseMatches = true;
		for (int32 Channel = 0; Channel < static_cast<int32>(ECC_MAX) - 1; ++Channel)
		{
			const ECollisionChannel CollisionChannel = static_cast<ECollisionChannel>(Channel);
			if (Primitive->GetCollisionResponseToChannel(CollisionChannel)
				!= State.AppliedResponses.GetResponse(CollisionChannel))
			{
				bResponseMatches = false;
				break;
			}
		}
		if (bCollisionMatches && bResponseMatches && !Primitive->IsSimulatingPhysics())
		{
			continue;
		}
		if (Primitive->IsSimulatingPhysics()) { Primitive->SetSimulatePhysics(false); }
		Primitive->SetCollisionEnabled(State.AppliedCollisionEnabled);
		for (int32 Channel = 0; Channel < static_cast<int32>(ECC_MAX) - 1; ++Channel)
		{
			const ECollisionChannel CollisionChannel = static_cast<ECollisionChannel>(Channel);
			Primitive->SetCollisionResponseToChannel(
				CollisionChannel,
				State.AppliedResponses.GetResponse(CollisionChannel)
			);
		}
	}
}

#pragma endregion

#pragma region 插槽与性能

bool UCirrovaVehicleComponent::HasSocket(const FName SocketName) const
{
	if (SocketName.IsNone()) { return false; }
	for (const FCirrovaVehicleSocket& Socket : Sockets)
	{
		if (Socket.SocketName == SocketName) { return true; }
	}
	const USceneComponent* Root = GetOwner() ? GetOwner()->GetRootComponent() : nullptr;
	return Root && Root->DoesSocketExist(SocketName);
}

bool UCirrovaVehicleComponent::GetSocketTransform(
	const FName SocketName,
	FTransform& OutWorld,
	const ERelativeTransformSpace Space
) const
{
	if (SocketName.IsNone()) { return false; }
	const USceneComponent* Root = GetOwner() ? GetOwner()->GetRootComponent() : nullptr;
	if (Space == RTS_ParentBoneSpace) { return false; }
	for (const FCirrovaVehicleSocket& Socket : Sockets)
	{
		if (Socket.SocketName != SocketName) { continue; }
		const FTransform Relative(Socket.RelativeRotation, Socket.RelativeLocation);
		if (Space == RTS_Component)
		{
			OutWorld = Relative;
			return true;
		}
		if (Space == RTS_World)
		{
			const FTransform RootTransform = Root ? Root->GetComponentTransform() : FTransform::Identity;
			OutWorld = Relative * RootTransform;
			return true;
		}
		return false;
	}
	if (Root && Root->DoesSocketExist(SocketName))
	{
		OutWorld = Root->GetSocketTransform(SocketName, Space);
		return true;
	}
	return false;
}

void UCirrovaVehicleComponent::GetSocketNames(TArray<FName>& OutNames) const
{
	OutNames.Reset();
	for (const FCirrovaVehicleSocket& Socket : Sockets)
	{
		if (!Socket.SocketName.IsNone()) { OutNames.AddUnique(Socket.SocketName); }
	}
	const USceneComponent* Root = GetOwner() ? GetOwner()->GetRootComponent() : nullptr;
	if (Root)
	{
		for (const FName& Name : Root->GetAllSocketNames())
		{
			if (!Name.IsNone()) { OutNames.AddUnique(Name); }
		}
	}
}

bool UCirrovaVehicleComponent::GetModuleAnimationState(
	const int64 StableId,
	FCirrovaModuleAnimationState& OutState
) const
{
	if (const FCirrovaModuleAnimationState* State = ModuleAnimationCache.Find(StableId))
	{
		OutState = *State;
		return true;
	}
	return false;
}

void UCirrovaVehicleComponent::GetSkeletalAnimationSnapshot(TArray<FCirrovaBoneAnimation>& Out) const
{
	FScopeLock Lock(&AnimationSnapshotCS);
	Out = SkeletalAnimationSnapshot;
}

void UCirrovaVehicleComponent::RebuildSkeletalAnimationSnapshot()
{
	if (!bAnimateSkeletal || bDisableAnimation || !bPresentationEnabled
		|| CVarCirrovaDisableAnim.GetValueOnGameThread() != 0)
	{
		FScopeLock Lock(&AnimationSnapshotCS);
		SkeletalAnimationSnapshot.Reset();
		return;
	}

	TArray<FCirrovaBoneAnimation> Entries;
	Entries.Reserve(PresentationBindings.Num());
	for (int32 Index = 0; Index < PresentationBindings.Num(); ++Index)
	{
		const FCirrovaPresentationBinding& Binding = PresentationBindings[Index];
		if (Binding.TargetKind != ECirrovaPresentationTargetKind::SkeletalBoneTransform) { continue; }
		if (Binding.BoneName.IsNone()) { continue; }
		if (!PresentationRuntimes.IsValidIndex(Index)) { continue; }
		const FCirrovaPresentationRuntime& Runtime = PresentationRuntimes[Index];
		if (!Runtime.bValid || !Runtime.SceneTarget.IsValid()) { continue; }

		if (!Binding.RuleId.IsNone())
		{
			const FCirrovaEffectivePresentationRule* RuleBinding = nullptr;
			for (const FCirrovaEffectivePresentationRule& Entry : EffectivePresentationRules)
			{
				if (Entry.ModuleStableId == Binding.ModuleStableId && Entry.Rule.RuleId == Binding.RuleId)
				{
					RuleBinding = &Entry;
					break;
				}
			}
			if (!RuleBinding || !RuleBinding->bEnabled) { continue; }
			const FCirrovaPresentationRule& Rule = RuleBinding->Rule;
			const int64 RuleModuleStableId = RuleBinding->ModuleStableId;
			if (Rule.SourceKind == ECirrovaPresentationRuleSourceKind::ModuleAnimation)
			{
				const FCirrovaModuleAnimationState* Anim = ModuleAnimationCache.Find(RuleModuleStableId);
				if (!Anim) { continue; }
				if (Rule.SourceKey == FName(TEXT("Rotation")))
				{
					if (!Anim->bRotate) { continue; }
					FCirrovaBoneAnimation Entry;
					Entry.StableId = RuleModuleStableId;
					Entry.BoneName = Binding.BoneName;
					Entry.bRotate = true;
					Entry.LocalRotation = (Binding.ComponentOffset.GetRotation() * Anim->LocalRotation).GetNormalized();
					Entries.Add(MoveTemp(Entry));
					continue;
				}
				if (Rule.SourceKey == FName(TEXT("Translation")))
				{
					if (!Anim->bTranslate) { continue; }
					FCirrovaBoneAnimation Entry;
					Entry.StableId = RuleModuleStableId;
					Entry.BoneName = Binding.BoneName;
					Entry.bTranslate = true;
					Entry.LocalTranslation = Anim->LocalTranslation
						+ Binding.ComponentOffset.GetTranslation() + Binding.AnimationOffset;
					Entries.Add(MoveTemp(Entry));
					continue;
				}
			}

			float Value = 0.0f;
			if (Rule.SourceKind == ECirrovaPresentationRuleSourceKind::ModuleAnimation)
			{
				const FCirrovaModuleAnimationState* Anim = ModuleAnimationCache.Find(RuleModuleStableId);
				if (!Anim || Rule.SourceKey != FName(TEXT("Scalar"))) { continue; }
				Value = Anim->Scalar;
			}
			else if (Rule.SourceKind == ECirrovaPresentationRuleSourceKind::ModuleOutput)
			{
				FCirrovaModuleOutputValue Output;
				if (!TryGetModuleOutputValue(RuleModuleStableId, Rule.SourceKey, Output)
					|| !Output.bValid || !FMath::IsFinite(Output.Value))
				{
					continue;
				}
				Value = Output.Value;
			}
			else if (Rule.SourceKind == ECirrovaPresentationRuleSourceKind::GameplayValue)
			{
				if (!TryGetGameplayValue(Rule.SourceKey, Value) || !FMath::IsFinite(Value)) { continue; }
			}
			else if (Rule.SourceKind == ECirrovaPresentationRuleSourceKind::Event)
			{
				const FCirrovaGameplayEvent* Event = FindFrameGameplayEvent(Rule.SourceKey);
				if (!Event) { continue; }
				Value = Event->bValid ? (Event->Value != 0.0f ? Event->Value : 1.0f) : 0.0f;
			}
			else
			{
				continue;
			}
			const float Mapped = Value * Rule.Scale + Rule.Offset;
			if (!FMath::IsFinite(Mapped)) { continue; }
			FCirrovaBoneAnimation Entry;
			Entry.StableId = RuleModuleStableId;
			Entry.BoneName = Binding.BoneName;
			if (Rule.Semantic == ECirrovaPresentationSemantic::TranslateAlongAxis)
			{
				FVector Axis = Rule.AxisLocal.GetSafeNormal();
				if (Axis.IsNearlyZero()) { Axis = FVector(0.0f, 1.0f, 0.0f); }
				Entry.bTranslate = true;
				Entry.LocalTranslation = Axis * Mapped
					+ Binding.ComponentOffset.GetTranslation() + Binding.AnimationOffset;
			}
			else if (Rule.Semantic == ECirrovaPresentationSemantic::SpinAroundAxis)
			{
				FVector Axis = Rule.AxisLocal.GetSafeNormal();
				if (Axis.IsNearlyZero()) { Axis = FVector(0.0f, 1.0f, 0.0f); }
				Entry.bRotate = true;
				Entry.LocalRotation = (Binding.ComponentOffset.GetRotation() * FQuat(Axis, Mapped)).GetNormalized();
			}
			else if (Binding.bGameplayValueRotate)
			{
				FVector Axis = Rule.AxisLocal.GetSafeNormal();
				if (Axis.IsNearlyZero()) { Axis = Binding.SpinAxisLocal.GetSafeNormal(); }
				if (Axis.IsNearlyZero()) { Axis = FVector(0.0f, 1.0f, 0.0f); }
				Entry.bRotate = true;
				Entry.LocalRotation = (Binding.ComponentOffset.GetRotation() * FQuat(Axis, Mapped)).GetNormalized();
			}
			else
			{
				FVector Axis = Rule.AxisLocal.GetSafeNormal();
				if (Axis.IsNearlyZero()) { Axis = Binding.GameplayValueAxis.GetSafeNormal(); }
				if (Axis.IsNearlyZero()) { Axis = FVector::UpVector; }
				Entry.bTranslate = true;
				Entry.LocalTranslation = Axis * Mapped
					+ Binding.ComponentOffset.GetTranslation() + Binding.AnimationOffset;
			}
			Entries.Add(MoveTemp(Entry));
			continue;
		}
		if (Binding.Source == ECirrovaPresentationSource::ModuleOutput)
		{
			FCirrovaModuleOutputValue Output;
			if (!TryGetModuleOutputValue(Binding.ModuleStableId, Binding.DataKey, Output)
				|| !Output.bValid || !FMath::IsFinite(Output.Value))
			{
				continue;
			}
			const float Mapped = Output.Value * Binding.ValueScale + Binding.ValueOffset;
			if (!FMath::IsFinite(Mapped)) { continue; }
			FCirrovaBoneAnimation Entry;
			Entry.StableId = Binding.ModuleStableId;
			Entry.BoneName = Binding.BoneName;
			if (Binding.bGameplayValueRotate)
			{
				FVector Axis = Binding.SpinAxisLocal.GetSafeNormal();
				if (Axis.IsNearlyZero()) { Axis = FVector(0.0f, 1.0f, 0.0f); }
				Entry.bRotate = true;
				Entry.LocalRotation = (Binding.ComponentOffset.GetRotation() * FQuat(Axis, Mapped)).GetNormalized();
			}
			else
			{
				FVector Axis = Binding.GameplayValueAxis.GetSafeNormal();
				if (Axis.IsNearlyZero()) { Axis = FVector::UpVector; }
				Entry.bTranslate = true;
				Entry.LocalTranslation = Axis * Mapped
					+ Binding.ComponentOffset.GetTranslation() + Binding.AnimationOffset;
			}
			Entries.Add(MoveTemp(Entry));
			continue;
		}
		if (Binding.Source == ECirrovaPresentationSource::ModuleAnimation)
		{
			const FCirrovaModuleAnimationState* Anim = ModuleAnimationCache.Find(Binding.ModuleStableId);
			if (!Anim) { continue; }
			FCirrovaBoneAnimation Entry;
			Entry.StableId = Binding.ModuleStableId;
			Entry.BoneName = Binding.BoneName;
			Entry.bRotate = Anim->bRotate;
			Entry.bTranslate = Anim->bTranslate;
			Entry.LocalRotation = Entry.bRotate
				? (Binding.ComponentOffset.GetRotation() * Anim->LocalRotation).GetNormalized()
				: FQuat::Identity;
			Entry.LocalTranslation = (Entry.bTranslate
				? Anim->LocalTranslation + Binding.ComponentOffset.GetTranslation()
				: FVector::ZeroVector) + Binding.AnimationOffset;
			Entries.Add(MoveTemp(Entry));
			continue;
		}

		if (!CirrovaPresentation::IsWheelRoleSource(Binding.Source)) { continue; }
		FCirrovaRoleHandle Handle;
		if (ResolveWheelRole(Binding.RoleName, Handle) != ECirrovaRoleQueryResult::HandleResolved)
		{
			continue;
		}
		const int32 Slot = FindWheelIndexByStableId(Handle.ProviderStableId);
		if (Slot == INDEX_NONE || Slot != Handle.WheelSlot) { continue; }
		if (!InterpolatedWheels.IsValidIndex(Slot)) { continue; }
		const FCirrovaInterpolatedWheelState& Wheel = InterpolatedWheels[Slot];

		FCirrovaBoneAnimation Entry;
		Entry.StableId = WheelStableIds.IsValidIndex(Slot) ? WheelStableIds[Slot] : Slot;
		Entry.BoneName = Binding.BoneName;
		Entry.bRotate = Binding.bAnimateSteer || Binding.bAnimateSpin;
		Entry.bTranslate = Binding.bAnimateTravel;
		if (Entry.bRotate)
		{
			const FVector SteerAxis = Binding.SteerAxisLocal.IsNearlyZero()
				? FVector(0.0f, 0.0f, 1.0f)
				: Binding.SteerAxisLocal.GetSafeNormal();
			FVector SpinAxis = FVector(0.0f, 1.0f, 0.0f);
			if (Binding.bUseCustomSpinAxis && !Binding.SpinAxisLocal.IsNearlyZero())
			{
				SpinAxis = Binding.SpinAxisLocal.GetSafeNormal();
			}
			const bool bReverse = Wheel.bReverseDirection != Binding.bReverseSpin;
			const float SpinAngle = Wheel.WheelAngleRad * (bReverse ? -1.0f : 1.0f);
			FQuat LocalRotation = FQuat::Identity;
			if (Binding.bAnimateSteer)
			{
				LocalRotation = LocalRotation * FQuat(
					SteerAxis,
					FMath::DegreesToRadians(Wheel.SteeringAngleDegrees)
				);
			}
			if (Binding.bAnimateSpin)
			{
				LocalRotation = LocalRotation * FQuat(SpinAxis, SpinAngle);
			}
			LocalRotation.Normalize();
			Entry.LocalRotation = LocalRotation;
		}
		if (Entry.bTranslate)
		{
			FVector Axis = Wheel.SuspensionAxis.GetSafeNormal();
			if (Axis.IsNearlyZero()) { Axis = FVector::UpVector; }
			const float DeltaLengthM = Wheel.SuspensionLength - Wheel.RestLength;
			Entry.LocalTranslation = Axis * (-DeltaLengthM * 100.0f) + Binding.AnimationOffset;
		}
		Entries.Add(MoveTemp(Entry));
	}

	FScopeLock Lock(&AnimationSnapshotCS);
	SkeletalAnimationSnapshot = MoveTemp(Entries);
}

void UCirrovaVehicleComponent::ResetPerformanceMeasure()
{
	PerformanceMeasure.Reset();
}

FCirrovaVehicleRuntimeStats UCirrovaVehicleComponent::GetRuntimeStats() const
{
	FCirrovaVehicleRuntimeStats Out = GtRuntimeStats;
	CollectGameplayRuntimeStats(Out);
	if (NetworkBridge.IsValid())
	{
		Out.NetworkInputFullBytes = NetworkBridge->NetworkInputFullBytes.load(std::memory_order_relaxed);
		Out.NetworkInputDeltaBytes = NetworkBridge->NetworkInputDeltaBytes.load(std::memory_order_relaxed);
		Out.NetworkStateFullBytes = NetworkBridge->NetworkStateFullBytes.load(std::memory_order_relaxed);
		Out.NetworkStateDeltaBytes = NetworkBridge->NetworkStateDeltaBytes.load(std::memory_order_relaxed);
		Out.LastModuleCommandCount = NetworkBridge->ModuleCommandLast.load(std::memory_order_relaxed);
		Out.PeakModuleCommandCount = NetworkBridge->ModuleCommandPeak.load(std::memory_order_relaxed);
		Out.ModuleCommandSamples = NetworkBridge->ModuleCommandSamples.load(std::memory_order_relaxed);
	}
	Out.AppliedModuleRevision = AppliedModuleRevision;
	Out.ConfirmedModuleRevision = PlanRevisionHistory.IsValid()
		? static_cast<int64>(PlanRevisionHistory->GetConfirmedRevision()) : 0;
	Out.RetainedRevisionLayouts = PlanRevisionHistory.IsValid() ? PlanRevisionHistory->Num() : 0;
	Out.StaleOutputFrameCount = StaleOutputFrameCount;
	return Out;
}

void UCirrovaVehicleComponent::ResetRuntimeStats()
{
	if (!IsInGameThread()) { return; }
	GtRuntimeStats.Reset();
	ResetGameplayRuntimeStats();
	if (NetworkBridge.IsValid())
	{
		NetworkBridge->NetworkInputFullBytes.store(0, std::memory_order_relaxed);
		NetworkBridge->NetworkInputDeltaBytes.store(0, std::memory_order_relaxed);
		NetworkBridge->NetworkStateFullBytes.store(0, std::memory_order_relaxed);
		NetworkBridge->NetworkStateDeltaBytes.store(0, std::memory_order_relaxed);
		NetworkBridge->ModuleCommandLast.store(0, std::memory_order_relaxed);
		NetworkBridge->ModuleCommandPeak.store(0, std::memory_order_relaxed);
		NetworkBridge->ModuleCommandSamples.store(0, std::memory_order_relaxed);
	}
	StaleOutputFrameCount = 0;
}

void UCirrovaVehicleComponent::AddActorToIgnore(AActor* Actor)
{
	if (!Actor || Actor == GetOwner()) { return; }
	const bool bExists = ActorsToIgnore.ContainsByPredicate(
		[Actor](const TObjectPtr<AActor>& Entry) { return Entry.Get() == Actor; }
	);
	if (!bExists) { ActorsToIgnore.Add(Actor); }
}

void UCirrovaVehicleComponent::RemoveActorFromIgnore(AActor* Actor)
{
	if (!Actor || Actor == GetOwner()) { return; }
	ActorsToIgnore.RemoveAll(
		[Actor](const TObjectPtr<AActor>& Entry) { return Entry.Get() == Actor; }
	);
}

#pragma endregion
