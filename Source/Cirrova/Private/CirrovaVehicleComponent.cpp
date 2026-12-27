#include "CirrovaVehicleComponent.h"

#include "CirrovaLog.h"
#include "CirrovaContainerUnits.h"
#include "CirrovaModuleAssembly.h"
#include "CirrovaSchedulerSubsystem.h"
#include "CirrovaVehicleRuntime.h"
#include "Containers/StringConv.h"
#include "CollisionQueryParams.h"
#include "CollisionShape.h"
#include "DrawDebugHelpers.h"
#include "HAL/IConsoleManager.h"
#include "PBDRigidsSolver.h"
#include "Chaos/ChaosScene.h"
#include "Chaos/Framework/PhysicsSolverBase.h"
#include "Chaos/PBDRigidsEvolution.h"
#include "Chaos/PBDSuspensionConstraintData.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/OverlapResult.h"
#include "Engine/World.h"
#include "CirrovaInputProducer.h"
#include "GameFramework/Actor.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/WorldSettings.h"
#include "Components/SceneComponent.h"
#include "Physics/GenericPhysicsInterface.h"
#include "PhysicsEngine/ClusterUnionComponent.h"
#include "PhysicsProxy/ClusterUnionPhysicsProxy.h"
#include "Runtime/Experimental/Chaos/Private/Chaos/PhysicsObjectInternal.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicsEngine/PhysicsObjectExternalInterface.h"
// FPhysicsActorHandle 的具体类型，供到 IPhysicsProxyBase* 的派生到基类转换。
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

namespace
{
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

	// P0 验证：为无头测试强制周期输出遥测。
	static TAutoConsoleVariable<int32> CVarCirrovaLogTelemetry(
		TEXT("Cirrova.LogTelemetry"),
		0,
		TEXT("1 = 周期输出载具遥测（P0 验证）。"),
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

	/** 在游戏线程收集车轮射线扫掠盒内的宽相候选（含忽略 Actor、响应过滤与时间膨胀扩张）。 */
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

	void GatherWheelCandidates(
		const UWorld* World,
		const UPrimitiveComponent* Chassis,
		const AActor* Owner,
		const TArray<TObjectPtr<AActor>>& IgnoredActors,
		const ECollisionChannel TraceChannel,
		const TArray<FCirrovaWheelState>& WheelStates,
		const TArray<FVector>& WheelMountLocations,
		const float ExtraExpansionCm,
		TArray<Chaos::FConstPhysicsObjectHandle>& OutObjects,
		TArray<Chaos::FConstPhysicsObjectHandle>& OutUnsupportedObjects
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

		TSet<Chaos::FConstPhysicsObjectHandle> Seen;
		Seen.Reserve(Overlaps.Num());
		for (const FOverlapResult& Overlap : Overlaps)
		{
			if (!Overlap.bBlockingHit || !Overlap.PhysicsObject) { continue; }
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
			if (Seen.Contains(Overlap.PhysicsObject)) { continue; }
			Seen.Add(Overlap.PhysicsObject);
			OutObjects.Add(Overlap.PhysicsObject);
			if (IsClusterUnionOwnedComponent(OverlapComponent))
			{
				OutUnsupportedObjects.Add(Overlap.PhysicsObject);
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
	FName ControlEngineEnabledName() { static const FName Name(TEXT("EngineEnabled")); return Name; }

	// 与控制图 IsNameText 规则一致：拒绝 None、空串、超长、控制字符与纯空白名称。
	bool IsControlSensorName(const FName Name)
	{
		if (Name.IsNone()) { return false; }
		const FString Text = Name.ToString();
		if (Text.IsEmpty() || Text.Len() > CirrovaControlGraph::MaxNameChars
			|| Text.Equals(TEXT("None"), ESearchCase::IgnoreCase))
		{
			return false;
		}
		bool bHasVisibleChar = false;
		for (int32 Index = 0; Index < Text.Len(); ++Index)
		{
			const TCHAR Ch = Text[Index];
			if (Ch < TEXT(' ') || Ch == 0x7f) { return false; }
			bHasVisibleChar |= !FChar::IsWhitespace(Ch);
		}
		return bHasVisibleChar;
	}
}

UCirrovaVehicleComponent::UCirrovaVehicleComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;

	// 默认四轮布局：前两轮可转向，X 前 Y 右，单位 cm。
	WheelConfigs.SetNum(4);
	WheelConfigs[0].MountLocation = FVector(140.0f, -80.0f, 0.0f);
	WheelConfigs[0].bSteerable = true;
	WheelConfigs[1].MountLocation = FVector(140.0f, 80.0f, 0.0f);
	WheelConfigs[1].bSteerable = true;
	WheelConfigs[2].MountLocation = FVector(-140.0f, -80.0f, 0.0f);
	WheelConfigs[3].MountLocation = FVector(-140.0f, 80.0f, 0.0f);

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

	if (WheelEnabled.Num() != WheelConfigs.Num())
	{
		WheelEnabled.Init(true, WheelConfigs.Num());
	}

	if (bOverrideBodyDamping)
	{
		Root->SetLinearDamping(FMath::IsFinite(BodyLinearDamping) ? FMath::Max(BodyLinearDamping, 0.0f) : 0.0f);
		Root->SetAngularDamping(FMath::IsFinite(BodyAngularDamping) ? FMath::Max(BodyAngularDamping, 0.0f) : 0.0f);
	}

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
		Interp.AxisType = Wheel.AxisType;
		Interp.bReverseDirection = Wheel.bReverseDirection;
		Interp.SuspensionAxis = Wheel.SuspensionAxis;
	}

	ModuleAssembly = MoveTemp(CandidateAssembly);
	PendingWheelCarryStates.Reset();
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
	if (!Scheduler->RegisterVehicle(this, MoveTemp(Runtime)))
	{
		ModuleAssembly.Reset();
		WheelStates.Reset();
		InterpolatedWheels.Reset();
		WheelStableIds.Reset();
		WheelMountLocations.Reset();
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：注册到调度器失败，将在后续帧重试。"));
		return;
	}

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

	// 网络数据历史绑定：桥与网络组件就绪时创建（已创建则复用）。
	if (NetworkPhysicsComponent && NetworkBridge.IsValid()
		&& !bNetworkDataHistoryCreated && ResolveEngineNetworkPredictionEnabled())
	{
		NetworkPhysicsComponent->CreateDataHistory<FCirrovaNetworkPhysicsTraits>(this);
		bNetworkDataHistoryCreated = true;
		bNetworkPhysicsPredictionActive = true;
		UpdateLocalControlRelay();
	}

	ApplyVisualBindings();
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

	RestoreCollisionSuppression();
	VisualBindingRuntimes.Reset();
	SuppressedComponents.Reset();
	ModuleAssembly.Reset();
	WheelRecycleStates.Reset();
	WheelRecycleOrder.Reset();
	PendingWheelCarryStates.Reset();

	WheelStates.Reset();
	InterpolatedWheels.Reset();
	WheelStableIds.Reset();
	ActiveWheelConfigIndices.Reset();
	WheelMountLocations.Reset();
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
		WheelConfigs.Num()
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

	const float WheelCount = static_cast<float>(FMath::Max(WheelConfigs.Num(), 1));
	const float StaticLoadPerWheel = ChassisMass * 9.8f / WheelCount;
	const float QuarterMass = ChassisMass / WheelCount;
	for (int32 Index = 0; Index < WheelConfigs.Num(); ++Index)
	{
		const FCirrovaWheelConfig& Config = WheelConfigs[Index];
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

	ChassisPrimitive = Cast<UPrimitiveComponent>(GetOwner() ? GetOwner()->GetRootComponent() : nullptr);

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
	bEndedPlay = true;
	TeardownPhysics(true);
	ShutdownNetworkPhysics(true);
	ModuleAssembly.Reset();
	ControlGraph.Reset();
	AcceptedControlGraph = FCirrovaControlGraphDocument();
	bHasAcceptedControlGraph = false;
	LastControlGraphError.Reset();
	ControlSensors.Reset();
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
		const Chaos::FPhysicsObject* RootObject = ClusterUnion->GetPhysicsObjectById(0);
		return RootObject ? const_cast<Chaos::FPhysicsObject*>(RootObject)->PhysicsProxy() : nullptr;
	}
	if (const FBodyInstance* BodyInstance = Chassis->GetBodyInstance())
	{
		return BodyInstance->GetPhysicsActor();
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

	if (!bPhysicsStateActive && !bEndedPlay && bBeginPlayCalled && !bInitializationFailed)
	{
		TryInitializePhysics();
	}
	if (bPhysicsStateActive && !bEndedPlay)
	{
		// 根物理对象身份变化（如 Cluster Union 根重建）时重绑悬挂/轮胎约束。
		IPhysicsProxyBase* CurrentProxy = ResolveActiveRootProxy();
		if (CurrentProxy && ActiveRootProxy && CurrentProxy != ActiveRootProxy)
		{
			UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：物理根对象身份变化，重建载具物理状态并重绑约束。"));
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

	// P0 验证：周期输出遥测，无需手动按快照键。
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

bool UCirrovaVehicleComponent::TrySetModules(
	const TArray<FCirrovaModuleConfig>& NewModules,
	FString& OutError
)
{
	if (!CanSubmitModuleEdit(OutError) || !ModuleAssembly->Submit(NewModules, false, OutError)) { return false; }
	Modules = NewModules;
	AcceptedModuleGraph.Reset();
	if (ModuleAssembly && ModuleAssembly->GetPlan()) { PlanRevisionBase = ModuleAssembly->GetPlan()->Revision; }
	return true;
}

bool UCirrovaVehicleComponent::TrySetModuleGraph(const FCirrovaModuleGraphDocument& Document, FString& OutError)
{
	if (!CanSubmitModuleEdit(OutError) || !ModuleAssembly->Submit(Document, false, OutError)) { return false; }
	AcceptedModuleGraph = Document;
	Modules.Reset();
	if (ModuleAssembly && ModuleAssembly->GetPlan()) { PlanRevisionBase = ModuleAssembly->GetPlan()->Revision; }
	return true;
}

bool UCirrovaVehicleComponent::TryLoadModuleGraphJson(const FString& Json, FString& OutError)
{
	if (!CanSubmitModuleEdit(OutError)) { return false; }
	FCirrovaModuleGraphDocument Document;
	return FCirrovaModuleGraphDocument::FromJson(Json, Document, OutError) && TrySetModuleGraph(Document, OutError);
}

bool UCirrovaVehicleComponent::TrySaveModuleGraphJson(FString& OutJson, FString& OutError) const
{
	if (!IsInGameThread() || !AcceptedModuleGraph.IsSet())
	{
		OutError = TEXT("只能在游戏线程保存最近接受的显式模块图；不能从旧模块列表推断稳定接线。");
		return false;
	}
	return AcceptedModuleGraph->ToJson(OutJson, OutError);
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

bool UCirrovaVehicleComponent::TrySetControlGraph(
	const FCirrovaControlGraphDocument& Document,
	FString& OutError
)
{
	if (!IsInGameThread())
	{
		LastControlGraphError = TEXT("只能在游戏线程提交控制图。");
		OutError = LastControlGraphError;
		return false;
	}

	TUniquePtr<FCirrovaControlGraph> NewGraph = MakeUnique<FCirrovaControlGraph>();
	FString CompileError;
	if (!NewGraph->Compile(Document, CompileError))
	{
		// 编译失败保留上一份已接受文档、运行图（含状态与输出）。
		LastControlGraphError = CompileError;
		OutError = CompileError;
		return false;
	}

	if (ControlGraph.IsValid()) { NewGraph->MigrateStateFrom(*ControlGraph); }
	ControlGraph = MoveTemp(NewGraph);
	AcceptedControlGraph = Document;
	bHasAcceptedControlGraph = true;
	LastControlGraphError.Reset();
	OutError.Reset();
	return true;
}

bool UCirrovaVehicleComponent::TryLoadControlGraphJson(const FString& Json, FString& OutError)
{
	if (!IsInGameThread())
	{
		LastControlGraphError = TEXT("只能在游戏线程加载控制图。");
		OutError = LastControlGraphError;
		return false;
	}

	FCirrovaControlGraphDocument Document;
	if (!FCirrovaControlGraphDocument::FromJson(Json, Document, OutError))
	{
		LastControlGraphError = OutError;
		return false;
	}
	return TrySetControlGraph(Document, OutError);
}

bool UCirrovaVehicleComponent::TrySaveControlGraphJson(FString& OutJson, FString& OutError) const
{
	if (!IsInGameThread())
	{
		OutError = TEXT("只能在游戏线程保存控制图。");
		return false;
	}
	if (!bHasAcceptedControlGraph)
	{
		OutError = TEXT("没有已接受的控制图。");
		return false;
	}
	return AcceptedControlGraph.ToJson(OutJson, OutError);
}

void UCirrovaVehicleComponent::ClearControlGraph()
{
	if (!IsInGameThread()) { return; }

	// 已映射的通道恢复为低电平，避免移除后残留触发。
	if (ControlGraph.IsValid())
	{
		ControlGraph->ForEachOutput([this](FName Channel, float)
		{
			if (ModuleAssembly) { ModuleAssembly->SetTriggerLevel(Channel, 0.0f); }
		});
	}

	ControlGraph.Reset();
	AcceptedControlGraph = FCirrovaControlGraphDocument();
	bHasAcceptedControlGraph = false;
	LastControlGraphError.Reset();
}

bool UCirrovaVehicleComponent::HasControlGraph() const
{
	return IsInGameThread() && bHasAcceptedControlGraph && ControlGraph.IsValid();
}

FString UCirrovaVehicleComponent::GetLastControlGraphError() const
{
	return IsInGameThread() ? LastControlGraphError : FString();
}

bool UCirrovaVehicleComponent::GetControlOutput(const int64 OutputStableId, float& OutValue) const
{
	if (!IsInGameThread() || !ControlGraph.IsValid()) { return false; }
	return ControlGraph->GetOutput(OutputStableId, OutValue);
}

bool UCirrovaVehicleComponent::SetControlSensor(const FName Name, const float Value)
{
	if (!IsInGameThread())
	{
		LastControlGraphError = TEXT("只能在游戏线程写入控制传感器。");
		return false;
	}
	if (!IsControlSensorName(Name))
	{
		LastControlGraphError = TEXT("控制传感器名称非法。");
		return false;
	}
	if (!FMath::IsFinite(Value))
	{
		LastControlGraphError = FString::Printf(TEXT("控制传感器 '%s' 的值非有限。"), *Name.ToString());
		return false;
	}
	ControlSensors.Add(Name, Value);
	return true;
}

bool UCirrovaVehicleComponent::ClearControlSensor(const FName Name)
{
	if (!IsInGameThread() || !IsControlSensorName(Name)) { return false; }
	return ControlSensors.Remove(Name) > 0;
}

void UCirrovaVehicleComponent::ClearControlSensors()
{
	if (!IsInGameThread()) { return; }
	ControlSensors.Reset();
}

float UCirrovaVehicleComponent::GetEngineRPM() const { return EngineOmega * 60.0f / static_cast<float>(2.0 * PI); }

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
		&& Chaos::FPhysicsSolverBase::IsNetworkPhysicsPredictionEnabled();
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
	if (InSnapshot.bHasChassisPose
		&& (InSnapshot.ChassisLocationCm.ContainsNaN()
			|| InSnapshot.ChassisRotation.ContainsNaN()
			|| InSnapshot.LinearVelocityCmPerSec.ContainsNaN()
			|| InSnapshot.AngularVelocityRadPerSec.ContainsNaN()))
	{
		return Fail(TEXT("快照底盘位姿包含非有限值。"));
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
	SetControlEnabled(ControlEngineEnabledName(), bEnabled);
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

	return FString::Printf(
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
		// 控制图在 GT 求值：输出模拟值写入模块触发通道与命名模拟通道。
		if (ControlGraph.IsValid())
		{
			FCirrovaControlInputs Inputs;
			Inputs.Throttle = FMath::IsFinite(Frame.Throttle) ? FMath::Clamp(Frame.Throttle, 0.0f, 1.0f) : 0.0f;
			Inputs.Steer = FMath::IsFinite(Frame.Steering) ? FMath::Clamp(Frame.Steering, -1.0f, 1.0f) : 0.0f;
			Inputs.Brake = FMath::IsFinite(Frame.Brake) ? FMath::Clamp(Frame.Brake, 0.0f, 1.0f) : 0.0f;
			Inputs.Handbrake = FMath::IsFinite(Frame.Handbrake) ? FMath::Clamp(Frame.Handbrake, 0.0f, 1.0f) : 0.0f;
			Inputs.Gear = static_cast<float>(Frame.Gear);
			Inputs.EngineRPM = GetEngineRPM();
			Inputs.Speed = ChassisPrimitive.IsValid()
				? static_cast<float>(ChassisPrimitive->GetPhysicsLinearVelocity().Size() * 0.01)
				: 0.0f;
			Inputs.Grounded = IsGrounded() ? 1.0f : 0.0f;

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
			const float WheelSpeed = SurfaceSpeedCount > 0
				? SurfaceSpeedSum / static_cast<float>(SurfaceSpeedCount)
				: 0.0f;
			Inputs.WheelSpeed = FMath::IsFinite(WheelSpeed) ? WheelSpeed : 0.0f;
			Inputs.SlipRatio = FMath::IsFinite(MaxAbsSlipRatio) ? MaxAbsSlipRatio : 0.0f;
			Inputs.SlipAngle = FMath::IsFinite(MaxAbsSlipAngle) ? MaxAbsSlipAngle : 0.0f;
			Inputs.Sensors = &ControlSensors;

			ControlGraph->Evaluate(DeltaTime, Inputs);

			bool bAnyHigh = false;
			ControlGraph->ForEachOutput([&](FName Channel, float Value)
			{
				if (!FMath::IsFinite(Value)) { Value = 0.0f; }
				const float Level = FMath::Clamp(Value, 0.0f, 1.0f);
				bAnyHigh |= Level > 0.5f;
				if (ModuleAssembly) { ModuleAssembly->SetTriggerLevel(Channel, Level); }
				if (Channel == CirrovaInput::Throttle()) { Frame.Throttle = Level; }
				else if (Channel == CirrovaInput::Steering()) { Frame.Steering = FMath::Clamp(Value, -1.0f, 1.0f); }
				else if (Channel == CirrovaInput::Brake()) { Frame.Brake = Level; }
				else if (Channel == CirrovaInput::Handbrake()) { Frame.Handbrake = Level; }
				else if (Channel == CirrovaInput::Clutch()) { Frame.Clutch = Level; }
				else if (Channel == CirrovaInput::Boost()) { Frame.Boost = Level; }
				else if (Channel == CirrovaInput::Pitch()) { Frame.Pitch = FMath::Clamp(Value, -1.0f, 1.0f); }
				else if (Channel == CirrovaInput::Roll()) { Frame.Roll = FMath::Clamp(Value, -1.0f, 1.0f); }
				else if (Channel == CirrovaInput::Yaw()) { Frame.Yaw = FMath::Clamp(Value, -1.0f, 1.0f); }
				else if (Channel == CirrovaInput::Gear()) { Frame.Gear = FMath::RoundToInt(Value); }
				else if (Channel == CirrovaInput::Reverse()) { Frame.bReverseRequest = Level > 0.5f; }
				else if (Channel == CirrovaInput::ChangeUp()) { Frame.bChangeUpPressed = Level > 0.5f; }
				else if (Channel == CirrovaInput::ChangeDown()) { Frame.bChangeDownPressed = Level > 0.5f; }
				else if (Channel == CirrovaInput::TransmissionNeutral()) { Frame.bNeutralReset = Level > 0.5f; }
				else if (Channel == CirrovaInput::EngineEnabled()) { Frame.bEngineEnabled = Level > 0.5f; }
				Frame.Channels.Add(Channel, FCirrovaChannelValue::MakeFloat(Value));
			});
			if (bAnyHigh && ChassisPrimitive.IsValid()) { ChassisPrimitive->WakeRigidBody(); }
		}

		// 2) 控制闸门：被禁用的通道以类型中性值覆盖。
		ApplyControlGates(Frame);
		// 3) 量化：控制值量化为离散级（显示/逻辑读 GT 值不受影响）。
		ApplyQuantization(Frame);
		// 4) 手动挡逐挡请求：按确认结果注入一次性升/降挡脉冲。
		ServiceGearRequest(Frame, DeltaTime);
	}

	// 录制最终控制帧（已闸门/平滑/量化）。
	if (bRecordingInput && !PlaybackInputProducer)
	{
		FCirrovaControlFrame RecordedFrame = Frame;
		RecordedFrame.bFinalFrame = true;
		RecordedFrames.Add(MoveTemp(RecordedFrame));
	}

	// 4) 组装异步输入快照。
	Out.Throttle = Frame.Throttle;
	Out.Steering = Frame.Steering;
	Out.Brake = Frame.Brake;
	Out.Handbrake = Frame.Handbrake;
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
	const int32 CurrentInputTimestamp = InputTimestampCounter++;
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
	Out.GravityMps2 = World
		? FVector(0.0f, 0.0f, World->GetGravityZ() * 0.01f)
		: FVector(0.0f, 0.0f, -9.8f);
	if (!FMath::IsFinite(Out.GravityMps2.Z)) { Out.GravityMps2 = FVector(0.0f, 0.0f, -9.8f); }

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

	// 模块计划与触发电平快照。
	if (ModuleAssembly) { ModuleAssembly->Snapshot(Out); }

	// 物理根代理（外部覆盖优先；Cluster Union 根使用其物理代理）。
	const UPrimitiveComponent* Chassis = ChassisPrimitive.Get();
	if (!Chassis) { return; }
	if (PhysicsProxyOverride)
	{
		Out.Proxy = PhysicsProxyOverride;
	}
	else if (const UClusterUnionComponent* ClusterUnion = Cast<UClusterUnionComponent>(Chassis))
	{
		const Chaos::FPhysicsObject* RootObject = ClusterUnion->GetPhysicsObjectById(0);
		Out.Proxy = RootObject ? const_cast<Chaos::FPhysicsObject*>(RootObject)->PhysicsProxy() : nullptr;
	}
	else if (const FBodyInstance* BodyInstance = Chassis->GetBodyInstance())
	{
		Out.Proxy = BodyInstance->GetPhysicsActor();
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
	if (!bUseNativeSuspension) { return; }

	// 物理根代理：外部覆盖 > Cluster Union 物理代理 > 单粒子根。
	IPhysicsProxyBase* Proxy = PhysicsProxyOverride;
	Chaos::FPhysicsObjectHandle PhysicsObject = nullptr;
	FVector ChassisCenter = FVector::ZeroVector;
	const UPrimitiveComponent* Chassis = ChassisPrimitive.Get();
	if (!Proxy && Chassis)
	{
		if (const UClusterUnionComponent* ClusterUnion = Cast<UClusterUnionComponent>(Chassis))
		{
			Chaos::FPhysicsObject* RootObject = ClusterUnion->GetPhysicsObjectById(0);
			PhysicsObject = RootObject;
			Proxy = RootObject ? RootObject->PhysicsProxy() : nullptr;
		}
		else if (const FBodyInstance* BodyInstance = Chassis->GetBodyInstance())
		{
			Proxy = BodyInstance->GetPhysicsActor();
		}
		ChassisCenter = Chassis->GetComponentLocation();
	}
	if (!Proxy)
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：无法解析底盘物理代理，悬挂回退为弹簧力施加。"));
		return;
	}

	if (!PhysicsObject)
	{
		if (Proxy->GetType() == EPhysicsProxyType::SingleParticleProxy)
		{
			auto* ParticleProxy = static_cast<Chaos::FSingleParticlePhysicsProxy*>(Proxy);
			PhysicsObject = ParticleProxy->GetPhysicsObject();
		}
		else if (Proxy->GetType() == EPhysicsProxyType::ClusterUnionProxy)
		{
			auto* ClusterProxy = static_cast<Chaos::FClusterUnionPhysicsProxy*>(Proxy);
			PhysicsObject = ClusterProxy->GetPhysicsObjectHandle();
		}
	}
	if (!PhysicsObject)
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：物理对象不可用（代理类型 %d），悬挂回退为弹簧力施加。"), static_cast<int32>(Proxy->GetType()));
		return;
	}

	Chaos::FPhysicsSolver* Solver = Proxy->GetSolver<Chaos::FPhysicsSolver>();
	if (!Solver)
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：求解器不可用，悬挂回退为弹簧力施加。"));
		return;
	}

	float SolverDeltaTime = static_cast<float>(Solver->GetAsyncDeltaTime());
	if (SolverDeltaTime <= KINDA_SMALL_NUMBER) { SolverDeltaTime = 1.0f / 60.0f; }
	SolverDeltaTime = FMath::Clamp(SolverDeltaTime, 1.0f / 1000.0f, 0.1f);

	FChaosScene* Scene = FPhysicsObjectExternalInterface::GetScene(PhysicsObject);
	if (!Scene)
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：无法获取物理场景，悬挂回退为弹簧力施加。"));
		return;
	}

	FLockedWritePhysicsObjectExternalInterface Interface = FPhysicsObjectExternalInterface::LockWrite(Scene);
	if (!Interface->GetParticle(PhysicsObject))
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：物理对象未就绪（或暂不可写），悬挂回退为弹簧力施加。"));
		return;
	}

	int32 NativeCount = 0;
	for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
	{
		FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
		if (Wheel.RestLength <= Wheel.MinLength)
		{
			UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：车轮 %d 的自由长度不大于行程下限，悬挂回退为弹簧力施加。"), Index);
			continue;
		}

		const FVector Axis = Wheel.SuspensionAxis.IsNearlyZero() ? FVector::UpVector : Wheel.SuspensionAxis;
		const FVector WheelRestLocation = Wheel.MountLocation - Axis * (Wheel.RestLength * 100.0f);

		const FPhysicsConstraintHandle Handle = FPhysicsInterface::CreateSuspension(PhysicsObject, WheelRestLocation);
		if (!Handle.IsValid())
		{
			UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：车轮 %d 悬挂约束创建失败，回退为弹簧力施加。"), Index);
			continue;
		}

		Wheel.SuspensionConstraintHandle = Handle;
		auto* Constraint = static_cast<Chaos::FSuspensionConstraint*>(Handle.Constraint);
		if (!Constraint)
		{
			UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：车轮 %d 悬挂约束类型无效，回退为弹簧力施加。"), Index);
			continue;
		}

		Constraint->SetHardstopStiffness(1.0f);
		Constraint->SetHardstopVelocityCompensation(1.0f);
		Constraint->SetSpringPreload(0.0f);
		auto* Evolution = Solver->GetEvolution();
		const int32 PositionIterations = Evolution ? FMath::Max(Evolution->GetNumPositionIterations(), 1) : 4;
		const float IterationScale = 1.0f / static_cast<float>(PositionIterations);
		Constraint->SetSpringStiffness(EvaluateSuspensionStiffness(Wheel, Wheel.Compression) * IterationScale);
		Constraint->SetSpringDamping(FMath::Max(SelectSuspensionDamping(Wheel, 0.0f), 0.0f) * SolverDeltaTime * IterationScale);
		const float CompressionTravel = FMath::Max(Wheel.RestLength - Wheel.MinLength, 0.0f) * 100.0f;
		Constraint->SetMinLength(-CompressionTravel);
		Constraint->SetMaxLength(0.0f);
		Constraint->SetAxis(Chaos::FVec3(Axis.X, Axis.Y, Axis.Z));

		Wheel.SuspensionConstraint = Constraint;
		Wheel.bUseSuspensionConstraint = true;
		++NativeCount;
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
		Target.SteeringTargetAngleDegrees = Source.SteeringTargetAngleDegrees;
		Target.bSuspensionBottomedOut = Source.bSuspensionBottomedOut;
		Target.bWheelSlip = Source.bWheelSlip;
		Target.TCSModulation = Source.TCSModulation;
		Target.bAutoHandbrakeActive = Source.bAutoHandbrakeActive;
		Target.bHandbrakeApplied = Source.bHandbrakeApplied;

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
		&& WheelConfigs.IsValidIndex(ActiveWheelConfigIndices[Index]))
	{
		const FCirrovaWheelConfig& Config = WheelConfigs[ActiveWheelConfigIndices[Index]];
		Out.Radius = Config.Radius * 0.01f;
		Out.MaxLength = Config.SuspensionMaxLength;
		Out.RestLength = Config.SuspensionRestLength;
		Out.MinLength = Config.SuspensionMinLength;
		Out.AxisType = Config.Slot.AxisType;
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
	const bool bFirstConfirmation = LastConfirmedRevision == 0;
	LastConfirmedRevision = AppliedModuleRevision;

	TArray<TPair<FName, int64>> NewModules;
	if (ModuleAssembly && ModuleAssembly->GetPlan())
	{
		for (const FCirrovaBoundEffector& Effector : ModuleAssembly->GetPlan()->Effectors)
		{
			NewModules.Add(TPair<FName, int64>(Effector.TypeId, Effector.StableId));
		}
	}

	if (bFirstConfirmation)
	{
		// 初始计划作为基线：不广播模块新增，仅广播修订确认。
		LastConfirmedModules = MoveTemp(NewModules);
	}
	else
	{
		for (int32 OldIndex = 0; OldIndex < LastConfirmedModules.Num(); ++OldIndex)
		{
			const TPair<FName, int64>& OldModule = LastConfirmedModules[OldIndex];
			const bool bStillPresent = NewModules.ContainsByPredicate(
				[&OldModule](const TPair<FName, int64>& Entry)
				{
					return Entry.Value == OldModule.Value && Entry.Key == OldModule.Key;
				}
			);
			if (!bStillPresent)
			{
				OnModuleRemovedEvent.Broadcast(OldModule.Key, OldModule.Value, OldIndex);
				OnModuleRemovedNative.Broadcast(OldModule.Key, OldModule.Value, OldIndex);
			}
		}
		for (int32 NewIndex = 0; NewIndex < NewModules.Num(); ++NewIndex)
		{
			const TPair<FName, int64>& NewModule = NewModules[NewIndex];
			const bool bPreviouslyPresent = LastConfirmedModules.ContainsByPredicate(
				[&NewModule](const TPair<FName, int64>& Entry)
				{
					return Entry.Value == NewModule.Value && Entry.Key == NewModule.Key;
				}
			);
			if (!bPreviouslyPresent)
			{
				OnModuleAddedEvent.Broadcast(NewModule.Key, NewModule.Value, NewIndex);
				OnModuleAddedNative.Broadcast(NewModule.Key, NewModule.Value, NewIndex);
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
	AppliedModuleRevision = FMath::Max(AppliedModuleRevision, static_cast<int64>(In.ModuleRevision));
	EngineOmega = In.EngineOmega;
	bHasReceivedOutput = true;

	RefreshWheelStatesFromOutput(In);
	for (int32 Index = 0; Index < In.Wheels.Num(); ++Index)
	{
		const FCirrovaWheelOutput* PrevWheel =
			Previous && Previous->Wheels.IsValidIndex(Index) ? &Previous->Wheels[Index] : nullptr;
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
	LastEngineTorqueNm = In.EngineTorqueNm;
	LastClutchEngagement = In.ClutchEngagement;
	LastTCSModulation = In.TCSModulation;
	LastVehicleSpeedMps = In.VehicleSpeedMps;
	LastForwardSpeedMps = In.ForwardSpeedMps;
	if (bNeutralResetActive && In.CurrentGear == 0 && !In.bShifting) { bNeutralResetActive = false; }

	ProcessPlanEvents();
	ProcessOutputEvents(In);
	UpdatePerformanceMeasure(In);
	ModuleAnimationCache.Reset();
	for (const FCirrovaModuleOutput& ModuleOutput : In.ModuleOutputs)
	{
		ModuleAnimationCache.Add(ModuleOutput.StableId, ModuleOutput.AnimationState);
	}
	RebuildSkeletalAnimationSnapshot();
	UpdateVisualAnimations();

	// P0 不变量：遥测非有限值，以及原生悬挂请求与生效状态的一致性。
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
					TEXT("Cirrova P0：车轮 %d 遥测出现非有限值，物理链路存在 NaN/Inf。"),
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
				&& !Wheel.bGroundProxyUnsupported)
			{
				bWarnedNativeSuspensionInactive = true;
				UE_LOG(
					LogCirrova,
					Warning,
					TEXT("Cirrova P0：车轮 %d 接地但原生悬挂未生效，且地面代理类型兼容；请检查约束创建与目标更新日志。"),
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

	if (WheelConfigs.IsEmpty()) { return Fail(TEXT("未配置车轮")); }
	if (GearRatios.IsEmpty()) { return Fail(TEXT("未配置变速箱传动比")); }

	const float ChassisMass = ResolveChassisMassKg(ChassisPrimitive.Get());
	if (!FMath::IsFinite(ChassisMass) || ChassisMass <= 0.0f) { return Fail(TEXT("底盘质量必须为正有限值")); }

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
		return Fail(TEXT("ABS 参数无效：需满足 0 < 建压阈值 < 泄压阈值，速率与最低车速为非负有限值"));
	}
	if (!FMath::IsFinite(TCSSlipThreshold) || TCSSlipThreshold <= 0.0f
		|| !FMath::IsFinite(TCSReleaseRate) || TCSReleaseRate <= 0.0f)
	{
		return Fail(TEXT("TCS 参数必须为正有限值"));
	}

	for (int32 Index = 0; Index < WheelConfigs.Num(); ++Index)
	{
		const FCirrovaWheelConfig& Config = WheelConfigs[Index];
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
		if (!FMath::IsFinite(Config.SuspensionStiffness) || Config.SuspensionStiffness <= 0.0f
			|| !FMath::IsFinite(Config.SuspensionDamping) || Config.SuspensionDamping < 0.0f)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的悬挂刚度必须为正、阻尼必须为非负有限值"), Index));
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

bool UCirrovaVehicleComponent::BuildTopology(FCirrovaVehicleRuntime& Runtime)
{
	TSharedPtr<FCirrovaModuleAssembly> Assembly;
	FString Error;
	if (!BuildRuntime(Runtime, Assembly, Error, false, true)) { return false; }
	ModuleAssembly = MoveTemp(Assembly);
	return true;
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
	if (WheelConfigs.IsEmpty()) { OutError = TEXT("未配置车轮"); return false; }
	if (GearRatios.IsEmpty()) { OutError = TEXT("未配置变速箱传动比"); return false; }

	// 活跃轮集（WheelEnabled 缺省或越界视为启用）。
	TArray<int32> ActiveWheelIndices;
	for (int32 ConfigIndex = 0; ConfigIndex < WheelConfigs.Num(); ++ConfigIndex)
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
	Runtime.bEnableAckermannSteering = bEnableAckermannSteering;
	Runtime.SteeringTypeOverride = SteeringTypeOverride;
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
	Runtime.bEnableAutoHandbrake = bEnableAutoHandbrake;
	Runtime.AutoHandbrakeVelocityThresholdMps = FMath::Max(AutoHandbrakeVelocityThresholdMps, 0.0f);
	Runtime.DefaultSurfaceFriction = FMath::Clamp(DefaultSurfaceFriction, 0.0f, 2.0f);
	Runtime.bApplyWheelForceToGroundBody = bApplyWheelForceToGroundBody;
	Runtime.GroundForceScale = FMath::Clamp(GroundForceScale, 0.0f, 10.0f);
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
	Runtime.WheelProbeMode = WheelProbeMode;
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
		const FCirrovaWheelConfig& Config = WheelConfigs[ActiveWheelIndices[ActiveIndex]];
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

#pragma region 轴与驱动布局

	struct FAxleBuild
	{
		int32 ConfigIndex = INDEX_NONE;
		TArray<int32> ActiveIndices;
		bool bDriven = false;
		bool bUseDifferential = true;
		float DifferentialMaxTorque = 100.0f;
		float Inertia = 0.5f;
		float TorqueWeight = 1.0f;
		CirrovaContainer::FNodeId Node;
	};

	TArray<FAxleBuild> AxleBuilds;
	if (!Axles.IsEmpty())
	{
		AxleBuilds.SetNum(Axles.Num());
		for (int32 AxleIndex = 0; AxleIndex < Axles.Num(); ++AxleIndex)
		{
			const FCirrovaAxleConfig& Config = Axles[AxleIndex];
			FAxleBuild& Build = AxleBuilds[AxleIndex];
			Build.ConfigIndex = AxleIndex;
			Build.bDriven = Config.bDriven;
			Build.bUseDifferential = Config.bUseDifferential;
			Build.DifferentialMaxTorque = Config.DifferentialMaxTorque;
			Build.Inertia = Config.AxleInertia;
			Build.TorqueWeight = Config.TorqueWeight;
		}
		for (int32 AxleIndex = 0; AxleIndex < Axles.Num(); ++AxleIndex)
		{
			for (const int32 ConfigIndex : Axles[AxleIndex].WheelIndices)
			{
				const int32 ActiveIndex = ActiveWheelIndices.IndexOfByKey(ConfigIndex);
				if (ActiveIndex != INDEX_NONE && !AxleBuilds[AxleIndex].ActiveIndices.Contains(ActiveIndex))
				{
					AxleBuilds[AxleIndex].ActiveIndices.Add(ActiveIndex);
				}
			}
		}
		for (int32 ActiveIndex = 0; ActiveIndex < WheelCount; ++ActiveIndex)
		{
			const FCirrovaWheelConfig& Config = WheelConfigs[ActiveWheelIndices[ActiveIndex]];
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
			const FCirrovaWheelConfig& Config = WheelConfigs[ActiveWheelIndices[ActiveIndex]];
			if (Config.MountLocation.X >= 0.0f) { FrontActive.Add(ActiveIndex); }
			else { RearActive.Add(ActiveIndex); }
		}

		bool bDriveFront = DriveLayout != ECirrovaDriveLayout::RWD && !FrontActive.IsEmpty();
		bool bDriveRear = DriveLayout != ECirrovaDriveLayout::FWD && !RearActive.IsEmpty();
		if (!bDriveFront && !bDriveRear)
		{
			bDriveFront = !FrontActive.IsEmpty();
			bDriveRear = !RearActive.IsEmpty();
			if (bLogDiagnostics)
			{
				UE_LOG(
					LogCirrova,
					Warning,
					TEXT("Cirrova 载具组件：驱动布局没有匹配的车轴，已回退到 %s。"),
					bDriveFront && bDriveRear ? TEXT("四驱") : (bDriveFront ? TEXT("前驱") : TEXT("后驱"))
				);
			}
		}
		if (bDriveFront)
		{
			FAxleBuild Build;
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
			Build.bDriven = true;
			Build.ActiveIndices = RearActive;
			Build.bUseDifferential = bUseDifferential;
			Build.DifferentialMaxTorque = RearDifferentialMaxTorque;
			Build.Inertia = AxleInertia;
			Build.TorqueWeight = 1.0f;
			AxleBuilds.Add(MoveTemp(Build));
		}
	}

	TArray<CirrovaContainer::FPortId> WheelDrivePorts;
	WheelDrivePorts.Init(CirrovaContainer::FPortId{}, WheelCount);
	TArray<FAxleBuild*> DrivenAxles;
	for (FAxleBuild& Axle : AxleBuilds)
	{
		if (!Axle.bDriven) { continue; }
		if (Axle.ActiveIndices.IsEmpty())
		{
			if (bLogDiagnostics)
			{
				UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件：轴 %d 标记为驱动但没有车轮，已忽略。"), Axle.ConfigIndex);
			}
			continue;
		}
		const int32 OutputCount = Axle.ActiveIndices.Num();
		CirrovaContainer::FNodeId Node;
		if (Axle.bUseDifferential)
		{
			Node = Graph.AddNode(std::make_shared<CirrovaContainer::FDifferential>(
				static_cast<size_t>(OutputCount),
				Axle.DifferentialMaxTorque,
				Axle.Inertia
			));
		}
		else
		{
			Node = Graph.AddNode(std::make_shared<CirrovaContainer::FAxle>(
				static_cast<size_t>(OutputCount),
				Axle.Inertia
			));
		}
		if (!Node.IsValid())
		{
			OutError = TEXT("无法创建驱动轴节点");
			return false;
		}
		Axle.Node = Node;
		for (int32 OutputIndex = 0; OutputIndex < OutputCount; ++OutputIndex)
		{
			const CirrovaContainer::FPortId Port = PortOf(Graph, Node, static_cast<uint32>(OutputIndex) + 1);
			if (!Port.IsValid())
			{
				OutError = TEXT("驱动轴输出端口读取失败");
				return false;
			}
			WheelDrivePorts[Axle.ActiveIndices[OutputIndex]] = Port;
		}
		DrivenAxles.Add(&Axle);
	}

	CirrovaContainer::FPortId DriveInput;
	CirrovaContainer::FNodeId CenterNode;
	if (DrivenAxles.Num() == 1)
	{
		DriveInput = PortOf(Graph, DrivenAxles[0]->Node, 0);
	}
	else if (DrivenAxles.Num() > 1)
	{
		if (bUseDifferential)
		{
			auto Center = std::make_shared<CirrovaContainer::FDifferential>(
				static_cast<size_t>(DrivenAxles.Num()),
				CenterDifferentialMaxTorque,
				CenterAxleInertia
			);
			std::vector<float> Weights;
			Weights.reserve(static_cast<size_t>(DrivenAxles.Num()));
			for (const FAxleBuild* Axle : DrivenAxles)
			{
				Weights.push_back(FMath::IsFinite(Axle->TorqueWeight) ? FMath::Max(Axle->TorqueWeight, 0.0f) : 0.0f);
			}
			Center->SetOutputWeights(MoveTemp(Weights));
			CenterNode = Graph.AddNode(Center);
		}
		else
		{
			CenterNode = Graph.AddNode(std::make_shared<CirrovaContainer::FAxle>(
				static_cast<size_t>(DrivenAxles.Num()),
				CenterAxleInertia
			));
		}
		if (!CenterNode.IsValid())
		{
			OutError = TEXT("无法创建中央驱动节点");
			return false;
		}
		for (int32 OutputIndex = 0; OutputIndex < DrivenAxles.Num(); ++OutputIndex)
		{
			const CirrovaContainer::FPortId CenterOutput = PortOf(Graph, CenterNode, static_cast<uint32>(OutputIndex) + 1);
			const CirrovaContainer::FPortId AxleInput = PortOf(Graph, DrivenAxles[OutputIndex]->Node, 0);
			if (!CenterOutput.IsValid() || !AxleInput.IsValid() || !Connect(Graph, CenterOutput, AxleInput))
			{
				OutError = TEXT("无法连接中央驱动到驱动轴");
				return false;
			}
		}
		DriveInput = PortOf(Graph, CenterNode, 0);
	}

	for (int32 ActiveIndex = 0; ActiveIndex < WheelCount; ++ActiveIndex)
	{
		Runtime.DrivenWheels[ActiveIndex] = WheelDrivePorts[ActiveIndex].IsValid();
	}

#pragma endregion

#pragma region 图节点

	CirrovaContainer::FNodeId Cockpit;
	CirrovaContainer::FNodeId Chassis;
	CirrovaContainer::FNodeId PrimeMover;
	CirrovaContainer::FNodeId Gearbox;

	Cockpit = Graph.AddNode(std::make_shared<CirrovaContainer::FCockpitInput>());

	std::vector<CirrovaContainer::FFrame> Mounts;
	Mounts.reserve(static_cast<size_t>(WheelCount));
	for (const int32 ConfigIndex : ActiveWheelIndices)
	{
		const FCirrovaWheelConfig& Config = WheelConfigs[ConfigIndex];
		const FVector Core = UEDirectionToCore(Config.MountLocation) * 0.01f;
		CirrovaContainer::FFrame Mount = CirrovaContainer::FFrame::Identity();
		Mount.Translation[0] = static_cast<float>(Core.X);
		Mount.Translation[1] = static_cast<float>(Core.Y);
		Mount.Translation[2] = static_cast<float>(Core.Z);
		Mounts.push_back(Mount);
	}
	Chassis = Graph.AddNode(std::make_shared<CirrovaContainer::FChassis>(std::move(Mounts)));

	if (bUseMotor)
	{
		PrimeMover = Graph.AddNode(std::make_shared<CirrovaContainer::FMotor>(
			MotorMaxTorque,
			MotorMaxRPM,
			MotorInertia
		));
	}
	else
	{
		CirrovaContainer::FEngineParams EngineParams = CirrovaContainer::FEngineParams::Make(
			EngineMaxTorque,
			EngineMaxAngularVelocity,
			EngineInertia
		);
		EngineParams.IdleAngularVelocity = EngineIdleRPM * RpmToRadPerSec;
		EngineParams.IdleTorqueLimit = EngineIdleTorque;
		EngineParams.EngineBrakingTorque = bUseEngineBrakingCurve ? 0.0f : EngineBrakingTorque;
		for (const FCirrovaEngineCurvePoint& Point : EngineTorqueCurve)
		{
			CirrovaContainer::FTorqueCurvePoint Converted;
			Converted.SpeedRatio = EngineMaxAngularVelocity > KINDA_SMALL_NUMBER
				? Point.RPM * RpmToRadPerSec / EngineMaxAngularVelocity
				: 0.0f;
			Converted.TorqueScale = Point.TorqueScale;
			EngineParams.Curve.push_back(Converted);
		}
		PrimeMover = Graph.AddNode(std::make_shared<CirrovaContainer::FEngine>(EngineParams));
	}
	if (!Cockpit.IsValid() || !Chassis.IsValid() || !PrimeMover.IsValid())
	{
		OutError = TEXT("无法创建驾驶舱/底盘/原动机节点");
		return false;
	}

	const CirrovaContainer::FNodeId PtoTap = Graph.AddNode(std::make_shared<CirrovaContainer::FAxle>(4, 0.0f));
	if (!PtoTap.IsValid())
	{
		OutError = TEXT("无法创建取力轴节点");
		return false;
	}

	CirrovaContainer::FNodeId Clutch;
	if (bUseClutch)
	{
		Clutch = Graph.AddNode(std::make_shared<CirrovaContainer::FClutch>(ClutchMaxTorque, 0.0f));
		if (!Clutch.IsValid())
		{
			OutError = TEXT("无法创建离合器节点");
			return false;
		}
		Runtime.ClutchEngagePort = PortOf(Graph, Clutch, 0);
	}
	else
	{
		Runtime.ClutchEngagePort = CirrovaContainer::FPortId{};
	}

	std::vector<float> ForwardRatios(GearRatios.GetData(), GearRatios.GetData() + GearRatios.Num());
	std::vector<float> ReverseRatios(ReverseGearRatios.GetData(), ReverseGearRatios.GetData() + ReverseGearRatios.Num());
	Gearbox = Graph.AddNode(std::make_shared<CirrovaContainer::FGearbox>(
		MoveTemp(ForwardRatios),
		MoveTemp(ReverseRatios),
		FinalDriveRatio,
		GearboxInertia
	));
	if (!Gearbox.IsValid())
	{
		OutError = TEXT("无法创建变速箱节点");
		return false;
	}

	Runtime.ThrottleSignalPort = PortOf(Graph, Cockpit, 0);
	Runtime.GearSignalPort = PortOf(Graph, Cockpit, 2);
	Runtime.EngineShaftPort = PortOf(Graph, PrimeMover, 1);
	if (!Connect(Graph, Runtime.ThrottleSignalPort, PortOf(Graph, PrimeMover, 0))
		|| !Connect(Graph, Runtime.GearSignalPort, PortOf(Graph, Gearbox, 0)))
	{
		OutError = TEXT("无法连接油门/挡位信号");
		return false;
	}

	// 动力链：原动机 → PTO 取力轴 →（离合）→ 变速箱 → 驱动轴/中央差速器。
	bool bChainConnected = Connect(Graph, PortOf(Graph, PrimeMover, 1), PortOf(Graph, PtoTap, 0));
	if (bChainConnected && Clutch.IsValid())
	{
		bChainConnected = Connect(Graph, PortOf(Graph, PtoTap, 1), PortOf(Graph, Clutch, 1))
			&& Connect(Graph, PortOf(Graph, Clutch, 2), PortOf(Graph, Gearbox, 1));
	}
	else if (bChainConnected)
	{
		bChainConnected = Connect(Graph, PortOf(Graph, PtoTap, 1), PortOf(Graph, Gearbox, 1));
	}
	if (bChainConnected && DriveInput.IsValid())
	{
		bChainConnected = Connect(Graph, PortOf(Graph, Gearbox, 2), DriveInput);
	}
	if (!bChainConnected)
	{
		OutError = TEXT("动力链连接失败");
		return false;
	}

	TArray<CirrovaContainer::FNodeId> SuspensionNodes;
	TArray<CirrovaContainer::FNodeId> KnuckleNodes;
	TArray<CirrovaContainer::FNodeId> WheelNodes;
	SuspensionNodes.Reserve(WheelCount);
	KnuckleNodes.Reserve(WheelCount);
	WheelNodes.Reserve(WheelCount);

	for (int32 ActiveIndex = 0; ActiveIndex < WheelCount; ++ActiveIndex)
	{
		const FCirrovaWheelConfig& Config = WheelConfigs[ActiveWheelIndices[ActiveIndex]];
		const CirrovaContainer::FNodeId Suspension = Graph.AddNode(std::make_shared<CirrovaContainer::FSuspension>(
			Config.SuspensionStiffness,
			Config.SuspensionDamping,
			Config.SuspensionRestLength,
			Config.SuspensionMinLength,
			Config.SuspensionMaxLength
		));
		const CirrovaContainer::FNodeId Knuckle = Graph.AddNode(std::make_shared<CirrovaContainer::FSteeringKnuckle>(
			Runtime.KnuckleBrakeTorquePerWheel[ActiveIndex]
		));

		const float Inertia = Config.Tire.WheelInertiaOverride > 0.0f
			? Config.Tire.WheelInertiaOverride
			: WheelInertia;
		const float OwnLimit = Config.Tire.MaxRotationVelocityRadPerSec > 0.0f
			&& FMath::IsFinite(Config.Tire.MaxRotationVelocityRadPerSec)
			? Config.Tire.MaxRotationVelocityRadPerSec
			: 0.0f;
		float ChainLimit = 0.0f;
		if (Runtime.DrivenWheels[ActiveIndex])
		{
			const float MaxPrime = Runtime.Drivetrain.MaxPrimeOmega();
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
			if (MaxPrime > 0.0f && MaxAbsRatio > 0.0f) { ChainLimit = MaxPrime * MaxAbsRatio; }
		}
		float EffectiveLimit = 0.0f;
		if (OwnLimit > 0.0f && ChainLimit > 0.0f) { EffectiveLimit = FMath::Min(OwnLimit, ChainLimit); }
		else if (OwnLimit > 0.0f) { EffectiveLimit = OwnLimit; }
		else { EffectiveLimit = ChainLimit; }

		const CirrovaContainer::FNodeId WheelNode = Graph.AddNode(std::make_shared<CirrovaContainer::FWheel>(
			FMath::Max(Inertia, 0.0f),
			WheelFrictionTorque,
			Config.Radius * 0.01f,
			EffectiveLimit
		));
		if (!Suspension.IsValid() || !Knuckle.IsValid() || !WheelNode.IsValid())
		{
			OutError = TEXT("轮节点创建失败");
			return false;
		}
		if (!Connect(Graph, PortOf(Graph, Chassis, static_cast<uint32>(ActiveIndex)), PortOf(Graph, Suspension, 0))
			|| !Connect(Graph, PortOf(Graph, Suspension, 1), PortOf(Graph, Knuckle, 0))
			|| !Connect(Graph, PortOf(Graph, Knuckle, 1), PortOf(Graph, WheelNode, 1))
			|| !Connect(Graph, PortOf(Graph, Knuckle, 4), PortOf(Graph, WheelNode, 0)))
		{
			OutError = TEXT("车轮空间链连接失败");
			return false;
		}
		if (WheelDrivePorts[ActiveIndex].IsValid()
			&& !Connect(Graph, WheelDrivePorts[ActiveIndex], PortOf(Graph, WheelNode, 0)))
		{
			OutError = TEXT("车轮驱动端口连接失败");
			return false;
		}
		Runtime.SteeringSignalPorts[ActiveIndex] = PortOf(Graph, Knuckle, 2);
		Runtime.BrakeSignalPorts[ActiveIndex] = PortOf(Graph, Knuckle, 3);

		SuspensionNodes.Add(Suspension);
		KnuckleNodes.Add(Knuckle);
		WheelNodes.Add(WheelNode);
	}

	const CirrovaContainer::FPortId Pto1 = PortOf(Graph, PtoTap, 2);
	const CirrovaContainer::FPortId Pto2 = PortOf(Graph, PtoTap, 3);
	const CirrovaContainer::FPortId Pto3 = PortOf(Graph, PtoTap, 4);
	if (!Pto1.IsValid() || !Pto2.IsValid() || !Pto3.IsValid())
	{
		OutError = TEXT("取力轴锚点端口读取失败");
		return false;
	}
	Assembly->SetAnchorPort(FName(TEXT("Pto1")), Pto1);
	Assembly->SetAnchorPort(FName(TEXT("Pto2")), Pto2);
	Assembly->SetAnchorPort(FName(TEXT("Pto3")), Pto3);

	FString Error;
	const bool bStartup = !bRebuild;
	const bool bAccepted = AcceptedModuleGraph.IsSet()
		? Assembly->Submit(AcceptedModuleGraph.GetValue(), bStartup, Error)
		: Assembly->Submit(Modules, bStartup, Error);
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
	Runtime.AppliedRevision = Runtime.Graph->Revision;
	Runtime.AppliedTriggerLevels.Init(0.0f, Runtime.Graph->TriggerSourcePorts.Num());
	Runtime.CommandBuffer.Reserve(Runtime.Graph->Effectors.Num());
	if (!ReadSpatialLinks(Runtime, SuspensionNodes, KnuckleNodes, WheelNodes, ActiveWheelIndices)
		|| Runtime.Wheels.Num() != WheelCount)
	{
		OutError = TEXT("空间装配读取失败");
		return false;
	}

	// 旋转端口稳定键绑定：网络状态/快照按键迁移（不依赖数字节点 ID）。
	Runtime.RotationStatePorts.Reset();
	auto AddRotationPort = [&Runtime, &Graph](const FString& Key, const CirrovaContainer::FPortId Port)
	{
		if (!Port.IsValid()) { return; }
		FCirrovaRotationStatePort Binding;
		Binding.StableKey = Key;
		Binding.Port = Port;
		Runtime.RotationStatePorts.Add(MoveTemp(Binding));
	};
	AddRotationPort(bUseMotor ? TEXT("Motor.Main.Shaft") : TEXT("Engine.Main.Shaft"), PortOf(Graph, PrimeMover, 1));
	AddRotationPort(TEXT("Pto.Input"), PortOf(Graph, PtoTap, 0));
	AddRotationPort(TEXT("Pto.Output"), PortOf(Graph, PtoTap, 1));
	for (int32 Anchor = 0; Anchor < 3; ++Anchor)
	{
		AddRotationPort(FString::Printf(TEXT("Pto.Anchor.%d"), Anchor), PortOf(Graph, PtoTap, static_cast<uint32>(Anchor + 2)));
	}
	if (Clutch.IsValid())
	{
		AddRotationPort(TEXT("Clutch.Input"), PortOf(Graph, Clutch, 1));
		AddRotationPort(TEXT("Clutch.Output"), PortOf(Graph, Clutch, 2));
	}
	AddRotationPort(TEXT("Gearbox.Input"), PortOf(Graph, Gearbox, 1));
	AddRotationPort(TEXT("Gearbox.Output"), PortOf(Graph, Gearbox, 2));
	for (const FAxleBuild& Axle : AxleBuilds)
	{
		if (!Axle.Node.IsValid()) { continue; }
		AddRotationPort(FString::Printf(TEXT("Axle.%d.Input"), Axle.ConfigIndex), PortOf(Graph, Axle.Node, 0));
		for (int32 OutputIndex = 0; OutputIndex < Axle.ActiveIndices.Num(); ++OutputIndex)
		{
			AddRotationPort(
				FString::Printf(TEXT("Axle.%d.Output.%d"), Axle.ConfigIndex, OutputIndex),
				PortOf(Graph, Axle.Node, static_cast<uint32>(OutputIndex + 1))
			);
		}
	}
	if (CenterNode.IsValid())
	{
		AddRotationPort(TEXT("CenterAxle.Input"), PortOf(Graph, CenterNode, 0));
		for (int32 OutputIndex = 0; OutputIndex < DrivenAxles.Num(); ++OutputIndex)
		{
			AddRotationPort(
				FString::Printf(TEXT("CenterAxle.Output.%d"), OutputIndex),
				PortOf(Graph, CenterNode, static_cast<uint32>(OutputIndex + 1))
			);
		}
	}
	for (const FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
	{
		AddRotationPort(FString::Printf(TEXT("Wheel.%d.Shaft"), Wheel.StableId), Wheel.ShaftPort);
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
				|| !WheelConfigs.IsValidIndex(ActiveWheelIndices[WheelIndex]))
			{
				return false;
			}
			const FCirrovaWheelConfig& Config = WheelConfigs[ActiveWheelIndices[WheelIndex]];
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[WheelIndex];
			const FTransform Pose = CorePoseToUE(Link.PoseInRoot);
			if (Pose.GetTranslation().ContainsNaN())
			{
				UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：车轮 %d 的悬挂挂点位姿无效。"), WheelIndex);
				return false;
			}
			Wheel.SuspensionStiffness = Link.Joint.Stiffness;
			Wheel.SuspensionDamping = Link.Joint.Damping;
			Wheel.CompressionDamping = Config.CompressionDamping;
			Wheel.ReboundDamping = Config.ReboundDamping;
			Wheel.SuspensionPreload = FMath::Max(Config.SuspensionPreload, 0.0f);
			Wheel.BumpStopStiffness = FMath::Max(Config.BumpStopStiffness, 0.0f);
			Wheel.BumpStopStart = FMath::Max(Config.BumpStopStart, 0.0f);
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
			if (Wheel.SuspensionAxis.ContainsNaN())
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
			if (Wheel.SteeringAxis.ContainsNaN())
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

	const ECirrovaSteeringGeometryType GlobalSteeringType =
		SteeringTypeOverride == ECirrovaSteeringTypeOverride::UseLegacyBool
			? (bEnableAckermannSteering
				? ECirrovaSteeringGeometryType::Ackermann
				: ECirrovaSteeringGeometryType::SingleAngle)
			: (SteeringTypeOverride == ECirrovaSteeringTypeOverride::AngleRatio
				? ECirrovaSteeringGeometryType::AngleRatio
				: (SteeringTypeOverride == ECirrovaSteeringTypeOverride::Ackermann
					? ECirrovaSteeringGeometryType::Ackermann
					: ECirrovaSteeringGeometryType::SingleAngle));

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
		if (!ActiveWheelIndices.IsValidIndex(Index) || !WheelConfigs.IsValidIndex(ActiveWheelIndices[Index]))
		{
			return false;
		}
		const int32 ConfigIndex = ActiveWheelIndices[Index];
		const FCirrovaWheelConfig& Config = WheelConfigs[ConfigIndex];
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
		Wheel.bSteerable = Config.bSteerable;
		Wheel.CurrentLength = Wheel.RestLength;
		Wheel.RaycastLength = Wheel.RestLength;
		Wheel.bConstraintLengthValid = false;
		Wheel.EffectiveInertia = Config.Tire.WheelInertiaOverride > 0.0f
			? Config.Tire.WheelInertiaOverride
			: Runtime.WheelInertia;

		Wheel.ConfigIndex = ConfigIndex;
		Wheel.StableId = ResolveConfiguredWheelStableId(ConfigIndex);
		Wheel.AxisType = Config.Slot.AxisType;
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
		Wheel.MaxBrakeTorqueCapacity = Runtime.MaxBrakeTorquePerWheel.IsValidIndex(Index)
			? Runtime.MaxBrakeTorquePerWheel[Index]
			: 0.0f;
		Wheel.HandbrakeTorqueCapacity = Runtime.HandbrakeTorquePerWheel.IsValidIndex(Index)
			? Runtime.HandbrakeTorquePerWheel[Index]
			: 0.0f;
		Wheel.AutoHandbrakeTorqueCapacity = Runtime.AutoHandbrakeTorquePerWheel.IsValidIndex(Index)
			? Runtime.AutoHandbrakeTorquePerWheel[Index]
			: 0.0f;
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
			if (Carry.StableId != Wheel.StableId) { continue; }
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

	if (WheelState.bInContact)
	{
		DrawDebugPoint(World, WheelState.ContactPoint, 8.0f, FColor::Yellow, false, -1.0f);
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
	if (!WheelConfigs.IsValidIndex(ConfigIndex)) { return -1; }
	const int32 Configured = WheelConfigs[ConfigIndex].StableId;
	return Configured >= 0 ? Configured : ConfigIndex;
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
	bNeutralResetActive = false;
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
	if (!ChassisPrimitive.IsValid()) { ResolveChassisPrimitive(); }
	if (UPrimitiveComponent* Root = ChassisPrimitive.Get())
	{
		Root->SetWorldLocationAndRotation(
			Transform.GetLocation(),
			Transform.GetRotation(),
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

void UCirrovaVehicleComponent::RestoreWheelCarryStates(
	FCirrovaVehicleRuntime& Runtime,
	const TArray<FCirrovaWheelCarryState>& CarryStates
) const
{
	for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
	{
		FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
		for (const FCirrovaWheelCarryState& Carry : CarryStates)
		{
			if (Carry.StableId != Wheel.StableId) { continue; }
			Wheel.WheelAngleRad = Carry.WheelAngleRad;
			Wheel.SteeringAngleRad = FMath::Clamp(
				Carry.SteeringAngleRad,
				-Wheel.SteeringMaxAngleRad,
				Wheel.SteeringMaxAngleRad
			);
			Wheel.SteeringTargetRad = Wheel.SteeringAngleRad;
			if (Runtime.ABSModulation.IsValidIndex(Index))
			{
				Runtime.ABSModulation[Index] = FMath::Clamp(Carry.ABSModulation, 0.0f, 1.0f);
			}
			break;
		}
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
		Interp.AxisType = Wheel.AxisType;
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
	ModuleAssembly = MoveTemp(CandidateAssembly);
	if (ModuleAssembly && ModuleAssembly->GetPlan())
	{
		PlanRevisionBase = ModuleAssembly->GetPlan()->Revision;
	}
	CandidateRuntime->NetworkBridge = NetworkBridge;
	if (!Scheduler->RegisterVehicle(this, MoveTemp(CandidateRuntime)))
	{
		PendingWheelCarryStates.Reset();
		OutError = TEXT("新拓扑注册到调度器失败。");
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

	for (int32 OldIndex = 0; OldIndex < OldStableIds.Num(); ++OldIndex)
	{
		const int32 StableId = OldStableIds[OldIndex];
		if (NewStableIds.Contains(StableId)) { continue; }
		if (WheelSlipPrev.IsValidIndex(OldIndex) && WheelSlipPrev[OldIndex] != 0)
		{
			OnWheelSlipStoppedEvent.Broadcast(OldIndex);
			OnWheelSlipStoppedNative.Broadcast(OldIndex);
		}
		if (WheelLockedPrev.IsValidIndex(OldIndex) && WheelLockedPrev[OldIndex] != 0)
		{
			OnWheelLockedChangedEvent.Broadcast(OldIndex, false);
			OnWheelLockedChangedNative.Broadcast(OldIndex, false);
		}
		if (WheelStates.IsValidIndex(OldIndex))
		{
			FCirrovaWheelCarryState Removed;
			Removed.StableId = StableId;
			Removed.WheelAngleRad = WheelStates[OldIndex].WheelAngleRad;
			Removed.SteeringAngleRad = FMath::DegreesToRadians(WheelStates[OldIndex].SteeringAngleDegrees);
			Removed.ABSModulation = WheelStates[OldIndex].ABSModulation;
			Removed.TCSModulation = WheelStates[OldIndex].TCSModulation;
			Removed.bValid = true;
			RememberRemovedWheelState(Removed);
		}
		OnWheelRemovedEvent.Broadcast(OldIndex, static_cast<int64>(StableId));
		OnWheelRemovedNative.Broadcast(OldIndex, static_cast<int64>(StableId));
	}
	for (int32 NewIndex = 0; NewIndex < NewCount; ++NewIndex)
	{
		if (!OldStableIds.Contains(NewStableIds[NewIndex]))
		{
			OnWheelAddedEvent.Broadcast(NewIndex, static_cast<int64>(NewStableIds[NewIndex]));
			OnWheelAddedNative.Broadcast(NewIndex, static_cast<int64>(NewStableIds[NewIndex]));
		}
	}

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

	for (const int32 StableId : WheelStableIds)
	{
		WheelRecycleStates.Remove(StableId);
		WheelRecycleOrder.Remove(StableId);
	}

	PendingWheelCarryStates.Reset();
	ApplyVisualBindings();
	return true;
}

bool UCirrovaVehicleComponent::SetWheelEnabled(const int32 WheelIndex, const bool bEnabled)
{
	if (!IsInGameThread() || !WheelConfigs.IsValidIndex(WheelIndex)) { return false; }
	if (WheelEnabled.Num() != WheelConfigs.Num()) { WheelEnabled.Init(true, WheelConfigs.Num()); }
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
	if (!WheelConfigs.IsValidIndex(WheelIndex)) { return false; }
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
		// 空快照：已有拓扑时清空（载具解体）；本就没有拓扑时幂等无操作。
		if (WheelConfigs.IsEmpty()) { return true; }
		if (bPhysicsStateActive) { TeardownPhysics(true); }
		WheelConfigs.Reset();
		WheelEnabled.Reset();
		Modules.Reset();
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

	const TArray<FCirrovaWheelConfig> OldConfigs = WheelConfigs;
	const TArray<bool> OldEnabled = WheelEnabled;
	const bool bWasDisassembled = bDisassembled;
	const bool bWasActive = bPhysicsStateActive;

	WheelConfigs = MoveTemp(NewConfigs);
	WheelEnabled.Init(true, WheelConfigs.Num());
	bDisassembled = false;

	if (bWasActive)
	{
		FString RebuildError;
		if (!TryRebuildTopology(RebuildError))
		{
			WheelConfigs = OldConfigs;
			WheelEnabled = OldEnabled;
			bDisassembled = bWasDisassembled;
			OutError = RebuildError;
			return false;
		}
		return true;
	}

	bInitializationFailed = false;
	bHasReceivedOutput = false;
	TryInitializePhysics();
	if (bInitializationFailed)
	{
		WheelConfigs = OldConfigs;
		WheelEnabled = OldEnabled;
		bDisassembled = bWasDisassembled;
		bInitializationFailed = false;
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
	for (int32 Index = 0; Index < WheelConfigs.Num(); ++Index)
	{
		if (ResolveConfiguredWheelStableId(Index) == WheelStableId) { ConfigIndex = Index; break; }
	}
	if (ConfigIndex == INDEX_NONE)
	{
		OutError = FString::Printf(TEXT("未找到稳定标识 %lld 的车轮部件。"), WheelStableId);
		return false;
	}
	if (NewAxleIndex < -1 || NewAxleIndex >= FMath::Max(Axles.Num(), 1))
	{
		OutError = TEXT("目标轴索引无效。");
		return false;
	}
	if (NewAxleIndex >= 0 && Axles.IsEmpty())
	{
		OutError = TEXT("尚未配置轴列表，不能通过轴索引重挂。");
		return false;
	}
	const int32 OldAxleIndex = WheelConfigs[ConfigIndex].AxleIndex;
	WheelConfigs[ConfigIndex].AxleIndex = NewAxleIndex;
	if (bPhysicsStateActive)
	{
		if (!TryRebuildTopology(OutError))
		{
			WheelConfigs[ConfigIndex].AxleIndex = OldAxleIndex;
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
	for (int32 Index = 0; Index < WheelConfigs.Num(); ++Index)
	{
		if (ResolveConfiguredWheelStableId(Index) == WheelStableId) { ConfigIndex = Index; break; }
	}
	if (ConfigIndex == INDEX_NONE)
	{
		OutError = FString::Printf(TEXT("未找到稳定标识 %lld 的车轮部件。"), WheelStableId);
		return false;
	}
	const float OldLimit = WheelConfigs[ConfigIndex].Tire.MaxRotationVelocityRadPerSec;
	WheelConfigs[ConfigIndex].Tire.MaxRotationVelocityRadPerSec = LimitRadPerSec;
	if (bPhysicsStateActive)
	{
		if (!TryRebuildTopology(OutError))
		{
			WheelConfigs[ConfigIndex].Tire.MaxRotationVelocityRadPerSec = OldLimit;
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

	TSet<int32> ExplicitAxleIds;
	for (int32 AxleIndex = 0; AxleIndex < Axles.Num(); ++AxleIndex)
	{
		const FCirrovaAxleConfig& Axle = Axles[AxleIndex];
		if (Axle.StableId < -1)
		{
			return Fail(FString::Printf(TEXT("轴 %d 的稳定标识不得小于 -1"), AxleIndex));
		}
		if (Axle.StableId >= 0)
		{
			if (ExplicitAxleIds.Contains(Axle.StableId))
			{
				return Fail(FString::Printf(TEXT("轴稳定标识 %d 重复"), Axle.StableId));
			}
			ExplicitAxleIds.Add(Axle.StableId);
		}
		if (!FMath::IsFinite(Axle.DifferentialMaxTorque) || Axle.DifferentialMaxTorque < 0.0f
			|| !FMath::IsFinite(Axle.AxleInertia) || Axle.AxleInertia < 0.0f
			|| !FMath::IsFinite(Axle.TorqueWeight) || Axle.TorqueWeight < 0.0f)
		{
			return Fail(FString::Printf(TEXT("轴 %d 的限滑扭矩、惯量与分配权重必须为非负有限值"), AxleIndex));
		}
		for (const int32 WheelIndex : Axle.WheelIndices)
		{
			if (!WheelConfigs.IsValidIndex(WheelIndex))
			{
				return Fail(FString::Printf(TEXT("轴 %d 引用了无效车轮索引 %d"), AxleIndex, WheelIndex));
			}
		}
	}

	TSet<int32> ExplicitWheelIds;
	for (int32 Index = 0; Index < WheelConfigs.Num(); ++Index)
	{
		const FCirrovaWheelConfig& Config = WheelConfigs[Index];
		if (Config.StableId < -1)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的稳定标识不得小于 -1"), Index));
		}
		if (Config.StableId >= 0)
		{
			if (ExplicitWheelIds.Contains(Config.StableId))
			{
				return Fail(FString::Printf(TEXT("车轮稳定标识 %d 重复"), Config.StableId));
			}
			ExplicitWheelIds.Add(Config.StableId);
		}
		if (Config.AxleIndex < -1)
		{
			return Fail(FString::Printf(TEXT("车轮 %d 的轴索引不得小于 -1"), Index));
		}
		if (Config.AxleIndex >= 0)
		{
			if (Axles.IsEmpty() || Config.AxleIndex >= Axles.Num())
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
	if (!FMath::IsFinite(GroundForceScale) || GroundForceScale < 0.0f || GroundForceScale > 10.0f)
	{
		return Fail(TEXT("地面反力缩放必须在 [0, 10]"));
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
	for (int32 Index = 0; Index < VisualBindings.Num(); ++Index)
	{
		const FCirrovaVisualBinding& Binding = VisualBindings[Index];
		if (Binding.TargetKey.IsNone())
		{
			return Fail(FString::Printf(TEXT("视觉绑定 %d 缺少目标键"), Index));
		}
		if (!FMath::IsFinite(Binding.AnimationOffset.X)
			|| !FMath::IsFinite(Binding.AnimationOffset.Y)
			|| !FMath::IsFinite(Binding.AnimationOffset.Z)
			|| !Binding.ComponentOffset.IsValid()
			|| !FMath::IsFinite(Binding.CustomRotationAxis.X)
			|| !FMath::IsFinite(Binding.CustomRotationAxis.Y)
			|| !FMath::IsFinite(Binding.CustomRotationAxis.Z))
		{
			return Fail(FString::Printf(TEXT("视觉绑定 %d 的偏移/旋转轴非有限"), Index));
		}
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

#pragma region 视觉绑定与碰撞抑制

USceneComponent* UCirrovaVehicleComponent::ResolveBindingComponent(const FCirrovaVisualBinding& Binding) const
{
	return Cast<USceneComponent>(Binding.Component.GetComponent(const_cast<AActor*>(GetOwner())));
}

bool UCirrovaVehicleComponent::ResolveBindingTarget(
	const FName TargetKey,
	bool& bOutIsWheel,
	int32& OutIndexOrStableId
) const
{
	bOutIsWheel = false;
	OutIndexOrStableId = INDEX_NONE;
	if (TargetKey.IsNone()) { return false; }
	const FString Key = TargetKey.ToString();
	if (Key.StartsWith(TEXT("Wheel."), ESearchCase::IgnoreCase))
	{
		const FString Remainder = Key.RightChop(6);
		const int64 Id = FCString::Atoi64(*Remainder);
		int32 WheelIndex = FindWheelIndexByStableId(Id);
		if (WheelIndex == INDEX_NONE && Id >= 0 && Id < WheelConfigs.Num())
		{
			WheelIndex = FindWheelIndexByStableId(ResolveConfiguredWheelStableId(static_cast<int32>(Id)));
		}
		if (WheelIndex == INDEX_NONE) { return false; }
		bOutIsWheel = true;
		OutIndexOrStableId = WheelIndex;
		return true;
	}
	if (Key.StartsWith(TEXT("Module."), ESearchCase::IgnoreCase))
	{
		const FString Remainder = Key.RightChop(7);
		const int64 Id = FCString::Atoi64(*Remainder);
		OutIndexOrStableId = static_cast<int32>(Id);
		return true;
	}
	return false;
}

void UCirrovaVehicleComponent::RebuildVisualBindingRuntimes()
{
	const TArray<FCirrovaVisualBindingRuntime> OldRuntimes = VisualBindingRuntimes;
	VisualBindingRuntimes.Reset();
	VisualBindingRuntimes.SetNum(VisualBindings.Num());
	for (int32 Index = 0; Index < VisualBindings.Num(); ++Index)
	{
		const FCirrovaVisualBinding& Binding = VisualBindings[Index];
		if (!Binding.bEnabled) { continue; }
		USceneComponent* Component = ResolveBindingComponent(Binding);
		if (!Component) { continue; }

		FCirrovaVisualBindingRuntime Runtime;
		Runtime.Component = Component;
		if (OldRuntimes.IsValidIndex(Index) && OldRuntimes[Index].Component.Get() == Component)
		{
			Runtime = OldRuntimes[Index];
		}
		if (!Runtime.bRestCaptured)
		{
			Runtime.RestRelative = Component->GetRelativeTransform();
			Runtime.bRestCaptured = true;
			Runtime.CapturedSuspensionLength = 0.0f;
			Runtime.bSuspensionBaselineValid = false;
		}
		VisualBindingRuntimes[Index] = Runtime;
	}
}

void UCirrovaVehicleComponent::SetVisualBindings(const TArray<FCirrovaVisualBinding>& Bindings)
{
	if (!IsInGameThread()) { return; }
	VisualBindings = Bindings;
	ApplyVisualBindings();
}

void UCirrovaVehicleComponent::ApplyVisualBindings()
{
	if (!IsInGameThread()) { return; }
	RebuildVisualBindingRuntimes();
	ApplyCollisionSuppression();
	UpdateVisualAnimations();
}

void UCirrovaVehicleComponent::ApplyCollisionSuppression()
{
	if (!IsInGameThread()) { return; }

	struct FDesiredSuppression
	{
		TWeakObjectPtr<UPrimitiveComponent> Component;
		ECollisionEnabled::Type Mode = ECollisionEnabled::QueryOnly;
		FCollisionResponseContainer Responses{};
	};
	TArray<FDesiredSuppression> Desired;
	for (int32 Index = 0; Index < VisualBindings.Num(); ++Index)
	{
		const FCirrovaVisualBinding& Binding = VisualBindings[Index];
		if (!Binding.bEnabled || !VisualBindingRuntimes.IsValidIndex(Index)) { continue; }
		USceneComponent* SceneComponent = VisualBindingRuntimes[Index].Component.Get();
		UPrimitiveComponent* Primitive = Cast<UPrimitiveComponent>(SceneComponent);
		if (!Primitive) { continue; }

		bool bIsWheel = false;
		int32 Target = INDEX_NONE;
		if (!ResolveBindingTarget(Binding.TargetKey, bIsWheel, Target)) { continue; }
		const ECirrovaBindingCollisionMode Mode = Binding.CollisionMode == ECirrovaBindingCollisionMode::Auto
			? (bIsWheel ? ECirrovaBindingCollisionMode::Suppress : ECirrovaBindingCollisionMode::None)
			: Binding.CollisionMode;
		if (Mode != ECirrovaBindingCollisionMode::Suppress) { continue; }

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
		for (int32 Channel = 0; Channel < static_cast<int32>(ECC_MAX); ++Channel)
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
				for (int32 Channel = 0; Channel < static_cast<int32>(ECC_MAX); ++Channel)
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
		State.RefCount = 0;
		for (const FDesiredSuppression& Entry : Desired)
		{
			if (Entry.Component.Get() == Primitive) { ++State.RefCount; }
		}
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
		State.RefCount = 0;
		for (const FDesiredSuppression& Other : Desired)
		{
			if (Other.Component.Get() == Primitive) { ++State.RefCount; }
		}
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
				for (int32 Channel = 0; Channel < static_cast<int32>(ECC_MAX); ++Channel)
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

void UCirrovaVehicleComponent::ReleaseSuppressionForComponent(const TWeakObjectPtr<UPrimitiveComponent>& Component)
{
	UPrimitiveComponent* Primitive = Component.Get();
	if (!Primitive) { return; }
	for (int32 Index = SuppressedComponents.Num() - 1; Index >= 0; --Index)
	{
		FCirrovaSuppressedComponentState& State = SuppressedComponents[Index];
		if (State.Component.Get() != Primitive) { continue; }
		if (State.bSuppressed)
		{
			Primitive->SetCollisionEnabled(State.OriginalCollisionEnabled);
			for (int32 Channel = 0; Channel < static_cast<int32>(ECC_MAX); ++Channel)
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
		SuppressedComponents.RemoveAtSwap(Index);
	}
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
		const bool bResponseMatches =
			Primitive->GetCollisionResponseToChannel(ECC_Pawn) == State.AppliedResponses.GetResponse(ECC_Pawn);
		if (bCollisionMatches && bResponseMatches && !Primitive->IsSimulatingPhysics())
		{
			continue;
		}
		if (Primitive->IsSimulatingPhysics()) { Primitive->SetSimulatePhysics(false); }
		Primitive->SetCollisionEnabled(State.AppliedCollisionEnabled);
		for (int32 Channel = 0; Channel < static_cast<int32>(ECC_MAX); ++Channel)
		{
			const ECollisionChannel CollisionChannel = static_cast<ECollisionChannel>(Channel);
			Primitive->SetCollisionResponseToChannel(
				CollisionChannel,
				State.AppliedResponses.GetResponse(CollisionChannel)
			);
		}
	}
}

void UCirrovaVehicleComponent::UpdateVisualAnimations()
{
	if (!IsInGameThread()) { return; }
	if (bDisableAnimation || !bAnimateNonSkeletal) { return; }
	if (CVarCirrovaDisableAnim.GetValueOnGameThread() != 0) { return; }
	if (!bPhysicsStateActive) { return; }

	const FTransform ChassisWorld = ChassisPrimitive.IsValid()
		? ChassisPrimitive->GetComponentTransform()
		: FTransform::Identity;

	for (int32 Index = 0; Index < VisualBindings.Num(); ++Index)
	{
		const FCirrovaVisualBinding& Binding = VisualBindings[Index];
		if (!Binding.bEnabled || !Binding.BoneName.IsNone()) { continue; }
		if (!VisualBindingRuntimes.IsValidIndex(Index)) { continue; }
		FCirrovaVisualBindingRuntime& Runtime = VisualBindingRuntimes[Index];
		USceneComponent* Component = Runtime.Component.Get();
		if (!Component || !Runtime.bRestCaptured) { continue; }
		if (Component->IsSimulatingPhysics()) { continue; }

		bool bIsWheel = false;
		int32 Target = INDEX_NONE;
		if (!ResolveBindingTarget(Binding.TargetKey, bIsWheel, Target)) { continue; }

		const FTransform Base = Runtime.RestRelative * Binding.ComponentOffset;
		FVector NewLocation = Base.GetTranslation() + Binding.AnimationOffset;
		FQuat NewRotation = Base.GetRotation();

		if (bIsWheel)
		{
			if (!bHasReceivedOutput) { continue; }
			if (!InterpolatedWheels.IsValidIndex(Target)) { continue; }
			FCirrovaInterpolatedWheelState Wheel = InterpolatedWheels[Target];
			if (!bInterpolateAnimation && WheelStates.IsValidIndex(Target))
			{
				const FCirrovaWheelState& Raw = WheelStates[Target];
				Wheel.Omega = Raw.Omega;
				Wheel.SurfaceSpeed = Raw.SurfaceSpeed;
				Wheel.SteeringAngleDegrees = Raw.SteeringAngleDegrees;
				Wheel.WheelAngleRad = Raw.WheelAngleRad;
				Wheel.SuspensionLength = Raw.SuspensionLength;
				Wheel.Compression = Raw.Compression;
				Wheel.bInContact = Raw.bInContact;
				Wheel.bSuspensionBottomedOut = Raw.bSuspensionBottomedOut;
			}

			const FVector SpinAxisLocal = !Binding.CustomRotationAxis.IsNearlyZero()
				? Binding.CustomRotationAxis.GetSafeNormal()
				: (Wheel.AxisType == ECirrovaWheelAxisType::Y ? FVector(1.0f, 0.0f, 0.0f) : FVector(0.0f, 1.0f, 0.0f));
			const FVector SteerAxisLocal = FVector(0.0f, 0.0f, 1.0f);
			const float SpinSign = Wheel.bReverseDirection ? -1.0f : 1.0f;
			const float SpinAngle = Wheel.WheelAngleRad * SpinSign;
			if (Binding.bAnimateRotation)
			{
				const FQuat SteerRotation(SteerAxisLocal, FMath::DegreesToRadians(Wheel.SteeringAngleDegrees));
				const FQuat SpinRotation(SpinAxisLocal, SpinAngle);
				NewRotation = Base.GetRotation() * SteerRotation * SpinRotation;
			}

			if (Binding.bAnimateTranslation)
			{
				if (!Runtime.bSuspensionBaselineValid)
				{
					Runtime.CapturedSuspensionLength = Wheel.SuspensionLength;
					Runtime.bSuspensionBaselineValid = true;
				}
				if (Wheel.AxisType == ECirrovaWheelAxisType::X && !Wheel.bReverseDirection)
				{
					// 仅作为说明：悬挂轴来自轮配置，不依赖回退；此处不改变物理。
				}
				if (WheelStates.IsValidIndex(Target))
				{
					FVector AxisChassis = WheelStates[Target].SuspensionAxis.GetSafeNormal();
					if (AxisChassis.IsNearlyZero()) { AxisChassis = FVector::UpVector; }
					const FVector AxisWorld = ChassisWorld.GetRotation().RotateVector(AxisChassis);
					const FQuat ParentRotation = Component->GetAttachParent()
						? Component->GetAttachParent()->GetComponentTransform().GetRotation()
						: FQuat::Identity;
					const FVector AxisParent = ParentRotation.UnrotateVector(AxisWorld);
					const float DeltaLengthM = Wheel.SuspensionLength - Runtime.CapturedSuspensionLength;
					NewLocation += AxisParent * (-DeltaLengthM * 100.0f);
				}
			}
		}
		else
		{
			const FCirrovaModuleAnimationState* State = ModuleAnimationCache.Find(static_cast<int64>(Target));
			if (!State) { continue; }
			if (Binding.bAnimateRotation && State->bRotate)
			{
				NewRotation = Base.GetRotation() * State->LocalRotation;
			}
			if (Binding.bAnimateTranslation && State->bTranslate)
			{
				NewLocation += State->LocalTranslation;
			}
		}

		if (!FMath::IsFinite(NewLocation.X) || !FMath::IsFinite(NewLocation.Y) || !FMath::IsFinite(NewLocation.Z)
			|| !FMath::IsFinite(NewRotation.X) || !FMath::IsFinite(NewRotation.Y)
			|| !FMath::IsFinite(NewRotation.Z) || !FMath::IsFinite(NewRotation.W))
		{
			continue;
		}
		Component->SetRelativeLocationAndRotation(NewLocation, NewRotation, false, nullptr, ETeleportType::None);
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
	if (!bAnimateSkeletal || bDisableAnimation || CVarCirrovaDisableAnim.GetValueOnGameThread() != 0)
	{
		FScopeLock Lock(&AnimationSnapshotCS);
		SkeletalAnimationSnapshot.Reset();
		return;
	}

	TArray<FCirrovaBoneAnimation> Entries;
	for (int32 Index = 0; Index < VisualBindings.Num(); ++Index)
	{
		const FCirrovaVisualBinding& Binding = VisualBindings[Index];
		if (!Binding.bEnabled || Binding.BoneName.IsNone()) { continue; }
		if (!VisualBindingRuntimes.IsValidIndex(Index) || !VisualBindingRuntimes[Index].Component.IsValid()) { continue; }

		bool bIsWheel = false;
		int32 Target = INDEX_NONE;
		if (!ResolveBindingTarget(Binding.TargetKey, bIsWheel, Target)) { continue; }

		FCirrovaBoneAnimation Entry;
		Entry.BoneName = Binding.BoneName;
		if (bIsWheel)
		{
			if (!InterpolatedWheels.IsValidIndex(Target)) { continue; }
			const FCirrovaInterpolatedWheelState& Wheel = InterpolatedWheels[Target];
			Entry.StableId = WheelStableIds.IsValidIndex(Target) ? WheelStableIds[Target] : Target;
			Entry.bRotate = Binding.bAnimateRotation;
			Entry.bTranslate = Binding.bAnimateTranslation;
			const FVector SpinAxisLocal = !Binding.CustomRotationAxis.IsNearlyZero()
				? Binding.CustomRotationAxis.GetSafeNormal()
				: (Wheel.AxisType == ECirrovaWheelAxisType::Y
					? FVector(1.0f, 0.0f, 0.0f)
					: FVector(0.0f, 1.0f, 0.0f));
			const float SpinSign = Wheel.bReverseDirection ? -1.0f : 1.0f;
			const FQuat SteerRotation(
				FVector(0.0f, 0.0f, 1.0f),
				FMath::DegreesToRadians(Wheel.SteeringAngleDegrees)
			);
			const FQuat SpinRotation(SpinAxisLocal, Wheel.WheelAngleRad * SpinSign);
			if (Entry.bRotate) { Entry.LocalRotation = SteerRotation * SpinRotation; }
			if (Entry.bTranslate)
			{
				FVector Axis = Wheel.SuspensionAxis.GetSafeNormal();
				if (Axis.IsNearlyZero()) { Axis = FVector::UpVector; }
				const float DeltaLengthM = Wheel.SuspensionLength - Wheel.RestLength;
				Entry.LocalTranslation = Axis * (-DeltaLengthM * 100.0f) + Binding.AnimationOffset;
			}
		}
		else
		{
			Entry.StableId = Target;
			const FCirrovaModuleAnimationState* Anim = ModuleAnimationCache.Find(static_cast<int64>(Target));
			if (!Anim) { continue; }
			Entry.bRotate = Binding.bAnimateRotation && Anim->bRotate;
			Entry.bTranslate = Binding.bAnimateTranslation && Anim->bTranslate;
			Entry.LocalRotation = Entry.bRotate ? Anim->LocalRotation : FQuat::Identity;
			Entry.LocalTranslation = (Entry.bTranslate ? Anim->LocalTranslation : FVector::ZeroVector)
				+ Binding.AnimationOffset;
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
