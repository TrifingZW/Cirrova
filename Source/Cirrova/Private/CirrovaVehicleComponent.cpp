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
#include "Chaos/PBDRigidsEvolution.h"
#include "Chaos/PBDSuspensionConstraintData.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/OverlapResult.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Physics/GenericPhysicsInterface.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicsEngine/PhysicsObjectExternalInterface.h"
// FPhysicsActorHandle 的具体类型，供到 IPhysicsProxyBase* 的派生到基类转换。
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

namespace
{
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

	/** 在游戏线程收集车轮射线扫掠盒内的宽相候选。 */
	void GatherWheelCandidates(
		const UWorld* World,
		const UPrimitiveComponent* Chassis,
		const AActor* Owner,
		ECollisionChannel TraceChannel,
		const TArray<FCirrovaWheelState>& WheelStates,
		const TArray<FVector>& WheelMountLocations,
		TArray<Chaos::FConstPhysicsObjectHandle>& OutObjects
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

			// 沿悬挂轴下探；轴越倾斜，轮心沿射线方向的半径补偿越长。
			const float AxisVertical = FMath::Max(FMath::Abs(FVector::DotProduct(Axis, ChassisUp)), 0.25f);
			const float TraceLength = (State.MaxLength + State.Radius / AxisVertical) * 100.0f;
			TraceBox += Mount;
			TraceBox += Mount - Axis * TraceLength;
		}
		if (!TraceBox.IsValid || TraceBox.GetSize().Length() <= KINDA_SMALL_NUMBER) { return; }

		// 候选集允许一帧的位姿滞后：按车速扩张包围盒，避免高速时漏掉新进入的对象。
		const float Speed = Chassis->GetComponentVelocity().Size();
		const float Margin = FMath::IsFinite(Speed) ? 50.0f + Speed * 0.1f : 200.0f;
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
			if (Seen.Contains(Overlap.PhysicsObject)) { continue; }
			Seen.Add(Overlap.PhysicsObject);
			OutObjects.Add(Overlap.PhysicsObject);
		}
	}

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

void UCirrovaVehicleComponent::BeginPlay()
{
	Super::BeginPlay();

	ChassisPrimitive = Cast<UPrimitiveComponent>(GetOwner()->GetRootComponent());
	if (!ChassisPrimitive.IsValid() || !ChassisPrimitive->IsSimulatingPhysics())
	{
		UE_LOG(
			LogCirrova,
			Warning,
			TEXT("Cirrova 载具组件需要拥有者根组件为模拟物理的 UPrimitiveComponent，组件已停用。")
		);
		ChassisPrimitive = nullptr;
		SetComponentTickEnabled(false);
		return;
	}

	// 双重支撑诊断：其它带碰撞的挂载体会与解析悬挂争夺接地来源。
	TArray<UPrimitiveComponent*> PrimitiveComponents;
	GetOwner()->GetComponents(PrimitiveComponents);
	for (const UPrimitiveComponent* Primitive : PrimitiveComponents)
	{
		if (!Primitive || Primitive == ChassisPrimitive.Get()) { continue; }
		if (Primitive->GetCollisionEnabled() == ECollisionEnabled::NoCollision) { continue; }

		UE_LOG(
			LogCirrova,
			Log,
			TEXT("Cirrova 载具组件：检测到额外碰撞组件 %s（配置 %s）。若为车轮视觉件，请设为 NoCollision，避免与解析悬挂构成双重支撑。"),
			*Primitive->GetName(),
			*Primitive->GetCollisionProfileName().ToString()
		);
	}

	FString ConfigurationError;
	if (!ValidateConfiguration(ConfigurationError))
	{
		UE_LOG(
			LogCirrova,
			Error,
			TEXT("Cirrova 载具组件配置无效：%s。组件已停用。"),
			*ConfigurationError
		);
		SetComponentTickEnabled(false);
		return;
	}

	const float ChassisMass = ChassisPrimitive->GetMass();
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

	// 悬挂静平衡与阻尼诊断：按整车质量均分到各轮估算静态压缩、固有频率与阻尼比。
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
			2.0f * FMath::Sqrt(
				FMath::Max(Config.SuspensionStiffness * QuarterMass, KINDA_SMALL_NUMBER)
			)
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

	UCirrovaSchedulerSubsystem* Scheduler = GetWorld()
		                                        ? GetWorld()->GetSubsystem<UCirrovaSchedulerSubsystem>()
		                                        : nullptr;
	if (!Scheduler)
	{
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：未找到调度器子系统，组件已停用。"));
		SetComponentTickEnabled(false);
		return;
	}

	TUniquePtr<FCirrovaVehicleRuntime> Runtime = MakeUnique<FCirrovaVehicleRuntime>();
	if (!BuildTopology(*Runtime))
	{
		SetComponentTickEnabled(false);
		return;
	}

	// 托底诊断：静平衡时轮胎最低点必须低于底盘碰撞体最低点，否则悬挂永远无法承担整车重量。
	const FTransform ChassisToWorld = ChassisPrimitive->GetComponentTransform();
	const FBoxSphereBounds ChassisBounds = ChassisPrimitive->CalcBounds(ChassisToWorld);
	const float ChassisBottom = ChassisBounds.Origin.Z - ChassisBounds.BoxExtent.Z;
	// 托底诊断仅在世界水平时具有几何意义；斜面上世界 Z 投影会误报。
	const bool bLevelChassis =
		FMath::Abs(FVector::DotProduct(ChassisToWorld.GetUnitAxis(EAxis::Z), FVector::UpVector)) > 0.99f;
	constexpr float GroundClearanceMargin = 2.0f;
	for (int32 Index = 0; Index < Runtime->Wheels.Num(); ++Index)
	{
		const FCirrovaWheelRuntime& Wheel = Runtime->Wheels[Index];
		FVector AxisWorld =
			ChassisToWorld.TransformVectorNoScale(Wheel.SuspensionAxis).GetSafeNormal();
		if (AxisWorld.IsNearlyZero()) { AxisWorld = ChassisToWorld.GetUnitAxis(EAxis::Z); }

		const float Travel = FMath::Max(Wheel.RestLength - Wheel.MinLength, 0.0f);
		const float RequiredCompression = StaticLoadPerWheel
			/ FMath::Max(Wheel.SuspensionStiffness, KINDA_SMALL_NUMBER);
		const float StaticCompression = FMath::Min(RequiredCompression, Travel);
		const FVector MountWorld = ChassisToWorld.TransformPosition(Wheel.MountLocation);
		const FVector StaticWheelBottom = MountWorld
			- AxisWorld * ((Wheel.RestLength - StaticCompression) * 100.0f)
			- FVector::UpVector * (Wheel.Radius * 100.0f);
		const float Clearance = ChassisBottom - StaticWheelBottom.Z;

		UE_LOG(
			LogCirrova,
			Log,
			TEXT("Cirrova 载具组件：车轮 %d 静平衡托底余量 %.1f cm（底盘底面 %.1f cm，轮胎底面 %.1f cm）。"),
			Index,
			Clearance,
			ChassisBottom,
			StaticWheelBottom.Z
		);

		if (RequiredCompression > Travel)
		{
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：车轮 %d 的静平衡压缩 %.3f m 超过行程 %.3f m，悬挂会先触底。"),
				Index,
				RequiredCompression,
				Travel
			);
		}
		if (bLevelChassis && Clearance < GroundClearanceMargin)
		{
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：车轮 %d 的底盘碰撞体不足静平衡轮胎接地面 %.1f cm（要求余量 %.0f cm），悬挂无法承载整车重量。请抬高底盘碰撞体、降低挂点或增大悬挂刚度。"),
				Index,
				GroundClearanceMargin - Clearance,
				GroundClearanceMargin
			);
		}
	}

	WheelStates.SetNum(Runtime->Wheels.Num());
	WheelMountLocations.SetNum(Runtime->Wheels.Num());
	for (int32 Index = 0; Index < Runtime->Wheels.Num(); ++Index)
	{
		const FCirrovaWheelRuntime& Wheel = Runtime->Wheels[Index];
		WheelStates[Index].MaxLength = Wheel.MaxLength;
		WheelStates[Index].Radius = Wheel.Radius;
		WheelStates[Index].SuspensionAxis = Wheel.SuspensionAxis;
		WheelMountLocations[Index] = Wheel.MountLocation;
	}

	if (!Scheduler->RegisterVehicle(this, MoveTemp(Runtime)))
	{
		ModuleAssembly.Reset();
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：注册到调度器失败，组件已停用。"));
		SetComponentTickEnabled(false);
	}
}

void UCirrovaVehicleComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	if (UCirrovaSchedulerSubsystem* Scheduler = GetWorld()
		                                            ? GetWorld()->GetSubsystem<UCirrovaSchedulerSubsystem>()
		                                            : nullptr) { Scheduler->UnregisterVehicle(this); }

	ModuleAssembly.Reset();
	AppliedModuleRevision = 0;
	ControlGraph.Reset();
	AcceptedControlGraph = FCirrovaControlGraphDocument();
	bHasAcceptedControlGraph = false;
	LastControlGraphError.Reset();
	ControlSensors.Reset();
	Super::EndPlay(EndPlayReason);
}

void UCirrovaVehicleComponent::TickComponent(
	float DeltaTime,
	ELevelTick TickType,
	FActorComponentTickFunction* ThisTickFunction
)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	// 驾驶员输入期间保持刚体唤醒：休眠的底盘不会响应求解器内的轮胎冲量。
	if (ChassisPrimitive.IsValid()
		&& (ThrottleInput > 0.0f || BrakeInput > 0.0f || HandbrakeInput > 0.0f
			|| !FMath::IsNearlyZero(SteeringInput)))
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

	if (!bDrawDebug || !ChassisPrimitive.IsValid()) { return; }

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
	if (ChassisPrimitive.IsValid() && Value > 0.0f) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetSteering(float Value)
{
	SteeringInput = Value;
	if (ChassisPrimitive.IsValid() && !FMath::IsNearlyZero(Value)) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetBrake(float Value)
{
	BrakeInput = Value;
	if (ChassisPrimitive.IsValid() && Value > 0.0f) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetHandbrake(float Value)
{
	HandbrakeInput = Value;
	if (ChassisPrimitive.IsValid() && Value > 0.0f) { ChassisPrimitive->WakeRigidBody(); }
}

void UCirrovaVehicleComponent::SetGear(int32 Gear)
{
	GearInput = Gear;
	if (ChassisPrimitive.IsValid() && Gear != 0) { ChassisPrimitive->WakeRigidBody(); }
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
	return true;
}

bool UCirrovaVehicleComponent::TrySetModuleGraph(const FCirrovaModuleGraphDocument& Document, FString& OutError)
{
	if (!CanSubmitModuleEdit(OutError) || !ModuleAssembly->Submit(Document, false, OutError)) { return false; }
	AcceptedModuleGraph = Document;
	Modules.Reset();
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
			if (ModuleAssembly) { ModuleAssembly->SetTrigger(Channel, false); }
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
	const auto ClampFinite = [](const float Value, const float Min, const float Max)
	{
		return FMath::IsFinite(Value) ? FMath::Clamp(Value, Min, Max) : 0.0f;
	};
	Out.Throttle = ClampFinite(ThrottleInput, 0.0f, 1.0f);
	Out.Steering = ClampFinite(SteeringInput, -1.0f, 1.0f);
	Out.Brake = ClampFinite(BrakeInput, 0.0f, 1.0f);
	Out.Handbrake = ClampFinite(HandbrakeInput, 0.0f, 1.0f);
	Out.Gear = GearInput;
	Out.BlockingObjects.Reset();

	// 控制图在 GT 求值，输出映射为物理图命名触发通道；物理线程只消费随后的快照。
	if (ControlGraph.IsValid())
	{
		FCirrovaControlInputs Inputs;
		Inputs.Throttle = Out.Throttle;
		Inputs.Steer = Out.Steering;
		Inputs.Brake = Out.Brake;
		Inputs.Handbrake = Out.Handbrake;
		Inputs.Gear = static_cast<float>(GearInput);
		Inputs.EngineRPM = GetEngineRPM();
		Inputs.Speed = ChassisPrimitive.IsValid()
			               ? static_cast<float>(ChassisPrimitive->GetPhysicsLinearVelocity().Size() * 0.01)
			               : 0.0f;
		Inputs.Grounded = IsGrounded() ? 1.0f : 0.0f;

		// 遥测派生输入：只统计有限值，缺失时回退为 0。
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
			const bool bLevel = FMath::IsFinite(Value) && Value > 0.5f;
			bAnyHigh |= bLevel;
			// 未绑定到当前模块装配的通道返回 false，标量输出仍可按 StableId 查询。
			if (ModuleAssembly) { ModuleAssembly->SetTrigger(Channel, bLevel); }
		});
		if (bAnyHigh && ChassisPrimitive.IsValid()) { ChassisPrimitive->WakeRigidBody(); }
	}

	if (ModuleAssembly) { ModuleAssembly->Snapshot(Out); }

	const UPrimitiveComponent* Chassis = ChassisPrimitive.Get();
	if (!Chassis) { return; }

	if (const FBodyInstance* BodyInstance = Chassis->GetBodyInstance()) { Out.Proxy = BodyInstance->GetPhysicsActor(); }
	GatherWheelCandidates(
		GetWorld(),
		Chassis,
		GetOwner(),
		WheelTraceChannel.GetValue(),
		WheelStates,
		WheelMountLocations,
		Out.BlockingObjects
	);
}

void UCirrovaVehicleComponent::InitializeSuspensionConstraints(FCirrovaVehicleRuntime& Runtime)
{
	if (!bUseNativeSuspension || !ChassisPrimitive.IsValid()) { return; }

	const FBodyInstance* BodyInstance = ChassisPrimitive->GetBodyInstance();
	IPhysicsProxyBase* Proxy = BodyInstance ? BodyInstance->GetPhysicsActor() : nullptr;
	if (!Proxy || Proxy->GetType() != EPhysicsProxyType::SingleParticleProxy)
	{
		UE_LOG(
			LogCirrova,
			Warning,
			TEXT("Cirrova 载具组件：底盘不是单粒子物理代理，悬挂回退为弹簧力施加。")
		);
		return;
	}

	auto* ParticleProxy = static_cast<Chaos::FSingleParticlePhysicsProxy*>(Proxy);
	Chaos::FPhysicsObjectHandle PhysicsObject = ParticleProxy->GetPhysicsObject();
	Chaos::FPhysicsSolver* Solver = Proxy->GetSolver<Chaos::FPhysicsSolver>();
	if (!PhysicsObject || !Solver)
	{
		UE_LOG(
			LogCirrova,
			Warning,
			TEXT("Cirrova 载具组件：物理对象或求解器不可用，悬挂回退为弹簧力施加。")
		);
		return;
	}

	// 约束阻尼项以步长为量纲：D = SpringDamping·dt，按求解器步长换算。
	float SolverDeltaTime = static_cast<float>(Solver->GetAsyncDeltaTime());
	if (SolverDeltaTime <= KINDA_SMALL_NUMBER) { SolverDeltaTime = 1.0f / 60.0f; }
	SolverDeltaTime = FMath::Clamp(SolverDeltaTime, 1.0f / 1000.0f, 0.1f);

	FChaosScene* Scene = FPhysicsObjectExternalInterface::GetScene(PhysicsObject);
	if (!Scene)
	{
		UE_LOG(
			LogCirrova,
			Warning,
			TEXT("Cirrova 载具组件：无法获取物理场景，悬挂回退为弹簧力施加。")
		);
		return;
	}

	FLockedWritePhysicsObjectExternalInterface Interface = FPhysicsObjectExternalInterface::LockWrite(Scene);
	if (!Interface->GetParticle(PhysicsObject))
	{
		UE_LOG(
			LogCirrova,
			Warning,
			TEXT("Cirrova 载具组件：物理对象未就绪，悬挂回退为弹簧力施加。")
		);
		return;
	}

	int32 NativeCount = 0;
	for (int32 Index = 0; Index < Runtime.Wheels.Num(); ++Index)
	{
		FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
		if (Wheel.RestLength <= Wheel.MinLength)
		{
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：车轮 %d 的自由长度不大于行程下限，悬挂回退为弹簧力施加。"),
				Index
			);
			continue;
		}

		const FVector Axis = Wheel.SuspensionAxis.IsNearlyZero()
			                     ? FVector::UpVector
			                     : Wheel.SuspensionAxis;
		// 约束的本地偏移是自由长度下的轮心（相对底盘原点），不是上挂点；
		// 求解长度以该偏移为静止参考，压缩为负、伸展为正。
		const FVector WheelRestLocation =
			Wheel.MountLocation - Axis * (Wheel.RestLength * 100.0f);

		const FPhysicsConstraintHandle Handle = FPhysicsInterface::CreateSuspension(
			PhysicsObject,
			WheelRestLocation
		);
		if (!Handle.IsValid())
		{
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：车轮 %d 悬挂约束创建失败，回退为弹簧力施加。"),
				Index
			);
			continue;
		}

		// 句柄无论约束对象是否可用都留存，由注销路径统一释放。
		Wheel.SuspensionConstraintHandle = Handle;
		auto* Constraint = static_cast<Chaos::FSuspensionConstraint*>(Handle.Constraint);
		if (!Constraint)
		{
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：车轮 %d 悬挂约束类型无效，回退为弹簧力施加。"),
				Index
			);
			continue;
		}

		Constraint->SetHardstopStiffness(1.0f);
		Constraint->SetHardstopVelocityCompensation(1.0f);
		// UE 5.9 的悬挂约束不消费 SpringPreload；预载由适配层沿悬挂轴显式施加。
		Constraint->SetSpringPreload(0.0f);
		// 弹簧在位置求解的每次迭代中都会完整施加一次，按实际迭代数折算设定值。
		// 初始刚度按零压缩曲线，阻尼取压缩侧；首个物理步后由 Refresh 逐轮刷新。
		auto* Evolution = Solver->GetEvolution();
		const int32 PositionIterations = Evolution
			? FMath::Max(Evolution->GetNumPositionIterations(), 1)
			: 4;
		const float IterationScale = 1.0f / static_cast<float>(PositionIterations);
		Constraint->SetSpringStiffness(
			EvaluateSuspensionStiffness(Wheel, Wheel.Compression) * IterationScale
		);
		Constraint->SetSpringDamping(
			FMath::Max(SelectSuspensionDamping(Wheel, 0.0f), 0.0f)
				* SolverDeltaTime * IterationScale
		);
		// Chaos 悬挂约束的行程是相对自由长度的有符号量：压缩为负、伸展为正。
		// 容器弹簧在自由长度以上不产生伸展力，因此上限取 0（自由长度），
		// 约束行程仅覆盖压缩区间 [−(rest−min), 0]。
		const float CompressionTravel =
			FMath::Max(Wheel.RestLength - Wheel.MinLength, 0.0f) * 100.0f;
		Constraint->SetMinLength(-CompressionTravel);
		Constraint->SetMaxLength(0.0f);
		Constraint->SetAxis(Chaos::FVec3(Axis.X, Axis.Y, Axis.Z));
		// 保持 Enabled=false：目标点与法向在首个物理步由 SetSuspensionTarget 写入。

		Wheel.SuspensionConstraint = Constraint;
		Wheel.bUseSuspensionConstraint = true;
		++NativeCount;

		UE_LOG(
			LogCirrova,
			Log,
			TEXT("Cirrova 载具组件：车轮 %d 静止轮心 (%.1f, %.1f, %.1f) cm，约束行程 压缩 %.1f cm（上限为自由长度），刚度/阻尼按位置迭代 %d 次折算。"),
			Index,
			WheelRestLocation.X,
			WheelRestLocation.Y,
			WheelRestLocation.Z,
			CompressionTravel,
			PositionIterations
		);
	}

	UE_LOG(
		LogCirrova,
		Log,
		TEXT("Cirrova 载具组件：原生悬挂约束启用 %d/%d 轮。"),
		NativeCount,
		Runtime.Wheels.Num()
	);
}

void UCirrovaVehicleComponent::ConsumeAsyncOutput(const FCirrovaVehicleOutput& In)
{
	AppliedModuleRevision = FMath::Max(AppliedModuleRevision, static_cast<int64>(In.ModuleRevision));
	EngineOmega = In.EngineOmega;
	if (WheelStates.Num() != In.Wheels.Num()) { WheelStates.SetNum(In.Wheels.Num()); }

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
	}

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

	// 地面代理不被原生悬挂约束支持时告警一次，说明已逐轮改用射线弹簧力。
	// 强制回退为显式调试/测试配置，不重复告警。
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

	// 双重支撑诊断：接地但四轮持续无载荷，说明悬挂未承载，车体由其它碰撞体支撑。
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

	// 轮胎未进入求解器约束：记录一次回退警告，容器或求解器不可用。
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

	const float ChassisMass = ChassisPrimitive.IsValid() ? ChassisPrimitive->GetMass() : 0.0f;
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

void UCirrovaVehicleComponent::BuildAntiRollBars(FCirrovaVehicleRuntime& Runtime) const
{
	Runtime.AntiRollBars.Reset();
	TArray<uint64> RegisteredPairs;

	for (int32 Index = 0; Index < AntiRollBars.Num(); ++Index)
	{
		const FCirrovaAntiRollBarConfig& Config = AntiRollBars[Index];
		if (!WheelConfigs.IsValidIndex(Config.WheelA)
			|| !WheelConfigs.IsValidIndex(Config.WheelB)
			|| Config.WheelA == Config.WheelB)
		{
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：防倾杆 %d 的车轮索引无效，已跳过。"),
				Index
			);
			continue;
		}
		if (!FMath::IsFinite(Config.Stiffness) || Config.Stiffness < 0.0f)
		{
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("Cirrova 载具组件：防倾杆 %d 的刚度无效，已跳过。"),
				Index
			);
			continue;
		}
		if (Config.Stiffness <= 0.0f) { continue; }

		const int32 Low = FMath::Min(Config.WheelA, Config.WheelB);
		const int32 High = FMath::Max(Config.WheelA, Config.WheelB);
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
		Bar.WheelA = Config.WheelA;
		Bar.WheelB = Config.WheelB;
		Bar.Stiffness = Config.Stiffness;
	}
}

bool UCirrovaVehicleComponent::BuildTopology(FCirrovaVehicleRuntime& Runtime)
{
	auto Assembly = MakeShared<FCirrovaModuleAssembly>();
	if (!Assembly->GetBase())
	{
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：仿真器创建失败。"));
		return false;
	}
	CirrovaContainer::FGraph& Graph = Assembly->GetBase()->Graph();

	const int32 WheelCount = WheelConfigs.Num();
	if (WheelCount == 0 || GearRatios.Num() == 0)
	{
		UE_LOG(LogCirrova, Warning, TEXT("Cirrova 载具组件缺少车轮配置或传动比，组件已停用。"));
		return false;
	}

	Runtime.ChassisMass = ChassisPrimitive.IsValid() ? ChassisPrimitive->GetMass() : 0.0f;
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
	// 逐轮制动容量：基础扭矩 × 前后轴比例（挂点 X ≥ 0 为前轴）。
	Runtime.MaxBrakeTorquePerWheel.SetNum(WheelCount);
	Runtime.KnuckleBrakeTorquePerWheel.SetNum(WheelCount);
	Runtime.BrakeSignalPorts.SetNum(WheelCount);
	Runtime.SteeringSignalPorts.SetNum(WheelCount);
	Runtime.ABSModulation.Init(1.0f, WheelCount);
	Runtime.DrivenWheels.Init(false, WheelCount);
	for (int32 Index = 0; Index < WheelCount; ++Index)
	{
		const bool bRear = WheelConfigs[Index].MountLocation.X < 0.0f;
		const float Scale = bRear
			? FMath::Max(RearBrakeTorqueScale, 0.0f)
			: FMath::Max(FrontBrakeTorqueScale, 0.0f);
		const float FootCapacity = MaxBrakeTorque * Scale;
		Runtime.MaxBrakeTorquePerWheel[Index] = FootCapacity;
		const bool bHandbrakeOnWheel = !bHandbrakeRearOnly || bRear;
		Runtime.KnuckleBrakeTorquePerWheel[Index] = bHandbrakeOnWheel
			? FMath::Max(FootCapacity, FMath::Max(MaxHandbrakeTorque, 0.0f))
			: FootCapacity;
	}
	Runtime.bEnableABS = bEnableABS;
	Runtime.bEnableTCS = bEnableTCS;
	Runtime.ABSSlipThreshold = ABSSlipThreshold;
	Runtime.ABSReleaseThreshold = ABSReleaseThreshold;
	Runtime.ABSReleaseRate = ABSReleaseRate;
	Runtime.ABSApplyRate = ABSApplyRate;
	Runtime.ABSMinSpeed = ABSMinSpeed;
	Runtime.TCSSlipThreshold = TCSSlipThreshold;
	Runtime.TCSReleaseRate = TCSReleaseRate;
	Runtime.bEnableAckermannSteering = bEnableAckermannSteering;
	Runtime.SteeringRateLimitRad = FMath::DegreesToRadians(FMath::Max(SteeringRateLimit, 0.0f));
	Runtime.MaxHandbrakeTorque = FMath::Max(MaxHandbrakeTorque, 0.0f);
	Runtime.bHandbrakeRearOnly = bHandbrakeRearOnly;
	Runtime.bUseEngineBrakingCurve = bUseEngineBrakingCurve;
	Runtime.EngineIdleAngularVelocity = EngineIdleRPM * 2.0 * PI / 60.0;
	Runtime.bEnableTorqueVectoring = bEnableTorqueVectoring;
	Runtime.TorqueVectoringStrength = FMath::Max(TorqueVectoringStrength, 0.0f);

	// 发动机制动曲线：按 RPM 排序并缓存到运行态。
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
	BuildAntiRollBars(Runtime);

	UE_LOG(
		LogCirrova,
		Log,
		TEXT("Cirrova 载具组件：接触检测=%s，轮胎松弛长度 %.2f m，空气动力学=%s。"),
		WheelProbeMode == ECirrovaWheelProbeMode::Cylinder
			? TEXT("圆柱包络")
			: (WheelProbeMode == ECirrovaWheelProbeMode::Sphere ? TEXT("球体扫掠") : TEXT("零厚度射线")),
		TireRelaxationLength,
		bEnableAerodynamics ? TEXT("启用") : TEXT("关闭")
	);

	CirrovaContainer::FNodeId Cockpit;
	CirrovaContainer::FNodeId Chassis;
	CirrovaContainer::FNodeId Engine;
	CirrovaContainer::FNodeId Gearbox;

	Cockpit = Graph.AddNode(std::make_shared<CirrovaContainer::FCockpitInput>());

	// 挂点：UE cm → 容器 m 并做基变换。
	std::vector<CirrovaContainer::FFrame> Mounts;
	Mounts.reserve(static_cast<size_t>(WheelCount));
	for (const FCirrovaWheelConfig& Config : WheelConfigs)
	{
		const FVector Core = UEDirectionToCore(Config.MountLocation) * 0.01f;
		CirrovaContainer::FFrame Mount = CirrovaContainer::FFrame::Identity();
		Mount.Translation[0] = static_cast<float>(Core.X);
		Mount.Translation[1] = static_cast<float>(Core.Y);
		Mount.Translation[2] = static_cast<float>(Core.Z);
		Mounts.push_back(Mount);
	}
	Chassis = Graph.AddNode(std::make_shared<CirrovaContainer::FChassis>(std::move(Mounts)));

	// 扭矩曲线：RPM → 归一化转速；为空时容器退化为线性衰减。
	constexpr float RpmToRadiansPerSecond = 2.0 * PI / 60.0;
	CirrovaContainer::FEngineParams EngineParams = CirrovaContainer::FEngineParams::Make(
		EngineMaxTorque,
		EngineMaxAngularVelocity,
		EngineInertia
	);
	EngineParams.IdleAngularVelocity = EngineIdleRPM * RpmToRadiansPerSecond;
	EngineParams.IdleTorqueLimit = EngineIdleTorque;
	EngineParams.EngineBrakingTorque = bUseEngineBrakingCurve ? 0.0f : EngineBrakingTorque;
	for (const FCirrovaEngineCurvePoint& Point : EngineTorqueCurve)
	{
		CirrovaContainer::FTorqueCurvePoint Converted;
		Converted.SpeedRatio = EngineMaxAngularVelocity > KINDA_SMALL_NUMBER
			? Point.RPM * RpmToRadiansPerSecond / EngineMaxAngularVelocity
			: 0.0f;
		Converted.TorqueScale = Point.TorqueScale;
		EngineParams.Curve.push_back(Converted);
	}
	Engine = Graph.AddNode(std::make_shared<CirrovaContainer::FEngine>(EngineParams));
	std::vector<float> Ratios(GearRatios.GetData(), GearRatios.GetData() + GearRatios.Num());
	Gearbox = Graph.AddNode(std::make_shared<CirrovaContainer::FGearbox>(std::move(Ratios), GearboxInertia));
	// 零惯量 PTO 取力轴：发动机轴经它刚性地通往变速箱，同时引出轴锚点供模块搭接，
	// 不改变传动链的有效惯量与发动机制动行为。输出口 1 接变速箱，输出口 2..4 作锚点。
	const CirrovaContainer::FNodeId PtoTap = Graph.AddNode(std::make_shared<CirrovaContainer::FAxle>(4, 0.0f));
	if (!PtoTap.IsValid())
	{
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：无法创建取力轴节点。"));
		return false;
	}
	// 按挂点前后坐标划分前/后轴（UE +X 为前）。
	TArray<int32> FrontWheels;
	TArray<int32> RearWheels;
	for (int32 Index = 0; Index < WheelCount; ++Index)
	{
		if (WheelConfigs[Index].MountLocation.X >= 0.0f) { FrontWheels.Add(Index); }
		else { RearWheels.Add(Index); }
	}

	UE_LOG(
		LogCirrova,
		Log,
		TEXT("Cirrova 载具组件：驱动布局 %s，前轴 %d 轮，后轴 %d 轮。"),
		DriveLayout == ECirrovaDriveLayout::FWD
			? TEXT("前驱")
			: (DriveLayout == ECirrovaDriveLayout::RWD ? TEXT("后驱") : TEXT("四驱")),
		FrontWheels.Num(),
		RearWheels.Num()
	);

	bool bDriveFront = DriveLayout != ECirrovaDriveLayout::RWD && !FrontWheels.IsEmpty();
	bool bDriveRear = DriveLayout != ECirrovaDriveLayout::FWD && !RearWheels.IsEmpty();
	// 所选布局没有对应车轴时回退到存在的车轴，避免动力链断开。
	if (!bDriveFront && !bDriveRear)
	{
		bDriveFront = !FrontWheels.IsEmpty();
		bDriveRear = !RearWheels.IsEmpty();
		UE_LOG(
			LogCirrova,
			Warning,
			TEXT("Cirrova 载具组件：驱动布局没有匹配的车轴，已回退到 %s。"),
			bDriveFront && bDriveRear ? TEXT("四驱") : (bDriveFront ? TEXT("前驱") : TEXT("后驱"))
		);
	}

	auto AddDriveUnit = [this, &Graph](
		int32 OutputCount,
		float MaxTorque,
		float Inertia,
		CirrovaContainer::FNodeId& OutNode
	) -> bool
	{
		if (OutputCount <= 0) { return false; }
		OutNode = bUseDifferential
			? Graph.AddNode(std::make_shared<CirrovaContainer::FDifferential>(
				static_cast<size_t>(OutputCount), MaxTorque, Inertia))
			: Graph.AddNode(std::make_shared<CirrovaContainer::FAxle>(
				static_cast<size_t>(OutputCount), Inertia));
		return OutNode.IsValid();
	};

	CirrovaContainer::FNodeId FrontAxle;
	CirrovaContainer::FNodeId RearAxle;
	if (bDriveFront
		&& !AddDriveUnit(FrontWheels.Num(), FrontDifferentialMaxTorque, AxleInertia, FrontAxle))
	{
		return false;
	}
	if (bDriveRear
		&& !AddDriveUnit(RearWheels.Num(), RearDifferentialMaxTorque, AxleInertia, RearAxle))
	{
		return false;
	}

	CirrovaContainer::FPortId DriveInput;
	if (bDriveFront && bDriveRear)
	{
		CirrovaContainer::FNodeId CenterDrive;
		if (!AddDriveUnit(2, CenterDifferentialMaxTorque, CenterAxleInertia, CenterDrive)
			|| !Connect(
				Graph,
				PortOf(Graph, CenterDrive, 1),
				PortOf(Graph, FrontAxle, 0))
			|| !Connect(
				Graph,
				PortOf(Graph, CenterDrive, 2),
				PortOf(Graph, RearAxle, 0)))
		{
			return false;
		}
		DriveInput = PortOf(Graph, CenterDrive, 0);
	}
	else if (bDriveFront)
	{
		DriveInput = PortOf(Graph, FrontAxle, 0);
	}
	else if (bDriveRear)
	{
		DriveInput = PortOf(Graph, RearAxle, 0);
	}
	if (!DriveInput.IsValid()) { return false; }

	// 逐轮驱动端口：未驱动车轮仅保留转向节制动连接。
	TArray<CirrovaContainer::FPortId> WheelDrivePorts;
	WheelDrivePorts.Init(CirrovaContainer::FPortId{}, WheelCount);
	auto AssignAxleOutputs = [this, &Graph, &WheelDrivePorts](
		const TArray<int32>& Group,
		CirrovaContainer::FNodeId Axle
	) -> bool
	{
		for (int32 OutputIndex = 0; OutputIndex < Group.Num(); ++OutputIndex)
		{
			const CirrovaContainer::FPortId Port = PortOf(
				Graph,
				Axle,
				static_cast<uint32>(OutputIndex) + 1
			);
			if (!Port.IsValid()) { return false; }
			WheelDrivePorts[Group[OutputIndex]] = Port;
		}
		return true;
	};
	if (bDriveFront && !AssignAxleOutputs(FrontWheels, FrontAxle)) { return false; }
	if (bDriveRear && !AssignAxleOutputs(RearWheels, RearAxle)) { return false; }

	// 驾驶舱信号：油门/挡位直达；转向与制动逐轮直写（见逐轮循环）。
	Runtime.ThrottleSignalPort = PortOf(Graph, Cockpit, 0);
	Runtime.GearSignalPort = PortOf(Graph, Cockpit, 2);
	Runtime.EngineShaftPort = PortOf(Graph, Engine, 1);
	if (!Connect(Graph, Runtime.ThrottleSignalPort, PortOf(Graph, Engine, 0))
		|| !Connect(Graph, Runtime.GearSignalPort, PortOf(Graph, Gearbox, 0)))
	{
		return false;
	}

	// 动力链：发动机 → PTO 取力轴 → 变速箱 → 驱动轴/中央差速器。
	if (!Connect(Graph, PortOf(Graph, Engine, 1), PortOf(Graph, PtoTap, 0))
		|| !Connect(Graph, PortOf(Graph, PtoTap, 1), PortOf(Graph, Gearbox, 1))
		|| !Connect(Graph, PortOf(Graph, Gearbox, 2), DriveInput))
	{
		return false;
	}

	// 逐轮：空间链（底盘 → 悬挂 → 转向节 → 车轮）、动力与制动、信号分发。
	TArray<CirrovaContainer::FNodeId> SuspensionNodes;
	TArray<CirrovaContainer::FNodeId> KnuckleNodes;
	TArray<CirrovaContainer::FNodeId> WheelNodes;
	SuspensionNodes.Reserve(WheelCount);
	KnuckleNodes.Reserve(WheelCount);
	WheelNodes.Reserve(WheelCount);

	for (int32 Index = 0; Index < WheelCount; ++Index)
	{
		const FCirrovaWheelConfig& Config = WheelConfigs[Index];

		const CirrovaContainer::FNodeId Suspension = Graph.AddNode(std::make_shared<CirrovaContainer::FSuspension>(
			Config.SuspensionStiffness,
			Config.SuspensionDamping,
			Config.SuspensionRestLength,
			Config.SuspensionMinLength,
			Config.SuspensionMaxLength
		));
		const CirrovaContainer::FNodeId Knuckle = Graph.AddNode(std::make_shared<CirrovaContainer::FSteeringKnuckle>(
			Runtime.KnuckleBrakeTorquePerWheel[Index]
		));
		const CirrovaContainer::FNodeId Wheel = Graph.AddNode(std::make_shared<CirrovaContainer::FWheel>(
			WheelInertia,
			WheelFrictionTorque,
			Config.Radius * 0.01f
		));

		if (!Connect(Graph, PortOf(Graph, Chassis, Index), PortOf(Graph, Suspension, 0))
			|| !Connect(Graph, PortOf(Graph, Suspension, 1), PortOf(Graph, Knuckle, 0))
			|| !Connect(Graph, PortOf(Graph, Knuckle, 1), PortOf(Graph, Wheel, 1))
			|| !Connect(Graph, PortOf(Graph, Knuckle, 4), PortOf(Graph, Wheel, 0)))
		{
			return false;
		}

		// 驱动轮才连接轮轴/差速器输出；非驱动轮仅由转向节制动与车轮惯量构成独立岛。
		if (WheelDrivePorts[Index].IsValid()
			&& !Connect(Graph, WheelDrivePorts[Index], PortOf(Graph, Wheel, 0)))
		{
			return false;
		}

		// 转向与制动信号逐轮直写：捕获端口；不可转向轮转向端口保持零值。
		Runtime.SteeringSignalPorts[Index] = PortOf(Graph, Knuckle, 2);
		Runtime.BrakeSignalPorts[Index] = PortOf(Graph, Knuckle, 3);
		Runtime.DrivenWheels[Index] = WheelDrivePorts[Index].IsValid();

		SuspensionNodes.Add(Suspension);
		KnuckleNodes.Add(Knuckle);
		WheelNodes.Add(Wheel);
	}

	const CirrovaContainer::FPortId Pto1 = PortOf(Graph, PtoTap, 2);
	const CirrovaContainer::FPortId Pto2 = PortOf(Graph, PtoTap, 3);
	const CirrovaContainer::FPortId Pto3 = PortOf(Graph, PtoTap, 4);
	if (!Pto1.IsValid() || !Pto2.IsValid() || !Pto3.IsValid())
	{
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：取力轴锚点端口读取失败。"));
		return false;
	}
	Assembly->SetAnchorPort(FName(TEXT("Pto1")), Pto1);
	Assembly->SetAnchorPort(FName(TEXT("Pto2")), Pto2);
	Assembly->SetAnchorPort(FName(TEXT("Pto3")), Pto3);

	FString Error;
	const bool bAccepted = AcceptedModuleGraph.IsSet()
		? Assembly->Submit(AcceptedModuleGraph.GetValue(), true, Error)
		: Assembly->Submit(Modules, true, Error);
	if (!bAccepted)
	{
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：未注册载具：%s"), *Error);
		return false;
	}
	Runtime.Graph = Assembly->GetPlan();
	Runtime.CommandBuffer.Reserve(Runtime.CommandBuffer.GetBudget());
	if (!ReadSpatialLinks(Runtime, SuspensionNodes, KnuckleNodes, WheelNodes)
		|| Runtime.Wheels.Num() != WheelCount)
	{
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：空间装配读取失败。"));
		return false;
	}
	ModuleAssembly = MoveTemp(Assembly);
	return true;
}


bool UCirrovaVehicleComponent::ReadSpatialLinks(
	FCirrovaVehicleRuntime& Runtime,
	const TArray<CirrovaContainer::FNodeId>& SuspensionNodes,
	const TArray<CirrovaContainer::FNodeId>& KnuckleNodes,
	const TArray<CirrovaContainer::FNodeId>& WheelNodes
)
{
	if (WheelConfigs.Num() != WheelNodes.Num())
	{
		UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：车轮配置数量与拓扑车轮节点数量不一致。"));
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

		// 悬挂链接（子 = 悬挂节点）：弹簧参数、上挂点位姿与悬挂轴。
		int32 WheelIndex = SuspensionNodes.IndexOfByKey(Link.Child);
		if (WheelIndex != INDEX_NONE)
		{
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[WheelIndex];
			const FTransform Pose = CorePoseToUE(Link.PoseInRoot);
			if (Pose.GetTranslation().ContainsNaN())
			{
				UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：车轮 %d 的悬挂挂点位姿无效。"), WheelIndex);
				return false;
			}
			Wheel.SuspensionStiffness = Link.Joint.Stiffness;
			Wheel.SuspensionDamping = Link.Joint.Damping;

			const FCirrovaWheelConfig& Config = WheelConfigs[WheelIndex];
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
			// 关节轴在子节点本地系（容器）；Pose.GetRotation() 已含基变换与子到根旋转。
			const FVector AxisCore(
				Link.Joint.Axis[0],
				Link.Joint.Axis[1],
				Link.Joint.Axis[2]
			);
			Wheel.SuspensionAxis =
				Pose.GetRotation().RotateVector(AxisCore).GetSafeNormal();
			if (Wheel.SuspensionAxis.ContainsNaN())
			{
				UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：车轮 %d 的悬挂轴无效。"), WheelIndex);
				return false;
			}
			if (Wheel.SuspensionAxis.IsNearlyZero()) { Wheel.SuspensionAxis = FVector::UpVector; }
			SuspensionSeen[WheelIndex] = true;
			continue;
		}

		// 转向节链接（子 = 转向节节点）：转向控制端口与转向轴。
		WheelIndex = KnuckleNodes.IndexOfByKey(Link.Child);
		if (WheelIndex != INDEX_NONE)
		{
			FCirrovaWheelRuntime& Wheel = Runtime.Wheels[WheelIndex];
			const FTransform Pose = CorePoseToUE(Link.PoseInRoot);
			// 关节轴在子节点本地系（容器）；Pose.GetRotation() 已含基变换与子到根旋转。
			const FVector AxisCore(
				Link.Joint.Axis[0],
				Link.Joint.Axis[1],
				Link.Joint.Axis[2]
			);
			Wheel.SteeringAxis =
				Pose.GetRotation().RotateVector(AxisCore).GetSafeNormal();
			if (Wheel.SteeringAxis.ContainsNaN())
			{
				UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：车轮 %d 的转向轴无效。"), WheelIndex);
				return false;
			}
			if (Wheel.SteeringAxis.IsNearlyZero()) { Wheel.SteeringAxis = FVector::UpVector; }
			KnuckleSeen[WheelIndex] = true;
			continue;
		}

		// 车轮链接（子 = 车轮节点）：确认空间链完整，轮心由悬挂参数与射线求解。
		WheelIndex = WheelNodes.IndexOfByKey(Link.Child);
		if (WheelIndex != INDEX_NONE) { WheelSeen[WheelIndex] = true; }
	}

	for (int32 Index = 0; Index < WheelNodes.Num(); ++Index)
	{
		if (!SuspensionSeen[Index] || !KnuckleSeen[Index] || !WheelSeen[Index])
		{
			UE_LOG(
				LogCirrova,
				Error,
				TEXT("Cirrova 载具组件：车轮 %d 的空间链不完整，无法读取装配参数。"),
				Index
			);
			return false;
		}

		FCirrovaWheelRuntime& Wheel = Runtime.Wheels[Index];
		if (!Runtime.Graph || !Runtime.Graph->Simulator) { return false; }
		Wheel.ShaftPort = PortOf(Runtime.Graph->Simulator->Graph(), WheelNodes[Index], 0);
		if (!Wheel.ShaftPort.IsValid())
		{
			UE_LOG(LogCirrova, Error, TEXT("Cirrova 载具组件：车轮 %d 的旋转端口读取失败。"), Index);
			return false;
		}
		Wheel.Radius = WheelConfigs[Index].Radius * 0.01f;
		Wheel.WheelWidth = WheelConfigs[Index].WheelWidth;
		Wheel.bSteerable = WheelConfigs[Index].bSteerable;
		Wheel.CurrentLength = Wheel.RestLength;
		Wheel.RaycastLength = Wheel.RestLength;
		Wheel.bConstraintLengthValid = false;
		Wheel.EffectiveInertia = Runtime.WheelInertia;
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
