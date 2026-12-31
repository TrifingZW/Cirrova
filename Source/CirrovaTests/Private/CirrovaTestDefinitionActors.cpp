#include "CirrovaTestDefinitionActors.h"

#include "Components/BoxComponent.h"
#include "Components/SceneComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "UObject/Package.h"

UTestOverrideModuleDefinition::UTestOverrideModuleDefinition()
{
	TypeId = FName(TEXT("T166Module"));
	DisplayName = FText::FromString(TEXT("T166 覆盖定义"));
	Description = FText::FromString(TEXT("T166 节点级定义覆盖测试用定义"));
	Category = ECirrovaModuleCategory::GameplayDevice;
	ExecutionClass = ECirrovaModuleExecutionClass::Effector;
	GraphTypeId = 991166;
	ExecutorId = NAME_None;
	TopologyBinding.bCreatesTopologyNode = true;
	TopologyBinding.NodeKind = FName(TEXT("T166Node"));

	FCirrovaModulePortDefinition& Trigger = Ports.AddDefaulted_GetRef();
	Trigger.Name = FName(TEXT("Trigger"));
	Trigger.Domain = ECirrovaModulePortDomain::SignalScalar;
	Trigger.Direction = ECirrovaModulePortDirection::Input;
	Trigger.MaxConnections = 1;

	FCirrovaDefinitionParameterSchema Gain;
	Gain.Name = FName(TEXT("Gain"));
	Gain.Type = ECirrovaParameterValueType::Float;
	Gain.DefaultValue = FCirrovaParameterValue::MakeFloat(1.0f);
	Gain.MinValue = FCirrovaParameterValue::MakeFloat(0.0f);
	Gain.MaxValue = FCirrovaParameterValue::MakeFloat(10.0f);
	Parameters.Add(MoveTemp(Gain));
}

namespace
{
	constexpr float MinDefinitionActorMassKg = 1.0f;

	void InitDefinitionChassisBox(UBoxComponent* Chassis, const FVector& DefaultExtentCm)
	{
		if (!Chassis) { return; }
		Chassis->SetMobility(EComponentMobility::Movable);
		Chassis->SetBoxExtent(DefaultExtentCm);
		Chassis->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
		Chassis->SetCollisionObjectType(ECC_Vehicle);
		Chassis->SetCollisionResponseToAllChannels(ECR_Block);
		Chassis->SetGenerateOverlapEvents(false);
		Chassis->SetCanEverAffectNavigation(false);
		Chassis->SetLinearDamping(0.0f);
		Chassis->SetAngularDamping(0.0f);
	}

	void ApplyDefinitionChassisPhysics(UBoxComponent* Chassis, const FVector& ExtentCm, const float MassKg)
	{
		if (!Chassis) { return; }
		Chassis->SetMobility(EComponentMobility::Movable);
		Chassis->SetBoxExtent(ExtentCm);
		// 测试夹具禁用休眠：休眠会跳过约束求解，静摩擦与悬挂力会读到零值。
		Chassis->BodyInstance.SleepFamily = ESleepFamily::Custom;
		Chassis->BodyInstance.CustomSleepThresholdMultiplier = 0.0f;
		Chassis->SetSimulatePhysics(true);
		Chassis->SetMassOverrideInKg(NAME_None, FMath::Max(MassKg, MinDefinitionActorMassKg), true);
		Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
		Chassis->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
	}

	void SetDefinitionVehicleInputs(
		UCirrovaVehicleComponent* Vehicle,
		const float Throttle,
		const float Steering,
		const float Brake,
		const int32 Gear
	)
	{
		if (!IsValid(Vehicle)) { return; }
		Vehicle->SetThrottle(FMath::Clamp(Throttle, 0.0f, 1.0f));
		Vehicle->SetSteering(FMath::Clamp(Steering, -1.0f, 1.0f));
		Vehicle->SetBrake(FMath::Clamp(Brake, 0.0f, 1.0f));
		Vehicle->SetGear(FMath::Max(Gear, 0));
	}

	void SetDefinitionMountLocations(
		const TMap<FName, FVector>& InMountRelativeLocations,
		const TFunction<USceneComponent*(FName)>& ResolveMount
	)
	{
		for (const TPair<FName, FVector>& Pair : InMountRelativeLocations)
		{
			if (!ResolveMount) { return; }
			USceneComponent* Mount = ResolveMount(Pair.Key);
			if (IsValid(Mount)) { Mount->SetRelativeLocation(Pair.Value); }
		}
	}
}

ACirrovaTestDefinitionActorA::ACirrovaTestDefinitionActorA()
{
	PrimaryActorTick.bCanEverTick = false;

	ChassisA = CreateDefaultSubobject<UBoxComponent>(TEXT("ChassisA"));
	SetRootComponent(ChassisA);
	InitDefinitionChassisBox(ChassisA, FVector(200.0f, 100.0f, 50.0f));

	MountComponentAFL = CreateDefaultSubobject<USceneComponent>(TEXT("MountComponentAFL"));
	MountComponentAFL->SetupAttachment(ChassisA);
	MountComponentAFL->SetRelativeLocation(FVector(140.0f, -80.0f, 0.0f));

	MountComponentAFR = CreateDefaultSubobject<USceneComponent>(TEXT("MountComponentAFR"));
	MountComponentAFR->SetupAttachment(ChassisA);
	MountComponentAFR->SetRelativeLocation(FVector(140.0f, 80.0f, 0.0f));

	DriveA = CreateDefaultSubobject<UCirrovaVehicleComponent>(TEXT("DriveA"));
	DriveA->bLogTelemetryPeriodically = false;
	DriveA->bDrawDebug = false;
}

void ACirrovaTestDefinitionActorA::PostInitializeComponents()
{
	Super::PostInitializeComponents();
	if (!ChassisA || !DriveA) { return; }

	ApplyDefinitionChassisPhysics(ChassisA, ChassisExtentCm, ChassisMassKg);
	SetDefinitionMountLocations(
		MountRelativeLocations,
		[this](const FName Name) { return GetMountComponent(Name); }
	);

	DriveA->bLogTelemetryPeriodically = false;
	DriveA->bDrawDebug = false;
	if (CustomizeComponent) { CustomizeComponent(*DriveA); }
}

void ACirrovaTestDefinitionActorA::Configure(const FCirrovaTestDefinitionActorSetup& InSetup)
{
	ChassisExtentCm = InSetup.ChassisExtentCm;
	ChassisMassKg = InSetup.ChassisMassKg;
	MountRelativeLocations = InSetup.MountRelativeLocations;
	CustomizeComponent = InSetup.CustomizeComponent;
}

UPrimitiveComponent* ACirrovaTestDefinitionActorA::GetChassis() const
{
	return IsValid(ChassisA) ? static_cast<UPrimitiveComponent*>(ChassisA.Get()) : nullptr;
}

UCirrovaVehicleComponent* ACirrovaTestDefinitionActorA::GetVehicleComponent() const
{
	return IsValid(DriveA) ? DriveA.Get() : nullptr;
}

USceneComponent* ACirrovaTestDefinitionActorA::GetMountComponent(const FName Name) const
{
	if (Name.IsNone()) { return nullptr; }
	if (Name == FName(TEXT("MountComponentAFL")))
	{
		return IsValid(MountComponentAFL) ? MountComponentAFL.Get() : nullptr;
	}
	if (Name == FName(TEXT("MountComponentAFR")))
	{
		return IsValid(MountComponentAFR) ? MountComponentAFR.Get() : nullptr;
	}
	return nullptr;
}

void ACirrovaTestDefinitionActorA::SetInputs(
	const float Throttle,
	const float Steering,
	const float Brake,
	const int32 Gear
) const
{
	SetDefinitionVehicleInputs(GetVehicleComponent(), Throttle, Steering, Brake, Gear);
}

void ACirrovaTestDefinitionActorA::ZeroMotion() const
{
	UPrimitiveComponent* Root = GetChassis();
	if (!Root) { return; }

	Root->SetPhysicsLinearVelocity(FVector::ZeroVector);
	Root->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
}

void ACirrovaTestDefinitionActorA::KeepAwake() const
{
	UPrimitiveComponent* Root = GetChassis();
	if (Root) { Root->WakeAllRigidBodies(); }
}

void ACirrovaTestDefinitionActorA::SetHorizontalVelocity(const FVector& Velocity) const
{
	UPrimitiveComponent* Root = GetChassis();
	if (!Root) { return; }

	Root->SetPhysicsLinearVelocity(FVector(Velocity.X, Velocity.Y, 0.0f));
	Root->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
}

ACirrovaTestDefinitionActorB::ACirrovaTestDefinitionActorB()
{
	PrimaryActorTick.bCanEverTick = false;

	BodyB = CreateDefaultSubobject<UBoxComponent>(TEXT("BodyB"));
	SetRootComponent(BodyB);
	InitDefinitionChassisBox(BodyB, FVector(200.0f, 100.0f, 50.0f));

	FrameB = CreateDefaultSubobject<USceneComponent>(TEXT("FrameB"));
	FrameB->SetupAttachment(BodyB);

	MountComponentBFL = CreateDefaultSubobject<USceneComponent>(TEXT("MountComponentBFL"));
	MountComponentBFL->SetupAttachment(FrameB);
	MountComponentBFL->SetRelativeLocation(FVector(140.0f, -80.0f, 0.0f));

	MountComponentBFR = CreateDefaultSubobject<USceneComponent>(TEXT("MountComponentBFR"));
	MountComponentBFR->SetupAttachment(FrameB);
	MountComponentBFR->SetRelativeLocation(FVector(140.0f, 80.0f, 0.0f));

	VehicleB = CreateDefaultSubobject<UCirrovaVehicleComponent>(TEXT("VehicleB"));
	VehicleB->bLogTelemetryPeriodically = false;
	VehicleB->bDrawDebug = false;
}

void ACirrovaTestDefinitionActorB::PostInitializeComponents()
{
	Super::PostInitializeComponents();
	if (!BodyB || !VehicleB) { return; }

	ApplyDefinitionChassisPhysics(BodyB, ChassisExtentCm, ChassisMassKg);
	SetDefinitionMountLocations(
		MountRelativeLocations,
		[this](const FName Name) { return GetMountComponent(Name); }
	);

	VehicleB->bLogTelemetryPeriodically = false;
	VehicleB->bDrawDebug = false;
	if (CustomizeComponent) { CustomizeComponent(*VehicleB); }
}

void ACirrovaTestDefinitionActorB::Configure(const FCirrovaTestDefinitionActorSetup& InSetup)
{
	ChassisExtentCm = InSetup.ChassisExtentCm;
	ChassisMassKg = InSetup.ChassisMassKg;
	MountRelativeLocations = InSetup.MountRelativeLocations;
	CustomizeComponent = InSetup.CustomizeComponent;
}

UPrimitiveComponent* ACirrovaTestDefinitionActorB::GetChassis() const
{
	return IsValid(BodyB) ? static_cast<UPrimitiveComponent*>(BodyB.Get()) : nullptr;
}

UCirrovaVehicleComponent* ACirrovaTestDefinitionActorB::GetVehicleComponent() const
{
	return IsValid(VehicleB) ? VehicleB.Get() : nullptr;
}

USceneComponent* ACirrovaTestDefinitionActorB::GetMountComponent(const FName Name) const
{
	if (Name.IsNone()) { return nullptr; }
	if (Name == FName(TEXT("MountComponentBFL")))
	{
		return IsValid(MountComponentBFL) ? MountComponentBFL.Get() : nullptr;
	}
	if (Name == FName(TEXT("MountComponentBFR")))
	{
		return IsValid(MountComponentBFR) ? MountComponentBFR.Get() : nullptr;
	}
	return nullptr;
}

void ACirrovaTestDefinitionActorB::SetInputs(
	const float Throttle,
	const float Steering,
	const float Brake,
	const int32 Gear
) const
{
	SetDefinitionVehicleInputs(GetVehicleComponent(), Throttle, Steering, Brake, Gear);
}

void ACirrovaTestDefinitionActorB::ZeroMotion() const
{
	UPrimitiveComponent* Root = GetChassis();
	if (!Root) { return; }

	Root->SetPhysicsLinearVelocity(FVector::ZeroVector);
	Root->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
}

void ACirrovaTestDefinitionActorB::KeepAwake() const
{
	UPrimitiveComponent* Root = GetChassis();
	if (Root) { Root->WakeAllRigidBodies(); }
}

void ACirrovaTestDefinitionActorB::SetHorizontalVelocity(const FVector& Velocity) const
{
	UPrimitiveComponent* Root = GetChassis();
	if (!Root) { return; }

	Root->SetPhysicsLinearVelocity(FVector(Velocity.X, Velocity.Y, 0.0f));
	Root->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
}

namespace CirrovaTestDefinition
{
	FCirrovaWheelConfig MakeDefaultWheelConfig(const int32 StableId, const bool bSteerable)
	{
		FCirrovaWheelConfig Config;
		Config.StableId = StableId;
		Config.bSteerable = bSteerable;
		Config.MountLocation = FVector::ZeroVector;
		return Config;
	}

	UCirrovaVehicleDefinition* CreateDefaultDefinition(UObject* Outer, const int32 StableIdBase)
	{
		UObject* SafeOuter = IsValid(Outer) ? Outer : static_cast<UObject*>(GetTransientPackage());
		UCirrovaVehicleDefinition* Definition = NewObject<UCirrovaVehicleDefinition>(SafeOuter);
		if (!Definition) { return nullptr; }

		const auto AddContract = [Definition](
			const TCHAR* Name,
			const ECirrovaInputContractValueType Type,
			const float MinValue,
			const float MaxValue,
			const float DefaultValue,
			const TCHAR* Unit,
			const TCHAR* Semantics,
			const TCHAR* Description,
			const bool bOneShot = false,
			const bool bContinuous = true)
		{
			FCirrovaInputContractEntry Entry;
			Entry.Name = FName(Name);
			Entry.Type = Type;
			Entry.MinValue = MinValue;
			Entry.MaxValue = MaxValue;
			Entry.DefaultScalar = DefaultValue;
			Entry.DefaultVector = FVector::ZeroVector;
			Entry.Unit = Unit;
			Entry.Semantics = FText::FromString(Semantics);
			Entry.Description = FText::FromString(Description);
			Entry.bOneShot = bOneShot;
			Entry.bContinuous = bContinuous;
			Definition->InputContract.Add(MoveTemp(Entry));
		};
		AddContract(TEXT("Throttle"), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f,
			TEXT("比例"), TEXT("油门开度，0 为关闭，1 为全开"), TEXT("发动机/电动机油门输入"));
		AddContract(TEXT("Steering"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f,
			TEXT("比例"), TEXT("转向输入，-1 向左，+1 向右"), TEXT("转向输入"));
		AddContract(TEXT("Brake"), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f,
			TEXT("比例"), TEXT("制动强度，0 为松开，1 为全制动"), TEXT("制动输入"));
		AddContract(TEXT("Handbrake"), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f,
			TEXT("比例"), TEXT("手刹/驻车制动力度"), TEXT("手刹输入"));
		AddContract(TEXT("Clutch"), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f,
			TEXT("比例"), TEXT("离合器接合量，0 为分离，1 为接合"), TEXT("离合器输入"));
		AddContract(TEXT("Boost"), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f,
			TEXT("比例"), TEXT("增压/加速请求量"), TEXT("增压输入"));
		AddContract(TEXT("Pitch"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f,
			TEXT("比例"), TEXT("俯仰控制输入，-1 至 +1"), TEXT("俯仰控制"));
		AddContract(TEXT("Roll"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f,
			TEXT("比例"), TEXT("横滚控制输入，-1 至 +1"), TEXT("横滚控制"));
		AddContract(TEXT("Yaw"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f,
			TEXT("比例"), TEXT("偏航控制输入，-1 至 +1"), TEXT("偏航控制"));
		AddContract(TEXT("Gear"), ECirrovaInputContractValueType::Int, 0.0f, 8.0f, 1.0f,
			TEXT("挡"), TEXT("当前挡位索引"), TEXT("变速箱挡位"));
		AddContract(TEXT("Reverse"), ECirrovaInputContractValueType::Bool, 0.0f, 1.0f, 0.0f,
			TEXT(""), TEXT("倒挡开关"), TEXT("倒挡请求"));
		AddContract(TEXT("ChangeUp"), ECirrovaInputContractValueType::Bool, 0.0f, 1.0f, 0.0f,
			TEXT(""), TEXT("升挡脉冲"), TEXT("升挡请求"), true, false);
		AddContract(TEXT("ChangeDown"), ECirrovaInputContractValueType::Bool, 0.0f, 1.0f, 0.0f,
			TEXT(""), TEXT("降挡脉冲"), TEXT("降挡请求"), true, false);
		AddContract(TEXT("TransmissionNeutral"), ECirrovaInputContractValueType::Bool, 0.0f, 1.0f, 0.0f,
			TEXT(""), TEXT("回空挡脉冲"), TEXT("变速箱回空挡请求"), true, false);
		AddContract(TEXT("EngineEnabled"), ECirrovaInputContractValueType::Bool, 0.0f, 1.0f, 1.0f,
			TEXT(""), TEXT("动力启用状态"), TEXT("发动机/电动机启停使能"));
		AddContract(TEXT("LeftTrackRatio"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f,
			TEXT("比例"), TEXT("左履带转向比例，-1 至 +1"), TEXT("履带左侧驱动比例"));
		AddContract(TEXT("RightTrackRatio"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f,
			TEXT("比例"), TEXT("右履带转向比例，-1 至 +1"), TEXT("履带右侧驱动比例"));

		FCirrovaModuleGraphDocument& Graph = Definition->ModuleGraph;
		Graph.AssemblyId = StableIdBase > 0 ? StableIdBase : 1;

		const auto AddSource = [&Graph](const int64 StableId, const TCHAR* Channel)
		{
			FCirrovaGraphSource& Source = Graph.Sources.AddDefaulted_GetRef();
			Source.StableId = StableId;
			Source.Channel = FName(Channel);
		};
		constexpr int64 SourceThrottle = 101;
		constexpr int64 SourceBrake = 102;
		constexpr int64 SourceSteering = 103;
		AddSource(SourceThrottle, TEXT("Throttle"));
		AddSource(SourceBrake, TEXT("Brake"));
		AddSource(SourceSteering, TEXT("Steering"));

		const auto AddModule = [&Graph](
			const int64 StableId,
			const TCHAR* TypeId,
			const FVector& Location = FVector::ZeroVector) -> FCirrovaGraphModule&
		{
			FCirrovaGraphModule& Module = Graph.Modules.AddDefaulted_GetRef();
			Module.StableId = StableId;
			Module.TypeId = FName(TypeId);
			Module.bEnabled = true;
			Module.LocalTransform = FTransform(FRotator::ZeroRotator, Location);
			return Module;
		};
		const auto AddRoleBinding = [](FCirrovaGraphModule& Module, const TCHAR* SlotName, const TCHAR* RoleName)
		{
			FCirrovaModuleRoleBinding& Binding = Module.RoleBindings.AddDefaulted_GetRef();
			Binding.SlotName = FName(SlotName);
			Binding.RoleName = FName(RoleName);
		};

		FCirrovaGraphModule& Chassis = AddModule(1, TEXT("Chassis"));
		AddRoleBinding(Chassis, TEXT("Chassis"), TEXT("Chassis"));
		FCirrovaGraphModule& Engine = AddModule(2, TEXT("Engine"));
		AddRoleBinding(Engine, TEXT("Engine"), TEXT("Engine"));
		Engine.Parameters.Add(FName(TEXT("EngineMaxTorque")), FCirrovaParameterValue::MakeFloat(400.0f));
		FCirrovaGraphModule& Axle = AddModule(3, TEXT("Axle"));
		AddRoleBinding(Axle, TEXT("Shaft"), TEXT("Axle"));

		struct FDefaultWheel
		{
			const TCHAR* RoleName;
			FVector Location;
			bool bFront;
		};
		const FDefaultWheel DefaultWheels[] = {
			{ TEXT("FrontLeft"), FVector(140.0f, -80.0f, 0.0f), true },
			{ TEXT("FrontRight"), FVector(140.0f, 80.0f, 0.0f), true },
			{ TEXT("RearLeft"), FVector(-140.0f, -80.0f, 0.0f), false },
			{ TEXT("RearRight"), FVector(-140.0f, 80.0f, 0.0f), false }
		};
		const int64 WheelIdBase = StableIdBase >= 4 ? static_cast<int64>(StableIdBase) : 4;
		const int32 WheelCount = static_cast<int32>(UE_ARRAY_COUNT(DefaultWheels));
		int64 WheelIds[UE_ARRAY_COUNT(DefaultWheels)] = {};
		for (int32 Index = 0; Index < WheelCount; ++Index)
		{
			WheelIds[Index] = WheelIdBase + Index + 1;
			FCirrovaGraphModule& Wheel = AddModule(WheelIds[Index], TEXT("Wheel"), DefaultWheels[Index].Location);
			AddRoleBinding(Wheel, TEXT("Wheel"), DefaultWheels[Index].RoleName);
			if (DefaultWheels[Index].bFront)
			{
				Wheel.Parameters.Add(FName(TEXT("Steerable")), FCirrovaParameterValue::MakeBool(true));
			}
		}

		int64 NextEdgeId = 201;
		const auto AddEdge = [&Graph, &NextEdgeId](
			const int64 SourceNodeId,
			const FName SourcePort,
			const int64 TargetNodeId,
			const FName TargetPort)
		{
			FCirrovaGraphEdge& Edge = Graph.Edges.AddDefaulted_GetRef();
			Edge.StableId = NextEdgeId++;
			Edge.Source.NodeId = SourceNodeId;
			Edge.Source.Port = SourcePort;
			Edge.Target.NodeId = TargetNodeId;
			Edge.Target.Port = TargetPort;
		};
		const FName BodyPort(TEXT("Body"));
		const FName MountPort(TEXT("Mount"));
		const FName ShaftPort(TEXT("Shaft"));
		const FName InPort(TEXT("In"));
		const FName OutPort(TEXT("Out"));
		const FName ThrottlePort(TEXT("Throttle"));
		const FName BrakePort(TEXT("Brake"));

		AddEdge(1, BodyPort, 2, MountPort);
		AddEdge(1, BodyPort, 3, MountPort);
		for (const int64 WheelId : WheelIds)
		{
			AddEdge(1, BodyPort, WheelId, MountPort);
		}
		AddEdge(2, ShaftPort, 3, InPort);
		for (const int64 WheelId : WheelIds)
		{
			AddEdge(3, OutPort, WheelId, ShaftPort);
		}
		AddEdge(SourceThrottle, CirrovaModuleGraph::SourcePort, 2, ThrottlePort);
		for (const int64 WheelId : WheelIds)
		{
			AddEdge(SourceBrake, CirrovaModuleGraph::SourcePort, WheelId, BrakePort);
		}
		return Definition;
	}

	FCirrovaRoleMountBinding MakeExplicitMountBinding(
		const FName RoleName,
		const FVector& LocalLocationCm
	)
	{
		FCirrovaRoleMountBinding Binding;
		Binding.RoleName = RoleName;
		Binding.SourceKind = ECirrovaRoleMountSourceKind::ExplicitLocal;
		Binding.Space = ECirrovaRoleMountSpace::ChassisLocal;
		Binding.LocalTransform = FTransform(FRotator::ZeroRotator, LocalLocationCm);
		return Binding;
	}

	FCirrovaRoleMountBinding MakeComponentMountBinding(const FName RoleName, USceneComponent* Source)
	{
		FCirrovaRoleMountBinding Binding;
		Binding.RoleName = RoleName;
		Binding.SourceKind = ECirrovaRoleMountSourceKind::Component;
		Binding.Space = ECirrovaRoleMountSpace::ChassisLocal;
		Binding.SourceComponent = Source;
		return Binding;
	}

	FCirrovaRoleMountBinding MakeSocketMountBinding(
		const FName RoleName,
		const FName SocketName,
		USceneComponent* Source
	)
	{
		FCirrovaRoleMountBinding Binding;
		Binding.RoleName = RoleName;
		Binding.SourceKind = ECirrovaRoleMountSourceKind::Socket;
		Binding.Space = ECirrovaRoleMountSpace::ChassisLocal;
		Binding.SocketName = SocketName;
		Binding.SourceComponent = Source;
		return Binding;
	}

	void SetDefaultMountBindings(UCirrovaVehicleComponent& Vehicle, const bool bUseExplicit)
	{
		Vehicle.RoleMountBindings.Reset();
		if (!bUseExplicit) { return; }

		struct FDefaultMount
		{
			const TCHAR* RoleName;
			FVector LocationCm;
		};
		const FDefaultMount Defaults[] = {
			{ TEXT("FrontLeft"), FVector(140.0f, -80.0f, 0.0f) },
			{ TEXT("FrontRight"), FVector(140.0f, 80.0f, 0.0f) },
			{ TEXT("RearLeft"), FVector(-140.0f, -80.0f, 0.0f) },
			{ TEXT("RearRight"), FVector(-140.0f, 80.0f, 0.0f) }
		};
		Vehicle.RoleMountBindings.Reserve(
			Vehicle.RoleMountBindings.Num() + static_cast<int32>(UE_ARRAY_COUNT(Defaults))
		);
		for (const FDefaultMount& Entry : Defaults)
		{
			Vehicle.RoleMountBindings.Add(
				MakeExplicitMountBinding(FName(Entry.RoleName), Entry.LocationCm)
			);
		}
	}
}
