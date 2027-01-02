#include "CirrovaTestDefinitionActors.h"

#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaInputContract.h"
#include "CirrovaTestVehicle.h"
#include "Components/BoxComponent.h"
#include "Components/SceneComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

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
		Definition->InputContract = CirrovaInputContract::BuildDefaultContract();

		struct FDefaultWheel
		{
			const TCHAR* RoleName;
			FVector Location;
			bool bSteerable;
		};
		const FDefaultWheel DefaultWheels[] = {
			{ TEXT("FrontLeft"), FVector(140.0f, -80.0f, 0.0f), true },
			{ TEXT("FrontRight"), FVector(140.0f, 80.0f, 0.0f), true },
			{ TEXT("RearLeft"), FVector(-140.0f, -80.0f, 0.0f), false },
			{ TEXT("RearRight"), FVector(-140.0f, 80.0f, 0.0f), false }
		};
		const int64 WheelIdBase = StableIdBase >= 4 ? static_cast<int64>(StableIdBase) : 4;
		const int32 WheelCount = static_cast<int32>(UE_ARRAY_COUNT(DefaultWheels));
		TArray<FCirrovaWheelConfig> WheelConfigs;
		WheelConfigs.SetNum(WheelCount);
		TArray<int64> WheelNodeIds;
		WheelNodeIds.SetNum(WheelCount);
		for (int32 Index = 0; Index < WheelCount; ++Index)
		{
			WheelNodeIds[Index] = WheelIdBase + Index + 1;
			WheelConfigs[Index] = MakeDefaultWheelConfig(static_cast<int32>(WheelNodeIds[Index]), DefaultWheels[Index].bSteerable);
			WheelConfigs[Index].MountLocation = DefaultWheels[Index].Location;
		}

		TStrongObjectPtr<UCirrovaVehicleComponent> ComponentDefaults(
			NewObject<UCirrovaVehicleComponent>(GetTransientPackage()));
		UCirrovaModuleGraph* Graph = MakeDefaultVehicleGraph(
			Definition,
			WheelConfigs,
			TArray<FCirrovaAxleConfig>(),
			ECirrovaDriveLayout::AWD,
			*ComponentDefaults,
			nullptr,
			&WheelNodeIds);
		if (!Graph) { return nullptr; }
		Definition->ModuleGraph = Graph;

		int32 WheelIndex = 0;
		bool bAxleRoleAssigned = false;
		for (FCirrovaGraphModule& Node : Graph->Modules)
		{
			if (!Node.Module) { continue; }
			const UCirrovaModule& Module = *Node.Module;
			if (Module.TypeId == FName(TEXT("Wheel")))
			{
				FCirrovaModuleRoleBinding& Binding = Node.RoleBindings.AddDefaulted_GetRef();
				Binding.SlotName = FName(TEXT("Wheel"));
				Binding.RoleName = FName(DefaultWheels[FMath::Clamp(WheelIndex, 0, WheelCount - 1)].RoleName);
				++WheelIndex;
			}
			else if (Module.TypeId == FName(TEXT("Chassis")))
			{
				FCirrovaModuleRoleBinding& Binding = Node.RoleBindings.AddDefaulted_GetRef();
				Binding.SlotName = FName(TEXT("Chassis"));
				Binding.RoleName = FName(TEXT("Chassis"));
			}
			else if (Module.TypeId == FName(TEXT("Engine")) || Module.TypeId == FName(TEXT("Motor")))
			{
				FCirrovaModuleRoleBinding& Binding = Node.RoleBindings.AddDefaulted_GetRef();
				Binding.SlotName = FName(TEXT("Engine"));
				Binding.RoleName = FName(TEXT("Engine"));
				if (const UEnginePhysicsStrategy* Strategy = Cast<UEnginePhysicsStrategy>(Module.GetPhysics()))
				{
					const_cast<UEnginePhysicsStrategy*>(Strategy)->MaxTorque = 400.0f;
				}
			}
			else if (!bAxleRoleAssigned
				&& (Module.TypeId == FName(TEXT("Differential")) || Module.TypeId == FName(TEXT("Axle"))))
			{
				bAxleRoleAssigned = true;
				FCirrovaModuleRoleBinding& Binding = Node.RoleBindings.AddDefaulted_GetRef();
				Binding.SlotName = Module.RoleSlots.Num() > 0 ? Module.RoleSlots[0].SlotName : FName(TEXT("Shaft"));
				Binding.RoleName = FName(TEXT("Axle"));
			}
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
