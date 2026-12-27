#include "CirrovaTestGround.h"

#include "Components/BoxComponent.h"
#include "PhysicalMaterials/PhysicalMaterial.h"

ACirrovaTestGround::ACirrovaTestGround()
{
	PrimaryActorTick.bCanEverTick = false;

	Collision = CreateDefaultSubobject<UBoxComponent>(TEXT("Collision"));
	SetRootComponent(Collision);
	Collision->SetMobility(EComponentMobility::Static);
	Collision->SetBoxExtent(FVector(50.0f, 50.0f, 50.0f));
	Collision->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
	Collision->SetCollisionObjectType(ECC_WorldStatic);
	Collision->SetCollisionResponseToAllChannels(ECR_Block);
	Collision->SetGenerateOverlapEvents(false);
	Collision->SetCanEverAffectNavigation(false);
}

void ACirrovaTestGround::ConfigureSurface(const float Friction, const float StaticFriction)
{
	SurfaceFriction = FMath::IsFinite(Friction) ? FMath::Max(Friction, 0.0f) : 1.0f;
	SurfaceStaticFriction = FMath::IsFinite(StaticFriction)
		? FMath::Max(StaticFriction, SurfaceFriction)
		: SurfaceFriction;
}

void ACirrovaTestGround::PostInitializeComponents()
{
	Super::PostInitializeComponents();
	ApplySurfaceMaterial();
}

void ACirrovaTestGround::ApplySurfaceMaterial()
{
	if (!Collision) { return; }

	if (!SurfaceMaterial)
	{
		SurfaceMaterial = NewObject<UPhysicalMaterial>(this, TEXT("CirrovaTestGroundMaterial"));
	}
	SurfaceMaterial->Friction = SurfaceFriction;
	SurfaceMaterial->StaticFriction = SurfaceStaticFriction;
	Collision->SetPhysMaterialOverride(SurfaceMaterial);
}

ACirrovaTestDynamicBox::ACirrovaTestDynamicBox()
{
	PrimaryActorTick.bCanEverTick = false;

	Collision = CreateDefaultSubobject<UBoxComponent>(TEXT("Collision"));
	SetRootComponent(Collision);
	Collision->SetMobility(EComponentMobility::Movable);
	Collision->SetBoxExtent(FVector(100.0f, 100.0f, 25.0f));
	Collision->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
	Collision->SetCollisionObjectType(ECC_WorldDynamic);
	Collision->SetCollisionResponseToAllChannels(ECR_Block);
	Collision->SetGenerateOverlapEvents(false);
	Collision->SetCanEverAffectNavigation(false);
}

void ACirrovaTestDynamicBox::Configure(
	const float Friction,
	const float StaticFriction,
	const float InMassKg,
	const FVector& InHalfExtentCm
)
{
	SurfaceFriction = FMath::IsFinite(Friction) ? FMath::Max(Friction, 0.0f) : 1.0f;
	SurfaceStaticFriction = FMath::IsFinite(StaticFriction)
		? FMath::Max(StaticFriction, SurfaceFriction)
		: SurfaceFriction;
	MassKg = FMath::IsFinite(InMassKg) ? FMath::Max(InMassKg, 1.0f) : 1.0f;
	const auto SanitizeExtent = [](const double Value)
	{
		const double Magnitude = FMath::IsFinite(Value) ? FMath::Abs(Value) : 1.0;
		return FMath::Max(Magnitude, 1.0);
	};
	HalfExtentCm = FVector(
		SanitizeExtent(InHalfExtentCm.X),
		SanitizeExtent(InHalfExtentCm.Y),
		SanitizeExtent(InHalfExtentCm.Z)
	);
}

void ACirrovaTestDynamicBox::PostInitializeComponents()
{
	Super::PostInitializeComponents();
	if (!Collision) { return; }
	Collision->SetBoxExtent(HalfExtentCm);
	ApplySurfaceMaterial();
	Collision->SetSimulatePhysics(true);
	Collision->SetMassOverrideInKg(NAME_None, MassKg, true);
	Collision->SetLinearDamping(0.0f);
	Collision->SetAngularDamping(0.0f);
}

void ACirrovaTestDynamicBox::ApplySurfaceMaterial()
{
	if (!Collision) { return; }
	if (!SurfaceMaterial)
	{
		SurfaceMaterial = NewObject<UPhysicalMaterial>(this, TEXT("CirrovaTestDynamicBoxMaterial"));
	}
	SurfaceMaterial->Friction = SurfaceFriction;
	SurfaceMaterial->StaticFriction = SurfaceStaticFriction;
	Collision->SetPhysMaterialOverride(SurfaceMaterial);
}
