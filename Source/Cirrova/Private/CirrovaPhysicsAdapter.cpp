#include "CirrovaPhysicsAdapter.h"

#include "CirrovaVehicleAsync.h"
#include "CirrovaVehicleStabilityConstraints.h"
#include "CirrovaWheelFrictionConstraints.h"

#include "Chaos/ChaosEngineInterface.h"
#include "Chaos/ChaosScene.h"
#include "Chaos/Convex.h"
#include "Chaos/Cylinder.h"
#include "Chaos/Evolution/SolverBody.h"
#include "Chaos/Evolution/SolverBodyContainer.h"
#include "Chaos/Framework/PhysicsSolverBase.h"
#include "Chaos/PBDRigidsEvolution.h"
#include "Chaos/PBDRigidsEvolutionGBF.h"
#include "Chaos/PBDSuspensionConstraintData.h"
#include "Chaos/PBDSuspensionConstraints.h"
#include "Chaos/Particle/ParticleUtilities.h"
#include "Chaos/ParticleHandle.h"
#include "Chaos/PhysicalMaterials.h"
#include "Chaos/PhysicsObjectCollisionInterface.h"
#include "Chaos/PhysicsObjectInternalInterface.h"
#include "Chaos/ShapeInstance.h"
#include "Chaos/SimCallbackInput.h"
#include "Chaos/SimCallbackObject.h"
#include "Chaos/Sphere.h"
#include "PBDRigidsSolver.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "PhysicsPublic.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicsEngine/ClusterUnionComponent.h"
#include "PhysicsEngine/PhysicsObjectExternalInterface.h"
#include "PhysicsProxy/ClusterUnionPhysicsProxy.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "PhysicsProxy/SuspensionConstraintProxy.h"
#include "Runtime/Experimental/Chaos/Private/Chaos/PhysicsObjectInternal.h"

#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"

namespace
{
	constexpr float AdapterMaxSurfaceFriction = 2.0f;

	Chaos::FGeometryParticleHandle* AsGeometry(FCirrovaParticleRef Ref)
	{
		return static_cast<Chaos::FGeometryParticleHandle*>(Ref.Handle);
	}

	const Chaos::FGeometryParticleHandle* AsGeometryConst(FCirrovaParticleRef Ref)
	{
		return static_cast<const Chaos::FGeometryParticleHandle*>(Ref.Handle);
	}

	Chaos::FPBDRigidParticleHandle* AsRigid(FCirrovaParticleRef Ref)
	{
		Chaos::FGeometryParticleHandle* Geometry = AsGeometry(Ref);
		return Geometry ? Geometry->CastToRigidParticle() : nullptr;
	}

	Chaos::FPhysicsSolver* AsSolver(FCirrovaSolverRef Ref)
	{
		return static_cast<Chaos::FPhysicsSolver*>(Ref.Solver);
	}

	Chaos::FPhysicsObject* AsPhysicsObject(FCirrovaPhysicsObjectRef Ref)
	{
		return const_cast<Chaos::FPhysicsObject*>(static_cast<const Chaos::FPhysicsObject*>(Ref.Object));
	}

	Chaos::FSuspensionConstraint* AsSuspensionConstraint(FCirrovaSuspensionConstraintRef Ref)
	{
		return static_cast<Chaos::FSuspensionConstraint*>(Ref.Constraint);
	}

	FPhysScene_Chaos* AsPhysScene(FCirrovaPhysSceneRef Ref)
	{
		return static_cast<FPhysScene_Chaos*>(Ref.Scene);
	}

	constexpr float MaxConvexCylinderExtentCm = 1.0e7f;

	float AdapterSanitizeFriction(const float Value, const float Fallback)
	{
		if (!FMath::IsFinite(Value) || Value < 0.0f) { return Fallback; }
		return FMath::Min(Value, AdapterMaxSurfaceFriction);
	}

	float SanitizeNonNegative(const float Value)
	{
		return FMath::IsFinite(Value) ? FMath::Max(Value, 0.0f) : 0.0f;
	}

	bool AdapterIsFiniteVector(const FVector& Vector)
	{
		return FMath::IsFinite(Vector.X) && FMath::IsFinite(Vector.Y) && FMath::IsFinite(Vector.Z);
	}

	bool AdapterIsFiniteQuat(const FQuat& Rotation)
	{
		return FMath::IsFinite(Rotation.X) && FMath::IsFinite(Rotation.Y)
			&& FMath::IsFinite(Rotation.Z) && FMath::IsFinite(Rotation.W);
	}

	// 查询期间复用的线程局部句柄缓存：仅首次/容量增长时分配，物理步内零堆分配。
	thread_local TArray<Chaos::FConstPhysicsObjectHandle> GPhysicsObjectScratch;

	TArrayView<const Chaos::FConstPhysicsObjectHandle> BuildObjectView(
		const TArray<FCirrovaPhysicsObjectRef>& Objects
	)
	{
		GPhysicsObjectScratch.Reset();
		if (GPhysicsObjectScratch.Max() < Objects.Num())
		{
			GPhysicsObjectScratch.Reserve(Objects.Num());
		}
		for (const FCirrovaPhysicsObjectRef& Object : Objects)
		{
			if (!Object.Object) { continue; }
			GPhysicsObjectScratch.Add(static_cast<const Chaos::FPhysicsObject*>(Object.Object));
		}
		return TArrayView<const Chaos::FConstPhysicsObjectHandle>(
			GPhysicsObjectScratch.GetData(),
			GPhysicsObjectScratch.Num()
		);
	}


	FCirrovaContactHit MakeContactHit(const ChaosInterface::FPTRaycastHit& Hit)
	{
		FCirrovaContactHit Out;
		Out.bHit = true;
		Out.WorldPosition = Hit.WorldPosition;
		Out.WorldNormal = Hit.WorldNormal;
		Out.Actor = FCirrovaParticleRef(Hit.Actor);
		Out.Shape = Hit.Shape;
		return Out;
	}

	FCirrovaContactHit MakeContactHit(const ChaosInterface::FPTSweepHit& Hit)
	{
		FCirrovaContactHit Out;
		Out.bHit = true;
		Out.WorldPosition = Hit.WorldPosition;
		Out.WorldNormal = Hit.WorldNormal;
		Out.Actor = FCirrovaParticleRef(Hit.Actor);
		Out.Shape = Hit.Shape;
		return Out;
	}

	/** 凸包圆柱扫掠形状缓存：按量化后的几何参数复用，物理/测试线程各自安全。 */
	struct FCirrovaConvexCylinderCacheKey
	{
		int64 RadiusMicro = 0;
		int64 HalfHeightMicro = 0;
		int64 BevelMicro = 0;
		int32 Sides = 0;

		bool operator==(const FCirrovaConvexCylinderCacheKey& Other) const
		{
			return RadiusMicro == Other.RadiusMicro
				&& HalfHeightMicro == Other.HalfHeightMicro
				&& BevelMicro == Other.BevelMicro
				&& Sides == Other.Sides;
		}
	};

	struct FCirrovaConvexCylinderCacheEntry
	{
		FCirrovaConvexCylinderCacheKey Key;
		TUniquePtr<Chaos::FConvex> Shape;
	};

	thread_local TArray<FCirrovaConvexCylinderCacheEntry> GConvexCylinderCache;

	int64 CirrovaConvQuantizeCm(const float ValueCm)
	{
		return FMath::RoundToInt64(static_cast<double>(ValueCm) * 1000.0);
	}

	Chaos::FConvex* CirrovaConvBuildConvexCylinder(
		const float RadiusCm,
		const float HalfHeightCm,
		const int32 Sides,
		const float BevelCm,
		FCirrovaConvexCylinderCacheKey& OutKey
	)
	{
		OutKey = FCirrovaConvexCylinderCacheKey();
		if (!FMath::IsFinite(RadiusCm) || !FMath::IsFinite(HalfHeightCm) || !FMath::IsFinite(BevelCm)
			|| RadiusCm <= 1.0e-3f || HalfHeightCm <= 1.0e-3f
			|| RadiusCm > MaxConvexCylinderExtentCm || HalfHeightCm > MaxConvexCylinderExtentCm)
		{
			return nullptr;
		}
		const int32 SafeSides = FMath::Clamp(Sides, 6, 64);
		const float Bevel = FMath::Clamp(BevelCm, 0.0f, FMath::Min(RadiusCm, HalfHeightCm));
		OutKey.RadiusMicro = CirrovaConvQuantizeCm(RadiusCm);
		OutKey.HalfHeightMicro = CirrovaConvQuantizeCm(HalfHeightCm);
		OutKey.BevelMicro = CirrovaConvQuantizeCm(Bevel);
		OutKey.Sides = SafeSides;

		for (const FCirrovaConvexCylinderCacheEntry& Entry : GConvexCylinderCache)
		{
			if (Entry.Key == OutKey && Entry.Shape.IsValid()) { return Entry.Shape.Get(); }
		}

		struct FRing
		{
			float Z = 0.0f;
			float Radius = 0.0f;
		};
		const float Tolerance = 1.0e-4f * FMath::Max(RadiusCm, HalfHeightCm);
		TArray<FRing> Rings;
		auto AddRing = [&Rings, Tolerance](const float Z, const float Radius)
		{
			const float SafeRadius = FMath::Max(Radius, 0.0f);
			for (const FRing& Existing : Rings)
			{
				if (FMath::Abs(Existing.Z - Z) <= Tolerance
					&& FMath::Abs(Existing.Radius - SafeRadius) <= Tolerance)
				{
					return;
				}
			}
			FRing Ring;
			Ring.Z = Z;
			Ring.Radius = SafeRadius;
			Rings.Add(Ring);
		};
		const float InnerRadius = FMath::Max(RadiusCm - Bevel, 0.0f);
		const float MidZ = FMath::Max(HalfHeightCm - Bevel, 0.0f);
		AddRing(-HalfHeightCm, InnerRadius);
		AddRing(-MidZ, RadiusCm);
		AddRing(MidZ, RadiusCm);
		AddRing(HalfHeightCm, InnerRadius);

		TArray<Chaos::FVec3f> Vertices;
		Vertices.Reserve(Rings.Num() * SafeSides);
		for (const FRing& Ring : Rings)
		{
			if (Ring.Radius <= Tolerance)
			{
				Vertices.Add(Chaos::FVec3f(0.0f, 0.0f, Ring.Z));
				continue;
			}
			for (int32 Side = 0; Side < SafeSides; ++Side)
			{
				const float Angle = 2.0f * static_cast<float>(PI) * static_cast<float>(Side)
					/ static_cast<float>(SafeSides);
				Vertices.Add(Chaos::FVec3f(
					Ring.Radius * FMath::Cos(Angle),
					Ring.Radius * FMath::Sin(Angle),
					Ring.Z
				));
			}
		}

		if (Vertices.Num() < 4) { return nullptr; }
		float MinX = TNumericLimits<float>::Max();
		float MaxX = -TNumericLimits<float>::Max();
		float MinY = TNumericLimits<float>::Max();
		float MaxY = -TNumericLimits<float>::Max();
		float MinZ = TNumericLimits<float>::Max();
		float MaxZ = -TNumericLimits<float>::Max();
		for (const Chaos::FVec3f& Vertex : Vertices)
		{
			if (!FMath::IsFinite(Vertex.X) || !FMath::IsFinite(Vertex.Y) || !FMath::IsFinite(Vertex.Z))
			{
				return nullptr;
			}
			MinX = FMath::Min(MinX, Vertex.X);
			MaxX = FMath::Max(MaxX, Vertex.X);
			MinY = FMath::Min(MinY, Vertex.Y);
			MaxY = FMath::Max(MaxY, Vertex.Y);
			MinZ = FMath::Min(MinZ, Vertex.Z);
			MaxZ = FMath::Max(MaxZ, Vertex.Z);
		}
		const float ExtentX = MaxX - MinX;
		const float ExtentY = MaxY - MinY;
		const float ExtentZ = MaxZ - MinZ;
		if (!(ExtentX > Tolerance) || !(ExtentY > Tolerance) || !(ExtentZ > Tolerance))
		{
			return nullptr;
		}

		TUniquePtr<Chaos::FConvex> Shape = MakeUnique<Chaos::FConvex>(Vertices, 0.0f);
		if (!Shape.IsValid() || Shape->NumVertices() < 4 || Shape->GetVolume() <= 1.0e-6f)
		{
			return nullptr;
		}
		const Chaos::FConvex* RawShape = Shape.Get();
		if (GConvexCylinderCache.Num() >= 16)
		{
			GConvexCylinderCache.Reset();
		}
		FCirrovaConvexCylinderCacheEntry& Entry = GConvexCylinderCache.AddDefaulted_GetRef();
		Entry.Key = OutKey;
		Entry.Shape = MoveTemp(Shape);
		return const_cast<Chaos::FConvex*>(RawShape);
	}
}

#pragma region Particle

FCirrovaParticleRef FCirrovaPhysicsAdapter::ResolveRigidParticle(IPhysicsProxyBase* Proxy)
{
	if (!Proxy) { return FCirrovaParticleRef(); }

	Chaos::FGeometryParticleHandle* Handle = nullptr;
	if (Proxy->GetType() == EPhysicsProxyType::SingleParticleProxy)
	{
		auto* ParticleProxy = static_cast<Chaos::FSingleParticlePhysicsProxy*>(Proxy);
		Handle = ParticleProxy->GetHandle_LowLevel();
	}
	else if (Proxy->GetType() == EPhysicsProxyType::ClusterUnionProxy)
	{
		auto* ClusterProxy = static_cast<Chaos::FClusterUnionPhysicsProxy*>(Proxy);
		Handle = static_cast<Chaos::FGeometryParticleHandle*>(ClusterProxy->GetParticle_Internal());
	}
	if (!Handle) { return FCirrovaParticleRef(); }
	if (!Handle->CastToRigidParticle()) { return FCirrovaParticleRef(); }
	return FCirrovaParticleRef(Handle);
}

ECirrovaObjectState FCirrovaPhysicsAdapter::GetParticleObjectState(FCirrovaParticleRef Particle)
{
	const Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (!Rigid) { return ECirrovaObjectState::Invalid; }
	switch (Rigid->ObjectState())
	{
	case Chaos::EObjectStateType::Sleeping: return ECirrovaObjectState::Sleeping;
	case Chaos::EObjectStateType::Kinematic: return ECirrovaObjectState::Kinematic;
	case Chaos::EObjectStateType::Static: return ECirrovaObjectState::Static;
	case Chaos::EObjectStateType::Dynamic: return ECirrovaObjectState::Dynamic;
	default: return ECirrovaObjectState::Invalid;
	}
}

bool FCirrovaPhysicsAdapter::IsParticleDynamic(FCirrovaParticleRef Particle)
{
	return GetParticleObjectState(Particle) == ECirrovaObjectState::Dynamic;
}

FVector FCirrovaPhysicsAdapter::GetParticleLocation(FCirrovaParticleRef Particle)
{
	const Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	return Rigid ? FVector(Rigid->GetX()) : FVector::ZeroVector;
}

FQuat FCirrovaPhysicsAdapter::GetParticleRotation(FCirrovaParticleRef Particle)
{
	const Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	return Rigid ? FQuat(Rigid->GetR()) : FQuat::Identity;
}

FVector FCirrovaPhysicsAdapter::GetParticleLinearVelocity(FCirrovaParticleRef Particle)
{
	const Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	return Rigid ? FVector(Rigid->GetV()) : FVector::ZeroVector;
}

FVector FCirrovaPhysicsAdapter::GetParticleAngularVelocity(FCirrovaParticleRef Particle)
{
	const Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	return Rigid ? FVector(Rigid->GetW()) : FVector::ZeroVector;
}

FVector FCirrovaPhysicsAdapter::GetParticleCenterOfMassLocal(FCirrovaParticleRef Particle)
{
	const Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	return Rigid ? FVector(Rigid->CenterOfMass()) : FVector::ZeroVector;
}

FVector FCirrovaPhysicsAdapter::GetParticleCenterOfMassWorld(FCirrovaParticleRef Particle)
{
	const Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (!Rigid) { return FVector::ZeroVector; }
	return FVector(Rigid->GetX() + Rigid->GetR().RotateVector(Rigid->CenterOfMass()));
}

FVector FCirrovaPhysicsAdapter::GetParticleWorldPoint(FCirrovaParticleRef Particle, const FVector& LocalPoint)
{
	const Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (!Rigid) { return LocalPoint; }
	return FVector(Rigid->GetX() + Rigid->GetR().RotateVector(Chaos::FVec3(LocalPoint)));
}

void FCirrovaPhysicsAdapter::SetParticleLocation(FCirrovaParticleRef Particle, const FVector& Location)
{
	Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (Rigid && AdapterIsFiniteVector(Location)) { Rigid->SetX(Chaos::FVec3(Location)); }
}

void FCirrovaPhysicsAdapter::SetParticleRotation(FCirrovaParticleRef Particle, const FQuat& Rotation)
{
	Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (Rigid && AdapterIsFiniteQuat(Rotation)) { Rigid->SetR(Chaos::FRotation3(Rotation)); }
}

void FCirrovaPhysicsAdapter::SetParticleLinearVelocity(FCirrovaParticleRef Particle, const FVector& Velocity)
{
	Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (Rigid && AdapterIsFiniteVector(Velocity)) { Rigid->SetV(Chaos::FVec3(Velocity)); }
}

void FCirrovaPhysicsAdapter::SetParticleAngularVelocity(FCirrovaParticleRef Particle, const FVector& AngularVelocity)
{
	Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (Rigid && AdapterIsFiniteVector(AngularVelocity)) { Rigid->SetW(Chaos::FVec3(AngularVelocity)); }
}

void FCirrovaPhysicsAdapter::AddParticleForce(FCirrovaParticleRef Particle, const FVector& Force)
{
	Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (Rigid && AdapterIsFiniteVector(Force)) { Rigid->AddForce(Chaos::FVec3(Force)); }
}

void FCirrovaPhysicsAdapter::AddParticleTorque(FCirrovaParticleRef Particle, const FVector& Torque)
{
	Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (Rigid && AdapterIsFiniteVector(Torque)) { Rigid->AddTorque(Chaos::FVec3(Torque)); }
}

void FCirrovaPhysicsAdapter::AddParticleForceAtPosition(
	FCirrovaParticleRef Particle,
	const FVector& Force,
	const FVector& Position,
	const FVector& CenterOfMassWorld
)
{
	Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (!Rigid || !AdapterIsFiniteVector(Force) || !AdapterIsFiniteVector(Position) || !AdapterIsFiniteVector(CenterOfMassWorld))
	{
		return;
	}
	const Chaos::FVec3 ForceChaos(Force);
	const Chaos::FVec3 TorqueChaos = Chaos::FVec3::CrossProduct(
		Chaos::FVec3(Position) - Chaos::FVec3(CenterOfMassWorld),
		ForceChaos
	);
	if (!FMath::IsFinite(TorqueChaos.X) || !FMath::IsFinite(TorqueChaos.Y) || !FMath::IsFinite(TorqueChaos.Z))
	{
		return;
	}
	Rigid->AddForce(ForceChaos);
	Rigid->AddTorque(TorqueChaos);
}

void FCirrovaPhysicsAdapter::WakeParticle(FCirrovaParticleRef Particle)
{
	Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (!Rigid) { return; }
	Rigid->SetSleepCounter(0);
	Rigid->SetSleeping(false);
}

void FCirrovaPhysicsAdapter::SetParticleSleepCounter(FCirrovaParticleRef Particle, const int32 SleepCounter)
{
	Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (Rigid) { Rigid->SetSleepCounter(FMath::Max(SleepCounter, 0)); }
}

void FCirrovaPhysicsAdapter::SetParticleSleepThresholdMultiplier(FCirrovaParticleRef Particle, const float Multiplier)
{
	Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (Rigid && FMath::IsFinite(Multiplier) && Multiplier >= 0.0f)
	{
		Rigid->SetSleepThresholdMultiplier(Multiplier);
	}
}

FVector FCirrovaPhysicsAdapter::RotateParticleVector(FCirrovaParticleRef Particle, const FVector& LocalVector)
{
	const Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (!Rigid) { return LocalVector; }
	return FVector(Rigid->GetR().RotateVector(Chaos::FVec3(LocalVector)));
}

FVector FCirrovaPhysicsAdapter::UnrotateParticleVector(FCirrovaParticleRef Particle, const FVector& WorldVector)
{
	const Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (!Rigid) { return WorldVector; }
	return FVector(Rigid->GetR().UnrotateVector(Chaos::FVec3(WorldVector)));
}

FVector FCirrovaPhysicsAdapter::UnrotateParticleMassFrameVector(
	FCirrovaParticleRef Particle,
	const FVector& Vector
)
{
	const Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (!Rigid) { return Vector; }
	return FVector(Rigid->RotationOfMass().UnrotateVector(Chaos::FVec3(Vector)));
}

FCirrovaParticleMassProperties FCirrovaPhysicsAdapter::GetParticleMassProperties(FCirrovaParticleRef Particle)
{
	FCirrovaParticleMassProperties Out;
	const Chaos::FPBDRigidParticleHandle* Rigid = AsRigid(Particle);
	if (!Rigid) { return Out; }
	Out.MassKg = static_cast<float>(Rigid->M());
	Out.InverseInertia = FVector(Rigid->InvI());
	Out.CenterOfMass = FVector(Rigid->CenterOfMass());
	return Out;
}

IPhysicsProxyBase* FCirrovaPhysicsAdapter::GetParticlePhysicsProxy(FCirrovaParticleRef Particle)
{
	Chaos::FGeometryParticleHandle* Geometry = AsGeometry(Particle);
	return Geometry ? Geometry->PhysicsProxy() : nullptr;
}

bool FCirrovaPhysicsAdapter::IsClusterGroundParticle(FCirrovaParticleRef Particle, FCirrovaSolverRef Solver)
{
	Chaos::FGeometryParticleHandle* HitActor = AsGeometry(Particle);
	if (!HitActor) { return false; }

	if (const Chaos::FPBDRigidClusteredParticleHandle* Clustered = HitActor->CastToClustered())
	{
		if (Clustered->Parent() != nullptr) { return true; }
	}

	Chaos::FPhysicsSolver* SolverPtr = AsSolver(Solver);
	if (!SolverPtr) { return false; }
	Chaos::FPBDRigidsEvolution* Evolution = SolverPtr->GetEvolution();
	if (!Evolution) { return false; }

	Chaos::FClusterUnionManager& ClusterManager =
		Evolution->GetRigidClustering().GetClusterUnionManager();
	if (const Chaos::FPBDRigidParticleHandle* HitRigid = HitActor->CastToRigidParticle())
	{
		if (ClusterManager.FindClusterUnionFromParticle(HitRigid) != nullptr) { return true; }
	}
	Chaos::FPBDRigidClusteredParticleHandle* Clustered = HitActor->CastToClustered();
	return Clustered != nullptr && ClusterManager.IsClusterUnionParticle(Clustered);
}

#pragma endregion

#pragma region ProxyAndSolver

int32 FCirrovaPhysicsAdapter::GetPhysicsProxyType(IPhysicsProxyBase* Proxy)
{
	return Proxy ? static_cast<int32>(Proxy->GetType()) : -1;
}

bool FCirrovaPhysicsAdapter::IsSingleParticleProxy(IPhysicsProxyBase* Proxy)
{
	return Proxy && Proxy->GetType() == EPhysicsProxyType::SingleParticleProxy;
}

bool FCirrovaPhysicsAdapter::IsClusterUnionProxy(IPhysicsProxyBase* Proxy)
{
	return Proxy && Proxy->GetType() == EPhysicsProxyType::ClusterUnionProxy;
}

FCirrovaPhysicsObjectRef FCirrovaPhysicsAdapter::GetPhysicsObjectFromProxy(IPhysicsProxyBase* Proxy)
{
	if (!Proxy) { return FCirrovaPhysicsObjectRef(); }
	if (Proxy->GetType() == EPhysicsProxyType::SingleParticleProxy)
	{
		auto* ParticleProxy = static_cast<Chaos::FSingleParticlePhysicsProxy*>(Proxy);
		return FCirrovaPhysicsObjectRef(ParticleProxy->GetPhysicsObject());
	}
	if (Proxy->GetType() == EPhysicsProxyType::ClusterUnionProxy)
	{
		auto* ClusterProxy = static_cast<Chaos::FClusterUnionPhysicsProxy*>(Proxy);
		return FCirrovaPhysicsObjectRef(ClusterProxy->GetPhysicsObjectHandle());
	}
	return FCirrovaPhysicsObjectRef();
}

FCirrovaPhysicsObjectRef FCirrovaPhysicsAdapter::GetClusterUnionRootPhysicsObject(
	const UClusterUnionComponent* ClusterUnion
)
{
	if (!ClusterUnion) { return FCirrovaPhysicsObjectRef(); }
	return FCirrovaPhysicsObjectRef(ClusterUnion->GetPhysicsObjectById(0));
}

IPhysicsProxyBase* FCirrovaPhysicsAdapter::GetPhysicsObjectProxy(FCirrovaPhysicsObjectRef Object)
{
	Chaos::FPhysicsObject* Raw = AsPhysicsObject(Object);
	return Raw ? Raw->PhysicsProxy() : nullptr;
}

IPhysicsProxyBase* FCirrovaPhysicsAdapter::GetClusterUnionRootProxy(const UClusterUnionComponent* ClusterUnion)
{
	return GetPhysicsObjectProxy(GetClusterUnionRootPhysicsObject(ClusterUnion));
}

IPhysicsProxyBase* FCirrovaPhysicsAdapter::GetBodyInstancePhysicsProxy(const FBodyInstance* BodyInstance)
{
	return BodyInstance ? static_cast<IPhysicsProxyBase*>(BodyInstance->GetPhysicsActor()) : nullptr;
}

FCirrovaSolverRef FCirrovaPhysicsAdapter::GetSolverFromProxy(IPhysicsProxyBase* Proxy)
{
	return FCirrovaSolverRef(
		Proxy ? static_cast<void*>(Proxy->GetSolver<Chaos::FPhysicsSolver>()) : nullptr
	);
}

FCirrovaSolverRef FCirrovaPhysicsAdapter::GetSolverFromScene(FCirrovaPhysSceneRef Scene)
{
	FPhysScene_Chaos* PhysScene = AsPhysScene(Scene);
	return FCirrovaSolverRef(PhysScene ? static_cast<void*>(PhysScene->GetSolver()) : nullptr);
}

FCirrovaPhysSceneRef FCirrovaPhysicsAdapter::GetWorldPhysicsScene(UWorld* World)
{
	return FCirrovaPhysSceneRef(World ? static_cast<void*>(World->GetPhysicsScene()) : nullptr);
}

float FCirrovaPhysicsAdapter::GetSolverAsyncDeltaTime(FCirrovaSolverRef Solver)
{
	const Chaos::FPhysicsSolver* SolverPtr = AsSolver(Solver);
	return SolverPtr ? static_cast<float>(SolverPtr->GetAsyncDeltaTime()) : 0.0f;
}

bool FCirrovaPhysicsAdapter::IsResimulating(FCirrovaSolverRef Solver)
{
	Chaos::FPhysicsSolver* SolverPtr = AsSolver(Solver);
	if (!SolverPtr) { return false; }
	if (Chaos::FPBDRigidsEvolution* Evolution = SolverPtr->GetEvolution())
	{
		return Evolution->IsResimming();
	}
	return false;
}

int32 FCirrovaPhysicsAdapter::GetSolverPositionIterations(FCirrovaSolverRef Solver)
{
	Chaos::FPhysicsSolver* SolverPtr = AsSolver(Solver);
	if (!SolverPtr) { return 0; }
	Chaos::FPBDRigidsEvolution* Evolution = SolverPtr->GetEvolution();
	return Evolution ? FMath::Max(Evolution->GetNumPositionIterations(), 1) : 0;
}

float FCirrovaPhysicsAdapter::GetPhysicsResultsTime(FCirrovaPhysSceneRef Scene)
{
	FPhysScene_Chaos* PhysScene = AsPhysScene(Scene);
	if (!PhysScene || !PhysScene->GetSolver()) { return 0.0f; }
	return static_cast<float>(PhysScene->GetSolver()->GetPhysicsResultsTime_External());
}

FVector FCirrovaPhysicsAdapter::GetWorldGravityMps2(const UWorld* World)
{
	FVector Gravity = World
		? FVector(0.0f, 0.0f, World->GetGravityZ() * 0.01f)
		: FVector(0.0f, 0.0f, -9.8f);
	if (!FMath::IsFinite(Gravity.X) || !FMath::IsFinite(Gravity.Y)
		|| !FMath::IsFinite(Gravity.Z))
	{
		Gravity = FVector(0.0f, 0.0f, -9.8f);
	}
	return Gravity;
}

bool FCirrovaPhysicsAdapter::IsNetworkPhysicsPredictionEnabled()
{
	return Chaos::FPhysicsSolverBase::IsNetworkPhysicsPredictionEnabled();
}

void FCirrovaPhysicsAdapter::EnqueueSolverCommand(FCirrovaSolverRef Solver, TUniqueFunction<void()> Command)
{
	Chaos::FPhysicsSolver* SolverPtr = AsSolver(Solver);
	if (SolverPtr)
	{
		SolverPtr->EnqueueCommandImmediate(MoveTemp(Command));
	}
}

FCirrovaAsyncCallback* FCirrovaPhysicsAdapter::CreateAsyncCallback(FCirrovaSolverRef Solver)
{
	Chaos::FPhysicsSolver* SolverPtr = AsSolver(Solver);
	return SolverPtr
		? SolverPtr->CreateAndRegisterSimCallbackObject_External<FCirrovaAsyncCallback>()
		: nullptr;
}

void FCirrovaPhysicsAdapter::UnregisterAsyncCallback(
	FCirrovaSolverRef Solver,
	FCirrovaAsyncCallback* Callback
)
{
	Chaos::FPhysicsSolver* SolverPtr = AsSolver(Solver);
	if (SolverPtr && Callback)
	{
		SolverPtr->UnregisterAndFreeSimCallbackObject_External(Callback);
	}
}

FDelegateHandle FCirrovaPhysicsAdapter::BindPhysScenePreTick(
	FCirrovaPhysSceneRef Scene,
	UObject* Owner,
	TFunction<void(float)> Callback
)
{
	FPhysScene_Chaos* PhysScene = AsPhysScene(Scene);
	if (!PhysScene) { return FDelegateHandle(); }
	return PhysScene->OnPhysScenePreTick.AddWeakLambda(
		Owner,
		[Callback = MoveTemp(Callback)](FPhysScene_Chaos*, float DeltaTime)
		{
			Callback(DeltaTime);
		}
	);
}

FDelegateHandle FCirrovaPhysicsAdapter::BindPhysScenePostTick(
	FCirrovaPhysSceneRef Scene,
	UObject* Owner,
	TFunction<void()> Callback
)
{
	FPhysScene_Chaos* PhysScene = AsPhysScene(Scene);
	if (!PhysScene) { return FDelegateHandle(); }
	return PhysScene->OnPhysScenePostTick.AddWeakLambda(
		Owner,
		[Callback = MoveTemp(Callback)](FChaosScene*)
		{
			Callback();
		}
	);
}

void FCirrovaPhysicsAdapter::UnbindPhysScenePreTick(FCirrovaPhysSceneRef Scene, FDelegateHandle Handle)
{
	if (FPhysScene_Chaos* PhysScene = AsPhysScene(Scene))
	{
		PhysScene->OnPhysScenePreTick.Remove(Handle);
	}
}

void FCirrovaPhysicsAdapter::UnbindPhysScenePostTick(FCirrovaPhysSceneRef Scene, FDelegateHandle Handle)
{
	if (FPhysScene_Chaos* PhysScene = AsPhysScene(Scene))
	{
		PhysScene->OnPhysScenePostTick.Remove(Handle);
	}
}

bool FCirrovaPhysicsAdapter::RegisterWheelFrictionContainer(
	FCirrovaSolverRef Solver,
	FCirrovaWheelFrictionConstraints& Container
)
{
	Chaos::FPhysicsSolver* SolverPtr = AsSolver(Solver);
	if (!SolverPtr) { return false; }
	Chaos::FPBDRigidsEvolution* Evolution = SolverPtr->GetEvolution();
	if (!Evolution) { return false; }
	Container.SetIslandManager(&Evolution->GetIslandManager());
	Evolution->AddConstraintContainer(Container, 0);
	return true;
}

bool FCirrovaPhysicsAdapter::RegisterStabilityContainer(
	FCirrovaSolverRef Solver,
	FCirrovaVehicleStabilityConstraints& Container
)
{
	Chaos::FPhysicsSolver* SolverPtr = AsSolver(Solver);
	if (!SolverPtr) { return false; }
	Chaos::FPBDRigidsEvolution* Evolution = SolverPtr->GetEvolution();
	if (!Evolution) { return false; }
	Container.SetIslandManager(&Evolution->GetIslandManager());
	Evolution->AddConstraintContainer(Container, 0);
	return true;
}

FCirrovaSolverBodyRef FCirrovaPhysicsAdapter::ResolveSolverBody(
	void* SolverBodyContainer,
	FCirrovaParticleRef Particle
)
{
	Chaos::FSolverBodyContainer* Container =
		static_cast<Chaos::FSolverBodyContainer*>(SolverBodyContainer);
	Chaos::FGeometryParticleHandle* Geometry = AsGeometry(Particle);
	if (!Container || !Geometry) { return FCirrovaSolverBodyRef(); }

	const Chaos::FGenericParticleHandle Generic(Geometry);
	const int32 Index = Generic->SolverBodyIndex();
	if (Index < 0 || Index >= Container->Num()) { return FCirrovaSolverBodyRef(); }
	if (Container->GetParticle(Index) != Geometry) { return FCirrovaSolverBodyRef(); }
	return FCirrovaSolverBodyRef(&Container->GetSolverBody(Index));
}

#pragma endregion

#pragma region Query

bool FCirrovaPhysicsAdapter::LineTrace(
	const TArray<FCirrovaPhysicsObjectRef>& Objects,
	const FVector& Start,
	const FVector& End,
	const bool bTraceComplex,
	FCirrovaContactHit& OutHit
)
{
	OutHit = FCirrovaContactHit();
	if (Objects.IsEmpty() || !AdapterIsFiniteVector(Start) || !AdapterIsFiniteVector(End)) { return false; }

	const TArrayView<const Chaos::FConstPhysicsObjectHandle> View = BuildObjectView(Objects);
	if (View.Num() == 0) { return false; }
	Chaos::FReadPhysicsObjectInterface_Internal ReadInterface =
		Chaos::FPhysicsObjectInternalInterface::GetRead();
	Chaos::FPhysicsObjectCollisionInterface_Internal CollisionInterface{ReadInterface};

	ChaosInterface::FPTRaycastHit Hit;
	if (!CollisionInterface.LineTrace(View, Start, End, bTraceComplex, Hit)) { return false; }
	OutHit = MakeContactHit(Hit);
	return true;
}

bool FCirrovaPhysicsAdapter::SphereSweep(
	const TArray<FCirrovaPhysicsObjectRef>& Objects,
	const FVector& StartOrigin,
	const FVector& EndPosition,
	const float RadiusCm,
	const bool bTraceComplex,
	FCirrovaContactHit& OutHit
)
{
	OutHit = FCirrovaContactHit();
	if (Objects.IsEmpty() || !FMath::IsFinite(RadiusCm) || RadiusCm <= 0.0f
		|| !AdapterIsFiniteVector(StartOrigin) || !AdapterIsFiniteVector(EndPosition))
	{
		return false;
	}

	const TArrayView<const Chaos::FConstPhysicsObjectHandle> View = BuildObjectView(Objects);
	if (View.Num() == 0) { return false; }
	Chaos::FReadPhysicsObjectInterface_Internal ReadInterface =
		Chaos::FPhysicsObjectInternalInterface::GetRead();
	Chaos::FPhysicsObjectCollisionInterface_Internal CollisionInterface{ReadInterface};

	const Chaos::FSphere Probe(Chaos::FVec3(0.0f, 0.0f, 0.0f), RadiusCm);
	Chaos::FSweepParameters SweepParameters;
	SweepParameters.bSweepComplex = bTraceComplex;
	ChaosInterface::FPTSweepHit SweepHit;
	if (!CollisionInterface.ShapeSweep(
		View,
		Probe,
		FTransform(FQuat::Identity, StartOrigin),
		EndPosition,
		SweepParameters,
		SweepHit))
	{
		return false;
	}
	OutHit = MakeContactHit(SweepHit);
	return true;
}

bool FCirrovaPhysicsAdapter::ConvexCylinderSweep(
	const TArray<FCirrovaPhysicsObjectRef>& Objects,
	const FTransform& StartTransform,
	const FVector& EndPosition,
	const float RadiusCm,
	const float HalfHeightCm,
	const bool bTraceComplex,
	FCirrovaContactHit& OutHit
)
{
	OutHit = FCirrovaContactHit();
	if (Objects.IsEmpty() || !FMath::IsFinite(RadiusCm) || !FMath::IsFinite(HalfHeightCm)
		|| RadiusCm <= 0.0f || HalfHeightCm <= 0.0f
		|| !AdapterIsFiniteVector(StartTransform.GetLocation()) || !AdapterIsFiniteQuat(StartTransform.GetRotation())
		|| !AdapterIsFiniteVector(EndPosition))
	{
		return false;
	}

	const TArrayView<const Chaos::FConstPhysicsObjectHandle> View = BuildObjectView(Objects);
	if (View.Num() == 0) { return false; }
	Chaos::FReadPhysicsObjectInterface_Internal ReadInterface =
		Chaos::FPhysicsObjectInternalInterface::GetRead();
	Chaos::FPhysicsObjectCollisionInterface_Internal CollisionInterface{ReadInterface};

	const Chaos::FCylinder Probe(
		Chaos::FVec3(0.0f, 0.0f, -HalfHeightCm),
		Chaos::FVec3(0.0f, 0.0f, HalfHeightCm),
		RadiusCm
	);
	Chaos::FSweepParameters SweepParameters;
	SweepParameters.bSweepComplex = bTraceComplex;
	ChaosInterface::FPTSweepHit SweepHit;
	if (!CollisionInterface.ShapeSweep(
		View,
		Probe,
		StartTransform,
		EndPosition,
		SweepParameters,
		SweepHit))
	{
		return false;
	}
	OutHit = MakeContactHit(SweepHit);
	return true;
}

bool FCirrovaPhysicsAdapter::ConvexHullCylinderSweep(
	const TArray<FCirrovaPhysicsObjectRef>& Objects,
	const FTransform& StartTransform,
	const FVector& EndPosition,
	const float RadiusCm,
	const float HalfHeightCm,
	const int32 Sides,
	const float BevelFraction,
	const bool bTraceComplex,
	FCirrovaContactHit& OutHit,
	bool& bOutDegraded
)
{
	OutHit = FCirrovaContactHit();
	bOutDegraded = false;
	if (!FMath::IsFinite(RadiusCm) || !FMath::IsFinite(HalfHeightCm)
		|| RadiusCm <= 1.0e-3f || HalfHeightCm <= 1.0e-3f
		|| RadiusCm > MaxConvexCylinderExtentCm || HalfHeightCm > MaxConvexCylinderExtentCm)
	{
		bOutDegraded = true;
		return false;
	}
	if (!AdapterIsFiniteVector(StartTransform.GetLocation()) || !AdapterIsFiniteQuat(StartTransform.GetRotation())
		|| !AdapterIsFiniteVector(EndPosition))
	{
		return false;
	}
	const float Fraction = FMath::IsFinite(BevelFraction)
		? FMath::Clamp(BevelFraction, 0.0f, 1.0f)
		: 0.1f;
	const float BevelCm = Fraction * FMath::Min(RadiusCm, HalfHeightCm);
	FCirrovaConvexCylinderCacheKey Key;
	const Chaos::FConvex* Shape = CirrovaConvBuildConvexCylinder(
		RadiusCm,
		HalfHeightCm,
		Sides,
		BevelCm,
		Key
	);
	if (!Shape)
	{
		bOutDegraded = true;
		return false;
	}
	if (Objects.IsEmpty()) { return false; }

	const TArrayView<const Chaos::FConstPhysicsObjectHandle> View = BuildObjectView(Objects);
	if (View.Num() == 0) { return false; }
	Chaos::FReadPhysicsObjectInterface_Internal ReadInterface =
		Chaos::FPhysicsObjectInternalInterface::GetRead();
	Chaos::FPhysicsObjectCollisionInterface_Internal CollisionInterface{ReadInterface};

	Chaos::FSweepParameters SweepParameters;
	SweepParameters.bSweepComplex = bTraceComplex;
	ChaosInterface::FPTSweepHit SweepHit;
	if (!CollisionInterface.ShapeSweep(
		View,
		*Shape,
		StartTransform,
		EndPosition,
		SweepParameters,
		SweepHit))
	{
		return false;
	}
	OutHit = MakeContactHit(SweepHit);
	return true;
}

void FCirrovaPhysicsAdapter::ResolveSurfaceFriction(
	const FCirrovaContactHit& Hit,
	const float DefaultFriction,
	float& OutFriction,
	float& OutStaticFriction
)
{
	const float SafeDefault = AdapterSanitizeFriction(DefaultFriction, 1.0f);
	OutFriction = SafeDefault;
	OutStaticFriction = SafeDefault;
	const Chaos::FPerShapeData* Shape = static_cast<const Chaos::FPerShapeData*>(Hit.Shape);
	if (!Shape) { return; }

	const Chaos::FMaterialHandle& Handle = Shape->GetMaterial(0);
	const Chaos::FChaosPhysicsMaterial* Material = Handle.Get();
	if (!Material) { return; }

	OutFriction = AdapterSanitizeFriction(Material->Friction, SafeDefault);
	OutStaticFriction = Material->StaticFriction > 0.0f
		? AdapterSanitizeFriction(Material->StaticFriction, OutFriction)
		: OutFriction;
	OutStaticFriction = FMath::Max(OutStaticFriction, OutFriction);
}

#pragma endregion

#pragma region Suspension

bool FCirrovaPhysicsAdapter::CreateSuspensionConstraint(
	FCirrovaPhysicsObjectRef PhysicsObject,
	const FVector& WheelRestLocation,
	FCirrovaSuspensionConstraintRef& OutConstraint
)
{
	OutConstraint = FCirrovaSuspensionConstraintRef();
	Chaos::FPhysicsObject* RawObject = AsPhysicsObject(PhysicsObject);
	if (!RawObject || !AdapterIsFiniteVector(WheelRestLocation)) { return false; }
	const FPhysicsConstraintHandle Handle = FPhysicsInterface::CreateSuspension(RawObject, WheelRestLocation);
	if (!Handle.IsValid()) { return false; }
	OutConstraint = FCirrovaSuspensionConstraintRef(
		static_cast<void*>(static_cast<Chaos::FSuspensionConstraint*>(Handle.Constraint))
	);
	return true;
}

bool FCirrovaPhysicsAdapter::IsValidSuspensionConstraint(FCirrovaSuspensionConstraintRef Constraint)
{
	return AsSuspensionConstraint(Constraint) != nullptr;
}

ECirrovaPhysicsLockResult FCirrovaPhysicsAdapter::LockPhysicsObjectWrite(
	FCirrovaPhysicsObjectRef PhysicsObject,
	TFunctionRef<void()> Body
)
{
	Chaos::FPhysicsObject* RawObject = AsPhysicsObject(PhysicsObject);
	if (!RawObject) { return ECirrovaPhysicsLockResult::NotReady; }
	FChaosScene* Scene = FPhysicsObjectExternalInterface::GetScene(RawObject);
	if (!Scene) { return ECirrovaPhysicsLockResult::NoScene; }
	FLockedWritePhysicsObjectExternalInterface Interface = FPhysicsObjectExternalInterface::LockWrite(Scene);
	if (!Interface->GetParticle(RawObject)) { return ECirrovaPhysicsLockResult::NotReady; }
	Body();
	return ECirrovaPhysicsLockResult::Ready;
}

void FCirrovaPhysicsAdapter::ConfigureSuspensionConstraint(
	FCirrovaSolverRef Solver,
	FCirrovaSuspensionConstraintRef Constraint,
	const float SpringStiffnessBase,
	const float SpringDampingBase,
	const float SolverDeltaTime,
	const float CompressionTravelCm,
	const FVector& Axis
)
{
	Chaos::FSuspensionConstraint* ConstraintPtr = AsSuspensionConstraint(Constraint);
	if (!ConstraintPtr) { return; }

	ConstraintPtr->SetHardstopStiffness(1.0f);
	ConstraintPtr->SetHardstopVelocityCompensation(1.0f);
	ConstraintPtr->SetSpringPreload(0.0f);

	int32 PositionIterations = 4;
	Chaos::FPhysicsSolver* SolverPtr = AsSolver(Solver);
	if (SolverPtr)
	{
		if (Chaos::FPBDRigidsEvolution* Evolution = SolverPtr->GetEvolution())
		{
			PositionIterations = FMath::Max(Evolution->GetNumPositionIterations(), 1);
		}
	}
	const float IterationScale = 1.0f / static_cast<float>(PositionIterations);
	const float SafeDeltaTime = SanitizeNonNegative(SolverDeltaTime);
	const float ScaledStiffness = SanitizeNonNegative(SpringStiffnessBase) * IterationScale;
	const float ScaledDamping = SanitizeNonNegative(SpringDampingBase) * SafeDeltaTime * IterationScale;
	ConstraintPtr->SetSpringStiffness(FMath::IsFinite(ScaledStiffness) ? ScaledStiffness : 0.0f);
	ConstraintPtr->SetSpringDamping(FMath::IsFinite(ScaledDamping) ? ScaledDamping : 0.0f);
	ConstraintPtr->SetMinLength(-SanitizeNonNegative(CompressionTravelCm));
	ConstraintPtr->SetMaxLength(0.0f);
	const bool bValidAxis = AdapterIsFiniteVector(Axis) && Axis.SizeSquared() > KINDA_SMALL_NUMBER;
	ConstraintPtr->SetAxis(bValidAxis
		? Chaos::FVec3(Axis.X, Axis.Y, Axis.Z)
		: Chaos::FVec3(0.0f, 0.0f, 1.0f));
}

void FCirrovaPhysicsAdapter::ReleaseSuspensionConstraint(
	FCirrovaPhysSceneRef Scene,
	FCirrovaSuspensionConstraintRef& Constraint
)
{
	if (Constraint.IsValid() && Scene.IsValid())
	{
		FPhysicsConstraintHandle Handle;
		Handle.Constraint = static_cast<Chaos::FConstraintBase*>(Constraint.Constraint);
		if (Handle.IsValid())
		{
			FPhysicsConstraintHandle HandleCopy = Handle;
			FPhysicsCommand::ExecuteWrite(
				Handle,
				[HandleCopy](const FPhysicsConstraintHandle&) mutable
				{
					FPhysicsInterface::ReleaseConstraint(HandleCopy);
				}
			);
		}
	}
	Constraint = FCirrovaSuspensionConstraintRef();
}

void FCirrovaPhysicsAdapter::SetSuspensionConstraintTarget(
	FCirrovaSolverRef Solver,
	FCirrovaSuspensionConstraintRef Constraint,
	const FVector& TargetPosition,
	const FVector& Normal,
	const bool bEnabled,
	IPhysicsProxyBase* GroundProxy
)
{
	Chaos::FPhysicsSolver* SolverPtr = AsSolver(Solver);
	Chaos::FSuspensionConstraint* ConstraintPtr = AsSuspensionConstraint(Constraint);
	if (!SolverPtr || !ConstraintPtr || !AdapterIsFiniteVector(TargetPosition) || !AdapterIsFiniteVector(Normal)
		|| Normal.SizeSquared() <= KINDA_SMALL_NUMBER)
	{
		return;
	}
	SolverPtr->SetSuspensionTarget(ConstraintPtr, TargetPosition, Normal, bEnabled, GroundProxy);
}

bool FCirrovaPhysicsAdapter::UpdateSuspensionConstraint(
	FCirrovaSolverRef Solver,
	FCirrovaSuspensionConstraintRef Constraint,
	const int32 PositionIterations,
	const float EffectiveStiffness,
	const float EffectiveDamping,
	const float SolverDeltaTime,
	FCirrovaSuspensionResults& OutResults
)
{
	OutResults = FCirrovaSuspensionResults();
	Chaos::FPhysicsSolver* SolverPtr = AsSolver(Solver);
	Chaos::FSuspensionConstraint* ConstraintPtr = AsSuspensionConstraint(Constraint);
	if (!SolverPtr || !ConstraintPtr) { return false; }
	Chaos::FPBDRigidsEvolution* Evolution = SolverPtr->GetEvolution();
	if (!Evolution) { return false; }

	Chaos::FSuspensionConstraintPhysicsProxy* Proxy =
		ConstraintPtr->GetProxy<Chaos::FSuspensionConstraintPhysicsProxy>();
	Chaos::FPBDSuspensionConstraintHandle* Handle = Proxy ? Proxy->GetHandle() : nullptr;
	if (!Handle) { return false; }

	Chaos::FPBDSuspensionConstraints& Container = Evolution->GetSuspensionConstraints();
	const int32 Index = Handle->GetConstraintIndex();
	if (Index < 0 || Index >= Container.NumConstraints()) { return false; }

	const float IterationScale = 1.0f / static_cast<float>(FMath::Max(PositionIterations, 1));
	const float SafeDeltaTime = SanitizeNonNegative(SolverDeltaTime);
	const float ScaledStiffness = SanitizeNonNegative(EffectiveStiffness) * IterationScale;
	const float ScaledDamping = SanitizeNonNegative(EffectiveDamping) * SafeDeltaTime * IterationScale;
	Chaos::FPBDSuspensionSettings Settings = Container.GetSettings(Index);
	Settings.SpringStiffness = FMath::IsFinite(ScaledStiffness) ? ScaledStiffness : 0.0f;
	Settings.SpringDamping = FMath::IsFinite(ScaledDamping) ? ScaledDamping : 0.0f;
	Container.SetSettings(Index, Settings);

	const Chaos::FPBDSuspensionResults& Results = Container.GetResults(Index);
	OutResults.Length = Results.Length;
	OutResults.NetPushOut = FVector(
		static_cast<float>(Results.NetPushOut.X),
		static_cast<float>(Results.NetPushOut.Y),
		static_cast<float>(Results.NetPushOut.Z)
	);
	OutResults.HardStopNetPushOut = FVector(
		static_cast<float>(Results.HardStopNetPushOut.X),
		static_cast<float>(Results.HardStopNetPushOut.Y),
		static_cast<float>(Results.HardStopNetPushOut.Z)
	);
	return true;
}

#pragma endregion

#pragma region ConstraintContainer

bool FCirrovaPhysicsAdapter::IsWheelConstraintBoundToParticle(
	const FCirrovaWheelFrictionConstraints& Container,
	const int32 ConstraintIndex,
	FCirrovaParticleRef Particle
)
{
	return Container.IsBoundToParticle(ConstraintIndex, AsGeometryConst(Particle));
}

int32 FCirrovaPhysicsAdapter::AcquireWheelConstraint(
	FCirrovaWheelFrictionConstraints& Container,
	FCirrovaParticleRef Particle,
	const int32 VehicleId
)
{
	return Container.AcquireConstraint(AsGeometry(Particle), VehicleId);
}

bool FCirrovaPhysicsAdapter::IsStabilityConstraintBoundToParticle(
	const FCirrovaVehicleStabilityConstraints& Container,
	const int32 ConstraintIndex,
	FCirrovaParticleRef Particle
)
{
	return Container.IsBoundToParticle(ConstraintIndex, AsGeometryConst(Particle));
}

int32 FCirrovaPhysicsAdapter::AcquireStabilityConstraint(
	FCirrovaVehicleStabilityConstraints& Container,
	FCirrovaParticleRef Particle,
	const int32 VehicleId
)
{
	return Container.AcquireConstraint(AsGeometry(Particle), VehicleId);
}

void FCirrovaPhysicsAdapter::SetWheelFrictionGeometry(
	FCirrovaWheelFrictionSettings& Settings,
	const FVector& ContactPoint,
	const bool bHasForceApplicationPoint,
	const FVector& ForceApplicationPoint,
	const FVector& LongitudinalAxis,
	const FVector& LateralAxis,
	FCirrovaParticleRef GroundParticle,
	const FVector& GroundVelocity
)
{
	Settings.ContactPoint = Chaos::FVec3(ContactPoint.X, ContactPoint.Y, ContactPoint.Z);
	Settings.bHasForceApplicationPoint = bHasForceApplicationPoint;
	if (bHasForceApplicationPoint)
	{
		Settings.ForceApplicationPoint = Chaos::FVec3(
			ForceApplicationPoint.X,
			ForceApplicationPoint.Y,
			ForceApplicationPoint.Z
		);
	}
	Settings.LongitudinalAxis = Chaos::FVec3(LongitudinalAxis.X, LongitudinalAxis.Y, LongitudinalAxis.Z);
	Settings.LateralAxis = Chaos::FVec3(LateralAxis.X, LateralAxis.Y, LateralAxis.Z);
	Settings.GroundParticle = AsGeometry(GroundParticle);
	Settings.GroundVelocity = Chaos::FVec3(GroundVelocity.X, GroundVelocity.Y, GroundVelocity.Z);
}

void FCirrovaPhysicsAdapter::SetStabilitySettings(
	FCirrovaVehicleStabilitySettings& Settings,
	const bool bEnabled,
	const FVector& WorldUp,
	const FVector& VehicleUp,
	const float MaxPitchRollCos
)
{
	Settings.bEnabled = bEnabled;
	Settings.WorldUp = Chaos::FVec3(WorldUp.X, WorldUp.Y, WorldUp.Z);
	Settings.VehicleUp = Chaos::FVec3(VehicleUp.X, VehicleUp.Y, VehicleUp.Z);
	Settings.MaxPitchRollCos = MaxPitchRollCos;
}

#pragma endregion

#pragma region TestSupport

void FCirrovaPhysicsAdapter::SetPrimitivePhysicsObjectBodyIndex(
	UPrimitiveComponent* Component,
	const int32 BodyIndex
)
{
	if (!Component) { return; }
	if (Chaos::FPhysicsObject* Object = Component->GetPhysicsObjectById(0))
	{
		Object->SetBodyIndex(BodyIndex);
	}
}

#pragma endregion
