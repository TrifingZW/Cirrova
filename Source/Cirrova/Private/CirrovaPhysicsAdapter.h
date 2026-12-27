#pragma once

#include "CoreMinimal.h"
#include "Chaos/SimCallbackInput.h"
#include "Chaos/SimCallbackObject.h"

class IPhysicsProxyBase;
class UObject;
class UWorld;
class UPrimitiveComponent;
class UClusterUnionComponent;
struct FBodyInstance;
class FCirrovaWheelFrictionConstraints;
class FCirrovaVehicleStabilityConstraints;
class FCirrovaAsyncCallback;
struct FCirrovaWheelFrictionSettings;
struct FCirrovaVehicleStabilitySettings;

/**
 * 不透明粒子句柄（底层为 Chaos 粒子句柄）。
 *
 * 仅保存地址用于有效性与身份比较；所有读写都经 FCirrovaPhysicsAdapter 完成，
 * 业务代码无需包含 Chaos 私有头。
 */
struct FCirrovaParticleRef
{
	void* Handle = nullptr;

	FCirrovaParticleRef() = default;
	explicit FCirrovaParticleRef(void* InHandle) : Handle(InHandle) {}

	bool IsValid() const { return Handle != nullptr; }
	explicit operator bool() const { return Handle != nullptr; }
	bool operator==(const FCirrovaParticleRef& Other) const { return Handle == Other.Handle; }
	bool operator!=(const FCirrovaParticleRef& Other) const { return Handle != Other.Handle; }
	bool operator==(std::nullptr_t) const { return Handle == nullptr; }
	bool operator!=(std::nullptr_t) const { return Handle != nullptr; }
};

/** 不透明物理对象句柄（底层为 Chaos 物理对象指针）。 */
struct FCirrovaPhysicsObjectRef
{
	const void* Object = nullptr;

	FCirrovaPhysicsObjectRef() = default;
	explicit FCirrovaPhysicsObjectRef(const void* InObject) : Object(InObject) {}

	bool IsValid() const { return Object != nullptr; }
	explicit operator bool() const { return Object != nullptr; }
	bool operator==(const FCirrovaPhysicsObjectRef& Other) const { return Object == Other.Object; }
	bool operator!=(const FCirrovaPhysicsObjectRef& Other) const { return Object != Other.Object; }
	bool operator==(std::nullptr_t) const { return Object == nullptr; }
	bool operator!=(std::nullptr_t) const { return Object != nullptr; }
};

inline uint32 GetTypeHash(const FCirrovaPhysicsObjectRef& Ref)
{
	return PointerHash(Ref.Object);
}

/** 不透明原生悬挂约束句柄。 */
struct FCirrovaSuspensionConstraintRef
{
	void* Constraint = nullptr;

	FCirrovaSuspensionConstraintRef() = default;
	explicit FCirrovaSuspensionConstraintRef(void* InConstraint) : Constraint(InConstraint) {}

	bool IsValid() const { return Constraint != nullptr; }
	explicit operator bool() const { return Constraint != nullptr; }
	bool operator==(const FCirrovaSuspensionConstraintRef& Other) const { return Constraint == Other.Constraint; }
	bool operator!=(const FCirrovaSuspensionConstraintRef& Other) const { return Constraint != Other.Constraint; }
	bool operator==(std::nullptr_t) const { return Constraint == nullptr; }
	bool operator!=(std::nullptr_t) const { return Constraint != nullptr; }
};

/** 不透明求解器句柄。 */
struct FCirrovaSolverRef
{
	void* Solver = nullptr;

	FCirrovaSolverRef() = default;
	explicit FCirrovaSolverRef(void* InSolver) : Solver(InSolver) {}

	bool IsValid() const { return Solver != nullptr; }
	explicit operator bool() const { return Solver != nullptr; }
	bool operator==(const FCirrovaSolverRef& Other) const { return Solver == Other.Solver; }
	bool operator!=(const FCirrovaSolverRef& Other) const { return Solver != Other.Solver; }
	bool operator==(std::nullptr_t) const { return Solver == nullptr; }
	bool operator!=(std::nullptr_t) const { return Solver != nullptr; }
};

/** 不透明物理场景句柄。 */
struct FCirrovaPhysSceneRef
{
	void* Scene = nullptr;

	FCirrovaPhysSceneRef() = default;
	explicit FCirrovaPhysSceneRef(void* InScene) : Scene(InScene) {}

	bool IsValid() const { return Scene != nullptr; }
	explicit operator bool() const { return Scene != nullptr; }
	bool operator==(const FCirrovaPhysSceneRef& Other) const { return Scene == Other.Scene; }
	bool operator!=(const FCirrovaPhysSceneRef& Other) const { return Scene != Other.Scene; }
	bool operator==(std::nullptr_t) const { return Scene == nullptr; }
	bool operator!=(std::nullptr_t) const { return Scene != nullptr; }
};

/** 求解器求解体访问句柄（自定义约束容器内部使用）。 */
struct FCirrovaSolverBodyRef
{
	void* Body = nullptr;

	bool IsValid() const { return Body != nullptr; }
};

/** 与 Chaos 对象状态对应的稳定枚举。 */
enum class ECirrovaObjectState : uint8
{
	Invalid = 0,
	Sleeping,
	Kinematic,
	Static,
	Dynamic,
};

/** 物理锁 / 物理对象就绪检查结果。 */
enum class ECirrovaPhysicsLockResult : uint8
{
	NoScene,
	NotReady,
	Ready,
};

/** 单次接触查询结果。Shape 为同一步内的不透明材质查询句柄。 */
struct FCirrovaContactHit
{
	bool bHit = false;
	FVector WorldPosition = FVector::ZeroVector;
	FVector WorldNormal = FVector::ZeroVector;
	FCirrovaParticleRef Actor;
	const void* Shape = nullptr;
};

/** 原生悬挂约束求解结果。 */
struct FCirrovaSuspensionResults
{
	double Length = 0.0;
	FVector NetPushOut = FVector::ZeroVector;
	FVector HardStopNetPushOut = FVector::ZeroVector;
};

/** 粒子质量属性（Chaos 单位：kg 与 kg^-1 cm^-2）。 */
struct FCirrovaParticleMassProperties
{
	float MassKg = 0.0f;
	FVector InverseInertia = FVector::ZeroVector;
	FVector CenterOfMass = FVector::ZeroVector;
};

/**
 * 物理后端边界。
 *
 * 具体结构体 + 静态函数；实现文件是唯一允许包含 Chaos 私有头的业务入口。
 */
struct CIRROVA_API FCirrovaPhysicsAdapter
{
#pragma region Particle

	static FCirrovaParticleRef ResolveRigidParticle(IPhysicsProxyBase* Proxy);
	static ECirrovaObjectState GetParticleObjectState(FCirrovaParticleRef Particle);
	static bool IsParticleDynamic(FCirrovaParticleRef Particle);

	static FVector GetParticleLocation(FCirrovaParticleRef Particle);
	static FQuat GetParticleRotation(FCirrovaParticleRef Particle);
	static FVector GetParticleLinearVelocity(FCirrovaParticleRef Particle);
	static FVector GetParticleAngularVelocity(FCirrovaParticleRef Particle);
	static FVector GetParticleCenterOfMassLocal(FCirrovaParticleRef Particle);
	static FVector GetParticleCenterOfMassWorld(FCirrovaParticleRef Particle);
	static FVector GetParticleWorldPoint(FCirrovaParticleRef Particle, const FVector& LocalPoint);

	static void SetParticleLocation(FCirrovaParticleRef Particle, const FVector& Location);
	static void SetParticleRotation(FCirrovaParticleRef Particle, const FQuat& Rotation);
	static void SetParticleLinearVelocity(FCirrovaParticleRef Particle, const FVector& Velocity);
	static void SetParticleAngularVelocity(FCirrovaParticleRef Particle, const FVector& AngularVelocity);

	static void AddParticleForce(FCirrovaParticleRef Particle, const FVector& Force);
	static void AddParticleTorque(FCirrovaParticleRef Particle, const FVector& Torque);
	static void AddParticleForceAtPosition(
		FCirrovaParticleRef Particle,
		const FVector& Force,
		const FVector& Position,
		const FVector& CenterOfMassWorld
	);

	static void WakeParticle(FCirrovaParticleRef Particle);
	static void SetParticleSleepCounter(FCirrovaParticleRef Particle, int32 SleepCounter);
	static void SetParticleSleepThresholdMultiplier(FCirrovaParticleRef Particle, float Multiplier);

	static FVector RotateParticleVector(FCirrovaParticleRef Particle, const FVector& LocalVector);
	static FVector UnrotateParticleVector(FCirrovaParticleRef Particle, const FVector& WorldVector);
	static FVector UnrotateParticleMassFrameVector(FCirrovaParticleRef Particle, const FVector& Vector);
	static FCirrovaParticleMassProperties GetParticleMassProperties(FCirrovaParticleRef Particle);
	static IPhysicsProxyBase* GetParticlePhysicsProxy(FCirrovaParticleRef Particle);
	static bool IsClusterGroundParticle(FCirrovaParticleRef Particle, FCirrovaSolverRef Solver);

#pragma endregion

#pragma region ProxyAndSolver

	static int32 GetPhysicsProxyType(IPhysicsProxyBase* Proxy);
	static bool IsSingleParticleProxy(IPhysicsProxyBase* Proxy);
	static bool IsClusterUnionProxy(IPhysicsProxyBase* Proxy);
	static FCirrovaPhysicsObjectRef GetPhysicsObjectFromProxy(IPhysicsProxyBase* Proxy);
	static FCirrovaPhysicsObjectRef GetClusterUnionRootPhysicsObject(const UClusterUnionComponent* ClusterUnion);
	static IPhysicsProxyBase* GetPhysicsObjectProxy(FCirrovaPhysicsObjectRef Object);
	static IPhysicsProxyBase* GetClusterUnionRootProxy(const UClusterUnionComponent* ClusterUnion);
	static IPhysicsProxyBase* GetBodyInstancePhysicsProxy(const FBodyInstance* BodyInstance);

	static FCirrovaSolverRef GetSolverFromProxy(IPhysicsProxyBase* Proxy);
	static FCirrovaSolverRef GetSolverFromScene(FCirrovaPhysSceneRef Scene);
	static FCirrovaPhysSceneRef GetWorldPhysicsScene(UWorld* World);
	static float GetSolverAsyncDeltaTime(FCirrovaSolverRef Solver);
	static bool IsResimulating(FCirrovaSolverRef Solver);
	static int32 GetSolverPositionIterations(FCirrovaSolverRef Solver);
	static float GetPhysicsResultsTime(FCirrovaPhysSceneRef Scene);
	static FVector GetWorldGravityMps2(const UWorld* World);
	static bool IsNetworkPhysicsPredictionEnabled();
	static void EnqueueSolverCommand(FCirrovaSolverRef Solver, TUniqueFunction<void()> Command);
	static FCirrovaAsyncCallback* CreateAsyncCallback(FCirrovaSolverRef Solver);
	static void UnregisterAsyncCallback(FCirrovaSolverRef Solver, FCirrovaAsyncCallback* Callback);

	static FDelegateHandle BindPhysScenePreTick(
		FCirrovaPhysSceneRef Scene,
		UObject* Owner,
		TFunction<void(float)> Callback
	);
	static FDelegateHandle BindPhysScenePostTick(
		FCirrovaPhysSceneRef Scene,
		UObject* Owner,
		TFunction<void()> Callback
	);
	static void UnbindPhysScenePreTick(FCirrovaPhysSceneRef Scene, FDelegateHandle Handle);
	static void UnbindPhysScenePostTick(FCirrovaPhysSceneRef Scene, FDelegateHandle Handle);

	static bool RegisterWheelFrictionContainer(
		FCirrovaSolverRef Solver,
		FCirrovaWheelFrictionConstraints& Container
	);
	static bool RegisterStabilityContainer(
		FCirrovaSolverRef Solver,
		FCirrovaVehicleStabilityConstraints& Container
	);
	static FCirrovaSolverBodyRef ResolveSolverBody(void* SolverBodyContainer, FCirrovaParticleRef Particle);

#pragma endregion

#pragma region Query

	static bool LineTrace(
		const TArray<FCirrovaPhysicsObjectRef>& Objects,
		const FVector& Start,
		const FVector& End,
		bool bTraceComplex,
		FCirrovaContactHit& OutHit
	);
	static bool SphereSweep(
		const TArray<FCirrovaPhysicsObjectRef>& Objects,
		const FVector& StartOrigin,
		const FVector& EndPosition,
		float RadiusCm,
		bool bTraceComplex,
		FCirrovaContactHit& OutHit
	);
	static bool ConvexCylinderSweep(
		const TArray<FCirrovaPhysicsObjectRef>& Objects,
		const FTransform& StartTransform,
		const FVector& EndPosition,
		float RadiusCm,
		float HalfHeightCm,
		bool bTraceComplex,
		FCirrovaContactHit& OutHit
	);

	/**
	 * 倒角凸包圆柱扫掠（Chaos::FConvex，局部 Z 轴为圆柱轴）。
	 *
	 * 顶点由四圈（上下端面半径 R-bevel、中间两圈半径 R）按 Sides 构造，
	 * ShapeSweep 为真实凸包扫掠而非球/射线近似。
	 * bOutDegraded 仅在形状参数非法或凸包构造失败时为 true；未命中不是降级。
	 */
	static bool ConvexHullCylinderSweep(
		const TArray<FCirrovaPhysicsObjectRef>& Objects,
		const FTransform& StartTransform,
		const FVector& EndPosition,
		float RadiusCm,
		float HalfHeightCm,
		int32 Sides,
		float BevelFraction,
		bool bTraceComplex,
		FCirrovaContactHit& OutHit,
		bool& bOutDegraded
	);
	static void ResolveSurfaceFriction(
		const FCirrovaContactHit& Hit,
		float DefaultFriction,
		float& OutFriction,
		float& OutStaticFriction
	);

#pragma endregion

#pragma region Suspension

	static bool CreateSuspensionConstraint(
		FCirrovaPhysicsObjectRef PhysicsObject,
		const FVector& WheelRestLocation,
		FCirrovaSuspensionConstraintRef& OutConstraint
	);
	static bool IsValidSuspensionConstraint(FCirrovaSuspensionConstraintRef Constraint);
	static ECirrovaPhysicsLockResult LockPhysicsObjectWrite(
		FCirrovaPhysicsObjectRef PhysicsObject,
		TFunctionRef<void()> Body
	);
	static void ConfigureSuspensionConstraint(
		FCirrovaSolverRef Solver,
		FCirrovaSuspensionConstraintRef Constraint,
		float SpringStiffnessBase,
		float SpringDampingBase,
		float SolverDeltaTime,
		float CompressionTravelCm,
		const FVector& Axis
	);
	static void ReleaseSuspensionConstraint(
		FCirrovaPhysSceneRef Scene,
		FCirrovaSuspensionConstraintRef& Constraint
	);
	static void SetSuspensionConstraintTarget(
		FCirrovaSolverRef Solver,
		FCirrovaSuspensionConstraintRef Constraint,
		const FVector& TargetPosition,
		const FVector& Normal,
		bool bEnabled,
		IPhysicsProxyBase* GroundProxy
	);
	static bool UpdateSuspensionConstraint(
		FCirrovaSolverRef Solver,
		FCirrovaSuspensionConstraintRef Constraint,
		int32 PositionIterations,
		float EffectiveStiffness,
		float EffectiveDamping,
		float SolverDeltaTime,
		FCirrovaSuspensionResults& OutResults
	);

#pragma endregion

#pragma region ConstraintContainer

	static bool IsWheelConstraintBoundToParticle(
		const FCirrovaWheelFrictionConstraints& Container,
		int32 ConstraintIndex,
		FCirrovaParticleRef Particle
	);
	static int32 AcquireWheelConstraint(
		FCirrovaWheelFrictionConstraints& Container,
		FCirrovaParticleRef Particle,
		int32 VehicleId
	);
	static bool IsStabilityConstraintBoundToParticle(
		const FCirrovaVehicleStabilityConstraints& Container,
		int32 ConstraintIndex,
		FCirrovaParticleRef Particle
	);
	static int32 AcquireStabilityConstraint(
		FCirrovaVehicleStabilityConstraints& Container,
		FCirrovaParticleRef Particle,
		int32 VehicleId
	);
	static void SetWheelFrictionGeometry(
		FCirrovaWheelFrictionSettings& Settings,
		const FVector& ContactPoint,
		bool bHasForceApplicationPoint,
		const FVector& ForceApplicationPoint,
		const FVector& LongitudinalAxis,
		const FVector& LateralAxis,
		FCirrovaParticleRef GroundParticle,
		const FVector& GroundVelocity
	);
	static void SetStabilitySettings(
		FCirrovaVehicleStabilitySettings& Settings,
		bool bEnabled,
		const FVector& WorldUp,
		const FVector& VehicleUp,
		float MaxPitchRollCos
	);

#pragma endregion

#pragma region TestSupport

	/** 将组件第 0 个物理对象的 BodyIndex 设为指定值（Cluster Union 装配夹具用）。 */
	static void SetPrimitivePhysicsObjectBodyIndex(UPrimitiveComponent* Component, int32 BodyIndex);

#pragma endregion
};
