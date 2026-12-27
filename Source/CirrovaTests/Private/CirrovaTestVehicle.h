#pragma once

#include "CoreMinimal.h"
#include "CirrovaVehicleComponent.h"
#include "Components/BoxComponent.h"
#include "GameFramework/Actor.h"
#include "PhysicsEngine/ClusterUnionComponent.h"
#include "CirrovaTestVehicle.generated.h"

class UBoxComponent;

/**
 * 测试用 Cluster Union 物理根组件。
 *
 * 引擎 UClusterUnionComponent 未覆写 GetMass，粒子同步前外部粒子质量默认为 1 kg；
 * 覆写 GetMass 让装配期与运行期报告夹具配置的集群质量。
 */
UCLASS()
class UCirrovaTestClusterUnionComponent final : public UClusterUnionComponent
{
	GENERATED_BODY()

public:
	virtual float GetMass() const override;

	// 直接读取物理粒子同步后的质量（kg）；跳过夹具报告值，用于诊断。
	float GetPhysicsObjectMassKg() const;

	void SetReportedMassKg(const float InMassKg)
	{
		ReportedMassKg = FMath::IsFinite(InMassKg) && InMassKg > 0.0f ? InMassKg : 1.0f;
	}

private:
	// 物理粒子尚未同步时使用的质量报告值（kg）。
	float ReportedMassKg = 1000.0f;
};

/** 测试载具装配参数；在 FinishSpawning 前写入，组件 BeginPlay 时生效。 */
struct FCirrovaTestVehicleSetup
{
	FVector ChassisExtentCm = FVector(200.0f, 100.0f, 50.0f);
	float ChassisMassKg = 1000.0f;
	ECirrovaDriveLayout DriveLayout = ECirrovaDriveLayout::AWD;
	ECirrovaWheelProbeMode ProbeMode = ECirrovaWheelProbeMode::Cylinder;
	bool bUseNativeSuspension = true;
	float TireRelaxationLength = 0.3f;
	float TireLateralFrictionScale = 1.0f;
	float TireStaticFrictionScale = 1.0f;
	bool bEnableAerodynamics = true;
	bool bUseBaselineSuspension = false;
	bool bUseProgressiveSuspension = false;
	float FrontBrakeTorqueScale = 1.0f;
	float RearBrakeTorqueScale = 1.0f;
	bool bEnableABS = false;
	float DifferentialMaxTorqueOverride = -1.0f;
	float MaxBrakeTorqueOverride = -1.0f;
	bool bForceSuspensionFallback = false;
	float MaxPitchRollAngle = 0.0f;
	bool bEnableAckermannSteering = true;
	float SteeringRateLimit = 540.0f;
	float MaxHandbrakeTorque = 2000.0f;
	bool bUseEngineBrakingCurve = false;
	bool bEnableTorqueVectoring = false;
	float TorqueVectoringStrength = 300.0f;
	// 测试用 Cluster Union 物理根（复合底盘：UClusterUnionComponent 根 + 盒体子件）。
	bool bUseClusterUnionRoot = false;
	TArray<FCirrovaModuleConfig> Modules;
	// 扩展设置：默认值保持旧行为。
	int32 SimulationVersion = 1;
	int32 ActiveProbeInterval = 1;
	int32 InactiveProbeInterval = 1;
	int32 PredictionMaxAgeSteps = 0;
	float MaxSlopeAngleDeg = 80.0f;
	float CylinderConvexRadiusFraction = 0.1f;
	int32 CylinderConvexSides = 12;
	bool bOverrideGravity = false;
	FVector GravityOverrideMps2 = FVector(0.0f, 0.0f, -9.8f);
	bool bAllowPhysicsSleep = false;
	bool bApplyWheelForceToGroundBody = false;
	float GroundForceScale = 1.0f;
	bool bTrackedVehicle = false;
	TArray<FCirrovaTrackConfig> Tracks;
	FCirrovaLeanAssistConfig LeanAssist;
	// 测试自定义配置回调：在 PostInitializeComponents、组件 BeginPlay 前调用。
	TFunction<void(UCirrovaVehicleComponent&)> CustomizeComponent;
};

/**
 * 自动化测试载具：盒形底盘 + Cirrova 载具组件。
 *
 * 不包含任何车轮视觉件或其它碰撞体，避免与解析悬挂构成双重支撑。
 * 底盘质量通过 BodyInstance 质量覆盖固定，默认 1000 kg。
 */
UCLASS()
class ACirrovaTestVehicle : public AActor
{
	GENERATED_BODY()

public:
	ACirrovaTestVehicle();

	virtual void PostInitializeComponents() override;

	// 在 FinishSpawning 前写入装配参数。
	void Configure(const FCirrovaTestVehicleSetup& InSetup);

	UCirrovaVehicleComponent* GetVehicleComponent() const { return Vehicle.Get(); }
	// 当前活动根图元：Cluster Union 模式下返回集群根，默认返回盒形底盘。
	UPrimitiveComponent* GetChassis() const;
	bool UsesClusterUnionRoot() const { return bUseClusterUnionRoot && ClusterRoot != nullptr; }
	UClusterUnionComponent* GetClusterUnionRoot() const { return ClusterRoot.Get(); }

	// 底盘报告质量与物理体质量（kg），用于装配诊断。
	float GetChassisMass() const;
	float GetBodyMass() const;

	// 重建 Cluster Union 根物理状态（新粒子身份）并重绑载具组件约束，用于 T64 回归。
	void RecreateClusterUnionPhysics();

	// 写入驾驶输入。
	void SetInputs(float Throttle, float Steering, float Brake, int32 Gear) const;

	// 写入手刹输入。
	void SetHandbrake(float Value) const;

	// 清零线速度与角速度。
	void ZeroMotion() const;

	// 保持物理体唤醒；测试场景需要持续测量静摩擦与悬挂力，不能依赖休眠。
	void KeepAwake() const;

	// 设置水平线速度并清除角速度；Z 分量被忽略。
	void SetHorizontalVelocity(const FVector& Velocity) const;

private:
	void CreateClusterUnionComponents();
	void AddClusterBoxesToCluster();

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UBoxComponent> Chassis;

	// 仅 bUseClusterUnionRoot 为 true 时动态创建：集群根 + 复合盒体子件。
	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UCirrovaTestClusterUnionComponent> ClusterRoot;

	UPROPERTY()
	TArray<TObjectPtr<UBoxComponent>> ClusterBoxes;

	UPROPERTY()
	TArray<FVector> ClusterBoxLocalLocations;

	UPROPERTY()
	TArray<FVector> ClusterBoxExtents;

	UPROPERTY()
	TArray<float> ClusterBoxMasses;

	UPROPERTY()
	bool bUseClusterUnionRoot = false;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UCirrovaVehicleComponent> Vehicle;

	UPROPERTY()
	FVector ChassisExtentCm = FVector(200.0f, 100.0f, 50.0f);

	UPROPERTY()
	float ChassisMassKg = 1000.0f;

	UPROPERTY()
	ECirrovaDriveLayout DriveLayout = ECirrovaDriveLayout::AWD;

	UPROPERTY()
	ECirrovaWheelProbeMode ProbeMode = ECirrovaWheelProbeMode::Cylinder;

	UPROPERTY()
	bool bUseNativeSuspension = true;

	UPROPERTY()
	float TireRelaxationLength = 0.3f;

	UPROPERTY()
	float TireLateralFrictionScale = 1.0f;

	UPROPERTY()
	float TireStaticFrictionScale = 1.0f;

	UPROPERTY()
	bool bEnableAerodynamics = true;

	UPROPERTY()
	bool bUseBaselineSuspension = false;

	UPROPERTY()
	bool bUseProgressiveSuspension = false;

	UPROPERTY()
	float FrontBrakeTorqueScale = 1.0f;

	UPROPERTY()
	float RearBrakeTorqueScale = 1.0f;

	UPROPERTY()
	bool bEnableABS = false;

	UPROPERTY()
	float DifferentialMaxTorqueOverride = -1.0f;

	UPROPERTY()
	float MaxBrakeTorqueOverride = -1.0f;

	UPROPERTY()
	bool bForceSuspensionFallback = false;

	UPROPERTY()
	float MaxPitchRollAngle = 0.0f;

	UPROPERTY()
	bool bEnableAckermannSteering = true;

	UPROPERTY()
	float SteeringRateLimit = 540.0f;

	UPROPERTY()
	float MaxHandbrakeTorque = 2000.0f;

	UPROPERTY()
	bool bUseEngineBrakingCurve = false;

	UPROPERTY()
	bool bEnableTorqueVectoring = false;

	UPROPERTY()
	float TorqueVectoringStrength = 300.0f;

	UPROPERTY()
	TArray<FCirrovaModuleConfig> Modules;

	UPROPERTY()
	int32 SimulationVersion = 1;

	UPROPERTY()
	int32 ActiveProbeInterval = 1;

	UPROPERTY()
	int32 InactiveProbeInterval = 1;

	UPROPERTY()
	int32 PredictionMaxAgeSteps = 0;

	UPROPERTY()
	float MaxSlopeAngleDeg = 80.0f;

	UPROPERTY()
	float CylinderConvexRadiusFraction = 0.1f;

	UPROPERTY()
	int32 CylinderConvexSides = 12;

	UPROPERTY()
	bool bOverrideGravity = false;

	UPROPERTY()
	FVector GravityOverrideMps2 = FVector(0.0f, 0.0f, -9.8f);

	UPROPERTY()
	bool bAllowPhysicsSleep = false;

	UPROPERTY()
	bool bApplyWheelForceToGroundBody = false;

	UPROPERTY()
	float GroundForceScale = 1.0f;

	UPROPERTY()
	bool bTrackedVehicle = false;

	UPROPERTY()
	TArray<FCirrovaTrackConfig> Tracks;

	UPROPERTY()
	FCirrovaLeanAssistConfig LeanAssist;

	TFunction<void(UCirrovaVehicleComponent&)> CustomizeComponent;
};
