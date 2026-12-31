#pragma once

#include "CoreMinimal.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaModuleGraphDocument.h"
#include "Components/BoxComponent.h"
#include "GameFramework/Actor.h"
#include "PhysicsEngine/ClusterUnionComponent.h"
#include "CirrovaTestVehicle.generated.h"

class UBoxComponent;
class UCirrovaVehicleDefinition;

/** 测试模块配置：与运行时配置相同，并附带测试夹具的命名触发通道。 */
USTRUCT()
struct FCirrovaTestModuleConfig
{
	GENERATED_BODY()

	UPROPERTY()
	FName TypeId = NAME_None;

	UPROPERTY()
	int64 StableId = 0;

	UPROPERTY()
	FName Channel = NAME_None;

	UPROPERTY()
	bool bEnabled = true;

	UPROPERTY()
	FTransform LocalTransform = FTransform::Identity;

	UPROPERTY()
	TMap<FName, FCirrovaParameterValue> Parameters;

	float GetParameter(const FName Key, const float Default) const
	{
		const FCirrovaParameterValue* Value = Parameters.Find(Key);
		if (!Value) { return Default; }
		const float Numeric = Value->GetNumeric(Default);
		return FMath::IsFinite(Numeric) ? Numeric : Default;
	}

	FCirrovaModuleConfig ToConfig() const
	{
		FCirrovaModuleConfig Config;
		Config.TypeId = TypeId;
		Config.StableId = StableId;
		Config.bEnabled = bEnabled;
		Config.LocalTransform = LocalTransform;
		Config.Parameters = Parameters;
		return Config;
	}
};

/** 把模块配置列表转为显式模块图文档；保留正数 StableId，通道相同的配置共享一个控制源。 */
FCirrovaModuleGraphDocument MakeModuleGraphFromConfigs(
	const TArray<FCirrovaTestModuleConfig>& Configs,
	int64 AssemblyId = 1
);

/** 物理回归夹具的测试预设配置：轮/轴/驱动布局与角色映射。 */
struct FCirrovaTestPresetConfig
{
	TArray<FCirrovaWheelConfig> WheelConfigs;
	TArray<FCirrovaAxleConfig> Axles;
	ECirrovaDriveLayout DriveLayout = ECirrovaDriveLayout::AWD;
	TArray<FCirrovaRoleDeclaration> RoleDeclarations;
	TArray<FCirrovaRoleProviderBinding> RoleProviderBindings;
};

/** 按当前轮配置填充默认车轮角色声明与提供者绑定。 */
void FillDefaultTestPresetRoles(FCirrovaTestPresetConfig& Config);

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
	ECirrovaSteeringGeometryType SteeringType = ECirrovaSteeringGeometryType::Ackermann;
	float SteeringRateLimit = 540.0f;
	float MaxHandbrakeTorque = 2000.0f;
	bool bUseEngineBrakingCurve = false;
	bool bEnableTorqueVectoring = false;
	float TorqueVectoringStrength = 300.0f;
	// 测试用 Cluster Union 物理根（复合底盘：UClusterUnionComponent 根 + 盒体子件）。
	bool bUseClusterUnionRoot = false;
	// 预设轮配置；为空时使用默认四轮（StableId 0..3，前两轮可转向）。
	TArray<FCirrovaWheelConfig> WheelConfigs;
	// 预设轴配置；为空时交由预设推导。
	TArray<FCirrovaAxleConfig> Axles;
	// 运行时模块图模块配置；在组件 BeginPlay 后提交。
	TArray<FCirrovaTestModuleConfig> Modules;
	// 在预设配置写入组件前自定义测试预设配置。
	TFunction<void(FCirrovaTestPresetConfig&)> CustomizeDefinition;
	// 扩展设置。
	int32 ActiveProbeInterval = 1;
	int32 InactiveProbeInterval = 1;
	int32 PredictionMaxAgeSteps = 0;
	float MaxSlopeAngleDeg = 80.0f;
	float CylinderConvexRadiusFraction = 0.1f;
	int32 CylinderConvexSides = 12;
	bool bOverrideGravity = false;
	FVector GravityOverrideMps2 = FVector(0.0f, 0.0f, -9.8f);
	bool bAllowPhysicsSleep = false;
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
	virtual void BeginPlay() override;

	// 在 FinishSpawning 前写入装配参数。
	void Configure(const FCirrovaTestVehicleSetup& InSetup);

	UCirrovaVehicleComponent* GetVehicleComponent() const { return Vehicle.Get(); }
	// 物理回归夹具不创建定义资产。
	UCirrovaVehicleDefinition* GetTestDefinition() const { return nullptr; }
	// 当前活动根图元：Cluster Union 模式下返回集群根，默认返回盒形底盘。
	UPrimitiveComponent* GetChassis() const;
	bool UsesClusterUnionRoot() const { return bUseClusterUnionRoot && ClusterRoot != nullptr; }
	UClusterUnionComponent* GetClusterUnionRoot() const { return ClusterRoot.Get(); }

	// 底盘报告质量与物理体质量（kg），用于装配诊断。
	float GetChassisMass() const;
	float GetBodyMass() const;

	// 重建 Cluster Union 根物理状态（新粒子身份）并重绑载具组件约束，用于集群根回归。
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
	TArray<FCirrovaWheelConfig> WheelConfigs;

	UPROPERTY()
	TArray<FCirrovaAxleConfig> Axles;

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
	ECirrovaSteeringGeometryType SteeringType = ECirrovaSteeringGeometryType::Ackermann;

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
	TArray<FCirrovaTestModuleConfig> Modules;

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
	bool bTrackedVehicle = false;

	UPROPERTY()
	TArray<FCirrovaTrackConfig> Tracks;

	UPROPERTY()
	FCirrovaLeanAssistConfig LeanAssist;

	TFunction<void(FCirrovaTestPresetConfig&)> CustomizeDefinition;
	TFunction<void(UCirrovaVehicleComponent&)> CustomizeComponent;
};
