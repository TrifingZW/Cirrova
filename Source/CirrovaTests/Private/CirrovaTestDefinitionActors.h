#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaRoleContract.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "Components/BoxComponent.h"
#include "Components/SceneComponent.h"
#include "GameFramework/Actor.h"
#include "CirrovaTestDefinitionActors.generated.h"

/** 定义测试夹具 Actor 装配参数；在 FinishSpawning 前写入，组件 BeginPlay 前生效。 */
struct FCirrovaTestDefinitionActorSetup
{
	FVector ChassisExtentCm = FVector(200.0f, 100.0f, 50.0f);
	float ChassisMassKg = 1000.0f;
	// 安装源场景组件相对其挂接父组件的位移（cm）；键为组件名。
	TMap<FName, FVector> MountRelativeLocations;
	// 测试自定义配置回调：在 PostInitializeComponents、组件 BeginPlay 前调用。
	TFunction<void(UCirrovaVehicleComponent&)> CustomizeComponent;
};

/**
 * 定义测试用普通 Actor 夹具 A：单层盒根 + 驾驶组件 + 两个安装源场景组件。
 *
 * 不包含任何车轮视觉件或其它碰撞体，避免与解析悬挂构成双重支撑。
 * 根盒为 Owner 根组件，载具组件按 Owner 根图元解析底盘。
 */
UCLASS()
class ACirrovaTestDefinitionActorA : public AActor
{
	GENERATED_BODY()

public:
	ACirrovaTestDefinitionActorA();

	virtual void PostInitializeComponents() override;

	// 在 FinishSpawning 前写入装配参数。
	void Configure(const FCirrovaTestDefinitionActorSetup& InSetup);

	UPrimitiveComponent* GetChassis() const;
	UCirrovaVehicleComponent* GetVehicleComponent() const;
	// 按组件名取安装源场景组件；未知名称返回空。
	USceneComponent* GetMountComponent(FName Name) const;

	// 写入驾驶输入。
	void SetInputs(float Throttle, float Steering, float Brake, int32 Gear) const;

	// 清零线速度与角速度。
	void ZeroMotion() const;

	// 保持物理体唤醒；测试场景需要持续测量静摩擦与悬挂力，不能依赖休眠。
	void KeepAwake() const;

	// 设置水平线速度并清除角速度；Z 分量被忽略。
	void SetHorizontalVelocity(const FVector& Velocity) const;

private:
	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UBoxComponent> ChassisA;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UCirrovaVehicleComponent> DriveA;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> MountComponentAFL;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> MountComponentAFR;

	UPROPERTY()
	FVector ChassisExtentCm = FVector(200.0f, 100.0f, 50.0f);

	UPROPERTY()
	float ChassisMassKg = 1000.0f;

	UPROPERTY()
	TMap<FName, FVector> MountRelativeLocations;

	TFunction<void(UCirrovaVehicleComponent&)> CustomizeComponent;
};

/**
 * 定义测试用普通 Actor 夹具 B：盒根 + 中间 Frame 场景组件 + 其下两个安装源场景组件。
 *
 * 与夹具 A 组件名和层级均不同；物理体仍为 Owner 根盒，中间 Frame 不参与碰撞。
 */
UCLASS()
class ACirrovaTestDefinitionActorB : public AActor
{
	GENERATED_BODY()

public:
	ACirrovaTestDefinitionActorB();

	virtual void PostInitializeComponents() override;

	// 在 FinishSpawning 前写入装配参数。
	void Configure(const FCirrovaTestDefinitionActorSetup& InSetup);

	UPrimitiveComponent* GetChassis() const;
	UCirrovaVehicleComponent* GetVehicleComponent() const;
	// 按组件名取安装源场景组件；未知名称返回空。
	USceneComponent* GetMountComponent(FName Name) const;

	// 写入驾驶输入。
	void SetInputs(float Throttle, float Steering, float Brake, int32 Gear) const;

	// 清零线速度与角速度。
	void ZeroMotion() const;

	// 保持物理体唤醒；测试场景需要持续测量静摩擦与悬挂力，不能依赖休眠。
	void KeepAwake() const;

	// 设置水平线速度并清除角速度；Z 分量被忽略。
	void SetHorizontalVelocity(const FVector& Velocity) const;

private:
	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UBoxComponent> BodyB;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> FrameB;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> MountComponentBFL;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<USceneComponent> MountComponentBFR;

	UPROPERTY(VisibleAnywhere)
	TObjectPtr<UCirrovaVehicleComponent> VehicleB;

	UPROPERTY()
	FVector ChassisExtentCm = FVector(200.0f, 100.0f, 50.0f);

	UPROPERTY()
	float ChassisMassKg = 1000.0f;

	UPROPERTY()
	TMap<FName, FVector> MountRelativeLocations;

	TFunction<void(UCirrovaVehicleComponent&)> CustomizeComponent;
};

/** 测试用节点级定义覆盖：与 T166 基础定义同 TypeId，但提供 Trigger 端口与更宽的 Gain 范围。 */
UCLASS()
class UTestOverrideModuleDefinition : public UCirrovaModuleDefinition
{
	GENERATED_BODY()

public:
	UTestOverrideModuleDefinition();
};

/** 默认定义资产与角色安装绑定构造函数；测试可直接使用。 */
namespace CirrovaTestDefinition
{
	// 以 FCirrovaWheelConfig 默认值为基础构造轮配置；挂点留待安装绑定覆盖。
	FCirrovaWheelConfig MakeDefaultWheelConfig(int32 StableId, bool bSteerable);

	// 构造默认轮式定义资产；返回裸指针，由调用方通过 TStrongObjectPtr 或外层 Actor 保活。
	// 车轮 StableId 为 StableIdBase + Index + 1，默认 16 对应 17..20。
	UCirrovaVehicleDefinition* CreateDefaultDefinition(UObject* Outer, int32 StableIdBase = 16);

	// 显式底盘局部安装绑定。
	FCirrovaRoleMountBinding MakeExplicitMountBinding(FName RoleName, const FVector& LocalLocationCm);

	// 场景组件来源安装绑定。
	FCirrovaRoleMountBinding MakeComponentMountBinding(FName RoleName, USceneComponent* Source);

	// Socket 来源安装绑定。
	FCirrovaRoleMountBinding MakeSocketMountBinding(
		FName RoleName,
		FName SocketName,
		USceneComponent* Source = nullptr
	);

	// 按默认角色名填充四条显式安装绑定；bUseExplicit 为 false 时仅清空现有绑定。
	void SetDefaultMountBindings(UCirrovaVehicleComponent& Vehicle, bool bUseExplicit = true);
}
