#pragma once

#include "CoreMinimal.h"
#include "CirrovaContainerIds.h"
#include "CirrovaEngineFriction.h"
#include "CirrovaEnginePerformance.h"
#include "CirrovaGameplayBehavior.h"
#include "CirrovaInputContract.h"
#include "CirrovaModule.h"
#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleConfig.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaNetworkPhysics.h"
#include "CirrovaObservation.h"
#include "CirrovaPresentationBinding.h"
#include "CirrovaPresentationHandler.h"
#include "CirrovaRoleContract.h"
#include "CirrovaRuntimeStats.h"
#include "CirrovaTypes.h"
#include "CirrovaVehicleAnimationData.h"
#include "CirrovaVehicleConfig.h"
#include "CirrovaVehicleInput.h"
#include "CirrovaVehicleSocket.h"
#include "CirrovaVehicleTopology.h"
#include "CirrovaVehicleTelemetry.h"
#include "Components/ActorComponent.h"
#include "Engine/EngineTypes.h"
#include "CirrovaVehicleComponent.generated.h"

class IPhysicsProxyBase;
class UAudioComponent;
class UPrimitiveComponent;
class UCirrovaVehicleDefinition;
class UCirrovaVehicleInputProducer;
class USceneComponent;
class AActor;
struct FCirrovaVehicleAsyncInput;
struct FCirrovaVehicleOutput;
struct FCirrovaVehicleRuntime;
struct FCirrovaWheelOutput;
struct FCirrovaModulePlan;
struct FCirrovaRoleLayoutContext;
struct FCirrovaResolvedVehicleSettings;
class FCirrovaModuleAssembly;
class FCirrovaPlanRevisionHistory;
struct FCirrovaGameplayRuntime;
class ICirrovaVehicleStepHook;

namespace CirrovaContainer
{
	class FGraph;
}

/** 合并后的模块默认行为与节点级行为覆盖来源；行为模板重建读取。 */
struct CIRROVA_API FCirrovaEffectiveModuleBehaviorSource
{
	int64 ModuleStableId = 0;
	FName ModuleType;
	TArray<FCirrovaResolvedBehaviorDefault> DefaultBehaviors;
	TArray<FCirrovaModuleBehaviorOverride> BehaviorOverrides;
};

/**
 * 单轮遥测快照：由物理线程在每一步计算，游戏线程只读。
 *
 * 单位默认 SI：长度 m、速度 m/s、力 N、力矩 N·m；位置与线速度沿用 UE 的 cm 与 cm/s
 * 并在字段名中标注。轮胎力只含摩擦分量，滚动阻力单独成项。
 */
USTRUCT(BlueprintType)
struct FCirrovaWheelState
{
	GENERATED_BODY()

#pragma region 装配

	// 悬挂行程上限（m）与车轮半径（m），装配后不变。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "悬挂行程上限 (m)")
	)
	float MaxLength = 0.0f;

	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "车轮半径 (m)")
	)
	float Radius = 0.35f;

#pragma endregion

#pragma region 车轮

	// 车轮角速度（rad/s）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "车轮角速度 (rad/s)")
	)
	float Omega = 0.0f;

	// 轮面线速度（m/s）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "轮面线速度 (m/s)")
	)
	float SurfaceSpeed = 0.0f;

	// 轮端等效转动惯量（kg·m²），含传动链折算。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "轮端等效惯量 (kg·m²)")
	)
	float EffectiveInertia = 0.0f;

	// 轮胎约束当前的轮端惯量消元项 R²/J（1/kg）；未启用时为 0。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "轮端惯量消元项 (1/kg)")
	)
	float ConstraintWheelInverseMass = 0.0f;

	// 锁止观测：本步约束求解后轮端静止且制动容量非零；锁止由制动行与轮胎行
	// 竞争涌现，不再是输入判据。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "车轮锁止")
	)
	bool bWheelLocked = false;

	// 本步制动扭矩容量（N·m）：脚刹（含 ABS 调制）与手刹取较大值。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "制动扭矩容量 (N·m)")
	)
	float BrakeTorqueCapacity = 0.0f;

	// 转向节当前转向角（度，容器约定正值为右转）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "转向角 (deg)")
	)
	float SteeringAngleDegrees = 0.0f;

	// ABS 制动调制（[0,1]）；1 为全压。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "ABS 调制")
	)
	float ABSModulation = 1.0f;

#pragma endregion

#pragma region 接触

	// 是否接地。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "接地")
	)
	bool bInContact = false;

	// 接触点与法线（世界坐标，cm）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "接触点 (cm)")
	)
	FVector ContactPoint = FVector::ZeroVector;

	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "接触法线")
	)
	FVector ContactNormal = FVector::UpVector;

	// 接触坐标系：纵向为轮面在接触平面上的投影，侧向为法线与纵向的叉积。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "纵向轴")
	)
	FVector LongitudinalAxis = FVector::ForwardVector;

	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "侧向轴")
	)
	FVector LateralAxis = FVector::RightVector;

	// 接触点相对速度与地面速度（世界坐标，cm/s）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "接触点相对速度 (cm/s)")
	)
	FVector ContactVelocity = FVector::ZeroVector;

	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "地面速度 (cm/s)")
	)
	FVector GroundVelocity = FVector::ZeroVector;

	// 接触点在接触坐标系下的相对速度（m/s）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "纵向相对速度 (m/s)")
	)
	float ContactLongitudinalSpeed = 0.0f;

	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "侧向相对速度 (m/s)")
	)
	float ContactLateralSpeed = 0.0f;

	// 滑移率：(ω·R − v_l) / max(|v_l|, 1 m/s)；抱死时趋近 -1。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "滑移率")
	)
	float SlipRatio = 0.0f;

	// 侧偏角：atan2(v_a, max(|v_l|, 1 m/s))，单位度。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "侧偏角 (deg)")
	)
	float SlipAngleDegrees = 0.0f;

	// 一阶松弛过滤后的侧偏角（deg），仅用于侧向力模型。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "松弛侧偏角 (deg)")
	)
	float RelaxedSlipAngleDegrees = 0.0f;

#pragma endregion

#pragma region 悬挂

	// 悬挂轴（底盘本地空间，单位向量）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "悬挂轴")
	)
	FVector SuspensionAxis = FVector::UpVector;

	// 当前弹簧长度与压缩量（m）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "弹簧长度 (m)")
	)
	float SuspensionLength = 0.0f;

	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "压缩量 (m)")
	)
	float Compression = 0.0f;

	// 压缩速度（m/s），已按减振器泄压阀钳制。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "压缩速度 (m/s)")
	)
	float CompressionVelocity = 0.0f;

	// 外力回退路径的原始压缩速度是否超过 ±2 m/s 钳制；原生约束路径不钳制。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "压缩速度已钳制")
	)
	bool bCompressionVelocityClamped = false;

	// 悬挂法向力（N）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "悬挂法向力 (N)")
	)
	float SuspensionForce = 0.0f;

	// 防倾杆附加法向力（N），正值为增加载荷。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "防倾杆附加力 (N)")
	)
	float AntiRollForce = 0.0f;

	// 轮胎摩擦椭圆使用的总法向载荷（N）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "轮胎法向载荷 (N)")
	)
	float NormalLoad = 0.0f;

	// 该轮是否启用了原生悬挂约束。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "原生悬挂约束")
	)
	bool bNativeSuspensionActive = false;
	// 本步接地代理类型不支持原生悬挂约束（回退显式弹簧力）。
	bool bGroundProxyUnsupported = false;

	// 弹簧长度是否取自约束求解值；false 时取自射线估计。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "约束长度有效")
	)
	bool bUsingConstraintLength = false;

	// 原生悬挂约束上一物理步解出的长度（m）；无效时为 0。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "约束求解长度 (m)")
	)
	float SuspensionConstraintLength = 0.0f;

#pragma endregion

#pragma region 轮胎

	// 摩擦椭圆内的轮胎纵向力（N），不含滚动阻力。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "轮胎纵向力 (N)")
	)
	float TireLongitudinalForce = 0.0f;

	// 摩擦椭圆内的轮胎侧向力（N）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "轮胎侧向力 (N)")
	)
	float TireLateralForce = 0.0f;

	// 摩擦对车轮的反作用力矩（N·m），不含滚动阻力。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "车轮反作用力矩 (N·m)")
	)
	float WheelTorque = 0.0f;

	// 滚动阻力（N，带符号，逆向地面速度）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "滚动阻力 (N)")
	)
	float RollingResistance = 0.0f;

	// 载荷敏感与地面材质合并后的纵向摩擦上限（N）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "纵向摩擦上限 (N)")
	)
	float FrictionForceLimit = 0.0f;

	// 载荷敏感与地面材质合并后的侧向摩擦上限（N）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "侧向力界 (N)")
	)
	float LateralForceLimit = 0.0f;

	// 低速/静止时使用的纵向静摩擦上限（N）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "纵向静摩擦上限 (N)")
	)
	float StaticFrictionForceLimit = 0.0f;

	// 低速/静止时使用的侧向静摩擦上限（N）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "侧向静摩擦上限 (N)")
	)
	float StaticLateralForceLimit = 0.0f;

	// 载荷敏感与地面材质合并后的纵向动摩擦上限（N）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "纵向动摩擦上限 (N)")
	)
	float KineticFrictionForceLimit = 0.0f;

	// 载荷敏感与地面材质合并后的侧向动摩擦上限（N）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "侧向动摩擦上限 (N)")
	)
	float KineticLateralForceLimit = 0.0f;

	// 接触地面材质的动摩擦系数；无材质时回退 1。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "地面动摩擦系数")
	)
	float GroundFriction = 1.0f;

	// 接触地面材质的静摩擦系数；无效时回退动摩擦。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "地面静摩擦系数")
	)
	float GroundStaticFriction = 1.0f;

	// 纵向松弛后的轮面线速度（m/s），约束目标使用。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "纵向松弛轮面速度 (m/s)")
	)
	float RelaxedSurfaceSpeed = 0.0f;

	// 摩擦椭圆利用率：sqrt((Fx/FxMax)² + (Fy/FyMax)²)。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "摩擦椭圆利用率")
	)
	float FrictionUtilization = 0.0f;

#pragma endregion

#pragma region 耦合

	// 该轮本步是否以轮胎摩擦约束进入求解器。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "轮胎约束已启用")
	)
	bool bTireConstraintApplied = false;

	// 本步是否应用了自定义轮胎最大冲量/力限策略。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|遥测", meta = (DisplayName = "轮胎策略已应用"))
	bool bTirePolicyApplied = false;

	// 本步接触是否来自 LOD 预测。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|遥测", meta = (DisplayName = "接触预测"))
	bool bPredictedContact = false;

	// 上一物理帧求解的纵向冲量（N·s）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "纵向冲量 (N·s)")
	)
	float LongitudinalImpulse = 0.0f;

	// 上一物理帧求解的侧向冲量（N·s）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "侧向冲量 (N·s)")
	)
	float LateralImpulse = 0.0f;

	// 冲量累计窗口（s），即冲量换算为力的平均步长。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "冲量统计窗口 (s)")
	)
	float ImpulseWindow = 0.0f;

#pragma endregion

#pragma region 扩展遥测

	// 累积滚动角（rad）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "累积轮角 (rad)")
	)
	float WheelAngleRad = 0.0f;

	// 转向目标角（deg）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "转向目标角 (deg)")
	)
	float SteeringTargetAngleDegrees = 0.0f;

	// 悬挂是否触底（仅事件/遥测，不改变物理）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "悬挂触底")
	)
	bool bSuspensionBottomedOut = false;

	// 打滑滞回状态（PT 计算，GT 用于事件）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "车轮打滑")
	)
	bool bWheelSlip = false;

	// 全局 TCS 调制 [0,1] 的逐轮镜像。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "TCS 调制")
	)
	float TCSModulation = 1.0f;

	// 自动驻车是否作用于该轮。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "自动手刹生效")
	)
	bool bAutoHandbrakeActive = false;

	// 本步该轮是否施加手刹容量。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "手刹生效")
	)
	bool bHandbrakeApplied = false;

	// 解析后的轮基世界方向。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|遥测", meta = (DisplayName = "车轮上方向 (世界)"))
	FVector WheelUpWorld = FVector(0.0f, 0.0f, 1.0f);
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|遥测", meta = (DisplayName = "车轮前向 (世界)"))
	FVector WheelForwardWorld = FVector(1.0f, 0.0f, 0.0f);
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|遥测", meta = (DisplayName = "车轮旋转轴 (世界)"))
	FVector WheelSpinAxisWorld = FVector(0.0f, 1.0f, 0.0f);

	// 本步圆柱探针是否使用双球近似降级路径。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|遥测", meta = (DisplayName = "圆柱探针使用近似"))
	bool bCylinderProbeApproximate = false;

	// 运行态有效质量与基础刚度/阻尼。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|遥测", meta = (DisplayName = "弹簧有效质量 (kg)"))
	float EffectiveMassKg = 1.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|遥测", meta = (DisplayName = "弹簧基础刚度 (N/m)"))
	float SpringStiffnessNPerM = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|遥测", meta = (DisplayName = "弹簧基础阻尼 (N·s/m)"))
	float SpringDampingNsPerM = 0.0f;

	// 支撑力实际施加点（世界 cm）与原生悬挂禁用标志。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|遥测", meta = (DisplayName = "悬挂支撑力作用点 (cm)"))
	FVector SuspensionForcePointWorld = FVector::ZeroVector;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|遥测", meta = (DisplayName = "固定点禁用原生悬挂"))
	bool bNativeSuspensionDisabledByForcePoint = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|遥测", meta = (DisplayName = "两体轮胎约束激活"))
	bool bTwoBodyTireConstraintActive = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|遥测", meta = (DisplayName = "弹簧质量来自粒子"))
	bool bSpringMassFromParticle = false;

#pragma endregion
};

/** 插值后的单轮表现状态：仅供动画/表现使用；离散状态以原始遥测为准。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaInterpolatedWheelState
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") float Omega = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") float SurfaceSpeed = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") float SteeringAngleDegrees = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") float WheelAngleRad = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") float SuspensionLength = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") float Compression = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") float Radius = 0.35f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") float MaxLength = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") float RestLength = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") float MinLength = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") bool bInContact = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") bool bSuspensionBottomedOut = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") bool bReverseDirection = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") FVector SuspensionAxis = FVector::UpVector;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") FVector LongitudinalAxis = FVector::ForwardVector;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") FVector LateralAxis = FVector::RightVector;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") FVector ContactPoint = FVector::ZeroVector;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具组件|插值") FVector ContactNormal = FVector::UpVector;
};

#pragma region 委托签名

DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnVehicleGroundedSignature, bool, bGrounded);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FOnCirrovaGearShiftedSignature, int32, OldGear, int32, NewGear);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnCirrovaWheelSlipSignature, int32, WheelIndex);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnCirrovaSuspensionBottomedOutSignature, int32, WheelIndex);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FOnCirrovaWheelTouchChangedSignature, int32, WheelIndex, bool, bInContact);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FOnCirrovaWheelLockedChangedSignature, int32, WheelIndex, bool, bLocked);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_ThreeParams(FOnCirrovaModuleChangedSignature, FName, ModuleType, int64, StableId, int32, Index);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FOnCirrovaWheelChangedSignature, int32, WheelIndex, int64, WheelStableId);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnCirrovaPlanRevisionAppliedSignature, int64, AppliedRevision);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnCirrovaPhysicsStateChangedSignature, bool, bActive);
DECLARE_DYNAMIC_MULTICAST_DELEGATE(FOnCirrovaVehicleResetSignature);

#pragma region 原生事件委托

DECLARE_MULTICAST_DELEGATE_OneParam(FOnCirrovaVehicleGroundedNative, bool);
DECLARE_MULTICAST_DELEGATE_TwoParams(FOnCirrovaWheelTouchChangedNative, int32, bool);
DECLARE_MULTICAST_DELEGATE_TwoParams(FOnCirrovaGearShiftedNative, int32, int32);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnCirrovaWheelSlipNative, int32);
DECLARE_MULTICAST_DELEGATE_TwoParams(FOnCirrovaWheelLockedChangedNative, int32, bool);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnCirrovaSuspensionBottomedOutNative, int32);
DECLARE_MULTICAST_DELEGATE_ThreeParams(FOnCirrovaModuleChangedNative, FName, int64, int32);
DECLARE_MULTICAST_DELEGATE_TwoParams(FOnCirrovaWheelChangedNative, int32, int64);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnCirrovaPlanRevisionAppliedNative, int64);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnCirrovaPhysicsStateChangedNative, bool);
DECLARE_MULTICAST_DELEGATE(FOnCirrovaVehicleResetNative);

#pragma endregion

#pragma endregion

/** 悬挂刚度曲线采样点：压缩量 (m) 与基础刚度倍率。 */
USTRUCT(BlueprintType)
struct FCirrovaSuspensionCurvePoint
{
	GENERATED_BODY()

	// 压缩量（m）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|悬挂",
		meta = (DisplayName = "压缩量 (m)")
	)
	float Compression = 0.0f;

	// 基础刚度倍率；1 表示使用 SuspensionStiffness。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|悬挂",
		meta = (DisplayName = "刚度倍率")
	)
	float StiffnessScale = 1.0f;
};

/** 单轮配置：装配位姿与悬挂参数（UE 坐标，单位厘米；悬挂参数为 SI）。 */
USTRUCT(BlueprintType)
struct FCirrovaWheelConfig
{
	GENERATED_BODY()

	// 悬挂上挂点在底盘本地空间的位置。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "挂点位置")
	)
	FVector MountLocation = FVector::ZeroVector;

	// 车轮滚动半径（cm）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "车轮半径")
	)
	float Radius = 35.0f;

	// 车轮宽度（m），圆柱包络使用。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "车轮宽度 (m)")
	)
	float WheelWidth = 0.25f;

	// 是否参与转向。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "可转向")
	)
	bool bSteerable = false;

	// 悬挂刚度（N/m）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "悬挂刚度")
	)
	float SuspensionStiffness = 35000.0f;

	// 悬挂阻尼（N·s/m）。压缩/回弹阻尼都为 0 时作为两者的回退值。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "悬挂阻尼")
	)
	float SuspensionDamping = 3000.0f;

	// 压缩行程阻尼（N·s/m）；0 时退回 SuspensionDamping。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "压缩阻尼")
	)
	float CompressionDamping = 2500.0f;

	// 回弹行程阻尼（N·s/m）；0 时退回 SuspensionDamping。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "回弹阻尼")
	)
	float ReboundDamping = 4500.0f;

	// 预载（N），由适配层沿悬挂轴显式施加；0 关闭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "悬挂预载 (N)")
	)
	float SuspensionPreload = 0.0f;

	// 渐进限位刚度（N/m）：压缩量超过 BumpStopStart 后额外增加的刚度；0 关闭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "渐进限位刚度")
	)
	float BumpStopStiffness = 30000.0f;

	// 渐进限位起始压缩量（m）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "渐进限位起始压缩量 (m)")
	)
	float BumpStopStart = 0.12f;

	// 行程刚度倍率曲线；空则倍率恒为 1。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "悬挂刚度曲线")
	)
	TArray<FCirrovaSuspensionCurvePoint> SuspensionCurve{};

	// 悬挂自由长度（m）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "悬挂自由长度")
	)
	float SuspensionRestLength = 0.35f;

	// 悬挂行程下限（m）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "悬挂行程下限")
	)
	float SuspensionMinLength = 0.2f;

	// 悬挂行程上限（m）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "悬挂行程上限")
	)
	float SuspensionMaxLength = 0.5f;

#pragma region 扩展

	// 轮稳定标识；-1 表示使用所在轮配置列表的索引。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮|扩展",
		meta = (DisplayName = "稳定标识")
	)
	int32 StableId = -1;

	// 所属轴配置索引；-1 表示按旧规则由挂点 X 符号分前后轴。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮|扩展",
		meta = (DisplayName = "轴索引")
	)
	int32 AxleIndex = -1;

	// 逐轮轮胎配置。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮|扩展",
		meta = (DisplayName = "轮胎配置")
	)
	FCirrovaWheelTireConfig Tire{};

	// 逐轮槽位配置。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮|扩展",
		meta = (DisplayName = "槽位配置")
	)
	FCirrovaWheelSlotConfig Slot{};

	// 悬挂力效应：仅缩放传给轮胎模型的法向载荷（0..10），不改变支撑力与输出 NormalLoad。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮|扩展",
		meta = (DisplayName = "悬挂力效应", ClampMin = "0", ClampMax = "10")
	)
	float SuspensionForceEffect = 1.0f;

	// 悬挂弹簧参数化模式；默认 RawStiffnessDamping 保持旧行为。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮|扩展",
		meta = (DisplayName = "悬挂弹簧模式")
	)
	ECirrovaSuspensionSpringMode SpringMode = ECirrovaSuspensionSpringMode::RawStiffnessDamping;

	// 弹簧频率（Hz，>0），仅在频率模式使用。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮|扩展",
		meta = (DisplayName = "悬挂频率 (Hz)", ClampMin = "0")
	)
	float SuspensionFrequencyHz = 1.5f;

	// 弹簧阻尼比（≥0，1 为临界阻尼），仅在频率模式使用。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮|扩展",
		meta = (DisplayName = "悬挂阻尼比", ClampMin = "0")
	)
	float SuspensionDampingRatio = 0.5f;

	// 单位质量刚度（1/s²，>0），仅质量归一化模式使用。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮|扩展",
		meta = (DisplayName = "单位质量刚度 (1/s²)", ClampMin = "0")
	)
	float SuspensionStiffnessPerMass = 0.0f;

	// 单位质量阻尼（1/s，≥0），仅质量归一化模式使用。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮|扩展",
		meta = (DisplayName = "单位质量阻尼 (1/s)", ClampMin = "0")
	)
	float SuspensionDampingPerMass = 0.0f;

	// 是否启用悬挂几何夹角补偿。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮|扩展",
		meta = (DisplayName = "几何夹角补偿")
	)
	bool bUseGeometryCompensation = true;

	// 悬挂预载长度（m，≥0）；等效额外预载力 k * PreloadLengthM，0 保持旧行为。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮|扩展",
		meta = (DisplayName = "悬挂预载长度 (m)", ClampMin = "0")
	)
	float SuspensionPreloadLengthM = 0.0f;

	// 车轮角阻尼（N·m·s/rad，≥0）；本轮仅保存/校验/记录。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮|扩展",
		meta = (DisplayName = "车轮角阻尼", ClampMin = "0")
	)
	float WheelAngularDamping = 0.0f;

#pragma endregion
	};

/** 部件快照：由宿主或可选 Cluster Union 追踪器提供，用于重建轮部件集合。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaPartSnapshot
{
	GENERATED_BODY()

	// 部件稳定标识（须为正且唯一）；0 表示按快照顺序分配。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|部件",
		meta = (DisplayName = "部件稳定标识")
	)
	int64 StableId = 0;

	// 部件名称（诊断用）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|部件",
		meta = (DisplayName = "部件名称")
	)
	FName PartName = NAME_None;

	// 部件挂点位置（cm，底盘本地）；非零时覆盖 Wheel.MountLocation。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|部件",
		meta = (DisplayName = "挂点位置 (cm)")
	)
	FVector MountLocation = FVector::ZeroVector;

	// 是否为车轮部件；当前仅支持车轮部件。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|部件",
		meta = (DisplayName = "车轮部件")
	)
	bool bIsWheel = true;

	// 轮配置模板（MountLocation/Radius/悬挂等）；StableId 由快照 StableId 覆盖。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|部件",
		meta = (DisplayName = "车轮配置")
	)
	FCirrovaWheelConfig Wheel{};
};

/** 防倾杆配置：成对车轮的扭转刚度。 */
USTRUCT(BlueprintType)
struct FCirrovaAntiRollBarConfig
{
	GENERATED_BODY()

	// 车轮 A 在车轮配置中的索引。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|悬挂",
		meta = (DisplayName = "车轮 A")
	)
	int32 WheelA = 0;

	// 车轮 B 在车轮配置中的索引。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|悬挂",
		meta = (DisplayName = "车轮 B")
	)
	int32 WheelB = 1;

	// 扭转刚度（N/m）；0 表示禁用。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|悬挂",
		meta = (DisplayName = "防倾杆刚度")
	)
	float Stiffness = 0.0f;
};

/** 发动机全油门扭矩曲线采样点。 */
USTRUCT(BlueprintType)
struct FCirrovaEngineCurvePoint
{
	GENERATED_BODY()

	// 采样点转速（RPM）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "转速")
	)
	float RPM = 0.0f;

	// 全油门扭矩相对峰值的比例 [0, 1]。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "扭矩比例")
	)
	float TorqueScale = 1.0f;
};

/** 发动机制动扭矩曲线采样点。 */
USTRUCT(BlueprintType)
struct FCirrovaEngineBrakingPoint
{
	GENERATED_BODY()

	// 采样点转速（RPM）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "转速")
	)
	float RPM = 0.0f;

	// 该转速下的发动机制动扭矩（N·m，非负）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "制动扭矩 (N·m)")
	)
	float Torque = 0.0f;
};

/** 驱动布局：按挂点前后坐标自动划分前/后轴。 */
UENUM(BlueprintType)
enum class ECirrovaDriveLayout : uint8
{
	RWD UMETA(DisplayName = "后驱"),
	FWD UMETA(DisplayName = "前驱"),
	AWD UMETA(DisplayName = "四驱")
};

struct FCirrovaSettingsAccess;

UCLASS(
	Blueprintable,
	BlueprintType,
	ClassGroup = ("Cirrova"),
	meta = (BlueprintSpawnableComponent, DisplayName = "Cirrova载具组件")
)
class CIRROVA_API UCirrovaVehicleComponent : public UActorComponent
{
	GENERATED_BODY()

public:
#pragma region Parameter

	// 发动机最大扭矩（N·m）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "发动机最大扭矩")
	)
	float EngineMaxTorque = 300.0f;

	// 发动机最大角速度（rad/s）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "发动机最大角速度")
	)
	float EngineMaxAngularVelocity = 600.0f;

	// 发动机转动惯量（kg·m²）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "发动机转动惯量")
	)
	float EngineInertia = 0.5f;

	// 全油门扭矩曲线；为空时扭矩随转速线性衰减。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "扭矩曲线")
	)
	TArray<FCirrovaEngineCurvePoint> EngineTorqueCurve{};

	// 怠速转速（RPM）；0 表示关闭怠速控制。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "怠速转速")
	)
	float EngineIdleRPM = 0.0f;

	// 怠速扭矩上限（N·m），仅在怠速转速大于 0 时生效。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "怠速扭矩上限")
	)
	float EngineIdleTorque = 40.0f;

	// 满转速下的发动机制动扭矩（N·m）；0 表示关闭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "发动机制动扭矩")
	)
	float EngineBrakingTorque = 0.0f;

	// 变速箱传动比列表，挡位信号 1..N 依次选择。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "变速箱传动比")
	)
	TArray<float> GearRatios{0.15f, 0.25f, 0.4f, 0.6f};

	// 变速箱转动惯量（kg·m²）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "变速箱转动惯量")
	)
	float GearboxInertia = 0.2f;

	// 轮轴转动惯量（kg·m²）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "轮轴转动惯量")
	)
	float AxleInertia = 0.5f;

	// 是否使用差速器（开式差速 + 摩擦限滑）；关闭则轮轴为刚性锁止。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "差速器")
	)
	bool bUseDifferential = true;

	// 前轴差速器限滑摩擦约束的扭矩容量（N·m）；0 为纯开式差速，越大越接近锁止。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "前轴差速器限滑扭矩容量")
	)
	float FrontDifferentialMaxTorque = 100.0f;

	// 后轴差速器限滑摩擦约束的扭矩容量（N·m）；0 为纯开式差速。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "后轴差速器限滑扭矩容量")
	)
	float RearDifferentialMaxTorque = 100.0f;

	// 四驱中央差速器限滑扭矩容量（N·m）；0 为纯开式。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "中央差速器限滑扭矩容量")
	)
	float CenterDifferentialMaxTorque = 200.0f;

	// 中央差速器/轮轴转动惯量（kg·m²）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "中央轮轴转动惯量")
	)
	float CenterAxleInertia = 0.3f;

	// 车轮转动惯量（kg·m²）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "车轮转动惯量")
	)
	float WheelInertia = 1.5f;

	// 车轮库仑摩擦扭矩上限（N·m）；静止时在扭矩上限内锁止车轮。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "车轮摩擦阻力矩")
	)
	float WheelFrictionTorque = 5.0f;

	// 制动器最大扭矩（N·m），按前后轴比例分配到各转向节。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "制动器最大扭矩")
	)
	float MaxBrakeTorque = 2000.0f;

	// 前轴制动扭矩比例（挂点 X ≥ 0 为前轴）；默认 1 表示与后轴等扭矩。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "前轴制动扭矩比例")
	)
	float FrontBrakeTorqueScale = 1.0f;

	// 后轴制动扭矩比例。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "后轴制动扭矩比例")
	)
	float RearBrakeTorqueScale = 1.0f;

	// 防抱死制动（ABS）：逐轮按纵向滑移率泄压/建压。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|驾驶辅助",
		meta = (DisplayName = "防抱死制动")
	)
	bool bEnableABS = false;

	// ABS 进入泄压的滑移率阈值（绝对值）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|驾驶辅助",
		meta = (DisplayName = "ABS 泄压滑移阈值")
	)
	float ABSSlipThreshold = 0.3f;

	// ABS 回抓建压的滑移率阈值（绝对值，须小于泄压阈值）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|驾驶辅助",
		meta = (DisplayName = "ABS 建压滑移阈值")
	)
	float ABSReleaseThreshold = 0.15f;

	// ABS 泄压速率（每秒，满压 → 零压）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|驾驶辅助",
		meta = (DisplayName = "ABS 泄压速率")
	)
	float ABSReleaseRate = 40.0f;

	// ABS 建压速率（每秒，零压 → 满压）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|驾驶辅助",
		meta = (DisplayName = "ABS 建压速率")
	)
	float ABSApplyRate = 60.0f;

	// ABS 最低生效车速（m/s）；低于该车速允许全压抱死停车。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|驾驶辅助",
		meta = (DisplayName = "ABS 最低生效车速")
	)
	float ABSMinSpeed = 2.0f;

	// 牵引力控制（TCS）：驱动轮空转滑移超阈时衰减油门。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|驾驶辅助",
		meta = (DisplayName = "牵引力控制")
	)
	bool bEnableTCS = false;

	// TCS 触发的驱动轮滑移率阈值。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|驾驶辅助",
		meta = (DisplayName = "TCS 滑移阈值")
	)
	float TCSSlipThreshold = 0.2f;

	// TCS 油门调制速率（每秒）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|驾驶辅助",
		meta = (DisplayName = "TCS 调制速率")
	)
	float TCSReleaseRate = 10.0f;

	// 全局转向几何类型；逐轮 bSteeringTypeInherit=Inherit 时继承该值。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|操控",
		meta = (DisplayName = "转向类型")
	)
	ECirrovaSteeringGeometryType SteeringType = ECirrovaSteeringGeometryType::Ackermann;

	// 转向速率限制（度/秒，参考转向角的变化速率）；0 表示不限。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|操控",
		meta = (DisplayName = "转向速率限制 (deg/s)")
	)
	float SteeringRateLimit = 540.0f;

	// 手刹最大扭矩（N·m）；默认仅作用于后轴。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "手刹最大扭矩 (N·m)")
	)
	float MaxHandbrakeTorque = 2000.0f;

	// 手刹仅作用于后轴；关闭则四轮同时施加。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "手刹仅后轴")
	)
	bool bHandbrakeRearOnly = true;

	// 使用发动机制动曲线（适配层注入）；启用时关闭容器内置的线性发动机制动。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "发动机制动曲线")
	)
	bool bUseEngineBrakingCurve = false;

	// 发动机制动曲线：转速 → 制动扭矩（N·m）；为空时使用内置默认曲线。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "发动机制动曲线采样")
	)
	TArray<FCirrovaEngineBrakingPoint> EngineBrakingCurve{};

	// 扭矩矢量：按转向输入在驱动力矩上叠加左右差扭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "扭矩矢量")
	)
	bool bEnableTorqueVectoring = false;

	// 扭矩矢量强度（N·m）：满转向、满油门时的单轮附加力矩。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "扭矩矢量强度 (N·m)")
	)
	float TorqueVectoringStrength = 300.0f;

	// 车轮接触检测探针：射线、球体扫掠或圆柱包络。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "车轮接触探针")
	)
	ECirrovaWheelProbeMode WheelProbeMode = ECirrovaWheelProbeMode::Cylinder;

	// 接触法线与有效世界 Up 的最大允许夹角（deg，[0,90]）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "最大坡角 (deg)", ClampMin = "0", ClampMax = "90")
	)
	float MaxSlopeAngleDeg = 80.0f;

	// 圆柱凸包凸半径占 min(半径, 半宽) 的比例（[0,1]）；本轮仅参数化与记录。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "圆柱凸半径比例", ClampMin = "0", ClampMax = "1")
	)
	float CylinderConvexRadiusFraction = 0.1f;

	// 圆柱凸包边数（[6,32]）；本轮仅参数化与记录。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "圆柱凸包边数", ClampMin = "6", ClampMax = "32")
	)
	int32 CylinderConvexSides = 12;

#pragma region 接触 LOD

	// 活跃状态下的完整接触探测间隔（物理步）；1 = 每步完整探测，0 = 不执行完整探测。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "活跃探测间隔", ClampMin = "0", ClampMax = "1000")
	)
	int32 ActiveProbeInterval = 1;

	// 非活跃状态下的完整接触探测间隔（物理步）；1 = 每步完整探测，0 = 不执行完整探测。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "非活跃探测间隔", ClampMin = "0", ClampMax = "1000")
	)
	int32 InactiveProbeInterval = 1;

	// 接触预测最大年龄（物理步）；0 表示不限年龄。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|车轮",
		meta = (DisplayName = "预测最大年龄 (步)", ClampMin = "0")
	)
	int32 PredictionMaxAgeSteps = 0;

#pragma endregion

#pragma region 重力覆盖

	// 是否启用逐载具重力覆盖；关闭时沿用物理世界重力。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "覆盖重力")
	)
	bool bOverrideGravity = false;

	// 覆盖重力向量（m/s²，SI）；零向量合法，幅度上限 10000。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "覆盖重力 (m/s²)")
	)
	FVector GravityOverrideMps2 = FVector(0.0f, 0.0f, -9.8f);

#pragma endregion

#pragma region 倾角辅助

	// 摩托车倾角辅助配置；默认 bEnabled=false 零影响。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "倾角辅助")
	)
	FCirrovaLeanAssistConfig LeanAssist{};

#pragma endregion

	// 使用 Chaos 原生悬挂约束（默认物理路径）；轮胎求解器约束独立于该开关。仅初始化时读取，运行时修改不生效。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|悬挂",
		meta = (DisplayName = "原生悬挂约束")
	)
	bool bUseNativeSuspension = true;

	// 允许底盘物理休眠；关闭后每步保持唤醒，适合需要持续静态摩擦/约束测量的载具。仅初始化时读取。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "允许物理休眠")
	)
	bool bAllowPhysicsSleep = true;

	// 强制悬挂走射线弹簧回退路径（忽略地面代理类型），用于验证 Landscape/非单粒子代理回退。仅初始化时读取。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "强制悬挂回退")
	)
	bool bForceSuspensionFallback = false;

	// 防翻滚：车身相对世界 up 的最大倾角（度）；0 表示禁用。仅初始化时读取。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "防翻滚最大倾角 (deg)", ClampMin = "0", ClampMax = "180")
	)
	float MaxPitchRollAngle = 0.0f;

	// 防倾杆：每项连接一对车轮，刚度 0 表示禁用。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|悬挂",
		meta = (DisplayName = "防倾杆")
	)
	TArray<FCirrovaAntiRollBarConfig> AntiRollBars{};

	// 轮胎峰值附着系数。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "轮胎附着系数")
	)
	float TireFriction = 1.0f;

	// 侧向附着系数相对纵向的倍率，构造摩擦椭圆；1 为等轴圆。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "侧向附着倍率")
	)
	float TireLateralFrictionScale = 1.0f;

	// 静摩擦相对动摩擦的倍率；低速/静止时提高附着，上限 2。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "静摩擦倍率")
	)
	float TireStaticFrictionScale = 1.0f;

	// 轮胎侧向刚度（N/rad）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "轮胎侧向刚度")
	)
	float TireLateralStiffness = 12000.0f;

	// 载荷敏感度：μ = μ₀·(F_N/F_ref)^(-k)；0 关闭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "轮胎载荷敏感度")
	)
	float TireLoadSensitivity = 0.1f;

	// 载荷敏感的参考法向载荷（N）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "轮胎参考载荷")
	)
	float TireReferenceLoad = 2500.0f;

	// 滚动阻力系数（无量纲）；0 关闭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "轮胎滚动阻力")
	)
	float TireRollingResistance = 0.015f;

	// 轮胎侧向松弛长度（m）；0 关闭瞬态过滤，侧偏力对侧偏角即时响应。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "轮胎松弛长度")
	)
	float TireRelaxationLength = 0.3f;

	// 地面/轮胎摩擦系数合成策略。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "摩擦合成策略")
	)
	ECirrovaFrictionCombinePolicy FrictionCombinePolicy = ECirrovaFrictionCombinePolicy::TireTimesGroundRoot;

	// 两体轮胎约束开关。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "两体轮胎约束")
	)
	bool bUseTwoBodyTireConstraint = true;

	// 休眠门控开关。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "休眠门控")
	)
	bool bUseSleepGating = true;

	// 休眠门控轮速阈值（rad/s，默认 10°/s）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "休眠轮速阈值 (rad/s)", ClampMin = "0")
	)
	float SleepWheelOmegaThresholdRadPerSec = 0.174532925f;

	// 1D 岛隐式求解开关。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "1D 隐式岛求解")
	)
	bool bUseImplicitIslandSolve = true;

	// 最大转向角（度）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|操控",
		meta = (DisplayName = "最大转向角")
	)
	float MaxSteeringAngle = 35.0f;

	// 车轮接触检测碰撞通道。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|调试",
		meta = (DisplayName = "车轮接触通道")
	)
	TEnumAsByte<ECollisionChannel> WheelTraceChannel = ECC_Visibility;

	// 绘制车轮接触与受力调试图元。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|调试",
		meta = (DisplayName = "绘制调试图元")
	)
	bool bDrawDebug = false;

	// 验证：按固定间隔输出完整遥测日志。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|调试",
		meta = (DisplayName = "周期输出遥测")
	)
	bool bLogTelemetryPeriodically = false;

	// 验证：周期遥测输出间隔（s）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|调试",
		meta = (DisplayName = "遥测输出间隔 (s)", ClampMin = "0.1")
	)
	float TelemetryLogIntervalSeconds = 1.0f;

#pragma region 空气动力学

	// 启用空气动力学（阻力与下压力）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|空气动力学",
		meta = (DisplayName = "启用空气动力学")
	)
	bool bEnableAerodynamics = true;

	// 空气密度（kg/m³）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|空气动力学",
		meta = (DisplayName = "空气密度")
	)
	float AirDensity = 1.225f;

	// 风阻系数。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|空气动力学",
		meta = (DisplayName = "风阻系数")
	)
	float DragCoefficient = 0.35f;

	// 迎风面积（m²）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|空气动力学",
		meta = (DisplayName = "迎风面积")
	)
	float FrontalArea = 2.2f;

	// 下压力系数（正值为下压）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|空气动力学",
		meta = (DisplayName = "下压力系数")
	)
	float DownforceCoefficient = 0.8f;

	// 下压力作用点相对底盘原点的偏移（cm），用于俯仰/侧倾力矩。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|空气动力学",
		meta = (DisplayName = "下压力作用点 (cm)")
	)
	FVector AeroCenterOfPressure = FVector::ZeroVector;

	// 底盘本地 X 方向阻力分量倍率（≥0）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|空气动力学",
		meta = (DisplayName = "阻力 X 轴倍率", ClampMin = "0")
	)
	float AeroXAxisMultiplier = 1.0f;

	// 底盘本地 Y 方向阻力分量倍率（≥0）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|空气动力学",
		meta = (DisplayName = "阻力 Y 轴倍率", ClampMin = "0")
	)
	float AeroYAxisMultiplier = 1.0f;

	// 气动角阻尼（N·m·s/rad）；0 关闭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|空气动力学",
		meta = (DisplayName = "气动角阻尼 (N·m·s/rad)", ClampMin = "0")
	)
	float AeroAngularDamping = 0.0f;

	// 气动生效最低速度（m/s）；默认 1.0 保持旧阈值。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|空气动力学",
		meta = (DisplayName = "气动最低速度 (m/s)", ClampMin = "0")
	)
	float AeroMinSpeed = 1.0f;

#pragma endregion

#pragma region 动力扩展

	// 使用电动机作为原动机（取代内燃机）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "使用电动机")
	)
	bool bUseMotor = false;

	// 电动机最大扭矩（N·m）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "电动机最大扭矩 (N·m)", ClampMin = "0")
	)
	float MotorMaxTorque = 200.0f;

	// 电动机最大转速（RPM）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "电动机最大转速 (RPM)", ClampMin = "0")
	)
	float MotorMaxRPM = 6000.0f;

	// 电动机转动惯量（kg·m²）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "电动机转动惯量 (kg·m²)", ClampMin = "0")
	)
	float MotorInertia = 0.2f;

	// 怠速蠕行扭矩比例（[0,1]）；0 关闭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "怠速蠕行比例", ClampMin = "0", ClampMax = "1")
	)
	float EngineIdleCreepTorqueRatio = 0.0f;

	// 自由升速速率（RPM/s）；0 不限，仅空挡/离合分离生效。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "自由升速速率 (RPM/s)", ClampMin = "0")
	)
	float EngineRevUpRateRPM = 0.0f;

	// 自由降速速率（RPM/s）；0 不限，仅空挡/离合分离生效。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "自由降速速率 (RPM/s)", ClampMin = "0")
	)
	float EngineRevDownRateRPM = 0.0f;

	// 软限速带宽（最大角速度比例，[0,0.5]）；0 关闭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "软限速带宽", ClampMin = "0", ClampMax = "0.5")
	)
	float EngineRevLimitSoftBand = 0.0f;

	// 超速制动比例（× MaxTorque）；0 关闭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "超速制动比例", ClampMin = "0")
	)
	float EngineOverRevBrakeScale = 0.0f;

	// 是否由求解器硬钳制原动机最大角速度；默认关闭保旧行为。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "硬钳制原动机最大转速")
	)
	bool bClampEngineMaxOmega = false;

	// 启用离合器节点；默认直连保持旧行为。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "启用离合器")
	)
	bool bUseClutch = false;

	// 离合器最大摩擦扭矩（N·m）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "离合器最大扭矩 (N·m)", ClampMin = "0")
	)
	float ClutchMaxTorque = 500.0f;

	// 离合器强度系数（≥0）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "离合器强度", ClampMin = "0")
	)
	float ClutchStrength = 1.0f;

	// 变速箱类型：默认手动保持旧直接挡位行为。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "变速箱类型")
	)
	ECirrovaTransmissionType TransmissionType = ECirrovaTransmissionType::Manual;

	// 倒挡齿比（幅值，>0）；空表示无倒挡。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "倒挡齿比")
	)
	TArray<float> ReverseGearRatios{};

	// 主减速比（>0，并入前进/倒挡齿比）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "主减速比", ClampMin = "0.01")
	)
	float FinalDriveRatio = 1.0f;

	// 自动升挡转速比例（[0.1,1]）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "升挡转速比例", ClampMin = "0.1", ClampMax = "1")
	)
	float ShiftUpRPMRatio = 0.9f;

	// 自动降挡转速比例（[0,1]）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "降挡转速比例", ClampMin = "0", ClampMax = "1")
	)
	float ShiftDownRPMRatio = 0.55f;

	// 换挡时间（s）：经空挡过渡的持续时间；0 立即切换（旧行为）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "换挡时间 (s)", ClampMin = "0")
	)
	float GearChangeTime = 0.0f;

	// 自动换挡后禁止再次换挡的滞后时间（s）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "换挡滞后时间 (s)", ClampMin = "0")
	)
	float GearHysteresisTime = 0.0f;

	// 换挡后离合释放阶段时间（s）；0 立即接合（旧行为）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "离合释放时间 (s)", ClampMin = "0")
	)
	float ClutchReleaseTime = 0.0f;

	// 换挡后延迟阶段时间（s）；0 无延迟。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "换挡延迟时间 (s)", ClampMin = "0")
	)
	float ShiftLatencyTime = 0.0f;

	// 自动升挡门控开关。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "自动升挡门控")
	)
	bool bUseShiftGates = true;

	// 自动升挡门控打滑阈值（|SlipRatio|）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "升挡打滑阈值", ClampMin = "0")
	)
	float ShiftUpSlipGateThreshold = 0.1f;

	// 发动机/电机角阻尼（1/s，≥0）；默认 0 无变化。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "原动机角阻尼", ClampMin = "0")
	)
	float EngineAngularDamping = 0.0f;

	// 传动效率（(0,1]）：1 无损失；运行时期望扭矩补偿。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "传动效率", ClampMin = "0.01", ClampMax = "1")
	)
	float TransmissionEfficiency = 1.0f;

	// 自动挡响应 Reverse 输入切换前进/倒挡方向。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "自动反向响应")
	)
	bool bAutoReverse = true;

	// 自动挡在停车制动时请求倒挡（可选新增）；默认关闭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "制动自动倒挡")
	)
	bool bAutoReverseFromBrake = false;

	// 自动挡起步油门阈值（[0,1]）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "自动起步油门阈值", ClampMin = "0", ClampMax = "1")
	)
	float AutoStartThrottleThreshold = 0.05f;

	// 制动自动倒挡车速阈值（m/s）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力扩展",
		meta = (DisplayName = "自动倒挡车速阈值 (m/s)", ClampMin = "0")
	)
	float AutoReverseSpeedThreshold = 1.0f;

#pragma region 履带载具

	// 是否启用履带载具拓扑；默认 false 保持轮式行为。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具组件|履带", meta = (DisplayName = "履带载具"))
	bool bTrackedVehicle = false;

	// 履带配置（启用时必须恰为 2 条：索引 0 左、1 右）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具组件|履带", meta = (DisplayName = "履带配置"))
	TArray<FCirrovaTrackConfig> Tracks{};

	// 是否启用原地转向映射（默认关闭）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具组件|履带", meta = (DisplayName = "启用原地转向"))
	bool bEnablePivotTurnSteer = false;

	// 原地转向车速阈值（m/s，≥0）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具组件|履带", meta = (DisplayName = "原地转向速度阈值 (m/s)", ClampMin = "0"))
	float TrackPivotSpeedThresholdMps = 1.0f;

	// 原地转向内侧履带比（[-1,1]；-1 = 反向满速）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具组件|履带", meta = (DisplayName = "原地转向履带比", ClampMin = "-1", ClampMax = "1"))
	float TrackPivotRatio = -1.0f;

#pragma endregion

#pragma endregion

#pragma region 操控与辅助扩展


	// 角度比例转向的内/外轮比例（[0.01,1]）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|操控扩展",
		meta = (DisplayName = "转向角度比例", ClampMin = "0.01", ClampMax = "1")
	)
	float SteeringAngleRatio = 0.7f;

	// 全局转向升速（deg/s）；与 Fall 均为 0 且无回正时走旧兼容模式。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|操控扩展",
		meta = (DisplayName = "转向升速 (deg/s)", ClampMin = "0")
	)
	float SteeringRiseRateDegPerSec = 0.0f;

	// 全局转向降速（deg/s）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|操控扩展",
		meta = (DisplayName = "转向降速 (deg/s)", ClampMin = "0")
	)
	float SteeringFallRateDegPerSec = 0.0f;

	// 全局回正力矩增益（deg/(N·s)）；0 关闭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|操控扩展",
		meta = (DisplayName = "转向回正增益 (deg/(N·s))", ClampMin = "0")
	)
	float SelfAligningTorqueGainDegPerNs = 0.0f;

	// 车速-转向倍率曲线；空时为 1。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|操控扩展",
		meta = (DisplayName = "车速转向曲线")
	)
	TArray<FCirrovaSpeedSteeringPoint> SpeedSteeringCurve{};

	// 自动驻车总开关；默认关闭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|操控扩展",
		meta = (DisplayName = "自动驻车")
	)
	bool bEnableAutoHandbrake = false;

	// 自动驻车生效的最高绝对车速（m/s）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|操控扩展",
		meta = (DisplayName = "自动驻车车速阈值 (m/s)", ClampMin = "0")
	)
	float AutoHandbrakeVelocityThresholdMps = 0.1f;

	// 无材质表面默认摩擦系数；默认 1.0 保持旧行为。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "默认表面摩擦", ClampMin = "0", ClampMax = "2")
	)
	float DefaultSurfaceFriction = 1.0f;

	// 车轮探针忽略的 Actor 列表；Owner 始终忽略。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "忽略 Actor")
	)
	TArray<TObjectPtr<AActor>> ActorsToIgnore;


	// 悬挂触底判定容差（m）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|悬挂扩展",
		meta = (DisplayName = "触底容差 (m)", ClampMin = "0")
	)
	float SuspensionBottomOutTolerance = 0.005f;

	// 打滑事件开始侧偏角阈值（deg）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "打滑开始侧偏角 (deg)", ClampMin = "0")
	)
	float SlipStartAngleDeg = 6.0f;

	// 打滑事件停止侧偏角阈值（deg）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "打滑停止侧偏角 (deg)", ClampMin = "0")
	)
	float SlipStopAngleDeg = 3.0f;

	// 打滑事件开始滑移率阈值；0 禁用该条件。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "打滑开始滑移率", ClampMin = "0")
	)
	float SlipStartRatio = 0.0f;

	// 打滑事件停止滑移率阈值；<=0 禁用该条件。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|轮胎",
		meta = (DisplayName = "打滑停止滑移率", ClampMin = "0")
	)
	float SlipStopRatio = 0.0f;

#pragma endregion

#pragma region 输入

	// 输入生产者类；空时使用默认生产者。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|输入",
		meta = (DisplayName = "输入生产者类")
	)
	TSubclassOf<UCirrovaVehicleInputProducer> InputProducerClass = nullptr;

	// 浮点控制量化级数；0 不量化。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|输入",
		meta = (DisplayName = "输入量化级数", ClampMin = "0")
	)
	int32 InputQuantizationSteps = 0;

#pragma endregion

#pragma region 视觉与物理扩展

	// 角色提供者实例覆盖：定义生效时覆盖同角色的资产默认映射。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|角色",
		meta = (DisplayName = "角色提供者实例覆盖")
	)
	TArray<FCirrovaRoleProviderBinding> RoleProviderBindings{};

	// 载具定义资产：角色、轮、轴与模块的唯一配置来源。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|定义",
		meta = (DisplayName = "载具定义")
	)
	TObjectPtr<UCirrovaVehicleDefinition> VehicleDefinition = nullptr;

	// 每实例角色安装绑定；安装位姿在定义应用时采样并冻结为底盘局部。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|定义",
		meta = (DisplayName = "角色安装绑定")
	)
	TArray<FCirrovaRoleMountBinding> RoleMountBindings{};

	// 类型化表现绑定；只操作非物理模拟场景组件、音频参数或自定义目标。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|表现",
		meta = (DisplayName = "表现绑定")
	)
	TArray<FCirrovaPresentationBinding> PresentationBindings{};

	// 碰撞抑制绑定列表：按目标组件显式覆盖碰撞启用模式与响应。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|表现",
		meta = (DisplayName = "碰撞抑制绑定")
	)
	TArray<FCirrovaCollisionBinding> CollisionBindings{};

	// 表现总开关；关闭时恢复静止位姿/可见性，不改变碰撞抑制与物理状态。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|表现",
		meta = (DisplayName = "启用表现")
	)
	bool bPresentationEnabled = true;

	// GT 玩法行为模板；只保存配置，不在此处启动计时器。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|玩法",
		meta = (DisplayName = "玩法行为模板")
	)
	TArray<TObjectPtr<UCirrovaGameplayBehavior>> GameplayBehaviorTemplates{};

	// 玩法行为总开关；关闭时停用/释放实例，重新开启后按已生效修订重建。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|玩法",
		meta = (DisplayName = "启用玩法行为")
	)
	bool bGameplayEnabled = true;


	// 禁用全部视觉动画更新。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|视觉",
		meta = (DisplayName = "禁用动画")
	)
	bool bDisableAnimation = false;

	// 是否更新非骨骼组件相对变换。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|视觉",
		meta = (DisplayName = "非骨骼动画")
	)
	bool bAnimateNonSkeletal = true;

	// 是否提供骨骼动画快照。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|视觉",
		meta = (DisplayName = "骨骼动画")
	)
	bool bAnimateSkeletal = true;

	// 是否使用插值数据驱动动画；关闭时使用原始输出。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|视觉",
		meta = (DisplayName = "插值动画")
	)
	bool bInterpolateAnimation = true;

	// 附件点列表；同名时覆盖根组件插槽。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|插槽",
		meta = (DisplayName = "附件点")
	)
	TArray<FCirrovaVehicleSocket> Sockets{};

	// 覆盖物理体线性阻尼（默认关闭）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "覆盖物理体阻尼")
	)
	bool bOverrideBodyDamping = false;

	// 覆盖后的线性阻尼。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "物理体线性阻尼", ClampMin = "0")
	)
	float BodyLinearDamping = 0.0f;

	// 覆盖后的角阻尼。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "物理体角阻尼", ClampMin = "0")
	)
	float BodyAngularDamping = 0.0f;

	// 保持载具物理体唤醒。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "保持唤醒")
	)
	bool bKeepVehicleAwake = false;

	// 禁止物理体休眠（当前物理状态下持续清零休眠计数）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|物理",
		meta = (DisplayName = "禁止休眠")
	)
	bool bNeverSleep = false;

	// 是否允许接入 Chaos Network Physics 预测（引擎预测未开启时自动短路）。
	bool bEnableNetworkPhysicsPrediction = true;

	// 启用性能测量（0-30/0-60 mph、1/4 英里、30-0/60-0 mph）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|性能",
		meta = (DisplayName = "性能测量")
	)
	bool bMeasurePerformance = false;

#pragma endregion

#pragma endregion

#pragma region Event Dispatcher

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "接地状态变化")
	)
	FOnVehicleGroundedSignature OnVehicleGroundedEvent{};

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "换挡")
	)
	FOnCirrovaGearShiftedSignature OnGearShiftedEvent{};

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "车轮打滑开始")
	)
	FOnCirrovaWheelSlipSignature OnWheelSlipStartedEvent{};

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "车轮打滑停止")
	)
	FOnCirrovaWheelSlipSignature OnWheelSlipStoppedEvent{};

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "悬挂触底")
	)
	FOnCirrovaSuspensionBottomedOutSignature OnSuspensionBottomedOutEvent{};

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "逐轮触地变化")
	)
	FOnCirrovaWheelTouchChangedSignature OnWheelTouchChangedEvent{};

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "车轮锁止变化")
	)
	FOnCirrovaWheelLockedChangedSignature OnWheelLockedChangedEvent{};

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "模块添加")
	)
	FOnCirrovaModuleChangedSignature OnModuleAddedEvent{};

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "模块移除")
	)
	FOnCirrovaModuleChangedSignature OnModuleRemovedEvent{};

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "车轮添加")
	)
	FOnCirrovaWheelChangedSignature OnWheelAddedEvent{};

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "车轮移除")
	)
	FOnCirrovaWheelChangedSignature OnWheelRemovedEvent{};

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "计划修订已应用")
	)
	FOnCirrovaPlanRevisionAppliedSignature OnPlanRevisionAppliedEvent{};

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "物理状态变化")
	)
	FOnCirrovaPhysicsStateChangedSignature OnVehiclePhysicsStateChangedEvent{};

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "载具重置")
	)
	FOnCirrovaVehicleResetSignature OnVehicleResetEvent{};

#pragma endregion

#pragma region Native Event Delegates

	// 原生事件委托：供非 UObject 场景/测试直接绑定，与动态委托同步广播。
	FOnCirrovaVehicleGroundedNative OnVehicleGroundedNative{};
	FOnCirrovaWheelTouchChangedNative OnWheelTouchChangedNative{};
	FOnCirrovaGearShiftedNative OnGearShiftedNative{};
	FOnCirrovaWheelSlipNative OnWheelSlipStartedNative{};
	FOnCirrovaWheelSlipNative OnWheelSlipStoppedNative{};
	FOnCirrovaWheelLockedChangedNative OnWheelLockedChangedNative{};
	FOnCirrovaSuspensionBottomedOutNative OnSuspensionBottomedOutNative{};
	FOnCirrovaModuleChangedNative OnModuleAddedNative{};
	FOnCirrovaModuleChangedNative OnModuleRemovedNative{};
	FOnCirrovaWheelChangedNative OnWheelAddedNative{};
	FOnCirrovaWheelChangedNative OnWheelRemovedNative{};
	FOnCirrovaPlanRevisionAppliedNative OnPlanRevisionAppliedNative{};
	FOnCirrovaPhysicsStateChangedNative OnVehiclePhysicsStateChangedNative{};
	FOnCirrovaVehicleResetNative OnVehicleResetNative{};

#pragma endregion

private:
#pragma region State

	// 底盘物理组件（拥有者根组件）。
	TWeakObjectPtr<UPrimitiveComponent> ChassisPrimitive = nullptr;

	// 游戏线程独占的装配编辑会话；只发布已编译的计划与匹配的输入。
	TSharedPtr<FCirrovaModuleAssembly> ModuleAssembly;
	// GT 玩法行为实例（仅激活生命周期持有）、待应用模板更新与运行态。
	UPROPERTY(Transient)
	TArray<TObjectPtr<UCirrovaGameplayBehavior>> GameplayBehaviorInstances{};
	// 由有效定义模块行为源重建的模板集合；供 BuildGameplayBehaviorSlots 合并使用。
	UPROPERTY(Transient)
	TArray<TObjectPtr<UCirrovaGameplayBehavior>> EffectiveBehaviorTemplates{};
	UPROPERTY(Transient)
	TArray<TObjectPtr<UCirrovaGameplayBehavior>> PendingGameplayBehaviorTemplates{};
	bool bHasPendingGameplayTemplateUpdate = false;
	TSharedPtr<FCirrovaGameplayRuntime> GameplayRuntime;
	// 本帧已派发的玩法事件（Event 表现规则与骨骼动画快照消费；每帧派发开始时重建）。
	TArray<FCirrovaGameplayEvent> LastFrameGameplayEvents;
	TArray<FCirrovaGameplayObservationProviderBinding> GameplayObservationProviders;
	TFunction<void(const FCirrovaGameplayDamageRequest&)> GameplayDamageHandler;
	TFunction<void(const FCirrovaGameplayImpulseRequest&)> GameplayImpulseHandler;
	TFunction<void(const FCirrovaGameplayDiscreteActionRequest&)> GameplayDiscreteActionHandler;
	TFunction<bool(const FCirrovaGameplayProjectCall&)> GameplayProjectCallHandler;
	// 显式整车图候选与拓扑诊断（未设置时使用标准预设生成器）。
	FCirrovaVehicleTopologySpec ExplicitVehicleTopology;
	TArray<FCirrovaGtPresentationEntry> GtPresentationEntries;
	bool bHasExplicitVehicleTopology = false;
	TArray<FCirrovaTopologyDiagnostic> TopologyDiagnostics;
	// 按精确修订配对的 GT 计划/布局历史。
	TSharedPtr<FCirrovaPlanRevisionHistory> PlanRevisionHistory;
	// 最近一次输出帧的观测与模块输出值缓存（GT）；数组复用避免逐帧哈希分配。
	TArray<FCirrovaObservationSample> ObservationCache;
	TMap<int64, TArray<FCirrovaModuleOutputValue>> ModuleOutputValueCache;
	int32 StaleOutputFrameCount = 0;
	FCirrovaVehicleRuntimeStats GtRuntimeStats;
	// 最近由 GT 接受的显式文档。跨本组件的 EndPlay 保留结构，不保留输入或执行器。
	TOptional<FCirrovaModuleGraphDocument> AcceptedModuleGraph;
	bool CanSubmitModuleEdit(FString& OutError) const;
	int64 AppliedModuleRevision = 0;

	// 游戏线程单轮遥测快照；由调度器在物理步进后写入。
	UPROPERTY(
		Transient,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (AllowPrivateAccess = "true", DisplayName = "车轮遥测")
	)
	TArray<FCirrovaWheelState> WheelStates;

	// 被禁用（闸门关闭）的控制通道名称；未列出的通道默认启用。
	TSet<FName> DisabledControls;

	// 悬挂上挂点（底盘本地空间，cm），供调试绘制。
	TArray<FVector> WheelMountLocations;

	// 发动机角速度（rad/s），由最近一次物理输出写入。
	UPROPERTY(
		Transient,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (AllowPrivateAccess = "true", DisplayName = "发动机角速度 (rad/s)")
	)
	float EngineOmega = 0.0f;

	// 驾驶输入缓存。
	float ThrottleInput = 0.0f;
	float SteeringInput = 0.0f;
	float BrakeInput = 0.0f;
	float HandbrakeInput = 0.0f;
	int32 GearInput = 1;

	// 上一帧是否有任一车轮接地。
	bool bWasGrounded = false;

	// 子步预算耗尽警告是否已记录，避免物理线程逐帧刷日志。
	bool bWarnedSubstepBudget = false;

	// 耦合回退警告是否已记录。
	bool bWarnedCouplingFallback = false;

	// 接地但无悬挂载荷的累计时间与告警状态（检测双重支撑）。
	float NoSuspensionLoadSeconds = 0.0f;
	bool bWarnedNoSuspensionLoad = false;

	// 地面代理不被原生悬挂约束支持时的告警状态。
	bool bWarnedGroundProxyFallback = false;

	// 验证：周期遥测累计时间与不变量告警状态。
	float TelemetryLogAccumulator = 0.0f;
	bool bWarnedNonFiniteTelemetry = false;
	bool bWarnedNativeSuspensionInactive = false;
	bool bWarnedNativeSuspensionForcePoint = false;

	// 本步轮胎耦合形态：true 为求解器约束，false 为外力回退。
	UPROPERTY(
		Transient,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (AllowPrivateAccess = "true", DisplayName = "轮胎约束耦合")
	)
	bool bDebugTireConstraintCoupling = false;

	// 外力回退的内部子步数；约束模式恒为 1。
	UPROPERTY(
		Transient,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (AllowPrivateAccess = "true", DisplayName = "耦合子步数")
	)
	int32 DebugAppliedSubsteps = 1;

	// 本步求解器步长（s），用于校验悬挂约束阻尼换算。
	UPROPERTY(
		Transient,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (AllowPrivateAccess = "true", DisplayName = "求解器步长 (s)")
	)
	float DebugSolverDeltaTime = 0.0f;

	// 子步预算耗尽标志，仅外力回退可能置位。
	UPROPERTY(
		Transient,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (AllowPrivateAccess = "true", DisplayName = "子步预算耗尽")
	)
	bool bDebugSubstepBudgetExceeded = false;

	// 轮重建时迁移/回收的积分与辅助状态。
	struct FCirrovaWheelCarryState
	{
		int32 StableId = -1;
		float WheelAngleRad = 0.0f;
		float SteeringAngleRad = 0.0f;
		float ABSModulation = 1.0f;
		float TCSModulation = 1.0f;
		bool bValid = false;
	};


	// 被碰撞抑制的组件原始状态与引用计数。
	struct FCirrovaSuppressedComponentState
	{
		TWeakObjectPtr<UPrimitiveComponent> Component = nullptr;
		ECollisionEnabled::Type OriginalCollisionEnabled = ECollisionEnabled::QueryAndPhysics;
		FCollisionResponseContainer OriginalResponses{};
		bool bOriginalSimulatePhysics = false;
		ECollisionEnabled::Type AppliedCollisionEnabled = ECollisionEnabled::QueryOnly;
		FCollisionResponseContainer AppliedResponses{};
		bool bSuppressed = false;
	};

private:
#pragma region Extended State

	// 输入生产者与录制/回放。
	UPROPERTY(Transient)
		TObjectPtr<UCirrovaVehicleInputProducer> InputProducer = nullptr;
	UPROPERTY(Transient)
		TObjectPtr<UCirrovaVehicleInputProducer> DefaultInputProducer = nullptr;
	UPROPERTY(Transient)
		TObjectPtr<UCirrovaVehicleInputProducer> PlaybackInputProducer = nullptr;
	TArray<FCirrovaControlFrame> RecordedFrames;
	bool bRecordingInput = false;
	TMap<FName, ECirrovaChannelType> NamedChannelTypes;
	TMap<FName, FCirrovaChannelValue> ControlStates;
	bool bNeutralResetActive = false;
	int32 InputTimestampCounter = 1;
	uint32 GearInputSerialCounter = 1;
	int32 LastProducedGearValue = MIN_int32;
	bool bResetPending = false;
	bool bTeleportPending = false;

	// GT 手动挡逐挡请求状态机（SetGearInput）。
	bool bHasGearRequest = false;
	int32 GearRequestTarget = 0;
	int32 GearRequestSteppedGear = 0;
	bool bGearRequestAwaitingConfirm = false;
	float GearRequestConfirmTimer = 0.0f;

	// 运行时重力覆盖（GT 写入，随异步输入发布到下一物理步）。
	bool bHasRuntimeGravityOverride = false;
	FVector RuntimeGravityOverrideMps2 = FVector(0.0f, 0.0f, -9.8f);

	// 履带显式左右比输入（GT 写入；随异步输入发布）。
	bool bHasExplicitTrackRatios = false;
	float ExplicitLeftTrackRatio = 1.0f;
	float ExplicitRightTrackRatio = 1.0f;

	// 自定义纯策略对象（GT 保存；BuildRuntime 写入不可变设置）。
	TSharedPtr<const CirrovaEngine::ICirrovaFrictionCombinePolicy> FrictionCombinePolicyObject;
	TSharedPtr<const CirrovaEngine::ICirrovaTireMaxImpulsePolicy> TireMaxImpulsePolicyObject;

	// 阶段钩子（GT 注册；BuildRuntime 冻结到设置）。
	TArray<TSharedPtr<ICirrovaVehicleStepHook>> StepHooks;

	// 定义资产运行态（GT）：生效标记、已应用签名、冻结安装位姿与旧配置快照。
	struct FCirrovaPresentationRuntime
	{
		bool bValid = false;
		bool bApplied = false;
		bool bRestCaptured = false;
		bool bVisibilityCaptured = false;
		bool bOriginalVisible = true;
		bool bReportedTargetDestroyed = false;
		ECirrovaPresentationTargetKind TargetKind = ECirrovaPresentationTargetKind::SceneComponentTransform;
		TWeakObjectPtr<USceneComponent> SceneTarget = nullptr;
		TWeakObjectPtr<UAudioComponent> AudioTarget = nullptr;
		TWeakObjectPtr<UObject> CustomTarget = nullptr;
		FTransform RestRelative = FTransform::Identity;
		FCirrovaPresentationSample LastSample;
	};
	struct FCirrovaDefinitionRuntimeSnapshot
	{
		TObjectPtr<UCirrovaVehicleDefinition> VehicleDefinition = nullptr;
		bool bDefinitionActive = false;
		uint64 AppliedDefinitionSignature = 0;
		TArray<FCirrovaRoleDeclaration> EffectiveRoleDeclarations;
		TArray<FCirrovaRoleProviderBinding> EffectiveRoleProviderBindings;
		TMap<FName, FTransform> ResolvedRoleMountPoses;
		TArray<FCirrovaWheelConfig> ActiveWheelConfigs;
		TArray<FCirrovaAxleConfig> ActiveAxles;
		ECirrovaDriveLayout ActiveDriveLayout = ECirrovaDriveLayout::AWD;
		TArray<bool> WheelEnabled;
		TArray<FCirrovaInputContractEntry> InputContract;
		TArray<FCirrovaModuleNodeOverride> ModuleNodeOverrides;
		TArray<FCirrovaEffectiveModuleBehaviorSource> EffectiveModuleBehaviorSources;
		TArray<FCirrovaEffectivePresentationRule> EffectivePresentationRules;
		TArray<FCirrovaResolvedModuleDefinition> AppliedModuleDefinitions;
		TArray<TObjectPtr<UCirrovaGameplayBehavior>> EffectiveBehaviorTemplates;
		bool bHadAcceptedModuleGraph = false;
		FCirrovaModuleGraphDocument AcceptedModuleGraph;
#if WITH_DEV_AUTOMATION_TESTS
		bool bTestPresetConfiguration = false;
#endif
		TArray<FCirrovaDefinitionDiagnostic> DefinitionDiagnostics;
	};
	bool bDefinitionActive = false;
	uint64 AppliedDefinitionSignature = 0;
	TArray<FCirrovaWheelConfig> ActiveWheelConfigs;
	TArray<FCirrovaAxleConfig> ActiveAxles;
	ECirrovaDriveLayout ActiveDriveLayout = ECirrovaDriveLayout::AWD;
	TArray<FCirrovaRoleDeclaration> EffectiveRoleDeclarations;
	TArray<FCirrovaRoleProviderBinding> EffectiveRoleProviderBindings;
	TMap<FName, FTransform> ResolvedRoleMountPoses;
	TArray<FCirrovaInputContractEntry> ActiveInputContract;
	TArray<FCirrovaModuleNodeOverride> ActiveModuleNodeOverrides;
#if WITH_DEV_AUTOMATION_TESTS
	// 测试专用预设模式：绕过定义资产，直接用预设字段驱动组件。
	bool bTestPresetConfiguration = false;
#endif
	TArray<FCirrovaEffectiveModuleBehaviorSource> EffectiveModuleBehaviorSources;
	TArray<FCirrovaEffectivePresentationRule> EffectivePresentationRules;
	// 最近一次应用到组件的模块解析定义（与 AcceptedModuleGraph 的模块顺序对齐）。
	TArray<FCirrovaResolvedModuleDefinition> AppliedModuleDefinitions;
	FDelegateHandle ModuleCatalogChangedHandle;
	TArray<FCirrovaDefinitionDiagnostic> DefinitionDiagnostics;

	// 表现绑定运行态（GT）：解析目标、静止基准与最近输出。
	TArray<FCirrovaPresentationRuntime> PresentationRuntimes;
	TArray<FCirrovaPresentationDiagnostic> PresentationDiagnostics;

	// 表现处理器运行态（GT）：定义来源绑定、实例与 GC 强引用。
	struct FCirrovaPresentationHandlerBinding
	{
		int64 ModuleStableId = 0;
		FName ModuleType;
		FSoftClassPath HandlerClassPath;
	};
	struct FCirrovaPresentationHandlerRuntime
	{
		int64 ModuleStableId = 0;
		FName ModuleType;
		FSoftClassPath HandlerClassPath;
		TObjectPtr<UCirrovaPresentationHandler> Instance = nullptr;
		FString ConfigSignature;
	};
	TArray<FCirrovaPresentationHandlerBinding> ActivePresentationHandlerBindings;
	TArray<FCirrovaPresentationHandlerRuntime> PresentationHandlerRuntimes;
	UPROPERTY(Transient)
	TArray<TObjectPtr<UCirrovaPresentationHandler>> PresentationHandlerInstances;

	// 角色观测运行态（GT）：实例/代次/布局/原始样本缓存与数据身份诊断。
	int32 ComponentInstanceId = 0;
	int32 PhysicsGeneration = 0;
	int32 ActiveRegisteredVehicleId = INDEX_NONE;
	int64 ActiveWheelLayoutId = 0;
	TArray<int32> ActiveWheelStableIds;
	// BuildRoleLayoutContext 返回的模块稳定 ID 集合需要稳定存储；每次调用重建。
	mutable TSet<int64> RoleLayoutModuleStableIds;
	bool bRoleSampleValid = false;
	bool bRoleIdentityRejected = false;
	bool bWarnedRoleIdentityMismatch = false;
	int32 RoleSampleGeneration = 0;
	int32 RoleSampleVehicleId = INDEX_NONE;
	int64 RoleSampleLayoutId = 0;
	float RoleSampleTimeSeconds = 0.0f;
	struct FCirrovaRoleRawWheelCache
	{
		int32 StableId = -1;
		float TravelM = 0.0f;
		float SteerAngleDegrees = 0.0f;
		float SpinAngleRad = 0.0f;
		bool bInContact = false;
	};
	TArray<FCirrovaRoleRawWheelCache> RoleRawSamples;
	mutable TArray<FCirrovaRoleDiagnostic> RoleRuntimeDiagnostics;
	int32 GraphEdgeCount = 0;
	int32 GraphPortCount = 0;
	int32 RotationalIslandCount = 0;

	// 最近输出缓存（遥测读取）。
	FVector LastEffectiveGravityMps2 = FVector(0.0f, 0.0f, -9.8f);
	FVector LastEffectiveWorldUp = FVector(0.0f, 0.0f, 1.0f);
	bool bLastStabilityConstraintActive = false;
	bool bLastPitchRollLimitActive = false;
	int32 LastShiftPhase = 0;
	float LastClutchReleaseTimer = 0.0f;
	float LastLatencyTimer = 0.0f;
	float LastWheelSpeedAtClutchRPM = 0.0f;
	bool bLastShiftBlockedBySlip = false;
	int32 LastTirePolicyRejectedCount = 0;
	int32 LastFullProbeCount = 0;
	int32 LastPredictionCount = 0;
	int32 LastSkippedNoContactCount = 0;
	int32 LastPredictionInvalidatedCount = 0;
	bool bLastLeanAssistEnabled = false;
	bool bLastLeanAssistActive = false;
	float LastLeanTargetAngleDeg = 0.0f;
	float LastLeanCurrentAngleDeg = 0.0f;
	float LastLeanAssistTorqueNm = 0.0f;
	bool bLastLeanSteeringLimited = false;
	float LastLeanIntegralRadS = 0.0f;
	FVector LastLeanTargetWorld = FVector(0.0f, 0.0f, 1.0f);
	bool bLastTrackedVehicle = false;
	float LastLeftTrackOmega = 0.0f;
	float LastRightTrackOmega = 0.0f;
	TArray<FCirrovaTrackTelemetry> LastTrackTelemetry;
	int32 LastCylinderProbeFallbackCount = 0;
	bool bLastCylinderProbeApproximate = false;
	bool bLastNativeSuspensionDisabledByForcePoint = false;
	bool bLastUseImplicitIslandSolve = false;
	int32 LastStepHookCount = 0;
	int32 LastPersistentStateRestoredCount = 0;
	int32 LastPersistentStateRejectedCount = 0;
	FVector LastLeanAssistLinearImpulseNs = FVector::ZeroVector;
	bool bLastLeanAssistLinearCompensated = false;

	// 生命周期与配置。
	bool bBeginPlayCalled = false;
	bool bHasPhysicsState = false;
	bool bPhysicsStateActive = false;
	bool bEndedPlay = false;
	bool bInitializationFailed = false;

	// 网络物理预测与状态快照。
	UPROPERTY(Transient)
	TObjectPtr<UNetworkPhysicsComponent> NetworkPhysicsComponent = nullptr;
	TSharedPtr<FCirrovaNetworkBridge> NetworkBridge;
	bool bOwnsNetworkPhysicsComponent = false;
	bool bNetworkDataHistoryCreated = false;
	bool bNetworkPhysicsPredictionActive = false;
	bool bNetworkInitLogged = false;
	bool bNetworkCreationWarned = false;
	bool bHasLocallyControlledOverride = false;
	bool bLocallyControlledOverride = false;
	bool bWarnedLocallyControlledOverride = false;
	bool bDisassembled = false;
	bool bWarnedNoPhysicsRoot = false;
	bool bWarnedPendingInit = false;
	IPhysicsProxyBase* PhysicsProxyOverride = nullptr;
	IPhysicsProxyBase* ActiveRootProxy = nullptr;
	uint64 PlanRevisionBase = 0;
	TArray<bool> WheelEnabled;

	// 输出快照与插值/事件状态。
	TArray<FCirrovaInterpolatedWheelState> InterpolatedWheels;
	TArray<uint8> WheelTouchPrev;
	TArray<uint8> WheelSlipPrev;
	TArray<uint8> WheelLockedPrev;
	TArray<uint8> WheelBottomedPrev;
	TArray<uint8> WheelBaselinePending;
	TArray<int32> WheelStableIds;
	TArray<int32> ActiveWheelConfigIndices;
	bool bHasReceivedOutput = false;
	int32 LastGearOutput = 0;
	bool bGearEventBaselineValid = false;
	int64 LastConfirmedRevision = 0;
	TArray<TPair<FName, int64>> LastConfirmedModules;
	TMap<int32, FCirrovaWheelCarryState> WheelRecycleStates;
	TArray<int32> WheelRecycleOrder;
	TArray<FCirrovaWheelCarryState> PendingWheelCarryStates;

	// 遥测派生状态（来自最近输出）。
	float LastEngineTorqueNm = 0.0f;
	float LastClutchEngagement = 1.0f;
	float LastTCSModulation = 1.0f;
	int32 CurrentGearState = 1;
	int32 TargetGearState = 1;
	bool bShiftingState = false;
	float GearRatioState = 0.0f;
	float LastForwardSpeedMps = 0.0f;
	float LastVehicleSpeedMps = 0.0f;
	float LastWheelBaseShiftTimer = 0.0f;
	float LastWheelBaseHysteresisTimer = 0.0f;
	bool bLastHasGearBaseline = false;
	int32 LastEngagedGearState = 0;
	bool bLastAutoShiftArmed = false;
	bool bLastNeutralRequested = false;
	float LastChangeUpRPM = 0.0f;
	float LastChangeDownRPM = 0.0f;

	// 骨骼/模块动画与碰撞抑制状态。
	mutable FCriticalSection AnimationSnapshotCS;
	TArray<FCirrovaBoneAnimation> SkeletalAnimationSnapshot;
	TArray<FCirrovaSuppressedComponentState> SuppressedComponents;
	uint64 LastSuppressionCheckFrame = TNumericLimits<uint64>::Max();
	TMap<int64, FCirrovaModuleAnimationState> ModuleAnimationCache;

	// 性能测量（原始输出物理 dt）。
	CirrovaEngine::FCirrovaPerformanceMeasure PerformanceMeasure{};

#pragma endregion

public:
#pragma region Constructors

	UCirrovaVehicleComponent();

#pragma endregion

#pragma region ActorComponent Interface

	virtual bool ShouldCreatePhysicsState() const override;
	virtual void OnCreatePhysicsState() override;
	virtual void OnDestroyPhysicsState() override;
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual void TickComponent(
		float DeltaTime,
		ELevelTick TickType,
		FActorComponentTickFunction* ThisTickFunction
	) override;

#pragma endregion

#pragma region API

	// 设置油门输入 [0, 1]。
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|API",
		meta = (DisplayName = "设置油门")
	)
	void SetThrottle(float Value);

	// 设置转向输入 [-1, 1]，正值为左转。
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|API",
		meta = (DisplayName = "设置转向")
	)
	void SetSteering(float Value);

	// 设置制动输入 [0, 1]。
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|API",
		meta = (DisplayName = "设置制动")
	)
	void SetBrake(float Value);

	// 设置手刹输入 [0, 1]。
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|API",
		meta = (DisplayName = "设置手刹")
	)
	void SetHandbrake(float Value);

	// 设置挡位：0 为空挡，k 选择第 k 个传动比。
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|API",
		meta = (DisplayName = "设置挡位")
	)
	void SetGear(int32 Gear);

	// 通过模块配置索引设置其通道电平；共享通道最后一次写入生效。
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|模块",
		meta = (DisplayName = "设置模块触发")
	)
	void SetModuleTrigger(int32 ModuleIndex, bool bTriggered);

	/** 设置命名通道电平。未找到通道（含 None）时返回 false，不唤醒底盘。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|模块", meta = (DisplayName = "设置控制通道"))
	bool SetTriggerChannel(FName Channel, bool bTriggered);

	// 清零全部模块触发状态。
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|模块",
		meta = (DisplayName = "重置模块触发")
	)
	void ResetModuleTriggers();

	/** 在 GT 提交显式接线；成功表示已接受，不表示 PT 已切换。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|模块")
	bool TrySetModuleGraph(const FCirrovaModuleGraphDocument& Document, FString& OutError);

	/** 从 JSON 加载并提交；解析或编译失败不改变当前图。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|模块")
	bool TryLoadModuleGraphJson(const FString& Json, FString& OutError);

	/** 保存 GT 最近接受的显式文档，不等待 PT，也不保存电平或执行器状态。旧列表模式不支持。 */
	UFUNCTION(BlueprintCallable, BlueprintPure = false, Category = "Cirrova载具组件|模块")
	bool TrySaveModuleGraphJson(FString& OutJson, FString& OutError) const;

	/** 最近一次物理步确认已应用的模块修订，未启动时为 0。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|模块")
	int64 GetAppliedModuleRevision() const { return AppliedModuleRevision; }

	/** 查询已发布计划中模块解析出的执行模式与类别掩码；无匹配效应器返回 false。 */
	bool GetModuleExecutionMode(int64 StableId, uint32& OutModeId, uint32& OutClassMask) const;

#pragma endregion

#pragma region Settings

	/** 构建当前配置的解析设置并聚合校验全部错误（不依赖世界/注册，不修改组件）。 */
	bool ValidateResolvedSettings(FString& OutError) const;

	/** 导出当前配置的版本化设置记录二进制与规范 JSON，并返回内容哈希（不修改组件/运行态）。 */
	bool ExportSettingsRecord(
		TArray<uint8>& OutBinary,
		FString& OutJson,
		uint64& OutHash,
		FString& OutError
	) const;

	/** 解码版本化设置记录并输出规范 JSON 与内容哈希；未知版本/字段/非法值失败。 */
	static bool DecodeSettingsRecord(
		const TArray<uint8>& InBinary,
		FString& OutJson,
		uint64& OutHash,
		FString& OutError
	);

	/** 当前配置解析设置的内容哈希；无法解析/校验时返回 0。 */
	uint64 GetResolvedSettingsHash() const;

	/** 当前配置解析设置的规范 JSON；无法解析/校验时返回空字符串。 */
	FString GetResolvedSettingsJson() const;

	/** 设置自定义摩擦合成策略（GT 保存，下次构建/重建写入不可变设置）；空恢复默认行为。 */
	void SetFrictionCombinePolicy(
		TSharedPtr<const CirrovaEngine::ICirrovaFrictionCombinePolicy> InPolicy
	);
	TSharedPtr<const CirrovaEngine::ICirrovaFrictionCombinePolicy> GetFrictionCombinePolicy() const;

	/** 设置自定义轮胎最大冲量/力限策略（GT 保存，下次构建/重建写入不可变设置）；空恢复默认行为。 */
	void SetTireMaxImpulsePolicy(
		TSharedPtr<const CirrovaEngine::ICirrovaTireMaxImpulsePolicy> InPolicy
	);
	TSharedPtr<const CirrovaEngine::ICirrovaTireMaxImpulsePolicy> GetTireMaxImpulsePolicy() const;

	/** 注册载具阶段钩子（GT；按注册顺序冻结到下次构建/发布的不可变设置）。 */
	void AddStepHook(TSharedPtr<ICirrovaVehicleStepHook> Hook);

	/** 注销载具阶段钩子（按对象地址匹配）。 */
	void RemoveStepHook(TSharedPtr<ICirrovaVehicleStepHook> Hook);

	/** 清空全部阶段钩子。 */
	void ClearStepHooks();

	/** 设置显式履带左右比输入（[-1,1]）；再次置空后回退默认映射。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "设置履带左右比"))
	void SetTrackRatios(float Left, float Right);

	/** 清除显式履带左右比输入，恢复默认履带比映射。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "清除履带左右比"))
	void ClearTrackRatios();
	bool HasExplicitTrackRatios() const { return bHasExplicitTrackRatios; }

	/** 当前已注册的阶段钩子列表（只读）。 */
	const TArray<TSharedPtr<ICirrovaVehicleStepHook>>& GetStepHooks() const { return StepHooks; }

#pragma endregion

#pragma region Input API

	/** 设置离合器踏板 [0,1]；0=接合，1=分离。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "设置离合"))
	void SetClutch(float Value);

	/** 设置推进增压 [0,1]。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "设置增压"))
	void SetBoost(float Value);

	/** 运行时设置重力覆盖（m/s²，GT 排队到下一物理步生效）；非有限或幅度超过 10000 时忽略并告警。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|物理", meta = (DisplayName = "设置重力覆盖"))
	void SetGravityOverride(const FVector& GravityMps2);

	/** 清除运行时重力覆盖，回落到组件配置。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|物理", meta = (DisplayName = "清除重力覆盖"))
	void ClearGravityOverride();

	/** 获取当前生效的重力覆盖（运行时优先，其次组件配置值）；不表示是否启用。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|物理", meta = (DisplayName = "获取重力覆盖"))
	FVector GetGravityOverride() const;

	/** 是否存在运行时或组件配置的启用覆盖。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|物理", meta = (DisplayName = "有重力覆盖"))
	bool HasGravityOverride() const;

	/** 设置俯仰控制 [-1,1]。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "设置俯仰"))
	void SetPitch(float Value);

	/** 设置横滚控制 [-1,1]。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "设置横滚"))
	void SetRoll(float Value);

	/** 设置偏航控制 [-1,1]。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "设置偏航"))
	void SetYaw(float Value);

	/** 设置自动挡倒挡方向请求。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "设置倒挡请求"))
	void SetReverse(bool bReverse);

	/** 设置目标挡位请求（手动逐挡/绝对）：0 空挡，正前进，负倒挡。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "设置挡位请求"))
	void SetGearInput(int32 Gear);

	/** 请求变速箱回到空挡（持续脉冲至输出确认空挡）。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "请求空挡"))
	void ResetTransmissionToNeutral();

	/** 声明命名输入通道及类型。 */
	void AddInput(FName Name, ECirrovaChannelType Type);

	// 命名输入通道（带缓冲动作）。
	void SetInputBool(FName Name, bool Value, ECirrovaInputBufferAction Action = ECirrovaInputBufferAction::Override);
	void SetInputInteger(FName Name, int32 Value, ECirrovaInputBufferAction Action = ECirrovaInputBufferAction::Override);
	void SetInputAxis1D(FName Name, float Value, ECirrovaInputBufferAction Action = ECirrovaInputBufferAction::Override);
	void SetInputAxis2D(FName Name, const FVector2D& Value, ECirrovaInputBufferAction Action = ECirrovaInputBufferAction::Override);
	void SetInputAxis3D(FName Name, const FVector& Value, ECirrovaInputBufferAction Action = ECirrovaInputBufferAction::Override);

	// 只读状态通道（不进入控制帧，仅随快照传递）。
	void SetStateBool(FName Name, bool Value);
	void SetStateInteger(FName Name, int32 Value);
	void SetStateFloat(FName Name, float Value);
	void SetStateVector2D(FName Name, const FVector2D& Value);
	void SetStateVector3D(FName Name, const FVector& Value);

	/** 切换输入生产者类；空表示默认生产者。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "设置输入生产者类"))
	void SetInputProducerClass(TSubclassOf<UCirrovaVehicleInputProducer> ProducerClass);

	/** 获取当前输入生产者。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|输入", meta = (DisplayName = "获取输入生产者"))
	UCirrovaVehicleInputProducer* GetInputProducer() const { return InputProducer; }

	/** 批量设置控制闸门。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "设置多个控制启用"))
	void SetControlsEnabled(const TArray<FName>& Names, bool bEnabled);

	/** 启用或禁用全部控制通道（不含系统通道）。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "设置全部控制启用"))
	void SetAllControlsEnabled(bool bEnabled);

	/** 获取当前被禁用的控制通道名。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|输入", meta = (DisplayName = "获取被禁用控制"))
	TArray<FName> GetDisabledControls() const;

	/** 设置浮点控制量化级数；0 不量化。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "设置输入量化级数"))
	void SetInputQuantizationSteps(int32 Steps);

	/** 设置通道平滑升/降速率（单位/秒）；0 不限。 */
	void SetInputSmoothing(FName Name, float RiseRatePerSecond, float FallRatePerSecond);

	/** 开始录制最终控制帧。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "开始录制输入"))
	void StartInputRecording();

	/** 停止录制。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|输入", meta = (DisplayName = "停止录制输入"))
	void StopInputRecording();

	/** 已录制帧数。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|输入", meta = (DisplayName = "录制帧数"))
	int32 GetRecordedFrameCount() const { return RecordedFrames.Num(); }

	/** 以录制帧开始回放（替换当前输入生产者）。 */
	void StartPlayback(bool bLoop = true);

	/** 以给定帧开始回放。 */
	void StartPlaybackFrames(const TArray<FCirrovaControlFrame>& Frames, bool bLoop = true);

	/** 停止回放并恢复回放前的输入生产者。 */
	void StopPlayback();

	/** 是否处于回放状态。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|输入", meta = (DisplayName = "是否回放中"))
	bool IsPlaybackActive() const { return PlaybackInputProducer != nullptr; }

#pragma endregion

#pragma region Topology and State API

	/** 从当前组件配置重建拓扑；失败保留旧计划与修订号。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|拓扑", meta = (DisplayName = "重建拓扑"))
	bool TryRebuildTopology(FString& OutError);

	/** 启用/禁用指定车轮并重建拓扑。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|拓扑", meta = (DisplayName = "设置车轮启用"))
	bool SetWheelEnabled(int32 WheelIndex, bool bEnabled);

	/** 查询车轮配置是否启用。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|拓扑", meta = (DisplayName = "车轮是否启用"))
	bool IsWheelEnabled(int32 WheelIndex) const;

	/** 以部件快照重建车轮集合；空快照在已有拓扑时清空拓扑。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|拓扑", meta = (DisplayName = "应用部件快照"))
	bool TryApplyParts(const TArray<FCirrovaPartSnapshot>& Parts, FString& OutError);

	/** 重挂轮部件到指定轴（合并为新计划的原子补丁）。 */
	bool TryReparentPart(int64 WheelStableId, int32 NewAxleIndex, FString& OutError);

	/** 原位更新指定稳定标识车轮的角速度上限并重建。 */
	bool TrySetWheelSpeedLimit(int64 WheelStableId, float LimitRadPerSec, FString& OutError);

	/** 清空驾驶输入并把物理线程状态重置到初始值（不重建物理状态）。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|状态", meta = (DisplayName = "重置载具状态"))
	void ResetVehicleState();

	/** 传送底盘物理体并刷新下一物理步接触/约束。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|状态", meta = (DisplayName = "传送载具"))
	void TeleportVehicle(const FTransform& Transform, bool bSweep);

	/** 外部指定底盘物理代理（覆盖自动解析）；空清除。 */
	void SetPhysicsProxyOverride(IPhysicsProxyBase* Proxy);

	/** 清除外部物理代理覆盖并回到自动解析。 */
	void ClearPhysicsProxyOverride();

	/** 当前外部物理代理覆盖（无则 nullptr）。 */
	IPhysicsProxyBase* GetPhysicsProxyOverride() const { return PhysicsProxyOverride; }

	/** 目标挡位输出查询。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|SPI", meta = (DisplayName = "获取目标挡位"))
	int32 GetTargetGear() const { return TargetGearState; }

	/** 是否处于换挡过渡。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|SPI", meta = (DisplayName = "是否换挡中"))
	bool IsShifting() const { return bShiftingState; }

	/** 当前挡位有效齿比（含主减速比与符号）。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|SPI", meta = (DisplayName = "当前齿比"))
	float GetGearRatio() const { return GearRatioState; }

	/** 原动机净扭矩（N·m）。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|SPI", meta = (DisplayName = "获取发动机扭矩"))
	float GetEngineTorque() const { return LastEngineTorqueNm; }

	/** 车速（m/s）。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|SPI", meta = (DisplayName = "获取车速 (m/s)"))
	float GetVehicleSpeedMps() const { return LastVehicleSpeedMps; }

	/** 离合器接合量 [0,1]。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|SPI", meta = (DisplayName = "获取离合器接合量"))
	float GetClutchEngagement() const { return LastClutchEngagement; }

	/** 全局 TCS 调制 [0,1]。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|SPI", meta = (DisplayName = "获取 TCS 调制"))
	float GetTCSModulation() const { return LastTCSModulation; }

	/** 插值后的逐轮表现状态（供动画/表现）。 */
	const TArray<FCirrovaInterpolatedWheelState>& GetInterpolatedWheelStates() const { return InterpolatedWheels; }

	/** 当前拓扑中指定轮的稳定标识；越界返回 -1。 */
	int32 GetWheelStableId(int32 WheelIndex) const;

	/** 按稳定标识查找当前拓扑轮索引；不存在返回 -1。 */
	int32 FindWheelIndexByStableId(int64 StableId) const;

#pragma endregion

#pragma region Role Observation

	/** 解析车轮角色并提供当前代次/布局的只读句柄；不读取物理线程运行态。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|角色", meta = (DisplayName = "解析车轮角色"))
	ECirrovaRoleQueryResult ResolveWheelRole(FName RoleName, FCirrovaRoleHandle& OutHandle) const;

	/** 读取任意角色字段的当前只读样本（车轮或模块提供者）。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|角色", meta = (DisplayName = "读取角色字段"))
	ECirrovaRoleQueryResult ReadRoleField(FName RoleName, FName Field, FCirrovaRoleFieldSample& OutSample) const;

	/** 读取角色的原始物理步样本；与表现插值视图分离。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|角色", meta = (DisplayName = "读取车轮角色原始样本"))
	ECirrovaRoleQueryResult ReadWheelRoleRaw(const FCirrovaRoleHandle& Handle, FCirrovaWheelRoleSample& OutSample) const;

	/** 读取角色的表现插值视图；不改变原始样本与任何物理状态。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|角色", meta = (DisplayName = "读取车轮角色表现样本"))
	ECirrovaRoleQueryResult ReadWheelRolePresentation(const FCirrovaRoleHandle& Handle, FCirrovaWheelRoleSample& OutSample) const;

	/** 聚合角色声明、提供者映射、布局与数据身份诊断。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|角色", meta = (DisplayName = "获取角色诊断"))
	TArray<FCirrovaRoleDiagnostic> GetRoleDiagnostics() const;

	/** GT 缓存的拓扑计数诊断（最近一次构建计划；不读取物理线程运行态）。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|角色", meta = (DisplayName = "获取角色拓扑计数"))
	FCirrovaRoleTopologySnapshot GetRoleTopologySnapshot() const;

	/** 静态校验定义并在当前实例上解析安装绑定；不修改组件或运行中的车辆。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|定义", meta = (DisplayName = "校验载具定义"))
	TArray<FCirrovaDefinitionDiagnostic> ValidateVehicleDefinition(UCirrovaVehicleDefinition* Definition) const;

	/** 应用定义资产；校验失败或重建失败不改变运行中的车辆。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|定义", meta = (DisplayName = "应用载具定义"))
	bool TryApplyVehicleDefinition(
		UCirrovaVehicleDefinition* Definition,
		TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics
	);

	/** 移除定义资产并安全停机到未配置状态；成功返回 true。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|定义", meta = (DisplayName = "清除载具定义"))
	bool TryClearVehicleDefinition(TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics);

	/** 最近一次校验/应用/清除的诊断。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|定义", meta = (DisplayName = "获取定义诊断"))
	TArray<FCirrovaDefinitionDiagnostic> GetDefinitionDiagnostics() const { return DefinitionDiagnostics; }

	/** 当前是否处于资产定义模式。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|定义", meta = (DisplayName = "是否使用载具定义"))
	bool HasActiveVehicleDefinition() const { return bDefinitionActive; }

	/** 当前生效的定义资产；未处于定义模式时为空。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|定义", meta = (DisplayName = "获取生效定义"))
	UCirrovaVehicleDefinition* GetActiveVehicleDefinition() const { return bDefinitionActive ? VehicleDefinition.Get() : nullptr; }

	/** 当前生效的轮配置；未激活定义时为空数组。 */
	const TArray<FCirrovaWheelConfig>& GetActiveWheelConfigs() const;

	/** 当前生效的轴配置；未激活定义时为空数组。 */
	const TArray<FCirrovaAxleConfig>& GetActiveAxles() const;

	/** 当前生效的驱动布局；未激活定义时为 AWD。 */
	ECirrovaDriveLayout GetActiveDriveLayout() const;

	/** 查询角色有效提供者绑定及其来源（资产默认或实例覆盖）。 */
	bool TryGetEffectiveRoleBinding(FName RoleName, FCirrovaEffectiveRoleBinding& OutBinding) const;

	/** 查询已冻结的角色安装位姿（底盘局部 cm）；未解析返回 false。 */
	bool TryGetResolvedRoleMountPose(FName RoleName, FTransform& OutChassisLocal) const;

#if WITH_DEV_AUTOMATION_TESTS
	/** 测试专用：直接写入预设轮/轴/驱动布局与角色配置并激活组件，不依赖定义资产。 */
	void SetTestPresetConfiguration(
		const TArray<FCirrovaWheelConfig>& InWheelConfigs,
		const TArray<FCirrovaAxleConfig>& InAxles,
		ECirrovaDriveLayout InDriveLayout,
		const TArray<FCirrovaRoleDeclaration>& InRoleDeclarations,
		const TArray<FCirrovaRoleProviderBinding>& InRoleProviderBindings);
#endif

#pragma endregion

#pragma region Programmable Topology and Observation

	/** 标准车预设生成器：由当前组件配置构造拓扑规格，不修改状态。 */
	FCirrovaVehicleTopologySpec BuildStandardVehicleTopology() const;

	/** 校验显式整车图并设为候选；失败保留旧配置并返回诊断，不触发物理重建。 */
	bool TrySetVehicleTopology(const FCirrovaVehicleTopologySpec& Topology, FString& OutError);

	/** 清除显式拓扑候选，恢复标准预设入口。 */
	void ClearVehicleTopology();

	/** 是否存在显式拓扑候选。 */
	bool HasExplicitVehicleTopology() const { return bHasExplicitVehicleTopology; }

	/** 最近一次拓扑校验/构建诊断。 */
	TArray<FCirrovaTopologyDiagnostic> GetTopologyDiagnostics() const { return TopologyDiagnostics; }

	/** 按精确修订获取 GT 计划；未注册返回 false，不用最新计划代替。 */
	bool GetGtPlanForRevision(int64 Revision, FCirrovaGtPlan& OutPlan) const;

	/** 当前已确认修订的 GT 计划。 */
	bool GetAppliedGtPlan(FCirrovaGtPlan& OutPlan) const;

	/** 已确认的模块修订号。 */
	int64 GetConfirmedModuleRevision() const;

	/** 读取只读观测最近一次有效样本；未知键返回 false。 */
	bool TryGetObservationSample(FName StableKey, FCirrovaObservationSample& OutSample) const;

	/** 读取模块输出值（按稳定 ID 与输出键）。 */
	bool TryGetModuleOutputValue(int64 StableId, FName Key, FCirrovaModuleOutputValue& OutValue) const;

	/** 因旧修订或布局不匹配被丢弃的输出帧计数。 */
	int32 GetStaleOutputFrameCount() const { return StaleOutputFrameCount; }

	/** 只读运行期统计快照：GT 阶段耗时、队列峰值、容器重分配、网络字节与修订滞留。 */
	FCirrovaVehicleRuntimeStats GetRuntimeStats() const;

	/** 重置运行期统计（阶段耗时、峰值、重分配计数、网络字节与 stale 计数）。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|诊断", meta = (DisplayName = "重置运行期统计"))
	void ResetRuntimeStats();

#pragma endregion

#pragma region Gameplay Behavior

	/** 设置 GT 行为模板（每个模板按车辆/模块/行为 ID 复制实例；不启动计时器）。 */
	void SetGameplayBehaviorTemplates(const TArray<UCirrovaGameplayBehavior*>& Templates);
	/** 清除全部行为模板并停用/释放现有实例。 */
	void ClearGameplayBehaviorTemplates();
	/** 当前模板列表副本。 */
	TArray<UCirrovaGameplayBehavior*> GetGameplayBehaviorTemplates() const;
	/** 开关玩法行为调度；关闭时停用并释放实例，重新开启后按确认修订重建。 */
	void SetGameplayEnabled(bool bEnabled);
	bool IsGameplayEnabled() const { return bGameplayEnabled; }
	int32 GetGameplayBehaviorInstanceCount() const;
	int32 GetGameplaySubscriptionCount() const;
	int32 GetGameplayTimerCount() const;
	TArray<FCirrovaGameplayDiagnostic> GetGameplayDiagnostics() const;
	bool GetGameplayBehaviorState(
		FName ModuleType,
		int64 ModuleStableId,
		FName BehaviorId,
		ECirrovaBehaviorLifecycleState& OutState
	) const;
	UCirrovaGameplayBehavior* FindGameplayBehaviorInstance(
		FName ModuleType,
		int64 ModuleStableId,
		FName BehaviorId
	) const;
	bool TryGetGameplayFlag(FName Key, bool& bOutValue) const;
	void SetGameplayFlag(FName Key, bool bValue);
	/** 发布通用 GT 玩法数值（如泵速/流量/库存液位），供表现 GameplayValue 源读取。 */
	void SetGameplayValue(FName Key, float Value);
	bool TryGetGameplayValue(FName Key, float& OutValue) const;
	TMap<FName, float> GetGameplayControlRequests() const;
	TArray<FCirrovaGameplayEvent> GetGameplayEvents() const;
	int32 GetGameplayEventCount(FName Key) const;
	FCirrovaGameplayBehaviorTransition GetLastGameplayBehaviorTransition() const;
	int32 GetGameplayEvaluationCount(
		FName ModuleType,
		int64 ModuleStableId,
		FName BehaviorId
	) const;

	/** 项目提供的只读观测提供者（如发动机温度）；仅查询被订阅的键。 */
	void AddGameplayObservationProvider(
		FName ProviderId,
		UObject* Owner,
		TFunction<bool(FName Key, float& OutValue)> Query
	);
	void ClearGameplayObservationProviders();
	/** 项目伤害/冲量/离散动作/通用接口能力；未设置时相应请求被显式拒绝并诊断。 */
	void SetGameplayDamageHandler(TFunction<void(const FCirrovaGameplayDamageRequest&)> Handler);
	void SetGameplayImpulseHandler(TFunction<void(const FCirrovaGameplayImpulseRequest&)> Handler);
	void SetGameplayDiscreteActionHandler(
		TFunction<void(const FCirrovaGameplayDiscreteActionRequest&)> Handler
	);
	void SetGameplayProjectCallHandler(TFunction<bool(const FCirrovaGameplayProjectCall&)> Handler);
	void ClearGameplayProjectHandlers();

#pragma endregion

#pragma region Presentation Binding

	/** 替换表现绑定并立即重建计划；旧目标恢复静止位姿/可见性。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|表现", meta = (DisplayName = "设置表现绑定"))
	void SetPresentationBindings(const TArray<FCirrovaPresentationBinding>& Bindings);

	/** 清空表现绑定并恢复旧目标静止位姿/可见性。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|表现", meta = (DisplayName = "清空表现绑定"))
	void ClearPresentationBindings();

	/** 开关表现；关闭时恢复目标，不触及碰撞抑制或物理根。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|表现", meta = (DisplayName = "设置表现启用"))
	void SetPresentationEnabled(bool bEnabled);

	/** 表现是否启用。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|表现", meta = (DisplayName = "表现是否启用"))
	bool IsPresentationEnabled() const { return bPresentationEnabled; }

	/** 逐项校验当前表现绑定（角色、来源、目标、重复写入、非法值）；不修改状态。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|表现", meta = (DisplayName = "校验表现绑定"))
	TArray<FCirrovaPresentationDiagnostic> ValidatePresentationBindings() const;

	/** 最近一次计划重建与运行期诊断。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|表现", meta = (DisplayName = "获取表现诊断"))
	TArray<FCirrovaPresentationDiagnostic> GetPresentationDiagnostics() const { return PresentationDiagnostics; }

	/** 当前有效角色名称列表（资产定义或旧角色声明）。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|表现", meta = (DisplayName = "获取表现角色名"))
	TArray<FName> GetPresentationRoleNames() const;

	/** 当前表现绑定数量。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|表现", meta = (DisplayName = "获取表现绑定数量"))
	int32 GetPresentationBindingCount() const { return PresentationBindings.Num(); }

	/** 读取指定绑定最近一次成功输出的样本；尚未输出返回 false。 */
	bool TryGetPresentationSample(int32 BindingIndex, FCirrovaPresentationSample& OutSample) const;

	/** 当前表现处理器实例数量（GT）。 */
	int32 GetPresentationHandlerInstanceCount() const;

	/** 按模块稳定 ID 查找表现处理器实例（GT）；未找到返回空。 */
	UCirrovaPresentationHandler* FindPresentationHandlerInstance(int64 ModuleStableId) const;

#pragma endregion

#pragma region Visual and Socket API

	/** 获取碰撞抑制绑定列表。 */
	const TArray<FCirrovaCollisionBinding>& GetCollisionBindings() const { return CollisionBindings; }

	/** 替换碰撞抑制绑定并立即应用。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|表现", meta = (DisplayName = "设置碰撞抑制绑定"))
	void SetCollisionBindings(const TArray<FCirrovaCollisionBinding>& Bindings);

	/** 清空碰撞抑制绑定并恢复原碰撞状态。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|表现", meta = (DisplayName = "清空碰撞抑制绑定"))
	void ClearCollisionBindings();

	/** 按当前碰撞抑制绑定应用或恢复目标组件碰撞状态。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|表现", meta = (DisplayName = "应用碰撞抑制绑定"))
	void ApplyCollisionBindings();

	/** 是否存在命名附件点（显式列表优先，其次根组件插槽）。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|插槽", meta = (DisplayName = "存在插槽"))
	bool HasSocket(FName SocketName) const;

	/** 查询附件点变换；不支持的空间返回 false。 */
	bool GetSocketTransform(FName SocketName, FTransform& OutWorld, ERelativeTransformSpace Space = RTS_World) const;

	/** 获取全部附件点名（合并显式列表与根组件插槽并去重）。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|插槽", meta = (DisplayName = "获取插槽名"))
	void GetSocketNames(TArray<FName>& OutNames) const;

	/** 获取指定 StableId 模块的最近动画状态（GT 缓存；未找到返回 false）。 */
	bool GetModuleAnimationState(int64 StableId, FCirrovaModuleAnimationState& OutState) const;

	/** 线程安全骨骼动画快照拷贝（动画线程使用）。 */
	void GetSkeletalAnimationSnapshot(TArray<FCirrovaBoneAnimation>& Out) const;

	/** 获取性能测量结果（按物理步累积）。 */
	CirrovaEngine::FCirrovaPerformanceMeasure GetPerformanceMeasure() const { return PerformanceMeasure; }

	/** 清零性能测量。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|性能", meta = (DisplayName = "重置性能测量"))
	void ResetPerformanceMeasure();

	/** 添加车轮探针忽略的 Actor（Owner 始终忽略）。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|轮胎", meta = (DisplayName = "添加忽略 Actor"))
	void AddActorToIgnore(AActor* Actor);

	/** 移除车轮探针忽略的 Actor。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|轮胎", meta = (DisplayName = "移除忽略 Actor"))
	void RemoveActorFromIgnore(AActor* Actor);

#pragma endregion

#pragma region SPI

	// 发动机转速（RPM）。
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|SPI",
		meta = (DisplayName = "获取发动机转速")
	)
	float GetEngineRPM() const;

	/** 构建当前载具遥测快照；组件未激活时返回 bValid=false。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|遥测",
		meta = (DisplayName = "获取载具遥测")
	)
	FCirrovaVehicleTelemetry GetVehicleTelemetry() const;

	/** 原动机最大转速（RPM）；无法解析时为 0。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|SPI",
		meta = (DisplayName = "获取发动机最大转速")
	)
	float GetEngineMaxRPM() const;

	/** 底盘当前车速（km/h）。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|SPI",
		meta = (DisplayName = "获取车速 (km/h)")
	)
	float GetVehicleSpeedKmh() const;

	/** 当前挡位：0 空挡，负值倒挡，正值前进挡。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|SPI",
		meta = (DisplayName = "获取当前挡位")
	)
	int32 GetCurrentGear() const;

	/** 是否处于倒挡。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|SPI",
		meta = (DisplayName = "是否倒车")
	)
	bool IsReversing() const;

	/** 是否由本地玩家控制（网络判定：SimulatedProxy 恒为非本地）。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|SPI",
		meta = (DisplayName = "本地控制")
	)
	bool IsLocallyControlled() const;

	/** 设置命名控制闸门；关闭后该通道以类型中性值进入物理步。 */
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|API",
		meta = (DisplayName = "设置控制启用")
	)
	void SetControlEnabled(FName Name, bool bEnabled);

	/** 查询命名控制闸门是否启用；未记录的通道默认启用。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|API",
		meta = (DisplayName = "控制是否启用")
	)
	bool IsControlEnabled(FName Name) const;

	/** 设置原动机启用（映射到 EngineEnabled 控制通道）。 */
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|API",
		meta = (DisplayName = "设置引擎启用")
	)
	void SetEngineEnabled(bool bEnabled);

	// 指定车轮角速度（rad/s）。
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|SPI",
		meta = (DisplayName = "获取车轮角速度")
	)
	float GetWheelAngularVelocity(int32 WheelIndex) const;

	// 是否有任一车轮接地。
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|SPI",
		meta = (DisplayName = "是否接地")
	)
	bool IsGrounded() const;

	// 最近一次物理步的车轮遥测快照（只读）。
	const TArray<FCirrovaWheelState>& GetWheelStates() const { return WheelStates; }

	// 最近一次物理步的发动机角速度（rad/s）。
	float GetEngineOmega() const { return EngineOmega; }

	// 轮胎是否以求解器约束耦合；false 表示外力回退。
	bool IsTireConstraintCoupling() const { return bDebugTireConstraintCoupling; }

	// 轮胎耦合的内部子步数；约束模式恒为 1。
	int32 GetAppliedSubsteps() const { return DebugAppliedSubsteps; }

	// 最近一次物理步的求解器步长（s）。
	float GetSolverDeltaTime() const { return DebugSolverDeltaTime; }

	// 指定车轮的多行遥测文本，供调试 HUD 直接显示。
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|调试",
		meta = (DisplayName = "获取车轮调试文本")
	)
	FString GetWheelDebugText(int32 WheelIndex) const;

	/** 调试诊断字符串（RPM/倾角/悬挂/接触 LOD/降级/稳定性/履带等；Shipping 构建返回空）。 */
	FString GetDebugDiagnosticsString() const;

	// 将耦合诊断与全部车轮遥测写入日志，供对照测试采集。
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|调试",
		meta = (DisplayName = "输出调试快照")
	)
	void LogDebugSnapshot() const;

#pragma endregion

#pragma region Scheduler Interface

	// 由调度器在物理步进前调用：写入驾驶输入、模块图输入通道电平与底盘代理。
	void ProduceAsyncInput(FCirrovaVehicleAsyncInput& Out, float DeltaTime);

	// 由调度器在注册后调用：创建原生悬挂约束，失败时逐轮回退为弹簧力施加。
	void InitializeSuspensionConstraints(FCirrovaVehicleRuntime& Runtime);

	// 由调度器在物理步进后调用：刷新游戏线程快照并广播接地事件。
	void ConsumeAsyncOutput(const FCirrovaVehicleOutput& In);

#pragma endregion

#pragma region Network Physics & State Snapshot

	/** 设置显式本地控制覆盖（SimulatedProxy 恒为非本地，忽略并限频告警）。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|网络", meta = (DisplayName = "设置本地控制"))
	void SetLocallyControlled(bool bInLocallyControlled);

	/** 清除显式本地控制覆盖，回到网络组件/默认判定。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|网络", meta = (DisplayName = "清除本地控制覆盖"))
	void ClearLocallyControlledOverride();

	/** 是否存在显式本地控制覆盖。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|网络", meta = (DisplayName = "有本地控制覆盖"))
	bool HasLocallyControlledOverride() const { return bHasLocallyControlledOverride; }

	/** 网络物理预测路径当前是否生效（引擎开关 + 网络组件就绪）。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|网络", meta = (DisplayName = "网络预测是否生效"))
	bool IsNetworkPhysicsPredictionActive() const { return bNetworkPhysicsPredictionActive; }

	/** 当前使用的 UNetworkPhysicsComponent；未启用预测时为空。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|网络", meta = (DisplayName = "获取网络物理组件"))
	UNetworkPhysicsComponent* GetNetworkPhysicsComponent() const { return NetworkPhysicsComponent; }

	/** 物理线程/网络数据回溯访问的桥；未初始化时为空。 */
	FCirrovaNetworkBridge* GetNetworkBridgeForPhysicsThread() const { return NetworkBridge.Get(); }

	/** 是否已因地面代理不支持原生悬挂约束而告警（只读）。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|网络", meta = (DisplayName = "已告警不支持地面代理"))
	bool HasGroundProxyFallbackWarning() const { return bWarnedGroundProxyFallback; }

	/** 保存最后完成物理步的状态快照（同步读取桥镜像）；无可用状态返回 false。 */
	bool TrySaveStateSnapshot(FCirrovaStateSnapshot& OutSnapshot) const;

	/** 排队恢复状态快照（下一物理步边界生效）；协议/记录校验失败返回 false，布局哈希不符时仍按键应用已知记录。 */
	bool TryRestoreStateSnapshot(const FCirrovaStateSnapshot& InSnapshot, FString* OutError = nullptr);

	/** 由调度器在物理步进后调用：消费原始最新输出并生成插值/事件；Previous 可为空。 */
	void ConsumeAsyncOutputs(
		const FCirrovaVehicleOutput* Previous,
		const FCirrovaVehicleOutput& Latest,
		float Alpha
	);

#pragma endregion

private:
	friend struct FCirrovaSettingsAccess;

#pragma region Internal Function

	// 解析设置用底盘质量（kg）：优先缓存物理根，其次拥有者根组件；无效返回 0。
	float ResolveSettingsChassisMassKg() const;

	// 校验组件参数；失败时写入可直接展示的原因。
	bool ValidateConfiguration(FString& OutError) const;

	// 校验防倾杆配置并写入运行态（按活跃轮集映射车轮索引）。
	void BuildAntiRollBars(
		FCirrovaVehicleRuntime& Runtime,
		const TArray<int32>& ActiveWheelIndices
	) const;

	// 从编译产物读取空间装配：悬挂参数、转向控制端口与轮心静止位姿。
	bool ReadSpatialLinks(
		FCirrovaVehicleRuntime& Runtime,
		const TArray<CirrovaContainer::FNodeId>& SuspensionNodes,
		const TArray<CirrovaContainer::FNodeId>& KnuckleNodes,
		const TArray<CirrovaContainer::FNodeId>& WheelNodes,
		const TArray<int32>& ActiveWheelIndices
	);

	// 绘制单轮调试图元。
	void DrawWheelDebug(
		const FCirrovaWheelState& WheelState,
		const FVector& MountWorld,
		const FTransform& ChassisToWorld
	) const;

	// 读取节点端口句柄，失败返回无效 ID。
	CirrovaContainer::FPortId PortOf(CirrovaContainer::FGraph& Graph, CirrovaContainer::FNodeId Node, uint32 Index) const;

	// 建立端口连接，失败时记录日志。
	bool Connect(CirrovaContainer::FGraph& Graph, CirrovaContainer::FPortId SourcePort, CirrovaContainer::FPortId TargetPort) const;

	// 解析拥有者根物理体（类型/物理状态就绪）。
	bool ResolveChassisPrimitive();

	// 幂等初始化/注册；根或调度器未就绪时保留待重试。
	void TryInitializePhysics();

	// 幂等清理/注销。
	void TeardownPhysics(const bool bBroadcast);

	// 网络物理组件创建/注册、数据历史绑定与本地控制同步。
	void InitializeNetworkPhysics();
	void ShutdownNetworkPhysics(const bool bDestroyOwnedComponent);
	void EnsureNetworkBridge();
	void ClearNetworkBridgeState();
	void UpdateLocalControlRelay();
	bool ResolveEngineNetworkPredictionEnabled() const;
	bool ComputeDesiredLocalControl() const;
	IPhysicsProxyBase* ResolveActiveRootProxy() const;

	// 解析模块图节点对应的有效模块定义（含节点级定义引用覆盖）。
	bool ResolveModuleDefinitions(
		const FCirrovaModuleGraphDocument& Document,
		TArray<FCirrovaResolvedModuleDefinition>& OutDefinitions,
		FString& OutError
	) const;
	// 由模块图与解析定义重建行为源、表现规则与处理器绑定（不修改成员状态）。
	void BuildModuleDerivedRuntimeState(
		const FCirrovaModuleGraphDocument& Document,
		const TArray<FCirrovaResolvedModuleDefinition>& ResolvedDefinitions,
		TArray<FCirrovaEffectiveModuleBehaviorSource>& OutBehaviorSources,
		TArray<FCirrovaEffectivePresentationRule>& OutPresentationRules,
		TArray<FCirrovaPresentationHandlerBinding>& OutHandlerBindings
	) const;
	// 编译发布候选模块图并原子更新全部派生运行态；失败时保持原状态不变。
	bool CommitModuleGraphAndDerivedState(
		const FCirrovaModuleGraphDocument& Document,
		const TArray<FCirrovaResolvedModuleDefinition>& ResolvedDefinitions,
		FString& OutError
	);
	// 模块目录热更新订阅与处理（仅 GT）。
	void SubscribeModuleCatalogChanges();
	void UnsubscribeModuleCatalogChanges();
	void HandleModuleCatalogChanged();
	void AppendModuleHotUpdateDiagnostic(const FString& Error);
	void ClearModuleHotUpdateDiagnostics();

	// 从当前配置构建候选运行时与模块装配；失败不改变成员状态。
	bool BuildRuntime(
		FCirrovaVehicleRuntime& Runtime,
		TSharedPtr<FCirrovaModuleAssembly>& OutAssembly,
		FString& OutError,
		const bool bRebuild,
		const bool bLogDiagnostics
	);

	// 创建/重建输入生产者，按当前类与声明初始化。
	void ResetInputProducer();
	void EnsureInputProducer();
	void WriteInputValue(FName Name, const FCirrovaChannelValue& Value, ECirrovaInputBufferAction Action = ECirrovaInputBufferAction::Override);
	void ApplyControlGates(FCirrovaControlFrame& Frame) const;
	void ApplyQuantization(FCirrovaControlFrame& Frame) const;
	void ServiceGearRequest(FCirrovaControlFrame& Frame, float DeltaTime);
	int32 ClampGearRequest(int32 Gear) const;
	int32 ResolveConfiguredWheelStableId(int32 ConfigIndex) const;
	FCirrovaStandardPresetParams BuildStandardPresetParams(
		const FCirrovaResolvedVehicleSettings& ResolvedSettings,
		TArray<int32>& OutActiveWheelIndices
	) const;

	// 车轮状态迁移与回收。
	void CaptureWheelCarryStates(TArray<FCirrovaWheelCarryState>& OutStates) const;
	void RememberRemovedWheelState(const FCirrovaWheelCarryState& State);

	// 输出消费辅助：刷新遥测快照、插值、事件与模块差异。
	void RefreshWheelStatesFromOutput(const FCirrovaVehicleOutput& Output);
	void UpdateInterpolatedWheels(const FCirrovaWheelOutput* Prev, const FCirrovaWheelOutput& Next, float Alpha, int32 Index);
	void ProcessOutputEvents(const FCirrovaVehicleOutput& Output);
	void ProcessPlanEvents();

	// 定义与装配解析辅助。
	bool ApplyVehicleDefinitionInternal(
		UCirrovaVehicleDefinition* Definition,
		const bool bActiveRuntime,
		TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics
	);
	bool ClearVehicleDefinitionInternal(
		const bool bActiveRuntime,
		TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics
	);
	FCirrovaDefinitionRuntimeSnapshot CaptureDefinitionRuntimeSnapshot() const;
	bool RegisterAcceptedPlanLayout(uint64 Revision);
	void ResetPlanRevisionHistory();
	FCirrovaPlanRevisionHistory& GetPlanRevisionHistory();
	TArray<FCirrovaGtPresentationEntry> BuildGtPresentationEntries() const;
	void RefreshGtPresentationPlan();
	// 由 EffectiveModuleBehaviorSources 重建行为模板集合；实现在 CirrovaGameplayBehavior.cpp。
	void RebuildEffectiveBehaviorTemplates();
	TArray<FCirrovaGtBehaviorSlot> BuildGameplayBehaviorSlots() const;
	void RefreshGameplayBehaviorPlan();
	void DispatchGameplayBehaviors(const FCirrovaVehicleOutput& Output);
	// 查找本帧派发的同名玩法事件（取最后一个匹配）；未找到返回空。
	const FCirrovaGameplayEvent* FindFrameGameplayEvent(FName Key) const;
	void ResetGameplayForRebuild();
	void ProcessDeferredGameplayRequests();
	void ApplyGameplayControlRequests(FCirrovaControlFrame& Frame) const;
	void ReleaseAllGameplayBehaviors();
	void ReconcileGameplayBehaviors(uint64 Revision, const TArray<FCirrovaGtBehaviorSlot>& Slots);
	void CollectGameplayRuntimeStats(FCirrovaVehicleRuntimeStats& OutStats) const;
	void ResetGameplayRuntimeStats();
	void DeactivateGameplayRecord(int32 RecordIndex, bool bRelease);
	void AddGameplayDiagnostic(const FCirrovaGameplayDiagnostic& Diagnostic);
	friend struct FCirrovaGameplayBehaviorContext;
	void RestoreDefinitionRuntimeSnapshot(const FCirrovaDefinitionRuntimeSnapshot& Snapshot);
	const TArray<FCirrovaRoleDeclaration>& GetActiveRoleDeclarations() const;
	const TArray<FCirrovaRoleProviderBinding>& GetActiveRoleProviderBindings() const;
	bool IsTestPresetConfiguration() const;
	void ResetTestPresetConfiguration();
	void StoreDefinitionDiagnostics(TArray<FCirrovaDefinitionDiagnostic> Diagnostics);

	// 表现绑定辅助：解析计划、更新目标、恢复静止基准与诊断。
	bool PreparePresentationRuntimes(
		TArray<FCirrovaPresentationRuntime>& OutRuntimes,
		TArray<FCirrovaPresentationDiagnostic>& OutDiagnostics,
		bool bCaptureRest
	) const;
	void RebuildPresentationPlan();
	void UpdatePresentationBindings();
	void RestorePresentationTargets();
	bool RestorePresentationRuntime(const FCirrovaPresentationRuntime& Runtime) const;
	void AppendPresentationRuntimeDiagnostic(
		ECirrovaPresentationDiagnosticSeverity Severity,
		FName Code,
		int32 BindingIndex,
		FString Expected,
		FString Actual,
		FString SuggestedAction,
		FString Message
	);

	// 表现处理器辅助：同步实例、评估、释放与诊断（全部仅在 GT）。
	void ReconcilePresentationHandlers();
	void UpdatePresentationHandlers(float DeltaTime, bool bResimulating);
	void ReleaseAllPresentationHandlers();
	void ReleasePresentationHandlerRuntime(FCirrovaPresentationHandlerRuntime& Runtime);
	FCirrovaPresentationHandlerContext BuildPresentationHandlerContext(
		int64 ModuleStableId,
		FName ModuleType,
		float DeltaTime,
		bool bResimulating
	);
	void AppendPresentationHandlerDiagnostic(
		ECirrovaPresentationDiagnosticSeverity Severity,
		FName Code,
		int64 ModuleStableId,
		FString Expected,
		FString Actual,
		FString SuggestedAction,
		FString Message
	);
	void RemovePresentationHandlerDiagnostics();

	// 角色观测辅助：构建布局上下文、校验输出身份并刷新原始样本缓存。
	FCirrovaRoleLayoutContext BuildRoleLayoutContext() const;
	void ResetRoleObservationState(bool bIdentityRejected);
	void UpdateRoleRawSamplesFromOutput(const FCirrovaVehicleOutput& Output);
	void AppendRoleRuntimeDiagnostic(FName Code, FName RoleName, FString Message) const;
	void RefreshCachedTopologyCounts(const FCirrovaModulePlan& Plan);
	bool CanInterpolateFromPrevious(const FCirrovaVehicleOutput* Previous, const FCirrovaVehicleOutput& Current) const;

	// 诊断/初始化辅助。
	void LogInitializationDiagnostics(float ChassisMass) const;
	bool ValidateExtendedConfiguration(FString& OutError) const;

	// 骨骼动画与碰撞抑制。
	void RebuildSkeletalAnimationSnapshot();
	void RestoreCollisionSuppression();
	void ReapplySuppressionIfNeeded();

	// 性能测量。
	void UpdatePerformanceMeasure(const FCirrovaVehicleOutput& Output);

#pragma endregion
};
