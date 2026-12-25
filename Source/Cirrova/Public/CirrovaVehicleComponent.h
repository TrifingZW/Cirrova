#pragma once

#include "CoreMinimal.h"
#include "CirrovaContainerIds.h"
#include "CirrovaControlGraph.h"
#include "CirrovaModuleConfig.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaTypes.h"
#include "Components/ActorComponent.h"
#include "Engine/EngineTypes.h"
#include "CirrovaVehicleComponent.generated.h"

class UPrimitiveComponent;
struct FCirrovaVehicleAsyncInput;
struct FCirrovaVehicleOutput;
struct FCirrovaVehicleRuntime;
class FCirrovaModuleAssembly;

namespace CirrovaContainer
{
	class FGraph;
}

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
};

#pragma region 委托签名

DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnVehicleGroundedSignature, bool, bGrounded);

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

	// 车轮配置列表，顺序即轮轴输出顺序。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件",
		meta = (DisplayName = "车轮配置")
	)
	TArray<FCirrovaWheelConfig> WheelConfigs{};

	// 旧列表入口；显式图被接受后清空，文档的 Edges 才是接线依据。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|模块",
		meta = (DisplayName = "模块配置")
	)
	TArray<FCirrovaModuleConfig> Modules{};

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

	// 驱动布局：按挂点前后坐标（UE +X 为前）自动划分前/后轴。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|动力",
		meta = (DisplayName = "驱动布局")
	)
	ECirrovaDriveLayout DriveLayout = ECirrovaDriveLayout::AWD;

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

	// 阿克曼转向：内外前轮按转弯半径分配转角；关闭则所有可转向轮用同一目标角。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|操控",
		meta = (DisplayName = "阿克曼转向")
	)
	bool bEnableAckermannSteering = true;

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

	// P0 验证：按固定间隔输出完整遥测日志。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|调试",
		meta = (DisplayName = "周期输出遥测")
	)
	bool bLogTelemetryPeriodically = false;

	// P0 验证：周期遥测输出间隔（s）。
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

#pragma endregion

#pragma endregion

#pragma region Event Dispatcher

	UPROPERTY(
		BlueprintAssignable,
		Category = "Cirrova载具组件|事件分发器",
		meta = (DisplayName = "接地状态变化")
	)
	FOnVehicleGroundedSignature OnVehicleGroundedEvent{};

#pragma endregion

private:
#pragma region State

	// 底盘物理组件（拥有者根组件）。
	TWeakObjectPtr<UPrimitiveComponent> ChassisPrimitive = nullptr;

	// 游戏线程独占的装配编辑会话；只发布已编译的计划与匹配的输入。
	TSharedPtr<FCirrovaModuleAssembly> ModuleAssembly;
	// 最近由 GT 接受的显式文档。跨本组件的 EndPlay 保留结构，不保留输入或执行器。
	TOptional<FCirrovaModuleGraphDocument> AcceptedModuleGraph;
	bool CanSubmitModuleEdit(FString& OutError) const;
	int64 AppliedModuleRevision = 0;

	// 游戏线程独占的控制图与最近接受的文档；不触碰物理图/容器。
	TUniquePtr<FCirrovaControlGraph> ControlGraph;
	FCirrovaControlGraphDocument AcceptedControlGraph;
	bool bHasAcceptedControlGraph = false;
	FString LastControlGraphError;
	// 游戏线程独占的控制图主题传感器表；不触碰物理图/容器。
	TMap<FName, float> ControlSensors;

	// 游戏线程单轮遥测快照；由调度器在物理步进后写入。
	UPROPERTY(
		Transient,
		BlueprintReadOnly,
		Category = "Cirrova载具组件|遥测",
		meta = (AllowPrivateAccess = "true", DisplayName = "车轮遥测")
	)
	TArray<FCirrovaWheelState> WheelStates;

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

	// P0 验证：周期遥测累计时间与不变量告警状态。
	float TelemetryLogAccumulator = 0.0f;
	bool bWarnedNonFiniteTelemetry = false;
	bool bWarnedNativeSuspensionInactive = false;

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

#pragma endregion

public:
#pragma region Constructors

	UCirrovaVehicleComponent();

#pragma endregion

#pragma region ActorComponent Interface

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

	/** 游戏线程编译并接受一份效应器配置。失败不改变当前配置与输入；成功后由下一有效物理步采用。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova载具组件|模块")
	bool TrySetModules(const TArray<FCirrovaModuleConfig>& NewModules, FString& OutError);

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

#pragma region ControlGraph

	// 宿主侧控制图 API（仅游戏线程）。控制图独立于物理图，不编辑拓扑，只把命名通道电平写入物理图输入。
	// 编译并接受一份控制图文档；编译失败保留上一份文档、运行图、状态与输出。
	bool TrySetControlGraph(const FCirrovaControlGraphDocument& Document, FString& OutError);

	// 从 JSON 解析并提交；解析或编译失败不改变当前控制图与输出。
	bool TryLoadControlGraphJson(const FString& Json, FString& OutError);

	// 保存最近接受的控制图文档，不保存状态或输出。
	bool TrySaveControlGraphJson(FString& OutJson, FString& OutError) const;

	// 移除控制图：已映射的命名通道恢复为低电平；不编辑物理图。
	void ClearControlGraph();

	// 是否存在已接受且已编译的控制图。
	bool HasControlGraph() const;

	// 最近一次控制图编译/加载错误；成功后清空。
	FString GetLastControlGraphError() const;

	// 按 Output 节点 StableId 查询最近一次求值输出；无控制图返回 false。
	bool GetControlOutput(int64 OutputStableId, float& OutValue) const;

	// 设置控制图主题传感器值（仅游戏线程）。名称非法或值非有限时记录错误且不修改已有值。
	bool SetControlSensor(FName Name, float Value);

	// 清除指定控制图传感器；不存在返回 false。不修改错误状态。
	bool ClearControlSensor(FName Name);

	// 清除全部控制图传感器。不修改错误状态。
	void ClearControlSensors();

#pragma endregion

#pragma region SPI

	// 发动机转速（RPM）。
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|SPI",
		meta = (DisplayName = "获取发动机转速")
	)
	float GetEngineRPM() const;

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

	// 将耦合诊断与全部车轮遥测写入日志，供对照测试采集。
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具组件|调试",
		meta = (DisplayName = "输出调试快照")
	)
	void LogDebugSnapshot() const;

#pragma endregion

#pragma region Scheduler Interface

	// 由调度器在物理步进前调用：求值控制图并写入驾驶输入、通道电平与底盘代理。
	void ProduceAsyncInput(FCirrovaVehicleAsyncInput& Out, float DeltaTime);

	// 由调度器在注册后调用：创建原生悬挂约束，失败时逐轮回退为弹簧力施加。
	void InitializeSuspensionConstraints(FCirrovaVehicleRuntime& Runtime);

	// 由调度器在物理步进后调用：刷新游戏线程快照并广播接地事件。
	void ConsumeAsyncOutput(const FCirrovaVehicleOutput& In);

#pragma endregion

private:
#pragma region RPC

#pragma endregion

#pragma region Response

#pragma endregion

#pragma region Callback

#pragma endregion

#pragma region Internal Function

	// 校验组件参数；失败时写入可直接展示的原因。
	bool ValidateConfiguration(FString& OutError) const;

	// 按默认布局构建容器拓扑：驾驶舱、底盘、动力链与逐轮空间链。
	bool BuildTopology(FCirrovaVehicleRuntime& Runtime);

	// 校验防倾杆配置并写入运行态。
	void BuildAntiRollBars(FCirrovaVehicleRuntime& Runtime) const;

	// 从编译产物读取空间装配：悬挂参数、转向控制端口与轮心静止位姿。
	bool ReadSpatialLinks(
		FCirrovaVehicleRuntime& Runtime,
		const TArray<CirrovaContainer::FNodeId>& SuspensionNodes,
		const TArray<CirrovaContainer::FNodeId>& KnuckleNodes,
		const TArray<CirrovaContainer::FNodeId>& WheelNodes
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

#pragma endregion
};
