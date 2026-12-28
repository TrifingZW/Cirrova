#pragma once

#include "CoreMinimal.h"
#include "Engine/EngineTypes.h"
#include "CirrovaTypes.h"
#include "CirrovaVehicleConfig.generated.h"

/** 变速箱类型：手动直接挡位（旧行为）或自动换挡。 */
UENUM(BlueprintType)
enum class ECirrovaTransmissionType : uint8
{
	/** 手动：按目标挡位直接/经空挡过渡切换。 */
	Manual UMETA(DisplayName = "手动"),
	/** 自动：按转速与滞后自动换挡，响应 Reverse 方向请求。 */
	Automatic UMETA(DisplayName = "自动")
};

/** 三态继承布尔：Inherit 使用全局配置，Disabled/Enabled 显式覆盖。 */
UENUM(BlueprintType)
enum class ECirrovaInheritBool : uint8
{
	Inherit UMETA(DisplayName = "继承"),
	Disabled UMETA(DisplayName = "关闭"),
	Enabled UMETA(DisplayName = "开启")
};

/** 转向几何类型（与 CirrovaEngineSteering 对应）。 */
UENUM(BlueprintType)
enum class ECirrovaSteeringGeometryType : uint8
{
	SingleAngle UMETA(DisplayName = "单一角度"),
	AngleRatio UMETA(DisplayName = "角度比例"),
	Ackermann UMETA(DisplayName = "阿克曼")
};

/** 全局转向几何覆盖：UseLegacyBool 按旧 bEnableAckermannSteering 映射。 */
UENUM(BlueprintType)
enum class ECirrovaSteeringTypeOverride : uint8
{
	UseLegacyBool UMETA(DisplayName = "使用旧开关"),
	SingleAngle UMETA(DisplayName = "单一角度"),
	AngleRatio UMETA(DisplayName = "角度比例"),
	Ackermann UMETA(DisplayName = "阿克曼")
};

/** 车轮滚动轴：X 表示轮前向沿底盘 X（旧行为），Y 表示沿底盘 Y（轴向交换）。 */
UENUM(BlueprintType)
enum class ECirrovaWheelAxisType : uint8
{
	X UMETA(DisplayName = "X 轴"),
	Y UMETA(DisplayName = "Y 轴")
};

/** 视觉绑定碰撞处理：Auto 对轮目标抑制、模块目标不处理；Suppress 强制抑制；None 不处理。 */
UENUM(BlueprintType)
enum class ECirrovaBindingCollisionMode : uint8
{
	Auto UMETA(DisplayName = "自动"),
	Suppress UMETA(DisplayName = "抑制碰撞"),
	None UMETA(DisplayName = "不处理")
};

/** 悬挂弹簧参数化模式（与 CirrovaEngine::ECirrovaSpringMode 一一对应）。 */
UENUM(BlueprintType)
enum class ECirrovaSuspensionSpringMode : uint8
{
	/** 直接使用旧 SuspensionStiffness/SuspensionDamping（旧默认行为）。 */
	RawStiffnessDamping UMETA(DisplayName = "原始刚度阻尼"),
	/** 使用频率（Hz）与阻尼比换算刚度/阻尼。 */
	FrequencyAndDamping UMETA(DisplayName = "频率与阻尼比"),
	/** 使用单位质量刚度与单位质量阻尼。 */
	MassNormalizedStiffnessAndDamping UMETA(DisplayName = "质量归一化刚度阻尼")
};

/** 摩擦合成策略（与 CirrovaEngine::ECirrovaFrictionCombine 一一对应）。 */
UENUM(BlueprintType)
enum class ECirrovaFrictionCombinePolicy : uint8
{
	LegacySqrt UMETA(DisplayName = "旧 sqrt 公式"),
	SqrtProduct UMETA(DisplayName = "系数乘积开方"),
	Multiply UMETA(DisplayName = "系数相乘"),
	Minimum UMETA(DisplayName = "取较小"),
	Maximum UMETA(DisplayName = "取较大"),
	Average UMETA(DisplayName = "平均值"),
	Custom UMETA(DisplayName = "自定义策略")
};

/** 差速器限滑模式。 */
UENUM(BlueprintType)
enum class ECirrovaLsdMode : uint8
{
	FrictionCapacity UMETA(DisplayName = "摩擦容量限滑"),
	SpeedRatioMap UMETA(DisplayName = "速度比映射限滑")
};

/** 悬挂支撑力施加点模式；默认 WheelCenter 保持旧行为。 */
UENUM(BlueprintType)
enum class ECirrovaSuspensionForcePointMode : uint8
{
	/** 支撑力施加于轮心（旧默认行为）。 */
	WheelCenter UMETA(DisplayName = "轮心"),
	/** 支撑力施加于接触点（离地回退轮心）。 */
	ContactPoint UMETA(DisplayName = "接触点"),
	/** 支撑力施加于配置的底盘本地固定点。 */
	FixedBodyPoint UMETA(DisplayName = "底盘固定点")
};

/** 履带侧别（数组索引 0 = 左、1 = 右）。 */
UENUM(BlueprintType)
enum class ECirrovaTrackSide : uint8
{
	Left UMETA(DisplayName = "左履带"),
	Right UMETA(DisplayName = "右履带")
};

/** 单条履带配置。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaTrackConfig
{
	GENERATED_BODY()

	// 履带稳定标识；-1 表示使用数组索引。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|履带", meta = (DisplayName = "履带稳定标识"))
	int32 StableId = -1;

	// 归属于本履带的车轮配置索引列表（按顺序对应 FTrack 轮端口）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|履带", meta = (DisplayName = "车轮索引"))
	TArray<int32> WheelIndices{};

	// 主动轮配置索引（必须位于 WheelIndices 内）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|履带", meta = (DisplayName = "主动轮索引"))
	int32 DrivenWheelIndex = -1;

	// 履带+轮组在驱动自由度上的等效惯量（kg·m²，≥0）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|履带", meta = (DisplayName = "履带惯量 (kg·m²)", ClampMin = "0"))
	float InertiaKgM2 = 10.0f;

	// 履带角阻尼（1/s，≥0）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|履带", meta = (DisplayName = "履带角阻尼 (1/s)", ClampMin = "0"))
	float AngularDamping = 0.5f;

	// 履带最大制动扭矩（N·m，≥0）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|履带", meta = (DisplayName = "履带最大制动扭矩 (N·m)", ClampMin = "0"))
	float MaxBrakeTorqueNm = 15000.0f;

	// 齿轮箱到主动轮的附加传动比（>0）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|履带", meta = (DisplayName = "履带差速比", ClampMin = "0.0001"))
	float DifferentialRatio = 6.0f;

	// 履带侧别；必须与 Tracks 数组位置一致（0=左，1=右）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|履带", meta = (DisplayName = "履带侧别"))
	ECirrovaTrackSide TrackSide = ECirrovaTrackSide::Left;
};

/** 摩托车倾角辅助配置（字段与 CirrovaEngine::FCirrovaLeanAssistSettings 一一对应）。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaLeanAssistConfig
{
	GENERATED_BODY()

	// 是否启用倾角辅助；默认 false，保持旧行为不受影响。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|倾角辅助", meta = (DisplayName = "启用倾角辅助"))
	bool bEnabled = false;

	// 是否启用倾角控制器（关闭后仍可保留倾角限转向）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|倾角辅助", meta = (DisplayName = "启用倾角控制器"))
	bool bEnableLeanController = true;

	// 最大倾角（deg，范围 (0, 89]）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|倾角辅助", meta = (DisplayName = "最大倾角 (deg)", ClampMin = "0.01", ClampMax = "89"))
	float MaxLeanAngleDeg = 45.0f;

	// 倾角弹簧刚度（N·m/rad，≥0）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|倾角辅助", meta = (DisplayName = "倾角弹簧刚度", ClampMin = "0"))
	float LeanSpringConstant = 5000.0f;

	// 倾角弹簧阻尼（N·m·s/rad，≥0）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|倾角辅助", meta = (DisplayName = "倾角弹簧阻尼", ClampMin = "0"))
	float LeanSpringDamping = 1000.0f;

	// 积分系数（N·m/(rad·s)，≥0）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|倾角辅助", meta = (DisplayName = "倾角积分系数", ClampMin = "0"))
	float LeanSpringIntegrationCoefficient = 0.0f;

	// 积分衰减率（1/s，≥0）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|倾角辅助", meta = (DisplayName = "倾角积分衰减", ClampMin = "0"))
	float LeanSpringIntegrationCoefficientDecay = 4.0f;

	// 每步平滑因子（[0, 1]）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|倾角辅助", meta = (DisplayName = "倾角平滑因子", ClampMin = "0", ClampMax = "1"))
	float LeanSmoothingFactor = 0.8f;

	// 平滑时间常数（s，≥0；>0 时用 exp(-dt/tau) 替代因子）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|倾角辅助", meta = (DisplayName = "倾角平滑时间常数 (s)", ClampMin = "0"))
	float LeanSmoothingTimeConstant = 0.0f;

	// 是否启用倾角限转向。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|倾角辅助", meta = (DisplayName = "启用倾角限转向"))
	bool bEnableLeanSteeringLimit = true;

	// 限幅安全倍率（(0, 1]；1 = 不额外收紧）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|倾角辅助", meta = (DisplayName = "限转向安全倍率", ClampMin = "0.0001", ClampMax = "1"))
	float LeanSteeringLimitSafety = 1.0f;

	// 总辅助力矩上限（N·m，0 = 不限制，≥0）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|倾角辅助", meta = (DisplayName = "最大辅助力矩 (N·m)", ClampMin = "0"))
	float MaxLeanAssistTorqueNm = 0.0f;

	// 轴距覆盖（cm，0 = 由轮挂点测量，≥0）。
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Cirrova载具配置|倾角辅助", meta = (DisplayName = "轴距覆盖 (cm)", ClampMin = "0"))
	float LeanWheelBaseOverrideCm = 0.0f;
};

/** 轴配置：一组由中央驱动连接的轮。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaAxleConfig
{
	GENERATED_BODY()

#pragma region 轴

	// 轴稳定标识；-1 表示使用数组索引。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轴",
		meta = (DisplayName = "轴稳定标识")
	)
	int32 StableId = -1;

	// 显式车轮配置索引列表；为空时按各轮的 AxleIndex 收集。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轴",
		meta = (DisplayName = "车轮索引")
	)
	TArray<int32> WheelIndices{};

	// 是否接入驱动力；关闭则该轴为自由轴。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轴",
		meta = (DisplayName = "驱动轴")
	)
	bool bDriven = false;

	// 是否使用开式差速 + 限滑；关闭则轮轴刚性锁止。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轴",
		meta = (DisplayName = "差速器")
	)
	bool bUseDifferential = true;

	// 差速器限滑摩擦约束扭矩容量（N·m）；0 为纯开式。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轴",
		meta = (DisplayName = "限滑扭矩容量 (N·m)", ClampMin = "0")
	)
	float DifferentialMaxTorque = 100.0f;

	// 轴转动惯量（kg·m²）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轴",
		meta = (DisplayName = "轴转动惯量 (kg·m²)", ClampMin = "0")
	)
	float AxleInertia = 0.5f;

	// 中央差速扭矩分配权重；内部归一化，非法或全 0 回退均分。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轴",
		meta = (DisplayName = "扭矩分配权重", ClampMin = "0")
	)
	float TorqueWeight = 1.0f;

	// 限滑模式；默认摩擦容量保持旧行为。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轴",
		meta = (DisplayName = "限滑模式")
	)
	ECirrovaLsdMode LsdMode = ECirrovaLsdMode::FrictionCapacity;

	// 速度比限滑比（>1；>=1e30 为开式）；仅 SpeedRatioMap 使用。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轴",
		meta = (DisplayName = "限滑比", ClampMin = "1.0")
	)
	float LimitedSlipRatio = 1.4f;

	// 两轮轴左右预分配比例（[0,1]，右轮权重）；0.5 均分与旧行为一致。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轴",
		meta = (DisplayName = "左右分配比例", ClampMin = "0", ClampMax = "1")
	)
	float LeftRightSplit = 0.5f;

#pragma endregion
};

/** 轮胎侧向滑移曲线点：侧偏角（deg）→ 带符号侧向力（N）。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaTireSlipPoint
{
	GENERATED_BODY()

	// 侧偏角（deg）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "侧偏角 (deg)")
	)
	float AngleDeg = 0.0f;

	// 该角度下的带符号侧向力（N）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "侧向力 (N)")
	)
	float ForceN = 0.0f;
};

/** 轮胎摩擦 μ 曲线点：X 为绝对值（滑移率或侧偏角 deg），Y 为 μ。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaFrictionCurvePoint
{
	GENERATED_BODY()

	// 横坐标（绝对值；滑移率或侧偏角 deg，非负有限且严格递增）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "横坐标", ClampMin = "0")
	)
	float X = 0.0f;

	// 纵坐标（摩擦系数 μ，有限）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "纵坐标")
	)
	float Y = 0.0f;
};

/** 逐轮轮胎配置；默认值保持旧行为。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaWheelTireConfig
{
	GENERATED_BODY()

#pragma region 轮胎

	// 附加到全局纵向/侧向附着系数的倍率（≥0）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "附着倍率", ClampMin = "0")
	)
	float FrictionMultiplier = 1.0f;

	// 侧向附着相对纵向的额外倍率（[0, 2]）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "侧向附着倍率", ClampMin = "0", ClampMax = "2")
	)
	float LateralFrictionScale = 1.0f;

	// 静摩擦相对动摩擦的额外倍率（(0, 2]）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "静摩擦倍率", ClampMin = "0", ClampMax = "2")
	)
	float StaticFrictionScale = 1.0f;

	// 侧向刚度覆盖（N/rad）；0 使用全局 TireLateralStiffness。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "侧向刚度覆盖", ClampMin = "0")
	)
	float LateralStiffnessOverride = 0.0f;

	// 侧向滑移曲线；空则使用线性侧偏刚度模型。角度须严格升序且有限。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "侧向滑移曲线")
	)
	TArray<FCirrovaTireSlipPoint> LateralSlipGraph{};

	// 侧向滑移曲线输出倍率（≥0）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "侧滑曲线倍率", ClampMin = "0")
	)
	float LateralSlipGraphMultiplier = 1.0f;

	// 侧偏角限幅（deg）；0 不限制。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "侧偏角限幅 (deg)", ClampMin = "0")
	)
	float SlipAngleLimitDeg = 0.0f;

	// 摩擦椭圆饱和时的有效附着缩减系数（[0, 1]）；1 不衰减。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "打滑附着缩减", ClampMin = "0", ClampMax = "1")
	)
	float SlipModifier = 1.0f;

	// 车轮最大角速度（rad/s）；0 表示不额外限制。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "最大转速 (rad/s)", ClampMin = "0")
	)
	float MaxRotationVelocityRadPerSec = 0.0f;

	// 车轮转动惯量覆盖（kg·m²）；0 使用全局 WheelInertia。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "车轮惯量覆盖 (kg·m²)", ClampMin = "0")
	)
	float WheelInertiaOverride = 0.0f;

	// 纵向 μ 曲线（X=|滑移率|，Y=μ）；空保持旧行为，X 必须严格递增。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "纵向摩擦曲线")
	)
	TArray<FCirrovaFrictionCurvePoint> LongitudinalFrictionCurve{};

	// 侧向 μ 曲线（X=|侧偏角| deg，Y=μ）；空保持旧行为，X 必须严格递增。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|轮胎",
		meta = (DisplayName = "侧向摩擦曲线")
	)
	TArray<FCirrovaFrictionCurvePoint> LateralFrictionCurve{};

#pragma endregion
};

/** 逐轮槽位配置（轮位/转向/制动）；默认继承全局旧配置。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaWheelSlotConfig
{
	GENERATED_BODY()

#pragma region 槽位

	// 滚动轴：X = 轮前向沿底盘 X（旧行为），Y = 沿底盘 Y。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "滚动轴")
	)
	ECirrovaWheelAxisType AxisType = ECirrovaWheelAxisType::X;

	// 反转滚动与纵向力方向。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "反转方向")
	)
	bool bReverseDirection = false;

	// 轮胎合力作用点相对接触点的轮局部偏移（cm，前进/侧向/上）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "力作用点偏移 (cm)")
	)
	FVector ForceOffsetCm = FVector::ZeroVector;

	// 脚刹最大扭矩（N·m）；<0 继承全局 MaxBrakeTorque × 前后轴比例。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "脚刹最大扭矩 (N·m)")
	)
	float MaxBrakeTorque = -1.0f;

	// 手刹是否作用于该轮；Inherit 使用旧规则（仅后轴）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "手刹参与")
	)
	ECirrovaInheritBool bHandbrakeEnabled = ECirrovaInheritBool::Inherit;

	// 手刹最大扭矩（N·m）；<0 继承全局 MaxHandbrakeTorque。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "手刹扭矩 (N·m)")
	)
	float HandbrakeTorque = -1.0f;

	// 自动驻车是否作用于该轮；Inherit 继承全局 bEnableAutoHandbrake。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "自动手刹参与")
	)
	ECirrovaInheritBool bAutoHandbrakeEnabled = ECirrovaInheritBool::Inherit;

	// 自动驻车扭矩（N·m）；<0 继承手刹扭矩。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "自动手刹扭矩 (N·m)")
	)
	float AutoHandbrakeTorque = -1.0f;

	// ABS 是否作用于该轮；Inherit 继承全局 bEnableABS。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "ABS 参与")
	)
	ECirrovaInheritBool bABSEnabled = ECirrovaInheritBool::Inherit;

	// TCS 是否以该轮打滑参与全局检测；Inherit 继承全局 bEnableTCS。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "TCS 参与")
	)
	ECirrovaInheritBool bTCSEnabled = ECirrovaInheritBool::Inherit;

	// 转向几何类型；Inherit 继承全局。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "转向类型")
	)
	ECirrovaInheritBool bSteeringTypeInherit = ECirrovaInheritBool::Inherit;

	// 槽位显式转向几何类型（bSteeringTypeInherit 非 Inherit 时使用）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "转向类型覆盖", EditCondition = "bSteeringTypeInherit == ECirrovaInheritBool::Disabled")
	)
	ECirrovaSteeringGeometryType SteeringType = ECirrovaSteeringGeometryType::SingleAngle;

	// 槽位最大转向角（deg）；0 使用全局 MaxSteeringAngle。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "最大转向角覆盖 (deg)", ClampMin = "0")
	)
	float SteeringMaxAngleDeg = 0.0f;

	// 槽位转向升速（deg/s）；0 继承全局。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "转向升速 (deg/s)", ClampMin = "0")
	)
	float SteeringRiseRateDegPerS = 0.0f;

	// 槽位转向降速（deg/s）；0 继承全局。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "转向降速 (deg/s)", ClampMin = "0")
	)
	float SteeringFallRateDegPerS = 0.0f;

	// 槽位角度比例；<0 继承全局 SteeringAngleRatio。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "角度比例")
	)
	float SteeringAngleRatio = -1.0f;

	// 槽位回正力矩增益（deg/(N·s)）；<0 继承全局；0 关闭。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "回正增益 (deg/(N·s))")
	)
	float SelfAligningTorqueGainDegPerNs = -1.0f;

	// 槽位轴距（cm）；0 自动由车轮挂点计算。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "轴距 (cm)", ClampMin = "0")
	)
	float SteeringWheelBaseCm = 0.0f;

	// 槽位轮距（cm）；0 自动。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "轮距 (cm)", ClampMin = "0")
	)
	float SteeringTrackWidthCm = 0.0f;

	// 初始转向角（deg）；重建迁移优先使用旧轮状态。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位",
		meta = (DisplayName = "初始转向角 (deg)")
	)
	float SteeringInitialAngleDeg = 0.0f;

#pragma endregion

#pragma region 车轮朝向与探针扩展

	// 是否启用显式车轮基向量；关闭时保持 AxisType/bReverseDirection 旧推导。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位|扩展",
		meta = (DisplayName = "覆盖车轮基向量")
	)
	bool bOverrideWheelBasis = false;

	// 车轮向上方向（底盘本地，非零有限；仅 bOverrideWheelBasis 时生效）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位|扩展",
		meta = (DisplayName = "车轮上方向 (本地)")
	)
	FVector WheelUpLocal = FVector(0.0f, 0.0f, 1.0f);

	// 车轮前向（底盘本地，非零有限且不可与上方向平行；仅 bOverrideWheelBasis 时生效）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位|扩展",
		meta = (DisplayName = "车轮前向 (本地)")
	)
	FVector WheelForwardLocal = FVector(1.0f, 0.0f, 0.0f);

	// 转向轴（底盘本地，非零有限；仅 bOverrideWheelBasis 时生效）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位|扩展",
		meta = (DisplayName = "转向轴 (本地)")
	)
	FVector SteeringAxisLocal = FVector(0.0f, 0.0f, 1.0f);

	// 接触探针模式三态；Inherit 继承全局 WheelProbeMode。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位|扩展",
		meta = (DisplayName = "探针模式继承")
	)
	ECirrovaInheritBool bProbeModeInherit = ECirrovaInheritBool::Inherit;

	// 槽位显式探针模式（bProbeModeInherit 非 Inherit 时使用）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位|扩展",
		meta = (DisplayName = "探针模式覆盖")
	)
	ECirrovaWheelProbeMode ProbeModeOverride = ECirrovaWheelProbeMode::Ray;

	// 槽位最大坡角覆盖（deg，[0,90]）；0 继承全局 MaxSlopeAngleDeg。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位|扩展",
		meta = (DisplayName = "最大坡角覆盖 (deg)", ClampMin = "0", ClampMax = "90")
	)
	float MaxSlopeAngleOverrideDeg = 0.0f;

	// 接触 LOD 逐轮探测间隔覆盖（-1 继承全局；>=0 覆盖，范围 [0,1000]）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位|扩展",
		meta = (DisplayName = "探测间隔覆盖", ClampMin = "-1", ClampMax = "1000")
	)
	int32 ProbeIntervalOverride = -1;

	// 悬挂支撑力施加点模式；默认轮心保持旧行为。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位|扩展",
		meta = (DisplayName = "悬挂支撑力作用点")
	)
	ECirrovaSuspensionForcePointMode SuspensionForcePointMode = ECirrovaSuspensionForcePointMode::WheelCenter;

	// 悬挂支撑力固定点（底盘本地 cm；仅 FixedBodyPoint 模式使用）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|槽位|扩展",
		meta = (DisplayName = "悬挂支撑力固定点 (cm)")
	)
	FVector SuspensionForcePointLocalCm = FVector::ZeroVector;

#pragma endregion
};

/** 车速-转向倍率曲线点。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaSpeedSteeringPoint
{
	GENERATED_BODY()

	// 车速（km/h，须严格升序）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|转向",
		meta = (DisplayName = "车速 (km/h)")
	)
	float SpeedKmh = 0.0f;

	// 转向角倍率，采样结果钳制 [0, 2]。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|转向",
		meta = (DisplayName = "倍率", ClampMin = "0", ClampMax = "2")
	)
	float Scale = 1.0f;
};

/** 视觉绑定：组件变换/骨骼动画与轮碰撞抑制的唯一配置来源。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaVisualBinding
{
	GENERATED_BODY()

	FCirrovaVisualBinding()
	{
		SuppressedCollisionResponses.SetAllChannels(ECR_Ignore);
	}

#pragma region 绑定

	// 目标键：Wheel.<StableId> 或 Module.<StableId>。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|视觉",
		meta = (DisplayName = "目标键")
	)
	FName TargetKey = NAME_None;

	// 目标视觉组件引用。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|视觉",
		meta = (DisplayName = "视觉组件")
	)
	FComponentReference Component{};

	// 非空时用于骨骼动画；空时驱动组件相对变换。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|视觉",
		meta = (DisplayName = "骨骼名称")
	)
	FName BoneName = NAME_None;

	// 动画基准位置偏移（cm，视觉组件/骨骼局部）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|视觉",
		meta = (DisplayName = "动画偏移 (cm)")
	)
	FVector AnimationOffset = FVector::ZeroVector;

	// 静止基准变换偏移（叠加在首次捕获的基准变换上）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|视觉",
		meta = (DisplayName = "组件偏移")
	)
	FTransform ComponentOffset = FTransform::Identity;

	// 是否驱动旋转。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|视觉",
		meta = (DisplayName = "驱动旋转")
	)
	bool bAnimateRotation = true;

	// 是否驱动位移。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|视觉",
		meta = (DisplayName = "驱动位移")
	)
	bool bAnimateTranslation = true;

	// 绑定总开关。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|视觉",
		meta = (DisplayName = "启用")
	)
	bool bEnabled = true;

	// 碰撞处理：Auto 对轮目标抑制、模块目标不处理。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|视觉",
		meta = (DisplayName = "碰撞处理")
	)
	ECirrovaBindingCollisionMode CollisionMode = ECirrovaBindingCollisionMode::Auto;

	// 抑制时设置的碰撞启用模式，默认 QueryOnly。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|视觉",
		meta = (DisplayName = "抑制碰撞模式")
	)
	TEnumAsByte<ECollisionEnabled::Type> SuppressedCollisionMode = ECollisionEnabled::QueryOnly;

	// 抑制时设置的碰撞响应，默认全忽略。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|视觉",
		meta = (DisplayName = "抑制碰撞响应")
	)
	FCollisionResponseContainer SuppressedCollisionResponses{};

	// 自定义旋转轴（组件本地）；零向量时按轮槽位/模块动画自动决定。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova载具配置|视觉",
		meta = (DisplayName = "自定义旋转轴")
	)
	FVector CustomRotationAxis = FVector::ZeroVector;

#pragma endregion
};
