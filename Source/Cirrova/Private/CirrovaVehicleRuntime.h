#pragma once

#include "CoreMinimal.h"
#include "CirrovaContainerSimulator.h"
#include "CirrovaEngineTire.h"
#include "CirrovaEngineSteering.h"
#include "CirrovaCommandBuffer.h"
#include "CirrovaDrivetrainRuntime.h"
#include "CirrovaModule.h"
#include "CirrovaTypes.h"
#include "CirrovaVehicleConfig.h"
#include "CirrovaVehicleInput.h"
#include "Chaos/ChaosEngineInterface.h"
#include "Chaos/PhysicsObject.h"

class IPhysicsProxyBase;

namespace Chaos
{
	class FSuspensionConstraint;
}

/** 运行态悬挂刚度曲线采样点。 */
struct FCirrovaSuspensionCurveRuntimePoint
{
	float Compression = 0.0f;
	float StiffnessScale = 1.0f;
};

/** 运行态发动机制动曲线采样点。 */
struct FCirrovaEngineBrakingRuntimePoint
{
	float RPM = 0.0f;
	float Torque = 0.0f;
};

/** 单轮物理运行态，仅在物理线程读写。 */
struct FCirrovaNetworkBridge;

/** 状态端口稳定键绑定（网络/快照状态记录）。 */
struct FCirrovaRotationStatePort
{
	FString StableKey;
	CirrovaContainer::FPortId Port;
};

/** 网络/重演本步有效控制（由 ProcessInputs 准备，PreSimulate 使用）。 */
struct FCirrovaPreparedNetworkControl
{
	bool bValid = false;
	bool bUseNetworkInput = false;
	float Throttle = 0.0f;
	float Steering = 0.0f;
	float Brake = 0.0f;
	float Handbrake = 0.0f;
	float Clutch = 0.0f;
	float Boost = 0.0f;
	float Pitch = 0.0f;
	float Roll = 0.0f;
	float Yaw = 0.0f;
	int32 Gear = 0;
	uint32 GearSerial = 0;
	bool bReverseRequest = false;
	bool bChangeUp = false;
	bool bChangeDown = false;
	bool bNeutralReset = false;
	bool bEngineEnabled = true;
	int32 InputTimestamp = 0;
	float TimeDilation = 1.0f;
	bool bLocalControl = true;
	bool bKeepAwake = false;
	bool bResimulating = false;
};

struct FCirrovaWheelRuntime
{
	// 悬挂上挂点（底盘本地空间，cm）。
	FVector MountLocation = FVector::ZeroVector;

	// 悬挂轴与转向轴（底盘本地空间，单位向量）。由空间域关节描述导出。
	FVector SuspensionAxis = FVector::UpVector;
	FVector SteeringAxis = FVector::UpVector;

	// 车轮旋转轴端口（读角速度、注入反作用力矩）。
	CirrovaContainer::FPortId ShaftPort;

	// 轮胎摩擦约束在共享容器中的索引；仅物理线程读写。
	int32 TireConstraintIndex = INDEX_NONE;

	// 是否参与转向（决定接触坐标系的转向角）。
	bool bSteerable = false;

	// 悬挂参数（SI）。
	float SuspensionStiffness = 0.0f;
	float SuspensionDamping = 0.0f;
	float CompressionDamping = 0.0f;
	float ReboundDamping = 0.0f;
	float SuspensionPreload = 0.0f;
	float BumpStopStiffness = 0.0f;
	float BumpStopStart = 0.0f;
	TArray<FCirrovaSuspensionCurveRuntimePoint> SuspensionCurve;
	float RestLength = 0.0f;
	float MinLength = 0.0f;
	float MaxLength = 0.0f;

	// 车轮半径（m）。
	float Radius = 0.35f;

	// 车轮宽度（m），圆柱包络使用。
	float WheelWidth = 0.25f;

	// 当前弹簧长度（m）。
	float CurrentLength = 0.0f;

	// 射线估计的弹簧长度（m），未启用原生约束时使用。
	float RaycastLength = 0.0f;

	// 原生悬挂约束上一物理步解出的弹簧长度（m）。
	float ConstraintLength = 0.0f;
	bool bConstraintLengthValid = false;

	// 原生悬挂约束上一物理步的世界空间位置修正（kg·cm），用于还原真实支撑力。
	FVector ConstraintPushOut = FVector::ZeroVector;
	FVector ConstraintHardStopPushOut = FVector::ZeroVector;
	bool bConstraintPushOutValid = false;

	// 上一步压缩量（m）。
	float PreviousCompression = 0.0f;

	// 当前压缩量（m），供防倾杆成对求解。
	float Compression = 0.0f;

	// 首次求解标记：跳过一次压缩速度计算，避免出生时的阻尼冲击。
	bool bSolved = false;

	// 车轮角速度（rad/s）。
	float Omega = 0.0f;

	// 轮稳定标识（来自配置；未配置时取配置索引）。
	int32 StableId = -1;
	// 对应 WheelConfigs 中的索引（用于反查配置）。
	int32 ConfigIndex = -1;

	// 槽位配置镜像。
	ECirrovaWheelAxisType AxisType = ECirrovaWheelAxisType::X;
	bool bReverseDirection = false;
	FVector ForceOffsetCm = FVector::ZeroVector;
	FVector ForceApplicationPoint = FVector::ZeroVector;
	float SuspensionForceEffect = 1.0f;

	// 逐轮轮胎配置镜像。
	float FrictionMultiplier = 1.0f;
	float LateralFrictionScale = 1.0f;
	float StaticFrictionScale = 1.0f;
	float LateralStiffnessOverride = 0.0f;
	float LateralSlipGraphMultiplier = 1.0f;
	float SlipAngleLimitDeg = 0.0f;
	float SlipModifier = 1.0f;
	float MaxRotationVelocityRadPerSec = 0.0f;
	float WheelInertia = 0.0f;
	std::vector<CirrovaEngine::FCirrovaSlipPoint> LateralSlipGraph;

	// 转向状态（逐轮状态模式）。
	float SteeringTargetRad = 0.0f;
	float SteeringMaxAngleRad = 0.0f;
	float SteeringRiseRateRad = 0.0f;
	float SteeringFallRateRad = 0.0f;
	float SteeringAngleRatio = 0.7f;
	float SelfAligningGainDegPerNs = 0.0f;
	float SteeringWheelBaseCm = 0.0f;
	float SteeringTrackWidthCm = 0.0f;
	CirrovaEngine::ECirrovaSteeringType SteeringType = CirrovaEngine::ECirrovaSteeringType::SingleAngle;

	// 制动/辅助逐轮配置。
	float MaxBrakeTorqueCapacity = 0.0f;
	float HandbrakeTorqueCapacity = 0.0f;
	float AutoHandbrakeTorqueCapacity = 0.0f;
	bool bHandbrakeEnabled = false;
	bool bAutoHandbrakeEnabled = false;
	bool bABSEnabled = false;
	bool bTCSEnabled = false;
	bool bAutoHandbrakeActive = false;
	bool bHandbrakeApplied = false;

	// 本步转向节目标转角（rad；容器车辆坐标系 X=右，绕上轴正值为右转）。
	float SteeringAngleRad = 0.0f;

	// 本步制动信号（归一化 [0,1]，含手刹与 ABS 调制），相对转向节制动容量。
	float BrakeSignal = 0.0f;

	// 轮胎冲量模型使用的轮端等效转动惯量（kg·m²）。
	float EffectiveInertia = 0.0f;

	// 轮胎约束当前采用的轮端惯量消元项 R²/J（1/kg）；约束未启用时为 0。
	float ConstraintWheelInverseMass = 0.0f;

	// 轮心（世界坐标，cm）。
	FVector WheelCenter = FVector::ZeroVector;

	// 接触解（世界坐标与接触坐标系）。
	bool bInContact = false;
	FVector ContactPoint = FVector::ZeroVector;
	FVector ContactNormal = FVector::UpVector;
	FVector LongitudinalAxis = FVector::ForwardVector;
	FVector LateralAxis = FVector::RightVector;

	// 接触点速度缓存（世界坐标，cm/s）。
	FVector ContactVelocity = FVector::ZeroVector;

	// 接触点地面速度（世界坐标，cm/s），含地面刚体的平动与转动贡献。
	FVector GroundVelocity = FVector::ZeroVector;

	// 滚动阻力（N），作为外部力施加于接触点；不产生车轮反作用。
	float RollingResistance = 0.0f;

	// 本求解器步内的支撑力（悬挂 + 防倾杆，世界坐标，N），施加后清零。
	FVector SupportForce = FVector::ZeroVector;

	// 本求解器步内待施加于接触点的轮胎力（世界坐标，N）：
	// 外力回退为各内部子步的合力累计，约束模式为滚动阻力。
	FVector TireForce = FVector::ZeroVector;

	// 本步力解（SI，供输出快照）。
	float SuspensionForce = 0.0f;
	float AntiRollForce = 0.0f;
	float NormalLoad = 0.0f;
	CirrovaEngine::FTireForces TireForces;

	// 接触点相对速度在接触坐标系下的分量（m/s）与侧偏角（rad）。
	float ContactLongitudinalSpeed = 0.0f;
	float ContactLateralSpeed = 0.0f;
	float SlipAngleRad = 0.0f;

	// 滑移率与轮面线速度（m/s）。
	float SlipRatio = 0.0f;
	float SurfaceSpeed = 0.0f;

	// 侧向松弛：一阶过滤后的侧偏角（rad）与初始化标志。
	float RelaxedSlipAngleRad = 0.0f;
	bool bRelaxationInitialized = false;

	// 压缩速度（m/s）与钳制标志。
	float CompressionVelocity = 0.0f;
	bool bCompressionVelocityClamped = false;

	// 弹簧长度是否取自原生约束求解值。
	bool bUsingConstraintLength = false;

	// 输出的轮胎力只含摩擦分量，滚动阻力单独记录；力矩不含滚动阻力。
	float TireFrictionLongitudinal = 0.0f;
	float TireFrictionLateral = 0.0f;
	float WheelTorque = 0.0f;

	// 载荷敏感与地面材质合并后的纵/侧向摩擦界（N）与椭圆利用率。
	float FrictionForceLimit = 0.0f;
	float PendingFrictionForceLimit = 0.0f;
	float LateralForceLimit = 0.0f;
	float StaticFrictionForceLimit = 0.0f;
	float StaticLateralForceLimit = 0.0f;
	float KineticFrictionForceLimit = 0.0f;
	float KineticLateralForceLimit = 0.0f;
	float FrictionUtilization = 0.0f;

	// 接触地面材质的动/静摩擦系数；无材质时均为 1。
	float GroundFriction = 1.0f;
	float GroundStaticFriction = 1.0f;

	// 纵向松弛后的轮面线速度（m/s）与初始化标志。
	float RelaxedSurfaceSpeed = 0.0f;
	bool bLongitudinalRelaxationInitialized = false;

	// 该轮本步是否以轮胎约束进入求解器。
	bool bTireConstraintApplied = false;

	// 本步制动扭矩容量（N·m）：脚刹（含 ABS 调制）与手刹取较大值。
	float BrakeTorqueCapacity = 0.0f;

	// 锁止观测：约束求解后轮端静止（|ω| < 0.5 rad/s）且制动容量非零；
	// P1.4 起锁止是涌现行为，不再是输入判据。
	bool bWheelLocked = false;

	// 累积滚动角（rad）、触底与打滑滞后状态（PT 持久）。
	float WheelAngleRad = 0.0f;
	bool bSuspensionBottomedOut = false;
	bool bWheelSlip = false;

	// 上一物理帧求解的冲量（N·s）与累计窗口（s）。
	float LongitudinalImpulse = 0.0f;
	float LateralImpulse = 0.0f;
	float ImpulseWindow = 0.0f;

	// 本步地面反力冲量（N·s，接触坐标系）；仅动态地面且开启时非零。
	float GroundReactionImpulseLongitudinal = 0.0f;
	float GroundReactionImpulseLateral = 0.0f;

	// 原生悬挂约束：句柄在游戏线程创建与释放，物理线程只更新目标。
	bool bUseSuspensionConstraint = false;
	FPhysicsConstraintHandle SuspensionConstraintHandle;
	Chaos::FSuspensionConstraint* SuspensionConstraint = nullptr;

	// 本步射线命中的地面物理代理（非拥有指针）。
	IPhysicsProxyBase* GroundProxy = nullptr;

	// 地面代理是否可被原生悬挂约束使用（引擎只接受单粒子代理）。
	bool bGroundSupportsConstraint = false;

	// 重演地面缓存（04 §5.4）：正常帧缓存静态地面平面与摩掖，重演帧平面求交复用。
	bool bResimGroundCacheValid = false;
	int32 ResimGroundCacheAge = 0;
	FVector ResimGroundPoint = FVector::ZeroVector;
	FVector ResimGroundNormal = FVector::UpVector;
	float ResimGroundFriction = 1.0f;
	float ResimGroundStaticFriction = 1.0f;
	IPhysicsProxyBase* ResimGroundProxy = nullptr;
	bool ResimGroundSupportsConstraint = false;
};

/** 按压缩量线性插值刚度倍率；曲线为空时返回 1。 */
inline float EvaluateSuspensionStiffnessScale(
	const TArray<FCirrovaSuspensionCurveRuntimePoint>& Curve,
	const float Compression
)
{
	if (Curve.IsEmpty()) { return 1.0f; }
	if (Compression <= Curve[0].Compression) { return Curve[0].StiffnessScale; }

	for (int32 Index = 1; Index < Curve.Num(); ++Index)
	{
		if (Compression > Curve[Index].Compression) { continue; }

		const float Span = Curve[Index].Compression - Curve[Index - 1].Compression;
		const float Alpha = Span > KINDA_SMALL_NUMBER
			? (Compression - Curve[Index - 1].Compression) / Span
			: 0.0f;
		return FMath::Lerp(Curve[Index - 1].StiffnessScale, Curve[Index].StiffnessScale, Alpha);
	}
	return Curve.Last().StiffnessScale;
}

/** 当前压缩量下的弹簧刚度：基础刚度 × 曲线倍率 + 渐进限位刚度。 */
inline float EvaluateSuspensionStiffness(
	const FCirrovaWheelRuntime& Wheel,
	const float Compression
)
{
	float Stiffness = Wheel.SuspensionStiffness
		* EvaluateSuspensionStiffnessScale(Wheel.SuspensionCurve, Compression);
	if (Wheel.BumpStopStiffness > 0.0f && Compression > Wheel.BumpStopStart)
	{
		Stiffness += Wheel.BumpStopStiffness;
	}
	return FMath::Max(Stiffness, 0.0f);
}

/** 按压缩速度方向选择压缩或回弹阻尼；0 时退回基础阻尼。 */
inline float SelectSuspensionDamping(
	const FCirrovaWheelRuntime& Wheel,
	const float CompressionVelocity
)
{
	const float Selected = CompressionVelocity >= 0.0f
		? Wheel.CompressionDamping
		: Wheel.ReboundDamping;
	return Selected > 0.0f ? Selected : Wheel.SuspensionDamping;
}

/** 防倾杆运行态：成对车轮的附加法向力，物理线程读写。 */
struct FCirrovaAntiRollBarRuntime
{
	int32 WheelA = 0;
	int32 WheelB = 1;
	float Stiffness = 0.0f;
};

/** 已编译效应器的端口与宿主行为，按容器编译顺序保存。 */
struct FCirrovaBoundEffector
{
	CirrovaContainer::FPortId TriggerPort;
	int32 ConfigIndex = INDEX_NONE;
	TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> Executor;
	// 断线只将输入置零；正在自主运行的执行器仍须 PreSolve。
	bool bTriggerConnected = false;
	// 编译计划解析出的模式与类别掩码；未声明显式模式时均为 0。
	uint32 ResolvedModeId = 0;
	uint32 ResolvedClassMask = 0;
	// 模块的轴端口与锚点连接状态；未连接时不读写轴。
	CirrovaContainer::FPortId ShaftPort;
	bool bShaftConnected = false;
	// 配置稳定标识与类型（输出快照用）。
	int64 StableId = 0;
	FName TypeId = NAME_None;
};

/** 每个修订对应一个编译计划。发布后 GT 只读修订、绑定与端口，不访问仿真器或执行器状态。 */
struct FCirrovaModulePlan
{
	FCirrovaModulePlan() = default;
	FCirrovaModulePlan(const FCirrovaModulePlan&) = delete;
	FCirrovaModulePlan& operator=(const FCirrovaModulePlan&) = delete;

	TUniquePtr<CirrovaContainer::FSimulator> Simulator;
	uint64 Revision = 0;
	TArray<FCirrovaBoundEffector> Effectors;
	TArray<CirrovaContainer::FPortId> TriggerSourcePorts;
};

/** 模块输出快照（供 GT 表现/调试）。 */
struct FCirrovaModuleOutput
{
	int64 StableId = 0;
	int32 ConfigIndex = INDEX_NONE;
	FName TypeId = NAME_None;
	bool bTriggered = false;
	float TriggerLevel = 0.0f;
	FCirrovaModuleAnimationState AnimationState;
	FString DebugString;
};

/** 载具物理运行态：构建完成后归物理线程所有。 */
struct FCirrovaVehicleRuntime
{
	FCirrovaVehicleRuntime() = default;
	FCirrovaVehicleRuntime(const FCirrovaVehicleRuntime&) = delete;
	FCirrovaVehicleRuntime& operator=(const FCirrovaVehicleRuntime&) = delete;

	// 注册后仅 PT 在求解步边界切换此指针；GT 持有自己的计划引用。
	TSharedPtr<FCirrovaModulePlan, ESPMode::ThreadSafe> Graph = MakeShared<FCirrovaModulePlan, ESPMode::ThreadSafe>();

	// 单物理步模块命令缓冲；物理线程内重置与消费。
	FCirrovaCommandBuffer CommandBuffer;

	TArray<FCirrovaWheelRuntime> Wheels;

	// 防倾杆：成对车轮索引与扭转刚度（N/m）。
	TArray<FCirrovaAntiRollBarRuntime> AntiRollBars;

	float ChassisMass = 0.0f;

	// 轮胎以求解器约束耦合；容器不可用时为 false（与原生悬挂开关解耦）。
	bool bUseTireConstraint = false;

	// 允许底盘休眠；false 时物理线程每步保持唤醒。
	bool bAllowPhysicsSleep = true;

	// 强制悬挂走射线弹簧回退（忽略地面代理类型），用于验证 Landscape 回退路径。
	bool bForceSuspensionFallback = false;

	// 本步耦合诊断：外力回退的内部子步数、求解器步长与轮胎约束形态。
	int32 AppliedSubsteps = 1;
	float SolverDeltaTime = 0.0f;
	bool bTireConstraintCoupling = false;
	bool bSubstepBudgetExceeded = false;

	// 静止保持的位移锚点（世界坐标，cm）。
	FVector LastChassisLocation = FVector::ZeroVector;
	bool bLastChassisLocationValid = false;

	// 本物理步是否处于静止保持；PostSolve 据此清除残余速度，帮助底盘休眠。
	bool bStaticHoldActive = false;

	// 最大转向角（弧度）。
	float MaxSteeringAngle = 0.0f;

	// 防翻滚：车身 up 与世界 up 最大夹角的余弦；< 0 禁用。
	float MaxPitchRollCos = -1.0f;

	// 车轮接触检测探针形态。
	ECirrovaWheelProbeMode WheelProbeMode = ECirrovaWheelProbeMode::Cylinder;

	// 轮胎纵/侧向松弛长度（m）；0 关闭。
	float TireRelaxationLength = 0.3f;

	// ABS 参数：进入/退出滑移阈值、泄压/建压速率（每秒）、最低生效车速（m/s）。
	float ABSSlipThreshold = 0.3f;
	float ABSReleaseThreshold = 0.15f;
	float ABSReleaseRate = 40.0f;
	float ABSApplyRate = 60.0f;
	float ABSMinSpeed = 2.0f;

	// TCS 参数：滑移阈值与泄压速率（每秒）。
	float TCSSlipThreshold = 0.20f;
	float TCSReleaseRate = 10.0f;

	// 逐轮转向节信号端口（转向节端口索引 2）。
	TArray<CirrovaContainer::FPortId> SteeringSignalPorts;

	// 参考转向角（rad；容器约定正值为右转），受转向速率限制。
	float SteeringAngleRad = 0.0f;

	// 阿克曼转向与转向速率限制。
	bool bEnableAckermannSteering = true;
	float SteeringRateLimitRad = 0.0f;

	// 手刹：最大扭矩（N·m）与是否仅后轴。
	float MaxHandbrakeTorque = 0.0f;
	bool bHandbrakeRearOnly = true;

	// 发动机制动曲线（启用时容器内置线性制动置 0）。
	bool bUseEngineBrakingCurve = false;
	// 怠速角速度（rad/s），用于判定是否进入发动机制动区间。
	float EngineIdleAngularVelocity = 0.0f;
	TArray<FCirrovaEngineBrakingRuntimePoint> EngineBrakingCurve;

	// 扭矩矢量：开关与强度（N·m）。
	bool bEnableTorqueVectoring = false;
	float TorqueVectoringStrength = 0.0f;

	// 最近一步的驾驶输入缓存（扭矩矢量/传动/模块用）。
	float LastThrottleInput = 0.0f;
	float LastSteeringInput = 0.0f;
	float LastBrakeInput = 0.0f;
	float LastHandbrakeInput = 0.0f;
	float LastClutchInput = 0.0f;
	bool bLastReverseRequest = false;
	bool bLastEngineEnabled = true;
	int32 LastGearInput = 0;
	float LastVehicleSpeedMps = 0.0f;
	float LastForwardSpeedMps = 0.0f;
	FVector LastChassisLocationCm = FVector::ZeroVector;

	// 空气动力学：阻力与下压力（SI）。
	bool bEnableAerodynamics = true;
	float AeroAirDensity = 1.225f;
	float AeroDragCoefficient = 0.35f;
	float AeroFrontalArea = 2.2f;
	float AeroDownforceCoefficient = 0.8f;
	FVector AeroCenterOfPressure = FVector::ZeroVector;

	float TireFriction = 1.0f;
	float TireLateralFrictionScale = 1.0f;
	float TireStaticFrictionScale = 1.0f;
	float TireLateralStiffness = 0.0f;
	float TireLoadSensitivity = 0.0f;
	float TireReferenceLoad = 0.0f;
	float TireRollingResistance = 0.0f;
	float WheelInertia = 0.0f;
	// 逐轮制动扭矩容量（N·m）；含前后轴比例。
	TArray<float> MaxBrakeTorquePerWheel;

	// 逐轮转向节制动力矩容量（N·m）：脚刹与手刹容量的较大值。
	TArray<float> KnuckleBrakeTorquePerWheel;

	// 逐轮转向节制动信号端口；P1.4 起信号经此直写，不再经过制动分发器。
	TArray<CirrovaContainer::FPortId> BrakeSignalPorts;

	// ABS 逐轮调制（[0,1]，1 为全压）；物理线程读写，游戏线程只读遥测。
	TArray<float> ABSModulation;

	// 逐轮是否连接驱动链（决定 TCS 滑移监控范围）。
	TArray<bool> DrivenWheels;

	// TCS 油门倍率（[0,1]）；驱动轮滑移超限时泄压。
	float TCSModulation = 1.0f;

	// 是否启用 ABS 与 TCS。
	bool bEnableABS = false;
	bool bEnableTCS = false;

	CirrovaContainer::FPortId ThrottleSignalPort;
	CirrovaContainer::FPortId GearSignalPort;
	CirrovaContainer::FPortId EngineShaftPort;
	CirrovaContainer::FPortId ClutchEngagePort;

#pragma region 扩展运行态

	// 已应用的模块/拓扑计划修订与最近一次电平（不可变计划不承载 PT 可变字段）。
	uint64 AppliedRevision = 0;
	TArray<float> AppliedTriggerLevels;
	bool bReportedInheritFailure = false;

	// 传动运行态与端口。
	FCirrovaDrivetrainRuntime Drivetrain;
	FCirrovaDrivetrainOutput DrivetrainOutput;
	FCirrovaDrivetrainTorques DrivetrainTorques;

	// 输入时序/一次性脉冲消费（多子步下同一帧输入仅首个消费子步生效）。
	int32 LastInputTimestamp = INDEX_NONE;
	uint32 LastGearSerial = 0;
	bool bApplyGearInputThisStep = true;
	bool bGearStateAppliedThisStep = false;
	bool bPendingChangeUp = false;
	bool bPendingChangeDown = false;
	bool bPendingNeutralReset = false;
	float TimeDilation = 1.0f;
	bool bLocalControl = true;
	bool bKeepAwake = false;
	float InputAirDensity = 1.225f;
	FVector InputGravityMps2 = FVector(0.0f, 0.0f, -9.8f);

	// 转向全局配置与逐轮状态模式开关。
	ECirrovaSteeringTypeOverride SteeringTypeOverride = ECirrovaSteeringTypeOverride::UseLegacyBool;
	float SteeringAngleRatio = 0.7f;
	float SteeringRiseRateRad = 0.0f;
	float SteeringFallRateRad = 0.0f;
	float SelfAligningGainDegPerNs = 0.0f;
	bool bUsePerWheelSteeringState = false;
	std::vector<CirrovaEngine::FCirrovaSpeedSteeringPoint> SpeedSteeringCurve;

	// 制动/辅助/接触扩展配置。
	TArray<float> HandbrakeTorquePerWheel;
	TArray<float> AutoHandbrakeTorquePerWheel;
	TArray<uint8> HandbrakeEnabledPerWheel;
	TArray<uint8> AutoHandbrakeEnabledPerWheel;
	TArray<uint8> ABSEnabledPerWheel;
	TArray<uint8> TCSEnabledPerWheel;
	bool bEnableAutoHandbrake = false;
	float AutoHandbrakeVelocityThresholdMps = 0.1f;
	bool bAutoHandbrakeActive = false;
	float DefaultSurfaceFriction = 1.0f;
	bool bApplyWheelForceToGroundBody = false;
	float GroundForceScale = 1.0f;
	float SuspensionBottomOutTolerance = 0.005f;
	float SlipStartAngleRad = 0.10471976f;
	float SlipStopAngleRad = 0.05235988f;
	float SlipStartRatio = 0.0f;
	float SlipStopRatio = 0.0f;

	// 气动/物理体扩展配置。
	float AeroXAxisMultiplier = 1.0f;
	float AeroYAxisMultiplier = 1.0f;
	float AeroAngularDamping = 0.0f;
	float AeroMinSpeed = 1.0f;
	bool bOverrideBodyDamping = false;
	float BodyLinearDamping = 0.0f;
	float BodyAngularDamping = 0.0f;
	bool bNeverSleep = false;

	// 输出辅助。
	TArray<FCirrovaModuleOutput> ModuleOutputs;
	float LastEngineNetTorque = 0.0f;
	float LastClutchSlip = 0.0f;
	bool bLastOverRev = false;
	bool bLastCreepActive = false;
	bool bLastTorqueRateLimited = false;

	// 网络物理/状态记录/重演。
	TSharedPtr<FCirrovaNetworkBridge> NetworkBridge;
	TArray<FCirrovaRotationStatePort> RotationStatePorts;
	uint32 NetworkLayoutHash = 0;
	bool bResimulating = false;
	int32 NetworkInputTimestampCounter = 1000000;
	FCirrovaPreparedNetworkControl PreparedNetworkControl;
	int32 ResimGroundCacheHits = 0;
	int32 ResimGroundCacheMisses = 0;
	int32 ResimGroundDynamicInvalidations = 0;

#pragma endregion
};

/** 有序命名通道快照（按名称排序，避免 TMap 顺序差异）。 */
struct FCirrovaNamedChannel
{
	FName Name = NAME_None;
	FCirrovaChannelValue Value;
	bool bState = false;
};

/** 游戏线程写入、物理线程消费的单载具输入。 */
struct FCirrovaVehicleAsyncInput
{
	int32 VehicleId = INDEX_NONE;
	FCirrovaVehicleRuntime* Runtime = nullptr;
	IPhysicsProxyBase* Proxy = nullptr;
	// 游戏线程收集的宽相候选，物理线程只做窄相查询。
	TArray<Chaos::FConstPhysicsObjectHandle> BlockingObjects;
	// 不可作为原生悬挂约束支持地面的候选（如 Cluster Union 子件子物理对象）。
	TArray<Chaos::FConstPhysicsObjectHandle> UnsupportedGroundObjects;
	// 计划与电平作为同一个快照发布，电平按该计划的 TriggerSourcePorts 排列。
	TSharedPtr<FCirrovaModulePlan, ESPMode::ThreadSafe> ModulePlan;
	TArray<float> TriggerLevels;
	float Throttle = 0.0f;
	float Steering = 0.0f;
	float Brake = 0.0f;
	float Handbrake = 0.0f;
	float Clutch = 0.0f;
	float Boost = 0.0f;
	float Pitch = 0.0f;
	float Roll = 0.0f;
	float Yaw = 0.0f;
	int32 Gear = 0;
	/** 绝对挡位输入序列号：变化时 PT 采用 Gear，否则保留脉冲逐挡目标。 */
	uint32 GearSerial = 0;
	bool bReverseRequest = false;
	bool bChangeUp = false;
	bool bChangeDown = false;
	bool bNeutralReset = false;
	// EngineEnabled 控制闸门结果；false 时原动机无驱动/怠速/蠕行/超速制动。
	bool bEngineEnabled = true;

#pragma region 扩展输入

	// 输入时序与模式。
	int32 InputTimestamp = 0;
	float TimeDilation = 1.0f;
	bool bLocalControl = true;
	bool bKeepAwake = false;
	bool bResetRequested = false;
	bool bTeleportRequested = false;
	bool bResimulating = false;
	float AirDensityKgM3 = 1.225f;
	FVector GravityMps2 = FVector(0.0f, 0.0f, -9.8f);

	// 命名通道与状态（已排序）。
	TArray<FCirrovaNamedChannel> Channels;
	TArray<FCirrovaNamedChannel> States;

#pragma endregion
};

/** 单轮输出快照，游戏线程只读。 */
struct FCirrovaWheelOutput
{
	bool bInContact = false;
	float Omega = 0.0f;
	float SurfaceSpeed = 0.0f;
	float EffectiveInertia = 0.0f;
	float ConstraintWheelInverseMass = 0.0f;
	float SuspensionLength = 0.0f;
	float SuspensionForce = 0.0f;
	float AntiRollForce = 0.0f;
	float NormalLoad = 0.0f;
	float Compression = 0.0f;
	float CompressionVelocity = 0.0f;
	bool bCompressionVelocityClamped = false;
	bool bNativeSuspensionActive = false;
	bool bGroundProxyUnsupported = false;
	bool bUsingConstraintLength = false;
	float SuspensionConstraintLength = 0.0f;
	float TireLongitudinalForce = 0.0f;
	float TireLateralForce = 0.0f;
	float WheelTorque = 0.0f;
	float RollingResistance = 0.0f;
	float FrictionForceLimit = 0.0f;
	float LateralForceLimit = 0.0f;
	float StaticFrictionForceLimit = 0.0f;
	float StaticLateralForceLimit = 0.0f;
	float KineticFrictionForceLimit = 0.0f;
	float KineticLateralForceLimit = 0.0f;
	float GroundFriction = 1.0f;
	float GroundStaticFriction = 1.0f;
	float RelaxedSurfaceSpeed = 0.0f;
	float FrictionUtilization = 0.0f;
	bool bTireConstraintApplied = false;
	bool bWheelLocked = false;
	float BrakeTorqueCapacity = 0.0f;
	float ABSModulation = 1.0f;
	float SteeringAngleDegrees = 0.0f;
	float LongitudinalImpulse = 0.0f;
	float LateralImpulse = 0.0f;
	float ImpulseWindow = 0.0f;
	float ContactLongitudinalSpeed = 0.0f;
	float ContactLateralSpeed = 0.0f;
	float SlipRatio = 0.0f;
	float SlipAngleDegrees = 0.0f;
	float RelaxedSlipAngleDegrees = 0.0f;
	FVector SuspensionAxis = FVector::UpVector;
	FVector ContactPoint = FVector::ZeroVector;
	FVector ContactNormal = FVector::UpVector;
	FVector LongitudinalAxis = FVector::ForwardVector;
	FVector LateralAxis = FVector::RightVector;
	FVector ContactVelocity = FVector::ZeroVector;
	FVector GroundVelocity = FVector::ZeroVector;

#pragma region 扩展输出

	float WheelAngleRad = 0.0f;
	float SteeringTargetAngleDegrees = 0.0f;
	bool bSuspensionBottomedOut = false;
	bool bWheelSlip = false;
	float TCSModulation = 1.0f;
	bool bAutoHandbrakeActive = false;
	bool bHandbrakeApplied = false;
	float GroundReactionImpulseLongitudinal = 0.0f;
	float GroundReactionImpulseLateral = 0.0f;
	float ForceApplicationPointX = 0.0f;
	float ForceApplicationPointY = 0.0f;
	float ForceApplicationPointZ = 0.0f;

#pragma endregion
};

/** 单载具输出快照，游戏线程只读。 */
struct FCirrovaVehicleOutput
{
	int32 VehicleId = INDEX_NONE;
	uint64 ModuleRevision = 0;
	bool bGrounded = false;
	bool bSubstepBudgetExceeded = false;
	bool bTireConstraintCoupling = false;
	int32 AppliedSubsteps = 1;
	float SolverDeltaTime = 0.0f;
	float EngineOmega = 0.0f;
	float EngineRPM = 0.0f;
	TArray<FCirrovaWheelOutput> Wheels;

#pragma region 扩展输出

	// 输出时间戳（Chaos Sim 时间，s）与本步真实步长。
	float InternalTime = 0.0f;
	float StepDeltaSeconds = 0.0f;

	// 动力总成与车辆状态。
	int32 CurrentGear = 0;
	int32 TargetGear = 0;
	bool bShifting = false;
	bool bNeutralRequested = false;
	bool bAutoShiftArmed = false;
	float ShiftTimer = 0.0f;
	float HysteresisTimer = 0.0f;
	int32 LastEngagedGear = 0;
	bool bHasGearShiftBaseline = false;
	float ChangeUpRPM = 0.0f;
	float ChangeDownRPM = 0.0f;
	float GearRatio = 0.0f;
	float EngineTorqueNm = 0.0f;
	float ClutchEngagement = 1.0f;
	float ClutchSlipRad = 0.0f;
	bool bOverRev = false;
	bool bIdleCreepActive = false;
	bool bPrimeMoverEnabled = true;
	float TCSModulation = 1.0f;
	float VehicleSpeedMps = 0.0f;
	float ForwardSpeedMps = 0.0f;
	FVector ChassisLocationCm = FVector::ZeroVector;
	bool bAutoHandbrakeActive = false;
	bool bReplaySuppressed = false;

	// 模块输出（按模块配置/效应器顺序）。
	TArray<FCirrovaModuleOutput> ModuleOutputs;

#pragma endregion
};
