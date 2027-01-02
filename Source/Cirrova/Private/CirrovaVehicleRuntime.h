#pragma once

#include "CoreMinimal.h"
#include "CirrovaSimulationSimulator.h"
#include "CirrovaSimulationExecution.h"
#include "CirrovaSimulationTypes.h"
#include "CirrovaEngineTire.h"
#include "CirrovaEngineSteering.h"
#include "CirrovaEngineSpring.h"
#include "CirrovaEngineFriction.h"
#include "CirrovaCommandBuffer.h"
#include "CirrovaDrivetrainRuntime.h"
#include "CirrovaModuleRuntime.h"
#include "CirrovaOutputContract.h"
#include "CirrovaVehicleTopology.h"
#include "CirrovaTypes.h"
#include "CirrovaVehicleConfig.h"
#include "CirrovaVehicleInput.h"
#include "CirrovaVehicleSettings.h"
#include "CirrovaPhysicsAdapter.h"
#include "CirrovaWheelFrictionConstraints.h"
#include "CirrovaVehicleStabilityConstraints.h"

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

/** 物理线程网络桥运行态前置声明。 */
struct FCirrovaNetworkBridge;

/** 单个动力源运行态：稳定标识与端口绑定（支持多源，不取第一个匹配）。 */
struct FCirrovaPowerSourceRuntime
{
	FName NodeStableId;
	FName Role;
	bool bMotor = false;
	CirrovaSimulation::FPortId ShaftPort;
	CirrovaSimulation::FPortId ThrottlePort;
	// 独立油门/启停通道名；None 或 "Throttle" 沿用全局油门，其余通道缺失时按 0 处理。
	FName ThrottleChannel;
	FName EnableChannel;
};

/** 模块命名端口绑定：声明顺序槽位与连接状态。 */
struct FCirrovaBoundModulePort
{
	FName Name;
	int32 Slot = INDEX_NONE;
	CirrovaSimulation::FPortId Port;
	bool bConnected = false;
};

/** 单条履带运行态（物理线程）。 */
struct FCirrovaTrackRuntime
{
	int32 StableId = -1;
	ECirrovaTrackSide Side = ECirrovaTrackSide::Left;
	int32 ConfigIndex = -1;
	CirrovaSimulation::FPortId DrivePort;
	CirrovaSimulation::FPortId BrakePort;
	/** FTrack 轮端口（与 ActiveWheelIndices 顺序一致）。 */
	TArray<CirrovaSimulation::FPortId> WheelPorts;
	/** 本履带覆盖的活跃轮索引（顺序与 FTrack 轮端口一致）。 */
	TArray<int32> ActiveWheelIndices;
	TArray<float> WheelRatios;
	float DrivenRadiusM = 0.0f;
	float DifferentialRatio = 6.0f;
	float InertiaKgM2 = 10.0f;
	float AngularDamping = 0.5f;
	float MaxBrakeTorqueNm = 15000.0f;
	float Omega = 0.0f;
	float SurfaceSpeedMps = 0.0f;
	float BrakeSignal = 0.0f;
	float BrakeTorqueCapacity = 0.0f;
	/** 本物理步轮胎约束组回注到履带驱动自由度的净力矩（N·m，步内一次性）。 */
	float TireGroupTorqueNm = 0.0f;
};

/** 状态端口稳定键绑定（网络/快照状态记录）。 */
struct FCirrovaRotationStatePort
{
	FString StableKey;
	CirrovaSimulation::FPortId Port;
};

/** 有序命名通道快照（按名称排序，避免 TMap 顺序差异）。 */
struct FCirrovaNamedChannel
{
	FName Name = NAME_None;
	FCirrovaChannelValue Value;
	bool bState = false;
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
	/** 由快照命名通道/状态解析出的稳定名称与值（按名称排序）。 */
	TArray<FCirrovaNamedChannel> Channels;
	TArray<FCirrovaNamedChannel> States;
	/** 履带左右比通道推导结果；未出现对应通道时为 false 并保持中性 1/1。 */
	bool bHasTrackRatios = false;
	float LeftTrackRatio = 1.0f;
	float RightTrackRatio = 1.0f;
};

/** 单轮物理运行态，仅在物理线程读写。 */
struct FCirrovaWheelRuntime
{
	// 悬挂上挂点（底盘本地空间，cm）。
	FVector MountLocation = FVector::ZeroVector;

	// 悬挂轴与转向轴（底盘本地空间，单位向量）。由空间域关节描述导出。
	FVector SuspensionAxis = FVector::UpVector;
	FVector SteeringAxis = FVector::UpVector;

	// 车轮旋转轴端口（读角速度、注入反作用力矩）。
	CirrovaSimulation::FPortId ShaftPort;

	// 轮胎摩擦约束在共享容器中的索引；仅物理线程读写。
	int32 TireConstraintIndex = INDEX_NONE;

	// 是否参与转向（决定接触坐标系的转向角）。
	bool bSteerable = false;

	// 悬挂参数（SI）。基本字段保留用于兼容其它调用点；SpringSettings 保存解析后的参数化模式。
	float SuspensionStiffness = 0.0f;
	float SuspensionDamping = 0.0f;
	float CompressionDamping = 0.0f;
	float ReboundDamping = 0.0f;
	float SuspensionPreload = 0.0f;
	float BumpStopStiffness = 0.0f;
	float BumpStopStart = 0.0f;
	CirrovaEngine::FCirrovaSpringSettings SpringSettings;
	bool bUseGeometryCompensation = true;
	float SuspensionPreloadLengthM = 0.0f;
	float WheelAngularDamping = 0.0f;
	/** 运行态按粒子惯量计算的有效质量（kg）与基础刚度/阻尼（每步刷新）。 */
	float EffectiveMassKg = 1.0f;
	float SpringStiffnessNPerM = 0.0f;
	float SpringDampingNsPerM = 0.0f;
	bool bSpringMassFromParticle = false;
	/** 支撑力施加点模式与底盘本地固定点（cm）。 */
	ECirrovaSuspensionForcePointMode SuspensionForcePointMode = ECirrovaSuspensionForcePointMode::WheelCenter;
	FVector SuspensionForcePointLocalCm = FVector::ZeroVector;
	/** 本步解析得到的支撑力世界作用点（cm）。 */
	FVector SuspensionForcePointWorld = FVector::ZeroVector;
	/** 该轮因 FixedBodyPoint 无法由原生悬挂约束表达而被禁用原生路径。 */
	bool bNativeSuspensionDisabledByForcePoint = false;
	/** 圆柱探针本步是否使用双球近似降级路径。 */
	bool bCylinderProbeApproximate = false;
	TArray<FCirrovaSuspensionCurveRuntimePoint> SuspensionCurve;

	// 车轮显式基向量（底盘本地）与解析后的世界基输出。
	bool bOverrideWheelBasis = false;
	FVector WheelUpLocal = FVector(0.0f, 0.0f, 1.0f);
	FVector WheelForwardLocal = FVector(1.0f, 0.0f, 0.0f);
	FVector SteeringAxisLocal = FVector(0.0f, 0.0f, 1.0f);
	FVector WheelUpWorld = FVector(0.0f, 0.0f, 1.0f);
	FVector WheelForwardWorld = FVector(1.0f, 0.0f, 0.0f);
	FVector WheelSpinAxisWorld = FVector(0.0f, 1.0f, 0.0f);

	// 逐轮探针模式与最大坡角。
	ECirrovaWheelProbeMode EffectiveProbeMode = ECirrovaWheelProbeMode::Cylinder;
	float MaxSlopeAngleDeg = 80.0f;
	float MaxSlopeCos = 0.173648f;

	// 接触 LOD：逐轮间隔覆盖、预测缓存与调度状态。
	int32 ProbeIntervalOverride = -1;
	int32 LastFullProbeStep = -1;
	bool bPredictedContact = false;
	bool bForceFullProbe = true;
	bool bContactCacheValid = false;
	FVector CachedContactPoint = FVector::ZeroVector;
	FVector CachedContactNormal = FVector::UpVector;
	FVector CachedWheelUpWorld = FVector(0.0f, 0.0f, 1.0f);
	FVector CachedWheelForwardWorld = FVector(1.0f, 0.0f, 0.0f);
	FVector CachedWheelSpinAxisWorld = FVector(0.0f, 1.0f, 0.0f);
	IPhysicsProxyBase* CachedGroundProxy = nullptr;
	FCirrovaParticleRef CachedGroundParticle;
	bool bCachedDynamicGround = false;
	float CachedGroundFriction = 1.0f;
	float CachedGroundStaticFriction = 1.0f;
	bool bCachedGroundSupportsConstraint = false;

	// 倾角辅助：上一物理步接触/冲量样本（用于下一步目标倾角）。
	bool bLeanSampleValid = false;
	FVector LeanSampleContactNormal = FVector::UpVector;
	FVector LeanSampleContactLateral = FVector::RightVector;
	float LeanSampleSuspensionImpulseNs = 0.0f;
	float LeanSampleLateralImpulseNs = 0.0f;

	// 轮胎策略/两体约束运行态。
	bool bTirePolicyApplied = false;
	// 履带轮运行态。
	int32 TrackRuntimeIndex = INDEX_NONE;
	float TrackGroupRatio = 1.0f;
	bool bTrackOwnsBrake = false;
	float TireGroupOmegaRad = 0.0f;
	float TireGroupAngularImpulseKgCm2s = 0.0f;
	bool bTwoBodyTireConstraintActive = false;
	FCirrovaParticleRef GroundParticle;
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
	// 锁止是涌现行为，不再是输入判据。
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
	FCirrovaSuspensionConstraintRef SuspensionConstraint;

	// 本步射线命中的地面物理代理（非拥有指针）。
	IPhysicsProxyBase* GroundProxy = nullptr;

	// 地面代理是否可被原生悬挂约束使用（引擎只接受单粒子代理）。
	bool bGroundSupportsConstraint = false;

	// 重演地面缓存：正常帧缓存静态地面平面与摩擦，重演帧平面求交复用。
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

/**
 * 悬挂几何夹角余弦：cosAlpha = clamp(dot(suspensionDirectionWorld, -contactNormal), 0.1, 1.0)。
 * 运行态 Wheel.SuspensionAxis 为“轮→底盘”向上方向，而接触法线为地面指向车外（同样向上），
 * 故压缩方向 d_s = -axisWorld 时 dot(d_s, -contactNormal) == dot(axisWorld, contactNormal)；
 * 垂直接触为 1。离地或无效回退 1。
 */
inline float ComputeSuspensionGeometryCosAlpha(
	const FTransform& ChassisToWorld,
	const FCirrovaWheelRuntime& Wheel,
	const FVector& ChassisUp
)
{
	if (!Wheel.bInContact) { return 1.0f; }
	FVector AxisWorld = ChassisToWorld.TransformVectorNoScale(Wheel.SuspensionAxis).GetSafeNormal();
	if (AxisWorld.IsNearlyZero() || AxisWorld.ContainsNaN())
	{
		AxisWorld = ChassisUp.GetSafeNormal();
	}
	if (AxisWorld.IsNearlyZero()) { return 1.0f; }
	FVector ContactNormal = Wheel.ContactNormal.GetSafeNormal();
	if (ContactNormal.IsNearlyZero() || ContactNormal.ContainsNaN()) { ContactNormal = AxisWorld; }
	const float CosAlpha = static_cast<float>(FVector::DotProduct(AxisWorld, ContactNormal));
	return FMath::IsFinite(CosAlpha) ? FMath::Clamp(CosAlpha, 0.1f, 1.0f) : 1.0f;
}

/** 几何补偿后的基础刚度（不含曲线倍率与渐进限位）。 */
inline float EvaluateCompensatedSuspensionBaseStiffness(
	const FCirrovaWheelRuntime& Wheel,
	const float Compression,
	const float CosAlpha
)
{
	float CompensatedStiffness = 0.0f;
	float CompensatedDamping = 0.0f;
	CirrovaEngine::ApplySpringGeometryCompensation(
		Wheel.SuspensionStiffness,
		0.0f,
		Wheel.bUseGeometryCompensation,
		CosAlpha,
		CompensatedStiffness,
		CompensatedDamping
	);
	const float Stiffness = CompensatedStiffness * EvaluateSuspensionStiffnessScale(Wheel.SuspensionCurve, Compression);
	return FMath::IsFinite(Stiffness) ? FMath::Max(Stiffness, 0.0f) : 0.0f;
}

/** 几何补偿后的刚度（含曲线倍率与渐进限位）。 */
inline float EvaluateCompensatedSuspensionStiffness(
	const FCirrovaWheelRuntime& Wheel,
	const float Compression,
	const float CosAlpha
)
{
	float Stiffness = EvaluateCompensatedSuspensionBaseStiffness(Wheel, Compression, CosAlpha);
	if (Wheel.BumpStopStiffness > 0.0f && Compression > Wheel.BumpStopStart)
	{
		Stiffness += Wheel.BumpStopStiffness;
	}
	return FMath::IsFinite(Stiffness) ? FMath::Max(Stiffness, 0.0f) : 0.0f;
}

/** 几何补偿后的压缩/回弹阻尼；0 时退回基础阻尼。 */
inline float SelectCompensatedSuspensionDamping(
	const FCirrovaWheelRuntime& Wheel,
	const float CompressionVelocity,
	const float CosAlpha
)
{
	float IgnoredStiffness = 0.0f;
	float CompensatedDamping = 0.0f;
	CirrovaEngine::ApplySpringGeometryCompensation(
		0.0f,
		SelectSuspensionDamping(Wheel, CompressionVelocity),
		Wheel.bUseGeometryCompensation,
		CosAlpha,
		IgnoredStiffness,
		CompensatedDamping
	);
	return FMath::IsFinite(CompensatedDamping) ? FMath::Max(CompensatedDamping, 0.0f) : 0.0f;
}

/** 预载长度等效支撑力：基础补偿刚度 × 曲线倍率 × PreloadLengthM；0 时返回 0。 */
inline float ComputeSuspensionPreloadLengthForce(
	const FCirrovaWheelRuntime& Wheel,
	const float Compression,
	const float CosAlpha
)
{
	if (!FMath::IsFinite(Wheel.SuspensionPreloadLengthM) || Wheel.SuspensionPreloadLengthM <= 0.0f)
	{
		return 0.0f;
	}
	const float Stiffness = EvaluateCompensatedSuspensionBaseStiffness(Wheel, Compression, CosAlpha);
	const float Force = Stiffness * Wheel.SuspensionPreloadLengthM;
	return FMath::IsFinite(Force) ? FMath::Max(Force, 0.0f) : 0.0f;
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
	int32 ConfigIndex = INDEX_NONE;
	TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> Executor;
	// 编译计划解析出的模式与类别掩码；未声明显式模式时均为 0。
	uint32 ResolvedModeId = 0;
	uint32 ResolvedClassMask = 0;
	// 按声明顺序保存的旋转端口绑定；槽位即模块端口声明索引。
	TArray<FCirrovaBoundModulePort> ShaftBindings;
	// 全部命名输出/输入标量端口绑定；按端口声明顺序。
	TArray<FCirrovaBoundModulePort> TriggerBindings;
	TArray<FCirrovaModuleOutputSchema> OutputSchemas;
	// 配置稳定标识与类型（输出快照用）。
	int64 StableId = 0;
	FName TypeId = NAME_None;
	/** 模块在底盘本地空间的安装变换；执行器上下文以模块安装点为原点。 */
	FTransform ModuleLocalTransform = FTransform::Identity;
};

/** 每个修订对应一个编译计划。发布后 GT 只读修订、绑定与端口，不访问仿真器或执行器状态。 */
struct FCirrovaModulePlan
{
	FCirrovaModulePlan() = default;
	FCirrovaModulePlan(const FCirrovaModulePlan&) = delete;
	FCirrovaModulePlan& operator=(const FCirrovaModulePlan&) = delete;

	TUniquePtr<CirrovaSimulation::FSimulator> Simulator;
	uint64 Revision = 0;
	TArray<FCirrovaBoundEffector> Effectors;
	TArray<CirrovaSimulation::FPortId> TriggerSourcePorts;
	// PT 只接收必要的数值采样描述；GT 计划保存在装配层按修订索引。
	TArray<FCirrovaPtSampleBinding> PtSampleBindings;
	uint64 LayoutId = 0;
	// 编译时宿主能力位，供 PT 模块上下文判断轴负载/采样能力。
	uint64 HostCapabilities = 0;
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
	TArray<FCirrovaModuleOutputValue> Outputs;
	bool bOutputsValid = true;
	FString DebugString;
};

/** 待恢复的单轮轮胎约束持久状态（按 Wheel StableId 关联）。 */
struct FCirrovaPendingTirePersistentState
{
	int32 StableId = -1;
	FCirrovaWheelFrictionPersistentSlot Slot;
};

/** 待应用约束持久状态：网络/快照解析结果，在约束槽位绑定后、求解前消费。 */
struct FCirrovaPendingConstraintState
{
	TArray<FCirrovaPendingTirePersistentState> TireStates;
	bool bHasStability = false;
	FCirrovaStabilityPersistentSlot StabilitySlot;
	bool bHasSolverRows = false;
	CirrovaSimulation::FCirrovaSolverPersistentState SolverState;

	void Reset()
	{
		TireStates.Reset();
		bHasStability = false;
		StabilitySlot = FCirrovaStabilityPersistentSlot();
		bHasSolverRows = false;
		SolverState = CirrovaSimulation::FCirrovaSolverPersistentState();
	}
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

	// 当前轮布局标识：由有序 (StableId, ConfigIndex) 计算，随计划构建固定。
	uint64 WheelLayoutId = 0;

	// 不可变解析设置（GT 构建后共享；PT 只读）。
	TSharedPtr<const FCirrovaResolvedVehicleSettings> ResolvedSettings;

	// 防倾杆：成对车轮索引与扭转刚度（N/m）。
	TArray<FCirrovaAntiRollBarRuntime> AntiRollBars;

	float ChassisMass = 0.0f;

	// 有效重力与世界 Up（每步由输入/覆盖与上一有效 Up 解析）。
	FVector EffectiveGravityMps2 = FVector(0.0f, 0.0f, -9.8f);
	FVector EffectiveWorldUp = FVector(0.0f, 0.0f, 1.0f);
	bool bGravityOverrideActive = false;
	FVector ActiveGravityOverrideMps2 = FVector(0.0f, 0.0f, -9.8f);
	FVector WorldGravityMps2 = FVector(0.0f, 0.0f, -9.8f);

	// 重演记录的重力状态（状态记录应用后优先）。
	bool bHasRecordedGravityState = false;
	bool bRecordedGravityOverride = false;
	FVector RecordedGravityOverrideMps2 = FVector(0.0f, 0.0f, -9.8f);
	FVector RecordedEffectiveWorldUp = FVector(0.0f, 0.0f, 1.0f);

	// 全局圆柱探针凸包参数。
	float CylinderConvexRadiusFraction = 0.1f;
	int32 CylinderConvexSides = 12;
	/** 圆柱探针降级为双球近似的累计次数。 */
	int32 CylinderProbeFallbackCount = 0;
	/** 是否存在因 FixedBodyPoint 被禁用原生悬挂约束的车轮。 */
	bool bNativeSuspensionDisabledByForcePoint = false;

	// 稳定性约束槽位。
	bool bUseStabilityConstraint = false;
	int32 StabilityConstraintIndex = INDEX_NONE;

	// 摩擦合成/轮胎策略/两体/休眠/隐式求解/换挡门控状态。
	CirrovaEngine::ECirrovaFrictionCombine FrictionCombineMode = CirrovaEngine::ECirrovaFrictionCombine::TireTimesGroundRoot;
	TSharedPtr<const CirrovaEngine::ICirrovaFrictionCombinePolicy> FrictionCombinePolicy;
	TSharedPtr<const CirrovaEngine::ICirrovaTireMaxImpulsePolicy> TireMaxImpulsePolicy;
	int32 TirePolicyRejectedCount = 0;
	bool bUseTwoBodyTireConstraint = true;
	bool bUseSleepGating = true;
	float SleepWheelOmegaThresholdRadPerSec = 0.174532925f;
	bool bUseImplicitIslandSolve = true;
	float LastShiftGateEngineRPM = 0.0f;
	bool bHasLastShiftGateEngineRPM = false;

	// 接触 LOD 调度与计数（默认间隔 1/1 每步完整探测）。
	int32 ActiveProbeInterval = 1;
	int32 InactiveProbeInterval = 1;
	int32 PredictionMaxAgeSteps = 0;
	int32 ProbeStepCounter = 0;
	bool bProbeActive = true;
	bool bHasProbeSchedulerState = false;
	bool bPreviousProbeActive = true;
	int32 PreviousActiveProbeInterval = 1;
	int32 PreviousInactiveProbeInterval = 1;
	int32 FullProbeCount = 0;
	int32 PredictionCount = 0;
	int32 SkippedNoContactCount = 0;
	int32 PredictionInvalidatedCount = 0;

	// 履带载具运行态。
	bool bTrackedVehicle = false;
	bool bEnablePivotTurnSteer = false;
	float TrackPivotSpeedThresholdMps = 1.0f;
	float TrackPivotRatio = -1.0f;
	float TrackLeftRatio = 1.0f;
	float TrackRightRatio = 1.0f;
	bool bHasTrackRatios = false;
	float TrackedEngineOmega = 0.0f;
	float TrackedEngineRPM = 0.0f;
	TArray<FCirrovaTrackRuntime> Tracks;
	CirrovaSimulation::FPortId TrackPairLeftRatioPort;
	CirrovaSimulation::FPortId TrackPairRightRatioPort;

	// 阶段钩子：每物理步一致的步号与逐钩子命令缓冲。
	int32 VehicleId = INDEX_NONE;
	uint64 HookStepIndex = 0;
	TArray<FCirrovaCommandBuffer> HookCommandBuffers;
	/** 逐钩子轴扭矩命令缓冲与只读轴端口稳定键表。 */
	TArray<FCirrovaVehicleStepHookShaftCommands> HookShaftCommandBuffers;
	TArray<FCirrovaVehicleStepHookShaftPort> HookShaftPorts;

	// 摩托车倾角辅助运行态（bEnabled=false 时均保持默认/复位）。
	CirrovaEngine::FCirrovaLeanAssistSettings LeanAssistSettings;
	FVector LeanTargetWorld = FVector(0.0f, 0.0f, 1.0f);
	float LeanIntegralRadS = 0.0f;
	FVector AppliedImpulseNmS = FVector::ZeroVector;
	float LeanAssistTorqueNm = 0.0f;
	float LeanTargetAngleDeg = 0.0f;
	float LeanCurrentAngleDeg = 0.0f;
	/** 线性冲量补偿（N·s）与是否成功施加。 */
	FVector LeanAssistLinearImpulseNs = FVector::ZeroVector;
	bool bLeanAssistLinearCompensated = false;
	bool bLeanActive = false;
	bool bLeanSteeringLimited = false;
	bool bLeanControllerEnabled = false;
	bool bLeanIntegralDecayedThisStep = false;
	/** 物理步复用的倾角样本与轴距计算暂存，避免每步堆分配。 */
	std::vector<CirrovaEngine::FCirrovaLeanWheelSample> LeanSampleScratch;
	std::vector<float> LeanMountForwardScratch;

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
	TArray<CirrovaSimulation::FPortId> SteeringSignalPorts;

	// 参考转向角（rad；容器约定正值为右转），受转向速率限制。
	float SteeringAngleRad = 0.0f;

	// 转向速率限制。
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

	// 逐轮转向节制动信号端口；信号经此直写，不再经过制动分发器。
	TArray<CirrovaSimulation::FPortId> BrakeSignalPorts;

	// ABS 逐轮调制（[0,1]，1 为全压）；物理线程读写，游戏线程只读遥测。
	TArray<float> ABSModulation;

	// 逐轮是否连接驱动链（决定 TCS 滑移监控范围）。
	TArray<bool> DrivenWheels;

	// TCS 油门倍率（[0,1]）；驱动轮滑移超限时泄压。
	float TCSModulation = 1.0f;

	// 是否启用 ABS 与 TCS。
	bool bEnableABS = false;
	bool bEnableTCS = false;

	CirrovaSimulation::FPortId ThrottleSignalPort;
	CirrovaSimulation::FPortId GearSignalPort;
	// 主仪表轴端口：单源自动解析，多源必须显式声明主源，禁止取第一个匹配项。
	CirrovaSimulation::FPortId EngineShaftPort;
	CirrovaSimulation::FPortId ClutchEngagePort;
	// 全部动力源及其端口；ThrottleSignalPorts 向所有动力源油门口写输入。
	TArray<FCirrovaPowerSourceRuntime> PowerSources;
	TArray<CirrovaSimulation::FPortId> ThrottleSignalPorts;
	// 逐动力源独立油门路由开关；输入契约为全局通道时为 false，统一走全局油门路径。
	bool bPerPowerSourceThrottle = false;
	// 每步缓存的各动力源油门（与 PowerSources 同序；由异步输入发布并清理）。
	TArray<float> PowerSourceThrottleValues;
	// 无变速箱时由容器单元直接响应油门，不叠加传动模型注入扭矩。
	bool bDrivetrainTorqueInjectionEnabled = true;
	// 每步/每子步宿主实际施加到各效应器轴的非零负载标记（与 Graph->Effectors 同序）。
	TArray<uint8> EffectorShaftLoadApplied;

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
	ECirrovaSteeringGeometryType SteeringType = ECirrovaSteeringGeometryType::Ackermann;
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
	float AutoHandbrakeVelocityThresholdMps = 0.0f;
	bool bAutoHandbrakeActive = false;
	float DefaultSurfaceFriction = 1.0f;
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
	float LastEngineRPM = 0.0f;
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

	// 约束/1D 行持久状态待恢复槽与诊断计数。
	FCirrovaPendingConstraintState PendingConstraintState;
	int32 PersistentStateRestoredCount = 0;
	int32 PersistentStateRejectedCount = 0;

#pragma endregion
};

/** 游戏线程写入、物理线程消费的单载具输入。 */
struct FCirrovaVehicleAsyncInput
{
	int32 VehicleId = INDEX_NONE;
	FCirrovaVehicleRuntime* Runtime = nullptr;
	IPhysicsProxyBase* Proxy = nullptr;
	// 游戏线程收集的宽相候选，物理线程只做窄相查询。
	TArray<FCirrovaPhysicsObjectRef> BlockingObjects;
	// 不可作为原生悬挂约束支持地面的候选（如 Cluster Union 子件子物理对象）。
	TArray<FCirrovaPhysicsObjectRef> UnsupportedGroundObjects;
	// 计划与电平作为同一个快照发布，电平按该计划的 TriggerSourcePorts 排列。
	TSharedPtr<FCirrovaModulePlan, ESPMode::ThreadSafe> ModulePlan;
	TArray<float> TriggerLevels;
	float Throttle = 0.0f;
	// 各动力源独立油门（与 Runtime.PowerSources 对齐；为空时回退全局 Throttle）。
	TArray<float> PowerSourceThrottles;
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
	// 重力覆盖（解析后的最终值由组件发布；PT 不读 UObject）。
	bool bHasGravityOverride = false;
	FVector GravityOverrideMps2 = FVector(0.0f, 0.0f, -9.8f);
	// 履带左右比输入。
	float LeftTrackRatio = 1.0f;
	float RightTrackRatio = 1.0f;
	bool bHasTrackRatios = false;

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

	// 轮基世界方向（只追加）。
	FVector WheelUpWorld = FVector(0.0f, 0.0f, 1.0f);
	FVector WheelForwardWorld = FVector(1.0f, 0.0f, 0.0f);
	FVector WheelSpinAxisWorld = FVector(0.0f, 1.0f, 0.0f);

	// 自定义轮胎最大冲量策略是否生效。
	bool bTirePolicyApplied = false;

	// 本步接触是否来自 LOD 预测（只追加）。
	bool bPredictedContact = false;

	// -4 圆柱探针本步是否使用双球近似降级路径。
	bool bCylinderProbeApproximate = false;

	// 运行态有效质量与基础刚度/阻尼（只追加）。
	float EffectiveMassKg = 1.0f;
	float SpringStiffnessNPerM = 0.0f;
	float SpringDampingNsPerM = 0.0f;

	// 支撑力实际世界作用点（cm，只追加）。
	FVector SuspensionForcePointWorld = FVector::ZeroVector;
	bool bNativeSuspensionDisabledByForcePoint = false;
	bool bTwoBodyTireConstraintActive = false;
	bool bSpringMassFromParticle = false;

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

	// 轮身份与自由长度（只追加）：供只读角色观测绑定额定布局。
	int32 StableId = -1;
	float RestLength = 0.0f;

#pragma endregion
};

/** 单条履带输出快照。 */
struct FCirrovaTrackOutput
{
	int32 StableId = -1;
	int32 Side = 0;
	float Omega = 0.0f;
	float SurfaceSpeedMps = 0.0f;
	float BrakeTorqueCapacity = 0.0f;
	float BrakeSignal = 0.0f;
	int32 GroundedWheelCount = 0;
	int32 WheelCount = 0;
	float RatioInput = 1.0f;
};

/** 单载具输出快照，游戏线程只读。 */
struct FCirrovaVehicleOutput
{
	int32 VehicleId = INDEX_NONE;
	uint64 ModuleRevision = 0;
	uint64 WheelLayoutId = 0;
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

	// 有效重力/世界 Up（只追加）。
	FVector EffectiveGravityMps2 = FVector(0.0f, 0.0f, -9.8f);
	FVector EffectiveWorldUp = FVector(0.0f, 0.0f, 1.0f);

	// 稳定性约束诊断（只追加）。
	bool bStabilityConstraintActive = false;
	bool bPitchRollLimitActive = false;
	float PitchRollLimitError = 0.0f;
	float StabilityImpulse = 0.0f;

	// 轮胎策略诊断。
	int32 TirePolicyRejectedCount = 0;

	// 变速箱阶段/门控诊断（只追加）。
	int32 ShiftPhase = 0;
	float ClutchReleaseTimer = 0.0f;
	float LatencyTimer = 0.0f;
	float WheelSpeedAtClutchRPM = 0.0f;
	bool bShiftBlockedBySlip = false;

	// 接触 LOD 计数诊断（只追加）。
	int32 FullProbeCount = 0;
	int32 PredictionCount = 0;
	int32 SkippedNoContactCount = 0;
	int32 PredictionInvalidatedCount = 0;

	// 圆柱探针降级计数与原生悬挂禁用标志（只追加）。
	int32 CylinderProbeFallbackCount = 0;
	bool bCylinderProbeApproximate = false;
	bool bNativeSuspensionDisabledByForcePoint = false;
	bool bUseImplicitIslandSolve = false;
	int32 StepHookCount = 0;

	// 履带输出（只追加）。
	bool bTrackedVehicle = false;
	TArray<FCirrovaTrackOutput> Tracks;

	// 倾角辅助输出（只追加）。
	bool bLeanAssistEnabled = false;
	bool bLeanAssistActive = false;
	float LeanTargetAngleDeg = 0.0f;
	float LeanCurrentAngleDeg = 0.0f;
	float LeanAssistTorqueNm = 0.0f;
	bool bLeanSteeringLimited = false;
	float LeanIntegralRadS = 0.0f;
	FVector LeanTargetWorld = FVector(0.0f, 0.0f, 1.0f);
	FVector LeanAssistLinearImpulseNs = FVector::ZeroVector;
	bool bLeanAssistLinearCompensated = false;

	// 输出帧采样阶段与有效性；步骤覆盖区间由 InternalTime/StepDeltaSeconds 表达。
	ECirrovaSamplePhase SamplingPhase = ECirrovaSamplePhase::PostSolveResult;
	bool bValid = true;

	// 拓扑观测样本（按声明顺序，按稳定键读取）；定长内联缓冲避免逐物理步堆分配。
	static constexpr int32 MaxObservationSamples = 64;
	FCirrovaObservationSample ObservationSamples[MaxObservationSamples];
	int32 ObservationCount = 0;

	// 模块输出（按模块配置/效应器顺序）。
	TArray<FCirrovaModuleOutput> ModuleOutputs;

	// 持久状态恢复诊断（只追加）。
	int32 PersistentStateRestoredCount = 0;
	int32 PersistentStateRejectedCount = 0;

#pragma endregion
};
