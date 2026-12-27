#pragma once

#include "CoreMinimal.h"
#include "CirrovaEngineCurve.h"
#include "CirrovaEngineFriction.h"
#include "CirrovaEngineMotorcycle.h"
#include "CirrovaEngineSpring.h"
#include "CirrovaVehicleConfig.h"
#include "CirrovaVehicleStepHook.h"

class UCirrovaVehicleComponent;

/** 设置记录头部（与正文分离，供快速版本/兼容校验）。 */
struct FCirrovaSettingsRecordHeader
{
	/** 魔数 'FCIR'（小端字节序为 0x46 0x43 0x49 0x52）。 */
	uint32 Magic = 0x52494346u;
	/** 记录格式版本；当前仅支持 7。 */
	uint16 SchemaVersion = 7;
	/** 解析时使用的 SimulationVersion（1 或 2）。 */
	uint16 SimulationVersion = 1;
	/** 后续载荷字节数。 */
	uint32 PayloadBytes = 0;
	/** 字段布局哈希（固定 schema/字段集，不随内容变化）。 */
	uint64 LayoutHash = 0;
	/** 载荷内容哈希（FNV-1a 64 over 规范化载荷字节）。 */
	uint64 ContentHash = 0;
};

/** 逐轮解析后的不可变设置（纯 POD，不依赖 UObject/世界）。 */
struct FCirrovaResolvedWheelSettings
{
	/** 活跃轮序索引（0 起，与 WheelConfigs 启用顺序对应）。 */
	int32 Index = INDEX_NONE;
	/** 对应 WheelConfigs 的配置索引。 */
	int32 ConfigIndex = INDEX_NONE;
	/** 稳定标识（未显式配置时为 ConfigIndex）。 */
	int32 StableId = -1;
	/** 是否启用（来自组件 WheelEnabled，缺省启用）。 */
	bool bEnabled = true;
	/** 解析后的弹簧设置（三模式字段）。 */
	CirrovaEngine::FCirrovaSpringSettings SpringSettings;
	/** 配置中的几何补偿三态原值（用于校验枚举合法性）。 */
	ECirrovaInheritBool GeometryCompensationSetting = ECirrovaInheritBool::Inherit;
	/** 是否启用悬挂几何夹角补偿（版本 2 默认开启）。 */
	bool bUseGeometryCompensation = false;
	/** 悬挂预载长度（m，≥0）。 */
	float SuspensionPreloadLengthM = 0.0f;
	/** 现有悬挂力预载（N，≥0）。 */
	float SuspensionPreloadN = 0.0f;
	/** 有效质量估算（kg；无有效底盘质量时取 1 kg 占位）。 */
	float EffectiveMassKg = 1.0f;
	/** 换算后的基础刚度（N/m，不含曲线/渐进限位/预载）。 */
	float BaseStiffnessNPerM = 0.0f;
	/** 换算后的基础阻尼（N·s/m）。 */
	float BaseDampingNsPerM = 0.0f;
	/** 压缩阻尼镜像（N·s/m）。 */
	float CompressionDampingNsPerM = 0.0f;
	/** 回弹阻尼镜像（N·s/m）。 */
	float ReboundDampingNsPerM = 0.0f;
	/** 渐进限位刚度（N/m）。 */
	float BumpStopStiffnessNPerM = 0.0f;
	/** 渐进限位起始压缩量（m）。 */
	float BumpStopStartM = 0.0f;
	/** 车轮角阻尼（N·m·s/rad）；本轮仅保存/校验/记录。 */
	float WheelAngularDamping = 0.0f;
	/** 悬挂自由长度（m）。 */
	float RestLengthM = 0.0f;
	/** 悬挂行程下限（m）。 */
	float MinLengthM = 0.0f;
	/** 悬挂行程上限（m）。 */
	float MaxLengthM = 0.0f;
	/** 悬挂渐进刚度曲线（压缩量 m → 刚度倍率）。 */
	CirrovaEngine::FCirrovaCurve1D SuspensionCurve;
	/** 纵向/侧向 μ 曲线（X=绝对值，Y=μ）。 */
	CirrovaEngine::FCirrovaCurve1D LongitudinalFrictionCurve;
	CirrovaEngine::FCirrovaCurve1D LateralFrictionCurve;
	/** 显式车轮基向量（底盘本地）。 */
	bool bOverrideWheelBasis = false;
	FVector WheelUpLocal = FVector(0.0f, 0.0f, 1.0f);
	FVector WheelForwardLocal = FVector(1.0f, 0.0f, 0.0f);
	FVector SteeringAxisLocal = FVector(0.0f, 0.0f, 1.0f);
	/** 探针模式继承原值与解析结果。 */
	ECirrovaInheritBool ProbeModeInherit = ECirrovaInheritBool::Inherit;
	ECirrovaWheelProbeMode ProbeModeOverride = ECirrovaWheelProbeMode::Ray;
	ECirrovaWheelProbeMode EffectiveProbeMode = ECirrovaWheelProbeMode::Cylinder;
	/** 逐轮坡角（deg 与余弦）。 */
	float MaxSlopeAngleOverrideDeg = 0.0f;
	float MaxSlopeAngleDeg = 80.0f;
	float MaxSlopeCos = 0.173648f;
	/** 接触 LOD 逐轮探测间隔覆盖（-1 继承，>=0 覆盖）。 */
	int32 ProbeIntervalOverride = -1;
	/** 悬挂支撑力施加点模式与底盘本地固定点（cm）。 */
	ECirrovaSuspensionForcePointMode SuspensionForcePointMode = ECirrovaSuspensionForcePointMode::WheelCenter;
	FVector SuspensionForcePointLocalCm = FVector::ZeroVector;
};

/** 逐轴解析后的不可变设置。 */
struct FCirrovaResolvedAxleSettings
{
	int32 Index = INDEX_NONE;
	int32 StableId = -1;
	TArray<int32> WheelIndices;
	bool bDriven = false;
	bool bUseDifferential = true;
	float DifferentialMaxTorque = 100.0f;
	float AxleInertia = 0.5f;
	float TorqueWeight = 1.0f;
	ECirrovaLsdMode LsdMode = ECirrovaLsdMode::FrictionCapacity;
	float LimitedSlipRatio = 1.4f;
	float LeftRightSplit = 0.5f;
};

/** 整车载具解析后的不可变设置（纯 POD，共享给 PT 只读）。 */
struct FCirrovaResolvedVehicleSettings
{
	/** 记录格式版本（当前 7）。 */
	uint16 SchemaVersion = 7;
	/** 解析使用的 SimulationVersion（1 或 2）。 */
	int32 SimulationVersion = 1;
	/** 底盘质量（kg；组件无根物理体时为 0）。 */
	float ChassisMassKg = 0.0f;
	/** 逐轮设置（按 WheelConfigs 顺序）。 */
	TArray<FCirrovaResolvedWheelSettings> Wheels;
	/** 发动机全油门扭矩曲线（RPM → 比例）。 */
	CirrovaEngine::FCirrovaCurve1D EngineTorqueCurve;
	/** 发动机制动曲线（RPM → N·m）。 */
	CirrovaEngine::FCirrovaCurve1D EngineBrakingCurve;
	/** 车速转向曲线（km/h → 倍率）。 */
	CirrovaEngine::FCirrovaCurve1D SpeedSteeringCurve;
	/** 固定布局哈希。 */
	uint64 LayoutHash = 0;
	/** 规范化内容哈希。 */
	uint64 ContentHash = 0;
	/** 规范 JSON 字符串（确定性键顺序；可由 Encode 重新生成）。 */
	FString CanonicalJson;
	/** 组件重力覆盖配置。 */
	bool bOverrideGravity = false;
	FVector GravityOverrideMps2 = FVector(0.0f, 0.0f, -9.8f);
	/** 全局探针参数。 */
	float MaxSlopeAngleDeg = 80.0f;
	float CylinderConvexRadiusFraction = 0.1f;
	int32 CylinderConvexSides = 12;
	/** 解析轴列表。 */
	TArray<FCirrovaResolvedAxleSettings> Axles;
	/** 摩擦合成/轮胎策略/两体/休眠/隐式求解/传动阶段配置。 */
	ECirrovaFrictionCombinePolicy FrictionCombinePolicy = ECirrovaFrictionCombinePolicy::LegacySqrt;
	bool bUseTwoBodyTireConstraint = false;
	bool bUseSleepGating = false;
	float SleepWheelOmegaThresholdRadPerSec = 0.174532925f;
	bool bUseImplicitIslandSolve = false;
	float ClutchReleaseTime = 0.0f;
	float ShiftLatencyTime = 0.0f;
	bool bUseShiftGates = false;
	float ShiftUpSlipGateThreshold = 0.1f;
	float EngineAngularDamping = 0.0f;
	/** 接触 LOD 调度参数（默认 1/1 保持每步完整探测）。 */
	int32 ActiveProbeInterval = 1;
	int32 InactiveProbeInterval = 1;
	int32 PredictionMaxAgeSteps = 0;
	/** 摩托车倾角辅助配置镜像（bEnabled=false 默认零影响）。 */
	FCirrovaLeanAssistConfig LeanAssist;
	/** 履带载具配置镜像。 */
	bool bTrackedVehicle = false;
	bool bEnablePivotTurnSteer = false;
	float TrackPivotSpeedThresholdMps = 1.0f;
	float TrackPivotRatio = -1.0f;
	TArray<FCirrovaTrackConfig> Tracks;
	/** 不可变共享策略对象（不序列化；仅构建期从组件发布）。 */
	TSharedPtr<const CirrovaEngine::ICirrovaFrictionCombinePolicy> FrictionCombinePolicyObject;
	TSharedPtr<const CirrovaEngine::ICirrovaTireMaxImpulsePolicy> TireMaxImpulsePolicyObject;
	/** 阶段钩子按注册顺序冻结（不序列化；空列表零开销）。 */
	TArray<TSharedPtr<ICirrovaVehicleStepHook>> StepHooks;
};

/** 将组件倾角辅助配置转换为纯模型设置（字段一一对应）。 */
inline CirrovaEngine::FCirrovaLeanAssistSettings CirrovaLeanAssistToEngineSettings(
	const FCirrovaLeanAssistConfig& Config
)
{
	CirrovaEngine::FCirrovaLeanAssistSettings Settings;
	Settings.bEnabled = Config.bEnabled;
	Settings.bEnableLeanController = Config.bEnableLeanController;
	Settings.MaxLeanAngleDeg = Config.MaxLeanAngleDeg;
	Settings.LeanSpringConstant = Config.LeanSpringConstant;
	Settings.LeanSpringDamping = Config.LeanSpringDamping;
	Settings.LeanSpringIntegrationCoefficient = Config.LeanSpringIntegrationCoefficient;
	Settings.LeanSpringIntegrationCoefficientDecay = Config.LeanSpringIntegrationCoefficientDecay;
	Settings.LeanSmoothingFactor = Config.LeanSmoothingFactor;
	Settings.LeanSmoothingTimeConstant = Config.LeanSmoothingTimeConstant;
	Settings.bEnableLeanSteeringLimit = Config.bEnableLeanSteeringLimit;
	Settings.LeanSteeringLimitSafety = Config.LeanSteeringLimitSafety;
	Settings.MaxLeanAssistTorqueNm = Config.MaxLeanAssistTorqueNm;
	Settings.LeanWheelBaseOverrideCm = Config.LeanWheelBaseOverrideCm;
	return Settings;
}

/** 按配置/版本解析载具设置；不依赖世界/物理步，不修改组件。 */
FCirrovaResolvedVehicleSettings BuildResolvedVehicleSettings(const UCirrovaVehicleComponent& Vehicle);

/** 在解析设置中按配置索引查找逐轮设置；未找到返回 nullptr。 */
const FCirrovaResolvedWheelSettings* FindResolvedWheelSettingsByConfigIndex(
	const FCirrovaResolvedVehicleSettings& Settings,
	int32 ConfigIndex
);

/** 聚合校验解析设置全部错误（字段路径 + 原因），失败返回 false 并写入换行分隔错误串。 */
bool ValidateResolvedSettings(const FCirrovaResolvedVehicleSettings& Settings, FString& OutError);

/** 计算固定布局哈希（仅依赖 schema/字段集，不随配置内容变化）。 */
uint64 ComputeSettingsLayoutHash();

/** 编码版本化设置记录：输出二进制、规范 JSON 与内容哈希；非法设置失败。 */
bool EncodeSettingsRecord(
	const FCirrovaResolvedVehicleSettings& Settings,
	TArray<uint8>& OutBinary,
	FString& OutJson,
	uint64& OutHash,
	FString& OutError
);

/** 解码版本化设置记录：严格校验魔数/版本/长度/字段/有限值/哈希；输出规范 JSON 与内容哈希。 */
bool DecodeSettingsRecord(
	const TArray<uint8>& InBinary,
	FCirrovaResolvedVehicleSettings& OutSettings,
	FString& OutJson,
	uint64& OutHash,
	FString& OutError
);

/** 编码规范 JSON（确定性键顺序）。 */
bool EncodeSettingsJson(const FCirrovaResolvedVehicleSettings& Settings, FString& OutJson, FString& OutError);

/** 解码规范 JSON（严格字段/版本/范围校验）。 */
bool DecodeSettingsJson(const FString& Json, FCirrovaResolvedVehicleSettings& OutSettings, FString& OutError);
