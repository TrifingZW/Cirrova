#pragma once

#include "CoreMinimal.h"
#include "CirrovaVehicleTelemetry.generated.h"

/** 单条履带遥测。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaTrackTelemetry
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "履带稳定标识"))
	int32 StableId = -1;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "履带侧别"))
	int32 Side = 0;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "履带角速度 (rad/s)"))
	float Omega = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "履带表面速度 (m/s)"))
	float SurfaceSpeedMps = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "履带制动容量 (N·m)"))
	float BrakeTorqueCapacity = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "履带制动信号"))
	float BrakeSignal = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "履带接地轮数"))
	int32 GroundedWheelCount = 0;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "履带轮数"))
	int32 WheelCount = 0;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "履带比输入"))
	float RatioInput = 1.0f;
};

/**
 * Cirrova 载具遥测快照。
 *
 * 由载具组件在游戏线程构建，供 HUD、视图、声音与调试读取。
 * bValid 为 false 表示当前没有可用的载具数据，其余字段保持默认值。
 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaVehicleTelemetry
{
	GENERATED_BODY()

#pragma region 状态

	// 是否存在已注册/运行中的载具数据。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "有效")
	)
	bool bValid = false;

#pragma endregion

#pragma region 车速与挡位

	// 底盘线速度大小（km/h）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "车速 (km/h)")
	)
	float SpeedKmh = 0.0f;

	// 底盘线速度大小（mph）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "车速 (mph)")
	)
	float SpeedMph = 0.0f;

	// 当前挡位：0 空挡，负值倒挡，正值前进挡。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "挡位")
	)
	int32 Gear = 0;

	// 是否处于倒挡。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "倒车")
	)
	bool bReversing = false;

#pragma endregion

#pragma region 动力总成

	// 原动机转速（RPM）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "引擎转速 (RPM)")
	)
	float EngineRPM = 0.0f;

	// 原动机最大转速（RPM）；无法解析时为 0。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "引擎最大转速 (RPM)")
	)
	float EngineMaxRPM = 0.0f;

	// 原动机转速归一化值 [0, 1]。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "引擎转速比")
	)
	float EngineRPMRatio = 0.0f;

	// 原动机净扭矩（N·m；负值为制动）。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "引擎扭矩 (N·m)")
	)
	float EngineTorque = 0.0f;

	// 离合器接合量 [0, 1]；未启用离合时为 1。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "离合器接合量")
	)
	float ClutchEngagement = 1.0f;

	// 全局 TCS 调制 [0, 1]。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "TCS 调制")
	)
	float TCSModulation = 1.0f;

#pragma endregion

#pragma region 车轮与底盘

	// 当前车轮数量。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "车轮数量")
	)
	int32 WheelCount = 0;

	// 是否由本地玩家控制。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "本地控制")
	)
	bool bLocallyControlled = false;

	// 当前打滑车轮数量。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "打滑车轮数")
	)
	int32 SlippingWheelCount = 0;

	// 是否存在打滑车轮。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "车轮打滑")
	)
	bool bWheelSlip = false;

	// 已应用的模块/拓扑修订号。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "模块修订号")
	)
	int64 CurrentModuleRevision = 0;

	// 是否有任一车轮接地。
	UPROPERTY(
		BlueprintReadOnly,
		Category = "Cirrova载具遥测",
		meta = (DisplayName = "接地")
	)
	bool bGrounded = false;

	// 有效重力（m/s²）与世界 Up。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "有效重力 (m/s²)"))
	FVector EffectiveGravityMps2 = FVector(0.0f, 0.0f, -9.8f);
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "有效世界 Up"))
	FVector EffectiveWorldUp = FVector(0.0f, 0.0f, 1.0f);

	// 稳定性约束诊断。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "稳定性约束启用"))
	bool bStabilityConstraintActive = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "俯仰/侧倾限位触发"))
	bool bPitchRollLimitActive = false;

	// 变速箱阶段/升挡门控/轮胎策略诊断。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "换挡阶段"))
	int32 ShiftPhase = 0;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "离合释放计时"))
	float ClutchReleaseTimer = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "换挡延迟计时"))
	float LatencyTimer = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "离合端轮速折算转速"))
	float WheelSpeedAtClutchRPM = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "升挡被滑移门控阻断"))
	bool bShiftBlockedBySlip = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "轮胎策略拒绝次数"))
	int32 TirePolicyRejectedCount = 0;

	// 接触 LOD 诊断计数。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "完整探测次数"))
	int32 FullProbeCount = 0;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "接触预测次数"))
	int32 PredictionCount = 0;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "无接触跳过次数"))
	int32 SkippedNoContactCount = 0;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "预测失效次数"))
	int32 PredictionInvalidatedCount = 0;

	// 履带载具标志与左右履带角速度（只追加）。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "履带载具"))
	bool bTrackedVehicle = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "左履带角速度 (rad/s)"))
	float LeftTrackOmega = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "右履带角速度 (rad/s)"))
	float RightTrackOmega = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "履带列表"))
	TArray<FCirrovaTrackTelemetry> Tracks;

	// 倾角辅助遥测。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "倾角辅助启用"))
	bool bLeanAssistEnabled = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "倾角辅助活跃"))
	bool bLeanAssistActive = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "目标倾角 (deg)"))
	float LeanTargetAngleDeg = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "当前倾角 (deg)"))
	float LeanCurrentAngleDeg = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "倾角辅助力矩 (N·m)"))
	float LeanAssistTorqueNm = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "倾角限转向生效"))
	bool bLeanSteeringLimited = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "倾角积分项"))
	float LeanIntegralRadS = 0.0f;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "目标倾角世界方向"))
	FVector LeanTargetWorld = FVector(0.0f, 0.0f, 1.0f);
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "倾角线性冲量补偿 (N·s)"))
	FVector LeanAssistLinearImpulseNs = FVector(0.0f, 0.0f, 0.0f);
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "倾角线性补偿生效"))
	bool bLeanAssistLinearCompensated = false;

	// 圆柱探针降级计数与原生悬挂禁用标志。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "圆柱探针降级计数"))
	int32 CylinderProbeFallbackCount = 0;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "圆柱探针使用近似"))
	bool bCylinderProbeApproximate = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "固定点禁用原生悬挂"))
	bool bNativeSuspensionDisabledByForcePoint = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "隐式岛求解启用"))
	bool bUseImplicitIslandSolve = false;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "阶段钩子数量"))
	int32 StepHookCount = 0;

	// 约束/1D 行持久状态恢复诊断（只追加）。
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "持久状态恢复次数"))
	int32 PersistentStateRestoredCount = 0;
	UPROPERTY(BlueprintReadOnly, Category = "Cirrova载具遥测", meta = (DisplayName = "持久状态恢复失败次数"))
	int32 PersistentStateRejectedCount = 0;

#pragma endregion

	/** 重置为无效遥测。 */
	void ResetInvalid()
	{
		*this = FCirrovaVehicleTelemetry();
	}
};
