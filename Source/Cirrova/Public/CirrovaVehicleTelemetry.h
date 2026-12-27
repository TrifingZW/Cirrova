#pragma once

#include "CoreMinimal.h"
#include "CirrovaVehicleTelemetry.generated.h"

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

#pragma endregion

	/** 重置为无效遥测。 */
	void ResetInvalid()
	{
		*this = FCirrovaVehicleTelemetry();
	}
};
