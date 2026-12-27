#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "CirrovaDiagnostics.generated.h"

/** Cirrova 运行时诊断：注册载具数量、轮胎约束槽与物理步耗时。 */
UCLASS()
class CIRROVA_API UCirrovaDiagnostics : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()

public:
#pragma region SPI

	// 当前已注册到调度器的载具数量。
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|诊断",
		meta = (WorldContext = "WorldContextObject", DisplayName = "获取注册载具数量")
	)
	static int32 GetRegisteredVehicleCount(const UObject* WorldContextObject);

	// 当前仍绑定粒子的轮胎约束数量。
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|诊断",
		meta = (WorldContext = "WorldContextObject", DisplayName = "获取活动轮胎约束数量")
	)
	static int32 GetActiveWheelConstraintCount(const UObject* WorldContextObject);

	// 当前仍绑定粒子的稳定性约束数量。
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|诊断",
		meta = (WorldContext = "WorldContextObject", DisplayName = "获取活动稳定性约束数量")
	)
	static int32 GetActiveStabilityConstraintCount(const UObject* WorldContextObject);

	// 跨载具累计完整接触探测次数。
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|诊断", meta = (WorldContext = "WorldContextObject", DisplayName = "获取完整探测总次数"))
	static int32 GetTotalFullProbeCount(const UObject* WorldContextObject);

	// 跨载具累计接触预测次数。
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|诊断", meta = (WorldContext = "WorldContextObject", DisplayName = "获取接触预测总次数"))
	static int32 GetTotalPredictionCount(const UObject* WorldContextObject);

	// 跨载具累计无接触跳过次数。
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|诊断", meta = (WorldContext = "WorldContextObject", DisplayName = "获取无接触跳过总次数"))
	static int32 GetTotalSkippedNoContactCount(const UObject* WorldContextObject);

	// 跨载具累计预测失效次数。
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|诊断", meta = (WorldContext = "WorldContextObject", DisplayName = "获取预测失效总次数"))
	static int32 GetTotalPredictionInvalidatedCount(const UObject* WorldContextObject);

	// 跨载具累计圆柱探针降级近似次数。
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|诊断", meta = (WorldContext = "WorldContextObject", DisplayName = "获取圆柱探针降级总次数"))
	static int32 GetTotalCylinderProbeFallbackCount(const UObject* WorldContextObject);

	// 跨载具累计轮胎策略拒绝次数。
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|诊断", meta = (WorldContext = "WorldContextObject", DisplayName = "获取轮胎策略拒绝总次数"))
	static int32 GetTotalTirePolicyRejectedCount(const UObject* WorldContextObject);

	// 最近一次物理步的墙钟耗时（ms）。
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|诊断",
		meta = (WorldContext = "WorldContextObject", DisplayName = "获取最近物理步耗时 (ms)")
	)
	static float GetLastPhysicsStepMs(const UObject* WorldContextObject);

	// 自世界启动以来的物理步平均墙钟耗时（ms）。
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|诊断",
		meta = (WorldContext = "WorldContextObject", DisplayName = "获取平均物理步耗时 (ms)")
	)
	static float GetAveragePhysicsStepMs(const UObject* WorldContextObject);

	// 自世界启动以来的物理步峰值墙钟耗时（ms）。
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具组件|诊断",
		meta = (WorldContext = "WorldContextObject", DisplayName = "获取峰值物理步耗时 (ms)")
	)
	static float GetPeakPhysicsStepMs(const UObject* WorldContextObject);

	// 最近一次物理步的 Presimulate 阶段耗时（ms）。
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|诊断", meta = (WorldContext = "WorldContextObject", DisplayName = "获取 Presimulate 耗时 (ms)"))
	static float GetLastPreSimulateMs(const UObject* WorldContextObject);

	// 最近一次物理步的 PostSolve 阶段耗时（ms）。
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|诊断", meta = (WorldContext = "WorldContextObject", DisplayName = "获取 PostSolve 耗时 (ms)"))
	static float GetLastPostSolveMs(const UObject* WorldContextObject);

	// 累计重演帧数（仅 GT 计数）。
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|诊断", meta = (WorldContext = "WorldContextObject", DisplayName = "获取重演帧数"))
	static int64 GetResimulatedFrameCount(const UObject* WorldContextObject);

	// 累计网络序列化错误数（仅 GT 计数）。
	UFUNCTION(BlueprintPure, Category = "Cirrova载具组件|诊断", meta = (WorldContext = "WorldContextObject", DisplayName = "获取网络序列化错误数"))
	static int64 GetNetworkSerializationErrorCount(const UObject* WorldContextObject);

#pragma endregion
};
