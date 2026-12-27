#pragma once

#include "CoreMinimal.h"
#include "CirrovaVehicleRuntime.h"
#include "CirrovaPhysicsAdapter.h"
#include "Subsystems/WorldSubsystem.h"
#include "CirrovaSchedulerSubsystem.generated.h"

class FCirrovaAsyncCallback;
class FCirrovaWheelFrictionConstraints;
class FCirrovaVehicleStabilityConstraints;
class UCirrovaVehicleComponent;

/** 世界级调度器：注册 Chaos 异步物理回调，编组载具输入与输出。 */
UCLASS(NotBlueprintable, BlueprintType)
class CIRROVA_API UCirrovaSchedulerSubsystem : public UWorldSubsystem
{
	GENERATED_BODY()

	struct FRegisteredVehicle
	{
		TWeakObjectPtr<UCirrovaVehicleComponent> Component;
		TUniquePtr<FCirrovaVehicleRuntime> Runtime;
		int32 Id = INDEX_NONE;

		// 最近两次原始输出，用于 GT 插值与事件边沿聚合。
		FCirrovaVehicleOutput LatestOutput;
		FCirrovaVehicleOutput PreviousOutput;
		float LatestOutputTime = 0.0f;
		float PreviousOutputTime = 0.0f;
		bool bHasLatestOutput = false;
		bool bHasPreviousOutput = false;
		int32 LastBridgeSerializationRejected = 0;
		int32 LastBridgeApplyFailed = 0;
	};

	// 已注册载具（仅游戏线程访问）。
	TArray<FRegisteredVehicle> Vehicles;

	// 已注销载具的运行态，待物理步进结束后释放仿真器。
	TArray<TUniquePtr<FCirrovaVehicleRuntime>> PendingRelease;

	// 注册在 Chaos Solver 上的异步回调。
	FCirrovaAsyncCallback* AsyncCallback = nullptr;

	// 每个物理场景共享一份轮胎摩擦约束容器；随场景存活，子系统销毁时移交延迟回收。
	TUniquePtr<FCirrovaWheelFrictionConstraints> WheelConstraints;

	// 每个物理场景共享一份俯仰/侧倾稳定性约束容器。
	TUniquePtr<FCirrovaVehicleStabilityConstraints> StabilityConstraints;

	FCirrovaPhysSceneRef PhysicsScene;

	FDelegateHandle OnPhysScenePreTickHandle;
	FDelegateHandle OnPhysScenePostTickHandle;

	int32 NextVehicleId = 0;

	// 性能基线：上次输出物理统计的墙钟时间。
	double PhysicsStatsLastLogSeconds = 0.0;

	// 物理步耗时（ms）：最近、峰值与累计平均。
	float LastStepWallMs = 0.0f;
	float PeakStepWallMs = 0.0f;
	float LastPreSimulateMs = 0.0f;
	float LastPostSolveMs = 0.0f;
	double StepWallMsSum = 0.0;
	int64 StepWallMsSamples = 0;
	int64 ResimulatedFrameCount = 0;
	int64 NetworkSerializationErrorCount = 0;
	bool bShowDebugBound = false;

public:
#pragma region Subsystem Interface

	virtual ~UCirrovaSchedulerSubsystem() override;
	virtual void PostInitialize() override;
	virtual void Deinitialize() override;

#pragma endregion

#pragma region API

	// 只读预检：判断注销该组件的既有注册后能否成功注册；不移动运行态或修改注册表。
	bool CanRegisterVehicle(
		const UCirrovaVehicleComponent* Component,
		const FCirrovaVehicleRuntime* Runtime
	) const;

	// 注册载具运行态；成功返回 true。运行态所有权转移给调度器。
	bool RegisterVehicle(
		UCirrovaVehicleComponent* Component,
		TUniquePtr<FCirrovaVehicleRuntime> Runtime
	);

	// 注销载具；运行态延迟到物理步进结束后释放。
	void UnregisterVehicle(const UCirrovaVehicleComponent* Component);

	// 已注册载具数量（仅游戏线程）。
	int32 GetRegisteredVehicleCount() const { return Vehicles.Num(); }

	// 仍绑定粒子的轮胎约束数量（仅游戏线程）。
	int32 GetActiveWheelConstraintCount() const;

	// 仍绑定粒子的稳定性约束数量（仅游戏线程）。
	int32 GetActiveStabilityConstraintCount() const;

	// 只读诊断汇总：跨已注册载具最近输出求和。
	int32 GetTotalFullProbeCount() const;
	int32 GetTotalPredictionCount() const;
	int32 GetTotalSkippedNoContactCount() const;
	int32 GetTotalPredictionInvalidatedCount() const;
	int32 GetTotalCylinderProbeFallbackCount() const;
	int32 GetTotalTirePolicyRejectedCount() const;

	// 物理步墙钟耗时统计（ms，仅游戏线程）。
	float GetLastPhysicsStepMs() const { return LastStepWallMs; }
	float GetAveragePhysicsStepMs() const;
	float GetPeakPhysicsStepMs() const { return PeakStepWallMs; }
	float GetLastPreSimulateMs() const { return LastPreSimulateMs; }
	float GetLastPostSolveMs() const { return LastPostSolveMs; }
	int64 GetResimulatedFrameCount() const { return ResimulatedFrameCount; }
	int64 GetNetworkSerializationErrorCount() const { return NetworkSerializationErrorCount; }
	void AddResimulatedFrameCount(const int64 Count = 1) { ResimulatedFrameCount += Count; }
	void AddNetworkSerializationErrors(const int64 Count = 1) { NetworkSerializationErrorCount += Count; }

#pragma endregion

private:
#pragma region Callback

	void OnPhysScenePreTick(float DeltaTime);
	void OnPhysScenePostTick();
	void OnShowDebugInfo(class AHUD* HUD, class UCanvas* Canvas, const class FDebugDisplayInfo& DisplayInfo, float& YL, float& YPos);

#pragma endregion

#pragma region Internal Function

	void BindEvent();
	void UnbindEvent();

	// 将已注销载具的运行态销毁入队到求解器；求解器不可用时在游戏线程释放。
	void ReleasePendingRuntimes();

	// 在游戏线程释放载具的全部原生悬挂约束；幂等。
	void ReleaseSuspensionConstraints(FCirrovaVehicleRuntime& Runtime);

	// 注册条件校验；bAllowRegisteredComponent 为真时允许同一组件的既有注册被替换。
	bool CanRegisterVehicleInternal(
		const UCirrovaVehicleComponent* Component,
		const FCirrovaVehicleRuntime* Runtime,
		bool bAllowRegisteredComponent
	) const;

	UCirrovaVehicleComponent* FindComponent(int32 Id) const;
	FRegisteredVehicle* FindEntry(int32 Id);

#pragma endregion
};
