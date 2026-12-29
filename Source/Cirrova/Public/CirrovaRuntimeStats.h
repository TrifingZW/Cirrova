#pragma once

#include "CoreMinimal.h"

/** 单个 GT 阶段的墙钟耗时统计（ms）；只读诊断，不参与物理求解或序列化。 */
struct FCirrovaStageTimingStat
{
	int32 SampleCount = 0;
	double TotalMs = 0.0;
	double PeakMs = 0.0;
	double LastMs = 0.0;

	void AddMilliseconds(const double Ms)
	{
		if (!FMath::IsFinite(Ms) || Ms < 0.0) { return; }
		++SampleCount;
		TotalMs += Ms;
		LastMs = Ms;
		PeakMs = FMath::Max(PeakMs, Ms);
	}

	double GetAverageMs() const
	{
		return SampleCount > 0 ? TotalMs / static_cast<double>(SampleCount) : 0.0;
	}

	void Reset()
	{
		SampleCount = 0;
		TotalMs = 0.0;
		PeakMs = 0.0;
		LastMs = 0.0;
	}
};

/**
 * 单载具 GT 运行期只读统计快照。
 *
 * 覆盖 GT 阶段耗时、队列峰值、GT 热点容器重分配计数、每车网络字节与修订滞留。
 * 所有字段由游戏线程写入/读取；网络字节与 PT 命令统计通过桥上的原子计数汇总。
 * 这是诊断测量值，不改变求解顺序、序列化格式或网络协议。
 */
struct FCirrovaVehicleRuntimeStats
{
	// GT 阶段耗时（ms）。
	FCirrovaStageTimingStat ProcessPlanEvents;
	FCirrovaStageTimingStat ProcessOutputEvents;
	FCirrovaStageTimingStat DispatchGameplayBehaviors;
	FCirrovaStageTimingStat DispatchSubscriptions;
	FCirrovaStageTimingStat DispatchEvaluate;
	FCirrovaStageTimingStat DispatchTimers;
	FCirrovaStageTimingStat DispatchEvents;
	FCirrovaStageTimingStat DispatchControl;
	FCirrovaStageTimingStat DispatchActions;
	FCirrovaStageTimingStat UpdateVisualAnimations;
	FCirrovaStageTimingStat UpdatePresentationBindings;
	FCirrovaStageTimingStat UpdatePerformanceMeasure;

	// 调度命中计数：无行为/停用时 Dispatch 在计时与索引前提前返回，这些计数保持不变。
	int32 DispatchRunCount = 0;
	int32 SortedActiveBuildCount = 0;
	int32 SubscriptionIndexRebuildCount = 0;

	// 队列当前长度与峰值（待处理玩法事件、待处理动作/项目调用、延迟换图/销毁请求、PT 模块命令）。
	int32 CurrentPendingGameplayEvents = 0;
	int32 PeakPendingGameplayEvents = 0;
	int32 CurrentPendingGameplayActions = 0;
	int32 PeakPendingGameplayActions = 0;
	int32 CurrentPendingDeferredRequests = 0;
	int32 PeakPendingDeferredRequests = 0;
	int32 LastModuleCommandCount = 0;
	int32 PeakModuleCommandCount = 0;
	int64 ModuleCommandSamples = 0;

	// GT 热点容器重分配计数：每步比较复用容器容量是否变化，统计容量发生变化的容器个数。
	int32 LastGtStepContainerReallocs = 0;
	int32 PeakGtStepContainerReallocs = 0;
	int64 TotalGtContainerReallocs = 0;
	int32 GtAllocSamples = 0;

	// 每车网络负载字节累计（仅在真实 NetSerialize 保存路径使用，不改变字节或格式）。
	uint64 NetworkInputFullBytes = 0;
	uint64 NetworkInputDeltaBytes = 0;
	uint64 NetworkStateFullBytes = 0;
	uint64 NetworkStateDeltaBytes = 0;

	// 修订滞留/过期统计。
	int64 AppliedModuleRevision = 0;
	int64 ConfirmedModuleRevision = 0;
	int32 RetainedRevisionLayouts = 0;
	int32 StaleOutputFrameCount = 0;

	void Reset()
	{
		ProcessPlanEvents.Reset();
		ProcessOutputEvents.Reset();
		DispatchGameplayBehaviors.Reset();
		DispatchSubscriptions.Reset();
		DispatchEvaluate.Reset();
		DispatchTimers.Reset();
		DispatchEvents.Reset();
		DispatchControl.Reset();
		DispatchActions.Reset();
		UpdateVisualAnimations.Reset();
		UpdatePresentationBindings.Reset();
		UpdatePerformanceMeasure.Reset();
		DispatchRunCount = 0;
		SortedActiveBuildCount = 0;
		SubscriptionIndexRebuildCount = 0;
		CurrentPendingGameplayEvents = 0;
		PeakPendingGameplayEvents = 0;
		CurrentPendingGameplayActions = 0;
		PeakPendingGameplayActions = 0;
		CurrentPendingDeferredRequests = 0;
		PeakPendingDeferredRequests = 0;
		LastModuleCommandCount = 0;
		PeakModuleCommandCount = 0;
		ModuleCommandSamples = 0;
		LastGtStepContainerReallocs = 0;
		PeakGtStepContainerReallocs = 0;
		TotalGtContainerReallocs = 0;
		GtAllocSamples = 0;
		NetworkInputFullBytes = 0;
		NetworkInputDeltaBytes = 0;
		NetworkStateFullBytes = 0;
		NetworkStateDeltaBytes = 0;
		AppliedModuleRevision = 0;
		ConfirmedModuleRevision = 0;
		RetainedRevisionLayouts = 0;
		StaleOutputFrameCount = 0;
	}
};
