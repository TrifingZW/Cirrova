#pragma once

#include "CoreMinimal.h"
#include "CirrovaCommandBuffer.h"

/** 物理线程可访问的模块上下文；不包含 UObject 或世界查询接口。 */
struct FCirrovaModuleContext
{
	float DeltaTime = 0.0f;
	int32 ModuleIndex = INDEX_NONE;
	int32 VehicleId = INDEX_NONE;
	bool bTriggered = false;
	// 编译计划解析出的执行模式；未声明显式模式时为 0。
	uint32 ResolvedModeId = 0;
	// 轴是否已接入动力拓扑，以及上一步轴角速度（供 PreSolve 预测）。
	bool bShaftConnected = false;
	float ShaftOmegaRad = 0.0f;
	FTransform ChassisToWorld = FTransform::Identity;
	FVector CenterOfMassWorld = FVector::ZeroVector;
	FVector LinearVelocityCm = FVector::ZeroVector;
	FVector AngularVelocityRad = FVector::ZeroVector;
};

/**
 * 运行态模块执行器。
 *
 * 作者对象/数据资产负责参数与编辑器；执行器在物理线程运行，只写命令缓冲，
 * 不访问 UObject、UWorld 或蓝图，也不直接修改 Chaos 粒子。
 */
class CIRROVAMODULES_API FCirrovaModuleExecutor
{
public:
	virtual ~FCirrovaModuleExecutor() = default;

	/** 预求解阶段：读取状态并提交本步命令。 */
	virtual void PreSolve(
		const FCirrovaModuleContext& Context,
		FCirrovaCommandBuffer& Commands
	) = 0;

	/** 后求解阶段：默认无行为。 */
	virtual void PostSolve(
		const FCirrovaModuleContext& Context,
		FCirrovaCommandBuffer& Commands
	)
	{
	}

	/** 重置运行态，用于热插拔或复用。 */
	virtual void Reset() {}

	/** 调试/遥测用短字符串。 */
	virtual FString GetDebugString() const { return FString(); }
};
