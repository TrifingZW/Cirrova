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
	// 模拟触发电平 [0,1]；旧语义 bTriggered = TriggerLevel > 0.5 由宿主维护。
	float TriggerLevel = 0.0f;

	// 驾驶控制输入：Throttle/Brake/Handbrake/Clutch/Boost 为 [0,1]，Pitch/Roll/Yaw 为 [-1,1]。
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
	int32 CurrentGear = 0;
	float EngineRPM = 0.0f;
	float VehicleSpeedMps = 0.0f;
	bool bReverseRequest = false;
	bool bEngineEnabled = true;
	// 换挡与回空脉冲：仅首个消费步有效。
	bool bChangeUpPressed = false;
	bool bChangeDownPressed = false;
	bool bNeutralReset = false;

	// 编译计划解析出的执行模式；未声明显式模式时为 0。
	uint32 ResolvedModeId = 0;
	// 轴是否已接入动力拓扑，以及上一步轴角速度（供 PreSolve 预测）。
	bool bShaftConnected = false;
	float ShaftOmegaRad = 0.0f;
	FTransform ChassisToWorld = FTransform::Identity;
	FVector CenterOfMassWorld = FVector::ZeroVector;
	FVector LinearVelocityCm = FVector::ZeroVector;
	FVector AngularVelocityRad = FVector::ZeroVector;
	// 底盘本地速度（线性 cm/s，角速度 rad/s）。
	FVector LocalLinearVelocityCm = FVector::ZeroVector;
	FVector LocalAngularVelocityRad = FVector::ZeroVector;
	// 世界位置/海拔/空气密度（kg/m³）/重力（m/s²）。
	FVector WorldLocation = FVector::ZeroVector;
	float AltitudeM = 0.0f;
	float AirDensityKgM3 = 1.225f;
	FVector GravityMps2 = FVector(0.0f, 0.0f, -9.8f);
	// 重演标志：模块应保持确定性输出，禁止依赖 GT。
	bool bIsResimulating = false;
};

/** 模块动画状态输出：本地旋转/位移与可选标量（如偏转角）。 */
struct CIRROVAMODULES_API FCirrovaModuleAnimationState
{
	bool bRotate = false;
	FQuat LocalRotation = FQuat::Identity;
	bool bTranslate = false;
	FVector LocalTranslation = FVector::ZeroVector;
	float Scalar = 0.0f;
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

	/** 写入模块本步动画状态；供 GT 表现层插值。 */
	virtual void GetAnimationState(FCirrovaModuleAnimationState& Out) const {}

	/** 是否声明可跨网络持久化的模块运行态。 */
	virtual bool IsStatePersistent() const { return false; }

	/** 写入持久运行态到定长数组；返回写入字段数，非持久/无状态返回 0。 */
	virtual int32 SavePersistentState(float* OutValues, const int32 MaxValues) const
	{
		(void)OutValues;
		(void)MaxValues;
		return 0;
	}

	/** 从定长数组恢复持久运行态；成功返回 true。 */
	virtual bool LoadPersistentState(const float* Values, const int32 NumValues)
	{
		(void)Values;
		(void)NumValues;
		return false;
	}

	/** 调试/遥测用短字符串。 */
	virtual FString GetDebugString() const { return FString(); }
};
