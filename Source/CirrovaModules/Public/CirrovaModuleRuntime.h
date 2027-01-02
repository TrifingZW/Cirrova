#pragma once

#include "CoreMinimal.h"
#include "CirrovaCommandBuffer.h"
#include "CirrovaOutputContract.h"

/** 宿主能力位：模块只声明所需能力，由宿主统一提供。 */
namespace CirrovaHostCapability
{
	inline constexpr uint64 None = 0;
	inline constexpr uint64 EffectorForce = 1ULL << 0;
	inline constexpr uint64 EffectorImpulse = 1ULL << 1;
	inline constexpr uint64 NativeSuspension = 1ULL << 2;
	inline constexpr uint64 TireConstraint = 1ULL << 3;
	inline constexpr uint64 NativeConstraint = 1ULL << 4;
	inline constexpr uint64 ContactQuery = 1ULL << 5;
	inline constexpr uint64 Drivetrain1D = 1ULL << 6;
	inline constexpr uint64 Default = EffectorForce | NativeSuspension | TireConstraint | ContactQuery
		| Drivetrain1D;
	inline constexpr uint64 All = EffectorForce | EffectorImpulse | NativeSuspension | TireConstraint
		| NativeConstraint | ContactQuery | Drivetrain1D;
}

/** 模块命名标量输入样本。 */
struct FCirrovaModulePortSample
{
	FName Name;
	float Value = 0.0f;
	bool bValid = false;
};

/** 逐物理子步采样上下文：宿主在每个求解子步完成后、按该子步真实步后轴速/载荷接纳状态回调。 */
struct FCirrovaModuleSubstepContext
{
	float DeltaTime = 0.0f;
	int32 ModuleIndex = INDEX_NONE;
	FName ShaftPortName;
	int32 ShaftSlot = INDEX_NONE;
	bool bShaftConnected = false;
	float ShaftOmegaRad = 0.0f;
	/** 本子步宿主确实向该模块已连接轴施加了非零负载命令。 */
	bool bLoadApplied = false;
	/** 宿主报告具备轴负载提交能力。 */
	bool bHostCapable = false;
};

/** 模块命名旋转轴样本；Slot 为模块端口声明顺序中的旋转端口槽位。 */
struct FCirrovaModuleShaftSample
{
	FName Name;
	int32 Slot = INDEX_NONE;
	float OmegaRad = 0.0f;
	bool bConnected = false;
};

/** 物理线程可访问的模块上下文；不包含 UObject 或世界查询接口。 */
struct FCirrovaModuleContext
{
	float DeltaTime = 0.0f;
	int32 ModuleIndex = INDEX_NONE;
	int32 VehicleId = INDEX_NONE;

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

	// 宿主能力位（与 CirrovaHostCapability 一致）；模块据此判断负载/采样能力是否可用。
	uint64 HostCapabilities = 0;
	// 编译计划解析出的执行模式；未声明显式模式时为 0。
	uint32 ResolvedModeId = 0;
	// 命名端口样本：标量输入与旋转轴（按模块声明名与槽位）。
	TArray<FCirrovaModulePortSample> SignalInputs;
	TArray<FCirrovaModuleShaftSample> Shafts;

	const FCirrovaModuleShaftSample* FindShaft(const int32 Slot) const
	{
		for (const FCirrovaModuleShaftSample& Sample : Shafts)
		{
			if (Sample.Slot == Slot) { return &Sample; }
		}
		return nullptr;
	}

	const FCirrovaModulePortSample* FindSignalInput(const FName Name) const
	{
		for (const FCirrovaModulePortSample& Sample : SignalInputs)
		{
			if (Sample.Name == Name) { return &Sample; }
		}
		return nullptr;
	}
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
struct FCirrovaModuleAnimationState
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
 * 执行器在物理线程运行，只写命令缓冲，不访问 UObject、UWorld 或蓝图，也不直接修改 Chaos 粒子。
 */
class FCirrovaModuleExecutor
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

	/** 声明本执行器公开的数值输出：键、单位、采样阶段与有效性。 */
	virtual void GetOutputDeclarations(TArray<FCirrovaModuleOutputSchema>& Out) const
	{
		(void)Out;
	}

	/** 写入本步数值输出；调用方按 GetOutputDeclarations 的键解析。 */
	virtual void GetOutputValues(TArray<FCirrovaModuleOutputValue>& Out) const
	{
		(void)Out;
	}

	/**
	 * 求解后输出采样：Context 中的轴样本为本步真实步后角速度。
	 * 模块可在此更新步后状态（如连续累计角度）并按 schema 阶段输出；默认回退 GetOutputValues。
	 */
	virtual void SamplePostSolveOutputs(
		FCirrovaModuleContext& Context,
		TArray<FCirrovaModuleOutputValue>& Out
	)
	{
		(void)Context;
		GetOutputValues(Out);
	}

	/**
	 * 逐物理子步回调：在每次求解子步完成后调用，Context 给出该子步真实步后轴速与负载是否已施加。
	 * 用于按实际有效转动量累计区间产出；每个子步只调用一次。
	 */
	virtual void OnPhysicsSubstep(const FCirrovaModuleSubstepContext& Context)
	{
		(void)Context;
	}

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
