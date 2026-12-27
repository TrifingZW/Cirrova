#pragma once

#include "CoreMinimal.h"
#include "Containers/Array.h"
#include "Containers/ArrayView.h"
#include "Containers/Set.h"
#include "Chaos/ConstraintHandle.h"
#include "Chaos/PBDConstraintContainer.h"
#include "Chaos/Evolution/IndexedConstraintContainer.h"
#include "Chaos/Evolution/SolverConstraintContainer.h"
#include "Chaos/Evolution/SolverBodyContainer.h"
#include "Chaos/ParticleHandle.h"

class FCirrovaVehicleStabilityConstraints;

/**
 * 单载具俯仰/侧倾稳定性约束的求解输入。
 *
 * 坐标系与单位沿用 Chaos：长度 cm、质量 kg、时间 s。本约束只处理角自由度：
 * 角度为 rad，方向余弦无量纲，角速度为 rad/s，世界空间逆惯量为 1/(kg·cm²)，
 * 累计角冲量为 kg·cm²/s。WorldUp 与 VehicleUp 均为单位向量；VehicleUp 位于
 * 车体局部坐标系，求解时通过求解体当前校正旋转（FSolverBody::CorrectedActorQ）
 * 变换到世界坐标，不使用未校正的旧姿态。
 *
 * 约束目标：dot(vehicleUpWorld, WorldUp) >= MaxPitchRollCos；仅当实际余弦
 * 小于 MaxPitchRollCos 时约束行激活。
 */
struct FCirrovaVehicleStabilitySettings
{
	// 是否启用该槽位；禁用时槽位退出约束图并清零帧输出。
	bool bEnabled = false;

	// 有效世界 Up（世界坐标单位向量，默认世界 +Z）。非有限或退化时求解回退 +Z。
	Chaos::FVec3 WorldUp{0.0f, 0.0f, 1.0f};

	// 车体局部 Up 轴（底盘/粒子局部坐标单位向量，默认局部 +Z）。非有限或退化时求解回退局部 +Z。
	Chaos::FVec3 VehicleUp{0.0f, 0.0f, 1.0f};

	// 允许的最大倾斜角余弦（无量纲）；小于 -1 或非有限表示关闭，大于 1 求解时按 1 处理。
	float MaxPitchRollCos = -1.0f;
};

/** 单载具稳定性约束的帧输出（按物理帧累计；读取后可调用 ConsumeFrameResults/ResetFrameOutput 清零）。 */
struct FCirrovaVehicleStabilityResults
{
	// 本帧最近一次测量的车体 Up 与有效世界 Up 夹角余弦（无量纲，[-1, 1]）。
	float CosPitchRoll = 1.0f;

	// 本帧是否至少一次触发限位（实际余弦 < MaxPitchRollCos）。
	bool bLimitActive = false;

	// 本帧累计施加的角冲量（kg·cm²/s，沿约束轴正向，单边 >= 0）。
	float AccumulatedImpulse = 0.0f;

	// 本帧约束是否在有效求解体上完成求解评估（启用且粒子/求解体有效）。
	bool bSolved = false;
};

/** 稳定性槽持久状态标志（FCirrovaStabilityPersistentSlot::Flags）。 */
enum class ECirrovaStabilityPersistentFlags : int32
{
	None = 0,
	FrameLimitActive = 1 << 0,
	FrameSolved = 1 << 1,
	SubstepLimitActive = 1 << 2,
	SubstepSolved = 1 << 3,
	ValidMask = 0xF,
};

/** 单个稳定性约束槽的持久状态（粗 POD，可序列化）；按 OwnerId 匹配。 */
struct FCirrovaStabilityPersistentSlot
{
	int32 OwnerId = INDEX_NONE;

	// 本求解子步累计角冲量（kg·cm²/s，[0, FLT_MAX)）。
	float AccumulatedImpulse = 0.0f;

	// 帧输出缓存（CosPitchRoll/bLimitActive/AccumulatedImpulse/bSolved）。
	float FrameCosPitchRoll = 1.0f;
	float FrameAccumulatedImpulse = 0.0f;

	// 子步暂存（Scatter 前有效）。
	float SubstepCosPitchRoll = 1.0f;
	int32 Flags = 0;
};

/** 稳定性约束容器持久状态（Version=1；Slots 按活动槽位索引升序输出）。 */
struct FCirrovaStabilityPersistentState
{
	static constexpr int32 CurrentVersion = 1;
	static constexpr int32 MaxPersistentSlots = 1024;

	int32 Version = CurrentVersion;
	TArray<FCirrovaStabilityPersistentSlot> Slots;
};

/** 稳定性约束句柄：索引容器句柄，虚表及类型链与轮胎约束句柄同模式。 */
class FCirrovaVehicleStabilityConstraintHandle final
	: public Chaos::TIndexedContainerConstraintHandle<FCirrovaVehicleStabilityConstraints>
{
public:
	using Base = Chaos::TIndexedContainerConstraintHandle<FCirrovaVehicleStabilityConstraints>;
	using Base::Base;

	static const Chaos::FConstraintHandleTypeID& StaticType();

	virtual Chaos::TVec2<Chaos::FGeometryParticleHandle*> GetConstrainedParticles() const override final;

protected:
	using Base::ConstraintIndex;
	using Base::ConcreteContainer;
};

/**
 * 俯仰/侧倾稳定性约束容器：每个载具一个槽位，约束底盘粒子相对有效世界 Up 的最大倾角。
 *
 * 速度阶段在车体局部 Up 被变换到世界坐标后，沿
 * axis = normalize(cross(vehicleUpWorld, WorldUp)) 施加单边角速度约束：
 * 绕 +axis 的正角速度使车体 Up 向世界 Up 靠近（cosθ 增大），因此只允许
 * ω·axis >= 0，约束冲量累计值定义在 [0, FLT_MAX) 且沿 +axis 施加。
 * 位置阶段对仍然超限的小角度误差做 Baumgarte/迭代分配式旋转修正，使用
 * ApplyRotationCorrectionDelta 避免注入额外角速度。求解体指针只在当前物理步
 * 有效，在 PrepareTick/UnprepareTick/ScatterOutput 清理。
 *
 * 与轮胎容器相同，直接继承 FPBDConstraintContainer 而不使用索引容器模板，
 * 避免模板内联构造函数把中间基类虚表实例化到本模块而链接到未导出槽位。
 */
class FCirrovaVehicleStabilityConstraints final : public Chaos::FPBDConstraintContainer
{
public:
	using Base = Chaos::FPBDConstraintContainer;
	using FConstraintContainerHandle = FCirrovaVehicleStabilityConstraintHandle;
	using FConstraintHandleAllocator = Chaos::TConstraintHandleAllocator<FCirrovaVehicleStabilityConstraints>;

	CIRROVA_API FCirrovaVehicleStabilityConstraints();
	CIRROVA_API virtual ~FCirrovaVehicleStabilityConstraints() override;

	/** 记录孤岛管理器；容器销毁/脱离求解器时用于摘除残留图边。 */
	void SetIslandManager(Chaos::Private::FPBDIslandManager* InIslandManager);

	/** 为载具分配或复用一条约束槽位，返回容器索引；每个载具应持有一个索引。 */
	CIRROVA_API int32 AcquireConstraint(Chaos::FGeometryParticleHandle* Particle, int32 OwnerId);

	/** 索引是否仍绑定到指定载具。 */
	bool IsBoundToOwner(int32 ConstraintIndex, int32 OwnerId) const;

	/** 索引是否仍绑定到指定粒子（粒子身份变化时需重绑）。 */
	bool IsBoundToParticle(int32 ConstraintIndex, const Chaos::FGeometryParticleHandle* Particle) const;

	/** 解除粒子关联并禁用槽位；图边在下一次建图时移除。 */
	CIRROVA_API void ReleaseConstraint(int32 ConstraintIndex);

	/** 帧边界：标记仍在场的载具，随后释放未出现载具的槽位。 */
	void BeginFrame();
	void MarkOwnerActive(int32 OwnerId);
	void EndFrame();

	/**
	 * 在求解器停止步进后摘除全部图边并放弃粒子关联。
	 * 此后容器不再被求解器使用，可在任意时机销毁。
	 */
	void DetachFromSolver();

	/** 写入求解输入；启用状态变化时重建图边，禁用时清零帧输出。 */
	CIRROVA_API void SetSettings(int32 ConstraintIndex, const FCirrovaVehicleStabilitySettings& Settings);

	/**
	 * 捕获所有活动（bBound）稳定性槽的持久状态。
	 * 按容器槽位索引升序写入，不改变约束生命周期与求解设置。
	 */
	CIRROVA_API void CapturePersistentState(FCirrovaStabilityPersistentState& OutState) const;

	/**
	 * 按 OwnerId 确定性匹配活动槽位并恢复持久状态。
	 * 拒绝版本不符、数量超限、非有限值、负累计冲量、越界余弦、非法标志、重复 OwnerId
	 * 或无法匹配的槽位；校验全部通过后才写入，失败不留下部分修改。
	 */
	CIRROVA_API bool RestorePersistentState(const FCirrovaStabilityPersistentState& InState);

	/** 读取当前帧输出（不清零）。 */
	CIRROVA_API FCirrovaVehicleStabilityResults GetResults(int32 ConstraintIndex) const;

	/** 取出并清零当前帧输出（等同于 GetResults 后 ResetFrameOutput）。 */
	FCirrovaVehicleStabilityResults ConsumeFrameResults(int32 ConstraintIndex);

	/** 清零指定槽位的帧输出与子步暂存；不改变设置与绑定。 */
	void ResetFrameOutput(int32 ConstraintIndex);

	/** 索引关联的约束粒子（第二元素恒为空：约束相对固定世界 Up，不需要地面求解体）。 */
	Chaos::TVec2<Chaos::FGeometryParticleHandle*> GetConstrainedParticles(int32 ConstraintIndex) const;

	TArray<FConstraintContainerHandle*>& GetConstraintHandles() { return Handles; }
	const TArray<FConstraintContainerHandle*>& GetConstraintHandles() const { return Handles; }

	int32 NumConstraints() const { return Slots.Num(); }

	// 仍绑定粒子的约束槽位数量。
	int32 NumActiveConstraints() const;

	// FPBDConstraintContainer 接口。
	virtual int32 GetNumConstraints() const override final { return NumConstraints(); }
	virtual void ResetConstraints() override final;
	virtual void PrepareTick() override final;
	virtual void UnprepareTick() override final;
	virtual void DisconnectConstraints(const TSet<Chaos::FGeometryParticleHandle*>& RemovedParticles) override final;
	virtual void OnDisableParticle(Chaos::FGeometryParticleHandle* DisabledParticle) override final;
	virtual void OnEnableParticle(Chaos::FGeometryParticleHandle* EnabledParticle) override final;
	virtual void AddConstraintsToGraph(Chaos::Private::FPBDIslandManager& IslandManager) override final;

	// 无向图演化与主场景求解器工厂。
	virtual TUniquePtr<Chaos::FConstraintContainerSolver> CreateSceneSolver(const int32 Priority) override final
	{
		return MakeUnique<Chaos::TSimpleConstraintContainerSolver<FCirrovaVehicleStabilityConstraints>>(
			*this,
			Priority
		);
	}
	virtual TUniquePtr<Chaos::FConstraintContainerSolver> CreateGroupSolver(const int32 Priority) override final
	{
		return MakeUnique<Chaos::TIndexedConstraintContainerSolver<FCirrovaVehicleStabilityConstraints>>(
			*this,
			Priority
		);
	}

	/** Chaos 索引约束句柄的 SetEnabled 会回调此入口，用于粒子禁用/启用等引擎门控。 */
	void SetConstraintEnabled(int32 ConstraintIndex, bool bEnabled);
	bool IsConstraintEnabled(int32 ConstraintIndex) const;

	// 图求解器回调（按约束索引列表）。
	void AddBodies(const TArrayView<int32>& ConstraintIndices, Chaos::FSolverBodyContainer& SolverBodyContainer);
	void GatherInput(const TArrayView<int32>& ConstraintIndices, const Chaos::FReal Dt);
	void ScatterOutput(const TArrayView<int32>& ConstraintIndices, const Chaos::FReal Dt);
	void ApplyPositionConstraints(
		const TArrayView<int32>& ConstraintIndices,
		const Chaos::FReal Dt,
		const int32 Iteration,
		const int32 NumIterations
	);
	void ApplyVelocityConstraints(
		const TArrayView<int32>& ConstraintIndices,
		const Chaos::FReal Dt,
		const int32 Iteration,
		const int32 NumIterations
	);
	void ApplyProjectionConstraints(
		const TArrayView<int32>&,
		const Chaos::FReal,
		const int32,
		const int32
	) {}

	// 无向图演化（RBAN）使用的整体求解接口。
	void AddBodies(Chaos::FSolverBodyContainer& SolverBodyContainer);
	void GatherInput(const Chaos::FReal Dt);
	void ScatterOutput(const Chaos::FReal Dt);
	void ApplyPositionConstraints(const Chaos::FReal Dt, const int32 Iteration, const int32 NumIterations);
	void ApplyVelocityConstraints(const Chaos::FReal Dt, const int32 Iteration, const int32 NumIterations);
	void ApplyProjectionConstraints(const Chaos::FReal, const int32, const int32) {}

private:
	struct FSlot
	{
		FCirrovaVehicleStabilitySettings Settings;
		FCirrovaVehicleStabilityResults FrameResults;
		Chaos::FGeometryParticleHandle* Particle = nullptr;
		Chaos::FSolverBody* SolverBody = nullptr;

		// 请求启用来自 SetSettings；此门控来自句柄 SetEnabled 与粒子禁用/启用事件，
		// 二者分离使粒子事件不会覆盖调用方的关闭意图。
		bool bHandleEnabled = true;
		bool bParticleEnabled = false;

		// 本求解子步累计角冲量（kg·cm²/s）：跨速度迭代保留，GatherInput 重置。
		float AccumulatedImpulse = 0.0f;

		// 本求解子步输出暂存，ScatterOutput 合入 FrameResults。
		float SubstepCosPitchRoll = 1.0f;
		bool bSubstepLimitActive = false;
		bool bSubstepSolved = false;

		int32 OwnerId = INDEX_NONE;
		int32 LastSeenFrame = -1;
		bool bBound = false;

		// 粒子或启用状态变更后须重建图边。
		bool bGraphDirty = false;
	};

	void ResetFrameOutput(FSlot& Slot);
	void ApplyVelocitySingle(int32 ConstraintIndex);
	void ApplyPositionSingle(int32 ConstraintIndex, int32 NumIterations);
	void AddBody(int32 ConstraintIndex, Chaos::FSolverBodyContainer& SolverBodyContainer);
	void GatherSingle(int32 ConstraintIndex);
	void ScatterSingle(int32 ConstraintIndex);

	TArray<FSlot> Slots;
	TArray<FConstraintContainerHandle*> Handles;
	FConstraintHandleAllocator HandleAllocator;

	Chaos::Private::FPBDIslandManager* IslandManager = nullptr;
	int32 FrameCounter = 0;
};
