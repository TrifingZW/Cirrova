#pragma once

#include "CoreMinimal.h"
#include "Containers/ArrayView.h"
#include "Containers/Set.h"
#include "Chaos/ConstraintHandle.h"
#include "Chaos/PBDConstraintContainer.h"
#include "Chaos/Evolution/IndexedConstraintContainer.h"
#include "Chaos/Evolution/SolverConstraintContainer.h"
#include "Chaos/Evolution/SolverBodyContainer.h"
#include "Chaos/ParticleHandle.h"

class FCirrovaWheelFrictionConstraints;

/**
 * 单轮轮胎摩擦约束的求解输入。
 *
 * 世界坐标系，长度与位置为厘米，力为 kg·cm/s²。纵向与侧向共用摩擦椭圆界：
 * 坐标块迭代先求解纵向，再按剩余半轴长度求解侧向；制动行在每轮末尾收尾。
 *
 * 两体与组扩展均通过新增字段启用：
 * - GroundParticle 为空时走旧单刚体路径，公式与浮点顺序保持不变；
 * - GroupKey < 0 时每槽位独立，走旧单轮路径；GroupKey >= 0 时同 OwnerId + GroupKey
 * 的槽位共享一个组参考角速度自由度（履带轮组），普通轮可保持 GroupKey = -1。
 */
struct FCirrovaWheelFrictionSettings
{
	// 接触点（世界坐标，cm）。
	Chaos::FVec3 ContactPoint{0.0f, 0.0f, 0.0f};

	// 轮胎合力作用点（世界坐标，cm）；bHasForceApplicationPoint 为 false 时使用 ContactPoint。
	Chaos::FVec3 ForceApplicationPoint{0.0f, 0.0f, 0.0f};
	bool bHasForceApplicationPoint = false;

	// 接触坐标系（世界单位向量）。
	Chaos::FVec3 LongitudinalAxis{1.0f, 0.0f, 0.0f};
	Chaos::FVec3 LateralAxis{0.0f, 1.0f, 0.0f};

	// 接触点静态/运动学地面速度（cm/s），不含动态地面刚体自身的平动与转动贡献。
	// 单刚体路径下兼容旧语义（可包含地面刚体接触点速度）；两体路径中动态地面刚体
	// 的速度由第二求解体（GroundParticle）自然进入相对速度，运行时通常将此字段设为 0
	// 或只保留运动学/静态分量。
	Chaos::FVec3 GroundVelocity{0.0f, 0.0f, 0.0f};

	// 可选第二粒子/动态地面刚体（每步由运行时写入，粒子在步内有效，不序列化）。
	// 为空、等于底盘粒子或粒子已禁用/失效时按单刚体（静态地面）处理。
	Chaos::FGeometryParticleHandle* GroundParticle = nullptr;

	// 本物理步开始时的轮端角速度（rad/s），来自容器上一步回读；
	// 约束在迭代内维护本地副本，制动与轮胎反作用实时更新它。
	// 组模式下该字段存放该轮自身的角速度；组参考初始化时取
	// GroupOmega = WheelAngularVelocity / GroupRatio（按槽位 Index 升序取首个有效值）。
	float WheelAngularVelocity = 0.0f;

	// 车轮半径（cm）与轮端等效转动惯量（kg·cm²）。
	// 纵向约束用 J_eff 把轮端自由度消元进有效质量：R²/J 与底盘接触点逆质量相加。
	// 组模式且 GroupInertiaKgCm2 > 0 时，轮端消元项使用 (R·GroupRatio)²/GroupInertia，
	// 本字段作为 GroupInertiaKgCm2 <= 0 时的组参考惯量回退来源。
	float WheelRadiusCm = 0.0f;
	float WheelInertiaKgCm2 = 0.0f;

	// 本步制动扭矩容量（N·m）：逐轮容量 × 调制后的制动信号；0 为无制动。
	// 制动作为轮端 DOF 的速度约束行进入求解器，锁止由容量对比涌现。
	// 组模式下仅 bGroupOwnsBrake 的 owner 槽位容量生效，作用于组参考自由度，
	// 其角冲量界为 BrakeTorqueCapacity × dt × 10⁴（kg·cm²/s）。
	float BrakeTorqueCapacity = 0.0f;

	// 纵向松弛后的轮面线速度目标（cm/s）。
	// 松弛语义与轮胎模型一致：过滤的是轮胎力建立目标，不是轮端 DOF 本身。
	float RelaxedWheelSurfaceSpeed = 0.0f;

	// 纵向摩擦椭圆长轴界（kg·cm/s²）。
	float LongitudinalForceLimit = 0.0f;

	// 侧向摩擦椭圆短轴界（kg·cm/s²）。
	float LateralForceLimit = 0.0f;

	// DOF 组键：-1 表示每槽位独立（旧单轮路径）；非负时同 OwnerId + GroupKey
	// 的槽位共享一个组参考自由度（履带共享轮端 DOF）。组状态按 (OwnerId, GroupKey)
	// 稳定映射，按槽位 Index 升序确定性处理。
	int32 GroupKey = -1;

	// 轮角速度 / 组参考角速度（普通轮为 1；履带轮为 r_driven / r_wheel）。
	// 非有限或 <= KINDA_SMALL_NUMBER 时清洗为 1。
	float GroupRatio = 1.0f;

	// 组参考自由度的等效转动惯量（kg·cm²）；<= 0 时回退使用槽位 WheelInertiaKgCm2。
	float GroupInertiaKgCm2 = 0.0f;

	// 该槽位是否在组参考自由度上执行制动行（容量取本槽位 BrakeTorqueCapacity）。
	// 同组只应有一个槽位为 true（若多个为 true 优先启用槽位中槽位 Index 最小者）；
	// 组制动角冲量优先分配给该 owner 槽位用于轮端输出/遥测，owner 本步不活跃时
	// 回退分配给 Index 最小的活跃组槽位。
	bool bGroupOwnsBrake = true;

	// 是否参与求解；离地或载荷为零时为 false。
	bool bEnabled = false;
};

/** 单轮轮胎摩擦约束的求解输出（当前物理帧累计）。 */
struct FCirrovaWheelFrictionResults
{
	// 对底盘施加的纵向与侧向冲量（kg·cm/s）。
	float LongitudinalImpulse = 0.0f;
	float LateralImpulse = 0.0f;

	// 轮端角冲量（kg·cm²/s）：轮胎反作用（-λ·R）与制动之和，PostSolve
	// 换算为净力矩回注一维域。组模式下为分配到该轮端的份额：
	// 轮胎项 -λ_i·R_i，制动项由制动输出槽位按 GroupGeneralizedBrake/GroupRatio 折算；
	// 单轮组/旧路径等于旧值。
	float WheelAngularImpulse = 0.0f;

	// 第二刚体/地面实际收到的线性冲量（世界坐标，kg·cm/s）。
	// 等于底盘所受纵向/侧向冲量的反向（单刚体静态地面也记录该地面反作用）。
	Chaos::FVec3 GroundImpulseLinear{0.0f, 0.0f, 0.0f};

	// 地面/第二刚体在接触基础轴上的反向冲量（kg·cm/s）。
	float GroundImpulseLongitudinal = 0.0f;
	float GroundImpulseLateral = 0.0f;

	// 组参考自由度最终角速度（rad/s）；单轮/旧路径等于该轮角速度。
	// 组内每个槽位返回同一最终值。
	float GroupOmegaRad = 0.0f;

	// 组参考净角冲量（kg·cm²/s）：组内所有轮胎反作用折算到组参考（轮端 × ratio）
	// 与组制动冲量之和，供运行时回注驱动端口/诊断；单轮/旧路径等于 WheelAngularImpulse。
	// 组内每个槽位返回同一整组净角冲量，运行时只应写出一次（或取任一槽位）。
	float GroupAngularImpulseKgCm2s = 0.0f;

	// 累计的求解步长（s）。
	float FrameDeltaTime = 0.0f;
};

/** 轮胎槽持久状态中的组标志（FCirrovaWheelFrictionPersistentSlot::GroupFlags）。 */
enum class ECirrovaWheelFrictionPersistentGroupFlags : int32
{
	None = 0,
	Held = 1 << 0,
	Initialized = 1 << 1,
	ValidMask = 0x3,
};

/**
 * 单个轮胎约束槽的持久状态（粗 POD，可序列化）。
 *
 * 稳定标识：OwnerId + GroupKey + SlotOrdinal。OwnerId/GroupKey 与槽位设置一致；
 * 同一 (OwnerId, GroupKey) 下的多个槽位按活动（bBound）槽位在容器索引中的升序
 * 编号为 SlotOrdinal，因此不依赖原始容器索引，索引重绑后仍能确定性匹配。
 * 组路径的共享状态在每个组成员槽位中镜像一份（取值相同），恢复时按组应用一次。
 */
struct FCirrovaWheelFrictionPersistentSlot
{
	int32 OwnerId = INDEX_NONE;
	int32 GroupKey = -1;
	int32 SlotOrdinal = 0;

	// 本物理子步累计冲量（kg·cm/s 与 kg·cm²/s）。
	float AccumulatedLongitudinal = 0.0f;
	float AccumulatedLateral = 0.0f;
	float AccumulatedTireAngularImpulse = 0.0f;
	float AccumulatedBrakeAngularImpulse = 0.0f;

	// 侧向 warm start 与上一步滑动门控输入。
	float WarmStartLateralImpulse = 0.0f;
	float LastAccumulatedLongitudinal = 0.0f;
	float LastAccumulatedLateral = 0.0f;
	float LastMaxLongitudinalImpulse = 0.0f;
	float LastMaxLateralImpulse = 0.0f;

	// 轮端状态与冲量界（避免恢复后重算不一致）。
	float LocalOmega = 0.0f;
	float WheelInverseMass = 0.0f;
	float MaxLongitudinalImpulse = 0.0f;
	float MaxLateralImpulse = 0.0f;
	float MaxBrakeAngularImpulse = 0.0f;

	// 共享组状态镜像（GroupKey >= 0 时有效）。
	float GroupOmega = 0.0f;
	float GroupInertiaKgCm2 = 0.0f;
	float GroupAccumulatedBrakeAngularImpulse = 0.0f;
	float GroupMaxBrakeAngularImpulse = 0.0f;
	float GroupStepAngularImpulseKgCm2s = 0.0f;
	int32 GroupFlags = 0;
};

/** 轮胎约束容器持久状态（Version=1；Slots 按活动槽位索引升序输出）。 */
struct FCirrovaWheelFrictionPersistentState
{
	static constexpr int32 CurrentVersion = 1;
	static constexpr int32 MaxPersistentSlots = 1024;

	int32 Version = CurrentVersion;
	TArray<FCirrovaWheelFrictionPersistentSlot> Slots;
};

/** 轮胎摩擦约束句柄。 */
class FCirrovaWheelFrictionConstraintHandle final
	: public Chaos::TIndexedContainerConstraintHandle<FCirrovaWheelFrictionConstraints>
{
public:
	using Base = Chaos::TIndexedContainerConstraintHandle<FCirrovaWheelFrictionConstraints>;
	using Base::Base;

	static const Chaos::FConstraintHandleTypeID& StaticType();

	virtual Chaos::TVec2<Chaos::FGeometryParticleHandle*> GetConstrainedParticles() const override final;

protected:
	using Base::ConstraintIndex;
	using Base::ConcreteContainer;
};

/**
 * 轮胎摩擦约束容器：每轮一条约束，在宿主求解器的速度迭代内求解。
 *
 * 纵向约束把轮端等效惯量 J_eff 消元进标量有效质量，冲量同时决定底盘速度增量
 * 与轮端反作用力矩；制动作为第二条作用于轮端的角冲量约束行进入同一迭代，
 * 锁止由制动行与轮胎行的容量对比涌现。侧向约束仍只作用于底盘。车轮角速度
 * 由一维动力流积分，净角冲量在同一物理步的 PostSolve 以力矩回注。容器必须
 * 随求解器生存期存在：注册后不可移除，销毁前须确保求解器已停止步进。
 *
 * 扩展：
 * - 两体：槽位同时保存底盘 A 与可选动态地面 B 的求解体；冲量对 A 施加 +Δλ、
 * 对 B 施加 -Δλ，均在接触点/力作用点施加线性与转动冲量。GroundParticle 为空时
 * 完全走旧单刚体公式路径。
 * - 组：GroupKey >= 0 的槽位共享组参考角速度 ω_group 与等效惯量 J_group；
 * 轮端 ω_i = ratio_i · ω_group，纵向消元项 = (R_i·ratio_i)²/J_group，
 * 广义冲量更新 Δω_group = -Δλ·R_i·ratio_i/J_group；组制动行只由 owner 槽位
 * 容量驱动一次。GroupKey < 0 走旧单轮路径。
 *
 * 直接继承约束容器基类而不使用索引容器模板：模板的内联构造函数会把其中间基类
 * 虚表实例化到本模块，而虚表中未覆写的槽位指向引擎未导出的实现。
 */
class FCirrovaWheelFrictionConstraints final : public Chaos::FPBDConstraintContainer
{
public:
	using Base = Chaos::FPBDConstraintContainer;
	using FConstraintContainerHandle = FCirrovaWheelFrictionConstraintHandle;
	using FConstraintHandleAllocator = Chaos::TConstraintHandleAllocator<FCirrovaWheelFrictionConstraints>;

	CIRROVA_API FCirrovaWheelFrictionConstraints();
	CIRROVA_API virtual ~FCirrovaWheelFrictionConstraints() override;

	/** 记录孤岛管理器；容器销毁时用于摘除残留图边。 */
	void SetIslandManager(Chaos::Private::FPBDIslandManager* InIslandManager);

	/** 为载具车轮分配或复用一条约束，返回容器索引。 */
	CIRROVA_API int32 AcquireConstraint(Chaos::FGeometryParticleHandle* Particle, int32 OwnerId);

	/** 索引是否仍绑定到指定载具。 */
	bool IsBoundToOwner(int32 ConstraintIndex, int32 OwnerId) const;

	/** 索引是否仍绑定到指定粒子（粒子身份变化时需重绑）。 */
	bool IsBoundToParticle(int32 ConstraintIndex, const Chaos::FGeometryParticleHandle* Particle) const;

	/** 解除粒子关联并禁用；图边在下一次建图时移除。 */
	CIRROVA_API void ReleaseConstraint(int32 ConstraintIndex);

	/** 帧边界：标记仍在场的载具，随后释放未出现载具的约束。 */
	void BeginFrame();
	void MarkOwnerActive(int32 OwnerId);
	void EndFrame();

	/**
	 * 在求解器停止步进后摘除全部图边并放弃粒子关联。
	 * 此后容器不再被求解器使用，可在任意时机销毁。
	 */
	void DetachFromSolver();

	/** 写入求解输入；禁用时会清零帧输出；会检测地面粒子/组键变化并更新图/组映射。 */
	CIRROVA_API void SetSettings(int32 ConstraintIndex, const FCirrovaWheelFrictionSettings& Settings);

	/** 本步首次 Gather 预施加的侧向 warm start 冲量（含衰减与界钳制）；非法输入返回 0。 */
	static CIRROVA_API float ComputeWarmStartLateralImpulse(
		float WarmStartLateralImpulse,
		float MaxLateralImpulse
	);

	/**
	 * 捕获所有活动（bBound）轮胎槽的持久物理状态，最多 MaxSlots 条。
	 * 按容器槽位索引升序写入，不改变约束生命周期与求解设置。
	 */
	CIRROVA_API void CapturePersistentState(
		int32 MaxSlots,
		TArray<FCirrovaWheelFrictionPersistentSlot>& OutSlots
	) const;

	/**
	 * 按 (OwnerId, GroupKey, SlotOrdinal) 确定性匹配活动槽位并恢复物理状态。
	 * 拒绝数量超限、非有限值、负惯量/负界、非法标志、重复标识或无法匹配的槽位；
	 * 校验全部通过后才写入，失败不留下部分修改。不改变添加/移除约束生命周期。
	 */
	CIRROVA_API bool RestorePersistentState(
		const TArray<FCirrovaWheelFrictionPersistentSlot>& InSlots
	);

	/**
	 * 设置或清除某槽位的动态地面粒子。
	 * 返回 true 表示索引有效并已应用（粒子未变化时也返回 true，不重复改图）。
	 */
	bool SetGroundParticle(int32 ConstraintIndex, Chaos::FGeometryParticleHandle* Particle);

	/** 取出并清零当前帧累计的求解冲量。 */
	FCirrovaWheelFrictionResults ConsumeFrameResults(int32 ConstraintIndex);

	/** 只读查看当前帧累计结果；索引无效返回 nullptr。 */
	const FCirrovaWheelFrictionResults* PeekFrameResults(int32 ConstraintIndex) const;

	/** 索引关联的约束粒子（第二元素为动态地面粒子，无则为空）。 */
	Chaos::TVec2<Chaos::FGeometryParticleHandle*> GetConstrainedParticles(int32 ConstraintIndex) const;

	TArray<FConstraintContainerHandle*>& GetConstraintHandles() { return Handles; }
	const TArray<FConstraintContainerHandle*>& GetConstraintHandles() const { return Handles; }

	int32 NumConstraints() const { return Slots.Num(); }

	// 仍绑定粒子的约束数量。
	int32 NumActiveConstraints() const;

	// 指定约束当前的轮端惯量消元项（1/kg）；未启用时为 0。
	// 旧路径为 R²/J；组路径为 (R·GroupRatio)²/GroupInertia（组惯量无效时为 0）。
	float GetWheelInverseMass(int32 ConstraintIndex) const;

	// 指定约束当前轮端角速度（rad/s）；组路径为 ratio_i · ω_group。
	float GetWheelAngularVelocity(int32 ConstraintIndex) const;

	// 指定约束所在组的参考角速度（rad/s）；旧路径/单轮返回该轮角速度。
	float GetGroupOmegaRad(int32 ConstraintIndex) const;

	// 锁止观测：本步求解后轮端静止（|ω| < 0.5 rad/s）且制动角冲量界非零；
	// 锁止由制动约束行与轮胎约束行竞争涌现，不再是输入判据。
	// 组路径按所在组 |GroupOmega| 与组制动角冲量界判定（组槽位共享结果）。
	bool IsWheelLocked(int32 ConstraintIndex) const;

	// FPBDConstraintContainer 接口。
	virtual int32 GetNumConstraints() const override final { return NumConstraints(); }
	virtual void ResetConstraints() override final;
	virtual void PrepareTick() override final;
	virtual void UnprepareTick() override final;
	virtual void DisconnectConstraints(const TSet<Chaos::FGeometryParticleHandle*>& RemovedParticles) override;
	virtual void OnDisableParticle(Chaos::FGeometryParticleHandle* DisabledParticle) override;
	virtual void OnEnableParticle(Chaos::FGeometryParticleHandle* EnabledParticle) override;
	virtual void AddConstraintsToGraph(Chaos::Private::FPBDIslandManager& IslandManager) override final;

	// 无向图演化与主场景求解器工厂。
	virtual TUniquePtr<Chaos::FConstraintContainerSolver> CreateSceneSolver(const int32 Priority) override
	{
		return MakeUnique<Chaos::TSimpleConstraintContainerSolver<FCirrovaWheelFrictionConstraints>>(
			*this,
			Priority
		);
	}
	virtual TUniquePtr<Chaos::FConstraintContainerSolver> CreateGroupSolver(const int32 Priority) override
	{
		return MakeUnique<Chaos::TIndexedConstraintContainerSolver<FCirrovaWheelFrictionConstraints>>(
			*this,
			Priority
		);
	}

	/** Chaos 索引约束句柄的 SetEnabled 会回调此入口。 */
	void SetConstraintEnabled(int32 ConstraintIndex, bool bEnabled);
	bool IsConstraintEnabled(int32 ConstraintIndex) const;

	// 求解器回调：容器自行完成求解，不持有逐约束求解器对象。
	void AddBodies(const TArrayView<int32>& ConstraintIndices, Chaos::FSolverBodyContainer& SolverBodyContainer);
	CIRROVA_API void GatherInput(const TArrayView<int32>& ConstraintIndices, const Chaos::FReal Dt);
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
		FCirrovaWheelFrictionSettings Settings;
		FCirrovaWheelFrictionResults FrameResults;
		Chaos::FGeometryParticleHandle* Particle = nullptr;

		// 已注册到粒子约束列表中的动态地面粒子（与 Settings.GroundParticle 同步）。
		Chaos::FGeometryParticleHandle* RegisteredGroundParticle = nullptr;

		// 本步求解体 A（底盘）与可选 B（动态地面）；PrepareTick/Scatter 后清空。
		Chaos::FSolverBody* SolverBody = nullptr;
		Chaos::FSolverBody* SolverBodyB = nullptr;

		// 所属 DOF 组索引（GroupKey >= 0 时由组映射维护）。
		int32 GroupIndex = INDEX_NONE;

		// 本物理子步的椭圆冲量界与累计冲量（kg·cm/s）。
		float MaxLongitudinalImpulse = 0.0f;
		float MaxLateralImpulse = 0.0f;
		float AccumulatedLongitudinal = 0.0f;
		float AccumulatedLateral = 0.0f;

		// 轮端惯量消元项（1/kg）；旧路径 R²/J，组路径 (R·ratio)²/J_group；无效时为 0。
		float WheelInverseMass = 0.0f;

		// 轮端本地角速度（rad/s）：旧路径为轮角速度；组路径为 ratio_i·ω_group。
		float LocalOmega = 0.0f;

		// 本物理步累计的轮端角冲量（kg·cm²/s）：轮胎反作用（-λ·R）与制动之和，
		// PostSolve 换算为净力矩回注一维域。
		float AccumulatedTireAngularImpulse = 0.0f;
		float AccumulatedBrakeAngularImpulse = 0.0f;

		// 本物理步制动角冲量界（kg·cm²/s）= 容量（N·m）× dt × 10⁴。
		float MaxBrakeAngularImpulse = 0.0f;

		// 上一物理步的累计冲量与界：滑动门控。
		float LastAccumulatedLongitudinal = 0.0f;
		float LastAccumulatedLateral = 0.0f;
		float LastMaxLongitudinalImpulse = 0.0f;
		float LastMaxLateralImpulse = 0.0f;

		// 侧向 warm start：上一步累计侧向冲量的衰减副本，下一步 Gather 时预施加。
		float WarmStartLateralImpulse = 0.0f;

		int32 OwnerId = INDEX_NONE;
		int32 LastSeenFrame = -1;
		bool bBound = false;

		// 请求启用来自 SetSettings；此门控来自句柄 SetEnabled 与粒子禁用/启用事件，
		// 二者分离使粒子事件不会覆盖调用方的启用意图。
		bool bHandleEnabled = true;
		bool bParticleEnabled = false;

		// 粒子、地面粒子或启用状态变更后须重建图边。
		bool bGraphDirty = false;

		// 本物理步是否已由 GatherInput 收集（组求解仅处理本步参与求解的成员）。
		bool bGatheredThisTick = false;
	};

	// 共享轮端 DOF 组状态（按 OwnerId + GroupKey 稳定映射）。
	struct FGroupState
	{
		int32 OwnerId = INDEX_NONE;
		int32 GroupKey = -1;

		// 执行组制动行的槽位（槽位 Index 最小且 bGroupOwnsBrake 为 true）；无效为 INDEX_NONE。
		int32 BrakeOwnerSlot = INDEX_NONE;

		// 组参考角速度（rad/s）与参考等效惯量（kg·cm²）。
		float Omega = 0.0f;
		float InertiaKgCm2 = 0.0f;

		// 组参考上累计的制动角冲量与界（kg·cm²/s）。
		float AccumulatedBrakeAngularImpulse = 0.0f;
		float MaxBrakeAngularImpulse = 0.0f;

		// 本求解步的组参考净角冲量（kg·cm²/s）：Σ轮端轮胎冲量×ratio + 组制动冲量。
		// 供每个组槽位在 Scatter 时写入同一组结果，避免运行时只读到部分轮的份额。
		float StepGroupAngularImpulseKgCm2s = 0.0f;

		bool bHeld = false;

		// 本物理步是否已由 GatherInput 初始化（每步一次，Scatter 后清除）。
		bool bInitialized = false;
	};

	// 旧单轮路径（GroupKey < 0）：保持原公式与浮点顺序。
	void ApplySingle(int32 ConstraintIndex);
	// 组路径（GroupKey >= 0）：一次处理完整组，成员按槽位 Index 升序。
	void ApplyGroup(int32 GroupIndex);

	void AddBody(int32 ConstraintIndex, Chaos::FSolverBodyContainer& SolverBodyContainer);
	void GatherSingle(int32 ConstraintIndex, float Dt);
	// 组槽位 Gather（每组状态在本步首次触发时初始化一次）。
	void GatherGroupSlot(int32 ConstraintIndex, float Dt);
	void GatherGroupInitialization(FGroupState& Group, float SafeDt);
	void ScatterSingle(int32 ConstraintIndex, float Dt);
	void ResetFrameOutput(FSlot& Slot);

	// 组映射与状态维护。
	void EnsureGroupsBuilt();
	const FGroupState* FindGroupForSlot(int32 ConstraintIndex) const;
	Chaos::FGeometryParticleHandle* ResolveGroundParticle(const FSlot& Slot) const;
	Chaos::FSolverBody* ResolveActiveGroundBody(const FSlot& Slot) const;
	void ClearGroundAssociation(int32 ConstraintIndex, bool bRemoveHandleFromGround, bool bDisableConstraint);

	TArray<FSlot> Slots;
	TArray<FConstraintContainerHandle*> Handles;
	FConstraintHandleAllocator HandleAllocator;

	// 组状态数组（线性查找/数组，槽位数量小；仅在绑定/组键变化时重建）。
	TArray<FGroupState> Groups;
	bool bGroupsDirty = true;

	Chaos::Private::FPBDIslandManager* IslandManager = nullptr;
	int32 FrameCounter = 0;
};
