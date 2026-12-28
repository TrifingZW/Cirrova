#pragma once

#include "CirrovaContainerCompiler.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace CirrovaContainer
{
	/**
	 * 1D 约束行持久状态标志（FCirrovaSolverPersistentRow::Flags）。
	 *
	 * 现有 1D 求解器每步重建约束行，PGS 与隐式 active-set 都不把上一行冲量作为下一步输入；
	 * 这里记录最近一次求解得到的隐式 active-set 分类，供状态记录/重演核对。
	 * Active 表示该行最终参与 KKT 等式/active 行（非滑移），Stick 表示有界行处于粘着
	 * active 状态。现有实现没有 warm-start 字段，WarmStarted 保留但当前恒为 0。
	 */
	enum class ECirrovaSolverRowFlags : int32_t
	{
		None = 0,
		Active = 1 << 0,
		Stick = 1 << 1,
		WarmStarted = 1 << 2,
		ValidMask = 0x7,
	};

	/** 单条 1D 约束行的持久状态（粗 POD，可直接序列化）。 */
	struct FCirrovaSolverPersistentRow
	{
		/** 稳定键：节点/端口 raw 值、约束索引与约束方向的确定性哈希，跨步稳定。 */
		uint32_t Key = 0;
		float AccumulatedImpulse = 0.0f;
		int32_t Flags = 0;
	};

	/** 1D 约束行持久状态快照；按求解器固定行顺序排列。 */
	struct FCirrovaSolverPersistentState
	{
		static constexpr int32_t CurrentVersion = 1;
		static constexpr size_t MaxPersistentRows = 4096;

		int32_t Version = CurrentVersion;
		std::vector<FCirrovaSolverPersistentRow> Rows;
	};

	enum class EInheritResult : int32_t
	{
		Ok = 0,
		Unrelated,
		DirtyPlan,
		IncompatibleSlot,
	};

	/** 载具仿真器：持有编辑态拓扑、编译产物与运行态载荷。 */
	class CIRROVACONTAINER_API FSimulator
	{
	public:
		/** 空拓扑仿真器。 */
		FSimulator();

		/** 编译初始拓扑并对齐载荷槽位；失败返回空。 */
		static std::unique_ptr<FSimulator> Create(
			FGraph Topology,
			uint64_t Capabilities = 0,
			FCompileError* OutError = nullptr
		);

		/** 复制当前拓扑并编译为独立分支；不继承载荷，不修改源。 */
		std::unique_ptr<FSimulator> ForkTopology(FCompileError* OutError = nullptr) const;

		/** 在同源、已编译且不同的仿真器间复制共有节点的端口载荷；失败不留下部分写入。 */
		EInheritResult InheritPayloads(const FSimulator& Source);

		FGraph& Graph() { return GraphValue; }
		const FGraph& Graph() const { return GraphValue; }

		FCompiledVehicle& Compiled() { return CompiledValue; }
		const FCompiledVehicle& Compiled() const { return CompiledValue; }

		FPortPayloads& Payloads() { return PayloadValue; }
		const FPortPayloads& Payloads() const { return PayloadValue; }

		uint64_t Capabilities() const { return CapabilityBits; }
		void SetCapabilities(uint64_t Capabilities) { CapabilityBits = Capabilities; }

		/** 1D 岛隐式耦合求解开关；默认关闭，保持 PGS 旧行为。 */
		void SetImplicitIslandSolveEnabled(bool bEnabled) { bImplicitIslandSolve = bEnabled; }
		bool IsImplicitIslandSolveEnabled() const { return bImplicitIslandSolve; }

		/**
		 * 捕获最近一次 1D 约束行求解的持久状态快照。
		 *
		 * 行按固定顺序（编译岛顺序、节点顺序、约束索引）输出，包含比例约束/履带端口等
		 * 全部现有约束行；未求解过的行以 0 冲量/0 标志补齐。输出始终为 Version=1。
		 */
		void CapturePersistentState(FCirrovaSolverPersistentState& OutState) const;

		/**
		 * 恢复 1D 约束行持久状态快照。
		 *
		 * 校验版本、行数上限、有限冲量、标志位，以及与当前拓扑/载荷计算出的行键集合
		 * 按固定顺序完全一致；任何校验失败返回 false 且不修改内部状态。
		 * 现有 PGS/隐式岛求解器不消费跨步行冲量（版本 1 默认行为保持不变），恢复后的状态
		 * 供快照往返与重演核对；继续推进的结果与恢复前保持相同的步进输入。
		 */
		bool RestorePersistentState(const FCirrovaSolverPersistentState& InState);

		/** 按当前拓扑与宿主能力立即重编译，并对齐载荷槽位；失败保留旧计划。 */
		bool Recompile(FCompileError* OutError = nullptr);

		/** 拓扑变更时先重编译，再同步控制信号；不推进 1D 动力流。 */
		bool SyncSignals(FCompileError* OutError = nullptr);

		/** 同步控制信号并推进一个物理帧；DeltaTime 非有限或非正值时返回 false 且不修改状态。 */
		bool Step(float DeltaTime, FCompileError* OutError = nullptr);

		/** 查询旋转端口折算到该端口的等效转动惯量（kg·m²）。 */
		bool EffectiveInertia(FPortId Port, float& OutInertia) const;

		bool ReadSignal(FPortId Port, float& OutValue) const;
		bool WriteSignal(FPortId Port, float Value);
		bool ReadOmega(FPortId Port, float& OutOmega) const;
		/** 覆盖写入旋转端口角速度（rad/s）；非有限输入返回 false 且不写入。 */
		bool WriteOmega(FPortId Port, float Omega);
		/** 覆盖写入旋转端口扭矩（N·m）；非有限输入返回 false 且不写入。 */
		bool WriteTorque(FPortId Port, float Torque);
		/** 累加旋转端口扭矩（N·m）；非有限输入返回 false，现有非有限值按 0 处理，溢出时限幅。 */
		bool AddTorque(FPortId Port, float Torque);

	private:
		bool Initialize(FGraph Topology, uint64_t Capabilities, FCompileError* OutError);

		FGraph GraphValue;
		FCompiledVehicle CompiledValue;
		FPortPayloads PayloadValue;
		uint64_t CapabilityBits = 0;
		bool bImplicitIslandSolve = false;
		/** 最近一次 Step1D 求解出的约束行状态（按求解顺序）。 */
		std::vector<FCirrovaSolverPersistentRow> PersistentRowSnapshot;
	};
}
