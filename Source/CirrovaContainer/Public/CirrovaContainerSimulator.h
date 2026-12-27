#pragma once

#include "CirrovaContainerCompiler.h"

#include <memory>

namespace CirrovaContainer
{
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

		/** 按当前拓扑与宿主能力立即重编译，并对齐载荷槽位；失败保留旧计划。 */
		bool Recompile(FCompileError* OutError = nullptr);

		/** 拓扑变更时先重编译，再同步控制信号；不推进 1D 动力流。 */
		bool SyncSignals(FCompileError* OutError = nullptr);

		/** 同步控制信号并推进一个物理帧。 */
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
	};
}
