#pragma once

#include "CirrovaSimulationTopology.h"

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace CirrovaSimulation
{
	enum class ECompileErrorKind : int32_t
	{
		None = 0,
		SignalCycle,
		SpatialCycle,
		SpatialDisconnected,
		DuplicateStableId,
		/** 模块所需宿主能力缺失。 */
		UnknownCapability,
		/** 端口域与边语义不匹配。 */
		DomainMismatch,
		/** 端口连接数超过声明容量或扇出上限。 */
		CapacityExceeded,
		/** 引用的节点或端口不存在。 */
		UnknownPort,
		/** 存在多个标记为空间根的内核。 */
		MultipleSpatialRoots,
	};

	/** 拓扑编译失败原因。 */
	struct CIRROVASIMULATION_API FCompileError
	{
		ECompileErrorKind Kind = ECompileErrorKind::None;
		std::vector<FPortId> Ports;
		FNodeId Node;
		uint64_t StableId = 0;
		FNodeId First;
		FNodeId Second;
		/** 能力诊断缺失的宿主能力位并集。 */
		uint64_t MissingCapabilities = 0;
		/** 稳定节点/端口键，供上层诊断定位。 */
		std::string StableKey;
		std::string Detail;

		bool IsError() const { return Kind != ECompileErrorKind::None; }
		std::string ToString() const;
	};

	/** 1D 旋转动力岛：通过旋转边或内核内部潜在耦合相互连通的端口组。 */
	struct FDrivetrainIsland
	{
		std::vector<FPortId> PortValues;
		std::vector<FNodeId> NodeValues;
		/** 由旋转边直接连接（1:1 刚性）的端口对。 */
		std::vector<std::pair<FPortId, FPortId>> LinkValues;

		const std::vector<FPortId>& Ports() const { return PortValues; }
		const std::vector<FNodeId>& Nodes() const { return NodeValues; }
		const std::vector<std::pair<FPortId, FPortId>>& Links() const { return LinkValues; }
	};

	/** 空间运动学树中的一条父子连接。 */
	struct FSpatialLink
	{
		FNodeId Parent;
		FNodeId Child;
		FJointDesc Joint;
		std::optional<FPortId> ControlPort;
		/** 静止位形下子节点相对父节点的位姿。 */
		FFrame RestPose;
		/** 静止位形下子节点相对运动学树根的位姿。 */
		FFrame PoseInRoot;
	};

	/** 编译计划中的模块实例元数据。 */
	struct FCompiledModule
	{
		FNodeId Node;
		uint64_t StableModuleId = 0;
		std::vector<FPortId> Ports;
	};

	/** 拓扑编译产物：运行态使用的扁平化执行数据。 */
	struct CIRROVASIMULATION_API FCompiledVehicle
	{
		std::vector<std::pair<FPortId, FPortId>> SignalPlanValues;
		std::vector<FDrivetrainIsland> DrivetrainIslandValues;
		std::vector<FSpatialLink> SpatialLinkValues;
		std::vector<FCompiledModule> ModuleValues;

		const std::vector<std::pair<FPortId, FPortId>>& SignalPlan() const { return SignalPlanValues; }
		const std::vector<FDrivetrainIsland>& DrivetrainIslands() const { return DrivetrainIslandValues; }
		const std::vector<FSpatialLink>& SpatialLinks() const { return SpatialLinkValues; }
		const std::vector<FCompiledModule>& Modules() const { return ModuleValues; }

		/** 按指令表同步一轮信号载荷。 */
		void SyncSignals(FPortPayloads& Payloads) const;
	};

	/** 将拓扑编译为运行态执行数据；能力位为 0。 */
	CIRROVASIMULATION_API bool Compile(const FTopology& Topology, FCompiledVehicle& OutCompiled, FCompileError* OutError = nullptr);

	/** 在给定宿主能力位下将拓扑编译为运行态执行数据；失败时不修改 OutCompiled。 */
	CIRROVASIMULATION_API bool CompileWithCapabilities(
		const FTopology& Topology,
		uint64_t Capabilities,
		FCompiledVehicle& OutCompiled,
		FCompileError* OutError = nullptr
	);
}
