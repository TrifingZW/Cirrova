#pragma once

#include "CirrovaSimulationTypes.h"

#include <cstddef>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace CirrovaSimulation
{
	class FCirrovaPhysicsKernel;

	/** 运行拓扑中的节点：模块稳定身份、局部静止位姿、端口与物理内核。 */
	struct FTopologyNode
	{
		FNodeId Id;
		uint64_t StableModuleId = 0;
		FFrame LocalTransform = FFrame::Identity();
		std::vector<FPortId> Ports;
		std::shared_ptr<const FCirrovaPhysicsKernel> Kernel;
	};

	/** 运行拓扑中的端口实例。 */
	struct FTopologyPort
	{
		FPortId Id;
		FNodeId Owner;
		FPortDescriptor Desc;
		std::vector<FEdgeId> ConnectedEdges;
	};

	/** 运行拓扑中的一条端口连接。 */
	struct FTopologyEdge
	{
		FEdgeId Id;
		FPortId SourcePort;
		FPortId TargetPort;
		EDomain Domain = EDomain::SignalScalar;
	};

	/** 编译产物拓扑表：不可编辑，仅支持查询。 */
	class CIRROVASIMULATION_API FTopology
	{
	public:
		FTopology() = default;

		const FTopologyNode* GetNode(FNodeId Node) const;
		const FTopologyPort* GetPort(FPortId Port) const;
		const FTopologyEdge* GetEdge(FEdgeId Edge) const;
		FPortId GetNodePort(FNodeId Node, size_t Index) const;

		std::vector<FNodeId> NodeIds() const;
		std::vector<FPortId> PortIds() const;
		std::vector<FEdgeId> EdgeIds() const;

		FNodeId FindNodeByStableId(uint64_t StableId) const;

	private:
		friend class FTopologyBuilder;

		std::vector<FTopologyNode> Nodes;
		std::vector<FTopologyPort> Ports;
		std::vector<FTopologyEdge> Edges;
	};

	/** 拓扑构建器：按内核端口声明顺序分配端口，只追加节点与边。 */
	class CIRROVASIMULATION_API FTopologyBuilder
	{
	public:
		FNodeId AddNode(
			uint64_t StableModuleId,
			std::shared_ptr<const FCirrovaPhysicsKernel> Kernel,
			FFrame LocalTransform = FFrame::Identity()
		);

		FPortId GetNodePort(FNodeId Node, size_t Index) const;

		bool Connect(
			FPortId Source,
			FPortId Target,
			FEdgeId* OutEdge = nullptr,
			std::string* OutError = nullptr
		);

		FTopology Build() &&;

	private:
		std::vector<FTopologyNode> Nodes;
		std::vector<FTopologyPort> Ports;
		std::vector<FTopologyEdge> Edges;
	};

	/** 端口载荷表：与拓扑分离，按端口世代句柄存取。 */
	class CIRROVASIMULATION_API FPortPayloads
	{
	public:
		/** 按拓扑对齐槽位：移除失效端口、补齐新端口，已有端口保留当前载荷。 */
		void Rebuild(const FTopology& Topology);

		bool Read(FPortId Port, FPortPayload& Out) const;
		const FPortPayload* Find(FPortId Port) const;

		bool Write(FPortId Port, const FPortPayload& Payload);
		FPortPayload* GetMutable(FPortId Port);

		size_t Num() const { return Slots.size(); }
		void Clear() { Slots.clear(); }

	private:
		std::unordered_map<uint64_t, FPortPayload> Slots;
	};
}
