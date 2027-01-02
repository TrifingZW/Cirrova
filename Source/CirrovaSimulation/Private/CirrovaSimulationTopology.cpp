#include "CirrovaSimulationTopology.h"

#include "CirrovaSimulationKernel.h"

#include <algorithm>
#include <utility>

namespace CirrovaSimulation
{
	namespace
	{
		template <typename TValue, typename TId>
		const TValue* FindById(const std::vector<TValue>& Values, const TId Id)
		{
			if (!Id.IsValid() || Id.Index >= Values.size()) { return nullptr; }
			const TValue& Value = Values[Id.Index];
			if (Value.Id.Generation != Id.Generation) { return nullptr; }
			return &Value;
		}

		bool CanEmit(const EDirection Direction)
		{
			return Direction == EDirection::Output || Direction == EDirection::Bidirectional;
		}

		bool CanAccept(const EDirection Direction)
		{
			return Direction == EDirection::Input || Direction == EDirection::Bidirectional;
		}
	}

	const FTopologyNode* FTopology::GetNode(const FNodeId Node) const
	{
		return FindById(Nodes, Node);
	}

	const FTopologyPort* FTopology::GetPort(const FPortId Port) const
	{
		return FindById(Ports, Port);
	}

	const FTopologyEdge* FTopology::GetEdge(const FEdgeId Edge) const
	{
		return FindById(Edges, Edge);
	}

	FPortId FTopology::GetNodePort(const FNodeId Node, const size_t Index) const
	{
		const FTopologyNode* Found = GetNode(Node);
		if (!Found || Index >= Found->Ports.size()) { return FPortId{}; }
		return Found->Ports[Index];
	}

	std::vector<FNodeId> FTopology::NodeIds() const
	{
		std::vector<FNodeId> Ids;
		Ids.reserve(Nodes.size());
		for (const FTopologyNode& Node : Nodes) { Ids.push_back(Node.Id); }
		return Ids;
	}

	std::vector<FPortId> FTopology::PortIds() const
	{
		std::vector<FPortId> Ids;
		Ids.reserve(Ports.size());
		for (const FTopologyPort& Port : Ports) { Ids.push_back(Port.Id); }
		return Ids;
	}

	std::vector<FEdgeId> FTopology::EdgeIds() const
	{
		std::vector<FEdgeId> Ids;
		Ids.reserve(Edges.size());
		for (const FTopologyEdge& Edge : Edges) { Ids.push_back(Edge.Id); }
		return Ids;
	}

	FNodeId FTopology::FindNodeByStableId(const uint64_t StableId) const
	{
		if (StableId == 0) { return FNodeId{}; }
		for (const FTopologyNode& Node : Nodes)
		{
			if (Node.StableModuleId == StableId) { return Node.Id; }
		}
		return FNodeId{};
	}

	FNodeId FTopologyBuilder::AddNode(
		const uint64_t StableModuleId,
		std::shared_ptr<const FCirrovaPhysicsKernel> Kernel,
		const FFrame LocalTransform
	)
	{
		if (!Kernel) { return FNodeId{}; }

		FNodeId NodeId;
		NodeId.Index = static_cast<uint32_t>(Nodes.size());
		NodeId.Generation = 1;

		FTopologyNode Node;
		Node.Id = NodeId;
		Node.StableModuleId = StableModuleId;
		Node.LocalTransform = LocalTransform;
		Node.Kernel = std::move(Kernel);

		const std::vector<FPortDescriptor> Descriptors = Node.Kernel->PortDescriptors();
		Node.Ports.reserve(Descriptors.size());
		for (const FPortDescriptor& Descriptor : Descriptors)
		{
			FPortId PortId;
			PortId.Index = static_cast<uint32_t>(Ports.size());
			PortId.Generation = 1;

			FTopologyPort Port;
			Port.Id = PortId;
			Port.Owner = NodeId;
			Port.Desc = Descriptor;
			Ports.push_back(std::move(Port));
			Node.Ports.push_back(PortId);
		}

		Nodes.push_back(std::move(Node));
		return NodeId;
	}

	FPortId FTopologyBuilder::GetNodePort(const FNodeId Node, const size_t Index) const
	{
		const FTopologyNode* Found = FindById(Nodes, Node);
		if (!Found || Index >= Found->Ports.size()) { return FPortId{}; }
		return Found->Ports[Index];
	}

	bool FTopologyBuilder::Connect(
		const FPortId Source,
		const FPortId Target,
		FEdgeId* OutEdge,
		std::string* OutError
	)
	{
		const auto Fail = [OutError](std::string Message)
		{
			if (OutError) { *OutError = std::move(Message); }
			return false;
		};

		FTopologyPort* SourcePort = Source.IsValid() && Source.Index < Ports.size()
			&& Ports[Source.Index].Id.Generation == Source.Generation
			? &Ports[Source.Index]
			: nullptr;
		FTopologyPort* TargetPort = Target.IsValid() && Target.Index < Ports.size()
			&& Ports[Target.Index].Id.Generation == Target.Generation
			? &Ports[Target.Index]
			: nullptr;

		if (!SourcePort || !TargetPort) { return Fail("端口不存在或已失效"); }
		if (SourcePort->Owner == TargetPort->Owner) { return Fail("禁止同一节点内的端口自连"); }
		if (SourcePort->Desc.Domain != TargetPort->Desc.Domain) { return Fail("端口物理域不匹配"); }
		if (!CanEmit(SourcePort->Desc.Direction) || !CanAccept(TargetPort->Desc.Direction))
		{
			return Fail("端口方向不兼容");
		}
		if (SourcePort->ConnectedEdges.size() >= SourcePort->Desc.MaxConnections)
		{
			return Fail("源端口连接数已达上限 " + std::to_string(SourcePort->Desc.MaxConnections));
		}
		if (TargetPort->ConnectedEdges.size() >= TargetPort->Desc.MaxConnections)
		{
			return Fail("目标端口连接数已达上限 " + std::to_string(TargetPort->Desc.MaxConnections));
		}

		FEdgeId EdgeId;
		EdgeId.Index = static_cast<uint32_t>(Edges.size());
		EdgeId.Generation = 1;

		FTopologyEdge Edge;
		Edge.Id = EdgeId;
		Edge.SourcePort = Source;
		Edge.TargetPort = Target;
		Edge.Domain = SourcePort->Desc.Domain;
		Edges.push_back(std::move(Edge));

		SourcePort->ConnectedEdges.push_back(EdgeId);
		TargetPort->ConnectedEdges.push_back(EdgeId);

		if (OutEdge) { *OutEdge = EdgeId; }
		if (OutError) { OutError->clear(); }
		return true;
	}

	FTopology FTopologyBuilder::Build() &&
	{
		FTopology Result;
		Result.Nodes = std::move(Nodes);
		Result.Ports = std::move(Ports);
		Result.Edges = std::move(Edges);
		return Result;
	}

	void FPortPayloads::Rebuild(const FTopology& Topology)
	{
		std::unordered_map<uint64_t, FPortPayload> Next;
		for (const FPortId PortId : Topology.PortIds())
		{
			const FTopologyPort* Port = Topology.GetPort(PortId);
			if (!Port) { continue; }
			const auto Existing = Slots.find(PortId.Raw());
			if (Existing != Slots.end())
			{
				Next.emplace(PortId.Raw(), Existing->second);
			}
			else
			{
				Next.emplace(PortId.Raw(), FPortPayload::ZeroFor(Port->Desc.Domain));
			}
		}
		Slots = std::move(Next);
	}

	bool FPortPayloads::Read(const FPortId Port, FPortPayload& Out) const
	{
		const FPortPayload* Found = Find(Port);
		if (!Found) { return false; }
		Out = *Found;
		return true;
	}

	const FPortPayload* FPortPayloads::Find(const FPortId Port) const
	{
		const auto Found = Slots.find(Port.Raw());
		return Found == Slots.end() ? nullptr : &Found->second;
	}

	bool FPortPayloads::Write(const FPortId Port, const FPortPayload& Payload)
	{
		const auto Found = Slots.find(Port.Raw());
		if (Found == Slots.end()) { return false; }
		Found->second = Payload;
		return true;
	}

	FPortPayload* FPortPayloads::GetMutable(const FPortId Port)
	{
		const auto Found = Slots.find(Port.Raw());
		return Found == Slots.end() ? nullptr : &Found->second;
	}
}
