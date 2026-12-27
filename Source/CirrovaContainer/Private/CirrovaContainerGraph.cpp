#include "CirrovaContainerGraph.h"

#include "CirrovaContainerUnit.h"

#include <algorithm>

namespace CirrovaContainer
{
	namespace
	{
		template <typename TSlot>
		bool IsSlotValid(const std::vector<TSlot>& Slots, const uint32_t Index, const uint32_t Generation)
		{
			return Index < Slots.size() && Slots[Index].bActive && Slots[Index].Generation == Generation
				&& Generation != 0;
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

	template <typename TValue, typename TId>
	TId FGraph::AllocateSlot(std::vector<TSlot<TValue>>& Slots, std::vector<uint32_t>& FreeList, TValue&& Value)
	{
		TId Id;
		if (!FreeList.empty())
		{
			const uint32_t Index = FreeList.back();
			FreeList.pop_back();
			TSlot<TValue>& Slot = Slots[Index];
			++Slot.Generation;
			if (Slot.Generation == 0) { Slot.Generation = 1; }
			Slot.Value = std::move(Value);
			Slot.bActive = true;
			Id.Index = Index;
			Id.Generation = Slot.Generation;
		}
		else
		{
			const uint32_t Index = static_cast<uint32_t>(Slots.size());
			TSlot<TValue> Slot;
			Slot.Generation = 1;
			Slot.Value = std::move(Value);
			Slot.bActive = true;
			Slots.push_back(std::move(Slot));
			Id.Index = Index;
			Id.Generation = 1;
		}
		return Id;
	}

	FNodeId FGraph::AddNode(std::shared_ptr<const IUnit> Unit)
	{
		if (!Unit) { return FNodeId{}; }

		FNode NewNode;
		NewNode.Unit = std::move(Unit);
		const FNodeId NodeId = AllocateSlot<FNode, FNodeId>(NodeSlots, FreeNodeSlots, std::move(NewNode));
		NodeSlots[NodeId.Index].Value.Id = NodeId;

		const std::vector<FPortDescriptor> Descriptors = NodeSlots[NodeId.Index].Value.Unit->PortDescriptors();
		std::vector<FPortId> Ports;
		Ports.reserve(Descriptors.size());
		for (const FPortDescriptor& Descriptor : Descriptors)
		{
			FPort NewPort;
			NewPort.Owner = NodeId;
			NewPort.Desc = Descriptor;
			const FPortId PortId = AllocateSlot<FPort, FPortId>(PortSlots, FreePortSlots, std::move(NewPort));
			PortSlots[PortId.Index].Value.Id = PortId;
			Ports.push_back(PortId);
		}
		NodeSlots[NodeId.Index].Value.Ports = std::move(Ports);
		bDirty = true;
		return NodeId;
	}

	bool FGraph::RemoveNode(const FNodeId Node)
	{
		if (!IsSlotValid(NodeSlots, Node.Index, Node.Generation)) { return false; }

		FNode Removed = std::move(NodeSlots[Node.Index].Value);
		NodeSlots[Node.Index].bActive = false;
		FreeNodeSlots.push_back(Node.Index);

		for (const FPortId PortId : Removed.Ports)
		{
			if (!IsSlotValid(PortSlots, PortId.Index, PortId.Generation)) { continue; }
			FPort RemovedPort = std::move(PortSlots[PortId.Index].Value);
			PortSlots[PortId.Index].bActive = false;
			FreePortSlots.push_back(PortId.Index);

			for (const FEdgeId EdgeId : RemovedPort.ConnectedEdges)
			{
				if (!IsSlotValid(EdgeSlots, EdgeId.Index, EdgeId.Generation)) { continue; }
				FEdge RemovedEdge = std::move(EdgeSlots[EdgeId.Index].Value);
				EdgeSlots[EdgeId.Index].bActive = false;
				FreeEdgeSlots.push_back(EdgeId.Index);

				const FPortId OtherPortId = RemovedEdge.SourcePort == PortId ? RemovedEdge.TargetPort : RemovedEdge.SourcePort;
				if (!IsSlotValid(PortSlots, OtherPortId.Index, OtherPortId.Generation)) { continue; }
				std::vector<FEdgeId>& Connected = PortSlots[OtherPortId.Index].Value.ConnectedEdges;
				Connected.erase(std::remove(Connected.begin(), Connected.end(), EdgeId), Connected.end());
			}
		}

		bDirty = true;
		return true;
	}

	bool FGraph::Connect(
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

		if (!IsSlotValid(PortSlots, Source.Index, Source.Generation)) { return Fail("端口不存在或已失效"); }
		if (!IsSlotValid(PortSlots, Target.Index, Target.Generation)) { return Fail("端口不存在或已失效"); }

		const FPort& SourcePort = PortSlots[Source.Index].Value;
		const FPort& TargetPort = PortSlots[Target.Index].Value;

		if (SourcePort.Owner == TargetPort.Owner) { return Fail("禁止同一节点内的端口自连"); }
		if (SourcePort.Desc.Domain != TargetPort.Desc.Domain) { return Fail("端口物理域不匹配"); }
		if (!CanEmit(SourcePort.Desc.Direction) || !CanAccept(TargetPort.Desc.Direction))
		{
			return Fail("端口方向不兼容");
		}
		if (SourcePort.ConnectedEdges.size() >= SourcePort.Desc.MaxConnections)
		{
			return Fail("源端口连接数已达上限 " + std::to_string(SourcePort.Desc.MaxConnections));
		}
		if (TargetPort.ConnectedEdges.size() >= TargetPort.Desc.MaxConnections)
		{
			return Fail("目标端口连接数已达上限 " + std::to_string(TargetPort.Desc.MaxConnections));
		}

		FEdge NewEdge;
		NewEdge.SourcePort = Source;
		NewEdge.TargetPort = Target;
		NewEdge.Domain = SourcePort.Desc.Domain;
		const FEdgeId EdgeId = AllocateSlot<FEdge, FEdgeId>(EdgeSlots, FreeEdgeSlots, std::move(NewEdge));
		EdgeSlots[EdgeId.Index].Value.Id = EdgeId;

		PortSlots[Source.Index].Value.ConnectedEdges.push_back(EdgeId);
		PortSlots[Target.Index].Value.ConnectedEdges.push_back(EdgeId);
		bDirty = true;
		if (OutEdge) { *OutEdge = EdgeId; }
		if (OutError) { OutError->clear(); }
		return true;
	}

	bool FGraph::Disconnect(const FEdgeId Edge)
	{
		if (!IsSlotValid(EdgeSlots, Edge.Index, Edge.Generation)) { return false; }

		const FEdge Removed = EdgeSlots[Edge.Index].Value;
		EdgeSlots[Edge.Index].bActive = false;
		FreeEdgeSlots.push_back(Edge.Index);

		for (const FPortId PortId : {Removed.SourcePort, Removed.TargetPort})
		{
			if (!IsSlotValid(PortSlots, PortId.Index, PortId.Generation)) { continue; }
			std::vector<FEdgeId>& Connected = PortSlots[PortId.Index].Value.ConnectedEdges;
			Connected.erase(std::remove(Connected.begin(), Connected.end(), Edge), Connected.end());
		}

		bDirty = true;
		return true;
	}

	const FNode* FGraph::GetNode(const FNodeId Node) const
	{
		if (!IsSlotValid(NodeSlots, Node.Index, Node.Generation)) { return nullptr; }
		return &NodeSlots[Node.Index].Value;
	}

	const FPort* FGraph::GetPort(const FPortId Port) const
	{
		if (!IsSlotValid(PortSlots, Port.Index, Port.Generation)) { return nullptr; }
		return &PortSlots[Port.Index].Value;
	}

	const FEdge* FGraph::GetEdge(const FEdgeId Edge) const
	{
		if (!IsSlotValid(EdgeSlots, Edge.Index, Edge.Generation)) { return nullptr; }
		return &EdgeSlots[Edge.Index].Value;
	}

	FPortId FGraph::GetNodePort(const FNodeId Node, const size_t Index) const
	{
		const FNode* Found = GetNode(Node);
		if (!Found || Index >= Found->Ports.size()) { return FPortId{}; }
		return Found->Ports[Index];
	}

	std::vector<FNodeId> FGraph::NodeIds() const
	{
		std::vector<FNodeId> Ids;
		Ids.reserve(NodeSlots.size());
		for (uint32_t Index = 0; Index < NodeSlots.size(); ++Index)
		{
			if (!NodeSlots[Index].bActive) { continue; }
			FNodeId Id;
			Id.Index = Index;
			Id.Generation = NodeSlots[Index].Generation;
			Ids.push_back(Id);
		}
		return Ids;
	}

	std::vector<FPortId> FGraph::PortIds() const
	{
		std::vector<FPortId> Ids;
		Ids.reserve(PortSlots.size());
		for (uint32_t Index = 0; Index < PortSlots.size(); ++Index)
		{
			if (!PortSlots[Index].bActive) { continue; }
			FPortId Id;
			Id.Index = Index;
			Id.Generation = PortSlots[Index].Generation;
			Ids.push_back(Id);
		}
		return Ids;
	}

	std::vector<FEdgeId> FGraph::EdgeIds() const
	{
		std::vector<FEdgeId> Ids;
		Ids.reserve(EdgeSlots.size());
		for (uint32_t Index = 0; Index < EdgeSlots.size(); ++Index)
		{
			if (!EdgeSlots[Index].bActive) { continue; }
			FEdgeId Id;
			Id.Index = Index;
			Id.Generation = EdgeSlots[Index].Generation;
			Ids.push_back(Id);
		}
		return Ids;
	}

	void FPortPayloads::Rebuild(const FGraph& Graph)
	{
		std::unordered_map<uint64_t, FPortPayload> Next;
		for (const FPortId PortId : Graph.PortIds())
		{
			const FPort* Port = Graph.GetPort(PortId);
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
