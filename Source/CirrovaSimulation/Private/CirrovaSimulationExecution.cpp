#include "CirrovaSimulationExecution.h"

#include "CirrovaSimulationKernel.h"

#include <algorithm>
#include <deque>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

namespace CirrovaSimulation
{
	namespace
	{
		std::string NodeText(const FNodeId Node)
		{
			std::ostringstream Stream;
			Stream << "节点(" << Node.Index << ":" << Node.Generation << ")";
			return Stream.str();
		}

		std::string PortListText(const std::vector<FPortId>& Ports)
		{
			std::ostringstream Stream;
			Stream << "[";
			for (size_t Index = 0; Index < Ports.size(); ++Index)
			{
				if (Index > 0) { Stream << ", "; }
				Stream << "端口(" << Ports[Index].Index << ":" << Ports[Index].Generation << ")";
			}
			Stream << "]";
			return Stream.str();
		}

		bool Fail(FCompileError& Error, FCompileError&& NewError)
		{
			Error = std::move(NewError);
			return false;
		}

		bool IsSignalPort(const FTopology& Topology, const FPortId Port)
		{
			const FTopologyPort* Entry = Topology.GetPort(Port);
			return Entry != nullptr && Entry->Desc.Domain == EDomain::SignalScalar;
		}

		bool IsRotationalPort(const FTopology& Topology, const FPortId Port)
		{
			const FTopologyPort* Entry = Topology.GetPort(Port);
			return Entry != nullptr && Entry->Desc.Domain == EDomain::Rotational1D;
		}

		bool CompileSignalPlan(
			const FTopology& Topology,
			std::vector<std::pair<FPortId, FPortId>>& OutPlan,
			FCompileError& OutError
		)
		{
			std::unordered_map<uint64_t, std::vector<std::pair<FPortId, FPortId>>> Outgoing;
			std::unordered_map<uint64_t, size_t> Indegree;
			for (const FEdgeId EdgeId : Topology.EdgeIds())
			{
				const FTopologyEdge* Edge = Topology.GetEdge(EdgeId);
				if (!Edge || Edge->Domain != EDomain::SignalScalar) { continue; }
				const FTopologyPort* Source = Topology.GetPort(Edge->SourcePort);
				const FTopologyPort* Target = Topology.GetPort(Edge->TargetPort);
				if (!Source || !Target) { continue; }
				Outgoing[Source->Owner.Raw()].emplace_back(Edge->SourcePort, Edge->TargetPort);
				++Indegree[Target->Owner.Raw()];
			}

			std::unordered_map<uint64_t, std::vector<std::pair<FPortId, FPortId>>> Routes;
			std::vector<FNodeId> SignalNodes;
			for (const FNodeId NodeId : Topology.NodeIds())
			{
				const FTopologyNode* Node = Topology.GetNode(NodeId);
				if (!Node || !Node->Kernel) { continue; }
				bool bAnySignal = false;
				for (const FPortId Port : Node->Ports)
				{
					if (IsSignalPort(Topology, Port))
					{
						bAnySignal = true;
						break;
					}
				}
				if (!bAnySignal) { continue; }
				SignalNodes.push_back(NodeId);

				std::vector<std::pair<FPortId, FPortId>> Mapped;
				for (const auto& [Input, Output] : Node->Kernel->SignalRoutes())
				{
					if (Input >= Node->Ports.size() || Output >= Node->Ports.size()) { continue; }
					const FPortId Source = Node->Ports[Input];
					const FPortId Target = Node->Ports[Output];
					if (IsSignalPort(Topology, Source) && IsSignalPort(Topology, Target))
					{
						Mapped.emplace_back(Source, Target);
					}
				}
				if (!Mapped.empty()) { Routes.emplace(NodeId.Raw(), std::move(Mapped)); }
			}

			std::deque<FNodeId> Queue;
			for (const FNodeId NodeId : SignalNodes)
			{
				if (Indegree.find(NodeId.Raw()) == Indegree.end()) { Queue.push_back(NodeId); }
			}

			std::vector<std::pair<FPortId, FPortId>> Plan;
			Plan.reserve(Topology.EdgeIds().size());
			std::unordered_set<uint64_t> Processed;
			while (!Queue.empty())
			{
				const FNodeId Node = Queue.front();
				Queue.pop_front();
				Processed.insert(Node.Raw());

				if (const auto RouteIt = Routes.find(Node.Raw()); RouteIt != Routes.end())
				{
					Plan.insert(Plan.end(), RouteIt->second.begin(), RouteIt->second.end());
				}

				const auto OutgoingIt = Outgoing.find(Node.Raw());
				if (OutgoingIt == Outgoing.end()) { continue; }
				for (const auto& [SourcePort, TargetPort] : OutgoingIt->second)
				{
					Plan.emplace_back(SourcePort, TargetPort);
					const FTopologyPort* Target = Topology.GetPort(TargetPort);
					if (!Target) { continue; }
					const auto IndegreeIt = Indegree.find(Target->Owner.Raw());
					if (IndegreeIt == Indegree.end()) { continue; }
					if (IndegreeIt->second > 0) { --IndegreeIt->second; }
					if (IndegreeIt->second == 0) { Queue.push_back(Target->Owner); }
				}
			}

			if (Processed.size() != SignalNodes.size())
			{
				std::vector<FPortId> CyclePorts;
				for (const FNodeId NodeId : SignalNodes)
				{
					if (Processed.find(NodeId.Raw()) != Processed.end()) { continue; }
					const FTopologyNode* Node = Topology.GetNode(NodeId);
					if (!Node) { continue; }
					for (const FPortId Port : Node->Ports)
					{
						if (IsSignalPort(Topology, Port)) { CyclePorts.push_back(Port); }
					}
				}
				FCompileError Error;
				Error.Kind = ECompileErrorKind::SignalCycle;
				Error.Ports = std::move(CyclePorts);
				return Fail(OutError, std::move(Error));
			}

			OutPlan = std::move(Plan);
			return true;
		}

		void CompileDrivetrainIslands(const FTopology& Topology, std::vector<FDrivetrainIsland>& OutIslands)
		{
			std::unordered_map<uint64_t, std::vector<FPortId>> Adjacency;
			for (const FEdgeId EdgeId : Topology.EdgeIds())
			{
				const FTopologyEdge* Edge = Topology.GetEdge(EdgeId);
				if (!Edge || Edge->Domain != EDomain::Rotational1D) { continue; }
				Adjacency[Edge->SourcePort.Raw()].push_back(Edge->TargetPort);
				Adjacency[Edge->TargetPort.Raw()].push_back(Edge->SourcePort);
			}

			for (const FNodeId NodeId : Topology.NodeIds())
			{
				const FTopologyNode* Node = Topology.GetNode(NodeId);
				if (!Node) { continue; }
				std::vector<FPortId> RotationalPorts;
				for (const FPortId Port : Node->Ports)
				{
					if (IsRotationalPort(Topology, Port)) { RotationalPorts.push_back(Port); }
				}
				if (RotationalPorts.empty()) { continue; }
				const FPortId First = RotationalPorts[0];
				for (size_t Index = 1; Index < RotationalPorts.size(); ++Index)
				{
					Adjacency[First.Raw()].push_back(RotationalPorts[Index]);
					Adjacency[RotationalPorts[Index].Raw()].push_back(First);
				}
			}

			std::unordered_set<uint64_t> Visited;
			std::vector<FDrivetrainIsland> Islands;
			for (const FPortId PortId : Topology.PortIds())
			{
				const FTopologyPort* Port = Topology.GetPort(PortId);
				if (!Port || Port->Desc.Domain != EDomain::Rotational1D || !Visited.insert(PortId.Raw()).second)
				{
					continue;
				}

				FDrivetrainIsland Island;
				std::vector<FPortId> Stack = {PortId};
				while (!Stack.empty())
				{
					const FPortId Current = Stack.back();
					Stack.pop_back();
					Island.PortValues.push_back(Current);

					const FTopologyPort* OwnerPort = Topology.GetPort(Current);
					if (OwnerPort && std::find(Island.NodeValues.begin(), Island.NodeValues.end(), OwnerPort->Owner) == Island.NodeValues.end())
					{
						Island.NodeValues.push_back(OwnerPort->Owner);
					}

					const auto AdjacencyIt = Adjacency.find(Current.Raw());
					if (AdjacencyIt == Adjacency.end()) { continue; }
					for (const FPortId Neighbor : AdjacencyIt->second)
					{
						if (Visited.insert(Neighbor.Raw()).second) { Stack.push_back(Neighbor); }
					}
				}
				Islands.push_back(std::move(Island));
			}

			std::unordered_map<uint64_t, size_t> IslandOf;
			for (size_t Index = 0; Index < Islands.size(); ++Index)
			{
				for (const FPortId Port : Islands[Index].PortValues)
				{
					IslandOf.emplace(Port.Raw(), Index);
				}
			}
			for (const FEdgeId EdgeId : Topology.EdgeIds())
			{
				const FTopologyEdge* Edge = Topology.GetEdge(EdgeId);
				if (!Edge || Edge->Domain != EDomain::Rotational1D) { continue; }
				const auto IslandIt = IslandOf.find(Edge->SourcePort.Raw());
				if (IslandIt == IslandOf.end()) { continue; }
				Islands[IslandIt->second].LinkValues.emplace_back(Edge->SourcePort, Edge->TargetPort);
			}

			OutIslands = std::move(Islands);
		}

		bool CompileSpatialTree(
			const FTopology& Topology,
			std::vector<FSpatialLink>& OutLinks,
			FCompileError& OutError
		)
		{
			FNodeId Root;
			bool bHasRoot = false;
			for (const FNodeId NodeId : Topology.NodeIds())
			{
				const FTopologyNode* Node = Topology.GetNode(NodeId);
				if (!Node || !Node->Kernel || !Node->Kernel->IsSpatialRoot()) { continue; }
				if (bHasRoot)
				{
					FCompileError Error;
					Error.Kind = ECompileErrorKind::MultipleSpatialRoots;
					Error.Node = NodeId;
					Error.First = Root;
					Error.Second = NodeId;
					return Fail(OutError, std::move(Error));
				}
				Root = NodeId;
				bHasRoot = true;
			}
			if (!bHasRoot)
			{
				for (const FEdgeId EdgeId : Topology.EdgeIds())
				{
					const FTopologyEdge* Edge = Topology.GetEdge(EdgeId);
					if (Edge && Edge->Domain == EDomain::Spatial6DoF)
					{
						FCompileError Error;
						Error.Kind = ECompileErrorKind::SpatialDisconnected;
						Error.Ports = {Edge->SourcePort, Edge->TargetPort};
						return Fail(OutError, std::move(Error));
					}
				}
				OutLinks.clear();
				return true;
			}

			std::unordered_map<uint64_t, std::vector<std::pair<FPortId, FEdgeId>>> Adjacency;
			for (const FEdgeId EdgeId : Topology.EdgeIds())
			{
				const FTopologyEdge* Edge = Topology.GetEdge(EdgeId);
				if (!Edge || Edge->Domain != EDomain::Spatial6DoF) { continue; }
				Adjacency[Edge->SourcePort.Raw()].emplace_back(Edge->TargetPort, Edge->Id);
				Adjacency[Edge->TargetPort.Raw()].emplace_back(Edge->SourcePort, Edge->Id);
			}

			std::unordered_set<uint64_t> VisitedNodes;
			std::unordered_set<uint64_t> VisitedEdges;
			std::deque<std::pair<FNodeId, FFrame>> Queue;
			std::vector<FSpatialLink> Links;
			VisitedNodes.insert(Root.Raw());
			Queue.emplace_back(Root, FFrame::Identity());

			while (!Queue.empty())
			{
				const FNodeId Parent = Queue.front().first;
				const FFrame ParentPose = Queue.front().second;
				Queue.pop_front();
				const FTopologyNode* Node = Topology.GetNode(Parent);
				if (!Node || !Node->Kernel) { continue; }

				for (const FPortId Port : Node->Ports)
				{
					const auto AdjacencyIt = Adjacency.find(Port.Raw());
					if (AdjacencyIt == Adjacency.end()) { continue; }
					for (const auto& [Neighbor, EdgeId] : AdjacencyIt->second)
					{
						if (!VisitedEdges.insert(EdgeId.Raw()).second) { continue; }
						const FTopologyPort* NeighborPort = Topology.GetPort(Neighbor);
						if (!NeighborPort) { continue; }
						const FNodeId Child = NeighborPort->Owner;
						if (!VisitedNodes.insert(Child.Raw()).second)
						{
							FCompileError Error;
							Error.Kind = ECompileErrorKind::SpatialCycle;
							Error.Ports = {Port, Neighbor};
							return Fail(OutError, std::move(Error));
						}

						const FTopologyNode* ChildNode = Topology.GetNode(Child);
						if (!ChildNode || !ChildNode->Kernel) { continue; }

						const FFrame ChildPose = ChildNode->LocalTransform;
						const FFrame RestPose = ParentPose.Inverse().Then(ChildPose);
						const FFrame PoseInRoot = ChildPose;

						std::optional<FPortId> ControlPort;
						const std::optional<size_t> ControlIndex = ChildNode->Kernel->SpatialControlPort();
						if (ControlIndex && *ControlIndex < ChildNode->Ports.size())
						{
							ControlPort = ChildNode->Ports[*ControlIndex];
						}

						FSpatialLink Link;
						Link.Parent = Parent;
						Link.Child = Child;
						Link.Joint = ChildNode->Kernel->SpatialJoint();
						Link.ControlPort = ControlPort;
						Link.RestPose = RestPose;
						Link.PoseInRoot = PoseInRoot;
						Links.push_back(Link);
						Queue.emplace_back(Child, PoseInRoot);
					}
				}
			}

			for (const FEdgeId EdgeId : Topology.EdgeIds())
			{
				const FTopologyEdge* Edge = Topology.GetEdge(EdgeId);
				if (Edge && Edge->Domain == EDomain::Spatial6DoF && VisitedEdges.find(EdgeId.Raw()) == VisitedEdges.end())
				{
					FCompileError Error;
					Error.Kind = ECompileErrorKind::SpatialDisconnected;
					Error.Ports = {Edge->SourcePort, Edge->TargetPort};
					return Fail(OutError, std::move(Error));
				}
			}

			OutLinks = std::move(Links);
			return true;
		}

		bool CompileModules(
			const FTopology& Topology,
			std::vector<FCompiledModule>& OutModules,
			FCompileError& OutError
		)
		{
			std::unordered_map<uint64_t, FNodeId> SeenStable;
			std::vector<FCompiledModule> Modules;
			for (const FNodeId NodeId : Topology.NodeIds())
			{
				const FTopologyNode* Node = Topology.GetNode(NodeId);
				if (!Node || !Node->Kernel) { continue; }

				const uint64_t StableId = Node->StableModuleId;
				if (StableId != 0)
				{
					const auto SeenIt = SeenStable.find(StableId);
					if (SeenIt != SeenStable.end())
					{
						FCompileError Error;
						Error.Kind = ECompileErrorKind::DuplicateStableId;
						Error.StableId = StableId;
						Error.First = SeenIt->second;
						Error.Second = NodeId;
						return Fail(OutError, std::move(Error));
					}
					SeenStable.emplace(StableId, NodeId);
				}

				FCompiledModule Module;
				Module.Node = NodeId;
				Module.StableModuleId = StableId;
				Module.Ports = Node->Ports;
				Modules.push_back(std::move(Module));
			}

			std::stable_sort(Modules.begin(), Modules.end(), [](const FCompiledModule& Left, const FCompiledModule& Right)
			{
				if (Left.StableModuleId != Right.StableModuleId)
				{
					return Left.StableModuleId < Right.StableModuleId;
				}
				return Left.Node.Raw() < Right.Node.Raw();
			});
			OutModules = std::move(Modules);
			return true;
		}
	}

	std::string FCompileError::ToString() const
	{
		std::ostringstream Stream;
		switch (Kind)
		{
		case ECompileErrorKind::SignalCycle:
			Stream << "信号域存在有向环，未能排序的端口：" << PortListText(Ports);
			break;
		case ECompileErrorKind::SpatialCycle:
			Stream << "空间域存在环，无法展开为运动学树：" << PortListText(Ports);
			break;
		case ECompileErrorKind::SpatialDisconnected:
			Stream << "空间连接未连接到根节点：" << PortListText(Ports);
			break;
		case ECompileErrorKind::MultipleSpatialRoots:
			Stream << "存在多个空间根节点：" << NodeText(First) << " 与 " << NodeText(Second);
			break;
		case ECompileErrorKind::DuplicateStableId:
			Stream << "稳定 ID " << StableId << " 重复：" << NodeText(First) << " 与 " << NodeText(Second);
			break;
		case ECompileErrorKind::UnknownCapability:
			Stream << "模块所需宿主能力缺失：" << NodeText(Node)
				<< " 缺失能力位 " << MissingCapabilities;
			if (!StableKey.empty()) { Stream << " 键 " << StableKey; }
			break;
		case ECompileErrorKind::DomainMismatch:
			Stream << "端口域与边语义不匹配：" << PortListText(Ports);
			if (!StableKey.empty()) { Stream << " 键 " << StableKey; }
			break;
		case ECompileErrorKind::CapacityExceeded:
			Stream << "端口连接数超过声明容量：" << PortListText(Ports);
			if (!StableKey.empty()) { Stream << " 键 " << StableKey; }
			break;
		case ECompileErrorKind::UnknownPort:
			Stream << "引用的节点或端口不存在：" << PortListText(Ports) << " " << NodeText(Node);
			if (!StableKey.empty()) { Stream << " 键 " << StableKey; }
			break;
		case ECompileErrorKind::None:
		default:
			break;
		}
		if (!Detail.empty())
		{
			if (Stream.tellp() > 0) { Stream << "；"; }
			Stream << "详情：" << Detail;
		}
		return Stream.str();
	}

	void FCompiledVehicle::SyncSignals(FPortPayloads& Payloads) const
	{
		for (const auto& [Source, Target] : SignalPlanValues)
		{
			const FPortPayload* Payload = Payloads.Find(Source);
			if (Payload && Payload->Domain == EDomain::SignalScalar)
			{
				Payloads.Write(Target, FPortPayload::MakeSignal(Payload->Signal));
			}
		}
	}

	bool Compile(const FTopology& Topology, FCompiledVehicle& OutCompiled, FCompileError* OutError)
	{
		return CompileWithCapabilities(Topology, 0, OutCompiled, OutError);
	}

	bool CompileWithCapabilities(
		const FTopology& Topology,
		const uint64_t Capabilities,
		FCompiledVehicle& OutCompiled,
		FCompileError* OutError
	)
	{
		(void)Capabilities;
		FCompiledVehicle Result;
		FCompileError Error;

		if (!CompileSignalPlan(Topology, Result.SignalPlanValues, Error))
		{
			if (OutError) { *OutError = std::move(Error); }
			return false;
		}
		CompileDrivetrainIslands(Topology, Result.DrivetrainIslandValues);
		if (!CompileModules(Topology, Result.ModuleValues, Error))
		{
			if (OutError) { *OutError = std::move(Error); }
			return false;
		}
		if (!CompileSpatialTree(Topology, Result.SpatialLinkValues, Error))
		{
			if (OutError) { *OutError = std::move(Error); }
			return false;
		}

		OutCompiled = std::move(Result);
		if (OutError) { *OutError = FCompileError{}; }
		return true;
	}
}
