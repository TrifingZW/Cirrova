#include "CirrovaContainerCompiler.h"

#include "CirrovaContainerUnit.h"

#include <algorithm>
#include <deque>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

namespace CirrovaContainer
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

		std::string ModeListText(const std::vector<uint32_t>& ModeIds)
		{
			std::ostringstream Stream;
			Stream << "[";
			for (size_t Index = 0; Index < ModeIds.size(); ++Index)
			{
				if (Index > 0) { Stream << ", "; }
				Stream << ModeIds[Index];
			}
			Stream << "]";
			return Stream.str();
		}

		bool Fail(FCompileError& Error, FCompileError&& NewError)
		{
			Error = std::move(NewError);
			return false;
		}

		bool ContainsPort(const std::vector<size_t>& Connected, const size_t Port)
		{
			return std::find(Connected.begin(), Connected.end(), Port) != Connected.end();
		}

		bool IsSignalPort(const FGraph& Graph, const FPortId Port)
		{
			const FPort* Entry = Graph.GetPort(Port);
			return Entry != nullptr && Entry->Desc.Domain == EDomain::SignalScalar;
		}

		bool IsRotationalPort(const FGraph& Graph, const FPortId Port)
		{
			const FPort* Entry = Graph.GetPort(Port);
			return Entry != nullptr && Entry->Desc.Domain == EDomain::Rotational1D;
		}

		bool CompileSignalPlan(
			const FGraph& Graph,
			std::vector<std::pair<FPortId, FPortId>>& OutPlan,
			FCompileError& OutError
		)
		{
			std::unordered_map<uint64_t, std::vector<std::pair<FPortId, FPortId>>> Outgoing;
			std::unordered_map<uint64_t, size_t> Indegree;
			for (const FEdgeId EdgeId : Graph.EdgeIds())
			{
				const FEdge* Edge = Graph.GetEdge(EdgeId);
				if (!Edge || Edge->Domain != EDomain::SignalScalar) { continue; }
				const FPort* Source = Graph.GetPort(Edge->SourcePort);
				const FPort* Target = Graph.GetPort(Edge->TargetPort);
				if (!Source || !Target) { continue; }
				Outgoing[Source->Owner.Raw()].emplace_back(Edge->SourcePort, Edge->TargetPort);
				++Indegree[Target->Owner.Raw()];
			}

			std::unordered_map<uint64_t, std::vector<std::pair<FPortId, FPortId>>> Routes;
			std::vector<FNodeId> SignalUnits;
			for (const FNodeId NodeId : Graph.NodeIds())
			{
				const FNode* Node = Graph.GetNode(NodeId);
				if (!Node || !Node->Unit) { continue; }
				bool bAnySignal = false;
				for (const FPortId Port : Node->Ports)
				{
					if (IsSignalPort(Graph, Port))
					{
						bAnySignal = true;
						break;
					}
				}
				if (!bAnySignal) { continue; }
				SignalUnits.push_back(NodeId);

				std::vector<std::pair<FPortId, FPortId>> Mapped;
				for (const auto& [Input, Output] : Node->Unit->SignalRoutes())
				{
					if (Input >= Node->Ports.size() || Output >= Node->Ports.size()) { continue; }
					const FPortId Source = Node->Ports[Input];
					const FPortId Target = Node->Ports[Output];
					if (IsSignalPort(Graph, Source) && IsSignalPort(Graph, Target))
					{
						Mapped.emplace_back(Source, Target);
					}
				}
				if (!Mapped.empty()) { Routes.emplace(NodeId.Raw(), std::move(Mapped)); }
			}

			std::deque<FNodeId> Queue;
			for (const FNodeId NodeId : SignalUnits)
			{
				if (Indegree.find(NodeId.Raw()) == Indegree.end()) { Queue.push_back(NodeId); }
			}

			std::vector<std::pair<FPortId, FPortId>> Plan;
			Plan.reserve(Graph.EdgeIds().size());
			std::unordered_set<uint64_t> Processed;
			while (!Queue.empty())
			{
				const FNodeId Unit = Queue.front();
				Queue.pop_front();
				Processed.insert(Unit.Raw());

				if (const auto RouteIt = Routes.find(Unit.Raw()); RouteIt != Routes.end())
				{
					Plan.insert(Plan.end(), RouteIt->second.begin(), RouteIt->second.end());
				}

				const auto OutgoingIt = Outgoing.find(Unit.Raw());
				if (OutgoingIt == Outgoing.end()) { continue; }
				for (const auto& [SourcePort, TargetPort] : OutgoingIt->second)
				{
					Plan.emplace_back(SourcePort, TargetPort);
					const FPort* Target = Graph.GetPort(TargetPort);
					if (!Target) { continue; }
					const auto IndegreeIt = Indegree.find(Target->Owner.Raw());
					if (IndegreeIt == Indegree.end()) { continue; }
					if (IndegreeIt->second > 0) { --IndegreeIt->second; }
					if (IndegreeIt->second == 0) { Queue.push_back(Target->Owner); }
				}
			}

			if (Processed.size() != SignalUnits.size())
			{
				std::vector<FPortId> CyclePorts;
				for (const FNodeId NodeId : SignalUnits)
				{
					if (Processed.find(NodeId.Raw()) != Processed.end()) { continue; }
					const FNode* Node = Graph.GetNode(NodeId);
					if (!Node) { continue; }
					for (const FPortId Port : Node->Ports)
					{
						if (IsSignalPort(Graph, Port)) { CyclePorts.push_back(Port); }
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

		void CompileDrivetrainIslands(const FGraph& Graph, std::vector<FDrivetrainIsland>& OutIslands)
		{
			std::unordered_map<uint64_t, std::vector<FPortId>> Adjacency;
			for (const FEdgeId EdgeId : Graph.EdgeIds())
			{
				const FEdge* Edge = Graph.GetEdge(EdgeId);
				if (!Edge || Edge->Domain != EDomain::Rotational1D) { continue; }
				Adjacency[Edge->SourcePort.Raw()].push_back(Edge->TargetPort);
				Adjacency[Edge->TargetPort.Raw()].push_back(Edge->SourcePort);
			}

			for (const FNodeId NodeId : Graph.NodeIds())
			{
				const FNode* Node = Graph.GetNode(NodeId);
				if (!Node) { continue; }
				std::vector<FPortId> RotationalPorts;
				for (const FPortId Port : Node->Ports)
				{
					if (IsRotationalPort(Graph, Port)) { RotationalPorts.push_back(Port); }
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
			for (const FPortId PortId : Graph.PortIds())
			{
				const FPort* Port = Graph.GetPort(PortId);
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

					const FPort* OwnerPort = Graph.GetPort(Current);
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
			for (const FEdgeId EdgeId : Graph.EdgeIds())
			{
				const FEdge* Edge = Graph.GetEdge(EdgeId);
				if (!Edge || Edge->Domain != EDomain::Rotational1D) { continue; }
				const auto IslandIt = IslandOf.find(Edge->SourcePort.Raw());
				if (IslandIt == IslandOf.end()) { continue; }
				Islands[IslandIt->second].LinkValues.emplace_back(Edge->SourcePort, Edge->TargetPort);
			}

			OutIslands = std::move(Islands);
		}

		bool CompileSpatialTree(
			const FGraph& Graph,
			std::vector<FSpatialLink>& OutLinks,
			FCompileError& OutError
		)
		{
			FNodeId Root;
			bool bHasRoot = false;
			for (const FNodeId NodeId : Graph.NodeIds())
			{
				const FNode* Node = Graph.GetNode(NodeId);
				if (Node && Node->Unit && Node->Unit->IsSpatialRoot())
				{
					Root = NodeId;
					bHasRoot = true;
					break;
				}
			}
			if (!bHasRoot)
			{
				for (const FEdgeId EdgeId : Graph.EdgeIds())
				{
					const FEdge* Edge = Graph.GetEdge(EdgeId);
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

			std::unordered_map<uint64_t, FNodeId> Owners;
			for (const FPortId PortId : Graph.PortIds())
			{
				const FPort* Port = Graph.GetPort(PortId);
				if (Port && Port->Desc.Domain == EDomain::Spatial6DoF) { Owners.emplace(PortId.Raw(), Port->Owner); }
			}

			std::unordered_map<uint64_t, std::vector<std::pair<FPortId, FEdgeId>>> Adjacency;
			for (const FEdgeId EdgeId : Graph.EdgeIds())
			{
				const FEdge* Edge = Graph.GetEdge(EdgeId);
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
				const FNode* Node = Graph.GetNode(Parent);
				if (!Node || !Node->Unit) { continue; }

				for (size_t ParentIndex = 0; ParentIndex < Node->Ports.size(); ++ParentIndex)
				{
					const FPortId Port = Node->Ports[ParentIndex];
					const auto AdjacencyIt = Adjacency.find(Port.Raw());
					if (AdjacencyIt == Adjacency.end()) { continue; }
					for (const auto& [Neighbor, EdgeId] : AdjacencyIt->second)
					{
						if (!VisitedEdges.insert(EdgeId.Raw()).second) { continue; }
						const auto OwnerIt = Owners.find(Neighbor.Raw());
						if (OwnerIt == Owners.end()) { continue; }
						const FNodeId Child = OwnerIt->second;
						if (!VisitedNodes.insert(Child.Raw()).second)
						{
							FCompileError Error;
							Error.Kind = ECompileErrorKind::SpatialCycle;
							Error.Ports = {Port, Neighbor};
							return Fail(OutError, std::move(Error));
						}

						const FNode* ChildNode = Graph.GetNode(Child);
						if (!ChildNode || !ChildNode->Unit) { continue; }
						size_t ChildIndex = ChildNode->Ports.size();
						for (size_t Index = 0; Index < ChildNode->Ports.size(); ++Index)
						{
							if (ChildNode->Ports[Index] == Neighbor)
							{
								ChildIndex = Index;
								break;
							}
						}
						if (ChildIndex >= ChildNode->Ports.size()) { continue; }

						const std::optional<FFrame> ParentMount = Node->Unit->PortMount(ParentIndex);
						const std::optional<FFrame> ChildMount = ChildNode->Unit->PortMount(ChildIndex);
						const FFrame ParentMountFrame = ParentMount ? *ParentMount : FFrame::Identity();
						const FFrame ChildMountFrame = ChildMount ? *ChildMount : FFrame::Identity();
						const FFrame RestPose = ParentMountFrame.Then(ChildMountFrame.Inverse());
						const FFrame PoseInRoot = ParentPose.Then(RestPose);

						std::optional<FPortId> ControlPort;
						const std::optional<size_t> ControlIndex = ChildNode->Unit->SpatialControlPort();
						if (ControlIndex && *ControlIndex < ChildNode->Ports.size())
						{
							ControlPort = ChildNode->Ports[*ControlIndex];
						}

						FSpatialLink Link;
						Link.Parent = Parent;
						Link.Child = Child;
						Link.Joint = ChildNode->Unit->SpatialJoint();
						Link.ControlPort = ControlPort;
						Link.RestPose = RestPose;
						Link.PoseInRoot = PoseInRoot;
						Links.push_back(Link);
						Queue.emplace_back(Child, PoseInRoot);
					}
				}
			}

			for (const FEdgeId EdgeId : Graph.EdgeIds())
			{
				const FEdge* Edge = Graph.GetEdge(EdgeId);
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

		bool ResolveMode(
			const FGraph& Graph,
			const FNodeId NodeId,
			const std::vector<FPortId>& Ports,
			FModuleMetadata& Metadata,
			const std::vector<FExecutionModeDesc>& Modes,
			const uint64_t Capabilities,
			uint32_t& OutModeId,
			uint32_t& OutClassMask,
			FCompileError& OutError
		)
		{
			std::vector<size_t> Connected;
			for (size_t Index = 0; Index < Ports.size(); ++Index)
			{
				const FPort* Port = Graph.GetPort(Ports[Index]);
				if (Port && !Port->ConnectedEdges.empty()) { Connected.push_back(Index); }
			}

			// 完全未接线的模块保持惰性：不参与模式解析，沿用声明执行类别。
			if (Connected.empty())
			{
				OutModeId = 0;
				OutClassMask = ExecutionClassBit(Metadata.ExecutionClass);
				OutError = FCompileError{};
				return true;
			}

			std::vector<const FExecutionModeDesc*> Candidates;
			std::vector<const FExecutionModeDesc*> CapabilityBlocked;
			uint64_t MissingCapabilities = 0;
			for (const FExecutionModeDesc& Mode : Modes)
			{
				bool bPortOk = true;
				for (const uint32_t Port : Mode.RequiredPorts)
				{
					if (!ContainsPort(Connected, Port))
					{
						bPortOk = false;
						break;
					}
				}
				if (!bPortOk) { continue; }
				for (const uint32_t Port : Mode.ForbiddenPorts)
				{
					if (ContainsPort(Connected, Port))
					{
						bPortOk = false;
						break;
					}
				}
				if (!bPortOk) { continue; }

				const uint64_t Missing = Mode.RequiredCapabilities & ~Capabilities;
				if (Missing != 0)
				{
					CapabilityBlocked.push_back(&Mode);
					MissingCapabilities |= Missing;
					continue;
				}
				Candidates.push_back(&Mode);
			}

			if (Candidates.empty())
			{
				FCompileError Error;
				Error.Node = NodeId;
				Error.ModuleType = Metadata.ModuleType;
				if (!CapabilityBlocked.empty())
				{
					Error.Kind = ECompileErrorKind::UnknownCapability;
					Error.MissingCapabilities = MissingCapabilities;
					for (const FExecutionModeDesc* Mode : CapabilityBlocked) { Error.ModeIds.push_back(Mode->ModeId); }
				}
				else
				{
					Error.Kind = ECompileErrorKind::ModeUnresolved;
					for (const FExecutionModeDesc& Mode : Modes) { Error.ModeIds.push_back(Mode.ModeId); }
				}
				return Fail(OutError, std::move(Error));
			}

			size_t MaxSpecificity = 0;
			for (const FExecutionModeDesc* Mode : Candidates)
			{
				MaxSpecificity = std::max(MaxSpecificity, Mode->RequiredPorts.size());
			}
			std::vector<const FExecutionModeDesc*> TopSpecificity;
			for (const FExecutionModeDesc* Mode : Candidates)
			{
				if (Mode->RequiredPorts.size() == MaxSpecificity) { TopSpecificity.push_back(Mode); }
			}
			int32_t MaxPriority = TopSpecificity.front()->Priority;
			for (const FExecutionModeDesc* Mode : TopSpecificity)
			{
				MaxPriority = std::max(MaxPriority, Mode->Priority);
			}
			std::vector<const FExecutionModeDesc*> Tied;
			for (const FExecutionModeDesc* Mode : TopSpecificity)
			{
				if (Mode->Priority == MaxPriority) { Tied.push_back(Mode); }
			}
			if (Tied.size() > 1)
			{
				FCompileError Error;
				Error.Kind = ECompileErrorKind::ModeAmbiguous;
				Error.Node = NodeId;
				Error.ModuleType = Metadata.ModuleType;
				for (const FExecutionModeDesc* Mode : Tied) { Error.ModeIds.push_back(Mode->ModeId); }
				return Fail(OutError, std::move(Error));
			}

			const FExecutionModeDesc& Mode = *Tied[0];
			uint32_t BitIndex = 32;
			for (uint32_t Bit = 0; Bit < 32; ++Bit)
			{
				if ((Mode.ClassMask & (1u << Bit)) != 0)
				{
					BitIndex = Bit;
					break;
				}
			}
			if (BitIndex > 7)
			{
				FCompileError Error;
				Error.Kind = ECompileErrorKind::ModeUnresolved;
				Error.Node = NodeId;
				Error.ModuleType = Metadata.ModuleType;
				Error.ModeIds = {Mode.ModeId};
				return Fail(OutError, std::move(Error));
			}

			Metadata.ExecutionClass = static_cast<EExecutionClass>(BitIndex);
			OutModeId = Mode.ModeId;
			OutClassMask = Mode.ClassMask;
			OutError = FCompileError{};
			return true;
		}

		bool CompileModules(
			const FGraph& Graph,
			const uint64_t Capabilities,
			std::vector<FCompiledModule>& OutModules,
			FCompileError& OutError
		)
		{
			std::unordered_map<uint64_t, FNodeId> SeenStable;
			std::vector<FCompiledModule> Modules;
			for (const FNodeId NodeId : Graph.NodeIds())
			{
				const FNode* Node = Graph.GetNode(NodeId);
				if (!Node || !Node->Unit) { continue; }
				const std::optional<FModuleMetadata> MetadataOpt = Node->Unit->ModuleMetadata();
				if (!MetadataOpt) { continue; }
				FModuleMetadata Metadata = *MetadataOpt;

				if (Metadata.StableId != 0)
				{
					const auto SeenIt = SeenStable.find(Metadata.StableId);
					if (SeenIt != SeenStable.end())
					{
						FCompileError Error;
						Error.Kind = ECompileErrorKind::DuplicateStableId;
						Error.StableId = Metadata.StableId;
						Error.First = SeenIt->second;
						Error.Second = NodeId;
						return Fail(OutError, std::move(Error));
					}
					SeenStable.emplace(Metadata.StableId, NodeId);
				}

				const std::vector<FExecutionModeDesc> Modes = Node->Unit->ModuleModes();
				FCompiledModule Module;
				Module.Node = NodeId;
				Module.Metadata = Metadata;
				Module.Ports = Node->Ports;
				if (Modes.empty())
				{
					Module.ModeId = 0;
					Module.ClassMask = ExecutionClassBit(Metadata.ExecutionClass);
				}
				else
				{
					uint32_t ModeId = 0;
					uint32_t ClassMask = 0;
					if (!ResolveMode(Graph, NodeId, Node->Ports, Metadata, Modes, Capabilities, ModeId, ClassMask, OutError))
					{
						return false;
					}
					Module.Metadata = Metadata;
					Module.ModeId = ModeId;
					Module.ClassMask = ClassMask;
				}
				Modules.push_back(std::move(Module));
			}

			std::stable_sort(Modules.begin(), Modules.end(), [](const FCompiledModule& Left, const FCompiledModule& Right)
			{
				if (Left.Metadata.StableId != Right.Metadata.StableId)
				{
					return Left.Metadata.StableId < Right.Metadata.StableId;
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
		case ECompileErrorKind::ModeUnresolved:
			Stream << "模块执行模式无法解析：" << NodeText(Node) << " 类型 " << ModuleType
				<< " 候选模式 " << ModeListText(ModeIds);
			break;
		case ECompileErrorKind::ModeAmbiguous:
			Stream << "模块执行模式存在歧义：" << NodeText(Node) << " 类型 " << ModuleType
				<< " 候选模式 " << ModeListText(ModeIds);
			break;
		case ECompileErrorKind::DuplicateStableId:
			Stream << "稳定 ID " << StableId << " 重复：" << NodeText(First) << " 与 " << NodeText(Second);
			break;
		case ECompileErrorKind::UnknownCapability:
			Stream << "模块执行模式所需宿主能力缺失：" << NodeText(Node) << " 类型 " << ModuleType
				<< " 缺失能力位 " << MissingCapabilities << " 模式 " << ModeListText(ModeIds);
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

	bool Compile(const FGraph& Graph, FCompiledVehicle& OutCompiled, FCompileError* OutError)
	{
		return CompileWithCapabilities(Graph, 0, OutCompiled, OutError);
	}

	bool CompileWithCapabilities(
		const FGraph& Graph,
		const uint64_t Capabilities,
		FCompiledVehicle& OutCompiled,
		FCompileError* OutError
	)
	{
		FCompiledVehicle Result;
		FCompileError Error;

		if (!CompileSignalPlan(Graph, Result.SignalPlanValues, Error))
		{
			if (OutError) { *OutError = std::move(Error); }
			return false;
		}
		CompileDrivetrainIslands(Graph, Result.DrivetrainIslandValues);
		if (!CompileSpatialTree(Graph, Result.SpatialLinkValues, Error))
		{
			if (OutError) { *OutError = std::move(Error); }
			return false;
		}
		if (!CompileModules(Graph, Capabilities, Result.ModuleValues, Error))
		{
			if (OutError) { *OutError = std::move(Error); }
			return false;
		}

		OutCompiled = std::move(Result);
		if (OutError) { *OutError = FCompileError{}; }
		return true;
	}
}
