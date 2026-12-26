#include "CirrovaContainerSolver1D.h"

#include "CirrovaContainerUnit.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace CirrovaContainer
{
	namespace Detail
	{
		namespace
		{
			constexpr size_t ConstraintIterations = 16;

			using FRotationGraph = std::unordered_map<uint64_t, std::vector<std::pair<FPortId, float>>>;

			struct FBody
			{
				std::vector<std::pair<FPortId, float>> Ports;
				float Inertia = 0.0f;
				float AngularVelocity = 0.0f;
			};

			struct FConstraintRow
			{
				std::vector<std::pair<size_t, float>> Terms;
				float Lower = 0.0f;
				float Upper = 0.0f;
				float Accumulated = 0.0f;
			};

			struct FBodiesResult
			{
				std::vector<FBody> Bodies;
				std::unordered_map<uint64_t, std::pair<size_t, float>> PortBody;
			};

			bool IsRotational(const FGraph& Graph, const FPortId Port)
			{
				const FPort* Entry = Graph.GetPort(Port);
				return Entry != nullptr && Entry->Desc.Domain == EDomain::Rotational1D;
			}

			FPortId FirstRotationalPort(const FGraph& Graph, const std::vector<FPortId>& Ports)
			{
				for (const FPortId Port : Ports)
				{
					if (IsRotational(Graph, Port)) { return Port; }
				}
				return FPortId{};
			}

			float ReadAngularVelocity(const FPortPayloads& Payloads, const FPortId Port)
			{
				const FPortPayload* Payload = Payloads.Find(Port);
				if (Payload && Payload->Domain == EDomain::Rotational1D && std::isfinite(Payload->AngularVelocity))
				{
					return Payload->AngularVelocity;
				}
				return 0.0f;
			}

			void Link(FRotationGraph& Graph, const FPortId Source, const FPortId Target, const float Ratio)
			{
				if (!std::isfinite(Ratio) || Ratio == 0.0f) { return; }
				const float Inverse = 1.0f / Ratio;
				if (!std::isfinite(Inverse)) { return; }
				Graph[Source.Raw()].emplace_back(Target, Ratio);
				Graph[Target.Raw()].emplace_back(Source, Inverse);
			}

			FRotationGraph BuildRotationGraph(
				const FGraph& Graph,
				const FDrivetrainIsland& Island,
				const FPortPayloads& Payloads
			)
			{
				FRotationGraph RotationGraph;
				for (const auto& [Source, Target] : Island.Links())
				{
					Link(RotationGraph, Source, Target, 1.0f);
				}

				for (const FNodeId NodeId : Island.Nodes())
				{
					const FNode* Node = Graph.GetNode(NodeId);
					if (!Node || !Node->Unit) { continue; }
					const FPortId Anchor = FirstRotationalPort(Graph, Node->Ports);
					if (!Anchor.IsValid()) { continue; }

					const FUnitContext Context(Node->Ports, Payloads);
					const FRotationalCoupling Coupling = Node->Unit->RotationalCoupling(Context);
					if (Coupling.Kind == FRotationalCoupling::EKind::Rigid)
					{
						for (const FPortId Port : Node->Ports)
						{
							if (Port != Anchor && IsRotational(Graph, Port))
							{
								Link(RotationGraph, Anchor, Port, 1.0f);
							}
						}
					}
					else if (Coupling.Kind == FRotationalCoupling::EKind::Ratios)
					{
						for (const auto& [Index, Ratio] : Coupling.Ratios)
						{
							if (Ratio == 0.0f || !std::isfinite(Ratio)) { continue; }
							if (Index >= Node->Ports.size()) { continue; }
							const FPortId Port = Node->Ports[Index];
							if (Port == Anchor || !IsRotational(Graph, Port)) { continue; }
							Link(RotationGraph, Anchor, Port, Ratio);
						}
					}
				}
				return RotationGraph;
			}

			FBodiesResult BuildBodies(
				const FDrivetrainIsland& Island,
				const FRotationGraph& RotationGraph,
				const FPortPayloads& Payloads
			)
			{
				FBodiesResult Result;
				std::unordered_set<uint64_t> Visited;

				for (const FPortId Start : Island.Ports())
				{
					if (!Visited.insert(Start.Raw()).second) { continue; }

					std::unordered_map<uint64_t, float> Ratios;
					Ratios[Start.Raw()] = 1.0f;
					std::vector<FPortId> Component = {Start};
					std::vector<FPortId> Stack = {Start};
					while (!Stack.empty())
					{
						const FPortId Current = Stack.back();
						Stack.pop_back();
						const auto RatioIt = Ratios.find(Current.Raw());
						if (RatioIt == Ratios.end()) { continue; }
						const float CurrentRatio = RatioIt->second;

						const auto NeighborsIt = RotationGraph.find(Current.Raw());
						if (NeighborsIt == RotationGraph.end()) { continue; }
						for (const auto& [Neighbor, Factor] : NeighborsIt->second)
						{
							if (Visited.find(Neighbor.Raw()) != Visited.end()) { continue; }
							const float NextRatio = CurrentRatio * Factor;
							if (!std::isfinite(NextRatio)) { continue; }
							Visited.insert(Neighbor.Raw());
							Ratios[Neighbor.Raw()] = NextRatio;
							Component.push_back(Neighbor);
							Stack.push_back(Neighbor);
						}
					}

					const size_t BodyIndex = Result.Bodies.size();
					FBody Body;
					Body.AngularVelocity = ReadAngularVelocity(Payloads, Start);
					for (const FPortId Port : Component)
					{
						const auto PortRatioIt = Ratios.find(Port.Raw());
						const float Ratio = PortRatioIt == Ratios.end() ? 1.0f : PortRatioIt->second;
						Body.Ports.emplace_back(Port, Ratio);
						Result.PortBody.emplace(Port.Raw(), std::make_pair(BodyIndex, Ratio));
					}
					Result.Bodies.push_back(std::move(Body));
				}

				return Result;
			}

			void CollectInertia(
				const FGraph& Graph,
				const FDrivetrainIsland& Island,
				const std::unordered_map<uint64_t, std::pair<size_t, float>>& PortBody,
				std::vector<FBody>& Bodies
			)
			{
				for (const FNodeId NodeId : Island.Nodes())
				{
					const FNode* Node = Graph.GetNode(NodeId);
					if (!Node || !Node->Unit) { continue; }
					const std::pair<size_t, float>* Found = nullptr;
					for (const FPortId Port : Node->Ports)
					{
						const auto It = PortBody.find(Port.Raw());
						if (It != PortBody.end())
						{
							Found = &It->second;
							break;
						}
					}
					if (!Found) { continue; }

					const float Inertia = Node->Unit->RotationalInertia();
					const float Contribution = Inertia * Found->second * Found->second;
					if (std::isfinite(Contribution) && Contribution > 0.0f)
					{
						Bodies[Found->first].Inertia += Contribution;
					}
				}
			}

			void ApplyExternalTorques(
				const FGraph& Graph,
				const FDrivetrainIsland& Island,
				const FPortPayloads& Payloads,
				const std::unordered_map<uint64_t, std::pair<size_t, float>>& PortBody,
				std::vector<FBody>& Bodies,
				const float DeltaTime
			)
			{
				std::vector<float> DriveImpulse(Bodies.size(), 0.0f);
				for (const FNodeId NodeId : Island.Nodes())
				{
					const FNode* Node = Graph.GetNode(NodeId);
					if (!Node || !Node->Unit) { continue; }
					const FUnitContext Context(Node->Ports, Payloads);
					for (size_t Index = 0; Index < Node->Ports.size(); ++Index)
					{
						const FPortId Port = Node->Ports[Index];
						const auto BodyIt = PortBody.find(Port.Raw());
						if (BodyIt == PortBody.end()) { continue; }
						const size_t BodyIndex = BodyIt->second.first;
						const float Ratio = BodyIt->second.second;

						const float Torque = Node->Unit->PortTorque(Context, Index) * Ratio;
						if (std::isfinite(Torque)) { DriveImpulse[BodyIndex] += Torque * DeltaTime; }

						const FPortPayload* Payload = Payloads.Find(Port);
						if (Payload && Payload->Domain == EDomain::Rotational1D && std::isfinite(Payload->Torque))
						{
							DriveImpulse[BodyIndex] += Payload->Torque * Ratio * DeltaTime;
						}
					}
				}
				for (size_t Index = 0; Index < Bodies.size(); ++Index)
				{
					if (Bodies[Index].Inertia <= 0.0f) { continue; }
					Bodies[Index].AngularVelocity += DriveImpulse[Index] / Bodies[Index].Inertia;
				}
			}

			void AddTerm(
				std::vector<std::pair<size_t, float>>& Terms,
				const std::vector<FBody>& Bodies,
				const std::unordered_map<uint64_t, std::pair<size_t, float>>& PortBody,
				const FPortId Port,
				const float Weight
			)
			{
				const auto Found = PortBody.find(Port.Raw());
				if (Found == PortBody.end()) { return; }
				const size_t BodyIndex = Found->second.first;
				const float Ratio = Found->second.second;
				if (Bodies[BodyIndex].Inertia <= 0.0f) { return; }

				const float Jacobian = Weight * Ratio;
				if (!std::isfinite(Jacobian)) { return; }
				for (auto& Term : Terms)
				{
					if (Term.first == BodyIndex)
					{
						Term.second += Jacobian;
						return;
					}
				}
				Terms.emplace_back(BodyIndex, Jacobian);
			}

			bool BuildConstraintRow(
				const FRotationalConstraint& Constraint,
				const std::vector<FPortId>& NodePorts,
				const std::vector<FBody>& Bodies,
				const std::unordered_map<uint64_t, std::pair<size_t, float>>& PortBody,
				const float DeltaTime,
				FConstraintRow& OutRow
			)
			{
				std::vector<std::pair<size_t, float>> Terms;
				float Lower = 0.0f;
				float Upper = 0.0f;

				if (Constraint.Kind == FRotationalConstraint::EKind::OpenDifferential)
				{
					if (Constraint.InputPort >= NodePorts.size()) { return false; }
					const FPortId Input = NodePorts[Constraint.InputPort];
					std::vector<FPortId> Outputs;
					Outputs.reserve(Constraint.OutputPorts.size());
					for (const size_t Index : Constraint.OutputPorts)
					{
						if (Index >= NodePorts.size()) { return false; }
						Outputs.push_back(NodePorts[Index]);
					}
					if (Outputs.empty()) { return false; }

					AddTerm(Terms, Bodies, PortBody, Input, 1.0f);
					const float Weight = -1.0f / static_cast<float>(Outputs.size());
					for (const FPortId Output : Outputs)
					{
						AddTerm(Terms, Bodies, PortBody, Output, Weight);
					}
					Lower = -std::numeric_limits<float>::infinity();
					Upper = std::numeric_limits<float>::infinity();
				}
				else
				{
					if (!std::isfinite(Constraint.MaxTorque) || Constraint.MaxTorque <= 0.0f) { return false; }
					if (Constraint.PortA >= NodePorts.size()) { return false; }
					const FPortId PortA = NodePorts[Constraint.PortA];
					AddTerm(Terms, Bodies, PortBody, PortA, 1.0f);
					if (Constraint.PortB)
					{
						if (*Constraint.PortB >= NodePorts.size()) { return false; }
						const FPortId PortB = NodePorts[*Constraint.PortB];
						AddTerm(Terms, Bodies, PortBody, PortB, -1.0f);
					}
					const float Bound = Constraint.MaxTorque * DeltaTime;
					Lower = -Bound;
					Upper = Bound;
				}

				const float Epsilon = std::numeric_limits<float>::epsilon();
				Terms.erase(
					std::remove_if(Terms.begin(), Terms.end(), [Epsilon](const std::pair<size_t, float>& Term)
					{
						return std::fabs(Term.second) <= Epsilon;
					}),
					Terms.end()
				);
				if (Terms.empty()) { return false; }

				OutRow.Terms = std::move(Terms);
				OutRow.Lower = Lower;
				OutRow.Upper = Upper;
				OutRow.Accumulated = 0.0f;
				return true;
			}

			std::vector<FConstraintRow> BuildConstraints(
				const FGraph& Graph,
				const FDrivetrainIsland& Island,
				const FPortPayloads& Payloads,
				const std::vector<FBody>& Bodies,
				const std::unordered_map<uint64_t, std::pair<size_t, float>>& PortBody,
				const float DeltaTime
			)
			{
				std::vector<FConstraintRow> Rows;
				for (const FNodeId NodeId : Island.Nodes())
				{
					const FNode* Node = Graph.GetNode(NodeId);
					if (!Node || !Node->Unit) { continue; }
					const FUnitContext Context(Node->Ports, Payloads);
					for (const FRotationalConstraint& Constraint : Node->Unit->RotationalConstraints(Context))
					{
						FConstraintRow Row;
						if (BuildConstraintRow(Constraint, Node->Ports, Bodies, PortBody, DeltaTime, Row))
						{
							Rows.push_back(std::move(Row));
						}
					}
				}
				return Rows;
			}

			void SolveConstraints(std::vector<FConstraintRow>& Rows, std::vector<FBody>& Bodies)
			{
				const float Epsilon = std::numeric_limits<float>::epsilon();
				for (size_t Iteration = 0; Iteration < ConstraintIterations; ++Iteration)
				{
					for (FConstraintRow& Row : Rows)
					{
						float RelativeVelocity = 0.0f;
						float InverseMass = 0.0f;
						for (const auto& [BodyIndex, Jacobian] : Row.Terms)
						{
							const FBody& Body = Bodies[BodyIndex];
							RelativeVelocity += Jacobian * Body.AngularVelocity;
							InverseMass += Jacobian * Jacobian / Body.Inertia;
						}
						if (InverseMass <= Epsilon) { continue; }

						const float Lambda = -RelativeVelocity / InverseMass;
						if (!std::isfinite(Lambda)) { continue; }

						const float Next = std::clamp(Row.Accumulated + Lambda, Row.Lower, Row.Upper);
						const float Delta = Next - Row.Accumulated;
						if (std::fabs(Delta) <= Epsilon) { continue; }
						Row.Accumulated = Next;

						for (const auto& [BodyIndex, Jacobian] : Row.Terms)
						{
							Bodies[BodyIndex].AngularVelocity += Jacobian * Delta / Bodies[BodyIndex].Inertia;
						}
					}
				}
			}

			void WriteBack(const FDrivetrainIsland& Island, FPortPayloads& Payloads, const std::vector<FBody>& Bodies)
			{
				for (const FBody& Body : Bodies)
				{
					for (const auto& [Port, Ratio] : Body.Ports)
					{
						Payloads.Write(Port, FPortPayload::MakeRotational(0.0f, Ratio * Body.AngularVelocity));
					}
				}
				for (const FPortId Port : Island.Ports())
				{
					const FPortPayload* Payload = Payloads.Find(Port);
					if (Payload && Payload->Domain == EDomain::Rotational1D)
					{
						const float AngularVelocity = Payload->AngularVelocity;
						Payloads.Write(Port, FPortPayload::MakeRotational(0.0f, AngularVelocity));
					}
				}
			}

			void ClearInjectedTorques(const FDrivetrainIsland& Island, FPortPayloads& Payloads)
			{
				for (const FPortId Port : Island.Ports())
				{
					const FPortPayload* Payload = Payloads.Find(Port);
					if (Payload && Payload->Domain == EDomain::Rotational1D)
					{
						const float AngularVelocity = Payload->AngularVelocity;
						Payloads.Write(Port, FPortPayload::MakeRotational(0.0f, AngularVelocity));
					}
				}
			}

			void SolveIsland(
				const FGraph& Graph,
				const FDrivetrainIsland& Island,
				FPortPayloads& Payloads,
				const float DeltaTime
			)
			{
				const FRotationGraph RotationGraph = BuildRotationGraph(Graph, Island, Payloads);
				FBodiesResult BodiesResult = BuildBodies(Island, RotationGraph, Payloads);
				if (BodiesResult.Bodies.empty())
				{
					ClearInjectedTorques(Island, Payloads);
					return;
				}

				CollectInertia(Graph, Island, BodiesResult.PortBody, BodiesResult.Bodies);
				ApplyExternalTorques(Graph, Island, Payloads, BodiesResult.PortBody, BodiesResult.Bodies, DeltaTime);

				std::vector<FConstraintRow> Constraints = BuildConstraints(
					Graph, Island, Payloads, BodiesResult.Bodies, BodiesResult.PortBody, DeltaTime);
				SolveConstraints(Constraints, BodiesResult.Bodies);

				WriteBack(Island, Payloads, BodiesResult.Bodies);
			}
		}

		void Step1D(const FGraph& Graph, const FCompiledVehicle& Compiled, FPortPayloads& Payloads, const float DeltaTime)
		{
			if (!(DeltaTime > 0.0f) || !std::isfinite(DeltaTime)) { return; }
			for (const FDrivetrainIsland& Island : Compiled.DrivetrainIslands())
			{
				SolveIsland(Graph, Island, Payloads, DeltaTime);
			}
		}

		std::optional<float> PortEffectiveInertia(
			const FGraph& Graph,
			const FCompiledVehicle& Compiled,
			const FPortPayloads& Payloads,
			const FPortId Port
		)
		{
			const FDrivetrainIsland* FoundIsland = nullptr;
			for (const FDrivetrainIsland& Island : Compiled.DrivetrainIslands())
			{
				if (std::find(Island.Ports().begin(), Island.Ports().end(), Port) != Island.Ports().end())
				{
					FoundIsland = &Island;
					break;
				}
			}
			if (!FoundIsland) { return std::nullopt; }

			const FRotationGraph RotationGraph = BuildRotationGraph(Graph, *FoundIsland, Payloads);
			FBodiesResult BodiesResult = BuildBodies(*FoundIsland, RotationGraph, Payloads);
			CollectInertia(Graph, *FoundIsland, BodiesResult.PortBody, BodiesResult.Bodies);

			const auto Found = BodiesResult.PortBody.find(Port.Raw());
			if (Found == BodiesResult.PortBody.end()) { return std::nullopt; }
			const size_t BodyIndex = Found->second.first;
			const float Ratio = Found->second.second;
			if (!std::isfinite(Ratio) || Ratio == 0.0f) { return std::nullopt; }

			const float Inertia = BodiesResult.Bodies[BodyIndex].Inertia / (Ratio * Ratio);
			if (std::isfinite(Inertia) && Inertia > 0.0f) { return Inertia; }
			return std::nullopt;
		}
	}
}
