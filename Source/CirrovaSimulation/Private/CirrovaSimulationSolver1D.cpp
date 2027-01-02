#include "CirrovaSimulationSolver1D.h"

#include "CirrovaSimulationKernel.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace CirrovaSimulation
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
				uint32_t Key = 0;
				int32_t Flags = 0;
			};

			uint32_t MixConstraintKey(uint32_t Hash, const uint64_t Value)
			{
				for (int Shift = 0; Shift < 64; Shift += 8)
				{
					Hash ^= static_cast<uint32_t>((Value >> Shift) & 0xFFull);
					Hash *= 16777619u;
				}
				return Hash;
			}

			/**
			 * 约束行稳定键：以节点 ID raw 值、引用端口 raw 值、约束索引、约束类型与端口方向
			 * 做 FNV-1a 32 位混合；不依赖指针或未排序容器遍历，跨步稳定。
			 */
			uint32_t BuildConstraintKey(
				const FNodeId& NodeId,
				const std::vector<FPortId>& NodePorts,
				const size_t ConstraintIndex,
				const FRotationalConstraint& Constraint
			)
			{
				uint32_t Hash = 2166136261u;
				const auto MixPort = [&Hash, &NodePorts](const size_t PortIndex)
				{
					Hash = MixConstraintKey(Hash, static_cast<uint64_t>(PortIndex));
					const uint64_t Raw = PortIndex < NodePorts.size() ? NodePorts[PortIndex].Raw() : 0ull;
					Hash = MixConstraintKey(Hash, Raw);
				};

				Hash = MixConstraintKey(Hash, NodeId.Raw());
				Hash = MixConstraintKey(Hash, static_cast<uint64_t>(ConstraintIndex));
				Hash = MixConstraintKey(Hash, static_cast<uint64_t>(Constraint.Kind));
				switch (Constraint.Kind)
				{
				case FRotationalConstraint::EKind::OpenDifferential:
					Hash = MixConstraintKey(Hash, 1ull);
					MixPort(Constraint.InputPort);
					Hash = MixConstraintKey(Hash, static_cast<uint64_t>(Constraint.OutputPorts.size()));
					for (const size_t OutputPort : Constraint.OutputPorts) { MixPort(OutputPort); }
					break;
				case FRotationalConstraint::EKind::Friction:
					Hash = MixConstraintKey(Hash, 2ull);
					MixPort(Constraint.PortA);
					Hash = MixConstraintKey(Hash, Constraint.PortB.has_value() ? 1ull : 0ull);
					if (Constraint.PortB) { MixPort(*Constraint.PortB); }
					break;
				case FRotationalConstraint::EKind::VelocityRatio:
					Hash = MixConstraintKey(Hash, 3ull);
					MixPort(Constraint.RatioPortA);
					MixPort(Constraint.RatioPortB);
					break;
				default:
					break;
				}
				return Hash;
			}

			struct FBodiesResult
			{
				std::vector<FBody> Bodies;
				std::unordered_map<uint64_t, std::pair<size_t, float>> PortBody;
			};

			bool IsRotational(const FTopology& Graph, const FPortId Port)
			{
				const FTopologyPort* Entry = Graph.GetPort(Port);
				return Entry != nullptr && Entry->Desc.Domain == EDomain::Rotational1D;
			}

			FPortId FirstRotationalPort(const FTopology& Graph, const std::vector<FPortId>& Ports)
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
				const FTopology& Graph,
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
					const FTopologyNode* Node = Graph.GetNode(NodeId);
					if (!Node || !Node->Kernel) { continue; }
					const FPortId Anchor = FirstRotationalPort(Graph, Node->Ports);
					if (!Anchor.IsValid()) { continue; }

					const FKernelContext Context(Graph, Node->Ports, Payloads);
					const FRotationalCoupling Coupling = Node->Kernel->RotationalCoupling(Context);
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
							// 比值回路：已访问邻居作为回边忽略，保留首次遍历得到的比值，避免非物理回路覆盖或产生非有限值。
							if (Visited.find(Neighbor.Raw()) != Visited.end()) { continue; }
							const float NextRatio = CurrentRatio * Factor;
							if (!std::isfinite(NextRatio) || NextRatio == 0.0f) { continue; }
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
				const FTopology& Graph,
				const FDrivetrainIsland& Island,
				const std::unordered_map<uint64_t, std::pair<size_t, float>>& PortBody,
				std::vector<FBody>& Bodies
			)
			{
				for (const FNodeId NodeId : Island.Nodes())
				{
					const FTopologyNode* Node = Graph.GetNode(NodeId);
					if (!Node || !Node->Kernel) { continue; }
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

					const float Inertia = Node->Kernel->RotationalInertia();
					const float Contribution = Inertia * Found->second * Found->second;
					if (std::isfinite(Contribution) && Contribution > 0.0f)
					{
						Bodies[Found->first].Inertia += Contribution;
					}
				}
			}

			void ApplyExternalTorques(
				const FTopology& Graph,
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
					const FTopologyNode* Node = Graph.GetNode(NodeId);
					if (!Node || !Node->Kernel) { continue; }
					const FKernelContext Context(Graph, Node->Ports, Payloads);
					for (size_t Index = 0; Index < Node->Ports.size(); ++Index)
					{
						const FPortId Port = Node->Ports[Index];
						const auto BodyIt = PortBody.find(Port.Raw());
						if (BodyIt == PortBody.end()) { continue; }
						const size_t BodyIndex = BodyIt->second.first;
						const float Ratio = BodyIt->second.second;

						const float Torque = Node->Kernel->PortTorque(Context, Index) * Ratio;
						const float TorqueImpulse = Torque * DeltaTime;
						if (std::isfinite(TorqueImpulse))
						{
							const float NextImpulse = DriveImpulse[BodyIndex] + TorqueImpulse;
							if (std::isfinite(NextImpulse)) { DriveImpulse[BodyIndex] = NextImpulse; }
						}

						const FPortPayload* Payload = Payloads.Find(Port);
						if (Payload && Payload->Domain == EDomain::Rotational1D && std::isfinite(Payload->Torque))
						{
							const float InjectedImpulse = Payload->Torque * Ratio * DeltaTime;
							if (std::isfinite(InjectedImpulse))
							{
								const float NextImpulse = DriveImpulse[BodyIndex] + InjectedImpulse;
								if (std::isfinite(NextImpulse)) { DriveImpulse[BodyIndex] = NextImpulse; }
							}
						}
					}
				}
				for (size_t Index = 0; Index < Bodies.size(); ++Index)
				{
					if (!(Bodies[Index].Inertia > 0.0f) || !std::isfinite(Bodies[Index].Inertia)) { continue; }
					const float DeltaVelocity = DriveImpulse[Index] / Bodies[Index].Inertia;
					if (!std::isfinite(DeltaVelocity)) { continue; }
					const float NextVelocity = Bodies[Index].AngularVelocity + DeltaVelocity;
					if (std::isfinite(NextVelocity)) { Bodies[Index].AngularVelocity = NextVelocity; }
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
				const float Inertia = Bodies[BodyIndex].Inertia;
				if (!std::isfinite(Inertia) || Inertia <= 0.0f) { return; }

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

			/** 按各输出体当前角速度计算 Jolt 风格速度比限滑权重；非法/零差回退基础权重。 */
			std::vector<float> ComputeSpeedRatioWeights(
				const std::vector<FPortId>& Outputs,
				const std::vector<float>& BaseWeights,
				const std::vector<FBody>& Bodies,
				const std::unordered_map<uint64_t, std::pair<size_t, float>>& PortBody,
				const float InLimitedSlipRatio
			)
			{
				const size_t Count = Outputs.size();
				if (Count == 0 || BaseWeights.size() != Count) { return BaseWeights; }
				if (!std::isfinite(InLimitedSlipRatio) || InLimitedSlipRatio <= 1.0f) { return BaseWeights; }

				constexpr double SpeedFloor = 1e-3;
				std::vector<double> Speeds(Count, SpeedFloor);
				double MaxSpeed = SpeedFloor;
				double MinSpeed = std::numeric_limits<double>::max();
				for (size_t Index = 0; Index < Count; ++Index)
				{
					double Speed = 0.0;
					const auto Found = PortBody.find(Outputs[Index].Raw());
					if (Found != PortBody.end())
					{
						const size_t BodyIndex = Found->second.first;
						const float Ratio = Found->second.second;
						if (BodyIndex < Bodies.size()
							&& std::isfinite(Ratio)
							&& std::isfinite(Bodies[BodyIndex].AngularVelocity))
						{
							// 输出端口角速度 = 该端口相对刚体坐标的比值 × 刚体坐标角速度。
							const double PortOmega = static_cast<double>(Ratio)
								* static_cast<double>(Bodies[BodyIndex].AngularVelocity);
							if (std::isfinite(PortOmega)) { Speed = std::fabs(PortOmega); }
						}
					}
					if (!std::isfinite(Speed) || Speed < SpeedFloor) { Speed = SpeedFloor; }
					Speeds[Index] = Speed;
					MaxSpeed = std::fmax(MaxSpeed, Speed);
					MinSpeed = std::fmin(MinSpeed, Speed);
				}
				if (!(MaxSpeed > MinSpeed) || !(MinSpeed > 0.0)) { return BaseWeights; }

				const double SpeedRangeRatio = MaxSpeed / MinSpeed;
				const double AlphaRaw = (SpeedRangeRatio - 1.0) / (static_cast<double>(InLimitedSlipRatio) - 1.0);
				if (std::isnan(AlphaRaw) || AlphaRaw <= 0.0) { return BaseWeights; }
				const float Alpha = static_cast<float>(std::isinf(AlphaRaw) ? 1.0 : std::clamp(AlphaRaw, 0.0, 1.0));

				const double Span = MaxSpeed - MinSpeed;
				std::vector<float> Factors(Count, 0.0f);
				float FactorSum = 0.0f;
				for (size_t Index = 0; Index < Count; ++Index)
				{
					const double Factor = Span > 0.0 ? (MaxSpeed - Speeds[Index]) / Span : 0.0;
					if (!std::isfinite(Factor) || Factor < 0.0) { return BaseWeights; }
					Factors[Index] = static_cast<float>(Factor);
					FactorSum += Factors[Index];
				}
				if (!(FactorSum > 0.0f) || !std::isfinite(FactorSum)) { return BaseWeights; }
				for (float& Factor : Factors)
				{
					Factor /= FactorSum;
					if (!std::isfinite(Factor)) { return BaseWeights; }
				}

				std::vector<float> Mixed(Count, 0.0f);
				float MixedSum = 0.0f;
				for (size_t Index = 0; Index < Count; ++Index)
				{
					const float Base = (std::isfinite(BaseWeights[Index]) && BaseWeights[Index] > 0.0f)
						? BaseWeights[Index]
						: 0.0f;
					const float Weight = (1.0f - Alpha) * Base + Alpha * Factors[Index];
					if (!std::isfinite(Weight) || Weight < 0.0f) { return BaseWeights; }
					Mixed[Index] = Weight;
					MixedSum += Weight;
				}
				if (!(MixedSum > 0.0f) || !std::isfinite(MixedSum)) { return BaseWeights; }
				for (float& Weight : Mixed)
				{
					Weight /= MixedSum;
					if (!std::isfinite(Weight)) { return BaseWeights; }
				}
				return Mixed;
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
					// 输出权重：数量不匹配/非有限/非正值按 0；全 0（含默认空）回退均分，权重和归一化为 1。
					std::vector<float> OutputWeights(Outputs.size(), 0.0f);
					float WeightSum = 0.0f;
					if (Constraint.Weights.size() == Outputs.size())
					{
						for (size_t Index = 0; Index < Outputs.size(); ++Index)
						{
							const float Weight = Constraint.Weights[Index];
							if (std::isfinite(Weight) && Weight > 0.0f)
							{
								OutputWeights[Index] = Weight;
								WeightSum += Weight;
							}
						}
					}
					if (!(WeightSum > 0.0f) || !std::isfinite(WeightSum))
					{
						const float EqualWeight = 1.0f / static_cast<float>(Outputs.size());
						for (float& Weight : OutputWeights) { Weight = EqualWeight; }
						WeightSum = 1.0f;
					}
					for (float& Weight : OutputWeights) { Weight /= WeightSum; }

					if (Constraint.bSpeedRatioWeights)
					{
						OutputWeights = ComputeSpeedRatioWeights(
							Outputs, OutputWeights, Bodies, PortBody, Constraint.LimitedSlipRatio);
					}
					for (size_t Index = 0; Index < Outputs.size(); ++Index)
					{
						AddTerm(Terms, Bodies, PortBody, Outputs[Index], -OutputWeights[Index]);
					}
					Lower = -std::numeric_limits<float>::infinity();
					Upper = std::numeric_limits<float>::infinity();
				}
				else if (Constraint.Kind == FRotationalConstraint::EKind::VelocityRatio)
				{
					if (Constraint.RatioPortA >= NodePorts.size() || Constraint.RatioPortB >= NodePorts.size())
					{
						return false;
					}
					if (!std::isfinite(Constraint.RatioCoeffA) || !std::isfinite(Constraint.RatioCoeffB))
					{
						return false;
					}
					const float CoeffEpsilon = std::numeric_limits<float>::epsilon();
					if (std::fabs(Constraint.RatioCoeffA) <= CoeffEpsilon
						&& std::fabs(Constraint.RatioCoeffB) <= CoeffEpsilon)
					{
						return false;
					}
					if (std::isnan(Constraint.MaxTorque)) { return false; }
					AddTerm(Terms, Bodies, PortBody, NodePorts[Constraint.RatioPortA], Constraint.RatioCoeffA);
					AddTerm(Terms, Bodies, PortBody, NodePorts[Constraint.RatioPortB], Constraint.RatioCoeffB);
					if (std::isfinite(Constraint.MaxTorque) && Constraint.MaxTorque > 0.0f)
					{
						float Bound = Constraint.MaxTorque * DeltaTime;
						if (!std::isfinite(Bound)) { Bound = std::numeric_limits<float>::max(); }
						Lower = -Bound;
						Upper = Bound;
					}
					else
					{
						Lower = -std::numeric_limits<float>::infinity();
						Upper = std::numeric_limits<float>::infinity();
					}
				}
				else if (Constraint.Kind == FRotationalConstraint::EKind::Friction)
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
					float Bound = Constraint.MaxTorque * DeltaTime;
					if (!std::isfinite(Bound)) { Bound = std::numeric_limits<float>::max(); }
					Lower = -Bound;
					Upper = Bound;
				}
				else
				{
					return false;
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
				const FTopology& Graph,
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
					const FTopologyNode* Node = Graph.GetNode(NodeId);
					if (!Node || !Node->Kernel) { continue; }
					const FKernelContext Context(Graph, Node->Ports, Payloads);
					const std::vector<FRotationalConstraint> NodeConstraints = Node->Kernel->RotationalConstraints(Context);
					for (size_t ConstraintIndex = 0; ConstraintIndex < NodeConstraints.size(); ++ConstraintIndex)
					{
						const FRotationalConstraint& Constraint = NodeConstraints[ConstraintIndex];
						FConstraintRow Row;
						if (BuildConstraintRow(Constraint, Node->Ports, Bodies, PortBody, DeltaTime, Row))
						{
							Row.Key = BuildConstraintKey(NodeId, Node->Ports, ConstraintIndex, Constraint);
							Row.Flags = 0;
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
							if (!(Body.Inertia > 0.0f) || !std::isfinite(Body.Inertia)) { continue; }
							RelativeVelocity += Jacobian * Body.AngularVelocity;
							InverseMass += Jacobian * Jacobian / Body.Inertia;
						}
						if (!std::isfinite(RelativeVelocity) || !std::isfinite(InverseMass) || InverseMass <= Epsilon) { continue; }

						const float Lambda = -RelativeVelocity / InverseMass;
						if (!std::isfinite(Lambda)) { continue; }

						const float Next = std::clamp(Row.Accumulated + Lambda, Row.Lower, Row.Upper);
						const float Delta = Next - Row.Accumulated;
						if (std::fabs(Delta) <= Epsilon) { continue; }
						Row.Accumulated = Next;

						for (const auto& [BodyIndex, Jacobian] : Row.Terms)
						{
							const float DeltaVelocity = Jacobian * Delta / Bodies[BodyIndex].Inertia;
							const float NextVelocity = Bodies[BodyIndex].AngularVelocity + DeltaVelocity;
							if (std::isfinite(NextVelocity)) { Bodies[BodyIndex].AngularVelocity = NextVelocity; }
						}
					}
				}
			}

			/** 确定性高斯消元（列主元）求解稠密线性方程组；奇异或非有限返回 false。 */
			bool SolveLinearSystem(
				std::vector<double>& Matrix,
				std::vector<double>& Rhs,
				const size_t Size,
				std::vector<double>& Solution
			)
			{
				Solution.clear();
				if (Size == 0) { return true; }

				double MaxAbs = 0.0;
				for (const double Value : Matrix)
				{
					const double Abs = std::fabs(Value);
					if (Abs > MaxAbs) { MaxAbs = Abs; }
				}
				if (!(MaxAbs > 0.0) || !std::isfinite(MaxAbs)) { return false; }
				const double PivotEpsilon = 1e-12 * MaxAbs;
				const auto At = [&Matrix, Size](const size_t Row, const size_t Col) -> double&
				{
					return Matrix[Row * Size + Col];
				};

				for (size_t Col = 0; Col < Size; ++Col)
				{
					size_t PivotRow = Col;
					double PivotMagnitude = std::fabs(At(Col, Col));
					for (size_t Row = Col + 1; Row < Size; ++Row)
					{
						const double Candidate = std::fabs(At(Row, Col));
						if (Candidate > PivotMagnitude)
						{
							PivotMagnitude = Candidate;
							PivotRow = Row;
						}
					}
					if (!std::isfinite(PivotMagnitude) || PivotMagnitude <= PivotEpsilon) { return false; }
					if (PivotRow != Col)
					{
						for (size_t C = 0; C < Size; ++C)
						{
							std::swap(At(Col, C), At(PivotRow, C));
						}
						std::swap(Rhs[Col], Rhs[PivotRow]);
					}

					const double Pivot = At(Col, Col);
					for (size_t Row = Col + 1; Row < Size; ++Row)
					{
						if (At(Row, Col) == 0.0) { continue; }
						const double Factor = At(Row, Col) / Pivot;
						if (!std::isfinite(Factor)) { return false; }
						At(Row, Col) = 0.0;
						for (size_t C = Col + 1; C < Size; ++C)
						{
							At(Row, C) -= Factor * At(Col, C);
							if (!std::isfinite(At(Row, C))) { return false; }
						}
						Rhs[Row] -= Factor * Rhs[Col];
						if (!std::isfinite(Rhs[Row])) { return false; }
					}
				}

				Solution.assign(Size, 0.0);
				for (size_t Row = Size; Row-- > 0;)
				{
					double Sum = Rhs[Row];
					for (size_t Col = Row + 1; Col < Size; ++Col)
					{
						Sum -= At(Row, Col) * Solution[Col];
					}
					const double Pivot = At(Row, Row);
					if (!std::isfinite(Pivot) || std::fabs(Pivot) <= PivotEpsilon) { return false; }
					Solution[Row] = Sum / Pivot;
					if (!std::isfinite(Solution[Row])) { return false; }
				}
				return true;
			}

			/** 岛内隐式欧拉 KKT + 有界约束 active-set 求解；任意失败返回 false 且不写入 OutBodies。 */
			bool SolveImplicitIsland(
				const std::vector<FConstraintRow>& Constraints,
				const std::vector<FBody>& FreeBodies,
				std::vector<FBody>& OutBodies,
				std::vector<float>& OutAccumulated,
				std::vector<int32_t>* OutFlags = nullptr
			)
			{
				constexpr size_t MaxImplicitBodies = 32;
				constexpr size_t MaxActiveSetIterations = 4;
				enum class ERowMode
				{
					Equality,
					Active,
					Sliding,
				};

				const size_t NumBodies = FreeBodies.size();
				if (NumBodies > MaxImplicitBodies) { return false; }
				if (Constraints.empty())
				{
					OutBodies = FreeBodies;
					OutAccumulated.clear();
					if (OutFlags) { OutFlags->clear(); }
					return true;
				}

				constexpr size_t InvalidBodyIndex = std::numeric_limits<size_t>::max();
				std::vector<size_t> BodyToUnknown(NumBodies, InvalidBodyIndex);
				std::vector<size_t> UnknownToBody;
				UnknownToBody.reserve(NumBodies);
				for (size_t BodyIndex = 0; BodyIndex < NumBodies; ++BodyIndex)
				{
					const float Inertia = FreeBodies[BodyIndex].Inertia;
					if (std::isfinite(Inertia) && Inertia > 0.0f)
					{
						BodyToUnknown[BodyIndex] = UnknownToBody.size();
						UnknownToBody.push_back(BodyIndex);
					}
				}
				if (UnknownToBody.empty()) { return false; }

				std::vector<ERowMode> RowModes(Constraints.size(), ERowMode::Active);
				std::vector<double> FixedLambda(Constraints.size(), 0.0);
				for (size_t RowIndex = 0; RowIndex < Constraints.size(); ++RowIndex)
				{
					const FConstraintRow& Row = Constraints[RowIndex];
					const bool bLowerInfinite = std::isinf(Row.Lower);
					const bool bUpperInfinite = std::isinf(Row.Upper);
					if (bLowerInfinite || bUpperInfinite)
					{
						if (!(bLowerInfinite && bUpperInfinite && Row.Lower < 0.0f && Row.Upper > 0.0f))
						{
							return false;
						}
						RowModes[RowIndex] = ERowMode::Equality;
					}
					else
					{
						if (!std::isfinite(Row.Lower) || !std::isfinite(Row.Upper) || Row.Lower > Row.Upper)
						{
							return false;
						}
						RowModes[RowIndex] = ERowMode::Active;
					}
					// 有界行先按粘着等式进入 KKT，超出边界后再移为滑移固定冲量。
					for (const auto& [BodyIndex, Jacobian] : Row.Terms)
					{
						if (BodyIndex >= NumBodies || !std::isfinite(Jacobian)) { return false; }
					}
				}

				for (size_t Iteration = 0; Iteration < MaxActiveSetIterations; ++Iteration)
				{
					std::vector<size_t> ActiveRows;
					ActiveRows.reserve(Constraints.size());
					for (size_t RowIndex = 0; RowIndex < Constraints.size(); ++RowIndex)
					{
						if (RowModes[RowIndex] == ERowMode::Equality || RowModes[RowIndex] == ERowMode::Active)
						{
							ActiveRows.push_back(RowIndex);
						}
					}

					const size_t NumValidBodies = UnknownToBody.size();
					const size_t NumEquations = ActiveRows.size();
					const size_t MatrixSize = NumValidBodies + NumEquations;
					std::vector<double> Matrix(MatrixSize * MatrixSize, 0.0);
					std::vector<double> Rhs(MatrixSize, 0.0);

					for (size_t Unknown = 0; Unknown < NumValidBodies; ++Unknown)
					{
						const FBody& Body = FreeBodies[UnknownToBody[Unknown]];
						const double Inertia = static_cast<double>(Body.Inertia);
						const double Omega = std::isfinite(Body.AngularVelocity)
							? static_cast<double>(Body.AngularVelocity)
							: 0.0;
						Matrix[Unknown * MatrixSize + Unknown] = Inertia;
						Rhs[Unknown] = Inertia * Omega;
					}

					for (size_t RowIndex = 0; RowIndex < Constraints.size(); ++RowIndex)
					{
						if (RowModes[RowIndex] != ERowMode::Sliding) { continue; }
						const double Lambda = FixedLambda[RowIndex];
						if (!std::isfinite(Lambda)) { return false; }
						for (const auto& [BodyIndex, Jacobian] : Constraints[RowIndex].Terms)
						{
							const size_t Unknown = BodyToUnknown[BodyIndex];
							if (Unknown == InvalidBodyIndex) { continue; }
							Rhs[Unknown] += static_cast<double>(Jacobian) * Lambda;
						}
					}

					for (size_t Equation = 0; Equation < NumEquations; ++Equation)
					{
						const FConstraintRow& Row = Constraints[ActiveRows[Equation]];
						const size_t RowOffset = NumValidBodies + Equation;
						for (const auto& [BodyIndex, Jacobian] : Row.Terms)
						{
							const size_t Unknown = BodyToUnknown[BodyIndex];
							if (Unknown == InvalidBodyIndex) { continue; }
							const double Value = static_cast<double>(Jacobian);
							// 对称 KKT：`[diag(I) -Jᵀ; -J 0] [ω'; λ] = [Iω_free + Jᵀλ_fixed; 0]`。
							Matrix[Unknown * MatrixSize + RowOffset] -= Value;
							Matrix[RowOffset * MatrixSize + Unknown] -= Value;
						}
					}

					std::vector<double> Solution;
					if (!SolveLinearSystem(Matrix, Rhs, MatrixSize, Solution)) { return false; }

					std::vector<float> CandidateVelocity(NumBodies, 0.0f);
					for (size_t BodyIndex = 0; BodyIndex < NumBodies; ++BodyIndex)
					{
						const float Omega = FreeBodies[BodyIndex].AngularVelocity;
						CandidateVelocity[BodyIndex] = std::isfinite(Omega) ? Omega : 0.0f;
					}
					for (size_t Unknown = 0; Unknown < NumValidBodies; ++Unknown)
					{
						const double Value = Solution[Unknown];
						if (!std::isfinite(Value)) { return false; }
						const float Omega = static_cast<float>(Value);
						if (!std::isfinite(Omega)) { return false; }
						CandidateVelocity[UnknownToBody[Unknown]] = Omega;
					}

					std::vector<double> ActiveLambda(Constraints.size(), 0.0);
					for (size_t Equation = 0; Equation < NumEquations; ++Equation)
					{
						const double Value = Solution[NumValidBodies + Equation];
						if (!std::isfinite(Value)) { return false; }
						ActiveLambda[ActiveRows[Equation]] = Value;
					}

					double MaxOmega = 1.0;
					for (const float Omega : CandidateVelocity)
					{
						MaxOmega = std::fmax(MaxOmega, std::fabs(static_cast<double>(Omega)));
					}
					const double VelocityTolerance = 1e-8 * MaxOmega;

					bool bChanged = false;
					for (size_t RowIndex = 0; RowIndex < Constraints.size(); ++RowIndex)
					{
						const FConstraintRow& Row = Constraints[RowIndex];
						if (RowModes[RowIndex] == ERowMode::Equality) { continue; }
						const double Lower = static_cast<double>(Row.Lower);
						const double Upper = static_cast<double>(Row.Upper);
						const double BoundTolerance = 1e-9 * std::fmax(1.0, std::fmax(std::fabs(Lower), std::fabs(Upper)));

						if (RowModes[RowIndex] == ERowMode::Active)
						{
							const double Lambda = ActiveLambda[RowIndex];
							if (Lambda > Upper + BoundTolerance)
							{
								RowModes[RowIndex] = ERowMode::Sliding;
								FixedLambda[RowIndex] = Upper;
								bChanged = true;
							}
							else if (Lambda < Lower - BoundTolerance)
							{
								RowModes[RowIndex] = ERowMode::Sliding;
								FixedLambda[RowIndex] = Lower;
								bChanged = true;
							}
							else if (Lambda > Upper)
							{
								ActiveLambda[RowIndex] = Upper;
							}
							else if (Lambda < Lower)
							{
								ActiveLambda[RowIndex] = Lower;
							}
						}
						else
						{
							double RelativeVelocity = 0.0;
							for (const auto& [BodyIndex, Jacobian] : Row.Terms)
							{
								RelativeVelocity += static_cast<double>(Jacobian)
							 * static_cast<double>(CandidateVelocity[BodyIndex]);
							}
							const double Lambda = FixedLambda[RowIndex];
							bool bReactivate = false;
							if (std::fabs(Lambda - Upper) <= BoundTolerance && RelativeVelocity > VelocityTolerance)
							{
								bReactivate = true;
							}
							if (std::fabs(Lambda - Lower) <= BoundTolerance && RelativeVelocity < -VelocityTolerance)
							{
								bReactivate = true;
							}
							if (bReactivate)
							{
								RowModes[RowIndex] = ERowMode::Active;
								FixedLambda[RowIndex] = 0.0;
								bChanged = true;
							}
						}
					}

					if (!bChanged)
					{
						OutBodies = FreeBodies;
						for (size_t BodyIndex = 0; BodyIndex < NumBodies; ++BodyIndex)
						{
							OutBodies[BodyIndex].AngularVelocity = CandidateVelocity[BodyIndex];
						}
						OutAccumulated.assign(Constraints.size(), 0.0f);
						if (OutFlags) { OutFlags->assign(Constraints.size(), static_cast<int32_t>(ECirrovaSolverRowFlags::None)); }
						for (size_t RowIndex = 0; RowIndex < Constraints.size(); ++RowIndex)
						{
							const double Lambda = RowModes[RowIndex] == ERowMode::Sliding
								? FixedLambda[RowIndex]
								: ActiveLambda[RowIndex];
							OutAccumulated[RowIndex] = std::isfinite(Lambda) ? static_cast<float>(Lambda) : 0.0f;
							if (OutFlags)
							{
								int32_t Flags = static_cast<int32_t>(ECirrovaSolverRowFlags::None);
								if (RowModes[RowIndex] != ERowMode::Sliding)
								{
									Flags |= static_cast<int32_t>(ECirrovaSolverRowFlags::Active);
								}
								if (RowModes[RowIndex] == ERowMode::Active)
								{
									Flags |= static_cast<int32_t>(ECirrovaSolverRowFlags::Stick);
								}
								(*OutFlags)[RowIndex] = Flags;
							}
						}
						return true;
					}
				}

				return false;
			}

			/** 按端口所属单元的最大角速度上限折算并对称钳制刚体角速度（0 表示不限）。 */
			void ApplyAngularVelocityLimits(
				const FTopology& Graph,
				const FDrivetrainIsland& Island,
				const std::unordered_map<uint64_t, std::pair<size_t, float>>& PortBody,
				std::vector<FBody>& Bodies
			)
			{
				std::vector<float> Limits(Bodies.size(), 0.0f);
				for (const FNodeId NodeId : Island.Nodes())
				{
					const FTopologyNode* Node = Graph.GetNode(NodeId);
					if (!Node || !Node->Kernel) { continue; }
					const float MaxAngularVelocity = Node->Kernel->MaxAngularVelocity();
					if (!std::isfinite(MaxAngularVelocity) || MaxAngularVelocity <= 0.0f) { continue; }
					for (const FPortId Port : Node->Ports)
					{
						const auto PortIt = PortBody.find(Port.Raw());
						if (PortIt == PortBody.end()) { continue; }
						const size_t BodyIndex = PortIt->second.first;
						const float Ratio = PortIt->second.second;
						if (!std::isfinite(Ratio) || Ratio == 0.0f) { continue; }
						const float Limit = MaxAngularVelocity / std::fabs(Ratio);
						if (!std::isfinite(Limit) || Limit <= 0.0f) { continue; }
						if (Limits[BodyIndex] <= 0.0f || Limit < Limits[BodyIndex])
						{
							Limits[BodyIndex] = Limit;
						}
					}
				}

				for (size_t Index = 0; Index < Bodies.size(); ++Index)
				{
					FBody& Body = Bodies[Index];
					if (!std::isfinite(Body.AngularVelocity))
					{
						Body.AngularVelocity = 0.0f;
						continue;
					}
					const float Limit = Limits[Index];
					if (std::isfinite(Limit) && Limit > 0.0f)
					{
						Body.AngularVelocity = std::clamp(Body.AngularVelocity, -Limit, Limit);
					}
				}
			}

			void WriteBack(const FDrivetrainIsland& Island, FPortPayloads& Payloads, const std::vector<FBody>& Bodies)
			{
				for (const FBody& Body : Bodies)
				{
					const float SafeBodyOmega = std::isfinite(Body.AngularVelocity) ? Body.AngularVelocity : 0.0f;
					for (const auto& [Port, Ratio] : Body.Ports)
					{
						const float Omega = Ratio * SafeBodyOmega;
						Payloads.Write(Port, FPortPayload::MakeRotational(0.0f, std::isfinite(Omega) ? Omega : 0.0f));
					}
				}
				for (const FPortId Port : Island.Ports())
				{
					const FPortPayload* Payload = Payloads.Find(Port);
					if (Payload && Payload->Domain == EDomain::Rotational1D)
					{
						const float AngularVelocity = std::isfinite(Payload->AngularVelocity) ? Payload->AngularVelocity : 0.0f;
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
						const float AngularVelocity = std::isfinite(Payload->AngularVelocity) ? Payload->AngularVelocity : 0.0f;
						Payloads.Write(Port, FPortPayload::MakeRotational(0.0f, AngularVelocity));
					}
				}
			}

			void SolveIsland(
				const FTopology& Graph,
				const FDrivetrainIsland& Island,
				FPortPayloads& Payloads,
				const float DeltaTime,
				const bool bImplicitIslandSolve,
				std::vector<FCirrovaSolverPersistentRow>* OutRows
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
				bool bImplicitSolved = false;
				if (bImplicitIslandSolve)
				{
					std::vector<FBody> ImplicitBodies;
					std::vector<float> ImplicitAccumulated;
					std::vector<int32_t> ImplicitFlags(Constraints.size(), static_cast<int32_t>(ECirrovaSolverRowFlags::None));
					if (SolveImplicitIsland(Constraints, BodiesResult.Bodies, ImplicitBodies, ImplicitAccumulated, &ImplicitFlags))
					{
						BodiesResult.Bodies = std::move(ImplicitBodies);
						for (size_t Index = 0; Index < Constraints.size() && Index < ImplicitAccumulated.size(); ++Index)
						{
							Constraints[Index].Accumulated = ImplicitAccumulated[Index];
							if (Index < ImplicitFlags.size()) { Constraints[Index].Flags = ImplicitFlags[Index]; }
						}
						bImplicitSolved = true;
					}
				}
				if (!bImplicitSolved)
				{
					// 失败或未启用时回退现有 PGS（Bodies 保持外部扭矩应用后的副本）。
					SolveConstraints(Constraints, BodiesResult.Bodies);
					for (FConstraintRow& Row : Constraints)
					{
						Row.Flags = static_cast<int32_t>(ECirrovaSolverRowFlags::None);
					}
				}
				ApplyAngularVelocityLimits(Graph, Island, BodiesResult.PortBody, BodiesResult.Bodies);

				if (OutRows)
				{
					for (const FConstraintRow& Row : Constraints)
					{
						FCirrovaSolverPersistentRow Persistent;
						Persistent.Key = Row.Key;
						Persistent.AccumulatedImpulse = std::isfinite(Row.Accumulated) ? Row.Accumulated : 0.0f;
						Persistent.Flags = Row.Flags;
						OutRows->push_back(Persistent);
					}
				}

				WriteBack(Island, Payloads, BodiesResult.Bodies);
			}
		}

		bool Step1D(
			const FTopology& Graph,
			const FCompiledVehicle& Compiled,
			FPortPayloads& Payloads,
			const float DeltaTime,
			const bool bImplicitIslandSolve,
			std::vector<FCirrovaSolverPersistentRow>* OutRows
		)
		{
			if (OutRows) { OutRows->clear(); }
			if (!(DeltaTime > 0.0f) || !std::isfinite(DeltaTime)) { return false; }
			for (const FDrivetrainIsland& Island : Compiled.DrivetrainIslands())
			{
				SolveIsland(Graph, Island, Payloads, DeltaTime, bImplicitIslandSolve, OutRows);
			}
			return true;
		}

		void CollectSolverRowKeys(
			const FTopology& Graph,
			const FCompiledVehicle& Compiled,
			const FPortPayloads& Payloads,
			std::vector<uint32_t>& OutKeys
		)
		{
			OutKeys.clear();
			for (const FDrivetrainIsland& Island : Compiled.DrivetrainIslands())
			{
				const FRotationGraph RotationGraph = BuildRotationGraph(Graph, Island, Payloads);
				FBodiesResult BodiesResult = BuildBodies(Island, RotationGraph, Payloads);
				if (BodiesResult.Bodies.empty()) { continue; }
				CollectInertia(Graph, Island, BodiesResult.PortBody, BodiesResult.Bodies);
				const std::vector<FConstraintRow> Constraints = BuildConstraints(
					Graph, Island, Payloads, BodiesResult.Bodies, BodiesResult.PortBody, 1.0f);
				for (const FConstraintRow& Row : Constraints) { OutKeys.push_back(Row.Key); }
			}
		}

		std::optional<float> PortEffectiveInertia(
			const FTopology& Graph,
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

			const float RatioSquared = Ratio * Ratio;
			if (!std::isfinite(RatioSquared) || RatioSquared <= 0.0f) { return std::nullopt; }
			const float Inertia = BodiesResult.Bodies[BodyIndex].Inertia / RatioSquared;
			if (std::isfinite(Inertia) && Inertia > 0.0f) { return Inertia; }
			return std::nullopt;
		}
	}
}
