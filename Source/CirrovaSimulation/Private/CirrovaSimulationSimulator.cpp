#include "CirrovaSimulationSimulator.h"

#include "CirrovaSimulationSolver1D.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

namespace CirrovaSimulation
{
	bool FSimulator::Initialize(FTopology Topology, const uint64_t Capabilities, FCompileError* OutError)
	{
		FCompiledVehicle NewCompiled;
		if (!CompileWithCapabilities(Topology, Capabilities, NewCompiled, OutError))
		{
			return false;
		}
		TopologyValue = std::move(Topology);
		CompiledValue = std::move(NewCompiled);
		PayloadValue.Rebuild(TopologyValue);
		CapabilityBits = Capabilities;
		PersistentRowSnapshot.clear();
		return true;
	}

	std::unique_ptr<FSimulator> FSimulator::Create(
		FTopology Topology,
		const uint64_t Capabilities,
		FCompileError* OutError
	)
	{
		std::unique_ptr<FSimulator> Simulator = std::make_unique<FSimulator>();
		if (!Simulator->Initialize(std::move(Topology), Capabilities, OutError)) { return nullptr; }
		return Simulator;
	}

	EInheritResult FSimulator::InheritPayloads(const FSimulator& Source)
	{
		struct FCopy
		{
			FPortId Target;
			FPortPayload Payload;
		};

		std::vector<FCopy> Copies;
		bool bAnyNodeMatched = false;
		for (const FNodeId NodeId : TopologyValue.NodeIds())
		{
			const FTopologyNode* Node = TopologyValue.GetNode(NodeId);
			if (!Node || Node->StableModuleId == 0) { continue; }
			const FNodeId SourceNodeId = Source.TopologyValue.FindNodeByStableId(Node->StableModuleId);
			if (!SourceNodeId.IsValid()) { continue; }
			const FTopologyNode* SourceNode = Source.TopologyValue.GetNode(SourceNodeId);
			if (!SourceNode) { continue; }
			bAnyNodeMatched = true;

			const size_t Count = std::min(Node->Ports.size(), SourceNode->Ports.size());
			for (size_t Index = 0; Index < Count; ++Index)
			{
				const FPortId TargetPort = Node->Ports[Index];
				const FPortId SourcePort = SourceNode->Ports[Index];
				const FTopologyPort* TargetEntry = TopologyValue.GetPort(TargetPort);
				const FTopologyPort* SourceEntry = Source.TopologyValue.GetPort(SourcePort);
				if (!TargetEntry || !SourceEntry) { return EInheritResult::IncompatibleSlot; }
				if (TargetEntry->Desc.Domain != SourceEntry->Desc.Domain) { return EInheritResult::IncompatibleSlot; }

				const FPortPayload* TargetPayload = PayloadValue.Find(TargetPort);
				const FPortPayload* SourcePayload = Source.PayloadValue.Find(SourcePort);
				if (!TargetPayload || !SourcePayload
					|| TargetPayload->Domain != TargetEntry->Desc.Domain
					|| SourcePayload->Domain != TargetEntry->Desc.Domain)
				{
					return EInheritResult::IncompatibleSlot;
				}
				Copies.push_back({TargetPort, *SourcePayload});
			}
		}

		if (!bAnyNodeMatched || Copies.empty()) { return EInheritResult::Unrelated; }
		for (const FCopy& Copy : Copies)
		{
			if (!PayloadValue.Write(Copy.Target, Copy.Payload)) { return EInheritResult::IncompatibleSlot; }
		}
		return EInheritResult::Ok;
	}

	bool FSimulator::Recompile(FCompileError* OutError)
	{
		FCompiledVehicle NewCompiled;
		if (!CompileWithCapabilities(TopologyValue, CapabilityBits, NewCompiled, OutError)) { return false; }
		CompiledValue = std::move(NewCompiled);
		PayloadValue.Rebuild(TopologyValue);
		PersistentRowSnapshot.clear();
		return true;
	}

	bool FSimulator::SyncSignals(FCompileError* OutError)
	{
		if (OutError != nullptr)
		{
			*OutError = FCompileError{};
		}
		CompiledValue.SyncSignals(PayloadValue);
		return true;
	}

	bool FSimulator::Step(const float DeltaTime, FCompileError* OutError)
	{
		if (!std::isfinite(DeltaTime) || DeltaTime <= 0.0f)
		{
			if (OutError != nullptr) { *OutError = FCompileError{}; }
			return false;
		}
		if (!SyncSignals(OutError)) { return false; }
		std::vector<FCirrovaSolverPersistentRow> Rows;
		if (!Detail::Step1D(
			TopologyValue,
			CompiledValue,
			PayloadValue,
			DeltaTime,
			bImplicitIslandSolve,
			&Rows))
		{
			return false;
		}
		PersistentRowSnapshot = std::move(Rows);
		return true;
	}

	void FSimulator::CapturePersistentState(FCirrovaSolverPersistentState& OutState) const
	{
		OutState = FCirrovaSolverPersistentState();

		std::vector<uint32_t> Keys;
		Detail::CollectSolverRowKeys(TopologyValue, CompiledValue, PayloadValue, Keys);
		std::unordered_map<uint32_t, const FCirrovaSolverPersistentRow*> SnapshotByKey;
		SnapshotByKey.reserve(PersistentRowSnapshot.size());
		for (const FCirrovaSolverPersistentRow& Snapshot : PersistentRowSnapshot)
		{
			SnapshotByKey.emplace(Snapshot.Key, &Snapshot);
		}
		OutState.Rows.reserve(Keys.size());
		for (const uint32_t Key : Keys)
		{
			FCirrovaSolverPersistentRow Row;
			Row.Key = Key;
			// 内部快照与当前行集合一致时按固定顺序复用；拓扑/动态行集变化则未匹配行为零。
			const auto SnapshotIt = SnapshotByKey.find(Key);
			if (SnapshotIt != SnapshotByKey.end())
			{
				Row.AccumulatedImpulse = SnapshotIt->second->AccumulatedImpulse;
				Row.Flags = SnapshotIt->second->Flags;
			}
			OutState.Rows.push_back(Row);
		}
	}

	bool FSimulator::RestorePersistentState(const FCirrovaSolverPersistentState& InState)
	{
		if (InState.Version != FCirrovaSolverPersistentState::CurrentVersion) { return false; }
		if (InState.Rows.size() > FCirrovaSolverPersistentState::MaxPersistentRows) { return false; }

		std::vector<uint32_t> Keys;
		Detail::CollectSolverRowKeys(TopologyValue, CompiledValue, PayloadValue, Keys);
		if (InState.Rows.size() != Keys.size()) { return false; }

		const int32_t ValidMask = static_cast<int32_t>(ECirrovaSolverRowFlags::ValidMask);
		const int32_t ActiveMask = static_cast<int32_t>(ECirrovaSolverRowFlags::Active);
		const int32_t StickMask = static_cast<int32_t>(ECirrovaSolverRowFlags::Stick);
		for (size_t Index = 0; Index < InState.Rows.size(); ++Index)
		{
			const FCirrovaSolverPersistentRow& Row = InState.Rows[Index];
			if (Row.Key != Keys[Index]) { return false; }
			if (!std::isfinite(Row.AccumulatedImpulse)) { return false; }
			if ((Row.Flags & ~ValidMask) != 0) { return false; }
			if ((Row.Flags & StickMask) != 0 && (Row.Flags & ActiveMask) == 0) { return false; }
		}

		PersistentRowSnapshot = InState.Rows;
		return true;
	}

	bool FSimulator::EffectiveInertia(const FPortId Port, float& OutInertia) const
	{
		const std::optional<float> Inertia = Detail::PortEffectiveInertia(TopologyValue, CompiledValue, PayloadValue, Port);
		if (!Inertia) { return false; }
		OutInertia = *Inertia;
		return true;
	}

	bool FSimulator::ReadSignal(const FPortId Port, float& OutValue) const
	{
		const FPortPayload* Payload = PayloadValue.Find(Port);
		if (!Payload || Payload->Domain != EDomain::SignalScalar) { return false; }
		OutValue = Payload->Signal;
		return true;
	}

	bool FSimulator::WriteSignal(const FPortId Port, const float Value)
	{
		FPortPayload* Payload = PayloadValue.GetMutable(Port);
		if (!Payload || Payload->Domain != EDomain::SignalScalar) { return false; }
		Payload->Signal = Value;
		return true;
	}

	bool FSimulator::ReadOmega(const FPortId Port, float& OutOmega) const
	{
		const FPortPayload* Payload = PayloadValue.Find(Port);
		if (!Payload || Payload->Domain != EDomain::Rotational1D) { return false; }
		OutOmega = Payload->AngularVelocity;
		return true;
	}

	bool FSimulator::WriteOmega(const FPortId Port, const float Omega)
	{
		if (!std::isfinite(Omega)) { return false; }
		FPortPayload* Payload = PayloadValue.GetMutable(Port);
		if (!Payload || Payload->Domain != EDomain::Rotational1D) { return false; }
		Payload->AngularVelocity = Omega;
		return true;
	}

	bool FSimulator::WriteTorque(const FPortId Port, const float Torque)
	{
		if (!std::isfinite(Torque)) { return false; }
		FPortPayload* Payload = PayloadValue.GetMutable(Port);
		if (!Payload || Payload->Domain != EDomain::Rotational1D) { return false; }
		Payload->Torque = Torque;
		return true;
	}

	bool FSimulator::AddTorque(const FPortId Port, const float Torque)
	{
		if (!std::isfinite(Torque)) { return false; }
		FPortPayload* Payload = PayloadValue.GetMutable(Port);
		if (!Payload || Payload->Domain != EDomain::Rotational1D) { return false; }
		const float Current = std::isfinite(Payload->Torque) ? Payload->Torque : 0.0f;
		const float Sum = Current + Torque;
		if (std::isfinite(Sum))
		{
			Payload->Torque = Sum;
		}
		else
		{
			Payload->Torque = std::signbit(Sum) ? -std::numeric_limits<float>::max() : std::numeric_limits<float>::max();
		}
		return true;
	}
}
