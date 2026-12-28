#include "CirrovaContainerSimulator.h"

#include "CirrovaContainerSolver1D.h"

#include <cmath>
#include <limits>
#include <unordered_map>

namespace CirrovaContainer
{
	FSimulator::FSimulator()
	{
		FCompileError Error;
		Initialize(FGraph{}, 0, &Error);
	}

	bool FSimulator::Initialize(FGraph Topology, const uint64_t Capabilities, FCompileError* OutError)
	{
		FCompiledVehicle NewCompiled;
		if (!CompileWithCapabilities(Topology, Capabilities, NewCompiled, OutError))
		{
			return false;
		}
		GraphValue = std::move(Topology);
		CompiledValue = std::move(NewCompiled);
		PayloadValue.Rebuild(GraphValue);
		CapabilityBits = Capabilities;
		PersistentRowSnapshot.clear();
		GraphValue.ClearDirty();
		return true;
	}

	std::unique_ptr<FSimulator> FSimulator::Create(FGraph Topology, const uint64_t Capabilities, FCompileError* OutError)
	{
		std::unique_ptr<FSimulator> Simulator = std::make_unique<FSimulator>();
		if (!Simulator->Initialize(std::move(Topology), Capabilities, OutError)) { return nullptr; }
		return Simulator;
	}

	std::unique_ptr<FSimulator> FSimulator::ForkTopology(FCompileError* OutError) const
	{
		std::unique_ptr<FSimulator> Simulator = std::make_unique<FSimulator>();
		if (!Simulator->Initialize(GraphValue, CapabilityBits, OutError)) { return nullptr; }
		Simulator->bImplicitIslandSolve = bImplicitIslandSolve;
		return Simulator;
	}

	EInheritResult FSimulator::InheritPayloads(const FSimulator& Source)
	{
		if (!GraphValue.SameLineage(Source.GraphValue)) { return EInheritResult::Unrelated; }
		if (GraphValue.IsDirty() || Source.GraphValue.IsDirty()) { return EInheritResult::DirtyPlan; }

		std::vector<FPortId> SharedPorts;
		for (const FNodeId NodeId : GraphValue.NodeIds())
		{
			const FNode* Node = GraphValue.GetNode(NodeId);
			const FNode* Other = Source.GraphValue.GetNode(NodeId);
			if (!Node || !Other || !Node->Unit || !Other->Unit || Node->Unit.get() != Other->Unit.get())
			{
				continue;
			}
			SharedPorts.insert(SharedPorts.end(), Node->Ports.begin(), Node->Ports.end());
		}

		for (const FPortId Port : SharedPorts)
		{
			const FPort* PortEntry = GraphValue.GetPort(Port);
			const FPortPayload* TargetPayload = PayloadValue.Find(Port);
			const FPortPayload* SourcePayload = Source.PayloadValue.Find(Port);
			if (!PortEntry || !TargetPayload || !SourcePayload
				|| TargetPayload->Domain != PortEntry->Desc.Domain
				|| SourcePayload->Domain != PortEntry->Desc.Domain)
			{
				return EInheritResult::IncompatibleSlot;
			}
		}

		for (const FPortId Port : SharedPorts)
		{
			const FPortPayload* SourcePayload = Source.PayloadValue.Find(Port);
			if (!SourcePayload) { return EInheritResult::IncompatibleSlot; }
			if (!PayloadValue.Write(Port, *SourcePayload)) { return EInheritResult::IncompatibleSlot; }
		}
		return EInheritResult::Ok;
	}

	bool FSimulator::Recompile(FCompileError* OutError)
	{
		FCompiledVehicle NewCompiled;
		if (!CompileWithCapabilities(GraphValue, CapabilityBits, NewCompiled, OutError)) { return false; }
		CompiledValue = std::move(NewCompiled);
		PayloadValue.Rebuild(GraphValue);
		PersistentRowSnapshot.clear();
		GraphValue.ClearDirty();
		return true;
	}

	bool FSimulator::SyncSignals(FCompileError* OutError)
	{
		if (GraphValue.IsDirty())
		{
			if (!Recompile(OutError)) { return false; }
		}
		else if (OutError != nullptr)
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
			GraphValue,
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
		Detail::CollectSolverRowKeys(GraphValue, CompiledValue, PayloadValue, Keys);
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
		Detail::CollectSolverRowKeys(GraphValue, CompiledValue, PayloadValue, Keys);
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
		const std::optional<float> Inertia = Detail::PortEffectiveInertia(GraphValue, CompiledValue, PayloadValue, Port);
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
