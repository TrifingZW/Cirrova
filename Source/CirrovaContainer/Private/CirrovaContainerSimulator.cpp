#include "CirrovaContainerSimulator.h"

#include "CirrovaContainerSolver1D.h"

#include <cmath>
#include <limits>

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
		GraphValue.ClearDirty();
		return true;
	}

	bool FSimulator::SyncSignals(FCompileError* OutError)
	{
		if (GraphValue.IsDirty() && !Recompile(OutError)) { return false; }
		CompiledValue.SyncSignals(PayloadValue);
		return true;
	}

	bool FSimulator::Step(const float DeltaTime, FCompileError* OutError)
	{
		if (!SyncSignals(OutError)) { return false; }
		Detail::Step1D(GraphValue, CompiledValue, PayloadValue, DeltaTime);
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
