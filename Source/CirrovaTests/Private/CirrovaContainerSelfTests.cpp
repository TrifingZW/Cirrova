#include "CirrovaContainerSelfTests.h"
#include "CirrovaContainerSimulator.h"
#include "CirrovaContainerUnits.h"
#include "CirrovaEngineDrivetrain.h"
#include "CirrovaEngineSuspension.h"
#include "CirrovaEngineTire.h"
#include "CirrovaNetworkPhysics.h"
#include "Containers/StringConv.h"

#include <algorithm>
#include <string>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

namespace CirrovaSelfTest
{
	using namespace CirrovaContainer;
	using namespace CirrovaEngine;

namespace
{
	std::vector<std::string> GSelfTestFailures;
	size_t GSelfTestChecks = 0;
}

#define CHECK(Cond) do { ++GSelfTestChecks; if (!(Cond)) { GSelfTestFailures.push_back(std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " + #Cond); } } while (0)
#define CHECK_NEAR(A, B, Tol) CHECK(std::fabs(static_cast<double>(A) - static_cast<double>(B)) <= (Tol))

static FPortDescriptor Desc(const char* Name, EDomain Domain, EDirection Direction, uint32_t Max = 1)
{
	FPortDescriptor D;
	D.Name = Name;
	D.Domain = Domain;
	D.Direction = Direction;
	D.MaxConnections = Max;
	return D;
}

static std::vector<FPortId> PortsOf(const FGraph& Graph, FNodeId Node)
{
	const FNode* Found = Graph.GetNode(Node);
	return Found ? Found->Ports : std::vector<FPortId>{};
}

static float Omega(const FSimulator& Sim, FPortId Port)
{
	float Value = 0.0f;
	CHECK(Sim.ReadOmega(Port, Value));
	return Value;
}

namespace
{
	struct FShaftUnit final : public IUnit
	{
		std::vector<FPortDescriptor> PortDescriptors() const override
		{
			return {Desc("a", EDomain::Rotational1D, EDirection::Bidirectional), Desc("b", EDomain::Rotational1D, EDirection::Bidirectional)};
		}
	};

	struct FRotor final : public IUnit
	{
		float Inertia;
		float Torque;
		FRotor(float InInertia, float InTorque) : Inertia(InInertia), Torque(InTorque) {}
		std::vector<FPortDescriptor> PortDescriptors() const override
		{
			return {Desc("shaft", EDomain::Rotational1D, EDirection::Bidirectional)};
		}
		float RotationalInertia() const override { return Inertia; }
		float PortTorque(const FUnitContext&, size_t) const override { return Torque; }
	};

	struct FBusUnit final : public IUnit
	{
		std::vector<FPortDescriptor> PortDescriptors() const override
		{
			return {Desc("bus", EDomain::SignalScalar, EDirection::Bidirectional, 2)};
		}
	};
}

static void TestGraphAndSignal()
{
	// Signal splitter forwarding
	FGraph Graph2;
	auto Cockpit2 = Graph2.AddNode(std::make_shared<FCockpitInput>());
	auto Splitter2 = Graph2.AddNode(std::make_shared<FSignalSplitter>(2));
	class FSink final : public IUnit
	{
	public:
		std::vector<FPortDescriptor> PortDescriptors() const override
		{
			return {Desc("in", EDomain::SignalScalar, EDirection::Input)};
		}
	};
	auto SinkA = Graph2.AddNode(std::make_shared<FSink>());
	auto SinkB = Graph2.AddNode(std::make_shared<FSink>());
	auto CPorts = PortsOf(Graph2, Cockpit2);
	auto SPorts = PortsOf(Graph2, Splitter2);
	auto APorts = PortsOf(Graph2, SinkA);
	auto BPorts = PortsOf(Graph2, SinkB);
	CHECK(Graph2.Connect(CPorts[FCockpitInput::THROTTLE_PORT], SPorts[FSignalSplitter::INPUT_PORT]));
	CHECK(Graph2.Connect(SPorts[FSignalSplitter::OutputPort(0)], APorts[0]));
	CHECK(Graph2.Connect(SPorts[FSignalSplitter::OutputPort(1)], BPorts[0]));
	auto Sim = FSimulator::Create(std::move(Graph2));
	CHECK(Sim != nullptr);
	CHECK(Sim->WriteSignal(CPorts[FCockpitInput::THROTTLE_PORT], 0.7f));
	CHECK(Sim->SyncSignals());
	FPortPayload A, B;
	CHECK(Sim->Payloads().Read(APorts[0], A));
	CHECK(Sim->Payloads().Read(BPorts[0], B));
	CHECK_NEAR(A.Signal, 0.7f, 1e-6);
	CHECK_NEAR(B.Signal, 0.7f, 1e-6);

	// Signal cycle rejected
	FGraph Cycle;
	auto First = Cycle.AddNode(std::make_shared<FBusUnit>());
	auto Second = Cycle.AddNode(std::make_shared<FBusUnit>());
	auto FP = PortsOf(Cycle, First);
	auto SP = PortsOf(Cycle, Second);
	CHECK(Cycle.Connect(FP[0], SP[0]));
	CHECK(Cycle.Connect(SP[0], FP[0]));
	FCompiledVehicle Compiled;
	FCompileError Error;
	CHECK(!Compile(Cycle, Compiled, &Error));
	CHECK(Error.Kind == ECompileErrorKind::SignalCycle);
}

static void TestEngineAndDrivetrain()
{
	// Legacy linear torque decline
	FEngine Engine(100.0f, 100.0f, 1.0f);
	CHECK_NEAR(Engine.Torque(1.0f, 0.0f), 100.0f, 1e-4);
	CHECK_NEAR(Engine.Torque(1.0f, 50.0f), 50.0f, 1e-4);
	CHECK_NEAR(Engine.Torque(1.0f, 100.0f), 0.0f, 1e-4);
	CHECK_NEAR(Engine.Torque(0.5f, 0.0f), 50.0f, 1e-4);
	CHECK_NEAR(Engine.Torque(1.0f, 150.0f), 0.0f, 1e-4);
	CHECK(Engine.BrakingTorque(50.0f) == 0.0f);

	// Curve interpolation
	FEngineParams Params = FEngineParams::Make(100.0f, 100.0f, 1.0f);
	Params.Curve = {{0.0f, 0.2f}, {0.5f, 1.0f}, {1.0f, 0.4f}};
	FEngine CurveEngine(Params);
	CHECK_NEAR(CurveEngine.Torque(1.0f, 0.0f), 20.0f, 1e-4);
	CHECK_NEAR(CurveEngine.Torque(1.0f, 25.0f), 60.0f, 1e-4);
	CHECK_NEAR(CurveEngine.Torque(1.0f, 50.0f), 100.0f, 1e-4);
	CHECK_NEAR(CurveEngine.Torque(1.0f, 75.0f), 70.0f, 1e-4);

	// Sanitize invalid curve points
	FEngineParams Bad = FEngineParams::Make(100.0f, 100.0f, 1.0f);
	Bad.Curve = {{0.8f, 0.9f}, {std::nanf(""), 0.5f}, {0.2f, -1.0f}, {0.2f, 0.5f}, {0.5f, 2.0f}};
	FEngine Sanitized(Bad);
	for (float Ratio : {0.0f, 0.2f, 0.5f, 0.8f, 1.0f, std::nanf("")})
	{
		const float Scale = Sanitized.TorqueScale(Ratio);
		CHECK(std::isfinite(Scale));
		CHECK(Scale >= 0.0f && Scale <= 1.0f);
	}
	CHECK_NEAR(Sanitized.TorqueScale(0.5f), 1.0f, 1e-4);
	CHECK_NEAR(Sanitized.TorqueScale(1.0f), 0.9f, 1e-4);

	// Idle lifts stationary engine
	FEngineParams IdleParams = FEngineParams::Make(100.0f, 600.0f, 0.5f);
	IdleParams.IdleAngularVelocity = 100.0f;
	IdleParams.IdleTorqueLimit = 50.0f;
	IdleParams.EngineBrakingTorque = 60.0f;
	FEngine IdleEngine(IdleParams);
	CHECK(IdleEngine.Torque(0.0f, 0.0f) > 0.0f);
	CHECK(IdleEngine.Torque(0.0f, 100.0f) <= 1e-6f);
	CHECK_NEAR(IdleEngine.BrakingTorque(600.0f), 60.0f, 1e-4);
	CHECK_NEAR(IdleEngine.BrakingTorque(300.0f), 30.0f, 1e-4);

	// Gearbox scaling
	{
		FGraph Graph;
		auto Cockpit = Graph.AddNode(std::make_shared<FCockpitInput>());
		auto EngineNode = Graph.AddNode(std::make_shared<FEngine>(100.0f, 100.0f, 1.0f));
		auto Gearbox = Graph.AddNode(std::make_shared<FGearbox>(std::vector<float>{0.5f}, 1.0f));
		auto Wheel = Graph.AddNode(std::make_shared<FWheel>(1.0f, 5.0f, 0.3f));
		auto CPorts = PortsOf(Graph, Cockpit);
		auto EPorts = PortsOf(Graph, EngineNode);
		auto GPorts = PortsOf(Graph, Gearbox);
		auto WPorts = PortsOf(Graph, Wheel);
		CHECK(Graph.Connect(CPorts[FCockpitInput::THROTTLE_PORT], EPorts[FEngine::THROTTLE_PORT]));
		CHECK(Graph.Connect(EPorts[FEngine::SHAFT_PORT], GPorts[FGearbox::INPUT_PORT]));
		CHECK(Graph.Connect(GPorts[FGearbox::OUTPUT_PORT], WPorts[FWheel::SHAFT_PORT]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->WriteSignal(CPorts[FCockpitInput::THROTTLE_PORT], 1.0f));
		CHECK(Sim->WriteSignal(GPorts[FGearbox::GEAR_PORT], 1.0f));
		CHECK(Sim->Step(0.01f));
		const float EngineOmega = Omega(*Sim, EPorts[FEngine::SHAFT_PORT]);
		const float WheelOmega = Omega(*Sim, WPorts[FWheel::SHAFT_PORT]);
		CHECK(EngineOmega > 0.0f);
		CHECK_NEAR(WheelOmega, 0.5f * EngineOmega, 1e-4);

		// Effective inertia: 1.0 + 0.2 + 2.0*0.25 = 1.7, wheel side 1.7/0.25 = 6.8
		FGraph InertiaGraph;
		auto E2 = InertiaGraph.AddNode(std::make_shared<FEngine>(100.0f, 100.0f, 1.0f));
		auto G2 = InertiaGraph.AddNode(std::make_shared<FGearbox>(std::vector<float>{0.5f}, 0.2f));
		auto W2 = InertiaGraph.AddNode(std::make_shared<FWheel>(2.0f, 0.0f, 0.3f));
		auto E2P = PortsOf(InertiaGraph, E2);
		auto G2P = PortsOf(InertiaGraph, G2);
		auto W2P = PortsOf(InertiaGraph, W2);
		CHECK(InertiaGraph.Connect(E2P[FEngine::SHAFT_PORT], G2P[FGearbox::INPUT_PORT]));
		CHECK(InertiaGraph.Connect(G2P[FGearbox::OUTPUT_PORT], W2P[FWheel::SHAFT_PORT]));
		auto Sim2 = FSimulator::Create(std::move(InertiaGraph));
		CHECK(Sim2 != nullptr);
		CHECK(Sim2->WriteSignal(G2P[FGearbox::GEAR_PORT], 1.0f));
		float Inertia = 0.0f;
		CHECK(Sim2->EffectiveInertia(W2P[FWheel::SHAFT_PORT], Inertia));
		CHECK_NEAR(Inertia, 6.8f, 1e-4);

		// Neutral disconnects sides
		FGraph NeutralGraph;
		auto C3 = NeutralGraph.AddNode(std::make_shared<FCockpitInput>());
		auto E3 = NeutralGraph.AddNode(std::make_shared<FEngine>(100.0f, 100.0f, 1.0f));
		auto G3 = NeutralGraph.AddNode(std::make_shared<FGearbox>(std::vector<float>{0.5f}, 1.0f));
		auto W3 = NeutralGraph.AddNode(std::make_shared<FWheel>(1.0f, 5.0f, 0.3f));
		auto C3P = PortsOf(NeutralGraph, C3);
		auto E3P = PortsOf(NeutralGraph, E3);
		auto G3P = PortsOf(NeutralGraph, G3);
		auto W3P = PortsOf(NeutralGraph, W3);
		CHECK(NeutralGraph.Connect(C3P[FCockpitInput::THROTTLE_PORT], E3P[FEngine::THROTTLE_PORT]));
		CHECK(NeutralGraph.Connect(E3P[FEngine::SHAFT_PORT], G3P[FGearbox::INPUT_PORT]));
		CHECK(NeutralGraph.Connect(G3P[FGearbox::OUTPUT_PORT], W3P[FWheel::SHAFT_PORT]));
		auto Sim3 = FSimulator::Create(std::move(NeutralGraph));
		CHECK(Sim3 != nullptr);
		CHECK(Sim3->WriteSignal(C3P[FCockpitInput::THROTTLE_PORT], 1.0f));
		CHECK(Sim3->Step(0.01f));
		CHECK(Omega(*Sim3, E3P[FEngine::SHAFT_PORT]) > 0.0f);
		CHECK_NEAR(Omega(*Sim3, W3P[FWheel::SHAFT_PORT]), 0.0f, 1e-6);

		// Hot swap: remove gearbox and connect engine directly to wheel
		CHECK(Sim->Graph().RemoveNode(Gearbox));
		CHECK(Sim->Graph().Connect(EPorts[FEngine::SHAFT_PORT], WPorts[FWheel::SHAFT_PORT]));
		CHECK(Sim->Step(0.01f));
		const float E4 = Omega(*Sim, EPorts[FEngine::SHAFT_PORT]);
		const float W4 = Omega(*Sim, WPorts[FWheel::SHAFT_PORT]);
		CHECK(E4 > 0.0f);
		CHECK_NEAR(E4, W4, 1e-6);
	}

	// Idle reaches target speed
	{
		FGraph Graph;
		auto EngineNode = Graph.AddNode(std::make_shared<FEngine>(IdleParams));
		auto EPorts = PortsOf(Graph, EngineNode);
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		for (int Index = 0; Index < 2000; ++Index) { CHECK(Sim->Step(0.0025f)); }
		CHECK_NEAR(Omega(*Sim, EPorts[FEngine::SHAFT_PORT]), 100.0f, 10.0);
	}
}

static void TestSolverAndUnits()
{
	// Connected rotors share angular acceleration
	{
		FGraph Graph;
		auto Driver = Graph.AddNode(std::make_shared<FRotor>(1.0f, 2.0f));
		auto Load = Graph.AddNode(std::make_shared<FRotor>(3.0f, 0.0f));
		auto DP = PortsOf(Graph, Driver);
		auto LP = PortsOf(Graph, Load);
		CHECK(Graph.Connect(DP[0], LP[0]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->Step(0.1f));
		CHECK_NEAR(Omega(*Sim, LP[0]), 0.05f, 1e-6);
		FPortPayload P;
		CHECK(Sim->Payloads().Read(LP[0], P));
		CHECK(P.Torque == 0.0f);
	}

	// Disconnected rotors advance independently
	{
		FGraph Graph;
		auto Spinning = Graph.AddNode(std::make_shared<FRotor>(2.0f, 1.0f));
		auto Idle = Graph.AddNode(std::make_shared<FRotor>(1.0f, 0.0f));
		auto SP = PortsOf(Graph, Spinning);
		auto IP = PortsOf(Graph, Idle);
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->Step(0.1f));
		CHECK_NEAR(Omega(*Sim, SP[0]), 0.05f, 1e-6);
		CHECK(Omega(*Sim, IP[0]) == 0.0f);
	}

	// Injected torque is consumed once
	{
		FGraph Graph;
		auto Rotor = Graph.AddNode(std::make_shared<FRotor>(2.0f, 0.0f));
		auto RP = PortsOf(Graph, Rotor);
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->WriteTorque(RP[0], 4.0f));
		CHECK(Sim->Step(0.5f));
		CHECK_NEAR(Omega(*Sim, RP[0]), 1.0f, 1e-6);
		CHECK(Sim->Step(0.5f));
		CHECK_NEAR(Omega(*Sim, RP[0]), 1.0f, 1e-6);
	}

	// Brake stops shaft without overshoot or creep
	{
		FGraph Graph;
		auto Rotor = Graph.AddNode(std::make_shared<FRotor>(1.0f, 0.0f));
		auto Brake = Graph.AddNode(std::make_shared<FBrake>(1000.0f));
		auto RP = PortsOf(Graph, Rotor);
		auto BP = PortsOf(Graph, Brake);
		CHECK(Graph.Connect(RP[0], BP[FBrake::SHAFT_PORT]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->Payloads().Write(RP[0], FPortPayload::MakeRotational(0.0f, 5.0f)));
		CHECK(Sim->Payloads().Write(BP[FBrake::SHAFT_PORT], FPortPayload::MakeRotational(0.0f, 5.0f)));
		CHECK(Sim->WriteSignal(BP[FBrake::BRAKE_PORT], 1.0f));
		for (int Index = 0; Index < 10; ++Index) { CHECK(Sim->Step(0.01f)); }
		CHECK(std::fabs(Omega(*Sim, RP[0])) < 1e-6f);
		CHECK(Sim->WriteTorque(RP[0], 1.0f));
		CHECK(Sim->Payloads().Write(RP[0], FPortPayload::MakeRotational(1.0f, 0.0f)));
		for (int Index = 0; Index < 10; ++Index) { CHECK(Sim->Step(0.01f)); }
		CHECK(std::fabs(Omega(*Sim, RP[0])) < 1e-6f);
	}

	// Axle distributes torque equally
	{
		FGraph Graph;
		auto Cockpit = Graph.AddNode(std::make_shared<FCockpitInput>());
		auto EngineNode = Graph.AddNode(std::make_shared<FEngine>(100.0f, 100.0f, 1.0f));
		auto Axle = Graph.AddNode(std::make_shared<FAxle>(2, 1.0f));
		auto Left = Graph.AddNode(std::make_shared<FWheel>(1.0f, 5.0f, 0.3f));
		auto Right = Graph.AddNode(std::make_shared<FWheel>(1.0f, 5.0f, 0.3f));
		auto CP = PortsOf(Graph, Cockpit);
		auto EP = PortsOf(Graph, EngineNode);
		auto AP = PortsOf(Graph, Axle);
		auto LP = PortsOf(Graph, Left);
		auto RP = PortsOf(Graph, Right);
		CHECK(Graph.Connect(CP[FCockpitInput::THROTTLE_PORT], EP[FEngine::THROTTLE_PORT]));
		CHECK(Graph.Connect(EP[FEngine::SHAFT_PORT], AP[FAxle::INPUT_PORT]));
		CHECK(Graph.Connect(AP[FAxle::OutputPort(0)], LP[FWheel::SHAFT_PORT]));
		CHECK(Graph.Connect(AP[FAxle::OutputPort(1)], RP[FWheel::SHAFT_PORT]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->WriteSignal(CP[FCockpitInput::THROTTLE_PORT], 1.0f));
		CHECK(Sim->Step(0.01f));
		CHECK(Omega(*Sim, LP[FWheel::SHAFT_PORT]) > 0.0f);
		CHECK_NEAR(Omega(*Sim, LP[FWheel::SHAFT_PORT]), Omega(*Sim, RP[FWheel::SHAFT_PORT]), 1e-6);
	}

	// Open differential enforces mean output speed
	{
		FGraph Graph;
		auto Diff = Graph.AddNode(std::make_shared<FDifferential>(2, 0.0f, 0.5f));
		auto Left = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
		auto Right = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
		auto DP = PortsOf(Graph, Diff);
		auto LP = PortsOf(Graph, Left);
		auto RP = PortsOf(Graph, Right);
		CHECK(Graph.Connect(DP[FDifferential::OutputPort(0)], LP[FWheel::SHAFT_PORT]));
		CHECK(Graph.Connect(DP[FDifferential::OutputPort(1)], RP[FWheel::SHAFT_PORT]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->Payloads().Write(DP[FDifferential::INPUT_PORT], FPortPayload::MakeRotational(0.0f, 5.0f)));
		CHECK(Sim->Step(0.01f));
		const float InputOmega = Omega(*Sim, DP[FDifferential::INPUT_PORT]);
		const float LeftOmega = Omega(*Sim, LP[FWheel::SHAFT_PORT]);
		const float RightOmega = Omega(*Sim, RP[FWheel::SHAFT_PORT]);
		CHECK_NEAR(InputOmega, 0.5f * (LeftOmega + RightOmega), 1e-4);
		CHECK(LeftOmega > 0.0f);
	}

	// Internal coupling and edges form islands
	{
		FGraph Graph;
		auto First = Graph.AddNode(std::make_shared<FShaftUnit>());
		auto Second = Graph.AddNode(std::make_shared<FShaftUnit>());
		auto Third = Graph.AddNode(std::make_shared<FShaftUnit>());
		(void)Third;
		auto FP = PortsOf(Graph, First);
		auto SP = PortsOf(Graph, Second);
		CHECK(Graph.Connect(FP[0], SP[0]));
		FCompiledVehicle Compiled;
		FCompileError Error;
		CHECK(Compile(Graph, Compiled, &Error));
		CHECK(Compiled.DrivetrainIslands().size() == 2);
		size_t TotalPorts = 0;
		bool bFoundCoupled = false;
		for (const FDrivetrainIsland& Island : Compiled.DrivetrainIslands())
		{
			TotalPorts += Island.Ports().size();
			if (Island.Ports().size() == 4)
			{
				bFoundCoupled = true;
				CHECK(std::find(Island.Ports().begin(), Island.Ports().end(), FP[0]) != Island.Ports().end());
				CHECK(std::find(Island.Ports().begin(), Island.Ports().end(), SP[0]) != Island.Ports().end());
			}
		}
		CHECK(bFoundCoupled);
		CHECK(TotalPorts == 6);
	}

	// Connected rotors effective inertia
	{
		FGraph Graph;
		auto Driver = Graph.AddNode(std::make_shared<FRotor>(1.0f, 0.0f));
		auto Load = Graph.AddNode(std::make_shared<FRotor>(3.0f, 0.0f));
		auto DP = PortsOf(Graph, Driver);
		auto LP = PortsOf(Graph, Load);
		CHECK(Graph.Connect(DP[0], LP[0]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		float Inertia = 0.0f;
		CHECK(Sim->EffectiveInertia(LP[0], Inertia));
		CHECK_NEAR(Inertia, 4.0f, 1e-6);
	}
}

static void TestSpatial()
{
	// Spatial chain compiles joint sequence
	{
		FGraph Graph;
		const float Mount[3] = {0.5f, 0.0f, 1.0f};
		auto Chassis = Graph.AddNode(std::make_shared<FChassis>(std::vector<CirrovaContainer::FFrame>{CirrovaContainer::FFrame::FromTranslation(Mount)}));
		auto Suspension = Graph.AddNode(std::make_shared<FSuspension>(30.0f, 3.0f, 0.2f, 0.1f, 0.3f));
		auto Knuckle = Graph.AddNode(std::make_shared<FSteeringKnuckle>(50.0f));
		auto Wheel = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
		auto CP = PortsOf(Graph, Chassis);
		auto SP = PortsOf(Graph, Suspension);
		auto KP = PortsOf(Graph, Knuckle);
		auto WP = PortsOf(Graph, Wheel);
		CHECK(Graph.Connect(CP[0], SP[FSuspension::TOP_PORT]));
		CHECK(Graph.Connect(SP[FSuspension::BOTTOM_PORT], KP[FSteeringKnuckle::TOP_PORT]));
		CHECK(Graph.Connect(KP[FSteeringKnuckle::BOTTOM_PORT], WP[FWheel::MOUNT_PORT]));
		FCompiledVehicle Compiled;
		FCompileError Error;
		CHECK(Compile(Graph, Compiled, &Error));
		const auto& Links = Compiled.SpatialLinks();
		CHECK(Links.size() == 3);
		CHECK(Links[0].Joint.Kind == EJointKind::PrismaticSpring);
		CHECK_NEAR(Links[0].Joint.Stiffness, 30.0f, 1e-5);
		CHECK(Links[1].Joint.Kind == EJointKind::Revolute);
		CHECK_NEAR(Links[1].Joint.Axis[1], 1.0f, 1e-5);
		CHECK(Links[1].ControlPort.has_value());
		CHECK(*Links[1].ControlPort == KP[FSteeringKnuckle::STEERING_PORT]);
		CHECK(Links[2].Joint.Kind == EJointKind::Revolute);
		CHECK_NEAR(Links[2].Joint.Axis[0], 1.0f, 1e-5);
		CHECK(Links[2].Child == Wheel);
		CHECK_NEAR(Links[2].PoseInRoot.Translation[0], 0.5f, 1e-6);
		CHECK_NEAR(Links[2].PoseInRoot.Translation[1], -0.2f, 1e-6);
		CHECK_NEAR(Links[2].PoseInRoot.Translation[2], 1.0f, 1e-6);
		CHECK(Links[2].PoseInRoot.Rotation[3] == 1.0f);
	}

	// Removing intermediate units yields hard mount
	{
		FGraph Graph;
		auto Chassis = Graph.AddNode(std::make_shared<FChassis>(std::vector<CirrovaContainer::FFrame>{CirrovaContainer::FFrame::Identity()}));
		auto Wheel = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
		auto CP = PortsOf(Graph, Chassis);
		auto WP = PortsOf(Graph, Wheel);
		CHECK(Graph.Connect(CP[0], WP[FWheel::MOUNT_PORT]));
		FCompiledVehicle Compiled;
		FCompileError Error;
		CHECK(Compile(Graph, Compiled, &Error));
		const auto& Links = Compiled.SpatialLinks();
		CHECK(Links.size() == 1);
		CHECK(Links[0].Parent == Chassis);
		CHECK(Links[0].Child == Wheel);
		CHECK(Links[0].Joint.Kind == EJointKind::Revolute);
		CHECK_NEAR(Links[0].Joint.Axis[0], 1.0f, 1e-5);
		CHECK(!Links[0].ControlPort.has_value());
	}

	// Spatial cycle rejected
	{
		FGraph Graph;
		auto Chassis = Graph.AddNode(std::make_shared<FChassis>(std::vector<CirrovaContainer::FFrame>{CirrovaContainer::FFrame::Identity(), CirrovaContainer::FFrame::Identity()}));
		auto Suspension = Graph.AddNode(std::make_shared<FSuspension>(30.0f, 3.0f, 0.2f, 0.1f, 0.3f));
		auto CP = PortsOf(Graph, Chassis);
		auto SP = PortsOf(Graph, Suspension);
		CHECK(Graph.Connect(CP[0], SP[FSuspension::TOP_PORT]));
		CHECK(Graph.Connect(CP[1], SP[FSuspension::BOTTOM_PORT]));
		FCompiledVehicle Compiled;
		FCompileError Error;
		CHECK(!Compile(Graph, Compiled, &Error));
		CHECK(Error.Kind == ECompileErrorKind::SpatialCycle);
	}

	// Disconnected spatial component rejected
	{
		FGraph Graph;
		(void)Graph.AddNode(std::make_shared<FChassis>(std::vector<CirrovaContainer::FFrame>{CirrovaContainer::FFrame::Identity()}));
		auto OrphanChassis = Graph.AddNode(std::make_shared<FChassis>(std::vector<CirrovaContainer::FFrame>{CirrovaContainer::FFrame::Identity()}));
		auto Orphan = Graph.AddNode(std::make_shared<FSuspension>(30.0f, 3.0f, 0.2f, 0.1f, 0.3f));
		auto OP = PortsOf(Graph, OrphanChassis);
		auto SP = PortsOf(Graph, Orphan);
		CHECK(Graph.Connect(OP[0], SP[FSuspension::TOP_PORT]));
		FCompiledVehicle Compiled;
		FCompileError Error;
		CHECK(!Compile(Graph, Compiled, &Error));
		CHECK(Error.Kind == ECompileErrorKind::SpatialDisconnected);
	}

	// Knuckle brake torque acts on wheel shaft
	{
		FGraph Graph;
		auto EngineNode = Graph.AddNode(std::make_shared<FEngine>(20.0f, 100.0f, 1.0f));
		auto Knuckle = Graph.AddNode(std::make_shared<FSteeringKnuckle>(50.0f));
		auto Wheel = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
		auto EP = PortsOf(Graph, EngineNode);
		auto KP = PortsOf(Graph, Knuckle);
		auto WP = PortsOf(Graph, Wheel);
		CHECK(Graph.Connect(EP[FEngine::SHAFT_PORT], WP[FWheel::SHAFT_PORT]));
		CHECK(Graph.Connect(KP[FSteeringKnuckle::SHAFT_PORT], WP[FWheel::SHAFT_PORT]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->WriteSignal(EP[FEngine::THROTTLE_PORT], 1.0f));
		CHECK(Sim->Step(0.01f));
		const float Before = Omega(*Sim, WP[FWheel::SHAFT_PORT]);
		CHECK(Sim->WriteSignal(KP[FSteeringKnuckle::BRAKE_PORT], 1.0f));
		CHECK(Sim->Step(0.01f));
		const float After = Omega(*Sim, WP[FWheel::SHAFT_PORT]);
		CHECK(Before > 0.0f);
		CHECK(After < Before);
	}
}

static void TestModesExternalFork()
{
	// External module in graph, compile metadata and step
	{
		FGraph Graph;
		auto EngineNode = Graph.AddNode(std::make_shared<FEngine>(100.0f, 100.0f, 1.0f));
		auto Wheel = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
		auto External = Graph.AddNode(std::make_shared<FExternalModule>(FExternalModule::WithMetadata(
			1001, 9001, EExecutionClass::Drivetrain1D,
			std::vector<FPortDescriptor>{
				Desc("a", EDomain::Rotational1D, EDirection::Bidirectional),
				Desc("b", EDomain::Rotational1D, EDirection::Bidirectional)})));
		auto EP = PortsOf(Graph, EngineNode);
		auto WP = PortsOf(Graph, Wheel);
		auto XP = PortsOf(Graph, External);
		CHECK(Graph.Connect(EP[FEngine::SHAFT_PORT], XP[0]));
		CHECK(Graph.Connect(XP[1], WP[FWheel::SHAFT_PORT]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		const auto& Modules = Sim->Compiled().Modules();
		CHECK(Modules.size() == 1);
		CHECK(Modules[0].Node == External);
		CHECK(Modules[0].Metadata.ModuleType == 1001);
		CHECK(Modules[0].Metadata.StableId == 9001);
		CHECK(Modules[0].Metadata.ExecutionClass == EExecutionClass::Drivetrain1D);
		CHECK(Modules[0].Ports.size() == 2);
		CHECK(Sim->WriteSignal(EP[FEngine::THROTTLE_PORT], 1.0f));
		CHECK(Sim->Step(0.01f));
		CHECK(Omega(*Sim, WP[FWheel::SHAFT_PORT]) > 0.0f);
	}

	// Mode resolution, capabilities, duplicate stable id
	{
		FGraph Graph;
		auto Source = Graph.AddNode(std::make_shared<FExternalModule>(FExternalModule::WithMetadata(
			0, 5000, EExecutionClass::Signal,
			std::vector<FPortDescriptor>{Desc("out", EDomain::SignalScalar, EDirection::Output)})));
		auto Wheel = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
		FExecutionModeDesc Mode1;
		Mode1.ModeId = 1;
		Mode1.ClassMask = ExecutionClassBit(EExecutionClass::Effector);
		Mode1.RequiredPorts = {0};
		FExecutionModeDesc Mode2;
		Mode2.ModeId = 2;
		Mode2.ClassMask = ExecutionClassBit(EExecutionClass::Drivetrain1D) | ExecutionClassBit(EExecutionClass::Effector);
		Mode2.RequiredCapabilities = 1;
		Mode2.RequiredPorts = {0, 1};
		auto Module = Graph.AddNode(std::make_shared<FExternalModule>(FExternalModule::WithMetadataAndModes(
			2001, 5001, EExecutionClass::Effector,
			std::vector<FPortDescriptor>{
				Desc("signal", EDomain::SignalScalar, EDirection::Input),
				Desc("shaft", EDomain::Rotational1D, EDirection::Bidirectional)},
			std::vector<FExecutionModeDesc>{Mode1, Mode2})));
		auto SP = PortsOf(Graph, Source);
		auto WP = PortsOf(Graph, Wheel);
		auto MP = PortsOf(Graph, Module);
		CHECK(Graph.Connect(SP[0], MP[0]));
		CHECK(Graph.Connect(MP[1], WP[FWheel::SHAFT_PORT]));

		FCompileError Error;
		auto Sim = FSimulator::Create(Graph, 0, &Error);
		CHECK(Sim != nullptr);
		const auto& Modules = Sim->Compiled().Modules();
		CHECK(Modules.size() == 2);
		const FCompiledModule* Target = nullptr;
		for (const FCompiledModule& Entry : Modules)
		{
			if (Entry.Metadata.StableId == 5001) { Target = &Entry; }
		}
		CHECK(Target != nullptr);
		if (Target)
		{
			CHECK(Target->ModeId == 1);
			CHECK(Target->ClassMask == ExecutionClassBit(EExecutionClass::Effector));
			CHECK(Target->Metadata.ExecutionClass == EExecutionClass::Effector);
		}

		Sim->SetCapabilities(1);
		CHECK(Sim->Recompile(&Error));
		const FCompiledModule* Target2 = nullptr;
		for (const FCompiledModule& Entry : Sim->Compiled().Modules())
		{
			if (Entry.Metadata.StableId == 5001) { Target2 = &Entry; }
		}
		CHECK(Target2 != nullptr);
		if (Target2)
		{
			CHECK(Target2->ModeId == 2);
			CHECK(Target2->ClassMask == (ExecutionClassBit(EExecutionClass::Drivetrain1D) | ExecutionClassBit(EExecutionClass::Effector)));
			CHECK(Target2->Metadata.ExecutionClass == EExecutionClass::Drivetrain1D);
		}

		// Duplicate stable id rejected
		auto Duplicate = Sim->Graph().AddNode(std::make_shared<FExternalModule>(FExternalModule::WithMetadataAndModes(
			2001, 5001, EExecutionClass::Effector,
			std::vector<FPortDescriptor>{
				Desc("signal", EDomain::SignalScalar, EDirection::Input),
				Desc("shaft", EDomain::Rotational1D, EDirection::Bidirectional)},
			std::vector<FExecutionModeDesc>{Mode1})));
		CHECK(!Sim->Recompile(&Error));
		CHECK(Error.Kind == ECompileErrorKind::DuplicateStableId);
		CHECK(Sim->Graph().RemoveNode(Duplicate));
		CHECK(Sim->Recompile(&Error));
	}

	// Fork and payload inheritance
	{
		FGraph Graph;
		auto Wheel = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
		auto WheelPorts = PortsOf(Graph, Wheel);
		auto Base = FSimulator::Create(std::move(Graph));
		CHECK(Base != nullptr);
		CHECK(Base->WriteTorque(WheelPorts[0], 42.0f));
		CHECK(Base->Step(1.0f));
		CHECK_NEAR(Omega(*Base, WheelPorts[0]), 42.0f, 1e-6);

		auto BranchA = Base->ForkTopology();
		auto BranchB = Base->ForkTopology();
		CHECK(BranchA != nullptr && BranchB != nullptr);
		CHECK_NEAR(Omega(*BranchA, WheelPorts[0]), 0.0f, 1e-6);
		CHECK(BranchA->Payloads().Write(WheelPorts[0], FPortPayload::MakeRotational(3.0f, 7.0f)));
		CHECK(BranchB->InheritPayloads(*BranchA) == EInheritResult::Ok);
		CHECK_NEAR(Omega(*BranchB, WheelPorts[0]), 7.0f, 1e-6);
		FPortPayload P;
		CHECK(BranchB->Payloads().Read(WheelPorts[0], P));
		CHECK_NEAR(P.Torque, 3.0f, 1e-6);

		FSimulator Unrelated;
		CHECK(BranchA->InheritPayloads(Unrelated) == EInheritResult::Unrelated);
		CHECK(BranchA->InheritPayloads(*BranchA) == EInheritResult::Ok);
		BranchA->Graph().AddNode(std::make_shared<FEngine>(10.0f, 10.0f, 1.0f));
		CHECK(BranchA->Graph().IsDirty());
		CHECK(BranchB->InheritPayloads(*BranchA) == EInheritResult::DirtyPlan);
	}
}

static void TestTireAndSuspension()
{
	FTireModel Model = FTireModel::New(1.0f, 100.0f);
	auto Motion = [](float AngularVelocity, float GroundSpeed)
	{
		FWheelMotion M;
		M.AngularVelocity = AngularVelocity;
		M.GroundSpeed = GroundSpeed;
		M.Radius = 0.5f;
		M.Inertia = 1.0f;
		return M;
	};

	{
		FTireForces Forces = Model.ImpulseForces(Motion(0.0f, 0.0f), 0.0f, 0.0f, 500.0f, 0.01f);
		CHECK(Forces.Longitudinal == 0.0f && Forces.Lateral == 0.0f && Forces.WheelTorque == 0.0f);
	}
	{
		FTireForces Forces = Model.ImpulseForces(Motion(10.0f, 0.0f), 0.0f, 0.0f, 500.0f, 0.01f);
		CHECK_NEAR(Forces.Longitudinal, 500.0f, 1e-3);
		CHECK_NEAR(Forces.WheelTorque, -250.0f, 1e-3);
	}
	{
		FTireForces Forces = Model.ImpulseForces(Motion(0.0f, 1.0f), 0.0f, 0.0f, 1000.0f, 0.01f);
		CHECK_NEAR(Forces.Longitudinal, -400.0f, 1e-3);
		CHECK_NEAR(Forces.WheelTorque, 200.0f, 1e-3);
	}
	{
		FTireForces Forces = Model.ImpulseForces(Motion(10.0f, 0.0f), 1.0f, 0.0f, 500.0f, 0.01f);
		CHECK_NEAR(std::hypot(Forces.Longitudinal, Forces.Lateral), 500.0f, 1e-3);
	}
	{
		FTireForces Forces = Model.ImpulseForces(Motion(10.0f, 0.0f), 0.5f, 0.0f, -10.0f, 0.01f);
		CHECK(Forces == FTireForces{});
	}
	{
		FTireForces Forces = Model.ImpulseForces(Motion(10.0f, 0.0f), std::nanf(""), 0.0f, 500.0f, 0.01f);
		CHECK(Forces == FTireForces{});
	}
	{
		FTireForces Forces = Model.ImpulseForces(Motion(0.0f, 0.0f), 0.0f, 1.0f, 1000.0f, 0.01f);
		CHECK_NEAR(Forces.Lateral, -100.0f, 1e-3);
	}
	{
		FTireForces Forces = Model.ImpulseForces(Motion(0.0f, 5.0f), 0.0f, 1.0f, 1000.0f, 0.01f);
		CHECK_NEAR(Forces.Lateral, 0.0f, 1e-6);
	}
	{
		FTireForces Forces = Model.ImpulseForces(Motion(0.0f, 0.0f), 0.0f, 10.0f, 100.0f, 0.01f);
		CHECK_NEAR(Forces.Lateral, -100.0f, 1e-3);
	}
	{
		FTireForces Forces = Model.ImpulseForces(Motion(0.0f, 0.0f), 0.0f, std::nanf(""), 1000.0f, 0.01f);
		CHECK(Forces.Lateral == 0.0f);
	}
	{
		FTireModel LoadModel = FTireModel::New(1.0f, 100.0f);
		LoadModel.LoadSensitivity = 0.1f;
		LoadModel.ReferenceLoad = 1000.0f;
		const float Reference = LoadModel.ImpulseForces(Motion(0.0f, 10.0f), 0.0f, 0.0f, 1000.0f, 0.01f).Longitudinal;
		const float High = LoadModel.ImpulseForces(Motion(0.0f, 10.0f), 0.0f, 0.0f, 4000.0f, 0.01f).Longitudinal;
		CHECK_NEAR(Reference, -1000.0f, 1e-2);
		const float Expected = -4000.0f * std::pow(4.0f, -0.1f);
		CHECK_NEAR(High, Expected, 1e-1);
		CHECK(High > -4000.0f);
	}
	{
		FTireConstraint Constraint = Model.ConstraintForces(0.0f, 0.1f, 0.0f, 500.0f);
		CHECK_NEAR(Constraint.LongitudinalLimit, 500.0f, 1e-3);
		CHECK_NEAR(Constraint.LateralLimit, 500.0f, 1e-3);
		CHECK_NEAR(Constraint.StaticLongitudinalLimit, 500.0f, 1e-3);
		CHECK_NEAR(Constraint.StaticLateralLimit, 500.0f, 1e-3);
		CHECK_NEAR(Constraint.LateralForce, -10.0f, 1e-3);
		CHECK(Constraint.RollingForce == 0.0f);
	}
	{
		FTireModel Separate = FTireModel::New(1.0f, 100.0f);
		Separate.LateralFrictionCoefficient = 0.4f;
		Separate.StaticFrictionScale = 1.25f;
		FTireConstraint Constraint = Separate.ConstraintForces(0.0f, 0.0f, 0.0f, 1000.0f);
		CHECK_NEAR(Constraint.LongitudinalLimit, 1000.0f, 1e-3);
		CHECK_NEAR(Constraint.LateralLimit, 400.0f, 1e-3);
		CHECK_NEAR(Constraint.StaticLongitudinalLimit, 1250.0f, 1e-3);
		CHECK_NEAR(Constraint.StaticLateralLimit, 500.0f, 1e-3);
	}
	{
		CHECK(Model.ConstraintForces(std::nanf(""), 0.0f, 0.0f, 500.0f) == FTireConstraint{});
		CHECK(Model.ConstraintForces(0.0f, 0.0f, 0.0f, -1.0f) == FTireConstraint{});
	}
	{
		FTireModel NonFiniteLateral = FTireModel::New(1.0f, std::numeric_limits<float>::quiet_NaN());
		const FTireForces Forces = NonFiniteLateral.ImpulseForces(Motion(10.0f, 0.0f), 0.0f, 0.0f, 500.0f, 0.01f);
		CHECK_NEAR(Forces.Longitudinal, 500.0f, 1e-3);
		CHECK(std::isfinite(Forces.Lateral));
		const FTireConstraint Constraint = NonFiniteLateral.ConstraintForces(0.0f, 0.0f, 0.0f, 1000.0f);
		CHECK(std::isfinite(Constraint.LateralForce) && Constraint.LateralForce == 0.0f);
		CHECK_NEAR(Constraint.LongitudinalLimit, 1000.0f, 1e-3);
	}
	{
		FTireModel Unequal = FTireModel::New(1.0f, 100.0f);
		Unequal.LateralFrictionCoefficient = 0.5f;
		FTireForces Forces = Unequal.ImpulseForces(Motion(10.0f, 0.0f), 1.0f, 0.0f, 1000.0f, 0.01f);
		const float Normalized = std::hypot(Forces.Longitudinal / 1000.0f, Forces.Lateral / 500.0f);
		CHECK(Normalized <= 1.0f + 1e-5f);
		CHECK(Forces.Longitudinal > 0.0f);
		CHECK(Forces.Lateral < 0.0f);
	}
	{
		FTireModel LowLateral = FTireModel::New(1.0f, 100.0f);
		LowLateral.LateralFrictionCoefficient = 0.05f;
		FTireConstraint Constraint = LowLateral.ConstraintForces(0.0f, 1.0f, 0.0f, 1000.0f);
		CHECK_NEAR(Constraint.LateralLimit, 50.0f, 1e-3);
		CHECK_NEAR(Constraint.LateralForce, -50.0f, 1e-3);
	}
	{
		FTireModel Clamped = FTireModel::New(1.0f, 100.0f);
		Clamped.StaticFrictionScale = 3.0f;
		CHECK_NEAR(Clamped.ConstraintForces(0.0f, 0.0f, 0.0f, 1000.0f).StaticLongitudinalLimit, 2000.0f, 1e-3);
		Clamped.StaticFrictionScale = -1.0f;
		CHECK_NEAR(Clamped.ConstraintForces(0.0f, 0.0f, 0.0f, 1000.0f).StaticLongitudinalLimit, 1000.0f, 1e-3);
	}
	{
		FTireModel NoLateral = FTireModel::New(1.0f, 100.0f);
		NoLateral.LateralFrictionCoefficient = 0.0f;
		FTireForces Forces = NoLateral.ImpulseForces(Motion(10.0f, 0.0f), 0.5f, 0.0f, 500.0f, 0.01f);
		CHECK_NEAR(Forces.Longitudinal, 500.0f, 1e-3);
		CHECK(Forces.Lateral == 0.0f);
	}
	{
		FTireModel InvalidRef = FTireModel::New(1.0f, 100.0f);
		InvalidRef.LoadSensitivity = 0.5f;
		InvalidRef.ReferenceLoad = 0.0f;
		FTireForces Forces = InvalidRef.ImpulseForces(Motion(0.0f, 10.0f), 0.0f, 0.0f, 2000.0f, 0.01f);
		CHECK_NEAR(Forces.Longitudinal, -2000.0f, 1e-3);
	}
	{
		FTireModel Rolling = FTireModel::New(1.0f, 100.0f);
		Rolling.RollingResistance = 0.02f;
		FTireForces Forward = Rolling.ImpulseForces(Motion(10.0f, 5.0f), 0.0f, 0.0f, 1000.0f, 0.01f);
		CHECK_NEAR(Forward.Longitudinal, -20.0f, 1e-3);
		CHECK(Forward.WheelTorque == 0.0f);
		FTireForces Backward = Rolling.ImpulseForces(Motion(-10.0f, -5.0f), 0.0f, 0.0f, 1000.0f, 0.01f);
		CHECK_NEAR(Backward.Longitudinal, 20.0f, 1e-3);
		CHECK(Backward.WheelTorque == 0.0f);
		FTireForces Stationary = Rolling.ImpulseForces(Motion(0.0f, 0.0f), 0.0f, 0.0f, 1000.0f, 0.01f);
		CHECK(Stationary.Longitudinal == 0.0f);
		Rolling.RollingResistance = 0.0f;
		FTireForces NoRolling = Rolling.ImpulseForces(Motion(10.0f, 5.0f), 0.0f, 0.0f, 1000.0f, 0.01f);
		CHECK(NoRolling.Longitudinal == 0.0f);
	}
	{
		CHECK(Model.ImpulseForces(Motion(10.0f, 0.0f), 0.0f, 0.0f, 500.0f, 0.0f).Longitudinal == 0.0f);
		CHECK(Model.ImpulseForces(Motion(10.0f, 0.0f), 0.0f, 0.0f, 500.0f, -0.01f).Longitudinal == 0.0f);
		FWheelMotion NoRadius = Motion(10.0f, 0.0f); NoRadius.Radius = 0.0f;
		CHECK(Model.ImpulseForces(NoRadius, 0.0f, 0.0f, 500.0f, 0.01f).Longitudinal == 0.0f);
		FWheelMotion NoInertia = Motion(10.0f, 0.0f); NoInertia.Inertia = 0.0f;
		CHECK(Model.ImpulseForces(NoInertia, 0.0f, 0.0f, 500.0f, 0.01f).Longitudinal == 0.0f);
	}

	// Suspension helpers
	CHECK_NEAR(SuspensionNormalForce(100.0f, 10.0f, 0.1f, 0.0f), 10.0f, 1e-5);
	CHECK(SuspensionNormalForce(100.0f, 10.0f, -0.1f, 0.0f) == 0.0f);
	CHECK(SuspensionNormalForce(std::numeric_limits<float>::infinity(), 0.0f, 0.1f, 0.0f) == 0.0f);
	CHECK(SuspensionNormalForce(
		100.0f, 10.0f, 0.1f, std::numeric_limits<float>::infinity()) == 0.0f);
	CHECK_NEAR(AntiRollForce(1000.0f, 0.06f, 0.04f), 20.0f, 1e-5);
	CHECK_NEAR(AntiRollForce(1000.0f, 0.06f, 0.04f) + AntiRollForce(1000.0f, 0.04f, 0.06f), 0.0f, 1e-5);
	CHECK(AntiRollForce(0.0f, 0.1f, 0.0f) == 0.0f);
	CHECK(AntiRollForce(-1000.0f, 0.1f, 0.0f) == 0.0f);
	CHECK(AntiRollForce(1000.0f, std::nanf(""), 0.0f) == 0.0f);
	CHECK(AntiRollForce(1000.0f, 0.1f, std::numeric_limits<float>::infinity()) == 0.0f);
	CHECK(AntiRollForce(
		1000.0f,
		std::numeric_limits<float>::max(),
		-std::numeric_limits<float>::max()) == 0.0f);
}

static void TestSimulatorSignalPreservation()
{
	FGraph Graph;
	auto Wheel = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
	auto WheelPorts = PortsOf(Graph, Wheel);
	auto Sim = FSimulator::Create(std::move(Graph));
	CHECK(Sim != nullptr);
	FPortPayload Pending = FPortPayload::MakeRotational(8.0f, 3.0f);
	CHECK(Sim->Payloads().Write(WheelPorts[FWheel::SHAFT_PORT], Pending));
	auto EngineNode = Sim->Graph().AddNode(std::make_shared<FEngine>(100.0f, 100.0f, 1.0f));
	auto EnginePorts = PortsOf(Sim->Graph(), EngineNode);
	CHECK(Sim->Graph().Connect(EnginePorts[FEngine::SHAFT_PORT], WheelPorts[FWheel::SHAFT_PORT]));
	CHECK(Sim->SyncSignals());
	FPortPayload After;
	CHECK(Sim->Payloads().Read(WheelPorts[FWheel::SHAFT_PORT], After));
	CHECK(After == Pending);
	CHECK_NEAR(Omega(*Sim, EnginePorts[FEngine::SHAFT_PORT]), 0.0f, 1e-6);
}

}

namespace CirrovaSelfTest
{
namespace
{
	struct FLimitedRotor final : public IUnit
	{
		float Inertia = 1.0f;
		float Torque = 0.0f;
		float Limit = 0.0f;

		std::vector<FPortDescriptor> PortDescriptors() const override
		{
			return {Desc("shaft", EDomain::Rotational1D, EDirection::Bidirectional, 2)};
		}
		float RotationalInertia() const override { return Inertia; }
		float PortTorque(const FUnitContext&, size_t) const override { return Torque; }
		float MaxAngularVelocity() const override { return Limit; }
	};

	struct FDifferentialTestOutcome
	{
		float InputOmega = 0.0f;
		float LeftOmega = 0.0f;
		float RightOmega = 0.0f;
		bool bValid = false;
	};
}

static FRotationalCoupling GearCoupling(const std::shared_ptr<FGearbox>& Gearbox, const float GearSignal)
{
	FGraph Graph;
	auto Node = Graph.AddNode(Gearbox);
	auto Ports = PortsOf(Graph, Node);
	FPortPayloads Payloads;
	Payloads.Rebuild(Graph);
	Payloads.Write(Ports[FGearbox::GEAR_PORT], FPortPayload::MakeSignal(GearSignal));
	const FUnitContext Context(Ports, Payloads);
	return Gearbox->RotationalCoupling(Context);
}

static FDifferentialTestOutcome RunDifferentialWeights(const std::vector<float>& Weights)
{
	FDifferentialTestOutcome Outcome;
	FGraph Graph;
	auto DiffUnit = std::make_shared<FDifferential>(2, 0.0f, 0.5f);
	if (!Weights.empty()) { DiffUnit->SetOutputWeights(Weights); }
	auto Diff = Graph.AddNode(DiffUnit);
	auto Left = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
	auto Right = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
	auto DP = PortsOf(Graph, Diff);
	auto LP = PortsOf(Graph, Left);
	auto RP = PortsOf(Graph, Right);
	CHECK(Graph.Connect(DP[FDifferential::OutputPort(0)], LP[FWheel::SHAFT_PORT]));
	CHECK(Graph.Connect(DP[FDifferential::OutputPort(1)], RP[FWheel::SHAFT_PORT]));
	auto Sim = FSimulator::Create(std::move(Graph));
	if (!Sim) { return Outcome; }
	if (!Sim->Payloads().Write(DP[FDifferential::INPUT_PORT], FPortPayload::MakeRotational(0.0f, 5.0f)))
	{
		return Outcome;
	}
	if (!Sim->Step(0.01f)) { return Outcome; }
	Outcome.InputOmega = Omega(*Sim, DP[FDifferential::INPUT_PORT]);
	Outcome.LeftOmega = Omega(*Sim, LP[FWheel::SHAFT_PORT]);
	Outcome.RightOmega = Omega(*Sim, RP[FWheel::SHAFT_PORT]);
	Outcome.bValid = true;
	return Outcome;
}

static void TestMotorAndGearboxExtensions()
{
	// FMotor 扭矩曲线与边界（含与共享纯函数同公式校验）
	FMotor Motor(100.0f, 6000.0f, 0.2f);
	CHECK_NEAR(Motor.RotationalInertia(), 0.2f, 1e-6);
	const float MotorMaxOmega = 6000.0f * 2.0f * 3.14159265358979323846f / 60.0f;
	CHECK_NEAR(Motor.Torque(1.0f, 0.0f), 50.0f, 1e-3);
	CHECK_NEAR(Motor.Torque(0.5f, 0.0f), 25.0f, 1e-3);
	CHECK_NEAR(Motor.Torque(1.0f, 0.5f * MotorMaxOmega), 100.0f, 1e-2);
	CHECK_NEAR(Motor.Torque(1.0f, MotorMaxOmega), 0.0f, 1e-3);
	CHECK_NEAR(Motor.Torque(1.0f, 1.5f * MotorMaxOmega), 0.0f, 1e-4);
	CHECK_NEAR(Motor.Torque(-1.0f, 0.0f), 0.0f, 1e-6);
	CHECK_NEAR(Motor.Torque(2.0f, 0.0f), 50.0f, 1e-3);
	CHECK(Motor.Torque(std::nanf(""), 0.0f) == 0.0f);
	CHECK(std::isfinite(Motor.Torque(1.0f, std::numeric_limits<float>::infinity())));
	for (const float Ratio : {0.0f, 0.07f, 0.25f, 0.5f, 0.85f, 0.95f, 0.999f, 1.0f})
	{
		CHECK_NEAR(Motor.TorqueScale(Ratio), EvaluateMotorShape(Ratio), 1e-6);
		CHECK_NEAR(Motor.Torque(1.0f, Ratio * MotorMaxOmega), 100.0f * EvaluateMotorShape(Ratio), 1e-2);
	}
	FMotor ZeroMotor(100.0f, 0.0f, 0.2f);
	CHECK_NEAR(ZeroMotor.Torque(1.0f, 0.0f), 0.0f, 1e-6);
	CHECK_NEAR(ZeroMotor.Torque(1.0f, 100.0f), 0.0f, 1e-6);
	CHECK_NEAR(ZeroMotor.TorqueScale(0.5f), 0.0f, 1e-6);
	FMotor BadMotor(std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), -1.0f);
	CHECK(BadMotor.RotationalInertia() == 0.0f);
	CHECK(BadMotor.Torque(1.0f, 0.0f) == 0.0f);
	CHECK(Motor.PortDescriptors().size() == 2);

	// FMotor 经求解器驱动车轮
	{
		FGraph Graph;
		auto Cockpit = Graph.AddNode(std::make_shared<FCockpitInput>());
		auto MotorNode = Graph.AddNode(std::make_shared<FMotor>(200.0f, 6000.0f, 0.2f));
		auto Wheel = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
		auto CP = PortsOf(Graph, Cockpit);
		auto MP = PortsOf(Graph, MotorNode);
		auto WP = PortsOf(Graph, Wheel);
		CHECK(Graph.Connect(CP[FCockpitInput::THROTTLE_PORT], MP[FMotor::THROTTLE_PORT]));
		CHECK(Graph.Connect(MP[FMotor::SHAFT_PORT], WP[FWheel::SHAFT_PORT]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->WriteSignal(CP[FCockpitInput::THROTTLE_PORT], 1.0f));
		CHECK(Sim->Step(0.01f));
		CHECK(Omega(*Sim, WP[FWheel::SHAFT_PORT]) > 0.0f);
	}

	// FGearbox 有符号挡位与主减速
	auto GearUnit = std::make_shared<FGearbox>(std::vector<float>{3.0f, 1.5f}, std::vector<float>{2.5f}, 4.0f, 0.1f);
	CHECK(GearUnit->ForwardGearCount() == 2);
	CHECK(GearUnit->ReverseGearCount() == 1);
	CHECK_NEAR(GearUnit->FinalDriveRatio(), 4.0f, 1e-6);
	CHECK_NEAR(GearUnit->GearRatio(1), 12.0f, 1e-5);
	CHECK_NEAR(GearUnit->GearRatio(2), 6.0f, 1e-5);
	CHECK_NEAR(GearUnit->GearRatio(-1), -10.0f, 1e-5);
	CHECK(GearUnit->GearRatio(0) == 0.0f);
	CHECK(GearUnit->GearRatio(3) == 0.0f);
	CHECK(GearUnit->GearRatio(-2) == 0.0f);
	{
		const FRotationalCoupling Forward1 = GearCoupling(GearUnit, 1.0f);
		CHECK(Forward1.Kind == FRotationalCoupling::EKind::Ratios);
		CHECK(Forward1.Ratios.size() == 1);
		if (Forward1.Ratios.size() == 1)
		{
			CHECK(Forward1.Ratios[0].first == FGearbox::OUTPUT_PORT);
			CHECK_NEAR(Forward1.Ratios[0].second, 12.0f, 1e-5);
		}
		const FRotationalCoupling Rounded = GearCoupling(GearUnit, 1.6f);
		CHECK(Rounded.Kind == FRotationalCoupling::EKind::Ratios);
		if (Rounded.Ratios.size() == 1) { CHECK_NEAR(Rounded.Ratios[0].second, 6.0f, 1e-5); }
		const FRotationalCoupling Reverse = GearCoupling(GearUnit, -1.0f);
		CHECK(Reverse.Kind == FRotationalCoupling::EKind::Ratios);
		if (Reverse.Ratios.size() == 1) { CHECK_NEAR(Reverse.Ratios[0].second, -10.0f, 1e-5); }
		CHECK(GearCoupling(GearUnit, 0.0f).Kind == FRotationalCoupling::EKind::Disconnected);
		CHECK(GearCoupling(GearUnit, 3.0f).Kind == FRotationalCoupling::EKind::Disconnected);
		CHECK(GearCoupling(GearUnit, -2.0f).Kind == FRotationalCoupling::EKind::Disconnected);
		CHECK(GearCoupling(GearUnit, std::nanf("")).Kind == FRotationalCoupling::EKind::Disconnected);
	}

	// 旧构造保持前进齿比、无倒挡、主减速比 1
	{
		auto Legacy = std::make_shared<FGearbox>(std::vector<float>{0.5f}, 1.0f);
		CHECK(Legacy->ForwardGearCount() == 1);
		CHECK(Legacy->ReverseGearCount() == 0);
		CHECK_NEAR(Legacy->FinalDriveRatio(), 1.0f, 1e-6);
		const FRotationalCoupling Forward = GearCoupling(Legacy, 1.0f);
		CHECK(Forward.Kind == FRotationalCoupling::EKind::Ratios);
		if (Forward.Ratios.size() == 1) { CHECK_NEAR(Forward.Ratios[0].second, 0.5f, 1e-6); }
		CHECK(GearCoupling(Legacy, -1.0f).Kind == FRotationalCoupling::EKind::Disconnected);
		CHECK(GearCoupling(Legacy, 0.0f).Kind == FRotationalCoupling::EKind::Disconnected);
		CHECK(GearCoupling(Legacy, 2.0f).Kind == FRotationalCoupling::EKind::Disconnected);
	}

	// 非法/零/非有限齿比不传播到耦合
	{
		auto Invalid = std::make_shared<FGearbox>(
			std::vector<float>{0.0f, std::numeric_limits<float>::quiet_NaN()},
			std::vector<float>{-1.0f},
			1.0f,
			0.0f);
		CHECK(GearCoupling(Invalid, 1.0f).Kind == FRotationalCoupling::EKind::Disconnected);
		CHECK(GearCoupling(Invalid, 2.0f).Kind == FRotationalCoupling::EKind::Disconnected);
		CHECK(GearCoupling(Invalid, -1.0f).Kind == FRotationalCoupling::EKind::Disconnected);
	}

	// 倒挡在求解器中产生负向输出
	{
		FGraph Graph;
		auto Cockpit = Graph.AddNode(std::make_shared<FCockpitInput>());
		auto EngineNode = Graph.AddNode(std::make_shared<FEngine>(100.0f, 100.0f, 1.0f));
		auto Gearbox = Graph.AddNode(std::make_shared<FGearbox>(
			std::vector<float>{0.5f}, std::vector<float>{0.8f}, 2.0f, 0.2f));
		auto Wheel = Graph.AddNode(std::make_shared<FWheel>(2.0f, 0.0f, 0.3f));
		auto CP = PortsOf(Graph, Cockpit);
		auto EP = PortsOf(Graph, EngineNode);
		auto GP = PortsOf(Graph, Gearbox);
		auto WP = PortsOf(Graph, Wheel);
		CHECK(Graph.Connect(CP[FCockpitInput::THROTTLE_PORT], EP[FEngine::THROTTLE_PORT]));
		CHECK(Graph.Connect(EP[FEngine::SHAFT_PORT], GP[FGearbox::INPUT_PORT]));
		CHECK(Graph.Connect(GP[FGearbox::OUTPUT_PORT], WP[FWheel::SHAFT_PORT]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->WriteSignal(CP[FCockpitInput::THROTTLE_PORT], 1.0f));
		CHECK(Sim->WriteSignal(GP[FGearbox::GEAR_PORT], -1.0f));
		CHECK(Sim->Step(0.01f));
		const float EngineOmega = Omega(*Sim, EP[FEngine::SHAFT_PORT]);
		const float WheelOmega = Omega(*Sim, WP[FWheel::SHAFT_PORT]);
		CHECK(EngineOmega > 0.0f);
		CHECK(WheelOmega < 0.0f);
		CHECK_NEAR(WheelOmega, -1.6f * EngineOmega, 1e-4 * std::fabs(EngineOmega) + 1e-5);
	}
}

static void TestDifferentialWeights()
{
	const FDifferentialTestOutcome Default = RunDifferentialWeights({});
	CHECK(Default.bValid);
	CHECK_NEAR(Default.InputOmega, 1.0f, 1e-4);
	CHECK_NEAR(Default.LeftOmega, 1.0f, 1e-4);
	CHECK_NEAR(Default.RightOmega, 1.0f, 1e-4);

	const FDifferentialTestOutcome Equal = RunDifferentialWeights({1.0f, 1.0f});
	CHECK(Equal.bValid);
	CHECK_NEAR(Equal.InputOmega, Default.InputOmega, 1e-6);
	CHECK_NEAR(Equal.LeftOmega, Default.LeftOmega, 1e-6);
	CHECK_NEAR(Equal.RightOmega, Default.RightOmega, 1e-6);

	const FDifferentialTestOutcome Weighted = RunDifferentialWeights({0.75f, 0.25f});
	CHECK(Weighted.bValid);
	CHECK_NEAR(Weighted.InputOmega, 0.75f * Weighted.LeftOmega + 0.25f * Weighted.RightOmega, 1e-4);
	CHECK_NEAR(Weighted.LeftOmega, 3.0f * Weighted.RightOmega, 1e-3);
	CHECK(Weighted.LeftOmega > Weighted.RightOmega);
	CHECK(Weighted.LeftOmega > Default.LeftOmega + 0.1f);

	const FDifferentialTestOutcome Scaled = RunDifferentialWeights({3.0f, 1.0f});
	CHECK(Scaled.bValid);
	CHECK_NEAR(Scaled.InputOmega, Weighted.InputOmega, 1e-4);
	CHECK_NEAR(Scaled.LeftOmega, Weighted.LeftOmega, 1e-4);
	CHECK_NEAR(Scaled.RightOmega, Weighted.RightOmega, 1e-4);

	for (const std::vector<float>& Invalid : {
		std::vector<float>{-1.0f, std::nanf("")},
		std::vector<float>{0.0f, 0.0f},
		std::vector<float>{3.0f}})
	{
		const FDifferentialTestOutcome Fallback = RunDifferentialWeights(Invalid);
		CHECK(Fallback.bValid);
		CHECK_NEAR(Fallback.InputOmega, Default.InputOmega, 1e-6);
		CHECK_NEAR(Fallback.LeftOmega, Default.LeftOmega, 1e-6);
		CHECK_NEAR(Fallback.RightOmega, Default.RightOmega, 1e-6);
	}

	FDifferential Unit(2, 0.0f, 0.5f);
	Unit.SetOutputWeights({0.75f, 0.25f});
	CHECK(Unit.OutputWeights().size() == 2);
	CHECK_NEAR(Unit.OutputWeights()[0], 0.75f, 1e-6);
	CHECK_NEAR(Unit.OutputWeights()[1], 0.25f, 1e-6);
}

static void TestMaxAngularVelocityClamp()
{
	// 单元自身极限对称钳制
	{
		FGraph Graph;
		auto Rotor = std::make_shared<FLimitedRotor>();
		Rotor->Inertia = 1.0f;
		Rotor->Torque = 100.0f;
		Rotor->Limit = 5.0f;
		auto Node = Graph.AddNode(Rotor);
		auto Ports = PortsOf(Graph, Node);
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->WriteOmega(Ports[0], 4.0f));
		CHECK(Sim->Step(0.1f));
		CHECK_NEAR(Omega(*Sim, Ports[0]), 5.0f, 1e-4);
		Rotor->Torque = -100.0f;
		CHECK(Sim->WriteOmega(Ports[0], -4.0f));
		CHECK(Sim->Step(0.1f));
		CHECK_NEAR(Omega(*Sim, Ports[0]), -5.0f, 1e-4);
	}

	// 齿比折算：输出端上限 5、齿比 0.5 → 输入轴上限 10
	{
		FGraph Graph;
		auto Driver = std::make_shared<FLimitedRotor>();
		Driver->Inertia = 1.0f;
		Driver->Torque = 1000.0f;
		auto Limited = std::make_shared<FLimitedRotor>();
		Limited->Inertia = 1.0f;
		Limited->Limit = 5.0f;
		auto DriverNode = Graph.AddNode(Driver);
		auto GearNode = Graph.AddNode(std::make_shared<FGearbox>(std::vector<float>{0.5f}, 0.1f));
		auto LimitedNode = Graph.AddNode(Limited);
		auto DP = PortsOf(Graph, DriverNode);
		auto GP = PortsOf(Graph, GearNode);
		auto LP = PortsOf(Graph, LimitedNode);
		CHECK(Graph.Connect(DP[0], GP[FGearbox::INPUT_PORT]));
		CHECK(Graph.Connect(GP[FGearbox::OUTPUT_PORT], LP[0]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->WriteSignal(GP[FGearbox::GEAR_PORT], 1.0f));
		CHECK(Sim->Step(0.1f));
		CHECK_NEAR(Omega(*Sim, LP[0]), 5.0f, 1e-4);
		CHECK_NEAR(Omega(*Sim, DP[0]), 10.0f, 1e-4);
	}

	// 多个端口上限取最小值
	{
		FGraph Graph;
		auto Driver = std::make_shared<FLimitedRotor>();
		Driver->Inertia = 1.0f;
		Driver->Torque = 1000.0f;
		auto LimitA = std::make_shared<FLimitedRotor>();
		LimitA->Inertia = 0.0f;
		LimitA->Limit = 5.0f;
		auto LimitB = std::make_shared<FLimitedRotor>();
		LimitB->Inertia = 0.0f;
		LimitB->Limit = 2.0f;
		auto DNode = Graph.AddNode(Driver);
		auto ANode = Graph.AddNode(LimitA);
		auto BNode = Graph.AddNode(LimitB);
		auto DP = PortsOf(Graph, DNode);
		auto AP = PortsOf(Graph, ANode);
		auto BP = PortsOf(Graph, BNode);
		CHECK(Graph.Connect(DP[0], AP[0]));
		CHECK(Graph.Connect(AP[0], BP[0]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->Step(0.1f));
		CHECK_NEAR(Omega(*Sim, BP[0]), 2.0f, 1e-4);
	}

	// FWheel 可选最大角速度参数（旧三参数构造保持不限）
	{
		FGraph Graph;
		auto Driver = std::make_shared<FLimitedRotor>();
		Driver->Inertia = 1.0f;
		Driver->Torque = 100.0f;
		auto DNode = Graph.AddNode(Driver);
		auto Wheel = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f, 2.0f));
		auto DP = PortsOf(Graph, DNode);
		auto WP = PortsOf(Graph, Wheel);
		CHECK(Graph.Connect(DP[0], WP[FWheel::SHAFT_PORT]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->Step(0.1f));
		CHECK_NEAR(Omega(*Sim, WP[FWheel::SHAFT_PORT]), 2.0f, 1e-4);
	}
}

static void TestSimulatorTorqueAndOmegaApi()
{
	FGraph Graph;
	auto Rotor = Graph.AddNode(std::make_shared<FRotor>(2.0f, 0.0f));
	auto RP = PortsOf(Graph, Rotor);
	auto Sim = FSimulator::Create(std::move(Graph));
	CHECK(Sim != nullptr);

	CHECK(Sim->WriteOmega(RP[0], 3.0f));
	float Value = 0.0f;
	CHECK(Sim->ReadOmega(RP[0], Value));
	CHECK_NEAR(Value, 3.0f, 1e-6);
	CHECK(!Sim->WriteOmega(RP[0], std::numeric_limits<float>::quiet_NaN()));
	CHECK(!Sim->WriteOmega(RP[0], std::numeric_limits<float>::infinity()));
	CHECK(Sim->ReadOmega(RP[0], Value));
	CHECK_NEAR(Value, 3.0f, 1e-6);

	// WriteOmega 保留载荷其他字段
	CHECK(Sim->WriteTorque(RP[0], 4.0f));
	CHECK(Sim->WriteOmega(RP[0], 2.0f));
	FPortPayload Payload;
	CHECK(Sim->Payloads().Read(RP[0], Payload));
	CHECK_NEAR(Payload.Torque, 4.0f, 1e-6);
	CHECK_NEAR(Payload.AngularVelocity, 2.0f, 1e-6);

	// AddTorque 累加并在既有值非有限时按 0 处理
	CHECK(Sim->AddTorque(RP[0], 1.5f));
	CHECK(Sim->AddTorque(RP[0], -0.5f));
	CHECK(Sim->Payloads().Read(RP[0], Payload));
	CHECK_NEAR(Payload.Torque, 5.0f, 1e-6);
	CHECK(!Sim->AddTorque(RP[0], std::numeric_limits<float>::quiet_NaN()));
	CHECK(!Sim->AddTorque(RP[0], std::numeric_limits<float>::infinity()));
	CHECK(Sim->Payloads().Read(RP[0], Payload));
	CHECK_NEAR(Payload.Torque, 5.0f, 1e-6);

	FPortPayload Corrupt = Payload;
	Corrupt.Torque = std::numeric_limits<float>::quiet_NaN();
	CHECK(Sim->Payloads().Write(RP[0], Corrupt));
	CHECK(Sim->AddTorque(RP[0], 0.75f));
	CHECK(Sim->Payloads().Read(RP[0], Payload));
	CHECK_NEAR(Payload.Torque, 0.75f, 1e-6);

	// 求和溢出时限幅到有限最大值
	CHECK(Sim->WriteTorque(RP[0], std::numeric_limits<float>::max()));
	CHECK(Sim->AddTorque(RP[0], std::numeric_limits<float>::max()));
	CHECK(Sim->Payloads().Read(RP[0], Payload));
	CHECK(std::isfinite(Payload.Torque));
	CHECK(Payload.Torque > 0.0f);

	// WriteTorque 为非有限输入时拒绝且不覆盖
	CHECK(Sim->WriteTorque(RP[0], 2.0f));
	CHECK(!Sim->WriteTorque(RP[0], std::numeric_limits<float>::quiet_NaN()));
	CHECK(!Sim->WriteTorque(RP[0], std::numeric_limits<float>::infinity()));
	CHECK(Sim->Payloads().Read(RP[0], Payload));
	CHECK_NEAR(Payload.Torque, 2.0f, 1e-6);

	// 非旋转端口返回 false
	FGraph SignalGraph;
	auto Cockpit = SignalGraph.AddNode(std::make_shared<FCockpitInput>());
	auto CP = PortsOf(SignalGraph, Cockpit);
	auto SignalSim = FSimulator::Create(std::move(SignalGraph));
	CHECK(SignalSim != nullptr);
	CHECK(!SignalSim->WriteOmega(CP[FCockpitInput::THROTTLE_PORT], 1.0f));
	CHECK(!SignalSim->AddTorque(CP[FCockpitInput::THROTTLE_PORT], 1.0f));
	CHECK(!SignalSim->WriteTorque(CP[FCockpitInput::THROTTLE_PORT], 1.0f));
}

static void TestDrivetrainCalculations()
{
	FCirrovaTransmissionShiftSettings Settings;
	CHECK_NEAR(Settings.ShiftUpRPMRatio, 0.9f, 1e-6);
	CHECK_NEAR(Settings.ShiftDownRPMRatio, 0.55f, 1e-6);

	// 基本前进挡：maxStep = 2 → ratioBound = 0.45
	const FCirrovaTransmissionShiftPoints Basic = CalculateTransmissionShiftPoints(
		Settings, std::vector<float>{3.0f, 2.0f, 1.0f}, std::vector<float>{}, 6000.0f, 800.0f);
	CHECK(Basic.bAutoCalculated);
	CHECK_NEAR(Basic.ChangeUpRPM, 5480.0f, 1e-3);
	CHECK_NEAR(Basic.ChangeDownRPM, 2466.0f, 1e-2);

	// 倒挡参与最大齿比步长：maxStep = 3 → ratioBound = 0.3
	const FCirrovaTransmissionShiftPoints WithReverse = CalculateTransmissionShiftPoints(
		Settings, std::vector<float>{2.0f, 1.0f}, std::vector<float>{3.0f, 1.0f}, 6000.0f, 500.0f);
	CHECK(WithReverse.bAutoCalculated);
	CHECK_NEAR(WithReverse.ChangeUpRPM, 5450.0f, 1e-3);
	CHECK_NEAR(WithReverse.ChangeDownRPM, 1635.0f, 1e-2);

	// band <= 100 回退安全边界
	const FCirrovaTransmissionShiftPoints Narrow = CalculateTransmissionShiftPoints(
		Settings, std::vector<float>{3.0f}, std::vector<float>{}, 6000.0f, 5950.0f);
	CHECK(Narrow.bAutoCalculated);
	CHECK_NEAR(Narrow.ChangeUpRPM, 6000.0f, 1e-3);
	CHECK_NEAR(Narrow.ChangeDownRPM, 5950.0f, 1e-3);

	// 怠速被钳制到最大转速内
	const FCirrovaTransmissionShiftPoints ClampedIdle = CalculateTransmissionShiftPoints(
		Settings, std::vector<float>{3.0f}, std::vector<float>{}, 1000.0f, 2000.0f);
	CHECK(ClampedIdle.bAutoCalculated);
	CHECK_NEAR(ClampedIdle.ChangeUpRPM, 1000.0f, 1e-3);
	CHECK_NEAR(ClampedIdle.ChangeDownRPM, 1000.0f, 1e-3);

	// MaxRPM<=0 或非有限输入 → 失败
	CHECK(!CalculateTransmissionShiftPoints(
		Settings, std::vector<float>{3.0f}, std::vector<float>{}, 0.0f, 800.0f).bAutoCalculated);
	CHECK(!CalculateTransmissionShiftPoints(
		Settings, std::vector<float>{3.0f}, std::vector<float>{}, -100.0f, 0.0f).bAutoCalculated);
	CHECK(!CalculateTransmissionShiftPoints(
		Settings, std::vector<float>{3.0f}, std::vector<float>{}, std::nanf(""), 800.0f).bAutoCalculated);
	CHECK(!CalculateTransmissionShiftPoints(
		Settings, std::vector<float>{3.0f}, std::vector<float>{}, 6000.0f,
		std::numeric_limits<float>::infinity()).bAutoCalculated);

	// 空数组：无步长约束，ratioBound = 1 → 降挡比例取配置值 0.55
	const FCirrovaTransmissionShiftPoints Empty = CalculateTransmissionShiftPoints(
		Settings, std::vector<float>{}, std::vector<float>{}, 6000.0f, 1000.0f);
	CHECK(Empty.bAutoCalculated);
	CHECK_NEAR(Empty.ChangeUpRPM, 5500.0f, 1e-3);
	CHECK_NEAR(Empty.ChangeDownRPM, 3025.0f, 1e-2);

	// 乱序/含零/非有限齿比安全处理：{1,3,2} 的最大步长 3/2 = 1.5 → ratioBound 0.6 > 0.55，不限制
	const FCirrovaTransmissionShiftPoints Unsorted = CalculateTransmissionShiftPoints(
		Settings,
		std::vector<float>{1.0f, 3.0f, 2.0f, 0.0f, std::nanf("")},
		std::vector<float>{},
		6000.0f,
		1000.0f);
	CHECK(Unsorted.bAutoCalculated);
	CHECK(std::isfinite(Unsorted.ChangeUpRPM) && std::isfinite(Unsorted.ChangeDownRPM));
	CHECK_NEAR(Unsorted.ChangeUpRPM, 5500.0f, 1e-3);
	CHECK_NEAR(Unsorted.ChangeDownRPM, 3025.0f, 1e-2);

	// 齿比步长限制降挡点：{2,1} → ratioBound 0.45
	const FCirrovaTransmissionShiftPoints StepLimited = CalculateTransmissionShiftPoints(
		Settings, std::vector<float>{2.0f, 1.0f}, std::vector<float>{}, 6000.0f, 1000.0f);
	CHECK(StepLimited.bAutoCalculated);
	CHECK_NEAR(StepLimited.ChangeUpRPM, 5500.0f, 1e-3);
	CHECK_NEAR(StepLimited.ChangeDownRPM, 2475.0f, 1e-2);

	// 非有限设置按 1.0 回退（与基线一致）并保持结果有限
	FCirrovaTransmissionShiftSettings BadSettings;
	BadSettings.ShiftUpRPMRatio = std::nanf("");
	BadSettings.ShiftDownRPMRatio = std::numeric_limits<float>::infinity();
	const FCirrovaTransmissionShiftPoints BadSettingsPoints = CalculateTransmissionShiftPoints(
		BadSettings, std::vector<float>{2.0f, 1.0f}, std::vector<float>{}, 6000.0f, 1000.0f);
	CHECK(BadSettingsPoints.bAutoCalculated);
	CHECK(std::isfinite(BadSettingsPoints.ChangeUpRPM) && std::isfinite(BadSettingsPoints.ChangeDownRPM));
	CHECK_NEAR(BadSettingsPoints.ChangeUpRPM, 6000.0f, 1e-3);
	CHECK_NEAR(BadSettingsPoints.ChangeDownRPM, 2700.0f, 1e-2);
}

static void TestDrivetrainCurves()
{
	// 空曲线线性衰减
	const std::vector<std::pair<float, float>> EmptyCurve;
	CHECK_NEAR(EvaluateTorqueCurve(EmptyCurve, 0.0f), 1.0f, 1e-6);
	CHECK_NEAR(EvaluateTorqueCurve(EmptyCurve, 0.25f), 0.75f, 1e-6);
	CHECK_NEAR(EvaluateTorqueCurve(EmptyCurve, 1.0f), 0.0f, 1e-6);
	CHECK_NEAR(EvaluateTorqueCurve(EmptyCurve, 2.0f), 0.0f, 1e-6);
	CHECK_NEAR(EvaluateTorqueCurve(EmptyCurve, -1.0f), 1.0f, 1e-6);
	CHECK_NEAR(EvaluateTorqueCurve(EmptyCurve, std::nanf("")), 1.0f, 1e-6);

	// 乱序输入排序插值与端点钳制
	const std::vector<std::pair<float, float>> Curve = {{1.0f, 0.4f}, {0.5f, 1.0f}, {0.0f, 0.2f}};
	CHECK_NEAR(EvaluateTorqueCurve(Curve, 0.0f), 0.2f, 1e-5);
	CHECK_NEAR(EvaluateTorqueCurve(Curve, 0.25f), 0.6f, 1e-5);
	CHECK_NEAR(EvaluateTorqueCurve(Curve, 0.5f), 1.0f, 1e-5);
	CHECK_NEAR(EvaluateTorqueCurve(Curve, 0.75f), 0.7f, 1e-5);
	CHECK_NEAR(EvaluateTorqueCurve(Curve, 1.0f), 0.4f, 1e-5);
	CHECK_NEAR(EvaluateTorqueCurve(Curve, -0.5f), 0.2f, 1e-5);
	CHECK_NEAR(EvaluateTorqueCurve(Curve, 1.5f), 0.4f, 1e-5);
	CHECK_NEAR(EvaluateTorqueCurve(Curve, std::nanf("")), 0.2f, 1e-5);

	// 过滤非有限点与单点常值
	const std::vector<std::pair<float, float>> Sparse = {
		{0.5f, 1.0f},
		{std::nanf(""), 5.0f},
		{0.0f, 0.2f},
		{1.0f, std::numeric_limits<float>::infinity()}};
	CHECK_NEAR(EvaluateTorqueCurve(Sparse, 0.25f), 0.6f, 1e-5);
	CHECK_NEAR(EvaluateTorqueCurve(Sparse, 0.5f), 1.0f, 1e-5);
	CHECK_NEAR(EvaluateTorqueCurve(Sparse, 0.8f), 1.0f, 1e-5);
	const std::vector<std::pair<float, float>> Single = {{0.5f, 0.7f}};
	CHECK_NEAR(EvaluateTorqueCurve(Single, 0.0f), 0.7f, 1e-5);
	CHECK_NEAR(EvaluateTorqueCurve(Single, 1.0f), 0.7f, 1e-5);
	const std::vector<std::pair<float, float>> AllInvalid = {{std::numeric_limits<float>::quiet_NaN(), 1.0f}};
	CHECK_NEAR(EvaluateTorqueCurve(AllInvalid, 0.5f), 0.5f, 1e-5);

	// 电机连续形状采样
	CHECK_NEAR(EvaluateMotorShape(0.0f), 0.5f, 1e-6);
	CHECK_NEAR(EvaluateMotorShape(0.25f), 0.875f, 1e-6);
	CHECK_NEAR(EvaluateMotorShape(0.5f), 1.0f, 1e-6);
	CHECK_NEAR(EvaluateMotorShape(0.75f), 0.875f, 1e-6);
	CHECK_NEAR(EvaluateMotorShape(0.9f), 0.68f, 1e-5);
	CHECK_NEAR(EvaluateMotorShape(0.95f), 0.2975f, 1e-5);
	CHECK_NEAR(EvaluateMotorShape(1.0f), 0.0f, 1e-6);
	CHECK_NEAR(EvaluateMotorShape(1.5f), 0.0f, 1e-6);
	CHECK_NEAR(EvaluateMotorShape(-1.0f), 0.5f, 1e-6);
	CHECK(std::isfinite(EvaluateMotorShape(std::nanf(""))));
	CHECK(EvaluateMotorShape(0.999f) > 0.0f);

	// 发动机制动曲线插值
	const std::vector<std::pair<float, float>> Braking = {{3000.0f, 60.0f}, {1000.0f, 20.0f}};
	CHECK_NEAR(EvaluateEngineBrakingCurve(Braking, 2000.0f), 40.0f, 1e-4);
	CHECK_NEAR(EvaluateEngineBrakingCurve(Braking, 500.0f), 20.0f, 1e-4);
	CHECK_NEAR(EvaluateEngineBrakingCurve(Braking, 4000.0f), 60.0f, 1e-4);
	CHECK_NEAR(EvaluateEngineBrakingCurve(EmptyCurve, 2000.0f), 0.0f, 1e-6);
	CHECK_NEAR(EvaluateEngineBrakingCurve(Braking, 0.0f), 0.0f, 1e-6);
	CHECK_NEAR(EvaluateEngineBrakingCurve(Braking, -10.0f), 0.0f, 1e-6);
	CHECK_NEAR(EvaluateEngineBrakingCurve(Braking, std::nanf("")), 0.0f, 1e-6);
}

static void TestSolverRobustness()
{
	// 零惯量体不因除零产生非有限值
	{
		FGraph Graph;
		auto Zero = Graph.AddNode(std::make_shared<FRotor>(0.0f, 100.0f));
		auto P = PortsOf(Graph, Zero);
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->Step(0.1f));
		CHECK_NEAR(Omega(*Sim, P[0]), 0.0f, 1e-6);
	}

	// 非有限初始角速度被清零且不传播
	{
		FGraph Graph;
		auto A = Graph.AddNode(std::make_shared<FRotor>(1.0f, 1.0f));
		auto B = Graph.AddNode(std::make_shared<FRotor>(2.0f, 0.0f));
		auto AP = PortsOf(Graph, A);
		auto BP = PortsOf(Graph, B);
		CHECK(Graph.Connect(AP[0], BP[0]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		FPortPayload Bad = FPortPayload::MakeRotational(0.0f, std::numeric_limits<float>::quiet_NaN());
		CHECK(Sim->Payloads().Write(AP[0], Bad));
		CHECK(Sim->Payloads().Write(BP[0], Bad));
		CHECK(Sim->Step(0.1f));
		CHECK(std::isfinite(Omega(*Sim, AP[0])));
		CHECK(std::isfinite(Omega(*Sim, BP[0])));
	}

	// 闭合刚性回路不产生非有限值
	{
		FGraph Graph;
		auto First = Graph.AddNode(std::make_shared<FShaftUnit>());
		auto Second = Graph.AddNode(std::make_shared<FShaftUnit>());
		auto FP = PortsOf(Graph, First);
		auto SP = PortsOf(Graph, Second);
		CHECK(Graph.Connect(FP[0], SP[0]));
		CHECK(Graph.Connect(FP[1], SP[1]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		CHECK(Sim->WriteOmega(FP[0], 3.0f));
		CHECK(Sim->WriteOmega(FP[1], 3.0f));
		CHECK(Sim->WriteOmega(SP[0], 3.0f));
		CHECK(Sim->WriteOmega(SP[1], 3.0f));
		CHECK(Sim->Step(0.01f));
		CHECK(std::isfinite(Omega(*Sim, FP[0])));
		CHECK(std::isfinite(Omega(*Sim, SP[1])));
		CHECK_NEAR(Omega(*Sim, SP[0]), 3.0f, 1e-4);
	}
}

static void TestDisconnectedModule()
{
	FGraph Graph;
	FExecutionModeDesc Mode;
	Mode.ModeId = 1;
	Mode.ClassMask = ExecutionClassBit(EExecutionClass::Effector);
	Mode.RequiredPorts = {0};
	Graph.AddNode(std::make_shared<FExternalModule>(FExternalModule::WithMetadataAndModes(
		2002,
		6001,
		EExecutionClass::Effector,
		std::vector<FPortDescriptor>{Desc("trigger", EDomain::SignalScalar, EDirection::Input)},
		std::vector<FExecutionModeDesc>{Mode})));
	FCompileError Error;
	auto Sim = FSimulator::Create(std::move(Graph), 0, &Error);
	CHECK(Sim != nullptr);
	if (Sim)
	{
		CHECK(Sim->Compiled().Modules().size() == 1);
		if (Sim->Compiled().Modules().size() == 1)
		{
			CHECK(Sim->Compiled().Modules()[0].ModeId == 0);
			CHECK(Sim->Compiled().Modules()[0].ClassMask == ExecutionClassBit(EExecutionClass::Effector));
		}
	}
}

}

FCirrovaCoreSelfTestResult RunCirrovaContainerSelfTests()
{
	CirrovaSelfTest::GSelfTestFailures.clear();
	CirrovaSelfTest::GSelfTestChecks = 0;
	CirrovaSelfTest::TestGraphAndSignal();
	CirrovaSelfTest::TestEngineAndDrivetrain();
	CirrovaSelfTest::TestSolverAndUnits();
	CirrovaSelfTest::TestSpatial();
	CirrovaSelfTest::TestModesExternalFork();
	CirrovaSelfTest::TestTireAndSuspension();
	CirrovaSelfTest::TestSimulatorSignalPreservation();
	CirrovaSelfTest::TestMotorAndGearboxExtensions();
	CirrovaSelfTest::TestDifferentialWeights();
	CirrovaSelfTest::TestMaxAngularVelocityClamp();
	CirrovaSelfTest::TestSimulatorTorqueAndOmegaApi();
	CirrovaSelfTest::TestDrivetrainCalculations();
	CirrovaSelfTest::TestDrivetrainCurves();
	CirrovaSelfTest::TestSolverRobustness();
	CirrovaSelfTest::TestDisconnectedModule();
	FCirrovaCoreSelfTestResult Result;
	Result.Checks = CirrovaSelfTest::GSelfTestChecks;
	Result.Failures = CirrovaSelfTest::GSelfTestFailures;

	const FCirrovaNetworkSelfTestResult NetworkSerialization = RunCirrovaNetworkSerializationSelfTests();
	const FCirrovaNetworkSelfTestResult NetworkSemantics = RunCirrovaNetworkSemanticsSelfTests();
	Result.Checks += static_cast<size_t>(NetworkSerialization.Checks + NetworkSemantics.Checks);
	for (const FString& Failure : NetworkSerialization.Failures)
	{
		Result.Failures.push_back(std::string(TCHAR_TO_UTF8(*Failure)));
	}
	for (const FString& Failure : NetworkSemantics.Failures)
	{
		Result.Failures.push_back(std::string(TCHAR_TO_UTF8(*Failure)));
	}
	return Result;
}
