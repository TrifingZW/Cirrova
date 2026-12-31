#include "CirrovaContainerSelfTests.h"
#include "CirrovaContainerSimulator.h"
#include "CirrovaContainerUnits.h"
#include "CirrovaEngineCurve.h"
#include "CirrovaEngineDrivetrain.h"
#include "CirrovaEngineFriction.h"
#include "CirrovaEngineMotorcycle.h"
#include "CirrovaEngineSpring.h"
#include "CirrovaEngineSuspension.h"
#include "CirrovaEngineTire.h"
#include "CirrovaEngineTracked.h"
#include "CirrovaNetworkPhysics.h"
#include "Containers/StringConv.h"
#include "../../Cirrova/Private/CirrovaWheelFrictionConstraints.h"
#include "../../Cirrova/Private/CirrovaVehicleStabilityConstraints.h"
#include "../../Cirrova/Private/CirrovaVehicleAsync.h"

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
	// Linear torque decline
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
		auto Gearbox = Graph.AddNode(std::make_shared<FGearbox>(
			std::vector<float>{0.5f}, std::vector<float>{}, 1.0f, 1.0f));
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
		auto G2 = InertiaGraph.AddNode(std::make_shared<FGearbox>(
			std::vector<float>{0.5f}, std::vector<float>{}, 1.0f, 0.2f));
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
		auto G3 = NeutralGraph.AddNode(std::make_shared<FGearbox>(
			std::vector<float>{0.5f}, std::vector<float>{}, 1.0f, 1.0f));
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
		if (Links.size() == 3)
		{
			CHECK(Links[0].Joint.Kind == EJointKind::PrismaticSpring);
			CHECK_NEAR(Links[0].Joint.Stiffness, 30.0f, 1e-5);
			CHECK(Links[1].Joint.Kind == EJointKind::Revolute);
			CHECK_NEAR(Links[1].Joint.Axis[1], 1.0f, 1e-5);
			CHECK(Links[1].ControlPort.has_value());
			if (Links[1].ControlPort.has_value())
			{
				CHECK(*Links[1].ControlPort == KP[FSteeringKnuckle::STEERING_PORT]);
			}
			CHECK(Links[2].Joint.Kind == EJointKind::Revolute);
			CHECK_NEAR(Links[2].Joint.Axis[0], 1.0f, 1e-5);
			CHECK(Links[2].Child == Wheel);
			CHECK_NEAR(Links[2].PoseInRoot.Translation[0], 0.5f, 1e-6);
			CHECK_NEAR(Links[2].PoseInRoot.Translation[1], -0.2f, 1e-6);
			CHECK_NEAR(Links[2].PoseInRoot.Translation[2], 1.0f, 1e-6);
			CHECK(Links[2].PoseInRoot.Rotation[3] == 1.0f);
		}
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
		if (Links.size() == 1)
		{
			CHECK(Links[0].Parent == Chassis);
			CHECK(Links[0].Child == Wheel);
			CHECK(Links[0].Joint.Kind == EJointKind::Revolute);
			CHECK_NEAR(Links[0].Joint.Axis[0], 1.0f, 1e-5);
			CHECK(!Links[0].ControlPort.has_value());
		}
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
		if (Modules.size() == 1)
		{
			CHECK(Modules[0].Node == External);
			CHECK(Modules[0].Metadata.ModuleType == 1001);
			CHECK(Modules[0].Metadata.StableId == 9001);
			CHECK(Modules[0].Metadata.ExecutionClass == EExecutionClass::Drivetrain1D);
			CHECK(Modules[0].Ports.size() == 2);
		}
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

	// 单前进挡：无倒挡、主减速比 1
	{
		auto SingleForwardGear = std::make_shared<FGearbox>(
			std::vector<float>{0.5f}, std::vector<float>{}, 1.0f, 1.0f);
		CHECK(SingleForwardGear->ForwardGearCount() == 1);
		CHECK(SingleForwardGear->ReverseGearCount() == 0);
		CHECK_NEAR(SingleForwardGear->FinalDriveRatio(), 1.0f, 1e-6);
		const FRotationalCoupling Forward = GearCoupling(SingleForwardGear, 1.0f);
		CHECK(Forward.Kind == FRotationalCoupling::EKind::Ratios);
		if (Forward.Ratios.size() == 1) { CHECK_NEAR(Forward.Ratios[0].second, 0.5f, 1e-6); }
		CHECK(GearCoupling(SingleForwardGear, -1.0f).Kind == FRotationalCoupling::EKind::Disconnected);
		CHECK(GearCoupling(SingleForwardGear, 0.0f).Kind == FRotationalCoupling::EKind::Disconnected);
		CHECK(GearCoupling(SingleForwardGear, 2.0f).Kind == FRotationalCoupling::EKind::Disconnected);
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
	if (Unit.OutputWeights().size() == 2)
	{
		CHECK_NEAR(Unit.OutputWeights()[0], 0.75f, 1e-6);
		CHECK_NEAR(Unit.OutputWeights()[1], 0.25f, 1e-6);
	}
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
		auto GearNode = Graph.AddNode(std::make_shared<FGearbox>(
			std::vector<float>{0.5f}, std::vector<float>{}, 1.0f, 0.1f));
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

	// 非有限设置按 1.0 回退（与默认行为一致）并保持结果有限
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

static void TestTopologyCompileDiagnostics()
{
	// Capability-gated mode: capabilities 0 reports UnknownCapability with missing bits
	{
		FGraph Graph;
		auto Source = Graph.AddNode(std::make_shared<FExternalModule>(FExternalModule::WithMetadata(
			0, 7000, EExecutionClass::Signal,
			std::vector<FPortDescriptor>{Desc("out", EDomain::SignalScalar, EDirection::Output)})));
		FExecutionModeDesc Mode;
		Mode.ModeId = 11;
		Mode.ClassMask = ExecutionClassBit(EExecutionClass::Effector);
		Mode.RequiredCapabilities = 1ULL << 0;
		Mode.RequiredPorts = {0};
		auto Module = Graph.AddNode(std::make_shared<FExternalModule>(FExternalModule::WithMetadataAndModes(
			3001, 7001, EExecutionClass::Effector,
			std::vector<FPortDescriptor>{Desc("signal", EDomain::SignalScalar, EDirection::Input)},
			std::vector<FExecutionModeDesc>{Mode})));
		auto SP = PortsOf(Graph, Source);
		auto MP = PortsOf(Graph, Module);
		CHECK(Graph.Connect(SP[0], MP[0]));

		FCompiledVehicle Compiled;
		FCompileError Error;
		CHECK(!CompileWithCapabilities(Graph, 0, Compiled, &Error));
		CHECK(Error.Kind == ECompileErrorKind::UnknownCapability);
		CHECK(Error.MissingCapabilities == (1ULL << 0));
		CHECK(Error.Node == Module);
		CHECK(Error.ModuleType == 3001);
		CHECK(Error.ModeIds.size() == 1);
		if (Error.ModeIds.size() == 1) { CHECK(Error.ModeIds[0] == 11); }
		CHECK(!Error.ToString().empty());

		FCompiledVehicle Enabled;
		FCompileError OkError;
		CHECK(CompileWithCapabilities(Graph, (1ULL << 0), Enabled, &OkError));
		CHECK(!OkError.IsError());
	}

	// Ambiguous mode resolution still reports ModeAmbiguous
	{
		FGraph Graph;
		auto Source = Graph.AddNode(std::make_shared<FExternalModule>(FExternalModule::WithMetadata(
			0, 7100, EExecutionClass::Signal,
			std::vector<FPortDescriptor>{Desc("out", EDomain::SignalScalar, EDirection::Output)})));
		FExecutionModeDesc ModeA;
		ModeA.ModeId = 1;
		ModeA.ClassMask = ExecutionClassBit(EExecutionClass::Effector);
		ModeA.RequiredPorts = {0};
		FExecutionModeDesc ModeB = ModeA;
		ModeB.ModeId = 2;
		auto Module = Graph.AddNode(std::make_shared<FExternalModule>(FExternalModule::WithMetadataAndModes(
			3002, 7101, EExecutionClass::Effector,
			std::vector<FPortDescriptor>{Desc("signal", EDomain::SignalScalar, EDirection::Input)},
			std::vector<FExecutionModeDesc>{ModeA, ModeB})));
		auto SP = PortsOf(Graph, Source);
		auto MP = PortsOf(Graph, Module);
		CHECK(Graph.Connect(SP[0], MP[0]));

		FCompiledVehicle Compiled;
		FCompileError Error;
		CHECK(!CompileWithCapabilities(Graph, 0, Compiled, &Error));
		CHECK(Error.Kind == ECompileErrorKind::ModeAmbiguous);
		CHECK(Error.ModeIds.size() == 2);
	}
}

namespace
{
	struct FFrictionCombineTestPolicy final : public ICirrovaFrictionCombinePolicy
	{
		mutable int32_t Calls = 0;
		mutable FCirrovaFrictionCombineInput LastInput;
		FCirrovaFrictionCombineOutput Output;

		FCirrovaFrictionCombineOutput Combine(const FCirrovaFrictionCombineInput& Input) const override
		{
			++Calls;
			LastInput = Input;
			return Output;
		}
	};
}

static void TestCurve1D()
{
	// 空曲线
	FCirrovaCurve1D Empty;
	CHECK(Empty.IsEmpty());
	std::string Error = "stale";
	CHECK(Empty.Validate(&Error));
	CHECK(Error.empty());
	CHECK(Empty.Validate());
	CHECK_NEAR(Empty.Evaluate(1.5f, 3.25f), 3.25f, 1e-6);
	CHECK_NEAR(Empty.Evaluate(1.5f), 0.0f, 1e-6);
	CHECK_NEAR(Empty.Evaluate(std::nanf(""), 3.25f), 3.25f, 1e-6);
	CHECK_NEAR(Empty.Evaluate(std::numeric_limits<float>::infinity(), 3.25f), 3.25f, 1e-6);
	CHECK_NEAR(Empty.Evaluate(0.0f, std::nanf("")), 0.0f, 1e-6);
	FCirrovaCurve1D EmptyOther;
	CHECK(Empty == EmptyOther);
	CHECK(!(Empty != EmptyOther));
	CHECK(Empty.ContentHash() == EmptyOther.ContentHash());

	// 单点常值与校验
	FCirrovaCurve1D Single = FCirrovaCurve1D::FromPairs({{2.0f, 5.0f}});
	CHECK(!Single.IsEmpty());
	CHECK(Single.Points.size() == 1);
	CHECK(Single.Validate(&Error));
	CHECK(Error.empty());
	CHECK_NEAR(Single.Evaluate(-10.0f), 5.0f, 1e-6);
	CHECK_NEAR(Single.Evaluate(2.0f), 5.0f, 1e-6);
	CHECK_NEAR(Single.Evaluate(10.0f), 5.0f, 1e-6);
	CHECK_NEAR(Single.Evaluate(std::nanf(""), 7.0f), 7.0f, 1e-6);
	FCirrovaCurve1D BadSingle;
	FCirrovaCurvePoint BadSinglePoint;
	BadSinglePoint.X = std::nanf("");
	BadSinglePoint.Y = 5.0f;
	BadSingle.Points.push_back(BadSinglePoint);
	CHECK(!BadSingle.Validate(&Error));
	CHECK(!Error.empty());
	CHECK(std::isfinite(BadSingle.Evaluate(1.0f)));

	// 升序点、端点钳制与线性插值
	FCirrovaCurve1D Curve = FCirrovaCurve1D::FromPairs({{0.0f, 2.0f}, {2.0f, 6.0f}, {4.0f, 10.0f}});
	CHECK(Curve.Points.size() == 3);
	CHECK(Curve.Validate(&Error));
	CHECK(Error.empty());
	CHECK_NEAR(Curve.Evaluate(-100.0f), 2.0f, 1e-6);
	CHECK_NEAR(Curve.Evaluate(0.0f), 2.0f, 1e-6);
	CHECK_NEAR(Curve.Evaluate(1.0f), 4.0f, 1e-6);
	CHECK_NEAR(Curve.Evaluate(2.0f), 6.0f, 1e-6);
	CHECK_NEAR(Curve.Evaluate(3.0f), 8.0f, 1e-6);
	CHECK_NEAR(Curve.Evaluate(4.0f), 10.0f, 1e-6);
	CHECK_NEAR(Curve.Evaluate(100.0f), 10.0f, 1e-6);
	CHECK_NEAR(Curve.Evaluate(4.000001f), 10.0f, 1e-6);
	CHECK_NEAR(Curve.Evaluate(std::nanf(""), 9.0f), 9.0f, 1e-6);
	CHECK_NEAR(Curve.Evaluate(std::numeric_limits<float>::infinity(), 9.0f), 9.0f, 1e-6);
	FCirrovaCurve1D Steep = FCirrovaCurve1D::FromPairs({{1.0f, -3.0f}, {3.0f, 5.0f}});
	CHECK(Steep.Validate());
	CHECK_NEAR(Steep.Evaluate(2.0f), 1.0f, 1e-6);

	// 零点与零值无 NaN
	FCirrovaCurve1D Crossing = FCirrovaCurve1D::FromPairs({{-2.0f, 4.0f}, {1.0f, -2.0f}});
	const float ZeroValue = Crossing.Evaluate(0.0f);
	CHECK(std::isfinite(ZeroValue));
	CHECK_NEAR(ZeroValue, 0.0f, 1e-5);
	FCirrovaCurve1D FlatZero = FCirrovaCurve1D::FromPairs({{0.0f, -0.0f}, {1.0f, -0.0f}});
	const float FlatValue = FlatZero.Evaluate(0.0f);
	CHECK(std::isfinite(FlatValue));
	CHECK_NEAR(FlatValue, 0.0f, 1e-6);

	// 重复、降序与非法点拒绝
	FCirrovaCurve1D Duplicate = FCirrovaCurve1D::FromPairs({{0.0f, 1.0f}, {0.0f, 2.0f}});
	Error = "stale";
	CHECK(!Duplicate.Validate(&Error));
	CHECK(!Error.empty());
	FCirrovaCurve1D Descending = FCirrovaCurve1D::FromPairs({{1.0f, 1.0f}, {0.0f, 2.0f}});
	CHECK(!Descending.Validate(&Error));
	CHECK(!Error.empty());
	FCirrovaCurve1D NonFiniteX = FCirrovaCurve1D::FromPairs({{0.0f, 1.0f}, {std::nanf(""), 2.0f}});
	CHECK(!NonFiniteX.Validate(&Error));
	FCirrovaCurve1D NonFiniteY = FCirrovaCurve1D::FromPairs({{0.0f, 1.0f}, {1.0f, std::numeric_limits<float>::infinity()}});
	CHECK(!NonFiniteY.Validate(&Error));
	FCirrovaCurve1D DescendingAfter = FCirrovaCurve1D::FromPairs({{0.0f, 1.0f}, {2.0f, 2.0f}, {1.0f, 3.0f}});
	CHECK(!DescendingAfter.Validate(&Error));

	// FromPairs 保持输入顺序，不做排序/过滤
	FCirrovaCurve1D Unordered = FCirrovaCurve1D::FromPairs({{2.0f, 3.0f}, {1.0f, 4.0f}});
	CHECK(Unordered.Points.size() == 2);
	if (Unordered.Points.size() == 2)
	{
		CHECK_NEAR(Unordered.Points[0].X, 2.0f, 1e-6);
		CHECK_NEAR(Unordered.Points[0].Y, 3.0f, 1e-6);
		CHECK_NEAR(Unordered.Points[1].X, 1.0f, 1e-6);
		CHECK_NEAR(Unordered.Points[1].Y, 4.0f, 1e-6);
	}
	CHECK(!Unordered.Validate(&Error));
	FCirrovaCurve1D FromEmpty = FCirrovaCurve1D::FromPairs({});
	CHECK(FromEmpty.IsEmpty());

	// 相等与内容哈希
	FCirrovaCurve1D EqualA = FCirrovaCurve1D::FromPairs({{0.0f, 1.0f}, {1.0f, 2.0f}});
	FCirrovaCurve1D EqualB = FCirrovaCurve1D::FromPairs({{0.0f, 1.0f}, {1.0f, 2.0f}});
	CHECK(EqualA == EqualB);
	CHECK(!(EqualA != EqualB));
	CHECK(EqualA.ContentHash() == EqualB.ContentHash());
	FCirrovaCurve1D DifferentY = FCirrovaCurve1D::FromPairs({{0.0f, 1.0f}, {1.0f, 2.5f}});
	CHECK(EqualA != DifferentY);
	CHECK(EqualA.ContentHash() != DifferentY.ContentHash());
	FCirrovaCurve1D Reordered = FCirrovaCurve1D::FromPairs({{1.0f, 2.0f}, {0.0f, 1.0f}});
	CHECK(EqualA != Reordered);
	CHECK(EqualA.ContentHash() != Reordered.ContentHash());
	FCirrovaCurve1D ZeroPositive = FCirrovaCurve1D::FromPairs({{0.0f, 0.0f}, {1.0f, 2.0f}});
	FCirrovaCurve1D ZeroNegative = FCirrovaCurve1D::FromPairs({{-0.0f, -0.0f}, {1.0f, 2.0f}});
	CHECK(ZeroPositive == ZeroNegative);
	CHECK(ZeroPositive.ContentHash() == ZeroNegative.ContentHash());
	FCirrovaCurve1D NanCurve = FCirrovaCurve1D::FromPairs({{std::nanf(""), 1.0f}});
	CHECK(!(NanCurve == NanCurve));
	CHECK(NanCurve != NanCurve);
	CHECK(Empty != EqualA);
}

static void TestSpringModel()
{
	const double Pi = 3.14159265358979323846;

	// 设置校验
	FCirrovaSpringSettings Raw;
	CHECK(Raw.Mode == ECirrovaSpringMode::RawStiffnessDamping);
	std::string Error = "stale";
	CHECK(Raw.Validate(&Error));
	CHECK(Error.empty());
	Raw.StiffnessNPerM = 1234.5f;
	Raw.DampingNsPerM = 67.5f;
	CHECK(Raw.Validate());
	Raw.StiffnessNPerM = -1.0f;
	CHECK(!Raw.Validate(&Error));
	CHECK(!Error.empty());
	Raw = FCirrovaSpringSettings{};
	Raw.DampingNsPerM = std::nanf("");
	CHECK(!Raw.Validate());
	Raw = FCirrovaSpringSettings{};
	Raw.StiffnessNPerM = std::numeric_limits<float>::infinity();
	CHECK(!Raw.Validate());

	FCirrovaSpringSettings Freq;
	Freq.Mode = ECirrovaSpringMode::FrequencyAndDamping;
	CHECK(!Freq.Validate());
	Freq.FrequencyHz = 2.0f;
	Freq.DampingRatio = 0.5f;
	CHECK(Freq.Validate(&Error));
	CHECK(Error.empty());
	Freq.FrequencyHz = 0.0f;
	CHECK(!Freq.Validate());
	Freq.FrequencyHz = -1.0f;
	CHECK(!Freq.Validate());
	Freq.FrequencyHz = std::nanf("");
	CHECK(!Freq.Validate());
	Freq.FrequencyHz = 2.0f;
	Freq.DampingRatio = -0.1f;
	CHECK(!Freq.Validate());
	Freq.DampingRatio = std::nanf("");
	CHECK(!Freq.Validate());
	Freq.DampingRatio = std::numeric_limits<float>::infinity();
	CHECK(!Freq.Validate());
	Freq.DampingRatio = 0.0f;
	CHECK(Freq.Validate());

	FCirrovaSpringSettings MassNorm;
	MassNorm.Mode = ECirrovaSpringMode::MassNormalizedStiffnessAndDamping;
	CHECK(!MassNorm.Validate());
	MassNorm.StiffnessPerMass = 100.0f;
	MassNorm.DampingPerMass = 10.0f;
	CHECK(MassNorm.Validate(&Error));
	CHECK(Error.empty());
	MassNorm.StiffnessPerMass = 0.0f;
	CHECK(!MassNorm.Validate());
	MassNorm.StiffnessPerMass = std::nanf("");
	CHECK(!MassNorm.Validate());
	MassNorm.StiffnessPerMass = 100.0f;
	MassNorm.DampingPerMass = -1.0f;
	CHECK(!MassNorm.Validate());
	MassNorm.DampingPerMass = std::numeric_limits<float>::infinity();
	CHECK(!MassNorm.Validate());
	MassNorm.DampingPerMass = 0.0f;
	CHECK(MassNorm.Validate());

	FCirrovaSpringSettings BadMode;
	BadMode.Mode = static_cast<ECirrovaSpringMode>(99);
	CHECK(!BadMode.Validate(&Error));
	CHECK(!Error.empty());

	// 有效质量：平移、转动、组合与非法回退
	const float IdentityInv[9] = {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
	const float ZeroArm[3] = {0.0f, 0.0f, 0.0f};
	const float ArmX[3] = {1.0f, 0.0f, 0.0f};
	const float ArmY[3] = {0.0f, 1.0f, 0.0f};
	const float AxisY[3] = {0.0f, 1.0f, 0.0f};
	const float AxisZ[3] = {0.0f, 0.0f, 1.0f};
	const float ArmAlongAxis[3] = {1.0f, 3.0f, 0.0f};

	CHECK_NEAR(ComputeEffectiveMassKg(10.0f, IdentityInv, ZeroArm, AxisY), 10.0f, 1e-6);
	CHECK_NEAR(ComputeEffectiveMassKg(10.0f, IdentityInv, ArmX, AxisY), 10.0f / 11.0f, 1e-6);
	CHECK_NEAR(ComputeEffectiveMassKg(1.0f, IdentityInv, ArmX, AxisY), 0.5f, 1e-6);
	CHECK_NEAR(ComputeEffectiveMassKg(2.0f, IdentityInv, ArmX, AxisY), 2.0f / 3.0f, 1e-6);
	// 沿弹簧轴平移力点不改变 r×n，有效质量与“形状原点”无关。
	CHECK_NEAR(ComputeEffectiveMassKg(1.0f, IdentityInv, ArmAlongAxis, AxisY), 0.5f, 1e-6);
	const float DiagInv[9] = {1.0f, 0.0f, 0.0f, 0.0f, 2.0f, 0.0f, 0.0f, 0.0f, 3.0f};
	CHECK_NEAR(ComputeEffectiveMassKg(1.0f, DiagInv, ArmX, AxisY), 0.25f, 1e-6);
	const float CoupledInv[9] = {2.0f, 1.0f, 0.0f, 1.0f, 2.0f, 0.0f, 0.0f, 0.0f, 1.0f};
	CHECK_NEAR(ComputeEffectiveMassKg(1.0f, CoupledInv, ArmY, AxisZ), 1.0f / 3.0f, 1e-6);

	CHECK(ComputeEffectiveMassKg(0.0f, IdentityInv, ArmX, AxisY) == 0.0f);
	CHECK(ComputeEffectiveMassKg(-5.0f, IdentityInv, ArmX, AxisY) == 0.0f);
	CHECK(ComputeEffectiveMassKg(std::nanf(""), IdentityInv, ArmX, AxisY) == 0.0f);
	CHECK(ComputeEffectiveMassKg(std::numeric_limits<float>::infinity(), IdentityInv, ArmX, AxisY) == 0.0f);
	CHECK_NEAR(ComputeEffectiveMassKg(7.0f, nullptr, ArmX, AxisY), 7.0f, 1e-6);
	CHECK_NEAR(ComputeEffectiveMassKg(7.0f, IdentityInv, nullptr, AxisY), 7.0f, 1e-6);
	CHECK_NEAR(ComputeEffectiveMassKg(7.0f, IdentityInv, ArmX, nullptr), 7.0f, 1e-6);
	float BadInv[9] = {1.0f, 0.0f, 0.0f, 0.0f, std::nanf(""), 0.0f, 0.0f, 0.0f, 1.0f};
	CHECK_NEAR(ComputeEffectiveMassKg(7.0f, BadInv, ArmX, AxisY), 7.0f, 1e-6);
	float BadArm[3] = {1.0f, std::numeric_limits<float>::infinity(), 0.0f};
	CHECK_NEAR(ComputeEffectiveMassKg(7.0f, IdentityInv, BadArm, AxisY), 7.0f, 1e-6);
	float BadAxis[3] = {0.0f, std::nanf(""), 0.0f};
	CHECK_NEAR(ComputeEffectiveMassKg(7.0f, IdentityInv, ArmX, BadAxis), 7.0f, 1e-6);
	const float HugeArm[3] = {std::numeric_limits<float>::max(), 0.0f, 0.0f};
	const float HugeResult = ComputeEffectiveMassKg(2.0f, IdentityInv, HugeArm, AxisY);
	CHECK(std::isfinite(HugeResult));
	CHECK(HugeResult <= 2.0f);

	// Raw / Frequency / MassNormalized 换算
	float K = 0.0f;
	float C = 0.0f;
	FCirrovaSpringSettings RawConv;
	RawConv.StiffnessNPerM = 1500.0f;
	RawConv.DampingNsPerM = 80.0f;
	ConvertSpringToStiffnessDamping(RawConv, 0.0f, K, C);
	CHECK_NEAR(K, 1500.0f, 1e-4);
	CHECK_NEAR(C, 80.0f, 1e-4);
	ConvertSpringToStiffnessDamping(RawConv, std::nanf(""), K, C);
	CHECK_NEAR(K, 1500.0f, 1e-4);
	CHECK_NEAR(C, 80.0f, 1e-4);
	RawConv.StiffnessNPerM = -10.0f;
	RawConv.DampingNsPerM = std::nanf("");
	ConvertSpringToStiffnessDamping(RawConv, 2.0f, K, C);
	CHECK(K == 0.0f && C == 0.0f);

	FCirrovaSpringSettings FreqConv;
	FreqConv.Mode = ECirrovaSpringMode::FrequencyAndDamping;
	FreqConv.FrequencyHz = 1.0f;
	FreqConv.DampingRatio = 0.5f;
	ConvertSpringToStiffnessDamping(FreqConv, 2.0f, K, C);
	const double Omega = 2.0 * Pi;
	CHECK_NEAR(K, static_cast<float>(2.0 * Omega * Omega), 1e-3);
	CHECK_NEAR(C, static_cast<float>(2.0 * 2.0 * 0.5 * Omega), 1e-3);
	FreqConv.DampingRatio = 1.0f;
	ConvertSpringToStiffnessDamping(FreqConv, 2.0f, K, C);
	CHECK_NEAR(C, static_cast<float>(2.0 * 2.0 * 1.0 * Omega), 1e-3);
	FreqConv.DampingRatio = 0.5f;
	ConvertSpringToStiffnessDamping(FreqConv, 0.0f, K, C);
	CHECK(K == 0.0f && C == 0.0f);
	ConvertSpringToStiffnessDamping(FreqConv, std::nanf(""), K, C);
	CHECK(K == 0.0f && C == 0.0f);
	FreqConv.FrequencyHz = 0.0f;
	ConvertSpringToStiffnessDamping(FreqConv, 2.0f, K, C);
	CHECK(K == 0.0f && C == 0.0f);
	FreqConv.FrequencyHz = 1.0f;
	FreqConv.DampingRatio = -1.0f;
	ConvertSpringToStiffnessDamping(FreqConv, 2.0f, K, C);
	CHECK(K == 0.0f && C == 0.0f);

	FCirrovaSpringSettings MassConv;
	MassConv.Mode = ECirrovaSpringMode::MassNormalizedStiffnessAndDamping;
	MassConv.StiffnessPerMass = 100.0f;
	MassConv.DampingPerMass = 5.0f;
	ConvertSpringToStiffnessDamping(MassConv, 2.0f, K, C);
	CHECK_NEAR(K, 200.0f, 1e-4);
	CHECK_NEAR(C, 10.0f, 1e-4);
	ConvertSpringToStiffnessDamping(MassConv, -1.0f, K, C);
	CHECK(K == 0.0f && C == 0.0f);
	MassConv.StiffnessPerMass = 0.0f;
	ConvertSpringToStiffnessDamping(MassConv, 2.0f, K, C);
	CHECK(K == 0.0f && C == 0.0f);
	MassConv.StiffnessPerMass = 100.0f;
	MassConv.DampingPerMass = std::nanf("");
	ConvertSpringToStiffnessDamping(MassConv, 2.0f, K, C);
	CHECK(K == 0.0f && C == 0.0f);
	MassConv.DampingPerMass = 0.0f;
	MassConv.StiffnessPerMass = 2.0f;
	ConvertSpringToStiffnessDamping(MassConv, std::numeric_limits<float>::max(), K, C);
	CHECK(K == 0.0f && C == 0.0f);

	FCirrovaSpringSettings UnknownMode;
	UnknownMode.Mode = static_cast<ECirrovaSpringMode>(7);
	ConvertSpringToStiffnessDamping(UnknownMode, 2.0f, K, C);
	CHECK(K == 0.0f && C == 0.0f);

	// 几何夹角补偿
	float GK = 0.0f;
	float GC = 0.0f;
	ApplySpringGeometryCompensation(100.0f, 10.0f, false, 0.5f, GK, GC);
	CHECK_NEAR(GK, 100.0f, 1e-5);
	CHECK_NEAR(GC, 10.0f, 1e-5);
	ApplySpringGeometryCompensation(100.0f, 10.0f, false, std::nanf(""), GK, GC);
	CHECK_NEAR(GK, 100.0f, 1e-5);
	CHECK_NEAR(GC, 10.0f, 1e-5);
	ApplySpringGeometryCompensation(std::nanf(""), std::numeric_limits<float>::infinity(), false, 0.5f, GK, GC);
	CHECK(GK == 0.0f && GC == 0.0f);
	ApplySpringGeometryCompensation(100.0f, 10.0f, true, 1.0f, GK, GC);
	CHECK_NEAR(GK, 100.0f, 1e-4);
	CHECK_NEAR(GC, 10.0f, 1e-4);
	ApplySpringGeometryCompensation(100.0f, 10.0f, true, 0.5f, GK, GC);
	CHECK_NEAR(GK, 200.0f, 1e-4);
	CHECK_NEAR(GC, 20.0f, 1e-4);
	ApplySpringGeometryCompensation(100.0f, 10.0f, true, 0.2f, GK, GC);
	CHECK_NEAR(GK, 500.0f, 1e-3);
	CHECK_NEAR(GC, 50.0f, 1e-3);
	ApplySpringGeometryCompensation(100.0f, 10.0f, true, 0.1f, GK, GC);
	CHECK_NEAR(GK, 1000.0f, 1e-2);
	CHECK_NEAR(GC, 100.0f, 1e-2);
	ApplySpringGeometryCompensation(100.0f, 10.0f, true, 0.05f, GK, GC);
	CHECK_NEAR(GK, 1000.0f, 1e-2);
	CHECK_NEAR(GC, 100.0f, 1e-2);
	ApplySpringGeometryCompensation(100.0f, 10.0f, true, 0.0f, GK, GC);
	CHECK_NEAR(GK, 1000.0f, 1e-2);
	ApplySpringGeometryCompensation(100.0f, 10.0f, true, -1.0f, GK, GC);
	CHECK_NEAR(GK, 1000.0f, 1e-2);
	ApplySpringGeometryCompensation(100.0f, 10.0f, true, 2.0f, GK, GC);
	CHECK_NEAR(GK, 100.0f, 1e-4);
	CHECK_NEAR(GC, 10.0f, 1e-4);
	ApplySpringGeometryCompensation(100.0f, 10.0f, true, std::nanf(""), GK, GC);
	CHECK_NEAR(GK, 100.0f, 1e-4);
	CHECK_NEAR(GC, 10.0f, 1e-4);
	ApplySpringGeometryCompensation(100.0f, 10.0f, true, std::numeric_limits<float>::infinity(), GK, GC);
	CHECK_NEAR(GK, 100.0f, 1e-4);
	CHECK_NEAR(GC, 10.0f, 1e-4);
	ApplySpringGeometryCompensation(std::nanf(""), 10.0f, true, 0.5f, GK, GC);
	CHECK(GK == 0.0f);
	CHECK_NEAR(GC, 20.0f, 1e-4);

	// 组合入口
	FCirrovaSpringSettings LoadSettings;
	LoadSettings.StiffnessNPerM = 5000.0f;
	LoadSettings.DampingNsPerM = 300.0f;
	FCirrovaSpringLoadParameters Load = ComputeSpringLoadParameters(
		LoadSettings, 2.0f, IdentityInv, ZeroArm, AxisY, false, 0.0f);
	CHECK(Load.bValid);
	CHECK_NEAR(Load.EffectiveMassKg, 2.0f, 1e-6);
	CHECK_NEAR(Load.StiffnessNPerM, 5000.0f, 1e-3);
	CHECK_NEAR(Load.DampingNsPerM, 300.0f, 1e-3);

	LoadSettings.Mode = ECirrovaSpringMode::FrequencyAndDamping;
	LoadSettings.FrequencyHz = 1.0f;
	LoadSettings.DampingRatio = 0.5f;
	Load = ComputeSpringLoadParameters(
		LoadSettings, 2.0f, IdentityInv, ZeroArm, AxisY, true, 0.5f);
	CHECK(Load.bValid);
	CHECK_NEAR(Load.EffectiveMassKg, 2.0f, 1e-6);
	CHECK_NEAR(Load.StiffnessNPerM, static_cast<float>(4.0 * Omega * Omega), 1e-3);
	CHECK_NEAR(Load.DampingNsPerM, static_cast<float>(4.0 * Omega), 1e-3);

	LoadSettings.Mode = ECirrovaSpringMode::MassNormalizedStiffnessAndDamping;
	LoadSettings.StiffnessPerMass = 100.0f;
	LoadSettings.DampingPerMass = 10.0f;
	Load = ComputeSpringLoadParameters(
		LoadSettings, 1.0f, IdentityInv, ArmX, AxisY, false, 0.0f);
	CHECK(Load.bValid);
	CHECK_NEAR(Load.EffectiveMassKg, 0.5f, 1e-6);
	CHECK_NEAR(Load.StiffnessNPerM, 50.0f, 1e-4);
	CHECK_NEAR(Load.DampingNsPerM, 5.0f, 1e-4);

	LoadSettings.Mode = ECirrovaSpringMode::FrequencyAndDamping;
	LoadSettings.FrequencyHz = 1.0f;
	LoadSettings.DampingRatio = 0.5f;
	Load = ComputeSpringLoadParameters(
		LoadSettings, 0.0f, IdentityInv, ZeroArm, AxisY, false, 0.0f);
	CHECK(Load.bValid);
	CHECK(Load.EffectiveMassKg == 0.0f);
	CHECK(Load.StiffnessNPerM == 0.0f && Load.DampingNsPerM == 0.0f);

	LoadSettings.Mode = ECirrovaSpringMode::RawStiffnessDamping;
	LoadSettings.StiffnessNPerM = 100.0f;
	LoadSettings.DampingNsPerM = 20.0f;
	Load = ComputeSpringLoadParameters(
		LoadSettings, std::nanf(""), IdentityInv, ZeroArm, AxisY, false, 0.0f);
	CHECK(Load.bValid);
	CHECK(Load.EffectiveMassKg == 0.0f);
	CHECK_NEAR(Load.StiffnessNPerM, 100.0f, 1e-4);
	CHECK_NEAR(Load.DampingNsPerM, 20.0f, 1e-4);
	Load = ComputeSpringLoadParameters(
		LoadSettings, 1.0f, IdentityInv, ZeroArm, AxisY, true, std::nanf(""));
	CHECK(Load.bValid);
	CHECK_NEAR(Load.StiffnessNPerM, 100.0f, 1e-4);
	CHECK_NEAR(Load.DampingNsPerM, 20.0f, 1e-4);
}

static void TestFrictionCombine()
{
	FCirrovaFrictionCombineInput In;
	In.GroundFriction = 1.0f;
	In.GroundStaticFriction = 1.0f;
	In.TireLongitudinalCoefficient = 1.2f;
	In.TireLateralCoefficient = 1.2f;
	In.StaticScale = 1.0f;

	const auto InRange = [](const FCirrovaFrictionCombineOutput& Out)
	{
		return std::isfinite(Out.LongitudinalCoefficient) && std::isfinite(Out.LateralCoefficient)
			&& std::isfinite(Out.StaticScale)
			&& Out.LongitudinalCoefficient >= 0.0f && Out.LongitudinalCoefficient <= 2.0f
			&& Out.LateralCoefficient >= 0.0f && Out.LateralCoefficient <= 2.0f
			&& Out.StaticScale >= 0.0f && Out.StaticScale <= 2.0f;
	};

	// TireTimesGroundRoot 公式
	FCirrovaFrictionCombineOutput GroundRootFormula = CombineFriction(ECirrovaFrictionCombine::TireTimesGroundRoot, In);
	CHECK_NEAR(GroundRootFormula.LongitudinalCoefficient, 1.2f, 1e-6);
	CHECK_NEAR(GroundRootFormula.LateralCoefficient, 1.2f, 1e-6);
	CHECK_NEAR(GroundRootFormula.StaticScale, 1.0f, 1e-6);

	FCirrovaFrictionCombineInput HardGround = In;
	HardGround.GroundFriction = 4.0f;
	const FCirrovaFrictionCombineOutput HardOut = CombineFriction(ECirrovaFrictionCombine::TireTimesGroundRoot, HardGround);
	const float SqrtTwo = static_cast<float>(std::sqrt(2.0));
	CHECK_NEAR(HardOut.LongitudinalCoefficient, 1.2f * SqrtTwo, 1e-5);
	CHECK_NEAR(HardOut.LateralCoefficient, 1.2f * SqrtTwo, 1e-5);
	CHECK_NEAR(HardOut.StaticScale, 1.0f, 1e-6);

	FCirrovaFrictionCombineInput ZeroGround = In;
	ZeroGround.GroundFriction = 0.0f;
	ZeroGround.StaticScale = 1.5f;
	const FCirrovaFrictionCombineOutput ZeroOut = CombineFriction(ECirrovaFrictionCombine::TireTimesGroundRoot, ZeroGround);
	CHECK_NEAR(ZeroOut.LongitudinalCoefficient, 0.0f, 1e-6);
	CHECK_NEAR(ZeroOut.LateralCoefficient, 0.0f, 1e-6);
	CHECK_NEAR(ZeroOut.StaticScale, 1.5f, 1e-6);

	FCirrovaFrictionCombineInput NegativeGround = In;
	NegativeGround.GroundFriction = -2.0f;
	const FCirrovaFrictionCombineOutput NegativeOut = CombineFriction(ECirrovaFrictionCombine::TireTimesGroundRoot, NegativeGround);
	CHECK_NEAR(NegativeOut.LongitudinalCoefficient, 1.2f, 1e-6);
	CHECK_NEAR(NegativeOut.LateralCoefficient, 1.2f, 1e-6);
	CHECK_NEAR(NegativeOut.StaticScale, 1.0f, 1e-6);

	FCirrovaFrictionCombineInput InfiniteGround = In;
	InfiniteGround.GroundFriction = std::numeric_limits<float>::infinity();
	const FCirrovaFrictionCombineOutput InfiniteOut = CombineFriction(ECirrovaFrictionCombine::TireTimesGroundRoot, InfiniteGround);
	CHECK_NEAR(InfiniteOut.LongitudinalCoefficient, 1.2f, 1e-6);
	CHECK_NEAR(InfiniteOut.StaticScale, 1.0f, 1e-6);

	FCirrovaFrictionCombineInput StaticHigh = In;
	StaticHigh.GroundStaticFriction = 4.0f;
	StaticHigh.StaticScale = 1.25f;
	const FCirrovaFrictionCombineOutput StaticHighOut = CombineFriction(ECirrovaFrictionCombine::TireTimesGroundRoot, StaticHigh);
	CHECK_NEAR(StaticHighOut.StaticScale, 1.25f * SqrtTwo, 1e-5);

	FCirrovaFrictionCombineInput StaticLow = In;
	StaticLow.GroundStaticFriction = 0.25f;
	const FCirrovaFrictionCombineOutput StaticLowOut = CombineFriction(ECirrovaFrictionCombine::TireTimesGroundRoot, StaticLow);
	CHECK_NEAR(StaticLowOut.StaticScale, 1.0f, 1e-6);

	FCirrovaFrictionCombineInput BadTire = In;
	BadTire.TireLongitudinalCoefficient = std::nanf("");
	BadTire.TireLateralCoefficient = -1.0f;
	const FCirrovaFrictionCombineOutput BadTireOut = CombineFriction(ECirrovaFrictionCombine::TireTimesGroundRoot, BadTire);
	CHECK(BadTireOut.LongitudinalCoefficient == 0.0f);
	CHECK(BadTireOut.LateralCoefficient == 0.0f);
	CHECK_NEAR(BadTireOut.StaticScale, 1.0f, 1e-6);

	FCirrovaFrictionCombineInput BadStatic = In;
	BadStatic.StaticScale = -5.0f;
	CHECK_NEAR(CombineFriction(ECirrovaFrictionCombine::TireTimesGroundRoot, BadStatic).StaticScale, 1.0f, 1e-6);
	BadStatic.StaticScale = std::nanf("");
	CHECK_NEAR(CombineFriction(ECirrovaFrictionCombine::TireTimesGroundRoot, BadStatic).StaticScale, 1.0f, 1e-6);

	FCirrovaFrictionCombineInput HugeTire = In;
	HugeTire.TireLongitudinalCoefficient = 5.0f;
	HugeTire.TireLateralCoefficient = 4.0f;
	const FCirrovaFrictionCombineOutput HugeTireOut = CombineFriction(ECirrovaFrictionCombine::TireTimesGroundRoot, HugeTire);
	CHECK_NEAR(HugeTireOut.LongitudinalCoefficient, 2.0f, 1e-6);
	CHECK_NEAR(HugeTireOut.LateralCoefficient, 2.0f, 1e-6);

	// 其余枚举公式
	FCirrovaFrictionCombineInput SqrtIn;
	SqrtIn.GroundFriction = 2.0f;
	SqrtIn.GroundStaticFriction = 2.0f;
	SqrtIn.TireLongitudinalCoefficient = 1.0f;
	SqrtIn.TireLateralCoefficient = 0.5f;
	const FCirrovaFrictionCombineOutput SqrtOut = CombineFriction(ECirrovaFrictionCombine::SqrtProduct, SqrtIn);
	CHECK_NEAR(SqrtOut.LongitudinalCoefficient, static_cast<float>(std::sqrt(2.0)), 1e-5);
	CHECK_NEAR(SqrtOut.LateralCoefficient, 1.0f, 1e-5);
	FCirrovaFrictionCombineInput SqrtOne = In;
	const FCirrovaFrictionCombineOutput SqrtOneOut = CombineFriction(ECirrovaFrictionCombine::SqrtProduct, SqrtOne);
	CHECK_NEAR(SqrtOneOut.LongitudinalCoefficient, static_cast<float>(std::sqrt(1.2)), 1e-5);

	FCirrovaFrictionCombineInput MultiplyIn;
	MultiplyIn.GroundFriction = 1.5f;
	MultiplyIn.GroundStaticFriction = 1.5f;
	MultiplyIn.TireLongitudinalCoefficient = 1.2f;
	MultiplyIn.TireLateralCoefficient = 0.5f;
	const FCirrovaFrictionCombineOutput MultiplyOut = CombineFriction(ECirrovaFrictionCombine::Multiply, MultiplyIn);
	CHECK_NEAR(MultiplyOut.LongitudinalCoefficient, 1.8f, 1e-5);
	CHECK_NEAR(MultiplyOut.LateralCoefficient, 0.75f, 1e-5);

	FCirrovaFrictionCombineInput MinMaxIn;
	MinMaxIn.GroundFriction = 1.5f;
	MinMaxIn.GroundStaticFriction = 1.5f;
	MinMaxIn.TireLongitudinalCoefficient = 1.2f;
	MinMaxIn.TireLateralCoefficient = 2.0f;
	const FCirrovaFrictionCombineOutput MinOut = CombineFriction(ECirrovaFrictionCombine::Minimum, MinMaxIn);
	CHECK_NEAR(MinOut.LongitudinalCoefficient, 1.2f, 1e-5);
	CHECK_NEAR(MinOut.LateralCoefficient, 1.5f, 1e-5);
	const FCirrovaFrictionCombineOutput MaxOut = CombineFriction(ECirrovaFrictionCombine::Maximum, MinMaxIn);
	CHECK_NEAR(MaxOut.LongitudinalCoefficient, 1.5f, 1e-5);
	CHECK_NEAR(MaxOut.LateralCoefficient, 2.0f, 1e-5);

	FCirrovaFrictionCombineInput AvgIn;
	AvgIn.GroundFriction = 1.5f;
	AvgIn.GroundStaticFriction = 1.5f;
	AvgIn.TireLongitudinalCoefficient = 1.2f;
	AvgIn.TireLateralCoefficient = 0.5f;
	const FCirrovaFrictionCombineOutput AvgOut = CombineFriction(ECirrovaFrictionCombine::Average, AvgIn);
	CHECK_NEAR(AvgOut.LongitudinalCoefficient, 1.35f, 1e-5);
	CHECK_NEAR(AvgOut.LateralCoefficient, 1.0f, 1e-5);
	FCirrovaFrictionCombineInput AvgClamp;
	AvgClamp.GroundFriction = 2.0f;
	AvgClamp.GroundStaticFriction = 2.0f;
	AvgClamp.TireLongitudinalCoefficient = 3.0f;
	AvgClamp.TireLateralCoefficient = 3.0f;
	const FCirrovaFrictionCombineOutput AvgClampOut = CombineFriction(ECirrovaFrictionCombine::Average, AvgClamp);
	CHECK_NEAR(AvgClampOut.LongitudinalCoefficient, 2.0f, 1e-6);
	CHECK_NEAR(AvgClampOut.LateralCoefficient, 2.0f, 1e-6);

	FCirrovaFrictionCombineInput MultiplyStatic = In;
	MultiplyStatic.GroundStaticFriction = 4.0f;
	MultiplyStatic.StaticScale = 1.2f;
	MultiplyStatic.TireLongitudinalCoefficient = 1.0f;
	MultiplyStatic.TireLateralCoefficient = 1.0f;
	const FCirrovaFrictionCombineOutput MultiplyStaticOut = CombineFriction(ECirrovaFrictionCombine::Multiply, MultiplyStatic);
	CHECK_NEAR(MultiplyStaticOut.StaticScale, 1.2f * SqrtTwo, 1e-5);

	// 自定义策略与输入清洗
	FFrictionCombineTestPolicy Policy;
	Policy.Output.LongitudinalCoefficient = 0.4f;
	Policy.Output.LateralCoefficient = 0.6f;
	Policy.Output.StaticScale = 1.5f;
	FCirrovaFrictionCombineInput CustomIn = In;
	CustomIn.GroundFriction = 4.0f;
	CustomIn.GroundStaticFriction = std::nanf("");
	CustomIn.TireLongitudinalCoefficient = -1.0f;
	CustomIn.TireLateralCoefficient = 5.0f;
	CustomIn.StaticScale = std::nanf("");
	CustomIn.GroundSurfaceStableKey = 0x123456789ULL;
	CustomIn.WheelIndex = 7;
	const FCirrovaFrictionCombineOutput CustomOut = CombineFriction(ECirrovaFrictionCombine::Custom, CustomIn, &Policy);
	CHECK(Policy.Calls == 1);
	CHECK_NEAR(Policy.LastInput.GroundFriction, 2.0f, 1e-6);
	CHECK_NEAR(Policy.LastInput.GroundStaticFriction, 2.0f, 1e-6);
	CHECK_NEAR(Policy.LastInput.TireLongitudinalCoefficient, 0.0f, 1e-6);
	CHECK_NEAR(Policy.LastInput.TireLateralCoefficient, 5.0f, 1e-6);
	CHECK_NEAR(Policy.LastInput.StaticScale, 1.0f, 1e-6);
	CHECK(Policy.LastInput.WheelIndex == 7);
	CHECK(Policy.LastInput.GroundSurfaceStableKey == 0x123456789ULL);
	CHECK_NEAR(CustomOut.LongitudinalCoefficient, 0.4f, 1e-6);
	CHECK_NEAR(CustomOut.LateralCoefficient, 0.6f, 1e-6);
	CHECK_NEAR(CustomOut.StaticScale, 1.5f, 1e-6);

	const FCirrovaFrictionCombineOutput GroundRootRef = CombineFriction(ECirrovaFrictionCombine::TireTimesGroundRoot, In);
	const FCirrovaFrictionCombineOutput CustomNullOut = CombineFriction(ECirrovaFrictionCombine::Custom, In, nullptr);
	CHECK(CustomNullOut.LongitudinalCoefficient == GroundRootRef.LongitudinalCoefficient);
	CHECK(CustomNullOut.LateralCoefficient == GroundRootRef.LateralCoefficient);
	CHECK(CustomNullOut.StaticScale == GroundRootRef.StaticScale);

	FFrictionCombineTestPolicy Partial;
	Partial.Output.LongitudinalCoefficient = std::nanf("");
	Partial.Output.LateralCoefficient = 0.5f;
	Partial.Output.StaticScale = std::numeric_limits<float>::infinity();
	const FCirrovaFrictionCombineOutput PartialOut = CombineFriction(ECirrovaFrictionCombine::Custom, In, &Partial);
	CHECK_NEAR(PartialOut.LongitudinalCoefficient, 1.2f, 1e-6);
	CHECK_NEAR(PartialOut.LateralCoefficient, 0.5f, 1e-6);
	CHECK_NEAR(PartialOut.StaticScale, 1.0f, 1e-6);

	FCirrovaFrictionCombineInput HighStatic = In;
	HighStatic.GroundStaticFriction = 4.0f;
	HighStatic.StaticScale = 1.1f;
	const FCirrovaFrictionCombineOutput HighStaticOut = CombineFriction(ECirrovaFrictionCombine::TireTimesGroundRoot, HighStatic);
	FFrictionCombineTestPolicy AllBad;
	AllBad.Output.LongitudinalCoefficient = std::nanf("");
	AllBad.Output.LateralCoefficient = std::numeric_limits<float>::infinity();
	AllBad.Output.StaticScale = std::nanf("");
	const FCirrovaFrictionCombineOutput AllBadOut = CombineFriction(ECirrovaFrictionCombine::Custom, HighStatic, &AllBad);
	CHECK_NEAR(AllBadOut.LongitudinalCoefficient, HighStaticOut.LongitudinalCoefficient, 1e-6);
	CHECK_NEAR(AllBadOut.LateralCoefficient, HighStaticOut.LateralCoefficient, 1e-6);
	CHECK_NEAR(AllBadOut.StaticScale, HighStaticOut.StaticScale, 1e-6);

	FFrictionCombineTestPolicy ClampingPolicy;
	ClampingPolicy.Output.LongitudinalCoefficient = -3.0f;
	ClampingPolicy.Output.LateralCoefficient = 9.0f;
	ClampingPolicy.Output.StaticScale = 4.0f;
	const FCirrovaFrictionCombineOutput ClampedCustomOut = CombineFriction(ECirrovaFrictionCombine::Custom, In, &ClampingPolicy);
	CHECK_NEAR(ClampedCustomOut.LongitudinalCoefficient, 0.0f, 1e-6);
	CHECK_NEAR(ClampedCustomOut.LateralCoefficient, 2.0f, 1e-6);
	CHECK_NEAR(ClampedCustomOut.StaticScale, 2.0f, 1e-6);

	FFrictionCombineTestPolicy UnusedPolicy;
	UnusedPolicy.Output.LongitudinalCoefficient = 0.1f;
	const FCirrovaFrictionCombineOutput NonCustomOut = CombineFriction(ECirrovaFrictionCombine::Multiply, In, &UnusedPolicy);
	CHECK(UnusedPolicy.Calls == 0);
	CHECK_NEAR(NonCustomOut.LongitudinalCoefficient, 1.2f, 1e-6);

	// 所有枚举输出有限且位于 [0, 2]
	const ECirrovaFrictionCombine Modes[] = {
		ECirrovaFrictionCombine::TireTimesGroundRoot,
		ECirrovaFrictionCombine::SqrtProduct,
		ECirrovaFrictionCombine::Multiply,
		ECirrovaFrictionCombine::Minimum,
		ECirrovaFrictionCombine::Maximum,
		ECirrovaFrictionCombine::Average,
		ECirrovaFrictionCombine::Custom,
	};
	FCirrovaFrictionCombineInput Extreme = In;
	Extreme.GroundFriction = std::numeric_limits<float>::max();
	Extreme.GroundStaticFriction = std::numeric_limits<float>::max();
	Extreme.TireLongitudinalCoefficient = std::numeric_limits<float>::max();
	Extreme.TireLateralCoefficient = std::numeric_limits<float>::infinity();
	Extreme.StaticScale = std::numeric_limits<float>::max();
	FFrictionCombineTestPolicy RangePolicy;
	RangePolicy.Output.LongitudinalCoefficient = std::numeric_limits<float>::infinity();
	RangePolicy.Output.LateralCoefficient = -1.0f;
	RangePolicy.Output.StaticScale = 0.5f;
	for (const ECirrovaFrictionCombine Mode : Modes)
	{
		const FCirrovaFrictionCombineOutput RangeOut = CombineFriction(Mode, Extreme, &RangePolicy);
		CHECK(InRange(RangeOut));
		const FCirrovaFrictionCombineOutput ZeroRangeOut = CombineFriction(Mode, ZeroGround, &RangePolicy);
		CHECK(InRange(ZeroRangeOut));
		const FCirrovaFrictionCombineOutput NormalRangeOut = CombineFriction(Mode, In, nullptr);
		CHECK(InRange(NormalRangeOut));
	}

	// 默认轮胎最大冲量策略
	FCirrovaDefaultTireMaxImpulsePolicy DefaultPolicy;
	FCirrovaTireMaxImpulseInput ImpulseIn;
	ImpulseIn.ModelLongitudinalForceLimitN = 1234.5f;
	ImpulseIn.ModelLateralForceLimitN = 678.9f;
	FCirrovaTireMaxImpulseOutput ImpulseOut = DefaultPolicy.Evaluate(ImpulseIn);
	CHECK_NEAR(ImpulseOut.LongitudinalForceLimitN, 1234.5f, 1e-4);
	CHECK_NEAR(ImpulseOut.LateralForceLimitN, 678.9f, 1e-4);
	const ICirrovaTireMaxImpulsePolicy* PolicyBase = &DefaultPolicy;
	ImpulseOut = PolicyBase->Evaluate(ImpulseIn);
	CHECK_NEAR(ImpulseOut.LongitudinalForceLimitN, 1234.5f, 1e-4);
	CHECK_NEAR(ImpulseOut.LateralForceLimitN, 678.9f, 1e-4);
	ImpulseIn.ModelLongitudinalForceLimitN = -5.0f;
	ImpulseIn.ModelLateralForceLimitN = std::numeric_limits<float>::infinity();
	ImpulseOut = DefaultPolicy.Evaluate(ImpulseIn);
	CHECK(ImpulseOut.LongitudinalForceLimitN == 0.0f);
	CHECK(ImpulseOut.LateralForceLimitN == 0.0f);
	ImpulseIn.ModelLongitudinalForceLimitN = std::nanf("");
	ImpulseIn.ModelLateralForceLimitN = 0.0f;
	ImpulseOut = DefaultPolicy.Evaluate(ImpulseIn);
	CHECK(ImpulseOut.LongitudinalForceLimitN == 0.0f);
	CHECK(ImpulseOut.LateralForceLimitN == 0.0f);
	ImpulseIn.ModelLongitudinalForceLimitN = std::numeric_limits<float>::max();
	ImpulseIn.ModelLateralForceLimitN = 1e-9f;
	ImpulseOut = DefaultPolicy.Evaluate(ImpulseIn);
	CHECK(ImpulseOut.LongitudinalForceLimitN == std::numeric_limits<float>::max());
	CHECK_NEAR(ImpulseOut.LateralForceLimitN, 1e-9f, 1e-12);
}

static void TestTireCurvesAndModels()
{
	const float PiF = 3.14159265358979323846f;
	const float DegToRadF = PiF / 180.0f;

	// EvaluateTireFrictionCurve
	FCirrovaCurve1D MuCurve = FCirrovaCurve1D::FromPairs({{0.0f, 0.5f}, {1.0f, 1.5f}});
	CHECK_NEAR(EvaluateTireFrictionCurve(&MuCurve, 0.0f, 0.9f), 0.5f, 1e-5);
	CHECK_NEAR(EvaluateTireFrictionCurve(&MuCurve, 0.5f, 0.9f), 1.0f, 1e-5);
	CHECK_NEAR(EvaluateTireFrictionCurve(&MuCurve, -0.25f, 0.9f), 0.75f, 1e-5);
	CHECK_NEAR(EvaluateTireFrictionCurve(&MuCurve, 2.0f, 0.9f), 1.5f, 1e-5);
	CHECK_NEAR(EvaluateTireFrictionCurve(nullptr, 0.5f, 0.9f), 0.9f, 1e-6);
	FCirrovaCurve1D EmptyCurve;
	CHECK_NEAR(EvaluateTireFrictionCurve(&EmptyCurve, 0.5f, 0.9f), 0.9f, 1e-6);
	CHECK_NEAR(EvaluateTireFrictionCurve(&MuCurve, std::nanf(""), 0.9f), 0.9f, 1e-6);
	CHECK_NEAR(EvaluateTireFrictionCurve(&MuCurve, std::numeric_limits<float>::infinity(), 0.9f), 0.9f, 1e-6);
	CHECK_NEAR(EvaluateTireFrictionCurve(nullptr, 0.5f, -1.0f), 0.0f, 1e-6);
	CHECK_NEAR(EvaluateTireFrictionCurve(nullptr, 0.5f, std::nanf("")), 0.0f, 1e-6);
	CHECK_NEAR(EvaluateTireFrictionCurve(nullptr, 0.5f, std::numeric_limits<float>::infinity()), 0.0f, 1e-6);
	FCirrovaCurve1D HighMuCurve = FCirrovaCurve1D::FromPairs({{0.0f, 2.5f}});
	CHECK_NEAR(EvaluateTireFrictionCurve(&HighMuCurve, 0.0f, 1.0f), 2.0f, 1e-6);
	CHECK_NEAR(EvaluateTireFrictionCurve(&HighMuCurve, 5.0f, 1.0f), 2.0f, 1e-6);
	FCirrovaCurve1D NegativeMuCurve = FCirrovaCurve1D::FromPairs({{0.0f, -1.0f}});
	CHECK_NEAR(EvaluateTireFrictionCurve(&NegativeMuCurve, 0.5f, 1.0f), 0.0f, 1e-6);
	FCirrovaCurve1D ZeroCrossingMu = FCirrovaCurve1D::FromPairs({{0.0f, -1.0f}, {1.0f, 1.0f}});
	const float ZeroMu = EvaluateTireFrictionCurve(&ZeroCrossingMu, 0.5f, 9.0f);
	CHECK(std::isfinite(ZeroMu));
	CHECK_NEAR(ZeroMu, 0.0f, 1e-6);

	// ValidateSlipGraph
	std::string Error = "stale";
	CHECK(ValidateSlipGraph({}, &Error));
	CHECK(Error.empty());
	std::vector<FCirrovaSlipPoint> ValidGraph = {{-10.0f, -50.0f}, {0.0f, 0.0f}, {10.0f, 50.0f}};
	CHECK(ValidateSlipGraph(ValidGraph, &Error));
	CHECK(Error.empty());
	std::vector<FCirrovaSlipPoint> DuplicateGraph = {{0.0f, 0.0f}, {0.0f, 10.0f}};
	CHECK(!ValidateSlipGraph(DuplicateGraph, &Error));
	CHECK(!Error.empty());
	std::vector<FCirrovaSlipPoint> DescendingGraph = {{5.0f, 0.0f}, {1.0f, 0.0f}};
	CHECK(!ValidateSlipGraph(DescendingGraph, &Error));
	std::vector<FCirrovaSlipPoint> NanAngleGraph = {{std::nanf(""), 0.0f}, {1.0f, 0.0f}};
	CHECK(!ValidateSlipGraph(NanAngleGraph, &Error));
	std::vector<FCirrovaSlipPoint> InfForceGraph = {{0.0f, 0.0f}, {1.0f, std::numeric_limits<float>::infinity()}};
	CHECK(!ValidateSlipGraph(InfForceGraph, &Error));

	// 空曲线保持旧行为
	FTireModel Baseline = FTireModel::New(1.0f, 100.0f);
	Baseline.FrictionCoefficient = 1.0f;
	Baseline.LateralFrictionCoefficient = 1.0f;
	FCirrovaCurve1D EmptyLongCurve;
	FCirrovaCurve1D EmptyLateralCurve;
	FTireModel EmptyCurves = Baseline;
	EmptyCurves.LongitudinalFrictionCurve = &EmptyLongCurve;
	EmptyCurves.LateralFrictionCurve = &EmptyLateralCurve;
	const FTireConstraint BaselineConstraint = Baseline.ConstraintForces(0.0f, 0.1f, 0.0f, 500.0f);
	CHECK_NEAR(BaselineConstraint.LongitudinalLimit, 500.0f, 1e-3);
	CHECK_NEAR(BaselineConstraint.LateralLimit, 500.0f, 1e-3);
	CHECK_NEAR(BaselineConstraint.StaticLongitudinalLimit, 500.0f, 1e-3);
	CHECK_NEAR(BaselineConstraint.StaticLateralLimit, 500.0f, 1e-3);
	CHECK_NEAR(BaselineConstraint.LateralForce, -10.0f, 1e-3);
	CHECK(BaselineConstraint.RollingForce == 0.0f);
	const FTireConstraint EmptyCurvesConstraint = EmptyCurves.ConstraintForces(0.0f, 0.1f, 0.0f, 500.0f);
	CHECK(EmptyCurvesConstraint == BaselineConstraint);

	FWheelMotion Motion;
	Motion.AngularVelocity = 10.0f;
	Motion.GroundSpeed = 0.0f;
	Motion.Radius = 0.5f;
	Motion.Inertia = 1.0f;
	const FTireForces BaselineForces = Baseline.ImpulseForces(Motion, 0.0f, 0.0f, 500.0f, 0.01f);
	CHECK_NEAR(BaselineForces.Longitudinal, 500.0f, 1e-3);
	CHECK_NEAR(BaselineForces.Lateral, 0.0f, 1e-6);
	CHECK_NEAR(BaselineForces.WheelTorque, -250.0f, 1e-3);
	const FTireForces EmptyCurvesForces = EmptyCurves.ImpulseForces(Motion, 0.0f, 0.0f, 500.0f, 0.01f);
	CHECK(EmptyCurvesForces == BaselineForces);

	// 纵向 μ 曲线影响力限（含约束与冲量路径、上限钳制与零点）
	FCirrovaCurve1D LongMuCurve = FCirrovaCurve1D::FromPairs({{0.0f, 1.0f}, {1.0f, 0.5f}});
	FTireModel LongModel = Baseline;
	LongModel.LongitudinalFrictionCurve = &LongMuCurve;
	const FTireConstraint LongZero = LongModel.ConstraintForces(0.0f, 0.0f, 0.0f, 1000.0f);
	CHECK_NEAR(LongZero.LongitudinalLimit, 1000.0f, 1e-3);
	FWheelMotion SlipMotion;
	SlipMotion.AngularVelocity = 3.0f;
	SlipMotion.GroundSpeed = 1.0f;
	SlipMotion.Radius = 0.5f;
	SlipMotion.Inertia = 1.0f;
	const FTireConstraint SlipHalf = LongModel.ConstraintForcesWithMotion(SlipMotion, 0.0f, 0.0f, 1000.0f, 0.01f);
	CHECK_NEAR(SlipHalf.LongitudinalLimit, 750.0f, 1e-3);
	CHECK_NEAR(SlipHalf.StaticLongitudinalLimit, 750.0f, 1e-3);
	FTireModel LongOnlyModel = FTireModel::New(1.0f, 0.0f);
	LongOnlyModel.FrictionCoefficient = 1.0f;
	LongOnlyModel.LateralFrictionCoefficient = 0.0f;
	LongOnlyModel.LongitudinalFrictionCurve = &LongMuCurve;
	const FTireForces LongCurveForces = LongOnlyModel.ImpulseForces(Motion, 0.0f, 0.0f, 1000.0f, 0.01f);
	CHECK_NEAR(LongCurveForces.Longitudinal, 500.0f, 1e-3);
	CHECK_NEAR(LongCurveForces.WheelTorque, -250.0f, 1e-3);
	LongOnlyModel.LongitudinalFrictionCurve = &HighMuCurve;
	const FTireForces HighLongForces = LongOnlyModel.ImpulseForces(Motion, 0.0f, 0.0f, 1000.0f, 0.01f);
	CHECK_NEAR(HighLongForces.Longitudinal, 2000.0f, 1e-2);
	LongOnlyModel.LongitudinalFrictionCurve = &NegativeMuCurve;
	const FTireForces ZeroLongForces = LongOnlyModel.ImpulseForces(Motion, 0.0f, 0.0f, 1000.0f, 0.01f);
	CHECK(ZeroLongForces.Longitudinal == 0.0f);
	LongOnlyModel.LongitudinalFrictionCurve = &ZeroCrossingMu;
	const FTireForces CrossingForces = LongOnlyModel.ImpulseForces(Motion, 0.0f, 0.0f, 1000.0f, 0.01f);
	CHECK(std::isfinite(CrossingForces.Longitudinal));
	CHECK_NEAR(CrossingForces.Longitudinal, 1000.0f, 1e-2);

	// 侧向 μ 曲线影响力限与目标力（正负号与边界）
	FCirrovaCurve1D LatMuCurve = FCirrovaCurve1D::FromPairs({{0.0f, 0.4f}, {10.0f, 1.2f}});
	FTireModel LateralModel = Baseline;
	LateralModel.LateralFrictionCoefficient = 1.0f;
	LateralModel.LateralFrictionCurve = &LatMuCurve;
	const FTireConstraint LateralZero = LateralModel.ConstraintForces(0.0f, 0.0f, 0.0f, 1000.0f);
	CHECK_NEAR(LateralZero.LateralLimit, 400.0f, 1e-3);
	CHECK_NEAR(LateralZero.LateralForce, 0.0f, 1e-3);
	const float TenDegRad = 10.0f * DegToRadF;
	const FTireConstraint LateralTen = LateralModel.ConstraintForces(0.0f, TenDegRad, 0.0f, 1000.0f);
	CHECK_NEAR(LateralTen.LateralLimit, 1200.0f, 0.05f);
	CHECK_NEAR(LateralTen.LateralForce, -1200.0f, 0.05f);
	const float FiveDegRad = 5.0f * DegToRadF;
	const FTireConstraint LateralFive = LateralModel.ConstraintForces(0.0f, FiveDegRad, 0.0f, 1000.0f);
	CHECK_NEAR(LateralFive.LateralLimit, 800.0f, 0.05f);
	CHECK_NEAR(LateralFive.LateralForce, -800.0f, 0.05f);
	const FTireConstraint LateralNegativeTen = LateralModel.ConstraintForces(0.0f, -TenDegRad, 0.0f, 1000.0f);
	CHECK_NEAR(LateralNegativeTen.LateralLimit, 1200.0f, 0.05f);
	CHECK_NEAR(LateralNegativeTen.LateralForce, 1200.0f, 0.05f);
	FCirrovaCurve1D HighLateralMu = FCirrovaCurve1D::FromPairs({{0.0f, 2.5f}});
	LateralModel.LateralFrictionCurve = &HighLateralMu;
	const FTireConstraint LateralClamped = LateralModel.ConstraintForces(0.0f, TenDegRad, 0.0f, 1000.0f);
	CHECK_NEAR(LateralClamped.LateralLimit, 2000.0f, 0.05f);
	CHECK_NEAR(LateralClamped.LateralForce, -2000.0f, 0.05f);
	LateralModel.LateralFrictionCurve = &NegativeMuCurve;
	const FTireConstraint LateralZeroMu = LateralModel.ConstraintForces(0.0f, TenDegRad, 0.0f, 1000.0f);
	CHECK_NEAR(LateralZeroMu.LateralLimit, 0.0f, 1e-6);
	CHECK_NEAR(LateralZeroMu.LateralForce, 0.0f, 1e-6);
	CHECK_NEAR(LateralZeroMu.LongitudinalLimit, 1000.0f, 1e-3);
	LateralModel.LateralFrictionCurve = &LatMuCurve;
	FWheelMotion Stationary;
	Stationary.AngularVelocity = 0.0f;
	Stationary.GroundSpeed = 0.0f;
	Stationary.Radius = 0.5f;
	Stationary.Inertia = 1.0f;
	const FTireForces LateralImpulse = LateralModel.ImpulseForces(Stationary, TenDegRad, 0.0f, 1000.0f, 0.01f);
	CHECK_NEAR(LateralImpulse.Longitudinal, 0.0f, 1e-6);
	CHECK_NEAR(LateralImpulse.Lateral, -1200.0f, 0.05f);

	// 侧向力图 > 侧向 μ 曲线 > 线性侧偏刚度
	FTireModel GraphModel = Baseline;
	GraphModel.LateralFrictionCoefficient = 1.0f;
	GraphModel.LateralSlipGraph = {{0.0f, 0.0f}, {2.0f, -50.0f}};
	FCirrovaCurve1D HighLateralCurve = FCirrovaCurve1D::FromPairs({{0.0f, 1.0f}});
	GraphModel.LateralFrictionCurve = &HighLateralCurve;
	const float OneDegRad = DegToRadF;
	FTireConstraint GraphConstraint = GraphModel.ConstraintForces(0.0f, OneDegRad, 0.0f, 1000.0f);
	CHECK_NEAR(GraphConstraint.LateralLimit, 1000.0f, 1e-3);
	CHECK_NEAR(GraphConstraint.LateralForce, -25.0f, 0.05f);
	GraphModel.LateralSlipGraphMultiplier = 2.0f;
	GraphConstraint = GraphModel.ConstraintForces(0.0f, OneDegRad, 0.0f, 1000.0f);
	CHECK_NEAR(GraphConstraint.LateralForce, -50.0f, 0.1f);
	GraphModel.LateralSlipGraphMultiplier = std::nanf("");
	GraphConstraint = GraphModel.ConstraintForces(0.0f, OneDegRad, 0.0f, 1000.0f);
	CHECK_NEAR(GraphConstraint.LateralForce, -25.0f, 0.05f);
	GraphModel.LateralSlipGraphMultiplier = -2.0f;
	GraphConstraint = GraphModel.ConstraintForces(0.0f, OneDegRad, 0.0f, 1000.0f);
	CHECK_NEAR(GraphConstraint.LateralForce, 0.0f, 1e-6);
	GraphModel.LateralSlipGraphMultiplier = 1.0f;
	FCirrovaCurve1D LowLateralCurve = FCirrovaCurve1D::FromPairs({{0.0f, 0.01f}});
	GraphModel.LateralFrictionCurve = &LowLateralCurve;
	GraphConstraint = GraphModel.ConstraintForces(0.0f, OneDegRad, 0.0f, 1000.0f);
	CHECK_NEAR(GraphConstraint.LateralLimit, 10.0f, 1e-3);
	CHECK_NEAR(GraphConstraint.LateralForce, -10.0f, 1e-3);

	GraphModel.LateralSlipGraph.clear();
	GraphModel.LateralFrictionCurve = &LatMuCurve;
	const FTireConstraint GraphClearedConstraint = GraphModel.ConstraintForces(0.0f, TenDegRad, 0.0f, 1000.0f);
	CHECK_NEAR(GraphClearedConstraint.LateralLimit, 1200.0f, 0.05f);
	CHECK_NEAR(GraphClearedConstraint.LateralForce, -1200.0f, 0.05f);

	FTireModel EmptyCurveLateral = Baseline;
	EmptyCurveLateral.LateralFrictionCurve = &EmptyLateralCurve;
	const FTireConstraint EmptyCurveLateralConstraint = EmptyCurveLateral.ConstraintForces(0.0f, 0.1f, 0.0f, 1000.0f);
	const FTireConstraint LinearLateralConstraint = Baseline.ConstraintForces(0.0f, 0.1f, 0.0f, 1000.0f);
	CHECK(EmptyCurveLateralConstraint == LinearLateralConstraint);
	CHECK_NEAR(EmptyCurveLateralConstraint.LateralLimit, 1000.0f, 1e-3);
	CHECK_NEAR(EmptyCurveLateralConstraint.LateralForce, -10.0f, 1e-3);
}

static void TestDrivetrainPureExtensions()
{
	// ComputeClutchEngagementEffective
	CHECK_NEAR(ComputeClutchEngagementEffective(0.0f, 1.0f, 1.0f), 1.0f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(1.0f, 1.0f, 1.0f), 0.0f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(0.3f, 1.0f, 1.0f), 0.7f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(0.0f, 0.5f, 1.0f), 0.5f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(0.0f, 1.0f, 0.5f), 0.5f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(0.25f, 0.5f, 0.8f), 0.3f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(0.0f, 2.0f, 1.0f), 1.0f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(0.0f, 1.0f, 2.0f), 1.0f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(-0.5f, 1.0f, 1.0f), 1.0f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(1.5f, 1.0f, 1.0f), 0.0f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(0.0f, -1.0f, 1.0f), 0.0f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(0.0f, 1.0f, -1.0f), 0.0f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(0.0f, 1.0f, 0.0f), 0.0f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(std::nanf(""), 1.0f, 1.0f), 0.0f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(0.0f, std::nanf(""), 1.0f), 0.0f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(0.0f, 1.0f, std::nanf("")), 0.0f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(0.0f, 1.0f, std::numeric_limits<float>::infinity()), 0.0f, 1e-6);
	CHECK_NEAR(ComputeClutchEngagementEffective(std::numeric_limits<float>::infinity(), 1.0f, 1.0f), 0.0f, 1e-6);

	// EvaluateAutomaticShiftGate
	CHECK(EvaluateAutomaticShiftGate(true, 100.0f, 200.0f, false));
	CHECK(EvaluateAutomaticShiftGate(false, 5000.0f, 1000.0f, true));
	CHECK(EvaluateAutomaticShiftGate(false, 1000.0f, 1000.0f, true));
	CHECK(EvaluateAutomaticShiftGate(false, 1001.0f, 1000.0f, true));
	CHECK(!EvaluateAutomaticShiftGate(false, 999.0f, 1000.0f, true));
	CHECK(!EvaluateAutomaticShiftGate(true, 5000.0f, 1000.0f, true));
	CHECK(!EvaluateAutomaticShiftGate(true, std::nanf(""), std::nanf(""), true));
	CHECK(EvaluateAutomaticShiftGate(false, std::nanf(""), 1000.0f, true));
	CHECK(EvaluateAutomaticShiftGate(false, 1000.0f, std::nanf(""), true));
	CHECK(EvaluateAutomaticShiftGate(false, std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity(), true));
	CHECK(EvaluateAutomaticShiftGate(true, 1.0f, 2.0f, false));

	// EvaluateVehicleSleepGate / CanVehicleSleep
	FCirrovaSleepInput Sleep;
	CHECK(EvaluateVehicleSleepGate(Sleep));
	CHECK(CanVehicleSleep(Sleep));

	FCirrovaSleepInput Bad = Sleep;
	Bad.bAllowSleep = false;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	CHECK(!CanVehicleSleep(Bad));
	Bad = Sleep;
	Bad.bNeverSleep = true;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.bKeepAwake = true;
	CHECK(!EvaluateVehicleSleepGate(Bad));

	Bad = Sleep;
	Bad.Throttle = 0.01f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.Steering = -0.01f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.Brake = 0.1f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.Handbrake = 0.1f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.Clutch = 0.5f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.Boost = 0.3f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.Gear = 1;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.Gear = -1;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.bReverse = true;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.bShiftPulse = true;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.bShiftPending = true;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.bEngineInputPending = true;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.Throttle = std::nanf("");
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.Steering = std::numeric_limits<float>::infinity();
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.Throttle = 5.0e-7f;
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.Throttle = 2.0e-6f;
	CHECK(!EvaluateVehicleSleepGate(Bad));

	Bad = Sleep;
	Bad.PrimoverEnabled = true;
	Bad.EngineOmega = 50.0f;
	Bad.IdleOmega = 50.0f;
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.PrimoverEnabled = true;
	Bad.EngineOmega = -50.0f;
	Bad.IdleOmega = 50.0f;
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.PrimoverEnabled = true;
	Bad.EngineOmega = 55.0f;
	Bad.IdleOmega = 50.0f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.PrimoverEnabled = true;
	Bad.EngineOmega = 55.0f;
	Bad.IdleOmega = 50.0f;
	Bad.IdleOmegaToleranceRadPerSec = 5.0f;
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad.IdleOmegaToleranceRadPerSec = 4.9f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.PrimoverEnabled = true;
	Bad.EngineOmega = std::nanf("");
	Bad.IdleOmega = 0.0f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.PrimoverEnabled = true;
	Bad.EngineOmega = 0.0f;
	Bad.IdleOmega = std::numeric_limits<float>::infinity();
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.PrimoverEnabled = false;
	Bad.EngineOmega = std::nanf("");
	Bad.IdleOmega = std::numeric_limits<float>::infinity();
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.PrimoverEnabled = true;
	Bad.EngineOmega = 10.0f;
	Bad.IdleOmega = 10.0f;
	Bad.IdleOmegaToleranceRadPerSec = std::nanf("");
	CHECK(EvaluateVehicleSleepGate(Bad));

	Bad = Sleep;
	Bad.ShiftPhase = ECirrovaShiftPhase::Shifting;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.ShiftPhase = ECirrovaShiftPhase::ClutchRelease;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.ShiftPhase = ECirrovaShiftPhase::Latency;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.ShiftTimer = 0.001f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.ShiftTimer = 5.0e-5f;
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.ShiftTimer = -5.0e-5f;
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.ShiftTimer = std::nanf("");
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.ClutchReleaseTimer = 0.001f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.ClutchReleaseTimer = std::nanf("");
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.LatencyTimer = 0.001f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.LatencyTimer = std::numeric_limits<float>::infinity();
	CHECK(!EvaluateVehicleSleepGate(Bad));

	Bad = Sleep;
	Bad.bLeanAssistActive = true;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.bStabilityAssistActive = true;
	CHECK(!EvaluateVehicleSleepGate(Bad));

	Bad = Sleep;
	Bad.WheelOmegaMaxRad = 0.1f;
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = -0.1f;
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = 0.18f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = -0.18f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = 0.174532925f;
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = std::nanf("");
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = std::numeric_limits<float>::infinity();
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = 0.2f;
	Bad.WheelSleepThresholdRad = 0.5f;
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = 0.1f;
	Bad.WheelSleepThresholdRad = 0.05f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = 0.1f;
	Bad.WheelSleepThresholdRad = 0.0f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = 0.0f;
	Bad.WheelSleepThresholdRad = 0.0f;
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = 0.1f;
	Bad.WheelSleepThresholdRad = -1.0f;
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = 0.2f;
	Bad.WheelSleepThresholdRad = -1.0f;
	CHECK(!EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = 0.1f;
	Bad.WheelSleepThresholdRad = std::nanf("");
	CHECK(EvaluateVehicleSleepGate(Bad));
	Bad = Sleep;
	Bad.WheelOmegaMaxRad = 0.2f;
	Bad.WheelSleepThresholdRad = std::nanf("");
	CHECK(!EvaluateVehicleSleepGate(Bad));
	CHECK(CanVehicleSleep(Sleep));
}

static void TestTrackedPureModel()
{
	// 轮角速度与发动机角速度换算
	CHECK_NEAR(ComputeTrackWheelOmega(4.0f, 0.5f, 0.25f), 8.0f, 1e-5);
	CHECK_NEAR(ComputeTrackWheelOmega(-4.0f, 0.5f, 0.25f), -8.0f, 1e-5);
	CHECK_NEAR(ComputeTrackWheelOmega(2.0f, 0.3f, 0.3f), 2.0f, 1e-5);
	CHECK(ComputeTrackWheelOmega(1.0f, 0.0f, 0.3f) == 0.0f);
	CHECK(ComputeTrackWheelOmega(1.0f, 0.3f, 0.0f) == 0.0f);
	CHECK(ComputeTrackWheelOmega(1.0f, -0.3f, 0.3f) == 0.0f);
	CHECK(ComputeTrackWheelOmega(std::nanf(""), 0.3f, 0.3f) == 0.0f);
	CHECK(ComputeTrackWheelOmega(1.0f, std::numeric_limits<float>::infinity(), 0.3f) == 0.0f);
	CHECK(ComputeTrackWheelOmega(1.0f, 0.3f, std::nanf("")) == 0.0f);
	CHECK(ComputeTrackWheelOmega(
		std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), 1.0f) == 0.0f);

	CHECK_NEAR(ComputeTrackedEngineOmega(10.0f, 3.0f, 4.0f), 120.0f, 1e-5);
	CHECK_NEAR(ComputeTrackedEngineOmega(10.0f, -3.0f, 4.0f), -120.0f, 1e-5);
	CHECK_NEAR(ComputeTrackedEngineOmega(0.0f, 3.0f, 4.0f), 0.0f, 1e-6);
	CHECK(ComputeTrackedEngineOmega(std::nanf(""), 3.0f, 4.0f) == 0.0f);
	CHECK(ComputeTrackedEngineOmega(1.0f, std::numeric_limits<float>::infinity(), 4.0f) == 0.0f);
	CHECK(ComputeTrackedEngineOmega(1.0f, 3.0f, std::nanf("")) == 0.0f);
	CHECK(ComputeTrackedEngineOmega(
		std::numeric_limits<float>::max(), 2.0f, 2.0f) == 0.0f);

	// 扭矩倍率与履带驱动扭矩
	CHECK_NEAR(ComputeTrackEquivalentTorqueScale(2.0f, 3.0f, 0.5f), 3.0f, 1e-5);
	CHECK_NEAR(ComputeTrackEquivalentTorqueScale(2.0f, 3.0f, -0.5f), -3.0f, 1e-5);
	CHECK_NEAR(ComputeTrackTorqueScale(2.0f, 3.0f, 0.5f), 3.0f, 1e-5);
	CHECK_NEAR(ComputeTrackTorqueScale(2.0f, 3.0f, -0.5f), -3.0f, 1e-5);
	CHECK(ComputeTrackEquivalentTorqueScale(std::nanf(""), 3.0f, 0.5f) == 0.0f);
	CHECK(ComputeTrackEquivalentTorqueScale(2.0f, std::numeric_limits<float>::infinity(), 0.5f) == 0.0f);
	CHECK(ComputeTrackTorqueScale(2.0f, 3.0f, std::nanf("")) == 0.0f);
	CHECK(ComputeTrackEquivalentTorqueScale(
		std::numeric_limits<float>::max(), 2.0f, 2.0f) == 0.0f);

	CHECK_NEAR(ComputeTrackTorque(100.0f, 4.0f, 0.5f), 200.0f, 1e-4);
	CHECK_NEAR(ComputeTrackTorque(100.0f, 4.0f, -0.5f), -200.0f, 1e-4);
	CHECK_NEAR(ComputeTrackTorque(0.0f, 4.0f, 0.5f), 0.0f, 1e-6);
	CHECK(ComputeTrackTorque(std::nanf(""), 4.0f, 0.5f) == 0.0f);
	CHECK(ComputeTrackTorque(100.0f, std::numeric_limits<float>::infinity(), 0.5f) == 0.0f);
	CHECK(ComputeTrackTorque(
		std::numeric_limits<float>::max(), 2.0f, 2.0f) == 0.0f);

	// 可达最大履带角速度
	CHECK_NEAR(ComputeTrackMaxOmega(100.0f, 2.0f, 3.0f, 0.5f), 100.0f / 3.0f, 1e-4);
	CHECK_NEAR(ComputeTrackMaxOmega(100.0f, 2.0f, 3.0f, -0.5f), -100.0f / 3.0f, 1e-4);
	CHECK_NEAR(ComputeTrackMaxOmega(-100.0f, 2.0f, 3.0f, 0.5f), -100.0f / 3.0f, 1e-4);
	CHECK_NEAR(ComputeTrackMaxOmega(0.0f, 2.0f, 3.0f, 0.5f), 0.0f, 1e-6);
	CHECK(ComputeTrackMaxOmega(100.0f, 0.0f, 3.0f, 0.5f) == 0.0f);
	CHECK(ComputeTrackMaxOmega(100.0f, 1.0e-13f, 1.0f, 1.0f) == 0.0f);
	CHECK(ComputeTrackMaxOmega(100.0f, 1.0e-12f, 1.0f, 1.0f) == 0.0f);
	CHECK(ComputeTrackMaxOmega(std::nanf(""), 2.0f, 3.0f, 0.5f) == 0.0f);
	CHECK(ComputeTrackMaxOmega(100.0f, 2.0f, 3.0f, std::nanf("")) == 0.0f);
	CHECK(ComputeTrackMaxOmega(
		std::numeric_limits<float>::max(), 1.0f, 1.0f, 1.0e-11f) == 0.0f);

	// 最大轮速门控与 1.001 余量
	CHECK(PassesTrackMaxOmegaGate(-1.0f, 2.0f));
	CHECK(PassesTrackMaxOmegaGate(1.0f, -2.0f));
	CHECK(PassesTrackMaxOmegaGate(0.0f, 1.0f));
	CHECK(!PassesTrackMaxOmegaGate(0.0f, 0.0f));
	CHECK(PassesTrackMaxOmegaGate(99.9f, 100.0f));
	CHECK(PassesTrackMaxOmegaGate(100.0f, 100.0f));
	CHECK(PassesTrackMaxOmegaGate(100.05f, 100.0f));
	CHECK(!PassesTrackMaxOmegaGate(100.2f, 100.0f));
	CHECK(PassesTrackMaxOmegaGate(-100.05f, 100.0f));
	CHECK(PassesTrackMaxOmegaGate(-100.2f, 100.0f));
	CHECK(PassesTrackMaxOmegaGate(1.0e20f, -1.0f));
	CHECK(!PassesTrackMaxOmegaGate(std::nanf(""), 1.0f));
	CHECK(!PassesTrackMaxOmegaGate(1.0f, std::nanf("")));
	CHECK(!PassesTrackMaxOmegaGate(std::numeric_limits<float>::infinity(), 1.0f));
	CHECK(!PassesTrackMaxOmegaGate(1.0f, std::numeric_limits<float>::infinity()));
	CHECK(PassesTorqueMaxOmegaGate(99.9f, 100.0f) == PassesTrackMaxOmegaGate(99.9f, 100.0f));
	CHECK(PassesTorqueMaxOmegaGate(100.2f, 100.0f) == PassesTrackMaxOmegaGate(100.2f, 100.0f));

	// 默认履带比映射
	float Left = 99.0f;
	float Right = 99.0f;
	ComputeDefaultTrackRatios(0.0f, 0.0f, 0.0f, 0.0f, false, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(0.25f, 0.0f, 0.0f, 0.0f, false, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.75f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(-0.25f, 0.0f, 0.0f, 0.0f, false, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 1.0f, 1e-6);
	CHECK_NEAR(Right, 0.75f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 0.0f, 0.0f, 0.0f, false, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(-1.0f, 0.0f, 0.0f, 0.0f, false, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 1.0f, 1e-6);
	CHECK_NEAR(Right, 0.0f, 1e-6);
	ComputeDefaultTrackRatios(2.0f, 0.0f, 0.0f, 0.0f, false, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(-2.0f, 0.0f, 0.0f, 0.0f, false, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 1.0f, 1e-6);
	CHECK_NEAR(Right, 0.0f, 1e-6);
	ComputeDefaultTrackRatios(std::nanf(""), 0.0f, 0.0f, 0.0f, false, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(std::numeric_limits<float>::infinity(), 0.0f, 0.0f, 0.0f, false, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);

	// 原地转向门控
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 0.5f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, -1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(-1.0f, 1.0f, 0.0f, -0.5f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 1.0f, 1e-6);
	CHECK_NEAR(Right, -1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 1.0f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 0.999f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, -1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 0.0f, 0.0f, 0.0f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 0.00005f, 0.0f, 0.0f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, -0.5f, 0.0f, 0.0f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, -1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.001f, 0.0f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.00005f, 0.0f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, -1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(0.998f, 1.0f, 0.0f, 0.0f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.002f, 1e-5);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(0.999f, 1.0f, 0.0f, 0.0f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, -1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(-0.999f, 1.0f, 0.0f, 0.0f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 1.0f, 1e-6);
	CHECK_NEAR(Right, -1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 0.0f, false, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 0.0f, true, 1.0f, -0.5f, Left, Right);
	CHECK_NEAR(Left, -0.5f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 0.0f, true, 1.0f, 0.5f, Left, Right);
	CHECK_NEAR(Left, 0.5f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 0.0f, true, 1.0f, 2.0f, Left, Right);
	CHECK_NEAR(Left, 1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 0.0f, true, 1.0f, -2.0f, Left, Right);
	CHECK_NEAR(Left, -1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 0.0f, true, 1.0f, std::nanf(""), Left, Right);
	CHECK_NEAR(Left, -1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(-1.0f, 1.0f, 0.0f, 0.0f, true, 1.0f, std::nanf(""), Left, Right);
	CHECK_NEAR(Left, 1.0f, 1e-6);
	CHECK_NEAR(Right, -1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 0.5f, true, std::nanf(""), -1.0f, Left, Right);
	CHECK_NEAR(Left, -1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 1.5f, true, std::nanf(""), -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 0.5f, true, -1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, -1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 0.0f, true, 0.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 0.0f, true, std::numeric_limits<float>::infinity(), -1.0f, Left, Right);
	CHECK_NEAR(Left, -1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, 1.5f, true, std::numeric_limits<float>::infinity(), -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, std::nanf(""), 0.0f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, -1.0f, 0.0f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, -1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 2.0f, 0.0f, true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, 0.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
	ComputeDefaultTrackRatios(1.0f, 1.0f, 0.0f, std::nanf(""), true, 1.0f, -1.0f, Left, Right);
	CHECK_NEAR(Left, -1.0f, 1e-6);
	CHECK_NEAR(Right, 1.0f, 1e-6);
}

static void TestMotorcyclePureModel()
{
	const float PiF = 3.14159265358979323846f;
	const float HalfPiF = PiF * 0.5f;
	const float DegToRadF = PiF / 180.0f;

	const auto ValidSettings = [](const FCirrovaLeanAssistSettings& Settings)
	{
		std::string Error = "stale";
		return Settings.Validate(&Error) && Error.empty();
	};
	const auto InvalidSettings = [](const FCirrovaLeanAssistSettings& Settings)
	{
		std::string Error = "stale";
		return !Settings.Validate(&Error) && !Error.empty();
	};

	// 设置默认值与校验
	FCirrovaLeanAssistSettings Defaults;
	CHECK(!Defaults.bEnabled);
	CHECK(Defaults.bEnableLeanController);
	CHECK_NEAR(Defaults.MaxLeanAngleDeg, 45.0f, 1e-6);
	CHECK_NEAR(Defaults.LeanSpringConstant, 5000.0f, 1e-6);
	CHECK_NEAR(Defaults.LeanSpringDamping, 1000.0f, 1e-6);
	CHECK_NEAR(Defaults.LeanSpringIntegrationCoefficient, 0.0f, 1e-6);
	CHECK_NEAR(Defaults.LeanSpringIntegrationCoefficientDecay, 4.0f, 1e-6);
	CHECK_NEAR(Defaults.LeanSmoothingFactor, 0.8f, 1e-6);
	CHECK_NEAR(Defaults.LeanSmoothingTimeConstant, 0.0f, 1e-6);
	CHECK_NEAR(Defaults.LeanSteeringLimitSafety, 1.0f, 1e-6);
	CHECK_NEAR(Defaults.MaxLeanAssistTorqueNm, 0.0f, 1e-6);
	CHECK_NEAR(Defaults.LeanWheelBaseOverrideCm, 0.0f, 1e-6);
	CHECK(ValidSettings(Defaults));

	FCirrovaLeanAssistSettings Bad = Defaults;
	Bad.MaxLeanAngleDeg = 0.0f;
	CHECK(InvalidSettings(Bad));
	Bad = Defaults;
	Bad.MaxLeanAngleDeg = -1.0f;
	CHECK(InvalidSettings(Bad));
	Bad = Defaults;
	Bad.MaxLeanAngleDeg = 90.0f;
	CHECK(InvalidSettings(Bad));
	Bad = Defaults;
	Bad.MaxLeanAngleDeg = std::nanf("");
	CHECK(InvalidSettings(Bad));
	Bad = Defaults;
	Bad.MaxLeanAngleDeg = std::numeric_limits<float>::infinity();
	CHECK(InvalidSettings(Bad));
	Bad = Defaults;
	Bad.MaxLeanAngleDeg = 89.0f;
	CHECK(ValidSettings(Bad));

	Bad = Defaults;
	Bad.LeanSpringConstant = -1.0f;
	CHECK(InvalidSettings(Bad));
	Bad.LeanSpringConstant = std::nanf("");
	CHECK(InvalidSettings(Bad));
	Bad.LeanSpringConstant = std::numeric_limits<float>::infinity();
	CHECK(InvalidSettings(Bad));
	Bad = Defaults;
	Bad.LeanSpringDamping = -1.0f;
	CHECK(InvalidSettings(Bad));
	Bad.LeanSpringDamping = std::nanf("");
	CHECK(InvalidSettings(Bad));
	Bad.LeanSpringDamping = std::numeric_limits<float>::infinity();
	CHECK(InvalidSettings(Bad));
	Bad = Defaults;
	Bad.LeanSpringIntegrationCoefficient = -1.0f;
	CHECK(InvalidSettings(Bad));
	Bad.LeanSpringIntegrationCoefficient = std::nanf("");
	CHECK(InvalidSettings(Bad));
	Bad.LeanSpringIntegrationCoefficient = std::numeric_limits<float>::infinity();
	CHECK(InvalidSettings(Bad));
	Bad = Defaults;
	Bad.LeanSpringIntegrationCoefficientDecay = -1.0f;
	CHECK(InvalidSettings(Bad));
	Bad.LeanSpringIntegrationCoefficientDecay = std::nanf("");
	CHECK(InvalidSettings(Bad));
	Bad.LeanSpringIntegrationCoefficientDecay = std::numeric_limits<float>::infinity();
	CHECK(InvalidSettings(Bad));

	Bad = Defaults;
	Bad.LeanSmoothingFactor = -0.1f;
	CHECK(InvalidSettings(Bad));
	Bad.LeanSmoothingFactor = 1.1f;
	CHECK(InvalidSettings(Bad));
	Bad.LeanSmoothingFactor = std::nanf("");
	CHECK(InvalidSettings(Bad));
	Bad.LeanSmoothingFactor = std::numeric_limits<float>::infinity();
	CHECK(InvalidSettings(Bad));
	Bad.LeanSmoothingFactor = 0.0f;
	CHECK(ValidSettings(Bad));
	Bad.LeanSmoothingFactor = 1.0f;
	CHECK(ValidSettings(Bad));
	Bad = Defaults;
	Bad.LeanSmoothingTimeConstant = -1.0f;
	CHECK(InvalidSettings(Bad));
	Bad.LeanSmoothingTimeConstant = std::nanf("");
	CHECK(InvalidSettings(Bad));
	Bad.LeanSmoothingTimeConstant = std::numeric_limits<float>::infinity();
	CHECK(InvalidSettings(Bad));
	Bad.LeanSmoothingTimeConstant = 0.0f;
	CHECK(ValidSettings(Bad));

	Bad = Defaults;
	Bad.LeanSteeringLimitSafety = 0.0f;
	CHECK(InvalidSettings(Bad));
	Bad.LeanSteeringLimitSafety = -1.0f;
	CHECK(InvalidSettings(Bad));
	Bad.LeanSteeringLimitSafety = 1.1f;
	CHECK(InvalidSettings(Bad));
	Bad.LeanSteeringLimitSafety = std::nanf("");
	CHECK(InvalidSettings(Bad));
	Bad.LeanSteeringLimitSafety = std::numeric_limits<float>::infinity();
	CHECK(InvalidSettings(Bad));
	Bad.LeanSteeringLimitSafety = 0.001f;
	CHECK(ValidSettings(Bad));
	Bad = Defaults;
	Bad.MaxLeanAssistTorqueNm = -1.0f;
	CHECK(InvalidSettings(Bad));
	Bad.MaxLeanAssistTorqueNm = std::nanf("");
	CHECK(InvalidSettings(Bad));
	Bad.MaxLeanAssistTorqueNm = std::numeric_limits<float>::infinity();
	CHECK(InvalidSettings(Bad));
	Bad = Defaults;
	Bad.LeanWheelBaseOverrideCm = -1.0f;
	CHECK(InvalidSettings(Bad));
	Bad.LeanWheelBaseOverrideCm = std::nanf("");
	CHECK(InvalidSettings(Bad));
	Bad.LeanWheelBaseOverrideCm = std::numeric_limits<float>::infinity();
	CHECK(InvalidSettings(Bad));
	Bad = Defaults;
	Bad.bEnabled = false;
	Bad.MaxLeanAngleDeg = 0.0f;
	CHECK(InvalidSettings(Bad));

	// 平滑因子
	FCirrovaLeanAssistSettings Smooth;
	Smooth.LeanSmoothingFactor = 0.8f;
	CHECK_NEAR(ComputeLeanSmoothingFactor(Smooth, 0.01f), 0.8f, 1e-6);
	CHECK_NEAR(ComputeLeanSmoothingFactor(Smooth, std::nanf("")), 0.8f, 1e-6);
	Smooth.LeanSmoothingFactor = -1.0f;
	CHECK_NEAR(ComputeLeanSmoothingFactor(Smooth, 0.01f), 0.0f, 1e-6);
	Smooth.LeanSmoothingFactor = 2.0f;
	CHECK_NEAR(ComputeLeanSmoothingFactor(Smooth, 0.01f), 1.0f, 1e-6);
	Smooth.LeanSmoothingFactor = std::nanf("");
	CHECK_NEAR(ComputeLeanSmoothingFactor(Smooth, 0.01f), 1.0f, 1e-6);
	Smooth.LeanSmoothingFactor = 0.25f;
	Smooth.LeanSmoothingTimeConstant = 1.0f;
	CHECK_NEAR(ComputeLeanSmoothingFactor(Smooth, 0.1f), static_cast<float>(std::exp(-0.1)), 1e-5);
	CHECK_NEAR(ComputeLeanSmoothingFactor(Smooth, 0.0f), 1.0f, 1e-6);
	CHECK_NEAR(ComputeLeanSmoothingFactor(Smooth, -1.0f), 1.0f, 1e-6);
	CHECK_NEAR(ComputeLeanSmoothingFactor(Smooth, std::nanf("")), 1.0f, 1e-6);
	CHECK_NEAR(ComputeLeanSmoothingFactor(Smooth, std::numeric_limits<float>::infinity()), 1.0f, 1e-6);
	Smooth.LeanSmoothingTimeConstant = 1.0e-30f;
	CHECK_NEAR(ComputeLeanSmoothingFactor(Smooth, 1.0f), 0.0f, 1e-6);
	Smooth.LeanSmoothingTimeConstant = std::nanf("");
	CHECK_NEAR(ComputeLeanSmoothingFactor(Smooth, 0.1f), 0.25f, 1e-6);
	Smooth.LeanSmoothingTimeConstant = std::numeric_limits<float>::infinity();
	CHECK_NEAR(ComputeLeanSmoothingFactor(Smooth, 0.1f), 0.25f, 1e-6);

	// 世界 Up 派生
	float Out[3] = {99.0f, 99.0f, 99.0f};
	const float PrevZ[3] = {0.0f, 0.0f, 1.0f};
	const float Down[3] = {0.0f, 0.0f, -9.81f};
	ComputeWorldUpFromGravity(Down, PrevZ, Out);
	CHECK_NEAR(Out[0], 0.0f, 1e-6);
	CHECK_NEAR(Out[1], 0.0f, 1e-6);
	CHECK_NEAR(Out[2], 1.0f, 1e-6);
	const float GravityX[3] = {1.0f, 0.0f, 0.0f};
	ComputeWorldUpFromGravity(GravityX, PrevZ, Out);
	CHECK_NEAR(Out[0], -1.0f, 1e-6);
	CHECK_NEAR(Out[1], 0.0f, 1e-6);
	CHECK_NEAR(Out[2], 0.0f, 1e-6);
	const float Gravity345[3] = {3.0f, 4.0f, 0.0f};
	ComputeWorldUpFromGravity(Gravity345, PrevZ, Out);
	CHECK_NEAR(Out[0], -0.6f, 1e-6);
	CHECK_NEAR(Out[1], -0.8f, 1e-6);
	CHECK_NEAR(Out[2], 0.0f, 1e-6);
	const float Zero[3] = {0.0f, 0.0f, 0.0f};
	const float PrevY[3] = {0.0f, 1.0f, 0.0f};
	ComputeWorldUpFromGravity(Zero, PrevY, Out);
	CHECK_NEAR(Out[0], 0.0f, 1e-6);
	CHECK_NEAR(Out[1], 1.0f, 1e-6);
	CHECK_NEAR(Out[2], 0.0f, 1e-6);
	const float TinyGravity[3] = {0.0f, 0.0f, -1.0e-5f};
	ComputeWorldUpFromGravity(TinyGravity, PrevY, Out);
	CHECK_NEAR(Out[1], 1.0f, 1e-6);
	const float NanGravity[3] = {std::nanf(""), 0.0f, -9.81f};
	ComputeWorldUpFromGravity(NanGravity, PrevY, Out);
	CHECK_NEAR(Out[1], 1.0f, 1e-6);
	ComputeWorldUpFromGravity(Zero, Zero, Out);
	CHECK_NEAR(Out[0], 0.0f, 1e-6);
	CHECK_NEAR(Out[1], 0.0f, 1e-6);
	CHECK_NEAR(Out[2], 1.0f, 1e-6);
	const float NanPrev[3] = {std::nanf(""), 0.0f, 0.0f};
	ComputeWorldUpFromGravity(NanGravity, NanPrev, Out);
	CHECK_NEAR(Out[2], 1.0f, 1e-6);
	const float PrevNonUnit[3] = {0.0f, 2.0f, 0.0f};
	ComputeWorldUpFromGravity(Zero, PrevNonUnit, Out);
	CHECK_NEAR(Out[0], 0.0f, 1e-6);
	CHECK_NEAR(Out[1], 1.0f, 1e-6);
	CHECK_NEAR(Out[2], 0.0f, 1e-6);
	ComputeWorldUpFromGravity(GravityX, nullptr, Out);
	CHECK_NEAR(Out[0], -1.0f, 1e-6);
	ComputeWorldUpFromGravity(nullptr, PrevY, Out);
	CHECK_NEAR(Out[1], 1.0f, 1e-6);
	ComputeWorldUpFromGravity(nullptr, nullptr, Out);
	CHECK_NEAR(Out[2], 1.0f, 1e-6);
	float Alias[3] = {0.0f, 0.0f, 1.0f};
	const float GravityY[3] = {0.0f, 1.0f, 0.0f};
	ComputeWorldUpFromGravity(GravityY, Alias, Alias);
	CHECK_NEAR(Alias[0], 0.0f, 1e-6);
	CHECK_NEAR(Alias[1], -1.0f, 1e-6);
	CHECK_NEAR(Alias[2], 0.0f, 1e-6);
	ComputeWorldUpFromGravity(Zero, Alias, Alias);
	CHECK_NEAR(Alias[1], -1.0f, 1e-6);
	ComputeWorldUpFromGravity(Down, PrevZ, nullptr);

	// 目标倾角：世界 Up 回退、Raw 合成、平滑、前进向去除与最大倾角钳制
	float World[3] = {0.0f, 0.0f, 1.0f};
	float Forward[3] = {1.0f, 0.0f, 0.0f};
	float PrevTarget[3] = {0.0f, 0.0f, 1.0f};
	const std::vector<FCirrovaLeanWheelSample> NoWheels;
	FCirrovaLeanAssistSettings LeanSettings;
	LeanSettings.LeanSmoothingFactor = 0.0f;
	LeanSettings.MaxLeanAngleDeg = 45.0f;
	float TargetOut[3] = {9.0f, 9.0f, 9.0f};
	ComputeLeanTarget(LeanSettings, World, Forward, NoWheels, PrevTarget, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[0], 0.0f, 1e-5);
	CHECK_NEAR(TargetOut[1], 0.0f, 1e-5);
	CHECK_NEAR(TargetOut[2], 1.0f, 1e-5);

	const auto Sample = [](const bool bInContact, const float Susp, const float Lat)
	{
		FCirrovaLeanWheelSample WheelSample;
		WheelSample.bInContact = bInContact;
		WheelSample.ContactNormal[0] = 0.0f;
		WheelSample.ContactNormal[1] = 0.0f;
		WheelSample.ContactNormal[2] = 1.0f;
		WheelSample.ContactLateral[0] = 0.0f;
		WheelSample.ContactLateral[1] = 1.0f;
		WheelSample.ContactLateral[2] = 0.0f;
		WheelSample.SuspensionImpulseNs = Susp;
		WheelSample.LateralImpulseNs = Lat;
		return WheelSample;
	};

	// 仅侧向冲量：超出 45° 时钳制
	const std::vector<FCirrovaLeanWheelSample> LateralWheels = {Sample(true, 0.0f, 100.0f)};
	ComputeLeanTarget(LeanSettings, World, Forward, LateralWheels, PrevTarget, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[0], 0.0f, 1e-5);
	CHECK_NEAR(TargetOut[1], static_cast<float>(std::sqrt(0.5)), 1e-4);
	CHECK_NEAR(TargetOut[2], static_cast<float>(std::sqrt(0.5)), 1e-4);

	// 不同最大倾角
	LeanSettings.MaxLeanAngleDeg = 30.0f;
	ComputeLeanTarget(LeanSettings, World, Forward, LateralWheels, PrevTarget, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[1], 0.5f, 1e-4);
	CHECK_NEAR(TargetOut[2], static_cast<float>(std::cos(30.0 * PiF / 180.0f)), 1e-4);
	LeanSettings.MaxLeanAngleDeg = 0.0f;
	ComputeLeanTarget(LeanSettings, World, Forward, LateralWheels, PrevTarget, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[1], 0.0f, 1e-5);
	CHECK_NEAR(TargetOut[2], 1.0f, 1e-5);
	LeanSettings.MaxLeanAngleDeg = std::nanf("");
	ComputeLeanTarget(LeanSettings, World, Forward, LateralWheels, PrevTarget, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[1], static_cast<float>(std::sqrt(0.5)), 1e-4);
	CHECK_NEAR(TargetOut[2], static_cast<float>(std::sqrt(0.5)), 1e-4);
	LeanSettings.MaxLeanAngleDeg = 89.0f;
	ComputeLeanTarget(LeanSettings, World, Forward, LateralWheels, PrevTarget, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[1], static_cast<float>(std::sin(89.0 * PiF / 180.0f)), 1e-4);
	CHECK_NEAR(TargetOut[2], static_cast<float>(std::cos(89.0 * PiF / 180.0f)), 1e-4);
	LeanSettings.MaxLeanAngleDeg = -10.0f;
	ComputeLeanTarget(LeanSettings, World, Forward, LateralWheels, PrevTarget, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[1], 0.0f, 1e-5);
	CHECK_NEAR(TargetOut[2], 1.0f, 1e-5);

	// 限幅内不钳制
	LeanSettings.MaxLeanAngleDeg = 45.0f;
	const std::vector<FCirrovaLeanWheelSample> TiltedWheels = {Sample(true, 1.0f, 0.5f)};
	ComputeLeanTarget(LeanSettings, World, Forward, TiltedWheels, PrevTarget, 0.01f, TargetOut);
	const float TiltedNorm = static_cast<float>(std::sqrt(1.25));
	CHECK_NEAR(TargetOut[1], 0.5f / TiltedNorm, 1e-4);
	CHECK_NEAR(TargetOut[2], 1.0f / TiltedNorm, 1e-4);

	// 平滑因子与时间常数
	LeanSettings.LeanSmoothingFactor = 0.8f;
	ComputeLeanTarget(LeanSettings, World, Forward, LateralWheels, PrevTarget, 0.01f, TargetOut);
	const float SmoothNorm = static_cast<float>(std::sqrt(0.68));
	CHECK_NEAR(TargetOut[1], 0.2f / SmoothNorm, 1e-4);
	CHECK_NEAR(TargetOut[2], 0.8f / SmoothNorm, 1e-4);
	LeanSettings.LeanSmoothingFactor = 1.0f;
	ComputeLeanTarget(LeanSettings, World, Forward, LateralWheels, PrevTarget, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[1], 0.0f, 1e-5);
	CHECK_NEAR(TargetOut[2], 1.0f, 1e-5);
	LeanSettings.LeanSmoothingFactor = 0.0f;
	LeanSettings.LeanSmoothingTimeConstant = 1.0f;
	ComputeLeanTarget(LeanSettings, World, Forward, LateralWheels, PrevTarget, 0.1f, TargetOut);
	const double TimeS = std::exp(-0.1);
	const double TimeNorm = std::sqrt(TimeS * TimeS + (1.0 - TimeS) * (1.0 - TimeS));
	CHECK_NEAR(TargetOut[1], (1.0 - TimeS) / TimeNorm, 1e-4);
	CHECK_NEAR(TargetOut[2], TimeS / TimeNorm, 1e-4);
	ComputeLeanTarget(LeanSettings, World, Forward, LateralWheels, PrevTarget, 0.0f, TargetOut);
	CHECK_NEAR(TargetOut[1], 0.0f, 1e-5);
	CHECK_NEAR(TargetOut[2], 1.0f, 1e-5);
	LeanSettings.LeanSmoothingTimeConstant = 0.0f;

	// 非接触/非有限冲量忽略与 Raw=0 回退
	const std::vector<FCirrovaLeanWheelSample> IgnoredWheels = {
		Sample(false, 0.0f, 1000.0f),
		Sample(true, std::nanf(""), std::numeric_limits<float>::infinity())};
	ComputeLeanTarget(LeanSettings, World, Forward, IgnoredWheels, PrevTarget, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[0], 0.0f, 1e-5);
	CHECK_NEAR(TargetOut[1], 0.0f, 1e-5);
	CHECK_NEAR(TargetOut[2], 1.0f, 1e-5);

	// Raw 沿前进方向时去除后回退世界 Up
	FCirrovaLeanWheelSample ForwardWheel = Sample(true, 5.0f, 0.0f);
	ForwardWheel.ContactNormal[0] = 1.0f;
	ForwardWheel.ContactNormal[1] = 0.0f;
	ForwardWheel.ContactNormal[2] = 0.0f;
	const std::vector<FCirrovaLeanWheelSample> ForwardWheels = {ForwardWheel};
	ComputeLeanTarget(LeanSettings, World, Forward, ForwardWheels, PrevTarget, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[2], 1.0f, 1e-5);

	// 前进分量被投影去除
	FCirrovaLeanWheelSample NormalWheel = Sample(true, 1.0f, 0.0f);
	const std::vector<FCirrovaLeanWheelSample> ProjectedWheels = {ForwardWheel, NormalWheel};
	ComputeLeanTarget(LeanSettings, World, Forward, ProjectedWheels, PrevTarget, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[0], 0.0f, 1e-5);
	CHECK_NEAR(TargetOut[1], 0.0f, 1e-5);
	CHECK_NEAR(TargetOut[2], 1.0f, 1e-5);

	// 无效 World/Forward/Prev 回退
	float ZeroWorld[3] = {0.0f, 0.0f, 0.0f};
	float ZeroForward[3] = {0.0f, 0.0f, 0.0f};
	float NanPrevTarget[3] = {std::nanf(""), 0.0f, 0.0f};
	ComputeLeanTarget(LeanSettings, ZeroWorld, ZeroForward, NoWheels, NanPrevTarget, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[2], 1.0f, 1e-5);
	ComputeLeanTarget(LeanSettings, World, Forward, NoWheels, nullptr, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[2], 1.0f, 1e-5);
	LeanSettings.LeanSmoothingFactor = 0.5f;
	ComputeLeanTarget(LeanSettings, World, Forward, LateralWheels, nullptr, 0.01f, TargetOut);
	CHECK_NEAR(TargetOut[1], static_cast<float>(std::sqrt(0.5)), 1e-4);
	CHECK_NEAR(TargetOut[2], static_cast<float>(std::sqrt(0.5)), 1e-4);
	LeanSettings.LeanSmoothingFactor = 0.0f;

	// 目标积分更新与不加积分路径
	float VehicleUpTilt[3] = {0.0f, std::sin(0.2f), std::cos(0.2f)};
	float Integral = 1.0f;
	ComputeLeanTarget(LeanSettings, World, Forward, NoWheels, PrevTarget, 0.5f, TargetOut, Integral, true, VehicleUpTilt, true);
	CHECK_NEAR(Integral, 1.1f, 1e-4);
	Integral = 1.0f;
	ComputeLeanTarget(LeanSettings, World, Forward, NoWheels, PrevTarget, 0.5f, TargetOut, Integral, true, VehicleUpTilt, false);
	CHECK_NEAR(Integral, 1.1f * static_cast<float>(std::exp(-2.0)), 1e-4);
	Integral = 1.0f;
	ComputeLeanTarget(LeanSettings, World, Forward, NoWheels, PrevTarget, 0.0f, TargetOut, Integral, true, VehicleUpTilt, true);
	CHECK_NEAR(Integral, 1.0f, 1e-5);
	Integral = 2.0f;
	ComputeLeanTarget(LeanSettings, World, Forward, NoWheels, PrevTarget, 0.5f, TargetOut, Integral, false, VehicleUpTilt, true);
	CHECK_NEAR(Integral, 2.0f, 1e-5);
	Integral = std::nanf("");
	ComputeLeanTarget(LeanSettings, World, Forward, NoWheels, PrevTarget, 0.5f, TargetOut, Integral, false, VehicleUpTilt, true);
	CHECK_NEAR(Integral, 0.0f, 1e-5);
	Integral = 2.0f;
	ComputeLeanTarget(LeanSettings, World, Forward, NoWheels, PrevTarget, 0.5f, TargetOut, Integral, true, nullptr, true);
	CHECK_NEAR(Integral, 2.0f, 1e-5);
	Integral = std::nanf("");
	ComputeLeanTarget(LeanSettings, World, Forward, NoWheels, PrevTarget, 0.5f, TargetOut, Integral, true, ZeroWorld, true);
	CHECK_NEAR(Integral, 0.0f, 1e-5);
	FCirrovaLeanAssistSettings DisabledController = LeanSettings;
	DisabledController.bEnableLeanController = false;
	Integral = 2.0f;
	ComputeLeanTarget(DisabledController, World, Forward, NoWheels, PrevTarget, 0.5f, TargetOut, Integral, true, VehicleUpTilt, true);
	CHECK_NEAR(Integral, 2.0f, 1e-5);
	ComputeLeanTarget(LeanSettings, World, Forward, NoWheels, PrevTarget, 0.5f, nullptr);

	// 带符号倾角误差
	const float WorldUp[3] = {0.0f, 0.0f, 1.0f};
	const float ForwardAxis[3] = {1.0f, 0.0f, 0.0f};
	CHECK_NEAR(ComputeLeanAngleErrorRad(WorldUp, ForwardAxis, WorldUp), 0.0f, 1e-6);
	const float TiltPos[3] = {0.0f, std::sin(0.2f), std::cos(0.2f)};
	const float TiltNeg[3] = {0.0f, -std::sin(0.2f), std::cos(0.2f)};
	CHECK_NEAR(ComputeLeanAngleErrorRad(TiltPos, ForwardAxis, WorldUp), 0.2f, 1e-4);
	CHECK_NEAR(ComputeLeanAngleErrorRad(TiltNeg, ForwardAxis, WorldUp), -0.2f, 1e-4);
	const float TargetTilt[3] = {0.0f, std::sin(0.3f), std::cos(0.3f)};
	CHECK_NEAR(ComputeLeanAngleErrorRad(WorldUp, ForwardAxis, TargetTilt), -0.3f, 1e-4);
	const float ErrorZero[3] = {0.0f, 0.0f, 0.0f};
	CHECK_NEAR(ComputeLeanAngleErrorRad(ErrorZero, ForwardAxis, WorldUp), 0.0f, 1e-6);
	CHECK_NEAR(ComputeLeanAngleErrorRad(WorldUp, ForwardAxis, ErrorZero), 0.0f, 1e-6);
	CHECK_NEAR(ComputeLeanAngleErrorRad(WorldUp, ErrorZero, WorldUp), 0.0f, 1e-6);
	CHECK_NEAR(ComputeLeanAngleErrorRad(nullptr, ForwardAxis, WorldUp), 0.0f, 1e-6);
	const float NanVector[3] = {std::nanf(""), 0.0f, 1.0f};
	CHECK_NEAR(ComputeLeanAngleErrorRad(NanVector, ForwardAxis, WorldUp), 0.0f, 1e-6);
	const float Opposite[3] = {0.0f, 0.0f, -1.0f};
	CHECK_NEAR(std::fabs(ComputeLeanAngleErrorRad(Opposite, ForwardAxis, WorldUp)), PiF, 1e-4);
	const float AlongForward[3] = {1.0f, 0.0f, 0.0f};
	CHECK_NEAR(ComputeLeanAngleErrorRad(AlongForward, ForwardAxis, WorldUp), 0.0f, 1e-6);

	// 积分更新与衰减
	float Integ = 2.0f;
	UpdateLeanIntegralRadS(LeanSettings, 0.5f, 0.2f, true, Integ);
	CHECK_NEAR(Integ, 2.1f, 1e-5);
	Integ = 2.0f;
	UpdateLeanIntegralRadS(LeanSettings, 1.0f, 0.25f, false, Integ);
	CHECK_NEAR(Integ, 2.25f * static_cast<float>(std::exp(-1.0)), 1e-5);
	Integ = 2.0f;
	UpdateLeanIntegralRadS(LeanSettings, std::nanf(""), 0.2f, true, Integ);
	CHECK_NEAR(Integ, 2.0f, 1e-5);
	Integ = 2.0f;
	UpdateLeanIntegralRadS(LeanSettings, 1.0f, 0.0f, true, Integ);
	CHECK_NEAR(Integ, 2.0f, 1e-5);
	Integ = 2.0f;
	UpdateLeanIntegralRadS(LeanSettings, 1.0f, -0.5f, true, Integ);
	CHECK_NEAR(Integ, 2.0f, 1e-5);
	Integ = 2.0f;
	UpdateLeanIntegralRadS(LeanSettings, 1.0f, std::nanf(""), true, Integ);
	CHECK_NEAR(Integ, 2.0f, 1e-5);
	Integ = std::nanf("");
	UpdateLeanIntegralRadS(LeanSettings, 1.0f, 0.5f, true, Integ);
	CHECK_NEAR(Integ, 0.5f, 1e-5);
	Integ = 2.0f;
	UpdateLeanIntegralRadS(DisabledController, 1.0f, 0.5f, true, Integ);
	CHECK_NEAR(Integ, 2.0f, 1e-5);
	Integ = std::nanf("");
	UpdateLeanIntegralRadS(DisabledController, 0.0f, 0.5f, true, Integ);
	CHECK_NEAR(Integ, 0.0f, 1e-6);
	FCirrovaLeanAssistSettings NoDecay = LeanSettings;
	NoDecay.LeanSpringIntegrationCoefficientDecay = -1.0f;
	Integ = 1.0f;
	UpdateLeanIntegralRadS(NoDecay, 0.4f, 0.5f, false, Integ);
	CHECK_NEAR(Integ, 1.2f, 1e-5);
	NoDecay.LeanSpringIntegrationCoefficientDecay = std::nanf("");
	Integ = 1.0f;
	UpdateLeanIntegralRadS(NoDecay, 0.4f, 0.5f, false, Integ);
	CHECK_NEAR(Integ, 1.2f, 1e-5);
	Integ = 0.0f;
	UpdateLeanIntegralRadS(LeanSettings, -0.5f, 0.2f, true, Integ);
	CHECK_NEAR(Integ, -0.1f, 1e-5);

	// 辅助力矩与角冲量
	float AssistForward[3] = {1.0f, 0.0f, 0.0f};
	float AssistTarget[3] = {0.0f, 0.0f, 1.0f};
	float AssistOmega[3] = {0.0f, 0.0f, 0.0f};
	float AssistImpulse[3] = {9.0f, 9.0f, 9.0f};
	float AssistTorque = -1.0f;
	bool bAssistActive = false;
	FCirrovaLeanAssistSettings AssistSettings;
	ComputeLeanAssistImpulse(
		AssistSettings, VehicleUpTilt, AssistForward, AssistTarget, AssistOmega, 0.0f, 0.01f,
		AssistImpulse, AssistTorque, bAssistActive);
	CHECK(bAssistActive);
	CHECK_NEAR(AssistTorque, 1000.0f, 0.1f);
	CHECK_NEAR(AssistImpulse[0], 10.0f, 0.02f);
	CHECK_NEAR(AssistImpulse[1], 0.0f, 1e-4);
	CHECK_NEAR(AssistImpulse[2], 0.0f, 1e-4);

	AssistOmega[0] = 10.0f;
	ComputeLeanAssistImpulse(
		AssistSettings, VehicleUpTilt, AssistForward, AssistTarget, AssistOmega, 0.0f, 0.01f,
		AssistImpulse, AssistTorque, bAssistActive);
	CHECK(bAssistActive);
	CHECK_NEAR(AssistTorque, -9000.0f, 1.0f);
	CHECK_NEAR(AssistImpulse[0], -90.0f, 0.1f);

	AssistSettings.MaxLeanAssistTorqueNm = 2000.0f;
	ComputeLeanAssistImpulse(
		AssistSettings, VehicleUpTilt, AssistForward, AssistTarget, AssistOmega, 0.0f, 0.01f,
		AssistImpulse, AssistTorque, bAssistActive);
	CHECK(bAssistActive);
	CHECK_NEAR(AssistTorque, -2000.0f, 1e-3);
	CHECK_NEAR(AssistImpulse[0], -20.0f, 1e-3);

	AssistOmega[0] = 0.0f;
	AssistSettings.MaxLeanAssistTorqueNm = 200.0f;
	ComputeLeanAssistImpulse(
		AssistSettings, VehicleUpTilt, AssistForward, AssistTarget, AssistOmega, 0.0f, 0.01f,
		AssistImpulse, AssistTorque, bAssistActive);
	CHECK(bAssistActive);
	CHECK_NEAR(AssistTorque, 200.0f, 1e-3);
	CHECK_NEAR(AssistImpulse[0], 2.0f, 1e-3);

	// 积分项与非法系数清洗
	AssistSettings = FCirrovaLeanAssistSettings{};
	AssistSettings.LeanSpringConstant = 0.0f;
	AssistSettings.LeanSpringDamping = 0.0f;
	AssistSettings.LeanSpringIntegrationCoefficient = 1000.0f;
	ComputeLeanAssistImpulse(
		AssistSettings, VehicleUpTilt, AssistForward, AssistTarget, AssistOmega, 0.5f, 0.01f,
		AssistImpulse, AssistTorque, bAssistActive);
	CHECK(bAssistActive);
	CHECK_NEAR(AssistTorque, 500.0f, 1e-3);
	CHECK_NEAR(AssistImpulse[0], 5.0f, 1e-3);
	ComputeLeanAssistImpulse(
		AssistSettings, VehicleUpTilt, AssistForward, AssistTarget, AssistOmega, std::nanf(""), 0.01f,
		AssistImpulse, AssistTorque, bAssistActive);
	CHECK(bAssistActive);
	CHECK_NEAR(AssistTorque, 0.0f, 1e-6);

	AssistSettings = FCirrovaLeanAssistSettings{};
	AssistSettings.LeanSpringConstant = std::nanf("");
	AssistSettings.LeanSpringDamping = std::numeric_limits<float>::infinity();
	AssistSettings.LeanSpringIntegrationCoefficient = -5.0f;
	ComputeLeanAssistImpulse(
		AssistSettings, VehicleUpTilt, AssistForward, AssistTarget, AssistOmega, 0.0f, 0.01f,
		AssistImpulse, AssistTorque, bAssistActive);
	CHECK(bAssistActive);
	CHECK_NEAR(AssistTorque, 0.0f, 1e-6);
	float BadOmega[3] = {std::nanf(""), std::numeric_limits<float>::infinity(), 0.0f};
	ComputeLeanAssistImpulse(
		AssistSettings, VehicleUpTilt, AssistForward, AssistTarget, BadOmega, 0.0f, 0.01f,
		AssistImpulse, AssistTorque, bAssistActive);
	CHECK(bAssistActive);
	CHECK_NEAR(AssistTorque, 0.0f, 1e-6);

	// 非单位前进方向归一化输出角冲量
	float DiagonalForward[3] = {1.0f, 1.0f, 0.0f};
	float SameTarget[3] = {0.0f, 0.0f, 1.0f};
	float SameUp[3] = {0.0f, 0.0f, 1.0f};
	AssistSettings = FCirrovaLeanAssistSettings{};
	AssistSettings.LeanSpringConstant = 0.0f;
	AssistSettings.LeanSpringDamping = 0.0f;
	AssistSettings.LeanSpringIntegrationCoefficient = 1000.0f;
	ComputeLeanAssistImpulse(
		AssistSettings, SameUp, DiagonalForward, SameTarget, nullptr, 1.0f, 0.1f,
		AssistImpulse, AssistTorque, bAssistActive);
	CHECK(bAssistActive);
	CHECK_NEAR(AssistTorque, 1000.0f, 1e-3);
	CHECK_NEAR(AssistImpulse[0], static_cast<float>(100.0 / std::sqrt(2.0)), 0.01f);
	CHECK_NEAR(AssistImpulse[1], static_cast<float>(100.0 / std::sqrt(2.0)), 0.01f);
	CHECK_NEAR(AssistImpulse[2], 0.0f, 1e-4);

	// 零系数仍处于激活态
	AssistSettings = FCirrovaLeanAssistSettings{};
	AssistSettings.LeanSpringConstant = 0.0f;
	AssistSettings.LeanSpringDamping = 0.0f;
	ComputeLeanAssistImpulse(
		AssistSettings, VehicleUpTilt, AssistForward, AssistTarget, AssistOmega, 0.0f, 0.01f,
		AssistImpulse, AssistTorque, bAssistActive);
	CHECK(bAssistActive);
	CHECK_NEAR(AssistTorque, 0.0f, 1e-6);
	CHECK_NEAR(AssistImpulse[0], 0.0f, 1e-6);
	ComputeLeanAssistImpulse(
		AssistSettings, VehicleUpTilt, AssistForward, AssistTarget, AssistOmega, 0.0f, 0.01f,
		nullptr, AssistTorque, bAssistActive);
	CHECK(bAssistActive);

	// 非激活门控
	FCirrovaLeanAssistSettings AssistDisabled = FCirrovaLeanAssistSettings{};
	AssistDisabled.bEnableLeanController = false;
	float InactiveImpulse[3] = {9.0f, 9.0f, 9.0f};
	float InactiveTorque = 5.0f;
	bool bInactiveActive = true;
	ComputeLeanAssistImpulse(
		AssistDisabled, VehicleUpTilt, AssistForward, AssistTarget, AssistOmega, 0.0f, 0.01f,
		InactiveImpulse, InactiveTorque, bInactiveActive);
	CHECK(!bInactiveActive);
	CHECK_NEAR(InactiveTorque, 0.0f, 1e-6);
	CHECK_NEAR(InactiveImpulse[0], 0.0f, 1e-6);
	CHECK_NEAR(InactiveImpulse[1], 0.0f, 1e-6);
	CHECK_NEAR(InactiveImpulse[2], 0.0f, 1e-6);
	InactiveTorque = 5.0f;
	bInactiveActive = true;
	ComputeLeanAssistImpulse(
		AssistSettings, VehicleUpTilt, AssistForward, AssistTarget, AssistOmega, 0.0f, 0.01f,
		InactiveImpulse, InactiveTorque, bInactiveActive, false);
	CHECK(!bInactiveActive);
	CHECK_NEAR(InactiveTorque, 0.0f, 1e-6);
	const float ZeroDtValues[4] = {0.0f, -0.01f, std::nanf(""), std::numeric_limits<float>::infinity()};
	for (int Index = 0; Index < 4; ++Index)
	{
		InactiveTorque = 5.0f;
		bInactiveActive = true;
		ComputeLeanAssistImpulse(
			AssistSettings, VehicleUpTilt, AssistForward, AssistTarget, AssistOmega, 0.0f,
			ZeroDtValues[Index], InactiveImpulse, InactiveTorque, bInactiveActive);
		CHECK(!bInactiveActive);
		CHECK_NEAR(InactiveTorque, 0.0f, 1e-6);
	}
	const float ZeroVec[3] = {0.0f, 0.0f, 0.0f};
	InactiveTorque = 5.0f;
	bInactiveActive = true;
	ComputeLeanAssistImpulse(
		AssistSettings, ZeroVec, AssistForward, AssistTarget, AssistOmega, 0.0f, 0.01f,
		InactiveImpulse, InactiveTorque, bInactiveActive);
	CHECK(!bInactiveActive);
	InactiveTorque = 5.0f;
	bInactiveActive = true;
	ComputeLeanAssistImpulse(
		AssistSettings, VehicleUpTilt, ZeroVec, AssistTarget, AssistOmega, 0.0f, 0.01f,
		InactiveImpulse, InactiveTorque, bInactiveActive);
	CHECK(!bInactiveActive);
	InactiveTorque = 5.0f;
	bInactiveActive = true;
	ComputeLeanAssistImpulse(
		AssistSettings, VehicleUpTilt, AssistForward, ZeroVec, AssistOmega, 0.08f, 0.01f,
		InactiveImpulse, InactiveTorque, bInactiveActive);
	CHECK(!bInactiveActive);

	// 倾角限转向
	bool bLimited = false;
	const float LeanStd = PiF * 0.25f;
	const float StdWheelBase = 1.4f;
	const float StdGravity = 9.81f;
	const float StdSpeed = 10.0f;
	const float StdResult = ComputeLeanSteeringLimitRad(
		StdWheelBase, LeanStd, StdGravity, StdSpeed, 1.0f, 1.0f, bLimited);
	const double StdOmegaBase = static_cast<double>(StdWheelBase) * std::tan(static_cast<double>(LeanStd))
	 * std::fabs(static_cast<double>(StdGravity));
	const double StdExpected = std::asin(StdOmegaBase / (100.0));
	CHECK(bLimited);
	CHECK_NEAR(StdResult, static_cast<float>(StdExpected), 1e-4);

	bLimited = false;
	const float HalfCosResult = ComputeLeanSteeringLimitRad(
		StdWheelBase, LeanStd, StdGravity, StdSpeed, 0.5f, 1.0f, bLimited);
	CHECK(bLimited);
	CHECK_NEAR(HalfCosResult, static_cast<float>(std::asin(StdOmegaBase / 50.0)), 1e-4);
	bLimited = false;
	const float HalfSafetyResult = ComputeLeanSteeringLimitRad(
		StdWheelBase, LeanStd, StdGravity, StdSpeed, 1.0f, 0.5f, bLimited);
	CHECK(bLimited);
	CHECK_NEAR(HalfSafetyResult, static_cast<float>(std::asin(StdOmegaBase / 200.0)), 1e-4);
	bLimited = false;
	const float SafetyHigh = ComputeLeanSteeringLimitRad(
		StdWheelBase, LeanStd, StdGravity, StdSpeed, 1.0f, 2.0f, bLimited);
	CHECK_NEAR(SafetyHigh, StdResult, 1e-6);
	bLimited = false;
	const float SafetyZero = ComputeLeanSteeringLimitRad(
		StdWheelBase, LeanStd, StdGravity, StdSpeed, 1.0f, 0.0f, bLimited);
	CHECK_NEAR(SafetyZero, StdResult, 1e-6);
	bLimited = false;
	const float SafetyNan = ComputeLeanSteeringLimitRad(
		StdWheelBase, LeanStd, StdGravity, StdSpeed, 1.0f, std::nanf(""), bLimited);
	CHECK_NEAR(SafetyNan, StdResult, 1e-6);
	bLimited = false;
	const float NegativeSpeedResult = ComputeLeanSteeringLimitRad(
		StdWheelBase, LeanStd, StdGravity, -StdSpeed, 1.0f, 1.0f, bLimited);
	CHECK_NEAR(NegativeSpeedResult, StdResult, 1e-6);
	bLimited = false;
	const float NegativeGravityResult = ComputeLeanSteeringLimitRad(
		StdWheelBase, LeanStd, -StdGravity, StdSpeed, 1.0f, 1.0f, bLimited);
	CHECK_NEAR(NegativeGravityResult, StdResult, 1e-6);

	// 零速/零重力/退化输入
	bLimited = true;
	CHECK_NEAR(ComputeLeanSteeringLimitRad(StdWheelBase, LeanStd, StdGravity, 0.0f, 1.0f, 1.0f, bLimited), HalfPiF, 1e-6);
	CHECK(!bLimited);
	bLimited = true;
	CHECK_NEAR(ComputeLeanSteeringLimitRad(StdWheelBase, LeanStd, StdGravity, 0.0005f, 1.0f, 1.0f, bLimited), HalfPiF, 1e-6);
	CHECK(!bLimited);
	bLimited = true;
	const float ZeroGravityResult = ComputeLeanSteeringLimitRad(
		StdWheelBase, LeanStd, 0.0f, StdSpeed, 1.0f, 1.0f, bLimited);
	CHECK(bLimited);
	CHECK_NEAR(ZeroGravityResult, 0.0f, 1e-6);
	bLimited = true;
	const float ZeroLeanResult = ComputeLeanSteeringLimitRad(
		StdWheelBase, 0.0f, StdGravity, StdSpeed, 1.0f, 1.0f, bLimited);
	CHECK(bLimited);
	CHECK_NEAR(ZeroLeanResult, 0.0f, 1e-6);

	// 比例达到或超过 1 时不限制
	bLimited = true;
	const float RatioOne = ComputeLeanSteeringLimitRad(1.0f, LeanStd, 100.0f, 10.0f, 1.0f, 1.0f, bLimited);
	CHECK(!bLimited);
	CHECK_NEAR(RatioOne, HalfPiF, 1e-6);
	bLimited = true;
	const float RatioAboveOne = ComputeLeanSteeringLimitRad(1.0f, LeanStd, 1000.0f, 10.0f, 1.0f, 1.0f, bLimited);
	CHECK(!bLimited);
	CHECK_NEAR(RatioAboveOne, HalfPiF, 1e-6);

	// 无效输入回退 π/2 且不限制
	const float HalfPiWithZeroCos = ComputeLeanSteeringLimitRad(
		StdWheelBase, LeanStd, StdGravity, StdSpeed, 0.0f, 1.0f, bLimited);
	CHECK(!bLimited);
	CHECK_NEAR(HalfPiWithZeroCos, HalfPiF, 1e-6);
	bLimited = true;
	CHECK_NEAR(ComputeLeanSteeringLimitRad(StdWheelBase, LeanStd, StdGravity, StdSpeed, -1.0f, 1.0f, bLimited), HalfPiF, 1e-6);
	CHECK(!bLimited);
	bLimited = true;
	CHECK_NEAR(ComputeLeanSteeringLimitRad(StdWheelBase, LeanStd, StdGravity, StdSpeed, std::nanf(""), 1.0f, bLimited), HalfPiF, 1e-6);
	CHECK(!bLimited);
	bLimited = true;
	CHECK_NEAR(ComputeLeanSteeringLimitRad(0.0f, LeanStd, StdGravity, StdSpeed, 1.0f, 1.0f, bLimited), HalfPiF, 1e-6);
	CHECK(!bLimited);
	bLimited = true;
	CHECK_NEAR(ComputeLeanSteeringLimitRad(-1.0f, LeanStd, StdGravity, StdSpeed, 1.0f, 1.0f, bLimited), HalfPiF, 1e-6);
	CHECK(!bLimited);
	bLimited = true;
	CHECK_NEAR(ComputeLeanSteeringLimitRad(std::nanf(""), LeanStd, StdGravity, StdSpeed, 1.0f, 1.0f, bLimited), HalfPiF, 1e-6);
	CHECK(!bLimited);
	bLimited = true;
	CHECK_NEAR(ComputeLeanSteeringLimitRad(StdWheelBase, -1.0f, StdGravity, StdSpeed, 1.0f, 1.0f, bLimited), HalfPiF, 1e-6);
	CHECK(!bLimited);
	bLimited = true;
	CHECK_NEAR(ComputeLeanSteeringLimitRad(StdWheelBase, std::nanf(""), StdGravity, StdSpeed, 1.0f, 1.0f, bLimited), HalfPiF, 1e-6);
	CHECK(!bLimited);
	bLimited = true;
	CHECK_NEAR(ComputeLeanSteeringLimitRad(StdWheelBase, LeanStd, std::nanf(""), StdSpeed, 1.0f, 1.0f, bLimited), HalfPiF, 1e-6);
	CHECK(!bLimited);
	bLimited = true;
	CHECK_NEAR(ComputeLeanSteeringLimitRad(StdWheelBase, LeanStd, StdGravity, std::nanf(""), 1.0f, 1.0f, bLimited), HalfPiF, 1e-6);
	CHECK(!bLimited);
	bLimited = true;
	CHECK_NEAR(ComputeLeanSteeringLimitRad(StdWheelBase, LeanStd, StdGravity, std::numeric_limits<float>::infinity(), 1.0f, 1.0f, bLimited), HalfPiF, 1e-6);
	CHECK(!bLimited);
	bLimited = true;
	const float HugeLean = ComputeLeanSteeringLimitRad(1.0f, PiF * 0.5f, 1.0f, 10.0f, 1.0f, 1.0f, bLimited);
	CHECK(std::isfinite(HugeLean));
	CHECK(HugeLean >= 0.0f && HugeLean <= HalfPiF);

	// 前叉夹角余弦与轴距
	const float AxisZ[3] = {0.0f, 0.0f, 1.0f};
	const float AxisX[3] = {1.0f, 0.0f, 0.0f};
	const float UpOrtho[3] = {0.0f, 0.6f, 0.8f};
	CHECK_NEAR(ComputeLeanCasterCos(AxisZ, AxisZ), 1.0f, 1e-6);
	CHECK_NEAR(ComputeLeanCasterCos(AxisZ, UpOrtho), 0.8f, 1e-5);
	CHECK_NEAR(ComputeLeanCasterCos(AxisZ, AxisX), 0.0f, 1e-6);
	const float NegZ[3] = {0.0f, 0.0f, -1.0f};
	CHECK_NEAR(ComputeLeanCasterCos(AxisZ, NegZ), 0.0f, 1e-6);
	const float NonUnitAxis[3] = {0.0f, 0.0f, 2.0f};
	CHECK_NEAR(ComputeLeanCasterCos(NonUnitAxis, AxisZ), 1.0f, 1e-6);
	const float ZeroVec2[3] = {0.0f, 0.0f, 0.0f};
	CHECK_NEAR(ComputeLeanCasterCos(ZeroVec2, AxisZ), 0.0f, 1e-6);
	CHECK_NEAR(ComputeLeanCasterCos(AxisZ, nullptr), 0.0f, 1e-6);
	CHECK_NEAR(ComputeLeanCasterCos(NanVector, AxisZ), 0.0f, 1e-6);

	CHECK_NEAR(ComputeLeanWheelBaseM({}), 0.0f, 1e-6);
	CHECK_NEAR(ComputeLeanWheelBaseM({100.0f}), 0.0f, 1e-6);
	CHECK_NEAR(ComputeLeanWheelBaseM({100.0f, 100.0f}), 0.0f, 1e-6);
	CHECK_NEAR(ComputeLeanWheelBaseM({0.0f, 140.0f}), 1.4f, 1e-6);
	CHECK_NEAR(ComputeLeanWheelBaseM({140.0f, 0.0f}), 1.4f, 1e-6);
	CHECK_NEAR(ComputeLeanWheelBaseM({-50.0f, 100.0f, 50.0f, std::nanf(""), std::numeric_limits<float>::infinity()}), 1.5f, 1e-6);
	CHECK_NEAR(ComputeLeanWheelBaseM({-100.0f, -50.0f}), 0.5f, 1e-6);
	CHECK_NEAR(ComputeLeanWheelBaseM({std::nanf(""), std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()}), 0.0f, 1e-6);
	CHECK_NEAR(ComputeLeanWheelBaseM({0.0f, std::numeric_limits<float>::infinity()}), 0.0f, 1e-6);
	CHECK_NEAR(ComputeLeanWheelBaseM({0.0f, 1.0f}), 0.01f, 1e-7);
}

namespace
{
	struct FPairRatioOutcome
	{
		float LeftOmega = 0.0f;
		float RightOmega = 0.0f;
		bool bValid = false;
	};

	struct FTrackPairTrackOutcome
	{
		float LeftDriveOmega = 0.0f;
		float RightDriveOmega = 0.0f;
		float LeftTrackOmega = 0.0f;
		float RightTrackOmega = 0.0f;
		float LeftWheelOmega = 0.0f;
		float RightWheelOmega = 0.0f;
		bool bValid = false;
	};

	struct FClutchStepOutcome
	{
		float OmegaA = 0.0f;
		float OmegaB = 0.0f;
		bool bValid = false;
	};

	struct FGearStepOutcome
	{
		float EngineOmega = 0.0f;
		float WheelOmega = 0.0f;
		bool bValid = false;
	};
}

/** 构建双转子履带对场景并步进一次，返回输出角速度。 */
static FPairRatioOutcome RunPairRatioWithRotors(
	const float LeftRatioSignal,
	const float RightRatioSignal,
	const float LeftInitial,
	const float RightInitial)
{
	FPairRatioOutcome Outcome;
	FGraph Graph;
	auto PairNode = Graph.AddNode(std::make_shared<FTrackPair>());
	auto ANode = Graph.AddNode(std::make_shared<FRotor>(1.0f, 0.0f));
	auto BNode = Graph.AddNode(std::make_shared<FRotor>(1.0f, 0.0f));
	auto PP = PortsOf(Graph, PairNode);
	auto AP = PortsOf(Graph, ANode);
	auto BP = PortsOf(Graph, BNode);
	CHECK(Graph.Connect(PP[FTrackPair::LEFT_DRIVE], AP[0]));
	CHECK(Graph.Connect(PP[FTrackPair::RIGHT_DRIVE], BP[0]));
	auto Sim = FSimulator::Create(std::move(Graph));
	if (!Sim) { return Outcome; }
	CHECK(Sim->WriteSignal(PP[FTrackPair::LEFT_RATIO], LeftRatioSignal));
	CHECK(Sim->WriteSignal(PP[FTrackPair::RIGHT_RATIO], RightRatioSignal));
	CHECK(Sim->WriteOmega(PP[FTrackPair::LEFT_DRIVE], LeftInitial));
	CHECK(Sim->WriteOmega(PP[FTrackPair::RIGHT_DRIVE], RightInitial));
	CHECK(Sim->WriteOmega(AP[0], LeftInitial));
	CHECK(Sim->WriteOmega(BP[0], RightInitial));
	if (!Sim->Step(0.01f)) { return Outcome; }
	Outcome.LeftOmega = Omega(*Sim, AP[0]);
	Outcome.RightOmega = Omega(*Sim, BP[0]);
	Outcome.bValid = true;
	return Outcome;
}

/** 构建双履带+车轮场景并步进一次，返回驱动/履带/车轮角速度。 */
static FTrackPairTrackOutcome RunTrackPairTracks(
	const bool bImplicit,
	const float LeftRatioSignal,
	const float RightRatioSignal,
	const float LeftInitial,
	const float RightInitial)
{
	FTrackPairTrackOutcome Outcome;
	FGraph Graph;
	auto PairNode = Graph.AddNode(std::make_shared<FTrackPair>());
	auto LeftTrackNode = Graph.AddNode(std::make_shared<FTrack>(std::vector<float>{2.0f}, 4.0f, 0.0f));
	auto RightTrackNode = Graph.AddNode(std::make_shared<FTrack>(std::vector<float>{1.0f}, 4.0f, 0.0f));
	auto LeftWheelNode = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
	auto RightWheelNode = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
	auto PP = PortsOf(Graph, PairNode);
	auto LTP = PortsOf(Graph, LeftTrackNode);
	auto RTP = PortsOf(Graph, RightTrackNode);
	auto LWP = PortsOf(Graph, LeftWheelNode);
	auto RWP = PortsOf(Graph, RightWheelNode);
	CHECK(Graph.Connect(PP[FTrackPair::LEFT_DRIVE], LTP[FTrack::DRIVE_PORT]));
	CHECK(Graph.Connect(PP[FTrackPair::RIGHT_DRIVE], RTP[FTrack::DRIVE_PORT]));
	CHECK(Graph.Connect(LTP[FTrack::WheelPort(0)], LWP[FWheel::SHAFT_PORT]));
	CHECK(Graph.Connect(RTP[FTrack::WheelPort(0)], RWP[FWheel::SHAFT_PORT]));
	auto Sim = FSimulator::Create(std::move(Graph));
	if (!Sim) { return Outcome; }
	Sim->SetImplicitIslandSolveEnabled(bImplicit);
	CHECK(Sim->WriteSignal(PP[FTrackPair::LEFT_RATIO], LeftRatioSignal));
	CHECK(Sim->WriteSignal(PP[FTrackPair::RIGHT_RATIO], RightRatioSignal));
	CHECK(Sim->WriteOmega(PP[FTrackPair::LEFT_DRIVE], LeftInitial));
	CHECK(Sim->WriteOmega(LTP[FTrack::DRIVE_PORT], LeftInitial));
	CHECK(Sim->WriteOmega(PP[FTrackPair::RIGHT_DRIVE], RightInitial));
	CHECK(Sim->WriteOmega(RTP[FTrack::DRIVE_PORT], RightInitial));
	// 左履带轮比为 2，右履带轮比为 1；写入与驱动一致的初始车轮角速度。
	CHECK(Sim->WriteOmega(LTP[FTrack::WheelPort(0)], 2.0f * LeftInitial));
	CHECK(Sim->WriteOmega(LWP[FWheel::SHAFT_PORT], 2.0f * LeftInitial));
	CHECK(Sim->WriteOmega(RTP[FTrack::WheelPort(0)], RightInitial));
	CHECK(Sim->WriteOmega(RWP[FWheel::SHAFT_PORT], RightInitial));
	if (!Sim->Step(0.01f)) { return Outcome; }
	Outcome.LeftDriveOmega = Omega(*Sim, PP[FTrackPair::LEFT_DRIVE]);
	Outcome.RightDriveOmega = Omega(*Sim, PP[FTrackPair::RIGHT_DRIVE]);
	Outcome.LeftTrackOmega = Omega(*Sim, LTP[FTrack::DRIVE_PORT]);
	Outcome.RightTrackOmega = Omega(*Sim, RTP[FTrack::DRIVE_PORT]);
	Outcome.LeftWheelOmega = Omega(*Sim, LWP[FWheel::SHAFT_PORT]);
	Outcome.RightWheelOmega = Omega(*Sim, RWP[FWheel::SHAFT_PORT]);
	Outcome.bValid = true;
	return Outcome;
}

/** 构建两惯量+离合场景并步进，返回两端角速度。 */
static FClutchStepOutcome RunClutchScenario(
	const float MaxTorque,
	const float Engagement,
	const float InitialA,
	const float InitialB,
	const bool bImplicit,
	const int Steps = 1)
{
	FClutchStepOutcome Outcome;
	FGraph Graph;
	auto ANode = Graph.AddNode(std::make_shared<FRotor>(2.0f, 0.0f));
	auto BNode = Graph.AddNode(std::make_shared<FRotor>(4.0f, 0.0f));
	auto CNode = Graph.AddNode(std::make_shared<FClutch>(MaxTorque, 0.0f));
	auto AP = PortsOf(Graph, ANode);
	auto BP = PortsOf(Graph, BNode);
	auto CP = PortsOf(Graph, CNode);
	CHECK(Graph.Connect(AP[0], CP[FClutch::INPUT_PORT]));
	CHECK(Graph.Connect(CP[FClutch::OUTPUT_PORT], BP[0]));
	auto Sim = FSimulator::Create(std::move(Graph));
	if (!Sim) { return Outcome; }
	Sim->SetImplicitIslandSolveEnabled(bImplicit);
	CHECK(Sim->WriteSignal(CP[FClutch::ENGAGE_PORT], Engagement));
	CHECK(Sim->WriteOmega(AP[0], InitialA));
	CHECK(Sim->WriteOmega(CP[FClutch::INPUT_PORT], InitialA));
	CHECK(Sim->WriteOmega(CP[FClutch::OUTPUT_PORT], InitialB));
	CHECK(Sim->WriteOmega(BP[0], InitialB));
	for (int Index = 0; Index < Steps; ++Index)
	{
		CHECK(Sim->Step(0.01f));
	}
	Outcome.OmegaA = Omega(*Sim, AP[0]);
	Outcome.OmegaB = Omega(*Sim, BP[0]);
	Outcome.bValid = true;
	return Outcome;
}

/** 构建发动机+齿轮箱+车轮场景并步进一次，返回转速。 */
static FGearStepOutcome RunGearScenario(const bool bImplicit)
{
	FGearStepOutcome Outcome;
	FGraph Graph;
	auto EngineNode = Graph.AddNode(std::make_shared<FEngine>(100.0f, 100.0f, 1.0f));
	auto Gearbox = Graph.AddNode(std::make_shared<FGearbox>(
		std::vector<float>{0.5f}, std::vector<float>{}, 1.0f, 0.2f));
	auto Wheel = Graph.AddNode(std::make_shared<FWheel>(2.0f, 0.0f, 0.3f));
	auto EP = PortsOf(Graph, EngineNode);
	auto GP = PortsOf(Graph, Gearbox);
	auto WP = PortsOf(Graph, Wheel);
	CHECK(Graph.Connect(EP[FEngine::SHAFT_PORT], GP[FGearbox::INPUT_PORT]));
	CHECK(Graph.Connect(GP[FGearbox::OUTPUT_PORT], WP[FWheel::SHAFT_PORT]));
	auto Sim = FSimulator::Create(std::move(Graph));
	if (!Sim) { return Outcome; }
	Sim->SetImplicitIslandSolveEnabled(bImplicit);
	CHECK(Sim->WriteSignal(EP[FEngine::THROTTLE_PORT], 1.0f));
	CHECK(Sim->WriteSignal(GP[FGearbox::GEAR_PORT], 1.0f));
	if (!Sim->Step(0.01f)) { return Outcome; }
	Outcome.EngineOmega = Omega(*Sim, EP[FEngine::SHAFT_PORT]);
	Outcome.WheelOmega = Omega(*Sim, WP[FWheel::SHAFT_PORT]);
	Outcome.bValid = true;
	return Outcome;
}

/** 构建差速器场景并步进一次，验证速度比限滑权重效果。 */
static FDifferentialTestOutcome RunDifferentialSpeedBias(
	const bool bSpeedRatioMode,
	const float LimitedSlipRatio,
	const std::vector<float>& Weights,
	const float InputOmega,
	const float LeftOmega,
	const float RightOmega)
{
	FDifferentialTestOutcome Outcome;
	FGraph Graph;
	auto DiffUnit = std::make_shared<FDifferential>(2, 0.0f, 1.0f);
	if (!Weights.empty()) { DiffUnit->SetOutputWeights(Weights); }
	if (bSpeedRatioMode) { DiffUnit->SetSpeedRatioMode(true, LimitedSlipRatio); }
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
	CHECK(Sim->WriteOmega(DP[FDifferential::INPUT_PORT], InputOmega));
	CHECK(Sim->WriteOmega(DP[FDifferential::OutputPort(0)], LeftOmega));
	CHECK(Sim->WriteOmega(DP[FDifferential::OutputPort(1)], RightOmega));
	CHECK(Sim->WriteOmega(LP[FWheel::SHAFT_PORT], LeftOmega));
	CHECK(Sim->WriteOmega(RP[FWheel::SHAFT_PORT], RightOmega));
	if (!Sim->Step(0.01f)) { return Outcome; }
	Outcome.InputOmega = Omega(*Sim, DP[FDifferential::INPUT_PORT]);
	Outcome.LeftOmega = Omega(*Sim, LP[FWheel::SHAFT_PORT]);
	Outcome.RightOmega = Omega(*Sim, RP[FWheel::SHAFT_PORT]);
	Outcome.bValid = true;
	return Outcome;
}

static void TestTrackAndTrackPairUnits()
{
	// FTrack 构造、端口与不可用输入清洗
	FTrack Track(std::vector<float>{2.0f, 0.5f}, 1.5f, 10.0f);
	CHECK(Track.WheelCount() == 2);
	CHECK(Track.BrakePort() == 3);
	CHECK(Track.WheelRatios().size() == 2);
	if (Track.WheelRatios().size() == 2)
	{
		CHECK_NEAR(Track.WheelRatios()[0], 2.0f, 1e-6);
		CHECK_NEAR(Track.WheelRatios()[1], 0.5f, 1e-6);
	}
	CHECK_NEAR(Track.RotationalInertia(), 1.5f, 1e-6);
	const std::vector<FPortDescriptor> TrackDescriptors = Track.PortDescriptors();
	CHECK(TrackDescriptors.size() == 4);
	if (TrackDescriptors.size() == 4)
	{
		CHECK(TrackDescriptors[0].Domain == EDomain::Rotational1D);
		CHECK(TrackDescriptors[0].Direction == EDirection::Bidirectional);
		CHECK(TrackDescriptors[0].MaxConnections == 1);
		CHECK(TrackDescriptors[1].Domain == EDomain::Rotational1D);
		CHECK(TrackDescriptors[1].Direction == EDirection::Output);
		CHECK(TrackDescriptors[2].Direction == EDirection::Output);
		CHECK(TrackDescriptors[3].Domain == EDomain::SignalScalar);
		CHECK(TrackDescriptors[3].Direction == EDirection::Input);
	}
	CHECK(FTrack::WheelPort(0) == 1);
	CHECK(FTrack::WheelPort(1) == 2);
	CHECK(FTrack::WHEEL_PORT(0) == 1);

	FTrack InvalidTrack(
		std::vector<float>{0.0f, -1.0f, std::nanf(""), std::numeric_limits<float>::infinity(), 3.0f},
		-5.0f,
		-2.0f);
	CHECK(InvalidTrack.WheelCount() == 5);
	CHECK(InvalidTrack.BrakePort() == 6);
	if (InvalidTrack.WheelRatios().size() == 5)
	{
		CHECK_NEAR(InvalidTrack.WheelRatios()[0], 1.0f, 1e-6);
		CHECK_NEAR(InvalidTrack.WheelRatios()[1], 1.0f, 1e-6);
		CHECK_NEAR(InvalidTrack.WheelRatios()[2], 1.0f, 1e-6);
		CHECK_NEAR(InvalidTrack.WheelRatios()[3], 1.0f, 1e-6);
		CHECK_NEAR(InvalidTrack.WheelRatios()[4], 3.0f, 1e-6);
	}
	CHECK(InvalidTrack.RotationalInertia() == 0.0f);

	FTrack EmptyTrack(std::vector<float>{}, 2.0f, 1.0f);
	CHECK(EmptyTrack.WheelCount() == 1);
	if (!EmptyTrack.WheelRatios().empty())
	{
		CHECK_NEAR(EmptyTrack.WheelRatios()[0], 1.0f, 1e-6);
	}
	CHECK(EmptyTrack.BrakePort() == 2);

	// FTrack 耦合与制动约束
	auto TrackUnit = std::make_shared<FTrack>(std::vector<float>{2.0f, 0.5f}, 1.0f, 5.0f);
	FGraph TrackGraph;
	auto TrackNode = TrackGraph.AddNode(TrackUnit);
	auto TP = PortsOf(TrackGraph, TrackNode);
	FPortPayloads TrackPayloads;
	TrackPayloads.Rebuild(TrackGraph);
	const FUnitContext TrackContext(TP, TrackPayloads);
	const FRotationalCoupling TrackCoupling = TrackUnit->RotationalCoupling(TrackContext);
	CHECK(TrackCoupling.Kind == FRotationalCoupling::EKind::Ratios);
	CHECK(TrackCoupling.Ratios.size() == 2);
	if (TrackCoupling.Ratios.size() == 2)
	{
		CHECK(TrackCoupling.Ratios[0].first == FTrack::WheelPort(0));
		CHECK_NEAR(TrackCoupling.Ratios[0].second, 2.0f, 1e-6);
		CHECK(TrackCoupling.Ratios[1].first == FTrack::WheelPort(1));
		CHECK_NEAR(TrackCoupling.Ratios[1].second, 0.5f, 1e-6);
	}
	std::vector<FRotationalConstraint> TrackConstraints = TrackUnit->RotationalConstraints(TrackContext);
	CHECK(TrackConstraints.size() == 1);
	if (TrackConstraints.size() == 1)
	{
		CHECK(TrackConstraints[0].Kind == FRotationalConstraint::EKind::Friction);
		CHECK(TrackConstraints[0].PortA == FTrack::DRIVE_PORT);
		CHECK(!TrackConstraints[0].PortB.has_value());
		CHECK_NEAR(TrackConstraints[0].MaxTorque, 0.0f, 1e-6);
	}
	CHECK(TrackPayloads.Write(TP[TrackUnit->BrakePort()], FPortPayload::MakeSignal(0.5f)));
	TrackConstraints = TrackUnit->RotationalConstraints(TrackContext);
	CHECK(TrackConstraints.size() == 1);
	if (TrackConstraints.size() == 1)
	{
		CHECK_NEAR(TrackConstraints[0].MaxTorque, 2.5f, 1e-6);
	}
	CHECK(TrackPayloads.Write(TP[TrackUnit->BrakePort()], FPortPayload::MakeSignal(2.0f)));
	TrackConstraints = TrackUnit->RotationalConstraints(TrackContext);
	CHECK(TrackConstraints.size() == 1);
	if (TrackConstraints.size() == 1)
	{
		CHECK_NEAR(TrackConstraints[0].MaxTorque, 5.0f, 1e-6);
	}
	CHECK(TrackPayloads.Write(TP[TrackUnit->BrakePort()], FPortPayload::MakeSignal(-1.0f)));
	TrackConstraints = TrackUnit->RotationalConstraints(TrackContext);
	CHECK(TrackConstraints.size() == 1);
	if (TrackConstraints.size() == 1)
	{
		CHECK_NEAR(TrackConstraints[0].MaxTorque, 0.0f, 1e-6);
	}
	CHECK(TrackPayloads.Write(TP[TrackUnit->BrakePort()], FPortPayload::MakeSignal(std::nanf(""))));
	TrackConstraints = TrackUnit->RotationalConstraints(TrackContext);
	CHECK(TrackConstraints.size() == 1);
	if (TrackConstraints.size() == 1)
	{
		CHECK_NEAR(TrackConstraints[0].MaxTorque, 0.0f, 1e-6);
	}
	CHECK(TrackPayloads.Write(TP[TrackUnit->BrakePort()], FPortPayload::MakeRotational(0.0f, 0.0f)));
	TrackConstraints = TrackUnit->RotationalConstraints(TrackContext);
	CHECK(TrackConstraints.size() == 1);
	if (TrackConstraints.size() == 1)
	{
		CHECK_NEAR(TrackConstraints[0].MaxTorque, 0.0f, 1e-6);
	}

	auto NoBrakeUnit = std::make_shared<FTrack>(std::vector<float>{1.0f}, 1.0f, -5.0f);
	FGraph NoBrakeGraph;
	auto NoBrakeNode = NoBrakeGraph.AddNode(NoBrakeUnit);
	auto NBP = PortsOf(NoBrakeGraph, NoBrakeNode);
	FPortPayloads NoBrakePayloads;
	NoBrakePayloads.Rebuild(NoBrakeGraph);
	const FUnitContext NoBrakeContext(NBP, NoBrakePayloads);
	CHECK(NoBrakeUnit->RotationalConstraints(NoBrakeContext).empty());

	// FTrackPair 端口、解耦与速度比约束系数
	FTrackPair Pair;
	const std::vector<FPortDescriptor> PairDescriptors = Pair.PortDescriptors();
	CHECK(PairDescriptors.size() == 4);
	if (PairDescriptors.size() == 4)
	{
		CHECK(PairDescriptors[0].Domain == EDomain::Rotational1D);
		CHECK(PairDescriptors[0].Direction == EDirection::Bidirectional);
		CHECK(PairDescriptors[1].Domain == EDomain::Rotational1D);
		CHECK(PairDescriptors[1].Direction == EDirection::Bidirectional);
		CHECK(PairDescriptors[2].Domain == EDomain::SignalScalar);
		CHECK(PairDescriptors[2].Direction == EDirection::Input);
		CHECK(PairDescriptors[3].Domain == EDomain::SignalScalar);
		CHECK(PairDescriptors[3].Direction == EDirection::Input);
	}
	FGraph PairGraph;
	auto PairNode = PairGraph.AddNode(std::make_shared<FTrackPair>());
	auto PP = PortsOf(PairGraph, PairNode);
	FPortPayloads PairPayloads;
	PairPayloads.Rebuild(PairGraph);
	const FUnitContext PairContext(PP, PairPayloads);
	CHECK(Pair.RotationalCoupling(PairContext).Kind == FRotationalCoupling::EKind::Disconnected);

	const std::vector<FRotationalConstraint> DefaultPairConstraints = Pair.RotationalConstraints(PairContext);
	CHECK(DefaultPairConstraints.size() == 1);
	if (DefaultPairConstraints.size() == 1)
	{
		const FRotationalConstraint& C = DefaultPairConstraints[0];
		CHECK(C.Kind == FRotationalConstraint::EKind::VelocityRatio);
		CHECK(C.RatioPortA == FTrackPair::LEFT_DRIVE);
		CHECK(C.RatioPortB == FTrackPair::RIGHT_DRIVE);
		CHECK_NEAR(C.RatioCoeffA, -1.0f, 1e-6);
		CHECK_NEAR(C.RatioCoeffB, 1.0f, 1e-6);
		CHECK(C.MaxTorque == 0.0f);
	}

	struct FPairCoefficientCase
	{
		float LeftRatio;
		float RightRatio;
		float ExpectedA;
		float ExpectedB;
	};
	const FPairCoefficientCase PairCases[] = {
		{0.5f, 2.0f, -1.0f, 0.5f},
		{5.0f, -5.0f, 1.0f, 1.0f},
		{-1.0f, 1.0f, -1.0f, -1.0f},
		{-1.0f, -1.0f, 1.0f, -1.0f},
		{0.04f, -0.04f, -1.0f, 1.0f},
		{0.049f, 0.049f, -1.0f, 1.0f},
		{0.05f, 0.0f, 0.0f, 0.05f},
		{0.01f, 0.5f, -0.5f, 0.01f},
		{std::nanf(""), 0.5f, -0.5f, 1.0f},
		{std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity(), -1.0f, 1.0f},
		{0.0f, 0.0f, -1.0f, 1.0f},
		{-0.5f, 0.25f, -0.25f, -0.5f},
	};
	for (const FPairCoefficientCase& Case : PairCases)
	{
		CHECK(PairPayloads.Write(PP[FTrackPair::LEFT_RATIO], FPortPayload::MakeSignal(Case.LeftRatio)));
		CHECK(PairPayloads.Write(PP[FTrackPair::RIGHT_RATIO], FPortPayload::MakeSignal(Case.RightRatio)));
		const std::vector<FRotationalConstraint> Rows = Pair.RotationalConstraints(PairContext);
		CHECK(Rows.size() == 1);
		if (Rows.size() == 1)
		{
			const FRotationalConstraint& C = Rows[0];
			CHECK(C.Kind == FRotationalConstraint::EKind::VelocityRatio);
			CHECK(C.RatioPortA == FTrackPair::LEFT_DRIVE);
			CHECK(C.RatioPortB == FTrackPair::RIGHT_DRIVE);
			CHECK(C.MaxTorque == 0.0f);
			CHECK_NEAR(C.RatioCoeffA, Case.ExpectedA, 1e-6);
			CHECK_NEAR(C.RatioCoeffB, Case.ExpectedB, 1e-6);
		}
	}

	// 非信号域载荷按默认比例处理
	CHECK(PairPayloads.Write(PP[FTrackPair::LEFT_RATIO], FPortPayload::MakeRotational(0.0f, 0.0f)));
	CHECK(PairPayloads.Write(PP[FTrackPair::RIGHT_RATIO], FPortPayload::MakeSignal(0.5f)));
	const std::vector<FRotationalConstraint> WrongDomainRows = Pair.RotationalConstraints(PairContext);
	CHECK(WrongDomainRows.size() == 1);
	if (WrongDomainRows.size() == 1)
	{
		CHECK_NEAR(WrongDomainRows[0].RatioCoeffA, -0.5f, 1e-6);
		CHECK_NEAR(WrongDomainRows[0].RatioCoeffB, 1.0f, 1e-6);
	}
	FPortPayloads EmptyPairPayloads;
	const FUnitContext EmptyPairContext(PP, EmptyPairPayloads);
	const std::vector<FRotationalConstraint> EmptyPairRows = Pair.RotationalConstraints(EmptyPairContext);
	CHECK(EmptyPairRows.size() == 1);
	if (EmptyPairRows.size() == 1)
	{
		CHECK_NEAR(EmptyPairRows[0].RatioCoeffA, -1.0f, 1e-6);
		CHECK_NEAR(EmptyPairRows[0].RatioCoeffB, 1.0f, 1e-6);
	}
}

static void TestTrackAndTrackPairSolver()
{
	// FTrack 制动摩擦约束数值
	{
		FGraph Graph;
		auto TrackUnit = std::make_shared<FTrack>(std::vector<float>{1.0f}, 4.0f, 10.0f);
		auto TrackNode = Graph.AddNode(TrackUnit);
		auto TP = PortsOf(Graph, TrackNode);
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		if (Sim)
		{
			CHECK(Sim->WriteOmega(TP[FTrack::DRIVE_PORT], 5.0f));
			CHECK(Sim->WriteSignal(TP[TrackUnit->BrakePort()], 1.0f));
			CHECK(Sim->Step(0.01f));
			CHECK_NEAR(Omega(*Sim, TP[FTrack::DRIVE_PORT]), 4.975f, 1e-4);
			CHECK_NEAR(Omega(*Sim, TP[FTrack::WheelPort(0)]), 4.975f, 1e-4);

			CHECK(Sim->WriteOmega(TP[FTrack::DRIVE_PORT], 5.0f));
			CHECK(Sim->WriteSignal(TP[TrackUnit->BrakePort()], 0.5f));
			CHECK(Sim->Step(0.01f));
			CHECK_NEAR(Omega(*Sim, TP[FTrack::DRIVE_PORT]), 4.9875f, 1e-4);

			CHECK(Sim->WriteOmega(TP[FTrack::DRIVE_PORT], 5.0f));
			CHECK(Sim->WriteSignal(TP[TrackUnit->BrakePort()], 2.0f));
			CHECK(Sim->Step(0.01f));
			CHECK_NEAR(Omega(*Sim, TP[FTrack::DRIVE_PORT]), 4.975f, 1e-4);

			CHECK(Sim->WriteOmega(TP[FTrack::DRIVE_PORT], 5.0f));
			CHECK(Sim->WriteSignal(TP[TrackUnit->BrakePort()], 0.0f));
			CHECK(Sim->Step(0.01f));
			CHECK_NEAR(Omega(*Sim, TP[FTrack::DRIVE_PORT]), 5.0f, 1e-5);

			CHECK(Sim->WriteOmega(TP[FTrack::DRIVE_PORT], 5.0f));
			CHECK(Sim->WriteSignal(TP[TrackUnit->BrakePort()], std::nanf("")));
			CHECK(Sim->Step(0.01f));
			CHECK_NEAR(Omega(*Sim, TP[FTrack::DRIVE_PORT]), 5.0f, 1e-5);

			CHECK(Sim->WriteOmega(TP[FTrack::DRIVE_PORT], 5.0f));
			CHECK(Sim->WriteSignal(TP[TrackUnit->BrakePort()], 1.0f));
			CHECK(Sim->Step(0.01f));
			CHECK_NEAR(Omega(*Sim, TP[FTrack::DRIVE_PORT]), 4.975f, 1e-4);
		}
	}

	// FTrack 比例耦合、轮输出与惯量不重复计入
	{
		FGraph Graph;
		auto TrackUnit = std::make_shared<FTrack>(std::vector<float>{2.0f, 2.0f}, 4.0f, 0.0f);
		auto TrackNode = Graph.AddNode(TrackUnit);
		auto WheelA = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
		auto WheelB = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
		auto TP = PortsOf(Graph, TrackNode);
		auto AP = PortsOf(Graph, WheelA);
		auto BP = PortsOf(Graph, WheelB);
		CHECK(Graph.Connect(TP[FTrack::WheelPort(0)], AP[FWheel::SHAFT_PORT]));
		CHECK(Graph.Connect(TP[FTrack::WheelPort(1)], BP[FWheel::SHAFT_PORT]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		if (Sim)
		{
			float Inertia = 0.0f;
			CHECK(Sim->EffectiveInertia(TP[FTrack::DRIVE_PORT], Inertia));
			CHECK_NEAR(Inertia, 12.0f, 1e-4);
			CHECK(Sim->EffectiveInertia(AP[FWheel::SHAFT_PORT], Inertia));
			CHECK_NEAR(Inertia, 3.0f, 1e-4);
			CHECK(Sim->WriteOmega(TP[FTrack::DRIVE_PORT], 1.0f));
			CHECK(Sim->Step(0.01f));
			CHECK_NEAR(Omega(*Sim, TP[FTrack::DRIVE_PORT]), 1.0f, 1e-5);
			CHECK_NEAR(Omega(*Sim, TP[FTrack::WheelPort(0)]), 2.0f, 1e-5);
			CHECK_NEAR(Omega(*Sim, TP[FTrack::WheelPort(1)]), 2.0f, 1e-5);
			CHECK_NEAR(Omega(*Sim, AP[FWheel::SHAFT_PORT]), 2.0f, 1e-5);
			CHECK_NEAR(Omega(*Sim, BP[FWheel::SHAFT_PORT]), 2.0f, 1e-5);
		}
	}

	// FTrackPair 系数符号：左 0.5、右 1 → ω_right = 2 ω_left（比例信号钳制 [-1,1]）
	const FPairRatioOutcome RatioSign = RunPairRatioWithRotors(0.5f, 1.0f, 1.0f, 0.0f);
	CHECK(RatioSign.bValid);
	CHECK_NEAR(RatioSign.LeftOmega, 0.2f, 1e-4);
	CHECK_NEAR(RatioSign.RightOmega, 0.4f, 1e-4);
	CHECK_NEAR(RatioSign.RightOmega, 2.0f * RatioSign.LeftOmega, 1e-4);

	// 双系数 < 0.05 回退 1,1，与显式 1,1 一致
	const FPairRatioOutcome Fallback = RunPairRatioWithRotors(0.01f, 0.02f, 4.0f, 0.0f);
	const FPairRatioOutcome ExplicitEqual = RunPairRatioWithRotors(1.0f, 1.0f, 4.0f, 0.0f);
	CHECK(Fallback.bValid);
	CHECK(ExplicitEqual.bValid);
	CHECK_NEAR(Fallback.LeftOmega, 2.0f, 1e-4);
	CHECK_NEAR(Fallback.RightOmega, 2.0f, 1e-4);
	CHECK_NEAR(Fallback.LeftOmega, ExplicitEqual.LeftOmega, 1e-6);
	CHECK_NEAR(Fallback.RightOmega, ExplicitEqual.RightOmega, 1e-6);

	// 负比 pivot：左 -1、右 1 → ω_right = -ω_left
	const FPairRatioOutcome Pivot = RunPairRatioWithRotors(-1.0f, 1.0f, 2.0f, 0.0f);
	CHECK(Pivot.bValid);
	CHECK_NEAR(Pivot.LeftOmega, 1.0f, 1e-4);
	CHECK_NEAR(Pivot.RightOmega, -1.0f, 1e-4);
	CHECK_NEAR(Pivot.RightOmega, -Pivot.LeftOmega, 1e-4);

	// 越界输入被钳制到 [-1,1] 后等价于 pivot
	const FPairRatioOutcome ClampedPivot = RunPairRatioWithRotors(2.0f, -3.0f, 1.0f, 0.0f);
	CHECK(ClampedPivot.bValid);
	CHECK_NEAR(ClampedPivot.LeftOmega, 0.5f, 1e-4);
	CHECK_NEAR(ClampedPivot.RightOmega, -0.5f, 1e-4);

	// 完整履带对：正比例约束与惯量守恒（J_left=8, J_right=5）
	const FTrackPairTrackOutcome TrackPositive = RunTrackPairTracks(false, 1.0f, 1.0f, 6.0f, 3.0f);
	CHECK(TrackPositive.bValid);
	const float PositiveExpected = 63.0f / 13.0f;
	CHECK_NEAR(TrackPositive.LeftDriveOmega, PositiveExpected, 1e-3);
	CHECK_NEAR(TrackPositive.RightDriveOmega, PositiveExpected, 1e-3);
	CHECK_NEAR(TrackPositive.LeftTrackOmega, PositiveExpected, 1e-3);
	CHECK_NEAR(TrackPositive.RightTrackOmega, PositiveExpected, 1e-3);
	CHECK_NEAR(TrackPositive.LeftWheelOmega, 2.0f * PositiveExpected, 1e-3);
	CHECK_NEAR(TrackPositive.RightWheelOmega, PositiveExpected, 1e-3);
	CHECK_NEAR(8.0f * TrackPositive.LeftDriveOmega + 5.0f * TrackPositive.RightDriveOmega, 63.0f, 1e-2);

	// 完整履带对：负比 pivot
	const FTrackPairTrackOutcome TrackPivot = RunTrackPairTracks(false, 1.0f, -1.0f, 5.0f, 0.0f);
	CHECK(TrackPivot.bValid);
	const float PivotExpectedLeft = 40.0f / 13.0f;
	const float PivotExpectedRight = -40.0f / 13.0f;
	CHECK_NEAR(TrackPivot.LeftDriveOmega, PivotExpectedLeft, 1e-3);
	CHECK_NEAR(TrackPivot.RightDriveOmega, PivotExpectedRight, 1e-3);
	CHECK_NEAR(TrackPivot.LeftWheelOmega, 2.0f * PivotExpectedLeft, 1e-3);
	CHECK_NEAR(TrackPivot.RightWheelOmega, PivotExpectedRight, 1e-3);
	CHECK_NEAR(TrackPivot.RightDriveOmega, -TrackPivot.LeftDriveOmega, 1e-3);

	// 完整履带对：双系数 < 0.05 回退 1,1
	const FTrackPairTrackOutcome TrackFallback = RunTrackPairTracks(false, 0.01f, 0.02f, 5.0f, 2.0f);
	CHECK(TrackFallback.bValid);
	const float TrackFallbackExpected = 50.0f / 13.0f;
	CHECK_NEAR(TrackFallback.LeftDriveOmega, TrackFallbackExpected, 1e-3);
	CHECK_NEAR(TrackFallback.RightDriveOmega, TrackFallbackExpected, 1e-3);
	CHECK_NEAR(TrackFallback.LeftWheelOmega, 2.0f * TrackFallbackExpected, 1e-3);
	CHECK_NEAR(TrackFallback.RightWheelOmega, TrackFallbackExpected, 1e-3);
}

static void TestDifferentialSpeedRatioMode()
{
	// 单元设置与约束行
	auto DiffUnit = std::make_shared<FDifferential>(3, 10.0f, 0.5f);
	CHECK(!DiffUnit->IsSpeedRatioMode());
	CHECK_NEAR(DiffUnit->LimitedSlipRatio(), 1.4f, 1e-6);
	DiffUnit->SetOutputWeights({0.5f, 0.3f, 0.2f});
	FGraph UnitGraph;
	auto DiffNode = UnitGraph.AddNode(DiffUnit);
	auto DP = PortsOf(UnitGraph, DiffNode);
	FPortPayloads Payloads;
	Payloads.Rebuild(UnitGraph);
	const FUnitContext Context(DP, Payloads);
	const std::vector<FRotationalConstraint> StaticConstraints = DiffUnit->RotationalConstraints(Context);
	CHECK(StaticConstraints.size() == 3);
	if (StaticConstraints.size() == 3)
	{
		const FRotationalConstraint& Open = StaticConstraints[0];
		CHECK(Open.Kind == FRotationalConstraint::EKind::OpenDifferential);
		CHECK(Open.InputPort == FDifferential::INPUT_PORT);
		CHECK(Open.OutputPorts.size() == 3);
		if (Open.OutputPorts.size() == 3)
		{
			CHECK(Open.OutputPorts[0] == FDifferential::OutputPort(0));
			CHECK(Open.OutputPorts[1] == FDifferential::OutputPort(1));
			CHECK(Open.OutputPorts[2] == FDifferential::OutputPort(2));
		}
		CHECK(Open.Weights.size() == 3);
		if (Open.Weights.size() == 3)
		{
			CHECK_NEAR(Open.Weights[0], 0.5f, 1e-6);
			CHECK_NEAR(Open.Weights[1], 0.3f, 1e-6);
			CHECK_NEAR(Open.Weights[2], 0.2f, 1e-6);
		}
		CHECK(!Open.bSpeedRatioWeights);
		CHECK_NEAR(Open.LimitedSlipRatio, 1.4f, 1e-6);
		for (size_t Index = 1; Index < 3; ++Index)
		{
			const FRotationalConstraint& Lock = StaticConstraints[Index];
			CHECK(Lock.Kind == FRotationalConstraint::EKind::Friction);
			CHECK(Lock.PortA == FDifferential::OutputPort(0));
			CHECK(Lock.PortB.has_value());
			if (Lock.PortB.has_value()) { CHECK(*Lock.PortB == FDifferential::OutputPort(Index)); }
			CHECK_NEAR(Lock.MaxTorque, 10.0f, 1e-6);
		}
	}

	DiffUnit->SetSpeedRatioMode(true, 2.5f);
	CHECK(DiffUnit->IsSpeedRatioMode());
	CHECK(DiffUnit->SpeedRatioMode());
	CHECK_NEAR(DiffUnit->LimitedSlipRatio(), 2.5f, 1e-6);
	const std::vector<FRotationalConstraint> SpeedConstraints = DiffUnit->RotationalConstraints(Context);
	CHECK(SpeedConstraints.size() == 3);
	if (SpeedConstraints.size() == 3)
	{
		CHECK(SpeedConstraints[0].Kind == FRotationalConstraint::EKind::OpenDifferential);
		CHECK(SpeedConstraints[0].bSpeedRatioWeights);
		CHECK_NEAR(SpeedConstraints[0].LimitedSlipRatio, 2.5f, 1e-6);
	}
	DiffUnit->SetSpeedRatioMode(false);
	CHECK(!DiffUnit->IsSpeedRatioMode());
	CHECK_NEAR(DiffUnit->LimitedSlipRatio(), 1.4f, 1e-6);
	const std::vector<FRotationalConstraint> DisabledConstraints = DiffUnit->RotationalConstraints(Context);
	CHECK(DisabledConstraints.size() == 3);
	if (DisabledConstraints.size() == 3)
	{
		CHECK(!DisabledConstraints[0].bSpeedRatioWeights);
		CHECK_NEAR(DisabledConstraints[0].LimitedSlipRatio, 1.4f, 1e-6);
	}
	DiffUnit->SetSpeedRatioMode(true, std::nanf(""));
	CHECK_NEAR(DiffUnit->LimitedSlipRatio(), 1.4f, 1e-6);
	DiffUnit->SetSpeedRatioMode(true, std::numeric_limits<float>::infinity());
	CHECK_NEAR(DiffUnit->LimitedSlipRatio(), 1.4f, 1e-6);
	DiffUnit->SetSpeedRatioMode(true, 0.5f);
	CHECK_NEAR(DiffUnit->LimitedSlipRatio(), 0.5f, 1e-6);

	FDifferential NoOutputs(0, 10.0f, 0.5f);
	CHECK(NoOutputs.RotationalConstraints(Context).empty());

	// 默认静态权重保持旧结果
	const FDifferentialTestOutcome StaticEqualWeights = RunDifferentialSpeedBias(false, 1.4f, {}, 2.0f, 1.0f, 3.0f);
	CHECK(StaticEqualWeights.bValid);
	CHECK_NEAR(StaticEqualWeights.InputOmega, 2.0f, 1e-4);
	CHECK_NEAR(StaticEqualWeights.LeftOmega, 1.0f, 1e-4);
	CHECK_NEAR(StaticEqualWeights.RightOmega, 3.0f, 1e-4);

	// 速度比限滑：ratio=2 使 alpha=1，权重偏向慢轮（左轮），右轮保持不变
	const FDifferentialTestOutcome SpeedAlphaOne = RunDifferentialSpeedBias(true, 2.0f, {}, 2.0f, 1.0f, 3.0f);
	CHECK(SpeedAlphaOne.bValid);
	CHECK_NEAR(SpeedAlphaOne.InputOmega, 1.5f, 1e-4);
	CHECK_NEAR(SpeedAlphaOne.LeftOmega, 1.5f, 1e-4);
	CHECK_NEAR(SpeedAlphaOne.RightOmega, 3.0f, 1e-4);
	CHECK(SpeedAlphaOne.InputOmega < StaticEqualWeights.InputOmega);
	CHECK(SpeedAlphaOne.LeftOmega > StaticEqualWeights.LeftOmega);

	// ratio=5 使 alpha=0.5，基础权重与慢轮因子各半混合
	const FDifferentialTestOutcome SpeedHalfAlpha = RunDifferentialSpeedBias(true, 5.0f, {}, 2.0f, 1.0f, 3.0f);
	CHECK(SpeedHalfAlpha.bValid);
	CHECK_NEAR(SpeedHalfAlpha.InputOmega, 22.0f / 13.0f, 1e-4);
	CHECK_NEAR(SpeedHalfAlpha.LeftOmega, 16.0f / 13.0f, 1e-4);
	CHECK_NEAR(SpeedHalfAlpha.RightOmega, 40.0f / 13.0f, 1e-4);

	const std::vector<float> CustomWeights = {0.75f, 0.25f};
	const FDifferentialTestOutcome SpeedCustomBase = RunDifferentialSpeedBias(true, 5.0f, CustomWeights, 2.0f, 1.0f, 3.0f);
	CHECK(SpeedCustomBase.bValid);
	CHECK_NEAR(SpeedCustomBase.InputOmega, 30.0f / 19.0f, 1e-4);
	CHECK_NEAR(SpeedCustomBase.LeftOmega, 26.0f / 19.0f, 1e-4);
	CHECK_NEAR(SpeedCustomBase.RightOmega, 58.0f / 19.0f, 1e-4);

	// 输出速度相等时速度比权重回退基础权重，与静态模式一致
	const FDifferentialTestOutcome EqualSpeedStatic = RunDifferentialSpeedBias(false, 1.4f, CustomWeights, 4.0f, 0.0f, 0.0f);
	const FDifferentialTestOutcome EqualSpeedBias = RunDifferentialSpeedBias(true, 5.0f, CustomWeights, 4.0f, 0.0f, 0.0f);
	CHECK(EqualSpeedStatic.bValid);
	CHECK(EqualSpeedBias.bValid);
	CHECK_NEAR(EqualSpeedStatic.InputOmega, 20.0f / 13.0f, 1e-4);
	CHECK_NEAR(EqualSpeedStatic.LeftOmega, 24.0f / 13.0f, 1e-4);
	CHECK_NEAR(EqualSpeedStatic.RightOmega, 8.0f / 13.0f, 1e-4);
	CHECK_NEAR(EqualSpeedBias.InputOmega, EqualSpeedStatic.InputOmega, 1e-6);
	CHECK_NEAR(EqualSpeedBias.LeftOmega, EqualSpeedStatic.LeftOmega, 1e-6);
	CHECK_NEAR(EqualSpeedBias.RightOmega, EqualSpeedStatic.RightOmega, 1e-6);

	// 限滑比 <= 1 时回退基础权重
	const FDifferentialTestOutcome InvalidRatio = RunDifferentialSpeedBias(true, 1.0f, {}, 2.0f, 1.0f, 3.0f);
	CHECK(InvalidRatio.bValid);
	CHECK_NEAR(InvalidRatio.InputOmega, StaticEqualWeights.InputOmega, 1e-6);
	CHECK_NEAR(InvalidRatio.LeftOmega, StaticEqualWeights.LeftOmega, 1e-6);
	CHECK_NEAR(InvalidRatio.RightOmega, StaticEqualWeights.RightOmega, 1e-6);
}

static void TestImplicitIslandSolver()
{
	// 开关默认关闭、可启用且 Fork 保留
	{
		FGraph Graph;
		auto Rotor = Graph.AddNode(std::make_shared<FRotor>(1.0f, 0.0f));
		auto RP = PortsOf(Graph, Rotor);
		(void)RP;
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		if (Sim)
		{
			CHECK(!Sim->IsImplicitIslandSolveEnabled());
			Sim->SetImplicitIslandSolveEnabled(true);
			CHECK(Sim->IsImplicitIslandSolveEnabled());
			auto Fork = Sim->ForkTopology();
			CHECK(Fork != nullptr);
			if (Fork) { CHECK(Fork->IsImplicitIslandSolveEnabled()); }
			Sim->SetImplicitIslandSolveEnabled(false);
			CHECK(!Sim->IsImplicitIslandSolveEnabled());
		}
	}

	// 发动机 + 齿轮 + 车轮：隐式与 PGS 均匹配解析解且一致
	{
		const FGearStepOutcome Pgs = RunGearScenario(false);
		const FGearStepOutcome Implicit = RunGearScenario(true);
		const FGearStepOutcome ImplicitRepeat = RunGearScenario(true);
		CHECK(Pgs.bValid && Implicit.bValid && ImplicitRepeat.bValid);
		const float ExpectedEngine = 100.0f * 0.01f / 1.7f;
		const float ExpectedWheel = 0.5f * ExpectedEngine;
		CHECK_NEAR(Pgs.EngineOmega, ExpectedEngine, 1e-4);
		CHECK_NEAR(Pgs.WheelOmega, ExpectedWheel, 1e-4);
		CHECK_NEAR(Implicit.EngineOmega, ExpectedEngine, 1e-4);
		CHECK_NEAR(Implicit.WheelOmega, ExpectedWheel, 1e-4);
		CHECK_NEAR(Implicit.EngineOmega, Pgs.EngineOmega, 1e-6);
		CHECK_NEAR(Implicit.WheelOmega, Pgs.WheelOmega, 1e-6);
		CHECK_NEAR(Implicit.EngineOmega, ImplicitRepeat.EngineOmega, 1e-6);
		CHECK_NEAR(Implicit.WheelOmega, ImplicitRepeat.WheelOmega, 1e-6);
		CHECK_NEAR(Implicit.WheelOmega, 0.5f * Implicit.EngineOmega, 1e-5);
	}

	// 两惯量 + 离合：粘着与滑移解析解、守恒、确定性与 PGS/隐式对照
	{
		const FClutchStepOutcome StickPgs = RunClutchScenario(1000.0f, 1.0f, 4.0f, 0.0f, false);
		const FClutchStepOutcome StickImplicit = RunClutchScenario(1000.0f, 1.0f, 4.0f, 0.0f, true);
		const FClutchStepOutcome StickImplicitRepeat = RunClutchScenario(1000.0f, 1.0f, 4.0f, 0.0f, true);
		CHECK(StickPgs.bValid && StickImplicit.bValid && StickImplicitRepeat.bValid);
		const float StickExpected = 8.0f / 6.0f;
		CHECK_NEAR(StickPgs.OmegaA, StickExpected, 1e-4);
		CHECK_NEAR(StickPgs.OmegaB, StickExpected, 1e-4);
		CHECK_NEAR(StickImplicit.OmegaA, StickExpected, 1e-4);
		CHECK_NEAR(StickImplicit.OmegaB, StickExpected, 1e-4);
		CHECK_NEAR(StickImplicit.OmegaA, StickPgs.OmegaA, 1e-5);
		CHECK_NEAR(StickImplicit.OmegaB, StickPgs.OmegaB, 1e-5);
		CHECK_NEAR(StickImplicit.OmegaA, StickImplicitRepeat.OmegaA, 1e-6);
		CHECK_NEAR(StickImplicit.OmegaB, StickImplicitRepeat.OmegaB, 1e-6);
		CHECK_NEAR(2.0f * StickImplicit.OmegaA + 4.0f * StickImplicit.OmegaB, 8.0f, 1e-4);

		// 小离合容量：达到摩擦上界，发生滑移
		const FClutchStepOutcome SlipPgs = RunClutchScenario(0.5f, 1.0f, 4.0f, 0.0f, false);
		const FClutchStepOutcome SlipImplicit = RunClutchScenario(0.5f, 1.0f, 4.0f, 0.0f, true);
		const FClutchStepOutcome SlipImplicitRepeat = RunClutchScenario(0.5f, 1.0f, 4.0f, 0.0f, true);
		CHECK(SlipPgs.bValid && SlipImplicit.bValid && SlipImplicitRepeat.bValid);
		const float SlipExpectedA = 4.0f - 0.0025f;
		const float SlipExpectedB = 0.00125f;
		CHECK_NEAR(SlipPgs.OmegaA, SlipExpectedA, 1e-4);
		CHECK_NEAR(SlipPgs.OmegaB, SlipExpectedB, 1e-4);
		CHECK_NEAR(SlipImplicit.OmegaA, SlipExpectedA, 1e-4);
		CHECK_NEAR(SlipImplicit.OmegaB, SlipExpectedB, 1e-4);
		CHECK_NEAR(SlipImplicit.OmegaA, SlipPgs.OmegaA, 1e-5);
		CHECK_NEAR(SlipImplicit.OmegaB, SlipPgs.OmegaB, 1e-5);
		CHECK_NEAR(SlipImplicit.OmegaA, SlipImplicitRepeat.OmegaA, 1e-6);
		CHECK_NEAR(SlipImplicit.OmegaB, SlipImplicitRepeat.OmegaB, 1e-6);
		CHECK_NEAR(2.0f * SlipImplicit.OmegaA + 4.0f * SlipImplicit.OmegaB, 8.0f, 1e-4);

		// 离合分离：无约束，两端各自保持
		const FClutchStepOutcome OpenPgs = RunClutchScenario(1000.0f, 0.0f, 4.0f, 0.0f, false);
		const FClutchStepOutcome OpenImplicit = RunClutchScenario(1000.0f, 0.0f, 4.0f, 0.0f, true);
		CHECK(OpenPgs.bValid && OpenImplicit.bValid);
		CHECK_NEAR(OpenPgs.OmegaA, 4.0f, 1e-5);
		CHECK_NEAR(OpenPgs.OmegaB, 0.0f, 1e-5);
		CHECK_NEAR(OpenImplicit.OmegaA, 4.0f, 1e-5);
		CHECK_NEAR(OpenImplicit.OmegaB, 0.0f, 1e-5);
	}

	// 履带对比例约束在隐式模式下与 PGS/解析解一致且确定性
	{
		const FTrackPairTrackOutcome PositivePgs = RunTrackPairTracks(false, 1.0f, 1.0f, 6.0f, 3.0f);
		const FTrackPairTrackOutcome PositiveImplicit = RunTrackPairTracks(true, 1.0f, 1.0f, 6.0f, 3.0f);
		const FTrackPairTrackOutcome PositiveImplicitRepeat = RunTrackPairTracks(true, 1.0f, 1.0f, 6.0f, 3.0f);
		CHECK(PositivePgs.bValid && PositiveImplicit.bValid && PositiveImplicitRepeat.bValid);
		const float PositiveExpected = 63.0f / 13.0f;
		CHECK_NEAR(PositiveImplicit.LeftDriveOmega, PositiveExpected, 1e-3);
		CHECK_NEAR(PositiveImplicit.RightDriveOmega, PositiveExpected, 1e-3);
		CHECK_NEAR(PositiveImplicit.LeftWheelOmega, 2.0f * PositiveExpected, 1e-3);
		CHECK_NEAR(PositiveImplicit.RightWheelOmega, PositiveExpected, 1e-3);
		CHECK_NEAR(PositiveImplicit.LeftDriveOmega, PositivePgs.LeftDriveOmega, 1e-4);
		CHECK_NEAR(PositiveImplicit.RightDriveOmega, PositivePgs.RightDriveOmega, 1e-4);
		CHECK_NEAR(PositiveImplicit.LeftWheelOmega, PositivePgs.LeftWheelOmega, 1e-4);
		CHECK_NEAR(PositiveImplicit.RightWheelOmega, PositivePgs.RightWheelOmega, 1e-4);
		CHECK_NEAR(PositiveImplicit.LeftDriveOmega, PositiveImplicitRepeat.LeftDriveOmega, 1e-6);
		CHECK_NEAR(PositiveImplicit.RightDriveOmega, PositiveImplicitRepeat.RightDriveOmega, 1e-6);

		const FTrackPairTrackOutcome PivotPgs = RunTrackPairTracks(false, 1.0f, -1.0f, 5.0f, 0.0f);
		const FTrackPairTrackOutcome PivotImplicit = RunTrackPairTracks(true, 1.0f, -1.0f, 5.0f, 0.0f);
		CHECK(PivotPgs.bValid && PivotImplicit.bValid);
		const float PivotExpectedLeft = 40.0f / 13.0f;
		const float PivotExpectedRight = -40.0f / 13.0f;
		CHECK_NEAR(PivotImplicit.LeftDriveOmega, PivotExpectedLeft, 1e-3);
		CHECK_NEAR(PivotImplicit.RightDriveOmega, PivotExpectedRight, 1e-3);
		CHECK_NEAR(PivotImplicit.LeftWheelOmega, 2.0f * PivotExpectedLeft, 1e-3);
		CHECK_NEAR(PivotImplicit.RightWheelOmega, PivotExpectedRight, 1e-3);
		CHECK_NEAR(PivotImplicit.LeftDriveOmega, PivotPgs.LeftDriveOmega, 1e-4);
		CHECK_NEAR(PivotImplicit.RightDriveOmega, PivotPgs.RightDriveOmega, 1e-4);
		CHECK_NEAR(PivotImplicit.RightDriveOmega, -PivotImplicit.LeftDriveOmega, 1e-4);
	}

	// 零惯量/空约束岛在隐式开关下不崩溃且保持有限
	{
		FGraph Graph;
		auto Rotor = Graph.AddNode(std::make_shared<FRotor>(0.0f, 0.0f));
		auto RP = PortsOf(Graph, Rotor);
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		if (Sim)
		{
			Sim->SetImplicitIslandSolveEnabled(true);
			CHECK(Sim->WriteOmega(RP[0], 2.0f));
			CHECK(Sim->Step(0.01f));
			float Value = 0.0f;
			CHECK(Sim->ReadOmega(RP[0], Value));
			CHECK(std::isfinite(Value));
		}
	}
}

namespace
{
	struct CirrovaPersistTrackSim
	{
		std::unique_ptr<FSimulator> Sim;
		std::vector<FPortId> RotationalPorts;
	};

	static CirrovaPersistTrackSim CirrovaPersistBuildTrackSim()
	{
		CirrovaPersistTrackSim Out;
		FGraph Graph;
		auto PairNode = Graph.AddNode(std::make_shared<FTrackPair>());
		auto LeftTrackObject = std::make_shared<FTrack>(std::vector<float>{2.0f}, 4.0f, 200.0f);
		auto RightTrackObject = std::make_shared<FTrack>(std::vector<float>{1.0f}, 4.0f, 200.0f);
		auto LeftTrackNode = Graph.AddNode(LeftTrackObject);
		auto RightTrackNode = Graph.AddNode(RightTrackObject);
		auto LeftWheelNode = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
		auto RightWheelNode = Graph.AddNode(std::make_shared<FWheel>(1.0f, 0.0f, 0.3f));
		auto PP = PortsOf(Graph, PairNode);
		auto LTP = PortsOf(Graph, LeftTrackNode);
		auto RTP = PortsOf(Graph, RightTrackNode);
		auto LWP = PortsOf(Graph, LeftWheelNode);
		auto RWP = PortsOf(Graph, RightWheelNode);
		CHECK(Graph.Connect(PP[FTrackPair::LEFT_DRIVE], LTP[FTrack::DRIVE_PORT]));
		CHECK(Graph.Connect(PP[FTrackPair::RIGHT_DRIVE], RTP[FTrack::DRIVE_PORT]));
		CHECK(Graph.Connect(LTP[FTrack::WheelPort(0)], LWP[FWheel::SHAFT_PORT]));
		CHECK(Graph.Connect(RTP[FTrack::WheelPort(0)], RWP[FWheel::SHAFT_PORT]));
		Out.Sim = FSimulator::Create(std::move(Graph));
		if (!Out.Sim) { return Out; }

		CHECK(Out.Sim->WriteSignal(PP[FTrackPair::LEFT_RATIO], 1.0f));
		CHECK(Out.Sim->WriteSignal(PP[FTrackPair::RIGHT_RATIO], 1.0f));
		CHECK(Out.Sim->WriteSignal(LTP[LeftTrackObject->BrakePort()], 0.5f));
		CHECK(Out.Sim->WriteSignal(RTP[RightTrackObject->BrakePort()], 0.5f));
		CHECK(Out.Sim->WriteOmega(PP[FTrackPair::LEFT_DRIVE], 6.0f));
		CHECK(Out.Sim->WriteOmega(PP[FTrackPair::RIGHT_DRIVE], 3.0f));
		CHECK(Out.Sim->WriteOmega(LTP[FTrack::DRIVE_PORT], 6.0f));
		CHECK(Out.Sim->WriteOmega(RTP[FTrack::DRIVE_PORT], 3.0f));
		CHECK(Out.Sim->WriteOmega(LTP[FTrack::WheelPort(0)], 12.0f));
		CHECK(Out.Sim->WriteOmega(RTP[FTrack::WheelPort(0)], 3.0f));
		CHECK(Out.Sim->WriteOmega(LWP[FWheel::SHAFT_PORT], 12.0f));
		CHECK(Out.Sim->WriteOmega(RWP[FWheel::SHAFT_PORT], 3.0f));

		for (const FPortId Port : Out.Sim->Graph().PortIds())
		{
			const FPort* Entry = Out.Sim->Graph().GetPort(Port);
			if (Entry && Entry->Desc.Domain == EDomain::Rotational1D)
			{
				Out.RotationalPorts.push_back(Port);
			}
		}
		return Out;
	}

	static std::vector<float> CirrovaPersistReadOmegas(const FSimulator& Sim, const std::vector<FPortId>& Ports)
	{
		std::vector<float> Values;
		Values.reserve(Ports.size());
		for (const FPortId Port : Ports)
		{
			const FPortPayload* Payload = Sim.Payloads().Find(Port);
			Values.push_back(Payload && Payload->Domain == EDomain::Rotational1D ? Payload->AngularVelocity : 0.0f);
		}
		return Values;
	}

	static bool CirrovaPersistSolverRowsEqual(
		const FCirrovaSolverPersistentState& A,
		const FCirrovaSolverPersistentState& B)
	{
		if (A.Version != B.Version || A.Rows.size() != B.Rows.size()) { return false; }
		for (size_t Index = 0; Index < A.Rows.size(); ++Index)
		{
			if (A.Rows[Index].Key != B.Rows[Index].Key) { return false; }
			if (A.Rows[Index].Flags != B.Rows[Index].Flags) { return false; }
			if (std::fabs(static_cast<double>(A.Rows[Index].AccumulatedImpulse)
				- static_cast<double>(B.Rows[Index].AccumulatedImpulse)) > 1e-6)
			{
				return false;
			}
		}
		return true;
	}

	static bool CirrovaPersistWheelSlotsEqual(
		const TArray<FCirrovaWheelFrictionPersistentSlot>& A,
		const TArray<FCirrovaWheelFrictionPersistentSlot>& B)
	{
		if (A.Num() != B.Num()) { return false; }
		for (int32 Index = 0; Index < A.Num(); ++Index)
		{
			const FCirrovaWheelFrictionPersistentSlot& L = A[Index];
			const FCirrovaWheelFrictionPersistentSlot& R = B[Index];
			if (L.OwnerId != R.OwnerId || L.GroupKey != R.GroupKey || L.SlotOrdinal != R.SlotOrdinal) { return false; }
			if (L.GroupFlags != R.GroupFlags) { return false; }
			const float LeftValues[] = {
				L.AccumulatedLongitudinal, L.AccumulatedLateral, L.AccumulatedTireAngularImpulse,
				L.AccumulatedBrakeAngularImpulse, L.WarmStartLateralImpulse,
				L.LastAccumulatedLongitudinal, L.LastAccumulatedLateral,
				L.LastMaxLongitudinalImpulse, L.LastMaxLateralImpulse,
				L.LocalOmega, L.WheelInverseMass, L.MaxLongitudinalImpulse,
				L.MaxLateralImpulse, L.MaxBrakeAngularImpulse,
				L.GroupOmega, L.GroupInertiaKgCm2, L.GroupAccumulatedBrakeAngularImpulse,
				L.GroupMaxBrakeAngularImpulse, L.GroupStepAngularImpulseKgCm2s,
			};
			const float RightValues[] = {
				R.AccumulatedLongitudinal, R.AccumulatedLateral, R.AccumulatedTireAngularImpulse,
				R.AccumulatedBrakeAngularImpulse, R.WarmStartLateralImpulse,
				R.LastAccumulatedLongitudinal, R.LastAccumulatedLateral,
				R.LastMaxLongitudinalImpulse, R.LastMaxLateralImpulse,
				R.LocalOmega, R.WheelInverseMass, R.MaxLongitudinalImpulse,
				R.MaxLateralImpulse, R.MaxBrakeAngularImpulse,
				R.GroupOmega, R.GroupInertiaKgCm2, R.GroupAccumulatedBrakeAngularImpulse,
				R.GroupMaxBrakeAngularImpulse, R.GroupStepAngularImpulseKgCm2s,
			};
			const int32 ValueCount = static_cast<int32>(sizeof(LeftValues) / sizeof(LeftValues[0]));
			for (int32 ValueIndex = 0; ValueIndex < ValueCount; ++ValueIndex)
			{
				if (std::fabs(static_cast<double>(LeftValues[ValueIndex]) - static_cast<double>(RightValues[ValueIndex])) > 1e-6)
				{
					return false;
				}
			}
		}
		return true;
	}

	static const FCirrovaWheelFrictionPersistentSlot* CirrovaPersistFindWheelSlot(
		const TArray<FCirrovaWheelFrictionPersistentSlot>& Slots,
		const int32 OwnerId,
		const int32 GroupKey,
		const int32 SlotOrdinal)
	{
		for (const FCirrovaWheelFrictionPersistentSlot& Slot : Slots)
		{
			if (Slot.OwnerId == OwnerId && Slot.GroupKey == GroupKey && Slot.SlotOrdinal == SlotOrdinal)
			{
				return &Slot;
			}
		}
		return nullptr;
	}
}

static void TestSolverPersistentState()
{
	// 履带比例约束与履带制动端口：行状态往返、键稳定、恢复后继续推进与基准一致
	{
		CirrovaPersistTrackSim Built = CirrovaPersistBuildTrackSim();
		CHECK(Built.Sim != nullptr);
		if (Built.Sim)
		{
			CHECK(!Built.RotationalPorts.empty());
			CHECK(Built.Sim->Step(0.01f));
			FCirrovaSolverPersistentState Saved;
			Built.Sim->CapturePersistentState(Saved);
			CHECK(Saved.Version == 1);
			CHECK(Saved.Rows.size() >= 3);

			CHECK(Built.Sim->Step(0.01f));
			FCirrovaSolverPersistentState Next;
			Built.Sim->CapturePersistentState(Next);
			CHECK(Next.Rows.size() == Saved.Rows.size());
			bool bSameKeys = Next.Rows.size() == Saved.Rows.size();
			for (size_t Index = 0; bSameKeys && Index < Saved.Rows.size(); ++Index)
			{
				bSameKeys = Next.Rows[Index].Key == Saved.Rows[Index].Key;
			}
			CHECK(bSameKeys);

			CHECK(Built.Sim->RestorePersistentState(Saved));
			FCirrovaSolverPersistentState Restored;
			Built.Sim->CapturePersistentState(Restored);
			CHECK(CirrovaPersistSolverRowsEqual(Saved, Restored));

			CirrovaPersistTrackSim Baseline = CirrovaPersistBuildTrackSim();
			CirrovaPersistTrackSim Trial = CirrovaPersistBuildTrackSim();
			CHECK(Baseline.Sim != nullptr && Trial.Sim != nullptr);
			if (Baseline.Sim && Trial.Sim)
			{
				CHECK(Baseline.RotationalPorts.size() == Trial.RotationalPorts.size());
				for (int32 Index = 0; Index < 2; ++Index)
				{
					CHECK(Baseline.Sim->Step(0.01f));
					CHECK(Trial.Sim->Step(0.01f));
				}
				FCirrovaSolverPersistentState StateAtK;
				Baseline.Sim->CapturePersistentState(StateAtK);
				const std::vector<float> OmegaAtK = CirrovaPersistReadOmegas(*Baseline.Sim, Baseline.RotationalPorts);

				for (int32 Index = 0; Index < 3; ++Index) { CHECK(Trial.Sim->Step(0.01f)); }
				for (size_t Index = 0; Index < OmegaAtK.size() && Index < Trial.RotationalPorts.size(); ++Index)
				{
					CHECK(Trial.Sim->WriteOmega(Trial.RotationalPorts[Index], OmegaAtK[Index]));
				}
				CHECK(Trial.Sim->RestorePersistentState(StateAtK));

				for (int32 Index = 0; Index < 3; ++Index)
				{
					CHECK(Baseline.Sim->Step(0.01f));
					CHECK(Trial.Sim->Step(0.01f));
				}
				const std::vector<float> OmegaBase = CirrovaPersistReadOmegas(*Baseline.Sim, Baseline.RotationalPorts);
				const std::vector<float> OmegaTrial = CirrovaPersistReadOmegas(*Trial.Sim, Trial.RotationalPorts);
				CHECK(OmegaBase.size() == OmegaTrial.size());
				for (size_t Index = 0; Index < OmegaBase.size() && Index < OmegaTrial.size(); ++Index)
				{
					CHECK_NEAR(OmegaBase[Index], OmegaTrial[Index], 1e-5);
				}
			}
		}
	}

	// 隐式求解 active-set 标志捕获与非法状态拒绝/无部分写入
	{
		FGraph Graph;
		auto ANode = Graph.AddNode(std::make_shared<FRotor>(2.0f, 0.0f));
		auto BNode = Graph.AddNode(std::make_shared<FRotor>(4.0f, 0.0f));
		auto CNode = Graph.AddNode(std::make_shared<FClutch>(1000.0f, 0.0f));
		auto AP = PortsOf(Graph, ANode);
		auto BP = PortsOf(Graph, BNode);
		auto CP = PortsOf(Graph, CNode);
		CHECK(Graph.Connect(AP[0], CP[FClutch::INPUT_PORT]));
		CHECK(Graph.Connect(CP[FClutch::OUTPUT_PORT], BP[0]));
		auto Sim = FSimulator::Create(std::move(Graph));
		CHECK(Sim != nullptr);
		if (!Sim) { return; }

		Sim->SetImplicitIslandSolveEnabled(true);
		CHECK(Sim->WriteSignal(CP[FClutch::ENGAGE_PORT], 1.0f));
		CHECK(Sim->WriteOmega(AP[0], 4.0f));
		CHECK(Sim->WriteOmega(CP[FClutch::INPUT_PORT], 4.0f));
		CHECK(Sim->WriteOmega(CP[FClutch::OUTPUT_PORT], 0.0f));
		CHECK(Sim->WriteOmega(BP[0], 0.0f));
		CHECK(Sim->Step(0.01f));

		FCirrovaSolverPersistentState ImplicitState;
		Sim->CapturePersistentState(ImplicitState);
		CHECK(ImplicitState.Version == 1);
		CHECK(!ImplicitState.Rows.empty());
		bool bHasActive = false;
		for (const FCirrovaSolverPersistentRow& Row : ImplicitState.Rows)
		{
			if ((Row.Flags & static_cast<int32>(ECirrovaSolverRowFlags::Active)) != 0) { bHasActive = true; }
		}
		CHECK(bHasActive);
		CHECK(Sim->RestorePersistentState(ImplicitState));

		FCirrovaSolverPersistentState Base;
		Sim->CapturePersistentState(Base);
		CHECK(CirrovaPersistSolverRowsEqual(ImplicitState, Base));

		const auto ExpectReject = [&Sim, &Base](const FCirrovaSolverPersistentState& Bad)
		{
			CHECK(!Sim->RestorePersistentState(Bad));
			FCirrovaSolverPersistentState After;
			Sim->CapturePersistentState(After);
			CHECK(CirrovaPersistSolverRowsEqual(Base, After));
		};
		CHECK(!Base.Rows.empty());
		if (!Base.Rows.empty())
		{
			{ FCirrovaSolverPersistentState Bad = Base; Bad.Version = 2; ExpectReject(Bad); }
			{ FCirrovaSolverPersistentState Bad = Base; Bad.Rows[0].AccumulatedImpulse = std::numeric_limits<float>::quiet_NaN(); ExpectReject(Bad); }
			{ FCirrovaSolverPersistentState Bad = Base; Bad.Rows[0].AccumulatedImpulse = std::numeric_limits<float>::infinity(); ExpectReject(Bad); }
			{ FCirrovaSolverPersistentState Bad = Base; Bad.Rows[0].Flags = 0x100; ExpectReject(Bad); }
			{ FCirrovaSolverPersistentState Bad = Base; Bad.Rows[0].Key ^= 0x1u; ExpectReject(Bad); }
			{ FCirrovaSolverPersistentState Bad = Base; Bad.Rows.pop_back(); ExpectReject(Bad); }
			{ FCirrovaSolverPersistentState Bad = Base; Bad.Rows.push_back(FCirrovaSolverPersistentRow()); ExpectReject(Bad); }
			{
				FCirrovaSolverPersistentState Bad = Base;
				Bad.Rows.assign(
					FCirrovaSolverPersistentState::MaxPersistentRows + 1,
					FCirrovaSolverPersistentRow());
				ExpectReject(Bad);
			}
			{
				FCirrovaSolverPersistentState Bad = Base;
				Bad.Rows[0].AccumulatedImpulse = 123.0f;
				Bad.Rows.back().AccumulatedImpulse = std::numeric_limits<float>::quiet_NaN();
				ExpectReject(Bad);
			}
		}
		else
		{
			FCirrovaSolverPersistentState Bad = Base;
			Bad.Rows.assign(
				FCirrovaSolverPersistentState::MaxPersistentRows + 1,
				FCirrovaSolverPersistentRow());
			ExpectReject(Bad);
		}
	}
}

static void TestWheelFrictionPersistentState()
{
	FCirrovaWheelFrictionConstraints Container;
	const int32 SlotA = Container.AcquireConstraint(nullptr, 7);
	const int32 SlotB = Container.AcquireConstraint(nullptr, 7);
	const int32 SlotC = Container.AcquireConstraint(nullptr, 9);
	CHECK(SlotA != INDEX_NONE && SlotB != INDEX_NONE && SlotC != INDEX_NONE);
	CHECK(SlotA != SlotB && SlotB != SlotC && SlotA != SlotC);

	FCirrovaWheelFrictionSettings GroupSettings;
	GroupSettings.GroupKey = 3;
	GroupSettings.GroupInertiaKgCm2 = 50.0f;
	GroupSettings.bGroupOwnsBrake = true;
	GroupSettings.WheelRadiusCm = 35.0f;
	GroupSettings.WheelInertiaKgCm2 = 10.0f;
	GroupSettings.BrakeTorqueCapacity = 100.0f;
	GroupSettings.LongitudinalForceLimit = 2000.0f;
	GroupSettings.LateralForceLimit = 1800.0f;
	Container.SetSettings(SlotA, GroupSettings);
	Container.SetSettings(SlotB, GroupSettings);

	FCirrovaWheelFrictionSettings SingleSettings;
	SingleSettings.GroupKey = -1;
	SingleSettings.WheelRadiusCm = 30.0f;
	SingleSettings.WheelInertiaKgCm2 = 8.0f;
	SingleSettings.BrakeTorqueCapacity = 60.0f;
	SingleSettings.LongitudinalForceLimit = 1500.0f;
	SingleSettings.LateralForceLimit = 1200.0f;
	Container.SetSettings(SlotC, SingleSettings);

	TArray<FCirrovaWheelFrictionPersistentSlot> Captured;
	Container.CapturePersistentState(8, Captured);
	CHECK(Captured.Num() == 3);
	if (Captured.Num() == 3)
	{
		CHECK(Captured[0].OwnerId == 7 && Captured[0].GroupKey == 3 && Captured[0].SlotOrdinal == 0);
		CHECK(Captured[1].OwnerId == 7 && Captured[1].GroupKey == 3 && Captured[1].SlotOrdinal == 1);
		CHECK(Captured[2].OwnerId == 9 && Captured[2].GroupKey == -1 && Captured[2].SlotOrdinal == 0);

		for (int32 Index = 0; Index < Captured.Num(); ++Index)
		{
			FCirrovaWheelFrictionPersistentSlot& Slot = Captured[Index];
			Slot.AccumulatedLongitudinal = 11.0f + static_cast<float>(Index);
			Slot.AccumulatedLateral = -6.5f - static_cast<float>(Index);
			Slot.AccumulatedTireAngularImpulse = 21.0f + static_cast<float>(Index);
			Slot.AccumulatedBrakeAngularImpulse = 3.25f + static_cast<float>(Index);
			Slot.WarmStartLateralImpulse = 30.0f;
			Slot.LastAccumulatedLongitudinal = 4.0f;
			Slot.LastAccumulatedLateral = -2.0f;
			Slot.LastMaxLongitudinalImpulse = 20.0f;
			Slot.LastMaxLateralImpulse = 18.0f;
			Slot.LocalOmega = 2.5f;
			Slot.WheelInverseMass = 0.02f;
			Slot.MaxLongitudinalImpulse = 20.0f;
			Slot.MaxLateralImpulse = 20.0f;
			Slot.MaxBrakeAngularImpulse = 4.0f;
			if (Slot.GroupKey >= 0)
			{
				Slot.GroupOmega = 1.75f;
				Slot.GroupInertiaKgCm2 = 55.0f;
				Slot.GroupAccumulatedBrakeAngularImpulse = 1.25f;
				Slot.GroupMaxBrakeAngularImpulse = 4.5f;
				Slot.GroupStepAngularImpulseKgCm2s = 9.5f;
				Slot.GroupFlags = static_cast<int32>(ECirrovaWheelFrictionPersistentGroupFlags::Held)
					| static_cast<int32>(ECirrovaWheelFrictionPersistentGroupFlags::Initialized);
			}
		}

		CHECK(Container.RestorePersistentState(Captured));
		TArray<FCirrovaWheelFrictionPersistentSlot> Recaptured;
		Container.CapturePersistentState(8, Recaptured);
		CHECK(CirrovaPersistWheelSlotsEqual(Captured, Recaptured));
		CHECK(Recaptured.Num() == 3);
		if (Recaptured.Num() != 3) { return; }

		const auto ExpectWheelReject = [&Container, &Recaptured](const TArray<FCirrovaWheelFrictionPersistentSlot>& Bad)
		{
			CHECK(!Container.RestorePersistentState(Bad));
			TArray<FCirrovaWheelFrictionPersistentSlot> After;
			Container.CapturePersistentState(8, After);
			CHECK(CirrovaPersistWheelSlotsEqual(Recaptured, After));
		};
		{
			TArray<FCirrovaWheelFrictionPersistentSlot> Bad = Recaptured;
			Bad[0].AccumulatedLateral = std::numeric_limits<float>::quiet_NaN();
			ExpectWheelReject(Bad);
		}
		{
			TArray<FCirrovaWheelFrictionPersistentSlot> Bad = Recaptured;
			Bad[1].WarmStartLateralImpulse = std::numeric_limits<float>::infinity();
			ExpectWheelReject(Bad);
		}
		{
			TArray<FCirrovaWheelFrictionPersistentSlot> Bad = Recaptured;
			Bad[0].WheelInverseMass = -0.1f;
			ExpectWheelReject(Bad);
		}
		{
			TArray<FCirrovaWheelFrictionPersistentSlot> Bad = Recaptured;
			Bad[0].MaxLateralImpulse = -1.0f;
			ExpectWheelReject(Bad);
		}
		{
			TArray<FCirrovaWheelFrictionPersistentSlot> Bad = Recaptured;
			Bad[0].GroupInertiaKgCm2 = -1.0f;
			ExpectWheelReject(Bad);
		}
		{
			TArray<FCirrovaWheelFrictionPersistentSlot> Bad = Recaptured;
			Bad[0].GroupFlags = 0x100;
			ExpectWheelReject(Bad);
		}
		{
			TArray<FCirrovaWheelFrictionPersistentSlot> Bad = Recaptured;
			Bad[0].OwnerId = 12345;
			ExpectWheelReject(Bad);
		}
		{
			TArray<FCirrovaWheelFrictionPersistentSlot> Bad = Recaptured;
			Bad[0].SlotOrdinal = 9;
			ExpectWheelReject(Bad);
		}
		{
			TArray<FCirrovaWheelFrictionPersistentSlot> Bad = Recaptured;
			Bad[1].SlotOrdinal = Bad[0].SlotOrdinal;
			ExpectWheelReject(Bad);
		}
		{
			TArray<FCirrovaWheelFrictionPersistentSlot> Bad = Recaptured;
			const FCirrovaWheelFrictionPersistentSlot Duplicate = Bad[0];
			Bad.Add(Duplicate);
			ExpectWheelReject(Bad);
		}
		{
			TArray<FCirrovaWheelFrictionPersistentSlot> Bad;
			Bad.SetNum(FCirrovaWheelFrictionPersistentState::MaxPersistentSlots + 1);
			ExpectWheelReject(Bad);
		}
		{
			TArray<FCirrovaWheelFrictionPersistentSlot> Bad = Recaptured;
			Bad[0].AccumulatedLongitudinal = 77.0f;
			Bad[2].AccumulatedLateral = std::numeric_limits<float>::quiet_NaN();
			ExpectWheelReject(Bad);
		}

		// warm start 首步输入：恢复后的 WarmStart/MaxLateral 与基准计算一致。
		const float BaselineWarmStart = FCirrovaWheelFrictionConstraints::ComputeWarmStartLateralImpulse(
			Recaptured[0].WarmStartLateralImpulse,
			Recaptured[0].MaxLateralImpulse);
		CHECK_NEAR(BaselineWarmStart, 15.0f, 1e-6);
		CHECK_NEAR(FCirrovaWheelFrictionConstraints::ComputeWarmStartLateralImpulse(
			std::numeric_limits<float>::quiet_NaN(), 20.0f), 0.0f, 1e-6);

		FCirrovaWheelFrictionConstraints Fresh;
		const int32 FreshA = Fresh.AcquireConstraint(nullptr, 7);
		const int32 FreshB = Fresh.AcquireConstraint(nullptr, 7);
		CHECK(FreshA != INDEX_NONE && FreshB != INDEX_NONE);
		Fresh.SetSettings(FreshA, GroupSettings);
		Fresh.SetSettings(FreshB, GroupSettings);
		TArray<FCirrovaWheelFrictionPersistentSlot> GroupOnly;
		for (const FCirrovaWheelFrictionPersistentSlot& Slot : Recaptured)
		{
			if (Slot.OwnerId == 7 && Slot.GroupKey == 3) { GroupOnly.Add(Slot); }
		}
		CHECK(GroupOnly.Num() == 2);
		CHECK(Fresh.RestorePersistentState(GroupOnly));
		TArray<FCirrovaWheelFrictionPersistentSlot> FreshCaptured;
		Fresh.CapturePersistentState(8, FreshCaptured);
		CHECK(CirrovaPersistWheelSlotsEqual(GroupOnly, FreshCaptured));
		CHECK(FreshCaptured.Num() == 2);
		if (FreshCaptured.Num() == 2)
		{
			const float RestoredWarmStart = FCirrovaWheelFrictionConstraints::ComputeWarmStartLateralImpulse(
				FreshCaptured[0].WarmStartLateralImpulse,
				FreshCaptured[0].MaxLateralImpulse);
			CHECK_NEAR(RestoredWarmStart, BaselineWarmStart, 1e-6);
		}

		// MaxSlots 截断与 0 上限
		TArray<FCirrovaWheelFrictionPersistentSlot> Capped;
		Container.CapturePersistentState(1, Capped);
		CHECK(Capped.Num() == 1);
		if (Capped.Num() == 1)
		{
			CHECK(Capped[0].OwnerId == 7 && Capped[0].SlotOrdinal == 0);
		}
		Container.CapturePersistentState(0, Capped);
		CHECK(Capped.Num() == 0);

		// 索引重绑：释放并占用低索引后，新分配的组槽位位于不同索引；按 (OwnerId, GroupKey, Ordinal) 仍正确匹配。
		Container.ReleaseConstraint(SlotA);
		const int32 SlotOther = Container.AcquireConstraint(nullptr, 11);
		CHECK(SlotOther == SlotA);
		const int32 SlotMoved = Container.AcquireConstraint(nullptr, 7);
		CHECK(SlotMoved != INDEX_NONE && SlotMoved != SlotB);
		Container.SetSettings(SlotOther, SingleSettings);
		Container.SetSettings(SlotMoved, GroupSettings);
		CHECK(Container.RestorePersistentState(Recaptured));
		TArray<FCirrovaWheelFrictionPersistentSlot> Rebound;
		Container.CapturePersistentState(8, Rebound);
		CHECK(Rebound.Num() == 4);
		for (const FCirrovaWheelFrictionPersistentSlot& Source : Recaptured)
		{
			const FCirrovaWheelFrictionPersistentSlot* Found = CirrovaPersistFindWheelSlot(
				Rebound, Source.OwnerId, Source.GroupKey, Source.SlotOrdinal);
			CHECK(Found != nullptr);
			if (Found)
			{
				CHECK_NEAR(Found->AccumulatedLongitudinal, Source.AccumulatedLongitudinal, 1e-6);
				CHECK_NEAR(Found->WarmStartLateralImpulse, Source.WarmStartLateralImpulse, 1e-6);
				CHECK_NEAR(Found->GroupOmega, Source.GroupOmega, 1e-6);
				CHECK_NEAR(Found->GroupInertiaKgCm2, Source.GroupInertiaKgCm2, 1e-6);
			}
		}
	}
}

static void TestVehicleStabilityPersistentState()
{
	FCirrovaVehicleStabilityConstraints Container;
	const int32 SlotA = Container.AcquireConstraint(nullptr, 5);
	const int32 SlotB = Container.AcquireConstraint(nullptr, 6);
	CHECK(SlotA != INDEX_NONE && SlotB != INDEX_NONE && SlotA != SlotB);

	FCirrovaStabilityPersistentState Captured;
	Container.CapturePersistentState(Captured);
	CHECK(Captured.Version == 1);
	CHECK(Captured.Slots.Num() == 2);
	if (Captured.Slots.Num() == 2)
	{
		CHECK(Captured.Slots[0].OwnerId == 5 && Captured.Slots[1].OwnerId == 6);
		Captured.Slots[0].AccumulatedImpulse = 2.5f;
		Captured.Slots[0].FrameCosPitchRoll = 0.75f;
		Captured.Slots[0].FrameAccumulatedImpulse = 1.5f;
		Captured.Slots[0].SubstepCosPitchRoll = 0.8f;
		Captured.Slots[0].Flags = static_cast<int32>(ECirrovaStabilityPersistentFlags::FrameLimitActive)
			| static_cast<int32>(ECirrovaStabilityPersistentFlags::FrameSolved)
			| static_cast<int32>(ECirrovaStabilityPersistentFlags::SubstepLimitActive)
			| static_cast<int32>(ECirrovaStabilityPersistentFlags::SubstepSolved);
		Captured.Slots[1].AccumulatedImpulse = 0.5f;
		Captured.Slots[1].FrameCosPitchRoll = 0.95f;
		Captured.Slots[1].FrameAccumulatedImpulse = 0.25f;
		Captured.Slots[1].SubstepCosPitchRoll = 0.94f;
		Captured.Slots[1].Flags = static_cast<int32>(ECirrovaStabilityPersistentFlags::FrameSolved);

		CHECK(Container.RestorePersistentState(Captured));
		FCirrovaStabilityPersistentState Recaptured;
		Container.CapturePersistentState(Recaptured);
		CHECK(Recaptured.Version == 1 && Recaptured.Slots.Num() == 2);
		if (Recaptured.Slots.Num() == 2)
		{
			for (int32 Index = 0; Index < 2; ++Index)
			{
				CHECK(Recaptured.Slots[Index].OwnerId == Captured.Slots[Index].OwnerId);
				CHECK(Recaptured.Slots[Index].Flags == Captured.Slots[Index].Flags);
				CHECK_NEAR(Recaptured.Slots[Index].AccumulatedImpulse, Captured.Slots[Index].AccumulatedImpulse, 1e-6);
				CHECK_NEAR(Recaptured.Slots[Index].FrameCosPitchRoll, Captured.Slots[Index].FrameCosPitchRoll, 1e-6);
				CHECK_NEAR(Recaptured.Slots[Index].FrameAccumulatedImpulse, Captured.Slots[Index].FrameAccumulatedImpulse, 1e-6);
				CHECK_NEAR(Recaptured.Slots[Index].SubstepCosPitchRoll, Captured.Slots[Index].SubstepCosPitchRoll, 1e-6);
			}
		}

		const auto ExpectStabilityReject = [&Container, &Recaptured](const FCirrovaStabilityPersistentState& Bad)
		{
			CHECK(!Container.RestorePersistentState(Bad));
			FCirrovaStabilityPersistentState After;
			Container.CapturePersistentState(After);
			CHECK(After.Version == Recaptured.Version && After.Slots.Num() == Recaptured.Slots.Num());
			for (int32 Index = 0; Index < After.Slots.Num() && Index < Recaptured.Slots.Num(); ++Index)
			{
				CHECK(After.Slots[Index].OwnerId == Recaptured.Slots[Index].OwnerId);
				CHECK(After.Slots[Index].Flags == Recaptured.Slots[Index].Flags);
				CHECK_NEAR(After.Slots[Index].AccumulatedImpulse, Recaptured.Slots[Index].AccumulatedImpulse, 1e-6);
				CHECK_NEAR(After.Slots[Index].FrameCosPitchRoll, Recaptured.Slots[Index].FrameCosPitchRoll, 1e-6);
				CHECK_NEAR(After.Slots[Index].FrameAccumulatedImpulse, Recaptured.Slots[Index].FrameAccumulatedImpulse, 1e-6);
				CHECK_NEAR(After.Slots[Index].SubstepCosPitchRoll, Recaptured.Slots[Index].SubstepCosPitchRoll, 1e-6);
			}
		};
		{ FCirrovaStabilityPersistentState Bad = Recaptured; Bad.Version = 2; ExpectStabilityReject(Bad); }
		{
			FCirrovaStabilityPersistentState Bad = Recaptured;
			Bad.Slots[0].AccumulatedImpulse = std::numeric_limits<float>::quiet_NaN();
			ExpectStabilityReject(Bad);
		}
		{
			FCirrovaStabilityPersistentState Bad = Recaptured;
			Bad.Slots[1].FrameAccumulatedImpulse = -1.0f;
			ExpectStabilityReject(Bad);
		}
		{
			FCirrovaStabilityPersistentState Bad = Recaptured;
			Bad.Slots[0].FrameCosPitchRoll = 1.5f;
			ExpectStabilityReject(Bad);
		}
		{
			FCirrovaStabilityPersistentState Bad = Recaptured;
			Bad.Slots[0].SubstepCosPitchRoll = -1.5f;
			ExpectStabilityReject(Bad);
		}
		{
			FCirrovaStabilityPersistentState Bad = Recaptured;
			Bad.Slots[0].Flags = 0x100;
			ExpectStabilityReject(Bad);
		}
		{
			FCirrovaStabilityPersistentState Bad = Recaptured;
			Bad.Slots[0].OwnerId = 99;
			ExpectStabilityReject(Bad);
		}
		{
			FCirrovaStabilityPersistentState Bad = Recaptured;
			Bad.Slots[1].OwnerId = Bad.Slots[0].OwnerId;
			ExpectStabilityReject(Bad);
		}
		{
			FCirrovaStabilityPersistentState Bad = Recaptured;
			Bad.Slots.Add(FCirrovaStabilityPersistentSlot());
			ExpectStabilityReject(Bad);
		}
		{
			FCirrovaStabilityPersistentState Bad;
			Bad.Slots.SetNum(FCirrovaStabilityPersistentState::MaxPersistentSlots + 1);
			ExpectStabilityReject(Bad);
		}
		{
			FCirrovaStabilityPersistentState Bad = Recaptured;
			Bad.Slots[0].FrameCosPitchRoll = 0.5f;
			Bad.Slots[1].AccumulatedImpulse = std::numeric_limits<float>::infinity();
			ExpectStabilityReject(Bad);
		}
	}
}

}

namespace CirrovaSelfTest
{
static void TestPreparedNetworkChannels()
{
	auto SortById = [](TArray<FCirrovaNetworkChannelValue>& Values)
	{
		Values.Sort([](const FCirrovaNetworkChannelValue& A, const FCirrovaNetworkChannelValue& B)
		{
			return A.ChannelId < B.ChannelId;
		});
	};
	auto HasChannel = [](const TArray<FCirrovaNamedChannel>& Channels, const FName& Name, const float Expected)
	{
		for (const FCirrovaNamedChannel& Channel : Channels)
		{
			if (Channel.Name == Name)
			{
				return Channel.Value.Type == ECirrovaChannelType::Float
					&& FMath::IsNearlyEqual(Channel.Value.FloatValue, Expected, 1.0e-6f);
			}
		}
		return false;
	};
	auto HasState = [](const TArray<FCirrovaNamedChannel>& States, const FName& Name, const bool bExpected)
	{
		for (const FCirrovaNamedChannel& State : States)
		{
			if (State.Name == Name)
			{
				return State.bState
					&& State.Value.Type == ECirrovaChannelType::Bool
					&& State.Value.BoolValue == bExpected;
			}
		}
		return false;
	};

	FCirrovaNetworkControlSnapshot Snapshot;
	Snapshot.ResetToNeutral();
	Snapshot.Channels.Add(CirrovaNetworkChannelValueFromInput(
		CirrovaInput::LeftTrackRatio(), FCirrovaChannelValue::MakeFloat(0.25f)));
	Snapshot.Channels.Add(CirrovaNetworkChannelValueFromInput(
		CirrovaInput::RightTrackRatio(), FCirrovaChannelValue::MakeFloat(-0.75f)));
	Snapshot.Channels.Add(CirrovaNetworkChannelValueFromInput(
		FName(TEXT("Test.SteerTrim")), FCirrovaChannelValue::MakeFloat(0.4f)));
	Snapshot.States.Add(CirrovaNetworkChannelValueFromInput(
		FName(TEXT("Test.State")), FCirrovaChannelValue::MakeBool(true)));
	FCirrovaNetworkChannelValue Unknown;
	Unknown.ChannelId = 0xDEADBEEFu;
	Unknown.Type = CirrovaNetworkChannelType::Float;
	Unknown.FloatValue = 1.0f;
	Snapshot.Channels.Add(Unknown);
	SortById(Snapshot.Channels);
	SortById(Snapshot.States);

	FCirrovaPreparedNetworkControl Prepared;
	FCirrovaNamedChannel Stale;
	Stale.Name = CirrovaInput::LeftTrackRatio();
	Stale.Value = FCirrovaChannelValue::MakeFloat(0.8f);
	Prepared.Channels.Add(Stale);
	CirrovaBuildPreparedNetworkChannels(Snapshot, Prepared);
	CHECK(Prepared.bHasTrackRatios);
	CHECK_NEAR(Prepared.LeftTrackRatio, 0.25f, 1e-6);
	CHECK_NEAR(Prepared.RightTrackRatio, -0.75f, 1e-6);
	CHECK(Prepared.Channels.Num() == 3);
	CHECK(Prepared.States.Num() == 1);
	CHECK(HasChannel(Prepared.Channels, CirrovaInput::LeftTrackRatio(), 0.25f));
	CHECK(HasChannel(Prepared.Channels, CirrovaInput::RightTrackRatio(), -0.75f));
	CHECK(HasChannel(Prepared.Channels, FName(TEXT("Test.SteerTrim")), 0.4f));
	CHECK(HasState(Prepared.States, FName(TEXT("Test.State")), true));
	if (Prepared.Channels.Num() == 3)
	{
		CHECK(Prepared.Channels[0].Name.ToString() <= Prepared.Channels[1].Name.ToString()
			&& Prepared.Channels[1].Name.ToString() <= Prepared.Channels[2].Name.ToString());
	}

	FCirrovaVehicleAsyncInput EffectiveInput;
	EffectiveInput.bHasTrackRatios = true;
	EffectiveInput.LeftTrackRatio = 0.8f;
	EffectiveInput.RightTrackRatio = 0.4f;
	EffectiveInput.Channels.Add(Stale);
	EffectiveInput.States.Add(Stale);
	CirrovaApplyPreparedNetworkControl(Prepared, EffectiveInput);
	CHECK(EffectiveInput.bHasTrackRatios);
	CHECK_NEAR(EffectiveInput.LeftTrackRatio, 0.25f, 1e-6);
	CHECK_NEAR(EffectiveInput.RightTrackRatio, -0.75f, 1e-6);
	CHECK(EffectiveInput.Channels.Num() == 3);
	CHECK(EffectiveInput.States.Num() == 1);
	CHECK(HasChannel(EffectiveInput.Channels, CirrovaInput::LeftTrackRatio(), 0.25f));
	CHECK(HasChannel(EffectiveInput.Channels, CirrovaInput::RightTrackRatio(), -0.75f));
	CHECK(HasState(EffectiveInput.States, FName(TEXT("Test.State")), true));

	// 无通道快照（重演无输入帧）覆盖当帧 GT 通道，不沿用本地履带比。
	FCirrovaNetworkControlSnapshot EmptySnapshot;
	EmptySnapshot.ResetToNeutral();
	FCirrovaPreparedNetworkControl EmptyPrepared;
	EmptyPrepared.Channels.Add(Stale);
	EmptyPrepared.bHasTrackRatios = true;
	EmptyPrepared.LeftTrackRatio = 0.9f;
	EmptyPrepared.RightTrackRatio = -0.9f;
	CirrovaBuildPreparedNetworkChannels(EmptySnapshot, EmptyPrepared);
	CHECK(!EmptyPrepared.bHasTrackRatios);
	CHECK_NEAR(EmptyPrepared.LeftTrackRatio, 1.0f, 1e-6);
	CHECK_NEAR(EmptyPrepared.RightTrackRatio, 1.0f, 1e-6);
	CHECK(EmptyPrepared.Channels.IsEmpty());
	CHECK(EmptyPrepared.States.IsEmpty());
	FCirrovaVehicleAsyncInput FrameInput;
	FrameInput.bHasTrackRatios = true;
	FrameInput.LeftTrackRatio = 0.8f;
	FrameInput.RightTrackRatio = 0.4f;
	FrameInput.Channels.Add(Stale);
	FrameInput.States.Add(Stale);
	CirrovaApplyPreparedNetworkControl(EmptyPrepared, FrameInput);
	CHECK(!FrameInput.bHasTrackRatios);
	CHECK_NEAR(FrameInput.LeftTrackRatio, 1.0f, 1e-6);
	CHECK_NEAR(FrameInput.RightTrackRatio, 1.0f, 1e-6);
	CHECK(FrameInput.Channels.IsEmpty());
	CHECK(FrameInput.States.IsEmpty());

	// 非有限/越界履带比按中性或钳制值清洗。
	FCirrovaNetworkControlSnapshot EdgeSnapshot;
	EdgeSnapshot.ResetToNeutral();
	FCirrovaNetworkChannelValue LeftEdge;
	LeftEdge.ChannelId = CirrovaNetworkChannelId(CirrovaInput::LeftTrackRatio());
	LeftEdge.Type = CirrovaNetworkChannelType::Float;
	LeftEdge.FloatValue = std::numeric_limits<float>::quiet_NaN();
	FCirrovaNetworkChannelValue RightEdge;
	RightEdge.ChannelId = CirrovaNetworkChannelId(CirrovaInput::RightTrackRatio());
	RightEdge.Type = CirrovaNetworkChannelType::Float;
	RightEdge.FloatValue = 2.5f;
	EdgeSnapshot.Channels.Add(LeftEdge);
	EdgeSnapshot.Channels.Add(RightEdge);
	FCirrovaPreparedNetworkControl EdgePrepared;
	CirrovaBuildPreparedNetworkChannels(EdgeSnapshot, EdgePrepared);
	CHECK(EdgePrepared.bHasTrackRatios);
	CHECK_NEAR(EdgePrepared.LeftTrackRatio, 1.0f, 1e-6);
	CHECK_NEAR(EdgePrepared.RightTrackRatio, 1.0f, 1e-6);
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
	CirrovaSelfTest::TestTopologyCompileDiagnostics();
	CirrovaSelfTest::TestCurve1D();
	CirrovaSelfTest::TestSpringModel();
	CirrovaSelfTest::TestFrictionCombine();
	CirrovaSelfTest::TestTireCurvesAndModels();
	CirrovaSelfTest::TestDrivetrainPureExtensions();
	CirrovaSelfTest::TestTrackedPureModel();
	CirrovaSelfTest::TestMotorcyclePureModel();
	CirrovaSelfTest::TestTrackAndTrackPairUnits();
	CirrovaSelfTest::TestTrackAndTrackPairSolver();
	CirrovaSelfTest::TestDifferentialSpeedRatioMode();
	CirrovaSelfTest::TestImplicitIslandSolver();
	CirrovaSelfTest::TestSolverPersistentState();
	CirrovaSelfTest::TestWheelFrictionPersistentState();
	CirrovaSelfTest::TestVehicleStabilityPersistentState();
	CirrovaSelfTest::TestPreparedNetworkChannels();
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
