#include "CirrovaSimulationSelfTests.h"

#include "CirrovaNetworkPhysics.h"
#include "CirrovaSimulationExecution.h"
#include "CirrovaSimulationKernel.h"
#include "CirrovaSimulationKernels.h"
#include "CirrovaSimulationSimulator.h"
#include "CirrovaSimulationTopology.h"

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace CirrovaSimulationSelfTest
{
	using namespace CirrovaSimulation;

	static std::vector<std::string> GFailures;
	static size_t GChecks = 0;

#define CHECK(Cond) do { ++GChecks; if (!(Cond)) { GFailures.push_back(std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " + #Cond); } } while (0)
#define CHECK_NEAR(A, B, Tol) CHECK(std::fabs(static_cast<double>(A) - static_cast<double>(B)) <= (Tol))

	static FPortDescriptor Desc(const char* Name, EDomain Domain, EDirection Direction, uint32 Max = 1)
	{
		FPortDescriptor Descriptor;
		Descriptor.Name = Name;
		Descriptor.Domain = Domain;
		Descriptor.Direction = Direction;
		Descriptor.MaxConnections = Max;
		return Descriptor;
	}

	static FPortId Port(FTopologyBuilder& Builder, FNodeId Node, size_t Index)
	{
		return Builder.GetNodePort(Node, Index);
	}

	template <typename TKernel>
	static std::shared_ptr<const FCirrovaPhysicsKernel> MakeKernel()
	{
		return std::make_shared<TKernel>();
	}

	static void TestFramesAndPayloads()
	{
		CirrovaSimulation::FFrame Identity = CirrovaSimulation::FFrame::Identity();
		CHECK(Identity.Translation[0] == 0.0f && Identity.Translation[2] == 0.0f);
		CHECK(Identity.Rotation[3] == 1.0f);

		const float T[3] = { 1.0f, 2.0f, 3.0f };
		CirrovaSimulation::FFrame Translate = CirrovaSimulation::FFrame::FromTranslation(T);
		CirrovaSimulation::FFrame RoundTrip = Translate.Inverse().Then(Translate);
		CHECK_NEAR(RoundTrip.Translation[0], 0.0f, 1e-5);
		CHECK_NEAR(RoundTrip.Translation[1], 0.0f, 1e-5);
		CHECK_NEAR(RoundTrip.Translation[2], 0.0f, 1e-5);

		CirrovaSimulation::FFrame Offset = CirrovaSimulation::FFrame::FromTranslation(T);
		CirrovaSimulation::FFrame Combined = Translate.Then(Offset);
		CHECK_NEAR(Combined.Translation[0], 2.0f, 1e-5);
		CHECK_NEAR(Combined.Translation[1], 4.0f, 1e-5);
		CHECK_NEAR(Combined.Translation[2], 6.0f, 1e-5);
		CHECK(Translate == CirrovaSimulation::FFrame::FromTranslation(T));

		FPortPayload Signal = FPortPayload::MakeSignal(0.5f);
		CHECK(Signal.Domain == EDomain::SignalScalar && Signal.Signal == 0.5f);
		FPortPayload Rot = FPortPayload::MakeRotational(12.0f, 3.0f);
		CHECK(Rot.Domain == EDomain::Rotational1D && Rot.Torque == 12.0f && Rot.AngularVelocity == 3.0f);
		const float Translation[3] = { 1.0f, 2.0f, 3.0f };
		const float Rotation[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
		FPortPayload Spatial = FPortPayload::MakeSpatial(Translation, Rotation);
		CHECK(Spatial.Domain == EDomain::Spatial6DoF && Spatial.Translation[2] == 3.0f);
	}

	static void TestKernelsAndContracts()
	{
		FEngineKernel Engine(100.0f, 100.0f, 1.0f);
		const std::vector<FPortDescriptor> EnginePorts = Engine.PortDescriptors();
		CHECK(EnginePorts.size() == 2);
		CHECK(EnginePorts[0].Name == "throttle" && EnginePorts[0].Domain == EDomain::SignalScalar);
		CHECK(EnginePorts[1].Name == "shaft" && EnginePorts[1].MaxConnections == 8);
		CHECK_NEAR(Engine.Torque(1.0f, 0.0f), 100.0f, 1e-4);
		CHECK_NEAR(Engine.Torque(1.0f, 50.0f), 50.0f, 1e-4);
		CHECK_NEAR(Engine.Torque(0.5f, 0.0f), 50.0f, 1e-4);
		CHECK_NEAR(Engine.Torque(1.0f, 150.0f), 0.0f, 1e-4);
		CHECK(Engine.BrakingTorque(50.0f) == 0.0f);

		FEngineParams CurveParams = FEngineParams::Make(100.0f, 100.0f, 1.0f);
		CurveParams.Curve = { { 0.0f, 0.2f }, { 0.5f, 1.0f }, { 1.0f, 0.4f } };
		FEngineKernel CurveEngine(CurveParams);
		CHECK_NEAR(CurveEngine.Torque(1.0f, 0.0f), 20.0f, 1e-4);
		CHECK_NEAR(CurveEngine.Torque(1.0f, 50.0f), 100.0f, 1e-4);
		CHECK_NEAR(CurveEngine.Torque(1.0f, 75.0f), 70.0f, 1e-4);

		FEngineParams IdleParams = FEngineParams::Make(100.0f, 600.0f, 0.5f);
		IdleParams.IdleAngularVelocity = 100.0f;
		IdleParams.IdleTorqueLimit = 50.0f;
		IdleParams.EngineBrakingTorque = 60.0f;
		FEngineKernel IdleEngine(IdleParams);
		CHECK(IdleEngine.Torque(0.0f, 0.0f) > 0.0f);
		CHECK(IdleEngine.BrakingTorque(50.0f) > 0.0f);

		FMotorKernel Motor(100.0f, 6000.0f, 0.25f);
		CHECK(Motor.PortDescriptors().size() == 2);
		CHECK_NEAR(Motor.Torque(1.0f, 0.0f), 50.0f, 1e-3);
		CHECK_NEAR(Motor.Torque(1.0f, Motor.MaxRPM() * 2.0f * 3.14159265358979323846f / 60.0f), 0.0f, 1e-3);
		CHECK_NEAR(Motor.Torque(0.5f, 0.0f), 25.0f, 1e-3);

		FGearboxKernel Gearbox({ 0.5f, 0.25f }, { 0.3f }, 2.0f, 0.1f);
		CHECK_NEAR(Gearbox.GearRatio(1), 1.0f, 1e-5);
		CHECK_NEAR(Gearbox.GearRatio(2), 0.5f, 1e-5);
		CHECK_NEAR(Gearbox.GearRatio(-1), -0.6f, 1e-5);
		CHECK(Gearbox.GearRatio(0) == 0.0f);
		CHECK(Gearbox.GearRatio(3) == 0.0f);

		FClutchKernel Clutch(500.0f, 0.1f);
		CHECK(Clutch.PortDescriptors().size() == 3);
		FClutchKernel UnengagedClutch(0.0f, 0.1f);
		CHECK(UnengagedClutch.RotationalInertia() == 0.1f);

		FDifferentialKernel Differential(2, 100.0f, 0.5f);
		const std::vector<FPortDescriptor> DiffPorts = Differential.PortDescriptors();
		CHECK(DiffPorts.size() == 3);
		CHECK(DiffPorts[0].Name == "in" && DiffPorts[1].Name == "out0" && DiffPorts[2].Name == "out1");
		Differential.SetOutputWeights({ 0.4f, 0.6f });
		CHECK(Differential.OutputWeights().size() == 2);
		Differential.SetSpeedRatioMode(true, 2.0f);
		CHECK(Differential.IsSpeedRatioMode() && FMath::IsNearlyEqual(Differential.LimitedSlipRatio(), 2.0f));

		FWheelKernel Wheel(1.5f, 5.0f, 0.35f);
		CHECK(Wheel.PortDescriptors().size() == 2);
		CHECK(Wheel.SpatialJoint().Kind == EJointKind::Revolute);
		CHECK_NEAR(Wheel.Radius(), 0.35f, 1e-6);
		CHECK_NEAR(Wheel.RotationalInertia(), 1.5f, 1e-6);

		FSuspensionKernel Suspension(30000.0f, 3500.0f, 0.35f, 0.1f, 0.6f);
		const FJointDesc SuspensionJoint = Suspension.SpatialJoint();
		CHECK(SuspensionJoint.Kind == EJointKind::PrismaticSpring);
		CHECK_NEAR(SuspensionJoint.Stiffness, 30000.0f, 1e-3);
		CHECK_NEAR(SuspensionJoint.RestLength, 0.35f, 1e-5);
		CHECK_NEAR(SuspensionJoint.MaxLength, 0.6f, 1e-5);

		FSteeringKnuckleKernel Knuckle(1200.0f);
		CHECK(Knuckle.PortDescriptors().size() == 5);
		CHECK(Knuckle.SpatialControlPort().has_value() && *Knuckle.SpatialControlPort() == FSteeringKnuckleKernel::STEERING_PORT);
		CHECK(Knuckle.SpatialJoint().Kind == EJointKind::Revolute);

		FChassisKernel Chassis;
		CHECK(Chassis.IsSpatialRoot());
		CHECK(Chassis.PortDescriptors().size() == 1 && Chassis.PortDescriptors()[0].MaxConnections == 8);

		FCockpitInputKernel Cockpit;
		const std::vector<FPortDescriptor> CockpitPorts = Cockpit.PortDescriptors();
		CHECK(CockpitPorts.size() == 4);
		CHECK(CockpitPorts[0].Name == "throttle" && CockpitPorts[0].Direction == EDirection::Output);

		FSignalSplitterKernel Splitter(3);
		CHECK(Splitter.PortDescriptors().size() == 4);
		const auto Routes = Splitter.SignalRoutes();
		CHECK(Routes.size() == 3 && Routes[0].first == 0 && Routes[0].second == 1);

		FTrackKernel Track({ 1.0f, 1.0f }, 2.0f, 500.0f);
		CHECK(Track.WheelCount() == 2);
		CHECK(Track.PortDescriptors().size() == 4);
		CHECK(Track.BrakePort() == 3);
		const std::vector<FPortId> EmptyPorts;
		const FPortPayloads EmptyPayloads;
		const FRotationalCoupling TrackCoupling = Track.RotationalCoupling(FKernelContext(EmptyPorts, EmptyPayloads));
		CHECK(TrackCoupling.Kind == FRotationalCoupling::EKind::Ratios && TrackCoupling.Ratios.size() == 2);

		FTrackPairKernel TrackPair;
		CHECK(TrackPair.PortDescriptors().size() == 4);

		FShaftLoadKernel ShaftLoad({ { 0.0f, 1.0f }, { 1.0f, 0.5f } }, 100.0f, 100.0f);
		CHECK(ShaftLoad.PortDescriptors().size() == 2);
		CHECK_NEAR(ShaftLoad.TorqueScale(0.0f), 1.0f, 1e-5);
		CHECK_NEAR(ShaftLoad.TorqueScale(1.0f), 0.5f, 1e-5);
		CHECK(ShaftLoad.LoadTorque(50.0f, 1.0f) < 0.0f);
		CHECK(ShaftLoad.LoadTorque(-50.0f, 1.0f) > 0.0f);
		CHECK(ShaftLoad.LoadTorque(50.0f, 0.0f) == 0.0f);
		CHECK(ShaftLoad.LoadTorque(0.0f, 1.0f) == 0.0f);

		FModuleKernel Module({ Desc("a", EDomain::SignalScalar, EDirection::Input) });
		CHECK(Module.PortDescriptors().size() == 1);

		// 端口上下文与载荷表。
		FPortPayloads Payloads;
		FTopologyBuilder Builder;
		FNodeId A = Builder.AddNode(1, std::make_shared<FModuleKernel>(std::vector<FPortDescriptor>{
			Desc("in", EDomain::SignalScalar, EDirection::Input),
			Desc("out", EDomain::SignalScalar, EDirection::Output, 2) }));
		FNodeId B = Builder.AddNode(2, std::make_shared<FModuleKernel>(std::vector<FPortDescriptor>{
			Desc("in", EDomain::SignalScalar, EDirection::Input) }));
		CHECK(A.IsValid() && B.IsValid());
		const FPortId APort[] = { Port(Builder, A, 0), Port(Builder, A, 1) };
		const FPortId BPort = Port(Builder, B, 0);
		CHECK(Builder.Connect(APort[1], BPort));
		CHECK(!Builder.Connect(APort[0], APort[1]));
		CHECK(!Builder.Connect(BPort, APort[0]));
		FTopology Built = std::move(Builder).Build();
		Payloads.Rebuild(Built);
		CHECK(Payloads.Num() == 3);
		const FPortId RootA = Built.GetNodePort(A, 1);
		const FPortId RootB = Built.GetNodePort(B, 0);
		CHECK(Payloads.Write(RootA, FPortPayload::MakeSignal(0.25f)));
		FPortPayload Out;
		CHECK(Payloads.Read(RootA, Out) && FMath::IsNearlyEqual(Out.Signal, 0.25f));
		CHECK(Payloads.Write(RootB, FPortPayload::MakeSignal(0.75f)));
		CHECK(Payloads.Find(RootB) != nullptr);
		CHECK(Built.GetNode(A) != nullptr && Built.GetNode(A)->Ports.size() == 2);
		CHECK(Built.GetPort(RootA) != nullptr);
		CHECK(Built.GetEdge(Built.EdgeIds()[0]) != nullptr);
		CHECK(Built.FindNodeByStableId(2) == B);
		CHECK(!Built.FindNodeByStableId(99).IsValid());
	}

	static void TestTopologyBuilderAndCompile()
	{
		// 构建器拒绝非法连接。
		{
			FTopologyBuilder Builder;
			FNodeId A = Builder.AddNode(1, std::make_shared<FModuleKernel>(std::vector<FPortDescriptor>{
				Desc("out", EDomain::SignalScalar, EDirection::Output, 2),
				Desc("rot", EDomain::Rotational1D, EDirection::Output, 2) }));
			FNodeId B = Builder.AddNode(2, std::make_shared<FModuleKernel>(std::vector<FPortDescriptor>{
				Desc("sig", EDomain::SignalScalar, EDirection::Input),
				Desc("rot", EDomain::Rotational1D, EDirection::Input) }));
			FNodeId C = Builder.AddNode(3, std::make_shared<FModuleKernel>(std::vector<FPortDescriptor>{
				Desc("sig", EDomain::SignalScalar, EDirection::Input) }));
			FNodeId D = Builder.AddNode(4, std::make_shared<FModuleKernel>(std::vector<FPortDescriptor>{
				Desc("sig", EDomain::SignalScalar, EDirection::Input) }));
			CHECK(!Builder.AddNode(0, nullptr).IsValid());
			CHECK(!Builder.Connect(FPortId{}, Port(Builder, B, 0)));
			CHECK(!Builder.Connect(Port(Builder, A, 0), Port(Builder, A, 1)));
			CHECK(!Builder.Connect(Port(Builder, A, 0), Port(Builder, B, 1)));
			std::string Error;
			CHECK(Builder.Connect(Port(Builder, A, 0), Port(Builder, B, 0), nullptr, &Error));
			CHECK(Error.empty());
			FEdgeId Edge;
			CHECK(Builder.Connect(Port(Builder, A, 0), Port(Builder, C, 0), &Edge, &Error));
			CHECK(Edge.IsValid());
			CHECK(!Builder.Connect(Port(Builder, A, 0), Port(Builder, D, 0), nullptr, &Error));
			CHECK(!Error.empty());
		}

		// 信号指令排序：CockpitInput -> SignalSplitter -> 两路接收。
		{
			FTopologyBuilder Builder;
			FNodeId Cockpit = Builder.AddNode(10, std::make_shared<FCockpitInputKernel>());
			FNodeId Splitter = Builder.AddNode(11, std::make_shared<FSignalSplitterKernel>(2));
			FNodeId SinkA = Builder.AddNode(12, std::make_shared<FModuleKernel>(std::vector<FPortDescriptor>{
				Desc("in", EDomain::SignalScalar, EDirection::Input) }));
			FNodeId SinkB = Builder.AddNode(13, std::make_shared<FModuleKernel>(std::vector<FPortDescriptor>{
				Desc("in", EDomain::SignalScalar, EDirection::Input) }));
			CHECK(Builder.Connect(Port(Builder, Cockpit, FCockpitInputKernel::THROTTLE_PORT), Port(Builder, Splitter, FSignalSplitterKernel::INPUT_PORT)));
			CHECK(Builder.Connect(Port(Builder, Splitter, FSignalSplitterKernel::OutputPort(0)), Port(Builder, SinkA, 0)));
			CHECK(Builder.Connect(Port(Builder, Splitter, FSignalSplitterKernel::OutputPort(1)), Port(Builder, SinkB, 0)));
			FTopology Topology = std::move(Builder).Build();
			FCompiledVehicle Compiled;
			FCompileError Error;
			CHECK(CompileWithCapabilities(Topology, 0, Compiled, &Error));
			CHECK(!Error.IsError());
			CHECK(Compiled.SignalPlan().size() >= 4);
			std::unique_ptr<FSimulator> Simulator = FSimulator::Create(std::move(Topology), 0, &Error);
			CHECK(Simulator != nullptr);
			if (Simulator)
			{
				const FPortId CockpitThrottle = Simulator->Topology().GetNodePort(Cockpit, FCockpitInputKernel::THROTTLE_PORT);
				const FPortId SplitterOut0 = Simulator->Topology().GetNodePort(Splitter, FSignalSplitterKernel::OutputPort(0));
				const FPortId SinkPort = Simulator->Topology().GetNodePort(SinkA, 0);
				CHECK(Simulator->WriteSignal(CockpitThrottle, 0.7f));
				CHECK(Simulator->SyncSignals());
				float Value = 0.0f;
				CHECK(Simulator->ReadSignal(SplitterOut0, Value) && FMath::IsNearlyEqual(Value, 0.7f));
				CHECK(Simulator->ReadSignal(SinkPort, Value) && FMath::IsNearlyEqual(Value, 0.7f));
			}
		}

		// 信号环拒绝。
		{
			FTopologyBuilder Builder;
			auto Kernel = []()
			{
				return std::make_shared<FModuleKernel>(std::vector<FPortDescriptor>{
					Desc("in", EDomain::SignalScalar, EDirection::Input, 2),
					Desc("out", EDomain::SignalScalar, EDirection::Output, 2) });
			};
			FNodeId A = Builder.AddNode(1, Kernel());
			FNodeId B = Builder.AddNode(2, Kernel());
			CHECK(Builder.Connect(Port(Builder, A, 1), Port(Builder, B, 0)));
			CHECK(Builder.Connect(Port(Builder, B, 1), Port(Builder, A, 0)));
			FCompiledVehicle Compiled;
			FCompileError Error;
			CHECK(!Compile(std::move(Builder).Build(), Compiled, &Error));
			CHECK(Error.Kind == ECompileErrorKind::SignalCycle);
		}

		// 旋转岛与齿轮耦合。
		{
			FTopologyBuilder Builder;
			FNodeId Engine = Builder.AddNode(1, std::make_shared<FEngineKernel>(100.0f, 500.0f, 1.0f));
			FNodeId Gearbox = Builder.AddNode(2, std::make_shared<FGearboxKernel>(std::vector<float>{ 0.5f }, std::vector<float>{ 0.5f }, 1.0f, 0.2f));
			CHECK(Builder.Connect(Port(Builder, Engine, FEngineKernel::SHAFT_PORT), Port(Builder, Gearbox, FGearboxKernel::INPUT_PORT)));
			FTopology Topology = std::move(Builder).Build();
			FCompiledVehicle Compiled;
			CHECK(Compile(Topology, Compiled));
			CHECK(Compiled.DrivetrainIslands().size() == 1);
			if (!Compiled.DrivetrainIslands().empty())
			{
				CHECK(Compiled.DrivetrainIslands()[0].Ports().size() == 3);
				CHECK(Compiled.DrivetrainIslands()[0].Links().size() == 1);
			}
			CHECK(Compiled.Modules().size() == 2);
			CHECK(Compiled.Modules()[0].StableModuleId == 1);
			std::unique_ptr<FSimulator> Simulator = FSimulator::Create(std::move(Topology));
			CHECK(Simulator != nullptr);
			if (Simulator)
			{
				const FPortId EngineShaft = Simulator->Topology().GetNodePort(Engine, FEngineKernel::SHAFT_PORT);
				const FPortId GearboxGear = Simulator->Topology().GetNodePort(Gearbox, FGearboxKernel::GEAR_PORT);
				const FPortId GearboxIn = Simulator->Topology().GetNodePort(Gearbox, FGearboxKernel::INPUT_PORT);
				const FPortId GearboxOut = Simulator->Topology().GetNodePort(Gearbox, FGearboxKernel::OUTPUT_PORT);
				CHECK(Simulator->WriteSignal(GearboxGear, 1.0f));
				CHECK(Simulator->WriteOmega(GearboxIn, 10.0f));
				CHECK(Simulator->Step(0.01f));
				float InOmega = 0.0f;
				float OutOmega = 0.0f;
				CHECK(Simulator->ReadOmega(GearboxIn, InOmega));
				CHECK(Simulator->ReadOmega(GearboxOut, OutOmega));
				CHECK_NEAR(OutOmega, InOmega * 0.5f, 1e-2);
				float Inertia = 0.0f;
				CHECK(Simulator->EffectiveInertia(EngineShaft, Inertia));
				CHECK(Inertia > 0.0f);
				CHECK(!Simulator->WriteOmega(GearboxIn, std::numeric_limits<float>::quiet_NaN()));
				CHECK(!Simulator->WriteTorque(GearboxIn, std::numeric_limits<float>::infinity()));
				CHECK(!Simulator->Step(0.0f));
				CHECK(!Simulator->Step(-0.1f));
				CHECK(!Simulator->Step(std::numeric_limits<float>::quiet_NaN()));
			}
		}

		// 空间树 LocalTransform 语义：PoseInRoot=子节点 LocalTransform；RestPose=父位姿逆 Then 子位姿。
		{
			FTopologyBuilder Builder;
			CirrovaSimulation::FFrame ChassisPose = CirrovaSimulation::FFrame::Identity();
			const float ChassisT[3] = { 1.0f, 0.0f, 0.0f };
			const float SuspensionT[3] = { 3.0f, 2.0f, 0.0f };
			const float KnuckleT[3] = { 4.0f, 2.0f, 0.5f };
			CirrovaSimulation::FFrame SuspensionPose = CirrovaSimulation::FFrame::FromTranslation(SuspensionT);
			CirrovaSimulation::FFrame KnucklePose = CirrovaSimulation::FFrame::FromTranslation(KnuckleT);
			FNodeId Chassis = Builder.AddNode(1, std::make_shared<FChassisKernel>(), ChassisPose);
			FNodeId Suspension = Builder.AddNode(2, std::make_shared<FSuspensionKernel>(30000.0f, 3500.0f, 0.35f, 0.1f, 0.6f), SuspensionPose);
			FNodeId Knuckle = Builder.AddNode(3, std::make_shared<FSteeringKnuckleKernel>(1000.0f), KnucklePose);
			CHECK(Builder.Connect(Port(Builder, Chassis, FChassisKernel::MOUNT_PORT), Port(Builder, Suspension, FSuspensionKernel::TOP_PORT)));
			CHECK(Builder.Connect(Port(Builder, Suspension, FSuspensionKernel::BOTTOM_PORT), Port(Builder, Knuckle, FSteeringKnuckleKernel::TOP_PORT)));
			FTopology Topology = std::move(Builder).Build();
			FCompiledVehicle Compiled;
			FCompileError Error;
			CHECK(CompileWithCapabilities(Topology, 0, Compiled, &Error));
			CHECK(Compiled.SpatialLinks().size() == 2);
			if (Compiled.SpatialLinks().size() == 2)
			{
				const FSpatialLink& SuspensionLink = Compiled.SpatialLinks()[0];
				CHECK(SuspensionLink.Parent == Chassis && SuspensionLink.Child == Suspension);
				CHECK(SuspensionLink.Joint.Kind == EJointKind::PrismaticSpring);
				CHECK_NEAR(SuspensionLink.PoseInRoot.Translation[0], 3.0f, 1e-5);
				CHECK_NEAR(SuspensionLink.PoseInRoot.Translation[1], 2.0f, 1e-5);
				CHECK_NEAR(SuspensionLink.RestPose.Translation[0], 3.0f, 1e-5);
				CHECK_NEAR(SuspensionLink.RestPose.Translation[1], 2.0f, 1e-5);
				CHECK(!SuspensionLink.ControlPort.has_value());

				const FSpatialLink& KnuckleLink = Compiled.SpatialLinks()[1];
				CHECK(KnuckleLink.Parent == Suspension && KnuckleLink.Child == Knuckle);
				CHECK(KnuckleLink.Joint.Kind == EJointKind::Revolute);
				CHECK_NEAR(KnuckleLink.PoseInRoot.Translation[0], 4.0f, 1e-5);
				CHECK_NEAR(KnuckleLink.RestPose.Translation[0], 1.0f, 1e-5);
				CHECK_NEAR(KnuckleLink.RestPose.Translation[2], 0.5f, 1e-5);
				CHECK(KnuckleLink.ControlPort.has_value());
			}
		}

		// 错误情形：重复 StableId、空间无根、空间环、多空间根。
		{
			FTopologyBuilder Builder;
			Builder.AddNode(7, std::make_shared<FChassisKernel>());
			Builder.AddNode(7, std::make_shared<FChassisKernel>());
			FCompiledVehicle Compiled;
			FCompileError Error;
			CHECK(!Compile(std::move(Builder).Build(), Compiled, &Error));
			CHECK(Error.Kind == ECompileErrorKind::DuplicateStableId);
			CHECK(Error.StableId == 7);
		}
		{
			FTopologyBuilder Builder;
			const auto MakeSuspension = []()
			{
				return std::make_shared<FSuspensionKernel>(30000.0f, 3500.0f, 0.35f, 0.1f, 0.6f);
			};
			FNodeId A = Builder.AddNode(1, MakeSuspension());
			FNodeId B = Builder.AddNode(2, MakeSuspension());
			CHECK(Builder.Connect(Port(Builder, A, FSuspensionKernel::BOTTOM_PORT), Port(Builder, B, FSuspensionKernel::TOP_PORT)));
			FCompiledVehicle Compiled;
			FCompileError Error;
			CHECK(!Compile(std::move(Builder).Build(), Compiled, &Error));
			CHECK(Error.Kind == ECompileErrorKind::SpatialDisconnected);
		}
		{
			FTopologyBuilder Builder;
			const auto MakeSuspension = []()
			{
				return std::make_shared<FSuspensionKernel>(30000.0f, 3500.0f, 0.35f, 0.1f, 0.6f);
			};
			const auto MakeSpatialNode = []()
			{
				return std::make_shared<FModuleKernel>(std::vector<FPortDescriptor>{
					Desc("link", EDomain::Spatial6DoF, EDirection::Bidirectional, 3) });
			};
			FNodeId Root = Builder.AddNode(1, std::make_shared<FChassisKernel>());
			FNodeId A = Builder.AddNode(2, MakeSpatialNode());
			FNodeId B = Builder.AddNode(3, MakeSpatialNode());
			CHECK(Builder.Connect(Port(Builder, Root, FChassisKernel::MOUNT_PORT), Port(Builder, A, 0)));
			CHECK(Builder.Connect(Port(Builder, A, 0), Port(Builder, B, 0)));
			CHECK(Builder.Connect(Port(Builder, B, 0), Port(Builder, A, 0)));
			FCompiledVehicle Compiled;
			FCompileError Error;
			CHECK(!Compile(std::move(Builder).Build(), Compiled, &Error));
			CHECK(Error.Kind == ECompileErrorKind::SpatialCycle);
		}
		{
			FTopologyBuilder Builder;
			FNodeId RootA = Builder.AddNode(1, std::make_shared<FChassisKernel>());
			FNodeId RootB = Builder.AddNode(2, std::make_shared<FChassisKernel>());
			FNodeId Wheel = Builder.AddNode(3, std::make_shared<FWheelKernel>(1.0f, 0.0f, 0.35f));
			CHECK(Builder.Connect(Port(Builder, RootA, FChassisKernel::MOUNT_PORT), Port(Builder, Wheel, FWheelKernel::MOUNT_PORT)));
			FCompiledVehicle Compiled;
			FCompileError Error;
			CHECK(!Compile(std::move(Builder).Build(), Compiled, &Error));
			CHECK(Error.Kind == ECompileErrorKind::MultipleSpatialRoots);
			(void)RootB;
		}
		// 空间树断开（有根但存在孤立的组件边）。
		{
			FTopologyBuilder Builder;
			const auto MakeSuspension = []()
			{
				return std::make_shared<FSuspensionKernel>(30000.0f, 3500.0f, 0.35f, 0.1f, 0.6f);
			};
			FNodeId Root = Builder.AddNode(1, std::make_shared<FChassisKernel>());
			FNodeId A = Builder.AddNode(2, MakeSuspension());
			FNodeId B = Builder.AddNode(3, MakeSuspension());
			FNodeId C = Builder.AddNode(4, MakeSuspension());
			CHECK(Builder.Connect(Port(Builder, Root, FChassisKernel::MOUNT_PORT), Port(Builder, A, FSuspensionKernel::TOP_PORT)));
			CHECK(Builder.Connect(Port(Builder, B, FSuspensionKernel::BOTTOM_PORT), Port(Builder, C, FSuspensionKernel::TOP_PORT)));
			FCompiledVehicle Compiled;
			FCompileError Error;
			CHECK(!Compile(std::move(Builder).Build(), Compiled, &Error));
			CHECK(Error.Kind == ECompileErrorKind::SpatialDisconnected);
		}
	}

	static void TestSimulatorStepping()
	{
		// 发动机 + 车轮：油门驱动轴加速，摩擦与制动降低角速度。
		{
			FTopologyBuilder Builder;
			FNodeId Engine = Builder.AddNode(1, std::make_shared<FEngineKernel>(100.0f, 500.0f, 1.0f));
			FNodeId Wheel = Builder.AddNode(2, std::make_shared<FWheelKernel>(1.0f, 0.0f, 0.35f));
			CHECK(Builder.Connect(Port(Builder, Engine, FEngineKernel::SHAFT_PORT), Port(Builder, Wheel, FWheelKernel::SHAFT_PORT)));
			std::unique_ptr<FSimulator> Simulator = FSimulator::Create(std::move(Builder).Build());
			CHECK(Simulator != nullptr);
			if (!Simulator) { return; }
			const FPortId Throttle = Simulator->Topology().GetNodePort(Engine, FEngineKernel::THROTTLE_PORT);
			const FPortId Shaft = Simulator->Topology().GetNodePort(Engine, FEngineKernel::SHAFT_PORT);
			CHECK(Simulator->WriteSignal(Throttle, 1.0f));
			CHECK(Simulator->Step(0.1f));
			float Omega = 0.0f;
			CHECK(Simulator->ReadOmega(Shaft, Omega));
			CHECK(Omega > 0.0f);
			const float FirstOmega = Omega;
			CHECK(Simulator->Step(0.1f));
			CHECK(Simulator->ReadOmega(Shaft, Omega) && Omega > FirstOmega);
			float Inertia = 0.0f;
			CHECK(Simulator->EffectiveInertia(Shaft, Inertia));
			CHECK_NEAR(Inertia, 2.0f, 1e-3);

			// 注入负扭矩制动。
			CHECK(Simulator->WriteSignal(Throttle, 0.0f));
			CHECK(Simulator->WriteTorque(Shaft, -50.0f));
			const float BeforeBrake = Omega;
			CHECK(Simulator->Step(0.1f));
			CHECK(Simulator->ReadOmega(Shaft, Omega) && Omega < BeforeBrake);
			CHECK(Simulator->AddTorque(Shaft, 5.0f));
			CHECK(!Simulator->AddTorque(Shaft, std::numeric_limits<float>::quiet_NaN()));
		}

		// 离合接合传递扭矩；空挡断开发动机与输出。
		{
			FTopologyBuilder Builder;
			FNodeId Engine = Builder.AddNode(1, std::make_shared<FEngineKernel>(50.0f, 500.0f, 1.0f));
			FNodeId Clutch = Builder.AddNode(2, std::make_shared<FClutchKernel>(500.0f, 0.1f));
			FNodeId Gearbox = Builder.AddNode(3, std::make_shared<FGearboxKernel>(std::vector<float>{ 0.5f }, std::vector<float>{ 0.5f }, 1.0f, 0.1f));
			CHECK(Builder.Connect(Port(Builder, Engine, FEngineKernel::SHAFT_PORT), Port(Builder, Clutch, FClutchKernel::INPUT_PORT)));
			CHECK(Builder.Connect(Port(Builder, Clutch, FClutchKernel::OUTPUT_PORT), Port(Builder, Gearbox, FGearboxKernel::INPUT_PORT)));
			std::unique_ptr<FSimulator> Simulator = FSimulator::Create(std::move(Builder).Build());
			CHECK(Simulator != nullptr);
			if (!Simulator) { return; }
			const FPortId Throttle = Simulator->Topology().GetNodePort(Engine, FEngineKernel::THROTTLE_PORT);
			const FPortId Engage = Simulator->Topology().GetNodePort(Clutch, FClutchKernel::ENGAGE_PORT);
			const FPortId Gear = Simulator->Topology().GetNodePort(Gearbox, FGearboxKernel::GEAR_PORT);
			const FPortId GearboxOut = Simulator->Topology().GetNodePort(Gearbox, FGearboxKernel::OUTPUT_PORT);
			CHECK(Simulator->WriteSignal(Throttle, 1.0f));
			CHECK(Simulator->WriteSignal(Engage, 0.0f));
			CHECK(Simulator->WriteSignal(Gear, 1.0f));
			for (int32 StepIndex = 0; StepIndex < 5; ++StepIndex) { CHECK(Simulator->Step(0.05f)); }
			float OutOmega = 0.0f;
			CHECK(Simulator->ReadOmega(GearboxOut, OutOmega));
			CHECK(std::fabs(OutOmega) < 1e-3f);
			CHECK(Simulator->WriteSignal(Engage, 1.0f));
			for (int32 StepIndex = 0; StepIndex < 20; ++StepIndex) { CHECK(Simulator->Step(0.05f)); }
			CHECK(Simulator->ReadOmega(GearboxOut, OutOmega));
			CHECK(OutOmega > 0.1f);
		}

		// 差速器左右输出在扭矩注入下按权重分配。
		{
			FTopologyBuilder Builder;
			auto Differential = std::make_shared<FDifferentialKernel>(2, 0.0f, 1.0f);
			Differential->SetOutputWeights({ 0.25f, 0.75f });
			FNodeId Diff = Builder.AddNode(1, Differential);
			FNodeId Left = Builder.AddNode(2, std::make_shared<FWheelKernel>(1.0f, 0.0f, 0.35f));
			FNodeId Right = Builder.AddNode(3, std::make_shared<FWheelKernel>(1.0f, 0.0f, 0.35f));
			CHECK(Builder.Connect(Port(Builder, Diff, FDifferentialKernel::OutputPort(0)), Port(Builder, Left, FWheelKernel::SHAFT_PORT)));
			CHECK(Builder.Connect(Port(Builder, Diff, FDifferentialKernel::OutputPort(1)), Port(Builder, Right, FWheelKernel::SHAFT_PORT)));
			std::unique_ptr<FSimulator> Simulator = FSimulator::Create(std::move(Builder).Build());
			CHECK(Simulator != nullptr);
			if (Simulator)
			{
				const FPortId DiffIn = Simulator->Topology().GetNodePort(Diff, FDifferentialKernel::INPUT_PORT);
				const FPortId LeftShaft = Simulator->Topology().GetNodePort(Left, FWheelKernel::SHAFT_PORT);
				const FPortId RightShaft = Simulator->Topology().GetNodePort(Right, FWheelKernel::SHAFT_PORT);
				CHECK(Simulator->WriteTorque(DiffIn, 100.0f));
				CHECK(Simulator->Step(0.05f));
				float LeftOmega = 0.0f;
				float RightOmega = 0.0f;
				CHECK(Simulator->ReadOmega(LeftShaft, LeftOmega));
				CHECK(Simulator->ReadOmega(RightShaft, RightOmega));
				CHECK(RightOmega > LeftOmega);
				CHECK_NEAR(LeftOmega / FMath::Max(RightOmega, 1e-6f), 1.0f / 3.0f, 0.05f);
			}
		}

		// 履带与履带对。
		{
			FTopologyBuilder Builder;
			std::shared_ptr<FTrackKernel> TrackKernel = std::make_shared<FTrackKernel>(std::vector<float>{ 1.0f, 0.5f }, 1.0f, 100.0f);
			FNodeId Track = Builder.AddNode(1, TrackKernel);
			std::unique_ptr<FSimulator> Simulator = FSimulator::Create(std::move(Builder).Build());
			CHECK(Simulator != nullptr);
			if (Simulator)
			{
				const FPortId Drive = Simulator->Topology().GetNodePort(Track, FTrackKernel::DRIVE_PORT);
				const FPortId Wheel0 = Simulator->Topology().GetNodePort(Track, FTrackKernel::WheelPort(0));
				const FPortId Wheel1 = Simulator->Topology().GetNodePort(Track, FTrackKernel::WheelPort(1));
				const FPortId Brake = Simulator->Topology().GetNodePort(Track, TrackKernel->BrakePort());
				CHECK(Simulator->WriteTorque(Drive, 100.0f));
				CHECK(Simulator->Step(0.05f));
				float DriveOmega = 0.0f;
				float Wheel0Omega = 0.0f;
				float Wheel1Omega = 0.0f;
				CHECK(Simulator->ReadOmega(Drive, DriveOmega));
				CHECK(Simulator->ReadOmega(Wheel0, Wheel0Omega));
				CHECK(Simulator->ReadOmega(Wheel1, Wheel1Omega));
				CHECK_NEAR(Wheel0Omega, DriveOmega, 1e-2);
				CHECK_NEAR(Wheel1Omega, DriveOmega * 0.5f, 1e-2);
				CHECK(Simulator->WriteSignal(Brake, 1.0f));
				const float BeforeBrake = DriveOmega;
				for (int32 StepIndex = 0; StepIndex < 10; ++StepIndex) { CHECK(Simulator->Step(0.05f)); }
				CHECK(Simulator->ReadOmega(Drive, DriveOmega));
				CHECK(DriveOmega <= BeforeBrake + 1e-3f);
			}
		}
		{
			FTopologyBuilder Builder;
			FNodeId Pair = Builder.AddNode(1, std::make_shared<FTrackPairKernel>());
			FNodeId Left = Builder.AddNode(2, std::make_shared<FEngineKernel>(10.0f, 100.0f, 1.0f));
			FNodeId Right = Builder.AddNode(3, std::make_shared<FEngineKernel>(10.0f, 100.0f, 1.0f));
			CHECK(Builder.Connect(Port(Builder, Left, FEngineKernel::SHAFT_PORT), Port(Builder, Pair, FTrackPairKernel::LEFT_DRIVE)));
			CHECK(Builder.Connect(Port(Builder, Right, FEngineKernel::SHAFT_PORT), Port(Builder, Pair, FTrackPairKernel::RIGHT_DRIVE)));
			std::unique_ptr<FSimulator> Simulator = FSimulator::Create(std::move(Builder).Build());
			CHECK(Simulator != nullptr);
			if (Simulator)
			{
				const FPortId LeftRatio = Simulator->Topology().GetNodePort(Pair, FTrackPairKernel::LEFT_RATIO);
				const FPortId RightRatio = Simulator->Topology().GetNodePort(Pair, FTrackPairKernel::RIGHT_RATIO);
				const FPortId LeftShaft = Simulator->Topology().GetNodePort(Left, FEngineKernel::SHAFT_PORT);
				const FPortId RightShaft = Simulator->Topology().GetNodePort(Right, FEngineKernel::SHAFT_PORT);
				CHECK(Simulator->WriteSignal(LeftRatio, 1.0f));
				CHECK(Simulator->WriteSignal(RightRatio, -1.0f));
				CHECK(Simulator->WriteTorque(LeftShaft, 20.0f));
				CHECK(Simulator->Step(0.1f));
				float LeftOmega = 0.0f;
				float RightOmega = 0.0f;
				CHECK(Simulator->ReadOmega(LeftShaft, LeftOmega));
				CHECK(Simulator->ReadOmega(RightShaft, RightOmega));
				CHECK(LeftOmega * RightOmega <= 0.0f || FMath::IsNearlyEqual(LeftOmega, -RightOmega, 1e-2f));
			}
		}

		// 轴负载模块：按曲线施加反向负载扭矩。
		{
			FTopologyBuilder Builder;
			FNodeId Wheel = Builder.AddNode(1, std::make_shared<FWheelKernel>(1.0f, 0.0f, 0.35f));
			FNodeId Load = Builder.AddNode(2, std::make_shared<FShaftLoadKernel>(
				std::vector<FTorqueCurvePoint>{ { 0.0f, 0.5f }, { 1.0f, 1.0f } }, 50.0f, 100.0f));
			CHECK(Builder.Connect(Port(Builder, Load, FShaftLoadKernel::SHAFT_PORT), Port(Builder, Wheel, FWheelKernel::SHAFT_PORT)));
			std::unique_ptr<FSimulator> Simulator = FSimulator::Create(std::move(Builder).Build());
			CHECK(Simulator != nullptr);
			if (Simulator)
			{
				const FPortId WheelShaft = Simulator->Topology().GetNodePort(Wheel, FWheelKernel::SHAFT_PORT);
				const FPortId LoadPort = Simulator->Topology().GetNodePort(Load, FShaftLoadKernel::LOAD_PORT);
				CHECK(Simulator->WriteSignal(LoadPort, 1.0f));
				for (int32 StepIndex = 0; StepIndex < 5; ++StepIndex)
				{
					CHECK(Simulator->WriteTorque(WheelShaft, 100.0f));
					CHECK(Simulator->Step(0.05f));
				}
				float Omega = 0.0f;
				CHECK(Simulator->ReadOmega(WheelShaft, Omega));
				CHECK(Omega > 0.0f);
				const float WithoutLoad = [&]()
				{
					FTopologyBuilder Other;
					FNodeId W = Other.AddNode(1, std::make_shared<FWheelKernel>(1.0f, 0.0f, 0.35f));
					std::unique_ptr<FSimulator> Plain = FSimulator::Create(std::move(Other).Build());
					const FPortId P = Plain->Topology().GetNodePort(W, FWheelKernel::SHAFT_PORT);
					for (int32 StepIndex = 0; StepIndex < 5; ++StepIndex)
					{
						Plain->WriteTorque(P, 100.0f);
						Plain->Step(0.05f);
					}
					float V = 0.0f;
					Plain->ReadOmega(P, V);
					return V;
				}();
				CHECK(Omega < WithoutLoad);
			}
		}

		// 离合器/制动器摩擦约束。
		{
			FTopologyBuilder Builder;
			FNodeId Engine = Builder.AddNode(1, std::make_shared<FEngineKernel>(0.0f, 100.0f, 1.0f));
			FNodeId Brake = Builder.AddNode(2, std::make_shared<FBrakeKernel>(100.0f));
			CHECK(Builder.Connect(Port(Builder, Engine, FEngineKernel::SHAFT_PORT), Port(Builder, Brake, FBrakeKernel::SHAFT_PORT)));
			std::unique_ptr<FSimulator> Simulator = FSimulator::Create(std::move(Builder).Build());
			CHECK(Simulator != nullptr);
			if (Simulator)
			{
				const FPortId Shaft = Simulator->Topology().GetNodePort(Engine, FEngineKernel::SHAFT_PORT);
				const FPortId BrakeSignal = Simulator->Topology().GetNodePort(Brake, FBrakeKernel::BRAKE_PORT);
				CHECK(Simulator->WriteOmega(Shaft, 10.0f));
				CHECK(Simulator->WriteSignal(BrakeSignal, 1.0f));
				for (int32 StepIndex = 0; StepIndex < 10; ++StepIndex) { CHECK(Simulator->Step(0.05f)); }
				float Omega = 0.0f;
				CHECK(Simulator->ReadOmega(Shaft, Omega));
				CHECK(Omega < 10.0f);
			}
		}

		// 转向节制动信号通过摩擦约束作用。
		{
			FTopologyBuilder Builder;
			FNodeId Wheel = Builder.AddNode(1, std::make_shared<FWheelKernel>(1.0f, 0.0f, 0.35f));
			FNodeId Knuckle = Builder.AddNode(2, std::make_shared<FSteeringKnuckleKernel>(100.0f));
			CHECK(Builder.Connect(Port(Builder, Knuckle, FSteeringKnuckleKernel::SHAFT_PORT), Port(Builder, Wheel, FWheelKernel::SHAFT_PORT)));
			std::unique_ptr<FSimulator> Simulator = FSimulator::Create(std::move(Builder).Build());
			CHECK(Simulator != nullptr);
			if (Simulator)
			{
				const FPortId WheelShaft = Simulator->Topology().GetNodePort(Wheel, FWheelKernel::SHAFT_PORT);
				const FPortId Brake = Simulator->Topology().GetNodePort(Knuckle, FSteeringKnuckleKernel::BRAKE_PORT);
				CHECK(Simulator->WriteTorque(WheelShaft, 200.0f));
				CHECK(Simulator->WriteSignal(Brake, 0.0f));
				CHECK(Simulator->Step(0.05f));
				float FreeOmega = 0.0f;
				CHECK(Simulator->ReadOmega(WheelShaft, FreeOmega));
				CHECK(Simulator->WriteOmega(WheelShaft, FreeOmega));
				CHECK(Simulator->WriteSignal(Brake, 1.0f));
				CHECK(Simulator->Step(0.05f));
				float BrakedOmega = 0.0f;
				CHECK(Simulator->ReadOmega(WheelShaft, BrakedOmega));
				CHECK(BrakedOmega <= FreeOmega + 1e-3f);
			}
		}
	}

	static void TestInheritPayloadsAndPersistentState()
	{
		auto MakeSimulator = [](const uint64_t WheelStableId, const EDomain SecondDomain, const uint64_t StableIdA, const uint64_t StableIdB, FNodeId* OutA = nullptr, FNodeId* OutB = nullptr)
		{
			FTopologyBuilder Builder;
			FNodeId A = Builder.AddNode(StableIdA, std::make_shared<FModuleKernel>(std::vector<FPortDescriptor>{
				Desc("out", EDomain::SignalScalar, EDirection::Output, 4) }));
			FNodeId B = Builder.AddNode(StableIdB, std::make_shared<FModuleKernel>(std::vector<FPortDescriptor>{
				Desc("in", SecondDomain, EDirection::Input) }));
			(void)WheelStableId;
			if (OutA) { *OutA = A; }
			if (OutB) { *OutB = B; }
			return FSimulator::Create(std::move(Builder).Build());
		};

		FNodeId SourceA, SourceB;
		std::unique_ptr<FSimulator> Source = MakeSimulator(1, EDomain::SignalScalar, 100, 101, &SourceA, &SourceB);
		CHECK(Source != nullptr);
		if (!Source) { return; }
		const FPortId SourcePort = Source->Topology().GetNodePort(SourceA, 0);
		const FPortId SourceIn = Source->Topology().GetNodePort(SourceB, 0);
		CHECK(Source->WriteSignal(SourcePort, 0.4f));
		CHECK(Source->WriteSignal(SourceIn, 0.9f));

		FNodeId TargetA, TargetB;
		std::unique_ptr<FSimulator> Target = MakeSimulator(1, EDomain::SignalScalar, 100, 101, &TargetA, &TargetB);
		CHECK(Target != nullptr);
		if (!Target) { return; }
		const FPortId TargetPort = Target->Topology().GetNodePort(TargetA, 0);
		FPortPayload Read;
		CHECK(Target->Payloads().Read(TargetPort, Read));
		CHECK(Target->InheritPayloads(*Source) == EInheritResult::Ok);
		CHECK(Target->ReadSignal(TargetPort, Read.Signal) && FMath::IsNearlyEqual(Read.Signal, 0.4f));
		const FPortId TargetIn = Target->Topology().GetNodePort(TargetB, 0);
		CHECK(Target->ReadSignal(TargetIn, Read.Signal) && FMath::IsNearlyEqual(Read.Signal, 0.9f));

		// 无匹配 StableId 返回 Unrelated。
		FNodeId OtherA, OtherB;
		std::unique_ptr<FSimulator> Unrelated = MakeSimulator(1, EDomain::SignalScalar, 900, 901, &OtherA, &OtherB);
		CHECK(Unrelated != nullptr);
		if (Unrelated)
		{
			CHECK(Unrelated->InheritPayloads(*Source) == EInheritResult::Unrelated);
		}

		// 端口域不兼容返回 IncompatibleSlot 且不部分写入。
		FNodeId IncompatA, IncompatB;
		std::unique_ptr<FSimulator> Incompatible = MakeSimulator(1, EDomain::Rotational1D, 100, 101, &IncompatA, &IncompatB);
		CHECK(Incompatible != nullptr);
		if (Incompatible)
		{
			CHECK(Incompatible->InheritPayloads(*Source) == EInheritResult::IncompatibleSlot);
		}

		// 求积分解持久状态快照往返与拒绝条件。
		FTopologyBuilder Builder;
		FNodeId Engine = Builder.AddNode(10, std::make_shared<FEngineKernel>(80.0f, 400.0f, 1.0f));
		FNodeId Wheel = Builder.AddNode(11, std::make_shared<FWheelKernel>(1.0f, 5.0f, 0.35f));
		CHECK(Builder.Connect(Port(Builder, Engine, FEngineKernel::SHAFT_PORT), Port(Builder, Wheel, FWheelKernel::SHAFT_PORT)));
		std::unique_ptr<FSimulator> Simulator = FSimulator::Create(std::move(Builder).Build());
		CHECK(Simulator != nullptr);
		if (!Simulator) { return; }
		const FPortId Throttle = Simulator->Topology().GetNodePort(Engine, FEngineKernel::THROTTLE_PORT);
		const FPortId Shaft = Simulator->Topology().GetNodePort(Engine, FEngineKernel::SHAFT_PORT);
		CHECK(Simulator->WriteSignal(Throttle, 1.0f));
		for (int32 StepIndex = 0; StepIndex < 5; ++StepIndex) { CHECK(Simulator->Step(0.02f)); }
		FCirrovaSolverPersistentState State;
		Simulator->CapturePersistentState(State);
		CHECK(State.Version == FCirrovaSolverPersistentState::CurrentVersion);
		CHECK(!State.Rows.empty());
		if (State.Rows.empty()) { return; }
		CHECK(Simulator->RestorePersistentState(State));

		FCirrovaSolverPersistentRow Probe = State.Rows[0];
		Probe.AccumulatedImpulse = std::numeric_limits<float>::quiet_NaN();
		FCirrovaSolverPersistentState Bad = State;
		Bad.Rows[0] = Probe;
		CHECK(!Simulator->RestorePersistentState(Bad));
		Bad = State;
		Bad.Version = 99;
		CHECK(!Simulator->RestorePersistentState(Bad));
		Bad = State;
		Bad.Rows.pop_back();
		CHECK(!Simulator->RestorePersistentState(Bad));
		Bad = State;
		Bad.Rows[0].Key ^= 0x1u;
		CHECK(!Simulator->RestorePersistentState(Bad));
		Bad = State;
		Bad.Rows[0].Flags = static_cast<int32_t>(ECirrovaSolverRowFlags::Stick);
		CHECK(!Simulator->RestorePersistentState(Bad));

		float OmegaBefore = 0.0f;
		CHECK(Simulator->ReadOmega(Shaft, OmegaBefore));
		CHECK(Simulator->Step(0.02f));
		float OmegaAfter = 0.0f;
		CHECK(Simulator->ReadOmega(Shaft, OmegaAfter));
		CHECK(OmegaAfter > OmegaBefore);

		// 隐式岛求解开关与重编译。
		Simulator->SetImplicitIslandSolveEnabled(true);
		CHECK(Simulator->IsImplicitIslandSolveEnabled());
		FCompileError Error;
		CHECK(Simulator->Recompile(&Error));
		CHECK(!Error.IsError());
		CHECK(Simulator->Capabilities() == 0);
		Simulator->SetCapabilities(1ULL << 2);
		CHECK(Simulator->Capabilities() == (1ULL << 2));
	}

	static void TestSolverRobustnessAndDisconnected()
	{
		// 无旋转连接的单节点也能步进。
		FTopologyBuilder Builder;
		FNodeId Wheel = Builder.AddNode(1, std::make_shared<FWheelKernel>(1.0f, 2.0f, 0.35f));
		std::unique_ptr<FSimulator> Simulator = FSimulator::Create(std::move(Builder).Build());
		CHECK(Simulator != nullptr);
		if (!Simulator) { return; }
		const FPortId Shaft = Simulator->Topology().GetNodePort(Wheel, FWheelKernel::SHAFT_PORT);
		CHECK(Simulator->WriteOmega(Shaft, 5.0f));
		for (int32 StepIndex = 0; StepIndex < 20; ++StepIndex)
		{
			CHECK(Simulator->Step(0.05f));
		}
		float Omega = 0.0f;
		CHECK(Simulator->ReadOmega(Shaft, Omega));
		CHECK(std::isfinite(Omega));
		CHECK(Omega < 5.0f);

		// 非有限信号清洗。
		CHECK(Simulator->WriteSignal(Shaft, std::numeric_limits<float>::quiet_NaN()) == false);
		CHECK(!Simulator->ReadSignal(Shaft, Omega));
		CHECK(Simulator->Step(0.001f));
	}

	static void TestSignalCycleErrorText()
	{
		FCompileError Error;
		Error.Kind = ECompileErrorKind::DuplicateStableId;
		Error.StableId = 42;
		CHECK(!Error.ToString().empty());
		CHECK(Error.IsError());
		FCompileError Good;
		CHECK(!Good.IsError());
	}
}

FCirrovaSimulationSelfTestResult RunCirrovaSimulationSelfTests()
{
	CirrovaSimulationSelfTest::GFailures.clear();
	CirrovaSimulationSelfTest::GChecks = 0;
	CirrovaSimulationSelfTest::TestFramesAndPayloads();
	CirrovaSimulationSelfTest::TestKernelsAndContracts();
	CirrovaSimulationSelfTest::TestTopologyBuilderAndCompile();
	CirrovaSimulationSelfTest::TestSimulatorStepping();
	CirrovaSimulationSelfTest::TestInheritPayloadsAndPersistentState();
	CirrovaSimulationSelfTest::TestSolverRobustnessAndDisconnected();
	CirrovaSimulationSelfTest::TestSignalCycleErrorText();

	FCirrovaSimulationSelfTestResult Result;
	Result.Checks = CirrovaSimulationSelfTest::GChecks;
	Result.Failures = CirrovaSimulationSelfTest::GFailures;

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
