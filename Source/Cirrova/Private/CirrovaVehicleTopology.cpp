#include "CirrovaVehicleTopology.h"

#include "CirrovaContainerCompiler.h"
#include "CirrovaContainerGraph.h"
#include "CirrovaContainerUnits.h"
#include "CirrovaModuleRegistry.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace CirrovaTopology
{
	namespace
	{
		FString FromStdString(const std::string& Value)
		{
			return FString(UTF8_TO_TCHAR(Value.c_str()));
		}

		FName FromStdName(const std::string& Value)
		{
			return FName(*FString(UTF8_TO_TCHAR(Value.c_str())));
		}

		const TCHAR* NodeKindText(const ENodeKind Kind)
		{
			switch (Kind)
			{
			case ENodeKind::Chassis: return TEXT("Chassis");
			case ENodeKind::Suspension: return TEXT("Suspension");
			case ENodeKind::Knuckle: return TEXT("Knuckle");
			case ENodeKind::Wheel: return TEXT("Wheel");
			case ENodeKind::Cockpit: return TEXT("Cockpit");
			case ENodeKind::Engine: return TEXT("Engine");
			case ENodeKind::Motor: return TEXT("Motor");
			case ENodeKind::Clutch: return TEXT("Clutch");
			case ENodeKind::Gearbox: return TEXT("Gearbox");
			case ENodeKind::PtoTap: return TEXT("PtoTap");
			case ENodeKind::Axle: return TEXT("Axle");
			case ENodeKind::Differential: return TEXT("Differential");
			case ENodeKind::CenterAxle: return TEXT("CenterAxle");
			case ENodeKind::CenterDifferential: return TEXT("CenterDifferential");
			case ENodeKind::TrackPair: return TEXT("TrackPair");
			case ENodeKind::Track: return TEXT("Track");
			case ENodeKind::SignalSplitter: return TEXT("SignalSplitter");
			default: return TEXT("Unknown");
			}
		}

		const TCHAR* DomainText(const CirrovaContainer::EDomain Domain)
		{
			switch (Domain)
			{
			case CirrovaContainer::EDomain::Rotational1D: return TEXT("Rotational1D");
			case CirrovaContainer::EDomain::Spatial6DoF: return TEXT("Spatial6DoF");
			case CirrovaContainer::EDomain::SignalScalar: return TEXT("SignalScalar");
			default: return TEXT("UnknownDomain");
			}
		}

		const TCHAR* DirectionText(const CirrovaContainer::EDirection Direction)
		{
			switch (Direction)
			{
			case CirrovaContainer::EDirection::Input: return TEXT("Input");
			case CirrovaContainer::EDirection::Output: return TEXT("Output");
			case CirrovaContainer::EDirection::Bidirectional: return TEXT("Bidirectional");
			default: return TEXT("UnknownDirection");
			}
		}

		bool IsRotationalPowerNodeKind(const ENodeKind Kind)
		{
			switch (Kind)
			{
			case ENodeKind::Wheel:
			case ENodeKind::Engine:
			case ENodeKind::Motor:
			case ENodeKind::Gearbox:
			case ENodeKind::Clutch:
			case ENodeKind::Axle:
			case ENodeKind::Differential:
			case ENodeKind::CenterAxle:
			case ENodeKind::CenterDifferential:
			case ENodeKind::PtoTap:
			case ENodeKind::Track:
			case ENodeKind::TrackPair:
				return true;
			default:
				return false;
			}
		}

		bool DoesProviderKindMatchNodeKind(const EProviderKind ProviderKind, const ENodeKind NodeKind)
		{
			switch (ProviderKind)
			{
			case EProviderKind::Chassis:
				return NodeKind == ENodeKind::Chassis;
			case EProviderKind::WheelEnd:
				return NodeKind == ENodeKind::Wheel;
			case EProviderKind::PowerSource:
				return NodeKind == ENodeKind::Engine || NodeKind == ENodeKind::Motor;
			case EProviderKind::Input:
				return NodeKind == ENodeKind::Cockpit;
			case EProviderKind::Gearbox:
				return NodeKind == ENodeKind::Gearbox;
			case EProviderKind::Clutch:
				return NodeKind == ENodeKind::Clutch;
			case EProviderKind::Axle:
				return NodeKind == ENodeKind::Axle || NodeKind == ENodeKind::Differential;
			case EProviderKind::Pto:
				return NodeKind == ENodeKind::PtoTap;
			case EProviderKind::Track:
				return NodeKind == ENodeKind::Track;
			case EProviderKind::Module:
				// 宿主模块没有固定内置节点种类，只要求节点存在。
				return true;
			default:
				return false;
			}
		}

		FString ObservationSemantics(const EObservationKind Kind)
		{
			switch (Kind)
			{
			case EObservationKind::RotationalOmega:
				return TEXT("Read-only rotational angular velocity at the named port.");
			case EObservationKind::RotationalAngle:
				return TEXT("Read-only rotational angle at the named port.");
			case EObservationKind::ScalarSignal:
				return TEXT("Read-only scalar signal at the named port.");
			default:
				return TEXT("Read-only observed value at the named port.");
			}
		}

		FCirrovaOutputSpec MakeOutputFromObservation(const FCirrovaObservationSpec& Observation)
		{
			FCirrovaOutputSpec Output;
			Output.StableKey = Observation.StableKey;
			Output.Phase = Observation.Phase;
			Output.Unit = Observation.Unit;
			Output.bContinuous = Observation.bContinuous;
			Output.bRequiresConnection = true;
			Output.Semantics = ObservationSemantics(Observation.Kind);
			return Output;
		}

		void AddDiagnostic(
			FCirrovaCompiledTopology& Out,
			const TCHAR* Code,
			const FName Node,
			const FName Port,
			const FName OtherNode,
			const FName OtherPort,
			const FString& Expected,
			const FString& Actual,
			const FString& Message,
			const FString& SuggestedAction
		)
		{
			FCirrovaTopologyDiagnostic Diagnostic;
			Diagnostic.Severity = EDiagnosticSeverity::Error;
			Diagnostic.Code = FName(Code);
			Diagnostic.Node = Node;
			Diagnostic.Port = Port;
			Diagnostic.OtherNode = OtherNode;
			Diagnostic.OtherPort = OtherPort;
			Diagnostic.Expected = Expected;
			Diagnostic.Actual = Actual;
			Diagnostic.Message = Message;
			Diagnostic.SuggestedAction = SuggestedAction;
			Out.Diagnostics.Add(MoveTemp(Diagnostic));
		}

		FString JoinNodeNames(const TArray<FName>& Names)
		{
			FString Result;
			for (int32 Index = 0; Index < Names.Num(); ++Index)
			{
				if (Index > 0) { Result += TEXT(", "); }
				Result += Names[Index].ToString();
			}
			return Result;
		}

		std::vector<float> ToFloatVector(const TArray<float>& Values)
		{
			std::vector<float> Result;
			Result.reserve(static_cast<size_t>(Values.Num()));
			for (const float Value : Values)
			{
				Result.push_back(Value);
			}
			return Result;
		}

		FString MakeIndexedName(const TCHAR* Prefix, const int32 Index)
		{
			return FString::Printf(TEXT("%s.%d"), Prefix, Index);
		}

		FString MakePortIndexedName(const TCHAR* Prefix, const int32 Index)
		{
			return FString::Printf(TEXT("%s%d"), Prefix, Index);
		}
	}

	FString MakePortKey(const FName Node, const FName Port)
	{
		return FString::Printf(TEXT("%s.%s"), *Node.ToString(), *Port.ToString());
	}

	const CirrovaContainer::FPortId* FCirrovaCompiledTopology::FindPort(const FName Node, const FName Port) const
	{
		return PortIds.Find(MakePortKey(Node, Port));
	}

	CirrovaContainer::FNodeId FCirrovaCompiledTopology::Node(const FName StableId) const
	{
		if (const CirrovaContainer::FNodeId* Found = NodeIds.Find(StableId))
		{
			return *Found;
		}
		return CirrovaContainer::FNodeId{};
	}

	CirrovaContainer::FPortId FCirrovaCompiledTopology::Port(const FName StableId, const FName Port) const
	{
		if (const CirrovaContainer::FPortId* Found = PortIds.Find(MakePortKey(StableId, Port)))
		{
			return *Found;
		}
		return CirrovaContainer::FPortId{};
	}

	bool FCirrovaCompiledTopology::HasErrors() const
	{
		for (const FCirrovaTopologyDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { return true; }
		}
		return false;
	}

	const FCirrovaTopologyDiagnostic* FCirrovaCompiledTopology::FirstError() const
	{
		for (const FCirrovaTopologyDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { return &Diagnostic; }
		}
		return nullptr;
	}

	FCirrovaVehicleTopologySpec GenerateStandardPreset(const FCirrovaStandardPresetParams& Params)
	{
		FCirrovaVehicleTopologySpec Spec;
		Spec.bTracked = Params.bTracked;

		TMap<int32, int32> ActiveToWheelStable;
		for (int32 WheelIndex = 0; WheelIndex < Params.Wheels.Num(); ++WheelIndex)
		{
			const FCirrovaPresetWheel& Wheel = Params.Wheels[WheelIndex];
			const int32 ActiveIndex = Wheel.ActiveIndex != INDEX_NONE ? Wheel.ActiveIndex : WheelIndex;
			if (!ActiveToWheelStable.Contains(ActiveIndex))
			{
				ActiveToWheelStable.Add(ActiveIndex, Wheel.StableId);
			}
		}
		auto ResolveWheelStable = [&ActiveToWheelStable](const int32 ActiveIndex) -> int32
		{
			if (const int32* Found = ActiveToWheelStable.Find(ActiveIndex))
			{
				return *Found;
			}
			return ActiveIndex;
		};

		// 底盘：挂点按车轮顺序排列，单位米（核心坐标 x/y/z 直接写入）。
		{
			FCirrovaNodeSpec Node;
			Node.StableId = FName(TEXT("Chassis"));
			Node.Kind = ENodeKind::Chassis;
			Node.MountTranslationsM.Reserve(Params.Wheels.Num());
			for (const FCirrovaPresetWheel& Wheel : Params.Wheels)
			{
				Node.MountTranslationsM.Add(Wheel.MountTranslationM);
			}
			Spec.Nodes.Add(MoveTemp(Node));
		}

		// 每轮：悬挂、转向节、车轮。
		for (const FCirrovaPresetWheel& Wheel : Params.Wheels)
		{
			{
				FCirrovaNodeSpec Node;
				Node.StableId = FName(*MakeIndexedName(TEXT("Suspension"), Wheel.StableId));
				Node.Kind = ENodeKind::Suspension;
				Node.Stiffness = Wheel.SuspensionStiffness;
				Node.Damping = Wheel.SuspensionDamping;
				Node.RestLength = Wheel.SuspensionRestLength;
				Node.MinLength = Wheel.SuspensionMinLength;
				Node.MaxLength = Wheel.SuspensionMaxLength;
				Spec.Nodes.Add(MoveTemp(Node));
			}
			{
				FCirrovaNodeSpec Node;
				Node.StableId = FName(*MakeIndexedName(TEXT("Knuckle"), Wheel.StableId));
				Node.Kind = ENodeKind::Knuckle;
				Node.MaxTorque = Wheel.KnuckleBrakeTorque;
				Spec.Nodes.Add(MoveTemp(Node));
			}
			{
				FCirrovaNodeSpec Node;
				Node.StableId = FName(*MakeIndexedName(TEXT("Wheel"), Wheel.StableId));
				Node.Kind = ENodeKind::Wheel;
				Node.WheelInertia = Wheel.WheelInertia;
				Node.WheelFrictionTorque = Wheel.FrictionTorque;
				Node.RadiusM = Wheel.RadiusM;
				Node.MaxOmegaRadPerSec = Wheel.MaxOmegaRadPerSec;
				Spec.Nodes.Add(MoveTemp(Node));
			}
		}

		FName PowerNodeName = NAME_None;
		if (!Params.bTracked)
		{
			{
				FCirrovaNodeSpec Node;
				Node.StableId = FName(TEXT("Cockpit"));
				Node.Kind = ENodeKind::Cockpit;
				Spec.Nodes.Add(MoveTemp(Node));
			}
			{
				const FCirrovaPresetPowerSource& Source = Params.PowerSource;
				FCirrovaNodeSpec Node;
				if (Source.bUseMotor)
				{
					PowerNodeName = FName(TEXT("Motor.Main"));
					Node.StableId = PowerNodeName;
					Node.Kind = ENodeKind::Motor;
					Node.bMotor = true;
					// 节点规格没有独立 MotorMaxTorque 字段，统一由 EngineMaxTorque 承载最大扭矩。
					Node.EngineMaxTorque = Source.MotorMaxTorque;
					Node.MotorMaxRPM = Source.MotorMaxRPM;
					Node.MotorInertia = Source.MotorInertia;
				}
				else
				{
					PowerNodeName = FName(TEXT("Engine.Main"));
					Node.StableId = PowerNodeName;
					Node.Kind = ENodeKind::Engine;
					Node.bMotor = false;
					Node.EngineMaxTorque = Source.EngineMaxTorque;
					Node.EngineMaxAngularVelocity = Source.EngineMaxAngularVelocity;
					Node.EngineInertia = Source.EngineInertia;
					Node.IdleAngularVelocity = Source.IdleAngularVelocity;
					Node.IdleTorqueLimit = Source.IdleTorqueLimit;
					Node.EngineBrakingTorque = Source.EngineBrakingTorque;
					Node.TorqueCurve = Source.TorqueCurve;
				}
				Spec.Nodes.Add(MoveTemp(Node));
			}
			{
				FCirrovaNodeSpec Node;
				Node.StableId = FName(TEXT("Pto"));
				Node.Kind = ENodeKind::PtoTap;
				Node.OutputCount = 4;
				Node.AxleInertia = 0.0f;
				Spec.Nodes.Add(MoveTemp(Node));
			}
			if (Params.bUseClutch)
			{
				FCirrovaNodeSpec Node;
				Node.StableId = FName(TEXT("Clutch"));
				Node.Kind = ENodeKind::Clutch;
				Node.MaxTorque = Params.ClutchMaxTorque;
				Spec.Nodes.Add(MoveTemp(Node));
			}
			{
				FCirrovaNodeSpec Node;
				Node.StableId = FName(TEXT("Gearbox"));
				Node.Kind = ENodeKind::Gearbox;
				Node.ForwardRatios = Params.ForwardRatios;
				Node.ReverseRatios = Params.ReverseRatios;
				Node.FinalDriveRatio = Params.FinalDriveRatio;
				Node.GearboxInertia = Params.GearboxInertia;
				Spec.Nodes.Add(MoveTemp(Node));
			}
			for (const FCirrovaPresetAxle& Axle : Params.DrivenAxles)
			{
				FCirrovaNodeSpec Node;
				Node.StableId = FName(*MakeIndexedName(TEXT("Axle"), Axle.ConfigIndex));
				Node.Kind = Axle.bDifferential ? ENodeKind::Differential : ENodeKind::Axle;
				Node.OutputCount = Axle.ActiveWheelIndices.Num();
				Node.bDifferential = Axle.bDifferential;
				Node.DifferentialMaxTorque = Axle.DifferentialMaxTorque;
				Node.AxleInertia = Axle.AxleInertia;
				Node.bSpeedRatioMode = Axle.bSpeedRatioMode;
				Node.LimitedSlipRatio = Axle.LimitedSlipRatio;
				Node.LeftRightSplit = Axle.LeftRightSplit;
				if (Axle.bDifferential && Node.OutputCount == 2)
				{
					const float Split = std::isfinite(Axle.LeftRightSplit)
						? std::clamp(Axle.LeftRightSplit, 0.0f, 1.0f)
						: 0.5f;
					Node.OutputWeights.Add(1.0f - Split);
					Node.OutputWeights.Add(Split);
				}
				Spec.Nodes.Add(MoveTemp(Node));
			}
			if (Params.DrivenAxles.Num() > 1)
			{
				FCirrovaNodeSpec Node;
				Node.StableId = FName(TEXT("Center"));
				Node.Kind = Params.bUseCenterDifferential
					? ENodeKind::CenterDifferential
					: ENodeKind::CenterAxle;
				Node.OutputCount = Params.DrivenAxles.Num();
				Node.bDifferential = Params.bUseCenterDifferential;
				Node.DifferentialMaxTorque = Params.CenterDifferentialMaxTorque;
				Node.AxleInertia = Params.CenterAxleInertia;
				Node.LeftRightSplit = 0.5f;
				for (const FCirrovaPresetAxle& Axle : Params.DrivenAxles)
				{
					Node.OutputWeights.Add(
						std::isfinite(Axle.TorqueWeight) ? std::max(Axle.TorqueWeight, 0.0f) : 0.0f);
				}
				Spec.Nodes.Add(MoveTemp(Node));
			}
		}
		else
		{
			{
				FCirrovaNodeSpec Node;
				Node.StableId = FName(TEXT("TrackPair"));
				Node.Kind = ENodeKind::TrackPair;
				Spec.Nodes.Add(MoveTemp(Node));
			}
			for (const FCirrovaPresetTrack& Track : Params.Tracks)
			{
				FCirrovaNodeSpec Node;
				Node.StableId = FName(*MakeIndexedName(TEXT("Track"), Track.StableId));
				Node.Kind = ENodeKind::Track;
				Node.WheelRatios = Track.WheelRatios;
				Node.TrackInertia = Track.InertiaKgM2;
				Node.TrackMaxBrakeTorque = Track.MaxBrakeTorqueNm;
				Node.OutputCount = Track.WheelRatios.Num();
				Spec.Nodes.Add(MoveTemp(Node));
			}
		}

		// 提供者表。
		{
			FCirrovaProviderEntry Provider;
			Provider.Role = FName(TEXT("Chassis"));
			Provider.Kind = EProviderKind::Chassis;
			Provider.Node = FName(TEXT("Chassis"));
			Spec.Providers.Add(Provider);
		}
		for (const FCirrovaPresetWheel& Wheel : Params.Wheels)
		{
			const FName Role = FName(*MakeIndexedName(TEXT("Wheel"), Wheel.StableId));
			FCirrovaProviderEntry Provider;
			Provider.Role = Role;
			Provider.Kind = EProviderKind::WheelEnd;
			Provider.Node = Role;
			Provider.StableId = Wheel.StableId;
			Spec.Providers.Add(Provider);
		}
		if (!Params.bTracked)
		{
			{
				FCirrovaProviderEntry Provider;
				Provider.Role = FName(TEXT("PowerSource"));
				Provider.Kind = EProviderKind::PowerSource;
				Provider.Node = PowerNodeName;
				Provider.bPrimary = true;
				Spec.Providers.Add(Provider);
			}
			{
				FCirrovaProviderEntry Provider;
				Provider.Role = FName(TEXT("Input"));
				Provider.Kind = EProviderKind::Input;
				Provider.Node = FName(TEXT("Cockpit"));
				Spec.Providers.Add(Provider);
			}
			{
				FCirrovaProviderEntry Provider;
				Provider.Role = FName(TEXT("Gearbox"));
				Provider.Kind = EProviderKind::Gearbox;
				Provider.Node = FName(TEXT("Gearbox"));
				Spec.Providers.Add(Provider);
			}
			if (Params.bUseClutch)
			{
				FCirrovaProviderEntry Provider;
				Provider.Role = FName(TEXT("Clutch"));
				Provider.Kind = EProviderKind::Clutch;
				Provider.Node = FName(TEXT("Clutch"));
				Spec.Providers.Add(Provider);
			}
			{
				FCirrovaProviderEntry Provider;
				Provider.Role = FName(TEXT("Pto"));
				Provider.Kind = EProviderKind::Pto;
				Provider.Node = FName(TEXT("Pto"));
				Spec.Providers.Add(Provider);
			}
			for (const FCirrovaPresetAxle& Axle : Params.DrivenAxles)
			{
				const FName AxleName = FName(*MakeIndexedName(TEXT("Axle"), Axle.ConfigIndex));
				FCirrovaProviderEntry Provider;
				Provider.Role = AxleName;
				Provider.Kind = EProviderKind::Axle;
				Provider.Node = AxleName;
				Provider.StableId = Axle.StableId;
				Spec.Providers.Add(Provider);
			}
			Spec.PrimaryPowerSource = PowerNodeName;
		}
		else
		{
			for (const FCirrovaPresetTrack& Track : Params.Tracks)
			{
				const FName TrackName = FName(*MakeIndexedName(TEXT("Track"), Track.StableId));
				FCirrovaProviderEntry Provider;
				Provider.Role = TrackName;
				Provider.Kind = EProviderKind::Track;
				Provider.Node = TrackName;
				Provider.StableId = Track.StableId;
				Spec.Providers.Add(Provider);
			}
			Spec.PrimaryPowerSource = NAME_None;
		}

		auto AddEdge = [&Spec](
			const FName SourceNode,
			const FName SourcePort,
			const FName TargetNode,
			const FName TargetPort)
		{
			FCirrovaEdgeSpec Edge;
			Edge.StableId = NAME_None;
			Edge.SourceNode = SourceNode;
			Edge.SourcePort = SourcePort;
			Edge.TargetNode = TargetNode;
			Edge.TargetPort = TargetPort;
			Spec.Edges.Add(MoveTemp(Edge));
		};

		// 旧 BuildRuntime 的先建边部分：中心轴→轮轴，随后控制/动力链。
		if (!Params.bTracked)
		{
			const int32 AxleCount = Params.DrivenAxles.Num();
			if (AxleCount > 1)
			{
				for (int32 AxleIndex = 0; AxleIndex < AxleCount; ++AxleIndex)
				{
					const FName AxleName =
						FName(*MakeIndexedName(TEXT("Axle"), Params.DrivenAxles[AxleIndex].ConfigIndex));
					const FName CenterOutput = FName(*MakePortIndexedName(TEXT("out"), AxleIndex));
					AddEdge(FName(TEXT("Center")), CenterOutput, AxleName, FName(TEXT("in")));
				}
			}
			AddEdge(FName(TEXT("Cockpit")), FName(TEXT("throttle")), PowerNodeName, FName(TEXT("throttle")));
			AddEdge(FName(TEXT("Cockpit")), FName(TEXT("gear")), FName(TEXT("Gearbox")), FName(TEXT("gear")));
			AddEdge(PowerNodeName, FName(TEXT("shaft")), FName(TEXT("Pto")), FName(TEXT("in")));
			if (Params.bUseClutch)
			{
				AddEdge(FName(TEXT("Pto")), FName(TEXT("out0")), FName(TEXT("Clutch")), FName(TEXT("in")));
				AddEdge(FName(TEXT("Clutch")), FName(TEXT("out")), FName(TEXT("Gearbox")), FName(TEXT("in")));
			}
			else
			{
				AddEdge(FName(TEXT("Pto")), FName(TEXT("out0")), FName(TEXT("Gearbox")), FName(TEXT("in")));
			}
			if (AxleCount == 1)
			{
				const FName AxleName =
					FName(*MakeIndexedName(TEXT("Axle"), Params.DrivenAxles[0].ConfigIndex));
				AddEdge(FName(TEXT("Gearbox")), FName(TEXT("out")), AxleName, FName(TEXT("in")));
			}
			else if (AxleCount > 1)
			{
				AddEdge(FName(TEXT("Gearbox")), FName(TEXT("out")), FName(TEXT("Center")), FName(TEXT("in")));
			}
		}
		else
		{
			for (const FCirrovaPresetTrack& Track : Params.Tracks)
			{
				const FName TrackName = FName(*MakeIndexedName(TEXT("Track"), Track.StableId));
				const FName PairDrivePort = Track.Side == 1 ? FName(TEXT("right_drive")) : FName(TEXT("left_drive"));
				AddEdge(FName(TEXT("TrackPair")), PairDrivePort, TrackName, FName(TEXT("drive")));
			}
		}

		// 旧 BuildRuntime 的逐轮边：空间链 4 条，随后该轮驱动边。
		for (int32 WheelIndex = 0; WheelIndex < Params.Wheels.Num(); ++WheelIndex)
		{
			const FCirrovaPresetWheel& Wheel = Params.Wheels[WheelIndex];
			const int32 ActiveIndex = Wheel.ActiveIndex != INDEX_NONE ? Wheel.ActiveIndex : WheelIndex;
			const FName SuspensionName = FName(*MakeIndexedName(TEXT("Suspension"), Wheel.StableId));
			const FName KnuckleName = FName(*MakeIndexedName(TEXT("Knuckle"), Wheel.StableId));
			const FName WheelName = FName(*MakeIndexedName(TEXT("Wheel"), Wheel.StableId));
			const FName MountPort = FName(*MakePortIndexedName(TEXT("mount"), ActiveIndex));
			AddEdge(FName(TEXT("Chassis")), MountPort, SuspensionName, FName(TEXT("top")));
			AddEdge(SuspensionName, FName(TEXT("bottom")), KnuckleName, FName(TEXT("top")));
			AddEdge(KnuckleName, FName(TEXT("bottom")), WheelName, FName(TEXT("mount")));
			AddEdge(KnuckleName, FName(TEXT("shaft")), WheelName, FName(TEXT("shaft")));
			if (!Params.bTracked)
			{
				for (const FCirrovaPresetAxle& Axle : Params.DrivenAxles)
				{
					const int32 OutputIndex = Axle.ActiveWheelIndices.IndexOfByKey(ActiveIndex);
					if (OutputIndex == INDEX_NONE) { continue; }
					const FName AxleName = FName(*MakeIndexedName(TEXT("Axle"), Axle.ConfigIndex));
					const FName AxleOutput = FName(*MakePortIndexedName(TEXT("out"), OutputIndex));
					AddEdge(AxleName, AxleOutput, WheelName, FName(TEXT("shaft")));
					break;
				}
			}
			else
			{
				for (const FCirrovaPresetTrack& Track : Params.Tracks)
				{
					const int32 LocalIndex = Track.ActiveWheelIndices.IndexOfByKey(ActiveIndex);
					if (LocalIndex == INDEX_NONE) { continue; }
					const FName TrackName = FName(*MakeIndexedName(TEXT("Track"), Track.StableId));
					const FName TrackWheelPort = FName(*MakePortIndexedName(TEXT("wheel"), LocalIndex));
					AddEdge(TrackName, TrackWheelPort, WheelName, FName(TEXT("shaft")));
					break;
				}
			}
		}

		auto AddObservation = [&Spec](
			const FString& StableKey,
			const FName Node,
			const FName Port,
			const bool bPrimaryTachometer)
		{
			FCirrovaObservationSpec Observation;
			Observation.StableKey = FName(*StableKey);
			Observation.Node = Node;
			Observation.Port = Port;
			Observation.Kind = EObservationKind::RotationalOmega;
			Observation.Phase = ECirrovaSamplePhase::PostSolveResult;
			Observation.Unit = ECirrovaOutputUnit::RadiansPerSecond;
			Observation.bPrimaryTachometer = bPrimaryTachometer;
			Observation.bContinuous = true;
			Spec.Observations.Add(MoveTemp(Observation));
		};

		if (!Params.bTracked)
		{
			const FString PowerKey = Params.PowerSource.bUseMotor
				? TEXT("Motor.Main.Shaft.Omega")
				: TEXT("Engine.Main.Shaft.Omega");
			AddObservation(PowerKey, PowerNodeName, FName(TEXT("shaft")), true);

			const FName PtoNode = FName(TEXT("Pto"));
			AddObservation(TEXT("Pto.Input.Omega"), PtoNode, FName(TEXT("in")), false);
			AddObservation(TEXT("Pto.Output.Omega"), PtoNode, FName(TEXT("out0")), false);
			for (int32 Anchor = 0; Anchor < 3; ++Anchor)
			{
				const FString Key = FString::Printf(TEXT("Pto.Anchor.%d.Omega"), Anchor);
				const FName Port = FName(*MakePortIndexedName(TEXT("out"), Anchor + 1));
				AddObservation(Key, PtoNode, Port, false);
			}
			if (Params.bUseClutch)
			{
				const FName ClutchNode = FName(TEXT("Clutch"));
				AddObservation(TEXT("Clutch.Input.Omega"), ClutchNode, FName(TEXT("in")), false);
				AddObservation(TEXT("Clutch.Output.Omega"), ClutchNode, FName(TEXT("out")), false);
			}
			{
				const FName GearboxNode = FName(TEXT("Gearbox"));
				AddObservation(TEXT("Gearbox.Input.Omega"), GearboxNode, FName(TEXT("in")), false);
				AddObservation(TEXT("Gearbox.Output.Omega"), GearboxNode, FName(TEXT("out")), false);
			}
			if (Params.DrivenAxles.Num() > 1)
			{
				const FName CenterNode = FName(TEXT("Center"));
				AddObservation(TEXT("CenterAxle.Input.Omega"), CenterNode, FName(TEXT("in")), false);
				for (int32 OutputIndex = 0; OutputIndex < Params.DrivenAxles.Num(); ++OutputIndex)
				{
					const FString Key = FString::Printf(TEXT("CenterAxle.Output.%d.Omega"), OutputIndex);
					const FName Port = FName(*MakePortIndexedName(TEXT("out"), OutputIndex));
					AddObservation(Key, CenterNode, Port, false);
				}
			}
			for (const FCirrovaPresetAxle& Axle : Params.DrivenAxles)
			{
				const FName AxleName = FName(*MakeIndexedName(TEXT("Axle"), Axle.ConfigIndex));
				const FString InputKey = FString::Printf(TEXT("Axle.%d.Input.Omega"), Axle.ConfigIndex);
				AddObservation(InputKey, AxleName, FName(TEXT("in")), false);
				for (int32 OutputIndex = 0; OutputIndex < Axle.ActiveWheelIndices.Num(); ++OutputIndex)
				{
					const FString OutputKey =
						FString::Printf(TEXT("Axle.%d.Output.%d.Omega"), Axle.ConfigIndex, OutputIndex);
					const FName Port = FName(*MakePortIndexedName(TEXT("out"), OutputIndex));
					AddObservation(OutputKey, AxleName, Port, false);
				}
			}
			for (const FCirrovaPresetWheel& Wheel : Params.Wheels)
			{
				const FName WheelName = FName(*MakeIndexedName(TEXT("Wheel"), Wheel.StableId));
				const FString Key = FString::Printf(TEXT("Wheel.%d.Shaft.Omega"), Wheel.StableId);
				AddObservation(Key, WheelName, FName(TEXT("shaft")), false);
			}
		}
		else
		{
			for (const FCirrovaPresetTrack& Track : Params.Tracks)
			{
				const FName TrackName = FName(*MakeIndexedName(TEXT("Track"), Track.StableId));
				const FString Key = FString::Printf(TEXT("Track.%d.Drive.Omega"), Track.StableId);
				AddObservation(Key, TrackName, FName(TEXT("drive")), false);
			}
		}

		for (const FCirrovaObservationSpec& Observation : Spec.Observations)
		{
			Spec.Outputs.Add(MakeOutputFromObservation(Observation));
		}

		if (!Params.bTracked)
		{
			auto AddAnchor = [&Spec](const TCHAR* Name, const FName Node, const FName Port)
			{
				FCirrovaAnchorSpec Anchor;
				Anchor.Name = FName(Name);
				Anchor.Node = Node;
				Anchor.Port = Port;
				Spec.Anchors.Add(MoveTemp(Anchor));
			};
			const FName PtoNode = FName(TEXT("Pto"));
			AddAnchor(TEXT("Pto1"), PtoNode, FName(TEXT("out1")));
			AddAnchor(TEXT("Pto2"), PtoNode, FName(TEXT("out2")));
			AddAnchor(TEXT("Pto3"), PtoNode, FName(TEXT("out3")));
		}

		auto AddAlias = [&Spec](const FString& StableKey, const FName Node, const FName Port)
		{
			FCirrovaRotationAliasSpec Alias;
			Alias.StableKey = StableKey;
			Alias.Node = Node;
			Alias.Port = Port;
			Spec.RotationAliases.Add(MoveTemp(Alias));
		};

		if (!Params.bTracked)
		{
			AddAlias(
				Params.PowerSource.bUseMotor ? TEXT("Motor.Main.Shaft") : TEXT("Engine.Main.Shaft"),
				PowerNodeName,
				FName(TEXT("shaft")));
			const FName PtoNode = FName(TEXT("Pto"));
			AddAlias(TEXT("Pto.Input"), PtoNode, FName(TEXT("in")));
			AddAlias(TEXT("Pto.Output"), PtoNode, FName(TEXT("out0")));
			for (int32 Anchor = 0; Anchor < 3; ++Anchor)
			{
				const FString Key = FString::Printf(TEXT("Pto.Anchor.%d"), Anchor);
				const FName Port = FName(*MakePortIndexedName(TEXT("out"), Anchor + 1));
				AddAlias(Key, PtoNode, Port);
			}
			if (Params.bUseClutch)
			{
				const FName ClutchNode = FName(TEXT("Clutch"));
				AddAlias(TEXT("Clutch.Input"), ClutchNode, FName(TEXT("in")));
				AddAlias(TEXT("Clutch.Output"), ClutchNode, FName(TEXT("out")));
			}
			{
				const FName GearboxNode = FName(TEXT("Gearbox"));
				AddAlias(TEXT("Gearbox.Input"), GearboxNode, FName(TEXT("in")));
				AddAlias(TEXT("Gearbox.Output"), GearboxNode, FName(TEXT("out")));
			}
			for (const FCirrovaPresetAxle& Axle : Params.DrivenAxles)
			{
				const FName AxleName = FName(*MakeIndexedName(TEXT("Axle"), Axle.ConfigIndex));
				AddAlias(FString::Printf(TEXT("Axle.%d.Input"), Axle.ConfigIndex), AxleName, FName(TEXT("in")));
				for (int32 OutputIndex = 0; OutputIndex < Axle.ActiveWheelIndices.Num(); ++OutputIndex)
				{
					const FString Key =
						FString::Printf(TEXT("Axle.%d.Output.%d"), Axle.ConfigIndex, OutputIndex);
					const FName Port = FName(*MakePortIndexedName(TEXT("out"), OutputIndex));
					AddAlias(Key, AxleName, Port);
				}
			}
			if (Params.DrivenAxles.Num() > 1)
			{
				const FName CenterNode = FName(TEXT("Center"));
				AddAlias(TEXT("CenterAxle.Input"), CenterNode, FName(TEXT("in")));
				for (int32 OutputIndex = 0; OutputIndex < Params.DrivenAxles.Num(); ++OutputIndex)
				{
					const FString Key = FString::Printf(TEXT("CenterAxle.Output.%d"), OutputIndex);
					const FName Port = FName(*MakePortIndexedName(TEXT("out"), OutputIndex));
					AddAlias(Key, CenterNode, Port);
				}
			}
			for (const FCirrovaPresetWheel& Wheel : Params.Wheels)
			{
				const FName WheelName = FName(*MakeIndexedName(TEXT("Wheel"), Wheel.StableId));
				AddAlias(FString::Printf(TEXT("Wheel.%d.Shaft"), Wheel.StableId), WheelName, FName(TEXT("shaft")));
			}
		}
		else
		{
			for (const FCirrovaPresetTrack& Track : Params.Tracks)
			{
				const FName TrackName = FName(*MakeIndexedName(TEXT("Track"), Track.StableId));
				AddAlias(FString::Printf(TEXT("Track.%d"), Track.StableId), TrackName, FName(TEXT("drive")));
			}
			// 旧履带路径同样登记轮轴旋转端口，用于网络状态与快照恢复。
			for (const FCirrovaPresetWheel& Wheel : Params.Wheels)
			{
				const FName WheelName = FName(*MakeIndexedName(TEXT("Wheel"), Wheel.StableId));
				AddAlias(FString::Printf(TEXT("Wheel.%d.Shaft"), Wheel.StableId), WheelName, FName(TEXT("shaft")));
			}
		}

		// 保持与旧 BuildRuntime 相同的节点创建顺序，使求解器顺序与数值基线一致。
		auto NodeOrderRank = [&Params](const FCirrovaNodeSpec& Node) -> int32
		{
			if (Params.bTracked)
			{
				switch (Node.Kind)
				{
				case ENodeKind::Chassis: return 0;
				case ENodeKind::TrackPair: return 1;
				case ENodeKind::Track: return 2;
				// 逐轮悬挂/转向节/车轮保持旧循环的交错顺序。
				case ENodeKind::Suspension:
				case ENodeKind::Knuckle:
				case ENodeKind::Wheel: return 10;
				default: return 20;
				}
			}
			switch (Node.Kind)
			{
			case ENodeKind::Axle:
			case ENodeKind::Differential:
			case ENodeKind::CenterAxle:
			case ENodeKind::CenterDifferential:
				return 0;
			case ENodeKind::Cockpit: return 1;
			case ENodeKind::Chassis: return 2;
			case ENodeKind::Engine:
			case ENodeKind::Motor:
				return 3;
			case ENodeKind::PtoTap: return 4;
			case ENodeKind::Clutch: return 5;
			case ENodeKind::Gearbox: return 6;
			// 逐轮悬挂/转向节/车轮保持旧循环的交错顺序。
			case ENodeKind::Suspension:
			case ENodeKind::Knuckle:
			case ENodeKind::Wheel: return 10;
			default: return 20;
			}
		};
		TArray<FCirrovaNodeSpec> OrderedNodes;
		OrderedNodes.Reserve(Spec.Nodes.Num());
		TArray<int32> OrderRanks;
		OrderRanks.Reserve(Spec.Nodes.Num());
		for (const FCirrovaNodeSpec& Node : Spec.Nodes)
		{
			OrderedNodes.Add(Node);
			OrderRanks.Add(NodeOrderRank(Node));
		}
		for (int32 Index = 1; Index < OrderedNodes.Num(); ++Index)
		{
			FCirrovaNodeSpec Node = OrderedNodes[Index];
			const int32 Rank = OrderRanks[Index];
			int32 InsertIndex = Index;
			while (InsertIndex > 0 && OrderRanks[InsertIndex - 1] > Rank)
			{
				OrderedNodes[InsertIndex] = OrderedNodes[InsertIndex - 1];
				OrderRanks[InsertIndex] = OrderRanks[InsertIndex - 1];
				--InsertIndex;
			}
			OrderedNodes[InsertIndex] = MoveTemp(Node);
			OrderRanks[InsertIndex] = Rank;
		}
		Spec.Nodes = MoveTemp(OrderedNodes);

		return Spec;
	}

	bool CompileTopology(
		const FCirrovaVehicleTopologySpec& Spec,
		CirrovaContainer::FGraph& Graph,
		const uint64 Capabilities,
		FCirrovaCompiledTopology& Out,
		const bool bCompileGraph)
	{
		Out = FCirrovaCompiledTopology{};

		// 1. 规格校验：节点/提供者/参数/宿主能力。
		TMap<FName, ENodeKind> NodeKinds;
		TSet<FName> SeenNodeIds;
		bool bSpecHasRotationalPower = false;

		for (const FCirrovaNodeSpec& Node : Spec.Nodes)
		{
			if (Node.StableId.IsNone())
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.DuplicateStableId"),
					Node.StableId,
					NAME_None,
					NAME_None,
					NAME_None,
					TEXT("non-empty unique StableId"),
					TEXT("None"),
					TEXT("节点缺少 StableId。"),
					TEXT("为每个拓扑节点设置唯一且非空的 StableId。"));
			}
			else if (SeenNodeIds.Contains(Node.StableId))
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.DuplicateStableId"),
					Node.StableId,
					NAME_None,
					NAME_None,
					NAME_None,
					TEXT("unique StableId"),
					Node.StableId.ToString(),
					FString::Printf(TEXT("节点 StableId %s 重复。"), *Node.StableId.ToString()),
					TEXT("为每个拓扑节点设置唯一 StableId。"));
			}
			else
			{
				SeenNodeIds.Add(Node.StableId);
				NodeKinds.Add(Node.StableId, Node.Kind);
			}

			if (IsRotationalPowerNodeKind(Node.Kind))
			{
				bSpecHasRotationalPower = true;
			}

			const auto CheckFinite = [&Out, &Node](const float Value, const TCHAR* Field)
			{
				if (!std::isfinite(Value))
				{
					AddDiagnostic(
						Out,
						TEXT("Topology.InvalidParameter"),
						Node.StableId,
						NAME_None,
						NAME_None,
						NAME_None,
						TEXT("finite value"),
						Field,
						FString::Printf(
							TEXT("节点 %s 的参数 %s 不是有限数值。"),
							*Node.StableId.ToString(),
							Field),
						TEXT("为该参数提供有限数值。"));
				}
			};

			switch (Node.Kind)
			{
			case ENodeKind::Chassis:
				for (const FVector& Mount : Node.MountTranslationsM)
				{
					if (!std::isfinite(Mount.X) || !std::isfinite(Mount.Y) || !std::isfinite(Mount.Z))
					{
						AddDiagnostic(
							Out,
							TEXT("Topology.InvalidParameter"),
							Node.StableId,
							NAME_None,
							NAME_None,
							NAME_None,
							TEXT("finite mount translation"),
							FString::Printf(TEXT("(%f, %f, %f)"), Mount.X, Mount.Y, Mount.Z),
							FString::Printf(TEXT("节点 %s 的挂点坐标不是有限数值。"), *Node.StableId.ToString()),
							TEXT("检查底盘挂点坐标。"));
					}
				}
				break;
			case ENodeKind::Suspension:
				CheckFinite(Node.Stiffness, TEXT("Stiffness"));
				CheckFinite(Node.Damping, TEXT("Damping"));
				CheckFinite(Node.RestLength, TEXT("RestLength"));
				CheckFinite(Node.MinLength, TEXT("MinLength"));
				CheckFinite(Node.MaxLength, TEXT("MaxLength"));
				break;
			case ENodeKind::Knuckle:
				CheckFinite(Node.MaxTorque, TEXT("MaxTorque"));
				break;
			case ENodeKind::Wheel:
				CheckFinite(Node.WheelInertia, TEXT("WheelInertia"));
				CheckFinite(Node.WheelFrictionTorque, TEXT("WheelFrictionTorque"));
				CheckFinite(Node.RadiusM, TEXT("RadiusM"));
				CheckFinite(Node.MaxOmegaRadPerSec, TEXT("MaxOmegaRadPerSec"));
				break;
			case ENodeKind::Cockpit:
				break;
			case ENodeKind::Engine:
				CheckFinite(Node.EngineMaxTorque, TEXT("EngineMaxTorque"));
				CheckFinite(Node.EngineMaxAngularVelocity, TEXT("EngineMaxAngularVelocity"));
				CheckFinite(Node.EngineInertia, TEXT("EngineInertia"));
				CheckFinite(Node.IdleAngularVelocity, TEXT("IdleAngularVelocity"));
				CheckFinite(Node.IdleTorqueLimit, TEXT("IdleTorqueLimit"));
				CheckFinite(Node.EngineBrakingTorque, TEXT("EngineBrakingTorque"));
				for (const FCirrovaNodeSpec::FTorqueCurvePoint& Point : Node.TorqueCurve)
				{
					CheckFinite(Point.SpeedRatio, TEXT("TorqueCurve.SpeedRatio"));
					CheckFinite(Point.TorqueScale, TEXT("TorqueCurve.TorqueScale"));
				}
				break;
			case ENodeKind::Motor:
				CheckFinite(Node.EngineMaxTorque, TEXT("MotorMaxTorque"));
				CheckFinite(Node.MotorMaxRPM, TEXT("MotorMaxRPM"));
				CheckFinite(Node.MotorInertia, TEXT("MotorInertia"));
				break;
			case ENodeKind::Clutch:
				CheckFinite(Node.MaxTorque, TEXT("ClutchMaxTorque"));
				break;
			case ENodeKind::Gearbox:
				for (const float Ratio : Node.ForwardRatios)
				{
					CheckFinite(Ratio, TEXT("ForwardRatios"));
				}
				for (const float Ratio : Node.ReverseRatios)
				{
					CheckFinite(Ratio, TEXT("ReverseRatios"));
				}
				CheckFinite(Node.FinalDriveRatio, TEXT("FinalDriveRatio"));
				CheckFinite(Node.GearboxInertia, TEXT("GearboxInertia"));
				break;
			case ENodeKind::PtoTap:
				break;
			case ENodeKind::Axle:
			case ENodeKind::CenterAxle:
				if (Node.OutputCount < 0)
				{
					AddDiagnostic(
						Out,
						TEXT("Topology.InvalidParameter"),
						Node.StableId,
						NAME_None,
						NAME_None,
						NAME_None,
						TEXT(">= 0"),
						FString::FromInt(Node.OutputCount),
						FString::Printf(TEXT("轴节点 %s 的输出数不能为负。"), *Node.StableId.ToString()),
						TEXT("修正 OutputCount。"));
				}
				CheckFinite(Node.AxleInertia, TEXT("AxleInertia"));
				break;
			case ENodeKind::Differential:
			case ENodeKind::CenterDifferential:
				if (Node.OutputCount < 0)
				{
					AddDiagnostic(
						Out,
						TEXT("Topology.InvalidParameter"),
						Node.StableId,
						NAME_None,
						NAME_None,
						NAME_None,
						TEXT(">= 0"),
						FString::FromInt(Node.OutputCount),
						FString::Printf(TEXT("差速器节点 %s 的输出数不能为负。"), *Node.StableId.ToString()),
						TEXT("修正 OutputCount。"));
				}
				CheckFinite(Node.DifferentialMaxTorque, TEXT("DifferentialMaxTorque"));
				CheckFinite(Node.AxleInertia, TEXT("AxleInertia"));
				CheckFinite(Node.LimitedSlipRatio, TEXT("LimitedSlipRatio"));
				CheckFinite(Node.LeftRightSplit, TEXT("LeftRightSplit"));
				for (const float Weight : Node.OutputWeights)
				{
					CheckFinite(Weight, TEXT("OutputWeights"));
				}
				break;
			case ENodeKind::TrackPair:
				break;
			case ENodeKind::Track:
				for (const float Ratio : Node.WheelRatios)
				{
					CheckFinite(Ratio, TEXT("WheelRatios"));
				}
				CheckFinite(Node.TrackInertia, TEXT("TrackInertia"));
				CheckFinite(Node.TrackMaxBrakeTorque, TEXT("TrackMaxBrakeTorque"));
				break;
			case ENodeKind::SignalSplitter:
				if (Node.SignalOutputCount < 0)
				{
					AddDiagnostic(
						Out,
						TEXT("Topology.InvalidParameter"),
						Node.StableId,
						NAME_None,
						NAME_None,
						NAME_None,
						TEXT(">= 0"),
						FString::FromInt(Node.SignalOutputCount),
						FString::Printf(TEXT("信号分发节点 %s 的输出数不能为负。"), *Node.StableId.ToString()),
						TEXT("修正 SignalOutputCount。"));
				}
				break;
			default:
				AddDiagnostic(
					Out,
					TEXT("Topology.UnknownNode"),
					Node.StableId,
					NAME_None,
					NAME_None,
					NAME_None,
					TEXT("supported ENodeKind"),
					FString::FromInt(static_cast<int32>(Node.Kind)),
					FString::Printf(TEXT("节点 %s 使用了不受支持的节点种类。"), *Node.StableId.ToString()),
					TEXT("使用标准节点种类。"));
				break;
			}
		}

		TSet<FName> SeenProviderRoles;
		for (const FCirrovaProviderEntry& Provider : Spec.Providers)
		{
			if (Provider.Role.IsNone() || SeenProviderRoles.Contains(Provider.Role))
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.DuplicateProvider"),
					Provider.Node,
					NAME_None,
					NAME_None,
					NAME_None,
					TEXT("unique non-empty provider role"),
					Provider.Role.IsNone() ? TEXT("None") : Provider.Role.ToString(),
					Provider.Role.IsNone()
						? TEXT("提供者条目缺少 Role。")
						: FString::Printf(TEXT("提供者角色 %s 重复。"), *Provider.Role.ToString()),
					TEXT("保证提供者 Role 非空且唯一。"));
			}
			else
			{
				SeenProviderRoles.Add(Provider.Role);
			}

			const ENodeKind* NodeKind = NodeKinds.Find(Provider.Node);
			if (!NodeKind)
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.UnknownNode"),
					Provider.Node,
					NAME_None,
					NAME_None,
					NAME_None,
					TEXT("existing node"),
					Provider.Node.IsNone() ? TEXT("None") : Provider.Node.ToString(),
					FString::Printf(
						TEXT("提供者角色 %s 引用了不存在的节点 %s。"),
						*Provider.Role.ToString(),
						*Provider.Node.ToString()),
					TEXT("检查提供者 Node 字段。"));
			}
			else if (!DoesProviderKindMatchNodeKind(Provider.Kind, *NodeKind))
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.ProviderKindMismatch"),
					Provider.Node,
					NAME_None,
					NAME_None,
					NAME_None,
					NodeKindText(*NodeKind),
					FString::FromInt(static_cast<int32>(Provider.Kind)),
					FString::Printf(
						TEXT("提供者角色 %s 的种类与节点 %s 的种类不匹配。"),
						*Provider.Role.ToString(),
						*Provider.Node.ToString()),
					TEXT("让提供者种类与节点种类保持一致。"));
			}
		}

		if (bSpecHasRotationalPower && (Capabilities & CirrovaHostCapability::Drivetrain1D) == 0)
		{
			AddDiagnostic(
				Out,
				TEXT("Topology.UnknownCapability"),
				NAME_None,
				NAME_None,
				NAME_None,
				NAME_None,
				TEXT("Drivetrain1D"),
				FString::Printf(TEXT("%llu"), static_cast<unsigned long long>(Capabilities)),
				TEXT("拓扑包含旋转动力节点，但宿主缺少 Drivetrain1D 能力位。"),
				TEXT("为宿主启用 Drivetrain1D 能力位，或移除旋转动力节点。"));
		}

		if (Out.HasErrors())
		{
			Out.bSuccess = false;
			return false;
		}

		// 2. 添加节点并记录稳定 ID -> 容器句柄与端口描述。
		struct FNodePortInfo
		{
			FName NodeStableId;
			FName PortName;
			CirrovaContainer::FPortId PortId;
			CirrovaContainer::FPortDescriptor Desc;
		};
		TMap<uint64_t, FNodePortInfo> PortInfo;
		TMap<uint64_t, FName> NodeIdToStableId;
		bool bNodeCreationFailed = false;

		for (const FCirrovaNodeSpec& Node : Spec.Nodes)
		{
			CirrovaContainer::FNodeId NodeId;
			switch (Node.Kind)
			{
			case ENodeKind::Chassis:
			{
				std::vector<CirrovaContainer::FFrame> Mounts;
				Mounts.reserve(static_cast<size_t>(Node.MountTranslationsM.Num()));
				for (const FVector& Mount : Node.MountTranslationsM)
				{
					CirrovaContainer::FFrame Frame = CirrovaContainer::FFrame::Identity();
					Frame.Translation[0] = static_cast<float>(Mount.X);
					Frame.Translation[1] = static_cast<float>(Mount.Y);
					Frame.Translation[2] = static_cast<float>(Mount.Z);
					Mounts.push_back(Frame);
				}
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FChassis>(std::move(Mounts)));
				break;
			}
			case ENodeKind::Suspension:
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FSuspension>(
					Node.Stiffness,
					Node.Damping,
					Node.RestLength,
					Node.MinLength,
					Node.MaxLength));
				break;
			case ENodeKind::Knuckle:
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FSteeringKnuckle>(Node.MaxTorque));
				break;
			case ENodeKind::Wheel:
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FWheel>(
					Node.WheelInertia,
					Node.WheelFrictionTorque,
					Node.RadiusM,
					Node.MaxOmegaRadPerSec));
				break;
			case ENodeKind::Cockpit:
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FCockpitInput>());
				break;
			case ENodeKind::Engine:
			{
				CirrovaContainer::FEngineParams Params = CirrovaContainer::FEngineParams::Make(
					Node.EngineMaxTorque,
					Node.EngineMaxAngularVelocity,
					Node.EngineInertia);
				Params.IdleAngularVelocity = Node.IdleAngularVelocity;
				Params.IdleTorqueLimit = Node.IdleTorqueLimit;
				Params.EngineBrakingTorque = Node.EngineBrakingTorque;
				Params.Curve.reserve(static_cast<size_t>(Node.TorqueCurve.Num()));
				for (const FCirrovaNodeSpec::FTorqueCurvePoint& Point : Node.TorqueCurve)
				{
					CirrovaContainer::FTorqueCurvePoint Converted;
					Converted.SpeedRatio = Point.SpeedRatio;
					Converted.TorqueScale = Point.TorqueScale;
					Params.Curve.push_back(Converted);
				}
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FEngine>(Params));
				break;
			}
			case ENodeKind::Motor:
				// 节点规格以 EngineMaxTorque 承载电机最大扭矩。
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FMotor>(
					Node.EngineMaxTorque,
					Node.MotorMaxRPM,
					Node.MotorInertia));
				break;
			case ENodeKind::Clutch:
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FClutch>(Node.MaxTorque, 0.0f));
				break;
			case ENodeKind::Gearbox:
			{
				std::vector<float> ForwardRatios;
				ForwardRatios.reserve(static_cast<size_t>(Node.ForwardRatios.Num()));
				for (const float Ratio : Node.ForwardRatios) { ForwardRatios.push_back(Ratio); }
				std::vector<float> ReverseRatios;
				ReverseRatios.reserve(static_cast<size_t>(Node.ReverseRatios.Num()));
				for (const float Ratio : Node.ReverseRatios) { ReverseRatios.push_back(Ratio); }
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FGearbox>(
					std::move(ForwardRatios),
					std::move(ReverseRatios),
					Node.FinalDriveRatio,
					Node.GearboxInertia));
				break;
			}
			case ENodeKind::PtoTap:
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FAxle>(4, 0.0f));
				break;
			case ENodeKind::Axle:
			case ENodeKind::CenterAxle:
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FAxle>(
					static_cast<size_t>(std::max(Node.OutputCount, 0)),
					Node.AxleInertia));
				break;
			case ENodeKind::Differential:
			case ENodeKind::CenterDifferential:
			{
				const int32 OutputCount = std::max(Node.OutputCount, 0);
				auto Differential = std::make_shared<CirrovaContainer::FDifferential>(
					static_cast<size_t>(OutputCount),
					Node.DifferentialMaxTorque,
					Node.AxleInertia);
				if (Node.OutputWeights.Num() > 0)
				{
					std::vector<float> Weights;
					Weights.reserve(static_cast<size_t>(Node.OutputWeights.Num()));
					for (const float Weight : Node.OutputWeights)
					{
						Weights.push_back(std::isfinite(Weight) ? std::max(Weight, 0.0f) : 0.0f);
					}
					Differential->SetOutputWeights(std::move(Weights));
				}
				else if (OutputCount == 2)
				{
					const float Split = std::isfinite(Node.LeftRightSplit)
						? std::clamp(Node.LeftRightSplit, 0.0f, 1.0f)
						: 0.5f;
					std::vector<float> Weights;
					Weights.push_back(1.0f - Split);
					Weights.push_back(Split);
					Differential->SetOutputWeights(std::move(Weights));
				}
				if (Node.bSpeedRatioMode)
				{
					Differential->SetSpeedRatioMode(true, Node.LimitedSlipRatio);
				}
				NodeId = Graph.AddNode(Differential);
				break;
			}
			case ENodeKind::TrackPair:
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FTrackPair>());
				break;
			case ENodeKind::Track:
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FTrack>(
					ToFloatVector(Node.WheelRatios),
					Node.TrackInertia,
					Node.TrackMaxBrakeTorque));
				break;
			case ENodeKind::SignalSplitter:
			{
				const int32 SplitOutputs = Node.SignalOutputCount > 0
					? Node.SignalOutputCount
					: std::max(Node.OutputCount, 0);
				NodeId = Graph.AddNode(std::make_shared<CirrovaContainer::FSignalSplitter>(
					static_cast<size_t>(std::max(SplitOutputs, 0))));
				break;
			}
			default:
				break;
			}

			if (!NodeId.IsValid())
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.UnknownNode"),
					Node.StableId,
					NAME_None,
					NAME_None,
					NAME_None,
					TEXT("created container node"),
					NodeKindText(Node.Kind),
					FString::Printf(TEXT("无法创建节点 %s。"), *Node.StableId.ToString()),
					TEXT("检查节点参数与种类。"));
				bNodeCreationFailed = true;
				continue;
			}

			Out.NodeIds.Add(Node.StableId, NodeId);
			NodeIdToStableId.Add(NodeId.Raw(), Node.StableId);

			const CirrovaContainer::FNode* CreatedNode = Graph.GetNode(NodeId);
			if (!CreatedNode || !CreatedNode->Unit) { continue; }
			const std::vector<CirrovaContainer::FPortDescriptor> Descriptors =
				CreatedNode->Unit->PortDescriptors();
			for (size_t PortIndex = 0;
				PortIndex < Descriptors.size() && PortIndex < CreatedNode->Ports.size();
				++PortIndex)
			{
				const CirrovaContainer::FPortId PortId = CreatedNode->Ports[PortIndex];
				if (!PortId.IsValid()) { continue; }
				const FName PortName = FromStdName(Descriptors[PortIndex].Name);
				Out.PortIds.Add(MakePortKey(Node.StableId, PortName), PortId);
				FNodePortInfo Info;
				Info.NodeStableId = Node.StableId;
				Info.PortName = PortName;
				Info.PortId = PortId;
				Info.Desc = Descriptors[PortIndex];
				PortInfo.Add(PortId.Raw(), Info);
			}
		}

		if (bNodeCreationFailed)
		{
			Out.bSuccess = false;
			return false;
		}

		// 3. 连接前校验所有边。
		auto ResolveEndpoint = [&Out, &PortInfo](
			const FName Node,
			const FName Port,
			const TCHAR* Side,
			const FName OtherNode,
			const FName OtherPort) -> const FNodePortInfo*
		{
			const FString Key = MakePortKey(Node, Port);
			const CirrovaContainer::FPortId* FoundPort = Out.PortIds.Find(Key);
			if (!FoundPort || !FoundPort->IsValid())
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.UnknownPort"),
					Node,
					Port,
					OtherNode,
					OtherPort,
					TEXT("existing node.port"),
					Key,
					FString::Printf(TEXT("%s 引用了不存在的端口 %s。"), Side, *Key),
					TEXT("检查节点 StableId 与端口名，或补齐节点/端口定义。"));
				return nullptr;
			}
			const FNodePortInfo* Info = PortInfo.Find(FoundPort->Raw());
			if (!Info)
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.UnknownPort"),
					Node,
					Port,
					OtherNode,
					OtherPort,
					TEXT("existing node.port"),
					Key,
					FString::Printf(TEXT("%s 引用了不存在的端口 %s。"), Side, *Key),
					TEXT("检查节点 StableId 与端口名，或补齐节点/端口定义。"));
				return nullptr;
			}
			return Info;
		};

		TSet<FName> SeenEdgeStableIds;
		TMap<uint64_t, int32> IncidentEdgeCounts;
		bool bAnyEdgeError = false;

		for (const FCirrovaEdgeSpec& Edge : Spec.Edges)
		{
			bool bEdgePassed = true;
			if (!Edge.StableId.IsNone())
			{
				if (SeenEdgeStableIds.Contains(Edge.StableId))
				{
					AddDiagnostic(
						Out,
						TEXT("Topology.DuplicateStableId"),
						Edge.SourceNode,
						Edge.SourcePort,
						Edge.TargetNode,
						Edge.TargetPort,
						TEXT("unique edge StableId"),
						Edge.StableId.ToString(),
						FString::Printf(TEXT("边 StableId %s 重复。"), *Edge.StableId.ToString()),
						TEXT("为每条边设置唯一 StableId，或留空。"));
					bEdgePassed = false;
				}
				else
				{
					SeenEdgeStableIds.Add(Edge.StableId);
				}
			}

			const FNodePortInfo* Source = ResolveEndpoint(
				Edge.SourceNode, Edge.SourcePort, TEXT("Edge source"), Edge.TargetNode, Edge.TargetPort);
			const FNodePortInfo* Target = ResolveEndpoint(
				Edge.TargetNode, Edge.TargetPort, TEXT("Edge target"), Edge.SourceNode, Edge.SourcePort);
			if (!Source || !Target)
			{
				bAnyEdgeError = true;
				continue;
			}

			if (Edge.SourceNode == Edge.TargetNode)
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.SelfConnection"),
					Edge.SourceNode,
					Edge.SourcePort,
					Edge.TargetNode,
					Edge.TargetPort,
					TEXT("source and target on different nodes"),
					FString::Printf(
						TEXT("%s -> %s"),
						*MakePortKey(Edge.SourceNode, Edge.SourcePort),
						*MakePortKey(Edge.TargetNode, Edge.TargetPort)),
					FString::Printf(
						TEXT("节点 %s 不能在同一节点内的端口之间连接。"),
						*Edge.SourceNode.ToString()),
					TEXT("把源或目标改到不同节点。"));
				bAnyEdgeError = true;
				continue;
			}

			bool bStructuralOk = true;
			if (Source->Desc.Domain != Target->Desc.Domain)
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.DomainMismatch"),
					Edge.SourceNode,
					Edge.SourcePort,
					Edge.TargetNode,
					Edge.TargetPort,
					DomainText(Source->Desc.Domain),
					DomainText(Target->Desc.Domain),
					FString::Printf(
						TEXT("端口 %s 域为 %s，与目标 %s 域 %s 不匹配。"),
						*MakePortKey(Edge.SourceNode, Edge.SourcePort),
						DomainText(Source->Desc.Domain),
						*MakePortKey(Edge.TargetNode, Edge.TargetPort),
						DomainText(Target->Desc.Domain)),
					TEXT("连接相同物理域的端口。"));
				bStructuralOk = false;
				bEdgePassed = false;
			}

			const bool bSourceCanEmit =
				Source->Desc.Direction == CirrovaContainer::EDirection::Output
				|| Source->Desc.Direction == CirrovaContainer::EDirection::Bidirectional;
			const bool bTargetCanAccept =
				Target->Desc.Direction == CirrovaContainer::EDirection::Input
				|| Target->Desc.Direction == CirrovaContainer::EDirection::Bidirectional;
			if (!bSourceCanEmit)
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.DirectionIncompatible"),
					Edge.SourceNode,
					Edge.SourcePort,
					Edge.TargetNode,
					Edge.TargetPort,
					TEXT("Output|Bidirectional"),
					DirectionText(Source->Desc.Direction),
					FString::Printf(
						TEXT("源端口 %s 方向为 %s，不能发出连接。"),
						*MakePortKey(Edge.SourceNode, Edge.SourcePort),
						DirectionText(Source->Desc.Direction)),
					TEXT("从 Output 或 Bidirectional 端口发起连接。"));
				bStructuralOk = false;
				bEdgePassed = false;
			}
			if (!bTargetCanAccept)
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.DirectionIncompatible"),
					Edge.TargetNode,
					Edge.TargetPort,
					Edge.SourceNode,
					Edge.SourcePort,
					TEXT("Input|Bidirectional"),
					DirectionText(Target->Desc.Direction),
					FString::Printf(
						TEXT("目标端口 %s 方向为 %s，不能接收连接。"),
						*MakePortKey(Edge.TargetNode, Edge.TargetPort),
						DirectionText(Target->Desc.Direction)),
					TEXT("连接到 Input 或 Bidirectional 端口。"));
				bStructuralOk = false;
				bEdgePassed = false;
			}

			if (bStructuralOk && bEdgePassed)
			{
				const int32 SourceCount = IncidentEdgeCounts.FindRef(Source->PortId.Raw());
				const int32 TargetCount = IncidentEdgeCounts.FindRef(Target->PortId.Raw());
				bool bCapacityOk = true;
				if (static_cast<uint32>(SourceCount) >= Source->Desc.MaxConnections)
				{
					AddDiagnostic(
						Out,
						TEXT("Topology.CapacityExceeded"),
						Edge.SourceNode,
						Edge.SourcePort,
						Edge.TargetNode,
						Edge.TargetPort,
						FString::Printf(TEXT("<=%u"), Source->Desc.MaxConnections),
						FString::FromInt(SourceCount + 1),
						FString::Printf(
							TEXT("源端口 %s 连接数超过容量 %u。"),
							*MakePortKey(Edge.SourceNode, Edge.SourcePort),
							Source->Desc.MaxConnections),
						TEXT("减少该端口连接，或增加端口容量声明。"));
					bCapacityOk = false;
					bEdgePassed = false;
				}
				if (static_cast<uint32>(TargetCount) >= Target->Desc.MaxConnections)
				{
					AddDiagnostic(
						Out,
						TEXT("Topology.CapacityExceeded"),
						Edge.TargetNode,
						Edge.TargetPort,
						Edge.SourceNode,
						Edge.SourcePort,
						FString::Printf(TEXT("<=%u"), Target->Desc.MaxConnections),
						FString::FromInt(TargetCount + 1),
						FString::Printf(
							TEXT("目标端口 %s 连接数超过容量 %u。"),
							*MakePortKey(Edge.TargetNode, Edge.TargetPort),
							Target->Desc.MaxConnections),
						TEXT("减少该端口连接，或增加端口容量声明。"));
					bCapacityOk = false;
					bEdgePassed = false;
				}
				if (bCapacityOk)
				{
					IncidentEdgeCounts.FindOrAdd(Source->PortId.Raw()) = SourceCount + 1;
					IncidentEdgeCounts.FindOrAdd(Target->PortId.Raw()) = TargetCount + 1;
				}
			}

			if (!bEdgePassed) { bAnyEdgeError = true; }
		}

		if (bAnyEdgeError)
		{
			Out.bSuccess = false;
			return false;
		}

		// 4. 逐条连接边。
		bool bConnectFailed = false;
		for (const FCirrovaEdgeSpec& Edge : Spec.Edges)
		{
			const CirrovaContainer::FPortId* SourcePort =
				Out.PortIds.Find(MakePortKey(Edge.SourceNode, Edge.SourcePort));
			const CirrovaContainer::FPortId* TargetPort =
				Out.PortIds.Find(MakePortKey(Edge.TargetNode, Edge.TargetPort));
			std::string ConnectError;
			const bool bConnected = SourcePort && TargetPort && SourcePort->IsValid() && TargetPort->IsValid()
				&& Graph.Connect(*SourcePort, *TargetPort, nullptr, &ConnectError);
			if (!bConnected)
			{
				const FString Detail = ConnectError.empty() ? TEXT("端口不存在或无法连接") : FromStdString(ConnectError);
				AddDiagnostic(
					Out,
					TEXT("Topology.ConnectionRejected"),
					Edge.SourceNode,
					Edge.SourcePort,
					Edge.TargetNode,
					Edge.TargetPort,
					TEXT("connectable ports"),
					Detail,
					FString::Printf(
						TEXT("连接 %s -> %s 被图拒绝：%s"),
						*MakePortKey(Edge.SourceNode, Edge.SourcePort),
						*MakePortKey(Edge.TargetNode, Edge.TargetPort),
						*Detail),
					TEXT("修正该连接的节点/端口、域、方向或容量。"));
				bConnectFailed = true;
			}
		}

		if (bConnectFailed)
		{
			Out.bSuccess = false;
			return false;
		}

		// 5. 容器编译。
		CirrovaContainer::FCompileError CompileError;
		if (bCompileGraph && !CirrovaContainer::CompileWithCapabilities(Graph, Capabilities, Out.Compiled, &CompileError))
		{
			const TCHAR* Code = TEXT("Topology.ConnectionRejected");
			FString Expected = TEXT("locally compilable topology");
			FString Actual = FromStdString(CompileError.ToString());
			FString Suggested = TEXT("修正拓扑图的连接或能力声明。");

			switch (CompileError.Kind)
			{
			case CirrovaContainer::ECompileErrorKind::SignalCycle:
			case CirrovaContainer::ECompileErrorKind::SpatialCycle:
				Code = TEXT("Topology.Cycle");
				Expected = TEXT("acyclic graph");
				Actual = TEXT("cycle");
				Suggested = TEXT("移除信号域/空间域中的环。");
				break;
			case CirrovaContainer::ECompileErrorKind::SpatialDisconnected:
				Code = TEXT("Topology.SpatialDisconnected");
				Expected = TEXT("spatial tree connected to Chassis root");
				Actual = TEXT("disconnected spatial link");
				Suggested = TEXT("把未连通的空间链连接到 Chassis 根节点。");
				break;
			case CirrovaContainer::ECompileErrorKind::ModeUnresolved:
				Code = TEXT("Topology.ModeUnresolved");
				Expected = TEXT("resolvable module execution mode");
				Actual = TEXT("unresolved mode");
				Suggested = TEXT("检查模块端口连接与宿主能力位。");
				break;
			case CirrovaContainer::ECompileErrorKind::ModeAmbiguous:
				Code = TEXT("Topology.ModeAmbiguous");
				Expected = TEXT("unique module execution mode");
				Actual = TEXT("ambiguous mode");
				Suggested = TEXT("消除模块执行模式的歧义。");
				break;
			case CirrovaContainer::ECompileErrorKind::DuplicateStableId:
				Code = TEXT("Topology.DuplicateStableId");
				Expected = TEXT("unique stable id");
				Actual = FString::Printf(TEXT("%llu"), static_cast<unsigned long long>(CompileError.StableId));
				Suggested = TEXT("为重复稳定 ID 的节点分配唯一值。");
				break;
			case CirrovaContainer::ECompileErrorKind::UnknownCapability:
				Code = TEXT("Topology.UnknownCapability");
				Expected = TEXT("host capability");
				Actual = FString::Printf(
					TEXT("%llu"),
					static_cast<unsigned long long>(CompileError.MissingCapabilities));
				Suggested = TEXT("为宿主启用缺失的能力位。");
				break;
			case CirrovaContainer::ECompileErrorKind::DomainMismatch:
				Code = TEXT("Topology.DomainMismatch");
				Expected = TEXT("matching port domains");
				Actual = TEXT("domain mismatch");
				Suggested = TEXT("连接相同物理域的端口。");
				break;
			case CirrovaContainer::ECompileErrorKind::CapacityExceeded:
				Code = TEXT("Topology.CapacityExceeded");
				Expected = TEXT("port connection count within capacity");
				Actual = TEXT("capacity exceeded");
				Suggested = TEXT("减少端口连接或增加端口容量。");
				break;
			case CirrovaContainer::ECompileErrorKind::UnknownPort:
				Code = TEXT("Topology.UnknownPort");
				Expected = TEXT("existing node.port");
				Actual = TEXT("unknown port");
				Suggested = TEXT("检查端口引用。");
				break;
			case CirrovaContainer::ECompileErrorKind::None:
			default:
				break;
			}

			FName DiagNode = NAME_None;
			FName DiagPort = NAME_None;
			FName OtherNode = NAME_None;
			FName OtherPort = NAME_None;

			auto FillFromPort = [&PortInfo](const CirrovaContainer::FPortId PortId, FName& OutNode, FName& OutPort)
			{
				if (const FNodePortInfo* Info = PortInfo.Find(PortId.Raw()))
				{
					OutNode = Info->NodeStableId;
					OutPort = Info->PortName;
				}
			};
			if (!CompileError.Ports.empty())
			{
				FillFromPort(CompileError.Ports[0], DiagNode, DiagPort);
				if (CompileError.Ports.size() > 1)
				{
					FillFromPort(CompileError.Ports[1], OtherNode, OtherPort);
				}
			}
			if (DiagNode.IsNone() && CompileError.Node.IsValid())
			{
				if (const FName* Stable = NodeIdToStableId.Find(CompileError.Node.Raw()))
				{
					DiagNode = *Stable;
				}
			}
			if (DiagNode.IsNone() && CompileError.First.IsValid())
			{
				if (const FName* Stable = NodeIdToStableId.Find(CompileError.First.Raw()))
				{
					DiagNode = *Stable;
				}
			}
			if (OtherNode.IsNone() && CompileError.Second.IsValid())
			{
				if (const FName* Stable = NodeIdToStableId.Find(CompileError.Second.Raw()))
				{
					OtherNode = *Stable;
				}
			}

			AddDiagnostic(
				Out,
				Code,
				DiagNode,
				DiagPort,
				OtherNode,
				OtherPort,
				Expected,
				Actual,
				FromStdString(CompileError.ToString()),
				Suggested);
			Out.bSuccess = false;
			return false;
		}

		// 6. 提供者表与主动力源/主仪表解析。
		Out.Providers = Spec.Providers;
		for (const FCirrovaProviderEntry& Provider : Spec.Providers)
		{
			if (Provider.Kind == EProviderKind::PowerSource)
			{
				Out.PowerSourceNodes.Add(Provider.Node);
				Out.PowerSourceRoles.Add(Provider.Role);
			}
		}

		FName PrimaryNode = NAME_None;
		if (Out.PowerSourceNodes.Num() > 1)
		{
			const FString Candidates = JoinNodeNames(Out.PowerSourceNodes);
			if (Spec.PrimaryPowerSource.IsNone())
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.AmbiguousPrimarySource"),
					NAME_None,
					NAME_None,
					NAME_None,
					NAME_None,
					TEXT("explicit PrimaryPowerSource"),
					TEXT("None"),
					FString::Printf(
						TEXT("存在多个动力源，必须显式指定 PrimaryPowerSource；候选：%s。"),
						*Candidates),
					TEXT("在拓扑规格中设置 PrimaryPowerSource 为候选节点之一。"));
			}
			else if (!Out.PowerSourceNodes.Contains(Spec.PrimaryPowerSource))
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.AmbiguousPrimarySource"),
					Spec.PrimaryPowerSource,
					NAME_None,
					NAME_None,
					NAME_None,
					TEXT("one of PowerSource provider nodes"),
					Spec.PrimaryPowerSource.ToString(),
					FString::Printf(
						TEXT("PrimaryPowerSource %s 不在动力源候选中；候选：%s。"),
						*Spec.PrimaryPowerSource.ToString(),
						*Candidates),
					TEXT("把 PrimaryPowerSource 设置为某个 PowerSource 提供者节点。"));
			}
			else
			{
				PrimaryNode = Spec.PrimaryPowerSource;
			}
		}
		else if (Out.PowerSourceNodes.Num() == 1)
		{
			const FName OnlySource = Out.PowerSourceNodes[0];
			if (!Spec.PrimaryPowerSource.IsNone() && Spec.PrimaryPowerSource != OnlySource)
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.UnknownPrimarySource"),
					Spec.PrimaryPowerSource,
					NAME_None,
					OnlySource,
					NAME_None,
					OnlySource.ToString(),
					Spec.PrimaryPowerSource.ToString(),
					FString::Printf(
						TEXT("PrimaryPowerSource %s 与唯一动力源 %s 不一致。"),
						*Spec.PrimaryPowerSource.ToString(),
						*OnlySource.ToString()),
					TEXT("留空 PrimaryPowerSource 以自动解析，或指向唯一动力源。"));
			}
			else
			{
				PrimaryNode = OnlySource;
			}
		}
		else if (!Spec.PrimaryPowerSource.IsNone())
		{
			AddDiagnostic(
				Out,
				TEXT("Topology.UnknownPrimarySource"),
				Spec.PrimaryPowerSource,
				NAME_None,
				NAME_None,
				NAME_None,
				TEXT("existing PowerSource provider"),
				TEXT("None"),
				FString::Printf(
					TEXT("PrimaryPowerSource 指向不存在的动力源节点 %s。"),
					*Spec.PrimaryPowerSource.ToString()),
				TEXT("添加对应 PowerSource 提供者，或留空 PrimaryPowerSource。"));
		}
		Out.PrimaryPowerSourceNode = PrimaryNode;

		TArray<int32> PrimaryTachIndices;
		for (int32 ObservationIndex = 0; ObservationIndex < Spec.Observations.Num(); ++ObservationIndex)
		{
			if (Spec.Observations[ObservationIndex].bPrimaryTachometer)
			{
				PrimaryTachIndices.Add(ObservationIndex);
			}
		}
		if (PrimaryTachIndices.Num() > 1)
		{
			AddDiagnostic(
				Out,
				TEXT("Topology.AmbiguousPrimarySource"),
				NAME_None,
				NAME_None,
				NAME_None,
				NAME_None,
				TEXT("at most one primary tachometer observation"),
				FString::FromInt(PrimaryTachIndices.Num()),
				TEXT("存在多个标记为主仪表的观测。"),
				TEXT("只保留一个 bPrimaryTachometer 观测。"));
		}

		bool bHaveMatchingPrimaryObservation = false;
		CirrovaContainer::FPortId PrimaryObservationPort{};
		if (PrimaryTachIndices.Num() == 1)
		{
			const FCirrovaObservationSpec& Observation = Spec.Observations[PrimaryTachIndices[0]];
			if (!PrimaryNode.IsNone() && Observation.Node != PrimaryNode)
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.AmbiguousPrimarySource"),
					Observation.Node,
					Observation.Port,
					PrimaryNode,
					NAME_None,
					PrimaryNode.ToString(),
					Observation.Node.ToString(),
					FString::Printf(
						TEXT("主仪表观测节点 %s 与主动力源节点 %s 不一致。"),
						*Observation.Node.ToString(),
						*PrimaryNode.ToString()),
					TEXT("让主仪表观测引用主动力源节点，或调整 PrimaryPowerSource。"));
			}
			else
			{
				const CirrovaContainer::FPortId* PortId =
					Out.PortIds.Find(MakePortKey(Observation.Node, Observation.Port));
				if (PortId && PortId->IsValid())
				{
					bHaveMatchingPrimaryObservation = true;
					PrimaryObservationPort = *PortId;
				}
			}
		}

		CirrovaContainer::FPortId PrimaryTachometerPort{};
		if (bHaveMatchingPrimaryObservation)
		{
			PrimaryTachometerPort = PrimaryObservationPort;
		}
		else if (!PrimaryNode.IsNone())
		{
			const FName ShaftPortName = FName(TEXT("shaft"));
			const CirrovaContainer::FPortId* ShaftPort =
				Out.PortIds.Find(MakePortKey(PrimaryNode, ShaftPortName));
			if (ShaftPort && ShaftPort->IsValid())
			{
				PrimaryTachometerPort = *ShaftPort;
			}
			else
			{
				const FString Key = MakePortKey(PrimaryNode, ShaftPortName);
				AddDiagnostic(
					Out,
					TEXT("Topology.UnknownPort"),
					PrimaryNode,
					ShaftPortName,
					NAME_None,
					NAME_None,
					TEXT("existing node.port"),
					Key,
					FString::Printf(
						TEXT("主动力源节点 %s 缺少主仪表回退端口 %s。"),
						*PrimaryNode.ToString(),
						*Key),
					TEXT("为动力源节点提供 shaft 端口，或添加主仪表观测。"));
			}
		}
		Out.PrimaryTachometerPort = PrimaryTachometerPort;

		// 7. 观测/输出/锚点/旋转别名/驱动轮与模式标记。
		Out.Observations.Reserve(Spec.Observations.Num());
		Out.Outputs = Spec.Outputs;
		TSet<FName> OutputKeys;
		for (const FCirrovaOutputSpec& Output : Out.Outputs)
		{
			OutputKeys.Add(Output.StableKey);
		}

		for (const FCirrovaObservationSpec& Observation : Spec.Observations)
		{
			FCirrovaGtObservation GtObservation;
			GtObservation.StableKey = Observation.StableKey;
			GtObservation.Node = Observation.Node;
			GtObservation.Port = Observation.Port;
			GtObservation.Kind = Observation.Kind;
			GtObservation.Phase = Observation.Phase;
			GtObservation.Unit = Observation.Unit;
			GtObservation.bPrimaryTachometer = Observation.bPrimaryTachometer;
			GtObservation.bContinuous = Observation.bContinuous;
			Out.Observations.Add(GtObservation);

			const FString Key = MakePortKey(Observation.Node, Observation.Port);
			const CirrovaContainer::FPortId* PortId = Out.PortIds.Find(Key);
			if (!PortId || !PortId->IsValid())
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.UnknownPort"),
					Observation.Node,
					Observation.Port,
					NAME_None,
					NAME_None,
					TEXT("existing node.port"),
					Key,
					FString::Printf(
						TEXT("观测 %s 引用了不存在的端口 %s。"),
						*Observation.StableKey.ToString(),
						*Key),
					TEXT("检查观测的 Node/Port 字段。"));
			}
			else
			{
				FCirrovaPtSampleBinding Binding;
				Binding.StableKey = Observation.StableKey;
				Binding.Port = *PortId;
				Binding.Kind = Observation.Kind;
				Binding.Phase = Observation.Phase;
				Binding.Unit = Observation.Unit;
				Binding.bValidOnlyWhenConnected = Observation.Kind == EObservationKind::RotationalOmega;
				Out.PtSampleBindings.Add(Binding);
			}

			if (!OutputKeys.Contains(Observation.StableKey))
			{
				Out.Outputs.Add(MakeOutputFromObservation(Observation));
				OutputKeys.Add(Observation.StableKey);
			}
		}

		for (const FCirrovaAnchorSpec& Anchor : Spec.Anchors)
		{
			const FString Key = MakePortKey(Anchor.Node, Anchor.Port);
			const CirrovaContainer::FPortId* PortId = Out.PortIds.Find(Key);
			if (!PortId || !PortId->IsValid())
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.UnknownPort"),
					Anchor.Node,
					Anchor.Port,
					NAME_None,
					NAME_None,
					TEXT("existing node.port"),
					Key,
					FString::Printf(
						TEXT("锚点 %s 引用了不存在的端口 %s。"),
						*Anchor.Name.ToString(),
						*Key),
					TEXT("检查锚点的 Node/Port 字段。"));
			}
			else
			{
				Out.AnchorPorts.Add(Anchor.Name, *PortId);
			}
		}

		for (const FCirrovaRotationAliasSpec& Alias : Spec.RotationAliases)
		{
			const FString Key = MakePortKey(Alias.Node, Alias.Port);
			const CirrovaContainer::FPortId* PortId = Out.PortIds.Find(Key);
			if (!PortId || !PortId->IsValid())
			{
				AddDiagnostic(
					Out,
					TEXT("Topology.UnknownPort"),
					Alias.Node,
					Alias.Port,
					NAME_None,
					NAME_None,
					TEXT("existing node.port"),
					Key,
					FString::Printf(
						TEXT("旋转别名 %s 引用了不存在的端口 %s。"),
						*Alias.StableKey,
						*Key),
					TEXT("检查旋转别名的 Node/Port 字段。"));
			}
			else
			{
				Out.RotationAliases.Add(Alias);
			}
		}

		Out.DrivenWheelNodes.Reset();
		for (const CirrovaContainer::FEdgeId EdgeId : Graph.EdgeIds())
		{
			const CirrovaContainer::FEdge* Edge = Graph.GetEdge(EdgeId);
			if (!Edge) { continue; }
			const CirrovaContainer::FPort* SourcePort = Graph.GetPort(Edge->SourcePort);
			const CirrovaContainer::FPort* TargetPort = Graph.GetPort(Edge->TargetPort);
			if (!SourcePort || !TargetPort) { continue; }

			const FName* SourceNode = NodeIdToStableId.Find(SourcePort->Owner.Raw());
			const FName* TargetNode = NodeIdToStableId.Find(TargetPort->Owner.Raw());
			if (!SourceNode || !TargetNode) { continue; }

			const ENodeKind* SourceKind = NodeKinds.Find(*SourceNode);
			const ENodeKind* TargetKind = NodeKinds.Find(*TargetNode);
			if (!SourceKind || !TargetKind) { continue; }

			if (*TargetKind == ENodeKind::Wheel
				&& TargetPort->Desc.Name == "shaft"
				&& *SourceKind != ENodeKind::Knuckle)
			{
				if (!Out.DrivenWheelNodes.Contains(*TargetNode))
				{
					Out.DrivenWheelNodes.Add(*TargetNode);
				}
			}
		}

		Out.bTracked = Spec.bTracked;
		Out.bHasGearbox = false;
		Out.bHasClutch = false;
		for (const FCirrovaNodeSpec& Node : Spec.Nodes)
		{
			if (Node.Kind == ENodeKind::Gearbox) { Out.bHasGearbox = true; }
			if (Node.Kind == ENodeKind::Clutch) { Out.bHasClutch = true; }
		}

		Out.bSuccess = !Out.HasErrors();
		return Out.bSuccess;
	}

	bool ValidateTopology(
		const FCirrovaVehicleTopologySpec& Spec,
		const uint64 Capabilities,
		FCirrovaCompiledTopology& Out)
	{
		CirrovaContainer::FGraph TempGraph;
		return CompileTopology(Spec, TempGraph, Capabilities, Out);
	}
}
