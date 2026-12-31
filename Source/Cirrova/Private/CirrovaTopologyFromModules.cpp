#include "CirrovaTopologyFromModules.h"

#include <algorithm>
#include <cmath>

namespace
{
	using CirrovaTopology::EDiagnosticSeverity;
	using CirrovaTopology::ENodeKind;
	using CirrovaTopology::EObservationKind;
	using CirrovaTopology::EProviderKind;

	struct FModularModuleInfo
	{
		int32 ModuleIndex = INDEX_NONE;
		const FCirrovaGraphModule* Module = nullptr;
		const FCirrovaResolvedModuleDefinition* Definition = nullptr;
		FName NodeKindName;
		ENodeKind NodeKind = ENodeKind::Chassis;
		FName NodeId;
		int32 WheelIndex = INDEX_NONE;
		int32 OutEdgeCount = 0;
		bool bPowerSource = false;
		bool bVariableOutput = false;
		bool bPrimary = false;
		FName ControlChannel;
		FName EnableChannel;
	};

	bool TryGetNodePort(
		const FCirrovaResolvedModuleDefinition& Definition,
		const FName ModulePort,
		FName& OutNodePort
	)
	{
		if (const FName* Found = Definition.TopologyBinding.PortToNodePort.Find(ModulePort))
		{
			OutNodePort = *Found;
			return true;
		}
		return false;
	}

	bool HasModulePort(const FCirrovaResolvedModuleDefinition& Definition, const FName PortName)
	{
		for (const FCirrovaPortSchema& Port : Definition.Ports)
		{
			if (Port.Name == PortName)
			{
				return true;
			}
		}
		return false;
	}

	const FCirrovaParameterValue* FindEffectiveParameter(
		const FCirrovaResolvedModuleDefinition& Definition,
		const FCirrovaGraphModule& Module,
		const FName ParameterName
	)
	{
		if (const FCirrovaParameterValue* Override = Module.Parameters.Find(ParameterName))
		{
			return Override;
		}
		for (const FCirrovaDefinitionParameterSchema& Schema : Definition.Parameters)
		{
			if (Schema.Name == ParameterName)
			{
				return &Schema.DefaultValue;
			}
		}
		return nullptr;
	}

	bool GetEffectiveBool(
		const FCirrovaResolvedModuleDefinition& Definition,
		const FCirrovaGraphModule& Module,
		const TCHAR* ParameterName,
		const bool bFallback
	)
	{
		if (const FCirrovaParameterValue* Value =
			FindEffectiveParameter(Definition, Module, FName(ParameterName)))
		{
			if (Value->Type == ECirrovaParameterValueType::Bool)
			{
				return Value->BoolValue;
			}
			return Value->GetNumeric(bFallback ? 1.0f : 0.0f) > 0.5f;
		}
		return bFallback;
	}

	float GetEffectiveNumeric(
		const FCirrovaResolvedModuleDefinition& Definition,
		const FCirrovaGraphModule& Module,
		const TCHAR* ParameterName,
		const float Fallback
	)
	{
		if (const FCirrovaParameterValue* Value =
			FindEffectiveParameter(Definition, Module, FName(ParameterName)))
		{
			return Value->GetNumeric(Fallback);
		}
		return Fallback;
	}

	void ReadCurveValues(const FCirrovaParameterValue* Value, TArray<float>& OutValues)
	{
		OutValues.Reset();
		if (!Value || Value->Type != ECirrovaParameterValueType::Curve)
		{
			return;
		}
		TArray<FVector2D> Points = Value->CurvePoints;
		Points.Sort([](const FVector2D& A, const FVector2D& B)
		{
			return A.X < B.X;
		});
		for (const FVector2D& Point : Points)
		{
			if (FMath::IsFinite(Point.Y))
			{
				OutValues.Add(static_cast<float>(Point.Y));
			}
		}
	}

	void ApplyNodeField(FCirrovaNodeSpec& Node, const FName Field, const FCirrovaParameterValue& Value)
	{
		const auto Numeric = [&Value]() { return Value.GetNumeric(0.0f); };
		const auto AsBool = [&Value]()
		{
			return Value.Type == ECirrovaParameterValueType::Bool
				? Value.BoolValue
				: Value.GetNumeric(0.0f) > 0.5f;
		};
		const FString FieldName = Field.ToString();
		if (FieldName == TEXT("EngineMaxTorque"))
		{
			Node.EngineMaxTorque = Numeric();
		}
		else if (FieldName == TEXT("EngineMaxAngularVelocity"))
		{
			Node.EngineMaxAngularVelocity = Numeric();
		}
		else if (FieldName == TEXT("EngineInertia"))
		{
			Node.EngineInertia = Numeric();
		}
		else if (FieldName == TEXT("IdleAngularVelocity"))
		{
			Node.IdleAngularVelocity = Numeric();
		}
		else if (FieldName == TEXT("IdleTorqueLimit"))
		{
			Node.IdleTorqueLimit = Numeric();
		}
		else if (FieldName == TEXT("EngineBrakingTorque"))
		{
			Node.EngineBrakingTorque = Numeric();
		}
		else if (FieldName == TEXT("MotorMaxRPM"))
		{
			Node.MotorMaxRPM = Numeric();
		}
		else if (FieldName == TEXT("MotorInertia"))
		{
			Node.MotorInertia = Numeric();
		}
		else if (FieldName == TEXT("MaxTorque"))
		{
			Node.MaxTorque = Numeric();
		}
		else if (FieldName == TEXT("DifferentialMaxTorque"))
		{
			Node.DifferentialMaxTorque = Numeric();
		}
		else if (FieldName == TEXT("AxleInertia"))
		{
			Node.AxleInertia = Numeric();
		}
		else if (FieldName == TEXT("TorqueWeight"))
		{
			// 拓扑节点规格当前不承载扭矩权重字段，保留映射由下游扩展。
		}
		else if (FieldName == TEXT("LimitedSlipRatio"))
		{
			Node.LimitedSlipRatio = Numeric();
		}
		else if (FieldName == TEXT("LeftRightSplit"))
		{
			Node.LeftRightSplit = Numeric();
		}
		else if (FieldName == TEXT("bSpeedRatioMode"))
		{
			Node.bSpeedRatioMode = AsBool();
		}
		else if (FieldName == TEXT("FinalDriveRatio"))
		{
			Node.FinalDriveRatio = Numeric();
		}
		else if (FieldName == TEXT("GearboxInertia"))
		{
			Node.GearboxInertia = Numeric();
		}
		else if (FieldName == TEXT("Stiffness"))
		{
			Node.Stiffness = Numeric();
		}
		else if (FieldName == TEXT("Damping"))
		{
			Node.Damping = Numeric();
		}
		else if (FieldName == TEXT("RestLength"))
		{
			Node.RestLength = Numeric();
		}
		else if (FieldName == TEXT("MinLength"))
		{
			Node.MinLength = Numeric();
		}
		else if (FieldName == TEXT("MaxLength"))
		{
			Node.MaxLength = Numeric();
		}
		else if (FieldName == TEXT("WheelInertia"))
		{
			Node.WheelInertia = Numeric();
		}
		else if (FieldName == TEXT("WheelFrictionTorque"))
		{
			Node.WheelFrictionTorque = Numeric();
		}
		else if (FieldName == TEXT("RadiusM"))
		{
			Node.RadiusM = Numeric();
		}
		else if (FieldName == TEXT("MaxOmegaRadPerSec"))
		{
			Node.MaxOmegaRadPerSec = Numeric();
		}
	}

	void ApplyMappedParameters(
		FCirrovaNodeSpec& Node,
		const FCirrovaResolvedModuleDefinition& Definition,
		const FCirrovaGraphModule& Module
	)
	{
		for (const TPair<FName, FName>& Pair : Definition.TopologyBinding.ParameterToNodeField)
		{
			if (const FCirrovaParameterValue* Value = FindEffectiveParameter(Definition, Module, Pair.Key))
			{
				ApplyNodeField(Node, Pair.Value, *Value);
			}
		}
	}

	FString MakeDefaultNodeId(
		const FCirrovaResolvedModuleDefinition& Definition,
		const FCirrovaGraphModule& Module
	)
	{
		const FName Prefix = Definition.TopologyBinding.NodeIdPrefix.IsNone()
			? Definition.TopologyBinding.NodeKind
			: Definition.TopologyBinding.NodeIdPrefix;
		return FString::Printf(TEXT("%s.%lld"), *Prefix.ToString(), Module.StableId);
	}

	void AddTopologyEdge(
		FCirrovaVehicleTopologySpec& Spec,
		const FName SourceNode,
		const FName SourcePort,
		const FName TargetNode,
		const FName TargetPort
	)
	{
		FCirrovaEdgeSpec Edge;
		Edge.StableId = NAME_None;
		Edge.SourceNode = SourceNode;
		Edge.SourcePort = SourcePort;
		Edge.TargetNode = TargetNode;
		Edge.TargetPort = TargetPort;
		Spec.Edges.Add(MoveTemp(Edge));
	}

	FString JoinNodeNames(const TArray<FString>& Names)
	{
		FString Result;
		for (int32 Index = 0; Index < Names.Num(); ++Index)
		{
			if (Index > 0)
			{
				Result += TEXT(", ");
			}
			Result += Names[Index];
		}
		return Result;
	}

	bool IsIgnoredSpatialEdge(
		const FModularModuleInfo& SourceInfo,
		const FName SourcePort,
		const FModularModuleInfo& TargetInfo,
		const FName TargetPort
	)
	{
		if (SourceInfo.NodeKind == ENodeKind::Chassis || TargetInfo.NodeKind == ENodeKind::Chassis)
		{
			return true;
		}
		if (SourcePort == FName(TEXT("Body")) || TargetPort == FName(TEXT("Mount")))
		{
			return true;
		}
		return false;
	}
}

namespace CirrovaTopologyFromModules
{
	TMap<int64, FName> BuildTopologyNodeIds(const FCirrovaModularTopologyInput& Input)
	{
		TMap<int64, FName> Result;
		if (!Input.Document || !Input.ResolvedDefinitions) { return Result; }
		const FCirrovaModuleGraphDocument& Document = *Input.Document;
		const TArray<FCirrovaResolvedModuleDefinition>& Definitions = *Input.ResolvedDefinitions;

		const auto FindDefinition = [&Definitions](const FName TypeId) -> const FCirrovaResolvedModuleDefinition*
		{
			for (const FCirrovaResolvedModuleDefinition& Definition : Definitions)
			{
				if (Definition.TypeId == TypeId) { return &Definition; }
			}
			return nullptr;
		};
		const auto FindModuleDefinition = [&Document, &Definitions, &FindDefinition](
			const int32 ModuleIndex,
			const FCirrovaGraphModule& Module) -> const FCirrovaResolvedModuleDefinition*
		{
			if (Definitions.Num() == Document.Modules.Num() && Definitions[ModuleIndex].TypeId == Module.TypeId)
			{
				return &Definitions[ModuleIndex];
			}
			return FindDefinition(Module.TypeId);
		};

		int32 ClutchCount = 0;
		int32 GearboxCount = 0;
		for (int32 ModuleIndex = 0; ModuleIndex < Document.Modules.Num(); ++ModuleIndex)
		{
			const FCirrovaGraphModule& Module = Document.Modules[ModuleIndex];
			if (!Module.bEnabled) { continue; }
			const FCirrovaResolvedModuleDefinition* Definition = FindModuleDefinition(ModuleIndex, Module);
			if (!Definition || !Definition->TopologyBinding.bCreatesTopologyNode) { continue; }
			const FName NodeKind = Definition->TopologyBinding.NodeKind;
			if (NodeKind == FName(TEXT("Clutch"))) { ++ClutchCount; }
			else if (NodeKind == FName(TEXT("Gearbox"))) { ++GearboxCount; }
		}

		for (int32 ModuleIndex = 0; ModuleIndex < Document.Modules.Num(); ++ModuleIndex)
		{
			const FCirrovaGraphModule& Module = Document.Modules[ModuleIndex];
			if (!Module.bEnabled) { continue; }
			const FCirrovaResolvedModuleDefinition* Definition = FindModuleDefinition(ModuleIndex, Module);
			if (!Definition || !Definition->TopologyBinding.bCreatesTopologyNode) { continue; }
			const FName NodeKind = Definition->TopologyBinding.NodeKind;
			if (NodeKind == FName(TEXT("Chassis")))
			{
				Result.Add(Module.StableId, FName(TEXT("Chassis")));
			}
			else if (NodeKind == FName(TEXT("Wheel")))
			{
				Result.Add(Module.StableId, FName(*FString::Printf(TEXT("Wheel.%lld"), Module.StableId)));
			}
			else if (NodeKind == FName(TEXT("Clutch")) && ClutchCount == 1)
			{
				Result.Add(Module.StableId, FName(TEXT("Clutch")));
			}
			else if (NodeKind == FName(TEXT("Gearbox")) && GearboxCount == 1)
			{
				Result.Add(Module.StableId, FName(TEXT("Gearbox")));
			}
			else
			{
				Result.Add(Module.StableId, FName(*MakeDefaultNodeId(*Definition, Module)));
			}
		}
		return Result;
	}

	bool BuildTopologySpec(
		const FCirrovaModularTopologyInput& Input,
		FCirrovaVehicleTopologySpec& OutSpec,
		TArray<FCirrovaTopologyDiagnostic>& OutDiagnostics)
	{
		OutSpec = FCirrovaVehicleTopologySpec{};
		OutDiagnostics.Reset();

		const auto AddError = [&OutDiagnostics](
			const TCHAR* Code,
			const FName Node,
			const FName Port,
			const FName OtherNode,
			const FName OtherPort,
			const FString& Expected,
			const FString& Actual,
			const FString& Message,
			const FString& SuggestedAction) -> bool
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
			OutDiagnostics.Add(MoveTemp(Diagnostic));
			return false;
		};

		if (!Input.Document || !Input.ResolvedDefinitions)
		{
			return AddError(
				TEXT("Topology.ModularTopologyInvalid"),
				NAME_None,
				NAME_None,
				NAME_None,
				NAME_None,
				TEXT("non-null Document/ResolvedDefinitions"),
				TEXT("null"),
				TEXT("模块化拓扑输入不完整：缺少模块图文档或解析定义表。"),
				TEXT("提供完整的模块化拓扑输入后重试。"));
		}

		const FCirrovaModuleGraphDocument& Document = *Input.Document;
		const TArray<FCirrovaResolvedModuleDefinition>& Definitions = *Input.ResolvedDefinitions;

		const auto FindDefinition = [&Definitions](const FName TypeId)
			-> const FCirrovaResolvedModuleDefinition*
		{
			for (const FCirrovaResolvedModuleDefinition& Definition : Definitions)
			{
				if (Definition.TypeId == TypeId)
				{
					return &Definition;
				}
			}
			return nullptr;
		};

		TMap<int64, FName> SourceChannelByStableId;
		for (const FCirrovaGraphSource& Source : Document.Sources)
		{
			SourceChannelByStableId.Add(Source.StableId, Source.Channel);
		}

		TArray<FModularModuleInfo> Infos;
		Infos.Reserve(Document.Modules.Num());
		TMap<int64, int32> InfoIndexByStableId;
		int32 ChassisCount = 0;
		int32 WheelModuleCount = 0;
		int32 PowerModuleCount = 0;
		int32 GearboxCount = 0;
		int32 ClutchCount = 0;

		for (int32 ModuleIndex = 0; ModuleIndex < Document.Modules.Num(); ++ModuleIndex)
		{
			const FCirrovaGraphModule& Module = Document.Modules[ModuleIndex];
			if (!Module.bEnabled)
			{
				continue;
			}
			const FCirrovaResolvedModuleDefinition* Definition = nullptr;
			if (Definitions.Num() == Document.Modules.Num() && Definitions[ModuleIndex].TypeId == Module.TypeId)
			{
				Definition = &Definitions[ModuleIndex];
			}
			else
			{
				Definition = FindDefinition(Module.TypeId);
			}
			if (!Definition)
			{
				return AddError(
					TEXT("Topology.ModuleDefinitionMissing"),
					FName(*Module.TypeId.ToString()),
					NAME_None,
					NAME_None,
					NAME_None,
					TEXT("resolved module definition"),
					Module.TypeId.ToString(),
					FString::Printf(
						TEXT("启用的模块 %lld 的类型 %s 缺少解析定义。"),
						Module.StableId,
						*Module.TypeId.ToString()),
					TEXT("为模块类型提供解析定义后重试。"));
			}
			if (!Definition->TopologyBinding.bCreatesTopologyNode)
			{
				// 非拓扑模块由模块装配处理。
				continue;
			}
			if (!Definition->ExecutorId.IsNone() || Definition->bHasPhysicsExecutor)
			{
				return AddError(
					TEXT("Topology.InvalidTopologyModule"),
					FName(*Definition->TopologyBinding.NodeKind.ToString()),
					NAME_None,
					NAME_None,
					NAME_None,
					TEXT("GT-only module without physics executor"),
					FString::Printf(TEXT("ExecutorId=%s bHasPhysicsExecutor=%s"),
						*Definition->ExecutorId.ToString(),
						Definition->bHasPhysicsExecutor ? TEXT("true") : TEXT("false")),
					FString::Printf(
						TEXT("模块 %lld (%s) 声明创建拓扑节点，但带有物理执行器。"),
						Module.StableId,
						*Module.TypeId.ToString()),
					TEXT("拓扑模块定义应保持 ExecutorId 为空且 bHasPhysicsExecutor=false。"));
			}

			FModularModuleInfo Info;
			Info.ModuleIndex = ModuleIndex;
			Info.Module = &Module;
			Info.Definition = Definition;
			Info.NodeKindName = Definition->TopologyBinding.NodeKind;

			if (Info.NodeKindName == FName(TEXT("Chassis")))
			{
				Info.NodeKind = ENodeKind::Chassis;
				Info.NodeId = FName(TEXT("Chassis"));
				++ChassisCount;
			}
			else if (Info.NodeKindName == FName(TEXT("Engine")))
			{
				Info.NodeKind = ENodeKind::Engine;
				Info.bPowerSource = true;
				++PowerModuleCount;
			}
			else if (Info.NodeKindName == FName(TEXT("Motor")))
			{
				Info.NodeKind = ENodeKind::Motor;
				Info.bPowerSource = true;
				++PowerModuleCount;
			}
			else if (Info.NodeKindName == FName(TEXT("Axle")) || Info.NodeKindName == FName(TEXT("Driveshaft")))
			{
				Info.NodeKind = ENodeKind::Axle;
				Info.bVariableOutput = true;
			}
			else if (Info.NodeKindName == FName(TEXT("PtoTap")))
			{
				Info.NodeKind = ENodeKind::PtoTap;
				Info.bVariableOutput = true;
			}
			else if (Info.NodeKindName == FName(TEXT("Differential")))
			{
				Info.NodeKind = ENodeKind::Differential;
				Info.bVariableOutput = true;
			}
			else if (Info.NodeKindName == FName(TEXT("Gearbox")))
			{
				Info.NodeKind = ENodeKind::Gearbox;
				++GearboxCount;
			}
			else if (Info.NodeKindName == FName(TEXT("Clutch")))
			{
				Info.NodeKind = ENodeKind::Clutch;
				++ClutchCount;
			}
			else if (Info.NodeKindName == FName(TEXT("Wheel")))
			{
				Info.NodeKind = ENodeKind::Wheel;
				Info.WheelIndex = WheelModuleCount++;
				Info.NodeId = FName(*FString::Printf(TEXT("Wheel.%lld"), Module.StableId));
			}
			else if (Info.NodeKindName == FName(TEXT("Suspension")))
			{
				return AddError(
					TEXT("Topology.UnsupportedTopologyModule"),
					FName(*Module.TypeId.ToString()),
					NAME_None,
					NAME_None,
					NAME_None,
					TEXT("Wheel module with built-in spatial subgraph"),
					Info.NodeKindName.ToString(),
					FString::Printf(
						TEXT("不支持独立的 Suspension 拓扑模块 %s；请使用 Wheel 模块内建空间子图。"),
						*Module.TypeId.ToString()),
					TEXT("移除独立 Suspension 模块，并改用 Wheel 模块声明悬挂与车轮子图。"));
			}
			else
			{
				return AddError(
					TEXT("Topology.UnsupportedTopologyModule"),
					FName(*Module.TypeId.ToString()),
					NAME_None,
					NAME_None,
					NAME_None,
					TEXT("supported topology NodeKind"),
					Info.NodeKindName.IsNone() ? TEXT("None") : Info.NodeKindName.ToString(),
					FString::Printf(
						TEXT("模块 %lld (%s) 的拓扑绑定 NodeKind %s 不受支持。"),
						Module.StableId,
						*Module.TypeId.ToString(),
						*Info.NodeKindName.ToString()),
					TEXT("使用 Chassis/Engine/Motor/Driveshaft/Axle/Differential/Gearbox/Clutch/PtoTap/Wheel 等受支持的拓扑绑定。"));
			}

			const int32 InfoIndex = Infos.Add(MoveTemp(Info));
			InfoIndexByStableId.Add(Module.StableId, InfoIndex);
		}

		if (ChassisCount == 0)
		{
			return AddError(
				TEXT("Topology.NoChassis"),
				FName(TEXT("Chassis")),
				NAME_None,
				NAME_None,
				NAME_None,
				TEXT("exactly one enabled Chassis module"),
				TEXT("0"),
				TEXT("模块化拓扑缺少启用的 Chassis 模块。"),
				TEXT("在模块图中添加并启用一个 Chassis 模块。"));
		}
		if (ChassisCount > 1)
		{
			return AddError(
				TEXT("Topology.MultipleChassis"),
				FName(TEXT("Chassis")),
				NAME_None,
				NAME_None,
				NAME_None,
				TEXT("exactly one enabled Chassis module"),
				FString::FromInt(ChassisCount),
				FString::Printf(TEXT("模块化拓扑只能包含一个启用的 Chassis 模块，实际为 %d 个。"), ChassisCount),
				TEXT("只保留一个启用的 Chassis 模块。"));
		}
		if (WheelModuleCount == 0)
		{
			return AddError(
				TEXT("Topology.NoWheel"),
				FName(TEXT("Chassis")),
				NAME_None,
				NAME_None,
				NAME_None,
				TEXT("at least one enabled Wheel module"),
				TEXT("0"),
				TEXT("模块化拓扑至少需要一个启用的 Wheel 模块。"),
				TEXT("在模块图中添加并启用至少一个 Wheel 模块。"));
		}
		if (PowerModuleCount == 0)
		{
			return AddError(
				TEXT("Topology.NoPowerSource"),
				NAME_None,
				NAME_None,
				NAME_None,
				NAME_None,
				TEXT("at least one enabled Engine or Motor module"),
				TEXT("0"),
				TEXT("模块化拓扑至少需要一个启用的 Engine 或 Motor 模块。"),
				TEXT("在模块图中添加并启用 Engine 或 Motor 模块。"));
		}

		for (const FModularModuleInfo& Info : Infos)
		{
			if (Info.NodeKind == ENodeKind::Chassis)
			{
				if (!HasModulePort(*Info.Definition, FName(TEXT("Body"))))
				{
					return AddError(
						TEXT("Topology.ChassisPortMissing"),
						Info.NodeId,
						FName(TEXT("Body")),
						NAME_None,
						NAME_None,
						TEXT("Body port on Chassis module"),
						TEXT("missing"),
						FString::Printf(
							TEXT("Chassis 模块 %s 的定义缺少 Body 端口。"),
							*Info.Module->TypeId.ToString()),
						TEXT("在 Chassis 模块定义中声明 Spatial6DoF 输出端口 Body。"));
				}
			}
			else if (Info.NodeKind == ENodeKind::Wheel)
			{
				const FName RequiredPorts[] = {
					FName(TEXT("Shaft")),
					FName(TEXT("Brake")),
					FName(TEXT("Mount")),
				};
				for (const FName& PortName : RequiredPorts)
				{
					if (!HasModulePort(*Info.Definition, PortName))
					{
						return AddError(
							TEXT("Topology.WheelPortMissing"),
							Info.NodeId,
							PortName,
							NAME_None,
							NAME_None,
							FString::Printf(TEXT("%s port on Wheel module"), *PortName.ToString()),
							TEXT("missing"),
							FString::Printf(
								TEXT("Wheel 模块 %s 的定义缺少 %s 端口。"),
								*Info.Module->TypeId.ToString(),
								*PortName.ToString()),
							TEXT("在 Wheel 模块定义中声明 Shaft/Brake/Mount 端口。"));
					}
				}
			}
		}

		for (FModularModuleInfo& Info : Infos)
		{
			if (Info.NodeKind == ENodeKind::Chassis || Info.NodeKind == ENodeKind::Wheel)
			{
				continue;
			}
			if (Info.NodeKind == ENodeKind::Clutch && ClutchCount == 1)
			{
				Info.NodeId = FName(TEXT("Clutch"));
				continue;
			}
			if (Info.NodeKind == ENodeKind::Gearbox && GearboxCount == 1)
			{
				Info.NodeId = FName(TEXT("Gearbox"));
				continue;
			}
			Info.NodeId = FName(*MakeDefaultNodeId(*Info.Definition, *Info.Module));
		}

		for (FModularModuleInfo& Info : Infos)
		{
			if (!Info.bPowerSource)
			{
				continue;
			}
			TSet<FName> Channels;
			for (const FCirrovaGraphEdge& Edge : Document.Edges)
			{
				if (Edge.Target.NodeId != Info.Module->StableId)
				{
					continue;
				}
				const FName* Channel = SourceChannelByStableId.Find(Edge.Source.NodeId);
				if (!Channel || Channel->IsNone())
				{
					continue;
				}
				FName TargetNodePort = NAME_None;
				const bool bThrottlePort = TryGetNodePort(
					*Info.Definition,
					Edge.Target.Port,
					TargetNodePort)
					? TargetNodePort == FName(TEXT("throttle"))
					: (Edge.Target.Port == FName(TEXT("Throttle"))
						|| Edge.Target.Port == FName(TEXT("throttle")));
				if (!bThrottlePort)
				{
					continue;
				}
				Channels.Add(*Channel);
			}
			if (Channels.Num() > 1)
			{
				TArray<FString> ChannelNames;
				ChannelNames.Reserve(Channels.Num());
				for (const FName& Channel : Channels)
				{
					ChannelNames.Add(Channel.ToString());
				}
				ChannelNames.Sort();
				const FString ChannelList = JoinNodeNames(ChannelNames);
				return AddError(
					TEXT("Topology.PowerSourceControlConflict"),
					Info.NodeId,
					FName(TEXT("Throttle")),
					NAME_None,
					NAME_None,
					TEXT("single throttle control source channel"),
					ChannelList,
					FString::Printf(
						TEXT("动力源 %s 的油门输入被多个不同控制源通道占用：%s。"),
						*Info.NodeId.ToString(),
						*ChannelList),
					TEXT("只保留一个控制源连接到该动力源的 Throttle 端口。"));
			}
			if (Channels.Num() == 1)
			{
				for (const FName& Channel : Channels)
				{
					Info.ControlChannel = Channel;
					break;
				}
			}
			else
			{
				Info.ControlChannel = FName(TEXT("Throttle"));
			}
			Info.EnableChannel = FName(TEXT("EngineEnabled"));
		}

		int32 PrimaryInfoIndex = INDEX_NONE;
		if (PowerModuleCount == 1)
		{
			for (int32 InfoIndex = 0; InfoIndex < Infos.Num(); ++InfoIndex)
			{
				if (Infos[InfoIndex].bPowerSource)
				{
					PrimaryInfoIndex = InfoIndex;
					break;
				}
			}
		}
		else
		{
			TArray<int32> PrimaryInfoIndices;
			TArray<FString> CandidateNames;
			int32 DefaultInfoIndex = INDEX_NONE;
			int64 DefaultStableId = 0;
			for (int32 InfoIndex = 0; InfoIndex < Infos.Num(); ++InfoIndex)
			{
				const FModularModuleInfo& Info = Infos[InfoIndex];
				if (!Info.bPowerSource)
				{
					continue;
				}
				CandidateNames.Add(Info.NodeId.ToString());
				if (GetEffectiveBool(*Info.Definition, *Info.Module, TEXT("Primary"), false))
				{
					PrimaryInfoIndices.Add(InfoIndex);
				}
				if (DefaultInfoIndex == INDEX_NONE || Info.Module->StableId < DefaultStableId)
				{
					DefaultInfoIndex = InfoIndex;
					DefaultStableId = Info.Module->StableId;
				}
			}
			if (PrimaryInfoIndices.Num() > 1)
			{
				return AddError(
					TEXT("Topology.AmbiguousPrimarySource"),
					NAME_None,
					NAME_None,
					NAME_None,
					NAME_None,
					TEXT("at most one power source with Primary=true"),
					FString::Printf(TEXT("%d primary power sources"), PrimaryInfoIndices.Num()),
					FString::Printf(
						TEXT("存在多个声明 Primary=true 的动力源：%s。"),
						*JoinNodeNames(CandidateNames)),
					TEXT("只保留一个 Primary=true 的动力源，或全部设为 false 以按 StableId 选择。"));
			}
			PrimaryInfoIndex = PrimaryInfoIndices.Num() == 1
				? PrimaryInfoIndices[0]
				: DefaultInfoIndex;
		}

		if (!Infos.IsValidIndex(PrimaryInfoIndex))
		{
			return AddError(
				TEXT("Topology.NoPowerSource"),
				NAME_None,
				NAME_None,
				NAME_None,
				NAME_None,
				TEXT("resolved primary power source"),
				TEXT("None"),
				TEXT("无法解析主动力源模块。"),
				TEXT("检查 Engine/Motor 模块与 Primary 参数。"));
		}

		const FName PrimaryPowerSourceNode = Infos[PrimaryInfoIndex].NodeId;
		Infos[PrimaryInfoIndex].bPrimary = true;
		OutSpec.PrimaryPowerSource = PrimaryPowerSourceNode;

		TMap<int32, int32> OutPortIndexByEdgeIndex;
		for (int32 EdgeIndex = 0; EdgeIndex < Document.Edges.Num(); ++EdgeIndex)
		{
			const FCirrovaGraphEdge& Edge = Document.Edges[EdgeIndex];
			if (SourceChannelByStableId.Contains(Edge.Source.NodeId))
			{
				continue;
			}
			const int32* SourceInfoIndex = InfoIndexByStableId.Find(Edge.Source.NodeId);
			const int32* TargetInfoIndex = InfoIndexByStableId.Find(Edge.Target.NodeId);
			if (!SourceInfoIndex || !TargetInfoIndex)
			{
				continue;
			}
			FModularModuleInfo& SourceInfo = Infos[*SourceInfoIndex];
			const FModularModuleInfo& TargetInfo = Infos[*TargetInfoIndex];
			if (SourceInfo.bPowerSource || SourceInfo.NodeKind == ENodeKind::Wheel)
			{
				continue;
			}
			if (IsIgnoredSpatialEdge(
				SourceInfo,
				Edge.Source.Port,
				TargetInfo,
				Edge.Target.Port))
			{
				continue;
			}
			FName SourceNodePort = NAME_None;
			if (!TryGetNodePort(*SourceInfo.Definition, Edge.Source.Port, SourceNodePort)
				|| SourceNodePort != FName(TEXT("out")))
			{
				continue;
			}
			if (SourceInfo.bVariableOutput)
			{
				OutPortIndexByEdgeIndex.Add(EdgeIndex, SourceInfo.OutEdgeCount);
			}
			++SourceInfo.OutEdgeCount;
		}

		for (const FModularModuleInfo& Info : Infos)
		{
			if (Info.bPowerSource
				|| Info.NodeKind == ENodeKind::Wheel
				|| Info.NodeKind == ENodeKind::Chassis
				|| Info.NodeKind == ENodeKind::PtoTap)
			{
				continue;
			}
			if (Info.OutEdgeCount < 1)
			{
				return AddError(
					TEXT("Topology.ModuleOutputUnconnected"),
					Info.NodeId,
					FName(TEXT("out")),
					NAME_None,
					NAME_None,
					TEXT("at least one outgoing module edge from Out"),
					TEXT("0"),
					FString::Printf(
						TEXT("模块 %s 的 Out 端口没有连接到任何启用的拓扑模块。"),
						*Info.NodeId.ToString()),
					TEXT("把 Out 端口连接到下游拓扑模块输入，或移除该模块。"));
			}
		}

		// 底盘：挂点按 Wheel 模块顺序取各车轮模块 LocalTransform 的位置（图坐标厘米转米）。
		{
			FCirrovaNodeSpec Node;
			Node.StableId = FName(TEXT("Chassis"));
			Node.Kind = ENodeKind::Chassis;
			for (const FModularModuleInfo& Info : Infos)
			{
				if (Info.NodeKind != ENodeKind::Wheel)
				{
					continue;
				}
				const FVector MountUE = Info.Module->LocalTransform.GetLocation() * 0.01;
				// 模块图位置为 UE 基（X 前、Y 右、Z 上），拓扑挂点为容器基（X 右、Y 上、Z 前）。
				Node.MountTranslationsM.Add(FVector(MountUE.Y, MountUE.Z, MountUE.X));
			}
			OutSpec.Nodes.Add(MoveTemp(Node));
		}

		// 动力源节点。
		for (const FModularModuleInfo& Info : Infos)
		{
			if (!Info.bPowerSource)
			{
				continue;
			}
			FCirrovaNodeSpec Node;
			Node.StableId = Info.NodeId;
			Node.Kind = Info.NodeKind;
			Node.bMotor = Info.NodeKind == ENodeKind::Motor;
			ApplyMappedParameters(Node, *Info.Definition, *Info.Module);
			if (const FCirrovaParameterValue* TorqueCurve =
				FindEffectiveParameter(*Info.Definition, *Info.Module, FName(TEXT("TorqueCurve"))))
			{
				if (TorqueCurve->Type == ECirrovaParameterValueType::Curve)
				{
					Node.TorqueCurve.Reset();
					Node.TorqueCurve.Reserve(TorqueCurve->CurvePoints.Num());
					for (const FVector2D& Point : TorqueCurve->CurvePoints)
					{
						FCirrovaNodeSpec::FTorqueCurvePoint Converted;
						Converted.SpeedRatio = static_cast<float>(Point.X);
						Converted.TorqueScale = static_cast<float>(Point.Y);
						Node.TorqueCurve.Add(Converted);
					}
				}
			}
			Node.ControlChannel = Info.ControlChannel;
			Node.EnableChannel = Info.EnableChannel;
			OutSpec.Nodes.Add(MoveTemp(Node));
		}

		// 传动系节点。
		for (const FModularModuleInfo& Info : Infos)
		{
			if (Info.bPowerSource
				|| Info.NodeKind == ENodeKind::Wheel
				|| Info.NodeKind == ENodeKind::Chassis)
			{
				continue;
			}
			if (Info.NodeKind != ENodeKind::Axle
				&& Info.NodeKind != ENodeKind::Differential
				&& Info.NodeKind != ENodeKind::Gearbox
				&& Info.NodeKind != ENodeKind::Clutch
				&& Info.NodeKind != ENodeKind::PtoTap)
			{
				continue;
			}
			FCirrovaNodeSpec Node;
			Node.StableId = Info.NodeId;
			Node.Kind = Info.NodeKind;
			Node.OutputCount = Info.OutEdgeCount;

			if (Info.NodeKind == ENodeKind::Axle)
			{
				Node.bDifferential = false;
				ApplyMappedParameters(Node, *Info.Definition, *Info.Module);
			}
			else if (Info.NodeKind == ENodeKind::Differential)
			{
				Node.bDifferential = true;
				ApplyMappedParameters(Node, *Info.Definition, *Info.Module);
				if (Node.OutputCount == 2)
				{
					const float Split = std::isfinite(Node.LeftRightSplit)
						? std::clamp(Node.LeftRightSplit, 0.0f, 1.0f)
						: 0.5f;
					Node.LeftRightSplit = Split;
					Node.OutputWeights.Reset();
					Node.OutputWeights.Add(1.0f - Split);
					Node.OutputWeights.Add(Split);
				}
			}
			else if (Info.NodeKind == ENodeKind::Gearbox)
			{
				ApplyMappedParameters(Node, *Info.Definition, *Info.Module);
				if (const FCirrovaParameterValue* ForwardRatios =
					FindEffectiveParameter(*Info.Definition, *Info.Module, FName(TEXT("ForwardRatios"))))
				{
					ReadCurveValues(ForwardRatios, Node.ForwardRatios);
				}
				if (Node.ForwardRatios.IsEmpty())
				{
					Node.ForwardRatios.Add(0.15f);
					Node.ForwardRatios.Add(0.25f);
					Node.ForwardRatios.Add(0.4f);
					Node.ForwardRatios.Add(0.6f);
				}
				if (const FCirrovaParameterValue* ReverseRatios =
					FindEffectiveParameter(*Info.Definition, *Info.Module, FName(TEXT("ReverseRatios"))))
				{
					ReadCurveValues(ReverseRatios, Node.ReverseRatios);
				}
				if (Node.ReverseRatios.IsEmpty())
				{
					Node.ReverseRatios.Add(-0.15f);
					Node.ReverseRatios.Add(-0.25f);
					Node.ReverseRatios.Add(-0.4f);
					Node.ReverseRatios.Add(-0.6f);
				}
				Node.FinalDriveRatio = GetEffectiveNumeric(
					*Info.Definition,
					*Info.Module,
					TEXT("FinalDriveRatio"),
					1.0f);
				Node.GearboxInertia = GetEffectiveNumeric(
					*Info.Definition,
					*Info.Module,
					TEXT("GearboxInertia"),
					0.0f);
			}
			else
			{
				ApplyMappedParameters(Node, *Info.Definition, *Info.Module);
			}
			OutSpec.Nodes.Add(MoveTemp(Node));
		}

		// 车轮空间子图与空间边。
		for (const FModularModuleInfo& Info : Infos)
		{
			if (Info.NodeKind != ENodeKind::Wheel)
			{
				continue;
			}
			const FCirrovaResolvedModuleDefinition& Definition = *Info.Definition;
			const FCirrovaGraphModule& Module = *Info.Module;
			const FName SuspensionId = FName(*FString::Printf(TEXT("Suspension.%lld"), Module.StableId));
			const FName KnuckleId = FName(*FString::Printf(TEXT("Knuckle.%lld"), Module.StableId));
			const FName WheelId = Info.NodeId;

			{
				FCirrovaNodeSpec Node;
				Node.StableId = SuspensionId;
				Node.Kind = ENodeKind::Suspension;
				Node.Stiffness = GetEffectiveNumeric(Definition, Module, TEXT("SuspensionStiffness"), 30000.0f);
				Node.Damping = GetEffectiveNumeric(Definition, Module, TEXT("SuspensionDamping"), 3500.0f);
				Node.RestLength = GetEffectiveNumeric(Definition, Module, TEXT("SuspensionRestLength"), 0.35f);
				Node.MinLength = GetEffectiveNumeric(Definition, Module, TEXT("SuspensionMinLength"), 0.1f);
				Node.MaxLength = GetEffectiveNumeric(Definition, Module, TEXT("SuspensionMaxLength"), 0.6f);
				OutSpec.Nodes.Add(MoveTemp(Node));
			}
			{
				FCirrovaNodeSpec Node;
				Node.StableId = KnuckleId;
				Node.Kind = ENodeKind::Knuckle;
				const float MaxBrakeTorque = GetEffectiveNumeric(Definition, Module, TEXT("MaxBrakeTorque"), -1.0f);
				Node.MaxTorque = MaxBrakeTorque > 0.0f ? MaxBrakeTorque : 0.0f;
				OutSpec.Nodes.Add(MoveTemp(Node));
			}
			{
				FCirrovaNodeSpec Node;
				Node.StableId = WheelId;
				Node.Kind = ENodeKind::Wheel;
				Node.WheelInertia = GetEffectiveNumeric(Definition, Module, TEXT("WheelInertia"), 0.8f);
				Node.WheelFrictionTorque = GetEffectiveNumeric(Definition, Module, TEXT("WheelFrictionTorque"), 2.0f);
				Node.RadiusM = GetEffectiveNumeric(Definition, Module, TEXT("RadiusM"), 0.35f);
				Node.MaxOmegaRadPerSec = GetEffectiveNumeric(Definition, Module, TEXT("MaxOmegaRadPerSec"), 0.0f);
				OutSpec.Nodes.Add(MoveTemp(Node));
			}

			const FName MountPort = FName(*FString::Printf(TEXT("mount%d"), Info.WheelIndex));
			AddTopologyEdge(OutSpec, FName(TEXT("Chassis")), MountPort, SuspensionId, FName(TEXT("top")));
			AddTopologyEdge(OutSpec, SuspensionId, FName(TEXT("bottom")), KnuckleId, FName(TEXT("top")));
			AddTopologyEdge(OutSpec, KnuckleId, FName(TEXT("bottom")), WheelId, FName(TEXT("mount")));
			AddTopologyEdge(OutSpec, KnuckleId, FName(TEXT("shaft")), WheelId, FName(TEXT("shaft")));
		}

		// 存在变速箱时创建驾驶舱节点并连接挡位信号。
		if (GearboxCount > 0)
		{
			FCirrovaNodeSpec Cockpit;
			Cockpit.StableId = FName(TEXT("Cockpit"));
			Cockpit.Kind = ENodeKind::Cockpit;
			OutSpec.Nodes.Add(MoveTemp(Cockpit));
			for (const FModularModuleInfo& Info : Infos)
			{
				if (Info.NodeKind != ENodeKind::Gearbox)
				{
					continue;
				}
				AddTopologyEdge(
					OutSpec,
					FName(TEXT("Cockpit")),
					FName(TEXT("gear")),
					Info.NodeId,
					FName(TEXT("gear")));
			}
		}

		// 模块图边：Source 边已由 ControlChannel/Cockpit.gear 处理，其余边映射到拓扑端口。
		for (int32 EdgeIndex = 0; EdgeIndex < Document.Edges.Num(); ++EdgeIndex)
		{
			const FCirrovaGraphEdge& Edge = Document.Edges[EdgeIndex];
			if (SourceChannelByStableId.Contains(Edge.Source.NodeId))
			{
				continue;
			}
			const int32* SourceInfoIndex = InfoIndexByStableId.Find(Edge.Source.NodeId);
			const int32* TargetInfoIndex = InfoIndexByStableId.Find(Edge.Target.NodeId);
			if (!SourceInfoIndex || !TargetInfoIndex)
			{
				// 非拓扑模块或禁用模块参与的边不归生成器处理。
				continue;
			}
			const FModularModuleInfo& SourceInfo = Infos[*SourceInfoIndex];
			const FModularModuleInfo& TargetInfo = Infos[*TargetInfoIndex];
			if (IsIgnoredSpatialEdge(
				SourceInfo,
				Edge.Source.Port,
				TargetInfo,
				Edge.Target.Port))
			{
				continue;
			}
			FName SourcePort = NAME_None;
			FName TargetPort = NAME_None;
			FString Problem;
			if (!TryGetNodePort(*SourceInfo.Definition, Edge.Source.Port, SourcePort))
			{
				Problem = FString::Printf(
					TEXT("源端口 %s 未在拓扑绑定中声明。"),
					*Edge.Source.Port.ToString());
			}
			else if (!TryGetNodePort(*TargetInfo.Definition, Edge.Target.Port, TargetPort))
			{
				Problem = FString::Printf(
					TEXT("目标端口 %s 未在拓扑绑定中声明。"),
					*Edge.Target.Port.ToString());
			}
			else if (SourceInfo.bVariableOutput && SourcePort == FName(TEXT("out")))
			{
				const int32* OutIndex = OutPortIndexByEdgeIndex.Find(EdgeIndex);
				if (!OutIndex)
				{
					Problem = TEXT("可变输出端口缺少分配的输出索引。");
				}
				else
				{
					SourcePort = FName(*FString::Printf(TEXT("out%d"), *OutIndex));
				}
			}
			if (!Problem.IsEmpty())
			{
				return AddError(
					TEXT("Topology.ModuleEdgeUnmapped"),
					SourceInfo.NodeId,
					Edge.Source.Port,
					TargetInfo.NodeId,
					Edge.Target.Port,
					TEXT("mapped topology source/target ports"),
					FString::Printf(
						TEXT("%s -> %s"),
						*Edge.Source.Port.ToString(),
						*Edge.Target.Port.ToString()),
					FString::Printf(
						TEXT("模块图边 %lld (%s.%s -> %s.%s) 无法映射到拓扑端口：%s"),
						Edge.StableId,
						*SourceInfo.NodeId.ToString(),
						*Edge.Source.Port.ToString(),
						*TargetInfo.NodeId.ToString(),
						*Edge.Target.Port.ToString(),
						*Problem),
					TEXT("检查模块定义的 TopologyBinding.PortToNodePort 映射与边端口。"));
			}
			AddTopologyEdge(OutSpec, SourceInfo.NodeId, SourcePort, TargetInfo.NodeId, TargetPort);
		}

		// 提供者表。
		{
			FCirrovaProviderEntry Provider;
			Provider.Role = FName(TEXT("Chassis"));
			Provider.Kind = EProviderKind::Chassis;
			Provider.Node = FName(TEXT("Chassis"));
			OutSpec.Providers.Add(Provider);
		}
		const bool bSinglePowerSource = PowerModuleCount == 1;
		for (const FModularModuleInfo& Info : Infos)
		{
			if (!Info.bPowerSource)
			{
				continue;
			}
			FCirrovaProviderEntry Provider;
			Provider.Role = bSinglePowerSource
				? FName(TEXT("PowerSource"))
				: FName(*FString::Printf(TEXT("PowerSource.%lld"), Info.Module->StableId));
			Provider.Kind = EProviderKind::PowerSource;
			Provider.Node = Info.NodeId;
			Provider.StableId = Info.Module->StableId;
			Provider.bPrimary = Info.bPrimary;
			OutSpec.Providers.Add(Provider);
		}
		for (const FModularModuleInfo& Info : Infos)
		{
			if (Info.NodeKind != ENodeKind::Wheel)
			{
				continue;
			}
			FCirrovaProviderEntry Provider;
			Provider.Role = FName(*FString::Printf(TEXT("Wheel.%lld"), Info.Module->StableId));
			Provider.Kind = EProviderKind::WheelEnd;
			Provider.Node = Info.NodeId;
			Provider.StableId = Info.Module->StableId;
			OutSpec.Providers.Add(Provider);
		}
		for (const FModularModuleInfo& Info : Infos)
		{
			if (Info.NodeKind != ENodeKind::Axle && Info.NodeKind != ENodeKind::Differential)
			{
				continue;
			}
			FCirrovaProviderEntry Provider;
			Provider.Role = FName(*FString::Printf(TEXT("Axle.%lld"), Info.Module->StableId));
			Provider.Kind = EProviderKind::Axle;
			Provider.Node = Info.NodeId;
			Provider.StableId = Info.Module->StableId;
			OutSpec.Providers.Add(Provider);
		}
		{
			int32 PtoTapCount = 0;
			for (const FModularModuleInfo& Info : Infos)
			{
				if (Info.NodeKind == ENodeKind::PtoTap) { ++PtoTapCount; }
			}
			for (const FModularModuleInfo& Info : Infos)
			{
				if (Info.NodeKind != ENodeKind::PtoTap) { continue; }
				FCirrovaProviderEntry Provider;
				Provider.Role = PtoTapCount == 1
					? FName(TEXT("Pto"))
					: FName(*FString::Printf(TEXT("Pto.%lld"), Info.Module->StableId));
				Provider.Kind = EProviderKind::Pto;
				Provider.Node = Info.NodeId;
				Provider.StableId = Info.Module->StableId;
				OutSpec.Providers.Add(Provider);
			}
		}
		for (const FModularModuleInfo& Info : Infos)
		{
			if (Info.NodeKind != ENodeKind::Gearbox)
			{
				continue;
			}
			FCirrovaProviderEntry Provider;
			Provider.Role = FName(*FString::Printf(TEXT("Gearbox.%lld"), Info.Module->StableId));
			Provider.Kind = EProviderKind::Gearbox;
			Provider.Node = Info.NodeId;
			Provider.StableId = Info.Module->StableId;
			OutSpec.Providers.Add(Provider);
		}
		for (const FModularModuleInfo& Info : Infos)
		{
			if (Info.NodeKind != ENodeKind::Clutch)
			{
				continue;
			}
			FCirrovaProviderEntry Provider;
			Provider.Role = ClutchCount == 1
				? FName(TEXT("Clutch"))
				: FName(*FString::Printf(TEXT("Clutch.%lld"), Info.Module->StableId));
			Provider.Kind = EProviderKind::Clutch;
			Provider.Node = Info.NodeId;
			Provider.StableId = Info.Module->StableId;
			OutSpec.Providers.Add(Provider);
		}
		if (GearboxCount > 0)
		{
			FCirrovaProviderEntry Provider;
			Provider.Role = FName(TEXT("Input"));
			Provider.Kind = EProviderKind::Input;
			Provider.Node = FName(TEXT("Cockpit"));
			OutSpec.Providers.Add(Provider);
		}

		// 观测：动力源与车轮的轴角速度。
		for (const FModularModuleInfo& Info : Infos)
		{
			if (!Info.bPowerSource)
			{
				continue;
			}
			FCirrovaObservationSpec Observation;
			Observation.StableKey = FName(*FString::Printf(
				TEXT("%s.Shaft.Omega"), *Info.NodeId.ToString()));
			Observation.Node = Info.NodeId;
			Observation.Port = FName(TEXT("shaft"));
			Observation.Kind = EObservationKind::RotationalOmega;
			Observation.Phase = ECirrovaSamplePhase::PostSolveResult;
			Observation.Unit = ECirrovaOutputUnit::RadiansPerSecond;
			Observation.bPrimaryTachometer = Info.NodeId == PrimaryPowerSourceNode;
			Observation.bContinuous = true;
			OutSpec.Observations.Add(MoveTemp(Observation));
		}
		for (const FModularModuleInfo& Info : Infos)
		{
			if (Info.NodeKind != ENodeKind::Wheel)
			{
				continue;
			}
			FCirrovaObservationSpec Observation;
			Observation.StableKey = FName(*FString::Printf(
				TEXT("Wheel.%lld.Shaft.Omega"), Info.Module->StableId));
			Observation.Node = Info.NodeId;
			Observation.Port = FName(TEXT("shaft"));
			Observation.Kind = EObservationKind::RotationalOmega;
			Observation.Phase = ECirrovaSamplePhase::PostSolveResult;
			Observation.Unit = ECirrovaOutputUnit::RadiansPerSecond;
			Observation.bPrimaryTachometer = false;
			Observation.bContinuous = true;
			OutSpec.Observations.Add(MoveTemp(Observation));
		}

		// 旋转别名：动力源与车轮轴，以及唯一命名的变速箱/离合器端口。
		const auto AddRotationAlias = [&OutSpec](const FString& Key, const FName Node, const FName Port)
		{
			FCirrovaRotationAliasSpec Alias;
			Alias.StableKey = Key;
			Alias.Node = Node;
			Alias.Port = Port;
			OutSpec.RotationAliases.Add(MoveTemp(Alias));
		};
		for (const FModularModuleInfo& Info : Infos)
		{
			if (Info.bPowerSource)
			{
				AddRotationAlias(
					Info.NodeId.ToString() + TEXT(".Shaft"),
					Info.NodeId,
					FName(TEXT("shaft")));
			}
			if (Info.NodeKind == ENodeKind::Wheel)
			{
				AddRotationAlias(
					FString::Printf(TEXT("Wheel.%lld.Shaft"), Info.Module->StableId),
					Info.NodeId,
					FName(TEXT("shaft")));
			}
			if (Info.NodeKind == ENodeKind::Gearbox || Info.NodeKind == ENodeKind::Clutch)
			{
				AddRotationAlias(
					Info.NodeId.ToString() + TEXT(".Input"),
					Info.NodeId,
					FName(TEXT("in")));
				AddRotationAlias(
					Info.NodeId.ToString() + TEXT(".Output"),
					Info.NodeId,
					FName(TEXT("out")));
			}
		}

		OutSpec.bTracked = false;
		return true;
	}
}
