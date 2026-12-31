#include "CirrovaGraphLayout.h"

#include "CirrovaEditorStyle.h"
#include "CirrovaInputContract.h"
#include "CirrovaModuleCatalog.h"

namespace
{
	constexpr double NodeWidth = 216.0;
	constexpr double NodeHeaderHeight = 36.0;
	constexpr double NodePinRowHeight = 24.0;
	constexpr double NodeBodyPaddingTop = 8.0;
	constexpr double NodeBodyPaddingBottom = 10.0;
	constexpr double NodePinInset = 14.0;
	constexpr float NodePinRadius = 6.5f;

	FLinearColor HeaderColorForExecutionClass(
		const CirrovaContainer::EExecutionClass Class,
		const FCirrovaEditorStyle& Style
	)
	{
		switch (Class)
		{
		case CirrovaContainer::EExecutionClass::Signal:
			return Style.SignalScalar;
		case CirrovaContainer::EExecutionClass::Drivetrain1D:
			return Style.Rotational1D;
		case CirrovaContainer::EExecutionClass::SpatialJoint:
			return FLinearColor(0.55f, 0.45f, 0.85f, 1.0f);
		case CirrovaContainer::EExecutionClass::Effector:
			return FLinearColor(0.85f, 0.42f, 0.28f, 1.0f);
		case CirrovaContainer::EExecutionClass::Constraint:
			return FLinearColor(0.72f, 0.55f, 0.28f, 1.0f);
		case CirrovaContainer::EExecutionClass::Substance:
			return FLinearColor(0.35f, 0.7f, 0.5f, 1.0f);
		case CirrovaContainer::EExecutionClass::Presentation:
			return FLinearColor(0.68f, 0.45f, 0.75f, 1.0f);
		default:
			return Style.TextSecondary;
		}
	}

	int32 CountPinUsage(
		const TArray<FCirrovaGraphEdge>& Edges,
		const int64 NodeId,
		const FName PortName
	)
	{
		int32 Count = 0;
		for (const FCirrovaGraphEdge& Edge : Edges)
		{
			if (Edge.Source.NodeId == NodeId && Edge.Source.Port == PortName) { ++Count; }
			if (Edge.Target.NodeId == NodeId && Edge.Target.Port == PortName) { ++Count; }
		}
		return Count;
	}

	FString DescribeInputContractType(const ECirrovaInputContractValueType Type)
	{
		switch (Type)
		{
		case ECirrovaInputContractValueType::Bool: return FString(TEXT("Bool"));
		case ECirrovaInputContractValueType::Int: return FString(TEXT("Int"));
		case ECirrovaInputContractValueType::Float: return FString(TEXT("Float"));
		case ECirrovaInputContractValueType::Vector2D: return FString(TEXT("Vector2D"));
		case ECirrovaInputContractValueType::Vector3D: return FString(TEXT("Vector3D"));
		default: return FString(TEXT("未知类型"));
		}
	}
}

void FCirrovaGraphLayout::Rebuild(
	const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
	const CirrovaAuthoring::FCirrovaDefinitionEditorValidation& Validation,
	const TArray<CirrovaAuthoring::FCirrovaModuleTypeInfo>& InModuleLibrary,
	const TArray<FVector2D>& NodePositions
)
{
	Nodes.Reset();
	Edges.Reset();
	Bounds = FBox2D(ForceInit);

	const FCirrovaEditorStyle& Style = FCirrovaEditorStyle::Get();

	TSet<int64> ErrorNodes;
	TSet<int64> WarningNodes;
	TSet<int64> ErrorEdges;
	TMap<int64, FString> NodeDiagnosticText;
	for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Validation.Diagnostics)
	{
		const FString Line = Diagnostic.ToText();
		if (Diagnostic.NodeId != 0)
		{
			NodeDiagnosticText.FindOrAdd(Diagnostic.NodeId) += Line + TEXT("\n");
			if (Diagnostic.IsError())
			{
				ErrorNodes.Add(Diagnostic.NodeId);
			}
			else if (Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Warning)
			{
				WarningNodes.Add(Diagnostic.NodeId);
			}
		}
		if (Diagnostic.EdgeId != 0 && Diagnostic.IsError())
		{
			ErrorEdges.Add(Diagnostic.EdgeId);
		}
	}

	const auto FinalizeNode = [this](FCirrovaGraphNodeVisual& Node)
	{
		const FVector2D Size = NodeSizeFor(Node.InputPins.Num(), Node.OutputPins.Num());
		Node.Max = Node.Min + Size;
		for (int32 Index = 0; Index < Node.InputPins.Num(); ++Index)
		{
			FCirrovaGraphPinVisual& Pin = Node.InputPins[Index];
			Pin.Position = FVector2D(
				Node.Min.X + NodePinInset,
				Node.Min.Y + NodeHeaderHeight + NodeBodyPaddingTop + Index * NodePinRowHeight + NodePinRowHeight * 0.5);
			Pin.Radius = NodePinRadius;
		}
		for (int32 Index = 0; Index < Node.OutputPins.Num(); ++Index)
		{
			FCirrovaGraphPinVisual& Pin = Node.OutputPins[Index];
			Pin.Position = FVector2D(
				Node.Max.X - NodePinInset,
				Node.Min.Y + NodeHeaderHeight + NodeBodyPaddingTop + Index * NodePinRowHeight + NodePinRowHeight * 0.5);
			Pin.Radius = NodePinRadius;
		}
	};

	const auto AppendNodeDiagnostics = [&NodeDiagnosticText](FString& Tooltip, const int64 NodeId)
	{
		if (const FString* Text = NodeDiagnosticText.Find(NodeId))
		{
			Tooltip += TEXT("\n诊断：\n");
			Tooltip += *Text;
		}
	};

	int32 PositionIndex = 0;
	const auto TakeNextPosition = [&NodePositions, &PositionIndex]() -> FVector2D
	{
		if (NodePositions.IsValidIndex(PositionIndex))
		{
			return NodePositions[PositionIndex++];
		}
		++PositionIndex;
		return FVector2D::ZeroVector;
	};

	const auto BuildEdgeGeometry = [](
		const FVector2D& Start,
		const FVector2D& End,
		FCirrovaGraphEdgeVisual& OutEdge
	)
	{
		OutEdge.Start = Start;
		OutEdge.End = End;
		const double DeltaX = End.X - Start.X;
		double Offset = FMath::Abs(DeltaX) * 0.5;
		if (DeltaX >= 0.0)
		{
			Offset = FMath::Clamp(Offset, 40.0, 200.0);
		}
		else
		{
			Offset = FMath::Max(Offset, 40.0);
		}
		OutEdge.ControlStart = Start + FVector2D(Offset, 0.0);
		OutEdge.ControlEnd = End - FVector2D(Offset, 0.0);
	};

	// 输入源节点：引用输入契约条目，输出端口固定为 SourcePort（Value）。
	for (const FCirrovaGraphSource& Source : Snapshot.ModuleGraph.Sources)
	{
		const FCirrovaInputContractEntry* ContractEntry = Snapshot.InputContract.FindByPredicate(
			[&Source](const FCirrovaInputContractEntry& Entry) { return Entry.Name == Source.Channel; });

		FCirrovaGraphNodeVisual& Node = Nodes.AddDefaulted_GetRef();
		Node.StableId = Source.StableId;
		Node.Title = FString::Printf(TEXT("输入: %s"), *Source.Channel.ToString());
		Node.Subtitle = ContractEntry
			? DescribeInputContractType(ContractEntry->Type)
			: FString(TEXT("未在输入契约中声明"));
		Node.Min = TakeNextPosition();
		Node.HeaderColor = Style.GetDomainColor(CirrovaContainer::EDomain::SignalScalar);
		Node.bError = ErrorNodes.Contains(Source.StableId);
		Node.bWarning = !Node.bError && WarningNodes.Contains(Source.StableId);

		FCirrovaGraphPinVisual Pin;
		Pin.PortName = CirrovaModuleGraph::SourcePort;
		Pin.Label = TEXT("值");
		Pin.Tooltip = TEXT("输出端口 · 信号 (SignalScalar)");
		Pin.bInput = false;
		Pin.bBidirectional = false;
		Pin.Domain = CirrovaContainer::EDomain::SignalScalar;
		Pin.MaxConnections = FMath::Max(1, CirrovaModuleGraph::MaxFanout);
		Pin.UsedConnections = CountPinUsage(Snapshot.ModuleGraph.Edges, Source.StableId, Pin.PortName);
		Pin.bConnected = Pin.UsedConnections > 0;
		Node.OutputPins.Add(Pin);

		FString Tooltip = FString::Printf(TEXT("输入源：%s"), *Source.Channel.ToString());
		if (ContractEntry)
		{
			const FString DescriptionText = ContractEntry->Description.ToString();
			const FString Summary = DescriptionText.IsEmpty() ? ContractEntry->Semantics.ToString() : DescriptionText;
			if (!Summary.IsEmpty())
			{
				Tooltip += TEXT("\n") + Summary;
			}
			TArray<FString> Meta;
			Meta.Add(DescribeInputContractType(ContractEntry->Type));
			if (!ContractEntry->Unit.IsEmpty())
			{
				Meta.Add(ContractEntry->Unit);
			}
			Tooltip += FString::Printf(TEXT("\n%s"), *FString::Join(Meta, TEXT(" · ")));
		}
		else
		{
			Tooltip += TEXT("\n未在输入契约中声明");
		}
		Tooltip += FString::Printf(TEXT("\n#%lld"), Source.StableId);
		AppendNodeDiagnostics(Tooltip, Source.StableId);
		Node.Tooltip = MoveTemp(Tooltip);
		FinalizeNode(Node);
	}

	// 模块节点：端口来自解析后的模块定义（节点级覆盖优先）。
	for (const FCirrovaGraphModule& Module : Snapshot.ModuleGraph.Modules)
	{
		TOptional<CirrovaAuthoring::FCirrovaModuleTypeInfo> ResolvedTypeInfo;
		if (const FCirrovaModuleNodeOverride* Override = Snapshot.ModuleNodeOverrides.FindByPredicate(
			[&Module](const FCirrovaModuleNodeOverride& Candidate)
			{
				return Candidate.ModuleStableId == Module.StableId;
			}))
		{
			const FCirrovaModuleDefinitionRef& DefinitionRef = Override->Definition;
			const bool bHasDefinitionRef = !DefinitionRef.AssetPath.IsNull() || !DefinitionRef.ClassPath.IsNull();
			FCirrovaResolvedModuleDefinition Resolved;
			if (bHasDefinitionRef
				&& FCirrovaModuleCatalog::Get().ResolveEffectiveDefinition(DefinitionRef, Module.TypeId, Resolved))
			{
				ResolvedTypeInfo.Emplace(CirrovaAuthoring::BuildModuleTypeInfo(Resolved));
			}
		}
		const CirrovaAuthoring::FCirrovaModuleTypeInfo* TypeInfo = ResolvedTypeInfo.IsSet()
			? &ResolvedTypeInfo.GetValue()
			: InModuleLibrary.FindByPredicate([&Module](const CirrovaAuthoring::FCirrovaModuleTypeInfo& Info)
			{
				return Info.TypeId == Module.TypeId;
			});
		const CirrovaAuthoring::FCirrovaResolvedModuleMode* ResolvedMode =
			Validation.ResolvedModes.FindByPredicate([&Module](const CirrovaAuthoring::FCirrovaResolvedModuleMode& Mode)
			{
				return Mode.StableId == Module.StableId;
			});

		FCirrovaGraphNodeVisual& Node = Nodes.AddDefaulted_GetRef();
		Node.StableId = Module.StableId;
		Node.Title = (TypeInfo && !TypeInfo->DisplayName.IsEmpty())
			? TypeInfo->DisplayName.ToString()
			: Module.TypeId.ToString();
		if (TypeInfo)
		{
			const FString CategoryText = TypeInfo->Category.IsNone()
				? TypeInfo->ExecutionClassText
				: TypeInfo->Category.ToString();
			Node.Subtitle = FString::Printf(TEXT("%s · %s"), *CategoryText, *Module.TypeId.ToString());
		}
		else
		{
			Node.Subtitle = FString::Printf(TEXT("%s · 未解析"), *Module.TypeId.ToString());
		}
		if (ResolvedMode && ResolvedMode->ModeId != 0)
		{
			Node.Subtitle += FString::Printf(TEXT(" · 模式 %u"), ResolvedMode->ModeId);
		}
		if (!Module.bEnabled)
		{
			Node.Subtitle += TEXT(" · 已禁用");
		}
		Node.Min = TakeNextPosition();
		Node.HeaderColor = TypeInfo
			? HeaderColorForExecutionClass(TypeInfo->ExecutionClass, Style)
			: Style.NodeBorder;
		Node.bEnabled = Module.bEnabled;
		Node.bDimmed = !Module.bEnabled;
		Node.bError = ErrorNodes.Contains(Module.StableId);
		Node.bWarning = !Node.bError && WarningNodes.Contains(Module.StableId);

		if (TypeInfo)
		{
			for (const CirrovaAuthoring::FCirrovaPortTypeInfo& Port : TypeInfo->Ports)
			{
				FCirrovaGraphPinVisual Pin;
				Pin.PortName = Port.Name;
				Pin.Label = Port.Name.ToString();
				Pin.Tooltip = FString::Printf(TEXT("%s · %s%s"), *Port.DomainText, *Port.DirectionText,
					Port.UnitText.IsEmpty() ? TEXT("") : *FString::Printf(TEXT(" · %s"), *Port.UnitText));
				if (!Port.Semantics.IsEmpty())
				{
					Pin.Tooltip += TEXT("\n") + Port.Semantics;
				}
				Pin.bInput = Port.Direction != CirrovaContainer::EDirection::Output;
				Pin.bBidirectional = Port.Direction == CirrovaContainer::EDirection::Bidirectional;
				Pin.Domain = Port.Domain;
				Pin.MaxConnections = FMath::Max(1, Port.MaxConnections);
				Pin.UsedConnections = CountPinUsage(Snapshot.ModuleGraph.Edges, Module.StableId, Port.Name);
				Pin.bConnected = Pin.UsedConnections > 0;
				if (Pin.bBidirectional)
				{
					Node.InputPins.Add(Pin);
					Node.OutputPins.Add(Pin);
				}
				else if (Pin.bInput)
				{
					Node.InputPins.Add(Pin);
				}
				else
				{
					Node.OutputPins.Add(Pin);
				}
			}
		}

		FString Tooltip;
		if (TypeInfo)
		{
			Tooltip = TypeInfo->DisplayName.IsEmpty() ? Module.TypeId.ToString() : TypeInfo->DisplayName.ToString();
			const FString DescriptionText = TypeInfo->Description.ToString();
			if (!DescriptionText.IsEmpty())
			{
				Tooltip += TEXT("\n") + DescriptionText;
			}
			TArray<FString> Meta;
			if (!TypeInfo->Category.IsNone())
			{
				Meta.Add(TypeInfo->Category.ToString());
			}
			Meta.Add(TypeInfo->ExecutionClassText);
			Meta.Add(Module.TypeId.ToString());
			Tooltip += FString::Printf(TEXT("\n%s"), *FString::Join(Meta, TEXT(" · ")));
			Tooltip += FString::Printf(
				TEXT("\n#%lld · %s · 参数 %d · 端口 %d"),
				Module.StableId,
				Module.bEnabled ? TEXT("启用") : TEXT("已禁用"),
				TypeInfo->Parameters.Num(),
				TypeInfo->Ports.Num());
		}
		else
		{
			Tooltip = FString::Printf(TEXT("%s\n#%lld · 未解析模块定义"), *Module.TypeId.ToString(), Module.StableId);
		}
		AppendNodeDiagnostics(Tooltip, Module.StableId);
		Node.Tooltip = MoveTemp(Tooltip);
		FinalizeNode(Node);
	}

	// 边：任意端口到端口。
	for (const FCirrovaGraphEdge& Edge : Snapshot.ModuleGraph.Edges)
	{
		const FCirrovaGraphNodeVisual* SourceNode = FindNode(Edge.Source.NodeId);
		const FCirrovaGraphNodeVisual* TargetNode = FindNode(Edge.Target.NodeId);
		if (!SourceNode || !TargetNode)
		{
			continue;
		}
		const FCirrovaGraphPinVisual* SourcePin = FindPin(Edge.Source.NodeId, Edge.Source.Port, false);
		if (!SourcePin)
		{
			SourcePin = FindPin(Edge.Source.NodeId, Edge.Source.Port, true);
		}
		const FCirrovaGraphPinVisual* TargetPin = FindPin(Edge.Target.NodeId, Edge.Target.Port, true);
		if (!TargetPin)
		{
			TargetPin = FindPin(Edge.Target.NodeId, Edge.Target.Port, false);
		}
		const FVector2D Start = SourcePin
			? SourcePin->Position
			: FVector2D(SourceNode->Max.X, (SourceNode->Min.Y + SourceNode->Max.Y) * 0.5);
		const FVector2D End = TargetPin
			? TargetPin->Position
			: FVector2D(TargetNode->Min.X, (TargetNode->Min.Y + TargetNode->Max.Y) * 0.5);

		FCirrovaGraphEdgeVisual& Visual = Edges.AddDefaulted_GetRef();
		Visual.EdgeId = Edge.StableId;
		BuildEdgeGeometry(Start, End, Visual);
		const CirrovaContainer::EDomain Domain = TargetPin
			? TargetPin->Domain
			: (SourcePin ? SourcePin->Domain : CirrovaContainer::EDomain::SignalScalar);
		Visual.Color = Style.GetDomainColor(Domain);
		Visual.bError = ErrorEdges.Contains(Edge.StableId);
	}

	FBox2D NewBounds(ForceInit);
	for (const FCirrovaGraphNodeVisual& Node : Nodes)
	{
		NewBounds += Node.Min;
		NewBounds += Node.Max;
	}
	for (const FCirrovaGraphEdgeVisual& Edge : Edges)
	{
		NewBounds += Edge.Start;
		NewBounds += Edge.End;
		NewBounds += Edge.ControlStart;
		NewBounds += Edge.ControlEnd;
	}
	Bounds = NewBounds;
}

const FCirrovaGraphNodeVisual* FCirrovaGraphLayout::FindNode(const int64 StableId) const
{
	return Nodes.FindByPredicate([StableId](const FCirrovaGraphNodeVisual& Node)
	{
		return Node.StableId == StableId;
	});
}

const FCirrovaGraphPinVisual* FCirrovaGraphLayout::FindPin(
	const int64 NodeId,
	const FName PortName,
	const bool bInput
) const
{
	const FCirrovaGraphNodeVisual* Node = FindNode(NodeId);
	if (!Node)
	{
		return nullptr;
	}
	const TArray<FCirrovaGraphPinVisual>& Pins = bInput ? Node->InputPins : Node->OutputPins;
	return Pins.FindByPredicate([PortName](const FCirrovaGraphPinVisual& Pin)
	{
		return Pin.PortName == PortName;
	});
}

FVector2D FCirrovaGraphLayout::NodeSizeFor(const int32 InputPinCount, const int32 OutputPinCount) const
{
	const int32 PinRows = FMath::Max(1, FMath::Max(InputPinCount, OutputPinCount));
	return FVector2D(
		NodeWidth,
		NodeHeaderHeight + NodeBodyPaddingTop + PinRows * NodePinRowHeight + NodeBodyPaddingBottom);
}
