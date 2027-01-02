#include "CirrovaGraphLayout.h"

#include "CirrovaEditorGraphUtils.h"
#include "CirrovaEditorStyle.h"
#include "CirrovaInputContract.h"
#include "CirrovaModule.h"
#include "CirrovaModuleGraphDocument.h"

namespace
{
	constexpr double NodeWidth = 216.0;
	// 标题区与引脚行高取渲染后的实测值，避免布局矩形小于节点实际占位。
	constexpr double NodeHeaderHeight = 48.0;
	constexpr double NodePinRowHeight = 31.0;
	constexpr double NodePinInset = 14.0;
	const float NodePinRadius = 6.5f;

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
}

void FCirrovaGraphLayout::Rebuild(
	const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
	const CirrovaAuthoring::FCirrovaDefinitionEditorValidation& Validation,
	const TArray<FVector2D>& NodePositions
)
{
	Nodes.Reset();
	Edges.Reset();
	Bounds = FBox2D(ForceInit);

	const UCirrovaModuleGraph* Graph = Snapshot.GetModuleGraph();
	if (!Graph)
	{
		return;
	}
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
		const FVector2D Size = NodeSizeForPins(Node.InputPins.Num(), Node.OutputPins.Num());
		Node.Max = Node.Min + Size;
		for (int32 Index = 0; Index < Node.InputPins.Num(); ++Index)
		{
			FCirrovaGraphPinVisual& Pin = Node.InputPins[Index];
			Pin.Position = FVector2D(
				Node.Min.X + NodePinInset,
				Node.Min.Y + NodeHeaderHeight + Index * NodePinRowHeight + NodePinRowHeight * 0.5);
			Pin.Radius = NodePinRadius;
		}
		for (int32 Index = 0; Index < Node.OutputPins.Num(); ++Index)
		{
			FCirrovaGraphPinVisual& Pin = Node.OutputPins[Index];
			Pin.Position = FVector2D(
				Node.Max.X - NodePinInset,
				Node.Min.Y + NodeHeaderHeight + Index * NodePinRowHeight + NodePinRowHeight * 0.5);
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

	for (const FCirrovaGraphSource& Source : Graph->Sources)
	{
		const FCirrovaInputContractEntry* ContractEntry = Snapshot.InputContract.FindByPredicate(
			[&Source](const FCirrovaInputContractEntry& Entry) { return Entry.Name == Source.Channel; });

		FCirrovaGraphNodeVisual& Node = Nodes.AddDefaulted_GetRef();
		Node.StableId = Source.StableId;
		Node.Title = FString::Printf(TEXT("输入: %s"), *Source.Channel.ToString());
		Node.Subtitle = ContractEntry
			? CirrovaEditorGraph::DescribeInputContractValueType(ContractEntry->Type)
			: FString(TEXT("未在输入契约中声明"));
		Node.Min = TakeNextPosition();
		Node.HeaderColor = Style.GetDomainColor(CirrovaSimulation::EDomain::SignalScalar);
		Node.bError = ErrorNodes.Contains(Source.StableId);
		Node.bWarning = !Node.bError && WarningNodes.Contains(Source.StableId);

		FCirrovaGraphPinVisual Pin;
		Pin.PortName = CirrovaEditorGraph::SourceValuePort();
		Pin.Label = TEXT("值");
		Pin.Tooltip = TEXT("输出端口 · 信号 (SignalScalar)");
		Pin.bInput = false;
		Pin.bBidirectional = false;
		Pin.Domain = CirrovaSimulation::EDomain::SignalScalar;
		Pin.MaxConnections = 64;
		Pin.UsedConnections = CountPinUsage(Graph->Edges, Source.StableId, Pin.PortName);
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
			Meta.Add(CirrovaEditorGraph::DescribeInputContractValueType(ContractEntry->Type));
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

	for (const FCirrovaGraphModule& Module : Graph->Modules)
	{
		const UCirrovaModule* ModuleInstance = Module.Module.Get();
		FCirrovaGraphNodeVisual& Node = Nodes.AddDefaulted_GetRef();
		Node.StableId = Module.StableId;
		Node.Title = CirrovaEditorGraph::GetModuleDisplayName(ModuleInstance);
		if (ModuleInstance)
		{
			const FString CategoryText = CirrovaEditorGraph::DescribeModuleCategory(ModuleInstance->Category);
			Node.Subtitle = CategoryText;
		}
		else
		{
			Node.Subtitle = TEXT("未解析模块实例");
		}
		if (!Module.bEnabled)
		{
			Node.Subtitle += TEXT(" · 已禁用");
		}
		Node.Icon = ModuleInstance ? ModuleInstance->Icon : TSoftObjectPtr<UTexture2D>();
		Node.Min = TakeNextPosition();
		Node.HeaderColor = ModuleInstance
			? Style.ResolveModuleColor(*ModuleInstance)
			: Style.TextSecondary;
		Node.bEnabled = Module.bEnabled;
		Node.bDimmed = !Module.bEnabled;
		Node.bError = ErrorNodes.Contains(Module.StableId);
		Node.bWarning = !Node.bError && WarningNodes.Contains(Module.StableId);

		if (ModuleInstance)
		{
			for (const FCirrovaModulePortDecl& Port : ModuleInstance->Ports)
			{
				FCirrovaGraphPinVisual Pin;
				Pin.PortName = Port.Name;
				Pin.Label = Port.Name.ToString();
				Pin.Tooltip = FString::Printf(
					TEXT("%s · %s · 连接容量 %d"),
					*CirrovaAuthoring::DescribeDomain(Port.Domain),
					*CirrovaAuthoring::DescribeDirection(Port.Direction),
					FMath::Max(1, Port.MaxConnections));
				Pin.bInput = Port.Direction != CirrovaSimulation::EDirection::Output;
				Pin.bBidirectional = Port.Direction == CirrovaSimulation::EDirection::Bidirectional;
				Pin.Domain = Port.Domain;
				Pin.MaxConnections = FMath::Max(1, Port.MaxConnections);
				Pin.UsedConnections = CountPinUsage(Graph->Edges, Module.StableId, Port.Name);
				Pin.bConnected = Pin.UsedConnections > 0;
				if (Pin.bBidirectional)
				{
					// 双向端口双引脚：左侧输入引脚与右侧输出引脚各一枚，同名共享同一个端口。
					FCirrovaGraphPinVisual InputPin = Pin;
					InputPin.bInput = true;
					Node.InputPins.Add(InputPin);
					FCirrovaGraphPinVisual OutputPin = Pin;
					OutputPin.bInput = false;
					Node.OutputPins.Add(OutputPin);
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
		if (ModuleInstance)
		{
			Tooltip = CirrovaEditorGraph::GetModuleDisplayName(ModuleInstance);
			const FString DescriptionText = ModuleInstance->Description.ToString();
			if (!DescriptionText.IsEmpty())
			{
				Tooltip += TEXT("\n") + DescriptionText;
			}
			TArray<FString> Meta;
			if (!ModuleInstance->Category.IsNone())
			{
				Meta.Add(CirrovaEditorGraph::DescribeModuleCategory(ModuleInstance->Category));
			}
			Meta.Add(ModuleInstance->TypeId.ToString());
			Tooltip += FString::Printf(TEXT("\n%s"), *FString::Join(Meta, TEXT(" · ")));
			Tooltip += FString::Printf(
				TEXT("\n#%lld · %s · 端口 %d"),
				Module.StableId,
				Module.bEnabled ? TEXT("启用") : TEXT("已禁用"),
				ModuleInstance->Ports.Num());
		}
		else
		{
			Tooltip = FString::Printf(TEXT("#%lld · 缺少模块实例"), Module.StableId);
		}
		AppendNodeDiagnostics(Tooltip, Module.StableId);
		Node.Tooltip = MoveTemp(Tooltip);
		FinalizeNode(Node);
	}

	for (const FCirrovaGraphEdge& Edge : Graph->Edges)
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
		const CirrovaSimulation::EDomain Domain = TargetPin
			? TargetPin->Domain
			: (SourcePin ? SourcePin->Domain : CirrovaSimulation::EDomain::SignalScalar);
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

FVector2D FCirrovaGraphLayout::NodeSizeForPins(const int32 InputPinCount, const int32 OutputPinCount)
{
	const int32 PinRows = FMath::Max(1, FMath::Max(InputPinCount, OutputPinCount));
	return FVector2D(NodeWidth, NodeHeaderHeight + PinRows * NodePinRowHeight);
}
