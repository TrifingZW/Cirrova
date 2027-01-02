#include "CirrovaModuleGraphCompiler.h"

#include "CirrovaModule.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleRuntime.h"
#include "CirrovaPhysicsStrategy.h"
#include "CirrovaPlanRevision.h"
#include "CirrovaSimulationExecution.h"
#include "CirrovaSimulationKernels.h"
#include "CirrovaSimulationSimulator.h"
#include "CirrovaSimulationTopology.h"
#include "CirrovaVehicleRuntime.h"

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace
{
	FString FromUtf8(const std::string& Value)
	{
		return Value.empty() ? FString() : FString(UTF8_TO_TCHAR(Value.c_str()));
	}

	FString CompileErrorText(const CirrovaSimulation::FCompileError& Error)
	{
		const FString Detail = FromUtf8(Error.ToString());
		return Detail.IsEmpty() ? FString(TEXT("运行拓扑编译失败")) : Detail;
	}

	CirrovaSimulation::FFrame ToCoreFrame(const FTransform& Transform)
	{
		// UE 基（X 前、Y 右、Z 上，cm）→ 运行内核基（X 右、Y 上、Z 前，m）。
		const FQuat CoreToUE(0.5f, 0.5f, 0.5f, 0.5f);
		const FQuat UEToCore = CoreToUE.Inverse();
		const FVector CoreTranslation = UEToCore.RotateVector(Transform.GetLocation()) * 0.01f;
		FQuat CoreRotation = UEToCore * Transform.GetRotation();
		CoreRotation.Normalize();

		CirrovaSimulation::FFrame Frame;
		Frame.Translation[0] = static_cast<float>(CoreTranslation.X);
		Frame.Translation[1] = static_cast<float>(CoreTranslation.Y);
		Frame.Translation[2] = static_cast<float>(CoreTranslation.Z);
		Frame.Rotation[0] = static_cast<float>(CoreRotation.X);
		Frame.Rotation[1] = static_cast<float>(CoreRotation.Y);
		Frame.Rotation[2] = static_cast<float>(CoreRotation.Z);
		Frame.Rotation[3] = static_cast<float>(CoreRotation.W);
		return Frame;
	}

	int32 FindModulePortIndex(const UCirrovaModule& Module, const FName PortName)
	{
		for (int32 Index = 0; Index < Module.Ports.Num(); ++Index)
		{
			if (Module.Ports[Index].Name == PortName)
			{
				return Index;
			}
		}
		return INDEX_NONE;
	}

	bool IsEmitDirection(const CirrovaSimulation::EDirection Direction)
	{
		return Direction == CirrovaSimulation::EDirection::Output
			|| Direction == CirrovaSimulation::EDirection::Bidirectional;
	}

	bool IsAcceptDirection(const CirrovaSimulation::EDirection Direction)
	{
		return Direction == CirrovaSimulation::EDirection::Input
			|| Direction == CirrovaSimulation::EDirection::Bidirectional;
	}

	bool IsPowerSourceType(const FName TypeId)
	{
		return TypeId == FName(TEXT("Engine")) || TypeId == FName(TEXT("Motor"));
	}
}

struct FCirrovaModuleGraphCompiler::FState
{
	struct FInputs
	{
		TArray<int32> ByModule;
		TMap<FName, int32> ByName;
		TMap<int64, int32> BySourceId;
		TArray<float> Levels;
	};

	TSharedPtr<FCirrovaModulePlan, ESPMode::ThreadSafe> Plan;
	TArray<FCirrovaInputContractEntry> InputContract;
	TArray<FCirrovaModuleGraphCompileDiagnostic> Diagnostics;
	FInputs Inputs;
	FCirrovaGtPlan BaseGtPlan;
	TArray<FCirrovaPlanRevisionLayout> RevisionLayouts;
	uint64 InitialRevision = 0;
	uint64 LayoutId = 0;
	uint64 HostCapabilities = 0;
	bool bImplicitIslandSolveEnabled = false;
};

FCirrovaModuleGraphCompiler::FCirrovaModuleGraphCompiler()
	: State(MakeUnique<FState>())
{
}

FCirrovaModuleGraphCompiler::~FCirrovaModuleGraphCompiler() = default;

void FCirrovaModuleGraphCompiler::SetHostCapabilities(const uint64 InCapabilities)
{
	State->HostCapabilities = InCapabilities;
}

uint64 FCirrovaModuleGraphCompiler::GetHostCapabilities() const
{
	return State->HostCapabilities;
}

void FCirrovaModuleGraphCompiler::SetInitialRevision(const uint64 InRevision)
{
	State->InitialRevision = InRevision;
}

void FCirrovaModuleGraphCompiler::SetImplicitIslandSolveEnabled(const bool bEnabled)
{
	State->bImplicitIslandSolveEnabled = bEnabled;
	if (State->Plan.IsValid() && State->Plan->Simulator)
	{
		State->Plan->Simulator->SetImplicitIslandSolveEnabled(bEnabled);
	}
}

void FCirrovaModuleGraphCompiler::SetLayoutId(const uint64 InLayoutId)
{
	State->LayoutId = InLayoutId;
	State->BaseGtPlan.LayoutId = InLayoutId;
}

void FCirrovaModuleGraphCompiler::SetPresentation(const TArray<FCirrovaGtPresentationEntry>& Entries)
{
	State->BaseGtPlan.Presentation = Entries;
}

void FCirrovaModuleGraphCompiler::SetBaseBehaviorSlots(const TArray<FCirrovaGtBehaviorSlot>& Slots)
{
	State->BaseGtPlan.Behaviors = Slots;
}

void FCirrovaModuleGraphCompiler::SetInputContract(const TArray<FCirrovaInputContractEntry>& InContract)
{
	State->InputContract = InContract;
}

const TArray<FCirrovaModuleGraphCompileDiagnostic>& FCirrovaModuleGraphCompiler::GetLastDiagnostics() const
{
	return State->Diagnostics;
}

const TArray<FCirrovaInputContractEntry>& FCirrovaModuleGraphCompiler::GetInputContract() const
{
	return State->InputContract;
}

const TSharedPtr<FCirrovaModulePlan, ESPMode::ThreadSafe>& FCirrovaModuleGraphCompiler::GetPlan() const
{
	return State->Plan;
}

uint64 FCirrovaModuleGraphCompiler::GetLatestRevision() const
{
	return State->Plan.IsValid() ? State->Plan->Revision : 0;
}

bool FCirrovaModuleGraphCompiler::FindRevisionLayout(
	const uint64 Revision,
	FCirrovaPlanRevisionLayout& OutLayout
) const
{
	for (const FCirrovaPlanRevisionLayout& Layout : State->RevisionLayouts)
	{
		if (Layout.Revision == Revision)
		{
			OutLayout = Layout;
			return true;
		}
	}
	return false;
}

void FCirrovaModuleGraphCompiler::Snapshot(FCirrovaVehicleAsyncInput& Out) const
{
	Out.ModulePlan = State->Plan;
	Out.TriggerLevels = State->Inputs.Levels;
}

bool FCirrovaModuleGraphCompiler::SetTrigger(const int32 ModuleIndex, const bool bLevel)
{
	return SetTriggerLevel(ModuleIndex, bLevel ? 1.0f : 0.0f);
}

bool FCirrovaModuleGraphCompiler::SetTrigger(const FName Name, const bool bLevel)
{
	return SetTriggerLevel(Name, bLevel ? 1.0f : 0.0f);
}

bool FCirrovaModuleGraphCompiler::SetTriggerLevel(const int32 ModuleIndex, const float Level)
{
	if (!State->Inputs.ByModule.IsValidIndex(ModuleIndex))
	{
		return false;
	}
	const int32 Channel = State->Inputs.ByModule[ModuleIndex];
	if (!State->Inputs.Levels.IsValidIndex(Channel))
	{
		return false;
	}
	State->Inputs.Levels[Channel] = FMath::IsFinite(Level) ? FMath::Clamp(Level, 0.0f, 1.0f) : 0.0f;
	return true;
}

bool FCirrovaModuleGraphCompiler::SetTriggerLevel(const FName Name, const float Level)
{
	const int32* Channel = State->Inputs.ByName.Find(Name);
	if (!Channel || !State->Inputs.Levels.IsValidIndex(*Channel))
	{
		return false;
	}
	State->Inputs.Levels[*Channel] = FMath::IsFinite(Level) ? FMath::Clamp(Level, 0.0f, 1.0f) : 0.0f;
	return true;
}

void FCirrovaModuleGraphCompiler::ResetLevels()
{
	for (float& Level : State->Inputs.Levels)
	{
		Level = 0.0f;
	}
}

bool FCirrovaModuleGraphCompiler::GetResolvedMode(
	const int64 StableId,
	uint32& OutModeId,
	uint32& OutClassMask
) const
{
	if (!State->Plan.IsValid() || StableId <= 0)
	{
		return false;
	}
	for (const FCirrovaBoundEffector& Effector : State->Plan->Effectors)
	{
		if (Effector.StableId == StableId)
		{
			OutModeId = Effector.ResolvedModeId;
			OutClassMask = Effector.ResolvedClassMask;
			return true;
		}
	}
	return false;
}

bool FCirrovaModuleGraphCompiler::Compile(
	const UCirrovaModuleGraph* Graph,
	const TArray<FCirrovaInputContractEntry>& InContract,
	const bool bStartup,
	FString& OutError
)
{
	if (!Graph)
	{
		OutError = TEXT("模块图为空。");
		State->Diagnostics.Reset();
		FCirrovaModuleGraphCompileDiagnostic Diagnostic;
		Diagnostic.Code = FName(TEXT("ModuleGraph.Null"));
		Diagnostic.Message = OutError;
		State->Diagnostics.Add(MoveTemp(Diagnostic));
		return false;
	}
	return Compile(*Graph, InContract, bStartup, OutError);
}

bool FCirrovaModuleGraphCompiler::Compile(
	const UCirrovaModuleGraph& Graph,
	const TArray<FCirrovaInputContractEntry>& InContract,
	const bool bStartup,
	FString& OutError
)
{
	(void)bStartup;
	OutError.Reset();
	FState& LocalState = *State;
	LocalState.InputContract = InContract;
	LocalState.Diagnostics.Reset();

	const auto Fail = [&LocalState, &OutError](
		const TCHAR* Code,
		const int64 StableId,
		const FName Port,
		const FString& Message) -> bool
	{
		FCirrovaModuleGraphCompileDiagnostic Diagnostic;
		Diagnostic.Severity = ECirrovaModuleGraphDiagnosticSeverity::Error;
		Diagnostic.Code = FName(Code);
		Diagnostic.StableId = StableId;
		Diagnostic.Port = Port;
		Diagnostic.Message = Message;
		LocalState.Diagnostics.Add(MoveTemp(Diagnostic));
		OutError = Message;
		return false;
	};

	struct FResolvedModule
	{
		int32 GraphIndex = INDEX_NONE;
		int64 StableId = 0;
		const FCirrovaGraphModule* GraphModule = nullptr;
		const UCirrovaModule* Module = nullptr;
		FName TypeId;
		std::shared_ptr<const CirrovaSimulation::FCirrovaPhysicsKernel> Kernel;
		TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> Executor;
	};

	TArray<FResolvedModule> ResolvedModules;
	ResolvedModules.Reserve(Graph.Modules.Num());
	TMap<int64, int32> GraphIndexByStableId;
	TMap<int64, const FCirrovaGraphModule*> GraphModuleByStableId;
	TSet<int64> EnabledStableIds;

	for (int32 ModuleIndex = 0; ModuleIndex < Graph.Modules.Num(); ++ModuleIndex)
	{
		const FCirrovaGraphModule& GraphModule = Graph.Modules[ModuleIndex];
		if (GraphModule.StableId > 0)
		{
			GraphIndexByStableId.Add(GraphModule.StableId, ModuleIndex);
		}
		if (!GraphModule.bEnabled)
		{
			continue;
		}
		if (!GraphModule.Module)
		{
			return Fail(
				TEXT("ModuleGraph.ModuleMissing"),
				GraphModule.StableId,
				NAME_None,
				FString::Printf(TEXT("模块 %d 的实例为空。"), ModuleIndex));
		}
		if (GraphModule.StableId <= 0)
		{
			return Fail(
				TEXT("ModuleGraph.InvalidStableId"),
				GraphModule.StableId,
				NAME_None,
				FString::Printf(TEXT("模块 %d（%s）的稳定标识必须为正整数。"), ModuleIndex, *GraphModule.Module->GetName()));
		}
		if (EnabledStableIds.Contains(GraphModule.StableId))
		{
			return Fail(
				TEXT("ModuleGraph.DuplicateStableId"),
				GraphModule.StableId,
				NAME_None,
				FString::Printf(TEXT("模块稳定标识 %lld 重复。"), GraphModule.StableId));
		}
		EnabledStableIds.Add(GraphModule.StableId);
		GraphModuleByStableId.Add(GraphModule.StableId, &GraphModule);

		UCirrovaModule* Module = GraphModule.Module.Get();
		FString ContractError;
		if (!Module->ValidateModuleContract(ContractError))
		{
			return Fail(
				TEXT("ModuleGraph.ModuleContract"),
				GraphModule.StableId,
				NAME_None,
				FString::Printf(
					TEXT("模块 %lld（%s）契约校验失败：%s"),
					GraphModule.StableId,
					*Module->GetName(),
					*ContractError));
		}
		const UCirrovaPhysicsStrategy* Strategy = Module->GetPhysics();
		if (!Strategy)
		{
			return Fail(
				TEXT("ModuleGraph.ModulePhysics"),
				GraphModule.StableId,
				NAME_None,
				FString::Printf(TEXT("模块 %lld（%s）缺少物理策略。"), GraphModule.StableId, *Module->GetName()));
		}
		FCirrovaModuleRuntimeSpec Spec;
		Strategy->BuildRuntime(*Module, Spec);
		if (!Spec.IsValid())
		{
			return Fail(
				TEXT("ModuleGraph.ModulePhysics"),
				GraphModule.StableId,
				NAME_None,
				FString::Printf(
					TEXT("模块 %lld（%s）物理策略未生成运行时内核：%s"),
					GraphModule.StableId,
					*Module->GetName(),
					Spec.Error.IsEmpty() ? TEXT("未知原因") : *Spec.Error));
		}
		if (GraphModule.LocalTransform.ContainsNaN() || !GraphModule.LocalTransform.IsRotationNormalized())
		{
			return Fail(
				TEXT("ModuleGraph.InvalidTransform"),
				GraphModule.StableId,
				NAME_None,
				FString::Printf(TEXT("模块 %lld 的安装位姿无效。"), GraphModule.StableId));
		}

		FResolvedModule& Resolved = ResolvedModules.AddDefaulted_GetRef();
		Resolved.GraphIndex = ModuleIndex;
		Resolved.StableId = GraphModule.StableId;
		Resolved.GraphModule = &GraphModule;
		Resolved.Module = Module;
		Resolved.TypeId = Module->TypeId;
		Resolved.Kernel = Spec.Kernel;
		Resolved.Executor = Spec.Executor;
	}

	struct FResolvedSource
	{
		int64 StableId = 0;
		FName Channel;
		bool bByStableId = false;
		float PreviousLevel = 0.0f;
	};

	TArray<FResolvedSource> Sources;
	Sources.Reserve(Graph.Sources.Num() + InContract.Num());
	TMap<int64, int32> SourceIndexByStableId;
	TSet<int64> SeenSourceStableIds;
	TSet<FName> ChannelNames;

	const auto AddSource = [&](
		const int64 SourceStableId,
		const FName Channel,
		const bool bByStableId) -> bool
	{
		FResolvedSource Source;
		Source.StableId = bByStableId ? SourceStableId : 0;
		Source.Channel = Channel;
		Source.bByStableId = bByStableId;
		if (bByStableId)
		{
			if (SourceStableId < 0)
			{
				return Fail(
					TEXT("ModuleGraph.InvalidSourceId"),
					SourceStableId,
					Channel,
					FString::Printf(TEXT("输入源稳定标识不得为负：%lld。"), SourceStableId));
			}
			if (SeenSourceStableIds.Contains(SourceStableId))
			{
				return Fail(
					TEXT("ModuleGraph.DuplicateStableId"),
					SourceStableId,
					Channel,
					FString::Printf(TEXT("输入源稳定标识 %lld 重复。"), SourceStableId));
			}
			if (SourceStableId > 0 && EnabledStableIds.Contains(SourceStableId))
			{
				return Fail(
					TEXT("ModuleGraph.DuplicateStableId"),
					SourceStableId,
					Channel,
					FString::Printf(TEXT("输入源稳定标识 %lld 与模块稳定标识冲突。"), SourceStableId));
			}
			SeenSourceStableIds.Add(SourceStableId);
			if (const int32* Old = LocalState.Inputs.BySourceId.Find(SourceStableId))
			{
				if (LocalState.Inputs.Levels.IsValidIndex(*Old))
				{
					Source.PreviousLevel = LocalState.Inputs.Levels[*Old];
				}
			}
		}
		else if (!Channel.IsNone())
		{
			if (const int32* Old = LocalState.Inputs.ByName.Find(Channel))
			{
				if (LocalState.Inputs.Levels.IsValidIndex(*Old))
				{
					Source.PreviousLevel = LocalState.Inputs.Levels[*Old];
				}
			}
		}

		const int32 SourceIndex = Sources.Add(Source);
		if (bByStableId)
		{
			SourceIndexByStableId.Add(SourceStableId, SourceIndex);
		}
		if (!Channel.IsNone())
		{
			ChannelNames.Add(Channel);
		}
		return true;
	};

	for (const FCirrovaGraphSource& GraphSource : Graph.Sources)
	{
		if (!AddSource(GraphSource.StableId, GraphSource.Channel, true))
		{
			return false;
		}
	}
	for (const FCirrovaInputContractEntry& Entry : InContract)
	{
		if (Entry.Name.IsNone() || ChannelNames.Contains(Entry.Name))
		{
			continue;
		}
		if (!AddSource(0, Entry.Name, false))
		{
			return false;
		}
	}

	FState::FInputs NextInputs;
	NextInputs.ByModule.Init(INDEX_NONE, Graph.Modules.Num());
	NextInputs.Levels.SetNum(Sources.Num());
	for (int32 SourceIndex = 0; SourceIndex < Sources.Num(); ++SourceIndex)
	{
		NextInputs.Levels[SourceIndex] = Sources[SourceIndex].PreviousLevel;
		if (!Sources[SourceIndex].Channel.IsNone())
		{
			NextInputs.ByName.Add(Sources[SourceIndex].Channel, SourceIndex);
		}
	}
	for (const TPair<int64, int32>& Pair : SourceIndexByStableId)
	{
		NextInputs.BySourceId.Add(Pair.Key, Pair.Value);
	}

	for (const FCirrovaGraphEdge& Edge : Graph.Edges)
	{
		const int32* SourceIndex = SourceIndexByStableId.Find(Edge.Source.NodeId);
		if (!SourceIndex)
		{
			continue;
		}
		const FCirrovaGraphModule* const* TargetGraphModule = GraphModuleByStableId.Find(Edge.Target.NodeId);
		if (!TargetGraphModule || !*TargetGraphModule)
		{
			continue;
		}
		const FCirrovaGraphModule& Target = **TargetGraphModule;
		if (!Target.bEnabled || !Target.Module)
		{
			continue;
		}
		const int32* GraphIndex = GraphIndexByStableId.Find(Target.StableId);
		if (!GraphIndex || !NextInputs.ByModule.IsValidIndex(*GraphIndex))
		{
			continue;
		}
		const int32 PortIndex = FindModulePortIndex(*Target.Module, Edge.Target.Port);
		if (PortIndex == INDEX_NONE)
		{
			continue;
		}
		const FCirrovaModulePortDecl& Decl = Target.Module->Ports[PortIndex];
		if (Decl.Domain != CirrovaSimulation::EDomain::SignalScalar || Decl.Direction == CirrovaSimulation::EDirection::Output)
		{
			continue;
		}
		if (NextInputs.ByModule[*GraphIndex] == INDEX_NONE || Decl.Name == FName(TEXT("trigger")))
		{
			NextInputs.ByModule[*GraphIndex] = *SourceIndex;
		}
	}

	CirrovaSimulation::FTopologyBuilder Builder;
	CirrovaSimulation::FPortDescriptor LevelDescriptor;
	LevelDescriptor.Name = "level";
	LevelDescriptor.Domain = CirrovaSimulation::EDomain::SignalScalar;
	LevelDescriptor.Direction = CirrovaSimulation::EDirection::Output;
	LevelDescriptor.MaxConnections = 8;
	const std::vector<CirrovaSimulation::FPortDescriptor> SourcePortDescriptors = { LevelDescriptor };

	TArray<CirrovaSimulation::FPortId> TriggerSourcePorts;
	TriggerSourcePorts.SetNum(Sources.Num());
	TMap<int64, CirrovaSimulation::FNodeId> SourceNodeByStableId;
	for (int32 SourceIndex = 0; SourceIndex < Sources.Num(); ++SourceIndex)
	{
		auto SourceKernel = std::make_shared<CirrovaSimulation::FModuleKernel>(SourcePortDescriptors);
		const uint64_t StableNodeId = Sources[SourceIndex].StableId > 0
			? static_cast<uint64_t>(Sources[SourceIndex].StableId)
			: 0;
		const CirrovaSimulation::FNodeId SourceNode = Builder.AddNode(StableNodeId, SourceKernel);
		if (!SourceNode.IsValid())
		{
			return Fail(
				TEXT("ModuleGraph.SourceNodeFailed"),
				Sources[SourceIndex].StableId,
				Sources[SourceIndex].Channel,
				FString::Printf(TEXT("无法建立输入源节点 %s。"), *Sources[SourceIndex].Channel.ToString()));
		}
		const CirrovaSimulation::FPortId SourcePort = Builder.GetNodePort(SourceNode, 0);
		if (!SourcePort.IsValid())
		{
			return Fail(
				TEXT("ModuleGraph.SourcePortFailed"),
				Sources[SourceIndex].StableId,
				Sources[SourceIndex].Channel,
				FString::Printf(TEXT("无法建立输入源端口 %s。"), *Sources[SourceIndex].Channel.ToString()));
		}
		TriggerSourcePorts[SourceIndex] = SourcePort;
		if (Sources[SourceIndex].bByStableId)
		{
			SourceNodeByStableId.Add(Sources[SourceIndex].StableId, SourceNode);
		}
	}

	TMap<int64, CirrovaSimulation::FNodeId> ModuleNodeByStableId;
	for (const FResolvedModule& Resolved : ResolvedModules)
	{
		const CirrovaSimulation::FNodeId Node = Builder.AddNode(
			static_cast<uint64_t>(Resolved.StableId),
			Resolved.Kernel,
			ToCoreFrame(Resolved.GraphModule->LocalTransform));
		if (!Node.IsValid())
		{
			return Fail(
				TEXT("ModuleGraph.ModuleNodeFailed"),
				Resolved.StableId,
				NAME_None,
				FString::Printf(TEXT("无法建立模块 %lld 的运行节点。"), Resolved.StableId));
		}
		ModuleNodeByStableId.Add(Resolved.StableId, Node);
	}

	for (const FCirrovaGraphEdge& Edge : Graph.Edges)
	{
		CirrovaSimulation::FPortId SourcePort;
		bool bSourceDirectionInvalid = false;
		FString SourceDirectionMessage;
		if (const int32* SourceIndex = SourceIndexByStableId.Find(Edge.Source.NodeId))
		{
			SourcePort = TriggerSourcePorts[*SourceIndex];
		}
		else
		{
			const FCirrovaGraphModule* const* SourceGraphModule = GraphModuleByStableId.Find(Edge.Source.NodeId);
			if (!SourceGraphModule || !*SourceGraphModule)
			{
				return Fail(
					TEXT("ModuleGraph.EdgeUnknownNode"),
					Edge.StableId,
					Edge.Source.Port,
					FString::Printf(TEXT("边 %lld 的源节点 %lld 不存在。"), Edge.StableId, Edge.Source.NodeId));
			}
			const FCirrovaGraphModule& SourceModule = **SourceGraphModule;
			if (!SourceModule.bEnabled)
			{
				continue;
			}
			if (!SourceModule.Module)
			{
				return Fail(
					TEXT("ModuleGraph.EdgeUnknownPort"),
					Edge.StableId,
					Edge.Source.Port,
					FString::Printf(TEXT("边 %lld 的源模块缺少实例。"), Edge.StableId));
			}
			const int32 SourcePortIndex = FindModulePortIndex(*SourceModule.Module, Edge.Source.Port);
			if (SourcePortIndex == INDEX_NONE)
			{
				return Fail(
					TEXT("ModuleGraph.EdgeUnknownPort"),
					Edge.StableId,
					Edge.Source.Port,
					FString::Printf(
						TEXT("边 %lld 的源端口 %lld.%s 不存在。"),
						Edge.StableId,
						Edge.Source.NodeId,
						*Edge.Source.Port.ToString()));
			}
			const FCirrovaModulePortDecl& SourceDecl = SourceModule.Module->Ports[SourcePortIndex];
			if (!IsEmitDirection(SourceDecl.Direction))
			{
				bSourceDirectionInvalid = true;
				SourceDirectionMessage = FString::Printf(
					TEXT("边 %lld 的源端口 %lld.%s 方向不可发出连接。"),
					Edge.StableId,
					Edge.Source.NodeId,
					*Edge.Source.Port.ToString());
			}
			else
			{
				const CirrovaSimulation::FNodeId* Node = ModuleNodeByStableId.Find(SourceModule.StableId);
				if (!Node)
				{
					return Fail(
						TEXT("ModuleGraph.ModuleNodeMissing"),
						Edge.StableId,
						Edge.Source.Port,
						FString::Printf(TEXT("边 %lld 的源模块缺少运行节点。"), Edge.StableId));
				}
				SourcePort = Builder.GetNodePort(*Node, static_cast<size_t>(SourcePortIndex));
				if (!SourcePort.IsValid())
				{
					return Fail(
						TEXT("ModuleGraph.EdgeUnknownPort"),
						Edge.StableId,
						Edge.Source.Port,
						FString::Printf(TEXT("边 %lld 的源端口句柄无效。"), Edge.StableId));
				}
			}
		}

		const FCirrovaGraphModule* const* TargetGraphModule = GraphModuleByStableId.Find(Edge.Target.NodeId);
		if (!TargetGraphModule || !*TargetGraphModule)
		{
			return Fail(
				TEXT("ModuleGraph.EdgeUnknownNode"),
				Edge.StableId,
				Edge.Target.Port,
				FString::Printf(TEXT("边 %lld 的目标节点 %lld 不是启用模块。"), Edge.StableId, Edge.Target.NodeId));
		}
		const FCirrovaGraphModule& TargetModule = **TargetGraphModule;
		if (!TargetModule.bEnabled)
		{
			continue;
		}
		if (!TargetModule.Module)
		{
			return Fail(
				TEXT("ModuleGraph.EdgeUnknownPort"),
				Edge.StableId,
				Edge.Target.Port,
				FString::Printf(TEXT("边 %lld 的目标模块缺少实例。"), Edge.StableId));
		}
		const int32 TargetPortIndex = FindModulePortIndex(*TargetModule.Module, Edge.Target.Port);
		if (TargetPortIndex == INDEX_NONE)
		{
			return Fail(
				TEXT("ModuleGraph.EdgeUnknownPort"),
				Edge.StableId,
				Edge.Target.Port,
				FString::Printf(
					TEXT("边 %lld 的目标端口 %lld.%s 不存在。"),
					Edge.StableId,
					Edge.Target.NodeId,
					*Edge.Target.Port.ToString()));
		}
		const FCirrovaModulePortDecl& TargetDecl = TargetModule.Module->Ports[TargetPortIndex];
		if (!IsAcceptDirection(TargetDecl.Direction))
		{
			return Fail(
				TEXT("ModuleGraph.EdgeDirection"),
				Edge.StableId,
				Edge.Target.Port,
				FString::Printf(
					TEXT("边 %lld 的目标端口 %lld.%s 方向不可接收连接。"),
					Edge.StableId,
					Edge.Target.NodeId,
					*Edge.Target.Port.ToString()));
		}
		if (bSourceDirectionInvalid)
		{
			return Fail(
				TEXT("ModuleGraph.EdgeDirection"),
				Edge.StableId,
				Edge.Source.Port,
				SourceDirectionMessage);
		}
		const CirrovaSimulation::FNodeId* TargetNode = ModuleNodeByStableId.Find(TargetModule.StableId);
		if (!TargetNode)
		{
			return Fail(
				TEXT("ModuleGraph.ModuleNodeMissing"),
				Edge.StableId,
				Edge.Target.Port,
				FString::Printf(TEXT("边 %lld 的目标模块缺少运行节点。"), Edge.StableId));
		}
		const CirrovaSimulation::FPortId TargetPort = Builder.GetNodePort(*TargetNode, static_cast<size_t>(TargetPortIndex));
		if (!TargetPort.IsValid())
		{
			return Fail(
				TEXT("ModuleGraph.EdgeUnknownPort"),
				Edge.StableId,
				Edge.Target.Port,
				FString::Printf(TEXT("边 %lld 的目标端口句柄无效。"), Edge.StableId));
		}

		std::string ConnectError;
		if (!Builder.Connect(SourcePort, TargetPort, nullptr, &ConnectError))
		{
			return Fail(
				TEXT("ModuleGraph.EdgeConnection"),
				Edge.StableId,
				Edge.Target.Port,
				FString::Printf(
					TEXT("边 %lld 连接 %lld.%s -> %lld.%s 失败：%s"),
					Edge.StableId,
					Edge.Source.NodeId,
					*Edge.Source.Port.ToString(),
					Edge.Target.NodeId,
					*Edge.Target.Port.ToString(),
					*FromUtf8(ConnectError)));
		}
	}
	(void)SourceNodeByStableId;

	CirrovaSimulation::FTopology Topology = std::move(Builder).Build();
	CirrovaSimulation::FCompileError CompileError;
	std::unique_ptr<CirrovaSimulation::FSimulator> Simulator = CirrovaSimulation::FSimulator::Create(
		std::move(Topology),
		LocalState.HostCapabilities,
		&CompileError);
	if (!Simulator)
	{
		return Fail(
			TEXT("ModuleGraph.TopologyCompile"),
			0,
			NAME_None,
			FString::Printf(TEXT("运行拓扑编译失败：%s"), *CompileErrorText(CompileError)));
	}

	const uint64 CurrentRevision = LocalState.Plan.IsValid() ? LocalState.Plan->Revision : 0;
	if (LocalState.Plan.IsValid() && CurrentRevision >= static_cast<uint64>(MAX_int64))
	{
		return Fail(TEXT("ModuleGraph.RevisionExhausted"), 0, NAME_None, TEXT("模块修订号已用尽。"));
	}

	auto Next = MakeShared<FCirrovaModulePlan, ESPMode::ThreadSafe>();
	Next->Simulator = TUniquePtr<CirrovaSimulation::FSimulator>(Simulator.release());
	Next->Revision = LocalState.Plan.IsValid()
		? CurrentRevision + 1
		: (LocalState.InitialRevision > 0 ? LocalState.InitialRevision : 1);
	Next->LayoutId = LocalState.LayoutId;
	Next->HostCapabilities = LocalState.HostCapabilities;
	Next->TriggerSourcePorts = MoveTemp(TriggerSourcePorts);
	Next->Simulator->SetImplicitIslandSolveEnabled(LocalState.bImplicitIslandSolveEnabled);

	FCirrovaGtPlan NextGtPlan = LocalState.BaseGtPlan;
	NextGtPlan.Revision = Next->Revision;
	NextGtPlan.LayoutId = LocalState.LayoutId;
	NextGtPlan.Observations.Reset();
	NextGtPlan.Outputs.Reset();
	NextGtPlan.ModuleOutputs.Reset();
	Next->PtSampleBindings.Reset();

	int64 PrimaryPowerStableId = 0;
	bool bHasPrimaryPower = false;
	for (const FResolvedModule& Resolved : ResolvedModules)
	{
		if (!IsPowerSourceType(Resolved.TypeId))
		{
			continue;
		}
		if (!bHasPrimaryPower || Resolved.StableId < PrimaryPowerStableId)
		{
			PrimaryPowerStableId = Resolved.StableId;
			bHasPrimaryPower = true;
		}
	}

	struct FReusableExecutor
	{
		FName TypeId;
		TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> Executor;
	};
	TMap<int64, FReusableExecutor> PreviousExecutors;
	if (LocalState.Plan.IsValid())
	{
		for (const FCirrovaBoundEffector& Effector : LocalState.Plan->Effectors)
		{
			if (Effector.Executor.IsValid() && Effector.StableId > 0 && !PreviousExecutors.Contains(Effector.StableId))
			{
				FReusableExecutor Entry;
				Entry.TypeId = Effector.TypeId;
				Entry.Executor = Effector.Executor;
				PreviousExecutors.Add(Effector.StableId, MoveTemp(Entry));
			}
		}
	}

	const CirrovaSimulation::FTopology& BuiltTopology = Next->Simulator->Topology();
	Next->Effectors.Reserve(ResolvedModules.Num());
	for (const FResolvedModule& Resolved : ResolvedModules)
	{
		const UCirrovaModule& Module = *Resolved.Module;
		const CirrovaSimulation::FNodeId Node = ModuleNodeByStableId.FindChecked(Resolved.StableId);

		FCirrovaBoundEffector Effector;
		Effector.ConfigIndex = Next->Effectors.Num();
		Effector.StableId = Resolved.StableId;
		Effector.TypeId = Resolved.TypeId;
		Effector.ResolvedModeId = 0;
		Effector.ResolvedClassMask = 0;
		Effector.Executor = Resolved.Executor;
		Effector.ModuleLocalTransform = Resolved.GraphModule ? Resolved.GraphModule->LocalTransform : FTransform::Identity;
		if (const FReusableExecutor* Previous = PreviousExecutors.Find(Resolved.StableId))
		{
			if (Previous->TypeId == Resolved.TypeId && Previous->Executor.IsValid())
			{
				Effector.Executor = Previous->Executor;
			}
		}
		for (const FCirrovaModuleOutputDecl& Output : Module.Outputs)
		{
			FCirrovaModuleOutputSchema Schema;
			Schema.Key = Output.Key;
			Schema.Phase = Output.Phase;
			Schema.Unit = Output.Unit;
			Schema.bContinuous = Output.bContinuous;
			Schema.bRequiresConnection = Output.bRequiresConnection;
			Schema.Semantics = Output.Semantics;
			Effector.OutputSchemas.Add(MoveTemp(Schema));
		}

		const int32 PortCount = FMath::Min(Module.Ports.Num(), static_cast<int32>(
			Resolved.Kernel->PortDescriptors().size()));
		for (int32 PortIndex = 0; PortIndex < PortCount; ++PortIndex)
		{
			const FCirrovaModulePortDecl& Decl = Module.Ports[PortIndex];
			const CirrovaSimulation::FPortId PortId = BuiltTopology.GetNodePort(Node, static_cast<size_t>(PortIndex));
			if (!PortId.IsValid())
			{
				return Fail(
					TEXT("ModuleGraph.PortHandleMissing"),
					Resolved.StableId,
					Decl.Name,
					FString::Printf(TEXT("模块 %lld 端口 %s 句柄无效。"), Resolved.StableId, *Decl.Name.ToString()));
			}
			const CirrovaSimulation::FTopologyPort* TopologyPort = BuiltTopology.GetPort(PortId);
			const bool bConnected = TopologyPort && !TopologyPort->ConnectedEdges.empty();

			if ((Decl.Domain == CirrovaSimulation::EDomain::Rotational1D
					|| Decl.Domain == CirrovaSimulation::EDomain::SignalScalar)
				&& Decl.Direction != CirrovaSimulation::EDirection::Output)
			{
				FCirrovaBoundModulePort Binding;
				Binding.Name = Decl.Name;
				Binding.Slot = PortIndex;
				Binding.Port = PortId;
				Binding.bConnected = bConnected;
				if (Decl.Domain == CirrovaSimulation::EDomain::Rotational1D)
				{
					Effector.ShaftBindings.Add(MoveTemp(Binding));
				}
				else
				{
					Effector.TriggerBindings.Add(MoveTemp(Binding));
				}
			}

			const bool bShaftObservation = Decl.Name == FName(TEXT("shaft"))
				&& Decl.Domain == CirrovaSimulation::EDomain::Rotational1D
				&& Decl.Direction != CirrovaSimulation::EDirection::Input
				&& (Resolved.TypeId == FName(TEXT("Wheel")) || IsPowerSourceType(Resolved.TypeId));
			if (bShaftObservation)
			{
				const FString TypeText = Resolved.TypeId.ToString();
				const bool bPrimaryPower = IsPowerSourceType(Resolved.TypeId) && Resolved.StableId == PrimaryPowerStableId;
				const FString NodeText = bPrimaryPower
					? FString::Printf(TEXT("%s.Main"), *TypeText)
					: FString::Printf(TEXT("%s.%lld"), *TypeText, Resolved.StableId);
				const FString StableKeyText = Resolved.TypeId == FName(TEXT("Wheel"))
					? FString::Printf(TEXT("Wheel.%lld.Shaft.Omega"), Resolved.StableId)
					: FString::Printf(TEXT("%s.Shaft.Omega"), *NodeText);

				FCirrovaGtObservation Observation;
				Observation.StableKey = FName(*StableKeyText);
				Observation.Node = FName(*NodeText);
				Observation.Port = Decl.Name;
				Observation.Kind = CirrovaTopology::EObservationKind::RotationalOmega;
				Observation.Phase = ECirrovaSamplePhase::PostSolveResult;
				Observation.Unit = ECirrovaOutputUnit::RadiansPerSecond;
				Observation.bPrimaryTachometer = IsPowerSourceType(Resolved.TypeId)
					&& Resolved.StableId == PrimaryPowerStableId;
				Observation.bContinuous = true;
				NextGtPlan.Observations.Add(Observation);

				FCirrovaOutputSpec OutputSpec;
				OutputSpec.StableKey = Observation.StableKey;
				OutputSpec.Phase = Observation.Phase;
				OutputSpec.Unit = Observation.Unit;
				OutputSpec.bContinuous = true;
				OutputSpec.bRequiresConnection = true;
				OutputSpec.Semantics = TEXT("Read-only rotational angular velocity at the named port.");
				NextGtPlan.Outputs.Add(MoveTemp(OutputSpec));

				FCirrovaPtSampleBinding SampleBinding;
				SampleBinding.StableKey = Observation.StableKey;
				SampleBinding.Port = PortId;
				SampleBinding.Kind = Observation.Kind;
				SampleBinding.Phase = Observation.Phase;
				SampleBinding.Unit = Observation.Unit;
				SampleBinding.bValidOnlyWhenConnected = true;
				Next->PtSampleBindings.Add(MoveTemp(SampleBinding));
			}
		}

		for (const FCirrovaModuleOutputSchema& Schema : Effector.OutputSchemas)
		{
			bool bExists = false;
			for (const FCirrovaGtModuleOutput& Existing : NextGtPlan.ModuleOutputs)
			{
				if (Existing.ModuleType == Resolved.TypeId && Existing.Key == Schema.Key)
				{
					bExists = true;
					break;
				}
			}
			if (bExists)
			{
				continue;
			}
			FCirrovaGtModuleOutput ModuleOutput;
			ModuleOutput.ModuleType = Resolved.TypeId;
			ModuleOutput.Key = Schema.Key;
			ModuleOutput.Phase = Schema.Phase;
			ModuleOutput.Unit = Schema.Unit;
			ModuleOutput.bContinuous = Schema.bContinuous;
			ModuleOutput.bRequiresConnection = Schema.bRequiresConnection;
			NextGtPlan.ModuleOutputs.Add(MoveTemp(ModuleOutput));
		}

		Next->Effectors.Add(MoveTemp(Effector));
	}

	TArray<FCirrovaGtBehaviorSlot> FilteredBehaviors;
	for (const FCirrovaGtBehaviorSlot& Slot : NextGtPlan.Behaviors)
	{
		if (Slot.BehaviorId.IsNone())
		{
			continue;
		}
		if (Slot.bRequiresPhysicsModule)
		{
			bool bHasModule = false;
			for (const FResolvedModule& Resolved : ResolvedModules)
			{
				if (Resolved.StableId == Slot.ModuleStableId && Resolved.TypeId == Slot.ModuleType)
				{
					bHasModule = true;
					break;
				}
			}
			if (!bHasModule)
			{
				continue;
			}
		}
		FilteredBehaviors.Add(Slot);
	}
	NextGtPlan.Behaviors = MoveTemp(FilteredBehaviors);

	FCirrovaPlanRevisionLayout RevisionLayout;
	RevisionLayout.Revision = Next->Revision;
	RevisionLayout.LayoutId = LocalState.LayoutId;
	RevisionLayout.Modules.Reserve(ResolvedModules.Num());
	for (const FResolvedModule& Resolved : ResolvedModules)
	{
		FCirrovaPlanModuleRef Ref;
		Ref.TypeId = Resolved.TypeId;
		Ref.StableId = Resolved.StableId;
		RevisionLayout.Modules.Add(Ref);
	}
	RevisionLayout.GtPlan = NextGtPlan;

	LocalState.Plan = Next;
	LocalState.Inputs = MoveTemp(NextInputs);
	LocalState.BaseGtPlan.Revision = Next->Revision;
	LocalState.BaseGtPlan.LayoutId = LocalState.LayoutId;
	LocalState.RevisionLayouts.Add(MoveTemp(RevisionLayout));
	LocalState.RevisionLayouts.Sort([](
		const FCirrovaPlanRevisionLayout& Left,
		const FCirrovaPlanRevisionLayout& Right)
	{
		return Left.Revision < Right.Revision;
	});
	while (LocalState.RevisionLayouts.Num() > 16)
	{
		int32 RemoveIndex = 0;
		if (LocalState.RevisionLayouts[0].Revision == Next->Revision && LocalState.RevisionLayouts.Num() > 1)
		{
			RemoveIndex = 1;
		}
		LocalState.RevisionLayouts.RemoveAt(RemoveIndex);
	}
	return true;
}

bool FCirrovaModuleGraphCompiler::Validate(
	const UCirrovaModuleGraph& Graph,
	const TArray<FCirrovaInputContractEntry>& InContract,
	const uint64 Capabilities,
	TArray<FCirrovaModuleGraphCompileDiagnostic>& OutDiagnostics
)
{
	FCirrovaModuleGraphCompiler Compiler;
	Compiler.SetHostCapabilities(Capabilities);
	FString Error;
	const bool bValid = Compiler.Compile(Graph, InContract, true, Error);
	OutDiagnostics = Compiler.GetLastDiagnostics();
	return bValid;
}
