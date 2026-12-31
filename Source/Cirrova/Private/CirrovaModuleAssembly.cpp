#include "CirrovaModuleAssembly.h"

#include "Containers/StringConv.h"
#include "CirrovaContainerUnits.h"
#include "CirrovaLog.h"
#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinitionValidation.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleRegistry.h"
#include "CirrovaTopologyFromModules.h"

namespace
{
	/** 执行器状态仅在行为配置完全相同时迁移；改线不是行为变更。 */
	bool SameBehavior(const FCirrovaModuleConfig& A, const FCirrovaModuleConfig& B)
	{
		if (A.TypeId != B.TypeId || A.ExecutorId != B.ExecutorId
			|| !A.LocalTransform.Equals(B.LocalTransform, 0.0)
			|| A.Parameters.Num() != B.Parameters.Num()) { return false; }
		for (const auto& [Key, Value] : A.Parameters)
		{
			const FCirrovaParameterValue* Other = B.Parameters.Find(Key);
			if (!Other || !Value.Equals(*Other)) { return false; }
		}
		return true;
	}

	std::string Utf8Text(const FString& Text)
	{
		return std::string(TCHAR_TO_UTF8(*Text));
	}

	FString FromUtf8(const std::string& Text)
	{
		return FString(UTF8_TO_TCHAR(Text.c_str()));
	}

	std::vector<CirrovaContainer::FPortDescriptor> ToCorePorts(const TArray<FCirrovaPortSchema>& Ports)
	{
		std::vector<CirrovaContainer::FPortDescriptor> Result;
		Result.reserve(static_cast<size_t>(Ports.Num()));
		for (const FCirrovaPortSchema& Port : Ports)
		{
			CirrovaContainer::FPortDescriptor Descriptor;
			Descriptor.Name = Utf8Text(Port.Name.ToString());
			Descriptor.Domain = Port.Domain;
			Descriptor.Direction = Port.Direction;
			Descriptor.MaxConnections = static_cast<uint32>(FMath::Max(Port.MaxConnections, 1));
			Result.push_back(std::move(Descriptor));
		}
		return Result;
	}

	std::vector<CirrovaContainer::FExecutionModeDesc> ToCoreModes(const TArray<FCirrovaModeSchema>& Modes)
	{
		std::vector<CirrovaContainer::FExecutionModeDesc> Result;
		Result.reserve(static_cast<size_t>(Modes.Num()));
		for (const FCirrovaModeSchema& Mode : Modes)
		{
			CirrovaContainer::FExecutionModeDesc Descriptor;
			Descriptor.ModeId = Mode.ModeId;
			Descriptor.Priority = Mode.Priority;
			Descriptor.ClassMask = Mode.ClassMask;
			Descriptor.RequiredCapabilities = Mode.RequiredCapabilities;
			for (const int32 Port : Mode.RequiredPorts)
			{
				if (Port >= 0) { Descriptor.RequiredPorts.push_back(static_cast<uint32>(Port)); }
			}
			for (const int32 Port : Mode.ForbiddenPorts)
			{
				if (Port >= 0) { Descriptor.ForbiddenPorts.push_back(static_cast<uint32>(Port)); }
			}
			Result.push_back(std::move(Descriptor));
		}
		return Result;
	}

	FCirrovaModuleTypeDescriptor MakeDescriptorFromResolved(
		const FCirrovaResolvedModuleDefinition& Definition
	)
	{
		FCirrovaModuleTypeDescriptor Descriptor;
		Descriptor.TypeId = Definition.TypeId;
		Descriptor.GraphTypeId = Definition.GraphTypeId;
		Descriptor.ExecutionClass = Definition.ExecutionClass;
		Descriptor.Ports = Definition.Ports;
		Descriptor.Modes = Definition.Modes;
		Descriptor.Outputs = Definition.Outputs;
		for (const FCirrovaDefinitionParameterSchema& Schema : Definition.Parameters)
		{
			if (Schema.Type != ECirrovaParameterValueType::Float)
			{
				// 原生描述符仅支持 Float schema；其他类型由定义参数校验器处理。
				continue;
			}
			FCirrovaParameterSchema Converted;
			Converted.Name = Schema.Name;
			Converted.Type = ECirrovaParameterType::Float;
			Converted.DefaultValue = Schema.DefaultValue.GetNumeric(0.0f);
			Converted.MinValue = Schema.MinValue.GetNumeric(0.0f);
			Converted.MaxValue = Schema.MaxValue.GetNumeric(0.0f);
			Converted.bExclusiveMin = Schema.bExclusiveMin;
			Converted.bExclusiveMax = Schema.bExclusiveMax;
			Converted.Unit = Schema.Unit;
			Converted.Description = Schema.Description.ToString();
			Descriptor.Parameters.Add(MoveTemp(Converted));
		}
		return Descriptor;
	}

	struct FPlannedModuleBindings
	{
		TArray<FCirrovaBoundModulePort> TriggerBindings;
		TArray<FCirrovaBoundModulePort> ShaftBindings;
	};

	bool IsScalarInputPort(const FCirrovaPortSchema& Port)
	{
		return Port.Domain == CirrovaContainer::EDomain::SignalScalar
			&& (Port.Direction == CirrovaContainer::EDirection::Input
				|| Port.Direction == CirrovaContainer::EDirection::Bidirectional);
	}

	bool IsRotationalInputPort(const FCirrovaPortSchema& Port)
	{
		return Port.Domain == CirrovaContainer::EDomain::Rotational1D
			&& (Port.Direction == CirrovaContainer::EDirection::Input
				|| Port.Direction == CirrovaContainer::EDirection::Bidirectional);
	}
}

bool FCirrovaModuleAssembly::Submit(
	const FCirrovaModuleGraphDocument& Document,
	const TArray<FCirrovaResolvedModuleDefinition>& ResolvedDefinitions,
	const bool bStartup,
	FString& OutError
)
{
	return CompileAndPublish(Document, ResolvedDefinitions, bStartup, OutError);
}

void FCirrovaModuleAssembly::SetBaseTopologyPlan(
	const CirrovaTopology::FCirrovaGtPlan& BasePlan,
	const TArray<CirrovaTopology::FCirrovaPtSampleBinding>& SampleBindings
)
{
	BaseGtPlan = BasePlan;
	BaseSampleBindings = SampleBindings;
}

bool FCirrovaModuleAssembly::FindRevisionLayout(
	const uint64 Revision,
	FCirrovaPlanRevisionLayout& OutLayout
) const
{
	for (const FCirrovaPlanRevisionLayout& Layout : RevisionLayouts)
	{
		if (Layout.Revision == Revision)
		{
			OutLayout = Layout;
			return true;
		}
	}
	return false;
}

uint64 FCirrovaModuleAssembly::GetLatestRevision() const
{
	uint64 Latest = Plan ? Plan->Revision : 0;
	for (const FCirrovaPlanRevisionLayout& Layout : RevisionLayouts)
	{
		Latest = FMath::Max(Latest, Layout.Revision);
	}
	return Latest;
}

bool FCirrovaModuleAssembly::CompileAndPublish(
	const FCirrovaModuleGraphDocument& Document,
	const TArray<FCirrovaResolvedModuleDefinition>& ResolvedDefinitions,
	const bool bStartup,
	FString& OutError
)
{
	OutError.Reset();
	const auto Fail = [&OutError](const TCHAR* Reason) { OutError = Reason; return false; };

	TMap<FName, const FCirrovaResolvedModuleDefinition*> ResolvedByTypeId;
	for (const FCirrovaResolvedModuleDefinition& Definition : ResolvedDefinitions)
	{
		if (Definition.TypeId.IsNone() || ResolvedByTypeId.Contains(Definition.TypeId)) { continue; }
		ResolvedByTypeId.Add(Definition.TypeId, &Definition);
	}
	TMap<int64, const FCirrovaResolvedModuleDefinition*> ResolvedByNode;
	if (ResolvedDefinitions.Num() == Document.Modules.Num())
	{
		for (int32 ModuleIndex = 0; ModuleIndex < Document.Modules.Num(); ++ModuleIndex)
		{
			if (ResolvedDefinitions[ModuleIndex].TypeId == Document.Modules[ModuleIndex].TypeId)
			{
				ResolvedByNode.Add(Document.Modules[ModuleIndex].StableId, &ResolvedDefinitions[ModuleIndex]);
			}
		}
	}

	CirrovaModuleGraph::FCirrovaModuleValidationResolver Resolver;
	Resolver.ResolveDescriptor = [&ResolvedByTypeId](
		const FName TypeId,
		FCirrovaModuleTypeDescriptor& OutDescriptor
	) -> bool
	{
		if (const FCirrovaResolvedModuleDefinition* Definition = ResolvedByTypeId.FindRef(TypeId))
		{
			OutDescriptor = MakeDescriptorFromResolved(*Definition);
			return true;
		}
		return FCirrovaModuleRegistry::Get().GetDescriptor(TypeId, OutDescriptor);
	};
	Resolver.ValidateParameters = [&ResolvedByTypeId](
		const FName TypeId,
		const TMap<FName, FCirrovaParameterValue>& Parameters,
		FString& OutParamError
	) -> bool
	{
		if (const FCirrovaResolvedModuleDefinition* Definition = ResolvedByTypeId.FindRef(TypeId))
		{
			return CirrovaModuleDefinitionValidation::ValidateParameterOverrides(
				Definition->Parameters,
				Parameters,
				OutParamError
			);
		}
		return FCirrovaModuleRegistry::Get().ValidateParameters(TypeId, Parameters, OutParamError);
	};
	Resolver.ResolveNodeDescriptor = [&ResolvedByNode, &ResolvedByTypeId](
		const int64 StableId,
		const FName TypeId,
		FCirrovaModuleTypeDescriptor& OutDescriptor
	) -> bool
	{
		if (const FCirrovaResolvedModuleDefinition* Definition = ResolvedByNode.FindRef(StableId))
		{
			OutDescriptor = MakeDescriptorFromResolved(*Definition);
			return true;
		}
		if (const FCirrovaResolvedModuleDefinition* Definition = ResolvedByTypeId.FindRef(TypeId))
		{
			OutDescriptor = MakeDescriptorFromResolved(*Definition);
			return true;
		}
		return FCirrovaModuleRegistry::Get().GetDescriptor(TypeId, OutDescriptor);
	};
	Resolver.ValidateNodeParameters = [&ResolvedByNode, &ResolvedByTypeId](
		const int64 StableId,
		const FName TypeId,
		const TMap<FName, FCirrovaParameterValue>& Parameters,
		FString& OutParamError
	) -> bool
	{
		const FCirrovaResolvedModuleDefinition* Definition = ResolvedByNode.FindRef(StableId);
		if (!Definition) { Definition = ResolvedByTypeId.FindRef(TypeId); }
		if (Definition)
		{
			return CirrovaModuleDefinitionValidation::ValidateParameterOverrides(
				Definition->Parameters,
				Parameters,
				OutParamError
			);
		}
		return FCirrovaModuleRegistry::Get().ValidateParameters(TypeId, Parameters, OutParamError);
	};

	FString ValidationError;
	FName ValidationCode = NAME_None;
	int64 ValidationNodeId = 0;
	FName ValidationPort = NAME_None;
	int64 ValidationEdgeId = 0;
	if (!Document.ValidateWithDiagnostic(
		ValidationError,
		&ValidationCode,
		&ValidationNodeId,
		&ValidationPort,
		&ValidationEdgeId,
		Resolver))
	{
		OutError = ValidationError.IsEmpty()
			? FString::Printf(
				TEXT("模块图校验失败（%s，节点 %lld，端口 %s，边 %lld）。"),
				*ValidationCode.ToString(),
				ValidationNodeId,
				*ValidationPort.ToString(),
				ValidationEdgeId
			)
			: ValidationError;
		return false;
	}

	TArray<FCirrovaModuleConfig> Candidate;
	Candidate.Reserve(Document.Modules.Num());
	TArray<const FCirrovaResolvedModuleDefinition*> ModuleDefinitions;
	ModuleDefinitions.Reserve(Document.Modules.Num());
	TMap<int64, const FCirrovaResolvedModuleDefinition*> DefinitionByStableId;
	TMap<int64, int32> ModuleIndexByStableId;
	const bool bDefinitionsAlignedToModules = ResolvedDefinitions.Num() == Document.Modules.Num();
	for (int32 Index = 0; Index < Document.Modules.Num(); ++Index)
	{
		const FCirrovaGraphModule& Module = Document.Modules[Index];
		const FCirrovaResolvedModuleDefinition* Definition = ResolvedByTypeId.FindRef(Module.TypeId);
		if (bDefinitionsAlignedToModules
			&& ResolvedDefinitions[Index].TypeId == Module.TypeId)
		{
			// 按文档顺序对齐的解析数组可区分同 TypeId 的节点级定义覆盖。
			Definition = &ResolvedDefinitions[Index];
		}
		if (!Definition)
		{
			OutError = FString::Printf(
				TEXT("模块 %d 的类型 %s 缺少解析定义。"),
				Index,
				*Module.TypeId.ToString()
			);
			return false;
		}
		ModuleDefinitions.Add(Definition);
		DefinitionByStableId.Add(Module.StableId, Definition);
		ModuleIndexByStableId.Add(Module.StableId, Index);

		FString DefinitionParameterError;
		if (!CirrovaModuleDefinitionValidation::ValidateParameterOverrides(
			Definition->Parameters,
			Module.Parameters,
			DefinitionParameterError))
		{
			OutError = FString::Printf(TEXT("模块 %d：%s"), Index, *DefinitionParameterError);
			return false;
		}

		FCirrovaModuleConfig Config = Module.ToConfig();
		Config.ExecutorId = Definition->ExecutorId;
		Config.TypeId = Definition->TypeId;
		Config.Parameters.Reset();
		for (const FCirrovaDefinitionParameterSchema& Schema : Definition->Parameters)
		{
			Config.Parameters.Add(Schema.Name, Schema.DefaultValue);
		}
		for (const TPair<FName, FCirrovaParameterValue>& Pair : Module.Parameters)
		{
			Config.Parameters.Add(Pair.Key, Pair.Value);
		}
		Candidate.Add(MoveTemp(Config));
	}

	if (!Base || (!bStartup && !Plan && InitialRevision == 0)) { return Fail(TEXT("载具尚未初始化。")); }
	if (Plan && Plan->Revision >= static_cast<uint64>(MAX_int64)) { return Fail(TEXT("模块修订号已用尽。")); }

	const int64 NextAssemblyId = Document.AssemblyId;
	const bool bSameAssembly = Plan.IsValid() && AssemblyId == NextAssemblyId;
	const auto& Registry = FCirrovaModuleRegistry::Get();
	auto Next = MakeShared<FCirrovaModulePlan, ESPMode::ThreadSafe>();
	CirrovaContainer::FCompileError CompileError;
	std::unique_ptr<CirrovaContainer::FSimulator> Forked = Base->ForkTopology(&CompileError);
	if (!Forked)
	{
		const FString Detail = FromUtf8(CompileError.ToString());
		OutError = Detail.IsEmpty()
			? FString(TEXT("无法编译车体模板的拓扑分支。"))
			: FString::Printf(TEXT("无法编译车体模板的拓扑分支：%s"), *Detail);
		return false;
	}
	Next->Simulator.Reset(Forked.release());
	Next->Simulator->SetCapabilities(Registry.GetHostCapabilities());
	Next->Simulator->SetImplicitIslandSolveEnabled(bImplicitIslandSolveEnabled);
	Next->Revision = Plan ? Plan->Revision + 1 : (InitialRevision > 0 ? InitialRevision : 1);
	Next->PtSampleBindings = BaseSampleBindings;
	Next->LayoutId = BaseGtPlan.LayoutId;
	Next->HostCapabilities = Registry.GetHostCapabilities();
	CirrovaContainer::FGraph& Graph = Next->Simulator->Graph();
	const auto MakeFailMessage = [&OutError](const FString& Message) { OutError = Message; return false; };

	FInputs NextInputs;
	NextInputs.ByModule.Init(INDEX_NONE, Candidate.Num());
	TMap<int64, FInstance> NextInstances;
	TMap<uint64, FInstance> ByNode;
	TMap<int64, CirrovaContainer::FNodeId> NodeByStableId;
	TMap<int64, TArray<CirrovaContainer::FPortId>> PortsByStableId;
	TMap<int64, FPlannedModuleBindings> BindingsByStableId;
	TSet<int64> GtOnlyModules;
	TMap<uint64, FCirrovaModuleTypeDescriptor> Registered;

	const auto AddSource = [&](const int64 StableId, const FName Name, const float Level) -> int32
	{
		CirrovaContainer::FPortDescriptor SourceDescriptor;
		SourceDescriptor.Name = "level";
		SourceDescriptor.Domain = CirrovaContainer::EDomain::SignalScalar;
		SourceDescriptor.Direction = CirrovaContainer::EDirection::Output;
		SourceDescriptor.MaxConnections = static_cast<uint32>(CirrovaModuleGraph::MaxFanout);
		std::shared_ptr<CirrovaContainer::FExternalModule> SourceUnit =
			std::make_shared<CirrovaContainer::FExternalModule>(CirrovaContainer::FExternalModule::WithMetadata(
				0,
				static_cast<uint64>(StableId),
				CirrovaContainer::EExecutionClass::Signal,
				std::vector<CirrovaContainer::FPortDescriptor>{SourceDescriptor}
			));
		const CirrovaContainer::FNodeId Node = Graph.AddNode(SourceUnit);
		if (!Node.IsValid()) { return INDEX_NONE; }
		const CirrovaContainer::FPortId Port = Graph.GetNodePort(Node, 0);
		if (!Port.IsValid()) { return INDEX_NONE; }
		const int32 Channel = Next->TriggerSourcePorts.Add(Port);
		NextInputs.Levels.Add(Level);
		if (!Name.IsNone()) { NextInputs.ByName.Add(Name, Channel); }
		if (StableId != 0) { NextInputs.BySourceId.Add(StableId, Channel); }
		return Channel;
	};

	TMap<int64, TMap<FName, int32>> WiredChannelByModule;
	// 来源独立于边存在。改名不是换源；同名的新 ID 不继承旧电平。
	for (const FCirrovaGraphSource& Decl : Document.Sources)
	{
		const int32* Old = bSameAssembly ? Inputs.BySourceId.Find(Decl.StableId) : nullptr;
		const float OldLevel = Old && Inputs.Levels.IsValidIndex(*Old) ? Inputs.Levels[*Old] : 0.0f;
		if (AddSource(Decl.StableId, Decl.Channel, OldLevel) == INDEX_NONE)
		{
			OutError = FString::Printf(TEXT("无法建立控制源 %lld (%s)。"), Decl.StableId, *Decl.Channel.ToString());
			return false;
		}
	}
	// Validate 已校验输入源边、方向、容量及禁用端点。这里的索引只属于本修订。
	for (const FCirrovaGraphEdge& Edge : Document.Edges)
	{
		if (const int32* SourceChannel = NextInputs.BySourceId.Find(Edge.Source.NodeId))
		{
			WiredChannelByModule.FindOrAdd(Edge.Target.NodeId).Add(Edge.Target.Port, *SourceChannel);
			continue;
		}
		if (DefinitionByStableId.Contains(Edge.Source.NodeId)
			&& DefinitionByStableId.Contains(Edge.Target.NodeId))
		{
			// 模块输出到模块输入的边在全部物理模块节点创建后统一连接。
			continue;
		}
		OutError = FString::Printf(TEXT("模块图边 %lld 的来源 %lld 既不是输入源也不是模块。"),
			Edge.StableId, Edge.Source.NodeId);
		return false;
	}

	for (int32 Index = 0; Index < Candidate.Num(); ++Index)
	{
		const FCirrovaModuleConfig& Config = Candidate[Index];
		const FCirrovaResolvedModuleDefinition* Definition = ModuleDefinitions[Index];
		if (!Config.bEnabled) { continue; }
		if (!Definition)
		{
			OutError = FString::Printf(TEXT("模块 %d 缺少解析定义。"), Index);
			return false;
		}
		if (!Definition->bHasPhysicsExecutor)
		{
			GtOnlyModules.Add(Config.StableId);
			continue;
		}
		const uint64 Type = Definition->GraphTypeId;
		if (!Type)
		{
			OutError = FString::Printf(TEXT("模块 %d 的类型 %s 缺少 GraphTypeId。"), Index, *Config.TypeId.ToString());
			return false;
		}
		if (Config.StableId < 0 || (Config.StableId && NextInstances.Contains(Config.StableId)))
		{
			OutError = FString::Printf(TEXT("模块 %d 的 StableId 为负数或重复：%lld。"), Index, Config.StableId);
			return false;
		}
		if (Config.LocalTransform.ContainsNaN() || !Config.LocalTransform.IsRotationNormalized())
		{
			OutError = FString::Printf(TEXT("模块 %d 的安装位姿无效。"), Index);
			return false;
		}
		const FInstance* Previous = bSameAssembly && Config.StableId ? Instances.Find(Config.StableId) : nullptr;
		const bool bReuse = Previous
			&& Previous->Type == Type
			&& Configs.IsValidIndex(Previous->ConfigIndex)
			&& SameBehavior(Config, Configs[Previous->ConfigIndex]);
		FInstance Instance{Index, Type, bReuse ? Previous->Executor : nullptr};
		if (!Instance.Executor)
		{
			auto Executor = Registry.CreateByExecutor(Definition->ExecutorId, Config);
			if (!Executor)
			{
				OutError = FString::Printf(TEXT("模块 %d 的工厂拒绝了配置。"), Index);
				return false;
			}
			Instance.Executor = MakeShareable(Executor.Release());
		}
		if (Config.StableId) { NextInstances.Add(Config.StableId, Instance); }

		if (!Registered.Contains(Type))
		{
			Registered.Add(Type, MakeDescriptorFromResolved(*Definition));
		}
		const FCirrovaModuleTypeDescriptor* TypeDescriptor = Registered.Find(Type);
		if (!TypeDescriptor)
		{
			return Fail(TEXT("模块类型描述符缺失。"));
		}

		std::shared_ptr<CirrovaContainer::FExternalModule> ExternalModule =
			std::make_shared<CirrovaContainer::FExternalModule>(CirrovaContainer::FExternalModule::WithMetadataAndModes(
				Type,
				static_cast<uint64>(Config.StableId),
				TypeDescriptor->ExecutionClass,
				ToCorePorts(TypeDescriptor->Ports),
				ToCoreModes(TypeDescriptor->Modes)
			));
		const CirrovaContainer::FNodeId Node = Graph.AddNode(ExternalModule);
		if (!Node.IsValid())
		{
			return Fail(TEXT("无法建立效应器节点。"));
		}

		TArray<CirrovaContainer::FPortId> ModulePorts;
		ModulePorts.SetNum(TypeDescriptor->Ports.Num());
		for (int32 PortIndex = 0; PortIndex < TypeDescriptor->Ports.Num(); ++PortIndex)
		{
			ModulePorts[PortIndex] = Graph.GetNodePort(Node, static_cast<size_t>(PortIndex));
			if (!ModulePorts[PortIndex].IsValid())
			{
				return Fail(TEXT("无法建立效应器节点。"));
			}
		}

		FPlannedModuleBindings PlannedBindings;
		for (int32 PortIndex = 0; PortIndex < TypeDescriptor->Ports.Num(); ++PortIndex)
		{
			const FCirrovaPortSchema& Port = TypeDescriptor->Ports[PortIndex];
			if (IsRotationalInputPort(Port))
			{
				FCirrovaBoundModulePort Binding;
				Binding.Name = Port.Name;
				Binding.Slot = PortIndex;
				Binding.Port = ModulePorts[PortIndex];
				Binding.bConnected = false;
				PlannedBindings.ShaftBindings.Add(Binding);
			}
			else if (IsScalarInputPort(Port))
			{
				FCirrovaBoundModulePort Binding;
				Binding.Name = Port.Name;
				Binding.Slot = PortIndex;
				Binding.Port = ModulePorts[PortIndex];
				Binding.bConnected = false;
				PlannedBindings.TriggerBindings.Add(Binding);
			}
		}

		if (const TMap<FName, int32>* WiredChannels = WiredChannelByModule.Find(Config.StableId))
		{
			for (FCirrovaBoundModulePort& Binding : PlannedBindings.TriggerBindings)
			{
				const int32* Channel = WiredChannels->Find(Binding.Name);
				if (!Channel) { continue; }
				if (!Next->TriggerSourcePorts.IsValidIndex(*Channel))
				{
					OutError = FString::Printf(TEXT("模块 %d (StableId %lld) 无法接入控制源（每个源最多 %d 条边）：控制源无效。"),
						Index, Config.StableId, CirrovaModuleGraph::MaxFanout);
					return false;
				}
				std::string ConnectError;
				if (!Graph.Connect(Next->TriggerSourcePorts[*Channel], Binding.Port, nullptr, &ConnectError))
				{
					OutError = FString::Printf(TEXT("模块 %d (StableId %lld) 无法接入控制源（每个源最多 %d 条边）：%s"),
						Index, Config.StableId, CirrovaModuleGraph::MaxFanout, *FromUtf8(ConnectError));
					return false;
				}
				Binding.bConnected = true;
				// 模块索引句柄优先指向名为 Trigger 的输入，否则取首个已连接的标量输入。
				if (NextInputs.ByModule.IsValidIndex(Index)
					&& (NextInputs.ByModule[Index] == INDEX_NONE || Binding.Name == FName(TEXT("Trigger"))))
				{
					NextInputs.ByModule[Index] = *Channel;
				}
			}
		}

		ByNode.Add(Node.Raw(), MoveTemp(Instance));
		if (Config.StableId > 0)
		{
			NodeByStableId.Add(Config.StableId, Node);
			PortsByStableId.Add(Config.StableId, MoveTemp(ModulePorts));
			BindingsByStableId.Add(Config.StableId, MoveTemp(PlannedBindings));
		}
	}

	// 连接模块输出端口到模块输入端口，并标记目标输入已连接。
	const TMap<int64, FName> TopologyNodeIds = CirrovaTopologyFromModules::BuildTopologyNodeIds(
		CirrovaTopologyFromModules::FCirrovaModularTopologyInput{ &Document, &ResolvedDefinitions });
	const auto ResolveTopologyPort = [this, &TopologyNodeIds](
		const int64 StableId,
		const FCirrovaResolvedModuleDefinition& Definition,
		const FName ModulePort,
		CirrovaContainer::FPortId& OutPort,
		bool& bOutMapped) -> bool
	{
		bOutMapped = false;
		const FName* NodePort = Definition.TopologyBinding.PortToNodePort.Find(ModulePort);
		if (!NodePort) { return false; }
		bOutMapped = true;
		const FName* NodeId = TopologyNodeIds.Find(StableId);
		if (!NodeId) { return false; }
		const FString Key = FString::Printf(TEXT("%s.%s"), *NodeId->ToString(), *NodePort->ToString());
		const CirrovaContainer::FPortId* Found = TopologyPorts.Find(Key);
		if (!Found || !Found->IsValid()) { return false; }
		OutPort = *Found;
		return true;
	};
	const auto MarkTargetBindingConnected = [&BindingsByStableId](const int64 TargetNodeId, const FName TargetPort)
	{
		FPlannedModuleBindings* TargetBindings = BindingsByStableId.Find(TargetNodeId);
		if (!TargetBindings) { return; }
		for (FCirrovaBoundModulePort& Binding : TargetBindings->ShaftBindings)
		{
			if (Binding.Name == TargetPort)
			{
				Binding.bConnected = true;
				return;
			}
		}
		for (FCirrovaBoundModulePort& Binding : TargetBindings->TriggerBindings)
		{
			if (Binding.Name == TargetPort)
			{
				Binding.bConnected = true;
				return;
			}
		}
	};
	const auto ConnectModuleEdge = [&OutError, &Graph](
		const int64 EdgeId,
		const CirrovaContainer::FPortId SourcePort,
		const CirrovaContainer::FPortId TargetPort,
		const FName SourcePortName,
		const FName TargetPortName) -> bool
	{
		std::string ConnectError;
		if (!Graph.Connect(SourcePort, TargetPort, nullptr, &ConnectError))
		{
			OutError = FString::Printf(
				TEXT("模块图边 %lld 无法连接模块端口 %s -> %s：%s"),
				EdgeId,
				*SourcePortName.ToString(),
				*TargetPortName.ToString(),
				*FromUtf8(ConnectError)
			);
			return false;
		}
		return true;
	};

	for (const FCirrovaGraphEdge& Edge : Document.Edges)
	{
		const FCirrovaResolvedModuleDefinition* const* SourceDefinition =
			DefinitionByStableId.Find(Edge.Source.NodeId);
		const FCirrovaResolvedModuleDefinition* const* TargetDefinition =
			DefinitionByStableId.Find(Edge.Target.NodeId);
		if (!SourceDefinition || !TargetDefinition) { continue; }
		const int32* SourceIndex = ModuleIndexByStableId.Find(Edge.Source.NodeId);
		const int32* TargetIndex = ModuleIndexByStableId.Find(Edge.Target.NodeId);
		if (!SourceIndex || !TargetIndex) { continue; }
		if (!Candidate[*SourceIndex].bEnabled || !Candidate[*TargetIndex].bEnabled) { continue; }
		const bool bSourceTopology = *SourceDefinition
			&& (*SourceDefinition)->TopologyBinding.bCreatesTopologyNode;
		const bool bTargetTopology = *TargetDefinition
			&& (*TargetDefinition)->TopologyBinding.bCreatesTopologyNode;
		if (bSourceTopology && bTargetTopology) { continue; }

		if (bSourceTopology || bTargetTopology)
		{
			// 编写层预览无基础拓扑，拓扑端口边由文档校验与运行时拓扑编译处理。
			if (TopologyPorts.IsEmpty()) { continue; }
			if (bSourceTopology)
			{
				CirrovaContainer::FPortId SourcePort;
				bool bMapped = false;
				const bool bResolved = ResolveTopologyPort(
					Edge.Source.NodeId, **SourceDefinition, Edge.Source.Port, SourcePort, bMapped);
				if (!bMapped) { continue; }
				if (!bResolved)
				{
					OutError = FString::Printf(
						TEXT("模块图边 %lld 的拓扑源端口 %lld.%s 不在当前拓扑中。"),
						Edge.StableId, Edge.Source.NodeId, *Edge.Source.Port.ToString());
					return false;
				}
				if (GtOnlyModules.Contains(Edge.Target.NodeId) || !NodeByStableId.Contains(Edge.Target.NodeId))
				{
					OutError = FString::Printf(TEXT("模块图边 %lld 的目标模块缺少物理节点。"), Edge.StableId);
					return false;
				}
				const TArray<CirrovaContainer::FPortId>* TargetPorts = PortsByStableId.Find(Edge.Target.NodeId);
				const int32 TargetPortIndex = (*TargetDefinition)->Ports.IndexOfByPredicate(
					[&Edge](const FCirrovaPortSchema& Port) { return Port.Name == Edge.Target.Port; });
				if (!TargetPorts || TargetPortIndex == INDEX_NONE || !TargetPorts->IsValidIndex(TargetPortIndex))
				{
					OutError = FString::Printf(
						TEXT("模块图边 %lld 的模块端口 %s -> %s 无效。"),
						Edge.StableId, *Edge.Source.Port.ToString(), *Edge.Target.Port.ToString());
					return false;
				}
				if (!ConnectModuleEdge(Edge.StableId, SourcePort, (*TargetPorts)[TargetPortIndex], Edge.Source.Port, Edge.Target.Port))
				{
					return false;
				}
				MarkTargetBindingConnected(Edge.Target.NodeId, Edge.Target.Port);
				continue;
			}

			CirrovaContainer::FPortId TargetPort;
			bool bMapped = false;
			const bool bResolved = ResolveTopologyPort(
				Edge.Target.NodeId, **TargetDefinition, Edge.Target.Port, TargetPort, bMapped);
			if (!bMapped) { continue; }
			if (!bResolved)
			{
				OutError = FString::Printf(
					TEXT("模块图边 %lld 的拓扑目标端口 %lld.%s 不在当前拓扑中。"),
					Edge.StableId, Edge.Target.NodeId, *Edge.Target.Port.ToString());
				return false;
			}
			if (GtOnlyModules.Contains(Edge.Source.NodeId) || !NodeByStableId.Contains(Edge.Source.NodeId))
			{
				OutError = FString::Printf(TEXT("模块图边 %lld 的源模块缺少物理节点。"), Edge.StableId);
				return false;
			}
			const TArray<CirrovaContainer::FPortId>* SourcePorts = PortsByStableId.Find(Edge.Source.NodeId);
			const int32 SourcePortIndex = (*SourceDefinition)->Ports.IndexOfByPredicate(
				[&Edge](const FCirrovaPortSchema& Port) { return Port.Name == Edge.Source.Port; });
			if (!SourcePorts || SourcePortIndex == INDEX_NONE || !SourcePorts->IsValidIndex(SourcePortIndex))
			{
				OutError = FString::Printf(
					TEXT("模块图边 %lld 的模块端口 %s -> %s 无效。"),
					Edge.StableId, *Edge.Source.Port.ToString(), *Edge.Target.Port.ToString());
				return false;
			}
			if (!ConnectModuleEdge(Edge.StableId, (*SourcePorts)[SourcePortIndex], TargetPort, Edge.Source.Port, Edge.Target.Port))
			{
				return false;
			}
			continue;
		}

		if (GtOnlyModules.Contains(Edge.Source.NodeId) || GtOnlyModules.Contains(Edge.Target.NodeId))
		{
			OutError = FString::Printf(
				TEXT("模块图边 %lld 不能连接到无物理执行器的模块。"),
				Edge.StableId
			);
			return false;
		}
		if (!NodeByStableId.Contains(Edge.Source.NodeId) || !NodeByStableId.Contains(Edge.Target.NodeId))
		{
			OutError = FString::Printf(TEXT("模块图边 %lld 的模块物理节点缺失。"), Edge.StableId);
			return false;
		}
		const TArray<CirrovaContainer::FPortId>* SourcePorts = PortsByStableId.Find(Edge.Source.NodeId);
		const TArray<CirrovaContainer::FPortId>* TargetPorts = PortsByStableId.Find(Edge.Target.NodeId);
		if (!SourcePorts || !TargetPorts)
		{
			OutError = FString::Printf(TEXT("模块图边 %lld 的模块端口缺失。"), Edge.StableId);
			return false;
		}
		const int32 SourcePortIndex = (*SourceDefinition)->Ports.IndexOfByPredicate(
			[&Edge](const FCirrovaPortSchema& Port) { return Port.Name == Edge.Source.Port; });
		const int32 TargetPortIndex = (*TargetDefinition)->Ports.IndexOfByPredicate(
			[&Edge](const FCirrovaPortSchema& Port) { return Port.Name == Edge.Target.Port; });
		if (SourcePortIndex == INDEX_NONE || TargetPortIndex == INDEX_NONE
			|| !SourcePorts->IsValidIndex(SourcePortIndex)
			|| !TargetPorts->IsValidIndex(TargetPortIndex))
		{
			OutError = FString::Printf(
				TEXT("模块图边 %lld 的模块端口 %s -> %s 无效。"),
				Edge.StableId,
				*Edge.Source.Port.ToString(),
				*Edge.Target.Port.ToString()
			);
			return false;
		}
		if (!ConnectModuleEdge(Edge.StableId, (*SourcePorts)[SourcePortIndex], (*TargetPorts)[TargetPortIndex], Edge.Source.Port, Edge.Target.Port))
		{
			return false;
		}
		MarkTargetBindingConnected(Edge.Target.NodeId, Edge.Target.Port);
	}

	if (!Next->Simulator->Recompile(&CompileError))
	{
		const FString Detail = FromUtf8(CompileError.ToString());
		OutError = Detail.IsEmpty()
			? FString(TEXT("候选图编译失败。"))
			: FString::Printf(TEXT("候选图编译失败：%s"), *Detail);
		return false;
	}

	Next->Effectors.Reserve(ByNode.Num());
	for (const CirrovaContainer::FCompiledModule& Info : Next->Simulator->Compiled().Modules())
	{
		if (Info.Metadata.ModuleType == 0
			&& Info.Metadata.ExecutionClass == CirrovaContainer::EExecutionClass::Signal)
		{
			continue;
		}
		const FInstance* Binding = ByNode.Find(Info.Node.Raw());
		const FCirrovaModuleTypeDescriptor* TypeDescriptor = Binding ? Registered.Find(Binding->Type) : nullptr;
		const FPlannedModuleBindings* PlannedBindings = nullptr;
		if (Binding && Candidate.IsValidIndex(Binding->ConfigIndex))
		{
			PlannedBindings = BindingsByStableId.Find(Candidate[Binding->ConfigIndex].StableId);
		}
		if (!Binding || !TypeDescriptor || !PlannedBindings
			|| Info.Metadata.ModuleType != Binding->Type
			|| Info.Metadata.StableId != static_cast<uint64>(Candidate[Binding->ConfigIndex].StableId)
			|| Info.Ports.size() != static_cast<size_t>(TypeDescriptor->Ports.Num())
			|| Info.ClassMask == 0)
		{
			return MakeFailMessage(TEXT("编译计划中的效应器绑定不匹配。"));
		}

		FCirrovaBoundEffector Effector;
		Effector.ConfigIndex = Binding->ConfigIndex;
		Effector.Executor = Binding->Executor;
		Effector.ResolvedModeId = Info.ModeId;
		Effector.ResolvedClassMask = Info.ClassMask;
		Effector.StableId = Candidate[Binding->ConfigIndex].StableId;
		Effector.TypeId = Candidate[Binding->ConfigIndex].TypeId;
		Effector.OutputSchemas = TypeDescriptor->Outputs;

		Effector.ShaftBindings = PlannedBindings->ShaftBindings;
		for (FCirrovaBoundModulePort& PortBinding : Effector.ShaftBindings)
		{
			if (!TypeDescriptor->Ports.IsValidIndex(PortBinding.Slot))
			{
				return MakeFailMessage(TEXT("编译计划中的效应器轴端口绑定不匹配。"));
			}
			PortBinding.Port = Graph.GetNodePort(Info.Node, static_cast<size_t>(PortBinding.Slot));
			if (!PortBinding.Port.IsValid())
			{
				return MakeFailMessage(TEXT("编译计划中的效应器轴端口绑定不匹配。"));
			}
		}
		Effector.TriggerBindings = PlannedBindings->TriggerBindings;
		for (FCirrovaBoundModulePort& PortBinding : Effector.TriggerBindings)
		{
			if (!TypeDescriptor->Ports.IsValidIndex(PortBinding.Slot))
			{
				return MakeFailMessage(TEXT("编译计划中的效应器绑定不匹配。"));
			}
			PortBinding.Port = Graph.GetNodePort(Info.Node, static_cast<size_t>(PortBinding.Slot));
			if (!PortBinding.Port.IsValid())
			{
				return MakeFailMessage(TEXT("编译计划中的效应器绑定不匹配。"));
			}
		}

		Next->Effectors.Add(MoveTemp(Effector));
	}
	if (Next->Effectors.Num() != ByNode.Num()) { return Fail(TEXT("候选计划缺少效应器。")); }

	FCirrovaPlanRevisionLayout RevisionLayout;
	RevisionLayout.Revision = Next->Revision;
	RevisionLayout.LayoutId = BaseGtPlan.LayoutId;
	RevisionLayout.Modules.Reserve(Candidate.Num());
	for (int32 Index = 0; Index < Candidate.Num(); ++Index)
	{
		if (!Candidate[Index].bEnabled) { continue; }
		FCirrovaPlanModuleRef ModuleRef;
		ModuleRef.TypeId = Candidate[Index].TypeId;
		ModuleRef.StableId = Candidate[Index].StableId;
		RevisionLayout.Modules.Add(ModuleRef);
	}
	RevisionLayout.GtPlan = BaseGtPlan;
	RevisionLayout.GtPlan.Revision = Next->Revision;
	RevisionLayout.GtPlan.LayoutId = BaseGtPlan.LayoutId;
	RevisionLayout.GtPlan.Behaviors.Reset();
	for (const CirrovaTopology::FCirrovaGtBehaviorSlot& Slot : BaseGtPlan.Behaviors)
	{
		if (Slot.BehaviorId.IsNone()) { continue; }
		if (Slot.bRequiresPhysicsModule)
		{
			const bool bHasModule = RevisionLayout.Modules.ContainsByPredicate(
				[&Slot](const FCirrovaPlanModuleRef& Ref)
				{
					return Ref.TypeId == Slot.ModuleType && Ref.StableId == Slot.ModuleStableId;
				});
			if (!bHasModule) { continue; }
		}
		RevisionLayout.GtPlan.Behaviors.Add(Slot);
	}
	for (const FCirrovaBoundEffector& Effector : Next->Effectors)
	{
		const FCirrovaResolvedModuleDefinition* const* FoundDefinition =
			DefinitionByStableId.Find(Effector.StableId);
		const uint64 Type = FoundDefinition && *FoundDefinition
			? (*FoundDefinition)->GraphTypeId
			: 0;
		const FCirrovaModuleTypeDescriptor* TypeDescriptor = Type ? Registered.Find(Type) : nullptr;
		if (!TypeDescriptor) { continue; }
		for (const FCirrovaModuleOutputSchema& Schema : TypeDescriptor->Outputs)
		{
			bool bExists = false;
			for (const CirrovaTopology::FCirrovaGtModuleOutput& Existing : RevisionLayout.GtPlan.ModuleOutputs)
			{
				if (Existing.ModuleType == Effector.TypeId && Existing.Key == Schema.Key)
				{
					bExists = true;
					break;
				}
			}
			if (bExists) { continue; }
			CirrovaTopology::FCirrovaGtModuleOutput ModuleOutput;
			ModuleOutput.ModuleType = Effector.TypeId;
			ModuleOutput.Key = Schema.Key;
			ModuleOutput.Phase = Schema.Phase;
			ModuleOutput.Unit = Schema.Unit;
			ModuleOutput.bContinuous = Schema.bContinuous;
			ModuleOutput.bRequiresConnection = Schema.bRequiresConnection;
			RevisionLayout.GtPlan.ModuleOutputs.Add(ModuleOutput);
		}
	}
	RevisionLayouts.Add(RevisionLayout);
	RevisionLayouts.Sort([](const FCirrovaPlanRevisionLayout& A, const FCirrovaPlanRevisionLayout& B)
	{
		return A.Revision < B.Revision;
	});
	while (RevisionLayouts.Num() > 16)
	{
		int32 RemoveIndex = INDEX_NONE;
		for (int32 LayoutIndex = 0; LayoutIndex < RevisionLayouts.Num(); ++LayoutIndex)
		{
			if (RevisionLayouts[LayoutIndex].Revision != Next->Revision)
			{
				RemoveIndex = LayoutIndex;
				break;
			}
		}
		if (RemoveIndex == INDEX_NONE) { break; }
		RevisionLayouts.RemoveAt(RemoveIndex);
	}

	AssemblyId = NextAssemblyId;
	Configs = Candidate;
	Instances = MoveTemp(NextInstances);
	Inputs = MoveTemp(NextInputs);
	Plan = MoveTemp(Next);
	return true;
}

void FCirrovaModuleAssembly::Snapshot(FCirrovaVehicleAsyncInput& Out) const
{
	Out.ModulePlan = Plan;
	Out.TriggerLevels = Inputs.Levels;
}

bool FCirrovaModuleAssembly::SetTrigger(const int32 ModuleIndex, const bool bLevel)
{
	return SetTriggerLevel(ModuleIndex, bLevel ? 1.0f : 0.0f);
}

bool FCirrovaModuleAssembly::SetTrigger(const FName Name, const bool bLevel)
{
	return SetTriggerLevel(Name, bLevel ? 1.0f : 0.0f);
}

bool FCirrovaModuleAssembly::SetTriggerLevel(const int32 ModuleIndex, const float Level)
{
	if (!Inputs.ByModule.IsValidIndex(ModuleIndex)) { return false; }
	const int32 Channel = Inputs.ByModule[ModuleIndex];
	if (!Inputs.Levels.IsValidIndex(Channel)) { return false; }
	Inputs.Levels[Channel] = FMath::IsFinite(Level) ? FMath::Clamp(Level, 0.0f, 1.0f) : 0.0f;
	return true;
}

bool FCirrovaModuleAssembly::SetTriggerLevel(const FName Name, const float Level)
{
	const int32* Channel = Inputs.ByName.Find(Name);
	if (!Channel || !Inputs.Levels.IsValidIndex(*Channel)) { return false; }
	Inputs.Levels[*Channel] = FMath::IsFinite(Level) ? FMath::Clamp(Level, 0.0f, 1.0f) : 0.0f;
	return true;
}

void FCirrovaModuleAssembly::ResetLevels()
{
	for (float& Level : Inputs.Levels) { Level = 0.0f; }
}

bool FCirrovaModuleAssembly::GetResolvedMode(
	const int64 StableId,
	uint32& OutModeId,
	uint32& OutClassMask
) const
{
	if (!Plan || StableId <= 0) { return false; }
	for (const FCirrovaBoundEffector& Effector : Plan->Effectors)
	{
		if (Configs.IsValidIndex(Effector.ConfigIndex) && Configs[Effector.ConfigIndex].StableId == StableId)
		{
			OutModeId = Effector.ResolvedModeId;
			OutClassMask = Effector.ResolvedClassMask;
			return true;
		}
	}
	return false;
}
