#include "CirrovaModuleAssembly.h"

#include "Containers/StringConv.h"
#include "CirrovaContainerUnits.h"
#include "CirrovaLog.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleRegistry.h"

namespace
{
	/** 执行器状态仅在行为配置完全相同时迁移；改线不是行为变更。 */
	bool SameBehavior(const FCirrovaModuleConfig& A, const FCirrovaModuleConfig& B)
	{
		if (A.TypeId != B.TypeId || !A.LocalTransform.Equals(B.LocalTransform, 0.0)
			|| A.Parameters.Num() != B.Parameters.Num()) { return false; }
		for (const auto& [Key, Value] : A.Parameters)
		{
			const float* Other = B.Parameters.Find(Key);
			if (!Other || Value != *Other) { return false; }
		}
		return true;
	}

	CirrovaContainer::FPortId PortIdFromRaw(const uint64 Raw)
	{
		CirrovaContainer::FPortId Id;
		Id.Index = static_cast<uint32>(Raw & 0xFFFFFFFFu);
		Id.Generation = static_cast<uint32>(Raw >> 32);
		return Id;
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

	const FCirrovaBoundModulePort* FindPreferredConnectedBinding(
		const TArray<FCirrovaBoundModulePort>& Bindings,
		const FName PreferredName
	)
	{
		const FCirrovaBoundModulePort* FirstConnected = nullptr;
		for (const FCirrovaBoundModulePort& Binding : Bindings)
		{
			if (!Binding.bConnected) { continue; }
			if (Binding.Name == PreferredName) { return &Binding; }
			if (!FirstConnected) { FirstConnected = &Binding; }
		}
		return FirstConnected;
	}

	int32 FindPreferredBindingIndex(
		const TArray<FCirrovaBoundModulePort>& Bindings,
		const FName PreferredName
	)
	{
		const int32 PreferredIndex = Bindings.IndexOfByPredicate(
			[PreferredName](const FCirrovaBoundModulePort& Binding) { return Binding.Name == PreferredName; }
		);
		if (PreferredIndex != INDEX_NONE) { return PreferredIndex; }
		return Bindings.Num() > 0 ? 0 : INDEX_NONE;
	}
}

bool FCirrovaModuleAssembly::Submit(
	const TArray<FCirrovaModuleConfig>& Candidate,
	const bool bStartup,
	FString& OutError
)
{
	return CompileAndPublish(Candidate, nullptr, bStartup, OutError);
}

bool FCirrovaModuleAssembly::Submit(
	const FCirrovaModuleGraphDocument& Document,
	const bool bStartup,
	FString& OutError
)
{
	if (!Document.Validate(OutError)) { return false; }
	TArray<FCirrovaModuleConfig> Candidate;
	Candidate.Reserve(Document.Modules.Num());
	for (const FCirrovaGraphModule& Module : Document.Modules) { Candidate.Add(Module.ToConfig()); }
	return CompileAndPublish(Candidate, &Document, bStartup, OutError);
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
	const TArray<FCirrovaModuleConfig>& Candidate,
	const FCirrovaModuleGraphDocument* Document,
	const bool bStartup,
	FString& OutError
)
{
	OutError.Reset();
	const auto Fail = [&OutError](const TCHAR* Reason) { OutError = Reason; return false; };
	if (!Base || (!bStartup && !Plan && InitialRevision == 0)) { return Fail(TEXT("载具尚未初始化。")); }
	if (Plan && Plan->Revision >= static_cast<uint64>(MAX_int64)) { return Fail(TEXT("模块修订号已用尽。")); }

	const int64 NextAssemblyId = Document ? Document->AssemblyId : 0;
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
	TMap<uint64, FPlannedModuleBindings> NodeBindings;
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
	TMap<int64, CirrovaContainer::FPortId> AnchorPortById;
	TMap<int64, TMap<FName, CirrovaContainer::FPortId>> WiredAnchorByModule;
	if (Document)
	{
		// 来源独立于边存在。改名不是换源；同名的新 ID 不继承旧电平。
		for (const FCirrovaGraphSource& Decl : Document->Sources)
		{
			const int32* Old = bSameAssembly ? Inputs.BySourceId.Find(Decl.StableId) : nullptr;
			const float OldLevel = Old && Inputs.Levels.IsValidIndex(*Old) ? Inputs.Levels[*Old] : 0.0f;
			if (AddSource(Decl.StableId, Decl.Channel, OldLevel) == INDEX_NONE)
			{
				OutError = FString::Printf(TEXT("无法建立控制源 %lld (%s)。"), Decl.StableId, *Decl.Channel.ToString());
				return false;
			}
		}
		for (const FCirrovaGraphAnchor& Decl : Document->Anchors)
		{
			const uint64* RawPort = AnchorPorts.Find(Decl.Anchor);
			if (!RawPort || *RawPort == 0)
			{
				OutError = FString::Printf(TEXT("模块图锚点 %s (%lld) 未在车体拓扑中注册。"),
					*Decl.Anchor.ToString(), Decl.StableId);
				return false;
			}
			const CirrovaContainer::FPortId Port = PortIdFromRaw(*RawPort);
			if (!Port.IsValid())
			{
				OutError = FString::Printf(TEXT("模块图锚点 %s (%lld) 的端口无效。"),
					*Decl.Anchor.ToString(), Decl.StableId);
				return false;
			}
			AnchorPortById.Add(Decl.StableId, Port);
		}
		// Validate 已校验来源边与锚点边、方向、容量及禁用端点。这里的索引只属于本修订。
		for (const FCirrovaGraphEdge& Edge : Document->Edges)
		{
			if (const int32* SourceChannel = NextInputs.BySourceId.Find(Edge.Source.NodeId))
			{
				WiredChannelByModule.FindOrAdd(Edge.Target.NodeId).Add(Edge.Target.Port, *SourceChannel);
				continue;
			}
			if (const CirrovaContainer::FPortId* AnchorPort = AnchorPortById.Find(Edge.Source.NodeId))
			{
				WiredAnchorByModule.FindOrAdd(Edge.Target.NodeId).Add(Edge.Target.Port, *AnchorPort);
				continue;
			}
			OutError = FString::Printf(TEXT("模块图边 %lld 的来源 %lld 既不是控制源也不是锚点。"),
				Edge.StableId, Edge.Source.NodeId);
			return false;
		}
	}

	for (int32 Index = 0; Index < Candidate.Num(); ++Index)
	{
		const auto& Config = Candidate[Index];
		if (!Config.bEnabled) { continue; }
		const uint64 Type = Registry.GetGraphTypeId(Config.TypeId);
		if (!Type)
		{
			OutError = FString::Printf(TEXT("模块 %d 的类型 %s 未注册。"), Index, *Config.TypeId.ToString());
			if (Document || !bStartup) { return false; }
			UE_LOG(LogCirrova, Warning, TEXT("%s 已跳过。"), *OutError);
			OutError.Reset();
			continue;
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
		FString ParameterError;
		if (!Registry.ValidateParameters(Config.TypeId, Config.Parameters, ParameterError))
		{
			OutError = FString::Printf(TEXT("模块 %d：%s"), Index, *ParameterError);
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
			auto Executor = Registry.Create(Config);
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
			FCirrovaModuleTypeDescriptor TypeDescriptor;
			if (!Registry.GetDescriptor(Config.TypeId, TypeDescriptor))
			{
				OutError = FString::Printf(TEXT("模块 %d 的类型 %s 缺少描述符。"), Index, *Config.TypeId.ToString());
				return false;
			}
			Registered.Add(Type, MoveTemp(TypeDescriptor));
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

		if (Document && PlannedBindings.ShaftBindings.Num() > 0)
		{
			if (const TMap<FName, CirrovaContainer::FPortId>* WiredAnchors =
				WiredAnchorByModule.Find(Config.StableId))
			{
				for (FCirrovaBoundModulePort& Binding : PlannedBindings.ShaftBindings)
				{
					const CirrovaContainer::FPortId* AnchorPort = WiredAnchors->Find(Binding.Name);
					if (!AnchorPort) { continue; }
					std::string ConnectError;
					if (!Graph.Connect(*AnchorPort, Binding.Port, nullptr, &ConnectError))
					{
						OutError = FString::Printf(TEXT("模块 %d (StableId %lld) 无法连接到锚点端口 %s：%s"),
							Index, Config.StableId, *Binding.Name.ToString(), *FromUtf8(ConnectError));
						return false;
					}
					Binding.bConnected = true;
				}
			}
		}

		if (Document)
		{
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
				}
			}
			const FCirrovaBoundModulePort* LegacyTrigger =
				FindPreferredConnectedBinding(PlannedBindings.TriggerBindings, CirrovaModuleGraph::SinkPort);
			if (LegacyTrigger && NextInputs.ByModule.IsValidIndex(Index))
			{
				if (const TMap<FName, int32>* WiredChannels = WiredChannelByModule.Find(Config.StableId))
				{
					if (const int32* Channel = WiredChannels->Find(LegacyTrigger->Name))
					{
						NextInputs.ByModule[Index] = *Channel;
					}
				}
			}
		}
		else
		{
			const int32 LegacyTriggerIndex =
				FindPreferredBindingIndex(PlannedBindings.TriggerBindings, CirrovaModuleGraph::SinkPort);
			if (LegacyTriggerIndex != INDEX_NONE)
			{
				FCirrovaBoundModulePort& LegacyBinding = PlannedBindings.TriggerBindings[LegacyTriggerIndex];
				int32& Channel = NextInputs.ByModule[Index];
				if (const int32* Shared = NextInputs.ByName.Find(Config.TriggerChannel)) { Channel = *Shared; }
				else
				{
					float Level = 0.0f;
					if (bSameAssembly && !Config.TriggerChannel.IsNone())
					{
						if (const int32* Old = Inputs.ByName.Find(Config.TriggerChannel))
						{
							if (Inputs.Levels.IsValidIndex(*Old)) { Level = Inputs.Levels[*Old]; }
						}
					}
					else if (bReuse && Config.TriggerChannel.IsNone() && Configs[Previous->ConfigIndex].TriggerChannel.IsNone()
						&& Inputs.ByModule.IsValidIndex(Previous->ConfigIndex))
					{
						const int32 OldChannel = Inputs.ByModule[Previous->ConfigIndex];
						if (Inputs.Levels.IsValidIndex(OldChannel)) { Level = Inputs.Levels[OldChannel]; }
					}
					Channel = AddSource(0, Config.TriggerChannel, Level);
					if (Channel == INDEX_NONE) { return Fail(TEXT("无法建立控制通道。")); }
				}
				std::string ConnectError;
				if (!Graph.Connect(Next->TriggerSourcePorts[Channel], LegacyBinding.Port, nullptr, &ConnectError))
				{
					OutError = FString::Printf(TEXT("模块 %d (StableId %lld) 无法接入控制源（每个源最多 %d 条边）：%s"),
						Index, Config.StableId, CirrovaModuleGraph::MaxFanout, *FromUtf8(ConnectError));
					return false;
				}
				LegacyBinding.bConnected = true;
			}
		}

		ByNode.Add(Node.Raw(), MoveTemp(Instance));
		NodeBindings.Add(Node.Raw(), MoveTemp(PlannedBindings));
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
		const FPlannedModuleBindings* PlannedBindings = NodeBindings.Find(Info.Node.Raw());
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

		const FCirrovaBoundModulePort* LegacyTrigger =
			FindPreferredConnectedBinding(Effector.TriggerBindings, CirrovaModuleGraph::SinkPort);
		if (LegacyTrigger)
		{
			Effector.TriggerPort = LegacyTrigger->Port;
			Effector.bTriggerConnected = true;
		}
		const FCirrovaBoundModulePort* LegacyShaft =
			FindPreferredConnectedBinding(Effector.ShaftBindings, CirrovaModuleGraph::ShaftPort);
		if (LegacyShaft)
		{
			Effector.ShaftPort = LegacyShaft->Port;
			Effector.bShaftConnected = true;
		}
		Next->Effectors.Add(MoveTemp(Effector));
	}
	if (Next->Effectors.Num() != ByNode.Num()) { return Fail(TEXT("候选计划缺少效应器。")); }

	FCirrovaPlanRevisionLayout RevisionLayout;
	RevisionLayout.Revision = Next->Revision;
	RevisionLayout.LayoutId = BaseGtPlan.LayoutId;
	RevisionLayout.Modules.Reserve(Next->Effectors.Num());
	for (const FCirrovaBoundEffector& Effector : Next->Effectors)
	{
		FCirrovaPlanModuleRef ModuleRef;
		ModuleRef.TypeId = Effector.TypeId;
		ModuleRef.StableId = Effector.StableId;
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
		const uint64 Type = Registry.GetGraphTypeId(Effector.TypeId);
		const FCirrovaModuleTypeDescriptor* TypeDescriptor = Registered.Find(Type);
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

void FCirrovaModuleAssembly::SetAnchorPort(const FName Name, const CirrovaContainer::FPortId Port)
{
	AnchorPorts.Add(Name, Port.Raw());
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
