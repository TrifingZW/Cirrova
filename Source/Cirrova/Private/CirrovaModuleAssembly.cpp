#include "CirrovaModuleAssembly.h"

#include "Containers/StringConv.h"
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

bool FCirrovaModuleAssembly::CompileAndPublish(
	const TArray<FCirrovaModuleConfig>& Candidate,
	const FCirrovaModuleGraphDocument* Document,
	const bool bStartup,
	FString& OutError
)
{
	OutError.Reset();
	const auto Fail = [&OutError](const TCHAR* Reason) { OutError = Reason; return false; };
	if (!BaseHandle || (!bStartup && !Plan)) { return Fail(TEXT("载具尚未初始化。")); }
	if (Plan && Plan->Revision >= static_cast<uint64>(MAX_int64)) { return Fail(TEXT("模块修订号已用尽。")); }

	const int64 NextAssemblyId = Document ? Document->AssemblyId : 0;
	const bool bSameAssembly = Plan.IsValid() && AssemblyId == NextAssemblyId;
	constexpr FLiminalPortDescriptor Source{ELiminalPortDomain::SignalScalar, ELiminalPortDirection::Output,
		CirrovaModuleGraph::MaxFanout};
	const auto& Registry = FCirrovaModuleRegistry::Get();
	auto Next = MakeShared<FCirrovaModulePlan, ESPMode::ThreadSafe>();
	Next->Handle = liminal_vehicle_fork_topology(BaseHandle);
	if (!Next->Handle) { return Fail(TEXT("无法编译车体模板的拓扑分支。")); }
	if (liminal_vehicle_set_capabilities(Next->Handle, Registry.GetHostCapabilities()) != ELiminalStatus::Ok)
	{
		return Fail(TEXT("无法同步宿主能力位。"));
	}
	Next->Revision = Plan ? Plan->Revision + 1 : 1;
	const auto Handle = Next->Handle;
	FInputs NextInputs;
	NextInputs.ByModule.Init(INDEX_NONE, Candidate.Num());
	TArray<uint8> NextShaftWired;
	NextShaftWired.Init(0, Candidate.Num());
	TMap<int64, FInstance> NextInstances;
	TMap<uint64, FInstance> ByNode;
	TMap<uint64, FCirrovaModuleTypeDescriptor> Registered;
	if (liminal_vehicle_register_module_type(Handle, 0, ELiminalExecutionClass::Signal, &Source, 1) != ELiminalStatus::Ok)
	{
		return Fail(TEXT("无法注册控制信号源。"));
	}

	const auto AddSource = [&](const int64 StableId, const FName Name, const uint8 Level) -> int32
	{
		uint64 Node = 0;
		uint64 Port = 0;
		if (liminal_vehicle_add_module(Handle, 0, static_cast<uint64>(StableId), &Node) != ELiminalStatus::Ok
			|| liminal_vehicle_port(Handle, Node, 0, &Port) != ELiminalStatus::Ok)
		{
			return INDEX_NONE;
		}
		const int32 Channel = Next->TriggerSourcePorts.Add(Port);
		NextInputs.Levels.Add(Level);
		if (!Name.IsNone()) { NextInputs.ByName.Add(Name, Channel); }
		if (StableId != 0) { NextInputs.BySourceId.Add(StableId, Channel); }
		return Channel;
	};

	TMap<int64, int32> WiredChannelByModuleId;
	TMap<int64, uint64> AnchorPortById;
	TMap<int64, TPair<uint64, FName>> WiredAnchorByModuleId;
	if (Document)
	{
		// 来源独立于边存在。改名不是换源；同名的新 ID 不继承旧电平。
		for (const FCirrovaGraphSource& Decl : Document->Sources)
		{
			const int32* Old = bSameAssembly ? Inputs.BySourceId.Find(Decl.StableId) : nullptr;
			if (AddSource(Decl.StableId, Decl.Channel, Old ? Inputs.Levels[*Old] : 0) == INDEX_NONE)
			{
				OutError = FString::Printf(TEXT("无法建立控制源 %lld (%s)。"), Decl.StableId, *Decl.Channel.ToString());
				return false;
			}
		}
		for (const FCirrovaGraphAnchor& Decl : Document->Anchors)
		{
			const uint64* Port = AnchorPorts.Find(Decl.Anchor);
			if (!Port || *Port == 0)
			{
				OutError = FString::Printf(TEXT("模块图锚点 %s (%lld) 未在车体拓扑中注册。"),
					*Decl.Anchor.ToString(), Decl.StableId);
				return false;
			}
			AnchorPortById.Add(Decl.StableId, *Port);
		}
		// Validate 已校验来源边与锚点边、方向、容量及禁用端点。这里的索引只属于本修订。
		for (const FCirrovaGraphEdge& Edge : Document->Edges)
		{
			if (const int32* SourceChannel = NextInputs.BySourceId.Find(Edge.Source.NodeId))
			{
				WiredChannelByModuleId.Add(Edge.Target.NodeId, *SourceChannel);
				continue;
			}
			if (const uint64* AnchorPort = AnchorPortById.Find(Edge.Source.NodeId))
			{
				WiredAnchorByModuleId.Add(Edge.Target.NodeId, TPair<uint64, FName>(*AnchorPort, Edge.Target.Port));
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
		const bool bReuse = Previous && Previous->Type == Type && SameBehavior(Config, Configs[Previous->ConfigIndex]);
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
			TArray<FLiminalPortDescriptor> LiminalPorts;
			LiminalPorts.Reserve(TypeDescriptor.Ports.Num());
			for (const FCirrovaPortSchema& Port : TypeDescriptor.Ports)
			{
				LiminalPorts.Add(FLiminalPortDescriptor{
					Port.Domain, Port.Direction, static_cast<size_t>(Port.MaxConnections)});
			}
			if (liminal_vehicle_register_module_type(Handle, Type, TypeDescriptor.ExecutionClass,
				LiminalPorts.GetData(), LiminalPorts.Num()) != ELiminalStatus::Ok)
			{
				OutError = FString::Printf(TEXT("模块类型 %s 注册失败。"), *Config.TypeId.ToString());
				return false;
			}
			for (const FCirrovaModeSchema& ModeSchema : TypeDescriptor.Modes)
			{
				TArray<uint32> RequiredPorts;
				RequiredPorts.Reserve(ModeSchema.RequiredPorts.Num());
				for (const int32 PortIndex : ModeSchema.RequiredPorts)
				{
					RequiredPorts.Add(static_cast<uint32>(PortIndex));
				}
				TArray<uint32> ForbiddenPorts;
				ForbiddenPorts.Reserve(ModeSchema.ForbiddenPorts.Num());
				for (const int32 PortIndex : ModeSchema.ForbiddenPorts)
				{
					ForbiddenPorts.Add(static_cast<uint32>(PortIndex));
				}
				FLiminalModeDescriptor Mode{};
				Mode.RequiredCapabilities = ModeSchema.RequiredCapabilities;
				Mode.RequiredPorts = RequiredPorts.GetData();
				Mode.RequiredPortCount = RequiredPorts.Num();
				Mode.ForbiddenPorts = ForbiddenPorts.GetData();
				Mode.ForbiddenPortCount = ForbiddenPorts.Num();
				Mode.ModeId = ModeSchema.ModeId;
				Mode.Priority = ModeSchema.Priority;
				Mode.ClassMask = ModeSchema.ClassMask;
				if (liminal_vehicle_register_module_mode(Handle, Type, &Mode) != ELiminalStatus::Ok)
				{
					OutError = FString::Printf(TEXT("模块类型 %s 的执行模式 %u 注册失败。"),
						*Config.TypeId.ToString(), ModeSchema.ModeId);
					return false;
				}
			}
			Registered.Add(Type, MoveTemp(TypeDescriptor));
		}
		uint64 Node = 0;
		uint64 InputPort = 0;
		if (liminal_vehicle_add_module(Handle, Type, static_cast<uint64>(Config.StableId), &Node) != ELiminalStatus::Ok
			|| liminal_vehicle_port(Handle, Node, 0, &InputPort) != ELiminalStatus::Ok)
		{
			return Fail(TEXT("无法建立效应器节点。"));
		}
		ByNode.Add(Node, MoveTemp(Instance));

		if (const TPair<uint64, FName>* Wire = WiredAnchorByModuleId.Find(Config.StableId))
		{
			const FCirrovaModuleTypeDescriptor* ShaftDescriptor = Registered.Find(Type);
			int32 PortIndex = INDEX_NONE;
			if (ShaftDescriptor)
			{
				for (int32 CandidateIndex = 0; CandidateIndex < ShaftDescriptor->Ports.Num(); ++CandidateIndex)
				{
					if (ShaftDescriptor->Ports[CandidateIndex].Name == Wire->Value)
					{
						PortIndex = CandidateIndex;
						break;
					}
				}
			}
			if (PortIndex == INDEX_NONE)
			{
				OutError = FString::Printf(TEXT("模块 %d (StableId %lld) 缺少锚点端口 %s。"),
					Index, Config.StableId, *Wire->Value.ToString());
				return false;
			}
			uint64 ModuleShaftPort = 0;
			if (liminal_vehicle_port(Handle, Node, static_cast<size_t>(PortIndex), &ModuleShaftPort) != ELiminalStatus::Ok
				|| liminal_vehicle_connect(Handle, Wire->Key, ModuleShaftPort, nullptr) != ELiminalStatus::Ok)
			{
				OutError = FString::Printf(TEXT("模块 %d (StableId %lld) 无法连接到锚点端口 %s。"),
					Index, Config.StableId, *Wire->Value.ToString());
				return false;
			}
			NextShaftWired[Index] = 1;
		}

		int32& Channel = NextInputs.ByModule[Index];
		if (Document)
		{
			const int32* Wired = WiredChannelByModuleId.Find(Config.StableId);
			if (!Wired) { continue; } // 无边：保留执行器，不创建可写的隐式来源。
			Channel = *Wired;
		}
		else if (const int32* Shared = NextInputs.ByName.Find(Config.TriggerChannel)) { Channel = *Shared; }
		else
		{
			uint8 Level = 0;
			if (bSameAssembly && !Config.TriggerChannel.IsNone())
			{
				if (const int32* Old = Inputs.ByName.Find(Config.TriggerChannel)) { Level = Inputs.Levels[*Old]; }
			}
			else if (bReuse && Config.TriggerChannel.IsNone() && Configs[Previous->ConfigIndex].TriggerChannel.IsNone())
			{
				Level = Inputs.Levels[Inputs.ByModule[Previous->ConfigIndex]];
			}
			Channel = AddSource(0, Config.TriggerChannel, Level);
			if (Channel == INDEX_NONE) { return Fail(TEXT("无法建立控制通道。")); }
		}
		if (liminal_vehicle_connect(Handle, Next->TriggerSourcePorts[Channel], InputPort, nullptr) != ELiminalStatus::Ok)
		{
			OutError = FString::Printf(TEXT("模块 %d (StableId %lld) 无法接入控制源（每个源最多 %d 条边）。"),
				Index, Config.StableId, CirrovaModuleGraph::MaxFanout);
			return false;
		}
	}

	if (liminal_vehicle_recompile(Handle) != ELiminalStatus::Ok)
	{
		char Buffer[1024] = {};
		liminal_vehicle_last_error(Handle, Buffer, sizeof(Buffer));
		Buffer[sizeof(Buffer) - 1] = '\0';
		OutError = Buffer[0] != '\0'
			? FString::Printf(TEXT("候选图编译失败：%s"), UTF8_TO_TCHAR(Buffer))
			: FString(TEXT("候选图编译失败。"));
		return false;
	}
	size_t Count = 0;
	if (liminal_vehicle_module_count(Handle, &Count) != ELiminalStatus::Ok) { return Fail(TEXT("无法读取候选计划。")); }
	Next->Effectors.Reserve(ByNode.Num());
	for (size_t Index = 0; Index < Count; ++Index)
	{
		FLiminalModuleInfo Info{};
		if (liminal_vehicle_module(Handle, Index, &Info) != ELiminalStatus::Ok) { return Fail(TEXT("无法读取模块元数据。")); }
		if (Info.ModuleType == 0 && Info.ExecutionClass == ELiminalExecutionClass::Signal) { continue; }
		const FInstance* Binding = ByNode.Find(Info.Node);
		uint64 InputPort = 0;
		uint32 ModeId = 0;
		uint32 ClassMask = 0;
		const FCirrovaModuleTypeDescriptor* TypeDescriptor = Binding ? Registered.Find(Binding->Type) : nullptr;
		if (!Binding || !TypeDescriptor || Info.ModuleType != Binding->Type
			|| Info.StableId != static_cast<uint64>(Candidate[Binding->ConfigIndex].StableId)
			|| Info.PortCount != static_cast<size_t>(TypeDescriptor->Ports.Num())
			|| liminal_vehicle_module_mode(Handle, Index, &ModeId, &ClassMask) != ELiminalStatus::Ok
			|| (ClassMask & (1u << static_cast<uint32>(ELiminalExecutionClass::Effector))) == 0
			|| liminal_vehicle_port(Handle, Info.Node, 0, &InputPort) != ELiminalStatus::Ok)
		{
			return Fail(TEXT("编译计划中的效应器绑定不匹配。"));
		}
		uint64 ShaftPort = 0;
		int32 ShaftPortIndex = INDEX_NONE;
		for (int32 PortIndex = 0; PortIndex < TypeDescriptor->Ports.Num(); ++PortIndex)
		{
			if (TypeDescriptor->Ports[PortIndex].Name == CirrovaModuleGraph::ShaftPort)
			{
				ShaftPortIndex = PortIndex;
				break;
			}
		}
		if (ShaftPortIndex != INDEX_NONE
			&& liminal_vehicle_port(Handle, Info.Node, static_cast<size_t>(ShaftPortIndex), &ShaftPort)
				!= ELiminalStatus::Ok)
		{
			return Fail(TEXT("编译计划中的效应器轴端口绑定不匹配。"));
		}
		const bool bShaftConnected = NextShaftWired[Binding->ConfigIndex] != 0;
		if (bShaftConnected && ShaftPort == 0) { return Fail(TEXT("编译计划中的效应器轴连接缺少端口。")); }
		Next->Effectors.Add({InputPort, Binding->ConfigIndex, Binding->Executor,
			NextInputs.ByModule[Binding->ConfigIndex] != INDEX_NONE, ModeId, ClassMask, ShaftPort, bShaftConnected});
	}
	if (Next->Effectors.Num() != ByNode.Num()) { return Fail(TEXT("候选计划缺少效应器。")); }

	Next->AppliedTriggerLevels = NextInputs.Levels;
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
	if (!Inputs.ByModule.IsValidIndex(ModuleIndex)) { return false; }
	const int32 Channel = Inputs.ByModule[ModuleIndex];
	if (!Inputs.Levels.IsValidIndex(Channel)) { return false; }
	Inputs.Levels[Channel] = bLevel;
	return true;
}

bool FCirrovaModuleAssembly::SetTrigger(const FName Name, const bool bLevel)
{
	const int32* Channel = Inputs.ByName.Find(Name);
	if (!Channel) { return false; }
	Inputs.Levels[*Channel] = bLevel;
	return true;
}

void FCirrovaModuleAssembly::ResetLevels()
{
	for (uint8& Level : Inputs.Levels) { Level = 0; }
}

void FCirrovaModuleAssembly::SetAnchorPort(const FName Name, const uint64 Port)
{
	AnchorPorts.Add(Name, Port);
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
