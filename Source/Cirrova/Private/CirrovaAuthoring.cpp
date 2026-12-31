#include "CirrovaAuthoring.h"

#include "CirrovaContainerSimulator.h"
#include "CirrovaContainerUnits.h"
#include "CirrovaDefinitionCompiler.h"
#include "CirrovaGameplayBehavior.h"
#include "CirrovaLog.h"
#include "CirrovaModuleAssembly.h"
#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinitionValidation.h"
#include "CirrovaObservation.h"
#include "CirrovaVehicleInput.h"
#include "CirrovaVehicleTopology.h"
#include "UObject/Class.h"
#include "Dom/JsonObject.h"
#include "JsonObjectConverter.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "UObject/Package.h"

namespace
{
	FString SeverityText(const ECirrovaDefinitionDiagnosticSeverity Severity)
	{
		switch (Severity)
		{
		case ECirrovaDefinitionDiagnosticSeverity::Info: return TEXT("信息");
		case ECirrovaDefinitionDiagnosticSeverity::Warning: return TEXT("警告");
		default: return TEXT("错误");
		}
	}

	FString DescribeRoleUnit(const ECirrovaRoleValueUnit Unit)
	{
		switch (Unit)
		{
		case ECirrovaRoleValueUnit::Degrees: return TEXT("度");
		case ECirrovaRoleValueUnit::Radians: return TEXT("弧度");
		case ECirrovaRoleValueUnit::Meters: return TEXT("米");
		case ECirrovaRoleValueUnit::Bool: return TEXT("布尔");
		default: return TEXT("无");
		}
	}

	FString DescribeRoleFieldName(const ECirrovaRoleField Field)
	{
		switch (Field)
		{
		case ECirrovaRoleField::Validity: return TEXT("Validity");
		case ECirrovaRoleField::SteerAngle: return TEXT("SteerAngle");
		case ECirrovaRoleField::SpinAngle: return TEXT("SpinAngle");
		case ECirrovaRoleField::Travel: return TEXT("Travel");
		case ECirrovaRoleField::InContact: return TEXT("InContact");
		default: return TEXT("Unknown");
		}
	}

	FString DescribeObservationKind(const CirrovaTopology::EObservationKind Kind)
	{
		switch (Kind)
		{
		case CirrovaTopology::EObservationKind::RotationalOmega: return TEXT("角速度 (rad/s)");
		case CirrovaTopology::EObservationKind::RotationalAngle: return TEXT("转角 (rad)");
		case CirrovaTopology::EObservationKind::ScalarSignal: return TEXT("标量信号 (无单位)");
		default: return TEXT("未知");
		}
	}

	CirrovaAuthoring::FCirrovaAuthoringDiagnostic MakeDiagnostic(
		const ECirrovaDefinitionDiagnosticSeverity Severity,
		const FName Code,
		const FString& Message
	)
	{
		CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic;
		Diagnostic.Severity = Severity;
		Diagnostic.Code = Code;
		Diagnostic.Message = Message;
		return Diagnostic;
	}

	bool ParsePrefixedStableId(const FString& Key, const TCHAR* Prefix, int64& OutId)
	{
		const FString PrefixText(Prefix);
		if (!Key.StartsWith(PrefixText)) { return false; }
		const FString Tail = Key.Mid(PrefixText.Len());
		if (Tail.IsEmpty()) { return false; }
		for (const TCHAR Ch : Tail)
		{
			if (!FChar::IsDigit(Ch)) { return false; }
		}
		OutId = FCString::Strtoui64(*Tail, nullptr, 10);
		return OutId >= 0;
	}

	bool IsForbiddenToken(const FString& Text, FString& OutToken)
	{
		static const TCHAR* Tokens[] = {
			TEXT("FCirrovaModulePlan"),
			TEXT("FCirrovaBoundEffector"),
			TEXT("FCirrovaModuleExecutor"),
			TEXT("FSimulator"),
			TEXT("FPortId"),
			TEXT("FNodeId"),
			TEXT("UEdGraphNode"),
			TEXT("UEdGraph"),
			TEXT("EdGraphNode"),
			TEXT("EditorGraph"),
			TEXT("module_plan"),
			TEXT("bound_effector"),
			TEXT("module_executor"),
			TEXT("port_id"),
			TEXT("node_id_runtime"),
		};
		for (const TCHAR* Token : Tokens)
		{
			if (Text.Contains(Token, ESearchCase::CaseSensitive))
			{
				OutToken = Token;
				return true;
			}
		}
		return false;
	}

	bool IsDefinitionSnapshotEmptyGraph(const FCirrovaModuleGraphDocument& Graph)
	{
		return Graph.Sources.IsEmpty() && Graph.Modules.IsEmpty() && Graph.Edges.IsEmpty();
	}

	bool IsValidControlName(const FName Name)
	{
		if (Name.IsNone()) { return false; }
		const FString Text = Name.ToString();
		if (Text.IsEmpty() || Text.Len() > 128) { return false; }
		if (Text.Equals(TEXT("None"), ESearchCase::IgnoreCase)) { return false; }
		for (int32 Index = 0; Index < Text.Len(); ++Index)
		{
			const TCHAR Ch = Text[Index];
			if (Ch < TEXT(' ') || Ch == 0x7f || FChar::IsWhitespace(Ch)) { return false; }
		}
		return true;
	}

	bool IsValidInputContractValueType(const ECirrovaInputContractValueType Type)
	{
		return static_cast<uint8>(Type) <= static_cast<uint8>(ECirrovaInputContractValueType::Vector3D);
	}

	void ValidateInputContractEntries(
		const TArray<FCirrovaInputContractEntry>& Entries,
		TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& OutDiagnostics)
	{
		TSet<FName> SeenNames;
		for (int32 Index = 0; Index < Entries.Num(); ++Index)
		{
			const FCirrovaInputContractEntry& Entry = Entries[Index];
			const auto AddError = [&OutDiagnostics, &Entry, Index](const TCHAR* Code, const FString& Message)
			{
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(Code),
					FString::Printf(TEXT("输入契约条目 %d（%s）：%s"), Index, *Entry.Name.ToString(), *Message));
				Diagnostic.ChannelName = Entry.Name;
				Diagnostic.Expected = TEXT("合法、唯一的输入契约条目（名称、类型、范围与默认一致）");
				Diagnostic.Actual = Entry.Name.IsNone() ? FString::Printf(TEXT("条目 %d"), Index) : Entry.Name.ToString();
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			};
			if (!IsValidControlName(Entry.Name))
			{
				AddError(TEXT("InputContract.InvalidEntry"), TEXT("名称无效：不能为空、含空白/控制字符或超过长度上限。"));
				continue;
			}
			if (SeenNames.Contains(Entry.Name))
			{
				AddError(TEXT("InputContract.DuplicateName"), TEXT("名称与其他契约条目重复。"));
				continue;
			}
			SeenNames.Add(Entry.Name);
			if (!IsValidInputContractValueType(Entry.Type))
			{
				AddError(TEXT("InputContract.InvalidEntry"), TEXT("值类型无效。"));
				continue;
			}
			if (!FMath::IsFinite(Entry.MinValue)
				|| !FMath::IsFinite(Entry.MaxValue)
				|| !FMath::IsFinite(Entry.DefaultScalar))
			{
				AddError(TEXT("InputContract.InvalidEntry"), TEXT("范围或默认标量包含非有限值。"));
				continue;
			}
			if (Entry.MinValue > Entry.MaxValue)
			{
				AddError(TEXT("InputContract.InvalidEntry"),
					FString::Printf(TEXT("范围无效：最小值 %g 大于最大值 %g。"), Entry.MinValue, Entry.MaxValue));
				continue;
			}
			const auto CheckScalarInRange = [&AddError, &Entry]() -> bool
			{
				if (Entry.DefaultScalar < Entry.MinValue || Entry.DefaultScalar > Entry.MaxValue)
				{
					AddError(TEXT("InputContract.InvalidEntry"),
						FString::Printf(TEXT("默认标量 %g 超出范围 [%g, %g]。"),
							Entry.DefaultScalar, Entry.MinValue, Entry.MaxValue));
					return false;
				}
				return true;
			};
			switch (Entry.Type)
			{
			case ECirrovaInputContractValueType::Bool:
				break;
			case ECirrovaInputContractValueType::Int:
			case ECirrovaInputContractValueType::Float:
				CheckScalarInRange();
				break;
			case ECirrovaInputContractValueType::Vector2D:
			case ECirrovaInputContractValueType::Vector3D:
				if (!FMath::IsFinite(Entry.DefaultVector.X)
					|| !FMath::IsFinite(Entry.DefaultVector.Y)
					|| !FMath::IsFinite(Entry.DefaultVector.Z))
				{
					AddError(TEXT("InputContract.InvalidEntry"), TEXT("默认向量包含非有限分量。"));
				}
				break;
			default:
				AddError(TEXT("InputContract.InvalidEntry"), TEXT("值类型无效。"));
				break;
			}
		}
	}

	void ValidateInputContractSources(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& OutDiagnostics)
	{
		TMap<FName, const FCirrovaInputContractEntry*> ContractByName;
		for (const FCirrovaInputContractEntry& Entry : Snapshot.InputContract)
		{
			if (!Entry.Name.IsNone()) { ContractByName.Add(Entry.Name, &Entry); }
		}
		for (const FCirrovaGraphSource& Source : Snapshot.ModuleGraph.Sources)
		{
			if (Source.Channel.IsNone()) { continue; }
			if (const FCirrovaInputContractEntry* const* Found = ContractByName.Find(Source.Channel))
			{
				const ECirrovaInputContractValueType Type = (*Found)->Type;
				if (Type == ECirrovaInputContractValueType::Vector2D || Type == ECirrovaInputContractValueType::Vector3D)
				{
					const FString TypeText = Type == ECirrovaInputContractValueType::Vector2D
						? FString(TEXT("Vector2D"))
						: FString(TEXT("Vector3D"));
					CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("InputContract.SourceTypeIncompatible")),
						FString::Printf(
							TEXT("模块图输入源通道 %s 的输入契约类型 %s 为向量，不能作为标量通道源。"),
							*Source.Channel.ToString(),
							*TypeText));
					Diagnostic.NodeId = Source.StableId;
					Diagnostic.ChannelName = Source.Channel;
					Diagnostic.Expected = TEXT("Bool/Int/Float");
					Diagnostic.Actual = TypeText;
					Diagnostic.SuggestedAction = TEXT("将输入契约条目改为标量类型，或移除引用该通道的输入源");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
				}
			}
			else
			{
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("InputContract.SourceUnbound")),
					FString::Printf(TEXT("模块图输入源通道 %s 未在输入契约中声明。"), *Source.Channel.ToString()));
				Diagnostic.NodeId = Source.StableId;
				Diagnostic.ChannelName = Source.Channel;
				Diagnostic.Expected = TEXT("InputContract entry");
				Diagnostic.Actual = Source.Channel.ToString();
				Diagnostic.SuggestedAction = TEXT("在输入契约中添加该条目或修正输入源通道");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}
		}
	}

	bool ResolveModuleDefinitionWithOverrides(
		const TArray<FCirrovaModuleNodeOverride>& ModuleNodeOverrides,
		const FCirrovaGraphModule& Module,
		FCirrovaResolvedModuleDefinition& OutResolved,
		FString* OutError = nullptr)
	{
		const FCirrovaModuleNodeOverride* Override = ModuleNodeOverrides.FindByPredicate(
			[&Module](const FCirrovaModuleNodeOverride& Candidate)
			{
				return Candidate.ModuleStableId == Module.StableId;
			});
		const bool bHasDefinitionRef = Override
			&& (!Override->Definition.AssetPath.IsNull() || !Override->Definition.ClassPath.IsNull());
		return bHasDefinitionRef
			? FCirrovaModuleCatalog::Get().ResolveEffectiveDefinition(
				Override->Definition, Module.TypeId, OutResolved, OutError)
			: FCirrovaModuleCatalog::Get().ResolveByTypeId(Module.TypeId, OutResolved, OutError);
	}

	bool ResolveSnapshotModuleDefinition(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		const FCirrovaGraphModule& Module,
		FCirrovaResolvedModuleDefinition& OutResolved,
		FString& OutError)
	{
		return ResolveModuleDefinitionWithOverrides(
			Snapshot.ModuleNodeOverrides, Module, OutResolved, &OutError);
	}

	FName GetEffectiveModuleRoleName(const FCirrovaGraphModule& Module, const FName SlotName)
	{
		for (const FCirrovaModuleRoleBinding& Binding : Module.RoleBindings)
		{
			if (Binding.SlotName == SlotName && !Binding.RoleName.IsNone())
			{
				return Binding.RoleName;
			}
		}
		return FName(*FString::Printf(TEXT("%s.%lld"), *SlotName.ToString(), Module.StableId));
	}

	void ValidateSnapshotRoles(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& OutDiagnostics)
	{
		TSet<FName> EffectiveRoleNames;
		for (int32 ModuleIndex = 0; ModuleIndex < Snapshot.ModuleGraph.Modules.Num(); ++ModuleIndex)
		{
			const FCirrovaGraphModule& Module = Snapshot.ModuleGraph.Modules[ModuleIndex];
			FCirrovaResolvedModuleDefinition Resolved;
			FString ResolveError;
			if (!ResolveSnapshotModuleDefinition(Snapshot, Module, Resolved, ResolveError))
			{
				continue;
			}
			TSet<FName> SlotNames;
			for (const auto& Slot : Resolved.RoleSlots)
			{
				SlotNames.Add(Slot.SlotName);
			}
			for (const FCirrovaModuleRoleBinding& Binding : Module.RoleBindings)
			{
				if (!SlotNames.Contains(Binding.SlotName))
				{
					CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Role.SlotUnknown")),
						FString::Printf(
							TEXT("模块 %lld 的角色绑定槽 %s 不在定义角色槽中。"),
							Module.StableId,
							*Binding.SlotName.ToString()));
					Diagnostic.NodeId = Module.StableId;
					Diagnostic.RoleName = Binding.RoleName;
					Diagnostic.Expected = TEXT("模块定义声明的角色槽");
					Diagnostic.Actual = Binding.SlotName.ToString();
					Diagnostic.SuggestedAction = TEXT("修正角色槽名或移除该绑定");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
				}
				if (!Binding.RoleName.IsNone() && !IsValidControlName(Binding.RoleName))
				{
					CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Role.NameInvalid")),
						FString::Printf(
							TEXT("模块 %lld 的角色绑定名称 %s 无效。"),
							Module.StableId,
							*Binding.RoleName.ToString()));
					Diagnostic.NodeId = Module.StableId;
					Diagnostic.RoleName = Binding.RoleName;
					Diagnostic.Expected = TEXT("非空、无空白且唯一的角色名");
					Diagnostic.Actual = Binding.RoleName.ToString();
					Diagnostic.SuggestedAction = TEXT("修正角色名或留空使用默认角色名");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
				}
			}
			if (!Module.bEnabled) { continue; }
			for (const auto& Slot : Resolved.RoleSlots)
			{
				if (Slot.SlotName.IsNone()) { continue; }
				const FName RoleName = GetEffectiveModuleRoleName(Module, Slot.SlotName);
				if (!IsValidControlName(RoleName))
				{
					CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Role.NameInvalid")),
						FString::Printf(
							TEXT("模块 %lld 的槽 %s 派生角色名 %s 无效。"),
							Module.StableId,
							*Slot.SlotName.ToString(),
							*RoleName.ToString()));
					Diagnostic.NodeId = Module.StableId;
					Diagnostic.RoleName = RoleName;
					Diagnostic.Expected = TEXT("非空、无空白且唯一的角色名");
					Diagnostic.Actual = RoleName.ToString();
					Diagnostic.SuggestedAction = TEXT("修正角色槽名或角色名");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
					continue;
				}
				if (EffectiveRoleNames.Contains(RoleName))
				{
					CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Role.Duplicate")),
						FString::Printf(
							TEXT("模块 %lld 派生的角色名 %s 与其他模块槽位重复。"),
							Module.StableId,
							*RoleName.ToString()));
					Diagnostic.NodeId = Module.StableId;
					Diagnostic.RoleName = RoleName;
					Diagnostic.Expected = TEXT("唯一的有效角色名");
					Diagnostic.Actual = RoleName.ToString();
					Diagnostic.SuggestedAction = TEXT("为其中一个模块槽位设置不同的角色名");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
					continue;
				}
				EffectiveRoleNames.Add(RoleName);
			}
		}
	}

	bool IsSnapshotCoveredDefinitionDiagnosticCode(const FName Code)
	{
		return Code == FName(TEXT("Definition.ModuleGraphInvalid"))
			|| Code == FName(TEXT("Definition.InputContractInvalid"))
			|| Code == FName(TEXT("Definition.InputContractDuplicate"))
			|| Code == FName(TEXT("Definition.InputSourceUnknown"))
			|| Code == FName(TEXT("Definition.InputSourceTypeIncompatible"))
			|| Code == FName(TEXT("Definition.RoleDuplicate"));
	}

	void ValidateModuleNodeOverrides(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& OutDiagnostics)
	{
		if (Snapshot.ModuleNodeOverrides.IsEmpty()) { return; }
		TSet<int64> SeenModuleIds;
		for (int32 Index = 0; Index < Snapshot.ModuleNodeOverrides.Num(); ++Index)
		{
			const FCirrovaModuleNodeOverride& Override = Snapshot.ModuleNodeOverrides[Index];
			const int64 ModuleId = Override.ModuleStableId;
			if (ModuleId <= 0)
			{
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Module.OverrideOrphan")),
					FString::Printf(TEXT("模块节点覆盖 %d 的 ModuleStableId=%lld 无效（必须为正数）。"), Index, ModuleId));
				Diagnostic.NodeId = ModuleId;
				Diagnostic.Expected = TEXT("存在的模块节点 StableId（> 0）");
				Diagnostic.Actual = FString::Printf(TEXT("%lld"), ModuleId);
				Diagnostic.SuggestedAction = TEXT("修正或移除该覆盖条目");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
				continue;
			}
			if (SeenModuleIds.Contains(ModuleId))
			{
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Module.OverrideDuplicate")),
					FString::Printf(TEXT("模块节点 %lld 存在重复的节点覆盖条目。"), ModuleId));
				Diagnostic.NodeId = ModuleId;
				Diagnostic.Expected = TEXT("每个模块节点最多一个覆盖条目");
				Diagnostic.Actual = FString::Printf(TEXT("重复 %lld"), ModuleId);
				Diagnostic.SuggestedAction = TEXT("合并或移除非法的重复覆盖条目");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
				continue;
			}
			SeenModuleIds.Add(ModuleId);
			const FCirrovaGraphModule* Module = Snapshot.ModuleGraph.Modules.FindByPredicate(
				[ModuleId](const FCirrovaGraphModule& Candidate) { return Candidate.StableId == ModuleId; });
			if (!Module)
			{
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Module.OverrideOrphan")),
					FString::Printf(TEXT("模块节点覆盖引用的模块 %lld 不存在。"), ModuleId));
				Diagnostic.NodeId = ModuleId;
				Diagnostic.Expected = TEXT("模块图中的模块节点 StableId");
				Diagnostic.Actual = FString::Printf(TEXT("%lld"), ModuleId);
				Diagnostic.SuggestedAction = TEXT("移除孤儿覆盖条目或恢复对应模块节点");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
				continue;
			}
			const bool bHasDefinitionRef = !Override.Definition.AssetPath.IsNull() || !Override.Definition.ClassPath.IsNull();
			FCirrovaResolvedModuleDefinition Resolved;
			FString ResolveError;
			const bool bResolved = bHasDefinitionRef
				? FCirrovaModuleCatalog::Get().ResolveEffectiveDefinition(Override.Definition, Module->TypeId, Resolved, &ResolveError)
				: FCirrovaModuleCatalog::Get().ResolveByTypeId(Module->TypeId, Resolved, &ResolveError);
			if (!bResolved)
			{
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Module.DefinitionMissing")),
					FString::Printf(TEXT("模块 %lld 的定义覆盖无法解析：%s"), ModuleId,
						ResolveError.IsEmpty() ? TEXT("定义缺失") : *ResolveError));
				Diagnostic.NodeId = ModuleId;
				Diagnostic.Expected = TEXT("可解析的模块定义引用或目录定义");
				Diagnostic.Actual = ResolveError;
				Diagnostic.SuggestedAction = TEXT("检查定义资产/类路径，或清除无效的覆盖引用");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
				continue;
			}
			if (Resolved.TypeId != Module->TypeId)
			{
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Module.DefinitionTypeMismatch")),
					FString::Printf(TEXT("模块 %lld 的类型 %s 与覆盖定义类型 %s 不一致。"),
						ModuleId, *Module->TypeId.ToString(), *Resolved.TypeId.ToString()));
				Diagnostic.NodeId = ModuleId;
				Diagnostic.Expected = Module->TypeId.ToString();
				Diagnostic.Actual = Resolved.TypeId.ToString();
				Diagnostic.SuggestedAction = TEXT("选择与模块节点 TypeId 一致的定义，或修改模块节点类型");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}
			FString ParameterError;
			if (!CirrovaModuleDefinitionValidation::ValidateParameterOverrides(Resolved.Parameters, Module->Parameters, ParameterError))
			{
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Module.ParameterInvalid")),
					FString::Printf(TEXT("模块 %lld 的参数不符合覆盖定义 schema：%s"), ModuleId, *ParameterError));
				Diagnostic.NodeId = ModuleId;
				Diagnostic.Expected = TEXT("符合定义参数 schema 的类型化值");
				Diagnostic.Actual = ParameterError;
				Diagnostic.SuggestedAction = TEXT("修正参数或重置为定义默认值");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}
		}
	}

	void ValidateSnapshotExtensions(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& OutDiagnostics)
	{
		ValidateModuleNodeOverrides(Snapshot, OutDiagnostics);
		ValidateInputContractEntries(Snapshot.InputContract, OutDiagnostics);
		ValidateInputContractSources(Snapshot, OutDiagnostics);
		ValidateSnapshotRoles(Snapshot, OutDiagnostics);
	}

	int32 FindModuleIndex(const FCirrovaModuleGraphDocument& Document, const int64 ModuleId)
	{
		return Document.Modules.IndexOfByPredicate([ModuleId](const FCirrovaGraphModule& Module)
		{
			return Module.StableId == ModuleId;
		});
	}

	void RemoveEmptyModuleNodeOverride(TArray<FCirrovaModuleNodeOverride>& Overrides, const int32 Index)
	{
		if (!Overrides.IsValidIndex(Index)) { return; }
		const FCirrovaModuleNodeOverride& Entry = Overrides[Index];
		const bool bHasDefinitionRef = !Entry.Definition.AssetPath.IsNull() || !Entry.Definition.ClassPath.IsNull();
		if (!bHasDefinitionRef && Entry.BehaviorOverrides.IsEmpty() && Entry.PresentationOverrides.IsEmpty())
		{
			Overrides.RemoveAt(Index);
		}
	}

	int32 RenameChannelReferences(
		CirrovaAuthoring::FCirrovaAuthoringSnapshot& Candidate,
		const FName OldChannel,
		const FName NewChannel)
	{
		int32 RenamedCount = 0;
		for (FCirrovaGraphSource& Source : Candidate.ModuleGraph.Sources)
		{
			if (Source.Channel == OldChannel) { Source.Channel = NewChannel; ++RenamedCount; }
		}
		for (FCirrovaInputContractEntry& Entry : Candidate.InputContract)
		{
			if (Entry.Name == OldChannel) { Entry.Name = NewChannel; ++RenamedCount; }
		}
		return RenamedCount;
	}

	bool IsFiniteAuthoringTransform(const FTransform& Transform)
	{
		const FVector Translation = Transform.GetTranslation();
		const FQuat Rotation = Transform.GetRotation();
		const FVector Scale = Transform.GetScale3D();
		return FMath::IsFinite(Translation.X) && FMath::IsFinite(Translation.Y) && FMath::IsFinite(Translation.Z)
			&& FMath::IsFinite(Rotation.X) && FMath::IsFinite(Rotation.Y)
			&& FMath::IsFinite(Rotation.Z) && FMath::IsFinite(Rotation.W)
			&& FMath::IsFinite(Scale.X) && FMath::IsFinite(Scale.Y) && FMath::IsFinite(Scale.Z);
	}

}

namespace CirrovaAuthoring
{
	FCirrovaAuthoringDiagnostic Diagnostics::MakeError(const FName Code, const FString& Message)
	{
		return MakeDiagnostic(ECirrovaDefinitionDiagnosticSeverity::Error, Code, Message);
	}

	FCirrovaAuthoringDiagnostic Diagnostics::MakeWarning(const FName Code, const FString& Message)
	{
		return MakeDiagnostic(ECirrovaDefinitionDiagnosticSeverity::Warning, Code, Message);
	}

	FCirrovaAuthoringDiagnostic Diagnostics::MakeInfo(const FName Code, const FString& Message)
	{
		return MakeDiagnostic(ECirrovaDefinitionDiagnosticSeverity::Info, Code, Message);
	}

	void Diagnostics::AppendConverted(
		TArray<FCirrovaAuthoringDiagnostic>& Out,
		const TArray<FCirrovaDefinitionDiagnostic>& In
	)
	{
		for (const FCirrovaDefinitionDiagnostic& Source : In)
		{
			FCirrovaAuthoringDiagnostic Diagnostic;
			Diagnostic.Severity = Source.Severity;
			Diagnostic.Code = Source.Code;
			Diagnostic.Message = Source.Message;
			Diagnostic.Expected = Source.Expected;
			Diagnostic.Actual = Source.Actual;
			Diagnostic.SuggestedAction = Source.SuggestedAction;
			Diagnostic.AssetPath = Source.AssetPath;
			Diagnostic.RoleName = Source.RoleName;
			Out.Add(MoveTemp(Diagnostic));
		}
	}

	bool Diagnostics::HasError(const TArray<FCirrovaAuthoringDiagnostic>& Diagnostics)
	{
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { return true; }
		}
		return false;
	}

	FString Diagnostics::JoinText(const TArray<FCirrovaAuthoringDiagnostic>& Diagnostics, const TCHAR* Separator)
	{
		TArray<FString> Lines;
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : Diagnostics)
		{
			Lines.Add(Diagnostic.ToText());
		}
		return FString::Join(Lines, Separator);
	}

	FString FCirrovaAuthoringDiagnostic::ToText() const
	{
		FString Location;
		if (NodeId > 0) { Location += FString::Printf(TEXT(" 节点=%lld"), NodeId); }
		if (EdgeId > 0) { Location += FString::Printf(TEXT(" 边=%lld"), EdgeId); }
		if (!PortName.IsNone()) { Location += FString::Printf(TEXT(" 端口=%s"), *PortName.ToString()); }
		if (!RoleName.IsNone()) { Location += FString::Printf(TEXT(" 角色=%s"), *RoleName.ToString()); }
		if (!ChannelName.IsNone()) { Location += FString::Printf(TEXT(" 通道=%s"), *ChannelName.ToString()); }
		if (!AssetPath.IsEmpty()) { Location += FString::Printf(TEXT(" 资产=%s"), *AssetPath); }
		FString Text = FString::Printf(TEXT("[%s] %s%s: %s"),
			*SeverityText(Severity), *Code.ToString(), *Location, *Message);
		if (!Expected.IsEmpty() || !Actual.IsEmpty())
		{
			Text += FString::Printf(TEXT("（预期：%s；实际：%s）"), *Expected, *Actual);
		}
		if (!SuggestedAction.IsEmpty())
		{
			Text += FString::Printf(TEXT(" 建议：%s"), *SuggestedAction);
		}
		return Text;
	}

	FString DescribeExecutionClass(const CirrovaContainer::EExecutionClass Class)
	{
		switch (Class)
		{
		case CirrovaContainer::EExecutionClass::Signal: return TEXT("Signal（信号）");
		case CirrovaContainer::EExecutionClass::Drivetrain1D: return TEXT("Drivetrain1D（一维传动/轴）");
		case CirrovaContainer::EExecutionClass::SpatialJoint: return TEXT("SpatialJoint（空间关节）");
		case CirrovaContainer::EExecutionClass::Effector: return TEXT("Effector（效应器）");
		case CirrovaContainer::EExecutionClass::Constraint: return TEXT("Constraint（约束）");
		case CirrovaContainer::EExecutionClass::Substance: return TEXT("Substance（物质）");
		case CirrovaContainer::EExecutionClass::Presentation: return TEXT("Presentation（表现）");
		case CirrovaContainer::EExecutionClass::Composite: return TEXT("Composite（复合）");
		default: return TEXT("Unknown");
		}
	}

	FString DescribeDomain(const CirrovaContainer::EDomain Domain)
	{
		switch (Domain)
		{
		case CirrovaContainer::EDomain::Rotational1D: return TEXT("Rotational1D（一维旋转轴）");
		case CirrovaContainer::EDomain::Spatial6DoF: return TEXT("Spatial6DoF（空间六自由度变换）");
		case CirrovaContainer::EDomain::SignalScalar: return TEXT("SignalScalar（标量信号）");
		default: return TEXT("未知类型域");
		}
	}

	FString DescribeDirection(const CirrovaContainer::EDirection Direction)
	{
		switch (Direction)
		{
		case CirrovaContainer::EDirection::Input: return TEXT("输入 (Input)");
		case CirrovaContainer::EDirection::Output: return TEXT("输出 (Output)");
		case CirrovaContainer::EDirection::Bidirectional: return TEXT("双向 (Bidirectional)");
		default: return TEXT("未知方向");
		}
	}

	FString DescribeOutputUnit(const ECirrovaOutputUnit Unit)
	{
		switch (Unit)
		{
		case ECirrovaOutputUnit::Radians: return TEXT("rad（弧度）");
		case ECirrovaOutputUnit::RadiansPerSecond: return TEXT("rad/s（弧度/秒）");
		case ECirrovaOutputUnit::Degrees: return TEXT("deg（度）");
		case ECirrovaOutputUnit::DegreesPerSecond: return TEXT("deg/s（度/秒）");
		case ECirrovaOutputUnit::Meters: return TEXT("m（米）");
		case ECirrovaOutputUnit::MetersPerSecond: return TEXT("m/s（米/秒）");
		case ECirrovaOutputUnit::Newtons: return TEXT("N（牛顿）");
		case ECirrovaOutputUnit::NewtonMeters: return TEXT("N·m（牛·米）");
		case ECirrovaOutputUnit::Bool: return TEXT("布尔");
		case ECirrovaOutputUnit::Pascals: return TEXT("Pa（帕斯卡）");
		case ECirrovaOutputUnit::CubicMeters: return TEXT("m³（立方米）");
		case ECirrovaOutputUnit::Liters: return TEXT("L（升）");
		case ECirrovaOutputUnit::CubicMetersPerSecond: return TEXT("m³/s（立方米/秒）");
		case ECirrovaOutputUnit::LitersPerSecond: return TEXT("L/s（升/秒）");
		case ECirrovaOutputUnit::Watts: return TEXT("W（瓦特）");
		default: return TEXT("无单位");
		}
	}

	FString DescribeSamplePhase(const ECirrovaSamplePhase Phase)
	{
		switch (Phase)
		{
		case ECirrovaSamplePhase::PreSolveInput: return TEXT("PreSolveInput（步前输入/命令）");
		case ECirrovaSamplePhase::PostSolveResult: return TEXT("PostSolveResult（步后结果）");
		case ECirrovaSamplePhase::PresentationInterpolated: return TEXT("PresentationInterpolated（表现插值）");
		default: return TEXT("未知阶段");
		}
	}

	FString DescribeHostCapabilities(const uint64 Capabilities)
	{
		struct FCapabilityName { uint64 Bit; const TCHAR* Name; };
		static const FCapabilityName Names[] = {
			{ CirrovaHostCapability::EffectorForce, TEXT("EffectorForce（效应器作用力）") },
			{ CirrovaHostCapability::EffectorImpulse, TEXT("EffectorImpulse（效应器冲量）") },
			{ CirrovaHostCapability::NativeSuspension, TEXT("NativeSuspension（原生悬挂）") },
			{ CirrovaHostCapability::TireConstraint, TEXT("TireConstraint（轮胎约束）") },
			{ CirrovaHostCapability::NativeConstraint, TEXT("NativeConstraint（原生约束）") },
			{ CirrovaHostCapability::ContactQuery, TEXT("ContactQuery（接触查询）") },
			{ CirrovaHostCapability::Drivetrain1D, TEXT("Drivetrain1D（一维传动/轴负载）") },
		};
		TArray<FString> Parts;
		for (const FCapabilityName& Entry : Names)
		{
			if ((Capabilities & Entry.Bit) != 0) { Parts.Add(Entry.Name); }
		}
		return Parts.IsEmpty() ? TEXT("无宿主能力") : FString::Join(Parts, TEXT("; "));
	}

	FString DescribeGameplayCapabilities(const uint32 Capabilities)
	{
		struct FCapabilityName { uint32 Bit; const TCHAR* Name; };
		static const FCapabilityName Names[] = {
			{ CirrovaGameplayCapability::Observation, TEXT("Observation（只读观察）") },
			{ CirrovaGameplayCapability::ContinuousControl, TEXT("ContinuousControl（持续控制）") },
			{ CirrovaGameplayCapability::DiscreteAction, TEXT("DiscreteAction（离散动作）") },
			{ CirrovaGameplayCapability::ProjectCall, TEXT("ProjectCall（项目接口调用）") },
			{ CirrovaGameplayCapability::RadialDamage, TEXT("RadialDamage（径向伤害）") },
			{ CirrovaGameplayCapability::RadialImpulse, TEXT("RadialImpulse（径向冲量）") },
			{ CirrovaGameplayCapability::PredictionCompatible, TEXT("PredictionCompatible（预测兼容通道）") },
		};
		TArray<FString> Parts;
		for (const FCapabilityName& Entry : Names)
		{
			if ((Capabilities & Entry.Bit) != 0) { Parts.Add(Entry.Name); }
		}
		return Parts.IsEmpty() ? TEXT("无玩法能力") : FString::Join(Parts, TEXT("; "));
	}

	FString FCirrovaPortTypeInfo::Describe() const
	{
		return FString::Printf(
			TEXT("端口 %s | 方向：%s | 类型域：%s | 容量：%d | 单位：%s | 必需：%s | 禁止：%s | %s"),
			*Name.ToString(),
			*DirectionText,
			*DomainText,
			MaxConnections,
			*UnitText,
			bRequiredByMode ? TEXT("是（模式要求）") : TEXT("否（可选）"),
			bForbiddenByMode ? TEXT("是（模式禁止）") : TEXT("否"),
			*Semantics
		);
	}

	FString FCirrovaModeTypeInfo::Describe() const
	{
		TArray<FString> Required; for (const FName Name : RequiredPorts) { Required.Add(Name.ToString()); }
		TArray<FString> Forbidden; for (const FName Name : ForbiddenPorts) { Forbidden.Add(Name.ToString()); }
		return FString::Printf(
			TEXT("模式 %u（优先级 %d）| 类别掩码：0x%X | 需要宿主能力：%s | 必需端口：[%s] | 禁止端口：[%s]"),
			ModeId, Priority, ClassMask, *DescribeHostCapabilities(RequiredCapabilities),
			*FString::Join(Required, TEXT(", ")), *FString::Join(Forbidden, TEXT(", "))
		);
	}

	namespace
	{
		FString DescribeParameterValueType(const ECirrovaParameterValueType Type)
		{
			switch (Type)
			{
			case ECirrovaParameterValueType::Bool: return TEXT("Bool");
			case ECirrovaParameterValueType::Int32: return TEXT("Int32");
			case ECirrovaParameterValueType::Float: return TEXT("Float");
			case ECirrovaParameterValueType::Enum: return TEXT("Enum");
			case ECirrovaParameterValueType::Vector: return TEXT("Vector");
			case ECirrovaParameterValueType::Curve: return TEXT("Curve");
			default: return TEXT("Unknown");
			}
		}

		FString DescribeParameterDefault(const FCirrovaParameterTypeInfo& Parameter)
		{
			switch (Parameter.ValueType)
			{
			case ECirrovaParameterValueType::Bool:
				return Parameter.DefaultTypedValue.BoolValue ? TEXT("true") : TEXT("false");
			case ECirrovaParameterValueType::Int32:
				return FString::FromInt(Parameter.DefaultTypedValue.IntValue);
			case ECirrovaParameterValueType::Float:
				return FString::Printf(TEXT("%g"), Parameter.DefaultValue);
			case ECirrovaParameterValueType::Enum:
				return Parameter.DefaultTypedValue.EnumValue.ToString();
			case ECirrovaParameterValueType::Vector:
				return FString::Printf(TEXT("(%g, %g, %g)"),
					Parameter.DefaultTypedValue.VectorValue.X,
					Parameter.DefaultTypedValue.VectorValue.Y,
					Parameter.DefaultTypedValue.VectorValue.Z);
			case ECirrovaParameterValueType::Curve:
				return FString::Printf(TEXT("曲线（%d 点）"), Parameter.DefaultTypedValue.CurvePoints.Num());
			default:
				return FString();
			}
		}

		void FillPortAndModeTypeInfo(
			FCirrovaModuleTypeInfo& Info,
			const TArray<FCirrovaPortSchema>& Ports,
			const TArray<FCirrovaModeSchema>& Modes)
		{
			for (int32 PortIndex = 0; PortIndex < Ports.Num(); ++PortIndex)
			{
				const FCirrovaPortSchema& Port = Ports[PortIndex];
				FCirrovaPortTypeInfo PortInfo;
				PortInfo.Name = Port.Name;
				PortInfo.Domain = Port.Domain;
				PortInfo.Direction = Port.Direction;
				PortInfo.MaxConnections = Port.MaxConnections;
				PortInfo.DirectionText = DescribeDirection(Port.Direction);
				PortInfo.DomainText = DescribeDomain(Port.Domain);
				if (Port.Domain == CirrovaContainer::EDomain::SignalScalar)
				{
					PortInfo.UnitText = TEXT("标量 [0,1]（无单位）");
					PortInfo.Semantics = TEXT("控制/触发信号输入或输出，按标量域连接");
				}
				else if (Port.Domain == CirrovaContainer::EDomain::Rotational1D)
				{
					PortInfo.UnitText = TEXT("角速度 rad/s / 扭矩 N·m / 转角 rad（轴连接）");
					PortInfo.Semantics = TEXT("一维旋转轴端口；动力源或传动模块可作为轴源，模块接收轴负载/转速");
				}
				else
				{
					PortInfo.UnitText = DescribeDomain(Port.Domain);
					PortInfo.Semantics = TEXT("按类型域连接");
				}
				for (const FCirrovaModeSchema& Mode : Modes)
				{
					if (Mode.RequiredPorts.Contains(PortIndex)) { PortInfo.bRequiredByMode = true; }
					if (Mode.ForbiddenPorts.Contains(PortIndex)) { PortInfo.bForbiddenByMode = true; }
				}
				Info.Ports.Add(MoveTemp(PortInfo));
			}
			for (const FCirrovaModeSchema& Mode : Modes)
			{
				FCirrovaModeTypeInfo ModeInfo;
				ModeInfo.ModeId = Mode.ModeId;
				ModeInfo.Priority = Mode.Priority;
				ModeInfo.ClassMask = Mode.ClassMask;
				ModeInfo.RequiredCapabilities = Mode.RequiredCapabilities;
				for (const int32 PortIndex : Mode.RequiredPorts)
				{
					if (Ports.IsValidIndex(PortIndex)) { ModeInfo.RequiredPorts.Add(Ports[PortIndex].Name); }
				}
				for (const int32 PortIndex : Mode.ForbiddenPorts)
				{
					if (Ports.IsValidIndex(PortIndex)) { ModeInfo.ForbiddenPorts.Add(Ports[PortIndex].Name); }
				}
				Info.Modes.Add(MoveTemp(ModeInfo));
			}
		}

		void FillOutputTypeInfo(FCirrovaModuleTypeInfo& Info, const TArray<FCirrovaModuleOutputSchema>& Outputs)
		{
			for (const FCirrovaModuleOutputSchema& Output : Outputs)
			{
				FCirrovaOutputTypeInfo OutputInfo;
				OutputInfo.Key = Output.Key;
				OutputInfo.Phase = Output.Phase;
				OutputInfo.Unit = Output.Unit;
				OutputInfo.bContinuous = Output.bContinuous;
				OutputInfo.bRequiresConnection = Output.bRequiresConnection;
				OutputInfo.Semantics = Output.Semantics;
				Info.Outputs.Add(MoveTemp(OutputInfo));
			}
		}
	}

	FString FCirrovaParameterTypeInfo::RangeText() const
	{
		switch (ValueType)
		{
		case ECirrovaParameterValueType::Bool:
			return TEXT("[false, true]");
		case ECirrovaParameterValueType::Int32:
			return FString::Printf(TEXT("%s%d, %d%s"), bExclusiveMin ? TEXT("(") : TEXT("["),
				MinTypedValue.IntValue, MaxTypedValue.IntValue, bExclusiveMax ? TEXT(")") : TEXT("]"));
		case ECirrovaParameterValueType::Enum:
		{
			TArray<FString> Options;
			for (const FName Option : EnumOptions) { Options.Add(Option.ToString()); }
			return FString::Printf(TEXT("枚举{%s}"), *FString::Join(Options, TEXT(", ")));
		}
		case ECirrovaParameterValueType::Vector:
			return TEXT("向量");
		case ECirrovaParameterValueType::Curve:
			return TEXT("曲线");
		case ECirrovaParameterValueType::Float:
		default:
			return FString::Printf(TEXT("%s%g, %g%s"), bExclusiveMin ? TEXT("(") : TEXT("["),
				MinValue, MaxValue, bExclusiveMax ? TEXT(")") : TEXT("]"));
		}
	}

	FString FCirrovaParameterTypeInfo::Describe() const
	{
		FString Text;
		if (ValueType == ECirrovaParameterValueType::Float)
		{
			Text = FString::Printf(TEXT("参数 %s | 默认=%g | 范围=%s | 单位=%s | %s"),
				*Name.ToString(), DefaultValue, *RangeText(), *Unit, *Description);
		}
		else
		{
			Text = FString::Printf(TEXT("参数 %s | 类型=%s | 默认=%s | 范围=%s | 单位=%s | %s"),
				*Name.ToString(), *DescribeParameterValueType(ValueType), *DescribeParameterDefault(*this),
				*RangeText(), *Unit, *Description);
		}
		if (!DisplayName.IsEmpty()) { Text = FString::Printf(TEXT("显示名：%s | "), *DisplayName.ToString()) + Text; }
		if (!Category.IsEmpty()) { Text += FString::Printf(TEXT(" | 分类：%s"), *Category); }
		if (bReadOnly) { Text += TEXT(" | 只读"); }
		return Text;
	}

	FString FCirrovaOutputTypeInfo::Describe() const
	{
		return FString::Printf(TEXT("输出 %s | 阶段：%s | 单位：%s | 连续=%s | 需连接=%s | %s"),
			*Key.ToString(), *DescribeSamplePhase(Phase), *DescribeOutputUnit(Unit),
			bContinuous ? TEXT("是") : TEXT("否"), bRequiresConnection ? TEXT("是") : TEXT("否"), *Semantics);
	}

	FString FCirrovaModuleTypeInfo::Describe() const
	{
		FString Text = FString::Printf(TEXT("模块类型 %s（GraphTypeId=%llu，执行类别：%s）\n"),
			*TypeId.ToString(), GraphTypeId, *ExecutionClassText);
		TArray<FString> Meta;
		if (!DisplayName.IsEmpty()) { Meta.Add(FString::Printf(TEXT("显示名：%s"), *DisplayName.ToString())); }
		if (!Category.IsNone()) { Meta.Add(FString::Printf(TEXT("类别：%s"), *Category.ToString())); }
		if (bIsBuiltIn) { Meta.Add(TEXT("内置")); }
		if (bHasPhysicsExecutor) { Meta.Add(TEXT("物理执行器")); }
		if (!Meta.IsEmpty()) { Text += TEXT("  ") + FString::Join(Meta, TEXT(" | ")) + TEXT("\n"); }
		if (!Description.IsEmpty()) { Text += FString::Printf(TEXT("  描述：%s\n"), *Description.ToString()); }
		for (const FCirrovaPortTypeInfo& Port : Ports) { Text += TEXT("  ") + Port.Describe() + TEXT("\n"); }
		for (const FCirrovaModeTypeInfo& Mode : Modes) { Text += TEXT("  ") + Mode.Describe() + TEXT("\n"); }
		for (const FCirrovaParameterTypeInfo& Parameter : Parameters) { Text += TEXT("  ") + Parameter.Describe() + TEXT("\n"); }
		for (const FCirrovaOutputTypeInfo& Output : Outputs) { Text += TEXT("  ") + Output.Describe() + TEXT("\n"); }
		for (const FCirrovaRoleSlotTypeInfo& RoleSlot : RoleSlots) { Text += TEXT("  ") + RoleSlot.Describe() + TEXT("\n"); }
		return Text;
	}

	FString FCirrovaRoleSlotTypeInfo::Describe() const
	{
		return FString::Printf(TEXT("角色槽 %s | 类型：%s"),
			*SlotName.ToString(),
			*RoleTypeText);
	}

	FCirrovaModuleTypeInfo BuildModuleTypeInfo(const FCirrovaModuleTypeDescriptor& Descriptor)
	{
		FCirrovaModuleTypeInfo Info;
		Info.TypeId = Descriptor.TypeId;
		Info.GraphTypeId = Descriptor.GraphTypeId;
		Info.ExecutionClass = Descriptor.ExecutionClass;
		Info.ExecutionClassText = DescribeExecutionClass(Descriptor.ExecutionClass);
		FillPortAndModeTypeInfo(Info, Descriptor.Ports, Descriptor.Modes);
		for (const FCirrovaParameterSchema& Parameter : Descriptor.Parameters)
		{
			FCirrovaParameterTypeInfo ParamInfo;
			ParamInfo.Name = Parameter.Name;
			ParamInfo.DefaultValue = Parameter.DefaultValue;
			ParamInfo.MinValue = Parameter.MinValue;
			ParamInfo.MaxValue = Parameter.MaxValue;
			ParamInfo.bExclusiveMin = Parameter.bExclusiveMin;
			ParamInfo.bExclusiveMax = Parameter.bExclusiveMax;
			ParamInfo.Unit = Parameter.Unit;
			ParamInfo.Description = Parameter.Description;
			ParamInfo.ValueType = ECirrovaParameterValueType::Float;
			ParamInfo.DefaultTypedValue = FCirrovaParameterValue::MakeFloat(Parameter.DefaultValue);
			ParamInfo.MinTypedValue = FCirrovaParameterValue::MakeFloat(Parameter.MinValue);
			ParamInfo.MaxTypedValue = FCirrovaParameterValue::MakeFloat(Parameter.MaxValue);
			Info.Parameters.Add(MoveTemp(ParamInfo));
		}
		FillOutputTypeInfo(Info, Descriptor.Outputs);
		return Info;
	}

	FCirrovaModuleTypeInfo BuildModuleTypeInfo(const FCirrovaResolvedModuleDefinition& Resolved)
	{
		FCirrovaModuleTypeInfo Info;
		Info.TypeId = Resolved.TypeId;
		Info.GraphTypeId = Resolved.GraphTypeId;
		Info.ExecutionClass = Resolved.ExecutionClass;
		Info.ExecutionClassText = DescribeExecutionClass(Resolved.ExecutionClass);
		Info.DisplayName = Resolved.DisplayName;
		Info.Description = Resolved.Description;
		if (const UEnum* CategoryEnum = StaticEnum<ECirrovaModuleCategory>())
		{
			Info.Category = FName(*CategoryEnum->GetDisplayNameTextByValue(static_cast<int64>(Resolved.Category)).ToString());
		}
		Info.SourcePath = Resolved.SourcePath;
		Info.ContentSignature = Resolved.ContentSignature;
		Info.ExecutorId = Resolved.ExecutorId;
		Info.bHasPhysicsExecutor = Resolved.bHasPhysicsExecutor;
		Info.bIsBuiltIn = Resolved.bIsBuiltIn;
		FillPortAndModeTypeInfo(Info, Resolved.Ports, Resolved.Modes);
		for (const FCirrovaDefinitionParameterSchema& Parameter : Resolved.Parameters)
		{
			FCirrovaParameterTypeInfo ParamInfo;
			ParamInfo.Name = Parameter.Name;
			ParamInfo.DefaultValue = Parameter.DefaultValue.GetNumeric(0.0f);
			ParamInfo.MinValue = Parameter.MinValue.GetNumeric(0.0f);
			ParamInfo.MaxValue = Parameter.MaxValue.GetNumeric(0.0f);
			ParamInfo.bExclusiveMin = Parameter.bExclusiveMin;
			ParamInfo.bExclusiveMax = Parameter.bExclusiveMax;
			ParamInfo.Unit = Parameter.Unit;
			ParamInfo.Description = Parameter.Description.ToString();
			ParamInfo.ValueType = Parameter.Type;
			ParamInfo.DefaultTypedValue = Parameter.DefaultValue;
			ParamInfo.MinTypedValue = Parameter.MinValue;
			ParamInfo.MaxTypedValue = Parameter.MaxValue;
			ParamInfo.EnumOptions = Parameter.EnumOptions;
			ParamInfo.bReadOnly = Parameter.bReadOnly;
			ParamInfo.DisplayName = Parameter.DisplayName;
			ParamInfo.Category = Parameter.Category;
			Info.Parameters.Add(MoveTemp(ParamInfo));
		}
		FillOutputTypeInfo(Info, Resolved.Outputs);
		for (const auto& Slot : Resolved.RoleSlots)
		{
			FCirrovaRoleSlotTypeInfo& SlotInfo = Info.RoleSlots.AddDefaulted_GetRef();
			SlotInfo.SlotName = Slot.SlotName;
			SlotInfo.RoleType = Slot.RoleType;
			SlotInfo.RoleTypeText = CirrovaRoleContract::GetRoleTypeName(Slot.RoleType).ToString();
		}
		return Info;
	}

	FCirrovaModuleTypeInfo BuildModuleTypeInfo(const FName TypeId)
	{
		FCirrovaResolvedModuleDefinition Resolved;
		if (!FCirrovaModuleCatalog::Get().ResolveByTypeId(TypeId, Resolved))
		{
			FCirrovaModuleTypeInfo Info;
			Info.TypeId = TypeId;
			Info.ExecutionClassText = TEXT("未注册");
			return Info;
		}
		return BuildModuleTypeInfo(Resolved);
	}

	TArray<FCirrovaModuleTypeInfo> GetModuleLibrary()
	{
		TArray<FCirrovaResolvedModuleDefinition> Definitions;
		FCirrovaModuleCatalog::Get().GetEffectiveLibrary(Definitions);
		TArray<FCirrovaModuleTypeInfo> Library;
		Library.Reserve(Definitions.Num());
		for (const FCirrovaResolvedModuleDefinition& Resolved : Definitions)
		{
			Library.Add(BuildModuleTypeInfo(Resolved));
		}
		Library.Sort([](const FCirrovaModuleTypeInfo& A, const FCirrovaModuleTypeInfo& B)
		{
			return A.TypeId.ToString() < B.TypeId.ToString();
		});
		return Library;
	}

	const FCirrovaTypeCatalogEntry* FCirrovaTypeCatalog::FindEntry(const FName Category, const FName Key) const
	{
		for (const FCirrovaTypeCatalogEntry& Entry : Entries)
		{
			if (Entry.Category == Category && Entry.Key == Key) { return &Entry; }
		}
		return nullptr;
	}

	FString FCirrovaTypeCatalog::Describe() const
	{
		FString Text = FString::Printf(TEXT("类型目录：%d 个模块类型，%d 个条目\n"), Modules.Num(), Entries.Num());
		for (const FCirrovaTypeCatalogEntry& Entry : Entries)
		{
			Text += FString::Printf(TEXT("[%s] %s（%s，单位：%s）：%s\n"),
				*Entry.Category.ToString(), *Entry.Key.ToString(), *Entry.DisplayName, *Entry.Unit, *Entry.Semantics);
		}
		return Text;
	}

	FCirrovaTypeCatalog BuildTypeCatalog()
	{
		FCirrovaTypeCatalog Catalog;
		Catalog.Modules = GetModuleLibrary();
		const auto AddEntry = [&Catalog](const TCHAR* Category, const FName Key, const FString& DisplayName, const FString& Unit, const FString& Semantics)
		{
			FCirrovaTypeCatalogEntry Entry;
			Entry.Category = FName(Category);
			Entry.Key = Key;
			Entry.DisplayName = DisplayName;
			Entry.Unit = Unit;
			Entry.Semantics = Semantics;
			Catalog.Entries.Add(MoveTemp(Entry));
		};

		for (const FCirrovaRoleTypeDescriptor& RoleType : CirrovaRoleContract::GetRoleTypeDescriptors())
		{
			FString UnitText;
			FString Semantics;
			if (RoleType.Type == ECirrovaRoleType::Wheel)
			{
				UnitText = TEXT("包含多个角色字段");
				Semantics = TEXT("角色逻辑身份；提供者映射解析为具体车轮或模块");
			}
			else if (RoleType.bDynamicFields)
			{
				UnitText = TEXT("字段由模块输出动态决定");
				Semantics = TEXT("角色逻辑身份；提供者映射解析为具体模块输出");
			}
			else
			{
				UnitText = TEXT("包含多个角色字段");
				Semantics = TEXT("角色逻辑身份；提供者映射解析为具体模块");
			}
			AddEntry(TEXT("RoleType"), RoleType.TypeName,
				RoleType.DisplayName + TEXT("角色"), UnitText, Semantics);
			for (const FCirrovaRoleFieldInfo& Field : RoleType.Fields)
			{
				const FString DisplayName = RoleType.Type == ECirrovaRoleType::Wheel
					? Field.Name.ToString()
					: (Field.DisplayName.IsEmpty() ? Field.Name.ToString() : Field.DisplayName);
				AddEntry(TEXT("RoleField"), Field.Name, DisplayName, DescribeRoleUnit(Field.Unit), Field.Semantics);
			}
		}

		AddEntry(TEXT("ControlChannel"), CirrovaInput::Throttle(), TEXT("油门"), TEXT("[0,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Steering(), TEXT("转向"), TEXT("[-1,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Brake(), TEXT("制动"), TEXT("[0,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Handbrake(), TEXT("手刹"), TEXT("[0,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Clutch(), TEXT("离合"), TEXT("[0,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Boost(), TEXT("增压"), TEXT("[0,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Pitch(), TEXT("俯仰"), TEXT("[-1,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Roll(), TEXT("横滚"), TEXT("[-1,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Yaw(), TEXT("偏航"), TEXT("[-1,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Gear(), TEXT("挡位请求"), TEXT("整数挡位"), TEXT("驾驶/行为控制通道；离散挡位"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Reverse(), TEXT("倒挡请求"), TEXT("布尔"), TEXT("驾驶/行为控制通道；离散事件"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::ChangeUp(), TEXT("升挡脉冲"), TEXT("布尔"), TEXT("驾驶/行为控制通道；一次性事件"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::ChangeDown(), TEXT("降挡脉冲"), TEXT("布尔"), TEXT("驾驶/行为控制通道；一次性事件"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::TransmissionNeutral(), TEXT("回空挡脉冲"), TEXT("布尔"), TEXT("驾驶/行为控制通道；一次性事件"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::EngineEnabled(), TEXT("动力启用"), TEXT("布尔"), TEXT("驾驶/行为控制通道；启停动力"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::LeftTrackRatio(), TEXT("左履带比"), TEXT("[-1,1]"), TEXT("履带控制通道"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::RightTrackRatio(), TEXT("右履带比"), TEXT("[-1,1]"), TEXT("履带控制通道"));
		AddEntry(TEXT("ControlChannel"), FName(TEXT("Module.<Channel>")), TEXT("模块命名触发通道"), TEXT("[0,1]"),
			TEXT("模块图输入源通道；引用输入契约条目并连接到模块标量输入"));

		AddEntry(TEXT("Observation"), FName(TEXT("RotationalOmega")), TEXT("旋转角速度观测"), TEXT("rad/s"), DescribeObservationKind(CirrovaTopology::EObservationKind::RotationalOmega));
		AddEntry(TEXT("Observation"), FName(TEXT("RotationalAngle")), TEXT("旋转角度观测"), TEXT("rad"), DescribeObservationKind(CirrovaTopology::EObservationKind::RotationalAngle));
		AddEntry(TEXT("Observation"), FName(TEXT("ScalarSignal")), TEXT("标量信号观测"), TEXT("无单位"), DescribeObservationKind(CirrovaTopology::EObservationKind::ScalarSignal));
		AddEntry(TEXT("Observation"), FName(TEXT("SamplePhase")), TEXT("观测采样阶段"), TEXT("PreSolveInput/PostSolveResult/PresentationInterpolated"),
			TEXT("只读观测带采样阶段与有效位，与输出阶段规则一致"));

		AddEntry(TEXT("GameplayCapability"), FName(TEXT("Observation")), TEXT("只读观察"), TEXT("无"),
			TEXT("订阅观测/模块输出/事件，不修改物理或资源"));
		AddEntry(TEXT("GameplayCapability"), FName(TEXT("ContinuousControl")), TEXT("持续控制请求"), TEXT("通道值"),
			TEXT("向命名/驾驶通道写入持续值，进入后续步输入快照"));
		AddEntry(TEXT("GameplayCapability"), FName(TEXT("DiscreteAction")), TEXT("离散动作请求"), TEXT("值/请求 ID"),
			TEXT("一次性动作请求，需宿主/项目处理器"));
		AddEntry(TEXT("GameplayCapability"), FName(TEXT("ProjectCall")), TEXT("项目接口调用"), TEXT("负载字符串"),
			TEXT("调用项目现有爆炸组件/脚本接口，不要求物理模块执行器"));
		AddEntry(TEXT("GameplayCapability"), FName(TEXT("RadialDamage")), TEXT("径向伤害"), TEXT("伤害值/半径"),
			TEXT("由项目伤害能力执行"));
		AddEntry(TEXT("GameplayCapability"), FName(TEXT("RadialImpulse")), TEXT("径向冲量"), TEXT("冲量/半径"),
			TEXT("由项目冲量/爆炸能力执行"));
		AddEntry(TEXT("GameplayCapability"), FName(TEXT("PredictionCompatible")), TEXT("预测兼容通道"), TEXT("协议"),
			TEXT("当前宿主未提供该能力，声明后激活被拒绝"));

		AddEntry(TEXT("GameplayLink"), FName(TEXT("Subscription.Observation")), TEXT("行为订阅：只读观测"), TEXT("键"), TEXT("按观测键变化触发求值"));
		AddEntry(TEXT("GameplayLink"), FName(TEXT("Subscription.ModuleOutput")), TEXT("行为订阅：模块输出"), TEXT("模块稳定 ID + 键"), TEXT("按模块输出变化触发求值"));
		AddEntry(TEXT("GameplayLink"), FName(TEXT("Subscription.Event")), TEXT("行为订阅：事件"), TEXT("键"), TEXT("按事件到达触发求值"));
		AddEntry(TEXT("GameplayLink"), FName(TEXT("Action.ContinuousControl")), TEXT("行为动作：持续控制"), TEXT("通道+值"), TEXT("写入命名/驾驶通道并同步模块触发源"));
		AddEntry(TEXT("GameplayLink"), FName(TEXT("Action.DiscreteAction")), TEXT("行为动作：离散动作"), TEXT("动作键+值"), TEXT("请求项目离散动作"));
		AddEntry(TEXT("GameplayLink"), FName(TEXT("Action.ProjectCall")), TEXT("行为动作：项目接口调用"), TEXT("函数键+负载"), TEXT("请求项目接口"));
		AddEntry(TEXT("GameplayLink"), FName(TEXT("Action.Event")), TEXT("行为动作：发出事件"), TEXT("事件键+值"), TEXT("交付同修订订阅者"));
		return Catalog;
	}


	namespace
	{
		FCirrovaModuleTypeDescriptor BuildDescriptorFromResolved(const FCirrovaResolvedModuleDefinition& Resolved)
		{
			FCirrovaModuleTypeDescriptor Descriptor;
			Descriptor.TypeId = Resolved.TypeId;
			Descriptor.GraphTypeId = Resolved.GraphTypeId;
			Descriptor.ExecutionClass = Resolved.ExecutionClass;
			Descriptor.Ports = Resolved.Ports;
			Descriptor.Modes = Resolved.Modes;
			Descriptor.Outputs = Resolved.Outputs;
			for (const FCirrovaDefinitionParameterSchema& Schema : Resolved.Parameters)
			{
				if (Schema.Type != ECirrovaParameterValueType::Float) { continue; }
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

		CirrovaModuleGraph::FCirrovaModuleValidationResolver MakeValidationResolverWithOverrides(
			const TArray<FCirrovaModuleNodeOverride>& ModuleNodeOverrides)
		{
			return FCirrovaModuleCatalog::Get().MakeValidationResolver(ModuleNodeOverrides);
		}

		bool ResolveAuthoringModuleMode(
			const FCirrovaModuleTypeDescriptor& Descriptor,
			const FCirrovaModuleGraphDocument& Document,
			const FCirrovaGraphModule& Module,
			const uint64 HostCapabilities,
			uint32& OutModeId,
			uint32& OutClassMask)
		{
			TSet<int32> ConnectedIndices;
			for (const FCirrovaGraphEdge& Edge : Document.Edges)
			{
				if (Edge.Target.NodeId != Module.StableId) { continue; }
				const int32 PortIndex = Descriptor.Ports.IndexOfByPredicate(
					[&Edge](const FCirrovaPortSchema& Port) { return Port.Name == Edge.Target.Port; });
				if (PortIndex != INDEX_NONE) { ConnectedIndices.Add(PortIndex); }
			}
			const uint32 ExecutionClassBit = static_cast<uint32>(Descriptor.ExecutionClass) < 8u
				? (1u << static_cast<uint32>(Descriptor.ExecutionClass))
				: 0u;
			if (ConnectedIndices.IsEmpty())
			{
				OutModeId = 0;
				OutClassMask = ExecutionClassBit;
				return true;
			}
			TArray<const FCirrovaModeSchema*> Candidates;
			for (const FCirrovaModeSchema& Mode : Descriptor.Modes)
			{
				bool bPortOk = true;
				for (const int32 PortIndex : Mode.RequiredPorts)
				{
					if (!ConnectedIndices.Contains(PortIndex)) { bPortOk = false; break; }
				}
				if (!bPortOk) { continue; }
				for (const int32 PortIndex : Mode.ForbiddenPorts)
				{
					if (ConnectedIndices.Contains(PortIndex)) { bPortOk = false; break; }
				}
				if (!bPortOk) { continue; }
				if ((Mode.RequiredCapabilities & ~HostCapabilities) != 0) { continue; }
				Candidates.Add(&Mode);
			}
			if (Candidates.IsEmpty())
			{
				if (Descriptor.Modes.IsEmpty())
				{
					OutModeId = 0;
					OutClassMask = ExecutionClassBit;
					return true;
				}
				return false;
			}
			int32 MaxSpecificity = 0;
			for (const FCirrovaModeSchema* Mode : Candidates)
			{
				MaxSpecificity = FMath::Max(MaxSpecificity, Mode->RequiredPorts.Num());
			}
			TArray<const FCirrovaModeSchema*> TopSpecificity;
			for (const FCirrovaModeSchema* Mode : Candidates)
			{
				if (Mode->RequiredPorts.Num() == MaxSpecificity) { TopSpecificity.Add(Mode); }
			}
			int32 MaxPriority = TopSpecificity[0]->Priority;
			for (const FCirrovaModeSchema* Mode : TopSpecificity)
			{
				MaxPriority = FMath::Max(MaxPriority, Mode->Priority);
			}
			TArray<const FCirrovaModeSchema*> Tied;
			for (const FCirrovaModeSchema* Mode : TopSpecificity)
			{
				if (Mode->Priority == MaxPriority) { Tied.Add(Mode); }
			}
			if (Tied.Num() != 1) { return false; }
			OutModeId = Tied[0]->ModeId;
			OutClassMask = Tied[0]->ClassMask;
			return true;
		}
	}

	FCirrovaModuleGraphValidationResult ValidateModuleGraphForHost(
		const FCirrovaModuleGraphDocument& Document
	)
	{
		return ValidateModuleGraphForHost(Document, TArray<FCirrovaModuleNodeOverride>());
	}

	FCirrovaModuleGraphValidationResult ValidateModuleGraphForHost(
		const FCirrovaModuleGraphDocument& Document,
		const TArray<FCirrovaModuleNodeOverride>& ModuleNodeOverrides
	)
	{
		FCirrovaModuleGraphValidationResult Result;
		FString StructureError;
		FName StructureCode;
		int64 StructureNodeId = 0;
		int64 StructureEdgeId = 0;
		FName StructurePort;
		const CirrovaModuleGraph::FCirrovaModuleValidationResolver Resolver =
			MakeValidationResolverWithOverrides(ModuleNodeOverrides);
		if (!Document.ValidateWithDiagnostic(StructureError, &StructureCode, &StructureNodeId, &StructurePort, &StructureEdgeId, Resolver))
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(
				StructureCode.IsNone() ? FName(TEXT("Graph.Invalid")) : StructureCode,
				StructureError);
			Diagnostic.NodeId = StructureNodeId;
			Diagnostic.EdgeId = StructureEdgeId;
			Diagnostic.PortName = StructurePort;
			Diagnostic.Expected = TEXT("有效模块图文档（ID、端口、参数、容量与唯一绑定）");
			Diagnostic.Actual = StructureError;
			Diagnostic.SuggestedAction = TEXT("按诊断定位修改节点/端口/边，或使用连接建议查看冲突原因");
			Result.Diagnostics.Add(MoveTemp(Diagnostic));
			Result.RuntimeCompileError = StructureError;
			Result.bValid = false;
			return Result;
		}

		// 使用与运行时 FCirrovaModuleAssembly::Submit 完全相同的编译路径做预览校验。
		FCirrovaModuleAssembly Preview;
		Preview.SetInitialRevision(1);
		TArray<FCirrovaResolvedModuleDefinition> PreviewDefinitions;
		PreviewDefinitions.Reserve(Document.Modules.Num());
		for (const FCirrovaGraphModule& Module : Document.Modules)
		{
			FCirrovaResolvedModuleDefinition ResolvedDefinition;
			if (!ResolveModuleDefinitionWithOverrides(ModuleNodeOverrides, Module, ResolvedDefinition))
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(
					FName(TEXT("Compile.ModuleDefinitionMissing")),
					FString::Printf(TEXT("模块 %lld 的类型 %s 缺少可解析的模块定义。"), Module.StableId, *Module.TypeId.ToString()));
				Diagnostic.NodeId = Module.StableId;
				Diagnostic.Expected = TEXT("可解析的模块定义");
				Diagnostic.Actual = Module.TypeId.ToString();
				Diagnostic.SuggestedAction = TEXT("检查模块定义资产或内置模块类型");
				Result.Diagnostics.Add(MoveTemp(Diagnostic));
				Result.bValid = false;
				return Result;
			}
			PreviewDefinitions.Add(MoveTemp(ResolvedDefinition));
		}

		FString CompileError;
		if (!Preview.Submit(Document, PreviewDefinitions, false, CompileError))
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(
				FName(TEXT("Compile.Failed")),
				CompileError.IsEmpty() ? TEXT("模块图编译失败。") : CompileError);
			Diagnostic.Expected = TEXT("运行时模块装配编译通过（端口、模式必需端口、宿主能力与参数有效）");
			Diagnostic.Actual = CompileError;
			Diagnostic.SuggestedAction = TEXT("检查端口方向/类型域、模式要求与禁止端口、宿主能力及参数范围；使用连接建议查看冲突原因");
			Result.Diagnostics.Add(MoveTemp(Diagnostic));
			Result.RuntimeCompileError = CompileError;
			Result.bValid = false;
			return Result;
		}

		Result.bValid = true;
		Result.PreviewRevision = Preview.GetPlan().IsValid() ? Preview.GetPlan()->Revision : 0;
		const uint64 HostCapabilities = Preview.GetPlan().IsValid() ? Preview.GetPlan()->HostCapabilities : 0;
		for (const FCirrovaGraphModule& Module : Document.Modules)
		{
			if (!Module.bEnabled) { continue; }
			uint32 ModeId = 0;
			uint32 ClassMask = 0;
			bool bResolvedMode = false;
			FCirrovaResolvedModuleDefinition ResolvedDefinition;
			if (ResolveModuleDefinitionWithOverrides(ModuleNodeOverrides, Module, ResolvedDefinition))
			{
				const FCirrovaModuleTypeDescriptor Descriptor = BuildDescriptorFromResolved(ResolvedDefinition);
				bResolvedMode = ResolveAuthoringModuleMode(Descriptor, Document, Module, HostCapabilities, ModeId, ClassMask);
			}
			if (!bResolvedMode && !Preview.GetResolvedMode(Module.StableId, ModeId, ClassMask)) { continue; }
			FCirrovaResolvedModuleMode Resolved;
			Resolved.StableId = Module.StableId;
			Resolved.ModeId = ModeId;
			Resolved.ClassMask = ClassMask;
			int32 FirstClass = 0;
			for (int32 Bit = 0; Bit < 8; ++Bit)
			{
				if ((ClassMask & (1u << Bit)) != 0) { FirstClass = Bit; break; }
			}
			Resolved.ExecutionClassText = DescribeExecutionClass(static_cast<CirrovaContainer::EExecutionClass>(FirstClass));
			Result.ResolvedModes.Add(MoveTemp(Resolved));
		}
		return Result;
	}

	TArray<FCirrovaConnectionSuggestion> SuggestModuleConnections(
		const FCirrovaModuleGraphDocument& Document,
		const int64 SourceNodeId,
		const FName SourcePort
	)
	{
		return SuggestModuleConnections(
			Document, SourceNodeId, SourcePort, TArray<FCirrovaModuleNodeOverride>());
	}

	TArray<FCirrovaConnectionSuggestion> SuggestModuleConnections(
		const FCirrovaModuleGraphDocument& Document,
		const int64 SourceNodeId,
		const FName SourcePort,
		const TArray<FCirrovaModuleNodeOverride>& ModuleNodeOverrides
	)
	{
		TArray<FCirrovaConnectionSuggestion> Suggestions;
		struct FSourceEndpoint
		{
			FName Port;
			CirrovaContainer::EDomain Domain = CirrovaContainer::EDomain::SignalScalar;
		};
		TArray<FSourceEndpoint> SourceEndpoints;
		if (Document.Sources.ContainsByPredicate([SourceNodeId](const FCirrovaGraphSource& Source) { return Source.StableId == SourceNodeId; }))
		{
			const FName Port = SourcePort.IsNone() ? CirrovaModuleGraph::SourcePort : SourcePort;
			if (Port == CirrovaModuleGraph::SourcePort)
			{
				FSourceEndpoint Endpoint;
				Endpoint.Port = Port;
				Endpoint.Domain = CirrovaContainer::EDomain::SignalScalar;
				SourceEndpoints.Add(Endpoint);
			}
		}
		else if (const FCirrovaGraphModule* SourceModule = Document.Modules.FindByPredicate(
			[SourceNodeId](const FCirrovaGraphModule& Module) { return Module.StableId == SourceNodeId; }))
		{
			FCirrovaResolvedModuleDefinition SourceResolved;
			if (ResolveModuleDefinitionWithOverrides(ModuleNodeOverrides, *SourceModule, SourceResolved))
			{
				for (const FCirrovaPortSchema& Port : SourceResolved.Ports)
				{
					if (Port.Direction != CirrovaContainer::EDirection::Output
						&& Port.Direction != CirrovaContainer::EDirection::Bidirectional)
					{
						continue;
					}
					if (!SourcePort.IsNone() && Port.Name != SourcePort) { continue; }
					FSourceEndpoint Endpoint;
					Endpoint.Port = Port.Name;
					Endpoint.Domain = Port.Domain;
					SourceEndpoints.Add(Endpoint);
					if (!SourcePort.IsNone()) { break; }
				}
			}
		}
		if (SourceEndpoints.IsEmpty()) { return Suggestions; }
		const int64 ProposedEdgeId = [&Document]()
		{
			int64 MaxId = 0;
			for (const FCirrovaGraphEdge& Edge : Document.Edges) { MaxId = FMath::Max(MaxId, Edge.StableId); }
			return MaxId + 1;
		}();

		for (const FCirrovaGraphModule& Module : Document.Modules)
		{
			if (Module.StableId == SourceNodeId) { continue; }
			FCirrovaResolvedModuleDefinition Resolved;
			if (!ResolveModuleDefinitionWithOverrides(ModuleNodeOverrides, Module, Resolved)) { continue; }
			const FCirrovaModuleTypeInfo ModuleInfo = BuildModuleTypeInfo(Resolved);
			for (int32 PortIndex = 0; PortIndex < Resolved.Ports.Num(); ++PortIndex)
			{
				const FCirrovaPortSchema& Port = Resolved.Ports[PortIndex];
				if (Port.Direction != CirrovaContainer::EDirection::Input
					&& Port.Direction != CirrovaContainer::EDirection::Bidirectional)
				{
					continue;
				}
				const FCirrovaPortTypeInfo* PortInfo = ModuleInfo.Ports.IsValidIndex(PortIndex) ? &ModuleInfo.Ports[PortIndex] : nullptr;
				for (const FSourceEndpoint& Endpoint : SourceEndpoints)
				{
					if (Port.Domain != Endpoint.Domain) { continue; }
					FCirrovaConnectionSuggestion Suggestion;
					Suggestion.SourceNodeId = SourceNodeId;
					Suggestion.SourcePort = Endpoint.Port;
					Suggestion.TargetNodeId = Module.StableId;
					Suggestion.TargetPort = Port.Name;
					Suggestion.ProposedEdgeId = ProposedEdgeId;

					FCirrovaModuleGraphDocument Candidate = Document;
					FCirrovaGraphEdge& Edge = Candidate.Edges.AddDefaulted_GetRef();
					Edge.StableId = ProposedEdgeId;
					Edge.Source.NodeId = SourceNodeId;
					Edge.Source.Port = Endpoint.Port;
					Edge.Target.NodeId = Module.StableId;
					Edge.Target.Port = Port.Name;
					const FCirrovaModuleGraphValidationResult Validation =
						ValidateModuleGraphForHost(Candidate, ModuleNodeOverrides);
					Suggestion.bValid = Validation.bValid;
					Suggestion.Diagnostics = Validation.Diagnostics;
					FString ResultText = Suggestion.bValid ? TEXT("可连接") : TEXT("冲突：");
					if (!Suggestion.bValid)
					{
						ResultText += Diagnostics::JoinText(Validation.Diagnostics, TEXT("；"));
					}
					Suggestion.SummaryText = FString::Printf(
						TEXT("源节点 %lld.%s -> 模块 %lld（%s）.%s | 方向：%s | 类型域：%s | 单位：%s | 必需：%s | 结果：%s"),
						SourceNodeId, *Suggestion.SourcePort.ToString(), Module.StableId, *Module.TypeId.ToString(), *Port.Name.ToString(),
						PortInfo ? *PortInfo->DirectionText : *DescribeDirection(Port.Direction),
						PortInfo ? *PortInfo->DomainText : *DescribeDomain(Port.Domain),
						PortInfo ? *PortInfo->UnitText : TEXT("-"),
						PortInfo && PortInfo->bRequiredByMode ? TEXT("是") : TEXT("否"),
						*ResultText
					);
					Suggestions.Add(MoveTemp(Suggestion));
				}
			}
		}
		return Suggestions;
	}

	bool FCirrovaDefinitionEditorValidation::HasErrors() const
	{
		return Diagnostics::HasError(Diagnostics) || ModuleGraph.HasErrors();
	}

	FCirrovaDefinitionEditorValidation ValidateDefinitionForEditor(
		const FCirrovaAuthoringSnapshot& Snapshot)
	{
		FCirrovaDefinitionEditorValidation Result;
		Result.ModuleGraph = ValidateModuleGraphForHost(
			Snapshot.ModuleGraph, Snapshot.ModuleNodeOverrides);
		Result.Diagnostics.Append(Result.ModuleGraph.Diagnostics);
		Result.ResolvedModes = Result.ModuleGraph.ResolvedModes;
		ValidateSnapshotExtensions(Snapshot, Result.Diagnostics);
		UCirrovaVehicleDefinition* Temp = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
		ApplySnapshotToDefinition(Snapshot, Temp);
		TArray<FCirrovaDefinitionDiagnostic> DefinitionDiagnostics;
		FCirrovaDefinitionCompiler::ValidateStatic(Temp, DefinitionDiagnostics);
		for (const FCirrovaDefinitionDiagnostic& Source : DefinitionDiagnostics)
		{
			if (IsSnapshotCoveredDefinitionDiagnosticCode(Source.Code))
			{
				continue;
			}
			FCirrovaAuthoringDiagnostic Diagnostic;
			Diagnostic.Severity = Source.Severity;
			Diagnostic.Code = Source.Code;
			Diagnostic.Message = Source.Message;
			Diagnostic.Expected = Source.Expected;
			Diagnostic.Actual = Source.Actual;
			Diagnostic.SuggestedAction = Source.SuggestedAction;
			Diagnostic.RoleName = Source.RoleName;
			Diagnostic.AssetPath = Source.AssetPath;
			Result.Diagnostics.Add(MoveTemp(Diagnostic));
		}
		return Result;
	}

	FCirrovaAuthoringSnapshot CaptureDefinitionSnapshot(const UCirrovaVehicleDefinition* Definition)
	{
		FCirrovaAuthoringSnapshot Snapshot;
		if (!Definition) { return Snapshot; }
		Snapshot.ModuleGraph = Definition->ModuleGraph;
		Snapshot.ModuleNodeOverrides = Definition->ModuleNodeOverrides;
		Snapshot.InputContract = Definition->InputContract;
		return Snapshot;
	}

	void ApplySnapshotToDefinition(const FCirrovaAuthoringSnapshot& Snapshot, UCirrovaVehicleDefinition* Definition)
	{
		if (!Definition) { return; }
		Definition->ModuleGraph = Snapshot.ModuleGraph;
		Definition->ModuleNodeOverrides = Snapshot.ModuleNodeOverrides;
		Definition->InputContract = Snapshot.InputContract;
	}

	bool SerializeSnapshotCanonical(const FCirrovaAuthoringSnapshot& Snapshot, FString& OutText, FString& OutError)
	{
		OutText.Reset();
		OutError.Reset();
		FString Text = TEXT("cirrova_snapshot\nsnapshot_version=3\n");
		if (!IsDefinitionSnapshotEmptyGraph(Snapshot.ModuleGraph) || Snapshot.ModuleGraph.AssemblyId > 0)
		{
			FString GraphJson;
			FString GraphError;
			const CirrovaModuleGraph::FCirrovaModuleValidationResolver GraphResolver =
				MakeValidationResolverWithOverrides(Snapshot.ModuleNodeOverrides);
			if (!Snapshot.ModuleGraph.ToJson(GraphJson, GraphError, &GraphResolver))
			{
				OutError = TEXT("module_graph: ") + GraphError;
				return false;
			}
			Text += TEXT("module_graph_begin\n") + GraphJson + TEXT("\nmodule_graph_end\n");
		}
		else
		{
			Text += TEXT("module_graph_begin\nnull\nmodule_graph_end\n");
		}
		FCirrovaAuthoringSnapshotExtJson Ext;
		Ext.ModuleNodeOverrides = Snapshot.ModuleNodeOverrides;
		Ext.InputContract = Snapshot.InputContract;
		FString ExtJson;
		if (!FJsonObjectConverter::UStructToJsonObjectString(
			FCirrovaAuthoringSnapshotExtJson::StaticStruct(), &Ext, ExtJson, 0, 0, 0, nullptr, false))
		{
			OutError = TEXT("snapshot_ext: 无法序列化扩展字段。");
			return false;
		}
		Text += TEXT("snapshot_ext_begin\n") + ExtJson + TEXT("\nsnapshot_ext_end\n");
		OutText = MoveTemp(Text);
		return true;
	}

	bool SerializeSnapshotToJson(const FCirrovaAuthoringSnapshot& Snapshot, FString& OutJson, FString& OutError)
	{
		OutJson.Reset();
		OutError.Reset();
		FCirrovaAuthoringSnapshotJson Json;
		Json.SnapshotVersion = 3;
		Json.ModuleGraph = Snapshot.ModuleGraph;
		Json.ModuleNodeOverrides = Snapshot.ModuleNodeOverrides;
		Json.InputContract = Snapshot.InputContract;
		if (!FJsonObjectConverter::UStructToJsonObjectString(
			FCirrovaAuthoringSnapshotJson::StaticStruct(), &Json, OutJson, 0, 0, 0, nullptr, false))
		{
			OutError = TEXT("无法将定义规范快照序列化为 JSON。");
			return false;
		}
		return true;
	}

	bool DeserializeSnapshotFromJson(const FString& Json, FCirrovaAuthoringSnapshot& OutSnapshot, FString& OutError)
	{
		OutError.Reset();
		TSharedPtr<FJsonObject> JsonObject;
		const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Json);
		if (!FJsonSerializer::Deserialize(Reader, JsonObject) || !JsonObject.IsValid())
		{
			OutError = TEXT("定义规范快照 JSON 解析失败。");
			return false;
		}
		bool bHasVersionField = false;
		bool bHasModuleGraphField = false;
		bool bHasModuleNodeOverridesField = false;
		bool bHasInputContractField = false;
		bool bUnexpectedField = false;
		FString UnexpectedFieldName;
		bool bValidVersionNumber = false;
		int32 SnapshotVersion = 0;
		for (const TPair<FString, TSharedPtr<FJsonValue>>& Pair : JsonObject->Values)
		{
			if (Pair.Key.Equals(TEXT("snapshotVersion"), ESearchCase::IgnoreCase))
			{
				bHasVersionField = true;
				double Number = 0.0;
				if (Pair.Value.IsValid()
					&& Pair.Value->TryGetNumber(Number)
					&& FMath::IsFinite(Number)
					&& Number == FMath::FloorToDouble(Number)
					&& Number >= static_cast<double>(MIN_int32)
					&& Number <= static_cast<double>(MAX_int32))
				{
					SnapshotVersion = static_cast<int32>(Number);
					bValidVersionNumber = true;
				}
			}
			else if (Pair.Key.Equals(TEXT("moduleGraph"), ESearchCase::IgnoreCase))
			{
				bHasModuleGraphField = true;
			}
			else if (Pair.Key.Equals(TEXT("moduleNodeOverrides"), ESearchCase::IgnoreCase))
			{
				bHasModuleNodeOverridesField = true;
			}
			else if (Pair.Key.Equals(TEXT("inputContract"), ESearchCase::IgnoreCase))
			{
				bHasInputContractField = true;
			}
			else if (!bUnexpectedField)
			{
				bUnexpectedField = true;
				UnexpectedFieldName = Pair.Key;
			}
		}
		if (bUnexpectedField)
		{
			OutError = FString::Printf(TEXT("定义规范快照 JSON 包含未知字段：%s。"), *UnexpectedFieldName);
			return false;
		}
		if (!bHasVersionField || !bValidVersionNumber)
		{
			OutError = TEXT("不支持的定义规范快照版本：缺失或无效（需要 3）。");
			return false;
		}
		if (SnapshotVersion != 3)
		{
			OutError = FString::Printf(
				TEXT("不支持的定义规范快照版本：%d（需要 3）。"),
				SnapshotVersion);
			return false;
		}
		if (!bHasModuleGraphField || !bHasModuleNodeOverridesField || !bHasInputContractField)
		{
			OutError = TEXT("定义规范快照缺少必需字段（moduleGraph/moduleNodeOverrides/inputContract）。");
			return false;
		}
		FCirrovaAuthoringSnapshotJson Parsed;
		FText FailReason;
		if (!FJsonObjectConverter::JsonObjectToUStruct(
			JsonObject.ToSharedRef(), FCirrovaAuthoringSnapshotJson::StaticStruct(), &Parsed, 0, 0, true, &FailReason))
		{
			OutError = FailReason.IsEmpty()
				? FString(TEXT("定义规范快照 JSON 反序列化失败。"))
				: FailReason.ToString();
			return false;
		}
		OutSnapshot = FCirrovaAuthoringSnapshot();
		OutSnapshot.ModuleGraph = MoveTemp(Parsed.ModuleGraph);
		OutSnapshot.ModuleNodeOverrides = MoveTemp(Parsed.ModuleNodeOverrides);
		OutSnapshot.InputContract = MoveTemp(Parsed.InputContract);
		// JSON 转换器会标准化属性名大小写；按模块定义/参数 schema 还原规范键名，保证规范数据重载不漂移。
		for (FCirrovaGraphModule& Module : OutSnapshot.ModuleGraph.Modules)
		{
			TArray<FName> SchemaNames;
			FCirrovaResolvedModuleDefinition Resolved;
			if (ResolveModuleDefinitionWithOverrides(OutSnapshot.ModuleNodeOverrides, Module, Resolved))
			{
				for (const FCirrovaDefinitionParameterSchema& Schema : Resolved.Parameters)
				{
					SchemaNames.Add(Schema.Name);
				}
			}
			else
			{
				FCirrovaModuleTypeDescriptor Descriptor;
				if (FCirrovaModuleRegistry::Get().GetDescriptor(Module.TypeId, Descriptor))
				{
					for (const FCirrovaParameterSchema& Schema : Descriptor.Parameters)
					{
						SchemaNames.Add(Schema.Name);
					}
				}
			}
			if (SchemaNames.IsEmpty()) { continue; }
			TMap<FName, FCirrovaParameterValue> Normalized;
			for (const TPair<FName, FCirrovaParameterValue>& Pair : Module.Parameters)
			{
				FName Canonical = Pair.Key;
				for (const FName SchemaName : SchemaNames)
				{
					if (SchemaName == Pair.Key) { Canonical = SchemaName; break; }
				}
				Normalized.Add(Canonical, Pair.Value);
			}
			Module.Parameters = MoveTemp(Normalized);
		}
		return true;
	}

	uint64 ComputeSnapshotHash(const FCirrovaAuthoringSnapshot& Snapshot)
	{
		FString Text;
		FString Error;
		if (!SerializeSnapshotCanonical(Snapshot, Text, Error))
		{
			Text += TEXT("hash_fallback_error=") + Error;
		}
		uint64 Hash = 1469598103934665603ULL;
		for (int32 Index = 0; Index < Text.Len(); ++Index)
		{
			Hash ^= static_cast<uint64>(Text[Index]);
			Hash *= 1099511628211ULL;
		}
		return Hash;
	}

	TArray<FCirrovaRoleLinkInfo> BuildRoleLinks(
		const TArray<FCirrovaRoleDeclaration>& RoleDeclarations,
		const TArray<FCirrovaRoleProviderBinding>& ProviderBindings,
		const TArray<FString>& ProviderKeys,
		const TArray<FString>& ConsumerKeys,
		const int32 ConsumerCount
	)
	{
		TArray<FCirrovaRoleLinkInfo> Links;
		const int32 Count = FMath::Max(ProviderKeys.Num(), ConsumerCount);
		for (int32 Index = 0; Index < Count; ++Index)
		{
			FCirrovaRoleLinkInfo Link;
			Link.ProviderKey = Index < ProviderKeys.Num() ? FName(*ProviderKeys[Index]) : NAME_None;
			Link.Consumer = Index < ConsumerKeys.Num() ? FName(*ConsumerKeys[Index]) : NAME_None;
			if (Index < ProviderKeys.Num())
			{
				int64 StableId = -1;
				bool bParsedProvider = false;
				ECirrovaRoleProviderKind ExpectedKind = ECirrovaRoleProviderKind::Wheel;
				if (ParsePrefixedStableId(ProviderKeys[Index], TEXT("Wheel."), StableId))
				{
					bParsedProvider = true;
					ExpectedKind = ECirrovaRoleProviderKind::Wheel;
				}
				else if (ParsePrefixedStableId(ProviderKeys[Index], TEXT("Module."), StableId))
				{
					bParsedProvider = true;
					ExpectedKind = ECirrovaRoleProviderKind::Module;
				}
				if (bParsedProvider)
				{
					for (const FCirrovaRoleProviderBinding& Binding : ProviderBindings)
					{
						if (Binding.ProviderKind == ExpectedKind && Binding.StableId == StableId)
						{
							Link.bProviderResolved = true;
							Link.RoleName = Binding.RoleName;
							break;
						}
					}
				}
			}
			ECirrovaRoleType DeclaredType = ECirrovaRoleType::Wheel;
			if (!Link.RoleName.IsNone())
			{
				for (const FCirrovaRoleDeclaration& Declaration : RoleDeclarations)
				{
					if (Declaration.RoleName == Link.RoleName)
					{
						Link.bRoleDeclared = true;
						DeclaredType = Declaration.Type;
						break;
					}
				}
			}
			if (Link.bProviderResolved && Link.bRoleDeclared)
			{
				if (DeclaredType == ECirrovaRoleType::Wheel)
				{
					TArray<FString> Fields;
					for (const FCirrovaRoleFieldDescriptor& Field : CirrovaRoleContract::GetWheelFieldDescriptors())
					{
						Fields.Add(FString::Printf(TEXT("%s(%s)"), *DescribeRoleFieldName(Field.Field), *DescribeRoleUnit(Field.Unit)));
					}
					Link.FieldAvailability = TEXT("字段可用：") + FString::Join(Fields, TEXT(", "));
				}
				else
				{
					const FCirrovaRoleTypeDescriptor* RoleType = CirrovaRoleContract::FindRoleTypeDescriptor(DeclaredType);
					const TArray<FCirrovaRoleFieldInfo>& FieldInfos = CirrovaRoleContract::GetRoleFieldInfos(DeclaredType);
					if (!RoleType)
					{
						Link.FieldAvailability = TEXT("字段不可用：角色类型未注册");
					}
					else if (RoleType->bDynamicFields)
					{
						Link.FieldAvailability = TEXT("字段可用：由模块输出键动态决定");
					}
					else if (FieldInfos.IsEmpty())
					{
						Link.FieldAvailability = TEXT("字段可用：无声明字段");
					}
					else
					{
						TArray<FString> Fields;
						for (const FCirrovaRoleFieldInfo& Field : FieldInfos)
						{
							Fields.Add(FString::Printf(TEXT("%s(%s)"), *Field.Name.ToString(), *DescribeRoleUnit(Field.Unit)));
						}
						Link.FieldAvailability = TEXT("字段可用：") + FString::Join(Fields, TEXT(", "));
					}
				}
			}
			else
			{
				Link.FieldAvailability = Link.bProviderResolved
					? TEXT("字段不可用：角色未声明")
					: TEXT("字段不可用：提供者未解析到角色");
			}
			Links.Add(MoveTemp(Link));
		}
		return Links;
	}

	FString FCirrovaRoleLinkInfo::Describe() const
	{
		return FString::Printf(TEXT("提供者 %s -> 角色 %s -> 消费者 %s | %s"),
			*ProviderKey.ToString(),
			RoleName.IsNone() ? TEXT("<未解析>") : *RoleName.ToString(),
			Consumer.IsNone() ? TEXT("<未指定>") : *Consumer.ToString(),
			*FieldAvailability);
	}

	FString BuildInspectionText(
		const FCirrovaAuthoringSnapshot& Snapshot,
		const int32 AdoptedRevision,
		const TArray<FString>& ConsumerTargets
	)
	{
		FString Text = FString::Printf(TEXT("采用修订：%d\n"), AdoptedRevision);
		const FCirrovaModuleGraphValidationResult Validation =
			ValidateModuleGraphForHost(Snapshot.ModuleGraph, Snapshot.ModuleNodeOverrides);
		Text += FString::Printf(TEXT("图校验：%s（预览编译修订：%llu）\n"),
			Validation.bValid ? TEXT("通过") : TEXT("失败"), Validation.PreviewRevision);
		TMap<int64, FString> ModeTexts;
		TMap<int64, uint32> ClassMasks;
		for (const FCirrovaResolvedModuleMode& Mode : Validation.ResolvedModes)
		{
			ModeTexts.Add(Mode.StableId, Mode.Describe());
			ClassMasks.Add(Mode.StableId, Mode.ClassMask);
		}
		for (const FCirrovaGraphModule& Module : Snapshot.ModuleGraph.Modules)
		{
			FCirrovaResolvedModuleDefinition ModuleResolved;
			const FCirrovaModuleTypeInfo Info = ResolveModuleDefinitionWithOverrides(
				Snapshot.ModuleNodeOverrides, Module, ModuleResolved)
				? BuildModuleTypeInfo(ModuleResolved)
				: BuildModuleTypeInfo(Module.TypeId);
			const FString* ModeText = ModeTexts.Find(Module.StableId);
			Text += FString::Printf(TEXT("模块 %lld（%s）| 执行模式：%s\n"),
				Module.StableId, *Module.TypeId.ToString(),
				ModeText ? **ModeText : TEXT("未解析（图校验失败）"));
			Text += TEXT("  字段可用性：");
			if (Info.Outputs.IsEmpty())
			{
				Text += TEXT("无公开输出字段\n");
			}
			else
			{
				TArray<FString> Fields;
				for (const FCirrovaOutputTypeInfo& Output : Info.Outputs)
				{
					Fields.Add(FString::Printf(TEXT("%s[%s, %s, 连续=%s, 需连接=%s]"),
						*Output.Key.ToString(), *DescribeOutputUnit(Output.Unit), *DescribeSamplePhase(Output.Phase),
						Output.bContinuous ? TEXT("是") : TEXT("否"),
						Output.bRequiresConnection ? TEXT("是") : TEXT("否")));
				}
				Text += FString::Join(Fields, TEXT("; ")) + TEXT("\n");
			}
		}
		TArray<FCirrovaRoleDeclaration> DerivedDeclarations;
		TArray<FCirrovaRoleProviderBinding> DerivedBindings;
		for (const FCirrovaGraphModule& Module : Snapshot.ModuleGraph.Modules)
		{
			if (!Module.bEnabled) { continue; }
			FCirrovaResolvedModuleDefinition Resolved;
			FString ResolveError;
			if (!ResolveSnapshotModuleDefinition(Snapshot, Module, Resolved, ResolveError)) { continue; }
			for (const auto& Slot : Resolved.RoleSlots)
			{
				if (Slot.SlotName.IsNone()) { continue; }
				const FName RoleName = GetEffectiveModuleRoleName(Module, Slot.SlotName);
				FCirrovaRoleDeclaration Declaration;
				Declaration.RoleName = RoleName;
				Declaration.Type = Slot.RoleType;
				DerivedDeclarations.Add(Declaration);
				FCirrovaRoleProviderBinding Binding;
				Binding.RoleName = RoleName;
				Binding.ProviderKind = Slot.RoleType == ECirrovaRoleType::Wheel
					? ECirrovaRoleProviderKind::Wheel
					: ECirrovaRoleProviderKind::Module;
				Binding.StableId = Module.StableId;
				DerivedBindings.Add(Binding);
			}
		}
		TArray<FString> ProviderKeys;
		for (const FCirrovaRoleProviderBinding& Binding : DerivedBindings)
		{
			if (Binding.StableId < 0) { continue; }
			if (Binding.ProviderKind == ECirrovaRoleProviderKind::Wheel)
			{
				ProviderKeys.Add(FString::Printf(TEXT("Wheel.%lld"), Binding.StableId));
			}
			else if (Binding.ProviderKind == ECirrovaRoleProviderKind::Module)
			{
				ProviderKeys.Add(FString::Printf(TEXT("Module.%lld"), Binding.StableId));
			}
		}
		const TArray<FCirrovaRoleLinkInfo> Links = BuildRoleLinks(
			DerivedDeclarations, DerivedBindings,
			ProviderKeys, ConsumerTargets, ConsumerTargets.Num());
		for (const FCirrovaRoleLinkInfo& Link : Links)
		{
			Text += Link.Describe() + TEXT("\n");
		}
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : Validation.Diagnostics)
		{
			Text += Diagnostic.ToText() + TEXT("\n");
		}
		return Text;
	}

	FCirrovaAuthoringSession::FCirrovaAuthoringSession()
	{
		Snapshot.ModuleGraph.AssemblyId = 1;
	}

	void FCirrovaAuthoringSession::InitializeFromSnapshot(const FCirrovaAuthoringSnapshot& InSnapshot)
	{
		Snapshot = InSnapshot;
		if (Snapshot.ModuleGraph.AssemblyId <= 0) { Snapshot.ModuleGraph.AssemblyId = 1; }
		LastDiagnostics.Reset();
		Clipboard = FClipboard();
		ClearHistory();
	}

	void FCirrovaAuthoringSession::InitializeFromDefinition(const UCirrovaVehicleDefinition* Definition)
	{
		InitializeFromSnapshot(CaptureDefinitionSnapshot(Definition));
	}

	void FCirrovaAuthoringSession::InitializeFromDefinitionPreservingClipboard(const UCirrovaVehicleDefinition* Definition)
	{
		FClipboard SavedClipboard = MoveTemp(Clipboard);
		InitializeFromDefinition(Definition);
		Clipboard = MoveTemp(SavedClipboard);
	}

	FCirrovaModuleGraphValidationResult FCirrovaAuthoringSession::ValidateGraph() const
	{
		return ValidateModuleGraphForHost(Snapshot.ModuleGraph, Snapshot.ModuleNodeOverrides);
	}

	FCirrovaDefinitionEditorValidation FCirrovaAuthoringSession::ValidateAll() const
	{
		return ValidateDefinitionForEditor(Snapshot);
	}

	int64 FCirrovaAuthoringSession::NextNodeId() const
	{
		int64 MaxId = 0;
		for (const FCirrovaGraphSource& Source : Snapshot.ModuleGraph.Sources) { MaxId = FMath::Max(MaxId, Source.StableId); }
		for (const FCirrovaGraphModule& Module : Snapshot.ModuleGraph.Modules) { MaxId = FMath::Max(MaxId, Module.StableId); }
		return MaxId + 1;
	}

	int64 FCirrovaAuthoringSession::NextEdgeId() const
	{
		int64 MaxId = 0;
		for (const FCirrovaGraphEdge& Edge : Snapshot.ModuleGraph.Edges) { MaxId = FMath::Max(MaxId, Edge.StableId); }
		return MaxId + 1;
	}

	bool FCirrovaAuthoringSession::NodeExists(const int64 NodeId) const
	{
		if (Snapshot.ModuleGraph.Sources.ContainsByPredicate([NodeId](const FCirrovaGraphSource& S) { return S.StableId == NodeId; })) { return true; }
		return Snapshot.ModuleGraph.Modules.ContainsByPredicate([NodeId](const FCirrovaGraphModule& M) { return M.StableId == NodeId; });
	}

	void FCirrovaAuthoringSession::RemoveEdgesForNode(const int64 NodeId)
	{
		Snapshot.ModuleGraph.Edges.RemoveAll([NodeId](const FCirrovaGraphEdge& Edge)
		{
			return Edge.Source.NodeId == NodeId || Edge.Target.NodeId == NodeId;
		});
	}

	bool FCirrovaAuthoringSession::ValidateCurrentOrCandidate(
		const FCirrovaAuthoringSnapshot& Candidate,
		FCirrovaModuleGraphValidationResult& OutValidation
	) const
	{
		OutValidation = ValidateModuleGraphForHost(Candidate.ModuleGraph, Candidate.ModuleNodeOverrides);
		TArray<FCirrovaAuthoringDiagnostic> ExtensionDiagnostics;
		ValidateSnapshotExtensions(Candidate, ExtensionDiagnostics);
		if (!ExtensionDiagnostics.IsEmpty())
		{
			OutValidation.Diagnostics.Append(MoveTemp(ExtensionDiagnostics));
			if (Diagnostics::HasError(OutValidation.Diagnostics))
			{
				OutValidation.bValid = false;
			}
		}
		return OutValidation.bValid;
	}

	bool FCirrovaAuthoringSession::CommitCandidate(
		const FCirrovaAuthoringSnapshot& Candidate,
		const bool bRequireValid
	)
	{
		FCirrovaModuleGraphValidationResult Validation;
		if (bRequireValid && !ValidateCurrentOrCandidate(Candidate, Validation))
		{
			LastDiagnostics = Validation.Diagnostics;
			return false;
		}
		if (bTrackHistory)
		{
			UndoStack.Add(Snapshot);
			if (UndoStack.Num() > 64) { UndoStack.RemoveAt(0); }
			RedoStack.Reset();
		}
		Snapshot = Candidate;
		if (Snapshot.ModuleGraph.AssemblyId <= 0) { Snapshot.ModuleGraph.AssemblyId = 1; }
		LastDiagnostics = bRequireValid ? Validation.Diagnostics : TArray<FCirrovaAuthoringDiagnostic>();
		return true;
	}

	void FCirrovaAuthoringSession::SetDiagnosticsFromValidation(const FCirrovaModuleGraphValidationResult& Validation)
	{
		LastDiagnostics = Validation.Diagnostics;
	}

	bool FCirrovaAuthoringSession::CreateSource(const FName Channel, const int64 PreferredId, int64* OutCreatedId)
	{
		if (OutCreatedId) { *OutCreatedId = 0; }
		if (Channel.IsNone())
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.SourceInvalid")), TEXT("输入源通道名不能为空。")) };
			return false;
		}
		if (Snapshot.ModuleGraph.Sources.ContainsByPredicate([Channel](const FCirrovaGraphSource& Source) { return Source.Channel == Channel; }))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.SourceInvalid")), TEXT("输入源通道名已存在。")) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphSource& Source = Candidate.ModuleGraph.Sources.AddDefaulted_GetRef();
		Source.StableId = PreferredId > 0 ? PreferredId : Snapshot.ModuleGraph.Modules.Num() + Snapshot.ModuleGraph.Sources.Num() + 1;
		if (NodeExists(Source.StableId) || Candidate.ModuleGraph.Sources.ContainsByPredicate([&Source](const FCirrovaGraphSource& S) { return S.StableId == Source.StableId && &S != &Source; }))
		{
			Source.StableId = FMath::Max(NextNodeId(), Source.StableId + 1);
		}
		Source.Channel = Channel;
		if (!CommitCandidate(Candidate, false)) { return false; }
		if (OutCreatedId) { *OutCreatedId = Source.StableId; }
		return true;
	}

	bool FCirrovaAuthoringSession::CreateModule(
		const FName TypeId,
		const int64 PreferredId,
		const FTransform& LocalTransform,
		int64* OutCreatedId
	)
	{
		if (OutCreatedId) { *OutCreatedId = 0; }
		FCirrovaResolvedModuleDefinition Resolved;
		if (!FCirrovaModuleCatalog::Get().ResolveByTypeId(TypeId, Resolved))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.UnknownType")),
				FString::Printf(TEXT("模块类型 %s 未注册。"), *TypeId.ToString())) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphModule& Module = Candidate.ModuleGraph.Modules.AddDefaulted_GetRef();
		Module.StableId = PreferredId > 0 ? PreferredId : FMath::Max(NextNodeId(), 1LL);
		if (NodeExists(Module.StableId) || Candidate.ModuleGraph.Modules.ContainsByPredicate([&Module](const FCirrovaGraphModule& M) { return M.StableId == Module.StableId && &M != &Module; }))
		{
			Module.StableId = FMath::Max(NextNodeId(), Module.StableId + 1);
		}
		Module.TypeId = TypeId;
		Module.bEnabled = true;
		Module.LocalTransform = LocalTransform;
		if (!CommitCandidate(Candidate, false)) { return false; }
		if (OutCreatedId) { *OutCreatedId = Module.StableId; }
		return true;
	}

	bool FCirrovaAuthoringSession::CreateEdge(
		const int64 SourceNodeId,
		const FName SourcePort,
		const int64 TargetNodeId,
		const FName TargetPort,
		const int64 PreferredId,
		int64* OutCreatedId
	)
	{
		if (OutCreatedId) { *OutCreatedId = 0; }
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphEdge& Edge = Candidate.ModuleGraph.Edges.AddDefaulted_GetRef();
		Edge.StableId = PreferredId > 0 ? PreferredId : NextEdgeId();
		if (Candidate.ModuleGraph.Edges.ContainsByPredicate([&Edge](const FCirrovaGraphEdge& E) { return E.StableId == Edge.StableId && &E != &Edge; }))
		{
			Edge.StableId = NextEdgeId() + 1;
		}
		Edge.Source.NodeId = SourceNodeId;
		Edge.Source.Port = SourcePort.IsNone() ? CirrovaModuleGraph::SourcePort : SourcePort;
		Edge.Target.NodeId = TargetNodeId;
		Edge.Target.Port = TargetPort;
		if (!CommitCandidate(Candidate, true)) { return false; }
		if (OutCreatedId) { *OutCreatedId = Edge.StableId; }
		return true;
	}

	bool FCirrovaAuthoringSession::DeleteNode(const int64 NodeId)
	{
		if (!NodeExists(NodeId)) { return false; }
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		Candidate.ModuleGraph.Sources.RemoveAll([NodeId](const FCirrovaGraphSource& S) { return S.StableId == NodeId; });
		Candidate.ModuleGraph.Modules.RemoveAll([NodeId](const FCirrovaGraphModule& M) { return M.StableId == NodeId; });
		Candidate.ModuleGraph.Edges.RemoveAll([NodeId](const FCirrovaGraphEdge& E) { return E.Source.NodeId == NodeId || E.Target.NodeId == NodeId; });
		Candidate.ModuleNodeOverrides.RemoveAll([NodeId](const FCirrovaModuleNodeOverride& Override) { return Override.ModuleStableId == NodeId; });
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::DeleteEdge(const int64 EdgeId)
	{
		if (!Snapshot.ModuleGraph.Edges.ContainsByPredicate([EdgeId](const FCirrovaGraphEdge& E) { return E.StableId == EdgeId; })) { return false; }
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		Candidate.ModuleGraph.Edges.RemoveAll([EdgeId](const FCirrovaGraphEdge& E) { return E.StableId == EdgeId; });
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::ReconnectEdge(
		const int64 EdgeId,
		const int64 NewSourceNodeId,
		const FName NewSourcePort,
		const int64 NewTargetNodeId,
		const FName NewTargetPort
	)
	{
		const int32 EdgeIndex = Snapshot.ModuleGraph.Edges.IndexOfByPredicate([EdgeId](const FCirrovaGraphEdge& E) { return E.StableId == EdgeId; });
		if (EdgeIndex == INDEX_NONE) { return false; }
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphEdge& Edge = Candidate.ModuleGraph.Edges[EdgeIndex];
		Edge.Source.NodeId = NewSourceNodeId;
		Edge.Source.Port = NewSourcePort;
		Edge.Target.NodeId = NewTargetNodeId;
		Edge.Target.Port = NewTargetPort;
		return CommitCandidate(Candidate, true);
	}

	bool FCirrovaAuthoringSession::SetSourceChannel(const int64 SourceId, const FName Channel)
	{
		const int32 SourceIndex = Snapshot.ModuleGraph.Sources.IndexOfByPredicate(
			[SourceId](const FCirrovaGraphSource& Source) { return Source.StableId == SourceId; });
		if (SourceIndex == INDEX_NONE)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.SourceNotFound")),
				FString::Printf(TEXT("输入源节点 %lld 不存在。"), SourceId)) };
			return false;
		}
		if (Channel.IsNone())
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.SourceInvalid")), TEXT("输入源通道名不能为空。")) };
			return false;
		}
		if (Snapshot.ModuleGraph.Sources.ContainsByPredicate([SourceId, Channel](const FCirrovaGraphSource& Source)
		{
			return Source.StableId != SourceId && Source.Channel == Channel;
		}))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.SourceInvalid")), TEXT("输入源通道名已存在。")) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		Candidate.ModuleGraph.Sources[SourceIndex].Channel = Channel;
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetModuleEnabled(const int64 ModuleId, const bool bEnabled)
	{
		const int32 ModuleIndex = Snapshot.ModuleGraph.Modules.IndexOfByPredicate(
			[ModuleId](const FCirrovaGraphModule& Module) { return Module.StableId == ModuleId; });
		if (ModuleIndex == INDEX_NONE)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId)) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		Candidate.ModuleGraph.Modules[ModuleIndex].bEnabled = bEnabled;
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetModuleTransform(const int64 ModuleId, const FTransform& LocalTransform)
	{
		const int32 ModuleIndex = Snapshot.ModuleGraph.Modules.IndexOfByPredicate(
			[ModuleId](const FCirrovaGraphModule& Module) { return Module.StableId == ModuleId; });
		if (ModuleIndex == INDEX_NONE)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId)) };
			return false;
		}
		if (!IsFiniteAuthoringTransform(LocalTransform))
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.TransformInvalid")),
				TEXT("模块本地变换包含非有限分量。"));
			Diagnostic.NodeId = ModuleId;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		Candidate.ModuleGraph.Modules[ModuleIndex].LocalTransform = LocalTransform;
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetModuleParameter(const int64 ModuleId, const FName Parameter, const float Value)
	{
		return SetModuleTypedParameter(ModuleId, Parameter, FCirrovaParameterValue(Value));
	}

	bool FCirrovaAuthoringSession::SetModuleTypedParameter(
		const int64 ModuleId,
		const FName Parameter,
		const FCirrovaParameterValue& Value
	)
	{
		const int32 ModuleIndex = FindModuleIndex(Snapshot.ModuleGraph, ModuleId);
		if (ModuleIndex == INDEX_NONE)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId)) };
			return false;
		}
		const FCirrovaGraphModule& Module = Snapshot.ModuleGraph.Modules[ModuleIndex];
		if (Parameter.IsNone() || !Value.IsFinite())
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.ParameterInvalid")),
				TEXT("模块参数名无效或参数值非有限。"));
			Diagnostic.NodeId = ModuleId;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		FCirrovaResolvedModuleDefinition Resolved;
		FString ResolveError;
		const FCirrovaModuleNodeOverride* NodeOverride = Snapshot.ModuleNodeOverrides.FindByPredicate(
			[ModuleId](const FCirrovaModuleNodeOverride& Candidate)
			{
				return Candidate.ModuleStableId == ModuleId;
			});
		const bool bHasExplicitDefinition = NodeOverride
			&& (!NodeOverride->Definition.AssetPath.IsNull() || !NodeOverride->Definition.ClassPath.IsNull());
		const bool bResolved = bHasExplicitDefinition
			? FCirrovaModuleCatalog::Get().ResolveEffectiveDefinition(
				NodeOverride->Definition, Module.TypeId, Resolved, &ResolveError)
			: FCirrovaModuleCatalog::Get().ResolveByTypeId(Module.TypeId, Resolved, &ResolveError);
		if (!bResolved)
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.ParameterInvalid")),
				ResolveError.IsEmpty()
					? FString::Printf(TEXT("模块类型 %s 无法解析定义。"), *Module.TypeId.ToString())
					: ResolveError);
			Diagnostic.NodeId = ModuleId;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		TMap<FName, FCirrovaParameterValue> Merged = Module.Parameters;
		Merged.Add(Parameter, Value);
		FString Error;
		if (!CirrovaModuleDefinitionValidation::ValidateParameterOverrides(Resolved.Parameters, Merged, Error))
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.ParameterInvalid")),
				Error.IsEmpty() ? TEXT("模块参数不符合 schema。") : Error);
			Diagnostic.NodeId = ModuleId;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		Candidate.ModuleGraph.Modules[ModuleIndex].Parameters = MoveTemp(Merged);
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetModuleNodeDefinition(
		const int64 ModuleId,
		const FCirrovaModuleDefinitionRef& Definition
	)
	{
		const int32 ModuleIndex = FindModuleIndex(Snapshot.ModuleGraph, ModuleId);
		if (ModuleIndex == INDEX_NONE)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId)) };
			return false;
		}
		const FName ModuleTypeId = Snapshot.ModuleGraph.Modules[ModuleIndex].TypeId;
		const bool bHasDefinitionRef = !Definition.AssetPath.IsNull() || !Definition.ClassPath.IsNull();
		FCirrovaResolvedModuleDefinition Resolved;
		if (bHasDefinitionRef)
		{
			FString ResolveError;
			if (!FCirrovaModuleCatalog::Get().ResolveEffectiveDefinition(Definition, ModuleTypeId, Resolved, &ResolveError))
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.DefinitionMissing")),
					ResolveError.IsEmpty() ? TEXT("模块节点覆盖定义无法解析。") : ResolveError);
				Diagnostic.NodeId = ModuleId;
				LastDiagnostics = { Diagnostic };
				return false;
			}
			if (Resolved.TypeId != ModuleTypeId)
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.DefinitionTypeMismatch")),
					FString::Printf(TEXT("模块 %lld 的类型 %s 与覆盖定义类型 %s 不一致。"),
						ModuleId, *ModuleTypeId.ToString(), *Resolved.TypeId.ToString()));
				Diagnostic.NodeId = ModuleId;
				Diagnostic.Expected = ModuleTypeId.ToString();
				Diagnostic.Actual = Resolved.TypeId.ToString();
				LastDiagnostics = { Diagnostic };
				return false;
			}
			FString ParameterError;
			if (!CirrovaModuleDefinitionValidation::ValidateParameterOverrides(
				Resolved.Parameters, Snapshot.ModuleGraph.Modules[ModuleIndex].Parameters, ParameterError))
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.ParameterInvalid")),
					ParameterError.IsEmpty() ? TEXT("模块参数不符合覆盖定义 schema。") : ParameterError);
				Diagnostic.NodeId = ModuleId;
				LastDiagnostics = { Diagnostic };
				return false;
			}
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		int32 OverrideIndex = Candidate.ModuleNodeOverrides.IndexOfByPredicate(
			[ModuleId](const FCirrovaModuleNodeOverride& Entry) { return Entry.ModuleStableId == ModuleId; });
		if (OverrideIndex == INDEX_NONE)
		{
			FCirrovaModuleNodeOverride& Entry = Candidate.ModuleNodeOverrides.AddDefaulted_GetRef();
			Entry.ModuleStableId = ModuleId;
			OverrideIndex = Candidate.ModuleNodeOverrides.Num() - 1;
		}
		Candidate.ModuleNodeOverrides[OverrideIndex].Definition = Definition;
		RemoveEmptyModuleNodeOverride(Candidate.ModuleNodeOverrides, OverrideIndex);
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetModuleRoleName(
		const int64 ModuleId,
		const FName SlotName,
		const FName RoleName
	)
	{
		const int32 ModuleIndex = FindModuleIndex(Snapshot.ModuleGraph, ModuleId);
		if (ModuleIndex == INDEX_NONE)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId)) };
			return false;
		}
		if (!IsValidControlName(SlotName))
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Role.SlotInvalid")),
				FString::Printf(TEXT("模块 %lld 的角色槽名 %s 无效。"), ModuleId, *SlotName.ToString()));
			Diagnostic.NodeId = ModuleId;
			Diagnostic.Expected = TEXT("模块定义声明的角色槽名");
			Diagnostic.Actual = SlotName.ToString();
			LastDiagnostics = { Diagnostic };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphModule& Module = Candidate.ModuleGraph.Modules[ModuleIndex];
		const int32 BindingIndex = Module.RoleBindings.IndexOfByPredicate(
			[SlotName](const FCirrovaModuleRoleBinding& Binding) { return Binding.SlotName == SlotName; });
		if (RoleName.IsNone())
		{
			if (BindingIndex == INDEX_NONE)
			{
				LastDiagnostics.Reset();
				return true;
			}
			Module.RoleBindings.RemoveAt(BindingIndex);
			return CommitCandidate(Candidate, false);
		}
		if (BindingIndex != INDEX_NONE && Module.RoleBindings[BindingIndex].RoleName == RoleName)
		{
			LastDiagnostics.Reset();
			return true;
		}
		if (!IsValidControlName(RoleName))
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Role.NameInvalid")),
				FString::Printf(TEXT("模块 %lld 的角色名 %s 无效。"), ModuleId, *RoleName.ToString()));
			Diagnostic.NodeId = ModuleId;
			Diagnostic.RoleName = RoleName;
			Diagnostic.Expected = TEXT("非空、无空白且唯一的角色名");
			Diagnostic.Actual = RoleName.ToString();
			LastDiagnostics = { Diagnostic };
			return false;
		}
		FCirrovaResolvedModuleDefinition Resolved;
		FString ResolveError;
		if (!ResolveSnapshotModuleDefinition(Snapshot, Snapshot.ModuleGraph.Modules[ModuleIndex], Resolved, ResolveError))
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.DefinitionMissing")),
				ResolveError.IsEmpty()
					? FString::Printf(TEXT("模块类型 %s 无法解析定义。"), *Snapshot.ModuleGraph.Modules[ModuleIndex].TypeId.ToString())
					: ResolveError);
			Diagnostic.NodeId = ModuleId;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		bool bSlotExists = false;
		for (const auto& Slot : Resolved.RoleSlots)
		{
			if (Slot.SlotName == SlotName) { bSlotExists = true; break; }
		}
		if (!bSlotExists)
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Role.SlotUnknown")),
				FString::Printf(TEXT("模块 %lld 的角色槽 %s 不在定义角色槽中。"), ModuleId, *SlotName.ToString()));
			Diagnostic.NodeId = ModuleId;
			Diagnostic.RoleName = RoleName;
			Diagnostic.Expected = TEXT("模块定义声明的角色槽");
			Diagnostic.Actual = SlotName.ToString();
			LastDiagnostics = { Diagnostic };
			return false;
		}
		if (BindingIndex != INDEX_NONE)
		{
			Module.RoleBindings[BindingIndex].RoleName = RoleName;
		}
		else
		{
			FCirrovaModuleRoleBinding& Binding = Module.RoleBindings.AddDefaulted_GetRef();
			Binding.SlotName = SlotName;
			Binding.RoleName = RoleName;
		}
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetModuleBehaviorOverride(
		const int64 ModuleId,
		const FCirrovaModuleBehaviorOverride& Override
	)
	{
		if (ModuleId <= 0 || FindModuleIndex(Snapshot.ModuleGraph, ModuleId) == INDEX_NONE)
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在，无法设置行为覆盖。"), ModuleId));
			Diagnostic.NodeId = ModuleId;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		if (Override.BehaviorId.IsNone())
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.OverrideInvalid")),
				TEXT("行为覆盖的 BehaviorId 不能为空。"));
			Diagnostic.NodeId = ModuleId;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		int32 EntryIndex = Candidate.ModuleNodeOverrides.IndexOfByPredicate(
			[ModuleId](const FCirrovaModuleNodeOverride& Entry) { return Entry.ModuleStableId == ModuleId; });
		if (EntryIndex == INDEX_NONE)
		{
			FCirrovaModuleNodeOverride& Entry = Candidate.ModuleNodeOverrides.AddDefaulted_GetRef();
			Entry.ModuleStableId = ModuleId;
			EntryIndex = Candidate.ModuleNodeOverrides.Num() - 1;
		}
		TArray<FCirrovaModuleBehaviorOverride>& List = Candidate.ModuleNodeOverrides[EntryIndex].BehaviorOverrides;
		const int32 Existing = List.IndexOfByPredicate(
			[&Override](const FCirrovaModuleBehaviorOverride& Item) { return Item.BehaviorId == Override.BehaviorId; });
		if (Existing != INDEX_NONE) { List[Existing] = Override; }
		else { List.Add(Override); }
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::RemoveModuleBehaviorOverride(const int64 ModuleId, const FName BehaviorId)
	{
		if (ModuleId <= 0 || FindModuleIndex(Snapshot.ModuleGraph, ModuleId) == INDEX_NONE)
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在，无法移除行为覆盖。"), ModuleId));
			Diagnostic.NodeId = ModuleId;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		const int32 EntryIndex = Candidate.ModuleNodeOverrides.IndexOfByPredicate(
			[ModuleId](const FCirrovaModuleNodeOverride& Entry) { return Entry.ModuleStableId == ModuleId; });
		if (EntryIndex == INDEX_NONE)
		{
			LastDiagnostics.Reset();
			return true;
		}
		TArray<FCirrovaModuleBehaviorOverride>& List = Candidate.ModuleNodeOverrides[EntryIndex].BehaviorOverrides;
		const int32 Removed = List.RemoveAll(
			[BehaviorId](const FCirrovaModuleBehaviorOverride& Item) { return Item.BehaviorId == BehaviorId; });
		if (Removed == 0)
		{
			LastDiagnostics.Reset();
			return true;
		}
		RemoveEmptyModuleNodeOverride(Candidate.ModuleNodeOverrides, EntryIndex);
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetModulePresentationOverride(
		const int64 ModuleId,
		const FCirrovaPresentationRuleOverride& Override
	)
	{
		if (ModuleId <= 0 || FindModuleIndex(Snapshot.ModuleGraph, ModuleId) == INDEX_NONE)
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在，无法设置表现覆盖。"), ModuleId));
			Diagnostic.NodeId = ModuleId;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		if (Override.RuleId.IsNone())
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.OverrideInvalid")),
				TEXT("表现覆盖的 RuleId 不能为空。"));
			Diagnostic.NodeId = ModuleId;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		int32 EntryIndex = Candidate.ModuleNodeOverrides.IndexOfByPredicate(
			[ModuleId](const FCirrovaModuleNodeOverride& Entry) { return Entry.ModuleStableId == ModuleId; });
		if (EntryIndex == INDEX_NONE)
		{
			FCirrovaModuleNodeOverride& Entry = Candidate.ModuleNodeOverrides.AddDefaulted_GetRef();
			Entry.ModuleStableId = ModuleId;
			EntryIndex = Candidate.ModuleNodeOverrides.Num() - 1;
		}
		TArray<FCirrovaPresentationRuleOverride>& List = Candidate.ModuleNodeOverrides[EntryIndex].PresentationOverrides;
		const int32 Existing = List.IndexOfByPredicate(
			[&Override](const FCirrovaPresentationRuleOverride& Item) { return Item.RuleId == Override.RuleId; });
		if (Existing != INDEX_NONE) { List[Existing] = Override; }
		else { List.Add(Override); }
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::RemoveModulePresentationOverride(const int64 ModuleId, const FName RuleId)
	{
		if (ModuleId <= 0 || FindModuleIndex(Snapshot.ModuleGraph, ModuleId) == INDEX_NONE)
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在，无法移除表现覆盖。"), ModuleId));
			Diagnostic.NodeId = ModuleId;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		const int32 EntryIndex = Candidate.ModuleNodeOverrides.IndexOfByPredicate(
			[ModuleId](const FCirrovaModuleNodeOverride& Entry) { return Entry.ModuleStableId == ModuleId; });
		if (EntryIndex == INDEX_NONE)
		{
			LastDiagnostics.Reset();
			return true;
		}
		TArray<FCirrovaPresentationRuleOverride>& List = Candidate.ModuleNodeOverrides[EntryIndex].PresentationOverrides;
		const int32 Removed = List.RemoveAll(
			[RuleId](const FCirrovaPresentationRuleOverride& Item) { return Item.RuleId == RuleId; });
		if (Removed == 0)
		{
			LastDiagnostics.Reset();
			return true;
		}
		RemoveEmptyModuleNodeOverride(Candidate.ModuleNodeOverrides, EntryIndex);
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetInputContract(const TArray<FCirrovaInputContractEntry>& Entries)
	{
		TArray<FCirrovaAuthoringDiagnostic> ContractDiagnostics;
		ValidateInputContractEntries(Entries, ContractDiagnostics);
		if (Diagnostics::HasError(ContractDiagnostics))
		{
			LastDiagnostics = MoveTemp(ContractDiagnostics);
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		Candidate.InputContract = Entries;
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::AddInputContractEntry(const FCirrovaInputContractEntry& Entry)
	{
		TArray<FCirrovaInputContractEntry> Entries = Snapshot.InputContract;
		Entries.Add(Entry);
		TArray<FCirrovaAuthoringDiagnostic> ContractDiagnostics;
		ValidateInputContractEntries(Entries, ContractDiagnostics);
		if (Diagnostics::HasError(ContractDiagnostics))
		{
			LastDiagnostics = MoveTemp(ContractDiagnostics);
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		Candidate.InputContract = MoveTemp(Entries);
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::RemoveInputContractEntry(const FName Name)
	{
		const int32 EntryIndex = Snapshot.InputContract.IndexOfByPredicate(
			[Name](const FCirrovaInputContractEntry& Entry) { return Entry.Name == Name; });
		if (EntryIndex == INDEX_NONE)
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("InputContract.InvalidEntry")),
				FString::Printf(TEXT("输入契约条目 %s 不存在。"), *Name.ToString()));
			Diagnostic.ChannelName = Name;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		Candidate.InputContract.RemoveAt(EntryIndex);
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::RenameInputContractEntry(const FName OldName, const FName NewName)
	{
		if (!IsValidControlName(NewName))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("InputContract.InvalidEntry")),
				TEXT("新契约名无效或包含空白字符。")) };
			return false;
		}
		const int32 EntryIndex = Snapshot.InputContract.IndexOfByPredicate(
			[OldName](const FCirrovaInputContractEntry& Entry) { return Entry.Name == OldName; });
		if (EntryIndex == INDEX_NONE)
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("InputContract.InvalidEntry")),
				FString::Printf(TEXT("输入契约条目 %s 不存在。"), *OldName.ToString()));
			Diagnostic.ChannelName = OldName;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		if (OldName == NewName)
		{
			LastDiagnostics.Reset();
			return true;
		}
		if (Snapshot.InputContract.ContainsByPredicate(
			[NewName](const FCirrovaInputContractEntry& Entry) { return Entry.Name == NewName; }))
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("InputContract.DuplicateName")),
				FString::Printf(TEXT("输入契约条目 %s 已存在。"), *NewName.ToString()));
			Diagnostic.ChannelName = NewName;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		return RenameChannelInternal(OldName, NewName);
	}

	bool FCirrovaAuthoringSession::ResetModuleParameter(const int64 ModuleId, const FName Parameter)
	{
		const int32 ModuleIndex = Snapshot.ModuleGraph.Modules.IndexOfByPredicate(
			[ModuleId](const FCirrovaGraphModule& Module) { return Module.StableId == ModuleId; });
		if (ModuleIndex == INDEX_NONE)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId)) };
			return false;
		}
		if (!Snapshot.ModuleGraph.Modules[ModuleIndex].Parameters.Contains(Parameter))
		{
			LastDiagnostics.Reset();
			return true;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		Candidate.ModuleGraph.Modules[ModuleIndex].Parameters.Remove(Parameter);
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::CopyNodes(const TArray<int64>& NodeIds)
	{
		FClipboard NewClipboard;
		for (const int64 NodeId : NodeIds)
		{
			FCopiedNode Copied;
			Copied.OldId = NodeId;
			if (const FCirrovaGraphSource* Source = Snapshot.ModuleGraph.Sources.FindByPredicate([NodeId](const FCirrovaGraphSource& S) { return S.StableId == NodeId; }))
			{
				Copied.NodeKind = 0;
				Copied.SourceIndex = NewClipboard.Sources.Num();
				NewClipboard.Sources.Add(*Source);
				NewClipboard.OriginalIds.Add(NodeId);
				NewClipboard.Nodes.Add(Copied);
				continue;
			}

			if (const FCirrovaGraphModule* Module = Snapshot.ModuleGraph.Modules.FindByPredicate([NodeId](const FCirrovaGraphModule& M) { return M.StableId == NodeId; }))
			{
				Copied.NodeKind = 2;
				Copied.ModuleIndex = NewClipboard.Modules.Num();
				NewClipboard.Modules.Add(*Module);
				NewClipboard.OriginalIds.Add(NodeId);
				NewClipboard.Nodes.Add(Copied);
			}
		}
		if (NewClipboard.Nodes.IsEmpty()) { return false; }
		TSet<int64> IdSet;
		for (const int64 Id : NodeIds) { IdSet.Add(Id); }
		for (const FCirrovaGraphEdge& Edge : Snapshot.ModuleGraph.Edges)
		{
			if (IdSet.Contains(Edge.Source.NodeId) && IdSet.Contains(Edge.Target.NodeId))
			{
				NewClipboard.Edges.Add(Edge);
			}
		}
		Clipboard = MoveTemp(NewClipboard);
		return true;
	}

	TArray<int64> FCirrovaAuthoringSession::PasteClipboard()
	{
		TArray<int64> CreatedIds;
		if (Clipboard.Nodes.IsEmpty()) { return CreatedIds; }
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		if (Candidate.ModuleGraph.AssemblyId <= 0) { Candidate.ModuleGraph.AssemblyId = 1; }
		int64 MaxId = 0;
		for (const FCirrovaGraphSource& S : Candidate.ModuleGraph.Sources) { MaxId = FMath::Max(MaxId, S.StableId); }
		for (const FCirrovaGraphModule& M : Candidate.ModuleGraph.Modules) { MaxId = FMath::Max(MaxId, M.StableId); }
		int64 NextNode = MaxId + 1;
		int64 MaxEdge = 0;
		for (const FCirrovaGraphEdge& E : Candidate.ModuleGraph.Edges) { MaxEdge = FMath::Max(MaxEdge, E.StableId); }
		int64 NextEdge = MaxEdge + 1;
		TMap<int64, int64> OldToNew;
		for (const FCopiedNode& Copied : Clipboard.Nodes)
		{
			if (Copied.NodeKind == 0 && Clipboard.Sources.IsValidIndex(Copied.SourceIndex))
			{
				FCirrovaGraphSource Source = Clipboard.Sources[Copied.SourceIndex];
				const int64 OldId = Source.StableId;
				if (const FCirrovaGraphSource* Existing = Candidate.ModuleGraph.Sources.FindByPredicate([&](const FCirrovaGraphSource& S) { return S.Channel == Source.Channel; }))
				{
					OldToNew.Add(OldId, Existing->StableId);
					continue;
				}
				Source.StableId = NextNode++;
				OldToNew.Add(OldId, Source.StableId);
				Candidate.ModuleGraph.Sources.Add(Source);
				CreatedIds.Add(Source.StableId);
			}

			else if (Copied.NodeKind == 2 && Clipboard.Modules.IsValidIndex(Copied.ModuleIndex))
			{
				FCirrovaGraphModule Module = Clipboard.Modules[Copied.ModuleIndex];
				const int64 OldId = Module.StableId;
				Module.StableId = NextNode++;
				OldToNew.Add(OldId, Module.StableId);
				Candidate.ModuleGraph.Modules.Add(Module);
				CreatedIds.Add(Module.StableId);
			}
		}
		for (const FCirrovaGraphEdge& SourceEdge : Clipboard.Edges)
		{
			const int64* NewSource = OldToNew.Find(SourceEdge.Source.NodeId);
			const int64* NewTarget = OldToNew.Find(SourceEdge.Target.NodeId);
			if (!NewSource || !NewTarget) { continue; }
			FCirrovaGraphEdge Edge = SourceEdge;
			Edge.StableId = NextEdge++;
			Edge.Source.NodeId = *NewSource;
			Edge.Target.NodeId = *NewTarget;
			Candidate.ModuleGraph.Edges.Add(Edge);
		}
		if (!CommitCandidate(Candidate, true))
		{
			return TArray<int64>();
		}
		return CreatedIds;
	}

	bool FCirrovaAuthoringSession::RenameChannel(const FName OldChannel, const FName NewChannel)
	{
		return RenameChannelInternal(OldChannel, NewChannel);
	}

	bool FCirrovaAuthoringSession::RenameChannelInternal(const FName OldChannel, const FName NewChannel)
	{
		if (OldChannel.IsNone() || !IsValidControlName(NewChannel))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Channel.Invalid")),
				TEXT("通道名无效或包含空白字符。")) };
			return false;
		}
		if (OldChannel == NewChannel)
		{
			LastDiagnostics.Reset();
			return true;
		}
		const bool bDuplicate = Snapshot.ModuleGraph.Sources.ContainsByPredicate([NewChannel](const FCirrovaGraphSource& Source)
		{
			return Source.Channel == NewChannel;
		})
			|| Snapshot.InputContract.ContainsByPredicate([NewChannel](const FCirrovaInputContractEntry& Entry)
			{
				return Entry.Name == NewChannel;
			});
		if (bDuplicate)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Channel.Duplicate")),
				FString::Printf(TEXT("通道 %s 已存在。"), *NewChannel.ToString())) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		const int32 RenamedCount = RenameChannelReferences(Candidate, OldChannel, NewChannel);
		if (RenamedCount == 0)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Channel.NotFound")),
				FString::Printf(TEXT("通道 %s 不存在。"), *OldChannel.ToString())) };
			return false;
		}
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::Undo()
	{
		if (!bTrackHistory || UndoStack.IsEmpty()) { return false; }
		RedoStack.Add(Snapshot);
		Snapshot = UndoStack.Pop();
		LastDiagnostics.Reset();
		return true;
	}

	bool FCirrovaAuthoringSession::Redo()
	{
		if (!bTrackHistory || RedoStack.IsEmpty()) { return false; }
		UndoStack.Add(Snapshot);
		Snapshot = RedoStack.Pop();
		LastDiagnostics.Reset();
		return true;
	}

	void FCirrovaAuthoringSession::ClearHistory()
	{
		UndoStack.Reset();
		RedoStack.Reset();
	}

	TArray<FCirrovaConnectionSuggestion> FCirrovaAuthoringSession::SuggestConnections(
		const int64 SourceNodeId,
		const FName SourcePort
	) const
	{
		return SuggestModuleConnections(
			Snapshot.ModuleGraph, SourceNodeId, SourcePort, Snapshot.ModuleNodeOverrides);
	}

	FCirrovaDiagnosticJumpTarget FCirrovaAuthoringSession::ResolveJumpTarget(const FCirrovaAuthoringDiagnostic& Diagnostic) const
	{
		FCirrovaDiagnosticJumpTarget Target;
		if (Diagnostic.NodeId > 0)
		{
			if (Snapshot.ModuleGraph.Sources.ContainsByPredicate([&](const FCirrovaGraphSource& S) { return S.StableId == Diagnostic.NodeId; }))
			{
				Target.bResolved = true; Target.FocusKind = FName(TEXT("SourceNode")); Target.GraphKind = FName(TEXT("ModuleGraph")); Target.NodeId = Diagnostic.NodeId;
				Target.PortName = Diagnostic.PortName;
				Target.Label = FString::Printf(TEXT("模块图输入源节点 %lld"), Diagnostic.NodeId);
				return Target;
			}
			if (const FCirrovaGraphModule* Module = Snapshot.ModuleGraph.Modules.FindByPredicate(
				[&](const FCirrovaGraphModule& M) { return M.StableId == Diagnostic.NodeId; }))
			{
				Target.bResolved = true; Target.FocusKind = FName(TEXT("ModuleNode")); Target.GraphKind = FName(TEXT("ModuleGraph")); Target.NodeId = Diagnostic.NodeId;
				Target.PortName = Diagnostic.PortName;
				Target.Label = FString::Printf(TEXT("模块节点 %lld（%s）"), Diagnostic.NodeId, *Module->TypeId.ToString());
				return Target;
			}
		}
		if (Diagnostic.EdgeId > 0 && Snapshot.ModuleGraph.Edges.ContainsByPredicate([&](const FCirrovaGraphEdge& E) { return E.StableId == Diagnostic.EdgeId; }))
		{
			Target.bResolved = true; Target.FocusKind = FName(TEXT("Edge")); Target.GraphKind = FName(TEXT("ModuleGraph")); Target.EdgeId = Diagnostic.EdgeId;
			Target.PortName = Diagnostic.PortName;
			Target.Label = FString::Printf(TEXT("模块图边 %lld"), Diagnostic.EdgeId);
			return Target;
		}
		if (!Diagnostic.RoleName.IsNone())
		{
			for (const FCirrovaGraphModule& Module : Snapshot.ModuleGraph.Modules)
			{
				for (const FCirrovaModuleRoleBinding& Binding : Module.RoleBindings)
				{
					if (Binding.RoleName == Diagnostic.RoleName)
					{
						Target.bResolved = true; Target.FocusKind = FName(TEXT("Role")); Target.GraphKind = FName(TEXT("ModuleGraph"));
						Target.NodeId = Module.StableId; Target.RoleName = Diagnostic.RoleName; Target.PortName = Diagnostic.PortName;
						Target.Label = FString::Printf(TEXT("模块 %lld 角色槽 %s（%s）"), Module.StableId, *Binding.SlotName.ToString(), *Diagnostic.RoleName.ToString());
						return Target;
					}
				}
				FCirrovaResolvedModuleDefinition Resolved;
				FString ResolveError;
				if (!ResolveSnapshotModuleDefinition(Snapshot, Module, Resolved, ResolveError)) { continue; }
				for (const auto& Slot : Resolved.RoleSlots)
				{
					if (Slot.SlotName.IsNone() || GetEffectiveModuleRoleName(Module, Slot.SlotName) != Diagnostic.RoleName) { continue; }
					Target.bResolved = true; Target.FocusKind = FName(TEXT("Role")); Target.GraphKind = FName(TEXT("ModuleGraph"));
					Target.NodeId = Module.StableId; Target.RoleName = Diagnostic.RoleName; Target.PortName = Diagnostic.PortName;
					Target.Label = FString::Printf(TEXT("模块 %lld 角色槽 %s（%s）"), Module.StableId, *Slot.SlotName.ToString(), *Diagnostic.RoleName.ToString());
					return Target;
				}
			}
			Target.bResolved = true; Target.FocusKind = FName(TEXT("Role")); Target.GraphKind = FName(TEXT("Role")); Target.RoleName = Diagnostic.RoleName;
			Target.PortName = Diagnostic.PortName;
			Target.Label = FString::Printf(TEXT("角色 %s"), *Diagnostic.RoleName.ToString());
			return Target;
		}
		if (!Diagnostic.ChannelName.IsNone())
		{
			if (Snapshot.ModuleGraph.Sources.ContainsByPredicate(
				[&](const FCirrovaGraphSource& S) { return S.Channel == Diagnostic.ChannelName; }))
			{
				Target.bResolved = true; Target.FocusKind = FName(TEXT("Channel")); Target.GraphKind = FName(TEXT("ModuleGraph")); Target.ChannelName = Diagnostic.ChannelName;
				Target.PortName = Diagnostic.PortName;
				Target.Label = FString::Printf(TEXT("输入源通道 %s"), *Diagnostic.ChannelName.ToString());
				return Target;
			}
			if (Snapshot.InputContract.ContainsByPredicate(
				[&](const FCirrovaInputContractEntry& Entry) { return Entry.Name == Diagnostic.ChannelName; }))
			{
				Target.bResolved = true; Target.FocusKind = FName(TEXT("Channel")); Target.GraphKind = FName(TEXT("InputContract")); Target.ChannelName = Diagnostic.ChannelName;
				Target.PortName = Diagnostic.PortName;
				Target.Label = FString::Printf(TEXT("输入契约条目 %s"), *Diagnostic.ChannelName.ToString());
				return Target;
			}
		}
		return Target;
	}

	FString FCirrovaResolvedModuleMode::Describe() const
	{
		return FString::Printf(TEXT("模块 %lld -> 执行模式 %u（类别掩码 0x%X，%s）"),
			StableId, ModeId, ClassMask, *ExecutionClassText);
	}

	FString FCirrovaModuleGraphValidationResult::Describe() const
	{
		FString Text = FString::Printf(TEXT("模块图校验：%s，预览修订=%llu\n"),
			bValid ? TEXT("通过") : TEXT("失败"), PreviewRevision);
		for (const FCirrovaResolvedModuleMode& Mode : ResolvedModes)
		{
			Text += FString::Printf(TEXT("  %s\n"), *Mode.Describe());
		}
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : Diagnostics)
		{
			Text += Diagnostic.ToText() + TEXT("\n");
		}
		return Text;
	}

	// Cook 前校验与序列化守卫

	namespace
	{
		void CollectForbiddenPropertyPaths(
			const UStruct* Struct,
			const FString& Prefix,
			TSet<const UStruct*>& Visited,
			TArray<FString>& OutPaths
		)
		{
			if (!Struct || Visited.Contains(Struct)) { return; }
			Visited.Add(Struct);
			for (TFieldIterator<FProperty> It(Struct); It; ++It)
			{
				const FProperty* Property = *It;
				const FString Path = Prefix.IsEmpty() ? Property->GetName() : Prefix + TEXT(".") + Property->GetName();
				const FString TypeText = Property->GetCPPType();
				FString Token;
				if (IsForbiddenToken(TypeText, Token) || IsForbiddenToken(Path, Token))
				{
					OutPaths.Add(FString::Printf(TEXT("%s（类型 %s 命中禁用标记 %s）"), *Path, *TypeText, *Token));
				}
				const FStructProperty* StructProperty = CastField<FStructProperty>(Property);
				if (StructProperty)
				{
					CollectForbiddenPropertyPaths(StructProperty->Struct, Path, Visited, OutPaths);
				}
				const FArrayProperty* ArrayProperty = CastField<FArrayProperty>(Property);
				if (ArrayProperty && ArrayProperty->Inner)
				{
					if (const FStructProperty* InnerStruct = CastField<FStructProperty>(ArrayProperty->Inner))
					{
						CollectForbiddenPropertyPaths(InnerStruct->Struct, Path, Visited, OutPaths);
					}
				}
			}
		}
	}

	bool FindForbiddenSerializedProperties(const UStruct* Struct, TArray<FString>& OutPropertyPaths)
	{
		OutPropertyPaths.Reset();
		TSet<const UStruct*> Visited;
		CollectForbiddenPropertyPaths(Struct, FString(), Visited, OutPropertyPaths);
		return OutPropertyPaths.IsEmpty();
	}

	bool ScanForbiddenRuntimeReferences(const FString& Text, TArray<FCirrovaAuthoringDiagnostic>& OutDiagnostics)
	{
		FString Token;
		if (!IsForbiddenToken(Text, Token))
		{
			return true;
		}
		FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(
			FName(TEXT("Cook.ForbiddenRuntimeReference")),
			FString::Printf(TEXT("规范序列化数据包含禁止的运行时/编辑器图节点标记：%s。"), *Token));
		Diagnostic.Expected = TEXT("仅包含可序列化规范字段（模块图/输入契约/定义/参数）");
		Diagnostic.Actual = Token;
		Diagnostic.SuggestedAction = TEXT("从保存数据中移除 PT 指针、运行时句柄或编辑器图节点；只保存稳定 ID 与规范字段");
		OutDiagnostics.Add(MoveTemp(Diagnostic));
		return false;
	}

	FString FCirrovaPreCookReport::Describe() const
	{
		FString Text = FString::Printf(TEXT("Cook 前校验：%s，规范哈希：%llu\n"),
			bPassed ? TEXT("通过") : TEXT("失败"),
			static_cast<unsigned long long>(CanonicalHash));
		for (const FName Category : CheckedCategories)
		{
			Text += FString::Printf(TEXT("  已检查类别：%s\n"), *Category.ToString());
		}
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : Diagnostics)
		{
			Text += Diagnostic.ToText() + TEXT("\n");
		}
		return Text;
	}

	FCirrovaPreCookReport ValidateSnapshotForCook(const FCirrovaPreCookInput& Input)
	{
		FCirrovaPreCookReport Report;
		const auto AddCategory = [&Report](const TCHAR* Category) { Report.CheckedCategories.AddUnique(FName(Category)); };
		const auto AddDiag = [&Report, &Input](FCirrovaAuthoringDiagnostic Diagnostic)
		{
			if (!Input.AssetPath.IsEmpty() && Diagnostic.AssetPath.IsEmpty()) { Diagnostic.AssetPath = Input.AssetPath; }
			Report.Diagnostics.Add(MoveTemp(Diagnostic));
		};

		AddCategory(TEXT("ModuleTypes"));
		const FCirrovaAuthoringSnapshot& Snapshot = Input.Snapshot;
		const CirrovaModuleGraph::FCirrovaModuleValidationResolver ParamResolver =
			MakeValidationResolverWithOverrides(Snapshot.ModuleNodeOverrides);
		for (const FCirrovaGraphModule& Module : Snapshot.ModuleGraph.Modules)
		{
			FString ParamError;
			FCirrovaResolvedModuleDefinition Resolved;
			if (!ResolveModuleDefinitionWithOverrides(Snapshot.ModuleNodeOverrides, Module, Resolved))
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingModuleType")),
					FString::Printf(TEXT("模块 %lld 引用的插件类型 %s 缺失或未注册。"),
						Module.StableId, *Module.TypeId.ToString()));
				Diagnostic.NodeId = Module.StableId;
				Diagnostic.Expected = TEXT("已注册模块类型（含插件/项目扩展类型）");
				Diagnostic.Actual = Module.TypeId.ToString();
				Diagnostic.SuggestedAction = TEXT("启用提供该模块类型的插件/模块，或从模块图中替换/移除该模块");
				AddDiag(MoveTemp(Diagnostic));
			}
			else if (ParamResolver.ValidateNodeParameters.IsSet()
				&& !ParamResolver.ValidateNodeParameters(Module.StableId, Module.TypeId, Module.Parameters, ParamError))
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.ModuleParameterInvalid")),
					FString::Printf(TEXT("模块 %lld（%s）参数非法：%s"),
						Module.StableId, *Module.TypeId.ToString(), *ParamError));
				Diagnostic.NodeId = Module.StableId;
				Diagnostic.Expected = TEXT("符合模块参数 schema 的有限值");
				Diagnostic.Actual = ParamError;
				Diagnostic.SuggestedAction = TEXT("修正参数或使用模块参数默认值");
				AddDiag(MoveTemp(Diagnostic));
			}
		}

		AddCategory(TEXT("ModuleGraph"));
		const FCirrovaModuleGraphValidationResult GraphValidation =
			ValidateModuleGraphForHost(Snapshot.ModuleGraph, Snapshot.ModuleNodeOverrides);
		if (!GraphValidation.bValid)
		{
			for (const FCirrovaAuthoringDiagnostic& Diagnostic : GraphValidation.Diagnostics)
			{
				if (Diagnostic.IsError()) { AddDiag(Diagnostic); }
			}
			if (!GraphValidation.Diagnostics.ContainsByPredicate([](const FCirrovaAuthoringDiagnostic& D) { return D.IsError(); }))
			{
				AddDiag(Diagnostics::MakeError(FName(TEXT("Cook.ModuleGraphCompileFailed")),
					GraphValidation.RuntimeCompileError.IsEmpty() ? TEXT("模块图编译失败。") : GraphValidation.RuntimeCompileError));
			}
		}

		AddCategory(TEXT("Snapshot"));
		{
			TArray<FCirrovaAuthoringDiagnostic> SnapshotDiagnostics;
			ValidateSnapshotExtensions(Snapshot, SnapshotDiagnostics);
			for (FCirrovaAuthoringDiagnostic& Diagnostic : SnapshotDiagnostics)
			{
				AddDiag(MoveTemp(Diagnostic));
			}
		}

		AddCategory(TEXT("Definition"));
		UCirrovaVehicleDefinition* TransientDefinition = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
		ApplySnapshotToDefinition(Snapshot, TransientDefinition);
		TArray<FCirrovaDefinitionDiagnostic> DefinitionDiagnostics;
		FCirrovaDefinitionCompiler::ValidateStatic(TransientDefinition, DefinitionDiagnostics);
		for (const FCirrovaDefinitionDiagnostic& Source : DefinitionDiagnostics)
		{
			if (IsSnapshotCoveredDefinitionDiagnosticCode(Source.Code)) { continue; }
			FCirrovaAuthoringDiagnostic Diagnostic;
			Diagnostic.Severity = Source.Severity;
			Diagnostic.Code = Source.Code;
			Diagnostic.Message = Source.Message;
			Diagnostic.Expected = Source.Expected;
			Diagnostic.Actual = Source.Actual;
			Diagnostic.SuggestedAction = Source.SuggestedAction;
			Diagnostic.RoleName = Source.RoleName;
			Diagnostic.AssetPath = Input.AssetPath.IsEmpty() ? Source.AssetPath : Input.AssetPath;
			AddDiag(MoveTemp(Diagnostic));
		}

		AddCategory(TEXT("BehaviorClasses"));
		for (const FString& ClassPath : Input.BehaviorClassPaths)
		{
			if (ClassPath.IsEmpty())
			{
				AddDiag(Diagnostics::MakeError(FName(TEXT("Cook.MissingBehaviorClass")), TEXT("行为类路径为空。")));
				continue;
			}
			UClass* LoadedClass = LoadObject<UClass>(nullptr, *ClassPath, nullptr, LOAD_NoWarn | LOAD_Quiet);
			if (!LoadedClass)
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingBehaviorClass")),
					FString::Printf(TEXT("行为类 %s 无法加载。"), *ClassPath));
				Diagnostic.Expected = TEXT("可加载的 UClass（含插件/项目行为类）");
				Diagnostic.Actual = ClassPath;
				Diagnostic.SuggestedAction = TEXT("启用对应插件/模块、修复类引用或重新指定行为类");
				AddDiag(MoveTemp(Diagnostic));
			}
			else if (!LoadedClass->IsChildOf(UObject::StaticClass()))
			{
				AddDiag(Diagnostics::MakeError(FName(TEXT("Cook.InvalidBehaviorClass")),
					FString::Printf(TEXT("行为引用 %s 不是 UObject 类。"), *ClassPath)));
			}
		}

		AddCategory(TEXT("SoftReferences"));
		for (const FSoftObjectPath& SoftPath : Input.SoftReferences)
		{
			if (!SoftPath.IsValid())
			{
				AddDiag(Diagnostics::MakeError(FName(TEXT("Cook.InvalidSoftReference")), TEXT("软引用路径非法或为空。")));
				continue;
			}
			UObject* Resolved = SoftPath.ResolveObject();
			if (!Resolved)
			{
				Resolved = LoadObject<UObject>(nullptr, *SoftPath.ToString(), nullptr, LOAD_NoWarn | LOAD_Quiet);
			}
			if (!Resolved)
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingSoftReference")),
					FString::Printf(TEXT("软引用 %s 无法解析/加载。"), *SoftPath.ToString()));
				Diagnostic.Expected = TEXT("可加载的软引用资产或类");
				Diagnostic.Actual = SoftPath.ToString();
				Diagnostic.SuggestedAction = TEXT("检查资产路径、Cook 目录与依赖插件是否启用");
				AddDiag(MoveTemp(Diagnostic));
			}
		}

		AddCategory(TEXT("SerializationGuard"));
		FString GraphJson;
		FString GraphJsonError;
		const CirrovaModuleGraph::FCirrovaModuleValidationResolver GraphResolver =
			MakeValidationResolverWithOverrides(Snapshot.ModuleNodeOverrides);
		if (Snapshot.ModuleGraph.ToJson(GraphJson, GraphJsonError, &GraphResolver))
		{
			TArray<FCirrovaAuthoringDiagnostic> ScanDiagnostics;
			ScanForbiddenRuntimeReferences(GraphJson, ScanDiagnostics);
			for (FCirrovaAuthoringDiagnostic& Diagnostic : ScanDiagnostics) { AddDiag(MoveTemp(Diagnostic)); }
		}
		FString SnapshotText;
		FString SnapshotError;
		if (SerializeSnapshotCanonical(Snapshot, SnapshotText, SnapshotError))
		{
			TArray<FCirrovaAuthoringDiagnostic> ScanDiagnostics;
			ScanForbiddenRuntimeReferences(SnapshotText, ScanDiagnostics);
			for (FCirrovaAuthoringDiagnostic& Diagnostic : ScanDiagnostics) { AddDiag(MoveTemp(Diagnostic)); }
		}
		for (const FString& ExtraJson : Input.ExtraSerializedJson)
		{
			TArray<FCirrovaAuthoringDiagnostic> ScanDiagnostics;
			ScanForbiddenRuntimeReferences(ExtraJson, ScanDiagnostics);
			for (FCirrovaAuthoringDiagnostic& Diagnostic : ScanDiagnostics) { AddDiag(MoveTemp(Diagnostic)); }
		}
		TArray<FString> ForbiddenProperties;
		if (!FindForbiddenSerializedProperties(UCirrovaVehicleDefinition::StaticClass(), ForbiddenProperties))
		{
			for (const FString& PropertyPath : ForbiddenProperties)
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.ForbiddenRuntimeProperty")),
					FString::Printf(TEXT("定义 USTRUCT 包含禁止序列化的运行时/编辑器字段：%s"), *PropertyPath));
				Diagnostic.Expected = TEXT("仅规范字段（稳定 ID、文档结构、输入契约/参数）");
				Diagnostic.Actual = PropertyPath;
				Diagnostic.SuggestedAction = TEXT("移除 PT 指针/编辑器图节点字段或改为稳定 ID/软引用");
				AddDiag(MoveTemp(Diagnostic));
			}
		}

		Report.CanonicalHash = ComputeSnapshotHash(Snapshot);
		Report.bPassed = !Diagnostics::HasError(Report.Diagnostics);
		return Report;
	}

	FCirrovaPreCookReport ValidateDefinitionForCook(
		const UCirrovaVehicleDefinition* Definition,
		const TArray<FString>& BehaviorClassPaths,
		const TArray<FSoftObjectPath>& SoftReferences
	)
	{
		FCirrovaPreCookInput Input;
		Input.BehaviorClassPaths = BehaviorClassPaths;
		Input.SoftReferences = SoftReferences;
		if (!Definition)
		{
			FCirrovaPreCookReport Report;
			Report.Diagnostics.Add(Diagnostics::MakeError(FName(TEXT("Cook.DefinitionNull")), TEXT("载具定义为空，无法执行 Cook 前校验。")));
			Report.bPassed = false;
			return Report;
		}
		Input.Snapshot = CaptureDefinitionSnapshot(Definition);
		Input.AssetPath = Definition->GetPathName();
		return ValidateSnapshotForCook(Input);
	}
}
