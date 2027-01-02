#include "CirrovaAuthoring.h"

#include "CirrovaDefinitionCompiler.h"
#include "CirrovaGameplayBehavior.h"
#include "CirrovaPhysicsStrategy.h"
#include "CirrovaPresentationHandler.h"
#include "CirrovaVehicleInput.h"
#include "Dom/JsonObject.h"
#include "JsonObjectConverter.h"
#include "Misc/Crc.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "UObject/Class.h"
#include "UObject/Package.h"
#include "UObject/PropertyPortFlags.h"
#include "UObject/SoftObjectPath.h"
#include "UObject/UnrealType.h"

namespace
{
	const FName SourceValuePort(TEXT("Value"));
	constexpr int32 SnapshotJsonVersion = 4;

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

	void ValidateInputContractEntries(
		const TArray<FCirrovaInputContractEntry>& Entries,
		TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& OutDiagnostics
	)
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
			switch (Entry.Type)
			{
			case ECirrovaInputContractValueType::Bool:
				break;
			case ECirrovaInputContractValueType::Int:
			case ECirrovaInputContractValueType::Float:
				if (Entry.DefaultScalar < Entry.MinValue || Entry.DefaultScalar > Entry.MaxValue)
				{
					AddError(TEXT("InputContract.InvalidEntry"),
						FString::Printf(TEXT("默认标量 %g 超出范围 [%g, %g]。"),
							Entry.DefaultScalar, Entry.MinValue, Entry.MaxValue));
				}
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

	void ValidateSourceContractRefs(
		const UCirrovaModuleGraph& Graph,
		const TArray<FCirrovaInputContractEntry>& Contract,
		TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& OutDiagnostics
	)
	{
		TMap<FName, const FCirrovaInputContractEntry*> ContractByName;
		for (const FCirrovaInputContractEntry& Entry : Contract)
		{
			if (!Entry.Name.IsNone()) { ContractByName.Add(Entry.Name, &Entry); }
		}
		for (const FCirrovaGraphSource& Source : Graph.Sources)
		{
			if (Source.Channel.IsNone()) { continue; }
			if (const FCirrovaInputContractEntry* const* Found = ContractByName.Find(Source.Channel))
			{
				const ECirrovaInputContractValueType Type = (*Found)->Type;
				if (Type == ECirrovaInputContractValueType::Vector2D || Type == ECirrovaInputContractValueType::Vector3D)
				{
					const FString TypeText = Type == ECirrovaInputContractValueType::Vector2D
						? FString(TEXT("Vector2D")) : FString(TEXT("Vector3D"));
					CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("InputContract.SourceTypeIncompatible")),
						FString::Printf(TEXT("模块图输入源通道 %s 的输入契约类型 %s 为向量，不能作为标量通道源。"),
							*Source.Channel.ToString(), *TypeText));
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

	const FCirrovaModulePortDecl* FindModulePort(const UCirrovaModule& Module, const FName PortName)
	{
		for (const FCirrovaModulePortDecl& Port : Module.Ports)
		{
			if (Port.Name == PortName) { return &Port; }
		}
		return nullptr;
	}

	bool PortAllowsOutput(const FCirrovaModulePortDecl& Port)
	{
		return Port.Direction == CirrovaSimulation::EDirection::Output
			|| Port.Direction == CirrovaSimulation::EDirection::Bidirectional;
	}

	bool PortAllowsInput(const FCirrovaModulePortDecl& Port)
	{
		return Port.Direction == CirrovaSimulation::EDirection::Input
			|| Port.Direction == CirrovaSimulation::EDirection::Bidirectional;
	}

	FString DescribePortDomain(const CirrovaSimulation::EDomain Domain)
	{
		switch (Domain)
		{
		case CirrovaSimulation::EDomain::Rotational1D: return TEXT("Rotational1D（一维旋转轴）");
		case CirrovaSimulation::EDomain::Spatial6DoF: return TEXT("Spatial6DoF（空间六自由度变换）");
		case CirrovaSimulation::EDomain::SignalScalar: return TEXT("SignalScalar（标量信号）");
		default: return TEXT("未知类型域");
		}
	}

	FString DescribePortDirection(const CirrovaSimulation::EDirection Direction)
	{
		switch (Direction)
		{
		case CirrovaSimulation::EDirection::Input: return TEXT("输入 (Input)");
		case CirrovaSimulation::EDirection::Output: return TEXT("输出 (Output)");
		case CirrovaSimulation::EDirection::Bidirectional: return TEXT("双向 (Bidirectional)");
		default: return TEXT("未知方向");
		}
	}

	FString DescribePortUnit(const CirrovaSimulation::EDomain Domain)
	{
		if (Domain == CirrovaSimulation::EDomain::SignalScalar)
		{
			return TEXT("标量 [0,1]（无单位）");
		}
		if (Domain == CirrovaSimulation::EDomain::Rotational1D)
		{
			return TEXT("角速度 rad/s / 扭矩 N·m / 转角 rad（轴连接）");
		}
		return TEXT("空间变换（位移/旋转）");
	}

	FString DescribePortSemantics(const CirrovaSimulation::EDomain Domain)
	{
		if (Domain == CirrovaSimulation::EDomain::SignalScalar)
		{
			return TEXT("控制/触发信号输入或输出，按标量域连接");
		}
		if (Domain == CirrovaSimulation::EDomain::Rotational1D)
		{
			return TEXT("一维旋转轴端口；动力源或传动模块可作为轴源，模块接收轴负载/转速");
		}
		return TEXT("空间关节/挂载端口，按空间域逐级连接");
	}

	bool IsBaseModulePropertyName(const FName Name)
	{
		static const FName Names[] = {
			FName(TEXT("TypeId")),
			FName(TEXT("DisplayName")),
			FName(TEXT("Description")),
			FName(TEXT("Category")),
			FName(TEXT("Icon")),
			FName(TEXT("Ports")),
			FName(TEXT("RoleSlots")),
			FName(TEXT("Outputs")),
			FName(TEXT("PhysicsStrategyClass")),
			FName(TEXT("Physics")),
			FName(TEXT("GameplayBehaviors")),
			FName(TEXT("PresentationRules")),
			FName(TEXT("PresentationHandlerClass")),
		};
		for (const FName BaseName : Names)
		{
			if (Name == BaseName) { return true; }
		}
		return false;
	}

	bool ContainsInstancedObjectProperty(const FProperty* Property)
	{
		if (!Property) { return false; }
		if (Property->HasAnyPropertyFlags(CPF_InstancedReference)) { return true; }
		if (const FArrayProperty* Array = CastField<FArrayProperty>(Property))
		{
			return Array->Inner && Array->Inner->HasAnyPropertyFlags(CPF_InstancedReference);
		}
		return false;
	}

	bool IsReflectableParameterProperty(const FProperty* Property)
	{
		if (!Property) { return false; }
		if (Property->HasAnyPropertyFlags(CPF_Transient | CPF_DuplicateTransient | CPF_Deprecated))
		{
			return false;
		}
		if (!Property->HasAnyPropertyFlags(CPF_Edit | CPF_BlueprintVisible)) { return false; }
		if (ContainsInstancedObjectProperty(Property)) { return false; }
		if (CastField<FObjectPropertyBase>(Property) || CastField<FSoftObjectProperty>(Property)
			|| CastField<FClassProperty>(Property) || CastField<FSoftClassProperty>(Property)
			|| CastField<FDelegateProperty>(Property) || CastField<FMulticastDelegateProperty>(Property))
		{
			return false;
		}
		if (const FArrayProperty* Array = CastField<FArrayProperty>(Property))
		{
			if (!Array->Inner) { return false; }
			if (CastField<FObjectPropertyBase>(Array->Inner) || CastField<FSoftObjectProperty>(Array->Inner)) { return false; }
		}
		return true;
	}

	FString ClassifyPropertyTypeName(const FProperty* Property)
	{
		if (!Property) { return FString(); }
		if (CastField<FFloatProperty>(Property) || CastField<FDoubleProperty>(Property)) { return TEXT("Float"); }
		if (CastField<FIntProperty>(Property)) { return TEXT("Int"); }
		if (CastField<FInt64Property>(Property)) { return TEXT("Int64"); }
		if (CastField<FBoolProperty>(Property)) { return TEXT("Bool"); }
		if (CastField<FStrProperty>(Property)) { return TEXT("String"); }
		if (CastField<FNameProperty>(Property)) { return TEXT("Name"); }
		if (CastField<FEnumProperty>(Property)) { return TEXT("Enum"); }
		if (CastField<FByteProperty>(Property)) { return TEXT("Byte"); }
		if (const FStructProperty* StructProperty = CastField<FStructProperty>(Property))
		{
			const UStruct* Struct = StructProperty->Struct;
			if (!Struct) { return TEXT("Struct"); }
			if (Struct == TBaseStructure<FVector>::Get()) { return TEXT("Vector"); }
			if (Struct->GetName() == TEXT("RuntimeFloatCurve")) { return TEXT("Curve"); }
			return Struct->GetName();
		}
		if (const FArrayProperty* Array = CastField<FArrayProperty>(Property))
		{
			return FString::Printf(TEXT("Array<%s>"), *ClassifyPropertyTypeName(Array->Inner));
		}
		return Property->GetCPPType();
	}

	FString GetPropertyMetadata(const FProperty* Property, const TCHAR* Key)
	{
		if (!Property) { return FString(); }
		const FName KeyName(Key);
		return Property->HasMetaData(KeyName) ? Property->GetMetaData(KeyName) : FString();
	}

	void AppendParameterTypeInfo(
		const FProperty* Property,
		const UObject* DefaultObject,
		const FString& DefaultCategory,
		TArray<CirrovaAuthoring::FCirrovaParameterTypeInfo>& OutParameters,
		TSet<FName>& SeenNames
	)
	{
		if (!Property || !DefaultObject) { return; }
		const FName PropertyName = Property->GetFName();
		if (SeenNames.Contains(PropertyName)) { return; }

		CirrovaAuthoring::FCirrovaParameterTypeInfo Info;
		Info.Name = PropertyName;
		const FString DisplayMeta = GetPropertyMetadata(Property, TEXT("DisplayName"));
		Info.DisplayName = FText::FromString(DisplayMeta.IsEmpty() ? Property->GetName() : DisplayMeta);
		const FString CategoryMeta = GetPropertyMetadata(Property, TEXT("Category"));
		Info.Category = CategoryMeta.IsEmpty() ? DefaultCategory : CategoryMeta;
		Info.TypeName = ClassifyPropertyTypeName(Property);
		Info.Description = GetPropertyMetadata(Property, TEXT("ToolTip"));
		if (Info.Description.IsEmpty())
		{
			Info.Description = GetPropertyMetadata(Property, TEXT("Description"));
		}
		Info.Unit = GetPropertyMetadata(Property, TEXT("Units"));
		if (Info.Unit.IsEmpty())
		{
			Info.Unit = GetPropertyMetadata(Property, TEXT("Unit"));
		}
		Info.bReadOnly = Property->HasAnyPropertyFlags(CPF_EditConst)
			|| !Property->HasAnyPropertyFlags(CPF_Edit);

		const void* ValuePtr = Property->ContainerPtrToValuePtr<void>(const_cast<UObject*>(DefaultObject));
		Property->ExportTextItem_Direct(Info.DefaultText, ValuePtr, nullptr, const_cast<UObject*>(DefaultObject), PPF_None, nullptr);

		if (const FBoolProperty* BoolProperty = CastField<FBoolProperty>(Property))
		{
			Info.DefaultValue = BoolProperty->GetPropertyValue(ValuePtr) ? 1.0f : 0.0f;
		}
		else if (const FNumericProperty* NumericProperty = CastField<FNumericProperty>(Property))
		{
			if (NumericProperty->IsFloatingPoint())
			{
				Info.DefaultValue = NumericProperty->GetFloatingPointPropertyValue(ValuePtr);
			}
			else if (NumericProperty->IsInteger())
			{
				Info.DefaultValue = static_cast<float>(NumericProperty->GetSignedIntPropertyValue(ValuePtr));
			}
		}

		const FString ClampMin = GetPropertyMetadata(Property, TEXT("ClampMin"));
		const FString ClampMax = GetPropertyMetadata(Property, TEXT("ClampMax"));
		const FString UIMin = GetPropertyMetadata(Property, TEXT("UIMin"));
		const FString UIMax = GetPropertyMetadata(Property, TEXT("UIMax"));
		Info.MinText = !ClampMin.IsEmpty() ? ClampMin : UIMin;
		Info.MaxText = !ClampMax.IsEmpty() ? ClampMax : UIMax;
		if (!Info.MinText.IsEmpty() || !Info.MaxText.IsEmpty())
		{
			Info.bHasRange = true;
			if (!Info.MinText.IsEmpty()) { Info.MinValue = FCString::Atof(*Info.MinText); }
			if (!Info.MaxText.IsEmpty()) { Info.MaxValue = FCString::Atof(*Info.MaxText); }
		}
		Info.bExclusiveMin = GetPropertyMetadata(Property, TEXT("ExclusiveMin")).ToBool();
		Info.bExclusiveMax = GetPropertyMetadata(Property, TEXT("ExclusiveMax")).ToBool();

		const UEnum* Enum = nullptr;
		if (const FEnumProperty* EnumProperty = CastField<FEnumProperty>(Property))
		{
			Enum = EnumProperty->GetEnum();
		}
		else if (const FByteProperty* ByteProperty = CastField<FByteProperty>(Property))
		{
			Enum = ByteProperty->Enum;
		}
		if (Enum)
		{
			for (int32 Index = 0; Index < Enum->NumEnums(); ++Index)
			{
				const FString OptionName = Enum->GetNameStringByIndex(Index);
				if (OptionName.EndsWith(TEXT("_MAX")) || OptionName.EndsWith(TEXT("_MAX_ENUM"))) { continue; }
				Info.EnumOptions.Add(FName(*OptionName));
			}
		}

		SeenNames.Add(PropertyName);
		OutParameters.Add(MoveTemp(Info));
	}

	UCirrovaModuleGraph* CloneModuleGraph(const UCirrovaModuleGraph* Source, UObject* Outer)
	{
		UObject* TargetOuter = Outer ? Outer : GetTransientPackage();
		if (Source)
		{
			FString Json;
			FString Error;
			if (SerializeModuleGraphJson(*Source, Json, Error))
			{
				UCirrovaModuleGraph* Deserialized = nullptr;
				if (DeserializeModuleGraphJson(Json, TargetOuter, Deserialized, Error) && Deserialized)
				{
					return Deserialized;
				}
			}
			UCirrovaModuleGraph* Duplicated = DuplicateObject<UCirrovaModuleGraph>(
				const_cast<UCirrovaModuleGraph*>(Source),
				TargetOuter);
			if (Duplicated)
			{
				return Duplicated;
			}
		}
		return NewObject<UCirrovaModuleGraph>(TargetOuter, NAME_None, RF_Transactional);
	}

	const FCirrovaGraphModule* FindModuleNode(const UCirrovaModuleGraph* Graph, const int64 StableId)
	{
		if (!Graph) { return nullptr; }
		return Graph->Modules.FindByPredicate([StableId](const FCirrovaGraphModule& Node)
		{
			return Node.StableId == StableId;
		});
	}

	FCirrovaGraphModule* FindModuleNode(UCirrovaModuleGraph* Graph, const int64 StableId)
	{
		return Graph ? Graph->FindModule(StableId) : nullptr;
	}

	const FCirrovaGraphSource* FindSourceNode(const UCirrovaModuleGraph* Graph, const int64 StableId)
	{
		if (!Graph) { return nullptr; }
		return Graph->Sources.FindByPredicate([StableId](const FCirrovaGraphSource& Source)
		{
			return Source.StableId == StableId;
		});
	}

	FName GetEffectiveRoleName(const FCirrovaGraphModule& Node, const FName SlotName)
	{
		for (const FCirrovaModuleRoleBinding& Binding : Node.RoleBindings)
		{
			if (Binding.SlotName == SlotName && !Binding.RoleName.IsNone())
			{
				return Binding.RoleName;
			}
		}
		return FName(*FString::Printf(TEXT("%s.%lld"), *SlotName.ToString(), Node.StableId));
	}

	void AppendDiagnosticOnce(
		TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& Out,
		CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic
	)
	{
		const FString Text = Diagnostic.ToText();
		for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Existing : Out)
		{
			if (Existing.ToText() == Text) { return; }
		}
		Out.Add(MoveTemp(Diagnostic));
	}

	void ValidateGraphStructure(
		const UCirrovaModuleGraph& Graph,
		TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& OutDiagnostics
	)
	{
		TSet<int64> SeenNodeIds;
		TSet<int64> ModuleIds;
		for (int32 ModuleIndex = 0; ModuleIndex < Graph.Modules.Num(); ++ModuleIndex)
		{
			const FCirrovaGraphModule& Node = Graph.Modules[ModuleIndex];
			if (Node.StableId <= 0)
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Module.StableIdInvalid")),
					FString::Printf(TEXT("模块节点 %d 的 StableId=%lld 无效（必须为正数）。"), ModuleIndex, Node.StableId));
				Diagnostic.NodeId = Node.StableId;
				Diagnostic.Expected = TEXT("positive stable id");
				Diagnostic.Actual = FString::Printf(TEXT("%lld"), Node.StableId);
				Diagnostic.SuggestedAction = TEXT("为模块节点分配正整数 StableId");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}
			else if (SeenNodeIds.Contains(Node.StableId))
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Module.StableIdDuplicate")),
					FString::Printf(TEXT("模块节点 StableId %lld 与其他节点重复。"), Node.StableId));
				Diagnostic.NodeId = Node.StableId;
				Diagnostic.Expected = TEXT("unique node stable id");
				Diagnostic.Actual = FString::Printf(TEXT("%lld"), Node.StableId);
				Diagnostic.SuggestedAction = TEXT("为节点分配唯一 StableId");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}
			else
			{
				SeenNodeIds.Add(Node.StableId);
				if (Node.StableId > 0) { ModuleIds.Add(Node.StableId); }
			}

			if (!Node.Module)
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Module.InstanceMissing")),
					FString::Printf(TEXT("模块节点 %lld 缺少模块实例。"), Node.StableId));
				Diagnostic.NodeId = Node.StableId;
				Diagnostic.Expected = TEXT("valid module instance");
				Diagnostic.Actual = TEXT("null");
				Diagnostic.SuggestedAction = TEXT("为节点指定模块类实例");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
				continue;
			}

			FString ContractError;
			if (!Node.Module->ValidateModuleContract(ContractError))
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Module.ContractInvalid")),
					FString::Printf(TEXT("模块节点 %lld（%s）契约无效：%s"),
						Node.StableId, *Node.Module->TypeId.ToString(), *ContractError));
				Diagnostic.NodeId = Node.StableId;
				Diagnostic.Expected = TEXT("valid module contract");
				Diagnostic.Actual = ContractError;
				Diagnostic.SuggestedAction = TEXT("修正模块类端口/角色槽/输出声明与物理策略");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}

			TSet<FName> BoundSlots;
			for (const FCirrovaModuleRoleBinding& Binding : Node.RoleBindings)
			{
				if (Binding.SlotName.IsNone()
					|| !Node.Module->RoleSlots.ContainsByPredicate([&Binding](const FCirrovaModuleRoleSlotDecl& Slot)
					{
						return Slot.SlotName == Binding.SlotName;
					}))
				{
					auto Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Role.SlotUnknown")),
						FString::Printf(TEXT("模块 %lld 的角色绑定槽 %s 不在模块角色槽中。"),
							Node.StableId, *Binding.SlotName.ToString()));
					Diagnostic.NodeId = Node.StableId;
					Diagnostic.RoleName = Binding.RoleName;
					Diagnostic.Expected = TEXT("模块声明的角色槽");
					Diagnostic.Actual = Binding.SlotName.ToString();
					Diagnostic.SuggestedAction = TEXT("修正角色槽名或移除该绑定");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
				}
				if (!Binding.RoleName.IsNone() && !IsValidControlName(Binding.RoleName))
				{
					auto Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Role.NameInvalid")),
						FString::Printf(TEXT("模块 %lld 的角色绑定名称 %s 无效。"),
							Node.StableId, *Binding.RoleName.ToString()));
					Diagnostic.NodeId = Node.StableId;
					Diagnostic.RoleName = Binding.RoleName;
					Diagnostic.Expected = TEXT("非空、无空白且唯一的角色名");
					Diagnostic.Actual = Binding.RoleName.ToString();
					Diagnostic.SuggestedAction = TEXT("修正角色名或留空使用默认角色名");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
				}
				if (!Binding.SlotName.IsNone() && BoundSlots.Contains(Binding.SlotName))
				{
					auto Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Role.SlotDuplicate")),
						FString::Printf(TEXT("模块 %lld 的角色槽 %s 存在重复绑定。"),
							Node.StableId, *Binding.SlotName.ToString()));
					Diagnostic.NodeId = Node.StableId;
					Diagnostic.RoleName = Binding.RoleName;
					Diagnostic.Expected = TEXT("每个角色槽最多一条绑定");
					Diagnostic.Actual = Binding.SlotName.ToString();
					Diagnostic.SuggestedAction = TEXT("移除重复的角色绑定");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
				}
				BoundSlots.Add(Binding.SlotName);
			}
		}

		TSet<FName> EffectiveRoleNames;
		for (int32 ModuleIndex = 0; ModuleIndex < Graph.Modules.Num(); ++ModuleIndex)
		{
			const FCirrovaGraphModule& Node = Graph.Modules[ModuleIndex];
			if (!Node.bEnabled || !Node.Module) { continue; }
			for (const FCirrovaModuleRoleSlotDecl& Slot : Node.Module->RoleSlots)
			{
				if (Slot.SlotName.IsNone()) { continue; }
				const FName RoleName = GetEffectiveRoleName(Node, Slot.SlotName);
				if (!IsValidControlName(RoleName))
				{
					auto Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Role.NameInvalid")),
						FString::Printf(TEXT("模块 %lld 的槽 %s 派生角色名 %s 无效。"),
							Node.StableId, *Slot.SlotName.ToString(), *RoleName.ToString()));
					Diagnostic.NodeId = Node.StableId;
					Diagnostic.RoleName = RoleName;
					Diagnostic.Expected = TEXT("非空、无空白且唯一的角色名");
					Diagnostic.Actual = RoleName.ToString();
					Diagnostic.SuggestedAction = TEXT("修正角色槽名或角色名");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
					continue;
				}
				if (EffectiveRoleNames.Contains(RoleName))
				{
					auto Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Role.Duplicate")),
						FString::Printf(TEXT("模块 %lld 派生的角色名 %s 与其他模块槽位重复。"),
							Node.StableId, *RoleName.ToString()));
					Diagnostic.NodeId = Node.StableId;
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

		TSet<FName> SeenChannels;
		for (int32 SourceIndex = 0; SourceIndex < Graph.Sources.Num(); ++SourceIndex)
		{
			const FCirrovaGraphSource& Source = Graph.Sources[SourceIndex];
			if (Source.StableId <= 0 || SeenNodeIds.Contains(Source.StableId))
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Graph.SourceInvalid")),
					FString::Printf(TEXT("输入源节点 %d 的 StableId=%lld 无效或重复。"), SourceIndex, Source.StableId));
				Diagnostic.NodeId = Source.StableId;
				Diagnostic.ChannelName = Source.Channel;
				Diagnostic.Expected = TEXT("unique positive node stable id");
				Diagnostic.Actual = FString::Printf(TEXT("%lld"), Source.StableId);
				Diagnostic.SuggestedAction = TEXT("为输入源节点分配唯一正整数 StableId");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}
			else
			{
				SeenNodeIds.Add(Source.StableId);
			}
			if (Source.Channel.IsNone() || !IsValidControlName(Source.Channel))
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Graph.SourceInvalid")),
					FString::Printf(TEXT("输入源节点 %d 的通道名无效。"), SourceIndex));
				Diagnostic.NodeId = Source.StableId;
				Diagnostic.ChannelName = Source.Channel;
				Diagnostic.Expected = TEXT("valid channel name");
				Diagnostic.Actual = Source.Channel.ToString();
				Diagnostic.SuggestedAction = TEXT("填写有效的输入契约通道名");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}
			else if (SeenChannels.Contains(Source.Channel))
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Graph.SourceChannelDuplicate")),
					FString::Printf(TEXT("输入源通道 %s 重复。"), *Source.Channel.ToString()));
				Diagnostic.NodeId = Source.StableId;
				Diagnostic.ChannelName = Source.Channel;
				Diagnostic.Expected = TEXT("unique source channel");
				Diagnostic.Actual = Source.Channel.ToString();
				Diagnostic.SuggestedAction = TEXT("移除重复的输入源或改用唯一通道");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}
			else
			{
				SeenChannels.Add(Source.Channel);
			}
		}

		TSet<int64> SeenEdgeIds;
		TMap<FString, int32> EndpointCounts;
		for (int32 EdgeIndex = 0; EdgeIndex < Graph.Edges.Num(); ++EdgeIndex)
		{
			const FCirrovaGraphEdge& Edge = Graph.Edges[EdgeIndex];
			if (Edge.StableId <= 0 || SeenEdgeIds.Contains(Edge.StableId))
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Graph.EdgeInvalid")),
					FString::Printf(TEXT("连线 %d 的 StableId=%lld 无效或重复。"), EdgeIndex, Edge.StableId));
				Diagnostic.EdgeId = Edge.StableId;
				Diagnostic.Expected = TEXT("unique positive edge stable id");
				Diagnostic.Actual = FString::Printf(TEXT("%lld"), Edge.StableId);
				Diagnostic.SuggestedAction = TEXT("为连线分配唯一正整数 StableId");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}
			else
			{
				SeenEdgeIds.Add(Edge.StableId);
			}

			if (Edge.Source.NodeId == Edge.Target.NodeId)
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Graph.EdgeSelfLoop")),
					FString::Printf(TEXT("连线 %lld 连接了同一节点 %lld。"), Edge.StableId, Edge.Source.NodeId));
				Diagnostic.EdgeId = Edge.StableId;
				Diagnostic.NodeId = Edge.Source.NodeId;
				Diagnostic.Expected = TEXT("distinct source and target nodes");
				Diagnostic.Actual = FString::Printf(TEXT("%lld"), Edge.Source.NodeId);
				Diagnostic.SuggestedAction = TEXT("连接不同节点");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}

			FCirrovaModulePortDecl SourcePort;
			FCirrovaModulePortDecl TargetPort;
			bool bHasSourcePort = false;
			bool bHasTargetPort = false;

			const FCirrovaGraphModule* SourceNode = FindModuleNode(&Graph, Edge.Source.NodeId);
			const FCirrovaGraphModule* TargetNode = FindModuleNode(&Graph, Edge.Target.NodeId);
			if (!SourceNode)
			{
				const FCirrovaGraphSource* SourceGraphNode = FindSourceNode(&Graph, Edge.Source.NodeId);
				if (!SourceGraphNode)
				{
					auto Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Graph.EdgeEndpointMissing")),
						FString::Printf(TEXT("连线 %lld 的源节点 %lld 不存在。"), Edge.StableId, Edge.Source.NodeId));
					Diagnostic.EdgeId = Edge.StableId;
					Diagnostic.NodeId = Edge.Source.NodeId;
					Diagnostic.PortName = Edge.Source.Port;
					Diagnostic.Expected = TEXT("existing source node");
					Diagnostic.Actual = FString::Printf(TEXT("%lld"), Edge.Source.NodeId);
					Diagnostic.SuggestedAction = TEXT("修正连线源节点或恢复节点");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
				}
				else
				{
					SourcePort.Name = SourceValuePort;
					SourcePort.Domain = CirrovaSimulation::EDomain::SignalScalar;
					SourcePort.Direction = CirrovaSimulation::EDirection::Output;
					SourcePort.MaxConnections = 64;
					bHasSourcePort = true;
					if (Edge.Source.Port != SourceValuePort)
					{
						auto Diagnostic = MakeDiagnostic(
							ECirrovaDefinitionDiagnosticSeverity::Error,
							FName(TEXT("Graph.EdgePortMissing")),
							FString::Printf(TEXT("连线 %lld 的输入源端口 %s 无效（应为 Value）。"),
								Edge.StableId, *Edge.Source.Port.ToString()));
						Diagnostic.EdgeId = Edge.StableId;
						Diagnostic.NodeId = Edge.Source.NodeId;
						Diagnostic.PortName = Edge.Source.Port;
						Diagnostic.Expected = SourceValuePort.ToString();
						Diagnostic.Actual = Edge.Source.Port.ToString();
						Diagnostic.SuggestedAction = TEXT("把输入源的源端口设为 Value");
						OutDiagnostics.Add(MoveTemp(Diagnostic));
					}
				}
			}
			else if (!SourceNode->Module)
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Graph.EdgeEndpointMissing")),
					FString::Printf(TEXT("连线 %lld 的源节点 %lld 缺少模块实例。"), Edge.StableId, Edge.Source.NodeId));
				Diagnostic.EdgeId = Edge.StableId;
				Diagnostic.NodeId = Edge.Source.NodeId;
				Diagnostic.PortName = Edge.Source.Port;
				Diagnostic.Expected = TEXT("valid source module");
				Diagnostic.Actual = TEXT("null");
				Diagnostic.SuggestedAction = TEXT("为源节点指定模块实例");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}
			else if (const FCirrovaModulePortDecl* Port = FindModulePort(*SourceNode->Module, Edge.Source.Port))
			{
				if (!PortAllowsOutput(*Port))
				{
					auto Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Graph.EdgeDirectionMismatch")),
						FString::Printf(TEXT("连线 %lld 的源端口 %s 不是输出端口。"), Edge.StableId, *Edge.Source.Port.ToString()));
					Diagnostic.EdgeId = Edge.StableId;
					Diagnostic.NodeId = Edge.Source.NodeId;
					Diagnostic.PortName = Edge.Source.Port;
					Diagnostic.Expected = TEXT("Output|Bidirectional");
					Diagnostic.Actual = TEXT("Input");
					Diagnostic.SuggestedAction = TEXT("从模块输出或双向端口引出连线");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
				}
				else
				{
					SourcePort = *Port;
					bHasSourcePort = true;
				}
			}
			else
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Graph.EdgePortMissing")),
					FString::Printf(TEXT("连线 %lld 的源端口 %s 不在模块 %lld 端口声明中。"),
						Edge.StableId, *Edge.Source.Port.ToString(), Edge.Source.NodeId));
				Diagnostic.EdgeId = Edge.StableId;
				Diagnostic.NodeId = Edge.Source.NodeId;
				Diagnostic.PortName = Edge.Source.Port;
				Diagnostic.Expected = TEXT("declared module port");
				Diagnostic.Actual = Edge.Source.Port.ToString();
				Diagnostic.SuggestedAction = TEXT("修正连线源端口");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}

			if (!TargetNode || !TargetNode->Module)
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Graph.EdgeEndpointMissing")),
					FString::Printf(TEXT("连线 %lld 的目标节点 %lld 不存在或缺少模块实例。"),
						Edge.StableId, Edge.Target.NodeId));
				Diagnostic.EdgeId = Edge.StableId;
				Diagnostic.NodeId = Edge.Target.NodeId;
				Diagnostic.PortName = Edge.Target.Port;
				Diagnostic.Expected = TEXT("existing target module node");
				Diagnostic.Actual = FString::Printf(TEXT("%lld"), Edge.Target.NodeId);
				Diagnostic.SuggestedAction = TEXT("修正连线目标节点或恢复节点");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}
			else if (const FCirrovaModulePortDecl* Port = FindModulePort(*TargetNode->Module, Edge.Target.Port))
			{
				if (!PortAllowsInput(*Port))
				{
					auto Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Graph.EdgeDirectionMismatch")),
						FString::Printf(TEXT("连线 %lld 的目标端口 %s 不是输入端口。"), Edge.StableId, *Edge.Target.Port.ToString()));
					Diagnostic.EdgeId = Edge.StableId;
					Diagnostic.NodeId = Edge.Target.NodeId;
					Diagnostic.PortName = Edge.Target.Port;
					Diagnostic.Expected = TEXT("Input|Bidirectional");
					Diagnostic.Actual = TEXT("Output");
					Diagnostic.SuggestedAction = TEXT("连接到模块输入或双向端口");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
				}
				else
				{
					TargetPort = *Port;
					bHasTargetPort = true;
				}
			}
			else
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Graph.EdgePortMissing")),
					FString::Printf(TEXT("连线 %lld 的目标端口 %s 不在模块 %lld 端口声明中。"),
						Edge.StableId, *Edge.Target.Port.ToString(), Edge.Target.NodeId));
				Diagnostic.EdgeId = Edge.StableId;
				Diagnostic.NodeId = Edge.Target.NodeId;
				Diagnostic.PortName = Edge.Target.Port;
				Diagnostic.Expected = TEXT("declared module port");
				Diagnostic.Actual = Edge.Target.Port.ToString();
				Diagnostic.SuggestedAction = TEXT("修正连线目标端口");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}

			if (bHasSourcePort && bHasTargetPort && SourcePort.Domain != TargetPort.Domain)
			{
				auto Diagnostic = MakeDiagnostic(
					ECirrovaDefinitionDiagnosticSeverity::Error,
					FName(TEXT("Graph.EdgeDomainMismatch")),
					FString::Printf(TEXT("连线 %lld 的源端口域 %s 与目标端口域 %s 不一致。"),
						Edge.StableId, *DescribePortDomain(SourcePort.Domain), *DescribePortDomain(TargetPort.Domain)));
				Diagnostic.EdgeId = Edge.StableId;
				Diagnostic.NodeId = Edge.Target.NodeId;
				Diagnostic.PortName = Edge.Target.Port;
				Diagnostic.Expected = TEXT("matching port domain");
				Diagnostic.Actual = DescribePortDomain(SourcePort.Domain);
				Diagnostic.SuggestedAction = TEXT("连接相同类型域的端口");
				OutDiagnostics.Add(MoveTemp(Diagnostic));
			}

			if (bHasSourcePort)
			{
				const FString Key = FString::Printf(TEXT("%lld:%s"), Edge.Source.NodeId, *Edge.Source.Port.ToString());
				int32& Count = EndpointCounts.FindOrAdd(Key);
				++Count;
				if (SourcePort.MaxConnections > 0 && Count > SourcePort.MaxConnections)
				{
					auto Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Graph.EdgeCapacityExceeded")),
						FString::Printf(TEXT("端口 %lld.%s 的连接数超过容量 %d。"),
							Edge.Source.NodeId, *Edge.Source.Port.ToString(), SourcePort.MaxConnections));
					Diagnostic.EdgeId = Edge.StableId;
					Diagnostic.NodeId = Edge.Source.NodeId;
					Diagnostic.PortName = Edge.Source.Port;
					Diagnostic.Expected = FString::Printf(TEXT("<= %d connections"), SourcePort.MaxConnections);
					Diagnostic.Actual = FString::FromInt(Count);
					Diagnostic.SuggestedAction = TEXT("移除多余连线或提高端口连接容量");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
				}
			}
			if (bHasTargetPort)
			{
				const FString Key = FString::Printf(TEXT("%lld:%s"), Edge.Target.NodeId, *Edge.Target.Port.ToString());
				int32& Count = EndpointCounts.FindOrAdd(Key);
				++Count;
				if (TargetPort.MaxConnections > 0 && Count > TargetPort.MaxConnections)
				{
					auto Diagnostic = MakeDiagnostic(
						ECirrovaDefinitionDiagnosticSeverity::Error,
						FName(TEXT("Graph.EdgeCapacityExceeded")),
						FString::Printf(TEXT("端口 %lld.%s 的连接数超过容量 %d。"),
							Edge.Target.NodeId, *Edge.Target.Port.ToString(), TargetPort.MaxConnections));
					Diagnostic.EdgeId = Edge.StableId;
					Diagnostic.NodeId = Edge.Target.NodeId;
					Diagnostic.PortName = Edge.Target.Port;
					Diagnostic.Expected = FString::Printf(TEXT("<= %d connections"), TargetPort.MaxConnections);
					Diagnostic.Actual = FString::FromInt(Count);
					Diagnostic.SuggestedAction = TEXT("移除多余连线或提高端口连接容量");
					OutDiagnostics.Add(MoveTemp(Diagnostic));
				}
			}
		}
	}

	void ValidateSnapshotExtensions(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& OutDiagnostics
	)
	{
		ValidateInputContractEntries(Snapshot.InputContract, OutDiagnostics);
		if (Snapshot.ModuleGraph)
		{
			ValidateSourceContractRefs(*Snapshot.ModuleGraph, Snapshot.InputContract, OutDiagnostics);
		}
	}

	FProperty* FindNonBaseProperty(const UClass* Class, const FName PropertyName)
	{
		if (!Class) { return nullptr; }
		FProperty* Property = Class->FindPropertyByName(PropertyName);
		if (!Property || IsBaseModulePropertyName(PropertyName)) { return nullptr; }
		return Property;
	}

	bool SetNumericPropertyValue(FProperty* Property, void* ValuePtr, const float Value)
	{
		if (FBoolProperty* BoolProperty = CastField<FBoolProperty>(Property))
		{
			BoolProperty->SetPropertyValue(ValuePtr, Value > 0.5f);
			return true;
		}
		if (FNumericProperty* NumericProperty = CastField<FNumericProperty>(Property))
		{
			if (NumericProperty->IsFloatingPoint())
			{
				NumericProperty->SetFloatingPointPropertyValue(ValuePtr, Value);
				return true;
			}
			if (NumericProperty->IsInteger())
			{
				NumericProperty->SetIntPropertyValue(ValuePtr, static_cast<int64>(FMath::RoundToInt(Value)));
				return true;
			}
		}
		return false;
	}

	struct FParameterOwner
	{
		UObject* Object = nullptr;
		FProperty* Property = nullptr;
	};

	FParameterOwner FindModuleParameterOwner(UCirrovaModule* Module, const FName Parameter)
	{
		FParameterOwner Owner;
		if (!Module || Parameter.IsNone()) { return Owner; }
		if (FProperty* ModuleProperty = FindNonBaseProperty(Module->GetClass(), Parameter))
		{
			Owner.Object = Module;
			Owner.Property = ModuleProperty;
			return Owner;
		}
		if (UCirrovaPhysicsStrategy* Physics = Module->GetPhysics())
		{
			if (FProperty* PhysicsProperty = Physics->GetClass()->FindPropertyByName(Parameter))
			{
				Owner.Object = Physics;
				Owner.Property = PhysicsProperty;
			}
		}
		return Owner;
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
			AppendDiagnosticOnce(Out, MoveTemp(Diagnostic));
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

	FString DescribeExecutionClass(const CirrovaSimulation::EExecutionClass Class)
	{
		switch (Class)
		{
		case CirrovaSimulation::EExecutionClass::Signal: return TEXT("Signal（信号）");
		case CirrovaSimulation::EExecutionClass::Drivetrain1D: return TEXT("Drivetrain1D（一维传动/轴）");
		case CirrovaSimulation::EExecutionClass::SpatialJoint: return TEXT("SpatialJoint（空间关节）");
		case CirrovaSimulation::EExecutionClass::Effector: return TEXT("Effector（效应器）");
		case CirrovaSimulation::EExecutionClass::Constraint: return TEXT("Constraint（约束）");
		case CirrovaSimulation::EExecutionClass::Substance: return TEXT("Substance（物质）");
		case CirrovaSimulation::EExecutionClass::Presentation: return TEXT("Presentation（表现）");
		case CirrovaSimulation::EExecutionClass::Composite: return TEXT("Composite（复合）");
		default: return TEXT("Unknown");
		}
	}

	FString DescribeDomain(const CirrovaSimulation::EDomain Domain)
	{
		return DescribePortDomain(Domain);
	}

	FString DescribeDirection(const CirrovaSimulation::EDirection Direction)
	{
		return DescribePortDirection(Direction);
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
			{ CirrovaHostCapability::Drivetrain1D, TEXT("Drivetrain1D（一维传动/轴）") },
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
			*Semantics);
	}

	FString FCirrovaParameterTypeInfo::RangeText() const
	{
		if (TypeName == TEXT("Enum"))
		{
			TArray<FString> Options;
			for (const FName Option : EnumOptions) { Options.Add(Option.ToString()); }
			return FString::Printf(TEXT("枚举{%s}"), *FString::Join(Options, TEXT(", ")));
		}
		if (!bHasRange) { return TEXT("未限制"); }
		return FString::Printf(TEXT("%s%s, %s%s"),
			bExclusiveMin ? TEXT("(") : TEXT("["),
			MinText.IsEmpty() ? TEXT("-inf") : *MinText,
			MaxText.IsEmpty() ? TEXT("+inf") : *MaxText,
			bExclusiveMax ? TEXT(")") : TEXT("]"));
	}

	FString FCirrovaParameterTypeInfo::Describe() const
	{
		FString Text = FString::Printf(TEXT("参数 %s | 类型=%s | 默认=%s | 范围=%s | 单位=%s | %s"),
			*Name.ToString(), *TypeName, *DefaultText, *RangeText(), *Unit, *Description);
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

	FString FCirrovaRoleSlotTypeInfo::Describe() const
	{
		return FString::Printf(TEXT("角色槽 %s | 类型：%s"), *SlotName.ToString(), *RoleTypeText);
	}

	FString FCirrovaModuleTypeInfo::Describe() const
	{
		FString Text = FString::Printf(TEXT("模块类型 %s\n"), *TypeId.ToString());
		TArray<FString> Meta;
		if (!DisplayName.IsEmpty()) { Meta.Add(FString::Printf(TEXT("显示名：%s"), *DisplayName.ToString())); }
		if (!Category.IsNone()) { Meta.Add(FString::Printf(TEXT("类别：%s"), *Category.ToString())); }
		if (!ModuleClassPath.IsNull()) { Meta.Add(FString::Printf(TEXT("模块类：%s"), *ModuleClassPath.ToString())); }
		if (bHasPhysicsStrategy) { Meta.Add(FString::Printf(TEXT("物理策略：%s"), *PhysicsStrategyClassPath.ToString())); }
		if (!Meta.IsEmpty()) { Text += TEXT("  ") + FString::Join(Meta, TEXT(" | ")) + TEXT("\n"); }
		if (!Description.IsEmpty()) { Text += FString::Printf(TEXT("  描述：%s\n"), *Description.ToString()); }
		for (const FCirrovaPortTypeInfo& Port : Ports) { Text += TEXT("  ") + Port.Describe() + TEXT("\n"); }
		for (const FCirrovaParameterTypeInfo& Parameter : Parameters) { Text += TEXT("  ") + Parameter.Describe() + TEXT("\n"); }
		for (const FCirrovaOutputTypeInfo& Output : Outputs) { Text += TEXT("  ") + Output.Describe() + TEXT("\n"); }
		for (const FCirrovaRoleSlotTypeInfo& RoleSlot : RoleSlots) { Text += TEXT("  ") + RoleSlot.Describe() + TEXT("\n"); }
		return Text;
	}

	FCirrovaModuleTypeInfo BuildModuleTypeInfo(UClass* ModuleClass)
	{
		FCirrovaModuleTypeInfo Info;
		if (!ModuleClass || !ModuleClass->IsChildOf(UCirrovaModule::StaticClass()))
		{
			return Info;
		}
		const UCirrovaModule* ClassDefault = ModuleClass->GetDefaultObject<UCirrovaModule>();
		if (!ClassDefault)
		{
			return Info;
		}

		Info.TypeId = ClassDefault->TypeId;
		Info.Category = ClassDefault->Category;
		Info.DisplayName = ClassDefault->DisplayName;
		Info.Description = ClassDefault->Description;
		Info.ModuleClassPath = FSoftClassPath(ModuleClass);
		Info.SourcePath = ModuleClass->GetPathName();

		UClass* StrategyClass = ClassDefault->PhysicsStrategyClass.Get();
		if (!StrategyClass && ClassDefault->Physics)
		{
			StrategyClass = ClassDefault->Physics->GetClass();
		}
		if (StrategyClass)
		{
			Info.PhysicsStrategyClassPath = FSoftClassPath(StrategyClass);
			Info.bHasPhysicsStrategy = true;
		}

		for (const FCirrovaModulePortDecl& Port : ClassDefault->Ports)
		{
			FCirrovaPortTypeInfo PortInfo;
			PortInfo.Name = Port.Name;
			PortInfo.Domain = Port.Domain;
			PortInfo.Direction = Port.Direction;
			PortInfo.MaxConnections = Port.MaxConnections;
			PortInfo.DirectionText = DescribeDirection(Port.Direction);
			PortInfo.DomainText = DescribeDomain(Port.Domain);
			PortInfo.UnitText = DescribePortUnit(Port.Domain);
			PortInfo.Semantics = DescribePortSemantics(Port.Domain);
			Info.Ports.Add(MoveTemp(PortInfo));
		}

		TSet<FName> SeenParameterNames;
		for (TFieldIterator<FProperty> It(ModuleClass); It; ++It)
		{
			const FProperty* Property = *It;
			if (!Property || IsBaseModulePropertyName(Property->GetFName())) { continue; }
			if (!IsReflectableParameterProperty(Property)) { continue; }
			AppendParameterTypeInfo(Property, ClassDefault, TEXT("模块"), Info.Parameters, SeenParameterNames);
		}

		const UObject* PhysicsDefault = ClassDefault->Physics
			? static_cast<const UObject*>(ClassDefault->Physics.Get())
			: (StrategyClass ? StrategyClass->GetDefaultObject() : nullptr);
		if (PhysicsDefault)
		{
			for (TFieldIterator<FProperty> It(PhysicsDefault->GetClass()); It; ++It)
			{
				const FProperty* Property = *It;
				if (!Property) { continue; }
				if (!IsReflectableParameterProperty(Property)) { continue; }
				AppendParameterTypeInfo(Property, PhysicsDefault, TEXT("物理"), Info.Parameters, SeenParameterNames);
			}
		}

		for (const FCirrovaModuleOutputDecl& Output : ClassDefault->Outputs)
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

		for (const FCirrovaModuleRoleSlotDecl& Slot : ClassDefault->RoleSlots)
		{
			FCirrovaRoleSlotTypeInfo SlotInfo;
			SlotInfo.SlotName = Slot.SlotName;
			SlotInfo.RoleType = Slot.RoleType;
			SlotInfo.RoleTypeText = CirrovaRoleContract::GetRoleTypeName(Slot.RoleType).ToString();
			SlotInfo.DisplayName = Slot.DisplayName;
			SlotInfo.Description = Slot.Description;
			SlotInfo.FieldKeys = Slot.FieldKeys;
			Info.RoleSlots.Add(MoveTemp(SlotInfo));
		}
		return Info;
	}

	FCirrovaModuleTypeInfo BuildModuleTypeInfo(const FName TypeId)
	{
		UClass* ModuleClass = FCirrovaModuleClassCatalog::Get().FindClassByTypeId(TypeId);
		if (!ModuleClass)
		{
			FCirrovaModuleTypeInfo Info;
			Info.TypeId = TypeId;
			return Info;
		}
		return BuildModuleTypeInfo(ModuleClass);
	}

	TArray<FCirrovaModuleTypeInfo> GetModuleLibrary()
	{
		const TArray<UClass*>& Classes = FCirrovaModuleClassCatalog::Get().GetModuleClasses();
		TArray<FCirrovaModuleTypeInfo> Library;
		Library.Reserve(Classes.Num());
		for (UClass* ModuleClass : Classes)
		{
			if (!ModuleClass) { continue; }
			Library.Add(BuildModuleTypeInfo(ModuleClass));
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
			AddEntry(TEXT("RoleType"), RoleType.TypeName, RoleType.DisplayName + TEXT("角色"), UnitText, Semantics);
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

		AddEntry(TEXT("Observation"), FName(TEXT("RotationalOmega")), TEXT("旋转角速度观测"), TEXT("rad/s"), TEXT("角速度 (rad/s)"));
		AddEntry(TEXT("Observation"), FName(TEXT("RotationalAngle")), TEXT("旋转角度观测"), TEXT("rad"), TEXT("转角 (rad)"));
		AddEntry(TEXT("Observation"), FName(TEXT("ScalarSignal")), TEXT("标量信号观测"), TEXT("无单位"), TEXT("标量信号 (无单位)"));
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

	FString FCirrovaModuleGraphValidationResult::Describe() const
	{
		FString Text = FString::Printf(TEXT("模块图校验：%s\n"), bValid ? TEXT("通过") : TEXT("失败"));
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : Diagnostics)
		{
			Text += Diagnostic.ToText() + TEXT("\n");
		}
		return Text;
	}

	FCirrovaModuleGraphValidationResult ValidateModuleGraphForHost(const UCirrovaModuleGraph* ModuleGraph)
	{
		FCirrovaModuleGraphValidationResult Result;
		if (!ModuleGraph)
		{
			Result.Diagnostics.Add(Diagnostics::MakeError(
				FName(TEXT("Graph.Null")), TEXT("模块图为空，无法校验。")));
			return Result;
		}
		ValidateGraphStructure(*ModuleGraph, Result.Diagnostics);
		Result.bValid = !Diagnostics::HasError(Result.Diagnostics);
		return Result;
	}

	TArray<FCirrovaConnectionSuggestion> SuggestModuleConnections(
		const UCirrovaModuleGraph* ModuleGraph,
		const int64 SourceNodeId,
		const FName SourcePort
	)
	{
		TArray<FCirrovaConnectionSuggestion> Suggestions;
		if (!ModuleGraph) { return Suggestions; }

		struct FSourceEndpoint
		{
			FName Port;
			CirrovaSimulation::EDomain Domain = CirrovaSimulation::EDomain::SignalScalar;
		};
		TArray<FSourceEndpoint> SourceEndpoints;
		if (FindSourceNode(ModuleGraph, SourceNodeId))
		{
			const FName Port = SourcePort.IsNone() ? SourceValuePort : SourcePort;
			if (Port == SourceValuePort)
			{
				FSourceEndpoint Endpoint;
				Endpoint.Port = Port;
				Endpoint.Domain = CirrovaSimulation::EDomain::SignalScalar;
				SourceEndpoints.Add(Endpoint);
			}
		}
		else if (const FCirrovaGraphModule* SourceNode = FindModuleNode(ModuleGraph, SourceNodeId))
		{
			if (SourceNode->Module)
			{
				for (const FCirrovaModulePortDecl& Port : SourceNode->Module->Ports)
				{
					if (!PortAllowsOutput(Port)) { continue; }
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

		int64 MaxEdgeId = 0;
		for (const FCirrovaGraphEdge& Edge : ModuleGraph->Edges)
		{
			MaxEdgeId = FMath::Max(MaxEdgeId, Edge.StableId);
		}
		const int64 ProposedEdgeId = MaxEdgeId + 1;

		TMap<FString, int32> EndpointCounts;
		for (const FCirrovaGraphEdge& Edge : ModuleGraph->Edges)
		{
			++EndpointCounts.FindOrAdd(FString::Printf(TEXT("%lld:%s"), Edge.Source.NodeId, *Edge.Source.Port.ToString()));
			++EndpointCounts.FindOrAdd(FString::Printf(TEXT("%lld:%s"), Edge.Target.NodeId, *Edge.Target.Port.ToString()));
		}

		for (const FCirrovaGraphModule& TargetNode : ModuleGraph->Modules)
		{
			if (TargetNode.StableId == SourceNodeId || !TargetNode.Module) { continue; }
			for (const FCirrovaModulePortDecl& TargetPort : TargetNode.Module->Ports)
			{
				if (!PortAllowsInput(TargetPort)) { continue; }
				for (const FSourceEndpoint& Endpoint : SourceEndpoints)
				{
					if (TargetPort.Domain != Endpoint.Domain) { continue; }
					FCirrovaConnectionSuggestion Suggestion;
					Suggestion.SourceNodeId = SourceNodeId;
					Suggestion.SourcePort = Endpoint.Port;
					Suggestion.TargetNodeId = TargetNode.StableId;
					Suggestion.TargetPort = TargetPort.Name;
					Suggestion.ProposedEdgeId = ProposedEdgeId;

					TArray<FCirrovaAuthoringDiagnostic> Diagnostics;
					if (SourceNodeId == TargetNode.StableId)
					{
						auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Graph.EdgeSelfLoop")), TEXT("连接了同一节点。"));
						Diagnostic.Expected = TEXT("distinct source and target nodes");
						Diagnostic.Actual = FString::Printf(TEXT("%lld"), SourceNodeId);
						Diagnostic.SuggestedAction = TEXT("连接不同节点");
						Diagnostics.Add(MoveTemp(Diagnostic));
					}
					const int32 SourceCount = EndpointCounts.FindRef(FString::Printf(TEXT("%lld:%s"), SourceNodeId, *Endpoint.Port.ToString()));
					const int32 TargetCount = EndpointCounts.FindRef(FString::Printf(TEXT("%lld:%s"), TargetNode.StableId, *TargetPort.Name.ToString()));
					if (TargetPort.MaxConnections > 0 && TargetCount >= TargetPort.MaxConnections)
					{
						auto Diagnostic = Diagnostics::MakeError(
							FName(TEXT("Graph.EdgeCapacityExceeded")),
							FString::Printf(TEXT("端口 %lld.%s 已达到连接容量 %d。"),
								TargetNode.StableId, *TargetPort.Name.ToString(), TargetPort.MaxConnections));
						Diagnostic.NodeId = TargetNode.StableId;
						Diagnostic.PortName = TargetPort.Name;
						Diagnostic.Expected = FString::Printf(TEXT("< %d connections"), TargetPort.MaxConnections);
						Diagnostic.Actual = FString::FromInt(TargetCount);
						Diagnostic.SuggestedAction = TEXT("移除多余连线或提高端口连接容量");
						Diagnostics.Add(MoveTemp(Diagnostic));
					}
					if (const FCirrovaGraphModule* SourceNode = FindModuleNode(ModuleGraph, SourceNodeId))
					{
						if (SourceNode->Module)
						{
							if (const FCirrovaModulePortDecl* Port = FindModulePort(*SourceNode->Module, Endpoint.Port))
							{
								if (Port->MaxConnections > 0 && SourceCount >= Port->MaxConnections)
								{
									auto Diagnostic = Diagnostics::MakeError(
										FName(TEXT("Graph.EdgeCapacityExceeded")),
										FString::Printf(TEXT("端口 %lld.%s 已达到连接容量 %d。"),
											SourceNodeId, *Endpoint.Port.ToString(), Port->MaxConnections));
									Diagnostic.NodeId = SourceNodeId;
									Diagnostic.PortName = Endpoint.Port;
									Diagnostic.Expected = FString::Printf(TEXT("< %d connections"), Port->MaxConnections);
									Diagnostic.Actual = FString::FromInt(SourceCount);
									Diagnostic.SuggestedAction = TEXT("移除多余连线或提高端口连接容量");
									Diagnostics.Add(MoveTemp(Diagnostic));
								}
							}
						}
					}
					Suggestion.Diagnostics = Diagnostics;
					Suggestion.bValid = !Diagnostics::HasError(Diagnostics);
					FString ResultText = Suggestion.bValid ? TEXT("可连接") : TEXT("冲突：");
					if (!Suggestion.bValid)
					{
						ResultText += Diagnostics::JoinText(Diagnostics, TEXT("；"));
					}
					const FString ModuleTypeText = TargetNode.Module->TypeId.ToString();
					Suggestion.SummaryText = FString::Printf(
						TEXT("源节点 %lld.%s -> 模块 %lld（%s）.%s | 方向：%s | 类型域：%s | 单位：%s | 结果：%s"),
						SourceNodeId, *Suggestion.SourcePort.ToString(), TargetNode.StableId, *ModuleTypeText, *TargetPort.Name.ToString(),
						*DescribeDirection(TargetPort.Direction), *DescribeDomain(TargetPort.Domain),
						*DescribePortUnit(TargetPort.Domain), *ResultText);
					Suggestions.Add(MoveTemp(Suggestion));
				}
			}
		}
		return Suggestions;
	}

	FCirrovaAuthoringSnapshot::FCirrovaAuthoringSnapshot()
	{
		ModuleGraphStorage.Reset(NewObject<UCirrovaModuleGraph>(GetTransientPackage(), NAME_None, RF_Transactional));
		SyncGraphPointer();
	}

	FCirrovaAuthoringSnapshot::FCirrovaAuthoringSnapshot(const FCirrovaAuthoringSnapshot& Other)
		: InputContract(Other.InputContract)
	{
		ModuleGraphStorage.Reset(CloneModuleGraph(Other.ModuleGraph, GetTransientPackage()));
		SyncGraphPointer();
	}

	FCirrovaAuthoringSnapshot::FCirrovaAuthoringSnapshot(FCirrovaAuthoringSnapshot&& Other) noexcept
		: InputContract(MoveTemp(Other.InputContract))
	{
		ModuleGraphStorage = MoveTemp(Other.ModuleGraphStorage);
		SyncGraphPointer();
		Other.SyncGraphPointer();
	}

	FCirrovaAuthoringSnapshot& FCirrovaAuthoringSnapshot::operator=(const FCirrovaAuthoringSnapshot& Other)
	{
		if (this == &Other) { return *this; }
		InputContract = Other.InputContract;
		ModuleGraphStorage.Reset(CloneModuleGraph(Other.ModuleGraph, GetTransientPackage()));
		SyncGraphPointer();
		return *this;
	}

	FCirrovaAuthoringSnapshot& FCirrovaAuthoringSnapshot::operator=(FCirrovaAuthoringSnapshot&& Other) noexcept
	{
		if (this == &Other) { return *this; }
		InputContract = MoveTemp(Other.InputContract);
		ModuleGraphStorage = MoveTemp(Other.ModuleGraphStorage);
		SyncGraphPointer();
		Other.SyncGraphPointer();
		return *this;
	}

	FCirrovaAuthoringSnapshot::~FCirrovaAuthoringSnapshot() = default;

	UCirrovaModuleGraph* FCirrovaAuthoringSnapshot::GetMutableModuleGraph() const
	{
		return const_cast<UCirrovaModuleGraph*>(ModuleGraph);
	}

	void FCirrovaAuthoringSnapshot::SetModuleGraph(UCirrovaModuleGraph* NewGraph)
	{
		ModuleGraphStorage.Reset(NewGraph
			? NewGraph
			: NewObject<UCirrovaModuleGraph>(GetTransientPackage(), NAME_None, RF_Transactional));
		SyncGraphPointer();
	}

	void FCirrovaAuthoringSnapshot::SyncGraphPointer()
	{
		ModuleGraph = ModuleGraphStorage.Get();
	}

	FCirrovaAuthoringSnapshot CaptureDefinitionSnapshot(const UCirrovaVehicleDefinition* Definition)
	{
		FCirrovaAuthoringSnapshot Snapshot;
		if (!Definition) { return Snapshot; }
		Snapshot.SetModuleGraph(CloneModuleGraph(Definition->ModuleGraph, GetTransientPackage()));
		Snapshot.InputContract = Definition->InputContract;
		return Snapshot;
	}

	void ApplySnapshotToDefinition(const FCirrovaAuthoringSnapshot& Snapshot, UCirrovaVehicleDefinition* Definition)
	{
		if (!Definition) { return; }
		Definition->ModuleGraph = CloneModuleGraph(Snapshot.ModuleGraph, Definition);
		Definition->InputContract = Snapshot.InputContract;
	}

	bool SerializeSnapshotCanonical(const FCirrovaAuthoringSnapshot& Snapshot, FString& OutText, FString& OutError)
	{
		OutText.Reset();
		OutError.Reset();
		if (!Snapshot.ModuleGraph)
		{
			OutError = TEXT("snapshot: 模块图为空。");
			return false;
		}
		FString GraphJson;
		if (!SerializeModuleGraphJson(*Snapshot.ModuleGraph, GraphJson, OutError))
		{
			OutError = TEXT("module_graph: ") + OutError;
			return false;
		}
		FString Text = FString::Printf(TEXT("cirrova_snapshot\nsnapshot_version=%d\n"), SnapshotJsonVersion);
		Text += TEXT("module_graph_begin\n") + GraphJson + TEXT("\nmodule_graph_end\n");
		Text += TEXT("input_contract_begin\n");
		for (const FCirrovaInputContractEntry& Entry : Snapshot.InputContract)
		{
			Text += FString::Printf(
				TEXT("%s|%u|%.6g|%.6g|%.6g|%.6g|%.6g|%.6g|%s|%s|%d|%d|%s\n"),
				*Entry.Name.ToString(),
				static_cast<uint32>(static_cast<uint8>(Entry.Type)),
				Entry.MinValue,
				Entry.MaxValue,
				Entry.DefaultScalar,
				Entry.DefaultVector.X,
				Entry.DefaultVector.Y,
				Entry.DefaultVector.Z,
				*Entry.Unit,
				*Entry.Semantics.ToString(),
				Entry.bOneShot ? 1 : 0,
				Entry.bContinuous ? 1 : 0,
				*Entry.Description.ToString());
		}
		Text += TEXT("input_contract_end\n");
		OutText = MoveTemp(Text);
		return true;
	}

	bool SerializeSnapshotToJson(const FCirrovaAuthoringSnapshot& Snapshot, FString& OutJson, FString& OutError)
	{
		OutJson.Reset();
		OutError.Reset();
		if (!Snapshot.ModuleGraph)
		{
			OutError = TEXT("快照模块图为空，无法序列化。");
			return false;
		}
		FCirrovaAuthoringSnapshotJson Json;
		Json.SnapshotVersion = SnapshotJsonVersion;
		Json.InputContract = Snapshot.InputContract;
		if (!SerializeModuleGraphJson(*Snapshot.ModuleGraph, Json.ModuleGraphJson, OutError))
		{
			OutError = TEXT("module_graph: ") + OutError;
			return false;
		}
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

		bool bHasVersion = false;
		bool bHasGraph = false;
		bool bHasContract = false;
		int32 SnapshotVersion = 0;
		for (const TPair<FString, TSharedPtr<FJsonValue>>& Pair : JsonObject->Values)
		{
			if (Pair.Key.Equals(TEXT("snapshotVersion"), ESearchCase::IgnoreCase))
			{
				bHasVersion = true;
				double Number = 0.0;
				if (Pair.Value.IsValid()
					&& Pair.Value->TryGetNumber(Number)
					&& FMath::IsFinite(Number)
					&& Number == FMath::FloorToDouble(Number)
					&& Number >= static_cast<double>(MIN_int32)
					&& Number <= static_cast<double>(MAX_int32))
				{
					SnapshotVersion = static_cast<int32>(Number);
				}
			}
			else if (Pair.Key.Equals(TEXT("moduleGraphJson"), ESearchCase::IgnoreCase))
			{
				bHasGraph = true;
			}
			else if (Pair.Key.Equals(TEXT("inputContract"), ESearchCase::IgnoreCase))
			{
				bHasContract = true;
			}
			else
			{
				OutError = FString::Printf(TEXT("定义规范快照 JSON 包含未知字段：%s。"), *Pair.Key);
				return false;
			}
		}
		if (!bHasVersion || SnapshotVersion != SnapshotJsonVersion)
		{
			OutError = FString::Printf(TEXT("不支持的定义规范快照版本：%d（需要 %d）。"), SnapshotVersion, SnapshotJsonVersion);
			return false;
		}
		if (!bHasGraph || !bHasContract)
		{
			OutError = TEXT("定义规范快照缺少必需字段（moduleGraphJson/inputContract）。");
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
		if (Parsed.ModuleGraphJson.IsEmpty())
		{
			OutError = TEXT("定义规范快照模块图 JSON 为空。");
			return false;
		}

		UCirrovaModuleGraph* ParsedGraph = nullptr;
		FString GraphError;
		if (!DeserializeModuleGraphJson(Parsed.ModuleGraphJson, GetTransientPackage(), ParsedGraph, GraphError) || !ParsedGraph)
		{
			OutError = TEXT("module_graph: ") + GraphError;
			return false;
		}
		OutSnapshot.SetModuleGraph(ParsedGraph);
		OutSnapshot.InputContract = MoveTemp(Parsed.InputContract);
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

	bool FCirrovaDefinitionEditorValidation::HasErrors() const
	{
		return Diagnostics::HasError(Diagnostics) || ModuleGraph.HasErrors();
	}

	FCirrovaDefinitionEditorValidation ValidateDefinitionForEditor(const FCirrovaAuthoringSnapshot& Snapshot)
	{
		FCirrovaDefinitionEditorValidation Result;
		Result.ModuleGraph = ValidateModuleGraphForHost(Snapshot.ModuleGraph);
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : Result.ModuleGraph.Diagnostics)
		{
			AppendDiagnosticOnce(Result.Diagnostics, Diagnostic);
		}
		TArray<FCirrovaAuthoringDiagnostic> ExtensionDiagnostics;
		ValidateSnapshotExtensions(Snapshot, ExtensionDiagnostics);
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : ExtensionDiagnostics)
		{
			AppendDiagnosticOnce(Result.Diagnostics, Diagnostic);
		}

		UCirrovaVehicleDefinition* Temp = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
		ApplySnapshotToDefinition(Snapshot, Temp);
		TArray<FCirrovaDefinitionDiagnostic> DefinitionDiagnostics;
		FCirrovaDefinitionCompiler::ValidateStatic(Temp, DefinitionDiagnostics);
		for (const FCirrovaDefinitionDiagnostic& Source : DefinitionDiagnostics)
		{
			FCirrovaAuthoringDiagnostic Diagnostic;
			Diagnostic.Severity = Source.Severity;
			Diagnostic.Code = Source.Code;
			Diagnostic.Message = Source.Message;
			Diagnostic.Expected = Source.Expected;
			Diagnostic.Actual = Source.Actual;
			Diagnostic.SuggestedAction = Source.SuggestedAction;
			Diagnostic.RoleName = Source.RoleName;
			Diagnostic.AssetPath = Source.AssetPath;
			AppendDiagnosticOnce(Result.Diagnostics, MoveTemp(Diagnostic));
		}
		return Result;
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
			ValidateModuleGraphForHost(Snapshot.ModuleGraph);
		Text += FString::Printf(TEXT("图校验：%s\n"), Validation.bValid ? TEXT("通过") : TEXT("失败"));
		TArray<FCirrovaRoleDeclaration> DerivedDeclarations;
		TArray<FCirrovaRoleProviderBinding> DerivedBindings;
		if (Snapshot.ModuleGraph)
		{
			for (const FCirrovaGraphModule& Node : Snapshot.ModuleGraph->Modules)
			{
				if (!Node.bEnabled || !Node.Module) { continue; }
				const FString ModuleTypeText = Node.Module->TypeId.ToString();
				const FCirrovaModuleTypeInfo Info = BuildModuleTypeInfo(Node.Module->GetClass());
				Text += FString::Printf(TEXT("模块 %lld（%s）\n"), Node.StableId, *ModuleTypeText);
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
				for (const FCirrovaModuleRoleSlotDecl& Slot : Node.Module->RoleSlots)
				{
					if (Slot.SlotName.IsNone()) { continue; }
					const FName RoleName = GetEffectiveRoleName(Node, Slot.SlotName);
					FCirrovaRoleDeclaration Declaration;
					Declaration.RoleName = RoleName;
					Declaration.Type = Slot.RoleType;
					DerivedDeclarations.Add(Declaration);
					FCirrovaRoleProviderBinding Binding;
					Binding.RoleName = RoleName;
					Binding.ProviderKind = Slot.RoleType == ECirrovaRoleType::Wheel
						? ECirrovaRoleProviderKind::Wheel
						: ECirrovaRoleProviderKind::Module;
					Binding.StableId = Node.StableId;
					DerivedBindings.Add(Binding);
				}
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
			DerivedDeclarations, DerivedBindings, ProviderKeys, ConsumerTargets, ConsumerTargets.Num());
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
	}

	void FCirrovaAuthoringSession::InitializeFromSnapshot(const FCirrovaAuthoringSnapshot& InSnapshot)
	{
		Snapshot = InSnapshot;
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
		FCirrovaModuleGraphValidationResult Validation = ValidateModuleGraphForHost(Snapshot.ModuleGraph);
		TArray<FCirrovaAuthoringDiagnostic> ExtensionDiagnostics;
		ValidateSnapshotExtensions(Snapshot, ExtensionDiagnostics);
		for (FCirrovaAuthoringDiagnostic& Diagnostic : ExtensionDiagnostics)
		{
			AppendDiagnosticOnce(Validation.Diagnostics, MoveTemp(Diagnostic));
		}
		Validation.bValid = !Diagnostics::HasError(Validation.Diagnostics);
		return Validation;
	}

	FCirrovaDefinitionEditorValidation FCirrovaAuthoringSession::ValidateAll() const
	{
		return ValidateDefinitionForEditor(Snapshot);
	}

	int64 FCirrovaAuthoringSession::NextNodeId() const
	{
		int64 MaxId = 0;
		const UCirrovaModuleGraph* Graph = Snapshot.ModuleGraph;
		if (Graph)
		{
			for (const FCirrovaGraphSource& Source : Graph->Sources) { MaxId = FMath::Max(MaxId, Source.StableId); }
			for (const FCirrovaGraphModule& Module : Graph->Modules) { MaxId = FMath::Max(MaxId, Module.StableId); }
		}
		return MaxId + 1;
	}

	int64 FCirrovaAuthoringSession::NextEdgeId() const
	{
		int64 MaxId = 0;
		const UCirrovaModuleGraph* Graph = Snapshot.ModuleGraph;
		if (Graph)
		{
			for (const FCirrovaGraphEdge& Edge : Graph->Edges) { MaxId = FMath::Max(MaxId, Edge.StableId); }
		}
		return MaxId + 1;
	}

	bool FCirrovaAuthoringSession::NodeExists(const int64 NodeId) const
	{
		if (!Snapshot.ModuleGraph) { return false; }
		if (FindSourceNode(Snapshot.ModuleGraph, NodeId)) { return true; }
		return FindModuleNode(Snapshot.ModuleGraph, NodeId) != nullptr;
	}

	bool FCirrovaAuthoringSession::ValidateCurrentOrCandidate(
		const FCirrovaAuthoringSnapshot& Candidate,
		FCirrovaModuleGraphValidationResult& OutValidation
	) const
	{
		OutValidation = ValidateModuleGraphForHost(Candidate.ModuleGraph);
		TArray<FCirrovaAuthoringDiagnostic> ExtensionDiagnostics;
		ValidateSnapshotExtensions(Candidate, ExtensionDiagnostics);
		for (FCirrovaAuthoringDiagnostic& Diagnostic : ExtensionDiagnostics)
		{
			AppendDiagnosticOnce(OutValidation.Diagnostics, MoveTemp(Diagnostic));
		}
		OutValidation.bValid = !Diagnostics::HasError(OutValidation.Diagnostics);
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
		LastDiagnostics = bRequireValid ? Validation.Diagnostics : TArray<FCirrovaAuthoringDiagnostic>();
		return true;
	}

	bool FCirrovaAuthoringSession::CreateSource(
		const FName Channel,
		const int64 PreferredId,
		int64* OutCreatedId
	)
	{
		if (OutCreatedId) { *OutCreatedId = 0; }
		if (!IsValidControlName(Channel))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.SourceInvalid")), TEXT("输入源通道名不能为空或含空白。")) };
			return false;
		}
		if (Snapshot.ModuleGraph && Snapshot.ModuleGraph->Sources.ContainsByPredicate(
			[Channel](const FCirrovaGraphSource& Source) { return Source.Channel == Channel; }))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.SourceInvalid")), TEXT("输入源通道名已存在。")) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		UCirrovaModuleGraph* Graph = Candidate.GetMutableModuleGraph();
		FCirrovaGraphSource& Source = Graph->Sources.AddDefaulted_GetRef();
		Source.StableId = PreferredId > 0 ? PreferredId : FMath::Max(NextNodeId(), 1LL);
		if (Graph->Sources.ContainsByPredicate([&Source](const FCirrovaGraphSource& S) { return &S != &Source && S.StableId == Source.StableId; })
			|| Graph->Modules.ContainsByPredicate([&Source](const FCirrovaGraphModule& M) { return M.StableId == Source.StableId; }))
		{
			Source.StableId = FMath::Max(NextNodeId(), Source.StableId + 1);
		}
		Source.Channel = Channel;
		const bool bContractDeclaresChannel = Candidate.InputContract.ContainsByPredicate(
			[Channel](const FCirrovaInputContractEntry& Entry) { return Entry.Name == Channel; });
		if (!bContractDeclaresChannel)
		{
			FCirrovaInputContractEntry Entry;
			Entry.Name = Channel;
			Entry.Type = ECirrovaInputContractValueType::Float;
			Entry.MinValue = 0.0f;
			Entry.MaxValue = 1.0f;
			Entry.DefaultScalar = 0.0f;
			Entry.DefaultVector = FVector::ZeroVector;
			Entry.Semantics = FText::FromString(TEXT("模块图输入源通道"));
			Entry.Description = FText::FromString(TEXT("模块图输入源使用的标量通道。"));
			Candidate.InputContract.Add(MoveTemp(Entry));
		}
		if (!CommitCandidate(Candidate, false)) { return false; }
		if (OutCreatedId) { *OutCreatedId = Source.StableId; }
		return true;
	}

	bool FCirrovaAuthoringSession::CreateModule(
		UClass* ModuleClass,
		const int64 PreferredId,
		const FTransform& LocalTransform,
		int64* OutCreatedId
	)
	{
		if (OutCreatedId) { *OutCreatedId = 0; }
		if (!ModuleClass || !ModuleClass->IsChildOf(UCirrovaModule::StaticClass()) || ModuleClass->HasAnyClassFlags(CLASS_Abstract))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.InvalidClass")), TEXT("模块类必须是可实例化的 UCirrovaModule 子类。")) };
			return false;
		}
		if (!IsFiniteAuthoringTransform(LocalTransform))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.TransformInvalid")), TEXT("模块本地变换包含非有限分量。")) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		UCirrovaModuleGraph* Graph = Candidate.GetMutableModuleGraph();
		const int64 NewStableId = PreferredId > 0 ? PreferredId : FMath::Max(NextNodeId(), 1LL);
		if (Graph->Modules.ContainsByPredicate([NewStableId](const FCirrovaGraphModule& Node) { return Node.StableId == NewStableId; })
			|| Graph->Sources.ContainsByPredicate([NewStableId](const FCirrovaGraphSource& Source) { return Source.StableId == NewStableId; }))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.StableIdDuplicate")),
				FString::Printf(TEXT("模块节点 StableId %lld 已存在。"), NewStableId)) };
			return false;
		}
		UCirrovaModule* ModuleInstance = CreateModuleInstance(Graph, ModuleClass);
		if (!ModuleInstance)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.InstanceFailed")),
				FString::Printf(TEXT("无法创建模块实例 %s。"), *ModuleClass->GetPathName())) };
			return false;
		}
		FCirrovaGraphModule& Node = Graph->Modules.AddDefaulted_GetRef();
		Node.StableId = NewStableId;
		Node.bEnabled = true;
		Node.LocalTransform = LocalTransform;
		Node.Module = ModuleInstance;
		if (!CommitCandidate(Candidate, false)) { return false; }
		if (OutCreatedId) { *OutCreatedId = NewStableId; }
		return true;
	}

	bool FCirrovaAuthoringSession::CreateModule(
		const FName TypeId,
		const int64 PreferredId,
		const FTransform& LocalTransform,
		int64* OutCreatedId
	)
	{
		UClass* ModuleClass = FCirrovaModuleClassCatalog::Get().FindClassByTypeId(TypeId);
		if (!ModuleClass)
		{
			if (OutCreatedId) { *OutCreatedId = 0; }
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.UnknownType")),
				FString::Printf(TEXT("模块类型 %s 未在模块类目录中注册。"), *TypeId.ToString())) };
			return false;
		}
		return CreateModule(ModuleClass, PreferredId, LocalTransform, OutCreatedId);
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
		UCirrovaModuleGraph* Graph = Candidate.GetMutableModuleGraph();
		FCirrovaGraphEdge& Edge = Graph->Edges.AddDefaulted_GetRef();
		Edge.StableId = PreferredId > 0 ? PreferredId : NextEdgeId();
		if (Graph->Edges.ContainsByPredicate([&Edge](const FCirrovaGraphEdge& E) { return &E != &Edge && E.StableId == Edge.StableId; }))
		{
			Edge.StableId = NextEdgeId() + 1;
		}
		Edge.Source.NodeId = SourceNodeId;
		FName EffectiveSourcePort = SourcePort;
		if (EffectiveSourcePort.IsNone() && FindSourceNode(Graph, SourceNodeId))
		{
			EffectiveSourcePort = SourceValuePort;
		}
		Edge.Source.Port = EffectiveSourcePort;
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
		UCirrovaModuleGraph* Graph = Candidate.GetMutableModuleGraph();
		Graph->Sources.RemoveAll([NodeId](const FCirrovaGraphSource& Source) { return Source.StableId == NodeId; });
		Graph->Modules.RemoveAll([NodeId](const FCirrovaGraphModule& Node) { return Node.StableId == NodeId; });
		Graph->Edges.RemoveAll([NodeId](const FCirrovaGraphEdge& Edge)
		{
			return Edge.Source.NodeId == NodeId || Edge.Target.NodeId == NodeId;
		});
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::DeleteEdge(const int64 EdgeId)
	{
		if (!Snapshot.ModuleGraph || !Snapshot.ModuleGraph->Edges.ContainsByPredicate(
			[EdgeId](const FCirrovaGraphEdge& Edge) { return Edge.StableId == EdgeId; }))
		{
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		UCirrovaModuleGraph* Graph = Candidate.GetMutableModuleGraph();
		Graph->Edges.RemoveAll([EdgeId](const FCirrovaGraphEdge& Edge) { return Edge.StableId == EdgeId; });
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
		if (!Snapshot.ModuleGraph) { return false; }
		const int32 EdgeIndex = Snapshot.ModuleGraph->Edges.IndexOfByPredicate(
			[EdgeId](const FCirrovaGraphEdge& Edge) { return Edge.StableId == EdgeId; });
		if (EdgeIndex == INDEX_NONE) { return false; }
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		UCirrovaModuleGraph* Graph = Candidate.GetMutableModuleGraph();
		FCirrovaGraphEdge& Edge = Graph->Edges[EdgeIndex];
		Edge.Source.NodeId = NewSourceNodeId;
		Edge.Source.Port = NewSourcePort;
		Edge.Target.NodeId = NewTargetNodeId;
		Edge.Target.Port = NewTargetPort;
		return CommitCandidate(Candidate, true);
	}

	bool FCirrovaAuthoringSession::SetSourceChannel(const int64 SourceId, const FName Channel)
	{
		if (!Snapshot.ModuleGraph)
		{
			return false;
		}
		const int32 SourceIndex = Snapshot.ModuleGraph->Sources.IndexOfByPredicate(
			[SourceId](const FCirrovaGraphSource& Source) { return Source.StableId == SourceId; });
		if (SourceIndex == INDEX_NONE)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.SourceNotFound")),
				FString::Printf(TEXT("输入源节点 %lld 不存在。"), SourceId)) };
			return false;
		}
		if (!IsValidControlName(Channel))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.SourceInvalid")), TEXT("输入源通道名无效。")) };
			return false;
		}
		if (Snapshot.ModuleGraph->Sources.ContainsByPredicate([SourceId, Channel](const FCirrovaGraphSource& Source)
		{
			return Source.StableId != SourceId && Source.Channel == Channel;
		}))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.SourceInvalid")), TEXT("输入源通道名已存在。")) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		Candidate.GetMutableModuleGraph()->Sources[SourceIndex].Channel = Channel;
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetModuleEnabled(const int64 ModuleId, const bool bEnabled)
	{
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphModule* Node = FindModuleNode(Candidate.GetMutableModuleGraph(), ModuleId);
		if (!Node)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId)) };
			return false;
		}
		Node->bEnabled = bEnabled;
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetModuleTransform(const int64 ModuleId, const FTransform& LocalTransform)
	{
		if (!IsFiniteAuthoringTransform(LocalTransform))
		{
			auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Module.TransformInvalid")), TEXT("模块本地变换包含非有限分量。"));
			Diagnostic.NodeId = ModuleId;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphModule* Node = FindModuleNode(Candidate.GetMutableModuleGraph(), ModuleId);
		if (!Node)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId)) };
			return false;
		}
		Node->LocalTransform = LocalTransform;
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetModuleClass(const int64 ModuleId, UClass* ModuleClass)
	{
		if (!ModuleClass || !ModuleClass->IsChildOf(UCirrovaModule::StaticClass()) || ModuleClass->HasAnyClassFlags(CLASS_Abstract))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.InvalidClass")), TEXT("模块类必须是可实例化的 UCirrovaModule 子类。")) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		UCirrovaModuleGraph* Graph = Candidate.GetMutableModuleGraph();
		FCirrovaGraphModule* Node = FindModuleNode(Graph, ModuleId);
		if (!Node)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId)) };
			return false;
		}
		UCirrovaModule* OldModule = Node->Module;
		if (OldModule && OldModule->GetClass() == ModuleClass)
		{
			LastDiagnostics.Reset();
			return true;
		}
		UCirrovaModule* NewModule = CreateModuleInstance(Graph, ModuleClass);
		if (!NewModule)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.InstanceFailed")),
				FString::Printf(TEXT("无法创建模块实例 %s。"), *ModuleClass->GetPathName())) };
			return false;
		}
		if (OldModule)
		{
			for (TFieldIterator<FProperty> OldIt(OldModule->GetClass()); OldIt; ++OldIt)
			{
				FProperty* OldProperty = *OldIt;
				if (!OldProperty || IsBaseModulePropertyName(OldProperty->GetFName()) || !IsReflectableParameterProperty(OldProperty)) { continue; }
				FProperty* NewProperty = FindNonBaseProperty(NewModule->GetClass(), OldProperty->GetFName());
				if (!NewProperty || !NewProperty->SameType(OldProperty)) { continue; }
				const void* OldValue = OldProperty->ContainerPtrToValuePtr<void>(OldModule);
				void* NewValue = NewProperty->ContainerPtrToValuePtr<void>(NewModule);
				NewProperty->CopyCompleteValue(NewValue, OldValue);
			}
			if (UCirrovaPhysicsStrategy* OldPhysics = OldModule->GetPhysics())
			{
				if (UCirrovaPhysicsStrategy* NewPhysics = NewModule->GetPhysics())
				{
					for (TFieldIterator<FProperty> OldIt(OldPhysics->GetClass()); OldIt; ++OldIt)
					{
						FProperty* OldProperty = *OldIt;
						if (!OldProperty || !IsReflectableParameterProperty(OldProperty)) { continue; }
						FProperty* NewProperty = NewPhysics->GetClass()->FindPropertyByName(OldProperty->GetFName());
						if (!NewProperty || !NewProperty->SameType(OldProperty)) { continue; }
						const void* OldValue = OldProperty->ContainerPtrToValuePtr<void>(OldPhysics);
						void* NewValue = NewProperty->ContainerPtrToValuePtr<void>(NewPhysics);
						NewProperty->CopyCompleteValue(NewValue, OldValue);
					}
				}
			}
		}
		Node->Module = NewModule;
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetModuleParameter(const int64 ModuleId, const FName Parameter, const float Value)
	{
		if (!FMath::IsFinite(Value))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.ParameterInvalid")), TEXT("模块参数值非有限。")) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphModule* Node = FindModuleNode(Candidate.GetMutableModuleGraph(), ModuleId);
		if (!Node || !Node->Module)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId)) };
			return false;
		}
		const FParameterOwner Owner = FindModuleParameterOwner(Node->Module, Parameter);
		if (!Owner.Property || !Owner.Object)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.ParameterNotFound")),
				FString::Printf(TEXT("模块 %lld 不存在可编辑参数 %s。"), ModuleId, *Parameter.ToString())) };
			return false;
		}
		void* ValuePtr = Owner.Property->ContainerPtrToValuePtr<void>(Owner.Object);
		if (!SetNumericPropertyValue(Owner.Property, ValuePtr, Value))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.ParameterInvalid")),
				FString::Printf(TEXT("参数 %s 不是数值或布尔类型。"), *Parameter.ToString())) };
			return false;
		}
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetModuleParameterText(
		const int64 ModuleId,
		const FName Parameter,
		const FString& ValueText
	)
	{
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphModule* Node = FindModuleNode(Candidate.GetMutableModuleGraph(), ModuleId);
		if (!Node || !Node->Module)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId)) };
			return false;
		}
		const FParameterOwner Owner = FindModuleParameterOwner(Node->Module, Parameter);
		if (!Owner.Property || !Owner.Object)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.ParameterNotFound")),
				FString::Printf(TEXT("模块 %lld 不存在可编辑参数 %s。"), ModuleId, *Parameter.ToString())) };
			return false;
		}
		void* ValuePtr = Owner.Property->ContainerPtrToValuePtr<void>(Owner.Object);
		const TCHAR* Buffer = *ValueText;
		const TCHAR* Result = Owner.Property->ImportText_Direct(Buffer, ValuePtr, Owner.Object, PPF_None, nullptr);
		if (!Result)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.ParameterInvalid")),
				FString::Printf(TEXT("参数 %s 的文本值无法导入。"), *Parameter.ToString())) };
			return false;
		}
		while (*Result && FChar::IsWhitespace(*Result)) { ++Result; }
		if (*Result != TEXT('\0'))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.ParameterInvalid")),
				FString::Printf(TEXT("参数 %s 的文本值包含多余内容。"), *Parameter.ToString())) };
			return false;
		}
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::ResetModuleParameter(const int64 ModuleId, const FName Parameter)
	{
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphModule* Node = FindModuleNode(Candidate.GetMutableModuleGraph(), ModuleId);
		if (!Node || !Node->Module)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId)) };
			return false;
		}
		const FParameterOwner Owner = FindModuleParameterOwner(Node->Module, Parameter);
		if (!Owner.Property || !Owner.Object)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.ParameterNotFound")),
				FString::Printf(TEXT("模块 %lld 不存在可编辑参数 %s。"), ModuleId, *Parameter.ToString())) };
			return false;
		}
		const UClass* OwnerClass = Owner.Object->GetClass();
		const UObject* DefaultObject = OwnerClass ? OwnerClass->GetDefaultObject() : nullptr;
		FProperty* DefaultProperty = DefaultObject ? OwnerClass->FindPropertyByName(Parameter) : nullptr;
		void* ValuePtr = Owner.Property->ContainerPtrToValuePtr<void>(Owner.Object);
		if (DefaultObject && DefaultProperty)
		{
			const void* DefaultValuePtr = DefaultProperty->ContainerPtrToValuePtr<void>(const_cast<UObject*>(DefaultObject));
			Owner.Property->CopyCompleteValue(ValuePtr, DefaultValuePtr);
		}
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::SetModuleRoleName(
		const int64 ModuleId,
		const FName SlotName,
		const FName RoleName
	)
	{
		if (!IsValidControlName(SlotName))
		{
			auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Role.SlotInvalid")),
				FString::Printf(TEXT("模块 %lld 的角色槽名 %s 无效。"), ModuleId, *SlotName.ToString()));
			Diagnostic.NodeId = ModuleId;
			Diagnostic.Expected = TEXT("模块声明的角色槽名");
			Diagnostic.Actual = SlotName.ToString();
			LastDiagnostics = { Diagnostic };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphModule* Node = FindModuleNode(Candidate.GetMutableModuleGraph(), ModuleId);
		if (!Node || !Node->Module)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.NotFound")),
				FString::Printf(TEXT("模块节点 %lld 不存在。"), ModuleId)) };
			return false;
		}
		const int32 BindingIndex = Node->RoleBindings.IndexOfByPredicate(
			[SlotName](const FCirrovaModuleRoleBinding& Binding) { return Binding.SlotName == SlotName; });
		if (RoleName.IsNone())
		{
			if (BindingIndex == INDEX_NONE)
			{
				LastDiagnostics.Reset();
				return true;
			}
			Node->RoleBindings.RemoveAt(BindingIndex);
			return CommitCandidate(Candidate, false);
		}
		if (BindingIndex != INDEX_NONE && Node->RoleBindings[BindingIndex].RoleName == RoleName)
		{
			LastDiagnostics.Reset();
			return true;
		}
		if (!IsValidControlName(RoleName))
		{
			auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Role.NameInvalid")),
				FString::Printf(TEXT("模块 %lld 的角色名 %s 无效。"), ModuleId, *RoleName.ToString()));
			Diagnostic.NodeId = ModuleId;
			Diagnostic.RoleName = RoleName;
			Diagnostic.Expected = TEXT("非空、无空白且唯一的角色名");
			Diagnostic.Actual = RoleName.ToString();
			LastDiagnostics = { Diagnostic };
			return false;
		}
		const bool bSlotExists = Node->Module->RoleSlots.ContainsByPredicate(
			[SlotName](const FCirrovaModuleRoleSlotDecl& Slot) { return Slot.SlotName == SlotName; });
		if (!bSlotExists)
		{
			auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Role.SlotUnknown")),
				FString::Printf(TEXT("模块 %lld 的角色槽 %s 不在模块角色槽中。"), ModuleId, *SlotName.ToString()));
			Diagnostic.NodeId = ModuleId;
			Diagnostic.RoleName = RoleName;
			Diagnostic.Expected = TEXT("模块声明的角色槽");
			Diagnostic.Actual = SlotName.ToString();
			LastDiagnostics = { Diagnostic };
			return false;
		}
		if (BindingIndex != INDEX_NONE)
		{
			Node->RoleBindings[BindingIndex].RoleName = RoleName;
		}
		else
		{
			FCirrovaModuleRoleBinding& Binding = Node->RoleBindings.AddDefaulted_GetRef();
			Binding.SlotName = SlotName;
			Binding.RoleName = RoleName;
		}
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
			auto Diagnostic = Diagnostics::MakeError(FName(TEXT("InputContract.InvalidEntry")),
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
			auto Diagnostic = Diagnostics::MakeError(FName(TEXT("InputContract.InvalidEntry")),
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
			auto Diagnostic = Diagnostics::MakeError(FName(TEXT("InputContract.DuplicateName")),
				FString::Printf(TEXT("输入契约条目 %s 已存在。"), *NewName.ToString()));
			Diagnostic.ChannelName = NewName;
			LastDiagnostics = { Diagnostic };
			return false;
		}
		return RenameChannelInternal(OldName, NewName);
	}

	bool FCirrovaAuthoringSession::RenameChannel(const FName OldChannel, const FName NewChannel)
	{
		return RenameChannelInternal(OldChannel, NewChannel);
	}

	bool FCirrovaAuthoringSession::RenameChannelInternal(const FName OldChannel, const FName NewChannel)
	{
		if (OldChannel.IsNone() || !IsValidControlName(NewChannel))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Channel.Invalid")), TEXT("通道名无效或包含空白字符。")) };
			return false;
		}
		if (OldChannel == NewChannel)
		{
			LastDiagnostics.Reset();
			return true;
		}
		if (!Snapshot.ModuleGraph)
		{
			return false;
		}
		const bool bDuplicate = Snapshot.ModuleGraph->Sources.ContainsByPredicate(
			[NewChannel](const FCirrovaGraphSource& Source) { return Source.Channel == NewChannel; })
			|| Snapshot.InputContract.ContainsByPredicate(
			[NewChannel](const FCirrovaInputContractEntry& Entry) { return Entry.Name == NewChannel; });
		if (bDuplicate)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Channel.Duplicate")),
				FString::Printf(TEXT("通道 %s 已存在。"), *NewChannel.ToString())) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		UCirrovaModuleGraph* Graph = Candidate.GetMutableModuleGraph();
		int32 RenamedCount = 0;
		for (FCirrovaGraphSource& Source : Graph->Sources)
		{
			if (Source.Channel == OldChannel) { Source.Channel = NewChannel; ++RenamedCount; }
		}
		for (FCirrovaInputContractEntry& Entry : Candidate.InputContract)
		{
			if (Entry.Name == OldChannel) { Entry.Name = NewChannel; ++RenamedCount; }
		}
		if (RenamedCount == 0)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Channel.NotFound")),
				FString::Printf(TEXT("通道 %s 不存在。"), *OldChannel.ToString())) };
			return false;
		}
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::CopyNodes(const TArray<int64>& NodeIds)
	{
		if (!Snapshot.ModuleGraph) { return false; }
		UCirrovaModuleGraph* TempGraph = NewObject<UCirrovaModuleGraph>(GetTransientPackage(), NAME_None, RF_Transactional);
		TStrongObjectPtr<UCirrovaModuleGraph> TempGuard(TempGraph);
		TSet<int64> IdSet;
		for (const int64 NodeId : NodeIds) { IdSet.Add(NodeId); }

		for (const FCirrovaGraphSource& Source : Snapshot.ModuleGraph->Sources)
		{
			if (IdSet.Contains(Source.StableId)) { TempGraph->Sources.Add(Source); }
		}
		for (const FCirrovaGraphModule& Node : Snapshot.ModuleGraph->Modules)
		{
			if (IdSet.Contains(Node.StableId)) { TempGraph->Modules.Add(Node); }
		}
		for (const FCirrovaGraphEdge& Edge : Snapshot.ModuleGraph->Edges)
		{
			if (IdSet.Contains(Edge.Source.NodeId) && IdSet.Contains(Edge.Target.NodeId))
			{
				TempGraph->Edges.Add(Edge);
			}
		}
		const int32 NodeCount = TempGraph->Sources.Num() + TempGraph->Modules.Num();
		if (NodeCount == 0) { return false; }

		FString Json;
		FString Error;
		if (!SerializeModuleGraphJson(*TempGraph, Json, Error))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Clipboard.CopyFailed")),
				Error.IsEmpty() ? TEXT("无法序列化复制节点。") : Error) };
			return false;
		}
		Clipboard.GraphJson = MoveTemp(Json);
		Clipboard.NodeCount = NodeCount;
		return true;
	}

	TArray<int64> FCirrovaAuthoringSession::PasteClipboard()
	{
		TArray<int64> CreatedIds;
		if (Clipboard.GraphJson.IsEmpty() || Clipboard.NodeCount <= 0) { return CreatedIds; }

		UCirrovaModuleGraph* TempGraph = nullptr;
		FString Error;
		if (!DeserializeModuleGraphJson(Clipboard.GraphJson, GetTransientPackage(), TempGraph, Error) || !TempGraph)
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Clipboard.PasteFailed")),
				Error.IsEmpty() ? TEXT("无法反序列化剪贴板模块图。") : Error) };
			return CreatedIds;
		}
		TStrongObjectPtr<UCirrovaModuleGraph> TempGuard(TempGraph);

		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		UCirrovaModuleGraph* Graph = Candidate.GetMutableModuleGraph();

		int64 MaxNodeId = 0;
		for (const FCirrovaGraphSource& Source : Graph->Sources) { MaxNodeId = FMath::Max(MaxNodeId, Source.StableId); }
		for (const FCirrovaGraphModule& Node : Graph->Modules) { MaxNodeId = FMath::Max(MaxNodeId, Node.StableId); }
		int64 NextNode = MaxNodeId + 1;
		int64 MaxEdgeId = 0;
		for (const FCirrovaGraphEdge& Edge : Graph->Edges) { MaxEdgeId = FMath::Max(MaxEdgeId, Edge.StableId); }
		int64 NextEdge = MaxEdgeId + 1;

		TMap<int64, int64> OldToNew;
		for (const FCirrovaGraphSource& Source : TempGraph->Sources)
		{
			FCirrovaGraphSource NewSource = Source;
			const bool bChannelExists = Graph->Sources.ContainsByPredicate(
				[&Source](const FCirrovaGraphSource& ExistingSource)
				{
					return ExistingSource.Channel == Source.Channel;
				});
			if (bChannelExists)
			{
				int32 Suffix = 1;
				FName UniqueChannel;
				do
				{
					UniqueChannel = FName(*FString::Printf(TEXT("%s_%d"), *Source.Channel.ToString(), Suffix++));
				}
				while (Graph->Sources.ContainsByPredicate(
					[UniqueChannel](const FCirrovaGraphSource& ExistingSource)
					{
						return ExistingSource.Channel == UniqueChannel;
					}));
				NewSource.Channel = UniqueChannel;
			}
			NewSource.StableId = NextNode++;
			OldToNew.Add(Source.StableId, NewSource.StableId);
			Graph->Sources.Add(NewSource);
			if (!Candidate.InputContract.ContainsByPredicate(
				[&NewSource](const FCirrovaInputContractEntry& Entry) { return Entry.Name == NewSource.Channel; }))
			{
				FCirrovaInputContractEntry Entry;
				Entry.Name = NewSource.Channel;
				Entry.Type = ECirrovaInputContractValueType::Float;
				Entry.MinValue = 0.0f;
				Entry.MaxValue = 1.0f;
				Entry.DefaultScalar = 0.0f;
				Entry.DefaultVector = FVector::ZeroVector;
				Entry.Semantics = FText::FromString(TEXT("模块图输入源通道"));
				Entry.Description = FText::FromString(TEXT("模块图输入源使用的标量通道。"));
				Candidate.InputContract.Add(MoveTemp(Entry));
			}
			CreatedIds.Add(NewSource.StableId);
		}

		for (const FCirrovaGraphModule& Node : TempGraph->Modules)
		{
			if (!Node.Module) { continue; }
			UCirrovaModule* NewModule = DuplicateObject<UCirrovaModule>(Node.Module.Get(), Graph);
			if (!NewModule)
			{
				continue;
			}
			NewModule->InitializeModuleInstance();
			FCirrovaGraphModule NewNode = Node;
			const int64 NewStableId = NextNode++;
			NewNode.StableId = NewStableId;
			NewNode.RoleBindings.Reset();
			NewNode.Module = NewModule;
			OldToNew.Add(Node.StableId, NewStableId);
			Graph->Modules.Add(MoveTemp(NewNode));
			CreatedIds.Add(NewStableId);
		}

		for (const FCirrovaGraphEdge& SourceEdge : TempGraph->Edges)
		{
			const int64* NewSource = OldToNew.Find(SourceEdge.Source.NodeId);
			const int64* NewTarget = OldToNew.Find(SourceEdge.Target.NodeId);
			if (!NewSource || !NewTarget) { continue; }
			FCirrovaGraphEdge Edge = SourceEdge;
			Edge.StableId = NextEdge++;
			Edge.Source.NodeId = *NewSource;
			Edge.Target.NodeId = *NewTarget;
			Graph->Edges.Add(Edge);
		}

		if (!CommitCandidate(Candidate, true))
		{
			return TArray<int64>();
		}
		return CreatedIds;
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
		return SuggestModuleConnections(Snapshot.ModuleGraph, SourceNodeId, SourcePort);
	}

	FCirrovaDiagnosticJumpTarget FCirrovaAuthoringSession::ResolveJumpTarget(
		const FCirrovaAuthoringDiagnostic& Diagnostic
	) const
	{
		FCirrovaDiagnosticJumpTarget Target;
		if (!Snapshot.ModuleGraph) { return Target; }
		if (Diagnostic.NodeId > 0)
		{
			if (FindSourceNode(Snapshot.ModuleGraph, Diagnostic.NodeId))
			{
				Target.bResolved = true;
				Target.FocusKind = FName(TEXT("SourceNode"));
				Target.GraphKind = FName(TEXT("ModuleGraph"));
				Target.NodeId = Diagnostic.NodeId;
				Target.PortName = Diagnostic.PortName;
				Target.Label = FString::Printf(TEXT("模块图输入源节点 %lld"), Diagnostic.NodeId);
				return Target;
			}
			if (const FCirrovaGraphModule* Node = FindModuleNode(Snapshot.ModuleGraph, Diagnostic.NodeId))
			{
				Target.bResolved = true;
				Target.FocusKind = FName(TEXT("ModuleNode"));
				Target.GraphKind = FName(TEXT("ModuleGraph"));
				Target.NodeId = Diagnostic.NodeId;
				Target.PortName = Diagnostic.PortName;
				const FName TypeId = Node->Module ? Node->Module->TypeId : NAME_None;
				Target.Label = FString::Printf(TEXT("模块节点 %lld（%s）"), Diagnostic.NodeId, *TypeId.ToString());
				return Target;
			}
		}
		if (Diagnostic.EdgeId > 0 && Snapshot.ModuleGraph->Edges.ContainsByPredicate(
			[&Diagnostic](const FCirrovaGraphEdge& Edge) { return Edge.StableId == Diagnostic.EdgeId; }))
		{
			Target.bResolved = true;
			Target.FocusKind = FName(TEXT("Edge"));
			Target.GraphKind = FName(TEXT("ModuleGraph"));
			Target.EdgeId = Diagnostic.EdgeId;
			Target.PortName = Diagnostic.PortName;
			Target.Label = FString::Printf(TEXT("模块图边 %lld"), Diagnostic.EdgeId);
			return Target;
		}
		if (!Diagnostic.RoleName.IsNone())
		{
			for (const FCirrovaGraphModule& Node : Snapshot.ModuleGraph->Modules)
			{
				for (const FCirrovaModuleRoleBinding& Binding : Node.RoleBindings)
				{
					if (Binding.RoleName == Diagnostic.RoleName)
					{
						Target.bResolved = true;
						Target.FocusKind = FName(TEXT("Role"));
						Target.GraphKind = FName(TEXT("ModuleGraph"));
						Target.NodeId = Node.StableId;
						Target.RoleName = Diagnostic.RoleName;
						Target.PortName = Diagnostic.PortName;
						Target.Label = FString::Printf(TEXT("模块 %lld 角色槽 %s（%s）"),
							Node.StableId, *Binding.SlotName.ToString(), *Diagnostic.RoleName.ToString());
						return Target;
					}
				}
				if (!Node.Module) { continue; }
				for (const FCirrovaModuleRoleSlotDecl& Slot : Node.Module->RoleSlots)
				{
					if (Slot.SlotName.IsNone() || GetEffectiveRoleName(Node, Slot.SlotName) != Diagnostic.RoleName) { continue; }
					Target.bResolved = true;
					Target.FocusKind = FName(TEXT("Role"));
					Target.GraphKind = FName(TEXT("ModuleGraph"));
					Target.NodeId = Node.StableId;
					Target.RoleName = Diagnostic.RoleName;
					Target.PortName = Diagnostic.PortName;
					Target.Label = FString::Printf(TEXT("模块 %lld 角色槽 %s（%s）"),
						Node.StableId, *Slot.SlotName.ToString(), *Diagnostic.RoleName.ToString());
					return Target;
				}
			}
			Target.bResolved = true;
			Target.FocusKind = FName(TEXT("Role"));
			Target.GraphKind = FName(TEXT("Role"));
			Target.RoleName = Diagnostic.RoleName;
			Target.PortName = Diagnostic.PortName;
			Target.Label = FString::Printf(TEXT("角色 %s"), *Diagnostic.RoleName.ToString());
			return Target;
		}
		if (!Diagnostic.ChannelName.IsNone())
		{
			if (Snapshot.ModuleGraph->Sources.ContainsByPredicate(
				[&Diagnostic](const FCirrovaGraphSource& Source) { return Source.Channel == Diagnostic.ChannelName; }))
			{
				Target.bResolved = true;
				Target.FocusKind = FName(TEXT("Channel"));
				Target.GraphKind = FName(TEXT("ModuleGraph"));
				Target.ChannelName = Diagnostic.ChannelName;
				Target.PortName = Diagnostic.PortName;
				Target.Label = FString::Printf(TEXT("输入源通道 %s"), *Diagnostic.ChannelName.ToString());
				return Target;
			}
			if (Snapshot.InputContract.ContainsByPredicate(
				[&Diagnostic](const FCirrovaInputContractEntry& Entry) { return Entry.Name == Diagnostic.ChannelName; }))
			{
				Target.bResolved = true;
				Target.FocusKind = FName(TEXT("Channel"));
				Target.GraphKind = FName(TEXT("InputContract"));
				Target.ChannelName = Diagnostic.ChannelName;
				Target.PortName = Diagnostic.PortName;
				Target.Label = FString::Printf(TEXT("输入契约条目 %s"), *Diagnostic.ChannelName.ToString());
				return Target;
			}
		}
		return Target;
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

		AddCategory(TEXT("ModuleClasses"));
		AddCategory(TEXT("PhysicsStrategies"));
		AddCategory(TEXT("ModuleGraph"));
		AddCategory(TEXT("Definition"));
		AddCategory(TEXT("BehaviorClasses"));
		AddCategory(TEXT("Presentation"));
		AddCategory(TEXT("SoftReferences"));
		AddCategory(TEXT("SerializationGuard"));

		const FCirrovaAuthoringSnapshot& Snapshot = Input.Snapshot;
		if (!Snapshot.ModuleGraph)
		{
			AddDiag(Diagnostics::MakeError(FName(TEXT("Cook.MissingModuleGraph")), TEXT("快照缺少模块图。")));
		}
		else
		{
			for (const FCirrovaGraphModule& Node : Snapshot.ModuleGraph->Modules)
			{
				if (!Node.Module)
				{
					auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingModuleType")),
						FString::Printf(TEXT("模块 %lld 缺少模块实例。"), Node.StableId));
					Diagnostic.NodeId = Node.StableId;
					Diagnostic.Expected = TEXT("valid module instance");
					Diagnostic.Actual = TEXT("null");
					Diagnostic.SuggestedAction = TEXT("为模块节点指定可加载的模块类");
					AddDiag(MoveTemp(Diagnostic));
					continue;
				}
				UClass* ModuleClass = Node.Module->GetClass();
				if (!ModuleClass || !StaticLoadClass(UCirrovaModule::StaticClass(), nullptr, *ModuleClass->GetPathName()))
				{
					auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingModuleClass")),
						FString::Printf(TEXT("模块 %lld 的模块类 %s 无法加载。"),
							Node.StableId, ModuleClass ? *ModuleClass->GetPathName() : TEXT("<null>")));
					Diagnostic.NodeId = Node.StableId;
					Diagnostic.Expected = TEXT("可加载的 UCirrovaModule 子类");
					Diagnostic.Actual = ModuleClass ? ModuleClass->GetPathName() : TEXT("<null>");
					Diagnostic.SuggestedAction = TEXT("启用对应插件/模块或重新指定模块类");
					AddDiag(MoveTemp(Diagnostic));
				}
				FString ContractError;
				if (!Node.Module->ValidateModuleContract(ContractError))
				{
					auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.InvalidModuleContract")),
						FString::Printf(TEXT("模块 %lld 契约无效：%s"), Node.StableId, *ContractError));
					Diagnostic.NodeId = Node.StableId;
					Diagnostic.Expected = TEXT("有效的模块契约");
					Diagnostic.Actual = ContractError;
					Diagnostic.SuggestedAction = TEXT("修正模块类端口/角色槽/输出与物理策略");
					AddDiag(MoveTemp(Diagnostic));
				}
				UCirrovaPhysicsStrategy* Physics = Node.Module->GetPhysics();
				if (!Physics)
				{
					auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingPhysicsStrategy")),
						FString::Printf(TEXT("模块 %lld 缺少物理策略实例。"), Node.StableId));
					Diagnostic.NodeId = Node.StableId;
					Diagnostic.Expected = TEXT("UCirrovaPhysicsStrategy 实例");
					Diagnostic.Actual = TEXT("null");
					Diagnostic.SuggestedAction = TEXT("为模块配置可加载的物理策略类");
					AddDiag(MoveTemp(Diagnostic));
				}
				else if (!StaticLoadClass(UCirrovaPhysicsStrategy::StaticClass(), nullptr, *Physics->GetClass()->GetPathName()))
				{
					auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingPhysicsStrategyClass")),
						FString::Printf(TEXT("模块 %lld 的物理策略类 %s 无法加载。"),
							Node.StableId, *Physics->GetClass()->GetPathName()));
					Diagnostic.NodeId = Node.StableId;
					Diagnostic.Expected = TEXT("可加载的 UCirrovaPhysicsStrategy 子类");
					Diagnostic.Actual = Physics->GetClass()->GetPathName();
					Diagnostic.SuggestedAction = TEXT("启用对应插件/模块或重新指定物理策略类");
					AddDiag(MoveTemp(Diagnostic));
				}

				for (const TObjectPtr<UCirrovaGameplayBehavior>& BehaviorPtr : Node.Module->GameplayBehaviors)
				{
					UCirrovaGameplayBehavior* Behavior = BehaviorPtr.Get();
					if (!Behavior) { continue; }
					if (!Behavior->GetClass()->IsChildOf(UCirrovaGameplayBehavior::StaticClass())
						|| !StaticLoadClass(UCirrovaGameplayBehavior::StaticClass(), nullptr, *Behavior->GetClass()->GetPathName()))
					{
						auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingBehaviorClass")),
							FString::Printf(TEXT("模块 %lld 的玩法行为类 %s 无法加载。"),
								Node.StableId, *Behavior->GetClass()->GetPathName()));
						Diagnostic.NodeId = Node.StableId;
						Diagnostic.Expected = TEXT("可加载的 UCirrovaGameplayBehavior 子类");
						Diagnostic.Actual = Behavior->GetClass()->GetPathName();
						Diagnostic.SuggestedAction = TEXT("启用对应插件/模块或重新指定行为类");
						AddDiag(MoveTemp(Diagnostic));
					}
				}

				if (!Node.Module->PresentationHandlerClass.IsNull())
				{
					const FString HandlerPath = Node.Module->PresentationHandlerClass.ToSoftObjectPath().ToString();
					UClass* HandlerClass = StaticLoadClass(UCirrovaPresentationHandler::StaticClass(), nullptr, *HandlerPath);
					if (!HandlerClass)
					{
						auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingPresentationHandlerClass")),
							FString::Printf(TEXT("模块 %lld 的表现处理类 %s 无法加载。"), Node.StableId, *HandlerPath));
						Diagnostic.NodeId = Node.StableId;
						Diagnostic.Expected = TEXT("可加载的 UCirrovaPresentationHandler 子类");
						Diagnostic.Actual = HandlerPath;
						Diagnostic.SuggestedAction = TEXT("启用对应插件/模块或重新指定表现处理类");
						AddDiag(MoveTemp(Diagnostic));
					}
				}
			}
		}

		const FCirrovaModuleGraphValidationResult GraphValidation = ValidateModuleGraphForHost(Snapshot.ModuleGraph);
		if (!GraphValidation.bValid)
		{
			for (const FCirrovaAuthoringDiagnostic& Diagnostic : GraphValidation.Diagnostics)
			{
				if (Diagnostic.IsError()) { AddDiag(Diagnostic); }
			}
		}

		{
			TArray<FCirrovaAuthoringDiagnostic> SnapshotDiagnostics;
			ValidateSnapshotExtensions(Snapshot, SnapshotDiagnostics);
			for (FCirrovaAuthoringDiagnostic& Diagnostic : SnapshotDiagnostics)
			{
				AddDiag(MoveTemp(Diagnostic));
			}
		}

		{
			UCirrovaVehicleDefinition* TransientDefinition = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
			ApplySnapshotToDefinition(Snapshot, TransientDefinition);
			TArray<FCirrovaDefinitionDiagnostic> DefinitionDiagnostics;
			FCirrovaDefinitionCompiler::ValidateStatic(TransientDefinition, DefinitionDiagnostics);
			for (const FCirrovaDefinitionDiagnostic& Source : DefinitionDiagnostics)
			{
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
		}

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
				auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingBehaviorClass")),
					FString::Printf(TEXT("行为类 %s 无法加载。"), *ClassPath));
				Diagnostic.Expected = TEXT("可加载的 UClass（含插件/项目行为类）");
				Diagnostic.Actual = ClassPath;
				Diagnostic.SuggestedAction = TEXT("启用对应插件/模块、修复类引用或重新指定行为类");
				AddDiag(MoveTemp(Diagnostic));
			}
			else if (!LoadedClass->IsChildOf(UCirrovaGameplayBehavior::StaticClass()))
			{
				AddDiag(Diagnostics::MakeError(FName(TEXT("Cook.InvalidBehaviorClass")),
					FString::Printf(TEXT("行为引用 %s 不是 UCirrovaGameplayBehavior 子类。"), *ClassPath)));
			}
		}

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
				auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingSoftReference")),
					FString::Printf(TEXT("软引用 %s 无法解析/加载。"), *SoftPath.ToString()));
				Diagnostic.Expected = TEXT("可加载的软引用资产或类");
				Diagnostic.Actual = SoftPath.ToString();
				Diagnostic.SuggestedAction = TEXT("检查资产路径、Cook 目录与依赖插件是否启用");
				AddDiag(MoveTemp(Diagnostic));
			}
		}

		if (Snapshot.ModuleGraph)
		{
			FString GraphJson;
			FString GraphJsonError;
			if (SerializeModuleGraphJson(*Snapshot.ModuleGraph, GraphJson, GraphJsonError))
			{
				TArray<FCirrovaAuthoringDiagnostic> ScanDiagnostics;
				ScanForbiddenRuntimeReferences(GraphJson, ScanDiagnostics);
				for (FCirrovaAuthoringDiagnostic& Diagnostic : ScanDiagnostics) { AddDiag(MoveTemp(Diagnostic)); }
			}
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
				auto Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.ForbiddenRuntimeProperty")),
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

	bool FindForbiddenSerializedProperties(const UStruct* Struct, TArray<FString>& OutPropertyPaths)
	{
		OutPropertyPaths.Reset();
		TSet<const UStruct*> Visited;
		const auto Collect = [&OutPropertyPaths, &Visited](const UStruct* InStruct, const FString& Prefix, auto&& Self) -> void
		{
			if (!InStruct || Visited.Contains(InStruct)) { return; }
			Visited.Add(InStruct);
			for (TFieldIterator<FProperty> It(InStruct); It; ++It)
			{
				const FProperty* Property = *It;
				const FString Path = Prefix.IsEmpty() ? Property->GetName() : Prefix + TEXT(".") + Property->GetName();
				const FString TypeText = Property->GetCPPType();
				FString Token;
				if (IsForbiddenToken(TypeText, Token) || IsForbiddenToken(Path, Token))
				{
					OutPropertyPaths.Add(FString::Printf(TEXT("%s（类型 %s 命中禁用标记 %s）"), *Path, *TypeText, *Token));
				}
				if (const FStructProperty* StructProperty = CastField<FStructProperty>(Property))
				{
					Self(StructProperty->Struct, Path, Self);
				}
				if (const FArrayProperty* ArrayProperty = CastField<FArrayProperty>(Property))
				{
					if (ArrayProperty->Inner)
					{
						if (const FStructProperty* InnerStruct = CastField<FStructProperty>(ArrayProperty->Inner))
						{
							Self(InnerStruct->Struct, Path, Self);
						}
					}
				}
			}
		};
		Collect(Struct, FString(), Collect);
		return OutPropertyPaths.IsEmpty();
	}

	bool ScanForbiddenRuntimeReferences(const FString& Text, TArray<FCirrovaAuthoringDiagnostic>& OutDiagnostics)
	{
		FString Token;
		if (!IsForbiddenToken(Text, Token))
		{
			return true;
		}
		auto Diagnostic = Diagnostics::MakeError(
			FName(TEXT("Cook.ForbiddenRuntimeReference")),
			FString::Printf(TEXT("规范序列化数据包含禁止的运行时/编辑器图节点标记：%s。"), *Token));
		Diagnostic.Expected = TEXT("仅包含可序列化规范字段（模块图/输入契约/定义/参数）");
		Diagnostic.Actual = Token;
		Diagnostic.SuggestedAction = TEXT("从保存数据中移除 PT 指针、运行时句柄或编辑器图节点；只保存稳定 ID 与规范字段");
		OutDiagnostics.Add(MoveTemp(Diagnostic));
		return false;
	}
}
