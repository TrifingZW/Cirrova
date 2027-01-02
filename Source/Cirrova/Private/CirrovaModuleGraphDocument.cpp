#include "CirrovaModuleGraphDocument.h"

#include "CirrovaGameplayBehavior.h"
#include "CirrovaPhysicsStrategy.h"
#include "Dom/JsonObject.h"
#include "Policies/CondensedJsonPrintPolicy.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "UObject/Class.h"
#include "UObject/PropertyPortFlags.h"
#include "UObject/StrongObjectPtr.h"
#include "UObject/UObjectGlobals.h"
#include "UObject/UnrealType.h"

#include <initializer_list>

namespace
{
	constexpr int32 GraphJsonVersion = 4;
	constexpr int32 MaxSources = 256;
	constexpr int32 MaxModules = 1024;
	constexpr int32 MaxEdges = MaxModules * 4;
	constexpr int32 MaxJsonChars = 8 * 1024 * 1024;

	bool Fail(FString& OutError, const FString& Message)
	{
		OutError = Message;
		return false;
	}

	bool IsSkippedProperty(const FProperty* Property)
	{
		return Property->HasAnyPropertyFlags(CPF_Transient | CPF_DuplicateTransient);
	}

	bool ContainsInstancedObjects(const FProperty* Property)
	{
		if (Property->HasAnyPropertyFlags(CPF_InstancedReference))
		{
			return true;
		}
		if (const FArrayProperty* Array = CastField<FArrayProperty>(Property))
		{
			return Array->Inner && Array->Inner->HasAnyPropertyFlags(CPF_InstancedReference);
		}
		return false;
	}

	FProperty* FindClassProperty(const UClass* Class, const FName Name)
	{
		for (TFieldIterator<FProperty> It(Class); It; ++It)
		{
			if (*It && (*It)->GetFName() == Name)
			{
				return *It;
			}
		}
		return nullptr;
	}

	bool ExportObjectProperties(
		const UObject* Object,
		const FName SkipProperty,
		const bool bSkipInstanced,
		const TSharedRef<FJsonObject>& OutProperties
	)
	{
		for (TFieldIterator<FProperty> It(Object->GetClass()); It; ++It)
		{
			FProperty* Property = *It;
			if (!Property || IsSkippedProperty(Property))
			{
				continue;
			}
			if (!SkipProperty.IsNone() && Property->GetFName() == SkipProperty)
			{
				continue;
			}
			if (bSkipInstanced && ContainsInstancedObjects(Property))
			{
				continue;
			}
			const void* ValuePtr = Property->ContainerPtrToValuePtr<void>(const_cast<UObject*>(Object));
			FString Text;
			Property->ExportTextItem_Direct(Text, ValuePtr, nullptr, const_cast<UObject*>(Object), PPF_None, nullptr);
			OutProperties->SetStringField(Property->GetName(), Text);
		}
		return true;
	}

	bool ImportObjectProperties(
		UObject* Object,
		const TSharedRef<FJsonObject>& Properties,
		const FName SkipProperty,
		const bool bSkipInstanced,
		FString& OutError
	)
	{
		for (const TPair<FString, TSharedPtr<FJsonValue>>& Pair : Properties->Values)
		{
			FProperty* Property = FindClassProperty(Object->GetClass(), FName(*Pair.Key));
			if (!Property)
			{
				return Fail(OutError, FString::Printf(
					TEXT("对象 %s 上不存在属性 %s。"),
					*Object->GetClass()->GetName(),
					*Pair.Key));
			}
			if (IsSkippedProperty(Property)
				|| (!SkipProperty.IsNone() && Property->GetFName() == SkipProperty)
				|| (bSkipInstanced && ContainsInstancedObjects(Property)))
			{
				continue;
			}
			if (!Pair.Value.IsValid() || Pair.Value->Type != EJson::String)
			{
				return Fail(OutError, FString::Printf(TEXT("属性 %s 的文本值必须是字符串。"), *Pair.Key));
			}
			const FString Text = Pair.Value->AsString();
			void* ValuePtr = Property->ContainerPtrToValuePtr<void>(Object);
			const TCHAR* Buffer = *Text;
			const TCHAR* Result = Property->ImportText_Direct(Buffer, ValuePtr, Object, PPF_None, nullptr);
			if (!Result)
			{
				return Fail(OutError, FString::Printf(TEXT("属性 %s 文本导入失败。"), *Pair.Key));
			}
			while (*Result && FChar::IsWhitespace(*Result))
			{
				++Result;
			}
			if (*Result != TEXT('\0'))
			{
				return Fail(OutError, FString::Printf(TEXT("属性 %s 文本存在多余内容。"), *Pair.Key));
			}
		}
		return true;
	}

	FString OptionalNameToString(const FName Name)
	{
		return Name.IsNone() ? FString() : Name.ToString();
	}

	bool ReadNameString(const FString& Text, FName& OutName)
	{
		if (Text.IsEmpty())
		{
			OutName = NAME_None;
			return true;
		}
		OutName = FName(*Text);
		return !OutName.IsNone();
	}

	TArray<TSharedPtr<FJsonValue>> MakeNumberArray(const std::initializer_list<double> Values)
	{
		TArray<TSharedPtr<FJsonValue>> Result;
		Result.Reserve(static_cast<int32>(Values.size()));
		for (const double Value : Values)
		{
			Result.Add(MakeShared<FJsonValueNumber>(Value));
		}
		return Result;
	}

	TSharedRef<FJsonObject> WriteTransform(const FTransform& Transform)
	{
		TSharedRef<FJsonObject> Result = MakeShared<FJsonObject>();
		const FVector Translation = Transform.GetTranslation();
		const FQuat Rotation = Transform.GetRotation();
		const FVector Scale = Transform.GetScale3D();
		Result->SetArrayField(TEXT("Translation"), MakeNumberArray({ Translation.X, Translation.Y, Translation.Z }));
		Result->SetArrayField(TEXT("Rotation"), MakeNumberArray({ Rotation.X, Rotation.Y, Rotation.Z, Rotation.W }));
		Result->SetArrayField(TEXT("Scale"), MakeNumberArray({ Scale.X, Scale.Y, Scale.Z }));
		return Result;
	}

	bool ReadNumberArrayField(const TSharedRef<FJsonObject>& Object, const TCHAR* Field, TArray<double>& Out)
	{
		const TSharedPtr<FJsonValue> Value = Object->TryGetField(Field);
		if (!Value.IsValid() || Value->Type != EJson::Array)
		{
			return false;
		}
		const TArray<TSharedPtr<FJsonValue>>& Array = Value->AsArray();
		Out.Reset();
		Out.Reserve(Array.Num());
		for (const TSharedPtr<FJsonValue>& Entry : Array)
		{
			if (!Entry.IsValid() || Entry->Type != EJson::Number)
			{
				return false;
			}
			const double NumberValue = Entry->AsNumber();
			if (!FMath::IsFinite(NumberValue))
			{
				return false;
			}
			Out.Add(NumberValue);
		}
		return true;
	}

	bool ReadTransform(const TSharedRef<FJsonObject>& Object, FTransform& OutTransform, FString& OutError)
	{
		TArray<double> Translation;
		TArray<double> Rotation;
		TArray<double> Scale;
		if (!ReadNumberArrayField(Object, TEXT("Translation"), Translation) || Translation.Num() != 3
			|| !ReadNumberArrayField(Object, TEXT("Rotation"), Rotation) || Rotation.Num() != 4
			|| !ReadNumberArrayField(Object, TEXT("Scale"), Scale) || Scale.Num() != 3)
		{
			return Fail(OutError, TEXT("模块 LocalTransform 格式无效。"));
		}
		const FQuat Quat(Rotation[0], Rotation[1], Rotation[2], Rotation[3]);
		if (!Quat.IsNormalized() || Quat.ContainsNaN())
		{
			return Fail(OutError, TEXT("模块 LocalTransform 旋转未归一化。"));
		}
		OutTransform = FTransform(
			Quat,
			FVector(Translation[0], Translation[1], Translation[2]),
			FVector(Scale[0], Scale[1], Scale[2]));
		return OutTransform.IsValid();
	}

	bool ReadInt64Field(const TSharedRef<FJsonObject>& Object, const TCHAR* Field, int64& OutValue)
	{
		const TSharedPtr<FJsonValue> Value = Object->TryGetField(Field);
		if (!Value.IsValid())
		{
			return false;
		}
		if (Value->Type == EJson::Number)
		{
			const double NumberValue = Value->AsNumber();
			if (!FMath::IsFinite(NumberValue) || FMath::FloorToDouble(NumberValue) != NumberValue
				|| NumberValue < -9.0e15 || NumberValue > 9.0e15)
			{
				return false;
			}
			OutValue = static_cast<int64>(NumberValue);
			return true;
		}
		if (Value->Type != EJson::String)
		{
			return false;
		}
		const FString Text = Value->AsString();
		if (Text.IsEmpty())
		{
			return false;
		}
		bool bNegative = false;
		int32 Index = 0;
		if (Text[0] == TEXT('-'))
		{
			bNegative = true;
			Index = 1;
		}
		if (Index >= Text.Len())
		{
			return false;
		}
		uint64 Accumulator = 0;
		for (; Index < Text.Len(); ++Index)
		{
			const TCHAR Ch = Text[Index];
			if (Ch < TEXT('0') || Ch > TEXT('9'))
			{
				return false;
			}
			const uint64 Digit = static_cast<uint64>(Ch - TEXT('0'));
			if (Accumulator > (TNumericLimits<uint64>::Max() - Digit) / 10)
			{
				return false;
			}
			Accumulator = Accumulator * 10 + Digit;
		}
		if (bNegative)
		{
			const uint64 Limit = static_cast<uint64>(TNumericLimits<int64>::Max()) + 1ULL;
			if (Accumulator > Limit)
			{
				return false;
			}
			OutValue = Accumulator == Limit
				? TNumericLimits<int64>::Min()
				: -static_cast<int64>(Accumulator);
			return true;
		}
		if (Accumulator > static_cast<uint64>(TNumericLimits<int64>::Max()))
		{
			return false;
		}
		OutValue = static_cast<int64>(Accumulator);
		return true;
	}

	bool ReadBoolField(const TSharedRef<FJsonObject>& Object, const TCHAR* Field, bool& OutValue)
	{
		const TSharedPtr<FJsonValue> Value = Object->TryGetField(Field);
		if (!Value.IsValid() || Value->Type != EJson::Boolean)
		{
			return false;
		}
		OutValue = Value->AsBool();
		return true;
	}

	bool ReadStringField(const TSharedRef<FJsonObject>& Object, const TCHAR* Field, FString& OutValue)
	{
		const TSharedPtr<FJsonValue> Value = Object->TryGetField(Field);
		if (!Value.IsValid() || Value->Type != EJson::String)
		{
			return false;
		}
		OutValue = Value->AsString();
		return true;
	}

	TSharedPtr<FJsonObject> ReadObjectField(const TSharedRef<FJsonObject>& Object, const TCHAR* Field)
	{
		const TSharedPtr<FJsonValue> Value = Object->TryGetField(Field);
		if (!Value.IsValid() || Value->Type != EJson::Object)
		{
			return nullptr;
		}
		return Value->AsObject();
	}

	const TArray<TSharedPtr<FJsonValue>>* ReadArrayField(const TSharedRef<FJsonObject>& Object, const TCHAR* Field)
	{
		const TSharedPtr<FJsonValue> Value = Object->TryGetField(Field);
		if (!Value.IsValid() || Value->Type != EJson::Array)
		{
			return nullptr;
		}
		return &Value->AsArray();
	}

	bool HasField(const TSharedRef<FJsonObject>& Object, const TCHAR* Field)
	{
		return Object->HasField(Field);
	}

	bool ParseEndpoint(const TSharedPtr<FJsonObject>& Object, FCirrovaGraphEndpoint& OutEndpoint, FString& OutError)
	{
		if (!Object.IsValid())
		{
			return Fail(OutError, TEXT("连线端点无效。"));
		}
		const TSharedRef<FJsonObject> Ref = Object.ToSharedRef();
		if (!ReadInt64Field(Ref, TEXT("NodeId"), OutEndpoint.NodeId))
		{
			return Fail(OutError, TEXT("连线端点缺少有效 NodeId。"));
		}
		FString PortText;
		if (!ReadStringField(Ref, TEXT("Port"), PortText) || PortText.IsEmpty())
		{
			return Fail(OutError, TEXT("连线端点缺少有效 Port。"));
		}
		OutEndpoint.Port = FName(*PortText);
		return !OutEndpoint.Port.IsNone();
	}

	bool ParseModule(
		const TSharedRef<FJsonObject>& Entry,
		UCirrovaModuleGraph& Graph,
		FCirrovaGraphModule& OutModule,
		FString& OutError
	)
	{
		FCirrovaGraphModule ModuleNode;
		if (!ReadInt64Field(Entry, TEXT("StableId"), ModuleNode.StableId))
		{
			return Fail(OutError, TEXT("模块节点缺少有效 StableId。"));
		}
		if (HasField(Entry, TEXT("bEnabled")) && !ReadBoolField(Entry, TEXT("bEnabled"), ModuleNode.bEnabled))
		{
			return Fail(OutError, TEXT("模块节点 bEnabled 字段无效。"));
		}
		if (HasField(Entry, TEXT("LocalTransform")))
		{
			const TSharedPtr<FJsonObject> TransformObject = ReadObjectField(Entry, TEXT("LocalTransform"));
			if (!TransformObject.IsValid())
			{
				return Fail(OutError, TEXT("模块节点 LocalTransform 字段无效。"));
			}
			if (!ReadTransform(TransformObject.ToSharedRef(), ModuleNode.LocalTransform, OutError))
			{
				return false;
			}
		}

		FString ClassPath;
		if (!ReadStringField(Entry, TEXT("ModuleClass"), ClassPath) || ClassPath.IsEmpty())
		{
			return Fail(OutError, TEXT("模块节点缺少 ModuleClass。"));
		}
		UClass* ModuleClass = StaticLoadClass(UCirrovaModule::StaticClass(), nullptr, *ClassPath);
		if (!ModuleClass || ModuleClass->HasAnyClassFlags(CLASS_Abstract))
		{
			return Fail(OutError, FString::Printf(TEXT("无法加载模块类 %s。"), *ClassPath));
		}
		ModuleNode.Module = CreateModuleInstance(&Graph, ModuleClass);
		if (!ModuleNode.Module)
		{
			return Fail(OutError, FString::Printf(TEXT("无法创建模块实例 %s。"), *ClassPath));
		}

		if (HasField(Entry, TEXT("Properties")))
		{
			const TSharedPtr<FJsonObject> Properties = ReadObjectField(Entry, TEXT("Properties"));
			if (!Properties.IsValid())
			{
				return Fail(OutError, TEXT("模块节点 Properties 字段无效。"));
			}
			if (!ImportObjectProperties(ModuleNode.Module, Properties.ToSharedRef(), FName(TEXT("Ports")), true, OutError))
			{
				return false;
			}
		}

		if (HasField(Entry, TEXT("PhysicsProperties")))
		{
			const TSharedPtr<FJsonObject> PhysicsProperties = ReadObjectField(Entry, TEXT("PhysicsProperties"));
			if (!PhysicsProperties.IsValid())
			{
				return Fail(OutError, TEXT("模块节点 PhysicsProperties 字段无效。"));
			}
			UCirrovaPhysicsStrategy* Physics = ModuleNode.Module->GetPhysics();
			if (!Physics)
			{
				return Fail(OutError, FString::Printf(TEXT("模块 %s 无法创建物理策略。"), *ClassPath));
			}
			if (!ImportObjectProperties(Physics, PhysicsProperties.ToSharedRef(), NAME_None, false, OutError))
			{
				return false;
			}
		}

		if (HasField(Entry, TEXT("GameplayBehaviors")))
		{
			const TArray<TSharedPtr<FJsonValue>>* BehaviorsArray = ReadArrayField(Entry, TEXT("GameplayBehaviors"));
			if (!BehaviorsArray)
			{
				return Fail(OutError, TEXT("模块节点 GameplayBehaviors 字段无效。"));
			}
			ModuleNode.Module->GameplayBehaviors.Reset();
			for (const TSharedPtr<FJsonValue>& BehaviorValue : *BehaviorsArray)
			{
				const TSharedPtr<FJsonObject> BehaviorEntry = BehaviorValue.IsValid() && BehaviorValue->Type == EJson::Object
					? BehaviorValue->AsObject()
					: nullptr;
				if (!BehaviorEntry.IsValid())
				{
					return Fail(OutError, TEXT("玩法行为条目无效。"));
				}
				FString BehaviorClassPath;
				if (!ReadStringField(BehaviorEntry.ToSharedRef(), TEXT("Class"), BehaviorClassPath) || BehaviorClassPath.IsEmpty())
				{
					return Fail(OutError, TEXT("玩法行为缺少 Class。"));
				}
				UClass* BehaviorClass = StaticLoadClass(UCirrovaGameplayBehavior::StaticClass(), nullptr, *BehaviorClassPath);
				if (!BehaviorClass || BehaviorClass->HasAnyClassFlags(CLASS_Abstract))
				{
					return Fail(OutError, FString::Printf(TEXT("无法加载玩法行为类 %s。"), *BehaviorClassPath));
				}
				UCirrovaGameplayBehavior* Behavior = NewObject<UCirrovaGameplayBehavior>(
					ModuleNode.Module,
					BehaviorClass,
					NAME_None,
					RF_Transactional);
				if (!Behavior)
				{
					return Fail(OutError, TEXT("无法创建玩法行为实例。"));
				}
				if (const TSharedPtr<FJsonObject> BehaviorProperties = ReadObjectField(BehaviorEntry.ToSharedRef(), TEXT("Properties")))
				{
					if (!ImportObjectProperties(Behavior, BehaviorProperties.ToSharedRef(), NAME_None, true, OutError))
					{
						return false;
					}
				}
				ModuleNode.Module->GameplayBehaviors.Add(Behavior);
			}
		}

		if (HasField(Entry, TEXT("RoleBindings")))
		{
			const TArray<TSharedPtr<FJsonValue>>* BindingsArray = ReadArrayField(Entry, TEXT("RoleBindings"));
			if (!BindingsArray)
			{
				return Fail(OutError, TEXT("模块节点 RoleBindings 字段无效。"));
			}
			for (const TSharedPtr<FJsonValue>& BindingValue : *BindingsArray)
			{
				const TSharedPtr<FJsonObject> BindingEntry = BindingValue.IsValid() && BindingValue->Type == EJson::Object
					? BindingValue->AsObject()
					: nullptr;
				if (!BindingEntry.IsValid())
				{
					return Fail(OutError, TEXT("角色绑定条目无效。"));
				}
				FCirrovaModuleRoleBinding Binding;
				FString SlotText;
				if (!ReadStringField(BindingEntry.ToSharedRef(), TEXT("SlotName"), SlotText) || SlotText.IsEmpty())
				{
					return Fail(OutError, TEXT("角色绑定缺少 SlotName。"));
				}
				Binding.SlotName = FName(*SlotText);
				FString RoleText;
				if (ReadStringField(BindingEntry.ToSharedRef(), TEXT("RoleName"), RoleText)
					&& !ReadNameString(RoleText, Binding.RoleName))
				{
					return Fail(OutError, TEXT("角色绑定 RoleName 无效。"));
				}
				ModuleNode.RoleBindings.Add(MoveTemp(Binding));
			}
		}

		OutModule = MoveTemp(ModuleNode);
		return true;
	}
}

void UCirrovaModuleGraph::Clear()
{
	Sources.Reset();
	Modules.Reset();
	Edges.Reset();
}

FCirrovaGraphModule* UCirrovaModuleGraph::FindModule(const int64 StableId)
{
	return Modules.FindByPredicate([StableId](const FCirrovaGraphModule& Module)
	{
		return Module.StableId == StableId;
	});
}

const FCirrovaGraphModule* UCirrovaModuleGraph::FindModule(const int64 StableId) const
{
	return Modules.FindByPredicate([StableId](const FCirrovaGraphModule& Module)
	{
		return Module.StableId == StableId;
	});
}

UCirrovaModule* CreateModuleInstance(UObject* Outer, UClass* ModuleClass)
{
	if (!Outer
		|| !ModuleClass
		|| !ModuleClass->IsChildOf(UCirrovaModule::StaticClass())
		|| ModuleClass->HasAnyClassFlags(CLASS_Abstract))
	{
		return nullptr;
	}
	UCirrovaModule* Module = NewObject<UCirrovaModule>(Outer, ModuleClass, NAME_None, RF_Transactional);
	if (!Module)
	{
		return nullptr;
	}
	Module->InitializeModuleInstance();
	return Module;
}

bool SerializeModuleGraphJson(const UCirrovaModuleGraph& Graph, FString& OutJson, FString& OutError)
{
	OutError.Reset();
	if (Graph.Sources.Num() > MaxSources || Graph.Modules.Num() > MaxModules || Graph.Edges.Num() > MaxEdges)
	{
		return Fail(OutError, TEXT("模块图数量超出上限。"));
	}

	TSharedRef<FJsonObject> Root = MakeShared<FJsonObject>();
	Root->SetNumberField(TEXT("Version"), static_cast<double>(GraphJsonVersion));

	TArray<TSharedPtr<FJsonValue>> SourcesJson;
	SourcesJson.Reserve(Graph.Sources.Num());
	for (const FCirrovaGraphSource& Source : Graph.Sources)
	{
		TSharedRef<FJsonObject> Entry = MakeShared<FJsonObject>();
		Entry->SetNumberField(TEXT("StableId"), static_cast<double>(Source.StableId));
		Entry->SetStringField(TEXT("Channel"), Source.Channel.ToString());
		SourcesJson.Add(MakeShared<FJsonValueObject>(Entry));
	}
	Root->SetArrayField(TEXT("Sources"), SourcesJson);

	TArray<TSharedPtr<FJsonValue>> ModulesJson;
	ModulesJson.Reserve(Graph.Modules.Num());
	for (const FCirrovaGraphModule& GraphModule : Graph.Modules)
	{
		if (!GraphModule.Module)
		{
			return Fail(OutError, FString::Printf(TEXT("模块节点 %lld 缺少模块实例。"), GraphModule.StableId));
		}
		const UCirrovaModule& Module = *GraphModule.Module;
		const UCirrovaPhysicsStrategy* Physics = Module.GetPhysics();
		if (!Physics)
		{
			return Fail(OutError, FString::Printf(TEXT("模块节点 %lld 缺少物理策略。"), GraphModule.StableId));
		}

		TSharedRef<FJsonObject> Entry = MakeShared<FJsonObject>();
		Entry->SetNumberField(TEXT("StableId"), static_cast<double>(GraphModule.StableId));
		Entry->SetBoolField(TEXT("bEnabled"), GraphModule.bEnabled);
		Entry->SetObjectField(TEXT("LocalTransform"), WriteTransform(GraphModule.LocalTransform));
		Entry->SetStringField(TEXT("ModuleClass"), Module.GetClass()->GetPathName());

		TSharedRef<FJsonObject> Properties = MakeShared<FJsonObject>();
		ExportObjectProperties(&Module, FName(TEXT("Ports")), true, Properties);
		Entry->SetObjectField(TEXT("Properties"), Properties);

		TSharedRef<FJsonObject> PhysicsProperties = MakeShared<FJsonObject>();
		ExportObjectProperties(Physics, NAME_None, false, PhysicsProperties);
		Entry->SetObjectField(TEXT("PhysicsProperties"), PhysicsProperties);

		TArray<TSharedPtr<FJsonValue>> BehaviorsJson;
		BehaviorsJson.Reserve(Module.GameplayBehaviors.Num());
		for (const TObjectPtr<UCirrovaGameplayBehavior>& Behavior : Module.GameplayBehaviors)
		{
			if (!Behavior)
			{
				continue;
			}
			TSharedRef<FJsonObject> BehaviorEntry = MakeShared<FJsonObject>();
			BehaviorEntry->SetStringField(TEXT("Class"), Behavior->GetClass()->GetPathName());
			TSharedRef<FJsonObject> BehaviorProperties = MakeShared<FJsonObject>();
			ExportObjectProperties(Behavior, NAME_None, true, BehaviorProperties);
			BehaviorEntry->SetObjectField(TEXT("Properties"), BehaviorProperties);
			BehaviorsJson.Add(MakeShared<FJsonValueObject>(BehaviorEntry));
		}
		Entry->SetArrayField(TEXT("GameplayBehaviors"), BehaviorsJson);

		TArray<TSharedPtr<FJsonValue>> BindingsJson;
		BindingsJson.Reserve(GraphModule.RoleBindings.Num());
		for (const FCirrovaModuleRoleBinding& Binding : GraphModule.RoleBindings)
		{
			TSharedRef<FJsonObject> BindingEntry = MakeShared<FJsonObject>();
			BindingEntry->SetStringField(TEXT("SlotName"), Binding.SlotName.ToString());
			BindingEntry->SetStringField(TEXT("RoleName"), OptionalNameToString(Binding.RoleName));
			BindingsJson.Add(MakeShared<FJsonValueObject>(BindingEntry));
		}
		Entry->SetArrayField(TEXT("RoleBindings"), BindingsJson);

		ModulesJson.Add(MakeShared<FJsonValueObject>(Entry));
	}
	Root->SetArrayField(TEXT("Modules"), ModulesJson);

	TArray<TSharedPtr<FJsonValue>> EdgesJson;
	EdgesJson.Reserve(Graph.Edges.Num());
	for (const FCirrovaGraphEdge& Edge : Graph.Edges)
	{
		TSharedRef<FJsonObject> Entry = MakeShared<FJsonObject>();
		Entry->SetNumberField(TEXT("StableId"), static_cast<double>(Edge.StableId));
		for (const bool bSource : { true, false })
		{
			const FCirrovaGraphEndpoint& Endpoint = bSource ? Edge.Source : Edge.Target;
			TSharedRef<FJsonObject> EndpointObject = MakeShared<FJsonObject>();
			EndpointObject->SetNumberField(TEXT("NodeId"), static_cast<double>(Endpoint.NodeId));
			EndpointObject->SetStringField(TEXT("Port"), Endpoint.Port.ToString());
			Entry->SetObjectField(bSource ? TEXT("Source") : TEXT("Target"), EndpointObject);
		}
		EdgesJson.Add(MakeShared<FJsonValueObject>(Entry));
	}
	Root->SetArrayField(TEXT("Edges"), EdgesJson);

	FString Json;
	const TSharedRef<TJsonWriter<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>> Writer =
		TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&Json);
	if (!FJsonSerializer::Serialize(Root, Writer))
	{
		return Fail(OutError, TEXT("模块图 JSON 序列化失败。"));
	}
	if (Json.Len() > MaxJsonChars)
	{
		return Fail(OutError, TEXT("模块图 JSON 超出大小上限。"));
	}
	OutJson = MoveTemp(Json);
	return true;
}

bool DeserializeModuleGraphJson(
	const FString& Json,
	UObject* Outer,
	UCirrovaModuleGraph*& OutGraph,
	FString& OutError
)
{
	OutError.Reset();
	if (!Outer)
	{
		return Fail(OutError, TEXT("模块图反序列化缺少 Outer。"));
	}
	if (Json.IsEmpty() || Json.Len() > MaxJsonChars || FCString::Strlen(*Json) != Json.Len())
	{
		return Fail(OutError, TEXT("模块图 JSON 为空、超出上限或包含 NUL。"));
	}

	const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Json);
	TSharedPtr<FJsonObject> Root;
	if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid())
	{
		return Fail(OutError, TEXT("模块图 JSON 解析失败。"));
	}

	double VersionNumber = 0.0;
	if (!Root->TryGetNumberField(TEXT("Version"), VersionNumber)
		|| VersionNumber != static_cast<double>(GraphJsonVersion))
	{
		return Fail(OutError, TEXT("模块图 JSON 版本不受支持。"));
	}

	TStrongObjectPtr<UCirrovaModuleGraph> Graph(NewObject<UCirrovaModuleGraph>(Outer, NAME_None, RF_Transactional));
	if (!Graph.IsValid())
	{
		return Fail(OutError, TEXT("无法创建模块图对象。"));
	}

	const TSharedRef<FJsonObject> RootRef = Root.ToSharedRef();
	if (HasField(RootRef, TEXT("Sources")))
	{
		const TArray<TSharedPtr<FJsonValue>>* SourcesArray = ReadArrayField(RootRef, TEXT("Sources"));
		if (!SourcesArray || SourcesArray->Num() > MaxSources)
		{
			return Fail(OutError, TEXT("模块图 Sources 字段无效或超出上限。"));
		}
		for (const TSharedPtr<FJsonValue>& SourceValue : *SourcesArray)
		{
			const TSharedPtr<FJsonObject> SourceObject = SourceValue.IsValid() && SourceValue->Type == EJson::Object
				? SourceValue->AsObject()
				: nullptr;
			if (!SourceObject.IsValid())
			{
				return Fail(OutError, TEXT("模块图来源条目无效。"));
			}
			const TSharedRef<FJsonObject> SourceRef = SourceObject.ToSharedRef();
			FCirrovaGraphSource Source;
			if (!ReadInt64Field(SourceRef, TEXT("StableId"), Source.StableId))
			{
				return Fail(OutError, TEXT("模块图来源缺少有效 StableId。"));
			}
			FString ChannelText;
			if (!ReadStringField(SourceRef, TEXT("Channel"), ChannelText) || ChannelText.IsEmpty())
			{
				return Fail(OutError, TEXT("模块图来源缺少有效 Channel。"));
			}
			Source.Channel = FName(*ChannelText);
			if (Source.Channel.IsNone())
			{
				return Fail(OutError, TEXT("模块图来源 Channel 无效。"));
			}
			Graph->Sources.Add(MoveTemp(Source));
		}
	}

	if (HasField(RootRef, TEXT("Modules")))
	{
		const TArray<TSharedPtr<FJsonValue>>* ModulesArray = ReadArrayField(RootRef, TEXT("Modules"));
		if (!ModulesArray || ModulesArray->Num() > MaxModules)
		{
			return Fail(OutError, TEXT("模块图 Modules 字段无效或超出上限。"));
		}
		Graph->Modules.Reserve(ModulesArray->Num());
		for (const TSharedPtr<FJsonValue>& ModuleValue : *ModulesArray)
		{
			const TSharedPtr<FJsonObject> ModuleObject = ModuleValue.IsValid() && ModuleValue->Type == EJson::Object
				? ModuleValue->AsObject()
				: nullptr;
			if (!ModuleObject.IsValid())
			{
				return Fail(OutError, TEXT("模块节点条目无效。"));
			}
			FCirrovaGraphModule ModuleNode;
			if (!ParseModule(ModuleObject.ToSharedRef(), *Graph.Get(), ModuleNode, OutError))
			{
				return false;
			}
			Graph->Modules.Add(MoveTemp(ModuleNode));
		}
	}

	if (HasField(RootRef, TEXT("Edges")))
	{
		const TArray<TSharedPtr<FJsonValue>>* EdgesArray = ReadArrayField(RootRef, TEXT("Edges"));
		if (!EdgesArray || EdgesArray->Num() > MaxEdges)
		{
			return Fail(OutError, TEXT("模块图 Edges 字段无效或超出上限。"));
		}
		for (const TSharedPtr<FJsonValue>& EdgeValue : *EdgesArray)
		{
			const TSharedPtr<FJsonObject> EdgeObject = EdgeValue.IsValid() && EdgeValue->Type == EJson::Object
				? EdgeValue->AsObject()
				: nullptr;
			if (!EdgeObject.IsValid())
			{
				return Fail(OutError, TEXT("模块图连线条目无效。"));
			}
			const TSharedRef<FJsonObject> EdgeRef = EdgeObject.ToSharedRef();
			FCirrovaGraphEdge Edge;
			if (!ReadInt64Field(EdgeRef, TEXT("StableId"), Edge.StableId))
			{
				return Fail(OutError, TEXT("模块图连线缺少有效 StableId。"));
			}
			if (!ParseEndpoint(ReadObjectField(EdgeRef, TEXT("Source")), Edge.Source, OutError)
				|| !ParseEndpoint(ReadObjectField(EdgeRef, TEXT("Target")), Edge.Target, OutError))
			{
				return false;
			}
			Graph->Edges.Add(MoveTemp(Edge));
		}
	}

	OutGraph = Graph.Get();
	return true;
}
