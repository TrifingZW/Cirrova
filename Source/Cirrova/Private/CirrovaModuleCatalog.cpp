#include "CirrovaModuleCatalog.h"

#include "CirrovaBuiltInModuleDefaults.h"
#include "CirrovaGameplayBehavior.h"
#include "CirrovaModuleDefinitionValidation.h"
#include "AssetRegistry/AssetData.h"
#include "AssetRegistry/AssetRegistryModule.h"
#include "AssetRegistry/IAssetRegistry.h"
#include "Modules/ModuleManager.h"
#include "UObject/UObjectGlobals.h"

namespace
{
	struct FCirrovaContentHasher
	{
		uint64 Hash = 14695981039346656037ULL;

		void AddBytes(const void* Data, const int32 Size)
		{
			const uint8* Bytes = static_cast<const uint8*>(Data);
			for (int32 Index = 0; Index < Size; ++Index)
			{
				Hash ^= Bytes[Index];
				Hash *= 1099511628211ULL;
			}
		}

		template <typename T>
		void AddPod(const T& Value)
		{
			AddBytes(&Value, static_cast<int32>(sizeof(T)));
		}

		void AddBool(const bool bValue)
		{
			const uint8 Byte = bValue ? 1 : 0;
			AddBytes(&Byte, static_cast<int32>(sizeof(Byte)));
		}

		void AddInt32(const int32 Value) { AddPod(Value); }
		void AddUInt32(const uint32 Value) { AddPod(Value); }
		void AddUInt64(const uint64 Value) { AddPod(Value); }
		void AddFloat(const float Value) { AddPod(Value); }
		void AddDouble(const double Value) { AddPod(Value); }

		void AddString(const FString& Value)
		{
			const int32 Length = Value.Len();
			AddInt32(Length);
			if (Length > 0)
			{
				AddBytes(*Value, Length * static_cast<int32>(sizeof(TCHAR)));
			}
		}

		void AddName(const FName& Value) { AddString(Value.ToString()); }
		void AddText(const FText& Value) { AddString(Value.ToString()); }

		void AddVector(const FVector& Value)
		{
			AddDouble(Value.X);
			AddDouble(Value.Y);
			AddDouble(Value.Z);
		}

		void AddNameMap(const TMap<FName, FName>& Map)
		{
			TArray<FName> Keys;
			Keys.Reserve(Map.Num());
			for (const TPair<FName, FName>& Pair : Map)
			{
				Keys.Add(Pair.Key);
			}
			Keys.Sort([](const FName& A, const FName& B)
			{
				return A.ToString().Compare(B.ToString()) < 0;
			});
			AddInt32(Keys.Num());
			for (const FName& Key : Keys)
			{
				AddName(Key);
				AddName(Map.FindChecked(Key));
			}
		}

		void AddParameterValue(const FCirrovaParameterValue& Value)
		{
			const uint8 TypeByte = static_cast<uint8>(Value.Type);
			AddBytes(&TypeByte, static_cast<int32>(sizeof(TypeByte)));
			switch (Value.Type)
			{
			case ECirrovaParameterValueType::Bool:
				AddBool(Value.BoolValue);
				break;
			case ECirrovaParameterValueType::Int32:
				AddInt32(Value.IntValue);
				break;
			case ECirrovaParameterValueType::Float:
				AddFloat(Value.FloatValue);
				break;
			case ECirrovaParameterValueType::Enum:
				AddName(Value.EnumValue);
				break;
			case ECirrovaParameterValueType::Vector:
				AddVector(Value.VectorValue);
				break;
			case ECirrovaParameterValueType::Curve:
				AddInt32(Value.CurvePoints.Num());
				for (const FVector2D& Point : Value.CurvePoints)
				{
					AddDouble(Point.X);
					AddDouble(Point.Y);
				}
				break;
			default:
				break;
			}
		}

		void AddParameterSchema(const FCirrovaDefinitionParameterSchema& Schema)
		{
			AddName(Schema.Name);
			AddInt32(static_cast<int32>(Schema.Type));
			AddParameterValue(Schema.DefaultValue);
			AddParameterValue(Schema.MinValue);
			AddParameterValue(Schema.MaxValue);
			AddBool(Schema.bExclusiveMin);
			AddBool(Schema.bExclusiveMax);
			AddBool(Schema.bReadOnly);
			AddString(Schema.Unit);
			AddText(Schema.Description);
			AddText(Schema.DisplayName);
			AddString(Schema.Category);
			AddInt32(Schema.EnumOptions.Num());
			for (const FName& Option : Schema.EnumOptions)
			{
				AddName(Option);
			}
		}

		void AddPort(const FCirrovaPortSchema& Port)
		{
			AddName(Port.Name);
			AddInt32(static_cast<int32>(Port.Domain));
			AddInt32(static_cast<int32>(Port.Direction));
			AddInt32(Port.MaxConnections);
		}
	};

	uint64 ComputeContentSignature(const FCirrovaResolvedModuleDefinition& Resolved)
	{
		FCirrovaContentHasher Hasher;
		Hasher.AddName(Resolved.TypeId);
		Hasher.AddText(Resolved.DisplayName);
		Hasher.AddText(Resolved.Description);
		Hasher.AddInt32(static_cast<int32>(Resolved.Category));
		Hasher.AddBool(Resolved.bHasPhysicsExecutor);
		Hasher.AddBool(Resolved.bIsBuiltIn);
		Hasher.AddName(Resolved.ExecutorId);
		Hasher.AddUInt64(Resolved.GraphTypeId);
		Hasher.AddInt32(static_cast<int32>(Resolved.ExecutionClass));

		Hasher.AddInt32(Resolved.Ports.Num());
		for (const FCirrovaPortSchema& Port : Resolved.Ports)
		{
			Hasher.AddPort(Port);
		}

		Hasher.AddInt32(Resolved.Modes.Num());
		for (const FCirrovaModeSchema& Mode : Resolved.Modes)
		{
			Hasher.AddUInt32(Mode.ModeId);
			Hasher.AddInt32(Mode.Priority);
			Hasher.AddUInt32(Mode.ClassMask);
			Hasher.AddUInt64(Mode.RequiredCapabilities);
			Hasher.AddInt32(Mode.RequiredPorts.Num());
			for (const int32 PortIndex : Mode.RequiredPorts)
			{
				Hasher.AddInt32(PortIndex);
			}
			Hasher.AddInt32(Mode.ForbiddenPorts.Num());
			for (const int32 PortIndex : Mode.ForbiddenPorts)
			{
				Hasher.AddInt32(PortIndex);
			}
		}

		Hasher.AddInt32(Resolved.Outputs.Num());
		for (const FCirrovaModuleOutputSchema& Output : Resolved.Outputs)
		{
			Hasher.AddName(Output.Key);
			Hasher.AddInt32(static_cast<int32>(Output.Phase));
			Hasher.AddInt32(static_cast<int32>(Output.Unit));
			Hasher.AddBool(Output.bContinuous);
			Hasher.AddBool(Output.bRequiresConnection);
			Hasher.AddString(Output.Semantics);
		}

		Hasher.AddInt32(Resolved.Parameters.Num());
		for (const FCirrovaDefinitionParameterSchema& Schema : Resolved.Parameters)
		{
			Hasher.AddParameterSchema(Schema);
		}

		Hasher.AddInt32(Resolved.RoleSlots.Num());
		for (const FCirrovaModuleRoleSlotDefinition& Slot : Resolved.RoleSlots)
		{
			Hasher.AddName(Slot.SlotName);
			Hasher.AddInt32(static_cast<int32>(Slot.RoleType));
			Hasher.AddText(Slot.DisplayName);
			Hasher.AddInt32(Slot.FieldKeys.Num());
			for (const FName& FieldKey : Slot.FieldKeys)
			{
				Hasher.AddName(FieldKey);
			}
			Hasher.AddText(Slot.Description);
		}

		Hasher.AddInt32(Resolved.Behaviors.Num());
		for (const FCirrovaResolvedBehaviorDefault& Behavior : Resolved.Behaviors)
		{
			Hasher.AddName(Behavior.BehaviorId);
			Hasher.AddString(Behavior.BehaviorClass.ToString());
			Hasher.AddInt32(Behavior.Order);
			Hasher.AddBool(Behavior.bEnabledByDefault);
			Hasher.AddBool(Behavior.bRequiresPhysicsModule);
			Hasher.AddInt32(Behavior.ClaimedResources.Num());
			for (const FName& Resource : Behavior.ClaimedResources)
			{
				Hasher.AddName(Resource);
			}
			Hasher.AddInt32(Behavior.RequiredCapabilities);
			Hasher.AddString(Behavior.ConfigJson);
		}

		Hasher.AddInt32(Resolved.PresentationRules.Num());
		for (const FCirrovaPresentationRule& Rule : Resolved.PresentationRules)
		{
			Hasher.AddName(Rule.RuleId);
			Hasher.AddInt32(static_cast<int32>(Rule.SourceKind));
			Hasher.AddName(Rule.SourceKey);
			Hasher.AddInt32(static_cast<int32>(Rule.Semantic));
			Hasher.AddName(Rule.TargetSlot);
			Hasher.AddVector(Rule.AxisLocal);
			Hasher.AddFloat(Rule.Scale);
			Hasher.AddFloat(Rule.Offset);
			Hasher.AddText(Rule.Description);
		}

		Hasher.AddString(Resolved.PresentationHandlerClass.ToString());

		const FCirrovaModuleTopologyBinding& Binding = Resolved.TopologyBinding;
		Hasher.AddBool(Binding.bCreatesTopologyNode);
		Hasher.AddName(Binding.NodeKind);
		Hasher.AddName(Binding.NodeIdPrefix);
		Hasher.AddNameMap(Binding.PortToNodePort);
		Hasher.AddNameMap(Binding.ParameterToNodeField);
		Hasher.AddBool(Binding.bCreatesSpatialSubgraph);
		Hasher.AddInt32(Binding.ProviderRoles.Num());
		for (const FName& Role : Binding.ProviderRoles)
		{
			Hasher.AddName(Role);
		}
		return Hasher.Hash;
	}

	void SetError(FString* OutError, const FString& Message)
	{
		if (OutError)
		{
			*OutError = Message;
		}
	}

	void ClearError(FString* OutError)
	{
		if (OutError)
		{
			OutError->Reset();
		}
	}

	FString FormatIssues(const TArray<FCirrovaModuleDefinitionIssue>& Issues)
	{
		FString Result;
		for (const FCirrovaModuleDefinitionIssue& Issue : Issues)
		{
			if (!Result.IsEmpty())
			{
				Result += TEXT("\n");
			}
			if (Issue.Field.IsEmpty())
			{
				Result += FString::Printf(TEXT("[%s] %s"), *Issue.Code.ToString(), *Issue.Message);
			}
			else
			{
				Result += FString::Printf(TEXT("[%s] %s: %s"), *Issue.Code.ToString(), *Issue.Field, *Issue.Message);
			}
		}
		return Result;
	}

	bool ResolveDefinitionObject(
		const UCirrovaModuleDefinition& Definition,
		FCirrovaResolvedModuleDefinition& Out,
		FString* OutError
	)
	{
		const FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
		TArray<FCirrovaModuleDefinitionIssue> Issues;
		CirrovaModuleDefinitionValidation::ValidateDefinition(Definition, Registry, Issues);

		bool bHasError = false;
		for (const FCirrovaModuleDefinitionIssue& Issue : Issues)
		{
			if (Issue.bError)
			{
				bHasError = true;
				break;
			}
		}
		if (bHasError)
		{
			Out = FCirrovaResolvedModuleDefinition();
			SetError(OutError, FormatIssues(Issues));
			return false;
		}

		FCirrovaResolvedModuleDefinition Resolved;
		Resolved.TypeId = Definition.TypeId;
		Resolved.DisplayName = Definition.DisplayName.IsEmpty()
			? FText::FromString(Definition.TypeId.ToString())
			: Definition.DisplayName;
		Resolved.Description = Definition.Description;
		Resolved.Category = Definition.Category;
		Resolved.SourcePath = Definition.GetPathName();
		Resolved.ExecutionClass = CirrovaModuleDefinitionConvert::ToCoreExecutionClass(Definition.ExecutionClass);
		Resolved.GraphTypeId = Definition.GraphTypeId;

		Resolved.Ports.Reserve(Definition.Ports.Num());
		for (const FCirrovaModulePortDefinition& Port : Definition.Ports)
		{
			FCirrovaPortSchema Converted;
			Converted.Name = Port.Name;
			Converted.Domain = CirrovaModuleDefinitionConvert::ToCorePortDomain(Port.Domain);
			Converted.Direction = CirrovaModuleDefinitionConvert::ToCorePortDirection(Port.Direction);
			Converted.MaxConnections = Port.MaxConnections;
			Resolved.Ports.Add(Converted);
		}

		Resolved.Modes.Reserve(Definition.Modes.Num());
		for (const FCirrovaModuleModeDefinition& Mode : Definition.Modes)
		{
			FCirrovaModeSchema Converted;
			Converted.ModeId = Mode.ModeId;
			Converted.Priority = Mode.Priority;
			Converted.ClassMask = Mode.ClassMask;
			Converted.RequiredCapabilities = Mode.RequiredCapabilities;
			Converted.RequiredPorts = Mode.RequiredPorts;
			Converted.ForbiddenPorts = Mode.ForbiddenPorts;
			Resolved.Modes.Add(MoveTemp(Converted));
		}

		Resolved.Parameters = Definition.Parameters;
		Resolved.RoleSlots = Definition.RoleSlots;

		Resolved.Outputs.Reserve(Definition.Outputs.Num());
		for (const FCirrovaModuleOutputDeclaration& Output : Definition.Outputs)
		{
			FCirrovaModuleOutputSchema Converted;
			Converted.Key = Output.Key;
			Converted.Phase = CirrovaModuleDefinitionConvert::ToCoreSamplePhase(Output.Phase);
			Converted.Unit = CirrovaModuleDefinitionConvert::ToCoreOutputUnit(Output.Unit);
			Converted.bContinuous = Output.bContinuous;
			Converted.bRequiresConnection = Output.bRequiresConnection;
			Converted.Semantics = Output.Semantics;
			Resolved.Outputs.Add(MoveTemp(Converted));
		}

		Resolved.ExecutorId = Definition.ExecutorId;
		Resolved.bHasPhysicsExecutor = !Definition.ExecutorId.IsNone();
		Resolved.bIsBuiltIn = false;

		Resolved.Behaviors.Reserve(Definition.DefaultBehaviors.Num());
		for (const FCirrovaModuleBehaviorDefault& Behavior : Definition.DefaultBehaviors)
		{
			FCirrovaResolvedBehaviorDefault Converted;
			Converted.BehaviorId = Behavior.BehaviorId;
			if (!Behavior.BehaviorClass.IsNull())
			{
				Converted.BehaviorClass = FSoftClassPath(Behavior.BehaviorClass.ToSoftObjectPath().ToString());
			}
			Converted.Order = Behavior.Order;
			Converted.bEnabledByDefault = Behavior.bEnabledByDefault;
			Converted.bRequiresPhysicsModule = Behavior.bRequiresPhysicsModule;
			Converted.ClaimedResources = Behavior.ClaimedResources;
			Converted.RequiredCapabilities = Behavior.RequiredCapabilities;
			Converted.ConfigJson = Behavior.ConfigJson;
			Resolved.Behaviors.Add(MoveTemp(Converted));
		}

		Resolved.PresentationRules = Definition.DefaultPresentationRules;
		if (!Definition.PresentationHandlerClass.IsNull())
		{
			Resolved.PresentationHandlerClass =
				FSoftClassPath(Definition.PresentationHandlerClass.ToSoftObjectPath().ToString());
		}
		Resolved.TopologyBinding = Definition.TopologyBinding;
		Resolved.ContentSignature = ComputeContentSignature(Resolved);

		Out = MoveTemp(Resolved);
		ClearError(OutError);
		return true;
	}

	bool SynthesizeBuiltInDefinition(
		const FName TypeId,
		FCirrovaResolvedModuleDefinition& Out,
		FString* OutError
	)
	{
		FCirrovaResolvedModuleDefinition Resolved;
		if (CirrovaBuiltInModuleDefaults::TryBuildBuiltInDefinition(TypeId, Resolved))
		{
			Resolved.ContentSignature = ComputeContentSignature(Resolved);
			Out = MoveTemp(Resolved);
			ClearError(OutError);
			return true;
		}

		FCirrovaModuleTypeDescriptor Native;
		if (TypeId.IsNone() || !FCirrovaModuleRegistry::Get().GetNativeDescriptor(TypeId, Native))
		{
			return false;
		}

		Resolved = FCirrovaResolvedModuleDefinition{};
		Resolved.TypeId = TypeId;
		Resolved.DisplayName = FText::FromString(TypeId.ToString());
		Resolved.Description = FText::GetEmpty();
		Resolved.Category = ECirrovaModuleCategory::Other;
		Resolved.ExecutionClass = Native.ExecutionClass;
		Resolved.GraphTypeId = Native.GraphTypeId;
		Resolved.Ports = Native.Ports;
		Resolved.Modes = Native.Modes;
		Resolved.Outputs = Native.Outputs;
		Resolved.ExecutorId = TypeId;
		Resolved.bHasPhysicsExecutor = true;
		Resolved.bIsBuiltIn = true;

		Resolved.Parameters.Reserve(Native.Parameters.Num());
		for (const FCirrovaParameterSchema& Parameter : Native.Parameters)
		{
			FCirrovaDefinitionParameterSchema Schema;
			Schema.Name = Parameter.Name;
			Schema.Type = ECirrovaParameterValueType::Float;
			Schema.DefaultValue = FCirrovaParameterValue::MakeFloat(Parameter.DefaultValue);
			Schema.MinValue = FCirrovaParameterValue::MakeFloat(Parameter.MinValue);
			Schema.MaxValue = FCirrovaParameterValue::MakeFloat(Parameter.MaxValue);
			Schema.bExclusiveMin = Parameter.bExclusiveMin;
			Schema.bExclusiveMax = Parameter.bExclusiveMax;
			Schema.bReadOnly = false;
			Schema.Unit = Parameter.Unit;
			Schema.Description = FText::FromString(Parameter.Description);
			Resolved.Parameters.Add(MoveTemp(Schema));
		}

		CirrovaBuiltInModuleDefaults::ApplyBuiltInDefaults(TypeId, Resolved);

		FCirrovaModuleRoleSlotDefinition ModuleSlot;
		ModuleSlot.SlotName = FName(TEXT("Module"));
		ModuleSlot.RoleType = ECirrovaRoleType::Module;
		ModuleSlot.DisplayName = FText::FromString(TEXT("模块"));
		ModuleSlot.Description = FText::FromString(TEXT("模块角色，字段键为模块公开输出。"));
		for (const FCirrovaModuleOutputSchema& Output : Resolved.Outputs)
		{
			ModuleSlot.FieldKeys.Add(Output.Key);
		}
		Resolved.RoleSlots.Add(MoveTemp(ModuleSlot));
		Resolved.ContentSignature = ComputeContentSignature(Resolved);

		Out = MoveTemp(Resolved);
		ClearError(OutError);
		return true;
	}
}

FCirrovaModuleCatalog& FCirrovaModuleCatalog::Get()
{
	static FCirrovaModuleCatalog* Instance = new FCirrovaModuleCatalog();
	return *Instance;
}

void FCirrovaModuleCatalog::Reset()
{
	Registered.Reset();
	AssetBacked.Reset();
	AssetPaths.Reset();
	ShadowedAssetDefinitions.Reset();
	OnCatalogChanged.Broadcast();
}

bool FCirrovaModuleCatalog::RegisterInternal(UCirrovaModuleDefinition* Definition, const bool bAssetBacked)
{
	if (!Definition || Definition->TypeId.IsNone())
	{
		return false;
	}

	const FName TypeId = Definition->TypeId;
	bool bChanged = false;
	TStrongObjectPtr<UCirrovaModuleDefinition>* Existing = Registered.Find(TypeId);
	UCirrovaModuleDefinition* ExistingObject = Existing ? Existing->Get() : nullptr;
	if (!Existing || ExistingObject != Definition)
	{
		if (!bAssetBacked
			&& ExistingObject != nullptr
			&& ExistingObject != Definition
			&& AssetBacked.Contains(TypeId))
		{
			ShadowedAssetDefinitions.Add(
				TypeId,
				TStrongObjectPtr<UCirrovaModuleDefinition>(ExistingObject));
		}
		Registered.Add(TypeId, TStrongObjectPtr<UCirrovaModuleDefinition>(Definition));
		bChanged = true;
	}
	if (bAssetBacked)
	{
		ShadowedAssetDefinitions.Remove(TypeId);
		if (!AssetBacked.Contains(TypeId))
		{
			AssetBacked.Add(TypeId);
			bChanged = true;
		}
	}
	else if (AssetBacked.Remove(TypeId) > 0)
	{
		bChanged = true;
	}
	return bChanged;
}

void FCirrovaModuleCatalog::RegisterDefinition(UCirrovaModuleDefinition* Definition)
{
	if (!Definition || Definition->TypeId.IsNone())
	{
		return;
	}
	RegisterInternal(Definition, false);
	OnCatalogChanged.Broadcast();
}

void FCirrovaModuleCatalog::UnregisterDefinition(const UCirrovaModuleDefinition* Definition)
{
	if (!Definition)
	{
		return;
	}

	FName KeyToRemove = NAME_None;
	for (const TPair<FName, TStrongObjectPtr<UCirrovaModuleDefinition>>& Pair : Registered)
	{
		if (Pair.Value.Get() == Definition)
		{
			KeyToRemove = Pair.Key;
			break;
		}
	}
	if (KeyToRemove.IsNone())
	{
		return;
	}

	Registered.Remove(KeyToRemove);
	AssetBacked.Remove(KeyToRemove);
	if (TStrongObjectPtr<UCirrovaModuleDefinition>* Shadow = ShadowedAssetDefinitions.Find(KeyToRemove))
	{
		UCirrovaModuleDefinition* Restored = Shadow->Get();
		if (Restored != nullptr)
		{
			Registered.Add(KeyToRemove, TStrongObjectPtr<UCirrovaModuleDefinition>(Restored));
			AssetBacked.Add(KeyToRemove);
		}
		ShadowedAssetDefinitions.Remove(KeyToRemove);
	}
	OnCatalogChanged.Broadcast();
}

void FCirrovaModuleCatalog::RefreshFromAssetRegistry()
{
	// 目录与资产注册表枚举仅在游戏线程执行。
	FModuleManager& ModuleManager = FModuleManager::Get();
	FAssetRegistryModule* AssetRegistryModule = ModuleManager.GetModulePtr<FAssetRegistryModule>(TEXT("AssetRegistry"));
	if (!AssetRegistryModule)
	{
		AssetRegistryModule = ModuleManager.LoadModulePtr<FAssetRegistryModule>(TEXT("AssetRegistry"));
	}
	if (!AssetRegistryModule)
	{
		return;
	}

	IAssetRegistry& AssetRegistry = AssetRegistryModule->Get();
	TArray<FAssetData> AssetDataList;
	AssetRegistry.GetAssetsByClass(UCirrovaModuleDefinition::StaticClass()->GetClassPathName(), AssetDataList, true);
	AssetDataList.Sort([](const FAssetData& A, const FAssetData& B)
	{
		return A.GetObjectPathString().Compare(B.GetObjectPathString()) < 0;
	});

	TSet<FString> NextPaths;
	TMap<FName, UCirrovaModuleDefinition*> NextDefinitions;
	for (const FAssetData& AssetData : AssetDataList)
	{
		const FString ObjectPath = AssetData.GetObjectPathString();
		NextPaths.Add(ObjectPath);
		UCirrovaModuleDefinition* Definition = Cast<UCirrovaModuleDefinition>(AssetData.GetAsset());
		if (!Definition || Definition->TypeId.IsNone())
		{
			continue;
		}
		NextDefinitions.Add(Definition->TypeId, Definition);
	}

	bool bChanged = false;
	TArray<FName> StaleTypeIds;
	for (const FName& TypeId : AssetBacked)
	{
		if (!NextDefinitions.Contains(TypeId))
		{
			StaleTypeIds.Add(TypeId);
		}
	}
	for (const FName& TypeId : StaleTypeIds)
	{
		if (Registered.Remove(TypeId) > 0)
		{
			bChanged = true;
		}
		if (AssetBacked.Remove(TypeId) > 0)
		{
			bChanged = true;
		}
	}
	for (const TPair<FName, UCirrovaModuleDefinition*>& Pair : NextDefinitions)
	{
		const TStrongObjectPtr<UCirrovaModuleDefinition>* Existing = Registered.Find(Pair.Key);
		UCirrovaModuleDefinition* ExistingObject = Existing ? Existing->Get() : nullptr;
		if (ExistingObject != nullptr && ExistingObject != Pair.Value && !AssetBacked.Contains(Pair.Key))
		{
			ShadowedAssetDefinitions.Add(Pair.Key, TStrongObjectPtr<UCirrovaModuleDefinition>(Pair.Value));
			continue;
		}
		if (RegisterInternal(Pair.Value, true))
		{
			bChanged = true;
		}
	}

	if (AssetPaths.Num() != NextPaths.Num())
	{
		bChanged = true;
	}
	else
	{
		for (const FString& Path : NextPaths)
		{
			if (!AssetPaths.Contains(Path))
			{
				bChanged = true;
				break;
			}
		}
	}
	AssetPaths = MoveTemp(NextPaths);

	if (bChanged)
	{
		OnCatalogChanged.Broadcast();
	}
}

bool FCirrovaModuleCatalog::ResolveEffectiveDefinition(
	const FCirrovaModuleDefinitionRef& Ref,
	const FName FallbackTypeId,
	FCirrovaResolvedModuleDefinition& Out,
	FString* OutError
) const
{
	Out = FCirrovaResolvedModuleDefinition();

	if (!Ref.AssetPath.IsNull())
	{
		const FString PathString = Ref.AssetPath.ToString();
		UCirrovaModuleDefinition* Loaded = LoadObject<UCirrovaModuleDefinition>(nullptr, *PathString);
		if (!Loaded)
		{
			SetError(OutError, FString::Printf(TEXT("模块定义引用无效：无法加载资产 %s。"), *PathString));
			return false;
		}
		return ResolveDefinitionObject(*Loaded, Out, OutError);
	}

	if (!Ref.ClassPath.IsNull())
	{
		const FString PathString = Ref.ClassPath.ToString();
		UClass* LoadedClass = LoadClass<UCirrovaModuleDefinition>(nullptr, *PathString);
		const UCirrovaModuleDefinition* Definition = LoadedClass
			? Cast<UCirrovaModuleDefinition>(LoadedClass->GetDefaultObject())
			: nullptr;
		if (!Definition)
		{
			SetError(OutError, FString::Printf(TEXT("模块定义引用无效：无法加载类 %s 的模块定义。"), *PathString));
			return false;
		}
		return ResolveDefinitionObject(*Definition, Out, OutError);
	}

	if (!FallbackTypeId.IsNone())
	{
		const TStrongObjectPtr<UCirrovaModuleDefinition>* Found = Registered.Find(FallbackTypeId);
		if (Found && Found->Get() != nullptr)
		{
			return ResolveDefinitionObject(*Found->Get(), Out, OutError);
		}
	}

	if (SynthesizeBuiltInDefinition(FallbackTypeId, Out, OutError))
	{
		return true;
	}

	SetError(OutError, FString::Printf(TEXT("模块类型 %s 未找到定义。"), *FallbackTypeId.ToString()));
	return false;
}

bool FCirrovaModuleCatalog::ResolveByTypeId(
	const FName TypeId,
	FCirrovaResolvedModuleDefinition& Out,
	FString* OutError
) const
{
	const FCirrovaModuleDefinitionRef Ref;
	return ResolveEffectiveDefinition(Ref, TypeId, Out, OutError);
}

void FCirrovaModuleCatalog::GetEffectiveLibrary(TArray<FCirrovaResolvedModuleDefinition>& Out) const
{
	Out.Reset();

	TSet<FName> TypeIds;
	for (const TPair<FName, TStrongObjectPtr<UCirrovaModuleDefinition>>& Pair : Registered)
	{
		TypeIds.Add(Pair.Key);
	}
	TArray<FName> RegisteredTypes;
	FCirrovaModuleRegistry::Get().GetRegisteredTypes(RegisteredTypes);
	for (const FName& TypeId : RegisteredTypes)
	{
		TypeIds.Add(TypeId);
	}
	TArray<FName> BuiltInTypes;
	CirrovaBuiltInModuleDefaults::GetBuiltInTypes(BuiltInTypes);
	for (const FName& TypeId : BuiltInTypes)
	{
		TypeIds.Add(TypeId);
	}

	TArray<FName> SortedTypeIds;
	SortedTypeIds.Reserve(TypeIds.Num());
	for (const FName& TypeId : TypeIds)
	{
		SortedTypeIds.Add(TypeId);
	}
	SortedTypeIds.Sort([](const FName& A, const FName& B)
	{
		return A.ToString().Compare(B.ToString()) < 0;
	});

	for (const FName& TypeId : SortedTypeIds)
	{
		FCirrovaResolvedModuleDefinition Resolved;
		if (ResolveByTypeId(TypeId, Resolved, nullptr))
		{
			Out.Add(MoveTemp(Resolved));
		}
	}
}

	namespace
	{
		FCirrovaModuleTypeDescriptor MakeValidationDescriptor(const FCirrovaResolvedModuleDefinition& Resolved)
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
				if (Schema.Type != ECirrovaParameterValueType::Float)
				{
					// 描述符原生 schema 仅支持 Float；其他类型由 ValidateParameters 回调校验。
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
	}

	CirrovaModuleGraph::FCirrovaModuleValidationResolver FCirrovaModuleCatalog::MakeValidationResolver() const
	{
		CirrovaModuleGraph::FCirrovaModuleValidationResolver Resolver;
		Resolver.ResolveDescriptor = [this](
			const FName TypeId,
			FCirrovaModuleTypeDescriptor& OutDescriptor
		) -> bool
		{
			FCirrovaResolvedModuleDefinition Resolved;
			if (!ResolveByTypeId(TypeId, Resolved, nullptr))
			{
				return false;
			}
			OutDescriptor = MakeValidationDescriptor(Resolved);
			return true;
		};
		Resolver.ValidateParameters = [this](
			const FName TypeId,
			const TMap<FName, FCirrovaParameterValue>& Parameters,
			FString& OutError
		) -> bool
		{
			FCirrovaResolvedModuleDefinition Resolved;
			if (!ResolveByTypeId(TypeId, Resolved, &OutError))
			{
				return false;
			}
			return CirrovaModuleDefinitionValidation::ValidateParameterOverrides(Resolved.Parameters, Parameters, OutError);
		};
		return Resolver;
	}

	CirrovaModuleGraph::FCirrovaModuleValidationResolver FCirrovaModuleCatalog::MakeValidationResolver(
		const TArray<FCirrovaModuleNodeOverride>& ModuleNodeOverrides) const
	{
		CirrovaModuleGraph::FCirrovaModuleValidationResolver Resolver = MakeValidationResolver();
		if (ModuleNodeOverrides.IsEmpty()) { return Resolver; }

		TMap<int64, FCirrovaModuleDefinitionRef> Overrides;
		for (const FCirrovaModuleNodeOverride& Override : ModuleNodeOverrides)
		{
			if (Override.ModuleStableId > 0 && !Overrides.Contains(Override.ModuleStableId))
			{
				Overrides.Add(Override.ModuleStableId, Override.Definition);
			}
		}
		Resolver.ResolveNodeDescriptor = [this, Overrides](
			const int64 StableId,
			const FName TypeId,
			FCirrovaModuleTypeDescriptor& OutDescriptor) -> bool
		{
			FCirrovaModuleDefinitionRef Ref;
			if (const FCirrovaModuleDefinitionRef* Found = Overrides.Find(StableId)) { Ref = *Found; }
			FCirrovaResolvedModuleDefinition Resolved;
			if (!ResolveEffectiveDefinition(Ref, TypeId, Resolved, nullptr)) { return false; }
			OutDescriptor = MakeValidationDescriptor(Resolved);
			return true;
		};
		Resolver.ValidateNodeParameters = [this, Overrides](
			const int64 StableId,
			const FName TypeId,
			const TMap<FName, FCirrovaParameterValue>& Parameters,
			FString& OutError) -> bool
		{
			FCirrovaModuleDefinitionRef Ref;
			if (const FCirrovaModuleDefinitionRef* Found = Overrides.Find(StableId)) { Ref = *Found; }
			FCirrovaResolvedModuleDefinition Resolved;
			if (!ResolveEffectiveDefinition(Ref, TypeId, Resolved, &OutError)) { return false; }
			return CirrovaModuleDefinitionValidation::ValidateParameterOverrides(
				Resolved.Parameters, Parameters, OutError);
		};
		return Resolver;
	}
