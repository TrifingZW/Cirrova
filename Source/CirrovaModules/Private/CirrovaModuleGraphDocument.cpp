#include "CirrovaModuleGraphDocument.h"

#include "CirrovaModuleRegistry.h"
#include "Policies/CondensedJsonPrintPolicy.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonWriter.h"

namespace CirrovaGraphFormat
{
	constexpr TCHAR ValueKey[] = TEXT("Value");
	constexpr int32 MaxSources = 256;
	constexpr int32 MaxModules = 1024;
	constexpr int32 MaxEdges = MaxModules * 4; // 每个模块可有多个命名输入端口（如 Trigger + Shaft）。
	constexpr int32 MaxParameters = 64;
	constexpr int32 MaxCurvePoints = 1024;
	constexpr int32 MaxNameChars = 128;
	constexpr int32 MaxJsonChars = 4 * 1024 * 1024;

	bool IsNameText(const FString& Text)
	{
		if (Text.IsEmpty() || Text.Len() > MaxNameChars || Text.Equals(TEXT("None"), ESearchCase::IgnoreCase))
		{
			return false;
		}
		bool bHasVisibleChar = false;
		for (int32 Index = 0; Index < Text.Len(); ++Index)
		{
			const TCHAR Ch = Text[Index];
			if (Ch < TEXT(' ') || Ch == 0x7f)
			{
				return false;
			}
			bHasVisibleChar |= !FChar::IsWhitespace(Ch);
		}
		return bHasVisibleChar;
	}

	bool Fail(FString& Error, FString Reason)
	{
		Error = MoveTemp(Reason);
		return false;
	}

	const FCirrovaPortSchema* FindNamedPort(
		const FCirrovaModuleTypeDescriptor& Descriptor,
		const FName Name
	)
	{
		return Descriptor.Ports.FindByPredicate(
			[Name](const FCirrovaPortSchema& Port) { return Port.Name == Name; }
		);
	}

	bool HasInputDirection(const FCirrovaPortSchema& Port)
	{
		return Port.Direction == CirrovaContainer::EDirection::Input
			|| Port.Direction == CirrovaContainer::EDirection::Bidirectional;
	}

	bool HasOutputDirection(const FCirrovaPortSchema& Port)
	{
		return Port.Direction == CirrovaContainer::EDirection::Output
			|| Port.Direction == CirrovaContainer::EDirection::Bidirectional;
	}
}

const FName CirrovaModuleGraph::SourcePort(CirrovaGraphFormat::ValueKey);

FCirrovaModuleConfig FCirrovaGraphModule::ToConfig() const
{
	FCirrovaModuleConfig Config;
	Config.StableId = StableId;
	Config.TypeId = TypeId;
	Config.bEnabled = bEnabled;
	Config.LocalTransform = LocalTransform;
	Config.Parameters = Parameters;
	return Config;
}

bool FCirrovaModuleGraphDocument::Validate(FString& OutError) const
{
	return ValidateWithDiagnostic(OutError);
}

bool FCirrovaModuleGraphDocument::ValidateWithDiagnostic(
	FString& OutError,
	FName* OutCode,
	int64* OutNodeId,
	FName* OutPort,
	int64* OutEdgeId
) const
{
	CirrovaModuleGraph::FCirrovaModuleValidationResolver Resolver;
	Resolver.ResolveDescriptor = [](const FName TypeId, FCirrovaModuleTypeDescriptor& OutDescriptor)
	{
		return FCirrovaModuleRegistry::Get().GetDescriptor(TypeId, OutDescriptor);
	};
	Resolver.ValidateParameters = [](
		const FName TypeId,
		const TMap<FName, FCirrovaParameterValue>& Parameters,
		FString& InOutError
	)
	{
		return FCirrovaModuleRegistry::Get().ValidateParameters(TypeId, Parameters, InOutError);
	};
	return ValidateWithDiagnostic(OutError, OutCode, OutNodeId, OutPort, OutEdgeId, Resolver);
}

bool FCirrovaModuleGraphDocument::ValidateWithDiagnostic(
	FString& OutError,
	FName* OutCode,
	int64* OutNodeId,
	FName* OutPort,
	int64* OutEdgeId,
	const CirrovaModuleGraph::FCirrovaModuleValidationResolver& Resolver
) const
{
	using namespace CirrovaGraphFormat;
	const auto FailAt = [&](const TCHAR* Code, const FString& Message, const int64 NodeId, const FName Port, const int64 EdgeId)
	{
		OutError = Message;
		if (OutCode) { *OutCode = FName(Code); }
		if (OutNodeId) { *OutNodeId = NodeId; }
		if (OutPort) { *OutPort = Port; }
		if (OutEdgeId) { *OutEdgeId = EdgeId; }
		return false;
	};
	if (AssemblyId <= 0)
	{
		return FailAt(TEXT("Graph.SchemaInvalid"),
			TEXT("Expected a positive assembly_id."), 0, NAME_None, 0);
	}
	if (Sources.Num() > MaxSources || Modules.Num() > MaxModules || Edges.Num() > MaxEdges)
	{
		return FailAt(TEXT("Graph.Limit"), TEXT("Graph exceeds the source, module or edge limit."), 0, NAME_None, 0);
	}

	TSet<int64> SourceIds;
	TSet<FName> Channels;
	for (const FCirrovaGraphSource& Source : Sources)
	{
		if (Source.StableId <= 0 || SourceIds.Contains(Source.StableId))
		{
			return FailAt(TEXT("Graph.SourceInvalid"),
				FString::Printf(TEXT("Invalid or duplicate source ID %lld."), Source.StableId),
				Source.StableId, NAME_None, 0);
		}
		if (!IsNameText(Source.Channel.ToString()) || Channels.Contains(Source.Channel))
		{
			return FailAt(TEXT("Graph.SourceInvalid"),
				FString::Printf(TEXT("Source %lld needs a valid, unique channel."), Source.StableId),
				Source.StableId, NAME_None, 0);
		}
		SourceIds.Add(Source.StableId);
		Channels.Add(Source.Channel);
	}

	TSet<int64> ModuleIds;
	TMap<int64, FCirrovaModuleTypeDescriptor> ModuleDescriptors;
	for (const FCirrovaGraphModule& Module : Modules)
	{
		if (Module.StableId <= 0 || SourceIds.Contains(Module.StableId) || ModuleIds.Contains(Module.StableId))
		{
			return FailAt(TEXT("Graph.ModuleInvalid"),
				FString::Printf(TEXT("Invalid or duplicate module ID %lld."), Module.StableId),
				Module.StableId, NAME_None, 0);
		}
		FCirrovaModuleTypeDescriptor TypeDescriptor;
		const bool bResolved = IsNameText(Module.TypeId.ToString())
			&& (Resolver.ResolveNodeDescriptor.IsSet()
				? Resolver.ResolveNodeDescriptor(Module.StableId, Module.TypeId, TypeDescriptor)
				: (Resolver.ResolveDescriptor.IsSet()
					&& Resolver.ResolveDescriptor(Module.TypeId, TypeDescriptor)));
		if (!bResolved)
		{
			return FailAt(TEXT("Graph.ModuleInvalid"),
				FString::Printf(TEXT("Module %lld: unsupported type '%s'."), Module.StableId, *Module.TypeId.ToString()),
				Module.StableId, NAME_None, 0);
		}
		if (!Module.LocalTransform.IsValid() || Module.Parameters.Num() > MaxParameters)
		{
			return FailAt(TEXT("Graph.ModuleInvalid"),
				FString::Printf(TEXT("Module %lld: invalid transform or too many parameters."), Module.StableId),
				Module.StableId, NAME_None, 0);
		}
		for (const auto& Pair : Module.Parameters)
		{
			if (!IsNameText(Pair.Key.ToString()) || !Pair.Value.IsFinite())
			{
				return FailAt(TEXT("Graph.ParameterInvalid"),
					FString::Printf(TEXT("Module %lld: invalid parameter name or non-finite value."), Module.StableId),
					Module.StableId, Pair.Key, 0);
			}
		}
		if (Resolver.ValidateNodeParameters.IsSet() || Resolver.ValidateParameters.IsSet())
		{
			FString ParameterError;
			const bool bParametersValid = Resolver.ValidateNodeParameters.IsSet()
				? Resolver.ValidateNodeParameters(Module.StableId, Module.TypeId, Module.Parameters, ParameterError)
				: Resolver.ValidateParameters(Module.TypeId, Module.Parameters, ParameterError);
			if (!bParametersValid)
			{
				return FailAt(TEXT("Graph.ParameterInvalid"),
					FString::Printf(TEXT("Module %lld: %s"), Module.StableId, *ParameterError),
					Module.StableId, NAME_None, 0);
			}
		}
		TSet<FName> BoundSlots;
		for (const FCirrovaModuleRoleBinding& Binding : Module.RoleBindings)
		{
			if (!IsNameText(Binding.SlotName.ToString()) || BoundSlots.Contains(Binding.SlotName)
				|| (!Binding.RoleName.IsNone() && !IsNameText(Binding.RoleName.ToString())))
			{
				return FailAt(TEXT("Graph.RoleBindingInvalid"),
					FString::Printf(TEXT("Module %lld needs valid, unique role slot bindings with valid role names."), Module.StableId),
					Module.StableId, Binding.SlotName, 0);
			}
			BoundSlots.Add(Binding.SlotName);
		}
		ModuleIds.Add(Module.StableId);
		ModuleDescriptors.Add(Module.StableId, MoveTemp(TypeDescriptor));
	}

	TSet<int64> EdgeIds;
	TMap<int64, int32> SourceFanout;
	TMap<int64, TMap<FName, int32>> OutputFanout;
	TMap<int64, TMap<FName, int32>> InputOccupancy;
	TSet<FString> EndpointPairs;
	for (const FCirrovaGraphEdge& Edge : Edges)
	{
		if (Edge.StableId <= 0 || EdgeIds.Contains(Edge.StableId))
		{
			return FailAt(TEXT("Graph.EdgeInvalid"),
				FString::Printf(TEXT("Invalid or duplicate edge ID %lld."), Edge.StableId),
				Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
		}
		const FString PairKey = FString::Printf(
			TEXT("%lld|%s|%lld|%s"),
			Edge.Source.NodeId,
			*Edge.Source.Port.ToString(),
			Edge.Target.NodeId,
			*Edge.Target.Port.ToString());
		if (EndpointPairs.Contains(PairKey))
		{
			return FailAt(TEXT("Graph.EdgeConflict"),
				FString::Printf(TEXT("Edge %lld duplicates an existing endpoint pair."), Edge.StableId),
				Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
		}
		if (SourceIds.Contains(Edge.Source.NodeId))
		{
			const FCirrovaModuleTypeDescriptor* TargetDescriptor = ModuleDescriptors.Find(Edge.Target.NodeId);
			if (Edge.Source.Port != CirrovaModuleGraph::SourcePort || !TargetDescriptor)
			{
				return FailAt(TEXT("Graph.EdgeInvalid"),
					FString::Printf(TEXT("Edge %lld must bind an existing source output to an existing module input."), Edge.StableId),
					Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
			}
			const FCirrovaPortSchema* TargetPort = FindNamedPort(*TargetDescriptor, Edge.Target.Port);
			if (!TargetPort || !HasInputDirection(*TargetPort)
				|| TargetPort->Domain != CirrovaContainer::EDomain::SignalScalar)
			{
				return FailAt(TEXT("Graph.EdgeInvalid"),
					FString::Printf(TEXT("Edge %lld must bind an existing source output to a scalar module input."), Edge.StableId),
					Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
			}
			const int32 TargetCapacity = FMath::Max(1, TargetPort->MaxConnections);
			int32& SourceCount = SourceFanout.FindOrAdd(Edge.Source.NodeId);
			int32& Occupancy = InputOccupancy.FindOrAdd(Edge.Target.NodeId).FindOrAdd(Edge.Target.Port);
			if (SourceCount >= CirrovaModuleGraph::MaxFanout || Occupancy >= TargetCapacity)
			{
				return FailAt(TEXT("Graph.EdgeConflict"),
					FString::Printf(TEXT("Edge %lld exceeds source fanout or binds an occupied input."), Edge.StableId),
					Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
			}
			++SourceCount;
			++Occupancy;
			EdgeIds.Add(Edge.StableId);
			EndpointPairs.Add(PairKey);
			continue;
		}
		const FCirrovaModuleTypeDescriptor* SourceDescriptor = ModuleDescriptors.Find(Edge.Source.NodeId);
		if (!SourceDescriptor)
		{
			return FailAt(TEXT("Graph.EdgeInvalid"),
				FString::Printf(TEXT("Edge %lld must bind an existing source output or module output to an existing module input."), Edge.StableId),
				Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
		}
		if (Edge.Source.NodeId == Edge.Target.NodeId)
		{
			return FailAt(TEXT("Graph.EdgeInvalid"),
				FString::Printf(TEXT("Edge %lld cannot connect a module to itself."), Edge.StableId),
				Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
		}
		const FCirrovaModuleTypeDescriptor* TargetDescriptor = ModuleDescriptors.Find(Edge.Target.NodeId);
		if (!TargetDescriptor)
		{
			return FailAt(TEXT("Graph.EdgeInvalid"),
				FString::Printf(TEXT("Edge %lld must bind an existing module output to an existing module input."), Edge.StableId),
				Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
		}
		const FCirrovaPortSchema* SourcePort = FindNamedPort(*SourceDescriptor, Edge.Source.Port);
		const FCirrovaPortSchema* TargetPort = FindNamedPort(*TargetDescriptor, Edge.Target.Port);
		if (!SourcePort || !HasOutputDirection(*SourcePort)
			|| !TargetPort || !HasInputDirection(*TargetPort))
		{
			return FailAt(TEXT("Graph.EdgeInvalid"),
				FString::Printf(TEXT("Edge %lld must bind an existing module output to an existing module input."), Edge.StableId),
				Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
		}
		if (SourcePort->Domain != TargetPort->Domain)
		{
			return FailAt(TEXT("Graph.EdgeDomainMismatch"),
				FString::Printf(TEXT("Edge %lld connects module ports with mismatched domains."), Edge.StableId),
				Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
		}
		const int32 SourceLimit = FMath::Min(
			FMath::Max(1, SourcePort->MaxConnections),
			CirrovaModuleGraph::MaxFanout);
		const int32 TargetLimit = FMath::Max(1, TargetPort->MaxConnections);
		int32& OutputCount = OutputFanout.FindOrAdd(Edge.Source.NodeId).FindOrAdd(Edge.Source.Port);
		int32& Occupancy = InputOccupancy.FindOrAdd(Edge.Target.NodeId).FindOrAdd(Edge.Target.Port);
		if (OutputCount >= SourceLimit || Occupancy >= TargetLimit)
		{
			return FailAt(TEXT("Graph.EdgeConflict"),
				FString::Printf(TEXT("Edge %lld exceeds module output fanout or input capacity."), Edge.StableId),
				Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
		}
		++OutputCount;
		++Occupancy;
		EdgeIds.Add(Edge.StableId);
		EndpointPairs.Add(PairKey);
	}
	OutError.Reset();
	if (OutCode) { *OutCode = NAME_None; }
	if (OutNodeId) { *OutNodeId = 0; }
	if (OutPort) { *OutPort = NAME_None; }
	if (OutEdgeId) { *OutEdgeId = 0; }
	return true;
}

namespace CirrovaGraphFormat
{
	using FWriter = TJsonWriter<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>;

	template <typename T>
	TArray<int32> StableOrder(const TArray<T>& Items)
	{
		TArray<int32> Order;
		Order.Reserve(Items.Num());
		for (int32 I = 0; I < Items.Num(); ++I)
		{
			Order.Add(I);
		}
		Order.Sort([&Items](int32 A, int32 B) { return Items[A].StableId < Items[B].StableId; });
		return Order;
	}

	void WriteTransform(FWriter& Writer, const FTransform& Transform)
	{
		const FVector T = Transform.GetTranslation();
		const FQuat R = Transform.GetRotation();
		const FVector S = Transform.GetScale3D();
		Writer.WriteObjectStart(TEXT("local_transform"));
		Writer.WriteArrayStart(TEXT("translation"));
		for (double V : {T.X, T.Y, T.Z}) { Writer.WriteValue(V); }
		Writer.WriteArrayEnd();
		Writer.WriteArrayStart(TEXT("rotation"));
		for (double V : {R.X, R.Y, R.Z, R.W}) { Writer.WriteValue(V); }
		Writer.WriteArrayEnd();
		Writer.WriteArrayStart(TEXT("scale"));
		for (double V : {S.X, S.Y, S.Z}) { Writer.WriteValue(V); }
		Writer.WriteArrayEnd();
		Writer.WriteObjectEnd();
	}

	void WriteEndpoint(FWriter& Writer, const TCHAR* Field, int64 NodeId, const FName Port)
	{
		Writer.WriteObjectStart(Field);
		Writer.WriteValue(TEXT("node_id"), LexToString(NodeId));
		Writer.WriteValue(TEXT("port"), Port.ToString());
		Writer.WriteObjectEnd();
	}

	void WriteParameterObject(FWriter& Writer, const FString& Identifier, const FCirrovaParameterValue& Value)
	{
		Writer.WriteObjectStart(Identifier);
		const TCHAR* TypeName = TEXT("float");
		switch (Value.Type)
		{
		case ECirrovaParameterValueType::Bool: TypeName = TEXT("bool"); break;
		case ECirrovaParameterValueType::Int32: TypeName = TEXT("int"); break;
		case ECirrovaParameterValueType::Float: TypeName = TEXT("float"); break;
		case ECirrovaParameterValueType::Enum: TypeName = TEXT("enum"); break;
		case ECirrovaParameterValueType::Vector: TypeName = TEXT("vector"); break;
		case ECirrovaParameterValueType::Curve: TypeName = TEXT("curve"); break;
		}
		Writer.WriteValue(TEXT("type"), FString(TypeName));
		switch (Value.Type)
		{
		case ECirrovaParameterValueType::Bool:
			Writer.WriteValue(TEXT("value"), Value.BoolValue);
			break;
		case ECirrovaParameterValueType::Int32:
			Writer.WriteValue(TEXT("value"), Value.IntValue);
			break;
		case ECirrovaParameterValueType::Float:
			Writer.WriteValue(TEXT("value"), static_cast<double>(Value.FloatValue));
			break;
		case ECirrovaParameterValueType::Enum:
			Writer.WriteValue(TEXT("value"), Value.EnumValue.ToString());
			break;
		case ECirrovaParameterValueType::Vector:
			Writer.WriteObjectStart(TEXT("value"));
			Writer.WriteValue(TEXT("x"), Value.VectorValue.X);
			Writer.WriteValue(TEXT("y"), Value.VectorValue.Y);
			Writer.WriteValue(TEXT("z"), Value.VectorValue.Z);
			Writer.WriteObjectEnd();
			break;
		case ECirrovaParameterValueType::Curve:
			Writer.WriteArrayStart(TEXT("value"));
			for (const FVector2D& Point : Value.CurvePoints)
			{
				Writer.WriteObjectStart();
				Writer.WriteValue(TEXT("x"), Point.X);
				Writer.WriteValue(TEXT("y"), Point.Y);
				Writer.WriteObjectEnd();
			}
			Writer.WriteArrayEnd();
			break;
		}
		Writer.WriteObjectEnd();
	}
}

bool FCirrovaModuleGraphDocument::ToJson(
	FString& OutJson,
	FString& OutError,
	const CirrovaModuleGraph::FCirrovaModuleValidationResolver* Resolver
) const
{
	using namespace CirrovaGraphFormat;
	const bool bValid = Resolver
		? ValidateWithDiagnostic(OutError, nullptr, nullptr, nullptr, nullptr, *Resolver)
		: Validate(OutError);
	if (!bValid) { return false; }

	FString Json;
	const auto Writer = TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&Json);
	Writer->WriteObjectStart();
	Writer->WriteValue(TEXT("assembly_id"), LexToString(AssemblyId));
	Writer->WriteArrayStart(TEXT("sources"));
	for (const int32 I : StableOrder(Sources))
	{
		Writer->WriteObjectStart();
		Writer->WriteValue(TEXT("stable_id"), LexToString(Sources[I].StableId));
		Writer->WriteValue(TEXT("channel"), Sources[I].Channel.ToString());
		Writer->WriteObjectEnd();
	}
	Writer->WriteArrayEnd();
	Writer->WriteArrayStart(TEXT("modules"));
	for (const int32 I : StableOrder(Modules))
	{
		const FCirrovaGraphModule& Module = Modules[I];
		Writer->WriteObjectStart();
		Writer->WriteValue(TEXT("stable_id"), LexToString(Module.StableId));
		Writer->WriteValue(TEXT("type_id"), Module.TypeId.ToString());
		Writer->WriteValue(TEXT("enabled"), Module.bEnabled);
		WriteTransform(*Writer, Module.LocalTransform);
		Writer->WriteObjectStart(TEXT("parameters"));
		TArray<TPair<FString, const FCirrovaParameterValue*>> Parameters;
		Parameters.Reserve(Module.Parameters.Num());
		for (const auto& Pair : Module.Parameters) { Parameters.Emplace(Pair.Key.ToString(), &Pair.Value); }
		Parameters.Sort([](const auto& A, const auto& B) { return A.Key.Compare(B.Key, ESearchCase::CaseSensitive) < 0; });
		for (const auto& Pair : Parameters) { WriteParameterObject(*Writer, Pair.Key, *Pair.Value); }
		Writer->WriteObjectEnd();
		Writer->WriteArrayStart(TEXT("role_bindings"));
		TArray<int32> RoleOrder;
		RoleOrder.Reserve(Module.RoleBindings.Num());
		for (int32 BindingIndex = 0; BindingIndex < Module.RoleBindings.Num(); ++BindingIndex)
		{
			RoleOrder.Add(BindingIndex);
		}
		RoleOrder.Sort([&Module](const int32 A, const int32 B)
		{
			const FString& SlotA = Module.RoleBindings[A].SlotName.ToString();
			const FString& SlotB = Module.RoleBindings[B].SlotName.ToString();
			return SlotA == SlotB
				? Module.RoleBindings[A].RoleName.ToString() < Module.RoleBindings[B].RoleName.ToString()
				: SlotA < SlotB;
		});
		for (const int32 BindingIndex : RoleOrder)
		{
			const FCirrovaModuleRoleBinding& Binding = Module.RoleBindings[BindingIndex];
			Writer->WriteObjectStart();
			Writer->WriteValue(TEXT("slot_name"), Binding.SlotName.ToString());
			Writer->WriteValue(TEXT("role_name"), Binding.RoleName.IsNone() ? FString() : Binding.RoleName.ToString());
			Writer->WriteObjectEnd();
		}
		Writer->WriteArrayEnd();
		Writer->WriteObjectEnd();
	}
	Writer->WriteArrayEnd();
	Writer->WriteArrayStart(TEXT("edges"));
	for (const int32 I : StableOrder(Edges))
	{
		const FCirrovaGraphEdge& Edge = Edges[I];
		Writer->WriteObjectStart();
		Writer->WriteValue(TEXT("stable_id"), LexToString(Edge.StableId));
		WriteEndpoint(*Writer, TEXT("source"), Edge.Source.NodeId, Edge.Source.Port);
		WriteEndpoint(*Writer, TEXT("target"), Edge.Target.NodeId, Edge.Target.Port);
		Writer->WriteObjectEnd();
	}
	Writer->WriteArrayEnd();
	Writer->WriteObjectEnd();
	if (!Writer->Close() || Json.Len() > MaxJsonChars) { return Fail(OutError, TEXT("Cannot encode graph within JSON size limit.")); }
	OutJson = MoveTemp(Json);
	return true;
}

namespace CirrovaGraphFormat
{
	// Read schema-shaped tokens directly: duplicate fields cannot disappear into a JSON object/map,
	// and an unexpected nested container is rejected without building its subtree.
	class FGraphReader
	{
	public:
		FGraphReader(const FString& Json, FString& InError) : Reader(TJsonReaderFactory<>::Create(Json)), Error(InError) {}

		bool Read(FCirrovaModuleGraphDocument& Doc)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("assembly_id"), TEXT("sources"), TEXT("modules"), TEXT("edges")};
			if (!Next() || !Object(Fields, [&](int32 Field)
			{
				switch (Field)
				{
				case 0: return Id(Doc.AssemblyId);
				case 1: return Array(Doc.Sources, MaxSources, [&](auto& S) { return Source(S); });
				case 2: return Array(Doc.Modules, MaxModules, [&](auto& M) { return Module(M); });
				default: return Array(Doc.Edges, MaxEdges, [&](auto& E) { return Edge(E); });
				}
			})) { return false; }
			return (!Reader->ReadNext(Token) && Reader->GetErrorMessage().IsEmpty()) || Bad(TEXT("Trailing JSON input."));
		}

	private:
		TSharedRef<TJsonReader<>> Reader;
		FString& Error;
		EJsonNotation Token = EJsonNotation::Error;

		bool Bad(const TCHAR* Reason)
		{
			return Fail(Error, FString::Printf(TEXT("Graph JSON at %d:%d: %s"), Reader->GetLineNumber(), Reader->GetCharacterNumber(), Reason));
		}

		bool Next()
		{
			return (Reader->ReadNext(Token) && Token != EJsonNotation::Error) || Bad(TEXT("Malformed or truncated JSON."));
		}

		template <SIZE_T N, typename F>
		bool Object(const TCHAR* const (&Fields)[N], F ReadField, const uint32 OptionalMask = 0)
		{
			static_assert(N < 32);
			if (Token != EJsonNotation::ObjectStart) { return Bad(TEXT("Expected object.")); }
			uint32 Seen = 0;
			while (Next())
			{
				if (Token == EJsonNotation::ObjectEnd)
				{
					for (int32 I = 0; I < static_cast<int32>(N); ++I)
					{
						if (!(Seen & (1u << I)) && !(OptionalMask & (1u << I)))
						{
							return Bad(*FString::Printf(TEXT("Missing field '%s'."), Fields[I]));
						}
					}
					return true;
				}
				const FString& Key = Reader->GetIdentifier();
				int32 I = 0;
				while (I < static_cast<int32>(N) && !Key.Equals(Fields[I], ESearchCase::CaseSensitive)) { ++I; }
				if (I == static_cast<int32>(N)) { return Bad(TEXT("Unknown field.")); }
				if (Seen & (1u << I)) { return Bad(*FString::Printf(TEXT("Duplicate field '%s'."), Fields[I])); }
				Seen |= 1u << I;
				if (!ReadField(I)) { return false; }
			}
			return false;
		}

		template <typename T, typename F>
		bool Array(TArray<T>& Items, int32 Limit, F ReadItem)
		{
			if (Token != EJsonNotation::ArrayStart) { return Bad(TEXT("Expected array.")); }
			while (Next())
			{
				if (Token == EJsonNotation::ArrayEnd) { return true; }
				if (Items.Num() >= Limit) { return Bad(TEXT("Array count exceeds limit.")); }
				if (!ReadItem(Items.AddDefaulted_GetRef())) { return false; }
			}
			return false;
		}

		bool Id(int64& Out)
		{
			if (Token != EJsonNotation::String) { return Bad(TEXT("IDs must be decimal strings.")); }
			const FString& Digits = Reader->GetValueAsString();
			if (Digits.IsEmpty() || Digits.Len() > 19 || Digits[0] == TEXT('0')) { return Bad(TEXT("Expected positive canonical ID.")); }
			int64 Value = 0;
			for (int32 I = 0; I < Digits.Len(); ++I)
			{
				const int32 Digit = Digits[I] - TEXT('0');
				if (Digit < 0 || Digit > 9 || Value > (MAX_int64 - Digit) / 10) { return Bad(TEXT("Invalid or overflowing ID.")); }
				Value = Value * 10 + Digit;
			}
			Out = Value;
			return true;
		}

		bool Name(FName& Out)
		{
			if (Token != EJsonNotation::String || !IsNameText(Reader->GetValueAsString())) { return Bad(TEXT("Invalid or overlong name.")); }
			Out = FName(*Reader->GetValueAsString());
			return true;
		}

		bool Number(double& Out)
		{
			if (Token != EJsonNotation::Number) { return Bad(TEXT("Expected a number.")); }
			Out = Reader->GetValueAsNumber();
			return FMath::IsFinite(Out) || Bad(TEXT("Expected a finite number."));
		}

		template <SIZE_T N>
		bool Tuple(double (&Values)[N])
		{
			if (Token != EJsonNotation::ArrayStart) { return Bad(TEXT("Expected coordinate array.")); }
			for (double& V : Values) { if (!Next() || !Number(V)) { return false; } }
			return Next() && (Token == EJsonNotation::ArrayEnd || Bad(TEXT("Incorrect coordinate count.")));
		}

		bool Transform(FTransform& Out)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("translation"), TEXT("rotation"), TEXT("scale")};
			double T[3], R[4], S[3];
			if (!Object(Fields, [&](int32 I) { return I == 0 ? Tuple(T) : I == 1 ? Tuple(R) : Tuple(S); })) { return false; }
			const FQuat Rotation(R[0], R[1], R[2], R[3]);
			if (!Rotation.IsNormalized()) { return Bad(TEXT("Rotation must be a normalized quaternion (xyzw).")); }
			Out = FTransform(Rotation, FVector(T[0], T[1], T[2]), FVector(S[0], S[1], S[2]));
			return true;
		}

		bool ReadIntValue(int32& Out)
		{
			double NumberValue = 0.0;
			if (!Number(NumberValue)) { return false; }
			if (NumberValue < static_cast<double>(MIN_int32) || NumberValue > static_cast<double>(MAX_int32))
			{
				return Bad(TEXT("Parameter integer is out of range."));
			}
			const int32 Parsed = static_cast<int32>(NumberValue);
			if (static_cast<double>(Parsed) != NumberValue)
			{
				return Bad(TEXT("Expected an integer parameter value."));
			}
			Out = Parsed;
			return true;
		}

		bool ReadFloatValue(float& Out)
		{
			double NumberValue = 0.0;
			if (!Number(NumberValue)) { return false; }
			if (FMath::Abs(NumberValue) > TNumericLimits<float>::Max())
			{
				return Bad(TEXT("Parameter exceeds float range."));
			}
			Out = static_cast<float>(NumberValue);
			return true;
		}

		bool ReadVectorValue(FVector& Out)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("x"), TEXT("y"), TEXT("z")};
			double X = 0.0;
			double Y = 0.0;
			double Z = 0.0;
			if (!Object(Fields, [&](int32 I) { return I == 0 ? Number(X) : I == 1 ? Number(Y) : Number(Z); }))
			{
				return false;
			}
			Out = FVector(X, Y, Z);
			return true;
		}

		bool ReadCurveValue(TArray<FVector2D>& Out)
		{
			if (Token != EJsonNotation::ArrayStart) { return Bad(TEXT("Expected a curve point array.")); }
			while (Next())
			{
				if (Token == EJsonNotation::ArrayEnd) { return true; }
				if (Out.Num() >= MaxCurvePoints) { return Bad(TEXT("Curve point count exceeds limit.")); }
				static constexpr const TCHAR* Fields[] = {TEXT("x"), TEXT("y")};
				double X = 0.0;
				double Y = 0.0;
				if (!Object(Fields, [&](int32 I) { return I == 0 ? Number(X) : Number(Y); }))
				{
					return false;
				}
				Out.Add(FVector2D(X, Y));
			}
			return false;
		}

		bool ParameterValue(FCirrovaParameterValue& Out)
		{
			if (Token == EJsonNotation::Number)
			{
				double NumberValue = 0.0;
				if (!Number(NumberValue)) { return false; }
				if (FMath::Abs(NumberValue) > TNumericLimits<float>::Max())
				{
					return Bad(TEXT("Parameter exceeds float range."));
				}
				Out = FCirrovaParameterValue::MakeFloat(static_cast<float>(NumberValue));
				return true;
			}
			if (Token != EJsonNotation::ObjectStart)
			{
				return Bad(TEXT("Expected a parameter value object."));
			}
			FCirrovaParameterValue Value;
			ECirrovaParameterValueType ValueType = ECirrovaParameterValueType::Float;
			bool bHasType = false;
			static constexpr const TCHAR* Fields[] = {TEXT("type"), TEXT("value")};
			const bool bParsed = Object(Fields, [&](int32 Field) -> bool
			{
				if (Field == 0)
				{
					if (Token != EJsonNotation::String)
					{
						return Bad(TEXT("Expected a parameter type name."));
					}
					const FString& TypeName = Reader->GetValueAsString();
					if (TypeName.Equals(TEXT("bool"), ESearchCase::CaseSensitive))
					{
						ValueType = ECirrovaParameterValueType::Bool;
					}
					else if (TypeName.Equals(TEXT("int"), ESearchCase::CaseSensitive))
					{
						ValueType = ECirrovaParameterValueType::Int32;
					}
					else if (TypeName.Equals(TEXT("float"), ESearchCase::CaseSensitive))
					{
						ValueType = ECirrovaParameterValueType::Float;
					}
					else if (TypeName.Equals(TEXT("enum"), ESearchCase::CaseSensitive))
					{
						ValueType = ECirrovaParameterValueType::Enum;
					}
					else if (TypeName.Equals(TEXT("vector"), ESearchCase::CaseSensitive))
					{
						ValueType = ECirrovaParameterValueType::Vector;
					}
					else if (TypeName.Equals(TEXT("curve"), ESearchCase::CaseSensitive))
					{
						ValueType = ECirrovaParameterValueType::Curve;
					}
					else
					{
						return Bad(TEXT("Unknown parameter value type."));
					}
					Value.Type = ValueType;
					bHasType = true;
					return true;
				}
				if (!bHasType)
				{
					return Bad(TEXT("Parameter type must precede value."));
				}
				switch (ValueType)
				{
				case ECirrovaParameterValueType::Bool:
					if (Token != EJsonNotation::Boolean)
					{
						return Bad(TEXT("Expected a boolean parameter value."));
					}
					Value.BoolValue = Reader->GetValueAsBoolean();
					return true;
				case ECirrovaParameterValueType::Int32:
					return ReadIntValue(Value.IntValue);
				case ECirrovaParameterValueType::Float:
					return ReadFloatValue(Value.FloatValue);
				case ECirrovaParameterValueType::Enum:
					return Name(Value.EnumValue);
				case ECirrovaParameterValueType::Vector:
					return ReadVectorValue(Value.VectorValue);
				case ECirrovaParameterValueType::Curve:
					return ReadCurveValue(Value.CurvePoints);
				default:
					return Bad(TEXT("Unknown parameter value type."));
				}
			});
			if (!bParsed)
			{
				return false;
			}
			Out = MoveTemp(Value);
			return true;
		}

		bool Parameters(TMap<FName, FCirrovaParameterValue>& Out)
		{
			if (Token != EJsonNotation::ObjectStart) { return Bad(TEXT("Expected parameters object.")); }
			while (Next())
			{
				if (Token == EJsonNotation::ObjectEnd) { return true; }
				const FString Key = Reader->GetIdentifier();
				if (Out.Num() >= MaxParameters || !IsNameText(Key)) { return Bad(TEXT("Invalid parameter name or count.")); }
				FCirrovaParameterValue Value;
				if (!ParameterValue(Value)) { return false; }
				const FName NameKey(*Key);
				if (Out.Contains(NameKey)) { return Bad(TEXT("Duplicate parameter name.")); }
				Out.Add(NameKey, MoveTemp(Value));
			}
			return false;
		}

		bool Source(FCirrovaGraphSource& Out)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("stable_id"), TEXT("channel")};
			return Object(Fields, [&](int32 I) { return I == 0 ? Id(Out.StableId) : Name(Out.Channel); });
		}

		bool OptionalName(FName& Out)
		{
			if (Token != EJsonNotation::String) { return Bad(TEXT("Expected a name string.")); }
			const FString& Text = Reader->GetValueAsString();
			if (Text.IsEmpty())
			{
				Out = NAME_None;
				return true;
			}
			if (!IsNameText(Text)) { return Bad(TEXT("Invalid or overlong name.")); }
			Out = FName(*Text);
			return true;
		}

		bool RoleBinding(FCirrovaModuleRoleBinding& Out)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("slot_name"), TEXT("role_name")};
			return Object(Fields, [&](int32 I) { return I == 0 ? Name(Out.SlotName) : OptionalName(Out.RoleName); });
		}

		bool RoleBindings(TArray<FCirrovaModuleRoleBinding>& Out)
		{
			if (Token != EJsonNotation::ArrayStart) { return Bad(TEXT("Expected role bindings array.")); }
			while (Next())
			{
				if (Token == EJsonNotation::ArrayEnd) { return true; }
				if (Out.Num() >= MaxModules) { return Bad(TEXT("Role binding count exceeds limit.")); }
				FCirrovaModuleRoleBinding Binding;
				if (!RoleBinding(Binding)) { return false; }
				Out.Add(MoveTemp(Binding));
			}
			return false;
		}

		bool Module(FCirrovaGraphModule& Out)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("stable_id"), TEXT("type_id"), TEXT("enabled"), TEXT("local_transform"), TEXT("parameters"), TEXT("role_bindings")};
			return Object(Fields, [&](int32 I)
			{
				switch (I)
				{
				case 0: return Id(Out.StableId);
				case 1: return Name(Out.TypeId);
				case 2:
					if (Token != EJsonNotation::Boolean) { return Bad(TEXT("Expected boolean enabled flag.")); }
					Out.bEnabled = Reader->GetValueAsBoolean();
					return true;
				case 3: return Transform(Out.LocalTransform);
				case 4: return Parameters(Out.Parameters);
				default: return RoleBindings(Out.RoleBindings);
				}
			});
		}

		bool Endpoint(FCirrovaGraphEndpoint& Out)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("node_id"), TEXT("port")};
			return Object(Fields, [&](int32 I) { return I == 0 ? Id(Out.NodeId) : Name(Out.Port); });
		}

		bool Edge(FCirrovaGraphEdge& Out)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("stable_id"), TEXT("source"), TEXT("target")};
			return Object(Fields, [&](int32 I) { return I == 0 ? Id(Out.StableId) : I == 1 ? Endpoint(Out.Source) : Endpoint(Out.Target); });
		}
	};
}

bool FCirrovaModuleGraphDocument::FromJson(
	const FString& Json,
	FCirrovaModuleGraphDocument& Out,
	FString& OutError,
	const CirrovaModuleGraph::FCirrovaModuleValidationResolver* Resolver
)
{
	using namespace CirrovaGraphFormat;
	if (Json.IsEmpty() || Json.Len() > MaxJsonChars || FCString::Strlen(*Json) != Json.Len())
	{
		return Fail(OutError, TEXT("Empty, oversized or NUL-containing JSON input."));
	}
	FCirrovaModuleGraphDocument Candidate;
	FGraphReader Parser(Json, OutError);
	if (!Parser.Read(Candidate)) { return false; }
	const bool bValid = Resolver
		? Candidate.ValidateWithDiagnostic(OutError, nullptr, nullptr, nullptr, nullptr, *Resolver)
		: Candidate.Validate(OutError);
	if (!bValid) { return false; }
	Out = MoveTemp(Candidate);
	return true;
}
