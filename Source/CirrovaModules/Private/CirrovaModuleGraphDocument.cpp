#include "CirrovaModuleGraphDocument.h"

#include "CirrovaModuleRegistry.h"
#include "Policies/CondensedJsonPrintPolicy.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonWriter.h"

namespace CirrovaGraphFormat
{
	constexpr TCHAR LevelKey[] = TEXT("Level");
	constexpr TCHAR TriggerKey[] = TEXT("Trigger");
	constexpr TCHAR ShaftKey[] = TEXT("Shaft");
	constexpr int32 MaxSources = 256;
	constexpr int32 MaxModules = 1024;
	constexpr int32 MaxEdges = MaxModules * 4; // 每个模块可有多个命名输入端口（如 Trigger + Shaft）。
	constexpr int32 MaxParameters = 64;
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

	bool HasPort(
		const FCirrovaModuleTypeDescriptor& Descriptor,
		const FName Name,
		const CirrovaContainer::EDomain Domain
	)
	{
		return Descriptor.Ports.FindByPredicate(
			[Name, Domain](const FCirrovaPortSchema& Port)
			{
				return Port.Name == Name
					&& Port.Domain == Domain
					&& (Port.Direction == CirrovaContainer::EDirection::Input
						|| Port.Direction == CirrovaContainer::EDirection::Bidirectional);
			}
		) != nullptr;
	}
}

const FName CirrovaModuleGraph::SourcePort(CirrovaGraphFormat::LevelKey);
const FName CirrovaModuleGraph::SinkPort(CirrovaGraphFormat::TriggerKey);
const FName CirrovaModuleGraph::ShaftPort(CirrovaGraphFormat::ShaftKey);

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
	if (SchemaVersion != CirrovaModuleGraph::SchemaVersion || AssemblyId <= 0)
	{
		return FailAt(TEXT("Graph.SchemaInvalid"),
			TEXT("Expected schema_version 0 and a positive assembly_id."), 0, NAME_None, 0);
	}
	if (Sources.Num() > MaxSources || Modules.Num() > MaxModules || Edges.Num() > MaxEdges)
	{
		return FailAt(TEXT("Graph.Limit"), TEXT("Graph exceeds the source, module or edge limit."), 0, NAME_None, 0);
	}
	if (Anchors.Num() > CirrovaModuleGraph::MaxAnchors)
	{
		return FailAt(TEXT("Graph.Limit"), TEXT("Graph exceeds the anchor limit."), 0, NAME_None, 0);
	}

	TSet<int64> AnchorIds;
	TSet<FName> AnchorNames;
	for (const FCirrovaGraphAnchor& Anchor : Anchors)
	{
		if (Anchor.StableId <= 0 || AnchorIds.Contains(Anchor.StableId))
		{
			return FailAt(TEXT("Graph.AnchorInvalid"),
				FString::Printf(TEXT("Invalid or duplicate anchor ID %lld."), Anchor.StableId),
				Anchor.StableId, NAME_None, 0);
		}
		if (!IsNameText(Anchor.Anchor.ToString()) || AnchorNames.Contains(Anchor.Anchor))
		{
			return FailAt(TEXT("Graph.AnchorInvalid"),
				FString::Printf(TEXT("Anchor %lld needs a valid, unique name."), Anchor.StableId),
				Anchor.StableId, NAME_None, 0);
		}
		AnchorIds.Add(Anchor.StableId);
		AnchorNames.Add(Anchor.Anchor);
	}

	TMap<int64, int32> Fanout;
	TSet<FName> Channels;
	for (const FCirrovaGraphSource& Source : Sources)
	{
		if (Source.StableId <= 0 || Fanout.Contains(Source.StableId) || AnchorIds.Contains(Source.StableId))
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
		Channels.Add(Source.Channel);
		Fanout.Add(Source.StableId, 0);
	}

	const FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
	TSet<int64> ModuleIds;
	TMap<int64, FCirrovaModuleTypeDescriptor> ModuleDescriptors;
	for (const FCirrovaGraphModule& Module : Modules)
	{
		if (Module.StableId <= 0 || Fanout.Contains(Module.StableId) || ModuleIds.Contains(Module.StableId)
			|| AnchorIds.Contains(Module.StableId))
		{
			return FailAt(TEXT("Graph.ModuleInvalid"),
				FString::Printf(TEXT("Invalid or duplicate module ID %lld."), Module.StableId),
				Module.StableId, NAME_None, 0);
		}
		FCirrovaModuleTypeDescriptor TypeDescriptor;
		if (Module.TypeVersion != CirrovaModuleGraph::EffectorTypeVersion || !IsNameText(Module.TypeId.ToString()) ||
			!Registry.GetDescriptor(Module.TypeId, TypeDescriptor))
		{
			return FailAt(TEXT("Graph.ModuleInvalid"),
				FString::Printf(TEXT("Module %lld: unsupported type '%s' version %d."),
					Module.StableId, *Module.TypeId.ToString(), Module.TypeVersion),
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
			if (!IsNameText(Pair.Key.ToString()) || !FMath::IsFinite(Pair.Value))
			{
				return FailAt(TEXT("Graph.ParameterInvalid"),
					FString::Printf(TEXT("Module %lld: invalid parameter name or non-finite value."), Module.StableId),
					Module.StableId, Pair.Key, 0);
			}
		}
		FString ParameterError;
		if (!Registry.ValidateParameters(Module.TypeId, Module.Parameters, ParameterError))
		{
			return FailAt(TEXT("Graph.ParameterInvalid"),
				FString::Printf(TEXT("Module %lld: %s"), Module.StableId, *ParameterError),
				Module.StableId, NAME_None, 0);
		}
		ModuleIds.Add(Module.StableId);
		ModuleDescriptors.Add(Module.StableId, MoveTemp(TypeDescriptor));
	}

	TSet<int64> EdgeIds;
	TMap<int64, TSet<FName>> BoundInputs;
	TSet<int64> UsedAnchors;
	for (const FCirrovaGraphEdge& Edge : Edges)
	{
		if (Edge.StableId <= 0 || EdgeIds.Contains(Edge.StableId))
		{
			return FailAt(TEXT("Graph.EdgeInvalid"),
				FString::Printf(TEXT("Invalid or duplicate edge ID %lld."), Edge.StableId),
				Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
		}
		int32* Count = Fanout.Find(Edge.Source.NodeId);
		if (Count)
		{
			const FCirrovaModuleTypeDescriptor* TypeDescriptor = ModuleDescriptors.Find(Edge.Target.NodeId);
			if (Edge.Source.Port != CirrovaModuleGraph::SourcePort || !TypeDescriptor
				|| !HasPort(*TypeDescriptor, Edge.Target.Port, CirrovaContainer::EDomain::SignalScalar))
			{
				return FailAt(TEXT("Graph.EdgeInvalid"),
					FString::Printf(TEXT("Edge %lld must bind an existing source output to an existing module input."), Edge.StableId),
					Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
			}
			if (*Count >= CirrovaModuleGraph::MaxFanout
				|| BoundInputs.FindOrAdd(Edge.Target.NodeId).Contains(Edge.Target.Port))
			{
				return FailAt(TEXT("Graph.EdgeConflict"),
					FString::Printf(TEXT("Edge %lld exceeds source fanout or binds an occupied input."), Edge.StableId),
					Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
			}
			++*Count;
			BoundInputs.FindOrAdd(Edge.Target.NodeId).Add(Edge.Target.Port);
			EdgeIds.Add(Edge.StableId);
		}
		else if (AnchorIds.Contains(Edge.Source.NodeId))
		{
			const FCirrovaModuleTypeDescriptor* TypeDescriptor = ModuleDescriptors.Find(Edge.Target.NodeId);
			if (Edge.Source.Port != CirrovaModuleGraph::ShaftPort || !TypeDescriptor
				|| !HasPort(*TypeDescriptor, Edge.Target.Port, CirrovaContainer::EDomain::Rotational1D))
			{
				return FailAt(TEXT("Graph.EdgeInvalid"),
					FString::Printf(TEXT("Edge %lld must bind an existing anchor shaft to an existing module shaft input."), Edge.StableId),
					Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
			}
			if (UsedAnchors.Contains(Edge.Source.NodeId)
				|| BoundInputs.FindOrAdd(Edge.Target.NodeId).Contains(Edge.Target.Port))
			{
				return FailAt(TEXT("Graph.EdgeConflict"),
					FString::Printf(TEXT("Edge %lld reuses an anchor shaft or binds an occupied input."), Edge.StableId),
					Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
			}
			UsedAnchors.Add(Edge.Source.NodeId);
			BoundInputs.FindOrAdd(Edge.Target.NodeId).Add(Edge.Target.Port);
			EdgeIds.Add(Edge.StableId);
		}
		else
		{
			return FailAt(TEXT("Graph.EdgeInvalid"),
				FString::Printf(TEXT("Edge %lld must bind an existing source output or anchor to an existing module input."), Edge.StableId),
				Edge.Target.NodeId, Edge.Target.Port, Edge.StableId);
		}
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
}

bool FCirrovaModuleGraphDocument::ToJson(FString& OutJson, FString& OutError) const
{
	using namespace CirrovaGraphFormat;
	if (!Validate(OutError)) { return false; }

	FString Json;
	const auto Writer = TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&Json);
	Writer->WriteObjectStart();
	Writer->WriteValue(TEXT("schema_version"), SchemaVersion);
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
		Writer->WriteValue(TEXT("type_version"), Module.TypeVersion);
		Writer->WriteValue(TEXT("enabled"), Module.bEnabled);
		WriteTransform(*Writer, Module.LocalTransform);
		Writer->WriteObjectStart(TEXT("parameters"));
		TArray<TPair<FString, float>> Parameters;
		Parameters.Reserve(Module.Parameters.Num());
		for (const auto& Pair : Module.Parameters) { Parameters.Emplace(Pair.Key.ToString(), Pair.Value); }
		Parameters.Sort([](const auto& A, const auto& B) { return A.Key.Compare(B.Key, ESearchCase::CaseSensitive) < 0; });
		for (const auto& Pair : Parameters) { Writer->WriteValue(Pair.Key, static_cast<double>(Pair.Value)); }
		Writer->WriteObjectEnd();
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
	if (Anchors.Num() > 0)
	{
		Writer->WriteArrayStart(TEXT("anchors"));
		for (const int32 I : StableOrder(Anchors))
		{
			Writer->WriteObjectStart();
			Writer->WriteValue(TEXT("stable_id"), LexToString(Anchors[I].StableId));
			Writer->WriteValue(TEXT("anchor"), Anchors[I].Anchor.ToString());
			Writer->WriteObjectEnd();
		}
		Writer->WriteArrayEnd();
	}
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
			static constexpr const TCHAR* Fields[] = {TEXT("schema_version"), TEXT("assembly_id"), TEXT("sources"), TEXT("modules"), TEXT("edges"), TEXT("anchors")};
			if (!Next() || !Object(Fields, [&](int32 Field)
			{
				switch (Field)
				{
				case 0: return Version(CirrovaModuleGraph::SchemaVersion, Doc.SchemaVersion);
				case 1: return Id(Doc.AssemblyId);
				case 2: return Array(Doc.Sources, MaxSources, [&](auto& S) { return Source(S); });
				case 3: return Array(Doc.Modules, MaxModules, [&](auto& M) { return Module(M); });
				case 4: return Array(Doc.Edges, MaxEdges, [&](auto& E) { return Edge(E); });
				default: return Array(Doc.Anchors, CirrovaModuleGraph::MaxAnchors, [&](auto& A) { return Anchor(A); });
				}
			}, 1u << 5)) { return false; }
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

		bool Version(int32 Expected, int32& Out)
		{
			if (Token != EJsonNotation::Number || Reader->GetValueAsNumber() != Expected) { return Bad(TEXT("Unsupported version.")); }
			Out = Expected;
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

		bool Parameters(TMap<FName, float>& Out)
		{
			if (Token != EJsonNotation::ObjectStart) { return Bad(TEXT("Expected parameters object.")); }
			while (Next())
			{
				if (Token == EJsonNotation::ObjectEnd) { return true; }
				const FString& Key = Reader->GetIdentifier();
				if (Out.Num() >= MaxParameters || !IsNameText(Key)) { return Bad(TEXT("Invalid parameter name or count.")); }
				double Value;
				if (!Number(Value)) { return false; }
				if (FMath::Abs(Value) > TNumericLimits<float>::Max()) { return Bad(TEXT("Parameter exceeds float range.")); }
				const FName NameKey(*Key);
				if (Out.Contains(NameKey)) { return Bad(TEXT("Duplicate parameter name.")); }
				Out.Add(NameKey, static_cast<float>(Value));
			}
			return false;
		}

		bool Source(FCirrovaGraphSource& Out)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("stable_id"), TEXT("channel")};
			return Object(Fields, [&](int32 I) { return I == 0 ? Id(Out.StableId) : Name(Out.Channel); });
		}

		bool Module(FCirrovaGraphModule& Out)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("stable_id"), TEXT("type_id"), TEXT("type_version"), TEXT("enabled"), TEXT("local_transform"), TEXT("parameters")};
			return Object(Fields, [&](int32 I)
			{
				switch (I)
				{
				case 0: return Id(Out.StableId);
				case 1: return Name(Out.TypeId);
				case 2: return Version(CirrovaModuleGraph::EffectorTypeVersion, Out.TypeVersion);
				case 3:
					if (Token != EJsonNotation::Boolean) { return Bad(TEXT("Expected boolean enabled flag.")); }
					Out.bEnabled = Reader->GetValueAsBoolean();
					return true;
				case 4: return Transform(Out.LocalTransform);
				default: return Parameters(Out.Parameters);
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

		bool Anchor(FCirrovaGraphAnchor& Out)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("stable_id"), TEXT("anchor")};
			return Object(Fields, [&](int32 I) { return I == 0 ? Id(Out.StableId) : Name(Out.Anchor); });
		}
	};
}

bool FCirrovaModuleGraphDocument::FromJson(const FString& Json, FCirrovaModuleGraphDocument& Out, FString& OutError)
{
	using namespace CirrovaGraphFormat;
	if (Json.IsEmpty() || Json.Len() > MaxJsonChars || FCString::Strlen(*Json) != Json.Len())
	{
		return Fail(OutError, TEXT("Empty, oversized or NUL-containing JSON input."));
	}
	FCirrovaModuleGraphDocument Candidate;
	FGraphReader Parser(Json, OutError);
	if (!Parser.Read(Candidate) || !Candidate.Validate(OutError)) { return false; }
	Out = MoveTemp(Candidate);
	return true;
}
