#include "CirrovaTestScenarios.h"

#include "CirrovaAuthoring.h"
#include "CirrovaInputContract.h"
#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleParameterValue.h"
#include "CirrovaRuntimeStats.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleTopology.h"
#include "Components/PrimitiveComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
#pragma region Common Helpers


	int32 CountDefinitionErrors(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
	{
		int32 Count = 0;
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { ++Count; }
		}
		return Count;
	}

	bool HasDefinitionErrorCode(
		const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics,
		const FName Code
	)
	{
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError() && Diagnostic.Code == Code) { return true; }
		}
		return false;
	}


	FString FirstDefinitionErrorText(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
	{
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (!Diagnostic.IsError()) { continue; }
			return FString::Printf(
				TEXT("%s: %s"),
				*Diagnostic.Code.ToString(),
				*Diagnostic.Message);
		}
		return TEXT("无诊断");
	}

	FString FirstAuthoringErrorText(
		const TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& Diagnostics
	)
	{
		for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Diagnostics)
		{
			if (!Diagnostic.IsError()) { continue; }
			return FString::Printf(
				TEXT("%s: %s"),
				*Diagnostic.Code.ToString(),
				*Diagnostic.Message);
		}
		return TEXT("无诊断");
	}

	int32 CountTopologyErrors(const TArray<FCirrovaTopologyDiagnostic>& Diagnostics)
	{
		int32 Count = 0;
		for (const FCirrovaTopologyDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { ++Count; }
		}
		return Count;
	}

	FCirrovaInputContractEntry MakeContractEntry(
		const FName Name,
		const ECirrovaInputContractValueType Type,
		const float MinValue,
		const float MaxValue,
		const float DefaultScalar
	)
	{
		FCirrovaInputContractEntry Entry;
		Entry.Name = Name;
		Entry.Type = Type;
		Entry.MinValue = MinValue;
		Entry.MaxValue = MaxValue;
		Entry.DefaultScalar = DefaultScalar;
		Entry.DefaultVector = FVector::ZeroVector;
		return Entry;
	}

	FCirrovaTestDefinitionActorSetup MakeActorSetup(UCirrovaVehicleDefinition* Definition)
	{
		FCirrovaTestDefinitionActorSetup Setup;
		Setup.CustomizeComponent = [Definition](UCirrovaVehicleComponent& Vehicle)
		{
			Vehicle.VehicleDefinition = Definition;
			CirrovaTestDefinition::SetDefaultMountBindings(Vehicle);
			Vehicle.bLogTelemetryPeriodically = false;
			Vehicle.bDrawDebug = false;
			Vehicle.bEnableAerodynamics = false;
			Vehicle.bKeepVehicleAwake = true;
			Vehicle.bNeverSleep = true;
			Vehicle.bGameplayEnabled = true;
			Vehicle.bPresentationEnabled = false;
		};
		return Setup;
	}

	ACirrovaTestDefinitionActorA* SpawnDefinitionActor(
		UWorld* World,
		const FTransform& Transform,
		const FCirrovaTestDefinitionActorSetup& Setup
	)
	{
		if (!World) { return nullptr; }
		ACirrovaTestDefinitionActorA* Actor =
			World->SpawnActorDeferred<ACirrovaTestDefinitionActorA>(
				ACirrovaTestDefinitionActorA::StaticClass(),
				Transform,
				nullptr,
				nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn
			);
		if (!Actor) { return nullptr; }
		Actor->Configure(Setup);
		Actor->FinishSpawning(Transform);
		return Actor;
	}

	float HorizontalSpeedMps(const UPrimitiveComponent* Chassis)
	{
		if (!Chassis) { return 0.0f; }
		const FVector Velocity = Chassis->GetPhysicsLinearVelocity();
		if (!FMath::IsFinite(Velocity.X) || !FMath::IsFinite(Velocity.Y)) { return 0.0f; }
		return static_cast<float>(FVector2D(Velocity.X, Velocity.Y).Size() * 0.01);
	}

	float HorizontalDisplacementM(const FVector& From, const FVector& To)
	{
		return static_cast<float>(FVector::Dist2D(From, To) * 0.01);
	}

	FString FindJsonFieldNameCaseInsensitive(
		const TSharedPtr<FJsonObject>& Object,
		const TCHAR* Name
	)
	{
		if (!Object.IsValid()) { return FString(); }
		for (const TPair<FString, TSharedPtr<FJsonValue>>& Pair : Object->Values)
		{
			if (Pair.Key.Equals(Name, ESearchCase::IgnoreCase)) { return Pair.Key; }
		}
		return FString();
	}

	FString SerializeJsonObject(const TSharedPtr<FJsonObject>& Object)
	{
		if (!Object.IsValid()) { return FString(); }
		FString Output;
		const TSharedRef<TJsonWriter<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>> Writer =
			TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&Output);
		if (!FJsonSerializer::Serialize(Object.ToSharedRef(), Writer)) { return FString(); }
		return Output;
	}

	const FCirrovaPortSchema* FindModulePort(
		const FCirrovaResolvedModuleDefinition& Definition,
		const FName Name
	)
	{
		for (const FCirrovaPortSchema& Port : Definition.Ports)
		{
			if (Port.Name == Name) { return &Port; }
		}
		return nullptr;
	}

	const FCirrovaDefinitionParameterSchema* FindModuleParameter(
		const FCirrovaResolvedModuleDefinition& Definition,
		const FName Name
	)
	{
		for (const FCirrovaDefinitionParameterSchema& Parameter : Definition.Parameters)
		{
			if (Parameter.Name == Name) { return &Parameter; }
		}
		return nullptr;
	}

#pragma endregion

#pragma region T159 Snapshot Version and Input Contract Static Validation

	class FT159SnapshotAndStaticValidationScenario final : public FCirrovaTestScenario
	{
	public:
		FT159SnapshotAndStaticValidationScenario()
			: FCirrovaTestScenario(TEXT("T159"), 25.0f)
		{
		}

		~FT159SnapshotAndStaticValidationScenario() override
		{
			DestroyOwnedActor();
		}

	private:
		TStrongObjectPtr<UCirrovaVehicleDefinition> SnapshotDefinition;
		TStrongObjectPtr<UCirrovaVehicleDefinition> ContractDefinition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;

		ACirrovaTestDefinitionActorA* GetActor() const
		{
			return OwnedActor.Get();
		}

		void DestroyOwnedActor()
		{
			if (ACirrovaTestDefinitionActorA* Actor = GetActor())
			{
				if (IsValid(Actor)) { Actor->Destroy(); }
			}
			OwnedActor.Reset();
		}

		void FailAndCleanup(const FString& Reason)
		{
			DestroyOwnedActor();
			if (IsFinished()) { return; }
			Fail(Reason);
		}

		void CompleteAndCleanup(const FString& Summary)
		{
			DestroyOwnedActor();
			if (IsFinished()) { return; }
			Complete(Summary);
		}

		static int32 CountInputContractErrors(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
		{
			int32 Count = 0;
			for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
			{
				if (!Diagnostic.IsError()) { continue; }
				const FString Code = Diagnostic.Code.ToString();
				if (Code.StartsWith(TEXT("Definition.InputContract"))
					|| Code.StartsWith(TEXT("Definition.InputSource")))
				{
					++Count;
				}
			}
			return Count;
		}

		void VerifySnapshotVersion()
		{
			UCirrovaVehicleDefinition* BaseDefinition =
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage());
			if (!BaseDefinition)
			{
				AddCheck(false, TEXT("T159 默认定义资产创建失败"));
				return;
			}
			SnapshotDefinition = TStrongObjectPtr<UCirrovaVehicleDefinition>(BaseDefinition);
			const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
				CirrovaAuthoring::CaptureDefinitionSnapshot(BaseDefinition);
			const uint64 OriginalHash = CirrovaAuthoring::ComputeSnapshotHash(Snapshot);

			FString Json;
			FString SerializeError;
			const bool bSerialized =
				CirrovaAuthoring::SerializeSnapshotToJson(Snapshot, Json, SerializeError);
			AddCheck(
				bSerialized && !Json.IsEmpty(),
				TEXT("T159 快照序列化失败：") + SerializeError);
			if (!bSerialized || Json.IsEmpty()) { return; }

			CirrovaAuthoring::FCirrovaAuthoringSnapshot Reloaded;
			FString LoadError;
			const bool bLoaded =
				CirrovaAuthoring::DeserializeSnapshotFromJson(Json, Reloaded, LoadError);
			AddCheck(bLoaded, TEXT("T159 快照反序列化失败：") + LoadError);
			if (bLoaded)
			{
				const uint64 ReloadedHash = CirrovaAuthoring::ComputeSnapshotHash(Reloaded);
				AddCheck(
					OriginalHash != 0 && ReloadedHash == OriginalHash,
					FString::Printf(
						TEXT("T159 快照 JSON 往返哈希漂移：before=%llu after=%llu"),
						static_cast<unsigned long long>(OriginalHash),
						static_cast<unsigned long long>(ReloadedHash)));
				AddMetric(TEXT("t159_snapshot_hash"), static_cast<double>(ReloadedHash));
			}
			AddMetric(TEXT("t159_snapshot_json_bytes"), Json.Len());

			// 规范 JSON 必须为版本 3。
			{
				const FString CanonicalText = [&Snapshot]()
				{
					FString Text;
					FString CanonicalError;
					if (!CirrovaAuthoring::SerializeSnapshotCanonical(Snapshot, Text, CanonicalError))
					{
						return FString();
					}
					return Text;
				}();
				AddCheck(
					CanonicalText.Contains(TEXT("snapshot_version=3")),
					TEXT("T159 规范快照缺少 snapshot_version=3"));
			}

			TSharedPtr<FJsonObject> JsonObject;
			const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Json);
			const bool bParsed = FJsonSerializer::Deserialize(Reader, JsonObject) && JsonObject.IsValid();
			AddCheck(bParsed, TEXT("T159 快照 JSON 解析失败"));
			if (!bParsed) { return; }

			const FString VersionKey = FindJsonFieldNameCaseInsensitive(JsonObject, TEXT("SnapshotVersion"));
			AddCheck(
				!VersionKey.IsEmpty(),
				TEXT("T159 序列化快照缺少 SnapshotVersion 字段"));
			if (VersionKey.IsEmpty()) { return; }

			for (const int32 BadVersion : { 2, 4 })
			{
				JsonObject->SetNumberField(VersionKey, static_cast<double>(BadVersion));
				const FString BadVersionJson = SerializeJsonObject(JsonObject);
				AddCheck(
					!BadVersionJson.IsEmpty(),
					FString::Printf(TEXT("T159 SnapshotVersion=%d 篡改 JSON 序列化失败"), BadVersion));
				if (!BadVersionJson.IsEmpty())
				{
					CirrovaAuthoring::FCirrovaAuthoringSnapshot BadVersionSnapshot;
					FString BadVersionError;
					const bool bBadVersionLoaded = CirrovaAuthoring::DeserializeSnapshotFromJson(
						BadVersionJson,
						BadVersionSnapshot,
						BadVersionError);
					AddCheck(
						!bBadVersionLoaded && !BadVersionError.IsEmpty(),
						FString::Printf(
							TEXT("T159 SnapshotVersion=%d 未被拒绝（loaded=%d err=%s）"),
							BadVersion,
							bBadVersionLoaded ? 1 : 0,
							*BadVersionError));
				}
			}

			JsonObject->RemoveField(VersionKey);
			const FString MissingVersionJson = SerializeJsonObject(JsonObject);
			AddCheck(!MissingVersionJson.IsEmpty(), TEXT("T159 缺失 SnapshotVersion JSON 序列化失败"));
			if (!MissingVersionJson.IsEmpty())
			{
				CirrovaAuthoring::FCirrovaAuthoringSnapshot MissingVersionSnapshot;
				FString MissingVersionError;
				const bool bMissingVersionLoaded = CirrovaAuthoring::DeserializeSnapshotFromJson(
					MissingVersionJson,
					MissingVersionSnapshot,
					MissingVersionError);
				AddCheck(
					!bMissingVersionLoaded && !MissingVersionError.IsEmpty(),
					FString::Printf(
						TEXT("T159 缺失 SnapshotVersion 未被拒绝（loaded=%d err=%s）"),
						bMissingVersionLoaded ? 1 : 0,
						*MissingVersionError));
			}
		}

		void VerifyInputContractStaticValidation(FCirrovaTestHarness& Harness)
		{
			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				FailAndCleanup(TEXT("T159 缺少测试世界"));
				return;
			}

			UCirrovaVehicleDefinition* Definition =
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage());
			if (!Definition)
			{
				FailAndCleanup(TEXT("T159 输入契约定义资产创建失败"));
				return;
			}
			ContractDefinition = TStrongObjectPtr<UCirrovaVehicleDefinition>(Definition);
			Definition->ModuleGraph = FCirrovaModuleGraphDocument();
			Definition->ModuleGraph.AssemblyId = 15901;
			{
				FCirrovaGraphSource& Source = Definition->ModuleGraph.Sources.AddDefaulted_GetRef();
				Source.StableId = 1;
				Source.Channel = FName(TEXT("T159Bad"));

				FCirrovaGraphModule& Module = Definition->ModuleGraph.Modules.AddDefaulted_GetRef();
				Module.StableId = 159;
				Module.TypeId = FName(TEXT("Thruster"));
				Module.Parameters.Add(
					FName(TEXT("ThrustN")),
					FCirrovaParameterValue::MakeFloat(100.0f));

				FCirrovaGraphEdge& Edge = Definition->ModuleGraph.Edges.AddDefaulted_GetRef();
				Edge.StableId = 15901;
				Edge.Source.NodeId = 1;
				Edge.Source.Port = CirrovaModuleGraph::SourcePort;
				Edge.Target.NodeId = 159;
				Edge.Target.Port = FName(TEXT("Trigger"));
			}
			Definition->InputContract = {
				MakeContractEntry(
					FName(TEXT("Throttle")),
					ECirrovaInputContractValueType::Float,
					0.0f,
					1.0f,
					0.0f),
			};

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 100.0f);
			if (!Harness.SpawnGround(Ground))
			{
				FailAndCleanup(TEXT("T159 地面创建失败"));
				return;
			}
			const FTransform VehicleTransform = Harness.MakeVehicleOnGround(Ground, 0.02f);
			const FCirrovaTestDefinitionActorSetup Setup = MakeActorSetup(nullptr);
			ACirrovaTestDefinitionActorA* Actor =
				SpawnDefinitionActor(World, VehicleTransform, Setup);
			if (!Actor)
			{
				FailAndCleanup(TEXT("T159 定义夹具 Actor 创建失败"));
				return;
			}
			OwnedActor = Actor;
			UCirrovaVehicleComponent* Component = Actor->GetVehicleComponent();
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T159 夹具组件缺失"));
				return;
			}

			// 情形 A：源通道不在输入契约且无控制图输出。
			Definition->ModuleGraph.Sources[0].Channel = FName(TEXT("T159Unbound"));
			Definition->InputContract[0].Type = ECirrovaInputContractValueType::Float;
			const TArray<FCirrovaDefinitionDiagnostic> CaseADiags =
				Component->ValidateVehicleDefinition(Definition);
			AddCheck(
				HasDefinitionErrorCode(CaseADiags, FName(TEXT("Definition.InputSourceUnknown"))),
				TEXT("T159 未绑定输入契约源缺少 Definition.InputSourceUnknown"));
			AddMetric(TEXT("t159_case_a_error_count"), CountDefinitionErrors(CaseADiags));

			// 情形 B：源通道对应契约类型为向量。
			Definition->ModuleGraph.Sources[0].Channel = FName(TEXT("Throttle"));
			Definition->InputContract[0].Type = ECirrovaInputContractValueType::Vector2D;
			const TArray<FCirrovaDefinitionDiagnostic> CaseBDiags =
				Component->ValidateVehicleDefinition(Definition);
			AddCheck(
				HasDefinitionErrorCode(CaseBDiags, FName(TEXT("Definition.InputSourceTypeIncompatible"))),
				TEXT("T159 向量契约源缺少 Definition.InputSourceTypeIncompatible"));
			AddMetric(TEXT("t159_case_b_error_count"), CountDefinitionErrors(CaseBDiags));

			// 情形 C：契约类型为标量，无输入契约错误。
			Definition->InputContract[0].Type = ECirrovaInputContractValueType::Float;
			const TArray<FCirrovaDefinitionDiagnostic> CaseCDiags =
				Component->ValidateVehicleDefinition(Definition);
			const int32 ContractErrors = CountInputContractErrors(CaseCDiags);
			AddCheck(
				ContractErrors == 0,
				FString::Printf(
					TEXT("T159 合法标量契约仍产生 %d 条 InputContract 错误：%s"),
					ContractErrors,
					*FirstDefinitionErrorText(CaseCDiags)));
			AddMetric(TEXT("t159_case_c_input_contract_errors"), ContractErrors);
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			VerifySnapshotVersion();
			VerifyInputContractStaticValidation(Harness);
			CompleteAndCleanup(
				TEXT("T159 快照版本拒绝与输入契约静态校验验证通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T160 Dual Engine Driveshaft Modular Topology

	class FT160DualEngineModularTopologyScenario final : public FCirrovaTestScenario
	{
	public:
		FT160DualEngineModularTopologyScenario()
			: FCirrovaTestScenario(TEXT("T160"), 75.0f)
		{
		}

		~FT160DualEngineModularTopologyScenario() override
		{
			DestroyOwnedActor();
		}

	private:
		enum class EPhase : uint8
		{
			WaitReady,
			Drive,
			WaitAfterRollback,
		};

		TStrongObjectPtr<UCirrovaVehicleDefinition> VehicleDefinition;
		TStrongObjectPtr<UCirrovaVehicleDefinition> BadDefinition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		EPhase Phase = EPhase::WaitReady;
		float PhaseStartElapsed = 0.0f;
		FVector PhaseStartLocation = FVector::ZeroVector;
		float PhaseStartWheelAngles[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
		int64 AppliedRevisionBeforeBad = 0;

		ACirrovaTestDefinitionActorA* GetActor() const
		{
			return OwnedActor.Get();
		}

		UCirrovaVehicleComponent* GetComponent() const
		{
			ACirrovaTestDefinitionActorA* Actor = GetActor();
			return IsValid(Actor) ? Actor->GetVehicleComponent() : nullptr;
		}

		void DestroyOwnedActor()
		{
			if (ACirrovaTestDefinitionActorA* Actor = GetActor())
			{
				if (IsValid(Actor)) { Actor->Destroy(); }
			}
			OwnedActor.Reset();
		}

		void FailAndCleanup(const FString& Reason)
		{
			DestroyOwnedActor();
			if (IsFinished()) { return; }
			Fail(Reason);
		}

		void CompleteAndCleanup(const FString& Summary)
		{
			DestroyOwnedActor();
			if (IsFinished()) { return; }
			Complete(Summary);
		}

		static void AddGraphEdge(
			FCirrovaGraphEdge& Edge,
			const int64 StableId,
			const int64 SourceNodeId,
			const FName SourcePort,
			const int64 TargetNodeId,
			const FName TargetPort
		)
		{
			Edge.StableId = StableId;
			Edge.Source.NodeId = SourceNodeId;
			Edge.Source.Port = SourcePort;
			Edge.Target.NodeId = TargetNodeId;
			Edge.Target.Port = TargetPort;
		}

		void VerifyBuiltInModuleContracts()
		{
			FString ResolveError;
			FCirrovaResolvedModuleDefinition EngineResolved;
			const bool bEngineResolved = FCirrovaModuleCatalog::Get().ResolveByTypeId(
				FName(TEXT("Engine")),
				EngineResolved,
				&ResolveError);
			AddCheck(bEngineResolved, TEXT("T160 内置 Engine 模块解析失败：") + ResolveError);
			if (bEngineResolved)
			{
				const FCirrovaPortSchema* ThrottlePort =
					FindModulePort(EngineResolved, FName(TEXT("Throttle")));
				const FCirrovaPortSchema* ShaftPort =
					FindModulePort(EngineResolved, FName(TEXT("Shaft")));
				AddCheck(
					ThrottlePort
						&& ThrottlePort->Domain == CirrovaContainer::EDomain::SignalScalar
						&& ThrottlePort->Direction == CirrovaContainer::EDirection::Input,
					TEXT("T160 Engine.Throttle 端口契约不匹配"));
				AddCheck(
					ShaftPort
						&& ShaftPort->Domain == CirrovaContainer::EDomain::Rotational1D
						&& ShaftPort->Direction == CirrovaContainer::EDirection::Output,
					TEXT("T160 Engine.Shaft 端口契约不匹配"));
				AddCheck(
					FindModuleParameter(EngineResolved, FName(TEXT("Primary"))) != nullptr
						&& FindModuleParameter(EngineResolved, FName(TEXT("EngineMaxTorque"))) != nullptr
						&& FindModuleParameter(EngineResolved, FName(TEXT("EngineMaxAngularVelocity"))) != nullptr
						&& FindModuleParameter(EngineResolved, FName(TEXT("EngineInertia"))) != nullptr,
					TEXT("T160 Engine 参数契约不完整"));
			}

			FCirrovaResolvedModuleDefinition DriveshaftResolved;
			const bool bDriveshaftResolved = FCirrovaModuleCatalog::Get().ResolveByTypeId(
				FName(TEXT("Driveshaft")),
				DriveshaftResolved,
				&ResolveError);
			AddCheck(
				bDriveshaftResolved,
				TEXT("T160 内置 Driveshaft 模块解析失败：") + ResolveError);
			if (bDriveshaftResolved)
			{
				const FCirrovaPortSchema* InPort =
					FindModulePort(DriveshaftResolved, FName(TEXT("In")));
				const FCirrovaPortSchema* OutPort =
					FindModulePort(DriveshaftResolved, FName(TEXT("Out")));
				AddCheck(
					InPort && InPort->Domain == CirrovaContainer::EDomain::Rotational1D
						&& InPort->Direction == CirrovaContainer::EDirection::Input
						&& InPort->MaxConnections >= 2
						&& OutPort && OutPort->Domain == CirrovaContainer::EDomain::Rotational1D
						&& OutPort->Direction == CirrovaContainer::EDirection::Output,
					TEXT("T160 Driveshaft 端口契约不匹配"));
				AddCheck(
					FindModuleParameter(DriveshaftResolved, FName(TEXT("Inertia"))) != nullptr,
					TEXT("T160 Driveshaft 参数契约不完整"));
			}

			FCirrovaResolvedModuleDefinition AxleResolved;
			const bool bAxleResolved = FCirrovaModuleCatalog::Get().ResolveByTypeId(
				FName(TEXT("Axle")),
				AxleResolved,
				&ResolveError);
			AddCheck(bAxleResolved, TEXT("T160 内置 Axle 模块解析失败：") + ResolveError);
			if (bAxleResolved)
			{
				const FCirrovaPortSchema* InPort = FindModulePort(AxleResolved, FName(TEXT("In")));
				const FCirrovaPortSchema* OutPort = FindModulePort(AxleResolved, FName(TEXT("Out")));
				AddCheck(
					InPort && InPort->Domain == CirrovaContainer::EDomain::Rotational1D
						&& InPort->Direction == CirrovaContainer::EDirection::Input
						&& InPort->MaxConnections >= 2
						&& OutPort && OutPort->Domain == CirrovaContainer::EDomain::Rotational1D
						&& OutPort->Direction == CirrovaContainer::EDirection::Output,
					TEXT("T160 Axle 端口契约不匹配（In 应支持 2 路输入）"));
			}

			FCirrovaResolvedModuleDefinition WheelResolved;
			const bool bWheelResolved = FCirrovaModuleCatalog::Get().ResolveByTypeId(
				FName(TEXT("Wheel")),
				WheelResolved,
				&ResolveError);
			AddCheck(bWheelResolved, TEXT("T160 内置 Wheel 模块解析失败：") + ResolveError);
			if (bWheelResolved)
			{
				const FCirrovaPortSchema* ShaftPort =
					FindModulePort(WheelResolved, FName(TEXT("Shaft")));
				AddCheck(
					ShaftPort
						&& ShaftPort->Domain == CirrovaContainer::EDomain::Rotational1D
						&& ShaftPort->Direction == CirrovaContainer::EDirection::Input,
					TEXT("T160 Wheel.Shaft 端口契约不匹配"));
			}

			FCirrovaResolvedModuleDefinition PtoTapResolved;
			const bool bPtoTapResolved = FCirrovaModuleCatalog::Get().ResolveByTypeId(
				FName(TEXT("PtoTap")),
				PtoTapResolved,
				&ResolveError);
			AddCheck(bPtoTapResolved, TEXT("T160 内置 PtoTap 模块解析失败：") + ResolveError);
			if (bPtoTapResolved)
			{
				const FCirrovaPortSchema* InPort = FindModulePort(PtoTapResolved, FName(TEXT("In")));
				const FCirrovaPortSchema* OutPort = FindModulePort(PtoTapResolved, FName(TEXT("Out")));
				AddCheck(
					InPort && InPort->Domain == CirrovaContainer::EDomain::Rotational1D
						&& InPort->Direction == CirrovaContainer::EDirection::Input
						&& OutPort && OutPort->Domain == CirrovaContainer::EDomain::Rotational1D
						&& OutPort->Direction == CirrovaContainer::EDirection::Output,
					TEXT("T160 PtoTap 端口契约不匹配"));
				AddCheck(
					PtoTapResolved.TopologyBinding.bCreatesTopologyNode
						&& PtoTapResolved.TopologyBinding.NodeKind == FName(TEXT("PtoTap")),
					TEXT("T160 PtoTap 拓扑绑定不匹配"));
			}
		}



		void BuildDefinitions()
		{
			VehicleDefinition = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage()));
			if (!VehicleDefinition.IsValid())
			{
				FailAndCleanup(TEXT("T160 默认定义资产创建失败"));
				return;
			}
			UCirrovaVehicleDefinition* Definition = VehicleDefinition.Get();
			FCirrovaModuleGraphDocument& Graph = Definition->ModuleGraph;
			Graph = FCirrovaModuleGraphDocument();
			Graph.AssemblyId = 16001;

			{
				FCirrovaGraphSource& SourceThrottle = Graph.Sources.AddDefaulted_GetRef();
				SourceThrottle.StableId = 101;
				SourceThrottle.Channel = FName(TEXT("Throttle"));
				FCirrovaGraphSource& SourceBrake = Graph.Sources.AddDefaulted_GetRef();
				SourceBrake.StableId = 102;
				SourceBrake.Channel = FName(TEXT("Brake"));
			}
			{
				FCirrovaGraphModule& Chassis = Graph.Modules.AddDefaulted_GetRef();
				Chassis.StableId = 1;
				Chassis.TypeId = FName(TEXT("Chassis"));
				FCirrovaModuleRoleBinding& ChassisRole = Chassis.RoleBindings.AddDefaulted_GetRef();
				ChassisRole.SlotName = FName(TEXT("Chassis"));
				ChassisRole.RoleName = FName(TEXT("Chassis"));

				FCirrovaGraphModule& EngineA = Graph.Modules.AddDefaulted_GetRef();
				EngineA.StableId = 1001;
				EngineA.TypeId = FName(TEXT("Engine"));
				EngineA.Parameters.Add(
					FName(TEXT("EngineMaxTorque")),
					FCirrovaParameterValue::MakeFloat(350.0f));
				EngineA.Parameters.Add(
					FName(TEXT("EngineMaxAngularVelocity")),
					FCirrovaParameterValue::MakeFloat(600.0f));
				EngineA.Parameters.Add(
					FName(TEXT("EngineInertia")),
					FCirrovaParameterValue::MakeFloat(0.25f));

				FCirrovaGraphModule& EngineB = Graph.Modules.AddDefaulted_GetRef();
				EngineB.StableId = 1002;
				EngineB.TypeId = FName(TEXT("Engine"));
				EngineB.Parameters.Add(
					FName(TEXT("EngineMaxTorque")),
					FCirrovaParameterValue::MakeFloat(300.0f));
				EngineB.Parameters.Add(
					FName(TEXT("EngineMaxAngularVelocity")),
					FCirrovaParameterValue::MakeFloat(600.0f));
				EngineB.Parameters.Add(
					FName(TEXT("EngineInertia")),
					FCirrovaParameterValue::MakeFloat(0.25f));

				FCirrovaGraphModule& Axle = Graph.Modules.AddDefaulted_GetRef();
				Axle.StableId = 2001;
				Axle.TypeId = FName(TEXT("Axle"));
				Axle.Parameters.Add(
					FName(TEXT("Inertia")),
					FCirrovaParameterValue::MakeFloat(0.05f));
				FCirrovaModuleRoleBinding& AxleRole = Axle.RoleBindings.AddDefaulted_GetRef();
				AxleRole.SlotName = FName(TEXT("Shaft"));
				AxleRole.RoleName = FName(TEXT("Axle"));

				const TCHAR* WheelRoles[4] = { TEXT("FrontLeft"), TEXT("FrontRight"), TEXT("RearLeft"), TEXT("RearRight") };
				const FVector WheelLocations[4] = {
					FVector(140.0f, -80.0f, 0.0f),
					FVector(140.0f, 80.0f, 0.0f),
					FVector(-140.0f, -80.0f, 0.0f),
					FVector(-140.0f, 80.0f, 0.0f)
				};
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					FCirrovaGraphModule& Wheel = Graph.Modules.AddDefaulted_GetRef();
					Wheel.StableId = 3001 + WheelIndex;
					Wheel.TypeId = FName(TEXT("Wheel"));
					Wheel.LocalTransform = FTransform(FRotator::ZeroRotator, WheelLocations[WheelIndex]);
					FCirrovaModuleRoleBinding& WheelRole = Wheel.RoleBindings.AddDefaulted_GetRef();
					WheelRole.SlotName = FName(TEXT("Wheel"));
					WheelRole.RoleName = FName(WheelRoles[WheelIndex]);
					if (WheelIndex < 2)
					{
						Wheel.Parameters.Add(
							FName(TEXT("Steerable")),
							FCirrovaParameterValue::MakeBool(true));
					}
				}
			}
			{
				int64 EdgeId = 16001;
				AddGraphEdge(
					Graph.Edges.AddDefaulted_GetRef(),
					EdgeId++, 1, FName(TEXT("Body")), 1001, FName(TEXT("Mount")));
				AddGraphEdge(
					Graph.Edges.AddDefaulted_GetRef(),
					EdgeId++, 1, FName(TEXT("Body")), 1002, FName(TEXT("Mount")));
				AddGraphEdge(
					Graph.Edges.AddDefaulted_GetRef(),
					EdgeId++, 1, FName(TEXT("Body")), 2001, FName(TEXT("Mount")));
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					AddGraphEdge(
						Graph.Edges.AddDefaulted_GetRef(),
						EdgeId++, 1, FName(TEXT("Body")), 3001 + WheelIndex, FName(TEXT("Mount")));
				}
				AddGraphEdge(
					Graph.Edges.AddDefaulted_GetRef(),
					EdgeId++, 1001, FName(TEXT("Shaft")), 2001, FName(TEXT("In")));
				AddGraphEdge(
					Graph.Edges.AddDefaulted_GetRef(),
					EdgeId++, 1002, FName(TEXT("Shaft")), 2001, FName(TEXT("In")));
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					AddGraphEdge(
						Graph.Edges.AddDefaulted_GetRef(),
						EdgeId++, 2001, FName(TEXT("Out")), 3001 + WheelIndex, FName(TEXT("Shaft")));
				}
				AddGraphEdge(
					Graph.Edges.AddDefaulted_GetRef(),
					EdgeId++, 101, CirrovaModuleGraph::SourcePort, 1001, FName(TEXT("Throttle")));
				AddGraphEdge(
					Graph.Edges.AddDefaulted_GetRef(),
					EdgeId++, 101, CirrovaModuleGraph::SourcePort, 1002, FName(TEXT("Throttle")));
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					AddGraphEdge(
						Graph.Edges.AddDefaulted_GetRef(),
						EdgeId++, 102, CirrovaModuleGraph::SourcePort, 3001 + WheelIndex, FName(TEXT("Brake")));
				}
			}
			Definition->InputContract = {
				MakeContractEntry(
					FName(TEXT("Throttle")),
					ECirrovaInputContractValueType::Float,
					0.0f,
					1.0f,
					0.0f),
				MakeContractEntry(
					FName(TEXT("Brake")),
					ECirrovaInputContractValueType::Float,
					0.0f,
					1.0f,
					0.0f),
			};

			const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
				CirrovaAuthoring::CaptureDefinitionSnapshot(Definition);
			const CirrovaAuthoring::FCirrovaDefinitionEditorValidation EditorValidation =
				CirrovaAuthoring::ValidateDefinitionForEditor(Snapshot);
			AddCheck(
				!EditorValidation.HasErrors(),
				TEXT("T160 模块化拓扑定义编辑器校验失败：")
					+ FirstAuthoringErrorText(EditorValidation.Diagnostics));
			AddMetric(
				TEXT("t160_editor_diagnostic_count"),
				EditorValidation.Diagnostics.Num());

			BadDefinition = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				NewObject<UCirrovaVehicleDefinition>(GetTransientPackage()));
			if (!BadDefinition.IsValid())
			{
				FailAndCleanup(TEXT("T160 多主动力源非法测试定义创建失败"));
				return;
			}
			CirrovaAuthoring::ApplySnapshotToDefinition(Snapshot, BadDefinition.Get());
			for (FCirrovaGraphModule& Module : BadDefinition->ModuleGraph.Modules)
			{
				if (Module.TypeId == FName(TEXT("Engine")))
				{
					Module.Parameters.Add(
						FName(TEXT("Primary")),
						FCirrovaParameterValue::MakeBool(true));
				}
			}
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			VerifyBuiltInModuleContracts();
			BuildDefinitions();
			if (IsFinished()) { return; }

			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				FailAndCleanup(TEXT("T160 缺少测试世界"));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			if (!Harness.SpawnGround(Ground))
			{
				FailAndCleanup(TEXT("T160 地面创建失败"));
				return;
			}
			const FCirrovaTestDefinitionActorSetup Setup = MakeActorSetup(VehicleDefinition.Get());
			const FTransform VehicleTransform = Harness.MakeVehicleOnGround(Ground, 0.02f);
			ACirrovaTestDefinitionActorA* Actor =
				SpawnDefinitionActor(World, VehicleTransform, Setup);
			if (!Actor)
			{
				FailAndCleanup(TEXT("T160 定义夹具 Actor 创建失败"));
				return;
			}
			OwnedActor = Actor;
			UCirrovaVehicleComponent* Component = Actor->GetVehicleComponent();
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T160 夹具组件缺失"));
				return;
			}



			{
				const TArray<FCirrovaDefinitionDiagnostic> ValidateDiags =
					Component->ValidateVehicleDefinition(VehicleDefinition.Get());
				AddCheck(
					CountDefinitionErrors(ValidateDiags) == 0,
					TEXT("T160 定义实例校验存在 Error：")
						+ FirstDefinitionErrorText(ValidateDiags));
			}
			{
				TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
				const bool bApplied = Component->TryApplyVehicleDefinition(
					VehicleDefinition.Get(),
					ApplyDiags);
				if (!bApplied || CountDefinitionErrors(ApplyDiags) > 0)
				{
					FailAndCleanup(
						TEXT("T160 定义应用失败：") + FirstDefinitionErrorText(ApplyDiags));
					return;
				}
			}
			Actor->KeepAwake();
			Phase = EPhase::WaitReady;
			PhaseStartElapsed = Elapsed;
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (IsFinished()) { return; }
			ACirrovaTestDefinitionActorA* Actor = GetActor();
			UCirrovaVehicleComponent* Component = GetComponent();
			if (!IsValid(Actor) || !IsValid(Component))
			{
				FailAndCleanup(TEXT("T160 测试夹具 Actor 或组件丢失"));
				return;
			}
			const float PhaseTime = Elapsed - PhaseStartElapsed;

			if (Phase == EPhase::WaitReady)
			{
				Actor->KeepAwake();
				if (Component->GetWheelStableId(0) == -1
					|| Component->GetAppliedModuleRevision() <= 0
					|| Component->GetConfirmedModuleRevision() <= 0
					|| Harness.GetRegisteredVehicleCount() < 1)
				{
					if (PhaseTime > 12.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T160 物理布局或模块修订未就绪（wheel=%d applied=%lld confirmed=%lld registered=%d）"),
							Component->GetWheelStableId(0),
							static_cast<long long>(Component->GetAppliedModuleRevision()),
							static_cast<long long>(Component->GetConfirmedModuleRevision()),
							Harness.GetRegisteredVehicleCount()));
					}
					return;
				}
				AddCheck(
					CountTopologyErrors(Component->GetTopologyDiagnostics()) == 0,
					TEXT("T160 初始拓扑诊断存在 Error"));
				AddCheck(
					CountDefinitionErrors(Component->GetDefinitionDiagnostics()) == 0,
					TEXT("T160 初始定义诊断存在 Error"));
				AddCheck(
					Component->GetActiveWheelConfigs().Num() == 4,
					TEXT("T160 初始派生轮配置数量不是 4"));
				FCirrovaEffectiveRoleBinding EngineA;
				FCirrovaEffectiveRoleBinding EngineB;
				AddCheck(
					Component->TryGetEffectiveRoleBinding(FName(TEXT("Engine.1001")), EngineA)
						&& EngineA.Binding.ProviderKind == ECirrovaRoleProviderKind::Module
						&& EngineA.Binding.StableId == 1001,
					TEXT("T160 双引擎角色 Engine.1001 未派生或提供者错误"));
				AddCheck(
					Component->TryGetEffectiveRoleBinding(FName(TEXT("Engine.1002")), EngineB)
						&& EngineB.Binding.ProviderKind == ECirrovaRoleProviderKind::Module
						&& EngineB.Binding.StableId == 1002,
					TEXT("T160 双引擎角色 Engine.1002 未派生或提供者错误"));
				UPrimitiveComponent* Chassis = Actor->GetChassis();
				if (!Chassis)
				{
					FailAndCleanup(TEXT("T160 底盘组件缺失"));
					return;
				}
				Actor->SetInputs(1.0f, 0.0f, 0.0f, 1);
				PhaseStartLocation = Chassis->GetComponentLocation();
				const TArray<FCirrovaWheelState>& States = Component->GetWheelStates();
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					PhaseStartWheelAngles[WheelIndex] =
						States.IsValidIndex(WheelIndex) ? States[WheelIndex].WheelAngleRad : 0.0f;
				}
				Phase = EPhase::Drive;
				PhaseStartElapsed = Elapsed;
				return;
			}

			if (Phase == EPhase::Drive)
			{
				Actor->KeepAwake();
				Actor->SetInputs(1.0f, 0.0f, 0.0f, 1);
				if (PhaseTime < 1.0f) { return; }
				UPrimitiveComponent* Chassis = Actor->GetChassis();
				if (!Chassis)
				{
					FailAndCleanup(TEXT("T160 行驶阶段底盘组件丢失"));
					return;
				}
				const FVector Velocity = Chassis->GetPhysicsLinearVelocity();
				const FVector Location = Chassis->GetComponentLocation();
				const float SpeedMps = HorizontalSpeedMps(Chassis);
				const float DisplacementM = HorizontalDisplacementM(PhaseStartLocation, Location);
				const float EngineRPM = Component->GetEngineRPM();
				const bool bFinite =
					FMath::IsFinite(Velocity.X)
					&& FMath::IsFinite(Velocity.Y)
					&& FMath::IsFinite(Velocity.Z)
					&& FMath::IsFinite(EngineRPM)
					&& FMath::IsFinite(SpeedMps);
				AddCheck(bFinite, TEXT("T160 行驶速度或转速包含非有限值"));
				AddCheck(
					SpeedMps > 0.05f || DisplacementM > 0.01f,
					FString::Printf(
						TEXT("T160 双引擎未驱动车辆（v=%.3f m/s disp=%.3f m）"),
						SpeedMps,
						DisplacementM));
				AddCheck(
					EngineRPM > 0.0f,
					FString::Printf(TEXT("T160 发动机转速未上升（rpm=%.3f）"), EngineRPM));
				const TArray<FCirrovaWheelState>& States = Component->GetWheelStates();
				int32 TurningWheels = 0;
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					if (!States.IsValidIndex(WheelIndex)) { continue; }
					const float DeltaAngle =
						FMath::Abs(States[WheelIndex].WheelAngleRad - PhaseStartWheelAngles[WheelIndex]);
					if (DeltaAngle > 0.05f || FMath::Abs(States[WheelIndex].Omega) > 0.2f)
					{
						++TurningWheels;
					}
				}
				AddCheck(
					TurningWheels == 4,
					FString::Printf(TEXT("T160 四轮未全部转动：%d/4"), TurningWheels));
				AddCheck(
					CountTopologyErrors(Component->GetTopologyDiagnostics()) == 0,
					TEXT("T160 行驶阶段拓扑诊断存在 Error"));
				AddCheck(
					CountDefinitionErrors(Component->GetDefinitionDiagnostics()) == 0,
					TEXT("T160 行驶阶段定义诊断存在 Error"));
				AddCheck(
					Component->HasActiveVehicleDefinition(),
					TEXT("T160 行驶阶段组件不再处于定义模式"));
				AddCheck(
					Component->GetWheelStableId(0) != -1,
					TEXT("T160 行驶阶段车轮稳定标识丢失"));
				AddMetric(TEXT("t160_speed"), SpeedMps);
				AddMetric(TEXT("t160_displacement"), DisplacementM);
				AddMetric(TEXT("t160_engine_rpm"), EngineRPM);
				AddMetric(TEXT("t160_turning_wheels"), static_cast<double>(TurningWheels));
				const FCirrovaVehicleRuntimeStats Stats = Component->GetRuntimeStats();
				AddMetric(TEXT("t160_runtime_process_plan_avg_ms"), Stats.ProcessPlanEvents.GetAverageMs());
				AddMetric(TEXT("t160_runtime_process_output_avg_ms"), Stats.ProcessOutputEvents.GetAverageMs());
				AddMetric(TEXT("t160_runtime_dispatch_control_avg_ms"), Stats.DispatchControl.GetAverageMs());
				AddMetric(TEXT("t160_harness_average_step_ms"), Harness.GetAverageStepMs());
				AddMetric(TEXT("t160_applied_revision"), static_cast<double>(Component->GetAppliedModuleRevision()));
				AddMetric(TEXT("t160_confirmed_revision"), static_cast<double>(Component->GetConfirmedModuleRevision()));

				if (!BadDefinition.IsValid())
				{
					FailAndCleanup(TEXT("T160 多主动力源非法测试定义缺失"));
					return;
				}
				AppliedRevisionBeforeBad = Component->GetAppliedModuleRevision();
				TArray<FCirrovaDefinitionDiagnostic> BadDiags;
				const bool bBadApplied = Component->TryApplyVehicleDefinition(BadDefinition.Get(), BadDiags);
				AddCheck(!bBadApplied, TEXT("T160 双引擎均声明 Primary=true 的定义不应应用成功"));
				bool bHasPrimaryError = false;
				for (const FCirrovaDefinitionDiagnostic& Diagnostic : BadDiags)
				{
					if (!Diagnostic.IsError()) { continue; }
					if (Diagnostic.Code == FName(TEXT("Definition.RebuildFailed"))
						|| Diagnostic.Actual.Contains(TEXT("Primary"))
						|| Diagnostic.Message.Contains(TEXT("Primary"))
						|| Diagnostic.Actual.Contains(TEXT("动力源"))
						|| Diagnostic.Message.Contains(TEXT("动力源")))
					{
						bHasPrimaryError = true;
						break;
					}
				}
				AddCheck(
					bHasPrimaryError,
					TEXT("T160 多主动力源应用失败诊断缺少主源冲突信息：")
						+ FirstDefinitionErrorText(BadDiags));
				AddCheck(
					Component->HasActiveVehicleDefinition(),
					TEXT("T160 多主动力源应用失败后旧定义未保留"));
				AddCheck(
					Component->GetAppliedModuleRevision() == AppliedRevisionBeforeBad,
					TEXT("T160 多主动力源应用失败后模块修订被破坏"));
				AddCheck(
					Component->GetWheelStableId(0) != -1,
					TEXT("T160 多主动力源应用失败后车轮布局丢失"));
				Phase = EPhase::WaitAfterRollback;
				PhaseStartElapsed = Elapsed;
				return;
			}

			if (Phase == EPhase::WaitAfterRollback)
			{
				Actor->KeepAwake();
				Actor->SetInputs(1.0f, 0.0f, 0.0f, 1);
				if (PhaseTime < 0.25f) { return; }
				AddCheck(
					Component->HasActiveVehicleDefinition(),
					TEXT("T160 回滚等待后定义模式丢失"));
				AddCheck(
					Component->GetAppliedModuleRevision() == AppliedRevisionBeforeBad,
					TEXT("T160 回滚等待后模块修订变化"));
				AddCheck(
					Component->GetWheelStableId(0) != -1,
					TEXT("T160 回滚等待后车轮稳定标识丢失"));
				UPrimitiveComponent* Chassis = Actor->GetChassis();
				if (!Chassis)
				{
					FailAndCleanup(TEXT("T160 回滚后底盘组件缺失"));
					return;
				}
				const FVector Velocity = Chassis->GetPhysicsLinearVelocity();
				const FVector Location = Chassis->GetComponentLocation();
				const float SpeedMps = HorizontalSpeedMps(Chassis);
				AddCheck(
					FMath::IsFinite(Velocity.X)
						&& FMath::IsFinite(Velocity.Y)
						&& FMath::IsFinite(Velocity.Z)
						&& FMath::IsFinite(Location.X)
						&& FMath::IsFinite(Location.Y)
						&& FMath::IsFinite(Location.Z)
						&& FMath::IsFinite(SpeedMps),
					TEXT("T160 回滚后车辆状态包含非有限值"));
				AddMetric(TEXT("t160_speed_after_rollback"), SpeedMps);
				AddMetric(TEXT("t160_total_elapsed"), static_cast<double>(Elapsed));
				CompleteAndCleanup(
					TEXT("T160 双引擎模块化拓扑、共享油门四轮驱动与多主源回滚验证通过"));
			}
		}
	};

#pragma endregion

#pragma region T165 Topology Node to Effector Module Shaft Wiring

	class FT165TopologyToEffectorScenario final : public FCirrovaTestScenario
	{
	public:
		FT165TopologyToEffectorScenario() : FCirrovaTestScenario(TEXT("T165"), 25.0f) {}

		~FT165TopologyToEffectorScenario() override
		{
			DestroyOwnedActor();
		}

	private:
		enum class EPhase : uint8
		{
			WaitReady,
			Drive,
		};

		static constexpr int64 PropellerStableId = 5001;
		static constexpr int64 EngineStableId = 1001;
		static constexpr uint32 EffectorBit =
			1u << static_cast<uint32>(CirrovaContainer::EExecutionClass::Effector);
		static constexpr uint32 DrivetrainBit =
			1u << static_cast<uint32>(CirrovaContainer::EExecutionClass::Drivetrain1D);

		TStrongObjectPtr<UCirrovaVehicleDefinition> VehicleDefinition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		EPhase Phase = EPhase::WaitReady;
		float PhaseStartElapsed = 0.0f;

		ACirrovaTestDefinitionActorA* GetActor() const
		{
			return OwnedActor.Get();
		}

		UCirrovaVehicleComponent* GetComponent() const
		{
			ACirrovaTestDefinitionActorA* Actor = GetActor();
			return IsValid(Actor) ? Actor->GetVehicleComponent() : nullptr;
		}

		void DestroyOwnedActor()
		{
			if (ACirrovaTestDefinitionActorA* Actor = GetActor())
			{
				if (IsValid(Actor)) { Actor->Destroy(); }
			}
			OwnedActor.Reset();
		}

		void FailAndCleanup(const FString& Reason)
		{
			DestroyOwnedActor();
			if (IsFinished()) { return; }
			Fail(Reason);
		}

		void CompleteAndCleanup(const FString& Summary)
		{
			DestroyOwnedActor();
			if (IsFinished()) { return; }
			Complete(Summary);
		}

		static void AddGraphEdge(
			FCirrovaGraphEdge& Edge,
			const int64 StableId,
			const int64 SourceNodeId,
			const FName SourcePort,
			const int64 TargetNodeId,
			const FName TargetPort
		)
		{
			Edge.StableId = StableId;
			Edge.Source.NodeId = SourceNodeId;
			Edge.Source.Port = SourcePort;
			Edge.Target.NodeId = TargetNodeId;
			Edge.Target.Port = TargetPort;
		}

		void BuildDefinition()
		{
			VehicleDefinition = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage()));
			if (!VehicleDefinition.IsValid())
			{
				FailAndCleanup(TEXT("T165 默认定义资产创建失败"));
				return;
			}
			UCirrovaVehicleDefinition* Definition = VehicleDefinition.Get();
			FCirrovaModuleGraphDocument& Graph = Definition->ModuleGraph;
			Graph = FCirrovaModuleGraphDocument();
			Graph.AssemblyId = 16501;

			{
				FCirrovaGraphSource& Throttle = Graph.Sources.AddDefaulted_GetRef();
				Throttle.StableId = 101;
				Throttle.Channel = FName(TEXT("Throttle"));
				FCirrovaGraphSource& Brake = Graph.Sources.AddDefaulted_GetRef();
				Brake.StableId = 102;
				Brake.Channel = FName(TEXT("Brake"));
			}
			{
				FCirrovaGraphModule& Chassis = Graph.Modules.AddDefaulted_GetRef();
				Chassis.StableId = 1;
				Chassis.TypeId = FName(TEXT("Chassis"));
				FCirrovaModuleRoleBinding& ChassisRole = Chassis.RoleBindings.AddDefaulted_GetRef();
				ChassisRole.SlotName = FName(TEXT("Chassis"));
				ChassisRole.RoleName = FName(TEXT("Chassis"));

				FCirrovaGraphModule& Engine = Graph.Modules.AddDefaulted_GetRef();
				Engine.StableId = EngineStableId;
				Engine.TypeId = FName(TEXT("Engine"));
				Engine.Parameters.Add(FName(TEXT("EngineMaxTorque")), FCirrovaParameterValue::MakeFloat(300.0f));
				Engine.Parameters.Add(FName(TEXT("EngineMaxAngularVelocity")), FCirrovaParameterValue::MakeFloat(300.0f));
				Engine.Parameters.Add(FName(TEXT("EngineInertia")), FCirrovaParameterValue::MakeFloat(0.25f));

				FCirrovaGraphModule& Axle = Graph.Modules.AddDefaulted_GetRef();
				Axle.StableId = 2001;
				Axle.TypeId = FName(TEXT("Axle"));
				Axle.Parameters.Add(FName(TEXT("Inertia")), FCirrovaParameterValue::MakeFloat(0.05f));
				FCirrovaModuleRoleBinding& AxleRole = Axle.RoleBindings.AddDefaulted_GetRef();
				AxleRole.SlotName = FName(TEXT("Shaft"));
				AxleRole.RoleName = FName(TEXT("Axle"));

				const TCHAR* WheelRoles[4] = { TEXT("FrontLeft"), TEXT("FrontRight"), TEXT("RearLeft"), TEXT("RearRight") };
				const FVector WheelLocations[4] = {
					FVector(140.0f, -80.0f, 0.0f),
					FVector(140.0f, 80.0f, 0.0f),
					FVector(-140.0f, -80.0f, 0.0f),
					FVector(-140.0f, 80.0f, 0.0f)
				};
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					FCirrovaGraphModule& Wheel = Graph.Modules.AddDefaulted_GetRef();
					Wheel.StableId = 3001 + WheelIndex;
					Wheel.TypeId = FName(TEXT("Wheel"));
					Wheel.LocalTransform = FTransform(FRotator::ZeroRotator, WheelLocations[WheelIndex]);
					FCirrovaModuleRoleBinding& WheelRole = Wheel.RoleBindings.AddDefaulted_GetRef();
					WheelRole.SlotName = FName(TEXT("Wheel"));
					WheelRole.RoleName = FName(WheelRoles[WheelIndex]);
					if (WheelIndex < 2)
					{
						Wheel.Parameters.Add(FName(TEXT("Steerable")), FCirrovaParameterValue::MakeBool(true));
					}
				}

				FCirrovaGraphModule& Propeller = Graph.Modules.AddDefaulted_GetRef();
				Propeller.StableId = PropellerStableId;
				Propeller.TypeId = FName(TEXT("Propeller"));
				Propeller.LocalTransform = FTransform::Identity;
				Propeller.Parameters.Add(FName(TEXT("MaxThrustN")), FCirrovaParameterValue::MakeFloat(200.0f));
				Propeller.Parameters.Add(FName(TEXT("ReferenceOmegaRadPerSec")), FCirrovaParameterValue::MakeFloat(100.0f));
				Propeller.Parameters.Add(FName(TEXT("LoadTorqueCoefficient")), FCirrovaParameterValue::MakeFloat(0.01f));
				Propeller.Parameters.Add(FName(TEXT("ThrustN")), FCirrovaParameterValue::MakeFloat(0.0f));
			}
			{
				int64 EdgeId = 16501;
				AddGraphEdge(Graph.Edges.AddDefaulted_GetRef(), EdgeId++, 1, FName(TEXT("Body")), EngineStableId, FName(TEXT("Mount")));
				AddGraphEdge(Graph.Edges.AddDefaulted_GetRef(), EdgeId++, 1, FName(TEXT("Body")), 2001, FName(TEXT("Mount")));
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					AddGraphEdge(Graph.Edges.AddDefaulted_GetRef(), EdgeId++, 1, FName(TEXT("Body")), 3001 + WheelIndex, FName(TEXT("Mount")));
				}
				AddGraphEdge(Graph.Edges.AddDefaulted_GetRef(), EdgeId++, EngineStableId, FName(TEXT("Shaft")), 2001, FName(TEXT("In")));
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					AddGraphEdge(Graph.Edges.AddDefaulted_GetRef(), EdgeId++, 2001, FName(TEXT("Out")), 3001 + WheelIndex, FName(TEXT("Shaft")));
				}
				AddGraphEdge(Graph.Edges.AddDefaulted_GetRef(), EdgeId++, 101, CirrovaModuleGraph::SourcePort, EngineStableId, FName(TEXT("Throttle")));
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					AddGraphEdge(Graph.Edges.AddDefaulted_GetRef(), EdgeId++, 102, CirrovaModuleGraph::SourcePort, 3001 + WheelIndex, FName(TEXT("Brake")));
				}
				AddGraphEdge(Graph.Edges.AddDefaulted_GetRef(), EdgeId++, EngineStableId, FName(TEXT("Shaft")), PropellerStableId, FName(TEXT("Shaft")));
			}
			Definition->InputContract = {
				MakeContractEntry(FName(TEXT("Throttle")), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f),
				MakeContractEntry(FName(TEXT("Brake")), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f),
			};

			const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
				CirrovaAuthoring::CaptureDefinitionSnapshot(Definition);
			const CirrovaAuthoring::FCirrovaDefinitionEditorValidation EditorValidation =
				CirrovaAuthoring::ValidateDefinitionForEditor(Snapshot);
			AddCheck(
				!EditorValidation.HasErrors(),
				TEXT("T165 模块化拓扑定义编辑器校验失败：")
					+ FirstAuthoringErrorText(EditorValidation.Diagnostics));
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			BuildDefinition();
			if (IsFinished()) { return; }

			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				FailAndCleanup(TEXT("T165 缺少测试世界"));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			if (!Harness.SpawnGround(Ground))
			{
				FailAndCleanup(TEXT("T165 地面创建失败"));
				return;
			}
			const FCirrovaTestDefinitionActorSetup Setup = MakeActorSetup(VehicleDefinition.Get());
			const FTransform VehicleTransform = Harness.MakeVehicleOnGround(Ground, 0.02f);
			ACirrovaTestDefinitionActorA* Actor = SpawnDefinitionActor(World, VehicleTransform, Setup);
			if (!Actor)
			{
				FailAndCleanup(TEXT("T165 定义夹具 Actor 创建失败"));
				return;
			}
			OwnedActor = Actor;
			UCirrovaVehicleComponent* Component = Actor->GetVehicleComponent();
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T165 夹具组件缺失"));
				return;
			}
			TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
			if (!Component->TryApplyVehicleDefinition(VehicleDefinition.Get(), ApplyDiags)
				|| CountDefinitionErrors(ApplyDiags) > 0)
			{
				FailAndCleanup(TEXT("T165 定义应用失败：") + FirstDefinitionErrorText(ApplyDiags));
				return;
			}
			Actor->KeepAwake();
			Phase = EPhase::WaitReady;
			PhaseStartElapsed = Elapsed;
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (IsFinished()) { return; }
			ACirrovaTestDefinitionActorA* Actor = GetActor();
			UCirrovaVehicleComponent* Component = GetComponent();
			if (!IsValid(Actor) || !IsValid(Component))
			{
				FailAndCleanup(TEXT("T165 测试夹具 Actor 或组件丢失"));
				return;
			}
			const float PhaseTime = Elapsed - PhaseStartElapsed;

			if (Phase == EPhase::WaitReady)
			{
				Actor->KeepAwake();
				if (Component->GetWheelStableId(0) == -1
					|| Component->GetAppliedModuleRevision() <= 0
					|| Component->GetConfirmedModuleRevision() <= 0
					|| Harness.GetRegisteredVehicleCount() < 1)
				{
					if (PhaseTime > 12.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T165 物理布局或模块修订未就绪（wheel=%d applied=%lld confirmed=%lld registered=%d）"),
							Component->GetWheelStableId(0),
							static_cast<long long>(Component->GetAppliedModuleRevision()),
							static_cast<long long>(Component->GetConfirmedModuleRevision()),
							Harness.GetRegisteredVehicleCount()));
					}
					return;
				}
				AddCheck(
					CountTopologyErrors(Component->GetTopologyDiagnostics()) == 0,
					TEXT("T165 初始拓扑诊断存在 Error"));
				AddCheck(
					CountDefinitionErrors(Component->GetDefinitionDiagnostics()) == 0,
					TEXT("T165 初始定义诊断存在 Error"));
				uint32 ModeId = 0;
				uint32 ClassMask = 0;
				const bool bModeFound = Component->GetModuleExecutionMode(
					PropellerStableId, ModeId, ClassMask);
				AddCheck(
					bModeFound && ModeId == 1 && ClassMask == (DrivetrainBit | EffectorBit),
					FString::Printf(
						TEXT("T165 螺旋桨未解析为轴驱动模式：found=%d mode=%u mask=%u"),
						bModeFound ? 1 : 0,
						ModeId,
						ClassMask));
				AddMetric(TEXT("t165_propeller_mode"), static_cast<double>(ModeId));
				AddMetric(TEXT("t165_propeller_class_mask"), static_cast<double>(ClassMask));
				Actor->SetInputs(1.0f, 0.0f, 0.0f, 1);
				Phase = EPhase::Drive;
				PhaseStartElapsed = Elapsed;
				return;
			}

			if (Phase == EPhase::Drive)
			{
				Actor->KeepAwake();
				Actor->SetInputs(1.0f, 0.0f, 0.0f, 1);
				if (PhaseTime < 1.0f) { return; }
				FCirrovaModuleOutputValue Omega;
				FCirrovaModuleOutputValue Angle;
				FCirrovaModuleOutputValue Thrust;
				const bool bOmegaOk = Component->TryGetModuleOutputValue(
					PropellerStableId, FName(TEXT("ShaftOmegaRadPerSec")), Omega);
				const bool bAngleOk = Component->TryGetModuleOutputValue(
					PropellerStableId, FName(TEXT("CumulativeAngleRad")), Angle);
				const bool bThrustOk = Component->TryGetModuleOutputValue(
					PropellerStableId, FName(TEXT("ThrustN")), Thrust);
				AddCheck(
					bOmegaOk && Omega.bValid && FMath::IsFinite(Omega.Value) && FMath::Abs(Omega.Value) > 1.0f,
					FString::Printf(
						TEXT("T165 拓扑轴驱动螺旋桨角速度无效：ok=%d valid=%d omega=%.3f"),
						bOmegaOk ? 1 : 0,
						Omega.bValid ? 1 : 0,
						Omega.Value));
				AddCheck(
					bAngleOk && Angle.bValid && FMath::IsFinite(Angle.Value) && FMath::Abs(Angle.Value) > 0.1f,
					FString::Printf(
						TEXT("T165 拓扑轴驱动螺旋桨累计角度未增长：ok=%d valid=%d angle=%.3f"),
						bAngleOk ? 1 : 0,
						Angle.bValid ? 1 : 0,
						Angle.Value));
				AddCheck(
					bThrustOk && Thrust.bValid && FMath::IsFinite(Thrust.Value) && Thrust.Value > 0.0f,
					FString::Printf(
						TEXT("T165 拓扑轴驱动螺旋桨推力未产生：ok=%d valid=%d thrust=%.3f"),
						bThrustOk ? 1 : 0,
						Thrust.bValid ? 1 : 0,
						Thrust.Value));
				AddMetric(TEXT("t165_propeller_omega"), Omega.Value);
				AddMetric(TEXT("t165_propeller_angle"), Angle.Value);
				AddMetric(TEXT("t165_propeller_thrust"), Thrust.Value);
				AddCheck(
					CountTopologyErrors(Component->GetTopologyDiagnostics()) == 0,
					TEXT("T165 驱动阶段拓扑诊断存在 Error"));
				CompleteAndCleanup(TEXT("T165 拓扑节点到效应器模块轴连接验证通过"));
			}
		}
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreatePhase4Scenario(const FString& Name)
{
	if (Name == TEXT("T159")) { return MakeUnique<FT159SnapshotAndStaticValidationScenario>(); }
	if (Name == TEXT("T160")) { return MakeUnique<FT160DualEngineModularTopologyScenario>(); }
	if (Name == TEXT("T165")) { return MakeUnique<FT165TopologyToEffectorScenario>(); }
	return nullptr;
}
