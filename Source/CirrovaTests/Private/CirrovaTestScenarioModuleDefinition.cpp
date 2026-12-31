#include "CirrovaTestScenarios.h"

#include "CirrovaAuthoring.h"
#include "CirrovaGameplayBehavior.h"
#include "CirrovaInputContract.h"
#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleParameterValue.h"
#include "CirrovaModuleRegistry.h"
#include "CirrovaObservation.h"
#include "CirrovaPresentationBinding.h"
#include "CirrovaRoleContract.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaTestModuleBehaviorFixtures.h"
#include "CirrovaTestPresentationTargets.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "Components/SceneComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
#pragma region Common Helpers

	const FName ModuleT154Pure(TEXT("T154Pure"));
	const FName ModuleT154Bad(TEXT("T154Bad"));
	const FName ModuleT158Def(TEXT("T158Def"));
	const FName BehaviorT154Marker(TEXT("Marker"));
	const FName BehaviorT155Default(TEXT("T155Default"));
	const FName RoleT157Module(TEXT("T157ModuleRole"));

	/** 场景内瞬态模块定义注册守卫：持有强引用，析构/显式清理时注销目录条目。 */
	struct FRegisteredModuleDefinitions
	{
		TArray<TStrongObjectPtr<UCirrovaModuleDefinition>> Definitions;

		void Register(UCirrovaModuleDefinition* Definition)
		{
			if (!Definition) { return; }
			Definitions.Emplace(Definition);
			FCirrovaModuleCatalog::Get().RegisterDefinition(Definition);
		}

		void Unregister(UCirrovaModuleDefinition* Definition)
		{
			if (!Definition) { return; }
			FCirrovaModuleCatalog::Get().UnregisterDefinition(Definition);
			Definitions.RemoveAll(
				[Definition](const TStrongObjectPtr<UCirrovaModuleDefinition>& Entry)
				{
					return Entry.Get() == Definition;
				}
			);
		}

		void UnregisterAll()
		{
			for (const TStrongObjectPtr<UCirrovaModuleDefinition>& Entry : Definitions)
			{
				if (Entry.Get() != nullptr)
				{
					FCirrovaModuleCatalog::Get().UnregisterDefinition(Entry.Get());
				}
			}
			Definitions.Reset();
		}

		~FRegisteredModuleDefinitions()
		{
			UnregisterAll();
		}
	};

	int32 CountDefinitionErrors(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
	{
		int32 Count = 0;
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { ++Count; }
		}
		return Count;
	}

	bool HasAuthoringDiagnosticCode(
		const TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& Diagnostics,
		const FName Code
	)
	{
		for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Code == Code) { return true; }
		}
		return false;
	}

	int32 CountPresentationErrors(const TArray<FCirrovaPresentationDiagnostic>& Diagnostics)
	{
		int32 Count = 0;
		for (const FCirrovaPresentationDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { ++Count; }
		}
		return Count;
	}

	bool HasPresentationError(
		const TArray<FCirrovaPresentationDiagnostic>& Diagnostics,
		const FName Code
	)
	{
		for (const FCirrovaPresentationDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError() && Diagnostic.Code == Code) { return true; }
		}
		return false;
	}

	float QuatAngleDegrees(const FQuat& Left, const FQuat& Right)
	{
		const FQuat NormalizedLeft = Left.GetNormalized();
		const FQuat NormalizedRight = Right.GetNormalized();
		const double Dot = static_cast<double>(NormalizedLeft.X) * static_cast<double>(NormalizedRight.X)
			+ static_cast<double>(NormalizedLeft.Y) * static_cast<double>(NormalizedRight.Y)
			+ static_cast<double>(NormalizedLeft.Z) * static_cast<double>(NormalizedRight.Z)
			+ static_cast<double>(NormalizedLeft.W) * static_cast<double>(NormalizedRight.W);
		const float ClampedDot = FMath::Clamp(FMath::Abs(static_cast<float>(Dot)), 0.0f, 1.0f);
		return FMath::RadiansToDegrees(2.0f * FMath::Acos(ClampedDot));
	}

	FCirrovaDefinitionParameterSchema MakeFloatParameterSchema(
		const FName Name,
		const float DefaultValue,
		const float MinValue,
		const float MaxValue
	)
	{
		FCirrovaDefinitionParameterSchema Schema;
		Schema.Name = Name;
		Schema.Type = ECirrovaParameterValueType::Float;
		Schema.DefaultValue = FCirrovaParameterValue::MakeFloat(DefaultValue);
		Schema.MinValue = FCirrovaParameterValue::MakeFloat(MinValue);
		Schema.MaxValue = FCirrovaParameterValue::MakeFloat(MaxValue);
		return Schema;
	}

	FCirrovaInputContractEntry MakeInputContractEntry(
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

	/** 复制原生描述符构造定义覆盖，保持端口/模式/输出/参数与原生执行器完全兼容。 */
	UCirrovaModuleDefinition* MakeNativeCompatibleDefinition(
		const FName TypeId,
		const FString& DisplayName
	)
	{
		FCirrovaModuleTypeDescriptor Native;
		if (!FCirrovaModuleRegistry::Get().GetNativeDescriptor(TypeId, Native))
		{
			return nullptr;
		}
		UCirrovaModuleDefinition* Definition = NewObject<UCirrovaModuleDefinition>(GetTransientPackage());
		if (!Definition) { return nullptr; }
		Definition->TypeId = TypeId;
		Definition->DisplayName = FText::FromString(DisplayName);
		Definition->Category = ECirrovaModuleCategory::Other;
		Definition->ExecutorId = TypeId;
		Definition->GraphTypeId = Native.GraphTypeId;
		Definition->ExecutionClass = static_cast<ECirrovaModuleExecutionClass>(
			static_cast<uint8>(Native.ExecutionClass));

		Definition->Ports.Reserve(Native.Ports.Num());
		for (const FCirrovaPortSchema& Port : Native.Ports)
		{
			FCirrovaModulePortDefinition Converted;
			Converted.Name = Port.Name;
			Converted.Domain = static_cast<ECirrovaModulePortDomain>(static_cast<uint8>(Port.Domain));
			Converted.Direction = static_cast<ECirrovaModulePortDirection>(static_cast<uint8>(Port.Direction));
			Converted.MaxConnections = Port.MaxConnections;
			Definition->Ports.Add(MoveTemp(Converted));
		}

		Definition->Modes.Reserve(Native.Modes.Num());
		for (const FCirrovaModeSchema& Mode : Native.Modes)
		{
			FCirrovaModuleModeDefinition Converted;
			Converted.ModeId = Mode.ModeId;
			Converted.Priority = Mode.Priority;
			Converted.ClassMask = Mode.ClassMask;
			Converted.RequiredCapabilities = Mode.RequiredCapabilities;
			Converted.RequiredPorts = Mode.RequiredPorts;
			Converted.ForbiddenPorts = Mode.ForbiddenPorts;
			Definition->Modes.Add(MoveTemp(Converted));
		}

		Definition->Outputs.Reserve(Native.Outputs.Num());
		for (const FCirrovaModuleOutputSchema& Output : Native.Outputs)
		{
			FCirrovaModuleOutputDeclaration Converted;
			Converted.Key = Output.Key;
			Converted.Phase = static_cast<ECirrovaModuleSamplePhase>(
				static_cast<uint8>(Output.Phase));
			Converted.Unit = static_cast<ECirrovaModuleOutputUnit>(
				static_cast<uint8>(Output.Unit));
			Converted.bContinuous = Output.bContinuous;
			Converted.bRequiresConnection = Output.bRequiresConnection;
			Converted.Semantics = Output.Semantics;
			Definition->Outputs.Add(MoveTemp(Converted));
		}

		Definition->Parameters.Reserve(Native.Parameters.Num());
		for (const FCirrovaParameterSchema& Parameter : Native.Parameters)
		{
			FCirrovaDefinitionParameterSchema Converted;
			Converted.Name = Parameter.Name;
			Converted.Type = ECirrovaParameterValueType::Float;
			Converted.DefaultValue = FCirrovaParameterValue::MakeFloat(Parameter.DefaultValue);
			Converted.MinValue = FCirrovaParameterValue::MakeFloat(Parameter.MinValue);
			Converted.MaxValue = FCirrovaParameterValue::MakeFloat(Parameter.MaxValue);
			Converted.bExclusiveMin = Parameter.bExclusiveMin;
			Converted.bExclusiveMax = Parameter.bExclusiveMax;
			Converted.bReadOnly = false;
			Converted.Unit = Parameter.Unit;
			Converted.Description = FText::FromString(Parameter.Description);
			Definition->Parameters.Add(MoveTemp(Converted));
		}
		return Definition;
	}

	FCirrovaTestDefinitionActorSetup MakeDefinitionActorSetup(
		UCirrovaVehicleDefinition* Definition,
		const bool bPresentationEnabled
	)
	{
		FCirrovaTestDefinitionActorSetup Setup;
		Setup.CustomizeComponent = [Definition, bPresentationEnabled](UCirrovaVehicleComponent& Vehicle)
		{
			Vehicle.VehicleDefinition = Definition;
			CirrovaTestDefinition::SetDefaultMountBindings(Vehicle);
			Vehicle.bLogTelemetryPeriodically = false;
			Vehicle.bDrawDebug = false;
			Vehicle.bEnableAerodynamics = false;
			Vehicle.bKeepVehicleAwake = true;
			Vehicle.bNeverSleep = true;
			Vehicle.bGameplayEnabled = true;
			Vehicle.bPresentationEnabled = bPresentationEnabled;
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

#pragma endregion

#pragma region T154 Module Definition Asset, Catalog and Typed Parameters

	class FT154ModuleDefinitionScenario final : public FCirrovaTestScenario
	{
	public:
		FT154ModuleDefinitionScenario() : FCirrovaTestScenario(TEXT("T154"), 35.0f) {}

		~FT154ModuleDefinitionScenario() override
		{
			DestroyOwnedActor();
		}

	private:
		FRegisteredModuleDefinitions RegisteredDefinitions;
		TStrongObjectPtr<UCirrovaVehicleDefinition> VehicleDefinition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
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
			RegisteredDefinitions.UnregisterAll();
			if (IsFinished()) { return; }
			Fail(Reason);
		}

		void CompleteAndCleanup(const FString& Summary)
		{
			DestroyOwnedActor();
			RegisteredDefinitions.UnregisterAll();
			if (IsFinished()) { return; }
			Complete(Summary);
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			FCirrovaModuleCatalog& Catalog = FCirrovaModuleCatalog::Get();

			// 1) 内置目录解析与默认显示名。
			{
				FCirrovaResolvedModuleDefinition Resolved;
				FString ResolveError;
				const bool bResolved = Catalog.ResolveByTypeId(
					FName(TEXT("Propeller")), Resolved, &ResolveError);
				AddCheck(bResolved, TEXT("T154 内置 Propeller 目录解析失败：") + ResolveError);
				if (bResolved)
				{
					AddCheck(Resolved.bHasPhysicsExecutor, TEXT("T154 Propeller 应具备物理执行器"));
					AddCheck(Resolved.bIsBuiltIn, TEXT("T154 Propeller 应标记为内置定义"));
					AddCheck(
						Resolved.ExecutorId == FName(TEXT("Propeller")),
						TEXT("T154 Propeller 执行器标识错误")
					);
					AddCheck(!Resolved.DisplayName.IsEmpty(), TEXT("T154 Propeller 显示名为空"));
					AddCheck(
						Resolved.DisplayName.ToString() == TEXT("螺旋桨"),
						TEXT("T154 Propeller 默认显示名不是“螺旋桨”")
					);
				}
				TArray<FCirrovaResolvedModuleDefinition> Library;
				Catalog.GetEffectiveLibrary(Library);
				bool bHasPropeller = false;
				bool bHasFirework = false;
				for (const FCirrovaResolvedModuleDefinition& Entry : Library)
				{
					if (Entry.TypeId == FName(TEXT("Propeller"))) { bHasPropeller = true; }
					if (Entry.TypeId == FName(TEXT("Firework"))) { bHasFirework = true; }
				}
				AddCheck(bHasPropeller && bHasFirework, TEXT("T154 有效模块库缺少内置 Propeller/Firework"));
				AddMetric(TEXT("t154_library_count"), Library.Num());
			}

			// 2) 纯 GT 模块定义解析与类型化参数。
			UCirrovaModuleDefinition* Pure = NewObject<UCirrovaModuleDefinition>(GetTransientPackage());
			if (!Pure)
			{
				FailAndCleanup(TEXT("T154 纯 GT 模块定义对象创建失败"));
				return;
			}
			Pure->TypeId = ModuleT154Pure;
			Pure->DisplayName = FText::FromString(TEXT("测试纯模块"));
			Pure->Category = ECirrovaModuleCategory::GameplayDevice;
			Pure->ExecutorId = NAME_None;
			Pure->GraphTypeId = 990154;

			Pure->Parameters.Add(MakeFloatParameterSchema(FName(TEXT("Gain")), 2.5f, 0.0f, 10.0f));
			{
				FCirrovaDefinitionParameterSchema Mode;
				Mode.Name = FName(TEXT("Mode"));
				Mode.Type = ECirrovaParameterValueType::Enum;
				Mode.DefaultValue = FCirrovaParameterValue::MakeEnum(FName(TEXT("B")));
				Mode.EnumOptions = { FName(TEXT("A")), FName(TEXT("B")) };
				Pure->Parameters.Add(MoveTemp(Mode));

				FCirrovaDefinitionParameterSchema ScaleVec;
				ScaleVec.Name = FName(TEXT("ScaleVec"));
				ScaleVec.Type = ECirrovaParameterValueType::Vector;
				ScaleVec.DefaultValue = FCirrovaParameterValue::MakeVector(FVector(1.0, 2.0, 3.0));
				Pure->Parameters.Add(MoveTemp(ScaleVec));

				FCirrovaDefinitionParameterSchema Flag;
				Flag.Name = FName(TEXT("Flag"));
				Flag.Type = ECirrovaParameterValueType::Bool;
				Flag.DefaultValue = FCirrovaParameterValue::MakeBool(true);
				Flag.MinValue = FCirrovaParameterValue::MakeBool(false);
				Flag.MaxValue = FCirrovaParameterValue::MakeBool(true);
				Pure->Parameters.Add(MoveTemp(Flag));

				FCirrovaDefinitionParameterSchema Level;
				Level.Name = FName(TEXT("Level"));
				Level.Type = ECirrovaParameterValueType::Int32;
				Level.DefaultValue = FCirrovaParameterValue::MakeInt(3);
				Level.MinValue = FCirrovaParameterValue::MakeInt(0);
				Level.MaxValue = FCirrovaParameterValue::MakeInt(5);
				Pure->Parameters.Add(MoveTemp(Level));
			}
			{
				FCirrovaModuleBehaviorDefault& Marker = Pure->DefaultBehaviors.AddDefaulted_GetRef();
				Marker.BehaviorId = BehaviorT154Marker;
				Marker.BehaviorClass = TSoftClassPtr<UCirrovaGameplayBehavior>(
					UT154MarkerBehavior::StaticClass());
				Marker.Order = 0;
				Marker.bEnabledByDefault = true;
				Marker.bRequiresPhysicsModule = false;
			}
			RegisteredDefinitions.Register(Pure);

			{
				FCirrovaResolvedModuleDefinition Resolved;
				FString ResolveError;
				const bool bResolved = Catalog.ResolveByTypeId(ModuleT154Pure, Resolved, &ResolveError);
				AddCheck(bResolved, TEXT("T154 注册后目录解析失败：") + ResolveError);
				if (bResolved)
				{
					AddCheck(!Resolved.bHasPhysicsExecutor, TEXT("T154 纯模块不应具备物理执行器"));
					AddCheck(!Resolved.bIsBuiltIn, TEXT("T154 瞬态定义不应标记为内置"));
					AddCheck(Resolved.ExecutorId.IsNone(), TEXT("T154 纯模块执行器标识应为空"));
					AddCheck(Resolved.Parameters.Num() == 5, FString::Printf(
						TEXT("T154 纯模块解析参数数 %d != 5"), Resolved.Parameters.Num()));
					AddCheck(Resolved.Behaviors.Num() == 1, FString::Printf(
						TEXT("T154 纯模块解析默认行为数 %d != 1"), Resolved.Behaviors.Num()));
					AddCheck(
						Resolved.DisplayName.ToString() == TEXT("测试纯模块"),
						TEXT("T154 纯模块解析显示名不一致")
					);
				}
			}

			// 3) GT-only 定义带端口应解析失败且不进入有效库。
			{
				UCirrovaModuleDefinition* Bad = NewObject<UCirrovaModuleDefinition>(GetTransientPackage());
				if (!Bad)
				{
					FailAndCleanup(TEXT("T154 非法 GT-only 定义对象创建失败"));
					return;
				}
				Bad->TypeId = ModuleT154Bad;
				Bad->ExecutorId = NAME_None;
				Bad->GraphTypeId = 990155;
				Bad->Category = ECirrovaModuleCategory::Other;
				FCirrovaModulePortDefinition& Port = Bad->Ports.AddDefaulted_GetRef();
				Port.Name = FName(TEXT("Trigger"));
				Port.Domain = ECirrovaModulePortDomain::SignalScalar;
				Port.Direction = ECirrovaModulePortDirection::Input;
				Port.MaxConnections = 1;
				RegisteredDefinitions.Register(Bad);

				FCirrovaResolvedModuleDefinition BadResolved;
				FString BadError;
				const bool bBadResolved = Catalog.ResolveByTypeId(ModuleT154Bad, BadResolved, &BadError);
				AddCheck(!bBadResolved, TEXT("T154 带端口的 GT-only 定义不应解析成功"));
				AddCheck(!BadError.IsEmpty(), TEXT("T154 非法 GT-only 定义解析错误信息为空"));
				TArray<FCirrovaResolvedModuleDefinition> LibraryWithBad;
				Catalog.GetEffectiveLibrary(LibraryWithBad);
				const bool bBadListed = LibraryWithBad.ContainsByPredicate(
					[](const FCirrovaResolvedModuleDefinition& Entry)
					{
						return Entry.TypeId == ModuleT154Bad;
					}
				);
				AddCheck(!bBadListed, TEXT("T154 非法 GT-only 定义不应出现在有效模块库"));
				RegisteredDefinitions.Unregister(Bad);
			}

			// 4) 载具定义、编辑器校验与会话类型化参数编辑。
			VehicleDefinition = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage()));
			if (!VehicleDefinition.IsValid())
			{
				FailAndCleanup(TEXT("T154 默认定义资产创建失败"));
				return;
			}
			UCirrovaVehicleDefinition* Asset = VehicleDefinition.Get();
			{
				FCirrovaGraphModule& Module = Asset->ModuleGraph.Modules.AddDefaulted_GetRef();
				Module.StableId = 154;
				Module.TypeId = ModuleT154Pure;
				Module.Parameters.Add(FName(TEXT("Gain")), FCirrovaParameterValue::MakeFloat(4.5f));
				Module.Parameters.Add(FName(TEXT("Mode")), FCirrovaParameterValue::MakeEnum(FName(TEXT("A"))));
			}

			{
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
					CirrovaAuthoring::CaptureDefinitionSnapshot(Asset);
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation Validation =
					CirrovaAuthoring::ValidateDefinitionForEditor(Snapshot);
				AddCheck(!Validation.HasErrors(), FString::Printf(
					TEXT("T154 纯 GT 模块定义编辑器校验失败（%d 条诊断）"), Validation.Diagnostics.Num()));
				AddMetric(TEXT("t154_editor_diagnostic_count"), Validation.Diagnostics.Num());
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult GraphValidation =
					CirrovaAuthoring::ValidateModuleGraphForHost(Snapshot.ModuleGraph);
				AddCheck(
					GraphValidation.bValid && !GraphValidation.HasErrors(),
					TEXT("T154 纯 GT 模块图宿主校验失败")
				);
			}

			{
				CirrovaAuthoring::FCirrovaAuthoringSession Session;
				Session.InitializeFromDefinition(Asset);
				const auto GetModuleParameter = [&Session](const FName Key) -> const FCirrovaParameterValue*
				{
					const FCirrovaGraphModule* Module = Session.GetSnapshot().ModuleGraph.Modules.FindByPredicate(
						[](const FCirrovaGraphModule& Candidate) { return Candidate.StableId == 154; });
					return Module ? Module->Parameters.Find(Key) : nullptr;
				};
				const uint64 HashBefore = CirrovaAuthoring::ComputeSnapshotHash(Session.GetWorkingSnapshot());
				AddCheck(
					!Session.SetModuleTypedParameter(
						154, FName(TEXT("Gain")), FCirrovaParameterValue::MakeFloat(99.0f))
						&& !Session.GetLastDiagnostics().IsEmpty(),
					TEXT("T154 越界 Float 参数覆盖未被拒绝")
				);
				AddCheck(
					CirrovaAuthoring::ComputeSnapshotHash(Session.GetWorkingSnapshot()) == HashBefore,
					TEXT("T154 越界参数覆盖改变了会话快照")
				);
				const FCirrovaParameterValue* GainValue = GetModuleParameter(FName(TEXT("Gain")));
				AddCheck(
					GainValue && GainValue->Equals(FCirrovaParameterValue::MakeFloat(4.5f)),
					TEXT("T154 越界拒绝后 Gain 参数值被破坏")
				);
				AddCheck(
					!Session.SetModuleTypedParameter(
						154, FName(TEXT("Unknown")), FCirrovaParameterValue::MakeFloat(1.0f))
						&& !Session.GetLastDiagnostics().IsEmpty(),
					TEXT("T154 未知参数覆盖未被拒绝")
				);
				AddCheck(
					Session.SetModuleTypedParameter(
						154, FName(TEXT("Gain")), FCirrovaParameterValue::MakeFloat(6.0f)),
					TEXT("T154 合法 Float 参数覆盖失败")
				);
				GainValue = GetModuleParameter(FName(TEXT("Gain")));
				AddCheck(
					GainValue && GainValue->Equals(FCirrovaParameterValue::MakeFloat(6.0f)),
					TEXT("T154 Float 参数覆盖未写入快照")
				);
				AddCheck(
					!Session.SetModuleTypedParameter(
						154, FName(TEXT("Gain")), FCirrovaParameterValue::MakeInt(6))
						&& !Session.GetLastDiagnostics().IsEmpty(),
					TEXT("T154 Float 参数类型不匹配未被拒绝")
				);
				AddCheck(
					!Session.SetModuleTypedParameter(
						154, FName(TEXT("Mode")), FCirrovaParameterValue::MakeEnum(FName(TEXT("C"))))
						&& !Session.GetLastDiagnostics().IsEmpty(),
					TEXT("T154 非法枚举值未被拒绝")
				);
				AddCheck(
					Session.SetModuleTypedParameter(
						154, FName(TEXT("Mode")), FCirrovaParameterValue::MakeEnum(FName(TEXT("A")))),
					TEXT("T154 合法枚举参数覆盖失败")
				);
				AddCheck(
					!Session.SetModuleTypedParameter(
						154, FName(TEXT("Level")), FCirrovaParameterValue::MakeInt(6))
						&& !Session.GetLastDiagnostics().IsEmpty(),
					TEXT("T154 越界 Int 参数未被拒绝")
				);
				AddCheck(
					Session.SetModuleTypedParameter(
						154, FName(TEXT("Level")), FCirrovaParameterValue::MakeInt(5)),
					TEXT("T154 合法 Int 参数覆盖失败")
				);
				AddCheck(
					!Session.SetModuleTypedParameter(
						154, FName(TEXT("Flag")), FCirrovaParameterValue::MakeInt(1))
						&& !Session.GetLastDiagnostics().IsEmpty(),
					TEXT("T154 Bool 参数类型不匹配未被拒绝")
				);
				AddCheck(
					Session.SetModuleTypedParameter(
						154, FName(TEXT("Flag")), FCirrovaParameterValue::MakeBool(false)),
					TEXT("T154 合法 Bool 参数覆盖失败")
				);
				AddCheck(
					Session.SetModuleTypedParameter(
						154,
						FName(TEXT("ScaleVec")),
						FCirrovaParameterValue::MakeVector(FVector(3.0, 2.0, 1.0))),
					TEXT("T154 合法 Vector 参数覆盖失败")
				);
				const FCirrovaParameterValue* VecValue = GetModuleParameter(FName(TEXT("ScaleVec")));
				AddCheck(
					VecValue && VecValue->Equals(
						FCirrovaParameterValue::MakeVector(FVector(3.0, 2.0, 1.0))),
					TEXT("T154 Vector 参数覆盖未写入快照")
				);
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation EditedValidation =
					CirrovaAuthoring::ValidateDefinitionForEditor(Session.GetWorkingSnapshot());
				AddCheck(
					!EditedValidation.HasErrors(),
					TEXT("T154 类型化参数编辑后的定义编辑器校验失败")
				);
			}

			// 5) 应用定义并等待纯 GT 默认行为实例激活。
			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				FailAndCleanup(TEXT("T154 缺少测试世界"));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			if (!Harness.SpawnGround(Ground))
			{
				FailAndCleanup(TEXT("T154 地面创建失败"));
				return;
			}
			const FCirrovaTestDefinitionActorSetup Setup = MakeDefinitionActorSetup(Asset, false);
			const FTransform VehicleTransform = Harness.MakeVehicleOnGround(Ground, 0.02f);
			ACirrovaTestDefinitionActorA* Actor =
				SpawnDefinitionActor(World, VehicleTransform, Setup);
			if (!Actor)
			{
				FailAndCleanup(TEXT("T154 定义夹具 Actor 创建失败"));
				return;
			}
			OwnedActor = Actor;
			UCirrovaVehicleComponent* Component = Actor->GetVehicleComponent();
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T154 夹具组件缺失"));
				return;
			}
			{
				const TArray<FCirrovaDefinitionDiagnostic> ValidateDiags =
					Component->ValidateVehicleDefinition(Asset);
				AddCheck(CountDefinitionErrors(ValidateDiags) == 0, FString::Printf(
					TEXT("T154 实例定义校验存在 %d 条 Error"), CountDefinitionErrors(ValidateDiags)));
				TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
				const bool bApplied = Component->TryApplyVehicleDefinition(Asset, ApplyDiags);
				AddCheck(
					bApplied && CountDefinitionErrors(ApplyDiags) == 0,
					TEXT("T154 纯 GT 模块载具定义应用失败：")
						+ (ApplyDiags.IsEmpty() ? FString(TEXT("无诊断")) : ApplyDiags[0].Message)
				);
				AddCheck(
					Component->HasActiveVehicleDefinition()
						&& Component->GetActiveVehicleDefinition() == Asset,
					TEXT("T154 应用后组件未处于定义资产模式")
				);
				AddCheck(
					CountDefinitionErrors(Component->GetDefinitionDiagnostics()) == 0,
					TEXT("T154 应用后定义诊断存在 Error")
				);
			}
			PhaseStartElapsed = Elapsed;
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (IsFinished()) { return; }
			ACirrovaTestDefinitionActorA* Actor = GetActor();
			UCirrovaVehicleComponent* Component = GetComponent();
			if (!IsValid(Actor) || !IsValid(Component))
			{
				FailAndCleanup(TEXT("T154 测试夹具 Actor 或组件丢失"));
				return;
			}
			const float PhaseTime = Elapsed - PhaseStartElapsed;
			if (Component->GetWheelStableId(0) == -1
				|| Component->GetAppliedModuleRevision() <= 0
				|| Component->GetConfirmedModuleRevision() <= 0
				|| Harness.GetRegisteredVehicleCount() < 1)
			{
				if (PhaseTime > 6.0f) { FailAndCleanup(TEXT("T154 物理布局或模块修订未就绪")); }
				return;
			}

			ECirrovaBehaviorLifecycleState State = ECirrovaBehaviorLifecycleState::Released;
			const bool bHasState = Component->GetGameplayBehaviorState(
				ModuleT154Pure, 154, BehaviorT154Marker, State);
			if (!bHasState || State != ECirrovaBehaviorLifecycleState::Active)
			{
				if (PhaseTime > 5.0f)
				{
					FailAndCleanup(FString::Printf(
						TEXT("T154 纯 GT 默认行为未激活（found=%d state=%d）"),
						bHasState ? 1 : 0,
						static_cast<int32>(State)));
				}
				return;
			}

			UT154MarkerBehavior* Instance = Cast<UT154MarkerBehavior>(
				Component->FindGameplayBehaviorInstance(ModuleT154Pure, 154, BehaviorT154Marker));
			AddCheck(Instance != nullptr, TEXT("T154 默认行为实例类型不是 UT154MarkerBehavior"));
			if (Instance)
			{
				AddCheck(Instance->ResolveCount >= 1, TEXT("T154 默认行为 OnResolve 未调用"));
				AddCheck(Instance->ActivateCount >= 1, TEXT("T154 默认行为 OnActivate 未调用"));
				AddMetric(TEXT("t154_behavior_activate_count"), Instance->ActivateCount);
			}
			AddCheck(
				Component->GetGameplayBehaviorInstanceCount() > 0,
				TEXT("T154 玩法行为实例计数为 0"));
			AddCheck(
				CountDefinitionErrors(Component->GetDefinitionDiagnostics()) == 0,
				TEXT("T154 运行后定义诊断存在 Error"));
			AddMetric(
				TEXT("t154_behavior_instance_count"),
				Component->GetGameplayBehaviorInstanceCount());
			AddMetric(
				TEXT("t154_confirmed_revision"),
				static_cast<double>(Component->GetConfirmedModuleRevision()));
			CompleteAndCleanup(TEXT("T154 模块定义目录解析、类型化参数与纯 GT 默认行为验证通过"));
		}
	};

#pragma endregion

#pragma region T155 Behavior Default/Override and Presentation ModuleOutput

	class FT155BehaviorPresentationScenario final : public FCirrovaTestScenario
	{
	public:
		FT155BehaviorPresentationScenario() : FCirrovaTestScenario(TEXT("T155"), 45.0f) {}

		~FT155BehaviorPresentationScenario() override
		{
			DestroyOwnedActor();
		}

	private:
		enum class EPhase : uint8
		{
			WaitReady,
			EnableWait,
			PresentationWait,
			ReplacementWait,
		};

		FRegisteredModuleDefinitions RegisteredDefinitions;
		TStrongObjectPtr<UCirrovaVehicleDefinition> VehicleDefinition;
		TStrongObjectPtr<UT155ReplacementBehavior> ReplacementTemplate;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		USceneComponent* VisualTarget = nullptr;
		FCirrovaPresentationBinding PresentationBinding;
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
			VisualTarget = nullptr;
			ReplacementTemplate.Reset();
		}

		void FailAndCleanup(const FString& Reason)
		{
			DestroyOwnedActor();
			RegisteredDefinitions.UnregisterAll();
			if (IsFinished()) { return; }
			Fail(Reason);
		}

		void CompleteAndCleanup(const FString& Summary)
		{
			DestroyOwnedActor();
			RegisteredDefinitions.UnregisterAll();
			if (IsFinished()) { return; }
			Complete(Summary);
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			// 1) 注册兼容原生的 Propeller 定义覆盖（默认行为 + 表现规则）。
			UCirrovaModuleDefinition* PropellerDefinition = MakeNativeCompatibleDefinition(
				FName(TEXT("Propeller")), TEXT("T155 螺旋桨覆盖"));
			if (!PropellerDefinition)
			{
				FailAndCleanup(TEXT("T155 无法从原生描述符构造 Propeller 覆盖定义"));
				return;
			}
			{
				FCirrovaModuleBehaviorDefault& Behavior =
					PropellerDefinition->DefaultBehaviors.AddDefaulted_GetRef();
				Behavior.BehaviorId = BehaviorT155Default;
				Behavior.BehaviorClass = TSoftClassPtr<UCirrovaGameplayBehavior>(
					UT154MarkerBehavior::StaticClass());
				Behavior.Order = 0;
				Behavior.bEnabledByDefault = true;
				Behavior.bRequiresPhysicsModule = true;

				FCirrovaPresentationRule& Rule =
					PropellerDefinition->DefaultPresentationRules.AddDefaulted_GetRef();
				Rule.RuleId = FName(TEXT("T155Rule"));
				Rule.SourceKind = ECirrovaPresentationRuleSourceKind::ModuleOutput;
				Rule.SourceKey = FName(TEXT("ThrustN"));
				Rule.Semantic = ECirrovaPresentationSemantic::SpinAroundAxis;
				Rule.TargetSlot = FName(TEXT("T155Slot"));
				Rule.AxisLocal = FVector(0.0, 1.0, 0.0);
				Rule.Scale = 1.0f;
				Rule.Offset = 0.0f;
			}
			RegisteredDefinitions.Register(PropellerDefinition);
			{
				FCirrovaResolvedModuleDefinition Resolved;
				FString ResolveError;
				const bool bResolved = FCirrovaModuleCatalog::Get().ResolveByTypeId(
					FName(TEXT("Propeller")), Resolved, &ResolveError);
				AddCheck(bResolved, TEXT("T155 覆盖定义解析失败：") + ResolveError);
				if (bResolved)
				{
					AddCheck(Resolved.Behaviors.Num() == 1, FString::Printf(
						TEXT("T155 覆盖定义默认行为数 %d != 1"), Resolved.Behaviors.Num()));
					AddCheck(Resolved.PresentationRules.Num() == 1, FString::Printf(
						TEXT("T155 覆盖定义表现规则数 %d != 1"), Resolved.PresentationRules.Num()));
					AddCheck(Resolved.bHasPhysicsExecutor, TEXT("T155 覆盖定义应具备物理执行器"));
					AddCheck(!Resolved.bIsBuiltIn, TEXT("T155 覆盖定义不应标记为内置"));
				}
			}

			// 2) 载具定义：模块图、行为禁用覆盖与表现绑定来源。
			VehicleDefinition = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage()));
			if (!VehicleDefinition.IsValid())
			{
				FailAndCleanup(TEXT("T155 默认定义资产创建失败"));
				return;
			}
			UCirrovaVehicleDefinition* Asset = VehicleDefinition.Get();
			{
				FCirrovaInputContractEntry ChannelEntry = MakeInputContractEntry(
					FName(TEXT("T155Channel")),
					ECirrovaInputContractValueType::Float,
					0.0f,
					1.0f,
					0.0f);
				Asset->InputContract.Add(MoveTemp(ChannelEntry));

				FCirrovaGraphSource& Source = Asset->ModuleGraph.Sources.AddDefaulted_GetRef();
				Source.StableId = 1550;
				Source.Channel = FName(TEXT("T155Channel"));

				FCirrovaGraphModule& Module = Asset->ModuleGraph.Modules.AddDefaulted_GetRef();
				Module.StableId = 155;
				Module.TypeId = FName(TEXT("Propeller"));
				Module.Parameters.Add(FName(TEXT("ThrustN")), FCirrovaParameterValue::MakeFloat(100.0f));

				FCirrovaGraphEdge& Edge = Asset->ModuleGraph.Edges.AddDefaulted_GetRef();
				Edge.StableId = 1551;
				Edge.Source.NodeId = 1550;
				Edge.Source.Port = CirrovaModuleGraph::SourcePort;
				Edge.Target.NodeId = 155;
				Edge.Target.Port = FName(TEXT("Trigger"));
			}
			{
				FCirrovaModuleNodeOverride& NodeOverride =
					Asset->ModuleNodeOverrides.AddDefaulted_GetRef();
				NodeOverride.ModuleStableId = 155;
				FCirrovaModuleBehaviorOverride& BehaviorOverride =
					NodeOverride.BehaviorOverrides.AddDefaulted_GetRef();
				BehaviorOverride.BehaviorId = BehaviorT155Default;
				BehaviorOverride.bOverrideEnabled = true;
				BehaviorOverride.bEnabledOverride = false;
				BehaviorOverride.ConfigJson = TEXT("{\"Tag\":\"T155Config\"}");
			}

			{
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
					CirrovaAuthoring::CaptureDefinitionSnapshot(Asset);
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation Validation =
					CirrovaAuthoring::ValidateDefinitionForEditor(Snapshot);
				AddCheck(!Validation.HasErrors(), FString::Printf(
					TEXT("T155 覆盖定义编辑器校验失败（%d 条诊断）"), Validation.Diagnostics.Num()));
				AddMetric(TEXT("t155_editor_diagnostic_count"), Validation.Diagnostics.Num());
			}

			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				FailAndCleanup(TEXT("T155 缺少测试世界"));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			if (!Harness.SpawnGround(Ground))
			{
				FailAndCleanup(TEXT("T155 地面创建失败"));
				return;
			}
			const FCirrovaTestDefinitionActorSetup Setup = MakeDefinitionActorSetup(Asset, true);
			const FTransform VehicleTransform = Harness.MakeVehicleOnGround(Ground, 0.02f);
			ACirrovaTestDefinitionActorA* Actor =
				SpawnDefinitionActor(World, VehicleTransform, Setup);
			if (!Actor)
			{
				FailAndCleanup(TEXT("T155 定义夹具 Actor 创建失败"));
				return;
			}
			OwnedActor = Actor;
			UCirrovaVehicleComponent* Component = Actor->GetVehicleComponent();
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T155 夹具组件缺失"));
				return;
			}
			VisualTarget = CirrovaTestPresentation::AddVisualTarget(
				Actor,
				Actor->GetRootComponent(),
				FName(TEXT("T155VisualTarget")),
				FTransform::Identity
			);
			if (IsValid(VisualTarget)) { Actor->AddInstanceComponent(VisualTarget); }
			if (!IsValid(VisualTarget))
			{
				FailAndCleanup(TEXT("T155 表现目标组件创建失败"));
				return;
			}
			PresentationBinding = FCirrovaPresentationBinding();
			PresentationBinding.BindingName = FName(TEXT("T155Bind"));
			PresentationBinding.ModuleStableId = 155;
			PresentationBinding.RuleId = FName(TEXT("T155Rule"));
			PresentationBinding.Source = ECirrovaPresentationSource::ModuleOutput;
			PresentationBinding.DataKey = FName(TEXT("ThrustN"));
			PresentationBinding.TargetKind = ECirrovaPresentationTargetKind::SceneComponentTransform;
			PresentationBinding.SceneTarget = VisualTarget;

			{
				const TArray<FCirrovaDefinitionDiagnostic> ValidateDiags =
					Component->ValidateVehicleDefinition(Asset);
				AddCheck(CountDefinitionErrors(ValidateDiags) == 0, FString::Printf(
					TEXT("T155 实例定义校验存在 %d 条 Error"), CountDefinitionErrors(ValidateDiags)));
				TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
				const bool bApplied = Component->TryApplyVehicleDefinition(Asset, ApplyDiags);
				AddCheck(
					bApplied && CountDefinitionErrors(ApplyDiags) == 0,
					TEXT("T155 覆盖定义应用失败：")
						+ (ApplyDiags.IsEmpty() ? FString(TEXT("无诊断")) : ApplyDiags[0].Message)
				);
				AddCheck(
					Component->HasActiveVehicleDefinition()
						&& Component->GetActiveVehicleDefinition() == Asset,
					TEXT("T155 应用后组件未处于定义资产模式")
				);
			}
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
				FailAndCleanup(TEXT("T155 测试夹具 Actor 或组件丢失"));
				return;
			}
			const float PhaseTime = Elapsed - PhaseStartElapsed;

			if (Phase == EPhase::WaitReady)
			{
				if (Component->GetWheelStableId(0) == -1
					|| Component->GetAppliedModuleRevision() <= 0
					|| Component->GetConfirmedModuleRevision() <= 0
					|| Harness.GetRegisteredVehicleCount() < 1)
				{
					if (PhaseTime > 6.0f) { FailAndCleanup(TEXT("T155 物理布局或模块修订未就绪")); }
					return;
				}
				ECirrovaBehaviorLifecycleState DisabledState = ECirrovaBehaviorLifecycleState::Released;
				const bool bDisabledFound = Component->GetGameplayBehaviorState(
					FName(TEXT("Propeller")), 155, BehaviorT155Default, DisabledState);
				AddCheck(
					!bDisabledFound && Component->GetGameplayBehaviorInstanceCount() == 0,
					TEXT("T155 资产禁用覆盖下默认行为仍被实例化"));
				AddMetric(
					TEXT("t155_disabled_behavior_instances"),
					Component->GetGameplayBehaviorInstanceCount());

				bool bOverrideMutated = false;
				for (FCirrovaModuleNodeOverride& NodeOverride : VehicleDefinition->ModuleNodeOverrides)
				{
					if (NodeOverride.ModuleStableId != 155) { continue; }
					for (FCirrovaModuleBehaviorOverride& BehaviorOverride : NodeOverride.BehaviorOverrides)
					{
						if (BehaviorOverride.BehaviorId != BehaviorT155Default) { continue; }
						BehaviorOverride.bOverrideEnabled = true;
						BehaviorOverride.bEnabledOverride = true;
						bOverrideMutated = true;
					}
				}
				AddCheck(bOverrideMutated, TEXT("T155 找不到可启用的行为覆盖条目"));
				TArray<FCirrovaDefinitionDiagnostic> EnableDiags;
				const bool bEnableApplied = Component->TryApplyVehicleDefinition(
					VehicleDefinition.Get(), EnableDiags);
				AddCheck(
					bEnableApplied && CountDefinitionErrors(EnableDiags) == 0,
					TEXT("T155 启用行为覆盖后重新应用定义失败：")
						+ (EnableDiags.IsEmpty() ? FString(TEXT("无诊断")) : EnableDiags[0].Message)
				);
				Phase = EPhase::EnableWait;
				PhaseStartElapsed = Elapsed;
				return;
			}

			if (Phase == EPhase::EnableWait)
			{
				ECirrovaBehaviorLifecycleState State = ECirrovaBehaviorLifecycleState::Released;
				const bool bFound = Component->GetGameplayBehaviorState(
					FName(TEXT("Propeller")), 155, BehaviorT155Default, State);
				if (!bFound || State != ECirrovaBehaviorLifecycleState::Active)
				{
					if (PhaseTime > 6.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T155 启用后默认行为未激活（found=%d state=%d）"),
							bFound ? 1 : 0,
							static_cast<int32>(State)));
					}
					return;
				}
				UT154MarkerBehavior* Marker = Cast<UT154MarkerBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Propeller")), 155, BehaviorT155Default));
				AddCheck(Marker != nullptr, TEXT("T155 默认行为实例类型不是 UT154MarkerBehavior"));
				if (Marker)
				{
					AddCheck(Marker->ActivateCount >= 1, TEXT("T155 默认行为 OnActivate 未调用"));
					AddCheck(
						Marker->Tag == TEXT("T155Config"),
						FString::Printf(TEXT("T155 ConfigJson 未应用（Tag=%s）"), *Marker->Tag));
					AddMetric(TEXT("t155_default_behavior_activate_count"), Marker->ActivateCount);
				}
				AddCheck(
					Component->GetGameplayBehaviorInstanceCount() >= 1,
					TEXT("T155 启用后玩法行为实例计数为 0"));
				Component->AddInput(FName(TEXT("T155Channel")), ECirrovaChannelType::Float);
				Component->SetInputAxis1D(FName(TEXT("T155Channel")), 1.0f);
				Component->SetPresentationBindings({ PresentationBinding });
				AddCheck(
					Component->GetPresentationBindingCount() == 1,
					TEXT("T155 表现绑定数量不是 1"));
				const TArray<FCirrovaPresentationDiagnostic> PreDiags =
					Component->ValidatePresentationBindings();
				AddCheck(
					CountPresentationErrors(PreDiags) == 0,
					FString::Printf(
						TEXT("T155 表现绑定校验存在 %d 条 Error"), CountPresentationErrors(PreDiags)));
				Phase = EPhase::PresentationWait;
				PhaseStartElapsed = Elapsed;
				return;
			}

			if (Phase == EPhase::PresentationWait)
			{
				FCirrovaModuleOutputValue Output;
				const bool bOutputValid = Component->TryGetModuleOutputValue(
					155,
					FName(TEXT("ThrustN")),
					Output)
					&& Output.bValid
					&& FMath::IsFinite(Output.Value)
					&& Output.Value > 99.0f;
				FCirrovaPresentationSample Sample;
				const bool bSampleValid = Component->TryGetPresentationSample(0, Sample)
					&& Sample.bValid;
				if (!bOutputValid || !bSampleValid)
				{
					if (PhaseTime > 5.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T155 等待模块输出/表现样本超时（output=%d sample=%d）"),
							bOutputValid ? 1 : 0,
							bSampleValid ? 1 : 0));
					}
					return;
				}
				AddCheck(
					FMath::IsNearlyEqual(Sample.Value, 100.0f, 1.0f),
					FString::Printf(TEXT("T155 表现样本值 %.3f 偏离 100"), Sample.Value));
				AddCheck(
					Sample.Source == ECirrovaPresentationSource::ModuleOutput,
					TEXT("T155 表现样本来源不是 ModuleOutput"));
				AddCheck(Sample.VehicleGeneration > 0, TEXT("T155 表现样本车辆代次无效"));
				AddCheck(
					IsValid(VisualTarget)
						&& QuatAngleDegrees(
							VisualTarget->GetRelativeTransform().GetRotation(),
							FQuat::Identity) > 0.5f,
					TEXT("T155 表现目标组件旋转未发生变化"));
				const TArray<FCirrovaPresentationDiagnostic> RuntimeDiags =
					Component->GetPresentationDiagnostics();
				AddCheck(
					!HasPresentationError(RuntimeDiags, FName(TEXT("Presentation.RuleMissing"))),
					TEXT("T155 运行表现诊断报告 Presentation.RuleMissing"));
				AddCheck(
					CountPresentationErrors(RuntimeDiags) == 0,
					FString::Printf(
						TEXT("T155 运行表现诊断存在 %d 条 Error"),
						CountPresentationErrors(RuntimeDiags)));
				AddMetric(TEXT("t155_module_output_thrust_n"), Output.Value);
				AddMetric(TEXT("t155_presentation_sample_value"), Sample.Value);

				UT155ReplacementBehavior* Replacement =
					NewObject<UT155ReplacementBehavior>(Actor);
				if (!Replacement)
				{
					FailAndCleanup(TEXT("T155 替换行为模板创建失败"));
					return;
				}
				Replacement->BehaviorId = BehaviorT155Default;
				Replacement->TargetModuleType = FName(TEXT("Propeller"));
				Replacement->TargetModuleStableId = 155;
				Replacement->bRequiresPhysicsModule = true;
				Replacement->Order = 0;
				ReplacementTemplate.Reset(Replacement);
				Component->SetGameplayBehaviorTemplates({ Replacement });
				Phase = EPhase::ReplacementWait;
				PhaseStartElapsed = Elapsed;
				return;
			}

			if (Phase == EPhase::ReplacementWait)
			{
				ECirrovaBehaviorLifecycleState State = ECirrovaBehaviorLifecycleState::Released;
				const bool bFound = Component->GetGameplayBehaviorState(
					FName(TEXT("Propeller")), 155, BehaviorT155Default, State);
				UT155ReplacementBehavior* Instance = Cast<UT155ReplacementBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Propeller")), 155, BehaviorT155Default));
				if (!bFound || State != ECirrovaBehaviorLifecycleState::Active || !Instance)
				{
					if (PhaseTime > 5.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T155 Actor 模板替换未生效（found=%d state=%d replacement=%d）"),
							bFound ? 1 : 0,
							static_cast<int32>(State),
							Instance ? 1 : 0));
					}
					return;
				}
				AddCheck(
					Instance != ReplacementTemplate.Get(),
					TEXT("T155 Actor 行为模板被直接用作实例"));
				AddCheck(Instance->ActivateCount >= 1, TEXT("T155 替换行为实例未激活"));
				AddCheck(
					ReplacementTemplate.IsValid() && ReplacementTemplate->ActivateCount == 0,
					TEXT("T155 替换行为模板自身被激活"));
				AddCheck(
					Component->GetGameplayBehaviorInstanceCount() >= 1,
					TEXT("T155 替换后玩法行为实例计数为 0"));
				AddMetric(TEXT("t155_replacement_activate_count"), Instance->ActivateCount);
				CompleteAndCleanup(
					TEXT("T155 行为默认/资产覆盖/Actor 模板优先级与 ModuleOutput 表现规则验证通过"));
			}
		}
	};

#pragma endregion

#pragma region T156 Input Contract, Custom Control Input and Snapshot Round-Trip

	class FT156InputContractScenario final : public FCirrovaTestScenario
	{
	public:
		FT156InputContractScenario() : FCirrovaTestScenario(TEXT("T156"), 40.0f) {}

		~FT156InputContractScenario() override
		{
			DestroyOwnedActor();
		}

	private:
		enum class EPhase : uint8
		{
			WaitReady,
			MotionWait,
		};

		TStrongObjectPtr<UCirrovaVehicleDefinition> MotionDefinition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		EPhase Phase = EPhase::WaitReady;
		float PhaseStartElapsed = 0.0f;
		FVector StartLocation = FVector::ZeroVector;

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

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FCirrovaInputContractEntry ThrottleEntry = MakeInputContractEntry(
				FName(TEXT("Throttle")),
				ECirrovaInputContractValueType::Float,
				0.0f,
				1.0f,
				0.0f
			);

			MotionDefinition = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage()));
			if (!MotionDefinition.IsValid())
			{
				FailAndCleanup(TEXT("T156 默认定义资产创建失败"));
				return;
			}
			UCirrovaVehicleDefinition* Asset = MotionDefinition.Get();
			{
				FCirrovaGraphSource& Source = Asset->ModuleGraph.Sources.AddDefaulted_GetRef();
				Source.StableId = 15610;
				Source.Channel = FName(TEXT("Boost"));

				FCirrovaGraphModule& Module = Asset->ModuleGraph.Modules.AddDefaulted_GetRef();
				Module.StableId = 156;
				Module.TypeId = FName(TEXT("Thruster"));
				Module.Parameters.Add(FName(TEXT("ThrustN")), FCirrovaParameterValue::MakeFloat(3000.0f));

				FCirrovaGraphEdge& Edge = Asset->ModuleGraph.Edges.AddDefaulted_GetRef();
				Edge.StableId = 15611;
				Edge.Source.NodeId = 15610;
				Edge.Source.Port = CirrovaModuleGraph::SourcePort;
				Edge.Target.NodeId = 156;
				Edge.Target.Port = FName(TEXT("Trigger"));
			}
			{
				FCirrovaModuleNodeOverride& NodeOverride =
					Asset->ModuleNodeOverrides.AddDefaulted_GetRef();
				NodeOverride.ModuleStableId = 156;
				FCirrovaModuleBehaviorOverride& BehaviorOverride =
					NodeOverride.BehaviorOverrides.AddDefaulted_GetRef();
				BehaviorOverride.BehaviorId = FName(TEXT("T156Override"));
				BehaviorOverride.bOverrideEnabled = true;
				BehaviorOverride.bEnabledOverride = false;
			}

			const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
				CirrovaAuthoring::CaptureDefinitionSnapshot(Asset);

			// 1) 模块图宿主校验与输入契约诊断。
			{
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult GraphValidation =
					CirrovaAuthoring::ValidateModuleGraphForHost(Snapshot.ModuleGraph);
				AddCheck(
					GraphValidation.bValid && !GraphValidation.HasErrors(),
					TEXT("T156 输入契约内的模块源宿主图校验失败")
				);
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation EditorValidation =
					CirrovaAuthoring::ValidateDefinitionForEditor(Snapshot);
				AddCheck(
					!EditorValidation.HasErrors(),
					FString::Printf(
						TEXT("T156 输入契约定义编辑器校验失败（%d 条诊断）"),
						EditorValidation.Diagnostics.Num())
				);
				AddMetric(
					TEXT("t156_editor_diagnostic_count"),
					EditorValidation.Diagnostics.Num());
			}
			{
				// 未绑定且无控制输出。
				CirrovaAuthoring::FCirrovaAuthoringSnapshot Unbound = Snapshot;
				Unbound.ModuleGraph.Sources[0].Channel = FName(TEXT("T156Unbound"));
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation UnboundValidation =
					CirrovaAuthoring::ValidateDefinitionForEditor(Unbound);
				AddCheck(
					HasAuthoringDiagnosticCode(
						UnboundValidation.Diagnostics,
						FName(TEXT("InputContract.SourceUnbound"))),
					TEXT("T156 未绑定模块源缺少 InputContract.SourceUnbound")
				);
			}
			{
				// 重名契约条目。
				CirrovaAuthoring::FCirrovaAuthoringSnapshot Duplicate = Snapshot;
				Duplicate.InputContract.Add(ThrottleEntry);
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation DuplicateValidation =
					CirrovaAuthoring::ValidateDefinitionForEditor(Duplicate);
				AddCheck(
					HasAuthoringDiagnosticCode(
						DuplicateValidation.Diagnostics,
						FName(TEXT("InputContract.DuplicateName"))),
					TEXT("T156 重复契约名缺少 InputContract.DuplicateName")
				);
			}
			{
				// 向量契约条目不能作为标量源。
				CirrovaAuthoring::FCirrovaAuthoringSnapshot TypeMismatch = Snapshot;
				FCirrovaInputContractEntry VectorEntry = MakeInputContractEntry(
					FName(TEXT("T156Vector")),
					ECirrovaInputContractValueType::Vector3D,
					0.0f,
					1.0f,
					0.0f
				);
				TypeMismatch.InputContract.Add(VectorEntry);
				TypeMismatch.ModuleGraph.Sources[0].Channel = FName(TEXT("T156Vector"));
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation TypeValidation =
					CirrovaAuthoring::ValidateDefinitionForEditor(TypeMismatch);
				AddCheck(
					HasAuthoringDiagnosticCode(
						TypeValidation.Diagnostics,
						FName(TEXT("InputContract.SourceTypeIncompatible"))),
					TEXT("T156 向量契约源缺少 InputContract.SourceTypeIncompatible")
				);
			}

			// 2) 直接源 -> 模块输入：合法标量边、模式解析与不兼容端口拒绝。
			{
				CirrovaAuthoring::FCirrovaAuthoringSession Session;
				Session.InitializeFromSnapshot(Snapshot);
				AddCheck(
					Session.AddInputContractEntry(MakeInputContractEntry(
						FName(TEXT("T156Custom")),
						ECirrovaInputContractValueType::Float,
						0.0f,
						1.0f,
						0.0f)),
					TEXT("T156 添加自定义输入契约条目失败"));
				int64 SourceId = 0;
				AddCheck(
					Session.CreateSource(FName(TEXT("T156Custom")), 15620, &SourceId) && SourceId == 15620,
					TEXT("T156 创建自定义输入源失败"));
				int64 ThrusterId = 0;
				AddCheck(
					Session.CreateModule(FName(TEXT("Thruster")), 15630, FTransform::Identity, &ThrusterId)
						&& ThrusterId == 15630,
					TEXT("T156 创建直连 Thruster 失败"));
				AddCheck(
					Session.CreateEdge(SourceId, CirrovaModuleGraph::SourcePort, ThrusterId, FName(TEXT("Trigger"))),
					TEXT("T156 直接源到模块标量输入边创建失败：")
						+ CirrovaAuthoring::Diagnostics::JoinText(Session.GetLastDiagnostics()));
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult DirectValidation =
					CirrovaAuthoring::ValidateModuleGraphForHost(Session.GetWorkingSnapshot().ModuleGraph);
				AddCheck(
					DirectValidation.bValid && !DirectValidation.HasErrors(),
					TEXT("T156 直接源到模块输入图校验失败：") + DirectValidation.Describe());
				AddCheck(
					DirectValidation.ResolvedModes.ContainsByPredicate(
						[ThrusterId](const CirrovaAuthoring::FCirrovaResolvedModuleMode& Mode)
						{
							return Mode.StableId == ThrusterId && Mode.ModeId != 0;
						}),
					TEXT("T156 直连 Thruster 未解析出执行模式"));

				int64 PropellerId = 0;
				AddCheck(
					Session.CreateModule(FName(TEXT("Propeller")), 15640, FTransform::Identity, &PropellerId)
						&& PropellerId == 15640,
					TEXT("T156 创建 Propeller 模块失败"));
				AddCheck(
					!Session.CreateEdge(
						SourceId,
						CirrovaModuleGraph::SourcePort,
						PropellerId,
						FName(TEXT("Shaft")))
						&& !Session.GetLastDiagnostics().IsEmpty(),
					TEXT("T156 标量源连接到非标量端口未被拒绝"));
			}

			// 3) 快照 JSON 往返：输入契约、节点覆盖、模块图与源通道。
			{
				const uint64 OriginalHash = CirrovaAuthoring::ComputeSnapshotHash(Snapshot);
				FString Json;
				FString SaveError;
				const bool bSerialized =
					CirrovaAuthoring::SerializeSnapshotToJson(Snapshot, Json, SaveError);
				AddCheck(bSerialized && !Json.IsEmpty(), TEXT("T156 快照序列化失败：") + SaveError);
				CirrovaAuthoring::FCirrovaAuthoringSnapshot Reloaded;
				FString LoadError;
				const bool bLoaded =
					CirrovaAuthoring::DeserializeSnapshotFromJson(Json, Reloaded, LoadError);
				AddCheck(bLoaded, TEXT("T156 快照反序列化失败：") + LoadError);
				if (bLoaded)
				{
					AddCheck(
						CirrovaAuthoring::ComputeSnapshotHash(Reloaded) == OriginalHash,
						TEXT("T156 快照 JSON 往返哈希漂移"));
					const auto HasEntry = [&Reloaded](const FName Name, const ECirrovaInputContractValueType Type)
					{
						return Reloaded.InputContract.ContainsByPredicate(
							[Name, Type](const FCirrovaInputContractEntry& Entry)
							{
								return Entry.Name == Name && Entry.Type == Type;
							});
					};
					AddCheck(
						Reloaded.InputContract.Num() == Snapshot.InputContract.Num()
							&& HasEntry(FName(TEXT("Throttle")), ECirrovaInputContractValueType::Float)
							&& HasEntry(FName(TEXT("Boost")), ECirrovaInputContractValueType::Float),
						TEXT("T156 快照往返后输入契约内容漂移"));
					AddCheck(
						Reloaded.ModuleNodeOverrides.Num() == 1
							&& Reloaded.ModuleNodeOverrides[0].ModuleStableId == 156
							&& Reloaded.ModuleNodeOverrides[0].BehaviorOverrides.Num() == 1
							&& Reloaded.ModuleNodeOverrides[0].BehaviorOverrides[0].BehaviorId
								== FName(TEXT("T156Override"))
							&& !Reloaded.ModuleNodeOverrides[0].BehaviorOverrides[0].bEnabledOverride,
						TEXT("T156 快照往返后模块节点覆盖漂移"));
					AddCheck(
						Reloaded.ModuleGraph.Sources.ContainsByPredicate(
							[](const FCirrovaGraphSource& Source)
							{
								return Source.StableId == 15610 && Source.Channel == FName(TEXT("Boost"));
							}),
						TEXT("T156 快照往返后模块图源通道漂移"));
					FString CanonicalText;
					FString CanonicalError;
					AddCheck(
						CirrovaAuthoring::SerializeSnapshotCanonical(
							Reloaded, CanonicalText, CanonicalError)
							&& CanonicalText.Contains(TEXT("snapshot_version=3")),
						TEXT("T156 规范快照缺少 snapshot_version=3"));
					const CirrovaAuthoring::FCirrovaDefinitionEditorValidation ReloadedValidation =
						CirrovaAuthoring::ValidateDefinitionForEditor(Reloaded);
					AddCheck(
						!ReloadedValidation.HasErrors(),
						TEXT("T156 快照往返后定义编辑器校验失败"));
				}
			}

			// 4) 端到端：输入契约 + 控制图（内建 Throttle → 通道 Boost）+ Thruster。
			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				FailAndCleanup(TEXT("T156 缺少测试世界"));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			if (!Harness.SpawnGround(Ground))
			{
				FailAndCleanup(TEXT("T156 地面创建失败"));
				return;
			}
			const FCirrovaTestDefinitionActorSetup Setup = MakeDefinitionActorSetup(Asset, false);
			const FTransform VehicleTransform = Harness.MakeVehicleOnGround(Ground, 0.02f);
			ACirrovaTestDefinitionActorA* Actor =
				SpawnDefinitionActor(World, VehicleTransform, Setup);
			if (!Actor)
			{
				FailAndCleanup(TEXT("T156 定义夹具 Actor 创建失败"));
				return;
			}
			OwnedActor = Actor;
			UCirrovaVehicleComponent* Component = Actor->GetVehicleComponent();
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T156 夹具组件缺失"));
				return;
			}
			{
				TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
				const bool bApplied = Component->TryApplyVehicleDefinition(Asset, ApplyDiags);
				AddCheck(
					bApplied && CountDefinitionErrors(ApplyDiags) == 0,
					TEXT("T156 定义应用失败：")
						+ (ApplyDiags.IsEmpty() ? FString(TEXT("无诊断")) : ApplyDiags[0].Message)
				);
			}
			Actor->SetInputs(0.0f, 0.0f, 0.0f, 0);
			Component->SetBoost(1.0f);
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
				FailAndCleanup(TEXT("T156 测试夹具 Actor 或组件丢失"));
				return;
			}
			const float PhaseTime = Elapsed - PhaseStartElapsed;

			if (Phase == EPhase::WaitReady)
			{
				if (Component->GetWheelStableId(0) == -1
					|| Component->GetAppliedModuleRevision() <= 0
					|| Component->GetConfirmedModuleRevision() <= 0
					|| Harness.GetRegisteredVehicleCount() < 1)
				{
					if (PhaseTime > 6.0f) { FailAndCleanup(TEXT("T156 物理布局或模块修订未就绪")); }
					return;
				}
				Component->SetTriggerChannel(FName(TEXT("Boost")), true);
				uint32 ModeId = 0;
				uint32 ClassMask = 0;
				AddCheck(
					Component->GetModuleExecutionMode(156, ModeId, ClassMask) && ModeId != 0,
					TEXT("T156 Thruster 未解析出有效执行模式"));
				AddCheck(Actor->GetChassis() != nullptr, TEXT("T156 底盘组件缺失"));
				StartLocation = Actor->GetChassis()
					? Actor->GetChassis()->GetComponentLocation()
					: Actor->GetActorLocation();
				Phase = EPhase::MotionWait;
				PhaseStartElapsed = Elapsed;
				return;
			}

			if (Phase == EPhase::MotionWait)
			{
				Actor->KeepAwake();
				if (Elapsed - PhaseStartElapsed < 0.6f) { return; }
				UPrimitiveComponent* Chassis = Actor->GetChassis();
				if (!Chassis)
				{
					FailAndCleanup(TEXT("T156 底盘组件丢失"));
					return;
				}
				const FVector Velocity = Chassis->GetPhysicsLinearVelocity();
				const FVector Location = Chassis->GetComponentLocation();
				const float SpeedX = static_cast<float>(Velocity.X * 0.01);
				const float DisplacementM = static_cast<float>(FVector::Dist2D(Location, StartLocation) * 0.01);
				AddCheck(
					SpeedX > 0.05f || DisplacementM > 0.01f,
					FString::Printf(
						TEXT("T156 Thruster 未产生推力效果（vx=%.3f m/s disp=%.3f m）"),
						SpeedX,
						DisplacementM)
				);
				AddCheck(
					Component->HasActiveVehicleDefinition(),
					TEXT("T156 运动后组件不再处于定义模式"));
				AddCheck(
					CountDefinitionErrors(Component->GetDefinitionDiagnostics()) == 0,
					TEXT("T156 运行后定义诊断存在 Error"));
				AddMetric(TEXT("t156_velocity_x_mps"), SpeedX);
				AddMetric(TEXT("t156_displacement_m"), DisplacementM);
				CompleteAndCleanup(
					TEXT("T156 输入契约、源到模块直连输入与快照往返验证通过"));
			}
		}
	};

#pragma endregion

#pragma region T157 Role Contract Extension and Generic Role Field Observation

	class FT157RoleContractScenario final : public FCirrovaTestScenario
	{
	public:
		FT157RoleContractScenario() : FCirrovaTestScenario(TEXT("T157"), 40.0f) {}

		~FT157RoleContractScenario() override
		{
			DestroyOwnedActor();
		}

	private:
		enum class EPhase : uint8
		{
			WaitReady,
			WaitModuleSample,
		};

		TStrongObjectPtr<UCirrovaVehicleDefinition> VehicleDefinition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		int64 FrontLeftStableId = 0;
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

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			// 1) 角色契约注册表扩展。
			{
				const FCirrovaRoleTypeDescriptor* Shaft =
					CirrovaRoleContract::FindRoleTypeDescriptor(ECirrovaRoleType::Shaft);
				AddCheck(Shaft != nullptr, TEXT("T157 Shaft 角色类型未注册"));
				if (Shaft)
				{
					const auto HasField = [Shaft](const TCHAR* Name) -> bool
					{
						return Shaft->Fields.ContainsByPredicate(
							[Name](const FCirrovaRoleFieldInfo& Field)
							{
								return Field.Name == FName(Name);
							});
					};
					AddCheck(
						HasField(TEXT("OmegaRadPerSec"))
							&& HasField(TEXT("AngleRad"))
							&& HasField(TEXT("TorqueNm")),
						TEXT("T157 Shaft 角色字段描述不完整"));
					AddCheck(
						Shaft->AllowedProviders.Contains(ECirrovaRoleProviderKind::Module),
						TEXT("T157 Shaft 角色应允许 Module 提供者"));
				}
				const FCirrovaRoleTypeDescriptor* ModuleType =
					CirrovaRoleContract::FindRoleTypeDescriptor(ECirrovaRoleType::Module);
				AddCheck(
					ModuleType != nullptr && ModuleType->bDynamicFields,
					TEXT("T157 Module 角色类型应注册且为动态字段"));
				AddCheck(
					!CirrovaRoleContract::IsProviderKindAllowed(
						ECirrovaRoleType::Wheel, ECirrovaRoleProviderKind::Module),
					TEXT("T157 Wheel 角色不应允许 Module 提供者"));
				AddCheck(
					CirrovaRoleContract::IsProviderKindAllowed(
						ECirrovaRoleType::Shaft, ECirrovaRoleProviderKind::Module),
					TEXT("T157 Shaft 角色允许 Module 提供者查询失败"));
			}

			// 2) 定义：四轮 + 模块提供者角色 + Propeller 模块。
			VehicleDefinition = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage()));
			if (!VehicleDefinition.IsValid())
			{
				FailAndCleanup(TEXT("T157 默认定义资产创建失败"));
				return;
			}
			UCirrovaVehicleDefinition* Asset = VehicleDefinition.Get();
			{
				Asset->InputContract.Add(MakeInputContractEntry(
					FName(TEXT("T157Channel")),
					ECirrovaInputContractValueType::Float,
					0.0f,
					1.0f,
					0.0f));
				FCirrovaGraphSource& Source = Asset->ModuleGraph.Sources.AddDefaulted_GetRef();
				Source.StableId = 15710;
				Source.Channel = FName(TEXT("T157Channel"));

				FCirrovaGraphModule& Module = Asset->ModuleGraph.Modules.AddDefaulted_GetRef();
				Module.StableId = 157;
				Module.TypeId = FName(TEXT("Propeller"));
				Module.Parameters.Add(FName(TEXT("ThrustN")), FCirrovaParameterValue::MakeFloat(50.0f));
				FCirrovaModuleRoleBinding& RoleBinding = Module.RoleBindings.AddDefaulted_GetRef();
				RoleBinding.SlotName = FName(TEXT("Module"));
				RoleBinding.RoleName = RoleT157Module;

				FCirrovaGraphEdge& Edge = Asset->ModuleGraph.Edges.AddDefaulted_GetRef();
				Edge.StableId = 15711;
				Edge.Source.NodeId = 15710;
				Edge.Source.Port = CirrovaModuleGraph::SourcePort;
				Edge.Target.NodeId = 157;
				Edge.Target.Port = FName(TEXT("Trigger"));
			}
			for (const FCirrovaGraphModule& Module : Asset->ModuleGraph.Modules)
			{
				if (Module.TypeId == FName(TEXT("Wheel")))
				{
					FrontLeftStableId = Module.StableId;
					break;
				}
			}

			{
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
					CirrovaAuthoring::CaptureDefinitionSnapshot(Asset);
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation Validation =
					CirrovaAuthoring::ValidateDefinitionForEditor(Snapshot);
				AddCheck(!Validation.HasErrors(), FString::Printf(
					TEXT("T157 角色契约定义编辑器校验失败（%d 条诊断）"),
					Validation.Diagnostics.Num()));
				AddMetric(TEXT("t157_editor_diagnostic_count"), Validation.Diagnostics.Num());
			}

			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				FailAndCleanup(TEXT("T157 缺少测试世界"));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			if (!Harness.SpawnGround(Ground))
			{
				FailAndCleanup(TEXT("T157 地面创建失败"));
				return;
			}
			const FCirrovaTestDefinitionActorSetup Setup = MakeDefinitionActorSetup(Asset, false);
			const FTransform VehicleTransform = Harness.MakeVehicleOnGround(Ground, 0.02f);
			ACirrovaTestDefinitionActorA* Actor =
				SpawnDefinitionActor(World, VehicleTransform, Setup);
			if (!Actor)
			{
				FailAndCleanup(TEXT("T157 定义夹具 Actor 创建失败"));
				return;
			}
			OwnedActor = Actor;
			UCirrovaVehicleComponent* Component = Actor->GetVehicleComponent();
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T157 夹具组件缺失"));
				return;
			}
			{
				const TArray<FCirrovaDefinitionDiagnostic> ValidateDiags =
					Component->ValidateVehicleDefinition(Asset);
				AddCheck(CountDefinitionErrors(ValidateDiags) == 0, FString::Printf(
					TEXT("T157 实例定义校验存在 %d 条 Error"),
					CountDefinitionErrors(ValidateDiags)));
				Component->AddInput(FName(TEXT("T157Channel")), ECirrovaChannelType::Float);
				TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
				const bool bApplied = Component->TryApplyVehicleDefinition(Asset, ApplyDiags);
				AddCheck(
					bApplied && CountDefinitionErrors(ApplyDiags) == 0,
					TEXT("T157 定义应用失败：")
						+ (ApplyDiags.IsEmpty() ? FString(TEXT("无诊断")) : ApplyDiags[0].Message)
				);
			}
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
				FailAndCleanup(TEXT("T157 测试夹具 Actor 或组件丢失"));
				return;
			}
			const float PhaseTime = Elapsed - PhaseStartElapsed;

			if (Phase == EPhase::WaitReady)
			{
				if (Component->GetWheelStableId(0) == -1
					|| Component->GetAppliedModuleRevision() <= 0
					|| Component->GetConfirmedModuleRevision() <= 0
					|| Harness.GetRegisteredVehicleCount() < 1)
				{
					if (PhaseTime > 6.0f) { FailAndCleanup(TEXT("T157 物理布局或模块修订未就绪")); }
					return;
				}
				FCirrovaRoleHandle Handle;
				const ECirrovaRoleQueryResult ResolveResult =
					Component->ResolveWheelRole(FName(TEXT("FrontLeft")), Handle);
				FCirrovaWheelRoleSample RawSample;
				const ECirrovaRoleQueryResult RawResult = ResolveResult == ECirrovaRoleQueryResult::HandleResolved
					? Component->ReadWheelRoleRaw(Handle, RawSample)
					: ResolveResult;
				if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved
					|| RawResult != ECirrovaRoleQueryResult::SampleValid)
				{
					if (PhaseTime > 5.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T157 车轮角色句柄/原始样本未就绪（resolve=%d raw=%d）"),
							static_cast<int32>(ResolveResult),
							static_cast<int32>(RawResult)));
					}
					return;
				}

				FCirrovaEffectiveRoleBinding RoleBinding;
				AddCheck(
					Component->TryGetEffectiveRoleBinding(FName(TEXT("Chassis")), RoleBinding)
						&& RoleBinding.RoleType == ECirrovaRoleType::Chassis
						&& RoleBinding.Binding.ProviderKind == ECirrovaRoleProviderKind::Module
						&& RoleBinding.Binding.StableId == 1,
					TEXT("T157 Chassis 模块角色派生错误"));
				AddCheck(
					Component->TryGetEffectiveRoleBinding(FName(TEXT("Engine")), RoleBinding)
						&& RoleBinding.RoleType == ECirrovaRoleType::Engine
						&& RoleBinding.Binding.ProviderKind == ECirrovaRoleProviderKind::Module
						&& RoleBinding.Binding.StableId == 2,
					TEXT("T157 Engine 模块角色派生错误"));
				AddCheck(
					Component->TryGetEffectiveRoleBinding(FName(TEXT("Axle")), RoleBinding)
						&& RoleBinding.RoleType == ECirrovaRoleType::Shaft
						&& RoleBinding.Binding.ProviderKind == ECirrovaRoleProviderKind::Module
						&& RoleBinding.Binding.StableId == 3,
					TEXT("T157 Axle 传动轴模块角色派生错误"));
				AddCheck(
					Component->TryGetEffectiveRoleBinding(FName(TEXT("FrontLeft")), RoleBinding)
						&& RoleBinding.RoleType == ECirrovaRoleType::Wheel
						&& RoleBinding.Binding.ProviderKind == ECirrovaRoleProviderKind::Wheel
						&& RoleBinding.Binding.StableId == FrontLeftStableId,
					TEXT("T157 FrontLeft 车轮角色派生错误"));
				AddCheck(
					Component->TryGetEffectiveRoleBinding(RoleT157Module, RoleBinding)
						&& RoleBinding.RoleType == ECirrovaRoleType::Module
						&& RoleBinding.Binding.ProviderKind == ECirrovaRoleProviderKind::Module
						&& RoleBinding.Binding.StableId == 157,
					TEXT("T157 模块角色槽派生错误"));

				FCirrovaRoleFieldSample TravelSample;
				const ECirrovaRoleQueryResult TravelResult =
					Component->ReadRoleField(FName(TEXT("FrontLeft")), FName(TEXT("Travel")), TravelSample);
				AddCheck(
					TravelResult == ECirrovaRoleQueryResult::SampleValid
						&& TravelSample.bValid
						&& TravelSample.VehicleGeneration > 0
						&& TravelSample.RoleName == FName(TEXT("FrontLeft"))
						&& TravelSample.FieldName == FName(TEXT("Travel")),
					FString::Printf(
						TEXT("T157 车轮角色字段读取失败（result=%d valid=%d gen=%d）"),
						static_cast<int32>(TravelResult),
						TravelSample.bValid ? 1 : 0,
						TravelSample.VehicleGeneration)
				);
				AddMetric(TEXT("t157_front_left_travel_m"), TravelSample.FloatValue);

				FCirrovaRoleFieldSample UnknownSample;
				const ECirrovaRoleQueryResult UnknownResult = Component->ReadRoleField(
					FName(TEXT("T157UnknownRole")), FName(TEXT("Travel")), UnknownSample);
				AddCheck(
					UnknownResult == ECirrovaRoleQueryResult::RoleNotDeclared,
					FString::Printf(TEXT("T157 未知角色返回 %d 而非 RoleNotDeclared"),
						static_cast<int32>(UnknownResult))
				);

				FCirrovaRoleFieldSample ModuleSample;
				const ECirrovaRoleQueryResult ModuleResult = Component->ReadRoleField(
					RoleT157Module, FName(TEXT("ThrustN")), ModuleSample);
				AddCheck(
					ModuleResult == ECirrovaRoleQueryResult::SampleValid
						|| ModuleResult == ECirrovaRoleQueryResult::PendingSample,
					FString::Printf(TEXT("T157 模块提供者角色返回非法状态 %d"),
						static_cast<int32>(ModuleResult))
				);
				AddCheck(
					ModuleSample.RoleName == RoleT157Module
						&& ModuleSample.FieldName == FName(TEXT("ThrustN"))
						&& ModuleSample.VehicleGeneration > 0,
					TEXT("T157 模块提供者字段样本身份字段未填充"));
				AddMetric(TEXT("t157_module_role_initial_result"), static_cast<double>(ModuleResult));

				Component->SetInputAxis1D(FName(TEXT("T157Channel")), 1.0f);
				Phase = EPhase::WaitModuleSample;
				PhaseStartElapsed = Elapsed;
				return;
			}

			if (Phase == EPhase::WaitModuleSample)
			{
				FCirrovaRoleFieldSample Sample;
				const ECirrovaRoleQueryResult QueryResult = Component->ReadRoleField(
					RoleT157Module, FName(TEXT("ThrustN")), Sample);
				if (QueryResult != ECirrovaRoleQueryResult::SampleValid
					|| !Sample.bValid
					|| !FMath::IsNearlyEqual(Sample.FloatValue, 50.0f, 1.0f))
				{
					if (PhaseTime > 5.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T157 模块提供者角色样本未达 50（result=%d value=%.3f）"),
							static_cast<int32>(QueryResult),
							Sample.FloatValue));
					}
					return;
				}
				AddCheck(Sample.VehicleGeneration > 0, TEXT("T157 模块样本车辆代次无效"));
				AddCheck(
					Sample.RoleName == RoleT157Module
						&& Sample.FieldName == FName(TEXT("ThrustN")),
					TEXT("T157 模块样本身份字段错误"));
				AddMetric(TEXT("t157_module_role_thrust_n"), Sample.FloatValue);

				FCirrovaRoleFieldSample OmegaSample;
				const ECirrovaRoleQueryResult OmegaResult = Component->ReadRoleField(
					RoleT157Module, FName(TEXT("OmegaRadPerSec")), OmegaSample);
				AddCheck(
					OmegaResult == ECirrovaRoleQueryResult::PendingSample,
					FString::Printf(TEXT("T157 模块无轴输出字段应返回 PendingSample，实际 %d"),
						static_cast<int32>(OmegaResult))
				);
				AddCheck(
					OmegaSample.RoleName == RoleT157Module
						&& OmegaSample.FieldName == FName(TEXT("OmegaRadPerSec"))
						&& OmegaSample.VehicleGeneration > 0,
					TEXT("T157 PendingSample 身份字段未填充"));

				const TArray<FCirrovaRoleProviderBinding> SavedBindings = Component->RoleProviderBindings;
				FCirrovaRoleProviderBinding BadBinding;
				BadBinding.RoleName = RoleT157Module;
				BadBinding.ProviderKind = ECirrovaRoleProviderKind::Module;
				BadBinding.StableId = 999999;
				Component->RoleProviderBindings.Add(BadBinding);
				const TArray<FCirrovaDefinitionDiagnostic> BadDiags =
					Component->ValidateVehicleDefinition(VehicleDefinition.Get());
				Component->RoleProviderBindings = SavedBindings;
				bool bHasMissingTarget = false;
				for (const FCirrovaDefinitionDiagnostic& Diagnostic : BadDiags)
				{
					if (!Diagnostic.IsError()) { continue; }
					if (Diagnostic.Code != FName(TEXT("Definition.ModuleProviderTargetMissing"))) { continue; }
					if (Diagnostic.RoleName != RoleT157Module) { continue; }
					if (Diagnostic.ProviderKind != ECirrovaRoleProviderKind::Module) { continue; }
					if (Diagnostic.ProviderStableId != 999999) { continue; }
					bHasMissingTarget = true;
					break;
				}
				AddCheck(
					bHasMissingTarget,
					TEXT("T157 不存在的模块提供者目标缺少 Definition.ModuleProviderTargetMissing"));
				CompleteAndCleanup(
					TEXT("T157 角色契约扩展、Wheel/Module 提供者只读观测与提供者诊断验证通过"));
			}
		}
	};

#pragma endregion

#pragma region T158 Authoring Snapshot and Session Operations

	class FT158AuthoringSessionScenario final : public FCirrovaTestScenario
	{
	public:
		FT158AuthoringSessionScenario() : FCirrovaTestScenario(TEXT("T158"), 25.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			FRegisteredModuleDefinitions RegisteredDefinitions;
			UCirrovaModuleDefinition* T158Definition =
				NewObject<UCirrovaModuleDefinition>(GetTransientPackage());
			if (!T158Definition)
			{
				Fail(TEXT("T158 模块定义对象创建失败"));
				return;
			}
			T158Definition->TypeId = ModuleT158Def;
			T158Definition->DisplayName = FText::FromString(TEXT("T158 定义"));
			T158Definition->Category = ECirrovaModuleCategory::GameplayDevice;
			T158Definition->ExecutorId = NAME_None;
			T158Definition->GraphTypeId = 990158;
			T158Definition->Parameters.Add(
				MakeFloatParameterSchema(FName(TEXT("Gain")), 1.0f, 0.0f, 10.0f));
			{
				FCirrovaModuleRoleSlotDefinition& Slot = T158Definition->RoleSlots.AddDefaulted_GetRef();
				Slot.SlotName = FName(TEXT("Signal"));
				Slot.RoleType = ECirrovaRoleType::Signal;
				Slot.DisplayName = FText::FromString(TEXT("信号角色"));
				Slot.Description = FText::FromString(TEXT("T158 测试角色槽"));
			}
			{
				FCirrovaModuleBehaviorDefault& Behavior =
					T158Definition->DefaultBehaviors.AddDefaulted_GetRef();
				Behavior.BehaviorId = FName(TEXT("M"));
				Behavior.BehaviorClass = TSoftClassPtr<UCirrovaGameplayBehavior>(
					UT154MarkerBehavior::StaticClass());
				Behavior.Order = 0;
				Behavior.bEnabledByDefault = true;
				Behavior.bRequiresPhysicsModule = false;
			}
			RegisteredDefinitions.Register(T158Definition);
			{
				FCirrovaResolvedModuleDefinition Resolved;
				FString ResolveError;
				const bool bResolved = FCirrovaModuleCatalog::Get().ResolveByTypeId(
					ModuleT158Def, Resolved, &ResolveError);
				AddCheck(bResolved, TEXT("T158 瞬态定义目录解析失败：") + ResolveError);
				if (bResolved)
				{
					AddCheck(Resolved.Parameters.Num() == 1, TEXT("T158 瞬态定义参数数量错误"));
					AddCheck(Resolved.Behaviors.Num() == 1, TEXT("T158 瞬态定义默认行为数量错误"));
					AddCheck(!Resolved.bHasPhysicsExecutor, TEXT("T158 瞬态定义应为纯 GT 模块"));
				}
			}

			TStrongObjectPtr<UCirrovaVehicleDefinition> BaseDefinition(
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage()));
			if (!BaseDefinition.IsValid())
			{
				Fail(TEXT("T158 默认定义资产创建失败"));
				return;
			}
			CirrovaAuthoring::FCirrovaAuthoringSession Session;
			Session.InitializeFromDefinition(BaseDefinition.Get());

			// 1) 输入契约、源与重命名同步。
			AddCheck(
				Session.AddInputContractEntry(MakeInputContractEntry(
					FName(TEXT("T158Custom")),
					ECirrovaInputContractValueType::Float,
					0.0f,
					1.0f,
					0.0f)),
				TEXT("T158 添加自定义输入契约条目失败"));
			int64 SourceId = 0;
			AddCheck(
				Session.CreateSource(FName(TEXT("T158Custom")), 1581, &SourceId) && SourceId == 1581,
				TEXT("T158 创建模块控制源失败"));
			AddCheck(
				Session.RenameInputContractEntry(
					FName(TEXT("T158Custom")), FName(TEXT("T158Renamed"))),
				TEXT("T158 RenameInputContractEntry 失败"));
			{
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot RenamedSnapshot =
					Session.GetWorkingSnapshot();
				const FCirrovaGraphSource* Source = RenamedSnapshot.ModuleGraph.Sources.FindByPredicate(
					[SourceId](const FCirrovaGraphSource& Entry)
					{
						return Entry.StableId == SourceId;
					});
				const bool bContractRenamed = RenamedSnapshot.InputContract.ContainsByPredicate(
					[](const FCirrovaInputContractEntry& Entry)
					{
						return Entry.Name == FName(TEXT("T158Renamed"));
					});
				const bool bOldContractGone = !RenamedSnapshot.InputContract.ContainsByPredicate(
					[](const FCirrovaInputContractEntry& Entry)
					{
						return Entry.Name == FName(TEXT("T158Custom"));
					});
				AddCheck(
					Source && Source->Channel == FName(TEXT("T158Renamed")),
					TEXT("T158 契约重命名未同步模块图 Source 通道"));
				AddCheck(
					bContractRenamed && bOldContractGone
						&& RenamedSnapshot.InputContract.Num() == BaseDefinition->InputContract.Num() + 1,
					TEXT("T158 契约重命名未更新输入契约条目"));
			}
			{
				const TArray<FCirrovaInputContractEntry> DuplicateContracts = {
					MakeInputContractEntry(
						FName(TEXT("DupName")),
						ECirrovaInputContractValueType::Float,
						0.0f,
						1.0f,
						0.0f),
					MakeInputContractEntry(
						FName(TEXT("DupName")),
						ECirrovaInputContractValueType::Float,
						0.0f,
						1.0f,
						0.0f),
				};
				const bool bDuplicateRejected = !Session.SetInputContract(DuplicateContracts);
				AddCheck(
					bDuplicateRejected
						&& !Session.GetLastDiagnostics().IsEmpty()
						&& HasAuthoringDiagnosticCode(
							Session.GetLastDiagnostics(),
							FName(TEXT("InputContract.DuplicateName"))),
					TEXT("T158 重复契约名未被拒绝或缺少 InputContract.DuplicateName"));
				AddCheck(
					Session.GetSnapshot().InputContract.Num() == BaseDefinition->InputContract.Num() + 1,
					TEXT("T158 非法 SetInputContract 修改了会话快照"));
			}

			// 2) 模块定义引用、类型化参数与覆盖操作。
			int64 ModuleId = 0;
			AddCheck(
				Session.CreateModule(
					ModuleT158Def, 1580, FTransform::Identity, &ModuleId)
					&& ModuleId == 1580,
				TEXT("T158 创建模块节点失败"));
			AddCheck(
				Session.SetModuleNodeDefinition(1580, FCirrovaModuleDefinitionRef()),
				TEXT("T158 SetModuleNodeDefinition 空引用失败"));
			{
				FCirrovaModuleDefinitionRef MissingRef;
				MissingRef.AssetPath = FSoftObjectPath(
					TEXT("/Game/T158/NoSuchDefinition.NoSuchDefinition"));
				AddCheck(
					!Session.SetModuleNodeDefinition(1580, MissingRef)
						&& !Session.GetLastDiagnostics().IsEmpty(),
					TEXT("T158 不存在的定义引用未被拒绝"));
			}
			AddCheck(
				Session.SetModuleTypedParameter(
					1580, FName(TEXT("Gain")), FCirrovaParameterValue::MakeFloat(5.0f)),
				TEXT("T158 SetModuleTypedParameter 合法值失败"));
			AddCheck(
				!Session.SetModuleTypedParameter(
					1580, FName(TEXT("Gain")), FCirrovaParameterValue::MakeFloat(99.0f))
					&& !Session.GetLastDiagnostics().IsEmpty(),
				TEXT("T158 SetModuleTypedParameter 越界值未被拒绝"));
			AddCheck(
				!Session.SetModuleTypedParameter(
					1580, FName(TEXT("Gain")), FCirrovaParameterValue::MakeInt(5))
					&& !Session.GetLastDiagnostics().IsEmpty(),
				TEXT("T158 SetModuleTypedParameter 类型不匹配未被拒绝"));
			{
				const FCirrovaGraphModule* Module =
					Session.GetSnapshot().ModuleGraph.Modules.FindByPredicate(
						[](const FCirrovaGraphModule& Candidate)
						{
							return Candidate.StableId == 1580;
						});
				const FCirrovaParameterValue* Gain =
					Module ? Module->Parameters.Find(FName(TEXT("Gain"))) : nullptr;
				AddCheck(
					Gain && Gain->Equals(FCirrovaParameterValue::MakeFloat(5.0f)),
					TEXT("T158 SetModuleTypedParameter 未写入 Gain=5"));
			}

			FCirrovaModuleBehaviorOverride BehaviorOverride;
			BehaviorOverride.BehaviorId = FName(TEXT("M"));
			BehaviorOverride.bOverrideEnabled = true;
			BehaviorOverride.bEnabledOverride = false;
			AddCheck(
				Session.SetModuleBehaviorOverride(1580, BehaviorOverride),
				TEXT("T158 SetModuleBehaviorOverride 失败"));
			{
				const FCirrovaModuleNodeOverride* Override =
					Session.GetSnapshot().ModuleNodeOverrides.FindByPredicate(
						[](const FCirrovaModuleNodeOverride& Entry)
						{
							return Entry.ModuleStableId == 1580;
						});
				AddCheck(
					Override && Override->BehaviorOverrides.Num() == 1
						&& Override->BehaviorOverrides[0].BehaviorId == FName(TEXT("M"))
						&& !Override->BehaviorOverrides[0].bEnabledOverride,
					TEXT("T158 SetModuleBehaviorOverride 未写入节点覆盖"));
			}
			AddCheck(
				Session.RemoveModuleBehaviorOverride(1580, FName(TEXT("M"))),
				TEXT("T158 RemoveModuleBehaviorOverride 失败"));
			{
				const FCirrovaModuleNodeOverride* Override =
					Session.GetSnapshot().ModuleNodeOverrides.FindByPredicate(
						[](const FCirrovaModuleNodeOverride& Entry)
						{
							return Entry.ModuleStableId == 1580;
						});
				const bool bStillHasBehavior = Override && Override->BehaviorOverrides.ContainsByPredicate(
					[](const FCirrovaModuleBehaviorOverride& Entry)
					{
						return Entry.BehaviorId == FName(TEXT("M"));
					});
				AddCheck(!bStillHasBehavior, TEXT("T158 RemoveModuleBehaviorOverride 未移除行为覆盖"));
			}

			FCirrovaPresentationRuleOverride PresentationOverride;
			PresentationOverride.RuleId = FName(TEXT("R"));
			PresentationOverride.bOverrideEnabled = true;
			PresentationOverride.bEnabledOverride = true;
			PresentationOverride.bOverrideSourceKey = true;
			PresentationOverride.SourceKeyOverride = FName(TEXT("X"));
			PresentationOverride.bOverrideSemantic = true;
			PresentationOverride.SemanticOverride =
				ECirrovaPresentationSemantic::TranslateAlongAxis;
			PresentationOverride.bOverrideScale = true;
			PresentationOverride.Scale = 2.0f;
			PresentationOverride.bOverrideOffset = true;
			PresentationOverride.Offset = 0.5f;
			PresentationOverride.bAddIfMissing = true;
			AddCheck(
				Session.SetModulePresentationOverride(1580, PresentationOverride),
				TEXT("T158 SetModulePresentationOverride 失败"));
			AddCheck(
				Session.RemoveModulePresentationOverride(1580, FName(TEXT("R"))),
				TEXT("T158 RemoveModulePresentationOverride 失败"));
			AddCheck(
				Session.SetModulePresentationOverride(1580, PresentationOverride),
				TEXT("T158 重新设置表现覆盖失败"));
			AddCheck(
				Session.SetModuleBehaviorOverride(1580, BehaviorOverride),
				TEXT("T158 重新设置行为覆盖失败"));

			// 模块角色槽绑定编辑与校验。
			AddCheck(
				Session.SetModuleRoleName(1580, FName(TEXT("Signal")), FName(TEXT("T158Role"))),
				TEXT("T158 SetModuleRoleName 失败：")
					+ CirrovaAuthoring::Diagnostics::JoinText(Session.GetLastDiagnostics()));
			{
				const FCirrovaGraphModule* Module =
					Session.GetSnapshot().ModuleGraph.Modules.FindByPredicate(
						[](const FCirrovaGraphModule& Candidate)
						{
							return Candidate.StableId == 1580;
						});
				const FCirrovaModuleRoleBinding* RoleBinding =
					Module ? Module->RoleBindings.FindByPredicate(
						[](const FCirrovaModuleRoleBinding& Binding)
						{
							return Binding.SlotName == FName(TEXT("Signal"));
						})
					: nullptr;
				AddCheck(
					RoleBinding && RoleBinding->RoleName == FName(TEXT("T158Role")),
					TEXT("T158 SetModuleRoleName 未写入角色绑定"));
			}
			AddCheck(
				!Session.SetModuleRoleName(1580, FName(TEXT("NoSuchSlot")), FName(TEXT("BadRole")))
					&& !Session.GetLastDiagnostics().IsEmpty(),
				TEXT("T158 未知角色槽未被拒绝"));
			AddCheck(
				!Session.SetModuleRoleName(1580, FName(TEXT("Signal")), FName(TEXT("Bad Role")))
					&& !Session.GetLastDiagnostics().IsEmpty(),
				TEXT("T158 非法角色名未被拒绝"));
			AddCheck(
				Session.SetModuleRoleName(1580, FName(TEXT("Signal")), NAME_None),
				TEXT("T158 清除模块角色绑定失败"));
			{
				const FCirrovaGraphModule* Module =
					Session.GetSnapshot().ModuleGraph.Modules.FindByPredicate(
						[](const FCirrovaGraphModule& Candidate)
						{
							return Candidate.StableId == 1580;
						});
				AddCheck(
					!Module || !Module->RoleBindings.ContainsByPredicate(
						[](const FCirrovaModuleRoleBinding& Binding)
						{
							return Binding.SlotName == FName(TEXT("Signal"));
						}),
					TEXT("T158 清除角色绑定后仍保留绑定记录"));
			}
			AddCheck(
				Session.SetModuleRoleName(1580, FName(TEXT("Signal")), FName(TEXT("T158Role"))),
				TEXT("T158 重新设置模块角色名失败"));

			const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
				Session.GetWorkingSnapshot();
			const CirrovaAuthoring::FCirrovaDefinitionEditorValidation Validation =
				CirrovaAuthoring::ValidateDefinitionForEditor(Snapshot);
			AddCheck(!Validation.HasErrors(), FString::Printf(
				TEXT("T158 会话快照编辑器校验失败（%d 条诊断）"), Validation.Diagnostics.Num()));
			AddMetric(TEXT("t158_editor_diagnostic_count"), Validation.Diagnostics.Num());

			// 4) 规范文本、JSON 往返与哈希一致。
			{
				FString CanonicalText;
				FString CanonicalError;
				const bool bCanonicalOk = CirrovaAuthoring::SerializeSnapshotCanonical(
					Snapshot, CanonicalText, CanonicalError);
				AddCheck(
					bCanonicalOk && CanonicalText.Contains(TEXT("snapshot_version=3")),
					FString::Printf(
						TEXT("T158 规范快照缺少 snapshot_version=3 或序列化失败：ok=%d err=%s"),
						bCanonicalOk ? 1 : 0,
						*CanonicalError));
			}
			const uint64 OriginalHash = CirrovaAuthoring::ComputeSnapshotHash(Snapshot);
			FString Json;
			FString SaveError;
			const bool bSerialized =
				CirrovaAuthoring::SerializeSnapshotToJson(Snapshot, Json, SaveError);
			AddCheck(bSerialized && !Json.IsEmpty(), TEXT("T158 快照序列化失败：") + SaveError);
			if (bSerialized)
			{
				CirrovaAuthoring::FCirrovaAuthoringSnapshot Reloaded;
				FString LoadError;
				const bool bLoaded =
					CirrovaAuthoring::DeserializeSnapshotFromJson(Json, Reloaded, LoadError);
				AddCheck(bLoaded, TEXT("T158 快照反序列化失败：") + LoadError);
				if (bLoaded)
				{
					const uint64 ReloadedHash = CirrovaAuthoring::ComputeSnapshotHash(Reloaded);
					AddCheck(
						ReloadedHash == OriginalHash && ReloadedHash != 0,
						FString::Printf(
							TEXT("T158 快照往返哈希漂移：before=%llu after=%llu"),
							static_cast<unsigned long long>(OriginalHash),
							static_cast<unsigned long long>(ReloadedHash)));
					const bool bHasRenamedContract = Reloaded.InputContract.ContainsByPredicate(
						[](const FCirrovaInputContractEntry& Entry)
						{
							return Entry.Name == FName(TEXT("T158Renamed"))
								&& Entry.Type == ECirrovaInputContractValueType::Float
								&& FMath::IsNearlyEqual(Entry.DefaultScalar, 0.0f);
						});
					const bool bHasThrottleContract = Reloaded.InputContract.ContainsByPredicate(
						[](const FCirrovaInputContractEntry& Entry)
						{
							return Entry.Name == FName(TEXT("Throttle"))
								&& Entry.Type == ECirrovaInputContractValueType::Float;
						});
					AddCheck(
						Reloaded.InputContract.Num() == Snapshot.InputContract.Num()
							&& bHasRenamedContract && bHasThrottleContract,
						TEXT("T158 快照往返后输入契约内容漂移"));
					{
						const FCirrovaGraphModule* Module =
							Reloaded.ModuleGraph.Modules.FindByPredicate(
								[](const FCirrovaGraphModule& Candidate)
								{
									return Candidate.StableId == 1580;
								});
						const FCirrovaModuleRoleBinding* RoleBinding =
							Module ? Module->RoleBindings.FindByPredicate(
								[](const FCirrovaModuleRoleBinding& Binding)
								{
									return Binding.SlotName == FName(TEXT("Signal"));
								})
								: nullptr;
						AddCheck(
							RoleBinding && RoleBinding->RoleName == FName(TEXT("T158Role")),
							TEXT("T158 快照往返后模块角色绑定漂移"));
					}

					const FCirrovaModuleNodeOverride* Override =
						Reloaded.ModuleNodeOverrides.FindByPredicate(
							[](const FCirrovaModuleNodeOverride& Entry)
							{
								return Entry.ModuleStableId == 1580;
							});
					const FCirrovaModuleBehaviorOverride* Behavior =
						Override ? Override->BehaviorOverrides.FindByPredicate(
							[](const FCirrovaModuleBehaviorOverride& Entry)
							{
								return Entry.BehaviorId == FName(TEXT("M"));
							})
							: nullptr;
					const FCirrovaPresentationRuleOverride* Presentation =
						Override ? Override->PresentationOverrides.FindByPredicate(
							[](const FCirrovaPresentationRuleOverride& Entry)
							{
								return Entry.RuleId == FName(TEXT("R"));
							})
							: nullptr;
					AddCheck(
						Override && Override->ModuleStableId == 1580,
						TEXT("T158 快照往返后缺少模块节点覆盖"));
					AddCheck(
						Behavior && !Behavior->bEnabledOverride,
						TEXT("T158 快照往返后行为覆盖漂移"));
					AddCheck(
						Presentation
							&& Presentation->bAddIfMissing
							&& Presentation->bOverrideSourceKey
							&& Presentation->SourceKeyOverride == FName(TEXT("X"))
							&& Presentation->bOverrideSemantic
							&& Presentation->SemanticOverride
								== ECirrovaPresentationSemantic::TranslateAlongAxis
							&& Presentation->bOverrideScale
							&& FMath::IsNearlyEqual(Presentation->Scale, 2.0f)
							&& Presentation->bOverrideOffset
							&& FMath::IsNearlyEqual(Presentation->Offset, 0.5f),
						TEXT("T158 快照往返后表现覆盖漂移"));

					const FCirrovaGraphSource* Source = Reloaded.ModuleGraph.Sources.FindByPredicate(
						[SourceId](const FCirrovaGraphSource& Entry)
						{
							return Entry.StableId == SourceId;
						});
					AddCheck(
						Source && Source->Channel == FName(TEXT("T158Renamed")),
						TEXT("T158 快照往返后模块图源通道漂移"));

					const CirrovaAuthoring::FCirrovaDefinitionEditorValidation ReloadedValidation =
						CirrovaAuthoring::ValidateDefinitionForEditor(Reloaded);
					AddCheck(
						!ReloadedValidation.HasErrors(),
						TEXT("T158 快照往返后定义编辑器校验失败"));

					UCirrovaVehicleDefinition* Applied =
						NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
					CirrovaAuthoring::ApplySnapshotToDefinition(Reloaded, Applied);
					AddCheck(
						CirrovaAuthoring::ComputeSnapshotHash(
							CirrovaAuthoring::CaptureDefinitionSnapshot(Applied)) == OriginalHash,
						TEXT("T158 应用重载快照后资产快照哈希漂移"));
					AddMetric(TEXT("t158_snapshot_bytes"), Json.Len());
					AddMetric(TEXT("t158_snapshot_hash"), static_cast<double>(ReloadedHash));
				}
			}

			RegisteredDefinitions.UnregisterAll();
			Complete(TEXT("T158 编写层会话操作、输入契约/覆盖与快照 JSON 往返验证通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T166 Node Definition Override in Authoring Validation and Suggestions

	class FT166NodeDefinitionOverrideScenario final : public FCirrovaTestScenario
	{
	public:
		FT166NodeDefinitionOverrideScenario() : FCirrovaTestScenario(TEXT("T166"), 10.0f) {}

	private:
		static constexpr int64 ModuleStableId = 10;
		static constexpr int64 SourceStableId = 101;
		static constexpr int64 BrakeSourceStableId = 102;

		void OnBegin(FCirrovaTestHarness&) override
		{
			FRegisteredModuleDefinitions RegisteredDefinitions;
			UCirrovaModuleDefinition* Base = NewObject<UCirrovaModuleDefinition>(GetTransientPackage());
			if (!Base)
			{
				Fail(TEXT("T166 基础模块定义创建失败"));
				return;
			}
			Base->TypeId = FName(TEXT("T166Module"));
			Base->DisplayName = FText::FromString(TEXT("T166 基础定义"));
			Base->Category = ECirrovaModuleCategory::GameplayDevice;
			Base->ExecutionClass = ECirrovaModuleExecutionClass::Effector;
			Base->GraphTypeId = 991165;
			Base->ExecutorId = NAME_None;
			{
				FCirrovaDefinitionParameterSchema Gain;
				Gain.Name = FName(TEXT("Gain"));
				Gain.Type = ECirrovaParameterValueType::Float;
				Gain.DefaultValue = FCirrovaParameterValue::MakeFloat(0.5f);
				Gain.MinValue = FCirrovaParameterValue::MakeFloat(0.0f);
				Gain.MaxValue = FCirrovaParameterValue::MakeFloat(1.0f);
				Base->Parameters.Add(MoveTemp(Gain));
			}
			RegisteredDefinitions.Register(Base);

			CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot;
			Snapshot.ModuleGraph.AssemblyId = 16601;
			{
				FCirrovaGraphSource& Source = Snapshot.ModuleGraph.Sources.AddDefaulted_GetRef();
				Source.StableId = SourceStableId;
				Source.Channel = FName(TEXT("Throttle"));
				FCirrovaGraphSource& Brake = Snapshot.ModuleGraph.Sources.AddDefaulted_GetRef();
				Brake.StableId = BrakeSourceStableId;
				Brake.Channel = FName(TEXT("Brake"));
			}
			{
				FCirrovaGraphModule& Chassis = Snapshot.ModuleGraph.Modules.AddDefaulted_GetRef();
				Chassis.StableId = 1;
				Chassis.TypeId = FName(TEXT("Chassis"));
				FCirrovaModuleRoleBinding& ChassisRole = Chassis.RoleBindings.AddDefaulted_GetRef();
				ChassisRole.SlotName = FName(TEXT("Chassis"));
				ChassisRole.RoleName = FName(TEXT("Chassis"));

				FCirrovaGraphModule& Engine = Snapshot.ModuleGraph.Modules.AddDefaulted_GetRef();
				Engine.StableId = 1001;
				Engine.TypeId = FName(TEXT("Engine"));
				Engine.Parameters.Add(FName(TEXT("EngineMaxTorque")), FCirrovaParameterValue::MakeFloat(300.0f));
				Engine.Parameters.Add(FName(TEXT("EngineMaxAngularVelocity")), FCirrovaParameterValue::MakeFloat(300.0f));
				Engine.Parameters.Add(FName(TEXT("EngineInertia")), FCirrovaParameterValue::MakeFloat(0.25f));

				FCirrovaGraphModule& Axle = Snapshot.ModuleGraph.Modules.AddDefaulted_GetRef();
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
					FCirrovaGraphModule& Wheel = Snapshot.ModuleGraph.Modules.AddDefaulted_GetRef();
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

				FCirrovaGraphModule& Module = Snapshot.ModuleGraph.Modules.AddDefaulted_GetRef();
				Module.StableId = ModuleStableId;
				Module.TypeId = FName(TEXT("T166Module"));
				Module.LocalTransform = FTransform::Identity;
				Module.Parameters.Add(FName(TEXT("Gain")), FCirrovaParameterValue::MakeFloat(5.0f));
			}
			{
				int64 EdgeId = 16601;
				const auto AddEdge = [&Snapshot](const int64 Id, const int64 SourceId, const FName SourcePort, const int64 TargetId, const FName TargetPort)
				{
					FCirrovaGraphEdge& Edge = Snapshot.ModuleGraph.Edges.AddDefaulted_GetRef();
					Edge.StableId = Id;
					Edge.Source.NodeId = SourceId;
					Edge.Source.Port = SourcePort;
					Edge.Target.NodeId = TargetId;
					Edge.Target.Port = TargetPort;
				};
				AddEdge(EdgeId++, 1, FName(TEXT("Body")), 1001, FName(TEXT("Mount")));
				AddEdge(EdgeId++, 1, FName(TEXT("Body")), 2001, FName(TEXT("Mount")));
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					AddEdge(EdgeId++, 1, FName(TEXT("Body")), 3001 + WheelIndex, FName(TEXT("Mount")));
				}
				AddEdge(EdgeId++, 1001, FName(TEXT("Shaft")), 2001, FName(TEXT("In")));
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					AddEdge(EdgeId++, 2001, FName(TEXT("Out")), 3001 + WheelIndex, FName(TEXT("Shaft")));
				}
				AddEdge(EdgeId++, SourceStableId, CirrovaModuleGraph::SourcePort, 1001, FName(TEXT("Throttle")));
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					AddEdge(EdgeId++, BrakeSourceStableId, CirrovaModuleGraph::SourcePort, 3001 + WheelIndex, FName(TEXT("Brake")));
				}

			}
			Snapshot.InputContract.Add(MakeInputContractEntry(
				FName(TEXT("Throttle")), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f));
			Snapshot.InputContract.Add(MakeInputContractEntry(
				FName(TEXT("Brake")), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f));
			FCirrovaModuleNodeOverride& Override = Snapshot.ModuleNodeOverrides.AddDefaulted_GetRef();
			Override.ModuleStableId = ModuleStableId;
			Override.Definition.ClassPath = FSoftClassPath(UTestOverrideModuleDefinition::StaticClass());

			const CirrovaAuthoring::FCirrovaModuleGraphValidationResult BaseValidation =
				CirrovaAuthoring::ValidateModuleGraphForHost(Snapshot.ModuleGraph);
			AddCheck(
				!BaseValidation.bValid,
				TEXT("T166 未应用节点定义覆盖时校验应失败"));

			const CirrovaAuthoring::FCirrovaModuleGraphValidationResult OverrideValidation =
				CirrovaAuthoring::ValidateModuleGraphForHost(
					Snapshot.ModuleGraph, Snapshot.ModuleNodeOverrides);
			AddCheck(
				OverrideValidation.bValid && !OverrideValidation.HasErrors(),
				TEXT("T166 节点定义覆盖校验失败：")
					+ CirrovaAuthoring::Diagnostics::JoinText(OverrideValidation.Diagnostics, TEXT("；")));

			const CirrovaAuthoring::FCirrovaDefinitionEditorValidation EditorValidation =
				CirrovaAuthoring::ValidateDefinitionForEditor(Snapshot);
			AddCheck(
				!EditorValidation.HasErrors(),
				TEXT("T166 节点定义覆盖编辑器校验失败：")
					+ CirrovaAuthoring::Diagnostics::JoinText(EditorValidation.Diagnostics, TEXT("；")));

			const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> WithOverride =
				CirrovaAuthoring::SuggestModuleConnections(
					Snapshot.ModuleGraph, SourceStableId, CirrovaModuleGraph::SourcePort, Snapshot.ModuleNodeOverrides);
			const bool bOverrideSuggestsTrigger = WithOverride.ContainsByPredicate(
				[](const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion)
				{
					return Suggestion.TargetNodeId == ModuleStableId
						&& Suggestion.TargetPort == FName(TEXT("Trigger"))
						&& Suggestion.bValid;
				});
			AddCheck(bOverrideSuggestsTrigger, TEXT("T166 节点定义覆盖未产生 Trigger 端口连接建议"));

			const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> WithoutOverride =
				CirrovaAuthoring::SuggestModuleConnections(
					Snapshot.ModuleGraph, SourceStableId, CirrovaModuleGraph::SourcePort);
			const bool bBaseSuggestsTrigger = WithoutOverride.ContainsByPredicate(
				[](const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion)
				{
					return Suggestion.TargetNodeId == ModuleStableId
						&& Suggestion.TargetPort == FName(TEXT("Trigger"));
				});
			AddCheck(!bBaseSuggestsTrigger, TEXT("T166 未应用覆盖时不应产生 Trigger 连接建议"));

			CirrovaAuthoring::FCirrovaPreCookInput CookInput;
			CookInput.Snapshot = Snapshot;
			CookInput.AssetPath = TEXT("/Game/Test/T166Override");
			const CirrovaAuthoring::FCirrovaPreCookReport CookReport =
				CirrovaAuthoring::ValidateSnapshotForCook(CookInput);
			AddCheck(
				CookReport.bPassed,
				TEXT("T166 节点定义覆盖 Cook 前校验失败：")
					+ CirrovaAuthoring::Diagnostics::JoinText(CookReport.Diagnostics, TEXT("；")));

			RegisteredDefinitions.UnregisterAll();
			Complete(TEXT("T166 节点级定义覆盖在编写层校验、连接建议与 Cook 校验中生效验证通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateModuleDefinitionScenario(const FString& Name)
{
	if (Name == TEXT("T154")) { return MakeUnique<FT154ModuleDefinitionScenario>(); }
	if (Name == TEXT("T155")) { return MakeUnique<FT155BehaviorPresentationScenario>(); }
	if (Name == TEXT("T156")) { return MakeUnique<FT156InputContractScenario>(); }
	if (Name == TEXT("T157")) { return MakeUnique<FT157RoleContractScenario>(); }
	if (Name == TEXT("T158")) { return MakeUnique<FT158AuthoringSessionScenario>(); }
	if (Name == TEXT("T166")) { return MakeUnique<FT166NodeDefinitionOverrideScenario>(); }
	return nullptr;
}
