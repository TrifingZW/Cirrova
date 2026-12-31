#include "CirrovaTestScenarios.h"

#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaTestModuleBehaviorFixtures.h"
#include "CirrovaTestPresentationHandlerFixtures.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
#pragma region Common Helpers

	const FName ModuleT162Handler(TEXT("T162HandlerMod"));
	const FName ModuleT162Plain(TEXT("T162PlainMod"));
	const FName BehaviorT162Marker(TEXT("T162Marker"));
	constexpr int64 ModuleStableIdT162Handler = 1620;
	constexpr int64 ModuleStableIdT162Plain = 1621;

	const FName ModuleT163(TEXT("T163Mod"));
	const FName ModuleT163Other(TEXT("T163OtherMod"));
	const FName BehaviorT163Marker(TEXT("T163Marker"));
	constexpr int64 ModuleStableIdT163 = 1630;

	const FName HotUpdateFailureCode(TEXT("Definition.ModuleDefinitionHotUpdateFailed"));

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
				});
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

	bool HasDefinitionDiagnosticCode(
		const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics,
		const FName Code
	)
	{
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Code == Code) { return true; }
		}
		return false;
	}

	FString FirstDefinitionErrorText(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
	{
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError())
			{
				return Diagnostic.Message.IsEmpty()
					? Diagnostic.Code.ToString()
					: Diagnostic.Message;
			}
		}
		return FString(TEXT("无诊断"));
	}

	FCirrovaTestDefinitionActorSetup MakeDefinitionActorSetup(UCirrovaVehicleDefinition* Definition)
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
			Vehicle.bPresentationEnabled = true;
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
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
		if (!Actor) { return nullptr; }
		Actor->Configure(Setup);
		Actor->FinishSpawning(Transform);
		return Actor;
	}

	void AddMarkerBehaviorDefault(UCirrovaModuleDefinition* Definition, FName BehaviorId, const FString& ConfigJson)
	{
		FCirrovaModuleBehaviorDefault& Marker = Definition->DefaultBehaviors.AddDefaulted_GetRef();
		Marker.BehaviorId = BehaviorId;
		Marker.BehaviorClass = TSoftClassPtr<UCirrovaGameplayBehavior>(UT154MarkerBehavior::StaticClass());
		Marker.Order = 0;
		Marker.bEnabledByDefault = true;
		Marker.bRequiresPhysicsModule = false;
		Marker.ConfigJson = ConfigJson;
	}

#pragma endregion

#pragma region T162 Runtime Module Graph Edit Rebuilds Derived Presentation and Behavior State

	class FT162RuntimeModuleRefreshScenario final : public FCirrovaTestScenario
	{
	public:
		FT162RuntimeModuleRefreshScenario() : FCirrovaTestScenario(TEXT("T162"), 45.0f) {}

		~FT162RuntimeModuleRefreshScenario() override
		{
			DestroyOwnedActor();
		}

	private:
		enum class EPhase : uint8
		{
			WaitReady,
			WaitAdded,
			Evaluate,
			WaitRemoved,
		};

		static constexpr int32 HoldFrames = 5;

		FRegisteredModuleDefinitions RegisteredDefinitions;
		TStrongObjectPtr<UCirrovaVehicleDefinition> VehicleDefinition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		TStrongObjectPtr<UTestPresentationHandlerFixture> FixtureRef;
		FCirrovaModuleGraphDocument BaseGraph;
		FCirrovaModuleGraphDocument HandlerGraph;
		EPhase Phase = EPhase::WaitReady;
		float PhaseStartElapsed = 0.0f;
		int32 PhaseFrames = 0;
		int64 ExpectedRevision = 0;
		int32 EvaluateBaseline = 0;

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
			FixtureRef.Reset();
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
			UCirrovaModuleDefinition* HandlerModule = NewObject<UCirrovaModuleDefinition>(GetTransientPackage());
			if (!HandlerModule)
			{
				FailAndCleanup(TEXT("T162 表现处理器模块定义创建失败"));
				return;
			}
			HandlerModule->TypeId = ModuleT162Handler;
			HandlerModule->DisplayName = FText::FromString(TEXT("T162 表现处理器模块"));
			HandlerModule->Category = ECirrovaModuleCategory::GameplayDevice;
			HandlerModule->ExecutorId = NAME_None;
			HandlerModule->GraphTypeId = 990162;
			HandlerModule->PresentationHandlerClass = UTestPresentationHandlerFixture::StaticClass();
			AddMarkerBehaviorDefault(HandlerModule, BehaviorT162Marker, FString());
			RegisteredDefinitions.Register(HandlerModule);

			UCirrovaModuleDefinition* PlainModule = NewObject<UCirrovaModuleDefinition>(GetTransientPackage());
			if (!PlainModule)
			{
				FailAndCleanup(TEXT("T162 普通模块定义创建失败"));
				return;
			}
			PlainModule->TypeId = ModuleT162Plain;
			PlainModule->DisplayName = FText::FromString(TEXT("T162 普通模块"));
			PlainModule->Category = ECirrovaModuleCategory::GameplayDevice;
			PlainModule->ExecutorId = NAME_None;
			PlainModule->GraphTypeId = 990163;
			RegisteredDefinitions.Register(PlainModule);

			{
				FString ResolveError;
				FCirrovaResolvedModuleDefinition Resolved;
				const bool bHandlerResolved = FCirrovaModuleCatalog::Get().ResolveByTypeId(
					ModuleT162Handler, Resolved, &ResolveError);
				AddCheck(bHandlerResolved, TEXT("T162 处理器模块目录解析失败：") + ResolveError);
				ResolveError.Reset();
				const bool bPlainResolved = FCirrovaModuleCatalog::Get().ResolveByTypeId(
					ModuleT162Plain, Resolved, &ResolveError);
				AddCheck(bPlainResolved, TEXT("T162 普通模块目录解析失败：") + ResolveError);
			}

			VehicleDefinition = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage()));
			if (!VehicleDefinition.IsValid())
			{
				FailAndCleanup(TEXT("T162 默认定义资产创建失败"));
				return;
			}
			UCirrovaVehicleDefinition* Asset = VehicleDefinition.Get();
			Asset->ModuleGraph.AssemblyId = 16201;
			{
				FCirrovaGraphModule& PlainEntry = Asset->ModuleGraph.Modules.AddDefaulted_GetRef();
				PlainEntry.StableId = ModuleStableIdT162Plain;
				PlainEntry.TypeId = ModuleT162Plain;
			}
			BaseGraph = Asset->ModuleGraph;

			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				FailAndCleanup(TEXT("T162 缺少测试世界"));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			if (!Harness.SpawnGround(Ground))
			{
				FailAndCleanup(TEXT("T162 地面创建失败"));
				return;
			}
			const FCirrovaTestDefinitionActorSetup Setup = MakeDefinitionActorSetup(Asset);
			const FTransform VehicleTransform = Harness.MakeVehicleOnGround(Ground, 0.02f);
			ACirrovaTestDefinitionActorA* Actor = SpawnDefinitionActor(World, VehicleTransform, Setup);
			if (!Actor)
			{
				FailAndCleanup(TEXT("T162 定义夹具 Actor 创建失败"));
				return;
			}
			OwnedActor = Actor;
			UCirrovaVehicleComponent* Component = Actor->GetVehicleComponent();
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T162 夹具组件缺失"));
				return;
			}
			{
				const TArray<FCirrovaDefinitionDiagnostic> ValidateDiags =
					Component->ValidateVehicleDefinition(Asset);
				AddCheck(CountDefinitionErrors(ValidateDiags) == 0, FString::Printf(
					TEXT("T162 实例定义校验存在 %d 条 Error"), CountDefinitionErrors(ValidateDiags)));
				TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
				const bool bApplied = Component->TryApplyVehicleDefinition(Asset, ApplyDiags);
				if (!bApplied || CountDefinitionErrors(ApplyDiags) > 0)
				{
					FailAndCleanup(TEXT("T162 定义应用失败：") + FirstDefinitionErrorText(ApplyDiags));
					return;
				}
			}
			Actor->KeepAwake();
			Phase = EPhase::WaitReady;
			PhaseStartElapsed = Elapsed;
			PhaseFrames = 0;
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (IsFinished()) { return; }
			ACirrovaTestDefinitionActorA* Actor = GetActor();
			UCirrovaVehicleComponent* Component = GetComponent();
			if (!IsValid(Actor) || !IsValid(Component))
			{
				FailAndCleanup(TEXT("T162 测试夹具 Actor 或组件丢失"));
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
					if (PhaseTime > 6.0f) { FailAndCleanup(TEXT("T162 物理布局或模块修订未就绪")); }
					return;
				}
				AddCheck(
					Component->GetPresentationHandlerInstanceCount() == 0,
					FString::Printf(
						TEXT("T162 初始无处理器模块却有 %d 个表现处理器实例"),
						Component->GetPresentationHandlerInstanceCount()));
				AddCheck(
					Component->FindPresentationHandlerInstance(ModuleStableIdT162Handler) == nullptr,
					TEXT("T162 初始阶段不应存在处理器实例"));

				HandlerGraph = BaseGraph;
				FCirrovaGraphModule& HandlerEntry = HandlerGraph.Modules.AddDefaulted_GetRef();
				HandlerEntry.StableId = ModuleStableIdT162Handler;
				HandlerEntry.TypeId = ModuleT162Handler;
				ExpectedRevision = Component->GetAppliedModuleRevision() + 1;
				FString Error;
				if (!Component->TrySetModuleGraph(HandlerGraph, Error))
				{
					FailAndCleanup(TEXT("T162 运行时加入处理器模块失败：") + Error);
					return;
				}
				Phase = EPhase::WaitAdded;
				PhaseStartElapsed = Elapsed;
				PhaseFrames = 0;
				return;
			}

			if (Phase == EPhase::WaitAdded)
			{
				if (Component->GetAppliedModuleRevision() < ExpectedRevision
					|| Component->GetConfirmedModuleRevision() < ExpectedRevision)
				{
					if (PhaseTime > 5.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T162 运行时加入模块后修订未推进（期望 %lld，应用 %lld，确认 %lld）"),
							static_cast<long long>(ExpectedRevision),
							static_cast<long long>(Component->GetAppliedModuleRevision()),
							static_cast<long long>(Component->GetConfirmedModuleRevision())));
					}
					return;
				}
				UTestPresentationHandlerFixture* Handler =
					Cast<UTestPresentationHandlerFixture>(
						Component->FindPresentationHandlerInstance(ModuleStableIdT162Handler));
				ECirrovaBehaviorLifecycleState BehaviorState = ECirrovaBehaviorLifecycleState::Released;
				const bool bHasBehavior = Component->GetGameplayBehaviorState(
					ModuleT162Handler, ModuleStableIdT162Handler, BehaviorT162Marker, BehaviorState);
				if (!Handler || Handler->ResolveCount < 1
					|| !bHasBehavior || BehaviorState != ECirrovaBehaviorLifecycleState::Active)
				{
					if (PhaseTime > 5.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T162 运行时加入模块后处理器/默认行为未就绪（handler=%d resolve=%d behavior=%d state=%d）"),
							Handler ? 1 : 0,
							Handler ? Handler->ResolveCount : 0,
							bHasBehavior ? 1 : 0,
							static_cast<int32>(BehaviorState)));
					}
					return;
				}

				AddCheck(
					Component->GetPresentationHandlerInstanceCount() == 1,
					FString::Printf(
						TEXT("T162 运行时加入模块后处理器实例数 %d != 1"),
						Component->GetPresentationHandlerInstanceCount()));
				AddCheck(
					Handler->IsA<UTestPresentationHandlerFixture>(),
					TEXT("T162 运行时加入模块后处理器实例类型不匹配"));
				AddCheck(Handler->ResolveCount == 1, FString::Printf(
					TEXT("T162 运行时加入模块后 OnResolve 次数 %d != 1"), Handler->ResolveCount));
				AddCheck(Handler->LastModuleStableId == ModuleStableIdT162Handler
					&& Handler->LastModuleType == ModuleT162Handler
					&& Handler->LastVehicle == Component,
					TEXT("T162 运行时加入模块后处理器上下文身份不匹配"));
				UT154MarkerBehavior* Behavior = Cast<UT154MarkerBehavior>(
					Component->FindGameplayBehaviorInstance(
						ModuleT162Handler, ModuleStableIdT162Handler, BehaviorT162Marker));
				AddCheck(Behavior != nullptr, TEXT("T162 默认行为实例缺失或类型不匹配"));
				if (Behavior)
				{
					AddCheck(Behavior->ActivateCount >= 1, FString::Printf(
						TEXT("T162 默认行为 OnActivate 未调用（%d）"), Behavior->ActivateCount));
				}

				FixtureRef.Reset(Handler);
				EvaluateBaseline = Handler->EvaluateCount;
				Phase = EPhase::Evaluate;
				PhaseStartElapsed = Elapsed;
				PhaseFrames = 0;
				return;
			}

			if (Phase == EPhase::Evaluate)
			{
				++PhaseFrames;
				if (PhaseFrames < HoldFrames) { return; }
				UTestPresentationHandlerFixture* Handler = FixtureRef.Get();
				if (!Handler)
				{
					FailAndCleanup(TEXT("T162 评估阶段表现处理器夹具丢失"));
					return;
				}
				AddCheck(
					Handler->EvaluateCount > EvaluateBaseline,
					FString::Printf(
						TEXT("T162 运行时加入模块后 OnEvaluate 未推进（%d -> %d）"),
						EvaluateBaseline,
						Handler->EvaluateCount));
				AddCheck(
					Handler->ResolveCount == 1,
					FString::Printf(TEXT("T162 评估阶段 OnResolve 次数 %d != 1"), Handler->ResolveCount));
				AddCheck(
					Component->GetPresentationHandlerInstanceCount() == 1
						&& Component->FindPresentationHandlerInstance(ModuleStableIdT162Handler) == Handler,
					TEXT("T162 评估阶段处理器实例发生变化"));

				const int64 RevisionBeforeReject = Component->GetAppliedModuleRevision();
				const int32 ReleaseBeforeReject = Handler->ReleaseCount;

				FCirrovaModuleGraphDocument MissingGraph = HandlerGraph;
				for (FCirrovaGraphModule& Module : MissingGraph.Modules)
				{
					if (Module.StableId == ModuleStableIdT162Handler)
					{
						Module.TypeId = FName(TEXT("T162MissingDefinition"));
					}
				}
				FString MissingError;
				const bool bMissingAccepted = Component->TrySetModuleGraph(MissingGraph, MissingError);
				AddCheck(!bMissingAccepted && !MissingError.IsEmpty(),
					TEXT("T162 引用缺失定义的模块图应被拒绝"));
				AddCheck(Component->FindPresentationHandlerInstance(ModuleStableIdT162Handler) == Handler
					&& Component->GetPresentationHandlerInstanceCount() == 1
					&& Handler->ReleaseCount == ReleaseBeforeReject,
					TEXT("T162 解析失败不应改变现有处理器实例或触发 OnRelease"));
				AddCheck(Component->GetAppliedModuleRevision() == RevisionBeforeReject,
					TEXT("T162 解析失败不应改变已应用修订"));

				FCirrovaModuleGraphDocument DuplicateGraph = HandlerGraph;
				FCirrovaGraphModule& DuplicateEntry = DuplicateGraph.Modules.AddDefaulted_GetRef();
				DuplicateEntry.StableId = ModuleStableIdT162Handler;
				DuplicateEntry.TypeId = ModuleT162Handler;
				FString DuplicateError;
				const bool bDuplicateAccepted = Component->TrySetModuleGraph(DuplicateGraph, DuplicateError);
				AddCheck(!bDuplicateAccepted && !DuplicateError.IsEmpty(),
					TEXT("T162 重复模块稳定 ID 的模块图应被拒绝"));
				AddCheck(Component->FindPresentationHandlerInstance(ModuleStableIdT162Handler) == Handler
					&& Component->GetPresentationHandlerInstanceCount() == 1
					&& Handler->ReleaseCount == ReleaseBeforeReject,
					TEXT("T162 编译失败不应改变现有处理器实例或触发 OnRelease"));
				AddCheck(Component->GetAppliedModuleRevision() == RevisionBeforeReject,
					TEXT("T162 编译失败不应改变已应用修订"));
				ECirrovaBehaviorLifecycleState RejectedBehaviorState = ECirrovaBehaviorLifecycleState::Released;
				const bool bRejectedBehavior = Component->GetGameplayBehaviorState(
					ModuleT162Handler, ModuleStableIdT162Handler, BehaviorT162Marker, RejectedBehaviorState);
				AddCheck(bRejectedBehavior
					&& RejectedBehaviorState == ECirrovaBehaviorLifecycleState::Active,
					TEXT("T162 被拒绝的编辑不应停用已有默认行为"));

				ExpectedRevision = RevisionBeforeReject + 1;
				FString RemoveError;
				if (!Component->TrySetModuleGraph(BaseGraph, RemoveError))
				{
					FailAndCleanup(TEXT("T162 运行时移除处理器模块失败：") + RemoveError);
					return;
				}
				Phase = EPhase::WaitRemoved;
				PhaseStartElapsed = Elapsed;
				PhaseFrames = 0;
				return;
			}

			if (Phase == EPhase::WaitRemoved)
			{
				if (Component->GetAppliedModuleRevision() < ExpectedRevision
					|| Component->GetConfirmedModuleRevision() < ExpectedRevision)
				{
					if (PhaseTime > 5.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T162 运行时移除模块后修订未推进（期望 %lld，应用 %lld，确认 %lld）"),
							static_cast<long long>(ExpectedRevision),
							static_cast<long long>(Component->GetAppliedModuleRevision()),
							static_cast<long long>(Component->GetConfirmedModuleRevision())));
					}
					return;
				}
				ECirrovaBehaviorLifecycleState RemovedBehaviorState = ECirrovaBehaviorLifecycleState::Released;
				const bool bHasRemovedBehavior = Component->GetGameplayBehaviorState(
					ModuleT162Handler, ModuleStableIdT162Handler, BehaviorT162Marker, RemovedBehaviorState);
				if (Component->GetPresentationHandlerInstanceCount() != 0
					|| Component->FindPresentationHandlerInstance(ModuleStableIdT162Handler) != nullptr
					|| (bHasRemovedBehavior && RemovedBehaviorState == ECirrovaBehaviorLifecycleState::Active))
				{
					if (PhaseTime > 4.0f)
					{
						FailAndCleanup(TEXT("T162 运行时移除模块后处理器实例或默认行为未释放"));
					}
					return;
				}
				AddCheck(
					Component->GetPresentationHandlerInstanceCount() == 0,
					FString::Printf(
						TEXT("T162 移除模块后表现处理器实例数 %d != 0"),
						Component->GetPresentationHandlerInstanceCount()));
				AddCheck(
					Component->FindPresentationHandlerInstance(ModuleStableIdT162Handler) == nullptr,
					TEXT("T162 移除模块后仍可找到表现处理器实例"));
				UTestPresentationHandlerFixture* OldHandler = FixtureRef.Get();
				AddCheck(OldHandler != nullptr, TEXT("T162 移除模块后处理器夹具丢失"));
				if (OldHandler)
				{
					AddCheck(OldHandler->ReleaseCount >= 1, FString::Printf(
						TEXT("T162 移除模块未调用 OnRelease（%d）"), OldHandler->ReleaseCount));
					AddMetric(TEXT("t162_release_count"), OldHandler->ReleaseCount);
				}
				AddMetric(TEXT("t162_evaluate_count"), EvaluateBaseline);
				CompleteAndCleanup(
					TEXT("T162 运行时模块图编辑重建派生绑定、处理器生命周期与拒绝原子性验证通过"));
			}
		}
	};

#pragma endregion

#pragma region T163 Module Definition Hot Update Through Catalog Change

	class FT163DefinitionHotUpdateScenario final : public FCirrovaTestScenario
	{
	public:
		FT163DefinitionHotUpdateScenario() : FCirrovaTestScenario(TEXT("T163"), 45.0f) {}

		~FT163DefinitionHotUpdateScenario() override
		{
			DestroyOwnedActor();
		}

	private:
		enum class EPhase : uint8
		{
			WaitReady,
			WaitUpdated,
			WaitUnrelated,
			WaitFailure,
			WaitRecovered,
		};

		static constexpr int32 HoldFrames = 5;

		FRegisteredModuleDefinitions RegisteredDefinitions;
		TStrongObjectPtr<UCirrovaVehicleDefinition> VehicleDefinition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		TStrongObjectPtr<UTestPresentationHandlerFixture> FixtureRef;
		UCirrovaModuleDefinition* ActiveDefinition = nullptr;
		EPhase Phase = EPhase::WaitReady;
		float PhaseStartElapsed = 0.0f;
		int32 PhaseFrames = 0;
		int64 ExpectedRevision = 0;
		int64 RevisionBeforeFailure = 0;
		int32 ReleaseBeforeFailure = 0;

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
			FixtureRef.Reset();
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

		static UCirrovaModuleDefinition* MakeDefinition(
			const FName TypeId,
			const FString& DisplayName,
			const uint64 GraphTypeId,
			UClass* HandlerClass,
			const FString& BehaviorTag,
			const bool bAddPresentationRule
		)
		{
			UCirrovaModuleDefinition* Definition = NewObject<UCirrovaModuleDefinition>(GetTransientPackage());
			if (!Definition) { return nullptr; }
			Definition->TypeId = TypeId;
			Definition->DisplayName = FText::FromString(DisplayName);
			Definition->Category = ECirrovaModuleCategory::GameplayDevice;
			Definition->ExecutorId = NAME_None;
			Definition->GraphTypeId = GraphTypeId;
			if (HandlerClass) { Definition->PresentationHandlerClass = HandlerClass; }
			if (!BehaviorTag.IsEmpty())
			{
				AddMarkerBehaviorDefault(
					Definition,
					BehaviorT163Marker,
					FString::Printf(TEXT("{\"Tag\":\"%s\"}"), *BehaviorTag));
			}
			if (bAddPresentationRule)
			{
				FCirrovaPresentationRule& Rule = Definition->DefaultPresentationRules.AddDefaulted_GetRef();
				Rule.RuleId = FName(TEXT("T163Rule"));
				Rule.SourceKind = ECirrovaPresentationRuleSourceKind::ModuleAnimation;
				Rule.SourceKey = FName(TEXT("Scalar"));
				Rule.Semantic = ECirrovaPresentationSemantic::AudioScalar;
				Rule.TargetSlot = FName(TEXT("T163Slot"));
				Rule.AxisLocal = FVector(0.0f, 1.0f, 0.0f);
				Rule.Scale = 1.0f;
				Rule.Offset = 0.0f;
			}
			return Definition;
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			UCirrovaModuleDefinition* InitialDefinition = MakeDefinition(
				ModuleT163,
				TEXT("T163 热更新模块"),
				991163,
				UTestPresentationHandlerFixture::StaticClass(),
				TEXT("v1"),
				false);
			if (!InitialDefinition)
			{
				FailAndCleanup(TEXT("T163 初始模块定义创建失败"));
				return;
			}
			ActiveDefinition = InitialDefinition;
			RegisteredDefinitions.Register(InitialDefinition);

			{
				FString ResolveError;
				FCirrovaResolvedModuleDefinition Resolved;
				const bool bResolved = FCirrovaModuleCatalog::Get().ResolveByTypeId(
					ModuleT163, Resolved, &ResolveError);
				AddCheck(bResolved, TEXT("T163 模块目录解析失败：") + ResolveError);
			}

			VehicleDefinition = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage()));
			if (!VehicleDefinition.IsValid())
			{
				FailAndCleanup(TEXT("T163 默认定义资产创建失败"));
				return;
			}
			UCirrovaVehicleDefinition* Asset = VehicleDefinition.Get();
			Asset->ModuleGraph.AssemblyId = 16301;
			{
				FCirrovaGraphModule& Entry = Asset->ModuleGraph.Modules.AddDefaulted_GetRef();
				Entry.StableId = ModuleStableIdT163;
				Entry.TypeId = ModuleT163;
			}

			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				FailAndCleanup(TEXT("T163 缺少测试世界"));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			if (!Harness.SpawnGround(Ground))
			{
				FailAndCleanup(TEXT("T163 地面创建失败"));
				return;
			}
			const FCirrovaTestDefinitionActorSetup Setup = MakeDefinitionActorSetup(Asset);
			const FTransform VehicleTransform = Harness.MakeVehicleOnGround(Ground, 0.02f);
			ACirrovaTestDefinitionActorA* Actor = SpawnDefinitionActor(World, VehicleTransform, Setup);
			if (!Actor)
			{
				FailAndCleanup(TEXT("T163 定义夹具 Actor 创建失败"));
				return;
			}
			OwnedActor = Actor;
			UCirrovaVehicleComponent* Component = Actor->GetVehicleComponent();
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T163 夹具组件缺失"));
				return;
			}
			{
				const TArray<FCirrovaDefinitionDiagnostic> ValidateDiags =
					Component->ValidateVehicleDefinition(Asset);
				AddCheck(CountDefinitionErrors(ValidateDiags) == 0, FString::Printf(
					TEXT("T163 实例定义校验存在 %d 条 Error"), CountDefinitionErrors(ValidateDiags)));
				TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
				const bool bApplied = Component->TryApplyVehicleDefinition(Asset, ApplyDiags);
				if (!bApplied || CountDefinitionErrors(ApplyDiags) > 0)
				{
					FailAndCleanup(TEXT("T163 定义应用失败：") + FirstDefinitionErrorText(ApplyDiags));
					return;
				}
			}
			Actor->KeepAwake();
			Phase = EPhase::WaitReady;
			PhaseStartElapsed = Elapsed;
			PhaseFrames = 0;
		}

		UT154MarkerBehavior* FindBehavior(UCirrovaVehicleComponent* Component) const
		{
			return Cast<UT154MarkerBehavior>(Component->FindGameplayBehaviorInstance(
				ModuleT163, ModuleStableIdT163, BehaviorT163Marker));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (IsFinished()) { return; }
			ACirrovaTestDefinitionActorA* Actor = GetActor();
			UCirrovaVehicleComponent* Component = GetComponent();
			if (!IsValid(Actor) || !IsValid(Component))
			{
				FailAndCleanup(TEXT("T163 测试夹具 Actor 或组件丢失"));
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
					if (PhaseTime > 6.0f) { FailAndCleanup(TEXT("T163 物理布局或模块修订未就绪")); }
					return;
				}
				UTestPresentationHandlerFixture* Handler =
					Cast<UTestPresentationHandlerFixture>(
						Component->FindPresentationHandlerInstance(ModuleStableIdT163));
				UT154MarkerBehavior* Behavior = FindBehavior(Component);
				if (!Handler || Handler->ResolveCount < 1
					|| !Behavior || Behavior->Tag != TEXT("v1"))
				{
					if (PhaseTime > 5.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T163 初始定义处理器/默认行为未就绪（handler=%d behavior=%d tag=%s）"),
							Handler ? 1 : 0,
							Behavior ? 1 : 0,
							Behavior ? *Behavior->Tag : TEXT("<null>")));
					}
					return;
				}
				AddCheck(
					Component->GetPresentationHandlerInstanceCount() == 1,
					FString::Printf(
						TEXT("T163 初始处理器实例数 %d != 1"),
						Component->GetPresentationHandlerInstanceCount()));
				FixtureRef.Reset(Handler);

				UCirrovaModuleDefinition* UpdatedDefinition = MakeDefinition(
					ModuleT163,
					TEXT("T163 热更新模块 v2"),
					991163,
					UTestPresentationHandlerFixture::StaticClass(),
					TEXT("hot"),
					true);
				if (!UpdatedDefinition)
				{
					FailAndCleanup(TEXT("T163 更新模块定义创建失败"));
					return;
				}
				ActiveDefinition = UpdatedDefinition;
				ExpectedRevision = Component->GetAppliedModuleRevision() + 1;
				RegisteredDefinitions.Register(UpdatedDefinition);
				Phase = EPhase::WaitUpdated;
				PhaseStartElapsed = Elapsed;
				PhaseFrames = 0;
				return;
			}

			if (Phase == EPhase::WaitUpdated)
			{
				UTestPresentationHandlerFixture* Handler = FixtureRef.Get();
				UT154MarkerBehavior* Behavior = FindBehavior(Component);
				const bool bBehaviorHot = Behavior && Behavior->Tag == TEXT("hot");
				if (Component->GetAppliedModuleRevision() < ExpectedRevision
					|| Component->GetConfirmedModuleRevision() < ExpectedRevision
					|| !Handler || Component->FindPresentationHandlerInstance(ModuleStableIdT163) != Handler
					|| !bBehaviorHot)
				{
					if (PhaseTime > 6.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T163 热更新未生效（期望修订 %lld，应用 %lld，确认 %lld，handler=%d，behaviorTag=%s）"),
							static_cast<long long>(ExpectedRevision),
							static_cast<long long>(Component->GetAppliedModuleRevision()),
							static_cast<long long>(Component->GetConfirmedModuleRevision()),
							Component->FindPresentationHandlerInstance(ModuleStableIdT163) == Handler ? 1 : 0,
							Behavior ? *Behavior->Tag : TEXT("<null>")));
					}
					return;
				}
				AddCheck(Component->GetAppliedModuleRevision() >= ExpectedRevision,
					TEXT("T163 热更新未推进已应用模块修订"));
				AddCheck(Component->FindPresentationHandlerInstance(ModuleStableIdT163) == Handler
					&& Component->GetPresentationHandlerInstanceCount() == 1
					&& Handler->ReleaseCount == 0,
					TEXT("T163 处理器类未变时应保留原实例且不调用 OnRelease"));
				AddCheck(Behavior != nullptr && Behavior->Tag == TEXT("hot"),
					TEXT("T163 热更新后的默认行为配置未生效"));
				AddMetric(TEXT("t163_hot_update_revision"), static_cast<double>(Component->GetAppliedModuleRevision()));

				UCirrovaModuleDefinition* OtherDefinition = MakeDefinition(
					ModuleT163Other,
					TEXT("T163 无关模块"),
					991164,
					nullptr,
					FString(),
					false);
				if (!OtherDefinition)
				{
					FailAndCleanup(TEXT("T163 无关模块定义创建失败"));
					return;
				}
				RegisteredDefinitions.Register(OtherDefinition);
				RevisionBeforeFailure = Component->GetAppliedModuleRevision();
				Phase = EPhase::WaitUnrelated;
				PhaseStartElapsed = Elapsed;
				PhaseFrames = 0;
				return;
			}

			if (Phase == EPhase::WaitUnrelated)
			{
				++PhaseFrames;
				if (PhaseFrames < HoldFrames) { return; }
				UTestPresentationHandlerFixture* Handler = FixtureRef.Get();
				AddCheck(
					Component->GetAppliedModuleRevision() == RevisionBeforeFailure
						&& Component->GetConfirmedModuleRevision() == RevisionBeforeFailure,
					FString::Printf(
						TEXT("T163 无关 TypeId 变化不应推进修订（%lld -> %lld）"),
						static_cast<long long>(RevisionBeforeFailure),
						static_cast<long long>(Component->GetAppliedModuleRevision())));
				AddCheck(
					Component->FindPresentationHandlerInstance(ModuleStableIdT163) == Handler
						&& Component->GetPresentationHandlerInstanceCount() == 1
						&& Handler != nullptr,
					TEXT("T163 无关 TypeId 变化不应重建处理器实例"));
				AddCheck(
					!HasDefinitionDiagnosticCode(Component->GetDefinitionDiagnostics(), HotUpdateFailureCode),
					TEXT("T163 无关 TypeId 变化不应产生热更新失败诊断"));

				ReleaseBeforeFailure = Handler ? Handler->ReleaseCount : 0;
				RevisionBeforeFailure = Component->GetAppliedModuleRevision();
				RegisteredDefinitions.Unregister(ActiveDefinition);
				ActiveDefinition = nullptr;
				Phase = EPhase::WaitFailure;
				PhaseStartElapsed = Elapsed;
				PhaseFrames = 0;
				return;
			}

			if (Phase == EPhase::WaitFailure)
			{
				++PhaseFrames;
				if (PhaseFrames < 3) { return; }
				UTestPresentationHandlerFixture* Handler = FixtureRef.Get();
				const TArray<FCirrovaDefinitionDiagnostic> Diagnostics =
					Component->GetDefinitionDiagnostics();
				AddCheck(
					HasDefinitionDiagnosticCode(Diagnostics, HotUpdateFailureCode),
					TEXT("T163 定义解析失败未记录热更新失败诊断"));
				AddCheck(
					Component->GetAppliedModuleRevision() == RevisionBeforeFailure
						&& Component->GetConfirmedModuleRevision() == RevisionBeforeFailure,
					FString::Printf(
						TEXT("T163 热更新失败不应推进修订（%lld -> %lld）"),
						static_cast<long long>(RevisionBeforeFailure),
						static_cast<long long>(Component->GetAppliedModuleRevision())));
				AddCheck(
					Component->FindPresentationHandlerInstance(ModuleStableIdT163) == Handler
						&& Component->GetPresentationHandlerInstanceCount() == 1
						&& Handler != nullptr
						&& Handler->ReleaseCount == ReleaseBeforeFailure,
					TEXT("T163 热更新失败应保留旧处理器实例且不调用 OnRelease"));
				ECirrovaBehaviorLifecycleState BehaviorState = ECirrovaBehaviorLifecycleState::Released;
				const bool bHasBehavior = Component->GetGameplayBehaviorState(
					ModuleT163, ModuleStableIdT163, BehaviorT163Marker, BehaviorState);
				AddCheck(
					bHasBehavior && BehaviorState == ECirrovaBehaviorLifecycleState::Active,
					TEXT("T163 热更新失败应保留旧默认行为"));
				AddMetric(TEXT("t163_failure_revision"), static_cast<double>(Component->GetAppliedModuleRevision()));

				UCirrovaModuleDefinition* RecoveredDefinition = MakeDefinition(
					ModuleT163,
					TEXT("T163 热更新模块 v3"),
					991163,
					nullptr,
					TEXT("hot2"),
					true);
				if (!RecoveredDefinition)
				{
					FailAndCleanup(TEXT("T163 恢复模块定义创建失败"));
					return;
				}
				ActiveDefinition = RecoveredDefinition;
				ExpectedRevision = RevisionBeforeFailure + 1;
				RegisteredDefinitions.Register(RecoveredDefinition);
				Phase = EPhase::WaitRecovered;
				PhaseStartElapsed = Elapsed;
				PhaseFrames = 0;
				return;
			}

			if (Phase == EPhase::WaitRecovered)
			{
				UTestPresentationHandlerFixture* OldHandler = FixtureRef.Get();
				UT154MarkerBehavior* Behavior = FindBehavior(Component);
				const bool bRecovered = Component->GetAppliedModuleRevision() >= ExpectedRevision
					&& Component->GetConfirmedModuleRevision() >= ExpectedRevision
					&& Component->GetPresentationHandlerInstanceCount() == 0
					&& Component->FindPresentationHandlerInstance(ModuleStableIdT163) == nullptr
					&& Behavior && Behavior->Tag == TEXT("hot2");
				if (!bRecovered)
				{
					if (PhaseTime > 6.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T163 重新注册后热更新未恢复（期望修订 %lld，应用 %lld，确认 %lld，handlerCount=%d，tag=%s）"),
							static_cast<long long>(ExpectedRevision),
							static_cast<long long>(Component->GetAppliedModuleRevision()),
							static_cast<long long>(Component->GetConfirmedModuleRevision()),
							Component->GetPresentationHandlerInstanceCount(),
							Behavior ? *Behavior->Tag : TEXT("<null>")));
					}
					return;
				}
				AddCheck(OldHandler != nullptr && OldHandler->ReleaseCount >= 1,
					TEXT("T163 处理器类移除后未调用 OnRelease"));
				AddCheck(
					!HasDefinitionDiagnosticCode(Component->GetDefinitionDiagnostics(), HotUpdateFailureCode),
					TEXT("T163 热更新恢复后失败诊断应清除"));
				if (OldHandler)
				{
					AddMetric(TEXT("t163_release_count"), OldHandler->ReleaseCount);
				}
				AddMetric(TEXT("t163_recovered_revision"), static_cast<double>(Component->GetAppliedModuleRevision()));
				CompleteAndCleanup(
					TEXT("T163 模块定义目录热更新、失败保留与无关类型隔离验证通过"));
			}
		}
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateRuntimeModuleRefreshScenario(const FString& Name)
{
	if (Name == TEXT("T162")) { return MakeUnique<FT162RuntimeModuleRefreshScenario>(); }
	if (Name == TEXT("T163")) { return MakeUnique<FT163DefinitionHotUpdateScenario>(); }
	return nullptr;
}
