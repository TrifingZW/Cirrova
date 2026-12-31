#include "CirrovaTestScenarios.h"

#include "CirrovaAuthoring.h"
#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaTestPresentationHandlerFixtures.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	const FName ModuleT161Handler(TEXT("T161Mod"));
	const FName ModuleT161Plain(TEXT("T161Plain"));
	constexpr int64 ModuleStableIdT161 = 161;
	constexpr int64 ModuleStableIdT161Plain = 162;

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

	class FT161PresentationHandlerScenario final : public FCirrovaTestScenario
	{
	public:
		FT161PresentationHandlerScenario() : FCirrovaTestScenario(TEXT("T161"), 45.0f) {}

		~FT161PresentationHandlerScenario() override
		{
			DestroyOwnedActor();
		}

	private:
		enum class EPhase : uint8
		{
			WaitReady,
			Evaluate,
			Disabled,
			Resume,
			Clear,
		};

		static constexpr int32 HoldFrames = 5;

		FRegisteredModuleDefinitions RegisteredDefinitions;
		TStrongObjectPtr<UCirrovaVehicleDefinition> VehicleDefinition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		TStrongObjectPtr<UTestPresentationHandlerFixture> FixtureRef;
		EPhase Phase = EPhase::WaitReady;
		float PhaseStartElapsed = 0.0f;
		int32 PhaseFrames = 0;
		int32 EvaluateBaseline = 0;
		int32 EvaluateBeforeDisabled = 0;
		int32 EvaluateBeforeResume = 0;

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
				FailAndCleanup(TEXT("T161 表现处理器模块定义创建失败"));
				return;
			}
			HandlerModule->TypeId = ModuleT161Handler;
			HandlerModule->DisplayName = FText::FromString(TEXT("测试表现处理器模块"));
			HandlerModule->Category = ECirrovaModuleCategory::GameplayDevice;
			HandlerModule->ExecutorId = NAME_None;
			HandlerModule->GraphTypeId = 990161;
			HandlerModule->PresentationHandlerClass = UTestPresentationHandlerFixture::StaticClass();
			RegisteredDefinitions.Register(HandlerModule);

			UCirrovaModuleDefinition* PlainModule = NewObject<UCirrovaModuleDefinition>(GetTransientPackage());
			if (!PlainModule)
			{
				FailAndCleanup(TEXT("T161 无处理器模块定义创建失败"));
				return;
			}
			PlainModule->TypeId = ModuleT161Plain;
			PlainModule->DisplayName = FText::FromString(TEXT("测试无处理器模块"));
			PlainModule->Category = ECirrovaModuleCategory::GameplayDevice;
			PlainModule->ExecutorId = NAME_None;
			PlainModule->GraphTypeId = 990162;
			RegisteredDefinitions.Register(PlainModule);

			{
				FString ResolveError;
				FCirrovaResolvedModuleDefinition Resolved;
				const bool bResolved = FCirrovaModuleCatalog::Get().ResolveByTypeId(
					ModuleT161Handler, Resolved, &ResolveError);
				AddCheck(bResolved, TEXT("T161 表现处理器模块目录解析失败：") + ResolveError);
				ResolveError.Reset();
				const bool bPlainResolved = FCirrovaModuleCatalog::Get().ResolveByTypeId(
					ModuleT161Plain, Resolved, &ResolveError);
				AddCheck(bPlainResolved, TEXT("T161 无处理器模块目录解析失败：") + ResolveError);
			}

			VehicleDefinition = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage()));
			if (!VehicleDefinition.IsValid())
			{
				FailAndCleanup(TEXT("T161 默认定义资产创建失败"));
				return;
			}
			UCirrovaVehicleDefinition* Asset = VehicleDefinition.Get();
			Asset->ModuleGraph.AssemblyId = 16101;
			{
				FCirrovaGraphModule& HandlerEntry = Asset->ModuleGraph.Modules.AddDefaulted_GetRef();
				HandlerEntry.StableId = ModuleStableIdT161;
				HandlerEntry.TypeId = ModuleT161Handler;

				FCirrovaGraphModule& PlainEntry = Asset->ModuleGraph.Modules.AddDefaulted_GetRef();
				PlainEntry.StableId = ModuleStableIdT161Plain;
				PlainEntry.TypeId = ModuleT161Plain;
			}

			{
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
					CirrovaAuthoring::CaptureDefinitionSnapshot(Asset);
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation Validation =
					CirrovaAuthoring::ValidateDefinitionForEditor(Snapshot);
				AddCheck(!Validation.HasErrors(), FString::Printf(
					TEXT("T161 表现处理器定义编辑器校验失败（%d 条诊断）"),
					Validation.Diagnostics.Num()));
			}

			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				FailAndCleanup(TEXT("T161 缺少测试世界"));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			if (!Harness.SpawnGround(Ground))
			{
				FailAndCleanup(TEXT("T161 地面创建失败"));
				return;
			}
			const FCirrovaTestDefinitionActorSetup Setup = MakeDefinitionActorSetup(Asset, true);
			const FTransform VehicleTransform = Harness.MakeVehicleOnGround(Ground, 0.02f);
			ACirrovaTestDefinitionActorA* Actor =
				SpawnDefinitionActor(World, VehicleTransform, Setup);
			if (!Actor)
			{
				FailAndCleanup(TEXT("T161 定义夹具 Actor 创建失败"));
				return;
			}
			OwnedActor = Actor;
			UCirrovaVehicleComponent* Component = Actor->GetVehicleComponent();
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T161 夹具组件缺失"));
				return;
			}
			{
				const TArray<FCirrovaDefinitionDiagnostic> ValidateDiags =
					Component->ValidateVehicleDefinition(Asset);
				AddCheck(CountDefinitionErrors(ValidateDiags) == 0, FString::Printf(
					TEXT("T161 实例定义校验存在 %d 条 Error"), CountDefinitionErrors(ValidateDiags)));
				TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
				const bool bApplied = Component->TryApplyVehicleDefinition(Asset, ApplyDiags);
				if (!bApplied || CountDefinitionErrors(ApplyDiags) > 0)
				{
					FailAndCleanup(TEXT("T161 定义应用失败：") + FirstDefinitionErrorText(ApplyDiags));
					return;
				}
				AddCheck(
					Component->HasActiveVehicleDefinition()
						&& Component->GetActiveVehicleDefinition() == Asset,
					TEXT("T161 应用后组件未处于定义资产模式"));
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
				FailAndCleanup(TEXT("T161 测试夹具 Actor 或组件丢失"));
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
					if (PhaseTime > 6.0f) { FailAndCleanup(TEXT("T161 物理布局或模块修订未就绪")); }
					return;
				}
				UTestPresentationHandlerFixture* Handler =
					Cast<UTestPresentationHandlerFixture>(
						Component->FindPresentationHandlerInstance(ModuleStableIdT161));
				if (!Handler
					|| Component->GetPresentationHandlerInstanceCount() != 1
					|| Handler->ResolveCount < 1)
				{
					if (PhaseTime > 6.0f)
					{
						FailAndCleanup(FString::Printf(
							TEXT("T161 表现处理器实例未就绪（count=%d found=%d resolve=%d）"),
							Component->GetPresentationHandlerInstanceCount(),
							Handler ? 1 : 0,
							Handler ? Handler->ResolveCount : 0));
					}
					return;
				}

				AddCheck(
					Component->GetPresentationHandlerInstanceCount() == 1,
					FString::Printf(
						TEXT("T161 表现处理器实例数 %d != 1"),
						Component->GetPresentationHandlerInstanceCount()));
				AddCheck(
					Component->FindPresentationHandlerInstance(ModuleStableIdT161) != nullptr,
					TEXT("T161 无法按稳定 ID 161 找到表现处理器实例"));
				AddCheck(
					Handler->IsA<UTestPresentationHandlerFixture>(),
					TEXT("T161 表现处理器实例类型不是 UTestPresentationHandlerFixture"));
				AddCheck(
					Component->FindPresentationHandlerInstance(ModuleStableIdT161Plain) == nullptr,
					TEXT("T161 未配置处理器的模块不应创建实例"));
				AddCheck(Handler->ResolveCount == 1, FString::Printf(
					TEXT("T161 OnResolve 应调用一次，实际 %d"), Handler->ResolveCount));
				AddCheck(Handler->LastModuleStableId == ModuleStableIdT161, FString::Printf(
					TEXT("T161 上下文模块稳定 ID %lld != 161"),
					static_cast<long long>(Handler->LastModuleStableId)));
				AddCheck(
					Handler->LastModuleType == ModuleT161Handler,
					TEXT("T161 上下文模块类型不匹配"));
				AddCheck(
					Handler->LastVehicle == Component,
					TEXT("T161 上下文载具组件不匹配"));
				AddCheck(
					Handler->bLastPresentationEnabled,
					TEXT("T161 解析时上下文 bPresentationEnabled 应为 true"));
				AddCheck(
					!Handler->bLastResimulating,
					TEXT("T161 解析时上下文 bResimulating 应为 false"));

				FixtureRef.Reset(Handler);
				EvaluateBaseline = Handler->EvaluateCount;
				Phase = EPhase::Evaluate;
				PhaseFrames = 0;
				return;
			}

			++PhaseFrames;

			if (Phase == EPhase::Evaluate)
			{
				if (PhaseFrames < HoldFrames) { return; }
				UTestPresentationHandlerFixture* Handler = FixtureRef.Get();
				if (!Handler)
				{
					FailAndCleanup(TEXT("T161 评估阶段表现处理器夹具丢失"));
					return;
				}
				AddCheck(
					Handler->EvaluateCount > EvaluateBaseline && Handler->EvaluateCount >= 1,
					FString::Printf(
						TEXT("T161 启用表现后 OnEvaluate 未推进（%d -> %d）"),
						EvaluateBaseline,
						Handler->EvaluateCount));
				AddCheck(
					Handler->ResolveCount == 1,
					FString::Printf(
						TEXT("T161 评估阶段 OnResolve 次数 %d != 1"), Handler->ResolveCount));
				AddCheck(
					Handler->LastDeltaTime > 0.0f,
					FString::Printf(
						TEXT("T161 上下文 DeltaTime 应大于 0，实际 %.6f"), Handler->LastDeltaTime));
				AddCheck(
					Handler->bLastPresentationEnabled,
					TEXT("T161 评估时上下文 bPresentationEnabled 应为 true"));
				AddCheck(
					!Handler->bLastResimulating,
					TEXT("T161 评估时上下文 bResimulating 应为 false"));
				AddCheck(
					Handler->LastModuleStableId == ModuleStableIdT161
						&& Handler->LastModuleType == ModuleT161Handler
						&& Handler->LastVehicle == Component,
					TEXT("T161 评估时上下文模块或载具身份不匹配"));
				AddMetric(TEXT("t161_evaluate_count_enabled"), Handler->EvaluateCount);

				Component->SetPresentationEnabled(false);
				AddCheck(
					!Component->IsPresentationEnabled(),
					TEXT("T161 SetPresentationEnabled(false) 未关闭表现"));
				EvaluateBeforeDisabled = Handler->EvaluateCount;
				Phase = EPhase::Disabled;
				PhaseFrames = 0;
				return;
			}

			if (Phase == EPhase::Disabled)
			{
				if (PhaseFrames < HoldFrames) { return; }
				UTestPresentationHandlerFixture* Handler = FixtureRef.Get();
				AddCheck(Handler != nullptr, TEXT("T161 禁用表现后表现处理器夹具丢失"));
				if (Handler)
				{
					AddCheck(
						Handler->EvaluateCount == EvaluateBeforeDisabled,
						FString::Printf(
							TEXT("T161 禁用表现期间 OnEvaluate 仍在推进（%d -> %d）"),
							EvaluateBeforeDisabled,
							Handler->EvaluateCount));
				}
				AddCheck(
					Component->GetPresentationHandlerInstanceCount() == 1,
					FString::Printf(
						TEXT("T161 禁用表现不应移除处理器实例（count=%d）"),
						Component->GetPresentationHandlerInstanceCount()));
				AddCheck(
					Component->FindPresentationHandlerInstance(ModuleStableIdT161) == Handler,
					TEXT("T161 禁用表现后处理器实例发生变化"));

				Component->SetPresentationEnabled(true);
				AddCheck(
					Component->IsPresentationEnabled(),
					TEXT("T161 SetPresentationEnabled(true) 未启用表现"));
				EvaluateBeforeResume = Handler ? Handler->EvaluateCount : 0;
				Phase = EPhase::Resume;
				PhaseFrames = 0;
				return;
			}

			if (Phase == EPhase::Resume)
			{
				if (PhaseFrames < HoldFrames) { return; }
				UTestPresentationHandlerFixture* Handler = FixtureRef.Get();
				if (!Handler)
				{
					FailAndCleanup(TEXT("T161 恢复阶段表现处理器夹具丢失"));
					return;
				}
				AddCheck(
					Handler->EvaluateCount > EvaluateBeforeResume,
					FString::Printf(
						TEXT("T161 重新启用表现后 OnEvaluate 未恢复（%d -> %d）"),
						EvaluateBeforeResume,
						Handler->EvaluateCount));
				AddCheck(
					Handler->ResolveCount == 1,
					FString::Printf(
						TEXT("T161 重新启用不应重复 OnResolve（%d）"), Handler->ResolveCount));
				AddCheck(
					Component->GetPresentationHandlerInstanceCount() == 1
						&& Component->FindPresentationHandlerInstance(ModuleStableIdT161) == Handler,
					TEXT("T161 重新启用表现后处理器实例应保持不变"));
				AddCheck(
					Handler->bLastPresentationEnabled,
					TEXT("T161 重新启用后上下文 bPresentationEnabled 应为 true"));
				AddMetric(TEXT("t161_evaluate_count_resumed"), Handler->EvaluateCount);

				TArray<FCirrovaDefinitionDiagnostic> ClearDiags;
				const bool bCleared = Component->TryClearVehicleDefinition(ClearDiags);
				AddCheck(bCleared, TEXT("T161 清除载具定义失败"));
				AddCheck(CountDefinitionErrors(ClearDiags) == 0, FString::Printf(
					TEXT("T161 清除载具定义存在 %d 条 Error"),
					CountDefinitionErrors(ClearDiags)));
				Phase = EPhase::Clear;
				PhaseFrames = 0;
				return;
			}

			if (Phase == EPhase::Clear)
			{
				if (PhaseFrames < HoldFrames) { return; }
				AddCheck(
					Component->GetPresentationHandlerInstanceCount() == 0,
					FString::Printf(
						TEXT("T161 清除定义后表现处理器实例数 %d != 0"),
						Component->GetPresentationHandlerInstanceCount()));
				AddCheck(
					Component->FindPresentationHandlerInstance(ModuleStableIdT161) == nullptr,
					TEXT("T161 清除定义后仍可按稳定 ID 161 找到处理器实例"));
				UTestPresentationHandlerFixture* Handler = FixtureRef.Get();
				AddCheck(Handler != nullptr, TEXT("T161 清除定义后表现处理器夹具丢失"));
				if (Handler)
				{
					AddCheck(
						Handler->ReleaseCount >= 1,
						FString::Printf(
							TEXT("T161 清除定义未调用 OnRelease（%d）"), Handler->ReleaseCount));
					AddMetric(TEXT("t161_release_count"), Handler->ReleaseCount);
				}
				CompleteAndCleanup(
					TEXT("T161 表现处理器实例化、生命周期、启用暂停与清除释放验证通过"));
			}
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreatePresentationHandlerScenario(const FString& Name)
{
	if (Name == TEXT("T161")) { return MakeUnique<FT161PresentationHandlerScenario>(); }
	return nullptr;
}
