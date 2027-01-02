#include "CirrovaTestScenarios.h"

#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaPresentationRule.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaTestPresentationHandlerFixtures.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	constexpr int64 T161ModuleId = 1610;

	FCirrovaTestDefinitionActorSetup MakeSetup(
		UCirrovaVehicleDefinition* Definition,
		const bool bPresentationEnabled)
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
			Vehicle.bPresentationEnabled = bPresentationEnabled;
		};
		return Setup;
	}

	ACirrovaTestDefinitionActorA* SpawnActorA(
		UWorld* World,
		const FTransform& Transform,
		const FCirrovaTestDefinitionActorSetup& Setup)
	{
		ACirrovaTestDefinitionActorA* Actor = World
			? World->SpawnActorDeferred<ACirrovaTestDefinitionActorA>(
				ACirrovaTestDefinitionActorA::StaticClass(), Transform, nullptr, nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn)
			: nullptr;
		if (Actor) { Actor->Configure(Setup); Actor->FinishSpawning(Transform); }
		return Actor;
	}

	class FT161PresentationHandlerScenario final : public FCirrovaTestScenario
	{
	public:
		FT161PresentationHandlerScenario() : FCirrovaTestScenario(TEXT("T161"), 45.0f) {}

	private:
		enum class EPhase : uint8 { WaitReady, Evaluate, Disabled, Resume, Clear, Done };

		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		TWeakObjectPtr<UTestPresentationHandlerFixture> FirstInstance;
		EPhase Phase = EPhase::WaitReady;
		double PhaseStart = 0.0;
		int32 ReleaseBaseline = 0;

	public:
		~FT161PresentationHandlerScenario() override
		{
			if (IsValid(OwnedActor.Get())) { OwnedActor->Destroy(); }
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			Definition.Reset(CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage(), 16));
			if (!Definition.IsValid() || !Definition->ModuleGraph)
			{
				AddFailure(TEXT("T161 定义创建失败"));
				Complete(TEXT(""));
				return;
			}
			UCirrovaModuleGraph& Graph = *Definition->ModuleGraph;
			UCirrovaModule* Thruster = CreateModuleInstance(&Graph, UThrusterModule::StaticClass());
			if (Thruster)
			{
				Thruster->PresentationHandlerClass = TSoftClassPtr<UCirrovaPresentationHandler>(
					UTestPresentationHandlerFixture::StaticClass());
				FCirrovaPresentationRule Rule;
				Rule.RuleId = FName(TEXT("T161Rule"));
				Rule.SourceKind = ECirrovaPresentationRuleSourceKind::ModuleOutput;
				Rule.SourceKey = FName(TEXT("Thrust"));
				Rule.Semantic = ECirrovaPresentationSemantic::SpinAroundAxis;
				Rule.TargetSlot = FName(TEXT("T161Slot"));
				Thruster->PresentationRules.Add(Rule);
			}
			FCirrovaGraphModule& Node = Graph.Modules.AddDefaulted_GetRef();
			Node.StableId = T161ModuleId;
			Node.bEnabled = true;
			Node.LocalTransform = FTransform::Identity;
			Node.Module = Thruster;

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 250.0f);
			Harness.SpawnGround(Ground);
			OwnedActor = SpawnActorA(
				Harness.GetWorld(),
				Harness.MakeVehicleOnGround(Ground, 0.02f),
				MakeSetup(Definition.Get(), true));
			AddCheck(OwnedActor.IsValid(), TEXT("T161 测试 Actor 创建失败"));
			PhaseStart = Harness.GetTime();
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (IsFinished() || !OwnedActor.IsValid()) { return; }
			UCirrovaVehicleComponent* Component = OwnedActor->GetVehicleComponent();
			if (!Component) { return; }
			const double Now = Harness.GetTime();
			const auto Timeout = [this, Now](const TCHAR* Label)
			{
				if (Now - PhaseStart > 6.0)
				{
					AddFailure(FString::Printf(TEXT("T161 阶段超时：%s"), Label));
					Complete(TEXT(""));
					return true;
				}
				return false;
			};
			switch (Phase)
			{
			case EPhase::WaitReady:
				if (!Component->HasActiveVehicleDefinition() || Component->GetWheelStableId(0) == -1)
				{
					if (Timeout(TEXT("等待定义就绪"))) { return; }
					return;
				}
				AddCheck(Component->GetPresentationHandlerInstanceCount() >= 1,
					TEXT("T161 模块表现处理器未实例化"));
				FirstInstance = Cast<UTestPresentationHandlerFixture>(
					Component->FindPresentationHandlerInstance(T161ModuleId));
				AddCheck(FirstInstance.IsValid(), TEXT("T161 未找到表现处理器实例"));
				Phase = EPhase::Evaluate;
				PhaseStart = Now;
				break;
			case EPhase::Evaluate:
				if (!FirstInstance.IsValid()) { Fail(TEXT("T161 表现处理器实例丢失")); return; }
				if (FirstInstance->EvaluateCount < 1)
				{
					if (Timeout(TEXT("等待表现处理器求值"))) { return; }
					return;
				}
				AddCheck(FirstInstance->LastModuleStableId == T161ModuleId,
					TEXT("T161 表现处理器上下文模块 StableId 不符"));
				AddCheck(FirstInstance->LastModuleType == FName(TEXT("Thruster")),
					TEXT("T161 表现处理器上下文模块类型不符"));
				ReleaseBaseline = FirstInstance->ReleaseCount;
				Component->SetPresentationEnabled(false);
				Phase = EPhase::Disabled;
				PhaseStart = Now;
				break;
			case EPhase::Disabled:
				if (Component->GetPresentationHandlerInstanceCount() != 0)
				{
					if (Timeout(TEXT("等待表现处理器释放"))) { return; }
					return;
				}
				AddCheck(FirstInstance.IsValid() && FirstInstance->ReleaseCount > ReleaseBaseline,
					TEXT("T161 停用表现未释放处理器"));
				Component->SetPresentationEnabled(true);
				Phase = EPhase::Resume;
				PhaseStart = Now;
				break;
			case EPhase::Resume:
			{
				UCirrovaPresentationHandler* NewHandler = Component->FindPresentationHandlerInstance(
					T161ModuleId);
				if (!NewHandler)
				{
					if (Timeout(TEXT("等待表现处理器重建"))) { return; }
					return;
				}
				AddCheck(NewHandler != FirstInstance.Get(), TEXT("T161 恢复后未重建新处理器实例"));
				Phase = EPhase::Clear;
				PhaseStart = Now;
				break;
			}
			case EPhase::Clear:
			{
				TArray<FCirrovaDefinitionDiagnostic> ClearDiags;
				AddCheck(Component->TryClearVehicleDefinition(ClearDiags), TEXT("T161 清除定义失败"));
				AddCheck(Component->GetPresentationHandlerInstanceCount() == 0,
					TEXT("T161 清除定义后仍存在表现处理器"));
				Phase = EPhase::Done;
				Complete(TEXT("T161 模块实例表现处理器实例化/停用/恢复/清除通过"));
				break;
			}
			default: break;
			}
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreatePresentationHandlerScenario(const FString& Name)
{
	if (Name == TEXT("T161")) { return MakeUnique<FT161PresentationHandlerScenario>(); }
	return nullptr;
}
