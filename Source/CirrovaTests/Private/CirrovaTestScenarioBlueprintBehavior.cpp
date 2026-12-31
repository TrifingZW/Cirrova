#include "CirrovaTestScenarios.h"

#include "CirrovaTestGameplayBehaviors.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleTopology.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
#pragma region Common Helpers

	int32 CountGameplayDiagnostics(
		const TArray<FCirrovaGameplayDiagnostic>& Diagnostics,
		const FName Code
	)
	{
		int32 Count = 0;
		for (const FCirrovaGameplayDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Code == Code) { ++Count; }
		}
		return Count;
	}

	bool PlanHasBehaviorSlot(
		const FCirrovaGtPlan& Plan,
		const FName BehaviorId,
		const FName ModuleType,
		const int64 StableId,
		const int32 Order,
		const bool bRequiresPhysicsModule,
		const FName TemplateId
	)
	{
		for (const FCirrovaGtBehaviorSlot& Slot : Plan.Behaviors)
		{
			if (Slot.BehaviorId != BehaviorId) { continue; }
			if (!ModuleType.IsNone() && Slot.ModuleType != ModuleType) { return false; }
			if (StableId != 0 && Slot.ModuleStableId != StableId) { return false; }
			if (Order != 0 && Slot.Order != Order) { return false; }
			if (Slot.bRequiresPhysicsModule != bRequiresPhysicsModule) { return false; }
			if (!TemplateId.IsNone() && Slot.TemplateId != TemplateId) { return false; }
			return true;
		}
		return false;
	}

	bool TransitionContains(const TArray<FName>& Names, const FName Name)
	{
		for (const FName Entry : Names)
		{
			if (Entry == Name) { return true; }
		}
		return false;
	}

	bool TopologyCountsEqual(
		const FCirrovaRoleTopologySnapshot& Left,
		const FCirrovaRoleTopologySnapshot& Right
	)
	{
		return Left.GraphEdgeCount == Right.GraphEdgeCount
			&& Left.GraphPortCount == Right.GraphPortCount
			&& Left.RotationalIslandCount == Right.RotationalIslandCount;
	}

#pragma endregion

#pragma region T164 BlueprintNativeEvent Dispatch and Request Path

	class FT164BlueprintBehaviorScenario final : public FCirrovaTestScenario
	{
	public:
		FT164BlueprintBehaviorScenario() : FCirrovaTestScenario(TEXT("T164"), 25.0f) {}

	private:
		enum class EPhase
		{
			Warmup,
			ActiveWait,
			TimerWait,
			SignalWait,
			SignalChangedWait,
			ReplaceWait,
			ReleaseWait,
			Done
		};

		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		int32 StableEvalCount = 0;
		int32 DiscreteCount = 0;
		FName LastDiscreteKey;
		int64 LastDiscreteRequestId = 0;
		float LastDiscreteValue = 0.0f;
		int32 ImpulseCount = 0;
		int64 LastImpulseRequestId = 0;
		float LastImpulseStrength = 0.0f;
		FCirrovaRoleTopologySnapshot BaselineSnapshot;
		TStrongObjectPtr<UTestObservationProvider> Provider;
		TStrongObjectPtr<UTestBlueprintDispatchBehavior> TemplateV1;
		TStrongObjectPtr<UTestBlueprintDispatchBehavior> TemplateV2;
		TStrongObjectPtr<UTestBlueprintDispatchBehavior> InstanceA;

		UCirrovaVehicleComponent* GetComponent(FCirrovaTestHarness& Harness) const
		{
			ACirrovaTestVehicle* Vehicle = Harness.GetVehicle(0);
			return IsValid(Vehicle) ? Vehicle->GetVehicleComponent() : nullptr;
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = 1000.0f;
			ACirrovaTestVehicle* Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f),
				Setup
			);
			if (!Vehicle || !Vehicle->GetVehicleComponent() || !IsValid(Vehicle))
			{
				Fail(TEXT("T164 载具生成失败"));
				return;
			}
			Vehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
			Harness.SetVehicleLabel(0, TEXT("blueprint_native_dispatch"));

			UCirrovaVehicleComponent* Component = Vehicle->GetVehicleComponent();
			Component->SetPresentationEnabled(false);
			Component->SetGameplayDiscreteActionHandler(
				[this](const FCirrovaGameplayDiscreteActionRequest& Request)
				{
					++DiscreteCount;
					LastDiscreteKey = Request.ActionKey;
					LastDiscreteRequestId = Request.RequestId;
					LastDiscreteValue = Request.Value;
				});
			Component->SetGameplayImpulseHandler(
				[this](const FCirrovaGameplayImpulseRequest& Request)
				{
					++ImpulseCount;
					LastImpulseRequestId = Request.RequestId;
					LastImpulseStrength = Request.Strength;
				});

			UTestObservationProvider* RawProvider =
				NewObject<UTestObservationProvider>(Vehicle, TEXT("T164Provider"));
			Provider.Reset(RawProvider);
			RawProvider->Signal = 1.0f;
			Component->AddGameplayObservationProvider(
				FName(TEXT("T164Provider")),
				RawProvider,
				[RawProvider](FName Key, float& OutValue)
				{
					if (Key != FName(TEXT("T164.Signal"))) { return false; }
					++RawProvider->QueryCount;
					OutValue = RawProvider->Signal;
					return true;
				}
			);

			UTestBlueprintDispatchBehavior* RawV1 =
				NewObject<UTestBlueprintDispatchBehavior>(Vehicle);
			RawV1->BehaviorId = FName(TEXT("NativeDispatch"));
			RawV1->TargetModuleType = FName(TEXT("Engine"));
			RawV1->TargetModuleStableId = 16401;
			RawV1->bRequiresPhysicsModule = false;
			RawV1->Order = 5;
			RawV1->ObservationKey = FName(TEXT("T164.Signal"));
			RawV1->TimerTaskId = FName(TEXT("T164.Timer"));
			RawV1->TimerDelay = 0.8f;
			RawV1->ConfigTag = TEXT("v1");
			TemplateV1.Reset(RawV1);

			UTestBlueprintDispatchBehavior* RawV2 =
				NewObject<UTestBlueprintDispatchBehavior>(Vehicle);
			RawV2->BehaviorId = FName(TEXT("NativeDispatch"));
			RawV2->TargetModuleType = FName(TEXT("Engine"));
			RawV2->TargetModuleStableId = 16401;
			RawV2->bRequiresPhysicsModule = false;
			RawV2->Order = 5;
			RawV2->ObservationKey = FName(TEXT("T164.Signal"));
			RawV2->TimerTaskId = FName(TEXT("T164.Timer"));
			RawV2->TimerDelay = 5.0f;
			RawV2->ConfigTag = TEXT("v2");
			TemplateV2.Reset(RawV2);
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			UCirrovaVehicleComponent* Component = GetComponent(Harness);
			if (!Component)
			{
				if (Phase == EPhase::Done) { return; }
				Fail(TEXT("T164 丢失载具组件"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				if (Component->GetAppliedModuleRevision() <= 0
					|| Component->GetConfirmedModuleRevision() <= 0
					|| Harness.GetRegisteredVehicleCount() < 1)
				{
					if (Elapsed > 4.0f) { Fail(TEXT("T164 初始修订未就绪")); }
					return;
				}
				BaselineSnapshot = Component->GetRoleTopologySnapshot();
				Component->SetGameplayBehaviorTemplates({ TemplateV1.Get() });
				Phase = EPhase::ActiveWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ActiveWait)
			{
				UTestBlueprintDispatchBehavior* Instance = Cast<UTestBlueprintDispatchBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 16401, FName(TEXT("NativeDispatch"))));
				if (!Instance || Instance->ActivateCount < 1 || !Instance->bActionsRequested
					|| DiscreteCount < 1 || ImpulseCount < 1)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T164 行为未激活或未发起请求")); }
					return;
				}
				InstanceA.Reset(Instance);
				AddCheck(Instance != TemplateV1.Get(),
					TEXT("T164 行为模板被直接当作实例使用"));
				AddCheck(TemplateV1->ResolveCount == 0 && TemplateV1->ActivateCount == 0
					&& TemplateV1->EvaluateCount == 0 && TemplateV1->TimerCount == 0
					&& TemplateV1->ReleaseCount == 0,
					TEXT("T164 模板/CDO 启动了生命周期或计时器"));
				AddCheck(Instance->ResolveCount == 1,
					TEXT("T164 OnResolve_Implementation 未恰好调用一次"));
				AddCheck(Instance->ActivateCount == 1,
					TEXT("T164 OnActivate_Implementation 未恰好调用一次"));
				AddCheck(Component->GetGameplaySubscriptionCount() == 1,
					TEXT("T164 GetSubscriptions_Implementation 订阅数量不匹配"));
				AddCheck(Component->GetGameplayTimerCount() == 1,
					TEXT("T164 OnActivate_Implementation 计时器数量不匹配"));
				AddCheck(Instance->bControlResult,
					TEXT("T164 RequestControl 入队失败"));
				AddCheck(Instance->bEventResult,
					TEXT("T164 EmitEvent 入队失败"));
				AddCheck(Instance->bDiscreteFirst && !Instance->bDiscreteDuplicate,
					TEXT("T164 离散动作请求/去重结果不匹配"));
				AddCheck(Instance->bImpulseFirst && !Instance->bImpulseDuplicate,
					TEXT("T164 径向冲量请求/去重结果不匹配"));
				AddCheck(DiscreteCount == 1 && LastDiscreteKey == FName(TEXT("T164.Click"))
					&& LastDiscreteRequestId == 1641
					&& FMath::IsNearlyEqual(LastDiscreteValue, 1.5f),
					TEXT("T164 离散动作处理器结果不匹配"));
				AddCheck(ImpulseCount == 1 && LastImpulseRequestId == 1643
					&& FMath::IsNearlyEqual(LastImpulseStrength, 100.0f),
					TEXT("T164 径向冲量处理器结果不匹配"));

				const TMap<FName, float> Controls = Component->GetGameplayControlRequests();
				const float* Throttle = Controls.Find(FName(TEXT("T164.Throttle")));
				AddCheck(Throttle && FMath::IsNearlyEqual(*Throttle, 0.35f, 1.0e-4f),
					TEXT("T164 持续控制请求缺失"));

				bool bFoundEvent = false;
				for (const FCirrovaGameplayEvent& Event : Component->GetGameplayEvents())
				{
					if (Event.Key != FName(TEXT("T164.Event"))) { continue; }
					bFoundEvent = Event.RequestId == 1642
						&& Event.SourceBehaviorId == FName(TEXT("NativeDispatch"))
						&& FMath::IsNearlyEqual(Event.Value, 1.0f);
				}
				AddCheck(bFoundEvent, TEXT("T164 玩法事件记录不匹配"));

				const TArray<FCirrovaGameplayDiagnostic> Diagnostics = Component->GetGameplayDiagnostics();
				AddCheck(CountGameplayDiagnostics(Diagnostics, FName(TEXT("Behavior.DuplicateRequest"))) >= 2,
					TEXT("T164 重复请求诊断缺失"));

				FCirrovaGtPlan AppliedPlan;
				const bool bPlanOk = Component->GetAppliedGtPlan(AppliedPlan);
				AddCheck(bPlanOk && AppliedPlan.Revision == Component->GetConfirmedModuleRevision(),
					TEXT("T164 已应用 GT 计划修订不匹配"));
				AddCheck(PlanHasBehaviorSlot(
						AppliedPlan,
						FName(TEXT("NativeDispatch")),
						FName(TEXT("Engine")),
						16401,
						5,
						false,
						FName(*TemplateV1->GetClass()->GetName())),
					TEXT("T164 纯玩法模块行为槽位声明缺失"));
				AddCheck(TopologyCountsEqual(BaselineSnapshot, Component->GetRoleTopologySnapshot()),
					TEXT("T164 纯 GT 行为改变了容器拓扑计数"));
				const FCirrovaGameplayBehaviorTransition Transition = Component->GetLastGameplayBehaviorTransition();
				AddCheck(TransitionContains(Transition.Added, FName(TEXT("NativeDispatch")))
					&& Transition.Removed.IsEmpty() && Transition.Migrated.IsEmpty(),
					TEXT("T164 行为激活迁移摘要不匹配"));
				ECirrovaBehaviorLifecycleState State = ECirrovaBehaviorLifecycleState::Released;
				AddCheck(Component->GetGameplayBehaviorState(
						FName(TEXT("Engine")), 16401, FName(TEXT("NativeDispatch")), State)
					&& State == ECirrovaBehaviorLifecycleState::Active,
					TEXT("T164 行为状态不是 Active"));

				StableEvalCount = Instance->EvaluateCount;
				Phase = EPhase::TimerWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::TimerWait)
			{
				UTestBlueprintDispatchBehavior* Instance = InstanceA.Get();
				if (!Instance)
				{
					Fail(TEXT("T164 计时器等待阶段丢失行为实例"));
					return;
				}
				if (Instance->TimerCount < 1)
				{
					if (Now - PhaseStart > 2.0) { Fail(TEXT("T164 OnTimer_Implementation 未触发")); }
					return;
				}
				AddCheck(Instance->TimerCount == 1,
					TEXT("T164 OnTimer_Implementation 触发次数不匹配"));
				AddCheck(Component->GetGameplayTimerCount() == 0,
					TEXT("T164 计时器到期后未移除"));
				StableEvalCount = Instance->EvaluateCount;
				Phase = EPhase::SignalWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::SignalWait)
			{
				if (Now - PhaseStart < 0.18) { return; }
				UTestBlueprintDispatchBehavior* Instance = InstanceA.Get();
				AddCheck(Instance && Instance->EvaluateCount == StableEvalCount,
					TEXT("T164 订阅源未变化时发生了多余求值"));
				if (Provider.IsValid())
				{
					Provider->Signal = 2.0f;
				}
				Phase = EPhase::SignalChangedWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::SignalChangedWait)
			{
				UTestBlueprintDispatchBehavior* Instance = InstanceA.Get();
				if (!Instance)
				{
					Fail(TEXT("T164 信号等待阶段丢失实例"));
					return;
				}
				if (Instance->EvaluateCount <= StableEvalCount)
				{
					if (Now - PhaseStart > 1.5)
					{
						Fail(TEXT("T164 订阅观测变化未触发求值"));
					}
					return;
				}
				AddCheck(Instance->EvaluateCount == StableEvalCount + 1,
					TEXT("T164 观测变化触发了重复求值"));
				AddCheck(FMath::IsNearlyEqual(Instance->LastValue, 2.0f, 1.0e-4f),
					TEXT("T164 读取到陈旧观测值"));
				AddCheck(Instance->ValidReadCount >= 2,
					TEXT("T164 有效观测读取次数不足"));
				Instance->RuntimeValue = 42;
				Component->SetGameplayBehaviorTemplates({ TemplateV2.Get() });
				Phase = EPhase::ReplaceWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ReplaceWait)
			{
				UTestBlueprintDispatchBehavior* Instance = Cast<UTestBlueprintDispatchBehavior>(
					Component->FindGameplayBehaviorInstance(
						FName(TEXT("Engine")), 16401, FName(TEXT("NativeDispatch"))));
				if (!Instance || Instance == InstanceA.Get() || Instance->ActivateCount < 1)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T164 配置变化未替换实例")); }
					return;
				}
				AddCheck(InstanceA.IsValid() && InstanceA->DeactivateCount == 1 && InstanceA->ReleaseCount == 1,
					TEXT("T164 替换时旧实例未恰好停用/释放一次"));
				AddCheck(Instance->Migrated == 1,
					TEXT("T164 配置变化时未调用 MigrateStateFrom_Implementation"));
				AddCheck(Instance->RuntimeValue == 42,
					TEXT("T164 迁移状态值不匹配"));
				AddCheck(Component->GetGameplaySubscriptionCount() == 1,
					TEXT("T164 替换行为重复订阅"));
				AddCheck(Component->GetGameplayTimerCount() == 1,
					TEXT("T164 替换行为计时器数量不匹配"));
				const FCirrovaGameplayBehaviorTransition Transition = Component->GetLastGameplayBehaviorTransition();
				AddCheck(TransitionContains(Transition.Migrated, FName(TEXT("NativeDispatch"))),
					TEXT("T164 迁移摘要缺失"));
				InstanceA.Reset(Instance);
				Component->ClearGameplayBehaviorTemplates();
				Phase = EPhase::ReleaseWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ReleaseWait)
			{
				if (Component->GetGameplayBehaviorInstanceCount() != 0
					|| Component->GetGameplaySubscriptionCount() != 0
					|| Component->GetGameplayTimerCount() != 0)
				{
					if (Now - PhaseStart > 2.0)
					{
						Fail(TEXT("T164 清除模板后未释放实例/订阅/计时器"));
					}
					return;
				}
				UTestBlueprintDispatchBehavior* Instance = InstanceA.Get();
				AddCheck(Instance && Instance->DeactivateCount == 1 && Instance->ReleaseCount == 1,
					TEXT("T164 OnDeactivate_Implementation/OnRelease_Implementation 未恰好调用一次"));
				AddMetric(TEXT("t164_discrete_calls"), DiscreteCount);
				AddMetric(TEXT("t164_impulse_calls"), ImpulseCount);
				AddMetric(TEXT("t164_evaluate_count"), Instance ? Instance->EvaluateCount : 0);
				Phase = EPhase::Done;
				Complete(TEXT("T164 BlueprintNativeEvent 入口派发与请求路径通过"));
				return;
			}
		}
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateBlueprintBehaviorScenario(const FString& Name)
{
	if (Name == TEXT("T164")) { return MakeUnique<FT164BlueprintBehaviorScenario>(); }
	return nullptr;
}
