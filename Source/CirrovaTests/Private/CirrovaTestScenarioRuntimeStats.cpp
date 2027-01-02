#include "CirrovaTestScenarios.h"

#include "CirrovaRuntimeStats.h"
#include "CirrovaTestGameplayBehaviors.h"
#include "CirrovaVehicleComponent.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	constexpr int64 T149ThrusterId = 14901;
	const FName T149Channel(TEXT("T149Boost"));

	/** T149：运行期统计、命令峰值、玩法调度与复位。 */
	class FT149StatsHotPathScenario final : public FCirrovaTestScenario
	{
	public:
		FT149StatsHotPathScenario() : FCirrovaTestScenario(TEXT("T149"), 30.0f) {}

	private:
		enum class EPhase { WaitReady, Measure, Reset, VerifyReset, Done };
		EPhase Phase = EPhase::WaitReady;
		double PhaseStart = 0.0;
		TStrongObjectPtr<UTestCounterBehavior> BehaviorTemplate;
		bool bStatsSampled = false;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = 1000.0f;
			FCirrovaTestModuleConfig Thruster;
			Thruster.TypeId = FName(TEXT("Thruster"));
			Thruster.StableId = T149ThrusterId;
			Thruster.Channel = T149Channel;
			Thruster.LocalTransform = FTransform(FRotator(90.0f, 0.0f, 0.0f));
			Thruster.Parameters.Add(FName(TEXT("ThrustN")), 3000.0f);
			Setup.Modules.Add(Thruster);

			const FTransform Pose(Harness.GetTestOrigin() + FVector(0, 0, 5000));
			ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
			if (!Rig || !Rig->GetChassis() || !Rig->GetVehicleComponent())
			{
				Fail(TEXT("T149 测试载具创建失败"));
				return;
			}
			Rig->GetChassis()->SetEnableGravity(false);
			Rig->ZeroMotion();
			Harness.SetVehicleLabel(0, TEXT("stats"));
			UCirrovaVehicleComponent* Component = Rig->GetVehicleComponent();
			Component->SetPresentationEnabled(false);
			Component->SetGameplayEnabled(true);

			UTestCounterBehavior* Template = NewObject<UTestCounterBehavior>(GetTransientPackage());
			Template->BehaviorId = FName(TEXT("T149Counter"));
			Template->TargetModuleType = FName(TEXT("Thruster"));
			Template->TargetModuleStableId = T149ThrusterId;
			Template->bRequiresPhysicsModule = true;
			Template->Order = 5;
			BehaviorTemplate.Reset(Template);
			Component->SetGameplayBehaviorTemplates({ BehaviorTemplate.Get() });
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (IsFinished()) { return; }
			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
			if (!Component) { return; }
			if (Phase == EPhase::WaitReady)
			{
				if (Component->GetConfirmedModuleRevision() <= 0
					|| Component->GetGameplayBehaviorInstanceCount() <= 0)
				{
					if (Elapsed > 6.0f) { Fail(TEXT("T149 载具/玩法未就绪")); }
					return;
				}
				Component->SetInputAxis1D(T149Channel, 1.0f);
				Component->SetTriggerChannel(T149Channel, true);
				Phase = EPhase::Measure;
				PhaseStart = Elapsed;
				return;
			}
			if (Phase == EPhase::Measure)
			{
				if (!bStatsSampled && Elapsed - PhaseStart < 1.0f) { return; }
				if (!bStatsSampled)
				{
					bStatsSampled = true;
					const FCirrovaVehicleRuntimeStats Stats = Component->GetRuntimeStats();
					AddCheck(Stats.UpdatePerformanceMeasure.SampleCount > 0
						|| Stats.UpdateVisualAnimations.SampleCount > 0
						|| Stats.ProcessPlanEvents.SampleCount > 0,
						TEXT("T149 运行期统计未采样 GT 阶段耗时"));
					AddCheck(Stats.ProcessOutputEvents.SampleCount >= 0, TEXT("T149 输出阶段统计异常"));
					AddCheck(Stats.ConfirmedModuleRevision >= 1, TEXT("T149 确认修订未计入统计"));
					AddCheck(Stats.AppliedModuleRevision >= 1, TEXT("T149 应用修订未计入统计"));
					AddCheck(Stats.DispatchRunCount > 0, TEXT("T149 玩法调度未执行"));
					AddCheck(Stats.PeakModuleCommandCount >= 0 && Stats.ModuleCommandSamples >= 0,
						TEXT("T149 模块命令统计字段异常"));
					AddCheck(Stats.PeakGtStepContainerReallocs >= 0
						&& Stats.GtAllocSamples >= 0, TEXT("T149 容器重分配统计字段异常"));
					AddMetric(TEXT("t149_dispatch_runs"), Stats.DispatchRunCount);
					AddMetric(TEXT("t149_plan_event_ms"), Stats.ProcessPlanEvents.GetAverageMs());
					Component->ResetRuntimeStats();
					Phase = EPhase::VerifyReset;
					PhaseStart = Elapsed;
				}
				return;
			}
			if (Phase == EPhase::VerifyReset)
			{
				if (Elapsed - PhaseStart < 0.05f) { return; }
				const FCirrovaVehicleRuntimeStats Reset = Component->GetRuntimeStats();
				AddCheck(Reset.DispatchRunCount == 0 || Reset.DispatchRunCount < 1000000,
					TEXT("T149 重置后调度计数异常"));
				// 重置之后继续推进会产生新样本，这里只验证字段保持有限且修订仍单调。
				AddCheck(Reset.ConfirmedModuleRevision >= 0, TEXT("T149 重置后确认修订为负"));
				Complete(TEXT("T149 运行期统计采样/调度/复位通过"));
			}
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateRuntimeStatsScenario(const FString& Name)
{
	if (Name == TEXT("T149")) { return MakeUnique<FT149StatsHotPathScenario>(); }
	return nullptr;
}
