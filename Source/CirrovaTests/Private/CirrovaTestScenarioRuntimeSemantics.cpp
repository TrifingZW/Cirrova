#include "CirrovaTestScenarios.h"

#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaModuleGraphCompiler.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaPlanRevision.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleRuntime.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	FCirrovaTestModuleConfig MakeSemanticThruster(const int64 StableId, const FName TypeId)
	{
		FCirrovaTestModuleConfig Config;
		Config.TypeId = TypeId;
		Config.StableId = StableId;
		Config.Channel = FName(TEXT("T145Channel"));
		Config.LocalTransform = FTransform::Identity;
		Config.Parameters.Add(FName(TEXT("ThrustN")), 1000.0f);
		return Config;
	}

	/** T145：模块图编译器计划修订账本、布局查询与触发电平。 */
	class FT145PlanRevisionLedgerScenario final : public FCirrovaTestScenario
	{
	public:
		FT145PlanRevisionLedgerScenario() : FCirrovaTestScenario(TEXT("T145"), 10.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			TArray<FCirrovaTestModuleConfig> Configs;
			Configs.Add(MakeSemanticThruster(14501, FName(TEXT("Thruster"))));
			Configs.Add(MakeSemanticThruster(14502, FName(TEXT("Firework"))));
			TStrongObjectPtr<UCirrovaModuleGraph> Graph(MakeModuleGraphFromConfigs(Configs));
			AddCheck(Graph.IsValid(), TEXT("T145 模块图创建失败"));
			if (!Graph.IsValid())
			{
				Complete(TEXT(""));
				return;
			}
			TArray<FCirrovaInputContractEntry> Contract;
			FCirrovaInputContractEntry Channel;
			Channel.Name = FName(TEXT("T145Channel"));
			Channel.Type = ECirrovaInputContractValueType::Float;
			Channel.MinValue = 0.0f;
			Channel.MaxValue = 1.0f;
			Channel.DefaultScalar = 0.0f;
			Contract.Add(Channel);
			FCirrovaInputContractEntry Extra;
			Extra.Name = FName(TEXT("T145Extra"));
			Extra.Type = ECirrovaInputContractValueType::Float;
			Extra.MinValue = 0.0f;
			Extra.MaxValue = 1.0f;
			Extra.DefaultScalar = 0.0f;
			Contract.Add(Extra);

			FCirrovaModuleGraphCompiler Compiler;
			Compiler.SetHostCapabilities(0);
			Compiler.SetInitialRevision(5);
			Compiler.SetInputContract(Contract);
			FString Error;
			AddCheck(Compiler.Compile(*Graph, Contract, true, Error),
				TEXT("T145 首次编译失败：") + Error);
			AddCheck(Compiler.GetPlan().IsValid() && Compiler.GetPlan()->Simulator != nullptr,
				TEXT("T145 首次编译未生成计划/仿真器"));
			AddCheck(Compiler.GetLatestRevision() == 5, TEXT("T145 初始修订号不符"));
			AddCheck(Compiler.GetInputContract().Num() == 2, TEXT("T145 输入契约数量不符"));
			AddCheck(Compiler.GetLastDiagnostics().IsEmpty(), TEXT("T145 成功编译存在诊断"));

			FCirrovaPlanRevisionLayout Layout5;
			AddCheck(Compiler.FindRevisionLayout(5, Layout5), TEXT("T145 未找到修订 5 布局"));
			AddCheck(Layout5.Revision == 5 && Layout5.Modules.Num() == 2,
				TEXT("T145 修订 5 布局模块数量不符"));
			AddCheck(!Compiler.FindRevisionLayout(4, Layout5), TEXT("T145 不应找到未发布修订布局"));

			uint32 ModeId = 0;
			uint32 ClassMask = 0;
			AddCheck(Compiler.GetResolvedMode(14501, ModeId, ClassMask),
				TEXT("T145 模块 14501 应有有效执行模式条目"));
			AddCheck(!Compiler.GetResolvedMode(99999, ModeId, ClassMask),
				TEXT("T145 不存在模块不应返回执行模式"));

			// 触发电平：名称通道、钳制与未知通道拒绝。
			AddCheck(Compiler.SetTriggerLevel(FName(TEXT("T145Channel")), 2.5f),
				TEXT("T145 设置已知通道触发电平失败"));
			AddCheck(Compiler.SetTriggerLevel(FName(TEXT("T145Unknown")), 0.5f) == false,
				TEXT("T145 未知通道应拒绝"));
			AddCheck(Compiler.SetTrigger(FName(TEXT("T145Channel")), false),
				TEXT("T145 设置布尔触发失败"));
			AddCheck(Compiler.SetTriggerLevel(0, 0.75f), TEXT("T145 按模块索引设置触发电平失败"));
			AddCheck(Compiler.SetTriggerLevel(99, 0.5f) == false, TEXT("T145 越界模块索引应拒绝"));
			Compiler.ResetLevels();

			// 增量编译：增加模块发布修订 6 并保留布局历史。
			Configs.Add(MakeSemanticThruster(14503, FName(TEXT("Thruster"))));
			TStrongObjectPtr<UCirrovaModuleGraph> Graph2(MakeModuleGraphFromConfigs(Configs));
			AddCheck(Compiler.Compile(*Graph2, Contract, false, Error),
				TEXT("T145 第二次编译失败：") + Error);
			AddCheck(Compiler.GetLatestRevision() == 6, TEXT("T145 第二次编译修订号不符"));
			FCirrovaPlanRevisionLayout Layout6;
			AddCheck(Compiler.FindRevisionLayout(6, Layout6) && Layout6.Modules.Num() == 3,
				TEXT("T145 修订 6 布局模块数量不符"));
			AddCheck(Compiler.FindRevisionLayout(5, Layout5) && Layout5.Modules.Num() == 2,
				TEXT("T145 修订 5 布局未保留"));

			// 失败编译保留旧计划与修订。
			TStrongObjectPtr<UCirrovaModuleGraph> BadGraph(
				NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
			FCirrovaGraphModule& BadNode = BadGraph->Modules.AddDefaulted_GetRef();
			BadNode.StableId = 1;
			BadNode.Module = nullptr;
			AddCheck(!Compiler.Compile(*BadGraph, Contract, false, Error) && !Error.IsEmpty(),
				TEXT("T145 缺少模块实例的图编译应失败"));
			AddCheck(Compiler.GetLatestRevision() == 6, TEXT("T145 失败编译改变了修订号"));
			AddCheck(!Compiler.GetLastDiagnostics().IsEmpty(), TEXT("T145 失败编译无诊断"));
			AddCheck(Compiler.Compile(nullptr, Contract, false, Error) == false,
				TEXT("T145 空指针编译应失败"));
			Complete(TEXT("T145 编译器修订账本/布局历史/触发电平/失败保留通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T146：运行期连续模块图提交的修订合并与确认。 */
	class FT146JoinRevisionScenario final : public FCirrovaTestScenario
	{
	public:
		FT146JoinRevisionScenario() : FCirrovaTestScenario(TEXT("T146"), 40.0f) {}

	private:
		enum class EPhase { WaitReady, SubmitJoin, WaitConfirmed, Done };

		EPhase Phase = EPhase::WaitReady;
		double PhaseStart = 0.0;
		int64 BaseRevision = 0;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;
			const FTransform Pose(Harness.GetTestOrigin() + FVector(0, 0, 5000));
			ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
			if (!Rig || !Rig->GetChassis() || !Rig->GetVehicleComponent())
			{
				Fail(TEXT("T146 测试载具创建失败"));
				return;
			}
			Rig->GetChassis()->SetEnableGravity(false);
			Rig->ZeroMotion();
			Harness.SetVehicleLabel(0, TEXT("revision_join"));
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
					|| Component->GetAppliedModuleRevision() <= 0)
				{
					if (Elapsed > 5.0f) { Fail(TEXT("T146 初始模块修订未确认")); }
					return;
				}
				BaseRevision = Component->GetConfirmedModuleRevision();
				TArray<FCirrovaTestModuleConfig> ConfigsA;
				ConfigsA.Add(MakeSemanticThruster(14601, FName(TEXT("Thruster"))));
				TArray<FCirrovaTestModuleConfig> ConfigsB;
				ConfigsB.Add(MakeSemanticThruster(14602, FName(TEXT("Firework"))));
				TStrongObjectPtr<UCirrovaModuleGraph> GraphA(Rig->BuildModuleGraph(ConfigsA));
				TStrongObjectPtr<UCirrovaModuleGraph> GraphB(Rig->BuildModuleGraph(ConfigsB));
				FString ErrorA;
				FString ErrorB;
				const bool bAcceptedA = Component->TrySetModuleGraph(GraphA.Get(), ErrorA);
				const bool bAcceptedB = Component->TrySetModuleGraph(GraphB.Get(), ErrorB);
				AddCheck(bAcceptedA, TEXT("T146 提交模块图 A 失败：") + ErrorA);
				AddCheck(bAcceptedB, TEXT("T146 提交模块图 B 失败：") + ErrorB);
				if (!bAcceptedA || !bAcceptedB) { return; }
				Phase = EPhase::WaitConfirmed;
				PhaseStart = Elapsed;
				return;
			}
			if (Phase == EPhase::WaitConfirmed)
			{
				const int64 Confirmed = Component->GetConfirmedModuleRevision();
				if (Confirmed <= BaseRevision)
				{
					if (Elapsed - PhaseStart > 6.0f) { Fail(TEXT("T146 连续提交修订未确认")); }
					return;
				}
				AddCheck(Confirmed >= BaseRevision + 1, TEXT("T146 修订未前进"));
				AddCheck(Component->GetAppliedModuleRevision() == Confirmed,
					TEXT("T146 应用修订与确认修订不一致"));
				FCirrovaGtPlan Plan;
				AddCheck(Component->GetGtPlanForRevision(Confirmed, Plan) && Plan.Revision == static_cast<uint64>(Confirmed),
					TEXT("T146 无法按精确修订查询 GT 计划"));
				AddCheck(Component->GetActiveWheelConfigs().Num() == 4,
					TEXT("T146 连续提交后轮配置丢失"));
				Complete(TEXT("T146 连续模块图提交修订合并与精确计划查询通过"));
			}
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateRuntimeSemanticsScenario(const FString& Name)
{
	if (Name == TEXT("T145")) { return MakeUnique<FT145PlanRevisionLedgerScenario>(); }
	if (Name == TEXT("T146")) { return MakeUnique<FT146JoinRevisionScenario>(); }
	return nullptr;
}
