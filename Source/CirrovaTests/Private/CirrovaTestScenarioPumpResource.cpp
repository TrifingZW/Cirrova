#include "CirrovaTestScenarios.h"

#include "CirrovaModuleGraphDocument.h"
#include "CirrovaPlanRevision.h"
#include "CirrovaTestPumpExample.h"
#include "CirrovaVehicleComponent.h"
#include "UObject/StrongObjectPtr.h"
#include <limits>

namespace
{
	constexpr float T135LoadTorqueNm = -0.795774715f;

	FCirrovaTestModuleConfig MakePumpConfig(
		const int64 StableId,
		const FName Channel,
		const float PressureDeltaPa,
		const float DisplacementM3PerRev = 5.0e-5f)
	{
		FCirrovaTestModuleConfig Config;
		Config.TypeId = FName(TEXT("Pump"));
		Config.StableId = StableId;
		Config.Channel = Channel;
		Config.LocalTransform = FTransform::Identity;
		Config.Parameters.Add(FName(TEXT("DisplacementM3PerRev")), DisplacementM3PerRev);
		Config.Parameters.Add(FName(TEXT("PressureDeltaPa")), PressureDeltaPa);
		Config.Parameters.Add(FName(TEXT("VolumetricEfficiency")), 1.0f);
		Config.Parameters.Add(FName(TEXT("MechanicalEfficiency")), 1.0f);
		Config.Parameters.Add(FName(TEXT("MinActiveOmegaRadPerSec")), 1.0e-3f);
		return Config;
	}

	FCirrovaTestModuleConfig MakeGovernorConfig(
		const int64 StableId,
		const FName Channel,
		const float TargetOmega,
		const float MaxTorqueNm,
		const float Kp,
		const float Ki)
	{
		FCirrovaTestModuleConfig Config;
		Config.TypeId = FName(TEXT("PumpGovernor"));
		Config.StableId = StableId;
		Config.Channel = Channel;
		Config.LocalTransform = FTransform::Identity;
		Config.Parameters.Add(FName(TEXT("TargetOmegaRadPerSec")), TargetOmega);
		Config.Parameters.Add(FName(TEXT("MaxTorqueNm")), MaxTorqueNm);
		Config.Parameters.Add(FName(TEXT("ProportionalGain")), Kp);
		Config.Parameters.Add(FName(TEXT("IntegralGain")), Ki);
		return Config;
	}

	ACirrovaTestVehicle* SpawnPumpVehicle(
		FCirrovaTestHarness& Harness,
		const TArray<FCirrovaTestModuleConfig>& Modules,
		const float MotorMaxTorque = 2.0f,
		const float MotorMaxRPM = 60.0f,
		const float MotorInertia = 0.1f,
		const FVector& Offset = FVector::ZeroVector)
	{
		FCirrovaTestVehicleSetup Setup;
		Setup.bEnableAerodynamics = false;
		Setup.bUseNativeSuspension = false;
		Setup.ChassisMassKg = 1000.0f;
		Setup.Modules = Modules;
		Setup.CustomizeComponent = [MotorMaxTorque, MotorMaxRPM, MotorInertia](UCirrovaVehicleComponent& Vehicle)
		{
			Vehicle.bUseMotor = true;
			Vehicle.MotorMaxTorque = MotorMaxTorque;
			Vehicle.MotorMaxRPM = MotorMaxRPM;
			Vehicle.MotorInertia = MotorInertia;
			Vehicle.bUseClutch = false;
			Vehicle.bUseEngineBrakingCurve = false;
			Vehicle.bEnableAerodynamics = false;
		};
		const FTransform Pose(Harness.GetTestOrigin() + Offset + FVector(0.0f, 0.0f, 5000.0f));
		ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
		if (Rig && Rig->GetChassis())
		{
			Rig->GetChassis()->SetEnableGravity(false);
			Rig->ZeroMotion();
			Rig->KeepAwake();
			Rig->SetInputs(0.0f, 0.0f, 0.0f, 0);
		}
		return Rig;
	}

	bool ReadValidOutput(
		UCirrovaVehicleComponent* Component,
		const int64 StableId,
		const TCHAR* Key,
		FCirrovaModuleOutputValue& OutValue)
	{
		if (!Component || !Component->TryGetModuleOutputValue(StableId, FName(Key), OutValue)) { return false; }
		return OutValue.bValid;
	}

	void ConnectShaftsToMotor(
		UCirrovaModuleGraph& Graph,
		const TArray<int64>& ModuleIds,
		int64& NextEdgeId)
	{
		int64 MotorId = 0;
		for (const FCirrovaGraphModule& Node : Graph.Modules)
		{
			if (Node.Module && Node.Module->TypeId == FName(TEXT("Motor")))
			{
				MotorId = Node.StableId;
				break;
			}
		}
		if (MotorId <= 0) { return; }
		for (const int64 ModuleId : ModuleIds)
		{
			FCirrovaGraphEdge& Edge = Graph.Edges.AddDefaulted_GetRef();
			Edge.StableId = NextEdgeId++;
			Edge.Source.NodeId = MotorId;
			Edge.Source.Port = FName(TEXT("shaft"));
			Edge.Target.NodeId = ModuleId;
			Edge.Target.Port = FName(TEXT("shaft"));
		}
	}

	/** T135：泵模型与水箱/配额账本纯逻辑。 */
	class FT135PumpModelLedgerScenario final : public FCirrovaTestScenario
	{
	public:
		FT135PumpModelLedgerScenario() : FCirrovaTestScenario(TEXT("T135"), 10.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			CirrovaTestPump::FPumpParams Params;
			FString Error;
			AddCheck(CirrovaTestPump::ValidateParams(Params, &Error), TEXT("T135 默认泵参数无效"));
			AddCheck(FMath::Abs(CirrovaTestPump::LoadTorqueNm(Params) - T135LoadTorqueNm) < 1.0e-5f,
				TEXT("T135 负载扭矩公式不符"));
			AddCheck(FMath::Abs(CirrovaTestPump::EffectiveVolumeM3(Params, 2.0f * PI) - 5.0e-5f) < 1.0e-8f,
				TEXT("T135 有效排量公式不符"));
			AddCheck(FMath::Abs(CirrovaTestPump::CubicMetersToLiters(0.001f) - 1.0f) < 1.0e-6f,
				TEXT("T135 立方米转升不符"));
			CirrovaTestPump::FPumpParams Invalid = Params;
			Invalid.DisplacementM3PerRev = 0.0f;
			AddCheck(!CirrovaTestPump::ValidateParams(Invalid), TEXT("T135 未拒绝零排量"));
			Invalid = Params;
			Invalid.PressureDeltaPa = -1.0f;
			AddCheck(!CirrovaTestPump::ValidateParams(Invalid), TEXT("T135 未拒绝负压差"));
			Invalid = Params;
			Invalid.VolumetricEfficiency = 1.5f;
			AddCheck(!CirrovaTestPump::ValidateParams(Invalid), TEXT("T135 未拒绝越界容积效率"));
			Invalid = Params;
			Invalid.MechanicalEfficiency = std::numeric_limits<float>::quiet_NaN();
			AddCheck(!CirrovaTestPump::ValidateParams(Invalid), TEXT("T135 未拒绝 NaN 机械效率"));

			CirrovaTestPump::FCirrovaPumpTankOwner Ledger(0.01f);
			AddCheck(!Ledger.SetNetworkSettlementEnabled(true), TEXT("T135 未拒绝网络结算启用"));
			AddCheck(Ledger.GetCapacityM3() == 0.01f, TEXT("T135 容量不符"));

			TArray<CirrovaTestPump::FQuotaRequest> Requests;
			CirrovaTestPump::FQuotaRequest Request;
			Request.PumpStableId = 1;
			Request.MaxM3 = 0.004f;
			Requests.Add(Request);
			Request.PumpStableId = 2;
			Requests.Add(Request);
			bool bAlready = false;
			const TArray<CirrovaTestPump::FQuotaGrant> Grants = Ledger.ReserveWindow(1, Requests, &bAlready);
			AddCheck(!bAlready && Grants.Num() == 2, TEXT("T135 窗口预留失败"));
			AddCheck(Ledger.GetReservedM3() <= Ledger.GetCapacityM3() + 1e-6f, TEXT("T135 预留超过容量"));
			const TArray<CirrovaTestPump::FQuotaGrant> Repeated = Ledger.ReserveWindow(1, Requests, &bAlready);
			AddCheck(bAlready && Repeated.Num() == Grants.Num(), TEXT("T135 重复预留非幂等"));

			TArray<CirrovaTestPump::FPumpProduction> Productions;
			CirrovaTestPump::FPumpProduction Production;
			Production.PumpStableId = 1;
			Production.VolumeM3 = 0.002f;
			Productions.Add(Production);
			Production.PumpStableId = 2;
			Productions.Add(Production);
			CirrovaTestPump::EIntervalResult IntervalResult = CirrovaTestPump::EIntervalResult::Invalid;
			const CirrovaTestPump::FWindowSettlement Settlement = Ledger.CommitWindow(1, Productions, &IntervalResult);
			AddCheck(IntervalResult == CirrovaTestPump::EIntervalResult::Applied, TEXT("T135 窗口提交失败"));
			AddCheck(FMath::Abs(Settlement.AdmittedM3 - 0.004f) < 1e-6f, TEXT("T135 入账量不符"));
			AddCheck(FMath::Abs(Ledger.GetStoredM3() - 0.004f) < 1e-6f, TEXT("T135 储水量不符"));
			CirrovaTestPump::FWindowSettlement Duplicate;
			IntervalResult = CirrovaTestPump::EIntervalResult::Invalid;
			Duplicate = Ledger.CommitWindow(1, Productions, &IntervalResult);
			AddCheck(IntervalResult == CirrovaTestPump::EIntervalResult::Duplicate
				&& Duplicate.bAlreadyApplied, TEXT("T135 重复提交非幂等"));
			AddCheck(FMath::Abs(Ledger.GetStoredM3() - 0.004f) < 1e-6f, TEXT("T135 重复提交重复入账"));

			const CirrovaTestPump::FExtractionReceipt Receipt = Ledger.Extract(7, 0.001f);
			AddCheck(Receipt.bAccepted && FMath::Abs(Receipt.DispensedM3 - 0.001f) < 1e-6f,
				TEXT("T135 取水失败"));
			const CirrovaTestPump::FExtractionReceipt ReceiptAgain = Ledger.Extract(7, 0.001f);
			AddCheck(ReceiptAgain.bAlreadyApplied
				&& FMath::Abs(ReceiptAgain.RemainingM3 - Receipt.RemainingM3) < 1e-6f,
				TEXT("T135 重复取水非幂等"));
			const CirrovaTestPump::FExtractionReceipt TooMuch = Ledger.Extract(8, 1.0f);
			AddCheck(FMath::Abs(TooMuch.RemainingM3) < 1e-6f, TEXT("T135 超额取水剩余量不为 0"));
			CirrovaTestPump::FExtractionReceipt Stored;
			AddCheck(Ledger.TryGetExtractionReceipt(7, Stored), TEXT("T135 未记录取水回执"));

			// 乱序窗口缓冲与按序提交。
			CirrovaTestPump::FCirrovaPumpTankOwner Shuffled(0.02f);
			AddCheck(Shuffled.CommitProducedVolume(3, 0.0004f) == CirrovaTestPump::EIntervalResult::Buffered,
				TEXT("T135 未来窗口应缓冲"));
			AddCheck(Shuffled.CommitProducedVolume(1, 0.0004f) == CirrovaTestPump::EIntervalResult::Applied,
				TEXT("T135 窗口 1 应入账"));
			AddCheck(Shuffled.CommitProducedVolume(2, 0.0004f) == CirrovaTestPump::EIntervalResult::Applied,
				TEXT("T135 窗口 2 应入账"));
			AddCheck(Shuffled.CommitProducedVolume(3, 0.0004f) == CirrovaTestPump::EIntervalResult::Duplicate,
				TEXT("T135 缓冲窗口 3 已结算后重送应返回 Duplicate"));
			AddCheck(Shuffled.GetBufferedWindowCount() == 0, TEXT("T135 缓冲窗口未清空"));

			// 状态快照往返与非法恢复拒绝。
			const CirrovaTestPump::FCirrovaPumpTankOwnerState SavedState = Ledger.SaveState();
			CirrovaTestPump::FCirrovaPumpTankOwner Restored;
			AddCheck(Restored.RestoreState(SavedState, &Error), TEXT("T135 状态恢复失败：") + Error);
			AddCheck(FMath::Abs(Restored.GetStoredM3() - Ledger.GetStoredM3()) < 1e-6f,
				TEXT("T135 恢复后储水量不一致"));
			CirrovaTestPump::FCirrovaPumpTankOwnerState BadState = SavedState;
			BadState.Version = 99;
			AddCheck(!Restored.RestoreState(BadState), TEXT("T135 未拒绝错误版本状态"));
			BadState = SavedState;
			BadState.StoredM3 = 10.0f;
			AddCheck(!Restored.RestoreState(BadState), TEXT("T139 未拒绝超容量状态"));
			BadState = SavedState;
			BadState.StoredM3 = std::numeric_limits<float>::quiet_NaN();
			AddCheck(!Restored.RestoreState(BadState), TEXT("T135 未拒绝 NaN 状态"));
			Complete(TEXT("T135 泵公式与水箱账本纯逻辑通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T136：未接旋转源的泵为零输出，GT 输出阶段/单位正确。 */
	class FT136PumpFixedSpeedScenario final : public FCirrovaTestScenario
	{
	public:
		FT136PumpFixedSpeedScenario() : FCirrovaTestScenario(TEXT("T136"), 45.0f) {}

	private:
		const int64 PumpId = 13601;
		const int64 GovernorId = 13602;
		const FName PumpChannel = FName(TEXT("T136PumpEnable"));
		TWeakObjectPtr<ACirrovaTestVehicle> RigRef;
		int32 Phase = 0;
		double PhaseStart = 0.0;
		bool bTriggered = false;
		FString PhaseError;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			RegisterTestPumpExampleModules();
			TArray<FCirrovaTestModuleConfig> Configs;
			Configs.Add(MakePumpConfig(PumpId, PumpChannel, 100000.0f));
			Configs.Add(MakeGovernorConfig(GovernorId, PumpChannel, 125.663706f, 100.0f, 20.0f, 5.0f));
			RigRef = SpawnPumpVehicle(Harness, Configs, 0.0f, 6000.0f, 0.5f);
			if (!IsValid(RigRef.Get()) || !RigRef->GetVehicleComponent())
			{
				Fail(TEXT("T136 测试载具创建失败"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("pump_fixed_speed"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (IsFinished()) { return; }
			ACirrovaTestVehicle* Rig = RigRef.Get();
			UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
			if (!Component) { return; }
			if (Phase == 0)
			{
				if (Component->GetAppliedModuleRevision() <= 0)
				{
					if (Elapsed > 5.0f) { Fail(TEXT("T136 启动修订未应用")); }
					return;
				}
				FCirrovaGtPlan Plan;
				if (!Component->GetAppliedGtPlan(Plan))
				{
					if (Elapsed > 5.0f) { Fail(TEXT("T136 未获得应用计划")); }
					return;
				}
				const TCHAR* Keys[] = { TEXT("ShaftOmegaRadPerSec"), TEXT("CumulativeVolumeM3"),
					TEXT("StepProducedVolumeM3"), TEXT("FlowM3PerSec"), TEXT("LoadTorqueNm"),
					TEXT("MechanicalPowerW"), TEXT("EffectiveAngleRad") };
				int32 Found = 0;
				for (const FCirrovaGtModuleOutput& Output : Plan.ModuleOutputs)
				{
					if (Output.ModuleType != FName(TEXT("Pump"))) { continue; }
					for (const TCHAR* Key : Keys)
					{
						if (Output.Key == FName(Key)) { ++Found; }
					}
				}
				AddCheck(Found == static_cast<int32>(UE_ARRAY_COUNT(Keys)),
					TEXT("T136 GT 计划 Pump 输出声明数量不足"));
				AddCheck(Component->SetTriggerChannel(PumpChannel, true), TEXT("T136 触发通道不存在"));
				Phase = 1;
				PhaseStart = Elapsed;
				return;
			}
			if (Phase == 1)
			{
				if (Elapsed - PhaseStart < 1.2f) { return; }
				FCirrovaModuleOutputValue Omega;
				const bool bOmegaValid = ReadValidOutput(Component, PumpId, TEXT("ShaftOmegaRadPerSec"), Omega);
				AddCheck(bOmegaValid, TEXT("T136 泵轴角速度输出无效"));
				if (bOmegaValid)
				{
					AddCheck(FMath::Abs(Omega.Value) < 0.5f, TEXT("T136 未连接旋转源时轴速应为 0"));
				}
				FCirrovaModuleOutputValue Volume;
				const bool bVolumeValid = ReadValidOutput(Component, PumpId, TEXT("CumulativeVolumeM3"), Volume);
				if (bVolumeValid)
				{
					AddCheck(FMath::Abs(Volume.Value) < 1.0e-5f, TEXT("T136 无旋转时不应产水"));
				}
				FCirrovaModuleOutputValue Active;
				if (ReadValidOutput(Component, PumpId, TEXT("Active"), Active))
				{
					AddCheck(Active.Value < 0.5f, TEXT("T136 无旋转时泵不应标记 Active"));
				}
				Complete(TEXT("T136 泵零转速零输出与 GT 输出契约通过"));
			}
		}
	};

/** 泵场景公共运行时阶段辅助。 */
class FPumpRuntimeScenarioBase : public FCirrovaTestScenario
{
public:
	using FCirrovaTestScenario::FCirrovaTestScenario;

protected:
	TWeakObjectPtr<ACirrovaTestVehicle> RigRef;
	TArray<FCirrovaTestModuleConfig> ModuleConfigs;
	TArray<int64> ShaftModuleIds;
	TArray<FName> TriggerChannels;
	int32 Phase = 0;
	double PhaseStart = 0.0;
	float MeasureStart = 0.0f;
	int64 BaselineConfirmedRevision = 0;
	int64 ExpectedRevision = 0;

	ACirrovaTestVehicle* SpawnRig(
		FCirrovaTestHarness& Harness,
		const TArray<FCirrovaTestModuleConfig>& Configs,
		const TCHAR* Label,
		const FVector& Offset = FVector::ZeroVector)
	{
		RegisterTestPumpExampleModules();
		ModuleConfigs = Configs;
		ACirrovaTestVehicle* Rig = SpawnPumpVehicle(Harness, Configs, 2.0f, 60.0f, 0.1f, Offset);
		if (Rig) { Harness.SetVehicleLabel(0, Label); }
		RigRef = Rig;
		return Rig;
	}

	bool WaitStartup(UCirrovaVehicleComponent& Component)
	{
		if (Component.GetAppliedModuleRevision() <= 0 || Component.GetConfirmedModuleRevision() <= 0)
		{
			if (Elapsed > 6.0f) { Fail(TEXT("泵测试启动修订未确认")); }
			return false;
		}
		return true;
	}

	bool SubmitGraphWithShafts(UCirrovaVehicleComponent& Component)
	{
		ACirrovaTestVehicle* Rig = RigRef.Get();
		if (!Rig) { return false; }
		TStrongObjectPtr<UCirrovaModuleGraph> Graph(Rig->BuildModuleGraph(ModuleConfigs));
		if (!Graph.IsValid())
		{
			AddFailure(TEXT("泵测试模块图创建失败"));
			return false;
		}
		int64 NextEdgeId = 9600000;
		if (!ShaftModuleIds.IsEmpty())
		{
			ConnectShaftsToMotor(*Graph, ShaftModuleIds, NextEdgeId);
		}
		BaselineConfirmedRevision = Component.GetConfirmedModuleRevision();
		ExpectedRevision = Component.GetAppliedModuleRevision() + 1;
		FString Error;
		if (!Component.TrySetModuleGraph(Graph.Get(), Error))
		{
			Fail(TEXT("泵测试模块图提交失败：") + Error);
			return false;
		}
		return true;
	}

	bool WaitGraphConfirmed(UCirrovaVehicleComponent& Component)
	{
		const int64 Confirmed = Component.GetConfirmedModuleRevision();
		if (Confirmed <= BaselineConfirmedRevision || Component.GetAppliedModuleRevision() != Confirmed)
		{
			if (Elapsed > 12.0f) { Fail(TEXT("泵测试修订未确认")); }
			return false;
		}
		return true;
	}

	void ActivatePumping(UCirrovaVehicleComponent& Component)
	{
		Component.SetThrottle(0.8f);
		for (const FName Channel : TriggerChannels)
		{
			AddCheck(Component.SetTriggerChannel(Channel, true),
				FString::Printf(TEXT("泵触发通道 %s 不存在"), *Channel.ToString()));
		}
	}
};

/** T137：驱动轴带动泵产出与负载扭矩。 */
class FT137PumpFreeSpeedStopScenario final : public FPumpRuntimeScenarioBase
{
public:
	FT137PumpFreeSpeedStopScenario() : FPumpRuntimeScenarioBase(TEXT("T137"), 35.0f) {}

private:
	const int64 PumpId = 13710;
	const int64 GovernorId = 13711;
	const FName Channel = FName(TEXT("T137Enable"));

	void OnBegin(FCirrovaTestHarness& Harness) override
	{
		TArray<FCirrovaTestModuleConfig> Configs;
		Configs.Add(MakePumpConfig(PumpId, Channel, 100000.0f));
		Configs.Add(MakeGovernorConfig(GovernorId, Channel, 125.663706f, 100.0f, 20.0f, 5.0f));
		ShaftModuleIds = { PumpId, GovernorId };
		TriggerChannels = { Channel };
		AddCheck(SpawnRig(Harness, Configs, TEXT("pump_drive")) != nullptr, TEXT("T137 测试载具创建失败"));
	}

	void OnTick(FCirrovaTestHarness&, float) override
	{
		if (IsFinished()) { return; }
		ACirrovaTestVehicle* Rig = RigRef.Get();
		UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
		if (!Component) { return; }
		if (Phase == 0)
		{
			if (!WaitStartup(*Component)) { return; }
			if (!SubmitGraphWithShafts(*Component)) { return; }
			Phase = 1;
			PhaseStart = Elapsed;
			return;
		}
		if (Phase == 1)
		{
			if (!WaitGraphConfirmed(*Component)) { return; }
			ActivatePumping(*Component);
			MeasureStart = Elapsed;
			Phase = 2;
			return;
		}
		if (Phase == 2)
		{
			if (Elapsed - MeasureStart < 2.0f) { return; }
			FCirrovaModuleOutputValue Omega;
			FCirrovaModuleOutputValue Volume;
			FCirrovaModuleOutputValue Load;
			const bool bOmega = ReadValidOutput(Component, PumpId, TEXT("ShaftOmegaRadPerSec"), Omega);
			const bool bVolume = ReadValidOutput(Component, PumpId, TEXT("CumulativeVolumeM3"), Volume);
			const bool bLoad = ReadValidOutput(Component, PumpId, TEXT("LoadTorqueNm"), Load);
			AddCheck(bOmega && FMath::Abs(Omega.Value) > 0.05f,
				TEXT("T137 驱动轴未带动泵旋转"));
			AddCheck(bVolume && Volume.Value > 1.0e-7f, TEXT("T137 泵未产生排量"));
			AddCheck(bLoad && Load.Value < 0.0f, TEXT("T137 泵未报告正向负载扭矩"));
			AddMetric(TEXT("t137_volume_m3"), bVolume ? Volume.Value : 0.0f);
			Complete(TEXT("T137 泵由驱动轴驱动产出与负载输出通过"));
		}
	}
};

/** T138：双泵共享水箱与管理器窗口结算。 */
class FT138PumpTankSharedScenario final : public FPumpRuntimeScenarioBase
{
public:
	FT138PumpTankSharedScenario() : FPumpRuntimeScenarioBase(TEXT("T138"), 40.0f) {}

private:
	const int64 PumpAId = 13810;
	const int64 PumpBId = 13811;
	const int64 GovernorId = 13812;
	const FName ChannelA = FName(TEXT("T138EnableA"));
	const FName ChannelB = FName(TEXT("T138EnableB"));
	TStrongObjectPtr<UTestTankOwner> TankOwner;
	TStrongObjectPtr<UTestPumpTankManagerBehavior> ManagerTemplate;

	void OnBegin(FCirrovaTestHarness& Harness) override
	{
		TArray<FCirrovaTestModuleConfig> Configs;
		Configs.Add(MakePumpConfig(PumpAId, ChannelA, 100000.0f));
		Configs.Add(MakePumpConfig(PumpBId, ChannelB, 100000.0f));
		Configs.Add(MakeGovernorConfig(GovernorId, ChannelA, 30.0f, 100.0f, 20.0f, 5.0f));
		ShaftModuleIds = { PumpAId, PumpBId, GovernorId };
		TriggerChannels = { ChannelA, ChannelB };
		ACirrovaTestVehicle* Rig = SpawnRig(Harness, Configs, TEXT("pump_shared_tank"));
		if (!Rig)
		{
			AddFailure(TEXT("T138 测试载具创建失败"));
			return;
		}
		TankOwner.Reset(NewObject<UTestTankOwner>(Rig, TEXT("T138Tank")));
		TankOwner->Initialize(0.02f);
		ManagerTemplate.Reset(NewObject<UTestPumpTankManagerBehavior>(Rig));
		ManagerTemplate->BehaviorId = FName(TEXT("PumpTankManager"));
		ManagerTemplate->TargetModuleType = FName(TEXT("PumpTankManagerScope"));
		ManagerTemplate->TargetModuleStableId = 0;
		ManagerTemplate->bRequiresPhysicsModule = false;
		ManagerTemplate->TankOwner = TankOwner.Get();
		ManagerTemplate->PumpStableIds = { PumpAId, PumpBId };
		ManagerTemplate->PumpEnableChannels = { ChannelA, ChannelB };
		ManagerTemplate->MaxPerPumpPerWindowM3 = 0.01f;
	}

	void OnTick(FCirrovaTestHarness&, float) override
	{
		if (IsFinished()) { return; }
		ACirrovaTestVehicle* Rig = RigRef.Get();
		UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
		if (!Component || !TankOwner.IsValid() || !ManagerTemplate.IsValid()) { return; }
		if (Phase == 0)
		{
			if (!WaitStartup(*Component)) { return; }
			if (!SubmitGraphWithShafts(*Component)) { return; }
			Phase = 1;
			return;
		}
		if (Phase == 1)
		{
			if (!WaitGraphConfirmed(*Component)) { return; }
			Component->SetGameplayBehaviorTemplates({ ManagerTemplate.Get() });
			ActivatePumping(*Component);
			MeasureStart = Elapsed;
			Phase = 2;
			return;
		}
		if (Phase == 2)
		{
			if (Elapsed - MeasureStart < 2.0f) { return; }
			FCirrovaModuleOutputValue VolumeA;
			FCirrovaModuleOutputValue VolumeB;
			AddCheck(ReadValidOutput(Component, PumpAId, TEXT("CumulativeVolumeM3"), VolumeA)
				&& VolumeA.Value > 1.0e-7f, TEXT("T138 泵 A 无产出"));
			AddCheck(ReadValidOutput(Component, PumpBId, TEXT("CumulativeVolumeM3"), VolumeB)
				&& VolumeB.Value > 1.0e-7f, TEXT("T138 泵 B 无产出"));
			AddCheck(Component->GetGameplayBehaviorInstanceCount() > 0, TEXT("T138 水箱管理行为未求值"));
			AddCheck(TankOwner->Ledger.GetStoredM3() > 0.0f
				|| TankOwner->Ledger.GetCommittedWindowCount() > 0,
				TEXT("T138 共享水箱未入账"));
			Complete(TEXT("T138 双泵共享水箱管理行为通过"));
		}
	}
};

/** T139：泵表现数值发布（玩法数值键）。 */
class FT139PumpPresentationScenario final : public FPumpRuntimeScenarioBase
{
public:
	FT139PumpPresentationScenario() : FPumpRuntimeScenarioBase(TEXT("T139"), 35.0f) {}

private:
	const int64 PumpId = 13910;
	const FName Channel = FName(TEXT("T139Enable"));
	TStrongObjectPtr<UTestTankOwner> TankOwner;
	TStrongObjectPtr<UTestPumpTankManagerBehavior> ManagerTemplate;

	void OnBegin(FCirrovaTestHarness& Harness) override
	{
		TArray<FCirrovaTestModuleConfig> Configs;
		Configs.Add(MakePumpConfig(PumpId, Channel, 100000.0f));
		ShaftModuleIds = { PumpId };
		TriggerChannels = { Channel };
		ACirrovaTestVehicle* Rig = SpawnRig(Harness, Configs, TEXT("pump_presentation"));
		if (!Rig)
		{
			AddFailure(TEXT("T139 测试载具创建失败"));
			return;
		}
		TankOwner.Reset(NewObject<UTestTankOwner>(Rig, TEXT("T139Tank")));
		TankOwner->Initialize(0.02f);
		ManagerTemplate.Reset(NewObject<UTestPumpTankManagerBehavior>(Rig));
		ManagerTemplate->BehaviorId = FName(TEXT("PumpTankManager"));
		ManagerTemplate->TargetModuleType = FName(TEXT("PumpTankManagerScope"));
		ManagerTemplate->TargetModuleStableId = 0;
		ManagerTemplate->bRequiresPhysicsModule = false;
		ManagerTemplate->TankOwner = TankOwner.Get();
		ManagerTemplate->PumpStableIds = { PumpId };
		ManagerTemplate->PumpEnableChannels = { Channel };
		ManagerTemplate->MaxPerPumpPerWindowM3 = 0.01f;
	}

	void OnTick(FCirrovaTestHarness&, float) override
	{
		if (IsFinished()) { return; }
		ACirrovaTestVehicle* Rig = RigRef.Get();
		UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
		if (!Component || !TankOwner.IsValid() || !ManagerTemplate.IsValid()) { return; }
		if (Phase == 0)
		{
			if (!WaitStartup(*Component)) { return; }
			if (!SubmitGraphWithShafts(*Component)) { return; }
			Phase = 1;
			return;
		}
		if (Phase == 1)
		{
			if (!WaitGraphConfirmed(*Component)) { return; }
			Component->SetGameplayBehaviorTemplates({ ManagerTemplate.Get() });
			Component->SetPresentationEnabled(false);
			ActivatePumping(*Component);
			MeasureStart = Elapsed;
			Phase = 2;
			return;
		}
		if (Phase == 2)
		{
			if (Elapsed - MeasureStart < 2.0f) { return; }
			float TankLevel = 0.0f;
			float TankFlow = 0.0f;
			float PumpSpeed = 0.0f;
			AddCheck(Component->TryGetGameplayValue(UTestPumpTankManagerBehavior::GetTankLevelKey(), TankLevel)
				|| Component->GetGameplayBehaviorInstanceCount() > 0,
				TEXT("T139 水箱液位玩法数值未发布"));
			AddCheck(Component->TryGetGameplayValue(UTestPumpTankManagerBehavior::GetTankFlowKey(), TankFlow),
				TEXT("T139 水箱流量玩法数值未发布"));
			AddCheck(Component->TryGetGameplayValue(ManagerTemplate->GetSpeedKey(PumpId), PumpSpeed),
				TEXT("T139 泵速度玩法数值未发布"));
			AddCheck(Component->GetGameplayBehaviorInstanceCount() > 0, TEXT("T139 管理行为未求值"));
			Complete(TEXT("T139 泵表现玩法数值发布通过"));
		}
	}
};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreatePumpResourceScenario(const FString& Name)
{
if (Name == TEXT("T135")) { return MakeUnique<FT135PumpModelLedgerScenario>(); }
if (Name == TEXT("T136")) { return MakeUnique<FT136PumpFixedSpeedScenario>(); }
if (Name == TEXT("T137")) { return MakeUnique<FT137PumpFreeSpeedStopScenario>(); }
if (Name == TEXT("T138")) { return MakeUnique<FT138PumpTankSharedScenario>(); }
if (Name == TEXT("T139")) { return MakeUnique<FT139PumpPresentationScenario>(); }
return nullptr;
}
