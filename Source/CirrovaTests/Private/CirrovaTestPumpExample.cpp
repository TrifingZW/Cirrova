#include "CirrovaTestPumpExample.h"

#include "CirrovaModuleRegistry.h"
#include "CirrovaVehicleComponent.h"

namespace
{
	constexpr float PumpTwoPi = 6.28318530717958647692f;
	constexpr float PumpStallRampOmegaRadPerSec = 2.0f;
	constexpr float PumpMinCommandTorqueNm = 1.0e-6f;
	constexpr float PumpDefaultMinActiveOmega = 1.0e-3f;
	// 测试泵模块端口声明顺序：0 Trigger，1 Shaft。
	constexpr int32 PumpShaftPortSlot = 1;

	const FName ParamDisplacement(TEXT("DisplacementM3PerRev"));
	const FName ParamPressureDelta(TEXT("PressureDeltaPa"));
	const FName ParamVolumetricEfficiency(TEXT("VolumetricEfficiency"));
	const FName ParamMechanicalEfficiency(TEXT("MechanicalEfficiency"));
	const FName ParamMinActiveOmega(TEXT("MinActiveOmegaRadPerSec"));

	const FName ParamTargetOmega(TEXT("TargetOmegaRadPerSec"));
	const FName ParamMaxTorque(TEXT("MaxTorqueNm"));
	const FName ParamProportionalGain(TEXT("ProportionalGain"));
	const FName ParamIntegralGain(TEXT("IntegralGain"));

	const FName OutShaftOmega(TEXT("ShaftOmegaRadPerSec"));
	const FName OutCumulativeShaftAngle(TEXT("CumulativeShaftAngleRad"));
	const FName OutEffectiveAngle(TEXT("EffectiveAngleRad"));
	const FName OutStepVolume(TEXT("StepProducedVolumeM3"));
	const FName OutCumulativeVolume(TEXT("CumulativeVolumeM3"));
	const FName OutFlow(TEXT("FlowM3PerSec"));
	const FName OutLoadTorque(TEXT("LoadTorqueNm"));
	const FName OutMechanicalPower(TEXT("MechanicalPowerW"));
	const FName OutActive(TEXT("Active"));

	float ReadPumpTriggerLevel(const FCirrovaModuleContext& Context)
	{
		const FCirrovaModulePortSample* Sample = Context.FindSignalInput(FName(TEXT("Trigger")));
		if (!Sample || !Sample->bValid || !FMath::IsFinite(Sample->Value)) { return 0.0f; }
		return FMath::Clamp(Sample->Value, 0.0f, 1.0f);
	}

	const FCirrovaModuleShaftSample* FindPumpShaft(const FCirrovaModuleContext& Context)
	{
		for (const FCirrovaModuleShaftSample& Sample : Context.Shafts)
		{
			if (Sample.Name == FName(TEXT("Shaft"))) { return &Sample; }
		}
		return Context.FindShaft(0);
	}

	float SanitizeCapacity(const float CapacityM3)
	{
		return FMath::IsFinite(CapacityM3) && CapacityM3 > 0.0f ? CapacityM3 : 0.0f;
	}

	float FindGrantForPump(const TArray<CirrovaTestPump::FQuotaGrant>& Grants, const int64 PumpStableId)
	{
		for (const CirrovaTestPump::FQuotaGrant& Grant : Grants)
		{
			if (Grant.PumpStableId == PumpStableId) { return Grant.GrantedM3; }
		}
		return 0.0f;
	}

	void AddPumpOutputSchemas(TArray<FCirrovaModuleOutputSchema>& Out)
	{
		const auto Add = [&Out](
			const FName Key,
			const ECirrovaSamplePhase Phase,
			const ECirrovaOutputUnit Unit,
			const bool bRequiresConnection,
			const TCHAR* Semantics)
		{
			FCirrovaModuleOutputSchema Schema;
			Schema.Key = Key;
			Schema.Phase = Phase;
			Schema.Unit = Unit;
			Schema.bContinuous = true;
			Schema.bRequiresConnection = bRequiresConnection;
			Schema.Semantics = Semantics;
			Out.Add(MoveTemp(Schema));
		};
		Add(OutShaftOmega, ECirrovaSamplePhase::PostSolveResult, ECirrovaOutputUnit::RadiansPerSecond, true,
			TEXT("求解后实际轴角速度（rad/s，取最后一个物理子步步后值）"));
		Add(OutCumulativeShaftAngle, ECirrovaSamplePhase::PostSolveResult, ECirrovaOutputUnit::Radians, true,
			TEXT("按逐子步步后轴速累计的轴转角（rad，连续不环绕）"));
		Add(OutEffectiveAngle, ECirrovaSamplePhase::PostSolveResult, ECirrovaOutputUnit::Radians, true,
			TEXT("有效抽水转角累计（rad）：仅计入正向且负载被宿主接纳的子步"));
		Add(OutStepVolume, ECirrovaSamplePhase::PostSolveResult, ECirrovaOutputUnit::CubicMeters, true,
			TEXT("本物理步逐子步累计的有效排量（m³；步后归零）"));
		Add(OutCumulativeVolume, ECirrovaSamplePhase::PostSolveResult, ECirrovaOutputUnit::CubicMeters, true,
			TEXT("模块生命周期累计有效排量（m³）"));
		Add(OutFlow, ECirrovaSamplePhase::PostSolveResult, ECirrovaOutputUnit::CubicMetersPerSecond, true,
			TEXT("本物理步有效流量（m³/s = 步排量 / 步长）"));
		Add(OutLoadTorque, ECirrovaSamplePhase::PreSolveInput, ECirrovaOutputUnit::NewtonMeters, true,
			TEXT("本步提交的负载扭矩命令（N·m；接近停转时按正向轴速有界衰减以防反向驱动）"));
		Add(OutMechanicalPower, ECirrovaSamplePhase::PostSolveResult, ECirrovaOutputUnit::Watts, true,
			TEXT("本步泵吸收机械功率（W = -LoadTorqueNm × 步后轴速）"));
		Add(OutActive, ECirrovaSamplePhase::PostSolveResult, ECirrovaOutputUnit::Bool, false,
			TEXT("最后一个物理子步是否处于正向有效抽水状态"));
	}

	CirrovaTestPump::FPumpParams ReadPumpParams(const FCirrovaModuleConfig& Config)
	{
		CirrovaTestPump::FPumpParams Params;
		Params.DisplacementM3PerRev = Config.GetParameter(ParamDisplacement, Params.DisplacementM3PerRev);
		Params.PressureDeltaPa = Config.GetParameter(ParamPressureDelta, Params.PressureDeltaPa);
		Params.VolumetricEfficiency = Config.GetParameter(ParamVolumetricEfficiency, Params.VolumetricEfficiency);
		Params.MechanicalEfficiency = Config.GetParameter(ParamMechanicalEfficiency, Params.MechanicalEfficiency);
		return Params;
	}

	class FPumpModule final : public FCirrovaModuleExecutor
	{
	public:
		FPumpModule(const FCirrovaModuleConfig& Config, const CirrovaTestPump::FPumpParams& InParams)
			: Params(InParams)
			, MinActiveOmegaRadPerSec(FMath::Max(
				Config.GetParameter(ParamMinActiveOmega, PumpDefaultMinActiveOmega), 0.0f))
		{
		}

		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
		{
			bLoadTorqueValid = false;
			LastLoadTorqueNm = 0.0f;
			bStepZeroLoad = false;
			bLastSubstepActive = false;
			bLastSubstepConnected = false;
			bMechanicalPowerValid = false;
			LastMechanicalPowerW = 0.0f;

			const bool bHostCapable = (Context.HostCapabilities & CirrovaHostCapability::Drivetrain1D) != 0;
			const FCirrovaModuleShaftSample* ShaftSample = FindPumpShaft(Context);
			const bool bShaftConnected = ShaftSample && ShaftSample->bConnected;
			const bool bOmegaValid = bShaftConnected && FMath::IsFinite(ShaftSample->OmegaRad);
			const float ShaftOmegaRad = bOmegaValid ? ShaftSample->OmegaRad : 0.0f;
			if (!bHostCapable || ReadPumpTriggerLevel(Context) <= 0.5f || !bOmegaValid
				|| ShaftOmegaRad <= MinActiveOmegaRadPerSec)
			{
				return;
			}

			const float NominalLoad = CirrovaTestPump::LoadTorqueNm(Params);
			if (!FMath::IsFinite(NominalLoad)) { return; }
			if (FMath::IsNearlyZero(NominalLoad))
			{
				// 零压差：无阻力矩可提交，正向有效转动仍计入排量。
				bStepZeroLoad = true;
				bLoadTorqueValid = true;
				return;
			}

			// 临界停转有界单向：正向轴速靠近最小值时负载线性收敛到 0，防止阻力矩反向驱动轴。
			const float RampSpan = FMath::Max(PumpStallRampOmegaRadPerSec - MinActiveOmegaRadPerSec, 1.0e-3f);
			const float Factor = FMath::Clamp(
				(ShaftOmegaRad - MinActiveOmegaRadPerSec) / RampSpan, 0.0f, 1.0f);
			const float Torque = NominalLoad * Factor;
			if (!FMath::IsFinite(Torque)) { return; }
			if (FMath::Abs(Torque) < PumpMinCommandTorqueNm)
			{
				bStepZeroLoad = true;
				bLoadTorqueValid = true;
				return;
			}

			const FCirrovaCommandReceipt Receipt = Commands.AddShaftTorqueChecked(
				Torque, Context.ModuleIndex, PumpShaftPortSlot);
			bLoadTorqueValid = Receipt.bAccepted;
			LastLoadTorqueNm = Receipt.bAccepted ? Torque : 0.0f;
		}

		virtual void OnPhysicsSubstep(const FCirrovaModuleSubstepContext& Context) override
		{
			bHaveSubstepSample = true;
			const bool bOmegaValid = Context.bShaftConnected && FMath::IsFinite(Context.ShaftOmegaRad);
			const float Omega = bOmegaValid ? Context.ShaftOmegaRad : 0.0f;
			LastSubstepOmegaRad = Omega;
			bLastSubstepConnected = bOmegaValid;
			const bool bDeltaValid = FMath::IsFinite(Context.DeltaTime) && Context.DeltaTime > 0.0f;

			if (bOmegaValid && bDeltaValid)
			{
				CumulativeShaftAngleRad += Omega * Context.DeltaTime;
				bCumulativeAngleValid = FMath::IsFinite(CumulativeShaftAngleRad);
			}

			bLastSubstepActive = Context.bHostCapable && bOmegaValid
				&& Omega > MinActiveOmegaRadPerSec
				&& (Context.bLoadApplied || (bStepZeroLoad && bLoadTorqueValid));
			if (!bLastSubstepActive || !bDeltaValid) { return; }

			const float DeltaTheta = Omega * Context.DeltaTime;
			const float DeltaVolume = CirrovaTestPump::EffectiveVolumeM3(Params, DeltaTheta);
			if (!FMath::IsFinite(DeltaTheta) || !FMath::IsFinite(DeltaVolume) || DeltaVolume < 0.0f)
			{
				bLastSubstepActive = false;
				return;
			}
			const double NextEffective = static_cast<double>(EffectiveAngleRad) + static_cast<double>(DeltaTheta);
			const double NextVolume = static_cast<double>(CumulativeVolumeM3) + static_cast<double>(DeltaVolume);
			const float NextEffectiveFloat = static_cast<float>(NextEffective);
			const float NextVolumeFloat = static_cast<float>(NextVolume);
			if (!FMath::IsFinite(NextEffectiveFloat) || !FMath::IsFinite(NextVolumeFloat))
			{
				bLastSubstepActive = false;
				return;
			}
			EffectiveAngleRad = NextEffectiveFloat;
			CumulativeVolumeM3 = NextVolumeFloat;
			PendingStepVolumeM3 += DeltaVolume;
			bCumulativeVolumeValid = true;
		}

		virtual void Reset() override
		{
			CumulativeShaftAngleRad = 0.0f;
			EffectiveAngleRad = 0.0f;
			CumulativeVolumeM3 = 0.0f;
			PendingStepVolumeM3 = 0.0f;
			LastStepVolumeM3 = 0.0f;
			LastFlowM3PerSec = 0.0f;
			LastSubstepOmegaRad = 0.0f;
			LastLoadTorqueNm = 0.0f;
			LastMechanicalPowerW = 0.0f;
			bLoadTorqueValid = false;
			bStepZeroLoad = false;
			bLastSubstepConnected = false;
			bLastSubstepActive = false;
			bMechanicalPowerValid = false;
			bHaveSubstepSample = false;
			bCumulativeAngleValid = false;
			bCumulativeVolumeValid = false;
		}

		virtual void GetOutputDeclarations(TArray<FCirrovaModuleOutputSchema>& Out) const override
		{
			Out.Reset();
			AddPumpOutputSchemas(Out);
		}

		virtual void GetOutputValues(TArray<FCirrovaModuleOutputValue>& Out) const override
		{
			Out.Reset();
			const auto Add = [&Out](
				const FName Key,
				const float Value,
				const ECirrovaOutputUnit Unit,
				const ECirrovaSamplePhase Phase,
				const bool bValid)
			{
				FCirrovaModuleOutputValue Output;
				Output.Key = Key;
				Output.Value = FMath::IsFinite(Value) ? Value : 0.0f;
				Output.Unit = Unit;
				Output.Phase = Phase;
				Output.bValid = bValid && FMath::IsFinite(Value);
				Out.Add(Output);
			};
			Add(OutShaftOmega, LastSubstepOmegaRad, ECirrovaOutputUnit::RadiansPerSecond,
				ECirrovaSamplePhase::PostSolveResult, bLastSubstepConnected);
			Add(OutCumulativeShaftAngle, CumulativeShaftAngleRad, ECirrovaOutputUnit::Radians,
				ECirrovaSamplePhase::PostSolveResult, bCumulativeAngleValid);
			Add(OutEffectiveAngle, EffectiveAngleRad, ECirrovaOutputUnit::Radians,
				ECirrovaSamplePhase::PostSolveResult, bCumulativeVolumeValid);
			Add(OutStepVolume, LastStepVolumeM3, ECirrovaOutputUnit::CubicMeters,
				ECirrovaSamplePhase::PostSolveResult, bHaveSubstepSample);
			Add(OutCumulativeVolume, CumulativeVolumeM3, ECirrovaOutputUnit::CubicMeters,
				ECirrovaSamplePhase::PostSolveResult, bCumulativeVolumeValid);
			Add(OutFlow, LastFlowM3PerSec, ECirrovaOutputUnit::CubicMetersPerSecond,
				ECirrovaSamplePhase::PostSolveResult, bHaveSubstepSample);
			Add(OutLoadTorque, LastLoadTorqueNm, ECirrovaOutputUnit::NewtonMeters,
				ECirrovaSamplePhase::PreSolveInput, bLoadTorqueValid);
			Add(OutMechanicalPower, LastMechanicalPowerW, ECirrovaOutputUnit::Watts,
				ECirrovaSamplePhase::PostSolveResult, bMechanicalPowerValid);
			Add(OutActive, bLastSubstepActive ? 1.0f : 0.0f, ECirrovaOutputUnit::Bool,
				ECirrovaSamplePhase::PostSolveResult, bHaveSubstepSample);
		}

		virtual void SamplePostSolveOutputs(
			FCirrovaModuleContext& Context,
			TArray<FCirrovaModuleOutputValue>& Out
		) override
		{
			LastStepVolumeM3 = PendingStepVolumeM3;
			PendingStepVolumeM3 = 0.0f;
			const bool bDeltaValid = FMath::IsFinite(Context.DeltaTime) && Context.DeltaTime > 0.0f;
			LastFlowM3PerSec = bDeltaValid ? LastStepVolumeM3 / Context.DeltaTime : 0.0f;
			bMechanicalPowerValid = bLastSubstepActive && bLastSubstepConnected
				&& bLoadTorqueValid && FMath::IsFinite(LastSubstepOmegaRad);
			LastMechanicalPowerW = bMechanicalPowerValid ? -LastLoadTorqueNm * LastSubstepOmegaRad : 0.0f;
			GetOutputValues(Out);
		}

		virtual FString GetDebugString() const override
		{
			return FString::Printf(
				TEXT("pump volume %.5f m3 flow %.5f m3/s load %.4f Nm active %d"),
				CumulativeVolumeM3,
				LastFlowM3PerSec,
				LastLoadTorqueNm,
				bLastSubstepActive ? 1 : 0
			);
		}

	private:
		CirrovaTestPump::FPumpParams Params;
		float MinActiveOmegaRadPerSec = PumpDefaultMinActiveOmega;

		float CumulativeShaftAngleRad = 0.0f;
		float EffectiveAngleRad = 0.0f;
		float CumulativeVolumeM3 = 0.0f;
		float PendingStepVolumeM3 = 0.0f;
		float LastStepVolumeM3 = 0.0f;
		float LastFlowM3PerSec = 0.0f;
		float LastSubstepOmegaRad = 0.0f;
		float LastLoadTorqueNm = 0.0f;
		float LastMechanicalPowerW = 0.0f;
		bool bLoadTorqueValid = false;
		bool bStepZeroLoad = false;
		bool bLastSubstepConnected = false;
		bool bLastSubstepActive = false;
		bool bMechanicalPowerValid = false;
		bool bHaveSubstepSample = false;
		bool bCumulativeAngleValid = false;
		bool bCumulativeVolumeValid = false;
	};

	class FPumpGovernorModule final : public FCirrovaModuleExecutor
	{
	public:
		explicit FPumpGovernorModule(const FCirrovaModuleConfig& Config)
			: TargetOmegaRadPerSec(Config.GetParameter(ParamTargetOmega, 125.663706f))
			, MaxTorqueNm(FMath::Max(Config.GetParameter(ParamMaxTorque, 100.0f), 0.0f))
			, ProportionalGain(FMath::Max(Config.GetParameter(ParamProportionalGain, 20.0f), 0.0f))
			, IntegralGain(FMath::Max(Config.GetParameter(ParamIntegralGain, 5.0f), 0.0f))
		{
		}

		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
		{
			const FCirrovaModuleShaftSample* ShaftSample = FindPumpShaft(Context);
			if (!ShaftSample || !ShaftSample->bConnected || !FMath::IsFinite(ShaftSample->OmegaRad)) { return; }
			if ((Context.HostCapabilities & CirrovaHostCapability::Drivetrain1D) == 0) { return; }
			const float DeltaTime = FMath::IsFinite(Context.DeltaTime) && Context.DeltaTime > 0.0f
				? Context.DeltaTime : 0.0f;
			const float Error = TargetOmegaRadPerSec - ShaftSample->OmegaRad;
			const float PreviousIntegral = IntegralRad;
			IntegralRad += Error * DeltaTime;
			if (IntegralGain > 0.0f)
			{
				const float MaxIntegral = MaxTorqueNm / IntegralGain;
				IntegralRad = FMath::Clamp(IntegralRad, -MaxIntegral, MaxIntegral);
			}
			else
			{
				IntegralRad = 0.0f;
			}
			float Raw = ProportionalGain * Error + IntegralGain * IntegralRad;
			if (FMath::Abs(Raw) > MaxTorqueNm && Error * Raw > 0.0f)
			{
				// 饱和时停止积分（条件积分抗饱和），避免稳态超调。
				IntegralRad = PreviousIntegral;
				Raw = ProportionalGain * Error + IntegralGain * IntegralRad;
			}
			const float Torque = FMath::Clamp(Raw, -MaxTorqueNm, MaxTorqueNm);
			if (!FMath::IsFinite(Torque) || FMath::Abs(Torque) < PumpMinCommandTorqueNm) { return; }
			Commands.AddShaftTorqueChecked(Torque, Context.ModuleIndex, PumpShaftPortSlot);
		}

		virtual void Reset() override
		{
			IntegralRad = 0.0f;
		}

	private:
		float TargetOmegaRadPerSec = 125.663706f;
		float MaxTorqueNm = 100.0f;
		float ProportionalGain = 20.0f;
		float IntegralGain = 5.0f;
		float IntegralRad = 0.0f;
	};

	class FPumpBudgetHogModule final : public FCirrovaModuleExecutor
	{
	public:
		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
		{
			// 填满共享命令预算，用于验证后续模块命令被拒时不得产水。
			const int32 Limit = Commands.GetBudget() + 1;
			for (int32 Index = 0; Index < Limit && !Commands.IsOverBudget(); ++Index)
			{
				if (!Commands.AddShaftTorqueAt(1.0e-6f, Context.ModuleIndex, PumpShaftPortSlot)) { break; }
			}
		}
	};

	FCirrovaPortSchema MakeInputPort(const FName Name, const CirrovaContainer::EDomain Domain)
	{
		FCirrovaPortSchema Port;
		Port.Name = Name;
		Port.Domain = Domain;
		Port.Direction = CirrovaContainer::EDirection::Input;
		Port.MaxConnections = 1;
		return Port;
	}
}

namespace CirrovaTestPump
{
	bool ValidateParams(const FPumpParams& Params, FString* OutError)
	{
		const auto Reject = [OutError](const TCHAR* Message)
		{
			if (OutError) { *OutError = Message; }
			return false;
		};
		if (!FMath::IsFinite(Params.DisplacementM3PerRev) || Params.DisplacementM3PerRev <= 0.0f)
		{
			return Reject(TEXT("排量 D 必须为有限正数（m³/rev）。"));
		}
		if (!FMath::IsFinite(Params.PressureDeltaPa) || Params.PressureDeltaPa < 0.0f)
		{
			return Reject(TEXT("压差 Δp 必须为有限非负数（Pa）。"));
		}
		if (!FMath::IsFinite(Params.VolumetricEfficiency)
			|| Params.VolumetricEfficiency <= 0.0f || Params.VolumetricEfficiency > 1.0f)
		{
			return Reject(TEXT("容积效率 ηv 必须为有限值且位于 (0,1]。"));
		}
		if (!FMath::IsFinite(Params.MechanicalEfficiency)
			|| Params.MechanicalEfficiency <= 0.0f || Params.MechanicalEfficiency > 1.0f)
		{
			return Reject(TEXT("机械效率 ηm 必须为有限值且位于 (0,1]。"));
		}
		if (OutError) { OutError->Reset(); }
		return true;
	}

	float LoadTorqueNm(const FPumpParams& Params)
	{
		if (!ValidateParams(Params)) { return 0.0f; }
		return -Params.PressureDeltaPa * Params.DisplacementM3PerRev / (PumpTwoPi * Params.MechanicalEfficiency);
	}

	float EffectiveVolumeM3(const FPumpParams& Params, const float DeltaThetaRad)
	{
		if (!ValidateParams(Params) || !FMath::IsFinite(DeltaThetaRad) || DeltaThetaRad <= 0.0f) { return 0.0f; }
		return Params.VolumetricEfficiency * Params.DisplacementM3PerRev * DeltaThetaRad / PumpTwoPi;
	}

	float CubicMetersToLiters(const float CubicMeters)
	{
		return FMath::IsFinite(CubicMeters) ? CubicMeters * 1000.0f : 0.0f;
	}

	void FCirrovaPumpTankOwner::Reset(const float InCapacityM3)
	{
		CapacityM3 = SanitizeCapacity(InCapacityM3);
		bCapacityConfigured = true;
		StoredM3 = 0.0f;
		BypassedM3 = 0.0f;
		TotalExtractedM3 = 0.0f;
		TotalAdmittedM3 = 0.0f;
		BusinessGeneration = 1;
		NextWindowId = 1;
		ConfirmedWindowId = 0;
		CommittedWindows.Reset();
		PendingWindows.Reset();
		Reservations.Reset();
		ExtractionReceipts.Reset();
	}

	void FCirrovaPumpTankOwner::SetBusinessGeneration(const uint64 InGeneration)
	{
		if (InGeneration == BusinessGeneration) { return; }
		BusinessGeneration = InGeneration;
		StoredM3 = 0.0f;
		BypassedM3 = 0.0f;
		TotalExtractedM3 = 0.0f;
		TotalAdmittedM3 = 0.0f;
		NextWindowId = 1;
		ConfirmedWindowId = 0;
		CommittedWindows.Reset();
		PendingWindows.Reset();
		Reservations.Reset();
		ExtractionReceipts.Reset();
	}

	float FCirrovaPumpTankOwner::GetReservedM3() const
	{
		double Total = 0.0;
		for (const auto& Pair : Reservations)
		{
			for (const FQuotaGrant& Grant : Pair.Value.Grants)
			{
				if (FMath::IsFinite(Grant.GrantedM3) && Grant.GrantedM3 > 0.0f) { Total += Grant.GrantedM3; }
			}
		}
		return static_cast<float>(Total);
	}

	float FCirrovaPumpTankOwner::GetFreeM3() const
	{
		return FMath::Max(0.0f, CapacityM3 - StoredM3 - GetReservedM3());
	}

	bool FCirrovaPumpTankOwner::SetNetworkSettlementEnabled(const bool bEnable, FString* OutError)
	{
		if (bEnable)
		{
			if (OutError)
			{
				*OutError = TEXT("联网结算需要网络协议与权威区间确认；当前未接入网络协议，仅允许本地 GT 非回滚权威路径。");
			}
			return false;
		}
		if (OutError) { OutError->Reset(); }
		return true;
	}

	TArray<FQuotaGrant> FCirrovaPumpTankOwner::ReserveWindow(
		const uint64 WindowId,
		const TArray<FQuotaRequest>& Requests,
		bool* bOutAlreadyReserved
	)
	{
		if (bOutAlreadyReserved) { *bOutAlreadyReserved = false; }
		TArray<FQuotaGrant> Empty;
		if (WindowId == 0 || WindowId <= ConfirmedWindowId) { return Empty; }
		if (const FReservation* Existing = Reservations.Find(WindowId))
		{
			if (bOutAlreadyReserved) { *bOutAlreadyReserved = true; }
			return Existing->Grants;
		}

		const float Available = GetFreeM3();
		double SumRequested = 0.0;
		TArray<float> Requested;
		Requested.Reserve(Requests.Num());
		for (const FQuotaRequest& Request : Requests)
		{
			const float MaxM3 = FMath::IsFinite(Request.MaxM3) && Request.MaxM3 > 0.0f ? Request.MaxM3 : 0.0f;
			Requested.Add(MaxM3);
			SumRequested += MaxM3;
		}

		TArray<FQuotaGrant> Grants;
		Grants.Reserve(Requests.Num());
		for (const FQuotaRequest& Request : Requests)
		{
			FQuotaGrant Grant;
			Grant.PumpStableId = Request.PumpStableId;
			Grant.GrantedM3 = 0.0f;
			Grants.Add(Grant);
		}
		if (SumRequested > 0.0 && Available > 0.0f)
		{
			double Remaining = static_cast<double>(Available);
			for (int32 Index = 0; Index < Requests.Num(); ++Index)
			{
				const double Max = static_cast<double>(Requested[Index]);
				if (Max <= 0.0 || Remaining <= 0.0) { continue; }
				double Value = static_cast<double>(Available) * (Max / SumRequested);
				Value = FMath::Min(Value, Max);
				Value = FMath::Min(Value, Remaining);
				Grants[Index].GrantedM3 = static_cast<float>(Value);
				Remaining -= Value;
			}
		}

		FReservation Reservation;
		Reservation.WindowId = WindowId;
		Reservation.Grants = Grants;
		Reservations.Add(WindowId, MoveTemp(Reservation));
		return Grants;
	}

	void FCirrovaPumpTankOwner::ApplyWindow(
		const uint64 WindowId,
		const TArray<FPumpProduction>& Productions,
		const TArray<FQuotaGrant>* Grants,
		FWindowSettlement& OutSettlement
	)
	{
		OutSettlement = FWindowSettlement();
		OutSettlement.WindowId = WindowId;
		OutSettlement.bApplied = true;
		OutSettlement.bAlreadyApplied = false;
		if (Grants) { OutSettlement.Grants = *Grants; }

		TMap<int64, float> UsedGrants;
		float RemainingCapacity = FMath::Max(0.0f, CapacityM3 - StoredM3);
		double ProducedTotal = 0.0;
		double AdmittedTotal = 0.0;
		double BypassedTotal = 0.0;
		OutSettlement.ActualProductions.Reserve(Productions.Num());
		for (const FPumpProduction& Production : Productions)
		{
			const float Volume = FMath::Max(0.0f, Production.VolumeM3);
			ProducedTotal += Volume;
			float Allowed = Volume;
			if (Grants)
			{
				const float GrantTotal = FindGrantForPump(*Grants, Production.PumpStableId);
				float& Used = UsedGrants.FindOrAdd(Production.PumpStableId);
				const float GrantRemaining = FMath::Max(0.0f, GrantTotal - Used);
				Allowed = FMath::Min(Allowed, GrantRemaining);
				Used += Allowed;
			}
			const float Admitted = FMath::Min(Allowed, RemainingCapacity);
			RemainingCapacity = FMath::Max(0.0f, RemainingCapacity - Admitted);
			const float Bypassed = Volume - Admitted;
			AdmittedTotal += Admitted;
			BypassedTotal += Bypassed;

			FPumpProduction Actual;
			Actual.PumpStableId = Production.PumpStableId;
			Actual.VolumeM3 = Admitted;
			OutSettlement.ActualProductions.Add(Actual);
		}

		const float StoredBefore = StoredM3;
		StoredM3 = FMath::Min(CapacityM3, static_cast<float>(static_cast<double>(StoredBefore) + AdmittedTotal));
		TotalAdmittedM3 += static_cast<float>(AdmittedTotal);
		BypassedM3 += static_cast<float>(BypassedTotal);
		OutSettlement.ProducedM3 = static_cast<float>(ProducedTotal);
		OutSettlement.AdmittedM3 = static_cast<float>(AdmittedTotal);
		OutSettlement.StoredDeltaM3 = StoredM3 - StoredBefore;
		OutSettlement.BypassedM3 = static_cast<float>(BypassedTotal);
		OutSettlement.StoredAfterM3 = StoredM3;
	}

	FWindowSettlement FCirrovaPumpTankOwner::CommitWindow(
		const uint64 WindowId,
		const TArray<FPumpProduction>& Productions,
		EIntervalResult* OutResult
	)
	{
		const auto SetResult = [OutResult](const EIntervalResult Value)
		{
			if (OutResult) { *OutResult = Value; }
		};
		FWindowSettlement Settlement;
		Settlement.WindowId = WindowId;
		if (WindowId == 0)
		{
			SetResult(EIntervalResult::Invalid);
			return Settlement;
		}
		if (const FCommittedWindowRecord* Existing = CommittedWindows.Find(WindowId))
		{
			Settlement = Existing->Settlement;
			Settlement.bApplied = false;
			Settlement.bAlreadyApplied = true;
			SetResult(EIntervalResult::Duplicate);
			return Settlement;
		}
		if (WindowId <= ConfirmedWindowId)
		{
			SetResult(EIntervalResult::Stale);
			return Settlement;
		}
		for (const FPumpProduction& Production : Productions)
		{
			if (!FMath::IsFinite(Production.VolumeM3) || Production.VolumeM3 < 0.0f)
			{
				SetResult(EIntervalResult::Invalid);
				return Settlement;
			}
		}
		if (PendingWindows.Contains(WindowId))
		{
			Settlement.bApplied = false;
			Settlement.bAlreadyApplied = true;
			Settlement.StoredAfterM3 = StoredM3;
			SetResult(EIntervalResult::Duplicate);
			return Settlement;
		}
		if (WindowId > NextWindowId)
		{
			PendingWindows.Add(WindowId, Productions);
			double ProducedTotal = 0.0;
			for (const FPumpProduction& Production : Productions) { ProducedTotal += Production.VolumeM3; }
			Settlement.ProducedM3 = static_cast<float>(ProducedTotal);
			Settlement.StoredAfterM3 = StoredM3;
			SetResult(EIntervalResult::Buffered);
			return Settlement;
		}

		// 完整顺序窗口：应用当前窗口并排空连续的未来窗口。
		{
			const TArray<FQuotaGrant>* Grants = Reservations.Contains(WindowId)
				? &Reservations.FindChecked(WindowId).Grants : nullptr;
			ApplyWindow(WindowId, Productions, Grants, Settlement);
			Reservations.Remove(WindowId);
			FCommittedWindowRecord Record;
			Record.WindowId = WindowId;
			Record.Generation = BusinessGeneration;
			Record.Settlement = Settlement;
			CommittedWindows.Add(WindowId, MoveTemp(Record));
			ConfirmedWindowId = WindowId;
			NextWindowId = ConfirmedWindowId + 1;
		}
		while (PendingWindows.Contains(NextWindowId))
		{
			const uint64 PendingId = NextWindowId;
			TArray<FPumpProduction> PendingProductions;
			PendingWindows.RemoveAndCopyValue(PendingId, PendingProductions);
			const TArray<FQuotaGrant>* Grants = Reservations.Contains(PendingId)
				? &Reservations.FindChecked(PendingId).Grants : nullptr;
			FWindowSettlement PendingSettlement;
			ApplyWindow(PendingId, PendingProductions, Grants, PendingSettlement);
			Reservations.Remove(PendingId);
			FCommittedWindowRecord Record;
			Record.WindowId = PendingId;
			Record.Generation = BusinessGeneration;
			Record.Settlement = PendingSettlement;
			CommittedWindows.Add(PendingId, MoveTemp(Record));
			ConfirmedWindowId = PendingId;
			NextWindowId = ConfirmedWindowId + 1;
		}
		SetResult(EIntervalResult::Applied);
		return Settlement;
	}

	EIntervalResult FCirrovaPumpTankOwner::CommitProducedVolume(const uint64 IntervalIndex, const float VolumeM3)
	{
		if (!FMath::IsFinite(VolumeM3) || VolumeM3 < 0.0f) { return EIntervalResult::Invalid; }
		TArray<FPumpProduction> Productions;
		FPumpProduction Production;
		Production.PumpStableId = 0;
		Production.VolumeM3 = VolumeM3;
		Productions.Add(Production);
		EIntervalResult Result = EIntervalResult::Invalid;
		CommitWindow(IntervalIndex, Productions, &Result);
		return Result;
	}

	FExtractionReceipt FCirrovaPumpTankOwner::Extract(const uint64 RequestId, const float RequestedM3)
	{
		FExtractionReceipt Receipt;
		Receipt.RequestId = RequestId;
		Receipt.RequestedM3 = FMath::IsFinite(RequestedM3) ? RequestedM3 : 0.0f;
		Receipt.RemainingM3 = StoredM3;
		if (RequestId == 0 || !FMath::IsFinite(RequestedM3) || RequestedM3 <= 0.0f)
		{
			return Receipt;
		}
		if (const FExtractionReceipt* Existing = ExtractionReceipts.Find(RequestId))
		{
			Receipt = *Existing;
			Receipt.bAlreadyApplied = true;
			return Receipt;
		}
		const float Dispensed = FMath::Min(RequestedM3, StoredM3);
		StoredM3 = FMath::Max(0.0f, StoredM3 - Dispensed);
		TotalExtractedM3 += Dispensed;
		Receipt.bAccepted = true;
		Receipt.bAlreadyApplied = false;
		Receipt.DispensedM3 = Dispensed;
		Receipt.RemainingM3 = StoredM3;
		ExtractionReceipts.Add(RequestId, Receipt);
		return Receipt;
	}

	bool FCirrovaPumpTankOwner::TryGetCommittedWindow(
		const uint64 WindowId,
		FWindowSettlement& OutSettlement
	) const
	{
		const FCommittedWindowRecord* Found = CommittedWindows.Find(WindowId);
		if (!Found) { return false; }
		OutSettlement = Found->Settlement;
		return true;
	}

	bool FCirrovaPumpTankOwner::TryGetExtractionReceipt(
		const uint64 RequestId,
		FExtractionReceipt& OutReceipt
	) const
	{
		const FExtractionReceipt* Found = ExtractionReceipts.Find(RequestId);
		if (!Found) { return false; }
		OutReceipt = *Found;
		return true;
	}

	FCirrovaPumpTankOwnerState FCirrovaPumpTankOwner::SaveState() const
	{
		FCirrovaPumpTankOwnerState State;
		State.Version = FCirrovaPumpTankOwnerState::CurrentVersion;
		State.CapacityM3 = CapacityM3;
		State.StoredM3 = StoredM3;
		State.BypassedM3 = BypassedM3;
		State.TotalExtractedM3 = TotalExtractedM3;
		State.TotalAdmittedM3 = TotalAdmittedM3;
		State.BusinessGeneration = BusinessGeneration;
		State.NextWindowId = NextWindowId;
		State.ConfirmedWindowId = ConfirmedWindowId;

		State.CommittedWindows.Reserve(CommittedWindows.Num());
		for (const TPair<uint64, FCommittedWindowRecord>& Pair : CommittedWindows)
		{
			State.CommittedWindows.Add(Pair.Value);
		}
		State.CommittedWindows.Sort([](const FCommittedWindowRecord& A, const FCommittedWindowRecord& B)
		{
			return A.WindowId < B.WindowId;
		});

		State.PendingWindows.Reserve(PendingWindows.Num());
		for (const TPair<uint64, TArray<FPumpProduction>>& Pair : PendingWindows)
		{
			FPendingWindowRecord Record;
			Record.WindowId = Pair.Key;
			Record.Productions = Pair.Value;
			State.PendingWindows.Add(MoveTemp(Record));
		}
		State.PendingWindows.Sort([](const FPendingWindowRecord& A, const FPendingWindowRecord& B)
		{
			return A.WindowId < B.WindowId;
		});

		State.Reservations.Reserve(Reservations.Num());
		for (const TPair<uint64, FReservation>& Pair : Reservations)
		{
			FReservationRecord Record;
			Record.WindowId = Pair.Key;
			Record.Grants = Pair.Value.Grants;
			State.Reservations.Add(MoveTemp(Record));
		}
		State.Reservations.Sort([](const FReservationRecord& A, const FReservationRecord& B)
		{
			return A.WindowId < B.WindowId;
		});

		State.ExtractionReceipts.Reserve(ExtractionReceipts.Num());
		for (const TPair<uint64, FExtractionReceipt>& Pair : ExtractionReceipts)
		{
			State.ExtractionReceipts.Add(Pair.Value);
		}
		State.ExtractionReceipts.Sort([](const FExtractionReceipt& A, const FExtractionReceipt& B)
		{
			return A.RequestId < B.RequestId;
		});
		return State;
	}

	bool FCirrovaPumpTankOwner::RestoreState(
		const FCirrovaPumpTankOwnerState& State,
		FString* OutError
	)
	{
		auto Fail = [OutError](const FString& Message)
		{
			if (OutError) { *OutError = Message; }
			return false;
		};
		if (State.Version != FCirrovaPumpTankOwnerState::CurrentVersion)
		{
			return Fail(FString::Printf(
				TEXT("账本快照版本不匹配：期望 %u，实际 %u。"),
				FCirrovaPumpTankOwnerState::CurrentVersion,
				State.Version));
		}
		if (!FMath::IsFinite(State.CapacityM3) || State.CapacityM3 <= 0.0f)
		{
			return Fail(TEXT("账本快照容量无效：CapacityM3 必须为有限正值。"));
		}
		if (bCapacityConfigured
			&& !FMath::IsNearlyEqual(
				CapacityM3,
				State.CapacityM3,
				1.0e-6f * FMath::Max(1.0f, FMath::Max(CapacityM3, State.CapacityM3))))
		{
			return Fail(FString::Printf(
				TEXT("账本快照容量与当前水箱不兼容：快照 %.9g，当前 %.9g。"),
				State.CapacityM3,
				CapacityM3));
		}
		const float Tolerance = FMath::Max(1.0e-6f, State.CapacityM3 * 1.0e-4f);
		auto Nearly = [Tolerance](const double A, const double B)
		{
			return FMath::Abs(A - B) <= static_cast<double>(Tolerance);
		};
		auto CheckNumber = [&Fail](const float Value, const TCHAR* Name)
		{
			if (!FMath::IsFinite(Value))
			{
				return Fail(FString::Printf(TEXT("账本快照字段 %s 为非有限值。"), Name));
			}
			if (Value < 0.0f)
			{
				return Fail(FString::Printf(TEXT("账本快照字段 %s 为负值。"), Name));
			}
			return true;
		};
		if (State.BusinessGeneration == 0)
		{
			return Fail(TEXT("账本快照业务代次无效：BusinessGeneration 必须 >= 1。"));
		}
		if (!CheckNumber(State.StoredM3, TEXT("StoredM3"))
			|| !CheckNumber(State.BypassedM3, TEXT("BypassedM3"))
			|| !CheckNumber(State.TotalExtractedM3, TEXT("TotalExtractedM3"))
			|| !CheckNumber(State.TotalAdmittedM3, TEXT("TotalAdmittedM3")))
		{
			return false;
		}
		if (State.StoredM3 > State.CapacityM3 + Tolerance)
		{
			return Fail(FString::Printf(
				TEXT("账本快照储水量超过容量：StoredM3=%.9g，CapacityM3=%.9g。"),
				State.StoredM3,
				State.CapacityM3));
		}
		if (State.NextWindowId == 0 || State.NextWindowId <= State.ConfirmedWindowId)
		{
			return Fail(FString::Printf(
				TEXT("账本快照窗口游标自相矛盾：ConfirmedWindowId=%llu，NextWindowId=%llu。"),
				static_cast<unsigned long long>(State.ConfirmedWindowId),
				static_cast<unsigned long long>(State.NextWindowId)));
		}
		if (State.NextWindowId != State.ConfirmedWindowId + 1)
		{
			return Fail(FString::Printf(
				TEXT("账本快照窗口记录与游标不一致：ConfirmedWindowId=%llu，NextWindowId=%llu。"),
				static_cast<unsigned long long>(State.ConfirmedWindowId),
				static_cast<unsigned long long>(State.NextWindowId)));
		}
		if (State.ConfirmedWindowId > static_cast<uint64>(MAX_int32)
			|| State.CommittedWindows.Num() != static_cast<int32>(State.ConfirmedWindowId))
		{
			return Fail(FString::Printf(
				TEXT("账本快照已提交窗口记录与游标不一致：ConfirmedWindowId=%llu，记录数=%d。"),
				static_cast<unsigned long long>(State.ConfirmedWindowId),
				State.CommittedWindows.Num()));
		}

		TSet<uint64> SeenCommitted;
		double SumAdmitted = 0.0;
		double SumBypassed = 0.0;
		double SumProduced = 0.0;
		for (const FCommittedWindowRecord& Record : State.CommittedWindows)
		{
			if (Record.WindowId == 0 || Record.WindowId > State.ConfirmedWindowId
				|| SeenCommitted.Contains(Record.WindowId))
			{
				return Fail(FString::Printf(
					TEXT("账本快照已提交窗口记录与游标不一致：WindowId=%llu。"),
					static_cast<unsigned long long>(Record.WindowId)));
			}
			SeenCommitted.Add(Record.WindowId);
			if (Record.Generation != State.BusinessGeneration)
			{
				return Fail(FString::Printf(
					TEXT("账本快照窗口业务代次不一致：WindowId=%llu，Generation=%llu，BusinessGeneration=%llu。"),
					static_cast<unsigned long long>(Record.WindowId),
					static_cast<unsigned long long>(Record.Generation),
					static_cast<unsigned long long>(State.BusinessGeneration)));
			}
			const FWindowSettlement& Settlement = Record.Settlement;
			if (Settlement.WindowId != Record.WindowId
				|| !CheckNumber(Settlement.ProducedM3, TEXT("Settlement.ProducedM3"))
				|| !CheckNumber(Settlement.AdmittedM3, TEXT("Settlement.AdmittedM3"))
				|| !CheckNumber(Settlement.StoredDeltaM3, TEXT("Settlement.StoredDeltaM3"))
				|| !CheckNumber(Settlement.BypassedM3, TEXT("Settlement.BypassedM3"))
				|| !CheckNumber(Settlement.StoredAfterM3, TEXT("Settlement.StoredAfterM3")))
			{
				return Fail(FString::Printf(
					TEXT("账本快照已提交窗口结算自相矛盾：WindowId=%llu。"),
					static_cast<unsigned long long>(Record.WindowId)));
			}
			if (Settlement.StoredAfterM3 > State.CapacityM3 + Tolerance)
			{
				return Fail(TEXT("账本快照窗口结算的储水量超过容量。"));
			}
			if (!Nearly(
				static_cast<double>(Settlement.AdmittedM3) + static_cast<double>(Settlement.BypassedM3),
				static_cast<double>(Settlement.ProducedM3)))
			{
				return Fail(FString::Printf(
					TEXT("账本快照窗口结算守恒不成立：WindowId=%llu，Admitted+Bypassed != Produced。"),
					static_cast<unsigned long long>(Record.WindowId)));
			}
			for (const FQuotaGrant& Grant : Settlement.Grants)
			{
				if (!CheckNumber(Grant.GrantedM3, TEXT("Settlement.Grant.GrantedM3"))) { return false; }
			}
			for (const FPumpProduction& Production : Settlement.ActualProductions)
			{
				if (!CheckNumber(Production.VolumeM3, TEXT("Settlement.ActualProduction.VolumeM3"))) { return false; }
			}
			SumAdmitted += static_cast<double>(Settlement.AdmittedM3);
			SumBypassed += static_cast<double>(Settlement.BypassedM3);
			SumProduced += static_cast<double>(Settlement.ProducedM3);
		}
		if (!Nearly(SumAdmitted, static_cast<double>(State.TotalAdmittedM3))
			|| !Nearly(SumBypassed, static_cast<double>(State.BypassedM3)))
		{
			return Fail(TEXT("账本快照已提交窗口汇总与累计入账/旁通不一致。"));
		}

		TSet<uint64> SeenPending;
		for (const FPendingWindowRecord& Pending : State.PendingWindows)
		{
			if (Pending.WindowId == 0 || Pending.WindowId <= State.NextWindowId
				|| SeenPending.Contains(Pending.WindowId))
			{
				return Fail(FString::Printf(
					TEXT("账本快照未来缓冲窗口与游标矛盾：WindowId=%llu，NextWindowId=%llu。"),
					static_cast<unsigned long long>(Pending.WindowId),
					static_cast<unsigned long long>(State.NextWindowId)));
			}
			SeenPending.Add(Pending.WindowId);
			for (const FPumpProduction& Production : Pending.Productions)
			{
				if (!CheckNumber(Production.VolumeM3, TEXT("Pending.Production.VolumeM3"))) { return false; }
			}
		}

		TSet<uint64> SeenReservations;
		double ReservedTotal = 0.0;
		for (const FReservationRecord& Reservation : State.Reservations)
		{
			if (Reservation.WindowId == 0 || Reservation.WindowId <= State.ConfirmedWindowId
				|| SeenReservations.Contains(Reservation.WindowId))
			{
				return Fail(FString::Printf(
					TEXT("账本快照配额预留与游标矛盾：WindowId=%llu，ConfirmedWindowId=%llu。"),
					static_cast<unsigned long long>(Reservation.WindowId),
					static_cast<unsigned long long>(State.ConfirmedWindowId)));
			}
			SeenReservations.Add(Reservation.WindowId);
			for (const FQuotaGrant& Grant : Reservation.Grants)
			{
				if (!CheckNumber(Grant.GrantedM3, TEXT("Reservation.GrantedM3"))) { return false; }
				ReservedTotal += static_cast<double>(Grant.GrantedM3);
			}
		}
		if (static_cast<double>(State.StoredM3) + ReservedTotal > static_cast<double>(State.CapacityM3) + Tolerance)
		{
			return Fail(TEXT("账本快照容量与预留/库存不兼容：库存与预留额度之和超过容量。"));
		}

		TSet<uint64> SeenReceipts;
		double ExtractedTotal = 0.0;
		for (const FExtractionReceipt& Receipt : State.ExtractionReceipts)
		{
			if (Receipt.RequestId == 0 || SeenReceipts.Contains(Receipt.RequestId))
			{
				return Fail(FString::Printf(
					TEXT("账本快照取水回执与请求身份矛盾：RequestId=%llu。"),
					static_cast<unsigned long long>(Receipt.RequestId)));
			}
			SeenReceipts.Add(Receipt.RequestId);
			if (!CheckNumber(Receipt.RequestedM3, TEXT("Receipt.RequestedM3"))
				|| !CheckNumber(Receipt.DispensedM3, TEXT("Receipt.DispensedM3"))
				|| !CheckNumber(Receipt.RemainingM3, TEXT("Receipt.RemainingM3")))
			{
				return false;
			}
			if (Receipt.DispensedM3 > Receipt.RequestedM3 + Tolerance)
			{
				return Fail(TEXT("账本快照取水回执发放量超过请求量。"));
			}
			if (Receipt.RemainingM3 > State.CapacityM3 + Tolerance)
			{
				return Fail(TEXT("账本快照取水回执剩余量超过容量。"));
			}
			ExtractedTotal += static_cast<double>(Receipt.DispensedM3);
		}
		if (!Nearly(ExtractedTotal, static_cast<double>(State.TotalExtractedM3)))
		{
			return Fail(TEXT("账本快照取水回执汇总与 TotalExtractedM3 不一致。"));
		}

		const double ConservedProduced = static_cast<double>(State.StoredM3)
			+ static_cast<double>(State.TotalExtractedM3)
			+ static_cast<double>(State.BypassedM3);
		if (!Nearly(
			static_cast<double>(State.StoredM3) + static_cast<double>(State.TotalExtractedM3),
			static_cast<double>(State.TotalAdmittedM3)))
		{
			return Fail(TEXT("账本快照库存/取水/累计入账守恒不成立。"));
		}
		if (!Nearly(SumProduced, ConservedProduced))
		{
			return Fail(TEXT("账本快照产出守恒不成立：Stored+Extracted+Bypassed != Produced。"));
		}

		FCirrovaPumpTankOwner Candidate;
		Candidate.CapacityM3 = State.CapacityM3;
		Candidate.bCapacityConfigured = true;
		Candidate.StoredM3 = State.StoredM3;
		Candidate.BypassedM3 = State.BypassedM3;
		Candidate.TotalExtractedM3 = State.TotalExtractedM3;
		Candidate.TotalAdmittedM3 = State.TotalAdmittedM3;
		Candidate.BusinessGeneration = State.BusinessGeneration;
		Candidate.NextWindowId = State.NextWindowId;
		Candidate.ConfirmedWindowId = State.ConfirmedWindowId;
		Candidate.CommittedWindows.Reserve(State.CommittedWindows.Num());
		for (const FCommittedWindowRecord& Record : State.CommittedWindows)
		{
			Candidate.CommittedWindows.Add(Record.WindowId, Record);
		}
		Candidate.PendingWindows.Reserve(State.PendingWindows.Num());
		for (const FPendingWindowRecord& Pending : State.PendingWindows)
		{
			Candidate.PendingWindows.Add(Pending.WindowId, Pending.Productions);
		}
		Candidate.Reservations.Reserve(State.Reservations.Num());
		for (const FReservationRecord& Record : State.Reservations)
		{
			FReservation Reservation;
			Reservation.WindowId = Record.WindowId;
			Reservation.Grants = Record.Grants;
			Candidate.Reservations.Add(Record.WindowId, MoveTemp(Reservation));
		}
		Candidate.ExtractionReceipts.Reserve(State.ExtractionReceipts.Num());
		for (const FExtractionReceipt& Receipt : State.ExtractionReceipts)
		{
			Candidate.ExtractionReceipts.Add(Receipt.RequestId, Receipt);
		}
		*this = MoveTemp(Candidate);
		if (OutError) { OutError->Reset(); }
		return true;
	}
}

void RegisterTestPumpExampleModules()
{
	FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
	constexpr uint32 EffectorBit = 1u << static_cast<uint32>(CirrovaContainer::EExecutionClass::Effector);
	constexpr uint32 DrivetrainBit = 1u << static_cast<uint32>(CirrovaContainer::EExecutionClass::Drivetrain1D);

	if (!Registry.IsRegistered(FName(TEXT("Pump"))))
	{
		FCirrovaModuleTypeDescriptor Descriptor;
		Descriptor.TypeId = FName(TEXT("Pump"));
		Descriptor.GraphTypeId = 9101;
		Descriptor.ExecutionClass = CirrovaContainer::EExecutionClass::Effector;
		Descriptor.Ports.Add(MakeInputPort(FName(TEXT("Trigger")), CirrovaContainer::EDomain::SignalScalar));
		Descriptor.Ports.Add(MakeInputPort(FName(TEXT("Shaft")), CirrovaContainer::EDomain::Rotational1D));

		FCirrovaModeSchema Mode;
		Mode.ModeId = 1;
		Mode.Priority = 0;
		Mode.ClassMask = DrivetrainBit | EffectorBit;
		Mode.RequiredCapabilities = CirrovaHostCapability::Drivetrain1D;
		Mode.RequiredPorts.Add(0);
		Mode.RequiredPorts.Add(1);
		Descriptor.Modes.Add(Mode);

		Descriptor.Parameters.Add(FCirrovaParameterSchema(
			ParamDisplacement, 5.0e-5f, 1.0e-9f, 1.0e3f,
			TEXT("m^3/rev"), TEXT("泵每转排量 D")));
		Descriptor.Parameters.Add(FCirrovaParameterSchema(
			ParamPressureDelta, 100000.0f, 0.0f, 1.0e9f,
			TEXT("Pa"), TEXT("泵进出口压差 Δp")));
		Descriptor.Parameters.Add(FCirrovaParameterSchema(
			ParamVolumetricEfficiency, 1.0f, 0.0f, 1.0f,
			TEXT(""), TEXT("容积效率 ηv，位于 (0,1]"), true, false));
		Descriptor.Parameters.Add(FCirrovaParameterSchema(
			ParamMechanicalEfficiency, 1.0f, 0.0f, 1.0f,
			TEXT(""), TEXT("机械效率 ηm，位于 (0,1]"), true, false));
		Descriptor.Parameters.Add(FCirrovaParameterSchema(
			ParamMinActiveOmega, PumpDefaultMinActiveOmega, 0.0f, 1.0e3f,
			TEXT("rad/s"), TEXT("正向抽水的最小轴角速度")));
		AddPumpOutputSchemas(Descriptor.Outputs);

		Registry.Register(
			Descriptor,
			[](const FCirrovaModuleConfig& Config) -> TUniquePtr<FCirrovaModuleExecutor>
			{
				const CirrovaTestPump::FPumpParams Params = ReadPumpParams(Config);
				if (!CirrovaTestPump::ValidateParams(Params)) { return nullptr; }
				return MakeUnique<FPumpModule>(Config, Params);
			}
		);
	}

	if (!Registry.IsRegistered(FName(TEXT("PumpGovernor"))))
	{
		FCirrovaModuleTypeDescriptor Descriptor;
		Descriptor.TypeId = FName(TEXT("PumpGovernor"));
		Descriptor.GraphTypeId = 9102;
		Descriptor.ExecutionClass = CirrovaContainer::EExecutionClass::Effector;
		Descriptor.Ports.Add(MakeInputPort(FName(TEXT("Trigger")), CirrovaContainer::EDomain::SignalScalar));
		Descriptor.Ports.Add(MakeInputPort(FName(TEXT("Shaft")), CirrovaContainer::EDomain::Rotational1D));

		FCirrovaModeSchema Mode;
		Mode.ModeId = 1;
		Mode.Priority = 0;
		Mode.ClassMask = DrivetrainBit | EffectorBit;
		Mode.RequiredCapabilities = CirrovaHostCapability::Drivetrain1D;
		Mode.RequiredPorts.Add(1);
		Descriptor.Modes.Add(Mode);

		Descriptor.Parameters.Add(FCirrovaParameterSchema(
			ParamTargetOmega, 125.663706f, -10000.0f, 10000.0f,
			TEXT("rad/s"), TEXT("目标轴角速度")));
		Descriptor.Parameters.Add(FCirrovaParameterSchema(
			ParamMaxTorque, 100.0f, 0.0f, 1.0e5f,
			TEXT("N·m"), TEXT("最大调节扭矩")));
		Descriptor.Parameters.Add(FCirrovaParameterSchema(
			ParamProportionalGain, 20.0f, 0.0f, 1000.0f,
			TEXT("N·m/(rad/s)"), TEXT("比例增益")));
		Descriptor.Parameters.Add(FCirrovaParameterSchema(
			ParamIntegralGain, 5.0f, 0.0f, 1000.0f,
			TEXT("N·m/rad"), TEXT("积分增益")));

		Registry.Register(
			Descriptor,
			[](const FCirrovaModuleConfig& Config) -> TUniquePtr<FCirrovaModuleExecutor>
			{
				return MakeUnique<FPumpGovernorModule>(Config);
			}
		);
	}

	if (!Registry.IsRegistered(FName(TEXT("PumpBudgetHog"))))
	{
		FCirrovaModuleTypeDescriptor Descriptor;
		Descriptor.TypeId = FName(TEXT("PumpBudgetHog"));
		Descriptor.GraphTypeId = 9103;
		Descriptor.ExecutionClass = CirrovaContainer::EExecutionClass::Effector;
		Descriptor.Ports.Add(MakeInputPort(FName(TEXT("Trigger")), CirrovaContainer::EDomain::SignalScalar));
		Descriptor.Ports.Add(MakeInputPort(FName(TEXT("Shaft")), CirrovaContainer::EDomain::Rotational1D));

		FCirrovaModeSchema Mode;
		Mode.ModeId = 1;
		Mode.Priority = 0;
		Mode.ClassMask = DrivetrainBit | EffectorBit;
		Mode.RequiredCapabilities = CirrovaHostCapability::Drivetrain1D;
		Mode.RequiredPorts.Add(1);
		Descriptor.Modes.Add(Mode);

		Registry.Register(
			Descriptor,
			[](const FCirrovaModuleConfig&) -> TUniquePtr<FCirrovaModuleExecutor>
			{
				return MakeUnique<FPumpBudgetHogModule>();
			}
		);
	}
}

FName UTestPumpTankManagerBehavior::GetSpeedKey(const int64 PumpStableId) const
{
	return FName(*FString::Printf(TEXT("Pump.%lld.SpeedRadPerSec"), PumpStableId));
}

FName UTestPumpTankManagerBehavior::GetFlowKey(const int64 PumpStableId) const
{
	return FName(*FString::Printf(TEXT("Pump.%lld.FlowLps"), PumpStableId));
}

FName UTestPumpTankManagerBehavior::GetAngleKey(const int64 PumpStableId) const
{
	return FName(*FString::Printf(TEXT("Pump.%lld.AngleRad"), PumpStableId));
}

FString UTestPumpTankManagerBehavior::GetConfigSignature_Implementation() const
{
	FString Signature = FString::Printf(
		TEXT("%s|%s|%.6f|%d|%s"),
		*Super::GetConfigSignature_Implementation(),
		TankOwner ? *TankOwner->GetName() : TEXT("None"),
		MaxPerPumpPerWindowM3,
		bAllowPumping ? 1 : 0,
		*GetTankLevelKey().ToString()
	);
	for (int32 Index = 0; Index < PumpStableIds.Num(); ++Index)
	{
		const FName Channel = PumpEnableChannels.IsValidIndex(Index) ? PumpEnableChannels[Index] : NAME_None;
		Signature += FString::Printf(TEXT("|%lld:%s"), PumpStableIds[Index], *Channel.ToString());
	}
	return Signature;
}

void UTestPumpTankManagerBehavior::MigrateStateFrom_Implementation(UCirrovaGameplayBehavior* Previous)
{
	const UTestPumpTankManagerBehavior* Prior = Cast<UTestPumpTankManagerBehavior>(Previous);
	if (!Prior) { return; }
	EvaluateCount = Prior->EvaluateCount;
	CommittedWindowCount = Prior->CommittedWindowCount;
	LastCommittedWindowId = Prior->LastCommittedWindowId;
}

void UTestPumpTankManagerBehavior::GetSubscriptions_Implementation(
	TArray<FCirrovaGameplaySubscription>& OutSubscriptions
) const
{
	for (const int64 StableId : PumpStableIds)
	{
		FCirrovaGameplaySubscription CumulativeSubscription;
		CumulativeSubscription.Kind = ECirrovaGameplaySubscriptionKind::ModuleOutput;
		CumulativeSubscription.ModuleStableId = StableId;
		CumulativeSubscription.Key = FName(TEXT("CumulativeVolumeM3"));
		OutSubscriptions.Add(CumulativeSubscription);

		FCirrovaGameplaySubscription FlowSubscription;
		FlowSubscription.Kind = ECirrovaGameplaySubscriptionKind::ModuleOutput;
		FlowSubscription.ModuleStableId = StableId;
		FlowSubscription.Key = FName(TEXT("FlowM3PerSec"));
		OutSubscriptions.Add(FlowSubscription);
	}
}

void UTestPumpTankManagerBehavior::OnActivate_Implementation(const FCirrovaGameplayBehaviorContext& Context)
{
	if (!TankOwner || PumpStableIds.IsEmpty() || PumpEnableChannels.Num() != PumpStableIds.Num()) { return; }
	const int32 Count = PumpStableIds.Num();
	LastCumulativeM3.Init(0.0f, Count);
	PendingVolumeM3.Init(0.0f, Count);
	LastFlowM3PerSec.Init(0.0f, Count);
	LastSpeedRadPerSec.Init(0.0f, Count);
	LastEffectiveAngleRad.Init(0.0f, Count);
	for (int32 Index = 0; Index < Count; ++Index)
	{
		FCirrovaModuleOutputValue Value;
		if (Context.TryReadModuleOutput(PumpStableIds[Index], FName(TEXT("CumulativeVolumeM3")), Value)
			&& Value.bValid)
		{
			LastCumulativeM3[Index] = Value.Value;
		}
	}
	ActiveWindowId = TankOwner->Ledger.GetNextWindowId();
	ReserveNextWindow(Context);
	PublishPresentationValues(Context, TankOwner->Ledger.GetStoredM3());
}

void UTestPumpTankManagerBehavior::ReserveNextWindow(const FCirrovaGameplayBehaviorContext& Context)
{
	if (!TankOwner) { return; }
	TArray<CirrovaTestPump::FQuotaRequest> Requests;
	Requests.Reserve(PumpStableIds.Num());
	for (const int64 StableId : PumpStableIds)
	{
		CirrovaTestPump::FQuotaRequest Request;
		Request.PumpStableId = StableId;
		Request.MaxM3 = FMath::Max(0.0f, MaxPerPumpPerWindowM3);
		Requests.Add(Request);
	}
	bool bAlreadyReserved = false;
	const TArray<CirrovaTestPump::FQuotaGrant> Grants =
		TankOwner->Ledger.ReserveWindow(ActiveWindowId, Requests, &bAlreadyReserved);
	ApplyEnableChannels(Context, Grants);
}

void UTestPumpTankManagerBehavior::ApplyEnableChannels(
	const FCirrovaGameplayBehaviorContext& Context,
	const TArray<CirrovaTestPump::FQuotaGrant>& Grants
)
{
	for (int32 Index = 0; Index < PumpStableIds.Num() && Index < PumpEnableChannels.Num(); ++Index)
	{
		const FName Channel = PumpEnableChannels[Index];
		if (Channel.IsNone()) { continue; }
		float GrantedM3 = 0.0f;
		if (bAllowPumping)
		{
			for (const CirrovaTestPump::FQuotaGrant& Grant : Grants)
			{
				if (Grant.PumpStableId == PumpStableIds[Index])
				{
					GrantedM3 = Grant.GrantedM3;
					break;
				}
			}
		}
		Context.RequestControl(Channel, GrantedM3 > 0.0f ? 1.0f : 0.0f);
	}
}

void UTestPumpTankManagerBehavior::OnEvaluate_Implementation(const FCirrovaGameplayBehaviorContext& Context)
{
	++EvaluateCount;
	if (!TankOwner || PumpStableIds.IsEmpty() || PumpEnableChannels.Num() != PumpStableIds.Num()) { return; }
	const int32 Count = PumpStableIds.Num();
	if (LastCumulativeM3.Num() != Count)
	{
		LastCumulativeM3.Init(0.0f, Count);
		PendingVolumeM3.Init(0.0f, Count);
		LastFlowM3PerSec.Init(0.0f, Count);
		LastSpeedRadPerSec.Init(0.0f, Count);
		LastEffectiveAngleRad.Init(0.0f, Count);
	}

	TArray<CirrovaTestPump::FPumpProduction> Productions;
	Productions.Reserve(Count);
	for (int32 Index = 0; Index < Count; ++Index)
	{
		const int64 StableId = PumpStableIds[Index];
		FCirrovaModuleOutputValue Value;
		if (Context.TryReadModuleOutput(StableId, FName(TEXT("CumulativeVolumeM3")), Value) && Value.bValid)
		{
			const float Delta = Value.Value - LastCumulativeM3[Index];
			if (FMath::IsFinite(Delta) && Delta > 0.0f)
			{
				PendingVolumeM3[Index] += Delta;
				if (!FMath::IsFinite(PendingVolumeM3[Index])) { PendingVolumeM3[Index] = 0.0f; }
			}
			LastCumulativeM3[Index] = Value.Value;
		}
		if (Context.TryReadModuleOutput(StableId, FName(TEXT("FlowM3PerSec")), Value) && Value.bValid)
		{
			LastFlowM3PerSec[Index] = Value.Value;
		}
		if (Context.TryReadModuleOutput(StableId, FName(TEXT("ShaftOmegaRadPerSec")), Value) && Value.bValid)
		{
			LastSpeedRadPerSec[Index] = Value.Value;
		}
		if (Context.TryReadModuleOutput(StableId, FName(TEXT("EffectiveAngleRad")), Value) && Value.bValid)
		{
			LastEffectiveAngleRad[Index] = Value.Value;
		}
		CirrovaTestPump::FPumpProduction Production;
		Production.PumpStableId = StableId;
		Production.VolumeM3 = PendingVolumeM3[Index];
		Productions.Add(Production);
	}

	CirrovaTestPump::EIntervalResult CommitResult = CirrovaTestPump::EIntervalResult::Invalid;
	const CirrovaTestPump::FWindowSettlement Settlement =
		TankOwner->Ledger.CommitWindow(ActiveWindowId, Productions, &CommitResult);
	if (CommitResult == CirrovaTestPump::EIntervalResult::Applied)
	{
		++CommittedWindowCount;
		LastCommittedWindowId = ActiveWindowId;
	}
	PendingVolumeM3.Init(0.0f, Count);
	ActiveWindowId = TankOwner->Ledger.GetNextWindowId();
	ReserveNextWindow(Context);
	PublishPresentationValues(Context, Settlement.StoredAfterM3);
	bLastCommandFlag = true;
}

void UTestPumpTankManagerBehavior::OnDeactivate_Implementation(const FCirrovaGameplayBehaviorContext& Context)
{
	(void)Context;
	PendingVolumeM3.Reset();
}

void UTestPumpTankManagerBehavior::PublishPresentationValues(
	const FCirrovaGameplayBehaviorContext& Context,
	const float TotalVolumeM3
)
{
	(void)TotalVolumeM3;
	if (!Context.Vehicle || !TankOwner) { return; }
	const int32 Count = PumpStableIds.Num();
	float TotalFlowLps = 0.0f;
	for (int32 Index = 0; Index < Count; ++Index)
	{
		const float FlowLps = CirrovaTestPump::CubicMetersToLiters(LastFlowM3PerSec[Index]);
		TotalFlowLps += FlowLps;
		Context.Vehicle->SetGameplayValue(GetSpeedKey(PumpStableIds[Index]), LastSpeedRadPerSec[Index]);
		Context.Vehicle->SetGameplayValue(GetFlowKey(PumpStableIds[Index]), FlowLps);
		Context.Vehicle->SetGameplayValue(GetAngleKey(PumpStableIds[Index]), LastEffectiveAngleRad[Index]);
	}
	const float CapacityM3 = TankOwner->Ledger.GetCapacityM3();
	const float Level = CapacityM3 > 0.0f
		? FMath::Clamp(TankOwner->Ledger.GetStoredM3() / CapacityM3, 0.0f, 1.0f)
		: 0.0f;
	Context.Vehicle->SetGameplayValue(GetTankLevelKey(), Level);
	Context.Vehicle->SetGameplayValue(GetTankFlowKey(), TotalFlowLps);
}
