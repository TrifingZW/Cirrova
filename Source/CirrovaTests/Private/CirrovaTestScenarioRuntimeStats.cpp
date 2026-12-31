#include "CirrovaTestScenarios.h"

#include "CirrovaCommandBuffer.h"
#include "CirrovaModule.h"
#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleRegistry.h"
#include "CirrovaNetworkPhysics.h"
#include "CirrovaRuntimeStats.h"
#include "CirrovaTestGameplayBehaviors.h"
#include "CirrovaTestVehicle.h"
#include "CirrovaVehicleComponent.h"
#include "Serialization/MemoryWriter.h"
#include "UObject/StrongObjectPtr.h"

#include <initializer_list>

namespace
{
#pragma region T149 Helpers

	class FT149SpinnerExecutor final : public FCirrovaModuleExecutor
	{
	public:
		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
		{
			const float DeltaTime = FMath::IsFinite(Context.DeltaTime) ? FMath::Max(Context.DeltaTime, 0.0f) : 0.0f;
			Angle += 100.0f * DeltaTime;
			Omega = 100.0f;
			Commands.AddForce(FVector(1.0f, 0.0f, 0.0f), FVector::ZeroVector, Context.ModuleIndex);
		}

		virtual void Reset() override
		{
			Angle = 0.0f;
			Omega = 0.0f;
		}

		virtual void GetOutputDeclarations(TArray<FCirrovaModuleOutputSchema>& Out) const override
		{
			FCirrovaModuleOutputSchema AngleSchema;
			AngleSchema.Key = FName(TEXT("CumulativeAngleRad"));
			AngleSchema.Phase = ECirrovaSamplePhase::PostSolveResult;
			AngleSchema.Unit = ECirrovaOutputUnit::Radians;
			Out.Add(AngleSchema);
			FCirrovaModuleOutputSchema OmegaSchema;
			OmegaSchema.Key = FName(TEXT("ShaftOmegaRadPerSec"));
			OmegaSchema.Phase = ECirrovaSamplePhase::PostSolveResult;
			OmegaSchema.Unit = ECirrovaOutputUnit::RadiansPerSecond;
			Out.Add(OmegaSchema);
		}

		virtual void GetOutputValues(TArray<FCirrovaModuleOutputValue>& Out) const override
		{
			FCirrovaModuleOutputValue AngleValue;
			AngleValue.Key = FName(TEXT("CumulativeAngleRad"));
			AngleValue.Value = Angle;
			AngleValue.Unit = ECirrovaOutputUnit::Radians;
			AngleValue.bValid = true;
			Out.Add(AngleValue);
			FCirrovaModuleOutputValue OmegaValue;
			OmegaValue.Key = FName(TEXT("ShaftOmegaRadPerSec"));
			OmegaValue.Value = Omega;
			OmegaValue.Unit = ECirrovaOutputUnit::RadiansPerSecond;
			OmegaValue.bValid = true;
			Out.Add(OmegaValue);
		}

	private:
		float Angle = 0.0f;
		float Omega = 0.0f;
	};

	void RegisterT149Spinner()
	{
		const FName TypeId(TEXT("T149Spinner"));
		FCirrovaResolvedModuleDefinition Existing;
		if (FCirrovaModuleCatalog::Get().ResolveByTypeId(TypeId, Existing)) { return; }

		UCirrovaModuleDefinition* Definition = NewObject<UCirrovaModuleDefinition>(GetTransientPackage());
		Definition->TypeId = TypeId;
		Definition->DisplayName = FText::FromString(TEXT("T149 Spinner"));
		Definition->Description = FText::FromString(TEXT("统计测试用恒速旋转模块"));
		Definition->ExecutionClass = ECirrovaModuleExecutionClass::Effector;
		Definition->GraphTypeId = 0x14914901ULL;
		Definition->ExecutorId = TypeId;
		FCirrovaModulePortDefinition TriggerPort;
		TriggerPort.Name = FName(TEXT("Trigger"));
		TriggerPort.Domain = ECirrovaModulePortDomain::SignalScalar;
		TriggerPort.Direction = ECirrovaModulePortDirection::Input;
		Definition->Ports.Add(TriggerPort);
		for (const TCHAR* Key : { TEXT("CumulativeAngleRad"), TEXT("ShaftOmegaRadPerSec") })
		{
			FCirrovaModuleOutputDeclaration Output;
			Output.Key = FName(Key);
			Output.Phase = ECirrovaModuleSamplePhase::PostSolveResult;
			Output.Unit = FString(Key) == TEXT("CumulativeAngleRad")
				? ECirrovaModuleOutputUnit::Radians
				: ECirrovaModuleOutputUnit::RadiansPerSecond;
			Definition->Outputs.Add(Output);
		}
		FCirrovaModuleCatalog::Get().RegisterDefinition(Definition);

		FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
		if (Registry.IsRegistered(TypeId)) { return; }
		FCirrovaModuleTypeDescriptor Descriptor;
		Descriptor.TypeId = TypeId;
		Descriptor.GraphTypeId = 0x14914901ULL;
		Descriptor.ExecutionClass = CirrovaContainer::EExecutionClass::Effector;
		FCirrovaPortSchema TriggerSchema;
		TriggerSchema.Name = FName(TEXT("Trigger"));
		TriggerSchema.Domain = CirrovaContainer::EDomain::SignalScalar;
		TriggerSchema.Direction = CirrovaContainer::EDirection::Input;
		TriggerSchema.MaxConnections = 1;
		Descriptor.Ports.Add(TriggerSchema);
		FCirrovaModuleOutputSchema AngleSchema;
		AngleSchema.Key = FName(TEXT("CumulativeAngleRad"));
		AngleSchema.Phase = ECirrovaSamplePhase::PostSolveResult;
		AngleSchema.Unit = ECirrovaOutputUnit::Radians;
		Descriptor.Outputs.Add(AngleSchema);
		FCirrovaModuleOutputSchema OmegaSchema;
		OmegaSchema.Key = FName(TEXT("ShaftOmegaRadPerSec"));
		OmegaSchema.Phase = ECirrovaSamplePhase::PostSolveResult;
		OmegaSchema.Unit = ECirrovaOutputUnit::RadiansPerSecond;
		Descriptor.Outputs.Add(OmegaSchema);
		Registry.Register(
			Descriptor,
			[](const FCirrovaModuleConfig&) -> TUniquePtr<FCirrovaModuleExecutor>
			{
				return MakeUnique<FT149SpinnerExecutor>();
			});
	}

	FCirrovaNetworkChannelValue T149MakeBoolChannel(const TCHAR* Name, const bool Value)
	{
		return CirrovaNetworkChannelValueFromInput(FName(Name), FCirrovaChannelValue::MakeBool(Value));
	}

	FCirrovaNetworkChannelValue T149MakeIntChannel(const TCHAR* Name, const int32 Value)
	{
		return CirrovaNetworkChannelValueFromInput(FName(Name), FCirrovaChannelValue::MakeInt(Value));
	}

	FCirrovaNetworkChannelValue T149MakeFloatChannel(const TCHAR* Name, const float Value)
	{
		return CirrovaNetworkChannelValueFromInput(FName(Name), FCirrovaChannelValue::MakeFloat(Value));
	}

	FCirrovaNetworkChannelValue T149MakeVector2Channel(const TCHAR* Name, const float X, const float Y)
	{
		return CirrovaNetworkChannelValueFromInput(FName(Name), FCirrovaChannelValue::MakeVector2D(FVector2D(X, Y)));
	}

	void T149SortChannels(TArray<FCirrovaNetworkChannelValue>& Channels)
	{
		Channels.Sort([](const FCirrovaNetworkChannelValue& A, const FCirrovaNetworkChannelValue& B)
		{
			return A.ChannelId < B.ChannelId;
		});
	}

	TArray<FCirrovaNetworkChannelValue> T149MakeTestChannels()
	{
		TArray<FCirrovaNetworkChannelValue> Channels = {
			T149MakeBoolChannel(TEXT("T80.Bool"), true),
			T149MakeIntChannel(TEXT("T80.Int"), 7),
			T149MakeFloatChannel(TEXT("T80.Float"), 1.5f),
			T149MakeVector2Channel(TEXT("T80.Vec2"), 1.0f, 2.0f)
		};
		T149SortChannels(Channels);
		return Channels;
	}

	FCirrovaNetworkInputs T149MakeTestInputs()
	{
		FCirrovaNetworkInputs Inputs;
		Inputs.ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
		Inputs.Control.Throttle = 0.5f;
		Inputs.Control.Steering = 0.25f;
		Inputs.Control.Gear = 2;
		Inputs.Control.Flags = CirrovaNetworkControlFlags::KeepAwake | CirrovaNetworkControlFlags::EngineEnabled;
		Inputs.Control.InputTimestamp = 10;
		Inputs.Control.Channels = T149MakeTestChannels();
		return Inputs;
	}

	int32 T149SerializeInputsSize(
		FCirrovaNetworkInputs& Data,
		FCirrovaNetworkInputs* DeltaSource,
		UActorComponent* Component
	)
	{
		Data.SetImplementationComponent(Component);
		if (DeltaSource) { Data.SetDeltaSourceData(DeltaSource); }
		else { Data.ClearDeltaSourceData(); }
		TArray<uint8> Bytes;
		FMemoryWriter Writer(Bytes);
		bool bSuccess = false;
		Data.NetSerialize(Writer, nullptr, bSuccess);
		Data.ClearDeltaSourceData();
		Data.ClearImplementationComponent();
		return bSuccess ? Bytes.Num() : -1;
	}

	int32 T149SerializeStateSize(
		FCirrovaNetworkState& Data,
		FCirrovaNetworkState* DeltaSource,
		UActorComponent* Component
	)
	{
		Data.SetImplementationComponent(Component);
		if (DeltaSource) { Data.SetDeltaSourceData(DeltaSource); }
		else { Data.ClearDeltaSourceData(); }
		TArray<uint8> Bytes;
		FMemoryWriter Writer(Bytes);
		bool bSuccess = false;
		Data.NetSerialize(Writer, nullptr, bSuccess);
		Data.ClearDeltaSourceData();
		Data.ClearImplementationComponent();
		return bSuccess ? Bytes.Num() : -1;
	}

#pragma endregion

	class FT149StatsHotPathScenario final : public FCirrovaTestScenario
	{
	public:
		FT149StatsHotPathScenario() : FCirrovaTestScenario(TEXT("T149"), 30.0f) {}

	private:
		enum class EPhase
		{
			Warmup,
			NoBehaviorWait,
			PropellerAcceptWait,
			BehaviorsActiveWait,
			BehaviorsSampleWait,
			ResendWait,
			DeferredWait,
			FinalHoldWait,
			Done
		};

		static constexpr int64 PropellerStableId = 14901;
		static constexpr int64 DeferredGraphModuleStableId = 14920;
		static constexpr int64 DeferredScopeStableId = 14960;

		const FName ScopeType = FName(TEXT("StatsScope"));
		const FName EventKey = FName(TEXT("T149.Event"));

		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		int64 ExpectedRevision = 0;
		int64 DeferredRevisionBefore = 0;

		TStrongObjectPtr<UTestModuleOutputBehavior> TemplateA;
		TStrongObjectPtr<UTestModuleOutputBehavior> TemplateB;
		TStrongObjectPtr<UTestModuleOutputBehavior> TemplateC;
		TStrongObjectPtr<UTestModuleOutputBehavior> TemplateD;
		TStrongObjectPtr<UTestModuleOutputBehavior> TemplateE;
		TStrongObjectPtr<UTestReentrantBehavior> TemplateDeferred;
		TStrongObjectPtr<UTestModuleOutputBehavior> InstanceA;
		TStrongObjectPtr<UTestModuleOutputBehavior> InstanceB;
		TStrongObjectPtr<UTestModuleOutputBehavior> InstanceC;
		TStrongObjectPtr<UTestModuleOutputBehavior> InstanceD;
		TStrongObjectPtr<UTestModuleOutputBehavior> InstanceE;
		TStrongObjectPtr<UTestReentrantBehavior> DeferredInstance;

		int32 DiscreteCalls = 0;
		int32 ProjectCalls = 0;
		int32 DamageCalls = 0;
		int32 ImpulseCalls = 0;

		bool bHavePrevPropAngle = false;
		float PrevPropAngle = 0.0f;
		int32 PropAngleChanges = 0;
		bool bSawValidPropAngle = false;
		bool bSawValidPropOmega = false;

		bool bHavePrevSampleA = false;
		float PrevSampleA = 0.0f;
		int32 SampleAChanges = 0;
		int32 SampleStartAValid = 0;
		int32 SampleStartBValid = 0;
		int32 SampleStartCValid = 0;

		int32 ResendAValidBefore = 0;
		int32 ResendBValidBefore = 0;
		int32 ResendCValidBefore = 0;
		int32 ResendEventCountBefore = 0;
		int32 ResendSubscriptionsBefore = 0;
		int32 ResendInstancesBefore = 0;

		static FCirrovaModuleGraphDocument MakePropellerDocument(
			const int64 AssemblyId,
			const int64 ModuleId
		)
		{
			FCirrovaModuleGraphDocument Doc;
			Doc.AssemblyId = AssemblyId;
			FCirrovaGraphModule& Module = Doc.Modules.AddDefaulted_GetRef();
			Module.StableId = ModuleId;
			Module.TypeId = FName(TEXT("T149Spinner"));
			Module.LocalTransform = FTransform::Identity;
			return Doc;
		}

		TArray<UCirrovaGameplayBehavior*> GetBaseTemplates() const
		{
			TArray<UCirrovaGameplayBehavior*> Templates;
			Templates.Reserve(5);
			// 故意乱序传给 SetGameplayBehaviorTemplates，验证排序由 Order 决定而非数组顺序。
			Templates.Add(TemplateE.Get());
			Templates.Add(TemplateC.Get());
			Templates.Add(TemplateA.Get());
			Templates.Add(TemplateD.Get());
			Templates.Add(TemplateB.Get());
			return Templates;
		}

		TArray<UCirrovaGameplayBehavior*> GetExtendedTemplates() const
		{
			TArray<UCirrovaGameplayBehavior*> Templates = GetBaseTemplates();
			Templates.Add(TemplateDeferred.Get());
			return Templates;
		}

		void CheckTimingStat(
			const TCHAR* Label,
			const FCirrovaStageTimingStat& Stat,
			const bool bRequireSamples,
			const bool bCheckPeakVsLast
		)
		{
			AddCheck(
				FMath::IsFinite(Stat.TotalMs) && Stat.TotalMs >= 0.0
					&& FMath::IsFinite(Stat.PeakMs) && Stat.PeakMs >= 0.0
					&& FMath::IsFinite(Stat.LastMs) && Stat.LastMs >= 0.0,
				FString::Printf(TEXT("T149 %s timing not finite/non-negative"), Label));
			if (bRequireSamples)
			{
				AddCheck(Stat.SampleCount > 0,
					FString::Printf(TEXT("T149 %s stage recorded no timing samples"), Label));
			}
			if (Stat.SampleCount > 0)
			{
				AddCheck(Stat.GetAverageMs() <= Stat.PeakMs + 1.0e-6,
					FString::Printf(TEXT("T149 %s average timing exceeds peak"), Label));
			}
			if (bCheckPeakVsLast)
			{
				AddCheck(Stat.PeakMs + 1.0e-9 >= Stat.LastMs,
					FString::Printf(TEXT("T149 %s peak timing below last timing"), Label));
			}
		}

		void AddTimingMetrics(const TCHAR* Prefix, const FCirrovaStageTimingStat& Stat)
		{
			AddMetric(FString::Printf(TEXT("%s_samples"), Prefix), Stat.SampleCount);
			AddMetric(FString::Printf(TEXT("%s_avg_ms"), Prefix), Stat.GetAverageMs());
			AddMetric(FString::Printf(TEXT("%s_peak_ms"), Prefix), Stat.PeakMs);
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			RegisterT149Spinner();
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = 1000.0f;
			const FTransform Pose(Harness.GetTestOrigin() + FVector(0.0f, 0.0f, 5000.0f));
			ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
			if (!IsValid(Rig) || !Rig->GetChassis() || !Rig->GetVehicleComponent())
			{
				Fail(TEXT("T149 stats rig spawn failed"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("stats_hot_path"));
			Rig->GetChassis()->SetEnableGravity(false);
			Rig->ZeroMotion();
			Rig->KeepAwake();
			Rig->SetInputs(0.0f, 0.0f, 0.0f, 1);

			UCirrovaVehicleComponent* Component = Rig->GetVehicleComponent();
			Component->SetPresentationEnabled(false);

			Component->SetGameplayDiscreteActionHandler(
				[this](const FCirrovaGameplayDiscreteActionRequest&)
				{
					++DiscreteCalls;
				});
			Component->SetGameplayProjectCallHandler(
				[this](const FCirrovaGameplayProjectCall&)
				{
					++ProjectCalls;
					return true;
				});
			Component->SetGameplayDamageHandler(
				[this](const FCirrovaGameplayDamageRequest&)
				{
					++DamageCalls;
				});
			Component->SetGameplayImpulseHandler(
				[this](const FCirrovaGameplayImpulseRequest&)
				{
					++ImpulseCalls;
				});

			auto ConfigureBehavior = [this](
				UTestModuleOutputBehavior* Behavior,
				const TCHAR* BehaviorId,
				const int64 ScopeStableId,
				const int32 Order,
				const int64 ModuleId,
				const TCHAR* Key
			)
			{
				Behavior->BehaviorId = FName(BehaviorId);
				Behavior->TargetModuleType = ScopeType;
				Behavior->TargetModuleStableId = ScopeStableId;
				Behavior->bRequiresPhysicsModule = false;
				Behavior->Order = Order;
				Behavior->ModuleStableId = ModuleId;
				Behavior->OutputKey = FName(Key);
				Behavior->EventKey = EventKey;
			};

			UTestModuleOutputBehavior* RawA = NewObject<UTestModuleOutputBehavior>(Rig);
			ConfigureBehavior(RawA, TEXT("StatsA"), 14910, 10, PropellerStableId, TEXT("CumulativeAngleRad"));
			RawA->bEmitEventOnce = true;
			RawA->bRequestActionsOnce = true;
			TemplateA.Reset(RawA);

			UTestModuleOutputBehavior* RawB = NewObject<UTestModuleOutputBehavior>(Rig);
			ConfigureBehavior(RawB, TEXT("StatsB"), 14911, 20, PropellerStableId, TEXT("CumulativeAngleRad"));
			RawB->bSubscribeTwice = true;
			TemplateB.Reset(RawB);

			UTestModuleOutputBehavior* RawC = NewObject<UTestModuleOutputBehavior>(Rig);
			ConfigureBehavior(RawC, TEXT("StatsC"), 14912, 30, PropellerStableId, TEXT("ShaftOmegaRadPerSec"));
			TemplateC.Reset(RawC);

			UTestModuleOutputBehavior* RawD = NewObject<UTestModuleOutputBehavior>(Rig);
			ConfigureBehavior(RawD, TEXT("StatsD"), 14913, 40, 99999, TEXT("CumulativeAngleRad"));
			TemplateD.Reset(RawD);

			UTestModuleOutputBehavior* RawE = NewObject<UTestModuleOutputBehavior>(Rig);
			ConfigureBehavior(RawE, TEXT("StatsE"), 14914, 50, PropellerStableId, TEXT("NotARealOutput"));
			TemplateE.Reset(RawE);

			UTestReentrantBehavior* RawDeferred = NewObject<UTestReentrantBehavior>(Rig);
			RawDeferred->BehaviorId = FName(TEXT("StatsDeferred"));
			RawDeferred->TargetModuleType = ScopeType;
			RawDeferred->TargetModuleStableId = DeferredScopeStableId;
			RawDeferred->bRequiresPhysicsModule = false;
			RawDeferred->Order = 60;
			RawDeferred->Mode = 0;
			RawDeferred->ConfigTag = TEXT("t149");
			RawDeferred->ObservationKey = NAME_None;
			RawDeferred->GraphModuleStableId = DeferredGraphModuleStableId;
			TemplateDeferred.Reset(RawDeferred);
		}

		void RunResetAndNetworkChecks(UCirrovaVehicleComponent* Component)
		{
			Component->ResetRuntimeStats();
			const FCirrovaVehicleRuntimeStats ResetStats = Component->GetRuntimeStats();
			bool bResetOk = true;
			auto ResetCheck = [this, &bResetOk](const bool bCondition, const FString& FailureReason)
			{
				if (!bCondition) { bResetOk = false; }
				AddCheck(bCondition, FailureReason);
			};

			ResetCheck(ResetStats.ProcessPlanEvents.SampleCount == 0, TEXT("T149 reset ProcessPlanEvents samples not zero"));
			ResetCheck(ResetStats.ProcessOutputEvents.SampleCount == 0, TEXT("T149 reset ProcessOutputEvents samples not zero"));
			ResetCheck(ResetStats.DispatchGameplayBehaviors.SampleCount == 0, TEXT("T149 reset DispatchGameplayBehaviors samples not zero"));
			ResetCheck(ResetStats.DispatchSubscriptions.SampleCount == 0, TEXT("T149 reset DispatchSubscriptions samples not zero"));
			ResetCheck(ResetStats.DispatchEvaluate.SampleCount == 0, TEXT("T149 reset DispatchEvaluate samples not zero"));
			ResetCheck(ResetStats.DispatchTimers.SampleCount == 0, TEXT("T149 reset DispatchTimers samples not zero"));
			ResetCheck(ResetStats.DispatchEvents.SampleCount == 0, TEXT("T149 reset DispatchEvents samples not zero"));
			ResetCheck(ResetStats.DispatchControl.SampleCount == 0, TEXT("T149 reset DispatchControl samples not zero"));
			ResetCheck(ResetStats.DispatchActions.SampleCount == 0, TEXT("T149 reset DispatchActions samples not zero"));
			ResetCheck(ResetStats.UpdateVisualAnimations.SampleCount == 0, TEXT("T149 reset UpdateVisualAnimations samples not zero"));
			ResetCheck(ResetStats.UpdatePresentationBindings.SampleCount == 0, TEXT("T149 reset UpdatePresentationBindings samples not zero"));
			ResetCheck(ResetStats.UpdatePerformanceMeasure.SampleCount == 0, TEXT("T149 reset UpdatePerformanceMeasure samples not zero"));
			ResetCheck(ResetStats.DispatchRunCount == 0, TEXT("T149 reset DispatchRunCount not zero"));
			ResetCheck(ResetStats.SortedActiveBuildCount == 0, TEXT("T149 reset SortedActiveBuildCount not zero"));
			ResetCheck(ResetStats.SubscriptionIndexRebuildCount == 0, TEXT("T149 reset SubscriptionIndexRebuildCount not zero"));
			ResetCheck(ResetStats.CurrentPendingGameplayEvents == 0 && ResetStats.PeakPendingGameplayEvents == 0,
				TEXT("T149 reset gameplay event queue stats not zero"));
			ResetCheck(ResetStats.CurrentPendingGameplayActions == 0 && ResetStats.PeakPendingGameplayActions == 0,
				TEXT("T149 reset gameplay action queue stats not zero"));
			ResetCheck(ResetStats.CurrentPendingDeferredRequests == 0 && ResetStats.PeakPendingDeferredRequests == 0,
				TEXT("T149 reset deferred request queue stats not zero"));
			ResetCheck(ResetStats.LastModuleCommandCount == 0 && ResetStats.PeakModuleCommandCount == 0
				&& ResetStats.ModuleCommandSamples == 0,
				TEXT("T149 reset module command stats not zero"));
			ResetCheck(ResetStats.LastGtStepContainerReallocs == 0 && ResetStats.PeakGtStepContainerReallocs == 0
				&& ResetStats.TotalGtContainerReallocs == 0 && ResetStats.GtAllocSamples == 0,
				TEXT("T149 reset GT container realloc stats not zero"));
			ResetCheck(ResetStats.NetworkInputFullBytes == 0 && ResetStats.NetworkInputDeltaBytes == 0
				&& ResetStats.NetworkStateFullBytes == 0 && ResetStats.NetworkStateDeltaBytes == 0,
				TEXT("T149 reset per-vehicle network bytes not zero"));
			ResetCheck(ResetStats.StaleOutputFrameCount == 0 && Component->GetStaleOutputFrameCount() == 0,
				TEXT("T149 reset stale output frame count not zero"));
			AddMetric(TEXT("t149_reset_ok"), bResetOk ? 1.0 : 0.0);

			// T80 负载夹具：实现组件指向测试车辆桥，仅累计保存路径字节，不改序列化格式。
			FCirrovaNetworkInputs BaseInput = T149MakeTestInputs();
			FCirrovaNetworkInputs NextInput = BaseInput;
			NextInput.Control.Throttle = 0.625f;
			NextInput.Control.Steering = -0.125f;
			NextInput.Control.InputTimestamp = 11;
			const int32 InputFull = T149SerializeInputsSize(BaseInput, nullptr, Component);
			const int32 InputDelta = T149SerializeInputsSize(NextInput, &BaseInput, Component);

			FCirrovaNetworkState StateA;
			StateA.ProtocolVersion = FCirrovaNetworkLimits::ProtocolVersion;
			StateA.LayoutHash = 0x12345678u;
			auto AddStateRecord = [&StateA](const TCHAR* Key, const TCHAR* Type, std::initializer_list<float> Values)
			{
				TArray<float> Array(Values);
				CirrovaSetNetworkStateRecord(
					StateA,
					CirrovaMakeNetworkStateRecord(Key, Type, FCirrovaNetworkLimits::StateRecordVersion, Array)
				);
			};
			AddStateRecord(TEXT("Gearbox.Main"), TEXT("Cirrova.Gearbox"), { 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f });
			AddStateRecord(TEXT("PrimeMover.Main"), TEXT("Cirrova.PrimeMover"), { 1.0f, 0.0f, 0.0f, 120.0f, 0.0f });
			AddStateRecord(TEXT("Wheel.0.Runtime"), TEXT("Cirrova.WheelRuntime"), { 12.5f, 0.1f, 0.1f, 1.0f, 0.0f });
			AddStateRecord(TEXT("Engine.Main.Shaft"), TEXT("Cirrova.RotationalPort"), { 95.0f });
			AddStateRecord(TEXT("Wheel.0.Shaft"), TEXT("Cirrova.RotationalPort"), { 22.5f });
			FCirrovaNetworkState StateB = StateA;
			if (StateB.Records.Num() > 0) { StateB.Records[0].Values[0] = 2.0f; }
			const int32 StateFull = T149SerializeStateSize(StateA, nullptr, Component);
			const int32 StateDelta = T149SerializeStateSize(StateB, &StateA, Component);

			AddCheck(InputFull == 99 && InputDelta == 32 && StateFull == 151 && StateDelta == 31,
				FString::Printf(
					TEXT("T149 network fixture bytes differ from T80: input %d/%d state %d/%d"),
					InputFull, InputDelta, StateFull, StateDelta));

			const FCirrovaVehicleRuntimeStats NetStats = Component->GetRuntimeStats();
			AddCheck(NetStats.NetworkInputFullBytes == 99,
				FString::Printf(TEXT("T149 NetworkInputFullBytes=%llu expected 99"),
					static_cast<unsigned long long>(NetStats.NetworkInputFullBytes)));
			AddCheck(NetStats.NetworkInputDeltaBytes == 32,
				FString::Printf(TEXT("T149 NetworkInputDeltaBytes=%llu expected 32"),
					static_cast<unsigned long long>(NetStats.NetworkInputDeltaBytes)));
			AddCheck(NetStats.NetworkStateFullBytes == 151,
				FString::Printf(TEXT("T149 NetworkStateFullBytes=%llu expected 151"),
					static_cast<unsigned long long>(NetStats.NetworkStateFullBytes)));
			AddCheck(NetStats.NetworkStateDeltaBytes == 31,
				FString::Printf(TEXT("T149 NetworkStateDeltaBytes=%llu expected 31"),
					static_cast<unsigned long long>(NetStats.NetworkStateDeltaBytes)));

			AddMetric(TEXT("t149_net_fixture_input_full"), InputFull);
			AddMetric(TEXT("t149_net_fixture_input_delta"), InputDelta);
			AddMetric(TEXT("t149_net_fixture_state_full"), StateFull);
			AddMetric(TEXT("t149_net_fixture_state_delta"), StateDelta);
			AddMetric(TEXT("t149_net_input_full_bytes"), static_cast<double>(NetStats.NetworkInputFullBytes));
			AddMetric(TEXT("t149_net_input_delta_bytes"), static_cast<double>(NetStats.NetworkInputDeltaBytes));
			AddMetric(TEXT("t149_net_state_full_bytes"), static_cast<double>(NetStats.NetworkStateFullBytes));
			AddMetric(TEXT("t149_net_state_delta_bytes"), static_cast<double>(NetStats.NetworkStateDeltaBytes));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
			if (!Component)
			{
				if (Phase == EPhase::Done) { return; }
				Fail(TEXT("T149 lost vehicle component"));
				return;
			}

			if (Phase == EPhase::Warmup)
			{
				if (Elapsed < 0.25f) { return; }
				if (Component->GetAppliedModuleRevision() <= 0
					|| Component->GetConfirmedModuleRevision() <= 0
					|| Harness.GetRegisteredVehicleCount() < 1)
				{
					if (Elapsed > 4.0f) { Fail(TEXT("T149 initial module revision not ready")); }
					return;
				}
				FCirrovaObservationSample BaseSample;
				if (!Component->TryGetObservationSample(FName(TEXT("Engine.Main.Shaft.Omega")), BaseSample)
					|| !BaseSample.bValid)
				{
					if (Elapsed > 4.0f) { Fail(TEXT("T149 baseline physics output not valid")); }
					return;
				}
				Component->ResetRuntimeStats();
				Phase = EPhase::NoBehaviorWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::NoBehaviorWait)
			{
				const double Wait = Now - PhaseStart;
				if (Wait < 0.3)
				{
					if (Wait > 3.0) { Fail(TEXT("T149 no-behavior wait timed out")); }
					return;
				}
				const FCirrovaVehicleRuntimeStats Stats = Component->GetRuntimeStats();
				AddCheck(Stats.DispatchGameplayBehaviors.SampleCount == 0,
					TEXT("T149 no-behavior DispatchGameplayBehaviors timing was recorded"));
				AddCheck(Stats.DispatchRunCount == 0, TEXT("T149 no-behavior dispatch ran"));
				AddCheck(Stats.SortedActiveBuildCount == 0, TEXT("T149 no-behavior sorted active index built"));
				AddCheck(Stats.SubscriptionIndexRebuildCount == 0,
					TEXT("T149 no-behavior subscription index rebuilt"));
				AddCheck(Stats.GtAllocSamples == 0, TEXT("T149 no-behavior GT container alloc stats sampled"));
				AddCheck(Stats.PeakPendingGameplayEvents == 0
					&& Stats.PeakPendingGameplayActions == 0
					&& Stats.PeakPendingDeferredRequests == 0,
					TEXT("T149 no-behavior gameplay queue peak non-zero"));
				AddCheck(Stats.CurrentPendingGameplayEvents == 0
					&& Stats.CurrentPendingGameplayActions == 0
					&& Stats.CurrentPendingDeferredRequests == 0,
					TEXT("T149 no-behavior gameplay queue current non-zero"));

				CheckTimingStat(TEXT("ProcessPlanEvents"), Stats.ProcessPlanEvents, true, false);
				CheckTimingStat(TEXT("ProcessOutputEvents"), Stats.ProcessOutputEvents, true, false);
				CheckTimingStat(TEXT("DispatchGameplayBehaviors"), Stats.DispatchGameplayBehaviors, false, false);
				CheckTimingStat(TEXT("DispatchSubscriptions"), Stats.DispatchSubscriptions, false, false);
				CheckTimingStat(TEXT("DispatchEvaluate"), Stats.DispatchEvaluate, false, false);
				CheckTimingStat(TEXT("DispatchTimers"), Stats.DispatchTimers, false, false);
				CheckTimingStat(TEXT("DispatchEvents"), Stats.DispatchEvents, false, false);
				CheckTimingStat(TEXT("DispatchControl"), Stats.DispatchControl, false, false);
				CheckTimingStat(TEXT("DispatchActions"), Stats.DispatchActions, false, false);
				CheckTimingStat(TEXT("UpdatePerformanceMeasure"), Stats.UpdatePerformanceMeasure, true, false);
				CheckTimingStat(TEXT("UpdateVisualAnimations"), Stats.UpdateVisualAnimations, true, false);
				CheckTimingStat(TEXT("UpdatePresentationBindings"), Stats.UpdatePresentationBindings, true, false);

				AddMetric(TEXT("t149_nobehavior_dispatch_samples"), Stats.DispatchGameplayBehaviors.SampleCount);
				AddTimingMetrics(TEXT("t149_nobehavior_process_plan"), Stats.ProcessPlanEvents);
				AddTimingMetrics(TEXT("t149_nobehavior_process_output"), Stats.ProcessOutputEvents);
				AddTimingMetrics(TEXT("t149_nobehavior_perf_measure"), Stats.UpdatePerformanceMeasure);
				AddTimingMetrics(TEXT("t149_nobehavior_visual_anims"), Stats.UpdateVisualAnimations);
				AddTimingMetrics(TEXT("t149_nobehavior_presentation"), Stats.UpdatePresentationBindings);

				AddCheck(Stats.AppliedModuleRevision == Component->GetAppliedModuleRevision(),
					TEXT("T149 no-behavior stats applied revision mismatch"));
				AddCheck(Stats.ConfirmedModuleRevision == Component->GetConfirmedModuleRevision(),
					TEXT("T149 no-behavior stats confirmed revision mismatch"));
				AddCheck(Stats.StaleOutputFrameCount == Component->GetStaleOutputFrameCount(),
					TEXT("T149 no-behavior stats stale frame count mismatch"));
				AddCheck(Stats.RetainedRevisionLayouts >= 1,
					TEXT("T149 no-behavior retained revision layouts missing"));

				const FCirrovaModuleGraphDocument Doc =
					MakePropellerDocument(149, PropellerStableId);
				FString ValidateError;
				const bool bDocValid = Doc.Validate(ValidateError);
				AddCheck(bDocValid, TEXT("T149 propeller document invalid: ") + ValidateError);
				ExpectedRevision = Component->GetAppliedModuleRevision() + 1;
				FString Error;
				if (!Component->TrySetModuleGraph(Doc, Error))
				{
					Fail(TEXT("T149 propeller graph rejected: ") + Error);
					return;
				}
				Rig->SetInputs(1.0f, 0.0f, 0.0f, 1);
				Phase = EPhase::PropellerAcceptWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::PropellerAcceptWait)
			{
				if (Component->GetAppliedModuleRevision() < ExpectedRevision)
				{
					if (Now - PhaseStart > 4.0) { Fail(TEXT("T149 propeller revision not applied")); }
					return;
				}
				FCirrovaModuleOutputValue Angle;
				FCirrovaModuleOutputValue Omega;
				const bool bAngleOk = Component->TryGetModuleOutputValue(
					PropellerStableId, FName(TEXT("CumulativeAngleRad")), Angle);
				const bool bOmegaOk = Component->TryGetModuleOutputValue(
					PropellerStableId, FName(TEXT("ShaftOmegaRadPerSec")), Omega);
				if (bAngleOk && Angle.bValid && FMath::IsFinite(Angle.Value))
				{
					bSawValidPropAngle = true;
					if (!bHavePrevPropAngle)
					{
						bHavePrevPropAngle = true;
						PrevPropAngle = Angle.Value;
					}
					else if (FMath::Abs(Angle.Value - PrevPropAngle) > 1.0e-4f)
					{
						PrevPropAngle = Angle.Value;
						++PropAngleChanges;
					}
				}
				if (bOmegaOk && Omega.bValid && FMath::IsFinite(Omega.Value))
				{
					bSawValidPropOmega = true;
				}
				if (!(bSawValidPropAngle && bSawValidPropOmega))
				{
					if (Now - PhaseStart > 4.0) { Fail(TEXT("T149 propeller outputs not valid")); }
					return;
				}
				AddCheck(bSawValidPropAngle && bSawValidPropOmega,
					TEXT("T149 propeller outputs did not become valid"));
				AddMetric(TEXT("t149_propeller_angle_changes"), PropAngleChanges);

				Component->SetGameplayBehaviorTemplates(GetBaseTemplates());
				Phase = EPhase::BehaviorsActiveWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::BehaviorsActiveWait)
			{
				UTestModuleOutputBehavior* A = Cast<UTestModuleOutputBehavior>(
					Component->FindGameplayBehaviorInstance(ScopeType, 14910, FName(TEXT("StatsA"))));
				UTestModuleOutputBehavior* B = Cast<UTestModuleOutputBehavior>(
					Component->FindGameplayBehaviorInstance(ScopeType, 14911, FName(TEXT("StatsB"))));
				UTestModuleOutputBehavior* C = Cast<UTestModuleOutputBehavior>(
					Component->FindGameplayBehaviorInstance(ScopeType, 14912, FName(TEXT("StatsC"))));
				UTestModuleOutputBehavior* D = Cast<UTestModuleOutputBehavior>(
					Component->FindGameplayBehaviorInstance(ScopeType, 14913, FName(TEXT("StatsD"))));
				UTestModuleOutputBehavior* E = Cast<UTestModuleOutputBehavior>(
					Component->FindGameplayBehaviorInstance(ScopeType, 14914, FName(TEXT("StatsE"))));
				if (!A || !B || !C || !D || !E
					|| A->ActivateCount < 1 || A->EvaluateCount < 1
					|| B->EvaluateCount < 1 || C->EvaluateCount < 1
					|| D->EvaluateCount < 1 || E->EvaluateCount < 1
					|| Component->GetGameplayBehaviorInstanceCount() != 5
					|| Component->GetGameplaySubscriptionCount() != 6)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T149 behaviors not activated")); }
					return;
				}
				InstanceA.Reset(A);
				InstanceB.Reset(B);
				InstanceC.Reset(C);
				InstanceD.Reset(D);
				InstanceE.Reset(E);

				AddCheck(A != TemplateA.Get() && B != TemplateB.Get() && C != TemplateC.Get()
					&& D != TemplateD.Get() && E != TemplateE.Get(),
					TEXT("T149 behavior template used directly as instance"));
				AddCheck(TemplateA->EvaluateCount == 0 && TemplateB->EvaluateCount == 0
					&& TemplateC->EvaluateCount == 0 && TemplateD->EvaluateCount == 0
					&& TemplateE->EvaluateCount == 0,
					TEXT("T149 behavior templates were evaluated"));
				AddCheck(Component->GetGameplayBehaviorInstanceCount() == 5,
					TEXT("T149 behavior instance count mismatch"));
				AddCheck(Component->GetGameplaySubscriptionCount() == 6,
					TEXT("T149 behavior subscription count mismatch (A1+B2+C1+D1+E1)"));
				AddCheck(A->bDiscreteFirst && !A->bDiscreteDuplicate
					&& A->bProjectFirst && !A->bProjectDuplicate
					&& A->bDamageFirst && !A->bDamageDuplicate
					&& A->bImpulseFirst && !A->bImpulseDuplicate,
					TEXT("T149 action request/dedupe results mismatch"));
				AddCheck(DiscreteCalls == 1 && ProjectCalls == 1 && DamageCalls == 1 && ImpulseCalls == 1,
					FString::Printf(TEXT("T149 action handler calls mismatch: %d/%d/%d/%d"),
						DiscreteCalls, ProjectCalls, DamageCalls, ImpulseCalls));
				AddCheck(A->EventEmitCount == 1 && Component->GetGameplayEventCount(EventKey) >= 1,
					TEXT("T149 event emit/count mismatch"));

				const FCirrovaVehicleRuntimeStats QueueStats = Component->GetRuntimeStats();
				AddCheck(QueueStats.PeakPendingGameplayEvents >= 1,
					TEXT("T149 gameplay event queue peak not recorded"));
				AddCheck(QueueStats.CurrentPendingGameplayEvents == 0,
					TEXT("T149 gameplay event queue not drained in same dispatch"));
				AddCheck(QueueStats.PeakPendingGameplayActions >= 4,
					TEXT("T149 gameplay action queue peak did not reach 4"));
				AddCheck(QueueStats.CurrentPendingGameplayActions == 0,
					TEXT("T149 gameplay action queue not drained in same dispatch"));

				SampleStartAValid = A->ValidReadCount;
				SampleStartBValid = B->ValidReadCount;
				SampleStartCValid = C->ValidReadCount;
				bHavePrevSampleA = false;
				SampleAChanges = 0;
				Phase = EPhase::BehaviorsSampleWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::BehaviorsSampleWait)
			{
				UTestModuleOutputBehavior* A = InstanceA.Get();
				if (A && A->ValidReadCount > 0)
				{
					if (!bHavePrevSampleA)
					{
						bHavePrevSampleA = true;
						PrevSampleA = A->LastValue;
					}
					else if (FMath::Abs(A->LastValue - PrevSampleA) > 1.0e-4f)
					{
						PrevSampleA = A->LastValue;
						++SampleAChanges;
					}
				}
				if (Now - PhaseStart < 0.4)
				{
					if (Now - PhaseStart > 3.0) { Fail(TEXT("T149 behavior sampling timed out")); }
					return;
				}

				UTestModuleOutputBehavior* B = InstanceB.Get();
				UTestModuleOutputBehavior* C = InstanceC.Get();
				UTestModuleOutputBehavior* D = InstanceD.Get();
				UTestModuleOutputBehavior* E = InstanceE.Get();
				if (!A || !B || !C || !D || !E)
				{
					Fail(TEXT("T149 behavior instance lost during sampling"));
					return;
				}
				AddCheck(A->ValidReadCount > 0 && A->ValidReadCount > SampleStartAValid,
					TEXT("T149 behavior A valid module output reads missing/not advancing"));
				AddCheck(B->ValidReadCount > 0 && B->ValidReadCount > SampleStartBValid,
					TEXT("T149 behavior B valid module output reads missing/not advancing"));
				AddCheck(C->ValidReadCount > 0 && C->ValidReadCount >= SampleStartCValid,
					TEXT("T149 behavior C valid module output reads missing"));
				AddCheck(FMath::IsFinite(A->LastValue) && FMath::IsFinite(B->LastValue)
					&& FMath::IsFinite(C->LastValue),
					TEXT("T149 behavior A/B/C last module output value not finite"));
				AddCheck(PropAngleChanges == 0,
					TEXT("T149 unrotated propeller cumulative angle drifted"));
				AddCheck(D->ValidReadCount == 0 && D->EvaluateCount <= 1,
					TEXT("T149 behavior D with unknown StableId produced valid reads or repeated evaluations"));
				AddCheck(E->ValidReadCount == 0 && E->EvaluateCount <= 1,
					TEXT("T149 behavior E with unknown output key produced valid reads or repeated evaluations"));
				const bool bEvalOrderOk = FMath::Abs(A->EvaluateCount - B->EvaluateCount) <= 1;
				AddCheck(bEvalOrderOk,
					FString::Printf(TEXT("T149 A/B evaluation counts diverge: A=%d B=%d"),
						A->EvaluateCount, B->EvaluateCount));

				AddMetric(TEXT("t149_instances"), Component->GetGameplayBehaviorInstanceCount());
				AddMetric(TEXT("t149_subscriptions"), Component->GetGameplaySubscriptionCount());
				AddMetric(TEXT("t149_a_evals"), A->EvaluateCount);
				AddMetric(TEXT("t149_b_evals"), B->EvaluateCount);
				AddMetric(TEXT("t149_c_evals"), C->EvaluateCount);
				AddMetric(TEXT("t149_eval_order_ok"), bEvalOrderOk ? 1.0 : 0.0);
				AddMetric(TEXT("t149_a_valid_reads"), A->ValidReadCount);
				AddMetric(TEXT("t149_b_valid_reads"), B->ValidReadCount);
				AddMetric(TEXT("t149_c_valid_reads"), C->ValidReadCount);
				AddMetric(TEXT("t149_a_sample_changes"), SampleAChanges);
				AddMetric(TEXT("t149_d_invalid_evals"), D->EvaluateCount);
				AddMetric(TEXT("t149_e_invalid_evals"), E->EvaluateCount);

				const FCirrovaVehicleRuntimeStats Stats = Component->GetRuntimeStats();
				AddCheck(Stats.GtAllocSamples > 0, TEXT("T149 GT container alloc samples missing"));
				AddCheck(Stats.PeakGtStepContainerReallocs >= 0,
					TEXT("T149 GT peak container reallocs invalid"));
				AddCheck(Stats.LastGtStepContainerReallocs == 0,
					FString::Printf(TEXT("T149 stable GT step still reallocating containers: %d"),
						Stats.LastGtStepContainerReallocs));
				AddMetric(TEXT("t149_gt_last_reallocs"), Stats.LastGtStepContainerReallocs);
				AddMetric(TEXT("t149_gt_peak_reallocs"), Stats.PeakGtStepContainerReallocs);
				AddMetric(TEXT("t149_gt_total_reallocs"), static_cast<double>(Stats.TotalGtContainerReallocs));
				AddMetric(TEXT("t149_gt_alloc_samples"), Stats.GtAllocSamples);

				AddCheck(Stats.DispatchGameplayBehaviors.SampleCount > 0,
					TEXT("T149 DispatchGameplayBehaviors timing missing"));
				CheckTimingStat(TEXT("DispatchGameplayBehaviors"), Stats.DispatchGameplayBehaviors, true, true);
				CheckTimingStat(TEXT("DispatchSubscriptions"), Stats.DispatchSubscriptions, true, true);
				CheckTimingStat(TEXT("DispatchEvaluate"), Stats.DispatchEvaluate, true, true);
				CheckTimingStat(TEXT("DispatchTimers"), Stats.DispatchTimers, true, true);
				CheckTimingStat(TEXT("DispatchEvents"), Stats.DispatchEvents, true, true);
				CheckTimingStat(TEXT("DispatchControl"), Stats.DispatchControl, true, true);
				CheckTimingStat(TEXT("DispatchActions"), Stats.DispatchActions, true, true);
				CheckTimingStat(TEXT("ProcessPlanEvents"), Stats.ProcessPlanEvents, false, false);
				CheckTimingStat(TEXT("ProcessOutputEvents"), Stats.ProcessOutputEvents, false, false);
				CheckTimingStat(TEXT("UpdatePerformanceMeasure"), Stats.UpdatePerformanceMeasure, false, false);
				CheckTimingStat(TEXT("UpdateVisualAnimations"), Stats.UpdateVisualAnimations, false, false);
				CheckTimingStat(TEXT("UpdatePresentationBindings"), Stats.UpdatePresentationBindings, false, false);
				AddTimingMetrics(TEXT("t149_dispatch_total"), Stats.DispatchGameplayBehaviors);
				AddTimingMetrics(TEXT("t149_dispatch_subscriptions"), Stats.DispatchSubscriptions);
				AddTimingMetrics(TEXT("t149_dispatch_evaluate"), Stats.DispatchEvaluate);
				AddTimingMetrics(TEXT("t149_dispatch_timers"), Stats.DispatchTimers);
				AddTimingMetrics(TEXT("t149_dispatch_events"), Stats.DispatchEvents);
				AddTimingMetrics(TEXT("t149_dispatch_control"), Stats.DispatchControl);
				AddTimingMetrics(TEXT("t149_dispatch_actions"), Stats.DispatchActions);

				AddCheck(Stats.PeakPendingGameplayEvents >= 1,
					TEXT("T149 gameplay event peak missing"));
				AddCheck(Stats.CurrentPendingGameplayEvents == 0,
					TEXT("T149 gameplay event queue current non-zero"));
				AddCheck(Stats.PeakPendingGameplayActions >= 4,
					TEXT("T149 gameplay action peak below 4"));
				AddCheck(Stats.CurrentPendingGameplayActions == 0,
					TEXT("T149 gameplay action queue current non-zero"));
				AddCheck(Stats.ModuleCommandSamples > 0,
					TEXT("T149 PT module command samples missing"));
				AddCheck(Stats.PeakModuleCommandCount > 0,
					TEXT("T149 PT module command peak is zero while propeller rotates"));
				const int32 EventCountNow = Component->GetGameplayEventCount(EventKey);
				AddCheck(EventCountNow >= 1, TEXT("T149 emitted event count missing"));
				AddMetric(TEXT("t149_event_peak"), Stats.PeakPendingGameplayEvents);
				AddMetric(TEXT("t149_event_current"), Stats.CurrentPendingGameplayEvents);
				AddMetric(TEXT("t149_action_peak"), Stats.PeakPendingGameplayActions);
				AddMetric(TEXT("t149_action_current"), Stats.CurrentPendingGameplayActions);
				AddMetric(TEXT("t149_module_command_last"), Stats.LastModuleCommandCount);
				AddMetric(TEXT("t149_module_command_peak"), Stats.PeakModuleCommandCount);
				AddMetric(TEXT("t149_module_command_samples"), Stats.ModuleCommandSamples);
				AddMetric(TEXT("t149_event_count"), EventCountNow);

				AddCheck(Stats.AppliedModuleRevision == Component->GetAppliedModuleRevision(),
					TEXT("T149 running stats applied revision mismatch"));
				AddCheck(Stats.ConfirmedModuleRevision == Component->GetConfirmedModuleRevision(),
					TEXT("T149 running stats confirmed revision mismatch"));
				AddCheck(Stats.StaleOutputFrameCount == Component->GetStaleOutputFrameCount(),
					TEXT("T149 running stats stale frame count mismatch"));
				AddCheck(Stats.RetainedRevisionLayouts >= 1,
					TEXT("T149 running stats retained revision layouts missing"));
				AddMetric(TEXT("t149_retained_layouts"), Stats.RetainedRevisionLayouts);
				AddMetric(TEXT("t149_stale_frames"), Stats.StaleOutputFrameCount);

				ResendAValidBefore = A->ValidReadCount;
				ResendBValidBefore = B->ValidReadCount;
				ResendCValidBefore = C->ValidReadCount;
				ResendEventCountBefore = EventCountNow;
				ResendSubscriptionsBefore = Component->GetGameplaySubscriptionCount();
				ResendInstancesBefore = Component->GetGameplayBehaviorInstanceCount();
				// 同一组模板/同一顺序重送，验证 reconcile 复用实例且不重复订阅。
				Component->SetGameplayBehaviorTemplates(GetBaseTemplates());
				Phase = EPhase::ResendWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::ResendWait)
			{
				if (Now - PhaseStart < 0.25)
				{
					if (Now - PhaseStart > 2.5) { Fail(TEXT("T149 resend reconcile wait timed out")); }
					return;
				}
				UTestModuleOutputBehavior* A = Cast<UTestModuleOutputBehavior>(
					Component->FindGameplayBehaviorInstance(ScopeType, 14910, FName(TEXT("StatsA"))));
				UTestModuleOutputBehavior* B = Cast<UTestModuleOutputBehavior>(
					Component->FindGameplayBehaviorInstance(ScopeType, 14911, FName(TEXT("StatsB"))));
				UTestModuleOutputBehavior* C = Cast<UTestModuleOutputBehavior>(
					Component->FindGameplayBehaviorInstance(ScopeType, 14912, FName(TEXT("StatsC"))));
				UTestModuleOutputBehavior* D = Cast<UTestModuleOutputBehavior>(
					Component->FindGameplayBehaviorInstance(ScopeType, 14913, FName(TEXT("StatsD"))));
				UTestModuleOutputBehavior* E = Cast<UTestModuleOutputBehavior>(
					Component->FindGameplayBehaviorInstance(ScopeType, 14914, FName(TEXT("StatsE"))));
				if (!A || !B || !C || !D || !E)
				{
					if (Now - PhaseStart > 2.5) { Fail(TEXT("T149 resend lost behavior instances")); }
					return;
				}
				AddCheck(A == InstanceA.Get() && B == InstanceB.Get() && C == InstanceC.Get()
					&& D == InstanceD.Get() && E == InstanceE.Get(),
					TEXT("T149 resend recreated behavior instances"));
				AddCheck(Component->GetGameplayBehaviorInstanceCount() == ResendInstancesBefore,
					TEXT("T149 resend changed behavior instance count"));
				AddCheck(Component->GetGameplaySubscriptionCount() == ResendSubscriptionsBefore,
					TEXT("T149 resend duplicated behavior subscriptions"));
				AddCheck(A->ValidReadCount > ResendAValidBefore
					&& B->ValidReadCount > ResendBValidBefore,
					TEXT("T149 angle behaviors did not continue valid module output reads after resend"));
				AddCheck(C->ValidReadCount > 0 && C->ValidReadCount >= ResendCValidBefore,
					TEXT("T149 omega behavior lost valid module output reads after resend"));
				AddCheck(Component->GetGameplayEventCount(EventKey) == ResendEventCountBefore,
					TEXT("T149 resend emitted duplicate event"));
				AddCheck(D->ValidReadCount == 0 && D->EvaluateCount <= 1
					&& E->ValidReadCount == 0 && E->EvaluateCount <= 1,
					TEXT("T149 invalid-output behaviors evaluated after resend"));
				AddCheck(FMath::Abs(A->EvaluateCount - B->EvaluateCount) <= 1,
					TEXT("T149 A/B evaluation skew after resend"));
				AddMetric(TEXT("t149_resend_instances"), Component->GetGameplayBehaviorInstanceCount());
				AddMetric(TEXT("t149_resend_subscriptions"), Component->GetGameplaySubscriptionCount());

				DeferredRevisionBefore = Component->GetConfirmedModuleRevision();
				DeferredInstance.Reset();
				Component->SetGameplayBehaviorTemplates(GetExtendedTemplates());
				Phase = EPhase::DeferredWait;
				PhaseStart = Now;
				return;
			}

			if (Phase == EPhase::DeferredWait)
			{
				UTestReentrantBehavior* Deferred = Cast<UTestReentrantBehavior>(
					Component->FindGameplayBehaviorInstance(
						ScopeType, DeferredScopeStableId, FName(TEXT("StatsDeferred"))));
				if (!Deferred || Deferred->RequestCount < 1)
				{
					if (Now - PhaseStart > 4.0) { Fail(TEXT("T149 deferred behavior did not request graph change")); }
					return;
				}
				if (!DeferredInstance.IsValid()) { DeferredInstance.Reset(Deferred); }
				const FCirrovaVehicleRuntimeStats Stats = Component->GetRuntimeStats();
				if (Component->GetConfirmedModuleRevision() <= DeferredRevisionBefore
					|| Stats.CurrentPendingDeferredRequests != 0)
				{
					if (Now - PhaseStart > 4.0) { Fail(TEXT("T149 deferred graph change not confirmed")); }
					return;
				}
				AddCheck(!Deferred->bReentered,
					TEXT("T149 deferred graph change re-entered behavior callback"));
				AddCheck(Deferred->RequestCount == 1 && Deferred->bRequestResult,
					TEXT("T149 deferred graph request count/result mismatch"));
				AddCheck(Deferred != TemplateDeferred.Get(),
					TEXT("T149 deferred behavior template used as instance"));
				AddCheck(Stats.PeakPendingDeferredRequests >= 1,
					TEXT("T149 deferred request peak not recorded"));
				AddCheck(Stats.CurrentPendingDeferredRequests == 0,
					TEXT("T149 deferred request queue not drained"));
				AddMetric(TEXT("t149_deferred_peak"), Stats.PeakPendingDeferredRequests);
				AddMetric(TEXT("t149_deferred_current"), Stats.CurrentPendingDeferredRequests);

				Phase = EPhase::FinalHoldWait;
				return;
			}

			if (Phase == EPhase::FinalHoldWait)
			{
				// 保持载具/行为运行到场景目标时长窗口后再做统一重置与网络字节验证。
				if (Elapsed < 4.0f) { return; }
				RunResetAndNetworkChecks(Component);
				Phase = EPhase::Done;
				Complete(TEXT("T149 GT hot-path stats, indexed subscriptions, queue peaks, reset and per-vehicle network bytes passed"));
				return;
			}
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateRuntimeStatsScenario(const FString& Name)
{
	if (Name == TEXT("T149")) { return MakeUnique<FT149StatsHotPathScenario>(); }
	return nullptr;
}
