#include "CirrovaTestScenarios.h"

#include "CirrovaControlGraph.h"

namespace
{
	constexpr float T35MassKg = 1000.0f;
	constexpr float T35ThrustN = 6000.0f;
	constexpr float T35LowThrottle = 0.25f;
	constexpr float T35HighThrottle = 1.0f;
	constexpr float T35PidClamp = 0.75f;
	constexpr float T35EngineRpmThreshold = 100.0f;
	constexpr float T35DelayFixedPoint = 0.8f;
	constexpr double T35WindowSeconds = 0.45;
	constexpr double T35CoastDeltaV = 0.3;
	constexpr double T35MinDeltaV = 0.8;
	constexpr double T35LateralAccelMax = 0.5;
	constexpr double T35DelayConvergenceTolerance = 0.04;

	constexpr int64 T35MainOutputId = 16;
	constexpr int64 T35DelayOutputId = 107;
	const FName T35Channel(TEXT("T35Drive"));

	FCirrovaControlGraphNode& AddNode(
		FCirrovaControlGraphDocument& Doc,
		const int64 StableId,
		const FName Type,
		const FName Operation
	)
	{
		FCirrovaControlGraphNode& Node = Doc.Nodes.AddDefaulted_GetRef();
		Node.StableId = StableId;
		Node.Type = Type;
		Node.Operation = Operation;
		return Node;
	}

	FCirrovaControlGraphNode& AddConstant(
		FCirrovaControlGraphDocument& Doc,
		const int64 StableId,
		const float Value
	)
	{
		FCirrovaControlGraphNode& Node = AddNode(
			Doc,
			StableId,
			CirrovaControlGraph::TypeConstant,
			FName(TEXT("Value"))
		);
		Node.Parameters.Add(FName(TEXT("Value")), Value);
		return Node;
	}

	FCirrovaControlGraphNode& AddOutput(
		FCirrovaControlGraphDocument& Doc,
		const int64 StableId,
		const FName Channel
	)
	{
		FCirrovaControlGraphNode& Node = AddNode(
			Doc,
			StableId,
			CirrovaControlGraph::TypeOutput,
			FName(TEXT("Channel"))
		);
		Node.Channel = Channel;
		return Node;
	}

	void AddEdge(
		FCirrovaControlGraphDocument& Doc,
		const int64 StableId,
		const int64 SourceNode,
		const int64 TargetNode,
		const FName TargetPort
	)
	{
		FCirrovaControlGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
		Edge.StableId = StableId;
		Edge.SourceNode = SourceNode;
		Edge.SourcePort = CirrovaControlGraph::PortOut;
		Edge.TargetNode = TargetNode;
		Edge.TargetPort = TargetPort;
	}

	/**
	 * 主控制图：Input + 常量 + 加减乘/钳制 + 比较/选择 + PID，根据油门阈值与发动机转速门控节流推力。
	 */
	FCirrovaControlGraphDocument MakeT35MainDocument()
	{
		FCirrovaControlGraphDocument Doc;
		Doc.SchemaVersion = CirrovaControlGraph::SchemaVersion;

		AddNode(Doc, 1, CirrovaControlGraph::TypeInput, FName(TEXT("Throttle")));
		AddConstant(Doc, 2, 0.25f);
		AddConstant(Doc, 3, 0.25f);
		AddNode(Doc, 4, CirrovaControlGraph::TypeMath, FName(TEXT("Add")));
		FCirrovaControlGraphNode& Clamp = AddNode(Doc, 5, CirrovaControlGraph::TypeMath, FName(TEXT("Clamp")));
		Clamp.Parameters.Add(FName(TEXT("Min")), 0.0f);
		Clamp.Parameters.Add(FName(TEXT("Max")), 1.0f);
		AddNode(Doc, 6, CirrovaControlGraph::TypeLogic, FName(TEXT("Compare")));
		AddNode(Doc, 7, CirrovaControlGraph::TypeInput, FName(TEXT("EngineRPM")));
		AddConstant(Doc, 8, 100.0f);
		AddNode(Doc, 9, CirrovaControlGraph::TypeLogic, FName(TEXT("Compare")));
		AddNode(Doc, 10, CirrovaControlGraph::TypeMath, FName(TEXT("Multiply")));
		AddConstant(Doc, 11, 0.0f);
		FCirrovaControlGraphNode& Pid = AddNode(Doc, 12, CirrovaControlGraph::TypeControl, FName(TEXT("PID")));
		Pid.Parameters.Add(FName(TEXT("KP")), 1.0f);
		Pid.Parameters.Add(FName(TEXT("KI")), 0.0f);
		Pid.Parameters.Add(FName(TEXT("KD")), 0.0f);
		Pid.Parameters.Add(FName(TEXT("OutputMin")), 0.0f);
		Pid.Parameters.Add(FName(TEXT("OutputMax")), T35PidClamp);
		Pid.Parameters.Add(FName(TEXT("IntegralMin")), -10.0f);
		Pid.Parameters.Add(FName(TEXT("IntegralMax")), 10.0f);
		AddConstant(Doc, 13, 1.0f);
		AddNode(Doc, 14, CirrovaControlGraph::TypeMath, FName(TEXT("Multiply")));
		AddNode(Doc, 15, CirrovaControlGraph::TypeLogic, FName(TEXT("Select")));
		AddOutput(Doc, 16, T35Channel);

		// N4 = N2 + N3（阈值 0.5）
		AddEdge(Doc, 1001, 2, 4, CirrovaControlGraph::PortA);
		AddEdge(Doc, 1002, 3, 4, CirrovaControlGraph::PortB);
		// N5 = Clamp(N1, 0, 1)
		AddEdge(Doc, 1003, 1, 5, CirrovaControlGraph::PortA);
		// N6 = N5 > N4
		AddEdge(Doc, 1004, 5, 6, CirrovaControlGraph::PortA);
		AddEdge(Doc, 1005, 4, 6, CirrovaControlGraph::PortB);
		// N9 = EngineRPM > 100
		AddEdge(Doc, 1006, 7, 9, CirrovaControlGraph::PortA);
		AddEdge(Doc, 1007, 8, 9, CirrovaControlGraph::PortB);
		// N10 = N6 * N9
		AddEdge(Doc, 1008, 6, 10, CirrovaControlGraph::PortA);
		AddEdge(Doc, 1009, 9, 10, CirrovaControlGraph::PortB);
		// N12 = PID(target=N5, measured=N11)
		AddEdge(Doc, 1010, 5, 12, CirrovaControlGraph::PortA);
		AddEdge(Doc, 1011, 11, 12, CirrovaControlGraph::PortB);
		// N14 = N12 * N13
		AddEdge(Doc, 1012, 12, 14, CirrovaControlGraph::PortA);
		AddEdge(Doc, 1013, 13, 14, CirrovaControlGraph::PortB);
		// N15 = Select(N10, N14, N11)
		AddEdge(Doc, 1014, 10, 15, CirrovaControlGraph::PortA);
		AddEdge(Doc, 1015, 14, 15, CirrovaControlGraph::PortB);
		AddEdge(Doc, 1016, 11, 15, CirrovaControlGraph::PortC);
		// N16 = Output(N15)
		AddEdge(Doc, 1017, 15, 16, CirrovaControlGraph::PortA);
		return Doc;
	}

	/**
	 * 延迟反馈图：x_next = clamp(0.4 + 0.5 * d, 0, 1)，d 为经过 Delay 的上一拍值，收敛到 0.8。
	 */
	FCirrovaControlGraphDocument MakeT35DelayDocument()
	{
		FCirrovaControlGraphDocument Doc;
		Doc.SchemaVersion = CirrovaControlGraph::SchemaVersion;

		FCirrovaControlGraphNode& Delay = AddNode(
			Doc,
			101,
			CirrovaControlGraph::TypeControl,
			FName(TEXT("Delay"))
		);
		Delay.Parameters.Add(FName(TEXT("InitialValue")), 0.4f);
		Delay.Parameters.Add(FName(TEXT("Steps")), 1.0f);
		AddConstant(Doc, 102, 0.4f);
		AddConstant(Doc, 103, 0.5f);
		AddNode(Doc, 104, CirrovaControlGraph::TypeMath, FName(TEXT("Multiply")));
		AddNode(Doc, 105, CirrovaControlGraph::TypeMath, FName(TEXT("Add")));
		FCirrovaControlGraphNode& Clamp = AddNode(Doc, 106, CirrovaControlGraph::TypeMath, FName(TEXT("Clamp")));
		Clamp.Parameters.Add(FName(TEXT("Min")), 0.0f);
		Clamp.Parameters.Add(FName(TEXT("Max")), 1.0f);
		AddOutput(Doc, 107, T35Channel);

		// M4 = D1 * C3
		AddEdge(Doc, 1101, 101, 104, CirrovaControlGraph::PortA);
		AddEdge(Doc, 1102, 103, 104, CirrovaControlGraph::PortB);
		// A5 = C2 + M4
		AddEdge(Doc, 1103, 102, 105, CirrovaControlGraph::PortA);
		AddEdge(Doc, 1104, 104, 105, CirrovaControlGraph::PortB);
		// G6 = Clamp(A5, 0, 1)
		AddEdge(Doc, 1105, 105, 106, CirrovaControlGraph::PortA);
		// D1.A = G6（反馈环经过 Delay）
		AddEdge(Doc, 1106, 106, 101, CirrovaControlGraph::PortA);
		// O7 = G6
		AddEdge(Doc, 1107, 106, 107, CirrovaControlGraph::PortA);
		return Doc;
	}

	/**
	 * 无 Delay 的反馈环：Add 与 Multiply 互相输入。结构合法但编译必须失败。
	 */
	FCirrovaControlGraphDocument MakeT35CycleDocument()
	{
		FCirrovaControlGraphDocument Doc;
		Doc.SchemaVersion = CirrovaControlGraph::SchemaVersion;

		AddNode(Doc, 301, CirrovaControlGraph::TypeMath, FName(TEXT("Add")));
		AddNode(Doc, 302, CirrovaControlGraph::TypeMath, FName(TEXT("Multiply")));
		AddConstant(Doc, 303, 1.0f);
		AddConstant(Doc, 304, 1.0f);
		AddOutput(Doc, 305, T35Channel);

		// X = Add(Y, C1); Y = Multiply(X, C2)
		AddEdge(Doc, 1301, 301, 302, CirrovaControlGraph::PortA);
		AddEdge(Doc, 1302, 302, 301, CirrovaControlGraph::PortA);
		AddEdge(Doc, 1303, 303, 301, CirrovaControlGraph::PortB);
		AddEdge(Doc, 1304, 304, 302, CirrovaControlGraph::PortB);
		AddEdge(Doc, 1305, 301, 305, CirrovaControlGraph::PortA);
		return Doc;
	}

	/** T35: 宿主侧控制图文档、编译、求值、热替换、反馈延迟与 JSON 原子校验。 */
	class FT35ControlGraphScenario final : public FCirrovaTestScenario
	{
	public:
		FT35ControlGraphScenario() : FCirrovaTestScenario(TEXT("T35"), 25.0f) {}

	private:
		enum class EPhase
		{
			Warmup,
			LowThrottleWait,
			LowWindow,
			HighWait,
			HighWindow,
			LowBackWait,
			LowBackWindow,
			DelayTrack,
			CycleReject,
			JsonReject,
			PostRejectWait,
			Finished
		};

		EPhase Phase = EPhase::Warmup;
		double PhaseStart = 0.0;
		double WindowStart = 0.0;
		int32 WindowSamples = 0;
		FVector WindowStartLocal = FVector::ZeroVector;
		FVector WindowStartWorld = FVector::ZeroVector;

		FCirrovaControlGraphDocument MainDoc;
		FCirrovaControlGraphDocument DelayDoc;

		float LowOutput = 0.0f;
		float HighOutput = 0.0f;
		float LowBackOutput = 0.0f;
		float DelayConvergedValue = 0.0f;
		float DelayLastValue = 0.0f;
		float DelayMin = 0.0f;
		float DelayMax = 0.0f;
		int32 DelaySamples = 0;
		bool bDelayAllFinite = true;
		bool bDelayConvergenceChecked = false;
		bool bOldOutputChecked = false;
		bool bTelemetryFinite = true;
		int32 RejectedDocumentCount = 0;
		int32 RejectedJsonCount = 0;
		double HighDeltaLocalX = 0.0;
		double HighDeltaWorldX = 0.0;
		double HighAccelLocalX = 0.0;
		double HighAccelWorldX = 0.0;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			MainDoc = MakeT35MainDocument();
			DelayDoc = MakeT35DelayDocument();

			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = T35MassKg;

			FCirrovaModuleConfig Thruster;
			Thruster.TypeId = TEXT("Thruster");
			Thruster.StableId = 42;
			Thruster.TriggerChannel = T35Channel;
			Thruster.LocalTransform = FTransform::Identity;
			Thruster.Parameters.Add(FName(TEXT("ThrustN")), T35ThrustN);
			Setup.Modules = { Thruster };

			const FTransform Pose(Harness.GetTestOrigin() + FVector(0.0, 0.0, 5000.0));
			ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
			if (!IsValid(Rig) || !Rig->GetChassis() || !Rig->GetVehicleComponent())
			{
				Fail(TEXT("Could not spawn T35 control graph vehicle"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("control_graph"));
			Rig->GetChassis()->SetEnableGravity(false);
			Rig->ZeroMotion();
			Rig->KeepAwake();
		}

		void ResetWindow()
		{
			WindowSamples = 0;
			WindowStart = 0.0;
			WindowStartLocal = FVector::ZeroVector;
			WindowStartWorld = FVector::ZeroVector;
		}

		bool AccumulateWindow(
			const FCirrovaTestVehicleSample& Sample,
			const double Now,
			FVector& OutDeltaLocal,
			FVector& OutDeltaWorld,
			double& OutDuration
		)
		{
			const FVector Local = Sample.Rotation.UnrotateVector(Sample.Velocity) * 0.01;
			const FVector World = Sample.Velocity * 0.01;
			if (++WindowSamples == 1)
			{
				WindowStart = Now;
				WindowStartLocal = Local;
				WindowStartWorld = World;
			}
			OutDuration = Now - WindowStart;
			if (OutDuration < T35WindowSeconds || WindowSamples < 4) { return false; }
			OutDeltaLocal = Local - WindowStartLocal;
			OutDeltaWorld = World - WindowStartWorld;
			return true;
		}

		const FCirrovaTestVehicleSample* GetFreshSample(FCirrovaTestHarness& Harness, const double Now)
		{
			const FCirrovaTestVehicleSample* Sample = Harness.GetLatest(0);
			if (!Sample || Sample->Time != Now || !Sample->IsFinite() || Sample->bGrounded)
			{
				Fail(TEXT("Expected fresh, finite airborne telemetry"));
				return nullptr;
			}
			return Sample;
		}

		void CheckAllTelemetry(FCirrovaTestHarness& Harness)
		{
			const TArray<FCirrovaTestVehicleSample>& History = Harness.GetSamples(0);
			for (const FCirrovaTestVehicleSample& Recorded : History)
			{
				bTelemetryFinite &= Recorded.IsFinite();
			}
			AddMetric(TEXT("telemetry_samples"), History.Num());
			AddCheck(bTelemetryFinite, TEXT("Telemetry contained non-finite values"));
		}

		void TickWarmup(FCirrovaTestHarness& Harness, const double Now)
		{
			if (Elapsed < 0.25f || Harness.GetRegisteredVehicleCount() != 1)
			{
				if (Elapsed > 5.0f) { Fail(TEXT("T35 vehicle was not registered")); }
				return;
			}
			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
			if (!IsValid(Rig) || !Component)
			{
				Fail(TEXT("Lost T35 control graph vehicle"));
				return;
			}
			if (Component->GetAppliedModuleRevision() <= 0)
			{
				if (Now - PhaseStart > 3.0) { Fail(TEXT("T35 startup module revision was not applied")); }
				return;
			}

			FString Error;
			if (!Component->TrySetControlGraph(MainDoc, Error))
			{
				Fail(FString::Printf(TEXT("Main control graph rejected: %s"), *Error));
				return;
			}
			AddCheck(Component->HasControlGraph(), TEXT("Accepted main control graph is not present"));
			Rig->SetInputs(T35LowThrottle, 0.0f, 0.0f, 1);
			Phase = EPhase::LowThrottleWait;
			PhaseStart = Now;
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			const double Now = Harness.GetTime();
			if (const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0))
			{
				bTelemetryFinite &= Latest->IsFinite();
			}

			if (Phase == EPhase::Warmup)
			{
				TickWarmup(Harness, Now);
				return;
			}
			if (Phase == EPhase::Finished) { return; }

			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
			if (!IsValid(Rig) || !Component)
			{
				Fail(TEXT("Lost T35 control graph vehicle"));
				return;
			}

			switch (Phase)
			{
			case EPhase::LowThrottleWait:
			{
				if (Now - PhaseStart < 0.5) { return; }
				float Value = 0.0f;
				const bool bGot = Component->GetControlOutput(T35MainOutputId, Value);
				LowOutput = Value;
				AddMetric(TEXT("low_output"), Value);
				AddCheck(bGot && FMath::IsFinite(Value) && FMath::Abs(Value) <= 0.01f,
					FString::Printf(TEXT("Low throttle output expected ~0, got %d %.4f"), bGot ? 1 : 0, Value));
				ResetWindow();
				Phase = EPhase::LowWindow;
				PhaseStart = Now;
				return;
			}
			case EPhase::LowWindow:
			{
				const FCirrovaTestVehicleSample* Sample = GetFreshSample(Harness, Now);
				if (!Sample) { return; }
				FVector DeltaLocal = FVector::ZeroVector;
				FVector DeltaWorld = FVector::ZeroVector;
				double Duration = 0.0;
				if (!AccumulateWindow(*Sample, Now, DeltaLocal, DeltaWorld, Duration)) { return; }
				AddMetric(TEXT("low_window_s"), Duration);
				AddMetric(TEXT("low_local_dv_m_s"), DeltaLocal.Size());
				AddMetric(TEXT("low_world_dv_m_s"), DeltaWorld.Size());
				AddCheck(DeltaLocal.Size() < T35CoastDeltaV && DeltaWorld.Size() < T35CoastDeltaV,
					FString::Printf(TEXT("Thruster active at low throttle: local dV %.3f / world dV %.3f m/s"),
						DeltaLocal.Size(), DeltaWorld.Size()));
				Rig->SetInputs(T35HighThrottle, 0.0f, 0.0f, 1);
				Phase = EPhase::HighWait;
				PhaseStart = Now;
				return;
			}
			case EPhase::HighWait:
			{
				float Value = 0.0f;
				const bool bGot = Component->GetControlOutput(T35MainOutputId, Value);
				const float Rpm = Component->GetEngineRPM();
				const bool bReady = bGot && FMath::IsFinite(Value)
					&& FMath::Abs(Value - T35PidClamp) <= 0.02f
					&& Rpm > T35EngineRpmThreshold;
				if (!bReady)
				{
					if (Now - PhaseStart > 4.0)
					{
						Fail(FString::Printf(
							TEXT("High throttle output did not reach %.2f with RPM > %.0f (got %d %.4f, RPM %.1f)"),
							T35PidClamp, T35EngineRpmThreshold, bGot ? 1 : 0, Value, Rpm));
					}
					return;
				}
				HighOutput = Value;
				AddMetric(TEXT("high_output"), Value);
				AddMetric(TEXT("high_engine_rpm"), Rpm);
				AddCheck(FMath::Abs(Value - T35PidClamp) <= 0.02f,
					FString::Printf(TEXT("PID output expected %.2f (clamped), got %.4f"), T35PidClamp, Value));
				AddCheck(Value < 0.99f,
					FString::Printf(TEXT("PID output clamp not applied: %.4f"), Value));
				AddCheck(Rpm > T35EngineRpmThreshold,
					FString::Printf(TEXT("EngineRPM sensor threshold not reached: %.1f"), Rpm));
				ResetWindow();
				Phase = EPhase::HighWindow;
				PhaseStart = Now;
				return;
			}
			case EPhase::HighWindow:
			{
				const FCirrovaTestVehicleSample* Sample = GetFreshSample(Harness, Now);
				if (!Sample) { return; }
				FVector DeltaLocal = FVector::ZeroVector;
				FVector DeltaWorld = FVector::ZeroVector;
				double Duration = 0.0;
				if (!AccumulateWindow(*Sample, Now, DeltaLocal, DeltaWorld, Duration)) { return; }
				const FVector AccelLocal = DeltaLocal / Duration;
				const FVector AccelWorld = DeltaWorld / Duration;
				HighDeltaLocalX = DeltaLocal.X;
				HighDeltaWorldX = DeltaWorld.X;
				HighAccelLocalX = AccelLocal.X;
				HighAccelWorldX = AccelWorld.X;
				AddMetric(TEXT("high_window_s"), Duration);
				AddMetric(TEXT("high_local_dvx_m_s"), DeltaLocal.X);
				AddMetric(TEXT("high_local_dvy_m_s"), DeltaLocal.Y);
				AddMetric(TEXT("high_local_dvz_m_s"), DeltaLocal.Z);
				AddMetric(TEXT("high_world_dvx_m_s"), DeltaWorld.X);
				AddMetric(TEXT("high_local_accel_x_m_s2"), AccelLocal.X);
				AddMetric(TEXT("high_world_accel_x_m_s2"), AccelWorld.X);
				AddMetric(TEXT("high_lateral_accel_m_s2"),
					FMath::Max(FMath::Abs(AccelLocal.Y), FMath::Abs(AccelLocal.Z)));
				AddCheck(DeltaLocal.X > T35MinDeltaV,
					FString::Printf(TEXT("Local +X delta-v %.3f m/s below %.2f"), DeltaLocal.X, T35MinDeltaV));
				AddCheck(DeltaWorld.X > T35MinDeltaV,
					FString::Printf(TEXT("World +X delta-v %.3f m/s below %.2f"), DeltaWorld.X, T35MinDeltaV));
				AddCheck(FMath::Abs(AccelLocal.Y) <= T35LateralAccelMax
						&& FMath::Abs(AccelLocal.Z) <= T35LateralAccelMax
						&& FMath::Abs(AccelWorld.Y) <= T35LateralAccelMax
						&& FMath::Abs(AccelWorld.Z) <= T35LateralAccelMax,
					FString::Printf(
						TEXT("Lateral accel out of tolerance: local (%.3f, %.3f), world (%.3f, %.3f) m/s^2"),
						AccelLocal.Y, AccelLocal.Z, AccelWorld.Y, AccelWorld.Z));
				Rig->SetInputs(T35LowThrottle, 0.0f, 0.0f, 1);
				Phase = EPhase::LowBackWait;
				PhaseStart = Now;
				return;
			}
			case EPhase::LowBackWait:
			{
				if (Now - PhaseStart < 0.35) { return; }
				float Value = 0.0f;
				const bool bGot = Component->GetControlOutput(T35MainOutputId, Value);
				LowBackOutput = Value;
				AddMetric(TEXT("low_back_output"), Value);
				AddCheck(bGot && FMath::IsFinite(Value) && FMath::Abs(Value) <= 0.02f,
					FString::Printf(TEXT("Low throttle output did not return to ~0, got %d %.4f"), bGot ? 1 : 0, Value));
				ResetWindow();
				Phase = EPhase::LowBackWindow;
				PhaseStart = Now;
				return;
			}
			case EPhase::LowBackWindow:
			{
				const FCirrovaTestVehicleSample* Sample = GetFreshSample(Harness, Now);
				if (!Sample) { return; }
				FVector DeltaLocal = FVector::ZeroVector;
				FVector DeltaWorld = FVector::ZeroVector;
				double Duration = 0.0;
				if (!AccumulateWindow(*Sample, Now, DeltaLocal, DeltaWorld, Duration)) { return; }
				AddMetric(TEXT("low_back_window_s"), Duration);
				AddMetric(TEXT("low_back_local_dv_m_s"), DeltaLocal.Size());
				AddMetric(TEXT("low_back_world_dv_m_s"), DeltaWorld.Size());
				AddCheck(DeltaLocal.Size() < T35CoastDeltaV && DeltaWorld.Size() < T35CoastDeltaV,
					FString::Printf(TEXT("Thruster still active after low threshold: local dV %.3f / world dV %.3f m/s"),
						DeltaLocal.Size(), DeltaWorld.Size()));

				FString Error;
				if (!Component->TrySetControlGraph(DelayDoc, Error))
				{
					Fail(FString::Printf(TEXT("Delay control graph rejected: %s"), *Error));
					return;
				}
				AddCheck(Component->HasControlGraph(), TEXT("Accepted delay control graph is not present"));

				DelayLastValue = 0.0f;
				DelayMin = 0.0f;
				DelayMax = 0.0f;
				DelaySamples = 0;
				bDelayAllFinite = true;
				bDelayConvergenceChecked = false;
				bOldOutputChecked = false;
				Phase = EPhase::DelayTrack;
				PhaseStart = Now;
				return;
			}
			case EPhase::DelayTrack:
			{
				const FCirrovaTestVehicleSample* Sample = GetFreshSample(Harness, Now);
				if (!Sample) { return; }
				float Value = 0.0f;
				if (Component->GetControlOutput(T35DelayOutputId, Value))
				{
					if (!bOldOutputChecked)
					{
						bOldOutputChecked = true;
						float StaleOutput = 0.0f;
						const bool bStaleOutput = Component->GetControlOutput(T35MainOutputId, StaleOutput);
						AddCheck(!bStaleOutput, TEXT("Old output ID still resolves after replacing with the delay graph"));
					}
					if (DelaySamples == 0)
					{
						DelayMin = Value;
						DelayMax = Value;
					}
					else
					{
						DelayMin = FMath::Min(DelayMin, Value);
						DelayMax = FMath::Max(DelayMax, Value);
					}
					DelayLastValue = Value;
					bDelayAllFinite &= FMath::IsFinite(Value);
					++DelaySamples;
				}
				const double ElapsedPhase = Now - PhaseStart;
				if (!bDelayConvergenceChecked && ElapsedPhase >= 1.5)
				{
					bDelayConvergenceChecked = true;
					DelayConvergedValue = DelayLastValue;
					AddMetric(TEXT("delay_convergence_output"), DelayConvergedValue);
					AddCheck(DelaySamples > 0,
						TEXT("Delay control output was never available"));
					AddCheck(DelaySamples > 0 && FMath::IsFinite(DelayConvergedValue)
							&& FMath::Abs(DelayConvergedValue - T35DelayFixedPoint) <= T35DelayConvergenceTolerance,
						FString::Printf(
							TEXT("Delay recurrence %.4f not within %.2f of %.2f after %d samples"),
							DelayConvergedValue, T35DelayConvergenceTolerance,
							T35DelayFixedPoint, DelaySamples));
				}
				if (ElapsedPhase < 2.0) { return; }
				AddMetric(TEXT("delay_samples"), DelaySamples);
				AddMetric(TEXT("delay_min"), DelayMin);
				AddMetric(TEXT("delay_max"), DelayMax);
				AddCheck(DelaySamples >= 10,
					FString::Printf(TEXT("Too few delay output samples: %d"), DelaySamples));
				AddCheck(bDelayAllFinite, TEXT("Delay output contained non-finite values"));
				AddCheck(DelaySamples > 0 && DelayMin >= -1e-3f,
					FString::Printf(TEXT("Delay output minimum below 0: %.4f"), DelayMin));
				AddCheck(DelaySamples > 0 && DelayMax <= 1.0f + 1e-3f,
					FString::Printf(TEXT("Delay output maximum above 1: %.4f"), DelayMax));
				Phase = EPhase::CycleReject;
				PhaseStart = Now;
				return;
			}
			case EPhase::CycleReject:
			{
				const FCirrovaControlGraphDocument CycleDoc = MakeT35CycleDocument();
				FString ValidateError;
				AddCheck(CycleDoc.Validate(ValidateError),
					TEXT("Cycle document should pass structural validation: ") + ValidateError);

				float OldValue = 0.0f;
				const bool bOldGot = Component->GetControlOutput(T35DelayOutputId, OldValue);
				AddCheck(bOldGot, TEXT("Delay output unavailable before cycle rejection"));

				FString Error;
				const bool bAccepted = Component->TrySetControlGraph(CycleDoc, Error);
				AddCheck(!bAccepted, TEXT("Feedback cycle without Delay was accepted"));
				AddCheck(!Error.IsEmpty(), TEXT("Cycle rejection produced no error text"));
				AddCheck(Error.Contains(TEXT("Delay"))
						|| Error.Contains(TEXT("环"))
						|| Error.Contains(TEXT("cycle"))
						|| Error.Contains(TEXT("Cycle")),
					FString::Printf(TEXT("Cycle rejection error lacks Delay/cycle diagnostics: %s"), *Error));
				AddCheck(Component->HasControlGraph(),
					TEXT("Cycle rejection cleared the accepted control graph"));
				AddCheck(!Component->GetLastControlGraphError().IsEmpty(),
					TEXT("Cycle rejection did not record the last control graph error"));

				float AfterValue = 0.0f;
				const bool bAfterGot = Component->GetControlOutput(T35DelayOutputId, AfterValue);
				AddCheck(bAfterGot && FMath::IsFinite(AfterValue),
					TEXT("Delay output lost after cycle rejection"));
				AddCheck(bAfterGot && FMath::Abs(AfterValue - OldValue) <= 0.1f
						&& AfterValue >= 0.0f && AfterValue <= 1.0f + 1e-3f,
					FString::Printf(
						TEXT("Delay output changed on failed compile: before %.4f after %.4f"),
						OldValue, AfterValue));
				Phase = EPhase::JsonReject;
				PhaseStart = Now;
				return;
			}
			case EPhase::JsonReject:
			{
				RunJsonAndInvalidChecks(*Component);
				Phase = EPhase::PostRejectWait;
				PhaseStart = Now;
				return;
			}
			case EPhase::PostRejectWait:
			{
				if (Now - PhaseStart < 0.2) { return; }
				float Value = 0.0f;
				const bool bGot = Component->GetControlOutput(T35DelayOutputId, Value);
				AddCheck(Component->HasControlGraph(),
					TEXT("Control graph disappeared after rejected submissions"));
				AddCheck(bGot && FMath::IsFinite(Value)
						&& Value >= 0.0f && Value <= 1.0f + 1e-3f
						&& FMath::Abs(Value - T35DelayFixedPoint) <= 0.06f,
					FString::Printf(TEXT("Delay output after rejections unexpected: %d %.4f"),
						bGot ? 1 : 0, Value));
				AddMetric(TEXT("delay_post_reject_output"), Value);

				Component->ClearControlGraph();
				AddCheck(!Component->HasControlGraph(),
					TEXT("ClearControlGraph did not clear HasControlGraph"));
				float ClearedValue = 0.0f;
				const bool bClearedOutput = Component->GetControlOutput(T35DelayOutputId, ClearedValue);
				AddCheck(!bClearedOutput,
					TEXT("Cleared control graph still exposes the delay output"));

				CheckAllTelemetry(Harness);
				AddCheck(Harness.GetRegisteredVehicleCount() == 1,
					FString::Printf(TEXT("Expected 1 registered vehicle, got %d"),
						Harness.GetRegisteredVehicleCount()));
				AddMetric(TEXT("rejected_documents"), RejectedDocumentCount);
				AddMetric(TEXT("rejected_json"), RejectedJsonCount);

				Phase = EPhase::Finished;
				Complete(FString::Printf(
					TEXT("Control graph verified: low/high/low-back outputs %.3f/%.3f/%.3f; high accel local %.2f / world %.2f m/s^2 (dV %.2f / %.2f m/s); delay converged %.3f; rejected docs %d, JSON %d"),
					LowOutput, HighOutput, LowBackOutput,
					HighAccelLocalX, HighAccelWorldX, HighDeltaLocalX, HighDeltaWorldX,
					DelayConvergedValue, RejectedDocumentCount, RejectedJsonCount));
				return;
			}
			default:
				return;
			}
		}

		void RunJsonAndInvalidChecks(UCirrovaVehicleComponent& Component)
		{
			float Baseline = 0.0f;
			const bool bBaseline = Component.GetControlOutput(T35DelayOutputId, Baseline);
			AddCheck(bBaseline, TEXT("Delay output unavailable before JSON checks"));

			const auto ExpectDocRejected = [&](const FCirrovaControlGraphDocument& Bad, const TCHAR* Label)
			{
				FString RejectError;
				const bool bAccepted = Component.TrySetControlGraph(Bad, RejectError);
				AddCheck(!bAccepted && !RejectError.IsEmpty(),
					FString::Printf(TEXT("%s: expected document rejection with a reason"), Label));
				AddCheck(Component.HasControlGraph(),
					FString::Printf(TEXT("%s: rejected document cleared the accepted graph"), Label));
				float Value = 0.0f;
				const bool bGot = Component.GetControlOutput(T35DelayOutputId, Value);
				AddCheck(bGot && FMath::IsFinite(Value)
						&& Value >= 0.0f && Value <= 1.0f + 1e-3f
						&& FMath::Abs(Value - Baseline) <= 0.1f,
					FString::Printf(
						TEXT("%s: rejected document changed delay output (%d, %.4f vs %.4f)"),
						Label, bGot ? 1 : 0, Value, Baseline));
				++RejectedDocumentCount;
			};

			const auto ExpectJsonRejected = [&](const FString& BadJson, const TCHAR* Label)
			{
				FString RejectError;
				const bool bLoaded = Component.TryLoadControlGraphJson(BadJson, RejectError);
				AddCheck(!bLoaded && !RejectError.IsEmpty(),
					FString::Printf(TEXT("%s: expected JSON rejection with a reason"), Label));
				AddCheck(Component.HasControlGraph(),
					FString::Printf(TEXT("%s: rejected JSON cleared the accepted graph"), Label));
				float Value = 0.0f;
				const bool bGot = Component.GetControlOutput(T35DelayOutputId, Value);
				AddCheck(bGot && FMath::IsFinite(Value)
						&& Value >= 0.0f && Value <= 1.0f + 1e-3f
						&& FMath::Abs(Value - Baseline) <= 0.1f,
					FString::Printf(
						TEXT("%s: rejected JSON changed delay output (%d, %.4f vs %.4f)"),
						Label, bGot ? 1 : 0, Value, Baseline));
				++RejectedJsonCount;
			};

			AddCheck(DelayDoc.Nodes.Num() == 7 && DelayDoc.Edges.Num() == 7,
				FString::Printf(TEXT("Delay template shape changed: %d nodes, %d edges"),
					DelayDoc.Nodes.Num(), DelayDoc.Edges.Num()));

			FString Json;
			FString Error;
			const bool bToJson = DelayDoc.ToJson(Json, Error);
			AddCheck(bToJson, TEXT("Delay document ToJson failed: ") + Error);
			if (bToJson && DelayDoc.Nodes.Num() == 7 && DelayDoc.Edges.Num() == 7)
			{
				FCirrovaControlGraphDocument Parsed;
				FString ParseError;
				const bool bFromJson = FCirrovaControlGraphDocument::FromJson(Json, Parsed, ParseError);
				AddCheck(bFromJson, TEXT("Delay document FromJson failed: ") + ParseError);
				if (bFromJson)
				{
					AddCheck(Parsed.Nodes.Num() == DelayDoc.Nodes.Num(),
						FString::Printf(TEXT("Parsed nodes %d, expected %d"),
							Parsed.Nodes.Num(), DelayDoc.Nodes.Num()));
					AddCheck(Parsed.Edges.Num() == DelayDoc.Edges.Num(),
						FString::Printf(TEXT("Parsed edges %d, expected %d"),
							Parsed.Edges.Num(), DelayDoc.Edges.Num()));
					FString ValidateError;
					AddCheck(Parsed.Validate(ValidateError),
						TEXT("Parsed delay document failed Validate: ") + ValidateError);
					FString Json2;
					FString Error2;
					const bool bToJson2 = Parsed.ToJson(Json2, Error2);
					AddCheck(bToJson2, TEXT("Parsed delay document ToJson failed: ") + Error2);
					if (bToJson2)
					{
						AddCheck(Json2.Equals(Json, ESearchCase::CaseSensitive),
							TEXT("Control graph JSON roundtrip changed the document"));
					}
				}

				FString ComponentJson;
				FString SaveError;
				const bool bSaved = Component.TrySaveControlGraphJson(ComponentJson, SaveError);
				AddCheck(bSaved && !ComponentJson.IsEmpty(),
					TEXT("TrySaveControlGraphJson failed: ") + SaveError);
			}

			// 非法结构文档：每个都必须被拒绝，且已接受图与延迟输出保持不变。
			{
				FCirrovaControlGraphDocument Bad = DelayDoc;
				Bad.Nodes[1].Operation = FName(TEXT("Bogus"));
				ExpectDocRejected(Bad, TEXT("unknown operation"));
			}
			{
				FCirrovaControlGraphDocument Bad = DelayDoc;
				Bad.Edges[0].TargetNode = 99999;
				ExpectDocRejected(Bad, TEXT("dangling edge endpoint"));
			}
			{
				FCirrovaControlGraphDocument Bad = DelayDoc;
				Bad.Nodes[1].StableId = Bad.Nodes[0].StableId;
				ExpectDocRejected(Bad, TEXT("duplicate node StableId"));
			}
			{
				FCirrovaControlGraphDocument Bad = DelayDoc;
				Bad.Nodes[1].Parameters.FindOrAdd(FName(TEXT("Value"))) = FMath::Sqrt(-1.0f);
				ExpectDocRejected(Bad, TEXT("non-finite parameter"));
			}
			{
				FCirrovaControlGraphDocument Bad = DelayDoc;
				Bad.Nodes[0].Parameters.FindOrAdd(FName(TEXT("Steps"))) = 99.0f;
				ExpectDocRejected(Bad, TEXT("out-of-range Delay Steps"));
			}
			{
				FCirrovaControlGraphDocument Bad = DelayDoc;
				Bad.Nodes[1].Parameters.FindOrAdd(FName(TEXT("Value"))) = FMath::Exp(1000.0f);
				ExpectDocRejected(Bad, TEXT("infinite parameter"));
			}
			{
				FCirrovaControlGraphDocument Bad = DelayDoc;
				AddOutput(Bad, 108, T35Channel);
				AddEdge(Bad, 1108, 106, 108, CirrovaControlGraph::PortA);
				ExpectDocRejected(Bad, TEXT("duplicate output channel"));
			}

			// 非法 JSON：未知字段与截断文档都必须原子拒绝。
			if (bToJson && !Json.IsEmpty())
			{
				const FString Marker = TEXT("\"schema_version\":0");
				const FString Insert = TEXT("\"schema_version\":0,\"unknown\":1");
				FString BadJson = Json.Replace(*Marker, *Insert, ESearchCase::CaseSensitive);
				if (BadJson.Equals(Json, ESearchCase::CaseSensitive))
				{
					const FString SpaceMarker = TEXT("\"schema_version\": 0");
					const FString SpaceInsert = TEXT("\"schema_version\": 0,\"unknown\":1");
					BadJson = Json.Replace(*SpaceMarker, *SpaceInsert, ESearchCase::CaseSensitive);
				}
				if (!BadJson.Equals(Json, ESearchCase::CaseSensitive))
				{
					ExpectJsonRejected(BadJson, TEXT("unknown JSON field"));
				}
				else
				{
					AddCheck(false, TEXT("Could not inject unknown field into canonical control graph JSON"));
				}

				const FString Truncated = Json.Left(Json.Len() / 2);
				AddCheck(!Truncated.IsEmpty() && Truncated.Len() < Json.Len(),
					TEXT("Truncated JSON template is not shorter than the original"));
				ExpectJsonRejected(Truncated, TEXT("truncated JSON"));
			}
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateControlGraphScenario(const FString& Name)
{
	if (Name == TEXT("T35")) { return MakeUnique<FT35ControlGraphScenario>(); }
	return nullptr;
}
