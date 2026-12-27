#include "CirrovaTestScenarios.h"

#include "CirrovaControlGraph.h"

namespace
{
	constexpr float T36MassKg = 1000.0f;
	constexpr int64 T36PureOutputId = 10;
	constexpr int64 T36FsmOutputId = 5;
	constexpr int64 T36SensorOutputId = 2;
	constexpr int64 T36WheelOutputId = 11;
	constexpr int64 T36SlipOutputId = 12;
	constexpr int64 T36SlipAngleOutputId = 13;
	constexpr int64 T36OverflowOutputId = 14;
	constexpr float T36PollTimeoutSeconds = 1.0f;
	constexpr float T36WheelWaitSeconds = 0.2f;
	constexpr float T36InvalidHoldSeconds = 0.15f;
	constexpr float T36ClearAllWaitSeconds = 0.1f;

	class FGraphBuilder
	{
	public:
		FCirrovaControlGraphDocument Doc;
		int64 NextEdgeId = 1001;

		FGraphBuilder()
		{
			Doc.SchemaVersion = CirrovaControlGraph::SchemaVersion;
		}

		FCirrovaControlGraphNode& Node(const int64 StableId, const FName Type, const FName Operation)
		{
			FCirrovaControlGraphNode& Added = Doc.Nodes.AddDefaulted_GetRef();
			Added.StableId = StableId;
			Added.Type = Type;
			Added.Operation = Operation;
			return Added;
		}

		FCirrovaControlGraphNode& Constant(const int64 StableId, const float Value)
		{
			FCirrovaControlGraphNode& Added = Node(StableId, CirrovaControlGraph::TypeConstant, FName(TEXT("Value")));
			Added.Parameters.Add(FName(TEXT("Value")), Value);
			return Added;
		}

		FCirrovaControlGraphNode& Input(const int64 StableId, const TCHAR* Operation)
		{
			return Node(StableId, CirrovaControlGraph::TypeInput, FName(Operation));
		}

		FCirrovaControlGraphNode& Sensor(const int64 StableId, const FName SensorName)
		{
			FCirrovaControlGraphNode& Added = Node(StableId, CirrovaControlGraph::TypeInput, FName(TEXT("Sensor")));
			Added.Sensor = SensorName;
			return Added;
		}

		FCirrovaControlGraphNode& Output(const int64 StableId, const FName Channel)
		{
			FCirrovaControlGraphNode& Added = Node(StableId, CirrovaControlGraph::TypeOutput, FName(TEXT("Channel")));
			Added.Channel = Channel;
			return Added;
		}

		void Edge(const int64 SourceNode, const int64 TargetNode, const FName TargetPort)
		{
			FCirrovaControlGraphEdge& Added = Doc.Edges.AddDefaulted_GetRef();
			Added.StableId = NextEdgeId++;
			Added.SourceNode = SourceNode;
			Added.SourcePort = CirrovaControlGraph::PortOut;
			Added.TargetNode = TargetNode;
			Added.TargetPort = TargetPort;
		}
	};

	FCirrovaControlGraphTransition MakeTransition(const int32 From, const int32 To, const int32 Input)
	{
		FCirrovaControlGraphTransition Transition;
		Transition.From = From;
		Transition.To = To;
		Transition.Input = Input;
		return Transition;
	}

	TArray<FCirrovaControlGraphTransition> MakeTransitions1(const int32 From, const int32 To, const int32 Input)
	{
		TArray<FCirrovaControlGraphTransition> List;
		List.Add(MakeTransition(From, To, Input));
		return List;
	}

	TArray<FCirrovaControlGraphTransition> MakeTransitions2(
		const FCirrovaControlGraphTransition& First,
		const FCirrovaControlGraphTransition& Second)
	{
		TArray<FCirrovaControlGraphTransition> List;
		List.Add(First);
		List.Add(Second);
		return List;
	}

	TArray<FCirrovaControlGraphTransition> MakeTransitions3(
		const FCirrovaControlGraphTransition& First,
		const FCirrovaControlGraphTransition& Second,
		const FCirrovaControlGraphTransition& Third)
	{
		TArray<FCirrovaControlGraphTransition> List;
		List.Add(First);
		List.Add(Second);
		List.Add(Third);
		return List;
	}

	const TMap<FName, float>& EmptyParams()
	{
		static const TMap<FName, float> Empty;
		return Empty;
	}

	TMap<FName, float> MakeParams1(const TCHAR* Key0, const float Value0)
	{
		TMap<FName, float> Params;
		Params.Add(FName(Key0), Value0);
		return Params;
	}

	TMap<FName, float> MakeParams2(
		const TCHAR* Key0, const float Value0,
		const TCHAR* Key1, const float Value1)
	{
		TMap<FName, float> Params;
		Params.Add(FName(Key0), Value0);
		Params.Add(FName(Key1), Value1);
		return Params;
	}

	TMap<FName, float> MakeParams3(
		const TCHAR* Key0, const float Value0,
		const TCHAR* Key1, const float Value1,
		const TCHAR* Key2, const float Value2)
	{
		TMap<FName, float> Params;
		Params.Add(FName(Key0), Value0);
		Params.Add(FName(Key1), Value1);
		Params.Add(FName(Key2), Value2);
		return Params;
	}

	TMap<FName, float> MakePidParams(
		const float KP, const float KI, const float KD,
		const float OutputMin, const float OutputMax,
		const float IntegralMin, const float IntegralMax)
	{
		TMap<FName, float> Params;
		Params.Add(FName(TEXT("KP")), KP);
		Params.Add(FName(TEXT("KI")), KI);
		Params.Add(FName(TEXT("KD")), KD);
		Params.Add(FName(TEXT("OutputMin")), OutputMin);
		Params.Add(FName(TEXT("OutputMax")), OutputMax);
		Params.Add(FName(TEXT("IntegralMin")), IntegralMin);
		Params.Add(FName(TEXT("IntegralMax")), IntegralMax);
		return Params;
	}

	// Constant -> Math(Operation) -> Output.
	FCirrovaControlGraphDocument MakeMathUnaryConstDoc(
		const FName Operation,
		const float Input,
		const TMap<FName, float>& Params = EmptyParams())
	{
		FGraphBuilder Builder;
		Builder.Constant(1, Input);
		FCirrovaControlGraphNode& OpNode = Builder.Node(2, CirrovaControlGraph::TypeMath, Operation);
		OpNode.Parameters = Params;
		Builder.Output(T36PureOutputId, FName(TEXT("T36Pure")));
		Builder.Edge(1, 2, CirrovaControlGraph::PortA);
		Builder.Edge(2, T36PureOutputId, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	// Constant(A), Constant(B) -> Math(Operation) -> Output.
	FCirrovaControlGraphDocument MakeMathBinaryConstDoc(const FName Operation, const float A, const float B)
	{
		FGraphBuilder Builder;
		Builder.Constant(1, A);
		Builder.Constant(2, B);
		Builder.Node(3, CirrovaControlGraph::TypeMath, Operation);
		Builder.Output(T36PureOutputId, FName(TEXT("T36Pure")));
		Builder.Edge(1, 3, CirrovaControlGraph::PortA);
		Builder.Edge(2, 3, CirrovaControlGraph::PortB);
		Builder.Edge(3, T36PureOutputId, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	// Input(Throttle) -> (Type/Operation) -> Output.
	FCirrovaControlGraphDocument MakeUnaryInputDoc(
		const FName Type,
		const FName Operation,
		const TMap<FName, float>& Params)
	{
		FGraphBuilder Builder;
		Builder.Input(1, TEXT("Throttle"));
		FCirrovaControlGraphNode& OpNode = Builder.Node(2, Type, Operation);
		OpNode.Parameters = Params;
		Builder.Output(T36PureOutputId, FName(TEXT("T36State")));
		Builder.Edge(1, 2, CirrovaControlGraph::PortA);
		Builder.Edge(2, T36PureOutputId, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	// Input(Throttle) -> .A, Input(Steer) -> .B -> Output.
	FCirrovaControlGraphDocument MakeBinaryInputDoc(
		const FName Type,
		const FName Operation,
		const TMap<FName, float>& Params)
	{
		FGraphBuilder Builder;
		Builder.Input(1, TEXT("Throttle"));
		Builder.Input(2, TEXT("Steer"));
		FCirrovaControlGraphNode& OpNode = Builder.Node(3, Type, Operation);
		OpNode.Parameters = Params;
		Builder.Output(T36PureOutputId, FName(TEXT("T36State")));
		Builder.Edge(1, 3, CirrovaControlGraph::PortA);
		Builder.Edge(2, 3, CirrovaControlGraph::PortB);
		Builder.Edge(3, T36PureOutputId, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	// Input(Throttle/Steer/Brake) -> .A/B/C -> Output.
	FCirrovaControlGraphDocument MakeTernaryInputDoc(
		const FName Type,
		const FName Operation,
		const TMap<FName, float>& Params)
	{
		FGraphBuilder Builder;
		Builder.Input(1, TEXT("Throttle"));
		Builder.Input(2, TEXT("Steer"));
		Builder.Input(3, TEXT("Brake"));
		FCirrovaControlGraphNode& OpNode = Builder.Node(4, Type, Operation);
		OpNode.Parameters = Params;
		Builder.Output(T36PureOutputId, FName(TEXT("T36State")));
		Builder.Edge(1, 4, CirrovaControlGraph::PortA);
		Builder.Edge(2, 4, CirrovaControlGraph::PortB);
		Builder.Edge(3, 4, CirrovaControlGraph::PortC);
		Builder.Edge(4, T36PureOutputId, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeStateMachineDoc(
		const float States,
		const float InitialState,
		const TArray<FCirrovaControlGraphTransition>& Transitions)
	{
		FGraphBuilder Builder;
		Builder.Input(1, TEXT("Throttle"));
		Builder.Input(2, TEXT("Steer"));
		Builder.Input(3, TEXT("Brake"));
		FCirrovaControlGraphNode& Fsm = Builder.Node(4, CirrovaControlGraph::TypeControl, FName(TEXT("StateMachine")));
		Fsm.Parameters.Add(FName(TEXT("States")), States);
		Fsm.Parameters.Add(FName(TEXT("InitialState")), InitialState);
		Fsm.Transitions = Transitions;
		Builder.Output(T36FsmOutputId, FName(TEXT("T36Fsm")));
		Builder.Edge(1, 4, CirrovaControlGraph::PortA);
		Builder.Edge(2, 4, CirrovaControlGraph::PortB);
		Builder.Edge(3, 4, CirrovaControlGraph::PortC);
		Builder.Edge(4, T36FsmOutputId, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeConstantOutputDoc(const float Value)
	{
		FGraphBuilder Builder;
		Builder.Constant(1, Value);
		Builder.Output(2, FName(TEXT("T36Const")));
		Builder.Edge(1, 2, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	/** Select 在 ±2e38 间选择并送入 Filter，使有限参数组合触发一阶滤波内部溢出。 */
	FCirrovaControlGraphDocument MakeOverflowFilterDoc()
	{
		FGraphBuilder Builder;
		Builder.Constant(1, 1.0e6f);
		Builder.Constant(2, -1.0f);
		Builder.Constant(8, 200.0f);
		Builder.Input(12, TEXT("Throttle"));
		const auto AddMultiply = [&Builder](const int64 NodeId, const int64 Left, const int64 Right)
		{
			Builder.Node(NodeId, CirrovaControlGraph::TypeMath, FName(TEXT("Multiply")));
			Builder.Edge(Left, NodeId, CirrovaControlGraph::PortA);
			Builder.Edge(Right, NodeId, CirrovaControlGraph::PortB);
		};
		AddMultiply(3, 1, 1);
		AddMultiply(4, 3, 1);
		AddMultiply(5, 4, 1);
		AddMultiply(6, 5, 1);
		AddMultiply(7, 6, 1);
		AddMultiply(9, 7, 8);
		AddMultiply(10, 9, 2);

		Builder.Node(11, CirrovaControlGraph::TypeLogic, FName(TEXT("Select")));
		Builder.Edge(12, 11, CirrovaControlGraph::PortA);
		Builder.Edge(9, 11, CirrovaControlGraph::PortB);
		Builder.Edge(10, 11, CirrovaControlGraph::PortC);

		FCirrovaControlGraphNode& Filter =
			Builder.Node(13, CirrovaControlGraph::TypeControl, FName(TEXT("Filter")));
		Filter.Parameters.Add(FName(TEXT("TimeConstant")), 0.0001f);
		Builder.Edge(11, 13, CirrovaControlGraph::PortA);
		Builder.Output(T36OverflowOutputId, FName(TEXT("T36Overflow")));
		Builder.Edge(13, T36OverflowOutputId, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	/** Sensor + StateMachine(transitions) + Subtract/Curve/Remap/Hysteresis：校验与 JSON 往返。 */
	FCirrovaControlGraphDocument MakeRichDocument()
	{
		FGraphBuilder Builder;
		Builder.Sensor(1, FName(TEXT("MySensor")));
		Builder.Constant(2, 0.25f);
		Builder.Constant(3, 0.0f);
		Builder.Node(4, CirrovaControlGraph::TypeMath, FName(TEXT("Subtract")));

		FCirrovaControlGraphNode& Curve = Builder.Node(5, CirrovaControlGraph::TypeMath, FName(TEXT("Curve")));
		Curve.Parameters.Add(FName(TEXT("Count")), 3.0f);
		Curve.Parameters.Add(FName(TEXT("X0")), -1.0f);
		Curve.Parameters.Add(FName(TEXT("X1")), 0.0f);
		Curve.Parameters.Add(FName(TEXT("X2")), 1.0f);
		Curve.Parameters.Add(FName(TEXT("Y0")), 0.0f);
		Curve.Parameters.Add(FName(TEXT("Y1")), 0.5f);
		Curve.Parameters.Add(FName(TEXT("Y2")), 1.0f);

		FCirrovaControlGraphNode& Remap = Builder.Node(6, CirrovaControlGraph::TypeMath, FName(TEXT("Remap")));
		Remap.Parameters.Add(FName(TEXT("InMin")), 0.0f);
		Remap.Parameters.Add(FName(TEXT("InMax")), 1.0f);
		Remap.Parameters.Add(FName(TEXT("OutMin")), 0.0f);
		Remap.Parameters.Add(FName(TEXT("OutMax")), 10.0f);

		FCirrovaControlGraphNode& Hysteresis = Builder.Node(7, CirrovaControlGraph::TypeLogic, FName(TEXT("Hysteresis")));
		Hysteresis.Parameters.Add(FName(TEXT("Low")), 0.2f);
		Hysteresis.Parameters.Add(FName(TEXT("High")), 0.8f);

		FCirrovaControlGraphNode& Fsm = Builder.Node(8, CirrovaControlGraph::TypeControl, FName(TEXT("StateMachine")));
		Fsm.Parameters.Add(FName(TEXT("States")), 2.0f);
		Fsm.Parameters.Add(FName(TEXT("InitialState")), 1.0f);
		Fsm.Transitions.Add(MakeTransition(1, 0, 0));

		Builder.Output(T36PureOutputId, FName(TEXT("T36Rich")));

		Builder.Edge(1, 4, CirrovaControlGraph::PortA);
		Builder.Edge(2, 4, CirrovaControlGraph::PortB);
		Builder.Edge(4, 5, CirrovaControlGraph::PortA);
		Builder.Edge(5, 6, CirrovaControlGraph::PortA);
		Builder.Edge(6, 7, CirrovaControlGraph::PortA);
		Builder.Edge(7, 8, CirrovaControlGraph::PortA);
		Builder.Edge(3, 8, CirrovaControlGraph::PortB);
		Builder.Edge(3, 8, CirrovaControlGraph::PortC);
		Builder.Edge(8, T36PureOutputId, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeOldStyleDocument()
	{
		FGraphBuilder Builder;
		Builder.Constant(1, 0.5f);
		Builder.Node(2, CirrovaControlGraph::TypeMath, FName(TEXT("Abs")));
		Builder.Output(3, FName(TEXT("T36Old")));
		Builder.Edge(1, 2, CirrovaControlGraph::PortA);
		Builder.Edge(2, 3, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeSensorGraphDocument()
	{
		FGraphBuilder Builder;
		Builder.Sensor(1, FName(TEXT("T36Sensor")));
		Builder.Output(T36SensorOutputId, FName(TEXT("T36Out")));
		Builder.Edge(1, T36SensorOutputId, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeWheelGraphDocument()
	{
		FGraphBuilder Builder;
		Builder.Input(1, TEXT("WheelSpeed"));
		Builder.Input(2, TEXT("SlipRatio"));
		Builder.Input(3, TEXT("SlipAngle"));
		Builder.Output(T36WheelOutputId, FName(TEXT("T36Wheel")));
		Builder.Output(T36SlipOutputId, FName(TEXT("T36Slip")));
		Builder.Output(T36SlipAngleOutputId, FName(TEXT("T36SlipAngle")));
		Builder.Edge(1, T36WheelOutputId, CirrovaControlGraph::PortA);
		Builder.Edge(2, T36SlipOutputId, CirrovaControlGraph::PortA);
		Builder.Edge(3, T36SlipAngleOutputId, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeInvalidCurveDoc()
	{
		TMap<FName, float> Params;
		Params.Add(FName(TEXT("Count")), 3.0f);
		Params.Add(FName(TEXT("X0")), 0.0f);
		Params.Add(FName(TEXT("X1")), 0.0f);
		Params.Add(FName(TEXT("X2")), 1.0f);
		return MakeMathUnaryConstDoc(FName(TEXT("Curve")), 0.5f, Params);
	}

	FCirrovaControlGraphDocument MakeInvalidStateMachineDoc()
	{
		return MakeStateMachineDoc(2.0f, 0.0f, MakeTransitions1(0, 1, 3));
	}

	/** 反馈图：x_next = clamp(0.4 + 0.5 * x, 0, 1)，反馈经 Memory 或 Delay 断点，收敛到 0.8。 */
	FCirrovaControlGraphDocument MakeFeedbackDoc(const bool bUseMemory)
	{
		FGraphBuilder Builder;
		FCirrovaControlGraphNode& Break = bUseMemory
			? Builder.Node(1, CirrovaControlGraph::TypeControl, FName(TEXT("Memory")))
			: Builder.Node(1, CirrovaControlGraph::TypeControl, FName(TEXT("Delay")));
		if (!bUseMemory)
		{
			Break.Parameters.Add(FName(TEXT("InitialValue")), 0.4f);
			Break.Parameters.Add(FName(TEXT("Steps")), 1.0f);
		}
		Builder.Constant(2, 0.4f);
		Builder.Constant(3, 0.5f);
		Builder.Node(4, CirrovaControlGraph::TypeMath, FName(TEXT("Multiply")));
		Builder.Node(5, CirrovaControlGraph::TypeMath, FName(TEXT("Add")));
		FCirrovaControlGraphNode& Clamp = Builder.Node(6, CirrovaControlGraph::TypeMath, FName(TEXT("Clamp")));
		Clamp.Parameters.Add(FName(TEXT("Min")), 0.0f);
		Clamp.Parameters.Add(FName(TEXT("Max")), 1.0f);
		Builder.Output(7, FName(TEXT("T36Feedback")));

		Builder.Edge(1, 4, CirrovaControlGraph::PortA);
		Builder.Edge(3, 4, CirrovaControlGraph::PortB);
		Builder.Edge(2, 5, CirrovaControlGraph::PortA);
		Builder.Edge(4, 5, CirrovaControlGraph::PortB);
		Builder.Edge(5, 6, CirrovaControlGraph::PortA);
		Builder.Edge(6, 1, CirrovaControlGraph::PortA);
		Builder.Edge(6, 7, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeCycleDoc()
	{
		FGraphBuilder Builder;
		Builder.Node(1, CirrovaControlGraph::TypeMath, FName(TEXT("Add")));
		Builder.Node(2, CirrovaControlGraph::TypeMath, FName(TEXT("Multiply")));
		Builder.Constant(3, 1.0f);
		Builder.Constant(4, 1.0f);
		Builder.Output(5, FName(TEXT("T36Cycle")));
		Builder.Edge(1, 2, CirrovaControlGraph::PortA);
		Builder.Edge(2, 1, CirrovaControlGraph::PortA);
		Builder.Edge(3, 1, CirrovaControlGraph::PortB);
		Builder.Edge(4, 2, CirrovaControlGraph::PortB);
		Builder.Edge(1, 5, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeFilterMigrationDoc(const float TimeConstant)
	{
		FGraphBuilder Builder;
		Builder.Input(1, TEXT("Throttle"));
		FCirrovaControlGraphNode& Filter = Builder.Node(2, CirrovaControlGraph::TypeControl, FName(TEXT("Filter")));
		Filter.Parameters.Add(FName(TEXT("TimeConstant")), TimeConstant);
		Builder.Output(3, FName(TEXT("T36MigFilter")));
		Builder.Edge(1, 2, CirrovaControlGraph::PortA);
		Builder.Edge(2, 3, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeCounterMigrationDoc(const float Max, const float Initial)
	{
		FGraphBuilder Builder;
		Builder.Input(1, TEXT("Throttle"));
		Builder.Input(2, TEXT("Steer"));
		FCirrovaControlGraphNode& Counter = Builder.Node(3, CirrovaControlGraph::TypeLogic, FName(TEXT("Counter")));
		Counter.Parameters = MakeParams3(TEXT("Min"), 0.0f, TEXT("Max"), Max, TEXT("Initial"), Initial);
		Builder.Output(4, FName(TEXT("T36MigCounter")));
		Builder.Edge(1, 3, CirrovaControlGraph::PortA);
		Builder.Edge(2, 3, CirrovaControlGraph::PortB);
		Builder.Edge(3, 4, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeFsmMigrationDoc(const TArray<FCirrovaControlGraphTransition>& Transitions)
	{
		FGraphBuilder Builder;
		Builder.Input(1, TEXT("Throttle"));
		Builder.Input(2, TEXT("Steer"));
		Builder.Input(3, TEXT("Brake"));
		FCirrovaControlGraphNode& Fsm = Builder.Node(4, CirrovaControlGraph::TypeControl, FName(TEXT("StateMachine")));
		Fsm.Parameters.Add(FName(TEXT("States")), 3.0f);
		Fsm.Parameters.Add(FName(TEXT("InitialState")), 1.0f);
		Fsm.Transitions = Transitions;
		Builder.Output(5, FName(TEXT("T36MigFsm")));
		Builder.Edge(1, 4, CirrovaControlGraph::PortA);
		Builder.Edge(2, 4, CirrovaControlGraph::PortB);
		Builder.Edge(3, 4, CirrovaControlGraph::PortC);
		Builder.Edge(4, 5, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeHysteresisMigrationDoc(const float Low, const float High)
	{
		FGraphBuilder Builder;
		Builder.Input(1, TEXT("Throttle"));
		FCirrovaControlGraphNode& Hysteresis = Builder.Node(2, CirrovaControlGraph::TypeLogic, FName(TEXT("Hysteresis")));
		Hysteresis.Parameters.Add(FName(TEXT("Low")), Low);
		Hysteresis.Parameters.Add(FName(TEXT("High")), High);
		Builder.Output(3, FName(TEXT("T36MigHyst")));
		Builder.Edge(1, 2, CirrovaControlGraph::PortA);
		Builder.Edge(2, 3, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakeDelayMigrationDoc(const float InitialValue, const float Steps)
	{
		FGraphBuilder Builder;
		Builder.Input(1, TEXT("Throttle"));
		FCirrovaControlGraphNode& Delay = Builder.Node(2, CirrovaControlGraph::TypeControl, FName(TEXT("Delay")));
		Delay.Parameters.Add(FName(TEXT("InitialValue")), InitialValue);
		Delay.Parameters.Add(FName(TEXT("Steps")), Steps);
		Builder.Output(3, FName(TEXT("T36MigDelay")));
		Builder.Edge(1, 2, CirrovaControlGraph::PortA);
		Builder.Edge(2, 3, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	FCirrovaControlGraphDocument MakePidMigrationDoc(
		const float KP,
		const float KI,
		const float KD,
		const int64 PidId,
		const int64 OutputId)
	{
		FGraphBuilder Builder;
		Builder.Constant(1, 1.0f);
		Builder.Constant(2, 0.0f);
		FCirrovaControlGraphNode& Pid = Builder.Node(PidId, CirrovaControlGraph::TypeControl, FName(TEXT("PID")));
		Pid.Parameters = MakePidParams(KP, KI, KD, 0.0f, 10.0f, -10.0f, 10.0f);
		Builder.Output(OutputId, FName(TEXT("T36MigPid")));
		Builder.Edge(1, PidId, CirrovaControlGraph::PortA);
		Builder.Edge(2, PidId, CirrovaControlGraph::PortB);
		Builder.Edge(PidId, OutputId, CirrovaControlGraph::PortA);
		return MoveTemp(Builder.Doc);
	}

	/** 控制图第二切片（传感器、完整运算集、StateMachine、校验/JSON 与热替换迁移）。 */
	class FT36ControlGraph2Scenario final : public FCirrovaTestScenario
	{
	public:
		FT36ControlGraph2Scenario() : FCirrovaTestScenario(TEXT("T36"), 30.0f) {}

	private:
		enum class EPhase
		{
			Warmup,
			SensorWait,
			SensorInvalidHold,
			SensorOverwriteWait,
			WheelWait,
			SensorBackWait,
			ClearSensorWait,
			ClearAllWait,
			Finished
		};

		EPhase Phase = EPhase::Warmup;
		float PhaseStart = 0.0f;
		bool bPureChecksDone = false;
		bool bTelemetryFinite = true;
		int32 RejectedDocumentCount = 0;
		int32 RejectedJsonCount = 0;
		float SensorHighOutput = 0.0f;
		float SensorLowOutput = 0.0f;
		float WheelSpeedOutput = 0.0f;
		float WheelSpeedExpected = 0.0f;
		float SlipRatioOutput = 0.0f;
		float SlipAngleOutput = 0.0f;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = T36MassKg;

			const FTransform Pose(Harness.GetTestOrigin() + FVector(0.0, 0.0, 5000.0));
			ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
			if (!IsValid(Rig) || !Rig->GetChassis() || !Rig->GetVehicleComponent())
			{
				Fail(TEXT("Could not spawn T36 control graph vehicle"));
				return;
			}
			Harness.SetVehicleLabel(0, TEXT("control_graph2"));
			Rig->GetChassis()->SetEnableGravity(false);
			Rig->ZeroMotion();
			Rig->KeepAwake();
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0))
			{
				bTelemetryFinite &= Latest->IsFinite();
			}

			if (Phase == EPhase::Warmup)
			{
				TickWarmup(Harness);
				return;
			}
			if (Phase == EPhase::Finished) { return; }

			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
			if (!IsValid(Rig) || !Component)
			{
				Fail(TEXT("Lost T36 control graph vehicle"));
				return;
			}

			switch (Phase)
			{
			case EPhase::SensorWait:
				TickSensorWait(*Component);
				return;
			case EPhase::SensorInvalidHold:
				TickSensorInvalidHold(*Component);
				return;
			case EPhase::SensorOverwriteWait:
				TickSensorOverwriteWait(*Component);
				return;
			case EPhase::WheelWait:
				TickWheelWait(*Component);
				return;
			case EPhase::SensorBackWait:
				TickSensorBackWait(*Component);
				return;
			case EPhase::ClearSensorWait:
				TickClearSensorWait(*Component);
				return;
			case EPhase::ClearAllWait:
				TickClearAllWait(Harness, *Component);
				return;
			default:
				return;
			}
		}

		void TickWarmup(FCirrovaTestHarness& Harness)
		{
			if (Elapsed < 0.25f || Harness.GetRegisteredVehicleCount() != 1)
			{
				if (Elapsed > 5.0f) { Fail(TEXT("T36 vehicle was not registered")); }
				return;
			}
			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
			if (!IsValid(Rig) || !Component)
			{
				Fail(TEXT("Lost T36 control graph vehicle"));
				return;
			}
			if (!bPureChecksDone)
			{
				bPureChecksDone = true;
				RunPureChecks();
			}
			AddCheck(Component->SetControlSensor(FName(TEXT("T36Sensor")), 0.75f),
				TEXT("SetControlSensor(T36Sensor, 0.75) returned false"));
			FString Error;
			if (!Component->TrySetControlGraph(MakeSensorGraphDocument(), Error))
			{
				Fail(FString::Printf(TEXT("Sensor control graph rejected: %s"), *Error));
				return;
			}
			AddCheck(Component->HasControlGraph(), TEXT("Accepted sensor graph is not present"));
			PhaseStart = Elapsed;
			Phase = EPhase::SensorWait;
		}

		void TickSensorWait(UCirrovaVehicleComponent& Component)
		{
			float Value = 0.0f;
			const bool bGot = Component.GetControlOutput(T36SensorOutputId, Value);
			if (bGot && FMath::IsFinite(Value) && FMath::Abs(Value - 0.75f) <= 1e-3f)
			{
				SensorHighOutput = Value;
				AddMetric(TEXT("sensor_output_high"), Value);

				AddCheck(!Component.SetControlSensor(NAME_None, 1.0f),
					TEXT("SetControlSensor(NAME_None) was accepted"));
				AddCheck(!Component.GetLastControlGraphError().IsEmpty(),
					TEXT("Invalid NAME_None sensor write recorded no error"));

				FString LongName;
				LongName.Reserve(CirrovaControlGraph::MaxNameChars + 1);
				for (int32 Index = 0; Index < CirrovaControlGraph::MaxNameChars + 1; ++Index)
				{
					LongName.AppendChar(TEXT('A'));
				}
				AddCheck(!Component.SetControlSensor(FName(*LongName), 1.0f),
					TEXT("SetControlSensor(overlong name) was accepted"));
				AddCheck(!Component.GetLastControlGraphError().IsEmpty(),
					TEXT("Overlong sensor name write recorded no error"));


				AddCheck(!Component.SetControlSensor(FName(TEXT("T36Sensor")), FMath::Sqrt(-1.0f)),
					TEXT("SetControlSensor(NaN) was accepted"));
				AddCheck(!Component.GetLastControlGraphError().IsEmpty(),
					TEXT("NaN sensor write recorded no error"));

				AddCheck(!Component.SetControlSensor(FName(TEXT("T36Sensor")), FMath::Exp(1000.0f)),
					TEXT("SetControlSensor(+Inf) was accepted"));
				AddCheck(!Component.GetLastControlGraphError().IsEmpty(),
					TEXT("Inf sensor write recorded no error"));

				PhaseStart = Elapsed;
				Phase = EPhase::SensorInvalidHold;
				return;
			}
			if (Elapsed - PhaseStart >= T36PollTimeoutSeconds)
			{
				Fail(FString::Printf(TEXT("Sensor output did not reach 0.75 (got %d %.4f)"), bGot ? 1 : 0, Value));
			}
		}

		void TickSensorInvalidHold(UCirrovaVehicleComponent& Component)
		{
			if (Elapsed - PhaseStart < T36InvalidHoldSeconds) { return; }
			float Value = 0.0f;
			const bool bGot = Component.GetControlOutput(T36SensorOutputId, Value);
			AddCheck(!Component.GetLastControlGraphError().IsEmpty(),
				TEXT("Invalid sensor writes did not leave an error recorded"));
			AddCheck(bGot && FMath::IsFinite(Value) && FMath::Abs(Value - 0.75f) <= 1e-3f,
				FString::Printf(TEXT("Invalid sensor writes changed the sensor value (got %d %.4f)"), bGot ? 1 : 0, Value));
			AddCheck(Component.SetControlSensor(FName(TEXT("T36Sensor")), 0.25f),
				TEXT("SetControlSensor(T36Sensor, 0.25) returned false"));
			PhaseStart = Elapsed;
			Phase = EPhase::SensorOverwriteWait;
		}

		void TickSensorOverwriteWait(UCirrovaVehicleComponent& Component)
		{
			float Value = 0.0f;
			const bool bGot = Component.GetControlOutput(T36SensorOutputId, Value);
			if (bGot && FMath::IsFinite(Value) && FMath::Abs(Value - 0.25f) <= 1e-3f)
			{
				SensorLowOutput = Value;
				AddMetric(TEXT("sensor_output_low"), Value);
				FString Error;
				if (!Component.TrySetControlGraph(MakeWheelGraphDocument(), Error))
				{
					Fail(FString::Printf(TEXT("Wheel sensor graph rejected: %s"), *Error));
					return;
				}
				AddCheck(Component.HasControlGraph(), TEXT("Accepted wheel graph is not present"));
				PhaseStart = Elapsed;
				Phase = EPhase::WheelWait;
				return;
			}
			if (Elapsed - PhaseStart >= T36PollTimeoutSeconds)
			{
				Fail(FString::Printf(TEXT("Sensor overwrite to 0.25 did not take effect (got %d %.4f)"), bGot ? 1 : 0, Value));
			}
		}

		void TickWheelWait(UCirrovaVehicleComponent& Component)
		{
			if (Elapsed - PhaseStart < T36WheelWaitSeconds) { return; }

			float WheelSpeed = 0.0f;
			float SlipRatio = 0.0f;
			float SlipAngle = 0.0f;
			const bool bWheel = Component.GetControlOutput(T36WheelOutputId, WheelSpeed);
			const bool bSlip = Component.GetControlOutput(T36SlipOutputId, SlipRatio);
			const bool bAngle = Component.GetControlOutput(T36SlipAngleOutputId, SlipAngle);
			AddCheck(bWheel && FMath::IsFinite(WheelSpeed) && WheelSpeed >= -1e-3f,
				FString::Printf(TEXT("WheelSpeed output unavailable, non-finite or negative (%d %.4f)"), bWheel ? 1 : 0, WheelSpeed));
			AddCheck(bSlip && FMath::IsFinite(SlipRatio) && SlipRatio >= -1e-3f,
				FString::Printf(TEXT("SlipRatio output unavailable, non-finite or negative (%d %.4f)"), bSlip ? 1 : 0, SlipRatio));
			AddCheck(bAngle && FMath::IsFinite(SlipAngle) && SlipAngle >= -1e-3f,
				FString::Printf(TEXT("SlipAngle output unavailable, non-finite or negative (%d %.4f)"), bAngle ? 1 : 0, SlipAngle));
			WheelSpeedOutput = WheelSpeed;
			SlipRatioOutput = SlipRatio;
			SlipAngleOutput = SlipAngle;

			float Sum = 0.0f;
			int32 Count = 0;
			for (const FCirrovaWheelState& Wheel : Component.GetWheelStates())
			{
				if (FMath::IsFinite(Wheel.SurfaceSpeed))
				{
					Sum += Wheel.SurfaceSpeed;
					++Count;
				}
			}
			const float ExpectedWheel = Count > 0 ? Sum / static_cast<float>(Count) : 0.0f;
			WheelSpeedExpected = ExpectedWheel;
			const float Tolerance = FMath::Max(0.5f, 0.25f * FMath::Abs(ExpectedWheel));
			AddMetric(TEXT("wheel_speed_sensor"), WheelSpeed);
			AddMetric(TEXT("wheel_speed_expected"), ExpectedWheel);
			AddMetric(TEXT("slip_ratio_sensor"), SlipRatio);
			AddMetric(TEXT("slip_angle_sensor"), SlipAngle);
			AddCheck(bWheel && FMath::Abs(WheelSpeed - ExpectedWheel) <= Tolerance,
				FString::Printf(TEXT("WheelSpeed %.4f differs from mean SurfaceSpeed %.4f beyond %.4f"),
					WheelSpeed, ExpectedWheel, Tolerance));

			FString Error;
			if (!Component.TrySetControlGraph(MakeSensorGraphDocument(), Error))
			{
				Fail(FString::Printf(TEXT("Sensor graph resubmission rejected: %s"), *Error));
				return;
			}
			PhaseStart = Elapsed;
			Phase = EPhase::SensorBackWait;
		}

		void TickSensorBackWait(UCirrovaVehicleComponent& Component)
		{
			float Value = 0.0f;
			const bool bGot = Component.GetControlOutput(T36SensorOutputId, Value);
			if (bGot && FMath::IsFinite(Value) && FMath::Abs(Value - 0.25f) <= 1e-3f)
			{
				RunComponentRejectionChecks(Component, 0.25f);
				AddCheck(Component.ClearControlSensor(FName(TEXT("T36Sensor"))),
					TEXT("ClearControlSensor(T36Sensor) returned false"));
				PhaseStart = Elapsed;
				Phase = EPhase::ClearSensorWait;
				return;
			}
			if (Elapsed - PhaseStart >= T36PollTimeoutSeconds)
			{
				Fail(FString::Printf(TEXT("Sensor graph did not return to 0.25 (got %d %.4f)"), bGot ? 1 : 0, Value));
			}
		}

		void TickClearSensorWait(UCirrovaVehicleComponent& Component)
		{
			float Value = 0.0f;
			const bool bGot = Component.GetControlOutput(T36SensorOutputId, Value);
			if (!(bGot && FMath::IsFinite(Value) && FMath::Abs(Value) <= 1e-3f))
			{
				if (Elapsed - PhaseStart >= T36PollTimeoutSeconds)
				{
					Fail(FString::Printf(TEXT("Cleared sensor output did not return to 0 (got %d %.4f)"), bGot ? 1 : 0, Value));
				}
				return;
			}
			AddCheck(!Component.ClearControlSensor(FName(TEXT("T36Sensor"))),
				TEXT("Second ClearControlSensor(T36Sensor) returned true"));
			AddCheck(Component.SetControlSensor(FName(TEXT("T36Sensor")), 0.4f),
				TEXT("Re-setting T36Sensor to 0.4 failed"));
			AddCheck(Component.SetControlSensor(FName(TEXT("T36Other")), 0.5f),
				TEXT("Setting T36Other to 0.5 failed"));
			Component.ClearControlSensors();
			AddCheck(!Component.ClearControlSensor(FName(TEXT("T36Sensor"))),
				TEXT("ClearControlSensors did not clear T36Sensor"));
			AddCheck(!Component.ClearControlSensor(FName(TEXT("T36Other"))),
				TEXT("ClearControlSensors did not clear T36Other"));
			PhaseStart = Elapsed;
			Phase = EPhase::ClearAllWait;
		}

		void TickClearAllWait(FCirrovaTestHarness& Harness, UCirrovaVehicleComponent& Component)
		{
			float Value = 0.0f;
			const bool bGot = Component.GetControlOutput(T36SensorOutputId, Value);
			if (!(bGot && FMath::IsFinite(Value) && FMath::Abs(Value) <= 1e-3f))
			{
				if (Elapsed - PhaseStart >= T36PollTimeoutSeconds)
				{
					Fail(FString::Printf(TEXT("ClearControlSensors output did not return to 0 (got %d %.4f)"), bGot ? 1 : 0, Value));
				}
				return;
			}
			if (Elapsed - PhaseStart < T36ClearAllWaitSeconds) { return; }

			Component.ClearControlGraph();
			AddCheck(!Component.HasControlGraph(), TEXT("ClearControlGraph did not clear HasControlGraph"));
			float ClearedValue = 0.0f;
			AddCheck(!Component.GetControlOutput(T36SensorOutputId, ClearedValue),
				TEXT("Cleared control graph still exposes the sensor output"));

			const TArray<FCirrovaTestVehicleSample>& History = Harness.GetSamples(0);
			for (const FCirrovaTestVehicleSample& Recorded : History)
			{
				bTelemetryFinite &= Recorded.IsFinite();
			}
			AddMetric(TEXT("telemetry_samples"), History.Num());
			AddCheck(bTelemetryFinite, TEXT("Telemetry contained non-finite values"));
			AddCheck(Harness.GetRegisteredVehicleCount() == 1,
				FString::Printf(TEXT("Expected 1 registered vehicle, got %d"), Harness.GetRegisteredVehicleCount()));
			AddMetric(TEXT("rejected_documents"), RejectedDocumentCount);
			AddMetric(TEXT("rejected_json"), RejectedJsonCount);

			Phase = EPhase::Finished;
			Complete(FString::Printf(
				TEXT("Control graph slice 2 verified: sensors %.3f/%.3f, wheel %.4f (expected %.4f), slip %.4f, angle %.4f, rejected docs %d, JSON %d"),
				SensorHighOutput, SensorLowOutput, WheelSpeedOutput, WheelSpeedExpected,
				SlipRatioOutput, SlipAngleOutput, RejectedDocumentCount, RejectedJsonCount));
		}

		void RunComponentRejectionChecks(UCirrovaVehicleComponent& Component, const float ExpectedOutput)
		{
			float Baseline = 0.0f;
			const bool bBaseline = Component.GetControlOutput(T36SensorOutputId, Baseline);
			AddCheck(bBaseline && FMath::IsFinite(Baseline) && FMath::Abs(Baseline - ExpectedOutput) <= 1e-3f,
				FString::Printf(TEXT("Sensor baseline unavailable or unexpected: %d %.4f"), bBaseline ? 1 : 0, Baseline));

			const auto ExpectDocRejected = [&](const FString& Label, const FCirrovaControlGraphDocument& Bad)
			{
				FString RejectError;
				const bool bAccepted = Component.TrySetControlGraph(Bad, RejectError);
				AddCheck(!bAccepted && !RejectError.IsEmpty(),
					Label + TEXT(": expected document rejection with a reason"));
				AddCheck(Component.HasControlGraph(),
					Label + TEXT(": rejected document cleared the accepted graph"));
				float Value = 0.0f;
				const bool bGot = Component.GetControlOutput(T36SensorOutputId, Value);
				AddCheck(bGot && FMath::IsFinite(Value) && FMath::Abs(Value - ExpectedOutput) <= 1e-2f,
					FString::Printf(TEXT("%s: rejected document changed sensor output (%d, %.4f)"),
						*Label, bGot ? 1 : 0, Value));
				AddCheck(!Component.GetLastControlGraphError().IsEmpty(),
					Label + TEXT(": rejection did not record the last control graph error"));
				++RejectedDocumentCount;
			};

			ExpectDocRejected(TEXT("component invalid Curve X"), MakeInvalidCurveDoc());
			ExpectDocRejected(TEXT("component invalid StateMachine transition"), MakeInvalidStateMachineDoc());
			{
				FCirrovaControlGraphDocument Bad = MakeSensorGraphDocument();
				Bad.Nodes[0].Operation = FName(TEXT("Bogus"));
				ExpectDocRejected(TEXT("component unknown operation"), Bad);
			}
			{
				FCirrovaControlGraphDocument Bad = MakeSensorGraphDocument();
				Bad.Edges[0].TargetNode = 99999;
				ExpectDocRejected(TEXT("component dangling edge endpoint"), Bad);
			}
			{
				FCirrovaControlGraphDocument Bad = MakeSensorGraphDocument();
				Bad.Nodes[1].StableId = Bad.Nodes[0].StableId;
				ExpectDocRejected(TEXT("component duplicate node StableId"), Bad);
			}
			{
				FCirrovaControlGraphDocument Bad = MakeSensorGraphDocument();
				FCirrovaControlGraphNode& DuplicateOutput = Bad.Nodes.AddDefaulted_GetRef();
				DuplicateOutput.StableId = 3;
				DuplicateOutput.Type = CirrovaControlGraph::TypeOutput;
				DuplicateOutput.Operation = FName(TEXT("Channel"));
				DuplicateOutput.Channel = FName(TEXT("T36Out"));
				FCirrovaControlGraphEdge& ExtraEdge = Bad.Edges.AddDefaulted_GetRef();
				ExtraEdge.StableId = 1002;
				ExtraEdge.SourceNode = 1;
				ExtraEdge.SourcePort = CirrovaControlGraph::PortOut;
				ExtraEdge.TargetNode = 3;
				ExtraEdge.TargetPort = CirrovaControlGraph::PortA;
				ExpectDocRejected(TEXT("component duplicate output channel"), Bad);
			}
			ExpectDocRejected(TEXT("component NaN parameter"), MakeConstantOutputDoc(FMath::Sqrt(-1.0f)));
			ExpectDocRejected(TEXT("component +Inf parameter"), MakeConstantOutputDoc(FMath::Exp(1000.0f)));

			FString SavedJson;
			FString SaveError;
			const bool bSaved = Component.TrySaveControlGraphJson(SavedJson, SaveError);
			AddCheck(bSaved && !SavedJson.IsEmpty(), TEXT("TrySaveControlGraphJson failed: ") + SaveError);
			if (!bSaved) { return; }

			FString LoadError;
			const bool bReloaded = Component.TryLoadControlGraphJson(SavedJson, LoadError);
			AddCheck(bReloaded, TEXT("TryLoadControlGraphJson failed to reload saved sensor graph: ") + LoadError);
			float ReloadedValue = 0.0f;
			const bool bReloadedGot = Component.GetControlOutput(T36SensorOutputId, ReloadedValue);
			AddCheck(bReloadedGot && FMath::IsFinite(ReloadedValue) && FMath::Abs(ReloadedValue - ExpectedOutput) <= 1e-2f,
				FString::Printf(TEXT("Reloaded sensor graph output unexpected (%d, %.4f)"),
					bReloadedGot ? 1 : 0, ReloadedValue));

			const auto ExpectJsonRejected = [&](const FString& Label, const FString& BadJson)
			{
				FString RejectError;
				const bool bLoaded = Component.TryLoadControlGraphJson(BadJson, RejectError);
				AddCheck(!bLoaded && !RejectError.IsEmpty(),
					Label + TEXT(": expected JSON rejection with a reason"));
				AddCheck(Component.HasControlGraph(),
					Label + TEXT(": rejected JSON cleared the accepted graph"));
				float Value = 0.0f;
				const bool bGot = Component.GetControlOutput(T36SensorOutputId, Value);
				AddCheck(bGot && FMath::IsFinite(Value) && FMath::Abs(Value - ExpectedOutput) <= 1e-2f,
					FString::Printf(TEXT("%s: rejected JSON changed sensor output (%d, %.4f)"),
						*Label, bGot ? 1 : 0, Value));
				AddCheck(!Component.GetLastControlGraphError().IsEmpty(),
					Label + TEXT(": rejection did not record the last control graph error"));
				++RejectedJsonCount;
			};

			{
				FString Bad = FString(TEXT("{\"unknown\":1,")) + SavedJson.Mid(1);
				ExpectJsonRejected(TEXT("unknown top-level JSON field"), Bad);
			}
			{
				FString Bad = SavedJson.Replace(TEXT("\"sensor\":\"T36Sensor\""), TEXT("\"sensor\":123"), ESearchCase::CaseSensitive);
				AddCheck(!Bad.Equals(SavedJson, ESearchCase::CaseSensitive),
					TEXT("Could not replace sensor with wrong type in JSON"));
				ExpectJsonRejected(TEXT("wrong-type sensor JSON field"), Bad);
			}
			{
				FString Bad = SavedJson.Replace(TEXT(",\"sensor\":\"T36Sensor\""), TEXT(""), ESearchCase::CaseSensitive);
				AddCheck(!Bad.Equals(SavedJson, ESearchCase::CaseSensitive),
					TEXT("Could not remove sensor field from JSON"));
				ExpectJsonRejected(TEXT("Sensor node missing sensor JSON field"), Bad);
			}
			{
				FString Bad = SavedJson.Replace(TEXT("\"channel\":\"T36Out\""),
					TEXT("\"channel\":\"T36Out\",\"sensor\":\"T36Sensor\""), ESearchCase::CaseSensitive);
				AddCheck(!Bad.Equals(SavedJson, ESearchCase::CaseSensitive),
					TEXT("Could not add stray sensor field to JSON"));
				ExpectJsonRejected(TEXT("non-Sensor JSON node with sensor field"), Bad);
			}
			{
				FString Bad = SavedJson.Replace(TEXT("\"channel\":\"T36Out\""),
					TEXT("\"channel\":\"T36Out\",\"transitions\":[{\"from\":0,\"to\":0,\"input\":0}]"), ESearchCase::CaseSensitive);
				AddCheck(!Bad.Equals(SavedJson, ESearchCase::CaseSensitive),
					TEXT("Could not add stray transitions field to JSON"));
				ExpectJsonRejected(TEXT("non-StateMachine JSON node with transitions"), Bad);
			}
			{
				FString FsmJson;
				FString FsmJsonError;
				const bool bFsmJson = MakeStateMachineDoc(2.0f, 0.0f, MakeTransitions1(0, 1, 0)).ToJson(FsmJson, FsmJsonError);
				AddCheck(bFsmJson && !FsmJson.IsEmpty(), TEXT("StateMachine JSON template failed: ") + FsmJsonError);
				if (bFsmJson)
				{
					FString Bad = FsmJson.Replace(TEXT("\"input\":0"), TEXT("\"input\":0.5"), ESearchCase::CaseSensitive);
					AddCheck(!Bad.Equals(FsmJson, ESearchCase::CaseSensitive),
						TEXT("Could not make fractional transition input JSON"));
					ExpectJsonRejected(TEXT("fractional transition input JSON"), Bad);

					Bad = FsmJson.Replace(TEXT("\"input\":0"), TEXT("\"input\":3"), ESearchCase::CaseSensitive);
					ExpectJsonRejected(TEXT("out-of-range transition input JSON"), Bad);

					Bad = FsmJson.Replace(TEXT(",\"input\":0"), TEXT(""), ESearchCase::CaseSensitive);
					ExpectJsonRejected(TEXT("transition missing input field JSON"), Bad);
				}
			}
			const FString Truncated = SavedJson.Left(SavedJson.Len() / 2);
			AddCheck(!Truncated.IsEmpty() && Truncated.Len() < SavedJson.Len(),
				TEXT("Truncated JSON template is not shorter than the original"));
			ExpectJsonRejected(TEXT("truncated control graph JSON"), Truncated);
			ExpectJsonRejected(TEXT("malformed control graph JSON"), FString(TEXT("{\"schema_version\":0,\"nodes\":[")));
		}

		bool CompileDocument(
			const FCirrovaControlGraphDocument& Doc,
			FCirrovaControlGraph& OutGraph,
			FString& OutError,
			const FString& Label)
		{
			FString ValidateError;
			if (!Doc.Validate(ValidateError))
			{
				AddCheck(false, Label + TEXT(": Validate failed: ") + ValidateError);
				return false;
			}
			if (!OutGraph.Compile(Doc, OutError))
			{
				AddCheck(false, Label + TEXT(": Compile failed: ") + OutError);
				return false;
			}
			return true;
		}

		void CheckOutput(
			const FString& Label,
			const FCirrovaControlGraph& Graph,
			const int64 OutputId,
			const float Expected,
			const float Tolerance)
		{
			float Value = 0.0f;
			const bool bGot = Graph.GetOutput(OutputId, Value);
			AddCheck(bGot && FMath::IsFinite(Value) && FMath::Abs(Value - Expected) <= Tolerance,
				FString::Printf(TEXT("%s: expected %.5f +/- %.5f, got %d %.5f"),
					*Label, Expected, Tolerance, bGot ? 1 : 0, Value));
		}

		void CheckGraphValue(
			const FString& Label,
			const FCirrovaControlGraphDocument& Doc,
			const int64 OutputId,
			const FCirrovaControlInputs& Inputs,
			const float DeltaTime,
			const int32 Steps,
			const float Expected,
			const float Tolerance)
		{
			FCirrovaControlGraph Graph;
			FString Error;
			if (!CompileDocument(Doc, Graph, Error, Label)) { return; }
			for (int32 Step = 0; Step < Steps; ++Step)
			{
				Graph.Evaluate(DeltaTime, Inputs);
			}
			CheckOutput(Label, Graph, OutputId, Expected, Tolerance);
		}

		void RunInputSequence(
			const FString& Label,
			const FCirrovaControlGraphDocument& Doc,
			const int64 OutputId,
			const FCirrovaControlInputs* Inputs,
			const float* Expected,
			const int32 Count,
			const float DeltaTime,
			const float Tolerance)
		{
			FCirrovaControlGraph Graph;
			FString Error;
			if (!CompileDocument(Doc, Graph, Error, Label)) { return; }
			for (int32 Index = 0; Index < Count; ++Index)
			{
				Graph.Evaluate(DeltaTime, Inputs[Index]);
				float Value = 0.0f;
				const bool bGot = Graph.GetOutput(OutputId, Value);
				if (!bGot || !FMath::IsFinite(Value) || FMath::Abs(Value - Expected[Index]) > Tolerance)
				{
					AddCheck(false, FString::Printf(TEXT("%s step %d: expected %.5f +/- %.5f, got %d %.5f"),
						*Label, Index, Expected[Index], Tolerance, bGot ? 1 : 0, Value));
				}
			}
		}

		void RunPureChecks()
		{
			CheckMathOps();
			CheckInputsAndSensors();
			CheckLogicOps();
			CheckControlOps();
			CheckStateMachine();
			CheckValidationAndJson();
			CheckMigration();
		}

		void CheckMathOps()
		{
			FCirrovaControlInputs Inputs;
			const float Dt = 0.1f;
			const float Tol = 1e-4f;

			CheckGraphValue(TEXT("Math.Subtract"),
				MakeMathBinaryConstDoc(FName(TEXT("Subtract")), 7.0f, 2.5f),
				T36PureOutputId, Inputs, Dt, 1, 4.5f, Tol);
			CheckGraphValue(TEXT("Math.Divide"),
				MakeMathBinaryConstDoc(FName(TEXT("Divide")), 7.0f, -2.0f),
				T36PureOutputId, Inputs, Dt, 1, -3.5f, Tol);
			CheckGraphValue(TEXT("Math.Divide zero denominator"),
				MakeMathBinaryConstDoc(FName(TEXT("Divide")), 7.0f, 0.0f),
				T36PureOutputId, Inputs, Dt, 1, 0.0f, Tol);
			CheckGraphValue(TEXT("Math.Divide near-zero denominator"),
				MakeMathBinaryConstDoc(FName(TEXT("Divide")), 7.0f, 1e-7f),
				T36PureOutputId, Inputs, Dt, 1, 0.0f, Tol);
			CheckGraphValue(TEXT("Math.Min"),
				MakeMathBinaryConstDoc(FName(TEXT("Min")), 7.0f, 2.5f),
				T36PureOutputId, Inputs, Dt, 1, 2.5f, Tol);
			CheckGraphValue(TEXT("Math.Max"),
				MakeMathBinaryConstDoc(FName(TEXT("Max")), 7.0f, 2.5f),
				T36PureOutputId, Inputs, Dt, 1, 7.0f, Tol);
			CheckGraphValue(TEXT("Math.Abs"),
				MakeMathUnaryConstDoc(FName(TEXT("Abs")), -3.25f),
				T36PureOutputId, Inputs, Dt, 1, 3.25f, Tol);
			CheckGraphValue(TEXT("Math.Sin"),
				MakeMathUnaryConstDoc(FName(TEXT("Sin")), 0.5f),
				T36PureOutputId, Inputs, Dt, 1, FMath::Sin(0.5f), 1e-5f);
			CheckGraphValue(TEXT("Math.Cos"),
				MakeMathUnaryConstDoc(FName(TEXT("Cos")), 0.5f),
				T36PureOutputId, Inputs, Dt, 1, FMath::Cos(0.5f), 1e-5f);

			TMap<FName, float> RemapParams;
			RemapParams.Add(FName(TEXT("InMin")), 0.0f);
			RemapParams.Add(FName(TEXT("InMax")), 10.0f);
			RemapParams.Add(FName(TEXT("OutMin")), 0.0f);
			RemapParams.Add(FName(TEXT("OutMax")), 1.0f);
			CheckGraphValue(TEXT("Math.Remap clamp high"),
				MakeMathUnaryConstDoc(FName(TEXT("Remap")), 15.0f, RemapParams),
				T36PureOutputId, Inputs, Dt, 1, 1.0f, Tol);
			CheckGraphValue(TEXT("Math.Remap clamp low"),
				MakeMathUnaryConstDoc(FName(TEXT("Remap")), -5.0f, RemapParams),
				T36PureOutputId, Inputs, Dt, 1, 0.0f, Tol);
			CheckGraphValue(TEXT("Math.Remap linear"),
				MakeMathUnaryConstDoc(FName(TEXT("Remap")), 5.0f, RemapParams),
				T36PureOutputId, Inputs, Dt, 1, 0.5f, Tol);
			CheckGraphValue(TEXT("Math.Remap default identity"),
				MakeMathUnaryConstDoc(FName(TEXT("Remap")), 0.25f),
				T36PureOutputId, Inputs, Dt, 1, 0.25f, Tol);

			TMap<FName, float> CurveParams;
			CurveParams.Add(FName(TEXT("Count")), 3.0f);
			CurveParams.Add(FName(TEXT("X0")), 0.0f);
			CurveParams.Add(FName(TEXT("Y0")), 0.0f);
			CurveParams.Add(FName(TEXT("X1")), 5.0f);
			CurveParams.Add(FName(TEXT("Y1")), 10.0f);
			CurveParams.Add(FName(TEXT("X2")), 10.0f);
			CurveParams.Add(FName(TEXT("Y2")), 0.0f);
			CheckGraphValue(TEXT("Math.Curve segment 1"),
				MakeMathUnaryConstDoc(FName(TEXT("Curve")), 2.5f, CurveParams),
				T36PureOutputId, Inputs, Dt, 1, 5.0f, Tol);
			CheckGraphValue(TEXT("Math.Curve segment 2"),
				MakeMathUnaryConstDoc(FName(TEXT("Curve")), 7.5f, CurveParams),
				T36PureOutputId, Inputs, Dt, 1, 5.0f, Tol);
			CheckGraphValue(TEXT("Math.Curve clamp right"),
				MakeMathUnaryConstDoc(FName(TEXT("Curve")), 15.0f, CurveParams),
				T36PureOutputId, Inputs, Dt, 1, 0.0f, Tol);
			CheckGraphValue(TEXT("Math.Curve clamp left"),
				MakeMathUnaryConstDoc(FName(TEXT("Curve")), -1.0f, CurveParams),
				T36PureOutputId, Inputs, Dt, 1, 0.0f, Tol);
		}

		void CheckInputsAndSensors()
		{
			FCirrovaControlInputs Inputs;
			Inputs.WheelSpeed = 1.25f;
			Inputs.SlipRatio = 0.3f;
			Inputs.SlipAngle = 7.5f;

			FCirrovaControlGraph WheelGraph;
			FString Error;
			if (CompileDocument(MakeWheelGraphDocument(), WheelGraph, Error, TEXT("Inputs wheel/slip/angle")))
			{
				WheelGraph.Evaluate(0.1f, Inputs);
				CheckOutput(TEXT("Input.WheelSpeed"), WheelGraph, T36WheelOutputId, 1.25f, 1e-5f);
				CheckOutput(TEXT("Input.SlipRatio"), WheelGraph, T36SlipOutputId, 0.3f, 1e-5f);
				CheckOutput(TEXT("Input.SlipAngle"), WheelGraph, T36SlipAngleOutputId, 7.5f, 1e-5f);
			}

			TMap<FName, float> Sensors;
			Sensors.Add(FName(TEXT("MySensor")), 0.6f);
			Sensors.Add(FName(TEXT("BadSensor")), FMath::Sqrt(-1.0f));
			Sensors.Add(FName(TEXT("InfSensor")), FMath::Exp(1000.0f));

			FGraphBuilder Builder;
			Builder.Sensor(1, FName(TEXT("MySensor")));
			Builder.Sensor(2, FName(TEXT("Missing")));
			Builder.Sensor(3, FName(TEXT("BadSensor")));
			Builder.Sensor(4, FName(TEXT("InfSensor")));
			Builder.Output(11, FName(TEXT("T36S1")));
			Builder.Output(12, FName(TEXT("T36S2")));
			Builder.Output(13, FName(TEXT("T36S3")));
			Builder.Output(14, FName(TEXT("T36S4")));
			Builder.Edge(1, 11, CirrovaControlGraph::PortA);
			Builder.Edge(2, 12, CirrovaControlGraph::PortA);
			Builder.Edge(3, 13, CirrovaControlGraph::PortA);
			Builder.Edge(4, 14, CirrovaControlGraph::PortA);

			FCirrovaControlGraph SensorGraph;
			if (CompileDocument(Builder.Doc, SensorGraph, Error, TEXT("Input sensor nodes")))
			{
				FCirrovaControlInputs SensorInputs;
				SensorInputs.Sensors = &Sensors;
				SensorGraph.Evaluate(0.1f, SensorInputs);
				CheckOutput(TEXT("Input.Sensor present"), SensorGraph, 11, 0.6f, 1e-5f);
				CheckOutput(TEXT("Input.Sensor missing"), SensorGraph, 12, 0.0f, 1e-5f);
				CheckOutput(TEXT("Input.Sensor NaN"), SensorGraph, 13, 0.0f, 1e-5f);
				CheckOutput(TEXT("Input.Sensor Inf"), SensorGraph, 14, 0.0f, 1e-5f);

				SensorInputs.Sensors = nullptr;
				SensorGraph.Evaluate(0.1f, SensorInputs);
				CheckOutput(TEXT("Input.Sensor null map present"), SensorGraph, 11, 0.0f, 1e-5f);
				CheckOutput(TEXT("Input.Sensor null map missing"), SensorGraph, 12, 0.0f, 1e-5f);
			}
		}

		void CheckLogicOps()
		{
			{
				const float Values[7] = {0.5f, 0.9f, 0.5f, 0.2f, 0.25f, 0.8f, 0.2f};
				FCirrovaControlInputs Inputs[7];
				for (int32 Index = 0; Index < 7; ++Index) { Inputs[Index].Throttle = Values[Index]; }
				const float Expected[7] = {0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f};
				RunInputSequence(TEXT("Logic.Hysteresis"),
					MakeUnaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Hysteresis")),
						MakeParams2(TEXT("Low"), 0.2f, TEXT("High"), 0.8f)),
					T36PureOutputId, Inputs, Expected, 7, 0.1f, 1e-4f);
			}
			{
				const float SetValues[8] = {0.0f, 1.0f, 0.0f, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f};
				const float ResetValues[8] = {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f};
				FCirrovaControlInputs Inputs[8];
				for (int32 Index = 0; Index < 8; ++Index)
				{
					Inputs[Index].Throttle = SetValues[Index];
					Inputs[Index].Steer = ResetValues[Index];
				}
				const float Expected[8] = {0.0f, 1.0f, 1.0f, 1.0f, 0.0f, 1.0f, 0.0f, 0.0f};
				RunInputSequence(TEXT("Logic.Latch"),
					MakeBinaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Latch")), EmptyParams()),
					T36PureOutputId, Inputs, Expected, 8, 0.1f, 1e-4f);
			}
			{
				const float Values[9] = {1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f};
				FCirrovaControlInputs Inputs[9];
				for (int32 Index = 0; Index < 9; ++Index) { Inputs[Index].Throttle = Values[Index]; }
				const float Expected[9] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
				RunInputSequence(TEXT("Logic.Timer"),
					MakeUnaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Timer")),
						MakeParams1(TEXT("Duration"), 0.35f)),
					T36PureOutputId, Inputs, Expected, 9, 0.1f, 1e-4f);
			}
			{
				const float SetValues[10] = {0.0f, 1.0f, 1.0f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f};
				FCirrovaControlInputs Inputs[10];
				for (int32 Index = 0; Index < 10; ++Index) { Inputs[Index].Throttle = SetValues[Index]; }
				Inputs[8].Steer = 1.0f;
				const float Expected[10] = {1.0f, 2.0f, 2.0f, 2.0f, 3.0f, 3.0f, 3.0f, 3.0f, 1.0f, 1.0f};
				RunInputSequence(TEXT("Logic.Counter"),
					MakeBinaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Counter")),
						MakeParams3(TEXT("Min"), 0.0f, TEXT("Max"), 3.0f, TEXT("Initial"), 1.0f)),
					T36PureOutputId, Inputs, Expected, 10, 0.1f, 1e-4f);
			}
			{
				const float Values[9] = {0.0f, 1.0f, 1.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 1.0f};
				FCirrovaControlInputs Inputs[9];
				for (int32 Index = 0; Index < 9; ++Index) { Inputs[Index].Throttle = Values[Index]; }
				const float Expected[9] = {0.0f, 1.0f, 1.0f, 1.0f, 2.0f, 2.0f, 0.0f, 0.0f, 1.0f};
				RunInputSequence(TEXT("Logic.Sequencer"),
					MakeUnaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Sequencer")),
						MakeParams1(TEXT("Steps"), 3.0f)),
					T36PureOutputId, Inputs, Expected, 9, 0.1f, 1e-4f);
			}
			{
				FCirrovaControlInputs AndInputs[2];
				AndInputs[0].Throttle = 0.8f; AndInputs[0].Steer = 0.2f;
				AndInputs[1].Throttle = 0.8f; AndInputs[1].Steer = 0.8f;
				const float AndExpected[2] = {0.0f, 1.0f};
				RunInputSequence(TEXT("Logic.And"),
					MakeBinaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("And")), EmptyParams()),
					T36PureOutputId, AndInputs, AndExpected, 2, 0.1f, 1e-4f);

				FCirrovaControlInputs OrInputs[2];
				OrInputs[0].Throttle = 0.2f; OrInputs[0].Steer = 0.2f;
				OrInputs[1].Throttle = 0.8f; OrInputs[1].Steer = 0.2f;
				const float OrExpected[2] = {0.0f, 1.0f};
				RunInputSequence(TEXT("Logic.Or"),
					MakeBinaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Or")), EmptyParams()),
					T36PureOutputId, OrInputs, OrExpected, 2, 0.1f, 1e-4f);

				FCirrovaControlInputs NotInputs[2];
				NotInputs[0].Throttle = 0.8f;
				NotInputs[1].Throttle = 0.2f;
				const float NotExpected[2] = {0.0f, 1.0f};
				RunInputSequence(TEXT("Logic.Not"),
					MakeUnaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Not")), EmptyParams()),
					T36PureOutputId, NotInputs, NotExpected, 2, 0.1f, 1e-4f);

				FCirrovaControlInputs CompareInputs[2];
				CompareInputs[0].Throttle = 2.0f; CompareInputs[0].Steer = 1.0f;
				CompareInputs[1].Throttle = 1.0f; CompareInputs[1].Steer = 2.0f;
				const float CompareExpected[2] = {1.0f, 0.0f};
				RunInputSequence(TEXT("Logic.Compare"),
					MakeBinaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Compare")), EmptyParams()),
					T36PureOutputId, CompareInputs, CompareExpected, 2, 0.1f, 1e-4f);

				FCirrovaControlInputs SelectInputs[2];
				SelectInputs[0].Throttle = 0.8f; SelectInputs[0].Steer = 0.25f; SelectInputs[0].Brake = 0.75f;
				SelectInputs[1].Throttle = 0.2f; SelectInputs[1].Steer = 0.25f; SelectInputs[1].Brake = 0.75f;
				const float SelectExpected[2] = {0.25f, 0.75f};
				RunInputSequence(TEXT("Logic.Select"),
					MakeTernaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Select")), EmptyParams()),
					T36PureOutputId, SelectInputs, SelectExpected, 2, 0.1f, 1e-4f);
			}
		}

		void CheckControlOps()
		{
			{
				FCirrovaControlInputs Inputs[3];
				Inputs[0].Throttle = 1.0f;
				Inputs[1].Throttle = 1.0f;
				Inputs[2].Throttle = -1.0f;
				const float Expected[3] = {0.2f, 0.4f, 0.3f};
				RunInputSequence(TEXT("Control.RateLimit"),
					MakeUnaryInputDoc(CirrovaControlGraph::TypeControl, FName(TEXT("RateLimit")),
						MakeParams2(TEXT("RiseRate"), 2.0f, TEXT("FallRate"), 1.0f)),
					T36PureOutputId, Inputs, Expected, 3, 0.1f, 1e-4f);
			}
			{
				const FCirrovaControlGraphDocument FilterDoc = MakeUnaryInputDoc(
					CirrovaControlGraph::TypeControl, FName(TEXT("Filter")),
					MakeParams1(TEXT("TimeConstant"), 0.1f));
				FCirrovaControlGraph FilterGraph;
				FString Error;
				if (CompileDocument(FilterDoc, FilterGraph, Error, TEXT("Control.Filter")))
				{
					FCirrovaControlInputs StepInput;
					StepInput.Throttle = 1.0f;
					const float Expected[3] = {0.5f, 0.75f, 0.875f};
					for (int32 Index = 0; Index < 3; ++Index)
					{
						FilterGraph.Evaluate(0.1f, StepInput);
						CheckOutput(FString::Printf(TEXT("Control.Filter step %d"), Index),
							FilterGraph, T36PureOutputId, Expected[Index], 1e-4f);
					}
					for (int32 Step = 3; Step < 40; ++Step) { FilterGraph.Evaluate(0.1f, StepInput); }
					CheckOutput(TEXT("Control.Filter settles finite"), FilterGraph, T36PureOutputId, 1.0f, 1e-3f);
				}
			}
			{
				FCirrovaControlGraph OverflowGraph;
				FString Error;
				if (CompileDocument(MakeOverflowFilterDoc(), OverflowGraph, Error, TEXT("Control.Filter overflow recovery")))
				{
					FCirrovaControlInputs On;
					On.Throttle = 1.0f;
					FCirrovaControlInputs Off;
					OverflowGraph.Evaluate(1.0f, On);
					OverflowGraph.Evaluate(1.0f, Off);
					OverflowGraph.Evaluate(1.0f, Off);
					float Value = 0.0f;
					const bool bGot = OverflowGraph.GetOutput(T36OverflowOutputId, Value);
					AddCheck(bGot && FMath::IsFinite(Value) && Value < -1.0e38f,
						FString::Printf(TEXT("Control.Filter did not recover after overflow (got %d %.6g)"),
							bGot ? 1 : 0, Value));
				}
			}
			{
				const FCirrovaControlGraphDocument MemoryDoc = MakeFeedbackDoc(true);
				FCirrovaControlGraph MemoryGraph;
				FString Error;
				if (CompileDocument(MemoryDoc, MemoryGraph, Error, TEXT("Control.Memory feedback")))
				{
					FCirrovaControlInputs Inputs;
					for (int32 Step = 0; Step < 40; ++Step) { MemoryGraph.Evaluate(0.1f, Inputs); }
					CheckOutput(TEXT("Control.Memory feedback converges"), MemoryGraph, 7, 0.8f, 0.01f);
				}
			}
			{
				const FCirrovaControlGraphDocument DelayDoc = MakeFeedbackDoc(false);
				FCirrovaControlGraph DelayGraph;
				FString Error;
				if (CompileDocument(DelayDoc, DelayGraph, Error, TEXT("Control.Delay feedback")))
				{
					FCirrovaControlInputs Inputs;
					for (int32 Step = 0; Step < 40; ++Step) { DelayGraph.Evaluate(0.1f, Inputs); }
					CheckOutput(TEXT("Control.Delay feedback converges"), DelayGraph, 7, 0.8f, 0.01f);
				}
			}
			{
				const FCirrovaControlGraphDocument CycleDoc = MakeCycleDoc();
				FString ValidateError;
				const bool bCycleValid = CycleDoc.Validate(ValidateError);
				AddCheck(bCycleValid,
					TEXT("Cycle document should pass structural validation: ") + ValidateError);
				FCirrovaControlGraph CycleGraph;
				FString CompileError;
				const bool bCompiled = CycleGraph.Compile(CycleDoc, CompileError);
				AddCheck(!bCompiled, TEXT("Feedback cycle without Delay/Memory was compiled"));
				AddCheck(!CompileError.IsEmpty(), TEXT("Cycle rejection produced no error text"));
				AddCheck(CompileError.Contains(TEXT("Delay"))
						|| CompileError.Contains(TEXT("Memory"))
						|| CompileError.Contains(TEXT("环"))
						|| CompileError.Contains(TEXT("cycle"))
						|| CompileError.Contains(TEXT("Cycle")),
					FString::Printf(TEXT("Cycle rejection error lacks Delay/Memory/cycle diagnostics: %s"), *CompileError));
				AddCheck(!CycleGraph.IsCompiled(), TEXT("Rejected cycle left graph compiled"));
			}
		}

		void CheckStateMachine()
		{
			const TArray<FCirrovaControlGraphTransition> Transitions = MakeTransitions3(
				MakeTransition(1, 2, 0),
				MakeTransition(1, 0, 0),
				MakeTransition(2, 0, 1));

			const float A[6] = {0.0f, 1.0f, 1.0f, 0.0f, 1.0f, 0.0f};
			const float B[6] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f};
			const float C[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
			FCirrovaControlInputs Inputs[6];
			for (int32 Index = 0; Index < 6; ++Index)
			{
				Inputs[Index].Throttle = A[Index];
				Inputs[Index].Steer = B[Index];
				Inputs[Index].Brake = C[Index];
			}
			const float Expected[6] = {1.0f, 2.0f, 2.0f, 0.0f, 0.0f, 0.0f};
			RunInputSequence(TEXT("StateMachine priority/events"),
				MakeStateMachineDoc(3.0f, 1.0f, Transitions),
				T36FsmOutputId, Inputs, Expected, 6, 0.1f, 1e-4f);
		}

		void CheckValidationAndJson()
		{
			int32 InvalidCases = 0;
			const auto ExpectInvalid = [&](const FString& Label, const FCirrovaControlGraphDocument& Doc)
			{
				FString ValidateError;
				AddCheck(!Doc.Validate(ValidateError) && !ValidateError.IsEmpty(),
					Label + TEXT(": expected Validate rejection with a reason"));
				FCirrovaControlGraph Graph;
				FString CompileError;
				AddCheck(!Graph.Compile(Doc, CompileError) && !CompileError.IsEmpty(),
					Label + TEXT(": expected Compile rejection with a reason"));
				++InvalidCases;
			};

			const FCirrovaControlGraphDocument Rich = MakeRichDocument();
			FString Error;
			const bool bRichValid = Rich.Validate(Error);
			AddCheck(bRichValid, TEXT("Rich document failed Validate: ") + Error);
			FString Json;
			Error.Reset();
			const bool bToJson = Rich.ToJson(Json, Error);
			AddCheck(bToJson && !Json.IsEmpty(), TEXT("Rich document ToJson failed: ") + Error);
			if (bToJson)
			{
				AddCheck(Json.Contains(TEXT("\"sensor\"")), TEXT("Rich document JSON lacks sensor field"));
				AddCheck(Json.Contains(TEXT("\"transitions\"")), TEXT("Rich document JSON lacks transitions field"));
				FCirrovaControlGraphDocument Parsed;
				FString ParseError;
				const bool bFromJson = FCirrovaControlGraphDocument::FromJson(Json, Parsed, ParseError);
				AddCheck(bFromJson, TEXT("Rich document FromJson failed: ") + ParseError);
				if (bFromJson)
				{
					FString ValidateError;
					const bool bParsedValid = Parsed.Validate(ValidateError);
					AddCheck(bParsedValid, TEXT("Parsed rich document failed Validate: ") + ValidateError);
					FString Json2;
					FString Error2;
					const bool bToJson2 = Parsed.ToJson(Json2, Error2);
					AddCheck(bToJson2, TEXT("Parsed rich document ToJson failed: ") + Error2);
					if (bToJson2)
					{
						AddCheck(Json2.Equals(Json, ESearchCase::CaseSensitive),
							TEXT("Rich control graph JSON roundtrip changed the document"));
					}
				}
			}

			const FCirrovaControlGraphDocument OldStyle = MakeOldStyleDocument();
			FString OldError;
			const bool bOldValid = OldStyle.Validate(OldError);
			AddCheck(bOldValid, TEXT("Old-style document failed Validate: ") + OldError);
			FString OldJson;
			OldError.Reset();
			const bool bOldJson = OldStyle.ToJson(OldJson, OldError);
			AddCheck(bOldJson && !OldJson.IsEmpty(), TEXT("Old-style document ToJson failed: ") + OldError);
			if (bOldJson)
			{
				AddCheck(!OldJson.Contains(TEXT("\"sensor\"")), TEXT("Old-style JSON unexpectedly contains sensor"));
				AddCheck(!OldJson.Contains(TEXT("\"transitions\"")), TEXT("Old-style JSON unexpectedly contains transitions"));
			}

			// Curve 参数非法。
			{
				TMap<FName, float> Params;
				Params.Add(FName(TEXT("Count")), 3.0f);
				Params.Add(FName(TEXT("X0")), 0.0f);
				Params.Add(FName(TEXT("X1")), 0.0f);
				Params.Add(FName(TEXT("X2")), 1.0f);
				ExpectInvalid(TEXT("Curve X non-increasing"),
					MakeMathUnaryConstDoc(FName(TEXT("Curve")), 0.5f, Params));
			}
			ExpectInvalid(TEXT("Curve Count non-integer"),
				MakeMathUnaryConstDoc(FName(TEXT("Curve")), 0.5f, MakeParams1(TEXT("Count"), 2.5f)));
			ExpectInvalid(TEXT("Curve Count below range"),
				MakeMathUnaryConstDoc(FName(TEXT("Curve")), 0.5f, MakeParams1(TEXT("Count"), 1.0f)));
			ExpectInvalid(TEXT("Curve Count above range"),
				MakeMathUnaryConstDoc(FName(TEXT("Curve")), 0.5f, MakeParams1(TEXT("Count"), 8.0f)));
			ExpectInvalid(TEXT("Remap InMin >= InMax"),
				MakeMathUnaryConstDoc(FName(TEXT("Remap")), 0.5f,
					MakeParams2(TEXT("InMin"), 1.0f, TEXT("InMax"), 1.0f)));

			// Sensor 节点规则。
			{
				FGraphBuilder Builder;
				Builder.Node(1, CirrovaControlGraph::TypeInput, FName(TEXT("Sensor")));
				Builder.Output(2, FName(TEXT("T36BadSensor")));
				Builder.Edge(1, 2, CirrovaControlGraph::PortA);
				ExpectInvalid(TEXT("Sensor node without sensor name"), MoveTemp(Builder.Doc));
			}
			{
				FGraphBuilder Builder;
				Builder.Constant(1, 0.5f).Sensor = FName(TEXT("StraySensor"));
				Builder.Output(2, FName(TEXT("T36StraySensor")));
				Builder.Edge(1, 2, CirrovaControlGraph::PortA);
				ExpectInvalid(TEXT("non-Sensor node with sensor"), MoveTemp(Builder.Doc));
			}

			// StateMachine 规则。
			{
				FGraphBuilder Builder;
				Builder.Constant(1, 0.5f).Transitions.Add(MakeTransition(0, 1, 0));
				Builder.Output(2, FName(TEXT("T36StrayTransition")));
				Builder.Edge(1, 2, CirrovaControlGraph::PortA);
				ExpectInvalid(TEXT("non-StateMachine with transitions"), MoveTemp(Builder.Doc));
			}
			ExpectInvalid(TEXT("StateMachine transition From out of range"),
				MakeStateMachineDoc(2.0f, 0.0f, MakeTransitions1(2, 1, 0)));
			ExpectInvalid(TEXT("StateMachine transition To out of range"),
				MakeStateMachineDoc(2.0f, 0.0f, MakeTransitions1(0, 2, 0)));
			ExpectInvalid(TEXT("StateMachine transition Input out of range"),
				MakeStateMachineDoc(2.0f, 0.0f, MakeTransitions1(0, 1, 3)));
			ExpectInvalid(TEXT("StateMachine InitialState >= States"),
				MakeStateMachineDoc(2.0f, 2.0f, MakeTransitions1(1, 0, 0)));
			ExpectInvalid(TEXT("StateMachine States below range"),
				MakeStateMachineDoc(0.0f, 0.0f, MakeTransitions1(0, 0, 0)));
			ExpectInvalid(TEXT("StateMachine States above range"),
				MakeStateMachineDoc(9.0f, 0.0f, MakeTransitions1(0, 0, 0)));
			ExpectInvalid(TEXT("StateMachine States non-integer"),
				MakeStateMachineDoc(2.5f, 1.0f, MakeTransitions1(1, 0, 0)));

			// 其他参数范围。
			ExpectInvalid(TEXT("Hysteresis Low >= High"),
				MakeUnaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Hysteresis")),
					MakeParams2(TEXT("Low"), 1.0f, TEXT("High"), 1.0f)));
			ExpectInvalid(TEXT("Filter TimeConstant <= 0"),
				MakeUnaryInputDoc(CirrovaControlGraph::TypeControl, FName(TEXT("Filter")),
					MakeParams1(TEXT("TimeConstant"), 0.0f)));
			ExpectInvalid(TEXT("Counter Initial outside [Min, Max]"),
				MakeBinaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Counter")),
					MakeParams3(TEXT("Min"), 0.0f, TEXT("Max"), 3.0f, TEXT("Initial"), 4.0f)));
			ExpectInvalid(TEXT("Counter Min > Max"),
				MakeBinaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Counter")),
					MakeParams3(TEXT("Min"), 5.0f, TEXT("Max"), 3.0f, TEXT("Initial"), 3.0f)));
			ExpectInvalid(TEXT("Sequencer Steps below range"),
				MakeUnaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Sequencer")),
					MakeParams1(TEXT("Steps"), 0.0f)));
			ExpectInvalid(TEXT("Sequencer Steps above range"),
				MakeUnaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Sequencer")),
					MakeParams1(TEXT("Steps"), 17.0f)));
			ExpectInvalid(TEXT("Sequencer Steps non-integer"),
				MakeUnaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Sequencer")),
					MakeParams1(TEXT("Steps"), 2.5f)));
			ExpectInvalid(TEXT("Timer Duration negative"),
				MakeUnaryInputDoc(CirrovaControlGraph::TypeLogic, FName(TEXT("Timer")),
					MakeParams1(TEXT("Duration"), -1.0f)));
			ExpectInvalid(TEXT("Constant NaN"), MakeConstantOutputDoc(FMath::Sqrt(-1.0f)));
			ExpectInvalid(TEXT("Constant +Inf"), MakeConstantOutputDoc(FMath::Exp(1000.0f)));
			{
				FCirrovaControlGraphDocument Bad = MakeOldStyleDocument();
				Bad.Nodes[0].Operation = FName(TEXT("Bogus"));
				ExpectInvalid(TEXT("Unknown operation"), Bad);
			}
			{
				FCirrovaControlGraphDocument Bad = MakeOldStyleDocument();
				Bad.Edges[0].TargetNode = 99999;
				ExpectInvalid(TEXT("Dangling edge endpoint"), Bad);
			}
			{
				FCirrovaControlGraphDocument Bad = MakeOldStyleDocument();
				Bad.Nodes[1].StableId = Bad.Nodes[0].StableId;
				ExpectInvalid(TEXT("Duplicate node StableId"), Bad);
			}
			{
				FCirrovaControlGraphDocument Bad = MakeOldStyleDocument();
				FCirrovaControlGraphNode& DuplicateOutput = Bad.Nodes.AddDefaulted_GetRef();
				DuplicateOutput.StableId = 4;
				DuplicateOutput.Type = CirrovaControlGraph::TypeOutput;
				DuplicateOutput.Operation = FName(TEXT("Channel"));
				DuplicateOutput.Channel = FName(TEXT("T36Old"));
				FCirrovaControlGraphEdge& ExtraEdge = Bad.Edges.AddDefaulted_GetRef();
				ExtraEdge.StableId = 1003;
				ExtraEdge.SourceNode = 2;
				ExtraEdge.SourcePort = CirrovaControlGraph::PortOut;
				ExtraEdge.TargetNode = 4;
				ExtraEdge.TargetPort = CirrovaControlGraph::PortA;
				ExpectInvalid(TEXT("Duplicate output channel"), Bad);
			}

			AddMetric(TEXT("invalid_document_cases"), InvalidCases);
		}

		void CheckMigration()
		{
			{
				FCirrovaControlInputs On;
				On.Throttle = 1.0f;
				FCirrovaControlInputs Off;
				const float Dt = 0.1f;

				const FCirrovaControlGraphDocument OldDoc = MakeFilterMigrationDoc(0.1f);
				FCirrovaControlGraph OldGraph;
				FString Error;
				if (CompileDocument(OldDoc, OldGraph, Error, TEXT("Filter old")))
				{
					for (int32 Step = 0; Step < 3; ++Step) { OldGraph.Evaluate(Dt, On); }
					CheckOutput(TEXT("Filter old evolved"), OldGraph, 3, 0.875f, 1e-4f);

					const FCirrovaControlGraphDocument SameDoc = MakeFilterMigrationDoc(0.1f);
					FCirrovaControlGraph SameGraph;
					if (CompileDocument(SameDoc, SameGraph, Error, TEXT("Filter same")))
					{
						SameGraph.MigrateStateFrom(OldGraph);
						CheckOutput(TEXT("Filter state migration preserves output"), SameGraph, 3, 0.875f, 1e-4f);
						SameGraph.Evaluate(Dt, On);
						CheckOutput(TEXT("Filter same TimeConstant preserves state"), SameGraph, 3, 0.9375f, 1e-4f);
					}

					const FCirrovaControlGraphDocument ResetDoc = MakeFilterMigrationDoc(0.2f);
					FCirrovaControlGraph ResetGraph;
					if (CompileDocument(ResetDoc, ResetGraph, Error, TEXT("Filter changed")))
					{
						ResetGraph.MigrateStateFrom(OldGraph);
						ResetGraph.Evaluate(Dt, Off);
						CheckOutput(TEXT("Filter TimeConstant change resets state"), ResetGraph, 3, 0.0f, 1e-4f);
					}
				}
			}
			{
				FCirrovaControlInputs On;
				On.Throttle = 1.0f;
				FCirrovaControlInputs Off;
				const float Dt = 0.1f;

				const FCirrovaControlGraphDocument OldDoc = MakeCounterMigrationDoc(3.0f, 1.0f);
				FCirrovaControlGraph OldGraph;
				FString Error;
				if (CompileDocument(OldDoc, OldGraph, Error, TEXT("Counter old")))
				{
					OldGraph.Evaluate(Dt, On);
					OldGraph.Evaluate(Dt, On);
					CheckOutput(TEXT("Counter old evolved"), OldGraph, 4, 2.0f, 1e-4f);

					const FCirrovaControlGraphDocument SameDoc = MakeCounterMigrationDoc(3.0f, 1.0f);
					FCirrovaControlGraph SameGraph;
					if (CompileDocument(SameDoc, SameGraph, Error, TEXT("Counter same")))
					{
						SameGraph.MigrateStateFrom(OldGraph);
						SameGraph.Evaluate(Dt, Off);
						CheckOutput(TEXT("Counter same config preserves count"), SameGraph, 4, 2.0f, 1e-4f);
					}

					const FCirrovaControlGraphDocument ResetDoc = MakeCounterMigrationDoc(5.0f, 3.0f);
					FCirrovaControlGraph ResetGraph;
					if (CompileDocument(ResetDoc, ResetGraph, Error, TEXT("Counter changed")))
					{
						ResetGraph.MigrateStateFrom(OldGraph);
						ResetGraph.Evaluate(Dt, Off);
						CheckOutput(TEXT("Counter changed Max/Initial resets to new Initial"), ResetGraph, 4, 3.0f, 1e-4f);
					}
				}
			}
			{
				FCirrovaControlInputs Off;
				FCirrovaControlInputs EventA;
				EventA.Throttle = 1.0f;
				const float Dt = 0.1f;
				const TArray<FCirrovaControlGraphTransition> OldTransitions = MakeTransitions3(
					MakeTransition(1, 2, 0),
					MakeTransition(1, 0, 0),
					MakeTransition(2, 0, 1));

				const FCirrovaControlGraphDocument OldDoc = MakeFsmMigrationDoc(OldTransitions);
				FCirrovaControlGraph OldGraph;
				FString Error;
				if (CompileDocument(OldDoc, OldGraph, Error, TEXT("FSM old")))
				{
					OldGraph.Evaluate(Dt, Off);
					CheckOutput(TEXT("FSM old initial"), OldGraph, 5, 1.0f, 1e-4f);
					OldGraph.Evaluate(Dt, EventA);
					CheckOutput(TEXT("FSM old moved"), OldGraph, 5, 2.0f, 1e-4f);

					const FCirrovaControlGraphDocument SameDoc = MakeFsmMigrationDoc(OldTransitions);
					FCirrovaControlGraph SameGraph;
					if (CompileDocument(SameDoc, SameGraph, Error, TEXT("FSM same")))
					{
						SameGraph.MigrateStateFrom(OldGraph);
						SameGraph.Evaluate(Dt, Off);
						CheckOutput(TEXT("FSM same transitions preserves state"), SameGraph, 5, 2.0f, 1e-4f);
					}

					const TArray<FCirrovaControlGraphTransition> ChangedTransitions = MakeTransitions2(
						MakeTransition(1, 2, 0),
						MakeTransition(2, 0, 1));
					const FCirrovaControlGraphDocument ChangedDoc = MakeFsmMigrationDoc(ChangedTransitions);
					FCirrovaControlGraph ChangedGraph;
					if (CompileDocument(ChangedDoc, ChangedGraph, Error, TEXT("FSM changed")))
					{
						ChangedGraph.MigrateStateFrom(OldGraph);
						ChangedGraph.Evaluate(Dt, Off);
						CheckOutput(TEXT("FSM changed transitions resets to InitialState"), ChangedGraph, 5, 1.0f, 1e-4f);
					}
				}
			}
			{
				FCirrovaControlInputs High;
				High.Throttle = 0.9f;
				FCirrovaControlInputs Mid;
				Mid.Throttle = 0.5f;
				const float Dt = 0.1f;

				const FCirrovaControlGraphDocument OldDoc = MakeHysteresisMigrationDoc(0.2f, 0.8f);
				FCirrovaControlGraph OldGraph;
				FString Error;
				if (CompileDocument(OldDoc, OldGraph, Error, TEXT("Hysteresis old")))
				{
					OldGraph.Evaluate(Dt, High);
					CheckOutput(TEXT("Hysteresis old rose"), OldGraph, 3, 1.0f, 1e-4f);

					const FCirrovaControlGraphDocument SameDoc = MakeHysteresisMigrationDoc(0.2f, 0.8f);
					FCirrovaControlGraph SameGraph;
					if (CompileDocument(SameDoc, SameGraph, Error, TEXT("Hysteresis same")))
					{
						SameGraph.MigrateStateFrom(OldGraph);
						SameGraph.Evaluate(Dt, Mid);
						CheckOutput(TEXT("Hysteresis same thresholds preserves state"), SameGraph, 3, 1.0f, 1e-4f);
					}

					const FCirrovaControlGraphDocument ChangedDoc = MakeHysteresisMigrationDoc(0.1f, 0.6f);
					FCirrovaControlGraph ChangedGraph;
					if (CompileDocument(ChangedDoc, ChangedGraph, Error, TEXT("Hysteresis changed")))
					{
						ChangedGraph.MigrateStateFrom(OldGraph);
						ChangedGraph.Evaluate(Dt, Mid);
						CheckOutput(TEXT("Hysteresis threshold change resets state"), ChangedGraph, 3, 0.0f, 1e-4f);
					}
				}
			}
			{
				FCirrovaControlInputs OldInput;
				OldInput.Throttle = 0.9f;
				FCirrovaControlInputs NewInput;
				NewInput.Throttle = 0.3f;
				const float Dt = 0.1f;

				const FCirrovaControlGraphDocument OldDoc = MakeDelayMigrationDoc(0.4f, 2.0f);
				FCirrovaControlGraph OldGraph;
				FString Error;
				if (CompileDocument(OldDoc, OldGraph, Error, TEXT("Delay old")))
				{
					for (int32 Step = 0; Step < 3; ++Step) { OldGraph.Evaluate(Dt, OldInput); }
					CheckOutput(TEXT("Delay old evolved"), OldGraph, 3, 0.9f, 1e-4f);

					const FCirrovaControlGraphDocument SameDoc = MakeDelayMigrationDoc(0.0f, 2.0f);
					FCirrovaControlGraph SameGraph;
					if (CompileDocument(SameDoc, SameGraph, Error, TEXT("Delay same")))
					{
						SameGraph.MigrateStateFrom(OldGraph);
						SameGraph.Evaluate(Dt, NewInput);
						CheckOutput(TEXT("Delay same Steps preserves buffer and cursor"), SameGraph, 3, 0.9f, 1e-4f);
					}

					const FCirrovaControlGraphDocument ChangedDoc = MakeDelayMigrationDoc(0.0f, 3.0f);
					FCirrovaControlGraph ChangedGraph;
					if (CompileDocument(ChangedDoc, ChangedGraph, Error, TEXT("Delay changed")))
					{
						ChangedGraph.MigrateStateFrom(OldGraph);
						ChangedGraph.Evaluate(Dt, NewInput);
						CheckOutput(TEXT("Delay changed Steps resets to initial"), ChangedGraph, 3, 0.0f, 1e-4f);
					}
				}
			}
			{
				FCirrovaControlInputs Off;
				const float Dt = 0.5f;

				const FCirrovaControlGraphDocument OldDoc = MakePidMigrationDoc(1.0f, 1.0f, 0.0f, 3, 4);
				FCirrovaControlGraph OldGraph;
				FString Error;
				if (CompileDocument(OldDoc, OldGraph, Error, TEXT("PID old")))
				{
					OldGraph.Evaluate(Dt, Off);
					OldGraph.Evaluate(Dt, Off);
					CheckOutput(TEXT("PID old evolved"), OldGraph, 4, 2.0f, 1e-4f);

					const FCirrovaControlGraphDocument GainDoc = MakePidMigrationDoc(2.0f, 1.0f, 0.0f, 3, 4);
					FCirrovaControlGraph GainGraph;
					if (CompileDocument(GainDoc, GainGraph, Error, TEXT("PID gain")))
					{
						GainGraph.MigrateStateFrom(OldGraph);
						GainGraph.Evaluate(Dt, Off);
						CheckOutput(TEXT("PID gain change preserves integral state"), GainGraph, 4, 3.5f, 1e-4f);
					}

					const FCirrovaControlGraphDocument NewDoc = MakePidMigrationDoc(1.0f, 1.0f, 0.0f, 99, 100);
					FCirrovaControlGraph NewGraph;
					if (CompileDocument(NewDoc, NewGraph, Error, TEXT("PID new id")))
					{
						NewGraph.MigrateStateFrom(OldGraph);
						float RemovedValue = 0.0f;
						AddCheck(!NewGraph.GetOutput(4, RemovedValue),
							TEXT("Removed PID output ID still resolves"));
						NewGraph.Evaluate(Dt, Off);
						CheckOutput(TEXT("New StableId PID starts from initial state"), NewGraph, 100, 1.5f, 1e-4f);
					}
				}
			}
			{
				// RateLimit: same rates preserve last output; changed limits reset to 0.
				FCirrovaControlInputs High;
				High.Throttle = 1.0f;
				FCirrovaControlInputs Low;
				const float Dt = 0.1f;
				const FCirrovaControlGraphDocument OldDoc = MakeUnaryInputDoc(
					CirrovaControlGraph::TypeControl, FName(TEXT("RateLimit")),
					MakeParams2(TEXT("RiseRate"), 1.0f, TEXT("FallRate"), 1.0f));
				FCirrovaControlGraph OldGraph;
				FString Error;
				if (CompileDocument(OldDoc, OldGraph, Error, TEXT("RateLimit old")))
				{
					OldGraph.Evaluate(Dt, High);
					OldGraph.Evaluate(Dt, High);
					CheckOutput(TEXT("RateLimit old evolved"), OldGraph, T36PureOutputId, 0.2f, 1e-4f);

					FCirrovaControlGraph SameGraph;
					if (CompileDocument(OldDoc, SameGraph, Error, TEXT("RateLimit same")))
					{
						SameGraph.MigrateStateFrom(OldGraph);
						SameGraph.Evaluate(Dt, Low);
						CheckOutput(TEXT("RateLimit same limits preserves last output"), SameGraph, T36PureOutputId, 0.1f, 1e-4f);
					}

					const FCirrovaControlGraphDocument ChangedDoc = MakeUnaryInputDoc(
						CirrovaControlGraph::TypeControl, FName(TEXT("RateLimit")),
						MakeParams2(TEXT("RiseRate"), 2.0f, TEXT("FallRate"), 1.0f));
					FCirrovaControlGraph ChangedGraph;
					if (CompileDocument(ChangedDoc, ChangedGraph, Error, TEXT("RateLimit changed")))
					{
						ChangedGraph.MigrateStateFrom(OldGraph);
						ChangedGraph.Evaluate(Dt, Low);
						CheckOutput(TEXT("RateLimit changed limits resets state"), ChangedGraph, T36PureOutputId, 0.0f, 1e-4f);
					}
				}
			}
			{
				// Timer: same Duration preserves elapsed; changed Duration resets.
				FCirrovaControlInputs High;
				High.Throttle = 1.0f;
				const float Dt = 0.1f;
				const FCirrovaControlGraphDocument OldDoc = MakeUnaryInputDoc(
					CirrovaControlGraph::TypeLogic, FName(TEXT("Timer")),
					MakeParams1(TEXT("Duration"), 0.35f));
				FCirrovaControlGraph OldGraph;
				FString Error;
				if (CompileDocument(OldDoc, OldGraph, Error, TEXT("Timer old")))
				{
					for (int32 Step = 0; Step < 3; ++Step) { OldGraph.Evaluate(Dt, High); }
					CheckOutput(TEXT("Timer old elapsed under duration"), OldGraph, T36PureOutputId, 0.0f, 1e-4f);

					FCirrovaControlGraph SameGraph;
					if (CompileDocument(OldDoc, SameGraph, Error, TEXT("Timer same")))
					{
						SameGraph.MigrateStateFrom(OldGraph);
						SameGraph.Evaluate(Dt, High);
						CheckOutput(TEXT("Timer same Duration preserves elapsed"), SameGraph, T36PureOutputId, 1.0f, 1e-4f);
					}

					const FCirrovaControlGraphDocument ChangedDoc = MakeUnaryInputDoc(
						CirrovaControlGraph::TypeLogic, FName(TEXT("Timer")),
						MakeParams1(TEXT("Duration"), 0.5f));
					FCirrovaControlGraph ChangedGraph;
					if (CompileDocument(ChangedDoc, ChangedGraph, Error, TEXT("Timer changed")))
					{
						ChangedGraph.MigrateStateFrom(OldGraph);
						ChangedGraph.Evaluate(Dt, High);
						CheckOutput(TEXT("Timer changed Duration resets elapsed"), ChangedGraph, T36PureOutputId, 0.0f, 1e-4f);
					}
				}
			}
			{
				// Sequencer: same Steps preserves step index; changed Steps resets.
				FCirrovaControlInputs High;
				High.Throttle = 1.0f;
				FCirrovaControlInputs Low;
				const float Dt = 0.1f;
				const FCirrovaControlGraphDocument OldDoc = MakeUnaryInputDoc(
					CirrovaControlGraph::TypeLogic, FName(TEXT("Sequencer")),
					MakeParams1(TEXT("Steps"), 3.0f));
				FCirrovaControlGraph OldGraph;
				FString Error;
				if (CompileDocument(OldDoc, OldGraph, Error, TEXT("Sequencer old")))
				{
					OldGraph.Evaluate(Dt, High);
					OldGraph.Evaluate(Dt, Low);
					CheckOutput(TEXT("Sequencer old step"), OldGraph, T36PureOutputId, 1.0f, 1e-4f);

					FCirrovaControlGraph SameGraph;
					if (CompileDocument(OldDoc, SameGraph, Error, TEXT("Sequencer same")))
					{
						SameGraph.MigrateStateFrom(OldGraph);
						SameGraph.Evaluate(Dt, High);
						CheckOutput(TEXT("Sequencer same Steps preserves step"), SameGraph, T36PureOutputId, 2.0f, 1e-4f);
					}

					const FCirrovaControlGraphDocument ChangedDoc = MakeUnaryInputDoc(
						CirrovaControlGraph::TypeLogic, FName(TEXT("Sequencer")),
						MakeParams1(TEXT("Steps"), 5.0f));
					FCirrovaControlGraph ChangedGraph;
					if (CompileDocument(ChangedDoc, ChangedGraph, Error, TEXT("Sequencer changed")))
					{
						ChangedGraph.MigrateStateFrom(OldGraph);
						ChangedGraph.Evaluate(Dt, High);
						CheckOutput(TEXT("Sequencer changed Steps resets step"), ChangedGraph, T36PureOutputId, 1.0f, 1e-4f);
					}
				}
			}
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateControlGraph2Scenario(const FString& Name)
{
	if (Name == TEXT("T36")) { return MakeUnique<FT36ControlGraph2Scenario>(); }
	return nullptr;
}
