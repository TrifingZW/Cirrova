#include "CirrovaControlGraph.h"

#include <initializer_list>

#include "Policies/CondensedJsonPrintPolicy.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonWriter.h"

const FName CirrovaControlGraph::TypeInput(TEXT("Input"));
const FName CirrovaControlGraph::TypeConstant(TEXT("Constant"));
const FName CirrovaControlGraph::TypeMath(TEXT("Math"));
const FName CirrovaControlGraph::TypeLogic(TEXT("Logic"));
const FName CirrovaControlGraph::TypeControl(TEXT("Control"));
const FName CirrovaControlGraph::TypeOutput(TEXT("Output"));

const FName CirrovaControlGraph::PortOut(TEXT("Out"));
const FName CirrovaControlGraph::PortA(TEXT("A"));
const FName CirrovaControlGraph::PortB(TEXT("B"));
const FName CirrovaControlGraph::PortC(TEXT("C"));

namespace
{
	using namespace CirrovaControlGraph;

	bool IsNameText(const FString& Text)
	{
		if (Text.IsEmpty() || Text.Len() > MaxNameChars || Text.Equals(TEXT("None"), ESearchCase::IgnoreCase))
		{
			return false;
		}
		bool bHasVisibleChar = false;
		for (int32 Index = 0; Index < Text.Len(); ++Index)
		{
			const TCHAR Ch = Text[Index];
			if (Ch < TEXT(' ') || Ch == 0x7f)
			{
				return false;
			}
			bHasVisibleChar |= !FChar::IsWhitespace(Ch);
		}
		return bHasVisibleChar;
	}

	bool Fail(FString& Error, FString Reason)
	{
		Error = MoveTemp(Reason);
		return false;
	}

	int32 PortSlot(const FName Port)
	{
		if (Port == PortA) { return 0; }
		if (Port == PortB) { return 1; }
		if (Port == PortC) { return 2; }
		return INDEX_NONE;
	}

	FName SlotPort(const int32 Slot)
	{
		return Slot == 0 ? PortA : Slot == 1 ? PortB : PortC;
	}

	template <typename TItem>
	TArray<int32> StableOrder(const TArray<TItem>& Items)
	{
		TArray<int32> Order;
		Order.Reserve(Items.Num());
		for (int32 Index = 0; Index < Items.Num(); ++Index)
		{
			Order.Add(Index);
		}
		Order.Sort([&Items](const int32 A, const int32 B) { return Items[A].StableId < Items[B].StableId; });
		return Order;
	}

	void SanitizeInputs(FCirrovaControlInputs& Inputs)
	{
		const auto Fix = [](float& Value)
		{
			if (!FMath::IsFinite(Value)) { Value = 0.0f; }
		};
		Fix(Inputs.Throttle);
		Fix(Inputs.Steer);
		Fix(Inputs.Brake);
		Fix(Inputs.Handbrake);
		Fix(Inputs.Gear);
		Fix(Inputs.EngineRPM);
		Fix(Inputs.Speed);
		Fix(Inputs.Grounded);
		Fix(Inputs.WheelSpeed);
		Fix(Inputs.SlipRatio);
		Fix(Inputs.SlipAngle);
	}

	struct FControlParam
	{
		FName Name = NAME_None;
		float Default = 0.0f;
		float Min = 0.0f;
		float Max = 0.0f;
		bool bInteger = false;
	};

	FControlParam MakeParam(const TCHAR* Name, const float Default, const float Min, const float Max, const bool bInteger = false)
	{
		FControlParam Param;
		Param.Name = FName(Name);
		Param.Default = Default;
		Param.Min = Min;
		Param.Max = Max;
		Param.bInteger = bInteger;
		return Param;
	}

	struct FControlOp;

	struct FControlRuntimeNode
	{
		int64 StableId = 0;
		const FControlOp* Op = nullptr;
		TArray<float> Parameters;
		int32 InputNodes[3] = {INDEX_NONE, INDEX_NONE, INDEX_NONE};
		TArray<float> State;
		int32 Cursor = 0;
		float Output = 0.0f;
		FName Channel = NAME_None;
		FName Sensor = NAME_None;
		TArray<FCirrovaControlGraphTransition> Transitions;
	};

	using FControlValidateFn = bool (*)(const TArray<float>& Parameters, FString& OutError);
	using FControlInitFn = void (*)(const TArray<float>& Parameters, FControlRuntimeNode& Node);
	using FControlEvaluateFn = void (*)(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs& HostInputs, float DeltaTime);
	using FControlWriteBackFn = void (*)(FControlRuntimeNode& Node, const TArray<FControlRuntimeNode>& Nodes);

	struct FControlOp
	{
		FName Type = NAME_None;
		FName Operation = NAME_None;
		int32 InputCount = 0;
		bool bBreaksFeedback = false;
		bool bIsOutput = false;
		bool bIsSensor = false;
		bool bIsStateMachine = false;
		float FCirrovaControlInputs::* InputField = nullptr;
		TArray<FControlParam> Parameters;
		FControlValidateFn Validate = nullptr;
		FControlInitFn Init = nullptr;
		FControlEvaluateFn Evaluate = nullptr;
		FControlWriteBackFn WriteBack = nullptr;
	};

	void InitDefaultNode(const TArray<float>&, FControlRuntimeNode& Node)
	{
		Node.State.Reset();
		Node.Cursor = 0;
		Node.Output = 0.0f;
	}

	void InitPIDNode(const TArray<float>&, FControlRuntimeNode& Node)
	{
		Node.State.Init(0.0f, 3);
		Node.Cursor = 0;
		Node.Output = 0.0f;
	}

	void InitDelayNode(const TArray<float>& Parameters, FControlRuntimeNode& Node)
	{
		const float InitialValue = Parameters.Num() > 0 ? Parameters[0] : 0.0f;
		const int32 Steps = Parameters.Num() > 1
			? FMath::Clamp(FMath::RoundToInt(Parameters[1]), 1, CirrovaControlGraph::MaxDelaySteps)
			: 1;
		Node.State.Init(InitialValue, Steps);
		Node.Cursor = 0;
		Node.Output = InitialValue;
	}

	void InitStateZeroNode(const TArray<float>&, FControlRuntimeNode& Node)
	{
		Node.State.Init(0.0f, 1);
		Node.Cursor = 0;
		Node.Output = 0.0f;
	}

	void InitCounterNode(const TArray<float>& Parameters, FControlRuntimeNode& Node)
	{
		const float Initial = Parameters.Num() > 2 ? Parameters[2] : 0.0f;
		Node.State.Init(0.0f, 2);
		Node.State[0] = Initial;
		Node.Cursor = 0;
		Node.Output = Initial;
	}

	void InitSequencerNode(const TArray<float>&, FControlRuntimeNode& Node)
	{
		Node.State.Init(0.0f, 2);
		Node.Cursor = 0;
		Node.Output = 0.0f;
	}

	void InitStateMachineNode(const TArray<float>& Parameters, FControlRuntimeNode& Node)
	{
		const int32 InitialState = Parameters.Num() > 1
			? FMath::Clamp(FMath::RoundToInt(Parameters[1]), 0, MaxStateMachineStates - 1)
			: 0;
		Node.State.Init(static_cast<float>(InitialState), 1);
		Node.Cursor = 0;
		Node.Output = static_cast<float>(InitialState);
	}

	void EvaluateInput(FControlRuntimeNode& Node, const float (&)[3], const FCirrovaControlInputs& HostInputs, float)
	{
		Node.Output = HostInputs.*(Node.Op->InputField);
	}

	void EvaluateSensor(FControlRuntimeNode& Node, const float (&)[3], const FCirrovaControlInputs& HostInputs, float)
	{
		float Value = 0.0f;
		if (HostInputs.Sensors)
		{
			const float* Found = HostInputs.Sensors->Find(Node.Sensor);
			if (Found && FMath::IsFinite(*Found)) { Value = *Found; }
		}
		Node.Output = Value;
	}

	void EvaluateConstant(FControlRuntimeNode& Node, const float (&)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = Node.Parameters[0];
	}

	void EvaluateAdd(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = InputValues[0] + InputValues[1];
	}

	void EvaluateMultiply(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = InputValues[0] * InputValues[1];
	}

	void EvaluateClamp(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = FMath::Clamp(InputValues[0], Node.Parameters[0], Node.Parameters[1]);
	}

	void EvaluateSubtract(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = InputValues[0] - InputValues[1];
	}

	void EvaluateDivide(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		const float Divisor = InputValues[1];
		Node.Output = FMath::Abs(Divisor) <= 1e-6f ? 0.0f : InputValues[0] / Divisor;
	}

	void EvaluateMin(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = FMath::Min(InputValues[0], InputValues[1]);
	}

	void EvaluateMax(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = FMath::Max(InputValues[0], InputValues[1]);
	}

	void EvaluateAbs(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = FMath::Abs(InputValues[0]);
	}

	void EvaluateSin(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = FMath::Sin(InputValues[0]);
	}

	void EvaluateCos(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = FMath::Cos(InputValues[0]);
	}

	void EvaluateRemap(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		const float InMin = Node.Parameters[0];
		const float InMax = Node.Parameters[1];
		const float OutMin = Node.Parameters[2];
		const float OutMax = Node.Parameters[3];
		const float Span = InMax - InMin;
		const float Clamped = FMath::Clamp(InputValues[0], InMin, InMax);
		const float T = Span > 0.0f ? (Clamped - InMin) / Span : 0.0f;
		Node.Output = OutMin + T * (OutMax - OutMin);
	}

	void EvaluateCurve(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		const int32 Count = FMath::Clamp(FMath::RoundToInt(Node.Parameters[0]), 2, 7);
		constexpr int32 XBase = 1;
		constexpr int32 YBase = 8;
		const float UpperX = Node.Parameters[XBase + Count - 1];
		const float Clamped = FMath::Clamp(InputValues[0], Node.Parameters[XBase], UpperX);
		if (Clamped >= UpperX)
		{
			Node.Output = Node.Parameters[YBase + Count - 1];
			return;
		}
		for (int32 Index = 0; Index < Count - 1; ++Index)
		{
			const float X0 = Node.Parameters[XBase + Index];
			const float X1 = Node.Parameters[XBase + Index + 1];
			if (Clamped <= X1)
			{
				const float Span = X1 - X0;
				const float T = Span > 0.0f ? (Clamped - X0) / Span : 0.0f;
				const float Y0 = Node.Parameters[YBase + Index];
				const float Y1 = Node.Parameters[YBase + Index + 1];
				Node.Output = Y0 + T * (Y1 - Y0);
				return;
			}
		}
		Node.Output = Node.Parameters[YBase + Count - 1];
	}

	void EvaluateCompare(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = InputValues[0] > InputValues[1] ? 1.0f : 0.0f;
	}

	void EvaluateSelect(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = InputValues[0] > 0.5f ? InputValues[1] : InputValues[2];
	}

	void EvaluateAnd(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = InputValues[0] > 0.5f && InputValues[1] > 0.5f ? 1.0f : 0.0f;
	}

	void EvaluateOr(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = InputValues[0] > 0.5f || InputValues[1] > 0.5f ? 1.0f : 0.0f;
	}

	void EvaluateNot(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = InputValues[0] > 0.5f ? 0.0f : 1.0f;
	}

	void EvaluateHysteresis(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		if (Node.State.Num() != 1) { Node.State.Init(0.0f, 1); }
		const float Low = Node.Parameters[0];
		const float High = Node.Parameters[1];
		float& State = Node.State[0];
		if (State < 0.5f)
		{
			if (InputValues[0] >= High) { State = 1.0f; }
		}
		else if (InputValues[0] <= Low)
		{
			State = 0.0f;
		}
		Node.Output = State;
	}

	void EvaluateLatch(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		if (Node.State.Num() != 1) { Node.State.Init(0.0f, 1); }
		float& State = Node.State[0];
		// Reset has priority over set.
		if (InputValues[1] > 0.5f) { State = 0.0f; }
		else if (InputValues[0] > 0.5f) { State = 1.0f; }
		Node.Output = State;
	}

	void EvaluateTimer(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, const float DeltaTime)
	{
		if (Node.State.Num() != 1) { Node.State.Init(0.0f, 1); }
		const float Duration = Node.Parameters[0];
		if (InputValues[0] > 0.5f)
		{
			Node.State[0] = FMath::Min(Node.State[0] + DeltaTime, Duration);
			Node.Output = Node.State[0] >= Duration ? 1.0f : 0.0f;
		}
		else
		{
			Node.State[0] = 0.0f;
			Node.Output = 0.0f;
		}
	}

	void EvaluateCounter(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		if (Node.State.Num() != 2) { Node.State.Init(0.0f, 2); }
		const int32 Min = FMath::RoundToInt(Node.Parameters[0]);
		const int32 Max = FMath::RoundToInt(Node.Parameters[1]);
		const int32 Initial = FMath::RoundToInt(Node.Parameters[2]);
		float& Count = Node.State[0];
		const bool bA = InputValues[0] > 0.5f;
		const bool bReset = InputValues[1] > 0.5f;
		if (bReset)
		{
			Count = static_cast<float>(Initial);
		}
		else if (bA && Node.State[1] < 0.5f)
		{
			Count = static_cast<float>(FMath::Min(FMath::RoundToInt(Count) + 1, Max));
		}
		Count = FMath::Clamp(Count, static_cast<float>(Min), static_cast<float>(Max));
		Node.State[1] = bA ? 1.0f : 0.0f;
		Node.Output = Count;
	}

	void EvaluateSequencer(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		if (Node.State.Num() != 2) { Node.State.Init(0.0f, 2); }
		const int32 Steps = FMath::Clamp(FMath::RoundToInt(Node.Parameters[0]), 1, MaxSequencerSteps);
		const int32 Step = FMath::Clamp(FMath::RoundToInt(Node.State[0]), 0, Steps - 1);
		const bool bA = InputValues[0] > 0.5f;
		const int32 Next = bA && Node.State[1] < 0.5f ? (Step + 1) % Steps : Step;
		Node.State[0] = static_cast<float>(Next);
		Node.State[1] = bA ? 1.0f : 0.0f;
		Node.Output = static_cast<float>(Next);
	}

	void EvaluatePID(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, const float DeltaTime)
	{
		const float KP = Node.Parameters[0];
		const float KI = Node.Parameters[1];
		const float KD = Node.Parameters[2];
		const float OutputMin = Node.Parameters[3];
		const float OutputMax = Node.Parameters[4];
		const float IntegralMin = Node.Parameters[5];
		const float IntegralMax = Node.Parameters[6];

		if (Node.State.Num() != 3)
		{
			Node.State.Init(0.0f, 3);
		}

		float Error = InputValues[0] - InputValues[1];
		if (!FMath::IsFinite(Error)) { Error = 0.0f; }

		const float PreviousIntegral = Node.State[0];
		const float PreviousError = Node.State[1];
		const bool bHasPrevious = Node.State[2] != 0.0f;

		const float P = KP * Error;
		float D = bHasPrevious ? KD * (Error - PreviousError) / DeltaTime : 0.0f;
		if (!FMath::IsFinite(D)) { D = 0.0f; }

		float Candidate = PreviousIntegral + Error * DeltaTime;
		if (!FMath::IsFinite(Candidate)) { Candidate = Error >= 0.0f ? IntegralMax : IntegralMin; }
		Candidate = FMath::Clamp(Candidate, IntegralMin, IntegralMax);

		const float Unsat = P + KI * Candidate + D;
		const bool bRejectHigh = Unsat > OutputMax && Error > 0.0f;
		const bool bRejectLow = Unsat < OutputMin && Error < 0.0f;
		const float Accepted = (bRejectHigh || bRejectLow)
			? FMath::Clamp(PreviousIntegral, IntegralMin, IntegralMax)
			: Candidate;

		const float RawOutput = KP * Error + KI * Accepted + D;
		float Output = FMath::IsFinite(RawOutput)
			? FMath::Clamp(RawOutput, OutputMin, OutputMax)
			: (RawOutput > 0.0f ? OutputMax : OutputMin);
		if (!FMath::IsFinite(Output)) { Output = 0.0f; }

		Node.State[0] = Accepted;
		Node.State[1] = Error;
		Node.State[2] = 1.0f;
		Node.Output = Output;
	}

	void EvaluateDelay(FControlRuntimeNode& Node, const float (&)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = Node.State.Num() > 0 && Node.Cursor >= 0 && Node.Cursor < Node.State.Num()
			? Node.State[Node.Cursor]
			: 0.0f;
	}

	void WriteBackDelay(FControlRuntimeNode& Node, const TArray<FControlRuntimeNode>& Nodes)
	{
		float InputValue = 0.0f;
		const int32 SourceIndex = Node.InputNodes[0];
		if (Nodes.IsValidIndex(SourceIndex))
		{
			InputValue = Nodes[SourceIndex].Output;
			if (!FMath::IsFinite(InputValue)) { InputValue = 0.0f; }
		}
		if (Node.State.Num() > 0)
		{
			const int32 Cursor = FMath::Clamp(Node.Cursor, 0, Node.State.Num() - 1);
			Node.State[Cursor] = InputValue;
			Node.Cursor = (Cursor + 1) % Node.State.Num();
		}
	}

	void EvaluateMemory(FControlRuntimeNode& Node, const float (&)[3], const FCirrovaControlInputs&, float)
	{
		if (Node.State.Num() != 1) { Node.State.Init(0.0f, 1); }
		Node.Output = Node.State[0];
	}

	void WriteBackMemory(FControlRuntimeNode& Node, const TArray<FControlRuntimeNode>& Nodes)
	{
		float InputValue = 0.0f;
		const int32 SourceIndex = Node.InputNodes[0];
		if (Nodes.IsValidIndex(SourceIndex))
		{
			InputValue = Nodes[SourceIndex].Output;
			if (!FMath::IsFinite(InputValue)) { InputValue = 0.0f; }
		}
		if (Node.State.Num() > 0)
		{
			Node.State[0] = InputValue;
		}
	}

	void EvaluateRateLimit(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, const float DeltaTime)
	{
		if (Node.State.Num() != 1) { Node.State.Init(0.0f, 1); }
		const float RiseRate = Node.Parameters[0];
		const float FallRate = Node.Parameters[1];
		const float Last = Node.State[0];
		const float Next = FMath::Clamp(InputValues[0], Last - FallRate * DeltaTime, Last + RiseRate * DeltaTime);
		Node.State[0] = Next;
		Node.Output = Next;
	}

	void EvaluateFilter(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, const float DeltaTime)
	{
		if (Node.State.Num() != 1) { Node.State.Init(0.0f, 1); }
		const float TimeConstant = Node.Parameters[0];
		float Alpha = DeltaTime / (TimeConstant + DeltaTime);
		if (!FMath::IsFinite(Alpha)) { Alpha = 0.0f; }
		Alpha = FMath::Clamp(Alpha, 0.0f, 1.0f);
		const float Previous = Node.State[0];
		const float Next = Previous + Alpha * (InputValues[0] - Previous);
		Node.State[0] = Next;
		Node.Output = Next;
	}

	void EvaluateStateMachine(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		if (Node.State.Num() != 1) { Node.State.Init(0.0f, 1); }
		const int32 States = FMath::Clamp(FMath::RoundToInt(Node.Parameters[0]), 1, MaxStateMachineStates);
		int32 Current = FMath::Clamp(FMath::RoundToInt(Node.State[0]), 0, States - 1);
		const bool Active[3] = {InputValues[0] > 0.5f, InputValues[1] > 0.5f, InputValues[2] > 0.5f};
		for (const FCirrovaControlGraphTransition& Transition : Node.Transitions)
		{
			if (Transition.From == Current && Transition.Input >= 0 && Transition.Input <= 2 && Active[Transition.Input])
			{
				Current = FMath::Clamp(Transition.To, 0, States - 1);
				break;
			}
		}
		Node.State[0] = static_cast<float>(Current);
		Node.Output = static_cast<float>(Current);
	}

	void EvaluateOutput(FControlRuntimeNode& Node, const float (&InputValues)[3], const FCirrovaControlInputs&, float)
	{
		Node.Output = InputValues[0];
	}

	bool ValidateClamp(const TArray<float>& Parameters, FString& OutError)
	{
		if (Parameters[0] > Parameters[1])
		{
			return Fail(OutError, TEXT("Clamp requires Min <= Max."));
		}
		return true;
	}

	bool ValidatePID(const TArray<float>& Parameters, FString& OutError)
	{
		if (Parameters[3] > Parameters[4])
		{
			return Fail(OutError, TEXT("PID requires OutputMin <= OutputMax."));
		}
		if (Parameters[5] > Parameters[6])
		{
			return Fail(OutError, TEXT("PID requires IntegralMin <= IntegralMax."));
		}
		return true;
	}

	bool ValidateRemap(const TArray<float>& Parameters, FString& OutError)
	{
		if (!(Parameters[0] < Parameters[1]))
		{
			return Fail(OutError, TEXT("Remap requires InMin < InMax."));
		}
		return true;
	}

	bool ValidateCurve(const TArray<float>& Parameters, FString& OutError)
	{
		const int32 Count = FMath::RoundToInt(Parameters[0]);
		for (int32 Index = 0; Index < Count - 1; ++Index)
		{
			if (!(Parameters[1 + Index] < Parameters[2 + Index]))
			{
				return Fail(OutError, TEXT("Curve requires strictly increasing X points."));
			}
		}
		return true;
	}

	bool ValidateHysteresis(const TArray<float>& Parameters, FString& OutError)
	{
		if (!(Parameters[0] < Parameters[1]))
		{
			return Fail(OutError, TEXT("Hysteresis requires Low < High."));
		}
		return true;
	}

	bool ValidateCounter(const TArray<float>& Parameters, FString& OutError)
	{
		if (Parameters[0] > Parameters[1])
		{
			return Fail(OutError, TEXT("Counter requires Min <= Max."));
		}
		if (Parameters[2] < Parameters[0] || Parameters[2] > Parameters[1])
		{
			return Fail(OutError, TEXT("Counter requires Initial within [Min, Max]."));
		}
		return true;
	}

	bool ValidateFilter(const TArray<float>& Parameters, FString& OutError)
	{
		if (!(Parameters[0] > 0.0f))
		{
			return Fail(OutError, TEXT("Filter requires TimeConstant > 0."));
		}
		return true;
	}

	bool ValidateStateMachine(const TArray<float>& Parameters, FString& OutError)
	{
		if (Parameters[1] >= Parameters[0])
		{
			return Fail(OutError, TEXT("StateMachine requires InitialState < States."));
		}
		return true;
	}

	class FControlOpRegistry
	{
	public:
		FControlOpRegistry()
		{
			AddInput(TEXT("Throttle"), &FCirrovaControlInputs::Throttle);
			AddInput(TEXT("Steer"), &FCirrovaControlInputs::Steer);
			AddInput(TEXT("Brake"), &FCirrovaControlInputs::Brake);
			AddInput(TEXT("Handbrake"), &FCirrovaControlInputs::Handbrake);
			AddInput(TEXT("Gear"), &FCirrovaControlInputs::Gear);
			AddInput(TEXT("EngineRPM"), &FCirrovaControlInputs::EngineRPM);
			AddInput(TEXT("Speed"), &FCirrovaControlInputs::Speed);
			AddInput(TEXT("Grounded"), &FCirrovaControlInputs::Grounded);
			AddInput(TEXT("WheelSpeed"), &FCirrovaControlInputs::WheelSpeed);
			AddInput(TEXT("SlipRatio"), &FCirrovaControlInputs::SlipRatio);
			AddInput(TEXT("SlipAngle"), &FCirrovaControlInputs::SlipAngle);
			AddSensor();

			AddOp(TypeConstant, FName(TEXT("Value")), 0,
				{MakeParam(TEXT("Value"), 0.0f, -1e6f, 1e6f)},
				&EvaluateConstant);

			AddOp(TypeMath, FName(TEXT("Add")), 2, {}, &EvaluateAdd);
			AddOp(TypeMath, FName(TEXT("Multiply")), 2, {}, &EvaluateMultiply);
			AddOp(TypeMath, FName(TEXT("Clamp")), 1,
				{MakeParam(TEXT("Min"), -1.0f, -1e6f, 1e6f), MakeParam(TEXT("Max"), 1.0f, -1e6f, 1e6f)},
				&EvaluateClamp, &ValidateClamp);
			AddOp(TypeMath, FName(TEXT("Subtract")), 2, {}, &EvaluateSubtract);
			AddOp(TypeMath, FName(TEXT("Divide")), 2, {}, &EvaluateDivide);
			AddOp(TypeMath, FName(TEXT("Min")), 2, {}, &EvaluateMin);
			AddOp(TypeMath, FName(TEXT("Max")), 2, {}, &EvaluateMax);
			AddOp(TypeMath, FName(TEXT("Abs")), 1, {}, &EvaluateAbs);
			AddOp(TypeMath, FName(TEXT("Sin")), 1, {}, &EvaluateSin);
			AddOp(TypeMath, FName(TEXT("Cos")), 1, {}, &EvaluateCos);
			AddOp(TypeMath, FName(TEXT("Remap")), 1,
				{
					MakeParam(TEXT("InMin"), 0.0f, -1e6f, 1e6f),
					MakeParam(TEXT("InMax"), 1.0f, -1e6f, 1e6f),
					MakeParam(TEXT("OutMin"), 0.0f, -1e6f, 1e6f),
					MakeParam(TEXT("OutMax"), 1.0f, -1e6f, 1e6f),
				},
				&EvaluateRemap, &ValidateRemap);
			AddOp(TypeMath, FName(TEXT("Curve")), 1,
				{
					MakeParam(TEXT("Count"), 2.0f, 2.0f, 7.0f, true),
					MakeParam(TEXT("X0"), 0.0f, -1e6f, 1e6f),
					MakeParam(TEXT("X1"), 1.0f, -1e6f, 1e6f),
					MakeParam(TEXT("X2"), 2.0f, -1e6f, 1e6f),
					MakeParam(TEXT("X3"), 3.0f, -1e6f, 1e6f),
					MakeParam(TEXT("X4"), 4.0f, -1e6f, 1e6f),
					MakeParam(TEXT("X5"), 5.0f, -1e6f, 1e6f),
					MakeParam(TEXT("X6"), 6.0f, -1e6f, 1e6f),
					MakeParam(TEXT("Y0"), 0.0f, -1e6f, 1e6f),
					MakeParam(TEXT("Y1"), 0.0f, -1e6f, 1e6f),
					MakeParam(TEXT("Y2"), 0.0f, -1e6f, 1e6f),
					MakeParam(TEXT("Y3"), 0.0f, -1e6f, 1e6f),
					MakeParam(TEXT("Y4"), 0.0f, -1e6f, 1e6f),
					MakeParam(TEXT("Y5"), 0.0f, -1e6f, 1e6f),
					MakeParam(TEXT("Y6"), 0.0f, -1e6f, 1e6f),
				},
				&EvaluateCurve, &ValidateCurve);

			AddOp(TypeLogic, FName(TEXT("Compare")), 2, {}, &EvaluateCompare);
			AddOp(TypeLogic, FName(TEXT("Select")), 3, {}, &EvaluateSelect);
			AddOp(TypeLogic, FName(TEXT("And")), 2, {}, &EvaluateAnd);
			AddOp(TypeLogic, FName(TEXT("Or")), 2, {}, &EvaluateOr);
			AddOp(TypeLogic, FName(TEXT("Not")), 1, {}, &EvaluateNot);
			AddOp(TypeLogic, FName(TEXT("Hysteresis")), 1,
				{MakeParam(TEXT("Low"), 0.0f, -1e6f, 1e6f), MakeParam(TEXT("High"), 1.0f, -1e6f, 1e6f)},
				&EvaluateHysteresis, &ValidateHysteresis, &InitStateZeroNode);
			AddOp(TypeLogic, FName(TEXT("Latch")), 2, {},
				&EvaluateLatch, nullptr, &InitStateZeroNode);
			AddOp(TypeLogic, FName(TEXT("Timer")), 1,
				{MakeParam(TEXT("Duration"), 1.0f, 0.0f, 1e4f)},
				&EvaluateTimer, nullptr, &InitStateZeroNode);
			AddOp(TypeLogic, FName(TEXT("Counter")), 2,
				{
					MakeParam(TEXT("Min"), 0.0f, -1e6f, 1e6f, true),
					MakeParam(TEXT("Max"), 100.0f, -1e6f, 1e6f, true),
					MakeParam(TEXT("Initial"), 0.0f, -1e6f, 1e6f, true),
				},
				&EvaluateCounter, &ValidateCounter, &InitCounterNode);
			AddOp(TypeLogic, FName(TEXT("Sequencer")), 1,
				{MakeParam(TEXT("Steps"), 2.0f, 1.0f, static_cast<float>(MaxSequencerSteps), true)},
				&EvaluateSequencer, nullptr, &InitSequencerNode);

			AddOp(TypeControl, FName(TEXT("PID")), 2,
				{
					MakeParam(TEXT("KP"), 1.0f, 0.0f, 1000.0f),
					MakeParam(TEXT("KI"), 0.0f, 0.0f, 1000.0f),
					MakeParam(TEXT("KD"), 0.0f, 0.0f, 1000.0f),
					MakeParam(TEXT("OutputMin"), -1.0f, -1e6f, 1e6f),
					MakeParam(TEXT("OutputMax"), 1.0f, -1e6f, 1e6f),
					MakeParam(TEXT("IntegralMin"), -100.0f, -1e6f, 1e6f),
					MakeParam(TEXT("IntegralMax"), 100.0f, -1e6f, 1e6f),
				},
				&EvaluatePID, &ValidatePID, &InitPIDNode);

			AddOp(TypeControl, FName(TEXT("Delay")), 1,
				{
					MakeParam(TEXT("InitialValue"), 0.0f, -1e6f, 1e6f),
					MakeParam(TEXT("Steps"), 1.0f, 1.0f, static_cast<float>(MaxDelaySteps), true),
				},
				&EvaluateDelay, nullptr, &InitDelayNode, &WriteBackDelay, true, false);

			AddOp(TypeControl, FName(TEXT("Memory")), 1, {},
				&EvaluateMemory, nullptr, &InitStateZeroNode, &WriteBackMemory, true, false);

			AddOp(TypeControl, FName(TEXT("RateLimit")), 1,
				{
					MakeParam(TEXT("RiseRate"), 1.0f, 0.0f, 1e6f),
					MakeParam(TEXT("FallRate"), 1.0f, 0.0f, 1e6f),
				},
				&EvaluateRateLimit, nullptr, &InitStateZeroNode);

			AddOp(TypeControl, FName(TEXT("Filter")), 1,
				{MakeParam(TEXT("TimeConstant"), 0.1f, 0.0001f, 1e4f)},
				&EvaluateFilter, &ValidateFilter, &InitStateZeroNode);

			AddOp(TypeControl, FName(TEXT("StateMachine")), 3,
				{
					MakeParam(TEXT("States"), 1.0f, 1.0f, static_cast<float>(MaxStateMachineStates), true),
					MakeParam(TEXT("InitialState"), 0.0f, 0.0f, static_cast<float>(MaxStateMachineStates - 1), true),
				},
				&EvaluateStateMachine, &ValidateStateMachine, &InitStateMachineNode, nullptr, false, false, false, true);

			AddOp(TypeOutput, FName(TEXT("Channel")), 1, {}, &EvaluateOutput, nullptr, nullptr, nullptr, false, true);
		}

		const FControlOp* Find(const FName Type, const FName Operation) const
		{
			for (const FControlOp& Op : Ops)
			{
				if (Op.Type == Type && Op.Operation == Operation) { return &Op; }
			}
			return nullptr;
		}

	private:
		void AddInput(const TCHAR* Operation, float FCirrovaControlInputs::* Field)
		{
			FControlOp& Op = Ops.AddDefaulted_GetRef();
			Op.Type = TypeInput;
			Op.Operation = FName(Operation);
			Op.InputCount = 0;
			Op.InputField = Field;
			Op.Init = &InitDefaultNode;
			Op.Evaluate = &EvaluateInput;
		}

		void AddSensor()
		{
			FControlOp& Op = Ops.AddDefaulted_GetRef();
			Op.Type = TypeInput;
			Op.Operation = FName(TEXT("Sensor"));
			Op.InputCount = 0;
			Op.bIsSensor = true;
			Op.Init = &InitDefaultNode;
			Op.Evaluate = &EvaluateSensor;
		}

		void AddOp(
			const FName Type,
			const FName Operation,
			const int32 InputCount,
			const std::initializer_list<FControlParam> Parameters,
			const FControlEvaluateFn Evaluate,
			const FControlValidateFn Validate = nullptr,
			const FControlInitFn Init = nullptr,
			const FControlWriteBackFn WriteBack = nullptr,
			const bool bBreaksFeedback = false,
			const bool bIsOutput = false,
			const bool bIsSensor = false,
			const bool bIsStateMachine = false)
		{
			FControlOp& Op = Ops.AddDefaulted_GetRef();
			Op.Type = Type;
			Op.Operation = Operation;
			Op.InputCount = InputCount;
			Op.bBreaksFeedback = bBreaksFeedback;
			Op.bIsOutput = bIsOutput;
			Op.bIsSensor = bIsSensor;
			Op.bIsStateMachine = bIsStateMachine;
			Op.Parameters.Reserve(static_cast<int32>(Parameters.size()));
			for (const FControlParam& Parameter : Parameters) { Op.Parameters.Add(Parameter); }
			Op.Validate = Validate;
			Op.Init = Init ? Init : &InitDefaultNode;
			Op.Evaluate = Evaluate;
			Op.WriteBack = WriteBack;
		}

		TArray<FControlOp> Ops;
	};

	const FControlOpRegistry& GetControlOpRegistry()
	{
		static const FControlOpRegistry Registry;
		return Registry;
	}

	const FControlOp* FindBuiltInOp(const FName Type, const TCHAR* Operation)
	{
		return GetControlOpRegistry().Find(Type, FName(Operation));
	}

	bool SameParameters(const TArray<float>& A, const TArray<float>& B)
	{
		if (A.Num() != B.Num()) { return false; }
		for (int32 Index = 0; Index < A.Num(); ++Index)
		{
			if (A[Index] != B[Index]) { return false; }
		}
		return true;
	}

	bool ResolveParameters(
		const FControlOp& Op,
		const TMap<FName, float>& InParameters,
		TArray<float>& OutValues,
		FString& OutError)
	{
		if (InParameters.Num() > MaxParameters)
		{
			return Fail(OutError, TEXT("Too many parameters."));
		}
		for (const auto& Pair : InParameters)
		{
			if (!FMath::IsFinite(Pair.Value))
			{
				return Fail(OutError, FString::Printf(TEXT("Parameter '%s' is not finite."), *Pair.Key.ToString()));
			}
			const bool bKnown = Op.Parameters.FindByPredicate([&Pair](const FControlParam& Def)
			{
				return Def.Name == Pair.Key;
			}) != nullptr;
			if (!bKnown)
			{
				return Fail(OutError, FString::Printf(TEXT("Unknown parameter '%s'."), *Pair.Key.ToString()));
			}
		}

		OutValues.Reset();
		OutValues.Reserve(Op.Parameters.Num());
		for (const FControlParam& Def : Op.Parameters)
		{
			const float* Supplied = InParameters.Find(Def.Name);
			const float Value = Supplied ? *Supplied : Def.Default;
			if (!FMath::IsFinite(Value))
			{
				return Fail(OutError, FString::Printf(TEXT("Parameter '%s' is not finite."), *Def.Name.ToString()));
			}
			if (Value < Def.Min || Value > Def.Max)
			{
				return Fail(OutError, FString::Printf(TEXT("Parameter '%s' value %f is outside [%f, %f]."),
					*Def.Name.ToString(), Value, Def.Min, Def.Max));
			}
			if (Def.bInteger && Value != static_cast<float>(static_cast<int32>(Value)))
			{
				return Fail(OutError, FString::Printf(TEXT("Parameter '%s' must be an integer."), *Def.Name.ToString()));
			}
			OutValues.Add(Value);
		}
		if (Op.Validate && !Op.Validate(OutValues, OutError))
		{
			return false;
		}
		return true;
	}

	class FControlGraphReader
	{
	public:
		FControlGraphReader(const FString& Json, FString& InError)
			: Reader(TJsonReaderFactory<>::Create(Json))
			, Error(InError)
		{
		}

		bool Read(FCirrovaControlGraphDocument& Doc)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("schema_version"), TEXT("nodes"), TEXT("edges")};
			if (!Next() || !Object(Fields, [&](const int32 Field)
			{
				switch (Field)
				{
				case 0: return Version(CirrovaControlGraph::SchemaVersion, Doc.SchemaVersion);
				case 1: return Array(Doc.Nodes, MaxNodes, [&](FCirrovaControlGraphNode& Node) { return Node_(Node); });
				default: return Array(Doc.Edges, MaxEdges, [&](FCirrovaControlGraphEdge& Edge) { return Edge_(Edge); });
				}
			}))
			{
				return false;
			}
			return (!Reader->ReadNext(Token) && Reader->GetErrorMessage().IsEmpty()) || Bad(TEXT("Trailing JSON input."));
		}

	private:
		TSharedRef<TJsonReader<>> Reader;
		FString& Error;
		EJsonNotation Token = EJsonNotation::Error;

		bool Bad(const TCHAR* Reason)
		{
			return Fail(Error, FString::Printf(TEXT("Control graph JSON at %d:%d: %s"), Reader->GetLineNumber(), Reader->GetCharacterNumber(), Reason));
		}

		bool Next()
		{
			return (Reader->ReadNext(Token) && Token != EJsonNotation::Error) || Bad(TEXT("Malformed or truncated JSON."));
		}

		template <SIZE_T N, typename F>
		bool Object(const TCHAR* const (&Fields)[N], F ReadField, const uint32 OptionalMask = 0)
		{
			static_assert(N < 32);
			if (Token != EJsonNotation::ObjectStart) { return Bad(TEXT("Expected object.")); }
			uint32 Seen = 0;
			while (Next())
			{
				if (Token == EJsonNotation::ObjectEnd)
				{
					for (int32 I = 0; I < static_cast<int32>(N); ++I)
					{
						if (!(Seen & (1u << I)) && !(OptionalMask & (1u << I)))
						{
							return Bad(*FString::Printf(TEXT("Missing field '%s'."), Fields[I]));
						}
					}
					return true;
				}
				const FString& Key = Reader->GetIdentifier();
				int32 I = 0;
				while (I < static_cast<int32>(N) && !Key.Equals(Fields[I], ESearchCase::CaseSensitive)) { ++I; }
				if (I == static_cast<int32>(N)) { return Bad(TEXT("Unknown field.")); }
				if (Seen & (1u << I)) { return Bad(*FString::Printf(TEXT("Duplicate field '%s'."), Fields[I])); }
				Seen |= 1u << I;
				if (!ReadField(I)) { return false; }
			}
			return false;
		}

		template <typename T, typename F>
		bool Array(TArray<T>& Items, const int32 Limit, F ReadItem)
		{
			if (Token != EJsonNotation::ArrayStart) { return Bad(TEXT("Expected array.")); }
			while (Next())
			{
				if (Token == EJsonNotation::ArrayEnd) { return true; }
				if (Items.Num() >= Limit) { return Bad(TEXT("Array count exceeds limit.")); }
				if (!ReadItem(Items.AddDefaulted_GetRef())) { return false; }
			}
			return false;
		}

		bool Id(int64& Out)
		{
			if (Token != EJsonNotation::String) { return Bad(TEXT("IDs must be decimal strings.")); }
			const FString& Digits = Reader->GetValueAsString();
			if (Digits.IsEmpty() || Digits.Len() > 19 || Digits[0] == TEXT('0')) { return Bad(TEXT("Expected positive canonical ID.")); }
			int64 Value = 0;
			for (int32 I = 0; I < Digits.Len(); ++I)
			{
				const int32 Digit = Digits[I] - TEXT('0');
				if (Digit < 0 || Digit > 9 || Value > (MAX_int64 - Digit) / 10) { return Bad(TEXT("Invalid or overflowing ID.")); }
				Value = Value * 10 + Digit;
			}
			Out = Value;
			return true;
		}

		bool Version(const int32 Expected, int32& Out)
		{
			if (Token != EJsonNotation::Number || Reader->GetValueAsNumber() != static_cast<double>(Expected))
			{
				return Bad(TEXT("Unsupported version."));
			}
			Out = Expected;
			return true;
		}

		bool Name(FName& Out)
		{
			if (Token != EJsonNotation::String || !IsNameText(Reader->GetValueAsString()))
			{
				return Bad(TEXT("Invalid or overlong name."));
			}
			Out = FName(*Reader->GetValueAsString());
			return true;
		}

		bool Number(double& Out)
		{
			if (Token != EJsonNotation::Number) { return Bad(TEXT("Expected a number.")); }
			Out = Reader->GetValueAsNumber();
			return FMath::IsFinite(Out) || Bad(TEXT("Expected a finite number."));
		}

		bool Integer(int32& Out)
		{
			if (Token != EJsonNotation::Number) { return Bad(TEXT("Expected an integer.")); }
			const double Value = Reader->GetValueAsNumber();
			if (!FMath::IsFinite(Value)
				|| Value < static_cast<double>(TNumericLimits<int32>::Min())
				|| Value > static_cast<double>(TNumericLimits<int32>::Max()))
			{
				return Bad(TEXT("Expected an in-range integer."));
			}
			const int32 Parsed = static_cast<int32>(Value);
			if (static_cast<double>(Parsed) != Value) { return Bad(TEXT("Expected an integer.")); }
			Out = Parsed;
			return true;
		}

		bool Transitions(TArray<FCirrovaControlGraphTransition>& Out)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("from"), TEXT("to"), TEXT("input")};
			return Array(Out, MaxTransitions, [&](FCirrovaControlGraphTransition& Transition)
			{
				return Object(Fields, [&](const int32 Field)
				{
					switch (Field)
					{
					case 0: return Integer(Transition.From);
					case 1: return Integer(Transition.To);
					default: return Integer(Transition.Input);
					}
				});
			});
		}

		bool Parameters(TMap<FName, float>& OutParameters)
		{
			if (Token != EJsonNotation::ObjectStart) { return Bad(TEXT("Expected parameters object.")); }
			while (Next())
			{
				if (Token == EJsonNotation::ObjectEnd) { return true; }
				const FString& Key = Reader->GetIdentifier();
				if (OutParameters.Num() >= MaxParameters || !IsNameText(Key))
				{
					return Bad(TEXT("Invalid parameter name or count."));
				}
				double Value = 0.0;
				if (!Number(Value)) { return false; }
				if (FMath::Abs(Value) > TNumericLimits<float>::Max())
				{
					return Bad(TEXT("Parameter exceeds float range."));
				}
				const FName NameKey(*Key);
				if (OutParameters.Contains(NameKey)) { return Bad(TEXT("Duplicate parameter name.")); }
				OutParameters.Add(NameKey, static_cast<float>(Value));
			}
			return false;
		}

		bool Node_(FCirrovaControlGraphNode& Out)
		{
			static constexpr const TCHAR* Fields[] = {
				TEXT("stable_id"), TEXT("type"), TEXT("operation"), TEXT("parameters"),
				TEXT("channel"), TEXT("sensor"), TEXT("transitions"),
			};
			return Object(Fields, [&](const int32 Field)
			{
				switch (Field)
				{
				case 0: return Id(Out.StableId);
				case 1: return Name(Out.Type);
				case 2: return Name(Out.Operation);
				case 3: return Parameters(Out.Parameters);
				case 4: return Name(Out.Channel);
				case 5: return Name(Out.Sensor);
				default: return Transitions(Out.Transitions);
				}
			}, (1u << 4) | (1u << 5) | (1u << 6));
		}

		bool Edge_(FCirrovaControlGraphEdge& Out)
		{
			static constexpr const TCHAR* Fields[] = {TEXT("stable_id"), TEXT("source_node"), TEXT("source_port"), TEXT("target_node"), TEXT("target_port")};
			return Object(Fields, [&](const int32 Field)
			{
				switch (Field)
				{
				case 0: return Id(Out.StableId);
				case 1: return Id(Out.SourceNode);
				case 2: return Name(Out.SourcePort);
				case 3: return Id(Out.TargetNode);
				default: return Name(Out.TargetPort);
				}
			});
		}
	};
}

struct FCirrovaControlGraph::FImpl
{
	TArray<FControlRuntimeNode> Nodes;
	TMap<int64, int32> OutputIndices;
	TArray<int32> OrderedOutputIndices;
};

FCirrovaControlGraph::FCirrovaControlGraph() = default;
FCirrovaControlGraph::~FCirrovaControlGraph() = default;
FCirrovaControlGraph::FCirrovaControlGraph(FCirrovaControlGraph&&) noexcept = default;
FCirrovaControlGraph& FCirrovaControlGraph::operator=(FCirrovaControlGraph&&) noexcept = default;

bool FCirrovaControlGraphDocument::Validate(FString& OutError) const
{
	using namespace CirrovaControlGraph;
	if (SchemaVersion != CirrovaControlGraph::SchemaVersion)
	{
		return Fail(OutError, TEXT("Expected schema_version 0."));
	}
	if (Nodes.Num() > MaxNodes || Edges.Num() > MaxEdges)
	{
		return Fail(OutError, TEXT("Control graph exceeds the node or edge limit."));
	}

	const FControlOpRegistry& Registry = GetControlOpRegistry();
	TSet<int64> NodeIds;
	NodeIds.Reserve(Nodes.Num());
	TMap<int64, int32> NodeIndexById;
	NodeIndexById.Reserve(Nodes.Num());
	TArray<const FControlOp*> NodeOps;
	NodeOps.Reserve(Nodes.Num());
	TSet<FName> OutputChannels;

	for (int32 Index = 0; Index < Nodes.Num(); ++Index)
	{
		const FCirrovaControlGraphNode& Node = Nodes[Index];
		if (Node.StableId <= 0 || NodeIds.Contains(Node.StableId))
		{
			return Fail(OutError, FString::Printf(TEXT("Invalid or duplicate node ID %lld."), Node.StableId));
		}
		if (!IsNameText(Node.Type.ToString()) || !IsNameText(Node.Operation.ToString()))
		{
			return Fail(OutError, FString::Printf(TEXT("Node %lld has an invalid type or operation name."), Node.StableId));
		}
		const FControlOp* Op = Registry.Find(Node.Type, Node.Operation);
		if (!Op)
		{
			return Fail(OutError, FString::Printf(TEXT("Node %lld: unsupported type '%s' operation '%s'."),
				Node.StableId, *Node.Type.ToString(), *Node.Operation.ToString()));
		}
		if (Node.Parameters.Num() > MaxParameters)
		{
			return Fail(OutError, FString::Printf(TEXT("Node %lld exceeds the parameter limit."), Node.StableId));
		}
		TArray<float> Resolved;
		FString ParameterError;
		if (!ResolveParameters(*Op, Node.Parameters, Resolved, ParameterError))
		{
			return Fail(OutError, FString::Printf(TEXT("Node %lld: %s"), Node.StableId, *ParameterError));
		}
		if (Op->bIsSensor)
		{
			if (Node.Sensor == NAME_None || !IsNameText(Node.Sensor.ToString()))
			{
				return Fail(OutError, FString::Printf(TEXT("Sensor node %lld requires a valid sensor name."), Node.StableId));
			}
		}
		else if (Node.Sensor != NAME_None)
		{
			return Fail(OutError, FString::Printf(TEXT("Node %lld is not a Sensor node and cannot set a sensor."), Node.StableId));
		}
		if (Op->bIsStateMachine)
		{
			if (Node.Transitions.Num() > MaxTransitions)
			{
				return Fail(OutError, FString::Printf(TEXT("Node %lld exceeds the transition limit."), Node.StableId));
			}
			const int32 States = Resolved.Num() > 0 ? FMath::RoundToInt(Resolved[0]) : 1;
			for (const FCirrovaControlGraphTransition& Transition : Node.Transitions)
			{
				if (Transition.From < 0 || Transition.From >= States
					|| Transition.To < 0 || Transition.To >= States
					|| Transition.Input < 0 || Transition.Input > 2)
				{
					return Fail(OutError, FString::Printf(TEXT("Node %lld has an invalid state machine transition."), Node.StableId));
				}
			}
		}
		else if (Node.Transitions.Num() != 0)
		{
			return Fail(OutError, FString::Printf(TEXT("Node %lld is not a StateMachine node and cannot define transitions."), Node.StableId));
		}
		if (Op->bIsOutput)
		{
			if (Node.Channel == NAME_None || !IsNameText(Node.Channel.ToString()))
			{
				return Fail(OutError, FString::Printf(TEXT("Output node %lld requires a valid channel."), Node.StableId));
			}
			if (OutputChannels.Contains(Node.Channel))
			{
				return Fail(OutError, FString::Printf(TEXT("Output node %lld duplicates output binding channel '%s'."),
					Node.StableId, *Node.Channel.ToString()));
			}
			OutputChannels.Add(Node.Channel);
		}
		else if (Node.Channel != NAME_None)
		{
			return Fail(OutError, FString::Printf(TEXT("Node %lld is not an Output node and cannot bind a channel."), Node.StableId));
		}
		NodeIds.Add(Node.StableId);
		NodeIndexById.Add(Node.StableId, Index);
		NodeOps.Add(Op);
	}

	TSet<int64> EdgeIds;
	EdgeIds.Reserve(Edges.Num());
	TMap<int64, uint8> BoundInputs;
	BoundInputs.Reserve(Nodes.Num());
	for (const FCirrovaControlGraphEdge& Edge : Edges)
	{
		if (Edge.StableId <= 0 || EdgeIds.Contains(Edge.StableId))
		{
			return Fail(OutError, FString::Printf(TEXT("Invalid or duplicate edge ID %lld."), Edge.StableId));
		}
		const int32* SourceIndex = NodeIndexById.Find(Edge.SourceNode);
		const int32* TargetIndex = NodeIndexById.Find(Edge.TargetNode);
		if (!SourceIndex || !TargetIndex)
		{
			return Fail(OutError, FString::Printf(TEXT("Edge %lld must bind existing nodes."), Edge.StableId));
		}
		if (Edge.SourcePort != PortOut)
		{
			return Fail(OutError, FString::Printf(TEXT("Edge %lld must use source port '%s'."), Edge.StableId, *PortOut.ToString()));
		}
		const int32 Slot = PortSlot(Edge.TargetPort);
		const FControlOp* TargetOp = NodeOps[*TargetIndex];
		if (Slot == INDEX_NONE || Slot >= TargetOp->InputCount)
		{
			return Fail(OutError, FString::Printf(TEXT("Edge %lld targets an invalid input port '%s' on node %lld."),
				Edge.StableId, *Edge.TargetPort.ToString(), Edge.TargetNode));
		}
		uint8& Mask = BoundInputs.FindOrAdd(Edge.TargetNode);
		const uint8 Bit = static_cast<uint8>(1u << Slot);
		if (Mask & Bit)
		{
			return Fail(OutError, FString::Printf(TEXT("Edge %lld binds an occupied input port '%s' on node %lld."),
				Edge.StableId, *Edge.TargetPort.ToString(), Edge.TargetNode));
		}
		Mask |= Bit;
		EdgeIds.Add(Edge.StableId);
	}

	for (int32 Index = 0; Index < Nodes.Num(); ++Index)
	{
		const int32 InputCount = NodeOps[Index]->InputCount;
		const uint8 Mask = BoundInputs.FindRef(Nodes[Index].StableId);
		for (int32 Slot = 0; Slot < InputCount; ++Slot)
		{
			if ((Mask & (1u << Slot)) == 0)
			{
				return Fail(OutError, FString::Printf(TEXT("Node %lld is missing input '%s'."),
					Nodes[Index].StableId, *SlotPort(Slot).ToString()));
			}
		}
	}

	OutError.Reset();
	return true;
}

bool FCirrovaControlGraphDocument::ToJson(FString& OutJson, FString& OutError) const
{
	using namespace CirrovaControlGraph;
	if (!Validate(OutError)) { return false; }

	const FControlOpRegistry& Registry = GetControlOpRegistry();
	FString Json;
	const auto Writer = TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&Json);
	Writer->WriteObjectStart();
	Writer->WriteValue(TEXT("schema_version"), SchemaVersion);
	Writer->WriteArrayStart(TEXT("nodes"));
	for (const int32 Index : StableOrder(Nodes))
	{
		const FCirrovaControlGraphNode& Node = Nodes[Index];
		const FControlOp* Op = Registry.Find(Node.Type, Node.Operation);
		Writer->WriteObjectStart();
		Writer->WriteValue(TEXT("stable_id"), LexToString(Node.StableId));
		Writer->WriteValue(TEXT("type"), Op ? Op->Type.ToString() : Node.Type.ToString());
		Writer->WriteValue(TEXT("operation"), Op ? Op->Operation.ToString() : Node.Operation.ToString());
		Writer->WriteObjectStart(TEXT("parameters"));
		TArray<TPair<FString, float>> Parameters;
		Parameters.Reserve(Node.Parameters.Num());
		for (const auto& Pair : Node.Parameters)
		{
			Parameters.Emplace(Pair.Key.ToString(), Pair.Value);
		}
		Parameters.Sort([](const TPair<FString, float>& A, const TPair<FString, float>& B)
		{
			return A.Key.Compare(B.Key, ESearchCase::CaseSensitive) < 0;
		});
		for (const auto& Pair : Parameters)
		{
			Writer->WriteValue(Pair.Key, static_cast<double>(Pair.Value));
		}
		Writer->WriteObjectEnd();
		if (Node.Channel != NAME_None)
		{
			Writer->WriteValue(TEXT("channel"), Node.Channel.ToString());
		}
		if (Node.Sensor != NAME_None)
		{
			Writer->WriteValue(TEXT("sensor"), Node.Sensor.ToString());
		}
		if (Node.Transitions.Num() > 0)
		{
			Writer->WriteArrayStart(TEXT("transitions"));
			for (const FCirrovaControlGraphTransition& Transition : Node.Transitions)
			{
				Writer->WriteObjectStart();
				Writer->WriteValue(TEXT("from"), Transition.From);
				Writer->WriteValue(TEXT("to"), Transition.To);
				Writer->WriteValue(TEXT("input"), Transition.Input);
				Writer->WriteObjectEnd();
			}
			Writer->WriteArrayEnd();
		}
		Writer->WriteObjectEnd();
	}
	Writer->WriteArrayEnd();
	Writer->WriteArrayStart(TEXT("edges"));
	for (const int32 Index : StableOrder(Edges))
	{
		const FCirrovaControlGraphEdge& Edge = Edges[Index];
		const int32 Slot = PortSlot(Edge.TargetPort);
		Writer->WriteObjectStart();
		Writer->WriteValue(TEXT("stable_id"), LexToString(Edge.StableId));
		Writer->WriteValue(TEXT("source_node"), LexToString(Edge.SourceNode));
		Writer->WriteValue(TEXT("source_port"), PortOut.ToString());
		Writer->WriteValue(TEXT("target_node"), LexToString(Edge.TargetNode));
		Writer->WriteValue(TEXT("target_port"), (Slot == INDEX_NONE ? Edge.TargetPort : SlotPort(Slot)).ToString());
		Writer->WriteObjectEnd();
	}
	Writer->WriteArrayEnd();
	Writer->WriteObjectEnd();
	if (!Writer->Close() || Json.Len() > MaxJsonChars)
	{
		return Fail(OutError, TEXT("Cannot encode control graph within the JSON size limit."));
	}
	OutJson = MoveTemp(Json);
	return true;
}

bool FCirrovaControlGraphDocument::FromJson(const FString& Json, FCirrovaControlGraphDocument& Out, FString& OutError)
{
	using namespace CirrovaControlGraph;
	if (Json.IsEmpty() || Json.Len() > MaxJsonChars || FCString::Strlen(*Json) != Json.Len())
	{
		return Fail(OutError, TEXT("Empty, oversized or NUL-containing JSON input."));
	}
	FCirrovaControlGraphDocument Candidate;
	FControlGraphReader Parser(Json, OutError);
	if (!Parser.Read(Candidate) || !Candidate.Validate(OutError))
	{
		return false;
	}
	Out = MoveTemp(Candidate);
	return true;
}

bool FCirrovaControlGraph::Compile(const FCirrovaControlGraphDocument& Document, FString& OutError)
{
	using namespace CirrovaControlGraph;
	if (!Document.Validate(OutError)) { return false; }

	struct FCompileEdge
	{
		int64 StableId = 0;
		int32 Source = INDEX_NONE;
		int32 Target = INDEX_NONE;
	};

	TUniquePtr<FImpl> NewImpl = MakeUnique<FImpl>();
	const int32 NodeCount = Document.Nodes.Num();
	NewImpl->Nodes.SetNum(NodeCount);
	TMap<int64, int32> DocIndexById;
	DocIndexById.Reserve(NodeCount);

	for (int32 Index = 0; Index < NodeCount; ++Index)
	{
		const FCirrovaControlGraphNode& SourceNode = Document.Nodes[Index];
		const FControlOp* Op = GetControlOpRegistry().Find(SourceNode.Type, SourceNode.Operation);
		if (!Op)
		{
			return Fail(OutError, FString::Printf(TEXT("Node %lld is not registered."), SourceNode.StableId));
		}
		FControlRuntimeNode& Node = NewImpl->Nodes[Index];
		Node.StableId = SourceNode.StableId;
		Node.Op = Op;
		Node.Channel = SourceNode.Channel;
		Node.Sensor = SourceNode.Sensor;
		Node.Transitions = SourceNode.Transitions;
		FString ParameterError;
		if (!ResolveParameters(*Op, SourceNode.Parameters, Node.Parameters, ParameterError))
		{
			return Fail(OutError, FString::Printf(TEXT("Node %lld: %s"), SourceNode.StableId, *ParameterError));
		}
		Op->Init(Node.Parameters, Node);
		DocIndexById.Add(SourceNode.StableId, Index);
	}

	TArray<FCompileEdge> Edges;
	Edges.Reserve(Document.Edges.Num());
	for (const FCirrovaControlGraphEdge& Edge : Document.Edges)
	{
		const int32* SourceIndex = DocIndexById.Find(Edge.SourceNode);
		const int32* TargetIndex = DocIndexById.Find(Edge.TargetNode);
		const int32 Slot = PortSlot(Edge.TargetPort);
		if (!SourceIndex || !TargetIndex || Slot == INDEX_NONE)
		{
			return Fail(OutError, FString::Printf(TEXT("Edge %lld references a missing node or port."), Edge.StableId));
		}
		NewImpl->Nodes[*TargetIndex].InputNodes[Slot] = *SourceIndex;
		Edges.Add(FCompileEdge{Edge.StableId, *SourceIndex, *TargetIndex});
	}

	TArray<TArray<int32>> Adjacency;
	Adjacency.SetNum(NodeCount);
	TArray<int32> Indegree;
	Indegree.Init(0, NodeCount);
	for (const FCompileEdge& Edge : Edges)
	{
		if (NewImpl->Nodes[Edge.Target].Op->bBreaksFeedback) { continue; }
		Adjacency[Edge.Source].Add(Edge.Target);
		++Indegree[Edge.Target];
	}

	TArray<int32> TopoOrder;
	TopoOrder.Reserve(NodeCount);
	TArray<bool> Done;
	Done.Init(false, NodeCount);
	for (int32 Step = 0; Step < NodeCount; ++Step)
	{
		int32 Best = INDEX_NONE;
		for (int32 Index = 0; Index < NodeCount; ++Index)
		{
			if (!Done[Index] && Indegree[Index] == 0
				&& (Best == INDEX_NONE || NewImpl->Nodes[Index].StableId < NewImpl->Nodes[Best].StableId))
			{
				Best = Index;
			}
		}
		if (Best == INDEX_NONE) { break; }
		Done[Best] = true;
		TopoOrder.Add(Best);
		for (const int32 Next : Adjacency[Best]) { --Indegree[Next]; }
	}

	if (TopoOrder.Num() != NodeCount)
	{
		FString NodeList;
		for (int32 Index = 0; Index < NodeCount; ++Index)
		{
			if (Done[Index]) { continue; }
			if (!NodeList.IsEmpty()) { NodeList += TEXT(", "); }
			NodeList += FString::Printf(TEXT("%lld"), NewImpl->Nodes[Index].StableId);
		}
		FString EdgeList;
		for (const FCompileEdge& Edge : Edges)
		{
			if (NewImpl->Nodes[Edge.Target].Op->bBreaksFeedback || Done[Edge.Source] || Done[Edge.Target]) { continue; }
			if (!EdgeList.IsEmpty()) { EdgeList += TEXT(", "); }
			EdgeList += FString::Printf(TEXT("%lld"), Edge.StableId);
		}
		return Fail(OutError, FString::Printf(
			TEXT("控制图存在反馈环：节点 [%s] 的依赖边 [%s] 未经过 Memory/Delay 断点；请在每个反馈环中加入 Control/Delay 或 Control/Memory 节点。"),
			*NodeList, *EdgeList));
	}

	TArray<int32> DocToTopo;
	DocToTopo.Init(INDEX_NONE, NodeCount);
	TArray<FControlRuntimeNode> OrderedNodes;
	OrderedNodes.Reserve(NodeCount);
	for (int32 TopoIndex = 0; TopoIndex < TopoOrder.Num(); ++TopoIndex)
	{
		const int32 DocIndex = TopoOrder[TopoIndex];
		DocToTopo[DocIndex] = TopoIndex;
		OrderedNodes.Add(MoveTemp(NewImpl->Nodes[DocIndex]));
	}
	for (FControlRuntimeNode& Node : OrderedNodes)
	{
		for (int32 Slot = 0; Slot < 3; ++Slot)
		{
			const int32 SourceDocIndex = Node.InputNodes[Slot];
			Node.InputNodes[Slot] = SourceDocIndex == INDEX_NONE ? INDEX_NONE : DocToTopo[SourceDocIndex];
		}
	}
	NewImpl->Nodes = MoveTemp(OrderedNodes);

	for (int32 Index = 0; Index < NewImpl->Nodes.Num(); ++Index)
	{
		const FControlRuntimeNode& Node = NewImpl->Nodes[Index];
		if (!Node.Op->bIsOutput) { continue; }
		NewImpl->OutputIndices.Add(Node.StableId, Index);
		NewImpl->OrderedOutputIndices.Add(Index);
	}
	const TArray<FControlRuntimeNode>& SortedNodes = NewImpl->Nodes;
	NewImpl->OrderedOutputIndices.Sort([&SortedNodes](const int32 A, const int32 B)
	{
		return SortedNodes[A].StableId < SortedNodes[B].StableId;
	});

	Impl = MoveTemp(NewImpl);
	OutError.Reset();
	return true;
}

void FCirrovaControlGraph::MigrateStateFrom(const FCirrovaControlGraph& Previous)
{
	using namespace CirrovaControlGraph;
	if (!Impl || !Previous.Impl) { return; }

	TMap<int64, const FControlRuntimeNode*> PreviousById;
	PreviousById.Reserve(Previous.Impl->Nodes.Num());
	for (const FControlRuntimeNode& Node : Previous.Impl->Nodes)
	{
		PreviousById.Add(Node.StableId, &Node);
	}

	const FControlOp* PidOp = FindBuiltInOp(TypeControl, TEXT("PID"));
	const FControlOp* DelayOp = FindBuiltInOp(TypeControl, TEXT("Delay"));
	const FControlOp* MemoryOp = FindBuiltInOp(TypeControl, TEXT("Memory"));
	const FControlOp* FilterOp = FindBuiltInOp(TypeControl, TEXT("Filter"));
	const FControlOp* RateLimitOp = FindBuiltInOp(TypeControl, TEXT("RateLimit"));
	const FControlOp* StateMachineOp = FindBuiltInOp(TypeControl, TEXT("StateMachine"));
	const FControlOp* LatchOp = FindBuiltInOp(TypeLogic, TEXT("Latch"));
	const FControlOp* TimerOp = FindBuiltInOp(TypeLogic, TEXT("Timer"));
	const FControlOp* CounterOp = FindBuiltInOp(TypeLogic, TEXT("Counter"));
	const FControlOp* SequencerOp = FindBuiltInOp(TypeLogic, TEXT("Sequencer"));
	const FControlOp* HysteresisOp = FindBuiltInOp(TypeLogic, TEXT("Hysteresis"));
	for (FControlRuntimeNode& Node : Impl->Nodes)
	{
		const FControlRuntimeNode* const* Found = PreviousById.Find(Node.StableId);
		if (!Found || !*Found) { continue; }
		const FControlRuntimeNode& Source = **Found;
		if (Source.Op != Node.Op) { continue; }

		if (Node.Op == PidOp)
		{
			Node.Output = Source.Output;
			Node.Cursor = Source.Cursor;
			if (Source.State.Num() == 3 && Node.State.Num() == 3) { Node.State = Source.State; }
			continue;
		}

		if (Node.Op == DelayOp)
		{
			// Steps changes alter the buffer length; keep the freshly compiled initial state and output.
			if (Source.State.Num() == Node.State.Num())
			{
				Node.State = Source.State;
				Node.Cursor = Source.Cursor;
				Node.Output = Source.Output;
			}
			continue;
		}

		if (Node.Op == MemoryOp || Node.Op == LatchOp)
		{
			if (Source.State.Num() == Node.State.Num())
			{
				Node.State = Source.State;
				Node.Cursor = Source.Cursor;
				Node.Output = Source.Output;
			}
			continue;
		}

		if (Node.Op == StateMachineOp)
		{
			if (SameParameters(Node.Parameters, Source.Parameters) && Node.Transitions == Source.Transitions
				&& Source.State.Num() == Node.State.Num())
			{
				Node.State = Source.State;
				Node.Cursor = Source.Cursor;
				Node.Output = Source.Output;
			}
			continue;
		}

		if (Node.Op == FilterOp || Node.Op == RateLimitOp || Node.Op == TimerOp
			|| Node.Op == CounterOp || Node.Op == SequencerOp || Node.Op == HysteresisOp)
		{
			if (SameParameters(Node.Parameters, Source.Parameters) && Source.State.Num() == Node.State.Num())
			{
				Node.State = Source.State;
				Node.Cursor = Source.Cursor;
				Node.Output = Source.Output;
			}
			continue;
		}

		Node.Output = Source.Output;
	}
}

void FCirrovaControlGraph::Evaluate(const float DeltaTime, const FCirrovaControlInputs& Inputs)
{
	if (!Impl) { return; }
	if (!FMath::IsFinite(DeltaTime) || DeltaTime <= 0.0f) { return; }

	FCirrovaControlInputs Sanitized = Inputs;
	SanitizeInputs(Sanitized);

	const int32 NodeCount = Impl->Nodes.Num();
	for (int32 Index = 0; Index < NodeCount; ++Index)
	{
		FControlRuntimeNode& Node = Impl->Nodes[Index];
		float InputValues[3] = {0.0f, 0.0f, 0.0f};
		for (int32 Slot = 0; Slot < 3; ++Slot)
		{
			const int32 SourceIndex = Node.InputNodes[Slot];
			if (Impl->Nodes.IsValidIndex(SourceIndex))
			{
				InputValues[Slot] = Impl->Nodes[SourceIndex].Output;
			}
		}
		Node.Op->Evaluate(Node, InputValues, Sanitized, DeltaTime);
		if (!FMath::IsFinite(Node.Output)) { Node.Output = 0.0f; }
		for (float& StateValue : Node.State)
		{
			if (!FMath::IsFinite(StateValue)) { StateValue = 0.0f; }
		}
	}

	for (int32 Index = 0; Index < NodeCount; ++Index)
	{
		FControlRuntimeNode& Node = Impl->Nodes[Index];
		if (Node.Op->WriteBack)
		{
			Node.Op->WriteBack(Node, Impl->Nodes);
		}
	}
}

bool FCirrovaControlGraph::GetOutput(const int64 OutputStableId, float& OutValue) const
{
	if (!Impl) { return false; }
	const int32* Index = Impl->OutputIndices.Find(OutputStableId);
	if (!Index || !Impl->Nodes.IsValidIndex(*Index)) { return false; }
	OutValue = Impl->Nodes[*Index].Output;
	return true;
}

void FCirrovaControlGraph::ForEachOutput(TFunctionRef<void(FName Channel, float Value)> Visitor) const
{
	if (!Impl) { return; }
	for (const int32 Index : Impl->OrderedOutputIndices)
	{
		const FControlRuntimeNode& Node = Impl->Nodes[Index];
		Visitor(Node.Channel, Node.Output);
	}
}

bool FCirrovaControlGraph::IsCompiled() const
{
	return Impl.IsValid();
}

int32 FCirrovaControlGraph::GetNodeCount() const
{
	return Impl ? Impl->Nodes.Num() : 0;
}

FName CirrovaControlGraph::CanonicalParameterName(const FName Type, const FName Operation, const FName Parameter)
{
	const FControlOp* Op = GetControlOpRegistry().Find(Type, Operation);
	if (!Op) { return Parameter; }
	for (const FControlParam& Param : Op->Parameters)
	{
		if (Param.Name == Parameter) { return Param.Name; }
	}
	return Parameter;
}
