#include "CirrovaInputContract.h"

namespace
{
	FCirrovaInputContractEntry MakeInputEntry(
		const TCHAR* Name,
		const ECirrovaInputContractValueType Type,
		const float Min,
		const float Max,
		const float Default,
		const TCHAR* Unit,
		const TCHAR* Semantics,
		const TCHAR* Description,
		const bool bOneShot = false,
		const bool bContinuous = true
	)
	{
		FCirrovaInputContractEntry Entry;
		Entry.Name = FName(Name);
		Entry.Type = Type;
		Entry.MinValue = Min;
		Entry.MaxValue = Max;
		Entry.DefaultScalar = Default;
		Entry.Unit = Unit;
		Entry.Semantics = FText::FromString(Semantics);
		Entry.Description = FText::FromString(Description);
		Entry.bOneShot = bOneShot;
		Entry.bContinuous = bContinuous;
		return Entry;
	}
}

TArray<FCirrovaInputContractEntry> CirrovaInputContract::BuildDefaultContract()
{
	TArray<FCirrovaInputContractEntry> Entries;
	Entries.Reserve(17);
	Entries.Add(MakeInputEntry(TEXT("Throttle"), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("油门开度"), TEXT("油门输入：0 为无动力，1 为全油门。")));
	Entries.Add(MakeInputEntry(TEXT("Steering"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("转向输入"), TEXT("转向输入：-1 为左满舵，1 为右满舵。")));
	Entries.Add(MakeInputEntry(TEXT("Brake"), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("制动输入"), TEXT("制动输入：0 为松开，1 为全力制动。")));
	Entries.Add(MakeInputEntry(TEXT("Handbrake"), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("手刹输入"), TEXT("手刹输入：0 为松开，1 为拉紧。")));
	Entries.Add(MakeInputEntry(TEXT("Clutch"), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("离合器接合"), TEXT("离合器接合程度：0 为分离，1 为完全接合。")));
	Entries.Add(MakeInputEntry(TEXT("Boost"), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("增压输入"), TEXT("增压/加力输入：0 为关闭，1 为全开。")));
	Entries.Add(MakeInputEntry(TEXT("Pitch"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("俯仰输入"), TEXT("俯仰控制输入：-1 为低头，1 为抬头。")));
	Entries.Add(MakeInputEntry(TEXT("Roll"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("横滚输入"), TEXT("横滚控制输入：-1 为左滚，1 为右滚。")));
	Entries.Add(MakeInputEntry(TEXT("Yaw"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("偏航输入"), TEXT("偏航控制输入：-1 为左偏，1 为右偏。")));
	Entries.Add(MakeInputEntry(TEXT("Gear"), ECirrovaInputContractValueType::Int, -1.0f, 8.0f, 1.0f,
		TEXT("挡"), TEXT("挡位输入"), TEXT("挡位输入：-1 为倒挡，0 为空挡，1 以上为前进挡。")));
	Entries.Add(MakeInputEntry(TEXT("Reverse"), ECirrovaInputContractValueType::Bool, 0.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("倒挡请求"), TEXT("倒挡请求：true 表示请求倒挡。")));
	Entries.Add(MakeInputEntry(TEXT("ChangeUp"), ECirrovaInputContractValueType::Bool, 0.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("升挡触发"), TEXT("升挡一次性触发输入。"), true, false));
	Entries.Add(MakeInputEntry(TEXT("ChangeDown"), ECirrovaInputContractValueType::Bool, 0.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("降挡触发"), TEXT("降挡一次性触发输入。"), true, false));
	Entries.Add(MakeInputEntry(TEXT("TransmissionNeutral"), ECirrovaInputContractValueType::Bool, 0.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("空挡请求"), TEXT("空挡请求：true 表示切换到空挡。")));
	Entries.Add(MakeInputEntry(TEXT("EngineEnabled"), ECirrovaInputContractValueType::Bool, 0.0f, 1.0f, 1.0f,
		TEXT(""), TEXT("发动机启用"), TEXT("发动机启用开关：true 表示允许点火运行。")));
	Entries.Add(MakeInputEntry(TEXT("LeftTrackRatio"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("左履带输入"), TEXT("左履带/左轮组驱动比例输入。")));
	Entries.Add(MakeInputEntry(TEXT("RightTrackRatio"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f,
		TEXT(""), TEXT("右履带输入"), TEXT("右履带/右轮组驱动比例输入。")));
	return Entries;
}
