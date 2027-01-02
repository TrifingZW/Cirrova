#include "CirrovaDefaultGraph.h"

#include "CirrovaBuiltInModules.h"
#include "CirrovaEditorGraphUtils.h"
#include "CirrovaInputContract.h"

namespace
{
	constexpr int64 ChassisId = 1;
	constexpr int64 EngineId = 2;
	constexpr int64 DriveshaftId = 3;
	constexpr int64 SuspensionBaseId = 4;
	constexpr int64 SteeringKnuckleBaseId = 8;
	constexpr int64 WheelBaseId = 12;
	constexpr int64 ThrottleSourceId = 101;
	constexpr int64 BrakeSourceId = 102;
	constexpr int64 SteeringSourceId = 103;

	FString DescribeSessionFailure(const CirrovaAuthoring::FCirrovaAuthoringSession& Session, const TCHAR* Fallback)
	{
		const FString Text = CirrovaAuthoring::Diagnostics::JoinText(
			Session.GetLastDiagnostics(),
			TEXT("；"));
		return Text.IsEmpty() ? FString(Fallback) : Text;
	}
}

bool CirrovaEditor::BuildDefaultFourWheelGraph(CirrovaAuthoring::FCirrovaAuthoringSession& Session, FString& OutError)
{
	OutError.Reset();
	const CirrovaAuthoring::FCirrovaAuthoringSnapshot Original = Session.GetSnapshot();
	const UCirrovaModuleGraph* Graph = Original.GetModuleGraph();
	if (!Graph)
	{
		OutError = TEXT("载具定义缺少模块图。");
		return false;
	}
	if (!Graph->Modules.IsEmpty() || !Graph->Sources.IsEmpty() || !Graph->Edges.IsEmpty())
	{
		OutError = TEXT("图中已有节点，无法生成默认四轮模块图。");
		return false;
	}

	const auto Fail = [&Session, &Original, &OutError](const FString& Message)
	{
		Session.InitializeFromSnapshot(Original);
		OutError = Message;
		return false;
	};

	if (Original.InputContract.IsEmpty())
	{
		if (!Session.SetInputContract(CirrovaInputContract::BuildDefaultContract()))
		{
			return Fail(DescribeSessionFailure(Session, TEXT("无法初始化默认输入契约。")));
		}
	}
	const TArray<FCirrovaInputContractEntry> Contract = Session.GetSnapshot().InputContract;
	const auto HasChannel = [&Contract](const FName Channel)
	{
		return Contract.ContainsByPredicate([Channel](const FCirrovaInputContractEntry& Entry)
		{
			return Entry.Name == Channel;
		});
	};

	const auto AddModule = [&Session](UClass* ModuleClass, const int64 StableId, const FVector& Location)
	{
		return Session.CreateModule(
			ModuleClass,
			StableId,
			FTransform(FRotator::ZeroRotator, Location));
	};

	if (!AddModule(UChassisModule::StaticClass(), ChassisId, FVector::ZeroVector))
	{
		return Fail(DescribeSessionFailure(Session, TEXT("无法创建车体模块。")));
	}
	if (!AddModule(UEngineModule::StaticClass(), EngineId, FVector::ZeroVector))
	{
		return Fail(DescribeSessionFailure(Session, TEXT("无法创建发动机模块。")));
	}
	if (!AddModule(UDriveshaftModule::StaticClass(), DriveshaftId, FVector::ZeroVector))
	{
		return Fail(DescribeSessionFailure(Session, TEXT("无法创建传动轴模块。")));
	}

	const FVector WheelLocations[4] = {
		FVector(140.0, -80.0, 0.0),
		FVector(140.0, 80.0, 0.0),
		FVector(-140.0, -80.0, 0.0),
		FVector(-140.0, 80.0, 0.0)
	};
	for (int32 Index = 0; Index < 4; ++Index)
	{
		if (!AddModule(USuspensionModule::StaticClass(), SuspensionBaseId + Index, WheelLocations[Index]))
		{
			return Fail(DescribeSessionFailure(Session, TEXT("无法创建悬挂模块。")));
		}
		if (!AddModule(USteeringKnuckleModule::StaticClass(), SteeringKnuckleBaseId + Index, WheelLocations[Index]))
		{
			return Fail(DescribeSessionFailure(Session, TEXT("无法创建转向节模块。")));
		}
		if (!AddModule(UWheelModule::StaticClass(), WheelBaseId + Index, WheelLocations[Index]))
		{
			return Fail(DescribeSessionFailure(Session, TEXT("无法创建车轮模块。")));
		}
		if (Index < 2
			&& !Session.SetModuleParameter(WheelBaseId + Index, FName(TEXT("bSteerable")), 1.0f))
		{
			return Fail(DescribeSessionFailure(Session, TEXT("无法设置前轮转向属性。")));
		}
	}

	int64 ThrottleSource = 0;
	int64 BrakeSource = 0;
	int64 SteeringSource = 0;
	const auto AddSource = [&Session, &HasChannel](const FName Channel, const int64 PreferredId, int64& OutId)
	{
		OutId = 0;
		if (!HasChannel(Channel))
		{
			return true;
		}
		return Session.CreateSource(Channel, PreferredId, &OutId);
	};
	if (!AddSource(FName(TEXT("Throttle")), ThrottleSourceId, ThrottleSource))
	{
		return Fail(DescribeSessionFailure(Session, TEXT("无法创建油门输入源。")));
	}
	if (!AddSource(FName(TEXT("Brake")), BrakeSourceId, BrakeSource))
	{
		return Fail(DescribeSessionFailure(Session, TEXT("无法创建制动输入源。")));
	}
	if (!AddSource(FName(TEXT("Steering")), SteeringSourceId, SteeringSource))
	{
		return Fail(DescribeSessionFailure(Session, TEXT("无法创建转向输入源。")));
	}

	const auto AddEdge = [&Session](
		const int64 SourceNodeId,
		const TCHAR* SourcePortName,
		const int64 TargetNodeId,
		const TCHAR* TargetPortName)
	{
		return Session.CreateEdge(
			SourceNodeId,
			FName(SourcePortName),
			TargetNodeId,
			FName(TargetPortName));
	};

	if (!AddEdge(EngineId, TEXT("shaft"), DriveshaftId, TEXT("in")))
	{
		return Fail(DescribeSessionFailure(Session, TEXT("无法连接发动机与传动轴。")));
	}
	for (int32 Index = 0; Index < 4; ++Index)
	{
		const int64 SuspensionId = SuspensionBaseId + Index;
		const int64 KnuckleId = SteeringKnuckleBaseId + Index;
		const int64 WheelId = WheelBaseId + Index;
		if (!AddEdge(ChassisId, TEXT("mount"), SuspensionId, TEXT("top")))
		{
			return Fail(DescribeSessionFailure(Session, TEXT("无法连接车体与悬挂。")));
		}
		if (!AddEdge(SuspensionId, TEXT("bottom"), KnuckleId, TEXT("top")))
		{
			return Fail(DescribeSessionFailure(Session, TEXT("无法连接悬挂与转向节。")));
		}
		if (!AddEdge(KnuckleId, TEXT("bottom"), WheelId, TEXT("mount")))
		{
			return Fail(DescribeSessionFailure(Session, TEXT("无法连接转向节与车轮空间接口。")));
		}
		if (!AddEdge(KnuckleId, TEXT("shaft"), WheelId, TEXT("shaft")))
		{
			return Fail(DescribeSessionFailure(Session, TEXT("无法连接转向节与车轮旋转接口。")));
		}
		const FString OutPortName = FString::Printf(TEXT("out%d"), Index);
		if (!Session.CreateEdge(DriveshaftId, FName(*OutPortName), WheelId, FName(TEXT("shaft"))))
		{
			return Fail(DescribeSessionFailure(Session, TEXT("无法连接传动轴与车轮。")));
		}
		if (ThrottleSource > 0 && Index == 0)
		{
			if (!Session.CreateEdge(ThrottleSource, CirrovaEditorGraph::SourceValuePort(), EngineId, FName(TEXT("throttle"))))
			{
				return Fail(DescribeSessionFailure(Session, TEXT("无法连接油门输入源。")));
			}
		}
		if (BrakeSource > 0 && !Session.CreateEdge(BrakeSource, CirrovaEditorGraph::SourceValuePort(), KnuckleId, FName(TEXT("brake"))))
		{
			return Fail(DescribeSessionFailure(Session, TEXT("无法连接制动输入源。")));
		}
		if (SteeringSource > 0 && !Session.CreateEdge(SteeringSource, CirrovaEditorGraph::SourceValuePort(), KnuckleId, FName(TEXT("steering"))))
		{
			return Fail(DescribeSessionFailure(Session, TEXT("无法连接转向输入源。")));
		}
	}

	if (!Session.SetModuleRoleName(ChassisId, FName(TEXT("Chassis")), FName(TEXT("Chassis"))))
	{
		return Fail(DescribeSessionFailure(Session, TEXT("无法设置车体角色名。")));
	}
	if (!Session.SetModuleRoleName(EngineId, FName(TEXT("Engine")), FName(TEXT("Engine"))))
	{
		return Fail(DescribeSessionFailure(Session, TEXT("无法设置发动机角色名。")));
	}
	if (!Session.SetModuleRoleName(DriveshaftId, FName(TEXT("Shaft")), FName(TEXT("Driveshaft"))))
	{
		return Fail(DescribeSessionFailure(Session, TEXT("无法设置传动轴角色名。")));
	}
	const TCHAR* WheelRoleNames[4] = {
		TEXT("FrontLeft"),
		TEXT("FrontRight"),
		TEXT("RearLeft"),
		TEXT("RearRight")
	};
	for (int32 Index = 0; Index < 4; ++Index)
	{
		if (!Session.SetModuleRoleName(
			WheelBaseId + Index,
			FName(TEXT("Wheel")),
			FName(WheelRoleNames[Index])))
		{
			return Fail(DescribeSessionFailure(Session, TEXT("无法设置车轮角色名。")));
		}
	}
	return true;
}
