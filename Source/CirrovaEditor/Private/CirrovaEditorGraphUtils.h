#pragma once

#include "CoreMinimal.h"
#include "CirrovaAuthoring.h"
#include "CirrovaInputContract.h"
#include "CirrovaModule.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaSimulationTypes.h"
#include "UObject/Class.h"

/** 编辑器内共享的模块图访问与文本辅助；不持有状态。 */
namespace CirrovaEditorGraph
{
	inline FName SourceValuePort()
	{
		return FName(TEXT("Value"));
	}

	inline const UCirrovaModuleGraph* GetGraph(const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot)
	{
		return Snapshot.GetModuleGraph();
	}

	inline FCirrovaGraphModule* FindModule(UCirrovaModuleGraph* Graph, const int64 StableId)
	{
		return Graph ? Graph->FindModule(StableId) : nullptr;
	}

	inline const FCirrovaGraphModule* FindModule(const UCirrovaModuleGraph* Graph, const int64 StableId)
	{
		return Graph ? Graph->FindModule(StableId) : nullptr;
	}

	inline const FCirrovaGraphSource* FindSource(const UCirrovaModuleGraph* Graph, const int64 StableId)
	{
		if (!Graph)
		{
			return nullptr;
		}
		return Graph->Sources.FindByPredicate([StableId](const FCirrovaGraphSource& Source)
		{
			return Source.StableId == StableId;
		});
	}

	inline const FCirrovaGraphEdge* FindEdge(const UCirrovaModuleGraph* Graph, const int64 EdgeId)
	{
		if (!Graph)
		{
			return nullptr;
		}
		return Graph->Edges.FindByPredicate([EdgeId](const FCirrovaGraphEdge& Edge)
		{
			return Edge.StableId == EdgeId;
		});
	}

	inline FString DescribeModuleCategory(const FName Category)
	{
		if (Category.IsNone())
		{
			return FString(TEXT("其他"));
		}
		static const TMap<FName, FString> Names = {
			{ FName(TEXT("Chassis")), FString(TEXT("车体")) },
			{ FName(TEXT("Powertrain")), FString(TEXT("动力")) },
			{ FName(TEXT("Drivetrain")), FString(TEXT("传动")) },
			{ FName(TEXT("RunningGear")), FString(TEXT("行走")) },
			{ FName(TEXT("Aerodynamics")), FString(TEXT("空气动力")) },
			{ FName(TEXT("GameplayDevice")), FString(TEXT("玩法装置")) },
			{ FName(TEXT("Sensor")), FString(TEXT("仪表与观测")) },
			{ FName(TEXT("Substance")), FString(TEXT("物质")) },
			{ FName(TEXT("Presentation")), FString(TEXT("表现")) },
			{ FName(TEXT("Signal")), FString(TEXT("信号")) },
			{ FName(TEXT("Constraint")), FString(TEXT("约束")) },
			{ FName(TEXT("Other")), FString(TEXT("其他")) },
		};
		if (const FString* Name = Names.Find(Category))
		{
			return *Name;
		}
		return Category.ToString();
	}

	inline FString DescribeInputContractValueType(const ECirrovaInputContractValueType Type)
	{
		switch (Type)
		{
		case ECirrovaInputContractValueType::Bool: return FString(TEXT("Bool"));
		case ECirrovaInputContractValueType::Int: return FString(TEXT("Int"));
		case ECirrovaInputContractValueType::Float: return FString(TEXT("Float"));
		case ECirrovaInputContractValueType::Vector2D: return FString(TEXT("Vector2D"));
		case ECirrovaInputContractValueType::Vector3D: return FString(TEXT("Vector3D"));
		default: return FString(TEXT("未知类型"));
		}
	}

	inline FString DescribeInputContractDefault(const FCirrovaInputContractEntry& Entry)
	{
		switch (Entry.Type)
		{
		case ECirrovaInputContractValueType::Vector2D:
			return FString::Printf(TEXT("(%.3f, %.3f)"), Entry.DefaultVector.X, Entry.DefaultVector.Y);
		case ECirrovaInputContractValueType::Vector3D:
			return Entry.DefaultVector.ToString();
		case ECirrovaInputContractValueType::Bool:
			return Entry.DefaultScalar != 0.0f ? FString(TEXT("true")) : FString(TEXT("false"));
		case ECirrovaInputContractValueType::Int:
			return FString::FromInt(FMath::RoundToInt(Entry.DefaultScalar));
		default:
			return FString::Printf(TEXT("%.3f"), Entry.DefaultScalar);
		}
	}

	inline FString GetModuleDisplayName(const UCirrovaModule* Module)
	{
		if (!Module)
		{
			return FString(TEXT("缺少模块实例"));
		}
		if (!Module->DisplayName.IsEmpty())
		{
			return Module->DisplayName.ToString();
		}
		return Module->TypeId.IsNone() ? Module->GetClass()->GetName() : Module->TypeId.ToString();
	}

	inline FName DefaultRoleName(const FName SlotName, const int64 ModuleStableId)
	{
		return FName(*FString::Printf(TEXT("%s.%lld"), *SlotName.ToString(), ModuleStableId));
	}

	inline FName GetEffectiveRoleName(const FCirrovaGraphModule& Module, const FName SlotName)
	{
		for (const FCirrovaModuleRoleBinding& Binding : Module.RoleBindings)
		{
			if (Binding.SlotName == SlotName && !Binding.RoleName.IsNone())
			{
				return Binding.RoleName;
			}
		}
		return DefaultRoleName(SlotName, Module.StableId);
	}

	inline bool IsVectorContractType(const ECirrovaInputContractValueType Type)
	{
		return Type == ECirrovaInputContractValueType::Vector2D
			|| Type == ECirrovaInputContractValueType::Vector3D;
	}
}
