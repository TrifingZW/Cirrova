#pragma once

#include "CoreMinimal.h"
#include "CirrovaObservation.h"
#include "CirrovaOutputContract.h"
#include "CirrovaSimulationIds.h"

/**
 * GT 侧计划与采样结构。
 *
 * 只描述编译后的观测、输出声明、表现项摘要与行为槽位；不持有运行态 UObject。
 */
namespace CirrovaTopology
{
	enum class EObservationKind : uint8
	{
		RotationalOmega,
		RotationalAngle,
		ScalarSignal,
	};

	/** 输出声明：供 GT 计划/表现消费，不要求 PT 分配 UObject。 */
	struct FCirrovaOutputSpec
	{
		FName StableKey;
		ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;
		ECirrovaOutputUnit Unit = ECirrovaOutputUnit::None;
		bool bContinuous = true;
		bool bRequiresConnection = false;
		FString Semantics;
	};

	/** 编译后只读观测（GT 计划）。 */
	struct FCirrovaGtObservation
	{
		FName StableKey;
		FName Node;
		FName Port;
		EObservationKind Kind = EObservationKind::RotationalOmega;
		ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;
		ECirrovaOutputUnit Unit = ECirrovaOutputUnit::RadiansPerSecond;
		bool bPrimaryTachometer = false;
		bool bContinuous = true;
	};

	/** GT 计划中的模块输出声明。 */
	struct FCirrovaGtModuleOutput
	{
		FName ModuleType;
		FName Key;
		ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;
		ECirrovaOutputUnit Unit = ECirrovaOutputUnit::None;
		bool bContinuous = true;
		bool bRequiresConnection = false;
	};

	/** GT 计划中的表现项摘要：只保留索引与类型，不持有 UObject 目标指针。 */
	struct FCirrovaGtPresentationEntry
	{
		int32 BindingIndex = INDEX_NONE;
		FName BindingName;
		FName RoleName;
		uint8 Source = 0;
		uint8 TargetKind = 0;
		bool bEnabled = true;
	};

	/** GT 计划中的行为槽位声明；未绑定行为模板时为空表。 */
	struct FCirrovaGtBehaviorSlot
	{
		FName BehaviorId;
		FName TemplateId;
		FName ModuleType;
		int64 ModuleStableId = 0;
		int32 Order = 0;
		bool bRequiresPhysicsModule = true;
		bool bActive = false;
	};

	/** 纯 GT 计划：只读观测、输出声明、表现项摘要与行为槽位；不进入 PT 快照。 */
	struct FCirrovaGtPlan
	{
		uint64 Revision = 0;
		uint64 LayoutId = 0;
		TArray<FCirrovaGtObservation> Observations;
		TArray<FCirrovaOutputSpec> Outputs;
		TArray<FCirrovaGtModuleOutput> ModuleOutputs;
		TArray<FCirrovaGtPresentationEntry> Presentation;
		TArray<FCirrovaGtBehaviorSlot> Behaviors;
		TArray<FName> CapabilityDependencies;
	};

	/** PT 采样描述：仅含数值端口与单位/阶段，不含 UObject 或字段路径。 */
	struct FCirrovaPtSampleBinding
	{
		FName StableKey;
		CirrovaSimulation::FPortId Port;
		EObservationKind Kind = EObservationKind::RotationalOmega;
		ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;
		ECirrovaOutputUnit Unit = ECirrovaOutputUnit::RadiansPerSecond;
		bool bValidOnlyWhenConnected = false;
	};
}

using FCirrovaGtObservation = CirrovaTopology::FCirrovaGtObservation;
using FCirrovaGtModuleOutput = CirrovaTopology::FCirrovaGtModuleOutput;
using FCirrovaGtPresentationEntry = CirrovaTopology::FCirrovaGtPresentationEntry;
using FCirrovaGtBehaviorSlot = CirrovaTopology::FCirrovaGtBehaviorSlot;
using FCirrovaGtPlan = CirrovaTopology::FCirrovaGtPlan;
using FCirrovaPtSampleBinding = CirrovaTopology::FCirrovaPtSampleBinding;
using FCirrovaOutputSpec = CirrovaTopology::FCirrovaOutputSpec;
