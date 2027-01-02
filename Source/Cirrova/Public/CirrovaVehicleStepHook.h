#pragma once

#include "CoreMinimal.h"
#include "CirrovaCommandBuffer.h"

struct FCirrovaResolvedVehicleSettings;

/** 阶段钩子的只读车辆状态视图（纯 POD，不暴露 Chaos/UObject 指针）。 */
struct FCirrovaVehicleStateView
{
	bool bGrounded = false;
	bool bShifting = false;
	bool bLeanActive = false;
	int32 CurrentGear = 0;
	float EngineRPM = 0.0f;
	float EngineOmega = 0.0f;
	float VehicleSpeedMps = 0.0f;
	float ForwardSpeedMps = 0.0f;
	float StepDeltaSeconds = 0.0f;
	FVector ChassisLocationCm = FVector::ZeroVector;
	float LeanTargetAngleDeg = 0.0f;
};

/** 阶段钩子可见的只读轴端口描述（仅稳定键，不暴露仿真内核/Chaos 指针）。 */
struct FCirrovaVehicleStepHookShaftPort
{
	FString StableKey;
};

/** 阶段钩子轴扭矩命令（N·m，作用于稳定键对应的 1D 轴端口）。 */
struct FCirrovaHookShaftTorqueCommand
{
	int32 ShaftPortIndex = INDEX_NONE;
	float TorqueNm = 0.0f;
};

/** 阶段钩子专用轴扭矩命令缓冲（默认预算 64，可经 SetBudget 调整）。 */
class FCirrovaVehicleStepHookShaftCommands
{
public:
	/** 设置命令预算（默认 64，范围 [1, 1024]）；降低预算时裁剪已有命令。 */
	void SetBudget(const int32 InBudget)
	{
		Budget = FMath::Clamp(InBudget, 1, 1024);
		if (Commands.Num() > Budget) { Commands.SetNum(Budget); }
	}

	/** 清空本步命令（保留预算）。 */
	void Reset() { Commands.Reset(); }

	/** 追加轴扭矩命令；非有限扭矩或负索引被忽略，超过预算时丢弃；过大的索引由运行时按轴端口表清洗。 */
	bool AddShaftTorque(const int32 ShaftPortIndex, const float TorqueNm)
	{
		if (ShaftPortIndex < 0 || !FMath::IsFinite(TorqueNm)) { return false; }
		if (Commands.Num() >= Budget) { return false; }
		FCirrovaHookShaftTorqueCommand Command;
		Command.ShaftPortIndex = ShaftPortIndex;
		Command.TorqueNm = TorqueNm;
		Commands.Add(Command);
		return true;
	}

	/** 当前命令列表（只读）。 */
	const TArray<FCirrovaHookShaftTorqueCommand>& GetCommands() const { return Commands; }

	/** 当前预算。 */
	int32 GetBudget() const { return Budget; }

	/** 是否无命令。 */
	bool IsEmpty() const { return Commands.IsEmpty(); }

private:
	int32 Budget = 64;
	TArray<FCirrovaHookShaftTorqueCommand> Commands;
};

/** 每次物理步阶段钩子上下文；Commands 仅在 OnPreContact/OnPostContact 非空。 */
struct FCirrovaVehicleStepHookContext
{
	int32 VehicleId = INDEX_NONE;
	uint64 StepIndex = 0;
	float DeltaTime = 0.0f;
	const FCirrovaResolvedVehicleSettings* Settings = nullptr;
	const FCirrovaVehicleStateView* State = nullptr;
	FCirrovaCommandBuffer* Commands = nullptr;
	/** 只读轴端口稳定键表（索引与 ShaftCommands::AddShaftTorque 的 ShaftPortIndex 对应）。 */
	const TArray<FCirrovaVehicleStepHookShaftPort>* ShaftPorts = nullptr;
	/** 轴扭矩命令缓冲（仅 OnPreContact/OnPostContact 非空）。 */
	FCirrovaVehicleStepHookShaftCommands* ShaftCommands = nullptr;
};

/** 载具阶段钩子接口（GT 注册、PT 按注册顺序每物理步调用一次）。 */
class ICirrovaVehicleStepHook
{
public:
	virtual ~ICirrovaVehicleStepHook() = default;

	/** 接触求解前调用；可读取状态并写入 Commands/ShaftCommands。 */
	virtual void OnPreContact(const FCirrovaVehicleStepHookContext& Context) { (void)Context; }
	/** 接触求解后调用；可读取状态并写入 Commands/ShaftCommands。 */
	virtual void OnPostContact(const FCirrovaVehicleStepHookContext& Context) { (void)Context; }
	/** 求解结束后调用；上下文不提供命令缓冲。 */
	virtual void OnPostSolve(const FCirrovaVehicleStepHookContext& Context) { (void)Context; }
	/** 载具状态重置时调用；上下文不提供命令缓冲。 */
	virtual void OnVehicleReset(const FCirrovaVehicleStepHookContext& Context) { (void)Context; }
};
