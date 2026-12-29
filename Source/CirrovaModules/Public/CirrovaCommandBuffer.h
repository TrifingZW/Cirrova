#pragma once

#include "CoreMinimal.h"

/** 模块提交的一条作用力命令。力为 SI 牛顿，位置为世界空间厘米。 */
struct FCirrovaForceCommand
{
	FVector ForceN = FVector::ZeroVector;
	FVector PositionCm = FVector::ZeroVector;
	int32 SourceModule = INDEX_NONE;
};

/** 模块提交的一条轴扭矩命令。扭矩为 SI 牛顿·米，施加到提交模块绑定的轴端口。 */
struct FCirrovaShaftTorqueCommand
{
	float TorqueNm = 0.0f;
	int32 SourceModule = INDEX_NONE;
	/**
	 * 目标轴槽位：对应模块声明的旋转端口顺序。
	 * INDEX_NONE 表示旧单轴语义（提交模块唯一/首个已连接轴端口）。
	 */
	int32 TargetShaftSlot = INDEX_NONE;
};

/** 单条命令接纳结果：保留旧写入入口并显式报告是否被预算/输入校验接纳。 */
struct FCirrovaCommandReceipt
{
	bool bAccepted = false;
	/** 超过命令预算而被拒（未入队）。 */
	bool bBudgetExceeded = false;
	/** 非有限值、近零或负目标槽等非法输入被拒。 */
	bool bRejectedInvalidInput = false;
	/** 接纳后命令在缓冲中的索引；未接纳为 INDEX_NONE。 */
	int32 CommandIndex = INDEX_NONE;
};

/**
 * 单载具单物理步的模块命令缓冲。
 *
 * 模块只能通过本缓冲修改物理；宿主在预求解阶段统一施加，保证线程、顺序与预算可控。
 * 命令按提交顺序保留；相同刚体的力由宿主聚合后施加。
 */
class CIRROVAMODULES_API FCirrovaCommandBuffer
{
public:
	void Reset()
	{
		Forces.Reset();
		ShaftTorques.Reset();
		bOverBudget = false;
	}

	void SetBudget(const int32 InBudget)
	{
		Budget = FMath::Max(InBudget, 0);
	}

	/** 建图时为本步预期命令数预留空间，但不突破命令预算。 */
	void Reserve(const int32 ExpectedCommands)
	{
		const int32 Capacity = FMath::Clamp(ExpectedCommands, 0, Budget);
		Forces.Reserve(Capacity);
		ShaftTorques.Reserve(Capacity);
	}

	int32 GetBudget() const { return Budget; }
	bool IsOverBudget() const { return bOverBudget; }
	bool IsEmpty() const { return Forces.IsEmpty() && ShaftTorques.IsEmpty(); }
	int32 Num() const { return Forces.Num() + ShaftTorques.Num(); }
	const TArray<FCirrovaForceCommand>& GetForces() const { return Forces; }
	const TArray<FCirrovaShaftTorqueCommand>& GetShaftTorques() const { return ShaftTorques; }

	/** 提交一条作用力；非有限值或超预算时丢弃，不产生部分命令。 */
	void AddForce(
		const FVector& ForceN,
		const FVector& PositionCm,
		const int32 SourceModule = INDEX_NONE
	)
	{
		if (!IsFiniteVector(ForceN) || !IsFiniteVector(PositionCm) || ForceN.IsNearlyZero())
		{
			return;
		}
		if (Forces.Num() + ShaftTorques.Num() >= Budget)
		{
			bOverBudget = true;
			return;
		}

		FCirrovaForceCommand& Command = Forces.AddDefaulted_GetRef();
		Command.ForceN = ForceN;
		Command.PositionCm = PositionCm;
		Command.SourceModule = SourceModule;
	}

	/** 提交一条旧单轴语义轴扭矩；非有限值或近零值丢弃，与作用力共享命令预算。 */
	bool AddShaftTorque(const float TorqueNm, const int32 SourceModule = INDEX_NONE)
	{
		return AddShaftTorqueAt(TorqueNm, SourceModule, INDEX_NONE);
	}

	/** 提交一条指定轴槽位的扭矩；TargetShaftSlot 为模块旋转端口声明顺序。 */
	bool AddShaftTorqueAt(
		const float TorqueNm,
		const int32 SourceModule = INDEX_NONE,
		const int32 TargetShaftSlot = INDEX_NONE
	)
	{
		return AddShaftTorqueChecked(TorqueNm, SourceModule, TargetShaftSlot).bAccepted;
	}

	/** 提交轴扭矩并返回可核验接纳结果；旧入口保留相同语义。 */
	FCirrovaCommandReceipt AddShaftTorqueChecked(
		const float TorqueNm,
		const int32 SourceModule = INDEX_NONE,
		const int32 TargetShaftSlot = INDEX_NONE
	)
	{
		FCirrovaCommandReceipt Receipt;
		if (!FMath::IsFinite(TorqueNm) || FMath::IsNearlyZero(TorqueNm) || TargetShaftSlot < INDEX_NONE)
		{
			Receipt.bRejectedInvalidInput = true;
			return Receipt;
		}
		if (Forces.Num() + ShaftTorques.Num() >= Budget)
		{
			bOverBudget = true;
			Receipt.bBudgetExceeded = true;
			return Receipt;
		}

		FCirrovaShaftTorqueCommand& Command = ShaftTorques.AddDefaulted_GetRef();
		Command.TorqueNm = TorqueNm;
		Command.SourceModule = SourceModule;
		Command.TargetShaftSlot = TargetShaftSlot;
		Receipt.bAccepted = true;
		Receipt.CommandIndex = ShaftTorques.Num() - 1;
		return Receipt;
	}

	/** 提交一条作用力并返回可核验接纳结果；旧 AddForce 保留原语义。 */
	FCirrovaCommandReceipt AddForceChecked(
		const FVector& ForceN,
		const FVector& PositionCm,
		const int32 SourceModule = INDEX_NONE
	)
	{
		FCirrovaCommandReceipt Receipt;
		if (!IsFiniteVector(ForceN) || !IsFiniteVector(PositionCm) || ForceN.IsNearlyZero())
		{
			Receipt.bRejectedInvalidInput = true;
			return Receipt;
		}
		if (Forces.Num() + ShaftTorques.Num() >= Budget)
		{
			bOverBudget = true;
			Receipt.bBudgetExceeded = true;
			return Receipt;
		}

		FCirrovaForceCommand& Command = Forces.AddDefaulted_GetRef();
		Command.ForceN = ForceN;
		Command.PositionCm = PositionCm;
		Command.SourceModule = SourceModule;
		Receipt.bAccepted = true;
		Receipt.CommandIndex = Forces.Num() - 1;
		return Receipt;
	}

private:
	static bool IsFiniteVector(const FVector& Value)
	{
		return FMath::IsFinite(Value.X)
			&& FMath::IsFinite(Value.Y)
			&& FMath::IsFinite(Value.Z);
	}

	TArray<FCirrovaForceCommand> Forces;
	TArray<FCirrovaShaftTorqueCommand> ShaftTorques;
	int32 Budget = 256;
	bool bOverBudget = false;
};
