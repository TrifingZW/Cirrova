#pragma once

#include "CoreMinimal.h"
#include "CirrovaVehicleTopology.h"

/** 模块身份：类型与实例稳定标识共同定位一个模块。 */
struct FCirrovaPlanModuleRef
{
	FName TypeId;
	int64 StableId = 0;

	bool operator==(const FCirrovaPlanModuleRef& Other) const
	{
		return TypeId == Other.TypeId && StableId == Other.StableId;
	}
};

/** 一次已生效修订迁移的事件摘要：只包含精确修订对比得到的增删。 */
struct FCirrovaPlanTransition
{
	uint64 PreviousRevision = 0;
	uint64 NewRevision = 0;
	uint64 LayoutId = 0;
	bool bFirstConfirmation = false;
	TArray<FCirrovaPlanModuleRef> Added;
	TArray<FCirrovaPlanModuleRef> Removed;
};

/** 单个已接受修订的只读布局：模块身份与 GT 计划，不持有仿真器。 */
struct FCirrovaPlanRevisionLayout
{
	uint64 Revision = 0;
	uint64 LayoutId = 0;
	TArray<FCirrovaPlanModuleRef> Modules;
	FCirrovaGtPlan GtPlan;
};

/**
 * GT 修订与布局配对历史。
 *
 * 只按收到的修订查找对应布局，不用最新计划解释更早输出；
 * 被跳过的候选修订不会产生事件，旧帧迟到按修订/布局判定为过期。
 */
class FCirrovaPlanRevisionHistory
{
public:
	void Reset()
	{
		Layouts.Reset();
		ConfirmedRevision = 0;
		ConfirmedLayoutId = 0;
		bHasConfirmation = false;
	}

	void SetCapacity(const int32 InCapacity)
	{
		Capacity = FMath::Max(InCapacity, 1);
		while (Layouts.Num() > Capacity)
		{
			int32 RemoveIndex = 0;
			if (Layouts[RemoveIndex].Revision == ConfirmedRevision && Layouts.Num() > 1) { RemoveIndex = 1; }
			Layouts.RemoveAt(RemoveIndex);
		}
	}

	int32 Num() const { return Layouts.Num(); }

	void Register(const FCirrovaPlanRevisionLayout& Layout)
	{
		if (Layout.Revision == 0) { return; }
		for (FCirrovaPlanRevisionLayout& Existing : Layouts)
		{
			if (Existing.Revision == Layout.Revision)
			{
				Existing = Layout;
				return;
			}
		}
		Layouts.Add(Layout);
		Layouts.Sort([](const FCirrovaPlanRevisionLayout& A, const FCirrovaPlanRevisionLayout& B)
		{
			return A.Revision < B.Revision;
		});
		while (Layouts.Num() > Capacity)
		{
			// 只回收未被当前确认引用的最旧项。
			int32 RemoveIndex = 0;
			if (Layouts[RemoveIndex].Revision == ConfirmedRevision && Layouts.Num() > 1) { RemoveIndex = 1; }
			Layouts.RemoveAt(RemoveIndex);
		}
	}

	const FCirrovaPlanRevisionLayout* Find(const uint64 Revision) const
	{
		for (const FCirrovaPlanRevisionLayout& Layout : Layouts)
		{
			if (Layout.Revision == Revision) { return &Layout; }
		}
		return nullptr;
	}

	/** 表现项独立于物理修订：更新所有保留修订布局中的 GT 表现摘要。 */
	void UpdatePresentation(const TArray<FCirrovaGtPresentationEntry>& Entries)
	{
		for (FCirrovaPlanRevisionLayout& Layout : Layouts)
		{
			Layout.GtPlan.Presentation = Entries;
		}
	}

	/** 行为模板变化：按每个修订实际模块列表过滤并更新 GT 行为槽位。 */
	void UpdateBehaviors(const TArray<FCirrovaGtBehaviorSlot>& TemplateSlots)
	{
		for (FCirrovaPlanRevisionLayout& Layout : Layouts)
		{
			TArray<FCirrovaGtBehaviorSlot> Filtered;
			for (const FCirrovaGtBehaviorSlot& Slot : TemplateSlots)
			{
				if (Slot.BehaviorId.IsNone()) { continue; }
				if (Slot.bRequiresPhysicsModule)
				{
					const bool bHasModule = Layout.Modules.ContainsByPredicate(
						[&Slot](const FCirrovaPlanModuleRef& Ref)
						{
							return Ref.TypeId == Slot.ModuleType && Ref.StableId == Slot.ModuleStableId;
						});
					if (!bHasModule) { continue; }
				}
				Filtered.Add(Slot);
			}
			Layout.GtPlan.Behaviors = MoveTemp(Filtered);
		}
	}

	uint64 GetConfirmedRevision() const { return ConfirmedRevision; }
	uint64 GetConfirmedLayoutId() const { return ConfirmedLayoutId; }
	bool HasConfirmation() const { return bHasConfirmation; }

	/**
	 * 确认已生效修订并按精确布局计算事件摘要。
	 * 未注册的修订不确认、不猜测最新计划；已确认或更早修订返回 false。
	 */
	bool Confirm(
		const uint64 AppliedRevision,
		const uint64 ActiveLayoutId,
		FCirrovaPlanTransition& OutTransition
	)
	{
		OutTransition = FCirrovaPlanTransition();
		if (AppliedRevision == 0 || (bHasConfirmation && AppliedRevision <= ConfirmedRevision))
		{
			return false;
		}
		const FCirrovaPlanRevisionLayout* Layout = Find(AppliedRevision);
		if (!Layout) { return false; }

		OutTransition.PreviousRevision = ConfirmedRevision;
		OutTransition.NewRevision = AppliedRevision;
		OutTransition.LayoutId = Layout->LayoutId != 0 ? Layout->LayoutId : ActiveLayoutId;
		OutTransition.bFirstConfirmation = !bHasConfirmation;

		if (bHasConfirmation)
		{
			const FCirrovaPlanRevisionLayout* Previous = Find(ConfirmedRevision);
			if (Previous)
			{
				for (const FCirrovaPlanModuleRef& OldModule : Previous->Modules)
				{
					if (!Layout->Modules.Contains(OldModule)) { OutTransition.Removed.Add(OldModule); }
				}
				for (const FCirrovaPlanModuleRef& NewModule : Layout->Modules)
				{
					if (!Previous->Modules.Contains(NewModule)) { OutTransition.Added.Add(NewModule); }
				}
			}
		}

		ConfirmedRevision = AppliedRevision;
		ConfirmedLayoutId = OutTransition.LayoutId;
		bHasConfirmation = true;
		return true;
	}

	/**
	 * 判定输出帧是否过期：早于已确认修订、布局与修订不配对或与活动布局不一致。
	 * 旧帧不得命中新对象或产生新事件。
	 */
	bool IsStaleOutput(
		const uint64 Revision,
		const uint64 OutputLayoutId,
		const uint64 ActiveLayoutId
	) const
	{
		if (Revision == 0) { return true; }
		if (bHasConfirmation && Revision < ConfirmedRevision) { return true; }
		if (ActiveLayoutId != 0 && OutputLayoutId != 0 && OutputLayoutId != ActiveLayoutId) { return true; }
		const FCirrovaPlanRevisionLayout* Layout = Find(Revision);
		if (!Layout && Layouts.Num() > 0) { return true; }
		if (Layout)
		{
			if (Layout->LayoutId != 0 && OutputLayoutId != 0 && Layout->LayoutId != OutputLayoutId)
			{
				return true;
			}
		}
		if (bHasConfirmation && Revision == ConfirmedRevision
			&& ConfirmedLayoutId != 0 && OutputLayoutId != 0
			&& OutputLayoutId != ConfirmedLayoutId)
		{
			return true;
		}
		return false;
	}

private:
	TArray<FCirrovaPlanRevisionLayout> Layouts;
	int32 Capacity = 16;
	uint64 ConfirmedRevision = 0;
	uint64 ConfirmedLayoutId = 0;
	bool bHasConfirmation = false;
};
