#pragma once

#include "CirrovaContainerSimulator.h"
#include "CirrovaModuleConfig.h"
#include "CirrovaPlanRevision.h"
#include "CirrovaVehicleRuntime.h"

#include <memory>

struct FCirrovaModuleGraphDocument;
struct FCirrovaResolvedModuleDefinition;

/** GT 的模块编辑会话。模板只含固定车体拓扑；发布后不再访问任何 PT 仿真器或执行器状态。 */
class FCirrovaModuleAssembly final
{
public:
	FCirrovaModuleAssembly() = default;
	FCirrovaModuleAssembly(const FCirrovaModuleAssembly&) = delete;
	FCirrovaModuleAssembly& operator=(const FCirrovaModuleAssembly&) = delete;
	~FCirrovaModuleAssembly() = default;

	/** 固定车体拓扑模板；仅 BuildTopology 阶段写入，之后仅作 fork 的只读源。 */
	CirrovaContainer::FSimulator* GetBase() const { return Base.get(); }
	/** 最近一次接受的计划；PT 可以在多个 GT 修订之后才采用它。 */
	const TSharedPtr<FCirrovaModulePlan, ESPMode::ThreadSafe>& GetPlan() const { return Plan; }

	/** 显式图始终严格校验；仅在同一文档身份内迁移输入和执行器。 */
	bool Submit(
		const FCirrovaModuleGraphDocument& Document,
		const TArray<FCirrovaResolvedModuleDefinition>& ResolvedDefinitions,
		bool bStartup,
		FString& OutError
	);
	/** 把修订与对应的电平一起拷入 Chaos 输入快照。 */
	void Snapshot(FCirrovaVehicleAsyncInput& Out) const;
	/** 写入配置槽对应的通道（bool 兼容：写入 1/0 浮点电平）；禁用或不存在的槽返回 false。 */
	bool SetTrigger(int32 ModuleIndex, bool bLevel);
	/** 写入命名通道（bool 兼容：写入 1/0 浮点电平）；未绑定的名字返回 false。 */
	bool SetTrigger(FName Name, bool bLevel);
	/** 写入配置槽对应的模拟电平 [0,1]。 */
	bool SetTriggerLevel(int32 ModuleIndex, float Level);
	/** 写入命名通道模拟电平 [0,1]。 */
	bool SetTriggerLevel(FName Name, float Level);
	/** 只清输入电平，不重置执行器。 */
	void ResetLevels();
	/** 查询效果器上次编译解析出的执行模式与类别掩码；无匹配效应器返回 false。 */
	bool GetResolvedMode(int64 StableId, uint32& OutModeId, uint32& OutClassMask) const;
	/** 首个编译计划的修订号基值（用于重建后修订号连续递增）；0 表示按旧默认 1。 */
	void SetInitialRevision(uint64 InRevision) { InitialRevision = InRevision; }
	/** 注入基础 GT 计划与 PT 采样描述；后续每个修订继承并补充模块输出声明。 */
	void SetBaseTopologyPlan(const FCirrovaGtPlan& BasePlan, const TArray<FCirrovaPtSampleBinding>& SampleBindings);
	/** 注入基础拓扑编译后的端口映射（键为 "节点.端口"），用于连接拓扑节点与效应器模块。 */
	void SetTopologyPorts(const TMap<FString, CirrovaContainer::FPortId>& InPorts) { TopologyPorts = InPorts; }
	/** 更新后续修订继承的行为模板槽位；当前修订布局由组件历史刷新。 */
	void SetBaseBehaviorSlots(const TArray<FCirrovaGtBehaviorSlot>& Slots) { BaseGtPlan.Behaviors = Slots; }
	/** 按精确修订读取已接受模块布局；不存在返回 false，不用最新计划代替。 */
	bool FindRevisionLayout(uint64 Revision, FCirrovaPlanRevisionLayout& OutLayout) const;
	/** 最近一次接受（未必已采用）的修订号。 */
	uint64 GetLatestRevision() const;
	/** 最近一次编译的模块配置列表。 */
	const TArray<FCirrovaModuleConfig>& GetConfigs() const { return Configs; }
	/** 设置并传播 1D 岛隐式求解开关（模板、分叉与已发布计划同步）。 */
	void SetImplicitIslandSolveEnabled(const bool bEnabled)
	{
		bImplicitIslandSolveEnabled = bEnabled;
		if (Base) { Base->SetImplicitIslandSolveEnabled(bEnabled); }
		if (Plan && Plan->Simulator) { Plan->Simulator->SetImplicitIslandSolveEnabled(bEnabled); }
	}

private:
	bool CompileAndPublish(
		const FCirrovaModuleGraphDocument& Document,
		const TArray<FCirrovaResolvedModuleDefinition>& ResolvedDefinitions,
		bool bStartup,
		FString& OutError
	);

	struct FInputs
	{
		TArray<int32> ByModule;
		TMap<FName, int32> ByName;
		TMap<int64, int32> BySourceId;
		TArray<float> Levels;
	};

	// GT 按身份复用共享引用，而不是从正在步进的执行器拷贝计时器等可变状态。
	struct FInstance
	{
		int32 ConfigIndex;
		uint64 Type;
		TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> Executor;
	};

	std::unique_ptr<CirrovaContainer::FSimulator> Base = std::make_unique<CirrovaContainer::FSimulator>();
	TSharedPtr<FCirrovaModulePlan, ESPMode::ThreadSafe> Plan;
	// 文档身份；仅在同一身份内迁移输入与执行器。
	int64 AssemblyId = 0;
	TArray<FCirrovaModuleConfig> Configs;
	TMap<int64, FInstance> Instances;
	FInputs Inputs;
	FCirrovaGtPlan BaseGtPlan;
	TArray<FCirrovaPtSampleBinding> BaseSampleBindings;
	TArray<FCirrovaPlanRevisionLayout> RevisionLayouts;
	// 基础拓扑的端口映射；与基础拓扑图同源，供拓扑节点到效应器模块的边解析端口。
	TMap<FString, CirrovaContainer::FPortId> TopologyPorts;
	// 首个计划修订号基值（拓扑重建时由组件设定）。
	uint64 InitialRevision = 0;
	// 1D 岛隐式求解开关；模块重编译/分叉后仍需生效。
	bool bImplicitIslandSolveEnabled = false;
};
