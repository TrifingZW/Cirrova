#pragma once

#include "CoreMinimal.h"
#include "CirrovaInputContract.h"
#include "CirrovaVehicleTopology.h"

#include <memory>

class UCirrovaModuleGraph;
struct FCirrovaModulePlan;
struct FCirrovaPlanRevisionLayout;
struct FCirrovaVehicleAsyncInput;

/** 模块图编译诊断严重度。 */
enum class ECirrovaModuleGraphDiagnosticSeverity : uint8
{
	Info,
	Warning,
	Error,
};

/** 模块图编译诊断：模块/端口定位与中文原因。 */
struct CIRROVA_API FCirrovaModuleGraphCompileDiagnostic
{
	ECirrovaModuleGraphDiagnosticSeverity Severity = ECirrovaModuleGraphDiagnosticSeverity::Error;
	FName Code;
	int64 StableId = 0;
	FName Port;
	FString Message;

	bool IsError() const { return Severity == ECirrovaModuleGraphDiagnosticSeverity::Error; }
};

/**
 * 模块图编译器：GT 侧编译模块实例与连线为运行拓扑、计划修订与 GT 计划。
 *
 * 持有最近发布的模块计划与输入通道电平；HTTP 之外的编辑都通过重编译发布。
 */
class CIRROVA_API FCirrovaModuleGraphCompiler final
{
public:
	FCirrovaModuleGraphCompiler();
	~FCirrovaModuleGraphCompiler();

	FCirrovaModuleGraphCompiler(const FCirrovaModuleGraphCompiler&) = delete;
	FCirrovaModuleGraphCompiler& operator=(const FCirrovaModuleGraphCompiler&) = delete;

	void SetHostCapabilities(uint64 InCapabilities);
	uint64 GetHostCapabilities() const;

	void SetInitialRevision(uint64 InRevision);
	void SetImplicitIslandSolveEnabled(bool bEnabled);
	void SetLayoutId(uint64 InLayoutId);
	void SetPresentation(const TArray<FCirrovaGtPresentationEntry>& Entries);
	void SetBaseBehaviorSlots(const TArray<FCirrovaGtBehaviorSlot>& Slots);
	void SetInputContract(const TArray<FCirrovaInputContractEntry>& InContract);

	/** 校验、构建运行拓扑并发布候选计划；失败保留旧计划与旧电平。 */
	bool Compile(
		const UCirrovaModuleGraph& Graph,
		const TArray<FCirrovaInputContractEntry>& InContract,
		bool bStartup,
		FString& OutError
	);

	/** 指针重载：空图直接失败。 */
	bool Compile(
		const UCirrovaModuleGraph* Graph,
		const TArray<FCirrovaInputContractEntry>& InContract,
		bool bStartup,
		FString& OutError
	);

	/** 无副作用编译校验（内部构建临时已发布计划）。 */
	static bool Validate(
		const UCirrovaModuleGraph& Graph,
		const TArray<FCirrovaInputContractEntry>& InContract,
		uint64 Capabilities,
		TArray<FCirrovaModuleGraphCompileDiagnostic>& OutDiagnostics
	);

	const TArray<FCirrovaModuleGraphCompileDiagnostic>& GetLastDiagnostics() const;
	const TArray<FCirrovaInputContractEntry>& GetInputContract() const;

	const TSharedPtr<FCirrovaModulePlan, ESPMode::ThreadSafe>& GetPlan() const;
	uint64 GetLatestRevision() const;
	bool FindRevisionLayout(uint64 Revision, FCirrovaPlanRevisionLayout& OutLayout) const;

	/** 把当前计划与触发电平快照写入异步输入。 */
	void Snapshot(FCirrovaVehicleAsyncInput& Out) const;

	bool SetTrigger(int32 ModuleIndex, bool bLevel);
	bool SetTrigger(FName Name, bool bLevel);
	bool SetTriggerLevel(int32 ModuleIndex, float Level);
	bool SetTriggerLevel(FName Name, float Level);
	void ResetLevels();

	/** 查询已发布计划中模块解析出的执行模式与类别掩码；无模式时为 0。 */
	bool GetResolvedMode(int64 StableId, uint32& OutModeId, uint32& OutClassMask) const;

private:
	struct FState;
	TUniquePtr<FState> State;
};
