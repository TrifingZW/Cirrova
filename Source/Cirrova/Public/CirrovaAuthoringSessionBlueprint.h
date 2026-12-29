#pragma once

#include "CoreMinimal.h"
#include "UObject/Object.h"
#include "CirrovaAuthoring.h"
#include "CirrovaAuthoringSessionBlueprint.generated.h"

class UCirrovaVehicleDefinition;

/**
 * 供普通蓝图函数调用的编写会话对象，包装 Runtime 的 FCirrovaAuthoringSession。
 *
 * 所有编辑操作、连接建议、检查文本、规范快照读写和诊断跳转都直接转调 Runtime 共享实现，
 * 不复制校验规则、不新建运行时数据格式；应用/保存到定义资产仍需显式调用。
 */
UCLASS(BlueprintType)
class CIRROVA_API UCirrovaAuthoringSessionObject : public UObject
{
	GENERATED_BODY()

public:
	/** 从定义资产复制规范快照（不修改资产）。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	void InitializeFromDefinition(UCirrovaVehicleDefinition* Definition);

	/** 从规范快照 JSON 初始化；使用 Runtime 的 DeserializeSnapshotFromJson。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool InitializeFromSnapshotJson(const FString& SnapshotJson, FString& OutError);

	/** 导出当前规范快照 JSON；使用 Runtime 的 SerializeSnapshotToJson。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool GetSnapshotJson(FString& OutJson, FString& OutError) const;

	/** 显式把当前会话快照应用到定义资产（不隐式保存资产）。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	void ApplyToDefinition(UCirrovaVehicleDefinition* Definition) const;

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	void SetHostAnchors(const TArray<FName>& AnchorNames);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool CreateSource(FName Channel, FString& OutDiagnostics);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool CreateAnchor(FName AnchorName, FString& OutDiagnostics);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool CreateModule(FName TypeId, FString& OutDiagnostics);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool CreateEdge(int64 SourceNodeId, FName SourcePort, int64 TargetNodeId, FName TargetPort, FString& OutDiagnostics);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool DeleteNode(int64 NodeId, FString& OutDiagnostics);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool DeleteEdge(int64 EdgeId, FString& OutDiagnostics);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool ReconnectEdge(
		int64 EdgeId,
		int64 NewSourceNodeId,
		FName NewSourcePort,
		int64 NewTargetNodeId,
		FName NewTargetPort,
		FString& OutDiagnostics
	);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool CopyNodes(const TArray<int64>& NodeIds, int32& OutClipboardNodeCount);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool PasteClipboard(TArray<int64>& OutCreatedNodeIds, FString& OutDiagnostics);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool RenameRole(FName OldRoleName, FName NewRoleName, FString& OutDiagnostics);

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool Undo();

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool Redo();

	/** 调用共享运行时编译校验；返回是否通过并输出完整文本报告。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool ValidateGraph(FString& OutReport) const;

	/** 连接建议：每条包含有效/冲突、方向/类型域/单位/必需与冲突原因文本。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	void GetConnectionSuggestions(int64 SourceNodeId, FName SourcePort, TArray<FString>& OutSuggestions) const;

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	FString BuildInspectionText(int32 AdoptedRevision) const;

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	FString GetLastOperationDiagnosticsText() const;

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	int32 GetDiagnosticCount() const;

	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	FString GetDiagnosticText(int32 Index) const;

	/** 诊断跳转：按当前诊断索引解析图节点/边/角色/通道目标。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	bool JumpToDiagnosticIndex(
		int32 Index,
		FString& OutFocusKind,
		int64& OutNodeId,
		int64& OutEdgeId,
		FName& OutPortName,
		FName& OutRoleName,
		FName& OutChannelName,
		FString& OutLabel
	) const;

private:
	void RefreshDiagnostics() const;
	FString LastDiagnosticsText() const;

	CirrovaAuthoring::FCirrovaAuthoringSession Session;
	mutable TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic> Diagnostics;
};
