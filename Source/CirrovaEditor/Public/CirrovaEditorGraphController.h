#pragma once

#include "CoreMinimal.h"
#include "CirrovaAuthoring.h"

class UCirrovaVehicleComponent;
class UCirrovaVehicleDefinition;

/**
 * 编辑器图编辑/导入/诊断跳转胶水。
 *
 * 只转发到 Runtime 的 CirrovaAuthoring 会话与校验；不复制校验逻辑，不改变运行时数据格式。
 * 所有编辑操作通过 FCirrovaAuthoringSession 的撤销/重做栈与共享编译校验；
 * 旧车导入仅预览，文件写出与资产保存只能由显式动作触发。
 */
class FCirrovaEditorGraphController
{
public:
	FCirrovaEditorGraphController();

	void InitializeFromDefinition(const UCirrovaVehicleDefinition* Definition, const FString& InAssetPath);
	void InitializeFromGraph(const FCirrovaModuleGraphDocument& Graph, const TArray<FCirrovaRoleDeclaration>& Roles, const TArray<FCirrovaRoleProviderBinding>& Bindings);

	CirrovaAuthoring::FCirrovaAuthoringSession& GetSession() { return Session; }
	const CirrovaAuthoring::FCirrovaAuthoringSession& GetSession() const { return Session; }
	const FString& GetAssetPath() const { return AssetPath; }

	bool CreateSource(FName Channel);
	bool CreateAnchor(FName AnchorName);
	bool CreateModule(FName TypeId, const FTransform& LocalTransform = FTransform::Identity);
	bool CreateEdge(int64 SourceNodeId, FName SourcePort, int64 TargetNodeId, FName TargetPort);
	bool DeleteNode(int64 NodeId);
	bool DeleteEdge(int64 EdgeId);
	bool ReconnectEdge(int64 EdgeId, int64 NewSourceNodeId, FName NewSourcePort, int64 NewTargetNodeId, FName NewTargetPort);
	bool CopyNodes(const TArray<int64>& NodeIds);
	TArray<int64> PasteClipboard();
	bool RenameRole(FName OldRoleName, FName NewRoleName);
	bool Undo();
	bool Redo();

	CirrovaAuthoring::FCirrovaModuleGraphValidationResult Validate() const;
	TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> SuggestConnections(int64 SourceNodeId, FName SourcePort) const;
	FString BuildInspectionText(int32 AdoptedRevision) const;

	/** 诊断跳转：解析目标并写入编辑器消息日志，返回可供编辑器聚焦的目标。 */
	CirrovaAuthoring::FCirrovaDiagnosticJumpTarget JumpToDiagnostic(
		const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic
	) const;

	/** 只读旧车导入预览：不修改 Actor/资产，不写磁盘。 */
	CirrovaAuthoring::FCirrovaLegacyImportPreview PreviewLegacyImport(const UCirrovaVehicleComponent* LegacyComponent) const;

	/** 显式另存：写出候选规范数据与差异报告。 */
	bool SavePreviewExplicit(
		const CirrovaAuthoring::FCirrovaLegacyImportPreview& Preview,
		const FString& OutputDirectory,
		FString& OutCandidatePath,
		FString& OutReportPath,
		FString& OutError
	) const;

	/** 显式另存为定义资产（编辑器动作；无头测试不调用）。仅在调用时创建/覆盖目标包。 */
	bool SaveDefinitionAssetExplicit(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		const FString& PackagePath,
		const FString& AssetName,
		FString& OutObjectPath,
		FString& OutError
	) const;

	/** 显式把当前会话快照应用到已打开定义资产并保存其包（仅显式按钮调用）。 */
	bool SaveOpenedDefinitionExplicit(UCirrovaVehicleDefinition* Definition, FString& OutError) const;

private:
	CirrovaAuthoring::FCirrovaAuthoringSession Session;
	FString AssetPath;
};
