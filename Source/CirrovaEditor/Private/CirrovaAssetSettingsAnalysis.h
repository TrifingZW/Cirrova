#pragma once

#include "CoreMinimal.h"
#include "CirrovaAuthoring.h"

namespace CirrovaEditor
{
	/** 资产设置清单分析（供编辑器自测与诊断复用）的检查清单条目；Diagnostic 可直接交给 EditorController::JumpToDiagnostic 定位。 */
	struct FCirrovaAssetChecklistItem
	{
		FString DisplayText;
		FString Detail;
		CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic;
		bool bError = true;
		bool bWarning = false;

		bool IsError() const { return bError; }
		bool IsWarning() const { return bWarning; }
	};

	struct FCirrovaAssetSettingsAnalysis
	{
		TArray<FCirrovaAssetChecklistItem> Items;

		bool IsEmpty() const { return Items.IsEmpty(); }
		bool HasErrors() const;
		bool HasWarnings() const;
	};

	/**
	 * 从当前定义快照与编辑器校验结果计算资产设置清单：
	 * - 模块图结构/端口/边/角色绑定/模块契约诊断；
	 * - 输入契约条目未使用提示；
	 * - Validation 非空时直接复用其诊断，避免重复计算。
	 */
	FCirrovaAssetSettingsAnalysis AnalyzeAssetSettings(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		const CirrovaAuthoring::FCirrovaDefinitionEditorValidation* Validation,
		const FString& AssetPath
	);
}
