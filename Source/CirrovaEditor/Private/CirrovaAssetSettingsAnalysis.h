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
	 * 从当前定义快照与模块目录计算未绑定/缺失项：
	 * - 输入契约条目有效性、重复名称、模块图输入源与边对契约条目的引用；
	 * - 模块图节点定义解析、TypeId 匹配、节点覆盖行为/表现规则；
	 * - 模块角色槽绑定有效性、角色重名与角色名格式；
	 * - 模块定义与节点覆盖的行为类/表现处理器类加载、抽象与基类检查；
	 * - 拓扑绑定模块缺少车体或车轮模块的警告。
	 * Validation 非空时追加未被上述条目覆盖的校验诊断，避免重复。
	 */
	FCirrovaAssetSettingsAnalysis AnalyzeAssetSettings(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		const CirrovaAuthoring::FCirrovaDefinitionEditorValidation* Validation,
		const FString& AssetPath
	);
}
