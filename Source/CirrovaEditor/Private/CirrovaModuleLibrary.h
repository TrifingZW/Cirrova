#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleCatalog.h"

class UCirrovaModuleDefinition;

namespace CirrovaEditor
{
	/** 模块定义库条目：内置合成定义与已注册/资产定义的统一展示数据。 */
	struct FCirrovaModuleLibraryEntry
	{
		FName TypeId;
		FString DisplayName;
		FString CategoryText;
		FString DescriptionText;
		FString SourcePath;
		FString SearchText;
		bool bIsBuiltIn = false;
		bool bHasPhysicsExecutor = false;
		bool bHasDefaultBehaviors = false;
		bool bHasPresentationRules = false;
		int32 BehaviorCount = 0;
		int32 PresentationRuleCount = 0;
		bool bHasPresentationHandler = false;
	};

	/** 枚举模块目录有效库并生成带中文分类的库条目。 */
	TArray<FCirrovaModuleLibraryEntry> BuildModuleLibraryEntries();

	/** 按搜索文本过滤条目（匹配 DisplayName/Category/Description/TypeId，忽略大小写）。 */
	TArray<FCirrovaModuleLibraryEntry> FilterModuleLibraryEntries(
		const TArray<FCirrovaModuleLibraryEntry>& Entries,
		const FString& SearchText
	);

	/** 在 PackagePath 下为 BaseName 生成不冲突的资产名（BaseName、BaseName2…）。 */
	FString SuggestUniqueModuleDefinitionAssetName(const FString& PackagePath, const FString& BaseName);

	/**
	 * 解析并预验证内置模块定义模板（仅内置条目）：
	 * 在临时对象上试填充模板，不创建或修改任何资产；成功时输出解析后的模板。
	 */
	bool ResolveModuleDefinitionTemplate(
		FName TemplateTypeId,
		FCirrovaResolvedModuleDefinition& OutTemplate,
		FString& OutError
	);

	/** 将已预验证的内置模板应用到新建模块定义资产；失败时恢复资产到应用前字段。 */
	bool ApplyModuleDefinitionTemplate(
		UCirrovaModuleDefinition& Asset,
		const FCirrovaResolvedModuleDefinition& Template,
		FString& OutError
	);

	/**
	 * 创建模块定义资产：
	 * - 拒绝无效路径/名称、已存在的包或资产；
	 * - TemplateTypeId 非 None 时必须是有效内置模板并应用模板字段；
	 * - 成功时标记包为脏并通知资产注册表；不自动保存到磁盘。
	 *
	 * 仅用于非对话框流程（自测、资产类型动作）；编辑器面板走原生创建对话框。
	 */
	bool CreateModuleDefinitionAsset(
		const FString& PackagePath,
		const FString& AssetName,
		FName TemplateTypeId,
		UCirrovaModuleDefinition*& OutAsset,
		FString& OutError
	);
}
