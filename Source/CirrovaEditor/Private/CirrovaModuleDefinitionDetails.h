#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleCatalog.h"
#include "IDetailCustomization.h"
#include "Input/Reply.h"

class IDetailLayoutBuilder;
class SErrorText;
class UCirrovaModuleDefinition;

/** 模块定义资产详情定制：展示解析概览、校验错误、内置模板填充与角色槽编辑。 */
class FCirrovaModuleDefinitionDetails final : public IDetailCustomization
{
public:
	static TSharedRef<IDetailCustomization> MakeInstance();

	virtual void CustomizeDetails(IDetailLayoutBuilder& DetailBuilder) override;
	virtual void CustomizeDetails(const TSharedPtr<IDetailLayoutBuilder>& DetailBuilder) override;

private:
	void BuildOverviewCategory(IDetailLayoutBuilder& DetailBuilder, const UCirrovaModuleDefinition* Definition);
	void BuildTemplateCategory(IDetailLayoutBuilder& DetailBuilder, UCirrovaModuleDefinition* Definition);
	void BuildPropertyCategories(IDetailLayoutBuilder& DetailBuilder);
	FReply HandleApplyTemplate();
	void SetTemplateStatus(const FText& Message, bool bIsError);

	TWeakObjectPtr<UCirrovaModuleDefinition> EditedDefinition;
	TWeakPtr<IDetailLayoutBuilder> WeakDetailBuilder;
	TArray<TSharedPtr<FCirrovaResolvedModuleDefinition>> BuiltInTemplates;
	TSharedPtr<FCirrovaResolvedModuleDefinition> SelectedTemplate;
	TSharedPtr<SErrorText> TemplateStatusError;
	FText StatusMessage;
	bool bStatusIsError = false;
};
