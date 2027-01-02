#pragma once

#include "CoreMinimal.h"
#include "CirrovaEditorTypes.h"
#include "CirrovaInspectorProxy.h"
#include "Types/SlateEnums.h"
#include "UObject/StrongObjectPtr.h"
#include "Widgets/DeclarativeSyntaxSupport.h"
#include "Widgets/SCompoundWidget.h"

class FActiveTimerHandle;
class FCirrovaEditorController;
class IDetailsView;
class SErrorText;
struct FPropertyChangedEvent;

/** 细节面板：原生 DetailsView 直显模块实例（含内联物理策略），另以薄代理显示节点级字段。 */
class SCirrovaInspectorPanel final : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SCirrovaInspectorPanel) {}
		SLATE_ARGUMENT(TSharedPtr<FCirrovaEditorController>, Controller)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);
	virtual ~SCirrovaInspectorPanel();

private:
	void RefreshContent();
	void UpdateErrorText();
	void RequestRefresh();
	EActiveTimerReturnType HandleDeferredRefresh(double InCurrentTime, float InDeltaTime);
	void HandleSelectionChanged();
	void HandleChanged();
	void HandleValidationChanged();
	void HandleInspectorFocusRequested();
	void HandleModulePropertiesFinished(const FPropertyChangedEvent& PropertyChangedEvent);
	/** 重建内容后聚焦首个可编辑控件（无则退为聚焦首个可聚焦控件）。 */
	void RequestFocusFirstEditable();
	void FocusFirstEditableWidget();

	TSharedPtr<FCirrovaEditorController> Controller;
	TStrongObjectPtr<UCirrovaInspectorProxy> Proxy;
	TSharedPtr<IDetailsView> ProxyDetailsView;
	TSharedPtr<IDetailsView> ModuleDetailsView;
	TSharedPtr<SErrorText> ErrorTextWidget;
	TWeakPtr<FActiveTimerHandle> RefreshTimer;
	FCirrovaEditorSelection DisplayedSelection;
	TWeakObjectPtr<UObject> DisplayedModuleObject;
	bool bDetailsViewHasProxy = false;
	bool bModuleDetailsHasObject = false;
	bool bRefreshPending = false;
	bool bPendingFocusFirstEditable = false;
};
