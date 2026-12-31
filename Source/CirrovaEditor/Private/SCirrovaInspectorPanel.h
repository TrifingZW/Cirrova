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

/** 检查器：使用原生 DetailsView 与详情定制按主选择编辑模块/输入源/边。 */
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
	/** 重建内容后聚焦首个可编辑控件（无则退为聚焦首个可聚焦控件）。 */
	void RequestFocusFirstEditable();
	void FocusFirstEditableWidget();

	TSharedPtr<FCirrovaEditorController> Controller;
	TStrongObjectPtr<UCirrovaInspectorProxy> Proxy;
	TSharedPtr<IDetailsView> DetailsView;
	TSharedPtr<SErrorText> ErrorTextWidget;
	TWeakPtr<FActiveTimerHandle> RefreshTimer;
	FCirrovaEditorSelection DisplayedSelection;
	bool bDetailsViewHasProxy = false;
	bool bRefreshPending = false;
	bool bPendingFocusFirstEditable = false;
};
