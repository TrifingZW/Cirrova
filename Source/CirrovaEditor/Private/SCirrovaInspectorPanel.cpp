#include "SCirrovaInspectorPanel.h"

#include "CirrovaEditorController.h"
#include "CirrovaModuleGraphDocument.h"
#include "DetailLayoutBuilder.h"
#include "Framework/Application/SlateApplication.h"
#include "IDetailsView.h"
#include "Layout/ChildrenBase.h"
#include "Modules/ModuleManager.h"
#include "PropertyEditorModule.h"
#include "UObject/Package.h"
#include "Widgets/Notifications/SErrorText.h"
#include "Widgets/SBoxPanel.h"

namespace
{
	TSharedPtr<SWidget> FindFirstWidget(SWidget& Root, TFunctionRef<bool(const TSharedRef<SWidget>&)> Predicate)
	{
		if (FChildren* Children = Root.GetAllChildren())
		{
			for (int32 Index = 0; Index < Children->Num(); ++Index)
			{
				const TSharedRef<SWidget> Child = Children->GetChildAt(Index);
				if (!Child->GetVisibility().IsVisible())
				{
					continue;
				}
				if (Predicate(Child))
				{
					return Child;
				}
				if (TSharedPtr<SWidget> Nested = FindFirstWidget(Child.Get(), Predicate))
				{
					return Nested;
				}
			}
		}
		return nullptr;
	}
}

void SCirrovaInspectorPanel::Construct(const FArguments& InArgs)
{
	Controller = InArgs._Controller;

	FPropertyEditorModule& PropertyEditorModule = FModuleManager::LoadModuleChecked<FPropertyEditorModule>(TEXT("PropertyEditor"));
	FDetailsViewArgs DetailsViewArgs;
	DetailsViewArgs.NameAreaSettings = FDetailsViewArgs::HideNameArea;
	DetailsViewArgs.bUpdatesFromSelection = false;
	DetailsViewArgs.bLockable = false;
	DetailsViewArgs.bAllowSearch = false;
	DetailsViewArgs.bHideSelectionTip = true;
	DetailsViewArgs.bShowOptions = false;
	DetailsViewArgs.bShowPropertyMatrixButton = false;
	DetailsViewArgs.bShowObjectLabel = false;
	DetailsViewArgs.bShowModifiedPropertiesOption = false;
	DetailsViewArgs.bShowDifferingPropertiesOption = false;
	DetailsViewArgs.bShowHiddenPropertiesWhilePlayingOption = false;
	DetailsViewArgs.bShowKeyablePropertiesOption = false;
	DetailsViewArgs.bShowAnimatedPropertiesOption = false;
	DetailsViewArgs.bAllowMultipleTopLevelObjects = false;
	DetailsView = PropertyEditorModule.CreateDetailView(DetailsViewArgs);

	TSharedRef<SWidget> DetailsWidget = DetailsView.ToSharedRef();
	ChildSlot
	[
		SNew(SVerticalBox)
		+ SVerticalBox::Slot()
		.AutoHeight()
		.Padding(FMargin(4.0f, 4.0f, 4.0f, 0.0f))
		[
			SAssignNew(ErrorTextWidget, SErrorText)
			.AutoWrapText(true)
			.Font(IDetailLayoutBuilder::GetDetailFont())
		]
		+ SVerticalBox::Slot()
		.FillHeight(1.0f)
		[
			DetailsWidget
		]
	];

	if (Controller.IsValid())
	{
		Controller->OnSelectionChanged.AddSP(this, &SCirrovaInspectorPanel::HandleSelectionChanged);
		Controller->OnChanged.AddSP(this, &SCirrovaInspectorPanel::HandleChanged);
		Controller->OnValidationChanged.AddSP(this, &SCirrovaInspectorPanel::HandleValidationChanged);
		Controller->OnInspectorFocusRequested.AddSP(this, &SCirrovaInspectorPanel::HandleInspectorFocusRequested);
	}
	RefreshContent();
}

SCirrovaInspectorPanel::~SCirrovaInspectorPanel() = default;

void SCirrovaInspectorPanel::HandleSelectionChanged()
{
	RequestRefresh();
}

void SCirrovaInspectorPanel::HandleChanged()
{
	RequestRefresh();
}

void SCirrovaInspectorPanel::HandleValidationChanged()
{
	RequestRefresh();
}

void SCirrovaInspectorPanel::HandleInspectorFocusRequested()
{
	RequestFocusFirstEditable();
}

void SCirrovaInspectorPanel::RequestRefresh()
{
	if (bRefreshPending)
	{
		return;
	}
	bRefreshPending = true;
	RefreshTimer = RegisterActiveTimer(
		0.0f,
		FWidgetActiveTimerDelegate::CreateSP(this, &SCirrovaInspectorPanel::HandleDeferredRefresh));
}

EActiveTimerReturnType SCirrovaInspectorPanel::HandleDeferredRefresh(const double InCurrentTime, const float InDeltaTime)
{
	(void)InCurrentTime;
	(void)InDeltaTime;
	bRefreshPending = false;
	RefreshContent();
	if (bPendingFocusFirstEditable)
	{
		bPendingFocusFirstEditable = false;
		FocusFirstEditableWidget();
	}
	return EActiveTimerReturnType::Stop;
}

void SCirrovaInspectorPanel::RequestFocusFirstEditable()
{
	bPendingFocusFirstEditable = true;
	RequestRefresh();
}

void SCirrovaInspectorPanel::FocusFirstEditableWidget()
{
	if (!DetailsView.IsValid())
	{
		return;
	}
	const TSharedRef<SWidget> Root = DetailsView.ToSharedRef();
	TSharedPtr<SWidget> Target = FindFirstWidget(*Root, [](const TSharedRef<SWidget>& Widget)
	{
		return Widget->GetType().ToString().Contains(TEXT("EditableText")) && Widget->IsEnabled();
	});
	if (!Target.IsValid())
	{
		Target = FindFirstWidget(*Root, [](const TSharedRef<SWidget>& Widget)
		{
			return Widget->SupportsKeyboardFocus() && Widget->IsEnabled();
		});
	}
	if (Target.IsValid())
	{
		FSlateApplication::Get().SetKeyboardFocus(Target.ToSharedRef(), EFocusCause::SetDirectly);
	}
}

void SCirrovaInspectorPanel::UpdateErrorText()
{
	if (!ErrorTextWidget.IsValid())
	{
		return;
	}
	ErrorTextWidget->SetError(Controller.IsValid() ? Controller->GetLastErrorText() : FString());
}

void SCirrovaInspectorPanel::RefreshContent()
{
	UpdateErrorText();

	if (!DetailsView.IsValid())
	{
		return;
	}
	if (!Controller.IsValid())
	{
		if (bDetailsViewHasProxy)
		{
			DetailsView->SetObject(nullptr);
			bDetailsViewHasProxy = false;
		}
		DisplayedSelection = FCirrovaEditorSelection();
		return;
	}

	const FCirrovaEditorSelection Selection = Controller->GetSelection();
	if (!Selection.IsValid())
	{
		if (bDetailsViewHasProxy)
		{
			DetailsView->SetObject(nullptr);
			bDetailsViewHasProxy = false;
		}
		DisplayedSelection = FCirrovaEditorSelection();
		return;
	}

	if (!Proxy.IsValid())
	{
		Proxy.Reset(NewObject<UCirrovaInspectorProxy>(GetTransientPackage(), NAME_None, RF_Transient));
	}

	const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot = Controller->GetSnapshot();
	Proxy->bSyncingFromController = true;
	Proxy->Controller = Controller.Get();
	Proxy->SelectionKind = Selection.Kind;
	Proxy->StableId = Selection.Id;
	if (Selection.Kind == ECirrovaSelectionKind::ModuleNode)
	{
		const FCirrovaGraphModule* Module = Snapshot.ModuleGraph.Modules.FindByPredicate(
			[&Selection](const FCirrovaGraphModule& Candidate) { return Candidate.StableId == Selection.Id; });
		if (Module)
		{
			Proxy->LocalTransform = Module->LocalTransform;
		}
		else
		{
			Proxy->LocalTransform = FTransform::Identity;
		}
	}
	Proxy->bSyncingFromController = false;

	const bool bSelectionChanged = !(Selection == DisplayedSelection);
	if (bSelectionChanged || !bDetailsViewHasProxy)
	{
		DetailsView->SetObject(Proxy.Get(), true);
		bDetailsViewHasProxy = true;
	}
	else
	{
		DetailsView->ForceRefresh();
	}
	DisplayedSelection = Selection;
}
