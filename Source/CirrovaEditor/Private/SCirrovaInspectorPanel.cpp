#include "SCirrovaInspectorPanel.h"

#include "CirrovaEditorController.h"
#include "CirrovaEditorGraphUtils.h"
#include "CirrovaModule.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaPresentationRule.h"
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
	const auto MakeDetailsView = [&PropertyEditorModule]()
	{
		FDetailsViewArgs DetailsViewArgs;
		DetailsViewArgs.NameAreaSettings = FDetailsViewArgs::HideNameArea;
		DetailsViewArgs.bUpdatesFromSelection = false;
		DetailsViewArgs.bLockable = false;
		DetailsViewArgs.bAllowSearch = true;
		DetailsViewArgs.bHideSelectionTip = true;
		DetailsViewArgs.bShowOptions = true;
		DetailsViewArgs.bShowPropertyMatrixButton = false;
		DetailsViewArgs.bShowObjectLabel = false;
		DetailsViewArgs.bShowModifiedPropertiesOption = true;
		DetailsViewArgs.bShowDifferingPropertiesOption = false;
		DetailsViewArgs.bShowHiddenPropertiesWhilePlayingOption = false;
		DetailsViewArgs.bShowKeyablePropertiesOption = false;
		DetailsViewArgs.bShowAnimatedPropertiesOption = false;
		DetailsViewArgs.bAllowMultipleTopLevelObjects = false;
		return PropertyEditorModule.CreateDetailView(DetailsViewArgs);
	};
	ProxyDetailsView = MakeDetailsView();
	ModuleDetailsView = MakeDetailsView();
	ModuleDetailsView->SetVisibility(EVisibility::Collapsed);
	ModuleDetailsView->OnFinishedChangingProperties().AddSP(this, &SCirrovaInspectorPanel::HandleModulePropertiesFinished);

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
		.FillHeight(2.0f)
		[
			ProxyDetailsView.ToSharedRef()
		]
		+ SVerticalBox::Slot()
		.FillHeight(3.0f)
		[
			ModuleDetailsView.ToSharedRef()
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

void SCirrovaInspectorPanel::HandleModulePropertiesFinished(const FPropertyChangedEvent& PropertyChangedEvent)
{
	(void)PropertyChangedEvent;
	if (!Controller.IsValid())
	{
		return;
	}
	const FCirrovaEditorSelection Selection = Controller->GetSelection();
	if (Selection.Kind != ECirrovaSelectionKind::ModuleNode)
	{
		return;
	}
	Controller->CommitModuleInstanceEdit(Selection.Id);
	UpdateErrorText();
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
	const auto FocusIn = [](const TSharedRef<SWidget>& Root) -> bool
	{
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
			return true;
		}
		return false;
	};
	if (!Controller.IsValid())
	{
		return;
	}
	const bool bModuleSelected = Controller->GetSelection().Kind == ECirrovaSelectionKind::ModuleNode;
	if (bModuleSelected && ModuleDetailsView.IsValid() && FocusIn(ModuleDetailsView.ToSharedRef()))
	{
		return;
	}
	if (ProxyDetailsView.IsValid())
	{
		FocusIn(ProxyDetailsView.ToSharedRef());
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

	if (!ProxyDetailsView.IsValid() || !ModuleDetailsView.IsValid())
	{
		return;
	}
	if (!Controller.IsValid() || !Controller->GetSelection().IsValid())
	{
		if (bDetailsViewHasProxy)
		{
			ProxyDetailsView->SetObject(nullptr);
			bDetailsViewHasProxy = false;
		}
		if (bModuleDetailsHasObject)
		{
			ModuleDetailsView->SetObject(nullptr);
			ModuleDetailsView->SetVisibility(EVisibility::Collapsed);
			bModuleDetailsHasObject = false;
		}
		DisplayedSelection = FCirrovaEditorSelection();
		DisplayedModuleObject.Reset();
		return;
	}

	if (!Proxy.IsValid())
	{
		Proxy.Reset(NewObject<UCirrovaInspectorProxy>(GetTransientPackage(), NAME_None, RF_Transient));
	}

	const FCirrovaEditorSelection Selection = Controller->GetSelection();
	const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot = Controller->GetSnapshot();
	const FCirrovaGraphModule* ModuleNode = nullptr;
	if (Selection.Kind == ECirrovaSelectionKind::ModuleNode)
	{
		ModuleNode = CirrovaEditorGraph::FindModule(Snapshot.GetModuleGraph(), Selection.Id);
	}
	UObject* ModuleObject = (ModuleNode && ModuleNode->Module)
		? static_cast<UObject*>(ModuleNode->Module.Get())
		: nullptr;
	const bool bModuleIdentityChanged = DisplayedModuleObject.Get() != ModuleObject;
	const FTransform NewTransform = ModuleNode ? ModuleNode->LocalTransform : FTransform::Identity;
	const bool bNewEnabled = ModuleNode ? ModuleNode->bEnabled : true;
	const bool bProxyFieldsChanged = Proxy->StableId != Selection.Id
		|| Proxy->SelectionKind != Selection.Kind
		|| !Proxy->LocalTransform.Equals(NewTransform, KINDA_SMALL_NUMBER)
		|| Proxy->bEnabled != bNewEnabled;

	Proxy->bSyncingFromController = true;
	Proxy->Controller = Controller.Get();
	Proxy->SelectionKind = Selection.Kind;
	Proxy->StableId = Selection.Id;
	Proxy->LocalTransform = NewTransform;
	Proxy->bEnabled = bNewEnabled;
	Proxy->bSyncingFromController = false;

	const bool bSelectionChanged = !(Selection == DisplayedSelection) || !bDetailsViewHasProxy;
	if (bSelectionChanged)
	{
		ProxyDetailsView->SetObject(Proxy.Get(), true);
		bDetailsViewHasProxy = true;
	}
	else if (bProxyFieldsChanged || bModuleIdentityChanged)
	{
		ProxyDetailsView->ForceRefresh();
	}

	if (ModuleObject)
	{
		ModuleDetailsView->SetVisibility(EVisibility::Visible);
		if (!bModuleDetailsHasObject
			|| DisplayedModuleObject.Get() != ModuleObject
			|| bSelectionChanged)
		{
			ModuleDetailsView->SetObject(ModuleObject, true);
			DisplayedModuleObject = ModuleObject;
			bModuleDetailsHasObject = true;
		}
	}
	else
	{
		if (bModuleDetailsHasObject)
		{
			ModuleDetailsView->SetObject(nullptr);
			bModuleDetailsHasObject = false;
		}
		DisplayedModuleObject.Reset();
		ModuleDetailsView->SetVisibility(EVisibility::Collapsed);
	}
	DisplayedSelection = Selection;
}
