#include "CirrovaVehicleDefinitionEditor.h"

#include "CirrovaEditorCommands.h"
#include "CirrovaEditorController.h"
#include "CirrovaEditorModule.h"
#include "CirrovaVehicleDefinition.h"
#include "Editor.h"
#include "Editor/Transactor.h"
#include "Framework/Docking/TabManager.h"
#include "Framework/MultiBox/MultiBoxBuilder.h"
#include "Framework/MultiBox/MultiBoxExtender.h"
#include "Framework/MultiBox/SToolBarButtonBlock.h"
#include "Framework/Notifications/NotificationManager.h"
#include "SCirrovaDiagnosticsPanel.h"
#include "SCirrovaGraphArea.h"
#include "SCirrovaGraphOutline.h"
#include "SCirrovaInspectorPanel.h"
#include "SCirrovaInputContractPanel.h"
#include "SCirrovaNodePalette.h"
#include "Styling/AppStyle.h"
#include "Textures/SlateIcon.h"
#include "Widgets/DeclarativeSyntaxSupport.h"
#include "Widgets/Docking/SDockTab.h"
#include "Widgets/Notifications/SNotificationList.h"

#define LOCTEXT_NAMESPACE "CirrovaVehicleDefinitionEditor"

namespace
{
	const FName GraphTabId(TEXT("CirrovaEditor.Graph"));
	const FName PaletteTabId(TEXT("CirrovaEditor.Palette"));
	const FName OutlineTabId(TEXT("CirrovaEditor.Outline"));
	const FName InspectorTabId(TEXT("CirrovaEditor.Inspector"));
	const FName DiagnosticsTabId(TEXT("CirrovaEditor.Diagnostics"));
	const FName InputContractTabId(TEXT("CirrovaEditor.InputContract"));

	TSharedRef<FTabManager::FLayout> BuildDefaultCirrovaLayout()
	{
		return FTabManager::NewLayout("CirrovaVehicleDefinitionEditor_Layout_v8")
			->AddArea
			(
				FTabManager::NewPrimaryArea()
				->SetOrientation(Orient_Vertical)
				->Split
				(
					FTabManager::NewSplitter()
					->SetOrientation(Orient_Horizontal)
					->Split
					(
						FTabManager::NewStack()
						->SetSizeCoefficient(0.18f)
						->SetForegroundTab(PaletteTabId)
						->AddTab(PaletteTabId, ETabState::OpenedTab)
						->AddTab(OutlineTabId, ETabState::OpenedTab)
					)
					->Split
					(
						FTabManager::NewSplitter()
						->SetOrientation(Orient_Vertical)
						->SetSizeCoefficient(0.50f)
						->Split
						(
							FTabManager::NewStack()
							->SetSizeCoefficient(0.78f)
							->SetForegroundTab(GraphTabId)
							->AddTab(GraphTabId, ETabState::OpenedTab)
						)
						->Split
						(
							FTabManager::NewStack()
							->SetSizeCoefficient(0.22f)
							->SetForegroundTab(DiagnosticsTabId)
							->AddTab(DiagnosticsTabId, ETabState::OpenedTab)
							->AddTab(InputContractTabId, ETabState::OpenedTab)
					)
					)
					->Split
					(
						FTabManager::NewStack()
						->SetSizeCoefficient(0.32f)
						->SetForegroundTab(InspectorTabId)
						->AddTab(InspectorTabId, ETabState::OpenedTab)
					)
				)
			);
	}
}

void FCirrovaVehicleDefinitionEditor::Initialize(
	UCirrovaVehicleDefinition* Definition,
	const EToolkitMode::Type Mode,
	const TSharedPtr<IToolkitHost>& Host
)
{
	if (!Definition)
	{
		return;
	}
	Definition->SetFlags(RF_Transactional);
	Controller = MakeShared<FCirrovaEditorController>(Definition);
	if (!FCirrovaEditorCommands::IsRegistered())
	{
		FCirrovaEditorCommands::Register();
	}
	BindCommands();

	const TSharedRef<FTabManager::FLayout> Layout = BuildDefaultCirrovaLayout();
	FAssetEditorToolkit::InitAssetEditor(
		Mode,
		Host,
		FName(TEXT("CirrovaVehicleDefinitionEditor")),
		Layout,
		true,
		true,
		Definition);
	ExtendToolbar();
	RegenerateMenusAndToolbars();
	if (GEditor)
	{
		GEditor->RegisterForUndo(this);
	}
	Controller->OnInspectorFocusRequested.AddLambda([this]()
	{
		if (TabManager.IsValid())
		{
			TabManager->TryInvokeTab(FTabId(InspectorTabId));
		}
	});
	Controller->OnJumpRequested.AddLambda([this]()
	{
		if (!Controller.IsValid())
		{
			return;
		}
		const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget& JumpTarget = Controller->GetLastJumpTarget();
		if (JumpTarget.GraphKind == FName(TEXT("InputContract")))
		{
			if (TabManager.IsValid())
			{
				TabManager->TryInvokeTab(FTabId(InputContractTabId));
			}
			return;
		}
		if (JumpTarget.bResolved && !Controller->GetSelection().IsValid())
		{
			const FString Message = JumpTarget.Label.IsEmpty() ? FString(TEXT("已定位诊断目标")) : JumpTarget.Label;
			FNotificationInfo Info(FText::FromString(Message));
			Info.ExpireDuration = 3.5f;
			Info.bFireAndForget = true;
			FSlateNotificationManager::Get().AddNotification(Info);
		}
	});
}

FCirrovaVehicleDefinitionEditor::~FCirrovaVehicleDefinitionEditor()
{
	if (GEditor)
	{
		GEditor->UnregisterForUndo(this);
	}
	Controller.Reset();
}

FName FCirrovaVehicleDefinitionEditor::GetToolkitFName() const
{
	return FName(TEXT("CirrovaVehicleDefinitionEditor"));
}

FText FCirrovaVehicleDefinitionEditor::GetBaseToolkitName() const
{
	return LOCTEXT("BaseToolkitName", "Cirrova 载具");
}

FString FCirrovaVehicleDefinitionEditor::GetWorldCentricTabPrefix() const
{
	return FString(TEXT("Cirrova"));
}

FLinearColor FCirrovaVehicleDefinitionEditor::GetWorldCentricTabColorScale() const
{
	return FLinearColor(0.3f, 0.4f, 0.8f, 1.0f);
}

void FCirrovaVehicleDefinitionEditor::RegisterTabSpawners(const TSharedRef<FTabManager>& InTabManager)
{
	WorkspaceMenuCategory = InTabManager->AddLocalWorkspaceMenuCategory(
		LOCTEXT("WorkspaceMenuName", "Cirrova 载具"));
	const TSharedRef<FWorkspaceItem> MenuCategory = WorkspaceMenuCategory.ToSharedRef();
	FAssetEditorToolkit::RegisterTabSpawners(InTabManager);

	InTabManager->RegisterTabSpawner(
		GraphTabId,
		FOnSpawnTab::CreateSP(this, &FCirrovaVehicleDefinitionEditor::SpawnTab_GraphArea))
		.SetDisplayName(LOCTEXT("GraphTabName", "图"))
		.SetGroup(MenuCategory)
		.SetIcon(FSlateIcon(FAppStyle::GetAppStyleSetName(), TEXT("GraphEditor.EventGraph_16x")));
	InTabManager->RegisterTabSpawner(
		PaletteTabId,
		FOnSpawnTab::CreateSP(this, &FCirrovaVehicleDefinitionEditor::SpawnTab_Palette))
		.SetDisplayName(LOCTEXT("PaletteTabName", "节点库"))
		.SetGroup(MenuCategory)
		.SetIcon(FSlateIcon(FAppStyle::GetAppStyleSetName(), TEXT("Icons.Plus")));
	InTabManager->RegisterTabSpawner(
		OutlineTabId,
		FOnSpawnTab::CreateSP(this, &FCirrovaVehicleDefinitionEditor::SpawnTab_Outline))
		.SetDisplayName(LOCTEXT("OutlineTabName", "图大纲"))
		.SetGroup(MenuCategory)
		.SetIcon(FSlateIcon(FAppStyle::GetAppStyleSetName(), TEXT("Icons.EditHierarchy")));
	InTabManager->RegisterTabSpawner(
		InspectorTabId,
		FOnSpawnTab::CreateSP(this, &FCirrovaVehicleDefinitionEditor::SpawnTab_Inspector))
		.SetDisplayName(LOCTEXT("InspectorTabName", "细节"))
		.SetGroup(MenuCategory)
		.SetIcon(FSlateIcon(FAppStyle::GetAppStyleSetName(), TEXT("Icons.Details")));
	InTabManager->RegisterTabSpawner(
		DiagnosticsTabId,
		FOnSpawnTab::CreateSP(this, &FCirrovaVehicleDefinitionEditor::SpawnTab_Diagnostics))
		.SetDisplayName(LOCTEXT("DiagnosticsTabName", "编译结果"))
		.SetGroup(MenuCategory)
		.SetIcon(FSlateIcon(FAppStyle::GetAppStyleSetName(), GetDiagnosticsTabIconName()));
	InTabManager->RegisterTabSpawner(
		InputContractTabId,
		FOnSpawnTab::CreateLambda([this](const FSpawnTabArgs& Args) -> TSharedRef<SDockTab>
		{
			check(Args.GetTabId().TabType == InputContractTabId);
			return SNew(SDockTab)
				.TabRole(ETabRole::PanelTab)
				.Label(LOCTEXT("InputContractTabLabel", "输入契约"))
				[
					SNew(SCirrovaInputContractPanel).Controller(Controller)
				];
		}))
		.SetDisplayName(LOCTEXT("InputContractTabName", "输入契约"))
		.SetGroup(MenuCategory)
		.SetIcon(FSlateIcon(FAppStyle::GetAppStyleSetName(), TEXT("Icons.TokenTextBox")));
}

void FCirrovaVehicleDefinitionEditor::UnregisterTabSpawners(const TSharedRef<FTabManager>& InTabManager)
{
	FAssetEditorToolkit::UnregisterTabSpawners(InTabManager);
	InTabManager->UnregisterTabSpawner(GraphTabId);
	InTabManager->UnregisterTabSpawner(PaletteTabId);
	InTabManager->UnregisterTabSpawner(OutlineTabId);
	InTabManager->UnregisterTabSpawner(InspectorTabId);
	InTabManager->UnregisterTabSpawner(DiagnosticsTabId);
	InTabManager->UnregisterTabSpawner(InputContractTabId);
}

void FCirrovaVehicleDefinitionEditor::PostUndo(bool bSuccess)
{
	if (bSuccess && Controller.IsValid())
	{
		Controller->SyncFromDefinition();
	}
}

void FCirrovaVehicleDefinitionEditor::PostRedo(bool bSuccess)
{
	PostUndo(bSuccess);
}


void FCirrovaVehicleDefinitionEditor::BindCommands()
{
	const FCirrovaEditorCommands& Commands = FCirrovaEditorCommands::Get();

	ToolkitCommands->MapAction(
		Commands.Undo,
		FExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::HandleUndo),
		FCanExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::CanUndo));
	ToolkitCommands->MapAction(
		Commands.Redo,
		FExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::HandleRedo),
		FCanExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::CanRedo));
	ToolkitCommands->MapAction(
		Commands.Copy,
		FExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::HandleCopy),
		FCanExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::CanCopy));
	ToolkitCommands->MapAction(
		Commands.Paste,
		FExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::HandlePaste),
		FCanExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::CanPaste));
	ToolkitCommands->MapAction(
		Commands.Delete,
		FExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::HandleDelete),
		FCanExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::CanDelete));
	ToolkitCommands->MapAction(
		Commands.SelectAll,
		FExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::HandleSelectAll),
		FCanExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::CanSelectAll));
	ToolkitCommands->MapAction(
		Commands.Compile,
		FExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::HandleCompile),
		FCanExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::CanCompile));
	ToolkitCommands->MapAction(
		Commands.FocusSelection,
		FExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::HandleFocusSelection),
		FCanExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::CanFocusSelection));
	ToolkitCommands->MapAction(
		Commands.ZoomToFit,
		FExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::HandleZoomToFit),
		FCanExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::CanZoomToFit));
	ToolkitCommands->MapAction(
		Commands.AddNode,
		FExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::HandleAddNode),
		FCanExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::CanAddNode));
	ToolkitCommands->MapAction(
		Commands.ResetLayout,
		FExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::HandleResetLayout),
		FCanExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::CanResetLayout));
	ToolkitCommands->MapAction(
		Commands.GenerateDefaultGraph,
		FExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::HandleGenerateDefaultGraph),
		FCanExecuteAction::CreateSP(this, &FCirrovaVehicleDefinitionEditor::CanGenerateDefaultGraph));
}

void FCirrovaVehicleDefinitionEditor::ExtendToolbar()
{
	if (ToolbarExtender.IsValid())
	{
		RemoveToolbarExtender(ToolbarExtender);
		ToolbarExtender.Reset();
	}

	ToolbarExtender = MakeShared<FExtender>();
	ToolbarExtender->AddToolBarExtension(
		TEXT("Asset"),
		EExtensionHook::After,
		ToolkitCommands,
		FToolBarExtensionDelegate::CreateSP(this, &FCirrovaVehicleDefinitionEditor::FillToolbar));
	AddToolbarExtender(ToolbarExtender);
}

void FCirrovaVehicleDefinitionEditor::FillToolbar(FToolBarBuilder& ToolbarBuilder)
{
	const FCirrovaEditorCommands& Commands = FCirrovaEditorCommands::Get();
	const auto MakeIcon = [](const TCHAR* IconName)
	{
		return FSlateIcon(FAppStyle::GetAppStyleSetName(), IconName);
	};

	TSharedPtr<FToolBarButtonBlock> CompileButton = ToolbarBuilder.AddToolBarButton(
		Commands.Compile,
		NAME_None,
		TAttribute<FText>(),
		TAttribute<FText>::CreateSP(this, &FCirrovaVehicleDefinitionEditor::GetCompileStatusTooltip),
		TAttribute<FSlateIcon>::CreateSP(this, &FCirrovaVehicleDefinitionEditor::GetCompileStatusIcon));
	if (CompileButton.IsValid())
	{
		CompileButton->SetStyleNameOverride(FName(TEXT("CalloutToolbar")));
	}
	ToolbarBuilder.AddSeparator();
	ToolbarBuilder.AddToolBarButton(Commands.AddNode, NAME_None, TAttribute<FText>(), TAttribute<FText>(), MakeIcon(TEXT("Icons.Plus")));
	ToolbarBuilder.AddToolBarButton(Commands.ResetLayout, NAME_None, TAttribute<FText>(), TAttribute<FText>(), MakeIcon(TEXT("Icons.Layout")));
	ToolbarBuilder.AddToolBarButton(Commands.ZoomToFit, NAME_None, TAttribute<FText>(), TAttribute<FText>(), MakeIcon(TEXT("Icons.Fullscreen")));
	ToolbarBuilder.AddToolBarButton(Commands.GenerateDefaultGraph, NAME_None, TAttribute<FText>(), TAttribute<FText>(), MakeIcon(TEXT("Icons.AddCircle")));
}

FName FCirrovaVehicleDefinitionEditor::GetDiagnosticsTabIconName() const
{
	if (Controller.IsValid())
	{
		int32 ErrorCount = 0;
		int32 WarningCount = 0;
		for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Controller->GetValidation().Diagnostics)
		{
			if (Diagnostic.IsError())
			{
				++ErrorCount;
			}
			else if (Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Warning)
			{
				++WarningCount;
			}
		}
		if (ErrorCount > 0)
		{
			return FName(TEXT("Icons.Error"));
		}
		if (WarningCount > 0)
		{
			return FName(TEXT("Icons.Warning"));
		}
		return FName(TEXT("Icons.Info"));
	}
	return FName(TEXT("Icons.Warning"));
}

FSlateIcon FCirrovaVehicleDefinitionEditor::GetCompileStatusIcon() const
{
	FName OverlayName(TEXT("Blueprint.CompileStatus.Overlay.Unknown"));
	if (Controller.IsValid())
	{
		int32 ErrorCount = 0;
		int32 WarningCount = 0;
		for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Controller->GetValidation().Diagnostics)
		{
			if (Diagnostic.IsError())
			{
				++ErrorCount;
			}
			else if (Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Warning)
			{
				++WarningCount;
			}
		}
		OverlayName = ErrorCount > 0
			? FName(TEXT("Blueprint.CompileStatus.Overlay.Error"))
			: (WarningCount > 0 ? FName(TEXT("Blueprint.CompileStatus.Overlay.Warning")) : FName(TEXT("Blueprint.CompileStatus.Overlay.Good")));
	}
	return FSlateIcon(FAppStyle::GetAppStyleSetName(), FName(TEXT("Blueprint.CompileStatus.Background")), NAME_None, OverlayName);
}

FText FCirrovaVehicleDefinitionEditor::GetCompileStatusTooltip() const
{
	if (!Controller.IsValid())
	{
		return LOCTEXT("CompileTooltipUnavailable", "无法编译");
	}
	int32 ErrorCount = 0;
	int32 WarningCount = 0;
	for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Controller->GetValidation().Diagnostics)
	{
		if (Diagnostic.IsError())
		{
			++ErrorCount;
		}
		else if (Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Warning)
		{
			++WarningCount;
		}
	}
	if (ErrorCount > 0)
	{
		return FText::FromString(FString::Printf(TEXT("编译失败：%d 个错误，%d 个警告（F7 重新编译）"), ErrorCount, WarningCount));
	}
	if (WarningCount > 0)
	{
		return FText::FromString(FString::Printf(TEXT("编译通过：%d 个警告（F7 重新编译）"), WarningCount));
	}
	return LOCTEXT("CompileTooltipGood", "编译通过（F7 重新编译）");
}

void FCirrovaVehicleDefinitionEditor::HandleUndo()
{
	if (GEditor)
	{
		GEditor->UndoTransaction();
	}
}

void FCirrovaVehicleDefinitionEditor::HandleRedo()
{
	if (GEditor)
	{
		GEditor->RedoTransaction();
	}
}

void FCirrovaVehicleDefinitionEditor::HandleCopy()
{
	if (Controller.IsValid() && !Controller->CopySelection())
	{
		UE_LOG(LogCirrovaEditor, Warning, TEXT("复制失败：%s"), *Controller->GetLastErrorText());
	}
}

void FCirrovaVehicleDefinitionEditor::HandlePaste()
{
	if (Controller.IsValid() && !Controller->Paste())
	{
		UE_LOG(LogCirrovaEditor, Warning, TEXT("粘贴失败：%s"), *Controller->GetLastErrorText());
	}
}

void FCirrovaVehicleDefinitionEditor::HandleDelete()
{
	if (Controller.IsValid() && !Controller->DeleteSelection())
	{
		UE_LOG(LogCirrovaEditor, Warning, TEXT("删除失败：%s"), *Controller->GetLastErrorText());
	}
}

void FCirrovaVehicleDefinitionEditor::HandleSelectAll()
{
	if (Controller.IsValid())
	{
		Controller->SelectAllNodes();
	}
}

void FCirrovaVehicleDefinitionEditor::HandleCompile()
{
	if (Controller.IsValid())
	{
		Controller->Compile();
	}
}

void FCirrovaVehicleDefinitionEditor::HandleFocusSelection()
{
	if (Controller.IsValid())
	{
		Controller->RequestFocusSelection();
	}
}

void FCirrovaVehicleDefinitionEditor::HandleZoomToFit()
{
	if (Controller.IsValid())
	{
		Controller->RequestZoomToFit();
	}
}

void FCirrovaVehicleDefinitionEditor::HandleAddNode()
{
	if (Controller.IsValid())
	{
		Controller->RequestCreateNode();
	}
}

void FCirrovaVehicleDefinitionEditor::HandleResetLayout()
{
	if (Controller.IsValid())
	{
		Controller->ResetLayout();
	}
}

void FCirrovaVehicleDefinitionEditor::HandleGenerateDefaultGraph()
{
	if (Controller.IsValid() && !Controller->InitializeDefaultDefinition())
	{
		UE_LOG(LogCirrovaEditor, Warning, TEXT("生成默认图失败：%s"), *Controller->GetLastErrorText());
	}
}

bool FCirrovaVehicleDefinitionEditor::CanUndo() const
{
	return GEditor && GEditor->Trans && GEditor->Trans->CanUndo();
}

bool FCirrovaVehicleDefinitionEditor::CanRedo() const
{
	return GEditor && GEditor->Trans && GEditor->Trans->CanRedo();
}

bool FCirrovaVehicleDefinitionEditor::CanCopy() const
{
	return Controller.IsValid() && Controller->GetSelected().Num() > 0;
}

bool FCirrovaVehicleDefinitionEditor::CanPaste() const
{
	if (!Controller.IsValid())
	{
		return false;
	}
	const CirrovaAuthoring::FCirrovaAuthoringSession& Session = Controller->GetSession();
	return Session.GetClipboardNodeCount() > 0;
}

bool FCirrovaVehicleDefinitionEditor::CanDelete() const
{
	return Controller.IsValid()
		&& (Controller->GetSelection().IsValid() || Controller->GetSelected().Num() > 0);
}

bool FCirrovaVehicleDefinitionEditor::CanSelectAll() const
{
	return Controller.IsValid();
}

bool FCirrovaVehicleDefinitionEditor::CanCompile() const
{
	return Controller.IsValid() && Controller->GetDefinition() != nullptr;
}

bool FCirrovaVehicleDefinitionEditor::CanFocusSelection() const
{
	return Controller.IsValid() && Controller->GetSelection().IsValid();
}

bool FCirrovaVehicleDefinitionEditor::CanZoomToFit() const
{
	return Controller.IsValid();
}

bool FCirrovaVehicleDefinitionEditor::CanAddNode() const
{
	return Controller.IsValid();
}

bool FCirrovaVehicleDefinitionEditor::CanResetLayout() const
{
	return Controller.IsValid();
}

bool FCirrovaVehicleDefinitionEditor::CanGenerateDefaultGraph() const
{
	return Controller.IsValid() && Controller->IsDefinitionEmpty();
}

TSharedRef<SDockTab> FCirrovaVehicleDefinitionEditor::SpawnTab_GraphArea(const FSpawnTabArgs& Args)
{
	check(Args.GetTabId().TabType == GraphTabId);
	return SNew(SDockTab)
		.TabRole(ETabRole::PanelTab)
		.Label(LOCTEXT("GraphTabLabel", "图"))
		[
			SNew(SCirrovaGraphArea).Controller(Controller).ToolkitCommands(ToolkitCommands)
		];
}

TSharedRef<SDockTab> FCirrovaVehicleDefinitionEditor::SpawnTab_Palette(const FSpawnTabArgs& Args)
{
	check(Args.GetTabId().TabType == PaletteTabId);
	return SNew(SDockTab)
		.TabRole(ETabRole::PanelTab)
		.Label(LOCTEXT("PaletteTabLabel", "节点库"))
		[
			SNew(SCirrovaNodePalette).Controller(Controller)
		];
}

TSharedRef<SDockTab> FCirrovaVehicleDefinitionEditor::SpawnTab_Outline(const FSpawnTabArgs& Args)
{
	check(Args.GetTabId().TabType == OutlineTabId);
	return SNew(SDockTab)
		.TabRole(ETabRole::PanelTab)
		.Label(LOCTEXT("OutlineTabLabel", "图大纲"))
		[
			SNew(SCirrovaGraphOutline).Controller(Controller)
		];
}

TSharedRef<SDockTab> FCirrovaVehicleDefinitionEditor::SpawnTab_Inspector(const FSpawnTabArgs& Args)
{
	check(Args.GetTabId().TabType == InspectorTabId);
	return SNew(SDockTab)
		.TabRole(ETabRole::PanelTab)
		.Label(LOCTEXT("InspectorTabLabel", "细节"))
		[
			SNew(SCirrovaInspectorPanel).Controller(Controller)
		];
}

TSharedRef<SDockTab> FCirrovaVehicleDefinitionEditor::SpawnTab_Diagnostics(const FSpawnTabArgs& Args)
{
	check(Args.GetTabId().TabType == DiagnosticsTabId);
	return SNew(SDockTab)
		.TabRole(ETabRole::PanelTab)
		.Label(LOCTEXT("DiagnosticsTabLabel", "编译结果"))
		[
			SNew(SCirrovaDiagnosticsPanel).Controller(Controller)
		];
}

#undef LOCTEXT_NAMESPACE
