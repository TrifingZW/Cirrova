#pragma once

#include "CoreMinimal.h"
#include "EditorUndoClient.h"
#include "Textures/SlateIcon.h"
#include "Toolkits/AssetEditorToolkit.h"

class FCirrovaEditorController;
class UCirrovaVehicleDefinition;
class FExtender;
class FToolBarBuilder;
class FTabManager;
class SDockTab;
class FSpawnTabArgs;

/** 载具定义资产编辑器：页签布局、命令绑定、撤销刷新与面板外壳。 */
class CIRROVAEDITOR_API FCirrovaVehicleDefinitionEditor final
	: public FAssetEditorToolkit
	, public FEditorUndoClient
{
public:
	void Initialize(
		UCirrovaVehicleDefinition* Definition,
		EToolkitMode::Type Mode,
		const TSharedPtr<IToolkitHost>& Host
	);

	virtual ~FCirrovaVehicleDefinitionEditor();

	virtual FName GetToolkitFName() const override;
	virtual FText GetBaseToolkitName() const override;
	virtual FString GetWorldCentricTabPrefix() const override;
	virtual FLinearColor GetWorldCentricTabColorScale() const override;
	virtual void RegisterTabSpawners(const TSharedRef<FTabManager>& TabManager) override;
	virtual void UnregisterTabSpawners(const TSharedRef<FTabManager>& TabManager) override;

	virtual void PostUndo(bool bSuccess) override;
	virtual void PostRedo(bool bSuccess) override;

private:
	void BindCommands();
	void ExtendToolbar();
	void FillToolbar(FToolBarBuilder& ToolbarBuilder);
	void HandleUndo();
	void HandleRedo();
	void HandleCopy();
	void HandlePaste();
	void HandleDelete();
	void HandleSelectAll();
	void HandleCompile();
	void HandleFocusSelection();
	void HandleZoomToFit();
	void HandleAddNode();
	void HandleResetLayout();
	void HandleGenerateDefaultGraph();
	FSlateIcon GetCompileStatusIcon() const;
	FText GetCompileStatusTooltip() const;
	FName GetDiagnosticsTabIconName() const;
	bool CanUndo() const;
	bool CanRedo() const;
	bool CanCopy() const;
	bool CanPaste() const;
	bool CanDelete() const;
	bool CanSelectAll() const;
	bool CanCompile() const;
	bool CanFocusSelection() const;
	bool CanZoomToFit() const;
	bool CanAddNode() const;
	bool CanResetLayout() const;
	bool CanGenerateDefaultGraph() const;

	TSharedRef<SDockTab> SpawnTab_GraphArea(const FSpawnTabArgs& Args);
	TSharedRef<SDockTab> SpawnTab_Palette(const FSpawnTabArgs& Args);
	TSharedRef<SDockTab> SpawnTab_Outline(const FSpawnTabArgs& Args);
	TSharedRef<SDockTab> SpawnTab_Inspector(const FSpawnTabArgs& Args);
	TSharedRef<SDockTab> SpawnTab_Diagnostics(const FSpawnTabArgs& Args);

	TSharedPtr<FCirrovaEditorController> Controller;
	TSharedPtr<FExtender> ToolbarExtender;
};
