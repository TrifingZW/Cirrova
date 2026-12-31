#pragma once

#include "CoreMinimal.h"
#include "Framework/Commands/Commands.h"
#include "Framework/Commands/UICommandList.h"

/** Cirrova 编辑器命令集：撤销/重做走 UE 事务，图编辑走控制器，校验与视图聚焦。 */
class FCirrovaEditorCommands : public TCommands<FCirrovaEditorCommands>
{
public:
	FCirrovaEditorCommands();

	virtual void RegisterCommands() override;

	TSharedPtr<FUICommandInfo> Undo;
	TSharedPtr<FUICommandInfo> Redo;
	TSharedPtr<FUICommandInfo> Copy;
	TSharedPtr<FUICommandInfo> Paste;
	TSharedPtr<FUICommandInfo> Delete;
	TSharedPtr<FUICommandInfo> SelectAll;
	TSharedPtr<FUICommandInfo> Compile;
	TSharedPtr<FUICommandInfo> Validate;
	TSharedPtr<FUICommandInfo> FocusSelection;
	TSharedPtr<FUICommandInfo> ZoomToFit;
	TSharedPtr<FUICommandInfo> AddNode;
	TSharedPtr<FUICommandInfo> ResetLayout;
	TSharedPtr<FUICommandInfo> GenerateDefaultGraph;
};
