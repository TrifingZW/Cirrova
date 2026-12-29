#pragma once

#include "CoreMinimal.h"
#include "Framework/Commands/Commands.h"
#include "Framework/Commands/UICommandList.h"

/** Cirrova 编辑器面板命令集（撤销/重做/复制/粘贴/删除/校验）；映射到同一 Authoring 会话。 */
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
	TSharedPtr<FUICommandInfo> Validate;
};
