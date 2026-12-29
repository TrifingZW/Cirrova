#include "CirrovaEditorCommands.h"

#include "Styling/AppStyle.h"

#define LOCTEXT_NAMESPACE "CirrovaEditorCommands"

FCirrovaEditorCommands::FCirrovaEditorCommands()
	: TCommands<FCirrovaEditorCommands>(
		TEXT("CirrovaEditorCommands"),
		NSLOCTEXT("CirrovaEditorCommands", "Context", "Cirrova 编辑器"),
		NAME_None,
		FAppStyle::GetAppStyleSetName())
{
}

void FCirrovaEditorCommands::RegisterCommands()
{
	UI_COMMAND(Undo, "撤销", "撤销上一次图编辑操作", EUserInterfaceActionType::Button,
		FInputChord(EKeys::Z, EModifierKey::Control));
	UI_COMMAND(Redo, "重做", "重做下一次图编辑操作", EUserInterfaceActionType::Button,
		FInputChord(EKeys::Y, EModifierKey::Control));
	UI_COMMAND(Copy, "复制", "复制选中的模块图节点及内部边", EUserInterfaceActionType::Button,
		FInputChord(EKeys::C, EModifierKey::Control));
	UI_COMMAND(Paste, "粘贴", "粘贴复制的模块图节点及内部边", EUserInterfaceActionType::Button,
		FInputChord(EKeys::V, EModifierKey::Control));
	UI_COMMAND(Delete, "删除", "删除指定节点或边", EUserInterfaceActionType::Button,
		FInputChord(EKeys::Delete));
	UI_COMMAND(Validate, "校验", "调用共享运行时校验并刷新诊断", EUserInterfaceActionType::Button,
		FInputChord(EKeys::F5));
}

#undef LOCTEXT_NAMESPACE
