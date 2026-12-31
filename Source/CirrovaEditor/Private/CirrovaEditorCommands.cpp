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
	UI_COMMAND(Undo, "撤销", "撤销上一次载具资产编辑", EUserInterfaceActionType::Button,
		FInputChord(EKeys::Z, EModifierKey::Control));
	UI_COMMAND(Redo, "重做", "重做下一次载具资产编辑", EUserInterfaceActionType::Button,
		FInputChord(EKeys::Y, EModifierKey::Control));
	UI_COMMAND(Copy, "复制", "复制当前图选中的节点及内部边", EUserInterfaceActionType::Button,
		FInputChord(EKeys::C, EModifierKey::Control));
	UI_COMMAND(Paste, "粘贴", "把复制的节点粘贴到当前图", EUserInterfaceActionType::Button,
		FInputChord(EKeys::V, EModifierKey::Control));
	UI_COMMAND(Delete, "删除", "删除选中的节点或边", EUserInterfaceActionType::Button,
		FInputChord(EKeys::Delete));
	UI_COMMAND(SelectAll, "全选", "选择图中的全部节点", EUserInterfaceActionType::Button,
		FInputChord(EKeys::A, EModifierKey::Control));
	UI_COMMAND(Compile, "编译", "编译载具资产并刷新编译结果", EUserInterfaceActionType::Button,
		FInputChord(EKeys::F7));
	UI_COMMAND(Validate, "校验", "调用共享运行时校验并刷新诊断", EUserInterfaceActionType::Button,
		FInputChord(EKeys::F5));
	UI_COMMAND(FocusSelection, "聚焦选择", "把画布视野移到当前选择", EUserInterfaceActionType::Button,
		FInputChord(EKeys::F));
	UI_COMMAND(ZoomToFit, "适应画布", "缩放画布以容纳整个图", EUserInterfaceActionType::Button,
		FInputChord(EKeys::Home));
	UI_COMMAND(AddNode, "添加节点", "在画布中心打开节点搜索菜单", EUserInterfaceActionType::Button,
		FInputChord());
	UI_COMMAND(ResetLayout, "重置布局", "清除手动位置并按拓扑自动布局", EUserInterfaceActionType::Button,
		FInputChord());
	UI_COMMAND(GenerateDefaultGraph, "生成默认四轮模块图", "为空定义资产生成默认四轮模块图", EUserInterfaceActionType::Button,
		FInputChord());
}

#undef LOCTEXT_NAMESPACE
