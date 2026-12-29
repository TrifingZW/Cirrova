#include "SCirrovaAuthoringPanel.h"

#include "CirrovaEditorCommands.h"
#include "CirrovaEditorGraphController.h"
#include "CirrovaEditorModule.h"
#include "CirrovaRoleContract.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "Editor.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/Actor.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Selection.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Layout/SSplitter.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SEditableTextBox.h"
#include "Widgets/Text/STextBlock.h"
#include "Widgets/Views/SListView.h"

namespace
{
	FString PortSummaryText(const TArray<CirrovaAuthoring::FCirrovaPortTypeInfo>& Ports)
	{
		TArray<FString> Parts;
		for (const CirrovaAuthoring::FCirrovaPortTypeInfo& Port : Ports)
		{
			Parts.Add(FString::Printf(TEXT("%s[方向=%s|域=%s|单位=%s|%s%s|容量=%d]"),
				*Port.Name.ToString(), *Port.DirectionText, *Port.DomainText, *Port.UnitText,
				Port.bRequiredByMode ? TEXT("必需") : TEXT("可选"),
				Port.bForbiddenByMode ? TEXT(",禁止") : TEXT(""),
				Port.MaxConnections));
		}
		return FString::Join(Parts, TEXT(" "));
	}

	FText CommandButtonText(const TCHAR* Label)
	{
		return FText::FromString(Label);
	}
}

void SCirrovaAuthoringPanel::Construct(const FArguments& InArgs)
{
	Controller = MakeShared<FCirrovaEditorGraphController>();
	CommandList = MakeShared<FUICommandList>();
	MapCommands();
	ModuleTypes = CirrovaAuthoring::GetModuleLibrary();
	ModuleItems.Reset();
	for (const CirrovaAuthoring::FCirrovaModuleTypeInfo& Info : ModuleTypes)
	{
		ModuleItems.Add(MakeShared<FString>(FString::Printf(TEXT("%s | %s | 端口：%s"),
			*Info.TypeId.ToString(), *Info.ExecutionClassText, *PortSummaryText(Info.Ports))));
	}

	ChannelInputText = FText::FromString(TEXT("ThrustChannel"));
	AnchorInputText = FText::FromString(TEXT("Pto1"));
	SourceNodeInputText = FText::FromString(TEXT("1"));
	SourcePortInputText = FText::FromString(TEXT("Level"));
	TargetNodeInputText = FText::FromString(TEXT("10"));
	TargetPortInputText = FText::FromString(TEXT("Trigger"));
	NodeIdsInputText = FText::FromString(TEXT(""));
	NodeIdInputText = FText::FromString(TEXT(""));
	EdgeIdInputText = FText::FromString(TEXT(""));
	NewSourceNodeInputText = FText::FromString(TEXT("1"));
	NewSourcePortInputText = FText::FromString(TEXT("Level"));
	NewTargetNodeInputText = FText::FromString(TEXT("10"));
	NewTargetPortInputText = FText::FromString(TEXT("Trigger"));
	OldRoleInputText = FText::FromString(TEXT("FrontLeft"));
	NewRoleInputText = FText::FromString(TEXT("FrontLeft"));
	SavePathInputText = FText::FromString(TEXT("/Game/Cirrova"));
	SaveNameInputText = FText::FromString(TEXT("DA_VehicleDefinition"));
	ImportDirectoryInputText = FText::FromString(FPaths::Combine(
		FPaths::ProjectSavedDir(), TEXT("CirrovaTests"), TEXT("EditorImportPreview")));

	SetDefinition(InArgs._Definition);

	ChildSlot
	[
		SNew(SBorder)
		.Padding(4.0f)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 4)
			[
				BuildToolbar()
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 4)
			[
				SNew(STextBlock)
				.Text_Lambda([this]() { return StatusText; })
				.AutoWrapText(true)
			]
			+ SVerticalBox::Slot().FillHeight(1.0f)
			[
				SNew(SSplitter)
				+ SSplitter::Slot().Value(0.28f)
				[
					BuildModuleLibraryPane()
				]
				+ SSplitter::Slot().Value(0.42f)
				[
					BuildGraphEditPane()
				]
				+ SSplitter::Slot().Value(0.30f)
				[
					SNew(SVerticalBox)
					+ SVerticalBox::Slot().FillHeight(0.55f)
					[
						BuildInspectionPane()
					]
					+ SVerticalBox::Slot().FillHeight(0.45f)
					[
						BuildLegacyImportPane()
					]
				]
			]
		]
	];
	RefreshAll();
}

void SCirrovaAuthoringPanel::SetDefinition(UCirrovaVehicleDefinition* InDefinition)
{
	DefinitionAsset = InDefinition;
	if (Controller.IsValid())
	{
		Controller->InitializeFromDefinition(InDefinition, InDefinition ? InDefinition->GetPathName() : FString());
	}
	SelectedModuleIndex = INDEX_NONE;
	SelectedSuggestionIndex = INDEX_NONE;
	SelectedDiagnosticIndex = INDEX_NONE;
	SuggestionItems.Reset();
	SuggestionData.Reset();
	LegacyPreview.Reset();
	LegacyReportText = FText::GetEmpty();
	JumpStatusText = FText::GetEmpty();
	if (InDefinition)
	{
		SetStatus(FString::Printf(TEXT("正在编辑定义资产：%s"), *InDefinition->GetPathName()));
	}
	else
	{
		SetStatus(TEXT("未打开定义资产；面板使用空专家编写会话。"));
	}
	RefreshAll();
}

void SCirrovaAuthoringPanel::MapCommands()
{
	const FCirrovaEditorCommands& Commands = FCirrovaEditorCommands::Get();
	CommandList->MapAction(Commands.Undo, FExecuteAction::CreateSP(this, &SCirrovaAuthoringPanel::HandleUndo));
	CommandList->MapAction(Commands.Redo, FExecuteAction::CreateSP(this, &SCirrovaAuthoringPanel::HandleRedo));
	CommandList->MapAction(Commands.Copy, FExecuteAction::CreateSP(this, &SCirrovaAuthoringPanel::HandleCopy));
	CommandList->MapAction(Commands.Paste, FExecuteAction::CreateSP(this, &SCirrovaAuthoringPanel::HandlePaste));
	CommandList->MapAction(Commands.Delete, FExecuteAction::CreateSP(this, &SCirrovaAuthoringPanel::HandleDelete));
	CommandList->MapAction(Commands.Validate, FExecuteAction::CreateSP(this, &SCirrovaAuthoringPanel::HandleValidate));
}

TSharedRef<SWidget> SCirrovaAuthoringPanel::BuildToolbar()
{
	const FCirrovaEditorCommands& Commands = FCirrovaEditorCommands::Get();
	const auto MakeCommandButton = [this](const TSharedPtr<FUICommandInfo>& Command, const TCHAR* Label, const TCHAR* Tip) -> TSharedRef<SWidget>
	{
		return SNew(SButton)
			.Text(CommandButtonText(Label))
			.ToolTipText(FText::FromString(Tip))
			.OnClicked_Lambda([this, Command]()
			{
				if (Command.IsValid()) { CommandList->ExecuteAction(Command.ToSharedRef()); }
				return FReply::Handled();
			});
	};
	return SNew(SHorizontalBox)
		+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
		[MakeCommandButton(Commands.Undo, TEXT("撤销 (Ctrl+Z)"), TEXT("撤销上一次图编辑（与运行时同一会话撤销栈）"))]
		+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
		[MakeCommandButton(Commands.Redo, TEXT("重做 (Ctrl+Y)"), TEXT("重做下一次图编辑"))]
		+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
		[MakeCommandButton(Commands.Copy, TEXT("复制 (Ctrl+C)"), TEXT("复制节点 ID 列表中的节点及内部边"))]
		+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
		[MakeCommandButton(Commands.Paste, TEXT("粘贴 (Ctrl+V)"), TEXT("粘贴到当前图（复制粘贴不新建运行时格式）"))]
		+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
		[MakeCommandButton(Commands.Delete, TEXT("删除 (Del)"), TEXT("删除指定节点或边"))]
		+ SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 4, 0)
		[MakeCommandButton(Commands.Validate, TEXT("校验 (F5)"), TEXT("调用与运行时编译共享的校验实现并刷新诊断"))]
		+ SHorizontalBox::Slot().AutoWidth().Padding(8, 0, 0, 0)
		[
			SNew(SButton)
			.Text(FText::FromString(TEXT("显式保存当前定义资产")))
			.OnClicked_Lambda([this]() { HandleSaveOpenedAsset(); return FReply::Handled(); })
		]
		+ SHorizontalBox::Slot().AutoWidth().Padding(4, 0, 0, 0)
		[
			SNew(SButton)
			.Text(FText::FromString(TEXT("导出规范快照文本")))
			.ToolTipText(FText::FromString(TEXT("显式把当前规范快照写入 Saved/CirrovaTests/EditorDefinitionSnapshots")))
			.OnClicked_Lambda([this]()
			{
				if (Controller.IsValid())
				{
					WriteCanonicalSnapshotSidecar(DefinitionAsset.IsValid()
						? DefinitionAsset->GetName() : FString(TEXT("UnsavedDefinition")));
					SetStatus(TEXT("已显式写出规范快照文本（Saved/CirrovaTests/EditorDefinitionSnapshots）。"));
				}
				return FReply::Handled();
			})
		];
}

TSharedRef<SWidget> SCirrovaAuthoringPanel::BuildModuleLibraryPane()
{
	return SNew(SBorder)
		.Padding(4.0f)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(STextBlock)
				.Text(FText::FromString(TEXT("模块库与端口类型（文本：方向/类型域/单位/必需/禁止/模式/参数/输出）")))
				.AutoWrapText(true)
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 4.0f)
			[
				SNew(SBox).HeightOverride(200.0f)
				[
					SAssignNew(ModuleListView, SListView<TSharedPtr<FString>>)
					.ListItemsSource(&ModuleItems)
					.OnGenerateRow(this, &SCirrovaAuthoringPanel::OnGenerateRow)
					.OnSelectionChanged(this, &SCirrovaAuthoringPanel::OnModuleSelectionChanged)
				]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 4.0f)
			[
				SNew(SButton)
				.Text(FText::FromString(TEXT("用所选模块类型创建模块节点")))
				.OnClicked_Lambda([this]() { HandleCreateModule(); return FReply::Handled(); })
			]
			+ SVerticalBox::Slot().FillHeight(1.0f)
			[
				SNew(SBorder)
				.Padding(4.0f)
				[
					SNew(SScrollBox)
					+ SScrollBox::Slot()
					[
						SNew(STextBlock)
						.Text_Lambda([this]() { return ModuleDetailText; })
						.AutoWrapText(true)
					]
				]
			]
		];
}

TSharedRef<SWidget> SCirrovaAuthoringPanel::BuildGraphEditPane()
{
	const auto MakeField = [](FText* Field) -> TSharedRef<SWidget>
	{
		return SNew(SEditableTextBox)
			.Text_Lambda([Field]() { return *Field; })
			.OnTextChanged_Lambda([Field](const FText& NewText) { *Field = NewText; });
	};
	const auto MakeButton = [](const FString& Label, TFunction<void()> Action) -> TSharedRef<SWidget>
	{
		return SNew(SButton)
			.Text(FText::FromString(Label))
			.OnClicked_Lambda([Action = MoveTemp(Action)]() { Action(); return FReply::Handled(); });
	};
	const auto MakeRow = [](const TCHAR* Label, TSharedRef<SWidget> Field, TSharedRef<SWidget> Button) -> TSharedRef<SWidget>
	{
		return SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 2, 4, 2)
			[
				SNew(STextBlock).Text(FText::FromString(Label))
			]
			+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center).Padding(0, 2, 4, 2)
			[
				Field
			]
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 2, 0, 2)
			[
				Button
			];
	};

	return SNew(SBorder)
		.Padding(4.0f)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(STextBlock)
				.Text(FText::FromString(TEXT("模块图（控制源/锚点/模块/边）")))
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 4.0f)
			[
				SNew(SBox).HeightOverride(140.0f)
				[
					SNew(SBorder)
					.Padding(2.0f)
					[
						SNew(SScrollBox)
						+ SScrollBox::Slot()
						[
							SNew(STextBlock)
							.Text_Lambda([this]() { return GraphText; })
							.AutoWrapText(true)
						]
					]
				]
			]
			+ SVerticalBox::Slot().FillHeight(1.0f)
			[
				SNew(SScrollBox)
				+ SScrollBox::Slot().Padding(0, 1)
				[
					MakeRow(TEXT("控制源通道"), MakeField(&ChannelInputText),
						MakeButton(TEXT("创建控制源"), [this]() { HandleCreateSource(); }))
				]
				+ SScrollBox::Slot().Padding(0, 1)
				[
					MakeRow(TEXT("宿主锚点"), MakeField(&AnchorInputText),
						MakeButton(TEXT("创建锚点"), [this]() { HandleCreateAnchor(); }))
				]
				+ SScrollBox::Slot().Padding(0, 1)
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(0, 2)
					[
						MakeField(&SourceNodeInputText)
					]
					+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(4, 2)
					[
						MakeField(&SourcePortInputText)
					]
					+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(4, 2)
					[
						MakeField(&TargetNodeInputText)
					]
					+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(4, 2)
					[
						MakeField(&TargetPortInputText)
					]
					+ SHorizontalBox::Slot().AutoWidth().Padding(4, 2)
					[
						MakeButton(TEXT("创建边"), [this]() { HandleCreateEdge(); })
					]
					+ SHorizontalBox::Slot().AutoWidth().Padding(4, 2)
					[
						MakeButton(TEXT("连接建议"), [this]() { HandleSuggestConnections(); })
					]
				]
				+ SScrollBox::Slot().Padding(0, 1)
				[
					MakeRow(TEXT("要删除的节点 ID"), MakeField(&NodeIdInputText),
						MakeButton(TEXT("删除节点"), [this]() { HandleDeleteNode(); }))
				]
				+ SScrollBox::Slot().Padding(0, 1)
				[
					MakeRow(TEXT("要删除的边 ID"), MakeField(&EdgeIdInputText),
						MakeButton(TEXT("删除边"), [this]() { HandleDeleteEdge(); }))
				]
				+ SScrollBox::Slot().Padding(0, 1)
				[
					MakeRow(TEXT("复制节点 ID 列表（逗号）"), MakeField(&NodeIdsInputText),
						MakeButton(TEXT("复制节点"), [this]() { HandleCopy(); }))
				]
				+ SScrollBox::Slot().Padding(0, 1)
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(0, 2)[MakeField(&EdgeIdInputText)]
					+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(4, 2)[MakeField(&NewSourceNodeInputText)]
					+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(4, 2)[MakeField(&NewSourcePortInputText)]
					+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(4, 2)[MakeField(&NewTargetNodeInputText)]
					+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(4, 2)[MakeField(&NewTargetPortInputText)]
					+ SHorizontalBox::Slot().AutoWidth().Padding(4, 2)
					[
						MakeButton(TEXT("重连边"), [this]() { HandleReconnectEdge(); })
					]
				]
				+ SScrollBox::Slot().Padding(0, 1)
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(0, 2)[MakeField(&OldRoleInputText)]
					+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(4, 2)[MakeField(&NewRoleInputText)]
					+ SHorizontalBox::Slot().AutoWidth().Padding(4, 2)
					[
						MakeButton(TEXT("角色重命名"), [this]() { HandleRenameRole(); })
					]
				]
				+ SScrollBox::Slot().Padding(0, 1)
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(0, 2)[MakeField(&SavePathInputText)]
					+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(4, 2)[MakeField(&SaveNameInputText)]
					+ SHorizontalBox::Slot().AutoWidth().Padding(4, 2)
					[
						MakeButton(TEXT("显式另存为定义资产"), [this]() { HandleSaveAssetAs(); })
					]
				]
				+ SScrollBox::Slot().Padding(0, 4)
				[
					SNew(STextBlock).Text(FText::FromString(TEXT("连接建议（文本：方向/类型域/单位/必需/冲突原因）")))
				]
				+ SScrollBox::Slot().Padding(0, 1)
				[
					SNew(SBox).HeightOverride(150.0f)
					[
						SAssignNew(SuggestionListView, SListView<TSharedPtr<FString>>)
						.ListItemsSource(&SuggestionItems)
						.OnGenerateRow(this, &SCirrovaAuthoringPanel::OnGenerateRow)
						.OnSelectionChanged(this, &SCirrovaAuthoringPanel::OnSuggestionSelectionChanged)
					]
				]
				+ SScrollBox::Slot().Padding(0, 2)
				[
					SNew(SButton)
					.Text(FText::FromString(TEXT("应用所选建议（创建对应边）")))
					.OnClicked_Lambda([this]() { HandleApplySuggestion(); return FReply::Handled(); })
				]
				+ SScrollBox::Slot().Padding(0, 4)
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
					[
						SNew(STextBlock).Text_Lambda([this]() { return DiagnosticSummaryText; })
					]
					+ SHorizontalBox::Slot().FillWidth(1.0f).VAlign(VAlign_Center).Padding(8, 0, 0, 0)
					[
						SNew(STextBlock).Text_Lambda([this]() { return JumpStatusText; }).AutoWrapText(true)
					]
				]
				+ SScrollBox::Slot().Padding(0, 1)
				[
					SNew(SBox).HeightOverride(160.0f)
					[
						SAssignNew(DiagnosticListView, SListView<TSharedPtr<FString>>)
						.ListItemsSource(&DiagnosticItems)
						.OnGenerateRow(this, &SCirrovaAuthoringPanel::OnGenerateRow)
						.OnSelectionChanged(this, &SCirrovaAuthoringPanel::OnDiagnosticSelectionChanged)
					]
				]
			]
		];
}

TSharedRef<SWidget> SCirrovaAuthoringPanel::BuildInspectionPane()
{
	return SNew(SBorder)
		.Padding(4.0f)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(STextBlock)
				.Text(FText::FromString(TEXT("检查文本（采用修订 / 执行模式 / 提供者 -> 角色 -> 消费者 / 字段可用性）")))
				.AutoWrapText(true)
			]
			+ SVerticalBox::Slot().FillHeight(1.0f)
			[
				SNew(SScrollBox)
				+ SScrollBox::Slot()
				[
					SNew(STextBlock)
					.Text_Lambda([this]() { return InspectionText; })
					.AutoWrapText(true)
				]
			]
		];
}

TSharedRef<SWidget> SCirrovaAuthoringPanel::BuildLegacyImportPane()
{
	const auto MakeField = [](FText* Field) -> TSharedRef<SWidget>
	{
		return SNew(SEditableTextBox)
			.Text_Lambda([Field]() { return *Field; })
			.OnTextChanged_Lambda([Field](const FText& NewText) { *Field = NewText; });
	};
	return SNew(SBorder)
		.Padding(4.0f)
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(STextBlock)
				.Text(FText::FromString(TEXT("旧车只读导入预览（不修改 Actor/资产、不写盘；仅显式另存才写出候选与报告）")))
				.AutoWrapText(true)
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 2)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 4, 0)
				[
					SNew(STextBlock).Text(FText::FromString(TEXT("旧组件路径(可选)")))
				]
				+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(0, 0, 4, 0)
				[
					MakeField(&LegacyPathText)
				]
				+ SHorizontalBox::Slot().AutoWidth()
				[
					SNew(SButton)
					.Text(FText::FromString(TEXT("从选中 Actor/组件预览")))
					.OnClicked_Lambda([this]() { HandlePreviewLegacyImport(); return FReply::Handled(); })
				]
			]
			+ SVerticalBox::Slot().AutoHeight().Padding(0, 2)
			[
				SNew(SHorizontalBox)
				+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 4, 0)
				[
					SNew(STextBlock).Text(FText::FromString(TEXT("显式另存目录")))
				]
				+ SHorizontalBox::Slot().FillWidth(1.0f).Padding(0, 0, 4, 0)
				[
					MakeField(&ImportDirectoryInputText)
				]
				+ SHorizontalBox::Slot().AutoWidth()
				[
					SNew(SButton)
					.Text(FText::FromString(TEXT("显式另存候选与差异报告")))
					.OnClicked_Lambda([this]() { HandleSaveLegacyExplicit(); return FReply::Handled(); })
				]
			]
			+ SVerticalBox::Slot().FillHeight(1.0f)
			[
				SNew(SScrollBox)
				+ SScrollBox::Slot()
				[
					SNew(STextBlock)
					.Text_Lambda([this]() { return LegacyReportText; })
					.AutoWrapText(true)
				]
			]
		];
}

TSharedRef<ITableRow> SCirrovaAuthoringPanel::OnGenerateRow(
	TSharedPtr<FString> Item,
	const TSharedRef<STableViewBase>& OwnerTable
) const
{
	return SNew(STableRow<TSharedPtr<FString>>, OwnerTable)
		[
			SNew(STextBlock)
			.Text(FText::FromString(Item.IsValid() ? *Item : FString()))
			.AutoWrapText(true)
		];
}

void SCirrovaAuthoringPanel::OnModuleSelectionChanged(TSharedPtr<FString> Item, ESelectInfo::Type SelectInfo)
{
	(void)SelectInfo;
	SelectedModuleIndex = Item.IsValid() ? ModuleItems.IndexOfByKey(Item) : INDEX_NONE;
	ModuleDetailText = FText::FromString(GetSelectedModuleDetail());
}

void SCirrovaAuthoringPanel::OnSuggestionSelectionChanged(TSharedPtr<FString> Item, ESelectInfo::Type SelectInfo)
{
	(void)SelectInfo;
	SelectedSuggestionIndex = Item.IsValid() ? SuggestionItems.IndexOfByKey(Item) : INDEX_NONE;
}

void SCirrovaAuthoringPanel::OnDiagnosticSelectionChanged(TSharedPtr<FString> Item, ESelectInfo::Type SelectInfo)
{
	(void)SelectInfo;
	SelectedDiagnosticIndex = Item.IsValid() ? DiagnosticItems.IndexOfByKey(Item) : INDEX_NONE;
	HandleJumpSelectedDiagnostic();
}

FString SCirrovaAuthoringPanel::GetSelectedModuleDetail() const
{
	if (ModuleTypes.IsValidIndex(SelectedModuleIndex))
	{
		return ModuleTypes[SelectedModuleIndex].Describe();
	}
	return TEXT("选择模块类型查看端口方向/类型域/单位/必需/禁止、执行模式、参数与输出字段可用性文本。");
}

FString SCirrovaAuthoringPanel::BuildGraphSummary() const
{
	if (!Controller.IsValid()) { return FString(); }
	const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot = Controller->GetSession().GetSnapshot();
	FString Text;
	Text += FString::Printf(TEXT("定义路径：%s\n"), *Controller->GetAssetPath());
	Text += FString::Printf(TEXT("角色声明 %d | 提供者映射 %d | 轮配置 %d | 轴 %d\n"),
		Snapshot.RoleDeclarations.Num(), Snapshot.RoleProviderBindings.Num(),
		Snapshot.WheelConfigs.Num(), Snapshot.Axles.Num());
	for (const FCirrovaRoleDeclaration& Role : Snapshot.RoleDeclarations)
	{
		Text += FString::Printf(TEXT("Role %s (type=%d)\n"), *Role.RoleName.ToString(), static_cast<int32>(Role.Type));
	}
	for (const FCirrovaRoleProviderBinding& Binding : Snapshot.RoleProviderBindings)
	{
		Text += FString::Printf(TEXT("Provider %s -> kind=%d stable=%lld\n"),
			*Binding.RoleName.ToString(), static_cast<int32>(Binding.ProviderKind), Binding.StableId);
	}
	for (const FCirrovaGraphSource& Source : Snapshot.ModuleGraph.Sources)
	{
		Text += FString::Printf(TEXT("Source %lld | channel=%s\n"), Source.StableId, *Source.Channel.ToString());
	}
	for (const FCirrovaGraphAnchor& Anchor : Snapshot.ModuleGraph.Anchors)
	{
		Text += FString::Printf(TEXT("Anchor %lld | name=%s\n"), Anchor.StableId, *Anchor.Anchor.ToString());
	}
	for (const FCirrovaGraphModule& Module : Snapshot.ModuleGraph.Modules)
	{
		Text += FString::Printf(TEXT("Module %lld | type=%s | params=%d\n"),
			Module.StableId, *Module.TypeId.ToString(), Module.Parameters.Num());
	}
	for (const FCirrovaGraphEdge& Edge : Snapshot.ModuleGraph.Edges)
	{
		Text += FString::Printf(TEXT("Edge %lld | %lld.%s -> %lld.%s\n"),
			Edge.StableId, Edge.Source.NodeId, *Edge.Source.Port.ToString(),
			Edge.Target.NodeId, *Edge.Target.Port.ToString());
	}
	if (Snapshot.ModuleGraph.Sources.IsEmpty() && Snapshot.ModuleGraph.Anchors.IsEmpty()
		&& Snapshot.ModuleGraph.Modules.IsEmpty() && Snapshot.ModuleGraph.Edges.IsEmpty())
	{
		Text += TEXT("（模块图为空）\n");
	}
	return Text;
}

bool SCirrovaAuthoringPanel::ParseInt(const FText& Text, int64& OutValue) const
{
	const FString Trimmed = Text.ToString().TrimStartAndEnd();
	if (Trimmed.IsEmpty()) { return false; }
	const TCHAR* Start = *Trimmed;
	TCHAR* EndPtr = nullptr;
	const int64 Value = FCString::Strtoi64(Start, &EndPtr, 10);
	if (EndPtr != Start + Trimmed.Len()) { return false; }
	OutValue = Value;
	return true;
}

void SCirrovaAuthoringPanel::SetStatus(const FString& Message)
{
	StatusText = FText::FromString(Message);
}

void SCirrovaAuthoringPanel::AppendStatus(const FString& Message)
{
	StatusText = FText::FromString(StatusText.ToString() + TEXT(" | ") + Message);
}

void SCirrovaAuthoringPanel::RefreshAll()
{
	if (!Controller.IsValid()) { return; }
	ModuleDetailText = FText::FromString(GetSelectedModuleDetail());
	GraphText = FText::FromString(BuildGraphSummary());
	const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot = Controller->GetSession().GetSnapshot();
	InspectionText = FText::FromString(CirrovaAuthoring::BuildInspectionText(
		Snapshot, Controller->GetSession().GetHostAnchors(), 0));
	RefreshDiagnostics();
	if (ModuleListView.IsValid()) { ModuleListView->RequestListRefresh(); }
	if (SuggestionListView.IsValid()) { SuggestionListView->RequestListRefresh(); }
	if (DiagnosticListView.IsValid()) { DiagnosticListView->RequestListRefresh(); }
}

void SCirrovaAuthoringPanel::RefreshSuggestions()
{
	SuggestionItems.Reset();
	for (const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion : SuggestionData)
	{
		SuggestionItems.Add(MakeShared<FString>(FString::Printf(TEXT("[%s] %s"),
			Suggestion.bValid ? TEXT("有效") : TEXT("冲突"), *Suggestion.SummaryText)));
	}
	SelectedSuggestionIndex = INDEX_NONE;
	if (SuggestionListView.IsValid()) { SuggestionListView->RequestListRefresh(); }
}

void SCirrovaAuthoringPanel::RefreshDiagnostics()
{
	if (!Controller.IsValid()) { return; }
	TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic> Merged;
	const auto AddUnique = [&Merged](const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic)
	{
		const FString Text = Diagnostic.ToText();
		for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Existing : Merged)
		{
			if (Existing.ToText() == Text) { return; }
		}
		if (Merged.Num() < 64) { Merged.Add(Diagnostic); }
	};
	const CirrovaAuthoring::FCirrovaModuleGraphValidationResult Validation = Controller->Validate();
	for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Validation.Diagnostics)
	{
		AddUnique(Diagnostic);
	}
	for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Controller->GetSession().GetLastDiagnostics())
	{
		AddUnique(Diagnostic);
	}
	DiagnosticData = Merged;
	DiagnosticItems.Reset();
	int32 Errors = 0;
	for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : DiagnosticData)
	{
		if (Diagnostic.IsError()) { ++Errors; }
		DiagnosticItems.Add(MakeShared<FString>(Diagnostic.ToText()));
	}
	DiagnosticSummaryText = FText::FromString(FString::Printf(
		TEXT("校验：%s | 诊断 %d（错误 %d）| 解析模式 %d"),
		Validation.bValid ? TEXT("通过") : TEXT("失败"), DiagnosticData.Num(), Errors, Validation.ResolvedModes.Num()));
}

void SCirrovaAuthoringPanel::HandleUndo()
{
	if (!Controller.IsValid()) { return; }
	const bool bOk = Controller->Undo();
	SetStatus(bOk ? TEXT("已撤销图编辑。") : TEXT("没有可撤销操作。"));
	RefreshAll();
}

void SCirrovaAuthoringPanel::HandleRedo()
{
	if (!Controller.IsValid()) { return; }
	const bool bOk = Controller->Redo();
	SetStatus(bOk ? TEXT("已重做图编辑。") : TEXT("没有可重做操作。"));
	RefreshAll();
}

void SCirrovaAuthoringPanel::HandleCopy()
{
	if (!Controller.IsValid()) { return; }
	TArray<int64> Ids;
	TArray<FString> Parts;
	NodeIdsInputText.ToString().ParseIntoArray(Parts, TEXT(","), true);
	for (const FString& Part : Parts)
	{
		const FString Trimmed = Part.TrimStartAndEnd();
		if (Trimmed.IsEmpty()) { continue; }
		const TCHAR* Start = *Trimmed;
		TCHAR* EndPtr = nullptr;
		const int64 Value = FCString::Strtoi64(Start, &EndPtr, 10);
		if (EndPtr == Start + Trimmed.Len()) { Ids.Add(Value); }
	}
	const bool bOk = Controller->CopyNodes(Ids);
	SetStatus(bOk ? FString::Printf(TEXT("已复制 %d 个节点。"), Ids.Num()) : TEXT("复制失败：节点 ID 列表为空或无效。"));
}

void SCirrovaAuthoringPanel::HandlePaste()
{
	if (!Controller.IsValid()) { return; }
	const TArray<int64> Created = Controller->PasteClipboard();
	if (Created.IsEmpty())
	{
		SetStatus(TEXT("粘贴失败或剪贴板为空：")
			+ CirrovaAuthoring::Diagnostics::JoinText(Controller->GetSession().GetLastDiagnostics(), TEXT("；")));
	}
	else
	{
		FString Ids;
		for (const int64 Id : Created) { Ids += FString::Printf(TEXT("%s%lld"), Ids.IsEmpty() ? TEXT("") : TEXT(","), Id); }
		SetStatus(FString::Printf(TEXT("已粘贴并创建节点：%s"), *Ids));
	}
	RefreshAll();
}

void SCirrovaAuthoringPanel::HandleDelete()
{
	if (!NodeIdInputText.ToString().TrimStartAndEnd().IsEmpty()) { HandleDeleteNode(); }
	else { HandleDeleteEdge(); }
}

void SCirrovaAuthoringPanel::HandleValidate()
{
	if (!Controller.IsValid()) { return; }
	const CirrovaAuthoring::FCirrovaModuleGraphValidationResult Validation = Controller->Validate();
	SetStatus(Validation.bValid
		? FString::Printf(TEXT("共享校验通过：解析模式 %d，预览修订 %llu。"), Validation.ResolvedModes.Num(), Validation.PreviewRevision)
		: FString(TEXT("共享校验失败：") + CirrovaAuthoring::Diagnostics::JoinText(Validation.Diagnostics, TEXT("；"))));
	RefreshAll();
}

void SCirrovaAuthoringPanel::HandleCreateSource()
{
	if (!Controller.IsValid()) { return; }
	const FName Channel(*ChannelInputText.ToString().TrimStartAndEnd());
	const bool bOk = Controller->CreateSource(Channel);
	SetStatus(bOk ? FString::Printf(TEXT("已创建控制源 %s。"), *Channel.ToString())
		: TEXT("创建控制源失败：") + CirrovaAuthoring::Diagnostics::JoinText(Controller->GetSession().GetLastDiagnostics(), TEXT("；")));
	RefreshAll();
}

void SCirrovaAuthoringPanel::HandleCreateAnchor()
{
	if (!Controller.IsValid()) { return; }
	const FName Anchor(*AnchorInputText.ToString().TrimStartAndEnd());
	const bool bOk = Controller->CreateAnchor(Anchor);
	SetStatus(bOk ? FString::Printf(TEXT("已创建锚点 %s。"), *Anchor.ToString())
		: TEXT("创建锚点失败：") + CirrovaAuthoring::Diagnostics::JoinText(Controller->GetSession().GetLastDiagnostics(), TEXT("；")));
	RefreshAll();
}

void SCirrovaAuthoringPanel::HandleCreateModule()
{
	if (!Controller.IsValid()) { return; }
	if (!ModuleTypes.IsValidIndex(SelectedModuleIndex))
	{
		SetStatus(TEXT("请先在模块库中选择一个模块类型。"));
		return;
	}
	const FName TypeId = ModuleTypes[SelectedModuleIndex].TypeId;
	const bool bOk = Controller->CreateModule(TypeId);
	SetStatus(bOk ? FString::Printf(TEXT("已创建模块 %s。"), *TypeId.ToString())
		: TEXT("创建模块失败：") + CirrovaAuthoring::Diagnostics::JoinText(Controller->GetSession().GetLastDiagnostics(), TEXT("；")));
	RefreshAll();
}

void SCirrovaAuthoringPanel::HandleCreateEdge()
{
	if (!Controller.IsValid()) { return; }
	int64 SourceNode = 0;
	int64 TargetNode = 0;
	if (!ParseInt(SourceNodeInputText, SourceNode) || !ParseInt(TargetNodeInputText, TargetNode))
	{
		SetStatus(TEXT("创建边失败：源节点/目标节点 ID 非法。"));
		return;
	}
	const FName SourcePort(*SourcePortInputText.ToString().TrimStartAndEnd());
	const FName TargetPort(*TargetPortInputText.ToString().TrimStartAndEnd());
	const bool bOk = Controller->CreateEdge(SourceNode, SourcePort, TargetNode, TargetPort);
	SetStatus(bOk
		? FString::Printf(TEXT("已创建边 %lld.%s -> %lld.%s。"), SourceNode, *SourcePort.ToString(), TargetNode, *TargetPort.ToString())
		: TEXT("创建边被共享校验拒绝：")
			+ CirrovaAuthoring::Diagnostics::JoinText(Controller->GetSession().GetLastDiagnostics(), TEXT("；")));
	RefreshAll();
}

void SCirrovaAuthoringPanel::HandleDeleteNode()
{
	if (!Controller.IsValid()) { return; }
	int64 NodeId = 0;
	if (!ParseInt(NodeIdInputText, NodeId))
	{
		SetStatus(TEXT("删除节点失败：节点 ID 非法。"));
		return;
	}
	const bool bOk = Controller->DeleteNode(NodeId);
	SetStatus(bOk ? FString::Printf(TEXT("已删除节点 %lld（级联边已清理）。"), NodeId)
		: FString::Printf(TEXT("删除节点 %lld 失败：节点不存在。"), NodeId));
	RefreshAll();
}

void SCirrovaAuthoringPanel::HandleDeleteEdge()
{
	if (!Controller.IsValid()) { return; }
	int64 EdgeId = 0;
	if (!ParseInt(EdgeIdInputText, EdgeId))
	{
		SetStatus(TEXT("删除边失败：边 ID 非法。"));
		return;
	}
	const bool bOk = Controller->DeleteEdge(EdgeId);
	SetStatus(bOk ? FString::Printf(TEXT("已删除边 %lld。"), EdgeId) : FString::Printf(TEXT("删除边 %lld 失败：边不存在。"), EdgeId));
	RefreshAll();
}

void SCirrovaAuthoringPanel::HandleReconnectEdge()
{
	if (!Controller.IsValid()) { return; }
	int64 EdgeId = 0;
	int64 SourceNode = 0;
	int64 TargetNode = 0;
	if (!ParseInt(EdgeIdInputText, EdgeId) || !ParseInt(NewSourceNodeInputText, SourceNode)
		|| !ParseInt(NewTargetNodeInputText, TargetNode))
	{
		SetStatus(TEXT("重连边失败：边/源/目标节点 ID 非法。"));
		return;
	}
	const FName SourcePort(*NewSourcePortInputText.ToString().TrimStartAndEnd());
	const FName TargetPort(*NewTargetPortInputText.ToString().TrimStartAndEnd());
	const bool bOk = Controller->ReconnectEdge(EdgeId, SourceNode, SourcePort, TargetNode, TargetPort);
	SetStatus(bOk
		? FString::Printf(TEXT("已重连边 %lld -> %lld.%s / %lld.%s。"), EdgeId, SourceNode, *SourcePort.ToString(), TargetNode, *TargetPort.ToString())
		: TEXT("重连边被共享校验拒绝：")
			+ CirrovaAuthoring::Diagnostics::JoinText(Controller->GetSession().GetLastDiagnostics(), TEXT("；")));
	RefreshAll();
}

void SCirrovaAuthoringPanel::HandleRenameRole()
{
	if (!Controller.IsValid()) { return; }
	const FName OldRole(*OldRoleInputText.ToString().TrimStartAndEnd());
	const FName NewRole(*NewRoleInputText.ToString().TrimStartAndEnd());
	const bool bOk = Controller->RenameRole(OldRole, NewRole);
	SetStatus(bOk ? FString::Printf(TEXT("已将角色 %s 重命名为 %s（声明与提供者映射同步更新）。"),
			*OldRole.ToString(), *NewRole.ToString())
		: TEXT("角色重命名失败：") + CirrovaAuthoring::Diagnostics::JoinText(Controller->GetSession().GetLastDiagnostics(), TEXT("；")));
	RefreshAll();
}

void SCirrovaAuthoringPanel::HandleSuggestConnections()
{
	if (!Controller.IsValid()) { return; }
	int64 SourceNode = 0;
	if (!ParseInt(SourceNodeInputText, SourceNode))
	{
		SetStatus(TEXT("连接建议失败：源节点 ID 非法。"));
		return;
	}
	const FName SourcePort(*SourcePortInputText.ToString().TrimStartAndEnd());
	SuggestionData = Controller->SuggestConnections(SourceNode, SourcePort);
	RefreshSuggestions();
	SetStatus(FString::Printf(TEXT("已生成 %d 条连接建议（含有效/冲突文本原因）。"), SuggestionData.Num()));
}

void SCirrovaAuthoringPanel::HandleApplySuggestion()
{
	if (!Controller.IsValid()) { return; }
	if (!SuggestionData.IsValidIndex(SelectedSuggestionIndex))
	{
		SetStatus(TEXT("请先在连接建议列表中选择一条建议。"));
		return;
	}
	const CirrovaAuthoring::FCirrovaConnectionSuggestion Suggestion = SuggestionData[SelectedSuggestionIndex];
	if (!Suggestion.bValid)
	{
		SetStatus(TEXT("所选建议为冲突：") + CirrovaAuthoring::Diagnostics::JoinText(Suggestion.Diagnostics, TEXT("；")));
		return;
	}
	const bool bOk = Controller->CreateEdge(
		Suggestion.SourceNodeId, Suggestion.SourcePort, Suggestion.TargetNodeId, Suggestion.TargetPort);
	SetStatus(bOk
		? FString::Printf(TEXT("已应用建议边 %lld.%s -> %lld.%s。"),
			Suggestion.SourceNodeId, *Suggestion.SourcePort.ToString(), Suggestion.TargetNodeId, *Suggestion.TargetPort.ToString())
		: TEXT("应用建议失败：") + CirrovaAuthoring::Diagnostics::JoinText(Controller->GetSession().GetLastDiagnostics(), TEXT("；")));
	RefreshAll();
}

void SCirrovaAuthoringPanel::HandleJumpSelectedDiagnostic()
{
	if (!Controller.IsValid() || !DiagnosticData.IsValidIndex(SelectedDiagnosticIndex)) { return; }
	const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic = DiagnosticData[SelectedDiagnosticIndex];
	const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget Target = Controller->JumpToDiagnostic(Diagnostic);
	JumpStatusText = FText::FromString(Target.bResolved
		? FString::Printf(TEXT("跳转目标：%s（焦点类型：%s）"), *Target.Label, *Target.FocusKind.ToString())
		: TEXT("该诊断没有可定位的图/角色/通道目标。"));
}

UCirrovaVehicleComponent* SCirrovaAuthoringPanel::ResolveLegacyComponent() const
{
	if (GEditor)
	{
		TArray<AActor*> Actors;
		GEditor->GetSelectedActors()->GetSelectedObjects(Actors);
		for (AActor* Actor : Actors)
		{
			if (IsValid(Actor))
			{
				if (UCirrovaVehicleComponent* Component = Actor->FindComponentByClass<UCirrovaVehicleComponent>())
				{
					return Component;
				}
			}
		}
		TArray<UObject*> Objects;
		GEditor->GetSelectedObjects()->GetSelectedObjects(Objects);
		for (UObject* Object : Objects)
		{
			if (UCirrovaVehicleComponent* Component = Cast<UCirrovaVehicleComponent>(Object))
			{
				return Component;
			}
			if (AActor* Actor = Cast<AActor>(Object))
			{
				if (UCirrovaVehicleComponent* Component = Actor->FindComponentByClass<UCirrovaVehicleComponent>())
				{
					return Component;
				}
			}
		}
	}
	const FString Path = LegacyPathText.ToString().TrimStartAndEnd();
	if (!Path.IsEmpty())
	{
		if (UCirrovaVehicleComponent* Component = FindObject<UCirrovaVehicleComponent>(nullptr, *Path))
		{
			return Component;
		}
	}
	return nullptr;
}

void SCirrovaAuthoringPanel::HandlePreviewLegacyImport()
{
	if (!Controller.IsValid()) { return; }
	UCirrovaVehicleComponent* LegacyComponent = ResolveLegacyComponent();
	if (!LegacyComponent)
	{
		SetStatus(TEXT("未找到旧车组件：请选择一个 Actor/载具组件，或填写有效的组件对象路径。"));
		return;
	}
	LegacyPreview = MakeShared<CirrovaAuthoring::FCirrovaLegacyImportPreview>(
		Controller->PreviewLegacyImport(LegacyComponent));
	LegacyReportText = FText::FromString(LegacyPreview->BuildReportText());
	SetStatus(FString::Printf(TEXT("只读导入预览完成：候选%s，诊断 %d，未匹配 %d；未写盘、未修改 Actor/资产。"),
		LegacyPreview->bCandidateValid ? TEXT("有效") : TEXT("存在错误"),
		LegacyPreview->Diagnostics.Num(), LegacyPreview->UnmatchedKeys.Num()));
}

void SCirrovaAuthoringPanel::HandleSaveLegacyExplicit()
{
	if (!Controller.IsValid() || !LegacyPreview.IsValid())
	{
		SetStatus(TEXT("请先执行只读导入预览，再显式另存候选与差异报告。"));
		return;
	}
	const FString Directory = ImportDirectoryInputText.ToString().TrimStartAndEnd();
	FString CandidatePath;
	FString ReportPath;
	FString Error;
	const bool bOk = Controller->SavePreviewExplicit(*LegacyPreview, Directory, CandidatePath, ReportPath, Error);
	SetStatus(bOk
		? FString::Printf(TEXT("已显式另存候选与差异报告：%s ; %s"), *CandidatePath, *ReportPath)
		: TEXT("显式另存失败：") + Error);
}

void SCirrovaAuthoringPanel::WriteCanonicalSnapshotSidecar(const FString& AssetLabel)
{
	if (!Controller.IsValid()) { return; }
	FString SnapshotText;
	FString Error;
	if (!CirrovaAuthoring::SerializeSnapshotCanonical(Controller->GetSession().GetSnapshot(), SnapshotText, Error))
	{
		AppendStatus(TEXT("规范快照导出跳过：") + Error);
		return;
	}
	const FString Directory = FPaths::Combine(
		FPaths::ProjectSavedDir(), TEXT("CirrovaTests"), TEXT("EditorDefinitionSnapshots"));
	IFileManager::Get().MakeDirectory(*Directory, true);
	FString SafeLabel = FPaths::GetCleanFilename(AssetLabel);
	if (SafeLabel.IsEmpty() || SafeLabel == TEXT(".") || SafeLabel == TEXT(".."))
	{
		SafeLabel = TEXT("Definition");
	}
	const FString FileName = FPaths::Combine(Directory, SafeLabel + TEXT(".txt"));
	if (FFileHelper::SaveStringToFile(SnapshotText, *FileName, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
	{
		AppendStatus(TEXT("规范快照文本：") + FileName);
	}
	else
	{
		AppendStatus(TEXT("规范快照文本写出失败：") + FileName);
	}
}

void SCirrovaAuthoringPanel::HandleSaveOpenedAsset()
{
	if (!Controller.IsValid()) { return; }
	UCirrovaVehicleDefinition* Definition = DefinitionAsset.Get();
	if (!Definition)
	{
		SetStatus(TEXT("未打开定义资产；请使用“显式另存为定义资产”指定路径与名称。"));
		return;
	}
	FString Error;
	const bool bOk = Controller->SaveOpenedDefinitionExplicit(Definition, Error);
	if (bOk)
	{
		WriteCanonicalSnapshotSidecar(Definition->GetName());
		SetStatus(FString::Printf(TEXT("已显式保存定义资产：%s"), *Definition->GetPathName()));
	}
	else
	{
		SetStatus(TEXT("显式保存定义资产失败：") + Error);
	}
}

void SCirrovaAuthoringPanel::HandleSaveAssetAs()
{
	if (!Controller.IsValid()) { return; }
	const FString PackagePath = SavePathInputText.ToString().TrimStartAndEnd();
	const FString AssetName = SaveNameInputText.ToString().TrimStartAndEnd();
	FString ObjectPath;
	FString Error;
	const bool bOk = Controller->SaveDefinitionAssetExplicit(
		Controller->GetSession().GetSnapshot(), PackagePath, AssetName, ObjectPath, Error);
	if (bOk)
	{
		WriteCanonicalSnapshotSidecar(AssetName);
		SetStatus(TEXT("已显式另存定义资产：") + ObjectPath);
	}
	else
	{
		SetStatus(TEXT("显式另存定义资产失败：") + Error);
	}
}

FReply SCirrovaAuthoringPanel::OnKeyDown(const FGeometry& MyGeometry, const FKeyEvent& InKeyEvent)
{
	(void)MyGeometry;
	const FKey Key = InKeyEvent.GetKey();
	const bool bCtrl = InKeyEvent.IsControlDown();
	const bool bShift = InKeyEvent.IsShiftDown();
	if (bCtrl && Key == EKeys::Z && !bShift)
	{
		CommandList->ExecuteAction(FCirrovaEditorCommands::Get().Undo.ToSharedRef());
		return FReply::Handled();
	}
	if (bCtrl && ((Key == EKeys::Y) || (Key == EKeys::Z && bShift)))
	{
		CommandList->ExecuteAction(FCirrovaEditorCommands::Get().Redo.ToSharedRef());
		return FReply::Handled();
	}
	if (bCtrl && Key == EKeys::C)
	{
		CommandList->ExecuteAction(FCirrovaEditorCommands::Get().Copy.ToSharedRef());
		return FReply::Handled();
	}
	if (bCtrl && Key == EKeys::V)
	{
		CommandList->ExecuteAction(FCirrovaEditorCommands::Get().Paste.ToSharedRef());
		return FReply::Handled();
	}
	if (Key == EKeys::Delete || Key == EKeys::BackSpace)
	{
		CommandList->ExecuteAction(FCirrovaEditorCommands::Get().Delete.ToSharedRef());
		return FReply::Handled();
	}
	if (Key == EKeys::F5)
	{
		CommandList->ExecuteAction(FCirrovaEditorCommands::Get().Validate.ToSharedRef());
		return FReply::Handled();
	}
	return FReply::Unhandled();
}

FReply SCirrovaAuthoringPanel::OnMouseButtonDown(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent)
{
	(void)MyGeometry;
	(void)MouseEvent;
	if (FSlateApplication::IsInitialized())
	{
		FSlateApplication::Get().SetKeyboardFocus(SharedThis(this), EFocusCause::Mouse);
	}
	return FReply::Handled();
}
