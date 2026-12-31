#pragma once

#include "CoreMinimal.h"
#include "EdGraph/EdGraph.h"

#include "CirrovaModuleGraphEdGraph.generated.h"

class FCirrovaEditorController;
class UCirrovaModuleGraphNode;
class UEdGraphPin;

/**
 * 载具模块图的编辑器投影。
 *
 * Transient UObject；节点、引脚与连线全部由 FCirrovaModuleGraphDocument 重建，
 * 不参与资产序列化，也不持有编辑事务。
 */
UCLASS()
class UCirrovaModuleGraphEdGraph : public UEdGraph
{
	GENERATED_BODY()

public:
	UCirrovaModuleGraphEdGraph();

	void SetController(FCirrovaEditorController* InController) { Controller = InController; }
	FCirrovaEditorController* GetController() const { return Controller; }

	/** 从控制器快照、校验与布局重建整张投影图。 */
	void RebuildFromController();

	/** 重建期间为真；选择同步应忽略回调。 */
	bool IsSyncing() const { return bSyncing; }

	UCirrovaModuleGraphNode* FindNodeByStableId(int64 StableId) const;

	/** 按一对相连引脚查找领域边 ID；方向相反时自动归一化。 */
	bool FindEdgeIdByPins(const UEdGraphPin* A, const UEdGraphPin* B, int64& OutEdgeId) const;

	/** 查找连接在指定引脚上的全部领域边 ID。 */
	TArray<int64> FindEdgeIdsOnPin(const UEdGraphPin& Pin) const;

	/** 把临时消息交给图区显示。 */
	void NotifyMessage(const FString& Message) const;

	/** 图区注册的消息回调；使用弱引用避免悬挂。 */
	TFunction<void(const FString&)> OnMessage;

private:
	FCirrovaEditorController* Controller = nullptr;
	bool bSyncing = false;
};
