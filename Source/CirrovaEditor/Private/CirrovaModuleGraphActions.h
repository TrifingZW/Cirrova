#pragma once

#include "CoreMinimal.h"
#include "EdGraph/EdGraphSchema.h"

#include "CirrovaModuleGraphActions.generated.h"

class UEdGraph;
class UEdGraphPin;

/** 节点创建菜单动作：从输入契约通道创建输入源节点；拖线来自输入引脚时自动连接。 */
USTRUCT()
struct FCirrovaCreateSourceAction : public FEdGraphSchemaAction
{
	GENERATED_USTRUCT_BODY()

	FName Channel;

	FCirrovaCreateSourceAction() = default;
	FCirrovaCreateSourceAction(const FName InChannel, FText InTooltip, FText InKeywords);

	static FName StaticGetTypeId() { static const FName Type(TEXT("FCirrovaCreateSourceAction")); return Type; }
	virtual FName GetTypeId() const override { return StaticGetTypeId(); }

	virtual UEdGraphNode* PerformAction(
		UEdGraph* ParentGraph,
		UEdGraphPin* FromPin,
		const FVector2f& Location,
		bool bSelectNewNode = true) override;
};

/** 节点创建菜单动作：按类型创建模块节点；按拖线方向自动尝试连接。 */
USTRUCT()
struct FCirrovaCreateModuleAction : public FEdGraphSchemaAction
{
	GENERATED_USTRUCT_BODY()

	FName TypeId;

	FCirrovaCreateModuleAction() = default;
	FCirrovaCreateModuleAction(
		const FName InTypeId,
		FText InCategory,
		FText InMenuDescription,
		FText InTooltip,
		FText InKeywords);

	static FName StaticGetTypeId() { static const FName Type(TEXT("FCirrovaCreateModuleAction")); return Type; }
	virtual FName GetTypeId() const override { return StaticGetTypeId(); }

	virtual UEdGraphNode* PerformAction(
		UEdGraph* ParentGraph,
		UEdGraphPin* FromPin,
		const FVector2f& Location,
		bool bSelectNewNode = true) override;
};
