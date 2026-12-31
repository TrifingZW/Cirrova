#pragma once

#include "ConnectionDrawingPolicy.h"

class UCirrovaModuleGraphEdGraph;

/** 载具模块图连线绘制：按物理域着色、高亮选中边、标红错误边、淡化禁用端点。 */
class FCirrovaModuleGraphConnectionDrawingPolicy : public FConnectionDrawingPolicy
{
public:
	FCirrovaModuleGraphConnectionDrawingPolicy(
		int32 InBackLayerID,
		int32 InFrontLayerID,
		float InZoomFactor,
		const FSlateRect& InClippingRect,
		FSlateWindowElementList& InDrawElements,
		UCirrovaModuleGraphEdGraph* InGraph
	);

	virtual void DetermineWiringStyle(UEdGraphPin* OutputPin, UEdGraphPin* InputPin, FConnectionParams& Params) override;

private:
	TWeakObjectPtr<UCirrovaModuleGraphEdGraph> Graph;
};
