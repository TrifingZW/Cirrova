#pragma once

#include "CoreMinimal.h"
#include "CirrovaEditorTypes.h"
#include "CirrovaSimulationTypes.h"
#include "EdGraph/EdGraphNode.h"
#include "Styling/SlateBrush.h"
#include "UObject/SoftObjectPtr.h"

#include "CirrovaModuleGraphNode.generated.h"

class SGraphNode;
class UTexture2D;

/** 图投影节点的端口元数据；由布局视觉在重建时写入。 */
struct FCirrovaGraphPinModel
{
	FName Name;
	CirrovaSimulation::EDomain Domain = CirrovaSimulation::EDomain::SignalScalar;
	bool bInput = true;
	bool bBidirectional = false;
	int32 MaxConnections = 1;
	int32 UsedConnections = 0;
	bool bConnected = false;
	FString Label;
	FString Tooltip;
};

/** 载具模块图的投影节点：模块实例与输入源共用，只承载编辑器显示数据。 */
UCLASS()
class UCirrovaModuleGraphNode : public UEdGraphNode
{
	GENERATED_BODY()

public:
	int64 StableId = 0;
	bool bIsSource = false;
	FName TypeId;
	FName Channel;
	bool bEnabled = true;
	bool bDimmed = false;
	FString Title;
	FString Subtitle;
	FString TooltipText;
	FLinearColor HeaderColor = FLinearColor::Gray;
	TSoftObjectPtr<UTexture2D> ModuleIcon;
	TSharedPtr<FSlateBrush> IconBrush;
	TArray<FCirrovaGraphPinModel> PinModels;

	virtual void AllocateDefaultPins() override;
	virtual TSharedPtr<SGraphNode> CreateVisualWidget() override;
	virtual FText GetNodeTitle(ENodeTitleType::Type TitleType) const override;
	virtual FLinearColor GetNodeTitleColor() const override;
	virtual FLinearColor GetNodeTitleTextColor() const override;
	virtual FLinearColor GetNodeBodyTintColor() const override;
	virtual FText GetTooltipText() const override;
	virtual void GetPinHoverText(const UEdGraphPin& Pin, FString& HoverTextOut) const override;
	virtual bool CanUserDeleteNode() const override { return true; }
	virtual bool CanDuplicateNode() const override { return true; }

	/** 投影节点对应的编辑器选择键。 */
	FCirrovaEditorSelection GetSelectionKey() const;

	const FCirrovaGraphPinModel* FindPinModel(FName PinName, bool bInput) const;
	UEdGraphPin* FindPortPin(FName PortName, bool bInput) const;

	static FName DomainPinCategory(CirrovaSimulation::EDomain Domain);
	static CirrovaSimulation::EDomain PinCategoryToDomain(FName Category);
	static FString DomainDisplayName(CirrovaSimulation::EDomain Domain);
};
