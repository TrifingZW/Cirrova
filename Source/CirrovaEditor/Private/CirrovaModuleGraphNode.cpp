#include "CirrovaModuleGraphNode.h"

#include "EdGraph/EdGraphPin.h"

namespace
{
	const FName SignalPinCategory(TEXT("Cirrova.SignalScalar"));
	const FName RotationalPinCategory(TEXT("Cirrova.Rotational1D"));
	const FName SpatialPinCategory(TEXT("Cirrova.Spatial6DoF"));
}

void UCirrovaModuleGraphNode::AllocateDefaultPins()
{
	for (const FCirrovaGraphPinModel& Model : PinModels)
	{
		FEdGraphPinType PinType;
		PinType.PinCategory = DomainPinCategory(Model.Domain);
		PinType.PinSubCategory = NAME_None;
		PinType.ContainerType = EPinContainerType::None;
		PinType.bIsReference = false;
		PinType.bIsConst = false;

		UEdGraphPin* Pin = CreatePin(Model.bInput ? EGPD_Input : EGPD_Output, PinType, Model.Name);
		if (!Pin)
		{
			continue;
		}
		Pin->PinFriendlyName = FText::FromString(Model.Label.IsEmpty() ? Model.Name.ToString() : Model.Label);
		Pin->PinToolTip = Model.Tooltip;
	}
}

FText UCirrovaModuleGraphNode::GetNodeTitle(const ENodeTitleType::Type TitleType) const
{
	const FString TitleText = Title.IsEmpty() ? TypeId.ToString() : Title;
	if (TitleType == ENodeTitleType::FullTitle && !Subtitle.IsEmpty())
	{
		return FText::FromString(TitleText + TEXT("\n") + Subtitle);
	}
	return FText::FromString(TitleText);
}

FLinearColor UCirrovaModuleGraphNode::GetNodeTitleColor() const
{
	if (bDimmed)
	{
		return FLinearColor::LerpUsingHSV(HeaderColor, FLinearColor(0.15f, 0.15f, 0.17f, 1.0f), 0.55f);
	}
	return HeaderColor;
}

FLinearColor UCirrovaModuleGraphNode::GetNodeTitleTextColor() const
{
	FLinearColor Color = FLinearColor::White;
	if (bDimmed)
	{
		Color.A = 0.45f;
	}
	return Color;
}

FLinearColor UCirrovaModuleGraphNode::GetNodeBodyTintColor() const
{
	return bDimmed ? FLinearColor(0.55f, 0.55f, 0.55f, 0.75f) : FLinearColor::White;
}

FText UCirrovaModuleGraphNode::GetTooltipText() const
{
	return FText::FromString(TooltipText);
}

void UCirrovaModuleGraphNode::GetPinHoverText(const UEdGraphPin& Pin, FString& HoverTextOut) const
{
	const bool bInput = Pin.Direction == EGPD_Input;
	const FCirrovaGraphPinModel* Model = FindPinModel(Pin.PinName, bInput);
	const FString Direction = bInput ? TEXT("输入") : TEXT("输出");
	HoverTextOut = FString::Printf(
		TEXT("%s端口 %s（%s）\n所属节点：%s #%lld\n连接：%d/%d %s"),
		*Direction,
		*Pin.PinName.ToString(),
		Model ? *Model->Label : TEXT(""),
		*Title,
		StableId,
		Model ? Model->UsedConnections : 0,
		FMath::Max(Model ? Model->MaxConnections : 1, 1),
		Model && Model->bConnected ? TEXT("已连接") : TEXT("未连接"));
	if (Model && !Model->Tooltip.IsEmpty())
	{
		HoverTextOut += TEXT("\n");
		HoverTextOut += Model->Tooltip;
	}
}

FCirrovaEditorSelection UCirrovaModuleGraphNode::GetSelectionKey() const
{
	FCirrovaEditorSelection Key;
	Key.Kind = bIsSource ? ECirrovaSelectionKind::SourceNode : ECirrovaSelectionKind::ModuleNode;
	Key.Id = StableId;
	return Key;
}

const FCirrovaGraphPinModel* UCirrovaModuleGraphNode::FindPinModel(const FName PinName, const bool bInput) const
{
	return PinModels.FindByPredicate([PinName, bInput](const FCirrovaGraphPinModel& Model)
	{
		return Model.Name == PinName && Model.bInput == bInput;
	});
}

UEdGraphPin* UCirrovaModuleGraphNode::FindPortPin(const FName PortName, const bool bInput) const
{
	return FindPin(PortName, bInput ? EGPD_Input : EGPD_Output);
}

FName UCirrovaModuleGraphNode::DomainPinCategory(const CirrovaContainer::EDomain Domain)
{
	switch (Domain)
	{
	case CirrovaContainer::EDomain::Rotational1D:
		return RotationalPinCategory;
	case CirrovaContainer::EDomain::Spatial6DoF:
		return SpatialPinCategory;
	case CirrovaContainer::EDomain::SignalScalar:
	default:
		return SignalPinCategory;
	}
}

CirrovaContainer::EDomain UCirrovaModuleGraphNode::PinCategoryToDomain(const FName Category)
{
	if (Category == RotationalPinCategory)
	{
		return CirrovaContainer::EDomain::Rotational1D;
	}
	if (Category == SpatialPinCategory)
	{
		return CirrovaContainer::EDomain::Spatial6DoF;
	}
	return CirrovaContainer::EDomain::SignalScalar;
}

FString UCirrovaModuleGraphNode::DomainDisplayName(const CirrovaContainer::EDomain Domain)
{
	switch (Domain)
	{
	case CirrovaContainer::EDomain::Rotational1D:
		return TEXT("旋转 (Rotational1D)");
	case CirrovaContainer::EDomain::Spatial6DoF:
		return TEXT("空间 (Spatial6DoF)");
	case CirrovaContainer::EDomain::SignalScalar:
	default:
		return TEXT("信号 (SignalScalar)");
	}
}
