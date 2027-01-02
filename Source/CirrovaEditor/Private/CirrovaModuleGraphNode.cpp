#include "CirrovaModuleGraphNode.h"

#include "EdGraph/EdGraphPin.h"
#include "SGraphNode.h"
#include "Styling/SlateBrush.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/SBoxPanel.h"

namespace
{
	const FName SignalPinCategory(TEXT("Cirrova.SignalScalar"));
	const FName RotationalPinCategory(TEXT("Cirrova.Rotational1D"));
	const FName SpatialPinCategory(TEXT("Cirrova.Spatial6DoF"));

	/** 节点视图：优先显示模块纹理图标，无图标时保留执行类色条。 */
	class SCirrovaModuleGraphNodeWidget final : public SGraphNode
	{
	public:
		SLATE_BEGIN_ARGS(SCirrovaModuleGraphNodeWidget)
			: _GraphNodeObj(nullptr)
		{}
			SLATE_ARGUMENT(UEdGraphNode*, GraphNodeObj)
		SLATE_END_ARGS()

		void Construct(const FArguments& InArgs)
		{
			GraphNode = InArgs._GraphNodeObj;
			SetCursor(EMouseCursor::CardinalCross);
			UpdateGraphNode();
		}

	protected:
		virtual TSharedRef<SWidget> CreateTitleWidget(TSharedPtr<SNodeTitle> NodeTitle) override
		{
			TSharedRef<SWidget> TitleWidget = SGraphNode::CreateTitleWidget(NodeTitle);
			const UCirrovaModuleGraphNode* ModuleNode = Cast<UCirrovaModuleGraphNode>(GraphNode);
			if (!ModuleNode || !ModuleNode->IconBrush.IsValid())
			{
				return TitleWidget;
			}
			return SNew(SHorizontalBox)
				+ SHorizontalBox::Slot()
				.AutoWidth()
				.VAlign(VAlign_Center)
				.Padding(0.0f, 0.0f, 4.0f, 0.0f)
				[
					SNew(SBox)
					.WidthOverride(16.0f)
					.HeightOverride(16.0f)
					[
						SNew(SImage)
						.Image(ModuleNode->IconBrush.Get())
					]
				]
				+ SHorizontalBox::Slot()
				.FillWidth(1.0f)
				.VAlign(VAlign_Center)
				[
					TitleWidget
				];
		}
	};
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

TSharedPtr<SGraphNode> UCirrovaModuleGraphNode::CreateVisualWidget()
{
	return SNew(SCirrovaModuleGraphNodeWidget)
		.GraphNodeObj(this);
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
	FString Direction = bInput ? TEXT("输入") : TEXT("输出");
	if (Model && Model->bBidirectional)
	{
		Direction = bInput ? TEXT("双向·输入侧") : TEXT("双向·输出侧");
	}
	HoverTextOut = FString::Printf(
		TEXT("%s端口 %s\n所属节点：%s #%lld\n连接：%d/%d %s"),
		*Direction,
		*Pin.PinName.ToString(),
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

FName UCirrovaModuleGraphNode::DomainPinCategory(const CirrovaSimulation::EDomain Domain)
{
	switch (Domain)
	{
	case CirrovaSimulation::EDomain::Rotational1D:
		return RotationalPinCategory;
	case CirrovaSimulation::EDomain::Spatial6DoF:
		return SpatialPinCategory;
	case CirrovaSimulation::EDomain::SignalScalar:
	default:
		return SignalPinCategory;
	}
}

CirrovaSimulation::EDomain UCirrovaModuleGraphNode::PinCategoryToDomain(const FName Category)
{
	if (Category == RotationalPinCategory)
	{
		return CirrovaSimulation::EDomain::Rotational1D;
	}
	if (Category == SpatialPinCategory)
	{
		return CirrovaSimulation::EDomain::Spatial6DoF;
	}
	return CirrovaSimulation::EDomain::SignalScalar;
}

FString UCirrovaModuleGraphNode::DomainDisplayName(const CirrovaSimulation::EDomain Domain)
{
	switch (Domain)
	{
	case CirrovaSimulation::EDomain::Rotational1D:
		return TEXT("旋转 (Rotational1D)");
	case CirrovaSimulation::EDomain::Spatial6DoF:
		return TEXT("空间 (Spatial6DoF)");
	case CirrovaSimulation::EDomain::SignalScalar:
	default:
		return TEXT("信号 (SignalScalar)");
	}
}
