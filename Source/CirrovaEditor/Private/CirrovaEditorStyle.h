#pragma once

#include "CoreMinimal.h"
#include "CirrovaContainerTypes.h"

/** Cirrova 编辑器配色：从 UE 编辑器主题色表解析，保持与官方暗色主题一致。 */
class FCirrovaEditorStyle
{
public:
	static const FCirrovaEditorStyle& Get();

	FCirrovaEditorStyle();

	FLinearColor CanvasBackground;
	FLinearColor GridMinor;
	FLinearColor GridMajor;
	FLinearColor Selection;
	FLinearColor NodeBackground;
	FLinearColor NodeBorder;
	FLinearColor TextPrimary;
	FLinearColor TextSecondary;
	FLinearColor ErrorColor;
	FLinearColor WarningColor;
	FLinearColor SuccessColor;
	FLinearColor DisabledColor;
	FLinearColor SignalScalar;
	FLinearColor Rotational1D;
	FLinearColor ControlData;
	FLinearColor Hover;
	FLinearColor PanelBackground;
	FLinearColor HeaderBackground;

	/** 按端口物理域返回配色。 */
	FLinearColor GetDomainColor(CirrovaContainer::EDomain Domain) const;

	FLinearColor GetSelectionEdgeColor() const { return Selection; }
};
