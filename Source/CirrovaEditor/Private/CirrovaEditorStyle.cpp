#include "CirrovaEditorStyle.h"

#include "Styling/StyleColors.h"

namespace
{
	FLinearColor ResolveStyleColor(const EStyleColor Color)
	{
		return FSlateColor(Color).GetSpecifiedColor();
	}
}

FCirrovaEditorStyle::FCirrovaEditorStyle()
	: CanvasBackground(FLinearColor(0.011f, 0.012f, 0.016f, 1.0f))
	, GridMinor(FLinearColor(1.0f, 1.0f, 1.0f, 0.024f))
	, GridMajor(FLinearColor(1.0f, 1.0f, 1.0f, 0.055f))
	, Selection(ResolveStyleColor(EStyleColor::Highlight))
	, NodeBackground(FLinearColor(0.032f, 0.035f, 0.044f, 1.0f))
	, NodeBorder(FLinearColor(0.085f, 0.09f, 0.105f, 1.0f))
	, TextPrimary(FLinearColor(0.92f, 0.93f, 0.95f, 1.0f))
	, TextSecondary(FLinearColor(0.64f, 0.67f, 0.72f, 1.0f))
	, ErrorColor(ResolveStyleColor(EStyleColor::Error))
	, WarningColor(ResolveStyleColor(EStyleColor::Warning))
	, SuccessColor(ResolveStyleColor(EStyleColor::Success))
	, DisabledColor(FLinearColor(0.45f, 0.47f, 0.52f, 1.0f))
	, SignalScalar(ResolveStyleColor(EStyleColor::AccentBlue))
	, Rotational1D(ResolveStyleColor(EStyleColor::AccentOrange))
	, ControlData(ResolveStyleColor(EStyleColor::AccentGreen))
	, Hover(ResolveStyleColor(EStyleColor::Hover))
	, PanelBackground(ResolveStyleColor(EStyleColor::Panel))
	, HeaderBackground(ResolveStyleColor(EStyleColor::Header))
{
	TextSecondary.A = 0.78f;
	DisabledColor.A = 0.55f;
}

const FCirrovaEditorStyle& FCirrovaEditorStyle::Get()
{
	static const FCirrovaEditorStyle Instance;
	return Instance;
}

FLinearColor FCirrovaEditorStyle::GetDomainColor(const CirrovaContainer::EDomain Domain) const
{
	switch (Domain)
	{
	case CirrovaContainer::EDomain::Rotational1D:
		return Rotational1D;
	case CirrovaContainer::EDomain::SignalScalar:
		return SignalScalar;
	case CirrovaContainer::EDomain::Spatial6DoF:
		return ControlData;
	default:
		return TextSecondary;
	}
}
