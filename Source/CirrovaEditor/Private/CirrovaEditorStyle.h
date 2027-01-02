#pragma once

#include "CoreMinimal.h"
#include "CirrovaSimulationTypes.h"

class UCirrovaModule;

/** Cirrova 编辑器单一色表：领域/执行类颜色、选择与状态色。 */
class FCirrovaEditorStyle
{
public:
	static const FCirrovaEditorStyle& Get();

	FCirrovaEditorStyle();

	FLinearColor Selection;
	FLinearColor TextPrimary;
	FLinearColor TextSecondary;
	FLinearColor ErrorColor;
	FLinearColor WarningColor;
	FLinearColor SuccessColor;
	FLinearColor DisabledColor;

	FLinearColor SignalBlue;
	FLinearColor RotationalOrange;
	FLinearColor SpatialPurple;
	FLinearColor EffectorOrangeRed;
	FLinearColor ConstraintOchre;
	FLinearColor SubstanceGreen;
	FLinearColor PresentationMagenta;

	FLinearColor GetDomainColor(CirrovaSimulation::EDomain Domain) const;
	FLinearColor GetExecutionClassColor(CirrovaSimulation::EExecutionClass Class) const;
	FLinearColor ResolveModuleTypeColor(FName TypeId, FName Category) const;
	FLinearColor ResolveModuleColor(const UCirrovaModule& Module) const;

	FLinearColor GetSelectionEdgeColor() const { return Selection; }
};
