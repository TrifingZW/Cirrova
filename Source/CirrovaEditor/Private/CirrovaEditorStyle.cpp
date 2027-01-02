#include "CirrovaEditorStyle.h"

#include "CirrovaModule.h"
#include "Styling/StyleColors.h"

namespace
{
	FLinearColor ResolveStyleColor(const EStyleColor Color)
	{
		return FSlateColor(Color).GetSpecifiedColor();
	}

	CirrovaSimulation::EExecutionClass ResolveExecutionClass(const FName TypeId, const FName Category)
	{
		if (TypeId == FName(TEXT("Chassis"))
			|| TypeId == FName(TEXT("Suspension"))
			|| TypeId == FName(TEXT("SteeringKnuckle")))
		{
			return CirrovaSimulation::EExecutionClass::SpatialJoint;
		}
		if (TypeId == FName(TEXT("Wheel"))
			|| TypeId == FName(TEXT("Engine"))
			|| TypeId == FName(TEXT("Motor"))
			|| TypeId == FName(TEXT("Driveshaft"))
			|| TypeId == FName(TEXT("PtoTap"))
			|| TypeId == FName(TEXT("Axle"))
			|| TypeId == FName(TEXT("Differential"))
			|| TypeId == FName(TEXT("Gearbox"))
			|| TypeId == FName(TEXT("Clutch")))
		{
			return CirrovaSimulation::EExecutionClass::Drivetrain1D;
		}
		if (TypeId == FName(TEXT("Brake")))
		{
			return CirrovaSimulation::EExecutionClass::Constraint;
		}
		if (TypeId == FName(TEXT("CockpitInput")) || TypeId == FName(TEXT("SignalSplitter")))
		{
			return CirrovaSimulation::EExecutionClass::Signal;
		}

		if (Category == FName(TEXT("Powertrain")) || Category == FName(TEXT("Drivetrain")))
		{
			return CirrovaSimulation::EExecutionClass::Drivetrain1D;
		}
		if (Category == FName(TEXT("Chassis"))
			|| Category == FName(TEXT("RunningGear")))
		{
			return CirrovaSimulation::EExecutionClass::SpatialJoint;
		}
		if (Category == FName(TEXT("Aerodynamics")) || Category == FName(TEXT("GameplayDevice")))
		{
			return CirrovaSimulation::EExecutionClass::Effector;
		}
		if (Category == FName(TEXT("Substance")))
		{
			return CirrovaSimulation::EExecutionClass::Substance;
		}
		if (Category == FName(TEXT("Presentation")))
		{
			return CirrovaSimulation::EExecutionClass::Presentation;
		}
		if (Category == FName(TEXT("Constraint")))
		{
			return CirrovaSimulation::EExecutionClass::Constraint;
		}
		return CirrovaSimulation::EExecutionClass::Signal;
	}
}

FCirrovaEditorStyle::FCirrovaEditorStyle()
	: Selection(ResolveStyleColor(EStyleColor::Highlight))
	, TextPrimary(ResolveStyleColor(EStyleColor::Foreground))
	, TextSecondary(ResolveStyleColor(EStyleColor::Foreground))
	, ErrorColor(ResolveStyleColor(EStyleColor::Error))
	, WarningColor(ResolveStyleColor(EStyleColor::Warning))
	, SuccessColor(ResolveStyleColor(EStyleColor::Success))
	, DisabledColor(FLinearColor(0.45f, 0.47f, 0.52f, 0.55f))
	, SignalBlue(ResolveStyleColor(EStyleColor::AccentBlue))
	, RotationalOrange(ResolveStyleColor(EStyleColor::AccentOrange))
	, SpatialPurple(0.55f, 0.45f, 0.85f, 1.0f)
	, EffectorOrangeRed(0.85f, 0.42f, 0.28f, 1.0f)
	, ConstraintOchre(0.72f, 0.55f, 0.28f, 1.0f)
	, SubstanceGreen(0.35f, 0.7f, 0.5f, 1.0f)
	, PresentationMagenta(0.68f, 0.45f, 0.75f, 1.0f)
{
	TextSecondary.A = 0.78f;
}

const FCirrovaEditorStyle& FCirrovaEditorStyle::Get()
{
	static const FCirrovaEditorStyle Instance;
	return Instance;
}

FLinearColor FCirrovaEditorStyle::GetDomainColor(const CirrovaSimulation::EDomain Domain) const
{
	switch (Domain)
	{
	case CirrovaSimulation::EDomain::Rotational1D:
		return RotationalOrange;
	case CirrovaSimulation::EDomain::Spatial6DoF:
		return SpatialPurple;
	case CirrovaSimulation::EDomain::SignalScalar:
	default:
		return SignalBlue;
	}
}

FLinearColor FCirrovaEditorStyle::GetExecutionClassColor(const CirrovaSimulation::EExecutionClass Class) const
{
	switch (Class)
	{
	case CirrovaSimulation::EExecutionClass::Signal:
		return SignalBlue;
	case CirrovaSimulation::EExecutionClass::Drivetrain1D:
		return RotationalOrange;
	case CirrovaSimulation::EExecutionClass::SpatialJoint:
		return SpatialPurple;
	case CirrovaSimulation::EExecutionClass::Effector:
		return EffectorOrangeRed;
	case CirrovaSimulation::EExecutionClass::Constraint:
		return ConstraintOchre;
	case CirrovaSimulation::EExecutionClass::Substance:
		return SubstanceGreen;
	case CirrovaSimulation::EExecutionClass::Presentation:
		return PresentationMagenta;
	default:
		return TextSecondary;
	}
}

FLinearColor FCirrovaEditorStyle::ResolveModuleTypeColor(const FName TypeId, const FName Category) const
{
	return GetExecutionClassColor(ResolveExecutionClass(TypeId, Category));
}

FLinearColor FCirrovaEditorStyle::ResolveModuleColor(const UCirrovaModule& Module) const
{
	return ResolveModuleTypeColor(Module.TypeId, Module.Category);
}
