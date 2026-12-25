#pragma once

#include "CirrovaModule.h"
#include "CirrovaModuleConfig.h"

struct FCirrovaMountedThrust
{
	explicit FCirrovaMountedThrust(const FCirrovaModuleConfig& Config)
		: Axis(Config.LocalTransform.GetUnitAxis(EAxis::X))
		, MountCm(Config.LocalTransform.GetLocation())
		, ThrustN(FMath::Clamp(Config.GetParameter(TEXT("ThrustN"), 0.0f), 0.0f, 1.0e7f))
	{
	}

	bool Apply(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands, double StepFraction = 1.0) const
	{
		const FVector Direction = Context.ChassisToWorld.TransformVectorNoScale(Axis).GetSafeNormal();
		if (ThrustN <= 0.0f || Direction.IsNearlyZero())
		{
			return false;
		}
		Commands.AddForce(
			Direction * (ThrustN * StepFraction),
			Context.ChassisToWorld.TransformPosition(MountCm),
			Context.ModuleIndex
		);
		return true;
	}

private:
	FVector Axis;
	FVector MountCm;
	float ThrustN;
};
