#pragma once

#include "CirrovaMountedForce.h"
#include "CirrovaModule.h"
#include "CirrovaModuleConfig.h"

struct FCirrovaMountedThrust
{
	explicit FCirrovaMountedThrust(const FCirrovaModuleConfig& Config)
		: Axis(Config.LocalTransform.GetUnitAxis(EAxis::X))
		, Mount(Config)
		, ThrustN(FMath::Clamp(Config.GetParameter(TEXT("ThrustN"), 0.0f), 0.0f, 1.0e7f))
	{
	}

	bool Apply(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands, double StepFraction = 1.0) const
	{
		if (!FCirrovaMountedForce::IsUsableStep(Context)
			|| ThrustN <= 0.0f
			|| !FMath::IsFinite(StepFraction)
			|| StepFraction <= 0.0)
		{
			return false;
		}
		const FVector Direction = Context.ChassisToWorld.TransformVectorNoScale(Axis).GetSafeNormal();
		if (Direction.IsNearlyZero())
		{
			return false;
		}
		return Mount.TrySubmit(Context, Commands, Direction * (ThrustN * StepFraction));
	}

private:
	FVector Axis;
	FCirrovaMountedForce Mount;
	float ThrustN;
};
