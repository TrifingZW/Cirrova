#pragma once

#include "CirrovaModule.h"
#include "CirrovaModuleConfig.h"

/** 安装点外力提交辅助：统一参数夹紧、步长检查与安装点位姿校验。 */
struct FCirrovaMountedForce
{
	explicit FCirrovaMountedForce(const FCirrovaModuleConfig& Config)
		: MountCm(Config.LocalTransform.GetLocation())
	{
	}

	static float ClampParameter(
		const FCirrovaModuleConfig& Config,
		const FName Key,
		const float Default,
		const float Min,
		const float Max
	)
	{
		return FMath::Clamp(Config.GetParameter(Key, Default), Min, Max);
	}

	static bool IsUsableStep(const FCirrovaModuleContext& Context)
	{
		return FMath::IsFinite(Context.DeltaTime)
			&& Context.DeltaTime > 0.0f
			&& !Context.ChassisToWorld.ContainsNaN();
	}

	bool TrySubmit(
		const FCirrovaModuleContext& Context,
		FCirrovaCommandBuffer& Commands,
		const FVector& ForceN
	) const
	{
		if (!IsFiniteVector(ForceN) || ForceN.IsNearlyZero() || !IsFiniteVector(MountCm))
		{
			return false;
		}
		const FVector PositionCm = Context.ChassisToWorld.TransformPosition(MountCm);
		if (!IsFiniteVector(PositionCm))
		{
			return false;
		}
		return Commands.AddForceChecked(ForceN, PositionCm, Context.ModuleIndex).bAccepted;
	}

private:
	static bool IsFiniteVector(const FVector& Value)
	{
		return FMath::IsFinite(Value.X)
			&& FMath::IsFinite(Value.Y)
			&& FMath::IsFinite(Value.Z);
	}

	FVector MountCm;
};
