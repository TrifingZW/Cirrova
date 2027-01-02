#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleRuntime.h"

struct FCirrovaPropellerExecutorParams
{
	float ThrustN = 0.0f;
	float MaxThrustN = 0.0f;
	float ReferenceOmegaRadPerSec = 100.0f;
	float LoadTorqueCoefficient = 0.0f;
};

struct FCirrovaThrusterExecutorParams
{
	float ThrustN = 0.0f;
	float MaxThrustN = 0.0f;
	bool bUseThrottle = false;
	float BoostMultiplier = 2.0f;
	bool bSteeringEnabled = false;
	float MaxSteeringAngleDeg = 0.0f;
	float SteeringForceEffect = 1.0f;
	float MaxSpeedMps = 0.0f;
	float AnimationMultiplier = 1.0f;
};

struct FCirrovaFireworkExecutorParams
{
	float ThrustN = 0.0f;
	float DurationSeconds = 1.0f;
	float StartDelaySeconds = 0.0f;
	bool bAutoTrigger = false;
};

struct FCirrovaBalloonExecutorParams
{
	float LiftN = 0.0f;
};

struct FCirrovaUmbrellaExecutorParams
{
	float DragAreaM2 = 1.0f;
	float AirDensityKgM3 = 1.225f;
};

struct FCirrovaAerofoilExecutorParams
{
	int32 Type = 0;
	float Area = 5.0f;
	float CamberDeg = 0.0f;
	float MaxControlAngleDeg = 30.0f;
	float StallAngleDeg = 16.0f;
	float LiftMultiplier = 1.0f;
	float DragMultiplier = 1.0f;
	float AnimationMultiplier = 1.0f;
	float AirDensityKgM3 = 0.0f;
	bool bAlwaysActive = false;
	float ChordM = 1.0f;
};

TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreateCirrovaPropellerExecutor(const FCirrovaPropellerExecutorParams& Params);
TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreateCirrovaThrusterExecutor(const FCirrovaThrusterExecutorParams& Params);
TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreateCirrovaFireworkExecutor(const FCirrovaFireworkExecutorParams& Params);
TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreateCirrovaBalloonExecutor(const FCirrovaBalloonExecutorParams& Params);
TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreateCirrovaUmbrellaExecutor(const FCirrovaUmbrellaExecutorParams& Params);
TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreateCirrovaAerofoilExecutor(const FCirrovaAerofoilExecutorParams& Params);
