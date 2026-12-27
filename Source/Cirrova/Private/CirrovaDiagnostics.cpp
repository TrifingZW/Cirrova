#include "CirrovaDiagnostics.h"

#include "CirrovaSchedulerSubsystem.h"
#include "Engine/Engine.h"
#include "Engine/World.h"

namespace
{
	/** 从世界上下文解析调度器；世界或子系统不可用时返回空。 */
	const UCirrovaSchedulerSubsystem* ResolveScheduler(const UObject* WorldContextObject)
	{
		const UWorld* World = GEngine
			? GEngine->GetWorldFromContextObject(WorldContextObject, EGetWorldErrorMode::ReturnNull)
			: nullptr;
		return World ? World->GetSubsystem<UCirrovaSchedulerSubsystem>() : nullptr;
	}
}

int32 UCirrovaDiagnostics::GetRegisteredVehicleCount(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetRegisteredVehicleCount() : 0;
}

int32 UCirrovaDiagnostics::GetActiveWheelConstraintCount(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetActiveWheelConstraintCount() : 0;
}

int32 UCirrovaDiagnostics::GetActiveStabilityConstraintCount(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetActiveStabilityConstraintCount() : 0;
}

int32 UCirrovaDiagnostics::GetTotalFullProbeCount(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetTotalFullProbeCount() : 0;
}

int32 UCirrovaDiagnostics::GetTotalPredictionCount(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetTotalPredictionCount() : 0;
}

int32 UCirrovaDiagnostics::GetTotalSkippedNoContactCount(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetTotalSkippedNoContactCount() : 0;
}

int32 UCirrovaDiagnostics::GetTotalPredictionInvalidatedCount(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetTotalPredictionInvalidatedCount() : 0;
}

int32 UCirrovaDiagnostics::GetTotalCylinderProbeFallbackCount(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetTotalCylinderProbeFallbackCount() : 0;
}

int32 UCirrovaDiagnostics::GetTotalTirePolicyRejectedCount(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetTotalTirePolicyRejectedCount() : 0;
}

float UCirrovaDiagnostics::GetLastPhysicsStepMs(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetLastPhysicsStepMs() : 0.0f;
}

float UCirrovaDiagnostics::GetAveragePhysicsStepMs(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetAveragePhysicsStepMs() : 0.0f;
}

float UCirrovaDiagnostics::GetPeakPhysicsStepMs(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetPeakPhysicsStepMs() : 0.0f;
}

float UCirrovaDiagnostics::GetLastPreSimulateMs(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetLastPreSimulateMs() : 0.0f;
}

float UCirrovaDiagnostics::GetLastPostSolveMs(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetLastPostSolveMs() : 0.0f;
}

int64 UCirrovaDiagnostics::GetResimulatedFrameCount(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetResimulatedFrameCount() : 0;
}

int64 UCirrovaDiagnostics::GetNetworkSerializationErrorCount(const UObject* WorldContextObject)
{
	const UCirrovaSchedulerSubsystem* Scheduler = ResolveScheduler(WorldContextObject);
	return Scheduler ? Scheduler->GetNetworkSerializationErrorCount() : 0;
}
