#include "CirrovaIgnitionComponent.h"

#include "CirrovaLog.h"
#include "CirrovaVehicleComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Net/UnrealNetwork.h"
#include "TimerManager.h"

namespace
{
	FName ThrottleControlName()
	{
		static const FName Name(TEXT("Throttle"));
		return Name;
	}

	FName EngineEnabledControlName()
	{
		static const FName Name(TEXT("EngineEnabled"));
		return Name;
	}

	bool HasDefinedTransition(const ECirrovaIgnitionState From, const ECirrovaIgnitionState To)
	{
		if (From == To) { return false; }

		return (From == ECirrovaIgnitionState::Off && To == ECirrovaIgnitionState::Igniting)
			|| (From == ECirrovaIgnitionState::Igniting && To == ECirrovaIgnitionState::Running)
			|| (From == ECirrovaIgnitionState::Igniting && To == ECirrovaIgnitionState::Off)
			|| (From == ECirrovaIgnitionState::Running && To == ECirrovaIgnitionState::Off);
	}
}

UCirrovaIgnitionComponent::UCirrovaIgnitionComponent()
{
	SetIsReplicatedByDefault(true);

	PrimaryComponentTick.bCanEverTick = false;
	PrimaryComponentTick.bStartWithTickEnabled = false;

	bAutoActivate = true;
}

void UCirrovaIgnitionComponent::BeginPlay()
{
	Super::BeginPlay();

	ResolveSimulationComponent();
	ApplyGate(IgnitionState);
}

void UCirrovaIgnitionComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	if (UWorld* World = GetWorld(); IsValid(World))
	{
		World->GetTimerManager().ClearTimer(IgnitionTimer);
	}

	RestoreAppliedGates();
	SimulationComponent = nullptr;

	Super::EndPlay(EndPlayReason);
}

void UCirrovaIgnitionComponent::GetLifetimeReplicatedProps(
	TArray<FLifetimeProperty>& OutLifetimeProps
) const
{
	Super::GetLifetimeReplicatedProps(OutLifetimeProps);

	DOREPLIFETIME(UCirrovaIgnitionComponent, IgnitionState);
	DOREPLIFETIME(UCirrovaIgnitionComponent, PreviousStateForRep);
}

void UCirrovaIgnitionComponent::StartIgnition()
{
	if (!HasAuthority())
	{
		UE_LOG(
			LogCirrova,
			Verbose,
			TEXT("[%s] Cirrova 点火组件：非权威端忽略 StartIgnition。"),
			*GetNameSafe(GetOwner())
		);
		return;
	}

	if (IgnitionState != ECirrovaIgnitionState::Off)
	{
		UE_LOG(
			LogCirrova,
			Verbose,
			TEXT("[%s] Cirrova 点火组件：当前状态不是熄火，忽略重复开始点火。"),
			*GetNameSafe(GetOwner())
		);
		return;
	}

	SetIgnitionState(ECirrovaIgnitionState::Igniting);
	if (IgnitionState != ECirrovaIgnitionState::Igniting) { return; }

	if (!FMath::IsFinite(IgnitionDuration) || IgnitionDuration <= 0.0f)
	{
		FinishIgnition();
		return;
	}

	UWorld* World = GetWorld();
	if (!IsValid(World))
	{
		FinishIgnition();
		return;
	}

	World->GetTimerManager().ClearTimer(IgnitionTimer);
	World->GetTimerManager().SetTimer(
		IgnitionTimer,
		this,
		&UCirrovaIgnitionComponent::FinishIgnition,
		IgnitionDuration,
		false
	);
}

void UCirrovaIgnitionComponent::CancelIgnition()
{
	if (!HasAuthority())
	{
		UE_LOG(
			LogCirrova,
			Verbose,
			TEXT("[%s] Cirrova 点火组件：非权威端忽略 CancelIgnition。"),
			*GetNameSafe(GetOwner())
		);
		return;
	}

	if (IgnitionState != ECirrovaIgnitionState::Igniting)
	{
		UE_LOG(
			LogCirrova,
			Verbose,
			TEXT("[%s] Cirrova 点火组件：当前状态不是点火中，忽略取消点火。"),
			*GetNameSafe(GetOwner())
		);
		return;
	}

	if (UWorld* World = GetWorld(); IsValid(World))
	{
		World->GetTimerManager().ClearTimer(IgnitionTimer);
	}

	SetIgnitionState(ECirrovaIgnitionState::Off);
}

void UCirrovaIgnitionComponent::Shutdown()
{
	if (!HasAuthority())
	{
		UE_LOG(
			LogCirrova,
			Verbose,
			TEXT("[%s] Cirrova 点火组件：非权威端忽略 Shutdown。"),
			*GetNameSafe(GetOwner())
		);
		return;
	}

	if (IgnitionState == ECirrovaIgnitionState::Off)
	{
		UE_LOG(
			LogCirrova,
			Verbose,
			TEXT("[%s] Cirrova 点火组件：当前已是熄火状态，忽略熄火。"),
			*GetNameSafe(GetOwner())
		);
		return;
	}

	// 点火中调用等价于取消点火。
	if (IgnitionState == ECirrovaIgnitionState::Igniting)
	{
		CancelIgnition();
		return;
	}

	if (UWorld* World = GetWorld(); IsValid(World))
	{
		World->GetTimerManager().ClearTimer(IgnitionTimer);
	}

	SetIgnitionState(ECirrovaIgnitionState::Off);
}

void UCirrovaIgnitionComponent::ServerRequestStartIgnition_Implementation()
{
	StartIgnition();
}

void UCirrovaIgnitionComponent::ServerRequestShutdown_Implementation()
{
	Shutdown();
}

void UCirrovaIgnitionComponent::OnRep_IgnitionState(const ECirrovaIgnitionState OldState)
{
	const ECirrovaIgnitionState NewState = IgnitionState;
	if (OldState == NewState) { return; }

	ECirrovaIgnitionState FromState = OldState;
	// 复制跳过中间状态时，以服务器记录的前值还原事件来源。
	if (!HasDefinedTransition(FromState, NewState)
		&& PreviousStateForRep != NewState
		&& HasDefinedTransition(PreviousStateForRep, NewState))
	{
		FromState = PreviousStateForRep;
	}

	ApplyState(FromState, NewState);
}

void UCirrovaIgnitionComponent::ResolveSimulationComponent()
{
	UCirrovaVehicleComponent* Resolved = Cast<UCirrovaVehicleComponent>(
		SimulationComponentReference.GetComponent(GetOwner())
	);
	if (!IsValid(Resolved))
	{
		SimulationComponent = nullptr;
		if (!bWarnedMissingSimulation)
		{
			bWarnedMissingSimulation = true;
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("[%s] Cirrova 点火组件：仿真组件引用无效，点火闸门不可用。"),
				*GetNameSafe(GetOwner())
			);
		}
		return;
	}

	SimulationComponent = Resolved;
}

bool UCirrovaIgnitionComponent::HasAuthority() const
{
	const AActor* Owner = GetOwner();
	return IsValid(Owner) && Owner->HasAuthority();
}

void UCirrovaIgnitionComponent::SetIgnitionState(const ECirrovaIgnitionState NewState)
{
	if (!HasAuthority() || IgnitionState == NewState) { return; }

	const ECirrovaIgnitionState OldState = IgnitionState;
	PreviousStateForRep = OldState;
	IgnitionState = NewState;
	ApplyState(OldState, NewState);
}

void UCirrovaIgnitionComponent::ApplyState(
	const ECirrovaIgnitionState OldState,
	const ECirrovaIgnitionState NewState
)
{
	ApplyGate(NewState);
	if (OldState == NewState) { return; }

	BroadcastTransition(OldState, NewState);
}

void UCirrovaIgnitionComponent::ApplyGate(const ECirrovaIgnitionState State)
{
	UCirrovaVehicleComponent* Simulation = SimulationComponent.Get();
	if (!IsValid(Simulation)) { return; }

	if (State == ECirrovaIgnitionState::Running)
	{
		// 仅放行本组件禁用的通道，避免误开用户主动禁用的通道。
		if (bThrottleGateApplied)
		{
			Simulation->SetControlEnabled(ThrottleControlName(), bSavedThrottleEnabled);
			bThrottleGateApplied = false;
		}
		if (bEngineGateApplied)
		{
			Simulation->SetEngineEnabled(bSavedEngineEnabled);
			bEngineGateApplied = false;
		}
		return;
	}

	if (bThrottleGateApplied)
	{
		Simulation->SetControlEnabled(ThrottleControlName(), false);
	}
	else if (Simulation->IsControlEnabled(ThrottleControlName()))
	{
		bSavedThrottleEnabled = true;
		Simulation->SetControlEnabled(ThrottleControlName(), false);
		bThrottleGateApplied = true;
	}

	if (bEngineGateApplied)
	{
		Simulation->SetEngineEnabled(false);
	}
	else if (Simulation->IsControlEnabled(EngineEnabledControlName()))
	{
		bSavedEngineEnabled = true;
		Simulation->SetEngineEnabled(false);
		bEngineGateApplied = true;
	}
}

void UCirrovaIgnitionComponent::RestoreAppliedGates()
{
	UCirrovaVehicleComponent* Simulation = SimulationComponent.Get();
	if (IsValid(Simulation))
	{
		if (bThrottleGateApplied)
		{
			Simulation->SetControlEnabled(ThrottleControlName(), bSavedThrottleEnabled);
		}
		if (bEngineGateApplied) { Simulation->SetEngineEnabled(bSavedEngineEnabled); }
	}

	bThrottleGateApplied = false;
	bEngineGateApplied = false;
}

void UCirrovaIgnitionComponent::BroadcastTransition(
	const ECirrovaIgnitionState OldState,
	const ECirrovaIgnitionState NewState
)
{
	switch (NewState)
	{
	case ECirrovaIgnitionState::Off:
		if (OldState == ECirrovaIgnitionState::Igniting) { OnIgnitionCancelled.Broadcast(); }
		else if (OldState == ECirrovaIgnitionState::Running) { OnIgnitionShutdown.Broadcast(); }
		break;
	case ECirrovaIgnitionState::Igniting:
		if (OldState == ECirrovaIgnitionState::Off) { OnIgnitionStarted.Broadcast(); }
		break;
	case ECirrovaIgnitionState::Running:
		if (OldState == ECirrovaIgnitionState::Igniting) { OnIgnitionSucceeded.Broadcast(); }
		break;
	default:
		break;
	}
}

void UCirrovaIgnitionComponent::FinishIgnition()
{
	if (!HasAuthority() || IgnitionState != ECirrovaIgnitionState::Igniting) { return; }

	SetIgnitionState(ECirrovaIgnitionState::Running);
}
