#include "CirrovaVehicleSoundComponent.h"

#include "Audio/SoundParameterControllerInterface.h"
#include "CirrovaLog.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleTelemetry.h"
#include "Components/AudioComponent.h"
#include "Components/PrimitiveComponent.h"
#include "GameFramework/Actor.h"
#include "Sound/SoundBase.h"

namespace
{
	// 参数变更检测的最小差异（归一化值分辨率）。
	constexpr float ParameterEpsilon = 1e-4f;

	// 配置非法时的兜底值。
	constexpr float DefaultFallbackMaxEngineRPM = 6000.0f;
	constexpr float DefaultMaxSpeedKmh = 120.0f;
	constexpr float DefaultCollisionImpulseThreshold = 1000.0f;

	ISoundParameterControllerInterface* ToParameterInterface(UAudioComponent* Audio)
	{
		if (!IsValid(Audio)) { return nullptr; }

		return static_cast<ISoundParameterControllerInterface*>(Audio);
	}

	float ResolvePositiveOrDefault(const float Value, const float DefaultValue)
	{
		return FMath::IsFinite(Value) && Value > 0.0f ? Value : DefaultValue;
	}
}

UCirrovaVehicleSoundComponent::UCirrovaVehicleSoundComponent()
{
	SetIsReplicatedByDefault(false);

	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = false;

	bAutoActivate = true;
}

void UCirrovaVehicleSoundComponent::BeginPlay()
{
	Super::BeginPlay();

	ResolveReferences();
	if (UCirrovaVehicleComponent* Simulation = SimulationComponent.Get(); IsValid(Simulation))
	{
		BindSimulationEvents(Simulation);
		bObserving = true;
	}
	BindCollisionEvents();

	if (UAudioComponent* Audio = AudioComponent; IsValid(Audio) && SoundSource)
	{
		if (Audio->GetSound() != SoundSource.Get()) { Audio->SetSound(SoundSource); }
	}

	SetComponentTickEnabled(bObserving);
	if (bAutoPlay) { Play(); }
}

void UCirrovaVehicleSoundComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	UnbindSimulationEvents();
	UnbindCollisionEvents();
	SetComponentTickEnabled(false);

	AudioComponent = nullptr;
	SimulationComponent = nullptr;
	CollisionRoot = nullptr;
	bObserving = false;
	ResetPushCaches();

	Super::EndPlay(EndPlayReason);
}

void UCirrovaVehicleSoundComponent::TickComponent(
	const float DeltaTime,
	const ELevelTick TickType,
	FActorComponentTickFunction* ThisTickFunction
)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	PushContinuousParameters();
}

void UCirrovaVehicleSoundComponent::Play()
{
	UAudioComponent* Audio = AudioComponent;
	if (!IsValid(Audio)) { return; }

	// 幂等：播放中不重启，避免声音从头起播。
	if (Audio->IsPlaying()) { return; }

	if (SoundSource && Audio->GetSound() != SoundSource.Get()) { Audio->SetSound(SoundSource); }

	Audio->Play();
	// 播放重启后音频侧参数复位，强制重推全部参数。
	ResetPushCaches();
}

void UCirrovaVehicleSoundComponent::Stop()
{
	UAudioComponent* Audio = AudioComponent;
	if (!IsValid(Audio) || !Audio->IsPlaying()) { return; }

	Audio->Stop();
}

void UCirrovaVehicleSoundComponent::HandleGearShifted(const int32 /*OldGear*/, const int32 /*NewGear*/)
{
	PushTrigger(GearShiftedTriggerName);
}

void UCirrovaVehicleSoundComponent::HandleWheelSlipStarted(const int32 /*WheelIndex*/)
{
	PushTrigger(WheelSlipStartedTriggerName);
}

void UCirrovaVehicleSoundComponent::HandleWheelSlipStopped(const int32 /*WheelIndex*/)
{
	PushTrigger(WheelSlipStoppedTriggerName);
}

void UCirrovaVehicleSoundComponent::HandleSuspensionBottomedOut(const int32 /*WheelIndex*/)
{
	PushTrigger(SuspensionBottomedOutTriggerName);
}

void UCirrovaVehicleSoundComponent::HandleCollisionHit(
	UPrimitiveComponent* /*HitComponent*/,
	AActor* /*OtherActor*/,
	UPrimitiveComponent* /*OtherComp*/,
	FVector NormalImpulse,
	const FHitResult& /*Hit*/
)
{
	ISoundParameterControllerInterface* Parameters = ToParameterInterface(AudioComponent);
	if (!Parameters) { return; }

	const float Threshold = FMath::IsFinite(CollisionImpulseThreshold)
		? FMath::Max(CollisionImpulseThreshold, 0.0f)
		: DefaultCollisionImpulseThreshold;
	const float ImpulseSizeSquared = NormalImpulse.SizeSquared();
	if (!FMath::IsFinite(ImpulseSizeSquared) || ImpulseSizeSquared <= KINDA_SMALL_NUMBER
		|| ImpulseSizeSquared < FMath::Square(Threshold))
	{
		return;
	}

	// 一次渲染帧最多触发一次碰撞，避免同一帧多个接触点重复触发。
	if (LastCollisionFrame == GFrameCounter) { return; }
	LastCollisionFrame = GFrameCounter;

	Parameters->SetFloatParameter(ImpactStrengthParameterName, FMath::Sqrt(ImpulseSizeSquared));
	++FloatPushCount;
	Parameters->SetTriggerParameter(CollisionImpactTriggerName);
	++TriggerPushCount;
}

void UCirrovaVehicleSoundComponent::ResolveReferences()
{
	SimulationComponent = nullptr;
	AudioComponent = nullptr;

	AActor* Owner = GetOwner();
	if (UCirrovaVehicleComponent* Simulation = Owner
			? Cast<UCirrovaVehicleComponent>(SimulationComponentReference.GetComponent(Owner))
			: nullptr;
		IsValid(Simulation))
	{
		SimulationComponent = Simulation;
	}
	else
	{
		WarnOnce(
			bWarnedSimulationReference,
			TEXT("Cirrova 载具声音组件：仿真组件引用无效，参数推送与事件响应停用。")
		);
	}

	if (UAudioComponent* Audio = Owner
			? Cast<UAudioComponent>(AudioComponentReference.GetComponent(Owner))
			: nullptr;
		IsValid(Audio))
	{
		AudioComponent = Audio;
	}
	else
	{
		WarnOnce(bWarnedAudioReference, TEXT("Cirrova 载具声音组件：音频组件引用无效，声音保持静默。"));
	}
}

void UCirrovaVehicleSoundComponent::BindSimulationEvents(UCirrovaVehicleComponent* Simulation)
{
	Simulation->OnGearShiftedEvent.AddDynamic(this, &UCirrovaVehicleSoundComponent::HandleGearShifted);
	Simulation->OnWheelSlipStartedEvent.AddDynamic(
		this,
		&UCirrovaVehicleSoundComponent::HandleWheelSlipStarted
	);
	Simulation->OnWheelSlipStoppedEvent.AddDynamic(
		this,
		&UCirrovaVehicleSoundComponent::HandleWheelSlipStopped
	);
	Simulation->OnSuspensionBottomedOutEvent.AddDynamic(
		this,
		&UCirrovaVehicleSoundComponent::HandleSuspensionBottomedOut
	);
}

void UCirrovaVehicleSoundComponent::UnbindSimulationEvents()
{
	UCirrovaVehicleComponent* Simulation = SimulationComponent.Get();
	if (!IsValid(Simulation)) { return; }

	Simulation->OnGearShiftedEvent.RemoveDynamic(this, &UCirrovaVehicleSoundComponent::HandleGearShifted);
	Simulation->OnWheelSlipStartedEvent.RemoveDynamic(
		this,
		&UCirrovaVehicleSoundComponent::HandleWheelSlipStarted
	);
	Simulation->OnWheelSlipStoppedEvent.RemoveDynamic(
		this,
		&UCirrovaVehicleSoundComponent::HandleWheelSlipStopped
	);
	Simulation->OnSuspensionBottomedOutEvent.RemoveDynamic(
		this,
		&UCirrovaVehicleSoundComponent::HandleSuspensionBottomedOut
	);
}

void UCirrovaVehicleSoundComponent::BindCollisionEvents()
{
	AActor* Owner = GetOwner();
	UPrimitiveComponent* RootPrimitive = Owner
		? Cast<UPrimitiveComponent>(Owner->GetRootComponent())
		: nullptr;
	if (!IsValid(RootPrimitive))
	{
		WarnOnce(
			bWarnedCollisionSource,
			TEXT("Cirrova 载具声音组件：拥有者根组件不是图元组件，无法订阅碰撞事件。")
		);
		return;
	}

	RootPrimitive->SetNotifyRigidBodyCollision(true);
	if (RootPrimitive->GetCollisionEnabled() == ECollisionEnabled::NoCollision)
	{
		WarnOnce(
			bWarnedCollisionSource,
			TEXT("Cirrova 载具声音组件：拥有者根组件未启用碰撞，无法产生碰撞事件。")
		);
	}

	RootPrimitive->OnComponentHit.AddDynamic(this, &UCirrovaVehicleSoundComponent::HandleCollisionHit);
	CollisionRoot = RootPrimitive;
}

void UCirrovaVehicleSoundComponent::UnbindCollisionEvents()
{
	if (UPrimitiveComponent* RootPrimitive = CollisionRoot.Get(); IsValid(RootPrimitive))
	{
		RootPrimitive->OnComponentHit.RemoveDynamic(
			this,
			&UCirrovaVehicleSoundComponent::HandleCollisionHit
		);
	}

	CollisionRoot = nullptr;
}

void UCirrovaVehicleSoundComponent::PushContinuousParameters()
{
	UCirrovaVehicleComponent* Simulation = SimulationComponent.Get();
	ISoundParameterControllerInterface* Parameters = ToParameterInterface(AudioComponent);
	if (!IsValid(Simulation) || !Parameters) { return; }

	const FCirrovaVehicleTelemetry Telemetry = Simulation->GetVehicleTelemetry();

	const float FallbackMaxRPM = ResolvePositiveOrDefault(
		FallbackMaxEngineRPM,
		DefaultFallbackMaxEngineRPM
	);
	const float MaxRPM = FMath::IsFinite(Telemetry.EngineMaxRPM) && Telemetry.EngineMaxRPM > 0.0f
		? Telemetry.EngineMaxRPM
		: FallbackMaxRPM;
	const float EngineRPM = FMath::IsFinite(Telemetry.EngineRPM) ? Telemetry.EngineRPM : 0.0f;
	const float RPMRatio = FMath::Clamp(EngineRPM / FMath::Max(MaxRPM, KINDA_SMALL_NUMBER), 0.0f, 1.0f);

	const float SpeedLimit = ResolvePositiveOrDefault(MaxSpeedKmh, DefaultMaxSpeedKmh);
	const float SpeedKmh = FMath::IsFinite(Telemetry.SpeedKmh) ? Telemetry.SpeedKmh : 0.0f;
	const float SpeedRatio = FMath::Clamp(
		SpeedKmh / FMath::Max(SpeedLimit, KINDA_SMALL_NUMBER),
		0.0f,
		1.0f
	);
	const float EngineTorque = FMath::IsFinite(Telemetry.EngineTorque) ? Telemetry.EngineTorque : 0.0f;
	const int32 Gear = Telemetry.Gear;

	if (!FMath::IsNearlyEqual(RPMRatio, LastPushedRPM, ParameterEpsilon))
	{
		Parameters->SetFloatParameter(RPMParameterName, RPMRatio);
		LastPushedRPM = RPMRatio;
		++FloatPushCount;
	}
	if (!FMath::IsNearlyEqual(SpeedRatio, LastPushedSpeed, ParameterEpsilon))
	{
		Parameters->SetFloatParameter(SpeedParameterName, SpeedRatio);
		LastPushedSpeed = SpeedRatio;
		++FloatPushCount;
	}
	if (!FMath::IsNearlyEqual(EngineTorque, LastPushedTorque, ParameterEpsilon))
	{
		Parameters->SetFloatParameter(EngineTorqueParameterName, EngineTorque);
		LastPushedTorque = EngineTorque;
		++FloatPushCount;
	}
	if (Gear != LastPushedGear)
	{
		Parameters->SetIntParameter(GearParameterName, Gear);
		LastPushedGear = Gear;
		++IntPushCount;
	}
}

void UCirrovaVehicleSoundComponent::PushTrigger(const FName TriggerName)
{
	ISoundParameterControllerInterface* Parameters = ToParameterInterface(AudioComponent);
	if (!Parameters) { return; }

	Parameters->SetTriggerParameter(TriggerName);
	++TriggerPushCount;
}

void UCirrovaVehicleSoundComponent::ResetPushCaches()
{
	LastPushedRPM = -1.0f;
	LastPushedSpeed = -1.0f;
	LastPushedTorque = TNumericLimits<float>::Lowest();
	LastPushedGear = INDEX_NONE;
}

void UCirrovaVehicleSoundComponent::WarnOnce(bool& bWarned, const TCHAR* Message)
{
	if (bWarned) { return; }
	bWarned = true;

	UE_LOG(LogCirrova, Warning, TEXT("[%s] %s"), *GetNameSafe(GetOwner()), Message);
}
