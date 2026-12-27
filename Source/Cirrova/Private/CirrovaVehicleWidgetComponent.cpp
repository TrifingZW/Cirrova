#include "CirrovaVehicleWidgetComponent.h"

#include "Blueprint/UserWidget.h"
#include "CirrovaLog.h"
#include "CirrovaVehicleComponent.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Actor.h"
#include "GameFramework/HUD.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/PlayerController.h"
#include "TimerManager.h"

namespace
{
	// 默认遥测刷新间隔（秒）。
	constexpr float DefaultTelemetryUpdateInterval = 0.05f;
	constexpr float MinTelemetryUpdateInterval = 0.01f;

	bool IsTelemetryEqual(
		const FCirrovaVehicleTelemetry& Current,
		const FCirrovaVehicleTelemetry& Previous
	)
	{
		return Current.bValid == Previous.bValid
			&& FMath::IsNearlyEqual(Current.SpeedKmh, Previous.SpeedKmh, 0.01f)
			&& FMath::IsNearlyEqual(Current.SpeedMph, Previous.SpeedMph, 0.01f)
			&& Current.Gear == Previous.Gear
			&& Current.bReversing == Previous.bReversing
			&& FMath::IsNearlyEqual(Current.EngineRPM, Previous.EngineRPM, 0.5f)
			&& FMath::IsNearlyEqual(Current.EngineMaxRPM, Previous.EngineMaxRPM, 0.5f)
			&& FMath::IsNearlyEqual(Current.EngineRPMRatio, Previous.EngineRPMRatio, 0.005f)
			&& FMath::IsNearlyEqual(Current.EngineTorque, Previous.EngineTorque, 0.5f)
			&& FMath::IsNearlyEqual(Current.ClutchEngagement, Previous.ClutchEngagement, 0.005f)
			&& FMath::IsNearlyEqual(Current.TCSModulation, Previous.TCSModulation, 0.005f)
			&& Current.WheelCount == Previous.WheelCount
			&& Current.bLocallyControlled == Previous.bLocallyControlled
			&& Current.SlippingWheelCount == Previous.SlippingWheelCount
			&& Current.bWheelSlip == Previous.bWheelSlip
			&& Current.CurrentModuleRevision == Previous.CurrentModuleRevision
			&& Current.bGrounded == Previous.bGrounded;
	}
}

UCirrovaVehicleWidgetComponent::UCirrovaVehicleWidgetComponent()
{
	SetIsReplicatedByDefault(false);

	PrimaryComponentTick.bCanEverTick = false;
	PrimaryComponentTick.bStartWithTickEnabled = false;

	bAutoActivate = true;
}

void UCirrovaVehicleWidgetComponent::BeginPlay()
{
	Super::BeginPlay();

	if (bAutoCreateView) { CreateVehicleView(); }
	ObserveVehicle();
}

void UCirrovaVehicleWidgetComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	StopTelemetryTimer();
	UnbindVehicleComponent(ObservedVehicleComponent.Get());

	// 推送无载具遥测，让仍存活的视图完成收尾。
	if (IsValid(VehicleView.GetObject())) { PushTelemetry(true); }

	UnbindPlayerController();

	if (UUserWidget* Widget = AutoCreatedWidget.Get(); IsValid(Widget)) { Widget->RemoveFromParent(); }

	AutoCreatedWidget = nullptr;
	VehicleView = nullptr;
	SlippingWheelIndices.Reset();
	LastPushedTelemetry.ResetInvalid();
	bHasPushedTelemetry = false;

	Super::EndPlay(EndPlayReason);
}

void UCirrovaVehicleWidgetComponent::SetVehicleView(
	const TScriptInterface<ICirrovaVehicleViewInterface>& NewVehicleView
)
{
	if (VehicleView == NewVehicleView) { return; }

	// 自动创建路径由本组件托管视图，拒绝外部覆盖。
	if (IsValid(AutoCreatedWidget))
	{
		WarnOnce(
			bWarnedExternalViewOverride,
			TEXT("Cirrova 载具控件组件：已自动创建视图，忽略外部注入的载具视图。")
		);
		return;
	}

	UObject* ViewObject = NewVehicleView.GetObject();
	if (!IsValid(ViewObject))
	{
		VehicleView = nullptr;
		return;
	}

	// 运行时复核接口实现，防止 C++ 与蓝图绕过 MustImplement 约束。
	if (!ViewObject->Implements<UCirrovaVehicleViewInterface>())
	{
		WarnOnce(
			bWarnedWidgetInterface,
			TEXT("Cirrova 载具控件组件：视图对象未实现 CirrovaVehicleViewInterface。")
		);
		return;
	}

	VehicleView = NewVehicleView;
	NotifyVehicleChanged(nullptr, ObservedVehicleComponent.Get());
	PushTelemetry(true);
}

void UCirrovaVehicleWidgetComponent::RefreshTelemetry()
{
	PushTelemetry(true);
}

UCirrovaVehicleComponent* UCirrovaVehicleWidgetComponent::GetObservedVehicleComponent() const
{
	return ObservedVehicleComponent.Get();
}

void UCirrovaVehicleWidgetComponent::HandlePossessedPawnChanged(
	APawn* /*OldPawn*/,
	APawn* /*NewPawn*/
)
{
	APlayerController* PlayerController = BoundPlayerController.Get();
	if (!IsValid(PlayerController)) { PlayerController = ResolveLocalPlayerController(); }
	if (!IsValid(PlayerController)) { return; }

	// Pawn 占据变化仅作为重新解析触发点：控制接口提供的非 Pawn 载具优先于 Pawn 回退。
	BindVehicleComponent(ResolveVehicleComponent(PlayerController));
	PushTelemetry(true);
}

void UCirrovaVehicleWidgetComponent::HandleGearShifted(const int32 OldGear, const int32 NewGear)
{
	// 换挡事件是挡位显示的最快来源，先刷新遥测再转发事件。
	PushTelemetry();

	UObject* ViewObject = VehicleView.GetObject();
	if (!IsValid(ViewObject)) { return; }

	ICirrovaVehicleViewInterface::Execute_OnGearShifted(ViewObject, OldGear, NewGear);
}

void UCirrovaVehicleWidgetComponent::HandleWheelSlipStarted(const int32 WheelIndex)
{
	if (SlippingWheelIndices.Contains(WheelIndex)) { return; }

	SlippingWheelIndices.Add(WheelIndex);
	PushTelemetry();

	UObject* ViewObject = VehicleView.GetObject();
	if (!IsValid(ViewObject)) { return; }

	ICirrovaVehicleViewInterface::Execute_OnWheelSlipChanged(ViewObject, WheelIndex, true);
}

void UCirrovaVehicleWidgetComponent::HandleWheelSlipStopped(const int32 WheelIndex)
{
	if (!SlippingWheelIndices.Remove(WheelIndex)) { return; }

	PushTelemetry();

	UObject* ViewObject = VehicleView.GetObject();
	if (!IsValid(ViewObject)) { return; }

	ICirrovaVehicleViewInterface::Execute_OnWheelSlipChanged(ViewObject, WheelIndex, false);
}

void UCirrovaVehicleWidgetComponent::HandleSuspensionBottomedOut(const int32 WheelIndex)
{
	UObject* ViewObject = VehicleView.GetObject();
	if (!IsValid(ViewObject)) { return; }

	ICirrovaVehicleViewInterface::Execute_OnSuspensionBottomedOut(ViewObject, WheelIndex);
}

void UCirrovaVehicleWidgetComponent::CreateVehicleView()
{
	APlayerController* PlayerController = ResolveLocalPlayerController();
	if (!IsValid(PlayerController))
	{
		UE_LOG(
			LogCirrova,
			Verbose,
			TEXT("[%s] 载具控件组件：未找到本地玩家控制器，跳过自动创建视图。"),
			*GetNameSafe(GetOwner())
		);
		return;
	}

	if (!IsValid(VehicleWidgetClass.Get()))
	{
		WarnOnce(bWarnedWidgetClass, TEXT("Cirrova 载具控件组件：未配置载具控件类，跳过自动创建。"));
		return;
	}

	UUserWidget* CreatedWidget = CreateWidget<UUserWidget>(PlayerController, VehicleWidgetClass);
	if (!IsValid(CreatedWidget))
	{
		WarnOnce(bWarnedWidgetClass, TEXT("Cirrova 载具控件组件：创建载具控件失败。"));
		return;
	}

	if (!CreatedWidget->Implements<UCirrovaVehicleViewInterface>())
	{
		WarnOnce(
			bWarnedWidgetInterface,
			TEXT("Cirrova 载具控件组件：载具控件类未实现 CirrovaVehicleViewInterface。")
		);
		return;
	}

	AutoCreatedWidget = CreatedWidget;
	VehicleView = CreatedWidget;
	CreatedWidget->AddToViewport(ViewZOrder);
}

void UCirrovaVehicleWidgetComponent::ObserveVehicle()
{
	APlayerController* PlayerController = ResolveLocalPlayerController();
	if (IsValid(PlayerController))
	{
		BindPlayerController(PlayerController);
		BindVehicleComponent(ResolveVehicleComponent(PlayerController));
	}

	// 即使当前没有控制器或载具也启动定时器，待本地玩家/载具就绪后自动绑定。
	StartTelemetryTimer();
	PushTelemetry(true);
}

APlayerController* UCirrovaVehicleWidgetComponent::ResolveLocalPlayerController() const
{
	if (const AHUD* HUD = Cast<AHUD>(GetOwner()); IsValid(HUD))
	{
		if (APlayerController* Controller = HUD->GetOwningPlayerController(); IsValid(Controller))
		{
			if (Controller->IsLocalController() || Controller->GetNetMode() != NM_DedicatedServer)
			{
				return Controller;
			}
		}
	}

	UWorld* World = GetWorld();
	if (!IsValid(World)) { return nullptr; }

	APlayerController* Fallback = nullptr;
	for (FConstPlayerControllerIterator It = World->GetPlayerControllerIterator(); It; ++It)
	{
		APlayerController* Controller = It->Get();
		if (!IsValid(Controller) || Controller->GetNetMode() == NM_DedicatedServer) { continue; }
		if (Controller->IsLocalController()) { return Controller; }
		if (!Fallback) { Fallback = Controller; }
	}
	if (Fallback) { return Fallback; }

	// 测试/无网络环境下的控制器可能未登记到世界控制器列表，按 Actor 遍历兜底。
	for (TActorIterator<APlayerController> It(World); It; ++It)
	{
		APlayerController* Controller = *It;
		if (!IsValid(Controller) || Controller->GetNetMode() == NM_DedicatedServer) { continue; }
		if (Controller->IsLocalController()) { return Controller; }
		if (!Fallback) { Fallback = Controller; }
	}
	return Fallback;
}

AActor* UCirrovaVehicleWidgetComponent::ResolveControlledVehicle(APlayerController* PlayerController) const
{
	if (!IsValid(PlayerController)) { return nullptr; }

	if (PlayerController->Implements<UCirrovaVehicleControlInterface>())
	{
		if (AActor* Controlled = ICirrovaVehicleControlInterface::Execute_GetControlledVehicle(PlayerController);
			IsValid(Controlled))
		{
			return Controlled;
		}
	}

	// 控制层组件实现 ICirrovaVehicleControlInterface，受控载具无需是 Pawn。
	for (UActorComponent* Component : PlayerController->GetComponents())
	{
		if (!IsValid(Component) || !Component->Implements<UCirrovaVehicleControlInterface>()) { continue; }

		if (AActor* Controlled = ICirrovaVehicleControlInterface::Execute_GetControlledVehicle(Component);
			IsValid(Controlled))
		{
			return Controlled;
		}
	}

	return nullptr;
}

UCirrovaVehicleComponent* UCirrovaVehicleWidgetComponent::ResolveVehicleComponent(
	APlayerController* PlayerController
) const
{
	if (!IsValid(PlayerController)) { return nullptr; }

	// 优先使用控制层提供的受控载具，兼容非 Pawn 载具。
	if (AActor* Controlled = ResolveControlledVehicle(PlayerController); IsValid(Controlled))
	{
		return Controlled->FindComponentByClass<UCirrovaVehicleComponent>();
	}

	// Pawn 回退：兼容直接以 Pawn 作为载具的控制方式。
	if (APawn* Pawn = PlayerController->GetPawn(); IsValid(Pawn))
	{
		return Pawn->FindComponentByClass<UCirrovaVehicleComponent>();
	}

	return nullptr;
}

void UCirrovaVehicleWidgetComponent::BindPlayerController(APlayerController* PlayerController)
{
	if (!IsValid(PlayerController))
	{
		UnbindPlayerController();
		return;
	}

	if (bPlayerControllerBound && BoundPlayerController.Get() == PlayerController) { return; }

	UnbindPlayerController();

	BoundPlayerController = PlayerController;
	PlayerController->OnPossessedPawnChanged.AddDynamic(
		this,
		&UCirrovaVehicleWidgetComponent::HandlePossessedPawnChanged
	);
	bPlayerControllerBound = true;
}

void UCirrovaVehicleWidgetComponent::UnbindPlayerController()
{
	if (bPlayerControllerBound)
	{
		if (APlayerController* PlayerController = BoundPlayerController.Get(); IsValid(PlayerController))
		{
			PlayerController->OnPossessedPawnChanged.RemoveDynamic(
				this,
				&UCirrovaVehicleWidgetComponent::HandlePossessedPawnChanged
			);
		}
	}

	bPlayerControllerBound = false;
	BoundPlayerController = nullptr;
}

void UCirrovaVehicleWidgetComponent::BindVehicleComponent(UCirrovaVehicleComponent* NewVehicleComponent)
{
	UCirrovaVehicleComponent* OldVehicleComponent = ObservedVehicleComponent.Get();
	if (!IsValid(NewVehicleComponent)) { NewVehicleComponent = nullptr; }
	if (OldVehicleComponent == NewVehicleComponent) { return; }

	UnbindVehicleComponent(OldVehicleComponent);

	ObservedVehicleComponent = NewVehicleComponent;
	SlippingWheelIndices.Reset();

	if (NewVehicleComponent)
	{
		NewVehicleComponent->OnGearShiftedEvent.AddDynamic(
			this,
			&UCirrovaVehicleWidgetComponent::HandleGearShifted
		);
		NewVehicleComponent->OnWheelSlipStartedEvent.AddDynamic(
			this,
			&UCirrovaVehicleWidgetComponent::HandleWheelSlipStarted
		);
		NewVehicleComponent->OnWheelSlipStoppedEvent.AddDynamic(
			this,
			&UCirrovaVehicleWidgetComponent::HandleWheelSlipStopped
		);
		NewVehicleComponent->OnSuspensionBottomedOutEvent.AddDynamic(
			this,
			&UCirrovaVehicleWidgetComponent::HandleSuspensionBottomedOut
		);
	}

	NotifyVehicleChanged(OldVehicleComponent, NewVehicleComponent);
}

void UCirrovaVehicleWidgetComponent::UnbindVehicleComponent(UCirrovaVehicleComponent* OldVehicleComponent)
{
	if (IsValid(OldVehicleComponent))
	{
		OldVehicleComponent->OnGearShiftedEvent.RemoveDynamic(
			this,
			&UCirrovaVehicleWidgetComponent::HandleGearShifted
		);
		OldVehicleComponent->OnWheelSlipStartedEvent.RemoveDynamic(
			this,
			&UCirrovaVehicleWidgetComponent::HandleWheelSlipStarted
		);
		OldVehicleComponent->OnWheelSlipStoppedEvent.RemoveDynamic(
			this,
			&UCirrovaVehicleWidgetComponent::HandleWheelSlipStopped
		);
		OldVehicleComponent->OnSuspensionBottomedOutEvent.RemoveDynamic(
			this,
			&UCirrovaVehicleWidgetComponent::HandleSuspensionBottomedOut
		);
	}

	if (ObservedVehicleComponent.Get() == OldVehicleComponent) { ObservedVehicleComponent = nullptr; }
}

void UCirrovaVehicleWidgetComponent::NotifyVehicleChanged(
	UCirrovaVehicleComponent* OldVehicleComponent,
	UCirrovaVehicleComponent* NewVehicleComponent
) const
{
	if (OldVehicleComponent == NewVehicleComponent) { return; }

	UObject* ViewObject = VehicleView.GetObject();
	if (!IsValid(ViewObject)) { return; }

	ICirrovaVehicleViewInterface::Execute_OnVehicleChanged(
		ViewObject,
		OldVehicleComponent,
		NewVehicleComponent
	);
}

FCirrovaVehicleTelemetry UCirrovaVehicleWidgetComponent::BuildTelemetry() const
{
	const UCirrovaVehicleComponent* VehicleComponent = ObservedVehicleComponent.Get();
	if (!IsValid(VehicleComponent))
	{
		FCirrovaVehicleTelemetry InvalidTelemetry;
		InvalidTelemetry.ResetInvalid();
		return InvalidTelemetry;
	}

	return VehicleComponent->GetVehicleTelemetry();
}

void UCirrovaVehicleWidgetComponent::PushTelemetry(const bool bForce)
{
	UObject* ViewObject = VehicleView.GetObject();
	if (!IsValid(ViewObject)) { return; }

	const FCirrovaVehicleTelemetry Telemetry = BuildTelemetry();
	if (!bForce && bHasPushedTelemetry && IsTelemetryEqual(Telemetry, LastPushedTelemetry)) { return; }

	LastPushedTelemetry = Telemetry;
	bHasPushedTelemetry = true;

	ICirrovaVehicleViewInterface::Execute_OnRefresh(ViewObject, Telemetry);
}

void UCirrovaVehicleWidgetComponent::StartTelemetryTimer()
{
	UWorld* World = GetWorld();
	if (!IsValid(World)) { return; }

	World->GetTimerManager().ClearTimer(TelemetryTimerHandle);

	const float Interval = FMath::IsFinite(TelemetryUpdateInterval)
		? FMath::Max(TelemetryUpdateInterval, MinTelemetryUpdateInterval)
		: DefaultTelemetryUpdateInterval;
	World->GetTimerManager().SetTimer(
		TelemetryTimerHandle,
		this,
		&UCirrovaVehicleWidgetComponent::UpdateTelemetry,
		Interval,
		true
	);
}

void UCirrovaVehicleWidgetComponent::StopTelemetryTimer()
{
	if (UWorld* World = GetWorld(); IsValid(World))
	{
		World->GetTimerManager().ClearTimer(TelemetryTimerHandle);
	}

	TelemetryTimerHandle.Invalidate();
}

void UCirrovaVehicleWidgetComponent::UpdateTelemetry()
{
	APlayerController* PlayerController = ResolveLocalPlayerController();
	if (!IsValid(PlayerController))
	{
		if (IsValid(ObservedVehicleComponent.Get()))
		{
			BindVehicleComponent(nullptr);
			PushTelemetry(true);
		}
		return;
	}

	BindPlayerController(PlayerController);

	UCirrovaVehicleComponent* ResolvedVehicleComponent = ResolveVehicleComponent(PlayerController);
	const bool bVehicleChanged = ResolvedVehicleComponent != ObservedVehicleComponent.Get();
	if (bVehicleChanged) { BindVehicleComponent(ResolvedVehicleComponent); }

	PushTelemetry(bVehicleChanged);
}

void UCirrovaVehicleWidgetComponent::WarnOnce(bool& bWarned, const TCHAR* Message)
{
	if (bWarned) { return; }
	bWarned = true;

	UE_LOG(LogCirrova, Warning, TEXT("[%s] %s"), *GetNameSafe(GetOwner()), Message);
}
