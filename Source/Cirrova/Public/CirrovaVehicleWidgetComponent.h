#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Engine/EngineTypes.h"
#include "UObject/ScriptInterface.h"
#include "CirrovaVehicleTelemetry.h"
#include "CirrovaVehicleViewInterface.h"
#include "CirrovaVehicleWidgetComponent.generated.h"

class APlayerController;
class APawn;
class UUserWidget;
class UCirrovaVehicleComponent;

/**
 * Cirrova 载具控件组件。
 *
 * 视图观察者组件：解析本地玩家控制器，实例化载具控件（可选）并添加到视口，
 * 观察受控载具（优先控制接口提供的载具，否则回退本地玩家 Pawn），解析其载具组件，
 * 周期推送遥测并转发换挡、车轮打滑与悬挂触底事件至 ICirrovaVehicleViewInterface。
 * 视图仅依赖接口；可关闭自动创建后由外部注入任意实现视图接口的 UObject。
 */
UCLASS(
	Blueprintable,
	BlueprintType,
	ClassGroup = ("Cirrova"),
	meta = (BlueprintSpawnableComponent, DisplayName = "Cirrova载具控件组件")
)
class CIRROVA_API UCirrovaVehicleWidgetComponent : public UActorComponent
{
	GENERATED_BODY()

public:
#pragma region Parameter

	// 自动创建视图（仅本地玩家）。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具控件组件",
		meta = (DisplayName = "自动创建视图")
	)
	bool bAutoCreateView = true;

	// 载具控件类（须实现 ICirrovaVehicleViewInterface）。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具控件组件",
		meta = (
			DisplayName = "载具控件类",
			MustImplement = "/Script/Cirrova.CirrovaVehicleViewInterface",
			EditCondition = "bAutoCreateView"
		)
	)
	TSubclassOf<UUserWidget> VehicleWidgetClass = nullptr;

	// 视图层级。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具控件组件",
		meta = (DisplayName = "视图层级")
	)
	int32 ViewZOrder = 0;

	// 遥测刷新间隔（秒）。
	UPROPERTY(
		EditDefaultsOnly,
		BlueprintReadOnly,
		Category = "Cirrova载具控件组件",
		meta = (DisplayName = "遥测刷新间隔 (s)", ClampMin = "0.01", UIMin = "0.01")
	)
	float TelemetryUpdateInterval = 0.05f;

#pragma endregion

private:
#pragma region State

	// 已绑定 Pawn 变更事件的本地玩家控制器。
	TWeakObjectPtr<APlayerController> BoundPlayerController = nullptr;

	// 当前观察的载具组件。
	TWeakObjectPtr<UCirrovaVehicleComponent> ObservedVehicleComponent = nullptr;

	// 自动创建的控件（由本组件托管并从视口移除）。
	UPROPERTY(Transient)
	TObjectPtr<UUserWidget> AutoCreatedWidget = nullptr;

	// 当前视图（自动创建或外部注入）。
	UPROPERTY(Transient)
	TScriptInterface<ICirrovaVehicleViewInterface> VehicleView{};

	// 当前处于打滑状态的车轮索引，用于事件流去重。
	TSet<int32> SlippingWheelIndices;

	// 最近一次成功推送的遥测，用于差异抑制。
	FCirrovaVehicleTelemetry LastPushedTelemetry{};
	bool bHasPushedTelemetry = false;

	// 玩家控制器 Pawn 变更事件绑定状态。
	bool bPlayerControllerBound = false;

	// 告警一次标记。
	bool bWarnedWidgetClass = false;
	bool bWarnedWidgetInterface = false;
	bool bWarnedExternalViewOverride = false;

	// 遥测刷新定时器。
	FTimerHandle TelemetryTimerHandle{};

#pragma endregion

public:
#pragma region Constructors

	UCirrovaVehicleWidgetComponent();

#pragma endregion

#pragma region ActorComponent Interface

	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

#pragma endregion

#pragma region API

	/**
	 * 设置载具视图。
	 *
	 * 用于关闭自动创建视图或自动创建未生效时外部注入；设置后立即同步当前载具并推送一次全量遥测。
	 *
	 * @param NewVehicleView 实现 ICirrovaVehicleViewInterface 的视图对象；传入空对象清除视图。
	 */
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具控件组件|API",
		meta = (DisplayName = "设置载具视图")
	)
	void SetVehicleView(const TScriptInterface<ICirrovaVehicleViewInterface>& NewVehicleView);

	/** 获取当前视图对象；尚未设置时返回 nullptr。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具控件组件|API",
		meta = (DisplayName = "获取载具视图")
	)
	UObject* GetVehicleView() const { return VehicleView.GetObject(); }

	/** 立即采集并推送一次遥测，跳过差异抑制。 */
	UFUNCTION(
		BlueprintCallable,
		Category = "Cirrova载具控件组件|API",
		meta = (DisplayName = "刷新载具遥测")
	)
	void RefreshTelemetry();

	/** 获取当前观察的载具组件；尚未绑定时返回 nullptr。 */
	UFUNCTION(
		BlueprintPure,
		Category = "Cirrova载具控件组件|API",
		meta = (DisplayName = "获取观察载具组件")
	)
	UCirrovaVehicleComponent* GetObservedVehicleComponent() const;

#pragma endregion

private:
#pragma region Callback

	/** 玩家控制器 Pawn 变更回调：重新解析并绑定载具。 */
	UFUNCTION()
	void HandlePossessedPawnChanged(APawn* OldPawn, APawn* NewPawn);

	/** 换挡回调：刷新遥测并转发至视图。 */
	UFUNCTION()
	void HandleGearShifted(int32 OldGear, int32 NewGear);

	/** 车轮开始打滑回调。 */
	UFUNCTION()
	void HandleWheelSlipStarted(int32 WheelIndex);

	/** 车轮停止打滑回调。 */
	UFUNCTION()
	void HandleWheelSlipStopped(int32 WheelIndex);

	/** 悬挂触底回调。 */
	UFUNCTION()
	void HandleSuspensionBottomedOut(int32 WheelIndex);

#pragma endregion

#pragma region Internal Function

	/** 在本地玩家侧实例化载具视图并添加到视口。 */
	void CreateVehicleView();

	/** 绑定本地玩家控制器与载具组件并启动遥测刷新。 */
	void ObserveVehicle();

	/** 解析本地玩家控制器。 */
	APlayerController* ResolveLocalPlayerController() const;

	/** 从玩家控制器上的控制接口组件解析受控载具。 */
	AActor* ResolveControlledVehicle(APlayerController* PlayerController) const;

	/** 从受控载具解析载具组件；控制接口未提供受控载具时回退到本地玩家 Pawn。 */
	UCirrovaVehicleComponent* ResolveVehicleComponent(APlayerController* PlayerController) const;

	/** 绑定玩家控制器 Pawn 变更事件。 */
	void BindPlayerController(APlayerController* PlayerController);

	/** 解绑玩家控制器 Pawn 变更事件。 */
	void UnbindPlayerController();

	/** 绑定载具组件事件并通知视图载具变更。 */
	void BindVehicleComponent(UCirrovaVehicleComponent* NewVehicleComponent);

	/** 解绑载具组件事件。 */
	void UnbindVehicleComponent(UCirrovaVehicleComponent* OldVehicleComponent);

	/** 通知视图载具已变更。 */
	void NotifyVehicleChanged(
		UCirrovaVehicleComponent* OldVehicleComponent,
		UCirrovaVehicleComponent* NewVehicleComponent
	) const;

	/** 构建当前遥测快照；无载具时返回 bValid=false 的遥测。 */
	FCirrovaVehicleTelemetry BuildTelemetry() const;

	/** 推送遥测至视图；bForce 为 true 时跳过差异抑制。 */
	void PushTelemetry(bool bForce = false);

	/** 启动遥测刷新定时器。 */
	void StartTelemetryTimer();

	/** 停止遥测刷新定时器。 */
	void StopTelemetryTimer();

	/** 定时器回调：重新解析载具并推送遥测。 */
	void UpdateTelemetry();

	/** 输出一次告警。 */
	void WarnOnce(bool& bWarned, const TCHAR* Message);

#pragma endregion
};
