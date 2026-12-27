#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "CirrovaVehicleTelemetry.h"
#include "CirrovaVehicleViewInterface.generated.h"

class AActor;
class UCirrovaVehicleComponent;

/**
 * Cirrova 载具视图接口。
 *
 * 载具视图契约：实现者接收遥测刷新、载具变更以及换挡、车轮打滑与悬挂触底事件，
 * 由控件组件通过 Execute_ 调用；实现者不限于 UUserWidget，任意 UObject 均可接入。
 */
UINTERFACE(Blueprintable, BlueprintType)
class CIRROVA_API UCirrovaVehicleViewInterface : public UInterface
{
	GENERATED_BODY()
};

/** 载具视图实现接口：接收遥测全量刷新与离散事件。 */
class CIRROVA_API ICirrovaVehicleViewInterface
{
	GENERATED_BODY()

public:
	/**
	 * 载具遥测全量刷新。
	 *
	 * @param Telemetry 当前载具遥测快照；bValid 为 false 表示当前没有可观察的载具。
	 */
	UFUNCTION(
		BlueprintNativeEvent,
		BlueprintCallable,
		Category = "Cirrova载具视图接口",
		meta = (DisplayName = "刷新载具遥测")
	)
	void OnRefresh(const FCirrovaVehicleTelemetry& Telemetry);

	/**
	 * 当前观察的载具变更。
	 *
	 * @param OldVehicle 变更前的载具组件。
	 * @param NewVehicle 变更后的载具组件；nullptr 表示当前没有载具。
	 */
	UFUNCTION(
		BlueprintNativeEvent,
		BlueprintCallable,
		Category = "Cirrova载具视图接口",
		meta = (DisplayName = "载具变更")
	)
	void OnVehicleChanged(UCirrovaVehicleComponent* OldVehicle, UCirrovaVehicleComponent* NewVehicle);

	/**
	 * 载具换挡。
	 *
	 * @param OldGear 换挡前挡位。
	 * @param NewGear 换挡后挡位：0 空挡，负值倒挡，正值前进挡。
	 */
	UFUNCTION(
		BlueprintNativeEvent,
		BlueprintCallable,
		Category = "Cirrova载具视图接口",
		meta = (DisplayName = "换挡")
	)
	void OnGearShifted(int32 OldGear, int32 NewGear);

	/**
	 * 车轮打滑状态变更。
	 *
	 * @param WheelIndex 车轮索引。
	 * @param bSlipping true 表示开始打滑，false 表示停止打滑。
	 */
	UFUNCTION(
		BlueprintNativeEvent,
		BlueprintCallable,
		Category = "Cirrova载具视图接口",
		meta = (DisplayName = "车轮打滑变更")
	)
	void OnWheelSlipChanged(int32 WheelIndex, bool bSlipping);

	/**
	 * 悬挂触底。
	 *
	 * @param WheelIndex 触底的车轮索引。
	 */
	UFUNCTION(
		BlueprintNativeEvent,
		BlueprintCallable,
		Category = "Cirrova载具视图接口",
		meta = (DisplayName = "悬挂触底")
	)
	void OnSuspensionBottomedOut(int32 WheelIndex);
};

/**
 * Cirrova 载具控制接口。
 *
 * 控制层（例如挂在本地玩家控制器上的组件）实现本接口，向视图观察者暴露当前受控载具；
 * 载具无需是 Pawn，观察者只依赖本接口而不依赖具体控制组件类型。
 */
UINTERFACE(Blueprintable, BlueprintType)
class CIRROVA_API UCirrovaVehicleControlInterface : public UInterface
{
	GENERATED_BODY()
};

/** 载具控制提供者实现接口。 */
class CIRROVA_API ICirrovaVehicleControlInterface
{
	GENERATED_BODY()

public:
	/**
	 * 获取当前受控载具。
	 *
	 * @return 当前受控载具 Actor；未控制时返回 nullptr。
	 */
	UFUNCTION(
		BlueprintNativeEvent,
		BlueprintCallable,
		Category = "Cirrova载具控制接口",
		meta = (DisplayName = "获取受控载具")
	)
	AActor* GetControlledVehicle() const;
};
