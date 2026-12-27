#pragma once

#include "CoreMinimal.h"
#include "CirrovaVehicleSocket.generated.h"

/** 载具附件点：相对底盘根组件本地空间的命名插槽；同名时覆盖根组件插槽。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaVehicleSocket
{
	GENERATED_BODY()

#pragma region 插槽

	// 插槽名称。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadWrite,
		Category = "Cirrova载具Socket",
		meta = (DisplayName = "插槽名称")
	)
	FName SocketName = NAME_None;

	// 相对底盘根组件的位置（cm）。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadWrite,
		Category = "Cirrova载具Socket",
		meta = (DisplayName = "相对位置 (cm)")
	)
	FVector RelativeLocation = FVector::ZeroVector;

	// 相对底盘根组件的旋转。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadWrite,
		Category = "Cirrova载具Socket",
		meta = (DisplayName = "相对旋转")
	)
	FRotator RelativeRotation = FRotator::ZeroRotator;

#pragma endregion
};
