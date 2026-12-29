#pragma once

#include "CoreMinimal.h"
#include "CirrovaRoleContract.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaControlGraph.h"
#include "CirrovaVehicleComponent.h"
#include "Engine/DataAsset.h"

#include "CirrovaVehicleDefinition.generated.h"

/** 定义预设类型。 */
UENUM(BlueprintType)
enum class ECirrovaVehiclePreset : uint8
{
	Wheeled UMETA(DisplayName = "轮式预设"),
};

/**
 * 可保存的载具定义资产。
 *
 * 保存角色表、默认提供者映射、轮式预设配置、轴配置与可选模块/控制文档；
 * 不保存关卡 Actor 引用、组件指针、运行时转速、库存或句柄。
 * Actor 上的组件保存资产引用与每实例角色绑定、安装源；安装位姿在应用时采样。
 */
UCLASS(BlueprintType)
class CIRROVA_API UCirrovaVehicleDefinition : public UDataAsset
{
	GENERATED_BODY()

public:
	/** 定义 schema 版本；当前仅支持 1。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义",
		meta = (DisplayName = "Schema 版本", ClampMin = "1")
	)
	int32 SchemaVersion = 1;

	/** 契约族标识；跨资产复用时用于兼容性诊断。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义",
		meta = (DisplayName = "契约族")
	)
	FName ContractFamily = TEXT("Cirrova.Default");

	/** 契约族版本。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义",
		meta = (DisplayName = "契约版本", ClampMin = "1")
	)
	int32 ContractVersion = 1;

	/** 拓扑预设；当前支持轮式预设。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义",
		meta = (DisplayName = "预设")
	)
	ECirrovaVehiclePreset Preset = ECirrovaVehiclePreset::Wheeled;

	/** 角色声明表。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义|角色",
		meta = (DisplayName = "角色声明")
	)
	TArray<FCirrovaRoleDeclaration> RoleDeclarations{};

	/** 资产默认提供者映射；实例可覆盖同角色项。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义|角色",
		meta = (DisplayName = "角色提供者默认映射")
	)
	TArray<FCirrovaRoleProviderBinding> RoleProviderBindings{};

	/** 轮式预设配置；MountLocation 由实例安装绑定在应用时覆盖并冻结。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义|预设",
		meta = (DisplayName = "轮配置")
	)
	TArray<FCirrovaWheelConfig> WheelConfigs{};

	/** 轴配置；空则沿用现有规则由挂点推导。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义|预设",
		meta = (DisplayName = "轴配置")
	)
	TArray<FCirrovaAxleConfig> Axles{};

	/** 驱动布局。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义|预设",
		meta = (DisplayName = "驱动布局")
	)
	ECirrovaDriveLayout DriveLayout = ECirrovaDriveLayout::AWD;

	/** 是否使用定义内模块图文档。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义|模块",
		meta = (DisplayName = "使用模块图")
	)
	bool bUseModuleGraph = false;

	/** 模块图文档；bUseModuleGraph 为 true 时作为资产拓扑的模块接线来源。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义|模块",
		meta = (DisplayName = "模块图")
	)
	FCirrovaModuleGraphDocument ModuleGraph{};

	/** 是否使用定义内控制图文档。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义|控制",
		meta = (DisplayName = "使用控制图")
	)
	bool bUseControlGraph = false;

	/** 控制图文档；bUseControlGraph 为 true 时作为资产控制逻辑来源。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义|控制",
		meta = (DisplayName = "控制图")
	)
	FCirrovaControlGraphDocument ControlGraph{};
};
