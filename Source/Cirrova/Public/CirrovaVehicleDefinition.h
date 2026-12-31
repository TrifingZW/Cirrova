#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaInputContract.h"
#include "Engine/DataAsset.h"

#include "CirrovaVehicleDefinition.generated.h"

/** 编辑器图节点位置记录。 */
USTRUCT()
struct FCirrovaEditorNodePlacement
{
	GENERATED_BODY()

	UPROPERTY()
	int64 StableId = 0;

	UPROPERTY()
	FVector2D Position = FVector2D::ZeroVector;
};

/** 编辑器图画布视图状态。 */
USTRUCT()
struct FCirrovaGraphViewState
{
	GENERATED_BODY()

	UPROPERTY()
	float Zoom = 1.0f;

	UPROPERTY()
	FVector2D Pan = FVector2D::ZeroVector;

	UPROPERTY()
	TArray<FCirrovaEditorNodePlacement> NodePlacements;

	UPROPERTY()
	bool bHasNodePlacements = false;
};

/** 定义资产的编辑器状态。 */
USTRUCT()
struct FCirrovaDefinitionEditorData
{
	GENERATED_BODY()

	UPROPERTY()
	FCirrovaGraphViewState ModuleGraph;
};

/**
 * 可保存的载具定义资产。
 *
 * 保存模块图、模块节点级覆盖与输入契约；角色、轮、轴与驱动布局由模块图派生。
 * 不保存关卡 Actor 引用、组件指针、运行时转速、库存或句柄。
 * Actor 上的组件保存资产引用与每实例角色绑定、安装源；安装位姿在应用时采样。
 */
UCLASS(BlueprintType)
class CIRROVA_API UCirrovaVehicleDefinition : public UDataAsset
{
	GENERATED_BODY()

public:
	/** 模块图文档；作为资产拓扑与接线的唯一来源。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义|模块",
		meta = (DisplayName = "模块图")
	)
	FCirrovaModuleGraphDocument ModuleGraph{};

	/** 模块节点级覆盖：按节点 StableId 覆盖定义引用、行为与表现规则。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义|模块",
		meta = (DisplayName = "模块节点覆盖")
	)
	TArray<FCirrovaModuleNodeOverride> ModuleNodeOverrides{};

	/** 输入契约表；图中的输入源节点按通道名引用这里的条目。 */
	UPROPERTY(
		EditAnywhere,
		BlueprintReadOnly,
		Category = "Cirrova定义|输入",
		meta = (DisplayName = "输入契约")
	)
	TArray<FCirrovaInputContractEntry> InputContract{};

#if WITH_EDITORONLY_DATA
	/** 编辑器状态；不进入快照、哈希与烘焙校验。 */
	UPROPERTY()
	FCirrovaDefinitionEditorData EditorData;
#endif
};
