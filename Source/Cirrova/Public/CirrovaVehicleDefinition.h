#pragma once

#include "CoreMinimal.h"
#include "CirrovaInputContract.h"
#include "CirrovaModuleGraphDocument.h"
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
 * 保存模块图与输入契约；角色、轮、轴与驱动布局由模块图实例派生。
 * 不保存关卡 Actor 引用、组件指针、运行时转速、库存或句柄。
 */
UCLASS(BlueprintType)
class CIRROVA_API UCirrovaVehicleDefinition : public UDataAsset
{
	GENERATED_BODY()

public:
	UCirrovaVehicleDefinition();

	virtual void PostInitProperties() override;
	virtual void PostLoad() override;

	/** 模块图：模块实例子对象与连线的唯一来源。 */
	UPROPERTY(EditAnywhere, Instanced, Category = "Cirrova定义|模块")
	TObjectPtr<UCirrovaModuleGraph> ModuleGraph;

	/** 输入契约表；图中的输入源节点按通道名引用这里的条目。 */
	UPROPERTY(EditAnywhere, Category = "Cirrova定义|输入")
	TArray<FCirrovaInputContractEntry> InputContract;

#if WITH_EDITORONLY_DATA
	/** 编辑器状态；不进入快照、哈希与烘焙校验。 */
	UPROPERTY()
	FCirrovaDefinitionEditorData EditorData;
#endif

	/** 返回模块图；缺失时懒创建，保证对象始终拥有图容器。 */
	UCirrovaModuleGraph* GetModuleGraph() const;
};
