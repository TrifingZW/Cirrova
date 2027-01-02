#pragma once

#include "CoreMinimal.h"
#include "CirrovaEditorTypes.h"
#include "Math/Transform.h"
#include "UObject/Object.h"

#include "CirrovaInspectorProxy.generated.h"

class FCirrovaEditorController;

/** 细节节点级薄包装：只承载节点字段，不承载模块参数值。 */
UCLASS(Transient)
class UCirrovaInspectorProxy : public UObject
{
	GENERATED_BODY()

public:
	UPROPERTY(VisibleAnywhere, Category = "节点", meta = (DisplayName = "节点 ID"))
	int64 StableId = 0;

	UPROPERTY(EditAnywhere, Category = "节点", meta = (DisplayName = "启用"))
	bool bEnabled = true;

	UPROPERTY(EditAnywhere, Category = "节点", meta = (DisplayName = "本地变换"))
	FTransform LocalTransform = FTransform::Identity;

	FCirrovaEditorController* Controller = nullptr;
	ECirrovaSelectionKind SelectionKind = ECirrovaSelectionKind::None;
	bool bSyncingFromController = false;

	virtual void PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent) override;
};
