#pragma once

#include "CoreMinimal.h"
#include "CirrovaEditorTypes.h"
#include "Math/Transform.h"
#include "UObject/Object.h"

#include "CirrovaInspectorProxy.generated.h"

class FCirrovaEditorController;

/** 检查器代理：把模块的安装变换暴露给原生 DetailsView 编辑，并回写控制器。 */
UCLASS(Transient)
class UCirrovaInspectorProxy : public UObject
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "__CirrovaHidden")
	FTransform LocalTransform = FTransform::Identity;

	FCirrovaEditorController* Controller = nullptr;
	ECirrovaSelectionKind SelectionKind = ECirrovaSelectionKind::None;
	int64 StableId = 0;
	bool bSyncingFromController = false;

	virtual void PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent) override;
};
