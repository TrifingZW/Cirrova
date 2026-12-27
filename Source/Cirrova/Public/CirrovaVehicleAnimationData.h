#pragma once

#include "CoreMinimal.h"

/**
 * 单条骨骼动画偏移（组件 GT 快照 → 动画线程只读拷贝）。
 *
 * 骨骼名来自视觉绑定；旋转/位移在骨骼本地空间叠加到传入 Pose。
 */
struct CIRROVA_API FCirrovaBoneAnimation
{
	int64 StableId = 0;
	FName BoneName = NAME_None;
	FQuat LocalRotation = FQuat::Identity;
	FVector LocalTranslation = FVector::ZeroVector;
	bool bRotate = false;
	bool bTranslate = false;
};
