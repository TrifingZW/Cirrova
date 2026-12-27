#pragma once

#include "CoreMinimal.h"
#include "Animation/AnimInstance.h"
#include "Animation/AnimInstanceProxy.h"
#include "Animation/AnimNodeBase.h"
#include "Animation/BoneReference.h"
#include "CirrovaVehicleAnimationData.h"
#include "CirrovaVehicleAnimation.generated.h"

class UCirrovaVehicleComponent;

/**
 * Cirrova 动画实例代理。
 *
 * PreUpdate 在动画线程拉取载具组件的线程安全骨骼动画快照；
 * AnimNode 只读取本代理快照，不跨线程访问组件数组。
 */
struct CIRROVA_API FCirrovaAnimInstanceProxy : public FAnimInstanceProxy
{
	FCirrovaAnimInstanceProxy() = default;
	explicit FCirrovaAnimInstanceProxy(UAnimInstance* InAnimInstance)
		: FAnimInstanceProxy(InAnimInstance)
	{
	}

	virtual void PreUpdate(UAnimInstance* InAnimInstance, float DeltaSeconds) override;

	const TArray<FCirrovaBoneAnimation>& GetSnapshot() const { return Snapshot; }

private:
	TArray<FCirrovaBoneAnimation> Snapshot;
};

/**
 * Cirrova 载具骨骼动画实例。
 *
 * 绑定载具组件（可在蓝图赋值或自动从拥有者查找）；代理每帧从组件拉取骨骼动画快照。
 */
UCLASS(Blueprintable, BlueprintType, ClassGroup = ("Cirrova"))
class CIRROVA_API UCirrovaAnimInstance : public UAnimInstance
{
	GENERATED_BODY()

public:
#pragma region Parameter

	// 绑定的 Cirrova 载具组件；留空时自动从拥有者查找。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadWrite,
		Category = "Cirrova载具动画",
		meta = (DisplayName = "载具组件")
	)
	TObjectPtr<UCirrovaVehicleComponent> VehicleComponent = nullptr;

#pragma endregion

#pragma region AnimInstance Interface

	virtual void NativeInitializeAnimation() override;
	virtual void NativeUpdateAnimation(float DeltaSeconds) override;

protected:
	virtual FAnimInstanceProxy* CreateAnimInstanceProxy() override;
	virtual void DestroyAnimInstanceProxy(FAnimInstanceProxy* InProxy) override;

#pragma endregion
};

/**
 * 在传入 Pose 上按骨骼名叠加 Cirrova 模块/车轮动画偏移。
 *
 * 无有效载具/快照/骨骼引用时透传源 Pose，不修改骨骼数据。
 */
USTRUCT(BlueprintInternalUseOnly)
struct CIRROVA_API FAnimNode_CirrovaVehicle : public FAnimNode_Base
{
	GENERATED_BODY()

#pragma region Parameter

	// 源姿态输入。
	UPROPERTY(
		EditAnywhere,
		BlueprintReadWrite,
		Category = Links,
		meta = (DisplayName = "源姿态")
	)
	FPoseLink SourcePose{};

#pragma endregion

#pragma region AnimNode Interface

	virtual void Initialize_AnyThread(const FAnimationInitializeContext& Context) override;
	virtual void CacheBones_AnyThread(const FAnimationCacheBonesContext& Context) override;
	virtual void Update_AnyThread(const FAnimationUpdateContext& Context) override;
	virtual void Evaluate_AnyThread(FPoseContext& Output) override;
	virtual void GatherDebugData(FNodeDebugData& DebugData) override;

#pragma endregion

private:
	void RefreshBoneCache(const FBoneContainer& RequiredBones, const TArray<FCirrovaBoneAnimation>& Snapshot);

	// 已缓存骨骼引用（与 CachedBoneNames 平行）。
	TArray<FBoneReference> CachedBones;
	TArray<FName> CachedBoneNames;
};
