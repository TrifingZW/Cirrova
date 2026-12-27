#include "CirrovaVehicleAnimation.h"

#include "CirrovaVehicleComponent.h"
#include "GameFramework/Actor.h"

void FCirrovaAnimInstanceProxy::PreUpdate(UAnimInstance* InAnimInstance, const float DeltaSeconds)
{
	FAnimInstanceProxy::PreUpdate(InAnimInstance, DeltaSeconds);
	Snapshot.Reset();
	if (InAnimInstance)
	{
		if (const UCirrovaAnimInstance* Instance = Cast<UCirrovaAnimInstance>(InAnimInstance))
		{
			if (UCirrovaVehicleComponent* Vehicle = Instance->VehicleComponent.Get())
			{
				Vehicle->GetSkeletalAnimationSnapshot(Snapshot);
			}
		}
	}
}

void UCirrovaAnimInstance::NativeInitializeAnimation()
{
	Super::NativeInitializeAnimation();
	if (!VehicleComponent)
	{
		if (const AActor* Owner = GetOwningActor())
		{
			VehicleComponent = Owner->FindComponentByClass<UCirrovaVehicleComponent>();
		}
	}
}

void UCirrovaAnimInstance::NativeUpdateAnimation(const float DeltaSeconds)
{
	Super::NativeUpdateAnimation(DeltaSeconds);
	if (!VehicleComponent)
	{
		if (const AActor* Owner = GetOwningActor())
		{
			VehicleComponent = Owner->FindComponentByClass<UCirrovaVehicleComponent>();
		}
	}
}

FAnimInstanceProxy* UCirrovaAnimInstance::CreateAnimInstanceProxy()
{
	return new FCirrovaAnimInstanceProxy(this);
}

void UCirrovaAnimInstance::DestroyAnimInstanceProxy(FAnimInstanceProxy* InProxy)
{
	delete InProxy;
}

void FAnimNode_CirrovaVehicle::Initialize_AnyThread(const FAnimationInitializeContext& Context)
{
	FAnimNode_Base::Initialize_AnyThread(Context);
	CachedBones.Reset();
	CachedBoneNames.Reset();
	SourcePose.Initialize(Context);
}

void FAnimNode_CirrovaVehicle::CacheBones_AnyThread(const FAnimationCacheBonesContext& Context)
{
	FAnimNode_Base::CacheBones_AnyThread(Context);
	SourcePose.CacheBones(Context);
}

void FAnimNode_CirrovaVehicle::Update_AnyThread(const FAnimationUpdateContext& Context)
{
	SourcePose.Update(Context);
}

void FAnimNode_CirrovaVehicle::RefreshBoneCache(
	const FBoneContainer& RequiredBones,
	const TArray<FCirrovaBoneAnimation>& Snapshot
)
{
	CachedBones.Reset();
	CachedBoneNames.Reset();
	CachedBones.Reserve(Snapshot.Num());
	CachedBoneNames.Reserve(Snapshot.Num());
	for (const FCirrovaBoneAnimation& Entry : Snapshot)
	{
		if (Entry.BoneName.IsNone()) { continue; }
		if (CachedBoneNames.Contains(Entry.BoneName)) { continue; }
		FBoneReference Bone(Entry.BoneName);
		Bone.Initialize(RequiredBones);
		if (!Bone.IsValidToEvaluate()) { continue; }
		CachedBones.Add(Bone);
		CachedBoneNames.Add(Entry.BoneName);
	}
}

void FAnimNode_CirrovaVehicle::Evaluate_AnyThread(FPoseContext& Output)
{
	SourcePose.Evaluate(Output);

	if (!Output.AnimInstanceProxy) { return; }
	const UAnimInstance* InstanceObject = Cast<UAnimInstance>(Output.AnimInstanceProxy->GetAnimInstanceObject());
	if (!InstanceObject || !InstanceObject->IsA<UCirrovaAnimInstance>()) { return; }
	const FCirrovaAnimInstanceProxy* Proxy = static_cast<const FCirrovaAnimInstanceProxy*>(Output.AnimInstanceProxy);
	const TArray<FCirrovaBoneAnimation>& Snapshot = Proxy->GetSnapshot();
	if (Snapshot.IsEmpty()) { return; }

	const FBoneContainer& RequiredBones = Output.Pose.GetBoneContainer();
	bool bCacheValid = CachedBoneNames.Num() > 0;
	if (bCacheValid)
	{
		int32 Index = 0;
		for (int32 SnapshotIndex = 0; SnapshotIndex < Snapshot.Num() && bCacheValid; ++SnapshotIndex)
		{
			if (Snapshot[SnapshotIndex].BoneName.IsNone()) { continue; }
			if (!CachedBoneNames.IsValidIndex(Index)
				|| CachedBoneNames[Index] != Snapshot[SnapshotIndex].BoneName)
			{
				bCacheValid = false;
				break;
			}
			++Index;
		}
	}
	if (!bCacheValid)
	{
		RefreshBoneCache(RequiredBones, Snapshot);
	}

	for (const FCirrovaBoneAnimation& Entry : Snapshot)
	{
		if (!Entry.bRotate && !Entry.bTranslate) { continue; }
		const int32 BoneIndex = CachedBoneNames.IndexOfByKey(Entry.BoneName);
		if (BoneIndex == INDEX_NONE || !CachedBones.IsValidIndex(BoneIndex)) { continue; }
		const FCompactPoseBoneIndex CompactIndex =
			CachedBones[BoneIndex].GetCompactPoseIndex(RequiredBones);
		if (CompactIndex.GetInt() == INDEX_NONE) { continue; }

		FTransform& BoneTransform = Output.Pose[CompactIndex];
		if (Entry.bRotate && !Entry.LocalRotation.IsIdentity())
		{
			BoneTransform.SetRotation((BoneTransform.GetRotation() * Entry.LocalRotation).GetNormalized());
		}
		if (Entry.bTranslate && !Entry.LocalTranslation.IsNearlyZero())
		{
			BoneTransform.AddToTranslation(
				BoneTransform.GetRotation().RotateVector(Entry.LocalTranslation)
			);
		}
	}
}

void FAnimNode_CirrovaVehicle::GatherDebugData(FNodeDebugData& DebugData)
{
	FString DebugLine = DebugData.GetNodeName(this);
	DebugData.AddDebugItem(DebugLine);
	SourcePose.GatherDebugData(DebugData);
}
