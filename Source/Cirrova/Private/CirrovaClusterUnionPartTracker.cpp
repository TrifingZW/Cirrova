#include "CirrovaClusterUnionPartTracker.h"

#include "CirrovaLog.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"

UCirrovaClusterUnionPartTracker::UCirrovaClusterUnionPartTracker()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
}

void UCirrovaClusterUnionPartTracker::SetClusterUnion(UClusterUnionComponent* InClusterUnion)
{
	if (ClusterUnion == InClusterUnion) { return; }
	UnbindClusterEvents();
	ClusterUnion = InClusterUnion;
	BindClusterEvents();
	MarkPartsDirty();
}

void UCirrovaClusterUnionPartTracker::SetTargetVehicle(UCirrovaVehicleComponent* InVehicle)
{
	TargetVehicle = InVehicle;
	if (TargetVehicle && bUseVehicleWheelTemplate)
	{
		const TArray<FCirrovaWheelConfig>& ActiveConfigs = TargetVehicle->GetActiveWheelConfigs();
		if (ActiveConfigs.Num() > 0) { WheelTemplate = ActiveConfigs[0]; }
	}
	MarkPartsDirty();
}

void UCirrovaClusterUnionPartTracker::MarkPartsDirty()
{
	bDirty = true;
	LastAttemptSeconds = -1.0e9;
}

void UCirrovaClusterUnionPartTracker::ResolveDefaultTargets()
{
	if (!ClusterUnion)
	{
		if (AActor* Owner = GetOwner())
		{
			if (UPrimitiveComponent* Root = Cast<UPrimitiveComponent>(Owner->GetRootComponent()))
			{
				ClusterUnion = Cast<UClusterUnionComponent>(Root);
			}
			if (!ClusterUnion)
			{
				ClusterUnion = Owner->FindComponentByClass<UClusterUnionComponent>();
			}
		}
	}
	if (!TargetVehicle)
	{
		if (AActor* Owner = GetOwner())
		{
			TargetVehicle = Owner->FindComponentByClass<UCirrovaVehicleComponent>();
		}
	}
	if (TargetVehicle && bUseVehicleWheelTemplate)
	{
		const TArray<FCirrovaWheelConfig>& ActiveConfigs = TargetVehicle->GetActiveWheelConfigs();
		if (ActiveConfigs.Num() > 0) { WheelTemplate = ActiveConfigs[0]; }
	}
}

void UCirrovaClusterUnionPartTracker::BeginPlay()
{
	Super::BeginPlay();
	ResolveDefaultTargets();
	BindClusterEvents();
	// 初始部件集合尚未提交，标记为脏以便自动/手动应用一次。
	MarkPartsDirty();
}

void UCirrovaClusterUnionPartTracker::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	UnbindClusterEvents();
	Super::EndPlay(EndPlayReason);
}

void UCirrovaClusterUnionPartTracker::BindClusterEvents()
{
	if (!ClusterUnion || BoundCluster.Get() == ClusterUnion.Get()) { return; }
	UnbindClusterEvents();
	BoundCluster = ClusterUnion;
	if (ClusterUnion)
	{
		AddedHandle = ClusterUnion->OnComponentAddedNativeEvent.AddWeakLambda(
			this,
			[this](
				UPrimitiveComponent*,
				const TArray<FClusterUnionBoneData>&,
				const TArray<FClusterUnionBoneData>& RemovedBoneIds,
				const bool bIsNew
			)
			{
				// 引擎在每次同步都会对已有子件广播“添加/修改”事件；仅新子件或骨骼移除才改变部件集合。
				if (bIsNew || RemovedBoneIds.Num() > 0)
				{
					MarkPartsDirty();
				}
			}
		);
		RemovedHandle = ClusterUnion->OnComponentRemovedNativeEvent.AddWeakLambda(
			this,
			[this](UPrimitiveComponent*, const TArray<FClusterUnionBoneData>&)
			{
				MarkPartsDirty();
			}
		);
	}
}

void UCirrovaClusterUnionPartTracker::UnbindClusterEvents()
{
	if (UClusterUnionComponent* Bound = BoundCluster.Get())
	{
		if (AddedHandle.IsValid()) { Bound->OnComponentAddedNativeEvent.Remove(AddedHandle); }
		if (RemovedHandle.IsValid()) { Bound->OnComponentRemovedNativeEvent.Remove(RemovedHandle); }
	}
	AddedHandle.Reset();
	RemovedHandle.Reset();
	BoundCluster.Reset();
}

int64 UCirrovaClusterUnionPartTracker::ResolvePartStableId(const UPrimitiveComponent* Component) const
{
	if (!Component) { return 0; }
	// 显式标签：Cirrova.PartId.<id>。
	const FString TagPrefix = TEXT("Cirrova.PartId.");
	for (const FName& Tag : Component->ComponentTags)
	{
		const FString Text = Tag.ToString();
		if (Text.StartsWith(TagPrefix))
		{
			const int64 Parsed = FCString::Atoi64(*Text.RightChop(TagPrefix.Len()));
			if (Parsed > 0) { return Parsed; }
		}
	}
	// 名称尾部数字：例如 Wheel_12 或 Wheel.12。
	const FString Name = Component->GetName();
	int32 DigitStart = Name.Len();
	while (DigitStart > 0 && FChar::IsDigit(Name[DigitStart - 1])) { --DigitStart; }
	if (DigitStart < Name.Len())
	{
		const int64 Parsed = FCString::Atoi64(*Name.Mid(DigitStart));
		if (Parsed > 0) { return Parsed; }
	}
	return 0;
}

bool UCirrovaClusterUnionPartTracker::IsWheelPart(const UPrimitiveComponent* Component) const
{
	if (!Component) { return false; }
	const FString Prefix = WheelTagPrefix.ToString();
	if (!Prefix.IsEmpty())
	{
		if (Component->GetName().StartsWith(Prefix, ESearchCase::IgnoreCase)) { return true; }
		for (const FName& Tag : Component->ComponentTags)
		{
			if (Tag.ToString().StartsWith(Prefix, ESearchCase::IgnoreCase)) { return true; }
		}
	}
	for (const FName& Tag : Component->ComponentTags)
	{
		if (Tag == FName(TEXT("Cirrova.Wheel"))) { return true; }
	}
	return false;
}

FVector UCirrovaClusterUnionPartTracker::ResolvePartMountLocation(const UPrimitiveComponent* Component) const
{
	if (!Component) { return FVector::ZeroVector; }
	const FTransform RootTransform = ClusterUnion
		? ClusterUnion->GetComponentTransform()
		: (GetOwner() ? GetOwner()->GetActorTransform() : FTransform::Identity);
	return RootTransform.InverseTransformPosition(Component->GetComponentLocation());
}

bool UCirrovaClusterUnionPartTracker::BuildPartSnapshots(
	TArray<FCirrovaPartSnapshot>& OutParts,
	FString* OutError
) const
{
	OutParts.Reset();
	if (OutError) { OutError->Reset(); }
	if (!ClusterUnion)
	{
		if (OutError) { *OutError = TEXT("未绑定 Cluster Union 组件。"); }
		return false;
	}

	int32 ChildCount = 0;
	TArray<FCirrovaPartSnapshot> Parts;
	ClusterUnion->VisitAllCurrentChildComponents([&](UPrimitiveComponent* Child)
	{
		if (!Child) { return true; }
		++ChildCount;
		if (!IsWheelPart(Child)) { return true; }

		FCirrovaPartSnapshot Part;
		Part.StableId = ResolvePartStableId(Child);
		Part.PartName = Child->GetFName();
		Part.MountLocation = ResolvePartMountLocation(Child);
		Part.bIsWheel = true;
		Part.Wheel = WheelTemplate;
		Part.Wheel.MountLocation = Part.MountLocation;
		Parts.Add(MoveTemp(Part));
		return true;
	});

	// 有子件但没有任何轮部件：不视为空快照（避免误清除载具拓扑）。
	if (ChildCount > 0 && Parts.Num() == 0)
	{
		if (OutError) { *OutError = TEXT("Cluster Union 子件未匹配任何轮部件前缀/标签。"); }
		return false;
	}
	// 集群子件遍历顺序依赖映射表；排序保证快照与轮序稳定可复现。
	Parts.Sort([](const FCirrovaPartSnapshot& A, const FCirrovaPartSnapshot& B)
	{
		if (A.StableId != B.StableId) { return A.StableId < B.StableId; }
		return A.PartName.ToString() < B.PartName.ToString();
	});
	OutParts = MoveTemp(Parts);
	return true;
}

bool UCirrovaClusterUnionPartTracker::ApplyPendingParts()
{
	if (!bDirty) { return true; }
	ResolveDefaultTargets();
	// 默认解析可能重新取得集群根；确保事件仍与当前集群绑定。
	BindClusterEvents();
	if (!ClusterUnion)
	{
		LastError = TEXT("未绑定 Cluster Union 组件。");
		return false;
	}
	if (!TargetVehicle)
	{
		LastError = TEXT("未绑定目标 Cirrova 载具组件。");
		return false;
	}
	TArray<FCirrovaPartSnapshot> Parts;
	FString BuildError;
	if (!BuildPartSnapshots(Parts, &BuildError))
	{
		LastError = BuildError;
		return false;
	}
	FString ApplyError;
	if (!TargetVehicle->TryApplyParts(Parts, ApplyError))
	{
		LastError = ApplyError;
		return false;
	}
	LastSnapshot = MoveTemp(Parts);
	LastError.Reset();
	bDirty = false;
	return true;
}

void UCirrovaClusterUnionPartTracker::TickComponent(
	const float DeltaTime,
	const ELevelTick TickType,
	FActorComponentTickFunction* ThisTickFunction
)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	if (!HasBegunPlay() || !bAutoApply || !bDirty) { return; }
	const UWorld* World = GetWorld();
	const double Now = World ? World->GetTimeSeconds() : 0.0;
	const double Interval = FMath::Max(static_cast<double>(AutoApplyIntervalSeconds), 0.0);
	if (Now - LastAttemptSeconds < Interval) { return; }
	LastAttemptSeconds = Now;
	if (!ApplyPendingParts())
	{
		// 当前无世界/目标未就绪等可恢复失败：保留脏标记，下次 Tick 重试。
		if (World && !LastError.IsEmpty())
		{
			UE_LOG(LogCirrova, Verbose, TEXT("Cirrova 部件追踪器：%s"), *LastError);
		}
	}
}
