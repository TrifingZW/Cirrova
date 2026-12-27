#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "PhysicsEngine/ClusterUnionComponent.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaClusterUnionPartTracker.generated.h"

/**
 * 可选 Cluster Union 部件快照追踪器（01 §9.3）。
 *
 * 监听 UClusterUnionComponent 的部件增删事件，按名称/标签生成车轮部件快照，
 * 通过 UCirrovaVehicleComponent::TryApplyParts 提交拓扑；不参与核心仿真路径。
 */
UCLASS(ClassGroup = (Cirrova), meta = (BlueprintSpawnableComponent))
class CIRROVA_API UCirrovaClusterUnionPartTracker : public UActorComponent
{
	GENERATED_BODY()

public:
	UCirrovaClusterUnionPartTracker();

	/** 监听的 Cluster Union 组件；为空时尝试从 Owner 根组件解析。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|部件追踪")
	TObjectPtr<UClusterUnionComponent> ClusterUnion = nullptr;

	/** 提交部件快照的目标载具组件；为空时尝试从 Owner 查找。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|部件追踪")
	TObjectPtr<UCirrovaVehicleComponent> TargetVehicle = nullptr;

	/** 轮部件名称/标签前缀；例如 Wheel_0 或标签 Wheel.0。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|部件追踪")
	FName WheelTagPrefix = TEXT("Wheel");

	/** 部件模板；未启用车辆首轮模板时使用。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|部件追踪")
	FCirrovaWheelConfig WheelTemplate;

	/** 使用目标载具 WheelConfigs[0] 作为轮部件模板（否则使用 WheelTemplate）。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|部件追踪")
	bool bUseVehicleWheelTemplate = true;

	/** 自动在 Tick 应用脏快照；关闭时可手动调用 ApplyPendingParts。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|部件追踪")
	bool bAutoApply = true;

	/** 自动尝试应用的最小间隔（秒），避免失败时逐帧重建。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|部件追踪")
	float AutoApplyIntervalSeconds = 0.1f;

	/** 设置要监听的 Cluster Union 组件并重新绑定事件。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|部件追踪")
	void SetClusterUnion(UClusterUnionComponent* InClusterUnion);

	/** 设置目标载具组件。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|部件追踪")
	void SetTargetVehicle(UCirrovaVehicleComponent* InVehicle);

	/** 标记部件集合已变化，等待下一次应用。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|部件追踪")
	void MarkPartsDirty();

	/** 是否有待应用的部件变化。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova|部件追踪")
	bool IsDirty() const { return bDirty; }

	/** 按当前 Cluster Union 子件构建车轮部件快照；失败返回 false 且不修改 OutParts。 */
	bool BuildPartSnapshots(TArray<FCirrovaPartSnapshot>& OutParts, FString* OutError = nullptr) const;

	/** 构建并提交待应用快照；失败保留脏标记以待下次重试。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|部件追踪")
	bool ApplyPendingParts();

	/** 最近一次成功应用的部件数量。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova|部件追踪")
	int32 GetAppliedPartCount() const { return LastSnapshot.Num(); }

	/** 最近一次成功应用的部件快照（只读）。 */
	const TArray<FCirrovaPartSnapshot>& GetLastSnapshot() const { return LastSnapshot; }

	/** 最近一次构建/应用错误（只读）。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova|部件追踪")
	FString GetLastError() const { return LastError; }

	/** 是否已绑定 Cluster Union 子件增删事件。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova|部件追踪")
	bool IsListeningToCluster() const { return AddedHandle.IsValid() || RemovedHandle.IsValid(); }

	/** 当前已绑定的 Cluster Union 事件句柄数量（0~2）。 */
	UFUNCTION(BlueprintPure, Category = "Cirrova|部件追踪")
	int32 GetBoundClusterHandleCount() const
	{
		int32 Count = 0;
		if (AddedHandle.IsValid()) { ++Count; }
		if (RemovedHandle.IsValid()) { ++Count; }
		return Count;
	}

	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual void TickComponent(
		float DeltaTime,
		ELevelTick TickType,
		FActorComponentTickFunction* ThisTickFunction
	) override;

private:
	/** 解析部件稳定标识：优先标签 Cirrova.PartId.<id>，否则名称尾部数字。 */
	int64 ResolvePartStableId(const UPrimitiveComponent* Component) const;
	/** 名称/标签是否匹配轮部件前缀。 */
	bool IsWheelPart(const UPrimitiveComponent* Component) const;
	/** 解析轮挂点位置（Cluster Union 根本地空间，cm）。 */
	FVector ResolvePartMountLocation(const UPrimitiveComponent* Component) const;
	void BindClusterEvents();
	void UnbindClusterEvents();
	void ResolveDefaultTargets();

	TArray<FCirrovaPartSnapshot> LastSnapshot;
	FString LastError;
	FDelegateHandle AddedHandle;
	FDelegateHandle RemovedHandle;
	TWeakObjectPtr<UClusterUnionComponent> BoundCluster;
	bool bDirty = false;
	double LastAttemptSeconds = -1.0e9;
};
