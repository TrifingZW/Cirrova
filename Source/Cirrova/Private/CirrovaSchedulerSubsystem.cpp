#include "CirrovaSchedulerSubsystem.h"

#include "CirrovaLog.h"
#include "CirrovaOutputRecord.h"
#include "CirrovaVehicleAsync.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaPhysicsAdapter.h"
#include "CirrovaVehicleStabilityConstraints.h"
#include "CirrovaWheelFrictionConstraints.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Engine/World.h"
#include "CanvasItem.h"
#include "DisplayDebugHelpers.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "GameFramework/HUD.h"

namespace
{
	// 性能统计：按需输出物理步耗时统计。
	static TAutoConsoleVariable<int32> CVarCirrovaLogPhysicsStats(
		TEXT("Cirrova.LogPhysicsStats"),
		0,
		TEXT("1 = 周期输出 Cirrova 物理步统计。"),
		ECVF_Default
	);
	static TAutoConsoleVariable<float> CVarCirrovaLogPhysicsStatsInterval(
		TEXT("Cirrova.LogPhysicsStatsInterval"),
		1.0f,
		TEXT("物理统计输出间隔（秒）。"),
		ECVF_Default
	);

	// Chaos 悬挂在低速时会把地面法线替换为世界上方（防滑机制）。该机制会掩盖轮胎摩擦，
	// Cirrova 默认关闭，悬挂沿真实悬挂轴作用；设为 1 可恢复引擎原行为用于对照。
	static TAutoConsoleVariable<int32> CVarCirrovaSuspensionSlopeAssist(
		TEXT("Cirrova.SuspensionSlopeAssist"),
		0,
		TEXT("1 = 保留 Chaos 低速斜坡防滑；0 = 使用真实悬挂轴（世界启动时读取）。"),
		ECVF_Default
	);

	/** 将 Cirrova 的斜坡防滑开关同步到 Chaos 悬挂 CVar；仅在世界启动时调用。 */
	void ApplySuspensionSlopeAssistSetting()
	{
		IConsoleVariable* SlopeThreshold = IConsoleManager::Get().FindConsoleVariable(
			TEXT("p.Chaos.Suspension.SlopeThreshold")
		);
		if (!SlopeThreshold) { return; }

		const bool bAssist = CVarCirrovaSuspensionSlopeAssist.GetValueOnGameThread() != 0;
		SlopeThreshold->Set(bAssist ? 0.707f : 1.0f, ECVF_SetByProjectSetting);
		UE_LOG(
			LogCirrova,
			Log,
			TEXT("Cirrova 调度器：Chaos 低速斜坡防滑=%s。"),
			bAssist ? TEXT("启用（对照）") : TEXT("关闭（真实悬挂轴）")
		);
	}

	/** 已脱离求解器、等待世界对象失效后释放的约束容器。 */
	struct FRetiredWheelConstraints
	{
		TWeakObjectPtr<UWorld> World;
		TUniquePtr<FCirrovaWheelFrictionConstraints> Constraints;
	};

	TArray<FRetiredWheelConstraints>& RetiredWheelConstraints()
	{
		static TArray<FRetiredWheelConstraints> Retired;
		return Retired;
	}

	/** 已脱离求解器、等待世界对象失效后释放的稳定性约束容器。 */
	struct FRetiredStabilityConstraints
	{
		TWeakObjectPtr<UWorld> World;
		TUniquePtr<FCirrovaVehicleStabilityConstraints> Constraints;
	};

	TArray<FRetiredStabilityConstraints>& RetiredStabilityConstraints()
	{
		static TArray<FRetiredStabilityConstraints> Retired;
		return Retired;
	}

	/** 世界对象失效意味着其物理场景已销毁，此时释放容器不再与求解器生命周期交错。 */
	void PruneRetiredWheelConstraints()
	{
		TArray<FRetiredWheelConstraints>& Retired = RetiredWheelConstraints();
		for (int32 Index = Retired.Num() - 1; Index >= 0; --Index)
		{
			if (!Retired[Index].World.IsValid()) { Retired.RemoveAtSwap(Index); }
		}
		TArray<FRetiredStabilityConstraints>& RetiredStability = RetiredStabilityConstraints();
		for (int32 Index = RetiredStability.Num() - 1; Index >= 0; --Index)
		{
			if (!RetiredStability[Index].World.IsValid()) { RetiredStability.RemoveAtSwap(Index); }
		}
	}
}

UCirrovaSchedulerSubsystem::~UCirrovaSchedulerSubsystem()
{
	// 正常路径下容器已在 Deinitialize 中移交延迟回收；此处仅处理未初始化即销毁的退路。
	WheelConstraints.Reset();
	StabilityConstraints.Reset();
}

void UCirrovaSchedulerSubsystem::PostInitialize()
{
	Super::PostInitialize();

	UWorld* World = GetWorld();
	if (!World || !World->IsGameWorld()) { return; }

	// 新世界启动时回收已失效世界的容器。
	PruneRetiredWheelConstraints();
	ApplySuspensionSlopeAssistSetting();

	// 编辑器预览等无物理场景的世界同样会创建本子系统，此时跳过绑定。
	PhysicsScene = FCirrovaPhysicsAdapter::GetWorldPhysicsScene(World);
	if (!PhysicsScene.IsValid())
	{
		UE_LOG(
			LogCirrova,
			Warning,
			TEXT("Cirrova 调度器：世界 %s 没有物理场景，载具模拟停用。"),
			*GetNameSafe(World)
		);
		return;
	}

	BindEvent();
	if (!bShowDebugBound)
	{
		AHUD::OnShowDebugInfo.AddUObject(this, &UCirrovaSchedulerSubsystem::OnShowDebugInfo);
		bShowDebugBound = true;
	}
}

void UCirrovaSchedulerSubsystem::Deinitialize()
{
	// 先摘除物理回调，再释放运行态，避免物理线程访问已销毁的仿真器。
	UnbindEvent();
	if (bShowDebugBound)
	{
		AHUD::OnShowDebugInfo.RemoveAll(this);
		bShowDebugBound = false;
	}

	for (FRegisteredVehicle& Entry : Vehicles)
	{
		if (!Entry.Runtime) { continue; }
		ReleaseSuspensionConstraints(*Entry.Runtime);
		PendingRelease.Add(MoveTemp(Entry.Runtime));
	}
	Vehicles.Reset();
	ReleasePendingRuntimes();

	// 物理已停止步进：摘除共享容器的图边并放弃粒子关联；
	// 容器移交延迟回收，等世界对象失效（物理场景必已销毁）后再释放。
	if (WheelConstraints)
	{
		WheelConstraints->DetachFromSolver();
		FRetiredWheelConstraints& Retired = RetiredWheelConstraints().AddDefaulted_GetRef();
		Retired.World = GetWorld();
		Retired.Constraints = MoveTemp(WheelConstraints);
	}
	if (StabilityConstraints)
	{
		StabilityConstraints->DetachFromSolver();
		FRetiredStabilityConstraints& Retired = RetiredStabilityConstraints().AddDefaulted_GetRef();
		Retired.World = GetWorld();
		Retired.Constraints = MoveTemp(StabilityConstraints);
	}

	Super::Deinitialize();
}

bool UCirrovaSchedulerSubsystem::CanRegisterVehicle(
	const UCirrovaVehicleComponent* Component,
	const FCirrovaVehicleRuntime* Runtime
) const
{
	return CanRegisterVehicleInternal(Component, Runtime, true);
}

bool UCirrovaSchedulerSubsystem::CanRegisterVehicleInternal(
	const UCirrovaVehicleComponent* Component,
	const FCirrovaVehicleRuntime* Runtime,
	const bool bAllowRegisteredComponent
) const
{
	if (!IsValid(Component) || !Runtime || !Runtime->Graph || !Runtime->Graph->Simulator || !AsyncCallback) { return false; }
	if (NextVehicleId == MAX_int32) { return false; }
	for (const FRegisteredVehicle& Existing : Vehicles)
	{
		if (Existing.Component.Get() == Component && !bAllowRegisteredComponent) { return false; }
	}
	return true;
}

bool UCirrovaSchedulerSubsystem::RegisterVehicle(
	UCirrovaVehicleComponent* Component,
	TUniquePtr<FCirrovaVehicleRuntime> Runtime,
	int32* OutVehicleId
)
{
	if (OutVehicleId) { *OutVehicleId = INDEX_NONE; }
	if (!CanRegisterVehicleInternal(Component, Runtime.Get(), false)) { return false; }

	FRegisteredVehicle& Entry = Vehicles.AddDefaulted_GetRef();
	Entry.Component = Component;
	Entry.Runtime = MoveTemp(Runtime);
	Entry.Id = NextVehicleId++;
	if (OutVehicleId) { *OutVehicleId = Entry.Id; }

	// 约束创建依赖物理对象与场景写锁，必须在游戏线程、注册成功后执行。
	Component->InitializeSuspensionConstraints(*Entry.Runtime);

	// 轮胎约束只依赖共享容器，与原生悬挂约束解耦：
	// 悬挂约束不可用或未启用时，悬挂退回射线弹簧力，轮胎仍保留求解器约束耦合。
	bool bNativeSuspension = !Entry.Runtime->Wheels.IsEmpty();
	for (const FCirrovaWheelRuntime& Wheel : Entry.Runtime->Wheels)
	{
		bNativeSuspension &= Wheel.bUseSuspensionConstraint;
	}
	Entry.Runtime->bUseTireConstraint = !Entry.Runtime->Wheels.IsEmpty()
		&& WheelConstraints.IsValid();
	UE_LOG(
		LogCirrova,
		Log,
		TEXT("Cirrova 调度器：载具 %d 的轮胎耦合为%s，悬挂为%s。"),
		Entry.Id,
		Entry.Runtime->bUseTireConstraint ? TEXT("求解器约束") : TEXT("外力回退"),
		bNativeSuspension ? TEXT("原生约束") : TEXT("射线弹簧力")
	);
	return true;
}

void UCirrovaSchedulerSubsystem::UnregisterVehicle(const UCirrovaVehicleComponent* Component)
{
	if (!Component) { return; }
	for (int32 Index = Vehicles.Num() - 1; Index >= 0; --Index)
	{
		if (Vehicles[Index].Component.Get() != Component) { continue; }

		// 先释放原生悬挂约束（游戏线程 + 场景写锁），再移交运行态销毁。
		// 运行态内保存的约束指针与标志在此处清空，在飞物理步会自动回退为弹簧力施加。
		if (Vehicles[Index].Runtime) { ReleaseSuspensionConstraints(*Vehicles[Index].Runtime); }

		PendingRelease.Add(MoveTemp(Vehicles[Index].Runtime));
		Vehicles.RemoveAtSwap(Index);
	}
}

void UCirrovaSchedulerSubsystem::ReleaseSuspensionConstraints(FCirrovaVehicleRuntime& Runtime)
{
	for (FCirrovaWheelRuntime& Wheel : Runtime.Wheels)
	{
		if (Wheel.SuspensionConstraint.IsValid() && PhysicsScene.IsValid())
		{
			FCirrovaPhysicsAdapter::ReleaseSuspensionConstraint(PhysicsScene, Wheel.SuspensionConstraint);
		}

		Wheel.SuspensionConstraint = FCirrovaSuspensionConstraintRef();
		Wheel.bUseSuspensionConstraint = false;
		Wheel.GroundProxy = nullptr;
	}
}

void UCirrovaSchedulerSubsystem::ReleasePendingRuntimes()
{
	if (PendingRelease.IsEmpty()) { return; }

	// 物理线程可能仍在执行在飞帧：销毁命令入队到求解器，避免跨线程释放仿真器。
	const FCirrovaSolverRef Solver = FCirrovaPhysicsAdapter::GetSolverFromScene(PhysicsScene);
	if (Solver.IsValid())
	{
		for (TUniquePtr<FCirrovaVehicleRuntime>& Runtime : PendingRelease)
		{
			if (!Runtime) { continue; }

			// 约束已在注销或子系统销毁时释放，此处仅销毁运行态。
			FCirrovaPhysicsAdapter::EnqueueSolverCommand(
				Solver,
				[Runtime = MoveTemp(Runtime)]() mutable { Runtime.Reset(); }
			);
		}
	}
	PendingRelease.Reset();
}

void UCirrovaSchedulerSubsystem::BindEvent()
{
	if (!PhysicsScene.IsValid()) { return; }

	const FCirrovaSolverRef Solver = FCirrovaPhysicsAdapter::GetSolverFromScene(PhysicsScene);
	if (!Solver.IsValid()) { return; }

	OnPhysScenePreTickHandle = FCirrovaPhysicsAdapter::BindPhysScenePreTick(
		PhysicsScene,
		this,
		[this](const float DeltaTime) { OnPhysScenePreTick(DeltaTime); }
	);
	OnPhysScenePostTickHandle = FCirrovaPhysicsAdapter::BindPhysScenePostTick(
		PhysicsScene,
		this,
		[this]() { OnPhysScenePostTick(); }
	);

	// 载具模拟运行在物理子步内：PreSimulate 回调同时处理接触解与力施加。
	AsyncCallback = FCirrovaPhysicsAdapter::CreateAsyncCallback(Solver);

	// 轮胎摩擦约束容器注册到求解器演化；容器不可移除，随场景存活。
	WheelConstraints = MakeUnique<FCirrovaWheelFrictionConstraints>();
	if (FCirrovaPhysicsAdapter::RegisterWheelFrictionContainer(Solver, *WheelConstraints))
	{
		UE_LOG(LogCirrova, Log, TEXT("Cirrova 调度器：轮胎摩擦约束容器已注册。"));
	}
	else
	{
		WheelConstraints.Reset();
		UE_LOG(
			LogCirrova,
			Warning,
			TEXT("Cirrova 调度器：求解器未暴露演化对象，载具轮胎回退为外力耦合。")
		);
	}

	StabilityConstraints = MakeUnique<FCirrovaVehicleStabilityConstraints>();
	if (FCirrovaPhysicsAdapter::RegisterStabilityContainer(Solver, *StabilityConstraints))
	{
		UE_LOG(LogCirrova, Log, TEXT("Cirrova 调度器：稳定性约束容器已注册。"));
	}
	else
	{
		StabilityConstraints.Reset();
		UE_LOG(
			LogCirrova,
			Warning,
			TEXT("Cirrova 调度器：求解器未暴露演化对象，稳定性约束回退引擎能力后处理。")
		);
	}
}

void UCirrovaSchedulerSubsystem::UnbindEvent()
{
	if (PhysicsScene.IsValid())
	{
		FCirrovaPhysicsAdapter::UnbindPhysScenePreTick(PhysicsScene, OnPhysScenePreTickHandle);
		FCirrovaPhysicsAdapter::UnbindPhysScenePostTick(PhysicsScene, OnPhysScenePostTickHandle);
		OnPhysScenePreTickHandle.Reset();
		OnPhysScenePostTickHandle.Reset();

		if (AsyncCallback)
		{
			const FCirrovaSolverRef Solver = FCirrovaPhysicsAdapter::GetSolverFromScene(PhysicsScene);
			if (Solver.IsValid())
			{
				FCirrovaPhysicsAdapter::UnregisterAsyncCallback(Solver, AsyncCallback);
			}
		}
	}
	AsyncCallback = nullptr;
}


UCirrovaSchedulerSubsystem::FRegisteredVehicle* UCirrovaSchedulerSubsystem::FindEntry(int32 Id)
{
	for (FRegisteredVehicle& Entry : Vehicles)
	{
		if (Entry.Id == Id) { return &Entry; }
	}
	return nullptr;
}

void UCirrovaSchedulerSubsystem::OnPhysScenePreTick(const float DeltaTime)
{
	if (!AsyncCallback) { return; }

	FCirrovaAsyncInput* Input = AsyncCallback->GetProducerInputData_External();
	if (!Input) { return; }

	Input->Reset();
	Input->WheelConstraints = WheelConstraints.Get();
	Input->StabilityConstraints = StabilityConstraints.Get();
	Input->Vehicles.Reserve(Vehicles.Num());

	// 生产者可能重入注册/注销/重建；先固化批次再逐个派发，避免遍历中被修改。
	TArray<TPair<TWeakObjectPtr<UCirrovaVehicleComponent>, int32>> VehicleSnapshot;
	VehicleSnapshot.Reserve(Vehicles.Num());
	for (const FRegisteredVehicle& Entry : Vehicles)
	{
		VehicleSnapshot.Emplace(Entry.Component, Entry.Id);
	}
	for (const TPair<TWeakObjectPtr<UCirrovaVehicleComponent>, int32>& SnapshotEntry : VehicleSnapshot)
	{
		UCirrovaVehicleComponent* Component = SnapshotEntry.Key.Get();
		if (!IsValid(Component)) { continue; }
		FRegisteredVehicle* Entry = FindEntry(SnapshotEntry.Value);
		if (!Entry || Entry->Component.Get() != Component || !Entry->Runtime) { continue; }

		FCirrovaVehicleAsyncInput& VehicleInput = Input->Vehicles.AddDefaulted_GetRef();
		VehicleInput.VehicleId = Entry->Id;
		VehicleInput.Runtime = Entry->Runtime.Get();
		// 由组件发布配对的计划与电平；注册后 GT 不再读取 Runtime->Graph。
		// DeltaTime 为 Chaos 物理预步进步长（秒）。
		Component->ProduceAsyncInput(VehicleInput, DeltaTime);
	}
}

void UCirrovaSchedulerSubsystem::OnPhysScenePostTick()
{
	float LatestPreSimulateMs = 0.0f;
	float LatestStepWallMs = 0.0f;
	float LatestPostSolveMs = 0.0f;
	int32 LatestVehicleCount = 0;
	bool bHasStats = false;

	if (AsyncCallback)
	{
		const float ResultsTime = FCirrovaPhysicsAdapter::GetPhysicsResultsTime(PhysicsScene);
		while (auto Output = AsyncCallback->PopOutputData_External())
		{
			LatestPreSimulateMs = Output->PreSimulateMs;
			LatestStepWallMs = Output->StepWallMs;
			LatestPostSolveMs = Output->PostSolveMs;
			LatestVehicleCount = Output->VehicleCount;
			bHasStats = true;

			for (const FCirrovaVehicleOutput& VehicleOutput : Output->Vehicles)
			{
				FRegisteredVehicle* Entry = FindEntry(VehicleOutput.VehicleId);
				if (!Entry) { continue; }
				UCirrovaVehicleComponent* Component = Entry->Component.Get();
				if (!IsValid(Component)) { continue; }

				// 网络序列化拒绝计数（桥计数器单调递增）：读取差值计入诊断。
				if (const FCirrovaNetworkBridge* Bridge = Component->GetNetworkBridgeForPhysicsThread())
				{
					const int32 Rejected = Bridge->SerializationRejectedCount.load();
					if (Rejected > Entry->LastBridgeSerializationRejected)
					{
						NetworkSerializationErrorCount += static_cast<int64>(Rejected - Entry->LastBridgeSerializationRejected);
						Entry->LastBridgeSerializationRejected = Rejected;
					}
					else if (Rejected < Entry->LastBridgeSerializationRejected)
					{
						// 桥计数器被替换或清零：重置差分基准，避免后续错误被漏计。
						Entry->LastBridgeSerializationRejected = Rejected;
					}
				}

				// 重演帧不向表现层/事件层提交输出，仅累计重演计数。
				if (VehicleOutput.bReplaySuppressed)
				{
					ResimulatedFrameCount += 1;
					continue;
				}

				if (Entry->bHasLatestOutput)
				{
					Entry->PreviousOutput = MoveTemp(Entry->LatestOutput);
					Entry->PreviousOutputTime = Entry->LatestOutputTime;
					Entry->bHasPreviousOutput = true;
				}
				Entry->LatestOutput = VehicleOutput;
				Entry->LatestOutputTime = VehicleOutput.InternalTime;
				Entry->bHasLatestOutput = true;

				float Alpha = 1.0f;
				if (Entry->bHasPreviousOutput)
				{
					Alpha = CirrovaOutput::ComputeInterpolationAlpha(
						Entry->PreviousOutputTime,
						Entry->LatestOutputTime,
						ResultsTime,
						VehicleOutput.StepDeltaSeconds
					);
					if (!FMath::IsFinite(Alpha)) { Alpha = 0.0f; }
				}
				Component->ConsumeAsyncOutputs(
					Entry->bHasPreviousOutput ? &Entry->PreviousOutput : nullptr,
					Entry->LatestOutput,
					Alpha
				);
			}
		}
	}

	// 性能统计：仅在 CVar 开启时按间隔输出。
	if (bHasStats)
	{
		LastStepWallMs = LatestStepWallMs;
		LastPreSimulateMs = LatestPreSimulateMs;
		LastPostSolveMs = LatestPostSolveMs;
		PeakStepWallMs = FMath::Max(PeakStepWallMs, LatestStepWallMs);
		StepWallMsSum += LatestStepWallMs;
		++StepWallMsSamples;
	}
	if (bHasStats && CVarCirrovaLogPhysicsStats.GetValueOnGameThread() != 0)
	{
		const double Now = FPlatformTime::Seconds();
		const float Interval = FMath::Max(
			CVarCirrovaLogPhysicsStatsInterval.GetValueOnGameThread(),
			0.1f
		);
		if (PhysicsStatsLastLogSeconds <= 0.0) { PhysicsStatsLastLogSeconds = Now; }
		if (Now - PhysicsStatsLastLogSeconds >= Interval)
		{
			PhysicsStatsLastLogSeconds = Now;
			UE_LOG(
				LogCirrova,
				Log,
				TEXT("Cirrova 物理统计：载具 %d，步墙钟 %.2f ms（准备 %.2f ms，收尾 %.2f ms），轮胎约束槽 %d。"),
				LatestVehicleCount,
				LatestStepWallMs,
				LatestPreSimulateMs,
				LatestPostSolveMs,
				WheelConstraints.IsValid() ? WheelConstraints->NumActiveConstraints() : 0
			);
		}
	}

	// 物理步进已结束，释放已注销载具的运行态。
	ReleasePendingRuntimes();
}

int32 UCirrovaSchedulerSubsystem::GetActiveWheelConstraintCount() const
{
	return WheelConstraints.IsValid() ? WheelConstraints->NumActiveConstraints() : 0;
}

int32 UCirrovaSchedulerSubsystem::GetActiveStabilityConstraintCount() const
{
	return StabilityConstraints.IsValid() ? StabilityConstraints->NumActiveConstraints() : 0;
}

int32 UCirrovaSchedulerSubsystem::GetTotalFullProbeCount() const
{
	int32 Total = 0;
	for (const FRegisteredVehicle& Entry : Vehicles)
	{
		if (Entry.bHasLatestOutput) { Total += Entry.LatestOutput.FullProbeCount; }
	}
	return Total;
}

int32 UCirrovaSchedulerSubsystem::GetTotalPredictionCount() const
{
	int32 Total = 0;
	for (const FRegisteredVehicle& Entry : Vehicles)
	{
		if (Entry.bHasLatestOutput) { Total += Entry.LatestOutput.PredictionCount; }
	}
	return Total;
}

int32 UCirrovaSchedulerSubsystem::GetTotalSkippedNoContactCount() const
{
	int32 Total = 0;
	for (const FRegisteredVehicle& Entry : Vehicles)
	{
		if (Entry.bHasLatestOutput) { Total += Entry.LatestOutput.SkippedNoContactCount; }
	}
	return Total;
}

int32 UCirrovaSchedulerSubsystem::GetTotalPredictionInvalidatedCount() const
{
	int32 Total = 0;
	for (const FRegisteredVehicle& Entry : Vehicles)
	{
		if (Entry.bHasLatestOutput) { Total += Entry.LatestOutput.PredictionInvalidatedCount; }
	}
	return Total;
}

int32 UCirrovaSchedulerSubsystem::GetTotalCylinderProbeFallbackCount() const
{
	int32 Total = 0;
	for (const FRegisteredVehicle& Entry : Vehicles)
	{
		if (Entry.bHasLatestOutput) { Total += Entry.LatestOutput.CylinderProbeFallbackCount; }
	}
	return Total;
}

int32 UCirrovaSchedulerSubsystem::GetTotalTirePolicyRejectedCount() const
{
	int32 Total = 0;
	for (const FRegisteredVehicle& Entry : Vehicles)
	{
		if (Entry.bHasLatestOutput) { Total += Entry.LatestOutput.TirePolicyRejectedCount; }
	}
	return Total;
}

float UCirrovaSchedulerSubsystem::GetAveragePhysicsStepMs() const
{
	return StepWallMsSamples > 0
		? static_cast<float>(StepWallMsSum / static_cast<double>(StepWallMsSamples))
		: 0.0f;
}

void UCirrovaSchedulerSubsystem::OnShowDebugInfo(
	AHUD* HUD,
	UCanvas* Canvas,
	const FDebugDisplayInfo& DisplayInfo,
	float& YL,
	float& YPos
)
{
	if (!HUD || !Canvas || HUD->GetWorld() != GetWorld()) { return; }
	static const FName CirrovaDebugCategory(TEXT("Cirrova"));
	if (!DisplayInfo.IsDisplayOn(CirrovaDebugCategory)) { return; }

	UFont* Font = GEngine ? GEngine->GetSmallFont() : nullptr;
	if (!Font) { return; }

	float Y = YPos;
	const float LineHeight = FMath::Max(static_cast<float>(YL), 12.0f);
	const auto DrawLine = [&](const FString& Text, const FLinearColor& Color)
	{
		FCanvasTextItem Item(FVector2D(6.0f, Y), FText::FromString(Text), Font, Color);
		Item.EnableShadow(FLinearColor::Black);
		Canvas->DrawItem(Item);
		Y += LineHeight;
	};

	DrawLine(
		FString::Printf(
			TEXT("Cirrova vehicles=%d wheelConstraints=%d step=%.2fms(pre %.2f / post %.2f) resim=%lld netErr=%lld"),
			Vehicles.Num(),
			GetActiveWheelConstraintCount(),
			LastStepWallMs,
			LastPreSimulateMs,
			LastPostSolveMs,
			static_cast<long long>(ResimulatedFrameCount),
			static_cast<long long>(NetworkSerializationErrorCount)
		),
		FLinearColor::White
	);

	for (const FRegisteredVehicle& Entry : Vehicles)
	{
		UCirrovaVehicleComponent* Component = Entry.Component.Get();
		if (!IsValid(Component)) { continue; }
		const FCirrovaVehicleTelemetry Telemetry = Component->GetVehicleTelemetry();
		DrawLine(
			FString::Printf(
				TEXT("V%d speed=%.1fkm/h gear=%d rpm=%.0f/%.0f torque=%.0f TCS=%.2f clutch=%.2f rev=%lld"),
				Entry.Id,
				Telemetry.SpeedKmh,
				Telemetry.Gear,
				Telemetry.EngineRPM,
				Telemetry.EngineMaxRPM,
				Telemetry.EngineTorque,
				Telemetry.TCSModulation,
				Telemetry.ClutchEngagement,
				static_cast<long long>(Telemetry.CurrentModuleRevision)
			),
			FLinearColor::White
		);

		const TArray<FCirrovaWheelState>& Wheels = Component->GetWheelStates();
		for (int32 WheelIndex = 0; WheelIndex < Wheels.Num(); ++WheelIndex)
		{
			const FCirrovaWheelState& Wheel = Wheels[WheelIndex];
			DrawLine(
				FString::Printf(
					TEXT("  W%d %s omega=%.1f sr=%.2f sa=%.1f deg load=%.0f comp=%.3f slip=%d lock=%d bottom=%d brake=%.0fNm"),
					WheelIndex,
					Wheel.bInContact ? TEXT("G") : TEXT("A"),
					Wheel.Omega,
					Wheel.SlipRatio,
					Wheel.SlipAngleDegrees,
					Wheel.NormalLoad,
					Wheel.Compression,
					Wheel.bWheelSlip ? 1 : 0,
					Wheel.bWheelLocked ? 1 : 0,
					Wheel.bSuspensionBottomedOut ? 1 : 0,
					Wheel.BrakeTorqueCapacity
				),
				FLinearColor(0.75f, 0.85f, 1.0f)
			);
		}
	}

	YPos = Y;
}
