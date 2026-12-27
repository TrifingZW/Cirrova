#include "CirrovaSchedulerSubsystem.h"

#include "CirrovaLog.h"
#include "CirrovaOutputRecord.h"
#include "CirrovaVehicleAsync.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaWheelFrictionConstraints.h"
#include "Chaos/PBDRigidsEvolutionGBF.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "PBDRigidsSolver.h"
#include "Engine/World.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "CanvasItem.h"
#include "DisplayDebugHelpers.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "GameFramework/HUD.h"

namespace
{
	// P0 性能基线：按需输出物理步耗时统计。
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

	/** 世界对象失效意味着其物理场景已销毁，此时释放容器不再与求解器生命周期交错。 */
	void PruneRetiredWheelConstraints()
	{
		TArray<FRetiredWheelConstraints>& Retired = RetiredWheelConstraints();
		for (int32 Index = Retired.Num() - 1; Index >= 0; --Index)
		{
			if (!Retired[Index].World.IsValid()) { Retired.RemoveAtSwap(Index); }
		}
	}
}

UCirrovaSchedulerSubsystem::~UCirrovaSchedulerSubsystem()
{
	// 正常路径下容器已在 Deinitialize 中移交延迟回收；此处仅处理未初始化即销毁的退路。
	WheelConstraints.Reset();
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
	PhysicsScene = World->GetPhysicsScene();
	if (!PhysicsScene)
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

	Super::Deinitialize();
}

bool UCirrovaSchedulerSubsystem::RegisterVehicle(
	UCirrovaVehicleComponent* Component,
	TUniquePtr<FCirrovaVehicleRuntime> Runtime
)
{
	if (!Component || !Runtime || !Runtime->Graph || !Runtime->Graph->Simulator || !AsyncCallback) { return false; }

	FRegisteredVehicle& Entry = Vehicles.AddDefaulted_GetRef();
	Entry.Component = Component;
	Entry.Runtime = MoveTemp(Runtime);
	Entry.Id = NextVehicleId++;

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
		if (Wheel.SuspensionConstraintHandle.IsValid() && PhysicsScene)
		{
			FPhysicsConstraintHandle Handle = Wheel.SuspensionConstraintHandle;
			FPhysicsCommand::ExecuteWrite(
				Handle,
				[&Handle](const FPhysicsConstraintHandle&) { FPhysicsInterface::ReleaseConstraint(Handle); }
			);
		}

		Wheel.SuspensionConstraintHandle = FPhysicsConstraintHandle();
		Wheel.SuspensionConstraint = nullptr;
		Wheel.bUseSuspensionConstraint = false;
		Wheel.GroundProxy = nullptr;
	}
}

void UCirrovaSchedulerSubsystem::ReleasePendingRuntimes()
{
	if (PendingRelease.IsEmpty()) { return; }

	// 物理线程可能仍在执行在飞帧：销毁命令入队到求解器，避免跨线程释放仿真器。
	Chaos::FPhysicsSolver* Solver = PhysicsScene ? PhysicsScene->GetSolver() : nullptr;
	if (Solver)
	{
		for (TUniquePtr<FCirrovaVehicleRuntime>& Runtime : PendingRelease)
		{
			if (!Runtime) { continue; }

			// 约束已在注销或子系统销毁时释放，此处仅销毁运行态。
			Solver->EnqueueCommandImmediate(
				[Runtime = MoveTemp(Runtime)]() mutable { Runtime.Reset(); }
			);
		}
	}
	PendingRelease.Reset();
}

void UCirrovaSchedulerSubsystem::BindEvent()
{
	if (!PhysicsScene) { return; }

	Chaos::FPhysicsSolver* Solver = PhysicsScene->GetSolver();
	if (!Solver) { return; }

	OnPhysScenePreTickHandle = PhysicsScene->OnPhysScenePreTick.AddUObject(
		this,
		&UCirrovaSchedulerSubsystem::OnPhysScenePreTick
	);
	OnPhysScenePostTickHandle = PhysicsScene->OnPhysScenePostTick.AddUObject(
		this,
		&UCirrovaSchedulerSubsystem::OnPhysScenePostTick
	);

	// 载具模拟运行在物理子步内：PreSimulate 回调同时处理接触解与力施加。
	AsyncCallback = Solver->CreateAndRegisterSimCallbackObject_External<FCirrovaAsyncCallback>();

	// 轮胎摩擦约束容器注册到求解器演化；容器不可移除，随场景存活。
	WheelConstraints = MakeUnique<FCirrovaWheelFrictionConstraints>();
	if (auto* Evolution = Solver->GetEvolution())
	{
		WheelConstraints->SetIslandManager(&Evolution->GetIslandManager());
		Evolution->AddConstraintContainer(*WheelConstraints, 0);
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
}

void UCirrovaSchedulerSubsystem::UnbindEvent()
{
	if (PhysicsScene)
	{
		PhysicsScene->OnPhysScenePreTick.Remove(OnPhysScenePreTickHandle);
		PhysicsScene->OnPhysScenePostTick.Remove(OnPhysScenePostTickHandle);
		OnPhysScenePreTickHandle.Reset();
		OnPhysScenePostTickHandle.Reset();

		if (AsyncCallback)
		{
			if (auto* Solver = PhysicsScene->GetSolver())
			{
				Solver->UnregisterAndFreeSimCallbackObject_External(AsyncCallback);
			}
		}
	}
	AsyncCallback = nullptr;
}

UCirrovaVehicleComponent* UCirrovaSchedulerSubsystem::FindComponent(int32 Id) const
{
	for (const FRegisteredVehicle& Entry : Vehicles) { if (Entry.Id == Id) { return Entry.Component.Get(); } }
	return nullptr;
}

UCirrovaSchedulerSubsystem::FRegisteredVehicle* UCirrovaSchedulerSubsystem::FindEntry(int32 Id)
{
	for (FRegisteredVehicle& Entry : Vehicles)
	{
		if (Entry.Id == Id) { return &Entry; }
	}
	return nullptr;
}

void UCirrovaSchedulerSubsystem::OnPhysScenePreTick(
	FPhysScene_Chaos* PhysScene,
	const float DeltaTime
)
{
	if (!AsyncCallback) { return; }

	FCirrovaAsyncInput* Input = AsyncCallback->GetProducerInputData_External();
	if (!Input) { return; }

	Input->Reset();
	Input->WheelConstraints = WheelConstraints.Get();
	Input->Vehicles.Reserve(Vehicles.Num());

	for (const FRegisteredVehicle& Entry : Vehicles)
	{
		UCirrovaVehicleComponent* Component = Entry.Component.Get();
		if (!Component || !Entry.Runtime) { continue; }

		FCirrovaVehicleAsyncInput& VehicleInput = Input->Vehicles.AddDefaulted_GetRef();
		VehicleInput.VehicleId = Entry.Id;
		VehicleInput.Runtime = Entry.Runtime.Get();
		// 由组件发布配对的计划与电平；注册后 GT 不再读取 Runtime->Graph。
		// DeltaTime 为 Chaos 物理预步进步长（秒）。
		Component->ProduceAsyncInput(VehicleInput, DeltaTime);
	}
}

void UCirrovaSchedulerSubsystem::OnPhysScenePostTick(FChaosScene* ChaosScene)
{
	float LatestPreSimulateMs = 0.0f;
	float LatestStepWallMs = 0.0f;
	float LatestPostSolveMs = 0.0f;
	int32 LatestVehicleCount = 0;
	bool bHasStats = false;

	if (AsyncCallback)
	{
		const float ResultsTime = PhysicsScene && PhysicsScene->GetSolver()
			? static_cast<float>(PhysicsScene->GetSolver()->GetPhysicsResultsTime_External())
			: 0.0f;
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
				if (!Component) { continue; }

				// 网络数据统计（桥计数器单调递增）：读取差值计入诊断。
				if (const FCirrovaNetworkBridge* Bridge = Component->GetNetworkBridgeForPhysicsThread())
				{
					const int32 Rejected = Bridge->SerializationRejectedCount.load();
					const int32 ApplyFailed = Bridge->ApplyFailedCount.load();
					if (Rejected > Entry->LastBridgeSerializationRejected)
					{
						NetworkSerializationErrorCount += static_cast<int64>(Rejected - Entry->LastBridgeSerializationRejected);
						Entry->LastBridgeSerializationRejected = Rejected;
					}
					if (ApplyFailed > Entry->LastBridgeApplyFailed)
					{
						Entry->LastBridgeApplyFailed = ApplyFailed;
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

	// P0 性能基线：仅在 CVar 开启时按间隔输出。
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
	if (!DisplayInfo.IsDisplayOn(FName(TEXT("Cirrova")))) { return; }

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
