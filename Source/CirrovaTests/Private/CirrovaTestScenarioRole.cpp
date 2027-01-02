#include "CirrovaTestScenarios.h"

#include "CirrovaBuiltInStrategies.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaVehicleDefinition.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SceneComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
#pragma region 常量与通用辅助
	constexpr int32 RoleWheelCount = 4;
	constexpr int32 AStableIdBase = 17;
	constexpr int32 BStableIdBase = 41;
	constexpr int32 AirStableIdBase = 301;
	const FVector RoleMountLocations[RoleWheelCount] = {
		FVector(140.0f, -80.0f, 0.0f),
		FVector(140.0f, 80.0f, 0.0f),
		FVector(-140.0f, -80.0f, 0.0f),
		FVector(-140.0f, 80.0f, 0.0f)
	};
	const TCHAR* DefaultRoleNames[RoleWheelCount] = {
		TEXT("FrontLeft"),
		TEXT("FrontRight"),
		TEXT("RearLeft"),
		TEXT("RearRight")
	};
	const TCHAR* ARoleNames[RoleWheelCount] = {
		TEXT("FrontLeft"),
		TEXT("Aux"),
		TEXT("RearLeft"),
		TEXT("RearRight")
	};
	const TCHAR* BRoleNames[RoleWheelCount] = {
		TEXT("FrontLeft"),
		TEXT("AuxRear"),
		TEXT("RearLeft"),
		TEXT("RearRight")
	};

	constexpr float AThrottle = 0.45f;
	constexpr float ASteering = 0.35f;
	constexpr float BThrottle = 0.65f;
	constexpr float BSteering = -0.40f;
	constexpr float A2Throttle = 0.30f;
	constexpr float A2Steering = 0.10f;
	constexpr int32 RoleDriveGear = 1;

	constexpr float T115InitialDriveSeconds = 1.2f;
	constexpr float T115FailedRebuildWaitSeconds = 0.10f;
	constexpr float T115DisableWaitSeconds = 0.15f;
	constexpr float T115SampleWaitTimeoutSeconds = 3.0f;

	constexpr float TravelTolerance = 1e-4f;
	constexpr float RestLengthTolerance = 1e-4f;

	constexpr float T116DriveSeconds = 1.8f;
	constexpr float T116Throttle = 0.60f;
	constexpr float T116Steering = 0.25f;
	constexpr float T116PositionToleranceM = 0.05f;
	constexpr float T116LinearVelocityToleranceMps = 0.05f;
	constexpr float T116EngineRpmTolerance = 5.0f;
	constexpr float T116WheelOmegaToleranceRadPerSec = 0.5f;
	constexpr float T116SuspensionToleranceM = 0.005f;
	constexpr float T116SteeringToleranceDeg = 0.05f;
	constexpr float T116WheelAngleToleranceRad = 0.05f;
	constexpr float T116MinDisplacementM = 0.1f;

	const TCHAR* RoleResultText(const ECirrovaRoleQueryResult Result)
	{
		switch (Result)
		{
		case ECirrovaRoleQueryResult::SampleValid: return TEXT("SampleValid");
		case ECirrovaRoleQueryResult::HandleResolved: return TEXT("HandleResolved");
		case ECirrovaRoleQueryResult::Unbound: return TEXT("Unbound");
		case ECirrovaRoleQueryResult::RoleNotDeclared: return TEXT("RoleNotDeclared");
		case ECirrovaRoleQueryResult::RoleInvalid: return TEXT("RoleInvalid");
		case ECirrovaRoleQueryResult::ProviderUnavailable: return TEXT("ProviderUnavailable");
		case ECirrovaRoleQueryResult::PendingSample: return TEXT("PendingSample");
		case ECirrovaRoleQueryResult::StaleHandle: return TEXT("StaleHandle");
		case ECirrovaRoleQueryResult::InvalidHandle: return TEXT("InvalidHandle");
		case ECirrovaRoleQueryResult::Unavailable: return TEXT("Unavailable");
		default: return TEXT("Unknown");
		}
	}

	bool IsFatalRoleResult(const ECirrovaRoleQueryResult Result)
	{
		return Result == ECirrovaRoleQueryResult::StaleHandle
			|| Result == ECirrovaRoleQueryResult::InvalidHandle
			|| Result == ECirrovaRoleQueryResult::ProviderUnavailable
			|| Result == ECirrovaRoleQueryResult::RoleInvalid
			|| Result == ECirrovaRoleQueryResult::RoleNotDeclared
			|| Result == ECirrovaRoleQueryResult::Unbound;
	}

	FString HandleText(const FCirrovaRoleHandle& Handle)
	{
		return FString::Printf(
			TEXT("[角色=%s 稳定标识=%lld 实例=%d 代次=%d 布局=%lld 槽位=%d]"),
			*Handle.RoleName.ToString(),
			static_cast<long long>(Handle.ProviderStableId),
			Handle.ComponentInstanceId,
			Handle.VehicleGeneration,
			static_cast<long long>(Handle.LayoutId),
			Handle.WheelSlot
		);
	}

	bool HandlesEqual(const FCirrovaRoleHandle& Left, const FCirrovaRoleHandle& Right)
	{
		return Left.RoleName == Right.RoleName
			&& Left.RoleType == Right.RoleType
			&& Left.ProviderKind == Right.ProviderKind
			&& Left.ProviderStableId == Right.ProviderStableId
			&& Left.ComponentInstanceId == Right.ComponentInstanceId
			&& Left.VehicleGeneration == Right.VehicleGeneration
			&& Left.LayoutId == Right.LayoutId
			&& Left.WheelSlot == Right.WheelSlot;
	}

	FString AddRuntimeMarker(AActor* Actor, const FName MarkerName)
	{
		if (!IsValid(Actor) || MarkerName.IsNone()) { return FString(); }
		USceneComponent* Marker = NewObject<USceneComponent>(Actor, MarkerName);
		if (!Marker) { return FString(); }
		Marker->SetMobility(EComponentMobility::Movable);
		Marker->RegisterComponent();
		if (USceneComponent* Root = Actor->GetRootComponent())
		{
			Marker->AttachToComponent(Root, FAttachmentTransformRules::KeepRelativeTransform);
		}
		return Marker->GetName();
	}

	UCirrovaVehicleDefinition* MakeRoleDefinition(
		UObject* Outer,
		const int32 WheelIdBase,
		const TCHAR* const* RoleNames,
		const bool bReverseWheelOrder)
	{
		// CreateDefaultDefinition 的轮 StableId = StableIdBase + Index + 1。
		UCirrovaVehicleDefinition* Definition =
			CirrovaTestDefinition::CreateDefaultDefinition(Outer, WheelIdBase - 1);
		if (!Definition) { return nullptr; }

		TArray<int32> WheelModuleIndices;
		for (int32 Index = 0; Index < Definition->ModuleGraph->Modules.Num(); ++Index)
		{
			FCirrovaGraphModule& Module = Definition->ModuleGraph->Modules[Index];
			if (!Module.Module || Module.Module->TypeId != FName(TEXT("Wheel"))) { continue; }
			const int32 WheelSlot = WheelModuleIndices.Num();
			Module.RoleBindings.Reset();
			FCirrovaModuleRoleBinding& Binding = Module.RoleBindings.AddDefaulted_GetRef();
			Binding.SlotName = FName(TEXT("Wheel"));
			Binding.RoleName = FName(RoleNames[FMath::Clamp(WheelSlot, 0, RoleWheelCount - 1)]);
			WheelModuleIndices.Add(Index);
		}
		if (bReverseWheelOrder && WheelModuleIndices.Num() == RoleWheelCount)
		{
			TArray<FCirrovaGraphModule> Original;
			for (const int32 Index : WheelModuleIndices)
			{
				Original.Add(Definition->ModuleGraph->Modules[Index]);
			}
			for (int32 Slot = 0; Slot < RoleWheelCount; ++Slot)
			{
				Definition->ModuleGraph->Modules[WheelModuleIndices[Slot]] =
					Original[RoleWheelCount - 1 - Slot];
			}
		}
		return Definition;
	}

	void SetRoleMounts(UCirrovaVehicleComponent& Vehicle, const TCHAR* const* RoleNames)
	{
		Vehicle.RoleMountBindings.Reset();
		for (int32 Index = 0; Index < RoleWheelCount; ++Index)
		{
			Vehicle.RoleMountBindings.Add(CirrovaTestDefinition::MakeExplicitMountBinding(
				FName(RoleNames[Index]),
				RoleMountLocations[Index]));
		}
	}

	FCirrovaTestDefinitionActorSetup MakeRoleActorSetup(
		UCirrovaVehicleDefinition* Definition,
		const TCHAR* const* RoleNames)
	{
		FCirrovaTestDefinitionActorSetup Setup;
		Setup.CustomizeComponent = [Definition, RoleNames](UCirrovaVehicleComponent& Vehicle)
		{
			Vehicle.VehicleDefinition = Definition;
			SetRoleMounts(Vehicle, RoleNames);
			Vehicle.bLogTelemetryPeriodically = false;
			Vehicle.bDrawDebug = false;
			Vehicle.bEnableAerodynamics = false;
			Vehicle.bKeepVehicleAwake = true;
			Vehicle.bNeverSleep = true;
		};
		return Setup;
	}

	ACirrovaTestDefinitionActorA* SpawnRoleActor(
		UWorld* World,
		const FTransform& Transform,
		const FCirrovaTestDefinitionActorSetup& Setup,
		TArray<TWeakObjectPtr<AActor>>* OwnedActors = nullptr)
	{
		if (!World) { return nullptr; }
		ACirrovaTestDefinitionActorA* Actor =
			World->SpawnActorDeferred<ACirrovaTestDefinitionActorA>(
				ACirrovaTestDefinitionActorA::StaticClass(),
				Transform,
				nullptr,
				nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
		if (!Actor) { return nullptr; }
		Actor->Configure(Setup);
		Actor->FinishSpawning(Transform);
		if (OwnedActors) { OwnedActors->Add(Actor); }
		return Actor;
	}
#pragma endregion

#pragma region 角色场景基类
	class FRoleScenarioBase : public FCirrovaTestScenario
	{
	protected:
		FRoleScenarioBase(const TCHAR* InName, const float InTimeoutSeconds)
			: FCirrovaTestScenario(InName, InTimeoutSeconds)
		{
		}

		int32 FindConfigIndexForStableId(
			const UCirrovaVehicleComponent* Component,
			const int64 StableId
		) const
		{
			if (!Component) { return INDEX_NONE; }
			const TArray<FCirrovaWheelConfig>& Configs = Component->GetActiveWheelConfigs();
			for (int32 Index = 0; Index < Configs.Num(); ++Index)
			{
				const FCirrovaWheelConfig& Config = Configs[Index];
				const int64 EffectiveId = Config.StableId >= 0
					? static_cast<int64>(Config.StableId)
					: static_cast<int64>(Index);
				if (EffectiveId == StableId) { return Index; }
			}
			return INDEX_NONE;
		}

		bool FindConfigRestLength(
			const UCirrovaVehicleComponent* Component,
			const int64 StableId,
			float& OutRestLength,
			int32& OutConfigIndex
		) const
		{
			OutConfigIndex = FindConfigIndexForStableId(Component, StableId);
			if (!Component || !Component->GetActiveWheelConfigs().IsValidIndex(OutConfigIndex)) { return false; }
			OutRestLength = Component->GetActiveWheelConfigs()[OutConfigIndex].SuspensionRestLength;
			return FMath::IsFinite(OutRestLength);
		}

		bool HasRoleDiagnostic(
			const UCirrovaVehicleComponent* Component,
			const FName Code,
			const FName RoleName
		) const
		{
			if (!Component) { return false; }
			for (const FCirrovaRoleDiagnostic& Diagnostic : Component->GetRoleDiagnostics())
			{
				if (Diagnostic.Code != Code) { continue; }
				if (!RoleName.IsNone() && Diagnostic.RoleName != RoleName) { continue; }
				return true;
			}
			return false;
		}

		bool ValidateRoleSampleMatchesTelemetry(
			UCirrovaVehicleComponent* Component,
			const FCirrovaRoleHandle& Handle,
			const bool bPresentation,
			const FString& Context,
			FCirrovaWheelRoleSample* OutSample = nullptr
		)
		{
			const TCHAR* ViewText = bPresentation ? TEXT("表现") : TEXT("原始");
			if (!Component)
			{
				AddFailure(FString::Printf(TEXT("%s %s：组件为空"), *Context, ViewText));
				return false;
			}

			bool bOk = true;
			const auto Check = [this, &bOk, &Context, ViewText](const bool bCondition, const FString& Detail)
			{
				if (bCondition) { return; }
				bOk = false;
				AddFailure(FString::Printf(TEXT("%s %s：%s"), *Context, ViewText, *Detail));
			};

			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult QueryResult = bPresentation
				? Component->ReadWheelRolePresentation(Handle, Sample)
				: Component->ReadWheelRoleRaw(Handle, Sample);
			Check(
				QueryResult == ECirrovaRoleQueryResult::SampleValid,
				FString::Printf(TEXT("读取状态 %s，期望 SampleValid"), RoleResultText(QueryResult))
			);
			if (QueryResult != ECirrovaRoleQueryResult::SampleValid) { return false; }

			Check(Sample.RoleName == Handle.RoleName, FString::Printf(
				TEXT("样本角色名 %s 与句柄 %s 不一致"),
				*Sample.RoleName.ToString(),
				*Handle.RoleName.ToString()));
			Check(Sample.ProviderStableId == Handle.ProviderStableId, FString::Printf(
				TEXT("样本稳定标识 %lld 与句柄 %lld 不一致"),
				static_cast<long long>(Sample.ProviderStableId),
				static_cast<long long>(Handle.ProviderStableId)));
			Check(Sample.WheelSlot == Handle.WheelSlot, FString::Printf(
				TEXT("样本槽位 %d 与句柄 %d 不一致"),
				Sample.WheelSlot,
				Handle.WheelSlot));
			Check(Sample.VehicleGeneration == Handle.VehicleGeneration, FString::Printf(
				TEXT("样本代次 %d 与句柄 %d 不一致"),
				Sample.VehicleGeneration,
				Handle.VehicleGeneration));
			Check(Sample.LayoutId == Handle.LayoutId, FString::Printf(
				TEXT("样本布局 %lld 与句柄 %lld 不一致"),
				static_cast<long long>(Sample.LayoutId),
				static_cast<long long>(Handle.LayoutId)));
			Check(Sample.bPresentation == bPresentation, FString::Printf(
				TEXT("bPresentation=%d，期望 %d"),
				Sample.bPresentation ? 1 : 0,
				bPresentation ? 1 : 0));
			Check(
				FMath::IsFinite(Sample.SampleTimeSeconds) && Sample.SampleTimeSeconds >= 0.0f,
				FString::Printf(TEXT("样本时间戳 %.6f 非法"), Sample.SampleTimeSeconds));

			const int32 SlotById = Component->FindWheelIndexByStableId(Handle.ProviderStableId);
			Check(
				SlotById != INDEX_NONE && SlotById == Handle.WheelSlot,
				FString::Printf(
					TEXT("句柄槽位 %d 与按稳定标识查得槽位 %d 不一致"),
					Handle.WheelSlot,
					SlotById));

			const TArray<FCirrovaWheelState>& WheelStates = Component->GetWheelStates();
			const TArray<FCirrovaInterpolatedWheelState>& Interpolated = Component->GetInterpolatedWheelStates();
			if (!WheelStates.IsValidIndex(Handle.WheelSlot) || !Interpolated.IsValidIndex(Handle.WheelSlot))
			{
				Check(false, FString::Printf(
					TEXT("槽位 %d 越界（原始轮态 %d，插值 %d）"),
					Handle.WheelSlot,
					WheelStates.Num(),
					Interpolated.Num()));
				return false;
			}

			float ConfigRestLength = 0.0f;
			int32 ConfigIndex = INDEX_NONE;
			const bool bHasConfigRest = FindConfigRestLength(
				Component,
				Handle.ProviderStableId,
				ConfigRestLength,
				ConfigIndex);
			Check(bHasConfigRest, FString::Printf(
				TEXT("未找到稳定标识 %lld 的有效轮配置"),
				static_cast<long long>(Handle.ProviderStableId)));
			if (!bHasConfigRest) { return false; }

			const FCirrovaInterpolatedWheelState& Interp = Interpolated[Handle.WheelSlot];
			Check(
				FMath::IsNearlyEqual(Interp.RestLength, ConfigRestLength, RestLengthTolerance),
				FString::Printf(
					TEXT("插值 RestLength %.6f 与配置自由长度 %.6f 不一致"),
					Interp.RestLength,
					ConfigRestLength));

			if (!bPresentation)
			{
				const FCirrovaWheelState& State = WheelStates[Handle.WheelSlot];
				Check(State.SteeringAngleDegrees == Sample.SteerAngleDegrees, FString::Printf(
					TEXT("转向角 %.6f != 原始遥测 %.6f"), Sample.SteerAngleDegrees, State.SteeringAngleDegrees));
				Check(State.WheelAngleRad == Sample.SpinAngleRad, FString::Printf(
					TEXT("自转角 %.6f != 原始遥测 %.6f"), Sample.SpinAngleRad, State.WheelAngleRad));
				Check(State.bInContact == Sample.bInContact, FString::Printf(
					TEXT("接地 %d != 原始遥测 %d"), Sample.bInContact ? 1 : 0, State.bInContact ? 1 : 0));
				const float ExpectedTravel = ConfigRestLength - State.SuspensionLength;
				Check(
					FMath::IsFinite(Sample.TravelM)
						&& FMath::IsNearlyEqual(Sample.TravelM, ExpectedTravel, TravelTolerance),
					FString::Printf(
						TEXT("TravelM %.6f != 自由长度 %.6f - 弹簧长度 %.6f = %.6f"),
						Sample.TravelM, ConfigRestLength, State.SuspensionLength, ExpectedTravel));
			}
			else
			{
				Check(Interp.SteeringAngleDegrees == Sample.SteerAngleDegrees, FString::Printf(
					TEXT("转向角 %.6f != 插值遥测 %.6f"), Sample.SteerAngleDegrees, Interp.SteeringAngleDegrees));
				Check(Interp.WheelAngleRad == Sample.SpinAngleRad, FString::Printf(
					TEXT("自转角 %.6f != 插值遥测 %.6f"), Sample.SpinAngleRad, Interp.WheelAngleRad));
				Check(Interp.bInContact == Sample.bInContact, FString::Printf(
					TEXT("接地 %d != 插值遥测 %d"), Sample.bInContact ? 1 : 0, Interp.bInContact ? 1 : 0));
				const float ExpectedTravel = Interp.RestLength - Interp.SuspensionLength;
				Check(
					FMath::IsFinite(Sample.TravelM)
						&& FMath::IsNearlyEqual(Sample.TravelM, ExpectedTravel, TravelTolerance),
					FString::Printf(
						TEXT("TravelM %.6f != 插值 RestLength %.6f - 弹簧长度 %.6f = %.6f"),
						Sample.TravelM, Interp.RestLength, Interp.SuspensionLength, ExpectedTravel));
			}

			if (OutSample) { *OutSample = Sample; }
			return bOk;
		}

		bool CheckObserverUnchanged(
			UCirrovaVehicleComponent* Component,
			const FCirrovaRoleHandle& BaselineHandle,
			const FString& Context
		)
		{
			if (!Component)
			{
				AddFailure(FString::Printf(TEXT("%s：观察车辆组件不存在"), *Context));
				return false;
			}

			bool bOk = true;
			FCirrovaRoleHandle Resolved;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult QueryResult = Component->ResolveWheelRole(
				BaselineHandle.RoleName,
				Resolved);
			const bool bResolvedOk = QueryResult == ECirrovaRoleQueryResult::HandleResolved
				&& HandlesEqual(Resolved, BaselineHandle);
			AddCheck(bResolvedOk, FString::Printf(
				TEXT("%s：角色解析结果 %s 或句柄身份变化，基线 %s，当前 %s"),
				*Context,
				RoleResultText(QueryResult),
				*HandleText(BaselineHandle),
				*HandleText(Resolved)));
			bOk &= bResolvedOk;

			const int32 SlotById = Component->FindWheelIndexByStableId(BaselineHandle.ProviderStableId);
			const bool bSlotOk = SlotById == BaselineHandle.WheelSlot;
			AddCheck(bSlotOk, FString::Printf(
				TEXT("%s：稳定标识 %lld 槽位变成 %d，基线槽位 %d"),
				*Context,
				static_cast<long long>(BaselineHandle.ProviderStableId),
				SlotById,
				BaselineHandle.WheelSlot));
			bOk &= bSlotOk;

			bOk &= ValidateRoleSampleMatchesTelemetry(Component, BaselineHandle, false, Context);
			bOk &= ValidateRoleSampleMatchesTelemetry(Component, BaselineHandle, true, Context);
			return bOk;
		}

		int32 RoleQueryCount = 0;
	};
#pragma endregion

#pragma region T115 只读角色契约与生命周期隔离
	class FT115RoleContractScenario final : public FRoleScenarioBase
	{
	public:
		FT115RoleContractScenario()
			: FRoleScenarioBase(TEXT("T115"), 25.0f)
		{
		}

		~FT115RoleContractScenario() override
		{
			for (const TWeakObjectPtr<AActor>& WeakActor : OwnedActors)
			{
				if (AActor* Actor = WeakActor.Get())
				{
					if (IsValid(Actor)) { Actor->Destroy(); }
				}
			}
		}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				Fail(TEXT("T115 缺少测试世界"));
				return;
			}

			GroundTransform = Harness.MakeFlatGround(Harness.GetTestOrigin(), 500.0f);
			if (!Harness.SpawnGround(GroundTransform))
			{
				Fail(TEXT("T115 地面创建失败"));
				return;
			}

			DefinitionA = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				MakeRoleDefinition(GetTransientPackage(), AStableIdBase, ARoleNames, false));
			DefinitionB = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				MakeRoleDefinition(GetTransientPackage(), BStableIdBase, BRoleNames, true));
			DefinitionAir = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				MakeRoleDefinition(GetTransientPackage(), AirStableIdBase, DefaultRoleNames, false));
			if (!DefinitionA.IsValid() || !DefinitionB.IsValid() || !DefinitionAir.IsValid())
			{
				Fail(TEXT("T115 角色定义资产创建失败"));
				return;
			}

			AVehicle = SpawnRoleActor(
				World,
				Harness.MakeVehicleOnGround(GroundTransform, 0.02f, 0.0f, 8.0f),
				MakeRoleActorSetup(DefinitionA.Get(), ARoleNames),
				&OwnedActors);
			if (!AVehicle)
			{
				Fail(TEXT("T115 A 载具创建失败"));
				return;
			}
			AComponent = AVehicle->GetVehicleComponent();
			AMarkerName = AddRuntimeMarker(AVehicle, FName(TEXT("RoleMarkerA")));

			BVehicle = SpawnRoleActor(
				World,
				Harness.MakeVehicleOnGround(GroundTransform, 0.02f, 0.0f, -8.0f),
				MakeRoleActorSetup(DefinitionB.Get(), BRoleNames),
				&OwnedActors);
			if (!BVehicle)
			{
				Fail(TEXT("T115 B 载具创建失败"));
				return;
			}
			BComponent = BVehicle->GetVehicleComponent();
			BMarkerName = AddRuntimeMarker(BVehicle, FName(TEXT("RoleMarkerB")));

			if (!AComponent || !BComponent)
			{
				Fail(TEXT("T115 A/B 组件获取失败"));
				return;
			}
			if (AComponent->GetActiveWheelConfigs().Num() != RoleWheelCount
				|| BComponent->GetActiveWheelConfigs().Num() != RoleWheelCount)
			{
				Fail(FString::Printf(
					TEXT("T115 轮配置数量异常：A=%d B=%d，期望 %d"),
					AComponent->GetActiveWheelConfigs().Num(),
					BComponent->GetActiveWheelConfigs().Num(),
					RoleWheelCount));
				return;
			}

			AVehicle->SetInputs(AThrottle, ASteering, 0.0f, RoleDriveGear);
			BVehicle->SetInputs(BThrottle, BSteering, 0.0f, RoleDriveGear);

			const bool bNamesDistinct = !AMarkerName.IsEmpty()
				&& !BMarkerName.IsEmpty()
				&& AMarkerName != BMarkerName
				&& AVehicle->GetName() != BVehicle->GetName();
			AddCheck(bNamesDistinct, TEXT("T115 A/B 装配命名未区分"));

			Phase = EPhase::Initializing;
			PhaseStartElapsed = Elapsed;
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Phase == EPhase::Finished) { return; }
			if (!IsValid(BVehicle) || !BComponent)
			{
				Fail(TEXT("T115 B 载具丢失"));
				return;
			}

			const float PhaseTime = Elapsed - PhaseStartElapsed;
			switch (Phase)
			{
			case EPhase::Initializing:
				if (!IsValid(AVehicle) || !AComponent)
				{
					Fail(TEXT("T115 A 载具丢失"));
					return;
				}
				if (AComponent->GetWheelStableId(0) == -1 || BComponent->GetWheelStableId(0) == -1)
				{
					if (PhaseTime > T115SampleWaitTimeoutSeconds)
					{
						Fail(TEXT("T115 初始物理布局未就绪"));
					}
					return;
				}
				RunInitialLayoutAndRoleChecks();
				if (IsFinished()) { return; }
				Phase = EPhase::InitialDrive;
				PhaseStartElapsed = Elapsed;
				return;

			case EPhase::InitialDrive:
				if (PhaseTime < T115InitialDriveSeconds) { return; }
				if (!IsValid(AVehicle) || !AComponent)
				{
					Fail(TEXT("T115 A 载具丢失"));
					return;
				}
				EvaluateInitialSamples();
				RunFailedRebuild();
				Phase = EPhase::FailedRebuildWait;
				PhaseStartElapsed = Elapsed;
				return;

			case EPhase::FailedRebuildWait:
				if (PhaseTime < T115FailedRebuildWaitSeconds) { return; }
				if (!IsValid(AVehicle) || !AComponent)
				{
					Fail(TEXT("T115 A 载具丢失"));
					return;
				}
				VerifyFailedRebuildPersisted();
				RunDisable();
				Phase = EPhase::DisableWait;
				PhaseStartElapsed = Elapsed;
				return;

			case EPhase::DisableWait:
				if (PhaseTime < T115DisableWaitSeconds) { return; }
				if (!IsValid(AVehicle) || !AComponent)
				{
					Fail(TEXT("T115 A 载具丢失"));
					return;
				}
				VerifyDisabledState();
				RunReEnable();
				Phase = EPhase::ReEnableWait;
				PhaseStartElapsed = Elapsed;
				return;

			case EPhase::ReEnableWait:
				if (!IsValid(AVehicle) || !AComponent)
				{
					Fail(TEXT("T115 A 载具丢失"));
					return;
				}
				if (WaitForRoleSamples(AComponent, AHandle, TEXT("T115 重新启用")))
				{
					EvaluateReEnabledSamples();
					RunReorder();
					Phase = EPhase::ReorderWait;
					PhaseStartElapsed = Elapsed;
				}
				else if (PhaseTime > T115SampleWaitTimeoutSeconds)
				{
					Fail(TEXT("T115 重新启用后等待新样本超时"));
				}
				return;

			case EPhase::ReorderWait:
				if (!IsValid(AVehicle) || !AComponent)
				{
					Fail(TEXT("T115 A 载具丢失"));
					return;
				}
				if (WaitForRoleSamples(AComponent, AHandle, TEXT("T115 重排")))
				{
					EvaluateReorderedSamples();
					RunDestroyAndRespawnA(Harness);
					Phase = EPhase::A2Wait;
					PhaseStartElapsed = Elapsed;
				}
				else if (PhaseTime > T115SampleWaitTimeoutSeconds)
				{
					Fail(TEXT("T115 重排后等待新样本超时"));
				}
				return;

			case EPhase::A2Wait:
				if (!IsValid(A2Vehicle) || !A2Component)
				{
					Fail(TEXT("T115 A2 载具丢失"));
					return;
				}
				if (WaitForRoleSamples(A2Component, A2Handle, TEXT("T115 A2")))
				{
					EvaluateA2Samples();
					SpawnAirborneVehicle(Harness);
					Phase = EPhase::AirWait;
					PhaseStartElapsed = Elapsed;
				}
				else if (PhaseTime > T115SampleWaitTimeoutSeconds)
				{
					Fail(TEXT("T115 A2 等待新样本超时"));
				}
				return;

			case EPhase::AirWait:
				if (!IsValid(AirVehicle) || !AirComponent)
				{
					Fail(TEXT("T115 高空载具丢失"));
					return;
				}
				if (WaitForRoleSamples(AirComponent, AirHandle, TEXT("T115 高空")))
				{
					EvaluateAirborneSamplesAndFinish();
				}
				else if (PhaseTime > T115SampleWaitTimeoutSeconds)
				{
					Fail(TEXT("T115 高空载具等待样本超时"));
				}
				return;

			default:
				return;
			}
		}

	private:
		enum class EPhase : uint8
		{
			Initializing,
			InitialDrive,
			FailedRebuildWait,
			DisableWait,
			ReEnableWait,
			ReorderWait,
			A2Wait,
			AirWait,
			Finished
		};

		void RunInitialLayoutAndRoleChecks()
		{
			for (int32 WheelIndex = 0; WheelIndex < RoleWheelCount; ++WheelIndex)
			{
				AddCheck(
					AComponent->GetWheelStableId(WheelIndex) == AStableIdBase + WheelIndex,
					FString::Printf(
						TEXT("T115 A 初始轮序槽位 %d 稳定标识 %d != %d"),
						WheelIndex,
						AComponent->GetWheelStableId(WheelIndex),
						AStableIdBase + WheelIndex));
				AddCheck(
					BComponent->GetWheelStableId(WheelIndex) == BStableIdBase + (RoleWheelCount - 1 - WheelIndex),
					FString::Printf(
						TEXT("T115 B 初始反转轮序槽位 %d 稳定标识 %d != %d"),
						WheelIndex,
						BComponent->GetWheelStableId(WheelIndex),
						BStableIdBase + (RoleWheelCount - 1 - WheelIndex)));
			}
			CheckInitialRoleSemantics();
		}

		void CheckInitialRoleSemantics()
		{
			FCirrovaRoleHandle TempHandle;
			++RoleQueryCount;
			ECirrovaRoleQueryResult ResolveResult = AComponent->ResolveWheelRole(
				FName(TEXT("MissingRole")), TempHandle);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::RoleNotDeclared,
				FString::Printf(TEXT("T115 未声明角色返回 %s，期望 RoleNotDeclared"), RoleResultText(ResolveResult)));

			++RoleQueryCount;
			ResolveResult = AComponent->ResolveWheelRole(FName(TEXT("Spare")), TempHandle);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::RoleNotDeclared,
				FString::Printf(TEXT("T115 A 的 Spare 返回 %s，期望 RoleNotDeclared"), RoleResultText(ResolveResult)));

			FCirrovaWheelRoleSample TempSample;
			FCirrovaRoleHandle DefaultHandle;
			++RoleQueryCount;
			ECirrovaRoleQueryResult ReadResult = AComponent->ReadWheelRoleRaw(DefaultHandle, TempSample);
			AddCheck(
				ReadResult == ECirrovaRoleQueryResult::InvalidHandle,
				FString::Printf(TEXT("T115 默认句柄原始读取返回 %s，期望 InvalidHandle"), RoleResultText(ReadResult)));
			++RoleQueryCount;
			ReadResult = AComponent->ReadWheelRolePresentation(DefaultHandle, TempSample);
			AddCheck(
				ReadResult == ECirrovaRoleQueryResult::InvalidHandle,
				FString::Printf(TEXT("T115 默认句柄表现读取返回 %s，期望 InvalidHandle"), RoleResultText(ReadResult)));

			++RoleQueryCount;
			const ECirrovaRoleQueryResult AResolve = AComponent->ResolveWheelRole(FName(TEXT("FrontLeft")), AHandle);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult BResolve = BComponent->ResolveWheelRole(FName(TEXT("FrontLeft")), BHandle);
			AddCheck(
				AResolve == ECirrovaRoleQueryResult::HandleResolved,
				FString::Printf(TEXT("T115 A FrontLeft 解析返回 %s"), RoleResultText(AResolve)));
			AddCheck(
				BResolve == ECirrovaRoleQueryResult::HandleResolved,
				FString::Printf(TEXT("T115 B FrontLeft 解析返回 %s"), RoleResultText(BResolve)));
			if (AResolve != ECirrovaRoleQueryResult::HandleResolved
				|| BResolve != ECirrovaRoleQueryResult::HandleResolved)
			{
				Fail(TEXT("T115 初始 FrontLeft 句柄解析失败"));
				return;
			}

			AddCheck(AHandle.ProviderStableId == AStableIdBase, FString::Printf(
				TEXT("T115 A FrontLeft 稳定标识 %lld != %d"),
				static_cast<long long>(AHandle.ProviderStableId), AStableIdBase));
			AddCheck(BHandle.ProviderStableId == BStableIdBase, FString::Printf(
				TEXT("T115 B FrontLeft 稳定标识 %lld != %d"),
				static_cast<long long>(BHandle.ProviderStableId), BStableIdBase));
			AddCheck(AHandle.ComponentInstanceId != BHandle.ComponentInstanceId, TEXT("T115 A/B 句柄组件实例 ID 相同"));
			AddCheck(AHandle.WheelSlot != BHandle.WheelSlot, FString::Printf(
				TEXT("T115 A/B FrontLeft 槽位应因轮序不同而不同，实际均为 %d"), AHandle.WheelSlot));

			InitialAHandle = AHandle;
			BInitialHandle = BHandle;
			InitialASlot = AHandle.WheelSlot;

			// 有效角色绑定均来自模块图派生的资产默认绑定；模块稳定 ID 即提供者 ID。
			FCirrovaEffectiveRoleBinding Effective;
			AddCheck(
				AComponent->TryGetEffectiveRoleBinding(FName(TEXT("FrontLeft")), Effective)
					&& Effective.Source == ECirrovaBindingSource::AssetDefault
					&& Effective.RoleType == ECirrovaRoleType::Wheel
					&& Effective.Binding.ProviderKind == ECirrovaRoleProviderKind::Wheel
					&& Effective.Binding.StableId == AStableIdBase,
				TEXT("T115 A FrontLeft 有效绑定不是模块派生资产默认"));
			AddCheck(
				BComponent->TryGetEffectiveRoleBinding(FName(TEXT("AuxRear")), Effective)
					&& Effective.Binding.StableId == BStableIdBase + 1,
				TEXT("T115 B AuxRear 有效绑定不符"));
			const auto FindEngineNodeId = [](const UCirrovaVehicleDefinition* Definition) -> int64
			{
				if (!Definition || !Definition->ModuleGraph) { return 0; }
				for (const FCirrovaGraphModule& Node : Definition->ModuleGraph->Modules)
				{
					if (Node.Module
						&& (Node.Module->TypeId == FName(TEXT("Engine")) || Node.Module->TypeId == FName(TEXT("Motor"))))
					{
						return Node.StableId;
					}
				}
				return 0;
			};
			AddCheck(
				BComponent->TryGetEffectiveRoleBinding(FName(TEXT("Engine")), Effective)
					&& Effective.RoleType == ECirrovaRoleType::Engine
					&& Effective.Binding.ProviderKind == ECirrovaRoleProviderKind::Module
					&& Effective.Binding.StableId == FindEngineNodeId(DefinitionB.Get()),
				TEXT("T115 B Engine 模块角色绑定不符"));

			// 冻结的安装位姿来自按角色名绑定的显式安装绑定。
			FTransform PoseA;
			FTransform PoseB;
			AddCheck(
				AComponent->TryGetResolvedRoleMountPose(FName(TEXT("FrontLeft")), PoseA)
					&& FVector::Dist(PoseA.GetLocation(), RoleMountLocations[0]) <= 0.05f,
				TEXT("T115 A FrontLeft 解析安装位姿不符"));
			AddCheck(
				BComponent->TryGetResolvedRoleMountPose(FName(TEXT("FrontLeft")), PoseB)
					&& FVector::Dist(PoseB.GetLocation(), RoleMountLocations[0]) <= 0.05f,
				TEXT("T115 B FrontLeft 解析安装位姿不符"));

			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult AImmediate = AComponent->ReadWheelRoleRaw(AHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult BImmediate = BComponent->ReadWheelRoleRaw(BHandle, Sample);
			AddCheck(
				AImmediate == ECirrovaRoleQueryResult::PendingSample
					|| AImmediate == ECirrovaRoleQueryResult::SampleValid,
				FString::Printf(TEXT("T115 A 初始立即读取返回 %s"), RoleResultText(AImmediate)));
			AddCheck(
				BImmediate == ECirrovaRoleQueryResult::PendingSample
					|| BImmediate == ECirrovaRoleQueryResult::SampleValid,
				FString::Printf(TEXT("T115 B 初始立即读取返回 %s"), RoleResultText(BImmediate)));
			AddMetric(TEXT("t115_initial_a_slot"), AHandle.WheelSlot);
			AddMetric(TEXT("t115_initial_b_slot"), BHandle.WheelSlot);
		}

		void EvaluateInitialSamples()
		{
			FCirrovaWheelRoleSample ARaw;
			FCirrovaWheelRoleSample AShow;
			FCirrovaWheelRoleSample BRaw;
			FCirrovaWheelRoleSample BShow;
			const bool bAOk = ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, false, TEXT("T115 A FrontLeft 初始"), &ARaw)
				& ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, true, TEXT("T115 A FrontLeft 初始"), &AShow);
			const bool bBOk = ValidateRoleSampleMatchesTelemetry(
				BComponent, BHandle, false, TEXT("T115 B FrontLeft 初始"), &BRaw)
				& ValidateRoleSampleMatchesTelemetry(
				BComponent, BHandle, true, TEXT("T115 B FrontLeft 初始"), &BShow);
			AddCheck(bAOk && bBOk, TEXT("T115 初始样本与遥测不一致"));

			AddCheck(
				FMath::Abs(ARaw.SteerAngleDegrees) > 0.2f,
				FString::Printf(TEXT("T115 A 初始转向角读数过小：%.6f"), ARaw.SteerAngleDegrees));
			AddCheck(
				FMath::Abs(BRaw.SteerAngleDegrees) > 0.2f,
				FString::Printf(TEXT("T115 B 初始转向角读数过小：%.6f"), BRaw.SteerAngleDegrees));
			AddCheck(
				FMath::Abs(ARaw.SpinAngleRad) > 0.05f,
				FString::Printf(TEXT("T115 A 初始自转角读数过小：%.6f"), ARaw.SpinAngleRad));
			AddCheck(
				FMath::Abs(BRaw.SpinAngleRad) > 0.05f,
				FString::Printf(TEXT("T115 B 初始自转角读数过小：%.6f"), BRaw.SpinAngleRad));

			// 读取任意角色字段（模块角色返回 PendingSample 或有效样本）。
			FCirrovaRoleFieldSample TravelSample;
			AddCheck(
				AComponent->ReadRoleField(FName(TEXT("FrontLeft")), FName(TEXT("Travel")), TravelSample)
						== ECirrovaRoleQueryResult::SampleValid
					&& TravelSample.RoleName == FName(TEXT("FrontLeft"))
					&& TravelSample.FieldName == FName(TEXT("Travel"))
					&& FMath::IsFinite(TravelSample.FloatValue),
				TEXT("T115 FrontLeft Travel 字段读取失败"));
			FCirrovaRoleFieldSample EngineSample;
			const ECirrovaRoleQueryResult EngineResult =
				AComponent->ReadRoleField(FName(TEXT("Engine")), FName(TEXT("OmegaRadPerSec")), EngineSample);
			AddCheck(
				EngineResult == ECirrovaRoleQueryResult::PendingSample
					|| EngineResult == ECirrovaRoleQueryResult::SampleValid,
				FString::Printf(TEXT("T115 Engine 模块角色字段读取返回非法状态 %d"),
					static_cast<int32>(EngineResult)));

			// 交叉使用：A 句柄在 B 组件上读取必须识别为其他组件实例。
			FCirrovaWheelRoleSample CrossSample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult CrossRaw = BComponent->ReadWheelRoleRaw(AHandle, CrossSample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult CrossPres = BComponent->ReadWheelRolePresentation(AHandle, CrossSample);
			AddCheck(
				CrossRaw == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(TEXT("T115 A 句柄在 B 原始读取返回 %s，期望 StaleHandle"), RoleResultText(CrossRaw)));
			AddCheck(
				CrossPres == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(TEXT("T115 A 句柄在 B 表现读取返回 %s，期望 StaleHandle"), RoleResultText(CrossPres)));

			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 初始阶段 B"));
			AddMetric(TEXT("t115_a_raw_steer_deg"), ARaw.SteerAngleDegrees);
			AddMetric(TEXT("t115_b_raw_steer_deg"), BRaw.SteerAngleDegrees);
		}

		FCirrovaGraphModule* FindWheelModule(UCirrovaVehicleDefinition* Definition, const int64 StableId)
		{
			if (!Definition) { return nullptr; }
			return Definition->ModuleGraph->Modules.FindByPredicate(
				[StableId](const FCirrovaGraphModule& Module)
				{
					return Module.StableId == StableId && Module.Module && Module.Module->TypeId == FName(TEXT("Wheel"));
				});
		}

		void RunFailedRebuild()
		{
			const int32 ConfigIndex = FindConfigIndexForStableId(AComponent, AStableIdBase);
			UCirrovaVehicleDefinition* ActiveDefinition = AComponent->GetActiveVehicleDefinition();
			FCirrovaGraphModule* WheelModule = FindWheelModule(ActiveDefinition, AStableIdBase);
			if (!ActiveDefinition || !AComponent->GetActiveWheelConfigs().IsValidIndex(ConfigIndex) || !WheelModule)
			{
				AddFailure(TEXT("T115 失败重建：未找到 StableId 17 的轮模块"));
				return;
			}

			FCirrovaWheelRoleSample BeforeSample;
			ValidateRoleSampleMatchesTelemetry(AComponent, AHandle, false, TEXT("T115 失败重建前 A"), &BeforeSample);

			UWheelPhysicsStrategy* WheelStrategy = WheelModule->Module
				? Cast<UWheelPhysicsStrategy>(WheelModule->Module->GetPhysics()) : nullptr;
			const float SavedRadiusM = WheelStrategy ? WheelStrategy->RadiusM : 0.35f;
			if (WheelStrategy) { WheelStrategy->RadiusM = -1.0f; }
			TArray<FCirrovaDefinitionDiagnostic> RebuildDiags;
			FString Error;
			const bool bRebuilt = AComponent->TryApplyVehicleDefinition(ActiveDefinition, RebuildDiags);
			for (const FCirrovaDefinitionDiagnostic& Diagnostic : RebuildDiags)
			{
				if (Diagnostic.IsError()) { Error = Diagnostic.Message; break; }
			}
			if (WheelStrategy) { WheelStrategy->RadiusM = SavedRadiusM; }

			AddCheck(!bRebuilt, TEXT("T115 非法模块参数重建不应成功"));
			AddCheck(!Error.IsEmpty(), TEXT("T115 失败重建未返回错误文本"));

			FCirrovaWheelRoleSample AfterSample;
			const bool bRawOk = ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, false, TEXT("T115 失败重建后 A 旧句柄"), &AfterSample);
			const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, true, TEXT("T115 失败重建后 A 旧句柄"));
			AddCheck(bRawOk && bPresOk, TEXT("T115 失败重建后旧句柄应保持有效"));
			AddCheck(
				ComponentHasActiveDefinition(AComponent, ActiveDefinition),
				TEXT("T115 失败重建后资产模式丢失"));
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 失败重建后 B"));
		}

		static bool ComponentHasActiveDefinition(
			const UCirrovaVehicleComponent* Component,
			const UCirrovaVehicleDefinition* Definition)
		{
			return Component
				&& Component->HasActiveVehicleDefinition()
				&& Component->GetActiveVehicleDefinition() == Definition;
		}

		void VerifyFailedRebuildPersisted()
		{
			ValidateRoleSampleMatchesTelemetry(AComponent, AHandle, false, TEXT("T115 失败重建等待后 A"));
			ValidateRoleSampleMatchesTelemetry(AComponent, AHandle, true, TEXT("T115 失败重建等待后 A"));
			FCirrovaRoleHandle Resolved;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult QueryResult = AComponent->ResolveWheelRole(FName(TEXT("FrontLeft")), Resolved);
			AddCheck(
				QueryResult == ECirrovaRoleQueryResult::HandleResolved && HandlesEqual(Resolved, AHandle),
				TEXT("T115 失败重建等待后 A 句柄身份变化"));
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 失败重建等待后 B"));
		}

		void RunDisable()
		{
			const int32 ConfigIndex = FindConfigIndexForStableId(AComponent, AStableIdBase);
			AddCheck(
				AComponent->GetActiveWheelConfigs().IsValidIndex(ConfigIndex),
				TEXT("T115 禁用：未找到 StableId 17 的轮配置"));
			if (!AComponent->GetActiveWheelConfigs().IsValidIndex(ConfigIndex)) { return; }

			const FCirrovaRoleHandle OldHandle = AHandle;
			AddCheck(AComponent->SetWheelEnabled(ConfigIndex, false), TEXT("T115 禁用 A 的 StableId 17 失败"));

			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldRaw = AComponent->ReadWheelRoleRaw(OldHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldPres = AComponent->ReadWheelRolePresentation(OldHandle, Sample);
			AddCheck(OldRaw == ECirrovaRoleQueryResult::StaleHandle, TEXT("T115 禁用后旧句柄原始读取未失效"));
			AddCheck(OldPres == ECirrovaRoleQueryResult::StaleHandle, TEXT("T115 禁用后旧句柄表现读取未失效"));

			FCirrovaRoleHandle UnavailableHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult FrontLeftResult = AComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")), UnavailableHandle);
			AddCheck(
				FrontLeftResult == ECirrovaRoleQueryResult::ProviderUnavailable,
				FString::Printf(TEXT("T115 禁用后 FrontLeft 解析返回 %s，期望 ProviderUnavailable"),
					RoleResultText(FrontLeftResult)));
			AddCheck(
				HasRoleDiagnostic(AComponent, FName(TEXT("Role.ProviderUnavailable")), FName(TEXT("FrontLeft"))),
				TEXT("T115 禁用后诊断缺少 Role.ProviderUnavailable（FrontLeft）"));

			FCirrovaRoleHandle AuxHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult AuxResult = AComponent->ResolveWheelRole(FName(TEXT("Aux")), AuxHandle);
			AddCheck(
				AuxResult == ECirrovaRoleQueryResult::HandleResolved,
				TEXT("T115 禁用后 Aux 解析失败"));
			if (AuxResult == ECirrovaRoleQueryResult::HandleResolved)
			{
				DisabledAuxHandle = AuxHandle;
				AddCheck(
					AuxHandle.VehicleGeneration > OldHandle.VehicleGeneration,
					TEXT("T115 禁用后车辆代次未递增"));
				AddCheck(
					AuxHandle.LayoutId != OldHandle.LayoutId,
					TEXT("T115 禁用后布局未改变"));
			}
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 禁用 A 后 B"));
		}

		void VerifyDisabledState()
		{
			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldRaw = AComponent->ReadWheelRoleRaw(AHandle, Sample);
			AddCheck(OldRaw == ECirrovaRoleQueryResult::StaleHandle, TEXT("T115 禁用等待后旧句柄未失效"));
			FCirrovaRoleHandle TempHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult FrontLeftResult = AComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")), TempHandle);
			AddCheck(
				FrontLeftResult == ECirrovaRoleQueryResult::ProviderUnavailable,
				TEXT("T115 禁用等待后 FrontLeft 解析未返回 ProviderUnavailable"));
			AddCheck(
				HasRoleDiagnostic(AComponent, FName(TEXT("Role.ProviderUnavailable")), FName(TEXT("FrontLeft"))),
				TEXT("T115 禁用等待后诊断缺少 Role.ProviderUnavailable"));
			FCirrovaRoleHandle AuxHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult AuxResult = AComponent->ResolveWheelRole(FName(TEXT("Aux")), AuxHandle);
			AddCheck(
				AuxResult == ECirrovaRoleQueryResult::HandleResolved && HandlesEqual(AuxHandle, DisabledAuxHandle),
				TEXT("T115 禁用等待期间 A 布局被改动"));
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 禁用等待后 B"));
		}

		void RunReEnable()
		{
			const int32 ConfigIndex = FindConfigIndexForStableId(AComponent, AStableIdBase);
			AddCheck(
				AComponent->GetActiveWheelConfigs().IsValidIndex(ConfigIndex),
				TEXT("T115 重新启用：未找到 StableId 17 的轮配置"));
			if (!AComponent->GetActiveWheelConfigs().IsValidIndex(ConfigIndex)) { return; }

			const FCirrovaRoleHandle OldHandle = AHandle;
			AddCheck(AComponent->SetWheelEnabled(ConfigIndex, true), TEXT("T115 重新启用 A 的 StableId 17 失败"));

			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldRaw = AComponent->ReadWheelRoleRaw(OldHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldPres = AComponent->ReadWheelRolePresentation(OldHandle, Sample);
			AddCheck(OldRaw == ECirrovaRoleQueryResult::StaleHandle, TEXT("T115 重新启用后旧句柄原始读取未失效"));
			AddCheck(OldPres == ECirrovaRoleQueryResult::StaleHandle, TEXT("T115 重新启用后旧句柄表现读取未失效"));

			FCirrovaRoleHandle NewHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult ResolveResult = AComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")), NewHandle);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::HandleResolved,
				FString::Printf(TEXT("T115 重新启用后 FrontLeft 解析返回 %s"), RoleResultText(ResolveResult)));
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved) { return; }

			AddCheck(NewHandle.ComponentInstanceId == OldHandle.ComponentInstanceId, TEXT("T115 重新启用后组件实例 ID 变化"));
			AddCheck(NewHandle.ProviderStableId == AStableIdBase, TEXT("T115 重新启用后 FrontLeft 稳定标识错误"));
			AddCheck(NewHandle.VehicleGeneration > OldHandle.VehicleGeneration, TEXT("T115 重新启用后车辆代次未递增"));
			AddCheck(NewHandle.LayoutId != DisabledAuxHandle.LayoutId, TEXT("T115 重新启用后相对禁用态布局未改变"));
			AddCheck(NewHandle.LayoutId == OldHandle.LayoutId, TEXT("T115 重新启用应恢复原四轮布局"));

			FCirrovaRoleHandle NewAuxHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult AuxResult = AComponent->ResolveWheelRole(FName(TEXT("Aux")), NewAuxHandle);
			AddCheck(
				AuxResult == ECirrovaRoleQueryResult::HandleResolved
					&& NewAuxHandle.VehicleGeneration == NewHandle.VehicleGeneration
					&& NewAuxHandle.LayoutId == NewHandle.LayoutId,
				TEXT("T115 重新启用后 Aux 身份与 FrontLeft 不一致"));

			++RoleQueryCount;
			const ECirrovaRoleQueryResult RawImmediate = AComponent->ReadWheelRoleRaw(NewHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult PresImmediate = AComponent->ReadWheelRolePresentation(NewHandle, Sample);
			AddCheck(RawImmediate == ECirrovaRoleQueryResult::PendingSample, TEXT("T115 重新启用后立即原始读取未等待新样本"));
			AddCheck(PresImmediate == ECirrovaRoleQueryResult::PendingSample, TEXT("T115 重新启用后立即表现读取未等待新样本"));

			AHandle = NewHandle;
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 重新启用后 B"));
		}

		bool WaitForRoleSamples(
			UCirrovaVehicleComponent* Component,
			const FCirrovaRoleHandle& Handle,
			const FString& Context
		)
		{
			if (!Component || !Handle.IsSet()) { return false; }
			FCirrovaWheelRoleSample RawSample;
			FCirrovaWheelRoleSample PresSample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult RawResult = Component->ReadWheelRoleRaw(Handle, RawSample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult PresResult = Component->ReadWheelRolePresentation(Handle, PresSample);
			if (IsFatalRoleResult(RawResult) || IsFatalRoleResult(PresResult))
			{
				AddFailure(FString::Printf(
					TEXT("%s：等待样本时出现不可恢复状态（原始 %s，表现 %s）"),
					*Context,
					RoleResultText(RawResult),
					RoleResultText(PresResult)));
				Fail(TEXT(""));
				return false;
			}
			return RawResult == ECirrovaRoleQueryResult::SampleValid
				&& PresResult == ECirrovaRoleQueryResult::SampleValid;
		}

		void EvaluateReEnabledSamples()
		{
			FCirrovaWheelRoleSample RawSample;
			FCirrovaWheelRoleSample PresSample;
			const bool bRawOk = ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, false, TEXT("T115 重新启用后 A FrontLeft"), &RawSample);
			const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, true, TEXT("T115 重新启用后 A FrontLeft"), &PresSample);
			AddCheck(bRawOk && bPresOk, TEXT("T115 重新启用后 A FrontLeft 样本与遥测不一致"));
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 重新启用样本有效后 B"));
		}

		void RunReorder()
		{
			UCirrovaVehicleDefinition* ActiveDefinition = AComponent->GetActiveVehicleDefinition();
			if (!ActiveDefinition || ActiveDefinition->ModuleGraph->Modules.Num() < 2)
			{
				AddFailure(TEXT("T115 重排：生效定义模块不足两项"));
				return;
			}
			const int32 Stable17ConfigIndex = FindConfigIndexForStableId(AComponent, AStableIdBase);
			if (!AComponent->GetActiveWheelConfigs().IsValidIndex(Stable17ConfigIndex))
			{
				AddFailure(TEXT("T115 重排：未找到 StableId 17 的轮配置"));
				return;
			}
			const int32 OtherConfigIndex = Stable17ConfigIndex == 0 ? 1 : 0;
			if (!AComponent->GetActiveWheelConfigs().IsValidIndex(OtherConfigIndex))
			{
				AddFailure(TEXT("T115 重排：交换目标配置索引无效"));
				return;
			}

			const int64 OtherStableId = AStableIdBase + 1;
			TArray<int32> ModuleIndices;
			TArray<FCirrovaGraphModule> OriginalModules;
			for (int32 Index = 0; Index < ActiveDefinition->ModuleGraph->Modules.Num(); ++Index)
			{
				const FCirrovaGraphModule& Module = ActiveDefinition->ModuleGraph->Modules[Index];
				if (!Module.Module || Module.Module->TypeId != FName(TEXT("Wheel"))) { continue; }
				if (Module.StableId == AStableIdBase || Module.StableId == OtherStableId)
				{
					ModuleIndices.Add(Index);
					OriginalModules.Add(Module);
				}
			}
			if (ModuleIndices.Num() != 2)
			{
				AddFailure(TEXT("T115 重排：未找到两个目标 Wheel 模块"));
				return;
			}

			const FCirrovaRoleHandle PreReorderHandle = AHandle;
			const int64 BeforeStableIdA = ActiveDefinition->ModuleGraph->Modules[ModuleIndices[0]].StableId;
			const int64 BeforeStableIdB = ActiveDefinition->ModuleGraph->Modules[ModuleIndices[1]].StableId;
			Swap(
				ActiveDefinition->ModuleGraph->Modules[ModuleIndices[0]],
				ActiveDefinition->ModuleGraph->Modules[ModuleIndices[1]]);
			TArray<FCirrovaDefinitionDiagnostic> ReorderDiags;
			FString Error;
			const bool bRebuilt = AComponent->TryApplyVehicleDefinition(ActiveDefinition, ReorderDiags);
			for (const FCirrovaDefinitionDiagnostic& Diagnostic : ReorderDiags)
			{
				if (Diagnostic.IsError()) { Error = Diagnostic.Message; break; }
			}
			AddCheck(bRebuilt, FString::Printf(TEXT("T115 重排重建失败：%s"), *Error));
			if (!bRebuilt) { return; }

			const TArray<FCirrovaWheelConfig>& ReorderedConfigs = AComponent->GetActiveWheelConfigs();
			AddCheck(
				ReorderedConfigs.IsValidIndex(Stable17ConfigIndex)
					&& ReorderedConfigs.IsValidIndex(OtherConfigIndex)
					&& ReorderedConfigs[Stable17ConfigIndex].StableId == BeforeStableIdB
					&& ReorderedConfigs[OtherConfigIndex].StableId == BeforeStableIdA,
				TEXT("T115 重排后轮配置整项交换身份不一致"));

			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldRaw = AComponent->ReadWheelRoleRaw(PreReorderHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldPres =
				AComponent->ReadWheelRolePresentation(PreReorderHandle, Sample);
			AddCheck(OldRaw == ECirrovaRoleQueryResult::StaleHandle, TEXT("T115 重排后旧句柄原始读取未失效"));
			AddCheck(OldPres == ECirrovaRoleQueryResult::StaleHandle, TEXT("T115 重排后旧句柄表现读取未失效"));

			FCirrovaRoleHandle NewHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult ResolveResult = AComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")), NewHandle);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::HandleResolved,
				FString::Printf(TEXT("T115 重排后 FrontLeft 解析返回 %s"), RoleResultText(ResolveResult)));
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved) { return; }

			AddCheck(NewHandle.VehicleGeneration > PreReorderHandle.VehicleGeneration, TEXT("T115 重排后车辆代次未递增"));
			AddCheck(NewHandle.LayoutId != PreReorderHandle.LayoutId, TEXT("T115 重排后布局未改变"));
			AddCheck(
				NewHandle.WheelSlot != PreReorderHandle.WheelSlot
					&& NewHandle.WheelSlot == OtherConfigIndex,
				FString::Printf(
					TEXT("T115 重排后槽位未随布局变化：旧 %d，新 %d，期望 %d"),
					PreReorderHandle.WheelSlot,
					NewHandle.WheelSlot,
					OtherConfigIndex));
			AddCheck(NewHandle.ProviderStableId == AStableIdBase, TEXT("T115 重排后 FrontLeft 稳定标识错误"));

			++RoleQueryCount;
			const ECirrovaRoleQueryResult RawImmediate = AComponent->ReadWheelRoleRaw(NewHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult PresImmediate = AComponent->ReadWheelRolePresentation(NewHandle, Sample);
			AddCheck(RawImmediate == ECirrovaRoleQueryResult::PendingSample, TEXT("T115 重排后立即原始读取未等待新样本"));
			AddCheck(PresImmediate == ECirrovaRoleQueryResult::PendingSample, TEXT("T115 重排后立即表现读取未等待新样本"));

			AHandle = NewHandle;
			ReorderedASlot = NewHandle.WheelSlot;
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 重排后 B"));
		}

		void EvaluateReorderedSamples()
		{
			FCirrovaWheelRoleSample RawSample;
			FCirrovaWheelRoleSample PresSample;
			const bool bRawOk = ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, false, TEXT("T115 重排后 A FrontLeft"), &RawSample);
			const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, true, TEXT("T115 重排后 A FrontLeft"), &PresSample);
			AddCheck(bRawOk && bPresOk, TEXT("T115 重排后 A FrontLeft 样本与新槽位遥测不一致"));
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 重排样本有效后 B"));
		}

		void RunDestroyAndRespawnA(FCirrovaTestHarness& Harness)
		{
			ValidateRoleSampleMatchesTelemetry(AComponent, AHandle, false, TEXT("T115 销毁前 A FrontLeft"));
			DestroyedAHandle = AHandle;
			DestroyedAMarkerName = AMarkerName;
			DestroyedAActorName = AVehicle ? AVehicle->GetName() : FString();
			AActor* OldActor = AVehicle;
			AVehicle = nullptr;
			AComponent = nullptr;
			if (OldActor) { OldActor->Destroy(); }

			A2Vehicle = SpawnRoleActor(
				Harness.GetWorld(),
				Harness.MakeVehicleOnGround(GroundTransform, 0.02f, 0.0f, 18.0f),
				MakeRoleActorSetup(DefinitionA.Get(), ARoleNames),
				&OwnedActors);
			if (!A2Vehicle)
			{
				AddFailure(TEXT("T115 A2 载具创建失败"));
				Fail(TEXT(""));
				return;
			}
			A2Component = A2Vehicle->GetVehicleComponent();
			A2MarkerName = AddRuntimeMarker(A2Vehicle, FName(TEXT("RoleMarkerA2")));
			if (!A2Component)
			{
				AddFailure(TEXT("T115 A2 组件获取失败"));
				Fail(TEXT(""));
				return;
			}
			A2Vehicle->SetInputs(A2Throttle, A2Steering, 0.0f, RoleDriveGear);
			AddCheck(
				!A2MarkerName.IsEmpty() && A2MarkerName != DestroyedAMarkerName
					&& A2MarkerName != BMarkerName,
				TEXT("T115 A2 与旧 A/B 标记组件名未区分"));

			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult StaleOnA2Raw = A2Component->ReadWheelRoleRaw(DestroyedAHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult StaleOnA2Pres = A2Component->ReadWheelRolePresentation(DestroyedAHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult StaleOnBRaw = BComponent->ReadWheelRoleRaw(DestroyedAHandle, Sample);
			AddCheck(
				StaleOnA2Raw == ECirrovaRoleQueryResult::StaleHandle
					&& StaleOnA2Pres == ECirrovaRoleQueryResult::StaleHandle
					&& StaleOnBRaw == ECirrovaRoleQueryResult::StaleHandle,
				TEXT("T115 旧 A 句柄在新 Actor 上读取未返回 StaleHandle"));

			++RoleQueryCount;
			const ECirrovaRoleQueryResult ResolveResult = A2Component->ResolveWheelRole(
				FName(TEXT("FrontLeft")), A2Handle);
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved)
			{
				Fail(FString::Printf(TEXT("T115 A2 FrontLeft 解析失败：%s"), RoleResultText(ResolveResult)));
				return;
			}
			AddCheck(
				A2Handle.ComponentInstanceId != DestroyedAHandle.ComponentInstanceId,
				TEXT("T115 A2 组件实例 ID 与旧 A 相同"));
			AddCheck(
				A2Handle.VehicleGeneration != DestroyedAHandle.VehicleGeneration,
				TEXT("T115 A2 车辆代次与旧 A 相同"));
			AddCheck(A2Handle.ProviderStableId == AStableIdBase, TEXT("T115 A2 FrontLeft 稳定标识错误"));
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 A 销毁重建后 B"));
		}

		void EvaluateA2Samples()
		{
			FCirrovaWheelRoleSample RawSample;
			FCirrovaWheelRoleSample PresSample;
			const bool bRawOk = ValidateRoleSampleMatchesTelemetry(
				A2Component, A2Handle, false, TEXT("T115 A2 FrontLeft"), &RawSample);
			const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
				A2Component, A2Handle, true, TEXT("T115 A2 FrontLeft"), &PresSample);
			AddCheck(bRawOk && bPresOk, TEXT("T115 A2 FrontLeft 样本与原始/表现遥测不一致"));
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 A2 样本有效后 B"));
		}

		void SpawnAirborneVehicle(FCirrovaTestHarness& Harness)
		{
			AirVehicle = SpawnRoleActor(
				Harness.GetWorld(),
				Harness.MakeVehicleOnGround(GroundTransform, 12.0f, 0.0f, 35.0f),
				MakeRoleActorSetup(DefinitionAir.Get(), DefaultRoleNames),
				&OwnedActors);
			if (!AirVehicle)
			{
				AddFailure(TEXT("T115 高空载具创建失败"));
				Fail(TEXT(""));
				return;
			}
			AirComponent = AirVehicle->GetVehicleComponent();
			AirMarkerName = AddRuntimeMarker(AirVehicle, FName(TEXT("RoleMarkerAir")));
			if (!AirComponent)
			{
				AddFailure(TEXT("T115 高空载具组件获取失败"));
				Fail(TEXT(""));
				return;
			}
			AirVehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
			if (UPrimitiveComponent* Chassis = AirVehicle->GetChassis())
			{
				Chassis->SetEnableGravity(false);
				Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
				Chassis->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
			}

			++RoleQueryCount;
			const ECirrovaRoleQueryResult ResolveResult = AirComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")), AirHandle);
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved)
			{
				Fail(FString::Printf(TEXT("T115 高空载具 FrontLeft 解析失败：%s"), RoleResultText(ResolveResult)));
				return;
			}
			AddCheck(
				AirHandle.ProviderStableId == AirStableIdBase,
				FString::Printf(TEXT("T115 高空载具 FrontLeft 稳定标识 %lld != %d"),
					static_cast<long long>(AirHandle.ProviderStableId), AirStableIdBase));
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 高空载具生成后 B"));
		}

		void EvaluateAirborneSamplesAndFinish()
		{
			FCirrovaWheelRoleSample RawSample;
			FCirrovaWheelRoleSample PresSample;
			const bool bRawOk = ValidateRoleSampleMatchesTelemetry(
				AirComponent, AirHandle, false, TEXT("T115 高空 FrontLeft"), &RawSample);
			const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
				AirComponent, AirHandle, true, TEXT("T115 高空 FrontLeft"), &PresSample);
			AddCheck(bRawOk, TEXT("T115 高空合法零值样本未通过状态/TravelM 校验"));
			AddCheck(bPresOk, TEXT("T115 高空表现样本与遥测不一致"));
			AddCheck(RawSample.SteerAngleDegrees == 0.0f, TEXT("T115 高空静止转向角非 0"));
			AddCheck(RawSample.SpinAngleRad == 0.0f, TEXT("T115 高空静止自转角非 0"));
			AddCheck(!RawSample.bInContact, TEXT("T115 高空静止载具不应接地"));

			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 结束阶段 B"));
			AddMetric(TEXT("t115_role_query_count"), RoleQueryCount);
			Phase = EPhase::Finished;
			Complete(FString::Printf(
				TEXT("T115 通过：模块派生只读角色契约与生命周期隔离（A 槽位 %d→%d，B 槽位 %d）"),
				InitialASlot,
				ReorderedASlot,
				BInitialHandle.WheelSlot));
		}

		FTransform GroundTransform = FTransform::Identity;
		EPhase Phase = EPhase::InitialDrive;
		float PhaseStartElapsed = 0.0f;

		TArray<TWeakObjectPtr<AActor>> OwnedActors;
		TStrongObjectPtr<UCirrovaVehicleDefinition> DefinitionA;
		TStrongObjectPtr<UCirrovaVehicleDefinition> DefinitionB;
		TStrongObjectPtr<UCirrovaVehicleDefinition> DefinitionAir;

		ACirrovaTestDefinitionActorA* AVehicle = nullptr;
		UCirrovaVehicleComponent* AComponent = nullptr;
		ACirrovaTestDefinitionActorA* BVehicle = nullptr;
		UCirrovaVehicleComponent* BComponent = nullptr;
		ACirrovaTestDefinitionActorA* A2Vehicle = nullptr;
		UCirrovaVehicleComponent* A2Component = nullptr;
		ACirrovaTestDefinitionActorA* AirVehicle = nullptr;
		UCirrovaVehicleComponent* AirComponent = nullptr;

		FString AMarkerName;
		FString BMarkerName;
		FString A2MarkerName;
		FString AirMarkerName;
		FString DestroyedAMarkerName;
		FString DestroyedAActorName;

		FCirrovaRoleHandle AHandle;
		FCirrovaRoleHandle BHandle;
		FCirrovaRoleHandle BInitialHandle;
		FCirrovaRoleHandle InitialAHandle;
		FCirrovaRoleHandle DisabledAuxHandle;
		FCirrovaRoleHandle A2Handle;
		FCirrovaRoleHandle AirHandle;
		FCirrovaRoleHandle DestroyedAHandle;
		int32 InitialASlot = INDEX_NONE;
		int32 ReorderedASlot = INDEX_NONE;
	};
#pragma endregion

#pragma region T116 观察者数量与物理/拓扑不变性
	struct FTopologyRecord
	{
		int32 GraphEdges = 0;
		int32 GraphPorts = 0;
		int32 RotationalIslands = 0;
	};

	bool TopologyEqual(const FTopologyRecord& Left, const FTopologyRecord& Right)
	{
		return Left.GraphEdges == Right.GraphEdges
			&& Left.GraphPorts == Right.GraphPorts
			&& Left.RotationalIslands == Right.RotationalIslands;
	}

	FTopologyRecord CaptureTopology(const UCirrovaVehicleComponent* Component)
	{
		FTopologyRecord Record;
		if (!Component) { return Record; }
		const FCirrovaRoleTopologySnapshot Snapshot = Component->GetRoleTopologySnapshot();
		Record.GraphEdges = Snapshot.GraphEdgeCount;
		Record.GraphPorts = Snapshot.GraphPortCount;
		Record.RotationalIslands = Snapshot.RotationalIslandCount;
		return Record;
	}

	class FT116RoleObserverScenario final : public FRoleScenarioBase
	{
	public:
		FT116RoleObserverScenario()
			: FRoleScenarioBase(TEXT("T116"), 25.0f)
		{
		}

		~FT116RoleObserverScenario() override
		{
			for (const TWeakObjectPtr<AActor>& WeakActor : OwnedActors)
			{
				if (AActor* Actor = WeakActor.Get())
				{
					if (IsValid(Actor)) { Actor->Destroy(); }
				}
			}
		}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				Fail(TEXT("T116 缺少测试世界"));
				return;
			}
			V2RoleNames[0] = FName(TEXT("FrontLeft"));
			V2RoleNames[1] = FName(TEXT("FrontLeftGauge"));
			V2RoleNames[2] = FName(TEXT("RearRight"));
			V2RoleStableIds[0] = AStableIdBase;
			V2RoleStableIds[1] = AStableIdBase;
			V2RoleStableIds[2] = AStableIdBase + 3;

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 500.0f);
			if (!Harness.SpawnGround(Ground))
			{
				Fail(TEXT("T116 地面创建失败"));
				return;
			}

			DefinitionShared = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				MakeRoleDefinition(GetTransientPackage(), AStableIdBase, DefaultRoleNames, false));
			DefinitionV2 = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				MakeRoleDefinition(GetTransientPackage(), AStableIdBase, DefaultRoleNames, false));
			if (!DefinitionShared.IsValid() || !DefinitionV2.IsValid())
			{
				Fail(TEXT("T116 定义资产创建失败"));
				return;
			}
			// V2：第二 Wheel 模块槽位绑定到 FrontLeftGauge，再由组件实例覆盖映射到第一轮提供者。
			for (FCirrovaGraphModule& Module : DefinitionV2->ModuleGraph->Modules)
			{
				if (Module.Module && Module.Module->TypeId == FName(TEXT("Wheel")) && Module.StableId == AStableIdBase + 1)
				{
					for (FCirrovaModuleRoleBinding& Binding : Module.RoleBindings)
					{
						if (Binding.SlotName == FName(TEXT("Wheel")))
						{
							Binding.RoleName = FName(TEXT("FrontLeftGauge"));
						}
					}
				}
			}
			const float LateralOffsets[3] = { -15.0f, 0.0f, 15.0f };
			for (int32 Index = 0; Index < 3; ++Index)
			{
				UCirrovaVehicleDefinition* Definition =
					Index == 2 ? DefinitionV2.Get() : DefinitionShared.Get();
				FCirrovaTestDefinitionActorSetup Setup =
					MakeRoleActorSetup(Definition, DefaultRoleNames);
				if (Index == 2)
				{
					Setup.CustomizeComponent = [Definition](UCirrovaVehicleComponent& Vehicle)
					{
						Vehicle.VehicleDefinition = Definition;
						Vehicle.bLogTelemetryPeriodically = false;
						Vehicle.bDrawDebug = false;
						Vehicle.bEnableAerodynamics = false;
						Vehicle.bKeepVehicleAwake = true;
						Vehicle.bNeverSleep = true;
						Vehicle.RoleMountBindings.Reset();
						Vehicle.RoleMountBindings.Add(CirrovaTestDefinition::MakeExplicitMountBinding(
							FName(TEXT("FrontLeft")), RoleMountLocations[0]));
						Vehicle.RoleMountBindings.Add(CirrovaTestDefinition::MakeExplicitMountBinding(
							FName(TEXT("FrontLeftGauge")), RoleMountLocations[0]));
						Vehicle.RoleMountBindings.Add(CirrovaTestDefinition::MakeExplicitMountBinding(
							FName(TEXT("RearLeft")), RoleMountLocations[2]));
						Vehicle.RoleMountBindings.Add(CirrovaTestDefinition::MakeExplicitMountBinding(
							FName(TEXT("RearRight")), RoleMountLocations[3]));
						FCirrovaRoleProviderBinding Override;
						Override.RoleName = FName(TEXT("FrontLeftGauge"));
						Override.ProviderKind = ECirrovaRoleProviderKind::Wheel;
						Override.StableId = AStableIdBase;
						Vehicle.RoleProviderBindings.Add(Override);
					};
				}
				Actors[Index] = SpawnRoleActor(
					World,
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, LateralOffsets[Index]),
					Setup,
					&OwnedActors);
				if (!Actors[Index] || !Actors[Index]->GetVehicleComponent())
				{
					Fail(FString::Printf(TEXT("T116 载具 V%d 创建失败"), Index));
					return;
				}
				Components[Index] = Actors[Index]->GetVehicleComponent();
				UPrimitiveComponent* Chassis = Actors[Index]->GetChassis();
				InitialLocations[Index] = Chassis
					? Chassis->GetComponentLocation()
					: Actors[Index]->GetActorLocation();
				if (Components[Index]->GetActiveWheelConfigs().Num() != RoleWheelCount)
				{
					Fail(FString::Printf(TEXT("T116 载具 V%d 轮配置数量异常"), Index));
					return;
				}
				StartTopology[Index] = CaptureTopology(Components[Index]);
				Actors[Index]->SetInputs(T116Throttle, T116Steering, 0.0f, RoleDriveGear);
			}

			PhaseStartElapsed = Elapsed;
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (bCompleted) { return; }
			for (int32 Index = 0; Index < 3; ++Index)
			{
				if (!IsValid(Actors[Index]) || !Components[Index])
				{
					Fail(FString::Printf(TEXT("T116 载具 V%d 丢失"), Index));
					bCompleted = true;
					return;
				}
			}

			ObserveFrame();
			if (Elapsed - PhaseStartElapsed < T116DriveSeconds) { return; }
			EvaluateAndComplete(Harness);
			bCompleted = IsFinished();
		}

	private:
		struct FPhysicsSample
		{
			FVector Location = FVector::ZeroVector;
			FVector Velocity = FVector::ZeroVector;
			bool bGrounded = false;
			float EngineRPM = 0.0f;
			TArray<FCirrovaWheelState> Wheels;
			bool bValid = false;
			bool IsFinite() const
			{
				return bValid
					&& FMath::IsFinite(Location.X) && FMath::IsFinite(Location.Y) && FMath::IsFinite(Location.Z)
					&& FMath::IsFinite(Velocity.X) && FMath::IsFinite(Velocity.Y) && FMath::IsFinite(Velocity.Z)
					&& FMath::IsFinite(EngineRPM);
			}
		};

		FPhysicsSample ReadPhysics(int32 Index) const
		{
			FPhysicsSample Sample;
			UCirrovaVehicleComponent* Component = Components[Index];
			ACirrovaTestDefinitionActorA* Actor = Actors[Index];
			if (!IsValid(Component) || !IsValid(Actor)) { return Sample; }
			UPrimitiveComponent* Chassis = Actor->GetChassis();
			if (!Chassis) { return Sample; }
			Sample.Location = Chassis->GetComponentLocation();
			Sample.Velocity = Chassis->GetPhysicsLinearVelocity();
			Sample.bGrounded = Component->IsGrounded();
			Sample.EngineRPM = Component->GetEngineRPM();
			Sample.Wheels = Component->GetWheelStates();
			Sample.bValid = Component->GetVehicleTelemetry().bValid;
			return Sample;
		}

		void ObserveFrame()
		{
			++ObserveFrames;

			// V1：每帧解析一次 FrontLeft 并读取原始/表现样本。
			{
				FCirrovaRoleHandle Handle;
				++V1ResolveCalls;
				const ECirrovaRoleQueryResult ResolveResult = Components[1]->ResolveWheelRole(
					FName(TEXT("FrontLeft")), Handle);
				V1LastResolve = ResolveResult;
				if (ResolveResult == ECirrovaRoleQueryResult::HandleResolved)
				{
					V1Handle = Handle;
					bV1HandleValid = true;
					++V1ReadCalls;
					V1RawStatus = Components[1]->ReadWheelRoleRaw(Handle, V1RawSample);
					++V1ReadCalls;
					V1PresStatus = Components[1]->ReadWheelRolePresentation(Handle, V1PresSample);
					if (V1RawStatus == ECirrovaRoleQueryResult::SampleValid) { ++V1RawValidSamples; }
					if (V1PresStatus == ECirrovaRoleQueryResult::SampleValid) { ++V1PresValidSamples; }
				}
			}

			// V2：每帧重新解析三个角色并读取原始/表现样本。
			for (int32 RoleIndex = 0; RoleIndex < V2RoleCount; ++RoleIndex)
			{
				FCirrovaRoleHandle Handle;
				++V2ResolveCalls;
				const ECirrovaRoleQueryResult ResolveResult = Components[2]->ResolveWheelRole(
					V2RoleNames[RoleIndex], Handle);
				V2LastResolve[RoleIndex] = ResolveResult;
				bV2Resolved[RoleIndex] = ResolveResult == ECirrovaRoleQueryResult::HandleResolved;
				if (!bV2Resolved[RoleIndex]) { continue; }
				V2Handles[RoleIndex] = Handle;
				++V2ReadCalls;
				V2RawStatus[RoleIndex] = Components[2]->ReadWheelRoleRaw(Handle, V2RawSamples[RoleIndex]);
				++V2ReadCalls;
				V2PresStatus[RoleIndex] = Components[2]->ReadWheelRolePresentation(Handle, V2PresSamples[RoleIndex]);
				if (V2RawStatus[RoleIndex] == ECirrovaRoleQueryResult::SampleValid) { ++V2RawValidSamples; }
				if (V2PresStatus[RoleIndex] == ECirrovaRoleQueryResult::SampleValid) { ++V2PresValidSamples; }
			}
		}

		void EvaluateAndComplete(FCirrovaTestHarness& Harness)
		{
			AddCheck(
				V1ResolveCalls == ObserveFrames,
				FString::Printf(TEXT("T116 V1 每帧应解析一次：调用 %d，观察帧 %d"), V1ResolveCalls, ObserveFrames));
			AddCheck(
				V2ResolveCalls == ObserveFrames * V2RoleCount,
				FString::Printf(TEXT("T116 V2 每帧应按角色解析：调用 %d，期望 %d"), V2ResolveCalls, ObserveFrames * V2RoleCount));
			AddCheck(
				V1LastResolve == ECirrovaRoleQueryResult::HandleResolved
					&& V1RawStatus == ECirrovaRoleQueryResult::SampleValid
					&& V1PresStatus == ECirrovaRoleQueryResult::SampleValid,
				TEXT("T116 V1 末帧角色样本未处于有效状态"));
			for (int32 RoleIndex = 0; RoleIndex < V2RoleCount; ++RoleIndex)
			{
				AddCheck(
					V2LastResolve[RoleIndex] == ECirrovaRoleQueryResult::HandleResolved
						&& V2RawStatus[RoleIndex] == ECirrovaRoleQueryResult::SampleValid
						&& V2PresStatus[RoleIndex] == ECirrovaRoleQueryResult::SampleValid,
					FString::Printf(TEXT("T116 V2 角色 %s 末帧样本无效"), *V2RoleNames[RoleIndex].ToString()));
			}

			// 角色样本与各自原始/表现遥测对照。
			{
				FCirrovaRoleHandle FreshHandle;
				++RoleQueryCount;
				const ECirrovaRoleQueryResult ResolveResult = Components[1]->ResolveWheelRole(
					FName(TEXT("FrontLeft")), FreshHandle);
				AddCheck(
					ResolveResult == ECirrovaRoleQueryResult::HandleResolved,
					FString::Printf(TEXT("T116 V1 FrontLeft 复核解析返回 %s"), RoleResultText(ResolveResult)));
				FCirrovaWheelRoleSample RawSample;
				FCirrovaWheelRoleSample PresSample;
				const bool bRawOk = ValidateRoleSampleMatchesTelemetry(
					Components[1], FreshHandle, false, TEXT("T116 V1 FrontLeft"), &RawSample);
				const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
					Components[1], FreshHandle, true, TEXT("T116 V1 FrontLeft"), &PresSample);
				AddCheck(bRawOk && bPresOk, TEXT("T116 V1 FrontLeft 样本与遥测不一致"));
			}
			for (int32 RoleIndex = 0; RoleIndex < V2RoleCount; ++RoleIndex)
			{
				FCirrovaRoleHandle FreshHandle;
				++RoleQueryCount;
				const ECirrovaRoleQueryResult ResolveResult = Components[2]->ResolveWheelRole(
					V2RoleNames[RoleIndex], FreshHandle);
				AddCheck(
					ResolveResult == ECirrovaRoleQueryResult::HandleResolved
						&& HandlesEqual(FreshHandle, V2Handles[RoleIndex]),
					TEXT("T116 V2 角色重复解析不一致"));
				if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved) { continue; }
				AddCheck(
					FreshHandle.ProviderStableId == V2RoleStableIds[RoleIndex],
					FString::Printf(TEXT("T116 V2 角色 %s 稳定标识错误"), *V2RoleNames[RoleIndex].ToString()));
				const bool bRawOk = ValidateRoleSampleMatchesTelemetry(
					Components[2], FreshHandle, false,
					FString::Printf(TEXT("T116 V2 %s"), *V2RoleNames[RoleIndex].ToString()));
				const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
					Components[2], FreshHandle, true,
					FString::Printf(TEXT("T116 V2 %s"), *V2RoleNames[RoleIndex].ToString()));
				AddCheck(bRawOk && bPresOk, TEXT("T116 V2 角色样本与遥测不一致"));
			}

			// 两个映射到同一提供者的角色共享同一观测结果。
			if (bV2Resolved[0] && bV2Resolved[1])
			{
				const bool bSharedMetadata = V2Handles[0].ProviderStableId == V2Handles[1].ProviderStableId
					&& V2Handles[0].WheelSlot == V2Handles[1].WheelSlot
					&& V2Handles[0].ComponentInstanceId == V2Handles[1].ComponentInstanceId
					&& V2Handles[0].VehicleGeneration == V2Handles[1].VehicleGeneration
					&& V2Handles[0].LayoutId == V2Handles[1].LayoutId;
				AddCheck(bSharedMetadata, TEXT("T116 V2 FrontLeft 与 FrontLeftGauge 提供者身份不一致"));
				const bool bSharedRaw = V2RawStatus[0] == ECirrovaRoleQueryResult::SampleValid
					&& V2RawStatus[1] == ECirrovaRoleQueryResult::SampleValid
					&& V2RawSamples[0].TravelM == V2RawSamples[1].TravelM
					&& V2RawSamples[0].SteerAngleDegrees == V2RawSamples[1].SteerAngleDegrees
					&& V2RawSamples[0].SpinAngleRad == V2RawSamples[1].SpinAngleRad;
				AddCheck(bSharedRaw, TEXT("T116 V2 同提供者角色共享观测值不一致"));
			}
			else
			{
				AddFailure(TEXT("T116 V2 同提供者角色未同时解析成功"));
			}

			FPhysicsSample Latest[3];
			for (int32 Index = 0; Index < 3; ++Index)
			{
				Latest[Index] = ReadPhysics(Index);
				AddCheck(Latest[Index].IsFinite(), FString::Printf(TEXT("T116 V%d 物理采样无效"), Index));
			}
			if (!Latest[0].IsFinite() || !Latest[1].IsFinite() || !Latest[2].IsFinite())
			{
				Complete(TEXT("T116 缺少有效物理采样"));
				return;
			}

			const FVector V0Displacement = Latest[0].Location - InitialLocations[0];
			AddCheck(
				V0Displacement.Size() * 0.01f > T116MinDisplacementM,
				FString::Printf(TEXT("T116 V0 位移过小：%.6f m"), V0Displacement.Size() * 0.01f));
			AddMetric(TEXT("t116_v0_displacement_m"), V0Displacement.Size() * 0.01f);

			ComparePhysicsPair(TEXT("V1/V0"), TEXT("t116_v1_v0"), 0, 1, Latest);
			ComparePhysicsPair(TEXT("V2/V0"), TEXT("t116_v2_v0"), 0, 2, Latest);
			ComparePhysicsPair(TEXT("V2/V1"), TEXT("t116_v2_v1"), 1, 2, Latest);

			FTopologyRecord EndTopology[3];
			for (int32 Index = 0; Index < 3; ++Index)
			{
				EndTopology[Index] = CaptureTopology(Components[Index]);
				AddCheck(TopologyEqual(StartTopology[Index], EndTopology[Index]),
					FString::Printf(TEXT("T116 V%d 阶段首尾拓扑计数变化"), Index));
				AddCheck(
					EndTopology[Index].GraphEdges > 0
						&& EndTopology[Index].GraphPorts > 0
						&& EndTopology[Index].RotationalIslands > 0,
					FString::Printf(TEXT("T116 V%d 拓扑计数应均为正"), Index));
			}
			AddCheck(
				TopologyEqual(EndTopology[0], EndTopology[1])
					&& TopologyEqual(EndTopology[1], EndTopology[2]),
				TEXT("T116 不同观察者拓扑计数不一致"));

			AddMetric(TEXT("t116_observe_frames"), ObserveFrames);
			AddMetric(TEXT("t116_v1_resolve_calls"), V1ResolveCalls);
			AddMetric(TEXT("t116_v2_resolve_calls"), V2ResolveCalls);
			AddMetric(TEXT("t116_role_query_count"), RoleQueryCount);
			Complete(TEXT("T116 通过：0/1/多观察者下物理结果与拓扑计数一致"));
		}

		void ComparePhysicsPair(
			const FString& PairLabel,
			const FString& MetricPrefix,
			const int32 RefIndex,
			const int32 OtherIndex,
			const FPhysicsSample* const Latest)
		{
			const FPhysicsSample& Ref = Latest[RefIndex];
			const FPhysicsSample& Other = Latest[OtherIndex];
			UCirrovaVehicleComponent* RefComponent = Components[RefIndex];
			UCirrovaVehicleComponent* OtherComponent = Components[OtherIndex];

			AddCheck(
				Ref.bGrounded == Other.bGrounded,
				FString::Printf(TEXT("T116 %s：接地状态不一致"), *PairLabel));

			const FVector RefDisplacement = Ref.Location - InitialLocations[RefIndex];
			const FVector OtherDisplacement = Other.Location - InitialLocations[OtherIndex];
			const float PositionDiffM = static_cast<float>((OtherDisplacement - RefDisplacement).Size() * 0.01);
			const float VelocityDiffMps = static_cast<float>((Other.Velocity - Ref.Velocity).Size() * 0.01);
			const float EngineRpmDiff = FMath::Abs(Other.EngineRPM - Ref.EngineRPM);

			AddCheck(
				PositionDiffM <= T116PositionToleranceM,
				FString::Printf(TEXT("T116 %s：位移差 %.6f m 超过容差"), *PairLabel, PositionDiffM));
			AddCheck(
				VelocityDiffMps <= T116LinearVelocityToleranceMps,
				FString::Printf(TEXT("T116 %s：线速度差 %.6f m/s 超过容差"), *PairLabel, VelocityDiffMps));
			AddCheck(
				EngineRpmDiff <= T116EngineRpmTolerance,
				FString::Printf(TEXT("T116 %s：EngineRPM 差 %.6f 超过容差"), *PairLabel, EngineRpmDiff));

			AddMetric(MetricPrefix + TEXT("_position_disp_diff_m"), PositionDiffM);
			AddMetric(MetricPrefix + TEXT("_velocity_diff_mps"), VelocityDiffMps);
			AddMetric(MetricPrefix + TEXT("_rpm_diff"), EngineRpmDiff);

			const bool bWheelCountOk = Ref.Wheels.Num() == RoleWheelCount
				&& Other.Wheels.Num() == RoleWheelCount;
			AddCheck(bWheelCountOk, FString::Printf(TEXT("T116 %s：轮数不一致"), *PairLabel));
			if (!bWheelCountOk) { return; }

			for (int32 WheelIndex = 0; WheelIndex < RoleWheelCount; ++WheelIndex)
			{
				if (RefComponent->GetWheelStableId(WheelIndex) != OtherComponent->GetWheelStableId(WheelIndex))
				{
					AddCheck(false, FString::Printf(
						TEXT("T116 %s：槽位 %d 稳定标识不同（%d vs %d）"),
						*PairLabel,
						WheelIndex,
						RefComponent->GetWheelStableId(WheelIndex),
						OtherComponent->GetWheelStableId(WheelIndex)));
				}

				const FCirrovaWheelState& RefWheel = Ref.Wheels[WheelIndex];
				const FCirrovaWheelState& OtherWheel = Other.Wheels[WheelIndex];
				const float OmegaDiff = FMath::Abs(OtherWheel.Omega - RefWheel.Omega);
				const float SuspensionDiff = FMath::Abs(
					OtherWheel.SuspensionLength - RefWheel.SuspensionLength);
				const float SteeringDiff = FMath::Abs(
					OtherWheel.SteeringAngleDegrees - RefWheel.SteeringAngleDegrees);
				const float WheelAngleDiff = FMath::Abs(
					OtherWheel.WheelAngleRad - RefWheel.WheelAngleRad);
				AddCheck(
					OmegaDiff <= T116WheelOmegaToleranceRadPerSec,
					FString::Printf(TEXT("T116 %s：轮 %d Omega 差过大"), *PairLabel, WheelIndex));
				AddCheck(
					SuspensionDiff <= T116SuspensionToleranceM,
					FString::Printf(TEXT("T116 %s：轮 %d 悬挂长度差过大"), *PairLabel, WheelIndex));
				AddCheck(
					SteeringDiff <= T116SteeringToleranceDeg,
					FString::Printf(TEXT("T116 %s：轮 %d 转向角差过大"), *PairLabel, WheelIndex));
				AddCheck(
					WheelAngleDiff <= T116WheelAngleToleranceRad,
					FString::Printf(TEXT("T116 %s：轮 %d 累积轮角差过大"), *PairLabel, WheelIndex));
				AddCheck(
					RefWheel.bInContact == OtherWheel.bInContact,
					FString::Printf(TEXT("T116 %s：轮 %d 接地状态不同"), *PairLabel, WheelIndex));
			}
		}

		static constexpr int32 V2RoleCount = 3;

		TArray<TWeakObjectPtr<AActor>> OwnedActors;
		TStrongObjectPtr<UCirrovaVehicleDefinition> DefinitionShared;
		TStrongObjectPtr<UCirrovaVehicleDefinition> DefinitionV2;
		ACirrovaTestDefinitionActorA* Actors[3] = { nullptr, nullptr, nullptr };
		UCirrovaVehicleComponent* Components[3] = { nullptr, nullptr, nullptr };
		FVector InitialLocations[3] = { FVector::ZeroVector, FVector::ZeroVector, FVector::ZeroVector };
		FTopologyRecord StartTopology[3];

		FName V2RoleNames[V2RoleCount];
		int64 V2RoleStableIds[V2RoleCount] = { 0, 0, 0 };
		FCirrovaRoleHandle V2Handles[V2RoleCount];
		bool bV2Resolved[V2RoleCount] = { false, false, false };
		FCirrovaRoleHandle V1Handle;
		bool bV1HandleValid = false;
		ECirrovaRoleQueryResult V1LastResolve = ECirrovaRoleQueryResult::Unavailable;
		ECirrovaRoleQueryResult V1RawStatus = ECirrovaRoleQueryResult::Unavailable;
		ECirrovaRoleQueryResult V1PresStatus = ECirrovaRoleQueryResult::Unavailable;
		FCirrovaWheelRoleSample V1RawSample;
		FCirrovaWheelRoleSample V1PresSample;
		ECirrovaRoleQueryResult V2LastResolve[V2RoleCount] = {
			ECirrovaRoleQueryResult::Unavailable,
			ECirrovaRoleQueryResult::Unavailable,
			ECirrovaRoleQueryResult::Unavailable
		};
		ECirrovaRoleQueryResult V2RawStatus[V2RoleCount] = {
			ECirrovaRoleQueryResult::Unavailable,
			ECirrovaRoleQueryResult::Unavailable,
			ECirrovaRoleQueryResult::Unavailable
		};
		ECirrovaRoleQueryResult V2PresStatus[V2RoleCount] = {
			ECirrovaRoleQueryResult::Unavailable,
			ECirrovaRoleQueryResult::Unavailable,
			ECirrovaRoleQueryResult::Unavailable
		};
		FCirrovaWheelRoleSample V2RawSamples[V2RoleCount];
		FCirrovaWheelRoleSample V2PresSamples[V2RoleCount];

		float PhaseStartElapsed = 0.0f;
		bool bCompleted = false;
		int32 ObserveFrames = 0;
		int32 V1ResolveCalls = 0;
		int32 V1ReadCalls = 0;
		int32 V1RawValidSamples = 0;
		int32 V1PresValidSamples = 0;
		int32 V2ResolveCalls = 0;
		int32 V2ReadCalls = 0;
		int32 V2RawValidSamples = 0;
		int32 V2PresValidSamples = 0;
	};
#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateRoleScenario(const FString& Name)
{
	if (Name == TEXT("T115")) { return MakeUnique<FT115RoleContractScenario>(); }
	if (Name == TEXT("T116")) { return MakeUnique<FT116RoleObserverScenario>(); }
	return nullptr;
}
