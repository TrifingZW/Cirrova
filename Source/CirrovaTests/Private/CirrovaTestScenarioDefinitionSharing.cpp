#include "CirrovaTestScenarios.h"

#include "CirrovaObservation.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleSocket.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SceneComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
#pragma region 常量与通用辅助
	constexpr int32 DefinitionWheelCount = 4;
	constexpr int32 DefinitionStableIds[DefinitionWheelCount] = {17, 18, 19, 20};
	const TCHAR* const ComponentMountNames[2] = {
		TEXT("MountComponentBFL"),
		TEXT("MountComponentBFR")
	};
	const TCHAR* const SocketNameRL = TEXT("MountSocketBRL");

	// 组件来源安装位姿经「组件世界变换 → 底盘世界变换逆变换」转换；单精度旋转/平移往返会引入极小数值误差，故位置容差取 1e-3 cm。
	constexpr float MountLocationToleranceCm = 1e-3f;
	constexpr float PoseRotationTolerance = 1e-4f;
	constexpr float TravelTolerance = 1e-4f;
	constexpr float RestLengthTolerance = 1e-4f;
	constexpr float RadiusTolerance = 1e-3f;
	constexpr float DefaultWheelRadiusCm = 35.0f;
	constexpr float StiffnessEditDelta = 10.0f;

	constexpr float AThrottle = 0.55f;
	constexpr float ASteering = 0.2f;
	constexpr float BThrottle = 0.35f;
	constexpr float BSteering = -0.25f;
	constexpr int32 DriveGear = 1;

	constexpr float SettleSeconds = 0.25f;
	constexpr float DriveSeconds = 1.2f;
	constexpr float FreezeWaitSeconds = 0.25f;
	constexpr float InitialReadyTimeoutSeconds = 6.0f;
	constexpr float SampleWaitTimeoutSeconds = 3.0f;
	constexpr float MinDisplacementM = 0.1f;
	constexpr float MinFreezeDisplacementM = 0.01f;
	constexpr float MinShortMotionM = 0.002f;
	constexpr float MinSteerDifferenceDeg = 0.5f;
	constexpr float MinSpeedDifferenceKmh = 0.02f;
	constexpr float MinDisplacementDifferenceCm = 5.0f;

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

	FName WheelRoleName(const int32 Index)
	{
		switch (Index)
		{
		case 0: return FName(TEXT("FrontLeft"));
		case 1: return FName(TEXT("FrontRight"));
		case 2: return FName(TEXT("RearLeft"));
		case 3: return FName(TEXT("RearRight"));
		default: return NAME_None;
		}
	}

	FVector InitialWheelLocation(const int32 Index)
	{
		switch (Index)
		{
		case 0: return FVector(140.0f, -80.0f, 0.0f);
		case 1: return FVector(140.0f, 80.0f, 0.0f);
		case 2: return FVector(-140.0f, -80.0f, 0.0f);
		case 3: return FVector(-140.0f, 80.0f, 0.0f);
		default: return FVector::ZeroVector;
		}
	}

	TArray<FVector> MakeInitialExpectedLocations()
	{
		TArray<FVector> Locations;
		Locations.Reserve(DefinitionWheelCount);
		for (int32 Index = 0; Index < DefinitionWheelCount; ++Index)
		{
			Locations.Add(InitialWheelLocation(Index));
		}
		return Locations;
	}

	FVector EditedFLRelativeLocation()
	{
		return FVector(155.0f, -85.0f, 2.0f);
	}

	FVector EditedSocketLocation()
	{
		return FVector(-145.0f, -85.0f, 1.0f);
	}

	// 与 FCirrovaDefinitionCompiler 的 ConvertWorldToChassisLocal 保持同一转换语义。
	FTransform ToChassisLocal(const FTransform& ChassisWorld, const FTransform& SourceWorld)
	{
		const FVector LocalLocation = ChassisWorld.InverseTransformPosition(SourceWorld.GetLocation());
		const FQuat LocalRotation = ChassisWorld.GetRotation().Inverse() * SourceWorld.GetRotation();
		return FTransform(LocalRotation, LocalLocation, FVector::OneVector);
	}

	bool IsRotationNearIdentity(const FQuat& Rotation)
	{
		return FMath::Abs(Rotation.W) >= 1.0f - PoseRotationTolerance;
	}

	bool IsFiniteVector3(const FVector& Vector)
	{
		return FMath::IsFinite(Vector.X) && FMath::IsFinite(Vector.Y) && FMath::IsFinite(Vector.Z);
	}

	bool IsTelemetryFinite(const FCirrovaVehicleTelemetry& Telemetry)
	{
		return Telemetry.bValid
			&& FMath::IsFinite(Telemetry.SpeedKmh)
			&& FMath::IsFinite(Telemetry.SpeedMph)
			&& FMath::IsFinite(Telemetry.EngineRPM)
			&& FMath::IsFinite(Telemetry.EngineMaxRPM)
			&& FMath::IsFinite(Telemetry.EngineRPMRatio)
			&& FMath::IsFinite(Telemetry.EngineTorque)
			&& FMath::IsFinite(Telemetry.ClutchEngagement)
			&& FMath::IsFinite(Telemetry.TCSModulation);
	}

	bool AreWheelStatesFinite(const UCirrovaVehicleComponent* Component)
	{
		if (!Component) { return false; }
		const TArray<FCirrovaWheelState>& States = Component->GetWheelStates();
		if (States.Num() != DefinitionWheelCount) { return false; }
		for (const FCirrovaWheelState& State : States)
		{
			if (!FMath::IsFinite(State.SteeringAngleDegrees)
				|| !FMath::IsFinite(State.WheelAngleRad)
				|| !FMath::IsFinite(State.SuspensionLength)
				|| !FMath::IsFinite(State.Omega)
				|| !FMath::IsFinite(State.Radius)
				|| !FMath::IsFinite(State.MaxLength))
			{
				return false;
			}
		}
		return true;
	}

	int32 FindDefinitionWheelConfigIndex(const UCirrovaVehicleComponent* Component, const int32 StableId)
	{
		if (!Component) { return INDEX_NONE; }
		for (int32 Index = 0; Index < Component->WheelConfigs.Num(); ++Index)
		{
			const FCirrovaWheelConfig& Config = Component->WheelConfigs[Index];
			const int32 EffectiveId = Config.StableId >= 0 ? Config.StableId : Index;
			if (EffectiveId == StableId) { return Index; }
		}
		return INDEX_NONE;
	}

	int32 FindMountBindingIndex(const TArray<FCirrovaRoleMountBinding>& Bindings, const FName RoleName)
	{
		for (int32 Index = 0; Index < Bindings.Num(); ++Index)
		{
			if (Bindings[Index].RoleName == RoleName) { return Index; }
		}
		return INDEX_NONE;
	}

	bool HasErrorDiagnostic(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
	{
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { return true; }
		}
		return false;
	}

	bool HasDiagnostic(
		const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics,
		const FName Code,
		const FName RoleName
	)
	{
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (!Diagnostic.IsError()) { continue; }
			if (Diagnostic.Code != Code) { continue; }
			if (!RoleName.IsNone() && Diagnostic.RoleName != RoleName) { continue; }
			return true;
		}
		return false;
	}

	bool TopologyEqual(const FCirrovaRoleTopologySnapshot& Left, const FCirrovaRoleTopologySnapshot& Right)
	{
		return Left.GraphEdgeCount == Right.GraphEdgeCount
			&& Left.GraphPortCount == Right.GraphPortCount
			&& Left.RotationalIslandCount == Right.RotationalIslandCount;
	}
#pragma endregion

	class FT118DefinitionSharingScenario final : public FCirrovaTestScenario
	{
	public:
		FT118DefinitionSharingScenario()
			: FCirrovaTestScenario(TEXT("T118"), 30.0f)
		{
		}

		~FT118DefinitionSharingScenario() override
		{
			if (ACirrovaTestDefinitionActorA* Actor = ActorA.Get())
			{
				if (IsValid(Actor)) { Actor->Destroy(); }
			}
			ActorA.Reset();
			if (ACirrovaTestDefinitionActorB* Actor = ActorB.Get())
			{
				if (IsValid(Actor)) { Actor->Destroy(); }
			}
			ActorB.Reset();
		}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			UWorld* World = Harness.GetWorld();
			AddCheck(World != nullptr, TEXT("T118 缺少测试世界"));
			if (!World)
			{
				Complete(TEXT("T118 初始化失败"));
				return;
			}

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			ACirrovaTestGround* GroundActor = Harness.SpawnGround(Ground);
			AddCheck(GroundActor != nullptr, TEXT("T118 地面夹具创建失败"));
			if (!GroundActor)
			{
				Complete(TEXT("T118 初始化失败"));
				return;
			}

			UCirrovaVehicleDefinition* Definition =
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage());
			AddCheck(Definition != nullptr, TEXT("T118 临时定义资产创建失败"));
			if (!Definition)
			{
				Complete(TEXT("T118 初始化失败"));
				return;
			}
			DefinitionAsset = TStrongObjectPtr<UCirrovaVehicleDefinition>(Definition);
			InitialFrontStiffness = Definition->WheelConfigs.IsValidIndex(0)
				? Definition->WheelConfigs[0].SuspensionStiffness
				: 0.0f;
			InitialExpectedLocations = MakeInitialExpectedLocations();
			EditedExpectedLocations = InitialExpectedLocations;

			FCirrovaTestDefinitionActorSetup SetupA;
			SetupA.CustomizeComponent = [Definition](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.VehicleDefinition = Definition;
				CirrovaTestDefinition::SetDefaultMountBindings(Vehicle, true);
			};

			FCirrovaTestDefinitionActorSetup SetupB;
			SetupB.CustomizeComponent = [this, Definition](UCirrovaVehicleComponent& Vehicle)
			{
				// 在组件 BeginPlay 自动解析前抓取应用前基线（旧轮配置与设置哈希）。
				BaselineBWheelConfigs = Vehicle.WheelConfigs;
				BaselineBSettingsHash = Vehicle.GetResolvedSettingsHash();

				ACirrovaTestDefinitionActorB* Owner = Cast<ACirrovaTestDefinitionActorB>(Vehicle.GetOwner());
				USceneComponent* MountBFL = Owner
					? Owner->GetMountComponent(FName(ComponentMountNames[0]))
					: nullptr;
				USceneComponent* MountBFR = Owner
					? Owner->GetMountComponent(FName(ComponentMountNames[1]))
					: nullptr;

				Vehicle.Sockets.Reset();
				FCirrovaVehicleSocket SocketRL;
				SocketRL.SocketName = FName(SocketNameRL);
				SocketRL.RelativeLocation = InitialWheelLocation(2);
				SocketRL.RelativeRotation = FRotator::ZeroRotator;
				Vehicle.Sockets.Add(SocketRL);

				Vehicle.RoleMountBindings.Reset();
				Vehicle.RoleMountBindings.Add(CirrovaTestDefinition::MakeComponentMountBinding(
					WheelRoleName(0),
					MountBFL
				));
				Vehicle.RoleMountBindings.Add(CirrovaTestDefinition::MakeComponentMountBinding(
					WheelRoleName(1),
					MountBFR
				));
				Vehicle.RoleMountBindings.Add(CirrovaTestDefinition::MakeSocketMountBinding(
					WheelRoleName(2),
					FName(SocketNameRL),
					nullptr
				));
				Vehicle.RoleMountBindings.Add(CirrovaTestDefinition::MakeExplicitMountBinding(
					WheelRoleName(3),
					InitialWheelLocation(3)
				));
				Vehicle.VehicleDefinition = Definition;
			};

			const FTransform TransformA = Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -12.0f);
			const FTransform TransformB = Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 12.0f);

			ACirrovaTestDefinitionActorA* NewActorA = World->SpawnActorDeferred<ACirrovaTestDefinitionActorA>(
				ACirrovaTestDefinitionActorA::StaticClass(),
				TransformA,
				nullptr,
				nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn
			);
			AddCheck(NewActorA != nullptr, TEXT("T118 ActorA 创建失败"));
			if (!NewActorA)
			{
				Complete(TEXT("T118 初始化失败"));
				return;
			}
			NewActorA->Configure(SetupA);
			NewActorA->FinishSpawning(TransformA);
			ActorA = NewActorA;

			ACirrovaTestDefinitionActorB* NewActorB = World->SpawnActorDeferred<ACirrovaTestDefinitionActorB>(
				ACirrovaTestDefinitionActorB::StaticClass(),
				TransformB,
				nullptr,
				nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn
			);
			AddCheck(NewActorB != nullptr, TEXT("T118 ActorB 创建失败"));
			if (!NewActorB)
			{
				Complete(TEXT("T118 初始化失败"));
				return;
			}
			NewActorB->Configure(SetupB);
			NewActorB->FinishSpawning(TransformB);
			ActorB = NewActorB;

			UCirrovaVehicleComponent* CompA = NewActorA->GetVehicleComponent();
			UCirrovaVehicleComponent* CompB = NewActorB->GetVehicleComponent();
			AddCheck(CompA != nullptr && CompB != nullptr, TEXT("T118 A/B 载具组件获取失败"));
			if (!CompA || !CompB)
			{
				Complete(TEXT("T118 初始化失败"));
				return;
			}

			bAutoResolvedA = CompA->HasActiveVehicleDefinition()
				&& CompA->GetActiveVehicleDefinition() == Definition;
			bAutoResolvedB = CompB->HasActiveVehicleDefinition()
				&& CompB->GetActiveVehicleDefinition() == Definition;
			AddMetric(TEXT("t118_auto_resolved_a"), bAutoResolvedA ? 1.0 : 0.0);
			AddMetric(TEXT("t118_auto_resolved_b"), bAutoResolvedB ? 1.0 : 0.0);
			AddMetric(TEXT("t118_auto_definition_error_count_a"), HasErrorDiagnostic(CompA->GetDefinitionDiagnostics()) ? 1.0 : 0.0);
			AddMetric(TEXT("t118_auto_definition_error_count_b"), HasErrorDiagnostic(CompB->GetDefinitionDiagnostics()) ? 1.0 : 0.0);

			Phase = EPhase::Initializing;
			PhaseStartElapsed = Elapsed;
		}

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (Phase == EPhase::Finished) { return; }

			ACirrovaTestDefinitionActorA* LocalA = ActorA.Get();
			ACirrovaTestDefinitionActorB* LocalB = ActorB.Get();
			if (!IsValid(LocalA) || !IsValid(LocalB))
			{
				AbortWithCheck(TEXT("T118 场景生成 Actor 丢失"));
				return;
			}
			UCirrovaVehicleComponent* CompA = LocalA->GetVehicleComponent();
			UCirrovaVehicleComponent* CompB = LocalB->GetVehicleComponent();
			if (!CompA || !CompB)
			{
				AbortWithCheck(TEXT("T118 场景载具组件丢失"));
				return;
			}

			const float PhaseTime = Elapsed - PhaseStartElapsed;
			switch (Phase)
			{
			case EPhase::Initializing:
				ApplyFallbackIfNeeded(CompA, CompB);
				if (!CompA->HasActiveVehicleDefinition() || !CompB->HasActiveVehicleDefinition()
					|| CompA->GetActiveVehicleDefinition() != DefinitionAsset.Get()
					|| CompB->GetActiveVehicleDefinition() != DefinitionAsset.Get())
				{
					if (PhaseTime > InitialReadyTimeoutSeconds)
					{
						AbortWithCheck(TEXT("T118 等待 BeginPlay 自动解析资产超时"));
					}
					return;
				}
				if (PhaseTime > InitialReadyTimeoutSeconds)
				{
					AbortWithCheck(TEXT("T118 等待初始物理布局与有效角色样本超时"));
					return;
				}
				{
					FCirrovaRoleHandle ReadyA;
					FCirrovaRoleHandle ReadyB;
					bool bFatalA = false;
					bool bFatalB = false;
					const bool bReadyA = TryGetReadyHandle(CompA, ReadyA, TEXT("T118 A 初始"), bFatalA);
					const bool bReadyB = TryGetReadyHandle(CompB, ReadyB, TEXT("T118 B 初始"), bFatalB);
					if (bFatalA || bFatalB)
					{
						Complete(TEXT("T118 初始角色观测不可恢复"));
						return;
					}
					if (!bReadyA || !bReadyB) { return; }
					HandleA = ReadyA;
					HandleB = ReadyB;
				}
				RunInitialStructureChecks(LocalA, LocalB, CompA, CompB);
				if (IsFinished()) { return; }
				Phase = EPhase::Settling;
				PhaseStartElapsed = Elapsed;
				return;

			case EPhase::Settling:
				if (PhaseTime < SettleSeconds) { return; }
				LocalA->SetInputs(AThrottle, ASteering, 0.0f, DriveGear);
				LocalB->SetInputs(BThrottle, BSteering, 0.0f, DriveGear);
				DriveStartLocationA = LocalA->GetChassis()
					? LocalA->GetChassis()->GetComponentLocation()
					: FVector::ZeroVector;
				DriveStartLocationB = LocalB->GetChassis()
					? LocalB->GetChassis()->GetComponentLocation()
					: FVector::ZeroVector;
				AddMetric(TEXT("t118_drive_start_x_a"), DriveStartLocationA.X);
				AddMetric(TEXT("t118_drive_start_y_a"), DriveStartLocationA.Y);
				AddMetric(TEXT("t118_drive_start_x_b"), DriveStartLocationB.X);
				AddMetric(TEXT("t118_drive_start_y_b"), DriveStartLocationB.Y);
				Phase = EPhase::Driving;
				PhaseStartElapsed = Elapsed;
				return;

			case EPhase::Driving:
				if (PhaseTime < DriveSeconds) { return; }
				{
					bool bFatal = false;
					const bool bSamplesA = QueryRoleSamplesReady(CompA, HandleA, TEXT("T118 A 驱动"), bFatal);
					const bool bSamplesB = QueryRoleSamplesReady(CompB, HandleB, TEXT("T118 B 驱动"), bFatal);
					if (bFatal)
					{
						Complete(TEXT("T118 驱动阶段角色样本不可恢复"));
						return;
					}
					if (!bSamplesA || !bSamplesB)
					{
						if (PhaseTime > DriveSeconds + SampleWaitTimeoutSeconds)
						{
							AbortWithCheck(TEXT("T118 驱动阶段等待角色样本超时"));
						}
						return;
					}
				}
				EvaluateDriveStage(LocalA, LocalB, CompA, CompB);
				if (IsFinished()) { return; }
				EditBMountSources(LocalB, CompB);
				if (IsFinished()) { return; }
				FreezeStartLocationA = LocalA->GetChassis()
					? LocalA->GetChassis()->GetComponentLocation()
					: FVector::ZeroVector;
				FreezeStartLocationB = LocalB->GetChassis()
					? LocalB->GetChassis()->GetComponentLocation()
					: FVector::ZeroVector;
				Phase = EPhase::FreezeWait;
				PhaseStartElapsed = Elapsed;
				return;

			case EPhase::FreezeWait:
				if (PhaseTime < FreezeWaitSeconds) { return; }
				{
					bool bFatal = false;
					const bool bSamplesA = QueryRoleSamplesReady(CompA, HandleA, TEXT("T118 A 冻结等待"), bFatal);
					const bool bSamplesB = QueryRoleSamplesReady(CompB, HandleB, TEXT("T118 B 冻结等待"), bFatal);
					if (bFatal)
					{
						Complete(TEXT("T118 冻结等待角色样本不可恢复"));
						return;
					}
					if (!bSamplesA || !bSamplesB)
					{
						if (PhaseTime > FreezeWaitSeconds + SampleWaitTimeoutSeconds)
						{
							Fail(TEXT("T118 冻结等待角色样本超时"));
						}
						return;
					}
				}
				VerifyFrozenMountEdit(LocalA, LocalB, CompA, CompB);
				if (IsFinished()) { return; }
				FillEditedExpectedLocations(LocalB, CompB, EditedExpectedLocations, TEXT("T118 B 重应用前"));
				AddCheck(
					FVector::Dist(EditedExpectedLocations[0], InitialExpectedLocations[0]) > 1.0f,
					TEXT("T118 B 编辑后 FrontLeft 预期位姿未变化")
				);
				AddCheck(
					FVector::Dist(EditedExpectedLocations[2], InitialExpectedLocations[2]) > 1.0f,
					TEXT("T118 B 编辑后 RearLeft Socket 预期位姿未变化")
				);
				AddCheck(
					FVector::Dist(EditedExpectedLocations[1], InitialExpectedLocations[1]) <= 0.1f,
					TEXT("T118 B 未编辑 FrontRight 的预期位姿漂移过大")
				);
				if (IsFinished()) { return; }
				ReapplyStartLocationA = LocalA->GetChassis()
					? LocalA->GetChassis()->GetComponentLocation()
					: FVector::ZeroVector;

				// 安装位姿不在解析设置枚举内：同步调整同一临时定义资产的解析设置可见参数（悬挂刚度），
				// 以便在重新应用后验证设置哈希按新配置刷新，同时保持后续清除可恢复应用前基线。
				if (DefinitionAsset->WheelConfigs.IsValidIndex(0))
				{
					DefinitionAsset->WheelConfigs[0].SuspensionStiffness =
						InitialFrontStiffness + StiffnessEditDelta;
				}
				EditedFrontStiffness = DefinitionAsset->WheelConfigs.IsValidIndex(0)
					? DefinitionAsset->WheelConfigs[0].SuspensionStiffness
					: 0.0f;
				AddCheck(
					!HasErrorDiagnostic(CompB->ValidateVehicleDefinition(DefinitionAsset.Get())),
					TEXT("T118 编辑安装源与临时资产后定义校验出现 Error")
				);

				{
					TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
					const bool bApplied = CompB->TryApplyVehicleDefinition(DefinitionAsset.Get(), ApplyDiags);
					VerifyReapplyImmediate(LocalA, LocalB, CompA, CompB, bApplied, ApplyDiags);
					if (IsFinished()) { return; }
				}
				Phase = EPhase::WaitReapplySample;
				PhaseStartElapsed = Elapsed;
				return;

			case EPhase::WaitReapplySample:
				{
					bool bFatalA = false;
					bool bFatalB = false;
					const bool bSamplesA = QueryRoleSamplesReady(CompA, HandleA, TEXT("T118 A 重应用后"), bFatalA);
					const bool bSamplesB = QueryRoleSamplesReady(CompB, HandleBNew, TEXT("T118 B 重应用后"), bFatalB);
					if (bFatalA || bFatalB)
					{
						Complete(TEXT("T118 重应用后角色样本不可恢复"));
						return;
					}
					if (!bSamplesA || !bSamplesB)
					{
						if (PhaseTime > SampleWaitTimeoutSeconds)
						{
							AbortWithCheck(TEXT("T118 B 重应用后等待角色样本超时"));
						}
						return;
					}
				}
				VerifyReapplySamplesAndRunIsolation(LocalA, LocalB, CompA, CompB);
				return;

			case EPhase::WaitRecoverySample:
				{
					bool bFatalA = false;
					bool bFatalB = false;
					const bool bSamplesA = QueryRoleSamplesReady(CompA, HandleA, TEXT("T118 A 恢复重应用后"), bFatalA);
					const bool bSamplesB = QueryRoleSamplesReady(CompB, HandleBRecovery, TEXT("T118 B 恢复重应用后"), bFatalB);
					if (bFatalA || bFatalB)
					{
						Complete(TEXT("T118 恢复重应用后角色样本不可恢复"));
						return;
					}
					if (!bSamplesA || !bSamplesB)
					{
						if (PhaseTime > SampleWaitTimeoutSeconds)
						{
							AbortWithCheck(TEXT("T118 B 恢复重应用后等待角色样本超时"));
						}
						return;
					}
				}
				EvaluateRecoveryAndFinish(LocalA, LocalB, CompA, CompB);
				return;

			default:
				return;
			}
		}

	private:
		enum class EPhase : uint8
		{
			Initializing,
			Settling,
			Driving,
			FreezeWait,
			WaitReapplySample,
			WaitRecoverySample,
			Finished
		};

		void AbortWithCheck(const FString& Reason)
		{
			AddCheck(false, Reason);
			Complete(TEXT("T118 存在失败项"));
		}

		void ApplyFallbackIfNeeded(UCirrovaVehicleComponent* CompA, UCirrovaVehicleComponent* CompB)
		{
			if (bFallbackChecked) { return; }
			bFallbackChecked = true;

			if (CompA && !CompA->HasActiveVehicleDefinition())
			{
				TArray<FCirrovaDefinitionDiagnostic> Diags;
				const bool bApplied = CompA->TryApplyVehicleDefinition(DefinitionAsset.Get(), Diags);
				AddMetric(TEXT("t118_a_fallback_apply"), bApplied ? 1.0 : 0.0);
				AddCheck(bApplied, TEXT("T118 A BeginPlay 未自动解析且首帧回退 TryApply 失败"));
			}
			if (CompB && !CompB->HasActiveVehicleDefinition())
			{
				TArray<FCirrovaDefinitionDiagnostic> Diags;
				const bool bApplied = CompB->TryApplyVehicleDefinition(DefinitionAsset.Get(), Diags);
				AddMetric(TEXT("t118_b_fallback_apply"), bApplied ? 1.0 : 0.0);
				AddCheck(bApplied, TEXT("T118 B BeginPlay 未自动解析且首帧回退 TryApply 失败"));
			}
		}

		bool TryGetReadyHandle(
			UCirrovaVehicleComponent* Component,
			FCirrovaRoleHandle& OutHandle,
			const FString& Context,
			bool& bOutFatal
		)
		{
			OutHandle = FCirrovaRoleHandle();
			bOutFatal = false;
			if (!Component || !Component->HasActiveVehicleDefinition()) { return false; }
			if (Component->GetWheelStableId(0) == -1) { return false; }

			FCirrovaRoleHandle Resolved;
			const ECirrovaRoleQueryResult ResolveResult = Component->ResolveWheelRole(
				WheelRoleName(0),
				Resolved
			);
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved) { return false; }

			if (!QueryRoleSamplesReady(Component, Resolved, Context, bOutFatal)) { return false; }
			OutHandle = Resolved;
			return true;
		}

		bool QueryRoleSamplesReady(
			UCirrovaVehicleComponent* Component,
			const FCirrovaRoleHandle& Handle,
			const FString& Context,
			bool& bOutFatal
		)
		{
			bOutFatal = false;
			if (!Component || !Handle.IsSet())
			{
				AddCheck(false, FString::Printf(TEXT("%s：角色句柄无效"), *Context));
				bOutFatal = true;
				return false;
			}

			FCirrovaWheelRoleSample RawSample;
			FCirrovaWheelRoleSample PresSample;
			const ECirrovaRoleQueryResult RawResult = Component->ReadWheelRoleRaw(Handle, RawSample);
			const ECirrovaRoleQueryResult PresResult = Component->ReadWheelRolePresentation(Handle, PresSample);
			if (RawResult == ECirrovaRoleQueryResult::SampleValid
				&& PresResult == ECirrovaRoleQueryResult::SampleValid)
			{
				return true;
			}
			if (IsFatalRoleResult(RawResult) || IsFatalRoleResult(PresResult))
			{
				AddCheck(false, FString::Printf(
					TEXT("%s：等待角色样本进入不可恢复状态（原始 %s，表现 %s）"),
					*Context,
					RoleResultText(RawResult),
					RoleResultText(PresResult)
				));
				bOutFatal = true;
			}
			return false;
		}

		bool ResolveFrontLeft(
			UCirrovaVehicleComponent* Component,
			FCirrovaRoleHandle& OutHandle,
			const FString& Context
		)
		{
			OutHandle = FCirrovaRoleHandle();
			if (!Component)
			{
				AddCheck(false, FString::Printf(TEXT("%s：载具组件为空"), *Context));
				return false;
			}
			const ECirrovaRoleQueryResult QueryResult = Component->ResolveWheelRole(
				WheelRoleName(0),
				OutHandle
			);
			AddCheck(
				QueryResult == ECirrovaRoleQueryResult::HandleResolved,
				FString::Printf(
					TEXT("%s：FrontLeft 角色解析返回 %s，期望 HandleResolved"),
					*Context,
					RoleResultText(QueryResult)
				)
			);
			if (QueryResult != ECirrovaRoleQueryResult::HandleResolved) { return false; }
			AddCheck(
				OutHandle.ProviderStableId == DefinitionStableIds[0],
				FString::Printf(
					TEXT("%s：FrontLeft 提供者稳定标识 %lld != %d"),
					*Context,
					static_cast<long long>(OutHandle.ProviderStableId),
					DefinitionStableIds[0]
				)
			);
			return true;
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
				AddCheck(false, FString::Printf(TEXT("%s %s：组件为空"), *Context, ViewText));
				return false;
			}

			bool bOk = true;
			const auto Check = [this, &bOk, &Context, ViewText](const bool bCondition, const FString& Detail)
			{
				if (bCondition) { return; }
				bOk = false;
				AddCheck(false, FString::Printf(TEXT("%s %s：%s"), *Context, ViewText, *Detail));
			};

			FCirrovaWheelRoleSample Sample;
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
				*Handle.RoleName.ToString()
			));
			Check(Sample.ProviderStableId == Handle.ProviderStableId, FString::Printf(
				TEXT("样本稳定标识 %lld 与句柄 %lld 不一致"),
				static_cast<long long>(Sample.ProviderStableId),
				static_cast<long long>(Handle.ProviderStableId)
			));
			Check(Sample.WheelSlot == Handle.WheelSlot, FString::Printf(
				TEXT("样本槽位 %d 与句柄 %d 不一致"),
				Sample.WheelSlot,
				Handle.WheelSlot
			));
			Check(Sample.VehicleGeneration == Handle.VehicleGeneration, FString::Printf(
				TEXT("样本代次 %d 与句柄 %d 不一致"),
				Sample.VehicleGeneration,
				Handle.VehicleGeneration
			));
			Check(Sample.LayoutId == Handle.LayoutId, FString::Printf(
				TEXT("样本布局 %lld 与句柄 %lld 不一致"),
				static_cast<long long>(Sample.LayoutId),
				static_cast<long long>(Handle.LayoutId)
			));
			Check(Sample.bPresentation == bPresentation, FString::Printf(
				TEXT("bPresentation=%d，期望 %d"),
				Sample.bPresentation ? 1 : 0,
				bPresentation ? 1 : 0
			));
			Check(
				FMath::IsFinite(Sample.SampleTimeSeconds) && Sample.SampleTimeSeconds >= 0.0f,
				FString::Printf(TEXT("样本时间戳 %.6f 非法"), Sample.SampleTimeSeconds)
			);

			const int32 SlotById = Component->FindWheelIndexByStableId(Handle.ProviderStableId);
			Check(
				SlotById != INDEX_NONE && SlotById == Handle.WheelSlot,
				FString::Printf(
					TEXT("句柄槽位 %d 与按稳定标识查得槽位 %d 不一致"),
					Handle.WheelSlot,
					SlotById
				)
			);

			const TArray<FCirrovaWheelState>& WheelStates = Component->GetWheelStates();
			const TArray<FCirrovaInterpolatedWheelState>& Interpolated = Component->GetInterpolatedWheelStates();
			if (!WheelStates.IsValidIndex(Handle.WheelSlot) || !Interpolated.IsValidIndex(Handle.WheelSlot))
			{
				Check(false, FString::Printf(
					TEXT("槽位 %d 越界（原始轮态 %d，插值 %d）"),
					Handle.WheelSlot,
					WheelStates.Num(),
					Interpolated.Num()
				));
				return false;
			}

			const int32 ConfigIndex = FindDefinitionWheelConfigIndex(
				Component,
				static_cast<int32>(Handle.ProviderStableId)
			);
			Check(ConfigIndex != INDEX_NONE, FString::Printf(
				TEXT("未找到稳定标识 %lld 的有效轮配置"),
				static_cast<long long>(Handle.ProviderStableId)
			));
			if (ConfigIndex == INDEX_NONE) { return false; }
			const float ConfigRestLength = Component->WheelConfigs[ConfigIndex].SuspensionRestLength;

			const FCirrovaInterpolatedWheelState& Interp = Interpolated[Handle.WheelSlot];
			Check(
				FMath::IsNearlyEqual(Interp.RestLength, ConfigRestLength, RestLengthTolerance),
				FString::Printf(
					TEXT("插值 RestLength %.6f 与配置自由长度 %.6f 不一致"),
					Interp.RestLength,
					ConfigRestLength
				)
			);

			if (!bPresentation)
			{
				const FCirrovaWheelState& State = WheelStates[Handle.WheelSlot];
				Check(
					State.SteeringAngleDegrees == Sample.SteerAngleDegrees,
					FString::Printf(
						TEXT("转向角 %.6f != 原始遥测 %.6f"),
						Sample.SteerAngleDegrees,
						State.SteeringAngleDegrees
					)
				);
				Check(
					State.WheelAngleRad == Sample.SpinAngleRad,
					FString::Printf(
						TEXT("自转角 %.6f != 原始遥测 %.6f"),
						Sample.SpinAngleRad,
						State.WheelAngleRad
					)
				);
				Check(
					State.bInContact == Sample.bInContact,
					FString::Printf(
						TEXT("接地 %d != 原始遥测 %d"),
						Sample.bInContact ? 1 : 0,
						State.bInContact ? 1 : 0
					)
				);
				const float ExpectedTravel = ConfigRestLength - State.SuspensionLength;
				Check(
					FMath::IsFinite(Sample.TravelM)
						&& FMath::IsNearlyEqual(Sample.TravelM, ExpectedTravel, TravelTolerance),
					FString::Printf(
						TEXT("TravelM %.6f != 自由长度 %.6f - 弹簧长度 %.6f = %.6f"),
						Sample.TravelM,
						ConfigRestLength,
						State.SuspensionLength,
						ExpectedTravel
					)
				);
			}
			else
			{
				Check(
					Interp.SteeringAngleDegrees == Sample.SteerAngleDegrees,
					FString::Printf(
						TEXT("转向角 %.6f != 插值遥测 %.6f"),
						Sample.SteerAngleDegrees,
						Interp.SteeringAngleDegrees
					)
				);
				Check(
					Interp.WheelAngleRad == Sample.SpinAngleRad,
					FString::Printf(
						TEXT("自转角 %.6f != 插值遥测 %.6f"),
						Sample.SpinAngleRad,
						Interp.WheelAngleRad
					)
				);
				Check(
					Interp.bInContact == Sample.bInContact,
					FString::Printf(
						TEXT("接地 %d != 插值遥测 %d"),
						Sample.bInContact ? 1 : 0,
						Interp.bInContact ? 1 : 0
					)
				);
				const float ExpectedTravel = Interp.RestLength - Interp.SuspensionLength;
				Check(
					FMath::IsFinite(Sample.TravelM)
						&& FMath::IsNearlyEqual(Sample.TravelM, ExpectedTravel, TravelTolerance),
					FString::Printf(
						TEXT("TravelM %.6f != 插值 RestLength %.6f - 弹簧长度 %.6f = %.6f"),
						Sample.TravelM,
						Interp.RestLength,
						Interp.SuspensionLength,
						ExpectedTravel
					)
				);
			}

			if (OutSample) { *OutSample = Sample; }
			return bOk;
		}

		void RecordHashMetrics(const FString& Prefix, const uint64 Hash)
		{
			AddMetric(Prefix + TEXT("_low"), static_cast<double>(static_cast<uint32>(Hash)));
			AddMetric(Prefix + TEXT("_high"), static_cast<double>(static_cast<uint32>(Hash >> 32)));
		}

		void RecordPoseMetrics(
			const FString& Prefix,
			const FName RoleName,
			const FTransform& Pose
		)
		{
			const FVector Location = Pose.GetLocation();
			const FString RoleText = RoleName.ToString();
			AddMetric(FString::Printf(TEXT("%s_%s_x"), *Prefix, *RoleText), Location.X);
			AddMetric(FString::Printf(TEXT("%s_%s_y"), *Prefix, *RoleText), Location.Y);
			AddMetric(FString::Printf(TEXT("%s_%s_z"), *Prefix, *RoleText), Location.Z);
		}

		void CheckWheelConfigs(
			UCirrovaVehicleComponent* Component,
			const FString& Label,
			const TArray<FVector>& ExpectedLocations
		)
		{
			AddCheck(
				Component != nullptr && Component->WheelConfigs.Num() == DefinitionWheelCount,
				FString::Printf(
					TEXT("%s：轮配置数量 %d，期望 %d"),
					*Label,
					Component ? Component->WheelConfigs.Num() : -1,
					DefinitionWheelCount
				)
			);
			if (!Component || Component->WheelConfigs.Num() != DefinitionWheelCount
				|| ExpectedLocations.Num() != DefinitionWheelCount)
			{
				return;
			}

			for (int32 Index = 0; Index < DefinitionWheelCount; ++Index)
			{
				const int32 StableId = DefinitionStableIds[Index];
				const int32 ConfigIndex = FindDefinitionWheelConfigIndex(Component, StableId);
				AddCheck(ConfigIndex != INDEX_NONE, FString::Printf(
					TEXT("%s：缺少稳定标识 %d 的轮配置"),
					*Label,
					StableId
				));
				if (ConfigIndex == INDEX_NONE) { continue; }
				const FCirrovaWheelConfig& Config = Component->WheelConfigs[ConfigIndex];
				const float MountDistance = FVector::Dist(Config.MountLocation, ExpectedLocations[Index]);
				AddCheck(
					Config.StableId == StableId,
					FString::Printf(
						TEXT("%s：轮配置索引 %d 稳定标识 %d != %d"),
						*Label,
						ConfigIndex,
						Config.StableId,
						StableId
					)
				);
				AddCheck(
					MountDistance <= MountLocationToleranceCm,
					FString::Printf(
						TEXT("%s：稳定标识 %d 的 MountLocation %s 与预期 %s 距离 %.6f cm 超过容差"),
						*Label,
						StableId,
						*Config.MountLocation.ToString(),
						*ExpectedLocations[Index].ToString(),
						MountDistance
					)
				);
				AddCheck(
					FMath::IsNearlyEqual(Config.Radius, DefaultWheelRadiusCm, RadiusTolerance),
					FString::Printf(
						TEXT("%s：稳定标识 %d 的 Radius %.6f != %.6f"),
						*Label,
						StableId,
						Config.Radius,
						DefaultWheelRadiusCm
					)
				);
				AddCheck(
					Config.bSteerable == (Index < 2),
					FString::Printf(
						TEXT("%s：稳定标识 %d 的 bSteerable=%d，期望 %d"),
						*Label,
						StableId,
						Config.bSteerable ? 1 : 0,
						(Index < 2) ? 1 : 0
					)
				);
			}
		}

		void CheckSharedWheelParameters(UCirrovaVehicleComponent* CompA, UCirrovaVehicleComponent* CompB)
		{
			for (int32 Index = 0; Index < DefinitionWheelCount; ++Index)
			{
				const int32 StableId = DefinitionStableIds[Index];
				const int32 IndexA = FindDefinitionWheelConfigIndex(CompA, StableId);
				const int32 IndexB = FindDefinitionWheelConfigIndex(CompB, StableId);
				if (!CompA || !CompB
					|| !CompA->WheelConfigs.IsValidIndex(IndexA)
					|| !CompB->WheelConfigs.IsValidIndex(IndexB))
				{
					continue;
				}
				const FCirrovaWheelConfig& ConfigA = CompA->WheelConfigs[IndexA];
				const FCirrovaWheelConfig& ConfigB = CompB->WheelConfigs[IndexB];
				AddCheck(
					FMath::IsNearlyEqual(ConfigA.Radius, ConfigB.Radius, RadiusTolerance),
					FString::Printf(TEXT("T118 A/B 稳定标识 %d 的 Radius 不一致"), StableId)
				);
				AddCheck(
					ConfigA.bSteerable == ConfigB.bSteerable,
					FString::Printf(TEXT("T118 A/B 稳定标识 %d 的 bSteerable 不一致"), StableId)
				);
				AddCheck(
					FMath::IsNearlyEqual(ConfigA.SuspensionStiffness, ConfigB.SuspensionStiffness, 1e-3f),
					FString::Printf(
						TEXT("T118 A/B 稳定标识 %d 的 SuspensionStiffness 不一致：%.6f/%.6f"),
						StableId,
						ConfigA.SuspensionStiffness,
						ConfigB.SuspensionStiffness
					)
				);
				AddCheck(
					FMath::IsNearlyEqual(ConfigA.SuspensionRestLength, ConfigB.SuspensionRestLength, 1e-4f),
					FString::Printf(TEXT("T118 A/B 稳定标识 %d 的 SuspensionRestLength 不一致"), StableId)
				);
				AddCheck(
					FMath::IsNearlyEqual(ConfigA.WheelWidth, ConfigB.WheelWidth, 1e-4f),
					FString::Printf(TEXT("T118 A/B 稳定标识 %d 的 WheelWidth 不一致"), StableId)
				);
			}
		}

		void CheckResolvedPoses(
			UCirrovaVehicleComponent* Component,
			const FString& Label,
			const TArray<FVector>& ExpectedLocations,
			const FString& MetricPrefix
		)
		{
			if (!Component || ExpectedLocations.Num() != DefinitionWheelCount)
			{
				AddCheck(false, FString::Printf(TEXT("%s：载具组件或预期位姿表无效"), *Label));
				return;
			}
			for (int32 Index = 0; Index < DefinitionWheelCount; ++Index)
			{
				const FName RoleName = WheelRoleName(Index);
				FTransform Pose;
				const bool bHasPose = Component->TryGetResolvedRoleMountPose(RoleName, Pose);
				AddCheck(bHasPose, FString::Printf(
					TEXT("%s：角色 %s 缺少已冻结安装位姿"),
					*Label,
					*RoleName.ToString()
				));
				if (!bHasPose) { continue; }
				const float Distance = FVector::Dist(Pose.GetLocation(), ExpectedLocations[Index]);
				AddCheck(
					Distance <= MountLocationToleranceCm,
					FString::Printf(
						TEXT("%s：角色 %s 安装位姿 %s 与预期 %s 距离 %.6f cm 超过容差"),
						*Label,
						*RoleName.ToString(),
						*Pose.GetLocation().ToString(),
						*ExpectedLocations[Index].ToString(),
						Distance
					)
				);
				AddCheck(
					IsRotationNearIdentity(Pose.GetRotation()),
					FString::Printf(
						TEXT("%s：角色 %s 安装位姿旋转不是单位旋转（W=%.6f）"),
						*Label,
						*RoleName.ToString(),
						Pose.GetRotation().W
					)
				);
				if (!MetricPrefix.IsEmpty())
				{
					RecordPoseMetrics(MetricPrefix, RoleName, Pose);
				}
			}
		}

		void CheckEffectiveRoleBindings(UCirrovaVehicleComponent* Component, const FString& Label)
		{
			if (!Component)
			{
				AddCheck(false, FString::Printf(TEXT("%s：载具组件为空"), *Label));
				return;
			}
			for (int32 Index = 0; Index < DefinitionWheelCount; ++Index)
			{
				const FName RoleName = WheelRoleName(Index);
				FCirrovaEffectiveRoleBinding Binding;
				const bool bHasBinding = Component->TryGetEffectiveRoleBinding(RoleName, Binding);
				AddCheck(bHasBinding, FString::Printf(
					TEXT("%s：角色 %s 缺少有效提供者绑定"),
					*Label,
					*RoleName.ToString()
				));
				if (bHasBinding)
				{
					AddCheck(
						Binding.RoleName == RoleName && Binding.RoleType == ECirrovaRoleType::Wheel,
						FString::Printf(TEXT("%s：角色 %s 有效绑定身份不一致"), *Label, *RoleName.ToString())
					);
					AddCheck(
						Binding.Source == ECirrovaBindingSource::AssetDefault,
						FString::Printf(
							TEXT("%s：角色 %s 有效绑定来源 %d，期望 AssetDefault"),
							*Label,
							*RoleName.ToString(),
							static_cast<int32>(Binding.Source)
						)
					);
					AddCheck(
						Binding.Binding.ProviderKind == ECirrovaRoleProviderKind::Wheel
							&& Binding.Binding.StableId == DefinitionStableIds[Index],
						FString::Printf(
							TEXT("%s：角色 %s 有效绑定稳定标识 %lld，期望 %d"),
							*Label,
							*RoleName.ToString(),
							static_cast<long long>(Binding.Binding.StableId),
							DefinitionStableIds[Index]
						)
					);
				}

				FCirrovaRoleHandle Resolved;
				const ECirrovaRoleQueryResult ResolveResult = Component->ResolveWheelRole(RoleName, Resolved);
				AddCheck(
					ResolveResult == ECirrovaRoleQueryResult::HandleResolved,
					FString::Printf(
						TEXT("%s：角色 %s 解析返回 %s，期望 HandleResolved"),
						*Label,
						*RoleName.ToString(),
						RoleResultText(ResolveResult)
					)
				);
				if (ResolveResult == ECirrovaRoleQueryResult::HandleResolved)
				{
					AddCheck(
						Resolved.ProviderStableId == DefinitionStableIds[Index],
						FString::Printf(
							TEXT("%s：角色 %s 提供者稳定标识 %lld，期望 %d"),
							*Label,
							*RoleName.ToString(),
							static_cast<long long>(Resolved.ProviderStableId),
							DefinitionStableIds[Index]
						)
					);
					const int32 SlotById = Component->FindWheelIndexByStableId(Resolved.ProviderStableId);
					AddCheck(
						SlotById != INDEX_NONE && SlotById == Resolved.WheelSlot,
						FString::Printf(
							TEXT("%s：角色 %s 句柄槽位 %d 与稳定标识查得槽位 %d 不一致"),
							*Label,
							*RoleName.ToString(),
							Resolved.WheelSlot,
							SlotById
						)
					);
				}
			}
		}

		void CheckMountBindingStructure(
			ACirrovaTestDefinitionActorB* LocalB,
			UCirrovaVehicleComponent* CompA,
			UCirrovaVehicleComponent* CompB
		)
		{
			AddCheck(
				CompA->RoleMountBindings.Num() == DefinitionWheelCount,
				FString::Printf(TEXT("T118 A 安装绑定数量 %d，期望 %d"), CompA->RoleMountBindings.Num(), DefinitionWheelCount)
			);
			for (int32 Index = 0; Index < DefinitionWheelCount; ++Index)
			{
				const FName RoleName = WheelRoleName(Index);
				const int32 BindingIndex = FindMountBindingIndex(CompA->RoleMountBindings, RoleName);
				AddCheck(BindingIndex != INDEX_NONE, FString::Printf(
					TEXT("T118 A 缺少角色 %s 的安装绑定"),
					*RoleName.ToString()
				));
				if (BindingIndex == INDEX_NONE) { continue; }
				const FCirrovaRoleMountBinding& Binding = CompA->RoleMountBindings[BindingIndex];
				AddCheck(
					Binding.SourceKind == ECirrovaRoleMountSourceKind::ExplicitLocal,
					FString::Printf(TEXT("T118 A 角色 %s 安装来源不是 ExplicitLocal"), *RoleName.ToString())
				);
				AddCheck(
					Binding.Space == ECirrovaRoleMountSpace::ChassisLocal,
					FString::Printf(TEXT("T118 A 角色 %s 显式空间不是 ChassisLocal"), *RoleName.ToString())
				);
				AddCheck(
					FVector::Dist(Binding.LocalTransform.GetLocation(), InitialExpectedLocations[Index])
						<= MountLocationToleranceCm,
					FString::Printf(
						TEXT("T118 A 角色 %s 显式绑定位置 %s 与预期 %s 不一致"),
						*RoleName.ToString(),
						*Binding.LocalTransform.GetLocation().ToString(),
						*InitialExpectedLocations[Index].ToString()
					)
				);
				AddMetric(
					FString::Printf(TEXT("t118_a_mount_kind_%s"), *RoleName.ToString()),
					static_cast<double>(static_cast<int32>(Binding.SourceKind))
				);
			}

			AddCheck(
				CompB->RoleMountBindings.Num() == DefinitionWheelCount,
				FString::Printf(TEXT("T118 B 安装绑定数量 %d，期望 %d"), CompB->RoleMountBindings.Num(), DefinitionWheelCount)
			);
			int32 ComponentSourceCount = 0;
			int32 SocketSourceCount = 0;
			int32 ExplicitSourceCount = 0;
			for (int32 Index = 0; Index < DefinitionWheelCount; ++Index)
			{
				const FName RoleName = WheelRoleName(Index);
				const int32 BindingIndex = FindMountBindingIndex(CompB->RoleMountBindings, RoleName);
				AddCheck(BindingIndex != INDEX_NONE, FString::Printf(
					TEXT("T118 B 缺少角色 %s 的安装绑定"),
					*RoleName.ToString()
				));
				if (BindingIndex == INDEX_NONE) { continue; }
				const FCirrovaRoleMountBinding& Binding = CompB->RoleMountBindings[BindingIndex];
				const ECirrovaRoleMountSourceKind ExpectedKind = Index == 0 || Index == 1
					? ECirrovaRoleMountSourceKind::Component
					: (Index == 2 ? ECirrovaRoleMountSourceKind::Socket : ECirrovaRoleMountSourceKind::ExplicitLocal);
				AddCheck(
					Binding.SourceKind == ExpectedKind,
					FString::Printf(
						TEXT("T118 B 角色 %s 安装来源 %d，期望 %d"),
						*RoleName.ToString(),
						static_cast<int32>(Binding.SourceKind),
						static_cast<int32>(ExpectedKind)
					)
				);
				AddMetric(
					FString::Printf(TEXT("t118_b_mount_kind_%s"), *RoleName.ToString()),
					static_cast<double>(static_cast<int32>(Binding.SourceKind))
				);
				switch (ExpectedKind)
				{
				case ECirrovaRoleMountSourceKind::Component:
				{
					++ComponentSourceCount;
					USceneComponent* ExpectedSource = LocalB
						? LocalB->GetMountComponent(FName(ComponentMountNames[Index]))
						: nullptr;
					AddCheck(ExpectedSource != nullptr, FString::Printf(
						TEXT("T118 B 缺少组件安装源 %s"),
						ComponentMountNames[Index]
					));
					AddCheck(
						Binding.SourceComponent.Get() == ExpectedSource,
						FString::Printf(
							TEXT("T118 B 角色 %s 的组件来源 %s 与预期 %s 不一致"),
							*RoleName.ToString(),
							Binding.SourceComponent ? *Binding.SourceComponent->GetName() : TEXT("<null>"),
							ExpectedSource ? *ExpectedSource->GetName() : TEXT("<null>")
						)
					);
					break;
				}
				case ECirrovaRoleMountSourceKind::Socket:
				{
					++SocketSourceCount;
					AddCheck(
						Binding.SocketName == FName(SocketNameRL),
						FString::Printf(
							TEXT("T118 B 角色 %s 的 Socket 名 %s，期望 %s"),
							*RoleName.ToString(),
							*Binding.SocketName.ToString(),
							SocketNameRL
						)
					);
					AddCheck(
						Binding.SourceComponent == nullptr,
						TEXT("T118 B 角色 RearLeft 的 Socket 来源应使用组件 Sockets 表")
					);
					int32 SocketIndex = INDEX_NONE;
					for (int32 Candidate = 0; Candidate < CompB->Sockets.Num(); ++Candidate)
					{
						if (CompB->Sockets[Candidate].SocketName == FName(SocketNameRL))
						{
							SocketIndex = Candidate;
							break;
						}
					}
					AddCheck(SocketIndex != INDEX_NONE, FString::Printf(
						TEXT("T118 B 组件 Sockets 缺少 %s"),
						SocketNameRL
					));
					if (SocketIndex != INDEX_NONE)
					{
						AddCheck(
							FVector::Dist(CompB->Sockets[SocketIndex].RelativeLocation, InitialExpectedLocations[Index])
								<= MountLocationToleranceCm,
							FString::Printf(
								TEXT("T118 B Socket %s 相对位置 %s 与预期 %s 不一致"),
								SocketNameRL,
								*CompB->Sockets[SocketIndex].RelativeLocation.ToString(),
								*InitialExpectedLocations[Index].ToString()
							)
						);
					}
					break;
				}
				case ECirrovaRoleMountSourceKind::ExplicitLocal:
				{
					++ExplicitSourceCount;
					AddCheck(
						FVector::Dist(Binding.LocalTransform.GetLocation(), InitialExpectedLocations[Index])
							<= MountLocationToleranceCm,
						FString::Printf(
							TEXT("T118 B 角色 %s 显式绑定位置 %s 与预期 %s 不一致"),
							*RoleName.ToString(),
							*Binding.LocalTransform.GetLocation().ToString(),
							*InitialExpectedLocations[Index].ToString()
						)
					);
					break;
				}
				default:
					break;
				}
			}
			AddCheck(ComponentSourceCount >= 1, TEXT("T118 B 未使用 Component 安装来源"));
			AddCheck(SocketSourceCount >= 1, TEXT("T118 B 未使用 Socket 安装来源"));
			AddCheck(ExplicitSourceCount >= 1, TEXT("T118 B 未使用 ExplicitLocal 安装来源"));
			AddMetric(TEXT("t118_b_component_mount_source_count"), static_cast<double>(ComponentSourceCount));
			AddMetric(TEXT("t118_b_socket_mount_source_count"), static_cast<double>(SocketSourceCount));
			AddMetric(TEXT("t118_b_explicit_mount_source_count"), static_cast<double>(ExplicitSourceCount));
		}

		void RunInitialStructureChecks(
			ACirrovaTestDefinitionActorA* LocalA,
			ACirrovaTestDefinitionActorB* LocalB,
			UCirrovaVehicleComponent* CompA,
			UCirrovaVehicleComponent* CompB
		)
		{
			UCirrovaVehicleDefinition* Asset = DefinitionAsset.Get();
			AddCheck(Asset != nullptr, TEXT("T118 临时定义资产丢失"));
			if (!Asset) { return; }

			AddCheck(
				CompA->HasActiveVehicleDefinition() && CompA->GetActiveVehicleDefinition() == Asset,
				TEXT("T118 A 未处于临时资产定义模式")
			);
			AddCheck(
				CompB->HasActiveVehicleDefinition() && CompB->GetActiveVehicleDefinition() == Asset,
				TEXT("T118 B 未处于临时资产定义模式")
			);
			AddCheck(CompA != CompB, TEXT("T118 A/B 使用了同一个载具组件实例"));
			AddCheck(
				static_cast<AActor*>(LocalA) != static_cast<AActor*>(LocalB),
				TEXT("T118 A/B 使用了同一个 Actor 实例")
			);
			AddCheck(
				HandleA.ComponentInstanceId != HandleB.ComponentInstanceId,
				TEXT("T118 A/B 角色句柄组件实例标识相同")
			);

			const FString ClassA = LocalA->GetClass() ? LocalA->GetClass()->GetName() : FString();
			const FString ClassB = LocalB->GetClass() ? LocalB->GetClass()->GetName() : FString();
			USceneComponent* RootA = LocalA->GetRootComponent();
			USceneComponent* RootB = LocalB->GetRootComponent();
			const FString RootNameA = RootA ? RootA->GetName() : FString();
			const FString RootNameB = RootB ? RootB->GetName() : FString();
			const FString ComponentNameA = CompA->GetName();
			const FString ComponentNameB = CompB->GetName();

			AddCheck(
				LocalA->GetClass() == ACirrovaTestDefinitionActorA::StaticClass(),
				FString::Printf(TEXT("T118 ActorA 类型 %s 不是预期测试夹具 A"), *ClassA)
			);
			AddCheck(
				LocalB->GetClass() == ACirrovaTestDefinitionActorB::StaticClass(),
				FString::Printf(TEXT("T118 ActorB 类型 %s 不是预期测试夹具 B"), *ClassB)
			);
			AddCheck(ClassA != ClassB, TEXT("T118 A/B Actor 类名相同"));
			AddCheck(RootNameA == TEXT("ChassisA"), FString::Printf(
				TEXT("T118 ActorA 根组件 %s，期望 ChassisA"),
				*RootNameA
			));
			AddCheck(RootNameB == TEXT("BodyB"), FString::Printf(
				TEXT("T118 ActorB 根组件 %s，期望 BodyB"),
				*RootNameB
			));
			AddCheck(RootNameA != RootNameB, TEXT("T118 A/B 根组件名相同"));
			AddCheck(ComponentNameA == TEXT("DriveA"), FString::Printf(
				TEXT("T118 ActorA 载具组件 %s，期望 DriveA"),
				*ComponentNameA
			));
			AddCheck(ComponentNameB == TEXT("VehicleB"), FString::Printf(
				TEXT("T118 ActorB 载具组件 %s，期望 VehicleB"),
				*ComponentNameB
			));
			AddCheck(ComponentNameA != ComponentNameB, TEXT("T118 A/B 载具组件名相同"));
			AddCheck(LocalA->GetMountComponent(FName(TEXT("MountComponentAFL"))) != nullptr, TEXT("T118 ActorA 缺少 MountComponentAFL"));
			AddCheck(LocalA->GetMountComponent(FName(TEXT("MountComponentAFR"))) != nullptr, TEXT("T118 ActorA 缺少 MountComponentAFR"));
			AddCheck(LocalB->GetMountComponent(FName(ComponentMountNames[0])) != nullptr, TEXT("T118 ActorB 缺少 MountComponentBFL"));
			AddCheck(LocalB->GetMountComponent(FName(ComponentMountNames[1])) != nullptr, TEXT("T118 ActorB 缺少 MountComponentBFR"));

			AddMetric(FString::Printf(
				TEXT("t118_actor_a_identity_class=%s_root=%s_component=%s_name=%s"),
				*ClassA,
				*RootNameA,
				*ComponentNameA,
				*LocalA->GetName()
			), 1.0);
			AddMetric(FString::Printf(
				TEXT("t118_actor_b_identity_class=%s_root=%s_component=%s_name=%s"),
				*ClassB,
				*RootNameB,
				*ComponentNameB,
				*LocalB->GetName()
			), 1.0);

			const TArray<FCirrovaDefinitionDiagnostic> ValidationA = CompA->ValidateVehicleDefinition(Asset);
			const TArray<FCirrovaDefinitionDiagnostic> ValidationB = CompB->ValidateVehicleDefinition(Asset);
			AddCheck(!HasErrorDiagnostic(ValidationA), TEXT("T118 A 实例校验临时定义出现 Error"));
			AddCheck(!HasErrorDiagnostic(ValidationB), TEXT("T118 B 实例校验临时定义出现 Error"));

			CheckMountBindingStructure(LocalB, CompA, CompB);
			CheckWheelConfigs(CompA, TEXT("T118 A 初始"), InitialExpectedLocations);
			CheckWheelConfigs(CompB, TEXT("T118 B 初始"), InitialExpectedLocations);
			CheckSharedWheelParameters(CompA, CompB);
			CheckResolvedPoses(CompA, TEXT("T118 A 初始"), InitialExpectedLocations, TEXT("t118_a_initial_pose"));
			CheckResolvedPoses(CompB, TEXT("T118 B 初始"), InitialExpectedLocations, TEXT("t118_b_initial_pose"));
			CheckEffectiveRoleBindings(CompA, TEXT("T118 A 初始"));
			CheckEffectiveRoleBindings(CompB, TEXT("T118 B 初始"));

			HashAInitial = CompA->GetResolvedSettingsHash();
			HashBInitial = CompB->GetResolvedSettingsHash();
			AddCheck(
				HashAInitial == HashBInitial,
				FString::Printf(
					TEXT("T118 A/B 解析设置哈希不一致：A=%llu B=%llu"),
					static_cast<unsigned long long>(HashAInitial),
					static_cast<unsigned long long>(HashBInitial)
				)
			);
			RecordHashMetrics(TEXT("t118_a_initial_hash"), HashAInitial);
			RecordHashMetrics(TEXT("t118_b_initial_hash"), HashBInitial);
			AddMetric(TEXT("t118_initial_front_stiffness"), InitialFrontStiffness);

			const FCirrovaRoleTopologySnapshot TopoA = CompA->GetRoleTopologySnapshot();
			const FCirrovaRoleTopologySnapshot TopoB = CompB->GetRoleTopologySnapshot();
			InitialTopologyA = TopoA;
			TopologyBAfterReapply = TopoB;
			AddCheck(TopoA.GraphEdgeCount == TopoB.GraphEdgeCount, TEXT("T118 A/B 拓扑 GraphEdgeCount 不一致"));
			AddCheck(TopoA.GraphPortCount == TopoB.GraphPortCount, TEXT("T118 A/B 拓扑 GraphPortCount 不一致"));
			AddCheck(TopoA.RotationalIslandCount == TopoB.RotationalIslandCount, TEXT("T118 A/B 拓扑 RotationalIslandCount 不一致"));
			AddCheck(TopoA.GraphEdgeCount > 0, TEXT("T118 A 拓扑 GraphEdgeCount 不大于 0"));
			AddCheck(TopoA.GraphPortCount > 0, TEXT("T118 A 拓扑 GraphPortCount 不大于 0"));
			AddCheck(TopoA.RotationalIslandCount > 0, TEXT("T118 A 拓扑 RotationalIslandCount 不大于 0"));
			AddMetric(TEXT("t118_a_graph_edges"), TopoA.GraphEdgeCount);
			AddMetric(TEXT("t118_a_graph_ports"), TopoA.GraphPortCount);
			AddMetric(TEXT("t118_a_rotational_islands"), TopoA.RotationalIslandCount);
			AddMetric(TEXT("t118_b_graph_edges"), TopoB.GraphEdgeCount);
			AddMetric(TEXT("t118_b_graph_ports"), TopoB.GraphPortCount);
			AddMetric(TEXT("t118_b_rotational_islands"), TopoB.RotationalIslandCount);
		}

		void EvaluateDriveStage(
			ACirrovaTestDefinitionActorA* LocalA,
			ACirrovaTestDefinitionActorB* LocalB,
			UCirrovaVehicleComponent* CompA,
			UCirrovaVehicleComponent* CompB
		)
		{
			FCirrovaRoleHandle ResolvedA;
			FCirrovaRoleHandle ResolvedB;
			const bool bResolvedA = ResolveFrontLeft(CompA, ResolvedA, TEXT("T118 A 驱动"));
			const bool bResolvedB = ResolveFrontLeft(CompB, ResolvedB, TEXT("T118 B 驱动"));
			AddCheck(
				bResolvedA && HandlesEqual(ResolvedA, HandleA),
				FString::Printf(
					TEXT("T118 A 驱动阶段句柄变化：基线 %s，当前 %s"),
					*HandleText(HandleA),
					*HandleText(ResolvedA)
				)
			);
			AddCheck(
				bResolvedB && HandlesEqual(ResolvedB, HandleB),
				FString::Printf(
					TEXT("T118 B 驱动阶段句柄变化：基线 %s，当前 %s"),
					*HandleText(HandleB),
					*HandleText(ResolvedB)
				)
			);

			FCirrovaWheelRoleSample ARaw;
			FCirrovaWheelRoleSample APres;
			FCirrovaWheelRoleSample BRaw;
			FCirrovaWheelRoleSample BPres;
			const bool bAOk = ValidateRoleSampleMatchesTelemetry(
				CompA, HandleA, false, TEXT("T118 A 驱动 FrontLeft"), &ARaw
			) && ValidateRoleSampleMatchesTelemetry(
				CompA, HandleA, true, TEXT("T118 A 驱动 FrontLeft"), &APres
			);
			const bool bBOk = ValidateRoleSampleMatchesTelemetry(
				CompB, HandleB, false, TEXT("T118 B 驱动 FrontLeft"), &BRaw
			) && ValidateRoleSampleMatchesTelemetry(
				CompB, HandleB, true, TEXT("T118 B 驱动 FrontLeft"), &BPres
			);
			AddCheck(bAOk && bBOk, TEXT("T118 驱动阶段 A/B FrontLeft 样本与遥测不一致"));

			const FCirrovaVehicleTelemetry TelemetryA = CompA->GetVehicleTelemetry();
			const FCirrovaVehicleTelemetry TelemetryB = CompB->GetVehicleTelemetry();
			AddCheck(IsTelemetryFinite(TelemetryA), TEXT("T118 A 驱动遥测无效或非有限"));
			AddCheck(IsTelemetryFinite(TelemetryB), TEXT("T118 B 驱动遥测无效或非有限"));
			AddCheck(AreWheelStatesFinite(CompA), TEXT("T118 A 驱动车轮遥测非有限"));
			AddCheck(AreWheelStatesFinite(CompB), TEXT("T118 B 驱动车轮遥测非有限"));

			const UPrimitiveComponent* ChassisA = LocalA->GetChassis();
			const UPrimitiveComponent* ChassisB = LocalB->GetChassis();
			AddCheck(ChassisA != nullptr && ChassisB != nullptr, TEXT("T118 驱动阶段缺少底盘根组件"));
			if (!ChassisA || !ChassisB) { return; }
			const FVector LocationA = ChassisA->GetComponentLocation();
			const FVector LocationB = ChassisB->GetComponentLocation();
			AddCheck(IsFiniteVector3(LocationA) && IsFiniteVector3(LocationB), TEXT("T118 驱动后底盘位置非有限"));
			const FVector DisplacementA = LocationA - DriveStartLocationA;
			const FVector DisplacementB = LocationB - DriveStartLocationB;
			const float DistanceAM = DisplacementA.Size() / 100.0f;
			const float DistanceBM = DisplacementB.Size() / 100.0f;
			AddCheck(DistanceAM > MinDisplacementM, FString::Printf(
				TEXT("T118 A 驱动位移 %.6f m 过小"),
				DistanceAM
			));
			AddCheck(DistanceBM > MinDisplacementM, FString::Printf(
				TEXT("T118 B 驱动位移 %.6f m 过小"),
				DistanceBM
			));

			const float SteerDiff = FMath::Abs(ARaw.SteerAngleDegrees - BRaw.SteerAngleDegrees);
			const float SpeedDiff = FMath::Abs(TelemetryA.SpeedKmh - TelemetryB.SpeedKmh);
			const float DisplacementDiffCm = FVector::Dist(DisplacementA, DisplacementB);
			AddCheck(
				SteerDiff > MinSteerDifferenceDeg,
				FString::Printf(
					TEXT("T118 A/B FrontLeft 转向角差 %.6f deg 过小"),
					SteerDiff
				)
			);
			AddCheck(
				SpeedDiff > MinSpeedDifferenceKmh || DisplacementDiffCm > MinDisplacementDifferenceCm,
				FString::Printf(
					TEXT("T118 A/B 运动不可区分：速度差 %.6f km/h，位移差 %.6f cm"),
					SpeedDiff,
					DisplacementDiffCm
				)
			);

			AddMetric(TEXT("t118_a_drive_raw_steer_deg"), ARaw.SteerAngleDegrees);
			AddMetric(TEXT("t118_a_drive_raw_spin_rad"), ARaw.SpinAngleRad);
			AddMetric(TEXT("t118_a_drive_raw_travel_m"), ARaw.TravelM);
			AddMetric(TEXT("t118_a_drive_raw_contact"), ARaw.bInContact ? 1.0 : 0.0);
			AddMetric(TEXT("t118_a_drive_pres_steer_deg"), APres.SteerAngleDegrees);
			AddMetric(TEXT("t118_b_drive_raw_steer_deg"), BRaw.SteerAngleDegrees);
			AddMetric(TEXT("t118_b_drive_raw_spin_rad"), BRaw.SpinAngleRad);
			AddMetric(TEXT("t118_b_drive_raw_travel_m"), BRaw.TravelM);
			AddMetric(TEXT("t118_b_drive_raw_contact"), BRaw.bInContact ? 1.0 : 0.0);
			AddMetric(TEXT("t118_b_drive_pres_steer_deg"), BPres.SteerAngleDegrees);
			AddMetric(TEXT("t118_ab_drive_steer_diff_deg"), SteerDiff);
			AddMetric(TEXT("t118_a_drive_speed_kmh"), TelemetryA.SpeedKmh);
			AddMetric(TEXT("t118_b_drive_speed_kmh"), TelemetryB.SpeedKmh);
			AddMetric(TEXT("t118_a_drive_displacement_m"), DistanceAM);
			AddMetric(TEXT("t118_b_drive_displacement_m"), DistanceBM);
			AddMetric(TEXT("t118_ab_drive_displacement_diff_cm"), DisplacementDiffCm);
			AddMetric(TEXT("t118_a_handle_generation"), HandleA.VehicleGeneration);
			AddMetric(TEXT("t118_b_handle_generation"), HandleB.VehicleGeneration);
			AddMetric(TEXT("t118_a_handle_layout_id"), static_cast<double>(HandleA.LayoutId));
			AddMetric(TEXT("t118_b_handle_layout_id"), static_cast<double>(HandleB.LayoutId));
			AddMetric(TEXT("t118_a_handle_instance_id"), HandleA.ComponentInstanceId);
			AddMetric(TEXT("t118_b_handle_instance_id"), HandleB.ComponentInstanceId);
		}

		void EditBMountSources(ACirrovaTestDefinitionActorB* LocalB, UCirrovaVehicleComponent* CompB)
		{
			USceneComponent* MountBFL = LocalB
				? LocalB->GetMountComponent(FName(ComponentMountNames[0]))
				: nullptr;
			AddCheck(MountBFL != nullptr, TEXT("T118 B 缺少 MountComponentBFL，无法修改组件安装源"));
			if (MountBFL)
			{
				MountBFL->SetRelativeLocation(EditedFLRelativeLocation());
				AddCheck(
					FVector::Dist(MountBFL->GetRelativeLocation(), EditedFLRelativeLocation()) <= 1e-3f,
					TEXT("T118 B MountComponentBFL 相对位置写入失败")
				);
			}

			int32 SocketIndex = INDEX_NONE;
			if (CompB)
			{
				for (int32 Candidate = 0; Candidate < CompB->Sockets.Num(); ++Candidate)
				{
					if (CompB->Sockets[Candidate].SocketName == FName(SocketNameRL))
					{
						SocketIndex = Candidate;
						break;
					}
				}
			}
			AddCheck(SocketIndex != INDEX_NONE, TEXT("T118 B 缺少 RearLeft Socket，无法修改安装源"));
			if (CompB && SocketIndex != INDEX_NONE)
			{
				CompB->Sockets[SocketIndex].RelativeLocation = EditedSocketLocation();
				AddCheck(
					FVector::Dist(CompB->Sockets[SocketIndex].RelativeLocation, EditedSocketLocation()) <= 1e-3f,
					TEXT("T118 B RearLeft Socket 相对位置写入失败")
				);
			}
			AddMetric(TEXT("t118_b_edit_component_local_x"), EditedFLRelativeLocation().X);
			AddMetric(TEXT("t118_b_edit_component_local_y"), EditedFLRelativeLocation().Y);
			AddMetric(TEXT("t118_b_edit_component_local_z"), EditedFLRelativeLocation().Z);
			AddMetric(TEXT("t118_b_edit_socket_local_x"), EditedSocketLocation().X);
			AddMetric(TEXT("t118_b_edit_socket_local_y"), EditedSocketLocation().Y);
			AddMetric(TEXT("t118_b_edit_socket_local_z"), EditedSocketLocation().Z);
		}

		void FillEditedExpectedLocations(
			ACirrovaTestDefinitionActorB* LocalB,
			UCirrovaVehicleComponent* CompB,
			TArray<FVector>& OutLocations,
			const FString& Label
		)
		{
			OutLocations = InitialExpectedLocations;
			USceneComponent* ChassisRoot = LocalB ? LocalB->GetRootComponent() : nullptr;
			if (!LocalB || !ChassisRoot)
			{
				AddCheck(false, FString::Printf(TEXT("%s：缺少 B 底盘根组件"), *Label));
				return;
			}
			const FTransform ChassisWorld = ChassisRoot->GetComponentTransform();
			for (int32 Index = 0; Index < 2; ++Index)
			{
				USceneComponent* Mount = LocalB->GetMountComponent(FName(ComponentMountNames[Index]));
				AddCheck(Mount != nullptr, FString::Printf(
					TEXT("%s：缺少组件安装源 %s"),
					*Label,
					ComponentMountNames[Index]
				));
				if (!Mount) { continue; }
				const FTransform LocalPose = ToChassisLocal(ChassisWorld, Mount->GetComponentTransform());
				OutLocations[Index] = LocalPose.GetLocation();
			}

			bool bFoundSocket = false;
			FVector SocketLocation = EditedSocketLocation();
			if (CompB)
			{
				for (const FCirrovaVehicleSocket& Socket : CompB->Sockets)
				{
					if (Socket.SocketName == FName(SocketNameRL))
					{
						SocketLocation = Socket.RelativeLocation;
						bFoundSocket = true;
						break;
					}
				}
			}
			AddCheck(bFoundSocket, FString::Printf(
				TEXT("%s：B 组件 Sockets 缺少 %s"),
				*Label,
				SocketNameRL
			));
			OutLocations[2] = SocketLocation;
			OutLocations[3] = InitialExpectedLocations[3];
		}

		void VerifyFrozenMountEdit(
			ACirrovaTestDefinitionActorA* LocalA,
			ACirrovaTestDefinitionActorB* LocalB,
			UCirrovaVehicleComponent* CompA,
			UCirrovaVehicleComponent* CompB
		)
		{
			CheckWheelConfigs(CompA, TEXT("T118 A 冻结等待"), InitialExpectedLocations);
			CheckWheelConfigs(CompB, TEXT("T118 B 冻结等待"), InitialExpectedLocations);
			CheckResolvedPoses(CompA, TEXT("T118 A 冻结等待"), InitialExpectedLocations, FString());
			CheckResolvedPoses(CompB, TEXT("T118 B 冻结等待"), InitialExpectedLocations, FString());
			AddCheck(
				CompB->GetResolvedSettingsHash() == HashBInitial,
				TEXT("T118 B 安装源修改后未重新应用，设置哈希不应变化")
			);
			AddCheck(
				CompA->GetResolvedSettingsHash() == HashAInitial,
				TEXT("T118 A 设置哈希在 B 安装源修改后发生变化")
			);
			AddCheck(
				CompB->HasActiveVehicleDefinition() && CompB->GetActiveVehicleDefinition() == DefinitionAsset.Get(),
				TEXT("T118 B 冻结等待期间定义资产状态变化")
			);
			RecordHashMetrics(TEXT("t118_b_freeze_hash"), CompB->GetResolvedSettingsHash());
			RecordHashMetrics(TEXT("t118_a_freeze_hash"), CompA->GetResolvedSettingsHash());

			USceneComponent* MountBFL = LocalB
				? LocalB->GetMountComponent(FName(ComponentMountNames[0]))
				: nullptr;
			USceneComponent* ChassisB = LocalB ? LocalB->GetRootComponent() : nullptr;
			if (MountBFL && ChassisB)
			{
				const FTransform Local = ToChassisLocal(
					ChassisB->GetComponentTransform(),
					MountBFL->GetComponentTransform()
				);
				const float ComponentDelta = FVector::Dist(Local.GetLocation(), InitialExpectedLocations[0]);
				AddCheck(
					ComponentDelta > 1.0f,
					FString::Printf(TEXT("T118 B MountComponentBFL 实际编辑位移 %.6f cm 过小"), ComponentDelta)
				);
				AddMetric(TEXT("t118_b_freeze_component_local_delta_cm"), ComponentDelta);
				AddMetric(TEXT("t118_b_freeze_component_local_x"), Local.GetLocation().X);
				AddMetric(TEXT("t118_b_freeze_component_local_y"), Local.GetLocation().Y);
				AddMetric(TEXT("t118_b_freeze_component_local_z"), Local.GetLocation().Z);
			}
			const float SocketDelta = FVector::Dist(EditedSocketLocation(), InitialExpectedLocations[2]);
			AddMetric(TEXT("t118_b_freeze_socket_local_delta_cm"), SocketDelta);
			AddCheck(SocketDelta > 1.0f, TEXT("T118 B Socket 编辑位移过小"));

			const FCirrovaVehicleTelemetry TelemetryA = CompA->GetVehicleTelemetry();
			const FCirrovaVehicleTelemetry TelemetryB = CompB->GetVehicleTelemetry();
			AddCheck(IsTelemetryFinite(TelemetryA), TEXT("T118 A 冻结等待遥测无效或非有限"));
			AddCheck(IsTelemetryFinite(TelemetryB), TEXT("T118 B 冻结等待遥测无效或非有限"));
			AddCheck(AreWheelStatesFinite(CompA), TEXT("T118 A 冻结等待车轮遥测非有限"));
			AddCheck(AreWheelStatesFinite(CompB), TEXT("T118 B 冻结等待车轮遥测非有限"));
			ValidateRoleSampleMatchesTelemetry(CompA, HandleA, false, TEXT("T118 A 冻结等待 FrontLeft"));
			ValidateRoleSampleMatchesTelemetry(CompA, HandleA, true, TEXT("T118 A 冻结等待 FrontLeft"));
			ValidateRoleSampleMatchesTelemetry(CompB, HandleB, false, TEXT("T118 B 冻结等待 FrontLeft"));
			ValidateRoleSampleMatchesTelemetry(CompB, HandleB, true, TEXT("T118 B 冻结等待 FrontLeft"));

			const UPrimitiveComponent* ChassisA = LocalA->GetChassis();
			const UPrimitiveComponent* ChassisBPrimitive = LocalB->GetChassis();
			if (ChassisA && ChassisBPrimitive)
			{
				const float DisplacementAM = FVector::Dist(
					ChassisA->GetComponentLocation(),
					FreezeStartLocationA
				) / 100.0f;
				const float DisplacementBM = FVector::Dist(
					ChassisBPrimitive->GetComponentLocation(),
					FreezeStartLocationB
				) / 100.0f;
				AddCheck(
					DisplacementAM > MinFreezeDisplacementM,
					FString::Printf(TEXT("T118 A 冻结等待期间位移 %.6f m 过小"), DisplacementAM)
				);
				AddCheck(
					DisplacementBM > MinFreezeDisplacementM,
					FString::Printf(TEXT("T118 B 冻结等待期间位移 %.6f m 过小"), DisplacementBM)
				);
				AddMetric(TEXT("t118_a_freeze_displacement_m"), DisplacementAM);
				AddMetric(TEXT("t118_b_freeze_displacement_m"), DisplacementBM);
			}
		}

		void VerifyReapplyImmediate(
			ACirrovaTestDefinitionActorA* LocalA,
			ACirrovaTestDefinitionActorB* LocalB,
			UCirrovaVehicleComponent* CompA,
			UCirrovaVehicleComponent* CompB,
			const bool bApplied,
			const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics
		)
		{
			AddCheck(bApplied, TEXT("T118 B 编辑安装源后重新应用定义失败"));
			AddCheck(
				!HasErrorDiagnostic(Diagnostics),
				FString::Printf(TEXT("T118 B 重新应用诊断包含 Error（共 %d 项）"), Diagnostics.Num())
			);
			AddMetric(TEXT("t118_b_reapply_applied"), bApplied ? 1.0 : 0.0);
			AddMetric(TEXT("t118_b_reapply_error_count"), HasErrorDiagnostic(Diagnostics) ? 1.0 : 0.0);
			if (!bApplied) { return; }

			AddCheck(
				CompB->HasActiveVehicleDefinition() && CompB->GetActiveVehicleDefinition() == DefinitionAsset.Get(),
				TEXT("T118 B 重新应用后未处于资产模式")
			);
			CheckWheelConfigs(CompB, TEXT("T118 B 重应用"), EditedExpectedLocations);
			CheckResolvedPoses(CompB, TEXT("T118 B 重应用"), EditedExpectedLocations, TEXT("t118_b_reapply_pose"));
			CheckEffectiveRoleBindings(CompB, TEXT("T118 B 重应用"));
			TopologyBAfterReapply = CompB->GetRoleTopologySnapshot();
			AddMetric(
				TEXT("t118_b_reapply_fl_pose_delta_cm"),
				FVector::Dist(EditedExpectedLocations[0], InitialExpectedLocations[0])
			);
			AddMetric(
				TEXT("t118_b_reapply_rl_pose_delta_cm"),
				FVector::Dist(EditedExpectedLocations[2], InitialExpectedLocations[2])
			);

			const int32 Config17IndexB = FindDefinitionWheelConfigIndex(CompB, DefinitionStableIds[0]);
			if (CompB->WheelConfigs.IsValidIndex(Config17IndexB))
			{
				AddCheck(
					FMath::IsNearlyEqual(
						CompB->WheelConfigs[Config17IndexB].SuspensionStiffness,
						EditedFrontStiffness,
						1e-3f
					),
					TEXT("T118 B 重应用未采到临时资产修改后的悬挂刚度")
				);
			}
			AddMetric(TEXT("t118_b_reapply_front_stiffness"), EditedFrontStiffness);

			HashBAfterReapply = CompB->GetResolvedSettingsHash();
			AddCheck(
				HashBAfterReapply != HashBInitial,
				FString::Printf(
					TEXT("T118 B 重新应用后设置哈希未变化：旧 %llu 新 %llu"),
					static_cast<unsigned long long>(HashBInitial),
					static_cast<unsigned long long>(HashBAfterReapply)
				)
			);
			RecordHashMetrics(TEXT("t118_b_reapply_hash"), HashBAfterReapply);

			FCirrovaWheelRoleSample Dummy;
			const ECirrovaRoleQueryResult OldRaw = CompB->ReadWheelRoleRaw(HandleB, Dummy);
			const ECirrovaRoleQueryResult OldPres = CompB->ReadWheelRolePresentation(HandleB, Dummy);
			AddCheck(
				OldRaw == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T118 B 重应用后旧句柄原始读取返回 %s，期望 StaleHandle"),
					RoleResultText(OldRaw)
				)
			);
			AddCheck(
				OldPres == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T118 B 重应用后旧句柄表现读取返回 %s，期望 StaleHandle"),
					RoleResultText(OldPres)
				)
			);

			FCirrovaRoleHandle NewHandle;
			const bool bResolved = ResolveFrontLeft(CompB, NewHandle, TEXT("T118 B 重应用后"));
			HandleBNew = NewHandle;
			if (bResolved)
			{
				AddCheck(
					NewHandle.ComponentInstanceId == HandleB.ComponentInstanceId,
					TEXT("T118 B 重应用后新句柄组件实例标识变化")
				);
				AddCheck(
					NewHandle.VehicleGeneration != HandleB.VehicleGeneration,
					FString::Printf(
						TEXT("T118 B 重应用后新句柄代次 %d 未与旧句柄代次 %d 区分"),
						NewHandle.VehicleGeneration,
						HandleB.VehicleGeneration
					)
				);
				const ECirrovaRoleQueryResult NewRawImmediate = CompB->ReadWheelRoleRaw(HandleBNew, Dummy);
				const ECirrovaRoleQueryResult NewPresImmediate =
					CompB->ReadWheelRolePresentation(HandleBNew, Dummy);
				AddCheck(
					NewRawImmediate == ECirrovaRoleQueryResult::PendingSample,
					FString::Printf(
						TEXT("T118 B 重应用后新句柄原始读取立即返回 %s，期望 PendingSample"),
						RoleResultText(NewRawImmediate)
					)
				);
				AddCheck(
					NewPresImmediate == ECirrovaRoleQueryResult::PendingSample,
					FString::Printf(
						TEXT("T118 B 重应用后新句柄表现读取立即返回 %s，期望 PendingSample"),
						RoleResultText(NewPresImmediate)
					)
				);
				AddMetric(TEXT("t118_b_new_handle_generation"), HandleBNew.VehicleGeneration);
				AddMetric(TEXT("t118_b_old_handle_generation"), HandleB.VehicleGeneration);
				AddMetric(TEXT("t118_b_new_handle_layout_id"), static_cast<double>(HandleBNew.LayoutId));
			}

			// A 完全不受 B 重新应用影响。
			AddCheck(
				CompA->HasActiveVehicleDefinition() && CompA->GetActiveVehicleDefinition() == DefinitionAsset.Get(),
				TEXT("T118 A 在 B 重应用后退出资产模式")
			);
			CheckWheelConfigs(CompA, TEXT("T118 A B重应用后"), InitialExpectedLocations);
			CheckResolvedPoses(CompA, TEXT("T118 A B重应用后"), InitialExpectedLocations, FString());
			CheckEffectiveRoleBindings(CompA, TEXT("T118 A B重应用后"));
			AddCheck(
				TopologyEqual(CompA->GetRoleTopologySnapshot(), InitialTopologyA),
				TEXT("T118 A 拓扑快照在 B 重应用后变化")
			);
			AddCheck(
				CompA->GetResolvedSettingsHash() == HashAInitial,
				TEXT("T118 A 设置哈希在 B 重应用后变化")
			);
			const int32 Config17IndexA = FindDefinitionWheelConfigIndex(CompA, DefinitionStableIds[0]);
			if (CompA->WheelConfigs.IsValidIndex(Config17IndexA))
			{
				AddCheck(
					FMath::IsNearlyEqual(
						CompA->WheelConfigs[Config17IndexA].SuspensionStiffness,
						InitialFrontStiffness,
						1e-3f
					),
					TEXT("T118 A 悬挂刚度被 B 重应用的临时资产修改影响")
				);
			}
			FCirrovaRoleHandle ResolvedA;
			if (ResolveFrontLeft(CompA, ResolvedA, TEXT("T118 A B重应用后")))
			{
				AddCheck(
					HandlesEqual(ResolvedA, HandleA),
					FString::Printf(
						TEXT("T118 A 句柄在 B 重应用后变化：基线 %s，当前 %s"),
						*HandleText(HandleA),
						*HandleText(ResolvedA)
					)
				);
				AddMetric(TEXT("t118_a_generation_after_b_reapply"), ResolvedA.VehicleGeneration);
				AddMetric(TEXT("t118_a_layout_after_b_reapply"), static_cast<double>(ResolvedA.LayoutId));
			}
			ValidateRoleSampleMatchesTelemetry(CompA, HandleA, false, TEXT("T118 A B重应用后 FrontLeft"));
			ValidateRoleSampleMatchesTelemetry(CompA, HandleA, true, TEXT("T118 A B重应用后 FrontLeft"));
			AddMetric(
				TEXT("t118_a_hash_unchanged_after_b_reapply"),
				CompA->GetResolvedSettingsHash() == HashAInitial ? 1.0 : 0.0
			);
			AddMetric(TEXT("t118_ab_components_valid_a"), IsValid(LocalA) ? 1.0 : 0.0);
			AddMetric(TEXT("t118_ab_components_valid_b"), IsValid(LocalB) ? 1.0 : 0.0);
		}

		void VerifyReapplySamplesAndRunIsolation(
			ACirrovaTestDefinitionActorA* LocalA,
			ACirrovaTestDefinitionActorB* LocalB,
			UCirrovaVehicleComponent* CompA,
			UCirrovaVehicleComponent* CompB
		)
		{
			FCirrovaRoleHandle ResolvedB;
			if (ResolveFrontLeft(CompB, ResolvedB, TEXT("T118 B 重应用样本有效")))
			{
				AddCheck(
					HandlesEqual(ResolvedB, HandleBNew),
					FString::Printf(
						TEXT("T118 B 重应用样本有效后句柄变化：基线 %s，当前 %s"),
						*HandleText(HandleBNew),
						*HandleText(ResolvedB)
					)
				);
			}
			FCirrovaWheelRoleSample BRaw;
			FCirrovaWheelRoleSample BPres;
			const bool bBSampleOk = ValidateRoleSampleMatchesTelemetry(
				CompB, HandleBNew, false, TEXT("T118 B 重应用样本 FrontLeft"), &BRaw
			) && ValidateRoleSampleMatchesTelemetry(
				CompB, HandleBNew, true, TEXT("T118 B 重应用样本 FrontLeft"), &BPres
			);
			AddCheck(bBSampleOk, TEXT("T118 B 重应用样本与遥测不一致"));
			if (const UPrimitiveComponent* ChassisAntiA = LocalA->GetChassis())
			{
				const float AMotionM = FVector::Dist(
					ChassisAntiA->GetComponentLocation(),
					ReapplyStartLocationA
				) / 100.0f;
				AddCheck(
					AMotionM > MinShortMotionM,
					FString::Printf(
						TEXT("T118 A 在 B 重应用后继续运动位移 %.6f m 过小"),
						AMotionM
					)
				);
				AddMetric(TEXT("t118_a_motion_after_b_reapply_m"), AMotionM);
			}
			AddMetric(TEXT("t118_b_after_reapply_raw_steer_deg"), BRaw.SteerAngleDegrees);
			AddMetric(TEXT("t118_b_after_reapply_raw_spin_rad"), BRaw.SpinAngleRad);
			AddMetric(TEXT("t118_b_after_reapply_raw_travel_m"), BRaw.TravelM);

			FCirrovaWheelRoleSample ARaw;
			FCirrovaWheelRoleSample APres;
			const bool bASampleOk = ValidateRoleSampleMatchesTelemetry(
				CompA, HandleA, false, TEXT("T118 A B重应用样本 FrontLeft"), &ARaw
			) && ValidateRoleSampleMatchesTelemetry(
				CompA, HandleA, true, TEXT("T118 A B重应用样本 FrontLeft"), &APres
			);
			AddCheck(bASampleOk, TEXT("T118 A 在 B 重应用后样本与遥测不一致"));
			AddMetric(TEXT("t118_a_after_b_reapply_raw_steer_deg"), ARaw.SteerAngleDegrees);
			AddMetric(TEXT("t118_a_after_b_reapply_raw_spin_rad"), ARaw.SpinAngleRad);
			AddMetric(TEXT("t118_a_after_b_reapply_raw_travel_m"), ARaw.TravelM);

			if (!bBSampleOk || !bASampleOk)
			{
				Complete(TEXT("T118 重应用样本验证失败"));
				return;
			}

			// 单侧无效修改：移除 B 的 FrontLeft 安装绑定，仅让 B 产生 Mount.BindingMissing。
			TArray<FCirrovaRoleMountBinding> SavedBindings = CompB->RoleMountBindings;
			const int32 FrontLeftBindingIndex = FindMountBindingIndex(
				CompB->RoleMountBindings,
				WheelRoleName(0)
			);
			AddCheck(
				FrontLeftBindingIndex != INDEX_NONE,
				TEXT("T118 B 缺少可临时移除的 FrontLeft 安装绑定")
			);
			if (FrontLeftBindingIndex != INDEX_NONE)
			{
				CompB->RoleMountBindings.RemoveAt(FrontLeftBindingIndex);
			}

			TArray<FCirrovaDefinitionDiagnostic> BadDiags;
			const bool bBadApplied = CompB->TryApplyVehicleDefinition(DefinitionAsset.Get(), BadDiags);
			AddCheck(!bBadApplied, TEXT("T118 B 缺失安装绑定时应用定义不应成功"));
			const bool bHasBindingMissing = HasDiagnostic(
				BadDiags,
				FName(TEXT("Mount.BindingMissing")),
				WheelRoleName(0)
			);
			AddCheck(
				bHasBindingMissing,
				FString::Printf(
					TEXT("T118 B 无效应用诊断缺少 FrontLeft Mount.BindingMissing（共 %d 项）"),
					BadDiags.Num()
				)
			);
			AddMetric(TEXT("t118_b_bad_apply_returned_true"), bBadApplied ? 1.0 : 0.0);
			AddMetric(TEXT("t118_b_bad_apply_binding_missing"), bHasBindingMissing ? 1.0 : 0.0);
			AddMetric(TEXT("t118_b_bad_apply_diag_count"), BadDiags.Num());

			// 失败应用不得改变 B 的有效资产状态、冻结位姿、设置或有效句柄。
			AddCheck(
				CompB->HasActiveVehicleDefinition() && CompB->GetActiveVehicleDefinition() == DefinitionAsset.Get(),
				TEXT("T118 B 无效应用后资产模式状态被破坏")
			);
			CheckWheelConfigs(CompB, TEXT("T118 B 无效应用后"), EditedExpectedLocations);
			CheckResolvedPoses(CompB, TEXT("T118 B 无效应用后"), EditedExpectedLocations, FString());
			AddCheck(
				CompB->GetResolvedSettingsHash() == HashBAfterReapply,
				TEXT("T118 B 无效应用后设置哈希变化")
			);
			AddCheck(
				TopologyEqual(CompB->GetRoleTopologySnapshot(), TopologyBAfterReapply),
				TEXT("T118 B 无效应用后拓扑快照变化")
			);
			FCirrovaRoleHandle ResolvedBBad;
			if (ResolveFrontLeft(CompB, ResolvedBBad, TEXT("T118 B 无效应用后")))
			{
				AddCheck(
					HandlesEqual(ResolvedBBad, HandleBNew),
					FString::Printf(
						TEXT("T118 B 无效应用后句柄变化：基线 %s，当前 %s"),
						*HandleText(HandleBNew),
						*HandleText(ResolvedBBad)
					)
				);
			}
			ValidateRoleSampleMatchesTelemetry(CompB, HandleBNew, false, TEXT("T118 B 无效应用后 FrontLeft"));
			ValidateRoleSampleMatchesTelemetry(CompB, HandleBNew, true, TEXT("T118 B 无效应用后 FrontLeft"));

			// A 不受 B 无效应用影响。
			AddCheck(
				CompA->HasActiveVehicleDefinition() && CompA->GetActiveVehicleDefinition() == DefinitionAsset.Get(),
				TEXT("T118 A 在 B 无效应用后退出资产模式")
			);
			CheckWheelConfigs(CompA, TEXT("T118 A B无效应用后"), InitialExpectedLocations);
			CheckResolvedPoses(CompA, TEXT("T118 A B无效应用后"), InitialExpectedLocations, FString());
			AddCheck(
				CompA->GetResolvedSettingsHash() == HashAInitial,
				TEXT("T118 A 设置哈希在 B 无效应用后变化")
			);
			FCirrovaRoleHandle ResolvedABad;
			if (ResolveFrontLeft(CompA, ResolvedABad, TEXT("T118 A B无效应用后")))
			{
				AddCheck(
					HandlesEqual(ResolvedABad, HandleA),
					TEXT("T118 A 句柄在 B 无效应用后变化")
				);
			}
			ValidateRoleSampleMatchesTelemetry(CompA, HandleA, false, TEXT("T118 A B无效应用后 FrontLeft"));
			ValidateRoleSampleMatchesTelemetry(CompA, HandleA, true, TEXT("T118 A B无效应用后 FrontLeft"));

			// 恢复 B 绑定后确认已回到可共享状态。
			CompB->RoleMountBindings = SavedBindings;
			AddCheck(
				CompB->RoleMountBindings.Num() == DefinitionWheelCount
					&& FindMountBindingIndex(CompB->RoleMountBindings, WheelRoleName(0)) != INDEX_NONE,
				TEXT("T118 B 安装绑定恢复失败")
			);
			CheckEffectiveRoleBindings(CompB, TEXT("T118 B 绑定恢复后"));
			ValidateRoleSampleMatchesTelemetry(CompB, HandleBNew, false, TEXT("T118 B 绑定恢复后 FrontLeft"));
			ValidateRoleSampleMatchesTelemetry(CompB, HandleBNew, true, TEXT("T118 B 绑定恢复后 FrontLeft"));

			ClearStartLocationA = LocalA->GetChassis()
				? LocalA->GetChassis()->GetComponentLocation()
				: FVector::ZeroVector;

			// 单侧清除：B 退出资产模式并恢复应用前旧组件配置；A 保持资产模式与有效句柄。
			TArray<FCirrovaDefinitionDiagnostic> ClearDiags;
			const bool bCleared = CompB->TryClearVehicleDefinition(ClearDiags);
			AddCheck(bCleared, TEXT("T118 B 清除定义资产失败"));
			AddCheck(
				!HasErrorDiagnostic(ClearDiags),
				FString::Printf(TEXT("T118 B 清除诊断包含 Error（共 %d 项）"), ClearDiags.Num())
			);
			AddMetric(TEXT("t118_b_clear_succeeded"), bCleared ? 1.0 : 0.0);
			AddMetric(TEXT("t118_b_clear_error_count"), HasErrorDiagnostic(ClearDiags) ? 1.0 : 0.0);
			if (!bCleared)
			{
				Complete(TEXT("T118 B 清除失败"));
				return;
			}

			AddCheck(!CompB->HasActiveVehicleDefinition(), TEXT("T118 B 清除后仍处于资产模式"));
			AddCheck(
				CompB->GetActiveVehicleDefinition() == nullptr,
				TEXT("T118 B 清除后仍返回有效定义资产")
			);
			CheckBWheelConfigsEqualBaseline(CompB, TEXT("T118 B 清除后"));
			const uint64 HashBAfterClear = CompB->GetResolvedSettingsHash();
			AddCheck(
				HashBAfterClear == BaselineBSettingsHash,
				FString::Printf(
					TEXT("T118 B 清除后设置哈希 %llu 与应用前基线 %llu 不一致"),
					static_cast<unsigned long long>(HashBAfterClear),
					static_cast<unsigned long long>(BaselineBSettingsHash)
				)
			);
			RecordHashMetrics(TEXT("t118_b_baseline_hash"), BaselineBSettingsHash);
			RecordHashMetrics(TEXT("t118_b_after_clear_hash"), HashBAfterClear);
			AddMetric(TEXT("t118_b_clear_baseline_hash_match"), HashBAfterClear == BaselineBSettingsHash ? 1.0 : 0.0);

			FCirrovaWheelRoleSample Dummy;
			const ECirrovaRoleQueryResult ClearedRaw = CompB->ReadWheelRoleRaw(HandleBNew, Dummy);
			const ECirrovaRoleQueryResult ClearedPres = CompB->ReadWheelRolePresentation(HandleBNew, Dummy);
			AddCheck(
				ClearedRaw == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T118 B 清除后旧资产句柄原始读取返回 %s，期望 StaleHandle"),
					RoleResultText(ClearedRaw)
				)
			);
			AddCheck(
				ClearedPres == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T118 B 清除后旧资产句柄表现读取返回 %s，期望 StaleHandle"),
					RoleResultText(ClearedPres)
				)
			);
			AddMetric(TEXT("t118_b_cleared_raw_result"), static_cast<double>(static_cast<int32>(ClearedRaw)));
			AddMetric(TEXT("t118_b_cleared_pres_result"), static_cast<double>(static_cast<int32>(ClearedPres)));

			// A 在 B 清除后仍保持资产模式、句柄与读数不变。
			AddCheck(
				CompA->HasActiveVehicleDefinition() && CompA->GetActiveVehicleDefinition() == DefinitionAsset.Get(),
				TEXT("T118 A 在 B 清除后退出资产模式")
			);
			CheckWheelConfigs(CompA, TEXT("T118 A B清除后"), InitialExpectedLocations);
			CheckResolvedPoses(CompA, TEXT("T118 A B清除后"), InitialExpectedLocations, FString());
			CheckEffectiveRoleBindings(CompA, TEXT("T118 A B清除后"));
			AddCheck(
				TopologyEqual(CompA->GetRoleTopologySnapshot(), InitialTopologyA),
				TEXT("T118 A 拓扑快照在 B 清除后变化")
			);
			AddCheck(
				CompA->GetResolvedSettingsHash() == HashAInitial,
				TEXT("T118 A 设置哈希在 B 清除后变化")
			);
			FCirrovaRoleHandle ResolvedAClear;
			if (ResolveFrontLeft(CompA, ResolvedAClear, TEXT("T118 A B清除后")))
			{
				AddCheck(
					HandlesEqual(ResolvedAClear, HandleA),
					FString::Printf(
						TEXT("T118 A 句柄在 B 清除后变化：基线 %s，当前 %s"),
						*HandleText(HandleA),
						*HandleText(ResolvedAClear)
					)
				);
			}
			ValidateRoleSampleMatchesTelemetry(CompA, HandleA, false, TEXT("T118 A B清除后 FrontLeft"));
			ValidateRoleSampleMatchesTelemetry(CompA, HandleA, true, TEXT("T118 A B清除后 FrontLeft"));
			AddMetric(TEXT("t118_a_hash_unchanged_after_b_clear"), CompA->GetResolvedSettingsHash() == HashAInitial ? 1.0 : 0.0);

			// 可选恢复：B 可再次应用同一临时资产，恢复共享能力。
			TArray<FVector> RecoveryExpectedLocations;
			FillEditedExpectedLocations(LocalB, CompB, RecoveryExpectedLocations, TEXT("T118 B 恢复重应用前"));
			TArray<FCirrovaDefinitionDiagnostic> RecoveryDiags;
			const bool bRecovered = CompB->TryApplyVehicleDefinition(DefinitionAsset.Get(), RecoveryDiags);
			AddCheck(bRecovered, TEXT("T118 B 清除后再次应用同一资产失败"));
			AddCheck(
				!HasErrorDiagnostic(RecoveryDiags),
				FString::Printf(TEXT("T118 B 恢复重应用诊断包含 Error（共 %d 项）"), RecoveryDiags.Num())
			);
			AddMetric(TEXT("t118_b_recovery_applied"), bRecovered ? 1.0 : 0.0);
			if (!bRecovered)
			{
				Complete(TEXT("T118 B 恢复重应用失败"));
				return;
			}
			AddCheck(
				CompB->HasActiveVehicleDefinition() && CompB->GetActiveVehicleDefinition() == DefinitionAsset.Get(),
				TEXT("T118 B 恢复重应用后未进入资产模式")
			);
			CheckWheelConfigs(CompB, TEXT("T118 B 恢复重应用"), RecoveryExpectedLocations);
			CheckResolvedPoses(CompB, TEXT("T118 B 恢复重应用"), RecoveryExpectedLocations, TEXT("t118_b_recovery_pose"));
			CheckEffectiveRoleBindings(CompB, TEXT("T118 B 恢复重应用"));

			FCirrovaRoleHandle RecoveryHandle;
			const bool bResolvedRecovery = ResolveFrontLeft(CompB, RecoveryHandle, TEXT("T118 B 恢复重应用"));
			HandleBRecovery = RecoveryHandle;
			if (bResolvedRecovery)
			{
				const ECirrovaRoleQueryResult RawImmediate = CompB->ReadWheelRoleRaw(HandleBRecovery, Dummy);
				const ECirrovaRoleQueryResult PresImmediate =
					CompB->ReadWheelRolePresentation(HandleBRecovery, Dummy);
				AddCheck(
					RawImmediate == ECirrovaRoleQueryResult::PendingSample,
					FString::Printf(
						TEXT("T118 B 恢复重应用后新句柄原始读取立即返回 %s，期望 PendingSample"),
						RoleResultText(RawImmediate)
					)
				);
				AddCheck(
					PresImmediate == ECirrovaRoleQueryResult::PendingSample,
					FString::Printf(
						TEXT("T118 B 恢复重应用后新句柄表现读取立即返回 %s，期望 PendingSample"),
						RoleResultText(PresImmediate)
					)
				);
			}
			Phase = EPhase::WaitRecoverySample;
			PhaseStartElapsed = Elapsed;
		}

		void CheckBWheelConfigsEqualBaseline(UCirrovaVehicleComponent* Component, const FString& Label)
		{
			AddCheck(
				Component != nullptr && Component->WheelConfigs.Num() == BaselineBWheelConfigs.Num(),
				FString::Printf(
					TEXT("%s：轮配置数量 %d，基线 %d"),
					*Label,
					Component ? Component->WheelConfigs.Num() : -1,
					BaselineBWheelConfigs.Num()
				)
			);
			if (!Component || Component->WheelConfigs.Num() != BaselineBWheelConfigs.Num())
			{
				return;
			}
			for (int32 Index = 0; Index < Component->WheelConfigs.Num(); ++Index)
			{
				const FCirrovaWheelConfig& Current = Component->WheelConfigs[Index];
				const FCirrovaWheelConfig& Baseline = BaselineBWheelConfigs[Index];
				AddCheck(Current.StableId == Baseline.StableId, FString::Printf(
					TEXT("%s：轮 %d 稳定标识 %d != 基线 %d"),
					*Label,
					Index,
					Current.StableId,
					Baseline.StableId
				));
				AddCheck(
					FVector::Dist(Current.MountLocation, Baseline.MountLocation) <= MountLocationToleranceCm,
					FString::Printf(
						TEXT("%s：轮 %d MountLocation %s != 基线 %s"),
						*Label,
						Index,
						*Current.MountLocation.ToString(),
						*Baseline.MountLocation.ToString()
					)
				);
				AddCheck(
					FMath::IsNearlyEqual(Current.Radius, Baseline.Radius, RadiusTolerance),
					FString::Printf(TEXT("%s：轮 %d Radius 与基线不一致"), *Label, Index)
				);
				AddCheck(
					Current.bSteerable == Baseline.bSteerable,
					FString::Printf(TEXT("%s：轮 %d bSteerable 与基线不一致"), *Label, Index)
				);
				AddCheck(
					FMath::IsNearlyEqual(Current.SuspensionStiffness, Baseline.SuspensionStiffness, 1e-3f),
					FString::Printf(TEXT("%s：轮 %d SuspensionStiffness 与基线不一致"), *Label, Index)
				);
				AddCheck(
					FMath::IsNearlyEqual(Current.SuspensionRestLength, Baseline.SuspensionRestLength, 1e-4f),
					FString::Printf(TEXT("%s：轮 %d SuspensionRestLength 与基线不一致"), *Label, Index)
				);
			}
		}

		void EvaluateRecoveryAndFinish(
			ACirrovaTestDefinitionActorA* LocalA,
			ACirrovaTestDefinitionActorB* LocalB,
			UCirrovaVehicleComponent* CompA,
			UCirrovaVehicleComponent* CompB
		)
		{
			FCirrovaRoleHandle ResolvedRecovery;
			if (ResolveFrontLeft(CompB, ResolvedRecovery, TEXT("T118 B 恢复样本有效")))
			{
				AddCheck(
					HandlesEqual(ResolvedRecovery, HandleBRecovery),
					FString::Printf(
						TEXT("T118 B 恢复重应用样本有效后句柄变化：基线 %s，当前 %s"),
						*HandleText(HandleBRecovery),
						*HandleText(ResolvedRecovery)
					)
				);
			}
			FCirrovaWheelRoleSample BRaw;
			FCirrovaWheelRoleSample BPres;
			const bool bBSampleOk = ValidateRoleSampleMatchesTelemetry(
				CompB, HandleBRecovery, false, TEXT("T118 B 恢复样本 FrontLeft"), &BRaw
			) && ValidateRoleSampleMatchesTelemetry(
				CompB, HandleBRecovery, true, TEXT("T118 B 恢复样本 FrontLeft"), &BPres
			);
			AddCheck(bBSampleOk, TEXT("T118 B 恢复重应用样本与遥测不一致"));
			AddCheck(IsTelemetryFinite(CompB->GetVehicleTelemetry()), TEXT("T118 B 恢复重应用后遥测非有限"));
			AddCheck(AreWheelStatesFinite(CompB), TEXT("T118 B 恢复重应用后车轮遥测非有限"));
			AddMetric(TEXT("t118_b_recovery_raw_steer_deg"), BRaw.SteerAngleDegrees);
			AddMetric(TEXT("t118_b_recovery_raw_spin_rad"), BRaw.SpinAngleRad);

			// A 持续处于资产模式且继续运动，不受 B 清除再恢复影响。
			AddCheck(
				CompA->HasActiveVehicleDefinition() && CompA->GetActiveVehicleDefinition() == DefinitionAsset.Get(),
				TEXT("T118 A 在 B 恢复重应用后退出资产模式")
			);
			CheckWheelConfigs(CompA, TEXT("T118 A B恢复后"), InitialExpectedLocations);
			CheckResolvedPoses(CompA, TEXT("T118 A B恢复后"), InitialExpectedLocations, FString());
			CheckEffectiveRoleBindings(CompA, TEXT("T118 A B恢复后"));
			AddCheck(
				TopologyEqual(CompA->GetRoleTopologySnapshot(), InitialTopologyA),
				TEXT("T118 A 拓扑快照在 B 清除并恢复后变化")
			);
			AddCheck(
				CompA->GetResolvedSettingsHash() == HashAInitial,
				TEXT("T118 A 设置哈希在 B 清除并恢复后变化")
			);
			FCirrovaRoleHandle ResolvedA;
			if (ResolveFrontLeft(CompA, ResolvedA, TEXT("T118 A B恢复后")))
			{
				AddCheck(
					HandlesEqual(ResolvedA, HandleA),
					FString::Printf(
						TEXT("T118 A 句柄在 B 清除并恢复后变化：基线 %s，当前 %s"),
						*HandleText(HandleA),
						*HandleText(ResolvedA)
					)
				);
			}
			ValidateRoleSampleMatchesTelemetry(CompA, HandleA, false, TEXT("T118 A B恢复后 FrontLeft"));
			ValidateRoleSampleMatchesTelemetry(CompA, HandleA, true, TEXT("T118 A B恢复后 FrontLeft"));
			AddCheck(IsTelemetryFinite(CompA->GetVehicleTelemetry()), TEXT("T118 A B恢复后遥测非有限"));
			AddCheck(AreWheelStatesFinite(CompA), TEXT("T118 A B恢复后车轮遥测非有限"));

			const UPrimitiveComponent* ChassisA = LocalA->GetChassis();
			const UPrimitiveComponent* ChassisB = LocalB->GetChassis();
			if (ChassisA && ChassisB)
			{
				const float ADisplacementM = FVector::Dist(
					ChassisA->GetComponentLocation(),
					ClearStartLocationA
				) / 100.0f;
				AddCheck(
					ADisplacementM > MinShortMotionM,
					FString::Printf(
						TEXT("T118 A 在 B 清除/恢复期间位移 %.6f m 过小，未继续运动"),
						ADisplacementM
					)
				);
				AddMetric(TEXT("t118_a_displacement_after_b_clear_m"), ADisplacementM);
			}
			AddMetric(TEXT("t118_a_hash_unchanged_after_b_recovery"), CompA->GetResolvedSettingsHash() == HashAInitial ? 1.0 : 0.0);
			AddMetric(TEXT("t118_b_recovery_samples_valid"), bBSampleOk ? 1.0 : 0.0);

			Complete(TEXT("T118 双普通 Actor 共用定义资产、安装源混合解析与单侧隔离验证通过"));
		}

		TStrongObjectPtr<UCirrovaVehicleDefinition> DefinitionAsset;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> ActorA;
		TWeakObjectPtr<ACirrovaTestDefinitionActorB> ActorB;

		TArray<FCirrovaWheelConfig> BaselineBWheelConfigs;
		uint64 BaselineBSettingsHash = 0;
		TArray<FVector> InitialExpectedLocations;
		TArray<FVector> EditedExpectedLocations;
		float InitialFrontStiffness = 0.0f;
		float EditedFrontStiffness = 0.0f;

		FCirrovaRoleHandle HandleA;
		FCirrovaRoleHandle HandleB;
		FCirrovaRoleHandle HandleBNew;
		FCirrovaRoleHandle HandleBRecovery;
		uint64 HashAInitial = 0;
		uint64 HashBInitial = 0;
		uint64 HashBAfterReapply = 0;
		FCirrovaRoleTopologySnapshot InitialTopologyA;
		FCirrovaRoleTopologySnapshot TopologyBAfterReapply;

		FVector DriveStartLocationA = FVector::ZeroVector;
		FVector DriveStartLocationB = FVector::ZeroVector;
		FVector FreezeStartLocationA = FVector::ZeroVector;
		FVector FreezeStartLocationB = FVector::ZeroVector;
		FVector ReapplyStartLocationA = FVector::ZeroVector;
		FVector ClearStartLocationA = FVector::ZeroVector;

		bool bAutoResolvedA = false;
		bool bAutoResolvedB = false;
		bool bFallbackChecked = false;

		EPhase Phase = EPhase::Initializing;
		float PhaseStartElapsed = 0.0f;
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateDefinitionSharingScenario(const FString& Name)
{
	if (Name == TEXT("T118")) { return MakeUnique<FT118DefinitionSharingScenario>(); }
	return nullptr;
}
