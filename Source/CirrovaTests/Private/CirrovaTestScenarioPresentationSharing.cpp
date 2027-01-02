#include "CirrovaTestScenarios.h"

#include "CirrovaObservation.h"
#include "CirrovaPresentationBinding.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaTestPresentationTargets.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "Components/AudioComponent.h"
#include "Components/BoxComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SceneComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
#pragma region 常量与通用辅助
	constexpr int32 PresentationWheelCount = 4;
	constexpr int32 PresentationStableIds[PresentationWheelCount] = {17, 18, 19, 20};
	constexpr int32 FrontLeftStableId = 17;
	constexpr int32 RearLeftStableId = 19;

	constexpr int32 RigCount = 5;
	constexpr int32 RigA = 0;
	constexpr int32 RigB = 1;
	constexpr int32 RigV0 = 2;
	constexpr int32 RigV1 = 3;
	constexpr int32 RigV2 = 4;

	const TCHAR* const RigDisplayNames[RigCount] = {
		TEXT("A 短轴距"),
		TEXT("B 长轴距"),
		TEXT("V0 无表现"),
		TEXT("V1 完整表现"),
		TEXT("V2 仅轮胎")
	};
	const TCHAR* const RigMetricPrefixes[RigCount] = {
		TEXT("t121_a"),
		TEXT("t121_b"),
		TEXT("t121_v0"),
		TEXT("t121_v1"),
		TEXT("t121_v2")
	};

	constexpr float ScenarioTimeoutSeconds = 30.0f;
	constexpr float InitialReadyTimeoutSeconds = 6.0f;
	constexpr float SampleWaitTimeoutSeconds = 3.0f;
	constexpr float SettleSeconds = 0.25f;
	constexpr float DriveSeconds = 1.2f;
	constexpr float SwapWaitSeconds = 0.25f;
	constexpr float ReEnableWaitSeconds = 0.25f;
	constexpr float LegacyWaitSeconds = 0.25f;

	constexpr float AThrottle = 0.55f;
	constexpr float ASteering = 0.25f;
	constexpr float BThrottle = 0.35f;
	constexpr float BSteering = -0.20f;
	constexpr float BaselineThrottle = 0.45f;
	constexpr float BaselineSteering = 0.15f;
	constexpr int32 DriveGear = 1;

	constexpr float ShortMountHalfWheelbaseCm = 110.0f;
	constexpr float LongMountHalfWheelbaseCm = 165.0f;
	constexpr float MountHalfTrackCm = 80.0f;
	constexpr float MountLocationToleranceCm = 1e-3f;
	constexpr float PoseRotationToleranceDeg = 0.05f;

	constexpr float TransformLocationToleranceCm = 1e-2f;
	constexpr float RotateSampleToleranceDeg = 0.1f;
	constexpr float VisualTravelLocationToleranceCm = 0.1f;
	constexpr float VisualRotationToleranceDeg = 0.1f;
	constexpr float RestScaleTolerance = 1e-3f;
	constexpr float RestLocationToleranceCm = 1e-2f;
	constexpr float RestRotationToleranceDeg = 0.05f;
	constexpr float MinAnimatedLocationCm = 0.05f;
	constexpr float MinAnimatedRotationDeg = 0.5f;
	constexpr float MinSpinRad = 0.25f;
	constexpr float MinTireCaliperDivergenceDeg = 0.5f;

	constexpr float MinDisplacementM = 0.1f;
	constexpr float MinShortMotionM = 0.002f;
	constexpr float MinMotionSpeedMps = 0.01f;
	constexpr float MinSteerDifferenceDeg = 0.5f;
	constexpr float MinSpeedDifferenceKmh = 0.02f;
	constexpr float MinDisplacementDifferenceCm = 5.0f;
	constexpr float EngineRpmSampleTolerance = 0.1f;
	constexpr float MinEngineRpmDifference = 0.5f;

	// 物理数值容差：同装配、同输入下的隔离对比；身份字段仍使用精确断言。
	constexpr float PositionToleranceM = 0.05f;
	constexpr float LinearVelocityToleranceMps = 0.05f;
	constexpr float AngularVelocityToleranceDegPerSec = 1.0f;
	constexpr float EngineRpmTolerance = 8.0f;
	constexpr float WheelOmegaToleranceRadPerSec = 0.5f;
	constexpr float SuspensionToleranceM = 0.005f;
	constexpr float SteeringToleranceDeg = 0.05f;
	constexpr float WheelAngleToleranceRad = 0.05f;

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

	FVector WheelMountLocation(const int32 Index, const bool bLongWheelbase)
	{
		const float HalfWheelbase = bLongWheelbase ? LongMountHalfWheelbaseCm : ShortMountHalfWheelbaseCm;
		const float X = Index < 2 ? HalfWheelbase : -HalfWheelbase;
		const float Y = (Index == 0 || Index == 2) ? -MountHalfTrackCm : MountHalfTrackCm;
		return FVector(X, Y, 0.0f);
	}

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

	bool IsFiniteVector(const FVector& Vector)
	{
		return FMath::IsFinite(Vector.X) && FMath::IsFinite(Vector.Y) && FMath::IsFinite(Vector.Z);
	}

	bool IsFiniteQuat(const FQuat& Quat)
	{
		return FMath::IsFinite(Quat.X) && FMath::IsFinite(Quat.Y)
			&& FMath::IsFinite(Quat.Z) && FMath::IsFinite(Quat.W);
	}

	bool IsFiniteTransform(const FTransform& Transform)
	{
		return IsFiniteVector(Transform.GetLocation())
			&& IsFiniteQuat(Transform.GetRotation())
			&& IsFiniteVector(Transform.GetScale3D());
	}

	float QuatAngleDegrees(const FQuat& Left, const FQuat& Right)
	{
		const FQuat LeftNorm = Left.GetNormalized();
		const FQuat RightNorm = Right.GetNormalized();
		const double Dot = static_cast<double>(LeftNorm.X) * static_cast<double>(RightNorm.X)
			+ static_cast<double>(LeftNorm.Y) * static_cast<double>(RightNorm.Y)
			+ static_cast<double>(LeftNorm.Z) * static_cast<double>(RightNorm.Z)
			+ static_cast<double>(LeftNorm.W) * static_cast<double>(RightNorm.W);
		const float ClampedDot = FMath::Clamp(FMath::Abs(static_cast<float>(Dot)), 0.0f, 1.0f);
		return FMath::RadiansToDegrees(2.0f * FMath::Acos(ClampedDot));
	}

	bool IsRotationNearIdentity(const FQuat& Rotation, const float ToleranceDeg)
	{
		return QuatAngleDegrees(Rotation, FQuat::Identity) <= ToleranceDeg;
	}

	bool TransformNearEqual(
		const FTransform& Left,
		const FTransform& Right,
		const float LocationToleranceCm,
		const float RotationToleranceDeg,
		const float ScaleTolerance
	)
	{
		const float LocationDiff = static_cast<float>(FVector::Dist(
			Left.GetLocation(),
			Right.GetLocation()
		));
		const float RotationDiff = QuatAngleDegrees(Left.GetRotation(), Right.GetRotation());
		const float ScaleDiff = static_cast<float>(FVector::Dist(
			Left.GetScale3D(),
			Right.GetScale3D()
		));
		return LocationDiff <= LocationToleranceCm
			&& RotationDiff <= RotationToleranceDeg
			&& ScaleDiff <= ScaleTolerance;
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

	bool IsWheelStateFinite(const FCirrovaWheelState& Wheel)
	{
		return FMath::IsFinite(Wheel.Radius)
			&& FMath::IsFinite(Wheel.MaxLength)
			&& FMath::IsFinite(Wheel.Omega)
			&& FMath::IsFinite(Wheel.SurfaceSpeed)
			&& FMath::IsFinite(Wheel.SteeringAngleDegrees)
			&& FMath::IsFinite(Wheel.WheelAngleRad)
			&& FMath::IsFinite(Wheel.SuspensionLength)
			&& FMath::IsFinite(Wheel.Compression)
			&& IsFiniteVector(Wheel.ContactPoint)
			&& IsFiniteVector(Wheel.ContactNormal)
			&& IsFiniteVector(Wheel.SuspensionAxis);
	}

	bool AreWheelStatesFinite(const UCirrovaVehicleComponent* Component)
	{
		if (!Component) { return false; }
		const TArray<FCirrovaWheelState>& States = Component->GetWheelStates();
		if (States.Num() != PresentationWheelCount) { return false; }
		for (const FCirrovaWheelState& State : States)
		{
			if (!IsWheelStateFinite(State)) { return false; }
		}
		return true;
	}

	int32 FindConfigIndexByStableId(const UCirrovaVehicleComponent* Component, const int32 StableId)
	{
		if (!Component) { return INDEX_NONE; }
		const TArray<FCirrovaWheelConfig>& ActiveConfigs = Component->GetActiveWheelConfigs();
		for (int32 Index = 0; Index < ActiveConfigs.Num(); ++Index)
		{
			const FCirrovaWheelConfig& Config = ActiveConfigs[Index];
			const int32 EffectiveId = Config.StableId >= 0 ? Config.StableId : Index;
			if (EffectiveId == StableId) { return Index; }
		}
		return INDEX_NONE;
	}

	bool HasDefinitionError(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
	{
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { return true; }
		}
		return false;
	}

	int32 CountPresentationErrors(const TArray<FCirrovaPresentationDiagnostic>& Diagnostics)
	{
		int32 Count = 0;
		for (const FCirrovaPresentationDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { ++Count; }
		}
		return Count;
	}

	bool TopologyEqual(
		const FCirrovaRoleTopologySnapshot& Left,
		const FCirrovaRoleTopologySnapshot& Right
	)
	{
		return Left.GraphEdgeCount == Right.GraphEdgeCount
			&& Left.GraphPortCount == Right.GraphPortCount
			&& Left.RotationalIslandCount == Right.RotationalIslandCount;
	}
#pragma endregion

#pragma region 场景数据结构
	struct FWheelVisualSet
	{
		USceneComponent* Tire = nullptr;
		USceneComponent* Caliper = nullptr;
		USceneComponent* Contact = nullptr;
		USceneComponent* AltTire = nullptr;
		FTransform TireRest = FTransform::Identity;
		FTransform CaliperRest = FTransform::Identity;
		FTransform ContactRest = FTransform::Identity;
		FTransform AltTireRest = FTransform::Identity;
		bool bContactOriginalVisible = false;
	};

	struct FCarRig
	{
		TWeakObjectPtr<AActor> Actor;
		ACirrovaTestDefinitionActorA* AsA = nullptr;
		ACirrovaTestDefinitionActorB* AsB = nullptr;
		UCirrovaVehicleComponent* Component = nullptr;
		UPrimitiveComponent* Chassis = nullptr;
		USceneComponent* Root = nullptr;

		FCirrovaRoleHandle Handles[PresentationWheelCount];
		FWheelVisualSet Wheels[PresentationWheelCount];

		TArray<FCirrovaPresentationBinding> FullBindings;
		TArray<FCirrovaPresentationBinding> TireBindings;
		TArray<FCirrovaPresentationBinding> AltTireBindings;

		UAudioComponent* Audio = nullptr;
		UCirrovaTestPresentationTarget* Custom = nullptr;
		FName AudioBindingName;
		FName CustomBindingName;
		int32 AudioBindingIndex = INDEX_NONE;
		int32 CustomBindingIndex = INDEX_NONE;
		bool bHasAudioCustom = false;

		FVector StartLocation = FVector::ZeroVector;
		int64 InitialRevision = 0;
		uint64 InitialSettingsHash = 0;
		FCirrovaRoleTopologySnapshot InitialTopology;
		bool bInitialCaptured = false;
	};

	struct FPhysicsSnapshot
	{
		bool bValid = false;
		FVector Location = FVector::ZeroVector;
		FVector StartLocation = FVector::ZeroVector;
		FVector Velocity = FVector::ZeroVector;
		FVector AngularVelocityDeg = FVector::ZeroVector;
		bool bGrounded = false;
		float EngineRPM = 0.0f;
		TArray<FCirrovaWheelState> Wheels;
		TArray<int32> StableIds;
		int64 Revision = 0;
		uint64 SettingsHash = 0;
		FCirrovaRoleTopologySnapshot Topology;
	};
#pragma endregion

	class FT121PresentationSharingScenario final : public FCirrovaTestScenario
	{
	public:
		FT121PresentationSharingScenario()
			: FCirrovaTestScenario(TEXT("T121"), ScenarioTimeoutSeconds)
		{
		}

		~FT121PresentationSharingScenario() override
		{
			DestroyOwnedActors();
		}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			UWorld* World = Harness.GetWorld();
			AddCheck(World != nullptr, TEXT("T121 缺少测试世界"));
			if (!World)
			{
				CompleteWithCleanup(TEXT("T121 初始化失败"));
				return;
			}

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			ACirrovaTestGround* GroundActor = Harness.SpawnGround(Ground);
			AddCheck(GroundActor != nullptr, TEXT("T121 地面夹具创建失败"));
			if (!GroundActor)
			{
				CompleteWithCleanup(TEXT("T121 初始化失败"));
				return;
			}

			UCirrovaVehicleDefinition* Definition =
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage(), 16);
			AddCheck(Definition != nullptr, TEXT("T121 临时定义资产创建失败"));
			if (!Definition)
			{
				CompleteWithCleanup(TEXT("T121 初始化失败"));
				return;
			}
			DefinitionAsset = TStrongObjectPtr<UCirrovaVehicleDefinition>(Definition);
			int32 WheelModuleCount = 0;
			for (const FCirrovaGraphModule& Module : Definition->ModuleGraph->Modules)
			{
				if (Module.bEnabled && Module.Module && Module.Module->TypeId == FName(TEXT("Wheel"))) { ++WheelModuleCount; }
			}
			AddCheck(
				WheelModuleCount == PresentationWheelCount,
				TEXT("T121 临时定义资产轮模块数量不是 4")
			);

			const FCirrovaTestDefinitionActorSetup SetupShort = MakeActorSetup(Definition, false);
			const FCirrovaTestDefinitionActorSetup SetupLong = MakeActorSetup(Definition, true);

			const float LateralOffsetsM[RigCount] = {-40.0f, -20.0f, 0.0f, 20.0f, 40.0f};

			{
				const FTransform Transform = Harness.MakeVehicleOnGround(
					Ground, 0.02f, 0.0f, LateralOffsetsM[RigA]
				);
				ACirrovaTestDefinitionActorA* Actor = SpawnRigActor<ACirrovaTestDefinitionActorA>(
					World, Transform, SetupShort, TEXT("T121 ActorA")
				);
				if (!Actor) { CompleteWithCleanup(TEXT("T121 初始化失败")); return; }
				InitRigFromA(Rigs[RigA], Actor);
			}
			{
				const FTransform Transform = Harness.MakeVehicleOnGround(
					Ground, 0.02f, 0.0f, LateralOffsetsM[RigB]
				);
				ACirrovaTestDefinitionActorB* Actor = SpawnRigActor<ACirrovaTestDefinitionActorB>(
					World, Transform, SetupLong, TEXT("T121 ActorB")
				);
				if (!Actor) { CompleteWithCleanup(TEXT("T121 初始化失败")); return; }
				InitRigFromB(Rigs[RigB], Actor);
			}
			for (int32 Index = RigV0; Index <= RigV2; ++Index)
			{
				const FTransform Transform = Harness.MakeVehicleOnGround(
					Ground, 0.02f, 0.0f, LateralOffsetsM[Index]
				);
				ACirrovaTestDefinitionActorA* Actor = SpawnRigActor<ACirrovaTestDefinitionActorA>(
					World,
					Transform,
					SetupShort,
					FString::Printf(TEXT("T121 Actor%s"), RigDisplayNames[Index])
				);
				if (!Actor) { CompleteWithCleanup(TEXT("T121 初始化失败")); return; }
				InitRigFromA(Rigs[Index], Actor);
			}

			for (int32 Index = 0; Index < RigCount; ++Index)
			{
				FCarRig& Rig = Rigs[Index];
				AddCheck(
					IsValid(Rig.Actor.Get()) && Rig.Component != nullptr && Rig.Chassis != nullptr
						&& Rig.Root != nullptr,
					FString::Printf(TEXT("T121 %s 夹具组件缺失"), RigDisplayNames[Index])
				);
			}
			if (IsFinished()) { return; }

			if (!CreateRigVisuals(Rigs[RigA], TEXT("A"), false, false, false)
				|| !CreateRigVisuals(Rigs[RigB], TEXT("B"), true, true, false)
				|| !CreateRigVisuals(Rigs[RigV1], TEXT("V1"), false, false, false)
				|| !CreateRigVisuals(Rigs[RigV2], TEXT("V2"), false, false, true))
			{
				CompleteWithCleanup(TEXT("T121 初始化失败"));
				return;
			}

			for (int32 Index = 0; Index < RigCount; ++Index)
			{
				Rigs[Index].FullBindings = BuildWheelBindings(
					Rigs[Index],
					Index != RigV2,
					Index != RigV2,
					false
				);
			}
			Rigs[RigV0].FullBindings.Reset();
			Rigs[RigV2].FullBindings.Reset();

			AddEnginePresentation(Rigs[RigA], TEXT("A"));
			AddEnginePresentation(Rigs[RigB], TEXT("B"));

			Rigs[RigV2].TireBindings = BuildWheelBindings(Rigs[RigV2], false, false, false);
			Rigs[RigV2].AltTireBindings = BuildWheelBindings(Rigs[RigV2], false, false, true);

			AddCheck(
				Rigs[RigA].FullBindings.Num() == 14
					&& Rigs[RigB].FullBindings.Num() == 14
					&& Rigs[RigV0].FullBindings.IsEmpty()
					&& Rigs[RigV1].FullBindings.Num() == 12
					&& Rigs[RigV2].TireBindings.Num() == PresentationWheelCount
					&& Rigs[RigV2].AltTireBindings.Num() == PresentationWheelCount,
				TEXT("T121 初始表现绑定列表数量异常")
			);
			AddCheck(
				Rigs[RigA].AudioBindingIndex == 12 && Rigs[RigA].CustomBindingIndex == 13
					&& Rigs[RigB].AudioBindingIndex == 12 && Rigs[RigB].CustomBindingIndex == 13,
				TEXT("T121 引擎音频/自定义绑定索引异常")
			);

			Phase = EPhase::Initializing;
			PhaseStartElapsed = Elapsed;
		}

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (Phase == EPhase::Finished) { return; }

			for (int32 Index = 0; Index < RigCount; ++Index)
			{
				FCarRig& Rig = Rigs[Index];
				if (!IsValid(Rig.Actor.Get()) || !Rig.Component || !Rig.Chassis
					|| !IsValid(Rig.Component) || !IsValid(Rig.Chassis))
				{
					AbortWithCheck(FString::Printf(
						TEXT("T121 %s 自建 Actor 或组件丢失"),
						RigDisplayNames[Index]
					));
					return;
				}
			}

			const float PhaseTime = Elapsed - PhaseStartElapsed;
			switch (Phase)
			{
			case EPhase::Initializing:
				TickInitializing(PhaseTime);
				return;
			case EPhase::Settling:
				TickSettling(PhaseTime);
				return;
			case EPhase::Driving:
				TickDriving(PhaseTime);
				return;
			case EPhase::SwapDisableWait:
				TickSwapDisableWait(PhaseTime);
				return;
			case EPhase::ReEnableWait:
				TickReEnableWait(PhaseTime);
				return;
			case EPhase::LegacyDisabledWait:
				TickLegacyDisabledWait(PhaseTime);
				return;
			case EPhase::LegacyReEnableWait:
				TickLegacyReEnableWait(PhaseTime);
				return;
			case EPhase::LegacyClearWait:
				TickLegacyClearWait(PhaseTime);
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
			SwapDisableWait,
			ReEnableWait,
			LegacyDisabledWait,
			LegacyReEnableWait,
			LegacyClearWait,
			Finished
		};

		void DestroyOwnedActors()
		{
			for (FCarRig& Rig : Rigs)
			{
				if (Rig.Component != nullptr && IsValid(Rig.Component))
				{
					Rig.Component->ClearPresentationBindings();
					Rig.Component->ClearCollisionBindings();
				}
				if (Rig.Custom != nullptr)
				{
					Rig.Custom->RemoveFromRoot();
				}
				Rig.Custom = nullptr;
				if (AActor* Actor = Rig.Actor.Get())
				{
					if (IsValid(Actor)) { Actor->Destroy(); }
				}
				Rig.Actor.Reset();
				Rig.AsA = nullptr;
				Rig.AsB = nullptr;
				Rig.Component = nullptr;
				Rig.Chassis = nullptr;
				Rig.Root = nullptr;
			}
			LegacyBox = nullptr;
		}

		void CompleteWithCleanup(const FString& Summary)
		{
			DestroyOwnedActors();
			Complete(Summary);
		}

		void AbortWithCheck(const FString& Reason)
		{
			AddCheck(false, Reason);
			CompleteWithCleanup(TEXT("T121 存在失败项"));
		}

		FCirrovaTestDefinitionActorSetup MakeActorSetup(
			UCirrovaVehicleDefinition* Definition,
			const bool bLongWheelbase
		) const
		{
			FCirrovaTestDefinitionActorSetup Setup;
			Setup.CustomizeComponent = [Definition, bLongWheelbase](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.bLogTelemetryPeriodically = false;
				Vehicle.bDrawDebug = false;
				Vehicle.bEnableAerodynamics = false;
				Vehicle.bKeepVehicleAwake = true;
				Vehicle.bNeverSleep = true;
				Vehicle.SteeringRiseRateDegPerSec = 360.0f;
				Vehicle.SteeringFallRateDegPerSec = 360.0f;
				Vehicle.VehicleDefinition = Definition;
				Vehicle.RoleMountBindings.Reset();
				Vehicle.RoleMountBindings.Reserve(PresentationWheelCount);
				for (int32 Index = 0; Index < PresentationWheelCount; ++Index)
				{
					Vehicle.RoleMountBindings.Add(
						CirrovaTestDefinition::MakeExplicitMountBinding(
							WheelRoleName(Index),
							WheelMountLocation(Index, bLongWheelbase)
						)
					);
				}
			};
			return Setup;
		}

		template <typename TActor>
		TActor* SpawnRigActor(
			UWorld* World,
			const FTransform& Transform,
			const FCirrovaTestDefinitionActorSetup& Setup,
			const FString& Context
		)
		{
			TActor* Actor = World->SpawnActorDeferred<TActor>(
				TActor::StaticClass(),
				Transform,
				nullptr,
				nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn
			);
			AddCheck(Actor != nullptr, Context + TEXT(" 创建失败"));
			if (!Actor) { return nullptr; }
			Actor->Configure(Setup);
			Actor->FinishSpawning(Transform);
			return Actor;
		}

		void InitRigFromA(FCarRig& Rig, ACirrovaTestDefinitionActorA* Actor)
		{
			Rig.Actor = Actor;
			Rig.AsA = Actor;
			Rig.AsB = nullptr;
			Rig.Component = Actor ? Actor->GetVehicleComponent() : nullptr;
			Rig.Chassis = Actor ? Actor->GetChassis() : nullptr;
			Rig.Root = Actor ? Actor->GetRootComponent() : nullptr;
		}

		void InitRigFromB(FCarRig& Rig, ACirrovaTestDefinitionActorB* Actor)
		{
			Rig.Actor = Actor;
			Rig.AsA = nullptr;
			Rig.AsB = Actor;
			Rig.Component = Actor ? Actor->GetVehicleComponent() : nullptr;
			Rig.Chassis = Actor ? Actor->GetChassis() : nullptr;
			Rig.Root = Actor ? Actor->GetRootComponent() : nullptr;
		}

		bool CreateRigVisuals(
			FCarRig& Rig,
			const FString& Prefix,
			const bool bLongWheelbase,
			const bool bLongAppearance,
			const bool bCreateAltTires
		)
		{
			AActor* Owner = Rig.Actor.Get();
			if (!IsValid(Owner) || !Rig.Root) { return false; }

			bool bAllOk = true;
			for (int32 Index = 0; Index < PresentationWheelCount; ++Index)
			{
				const FName RoleName = WheelRoleName(Index);
				const FVector Mount = WheelMountLocation(Index, bLongWheelbase);

				const FTransform TireRest(
					FQuat::Identity,
					Mount + FVector(0.0f, 0.0f, bLongAppearance ? -37.0f : -34.0f),
					bLongAppearance ? FVector(1.15f, 1.15f, 1.15f) : FVector(1.0f, 1.0f, 1.0f)
				);
				const FTransform CaliperRest(
					FQuat::Identity,
					Mount + FVector(0.0f, 0.0f, bLongAppearance ? -27.0f : -24.0f),
					bLongAppearance ? FVector(1.05f, 1.05f, 1.05f) : FVector(1.0f, 1.0f, 1.0f)
				);
				const FTransform ContactRest(
					FQuat::Identity,
					Mount + FVector(0.0f, 0.0f, bLongAppearance ? -71.0f : -68.0f),
					bLongAppearance ? FVector(0.9f, 0.9f, 0.9f) : FVector(1.0f, 1.0f, 1.0f)
				);

				USceneComponent* Tire = CirrovaTestPresentation::AddVisualTarget(
					Owner,
					Rig.Root,
					FName(*FString::Printf(TEXT("%s_%s_Tire"), *Prefix, *RoleName.ToString())),
					TireRest
				);
				USceneComponent* Caliper = CirrovaTestPresentation::AddVisualTarget(
					Owner,
					Rig.Root,
					FName(*FString::Printf(TEXT("%s_%s_Caliper"), *Prefix, *RoleName.ToString())),
					CaliperRest
				);
				USceneComponent* Contact = CirrovaTestPresentation::AddVisualTarget(
					Owner,
					Rig.Root,
					FName(*FString::Printf(TEXT("%s_%s_ContactEffect"), *Prefix, *RoleName.ToString())),
					ContactRest
				);

				AddCheck(
					Tire != nullptr && Caliper != nullptr && Contact != nullptr,
					FString::Printf(TEXT("T121 %s %s 视觉组件创建失败"), *Prefix, *RoleName.ToString())
				);
				if (!Tire || !Caliper || !Contact)
				{
					bAllOk = false;
					continue;
				}

				Owner->AddInstanceComponent(Tire);
				Owner->AddInstanceComponent(Caliper);
				Owner->AddInstanceComponent(Contact);

				Contact->SetVisibility(false, true);

				FWheelVisualSet& Visuals = Rig.Wheels[Index];
				Visuals.Tire = Tire;
				Visuals.Caliper = Caliper;
				Visuals.Contact = Contact;
				Visuals.TireRest = Tire->GetRelativeTransform();
				Visuals.CaliperRest = Caliper->GetRelativeTransform();
				Visuals.ContactRest = Contact->GetRelativeTransform();
				Visuals.bContactOriginalVisible = Contact->IsVisible();

				AddCheck(
					TransformNearEqual(
						Visuals.TireRest,
						TireRest,
						TransformLocationToleranceCm,
						RotateSampleToleranceDeg,
						RestScaleTolerance
					),
					FString::Printf(TEXT("T121 %s %s 轮胎静止变换未按预期设置"), *Prefix, *RoleName.ToString())
				);
				AddCheck(
					!Visuals.bContactOriginalVisible,
					FString::Printf(TEXT("T121 %s %s 接触特效初始不可见设置失败"), *Prefix, *RoleName.ToString())
				);

				if (bCreateAltTires)
				{
					const FTransform AltRest(
						FQuat::Identity,
						Mount + FVector(0.0f, 0.0f, -40.0f),
						FVector(1.25f, 1.25f, 1.25f)
					);
					USceneComponent* AltTire = CirrovaTestPresentation::AddVisualTarget(
						Owner,
						Rig.Root,
						FName(*FString::Printf(TEXT("%s_%s_AltTire"), *Prefix, *RoleName.ToString())),
						AltRest
					);
					AddCheck(
						AltTire != nullptr,
						FString::Printf(TEXT("T121 %s %s 替换轮胎组件创建失败"), *Prefix, *RoleName.ToString())
					);
					if (AltTire)
					{
						Owner->AddInstanceComponent(AltTire);
						Visuals.AltTire = AltTire;
						Visuals.AltTireRest = AltTire->GetRelativeTransform();
						AddCheck(
							TransformNearEqual(
								Visuals.AltTireRest,
								AltRest,
								TransformLocationToleranceCm,
								RotateSampleToleranceDeg,
								RestScaleTolerance
							),
							FString::Printf(TEXT("T121 %s %s 替换轮胎静止变换未按预期设置"), *Prefix, *RoleName.ToString())
						);
						AddCheck(
							!TransformNearEqual(
								Visuals.AltTireRest,
								Visuals.TireRest,
								1.0f,
								0.5f,
								0.01f
							),
							FString::Printf(TEXT("T121 %s %s 替换轮胎与主轮胎静止外观没有差异"), *Prefix, *RoleName.ToString())
						);
					}
					else
					{
						bAllOk = false;
					}
				}
			}
			return bAllOk;
		}

		TArray<FCirrovaPresentationBinding> BuildWheelBindings(
			const FCarRig& Rig,
			const bool bIncludeCaliper,
			const bool bIncludeContact,
			const bool bUseAltTires
		) const
		{
			TArray<FCirrovaPresentationBinding> Out;
			Out.Reserve(PresentationWheelCount * (1 + (bIncludeCaliper ? 1 : 0) + (bIncludeContact ? 1 : 0)));
			for (int32 Index = 0; Index < PresentationWheelCount; ++Index)
			{
				const FName RoleName = WheelRoleName(Index);
				USceneComponent* Tire = bUseAltTires
					? Rig.Wheels[Index].AltTire
					: Rig.Wheels[Index].Tire;
				Out.Add(CirrovaPresentation::MakeWheelTireBinding(RoleName, Tire));
				if (bIncludeCaliper)
				{
					Out.Add(CirrovaPresentation::MakeWheelCaliperBinding(
						RoleName,
						Rig.Wheels[Index].Caliper
					));
				}
				if (bIncludeContact)
				{
					Out.Add(CirrovaPresentation::MakeWheelContactEffectBinding(
						RoleName,
						Rig.Wheels[Index].Contact
					));
				}
			}
			return Out;
		}

		void AddEnginePresentation(FCarRig& Rig, const FString& Tag)
		{
			AActor* Owner = Rig.Actor.Get();
			if (!IsValid(Owner) || !Rig.Root)
			{
				AddCheck(false, FString::Printf(TEXT("T121 %s 引擎表现目标创建缺少宿主"), *Tag));
				return;
			}

			Rig.Audio = CirrovaTestPresentation::AddAudioTarget(
				Owner,
				Rig.Root,
				FName(*FString::Printf(TEXT("%s_AudioTarget"), *Tag))
			);
			Rig.Custom = CirrovaTestPresentation::AddCustomTarget(
				Owner,
				FName(*FString::Printf(TEXT("%s_CustomTarget"), *Tag))
			);
			if (Rig.Custom != nullptr)
			{
				// 自定义目标在绑定清空后仍需在场景生命周期内保持有效以便检查停止接收样本。
				Rig.Custom->AddToRoot();
			}
			AddCheck(
				Rig.Audio != nullptr && Rig.Custom != nullptr,
				FString::Printf(TEXT("T121 %s 引擎音频/自定义目标创建失败"), *Tag)
			);
			if (!Rig.Audio || !Rig.Custom) { return; }
			Owner->AddInstanceComponent(Rig.Audio);

			Rig.AudioBindingName = FName(*FString::Printf(TEXT("%s_EngineAudio"), *Tag));
			Rig.CustomBindingName = FName(*FString::Printf(TEXT("%s_EngineCustom"), *Tag));
			const FName AudioParameterName(*FString::Printf(TEXT("%s_EngineRpm"), *Tag));
			const FName CustomChannelName(*FString::Printf(TEXT("%s_EngineRpmChannel"), *Tag));

			Rig.AudioBindingIndex = Rig.FullBindings.Num();
			Rig.FullBindings.Add(CirrovaPresentation::MakeAudioParameterBinding(
				Rig.AudioBindingName,
				ECirrovaPresentationSource::EngineRPM,
				NAME_None,
				Rig.Audio,
				AudioParameterName,
				1.0f,
				0.0f
			));
			Rig.CustomBindingIndex = Rig.FullBindings.Num();
			Rig.FullBindings.Add(CirrovaPresentation::MakeCustomBinding(
				Rig.CustomBindingName,
				ECirrovaPresentationSource::EngineRPM,
				NAME_None,
				Rig.Custom,
				CustomChannelName,
				1.0f,
				0.0f
			));
			Rig.bHasAudioCustom = true;
		}

		void ApplyFallbackIfNeeded()
		{
			if (bFallbackChecked) { return; }
			bFallbackChecked = true;
			for (int32 Index = 0; Index < RigCount; ++Index)
			{
				FCarRig& Rig = Rigs[Index];
				if (!Rig.Component || Rig.Component->HasActiveVehicleDefinition()) { continue; }
				TArray<FCirrovaDefinitionDiagnostic> Diagnostics;
				const bool bApplied = Rig.Component->TryApplyVehicleDefinition(
					DefinitionAsset.Get(),
					Diagnostics
				);
				AddMetric(
					FString::Printf(TEXT("%s_fallback_apply"), RigMetricPrefixes[Index]),
					bApplied ? 1.0 : 0.0
				);
				AddCheck(
					bApplied,
					FString::Printf(
						TEXT("T121 %s BeginPlay 未自动解析且首帧回退 TryApply 失败"),
						RigDisplayNames[Index]
					)
				);
			}
		}

		bool TryResolveRigReady(FCarRig& Rig, bool& bOutFatal)
		{
			bOutFatal = false;
			UCirrovaVehicleComponent* Comp = Rig.Component;
			if (!Comp)
			{
				AddCheck(false, TEXT("T121 角色解析：组件为空"));
				bOutFatal = true;
				return false;
			}
			if (!Comp->HasActiveVehicleDefinition()
				|| Comp->GetActiveVehicleDefinition() != DefinitionAsset.Get())
			{
				return false;
			}
			if (Comp->GetWheelStableId(0) == -1) { return false; }

			FCirrovaRoleHandle Resolved[PresentationWheelCount];
			for (int32 Index = 0; Index < PresentationWheelCount; ++Index)
			{
				const ECirrovaRoleQueryResult ResolveResult = Comp->ResolveWheelRole(
					WheelRoleName(Index),
					Resolved[Index]
				);
				if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved) { return false; }

				FCirrovaWheelRoleSample RawSample;
				FCirrovaWheelRoleSample PresSample;
				const ECirrovaRoleQueryResult RawResult = Comp->ReadWheelRoleRaw(
					Resolved[Index],
					RawSample
				);
				const ECirrovaRoleQueryResult PresResult = Comp->ReadWheelRolePresentation(
					Resolved[Index],
					PresSample
				);
				if (RawResult == ECirrovaRoleQueryResult::SampleValid
					&& PresResult == ECirrovaRoleQueryResult::SampleValid)
				{
					continue;
				}
				if (IsFatalRoleResult(RawResult) || IsFatalRoleResult(PresResult))
				{
					AddCheck(false, FString::Printf(
						TEXT("T121 角色 %s 样本进入不可恢复状态（原始 %s，表现 %s）"),
						*WheelRoleName(Index).ToString(),
						RoleResultText(RawResult),
						RoleResultText(PresResult)
					));
					bOutFatal = true;
					return false;
				}
				return false;
			}

			for (int32 Index = 0; Index < PresentationWheelCount; ++Index)
			{
				Rig.Handles[Index] = Resolved[Index];
			}
			return true;
		}

		bool AllRigRoleSamplesValid(const FCarRig& Rig, FString& OutDetail) const
		{
			OutDetail.Reset();
			if (!Rig.Component)
			{
				OutDetail = TEXT("组件为空");
				return false;
			}
			for (int32 Index = 0; Index < PresentationWheelCount; ++Index)
			{
				FCirrovaWheelRoleSample RawSample;
				FCirrovaWheelRoleSample PresSample;
				const ECirrovaRoleQueryResult RawResult = Rig.Component->ReadWheelRoleRaw(
					Rig.Handles[Index],
					RawSample
				);
				const ECirrovaRoleQueryResult PresResult = Rig.Component->ReadWheelRolePresentation(
					Rig.Handles[Index],
					PresSample
				);
				if (RawResult != ECirrovaRoleQueryResult::SampleValid
					|| PresResult != ECirrovaRoleQueryResult::SampleValid)
				{
					OutDetail = FString::Printf(
						TEXT("角色 %s 样本无效（原始 %s，表现 %s）"),
						*WheelRoleName(Index).ToString(),
						RoleResultText(RawResult),
						RoleResultText(PresResult)
					);
					return false;
				}
			}
			return true;
		}

		bool AllPresentationSamplesValid(
			const FCarRig& Rig,
			const TArray<FCirrovaPresentationBinding>& Bindings,
			FString& OutDetail
		) const
		{
			OutDetail.Reset();
			if (!Rig.Component)
			{
				OutDetail = TEXT("组件为空");
				return false;
			}
			if (Rig.Component->GetPresentationBindingCount() != Bindings.Num())
			{
				OutDetail = FString::Printf(
					TEXT("绑定数量 %d 与期望 %d 不一致"),
					Rig.Component->GetPresentationBindingCount(),
					Bindings.Num()
				);
				return false;
			}
			for (int32 Index = 0; Index < Bindings.Num(); ++Index)
			{
				FCirrovaPresentationSample Sample;
				if (!Rig.Component->TryGetPresentationSample(Index, Sample) || !Sample.bValid)
				{
					OutDetail = FString::Printf(
						TEXT("绑定 %d (%s) 样本尚未有效"),
						Index,
						*Bindings[Index].BindingName.ToString()
					);
					return false;
				}
			}
			return true;
		}

		void AssertPresentationRoleNames(
			const FCarRig& Rig,
			const FString& Context,
			const FString& MetricPrefix
		)
		{
			if (!Rig.Component)
			{
				AddCheck(false, Context + TEXT("：组件为空"));
				return;
			}
			const TArray<FName> Names = Rig.Component->GetPresentationRoleNames();
			bool bContainsAll = Names.Num() >= PresentationWheelCount;
			for (int32 Index = 0; Index < PresentationWheelCount; ++Index)
			{
				if (!Names.Contains(WheelRoleName(Index))) { bContainsAll = false; }
			}
			AddCheck(
				bContainsAll,
				FString::Printf(
					TEXT("%s：表现角色列表不完整（数量 %d）"),
					*Context,
					Names.Num()
				)
			);
			if (!MetricPrefix.IsEmpty())
			{
				AddMetric(MetricPrefix + TEXT("_presentation_role_count"), Names.Num());
			}
		}

		void AssertPresentationHealthy(
			const FCarRig& Rig,
			const FString& Context,
			const FString& MetricPrefix
		)
		{
			if (!Rig.Component)
			{
				AddCheck(false, Context + TEXT("：组件为空"));
				return;
			}
			const int32 RuntimeErrors = CountPresentationErrors(
				Rig.Component->GetPresentationDiagnostics()
			);
			const int32 ValidationErrors = CountPresentationErrors(
				Rig.Component->ValidatePresentationBindings()
			);
			AddCheck(
				RuntimeErrors == 0 && ValidationErrors == 0,
				FString::Printf(
					TEXT("%s：表现诊断含 Error（运行期 %d，校验 %d）"),
					*Context,
					RuntimeErrors,
					ValidationErrors
				)
			);
			if (!MetricPrefix.IsEmpty())
			{
				AddMetric(MetricPrefix + TEXT("_presentation_runtime_errors"), RuntimeErrors);
				AddMetric(MetricPrefix + TEXT("_presentation_validation_errors"), ValidationErrors);
			}
		}

		void CheckRigIdentityUnchanged(FCarRig& Rig, const FString& Context)
		{
			if (!Rig.Component)
			{
				AddCheck(false, Context + TEXT("：组件为空"));
				return;
			}
			AddCheck(Rig.bInitialCaptured, Context + TEXT("：缺少初始物理身份基线"));
			if (Rig.bInitialCaptured)
			{
				const int64 Revision = Rig.Component->GetAppliedModuleRevision();
				AddCheck(
					Revision == Rig.InitialRevision,
					FString::Printf(
						TEXT("%s：模块修订变化 %lld -> %lld"),
						*Context,
						static_cast<long long>(Rig.InitialRevision),
						static_cast<long long>(Revision)
					)
				);
				const FCirrovaRoleTopologySnapshot Topology =
					Rig.Component->GetRoleTopologySnapshot();
				AddCheck(
					TopologyEqual(Topology, Rig.InitialTopology),
					FString::Printf(
						TEXT("%s：拓扑计数变化 边 %d->%d 端口 %d->%d 旋转岛 %d->%d"),
						*Context,
						Rig.InitialTopology.GraphEdgeCount,
						Topology.GraphEdgeCount,
						Rig.InitialTopology.GraphPortCount,
						Topology.GraphPortCount,
						Rig.InitialTopology.RotationalIslandCount,
						Topology.RotationalIslandCount
					)
				);
				AddCheck(
					Rig.Component->GetResolvedSettingsHash() == Rig.InitialSettingsHash,
					Context + TEXT("：解析设置哈希发生变化")
				);
			}

			bool bHandlesOk = true;
			FString FirstMismatch;
			for (int32 Index = 0; Index < PresentationWheelCount; ++Index)
			{
				FCirrovaRoleHandle Resolved;
				const ECirrovaRoleQueryResult QueryResult = Rig.Component->ResolveWheelRole(
					WheelRoleName(Index),
					Resolved
				);
				if (QueryResult != ECirrovaRoleQueryResult::HandleResolved
					|| !HandlesEqual(Resolved, Rig.Handles[Index]))
				{
					bHandlesOk = false;
					FirstMismatch = FString::Printf(
						TEXT("角色 %s 解析 %s，基线 %s，当前 %s"),
						*WheelRoleName(Index).ToString(),
						RoleResultText(QueryResult),
						*HandleText(Rig.Handles[Index]),
						*HandleText(Resolved)
					);
					break;
				}
			}
			AddCheck(bHandlesOk, FString::Printf(TEXT("%s：角色身份变化（%s）"), *Context, *FirstMismatch));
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

		void RecordHashMetrics(const FString& Prefix, const uint64 Hash)
		{
			AddMetric(Prefix + TEXT("_low"), static_cast<double>(static_cast<uint32>(Hash)));
			AddMetric(Prefix + TEXT("_high"), static_cast<double>(static_cast<uint32>(Hash >> 32)));
		}

		void RunInitialStructureChecks()
		{
			for (int32 RigIndex = 0; RigIndex < RigCount; ++RigIndex)
			{
				FCarRig& Rig = Rigs[RigIndex];
				const FString Label = FString::Printf(
					TEXT("T121 %s 初始"),
					RigDisplayNames[RigIndex]
				);
				UCirrovaVehicleComponent* Comp = Rig.Component;
				AddCheck(Comp != nullptr && Rig.Chassis != nullptr, Label + TEXT("：组件或底盘为空"));
				if (!Comp || !Rig.Chassis) { continue; }

				AddCheck(
					Comp->HasActiveVehicleDefinition()
						&& Comp->GetActiveVehicleDefinition() == DefinitionAsset.Get(),
					Label + TEXT("：未处于共享定义资产模式")
				);
				AddCheck(
					!HasDefinitionError(Comp->GetDefinitionDiagnostics()),
					Label + TEXT("：定义诊断含 Error")
				);
				AddCheck(
					Comp->GetActiveWheelConfigs().Num() == PresentationWheelCount,
					Label + TEXT("：轮配置数量不是 4")
				);

				for (int32 Index = 0; Index < PresentationWheelCount; ++Index)
				{
					AddCheck(
						Rig.Handles[Index].RoleName == WheelRoleName(Index)
							&& Rig.Handles[Index].ProviderStableId == PresentationStableIds[Index],
						FString::Printf(
							TEXT("%s：角色 %s 解析身份异常（稳定标识 %lld）"),
							*Label,
							*WheelRoleName(Index).ToString(),
							static_cast<long long>(Rig.Handles[Index].ProviderStableId)
						)
					);
				}
				AddCheck(
					Rig.Handles[0].ProviderStableId == FrontLeftStableId,
					Label + TEXT("：FrontLeft 稳定标识不是 17")
				);
				AddCheck(
					Rig.Handles[2].ProviderStableId == RearLeftStableId,
					Label + TEXT("：RearLeft 稳定标识不是 19")
				);

				AssertPresentationRoleNames(
					Rig,
					Label,
					FString(RigMetricPrefixes[RigIndex]) + TEXT("_initial")
				);

				const bool bLongWheelbase = RigIndex == RigB;
				const float ExpectedHalfWheelbase = bLongWheelbase
					? LongMountHalfWheelbaseCm
					: ShortMountHalfWheelbaseCm;
				for (int32 Index = 0; Index < PresentationWheelCount; ++Index)
				{
					const int32 ConfigIndex = FindConfigIndexByStableId(
						Comp,
						PresentationStableIds[Index]
					);
					AddCheck(ConfigIndex != INDEX_NONE, FString::Printf(
						TEXT("%s：缺少稳定标识 %d 的轮配置"),
						*Label,
						PresentationStableIds[Index]
					));
					if (ConfigIndex == INDEX_NONE) { continue; }

					const FCirrovaWheelConfig& Config = Comp->GetActiveWheelConfigs()[ConfigIndex];
					const FVector ExpectedMount = WheelMountLocation(Index, bLongWheelbase);
					AddCheck(
						Config.StableId == PresentationStableIds[Index],
						FString::Printf(
							TEXT("%s：轮配置索引 %d 稳定标识 %d != %d"),
							*Label,
							ConfigIndex,
							Config.StableId,
							PresentationStableIds[Index]
						)
					);
					AddCheck(
						FVector::Dist(Config.MountLocation, ExpectedMount) <= MountLocationToleranceCm,
						FString::Printf(
							TEXT("%s：稳定标识 %d 的 WheelConfigs.MountLocation %s 与预期 %s 不一致"),
							*Label,
							PresentationStableIds[Index],
							*Config.MountLocation.ToString(),
							*ExpectedMount.ToString()
						)
					);

					FTransform Pose;
					const bool bHasPose = Comp->TryGetResolvedRoleMountPose(
						WheelRoleName(Index),
						Pose
					);
					AddCheck(bHasPose, FString::Printf(
						TEXT("%s：角色 %s 缺少已冻结安装位姿"),
						*Label,
						*WheelRoleName(Index).ToString()
					));
					if (!bHasPose) { continue; }
					AddCheck(
						FVector::Dist(Pose.GetLocation(), ExpectedMount) <= MountLocationToleranceCm,
						FString::Printf(
							TEXT("%s：角色 %s 安装位姿 %s 与预期 %s 不一致"),
							*Label,
							*WheelRoleName(Index).ToString(),
							*Pose.GetLocation().ToString(),
							*ExpectedMount.ToString()
						)
					);
					AddCheck(
						IsRotationNearIdentity(Pose.GetRotation(), PoseRotationToleranceDeg),
						FString::Printf(
							TEXT("%s：角色 %s 安装位姿旋转不是单位旋转"),
							*Label,
							*WheelRoleName(Index).ToString()
						)
					);
					if (Index == 0 || Index == 2)
					{
						RecordPoseMetrics(
							FString(RigMetricPrefixes[RigIndex]) + TEXT("_mount"),
							WheelRoleName(Index),
							Pose
						);
					}
				}

				FTransform PoseFL;
				FTransform PoseRL;
				const bool bHasWheelbasePoses =
					Comp->TryGetResolvedRoleMountPose(WheelRoleName(0), PoseFL)
					&& Comp->TryGetResolvedRoleMountPose(WheelRoleName(2), PoseRL);
				AddCheck(bHasWheelbasePoses, Label + TEXT("：缺少前/后左安装位姿，无法计算轴距"));
				if (bHasWheelbasePoses)
				{
					const float Wheelbase = static_cast<float>(FVector::Dist(
						PoseFL.GetLocation(),
						PoseRL.GetLocation()
					));
					const float ExpectedWheelbase = ExpectedHalfWheelbase * 2.0f;
					AddCheck(
						FMath::IsNearlyEqual(Wheelbase, ExpectedWheelbase, 0.05f),
						FString::Printf(
							TEXT("%s：轴距 %.6f cm 与预期 %.6f cm 不一致"),
							*Label,
							Wheelbase,
							ExpectedWheelbase
						)
					);
					AddMetric(
						FString::Printf(TEXT("%s_wheelbase_cm"), RigMetricPrefixes[RigIndex]),
						Wheelbase
					);
				}

				const FCirrovaRoleTopologySnapshot Topology = Comp->GetRoleTopologySnapshot();
				AddCheck(
					Topology.GraphEdgeCount > 0
						&& Topology.GraphPortCount > 0
						&& Topology.RotationalIslandCount > 0,
					FString::Printf(
						TEXT("%s：拓扑计数应均为正（边 %d，端口 %d，旋转岛 %d）"),
						*Label,
						Topology.GraphEdgeCount,
						Topology.GraphPortCount,
						Topology.RotationalIslandCount
					)
				);
				if (RigIndex > 0 && Rigs[0].Component)
				{
					AddCheck(
						TopologyEqual(Topology, Rigs[0].InitialTopology),
						FString::Printf(
							TEXT("%s：拓扑计数与 A 不一致（边 %d/%d，端口 %d/%d，旋转岛 %d/%d）"),
							*Label,
							Topology.GraphEdgeCount,
							Rigs[0].InitialTopology.GraphEdgeCount,
							Topology.GraphPortCount,
							Rigs[0].InitialTopology.GraphPortCount,
							Topology.RotationalIslandCount,
							Rigs[0].InitialTopology.RotationalIslandCount
						)
					);
				}

				Rig.InitialTopology = Topology;
				Rig.InitialRevision = Comp->GetAppliedModuleRevision();
				Rig.InitialSettingsHash = Comp->GetResolvedSettingsHash();
				Rig.bInitialCaptured = true;

				AddMetric(
					FString::Printf(TEXT("%s_graph_edges"), RigMetricPrefixes[RigIndex]),
					Topology.GraphEdgeCount
				);
				AddMetric(
					FString::Printf(TEXT("%s_graph_ports"), RigMetricPrefixes[RigIndex]),
					Topology.GraphPortCount
				);
				AddMetric(
					FString::Printf(TEXT("%s_rotational_islands"), RigMetricPrefixes[RigIndex]),
					Topology.RotationalIslandCount
				);
				AddMetric(
					FString::Printf(TEXT("%s_revision"), RigMetricPrefixes[RigIndex]),
					static_cast<double>(Rig.InitialRevision)
				);
				if (RigIndex == RigA || RigIndex == RigB)
				{
					RecordHashMetrics(
						FString::Printf(TEXT("%s_settings_hash"), RigMetricPrefixes[RigIndex]),
						Rig.InitialSettingsHash
					);
				}

				AddCheck(
					Comp->GetPresentationBindingCount() == 0,
					Label + TEXT("：初始应无表现绑定")
				);
				AddCheck(Comp->IsPresentationEnabled(), Label + TEXT("：初始表现开关应启用"));
			}

			AddCheck(
				Rigs[RigA].Component && Rigs[RigB].Component
					&& Rigs[RigA].Component->GetActiveVehicleDefinition()
						== Rigs[RigB].Component->GetActiveVehicleDefinition()
					&& Rigs[RigA].Component->GetActiveVehicleDefinition() == DefinitionAsset.Get(),
				TEXT("T121 A/B 未共享同一份定义资产指针")
			);
			AddCheck(
				Rigs[RigA].Component != Rigs[RigB].Component
					&& Rigs[RigA].Actor.Get() != Rigs[RigB].Actor.Get(),
				TEXT("T121 A/B 使用了同一个 Actor 或载具组件实例")
			);
			AddCheck(
				Rigs[RigA].Wheels[0].Tire != nullptr && Rigs[RigB].Wheels[0].Tire != nullptr
					&& Rigs[RigA].Wheels[0].Tire != Rigs[RigB].Wheels[0].Tire,
				TEXT("T121 A/B 轮胎表现目标未相互独立")
			);

			// 轴距差异与安装位姿差异已由逐角色检查体现；这里记录两者差值与设置哈希关系。
			FTransform A_FL;
			FTransform A_RL;
			FTransform B_FL;
			FTransform B_RL;
			if (Rigs[RigA].Component && Rigs[RigB].Component
				&& Rigs[RigA].Component->TryGetResolvedRoleMountPose(WheelRoleName(0), A_FL)
				&& Rigs[RigA].Component->TryGetResolvedRoleMountPose(WheelRoleName(2), A_RL)
				&& Rigs[RigB].Component->TryGetResolvedRoleMountPose(WheelRoleName(0), B_FL)
				&& Rigs[RigB].Component->TryGetResolvedRoleMountPose(WheelRoleName(2), B_RL))
			{
				const float WheelbaseA = static_cast<float>(FVector::Dist(
					A_FL.GetLocation(),
					A_RL.GetLocation()
				));
				const float WheelbaseB = static_cast<float>(FVector::Dist(
					B_FL.GetLocation(),
					B_RL.GetLocation()
				));
				AddCheck(
					WheelbaseB > WheelbaseA + 100.0f,
					FString::Printf(
						TEXT("T121 长轴距 B %.3f cm 未明显大于短轴距 A %.3f cm"),
						WheelbaseB,
						WheelbaseA
					)
				);
				AddMetric(TEXT("t121_ab_wheelbase_diff_cm"), static_cast<double>(WheelbaseB - WheelbaseA));
				AddMetric(TEXT("t121_ab_wheelbase_sum_cm"), static_cast<double>(WheelbaseB + WheelbaseA));
			}
			AddMetric(
				TEXT("t121_ab_settings_hash_equal"),
				Rigs[RigA].InitialSettingsHash == Rigs[RigB].InitialSettingsHash ? 1.0 : 0.0
			);
		}

		void ApplyInitialPresentationBindings()
		{
			for (int32 Index = 0; Index < RigCount; ++Index)
			{
				FCarRig& Rig = Rigs[Index];
				if (!Rig.Component) { continue; }
				const TArray<FCirrovaPresentationBinding>& Bindings =
					Index == RigV2 ? Rig.TireBindings : Rig.FullBindings;
				Rig.Component->SetPresentationBindings(Bindings);
				AddCheck(
					Rig.Component->GetPresentationBindingCount() == Bindings.Num(),
					FString::Printf(
						TEXT("T121 %s 初始绑定数量 %d != %d"),
						RigDisplayNames[Index],
						Rig.Component->GetPresentationBindingCount(),
						Bindings.Num()
					)
				);
				AddCheck(
					Rig.Component->IsPresentationEnabled(),
					FString::Printf(TEXT("T121 %s 初始绑定后表现开关应启用"), RigDisplayNames[Index])
				);
				AssertPresentationHealthy(
					Rig,
					FString::Printf(TEXT("T121 %s 初始绑定后"), RigDisplayNames[Index]),
					FString::Printf(TEXT("%s_initial_bind"), RigMetricPrefixes[Index])
				);
			}
			AddCheck(
				Rigs[RigV0].Component && Rigs[RigV0].Component->GetPresentationBindingCount() == 0,
				TEXT("T121 V0 初始应保持零表现绑定")
			);
		}

		void TickInitializing(const float PhaseTime)
		{
			ApplyFallbackIfNeeded();

			for (int32 Index = 0; Index < RigCount; ++Index)
			{
				FCarRig& Rig = Rigs[Index];
				if (!Rig.Component || !Rig.Component->HasActiveVehicleDefinition()
					|| Rig.Component->GetActiveVehicleDefinition() != DefinitionAsset.Get())
				{
					if (PhaseTime > InitialReadyTimeoutSeconds)
					{
						AbortWithCheck(FString::Printf(
							TEXT("T121 %s 等待 BeginPlay 自动解析共享资产超时"),
							RigDisplayNames[Index]
						));
					}
					return;
				}
			}

			if (!bInitialRolesReady)
			{
				for (int32 Index = 0; Index < RigCount; ++Index)
				{
					bool bFatal = false;
					const bool bReady = TryResolveRigReady(Rigs[Index], bFatal);
					if (bFatal)
					{
						CompleteWithCleanup(TEXT("T121 初始角色观测不可恢复"));
						return;
					}
					if (!bReady)
					{
						if (PhaseTime > InitialReadyTimeoutSeconds)
						{
							AbortWithCheck(FString::Printf(
								TEXT("T121 %s 等待初始角色样本有效超时"),
								RigDisplayNames[Index]
							));
						}
						return;
					}
				}
				bInitialRolesReady = true;
			}

			if (!bInitialChecksDone)
			{
				RunInitialStructureChecks();
				bInitialChecksDone = true;
				if (IsFinished()) { return; }
			}

			if (!bInitialBindingsApplied)
			{
				ApplyInitialPresentationBindings();
				bInitialBindingsApplied = true;
				if (IsFinished()) { return; }
			}

			FString Detail;
			for (int32 Index = 0; Index < RigCount; ++Index)
			{
				const TArray<FCirrovaPresentationBinding>& Bindings =
					Index == RigV2 ? Rigs[Index].TireBindings : Rigs[Index].FullBindings;
				if (!AllPresentationSamplesValid(Rigs[Index], Bindings, Detail))
				{
					if (PhaseTime > InitialReadyTimeoutSeconds + SampleWaitTimeoutSeconds)
					{
						AbortWithCheck(FString::Printf(
							TEXT("T121 %s 初始表现样本超时：%s"),
							RigDisplayNames[Index],
							*Detail
						));
					}
					return;
				}
			}

			Phase = EPhase::Settling;
			PhaseStartElapsed = Elapsed;
		}

		void SetRigInputs(
			FCarRig& Rig,
			const float Throttle,
			const float Steering,
			const float Brake,
			const int32 Gear
		)
		{
			if (Rig.AsA)
			{
				Rig.AsA->SetInputs(Throttle, Steering, Brake, Gear);
			}
			else if (Rig.AsB)
			{
				Rig.AsB->SetInputs(Throttle, Steering, Brake, Gear);
			}
			else
			{
				AddCheck(false, TEXT("T121 输入设置缺少有效 Actor"));
			}
		}

		void TickSettling(const float PhaseTime)
		{
			if (!bInputsApplied)
			{
				bInputsApplied = true;
				SetRigInputs(Rigs[RigA], AThrottle, ASteering, 0.0f, DriveGear);
				SetRigInputs(Rigs[RigB], BThrottle, BSteering, 0.0f, DriveGear);
				for (int32 Index = RigV0; Index <= RigV2; ++Index)
				{
					SetRigInputs(
						Rigs[Index],
						BaselineThrottle,
						BaselineSteering,
						0.0f,
						DriveGear
					);
				}
			}
			if (PhaseTime < SettleSeconds) { return; }

			for (int32 Index = 0; Index < RigCount; ++Index)
			{
				FCarRig& Rig = Rigs[Index];
				Rig.StartLocation = Rig.Chassis->GetComponentLocation();
				AddMetric(
					FString::Printf(TEXT("%s_drive_start_x"), RigMetricPrefixes[Index]),
					Rig.StartLocation.X
				);
				AddMetric(
					FString::Printf(TEXT("%s_drive_start_y"), RigMetricPrefixes[Index]),
					Rig.StartLocation.Y
				);
			}
			Phase = EPhase::Driving;
			PhaseStartElapsed = Elapsed;
		}

		void TickDriving(const float PhaseTime)
		{
			if (PhaseTime < DriveSeconds) { return; }

			FString Detail;
			for (int32 Index = 0; Index < RigCount; ++Index)
			{
				const TArray<FCirrovaPresentationBinding>& Bindings =
					Index == RigV2 ? Rigs[Index].TireBindings : Rigs[Index].FullBindings;
				if (!AllPresentationSamplesValid(Rigs[Index], Bindings, Detail))
				{
					if (PhaseTime > DriveSeconds + SampleWaitTimeoutSeconds)
					{
						AbortWithCheck(FString::Printf(
							TEXT("T121 %s 驱动阶段等待表现样本超时：%s"),
							RigDisplayNames[Index],
							*Detail
						));
					}
					return;
				}
				if (!AllRigRoleSamplesValid(Rigs[Index], Detail))
				{
					if (PhaseTime > DriveSeconds + SampleWaitTimeoutSeconds)
					{
						AbortWithCheck(FString::Printf(
							TEXT("T121 %s 驱动阶段等待角色样本超时：%s"),
							RigDisplayNames[Index],
							*Detail
						));
					}
					return;
				}
			}

			EvaluateDrivePhase();
			if (IsFinished()) { return; }

			ClearARigPresentation();
			BeginSwapAndDisable();
			if (IsFinished()) { return; }

			Phase = EPhase::SwapDisableWait;
			PhaseStartElapsed = Elapsed;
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
			const auto Check = [this, &bOk, &Context, ViewText](
				const bool bCondition,
				const FString& Detail
			)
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

			Check(
				Sample.RoleName == Handle.RoleName,
				FString::Printf(
					TEXT("样本角色名 %s 与句柄 %s 不一致"),
					*Sample.RoleName.ToString(),
					*Handle.RoleName.ToString()
				)
			);
			Check(
				Sample.ProviderStableId == Handle.ProviderStableId,
				FString::Printf(
					TEXT("样本稳定标识 %lld 与句柄 %lld 不一致"),
					static_cast<long long>(Sample.ProviderStableId),
					static_cast<long long>(Handle.ProviderStableId)
				)
			);
			Check(
				Sample.WheelSlot == Handle.WheelSlot,
				FString::Printf(
					TEXT("样本槽位 %d 与句柄 %d 不一致"),
					Sample.WheelSlot,
					Handle.WheelSlot
				)
			);
			Check(
				Sample.VehicleGeneration == Handle.VehicleGeneration,
				FString::Printf(
					TEXT("样本代次 %d 与句柄 %d 不一致"),
					Sample.VehicleGeneration,
					Handle.VehicleGeneration
				)
			);
			Check(
				Sample.LayoutId == Handle.LayoutId,
				FString::Printf(
					TEXT("样本布局 %lld 与句柄 %lld 不一致"),
					static_cast<long long>(Sample.LayoutId),
					static_cast<long long>(Handle.LayoutId)
				)
			);
			Check(
				Sample.bPresentation == bPresentation,
				FString::Printf(
					TEXT("bPresentation=%d，期望 %d"),
					Sample.bPresentation ? 1 : 0,
					bPresentation ? 1 : 0
				)
			);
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
			const TArray<FCirrovaInterpolatedWheelState>& Interpolated =
				Component->GetInterpolatedWheelStates();
			if (!WheelStates.IsValidIndex(Handle.WheelSlot)
				|| !Interpolated.IsValidIndex(Handle.WheelSlot))
			{
				Check(false, FString::Printf(
					TEXT("槽位 %d 越界（原始轮态 %d，插值 %d）"),
					Handle.WheelSlot,
					WheelStates.Num(),
					Interpolated.Num()
				));
				return false;
			}

			const int32 ConfigIndex = FindConfigIndexByStableId(
				Component,
				static_cast<int32>(Handle.ProviderStableId)
			);
			Check(ConfigIndex != INDEX_NONE, FString::Printf(
				TEXT("未找到稳定标识 %lld 的有效轮配置"),
				static_cast<long long>(Handle.ProviderStableId)
			));
			if (ConfigIndex == INDEX_NONE) { return false; }
			const float ConfigRestLength = Component->GetActiveWheelConfigs()[ConfigIndex].SuspensionRestLength;

			const FCirrovaInterpolatedWheelState& Interp = Interpolated[Handle.WheelSlot];
			Check(
				FMath::IsNearlyEqual(Interp.RestLength, ConfigRestLength, 1e-4f),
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
						&& FMath::IsNearlyEqual(Sample.TravelM, ExpectedTravel, 1e-4f),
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
						&& FMath::IsNearlyEqual(Sample.TravelM, ExpectedTravel, 1e-4f),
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

		void AssertRigTargetsAtRest(
			const FCarRig& Rig,
			const bool bCheckTire,
			const bool bCheckAltTire,
			const bool bCheckCaliper,
			const bool bCheckContact,
			const bool bExpectedContactVisible,
			const FString& Context,
			const FString& MetricPrefix
		)
		{
			bool bAllOk = true;
			FString FirstError;
			float MaxLocationDeviation = 0.0f;

			const auto CheckTarget = [&](
				USceneComponent* Target,
				const FTransform& Rest,
				const FString& Label
			)
			{
				if (!Target || !IsValid(Target))
				{
					bAllOk = false;
					if (FirstError.IsEmpty())
					{
						FirstError = FString::Printf(TEXT("%s 目标缺失"), *Label);
					}
					return;
				}
				const FTransform Current = Target->GetRelativeTransform();
				const float LocationDiff = static_cast<float>(FVector::Dist(
					Current.GetLocation(),
					Rest.GetLocation()
				));
				const float RotationDiff = QuatAngleDegrees(
					Current.GetRotation(),
					Rest.GetRotation()
				);
				const float ScaleDiff = static_cast<float>(FVector::Dist(
					Current.GetScale3D(),
					Rest.GetScale3D()
				));
				MaxLocationDeviation = FMath::Max(MaxLocationDeviation, LocationDiff);
				if (LocationDiff > RestLocationToleranceCm
					|| RotationDiff > RestRotationToleranceDeg
					|| ScaleDiff > RestScaleTolerance)
				{
					bAllOk = false;
					if (FirstError.IsEmpty())
					{
						FirstError = FString::Printf(
							TEXT("%s 未恢复 rest（位置 %.6f cm，旋转 %.6f deg，尺度 %.6f）"),
							*Label,
							LocationDiff,
							RotationDiff,
							ScaleDiff
						);
					}
				}
			};

			for (int32 Index = 0; Index < PresentationWheelCount; ++Index)
			{
				const FWheelVisualSet& Visuals = Rig.Wheels[Index];
				const FString RoleName = WheelRoleName(Index).ToString();
				if (bCheckTire)
				{
					CheckTarget(
						Visuals.Tire,
						Visuals.TireRest,
						FString::Printf(TEXT("%s Tire"), *RoleName)
					);
				}
				if (bCheckAltTire)
				{
					CheckTarget(
						Visuals.AltTire,
						Visuals.AltTireRest,
						FString::Printf(TEXT("%s AltTire"), *RoleName)
					);
				}
				if (bCheckCaliper)
				{
					CheckTarget(
						Visuals.Caliper,
						Visuals.CaliperRest,
						FString::Printf(TEXT("%s Caliper"), *RoleName)
					);
				}
				if (bCheckContact)
				{
					CheckTarget(
						Visuals.Contact,
						Visuals.ContactRest,
						FString::Printf(TEXT("%s Contact"), *RoleName)
					);
					if (Visuals.Contact && Visuals.Contact->IsVisible() != bExpectedContactVisible)
					{
						bAllOk = false;
						if (FirstError.IsEmpty())
						{
							FirstError = FString::Printf(
								TEXT("%s Contact 可见性 %d != 期望 %d"),
								*RoleName,
								Visuals.Contact->IsVisible() ? 1 : 0,
								bExpectedContactVisible ? 1 : 0
							);
						}
					}
				}
			}

			AddCheck(bAllOk, FString::Printf(TEXT("%s：%s"), *Context, *FirstError));
			if (!MetricPrefix.IsEmpty())
			{
				AddMetric(
					MetricPrefix + TEXT("_max_rest_location_deviation_cm"),
					MaxLocationDeviation
				);
			}
		}

		void VerifyWheelPresentation(
			FCarRig& Rig,
			const bool bIncludeCaliper,
			const bool bIncludeContact,
			const bool bUseAltTires,
			const TArray<FCirrovaPresentationBinding>& Bindings,
			const FString& Context,
			const FString& MetricPrefix
		)
		{
			UCirrovaVehicleComponent* Comp = Rig.Component;
			AddCheck(Comp != nullptr, Context + TEXT("：组件为空"));
			if (!Comp) { return; }
			AddCheck(
				Comp->GetPresentationBindingCount() == Bindings.Num(),
				FString::Printf(
					TEXT("%s：绑定数量 %d != %d"),
					*Context,
					Comp->GetPresentationBindingCount(),
					Bindings.Num()
				)
			);

			const int32 PerRoleCount =
				1 + (bIncludeCaliper ? 1 : 0) + (bIncludeContact ? 1 : 0);
			const int32 ExpectedWheelBindingCount = PresentationWheelCount * PerRoleCount;
			AddCheck(
				Bindings.Num() >= ExpectedWheelBindingCount,
				FString::Printf(
					TEXT("%s：绑定列表数量 %d < %d"),
					*Context,
					Bindings.Num(),
					ExpectedWheelBindingCount
				)
			);

			const TArray<FCirrovaInterpolatedWheelState>& Interpolated =
				Comp->GetInterpolatedWheelStates();
			int32 BindingIndex = 0;
			for (int32 RoleIndex = 0; RoleIndex < PresentationWheelCount; ++RoleIndex)
			{
				const FName RoleName = WheelRoleName(RoleIndex);
				const FString RoleContext = Context + TEXT(" ") + RoleName.ToString();
				const int32 TireIndex = BindingIndex++;
				const int32 CaliperIndex = bIncludeCaliper ? BindingIndex++ : INDEX_NONE;
				const int32 ContactIndex = bIncludeContact ? BindingIndex++ : INDEX_NONE;

				FCirrovaWheelRoleSample RawSample;
				FCirrovaWheelRoleSample PresSample;
				const ECirrovaRoleQueryResult RawResult = Comp->ReadWheelRoleRaw(
					Rig.Handles[RoleIndex],
					RawSample
				);
				const ECirrovaRoleQueryResult PresResult = Comp->ReadWheelRolePresentation(
					Rig.Handles[RoleIndex],
					PresSample
				);
				AddCheck(
					RawResult == ECirrovaRoleQueryResult::SampleValid
						&& PresResult == ECirrovaRoleQueryResult::SampleValid,
					FString::Printf(
						TEXT("%s：角色样本无效（原始 %s，表现 %s）"),
						*RoleContext,
						RoleResultText(RawResult),
						RoleResultText(PresResult)
					)
				);
				if (RawResult != ECirrovaRoleQueryResult::SampleValid
					|| PresResult != ECirrovaRoleQueryResult::SampleValid)
				{
					continue;
				}

				if (!Interpolated.IsValidIndex(Rig.Handles[RoleIndex].WheelSlot))
				{
					AddCheck(false, RoleContext + TEXT("：插值轮状态槽位越界"));
					continue;
				}
				const FCirrovaInterpolatedWheelState& WheelInterp =
					Interpolated[Rig.Handles[RoleIndex].WheelSlot];

				USceneComponent* TireTarget = bUseAltTires
					? Rig.Wheels[RoleIndex].AltTire
					: Rig.Wheels[RoleIndex].Tire;
				const FTransform TireRest = bUseAltTires
					? Rig.Wheels[RoleIndex].AltTireRest
					: Rig.Wheels[RoleIndex].TireRest;
				AddCheck(TireTarget != nullptr && IsValid(TireTarget), RoleContext + TEXT("：轮胎目标无效"));
				if (!TireTarget || !IsValid(TireTarget)) { continue; }

				const FTransform TireTM = TireTarget->GetRelativeTransform();
				FCirrovaPresentationSample TireSample;
				const bool bTireSampleOk = Comp->TryGetPresentationSample(TireIndex, TireSample);
				AddCheck(bTireSampleOk && TireSample.bValid, RoleContext + TEXT("：轮胎表现样本无效"));
				if (bTireSampleOk && TireSample.bValid)
				{
					AddCheck(
						TireSample.TargetKind == ECirrovaPresentationTargetKind::SceneComponentTransform
							&& TireSample.Source == ECirrovaPresentationSource::WheelTravel
							&& TireSample.RoleName == RoleName,
						RoleContext + TEXT("：轮胎表现样本元数据不匹配")
					);
					AddCheck(
						IsFiniteVector(TireSample.LocationValue)
							&& IsFiniteQuat(TireSample.RotationValue),
						RoleContext + TEXT("：轮胎表现样本位置/旋转非有限")
					);
					AddCheck(
						FVector::Dist(TireSample.LocationValue, TireTM.GetLocation())
								<= TransformLocationToleranceCm
							&& QuatAngleDegrees(TireSample.RotationValue, TireTM.GetRotation())
								<= RotateSampleToleranceDeg,
						RoleContext + TEXT("：轮胎表现样本与目标变换不一致")
					);
					AddCheck(
						TireSample.bBoolValue == PresSample.bInContact,
						RoleContext + TEXT("：轮胎表现样本接地值与角色样本不一致")
					);
				}

				AddCheck(
					FVector::Dist(TireTM.GetScale3D(), TireRest.GetScale3D()) <= RestScaleTolerance,
					RoleContext + TEXT("：轮胎目标尺度未保持 rest")
				);

				FVector SuspensionAxis = WheelInterp.SuspensionAxis.GetSafeNormal();
				if (SuspensionAxis.IsNearlyZero()) { SuspensionAxis = FVector::UpVector; }
				const FVector ExpectedTravelLocation =
					TireRest.GetLocation() + SuspensionAxis * (PresSample.TravelM * 100.0f);
				AddCheck(
					FVector::Dist(TireTM.GetLocation(), ExpectedTravelLocation)
						<= VisualTravelLocationToleranceCm,
					FString::Printf(
						TEXT("%s：轮胎位移与角色行程不一致（位置 %s，期望 %s）"),
						*RoleContext,
						*TireTM.GetLocation().ToString(),
						*ExpectedTravelLocation.ToString()
					)
				);

				const FQuat RestRot = TireRest.GetRotation();
				const FQuat SteerQuat(
					FVector(0.0f, 0.0f, 1.0f),
					FMath::DegreesToRadians(PresSample.SteerAngleDegrees)
				);
				const FVector SpinAxis(0.0f, 1.0f, 0.0f);
				const float SignedSpin = WheelInterp.bReverseDirection
					? -PresSample.SpinAngleRad
					: PresSample.SpinAngleRad;
				const FQuat SpinQuat(SpinAxis, SignedSpin);
				const FQuat ExpectedTireRotation = RestRot * SteerQuat * SpinQuat;
				AddCheck(
					QuatAngleDegrees(TireTM.GetRotation(), ExpectedTireRotation)
						<= VisualRotationToleranceDeg,
					FString::Printf(
						TEXT("%s：轮胎旋转与角色转向/自转不一致（偏差 %.6f deg）"),
						*RoleContext,
						QuatAngleDegrees(TireTM.GetRotation(), ExpectedTireRotation)
					)
				);
				AddCheck(
					FMath::Abs(PresSample.SpinAngleRad) > MinSpinRad,
					FString::Printf(
						TEXT("%s：车轮自转角 %.6f rad 过小"),
						*RoleContext,
						PresSample.SpinAngleRad
					)
				);

				const float TireLocationFromRest = static_cast<float>(FVector::Dist(
					TireTM.GetLocation(),
					TireRest.GetLocation()
				));
				const float TireRotationFromRest = QuatAngleDegrees(
					TireTM.GetRotation(),
					TireRest.GetRotation()
				);
				AddCheck(
					TireLocationFromRest > MinAnimatedLocationCm
						|| TireRotationFromRest > MinAnimatedRotationDeg,
					RoleContext + TEXT("：轮胎目标相对 rest 未产生明显变化")
				);

				if (!MetricPrefix.IsEmpty() && (RoleIndex == 0 || RoleIndex == 2))
				{
					const FString RoleMetric = MetricPrefix
						+ TEXT("_")
						+ RoleName.ToString();
					AddMetric(RoleMetric + TEXT("_tire_rotation_from_rest_deg"), TireRotationFromRest);
					AddMetric(RoleMetric + TEXT("_spin_rad"), PresSample.SpinAngleRad);
					AddMetric(RoleMetric + TEXT("_travel_m"), PresSample.TravelM);
				}

				if (bIncludeCaliper)
				{
					USceneComponent* CaliperTarget = Rig.Wheels[RoleIndex].Caliper;
					const FTransform CaliperRest = Rig.Wheels[RoleIndex].CaliperRest;
					AddCheck(
						CaliperTarget != nullptr && IsValid(CaliperTarget),
						RoleContext + TEXT("：制动钳目标无效")
					);
					if (CaliperTarget && IsValid(CaliperTarget))
					{
						const FTransform CaliperTM = CaliperTarget->GetRelativeTransform();
						FCirrovaPresentationSample CaliperSample;
						const bool bCaliperSampleOk = Comp->TryGetPresentationSample(
							CaliperIndex,
							CaliperSample
						);
						AddCheck(
							bCaliperSampleOk && CaliperSample.bValid,
							RoleContext + TEXT("：制动钳表现样本无效")
						);
						if (bCaliperSampleOk && CaliperSample.bValid)
						{
							AddCheck(
								CaliperSample.TargetKind
										== ECirrovaPresentationTargetKind::SceneComponentTransform
									&& CaliperSample.Source == ECirrovaPresentationSource::WheelTravel
									&& CaliperSample.RoleName == RoleName,
								RoleContext + TEXT("：制动钳表现样本元数据不匹配")
							);
							AddCheck(
								IsFiniteVector(CaliperSample.LocationValue)
									&& IsFiniteQuat(CaliperSample.RotationValue),
								RoleContext + TEXT("：制动钳表现样本位置/旋转非有限")
							);
							AddCheck(
								FVector::Dist(CaliperSample.LocationValue, CaliperTM.GetLocation())
										<= TransformLocationToleranceCm
									&& QuatAngleDegrees(
										CaliperSample.RotationValue,
										CaliperTM.GetRotation()
									) <= RotateSampleToleranceDeg,
								RoleContext + TEXT("：制动钳表现样本与目标变换不一致")
							);
							AddCheck(
								CaliperSample.bBoolValue == PresSample.bInContact,
								RoleContext + TEXT("：制动钳表现样本接地值与角色样本不一致")
							);
						}

						AddCheck(
							FVector::Dist(CaliperTM.GetScale3D(), CaliperRest.GetScale3D())
								<= RestScaleTolerance,
							RoleContext + TEXT("：制动钳目标尺度未保持 rest")
						);
						const FVector ExpectedCaliperLocation =
							CaliperRest.GetLocation()
							+ SuspensionAxis * (PresSample.TravelM * 100.0f);
						AddCheck(
							FVector::Dist(CaliperTM.GetLocation(), ExpectedCaliperLocation)
								<= VisualTravelLocationToleranceCm,
							RoleContext + TEXT("：制动钳位移与角色行程不一致")
						);
						const FQuat ExpectedCaliperRotation =
							CaliperRest.GetRotation() * SteerQuat;
						AddCheck(
							QuatAngleDegrees(CaliperTM.GetRotation(), ExpectedCaliperRotation)
								<= VisualRotationToleranceDeg,
							FString::Printf(
								TEXT("%s：制动钳旋转与角色转向不一致（偏差 %.6f deg）"),
								*RoleContext,
								QuatAngleDegrees(CaliperTM.GetRotation(), ExpectedCaliperRotation)
							)
						);
						const float CaliperRotationFromRest = QuatAngleDegrees(
							CaliperTM.GetRotation(),
							CaliperRest.GetRotation()
						);
						const float TireCaliperDivergence = QuatAngleDegrees(
							TireTM.GetRotation(),
							CaliperTM.GetRotation()
						);
						AddCheck(
							TireCaliperDivergence > MinTireCaliperDivergenceDeg,
							FString::Printf(
								TEXT("%s：轮胎相对制动钳自转差 %.6f deg 过小"),
								*RoleContext,
								TireCaliperDivergence
							)
						);

						if (!MetricPrefix.IsEmpty() && (RoleIndex == 0 || RoleIndex == 2))
						{
							const FString RoleMetric = MetricPrefix
								+ TEXT("_")
								+ RoleName.ToString();
							AddMetric(
								RoleMetric + TEXT("_caliper_rotation_from_rest_deg"),
								CaliperRotationFromRest
							);
							AddMetric(
								RoleMetric + TEXT("_tire_caliper_divergence_deg"),
								TireCaliperDivergence
							);
						}
					}
				}

				if (bIncludeContact)
				{
					USceneComponent* ContactTarget = Rig.Wheels[RoleIndex].Contact;
					AddCheck(
						ContactTarget != nullptr && IsValid(ContactTarget),
						RoleContext + TEXT("：接触特效目标无效")
					);
					if (ContactTarget && IsValid(ContactTarget))
					{
						FCirrovaPresentationSample ContactSample;
						const bool bContactSampleOk = Comp->TryGetPresentationSample(
							ContactIndex,
							ContactSample
						);
						AddCheck(
							bContactSampleOk && ContactSample.bValid,
							RoleContext + TEXT("：接触特效表现样本无效")
						);
						if (bContactSampleOk && ContactSample.bValid)
						{
							AddCheck(
								ContactSample.TargetKind
										== ECirrovaPresentationTargetKind::SceneComponentVisibility
									&& ContactSample.Source == ECirrovaPresentationSource::WheelInContact
									&& ContactSample.RoleName == RoleName,
								RoleContext + TEXT("：接触特效表现样本元数据不匹配")
							);
							AddCheck(
								ContactSample.bBoolValue == RawSample.bInContact,
								RoleContext + TEXT("：接触特效可见性与原始接地不一致")
							);
							AddCheck(
								FMath::IsNearlyEqual(
									ContactSample.Value,
									ContactSample.bBoolValue ? 1.0f : 0.0f,
									1e-4f
								),
								RoleContext + TEXT("：接触特效样本标量值与布尔不一致")
							);
							AddCheck(
								ContactTarget->IsVisible() == ContactSample.bBoolValue,
								RoleContext + TEXT("：接触特效目标可见性与样本不一致")
							);
						}
					}
				}
			}
		}

		void CheckGroundedDust(
			FCarRig& Rig,
			const FString& Context,
			const FString& MetricPrefix
		)
		{
			if (!Rig.Component) { return; }
			FCirrovaWheelRoleSample RawFL;
			FCirrovaWheelRoleSample RawRL;
			const ECirrovaRoleQueryResult ResFL = Rig.Component->ReadWheelRoleRaw(
				Rig.Handles[0],
				RawFL
			);
			const ECirrovaRoleQueryResult ResRL = Rig.Component->ReadWheelRoleRaw(
				Rig.Handles[2],
				RawRL
			);
			const bool bGrounded = Rig.Component->IsGrounded();
			AddCheck(bGrounded, Context + TEXT("：车辆未接地"));
			AddCheck(
				ResFL == ECirrovaRoleQueryResult::SampleValid
					&& ResRL == ECirrovaRoleQueryResult::SampleValid,
				Context + TEXT("：接地 Dust 检查无法读取前/后左角色样本")
			);
			const bool bFLVisible = Rig.Wheels[0].Contact
				? Rig.Wheels[0].Contact->IsVisible()
				: false;
			const bool bRLVisible = Rig.Wheels[2].Contact
				? Rig.Wheels[2].Contact->IsVisible()
				: false;
			if (ResFL == ECirrovaRoleQueryResult::SampleValid
				&& ResRL == ECirrovaRoleQueryResult::SampleValid)
			{
				AddCheck(
					bFLVisible == RawFL.bInContact && bRLVisible == RawRL.bInContact,
					Context + TEXT("：前/后左接触特效可见性与原始接地不一致")
				);
			}
			AddCheck(
				bFLVisible && bRLVisible,
				Context + TEXT("：前/后左接地 Dust 未可见")
			);
			AddMetric(MetricPrefix + TEXT("_frontleft_contact_visible"), bFLVisible ? 1.0 : 0.0);
			AddMetric(MetricPrefix + TEXT("_rearleft_contact_visible"), bRLVisible ? 1.0 : 0.0);
		}

		void EvaluateAudioAndCustom()
		{
			FCarRig& RA = Rigs[RigA];
			FCarRig& RB = Rigs[RigB];
			bool bAudioOk = true;
			bool bCustomOk = true;
			float AudioValueA = 0.0f;
			float AudioValueB = 0.0f;
			float CustomValueA = 0.0f;
			float CustomValueB = 0.0f;

			const auto VerifyRigEngineTarget = [&](
				FCarRig& Rig,
				const FString& Tag,
				const FString& Context,
				float& OutAudioValue,
				float& OutCustomValue
			)
			{
				AddCheck(
					Rig.bHasAudioCustom && Rig.Audio != nullptr && Rig.Custom != nullptr,
					Context + TEXT("：缺少音频/自定义目标")
				);
				if (!Rig.bHasAudioCustom || !Rig.Audio || !Rig.Custom) { return; }

				FCirrovaPresentationSample AudioSample;
				FCirrovaPresentationSample CustomRuntimeSample;
				FCirrovaPresentationSample CustomTargetSample;
				const bool bAudioSampleOk = Rig.Component->TryGetPresentationSample(
					Rig.AudioBindingIndex,
					AudioSample
				);
				const bool bCustomRuntimeOk = Rig.Component->TryGetPresentationSample(
					Rig.CustomBindingIndex,
					CustomRuntimeSample
				);
				const bool bCustomTargetOk = Rig.Custom->GetSample(
					Rig.CustomBindingName,
					CustomTargetSample
				);
				AddCheck(
					bAudioSampleOk && bCustomRuntimeOk && bCustomTargetOk,
					Context + TEXT("：音频或自定义目标样本缺失")
				);

				const float EngineRpm = Rig.Component->GetEngineRPM();
				if (bAudioSampleOk && AudioSample.bValid)
				{
					const bool bMatch =
						AudioSample.TargetKind == ECirrovaPresentationTargetKind::AudioParameter
						&& AudioSample.Source == ECirrovaPresentationSource::EngineRPM
						&& FMath::IsFinite(AudioSample.Value)
						&& FMath::Abs(AudioSample.Value - EngineRpm) <= EngineRpmSampleTolerance;
					if (!bMatch) { bAudioOk = false; }
					AddCheck(bMatch, FString::Printf(
						TEXT("%s：音频目标值 %.6f 与 GetEngineRPM %.6f 不一致"),
						*Context,
						AudioSample.Value,
						EngineRpm
					));
					OutAudioValue = AudioSample.Value;
				}
				else { bAudioOk = false; }

				if (bCustomRuntimeOk && CustomRuntimeSample.bValid)
				{
					const bool bMatch =
						CustomRuntimeSample.TargetKind == ECirrovaPresentationTargetKind::CustomTarget
						&& CustomRuntimeSample.Source == ECirrovaPresentationSource::EngineRPM
						&& FMath::IsFinite(CustomRuntimeSample.Value)
						&& FMath::Abs(CustomRuntimeSample.Value - EngineRpm)
							<= EngineRpmSampleTolerance;
					if (!bMatch) { bCustomOk = false; }
					AddCheck(bMatch, FString::Printf(
						TEXT("%s：自定义目标组件运行样本值 %.6f 与 GetEngineRPM %.6f 不一致"),
						*Context,
						CustomRuntimeSample.Value,
						EngineRpm
					));
				}
				else { bCustomOk = false; }

				if (bCustomTargetOk && CustomTargetSample.bValid)
				{
					const bool bMatch =
						CustomTargetSample.TargetKind == ECirrovaPresentationTargetKind::CustomTarget
						&& CustomTargetSample.Source == ECirrovaPresentationSource::EngineRPM
						&& FMath::IsFinite(CustomTargetSample.Value)
						&& FMath::Abs(CustomTargetSample.Value - EngineRpm)
							<= EngineRpmSampleTolerance;
					if (!bMatch) { bCustomOk = false; }
					AddCheck(bMatch, FString::Printf(
						TEXT("%s：自定义目标接收值 %.6f 与 GetEngineRPM %.6f 不一致"),
						*Context,
						CustomTargetSample.Value,
						EngineRpm
					));
					OutCustomValue = CustomTargetSample.Value;
				}
				else { bCustomOk = false; }

				AddCheck(
					Rig.Custom->GetSampleCount() > 0,
					Context + TEXT("：自定义目标未收到任何样本")
				);
				AddMetric(FString::Printf(TEXT("%s_engine_rpm"), *Tag), EngineRpm);
				AddMetric(FString::Printf(TEXT("%s_audio_value"), *Tag), OutAudioValue);
				AddMetric(FString::Printf(TEXT("%s_custom_value"), *Tag), OutCustomValue);
			};

			VerifyRigEngineTarget(RA, TEXT("t121_a"), TEXT("T121 A 驱动"), AudioValueA, CustomValueA);
			VerifyRigEngineTarget(RB, TEXT("t121_b"), TEXT("T121 B 驱动"), AudioValueB, CustomValueB);
			AddCheck(bAudioOk && bCustomOk, TEXT("T121 共享资产下音频/自定义目标独立更新检查失败"));

			const float RpmA = RA.Component->GetEngineRPM();
			const float RpmB = RB.Component->GetEngineRPM();
			const float RpmDiff = FMath::Abs(RpmA - RpmB);
			AddCheck(
				RpmDiff > MinEngineRpmDifference,
				FString::Printf(
					TEXT("T121 A/B 不同输入下 EngineRPM 差 %.6f 过小（%.3f / %.3f）"),
					RpmDiff,
					RpmA,
					RpmB
				)
			);
			AddMetric(TEXT("t121_ab_engine_rpm_diff"), RpmDiff);
			if (RpmDiff > MinEngineRpmDifference)
			{
				AddCheck(
					FMath::Abs(CustomValueA - CustomValueB) > MinEngineRpmDifference * 0.5f,
					FString::Printf(
						TEXT("T121 A/B 自定义目标值串写或未独立：A=%.6f B=%.6f"),
						CustomValueA,
						CustomValueB
					)
				);
				AddCheck(
					FMath::Abs(CustomValueA - RpmB) > MinEngineRpmDifference * 0.25f
						&& FMath::Abs(CustomValueB - RpmA) > MinEngineRpmDifference * 0.25f,
					FString::Printf(
						TEXT("T121 A/B 自定义目标值疑似交叉：A=%.6f B=%.6f RPM A=%.6f B=%.6f"),
						CustomValueA,
						CustomValueB,
						RpmA,
						RpmB
					)
				);
			}
		}

		void EvaluateDrivePhase()
		{
			FCarRig& RA = Rigs[RigA];
			FCarRig& RB = Rigs[RigB];

			CheckRigIdentityUnchanged(RA, TEXT("T121 A 驱动"));
			CheckRigIdentityUnchanged(RB, TEXT("T121 B 驱动"));
			AssertPresentationRoleNames(RA, TEXT("T121 A 驱动"), TEXT("t121_a_drive"));
			AssertPresentationRoleNames(RB, TEXT("T121 B 驱动"), TEXT("t121_b_drive"));
			AssertPresentationHealthy(RA, TEXT("T121 A 驱动"), TEXT("t121_a_drive"));
			AssertPresentationHealthy(RB, TEXT("T121 B 驱动"), TEXT("t121_b_drive"));

			FCirrovaWheelRoleSample ARawFL;
			FCirrovaWheelRoleSample APresFL;
			FCirrovaWheelRoleSample ARawRL;
			FCirrovaWheelRoleSample APresRL;
			FCirrovaWheelRoleSample BRawFL;
			FCirrovaWheelRoleSample BPresFL;
			FCirrovaWheelRoleSample BRawRL;
			FCirrovaWheelRoleSample BPresRL;
			const bool bARoleOk =
				ValidateRoleSampleMatchesTelemetry(
					RA.Component, RA.Handles[0], false, TEXT("T121 A 驱动 FrontLeft"), &ARawFL
				)
				&& ValidateRoleSampleMatchesTelemetry(
					RA.Component, RA.Handles[0], true, TEXT("T121 A 驱动 FrontLeft"), &APresFL
				)
				&& ValidateRoleSampleMatchesTelemetry(
					RA.Component, RA.Handles[2], false, TEXT("T121 A 驱动 RearLeft"), &ARawRL
				)
				&& ValidateRoleSampleMatchesTelemetry(
					RA.Component, RA.Handles[2], true, TEXT("T121 A 驱动 RearLeft"), &APresRL
				);
			const bool bBRoleOk =
				ValidateRoleSampleMatchesTelemetry(
					RB.Component, RB.Handles[0], false, TEXT("T121 B 驱动 FrontLeft"), &BRawFL
				)
				&& ValidateRoleSampleMatchesTelemetry(
					RB.Component, RB.Handles[0], true, TEXT("T121 B 驱动 FrontLeft"), &BPresFL
				)
				&& ValidateRoleSampleMatchesTelemetry(
					RB.Component, RB.Handles[2], false, TEXT("T121 B 驱动 RearLeft"), &BRawRL
				)
				&& ValidateRoleSampleMatchesTelemetry(
					RB.Component, RB.Handles[2], true, TEXT("T121 B 驱动 RearLeft"), &BPresRL
				);
			AddCheck(
				bARoleOk && bBRoleOk,
				TEXT("T121 驱动阶段 A/B 前左/后左角色样本与遥测不一致")
			);

			VerifyWheelPresentation(
				RA,
				true,
				true,
				false,
				RA.FullBindings,
				TEXT("T121 A 驱动"),
				TEXT("t121_a_drive")
			);
			VerifyWheelPresentation(
				RB,
				true,
				true,
				false,
				RB.FullBindings,
				TEXT("T121 B 驱动"),
				TEXT("t121_b_drive")
			);
			CheckGroundedDust(RA, TEXT("T121 A 驱动"), TEXT("t121_a_drive"));
			CheckGroundedDust(RB, TEXT("T121 B 驱动"), TEXT("t121_b_drive"));

			AddCheck(
				IsTelemetryFinite(RA.Component->GetVehicleTelemetry())
					&& IsTelemetryFinite(RB.Component->GetVehicleTelemetry()),
				TEXT("T121 A/B 驱动遥测无效或非有限")
			);
			AddCheck(
				AreWheelStatesFinite(RA.Component) && AreWheelStatesFinite(RB.Component),
				TEXT("T121 A/B 驱动车轮遥测非有限")
			);

			const float SteerDiff = FMath::Abs(
				ARawFL.SteerAngleDegrees - BRawFL.SteerAngleDegrees
			);
			AddCheck(
				SteerDiff > MinSteerDifferenceDeg,
				FString::Printf(TEXT("T121 A/B FrontLeft 转向角差 %.6f deg 过小"), SteerDiff)
			);

			const FVector LocationA = RA.Chassis->GetComponentLocation();
			const FVector LocationB = RB.Chassis->GetComponentLocation();
			AddCheck(
				IsFiniteVector(LocationA) && IsFiniteVector(LocationB),
				TEXT("T121 A/B 驱动后底盘位置非有限")
			);
			const FVector DisplacementA = LocationA - RA.StartLocation;
			const FVector DisplacementB = LocationB - RB.StartLocation;
			const float DistanceAM = static_cast<float>(DisplacementA.Size() / 100.0);
			const float DistanceBM = static_cast<float>(DisplacementB.Size() / 100.0);
			AddCheck(
				DistanceAM > MinDisplacementM,
				FString::Printf(TEXT("T121 A 驱动位移 %.6f m 过小"), DistanceAM)
			);
			AddCheck(
				DistanceBM > MinDisplacementM,
				FString::Printf(TEXT("T121 B 驱动位移 %.6f m 过小"), DistanceBM)
			);
			const float SpeedA = RA.Component->GetVehicleTelemetry().SpeedKmh;
			const float SpeedB = RB.Component->GetVehicleTelemetry().SpeedKmh;
			const float SpeedDiff = FMath::Abs(SpeedA - SpeedB);
			const float DisplacementDiffCm = static_cast<float>(FVector::Dist(
				DisplacementA,
				DisplacementB
			));
			AddCheck(
				SpeedDiff > MinSpeedDifferenceKmh
					|| DisplacementDiffCm > MinDisplacementDifferenceCm,
				FString::Printf(
					TEXT("T121 A/B 运动不可区分：速度差 %.6f km/h，位移差 %.6f cm"),
					SpeedDiff,
					DisplacementDiffCm
				)
			);

			if (RA.Wheels[0].Caliper && RB.Wheels[0].Caliper)
			{
				const float AYaw = RA.Wheels[0].Caliper->GetRelativeRotation().Yaw;
				const float BYaw = RB.Wheels[0].Caliper->GetRelativeRotation().Yaw;
				AddCheck(
					FMath::Abs(AYaw - ARawFL.SteerAngleDegrees) <= VisualRotationToleranceDeg
						&& FMath::Abs(BYaw - BRawFL.SteerAngleDegrees)
							<= VisualRotationToleranceDeg,
					FString::Printf(
						TEXT("T121 A/B 制动钳偏航与各自角色转向不一致（A %.6f/%.6f，B %.6f/%.6f）"),
						AYaw,
						ARawFL.SteerAngleDegrees,
						BYaw,
						BRawFL.SteerAngleDegrees
					)
				);
				AddCheck(
					FMath::Abs(AYaw - BYaw) > MinSteerDifferenceDeg,
					FString::Printf(
						TEXT("T121 A/B 制动钳偏航差 %.6f deg 过小，疑似串写"),
						FMath::Abs(AYaw - BYaw)
					)
				);
				AddMetric(TEXT("t121_a_caliper_fl_yaw_deg"), AYaw);
				AddMetric(TEXT("t121_b_caliper_fl_yaw_deg"), BYaw);
			}

			if (RA.Wheels[0].Tire && RB.Wheels[0].Tire)
			{
				AddCheck(
					RA.Wheels[0].Tire != RB.Wheels[0].Tire,
					TEXT("T121 A/B 前左轮胎表现目标为同一组件")
				);
			}
			AddMetric(TEXT("t121_a_drive_displacement_m"), DistanceAM);
			AddMetric(TEXT("t121_b_drive_displacement_m"), DistanceBM);
			AddMetric(TEXT("t121_a_drive_speed_kmh"), SpeedA);
			AddMetric(TEXT("t121_b_drive_speed_kmh"), SpeedB);
			AddMetric(TEXT("t121_ab_drive_steer_diff_deg"), SteerDiff);
			AddMetric(TEXT("t121_ab_drive_displacement_diff_cm"), DisplacementDiffCm);
			AddMetric(TEXT("t121_a_handle_generation"), RA.Handles[0].VehicleGeneration);
			AddMetric(TEXT("t121_b_handle_generation"), RB.Handles[0].VehicleGeneration);
			AddMetric(TEXT("t121_a_handle_layout_id"), static_cast<double>(RA.Handles[0].LayoutId));
			AddMetric(TEXT("t121_b_handle_layout_id"), static_cast<double>(RB.Handles[0].LayoutId));

			EvaluateAudioAndCustom();

			// 基线组在驱动阶段首次对比。
			EvaluateBaselinePhase(TEXT("t121_phase2_drive"), TEXT("驱动阶段"));

			AssertPresentationHealthy(Rigs[RigV1], TEXT("T121 V1 驱动"), TEXT("t121_v1_drive"));
			AssertPresentationHealthy(Rigs[RigV2], TEXT("T121 V2 驱动"), TEXT("t121_v2_drive"));
			VerifyWheelPresentation(
				Rigs[RigV1],
				true,
				true,
				false,
				Rigs[RigV1].FullBindings,
				TEXT("T121 V1 驱动"),
				TEXT("t121_v1_drive")
			);
			VerifyWheelPresentation(
				Rigs[RigV2],
				false,
				false,
				false,
				Rigs[RigV2].TireBindings,
				TEXT("T121 V2 驱动"),
				TEXT("t121_v2_drive")
			);
			AssertRigTargetsAtRest(
				Rigs[RigV2],
				false,
				false,
				true,
				true,
				false,
				TEXT("T121 V2 未绑定的制动钳/接触特效"),
				TEXT("t121_v2_drive_unbound")
			);

			AddCheck(
				Rigs[RigV0].Component && Rigs[RigV0].Component->GetPresentationBindingCount() == 0,
				TEXT("T121 V0 驱动阶段不应存在表现绑定")
			);
			FCirrovaPresentationSample DummySample;
			AddCheck(
				Rigs[RigV0].Component
					&& !Rigs[RigV0].Component->TryGetPresentationSample(0, DummySample),
				TEXT("T121 V0 驱动阶段不应可读取表现样本")
			);
			AssertPresentationHealthy(Rigs[RigV0], TEXT("T121 V0 驱动"), TEXT("t121_v0_drive"));
		}

		bool CapturePhysicsSnapshot(const FCarRig& Rig, FPhysicsSnapshot& Out) const
		{
			Out = FPhysicsSnapshot();
			if (!Rig.Component || !Rig.Chassis || !IsValid(Rig.Component) || !IsValid(Rig.Chassis))
			{
				return false;
			}
			Out.bValid = true;
			Out.StartLocation = Rig.StartLocation;
			Out.Location = Rig.Chassis->GetComponentLocation();
			Out.Velocity = Rig.Chassis->GetPhysicsLinearVelocity();
			Out.AngularVelocityDeg = Rig.Chassis->GetPhysicsAngularVelocityInDegrees();
			Out.EngineRPM = Rig.Component->GetEngineRPM();
			Out.Wheels = Rig.Component->GetWheelStates();
			const FCirrovaVehicleTelemetry Telemetry = Rig.Component->GetVehicleTelemetry();
			Out.bGrounded = Telemetry.bValid ? Telemetry.bGrounded : Rig.Component->IsGrounded();
			Out.Revision = Rig.Component->GetAppliedModuleRevision();
			Out.SettingsHash = Rig.Component->GetResolvedSettingsHash();
			Out.Topology = Rig.Component->GetRoleTopologySnapshot();
			Out.StableIds.Reserve(Out.Wheels.Num());
			for (int32 Index = 0; Index < Out.Wheels.Num(); ++Index)
			{
				Out.StableIds.Add(Rig.Component->GetWheelStableId(Index));
			}
			return true;
		}

		bool IsSnapshotFinite(const FPhysicsSnapshot& Snapshot) const
		{
			if (!Snapshot.bValid
				|| !IsFiniteVector(Snapshot.Location)
				|| !IsFiniteVector(Snapshot.StartLocation)
				|| !IsFiniteVector(Snapshot.Velocity)
				|| !IsFiniteVector(Snapshot.AngularVelocityDeg)
				|| !FMath::IsFinite(Snapshot.EngineRPM)
				|| Snapshot.Wheels.Num() != PresentationWheelCount)
			{
				return false;
			}
			for (const FCirrovaWheelState& Wheel : Snapshot.Wheels)
			{
				if (!IsWheelStateFinite(Wheel)) { return false; }
			}
			return true;
		}

		void ComparePhysicsPair(
			const FString& PairLabel,
			const FString& MetricPrefix,
			const FPhysicsSnapshot& Ref,
			const FPhysicsSnapshot& Other
		)
		{
			AddCheck(
				Ref.bValid && Other.bValid,
				FString::Printf(TEXT("T121 %s：物理快照无效"), *PairLabel)
			);
			if (!Ref.bValid || !Other.bValid) { return; }

			AddCheck(
				IsSnapshotFinite(Ref) && IsSnapshotFinite(Other),
				FString::Printf(TEXT("T121 %s：物理状态存在非有限值或轮数不为 4"), *PairLabel)
			);

			const FVector RefDisplacement = Ref.Location - Ref.StartLocation;
			const FVector OtherDisplacement = Other.Location - Other.StartLocation;
			const float PositionDiffM = static_cast<float>(
				(OtherDisplacement - RefDisplacement).Size() / 100.0
			);
			const float VelocityDiffMps = static_cast<float>(
				(Other.Velocity - Ref.Velocity).Size() / 100.0
			);
			const float AngularVelocityDiff = static_cast<float>(
				(Other.AngularVelocityDeg - Ref.AngularVelocityDeg).Size()
			);
			const float EngineRpmDiff = FMath::Abs(Other.EngineRPM - Ref.EngineRPM);

			AddCheck(
				Ref.bGrounded == Other.bGrounded,
				FString::Printf(
					TEXT("T121 %s：接地状态不一致（%d vs %d）"),
					*PairLabel,
					Ref.bGrounded ? 1 : 0,
					Other.bGrounded ? 1 : 0
				)
			);
			AddCheck(
				PositionDiffM <= PositionToleranceM,
				FString::Printf(
					TEXT("T121 %s：位移差 %.6f m 超过容差 %.6f m"),
					*PairLabel,
					PositionDiffM,
					PositionToleranceM
				)
			);
			AddCheck(
				VelocityDiffMps <= LinearVelocityToleranceMps,
				FString::Printf(
					TEXT("T121 %s：线速度差 %.6f m/s 超过容差 %.6f m/s"),
					*PairLabel,
					VelocityDiffMps,
					LinearVelocityToleranceMps
				)
			);
			AddCheck(
				AngularVelocityDiff <= AngularVelocityToleranceDegPerSec,
				FString::Printf(
					TEXT("T121 %s：角速度差 %.6f deg/s 超过容差 %.6f deg/s"),
					*PairLabel,
					AngularVelocityDiff,
					AngularVelocityToleranceDegPerSec
				)
			);
			AddCheck(
				EngineRpmDiff <= EngineRpmTolerance,
				FString::Printf(
					TEXT("T121 %s：EngineRPM 差 %.6f 超过容差 %.6f"),
					*PairLabel,
					EngineRpmDiff,
					EngineRpmTolerance
				)
			);
			AddCheck(
				Ref.Revision == Other.Revision,
				FString::Printf(
					TEXT("T121 %s：模块修订不一致（%lld vs %lld）"),
					*PairLabel,
					static_cast<long long>(Ref.Revision),
					static_cast<long long>(Other.Revision)
				)
			);
			AddCheck(
				TopologyEqual(Ref.Topology, Other.Topology),
				FString::Printf(
					TEXT("T121 %s：拓扑计数不一致（边 %d/%d，端口 %d/%d，旋转岛 %d/%d）"),
					*PairLabel,
					Ref.Topology.GraphEdgeCount,
					Other.Topology.GraphEdgeCount,
					Ref.Topology.GraphPortCount,
					Other.Topology.GraphPortCount,
					Ref.Topology.RotationalIslandCount,
					Other.Topology.RotationalIslandCount
				)
			);
			AddCheck(
				Ref.SettingsHash == Other.SettingsHash,
				FString::Printf(TEXT("T121 %s：解析设置哈希不一致"), *PairLabel)
			);

			AddMetric(MetricPrefix + TEXT("_position_diff_m"), PositionDiffM);
			AddMetric(MetricPrefix + TEXT("_velocity_diff_mps"), VelocityDiffMps);
			AddMetric(MetricPrefix + TEXT("_angular_velocity_diff_deg_s"), AngularVelocityDiff);
			AddMetric(MetricPrefix + TEXT("_rpm_diff"), EngineRpmDiff);

			const bool bWheelCountOk =
				Ref.Wheels.Num() == PresentationWheelCount
				&& Other.Wheels.Num() == PresentationWheelCount;
			AddCheck(
				bWheelCountOk,
				FString::Printf(
					TEXT("T121 %s：轮数不一致（%d vs %d）"),
					*PairLabel,
					Ref.Wheels.Num(),
					Other.Wheels.Num()
				)
			);
			if (!bWheelCountOk) { return; }

			for (int32 WheelIndex = 0; WheelIndex < PresentationWheelCount; ++WheelIndex)
			{
				const int32 RefStableId = Ref.StableIds.IsValidIndex(WheelIndex)
					? Ref.StableIds[WheelIndex]
					: INDEX_NONE;
				const int32 OtherStableId = Other.StableIds.IsValidIndex(WheelIndex)
					? Other.StableIds[WheelIndex]
					: INDEX_NONE;
				AddCheck(
					RefStableId == OtherStableId
						&& RefStableId == PresentationStableIds[WheelIndex],
					FString::Printf(
						TEXT("T121 %s：槽位 %d 稳定标识不一致（%d vs %d，期望 %d）"),
						*PairLabel,
						WheelIndex,
						RefStableId,
						OtherStableId,
						PresentationStableIds[WheelIndex]
					)
				);

				const FCirrovaWheelState& RefWheel = Ref.Wheels[WheelIndex];
				const FCirrovaWheelState& OtherWheel = Other.Wheels[WheelIndex];
				const float OmegaDiff = FMath::Abs(OtherWheel.Omega - RefWheel.Omega);
				const float SuspensionDiff = FMath::Abs(
					OtherWheel.SuspensionLength - RefWheel.SuspensionLength
				);
				const float SteeringDiff = FMath::Abs(
					OtherWheel.SteeringAngleDegrees - RefWheel.SteeringAngleDegrees
				);
				const float WheelAngleDiff = FMath::Abs(
					OtherWheel.WheelAngleRad - RefWheel.WheelAngleRad
				);

				AddCheck(
					OmegaDiff <= WheelOmegaToleranceRadPerSec,
					FString::Printf(
						TEXT("T121 %s：轮 %d Omega 差 %.6f rad/s 超过容差 %.6f"),
						*PairLabel,
						WheelIndex,
						OmegaDiff,
						WheelOmegaToleranceRadPerSec
					)
				);
				AddCheck(
					SuspensionDiff <= SuspensionToleranceM,
					FString::Printf(
						TEXT("T121 %s：轮 %d 悬挂长度差 %.6f m 超过容差 %.6f"),
						*PairLabel,
						WheelIndex,
						SuspensionDiff,
						SuspensionToleranceM
					)
				);
				AddCheck(
					SteeringDiff <= SteeringToleranceDeg,
					FString::Printf(
						TEXT("T121 %s：轮 %d 转向角差 %.6f deg 超过容差 %.6f"),
						*PairLabel,
						WheelIndex,
						SteeringDiff,
						SteeringToleranceDeg
					)
				);
				AddCheck(
					WheelAngleDiff <= WheelAngleToleranceRad,
					FString::Printf(
						TEXT("T121 %s：轮 %d 累积轮角差 %.6f rad 超过容差 %.6f"),
						*PairLabel,
						WheelIndex,
						WheelAngleDiff,
						WheelAngleToleranceRad
					)
				);
				AddCheck(
					RefWheel.bInContact == OtherWheel.bInContact,
					FString::Printf(
						TEXT("T121 %s：轮 %d 接地状态不同（%d vs %d）"),
						*PairLabel,
						WheelIndex,
						RefWheel.bInContact ? 1 : 0,
						OtherWheel.bInContact ? 1 : 0
					)
				);

				const FString WheelPrefix = FString::Printf(
					TEXT("%s_w%d"),
					*MetricPrefix,
					WheelIndex
				);
				AddMetric(WheelPrefix + TEXT("_omega_diff_rad_s"), OmegaDiff);
				AddMetric(WheelPrefix + TEXT("_suspension_diff_m"), SuspensionDiff);
				AddMetric(WheelPrefix + TEXT("_steering_diff_deg"), SteeringDiff);
				AddMetric(WheelPrefix + TEXT("_wheel_angle_diff_rad"), WheelAngleDiff);
			}
		}

		void EvaluateBaselinePhase(const FString& PhaseKey, const FString& ContextLabel)
		{
			FString RoleDetail;
			for (int32 Index = RigV0; Index <= RigV2; ++Index)
			{
				FCarRig& Rig = Rigs[Index];
				const FString Context = FString::Printf(
					TEXT("T121 %s %s"),
					RigDisplayNames[Index],
					*ContextLabel
				);
				CheckRigIdentityUnchanged(Rig, Context);
				AssertPresentationHealthy(
					Rig,
					Context,
					FString::Printf(TEXT("%s_%s"), *PhaseKey, RigMetricPrefixes[Index])
				);
				AddCheck(
					AllRigRoleSamplesValid(Rig, RoleDetail),
					FString::Printf(TEXT("%s：角色样本无效（%s）"), *Context, *RoleDetail)
				);
			}

			AssertPresentationRoleNames(
				Rigs[RigV0],
				FString::Printf(TEXT("T121 V0 %s"), *ContextLabel),
				FString()
			);
			AssertPresentationRoleNames(
				Rigs[RigV1],
				FString::Printf(TEXT("T121 V1 %s"), *ContextLabel),
				FString()
			);
			AssertPresentationRoleNames(
				Rigs[RigV2],
				FString::Printf(TEXT("T121 V2 %s"), *ContextLabel),
				FString()
			);
			if (Rigs[RigV0].Component && Rigs[RigV1].Component && Rigs[RigV2].Component)
			{
				const TArray<FName> NamesV0 = Rigs[RigV0].Component->GetPresentationRoleNames();
				const TArray<FName> NamesV1 = Rigs[RigV1].Component->GetPresentationRoleNames();
				const TArray<FName> NamesV2 = Rigs[RigV2].Component->GetPresentationRoleNames();
				AddCheck(
					NamesV0.Num() >= PresentationWheelCount
						&& NamesV0 == NamesV1
						&& NamesV0 == NamesV2,
					FString::Printf(
						TEXT("T121 %s 基线组表现角色列表不完全一致"),
						*ContextLabel
					)
				);
			}

			FPhysicsSnapshot Snapshots[3];
			for (int32 PairIndex = 0; PairIndex < 3; ++PairIndex)
			{
				const bool bCaptured = CapturePhysicsSnapshot(
					Rigs[RigV0 + PairIndex],
					Snapshots[PairIndex]
				);
				AddCheck(
					bCaptured,
					FString::Printf(
						TEXT("T121 %s V%d 物理快照捕获失败"),
						*ContextLabel,
						PairIndex
					)
				);
			}

			ComparePhysicsPair(
				TEXT("V1/V0"),
				PhaseKey + TEXT("_v1_v0"),
				Snapshots[1],
				Snapshots[0]
			);
			ComparePhysicsPair(
				TEXT("V2/V0"),
				PhaseKey + TEXT("_v2_v0"),
				Snapshots[2],
				Snapshots[0]
			);
			ComparePhysicsPair(
				TEXT("V2/V1"),
				PhaseKey + TEXT("_v2_v1"),
				Snapshots[2],
				Snapshots[1]
			);

			AddMetric(PhaseKey + TEXT("_v0_revision"), static_cast<double>(Snapshots[0].Revision));
			AddMetric(PhaseKey + TEXT("_v1_revision"), static_cast<double>(Snapshots[1].Revision));
			AddMetric(PhaseKey + TEXT("_v2_revision"), static_cast<double>(Snapshots[2].Revision));
			AddMetric(
				PhaseKey + TEXT("_v0_topology_edges"),
				Snapshots[0].Topology.GraphEdgeCount
			);
			AddMetric(
				PhaseKey + TEXT("_v0_topology_ports"),
				Snapshots[0].Topology.GraphPortCount
			);
			AddMetric(
				PhaseKey + TEXT("_v0_topology_islands"),
				Snapshots[0].Topology.RotationalIslandCount
			);
		}

		void ClearARigPresentation()
		{
			FCarRig& Rig = Rigs[RigA];
			if (!Rig.Component) { return; }
			ACustomSampleCountAtClear = Rig.Custom ? Rig.Custom->GetSampleCount() : 0;
			Rig.Component->ClearPresentationBindings();
			AddCheck(
				Rig.Component->GetPresentationBindingCount() == 0,
				TEXT("T121 A 清空表现后绑定数量不为 0")
			);
			AddCheck(
				Rig.Component->GetPresentationDiagnostics().IsEmpty(),
				TEXT("T121 A 清空表现后诊断未清空")
			);
			FCirrovaPresentationSample Dummy;
			AddCheck(
				!Rig.Component->TryGetPresentationSample(0, Dummy),
				TEXT("T121 A 清空表现后仍可读取表现样本")
			);
			AddCheck(
				Rig.Component->IsPresentationEnabled(),
				TEXT("T121 A 清空表现后表现开关状态被改变")
			);
			AssertRigTargetsAtRest(
				Rig,
				true,
				false,
				true,
				true,
				false,
				TEXT("T121 A 清空表现后"),
				TEXT("t121_a_clear")
			);
		}

		void BeginSwapAndDisable()
		{
			FCarRig& V2 = Rigs[RigV2];
			FCarRig& V1 = Rigs[RigV1];
			AddCheck(V2.Component != nullptr && V1.Component != nullptr, TEXT("T121 交换/禁用阶段组件为空"));
			if (!V2.Component || !V1.Component) { return; }

			V2.Component->SetPresentationBindings(V2.AltTireBindings);
			AddCheck(
				V2.Component->GetPresentationBindingCount() == V2.AltTireBindings.Num(),
				TEXT("T121 V2 交换外观后绑定数量异常")
			);
			AssertPresentationHealthy(
				V2,
				TEXT("T121 V2 交换外观后"),
				TEXT("t121_v2_swap")
			);
			AssertRigTargetsAtRest(
				V2,
				true,
				false,
				true,
				true,
				false,
				TEXT("T121 V2 交换外观后旧轮胎/未绑定部件"),
				TEXT("t121_v2_swap_old")
			);

			V1.Component->SetPresentationEnabled(false);
			AddCheck(
				!V1.Component->IsPresentationEnabled(),
				TEXT("T121 V1 关闭表现后 IsPresentationEnabled 仍为 true")
			);
			AddCheck(
				V1.Component->GetPresentationBindingCount() == V1.FullBindings.Num(),
				TEXT("T121 V1 关闭表现后绑定被意外清空")
			);
			AssertRigTargetsAtRest(
				V1,
				true,
				false,
				true,
				true,
				false,
				TEXT("T121 V1 关闭表现后"),
				TEXT("t121_v1_disable")
			);
			AssertPresentationHealthy(
				V1,
				TEXT("T121 V1 关闭表现后"),
				TEXT("t121_v1_disable")
			);
		}

		void TickSwapDisableWait(const float PhaseTime)
		{
			FString Detail;
			if (!AllPresentationSamplesValid(Rigs[RigV2], Rigs[RigV2].AltTireBindings, Detail))
			{
				if (PhaseTime > SampleWaitTimeoutSeconds)
				{
					AbortWithCheck(TEXT("T121 V2 交换外观后等待表现样本超时：") + Detail);
				}
				return;
			}
			if (PhaseTime < SwapWaitSeconds) { return; }

			// A 已清空：经过若干帧后仍保持 rest / 不可见、自定义目标停止接收。
			FCarRig& RA = Rigs[RigA];
			AssertRigTargetsAtRest(
				RA,
				true,
				false,
				true,
				true,
				false,
				TEXT("T121 A 清空等待后"),
				TEXT("t121_a_clear_wait")
			);
			AddCheck(
				RA.Component && RA.Component->GetPresentationBindingCount() == 0,
				TEXT("T121 A 清空等待后绑定数量不为 0")
			);
			AddCheck(
				RA.Custom == nullptr || RA.Custom->GetSampleCount() == ACustomSampleCountAtClear,
				TEXT("T121 A 清空后自定义目标仍收到表现样本")
			);

			FCarRig& V2 = Rigs[RigV2];
			AssertRigTargetsAtRest(
				V2,
				true,
				false,
				true,
				true,
				false,
				TEXT("T121 V2 交换等待后旧轮胎/未绑定部件"),
				TEXT("t121_v2_swap_old_wait")
			);
			VerifyWheelPresentation(
				V2,
				false,
				false,
				true,
				V2.AltTireBindings,
				TEXT("T121 V2 交换外观后"),
				TEXT("t121_v2_swap")
			);
			AssertPresentationHealthy(
				V2,
				TEXT("T121 V2 交换外观后"),
				TEXT("t121_v2_swap_wait")
			);

			FCarRig& V1 = Rigs[RigV1];
			AddCheck(
				!V1.Component->IsPresentationEnabled(),
				TEXT("T121 V1 禁用期间表现开关被恢复")
			);
			AssertRigTargetsAtRest(
				V1,
				true,
				false,
				true,
				true,
				false,
				TEXT("T121 V1 禁用等待后"),
				TEXT("t121_v1_disable_wait")
			);

			EvaluateBaselinePhase(TEXT("t121_phase2_swap_disable"), TEXT("交换+禁用阶段"));

			V1.Component->SetPresentationEnabled(true);
			AddCheck(
				V1.Component->IsPresentationEnabled(),
				TEXT("T121 V1 重新启用失败")
			);
			AddCheck(
				V1.Component->GetPresentationBindingCount() == V1.FullBindings.Num(),
				TEXT("T121 V1 重新启用后绑定数量异常")
			);

			Phase = EPhase::ReEnableWait;
			PhaseStartElapsed = Elapsed;
		}

		void TickReEnableWait(const float PhaseTime)
		{
			FString Detail;
			if (!AllPresentationSamplesValid(Rigs[RigV1], Rigs[RigV1].FullBindings, Detail))
			{
				if (PhaseTime > SampleWaitTimeoutSeconds)
				{
					AbortWithCheck(TEXT("T121 V1 重新启用后等待表现样本超时：") + Detail);
				}
				return;
			}
			if (PhaseTime < ReEnableWaitSeconds) { return; }

			FCarRig& V1 = Rigs[RigV1];
			AddCheck(V1.Component->IsPresentationEnabled(), TEXT("T121 V1 重新启用后表现开关未启用"));
			AddCheck(
				V1.Component->GetPresentationBindingCount() == V1.FullBindings.Num(),
				TEXT("T121 V1 重新启用后绑定数量异常")
			);
			AssertPresentationHealthy(
				V1,
				TEXT("T121 V1 重新启用后"),
				TEXT("t121_v1_reenable")
			);
			VerifyWheelPresentation(
				V1,
				true,
				true,
				false,
				V1.FullBindings,
				TEXT("T121 V1 重新启用后"),
				TEXT("t121_v1_reenable")
			);
			CheckGroundedDust(V1, TEXT("T121 V1 重新启用后"), TEXT("t121_v1_reenable"));

			FCarRig& V2 = Rigs[RigV2];
			AssertRigTargetsAtRest(
				V2,
				true,
				false,
				true,
				true,
				false,
				TEXT("T121 V2 重新启用阶段旧部件"),
				TEXT("t121_v2_reenable_old")
			);
			VerifyWheelPresentation(
				V2,
				false,
				false,
				true,
				V2.AltTireBindings,
				TEXT("T121 V2 重新启用阶段"),
				FString()
			);

			EvaluateBaselinePhase(TEXT("t121_phase2_reenable"), TEXT("重新启用阶段"));

			BeginLegacySuppressionOnB();
			Phase = EPhase::LegacyDisabledWait;
			PhaseStartElapsed = Elapsed;
		}

		void AssertLegacyBoxSuppressed(const FString& Context)
		{
			AddCheck(
				LegacyBox != nullptr && IsValid(LegacyBox),
				Context + TEXT("：旧视觉碰撞盒缺失")
			);
			if (!LegacyBox || !IsValid(LegacyBox)) { return; }
			AddCheck(
				!LegacyBox->IsSimulatingPhysics(),
				Context + TEXT("：旧视觉碰撞盒不应模拟物理")
			);
			AddCheck(
				LegacyBox->GetCollisionEnabled() == ECollisionEnabled::QueryOnly,
				FString::Printf(
					TEXT("%s：旧视觉碰撞启用的模式为 %d，期望 QueryOnly=%d"),
					*Context,
					static_cast<int32>(LegacyBox->GetCollisionEnabled()),
					static_cast<int32>(ECollisionEnabled::QueryOnly)
				)
			);
			AddCheck(
				LegacyBox->GetCollisionResponseToChannel(ECC_Visibility) == ECR_Ignore,
				Context + TEXT("：旧视觉碰撞未忽略 Visibility")
			);
			AddCheck(
				LegacyBox->GetCollisionResponseToChannel(ECC_PhysicsBody) == ECR_Ignore,
				Context + TEXT("：旧视觉碰撞未忽略 PhysicsBody")
			);
		}

		void BeginLegacySuppressionOnB()
		{
			FCarRig& Rig = Rigs[RigB];
			ACirrovaTestDefinitionActorB* Actor = Rig.AsB;
			AddCheck(
				Actor != nullptr && Rig.Component != nullptr && Rig.Chassis != nullptr,
				TEXT("T121 B 旧视觉抑制阶段缺少 Actor/组件")
			);
			if (!Actor || !Rig.Component || !Rig.Chassis) { return; }

			LegacyBox = NewObject<UBoxComponent>(Actor, TEXT("T121_LegacySuppressionBox"));
			AddCheck(LegacyBox != nullptr, TEXT("T121 B 旧视觉碰撞盒创建失败"));
			if (!LegacyBox) { return; }

			LegacyBox->SetMobility(EComponentMobility::Movable);
			LegacyBox->SetupAttachment(Rig.Root);
			LegacyBox->SetBoxExtent(FVector(10.0f, 10.0f, 10.0f));
			LegacyBox->SetRelativeLocation(FVector(165.0f, -80.0f, -35.0f));
			LegacyBox->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
			LegacyBox->SetCollisionResponseToAllChannels(ECR_Block);
			LegacyBox->SetGenerateOverlapEvents(false);
			LegacyBox->SetCanEverAffectNavigation(false);
			Actor->AddInstanceComponent(LegacyBox);
			LegacyBox->RegisterComponent();
			AddCheck(IsValid(LegacyBox), TEXT("T121 B 旧视觉碰撞盒注册失败"));
			if (!IsValid(LegacyBox)) { return; }

			LegacyOriginalCollisionEnabled = LegacyBox->GetCollisionEnabled();
			LegacyOriginalVisibilityResponse = LegacyBox->GetCollisionResponseToChannel(ECC_Visibility);
			LegacyOriginalPhysicsResponse = LegacyBox->GetCollisionResponseToChannel(ECC_PhysicsBody);

			FCirrovaCollisionBinding Binding;
			Binding.SceneTarget = LegacyBox;
			Rig.Component->SetCollisionBindings({ Binding });

			AddCheck(
				Rig.Component->GetCollisionBindings().Num() == 1,
				TEXT("T121 B 碰撞抑制绑定设置失败")
			);
			AssertLegacyBoxSuppressed(TEXT("T121 B 旧视觉绑定后"));
			AddMetric(
				TEXT("t121_legacy_suppressed_collision_mode"),
				static_cast<double>(static_cast<int32>(LegacyBox->GetCollisionEnabled()))
			);
			AddMetric(
				TEXT("t121_legacy_suppressed_visibility_response"),
				static_cast<double>(static_cast<int32>(
					LegacyBox->GetCollisionResponseToChannel(ECC_Visibility)
				))
			);
			AddMetric(
				TEXT("t121_legacy_suppressed_physics_response"),
				static_cast<double>(static_cast<int32>(
					LegacyBox->GetCollisionResponseToChannel(ECC_PhysicsBody)
				))
			);

			// 同时用同一共享资产下的完整表现绑定重新装配 B，新旧系统共存。
			Rig.Component->SetPresentationBindings(Rig.FullBindings);
			AddCheck(
				Rig.Component->GetPresentationBindingCount() == Rig.FullBindings.Num(),
				TEXT("T121 B 旧抑制共存时新表现绑定数量异常")
			);
			AssertPresentationHealthy(
				Rig,
				TEXT("T121 B 旧抑制与新表现共存"),
				TEXT("t121_b_legacy_coexist")
			);
			AssertLegacyBoxSuppressed(TEXT("T121 B 新表现绑定后旧抑制"));

			Rig.Component->SetPresentationEnabled(false);
			AddCheck(
				!Rig.Component->IsPresentationEnabled(),
				TEXT("T121 B 关闭新表现失败")
			);
			AssertRigTargetsAtRest(
				Rig,
				true,
				false,
				true,
				true,
				false,
				TEXT("T121 B 关闭新表现后目标"),
				TEXT("t121_b_legacy_disable")
			);
			AssertLegacyBoxSuppressed(TEXT("T121 B 关闭新表现后旧抑制"));
			AddCheck(
				Rig.Chassis->IsSimulatingPhysics(),
				TEXT("T121 B 关闭新表现后底盘未模拟物理")
			);
			CheckRigIdentityUnchanged(Rig, TEXT("T121 B 关闭新表现后"));
			LegacyMotionStartLocation = Rig.Chassis->GetComponentLocation();
			AddMetric(
				TEXT("t121_legacy_original_collision_mode"),
				static_cast<double>(static_cast<int32>(LegacyOriginalCollisionEnabled))
			);
			AddMetric(
				TEXT("t121_legacy_original_visibility_response"),
				static_cast<double>(static_cast<int32>(LegacyOriginalVisibilityResponse))
			);
		}

		void CheckRigStillMoving(
			const FCarRig& Rig,
			const FVector& StartLocation,
			const FString& Context,
			const FString& MetricPrefix
		)
		{
			AddCheck(Rig.Chassis != nullptr, Context + TEXT("：底盘为空"));
			if (!Rig.Chassis) { return; }
			const FVector Location = Rig.Chassis->GetComponentLocation();
			const FVector Velocity = Rig.Chassis->GetPhysicsLinearVelocity();
			const float DisplacementM = static_cast<float>(FVector::Dist(Location, StartLocation) / 100.0);
			const float SpeedMps = static_cast<float>(Velocity.Size() / 100.0);
			AddCheck(
				IsFiniteVector(Location) && IsFiniteVector(Velocity),
				Context + TEXT("：位置或速度非有限")
			);
			AddCheck(
				DisplacementM > MinShortMotionM,
				FString::Printf(
					TEXT("%s：位移 %.6f m 过小，车辆未继续运动"),
					*Context,
					DisplacementM
				)
			);
			AddCheck(
				SpeedMps > MinMotionSpeedMps,
				FString::Printf(
					TEXT("%s：速度 %.6f m/s 过小，车辆未继续运动"),
					*Context,
					SpeedMps
				)
			);
			AddMetric(MetricPrefix + TEXT("_displacement_m"), DisplacementM);
			AddMetric(MetricPrefix + TEXT("_speed_mps"), SpeedMps);
		}

		void TickLegacyDisabledWait(const float PhaseTime)
		{
			if (PhaseTime < LegacyWaitSeconds) { return; }

			FCarRig& Rig = Rigs[RigB];
			AddCheck(
				Rig.Component && !Rig.Component->IsPresentationEnabled(),
				TEXT("T121 B 禁用等待期间表现开关被恢复")
			);
			AssertRigTargetsAtRest(
				Rig,
				true,
				false,
				true,
				true,
				false,
				TEXT("T121 B 禁用等待后目标"),
				TEXT("t121_b_legacy_disabled_wait")
			);
			AssertLegacyBoxSuppressed(TEXT("T121 B 禁用等待后旧抑制"));
			AddCheck(
				Rig.Chassis->IsSimulatingPhysics(),
				TEXT("T121 B 禁用等待后底盘未模拟物理")
			);
			CheckRigStillMoving(
				Rig,
				LegacyMotionStartLocation,
				TEXT("T121 B 禁用等待期间"),
				TEXT("t121_legacy_disabled")
			);
			CheckRigIdentityUnchanged(Rig, TEXT("T121 B 禁用等待后"));

			Rig.Component->SetPresentationEnabled(true);
			AddCheck(
				Rig.Component->IsPresentationEnabled(),
				TEXT("T121 B 重新启用新表现失败")
			);
			AddCheck(
				Rig.Component->GetPresentationBindingCount() == Rig.FullBindings.Num(),
				TEXT("T121 B 重新启用后绑定数量异常")
			);
			AssertLegacyBoxSuppressed(TEXT("T121 B 重新启用新表现后旧抑制"));
			LegacyReEnableStartLocation = Rig.Chassis->GetComponentLocation();

			Phase = EPhase::LegacyReEnableWait;
			PhaseStartElapsed = Elapsed;
		}

		void TickLegacyReEnableWait(const float PhaseTime)
		{
			FString Detail;
			if (!AllPresentationSamplesValid(Rigs[RigB], Rigs[RigB].FullBindings, Detail))
			{
				if (PhaseTime > SampleWaitTimeoutSeconds)
				{
					AbortWithCheck(TEXT("T121 B 重新启用后等待表现样本超时：") + Detail);
				}
				return;
			}
			if (PhaseTime < LegacyWaitSeconds) { return; }

			FCarRig& Rig = Rigs[RigB];
			AddCheck(
				Rig.Component->IsPresentationEnabled(),
				TEXT("T121 B 重新启用等待期间表现开关被关闭")
			);
			AssertPresentationHealthy(
				Rig,
				TEXT("T121 B 重新启用后"),
				TEXT("t121_b_legacy_reenable")
			);
			VerifyWheelPresentation(
				Rig,
				true,
				true,
				false,
				Rig.FullBindings,
				TEXT("T121 B 重新启用后"),
				TEXT("t121_b_legacy_reenable")
			);
			CheckGroundedDust(Rig, TEXT("T121 B 重新启用后"), TEXT("t121_b_legacy_reenable"));
			AssertLegacyBoxSuppressed(TEXT("T121 B 重新启用等待后旧抑制"));
			AddCheck(
				Rig.Chassis->IsSimulatingPhysics(),
				TEXT("T121 B 重新启用等待后底盘未模拟物理")
			);
			CheckRigStillMoving(
				Rig,
				LegacyReEnableStartLocation,
				TEXT("T121 B 重新启用期间"),
				TEXT("t121_legacy_reenable")
			);
			CheckRigIdentityUnchanged(Rig, TEXT("T121 B 重新启用等待后"));

			Rig.Component->ClearPresentationBindings();
			AddCheck(
				Rig.Component->GetPresentationBindingCount() == 0,
				TEXT("T121 B 清空表现后绑定数量不为 0")
			);
			AddCheck(
				CountPresentationErrors(Rig.Component->GetPresentationDiagnostics()) == 0,
				TEXT("T121 B 清空表现后运行期诊断含 Error")
			);
			AssertRigTargetsAtRest(
				Rig,
				true,
				false,
				true,
				true,
				false,
				TEXT("T121 B 清空表现后目标"),
				TEXT("t121_b_legacy_clear")
			);
			AssertLegacyBoxSuppressed(TEXT("T121 B 清空表现后旧抑制"));
			AddCheck(
				Rig.Chassis->IsSimulatingPhysics(),
				TEXT("T121 B 清空表现后底盘未模拟物理")
			);
			CheckRigIdentityUnchanged(Rig, TEXT("T121 B 清空表现后"));
			AddCheck(
				Rig.Component->IsPresentationEnabled(),
				TEXT("T121 B 清空表现后表现开关状态被改变")
			);
			FCirrovaPresentationSample Dummy;
			AddCheck(
				!Rig.Component->TryGetPresentationSample(0, Dummy),
				TEXT("T121 B 清空表现后仍可读取表现样本")
			);
			LegacyClearStartLocation = Rig.Chassis->GetComponentLocation();

			Phase = EPhase::LegacyClearWait;
			PhaseStartElapsed = Elapsed;
		}

		void TickLegacyClearWait(const float PhaseTime)
		{
			if (PhaseTime < LegacyWaitSeconds) { return; }

			FCarRig& Rig = Rigs[RigB];
			AddCheck(
				Rig.Component && Rig.Component->GetPresentationBindingCount() == 0,
				TEXT("T121 B 清空等待后绑定数量不为 0")
			);
			AssertRigTargetsAtRest(
				Rig,
				true,
				false,
				true,
				true,
				false,
				TEXT("T121 B 清空等待后目标"),
				TEXT("t121_b_legacy_clear_wait")
			);
			FCirrovaPresentationSample Dummy;
			AddCheck(
				!Rig.Component->TryGetPresentationSample(0, Dummy),
				TEXT("T121 B 清空等待后仍可读取表现样本")
			);
			AssertLegacyBoxSuppressed(TEXT("T121 B 清空等待后旧抑制"));
			AddCheck(
				Rig.Chassis->IsSimulatingPhysics(),
				TEXT("T121 B 清空等待后底盘未模拟物理")
			);
			CheckRigStillMoving(
				Rig,
				LegacyClearStartLocation,
				TEXT("T121 B 清空表现期间"),
				TEXT("t121_legacy_clear")
			);
			CheckRigIdentityUnchanged(Rig, TEXT("T121 B 清空等待后"));

			AddMetric(
				TEXT("t121_legacy_revision"),
				static_cast<double>(Rig.Component->GetAppliedModuleRevision())
			);
			const FCirrovaRoleTopologySnapshot Topology =
				Rig.Component->GetRoleTopologySnapshot();
			AddMetric(TEXT("t121_legacy_topology_edges"), Topology.GraphEdgeCount);
			AddMetric(TEXT("t121_legacy_topology_ports"), Topology.GraphPortCount);
			AddMetric(TEXT("t121_legacy_topology_islands"), Topology.RotationalIslandCount);

			// 清理旧视觉绑定，恢复旧碰撞盒原始碰撞状态，便于析构。
			Rig.Component->ClearCollisionBindings();
			AddCheck(
				Rig.Component->GetCollisionBindings().IsEmpty(),
				TEXT("T121 B 清理碰撞抑制绑定后列表不为空")
			);
			AddCheck(
				LegacyBox != nullptr && IsValid(LegacyBox),
				TEXT("T121 B 清理旧视觉绑定后碰撞盒丢失")
			);
			if (LegacyBox && IsValid(LegacyBox))
			{
				AddCheck(
					LegacyBox->GetCollisionEnabled() == LegacyOriginalCollisionEnabled,
					FString::Printf(
						TEXT("T121 B 清理旧视觉绑定后碰撞启用模式 %d != 原始 %d"),
						static_cast<int32>(LegacyBox->GetCollisionEnabled()),
						static_cast<int32>(LegacyOriginalCollisionEnabled)
					)
				);
				AddCheck(
					LegacyBox->GetCollisionResponseToChannel(ECC_Visibility)
						== LegacyOriginalVisibilityResponse,
					TEXT("T121 B 清理旧视觉绑定后 Visibility 响应未恢复")
				);
				AddCheck(
					LegacyBox->GetCollisionResponseToChannel(ECC_PhysicsBody)
						== LegacyOriginalPhysicsResponse,
					TEXT("T121 B 清理旧视觉绑定后 PhysicsBody 响应未恢复")
				);
				AddMetric(
					TEXT("t121_legacy_restored_collision_mode"),
					static_cast<double>(static_cast<int32>(LegacyBox->GetCollisionEnabled()))
				);
			}

			Phase = EPhase::Finished;
			CompleteWithCleanup(TEXT("T121 共享资产双车表现绑定、物理基线与旧视觉抑制共存通过"));
		}

	public:
		TStrongObjectPtr<UCirrovaVehicleDefinition> DefinitionAsset;
		FCarRig Rigs[RigCount];

		EPhase Phase = EPhase::Initializing;
		float PhaseStartElapsed = 0.0f;
		bool bFallbackChecked = false;
		bool bInitialRolesReady = false;
		bool bInitialChecksDone = false;
		bool bInitialBindingsApplied = false;
		bool bInputsApplied = false;

		int32 ACustomSampleCountAtClear = 0;
		UBoxComponent* LegacyBox = nullptr;
		ECollisionEnabled::Type LegacyOriginalCollisionEnabled = ECollisionEnabled::NoCollision;
		ECollisionResponse LegacyOriginalVisibilityResponse = ECR_Block;
		ECollisionResponse LegacyOriginalPhysicsResponse = ECR_Block;
		FVector LegacyMotionStartLocation = FVector::ZeroVector;
		FVector LegacyReEnableStartLocation = FVector::ZeroVector;
		FVector LegacyClearStartLocation = FVector::ZeroVector;
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreatePresentationSharingScenario(
	const FString& Name
)
{
	if (Name == TEXT("T121")) { return MakeUnique<FT121PresentationSharingScenario>(); }
	return nullptr;
}
