#include "CirrovaTestScenarios.h"

#include "CirrovaObservation.h"
#include "CirrovaPresentationBinding.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaTestPresentationTargets.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleConfig.h"
#include "CirrovaVehicleDefinition.h"
#include "Components/AudioComponent.h"
#include "Components/BoxComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SceneComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

#include <limits>

namespace
{
#pragma region 常量与通用辅助

	constexpr float T120TimeoutSeconds = 30.0f;
	constexpr float T120InitialTimeoutSeconds = 8.0f;
	constexpr float T120ContactTimeoutSeconds = 6.0f;
	constexpr float T120DuplicateObserveSeconds = 0.15f;
	constexpr float T120StraightDriveSeconds = 1.2f;
	constexpr float T120SteerDriveSeconds = 0.65f;
	constexpr float T120DisabledWaitSeconds = 0.25f;
	constexpr float T120ReEnableWaitSeconds = 0.2f;
	constexpr float T120ClearObserveSeconds = 0.1f;
	constexpr float T120TempPrimeSeconds = 0.1f;
	constexpr float T120TempObserveSeconds = 0.2f;
	constexpr float T120ReplacePrimeSeconds = 0.15f;
	constexpr float T120ReplaceObserveSeconds = 0.1f;

	constexpr float T120StraightThrottle = 0.6f;
	constexpr float T120SteerThrottle = 0.35f;
	constexpr float T120SteerInput = 0.5f;
	constexpr float T120DisabledThrottle = 0.35f;
	constexpr float T120TempThrottle = 0.3f;
	constexpr float T120TempSteer = 0.35f;
	constexpr float T120ReplaceThrottle = 0.35f;
	constexpr int32 T120DriveGear = 1;

	constexpr float T120RestLocationToleranceCm = 0.01f;
	constexpr float T120RestRotationToleranceDeg = 0.05f;
	constexpr float T120TransformLocationToleranceCm = 0.05f;
	constexpr float T120TransformRotationToleranceDeg = 0.1f;
	constexpr float T120PositionMatchToleranceCm = 0.05f;
	constexpr float T120MinTravelDeltaCm = 0.2f;
	constexpr float T120MinTravelM = 0.002f;
	constexpr float T120MaxCaliperStillSpinDeg = 0.5f;
	constexpr float T120MinTireSpinRad = 0.06f;
	constexpr float T120MinTireRestRotationDiffDeg = 2.0f;
	constexpr float T120MinCaliperSteerRotationDeg = 3.0f;
	constexpr float T120MinSteerAngleDeg = 2.0f;
	constexpr float T120MinSpinAdvanceRad = 0.06f;
	constexpr float T120MinTireSteerAxisDiffDeg = 1.0f;
	constexpr float T120MinCaliperSteerAxisDiffDeg = 1.0f;
	constexpr float T120ReverseMinDeltaSpinRad = 0.04f;
	constexpr float T120ReverseMaxDeltaSpinRad = 1.2f;
	constexpr float T120ReverseSignMismatchDeg = 2.0f;
	constexpr float T120ReverseAxisMismatchDeg = 2.0f;
	constexpr float T120OffsetRotationMismatchDeg = 5.0f;
	constexpr float T120OffsetLocationMismatchCm = 0.5f;
	constexpr float T120MinDisabledDisplacementM = 0.01f;
	constexpr float T120MinDisabledSpeedMps = 0.02f;
	constexpr float T120MinCaliperDestroyDeltaDeg = 0.2f;
	constexpr float T120RpmMapScale = 0.001f;
	constexpr float T120RpmMappedTolerance = 0.005f;
	constexpr float T120MinRpmMappedChange = 0.005f;
	constexpr float T120SpeedValueToleranceKmh = 0.5f;
	constexpr float T120MinSpeedKmh = 0.05f;
	constexpr float T120MinStraightDisplacementM = 0.01f;
	constexpr int32 T120ReverseSnapshotLimit = 120;

	constexpr int32 T120IndexTire = 0;
	constexpr int32 T120IndexCaliper = 1;
	constexpr int32 T120IndexDust = 2;
	constexpr int32 T120IndexDustInverted = 3;
	constexpr int32 T120IndexTireReverse = 4;
	constexpr int32 T120IndexAudioRpm = 5;
	constexpr int32 T120IndexGaugeRpm = 6;
	constexpr int32 T120IndexGaugeSpeed = 7;
	constexpr int32 T120MainBindingCount = 8;
	constexpr int32 T120TempBindingCount = 2;
	constexpr int32 T120TempIndexTarget = 0;
	constexpr int32 T120TempIndexCaliper = 1;

	const FName T120RoleFrontLeft(TEXT("FrontLeft"));
	const FName T120RoleFrontRight(TEXT("FrontRight"));
	const FName T120RoleRearLeft(TEXT("RearLeft"));
	const FName T120RoleRearRight(TEXT("RearRight"));

	const FName T120BindingTire(TEXT("FrontLeft.Tire"));
	const FName T120BindingCaliper(TEXT("FrontLeft.Caliper"));
	const FName T120BindingContact(TEXT("FrontLeft.ContactEffect"));
	const FName T120BindingContactInverted(TEXT("FrontLeft.ContactEffectInverted"));
	const FName T120BindingTireReverse(TEXT("FrontLeft.TireReverse"));
	const FName T120BindingAudioRpm(TEXT("EngineAudioRPM"));
	const FName T120BindingGaugeRpm(TEXT("GaugeRPM"));
	const FName T120BindingGaugeSpeed(TEXT("GaugeSpeed"));
	const FName T120BindingTempDestroy(TEXT("FrontLeft.TempDestroy"));
	const FName T120BindingAirContact(TEXT("FrontLeft.AirContactEffect"));
	const FName T120ParameterRpm(TEXT("RPM"));
	const FName T120ChannelGaugeRpm(TEXT("GaugeRPM"));
	const FName T120ChannelGaugeSpeed(TEXT("GaugeSpeed"));
	const FName T120LegacyWheelTargetKey(TEXT("Wheel.17"));
	const FName T120CodeDuplicateWriter(TEXT("Presentation.DuplicateWriter"));
	const FName T120CodeTargetDestroyed(TEXT("Presentation.TargetDestroyed"));

	FString RoleResultText(const ECirrovaRoleQueryResult Result)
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

	bool HasPresentationDiagnostic(
		const TArray<FCirrovaPresentationDiagnostic>& Diagnostics,
		const FName Code,
		const ECirrovaPresentationDiagnosticSeverity Severity,
		const int32 BindingIndex = INDEX_NONE
	)
	{
		for (const FCirrovaPresentationDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Severity != Severity || Diagnostic.Code != Code) { continue; }
			if (BindingIndex != INDEX_NONE && Diagnostic.BindingIndex != BindingIndex) { continue; }
			return true;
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

	bool IsFiniteVector(const FVector& Value)
	{
		return FMath::IsFinite(Value.X) && FMath::IsFinite(Value.Y) && FMath::IsFinite(Value.Z);
	}

	bool IsFiniteQuat(const FQuat& Value)
	{
		return FMath::IsFinite(Value.X) && FMath::IsFinite(Value.Y)
			&& FMath::IsFinite(Value.Z) && FMath::IsFinite(Value.W);
	}

	float QuatAngleDegrees(const FQuat& Left, const FQuat& Right)
	{
		const FQuat NormalizedLeft = Left.GetNormalized();
		const FQuat NormalizedRight = Right.GetNormalized();
		const double Dot = static_cast<double>(NormalizedLeft.X) * static_cast<double>(NormalizedRight.X)
			+ static_cast<double>(NormalizedLeft.Y) * static_cast<double>(NormalizedRight.Y)
			+ static_cast<double>(NormalizedLeft.Z) * static_cast<double>(NormalizedRight.Z)
			+ static_cast<double>(NormalizedLeft.W) * static_cast<double>(NormalizedRight.W);
		const float ClampedDot = FMath::Clamp(FMath::Abs(static_cast<float>(Dot)), 0.0f, 1.0f);
		return FMath::RadiansToDegrees(2.0f * FMath::Acos(ClampedDot));
	}

	bool CompareTransform(
		const FTransform& Actual,
		const FTransform& Expected,
		const float LocationToleranceCm,
		const float RotationToleranceDeg,
		FString& OutReason
	)
	{
		const double LocationDiff = FVector::Dist(Actual.GetLocation(), Expected.GetLocation());
		const float RotationDiff = QuatAngleDegrees(Actual.GetRotation(), Expected.GetRotation());
		if (LocationDiff > LocationToleranceCm || RotationDiff > RotationToleranceDeg)
		{
			OutReason = FString::Printf(
				TEXT("位置差 %.6f cm（容差 %.4f）旋转差 %.6f deg（容差 %.4f），实际 %s 期望 %s"),
				LocationDiff,
				LocationToleranceCm,
				RotationDiff,
				RotationToleranceDeg,
				*Actual.GetLocation().ToString(),
				*Expected.GetLocation().ToString()
			);
			return false;
		}
		return true;
	}

	bool AreAllCollisionResponses(const UBoxComponent* Box, const ECollisionResponse Response)
	{
		if (!IsValid(Box)) { return false; }
		for (int32 Channel = 0; Channel < static_cast<int32>(ECC_MAX) - 1; ++Channel)
		{
			if (Box->GetCollisionResponseToChannel(static_cast<ECollisionChannel>(Channel)) != Response)
			{
				return false;
			}
		}
		return true;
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

	bool ComputeExpectedWheelTransform(
		UCirrovaVehicleComponent* Component,
		USceneComponent* ChassisRoot,
		const FCirrovaRoleHandle& Handle,
		const FCirrovaPresentationBinding& Binding,
		const FTransform& RestRelative,
		FTransform& OutExpected
	)
	{
		if (!IsValid(Component) || !IsValid(ChassisRoot) || !Handle.IsSet()) { return false; }
		FCirrovaWheelRoleSample RoleSample;
		const ECirrovaRoleQueryResult ReadResult = Binding.bUseRawSample
			? Component->ReadWheelRoleRaw(Handle, RoleSample)
			: Component->ReadWheelRolePresentation(Handle, RoleSample);
		if (ReadResult != ECirrovaRoleQueryResult::SampleValid) { return false; }

		const int32 Slot = Component->FindWheelIndexByStableId(Handle.ProviderStableId);
		const TArray<FCirrovaWheelState>& RawStates = Component->GetWheelStates();
		const TArray<FCirrovaInterpolatedWheelState>& InterpolatedStates =
			Component->GetInterpolatedWheelStates();
		if (!RawStates.IsValidIndex(Slot) || !InterpolatedStates.IsValidIndex(Slot)) { return false; }
		const FCirrovaWheelState& Raw = RawStates[Slot];
		const FCirrovaInterpolatedWheelState& Interpolated = InterpolatedStates[Slot];

		FVector AxisChassis = (Binding.bUseRawSample
			? Raw.SuspensionAxis
			: Interpolated.SuspensionAxis).GetSafeNormal();
		if (AxisChassis.IsNearlyZero()) { AxisChassis = FVector::UpVector; }
		const FTransform ChassisWorld = ChassisRoot->GetComponentTransform();
		const FVector AxisWorld = ChassisWorld.GetRotation().RotateVector(AxisChassis);
		FQuat ParentRotation = FQuat::Identity;
		if (const USceneComponent* Target = Binding.SceneTarget.Get())
		{
			if (const USceneComponent* Parent = Target->GetAttachParent())
			{
				ParentRotation = Parent->GetComponentTransform().GetRotation();
			}
		}

		FCirrovaPresentationWheelPoseInputs Inputs;
		Inputs.TravelM = RoleSample.TravelM;
		Inputs.SteerAngleDegrees = RoleSample.SteerAngleDegrees;
		Inputs.SpinAngleRad = RoleSample.SpinAngleRad;
		Inputs.SuspensionAxisLocal = ParentRotation.UnrotateVector(AxisWorld).GetSafeNormal();
		if (Inputs.SuspensionAxisLocal.IsNearlyZero()) { Inputs.SuspensionAxisLocal = FVector::UpVector; }
		Inputs.DefaultSpinAxisLocal = Interpolated.AxisType == ECirrovaWheelAxisType::Y
			? FVector(1.0f, 0.0f, 0.0f)
			: FVector(0.0f, 1.0f, 0.0f);
		Inputs.bDefaultReverseSpin = Interpolated.bReverseDirection;

		OutExpected = FTransform::Identity;
		return CirrovaPresentation::ComputeWheelPresentationTransform(
			Binding,
			RestRelative,
			Inputs,
			OutExpected
		);
	}

#pragma endregion

#pragma region T120 表现绑定自动化测试

	class FT120PresentationScenario final : public FCirrovaTestScenario
	{
	public:
		FT120PresentationScenario()
			: FCirrovaTestScenario(TEXT("T120"), T120TimeoutSeconds)
		{
		}

		~FT120PresentationScenario() override
		{
			DestroyOwnedActors();
		}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				FailAndCleanup(TEXT("T120 缺少测试世界"));
				return;
			}

			Definition = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage())
			);
			if (!Definition.IsValid())
			{
				FailAndCleanup(TEXT("T120 默认定义资产创建失败"));
				return;
			}

			const FTransform GroundTransform = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			if (!Harness.SpawnGround(GroundTransform))
			{
				FailAndCleanup(TEXT("T120 地面创建失败"));
				return;
			}

			UCirrovaVehicleDefinition* DefinitionRaw = Definition.Get();
			const auto MakeSetup = [DefinitionRaw]()
			{
				FCirrovaTestDefinitionActorSetup Setup;
				Setup.CustomizeComponent = [DefinitionRaw](UCirrovaVehicleComponent& Vehicle)
				{
					Vehicle.VehicleDefinition = DefinitionRaw;
					CirrovaTestDefinition::SetDefaultMountBindings(Vehicle);
					Vehicle.bLogTelemetryPeriodically = false;
					Vehicle.bDrawDebug = false;
					Vehicle.bEnableAerodynamics = false;
					Vehicle.bKeepVehicleAwake = true;
					Vehicle.bNeverSleep = true;
					Vehicle.SteeringRiseRateDegPerSec = 360.0f;
					Vehicle.SteeringFallRateDegPerSec = 360.0f;
				};
				return Setup;
			};

			const auto SpawnActor = [World, &MakeSetup](
				const FTransform& Transform
			) -> ACirrovaTestDefinitionActorA*
			{
				ACirrovaTestDefinitionActorA* Actor =
					World->SpawnActorDeferred<ACirrovaTestDefinitionActorA>(
						ACirrovaTestDefinitionActorA::StaticClass(),
						Transform,
						nullptr,
						nullptr,
						ESpawnActorCollisionHandlingMethod::AlwaysSpawn
					);
				if (!Actor) { return nullptr; }
				Actor->Configure(MakeSetup());
				Actor->FinishSpawning(Transform);
				return Actor;
			};

			ACirrovaTestDefinitionActorA* GroundActor =
				SpawnActor(Harness.MakeVehicleOnGround(GroundTransform, 0.02f));
			GroundActorRef = GroundActor;
			ACirrovaTestDefinitionActorA* AirActor =
				SpawnActor(Harness.MakeVehicleOnGround(GroundTransform, 12.0f, 0.0f, 30.0f));
			AirActorRef = AirActor;
			if (!GroundActor || !AirActor)
			{
				FailAndCleanup(TEXT("T120 定义夹具 Actor 创建失败"));
				return;
			}

			GroundComponent = GroundActor->GetVehicleComponent();
			AirComponent = AirActor->GetVehicleComponent();
			GroundChassis = GroundActor->GetChassis();
			AirChassis = AirActor->GetChassis();
			USceneComponent* GroundRoot = GroundActor->GetRootComponent();
			USceneComponent* AirRoot = AirActor->GetRootComponent();
			if (!IsValid(GroundComponent) || !IsValid(AirComponent)
				|| !IsValid(GroundChassis) || !IsValid(AirChassis)
				|| !IsValid(GroundRoot) || !IsValid(AirRoot))
			{
				FailAndCleanup(TEXT("T120 夹具组件或底盘缺失"));
				return;
			}

			GroundActor->SetInputs(0.0f, 0.0f, 0.0f, 0);
			AirActor->SetInputs(0.0f, 0.0f, 0.0f, 0);
			AirChassis->SetEnableGravity(false);
			AirChassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
			AirChassis->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);

			TireRest = FTransform(FRotator(0.0f, 12.0f, 0.0f), FVector(140.0f, -80.0f, 0.0f));
			CaliperRest = TireRest;
			DustRest = FTransform(FRotator::ZeroRotator, FVector(140.0f, -80.0f, -35.0f));
			DustInvertedRest = FTransform(FRotator::ZeroRotator, FVector(140.0f, -80.0f, -30.0f));
			TireReverseRest = FTransform(FRotator(8.0f, -18.0f, 4.0f), FVector(120.0f, -60.0f, 6.0f));
			TempDestroyRest = FTransform(FRotator(0.0f, 7.0f, 0.0f), FVector(60.0f, 60.0f, 60.0f));
			DiagSceneARest = FTransform(FRotator(0.0f, 5.0f, 0.0f), FVector(10.0f, 10.0f, 10.0f));
			DiagSceneBRest = FTransform(FRotator(0.0f, 6.0f, 0.0f), FVector(20.0f, 20.0f, 20.0f));
			DiagDupRest = FTransform(FRotator(0.0f, 30.0f, 0.0f), FVector(30.0f, 30.0f, 30.0f));
			DiagDustRest = FTransform(FRotator::ZeroRotator, FVector(40.0f, 40.0f, 40.0f));
			AirDustRest = FTransform(FRotator::ZeroRotator, FVector(140.0f, -80.0f, -35.0f));
			TireReverseComponentOffset =
				FTransform(FRotator(5.0f, 25.0f, 10.0f), FVector(4.0f, -3.0f, 2.0f));
			TireReverseAnimationOffset = FVector(2.5f, 1.5f, -1.0f);

			TireFL = CirrovaTestPresentation::AddVisualTarget(
				GroundActor, GroundRoot, FName(TEXT("TireFL")), TireRest);
			CaliperFL = CirrovaTestPresentation::AddVisualTarget(
				GroundActor, GroundRoot, FName(TEXT("CaliperFL")), CaliperRest);
			DustFL = CirrovaTestPresentation::AddVisualTarget(
				GroundActor, GroundRoot, FName(TEXT("DustFL")), DustRest);
			DustInvertedFL = CirrovaTestPresentation::AddVisualTarget(
				GroundActor, GroundRoot, FName(TEXT("DustInvertedFL")), DustInvertedRest);
			TireReverseFL = CirrovaTestPresentation::AddVisualTarget(
				GroundActor, GroundRoot, FName(TEXT("TireReverseFL")), TireReverseRest);
			TempDestroyTarget = CirrovaTestPresentation::AddVisualTarget(
				GroundActor, GroundRoot, FName(TEXT("TempDestroyTarget")), TempDestroyRest);
			DiagSceneA = CirrovaTestPresentation::AddVisualTarget(
				GroundActor, GroundRoot, FName(TEXT("DiagSceneA")), DiagSceneARest);
			DiagSceneB = CirrovaTestPresentation::AddVisualTarget(
				GroundActor, GroundRoot, FName(TEXT("DiagSceneB")), DiagSceneBRest);
			DiagDupTarget = CirrovaTestPresentation::AddVisualTarget(
				GroundActor, GroundRoot, FName(TEXT("DiagDupTarget")), DiagDupRest);
			DiagDust = CirrovaTestPresentation::AddVisualTarget(
				GroundActor, GroundRoot, FName(TEXT("DiagDust")), DiagDustRest);

			VisualBox = NewObject<UBoxComponent>(GroundActor, FName(TEXT("VisualBoxLegacy")));
			if (IsValid(VisualBox))
			{
				VisualBox->SetupAttachment(GroundRoot);
				VisualBox->SetMobility(EComponentMobility::Movable);
				VisualBox->SetBoxExtent(FVector(10.0f, 10.0f, 10.0f));
				VisualBox->SetRelativeLocation(FVector(140.0f, -80.0f, -35.0f));
				VisualBox->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
				VisualBox->SetCollisionResponseToAllChannels(ECR_Block);
				VisualBox->SetGenerateOverlapEvents(false);
				VisualBox->SetCanEverAffectNavigation(false);
				GroundActor->AddInstanceComponent(VisualBox);
				VisualBox->RegisterComponent();
				VisualBoxOriginalResponses = VisualBox->GetCollisionResponseToChannels();
			}

			AudioTarget = CirrovaTestPresentation::AddAudioTarget(
				GroundActor, GroundRoot, FName(TEXT("T120AudioTarget")));
			DiagAudioTarget = CirrovaTestPresentation::AddAudioTarget(
				GroundActor, GroundRoot, FName(TEXT("T120DiagAudioTarget")));
			GaugeTarget = CirrovaTestPresentation::AddCustomTarget(
				GroundActor, FName(TEXT("T120GaugeTarget")));
			if (IsValid(GaugeTarget))
			{
				GaugeTargetHolder = TStrongObjectPtr<UCirrovaTestPresentationTarget>(GaugeTarget);
			}
			AirDust = CirrovaTestPresentation::AddVisualTarget(
				AirActor, AirRoot, FName(TEXT("AirDustFL")), AirDustRest);

			if (IsValid(TireFL)) { GroundActor->AddInstanceComponent(TireFL); }
			if (IsValid(CaliperFL)) { GroundActor->AddInstanceComponent(CaliperFL); }
			if (IsValid(DustFL)) { GroundActor->AddInstanceComponent(DustFL); }
			if (IsValid(DustInvertedFL)) { GroundActor->AddInstanceComponent(DustInvertedFL); }
			if (IsValid(TireReverseFL)) { GroundActor->AddInstanceComponent(TireReverseFL); }
			if (IsValid(TempDestroyTarget)) { GroundActor->AddInstanceComponent(TempDestroyTarget); }
			if (IsValid(DiagSceneA)) { GroundActor->AddInstanceComponent(DiagSceneA); }
			if (IsValid(DiagSceneB)) { GroundActor->AddInstanceComponent(DiagSceneB); }
			if (IsValid(DiagDupTarget)) { GroundActor->AddInstanceComponent(DiagDupTarget); }
			if (IsValid(DiagDust)) { GroundActor->AddInstanceComponent(DiagDust); }
			if (IsValid(AudioTarget)) { GroundActor->AddInstanceComponent(AudioTarget); }
			if (IsValid(DiagAudioTarget)) { GroundActor->AddInstanceComponent(DiagAudioTarget); }
			if (IsValid(AirDust)) { AirActor->AddInstanceComponent(AirDust); }

			const bool bTargetsReady = IsValid(TireFL) && IsValid(CaliperFL) && IsValid(DustFL)
				&& IsValid(DustInvertedFL) && IsValid(TireReverseFL) && IsValid(TempDestroyTarget)
				&& IsValid(DiagSceneA) && IsValid(DiagSceneB) && IsValid(DiagDupTarget)
				&& IsValid(DiagDust) && IsValid(VisualBox) && IsValid(AudioTarget)
				&& IsValid(DiagAudioTarget) && IsValid(GaugeTarget) && IsValid(AirDust);
			if (!bTargetsReady)
			{
				FailAndCleanup(TEXT("T120 表现目标组件创建失败"));
				return;
			}

			MainBindings.Reset();
			MainBindings.Reserve(T120MainBindingCount);
			MainBindings.Add(CirrovaPresentation::MakeWheelTireBinding(
				T120RoleFrontLeft, TireFL, T120BindingTire));
			MainBindings.Add(CirrovaPresentation::MakeWheelCaliperBinding(
				T120RoleFrontLeft, CaliperFL, T120BindingCaliper));
			MainBindings.Add(CirrovaPresentation::MakeWheelContactEffectBinding(
				T120RoleFrontLeft, DustFL, T120BindingContact));
			FCirrovaPresentationBinding InvertedBinding =
				CirrovaPresentation::MakeWheelContactEffectBinding(
					T120RoleFrontLeft, DustInvertedFL, T120BindingContactInverted);
			InvertedBinding.bInvertVisibilitySource = true;
			MainBindings.Add(InvertedBinding);
			FCirrovaPresentationBinding ReverseBinding =
				CirrovaPresentation::MakeWheelTireBinding(
					T120RoleFrontLeft, TireReverseFL, T120BindingTireReverse);
			ReverseBinding.bReverseSpin = true;
			ReverseBinding.bUseCustomSpinAxis = true;
			ReverseBinding.SpinAxisLocal = FVector(1.0f, 0.0f, 0.0f);
			ReverseBinding.bUseRawSample = true;
			ReverseBinding.ComponentOffset = TireReverseComponentOffset;
			ReverseBinding.AnimationOffset = TireReverseAnimationOffset;
			MainBindings.Add(ReverseBinding);
			MainBindings.Add(CirrovaPresentation::MakeAudioParameterBinding(
				T120BindingAudioRpm,
				ECirrovaPresentationSource::EngineRPM,
				NAME_None,
				AudioTarget,
				T120ParameterRpm,
				T120RpmMapScale,
				0.0f
			));
			MainBindings.Add(CirrovaPresentation::MakeCustomBinding(
				T120BindingGaugeRpm,
				ECirrovaPresentationSource::EngineRPM,
				NAME_None,
				GaugeTarget,
				T120ChannelGaugeRpm,
				T120RpmMapScale,
				0.0f
			));
			MainBindings.Add(CirrovaPresentation::MakeCustomBinding(
				T120BindingGaugeSpeed,
				ECirrovaPresentationSource::VehicleSpeedKmh,
				NAME_None,
				GaugeTarget,
				T120ChannelGaugeSpeed,
				1.0f,
				0.0f
			));

			Phase = EPhase::WaitLayout;
			PhaseStartElapsed = Elapsed;
		}

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (Phase == EPhase::Finished) { return; }

			ACirrovaTestDefinitionActorA* Ground = GetGroundActor();
			ACirrovaTestDefinitionActorA* Air = GetAirActor();
			if (!IsValid(Ground) || !IsValid(Air))
			{
				FailAndCleanup(TEXT("T120 测试夹具 Actor 丢失"));
				return;
			}
			UCirrovaVehicleComponent* GroundC = Ground->GetVehicleComponent();
			UCirrovaVehicleComponent* AirC = Air->GetVehicleComponent();
			UPrimitiveComponent* GroundBox = Ground->GetChassis();
			UPrimitiveComponent* AirBox = Air->GetChassis();
			if (!IsValid(GroundC) || !IsValid(AirC) || !IsValid(GroundBox) || !IsValid(AirBox))
			{
				FailAndCleanup(TEXT("T120 测试夹具组件或底盘丢失"));
				return;
			}
			GroundComponent = GroundC;
			AirComponent = AirC;
			GroundChassis = GroundBox;
			AirChassis = AirBox;

			const float PhaseTime = Elapsed - PhaseStartElapsed;
			switch (Phase)
			{
			case EPhase::WaitLayout:
			{
				ApplyDefinitionFallbackIfNeeded();
				if (IsFinished()) { return; }
				if (GroundComponent->GetWheelStableId(0) == -1
					|| AirComponent->GetWheelStableId(0) == -1)
				{
					if (PhaseTime > T120InitialTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T120 初始物理布局未就绪"));
					}
					return;
				}
				if (!bHandlesResolved)
				{
					FCirrovaRoleHandle ResolvedGround;
					const ECirrovaRoleQueryResult GroundResult =
						GroundComponent->ResolveWheelRole(T120RoleFrontLeft, ResolvedGround);
					AddCheck(
						GroundResult == ECirrovaRoleQueryResult::HandleResolved,
						FString::Printf(
							TEXT("T120 地面 FrontLeft 解析失败：%s"),
							*RoleResultText(GroundResult)
						)
					);
					AddCheck(
						ResolvedGround.ProviderStableId == 17,
						FString::Printf(
							TEXT("T120 地面 FrontLeft 稳定标识 %lld != 17"),
							static_cast<long long>(ResolvedGround.ProviderStableId)
						)
					);
					FCirrovaRoleHandle ResolvedAir;
					const ECirrovaRoleQueryResult AirResult =
						AirComponent->ResolveWheelRole(T120RoleFrontLeft, ResolvedAir);
					AddCheck(
						AirResult == ECirrovaRoleQueryResult::HandleResolved,
						FString::Printf(
							TEXT("T120 高空 FrontLeft 解析失败：%s"),
							*RoleResultText(AirResult)
						)
					);
					AddCheck(
						ResolvedAir.ProviderStableId == 17,
						FString::Printf(
							TEXT("T120 高空 FrontLeft 稳定标识 %lld != 17"),
							static_cast<long long>(ResolvedAir.ProviderStableId)
						)
					);
					if (GroundResult != ECirrovaRoleQueryResult::HandleResolved
						|| AirResult != ECirrovaRoleQueryResult::HandleResolved)
					{
						FailAndCleanup(TEXT("T120 无法解析 FrontLeft 角色"));
						return;
					}
					GroundHandle = ResolvedGround;
					AirHandle = ResolvedAir;
					bHandlesResolved = true;
					AddMetric(TEXT("t120_frontleft_stable_id"), static_cast<double>(GroundHandle.ProviderStableId));
					AddMetric(TEXT("t120_frontleft_slot"), GroundHandle.WheelSlot);
				}

				FString SampleFatal;
				const bool bGroundReady = PollRoleSamples(GroundComponent, GroundHandle, SampleFatal);
				const bool bAirReady = bGroundReady
					&& PollRoleSamples(AirComponent, AirHandle, SampleFatal);
				if (!bGroundReady || !bAirReady)
				{
					if (!SampleFatal.IsEmpty())
					{
						FailAndCleanup(SampleFatal);
						return;
					}
					if (PhaseTime > T120InitialTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T120 等待初始角色样本超时"));
					}
					return;
				}

				CheckDefinitionAndRoleNames();
				RunDiagnostics();
				if (IsFinished()) { return; }

				DiagDupRest = DiagDupTarget->GetRelativeTransform();
				FCirrovaPresentationBinding DupA = CirrovaPresentation::MakeWheelTireBinding(
					T120RoleFrontLeft, DiagDupTarget, FName(TEXT("Diag.DupA")));
				FCirrovaPresentationBinding DupB = CirrovaPresentation::MakeWheelTireBinding(
					T120RoleFrontLeft, DiagDupTarget, FName(TEXT("Diag.DupB")));
				GroundComponent->SetPresentationBindings({ DupA, DupB });
				BeginPhase(EPhase::DuplicateObserve);
				return;
			}

			case EPhase::DuplicateObserve:
			{
				if (PhaseTime < T120DuplicateObserveSeconds) { return; }
				const TArray<FCirrovaPresentationDiagnostic> Validated =
					GroundComponent->ValidatePresentationBindings();
				const TArray<FCirrovaPresentationDiagnostic> Stored =
					GroundComponent->GetPresentationDiagnostics();
				const bool bValidatedA = HasPresentationDiagnostic(
					Validated,
					T120CodeDuplicateWriter,
					ECirrovaPresentationDiagnosticSeverity::Error,
					0
				);
				const bool bValidatedB = HasPresentationDiagnostic(
					Validated,
					T120CodeDuplicateWriter,
					ECirrovaPresentationDiagnosticSeverity::Error,
					1
				);
				const bool bStoredA = HasPresentationDiagnostic(
					Stored,
					T120CodeDuplicateWriter,
					ECirrovaPresentationDiagnosticSeverity::Error,
					0
				);
				const bool bStoredB = HasPresentationDiagnostic(
					Stored,
					T120CodeDuplicateWriter,
					ECirrovaPresentationDiagnosticSeverity::Error,
					1
				);
				AddCheck(
					bValidatedA && bValidatedB,
					TEXT("T120 重复写入场景 ValidatePresentationBindings 缺少两条 DuplicateWriter")
				);
				AddCheck(
					bStoredA && bStoredB,
					TEXT("T120 重复写入场景 GetPresentationDiagnostics 缺少两条 DuplicateWriter")
				);
				FCirrovaPresentationSample TempSample;
				AddCheck(
					!GroundComponent->TryGetPresentationSample(0, TempSample)
						&& !GroundComponent->TryGetPresentationSample(1, TempSample),
					TEXT("T120 重复写入绑定产生了有效表现样本")
				);
				const FTransform Actual = DiagDupTarget->GetRelativeTransform();
				FString CompareReason;
				const bool bUnchanged = CompareTransform(
					Actual,
					DiagDupRest,
					T120RestLocationToleranceCm,
					T120RestRotationToleranceDeg,
					CompareReason
				);
				AddCheck(
					bUnchanged,
					FString::Printf(TEXT("T120 重复写入场景目标未被冻结：%s"), *CompareReason)
				);
				AddMetric(
					TEXT("t120_duplicate_writer_ok"),
					(bValidatedA && bValidatedB && bStoredA && bStoredB) ? 1.0 : 0.0
				);
				AddMetric(
					TEXT("t120_duplicate_target_drift_cm"),
					FVector::Dist(Actual.GetLocation(), DiagDupRest.GetLocation())
				);
				GroundComponent->ClearPresentationBindings();
				AddCheck(
					GroundComponent->GetPresentationBindingCount() == 0,
					TEXT("T120 重复写入清理后绑定数量非零")
				);
				RunSetupMain();
				if (IsFinished()) { return; }
				BeginPhase(EPhase::WaitContact);
				return;
			}

			case EPhase::WaitContact:
			{
				FCirrovaWheelRoleSample GroundRaw;
				FCirrovaWheelRoleSample AirRaw;
				const ECirrovaRoleQueryResult GroundRawResult =
					GroundComponent->ReadWheelRoleRaw(GroundHandle, GroundRaw);
				const ECirrovaRoleQueryResult AirRawResult =
					AirComponent->ReadWheelRoleRaw(AirHandle, AirRaw);
				if (IsFatalRoleResult(GroundRawResult) || IsFatalRoleResult(AirRawResult))
				{
					FailAndCleanup(TEXT("T120 等待接地时角色样本出现不可恢复状态"));
					return;
				}
				if (GroundRawResult == ECirrovaRoleQueryResult::SampleValid
					&& AirRawResult == ECirrovaRoleQueryResult::SampleValid
					&& GroundRaw.bInContact
					&& !AirRaw.bInContact)
				{
					++ContactReadyFrames;
				}
				else
				{
					ContactReadyFrames = 0;
				}
				if (ContactReadyFrames < 2)
				{
					if (PhaseTime > T120ContactTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T120 等待地面接地/高空离地超时"));
					}
					return;
				}

				EvaluateContactAndVisibility();
				if (IsFinished()) { return; }
				Ground->SetInputs(T120StraightThrottle, 0.0f, 0.0f, T120DriveGear);
				Ground->KeepAwake();
				ReverseSnapshots.Reset();
				StraightStartLocation = GroundChassis->GetComponentLocation();
				BeginPhase(EPhase::StraightDrive);
				return;
			}

			case EPhase::StraightDrive:
			{
				RecordReverseSnapshot();
				if (PhaseTime < T120StraightDriveSeconds) { return; }
				EvaluateStraightDrive(Ground, GroundComponent, GroundChassis);
				if (IsFinished()) { return; }
				Ground->SetInputs(T120SteerThrottle, T120SteerInput, 0.0f, T120DriveGear);
				Ground->KeepAwake();
				BeginPhase(EPhase::SteerDrive);
				return;
			}

			case EPhase::SteerDrive:
			{
				if (PhaseTime < T120SteerDriveSeconds) { return; }
				EvaluateSteerDrive(GroundComponent, GroundChassis);
				if (IsFinished()) { return; }
				Ground->SetInputs(T120DisabledThrottle, 0.0f, 0.0f, T120DriveGear);
				Ground->KeepAwake();
				BeginPhase(EPhase::DisableStart);
				return;
			}

			case EPhase::DisableStart:
			{
				RunDisableStart();
				if (IsFinished()) { return; }
				BeginPhase(EPhase::DisabledWait);
				return;
			}

			case EPhase::DisabledWait:
			{
				if (PhaseTime < T120DisabledWaitSeconds) { return; }
				EvaluateDisabledWait();
				if (IsFinished()) { return; }
				GroundComponent->SetPresentationEnabled(true);
				AddCheck(
					GroundComponent->IsPresentationEnabled(),
					TEXT("T120 SetPresentationEnabled(true) 未启用表现")
				);
				BeginPhase(EPhase::ReEnableWait);
				return;
			}

			case EPhase::ReEnableWait:
			{
				if (PhaseTime < T120ReEnableWaitSeconds) { return; }
				EvaluateReEnablePresentation();
				if (IsFinished()) { return; }

				GroundComponent->ClearPresentationBindings();
				AddCheck(
					GroundComponent->GetPresentationBindingCount() == 0,
					TEXT("T120 ClearPresentationBindings 后绑定数量非零")
				);
				CheckMainTargetsAtRest(TEXT("clear_after_reenable"));
				CheckDustVisibility(TEXT("clear_after_reenable"), true, true);
				CheckVisualBoxSuppressed(TEXT("clear_after_reenable"));
				AddCheck(
					GroundChassis->IsSimulatingPhysics(),
					TEXT("T120 清理表现后底盘未模拟物理")
				);
				AddMetric(
					TEXT("t120_clear_binding_count"),
					static_cast<double>(GroundComponent->GetPresentationBindingCount())
				);
				BeginPhase(EPhase::ClearObserve);
				return;
			}

			case EPhase::ClearObserve:
			{
				if (PhaseTime < T120ClearObserveSeconds) { return; }
				EvaluateClearedState(TEXT("clear_observe"));
				if (IsFinished()) { return; }
				RunTempPrimeSetup(Ground);
				if (IsFinished()) { return; }
				BeginPhase(EPhase::TempPrime);
				return;
			}

			case EPhase::TempPrime:
			{
				if (PhaseTime < T120TempPrimeSeconds) { return; }
				EvaluateTempPrime();
				if (IsFinished()) { return; }
				Ground->SetInputs(T120TempThrottle, -T120TempSteer, 0.0f, T120DriveGear);
				Ground->KeepAwake();
				BeginPhase(EPhase::TempObserve);
				return;
			}

			case EPhase::TempObserve:
			{
				if (PhaseTime < T120TempObserveSeconds) { return; }
				EvaluateTempObserve();
				if (IsFinished()) { return; }

				GroundComponent->ClearPresentationBindings();
				AddCheck(
					GroundComponent->GetPresentationBindingCount() == 0,
					TEXT("T120 临时目标销毁清理后绑定数量非零")
				);
				CheckTargetAtRest(TEXT("temp_clear_caliper"), CaliperFL, CaliperRest);
				CheckVisualBoxSuppressed(TEXT("temp_clear"));
				RunReplacePrimeSetup(Ground);
				if (IsFinished()) { return; }
				BeginPhase(EPhase::ReplacePrime);
				return;
			}

			case EPhase::ReplacePrime:
			{
				if (PhaseTime < T120ReplacePrimeSeconds) { return; }
				EvaluateReplacePrime();
				if (IsFinished()) { return; }
				BeginPhase(EPhase::ReplaceObserve);
				return;
			}

			case EPhase::ReplaceObserve:
			{
				if (PhaseTime < T120ReplaceObserveSeconds) { return; }
				EvaluateReplaceObserveAndFinish();
				return;
			}

			default:
				return;
			}
		}

	private:
		enum class EPhase : uint8
		{
			WaitLayout,
			DuplicateObserve,
			WaitContact,
			StraightDrive,
			SteerDrive,
			DisableStart,
			DisabledWait,
			ReEnableWait,
			ClearObserve,
			TempPrime,
			TempObserve,
			ReplacePrime,
			ReplaceObserve,
			Finished
		};

		struct FDriveSnapshot
		{
			FTransform ReverseTransform = FTransform::Identity;
			float RawSpinRad = 0.0f;
			float RawSteerDeg = 0.0f;
			float TimeSeconds = 0.0f;
		};

		void BeginPhase(const EPhase NewPhase)
		{
			Phase = NewPhase;
			PhaseStartElapsed = Elapsed;
		}

		ACirrovaTestDefinitionActorA* GetGroundActor() const
		{
			return Cast<ACirrovaTestDefinitionActorA>(GroundActorRef.Get());
		}

		ACirrovaTestDefinitionActorA* GetAirActor() const
		{
			return Cast<ACirrovaTestDefinitionActorA>(AirActorRef.Get());
		}

		void DestroyOwnedActors()
		{
			TireFL = nullptr;
			CaliperFL = nullptr;
			DustFL = nullptr;
			DustInvertedFL = nullptr;
			TireReverseFL = nullptr;
			TempDestroyTarget = nullptr;
			DiagSceneA = nullptr;
			DiagSceneB = nullptr;
			DiagDupTarget = nullptr;
			DiagDust = nullptr;
			VisualBox = nullptr;
			AudioTarget = nullptr;
			DiagAudioTarget = nullptr;
			GaugeTarget = nullptr;
			GaugeTargetHolder.Reset();
			AirDust = nullptr;

			if (ACirrovaTestDefinitionActorA* Ground = GetGroundActor())
			{
				if (UCirrovaVehicleComponent* Component = Ground->GetVehicleComponent())
				{
					if (IsValid(Component))
					{
						Component->ClearPresentationBindings();
						Component->SetVisualBindings({});
					}
				}
				Ground->Destroy();
			}
			GroundActorRef.Reset();
			GroundComponent = nullptr;
			GroundChassis = nullptr;

			if (ACirrovaTestDefinitionActorA* Air = GetAirActor())
			{
				if (UCirrovaVehicleComponent* Component = Air->GetVehicleComponent())
				{
					if (IsValid(Component))
					{
						Component->ClearPresentationBindings();
						Component->SetVisualBindings({});
					}
				}
				Air->Destroy();
			}
			AirActorRef.Reset();
			AirComponent = nullptr;
			AirChassis = nullptr;
		}

		void FailAndCleanup(const FString& Reason)
		{
			DestroyOwnedActors();
			if (IsFinished()) { return; }
			Fail(Reason);
		}

		void CompleteAndCleanup(const FString& Summary)
		{
			DestroyOwnedActors();
			if (IsFinished()) { return; }
			Complete(Summary);
		}

		bool PollRoleSamples(
			UCirrovaVehicleComponent* Component,
			const FCirrovaRoleHandle& Handle,
			FString& OutFatal
		) const
		{
			if (!IsValid(Component) || !Handle.IsSet())
			{
				OutFatal = TEXT("T120 角色句柄或组件无效");
				return false;
			}
			FCirrovaWheelRoleSample RawSample;
			FCirrovaWheelRoleSample PresentationSample;
			const ECirrovaRoleQueryResult RawResult =
				Component->ReadWheelRoleRaw(Handle, RawSample);
			const ECirrovaRoleQueryResult PresentationResult =
				Component->ReadWheelRolePresentation(Handle, PresentationSample);
			if (IsFatalRoleResult(RawResult) || IsFatalRoleResult(PresentationResult))
			{
				OutFatal = FString::Printf(
					TEXT("T120 等待角色样本出现不可恢复状态（原始 %s，表现 %s）"),
					*RoleResultText(RawResult),
					*RoleResultText(PresentationResult)
				);
				return false;
			}
			return RawResult == ECirrovaRoleQueryResult::SampleValid
				&& PresentationResult == ECirrovaRoleQueryResult::SampleValid;
		}

		void ApplyDefinitionFallbackIfNeeded()
		{
			if (bDefinitionFallbackChecked) { return; }
			bDefinitionFallbackChecked = true;
			UCirrovaVehicleComponent* Components[2] = { GroundComponent, AirComponent };
			for (int32 Index = 0; Index < 2; ++Index)
			{
				UCirrovaVehicleComponent* Component = Components[Index];
				if (!IsValid(Component) || Component->HasActiveVehicleDefinition()) { continue; }
				TArray<FCirrovaDefinitionDiagnostic> Diagnostics;
				const bool bApplied =
					Component->TryApplyVehicleDefinition(Definition.Get(), Diagnostics);
				AddCheck(
					bApplied,
					FString::Printf(
						TEXT("T120 定义回退应用失败（组件 %d，%d 条诊断）"),
						Index,
						Diagnostics.Num()
					)
				);
				AddMetric(
					FString::Printf(TEXT("t120_definition_fallback_%d"), Index),
					bApplied ? 1.0 : 0.0
				);
			}
		}

		void CheckDefinitionAndRoleNames()
		{
			AddCheck(
				GroundComponent->HasActiveVehicleDefinition(),
				TEXT("T120 地面载具未进入定义模式")
			);
			AddCheck(
				GroundComponent->GetActiveVehicleDefinition() == Definition.Get(),
				TEXT("T120 地面载具生效定义不是默认定义资产")
			);
			AddCheck(
				AirComponent->HasActiveVehicleDefinition(),
				TEXT("T120 高空载具未进入定义模式")
			);
			AddCheck(
				AirComponent->GetActiveVehicleDefinition() == Definition.Get(),
				TEXT("T120 高空载具生效定义不是默认定义资产")
			);
			const TArray<FName> RoleNames = GroundComponent->GetPresentationRoleNames();
			const FName ExpectedRoles[] = {
				T120RoleFrontLeft,
				T120RoleFrontRight,
				T120RoleRearLeft,
				T120RoleRearRight
			};
			for (const FName RoleName : ExpectedRoles)
			{
				AddCheck(
					RoleNames.Contains(RoleName),
					FString::Printf(
						TEXT("T120 GetPresentationRoleNames 缺少角色 %s"),
						*RoleName.ToString()
					)
				);
			}
			AddMetric(TEXT("t120_role_name_count"), RoleNames.Num());
			AddMetric(TEXT("t120_role_name_frontleft"), RoleNames.Contains(T120RoleFrontLeft) ? 1.0 : 0.0);
		}

		void RunDiagnosticCase(
			const TCHAR* Label,
			const TArray<FCirrovaPresentationBinding>& Bindings,
			const FName ExpectedCode
		)
		{
			GroundComponent->SetPresentationBindings(Bindings);
			AddCheck(
				GroundComponent->GetPresentationBindingCount() == Bindings.Num(),
				FString::Printf(
					TEXT("T120 诊断[%s] 绑定数量 %d != %d"),
					Label,
					GroundComponent->GetPresentationBindingCount(),
					Bindings.Num()
				)
			);
			const TArray<FCirrovaPresentationDiagnostic> Validated =
				GroundComponent->ValidatePresentationBindings();
			const TArray<FCirrovaPresentationDiagnostic> Stored =
				GroundComponent->GetPresentationDiagnostics();
			const bool bValidatedHit = HasPresentationDiagnostic(
				Validated,
				ExpectedCode,
				ECirrovaPresentationDiagnosticSeverity::Error
			);
			const bool bStoredHit = HasPresentationDiagnostic(
				Stored,
				ExpectedCode,
				ECirrovaPresentationDiagnosticSeverity::Error
			);
			AddCheck(
				bValidatedHit,
				FString::Printf(
					TEXT("T120 诊断[%s] ValidatePresentationBindings 缺少 Error %s"),
					Label,
					*ExpectedCode.ToString()
				)
			);
			AddCheck(
				bStoredHit,
				FString::Printf(
					TEXT("T120 诊断[%s] GetPresentationDiagnostics 缺少 Error %s"),
					Label,
					*ExpectedCode.ToString()
				)
			);
			AddMetric(
				FString::Printf(TEXT("t120_diag_%s_ok"), Label),
				(bValidatedHit && bStoredHit) ? 1.0 : 0.0
			);
			AddMetric(
				FString::Printf(TEXT("t120_diag_%s_error_count"), Label),
				CountPresentationErrors(Validated)
			);
			GroundComponent->ClearPresentationBindings();
			AddCheck(
				GroundComponent->GetPresentationBindingCount() == 0,
				FString::Printf(TEXT("T120 诊断[%s] 清理后绑定数量非零"), Label)
			);
		}

		void RunDiagnostics()
		{
			if (!IsValid(GroundChassis) || !IsValid(DiagSceneA) || !IsValid(DiagSceneB)
				|| !IsValid(DiagDupTarget) || !IsValid(DiagDust) || !IsValid(DiagAudioTarget))
			{
				FailAndCleanup(TEXT("T120 诊断目标或底盘缺失"));
				return;
			}

			{
				FCirrovaPresentationBinding Binding = CirrovaPresentation::MakeWheelTireBinding(
					NAME_None, DiagSceneA, FName(TEXT("Diag.RoleRequired")));
				RunDiagnosticCase(
					TEXT("role_required"),
					{ Binding },
					FName(TEXT("Presentation.RoleRequired"))
				);
			}
			{
				FCirrovaPresentationBinding Binding = CirrovaPresentation::MakeWheelTireBinding(
					FName(TEXT("NoSuchRole")), DiagSceneA, FName(TEXT("Diag.RoleMissing")));
				RunDiagnosticCase(
					TEXT("role_missing"),
					{ Binding },
					FName(TEXT("Presentation.RoleMissing"))
				);
			}
			{
				FCirrovaPresentationBinding Binding;
				Binding.BindingName = FName(TEXT("Diag.SourceIncompatible"));
				Binding.Source = ECirrovaPresentationSource::EngineRPM;
				Binding.TargetKind = ECirrovaPresentationTargetKind::SceneComponentVisibility;
				Binding.SceneTarget = DiagDust;
				RunDiagnosticCase(
					TEXT("source_incompatible"),
					{ Binding },
					FName(TEXT("Presentation.SourceIncompatible"))
				);
			}
			{
				FCirrovaPresentationBinding Binding = CirrovaPresentation::MakeWheelTireBinding(
					T120RoleFrontLeft, nullptr, FName(TEXT("Diag.SceneTargetMissing")));
				RunDiagnosticCase(
					TEXT("target_missing_scene"),
					{ Binding },
					FName(TEXT("Presentation.TargetMissing"))
				);
			}
			{
				FCirrovaPresentationBinding Binding = CirrovaPresentation::MakeAudioParameterBinding(
					FName(TEXT("Diag.AudioTargetMissing")),
					ECirrovaPresentationSource::EngineRPM,
					NAME_None,
					nullptr,
					T120ParameterRpm,
					1.0f,
					0.0f
				);
				RunDiagnosticCase(
					TEXT("target_missing_audio"),
					{ Binding },
					FName(TEXT("Presentation.TargetMissing"))
				);
			}
			{
				AddCheck(
					GroundChassis->IsSimulatingPhysics(),
					TEXT("T120 SimulatingTarget 诊断前底盘未模拟物理")
				);
				FCirrovaPresentationBinding Binding = CirrovaPresentation::MakeWheelTireBinding(
					T120RoleFrontLeft,
					Cast<USceneComponent>(GroundChassis),
					FName(TEXT("Diag.SimulatingTarget"))
				);
				RunDiagnosticCase(
					TEXT("simulating_target"),
					{ Binding },
					FName(TEXT("Presentation.SimulatingTarget"))
				);
			}
			{
				FCirrovaPresentationBinding Binding = CirrovaPresentation::MakeCustomBinding(
					FName(TEXT("Diag.CustomNull")),
					ECirrovaPresentationSource::EngineRPM,
					NAME_None,
					nullptr,
					FName(TEXT("Custom")),
					1.0f,
					0.0f
				);
				RunDiagnosticCase(
					TEXT("custom_target_null"),
					{ Binding },
					FName(TEXT("Presentation.CustomTargetInvalid"))
				);
			}
			{
				FCirrovaPresentationBinding Binding = CirrovaPresentation::MakeCustomBinding(
					FName(TEXT("Diag.CustomPlain")),
					ECirrovaPresentationSource::EngineRPM,
					NAME_None,
					DiagSceneA,
					FName(TEXT("Custom")),
					1.0f,
					0.0f
				);
				RunDiagnosticCase(
					TEXT("custom_target_plain"),
					{ Binding },
					FName(TEXT("Presentation.CustomTargetInvalid"))
				);
			}
			{
				FCirrovaPresentationBinding Binding = CirrovaPresentation::MakeAudioParameterBinding(
					FName(TEXT("Diag.ParameterMissing")),
					ECirrovaPresentationSource::EngineRPM,
					NAME_None,
					DiagAudioTarget,
					NAME_None,
					1.0f,
					0.0f
				);
				RunDiagnosticCase(
					TEXT("parameter_missing"),
					{ Binding },
					FName(TEXT("Presentation.ParameterMissing"))
				);
			}
			{
				FCirrovaPresentationBinding Binding = CirrovaPresentation::MakeAudioParameterBinding(
					FName(TEXT("Diag.NaNScale")),
					ECirrovaPresentationSource::EngineRPM,
					NAME_None,
					DiagAudioTarget,
					T120ParameterRpm,
					std::numeric_limits<float>::quiet_NaN(),
					0.0f
				);
				RunDiagnosticCase(
					TEXT("invalid_value_nan"),
					{ Binding },
					FName(TEXT("Presentation.InvalidValue"))
				);
			}
			{
				FCirrovaPresentationBinding Binding = CirrovaPresentation::MakeWheelTireBinding(
					T120RoleFrontLeft, DiagSceneB, FName(TEXT("Diag.InfOffset")));
				Binding.AnimationOffset = FVector(
					std::numeric_limits<float>::infinity(),
					0.0f,
					0.0f
				);
				RunDiagnosticCase(
					TEXT("invalid_value_inf"),
					{ Binding },
					FName(TEXT("Presentation.InvalidValue"))
				);
			}
			{
				FCirrovaPresentationBinding Binding = CirrovaPresentation::MakeWheelTireBinding(
					T120RoleFrontLeft, DiagSceneB, FName(TEXT("Diag.ZeroSpinAxis")));
				Binding.bUseCustomSpinAxis = true;
				Binding.bAnimateSpin = true;
				Binding.SpinAxisLocal = FVector::ZeroVector;
				RunDiagnosticCase(
					TEXT("invalid_value_zero_spin"),
					{ Binding },
					FName(TEXT("Presentation.InvalidValue"))
				);
			}

			FString CompareReason;
			AddCheck(
				CompareTransform(
					DiagSceneA->GetRelativeTransform(),
					DiagSceneARest,
					T120RestLocationToleranceCm,
					T120RestRotationToleranceDeg,
					CompareReason
				),
				FString::Printf(TEXT("T120 诊断场景改写了 DiagSceneA：%s"), *CompareReason)
			);
			CompareReason.Reset();
			AddCheck(
				CompareTransform(
					DiagSceneB->GetRelativeTransform(),
					DiagSceneBRest,
					T120RestLocationToleranceCm,
					T120RestRotationToleranceDeg,
					CompareReason
				),
				FString::Printf(TEXT("T120 诊断场景改写了 DiagSceneB：%s"), *CompareReason)
			);
			CompareReason.Reset();
			AddCheck(
				CompareTransform(
					DiagDust->GetRelativeTransform(),
					DiagDustRest,
					T120RestLocationToleranceCm,
					T120RestRotationToleranceDeg,
					CompareReason
				),
				FString::Printf(TEXT("T120 诊断场景改写了 DiagDust：%s"), *CompareReason)
			);
			AddCheck(DiagDust->IsVisible(), TEXT("T120 诊断场景改写了 DiagDust 可见性"));
		}

		void RunSetupMain()
		{
			if (!IsValid(GroundComponent) || !IsValid(AirComponent)
				|| !IsValid(VisualBox) || !IsValid(AirDust))
			{
				FailAndCleanup(TEXT("T120 主表现绑定准备夹具缺失"));
				return;
			}
			AddCheck(
				MainBindings.Num() == T120MainBindingCount,
				FString::Printf(
					TEXT("T120 主绑定构造数量 %d != %d"),
					MainBindings.Num(),
					T120MainBindingCount
				)
			);
			GroundComponent->SetPresentationBindings(MainBindings);
			AddCheck(
				GroundComponent->GetPresentationBindingCount() == MainBindings.Num(),
				TEXT("T120 SetPresentationBindings 后主绑定数量不一致")
			);
			const TArray<FCirrovaPresentationDiagnostic> Validated =
				GroundComponent->ValidatePresentationBindings();
			const TArray<FCirrovaPresentationDiagnostic> Stored =
				GroundComponent->GetPresentationDiagnostics();
			AddCheck(
				CountPresentationErrors(Validated) == 0,
				FString::Printf(
					TEXT("T120 主绑定 Validate 出现 %d 条 Error"),
					CountPresentationErrors(Validated)
				)
			);
			AddCheck(
				CountPresentationErrors(Stored) == 0,
				FString::Printf(
					TEXT("T120 主绑定计划出现 %d 条 Error"),
					CountPresentationErrors(Stored)
				)
			);
			AddMetric(TEXT("t120_main_validation_errors"), CountPresentationErrors(Validated));
			AddMetric(TEXT("t120_main_plan_diag_count"), Stored.Num());

			FCirrovaVisualBinding LegacyBinding;
			LegacyBinding.TargetKey = T120LegacyWheelTargetKey;
			LegacyBinding.Component.OverrideComponent = VisualBox;
			GroundComponent->SetVisualBindings({ LegacyBinding });
			AddCheck(
				GroundComponent->GetVisualBindings().Num() == 1,
				TEXT("T120 旧视觉绑定未写入")
			);
			CheckVisualBoxSuppressed(TEXT("initial_legacy"));
			AddMetric(
				TEXT("t120_legacy_suppressed_initial"),
				(VisualBox->GetCollisionEnabled() == ECollisionEnabled::QueryOnly
					&& AreAllCollisionResponses(VisualBox, ECR_Ignore)) ? 1.0 : 0.0
			);

			FCirrovaPresentationBinding AirBinding =
				CirrovaPresentation::MakeWheelContactEffectBinding(
					T120RoleFrontLeft, AirDust, T120BindingAirContact);
			AirComponent->SetPresentationBindings({ AirBinding });
			AddCheck(
				AirComponent->GetPresentationBindingCount() == 1,
				TEXT("T120 高空接触绑定数量不为 1")
			);
			const TArray<FCirrovaPresentationDiagnostic> AirValidated =
				AirComponent->ValidatePresentationBindings();
			const TArray<FCirrovaPresentationDiagnostic> AirStored =
				AirComponent->GetPresentationDiagnostics();
			AddCheck(
				CountPresentationErrors(AirValidated) == 0
					&& CountPresentationErrors(AirStored) == 0,
				TEXT("T120 高空接触绑定出现 Error 诊断")
			);
		}

		void CheckTargetAtRest(
			const TCHAR* Label,
			USceneComponent* Target,
			const FTransform& Rest
		)
		{
			if (!IsValid(Target))
			{
				AddCheck(false, FString::Printf(TEXT("T120[%s] 目标组件缺失"), Label));
				return;
			}
			const FTransform Actual = Target->GetRelativeTransform();
			const double LocationDiff = FVector::Dist(Actual.GetLocation(), Rest.GetLocation());
			const float RotationDiff = QuatAngleDegrees(Actual.GetRotation(), Rest.GetRotation());
			AddCheck(
				LocationDiff <= T120RestLocationToleranceCm
					&& RotationDiff <= T120RestRotationToleranceDeg,
				FString::Printf(
					TEXT("T120[%s] 目标未恢复 rest：位置差 %.6f cm，旋转差 %.6f deg"),
					Label,
					LocationDiff,
					RotationDiff
				)
			);
			AddMetric(
				FString::Printf(TEXT("t120_%s_rest_loc_diff_cm"), Label),
				LocationDiff
			);
			AddMetric(
				FString::Printf(TEXT("t120_%s_rest_rot_diff_deg"), Label),
				RotationDiff
			);
		}

		void CheckMainTargetsAtRest(const TCHAR* LabelPrefix)
		{
			CheckTargetAtRest(
				*FString::Printf(TEXT("%s_tire"), LabelPrefix),
				TireFL,
				TireRest
			);
			CheckTargetAtRest(
				*FString::Printf(TEXT("%s_caliper"), LabelPrefix),
				CaliperFL,
				CaliperRest
			);
			CheckTargetAtRest(
				*FString::Printf(TEXT("%s_reverse"), LabelPrefix),
				TireReverseFL,
				TireReverseRest
			);
		}

		void CheckDustVisibility(
			const TCHAR* Label,
			const bool bExpectedNormal,
			const bool bExpectedInverted
		)
		{
			if (!IsValid(DustFL) || !IsValid(DustInvertedFL))
			{
				AddCheck(false, FString::Printf(TEXT("T120[%s] 接触目标缺失"), Label));
				return;
			}
			const bool bNormal = DustFL->IsVisible();
			const bool bInverted = DustInvertedFL->IsVisible();
			AddCheck(
				bNormal == bExpectedNormal,
				FString::Printf(
					TEXT("T120[%s] Dust 可见性 %d != %d"),
					Label,
					bNormal ? 1 : 0,
					bExpectedNormal ? 1 : 0
				)
			);
			AddCheck(
				bInverted == bExpectedInverted,
				FString::Printf(
					TEXT("T120[%s] DustInverted 可见性 %d != %d"),
					Label,
					bInverted ? 1 : 0,
					bExpectedInverted ? 1 : 0
				)
			);
			AddMetric(
				FString::Printf(TEXT("t120_%s_dust_visible"), Label),
				bNormal ? 1.0 : 0.0
			);
			AddMetric(
				FString::Printf(TEXT("t120_%s_dust_inverted_visible"), Label),
				bInverted ? 1.0 : 0.0
			);
		}

		void CheckVisualBoxSuppressed(const TCHAR* Label)
		{
			if (!IsValid(VisualBox))
			{
				AddCheck(false, FString::Printf(TEXT("T120[%s] VisualBox 缺失"), Label));
				return;
			}
			const bool bMode = VisualBox->GetCollisionEnabled() == ECollisionEnabled::QueryOnly;
			const bool bIgnore = AreAllCollisionResponses(VisualBox, ECR_Ignore);
			AddCheck(
				bMode,
				FString::Printf(
					TEXT("T120[%s] VisualBox 碰撞模式 %d != QueryOnly"),
					Label,
					static_cast<int32>(VisualBox->GetCollisionEnabled())
				)
			);
			AddCheck(
				bIgnore,
				FString::Printf(TEXT("T120[%s] VisualBox 响应未全部忽略"), Label)
			);
			AddMetric(
				FString::Printf(TEXT("t120_%s_legacy_suppressed"), Label),
				(bMode && bIgnore) ? 1.0 : 0.0
			);
		}

		void CheckSampleAndWheelTransform(
			const TCHAR* Label,
			UCirrovaVehicleComponent* Component,
			USceneComponent* ChassisRoot,
			USceneComponent* Target,
			const FCirrovaPresentationBinding& Binding,
			const int32 BindingIndex,
			const FTransform& Rest,
			const FCirrovaRoleHandle& Handle,
			const bool bCheckOffsets
		)
		{
			if (!IsValid(Component) || !IsValid(ChassisRoot) || !IsValid(Target))
			{
				AddCheck(false, FString::Printf(TEXT("T120[%s] 样本检查夹具缺失"), Label));
				return;
			}
			FCirrovaPresentationSample Sample;
			const bool bHasSample = Component->TryGetPresentationSample(BindingIndex, Sample);
			AddCheck(
				bHasSample,
				FString::Printf(TEXT("T120[%s] 无有效表现样本"), Label)
			);
			const FTransform Actual = Target->GetRelativeTransform();
			if (bHasSample)
			{
				AddCheck(
					Sample.bValid,
					FString::Printf(TEXT("T120[%s] 样本 bValid=false"), Label)
				);
				AddCheck(
					Sample.BindingName == Binding.BindingName,
					FString::Printf(
						TEXT("T120[%s] 样本绑定名 %s != %s"),
						Label,
						*Sample.BindingName.ToString(),
						*Binding.BindingName.ToString()
					)
				);
				AddCheck(
					Sample.RoleName == Binding.RoleName,
					FString::Printf(
						TEXT("T120[%s] 样本角色 %s != %s"),
						Label,
						*Sample.RoleName.ToString(),
						*Binding.RoleName.ToString()
					)
				);
				AddCheck(
					Sample.Source == Binding.Source,
					FString::Printf(TEXT("T120[%s] 样本来源不一致"), Label)
				);
				AddCheck(
					Sample.TargetKind == Binding.TargetKind,
					FString::Printf(TEXT("T120[%s] 样本目标类型不一致"), Label)
				);
				AddCheck(
					Sample.bInterpolated == !Binding.bUseRawSample,
					FString::Printf(
						TEXT("T120[%s] 样本 bInterpolated=%d 期望 %d"),
						Label,
						Sample.bInterpolated ? 1 : 0,
						(!Binding.bUseRawSample) ? 1 : 0
					)
				);
				AddCheck(
					IsFiniteVector(Sample.LocationValue) && IsFiniteQuat(Sample.RotationValue),
					FString::Printf(TEXT("T120[%s] 样本位置或旋转非有限"), Label)
				);
				const FTransform SampleTransform(
					Sample.RotationValue,
					Sample.LocationValue,
					FVector::OneVector
				);
				FString SampleCompareReason;
				AddCheck(
					CompareTransform(
						Actual,
						SampleTransform,
						T120TransformLocationToleranceCm,
						T120TransformRotationToleranceDeg,
						SampleCompareReason
					),
					FString::Printf(
						TEXT("T120[%s] 目标实际变换与样本不一致：%s"),
						Label,
						*SampleCompareReason
					)
				);
			}
			AddMetric(
				FString::Printf(TEXT("t120_%s_sample_valid"), Label),
				bHasSample ? 1.0 : 0.0
			);

			FTransform Expected;
			const bool bExpectedOk = ComputeExpectedWheelTransform(
				Component,
				ChassisRoot,
				Handle,
				Binding,
				Rest,
				Expected
			);
			AddCheck(
				bExpectedOk,
				FString::Printf(TEXT("T120[%s] 期望变换计算失败"), Label)
			);
			if (bExpectedOk)
			{
				FString ExpectedCompareReason;
				const bool bExpectedMatch = CompareTransform(
					Actual,
					Expected,
					T120TransformLocationToleranceCm,
					T120TransformRotationToleranceDeg,
					ExpectedCompareReason
				);
				AddCheck(
					bExpectedMatch,
					FString::Printf(
						TEXT("T120[%s] 目标变换与表现公式不一致：%s"),
						Label,
						*ExpectedCompareReason
					)
				);
				AddMetric(
					FString::Printf(TEXT("t120_%s_formula_location_diff_cm"), Label),
					FVector::Dist(Actual.GetLocation(), Expected.GetLocation())
				);
				AddMetric(
					FString::Printf(TEXT("t120_%s_formula_rotation_diff_deg"), Label),
					QuatAngleDegrees(Actual.GetRotation(), Expected.GetRotation())
				);
			}

			if (bCheckOffsets)
			{
				FCirrovaPresentationBinding NoOffset = Binding;
				NoOffset.ComponentOffset = FTransform::Identity;
				NoOffset.AnimationOffset = FVector::ZeroVector;
				FTransform ExpectedNoOffset;
				const bool bNoOffsetOk = ComputeExpectedWheelTransform(
					Component,
					ChassisRoot,
					Handle,
					NoOffset,
					Rest,
					ExpectedNoOffset
				);
				AddCheck(
					bNoOffsetOk,
					FString::Printf(TEXT("T120[%s] 无偏移期望变换计算失败"), Label)
				);
				if (bNoOffsetOk)
				{
					const float RotationDiff = QuatAngleDegrees(
						Actual.GetRotation(),
						ExpectedNoOffset.GetRotation()
					);
					const double LocationDiff = FVector::Dist(
						Actual.GetLocation(),
						ExpectedNoOffset.GetLocation()
					);
					AddCheck(
						RotationDiff >= T120OffsetRotationMismatchDeg,
						FString::Printf(
							TEXT("T120[%s] ComponentOffset 旋转未生效（差 %.6f deg）"),
							Label,
							RotationDiff
						)
					);
					AddCheck(
						LocationDiff >= T120OffsetLocationMismatchCm,
						FString::Printf(
							TEXT("T120[%s] ComponentOffset/AnimationOffset 位移未生效（差 %.6f cm）"),
							Label,
							LocationDiff
						)
					);
					AddMetric(
						FString::Printf(TEXT("t120_%s_offset_rot_diff_deg"), Label),
						RotationDiff
					);
					AddMetric(
						FString::Printf(TEXT("t120_%s_offset_loc_diff_cm"), Label),
						LocationDiff
					);
				}
			}
		}

		void EvaluateContactAndVisibility()
		{
			if (!IsValid(GroundComponent) || !IsValid(AirComponent)
				|| !IsValid(DustFL) || !IsValid(DustInvertedFL) || !IsValid(AirDust)
				|| !IsValid(TireReverseFL) || !IsValid(GaugeTarget))
			{
				FailAndCleanup(TEXT("T120 接触/可见性检查夹具缺失"));
				return;
			}
			FCirrovaWheelRoleSample GroundRaw;
			FCirrovaWheelRoleSample AirRaw;
			const bool bGroundRawOk =
				GroundComponent->ReadWheelRoleRaw(GroundHandle, GroundRaw)
					== ECirrovaRoleQueryResult::SampleValid;
			const bool bAirRawOk =
				AirComponent->ReadWheelRoleRaw(AirHandle, AirRaw)
					== ECirrovaRoleQueryResult::SampleValid;
			AddCheck(
				bGroundRawOk && GroundRaw.bInContact,
				TEXT("T120 地面 FrontLeft 未接地")
			);
			AddCheck(
				bAirRawOk && !AirRaw.bInContact,
				TEXT("T120 高空 FrontLeft 不应接地")
			);

			FCirrovaPresentationSample GroundDustSample;
			FCirrovaPresentationSample InvertedDustSample;
			FCirrovaPresentationSample AirDustSample;
			const bool bDust = GroundComponent->TryGetPresentationSample(
				T120IndexDust, GroundDustSample);
			const bool bInverted = GroundComponent->TryGetPresentationSample(
				T120IndexDustInverted, InvertedDustSample);
			const bool bAir = AirComponent->TryGetPresentationSample(0, AirDustSample);
			AddCheck(
				bDust && GroundDustSample.bValid && GroundDustSample.bBoolValue
					&& FMath::IsNearlyEqual(GroundDustSample.Value, 1.0f),
				TEXT("T120 地面接触特效样本未为可见")
			);
			AddCheck(
				bInverted && InvertedDustSample.bValid && !InvertedDustSample.bBoolValue
					&& FMath::IsNearlyZero(InvertedDustSample.Value),
				TEXT("T120 反转接触特效样本未为隐藏")
			);
			AddCheck(
				bAir && AirDustSample.bValid && !AirDustSample.bBoolValue
					&& FMath::IsNearlyZero(AirDustSample.Value),
				TEXT("T120 高空接触特效样本未为隐藏")
			);
			CheckDustVisibility(TEXT("contact"), true, false);
			AddCheck(!AirDust->IsVisible(), TEXT("T120 高空接触特效组件仍可见"));
			AddMetric(TEXT("t120_contact_ground_visible"), DustFL->IsVisible() ? 1.0 : 0.0);
			AddMetric(TEXT("t120_contact_inverted_visible"), DustInvertedFL->IsVisible() ? 1.0 : 0.0);
			AddMetric(TEXT("t120_contact_air_visible"), AirDust->IsVisible() ? 1.0 : 0.0);
			AddMetric(TEXT("t120_contact_ground_sample"), bDust ? GroundDustSample.Value : -1.0);
			AddMetric(TEXT("t120_contact_air_sample"), bAir ? AirDustSample.Value : -1.0);

			CheckSampleAndWheelTransform(
				TEXT("reverse_static"),
				GroundComponent,
				GroundChassis,
				TireReverseFL,
				MainBindings[T120IndexTireReverse],
				T120IndexTireReverse,
				TireReverseRest,
				GroundHandle,
				true
			);

			FCirrovaPresentationSample IdleAudioSample;
			FCirrovaPresentationSample IdleGaugeSample;
			const bool bIdleAudio = GroundComponent->TryGetPresentationSample(
				T120IndexAudioRpm, IdleAudioSample);
			const bool bIdleGauge = GroundComponent->TryGetPresentationSample(
				T120IndexGaugeRpm, IdleGaugeSample);
			AddCheck(
				bIdleAudio && IdleAudioSample.bValid && FMath::IsFinite(IdleAudioSample.Value),
				TEXT("T120 静止时音频 RPM 样本无效")
			);
			AddCheck(
				bIdleGauge && IdleGaugeSample.bValid && FMath::IsFinite(IdleGaugeSample.Value),
				TEXT("T120 静止时仪表 RPM 样本无效")
			);
			IdleEngineRpm = GroundComponent->GetEngineRPM();
			IdleAudioRpmValue = bIdleAudio ? IdleAudioSample.Value : 0.0f;
			IdleGaugeRpmValue = GaugeTarget->GetValue(T120ChannelGaugeRpm, -1.0f);
			if (bIdleGauge)
			{
				const float ExpectedMapped = IdleEngineRpm * T120RpmMapScale;
				AddCheck(
					FMath::Abs(IdleGaugeSample.Value - ExpectedMapped) <= T120RpmMappedTolerance,
					FString::Printf(
						TEXT("T120 静止仪表 RPM 映射 %.6f != %.6f"),
						IdleGaugeSample.Value,
						ExpectedMapped
					)
				);
				AddCheck(
					FMath::Abs(IdleGaugeRpmValue - IdleGaugeSample.Value) <= 1e-5f,
					TEXT("T120 静止仪表目标缓存值与样本不一致")
				);
			}
			AddMetric(TEXT("t120_idle_engine_rpm"), IdleEngineRpm);
			AddMetric(TEXT("t120_idle_audio_rpm"), IdleAudioRpmValue);
			AddMetric(TEXT("t120_idle_gauge_rpm"), IdleGaugeRpmValue);
		}

		void RecordReverseSnapshot()
		{
			if (!IsValid(TireReverseFL) || !IsValid(GroundComponent)) { return; }
			FCirrovaWheelRoleSample Raw;
			if (GroundComponent->ReadWheelRoleRaw(GroundHandle, Raw)
				!= ECirrovaRoleQueryResult::SampleValid)
			{
				return;
			}
			FDriveSnapshot Snapshot;
			Snapshot.ReverseTransform = TireReverseFL->GetRelativeTransform();
			Snapshot.RawSpinRad = Raw.SpinAngleRad;
			Snapshot.RawSteerDeg = Raw.SteerAngleDegrees;
			Snapshot.TimeSeconds = Elapsed;
			ReverseSnapshots.Add(Snapshot);
			if (ReverseSnapshots.Num() > T120ReverseSnapshotLimit)
			{
				ReverseSnapshots.RemoveAt(0, ReverseSnapshots.Num() - T120ReverseSnapshotLimit);
			}
		}

		void EvaluateReverseDirectionPair()
		{
			if (ReverseSnapshots.Num() < 2)
			{
				AddCheck(false, TEXT("T120 TireReverse 快照数量不足"));
				return;
			}
			int32 BestI = INDEX_NONE;
			int32 BestJ = INDEX_NONE;
			float BestDelta = 0.0f;
			float BestScore = -TNumericLimits<float>::Max();
			for (int32 I = 0; I < ReverseSnapshots.Num(); ++I)
			{
				for (int32 J = I + 1; J < ReverseSnapshots.Num(); ++J)
				{
					const float Delta = ReverseSnapshots[J].RawSpinRad
						- ReverseSnapshots[I].RawSpinRad;
					const float AbsDelta = FMath::Abs(Delta);
					if (AbsDelta < T120ReverseMinDeltaSpinRad
						|| AbsDelta > T120ReverseMaxDeltaSpinRad)
					{
						continue;
					}
					if (FMath::Abs(
						ReverseSnapshots[J].RawSteerDeg - ReverseSnapshots[I].RawSteerDeg)
						> 0.5f)
					{
						continue;
					}
					const float Score = -FMath::Abs(AbsDelta - 0.4f);
					if (BestI == INDEX_NONE || Score > BestScore)
					{
						BestI = I;
						BestJ = J;
						BestDelta = Delta;
						BestScore = Score;
					}
				}
			}
			if (BestI == INDEX_NONE)
			{
				AddCheck(false, TEXT("T120 TireReverse 未找到可用旋转增量快照对"));
				return;
			}
			const FQuat ActualDelta =
				ReverseSnapshots[BestI].ReverseTransform.GetRotation().Inverse()
				* ReverseSnapshots[BestJ].ReverseTransform.GetRotation();
			const FQuat ExpectedReverse(FVector(1.0f, 0.0f, 0.0f), -BestDelta);
			const FQuat ExpectedForward(FVector(1.0f, 0.0f, 0.0f), BestDelta);
			const FQuat ExpectedDefaultAxis(FVector(0.0f, 1.0f, 0.0f), -BestDelta);
			const float ReverseDiff = QuatAngleDegrees(ActualDelta, ExpectedReverse);
			const float ForwardDiff = QuatAngleDegrees(ActualDelta, ExpectedForward);
			const float AxisDiff = QuatAngleDegrees(ActualDelta, ExpectedDefaultAxis);
			AddCheck(
				ReverseDiff <= T120ReverseSignMismatchDeg,
				FString::Printf(
					TEXT("T120 TireReverse 反向自转方向不符（差 %.6f deg）"),
					ReverseDiff
				)
			);
			AddCheck(
				ForwardDiff >= T120ReverseSignMismatchDeg,
				FString::Printf(
					TEXT("T120 TireReverse 正向与反向旋转无法区分（差 %.6f deg）"),
					ForwardDiff
				)
			);
			AddCheck(
				AxisDiff >= T120ReverseAxisMismatchDeg,
				FString::Printf(
					TEXT("T120 TireReverse 自定义轴未生效（差 %.6f deg）"),
					AxisDiff
				)
			);
			AddMetric(TEXT("t120_reverse_delta_spin_rad"), BestDelta);
			AddMetric(TEXT("t120_reverse_expected_diff_deg"), ReverseDiff);
			AddMetric(TEXT("t120_reverse_forward_diff_deg"), ForwardDiff);
			AddMetric(TEXT("t120_reverse_default_axis_diff_deg"), AxisDiff);
		}

		void EvaluateAudioGaugeAndSpeed(UCirrovaVehicleComponent* Component)
		{
			if (!IsValid(Component) || !IsValid(GaugeTarget))
			{
				AddCheck(false, TEXT("T120 音频/仪表检查夹具缺失"));
				return;
			}
			FCirrovaPresentationSample AudioSample;
			FCirrovaPresentationSample GaugeSample;
			FCirrovaPresentationSample SpeedSample;
			const bool bAudio = Component->TryGetPresentationSample(
				T120IndexAudioRpm, AudioSample);
			const bool bGauge = Component->TryGetPresentationSample(
				T120IndexGaugeRpm, GaugeSample);
			const bool bSpeed = Component->TryGetPresentationSample(
				T120IndexGaugeSpeed, SpeedSample);
			AddCheck(
				bAudio && AudioSample.bValid,
				TEXT("T120 音频 RPM 表现样本无效")
			);
			AddCheck(
				bGauge && GaugeSample.bValid,
				TEXT("T120 仪表 RPM 表现样本无效")
			);
			AddCheck(
				bSpeed && SpeedSample.bValid,
				TEXT("T120 仪表车速表现样本无效")
			);

			const float EngineRpm = Component->GetEngineRPM();
			const float ExpectedMapped = EngineRpm * T120RpmMapScale;
			AddCheck(
				FMath::IsFinite(EngineRpm) && EngineRpm > 0.0f,
				FString::Printf(TEXT("T120 发动机转速无效：%.6f"), EngineRpm)
			);
			if (bAudio)
			{
				AddCheck(
					AudioSample.Source == ECirrovaPresentationSource::EngineRPM
						&& AudioSample.TargetKind == ECirrovaPresentationTargetKind::AudioParameter
						&& AudioSample.BindingName == T120BindingAudioRpm,
					TEXT("T120 音频样本绑定元数据不一致")
				);
			}
			if (bGauge)
			{
				AddCheck(
					GaugeSample.Source == ECirrovaPresentationSource::EngineRPM
						&& GaugeSample.TargetKind == ECirrovaPresentationTargetKind::CustomTarget
						&& GaugeSample.BindingName == T120BindingGaugeRpm,
					TEXT("T120 仪表 RPM 样本绑定元数据不一致")
				);
			}
			if (bAudio && bGauge)
			{
				AddCheck(
					FMath::IsFinite(AudioSample.Value) && FMath::IsFinite(GaugeSample.Value),
					TEXT("T120 音频或仪表 RPM 映射值非有限")
				);
				AddCheck(
					FMath::Abs(AudioSample.Value - ExpectedMapped) <= T120RpmMappedTolerance,
					FString::Printf(
						TEXT("T120 音频 RPM 映射 %.6f 偏离 %.6f"),
						AudioSample.Value,
						ExpectedMapped
					)
				);
				AddCheck(
					FMath::Abs(GaugeSample.Value - ExpectedMapped) <= T120RpmMappedTolerance,
					FString::Printf(
						TEXT("T120 仪表 RPM 映射 %.6f 偏离 %.6f"),
						GaugeSample.Value,
						ExpectedMapped
					)
				);
				AddCheck(
					FMath::Abs(AudioSample.Value - GaugeSample.Value) <= 1e-5f,
					TEXT("T120 音频与仪表 RPM 映射值不一致")
				);
				AddCheck(
					FMath::IsNearlyEqual(AudioSample.TimeSeconds, GaugeSample.TimeSeconds, 1e-4f),
					TEXT("T120 音频与仪表样本时间戳不一致")
				);
				AddCheck(
					FMath::Abs(GaugeSample.Value - IdleGaugeRpmValue) >= T120MinRpmMappedChange,
					FString::Printf(
						TEXT("T120 仪表 RPM 未随时间变化（%.6f -> %.6f）"),
						IdleGaugeRpmValue,
						GaugeSample.Value
					)
				);
				AddMetric(TEXT("t120_engine_rpm"), EngineRpm);
				AddMetric(TEXT("t120_audio_rpm_value"), AudioSample.Value);
				AddMetric(TEXT("t120_gauge_rpm_value"), GaugeSample.Value);
				AddMetric(TEXT("t120_expected_rpm_mapped"), ExpectedMapped);
				AddMetric(TEXT("t120_gauge_rpm_change"), GaugeSample.Value - IdleGaugeRpmValue);
			}

			AddCheck(
				GaugeTarget->GetSampleCount() > 0,
				TEXT("T120 自定义仪表目标未收到样本")
			);
			FCirrovaPresentationSample StoredGaugeSample;
			const bool bStoredGauge = GaugeTarget->GetSample(
				T120ChannelGaugeRpm, StoredGaugeSample);
			AddCheck(
				bStoredGauge && StoredGaugeSample.bValid,
				TEXT("T120 自定义仪表目标未记录 GaugeRPM 样本")
			);
			const float CachedGaugeValue = GaugeTarget->GetValue(T120ChannelGaugeRpm, -1.0f);
			if (bStoredGauge)
			{
				AddCheck(
					FMath::Abs(CachedGaugeValue - StoredGaugeSample.Value) <= 1e-5f,
					TEXT("T120 仪表目标 GetValue 与样本不一致")
				);
				if (bGauge)
				{
					AddCheck(
						FMath::Abs(StoredGaugeSample.Value - GaugeSample.Value) <= 1e-5f,
						TEXT("T120 仪表目标存储样本与组件样本不一致")
					);
				}
			}
			const int32 GaugeRpmCount = GaugeTarget->CountsByBinding.FindRef(T120ChannelGaugeRpm);
			const float GaugeFirstTime =
				GaugeTarget->FirstSampleTimeByBinding.FindRef(T120ChannelGaugeRpm);
			const float GaugeLastTime =
				GaugeTarget->LastSampleTimeByBinding.FindRef(T120ChannelGaugeRpm);
			AddCheck(
				GaugeRpmCount >= 2,
				FString::Printf(TEXT("T120 仪表 RPM 目标样本次数 %d < 2"), GaugeRpmCount)
			);
			AddCheck(
				GaugeLastTime > GaugeFirstTime,
				TEXT("T120 仪表 RPM 目标样本时间未推进")
			);
			AddMetric(TEXT("t120_gauge_target_sample_count"), GaugeTarget->GetSampleCount());
			AddMetric(TEXT("t120_gauge_rpm_sample_count"), GaugeRpmCount);
			AddMetric(TEXT("t120_gauge_rpm_time_span"), GaugeLastTime - GaugeFirstTime);

			if (bSpeed)
			{
				AddCheck(
					SpeedSample.Source == ECirrovaPresentationSource::VehicleSpeedKmh
						&& SpeedSample.TargetKind == ECirrovaPresentationTargetKind::CustomTarget
						&& SpeedSample.BindingName == T120BindingGaugeSpeed,
					TEXT("T120 仪表车速样本绑定元数据不一致")
				);
				const float SpeedKmh = Component->GetVehicleSpeedKmh();
				AddCheck(
					FMath::IsFinite(SpeedSample.Value)
						&& FMath::Abs(SpeedSample.Value - SpeedKmh) <= T120SpeedValueToleranceKmh,
					FString::Printf(
						TEXT("T120 仪表车速映射 %.6f 偏离当前车速 %.6f"),
						SpeedSample.Value,
						SpeedKmh
					)
				);
				AddCheck(
					SpeedSample.Value >= T120MinSpeedKmh,
					FString::Printf(TEXT("T120 车辆未产生明显速度：%.6f km/h"), SpeedSample.Value)
				);
				const float CachedSpeedValue =
					GaugeTarget->GetValue(T120ChannelGaugeSpeed, -1.0f);
				AddCheck(
					FMath::Abs(CachedSpeedValue - SpeedSample.Value) <= 1e-3f,
					TEXT("T120 仪表车速 GetValue 与样本不一致")
				);
				AddMetric(TEXT("t120_gauge_speed_value"), SpeedSample.Value);
				AddMetric(TEXT("t120_vehicle_speed_kmh"), SpeedKmh);
			}
		}

		void EvaluateStraightDrive(
			ACirrovaTestDefinitionActorA* Actor,
			UCirrovaVehicleComponent* Component,
			UPrimitiveComponent* Chassis
		)
		{
			if (!IsValid(TireFL) || !IsValid(CaliperFL) || !IsValid(TireReverseFL))
			{
				FailAndCleanup(TEXT("T120 直线阶段目标组件缺失"));
				return;
			}
			FCirrovaWheelRoleSample PresentationSample;
			FCirrovaWheelRoleSample RawSample;
			const bool bPresentationOk =
				Component->ReadWheelRolePresentation(GroundHandle, PresentationSample)
					== ECirrovaRoleQueryResult::SampleValid;
			const bool bRawOk =
				Component->ReadWheelRoleRaw(GroundHandle, RawSample)
					== ECirrovaRoleQueryResult::SampleValid;
			AddCheck(bPresentationOk, TEXT("T120 直线阶段表现角色样本无效"));
			AddCheck(bRawOk, TEXT("T120 直线阶段原始角色样本无效"));

			CheckSampleAndWheelTransform(
				TEXT("tire_straight"),
				Component,
				Chassis,
				TireFL,
				MainBindings[T120IndexTire],
				T120IndexTire,
				TireRest,
				GroundHandle,
				false
			);
			CheckSampleAndWheelTransform(
				TEXT("caliper_straight"),
				Component,
				Chassis,
				CaliperFL,
				MainBindings[T120IndexCaliper],
				T120IndexCaliper,
				CaliperRest,
				GroundHandle,
				false
			);
			CheckSampleAndWheelTransform(
				TEXT("reverse_straight"),
				Component,
				Chassis,
				TireReverseFL,
				MainBindings[T120IndexTireReverse],
				T120IndexTireReverse,
				TireReverseRest,
				GroundHandle,
				true
			);

			const FTransform TireActual = TireFL->GetRelativeTransform();
			const FTransform CaliperActual = CaliperFL->GetRelativeTransform();
			const double TireLocationDelta = FVector::Dist(
				TireActual.GetLocation(), TireRest.GetLocation());
			const double CaliperLocationDelta = FVector::Dist(
				CaliperActual.GetLocation(), CaliperRest.GetLocation());
			const double PositionDiff = FVector::Dist(
				TireActual.GetLocation(), CaliperActual.GetLocation());
			AddCheck(
				TireLocationDelta >= T120MinTravelDeltaCm,
				FString::Printf(
					TEXT("T120 Tire 平移未随 Travel 变化：%.6f cm"),
					TireLocationDelta
				)
			);
			AddCheck(
				CaliperLocationDelta >= T120MinTravelDeltaCm,
				FString::Printf(
					TEXT("T120 Caliper 平移未随 Travel 变化：%.6f cm"),
					CaliperLocationDelta
				)
			);
			AddCheck(
				PositionDiff <= T120PositionMatchToleranceCm,
				FString::Printf(
					TEXT("T120 Tire 与 Caliper 位置差 %.6f cm 超过容差"),
					PositionDiff
				)
			);
			if (bPresentationOk)
			{
				AddCheck(
					FMath::Abs(PresentationSample.TravelM) >= T120MinTravelM,
					FString::Printf(
						TEXT("T120 角色 TravelM 过小：%.6f m"),
						PresentationSample.TravelM
					)
				);
				AddCheck(
					FMath::Abs(PresentationSample.SpinAngleRad) >= T120MinTireSpinRad,
					FString::Printf(
						TEXT("T120 角色自转角过小：%.6f rad"),
						PresentationSample.SpinAngleRad
					)
				);
				StraightEndSpinRad = PresentationSample.SpinAngleRad;
				StraightEndSteerDeg = PresentationSample.SteerAngleDegrees;
			}
			const float TireRestRotationDiff = QuatAngleDegrees(
				TireActual.GetRotation(), TireRest.GetRotation());
			const float CaliperRestRotationDiff = QuatAngleDegrees(
				CaliperActual.GetRotation(), CaliperRest.GetRotation());
			AddCheck(
				TireRestRotationDiff >= T120MinTireRestRotationDiffDeg,
				FString::Printf(
					TEXT("T120 Tire 相对 rest 旋转变化过小：%.6f deg"),
					TireRestRotationDiff
				)
			);
			AddCheck(
				CaliperRestRotationDiff <= T120MaxCaliperStillSpinDeg,
				FString::Printf(
					TEXT("T120 Caliper 相对 rest 旋转变化过大：%.6f deg"),
					CaliperRestRotationDiff
				)
			);
			AddMetric(TEXT("t120_straight_tire_location_delta_cm"), TireLocationDelta);
			AddMetric(TEXT("t120_straight_caliper_location_delta_cm"), CaliperLocationDelta);
			AddMetric(TEXT("t120_straight_tire_caliper_position_diff_cm"), PositionDiff);
			AddMetric(TEXT("t120_straight_tire_rest_rotation_diff_deg"), TireRestRotationDiff);
			AddMetric(TEXT("t120_straight_caliper_rest_rotation_diff_deg"), CaliperRestRotationDiff);
			AddMetric(TEXT("t120_straight_spin_rad"), bPresentationOk ? PresentationSample.SpinAngleRad : 0.0);
			AddMetric(TEXT("t120_straight_travel_m"), bPresentationOk ? PresentationSample.TravelM : 0.0);

			FCirrovaPresentationSample ReverseSample;
			const bool bHasReverseSample = Component->TryGetPresentationSample(
				T120IndexTireReverse, ReverseSample);
			AddCheck(
				bHasReverseSample && ReverseSample.bValid && !ReverseSample.bInterpolated,
				TEXT("T120 TireReverse 样本未标记为原始视图")
			);
			if (bHasReverseSample && bRawOk)
			{
				AddCheck(
					FMath::IsNearlyEqual(ReverseSample.TimeSeconds, RawSample.SampleTimeSeconds, 1e-4f),
					TEXT("T120 TireReverse 样本时间与原始角色样本不一致")
				);
			}
			AddMetric(
				TEXT("t120_reverse_sample_interpolated"),
				(bHasReverseSample && ReverseSample.bInterpolated) ? 1.0 : 0.0
			);
			EvaluateReverseDirectionPair();
			EvaluateAudioGaugeAndSpeed(Component);

			if (IsValid(Actor) && IsValid(Chassis))
			{
				const double DisplacementM = FVector::Dist(
					Chassis->GetComponentLocation(), StraightStartLocation) / 100.0;
				AddCheck(
					Chassis->IsSimulatingPhysics(),
					TEXT("T120 直线驾驶阶段底盘未模拟物理")
				);
				AddCheck(
					DisplacementM >= T120MinStraightDisplacementM,
					FString::Printf(
						TEXT("T120 直线驾驶位移过小：%.6f m"),
						DisplacementM
					)
				);
				AddMetric(TEXT("t120_straight_displacement_m"), DisplacementM);
			}
		}

		void EvaluateSteerDrive(
			UCirrovaVehicleComponent* Component,
			UPrimitiveComponent* Chassis
		)
		{
			if (!IsValid(TireFL) || !IsValid(CaliperFL))
			{
				FailAndCleanup(TEXT("T120 转向阶段目标组件缺失"));
				return;
			}
			FCirrovaWheelRoleSample PresentationSample;
			const bool bPresentationOk =
				Component->ReadWheelRolePresentation(GroundHandle, PresentationSample)
					== ECirrovaRoleQueryResult::SampleValid;
			AddCheck(bPresentationOk, TEXT("T120 转向阶段表现角色样本无效"));

			CheckSampleAndWheelTransform(
				TEXT("tire_steer"),
				Component,
				Chassis,
				TireFL,
				MainBindings[T120IndexTire],
				T120IndexTire,
				TireRest,
				GroundHandle,
				false
			);
			CheckSampleAndWheelTransform(
				TEXT("caliper_steer"),
				Component,
				Chassis,
				CaliperFL,
				MainBindings[T120IndexCaliper],
				T120IndexCaliper,
				CaliperRest,
				GroundHandle,
				false
			);

			const FTransform TireActual = TireFL->GetRelativeTransform();
			const FTransform CaliperActual = CaliperFL->GetRelativeTransform();
			const double TireLocationDelta = FVector::Dist(
				TireActual.GetLocation(), TireRest.GetLocation());
			const double CaliperLocationDelta = FVector::Dist(
				CaliperActual.GetLocation(), CaliperRest.GetLocation());
			const double PositionDiff = FVector::Dist(
				TireActual.GetLocation(), CaliperActual.GetLocation());
			AddCheck(
				TireLocationDelta >= T120MinTravelDeltaCm
					&& CaliperLocationDelta >= T120MinTravelDeltaCm,
				TEXT("T120 转向阶段 Tire/Caliper 平移未保持 Travel 变化")
			);
			AddCheck(
				PositionDiff <= T120PositionMatchToleranceCm,
				FString::Printf(
					TEXT("T120 转向阶段 Tire 与 Caliper 位置差 %.6f cm"),
					PositionDiff
				)
			);
			if (bPresentationOk)
			{
				AddCheck(
					FMath::Abs(PresentationSample.SteerAngleDegrees) >= T120MinSteerAngleDeg,
					FString::Printf(
						TEXT("T120 转向角过小：%.6f deg"),
						PresentationSample.SteerAngleDegrees
					)
				);
				AddCheck(
					FMath::Abs(PresentationSample.SpinAngleRad) >= T120MinTireSpinRad,
					FString::Printf(
						TEXT("T120 转向阶段自转角过小：%.6f rad"),
						PresentationSample.SpinAngleRad
					)
				);
				AddCheck(
					FMath::Abs(PresentationSample.SpinAngleRad - StraightEndSpinRad)
						>= T120MinSpinAdvanceRad,
					FString::Printf(
						TEXT("T120 转向阶段自转角未继续推进：%.6f -> %.6f"),
						StraightEndSpinRad,
						PresentationSample.SpinAngleRad
					)
				);
			}
			const float CaliperRestRotationDiff = QuatAngleDegrees(
				CaliperActual.GetRotation(), CaliperRest.GetRotation());
			AddCheck(
				CaliperRestRotationDiff >= T120MinCaliperSteerRotationDeg,
				FString::Printf(
					TEXT("T120 Caliper 转向旋转过小：%.6f deg"),
					CaliperRestRotationDiff
				)
			);

			FCirrovaPresentationBinding TireNoSteer = MainBindings[T120IndexTire];
			TireNoSteer.bAnimateSteer = false;
			FTransform ExpectedTireNoSteer;
			const bool bTireNoSteerOk = ComputeExpectedWheelTransform(
				Component, Chassis, GroundHandle, TireNoSteer, TireRest, ExpectedTireNoSteer);
			AddCheck(bTireNoSteerOk, TEXT("T120 Tire 无转向期望变换计算失败"));
			if (bTireNoSteerOk)
			{
				const float SteerContributionDeg = QuatAngleDegrees(
					TireActual.GetRotation(), ExpectedTireNoSteer.GetRotation());
				AddCheck(
					SteerContributionDeg >= T120MinTireSteerAxisDiffDeg,
					FString::Printf(
						TEXT("T120 Tire 转向旋转未生效（差 %.6f deg）"),
						SteerContributionDeg
					)
				);
				AddMetric(TEXT("t120_tire_steer_contribution_deg"), SteerContributionDeg);
			}

			FCirrovaPresentationBinding CaliperNoSteer = MainBindings[T120IndexCaliper];
			CaliperNoSteer.bAnimateSteer = false;
			FTransform ExpectedCaliperNoSteer;
			const bool bCaliperNoSteerOk = ComputeExpectedWheelTransform(
				Component,
				Chassis,
				GroundHandle,
				CaliperNoSteer,
				CaliperRest,
				ExpectedCaliperNoSteer
			);
			AddCheck(bCaliperNoSteerOk, TEXT("T120 Caliper 无转向期望变换计算失败"));
			if (bCaliperNoSteerOk)
			{
				const float SteerContributionDeg = QuatAngleDegrees(
					CaliperActual.GetRotation(), ExpectedCaliperNoSteer.GetRotation());
				AddCheck(
					SteerContributionDeg >= T120MinCaliperSteerAxisDiffDeg,
					FString::Printf(
						TEXT("T120 Caliper 转向旋转未生效（差 %.6f deg）"),
						SteerContributionDeg
					)
				);
				AddMetric(TEXT("t120_caliper_steer_contribution_deg"), SteerContributionDeg);
			}

			FCirrovaPresentationBinding TireNoSpin = MainBindings[T120IndexTire];
			TireNoSpin.bAnimateSpin = false;
			FTransform ExpectedTireNoSpin;
			if (ComputeExpectedWheelTransform(
				Component, Chassis, GroundHandle, TireNoSpin, TireRest, ExpectedTireNoSpin))
			{
				AddMetric(
					TEXT("t120_tire_spin_contribution_deg"),
					QuatAngleDegrees(TireActual.GetRotation(), ExpectedTireNoSpin.GetRotation())
				);
			}

			AddMetric(TEXT("t120_steer_caliper_location_delta_cm"), CaliperLocationDelta);
			AddMetric(TEXT("t120_steer_tire_caliper_position_diff_cm"), PositionDiff);
			AddMetric(TEXT("t120_steer_caliper_rest_rotation_diff_deg"), CaliperRestRotationDiff);
			AddMetric(TEXT("t120_steer_spin_rad"), bPresentationOk ? PresentationSample.SpinAngleRad : 0.0);
			AddMetric(TEXT("t120_steer_angle_deg"), bPresentationOk ? PresentationSample.SteerAngleDegrees : 0.0);
			AddMetric(TEXT("t120_straight_end_spin_rad"), StraightEndSpinRad);
			AddMetric(TEXT("t120_straight_end_steer_deg"), StraightEndSteerDeg);
		}

		void RunDisableStart()
		{
			if (!IsValid(GroundComponent) || !IsValid(GroundChassis))
			{
				FailAndCleanup(TEXT("T120 禁用表现夹具缺失"));
				return;
			}
			AddCheck(
				GroundComponent->IsPresentationEnabled(),
				TEXT("T120 禁用前表现未处于启用状态")
			);
			DisabledRevisionBefore = GroundComponent->GetAppliedModuleRevision();
			DisabledTopologyBefore = GroundComponent->GetRoleTopologySnapshot();
			DisabledStartLocation = GroundChassis->GetComponentLocation();
			AddCheck(
				GroundChassis->IsSimulatingPhysics(),
				TEXT("T120 禁用表现前底盘未模拟物理")
			);
			GroundComponent->SetPresentationEnabled(false);
			AddCheck(
				!GroundComponent->IsPresentationEnabled(),
				TEXT("T120 SetPresentationEnabled(false) 未关闭表现")
			);
			CheckMainTargetsAtRest(TEXT("disable"));
			CheckDustVisibility(TEXT("disable"), true, true);
			CheckVisualBoxSuppressed(TEXT("disable"));
			AddCheck(
				GroundChassis->IsSimulatingPhysics(),
				TEXT("T120 禁用表现后底盘未模拟物理")
			);
			AddMetric(TEXT("t120_disable_enabled"), 0.0);
		}

		void EvaluateDisabledWait()
		{
			if (!IsValid(GroundComponent) || !IsValid(GroundChassis))
			{
				FailAndCleanup(TEXT("T120 禁用等待夹具缺失"));
				return;
			}
			const FVector CurrentLocation = GroundChassis->GetComponentLocation();
			const double DisplacementM = FVector::Dist(
				CurrentLocation, DisabledStartLocation) / 100.0;
			const FVector Velocity = GroundChassis->GetPhysicsLinearVelocity();
			const double SpeedMps = Velocity.Size() / 100.0;
			AddCheck(
				GroundChassis->IsSimulatingPhysics(),
				TEXT("T120 表现禁用期间底盘未模拟物理")
			);
			AddCheck(
				IsFiniteVector(Velocity) && SpeedMps >= T120MinDisabledSpeedMps,
				FString::Printf(
					TEXT("T120 表现禁用期间物理速度异常：%.6f m/s"),
					SpeedMps
				)
			);
			AddCheck(
				DisplacementM >= T120MinDisabledDisplacementM,
				FString::Printf(
					TEXT("T120 表现禁用期间物理位移过小：%.6f m"),
					DisplacementM
				)
			);
			AddCheck(
				GroundComponent->GetAppliedModuleRevision() == DisabledRevisionBefore,
				TEXT("T120 表现禁用期间模块修订变化")
			);
			AddCheck(
				TopologyEqual(GroundComponent->GetRoleTopologySnapshot(), DisabledTopologyBefore),
				TEXT("T120 表现禁用期间拓扑快照变化")
			);
			CheckMainTargetsAtRest(TEXT("disabled_wait"));
			CheckDustVisibility(TEXT("disabled_wait"), true, true);
			CheckVisualBoxSuppressed(TEXT("disabled_wait"));
			AddMetric(TEXT("t120_disabled_displacement_m"), DisplacementM);
			AddMetric(TEXT("t120_disabled_speed_mps"), SpeedMps);
		}

		void EvaluateReEnablePresentation()
		{
			if (!IsValid(GroundComponent) || !IsValid(TireFL) || !IsValid(CaliperFL))
			{
				AddCheck(false, TEXT("T120 重新启用表现夹具缺失"));
				return;
			}
			AddCheck(
				GroundComponent->IsPresentationEnabled(),
				TEXT("T120 重新启用后表现未启用")
			);
			FCirrovaWheelRoleSample RawSample;
			const bool bRawOk =
				GroundComponent->ReadWheelRoleRaw(GroundHandle, RawSample)
					== ECirrovaRoleQueryResult::SampleValid;
			AddCheck(
				bRawOk && RawSample.bInContact,
				TEXT("T120 重新启用表现时地面角色未接地")
			);
			CheckSampleAndWheelTransform(
				TEXT("reenable_tire"),
				GroundComponent,
				GroundChassis,
				TireFL,
				MainBindings[T120IndexTire],
				T120IndexTire,
				TireRest,
				GroundHandle,
				false
			);
			CheckSampleAndWheelTransform(
				TEXT("reenable_caliper"),
				GroundComponent,
				GroundChassis,
				CaliperFL,
				MainBindings[T120IndexCaliper],
				T120IndexCaliper,
				CaliperRest,
				GroundHandle,
				false
			);
			const double TireLocationDelta = FVector::Dist(
				TireFL->GetRelativeLocation(), TireRest.GetLocation());
			const double CaliperLocationDelta = FVector::Dist(
				CaliperFL->GetRelativeLocation(), CaliperRest.GetLocation());
			AddCheck(
				TireLocationDelta >= T120MinTravelDeltaCm
					&& CaliperLocationDelta >= T120MinTravelDeltaCm,
				TEXT("T120 重新启用表现后 Tire/Caliper 未恢复更新")
			);
			CheckDustVisibility(TEXT("reenable"), true, false);
			CheckVisualBoxSuppressed(TEXT("reenable"));
			AddMetric(TEXT("t120_reenable_tire_location_delta_cm"), TireLocationDelta);
			AddMetric(TEXT("t120_reenable_caliper_location_delta_cm"), CaliperLocationDelta);
			AddMetric(TEXT("t120_reenable_enabled"), 1.0);
		}

		void EvaluateClearedState(const TCHAR* Label)
		{
			AddCheck(
				GroundComponent->GetPresentationBindingCount() == 0,
				FString::Printf(TEXT("T120[%s] 绑定数量非零"), Label)
			);
			CheckMainTargetsAtRest(Label);
			CheckDustVisibility(Label, true, true);
			CheckVisualBoxSuppressed(Label);
			AddCheck(
				GroundChassis->IsSimulatingPhysics(),
				FString::Printf(TEXT("T120[%s] 底盘未模拟物理"), Label)
			);
		}

		void RunTempPrimeSetup(ACirrovaTestDefinitionActorA* Actor)
		{
			if (!IsValid(Actor) || !IsValid(GroundComponent)
				|| !IsValid(TempDestroyTarget) || !IsValid(CaliperFL))
			{
				FailAndCleanup(TEXT("T120 临时目标绑定准备夹具缺失"));
				return;
			}
			Actor->SetInputs(T120TempThrottle, T120TempSteer, 0.0f, T120DriveGear);
			Actor->KeepAwake();
			TempBindings.Reset();
			TempBindings.Add(CirrovaPresentation::MakeWheelTireBinding(
				T120RoleFrontLeft, TempDestroyTarget, T120BindingTempDestroy));
			TempBindings.Add(CirrovaPresentation::MakeWheelCaliperBinding(
				T120RoleFrontLeft, CaliperFL, T120BindingCaliper));
			GroundComponent->SetPresentationBindings(TempBindings);
			AddCheck(
				GroundComponent->GetPresentationBindingCount() == T120TempBindingCount
					&& TempBindings.Num() == T120TempBindingCount,
				TEXT("T120 临时目标绑定数量不为 2")
			);
			AddCheck(
				CountPresentationErrors(GroundComponent->ValidatePresentationBindings()) == 0,
				TEXT("T120 临时目标绑定 Validate 出现 Error")
			);
			AddCheck(
				CountPresentationErrors(GroundComponent->GetPresentationDiagnostics()) == 0,
				TEXT("T120 临时目标绑定计划出现 Error")
			);
		}

		void EvaluateTempPrime()
		{
			CheckSampleAndWheelTransform(
				TEXT("temp_target_prime"),
				GroundComponent,
				GroundChassis,
				TempDestroyTarget,
				TempBindings[T120TempIndexTarget],
				T120TempIndexTarget,
				TempDestroyRest,
				GroundHandle,
				false
			);
			CheckSampleAndWheelTransform(
				TEXT("temp_caliper_prime"),
				GroundComponent,
				GroundChassis,
				CaliperFL,
				TempBindings[T120TempIndexCaliper],
				T120TempIndexCaliper,
				CaliperRest,
				GroundHandle,
				false
			);
			FCirrovaPresentationSample PreSample;
			const bool bPreSample = GroundComponent->TryGetPresentationSample(
				T120TempIndexCaliper, PreSample);
			AddCheck(
				bPreSample && PreSample.bValid,
				TEXT("T120 目标销毁前 Caliper 样本无效")
			);
			CaliperPreDestroyRotation = IsValid(CaliperFL)
				? CaliperFL->GetRelativeTransform().GetRotation()
				: FQuat::Identity;
			CaliperPreDestroySampleTime = bPreSample ? PreSample.TimeSeconds : 0.0f;
			if (IsValid(TempDestroyTarget))
			{
				TempDestroyWeak = TempDestroyTarget;
				TempDestroyTarget->DestroyComponent();
				TempDestroyTarget = nullptr;
			}
		}

		void EvaluateTempObserve()
		{
			const bool bDestroyed = TempDestroyWeak.Get() == nullptr
				|| !IsValid(TempDestroyWeak.Get());
			AddCheck(bDestroyed, TEXT("T120 临时场景目标未销毁"));
			const TArray<FCirrovaPresentationDiagnostic> Stored =
				GroundComponent->GetPresentationDiagnostics();
			const bool bDestroyedWarning = HasPresentationDiagnostic(
				Stored,
				T120CodeTargetDestroyed,
				ECirrovaPresentationDiagnosticSeverity::Warning,
				T120TempIndexTarget
			);
			AddCheck(
				bDestroyedWarning,
				TEXT("T120 目标销毁后缺少 Presentation.TargetDestroyed Warning")
			);
			AddCheck(
				CountPresentationErrors(Stored) == 0,
				FString::Printf(
					TEXT("T120 目标销毁后出现 %d 条 Error 诊断"),
					CountPresentationErrors(Stored)
				)
			);
			AddMetric(TEXT("t120_target_destroyed_warning"), bDestroyedWarning ? 1.0 : 0.0);
			AddMetric(TEXT("t120_target_destroyed_error_count"), CountPresentationErrors(Stored));

			FCirrovaPresentationSample CaliperSample;
			const bool bCaliperSample = GroundComponent->TryGetPresentationSample(
				T120TempIndexCaliper, CaliperSample);
			AddCheck(
				bCaliperSample && CaliperSample.bValid,
				TEXT("T120 目标销毁后 Caliper 样本无效")
			);
			if (bCaliperSample && IsValid(CaliperFL))
			{
				const float RotationDelta = QuatAngleDegrees(
					CaliperFL->GetRelativeTransform().GetRotation(), CaliperPreDestroyRotation);
				AddCheck(
					RotationDelta >= T120MinCaliperDestroyDeltaDeg,
					FString::Printf(
						TEXT("T120 目标销毁后 Caliper 未继续更新（旋转变化 %.6f deg）"),
						RotationDelta
					)
				);
				AddCheck(
					CaliperSample.TimeSeconds > CaliperPreDestroySampleTime,
					TEXT("T120 目标销毁后 Caliper 样本时间未推进")
				);
				AddMetric(TEXT("t120_caliper_destroy_rotation_delta_deg"), RotationDelta);
				AddMetric(
					TEXT("t120_caliper_destroy_time_delta_s"),
					CaliperSample.TimeSeconds - CaliperPreDestroySampleTime
				);
				CheckSampleAndWheelTransform(
					TEXT("temp_caliper_after_destroy"),
					GroundComponent,
					GroundChassis,
					CaliperFL,
					TempBindings[T120TempIndexCaliper],
					T120TempIndexCaliper,
					CaliperRest,
					GroundHandle,
					false
				);
			}
		}

		void RunReplacePrimeSetup(ACirrovaTestDefinitionActorA* Actor)
		{
			if (!IsValid(Actor) || !IsValid(GroundComponent)
				|| !IsValid(TireFL) || !IsValid(CaliperFL))
			{
				FailAndCleanup(TEXT("T120 替换绑定准备夹具缺失"));
				return;
			}
			Actor->SetInputs(T120ReplaceThrottle, 0.0f, 0.0f, T120DriveGear);
			Actor->KeepAwake();
			ReplaceBindings.Reset();
			ReplaceBindings.Add(CirrovaPresentation::MakeWheelTireBinding(
				T120RoleFrontLeft, TireFL, T120BindingTire));
			ReplaceBindings.Add(CirrovaPresentation::MakeWheelCaliperBinding(
				T120RoleFrontLeft, CaliperFL, T120BindingCaliper));
			GroundComponent->SetPresentationBindings(ReplaceBindings);
			AddCheck(
				GroundComponent->GetPresentationBindingCount() == ReplaceBindings.Num()
					&& ReplaceBindings.Num() == 2,
				TEXT("T120 替换绑定准备数量不为 2")
			);
			AddCheck(
				CountPresentationErrors(GroundComponent->ValidatePresentationBindings()) == 0
					&& CountPresentationErrors(GroundComponent->GetPresentationDiagnostics()) == 0,
				TEXT("T120 替换绑定准备出现 Error 诊断")
			);
		}

		void EvaluateReplacePrime()
		{
			if (!IsValid(TireFL) || !IsValid(CaliperFL))
			{
				FailAndCleanup(TEXT("T120 替换绑定评估目标缺失"));
				return;
			}
			CheckSampleAndWheelTransform(
				TEXT("replace_tire_before"),
				GroundComponent,
				GroundChassis,
				TireFL,
				ReplaceBindings[0],
				0,
				TireRest,
				GroundHandle,
				false
			);
			CheckSampleAndWheelTransform(
				TEXT("replace_caliper_before"),
				GroundComponent,
				GroundChassis,
				CaliperFL,
				ReplaceBindings[1],
				1,
				CaliperRest,
				GroundHandle,
				false
			);
			const double TireLocationDelta = FVector::Dist(
				TireFL->GetRelativeLocation(), TireRest.GetLocation());
			AddCheck(
				TireLocationDelta >= T120MinTravelDeltaCm,
				TEXT("T120 替换绑定前 Tire 未处于更新状态")
			);

			const FCirrovaPresentationBinding CaliperOnly =
				CirrovaPresentation::MakeWheelCaliperBinding(
					T120RoleFrontLeft, CaliperFL, T120BindingCaliper);
			GroundComponent->SetPresentationBindings({ CaliperOnly });
			AddCheck(
				GroundComponent->GetPresentationBindingCount() == 1,
				TEXT("T120 替换为单绑定后数量不为 1")
			);
			CheckTargetAtRest(TEXT("replace_tire_dropped"), TireFL, TireRest);
			AddCheck(
				CountPresentationErrors(GroundComponent->ValidatePresentationBindings()) == 0,
				TEXT("T120 替换为单绑定后 Validate 出现 Error")
			);
			FCirrovaPresentationSample CaliperAfter;
			AddCheck(
				GroundComponent->TryGetPresentationSample(0, CaliperAfter)
					&& CaliperAfter.bValid,
				TEXT("T120 替换为单绑定后 Caliper 样本无效")
			);

			GroundComponent->SetPresentationBindings({ CaliperOnly });
			AddCheck(
				GroundComponent->GetPresentationBindingCount() == 1,
				TEXT("T120 重复 SetPresentationBindings 后绑定数量不为 1")
			);
			const TArray<FCirrovaPresentationDiagnostic> RepeatValidated =
				GroundComponent->ValidatePresentationBindings();
			const TArray<FCirrovaPresentationDiagnostic> RepeatStored =
				GroundComponent->GetPresentationDiagnostics();
			AddCheck(
				CountPresentationErrors(RepeatValidated) == 0
					&& CountPresentationErrors(RepeatStored) == 0,
				TEXT("T120 重复设置相同绑定出现 Error 诊断")
			);
			AddCheck(
				!HasPresentationDiagnostic(
					RepeatValidated,
					T120CodeDuplicateWriter,
					ECirrovaPresentationDiagnosticSeverity::Error
				)
					&& !HasPresentationDiagnostic(
						RepeatStored,
						T120CodeDuplicateWriter,
						ECirrovaPresentationDiagnosticSeverity::Error
					),
				TEXT("T120 重复设置相同绑定产生 DuplicateWriter")
			);
			CheckTargetAtRest(TEXT("replace_repeat_tire"), TireFL, TireRest);
			FCirrovaPresentationSample RepeatSample;
			AddCheck(
				GroundComponent->TryGetPresentationSample(0, RepeatSample)
					&& RepeatSample.bValid,
				TEXT("T120 重复设置相同绑定后 Caliper 样本无效")
			);
			CheckSampleAndWheelTransform(
				TEXT("replace_caliper_repeat"),
				GroundComponent,
				GroundChassis,
				CaliperFL,
				CaliperOnly,
				0,
				CaliperRest,
				GroundHandle,
				false
			);
			const double CaliperLocationDelta = FVector::Dist(
				CaliperFL->GetRelativeLocation(), CaliperRest.GetLocation());
			AddCheck(
				CaliperLocationDelta >= T120MinTravelDeltaCm,
				TEXT("T120 重复设置相同绑定后 Caliper 被错误恢复 rest")
			);
			AddMetric(
				TEXT("t120_replace_repeat_binding_count"),
				static_cast<double>(GroundComponent->GetPresentationBindingCount())
			);
			AddMetric(
				TEXT("t120_replace_repeat_error_count"),
				CountPresentationErrors(RepeatValidated) + CountPresentationErrors(RepeatStored)
			);
			AddMetric(TEXT("t120_replace_caliper_location_delta_cm"), CaliperLocationDelta);
		}

		void EvaluateReplaceObserveAndFinish()
		{
			if (!IsValid(GroundComponent) || !IsValid(TireFL) || !IsValid(CaliperFL)
				|| !IsValid(DustFL) || !IsValid(DustInvertedFL) || !IsValid(VisualBox))
			{
				FailAndCleanup(TEXT("T120 最终阶段夹具缺失"));
				return;
			}
			const TArray<FCirrovaPresentationDiagnostic> FinalValidated =
				GroundComponent->ValidatePresentationBindings();
			const TArray<FCirrovaPresentationDiagnostic> FinalStored =
				GroundComponent->GetPresentationDiagnostics();
			AddCheck(
				CountPresentationErrors(FinalValidated) == 0
					&& CountPresentationErrors(FinalStored) == 0,
				TEXT("T120 最终观察阶段出现 Error 诊断")
			);
			AddCheck(
				!HasPresentationDiagnostic(
					FinalValidated,
					T120CodeDuplicateWriter,
					ECirrovaPresentationDiagnosticSeverity::Error
				),
				TEXT("T120 最终观察阶段 Validate 出现 DuplicateWriter")
			);
			AddCheck(
				GroundComponent->GetPresentationBindingCount() == 1,
				TEXT("T120 最终观察阶段绑定数量不为 1")
			);
			CheckTargetAtRest(TEXT("replace_observe_tire"), TireFL, TireRest);
			const FCirrovaPresentationBinding CaliperOnly =
				CirrovaPresentation::MakeWheelCaliperBinding(
					T120RoleFrontLeft, CaliperFL, T120BindingCaliper);
			CheckSampleAndWheelTransform(
				TEXT("replace_caliper_final"),
				GroundComponent,
				GroundChassis,
				CaliperFL,
				CaliperOnly,
				0,
				CaliperRest,
				GroundHandle,
				false
			);
			const double CaliperLocationDelta = FVector::Dist(
				CaliperFL->GetRelativeLocation(), CaliperRest.GetLocation());
			AddCheck(
				CaliperLocationDelta >= T120MinTravelDeltaCm,
				TEXT("T120 最终观察阶段 Caliper 未保持更新")
			);

			GroundComponent->ClearPresentationBindings();
			AddCheck(
				GroundComponent->GetPresentationBindingCount() == 0,
				TEXT("T120 最终清理后绑定数量非零")
			);
			CheckTargetAtRest(TEXT("replace_final_tire"), TireFL, TireRest);
			CheckTargetAtRest(TEXT("replace_final_caliper"), CaliperFL, CaliperRest);
			CheckDustVisibility(TEXT("replace_final"), true, true);
			CheckVisualBoxSuppressed(TEXT("replace_final"));
			AddCheck(
				GroundChassis->IsSimulatingPhysics(),
				TEXT("T120 最终清理后底盘未模拟物理")
			);

			GroundComponent->SetVisualBindings({});
			AddCheck(
				GroundComponent->GetVisualBindings().Num() == 0,
				TEXT("T120 最终清理旧视觉绑定失败")
			);
			AddCheck(
				VisualBox->GetCollisionEnabled() == ECollisionEnabled::QueryAndPhysics,
				FString::Printf(
					TEXT("T120 清理旧视觉绑定后 VisualBox 碰撞模式 %d != QueryAndPhysics"),
					static_cast<int32>(VisualBox->GetCollisionEnabled())
				)
			);
			bool bResponsesRestored = true;
			for (int32 Channel = 0; Channel < static_cast<int32>(ECC_MAX) - 1; ++Channel)
			{
				const ECollisionChannel CollisionChannel = static_cast<ECollisionChannel>(Channel);
				if (VisualBox->GetCollisionResponseToChannel(CollisionChannel)
					!= VisualBoxOriginalResponses.GetResponse(CollisionChannel))
				{
					bResponsesRestored = false;
					break;
				}
			}
			AddCheck(
				bResponsesRestored,
				TEXT("T120 清理旧视觉绑定后 VisualBox 响应未恢复原始值")
			);
			AddMetric(
				TEXT("t120_legacy_restored"),
				(VisualBox->GetCollisionEnabled() == ECollisionEnabled::QueryAndPhysics
					&& bResponsesRestored) ? 1.0 : 0.0
			);
			AddMetric(
				TEXT("t120_final_binding_count"),
				static_cast<double>(GroundComponent->GetPresentationBindingCount())
			);
			AddMetric(
				TEXT("t120_final_diagnostics_error_count"),
				CountPresentationErrors(FinalValidated) + CountPresentationErrors(FinalStored)
			);

			Phase = EPhase::Finished;
			CompleteAndCleanup(TEXT("T120 表现绑定校验、车轮/接触/声音/仪表与生命周期隔离通过"));
		}

		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<AActor> GroundActorRef;
		TWeakObjectPtr<AActor> AirActorRef;

		UCirrovaVehicleComponent* GroundComponent = nullptr;
		UCirrovaVehicleComponent* AirComponent = nullptr;
		UPrimitiveComponent* GroundChassis = nullptr;
		UPrimitiveComponent* AirChassis = nullptr;

		USceneComponent* TireFL = nullptr;
		USceneComponent* CaliperFL = nullptr;
		USceneComponent* DustFL = nullptr;
		USceneComponent* DustInvertedFL = nullptr;
		USceneComponent* TireReverseFL = nullptr;
		USceneComponent* TempDestroyTarget = nullptr;
		USceneComponent* DiagSceneA = nullptr;
		USceneComponent* DiagSceneB = nullptr;
		USceneComponent* DiagDupTarget = nullptr;
		USceneComponent* DiagDust = nullptr;
		UBoxComponent* VisualBox = nullptr;
		FCollisionResponseContainer VisualBoxOriginalResponses{};
		UAudioComponent* AudioTarget = nullptr;
		UAudioComponent* DiagAudioTarget = nullptr;
		UCirrovaTestPresentationTarget* GaugeTarget = nullptr;
		TStrongObjectPtr<UCirrovaTestPresentationTarget> GaugeTargetHolder;
		USceneComponent* AirDust = nullptr;

		FTransform TireRest = FTransform::Identity;
		FTransform CaliperRest = FTransform::Identity;
		FTransform DustRest = FTransform::Identity;
		FTransform DustInvertedRest = FTransform::Identity;
		FTransform TireReverseRest = FTransform::Identity;
		FTransform TempDestroyRest = FTransform::Identity;
		FTransform DiagSceneARest = FTransform::Identity;
		FTransform DiagSceneBRest = FTransform::Identity;
		FTransform DiagDupRest = FTransform::Identity;
		FTransform DiagDustRest = FTransform::Identity;
		FTransform AirDustRest = FTransform::Identity;
		FTransform TireReverseComponentOffset = FTransform::Identity;
		FVector TireReverseAnimationOffset = FVector::ZeroVector;

		FCirrovaRoleHandle GroundHandle;
		FCirrovaRoleHandle AirHandle;
		bool bDefinitionFallbackChecked = false;
		bool bHandlesResolved = false;
		TArray<FCirrovaPresentationBinding> MainBindings;
		TArray<FCirrovaPresentationBinding> TempBindings;
		TArray<FCirrovaPresentationBinding> ReplaceBindings;

		EPhase Phase = EPhase::WaitLayout;
		float PhaseStartElapsed = 0.0f;
		int32 ContactReadyFrames = 0;
		TWeakObjectPtr<USceneComponent> TempDestroyWeak;
		TArray<FDriveSnapshot> ReverseSnapshots;

		float IdleEngineRpm = 0.0f;
		float IdleAudioRpmValue = 0.0f;
		float IdleGaugeRpmValue = 0.0f;
		float StraightEndSpinRad = 0.0f;
		float StraightEndSteerDeg = 0.0f;
		FVector StraightStartLocation = FVector::ZeroVector;
		FQuat CaliperPreDestroyRotation = FQuat::Identity;
		float CaliperPreDestroySampleTime = 0.0f;
		int64 DisabledRevisionBefore = 0;
		FCirrovaRoleTopologySnapshot DisabledTopologyBefore;
		FVector DisabledStartLocation = FVector::ZeroVector;
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreatePresentationScenario(const FString& Name)
{
	if (Name == TEXT("T120")) { return MakeUnique<FT120PresentationScenario>(); }
	return nullptr;
}
