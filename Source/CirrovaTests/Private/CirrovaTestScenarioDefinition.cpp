#include "CirrovaTestScenarios.h"

#include "CirrovaControlGraph.h"
#include "CirrovaModuleGraphDocument.h"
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

	constexpr float T117LayoutTimeoutSeconds = 5.0f;
	constexpr float T117SampleWaitTimeoutSeconds = 4.0f;
	constexpr float T117MotionSeconds = 0.6f;
	constexpr float T117MountToleranceCm = 0.05f;
	constexpr float T117TravelTolerance = 1e-3f;
	constexpr float T117MinDisplacementM = 0.05f;
	constexpr float T117MinSpeedMps = 0.05f;

	const FName RoleFrontLeft(TEXT("FrontLeft"));
	const FName RoleFrontRight(TEXT("FrontRight"));
	const FName RoleRearLeft(TEXT("RearLeft"));
	const FName RoleRearRight(TEXT("RearRight"));
	const FName MountSourceAFLName(TEXT("MountComponentAFL"));
	const FName MountSourceBFLName(TEXT("MountComponentBFL"));
	const FName T117DuplicateSocketName(TEXT("DupMountSocket"));
	const FName T117ControlChannel(TEXT("T117Control"));
	constexpr int64 T117ControlOutputStableId = 12;

	constexpr int32 T117OldStableIdBase = 17;

	FString RoleQueryResultText(const ECirrovaRoleQueryResult Result)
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

	int32 CountDefinitionErrors(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
	{
		int32 Count = 0;
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Error) { ++Count; }
		}
		return Count;
	}

	bool HasDefinitionDiagnostic(
		const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics,
		const FName Code,
		const FName RoleName = NAME_None,
		FString* OutActual = nullptr,
		FName* OutFieldName = nullptr,
		const ECirrovaRoleProviderKind* RequiredProviderKind = nullptr
	)
	{
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Severity != ECirrovaDefinitionDiagnosticSeverity::Error) { continue; }
			if (Diagnostic.Code != Code) { continue; }
			if (!RoleName.IsNone() && Diagnostic.RoleName != RoleName) { continue; }
			if (RequiredProviderKind && Diagnostic.ProviderKind != *RequiredProviderKind) { continue; }
			if (OutActual) { *OutActual = Diagnostic.Actual; }
			if (OutFieldName) { *OutFieldName = Diagnostic.FieldName; }
			return true;
		}
		return false;
	}

	bool HasRoleDiagnosticCode(
		const TArray<FCirrovaRoleDiagnostic>& Diagnostics,
		const FName Code
	)
	{
		for (const FCirrovaRoleDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Code == Code) { return true; }
		}
		return false;
	}

	int32 CountRoleErrors(const TArray<FCirrovaRoleDiagnostic>& Diagnostics)
	{
		int32 Count = 0;
		for (const FCirrovaRoleDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Severity == ECirrovaRoleDiagnosticSeverity::Error) { ++Count; }
		}
		return Count;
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

	bool TopologyEqual(
		const FCirrovaRoleTopologySnapshot& Left,
		const FCirrovaRoleTopologySnapshot& Right
	)
	{
		return Left.GraphEdgeCount == Right.GraphEdgeCount
			&& Left.GraphPortCount == Right.GraphPortCount
			&& Left.RotationalIslandCount == Right.RotationalIslandCount;
	}

	int32 FindWheelConfigIndexByStableId(
		const TArray<FCirrovaWheelConfig>& Configs,
		const int64 StableId
	)
	{
		for (int32 Index = 0; Index < Configs.Num(); ++Index)
		{
			const int64 EffectiveId = Configs[Index].StableId >= 0
				? static_cast<int64>(Configs[Index].StableId)
				: static_cast<int64>(Index);
			if (EffectiveId == StableId) { return Index; }
		}
		return INDEX_NONE;
	}

	bool WheelConfigsExactEqual(
		const TArray<FCirrovaWheelConfig>& Left,
		const TArray<FCirrovaWheelConfig>& Right
	)
	{
		if (Left.Num() != Right.Num()) { return false; }
		for (int32 Index = 0; Index < Left.Num(); ++Index)
		{
			const FCirrovaWheelConfig& A = Left[Index];
			const FCirrovaWheelConfig& B = Right[Index];
			if (A.StableId != B.StableId) { return false; }
			if (A.MountLocation != B.MountLocation) { return false; }
			if (A.bSteerable != B.bSteerable) { return false; }
			if (A.Radius != B.Radius) { return false; }
			if (A.WheelWidth != B.WheelWidth) { return false; }
			if (A.SuspensionStiffness != B.SuspensionStiffness) { return false; }
			if (A.SuspensionDamping != B.SuspensionDamping) { return false; }
			if (A.CompressionDamping != B.CompressionDamping) { return false; }
			if (A.ReboundDamping != B.ReboundDamping) { return false; }
			if (A.SuspensionPreload != B.SuspensionPreload) { return false; }
			if (A.SuspensionRestLength != B.SuspensionRestLength) { return false; }
			if (A.SuspensionMinLength != B.SuspensionMinLength) { return false; }
			if (A.SuspensionMaxLength != B.SuspensionMaxLength) { return false; }
			if (A.SuspensionPreloadLengthM != B.SuspensionPreloadLengthM) { return false; }
			if (A.BumpStopStiffness != B.BumpStopStiffness) { return false; }
			if (A.BumpStopStart != B.BumpStopStart) { return false; }
			if (A.SpringMode != B.SpringMode) { return false; }
			if (A.SuspensionFrequencyHz != B.SuspensionFrequencyHz) { return false; }
			if (A.SuspensionDampingRatio != B.SuspensionDampingRatio) { return false; }
			if (A.SuspensionStiffnessPerMass != B.SuspensionStiffnessPerMass) { return false; }
			if (A.SuspensionDampingPerMass != B.SuspensionDampingPerMass) { return false; }
			if (A.WheelAngularDamping != B.WheelAngularDamping) { return false; }
			if (A.AxleIndex != B.AxleIndex) { return false; }
		}
		return true;
	}

	bool RoleDeclarationsEqual(
		const TArray<FCirrovaRoleDeclaration>& Left,
		const TArray<FCirrovaRoleDeclaration>& Right
	)
	{
		if (Left.Num() != Right.Num()) { return false; }
		for (int32 Index = 0; Index < Left.Num(); ++Index)
		{
			if (Left[Index].RoleName != Right[Index].RoleName) { return false; }
			if (Left[Index].Type != Right[Index].Type) { return false; }
		}
		return true;
	}

	bool RoleProviderBindingsEqual(
		const TArray<FCirrovaRoleProviderBinding>& Left,
		const TArray<FCirrovaRoleProviderBinding>& Right
	)
	{
		if (Left.Num() != Right.Num()) { return false; }
		for (int32 Index = 0; Index < Left.Num(); ++Index)
		{
			if (Left[Index].RoleName != Right[Index].RoleName) { return false; }
			if (Left[Index].ProviderKind != Right[Index].ProviderKind) { return false; }
			if (Left[Index].StableId != Right[Index].StableId) { return false; }
		}
		return true;
	}

	bool RoleMountBindingRolesEqual(
		const TArray<FCirrovaRoleMountBinding>& Left,
		const TArray<FCirrovaRoleMountBinding>& Right
	)
	{
		if (Left.Num() != Right.Num()) { return false; }
		for (int32 Index = 0; Index < Left.Num(); ++Index)
		{
			if (Left[Index].RoleName != Right[Index].RoleName) { return false; }
			if (Left[Index].SourceKind != Right[Index].SourceKind) { return false; }
			if (Left[Index].Space != Right[Index].Space) { return false; }
			if (Left[Index].SocketName != Right[Index].SocketName) { return false; }
			if (Left[Index].LocalTransform.GetLocation() != Right[Index].LocalTransform.GetLocation())
			{
				return false;
			}
			if (Left[Index].SourceComponent != Right[Index].SourceComponent) { return false; }
		}
		return true;
	}

	bool IsFiniteVector(const FVector& Value)
	{
		return FMath::IsFinite(Value.X)
			&& FMath::IsFinite(Value.Y)
			&& FMath::IsFinite(Value.Z);
	}

	FCirrovaControlGraphDocument MakeMinimalControlGraphDocument()
	{
		FCirrovaControlGraphDocument Document;
		Document.SchemaVersion = CirrovaControlGraph::SchemaVersion;

		FCirrovaControlGraphNode& Constant = Document.Nodes.AddDefaulted_GetRef();
		Constant.StableId = 11;
		Constant.Type = CirrovaControlGraph::TypeConstant;
		Constant.Operation = FName(TEXT("Value"));
		Constant.Parameters.Add(FName(TEXT("Value")), 1.0f);

		FCirrovaControlGraphNode& Output = Document.Nodes.AddDefaulted_GetRef();
		Output.StableId = T117ControlOutputStableId;
		Output.Type = CirrovaControlGraph::TypeOutput;
		Output.Operation = FName(TEXT("Channel"));
		Output.Channel = T117ControlChannel;

		FCirrovaControlGraphEdge& Edge = Document.Edges.AddDefaulted_GetRef();
		Edge.StableId = 101;
		Edge.SourceNode = 11;
		Edge.SourcePort = CirrovaControlGraph::PortOut;
		Edge.TargetNode = T117ControlOutputStableId;
		Edge.TargetPort = CirrovaControlGraph::PortA;
		return Document;
	}

#pragma endregion

#pragma region T117 定义契约自动化测试

	class FT117DefinitionContractScenario final : public FCirrovaTestScenario
	{
	public:
		FT117DefinitionContractScenario()
			: FCirrovaTestScenario(TEXT("T117"), 30.0f)
		{
		}

		~FT117DefinitionContractScenario() override
		{
			DestroyOwnedActors();
		}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				FailAndCleanup(TEXT("T117 缺少测试世界"));
				return;
			}

			Definition = TStrongObjectPtr<UCirrovaVehicleDefinition>(
				CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage())
			);
			if (!Definition.IsValid())
			{
				FailAndCleanup(TEXT("T117 默认定义资产创建失败"));
				return;
			}

			GroundTransform = Harness.MakeFlatGround(Harness.GetTestOrigin(), 500.0f);
			if (!Harness.SpawnGround(GroundTransform))
			{
				FailAndCleanup(TEXT("T117 地面创建失败"));
				return;
			}
			ExtraSpawnTransform = Harness.MakeVehicleOnGround(GroundTransform, 0.02f, 0.0f, 20.0f);

			FCirrovaTestDefinitionActorSetup Setup;
			Setup.MountRelativeLocations.Add(MountSourceAFLName, FVector(155.0f, -82.0f, 3.0f));
			Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (int32 Index = 0; Index < Vehicle.WheelConfigs.Num() && Index < 4; ++Index)
				{
					Vehicle.WheelConfigs[Index].StableId = T117OldStableIdBase + Index;
				}
				Vehicle.RoleDeclarations.Reset();
				FCirrovaRoleDeclaration Declaration;
				Declaration.RoleName = RoleFrontLeft;
				Declaration.Type = ECirrovaRoleType::Wheel;
				Vehicle.RoleDeclarations.Add(Declaration);

				Vehicle.RoleProviderBindings.Reset();
				FCirrovaRoleProviderBinding Binding;
				Binding.RoleName = RoleFrontLeft;
				Binding.ProviderKind = ECirrovaRoleProviderKind::Wheel;
				Binding.StableId = T117OldStableIdBase;
				Vehicle.RoleProviderBindings.Add(Binding);
			};

			const FTransform VehicleTransform = Harness.MakeVehicleOnGround(GroundTransform, 0.02f);
			ACirrovaTestDefinitionActorA* Actor = World->SpawnActorDeferred<ACirrovaTestDefinitionActorA>(
				ACirrovaTestDefinitionActorA::StaticClass(),
				VehicleTransform,
				nullptr,
				nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn
			);
			if (!Actor)
			{
				FailAndCleanup(TEXT("T117 定义夹具 Actor 创建失败"));
				return;
			}
			Actor->Configure(Setup);
			Actor->FinishSpawning(VehicleTransform);
			OwnedActor = Actor;

			UCirrovaVehicleComponent* Component = Actor->GetVehicleComponent();
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T117 夹具组件缺失"));
				return;
			}

			Component->RoleMountBindings.Reset();
			Component->RoleMountBindings.Add(
				CirrovaTestDefinition::MakeExplicitMountBinding(RoleFrontLeft, FVector(150.0f, -85.0f, 2.0f))
			);
			Component->RoleMountBindings.Add(
				CirrovaTestDefinition::MakeExplicitMountBinding(RoleFrontRight, FVector(150.0f, 85.0f, 2.0f))
			);
			Component->RoleMountBindings.Add(
				CirrovaTestDefinition::MakeExplicitMountBinding(RoleRearLeft, FVector(-150.0f, -85.0f, 2.0f))
			);
			Component->RoleMountBindings.Add(
				CirrovaTestDefinition::MakeExplicitMountBinding(RoleRearRight, FVector(-150.0f, 85.0f, 2.0f))
			);
			OriginalMountBindings = Component->RoleMountBindings;
			OriginalLegacyDeclarations = Component->RoleDeclarations;
			OriginalLegacyProviderBindings = Component->RoleProviderBindings;

			Phase = EPhase::Initializing;
			PhaseStartElapsed = Elapsed;
		}

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (Phase == EPhase::Finished) { return; }

			ACirrovaTestDefinitionActorA* Actor = GetActor();
			UCirrovaVehicleComponent* Component = GetComponent();
			if (!IsValid(Actor) || !IsValid(Component))
			{
				FailAndCleanup(TEXT("T117 测试夹具 Actor 或组件丢失"));
				return;
			}

			const float PhaseTime = Elapsed - PhaseStartElapsed;
			switch (Phase)
			{
			case EPhase::Initializing:
			{
				if (Component->GetWheelStableId(0) == -1)
				{
					if (PhaseTime > T117LayoutTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T117 初始物理布局未就绪"));
					}
					return;
				}

				AddCheck(Component->WheelConfigs.Num() == 4, FString::Printf(
					TEXT("T117 旧配置轮数量 %d != 4"),
					Component->WheelConfigs.Num()
				));
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					AddCheck(
						Component->GetWheelStableId(WheelIndex) == T117OldStableIdBase + WheelIndex,
						FString::Printf(
							TEXT("T117 旧配置槽位 %d 稳定标识 %d != %d"),
							WheelIndex,
							Component->GetWheelStableId(WheelIndex),
							T117OldStableIdBase + WheelIndex
						)
					);
				}

				if (USceneComponent* Source = Actor->GetMountComponent(MountSourceAFLName))
				{
					if (USceneComponent* Root = Actor->GetRootComponent())
					{
						FrontLeftComponentLocalExpected = Root->GetComponentTransform().InverseTransformPosition(
							Source->GetComponentTransform().GetLocation()
						);
						bHaveFrontLeftComponentLocal = true;
						AddCheck(
							FVector::Dist(FrontLeftComponentLocalExpected, FVector(155.0f, -82.0f, 3.0f))
								<= T117MountToleranceCm,
							FString::Printf(
								TEXT("T117 组件安装源世界转局部结果 (%s) 偏离预期 (155, -82, 3)"),
								*FrontLeftComponentLocalExpected.ToString()
							)
						);
					}
				}
				if (!bHaveFrontLeftComponentLocal)
				{
					FailAndCleanup(TEXT("T117 无法读取 MountComponentAFL 世界位姿"));
					return;
				}

				const TArray<FCirrovaWheelConfig> LegacyWheelConfigsBefore = Component->WheelConfigs;
				RunStaticValidationChecks();
				if (IsFinished()) { return; }
				RunMountValidationChecks();
				if (IsFinished()) { return; }
				AddCheck(
					WheelConfigsExactEqual(Component->WheelConfigs, LegacyWheelConfigsBefore),
					TEXT("T117 静态/安装诊断校验改变了组件轮配置")
				);

				RunComponentMountProbeApply(Component, Actor);
				if (IsFinished()) { return; }

				Phase = EPhase::ProbeClear;
				PhaseStartElapsed = Elapsed;
				return;
			}

			case EPhase::ProbeClear:
			{
				if (!RunComponentMountProbeClear(Component))
				{
					if (!IsFinished()) { FailAndCleanup(TEXT("T117 组件安装源探针清除失败")); }
					return;
				}

				Phase = EPhase::WaitOldSample;
				PhaseStartElapsed = Elapsed;
				return;
			}

			case EPhase::WaitOldSample:
			{
				if (!WaitForRoleSamples(Component, OldHandle, TEXT("T117 旧配置")))
				{
					if (!IsFinished() && PhaseTime > T117SampleWaitTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T117 旧配置等待有效样本超时"));
					}
					return;
				}

				CaptureOldBaseline(Component);
				RunBadAssetOnLegacyChecks(Component);
				if (IsFinished()) { return; }

				ApplyMainDefinitionAndCheckImmediate(Component, Actor);
				if (IsFinished()) { return; }

				Phase = EPhase::WaitAppliedSample;
				PhaseStartElapsed = Elapsed;
				return;
			}

			case EPhase::WaitAppliedSample:
			{
				if (!WaitForRoleSamples(Component, AppliedHandle, TEXT("T117 应用定义后")))
				{
					if (!IsFinished() && PhaseTime > T117SampleWaitTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T117 应用定义后等待有效样本超时"));
					}
					return;
				}

				const bool bControlGraphPending = EvaluateAppliedPhase(Component);
				if (IsFinished()) { return; }
				if (bControlGraphPending)
				{
					Phase = EPhase::WaitControlSample;
					PhaseStartElapsed = Elapsed;
				}
				else
				{
					BeginErrorAssetPhase(Component, Actor);
					if (IsFinished()) { return; }
					Phase = EPhase::ErrorMotion;
					PhaseStartElapsed = Elapsed;
				}
				return;
			}

			case EPhase::WaitControlSample:
			{
				if (!WaitForRoleSamples(Component, ControlHandle, TEXT("T117 控制图定义")))
				{
					if (!IsFinished() && PhaseTime > T117SampleWaitTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T117 控制图定义等待有效样本超时"));
					}
					return;
				}

				EvaluateControlGraphPhase(Component);
				if (IsFinished()) { return; }

				BeginErrorAssetPhase(Component, Actor);
				if (IsFinished()) { return; }
				Phase = EPhase::ErrorMotion;
				PhaseStartElapsed = Elapsed;
				return;
			}

			case EPhase::ErrorMotion:
			{
				TrackMotionTick(Actor);
				if (PhaseTime < T117MotionSeconds) { return; }

				EvaluateMotionAndClearPhase(Component, Actor);
				if (IsFinished()) { return; }

				Phase = EPhase::WaitClearedSample;
				PhaseStartElapsed = Elapsed;
				return;
			}

			case EPhase::WaitClearedSample:
			{
				if (!WaitForRoleSamples(Component, ClearedHandle, TEXT("T117 清除定义后")))
				{
					if (!IsFinished() && PhaseTime > T117SampleWaitTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T117 清除定义后等待有效样本超时"));
					}
					return;
				}

				EvaluateClearedPhase(Component);
				return;
			}

			default:
				return;
			}
		}

	private:
		enum class EPhase : uint8
		{
			Initializing,
			ProbeClear,
			WaitOldSample,
			WaitAppliedSample,
			WaitControlSample,
			ErrorMotion,
			WaitClearedSample,
			Finished
		};

		void DestroyOwnedActors()
		{
			for (TWeakObjectPtr<AActor>& WeakActor : ExtraActors)
			{
				if (AActor* Actor = WeakActor.Get())
				{
					if (IsValid(Actor)) { Actor->Destroy(); }
				}
			}
			ExtraActors.Reset();

			if (AActor* Actor = OwnedActor.Get())
			{
				if (IsValid(Actor)) { Actor->Destroy(); }
			}
			OwnedActor.Reset();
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

		ACirrovaTestDefinitionActorA* GetActor() const
		{
			return Cast<ACirrovaTestDefinitionActorA>(OwnedActor.Get());
		}

		UCirrovaVehicleComponent* GetComponent() const
		{
			ACirrovaTestDefinitionActorA* Actor = GetActor();
			if (!IsValid(Actor)) { return nullptr; }
			UCirrovaVehicleComponent* Component = Actor->GetVehicleComponent();
			return IsValid(Component) ? Component : nullptr;
		}

		int32 FindMountIndex(
			const UCirrovaVehicleComponent* Component,
			const FName RoleName
		) const
		{
			if (!Component) { return INDEX_NONE; }
			for (int32 Index = 0; Index < Component->RoleMountBindings.Num(); ++Index)
			{
				if (Component->RoleMountBindings[Index].RoleName == RoleName) { return Index; }
			}
			return INDEX_NONE;
		}

		void RunStaticValidationChecks()
		{
			UCirrovaVehicleComponent* Component = GetComponent();
			UCirrovaVehicleDefinition* Asset = Definition.Get();
			if (!IsValid(Component) || !Asset) { return; }

			const TArray<FCirrovaDefinitionDiagnostic> BaselineDiags =
				Component->ValidateVehicleDefinition(Asset);
			AddCheck(CountDefinitionErrors(BaselineDiags) == 0, FString::Printf(
				TEXT("T117 初始有效定义存在 %d 条 Error 诊断"),
				CountDefinitionErrors(BaselineDiags)
			));
			AddMetric(TEXT("t117_baseline_definition_error_count"), CountDefinitionErrors(BaselineDiags));

			{
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(nullptr);
				AddCheck(
					HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.Null"))),
					TEXT("T117 空定义校验缺少 Definition.Null")
				);
				AddMetric(TEXT("t117_static_diag_null_count"), Diags.Num());
			}

			{
				const int32 SavedSchemaVersion = Asset->SchemaVersion;
				Asset->SchemaVersion = 2;
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Asset->SchemaVersion = SavedSchemaVersion;
				AddCheck(
					HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.SchemaVersion"))),
					TEXT("T117 SchemaVersion 诊断缺失")
				);
				AddMetric(TEXT("t117_static_diag_schema_count"), Diags.Num());
			}

			{
				FCirrovaRoleDeclaration Duplicate;
				Duplicate.RoleName = RoleFrontLeft;
				Duplicate.Type = ECirrovaRoleType::Wheel;
				Asset->RoleDeclarations.Add(Duplicate);
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Asset->RoleDeclarations.Pop();
				AddCheck(
					HasDefinitionDiagnostic(
						Diags,
						FName(TEXT("Definition.DuplicateRoleDeclaration")),
						RoleFrontLeft
					),
					TEXT("T117 重复角色声明诊断缺失")
				);
				AddMetric(TEXT("t117_static_diag_duplicate_role_count"), Diags.Num());
			}

			{
				if (Asset->RoleProviderBindings.Num() > 0)
				{
					const FCirrovaRoleProviderBinding Removed = Asset->RoleProviderBindings[0];
					Asset->RoleProviderBindings.RemoveAt(0);
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					Asset->RoleProviderBindings.Insert(Removed, 0);
					AddCheck(
						HasDefinitionDiagnostic(
							Diags,
							FName(TEXT("Definition.RoleUnbound")),
							Removed.RoleName
						),
						TEXT("T117 移除默认提供者映射后缺少 Definition.RoleUnbound")
					);
					AddMetric(TEXT("t117_static_diag_role_unbound_count"), Diags.Num());
				}
			}

			{
				if (Asset->RoleProviderBindings.Num() > 0)
				{
					const int64 SavedStableId = Asset->RoleProviderBindings[0].StableId;
					const FName RoleName = Asset->RoleProviderBindings[0].RoleName;
					Asset->RoleProviderBindings[0].StableId = 999;
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					Asset->RoleProviderBindings[0].StableId = SavedStableId;
					AddCheck(
						HasDefinitionDiagnostic(
							Diags,
							FName(TEXT("Definition.ProviderNotInPreset")),
							RoleName
						),
						TEXT("T117 提供者不在预设诊断缺失")
					);
					AddMetric(TEXT("t117_static_diag_provider_not_in_preset_count"), Diags.Num());
				}
			}

			{
				if (Asset->WheelConfigs.Num() >= 2)
				{
					const int32 SavedSecondId = Asset->WheelConfigs[1].StableId;
					Asset->WheelConfigs[1].StableId = Asset->WheelConfigs[0].StableId;
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					Asset->WheelConfigs[1].StableId = SavedSecondId;
					AddCheck(
						HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.DuplicateWheelStableId"))),
						TEXT("T117 重复轮稳定标识诊断缺失")
					);
					AddMetric(TEXT("t117_static_diag_duplicate_wheel_id_count"), Diags.Num());
				}
			}

			{
				if (Asset->WheelConfigs.Num() > 0)
				{
					const float SavedRadius = Asset->WheelConfigs[0].Radius;
					Asset->WheelConfigs[0].Radius = 0.0f;
					const TArray<FCirrovaDefinitionDiagnostic> DiagsZero =
						Component->ValidateVehicleDefinition(Asset);
					FName FieldZero;
					const bool bZeroFound = HasDefinitionDiagnostic(
						DiagsZero,
						FName(TEXT("Definition.WheelConfigInvalid")),
						NAME_None,
						nullptr,
						&FieldZero
					);
					AddCheck(
						bZeroFound
							&& !FieldZero.IsNone()
							&& FieldZero.ToString().Contains(TEXT("Radius")),
						FString::Printf(
							TEXT("T117 Radius=0 诊断缺失或字段名无效：%s"),
							*FieldZero.ToString()
						)
					);
					AddMetric(TEXT("t117_static_diag_radius_zero_count"), DiagsZero.Num());

					const float NaNValue = FMath::Sqrt(-1.0f);
					AddCheck(!FMath::IsFinite(NaNValue), TEXT("T117 无法构造 NaN 测试值"));
					Asset->WheelConfigs[0].Radius = NaNValue;
					const TArray<FCirrovaDefinitionDiagnostic> DiagsNaN =
						Component->ValidateVehicleDefinition(Asset);
					FName FieldNaN;
					const bool bNaNPresent = HasDefinitionDiagnostic(
						DiagsNaN,
						FName(TEXT("Definition.WheelConfigInvalid")),
						NAME_None,
						nullptr,
						&FieldNaN
					);
					AddCheck(
						bNaNPresent
							&& !FieldNaN.IsNone()
							&& FieldNaN.ToString().Contains(TEXT("Radius")),
						FString::Printf(
							TEXT("T117 Radius=NaN 诊断缺失或字段名无效：%s"),
							*FieldNaN.ToString()
						)
					);
					AddMetric(TEXT("t117_static_diag_radius_nan_count"), DiagsNaN.Num());
					Asset->WheelConfigs[0].Radius = SavedRadius;
				}
			}

			{
				const TArray<FCirrovaAxleConfig> SavedAxles = Asset->Axles;
				Asset->Axles.Reset();
				FCirrovaAxleConfig Axle;
				Axle.StableId = 5;
				Asset->Axles.Add(Axle);
				Asset->Axles.Add(Axle);
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Asset->Axles = SavedAxles;
				AddCheck(
					HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.DuplicateAxleStableId"))),
					TEXT("T117 重复轴稳定标识诊断缺失")
				);
				AddMetric(TEXT("t117_static_diag_duplicate_axle_id_count"), Diags.Num());
			}

			{
				const bool bSavedUseModuleGraph = Asset->bUseModuleGraph;
				Asset->bUseModuleGraph = true;
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Asset->bUseModuleGraph = bSavedUseModuleGraph;
				AddCheck(
					HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.ModuleGraphInvalid"))),
					TEXT("T117 空模块图诊断缺失")
				);
				AddMetric(TEXT("t117_static_diag_module_graph_count"), Diags.Num());
			}

			{
				const bool bSavedUseControlGraph = Asset->bUseControlGraph;
				const int32 SavedControlSchema = Asset->ControlGraph.SchemaVersion;
				Asset->bUseControlGraph = true;
				Asset->ControlGraph.SchemaVersion = 123;
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Asset->bUseControlGraph = bSavedUseControlGraph;
				Asset->ControlGraph.SchemaVersion = SavedControlSchema;
				AddCheck(
					HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.ControlGraphInvalid"))),
					TEXT("T117 无效控制图诊断缺失")
				);
				AddMetric(TEXT("t117_static_diag_control_graph_count"), Diags.Num());
			}

			{
				if (Asset->RoleProviderBindings.Num() > 0)
				{
					FCirrovaRoleProviderBinding Duplicate = Asset->RoleProviderBindings[0];
					Asset->RoleProviderBindings.Add(Duplicate);
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					Asset->RoleProviderBindings.Pop();
					AddCheck(
						HasDefinitionDiagnostic(
							Diags,
							FName(TEXT("Definition.DuplicateProviderBinding")),
							Duplicate.RoleName
						),
						TEXT("T117 重复提供者映射诊断缺失")
					);
					AddMetric(TEXT("t117_static_diag_duplicate_provider_count"), Diags.Num());
				}
			}

			{
				if (Asset->RoleProviderBindings.Num() > 0)
				{
					const int64 SavedStableId = Asset->RoleProviderBindings[0].StableId;
					const FName RoleName = Asset->RoleProviderBindings[0].RoleName;
					Asset->RoleProviderBindings[0].StableId = -1;
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					Asset->RoleProviderBindings[0].StableId = SavedStableId;
					AddCheck(
						HasDefinitionDiagnostic(
							Diags,
							FName(TEXT("Definition.ProviderStableIdInvalid")),
							RoleName
						),
						TEXT("T117 提供者稳定标识越界诊断缺失")
					);
					AddMetric(TEXT("t117_static_diag_provider_id_invalid_count"), Diags.Num());
				}
			}

			{
				if (Asset->RoleDeclarations.Num() > 0)
				{
					const FName SavedRoleName = Asset->RoleDeclarations[0].RoleName;
					Asset->RoleDeclarations[0].RoleName = NAME_None;
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					Asset->RoleDeclarations[0].RoleName = SavedRoleName;
					AddCheck(
						HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.RoleNameInvalid"))),
						TEXT("T117 空角色名诊断缺失")
					);
					AddMetric(TEXT("t117_static_diag_role_name_invalid_count"), Diags.Num());
				}
			}

			const TArray<FCirrovaDefinitionDiagnostic> RestoredDiags =
				Component->ValidateVehicleDefinition(Asset);
			AddCheck(CountDefinitionErrors(RestoredDiags) == 0, FString::Printf(
				TEXT("T117 静态诊断恢复后仍有 %d 条 Error"),
				CountDefinitionErrors(RestoredDiags)
			));
		}

		void RunMountValidationChecks()
		{
			UCirrovaVehicleComponent* Component = GetComponent();
			ACirrovaTestDefinitionActorA* Actor = GetActor();
			UCirrovaVehicleDefinition* Asset = Definition.Get();
			if (!IsValid(Component) || !IsValid(Actor) || !Asset) { return; }

			const TArray<FCirrovaRoleMountBinding> SavedMounts = OriginalMountBindings;
			const TArray<FCirrovaVehicleSocket> SavedSockets = Component->Sockets;
			const int32 FrontLeftIndex = FindMountIndex(Component, RoleFrontLeft);
			AddCheck(FrontLeftIndex != INDEX_NONE, TEXT("T117 基线安装绑定缺少 FrontLeft"));
			if (FrontLeftIndex == INDEX_NONE) { return; }

			{
				Component->RoleMountBindings.RemoveAll(
					[](const FCirrovaRoleMountBinding& Binding)
					{
						return Binding.RoleName == RoleFrontLeft;
					}
				);
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				AddCheck(
					HasDefinitionDiagnostic(
						Diags,
						FName(TEXT("Mount.BindingMissing")),
						RoleFrontLeft
					),
					TEXT("T117 缺安装绑定诊断缺失")
				);
				AddMetric(TEXT("t117_mount_missing_diag_count"), Diags.Num());

				const uint64 HashBefore = Component->GetResolvedSettingsHash();
				const int64 RevisionBefore = Component->GetAppliedModuleRevision();
				TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
				const bool bApplied = Component->TryApplyVehicleDefinition(Asset, ApplyDiags);
				AddCheck(!bApplied, TEXT("T117 缺安装绑定的定义意外应用成功"));
				AddCheck(
					HasDefinitionDiagnostic(
						ApplyDiags,
						FName(TEXT("Mount.BindingMissing")),
						RoleFrontLeft
					),
					TEXT("T117 缺安装绑定应用诊断缺失")
				);
				AddCheck(!Component->HasActiveVehicleDefinition(), TEXT("T117 缺安装绑定后仍处于资产模式"));
				AddCheck(
					Component->GetResolvedSettingsHash() == HashBefore
						&& Component->GetAppliedModuleRevision() == RevisionBefore,
					TEXT("T117 缺安装绑定失败应用改变了组件配置")
				);
				AddMetric(TEXT("t117_mount_missing_apply_rejected"), bApplied ? 0.0 : 1.0);
				Component->RoleMountBindings = SavedMounts;
			}

			{
				const int32 Index = FindMountIndex(Component, RoleFrontLeft);
				const FCirrovaRoleMountBinding Duplicate = Component->RoleMountBindings[Index];
				Component->RoleMountBindings.Add(Duplicate);
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Component->RoleMountBindings = SavedMounts;
				AddCheck(
					HasDefinitionDiagnostic(
						Diags,
						FName(TEXT("Mount.DuplicateBinding")),
						RoleFrontLeft
					),
					TEXT("T117 重复安装绑定诊断缺失")
				);
				AddMetric(TEXT("t117_mount_duplicate_diag_count"), Diags.Num());
			}

			{
				const int32 Index = FindMountIndex(Component, RoleFrontLeft);
				Component->RoleMountBindings[Index].Space = ECirrovaRoleMountSpace::World;
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Component->RoleMountBindings = SavedMounts;
				AddCheck(
					HasDefinitionDiagnostic(
						Diags,
						FName(TEXT("Mount.SpaceMismatch")),
						RoleFrontLeft
					),
					TEXT("T117 显式空间不匹配诊断缺失")
				);
				AddMetric(TEXT("t117_mount_space_mismatch_diag_count"), Diags.Num());
			}

			{
				const int32 Index = FindMountIndex(Component, RoleFrontLeft);
				const float NaNValue = FMath::Sqrt(-1.0f);
				Component->RoleMountBindings[Index].LocalTransform =
					FTransform(FRotator::ZeroRotator, FVector(NaNValue, 0.0f, 0.0f));
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Component->RoleMountBindings = SavedMounts;
				AddCheck(
					HasDefinitionDiagnostic(
						Diags,
						FName(TEXT("Mount.InvalidTransform")),
						RoleFrontLeft
					),
					TEXT("T117 显式安装位姿非有限诊断缺失")
				);
				AddMetric(TEXT("t117_mount_invalid_transform_diag_count"), Diags.Num());
			}

			{
				const int32 Index = FindMountIndex(Component, RoleFrontLeft);
				Component->RoleMountBindings[Index] =
					CirrovaTestDefinition::MakeComponentMountBinding(RoleFrontLeft, nullptr);
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Component->RoleMountBindings = SavedMounts;
				AddCheck(
					HasDefinitionDiagnostic(
						Diags,
						FName(TEXT("Mount.SourceMissing")),
						RoleFrontLeft
					),
					TEXT("T117 组件来源为空诊断缺失")
				);
				AddMetric(TEXT("t117_mount_source_missing_diag_count"), Diags.Num());
			}

			{
				UWorld* World = Actor->GetWorld();
				ACirrovaTestDefinitionActorB* ExtraActor = World
					? World->SpawnActorDeferred<ACirrovaTestDefinitionActorB>(
						ACirrovaTestDefinitionActorB::StaticClass(),
						ExtraSpawnTransform,
						nullptr,
						nullptr,
						ESpawnActorCollisionHandlingMethod::AlwaysSpawn
					)
					: nullptr;
				if (ExtraActor)
				{
					ExtraActor->FinishSpawning(ExtraSpawnTransform);
					ExtraActors.Add(ExtraActor);
				}
				USceneComponent* WrongOwnerSource = IsValid(ExtraActor)
					? ExtraActor->GetMountComponent(MountSourceBFLName)
					: nullptr;
				AddCheck(
					IsValid(ExtraActor) && WrongOwnerSource != nullptr,
					TEXT("T117 额外所有者夹具 B 创建失败")
				);
				if (WrongOwnerSource)
				{
					const int32 Index = FindMountIndex(Component, RoleFrontLeft);
					Component->RoleMountBindings[Index] =
						CirrovaTestDefinition::MakeComponentMountBinding(RoleFrontLeft, WrongOwnerSource);
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					AddCheck(
						HasDefinitionDiagnostic(
							Diags,
							FName(TEXT("Mount.WrongOwner")),
							RoleFrontLeft
						),
						TEXT("T117 跨 Actor 组件来源诊断缺失")
					);
					AddMetric(TEXT("t117_mount_wrong_owner_diag_count"), Diags.Num());
				}
				Component->RoleMountBindings = SavedMounts;
				if (IsValid(ExtraActor)) { ExtraActor->Destroy(); }
			}

			{
				const int32 Index = FindMountIndex(Component, RoleFrontLeft);
				Component->RoleMountBindings[Index] =
					CirrovaTestDefinition::MakeSocketMountBinding(RoleFrontLeft, NAME_None, nullptr);
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Component->RoleMountBindings = SavedMounts;
				AddCheck(
					HasDefinitionDiagnostic(
						Diags,
						FName(TEXT("Mount.SocketNameMissing")),
						RoleFrontLeft
					),
					TEXT("T117 Socket 名称缺失诊断缺失")
				);
				AddMetric(TEXT("t117_mount_socket_name_missing_diag_count"), Diags.Num());
			}

			{
				const int32 Index = FindMountIndex(Component, RoleFrontLeft);
				Component->RoleMountBindings[Index] = CirrovaTestDefinition::MakeSocketMountBinding(
					RoleFrontLeft,
					FName(TEXT("NoSuchMountSocket")),
					nullptr
				);
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Component->RoleMountBindings = SavedMounts;
				AddCheck(
					HasDefinitionDiagnostic(
						Diags,
						FName(TEXT("Mount.SocketMissing")),
						RoleFrontLeft
					),
					TEXT("T117 Socket 不存在诊断缺失")
				);
				AddMetric(TEXT("t117_mount_socket_missing_diag_count"), Diags.Num());
			}

			{
				Component->Sockets = SavedSockets;
				FCirrovaVehicleSocket FirstSocket;
				FirstSocket.SocketName = T117DuplicateSocketName;
				FirstSocket.RelativeLocation = FVector(10.0f, 0.0f, 0.0f);
				Component->Sockets.Add(FirstSocket);
				FCirrovaVehicleSocket SecondSocket = FirstSocket;
				SecondSocket.RelativeLocation = FVector(20.0f, 0.0f, 0.0f);
				Component->Sockets.Add(SecondSocket);

				const int32 Index = FindMountIndex(Component, RoleFrontLeft);
				Component->RoleMountBindings[Index] = CirrovaTestDefinition::MakeSocketMountBinding(
					RoleFrontLeft,
					T117DuplicateSocketName,
					nullptr
				);
				FString Actual;
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				const bool bFound = HasDefinitionDiagnostic(
					Diags,
					FName(TEXT("Mount.SocketAmbiguous")),
					RoleFrontLeft,
					&Actual
				);
				Component->Sockets = SavedSockets;
				Component->RoleMountBindings = SavedMounts;
				AddCheck(bFound, TEXT("T117 Socket 歧义诊断缺失"));
				AddCheck(
					!Actual.IsEmpty(),
					TEXT("T117 Socket 歧义诊断未列出候选")
				);
				AddCheck(
					Actual.Contains(T117DuplicateSocketName.ToString()),
					FString::Printf(
						TEXT("T117 Socket 歧义诊断候选未包含重复名称：%s"),
						*Actual
					)
				);
				AddMetric(TEXT("t117_mount_socket_ambiguous_diag_count"), Diags.Num());
			}

			{
				USceneComponent* Source = Actor->GetMountComponent(MountSourceAFLName);
				AddCheck(Source != nullptr, TEXT("T117 MountComponentAFL 缺失"));
				if (Source)
				{
					const int32 Index = FindMountIndex(Component, RoleFrontLeft);
					Component->RoleMountBindings[Index] =
						CirrovaTestDefinition::MakeComponentMountBinding(RoleFrontLeft, Source);
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					AddCheck(CountDefinitionErrors(Diags) == 0, FString::Printf(
						TEXT("T117 合法组件安装源仍产生 %d 条 Error 诊断"),
						CountDefinitionErrors(Diags)
					));
					AddMetric(TEXT("t117_mount_component_source_diag_count"), Diags.Num());
				}
				Component->RoleMountBindings = SavedMounts;
			}

			Component->Sockets = SavedSockets;
			Component->RoleMountBindings = OriginalMountBindings;
		}

		void RunComponentMountProbeApply(
			UCirrovaVehicleComponent* Component,
			ACirrovaTestDefinitionActorA* Actor
		)
		{
			UCirrovaVehicleDefinition* Asset = Definition.Get();
			if (!IsValid(Component) || !IsValid(Actor) || !Asset)
			{
				FailAndCleanup(TEXT("T117 组件安装源探针缺少夹具"));
				return;
			}
			USceneComponent* Source = Actor->GetMountComponent(MountSourceAFLName);
			const int32 MountIndex = FindMountIndex(Component, RoleFrontLeft);
			AddCheck(Source != nullptr, TEXT("T117 组件安装源探针缺少 MountComponentAFL"));
			AddCheck(MountIndex != INDEX_NONE, TEXT("T117 组件安装源探针缺少 FrontLeft 绑定"));
			if (!Source || MountIndex == INDEX_NONE)
			{
				FailAndCleanup(TEXT(""));
				return;
			}

			ProbeLegacyWheelConfigs = Component->WheelConfigs;
			ProbeLegacyHash = Component->GetResolvedSettingsHash();
			ProbeSavedMounts = Component->RoleMountBindings;
			Component->RoleMountBindings[MountIndex] =
				CirrovaTestDefinition::MakeComponentMountBinding(RoleFrontLeft, Source);

			TArray<FCirrovaDefinitionDiagnostic> ProbeDiags;
			const bool bProbeApplied = Component->TryApplyVehicleDefinition(Asset, ProbeDiags);
			AddCheck(
				bProbeApplied && CountDefinitionErrors(ProbeDiags) == 0,
				FString::Printf(
					TEXT("T117 组件安装源定义应用失败（%d 条诊断）"),
					ProbeDiags.Num()
				)
			);
			AddMetric(TEXT("t117_component_probe_apply_ok"), bProbeApplied ? 1.0 : 0.0);
			if (bProbeApplied)
			{
				FTransform ResolvedPose;
				const bool bPoseOk = Component->TryGetResolvedRoleMountPose(
					RoleFrontLeft,
					ResolvedPose
				);
				AddCheck(
					bPoseOk
						&& FVector::Dist(
							ResolvedPose.GetLocation(),
							FrontLeftComponentLocalExpected
						) <= T117MountToleranceCm,
					FString::Printf(
						TEXT("T117 组件安装源解析位姿 %s 偏离局部预期 %s"),
						*ResolvedPose.GetLocation().ToString(),
						*FrontLeftComponentLocalExpected.ToString()
					)
				);
				const int32 ConfigIndex = FindWheelConfigIndexByStableId(
					Component->WheelConfigs,
					T117OldStableIdBase
				);
				AddCheck(
					Component->WheelConfigs.IsValidIndex(ConfigIndex)
						&& FVector::Dist(
							Component->WheelConfigs[ConfigIndex].MountLocation,
							FrontLeftComponentLocalExpected
						) <= T117MountToleranceCm,
					TEXT("T117 组件安装源应用后的轮挂点与局部预期不一致")
				);
			}
		}

		bool RunComponentMountProbeClear(UCirrovaVehicleComponent* Component)
		{
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T117 组件安装源探针清除缺少组件"));
				return false;
			}

			TArray<FCirrovaDefinitionDiagnostic> ProbeClearDiags;
			const bool bProbeCleared = Component->TryClearVehicleDefinition(ProbeClearDiags);
			Component->RoleMountBindings = ProbeSavedMounts;
			AddCheck(
				bProbeCleared && CountDefinitionErrors(ProbeClearDiags) == 0,
				TEXT("T117 组件安装源探针清除定义失败")
			);
			AddMetric(TEXT("t117_component_probe_clear_ok"), bProbeCleared ? 1.0 : 0.0);
			if (!bProbeCleared) { return false; }

			AddCheck(
				!Component->HasActiveVehicleDefinition()
					&& Component->GetActiveVehicleDefinition() == nullptr,
				TEXT("T117 组件安装源探针清除后仍处于资产模式")
			);
			AddCheck(
				WheelConfigsExactEqual(Component->WheelConfigs, ProbeLegacyWheelConfigs),
				TEXT("T117 组件安装源探针清除后轮配置未恢复")
			);
			AddCheck(
				Component->GetResolvedSettingsHash() == ProbeLegacyHash,
				TEXT("T117 组件安装源探针清除后设置哈希未恢复")
			);
			AddCheck(
				RoleDeclarationsEqual(Component->RoleDeclarations, OriginalLegacyDeclarations),
				TEXT("T117 组件安装源探针清除后旧角色声明未恢复")
			);
			AddCheck(
				RoleProviderBindingsEqual(
					Component->RoleProviderBindings,
					OriginalLegacyProviderBindings
				),
				TEXT("T117 组件安装源探针清除后旧角色映射未恢复")
			);

			FCirrovaRoleHandle Resolved;
			const ECirrovaRoleQueryResult ResolveResult = Component->ResolveWheelRole(
				RoleFrontLeft,
				Resolved
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::HandleResolved,
				FString::Printf(
					TEXT("T117 旧配置解析 FrontLeft 返回 %s，期望 HandleResolved"),
					*RoleQueryResultText(ResolveResult)
				)
			);
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved) { return false; }
			AddCheck(Resolved.ProviderStableId == T117OldStableIdBase, FString::Printf(
				TEXT("T117 旧配置 FrontLeft 稳定标识 %lld != %d"),
				static_cast<long long>(Resolved.ProviderStableId),
				T117OldStableIdBase
			));
			OldHandle = Resolved;
			AddMetric(TEXT("t117_old_resolve_generation"), Resolved.VehicleGeneration);
			AddMetric(TEXT("t117_old_resolve_layout_id"), static_cast<double>(Resolved.LayoutId));
			AddMetric(TEXT("t117_old_resolve_slot"), Resolved.WheelSlot);
			return true;
		}

		bool WaitForRoleSamples(
			UCirrovaVehicleComponent* Component,
			const FCirrovaRoleHandle& Handle,
			const FString& Context
		)
		{
			if (!IsValid(Component) || !Handle.IsSet())
			{
				FailAndCleanup(FString::Printf(TEXT("%s：句柄无效或组件缺失"), *Context));
				return false;
			}

			FCirrovaWheelRoleSample RawSample;
			FCirrovaWheelRoleSample PresSample;
			const ECirrovaRoleQueryResult RawResult = Component->ReadWheelRoleRaw(Handle, RawSample);
			const ECirrovaRoleQueryResult PresResult =
				Component->ReadWheelRolePresentation(Handle, PresSample);
			const auto IsFatal = [](const ECirrovaRoleQueryResult WaitResult)
			{
				return WaitResult == ECirrovaRoleQueryResult::StaleHandle
					|| WaitResult == ECirrovaRoleQueryResult::InvalidHandle
					|| WaitResult == ECirrovaRoleQueryResult::ProviderUnavailable
					|| WaitResult == ECirrovaRoleQueryResult::RoleInvalid
					|| WaitResult == ECirrovaRoleQueryResult::RoleNotDeclared
					|| WaitResult == ECirrovaRoleQueryResult::Unbound;
			};
			if (IsFatal(RawResult) || IsFatal(PresResult))
			{
				FailAndCleanup(FString::Printf(
					TEXT("%s：等待样本时出现不可恢复状态（原始 %s，表现 %s）"),
					*Context,
					*RoleQueryResultText(RawResult),
					*RoleQueryResultText(PresResult)
				));
				return false;
			}
			return RawResult == ECirrovaRoleQueryResult::SampleValid
				&& PresResult == ECirrovaRoleQueryResult::SampleValid;
		}

		void CheckRoleSampleMatchesTelemetry(
			UCirrovaVehicleComponent* Component,
			const FCirrovaRoleHandle& Handle,
			const bool bPresentation,
			const FString& Context
		)
		{
			const TCHAR* ViewText = bPresentation ? TEXT("表现") : TEXT("原始");
			if (!IsValid(Component))
			{
				AddCheck(false, FString::Printf(TEXT("%s %s：组件为空"), *Context, ViewText));
				return;
			}

			FCirrovaWheelRoleSample Sample;
			const ECirrovaRoleQueryResult QueryResult = bPresentation
				? Component->ReadWheelRolePresentation(Handle, Sample)
				: Component->ReadWheelRoleRaw(Handle, Sample);
			AddCheck(QueryResult == ECirrovaRoleQueryResult::SampleValid, FString::Printf(
				TEXT("%s %s：读取状态 %s，期望 SampleValid"),
				*Context,
				ViewText,
				*RoleQueryResultText(QueryResult)
			));
			if (QueryResult != ECirrovaRoleQueryResult::SampleValid) { return; }

			AddCheck(
				Sample.RoleName == Handle.RoleName
					&& Sample.ProviderStableId == Handle.ProviderStableId
					&& Sample.WheelSlot == Handle.WheelSlot
					&& Sample.VehicleGeneration == Handle.VehicleGeneration
					&& Sample.LayoutId == Handle.LayoutId
					&& Sample.bPresentation == bPresentation
					&& FMath::IsFinite(Sample.SampleTimeSeconds),
				FString::Printf(TEXT("%s %s：样本身份字段与句柄或视图不一致"), *Context, ViewText)
			);

			const int32 SlotById = Component->FindWheelIndexByStableId(Handle.ProviderStableId);
			AddCheck(SlotById != INDEX_NONE && SlotById == Handle.WheelSlot, FString::Printf(
				TEXT("%s %s：句柄槽位 %d 与按稳定标识查得槽位 %d 不一致"),
				*Context,
				ViewText,
				Handle.WheelSlot,
				SlotById
			));

			const int32 ConfigIndex = FindWheelConfigIndexByStableId(
				Component->WheelConfigs,
				Handle.ProviderStableId
			);
			AddCheck(Component->WheelConfigs.IsValidIndex(ConfigIndex), FString::Printf(
				TEXT("%s %s：未找到稳定标识 %lld 的轮配置"),
				*Context,
				ViewText,
				static_cast<long long>(Handle.ProviderStableId)
			));

			if (bPresentation)
			{
				const TArray<FCirrovaInterpolatedWheelState>& Interpolated =
					Component->GetInterpolatedWheelStates();
				if (!Interpolated.IsValidIndex(Handle.WheelSlot))
				{
					AddCheck(false, FString::Printf(
						TEXT("%s 表现：插值槽位 %d 越界（数量 %d）"),
						*Context,
						Handle.WheelSlot,
						Interpolated.Num()
					));
					return;
				}
				const FCirrovaInterpolatedWheelState& State = Interpolated[Handle.WheelSlot];
				AddCheck(
					State.SteeringAngleDegrees == Sample.SteerAngleDegrees
						&& State.WheelAngleRad == Sample.SpinAngleRad
						&& State.bInContact == Sample.bInContact,
					FString::Printf(TEXT("%s 表现：样本与插值遥测不一致"), *Context)
				);
				const float ExpectedTravel = State.RestLength - State.SuspensionLength;
				AddCheck(
					FMath::IsFinite(Sample.TravelM)
						&& FMath::IsNearlyEqual(Sample.TravelM, ExpectedTravel, T117TravelTolerance),
					FString::Printf(
						TEXT("%s 表现：TravelM %.6f != RestLength %.6f - SuspensionLength %.6f"),
						*Context,
						Sample.TravelM,
						State.RestLength,
						State.SuspensionLength
					)
				);
			}
			else
			{
				const TArray<FCirrovaWheelState>& States = Component->GetWheelStates();
				if (!States.IsValidIndex(Handle.WheelSlot))
				{
					AddCheck(false, FString::Printf(
						TEXT("%s 原始：轮态槽位 %d 越界（数量 %d）"),
						*Context,
						Handle.WheelSlot,
						States.Num()
					));
					return;
				}
				const FCirrovaWheelState& State = States[Handle.WheelSlot];
				AddCheck(
					State.SteeringAngleDegrees == Sample.SteerAngleDegrees
						&& State.WheelAngleRad == Sample.SpinAngleRad
						&& State.bInContact == Sample.bInContact,
					FString::Printf(TEXT("%s 原始：样本与轮态遥测不一致"), *Context)
				);
				if (Component->WheelConfigs.IsValidIndex(ConfigIndex))
				{
					const float ExpectedTravel =
						Component->WheelConfigs[ConfigIndex].SuspensionRestLength
						- State.SuspensionLength;
					AddCheck(
						FMath::IsFinite(Sample.TravelM)
							&& FMath::IsNearlyEqual(Sample.TravelM, ExpectedTravel, T117TravelTolerance),
						FString::Printf(
							TEXT("%s 原始：TravelM %.6f != 配置自由长度 %.6f - SuspensionLength %.6f"),
							*Context,
							Sample.TravelM,
							Component->WheelConfigs[ConfigIndex].SuspensionRestLength,
							State.SuspensionLength
						)
					);
				}
			}
		}

		void CaptureOldBaseline(UCirrovaVehicleComponent* Component)
		{
			OldWheelConfigs = Component->WheelConfigs;
			OldRoleDeclarations = Component->RoleDeclarations;
			OldRoleProviderBindings = Component->RoleProviderBindings;
			OldSettingsHash = Component->GetResolvedSettingsHash();
			OldAppliedModuleRevision = Component->GetAppliedModuleRevision();
			OldTopology = Component->GetRoleTopologySnapshot();
			AddCheck(!Component->HasActiveVehicleDefinition(), TEXT("T117 旧基线不应处于资产模式"));
			AddCheck(Component->GetActiveVehicleDefinition() == nullptr, TEXT("T117 旧基线生效定义不为空"));
			AddMetric(TEXT("t117_old_settings_hash"), static_cast<double>(OldSettingsHash));
			AddMetric(TEXT("t117_old_module_revision"), static_cast<double>(OldAppliedModuleRevision));
			AddMetric(TEXT("t117_old_topology_edges"), OldTopology.GraphEdgeCount);
			AddMetric(TEXT("t117_old_topology_ports"), OldTopology.GraphPortCount);
			AddMetric(TEXT("t117_old_topology_islands"), OldTopology.RotationalIslandCount);

			FCirrovaWheelRoleSample RawSample;
			const ECirrovaRoleQueryResult RawResult =
				Component->ReadWheelRoleRaw(OldHandle, RawSample);
			AddCheck(RawResult == ECirrovaRoleQueryResult::SampleValid, FString::Printf(
				TEXT("T117 旧基线原始样本状态 %s，期望 SampleValid"),
				*RoleQueryResultText(RawResult)
			));
			AddMetric(TEXT("t117_old_sample_steer_deg"), RawSample.SteerAngleDegrees);
			AddMetric(TEXT("t117_old_sample_spin_rad"), RawSample.SpinAngleRad);
			AddMetric(TEXT("t117_old_sample_travel_m"), RawSample.TravelM);
		}

		void RunBadAssetOnLegacyChecks(UCirrovaVehicleComponent* Component)
		{
			UCirrovaVehicleDefinition* Asset = Definition.Get();
			if (!IsValid(Component) || !Asset || Asset->WheelConfigs.Num() == 0) { return; }

			const float SavedRadius = Asset->WheelConfigs[0].Radius;
			Asset->WheelConfigs[0].Radius = 0.0f;
			TArray<FCirrovaDefinitionDiagnostic> BadDiags;
			const bool bApplied = Component->TryApplyVehicleDefinition(Asset, BadDiags);
			Asset->WheelConfigs[0].Radius = SavedRadius;

			AddCheck(!bApplied, TEXT("T117 旧配置下非法定义意外应用成功"));
			AddCheck(
				HasDefinitionDiagnostic(BadDiags, FName(TEXT("Definition.WheelConfigInvalid"))),
				TEXT("T117 旧配置下非法定义缺少轮配置诊断")
			);
			AddCheck(!Component->HasActiveVehicleDefinition(), TEXT("T117 旧配置下失败应用激活了资产"));
			AddCheck(
				Component->GetActiveVehicleDefinition() == nullptr,
				TEXT("T117 旧配置下失败应用设置了生效定义")
			);
			AddCheck(
				CountDefinitionErrors(Component->GetDefinitionDiagnostics()) > 0,
				TEXT("T117 旧配置下失败应用未记录诊断")
			);
			AddCheck(
				Component->GetResolvedSettingsHash() == OldSettingsHash,
				TEXT("T117 旧配置下失败应用改变了设置哈希")
			);
			AddCheck(
				Component->GetAppliedModuleRevision() == OldAppliedModuleRevision,
				TEXT("T117 旧配置下失败应用改变了模块修订")
			);
			AddCheck(
				WheelConfigsExactEqual(Component->WheelConfigs, OldWheelConfigs),
				TEXT("T117 旧配置下失败应用改变了轮配置")
			);
			FCirrovaWheelRoleSample RawSample;
			FCirrovaWheelRoleSample PresSample;
			AddCheck(
				Component->ReadWheelRoleRaw(OldHandle, RawSample) == ECirrovaRoleQueryResult::SampleValid
					&& Component->ReadWheelRolePresentation(OldHandle, PresSample)
						== ECirrovaRoleQueryResult::SampleValid,
				TEXT("T117 旧配置下失败应用使旧句柄失效")
			);
			AddMetric(TEXT("t117_legacy_bad_asset_diag_count"), BadDiags.Num());
			AddMetric(TEXT("t117_legacy_bad_asset_rejected"), bApplied ? 0.0 : 1.0);
		}

		void ApplyMainDefinitionAndCheckImmediate(
			UCirrovaVehicleComponent* Component,
			ACirrovaTestDefinitionActorA* Actor
		)
		{
			UCirrovaVehicleDefinition* Asset = Definition.Get();
			if (!IsValid(Component) || !IsValid(Actor) || !Asset)
			{
				FailAndCleanup(TEXT("T117 应用定义前夹具缺失"));
				return;
			}

			AddCheck(
				RoleMountBindingRolesEqual(Component->RoleMountBindings, OriginalMountBindings),
				TEXT("T117 主应用前安装绑定不是基线显式集合")
			);
			AddCheck(
				RoleDeclarationsEqual(Component->RoleDeclarations, OriginalLegacyDeclarations)
					&& RoleProviderBindingsEqual(
						Component->RoleProviderBindings,
						OriginalLegacyProviderBindings
					),
				TEXT("T117 主应用前旧角色配置不是基线")
			);

			TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
			const bool bApplied = Component->TryApplyVehicleDefinition(Asset, ApplyDiags);
			AddCheck(bApplied, FString::Printf(
				TEXT("T117 应用有效定义失败（%d 条诊断）"),
				ApplyDiags.Num()
			));
			AddCheck(
				CountDefinitionErrors(ApplyDiags) == 0,
				FString::Printf(
					TEXT("T117 有效定义应用产生 %d 条 Error 诊断"),
					CountDefinitionErrors(ApplyDiags)
				)
			);
			AddMetric(TEXT("t117_apply_ok"), bApplied ? 1.0 : 0.0);
			AddMetric(TEXT("t117_apply_diag_count"), ApplyDiags.Num());
			if (!bApplied)
			{
				FailAndCleanup(TEXT(""));
				return;
			}

			AddCheck(Component->HasActiveVehicleDefinition(), TEXT("T117 应用后未进入资产模式"));
			AddCheck(
				Component->GetActiveVehicleDefinition() == Asset,
				TEXT("T117 应用后生效定义不是目标资产")
			);
			AddCheck(Component->WheelConfigs.Num() == 4, FString::Printf(
				TEXT("T117 应用后轮配置数量 %d != 4"),
				Component->WheelConfigs.Num()
			));

			struct FExpectedMount
			{
				const FName* RoleName;
				int64 StableId;
				FVector Location;
			};
			const FExpectedMount Expected[] = {
				{ &RoleFrontLeft, 17, FVector(150.0f, -85.0f, 2.0f) },
				{ &RoleFrontRight, 18, FVector(150.0f, 85.0f, 2.0f) },
				{ &RoleRearLeft, 19, FVector(-150.0f, -85.0f, 2.0f) },
				{ &RoleRearRight, 20, FVector(-150.0f, 85.0f, 2.0f) }
			};
			for (const FExpectedMount& Entry : Expected)
			{
				const int32 ConfigIndex = FindWheelConfigIndexByStableId(
					Component->WheelConfigs,
					Entry.StableId
				);
				AddCheck(Component->WheelConfigs.IsValidIndex(ConfigIndex), FString::Printf(
					TEXT("T117 应用后未找到稳定标识 %lld 的轮配置"),
					static_cast<long long>(Entry.StableId)
				));
				if (Component->WheelConfigs.IsValidIndex(ConfigIndex))
				{
					const double Diff = FVector::Dist(
						Component->WheelConfigs[ConfigIndex].MountLocation,
						Entry.Location
					);
					AddCheck(Diff <= T117MountToleranceCm, FString::Printf(
						TEXT("T117 应用后稳定标识 %lld 挂点 %s 偏离预期 %s（差 %.4f cm）"),
						static_cast<long long>(Entry.StableId),
						*Component->WheelConfigs[ConfigIndex].MountLocation.ToString(),
						*Entry.Location.ToString(),
						Diff
					));
				}

				FTransform Pose;
				const bool bPoseOk = Component->TryGetResolvedRoleMountPose(*Entry.RoleName, Pose);
				AddCheck(
					bPoseOk
						&& FVector::Dist(Pose.GetLocation(), Entry.Location) <= T117MountToleranceCm,
					FString::Printf(
						TEXT("T117 角色 %s 解析安装位姿缺失或偏离预期 %s"),
						*Entry.RoleName->ToString(),
						*Entry.Location.ToString()
					)
				);
				if (bPoseOk && Component->WheelConfigs.IsValidIndex(ConfigIndex))
				{
					AddCheck(
						FVector::Dist(
							Pose.GetLocation(),
							Component->WheelConfigs[ConfigIndex].MountLocation
						) <= T117MountToleranceCm,
						FString::Printf(
							TEXT("T117 角色 %s 解析位姿与稳定标识 %lld 轮挂点不一致"),
							*Entry.RoleName->ToString(),
							static_cast<long long>(Entry.StableId)
						)
					);
				}
			}

			FCirrovaWheelRoleSample TempSample;
			AddCheck(
				Component->ReadWheelRoleRaw(OldHandle, TempSample)
					== ECirrovaRoleQueryResult::StaleHandle,
				TEXT("T117 应用定义后旧句柄原始读取未返回 StaleHandle")
			);
			AddCheck(
				Component->ReadWheelRolePresentation(OldHandle, TempSample)
					== ECirrovaRoleQueryResult::StaleHandle,
				TEXT("T117 应用定义后旧句柄表现读取未返回 StaleHandle")
			);

			FCirrovaRoleHandle Resolved;
			const ECirrovaRoleQueryResult ResolveResult = Component->ResolveWheelRole(
				RoleFrontLeft,
				Resolved
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::HandleResolved,
				FString::Printf(
					TEXT("T117 应用定义后解析 FrontLeft 返回 %s，期望 HandleResolved"),
					*RoleQueryResultText(ResolveResult)
				)
			);
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved)
			{
				FailAndCleanup(TEXT(""));
				return;
			}
			AddCheck(
				Resolved.ProviderStableId == 17,
				FString::Printf(
					TEXT("T117 应用定义后 FrontLeft 稳定标识 %lld != 17"),
					static_cast<long long>(Resolved.ProviderStableId)
				)
			);
			AppliedHandle = Resolved;
			AddMetric(TEXT("t117_applied_generation"), AppliedHandle.VehicleGeneration);
			AddMetric(TEXT("t117_applied_layout_id"), static_cast<double>(AppliedHandle.LayoutId));
			AddMetric(TEXT("t117_applied_slot"), AppliedHandle.WheelSlot);
		}

		bool EvaluateAppliedPhase(UCirrovaVehicleComponent* Component)
		{
			UCirrovaVehicleDefinition* Asset = Definition.Get();
			if (!IsValid(Component) || !Asset)
			{
				FailAndCleanup(TEXT("T117 应用后评估缺少夹具"));
				return false;
			}

			CheckRoleSampleMatchesTelemetry(
				Component,
				AppliedHandle,
				false,
				TEXT("T117 应用定义后")
			);
			CheckRoleSampleMatchesTelemetry(
				Component,
				AppliedHandle,
				true,
				TEXT("T117 应用定义后")
			);

			FCirrovaWheelRoleSample RawSample;
			if (Component->ReadWheelRoleRaw(AppliedHandle, RawSample)
				== ECirrovaRoleQueryResult::SampleValid)
			{
				AddMetric(TEXT("t117_applied_sample_steer_deg"), RawSample.SteerAngleDegrees);
				AddMetric(TEXT("t117_applied_sample_spin_rad"), RawSample.SpinAngleRad);
				AddMetric(TEXT("t117_applied_sample_travel_m"), RawSample.TravelM);
			}

			const TArray<FCirrovaRoleDiagnostic> RoleDiagnostics = Component->GetRoleDiagnostics();
			AddCheck(
				CountRoleErrors(RoleDiagnostics) == 0
					&& !HasRoleDiagnosticCode(RoleDiagnostics, FName(TEXT("Role.ProviderUnavailable"))),
				FString::Printf(
					TEXT("T117 应用后角色诊断存在 Error（%d 条）或 Role.ProviderUnavailable"),
					CountRoleErrors(RoleDiagnostics)
				)
			);
			AddMetric(TEXT("t117_applied_role_error_count"), CountRoleErrors(RoleDiagnostics));

			AddCheck(
				RoleProviderBindingsEqual(Component->RoleProviderBindings, OldRoleProviderBindings),
				TEXT("T117 应用后组件旧角色映射被意外修改")
			);

			FCirrovaEffectiveRoleBinding Effective;
			bool bEffectiveOk = Component->TryGetEffectiveRoleBinding(RoleFrontLeft, Effective);
			AddCheck(
				bEffectiveOk
					&& Effective.Source == ECirrovaBindingSource::InstanceOverride
					&& Effective.Binding.StableId == 17,
				FString::Printf(
					TEXT("T117 FrontLeft 有效绑定来源异常：查询=%d 来源=%d 稳定标识=%lld"),
					bEffectiveOk ? 1 : 0,
					static_cast<int32>(Effective.Source),
					static_cast<long long>(Effective.Binding.StableId)
				)
			);
			bEffectiveOk = Component->TryGetEffectiveRoleBinding(RoleFrontRight, Effective);
			AddCheck(
				bEffectiveOk
					&& Effective.Source == ECirrovaBindingSource::AssetDefault
					&& Effective.Binding.StableId == 18,
				FString::Printf(
					TEXT("T117 FrontRight 资产默认绑定异常：查询=%d 来源=%d 稳定标识=%lld"),
					bEffectiveOk ? 1 : 0,
					static_cast<int32>(Effective.Source),
					static_cast<long long>(Effective.Binding.StableId)
				)
			);

			const TArray<FCirrovaRoleProviderBinding> SavedBindings = Component->RoleProviderBindings;
			Component->RoleProviderBindings.RemoveAll(
				[](const FCirrovaRoleProviderBinding& Binding)
				{
					return Binding.RoleName == RoleFrontLeft;
				}
			);
			bEffectiveOk = Component->TryGetEffectiveRoleBinding(RoleFrontLeft, Effective);
			AddCheck(
				bEffectiveOk
					&& Effective.Source == ECirrovaBindingSource::AssetDefault
					&& Effective.Binding.StableId == 17,
				FString::Printf(
					TEXT("T117 无实例覆盖时 FrontLeft 应为资产默认：查询=%d 来源=%d 稳定标识=%lld"),
					bEffectiveOk ? 1 : 0,
					static_cast<int32>(Effective.Source),
					static_cast<long long>(Effective.Binding.StableId)
				)
			);
			Component->RoleProviderBindings = SavedBindings;

			FCirrovaRoleProviderBinding FrontRightOverride;
			FrontRightOverride.RoleName = RoleFrontRight;
			FrontRightOverride.ProviderKind = ECirrovaRoleProviderKind::Wheel;
			FrontRightOverride.StableId = 18;
			Component->RoleProviderBindings.Add(FrontRightOverride);
			TArray<FCirrovaDefinitionDiagnostic> OverrideApplyDiags;
			const bool bOverrideApplied = Component->TryApplyVehicleDefinition(Asset, OverrideApplyDiags);
			AddCheck(
				bOverrideApplied && CountDefinitionErrors(OverrideApplyDiags) == 0,
				TEXT("T117 同值实例覆盖后重新应用定义失败")
			);
			bEffectiveOk = Component->TryGetEffectiveRoleBinding(RoleFrontRight, Effective);
			AddCheck(
				bEffectiveOk
					&& Effective.Source == ECirrovaBindingSource::InstanceOverride
					&& Effective.Binding.StableId == 18,
				FString::Printf(
					TEXT("T117 FrontRight 实例覆盖来源异常：查询=%d 来源=%d 稳定标识=%lld"),
					bEffectiveOk ? 1 : 0,
					static_cast<int32>(Effective.Source),
					static_cast<long long>(Effective.Binding.StableId)
				)
			);
			Component->RoleProviderBindings = SavedBindings;
			AddMetric(TEXT("t117_override_same_value_apply"), bOverrideApplied ? 1.0 : 0.0);

			const uint64 HashBeforeIdempotent = Component->GetResolvedSettingsHash();
			const int64 RevisionBeforeIdempotent = Component->GetAppliedModuleRevision();
			const FCirrovaRoleTopologySnapshot TopologyBeforeIdempotent =
				Component->GetRoleTopologySnapshot();
			TArray<FCirrovaDefinitionDiagnostic> IdempotentDiags;
			const bool bIdempotent = Component->TryApplyVehicleDefinition(Asset, IdempotentDiags);
			AddCheck(
				bIdempotent && CountDefinitionErrors(IdempotentDiags) == 0,
				TEXT("T117 幂等重复应用有效定义失败")
			);
			FCirrovaWheelRoleSample IdemRaw;
			FCirrovaWheelRoleSample IdemPres;
			AddCheck(
				Component->ReadWheelRoleRaw(AppliedHandle, IdemRaw)
						== ECirrovaRoleQueryResult::SampleValid
					&& Component->ReadWheelRolePresentation(AppliedHandle, IdemPres)
						== ECirrovaRoleQueryResult::SampleValid,
				TEXT("T117 幂等重置应用使原有句柄样本失效（发生了重建）")
			);
			const uint64 HashAfterIdempotent = Component->GetResolvedSettingsHash();
			const int64 RevisionAfterIdempotent = Component->GetAppliedModuleRevision();
			const FCirrovaRoleTopologySnapshot TopologyAfterIdempotent =
				Component->GetRoleTopologySnapshot();
			AddCheck(
				HashAfterIdempotent == HashBeforeIdempotent,
				TEXT("T117 幂等重置应用改变了设置哈希")
			);
			AddCheck(
				RevisionAfterIdempotent == RevisionBeforeIdempotent,
				TEXT("T117 幂等重置应用改变了模块修订")
			);
			AddCheck(
				TopologyEqual(TopologyAfterIdempotent, TopologyBeforeIdempotent),
				TEXT("T117 幂等重置应用改变了拓扑计数")
			);
			FCirrovaRoleHandle ResolvedAgain;
			const ECirrovaRoleQueryResult ResolveAgain = Component->ResolveWheelRole(
				RoleFrontLeft,
				ResolvedAgain
			);
			AddCheck(
				ResolveAgain == ECirrovaRoleQueryResult::HandleResolved
					&& HandlesEqual(ResolvedAgain, AppliedHandle),
				TEXT("T117 幂等重置应用后 FrontLeft 句柄身份变化")
			);
			AddMetric(TEXT("t117_idempotent_before_revision"), static_cast<double>(RevisionBeforeIdempotent));
			AddMetric(TEXT("t117_idempotent_after_revision"), static_cast<double>(RevisionAfterIdempotent));
			AddMetric(TEXT("t117_idempotent_before_hash"), static_cast<double>(HashBeforeIdempotent));
			AddMetric(TEXT("t117_idempotent_after_hash"), static_cast<double>(HashAfterIdempotent));
			AddMetric(TEXT("t117_idempotent_before_topo_edges"), TopologyBeforeIdempotent.GraphEdgeCount);
			AddMetric(TEXT("t117_idempotent_after_topo_edges"), TopologyAfterIdempotent.GraphEdgeCount);

			{
				FString ErrorText;
				const TArray<FCirrovaModuleConfig> EmptyModules;
				const bool bSetModules = Component->TrySetModules(EmptyModules, ErrorText);
				AddCheck(
					!bSetModules && !ErrorText.IsEmpty(),
					TEXT("T117 资产模式 TrySetModules 未按预期拒绝")
				);
				AddMetric(TEXT("t117_write_gate_modules_rejected"), bSetModules ? 0.0 : 1.0);

				const FCirrovaModuleGraphDocument EmptyModuleGraph;
				FString ModuleGraphError;
				const bool bSetModuleGraph =
					Component->TrySetModuleGraph(EmptyModuleGraph, ModuleGraphError);
				AddCheck(
					!bSetModuleGraph && !ModuleGraphError.IsEmpty(),
					TEXT("T117 资产模式 TrySetModuleGraph 未按预期拒绝")
				);
				AddMetric(TEXT("t117_write_gate_module_graph_rejected"), bSetModuleGraph ? 0.0 : 1.0);

				const FCirrovaControlGraphDocument EmptyControlGraph;
				FString ControlGraphError;
				const bool bSetControlGraph =
					Component->TrySetControlGraph(EmptyControlGraph, ControlGraphError);
				AddCheck(
					!bSetControlGraph && !ControlGraphError.IsEmpty(),
					TEXT("T117 资产模式 TrySetControlGraph 未按预期拒绝")
				);
				AddMetric(TEXT("t117_write_gate_control_graph_rejected"), bSetControlGraph ? 0.0 : 1.0);
			}

			AddCheck(Component->HasActiveVehicleDefinition(), TEXT("T117 写入口拒绝后资产模式丢失"));
			AddCheck(
				Component->GetActiveVehicleDefinition() == Asset,
				TEXT("T117 写入口拒绝后生效定义变化")
			);
			AddCheck(
				Component->GetResolvedSettingsHash() == HashAfterIdempotent,
				TEXT("T117 写入口拒绝后设置哈希变化")
			);
			AddCheck(
				Component->GetAppliedModuleRevision() == RevisionAfterIdempotent,
				TEXT("T117 写入口拒绝后模块修订变化")
			);
			AddCheck(
				TopologyEqual(Component->GetRoleTopologySnapshot(), TopologyAfterIdempotent),
				TEXT("T117 写入口拒绝后拓扑计数变化")
			);
			{
				FCirrovaWheelRoleSample CheckSample;
				AddCheck(
					Component->ReadWheelRoleRaw(AppliedHandle, CheckSample)
							== ECirrovaRoleQueryResult::SampleValid
						&& Component->ReadWheelRolePresentation(AppliedHandle, CheckSample)
							== ECirrovaRoleQueryResult::SampleValid,
					TEXT("T117 写入口拒绝后运行句柄失效")
				);
			}

			const FCirrovaControlGraphDocument ControlDocument = MakeMinimalControlGraphDocument();
			FString ValidateError;
			AddCheck(
				ControlDocument.Validate(ValidateError),
				FString::Printf(TEXT("T117 最小控制图结构校验失败：%s"), *ValidateError)
			);
			FCirrovaControlGraph CompileProbe;
			FString CompileError;
			AddCheck(
				CompileProbe.Compile(ControlDocument, CompileError),
				FString::Printf(TEXT("T117 最小控制图编译失败：%s"), *CompileError)
			);

			SavedUseControlGraph = Asset->bUseControlGraph;
			SavedControlGraph = Asset->ControlGraph;
			Asset->bUseControlGraph = true;
			Asset->ControlGraph = ControlDocument;
			TArray<FCirrovaDefinitionDiagnostic> ControlDiags;
			const bool bControlApplied = Component->TryApplyVehicleDefinition(Asset, ControlDiags);
			AddCheck(
				bControlApplied && CountDefinitionErrors(ControlDiags) == 0,
				TEXT("T117 应用含控制图定义失败")
			);
			AddMetric(TEXT("t117_control_apply_ok"), bControlApplied ? 1.0 : 0.0);
			if (!bControlApplied)
			{
				FailAndCleanup(TEXT(""));
				return false;
			}
			AddCheck(Component->HasControlGraph(), TEXT("T117 应用含控制图定义后 HasControlGraph 为假"));
			AddCheck(
				Component->GetActiveVehicleDefinition() == Asset
					&& Component->HasActiveVehicleDefinition(),
				TEXT("T117 应用控制图后生效定义异常")
			);

			FCirrovaRoleHandle ResolvedControl;
			const ECirrovaRoleQueryResult ControlResolve = Component->ResolveWheelRole(
				RoleFrontLeft,
				ResolvedControl
			);
			AddCheck(
				ControlResolve == ECirrovaRoleQueryResult::HandleResolved
					&& ResolvedControl.ProviderStableId == 17,
				FString::Printf(
					TEXT("T117 控制图应用后解析 FrontLeft 返回 %s 或稳定标识 %lld"),
					*RoleQueryResultText(ControlResolve),
					static_cast<long long>(ResolvedControl.ProviderStableId)
				)
			);
			if (ControlResolve != ECirrovaRoleQueryResult::HandleResolved)
			{
				FailAndCleanup(TEXT(""));
				return false;
			}
			ControlHandle = ResolvedControl;
			return true;
		}

		void EvaluateControlGraphPhase(UCirrovaVehicleComponent* Component)
		{
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T117 控制图阶段组件缺失"));
				return;
			}

			AddCheck(Component->HasControlGraph(), TEXT("T117 控制图未保持生效"));
			float OutputValue = 0.0f;
			const bool bGotOutput = Component->GetControlOutput(
				T117ControlOutputStableId,
				OutputValue
			);
			AddCheck(
				bGotOutput
					&& FMath::IsFinite(OutputValue)
					&& FMath::IsNearlyEqual(OutputValue, 1.0f, 1e-3f),
				FString::Printf(
					TEXT("T117 控制图输出读取失败或值 %.6f != 1"),
					OutputValue
				)
			);
			AddMetric(TEXT("t117_control_output_ok"), bGotOutput ? 1.0 : 0.0);
			AddMetric(TEXT("t117_control_output_value"), OutputValue);

			FCirrovaWheelRoleSample TempSample;
			AddCheck(
				Component->ReadWheelRoleRaw(AppliedHandle, TempSample)
						== ECirrovaRoleQueryResult::StaleHandle
					&& Component->ReadWheelRolePresentation(AppliedHandle, TempSample)
						== ECirrovaRoleQueryResult::StaleHandle,
				TEXT("T117 应用控制图重建后上一代句柄未失效")
			);

			CheckRoleSampleMatchesTelemetry(
				Component,
				ControlHandle,
				false,
				TEXT("T117 控制图定义")
			);
			CheckRoleSampleMatchesTelemetry(
				Component,
				ControlHandle,
				true,
				TEXT("T117 控制图定义")
			);
			AddMetric(TEXT("t117_control_generation"), ControlHandle.VehicleGeneration);
			AddMetric(TEXT("t117_control_layout_id"), static_cast<double>(ControlHandle.LayoutId));
			AddMetric(TEXT("t117_control_slot"), ControlHandle.WheelSlot);

			CurrentAssetHandle = ControlHandle;
		}

		void BeginErrorAssetPhase(
			UCirrovaVehicleComponent* Component,
			ACirrovaTestDefinitionActorA* Actor
		)
		{
			UCirrovaVehicleDefinition* Asset = Definition.Get();
			if (!IsValid(Component) || !IsValid(Actor) || !Asset || Asset->WheelConfigs.Num() == 0)
			{
				FailAndCleanup(TEXT("T117 非法资产检查前夹具缺失"));
				return;
			}

			AddCheck(
				Component->HasActiveVehicleDefinition()
					&& Component->GetActiveVehicleDefinition() == Asset,
				TEXT("T117 非法资产检查前未处于预期资产模式")
			);
			ErrorBaselineHash = Component->GetResolvedSettingsHash();
			ErrorBaselineRevision = Component->GetAppliedModuleRevision();
			ErrorBaselineTopology = Component->GetRoleTopologySnapshot();
			CurrentAssetHandle = Component->GetActiveVehicleDefinition() == Asset
				? (ControlHandle.IsSet() ? ControlHandle : AppliedHandle)
				: CurrentAssetHandle;

			FCirrovaWheelRoleSample BeforeSample;
			AddCheck(
				Component->ReadWheelRoleRaw(CurrentAssetHandle, BeforeSample)
						== ECirrovaRoleQueryResult::SampleValid
					&& Component->ReadWheelRolePresentation(CurrentAssetHandle, BeforeSample)
						== ECirrovaRoleQueryResult::SampleValid,
				TEXT("T117 非法资产检查前当前句柄样本无效")
			);

			const float SavedRadius = Asset->WheelConfigs[0].Radius;
			Asset->WheelConfigs[0].Radius = 0.0f;
			TArray<FCirrovaDefinitionDiagnostic> BadDiags;
			const bool bBadApplied = Component->TryApplyVehicleDefinition(Asset, BadDiags);
			Asset->WheelConfigs[0].Radius = SavedRadius;

			AddCheck(!bBadApplied, TEXT("T117 资产模式下非法定义意外应用成功"));
			AddCheck(
				HasDefinitionDiagnostic(BadDiags, FName(TEXT("Definition.WheelConfigInvalid"))),
				TEXT("T117 资产模式下非法定义诊断缺失")
			);
			AddCheck(
				Component->HasActiveVehicleDefinition(),
				TEXT("T117 资产模式下失败应用关闭了资产模式")
			);
			AddCheck(
				Component->GetActiveVehicleDefinition() == Asset,
				TEXT("T117 资产模式下失败应用改变了生效定义")
			);
			FCirrovaWheelRoleSample AfterSample;
			AddCheck(
				Component->ReadWheelRoleRaw(CurrentAssetHandle, AfterSample)
						== ECirrovaRoleQueryResult::SampleValid
					&& Component->ReadWheelRolePresentation(CurrentAssetHandle, AfterSample)
						== ECirrovaRoleQueryResult::SampleValid,
				TEXT("T117 资产模式下失败应用使当前句柄失效")
			);
			AddCheck(
				Component->GetResolvedSettingsHash() == ErrorBaselineHash,
				TEXT("T117 资产模式下失败应用改变了设置哈希")
			);
			AddCheck(
				Component->GetAppliedModuleRevision() == ErrorBaselineRevision,
				TEXT("T117 资产模式下失败应用改变了模块修订")
			);
			AddCheck(
				TopologyEqual(Component->GetRoleTopologySnapshot(), ErrorBaselineTopology),
				TEXT("T117 资产模式下失败应用改变了拓扑计数")
			);
			const TArray<FCirrovaDefinitionDiagnostic> StoredDiags =
				Component->GetDefinitionDiagnostics();
			AddCheck(
				CountDefinitionErrors(StoredDiags) > 0
					&& HasDefinitionDiagnostic(
						StoredDiags,
						FName(TEXT("Definition.WheelConfigInvalid"))
					),
				TEXT("T117 资产模式下失败应用未记录 Error 诊断")
			);
			AddMetric(TEXT("t117_bad_asset_diag_count"), BadDiags.Num());
			AddMetric(TEXT("t117_bad_asset_stored_error_count"), CountDefinitionErrors(StoredDiags));
			AddMetric(TEXT("t117_bad_asset_rejected"), bBadApplied ? 0.0 : 1.0);
			AddMetric(TEXT("t117_bad_asset_hash"), static_cast<double>(ErrorBaselineHash));

			Actor->SetInputs(0.5f, 0.0f, 0.0f, 1);
			Actor->KeepAwake();
			MotionStartLocation = FVector::ZeroVector;
			MotionStartVelocity = FVector::ZeroVector;
			if (UPrimitiveComponent* Chassis = Actor->GetChassis())
			{
				MotionStartLocation = Chassis->GetComponentLocation();
				MotionStartVelocity = Chassis->GetPhysicsLinearVelocity();
			}
			AddCheck(
				IsFiniteVector(MotionStartLocation) && IsFiniteVector(MotionStartVelocity),
				TEXT("T117 非法资产尝试前车辆位置或速度非有限")
			);
			AddMetric(
				TEXT("t117_bad_asset_start_speed_mps"),
				static_cast<float>(MotionStartVelocity.Size()) * 0.01f
			);
			bMotionAllFinite = true;
			MaxMotionSpeedMps = 0.0f;
			MotionFrames = 0;
		}

		void TrackMotionTick(ACirrovaTestDefinitionActorA* Actor)
		{
			if (!IsValid(Actor)) { bMotionAllFinite = false; return; }
			UPrimitiveComponent* Chassis = Actor->GetChassis();
			if (!Chassis) { bMotionAllFinite = false; return; }
			Actor->KeepAwake();
			const FVector Location = Chassis->GetComponentLocation();
			const FVector Velocity = Chassis->GetPhysicsLinearVelocity();
			if (!IsFiniteVector(Location) || !IsFiniteVector(Velocity))
			{
				bMotionAllFinite = false;
			}
			const float SpeedMps = static_cast<float>(Velocity.Size()) * 0.01f;
			if (FMath::IsFinite(SpeedMps))
			{
				MaxMotionSpeedMps = FMath::Max(MaxMotionSpeedMps, SpeedMps);
			}
			++MotionFrames;
		}

		void EvaluateMotionAndClearPhase(
			UCirrovaVehicleComponent* Component,
			ACirrovaTestDefinitionActorA* Actor
		)
		{
			UCirrovaVehicleDefinition* Asset = Definition.Get();
			if (!IsValid(Component) || !IsValid(Actor) || !Asset)
			{
				FailAndCleanup(TEXT("T117 运动与清除阶段夹具缺失"));
				return;
			}

			UPrimitiveComponent* Chassis = Actor->GetChassis();
			const FVector EndLocation = Chassis ? Chassis->GetComponentLocation() : FVector::ZeroVector;
			const FVector EndVelocity = Chassis ? Chassis->GetPhysicsLinearVelocity() : FVector::ZeroVector;
			const bool bEndFinite = IsFiniteVector(EndLocation) && IsFiniteVector(EndVelocity);
			const float DisplacementM = static_cast<float>(
				(EndLocation - MotionStartLocation).Size2D()
			) * 0.01f;
			const float SpeedMps = static_cast<float>(EndVelocity.Size()) * 0.01f;
			AddCheck(MotionFrames > 0 && bMotionAllFinite && bEndFinite, FString::Printf(
				TEXT("T117 非法资产尝试后的运动采样出现非有限值（帧 %d）"),
				MotionFrames
			));
			AddCheck(DisplacementM >= T117MinDisplacementM, FString::Printf(
				TEXT("T117 非法资产尝试后车辆未继续运动：位移 %.3f m"),
				DisplacementM
			));
			AddCheck(SpeedMps >= T117MinSpeedMps || MaxMotionSpeedMps >= T117MinSpeedMps, FString::Printf(
				TEXT("T117 非法资产尝试后车辆速度过低：当前 %.3f m/s 峰值 %.3f m/s"),
				SpeedMps,
				MaxMotionSpeedMps
			));
			AddMetric(TEXT("t117_motion_displacement_m"), DisplacementM);
			AddMetric(TEXT("t117_motion_speed_mps"), SpeedMps);
			AddMetric(TEXT("t117_motion_max_speed_mps"), MaxMotionSpeedMps);
			AddMetric(TEXT("t117_motion_frames"), MotionFrames);

			AddCheck(
				Component->HasActiveVehicleDefinition()
					&& Component->GetActiveVehicleDefinition() == Asset,
				TEXT("T117 运动后资产模式状态异常")
			);
			AddCheck(
				Component->GetResolvedSettingsHash() == ErrorBaselineHash
					&& Component->GetAppliedModuleRevision() == ErrorBaselineRevision
					&& TopologyEqual(Component->GetRoleTopologySnapshot(), ErrorBaselineTopology),
				TEXT("T117 非法资产尝试后的运行期设置/修订/拓扑发生变化")
			);
			FCirrovaWheelRoleSample MovingSample;
			AddCheck(
				Component->ReadWheelRoleRaw(CurrentAssetHandle, MovingSample)
						== ECirrovaRoleQueryResult::SampleValid
					&& Component->ReadWheelRolePresentation(CurrentAssetHandle, MovingSample)
						== ECirrovaRoleQueryResult::SampleValid,
				TEXT("T117 运动后当前资产句柄样本失效")
			);

			TArray<FCirrovaDefinitionDiagnostic> ConfirmDiags;
			const bool bConfirmed = Component->TryApplyVehicleDefinition(Asset, ConfirmDiags);
			AddCheck(
				bConfirmed && CountDefinitionErrors(ConfirmDiags) == 0,
				TEXT("T117 恢复合法定义后重新应用失败")
			);

			TArray<FCirrovaDefinitionDiagnostic> ClearDiags;
			const bool bCleared = Component->TryClearVehicleDefinition(ClearDiags);
			AddCheck(bCleared, TEXT("T117 清除载具定义失败"));
			AddCheck(CountDefinitionErrors(ClearDiags) == 0, FString::Printf(
				TEXT("T117 清除载具定义产生 %d 条 Error 诊断"),
				CountDefinitionErrors(ClearDiags)
			));
			AddMetric(TEXT("t117_clear_ok"), bCleared ? 1.0 : 0.0);
			AddMetric(TEXT("t117_clear_diag_count"), ClearDiags.Num());
			if (!bCleared)
			{
				FailAndCleanup(TEXT(""));
				return;
			}

			AddCheck(
				!Component->HasActiveVehicleDefinition(),
				TEXT("T117 清除定义后仍处于资产模式")
			);
			AddCheck(
				Component->GetActiveVehicleDefinition() == nullptr,
				TEXT("T117 清除定义后生效定义不为空")
			);
			AddCheck(
				CountDefinitionErrors(Component->GetDefinitionDiagnostics()) == 0,
				TEXT("T117 清除定义后仍保留 Error 诊断")
			);
			AddCheck(
				WheelConfigsExactEqual(Component->WheelConfigs, OldWheelConfigs),
				TEXT("T117 清除定义后轮配置与旧基线不一致")
			);
			AddCheck(
				Component->GetResolvedSettingsHash() == OldSettingsHash,
				FString::Printf(
					TEXT("T117 清除定义后设置哈希变化：基线 %llu 当前 %llu"),
					static_cast<unsigned long long>(OldSettingsHash),
					static_cast<unsigned long long>(Component->GetResolvedSettingsHash())
				)
			);
			AddCheck(!Component->HasControlGraph(), TEXT("T117 清除定义后控制图未恢复为空"));
			AddCheck(
				RoleDeclarationsEqual(Component->RoleDeclarations, OldRoleDeclarations),
				TEXT("T117 清除定义后旧角色声明未恢复")
			);
			AddCheck(
				RoleProviderBindingsEqual(Component->RoleProviderBindings, OldRoleProviderBindings),
				TEXT("T117 清除定义后旧角色映射未恢复")
			);

			FCirrovaWheelRoleSample StaleSample;
			AddCheck(
				Component->ReadWheelRoleRaw(CurrentAssetHandle, StaleSample)
						== ECirrovaRoleQueryResult::StaleHandle
					&& Component->ReadWheelRolePresentation(CurrentAssetHandle, StaleSample)
						== ECirrovaRoleQueryResult::StaleHandle,
				TEXT("T117 清除定义重建后资产模式句柄未失效")
			);

			TArray<FCirrovaDefinitionDiagnostic> ClearAgainDiags;
			const bool bClearedAgain = Component->TryClearVehicleDefinition(ClearAgainDiags);
			AddCheck(
				bClearedAgain && CountDefinitionErrors(ClearAgainDiags) == 0,
				TEXT("T117 无资产激活时重复清除定义失败")
			);
			AddCheck(
				!Component->HasActiveVehicleDefinition()
					&& Component->GetActiveVehicleDefinition() == nullptr,
				TEXT("T117 重复清除定义改变了资产状态")
			);
			AddCheck(
				Component->GetResolvedSettingsHash() == OldSettingsHash,
				TEXT("T117 重复清除定义改变了设置哈希")
			);
			AddCheck(
				WheelConfigsExactEqual(Component->WheelConfigs, OldWheelConfigs),
				TEXT("T117 重复清除定义改变了轮配置")
			);

			FCirrovaRoleHandle Resolved;
			const ECirrovaRoleQueryResult ResolveResult = Component->ResolveWheelRole(
				RoleFrontLeft,
				Resolved
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::HandleResolved
					&& Resolved.ProviderStableId == 17,
				FString::Printf(
					TEXT("T117 清除定义后解析旧 FrontLeft 返回 %s 或稳定标识 %lld"),
					*RoleQueryResultText(ResolveResult),
					static_cast<long long>(Resolved.ProviderStableId)
				)
			);
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved)
			{
				FailAndCleanup(TEXT(""));
				return;
			}
			ClearedHandle = Resolved;
			AddMetric(TEXT("t117_cleared_generation"), ClearedHandle.VehicleGeneration);
			AddMetric(TEXT("t117_cleared_layout_id"), static_cast<double>(ClearedHandle.LayoutId));
			AddMetric(TEXT("t117_cleared_slot"), ClearedHandle.WheelSlot);
			AddMetric(TEXT("t117_cleared_hash"), static_cast<double>(Component->GetResolvedSettingsHash()));
		}

		void EvaluateClearedPhase(UCirrovaVehicleComponent* Component)
		{
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T117 清除定义后评估组件缺失"));
				return;
			}

			CheckRoleSampleMatchesTelemetry(
				Component,
				ClearedHandle,
				false,
				TEXT("T117 清除定义后")
			);
			CheckRoleSampleMatchesTelemetry(
				Component,
				ClearedHandle,
				true,
				TEXT("T117 清除定义后")
			);

			FCirrovaWheelRoleSample RawSample;
			if (Component->ReadWheelRoleRaw(ClearedHandle, RawSample)
				== ECirrovaRoleQueryResult::SampleValid)
			{
				AddMetric(TEXT("t117_cleared_sample_steer_deg"), RawSample.SteerAngleDegrees);
				AddMetric(TEXT("t117_cleared_sample_spin_rad"), RawSample.SpinAngleRad);
				AddMetric(TEXT("t117_cleared_sample_travel_m"), RawSample.TravelM);
			}

			AddCheck(
				Component->GetResolvedSettingsHash() == OldSettingsHash,
				TEXT("T117 清除定义样本有效后设置哈希与旧基线不一致")
			);
			AddCheck(
				!Component->HasActiveVehicleDefinition()
					&& Component->GetActiveVehicleDefinition() == nullptr,
				TEXT("T117 清除定义样本有效后资产状态异常")
			);
			{
				FCirrovaRoleHandle ResolvedAgain;
				const ECirrovaRoleQueryResult ResolveAgain = Component->ResolveWheelRole(
					RoleFrontLeft,
					ResolvedAgain
				);
				AddCheck(
					ResolveAgain == ECirrovaRoleQueryResult::HandleResolved
						&& ResolvedAgain.ProviderStableId == 17
						&& HandlesEqual(ResolvedAgain, ClearedHandle),
					FString::Printf(
						TEXT("T117 清除定义样本有效后重新解析 FrontLeft 返回 %s 或句柄变化"),
						*RoleQueryResultText(ResolveAgain)
					)
				);
			}
			AddCheck(
				RoleDeclarationsEqual(Component->RoleDeclarations, OldRoleDeclarations),
				TEXT("T117 清除定义样本有效后旧角色声明不一致")
			);
			AddCheck(
				RoleProviderBindingsEqual(Component->RoleProviderBindings, OldRoleProviderBindings),
				TEXT("T117 清除定义样本有效后旧角色映射不一致")
			);

			FCirrovaEffectiveRoleBinding Effective;
			const bool bEffective = Component->TryGetEffectiveRoleBinding(RoleFrontLeft, Effective);
			AddCheck(
				bEffective
					&& Effective.Source == ECirrovaBindingSource::ComponentLegacy
					&& Effective.Binding.StableId == 17,
				FString::Printf(
					TEXT("T117 清除定义后 FrontLeft 有效绑定异常：查询=%d 来源=%d 稳定标识=%lld"),
					bEffective ? 1 : 0,
					static_cast<int32>(Effective.Source),
					static_cast<long long>(Effective.Binding.StableId)
				)
			);

			Component->RoleMountBindings = OriginalMountBindings;
			if (UCirrovaVehicleDefinition* Asset = Definition.Get())
			{
				Asset->bUseControlGraph = SavedUseControlGraph;
				Asset->ControlGraph = SavedControlGraph;
			}
			AddMetric(TEXT("t117_final_settings_hash"), static_cast<double>(Component->GetResolvedSettingsHash()));

			CompleteAndCleanup(TEXT("T117 定义契约校验、应用、幂等与清除恢复自洽"));
		}

		EPhase Phase = EPhase::Initializing;
		float PhaseStartElapsed = 0.0f;

		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<AActor> OwnedActor;
		TArray<TWeakObjectPtr<AActor>> ExtraActors;
		FTransform GroundTransform;
		FTransform ExtraSpawnTransform;

		TArray<FCirrovaRoleMountBinding> OriginalMountBindings;
		TArray<FCirrovaRoleDeclaration> OriginalLegacyDeclarations;
		TArray<FCirrovaRoleProviderBinding> OriginalLegacyProviderBindings;
		TArray<FCirrovaRoleMountBinding> ProbeSavedMounts;
		TArray<FCirrovaWheelConfig> ProbeLegacyWheelConfigs;
		uint64 ProbeLegacyHash = 0;

		FVector FrontLeftComponentLocalExpected = FVector::ZeroVector;
		bool bHaveFrontLeftComponentLocal = false;

		TArray<FCirrovaWheelConfig> OldWheelConfigs;
		TArray<FCirrovaRoleDeclaration> OldRoleDeclarations;
		TArray<FCirrovaRoleProviderBinding> OldRoleProviderBindings;
		uint64 OldSettingsHash = 0;
		int64 OldAppliedModuleRevision = 0;
		FCirrovaRoleTopologySnapshot OldTopology;

		FCirrovaRoleHandle OldHandle;
		FCirrovaRoleHandle AppliedHandle;
		FCirrovaRoleHandle ControlHandle;
		FCirrovaRoleHandle ClearedHandle;
		FCirrovaRoleHandle CurrentAssetHandle;

		uint64 ErrorBaselineHash = 0;
		int64 ErrorBaselineRevision = 0;
		FCirrovaRoleTopologySnapshot ErrorBaselineTopology;
		FVector MotionStartLocation = FVector::ZeroVector;
		FVector MotionStartVelocity = FVector::ZeroVector;
		bool bMotionAllFinite = true;
		float MaxMotionSpeedMps = 0.0f;
		int32 MotionFrames = 0;

		bool SavedUseControlGraph = false;
		FCirrovaControlGraphDocument SavedControlGraph;
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateDefinitionScenario(const FString& Name)
{
	if (Name == TEXT("T117")) { return MakeUnique<FT117DefinitionContractScenario>(); }
	return nullptr;
}
