#include "CirrovaTestScenarios.h"

#include "CirrovaModuleGraphDocument.h"
#include "CirrovaObservation.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleTelemetry.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
#pragma region 常量与通用辅助

	constexpr float T119LayoutTimeoutSeconds = 5.0f;
	constexpr float T119SampleWaitTimeoutSeconds = 4.0f;
	constexpr float T119MotionSeconds = 0.5f;
	constexpr float T119TravelTolerance = 1e-3f;

	constexpr int32 T119OldStableIdBase = 17;
	constexpr int32 T119WheelCount = 4;
	constexpr int64 T119AssemblyId = 119;
	constexpr int64 T119SourceStableId = 1;
	constexpr int64 T119ModuleStableId = 10;
	constexpr int64 T119EdgeStableId = 101;
	constexpr float T119ThrustN = 100.0f;

	const FName T119RoleFrontLeft(TEXT("FrontLeft"));
	const FName T119BoostChannel(TEXT("T119Boost"));

	const TCHAR* RoleQueryResultText(const ECirrovaRoleQueryResult Result)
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

	int32 CountDefinitionErrors(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
	{
		int32 Count = 0;
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Error) { ++Count; }
		}
		return Count;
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

	bool IsFiniteVector(const FVector& Value)
	{
		return FMath::IsFinite(Value.X)
			&& FMath::IsFinite(Value.Y)
			&& FMath::IsFinite(Value.Z);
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

	bool IsRoleSampleFinite(const FCirrovaWheelRoleSample& Sample)
	{
		return FMath::IsFinite(Sample.TravelM)
			&& FMath::IsFinite(Sample.SteerAngleDegrees)
			&& FMath::IsFinite(Sample.SpinAngleRad)
			&& FMath::IsFinite(Sample.SampleTimeSeconds);
	}

	FCirrovaModuleGraphDocument MakeT119ModuleGraphDocument()
	{
		FCirrovaModuleGraphDocument Document;
		Document.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
		Document.AssemblyId = T119AssemblyId;

		FCirrovaGraphSource& Source = Document.Sources.AddDefaulted_GetRef();
		Source.StableId = T119SourceStableId;
		Source.Channel = T119BoostChannel;

		FCirrovaGraphModule& Module = Document.Modules.AddDefaulted_GetRef();
		Module.StableId = T119ModuleStableId;
		Module.TypeId = FName(TEXT("Thruster"));
		Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
		Module.LocalTransform = FTransform::Identity;
		Module.Parameters.Add(FName(TEXT("ThrustN")), T119ThrustN);

		FCirrovaGraphEdge& Edge = Document.Edges.AddDefaulted_GetRef();
		Edge.StableId = T119EdgeStableId;
		Edge.Source.NodeId = T119SourceStableId;
		Edge.Source.Port = CirrovaModuleGraph::SourcePort;
		Edge.Target.NodeId = T119ModuleStableId;
		Edge.Target.Port = CirrovaModuleGraph::SinkPort;
		return Document;
	}

#pragma endregion

#pragma region T119 定义模块图自动化测试

	class FT119DefinitionGraphScenario final : public FCirrovaTestScenario
	{
	public:
		FT119DefinitionGraphScenario()
			: FCirrovaTestScenario(TEXT("T119"), 25.0f)
		{
		}

		~FT119DefinitionGraphScenario() override
		{
			if (AActor* Actor = OwnedActor.Get())
			{
				if (IsValid(Actor)) { Actor->Destroy(); }
			}
			OwnedActor.Reset();
		}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			UWorld* World = Harness.GetWorld();
			if (!World)
			{
				FailAndCleanup(TEXT("T119 缺少测试世界"));
				return;
			}

			GraphDocument = MakeT119ModuleGraphDocument();
			FString GraphError;
			const bool bGraphValid = GraphDocument.Validate(GraphError);
			AddCheck(
				bGraphValid && GraphError.IsEmpty(),
				FString::Printf(TEXT("T119 最小模块图预检失败：%s"), *GraphError)
			);
			AddMetric(TEXT("t119_graph_valid"), bGraphValid ? 1.0 : 0.0);
			AddMetric(TEXT("t119_graph_sources"), GraphDocument.Sources.Num());
			AddMetric(TEXT("t119_graph_modules"), GraphDocument.Modules.Num());
			AddMetric(TEXT("t119_graph_edges"), GraphDocument.Edges.Num());
			AddMetric(TEXT("t119_graph_anchors"), GraphDocument.Anchors.Num());
			if (!bGraphValid)
			{
				FailAndCleanup(TEXT(""));
				return;
			}

			GroundTransform = Harness.MakeFlatGround(Harness.GetTestOrigin(), 500.0f);
			if (!Harness.SpawnGround(GroundTransform))
			{
				FailAndCleanup(TEXT("T119 地面创建失败"));
				return;
			}

			FCirrovaTestDefinitionActorSetup Setup;
			Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (int32 Index = 0; Index < Vehicle.WheelConfigs.Num() && Index < T119WheelCount; ++Index)
				{
					Vehicle.WheelConfigs[Index].StableId = T119OldStableIdBase + Index;
				}

				Vehicle.RoleDeclarations.Reset();
				FCirrovaRoleDeclaration Declaration;
				Declaration.RoleName = T119RoleFrontLeft;
				Declaration.Type = ECirrovaRoleType::Wheel;
				Vehicle.RoleDeclarations.Add(Declaration);

				Vehicle.RoleProviderBindings.Reset();
				FCirrovaRoleProviderBinding Binding;
				Binding.RoleName = T119RoleFrontLeft;
				Binding.ProviderKind = ECirrovaRoleProviderKind::Wheel;
				Binding.StableId = T119OldStableIdBase;
				Vehicle.RoleProviderBindings.Add(Binding);

				CirrovaTestDefinition::SetDefaultMountBindings(Vehicle, true);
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
				FailAndCleanup(TEXT("T119 定义夹具 Actor 创建失败"));
				return;
			}
			Actor->Configure(Setup);
			Actor->FinishSpawning(VehicleTransform);
			OwnedActor = Actor;

			UCirrovaVehicleComponent* Component = Actor->GetVehicleComponent();
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T119 夹具组件缺失"));
				return;
			}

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
				FailAndCleanup(TEXT("T119 测试夹具 Actor 或组件丢失"));
				return;
			}

			const float PhaseTime = Elapsed - PhaseStartElapsed;
			switch (Phase)
			{
			case EPhase::Initializing:
			{
				if (Component->GetWheelStableId(0) == -1)
				{
					if (PhaseTime > T119LayoutTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T119 初始物理布局未就绪"));
					}
					return;
				}

				AddCheck(Component->WheelConfigs.Num() == T119WheelCount, FString::Printf(
					TEXT("T119 旧配置轮数量 %d != %d"),
					Component->WheelConfigs.Num(),
					T119WheelCount
				));
				for (int32 WheelIndex = 0; WheelIndex < T119WheelCount; ++WheelIndex)
				{
					AddCheck(
						Component->GetWheelStableId(WheelIndex) == T119OldStableIdBase + WheelIndex,
						FString::Printf(
							TEXT("T119 旧配置槽位 %d 稳定标识 %d != %d"),
							WheelIndex,
							Component->GetWheelStableId(WheelIndex),
							T119OldStableIdBase + WheelIndex
						)
					);
				}
				AddCheck(!Component->HasActiveVehicleDefinition(), TEXT("T119 旧基线不应处于资产模式"));
				AddCheck(Component->GetActiveVehicleDefinition() == nullptr, TEXT("T119 旧基线生效定义不为空"));
				AddCheck(!Component->HasControlGraph(), TEXT("T119 旧基线不应存在控制图"));

				FCirrovaRoleHandle Resolved;
				const ECirrovaRoleQueryResult ResolveResult = Component->ResolveWheelRole(
					T119RoleFrontLeft,
					Resolved
				);
				AddCheck(
					ResolveResult == ECirrovaRoleQueryResult::HandleResolved,
					FString::Printf(
						TEXT("T119 旧基线解析 FrontLeft 返回 %s，期望 HandleResolved"),
						RoleQueryResultText(ResolveResult)
					)
				);
				AddMetric(
					TEXT("t119_old_role_resolve_result"),
					static_cast<double>(static_cast<int32>(ResolveResult))
				);
				if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved)
				{
					FailAndCleanup(TEXT(""));
					return;
				}
				AddCheck(
					Resolved.ProviderStableId == T119OldStableIdBase,
					FString::Printf(
						TEXT("T119 旧基线 FrontLeft 稳定标识 %lld != %d"),
						static_cast<long long>(Resolved.ProviderStableId),
						T119OldStableIdBase
					)
				);
				OldHandle = Resolved;
				AddMetric(TEXT("t119_old_handle_generation"), OldHandle.VehicleGeneration);
				AddMetric(TEXT("t119_old_handle_layout_id"), static_cast<double>(OldHandle.LayoutId));
				AddMetric(TEXT("t119_old_handle_slot"), OldHandle.WheelSlot);

				Phase = EPhase::WaitOldSample;
				PhaseStartElapsed = Elapsed;
				return;
			}

			case EPhase::WaitOldSample:
			{
				if (!WaitForRoleSamples(Component, OldHandle, TEXT("T119 旧基线")))
				{
					if (!IsFinished() && PhaseTime > T119SampleWaitTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T119 旧基线等待有效样本超时"));
					}
					return;
				}

				CaptureOldBaseline(Component);
				if (IsFinished()) { return; }
				ApplyDefinitionAndCheckImmediate(Component);
				if (IsFinished()) { return; }

				Phase = EPhase::WaitAppliedSample;
				PhaseStartElapsed = Elapsed;
				return;
			}

			case EPhase::WaitAppliedSample:
			{
				if (!WaitForRoleSamples(Component, AppliedHandle, TEXT("T119 应用定义后")))
				{
					if (!IsFinished() && PhaseTime > T119SampleWaitTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T119 应用定义后等待有效样本超时"));
					}
					return;
				}

				const int64 Revision = Component->GetAppliedModuleRevision();
				if (Revision <= 0)
				{
					if (PhaseTime > T119SampleWaitTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T119 应用定义后等待模块修订超时"));
					}
					return;
				}

				AppliedModuleRevision = Revision;
				AddCheck(AppliedModuleRevision > 0, TEXT("T119 应用定义后模块修订未大于 0"));
				AddMetric(TEXT("t119_applied_module_revision"), static_cast<double>(AppliedModuleRevision));

				AppliedSettingsHash = Component->GetResolvedSettingsHash();
				AddCheck(AppliedSettingsHash != 0, TEXT("T119 应用定义后设置哈希为 0"));
				AddMetric(TEXT("t119_new_settings_hash"), static_cast<double>(AppliedSettingsHash));

				FString SaveError;
				const bool bSaved = Component->TrySaveModuleGraphJson(AppliedModuleGraphJson, SaveError);
				AddCheck(
					bSaved,
					FString::Printf(TEXT("T119 资产模式保存模块图失败：%s"), *SaveError)
				);
				const bool bHasContent = !AppliedModuleGraphJson.IsEmpty();
				const bool bHasChannel = AppliedModuleGraphJson.Contains(
					TEXT("T119Boost"),
					ESearchCase::CaseSensitive
				);
				const bool bHasThruster = AppliedModuleGraphJson.Contains(
					TEXT("Thruster"),
					ESearchCase::CaseSensitive
				);
				const bool bHasAssemblyKey = AppliedModuleGraphJson.Contains(
					TEXT("assembly_id"),
					ESearchCase::CaseSensitive
				);
				const bool bHasAssemblyNumber = AppliedModuleGraphJson.Contains(
					TEXT("119"),
					ESearchCase::CaseSensitive
				);
				AddCheck(bHasContent, TEXT("T119 资产模式保存的模块图 JSON 为空"));
				AddCheck(bHasChannel, TEXT("T119 资产模式模块图 JSON 未包含通道 T119Boost"));
				AddCheck(bHasThruster, TEXT("T119 资产模式模块图 JSON 未包含模块类型 Thruster"));
				AddCheck(
					bHasAssemblyKey && bHasAssemblyNumber,
					TEXT("T119 资产模式模块图 JSON 未包含 assembly_id 119")
				);
				AddMetric(TEXT("t119_module_graph_save_ok"), bSaved ? 1.0 : 0.0);
				AddMetric(TEXT("t119_module_graph_json_len"), AppliedModuleGraphJson.Len());
				AddMetric(TEXT("t119_module_graph_has_channel"), bHasChannel ? 1.0 : 0.0);
				AddMetric(TEXT("t119_module_graph_has_thruster"), bHasThruster ? 1.0 : 0.0);
				AddMetric(TEXT("t119_module_graph_has_assembly"), bHasAssemblyKey && bHasAssemblyNumber ? 1.0 : 0.0);
				AddMetric(TEXT("t119_module_graph_save_error_len"), SaveError.Len());

				const int64 RevisionBeforeReject = Component->GetAppliedModuleRevision();
				FString RejectError;
				const bool bSetGraphAccepted = Component->TrySetModuleGraph(GraphDocument, RejectError);
				AddCheck(
					!bSetGraphAccepted && !RejectError.IsEmpty(),
					TEXT("T119 资产模式 TrySetModuleGraph 未按预期拒绝")
				);
				const int64 RevisionAfterReject = Component->GetAppliedModuleRevision();
				AddCheck(
					RevisionAfterReject == RevisionBeforeReject,
					FString::Printf(
						TEXT("T119 资产模式拒绝编辑改变了模块修订：%lld -> %lld"),
						static_cast<long long>(RevisionBeforeReject),
						static_cast<long long>(RevisionAfterReject)
					)
				);

				FString AfterRejectJson;
				FString AfterRejectError;
				const bool bSavedAfterReject =
					Component->TrySaveModuleGraphJson(AfterRejectJson, AfterRejectError);
				AddCheck(
					bSavedAfterReject == bSaved
						&& (!bSaved || AfterRejectJson.Equals(AppliedModuleGraphJson, ESearchCase::CaseSensitive)),
					TEXT("T119 资产模式拒绝编辑改变了已接受模块图或保存状态")
				);
				AddMetric(TEXT("t119_rejected_set_module_graph"), bSetGraphAccepted ? 1.0 : 0.0);
				AddMetric(TEXT("t119_reject_error_len"), RejectError.Len());
				AddMetric(TEXT("t119_reject_revision_before"), static_cast<double>(RevisionBeforeReject));
				AddMetric(TEXT("t119_reject_revision_after"), static_cast<double>(RevisionAfterReject));
				AddMetric(
					TEXT("t119_reject_json_unchanged"),
					(bSavedAfterReject && AfterRejectJson.Equals(AppliedModuleGraphJson, ESearchCase::CaseSensitive))
						? 1.0
						: 0.0
				);

				Actor->SetInputs(0.25f, 0.0f, 0.0f, 1);
				UPrimitiveComponent* Chassis = Actor->GetChassis();
				MotionStartLocation = Chassis ? Chassis->GetComponentLocation() : FVector::ZeroVector;
				bMotionAllFinite = true;
				MotionFrames = 0;
				MaxMotionSpeedMps = 0.0f;
				Phase = EPhase::Motion;
				PhaseStartElapsed = Elapsed;
				return;
			}

			case EPhase::Motion:
			{
				TrackMotionTick(Actor);
				if (PhaseTime < T119MotionSeconds) { return; }

				if (!WaitForRoleSamples(Component, AppliedHandle, TEXT("T119 运动后")))
				{
					if (!IsFinished() && PhaseTime > T119MotionSeconds + T119SampleWaitTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T119 运动后等待有效样本超时"));
					}
					return;
				}

				EvaluateMotionAndClear(Component, Actor);
				if (IsFinished()) { return; }

				Phase = EPhase::WaitClearedSample;
				PhaseStartElapsed = Elapsed;
				return;
			}

			case EPhase::WaitClearedSample:
			{
				if (!WaitForRoleSamples(Component, ClearedHandle, TEXT("T119 清除定义后")))
				{
					if (!IsFinished() && PhaseTime > T119SampleWaitTimeoutSeconds)
					{
						FailAndCleanup(TEXT("T119 清除定义后等待有效样本超时"));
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
			WaitOldSample,
			WaitAppliedSample,
			Motion,
			WaitClearedSample,
			Finished
		};

		void DestroyOwnedActor()
		{
			if (AActor* Actor = OwnedActor.Get())
			{
				if (IsValid(Actor)) { Actor->Destroy(); }
			}
			OwnedActor.Reset();
		}

		void FailAndCleanup(const FString& Reason)
		{
			DestroyOwnedActor();
			if (IsFinished()) { return; }
			Fail(Reason);
		}

		void CompleteAndCleanup(const FString& Summary)
		{
			DestroyOwnedActor();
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
			if (IsFatalRoleResult(RawResult) || IsFatalRoleResult(PresResult))
			{
				FailAndCleanup(FString::Printf(
					TEXT("%s：等待样本时出现不可恢复状态（原始 %s，表现 %s）"),
					*Context,
					RoleQueryResultText(RawResult),
					RoleQueryResultText(PresResult)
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
				RoleQueryResultText(QueryResult)
			));
			if (QueryResult != ECirrovaRoleQueryResult::SampleValid) { return; }

			AddCheck(
				Sample.RoleName == Handle.RoleName
					&& Sample.ProviderStableId == Handle.ProviderStableId
					&& Sample.WheelSlot == Handle.WheelSlot
					&& Sample.VehicleGeneration == Handle.VehicleGeneration
					&& Sample.LayoutId == Handle.LayoutId
					&& Sample.bPresentation == bPresentation
					&& IsRoleSampleFinite(Sample),
				FString::Printf(TEXT("%s %s：样本身份或数值非法"), *Context, ViewText)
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
				if (Component->WheelConfigs.IsValidIndex(ConfigIndex))
				{
					const float ExpectedTravel = State.RestLength - State.SuspensionLength;
					AddCheck(
						FMath::IsNearlyEqual(Sample.TravelM, ExpectedTravel, T119TravelTolerance),
						FString::Printf(
							TEXT("%s 表现：TravelM %.6f != RestLength %.6f - SuspensionLength %.6f"),
							*Context,
							Sample.TravelM,
							State.RestLength,
							State.SuspensionLength
						)
					);
				}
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
						FMath::IsNearlyEqual(Sample.TravelM, ExpectedTravel, T119TravelTolerance),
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

			AddCheck(!Component->HasActiveVehicleDefinition(), TEXT("T119 旧基线不应处于资产模式"));
			AddCheck(Component->GetActiveVehicleDefinition() == nullptr, TEXT("T119 旧基线生效定义不为空"));
			AddCheck(!Component->HasControlGraph(), TEXT("T119 旧基线不应存在控制图"));
			AddMetric(TEXT("t119_old_settings_hash"), static_cast<double>(OldSettingsHash));
			AddMetric(TEXT("t119_old_module_revision"), static_cast<double>(OldAppliedModuleRevision));
			AddMetric(TEXT("t119_old_wheel_config_count"), OldWheelConfigs.Num());
			AddMetric(TEXT("t119_old_role_declaration_count"), OldRoleDeclarations.Num());
			AddMetric(TEXT("t119_old_provider_binding_count"), OldRoleProviderBindings.Num());

			FString LegacyJson;
			FString LegacyError;
			const bool bLegacySaved = Component->TrySaveModuleGraphJson(LegacyJson, LegacyError);
			AddMetric(TEXT("t119_old_save_module_graph_ok"), bLegacySaved ? 1.0 : 0.0);
			AddMetric(TEXT("t119_old_save_module_graph_json_len"), LegacyJson.Len());
			AddMetric(TEXT("t119_old_save_module_graph_error_len"), LegacyError.Len());

			FCirrovaWheelRoleSample RawSample;
			const ECirrovaRoleQueryResult RawResult =
				Component->ReadWheelRoleRaw(OldHandle, RawSample);
			AddCheck(RawResult == ECirrovaRoleQueryResult::SampleValid, FString::Printf(
				TEXT("T119 旧基线原始样本状态 %s，期望 SampleValid"),
				RoleQueryResultText(RawResult)
			));
			AddMetric(TEXT("t119_old_sample_steer_deg"), RawSample.SteerAngleDegrees);
			AddMetric(TEXT("t119_old_sample_spin_rad"), RawSample.SpinAngleRad);
			AddMetric(TEXT("t119_old_sample_travel_m"), RawSample.TravelM);
		}

		void ApplyDefinitionAndCheckImmediate(UCirrovaVehicleComponent* Component)
		{
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T119 应用定义前组件缺失"));
				return;
			}

			UCirrovaVehicleDefinition* Asset = CirrovaTestDefinition::CreateDefaultDefinition(
				GetTransientPackage(),
				T119OldStableIdBase
			);
			AddCheck(Asset != nullptr, TEXT("T119 临时定义资产创建失败"));
			if (!Asset)
			{
				FailAndCleanup(TEXT(""));
				return;
			}
			DefinitionAsset = TStrongObjectPtr<UCirrovaVehicleDefinition>(Asset);

			FString ValidateError;
			AddCheck(
				GraphDocument.Validate(ValidateError) && ValidateError.IsEmpty(),
				FString::Printf(TEXT("T119 设置到资产前的模块图校验失败：%s"), *ValidateError)
			);

			Asset->bUseModuleGraph = true;
			Asset->ModuleGraph = GraphDocument;

			TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
			const bool bApplied = Component->TryApplyVehicleDefinition(Asset, ApplyDiags);
			AddCheck(bApplied, FString::Printf(
				TEXT("T119 应用含模块图定义失败（%d 条诊断）"),
				ApplyDiags.Num()
			));
			AddCheck(
				CountDefinitionErrors(ApplyDiags) == 0,
				FString::Printf(
					TEXT("T119 含模块图定义应用产生 %d 条 Error 诊断"),
					CountDefinitionErrors(ApplyDiags)
				)
			);
			AddMetric(TEXT("t119_apply_ok"), bApplied ? 1.0 : 0.0);
			AddMetric(TEXT("t119_apply_diag_count"), ApplyDiags.Num());
			AddMetric(TEXT("t119_apply_error_diag_count"), CountDefinitionErrors(ApplyDiags));
			if (!bApplied)
			{
				FailAndCleanup(TEXT(""));
				return;
			}

			AddCheck(Component->HasActiveVehicleDefinition(), TEXT("T119 应用定义后未进入资产模式"));
			AddCheck(
				Component->GetActiveVehicleDefinition() == Asset,
				TEXT("T119 应用定义后生效定义不是目标资产")
			);
			AddCheck(
				Component->HasControlGraph() == Asset->bUseControlGraph,
				FString::Printf(
					TEXT("T119 应用定义后控制图状态 %d 与定义 %d 不一致"),
					Component->HasControlGraph() ? 1 : 0,
					Asset->bUseControlGraph ? 1 : 0
				)
			);

			FCirrovaWheelRoleSample StaleSample;
			AddCheck(
				Component->ReadWheelRoleRaw(OldHandle, StaleSample)
					== ECirrovaRoleQueryResult::StaleHandle,
				TEXT("T119 应用定义后旧句柄原始读取未返回 StaleHandle")
			);
			AddCheck(
				Component->ReadWheelRolePresentation(OldHandle, StaleSample)
					== ECirrovaRoleQueryResult::StaleHandle,
				TEXT("T119 应用定义后旧句柄表现读取未返回 StaleHandle")
			);

			FCirrovaRoleHandle Resolved;
			const ECirrovaRoleQueryResult ResolveResult = Component->ResolveWheelRole(
				T119RoleFrontLeft,
				Resolved
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::HandleResolved,
				FString::Printf(
					TEXT("T119 应用定义后解析 FrontLeft 返回 %s，期望 HandleResolved"),
					RoleQueryResultText(ResolveResult)
				)
			);
			AddMetric(
				TEXT("t119_applied_role_resolve_result"),
				static_cast<double>(static_cast<int32>(ResolveResult))
			);
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved)
			{
				FailAndCleanup(TEXT(""));
				return;
			}
			AddCheck(
				Resolved.ProviderStableId == T119OldStableIdBase,
				FString::Printf(
					TEXT("T119 应用定义后 FrontLeft 稳定标识 %lld != %d"),
					static_cast<long long>(Resolved.ProviderStableId),
					T119OldStableIdBase
				)
			);
			AppliedHandle = Resolved;
			AddMetric(TEXT("t119_applied_handle_generation"), AppliedHandle.VehicleGeneration);
			AddMetric(TEXT("t119_applied_handle_layout_id"), static_cast<double>(AppliedHandle.LayoutId));
			AddMetric(TEXT("t119_applied_handle_slot"), AppliedHandle.WheelSlot);
			AddMetric(TEXT("t119_apply_revision_before_wait"), static_cast<double>(Component->GetAppliedModuleRevision()));
		}

		void TrackMotionTick(ACirrovaTestDefinitionActorA* Actor)
		{
			UPrimitiveComponent* Chassis = Actor ? Actor->GetChassis() : nullptr;
			if (!Chassis)
			{
				bMotionAllFinite = false;
				return;
			}
			const FVector Location = Chassis->GetComponentLocation();
			const FVector Velocity = Chassis->GetPhysicsLinearVelocity();
			if (!IsFiniteVector(Location) || !IsFiniteVector(Velocity))
			{
				bMotionAllFinite = false;
			}
			const float SpeedMps = static_cast<float>(Velocity.Size()) * 0.01f;
			MaxMotionSpeedMps = FMath::Max(MaxMotionSpeedMps, SpeedMps);
			++MotionFrames;
		}

		void EvaluateMotionAndClear(
			UCirrovaVehicleComponent* Component,
			ACirrovaTestDefinitionActorA* Actor
		)
		{
			UCirrovaVehicleDefinition* Asset = DefinitionAsset.Get();
			if (!IsValid(Component) || !IsValid(Actor) || !Asset)
			{
				FailAndCleanup(TEXT("T119 运动与清除阶段夹具缺失"));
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
				TEXT("T119 模块图运行阶段出现非有限运动数据（帧 %d）"),
				MotionFrames
			));

			const FCirrovaVehicleTelemetry Telemetry = Component->GetVehicleTelemetry();
			AddCheck(IsTelemetryFinite(Telemetry), TEXT("T119 模块图运行阶段车辆遥测无效或非有限"));
			AddCheck(
				Component->GetAppliedModuleRevision() > 0,
				TEXT("T119 模块图运行阶段已应用模块修订退化为 0")
			);

			FCirrovaWheelRoleSample RawSample;
			FCirrovaWheelRoleSample PresSample;
			const ECirrovaRoleQueryResult RawResult =
				Component->ReadWheelRoleRaw(AppliedHandle, RawSample);
			const ECirrovaRoleQueryResult PresResult =
				Component->ReadWheelRolePresentation(AppliedHandle, PresSample);
			AddCheck(
				RawResult == ECirrovaRoleQueryResult::SampleValid
					&& PresResult == ECirrovaRoleQueryResult::SampleValid
					&& IsRoleSampleFinite(RawSample)
					&& IsRoleSampleFinite(PresSample),
				TEXT("T119 模块图运行阶段角色样本无效或非有限")
			);
			AddMetric(TEXT("t119_motion_frames"), MotionFrames);
			AddMetric(TEXT("t119_motion_displacement_m"), DisplacementM);
			AddMetric(TEXT("t119_motion_speed_mps"), SpeedMps);
			AddMetric(TEXT("t119_motion_max_speed_mps"), MaxMotionSpeedMps);
			AddMetric(TEXT("t119_motion_telemetry_speed_kmh"), Telemetry.SpeedKmh);
			AddMetric(TEXT("t119_motion_sample_steer_deg"), RawSample.SteerAngleDegrees);
			AddMetric(TEXT("t119_motion_sample_spin_rad"), RawSample.SpinAngleRad);
			AddMetric(TEXT("t119_motion_sample_travel_m"), RawSample.TravelM);

			Actor->SetInputs(0.0f, 0.0f, 0.0f, 0);

			AddCheck(
				Component->HasActiveVehicleDefinition()
					&& Component->GetActiveVehicleDefinition() == Asset,
				TEXT("T119 运动后资产模式状态异常")
			);

			TArray<FCirrovaDefinitionDiagnostic> ClearDiags;
			const bool bCleared = Component->TryClearVehicleDefinition(ClearDiags);
			AddCheck(bCleared, TEXT("T119 清除载具定义失败"));
			AddCheck(CountDefinitionErrors(ClearDiags) == 0, FString::Printf(
				TEXT("T119 清除载具定义产生 %d 条 Error 诊断"),
				CountDefinitionErrors(ClearDiags)
			));
			AddMetric(TEXT("t119_clear_ok"), bCleared ? 1.0 : 0.0);
			AddMetric(TEXT("t119_clear_diag_count"), ClearDiags.Num());
			AddMetric(TEXT("t119_clear_error_diag_count"), CountDefinitionErrors(ClearDiags));
			if (!bCleared)
			{
				FailAndCleanup(TEXT(""));
				return;
			}

			AddCheck(!Component->HasActiveVehicleDefinition(), TEXT("T119 清除定义后仍处于资产模式"));
			AddCheck(
				Component->GetActiveVehicleDefinition() == nullptr,
				TEXT("T119 清除定义后生效定义不为空")
			);
			AddCheck(
				CountDefinitionErrors(Component->GetDefinitionDiagnostics()) == 0,
				TEXT("T119 清除定义后仍保留 Error 诊断")
			);
			AddMetric(TEXT("t119_cleared_definition_active"), Component->HasActiveVehicleDefinition() ? 1.0 : 0.0);
			AddMetric(TEXT("t119_cleared_definition_diag_count"), Component->GetDefinitionDiagnostics().Num());

			AddCheck(
				WheelConfigsExactEqual(Component->WheelConfigs, OldWheelConfigs),
				TEXT("T119 清除定义后轮配置与旧基线不一致")
			);
			const uint64 ClearedHash = Component->GetResolvedSettingsHash();
			AddCheck(
				ClearedHash == OldSettingsHash,
				FString::Printf(
					TEXT("T119 清除定义后设置哈希变化：基线 %llu 当前 %llu"),
					static_cast<unsigned long long>(OldSettingsHash),
					static_cast<unsigned long long>(ClearedHash)
				)
			);
			AddMetric(TEXT("t119_cleared_settings_hash"), static_cast<double>(ClearedHash));
			AddMetric(TEXT("t119_cleared_wheel_config_count"), Component->WheelConfigs.Num());
			AddCheck(!Component->HasControlGraph(), TEXT("T119 清除定义后控制图未恢复为空"));
			AddCheck(
				RoleDeclarationsEqual(Component->RoleDeclarations, OldRoleDeclarations),
				TEXT("T119 清除定义后旧角色声明未恢复")
			);
			AddCheck(
				RoleProviderBindingsEqual(Component->RoleProviderBindings, OldRoleProviderBindings),
				TEXT("T119 清除定义后旧角色映射未恢复")
			);
			AddMetric(
				TEXT("t119_cleared_role_declarations_equal"),
				RoleDeclarationsEqual(Component->RoleDeclarations, OldRoleDeclarations) ? 1.0 : 0.0
			);

			FString LegacyAfterJson;
			FString LegacyAfterError;
			const bool bLegacySavedAgain =
				Component->TrySaveModuleGraphJson(LegacyAfterJson, LegacyAfterError);
			AddCheck(
				!bLegacySavedAgain,
				TEXT("T119 清除定义后旧列表模式 TrySaveModuleGraphJson 仍返回成功")
			);
			AddMetric(TEXT("t119_cleared_save_module_graph_ok"), bLegacySavedAgain ? 1.0 : 0.0);
			AddMetric(TEXT("t119_cleared_save_module_graph_json_len"), LegacyAfterJson.Len());

			FCirrovaWheelRoleSample StaleSample;
			AddCheck(
				Component->ReadWheelRoleRaw(AppliedHandle, StaleSample)
						== ECirrovaRoleQueryResult::StaleHandle
					&& Component->ReadWheelRolePresentation(AppliedHandle, StaleSample)
						== ECirrovaRoleQueryResult::StaleHandle,
				TEXT("T119 清除定义重建后资产模式句柄未失效")
			);

			FCirrovaRoleHandle Resolved;
			const ECirrovaRoleQueryResult ResolveResult = Component->ResolveWheelRole(
				T119RoleFrontLeft,
				Resolved
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::HandleResolved
					&& Resolved.ProviderStableId == T119OldStableIdBase,
				FString::Printf(
					TEXT("T119 清除定义后解析旧 FrontLeft 返回 %s 或稳定标识 %lld"),
					RoleQueryResultText(ResolveResult),
					static_cast<long long>(Resolved.ProviderStableId)
				)
			);
			AddMetric(
				TEXT("t119_cleared_role_resolve_result"),
				static_cast<double>(static_cast<int32>(ResolveResult))
			);
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved)
			{
				FailAndCleanup(TEXT(""));
				return;
			}
			ClearedHandle = Resolved;
			AddMetric(TEXT("t119_cleared_handle_generation"), ClearedHandle.VehicleGeneration);
			AddMetric(TEXT("t119_cleared_handle_layout_id"), static_cast<double>(ClearedHandle.LayoutId));
			AddMetric(TEXT("t119_cleared_handle_slot"), ClearedHandle.WheelSlot);
		}

		void EvaluateClearedPhase(UCirrovaVehicleComponent* Component)
		{
			if (!IsValid(Component))
			{
				FailAndCleanup(TEXT("T119 清除定义后评估组件缺失"));
				return;
			}

			CheckRoleSampleMatchesTelemetry(
				Component,
				ClearedHandle,
				false,
				TEXT("T119 清除定义后")
			);
			CheckRoleSampleMatchesTelemetry(
				Component,
				ClearedHandle,
				true,
				TEXT("T119 清除定义后")
			);

			FCirrovaWheelRoleSample RawSample;
			if (Component->ReadWheelRoleRaw(ClearedHandle, RawSample)
				== ECirrovaRoleQueryResult::SampleValid)
			{
				AddMetric(TEXT("t119_cleared_sample_steer_deg"), RawSample.SteerAngleDegrees);
				AddMetric(TEXT("t119_cleared_sample_spin_rad"), RawSample.SpinAngleRad);
				AddMetric(TEXT("t119_cleared_sample_travel_m"), RawSample.TravelM);
			}

			AddCheck(
				!Component->HasActiveVehicleDefinition()
					&& Component->GetActiveVehicleDefinition() == nullptr,
				TEXT("T119 清除定义样本有效后资产状态异常")
			);
			AddCheck(
				Component->GetResolvedSettingsHash() == OldSettingsHash,
				TEXT("T119 清除定义样本有效后设置哈希与旧基线不一致")
			);
			AddCheck(
				WheelConfigsExactEqual(Component->WheelConfigs, OldWheelConfigs),
				TEXT("T119 清除定义样本有效后轮配置与旧基线不一致")
			);
			AddCheck(
				RoleDeclarationsEqual(Component->RoleDeclarations, OldRoleDeclarations),
				TEXT("T119 清除定义样本有效后旧角色声明不一致")
			);
			AddCheck(
				RoleProviderBindingsEqual(Component->RoleProviderBindings, OldRoleProviderBindings),
				TEXT("T119 清除定义样本有效后旧角色映射不一致")
			);

			AddMetric(TEXT("t119_final_settings_hash"), static_cast<double>(Component->GetResolvedSettingsHash()));
			AddMetric(TEXT("t119_final_definition_active"), Component->HasActiveVehicleDefinition() ? 1.0 : 0.0);

			CompleteAndCleanup(TEXT("T119 定义内模块图正向应用、编辑拒绝与清除恢复验证通过"));
		}

		EPhase Phase = EPhase::Initializing;
		float PhaseStartElapsed = 0.0f;

		TStrongObjectPtr<UCirrovaVehicleDefinition> DefinitionAsset;
		TWeakObjectPtr<AActor> OwnedActor;
		FCirrovaModuleGraphDocument GraphDocument;
		FString AppliedModuleGraphJson;
		FTransform GroundTransform;

		TArray<FCirrovaWheelConfig> OldWheelConfigs;
		TArray<FCirrovaRoleDeclaration> OldRoleDeclarations;
		TArray<FCirrovaRoleProviderBinding> OldRoleProviderBindings;
		uint64 OldSettingsHash = 0;
		int64 OldAppliedModuleRevision = 0;
		uint64 AppliedSettingsHash = 0;
		int64 AppliedModuleRevision = 0;

		FCirrovaRoleHandle OldHandle;
		FCirrovaRoleHandle AppliedHandle;
		FCirrovaRoleHandle ClearedHandle;

		FVector MotionStartLocation = FVector::ZeroVector;
		bool bMotionAllFinite = true;
		int32 MotionFrames = 0;
		float MaxMotionSpeedMps = 0.0f;
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateDefinitionGraphScenario(const FString& Name)
{
	if (Name == TEXT("T119")) { return MakeUnique<FT119DefinitionGraphScenario>(); }
	return nullptr;
}
