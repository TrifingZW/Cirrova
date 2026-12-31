#include "CirrovaTestScenarios.h"

#include "CirrovaModuleCatalog.h"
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
	constexpr int64 T119SourceStableId = 901;
	constexpr int64 T119ModuleStableId = 910;
	constexpr int64 T119EdgeStableId = 950;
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

	void AppendT119Thruster(FCirrovaModuleGraphDocument& Document)
	{
		Document.AssemblyId = T119AssemblyId;

		FCirrovaGraphSource& Source = Document.Sources.AddDefaulted_GetRef();
		Source.StableId = T119SourceStableId;
		Source.Channel = T119BoostChannel;

		FCirrovaGraphModule& Module = Document.Modules.AddDefaulted_GetRef();
		Module.StableId = T119ModuleStableId;
		Module.TypeId = FName(TEXT("Thruster"));
		Module.LocalTransform = FTransform::Identity;
		Module.Parameters.Add(FName(TEXT("ThrustN")), T119ThrustN);

		FCirrovaGraphEdge& Edge = Document.Edges.AddDefaulted_GetRef();
		Edge.StableId = T119EdgeStableId;
		Edge.Source.NodeId = T119SourceStableId;
		Edge.Source.Port = CirrovaModuleGraph::SourcePort;
		Edge.Target.NodeId = T119ModuleStableId;
		Edge.Target.Port = FName(TEXT("Trigger"));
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

			GroundTransform = Harness.MakeFlatGround(Harness.GetTestOrigin(), 500.0f);
			if (!Harness.SpawnGround(GroundTransform))
			{
				FailAndCleanup(TEXT("T119 地面创建失败"));
				return;
			}

			UCirrovaVehicleDefinition* Asset = CirrovaTestDefinition::CreateDefaultDefinition(
				GetTransientPackage(),
				T119OldStableIdBase - 1
			);
			AddCheck(Asset != nullptr, TEXT("T119 定义资产创建失败"));
			if (!Asset)
			{
				FailAndCleanup(TEXT(""));
				return;
			}
			{
				FCirrovaInputContractEntry Entry;
				Entry.Name = T119BoostChannel;
				Entry.Type = ECirrovaInputContractValueType::Float;
				Entry.MinValue = 0.0f;
				Entry.MaxValue = 1.0f;
				Entry.DefaultScalar = 0.0f;
				Entry.DefaultVector = FVector::ZeroVector;
				Asset->InputContract.Add(MoveTemp(Entry));
			}
			AppendT119Thruster(Asset->ModuleGraph);
			DefinitionAsset = TStrongObjectPtr<UCirrovaVehicleDefinition>(Asset);

			GraphDocument = Asset->ModuleGraph;
			FString GraphError;
			const CirrovaModuleGraph::FCirrovaModuleValidationResolver GraphResolver =
				FCirrovaModuleCatalog::Get().MakeValidationResolver();
			const bool bGraphValid = GraphDocument.ValidateWithDiagnostic(
				GraphError, nullptr, nullptr, nullptr, nullptr, GraphResolver);
			AddCheck(
				bGraphValid && GraphError.IsEmpty(),
				FString::Printf(TEXT("T119 最小模块图预检失败：%s"), *GraphError)
			);
			AddMetric(TEXT("t119_graph_valid"), bGraphValid ? 1.0 : 0.0);
			AddMetric(TEXT("t119_graph_sources"), GraphDocument.Sources.Num());
			AddMetric(TEXT("t119_graph_modules"), GraphDocument.Modules.Num());
			AddMetric(TEXT("t119_graph_edges"), GraphDocument.Edges.Num());
			if (!bGraphValid)
			{
				FailAndCleanup(TEXT(""));
				return;
			}

			FCirrovaTestDefinitionActorSetup Setup;
			Setup.CustomizeComponent = [Asset](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.VehicleDefinition = Asset;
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

				AddCheck(
					Component->HasActiveVehicleDefinition()
						&& Component->GetActiveVehicleDefinition() == DefinitionAsset.Get(),
					TEXT("T119 初始未处于定义资产模式")
				);
				AddCheck(Component->GetActiveWheelConfigs().Num() == T119WheelCount, FString::Printf(
					TEXT("T119 定义轮数量 %d != %d"),
					Component->GetActiveWheelConfigs().Num(),
					T119WheelCount
				));
				for (int32 WheelIndex = 0; WheelIndex < T119WheelCount; ++WheelIndex)
				{
					AddCheck(
						Component->GetWheelStableId(WheelIndex) == T119OldStableIdBase + WheelIndex,
						FString::Printf(
							TEXT("T119 定义槽位 %d 稳定标识 %d != %d"),
							WheelIndex,
							Component->GetWheelStableId(WheelIndex),
							T119OldStableIdBase + WheelIndex
						)
					);
				}


				FCirrovaRoleHandle Resolved;
				const ECirrovaRoleQueryResult ResolveResult = Component->ResolveWheelRole(
					T119RoleFrontLeft,
					Resolved
				);
				AddCheck(
					ResolveResult == ECirrovaRoleQueryResult::HandleResolved,
					FString::Printf(
						TEXT("T119 解析 FrontLeft 返回 %s，期望 HandleResolved"),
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
						TEXT("T119 FrontLeft 稳定标识 %lld != %d"),
						static_cast<long long>(Resolved.ProviderStableId),
						T119OldStableIdBase
					)
				);
				AppliedHandle = Resolved;
				AddMetric(TEXT("t119_applied_handle_generation"), AppliedHandle.VehicleGeneration);
				AddMetric(TEXT("t119_applied_handle_layout_id"), static_cast<double>(AppliedHandle.LayoutId));
				AddMetric(TEXT("t119_applied_handle_slot"), AppliedHandle.WheelSlot);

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

				FString ResubmitError;
				const bool bResubmitted = Component->TrySetModuleGraph(GraphDocument, ResubmitError);
				AddCheck(
					bResubmitted && ResubmitError.IsEmpty(),
					TEXT("T119 资产模式下重新提交同一模块图失败：") + ResubmitError
				);
				FString AfterResubmitJson;
				FString AfterResubmitError;
				const bool bSavedAfterResubmit =
					Component->TrySaveModuleGraphJson(AfterResubmitJson, AfterResubmitError);
				AddCheck(
					bSavedAfterResubmit == bSaved
						&& (!bSaved || AfterResubmitJson.Equals(AppliedModuleGraphJson, ESearchCase::CaseSensitive)),
					TEXT("T119 重新提交模块图改变了已接受模块图或保存状态")
				);
				AddMetric(TEXT("t119_resubmit_set_module_graph"), bResubmitted ? 1.0 : 0.0);
				AddMetric(TEXT("t119_resubmit_error_len"), ResubmitError.Len());
				AddMetric(
					TEXT("t119_resubmit_json_unchanged"),
					(bSavedAfterResubmit && AfterResubmitJson.Equals(AppliedModuleGraphJson, ESearchCase::CaseSensitive))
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
			WaitAppliedSample,
			Motion,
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

			const TArray<FCirrovaWheelConfig>& ActiveConfigs = Component->GetActiveWheelConfigs();
			const int32 ConfigIndex = FindWheelConfigIndexByStableId(
				ActiveConfigs,
				Handle.ProviderStableId
			);
			AddCheck(ActiveConfigs.IsValidIndex(ConfigIndex), FString::Printf(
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
				if (ActiveConfigs.IsValidIndex(ConfigIndex))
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
				if (ActiveConfigs.IsValidIndex(ConfigIndex))
				{
					const float ExpectedTravel =
						ActiveConfigs[ConfigIndex].SuspensionRestLength
						- State.SuspensionLength;
					AddCheck(
						FMath::IsNearlyEqual(Sample.TravelM, ExpectedTravel, T119TravelTolerance),
						FString::Printf(
							TEXT("%s 原始：TravelM %.6f != 配置自由长度 %.6f - SuspensionLength %.6f"),
							*Context,
							Sample.TravelM,
							ActiveConfigs[ConfigIndex].SuspensionRestLength,
							State.SuspensionLength
						)
					);
				}
			}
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
				Component->GetActiveWheelConfigs().IsEmpty()
					&& Component->GetActiveAxles().IsEmpty()
					&& Component->GetActiveDriveLayout() == ECirrovaDriveLayout::AWD,
				TEXT("T119 清除定义后活动配置未清空")
			);

			AddCheck(!Component->IsComponentTickEnabled(), TEXT("T119 清除定义后组件未停机"));
			FCirrovaEffectiveRoleBinding EffectiveBinding;
			FTransform ClearedMountPose;
			AddCheck(
				!Component->TryGetEffectiveRoleBinding(T119RoleFrontLeft, EffectiveBinding)
					&& !Component->TryGetResolvedRoleMountPose(T119RoleFrontLeft, ClearedMountPose),
				TEXT("T119 清除定义后有效角色或安装位姿未清空")
			);
			AddMetric(TEXT("t119_cleared_wheel_config_count"), Component->GetActiveWheelConfigs().Num());

			FString LegacyAfterJson;
			FString LegacyAfterError;
			const bool bLegacySavedAgain =
				Component->TrySaveModuleGraphJson(LegacyAfterJson, LegacyAfterError);
			AddCheck(
				!bLegacySavedAgain,
				TEXT("T119 清除定义后 TrySaveModuleGraphJson 仍返回成功")
			);
			AddMetric(TEXT("t119_cleared_save_module_graph_ok"), bLegacySavedAgain ? 1.0 : 0.0);
			AddMetric(TEXT("t119_cleared_save_module_graph_json_len"), LegacyAfterJson.Len());

			FCirrovaWheelRoleSample StaleSample;
			AddCheck(
				Component->ReadWheelRoleRaw(AppliedHandle, StaleSample)
						== ECirrovaRoleQueryResult::StaleHandle
					&& Component->ReadWheelRolePresentation(AppliedHandle, StaleSample)
						== ECirrovaRoleQueryResult::StaleHandle,
				TEXT("T119 清除定义后资产模式句柄未失效")
			);

			FCirrovaRoleHandle Resolved;
			const ECirrovaRoleQueryResult ResolveResult = Component->ResolveWheelRole(
				T119RoleFrontLeft,
				Resolved
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::RoleNotDeclared,
				FString::Printf(
					TEXT("T119 清除定义后解析 FrontLeft 返回 %s，期望 RoleNotDeclared"),
					RoleQueryResultText(ResolveResult)
				)
			);
			AddMetric(
				TEXT("t119_cleared_role_resolve_result"),
				static_cast<double>(static_cast<int32>(ResolveResult))
			);
			AddMetric(TEXT("t119_final_settings_hash"), static_cast<double>(Component->GetResolvedSettingsHash()));
			AddMetric(TEXT("t119_final_definition_active"), Component->HasActiveVehicleDefinition() ? 1.0 : 0.0);
			CompleteAndCleanup(TEXT("T119 定义内模块图正向应用、重提交与清除安全停机验证通过"));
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
