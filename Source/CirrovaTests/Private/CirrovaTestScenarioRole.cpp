#include "CirrovaTestScenarios.h"

#include "Components/PrimitiveComponent.h"
#include "Components/SceneComponent.h"
#include "GameFramework/Actor.h"

namespace
{
#pragma region 常量与通用辅助
	constexpr int32 RoleWheelCount = 4;
	constexpr int32 AStableIds[RoleWheelCount] = {17, 18, 19, 20};
	// B 保留各轮原挂点/转向属性，仅反转数组次序；语义轮与显式稳定标识对应。
	constexpr int32 BStableIdsByOriginal[RoleWheelCount] = {42, 41, 43, 44};
	constexpr int32 RoleAirStableIds[RoleWheelCount] = {301, 302, 303, 304};

	constexpr int32 FrontLeftAStableId = 17;
	constexpr int32 FrontLeftBStableId = 42;
	constexpr int32 FrontLeftAirStableId = 301;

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

	// 物理数值容差：同装配、同输入下的隔离对比；身份字段仍使用精确断言。
	constexpr float T116PositionToleranceM = 0.05f;
	constexpr float T116LinearVelocityToleranceMps = 0.05f;
	constexpr float T116AngularVelocityToleranceDegPerSec = 1.0f;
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

	void AddWheelRoleDeclaration(UCirrovaVehicleComponent& Vehicle, const FName RoleName)
	{
		FCirrovaRoleDeclaration Declaration;
		Declaration.RoleName = RoleName;
		Declaration.Type = ECirrovaRoleType::Wheel;
		Vehicle.RoleDeclarations.Add(Declaration);
	}

	void AddWheelRoleBinding(UCirrovaVehicleComponent& Vehicle, const FName RoleName, const int64 StableId)
	{
		FCirrovaRoleProviderBinding Binding;
		Binding.RoleName = RoleName;
		Binding.ProviderKind = ECirrovaRoleProviderKind::Wheel;
		Binding.StableId = StableId;
		Vehicle.RoleProviderBindings.Add(Binding);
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
			for (int32 Index = 0; Index < Component->WheelConfigs.Num(); ++Index)
			{
				const FCirrovaWheelConfig& Config = Component->WheelConfigs[Index];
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
			if (!Component || !Component->WheelConfigs.IsValidIndex(OutConfigIndex)) { return false; }
			OutRestLength = Component->WheelConfigs[OutConfigIndex].SuspensionRestLength;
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

			// 行程零位由配置自由长度确定；先用插值 RestLength 与配置互证，再分别对照两个视图。
			float ConfigRestLength = 0.0f;
			int32 ConfigIndex = INDEX_NONE;
			const bool bHasConfigRest = FindConfigRestLength(
				Component,
				Handle.ProviderStableId,
				ConfigRestLength,
				ConfigIndex
			);
			Check(bHasConfigRest, FString::Printf(
				TEXT("未找到稳定标识 %lld 的有效轮配置"),
				static_cast<long long>(Handle.ProviderStableId)
			));
			if (!bHasConfigRest) { return false; }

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
				Resolved
			);
			const bool bResolvedOk = QueryResult == ECirrovaRoleQueryResult::HandleResolved
				&& HandlesEqual(Resolved, BaselineHandle);
			AddCheck(bResolvedOk, FString::Printf(
				TEXT("%s：角色解析结果 %s 或句柄身份变化，基线 %s，当前 %s"),
				*Context,
				RoleResultText(QueryResult),
				*HandleText(BaselineHandle),
				*HandleText(Resolved)
			));
			bOk &= bResolvedOk;

			const int32 SlotById = Component->FindWheelIndexByStableId(BaselineHandle.ProviderStableId);
			const bool bSlotOk = SlotById == BaselineHandle.WheelSlot;
			AddCheck(bSlotOk, FString::Printf(
				TEXT("%s：稳定标识 %lld 槽位变成 %d，基线槽位 %d"),
				*Context,
				static_cast<long long>(BaselineHandle.ProviderStableId),
				SlotById,
				BaselineHandle.WheelSlot
			));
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

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			if (!Harness.GetWorld())
			{
				Fail(TEXT("T115 缺少测试世界"));
				return;
			}

			GroundTransform = Harness.MakeFlatGround(Harness.GetTestOrigin(), 500.0f);
			Harness.SpawnGround(GroundTransform);

			FCirrovaTestVehicleSetup SetupA;
			SetupA.bEnableAerodynamics = false;
			SetupA.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (int32 Index = 0; Index < Vehicle.WheelConfigs.Num() && Index < RoleWheelCount; ++Index)
				{
					Vehicle.WheelConfigs[Index].StableId = AStableIds[Index];
				}
				AddWheelRoleDeclaration(Vehicle, FName(TEXT("FrontLeft")));
				AddWheelRoleDeclaration(Vehicle, FName(TEXT("Aux")));
				AddWheelRoleDeclaration(Vehicle, FName(TEXT("Spare")));
				AddWheelRoleBinding(Vehicle, FName(TEXT("FrontLeft")), FrontLeftAStableId);
				AddWheelRoleBinding(Vehicle, FName(TEXT("Aux")), AStableIds[1]);
			};

			FCirrovaTestVehicleSetup SetupB;
			SetupB.bEnableAerodynamics = false;
			SetupB.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				TArray<FCirrovaWheelConfig> Original = Vehicle.WheelConfigs;
				for (int32 Index = 0; Index < Original.Num() && Index < RoleWheelCount; ++Index)
				{
					Original[Index].StableId = BStableIdsByOriginal[Index];
				}
				// 整项反转：保留各轮挂点与可转向属性，仅改变轮数组次序。
				for (int32 Index = 0; Index < Vehicle.WheelConfigs.Num(); ++Index)
				{
					Vehicle.WheelConfigs[Index] = Original[Vehicle.WheelConfigs.Num() - 1 - Index];
				}
				AddWheelRoleDeclaration(Vehicle, FName(TEXT("FrontLeft")));
				AddWheelRoleBinding(Vehicle, FName(TEXT("FrontLeft")), FrontLeftBStableId);
			};

			AVehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(GroundTransform, 0.02f, 0.0f, 8.0f),
				SetupA
			);
			if (!AVehicle)
			{
				Fail(TEXT("T115 A 载具创建失败"));
				return;
			}
			int32 Index = Harness.GetVehicleCount() - 1;
			Harness.SetVehicleLabel(Index, TEXT("t115_a"));
			AComponent = AVehicle->GetVehicleComponent();
			AMarkerName = AddRuntimeMarker(AVehicle, FName(TEXT("RoleMarkerA")));

			BVehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(GroundTransform, 0.02f, 0.0f, -8.0f),
				SetupB
			);
			if (!BVehicle)
			{
				Fail(TEXT("T115 B 载具创建失败"));
				return;
			}
			Index = Harness.GetVehicleCount() - 1;
			Harness.SetVehicleLabel(Index, TEXT("t115_b"));
			BComponent = BVehicle->GetVehicleComponent();
			BMarkerName = AddRuntimeMarker(BVehicle, FName(TEXT("RoleMarkerB")));

			if (!AComponent || !BComponent)
			{
				Fail(TEXT("T115 A/B 组件获取失败"));
				return;
			}
			if (AComponent->WheelConfigs.Num() != RoleWheelCount
				|| BComponent->WheelConfigs.Num() != RoleWheelCount)
			{
				Fail(FString::Printf(
					TEXT("T115 轮配置数量异常：A=%d B=%d，期望 %d"),
					AComponent->WheelConfigs.Num(),
					BComponent->WheelConfigs.Num(),
					RoleWheelCount
				));
				return;
			}

			AVehicle->SetInputs(AThrottle, ASteering, 0.0f, RoleDriveGear);
			BVehicle->SetInputs(BThrottle, BSteering, 0.0f, RoleDriveGear);

			// 装配命名校验：Actor 名与新增的非碰撞标记组件名均不同。
			const bool bNamesDistinct = !AMarkerName.IsEmpty()
				&& !BMarkerName.IsEmpty()
				&& AMarkerName != BMarkerName
				&& AVehicle->GetName() != BVehicle->GetName();
			AddCheck(bNamesDistinct, FString::Printf(
				TEXT("T115 A/B 装配命名未区分：Actor %s/%s，标记 %s/%s"),
				*AVehicle->GetName(),
				*BVehicle->GetName(),
				*AMarkerName,
				*BMarkerName
			));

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
					AComponent->GetWheelStableId(WheelIndex) == AStableIds[WheelIndex],
					FString::Printf(
						TEXT("T115 A 初始轮序槽位 %d 稳定标识 %d != %d"),
						WheelIndex,
						AComponent->GetWheelStableId(WheelIndex),
						AStableIds[WheelIndex]
					)
				);
			}
			const int32 ExpectedBOrder[RoleWheelCount] = {44, 43, 41, 42};
			for (int32 WheelIndex = 0; WheelIndex < RoleWheelCount; ++WheelIndex)
			{
				AddCheck(
					BComponent->GetWheelStableId(WheelIndex) == ExpectedBOrder[WheelIndex],
					FString::Printf(
						TEXT("T115 B 初始反转轮序槽位 %d 稳定标识 %d != %d"),
						WheelIndex,
						BComponent->GetWheelStableId(WheelIndex),
						ExpectedBOrder[WheelIndex]
					)
				);
			}
			CheckInitialRoleSemantics();
		}

		void CheckInitialRoleSemantics()
		{
			FCirrovaRoleHandle TempHandle;
			++RoleQueryCount;
			ECirrovaRoleQueryResult ResolveResult = AComponent->ResolveWheelRole(
				FName(TEXT("MissingRole")),
				TempHandle
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::RoleNotDeclared,
				FString::Printf(
					TEXT("T115 未声明角色返回 %s，期望 RoleNotDeclared"),
					RoleResultText(ResolveResult)
				)
			);

			++RoleQueryCount;
			ResolveResult = AComponent->ResolveWheelRole(FName(TEXT("Spare")), TempHandle);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::Unbound,
				FString::Printf(
					TEXT("T115 A 的 Spare 返回 %s，期望 Unbound"),
					RoleResultText(ResolveResult)
				)
			);

			FCirrovaWheelRoleSample TempSample;
			FCirrovaRoleHandle DefaultHandle;
			++RoleQueryCount;
			ECirrovaRoleQueryResult ReadResult = AComponent->ReadWheelRoleRaw(DefaultHandle, TempSample);
			AddCheck(
				ReadResult == ECirrovaRoleQueryResult::InvalidHandle,
				FString::Printf(
					TEXT("T115 默认句柄原始读取返回 %s，期望 InvalidHandle"),
					RoleResultText(ReadResult)
				)
			);
			++RoleQueryCount;
			ReadResult = AComponent->ReadWheelRolePresentation(DefaultHandle, TempSample);
			AddCheck(
				ReadResult == ECirrovaRoleQueryResult::InvalidHandle,
				FString::Printf(
					TEXT("T115 默认句柄表现读取返回 %s，期望 InvalidHandle"),
					RoleResultText(ReadResult)
				)
			);

			++RoleQueryCount;
			const ECirrovaRoleQueryResult AResolve = AComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")),
				AHandle
			);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult BResolve = BComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")),
				BHandle
			);
			AddCheck(
				AResolve == ECirrovaRoleQueryResult::HandleResolved,
				FString::Printf(
					TEXT("T115 A FrontLeft 解析返回 %s，期望 HandleResolved"),
					RoleResultText(AResolve)
				)
			);
			AddCheck(
				BResolve == ECirrovaRoleQueryResult::HandleResolved,
				FString::Printf(
					TEXT("T115 B FrontLeft 解析返回 %s，期望 HandleResolved"),
					RoleResultText(BResolve)
				)
			);
			if (AResolve != ECirrovaRoleQueryResult::HandleResolved
				|| BResolve != ECirrovaRoleQueryResult::HandleResolved)
			{
				Fail(TEXT("T115 初始 FrontLeft 句柄解析失败"));
				return;
			}

			AddCheck(AHandle.ProviderStableId == FrontLeftAStableId, FString::Printf(
				TEXT("T115 A FrontLeft 稳定标识 %lld != %d"),
				static_cast<long long>(AHandle.ProviderStableId),
				FrontLeftAStableId
			));
			AddCheck(BHandle.ProviderStableId == FrontLeftBStableId, FString::Printf(
				TEXT("T115 B FrontLeft 稳定标识 %lld != %d"),
				static_cast<long long>(BHandle.ProviderStableId),
				FrontLeftBStableId
			));
			AddCheck(AHandle.ComponentInstanceId != BHandle.ComponentInstanceId, TEXT(
				"T115 A/B 角色句柄组件实例 ID 相同"
			));
			AddCheck(AHandle.WheelSlot != BHandle.WheelSlot, FString::Printf(
				TEXT("T115 A/B FrontLeft 槽位应因轮序不同而不同，实际均为 %d"),
				AHandle.WheelSlot
			));

			InitialAHandle = AHandle;
			BInitialHandle = BHandle;
			InitialASlot = AHandle.WheelSlot;

			// 生成后尚未消费新物理输出时读取应等待本代次样本；若同帧已有输出则记录实际时序。
			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult AImmediate = AComponent->ReadWheelRoleRaw(AHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult BImmediate = BComponent->ReadWheelRoleRaw(BHandle, Sample);
			AddCheck(
				AImmediate == ECirrovaRoleQueryResult::PendingSample
					|| AImmediate == ECirrovaRoleQueryResult::SampleValid,
				FString::Printf(
					TEXT("T115 A 初始立即读取返回 %s，期望 PendingSample（或同帧 SampleValid）"),
					RoleResultText(AImmediate)
				)
			);
			AddCheck(
				BImmediate == ECirrovaRoleQueryResult::PendingSample
					|| BImmediate == ECirrovaRoleQueryResult::SampleValid,
				FString::Printf(
					TEXT("T115 B 初始立即读取返回 %s，期望 PendingSample（或同帧 SampleValid）"),
					RoleResultText(BImmediate)
				)
			);
			AddMetric(TEXT("t115_initial_a_pending"), AImmediate == ECirrovaRoleQueryResult::PendingSample ? 1.0 : 0.0);
			AddMetric(TEXT("t115_initial_b_pending"), BImmediate == ECirrovaRoleQueryResult::PendingSample ? 1.0 : 0.0);
			AddMetric(TEXT("t115_initial_a_generation"), AHandle.VehicleGeneration);
			AddMetric(TEXT("t115_initial_a_layout_id"), static_cast<double>(AHandle.LayoutId));
			AddMetric(TEXT("t115_initial_a_slot"), AHandle.WheelSlot);
			AddMetric(TEXT("t115_initial_b_generation"), BHandle.VehicleGeneration);
			AddMetric(TEXT("t115_initial_b_layout_id"), static_cast<double>(BHandle.LayoutId));
			AddMetric(TEXT("t115_initial_b_slot"), BHandle.WheelSlot);
		}

		void EvaluateInitialSamples()
		{
			FCirrovaWheelRoleSample ARaw;
			FCirrovaWheelRoleSample AShow;
			FCirrovaWheelRoleSample BRaw;
			FCirrovaWheelRoleSample BShow;
			const bool bAOk = ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, false, TEXT("T115 A FrontLeft 初始"), &ARaw
			) & ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, true, TEXT("T115 A FrontLeft 初始"), &AShow
			);
			const bool bBOk = ValidateRoleSampleMatchesTelemetry(
				BComponent, BHandle, false, TEXT("T115 B FrontLeft 初始"), &BRaw
			) & ValidateRoleSampleMatchesTelemetry(
				BComponent, BHandle, true, TEXT("T115 B FrontLeft 初始"), &BShow
			);
			if (!bAOk || !bBOk)
			{
				AddMetric(TEXT("t115_initial_samples_valid"), 0.0);
			}
			else
			{
				AddMetric(TEXT("t115_initial_samples_valid"), 1.0);
			}

			AddCheck(
				FMath::Abs(ARaw.SteerAngleDegrees) > 0.2f,
				FString::Printf(TEXT("T115 A 初始转向角读数过小：%.6f"), ARaw.SteerAngleDegrees)
			);
			AddCheck(
				FMath::Abs(BRaw.SteerAngleDegrees) > 0.2f,
				FString::Printf(TEXT("T115 B 初始转向角读数过小：%.6f"), BRaw.SteerAngleDegrees)
			);
			AddCheck(
				FMath::Abs(ARaw.SpinAngleRad) > 0.05f,
				FString::Printf(TEXT("T115 A 初始自转角读数过小：%.6f"), ARaw.SpinAngleRad)
			);
			AddCheck(
				FMath::Abs(BRaw.SpinAngleRad) > 0.05f,
				FString::Printf(TEXT("T115 B 初始自转角读数过小：%.6f"), BRaw.SpinAngleRad)
			);

			const float SteerDiff = FMath::Abs(ARaw.SteerAngleDegrees - BRaw.SteerAngleDegrees);
			const float SpinDiff = FMath::Abs(ARaw.SpinAngleRad - BRaw.SpinAngleRad);
			const float TravelDiff = FMath::Abs(ARaw.TravelM - BRaw.TravelM);
			const bool bContactDiff = ARaw.bInContact != BRaw.bInContact;
			int32 DistinctCount = 0;
			if (SteerDiff > 0.5f) { ++DistinctCount; }
			if (SpinDiff > 0.05f) { ++DistinctCount; }
			if (TravelDiff > 0.002f) { ++DistinctCount; }
			if (bContactDiff) { ++DistinctCount; }
			AddCheck(DistinctCount >= 2, FString::Printf(
				TEXT("T115 A/B 读数区分项不足：转向差 %.6f deg，自转差 %.6f rad，行程差 %.6f m，接地差 %d"),
				SteerDiff,
				SpinDiff,
				TravelDiff,
				bContactDiff ? 1 : 0
			));

			AddMetric(TEXT("t115_a_raw_steer_deg"), ARaw.SteerAngleDegrees);
			AddMetric(TEXT("t115_a_raw_spin_rad"), ARaw.SpinAngleRad);
			AddMetric(TEXT("t115_a_raw_travel_m"), ARaw.TravelM);
			AddMetric(TEXT("t115_a_raw_contact"), ARaw.bInContact ? 1.0 : 0.0);
			AddMetric(TEXT("t115_a_pres_steer_deg"), AShow.SteerAngleDegrees);
			AddMetric(TEXT("t115_b_raw_steer_deg"), BRaw.SteerAngleDegrees);
			AddMetric(TEXT("t115_b_raw_spin_rad"), BRaw.SpinAngleRad);
			AddMetric(TEXT("t115_b_raw_travel_m"), BRaw.TravelM);
			AddMetric(TEXT("t115_b_raw_contact"), BRaw.bInContact ? 1.0 : 0.0);
			AddMetric(TEXT("t115_b_pres_steer_deg"), BShow.SteerAngleDegrees);
			AddMetric(TEXT("t115_ab_steer_diff_deg"), SteerDiff);
			AddMetric(TEXT("t115_ab_spin_diff_rad"), SpinDiff);
			AddMetric(TEXT("t115_ab_travel_diff_m"), TravelDiff);
			AddMetric(TEXT("t115_ab_contact_diff"), bContactDiff ? 1.0 : 0.0);
			AddMetric(TEXT("t115_ab_distinct_fields"), DistinctCount);

			// 交叉使用：A 句柄在 B 组件上读取必须识别为其他组件实例。
			FCirrovaWheelRoleSample CrossSample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult CrossRaw = BComponent->ReadWheelRoleRaw(AHandle, CrossSample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult CrossPres = BComponent->ReadWheelRolePresentation(AHandle, CrossSample);
			AddCheck(
				CrossRaw == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T115 A 句柄在 B 原始读取返回 %s，期望 StaleHandle"),
					RoleResultText(CrossRaw)
				)
			);
			AddCheck(
				CrossPres == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T115 A 句柄在 B 表现读取返回 %s，期望 StaleHandle"),
					RoleResultText(CrossPres)
				)
			);

			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 初始阶段 B"));
		}

		void RunFailedRebuild()
		{
			const int32 ConfigIndex = FindConfigIndexForStableId(AComponent, FrontLeftAStableId);
			if (!AComponent->WheelConfigs.IsValidIndex(ConfigIndex))
			{
				AddFailure(TEXT("T115 失败重建：未找到 StableId 17 的轮配置"));
				return;
			}

			FCirrovaWheelRoleSample BeforeSample;
			ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, false, TEXT("T115 失败重建前 A"), &BeforeSample
			);

			const float SavedRadius = AComponent->WheelConfigs[ConfigIndex].Radius;
			AComponent->WheelConfigs[ConfigIndex].Radius = -1.0f;
			FString Error;
			const bool bRebuilt = AComponent->TryRebuildTopology(Error);
			AComponent->WheelConfigs[ConfigIndex].Radius = SavedRadius;

			AddCheck(!bRebuilt, TEXT("T115 非法 Radius 重建不应成功"));
			AddCheck(!Error.IsEmpty(), TEXT("T115 失败重建未返回错误文本"));
			AddMetric(TEXT("t115_failed_rebuild_result"), bRebuilt ? 1.0 : 0.0);
			AddMetric(TEXT("t115_failed_rebuild_has_error"), Error.IsEmpty() ? 0.0 : 1.0);

			FCirrovaWheelRoleSample AfterSample;
			const bool bRawOk = ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, false, TEXT("T115 失败重建后 A 旧句柄"), &AfterSample
			);
			const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, true, TEXT("T115 失败重建后 A 旧句柄")
			);
			AddCheck(bRawOk && bPresOk, TEXT("T115 失败重建后旧句柄应保持 SampleValid 且与遥测一致"));

			FCirrovaRoleHandle Resolved;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult ResolveResult = AComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")),
				Resolved
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::HandleResolved && HandlesEqual(Resolved, AHandle),
				FString::Printf(
					TEXT("T115 失败重建改变了句柄身份：解析 %s，旧 %s，新 %s"),
					RoleResultText(ResolveResult),
					*HandleText(AHandle),
					*HandleText(Resolved)
				)
			);
			AddMetric(TEXT("t115_failed_rebuild_kept_generation"), Resolved.VehicleGeneration);
			AddMetric(TEXT("t115_failed_rebuild_kept_layout_id"), static_cast<double>(Resolved.LayoutId));
			AddMetric(TEXT("t115_failed_rebuild_sample_travel_diff"), FMath::Abs(AfterSample.TravelM - BeforeSample.TravelM));
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 失败重建后 B"));
		}

		void VerifyFailedRebuildPersisted()
		{
			ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, false, TEXT("T115 失败重建等待后 A 旧句柄")
			);
			ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, true, TEXT("T115 失败重建等待后 A 旧句柄")
			);
			FCirrovaRoleHandle Resolved;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult QueryResult = AComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")),
				Resolved
			);
			AddCheck(
				QueryResult == ECirrovaRoleQueryResult::HandleResolved && HandlesEqual(Resolved, AHandle),
				FString::Printf(
					TEXT("T115 失败重建等待后 A 代次/布局变化：解析 %s，基线 %s，当前 %s"),
					RoleResultText(QueryResult),
					*HandleText(AHandle),
					*HandleText(Resolved)
				)
			);
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 失败重建等待后 B"));
		}

		void RunDisable()
		{
			const int32 ConfigIndex = FindConfigIndexForStableId(AComponent, FrontLeftAStableId);
			AddCheck(
				AComponent->WheelConfigs.IsValidIndex(ConfigIndex),
				TEXT("T115 禁用：未找到 StableId 17 的轮配置")
			);
			if (!AComponent->WheelConfigs.IsValidIndex(ConfigIndex)) { return; }

			const FCirrovaRoleHandle OldHandle = AHandle;
			const bool bDisabled = AComponent->SetWheelEnabled(ConfigIndex, false);
			AddCheck(bDisabled, TEXT("T115 禁用 A 的 StableId 17 失败"));
			AddMetric(TEXT("t115_disable_result"), bDisabled ? 1.0 : 0.0);

			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldRaw = AComponent->ReadWheelRoleRaw(OldHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldPres = AComponent->ReadWheelRolePresentation(OldHandle, Sample);
			AddCheck(
				OldRaw == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T115 禁用后旧句柄原始读取返回 %s，期望 StaleHandle"),
					RoleResultText(OldRaw)
				)
			);
			AddCheck(
				OldPres == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T115 禁用后旧句柄表现读取返回 %s，期望 StaleHandle"),
					RoleResultText(OldPres)
				)
			);

			FCirrovaRoleHandle UnavailableHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult FrontLeftResult = AComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")),
				UnavailableHandle
			);
			AddCheck(
				FrontLeftResult == ECirrovaRoleQueryResult::ProviderUnavailable,
				FString::Printf(
					TEXT("T115 禁用后 FrontLeft 解析返回 %s，期望 ProviderUnavailable"),
					RoleResultText(FrontLeftResult)
				)
			);
			AddCheck(
				HasRoleDiagnostic(AComponent, FName(TEXT("Role.ProviderUnavailable")), FName(TEXT("FrontLeft"))),
				TEXT("T115 禁用后诊断缺少 Role.ProviderUnavailable（FrontLeft）")
			);

			// 通过仍启用的 Aux 角色记录禁用态代次/布局，证明成功重建改变了身份与布局。
			FCirrovaRoleHandle AuxHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult AuxResult = AComponent->ResolveWheelRole(
				FName(TEXT("Aux")),
				AuxHandle
			);
			AddCheck(
				AuxResult == ECirrovaRoleQueryResult::HandleResolved,
				FString::Printf(
					TEXT("T115 禁用后 Aux 解析返回 %s，期望 HandleResolved"),
					RoleResultText(AuxResult)
				)
			);
			if (AuxResult == ECirrovaRoleQueryResult::HandleResolved)
			{
				DisabledAuxHandle = AuxHandle;
				AddCheck(
					AuxHandle.VehicleGeneration > OldHandle.VehicleGeneration,
					FString::Printf(
						TEXT("T115 禁用后车辆代次未递增：旧 %d，新 %d"),
						OldHandle.VehicleGeneration,
						AuxHandle.VehicleGeneration
					)
				);
				AddCheck(
					AuxHandle.LayoutId != OldHandle.LayoutId,
					FString::Printf(
						TEXT("T115 禁用后布局未改变：旧 %lld，新 %lld"),
						static_cast<long long>(OldHandle.LayoutId),
						static_cast<long long>(AuxHandle.LayoutId)
					)
				);
				AddMetric(TEXT("t115_disabled_generation"), AuxHandle.VehicleGeneration);
				AddMetric(TEXT("t115_disabled_layout_id"), static_cast<double>(AuxHandle.LayoutId));
			}
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 禁用 A 后 B"));
		}

		void VerifyDisabledState()
		{
			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldRaw = AComponent->ReadWheelRoleRaw(AHandle, Sample);
			AddCheck(
				OldRaw == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T115 禁用等待后旧句柄返回 %s，期望 StaleHandle"),
					RoleResultText(OldRaw)
				)
			);
			FCirrovaRoleHandle TempHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult FrontLeftResult = AComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")),
				TempHandle
			);
			AddCheck(
				FrontLeftResult == ECirrovaRoleQueryResult::ProviderUnavailable,
				FString::Printf(
					TEXT("T115 禁用等待后 FrontLeft 解析返回 %s，期望 ProviderUnavailable"),
					RoleResultText(FrontLeftResult)
				)
			);
			AddCheck(
				HasRoleDiagnostic(AComponent, FName(TEXT("Role.ProviderUnavailable")), FName(TEXT("FrontLeft"))),
				TEXT("T115 禁用等待后诊断缺少 Role.ProviderUnavailable（FrontLeft）")
			);
			FCirrovaRoleHandle AuxHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult AuxResult = AComponent->ResolveWheelRole(
				FName(TEXT("Aux")),
				AuxHandle
			);
			AddCheck(
				AuxResult == ECirrovaRoleQueryResult::HandleResolved
					&& HandlesEqual(AuxHandle, DisabledAuxHandle),
				FString::Printf(
					TEXT("T115 禁用等待期间 A 布局被改动：解析 %s，基线 %s，当前 %s"),
					RoleResultText(AuxResult),
					*HandleText(DisabledAuxHandle),
					*HandleText(AuxHandle)
				)
			);
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 禁用等待后 B"));
		}

		void RunReEnable()
		{
			const int32 ConfigIndex = FindConfigIndexForStableId(AComponent, FrontLeftAStableId);
			AddCheck(
				AComponent->WheelConfigs.IsValidIndex(ConfigIndex),
				TEXT("T115 重新启用：未找到 StableId 17 的轮配置")
			);
			if (!AComponent->WheelConfigs.IsValidIndex(ConfigIndex)) { return; }

			const FCirrovaRoleHandle OldHandle = AHandle;
			const bool bEnabled = AComponent->SetWheelEnabled(ConfigIndex, true);
			AddCheck(bEnabled, TEXT("T115 重新启用 A 的 StableId 17 失败"));
			AddMetric(TEXT("t115_reenable_result"), bEnabled ? 1.0 : 0.0);

			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldRaw = AComponent->ReadWheelRoleRaw(OldHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldPres = AComponent->ReadWheelRolePresentation(OldHandle, Sample);
			AddCheck(
				OldRaw == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T115 重新启用后旧句柄原始读取返回 %s，期望 StaleHandle"),
					RoleResultText(OldRaw)
				)
			);
			AddCheck(
				OldPres == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T115 重新启用后旧句柄表现读取返回 %s，期望 StaleHandle"),
					RoleResultText(OldPres)
				)
			);

			FCirrovaRoleHandle NewHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult ResolveResult = AComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")),
				NewHandle
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::HandleResolved,
				FString::Printf(
					TEXT("T115 重新启用后 FrontLeft 解析返回 %s，期望 HandleResolved"),
					RoleResultText(ResolveResult)
				)
			);
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved) { return; }

			AddCheck(
				NewHandle.ComponentInstanceId == OldHandle.ComponentInstanceId,
				TEXT("T115 重新启用后组件实例 ID 发生变化")
			);
			AddCheck(
				NewHandle.ProviderStableId == FrontLeftAStableId,
				FString::Printf(
					TEXT("T115 重新启用后 FrontLeft 稳定标识 %lld != %d"),
					static_cast<long long>(NewHandle.ProviderStableId),
					FrontLeftAStableId
				)
			);
			AddCheck(
				NewHandle.VehicleGeneration > OldHandle.VehicleGeneration,
				FString::Printf(
					TEXT("T115 重新启用后车辆代次未递增：旧 %d，新 %d"),
					OldHandle.VehicleGeneration,
					NewHandle.VehicleGeneration
				)
			);
			AddCheck(
				NewHandle.LayoutId != DisabledAuxHandle.LayoutId,
				FString::Printf(
					TEXT("T115 重新启用后相对禁用态布局未改变：禁用态 %lld，当前 %lld"),
					static_cast<long long>(DisabledAuxHandle.LayoutId),
					static_cast<long long>(NewHandle.LayoutId)
				)
			);
			AddCheck(
				NewHandle.LayoutId == OldHandle.LayoutId,
				FString::Printf(
					TEXT("T115 重新启用应恢复原四轮布局：原 %lld，当前 %lld"),
					static_cast<long long>(OldHandle.LayoutId),
					static_cast<long long>(NewHandle.LayoutId)
				)
			);

			FCirrovaRoleHandle NewAuxHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult AuxResult = AComponent->ResolveWheelRole(
				FName(TEXT("Aux")),
				NewAuxHandle
			);
			AddCheck(
				AuxResult == ECirrovaRoleQueryResult::HandleResolved
					&& NewAuxHandle.VehicleGeneration == NewHandle.VehicleGeneration
					&& NewAuxHandle.LayoutId == NewHandle.LayoutId,
				FString::Printf(
					TEXT("T115 重新启用后 Aux 身份与 FrontLeft 不一致：Aux %s，FrontLeft %s"),
					*HandleText(NewAuxHandle),
					*HandleText(NewHandle)
				)
			);

			// 立即读取必须等待新代次首个输出。
			++RoleQueryCount;
			const ECirrovaRoleQueryResult RawImmediate = AComponent->ReadWheelRoleRaw(NewHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult PresImmediate = AComponent->ReadWheelRolePresentation(NewHandle, Sample);
			AddCheck(
				RawImmediate == ECirrovaRoleQueryResult::PendingSample,
				FString::Printf(
					TEXT("T115 重新启用后立即原始读取返回 %s，期望 PendingSample"),
					RoleResultText(RawImmediate)
				)
			);
			AddCheck(
				PresImmediate == ECirrovaRoleQueryResult::PendingSample,
				FString::Printf(
					TEXT("T115 重新启用后立即表现读取返回 %s，期望 PendingSample"),
					RoleResultText(PresImmediate)
				)
			);

			AHandle = NewHandle;
			AddMetric(TEXT("t115_reenabled_generation"), NewHandle.VehicleGeneration);
			AddMetric(TEXT("t115_reenabled_layout_id"), static_cast<double>(NewHandle.LayoutId));
			AddMetric(TEXT("t115_reenable_restored_layout"), NewHandle.LayoutId == OldHandle.LayoutId ? 1.0 : 0.0);
			AddMetric(TEXT("t115_reenable_immediate_pending"), RawImmediate == ECirrovaRoleQueryResult::PendingSample ? 1.0 : 0.0);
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
			const auto IsFatalWaitResult = [](const ECirrovaRoleQueryResult WaitResult)
			{
				return WaitResult == ECirrovaRoleQueryResult::StaleHandle
					|| WaitResult == ECirrovaRoleQueryResult::InvalidHandle
					|| WaitResult == ECirrovaRoleQueryResult::ProviderUnavailable
					|| WaitResult == ECirrovaRoleQueryResult::RoleInvalid
					|| WaitResult == ECirrovaRoleQueryResult::RoleNotDeclared
					|| WaitResult == ECirrovaRoleQueryResult::Unbound;
			};
			if (IsFatalWaitResult(RawResult) || IsFatalWaitResult(PresResult))
			{
				AddFailure(FString::Printf(
					TEXT("%s：等待样本时出现不可恢复状态（原始 %s，表现 %s）"),
					*Context,
					RoleResultText(RawResult),
					RoleResultText(PresResult)
				));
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
				AComponent, AHandle, false, TEXT("T115 重新启用后 A FrontLeft"), &RawSample
			);
			const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, true, TEXT("T115 重新启用后 A FrontLeft"), &PresSample
			);
			AddCheck(
				bRawOk && bPresOk,
				TEXT("T115 重新启用后 A FrontLeft 样本与原始/表现遥测不一致")
			);
			FCirrovaRoleHandle Resolved;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult ResolveResult = AComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")),
				Resolved
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::HandleResolved && HandlesEqual(Resolved, AHandle),
				FString::Printf(
					TEXT("T115 重新启用样本有效后句柄变化：解析 %s，基线 %s，当前 %s"),
					RoleResultText(ResolveResult),
					*HandleText(AHandle),
					*HandleText(Resolved)
				)
			);
			AddMetric(TEXT("t115_reenabled_sample_steer_deg"), RawSample.SteerAngleDegrees);
			AddMetric(TEXT("t115_reenabled_sample_spin_rad"), RawSample.SpinAngleRad);
			AddMetric(TEXT("t115_reenabled_sample_travel_m"), RawSample.TravelM);
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 重新启用样本有效后 B"));
		}

		void RunReorder()
		{
			if (AComponent->WheelConfigs.Num() < 2)
			{
				AddFailure(TEXT("T115 重排：轮配置不足两项"));
				return;
			}
			const int32 Stable17ConfigIndex = FindConfigIndexForStableId(AComponent, FrontLeftAStableId);
			if (!AComponent->WheelConfigs.IsValidIndex(Stable17ConfigIndex))
			{
				AddFailure(TEXT("T115 重排：未找到 StableId 17 的轮配置"));
				return;
			}
			const int32 OtherConfigIndex = Stable17ConfigIndex == 0 ? 1 : 0;
			if (!AComponent->WheelConfigs.IsValidIndex(OtherConfigIndex))
			{
				AddFailure(TEXT("T115 重排：交换目标配置索引无效"));
				return;
			}

			const FCirrovaRoleHandle PreReorderHandle = AHandle;
			const int32 BeforeStableIdA = AComponent->WheelConfigs[Stable17ConfigIndex].StableId;
			const int32 BeforeStableIdB = AComponent->WheelConfigs[OtherConfigIndex].StableId;
			Swap(
				AComponent->WheelConfigs[Stable17ConfigIndex],
				AComponent->WheelConfigs[OtherConfigIndex]
			);
			FString Error;
			const bool bRebuilt = AComponent->TryRebuildTopology(Error);
			AddCheck(bRebuilt, FString::Printf(TEXT("T115 重排重建失败：%s"), *Error));
			AddMetric(TEXT("t115_reorder_result"), bRebuilt ? 1.0 : 0.0);
			if (!bRebuilt) { return; }

			AddCheck(
				AComponent->WheelConfigs[Stable17ConfigIndex].StableId == BeforeStableIdB
					&& AComponent->WheelConfigs[OtherConfigIndex].StableId == BeforeStableIdA,
				TEXT("T115 重排后轮配置整项交换身份不一致")
			);

			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldRaw = AComponent->ReadWheelRoleRaw(PreReorderHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldPres = AComponent->ReadWheelRolePresentation(PreReorderHandle, Sample);
			AddCheck(
				OldRaw == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T115 重排后旧句柄原始读取返回 %s，期望 StaleHandle"),
					RoleResultText(OldRaw)
				)
			);
			AddCheck(
				OldPres == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T115 重排后旧句柄表现读取返回 %s，期望 StaleHandle"),
					RoleResultText(OldPres)
				)
			);

			FCirrovaRoleHandle NewHandle;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult ResolveResult = AComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")),
				NewHandle
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::HandleResolved,
				FString::Printf(
					TEXT("T115 重排后 FrontLeft 解析返回 %s，期望 HandleResolved"),
					RoleResultText(ResolveResult)
				)
			);
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved) { return; }

			AddCheck(
				NewHandle.VehicleGeneration > PreReorderHandle.VehicleGeneration,
				FString::Printf(
					TEXT("T115 重排后车辆代次未递增：旧 %d，新 %d"),
					PreReorderHandle.VehicleGeneration,
					NewHandle.VehicleGeneration
				)
			);
			AddCheck(
				NewHandle.LayoutId != PreReorderHandle.LayoutId,
				FString::Printf(
					TEXT("T115 重排后布局未改变：旧 %lld，新 %lld"),
					static_cast<long long>(PreReorderHandle.LayoutId),
					static_cast<long long>(NewHandle.LayoutId)
				)
			);
			AddCheck(
				NewHandle.WheelSlot != PreReorderHandle.WheelSlot
					&& NewHandle.WheelSlot == OtherConfigIndex,
				FString::Printf(
					TEXT("T115 重排后槽位未随布局变化：旧 %d，新 %d，期望 %d"),
					PreReorderHandle.WheelSlot,
					NewHandle.WheelSlot,
					OtherConfigIndex
				)
			);
			AddCheck(
				NewHandle.ProviderStableId == FrontLeftAStableId,
				FString::Printf(
					TEXT("T115 重排后 FrontLeft 稳定标识 %lld != %d"),
					static_cast<long long>(NewHandle.ProviderStableId),
					FrontLeftAStableId
				)
			);

			++RoleQueryCount;
			const ECirrovaRoleQueryResult RawImmediate = AComponent->ReadWheelRoleRaw(NewHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult PresImmediate = AComponent->ReadWheelRolePresentation(NewHandle, Sample);
			AddCheck(
				RawImmediate == ECirrovaRoleQueryResult::PendingSample,
				FString::Printf(
					TEXT("T115 重排后立即原始读取返回 %s，期望 PendingSample"),
					RoleResultText(RawImmediate)
				)
			);
			AddCheck(
				PresImmediate == ECirrovaRoleQueryResult::PendingSample,
				FString::Printf(
					TEXT("T115 重排后立即表现读取返回 %s，期望 PendingSample"),
					RoleResultText(PresImmediate)
				)
			);

			AHandle = NewHandle;
			ReorderedASlot = NewHandle.WheelSlot;
			AddMetric(TEXT("t115_reordered_generation"), NewHandle.VehicleGeneration);
			AddMetric(TEXT("t115_reordered_layout_id"), static_cast<double>(NewHandle.LayoutId));
			AddMetric(TEXT("t115_reordered_slot"), NewHandle.WheelSlot);
			AddMetric(TEXT("t115_reorder_immediate_pending"), RawImmediate == ECirrovaRoleQueryResult::PendingSample ? 1.0 : 0.0);
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 重排后 B"));
		}

		void EvaluateReorderedSamples()
		{
			FCirrovaWheelRoleSample RawSample;
			FCirrovaWheelRoleSample PresSample;
			const bool bRawOk = ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, false, TEXT("T115 重排后 A FrontLeft"), &RawSample
			);
			const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, true, TEXT("T115 重排后 A FrontLeft"), &PresSample
			);
			AddCheck(
				bRawOk && bPresOk,
				TEXT("T115 重排后 A FrontLeft 样本与新槽位遥测不一致")
			);
			FCirrovaRoleHandle Resolved;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult ResolveResult = AComponent->ResolveWheelRole(
				FName(TEXT("FrontLeft")),
				Resolved
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::HandleResolved && HandlesEqual(Resolved, AHandle),
				FString::Printf(
					TEXT("T115 重排样本有效后句柄变化：解析 %s，基线 %s，当前 %s"),
					RoleResultText(ResolveResult),
					*HandleText(AHandle),
					*HandleText(Resolved)
				)
			);
			AddMetric(TEXT("t115_reordered_sample_steer_deg"), RawSample.SteerAngleDegrees);
			AddMetric(TEXT("t115_reordered_sample_spin_rad"), RawSample.SpinAngleRad);
			AddMetric(TEXT("t115_reordered_sample_travel_m"), RawSample.TravelM);
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 重排样本有效后 B"));
		}

		void RunDestroyAndRespawnA(FCirrovaTestHarness& Harness)
		{
			ValidateBeforeDestroy();

			DestroyedAHandle = AHandle;
			DestroyedAMarkerName = AMarkerName;
			DestroyedAActorName = AVehicle ? AVehicle->GetName() : FString();
			AActor* OldActor = AVehicle;
			AVehicle = nullptr;
			AComponent = nullptr;
			if (OldActor) { OldActor->Destroy(); }

			FCirrovaTestVehicleSetup SetupA2;
			SetupA2.bEnableAerodynamics = false;
			SetupA2.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (int32 Index = 0; Index < Vehicle.WheelConfigs.Num() && Index < RoleWheelCount; ++Index)
				{
					Vehicle.WheelConfigs[Index].StableId = AStableIds[Index];
				}
				AddWheelRoleDeclaration(Vehicle, FName(TEXT("FrontLeft")));
				AddWheelRoleDeclaration(Vehicle, FName(TEXT("Aux")));
				AddWheelRoleDeclaration(Vehicle, FName(TEXT("Spare")));
				AddWheelRoleBinding(Vehicle, FName(TEXT("FrontLeft")), FrontLeftAStableId);
				AddWheelRoleBinding(Vehicle, FName(TEXT("Aux")), AStableIds[1]);
			};
			A2Vehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(GroundTransform, 0.02f, 0.0f, 18.0f),
				SetupA2
			);
			if (!A2Vehicle)
			{
				AddFailure(TEXT("T115 A2 载具创建失败"));
				Fail(TEXT(""));
				return;
			}
			A2Index = Harness.GetVehicleCount() - 1;
			Harness.SetVehicleLabel(A2Index, TEXT("t115_a2"));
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
				FString::Printf(
					TEXT("T115 A2 与旧 A/B 标记组件名未区分：旧 A %s，A2 %s，B %s"),
					*DestroyedAMarkerName,
					*A2MarkerName,
					*BMarkerName
				)
			);
			AddCheck(
				A2Vehicle->GetName() != DestroyedAActorName,
				FString::Printf(
					TEXT("T115 A2 Actor 名与旧 A 相同：%s"),
					*A2Vehicle->GetName()
				)
			);
			if (A2Component->WheelConfigs.Num() != RoleWheelCount)
			{
				AddFailure(FString::Printf(
					TEXT("T115 A2 轮配置数量 %d 不是 %d"),
					A2Component->WheelConfigs.Num(),
					RoleWheelCount
				));
			}

			// 在 A2 未产生任何输出前读取旧 A 句柄也必须识别为陈旧。
			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult StaleOnA2Raw = A2Component->ReadWheelRoleRaw(DestroyedAHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult StaleOnA2Pres = A2Component->ReadWheelRolePresentation(DestroyedAHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult StaleOnBRaw = BComponent->ReadWheelRoleRaw(DestroyedAHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult StaleOnBPres = BComponent->ReadWheelRolePresentation(DestroyedAHandle, Sample);
			AddCheck(
				StaleOnA2Raw == ECirrovaRoleQueryResult::StaleHandle
					&& StaleOnA2Pres == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T115 旧 A 句柄在 A2 上读取未返回 StaleHandle：原始 %s，表现 %s"),
					RoleResultText(StaleOnA2Raw),
					RoleResultText(StaleOnA2Pres)
				)
			);
			AddCheck(
				StaleOnBRaw == ECirrovaRoleQueryResult::StaleHandle
					&& StaleOnBPres == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T115 旧 A 句柄在 B 上读取未返回 StaleHandle：原始 %s，表现 %s"),
					RoleResultText(StaleOnBRaw),
					RoleResultText(StaleOnBPres)
				)
			);

			++RoleQueryCount;
			const ECirrovaRoleQueryResult ResolveResult = A2Component->ResolveWheelRole(
				FName(TEXT("FrontLeft")),
				A2Handle
			);
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved)
			{
				Fail(FString::Printf(
					TEXT("T115 A2 FrontLeft 解析失败：%s"),
					RoleResultText(ResolveResult)
				));
				return;
			}
			{
				AddCheck(
					A2Handle.ComponentInstanceId != DestroyedAHandle.ComponentInstanceId,
					FString::Printf(
						TEXT("T115 A2 组件实例 ID %d 与旧 A %d 相同"),
						A2Handle.ComponentInstanceId,
						DestroyedAHandle.ComponentInstanceId
					)
				);
				AddCheck(
					A2Handle.VehicleGeneration != DestroyedAHandle.VehicleGeneration,
					FString::Printf(
						TEXT("T115 A2 车辆代次 %d 与旧 A %d 相同"),
						A2Handle.VehicleGeneration,
						DestroyedAHandle.VehicleGeneration
					)
				);
				AddCheck(
					A2Handle.ProviderStableId == FrontLeftAStableId,
					FString::Printf(
						TEXT("T115 A2 FrontLeft 稳定标识 %lld != %d"),
						static_cast<long long>(A2Handle.ProviderStableId),
						FrontLeftAStableId
					)
				);
				AddMetric(TEXT("t115_a2_component_instance_id"), A2Handle.ComponentInstanceId);
				AddMetric(TEXT("t115_a2_generation"), A2Handle.VehicleGeneration);
				AddMetric(TEXT("t115_a2_layout_id"), static_cast<double>(A2Handle.LayoutId));
				AddMetric(TEXT("t115_destroyed_a_component_instance_id"), DestroyedAHandle.ComponentInstanceId);
				AddMetric(TEXT("t115_destroyed_a_generation"), DestroyedAHandle.VehicleGeneration);
			}
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 A 销毁重建后 B"));
		}

		void ValidateBeforeDestroy()
		{
			FCirrovaWheelRoleSample Sample;
			ValidateRoleSampleMatchesTelemetry(
				AComponent, AHandle, false, TEXT("T115 销毁前 A FrontLeft"), &Sample
			);
			AddMetric(TEXT("t115_destroyed_a_sample_steer_deg"), Sample.SteerAngleDegrees);
			AddMetric(TEXT("t115_destroyed_a_sample_spin_rad"), Sample.SpinAngleRad);
			AddMetric(TEXT("t115_destroyed_a_sample_travel_m"), Sample.TravelM);
			AddMetric(TEXT("t115_destroyed_a_slot"), AHandle.WheelSlot);
		}

		void EvaluateA2Samples()
		{
			FCirrovaWheelRoleSample RawSample;
			FCirrovaWheelRoleSample PresSample;
			const bool bRawOk = ValidateRoleSampleMatchesTelemetry(
				A2Component, A2Handle, false, TEXT("T115 A2 FrontLeft"), &RawSample
			);
			const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
				A2Component, A2Handle, true, TEXT("T115 A2 FrontLeft"), &PresSample
			);
			AddCheck(
				bRawOk && bPresOk,
				TEXT("T115 A2 FrontLeft 样本与原始/表现遥测不一致")
			);
			FCirrovaWheelRoleSample Sample;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldOnA2 = A2Component->ReadWheelRoleRaw(DestroyedAHandle, Sample);
			++RoleQueryCount;
			const ECirrovaRoleQueryResult OldOnB = BComponent->ReadWheelRoleRaw(DestroyedAHandle, Sample);
			AddCheck(
				OldOnA2 == ECirrovaRoleQueryResult::StaleHandle
					&& OldOnB == ECirrovaRoleQueryResult::StaleHandle,
				FString::Printf(
					TEXT("T115 A2 样本有效后旧 A 句柄仍应为 StaleHandle：A2 %s，B %s"),
					RoleResultText(OldOnA2),
					RoleResultText(OldOnB)
				)
			);
			FCirrovaRoleHandle Resolved;
			++RoleQueryCount;
			const ECirrovaRoleQueryResult ResolveResult = A2Component->ResolveWheelRole(
				FName(TEXT("FrontLeft")),
				Resolved
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::HandleResolved && HandlesEqual(Resolved, A2Handle),
				FString::Printf(
					TEXT("T115 A2 样本有效后句柄变化：解析 %s，基线 %s，当前 %s"),
					RoleResultText(ResolveResult),
					*HandleText(A2Handle),
					*HandleText(Resolved)
				)
			);
			AddMetric(TEXT("t115_a2_sample_steer_deg"), RawSample.SteerAngleDegrees);
			AddMetric(TEXT("t115_a2_sample_spin_rad"), RawSample.SpinAngleRad);
			AddMetric(TEXT("t115_a2_sample_travel_m"), RawSample.TravelM);
			AddMetric(TEXT("t115_a2_sample_slot"), A2Handle.WheelSlot);
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 A2 样本有效后 B"));
		}

		void SpawnAirborneVehicle(FCirrovaTestHarness& Harness)
		{
			FCirrovaTestVehicleSetup SetupAir;
			SetupAir.bEnableAerodynamics = false;
			SetupAir.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (int32 Index = 0; Index < Vehicle.WheelConfigs.Num() && Index < RoleWheelCount; ++Index)
				{
					Vehicle.WheelConfigs[Index].StableId = RoleAirStableIds[Index];
				}
				AddWheelRoleDeclaration(Vehicle, FName(TEXT("FrontLeft")));
				AddWheelRoleBinding(Vehicle, FName(TEXT("FrontLeft")), FrontLeftAirStableId);
			};
			AirVehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(GroundTransform, 12.0f, 0.0f, 35.0f),
				SetupAir
			);
			if (!AirVehicle)
			{
				AddFailure(TEXT("T115 高空载具创建失败"));
				Fail(TEXT(""));
				return;
			}
			AirIndex = Harness.GetVehicleCount() - 1;
			Harness.SetVehicleLabel(AirIndex, TEXT("t115_air"));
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
				FName(TEXT("FrontLeft")),
				AirHandle
			);
			if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved)
			{
				Fail(FString::Printf(
					TEXT("T115 高空载具 FrontLeft 解析失败：%s"),
					RoleResultText(ResolveResult)
				));
				return;
			}
			AddCheck(
				AirHandle.ProviderStableId == FrontLeftAirStableId,
				FString::Printf(
					TEXT("T115 高空载具 FrontLeft 稳定标识 %lld != %d"),
					static_cast<long long>(AirHandle.ProviderStableId),
					FrontLeftAirStableId
				)
			);
			AddMetric(TEXT("t115_air_slot"), AirHandle.WheelSlot);
			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 高空载具生成后 B"));
		}

		void EvaluateAirborneSamplesAndFinish()
		{
			FCirrovaWheelRoleSample RawSample;
			FCirrovaWheelRoleSample PresSample;
			const bool bRawOk = ValidateRoleSampleMatchesTelemetry(
				AirComponent, AirHandle, false, TEXT("T115 高空 FrontLeft"), &RawSample
			);
			const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
				AirComponent, AirHandle, true, TEXT("T115 高空 FrontLeft"), &PresSample
			);
			AddCheck(
				bRawOk,
				TEXT("T115 高空合法零值样本未通过状态/TravelM 校验")
			);
			AddCheck(
				bPresOk,
				TEXT("T115 高空表现样本与遥测不一致")
			);
			AddCheck(
				RawSample.SteerAngleDegrees == 0.0f,
				FString::Printf(TEXT("T115 高空静止转向角 %.6f != 0"), RawSample.SteerAngleDegrees)
			);
			AddCheck(
				RawSample.SpinAngleRad == 0.0f,
				FString::Printf(TEXT("T115 高空静止自转角 %.6f != 0"), RawSample.SpinAngleRad)
			);
			AddCheck(!RawSample.bInContact, TEXT("T115 高空静止载具不应接地"));
			AddCheck(
				FMath::IsFinite(RawSample.TravelM),
				FString::Printf(TEXT("T115 高空行程非有限值：%.6f"), RawSample.TravelM)
			);

			AddMetric(TEXT("t115_air_sample_valid"), bRawOk ? 1.0 : 0.0);
			AddMetric(TEXT("t115_air_steer_deg"), RawSample.SteerAngleDegrees);
			AddMetric(TEXT("t115_air_spin_rad"), RawSample.SpinAngleRad);
			AddMetric(TEXT("t115_air_travel_m"), RawSample.TravelM);
			AddMetric(TEXT("t115_air_contact"), RawSample.bInContact ? 1.0 : 0.0);

			CheckObserverUnchanged(BComponent, BInitialHandle, TEXT("T115 结束阶段 B"));
			AddMetric(TEXT("t115_role_query_count"), RoleQueryCount);
			AddMetric(TEXT("t115_observation_lifecycle_checks"), 1.0);

			const FString Summary = FString::Printf(
				TEXT("T115 通过：只读角色契约与生命周期隔离（A/B 标记 %s/%s，A FrontLeft 槽位 %d→%d，B FrontLeft 槽位 %d）"),
				*AMarkerName,
				*BMarkerName,
				InitialASlot,
				ReorderedASlot,
				BInitialHandle.WheelSlot
			);
			Phase = EPhase::Finished;
			Complete(Summary);
		}

		FTransform GroundTransform = FTransform::Identity;
		EPhase Phase = EPhase::InitialDrive;
		float PhaseStartElapsed = 0.0f;

		ACirrovaTestVehicle* AVehicle = nullptr;
		UCirrovaVehicleComponent* AComponent = nullptr;
		ACirrovaTestVehicle* BVehicle = nullptr;
		UCirrovaVehicleComponent* BComponent = nullptr;
		ACirrovaTestVehicle* A2Vehicle = nullptr;
		UCirrovaVehicleComponent* A2Component = nullptr;
		ACirrovaTestVehicle* AirVehicle = nullptr;
		UCirrovaVehicleComponent* AirComponent = nullptr;
		int32 A2Index = INDEX_NONE;
		int32 AirIndex = INDEX_NONE;

		FString AMarkerName;
		FString BMarkerName;
		FString A2MarkerName;
		FString AirMarkerName;
		FString DestroyedAMarkerName;
		FString DestroyedAActorName;

		FCirrovaRoleHandle AHandle;
		FCirrovaRoleHandle BHandle;
		FCirrovaRoleHandle InitialAHandle;
		FCirrovaRoleHandle BInitialHandle;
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

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			if (!Harness.GetWorld())
			{
				Fail(TEXT("T116 缺少测试世界"));
				return;
			}
			V2RoleNames[0] = FName(TEXT("FrontLeft"));
			V2RoleNames[1] = FName(TEXT("FrontLeftGauge"));
			V2RoleNames[2] = FName(TEXT("RearRight"));
			V2RoleStableIds[0] = FrontLeftAStableId;
			V2RoleStableIds[1] = FrontLeftAStableId;
			V2RoleStableIds[2] = AStableIds[3];

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 500.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (int32 Index = 0; Index < Vehicle.WheelConfigs.Num() && Index < RoleWheelCount; ++Index)
				{
					Vehicle.WheelConfigs[Index].StableId = AStableIds[Index];
				}
				AddWheelRoleDeclaration(Vehicle, FName(TEXT("FrontLeft")));
				AddWheelRoleDeclaration(Vehicle, FName(TEXT("FrontLeftGauge")));
				AddWheelRoleDeclaration(Vehicle, FName(TEXT("RearRight")));
				AddWheelRoleBinding(Vehicle, FName(TEXT("FrontLeft")), FrontLeftAStableId);
				AddWheelRoleBinding(Vehicle, FName(TEXT("FrontLeftGauge")), FrontLeftAStableId);
				AddWheelRoleBinding(Vehicle, FName(TEXT("RearRight")), AStableIds[3]);
			};

			const float LateralOffsets[3] = {-15.0f, 0.0f, 15.0f};
			const TCHAR* Labels[3] = {TEXT("t116_v0"), TEXT("t116_v1"), TEXT("t116_v2")};
			for (int32 Index = 0; Index < 3; ++Index)
			{
				Vehicles[Index] = Harness.SpawnVehicle(
					Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, LateralOffsets[Index]),
					Setup
				);
				if (!Vehicles[Index] || !Vehicles[Index]->GetVehicleComponent())
				{
					Fail(FString::Printf(TEXT("T116 载具 V%d 创建失败"), Index));
					return;
				}
				VehicleIndices[Index] = Harness.GetVehicleCount() - 1;
				Harness.SetVehicleLabel(VehicleIndices[Index], Labels[Index]);
				Components[Index] = Vehicles[Index]->GetVehicleComponent();
				InitialLocations[Index] = Vehicles[Index]->GetActorLocation();
				if (Components[Index]->WheelConfigs.Num() != RoleWheelCount)
				{
					Fail(FString::Printf(
						TEXT("T116 载具 V%d 轮配置数量 %d 不是 %d"),
						Index,
						Components[Index]->WheelConfigs.Num(),
						RoleWheelCount
					));
					return;
				}
				StartTopology[Index] = CaptureTopology(Components[Index]);
				Vehicles[Index]->SetInputs(T116Throttle, T116Steering, 0.0f, RoleDriveGear);
			}

			PhaseStartElapsed = Elapsed;
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (bCompleted) { return; }
			for (int32 Index = 0; Index < 3; ++Index)
			{
				if (!IsValid(Vehicles[Index]) || !Components[Index])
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
		void ObserveFrame()
		{
			++ObserveFrames;

			// V1：每帧解析一次 FrontLeft 并读取原始/表现样本。
			{
				FCirrovaRoleHandle Handle;
				++V1ResolveCalls;
				const ECirrovaRoleQueryResult ResolveResult = Components[1]->ResolveWheelRole(
					FName(TEXT("FrontLeft")),
					Handle
				);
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
					V2RoleNames[RoleIndex],
					Handle
				);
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
				FString::Printf(
					TEXT("T116 V1 每帧应解析一次：调用 %d，观察帧 %d"),
					V1ResolveCalls,
					ObserveFrames
				)
			);
			AddCheck(
				V2ResolveCalls == ObserveFrames * V2RoleCount,
				FString::Printf(
					TEXT("T116 V2 每帧应按角色解析：调用 %d，期望 %d"),
					V2ResolveCalls,
					ObserveFrames * V2RoleCount
				)
			);
			AddCheck(
				V1LastResolve == ECirrovaRoleQueryResult::HandleResolved
					&& V1RawStatus == ECirrovaRoleQueryResult::SampleValid
					&& V1PresStatus == ECirrovaRoleQueryResult::SampleValid,
				TEXT("T116 V1 末帧角色样本未处于有效状态")
			);
			for (int32 RoleIndex = 0; RoleIndex < V2RoleCount; ++RoleIndex)
			{
				AddCheck(
					V2LastResolve[RoleIndex] == ECirrovaRoleQueryResult::HandleResolved
						&& V2RawStatus[RoleIndex] == ECirrovaRoleQueryResult::SampleValid
						&& V2PresStatus[RoleIndex] == ECirrovaRoleQueryResult::SampleValid,
					FString::Printf(
						TEXT("T116 V2 末帧角色 %s 样本未处于有效状态（解析 %s，原始 %s，表现 %s）"),
						*V2RoleNames[RoleIndex].ToString(),
						RoleResultText(V2LastResolve[RoleIndex]),
						RoleResultText(V2RawStatus[RoleIndex]),
						RoleResultText(V2PresStatus[RoleIndex])
					)
				);
			}

			// 角色样本与各自原始/表现遥测对照。
			{
				FCirrovaRoleHandle FreshHandle;
				++RoleQueryCount;
				const ECirrovaRoleQueryResult ResolveResult = Components[1]->ResolveWheelRole(
					FName(TEXT("FrontLeft")),
					FreshHandle
				);
				AddCheck(
					ResolveResult == ECirrovaRoleQueryResult::HandleResolved,
					FString::Printf(
						TEXT("T116 V1 FrontLeft 复核解析返回 %s"),
						RoleResultText(ResolveResult)
					)
				);
				FCirrovaWheelRoleSample RawSample;
				FCirrovaWheelRoleSample PresSample;
				const bool bRawOk = ValidateRoleSampleMatchesTelemetry(
					Components[1], FreshHandle, false, TEXT("T116 V1 FrontLeft"), &RawSample
				);
				const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
					Components[1], FreshHandle, true, TEXT("T116 V1 FrontLeft"), &PresSample
				);
				AddCheck(bRawOk && bPresOk, TEXT("T116 V1 FrontLeft 样本与遥测不一致"));
				AddMetric(TEXT("t116_v1_sample_steer_deg"), RawSample.SteerAngleDegrees);
				AddMetric(TEXT("t116_v1_sample_spin_rad"), RawSample.SpinAngleRad);
				AddMetric(TEXT("t116_v1_sample_travel_m"), RawSample.TravelM);
			}

			for (int32 RoleIndex = 0; RoleIndex < V2RoleCount; ++RoleIndex)
			{
				FCirrovaRoleHandle FreshHandle;
				++RoleQueryCount;
				const ECirrovaRoleQueryResult ResolveResult = Components[2]->ResolveWheelRole(
					V2RoleNames[RoleIndex],
					FreshHandle
				);
				const bool bRepeatedEqual = ResolveResult == ECirrovaRoleQueryResult::HandleResolved
					&& HandlesEqual(FreshHandle, V2Handles[RoleIndex]);
				AddCheck(
					bRepeatedEqual,
					FString::Printf(
						TEXT("T116 V2 角色 %s 重复解析不一致：结果 %s，旧 %s，新 %s"),
						*V2RoleNames[RoleIndex].ToString(),
						RoleResultText(ResolveResult),
						*HandleText(V2Handles[RoleIndex]),
						*HandleText(FreshHandle)
					)
				);
				if (ResolveResult != ECirrovaRoleQueryResult::HandleResolved) { continue; }
				AddCheck(
					FreshHandle.ProviderStableId == V2RoleStableIds[RoleIndex],
					FString::Printf(
						TEXT("T116 V2 角色 %s 稳定标识 %lld != %lld"),
						*V2RoleNames[RoleIndex].ToString(),
						static_cast<long long>(FreshHandle.ProviderStableId),
						static_cast<long long>(V2RoleStableIds[RoleIndex])
					)
				);
				FCirrovaWheelRoleSample RawSample;
				FCirrovaWheelRoleSample PresSample;
				const bool bRawOk = ValidateRoleSampleMatchesTelemetry(
					Components[2],
					FreshHandle,
					false,
					FString::Printf(TEXT("T116 V2 %s"), *V2RoleNames[RoleIndex].ToString()),
					&RawSample
				);
				const bool bPresOk = ValidateRoleSampleMatchesTelemetry(
					Components[2],
					FreshHandle,
					true,
					FString::Printf(TEXT("T116 V2 %s"), *V2RoleNames[RoleIndex].ToString()),
					&PresSample
				);
				AddCheck(bRawOk && bPresOk, FString::Printf(
					TEXT("T116 V2 角色 %s 样本与遥测不一致"),
					*V2RoleNames[RoleIndex].ToString()
				));
			}

			// 两个映射到同一提供者的角色共享同一观测结果。
			if (bV2Resolved[0] && bV2Resolved[1])
			{
				const bool bSharedMetadata = V2Handles[0].ProviderStableId == V2Handles[1].ProviderStableId
					&& V2Handles[0].WheelSlot == V2Handles[1].WheelSlot
					&& V2Handles[0].ComponentInstanceId == V2Handles[1].ComponentInstanceId
					&& V2Handles[0].VehicleGeneration == V2Handles[1].VehicleGeneration
					&& V2Handles[0].LayoutId == V2Handles[1].LayoutId;
				AddCheck(bSharedMetadata, FString::Printf(
					TEXT("T116 V2 FrontLeft 与 FrontLeftGauge 提供者身份不一致：%s / %s"),
					*HandleText(V2Handles[0]),
					*HandleText(V2Handles[1])
				));
				const bool bSharedRaw = V2RawStatus[0] == ECirrovaRoleQueryResult::SampleValid
					&& V2RawStatus[1] == ECirrovaRoleQueryResult::SampleValid
					&& V2RawSamples[0].TravelM == V2RawSamples[1].TravelM
					&& V2RawSamples[0].SteerAngleDegrees == V2RawSamples[1].SteerAngleDegrees
					&& V2RawSamples[0].SpinAngleRad == V2RawSamples[1].SpinAngleRad
					&& V2RawSamples[0].bInContact == V2RawSamples[1].bInContact;
				const bool bSharedPres = V2PresStatus[0] == ECirrovaRoleQueryResult::SampleValid
					&& V2PresStatus[1] == ECirrovaRoleQueryResult::SampleValid
					&& V2PresSamples[0].TravelM == V2PresSamples[1].TravelM
					&& V2PresSamples[0].SteerAngleDegrees == V2PresSamples[1].SteerAngleDegrees
					&& V2PresSamples[0].SpinAngleRad == V2PresSamples[1].SpinAngleRad
					&& V2PresSamples[0].bInContact == V2PresSamples[1].bInContact;
				AddCheck(bSharedRaw && bSharedPres, TEXT("T116 V2 同提供者角色共享观测值不一致"));
				AddMetric(TEXT("t116_v2_shared_provider"), bSharedMetadata && bSharedRaw && bSharedPres ? 1.0 : 0.0);
			}
			else
			{
				AddFailure(TEXT("T116 V2 同提供者角色未同时解析成功"));
			}

			const FCirrovaTestVehicleSample* Latest[3] = {nullptr, nullptr, nullptr};
			bool bMissingSample = false;
			for (int32 Index = 0; Index < 3; ++Index)
			{
				Latest[Index] = Harness.GetLatest(VehicleIndices[Index]);
				AddCheck(
					Latest[Index] != nullptr && Latest[Index]->IsFinite(),
					FString::Printf(TEXT("T116 V%d 缺少有效帧采样"), Index)
				);
				if (!Latest[Index]) { bMissingSample = true; }
			}
			if (bMissingSample)
			{
				Complete(TEXT("T116 缺少有效帧采样"));
				return;
			}
			AddCheck(
				Latest[0]->Time == Latest[1]->Time && Latest[1]->Time == Latest[2]->Time,
				FString::Printf(
					TEXT("T116 三车载具采样时间不一致：%.6f / %.6f / %.6f"),
					Latest[0]->Time,
					Latest[1]->Time,
					Latest[2]->Time
				)
			);

			const FVector V0Displacement = Latest[0]->Location - InitialLocations[0];
			AddCheck(
				V0Displacement.Size() * 0.01f > T116MinDisplacementM,
				FString::Printf(
					TEXT("T116 V0 位移过小：%.6f m"),
					V0Displacement.Size() * 0.01f
				)
			);
			AddMetric(TEXT("t116_v0_displacement_m"), V0Displacement.Size() * 0.01f);

			ComparePhysicsPair(
				TEXT("V1/V0"),
				TEXT("t116_v1_v0"),
				0, 1, Latest, Components
			);
			ComparePhysicsPair(
				TEXT("V2/V0"),
				TEXT("t116_v2_v0"),
				0, 2, Latest, Components
			);
			ComparePhysicsPair(
				TEXT("V2/V1"),
				TEXT("t116_v2_v1"),
				1, 2, Latest, Components
			);

			FTopologyRecord EndTopology[3];
			for (int32 Index = 0; Index < 3; ++Index)
			{
				EndTopology[Index] = CaptureTopology(Components[Index]);
				const bool bUnchanged = TopologyEqual(StartTopology[Index], EndTopology[Index]);
				AddCheck(bUnchanged, FString::Printf(
					TEXT("T116 V%d 阶段首尾拓扑计数变化：边 %d→%d，端口 %d→%d，旋转岛 %d→%d"),
					Index,
					StartTopology[Index].GraphEdges,
					EndTopology[Index].GraphEdges,
					StartTopology[Index].GraphPorts,
					EndTopology[Index].GraphPorts,
					StartTopology[Index].RotationalIslands,
					EndTopology[Index].RotationalIslands
				));
				AddCheck(
					EndTopology[Index].GraphEdges > 0
						&& EndTopology[Index].GraphPorts > 0
						&& EndTopology[Index].RotationalIslands > 0,
					FString::Printf(
						TEXT("T116 V%d 拓扑计数应均为正：边 %d，端口 %d，旋转岛 %d"),
						Index,
						EndTopology[Index].GraphEdges,
						EndTopology[Index].GraphPorts,
						EndTopology[Index].RotationalIslands
					)
				);
				AddMetric(FString::Printf(TEXT("t116_v%d_graph_edges"), Index), EndTopology[Index].GraphEdges);
				AddMetric(FString::Printf(TEXT("t116_v%d_graph_ports"), Index), EndTopology[Index].GraphPorts);
				AddMetric(FString::Printf(TEXT("t116_v%d_rotational_islands"), Index), EndTopology[Index].RotationalIslands);
			}
			AddCheck(
				TopologyEqual(EndTopology[0], EndTopology[1])
					&& TopologyEqual(EndTopology[1], EndTopology[2]),
				FString::Printf(
					TEXT("T116 不同观察者拓扑计数不一致：V0(%d,%d,%d) V1(%d,%d,%d) V2(%d,%d,%d)"),
					EndTopology[0].GraphEdges,
					EndTopology[0].GraphPorts,
					EndTopology[0].RotationalIslands,
					EndTopology[1].GraphEdges,
					EndTopology[1].GraphPorts,
					EndTopology[1].RotationalIslands,
					EndTopology[2].GraphEdges,
					EndTopology[2].GraphPorts,
					EndTopology[2].RotationalIslands
				)
			);

			AddMetric(TEXT("t116_observe_frames"), ObserveFrames);
			AddMetric(TEXT("t116_v0_role_queries"), 0.0);
			AddMetric(TEXT("t116_v1_resolve_calls"), V1ResolveCalls);
			AddMetric(TEXT("t116_v1_read_calls"), V1ReadCalls);
			AddMetric(TEXT("t116_v1_raw_valid_samples"), V1RawValidSamples);
			AddMetric(TEXT("t116_v1_pres_valid_samples"), V1PresValidSamples);
			AddMetric(TEXT("t116_v2_resolve_calls"), V2ResolveCalls);
			AddMetric(TEXT("t116_v2_read_calls"), V2ReadCalls);
			AddMetric(TEXT("t116_v2_raw_valid_samples"), V2RawValidSamples);
			AddMetric(TEXT("t116_v2_pres_valid_samples"), V2PresValidSamples);
			AddMetric(TEXT("t116_role_query_count"), RoleQueryCount);

			Complete(TEXT("T116 通过：0/1/多观察者下物理结果与拓扑计数一致"));
		}

		void ComparePhysicsPair(
			const FString& PairLabel,
			const FString& MetricPrefix,
			const int32 RefIndex,
			const int32 OtherIndex,
			const FCirrovaTestVehicleSample* const Latest[3],
			UCirrovaVehicleComponent* const InComponents[3]
		)
		{
			const FCirrovaTestVehicleSample& Ref = *Latest[RefIndex];
			const FCirrovaTestVehicleSample& Other = *Latest[OtherIndex];
			UCirrovaVehicleComponent* RefComponent = InComponents[RefIndex];
			UCirrovaVehicleComponent* OtherComponent = InComponents[OtherIndex];
			if (!RefComponent || !OtherComponent)
			{
				AddFailure(FString::Printf(TEXT("T116 %s：对比组件为空"), *PairLabel));
				return;
			}

			AddCheck(
				Ref.bGrounded == Other.bGrounded,
				FString::Printf(
					TEXT("T116 %s：接地状态不一致（%d vs %d）"),
					*PairLabel,
					Ref.bGrounded ? 1 : 0,
					Other.bGrounded ? 1 : 0
				)
			);

			const FVector RefDisplacement = Ref.Location - InitialLocations[RefIndex];
			const FVector OtherDisplacement = Other.Location - InitialLocations[OtherIndex];
			const float PositionDiffM = static_cast<float>(
				(OtherDisplacement - RefDisplacement).Size() * 0.01
			);
			const float VelocityDiffMps = static_cast<float>(
				(Other.Velocity - Ref.Velocity).Size() * 0.01
			);
			const float AngularVelocityDiff = static_cast<float>(
				(Other.AngularVelocityDegrees - Ref.AngularVelocityDegrees).Size()
			);
			const float EngineRpmDiff = FMath::Abs(Other.EngineRPM - Ref.EngineRPM);

			AddCheck(
				PositionDiffM <= T116PositionToleranceM,
				FString::Printf(
					TEXT("T116 %s：位移差 %.6f m 超过容差 %.6f m"),
					*PairLabel,
					PositionDiffM,
					T116PositionToleranceM
				)
			);
			AddCheck(
				VelocityDiffMps <= T116LinearVelocityToleranceMps,
				FString::Printf(
					TEXT("T116 %s：线速度差 %.6f m/s 超过容差 %.6f m/s"),
					*PairLabel,
					VelocityDiffMps,
					T116LinearVelocityToleranceMps
				)
			);
			AddCheck(
				AngularVelocityDiff <= T116AngularVelocityToleranceDegPerSec,
				FString::Printf(
					TEXT("T116 %s：角速度差 %.6f deg/s 超过容差 %.6f deg/s"),
					*PairLabel,
					AngularVelocityDiff,
					T116AngularVelocityToleranceDegPerSec
				)
			);
			AddCheck(
				EngineRpmDiff <= T116EngineRpmTolerance,
				FString::Printf(
					TEXT("T116 %s：EngineRPM 差 %.6f 超过容差 %.6f"),
					*PairLabel,
					EngineRpmDiff,
					T116EngineRpmTolerance
				)
			);

			AddMetric(MetricPrefix + TEXT("_position_disp_diff_m"), PositionDiffM);
			AddMetric(MetricPrefix + TEXT("_velocity_diff_mps"), VelocityDiffMps);
			AddMetric(MetricPrefix + TEXT("_angular_velocity_diff_deg_s"), AngularVelocityDiff);
			AddMetric(MetricPrefix + TEXT("_rpm_diff"), EngineRpmDiff);

			const bool bWheelCountOk = Ref.Wheels.Num() == RoleWheelCount
				&& Other.Wheels.Num() == RoleWheelCount;
			AddCheck(bWheelCountOk, FString::Printf(
				TEXT("T116 %s：轮数不一致（%d vs %d）"),
				*PairLabel,
				Ref.Wheels.Num(),
				Other.Wheels.Num()
			));
			if (!bWheelCountOk) { return; }

			for (int32 WheelIndex = 0; WheelIndex < RoleWheelCount; ++WheelIndex)
			{
				const int32 RefStableId = RefComponent->GetWheelStableId(WheelIndex);
				const int32 OtherStableId = OtherComponent->GetWheelStableId(WheelIndex);
				AddCheck(
					RefStableId == OtherStableId,
					FString::Printf(
						TEXT("T116 %s：槽位 %d 稳定标识不同（%d vs %d）"),
						*PairLabel,
						WheelIndex,
						RefStableId,
						OtherStableId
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
					OmegaDiff <= T116WheelOmegaToleranceRadPerSec,
					FString::Printf(
						TEXT("T116 %s：轮 %d Omega 差 %.6f rad/s 超过容差 %.6f"),
						*PairLabel,
						WheelIndex,
						OmegaDiff,
						T116WheelOmegaToleranceRadPerSec
					)
				);
				AddCheck(
					SuspensionDiff <= T116SuspensionToleranceM,
					FString::Printf(
						TEXT("T116 %s：轮 %d 悬挂长度差 %.6f m 超过容差 %.6f"),
						*PairLabel,
						WheelIndex,
						SuspensionDiff,
						T116SuspensionToleranceM
					)
				);
				AddCheck(
					SteeringDiff <= T116SteeringToleranceDeg,
					FString::Printf(
						TEXT("T116 %s：轮 %d 转向角差 %.6f deg 超过容差 %.6f"),
						*PairLabel,
						WheelIndex,
						SteeringDiff,
						T116SteeringToleranceDeg
					)
				);
				AddCheck(
					WheelAngleDiff <= T116WheelAngleToleranceRad,
					FString::Printf(
						TEXT("T116 %s：轮 %d 累积轮角差 %.6f rad 超过容差 %.6f"),
						*PairLabel,
						WheelIndex,
						WheelAngleDiff,
						T116WheelAngleToleranceRad
					)
				);
				AddCheck(
					RefWheel.bInContact == OtherWheel.bInContact,
					FString::Printf(
						TEXT("T116 %s：轮 %d 接地状态不同（%d vs %d）"),
						*PairLabel,
						WheelIndex,
						RefWheel.bInContact ? 1 : 0,
						OtherWheel.bInContact ? 1 : 0
					)
				);

				const FString WheelPrefix = FString::Printf(TEXT("%s_w%d"), *MetricPrefix, WheelIndex);
				AddMetric(WheelPrefix + TEXT("_omega_diff_rad_s"), OmegaDiff);
				AddMetric(WheelPrefix + TEXT("_suspension_diff_m"), SuspensionDiff);
				AddMetric(WheelPrefix + TEXT("_steering_diff_deg"), SteeringDiff);
				AddMetric(WheelPrefix + TEXT("_wheel_angle_diff_rad"), WheelAngleDiff);
			}
		}

		static constexpr int32 V2RoleCount = 3;

		ACirrovaTestVehicle* Vehicles[3] = {nullptr, nullptr, nullptr};
		UCirrovaVehicleComponent* Components[3] = {nullptr, nullptr, nullptr};
		int32 VehicleIndices[3] = {INDEX_NONE, INDEX_NONE, INDEX_NONE};
		FVector InitialLocations[3] = {FVector::ZeroVector, FVector::ZeroVector, FVector::ZeroVector};
		FTopologyRecord StartTopology[3];

		FName V2RoleNames[V2RoleCount];
		int64 V2RoleStableIds[V2RoleCount] = {0, 0, 0};
		FCirrovaRoleHandle V2Handles[V2RoleCount];
		bool bV2Resolved[V2RoleCount] = {false, false, false};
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
