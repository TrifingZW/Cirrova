#include "CirrovaTestScenarios.h"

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

	// CreateDefaultDefinition 的轮 StableId = StableIdBase + Index + 1；传入 16 得到 17..20。
	constexpr int32 T117OldStableIdBase = 17;
	constexpr int32 T117DefinitionStableIdBase = T117OldStableIdBase - 1;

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
		const ECirrovaRoleProviderKind* RequiredProviderKind = nullptr,
		const int64* RequiredProviderStableId = nullptr
	)
	{
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Severity != ECirrovaDefinitionDiagnosticSeverity::Error) { continue; }
			if (Diagnostic.Code != Code) { continue; }
			if (!RoleName.IsNone() && Diagnostic.RoleName != RoleName) { continue; }
			if (RequiredProviderKind && Diagnostic.ProviderKind != *RequiredProviderKind) { continue; }
			if (RequiredProviderStableId && Diagnostic.ProviderStableId != *RequiredProviderStableId) { continue; }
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
			if (A.SuspensionRestLength != B.SuspensionRestLength) { return false; }
			if (A.SuspensionMinLength != B.SuspensionMinLength) { return false; }
			if (A.SuspensionMaxLength != B.SuspensionMaxLength) { return false; }
			if (A.WheelAngularDamping != B.WheelAngularDamping) { return false; }
			if (A.AxleIndex != B.AxleIndex) { return false; }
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

	FCirrovaGraphModule* FindGraphModule(UCirrovaVehicleDefinition* Definition, const int64 StableId)
	{
		if (!Definition) { return nullptr; }
		return Definition->ModuleGraph.Modules.FindByPredicate(
			[StableId](const FCirrovaGraphModule& Module) { return Module.StableId == StableId; });
	}

	int32 FindGraphModuleIndexByType(const UCirrovaVehicleDefinition* Definition, const FName TypeId)
	{
		if (!Definition) { return INDEX_NONE; }
		return Definition->ModuleGraph.Modules.IndexOfByPredicate(
			[TypeId](const FCirrovaGraphModule& Module) { return Module.TypeId == TypeId; });
	}

	FCirrovaRoleProviderBinding MakeInstanceOverride(
		const FName RoleName,
		const ECirrovaRoleProviderKind Kind,
		const int64 StableId)
	{
		FCirrovaRoleProviderBinding Binding;
		Binding.RoleName = RoleName;
		Binding.ProviderKind = Kind;
		Binding.StableId = StableId;
		return Binding;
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
				CirrovaTestDefinition::CreateDefaultDefinition(
					GetTransientPackage(),
					T117DefinitionStableIdBase)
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

			UCirrovaVehicleDefinition* DefinitionRaw = Definition.Get();
			FCirrovaTestDefinitionActorSetup Setup;
			Setup.MountRelativeLocations.Add(MountSourceAFLName, FVector(155.0f, -82.0f, 3.0f));
			Setup.CustomizeComponent = [DefinitionRaw](UCirrovaVehicleComponent& Vehicle)
			{
				Vehicle.VehicleDefinition = DefinitionRaw;
				Vehicle.RoleProviderBindings.Reset();
				Vehicle.RoleProviderBindings.Add(MakeInstanceOverride(
					RoleFrontLeft,
					ECirrovaRoleProviderKind::Wheel,
					T117OldStableIdBase));

				Vehicle.RoleMountBindings.Reset();
				Vehicle.RoleMountBindings.Add(
					CirrovaTestDefinition::MakeExplicitMountBinding(RoleFrontLeft, FVector(150.0f, -85.0f, 2.0f))
				);
				Vehicle.RoleMountBindings.Add(
					CirrovaTestDefinition::MakeExplicitMountBinding(RoleFrontRight, FVector(150.0f, 85.0f, 2.0f))
				);
				Vehicle.RoleMountBindings.Add(
					CirrovaTestDefinition::MakeExplicitMountBinding(RoleRearLeft, FVector(-150.0f, -85.0f, 2.0f))
				);
				Vehicle.RoleMountBindings.Add(
					CirrovaTestDefinition::MakeExplicitMountBinding(RoleRearRight, FVector(-150.0f, 85.0f, 2.0f))
				);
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

			OriginalMountBindings = Component->RoleMountBindings;
			OriginalInstanceProviderBindings = Component->RoleProviderBindings;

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

				AddCheck(
					Component->HasActiveVehicleDefinition()
						&& Component->GetActiveVehicleDefinition() == Definition.Get(),
					TEXT("T117 初始未处于定义资产模式")
				);
				const TArray<FCirrovaWheelConfig>& ActiveConfigs = Component->GetActiveWheelConfigs();
				AddCheck(ActiveConfigs.Num() == 4, FString::Printf(
					TEXT("T117 定义轮配置数量 %d != 4"),
					ActiveConfigs.Num()
				));
				for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
				{
					AddCheck(
						Component->GetWheelStableId(WheelIndex) == T117OldStableIdBase + WheelIndex,
						FString::Printf(
							TEXT("T117 定义槽位 %d 稳定标识 %d != %d"),
							WheelIndex,
							Component->GetWheelStableId(WheelIndex),
							T117OldStableIdBase + WheelIndex
						)
					);
				}
				AddCheck(
					Component->GetActiveAxles().Num() == 1
						&& Component->GetActiveDriveLayout() == ECirrovaDriveLayout::AWD,
					TEXT("T117 模块图派生轴/驱动布局不符")
				);

				// 模块派生角色：Chassis/Engine/Axle 角色来自各自模块角色槽。
				FCirrovaEffectiveRoleBinding RoleBinding;
				AddCheck(
					Component->TryGetEffectiveRoleBinding(FName(TEXT("Chassis")), RoleBinding)
						&& RoleBinding.RoleType == ECirrovaRoleType::Chassis
						&& RoleBinding.Binding.ProviderKind == ECirrovaRoleProviderKind::Module
						&& RoleBinding.Binding.StableId == 1
						&& RoleBinding.Source == ECirrovaBindingSource::AssetDefault,
					TEXT("T117 Chassis 模块派生角色绑定不符")
				);
				AddCheck(
					Component->TryGetEffectiveRoleBinding(FName(TEXT("Engine")), RoleBinding)
						&& RoleBinding.RoleType == ECirrovaRoleType::Engine
						&& RoleBinding.Binding.ProviderKind == ECirrovaRoleProviderKind::Module
						&& RoleBinding.Binding.StableId == 2,
					TEXT("T117 Engine 模块派生角色绑定不符")
				);
				AddCheck(
					Component->TryGetEffectiveRoleBinding(FName(TEXT("Axle")), RoleBinding)
						&& RoleBinding.RoleType == ECirrovaRoleType::Shaft
						&& RoleBinding.Binding.ProviderKind == ECirrovaRoleProviderKind::Module
						&& RoleBinding.Binding.StableId == 3,
					TEXT("T117 Axle 模块派生角色绑定不符")
				);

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

				const TArray<FCirrovaWheelConfig> ConfigsBefore = Component->GetActiveWheelConfigs();
				RunStaticValidationChecks();
				if (IsFinished()) { return; }
				RunMountValidationChecks();
				if (IsFinished()) { return; }
				AddCheck(
					WheelConfigsExactEqual(Component->GetActiveWheelConfigs(), ConfigsBefore),
					TEXT("T117 静态/安装诊断校验改变了活动轮配置")
				);

				RunComponentMountProbeApply(Component, Actor);
				if (IsFinished()) { return; }
				if (!RunComponentMountProbeClear(Component))
				{
					if (!IsFinished()) { FailAndCleanup(TEXT("T117 组件安装源探针清除失败")); }
					return;
				}

				Component->RoleMountBindings = OriginalMountBindings;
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

				EvaluateAppliedPhase(Component);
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
			ErrorMotion,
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
				TEXT("T117 初始有效定义存在 %d 条 Error 诊断：%s"),
				CountDefinitionErrors(BaselineDiags),
				BaselineDiags.IsEmpty() ? TEXT("<无>") : *BaselineDiags[0].Message
			));
			AddMetric(TEXT("t117_baseline_definition_error_count"), CountDefinitionErrors(BaselineDiags));

			{
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(nullptr);
				AddCheck(
					HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.Null"))),
					TEXT("T117 空定义校验缺少 Definition.Null")
				);
			}

			// 模块派生角色重名：让 Chassis 模块槽位也绑定到 FrontLeft。
			{
				FCirrovaGraphModule* Chassis = FindGraphModule(Asset, 1);
				if (Chassis && Chassis->RoleBindings.Num() > 0)
				{
					const FCirrovaModuleRoleBinding Saved = Chassis->RoleBindings[0];
					Chassis->RoleBindings[0].RoleName = RoleFrontLeft;
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					Chassis->RoleBindings[0] = Saved;
					AddCheck(
						HasDefinitionDiagnostic(
							Diags,
							FName(TEXT("Definition.RoleDuplicate")),
							RoleFrontLeft),
						TEXT("T117 重复派生角色名诊断缺失")
					);
				}
			}

			// 未声明角色的实例提供者覆盖。
			{
				const TArray<FCirrovaRoleProviderBinding> Original = Component->RoleProviderBindings;
				Component->RoleProviderBindings.Add(
					MakeInstanceOverride(FName(TEXT("NoSuchRole")), ECirrovaRoleProviderKind::Wheel, 17));
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Component->RoleProviderBindings = Original;
				AddCheck(
					HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.ProviderBindingWithoutDeclaration"))),
					TEXT("T117 未声明角色实例覆盖诊断缺失")
				);
			}

			// 重复实例提供者覆盖。
			{
				const TArray<FCirrovaRoleProviderBinding> Original = Component->RoleProviderBindings;
				Component->RoleProviderBindings.Add(
					MakeInstanceOverride(RoleFrontRight, ECirrovaRoleProviderKind::Wheel, 18));
				Component->RoleProviderBindings.Add(
					MakeInstanceOverride(RoleFrontRight, ECirrovaRoleProviderKind::Wheel, 19));
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Component->RoleProviderBindings = Original;
				AddCheck(
					HasDefinitionDiagnostic(
						Diags,
						FName(TEXT("Definition.InstanceProviderDuplicate")),
						RoleFrontRight),
					TEXT("T117 重复实例提供者覆盖诊断缺失")
				);
			}

			// Wheel 角色不允许 Module 提供者。
			{
				const TArray<FCirrovaRoleProviderBinding> Original = Component->RoleProviderBindings;
				Component->RoleProviderBindings.Add(
					MakeInstanceOverride(RoleFrontLeft, ECirrovaRoleProviderKind::Module, 2));
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Component->RoleProviderBindings = Original;
				AddCheck(
					HasDefinitionDiagnostic(
						Diags,
						FName(TEXT("Definition.ProviderKindUnsupported")),
						RoleFrontLeft),
					TEXT("T117 角色提供者种类不支持诊断缺失")
				);
			}

			// 非法稳定标识。
			{
				const TArray<FCirrovaRoleProviderBinding> Original = Component->RoleProviderBindings;
				Component->RoleProviderBindings.Add(
					MakeInstanceOverride(RoleFrontLeft, ECirrovaRoleProviderKind::Wheel, -1));
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Component->RoleProviderBindings = Original;
				AddCheck(
					HasDefinitionDiagnostic(
						Diags,
						FName(TEXT("Definition.ProviderStableIdInvalid")),
						RoleFrontLeft),
					TEXT("T117 提供者稳定标识越界诊断缺失")
				);
			}

			// 模块提供者目标不存在。
			{
				const TArray<FCirrovaRoleProviderBinding> Original = Component->RoleProviderBindings;
				Component->RoleProviderBindings.Add(
					MakeInstanceOverride(FName(TEXT("Engine")), ECirrovaRoleProviderKind::Module, 999999));
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Component->RoleProviderBindings = Original;
				const ECirrovaRoleProviderKind ModuleKind = ECirrovaRoleProviderKind::Module;
				const int64 BadStableId = 999999;
				AddCheck(
					HasDefinitionDiagnostic(
						Diags,
						FName(TEXT("Definition.ModuleProviderTargetMissing")),
						FName(TEXT("Engine")),
						&ModuleKind,
						&BadStableId),
					TEXT("T117 不存在的模块提供者目标诊断缺失")
				);
			}

			// 模块参数越界。
			{
				const int32 WheelIndex = FindGraphModuleIndexByType(Asset, FName(TEXT("Wheel")));
				if (Asset->ModuleGraph.Modules.IsValidIndex(WheelIndex))
				{
					FCirrovaGraphModule& Wheel = Asset->ModuleGraph.Modules[WheelIndex];
					Wheel.Parameters.Add(FName(TEXT("RadiusM")), FCirrovaParameterValue::MakeFloat(-1.0f));
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					Wheel.Parameters.Remove(FName(TEXT("RadiusM")));
					AddCheck(
						HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.ModuleParameterOverrideInvalid"))),
						TEXT("T117 模块参数越界诊断缺失")
					);
					AddCheck(
						HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.ModuleGraphInvalid"))),
						TEXT("T117 模块参数越界未触发模块图无效诊断")
					);
				}
			}

			// 未知模块类型。
			{
				FCirrovaGraphModule* Engine = FindGraphModule(Asset, 2);
				if (Engine)
				{
					const FName SavedType = Engine->TypeId;
					Engine->TypeId = FName(TEXT("T117NoSuchModule"));
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					Engine->TypeId = SavedType;
					AddCheck(
						HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.ModuleGraphInvalid")))
							&& HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.ModuleDefinitionMissing"))),
						TEXT("T117 未知模块类型诊断缺失")
					);
				}
			}

			// 无启用 Wheel 模块 -> 派生轮配置为空。
			{
				TArray<bool> SavedEnabled;
				for (FCirrovaGraphModule& Module : Asset->ModuleGraph.Modules)
				{
					SavedEnabled.Add(Module.bEnabled);
					if (Module.TypeId == FName(TEXT("Wheel"))) { Module.bEnabled = false; }
				}
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				for (int32 Index = 0; Index < Asset->ModuleGraph.Modules.Num() && Index < SavedEnabled.Num(); ++Index)
				{
					Asset->ModuleGraph.Modules[Index].bEnabled = SavedEnabled[Index];
				}
				AddCheck(
					HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.WheelConfigsEmpty"))),
					TEXT("T117 无启用 Wheel 模块诊断缺失")
				);
			}

			// 输入契约非法名称与重复名称。
			{
				FCirrovaInputContractEntry Bad;
				Bad.Type = ECirrovaInputContractValueType::Float;
				Asset->InputContract.Add(Bad);
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Asset->InputContract.Pop();
				AddCheck(
					HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.InputContractInvalid"))),
					TEXT("T117 非法输入契约名称诊断缺失")
				);
			}
			{
				if (Asset->InputContract.Num() > 0)
				{
					const FCirrovaInputContractEntry Copy = Asset->InputContract[0];
					Asset->InputContract.Add(Copy);
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					Asset->InputContract.Pop();
					AddCheck(
						HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.InputContractDuplicate"))),
						TEXT("T117 重复输入契约名称诊断缺失")
					);
				}
			}

			// 输入源引用未知通道与向量契约通道。
			{
				FCirrovaGraphSource* SteeringSource = nullptr;
				for (FCirrovaGraphSource& Source : Asset->ModuleGraph.Sources)
				{
					if (Source.Channel == FName(TEXT("Steering"))) { SteeringSource = &Source; break; }
				}
				if (SteeringSource)
				{
					const FName SavedChannel = SteeringSource->Channel;
					SteeringSource->Channel = FName(TEXT("T117UnboundSource"));
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					SteeringSource->Channel = SavedChannel;
					AddCheck(
						HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.InputSourceUnknown"))),
						TEXT("T117 输入源未知通道诊断缺失")
					);
				}
			}
			{
				FCirrovaInputContractEntry* ThrottleEntry = nullptr;
				for (FCirrovaInputContractEntry& Entry : Asset->InputContract)
				{
					if (Entry.Name == FName(TEXT("Throttle"))) { ThrottleEntry = &Entry; break; }
				}
				if (ThrottleEntry)
				{
					const ECirrovaInputContractValueType SavedType = ThrottleEntry->Type;
					ThrottleEntry->Type = ECirrovaInputContractValueType::Vector3D;
					const TArray<FCirrovaDefinitionDiagnostic> Diags =
						Component->ValidateVehicleDefinition(Asset);
					ThrottleEntry->Type = SavedType;
					AddCheck(
						HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.InputSourceTypeIncompatible"))),
						TEXT("T117 向量输入源类型不兼容诊断缺失")
					);
				}
			}

			// 空模块图（AssemblyId=0）。
			{
				const FCirrovaModuleGraphDocument SavedGraph = Asset->ModuleGraph;
				Asset->ModuleGraph = FCirrovaModuleGraphDocument();
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Asset->ModuleGraph = SavedGraph;
				AddCheck(
					HasDefinitionDiagnostic(Diags, FName(TEXT("Definition.ModuleGraphInvalid"))),
					TEXT("T117 空模块图诊断缺失")
				);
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
					HasDefinitionDiagnostic(Diags, FName(TEXT("Mount.BindingMissing")), RoleFrontLeft),
					TEXT("T117 缺安装绑定诊断缺失")
				);

				const uint64 HashBefore = Component->GetResolvedSettingsHash();
				const int64 RevisionBefore = Component->GetAppliedModuleRevision();
				TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
				const bool bApplied = Component->TryApplyVehicleDefinition(Asset, ApplyDiags);
				AddCheck(!bApplied, TEXT("T117 缺安装绑定的定义意外应用成功"));
				AddCheck(
					HasDefinitionDiagnostic(ApplyDiags, FName(TEXT("Mount.BindingMissing")), RoleFrontLeft),
					TEXT("T117 缺安装绑定应用诊断缺失")
				);
				AddCheck(
					Component->HasActiveVehicleDefinition()
						&& Component->GetActiveVehicleDefinition() == Asset,
					TEXT("T117 缺安装绑定失败应用改变了现有资产模式")
				);
				AddCheck(
					Component->GetResolvedSettingsHash() == HashBefore
						&& Component->GetAppliedModuleRevision() == RevisionBefore,
					TEXT("T117 缺安装绑定失败应用改变了组件配置")
				);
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
					HasDefinitionDiagnostic(Diags, FName(TEXT("Mount.DuplicateBinding")), RoleFrontLeft),
					TEXT("T117 重复安装绑定诊断缺失")
				);
			}

			{
				const int32 Index = FindMountIndex(Component, RoleFrontLeft);
				Component->RoleMountBindings[Index].Space = ECirrovaRoleMountSpace::World;
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Component->RoleMountBindings = SavedMounts;
				AddCheck(
					HasDefinitionDiagnostic(Diags, FName(TEXT("Mount.SpaceMismatch")), RoleFrontLeft),
					TEXT("T117 显式空间不匹配诊断缺失")
				);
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
					HasDefinitionDiagnostic(Diags, FName(TEXT("Mount.InvalidTransform")), RoleFrontLeft),
					TEXT("T117 显式安装位姿非有限诊断缺失")
				);
			}

			{
				const int32 Index = FindMountIndex(Component, RoleFrontLeft);
				Component->RoleMountBindings[Index] =
					CirrovaTestDefinition::MakeComponentMountBinding(RoleFrontLeft, nullptr);
				const TArray<FCirrovaDefinitionDiagnostic> Diags =
					Component->ValidateVehicleDefinition(Asset);
				Component->RoleMountBindings = SavedMounts;
				AddCheck(
					HasDefinitionDiagnostic(Diags, FName(TEXT("Mount.SourceMissing")), RoleFrontLeft),
					TEXT("T117 组件来源为空诊断缺失")
				);
			}

			{
				UWorld* World = Actor->GetWorld();
				ACirrovaTestDefinitionActorB* ExtraActor = World
					? World->SpawnActorDeferred<ACirrovaTestDefinitionActorB>(
						ACirrovaTestDefinitionActorB::StaticClass(),
						ExtraSpawnTransform,
						nullptr,
						nullptr,
						ESpawnActorCollisionHandlingMethod::AlwaysSpawn)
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
						HasDefinitionDiagnostic(Diags, FName(TEXT("Mount.WrongOwner")), RoleFrontLeft),
						TEXT("T117 跨 Actor 组件来源诊断缺失")
					);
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
					HasDefinitionDiagnostic(Diags, FName(TEXT("Mount.SocketNameMissing")), RoleFrontLeft),
					TEXT("T117 Socket 名称缺失诊断缺失")
				);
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
					HasDefinitionDiagnostic(Diags, FName(TEXT("Mount.SocketMissing")), RoleFrontLeft),
					TEXT("T117 Socket 不存在诊断缺失")
				);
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
					RoleFrontLeft
				);
				for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diags)
				{
					if (Diagnostic.Code == FName(TEXT("Mount.SocketAmbiguous")))
					{
						Actual = Diagnostic.Actual;
						break;
					}
				}
				Component->Sockets = SavedSockets;
				Component->RoleMountBindings = SavedMounts;
				AddCheck(bFound, TEXT("T117 Socket 歧义诊断缺失"));
				AddCheck(!Actual.IsEmpty(), TEXT("T117 Socket 歧义诊断未列出候选"));
				AddCheck(
					Actual.Contains(T117DuplicateSocketName.ToString()),
					FString::Printf(TEXT("T117 Socket 歧义诊断候选未包含重复名称：%s"), *Actual)
				);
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
				const TArray<FCirrovaWheelConfig>& ActiveConfigs = Component->GetActiveWheelConfigs();
				const int32 ConfigIndex = FindWheelConfigIndexByStableId(
					ActiveConfigs,
					T117OldStableIdBase
				);
				AddCheck(
					ActiveConfigs.IsValidIndex(ConfigIndex)
						&& FVector::Dist(
							ActiveConfigs[ConfigIndex].MountLocation,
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
			if (!bProbeCleared) { return false; }

			AddCheck(
				!Component->HasActiveVehicleDefinition()
					&& Component->GetActiveVehicleDefinition() == nullptr,
				TEXT("T117 组件安装源探针清除后仍处于资产模式")
			);
			AddCheck(
				Component->GetActiveWheelConfigs().IsEmpty()
					&& Component->GetActiveAxles().IsEmpty()
					&& Component->GetActiveDriveLayout() == ECirrovaDriveLayout::AWD,
				TEXT("T117 清除后活动配置未清空")
			);
			AddCheck(
				Component->GetDefinitionDiagnostics().IsEmpty(),
				TEXT("T117 清除后仍保留定义诊断")
			);
			FCirrovaEffectiveRoleBinding EffectiveBinding;
			FTransform ClearedMountPose;
			AddCheck(
				!Component->TryGetEffectiveRoleBinding(RoleFrontLeft, EffectiveBinding)
					&& !Component->TryGetResolvedRoleMountPose(RoleFrontLeft, ClearedMountPose),
				TEXT("T117 清除后有效角色/安装位姿未清空")
			);
			AddCheck(!Component->IsComponentTickEnabled(), TEXT("T117 清除后组件未停机"));
			FCirrovaRoleHandle Resolved;
			const ECirrovaRoleQueryResult ResolveResult = Component->ResolveWheelRole(
				RoleFrontLeft,
				Resolved
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::RoleNotDeclared,
				FString::Printf(
					TEXT("T117 清除后解析 FrontLeft 返回 %s，期望 RoleNotDeclared"),
					*RoleQueryResultText(ResolveResult)
				)
			);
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
				if (ActiveConfigs.IsValidIndex(ConfigIndex))
				{
					const float ExpectedTravel =
						ActiveConfigs[ConfigIndex].SuspensionRestLength
						- State.SuspensionLength;
					AddCheck(
						FMath::IsFinite(Sample.TravelM)
							&& FMath::IsNearlyEqual(Sample.TravelM, ExpectedTravel, T117TravelTolerance),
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
				RoleProviderBindingsEqual(Component->RoleProviderBindings, OriginalInstanceProviderBindings),
				TEXT("T117 主应用前实例角色覆盖不是基线")
			);

			TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
			const bool bApplied = Component->TryApplyVehicleDefinition(Asset, ApplyDiags);
			AddCheck(bApplied, FString::Printf(
				TEXT("T117 应用有效定义失败（%d 条诊断）：%s"),
				ApplyDiags.Num(),
				ApplyDiags.IsEmpty() ? TEXT("<无>") : *ApplyDiags[0].Message
			));
			AddCheck(
				CountDefinitionErrors(ApplyDiags) == 0,
				FString::Printf(
					TEXT("T117 有效定义应用产生 %d 条 Error 诊断"),
					CountDefinitionErrors(ApplyDiags)
				)
			);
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
			const TArray<FCirrovaWheelConfig>& ActiveConfigs = Component->GetActiveWheelConfigs();
			AddCheck(ActiveConfigs.Num() == 4, FString::Printf(
				TEXT("T117 应用后轮配置数量 %d != 4"),
				ActiveConfigs.Num()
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
					ActiveConfigs,
					Entry.StableId
				);
				AddCheck(ActiveConfigs.IsValidIndex(ConfigIndex), FString::Printf(
					TEXT("T117 应用后未找到稳定标识 %lld 的轮配置"),
					static_cast<long long>(Entry.StableId)
				));
				if (ActiveConfigs.IsValidIndex(ConfigIndex))
				{
					const double Diff = FVector::Dist(
						ActiveConfigs[ConfigIndex].MountLocation,
						Entry.Location
					);
					AddCheck(Diff <= T117MountToleranceCm, FString::Printf(
						TEXT("T117 应用后稳定标识 %lld 挂点 %s 偏离预期 %s（差 %.4f cm）"),
						static_cast<long long>(Entry.StableId),
						*ActiveConfigs[ConfigIndex].MountLocation.ToString(),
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
			}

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
		}

		void EvaluateAppliedPhase(UCirrovaVehicleComponent* Component)
		{
			UCirrovaVehicleDefinition* Asset = Definition.Get();
			if (!IsValid(Component) || !Asset)
			{
				FailAndCleanup(TEXT("T117 应用后评估缺少夹具"));
				return;
			}

			CheckRoleSampleMatchesTelemetry(Component, AppliedHandle, false, TEXT("T117 应用定义后"));
			CheckRoleSampleMatchesTelemetry(Component, AppliedHandle, true, TEXT("T117 应用定义后"));

			const TArray<FCirrovaRoleDiagnostic> RoleDiagnostics = Component->GetRoleDiagnostics();
			AddCheck(
				CountRoleErrors(RoleDiagnostics) == 0
					&& !HasRoleDiagnosticCode(RoleDiagnostics, FName(TEXT("Role.ProviderUnavailable"))),
				FString::Printf(
					TEXT("T117 应用后角色诊断存在 Error（%d 条）或 Role.ProviderUnavailable"),
					CountRoleErrors(RoleDiagnostics)
				)
			);

			AddCheck(
				RoleProviderBindingsEqual(Component->RoleProviderBindings, OriginalInstanceProviderBindings),
				TEXT("T117 应用后组件实例角色覆盖被意外修改")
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

			Component->RoleProviderBindings.Add(
				MakeInstanceOverride(RoleFrontRight, ECirrovaRoleProviderKind::Wheel, 18));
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
				TEXT("T117 FrontRight 实例覆盖来源异常")
			);
			Component->RoleProviderBindings = SavedBindings;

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
			AddCheck(
				Component->GetResolvedSettingsHash() == HashBeforeIdempotent,
				TEXT("T117 幂等重置应用改变了设置哈希")
			);
			AddCheck(
				Component->GetAppliedModuleRevision() == RevisionBeforeIdempotent,
				TEXT("T117 幂等重置应用改变了模块修订")
			);
			AddCheck(
				TopologyEqual(Component->GetRoleTopologySnapshot(), TopologyBeforeIdempotent),
				TEXT("T117 幂等重置应用改变了拓扑计数")
			);
			FCirrovaRoleHandle ResolvedAgain;
			AddCheck(
				Component->ResolveWheelRole(RoleFrontLeft, ResolvedAgain)
						== ECirrovaRoleQueryResult::HandleResolved
					&& HandlesEqual(ResolvedAgain, AppliedHandle),
				TEXT("T117 幂等重置应用后 FrontLeft 句柄身份变化")
			);

			{
				const FCirrovaModuleGraphDocument EmptyModuleGraph;
				FString ModuleGraphError;
				const bool bSetModuleGraph =
					Component->TrySetModuleGraph(EmptyModuleGraph, ModuleGraphError);
				AddCheck(
					!bSetModuleGraph && !ModuleGraphError.IsEmpty(),
					TEXT("T117 无效模块图未按预期拒绝")
				);
			}

			AddCheck(Component->HasActiveVehicleDefinition(), TEXT("T117 无效图拒绝后资产模式丢失"));
			AddCheck(
				Component->GetActiveVehicleDefinition() == Asset,
				TEXT("T117 无效图拒绝后生效定义变化")
			);
			AddCheck(
				Component->GetResolvedSettingsHash() == HashBeforeIdempotent,
				TEXT("T117 无效图拒绝后设置哈希变化")
			);
			AddCheck(
				Component->GetAppliedModuleRevision() == RevisionBeforeIdempotent,
				TEXT("T117 无效图拒绝后模块修订变化")
			);
		}

		void BeginErrorAssetPhase(
			UCirrovaVehicleComponent* Component,
			ACirrovaTestDefinitionActorA* Actor
		)
		{
			UCirrovaVehicleDefinition* Asset = Definition.Get();
			if (!IsValid(Component) || !IsValid(Actor) || !Asset)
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

			FCirrovaWheelRoleSample BeforeSample;
			AddCheck(
				Component->ReadWheelRoleRaw(AppliedHandle, BeforeSample)
						== ECirrovaRoleQueryResult::SampleValid
					&& Component->ReadWheelRolePresentation(AppliedHandle, BeforeSample)
						== ECirrovaRoleQueryResult::SampleValid,
				TEXT("T117 非法资产检查前当前句柄样本无效")
			);

			const int32 WheelIndex = FindGraphModuleIndexByType(Asset, FName(TEXT("Wheel")));
			if (!Asset->ModuleGraph.Modules.IsValidIndex(WheelIndex))
			{
				FailAndCleanup(TEXT("T117 非法资产检查找不到 Wheel 模块"));
				return;
			}
			FCirrovaGraphModule& WheelModule = Asset->ModuleGraph.Modules[WheelIndex];
			const bool bHadRadius = WheelModule.Parameters.Contains(FName(TEXT("RadiusM")));
			WheelModule.Parameters.Add(FName(TEXT("RadiusM")), FCirrovaParameterValue::MakeFloat(-1.0f));
			TArray<FCirrovaDefinitionDiagnostic> BadDiags;
			const bool bBadApplied = Component->TryApplyVehicleDefinition(Asset, BadDiags);
			if (bHadRadius)
			{
				WheelModule.Parameters.Add(FName(TEXT("RadiusM")), FCirrovaParameterValue::MakeFloat(0.35f));
			}
			else
			{
				WheelModule.Parameters.Remove(FName(TEXT("RadiusM")));
			}

			AddCheck(!bBadApplied, TEXT("T117 资产模式下非法定义意外应用成功"));
			AddCheck(
				HasDefinitionDiagnostic(BadDiags, FName(TEXT("Definition.ModuleParameterOverrideInvalid")))
					|| HasDefinitionDiagnostic(BadDiags, FName(TEXT("Definition.ModuleGraphInvalid"))),
				TEXT("T117 资产模式下非法定义诊断缺失")
			);
			AddCheck(
				Component->HasActiveVehicleDefinition()
					&& Component->GetActiveVehicleDefinition() == Asset,
				TEXT("T117 资产模式下失败应用改变了资产模式或生效定义")
			);
			FCirrovaWheelRoleSample AfterSample;
			AddCheck(
				Component->ReadWheelRoleRaw(AppliedHandle, AfterSample)
						== ECirrovaRoleQueryResult::SampleValid
					&& Component->ReadWheelRolePresentation(AppliedHandle, AfterSample)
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
				CountDefinitionErrors(StoredDiags) > 0,
				TEXT("T117 资产模式下失败应用未记录 Error 诊断")
			);

			Actor->SetInputs(0.5f, 0.0f, 0.0f, 1);
			Actor->KeepAwake();
			MotionStartLocation = FVector::ZeroVector;
			if (UPrimitiveComponent* Chassis = Actor->GetChassis())
			{
				MotionStartLocation = Chassis->GetComponentLocation();
			}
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
				Component->ReadWheelRoleRaw(AppliedHandle, MovingSample)
						== ECirrovaRoleQueryResult::SampleValid
					&& Component->ReadWheelRolePresentation(AppliedHandle, MovingSample)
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
			if (!bCleared)
			{
				FailAndCleanup(TEXT(""));
				return;
			}

			AddCheck(!Component->HasActiveVehicleDefinition(), TEXT("T117 清除定义后仍处于资产模式"));
			AddCheck(
				Component->GetActiveVehicleDefinition() == nullptr,
				TEXT("T117 清除定义后生效定义不为空")
			);
			AddCheck(
				CountDefinitionErrors(Component->GetDefinitionDiagnostics()) == 0,
				TEXT("T117 清除定义后仍保留 Error 诊断")
			);
			AddCheck(
				Component->GetActiveWheelConfigs().IsEmpty()
					&& Component->GetActiveAxles().IsEmpty()
					&& Component->GetActiveDriveLayout() == ECirrovaDriveLayout::AWD,
				TEXT("T117 清除定义后活动配置未清空")
			);
			FCirrovaEffectiveRoleBinding EffectiveBinding;
			FTransform ClearedMountPose;
			AddCheck(
				!Component->TryGetEffectiveRoleBinding(RoleFrontLeft, EffectiveBinding)
					&& !Component->TryGetResolvedRoleMountPose(RoleFrontLeft, ClearedMountPose),
				TEXT("T117 清除定义后有效角色或安装位姿未清空")
			);
			AddCheck(!Component->IsComponentTickEnabled(), TEXT("T117 清除定义后组件未停机"));

			FCirrovaWheelRoleSample StaleSample;
			AddCheck(
				Component->ReadWheelRoleRaw(AppliedHandle, StaleSample)
						== ECirrovaRoleQueryResult::StaleHandle
					&& Component->ReadWheelRolePresentation(AppliedHandle, StaleSample)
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

			FCirrovaRoleHandle Resolved;
			const ECirrovaRoleQueryResult ResolveResult = Component->ResolveWheelRole(
				RoleFrontLeft,
				Resolved
			);
			AddCheck(
				ResolveResult == ECirrovaRoleQueryResult::RoleNotDeclared,
				FString::Printf(
					TEXT("T117 清除定义后解析 FrontLeft 返回 %s，期望 RoleNotDeclared"),
					*RoleQueryResultText(ResolveResult)
				)
			);

			Component->RoleMountBindings = OriginalMountBindings;
			CompleteAndCleanup(TEXT("T117 定义契约校验、应用、幂等与清除安全停机自洽"));
		}

		EPhase Phase = EPhase::Initializing;
		float PhaseStartElapsed = 0.0f;

		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<AActor> OwnedActor;
		TArray<TWeakObjectPtr<AActor>> ExtraActors;
		FTransform GroundTransform;
		FTransform ExtraSpawnTransform;

		TArray<FCirrovaRoleMountBinding> OriginalMountBindings;
		TArray<FCirrovaRoleProviderBinding> OriginalInstanceProviderBindings;
		TArray<FCirrovaRoleMountBinding> ProbeSavedMounts;

		FVector FrontLeftComponentLocalExpected = FVector::ZeroVector;
		bool bHaveFrontLeftComponentLocal = false;

		FCirrovaRoleHandle AppliedHandle;

		uint64 ErrorBaselineHash = 0;
		int64 ErrorBaselineRevision = 0;
		FCirrovaRoleTopologySnapshot ErrorBaselineTopology;
		FVector MotionStartLocation = FVector::ZeroVector;
		bool bMotionAllFinite = true;
		float MaxMotionSpeedMps = 0.0f;
		int32 MotionFrames = 0;
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateDefinitionScenario(const FString& Name)
{
	if (Name == TEXT("T117")) { return MakeUnique<FT117DefinitionContractScenario>(); }
	return nullptr;
}
