#include "CirrovaTestScenarios.h"

#include "CirrovaBuiltInModules.h"
#include "CirrovaRoleContract.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaVehicleDefinition.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	const FName RoleFrontLeft(TEXT("FrontLeft"));
	const FName RoleFrontRight(TEXT("FrontRight"));
	const FName RoleRearLeft(TEXT("RearLeft"));
	const FName RoleRearRight(TEXT("RearRight"));

	int32 CountErrors(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
	{
		int32 Count = 0;
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { ++Count; }
		}
		return Count;
	}

	bool FindWheelModuleByStableId(UCirrovaModuleGraph& Graph, const int64 StableId, FCirrovaGraphModule*& OutModule)
	{
		for (FCirrovaGraphModule& Node : Graph.Modules)
		{
			if (Node.StableId == StableId && Node.Module && Node.Module->TypeId == FName(TEXT("Wheel")))
			{
				OutModule = &Node;
				return true;
			}
		}
		return false;
	}

	FCirrovaTestDefinitionActorSetup MakeDefinitionSetup(
		UCirrovaVehicleDefinition* Definition,
		const bool bPresentation = false)
	{
		FCirrovaTestDefinitionActorSetup Setup;
		Setup.CustomizeComponent = [Definition, bPresentation](UCirrovaVehicleComponent& Vehicle)
		{
			Vehicle.VehicleDefinition = Definition;
			CirrovaTestDefinition::SetDefaultMountBindings(Vehicle);
			Vehicle.bLogTelemetryPeriodically = false;
			Vehicle.bDrawDebug = false;
			Vehicle.bEnableAerodynamics = false;
			Vehicle.bKeepVehicleAwake = true;
			Vehicle.bNeverSleep = true;
			Vehicle.bPresentationEnabled = bPresentation;
		};
		return Setup;
	}

	ACirrovaTestDefinitionActorA* SpawnDefinitionActorA(
		UWorld* World,
		const FTransform& Transform,
		const FCirrovaTestDefinitionActorSetup& Setup)
	{
		if (!World) { return nullptr; }
		ACirrovaTestDefinitionActorA* Actor = World->SpawnActorDeferred<ACirrovaTestDefinitionActorA>(
			ACirrovaTestDefinitionActorA::StaticClass(),
			Transform,
			nullptr,
			nullptr,
			ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
		if (!Actor) { return nullptr; }
		Actor->Configure(Setup);
		Actor->FinishSpawning(Transform);
		return Actor;
	}

	class FT117DefinitionContractScenario final : public FCirrovaTestScenario
	{
	public:
		FT117DefinitionContractScenario() : FCirrovaTestScenario(TEXT("T117"), 30.0f) {}

	private:
		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> OwnedActor;
		bool bChecked = false;

	public:
		~FT117DefinitionContractScenario() override
		{
			if (IsValid(OwnedActor.Get())) { OwnedActor->Destroy(); }
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			Definition.Reset(CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage(), 16));
			AddCheck(Definition.IsValid(), TEXT("T117 定义资产创建失败"));
			if (!Definition.IsValid())
			{
				Complete(TEXT(""));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 300.0f);
			Harness.SpawnGround(Ground);
			OwnedActor = SpawnDefinitionActorA(
				Harness.GetWorld(), Harness.MakeVehicleOnGround(Ground, 0.02f), MakeDefinitionSetup(Definition.Get()));
			AddCheck(OwnedActor.IsValid(), TEXT("T117 定义测试 Actor 创建失败"));
		}

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (IsFinished() || bChecked || !OwnedActor.IsValid()) { return; }
			if (Elapsed < 0.3f) { return; }
			bChecked = true;
			UCirrovaVehicleComponent* Component = OwnedActor->GetVehicleComponent();
			if (!Component)
			{
				AddFailure(TEXT("T117 缺少载具组件"));
				Complete(TEXT(""));
				return;
			}
			const TArray<FCirrovaDefinitionDiagnostic> ValidateDiags = Component->ValidateVehicleDefinition(Definition.Get());
			AddCheck(CountErrors(ValidateDiags) == 0, TEXT("T117 定义校验存在错误"));
			AddCheck(Component->HasActiveVehicleDefinition(), TEXT("T117 定义在 BeginPlay 未激活"));
			const TArray<FCirrovaWheelConfig>& Wheels = Component->GetActiveWheelConfigs();
			AddCheck(Wheels.Num() == 4, TEXT("T117 生效轮配置数量不是 4"));
			if (Wheels.Num() == 4)
			{
				for (int32 Index = 0; Index < 4; ++Index)
				{
					AddCheck(Wheels[Index].StableId == 17 + Index, FString::Printf(
						TEXT("T117 轮 %d 稳定标识 %d 不符"), Index, Wheels[Index].StableId));
					AddCheck(Wheels[Index].bSteerable == (Index < 2), FString::Printf(
						TEXT("T117 轮 %d 转向属性不符"), Index));
				}
				AddCheck(FMath::Abs(Wheels[0].MountLocation.X - 140.0f) < 0.1f
					&& FMath::Abs(Wheels[0].MountLocation.Y + 80.0f) < 0.1f,
					TEXT("T117 FrontLeft 挂点位置不符"));
				AddCheck(FMath::Abs(Wheels[3].MountLocation.X + 140.0f) < 0.1f,
					TEXT("T117 RearRight 挂点位置不符"));
			}
			for (int32 Index = 0; Index < 4; ++Index)
			{
				AddCheck(Component->GetWheelStableId(Index) == 17 + Index, FString::Printf(
					TEXT("T117 GetWheelStableId(%d) 不符"), Index));
			}

			FCirrovaEffectiveRoleBinding Binding;
			AddCheck(Component->TryGetEffectiveRoleBinding(RoleFrontLeft, Binding)
				&& Binding.Binding.ProviderKind == ECirrovaRoleProviderKind::Wheel
				&& Binding.Binding.StableId == 17, TEXT("T117 FrontLeft 角色绑定不符"));
			AddCheck(Component->TryGetEffectiveRoleBinding(FName(TEXT("Engine")), Binding)
				&& Binding.Binding.ProviderKind == ECirrovaRoleProviderKind::Module,
				TEXT("T117 Engine 角色绑定不符"));
			for (const FName& RoleName : { RoleFrontLeft, RoleFrontRight, RoleRearLeft, RoleRearRight })
			{
				FTransform MountPose;
				AddCheck(Component->TryGetResolvedRoleMountPose(RoleName, MountPose),
					FString::Printf(TEXT("T117 缺少角色 %s 安装位姿"), *RoleName.ToString()));
			}

			// 非法定义：重复模块 StableId 应被拒绝且不改变当前运行定义。
			UCirrovaModuleGraph* Graph = Definition->ModuleGraph;
			if (Graph && Graph->Modules.Num() > 1)
			{
				const int64 SavedStableId = Graph->Modules[1].StableId;
				Graph->Modules[1].StableId = Graph->Modules[0].StableId;
				const TArray<FCirrovaDefinitionDiagnostic> BadDiags = Component->ValidateVehicleDefinition(Definition.Get());
				AddCheck(CountErrors(BadDiags) > 0, TEXT("T117 重复 StableId 未被拒绝"));
				TArray<FCirrovaDefinitionDiagnostic> ApplyDiags;
				AddCheck(!Component->TryApplyVehicleDefinition(Definition.Get(), ApplyDiags),
					TEXT("T117 非法定义应用不应成功"));
				AddCheck(Component->HasActiveVehicleDefinition()
					&& Component->GetActiveWheelConfigs().Num() == 4,
					TEXT("T117 失败应用改变了当前生效定义"));
				Graph->Modules[1].StableId = SavedStableId;
			}

			// 角色重命名：FrontLeft -> AuxWheel。
			FCirrovaGraphModule* WheelModule = nullptr;
			if (Graph && FindWheelModuleByStableId(*Graph, 17, WheelModule) && WheelModule)
			{
				const TArray<FCirrovaModuleRoleBinding> SavedBindings = WheelModule->RoleBindings;
				for (FCirrovaModuleRoleBinding& RoleBinding : WheelModule->RoleBindings)
				{
					if (RoleBinding.SlotName == FName(TEXT("Wheel")))
					{
						RoleBinding.RoleName = FName(TEXT("AuxWheel"));
					}
				}
				TArray<FCirrovaDefinitionDiagnostic> RenameDiags;
				AddCheck(Component->TryApplyVehicleDefinition(Definition.Get(), RenameDiags),
					TEXT("T117 角色重命名后应用失败"));
				AddCheck(Component->TryGetEffectiveRoleBinding(FName(TEXT("AuxWheel")), Binding)
					&& Binding.Binding.StableId == 17, TEXT("T117 重命名角色绑定未生效"));
				WheelModule->RoleBindings = SavedBindings;
				TArray<FCirrovaDefinitionDiagnostic> RestoreDiags;
				AddCheck(Component->TryApplyVehicleDefinition(Definition.Get(), RestoreDiags),
					TEXT("T117 恢复角色绑定失败"));
			}

			// 清除定义后进入未配置状态。
			TArray<FCirrovaDefinitionDiagnostic> ClearDiags;
			AddCheck(Component->TryClearVehicleDefinition(ClearDiags), TEXT("T117 清除定义失败"));
			AddCheck(!Component->HasActiveVehicleDefinition(), TEXT("T117 清除定义后仍处于定义模式"));
			Complete(TEXT("T117 定义解析/角色/轮派生/失败回滚/清除通过"));
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateDefinitionScenario(const FString& Name)
{
	if (Name == TEXT("T117")) { return MakeUnique<FT117DefinitionContractScenario>(); }
	return nullptr;
}
