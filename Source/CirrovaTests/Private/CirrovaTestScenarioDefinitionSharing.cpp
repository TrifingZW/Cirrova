#include "CirrovaTestScenarios.h"

#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaRoleContract.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaVehicleDefinition.h"
#include "Components/SceneComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	constexpr int32 SharedWheelCount = 4;
	const TCHAR* const SharedWheelRoles[SharedWheelCount] = {
		TEXT("FrontLeft"), TEXT("FrontRight"), TEXT("RearLeft"), TEXT("RearRight")
	};
	const FVector SharedWheelLocations[SharedWheelCount] = {
		FVector(140.0f, -80.0f, 0.0f),
		FVector(140.0f, 80.0f, 0.0f),
		FVector(-140.0f, -80.0f, 0.0f),
		FVector(-140.0f, 80.0f, 0.0f)
	};
	const FName ComponentMountFL(TEXT("MountComponentBFL"));
	const FName ComponentMountFR(TEXT("MountComponentBFR"));
	const FName SocketNameRL(TEXT("T118RearLeft"));

	int32 CountErrors(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
	{
		int32 Count = 0;
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { ++Count; }
		}
		return Count;
	}

	FCirrovaTestDefinitionActorSetup MakeSetupA(UCirrovaVehicleDefinition* Definition)
	{
		FCirrovaTestDefinitionActorSetup Setup;
		Setup.CustomizeComponent = [Definition](UCirrovaVehicleComponent& Vehicle)
		{
			Vehicle.VehicleDefinition = Definition;
			CirrovaTestDefinition::SetDefaultMountBindings(Vehicle, true);
			Vehicle.bLogTelemetryPeriodically = false;
			Vehicle.bDrawDebug = false;
			Vehicle.bEnableAerodynamics = false;
			Vehicle.bKeepVehicleAwake = true;
			Vehicle.bNeverSleep = true;
		};
		return Setup;
	}

	FCirrovaTestDefinitionActorSetup MakeSetupB(UCirrovaVehicleDefinition* Definition, const float FrontOffsetY)
	{
		FCirrovaTestDefinitionActorSetup Setup;
		Setup.MountRelativeLocations.Add(ComponentMountFL, FVector(150.0f, -90.0f, 0.0f));
		Setup.MountRelativeLocations.Add(ComponentMountFR, FVector(150.0f, 90.0f + FrontOffsetY, 0.0f));
		Setup.CustomizeComponent = [Definition](UCirrovaVehicleComponent& Vehicle)
		{
			ACirrovaTestDefinitionActorB* Owner = Cast<ACirrovaTestDefinitionActorB>(Vehicle.GetOwner());
			if (!Owner)
			{
				Vehicle.VehicleDefinition = Definition;
				return;
			}
			USceneComponent* MountFL = Owner->GetMountComponent(ComponentMountFL);
			USceneComponent* MountFR = Owner->GetMountComponent(ComponentMountFR);
			Vehicle.Sockets.Reset();
			FCirrovaVehicleSocket SocketRL;
			SocketRL.SocketName = SocketNameRL;
			SocketRL.RelativeLocation = FVector(-150.0f, -90.0f, 0.0f);
			SocketRL.RelativeRotation = FRotator::ZeroRotator;
			Vehicle.Sockets.Add(SocketRL);
			Vehicle.RoleMountBindings.Reset();
			Vehicle.RoleMountBindings.Add(
				CirrovaTestDefinition::MakeComponentMountBinding(FName(SharedWheelRoles[0]), MountFL));
			Vehicle.RoleMountBindings.Add(
				CirrovaTestDefinition::MakeComponentMountBinding(FName(SharedWheelRoles[1]), MountFR));
			Vehicle.RoleMountBindings.Add(
				CirrovaTestDefinition::MakeSocketMountBinding(FName(SharedWheelRoles[2]), SocketNameRL, nullptr));
			Vehicle.RoleMountBindings.Add(
				CirrovaTestDefinition::MakeExplicitMountBinding(
					FName(SharedWheelRoles[3]), FVector(-150.0f, 90.0f, 0.0f)));
			Vehicle.VehicleDefinition = Definition;
			Vehicle.bLogTelemetryPeriodically = false;
			Vehicle.bDrawDebug = false;
			Vehicle.bEnableAerodynamics = false;
			Vehicle.bKeepVehicleAwake = true;
			Vehicle.bNeverSleep = true;
		};
		return Setup;
	}

	ACirrovaTestDefinitionActorA* SpawnA(
		UWorld* World,
		const FTransform& Transform,
		const FCirrovaTestDefinitionActorSetup& Setup)
	{
		ACirrovaTestDefinitionActorA* Actor = World
			? World->SpawnActorDeferred<ACirrovaTestDefinitionActorA>(
				ACirrovaTestDefinitionActorA::StaticClass(), Transform, nullptr, nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn)
			: nullptr;
		if (Actor) { Actor->Configure(Setup); Actor->FinishSpawning(Transform); }
		return Actor;
	}

	ACirrovaTestDefinitionActorB* SpawnB(
		UWorld* World,
		const FTransform& Transform,
		const FCirrovaTestDefinitionActorSetup& Setup)
	{
		ACirrovaTestDefinitionActorB* Actor = World
			? World->SpawnActorDeferred<ACirrovaTestDefinitionActorB>(
				ACirrovaTestDefinitionActorB::StaticClass(), Transform, nullptr, nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn)
			: nullptr;
		if (Actor) { Actor->Configure(Setup); Actor->FinishSpawning(Transform); }
		return Actor;
	}

	bool ConfigLocationMatches(const FCirrovaWheelConfig& Config, const FVector& Expected)
	{
		return FVector::DistSquared(Config.MountLocation, Expected) < 0.25f;
	}

	class FT118DefinitionSharingScenario final : public FCirrovaTestScenario
	{
	public:
		FT118DefinitionSharingScenario() : FCirrovaTestScenario(TEXT("T118"), 30.0f) {}

	private:
		TStrongObjectPtr<UCirrovaVehicleDefinition> Definition;
		TWeakObjectPtr<ACirrovaTestDefinitionActorA> ActorA;
		TWeakObjectPtr<ACirrovaTestDefinitionActorB> ActorB;
		bool bChecked = false;

	public:
		~FT118DefinitionSharingScenario() override
		{
			if (IsValid(ActorA.Get())) { ActorA->Destroy(); }
			if (IsValid(ActorB.Get())) { ActorB->Destroy(); }
		}

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			Definition.Reset(CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage(), 16));
			AddCheck(Definition.IsValid(), TEXT("T118 定义资产创建失败"));
			if (!Definition.IsValid())
			{
				Complete(TEXT(""));
				return;
			}
			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 400.0f);
			Harness.SpawnGround(Ground);
			ActorA = SpawnA(
				Harness.GetWorld(),
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, -12.0f),
				MakeSetupA(Definition.Get()));
			ActorB = SpawnB(
				Harness.GetWorld(),
				Harness.MakeVehicleOnGround(Ground, 0.02f, 0.0f, 12.0f),
				MakeSetupB(Definition.Get(), 0.0f));
			AddCheck(ActorA.IsValid(), TEXT("T118 ActorA 创建失败"));
			AddCheck(ActorB.IsValid(), TEXT("T118 ActorB 创建失败"));
		}

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (IsFinished() || bChecked || !ActorA.IsValid() || !ActorB.IsValid()) { return; }
			if (Elapsed < 0.3f) { return; }
			bChecked = true;
			UCirrovaVehicleComponent* ComponentA = ActorA->GetVehicleComponent();
			UCirrovaVehicleComponent* ComponentB = ActorB->GetVehicleComponent();
			if (!ComponentA || !ComponentB)
			{
				AddFailure(TEXT("T118 载具组件丢失"));
				Complete(TEXT(""));
				return;
			}
			AddCheck(ComponentA->HasActiveVehicleDefinition(), TEXT("T118 A 未进入定义模式"));
			AddCheck(ComponentB->HasActiveVehicleDefinition(), TEXT("T118 B 未进入定义模式"));
			const TArray<FCirrovaWheelConfig>& WheelsA = ComponentA->GetActiveWheelConfigs();
			const TArray<FCirrovaWheelConfig>& WheelsB = ComponentB->GetActiveWheelConfigs();
			AddCheck(WheelsA.Num() == SharedWheelCount && WheelsB.Num() == SharedWheelCount,
				TEXT("T118 A/B 轮配置数量不符"));
			if (WheelsA.Num() == SharedWheelCount && WheelsB.Num() == SharedWheelCount)
			{
				for (int32 Index = 0; Index < SharedWheelCount; ++Index)
				{
					AddCheck(WheelsA[Index].StableId == 17 + Index, FString::Printf(
						TEXT("T118 A 轮 %d 稳定标识不符"), Index));
					AddCheck(WheelsB[Index].StableId == 17 + Index, FString::Printf(
						TEXT("T118 B 轮 %d 稳定标识不符"), Index));
					AddCheck(ConfigLocationMatches(WheelsA[Index], SharedWheelLocations[Index]), FString::Printf(
						TEXT("T118 A 轮 %d 挂点不符"), Index));
				}
				AddCheck(ConfigLocationMatches(WheelsB[0], FVector(150.0f, -90.0f, 0.0f)),
					TEXT("T118 B FrontLeft 组件安装挂点不符"));
				AddCheck(ConfigLocationMatches(WheelsB[1], FVector(150.0f, 90.0f, 0.0f)),
					TEXT("T118 B FrontRight 组件安装挂点不符"));
				AddCheck(ConfigLocationMatches(WheelsB[2], FVector(-150.0f, -90.0f, 0.0f)),
					TEXT("T118 B RearLeft Socket 安装挂点不符"));
				AddCheck(ConfigLocationMatches(WheelsB[3], FVector(-150.0f, 90.0f, 0.0f)),
					TEXT("T118 B RearRight 显式安装挂点不符"));
			}

			// 共享定义修改：更改悬挂刚度后重新应用，两个实例都生效且实例挂点不被覆盖。
			UCirrovaModuleGraph* Graph = Definition->ModuleGraph;
			if (Graph)
			{
				for (FCirrovaGraphModule& Node : Graph->Modules)
				{
					if (Node.Module && Node.Module->TypeId == FName(TEXT("Suspension")))
					{
						if (USuspensionPhysicsStrategy* Strategy =
							Cast<USuspensionPhysicsStrategy>(Node.Module->GetPhysics()))
						{
							Strategy->SuspensionStiffness = 31000.0f;
						}
					}
				}
				TArray<FCirrovaDefinitionDiagnostic> DiagsA;
				TArray<FCirrovaDefinitionDiagnostic> DiagsB;
				AddCheck(ComponentA->TryApplyVehicleDefinition(Definition.Get(), DiagsA)
					&& CountErrors(DiagsA) == 0, TEXT("T118 重新应用定义 A 失败"));
				AddCheck(ComponentB->TryApplyVehicleDefinition(Definition.Get(), DiagsB)
					&& CountErrors(DiagsB) == 0, TEXT("T118 重新应用定义 B 失败"));
				const TArray<FCirrovaWheelConfig>& UpdatedA = ComponentA->GetActiveWheelConfigs();
				const TArray<FCirrovaWheelConfig>& UpdatedB = ComponentB->GetActiveWheelConfigs();
				if (UpdatedA.Num() == SharedWheelCount && UpdatedB.Num() == SharedWheelCount)
				{
					AddCheck(FMath::IsNearlyEqual(UpdatedA[0].SuspensionStiffness, 31000.0f, 1.0f),
						TEXT("T118 A 未应用共享定义修改"));
					AddCheck(FMath::IsNearlyEqual(UpdatedB[0].SuspensionStiffness, 31000.0f, 1.0f),
						TEXT("T118 B 未应用共享定义修改"));
					AddCheck(ConfigLocationMatches(UpdatedB[0], FVector(150.0f, -90.0f, 0.0f)),
						TEXT("T118 B 重新应用后组件挂点被覆盖"));
				}
			}
			Complete(TEXT("T118 共享定义、多实例不同安装来源与重应用通过"));
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateDefinitionSharingScenario(const FString& Name)
{
	if (Name == TEXT("T118")) { return MakeUnique<FT118DefinitionSharingScenario>(); }
	return nullptr;
}
