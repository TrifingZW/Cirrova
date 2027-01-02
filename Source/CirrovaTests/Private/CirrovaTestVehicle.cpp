#include "CirrovaTestVehicle.h"

#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaInputContract.h"
#include "CirrovaLog.h"
#include "CirrovaModuleClassCatalog.h"
#include "CirrovaModuleGraphCompiler.h"
#include "CirrovaPhysicsAdapter.h"
#include "CirrovaVehicleDefinition.h"
#include "Components/BoxComponent.h"
#include "Curves/CurveFloat.h"
#include "PhysicsEngine/BodyInstance.h"
#include "UObject/UnrealType.h"

namespace
{
	uint32 HashChannelText(const FString& Text)
	{
		uint32 Hash = 2166136261u;
		for (const TCHAR Ch : Text)
		{
			Hash ^= static_cast<uint32>(Ch);
			Hash *= 16777619u;
		}
		return Hash;
	}

	int64 EffectiveWheelStableId(const FCirrovaWheelConfig& Config, const int32 Index)
	{
		return Config.StableId >= 0 ? static_cast<int64>(Config.StableId) : static_cast<int64>(Index);
	}

	void FillDefaultMountBindings(
		const FCirrovaTestPresetConfig& Config,
		UCirrovaVehicleComponent& Vehicle
	)
	{
		if (!Vehicle.RoleMountBindings.IsEmpty()) { return; }
		for (const FCirrovaRoleDeclaration& Declaration : Config.RoleDeclarations)
		{
			if (Declaration.RoleName.IsNone()) { continue; }
			const FCirrovaRoleProviderBinding* Binding = Config.RoleProviderBindings.FindByPredicate(
				[&Declaration](const FCirrovaRoleProviderBinding& Candidate)
				{
					return Candidate.RoleName == Declaration.RoleName;
				}
			);
			if (!Binding || Binding->ProviderKind != ECirrovaRoleProviderKind::Wheel) { continue; }
			int32 WheelIndex = INDEX_NONE;
			for (int32 Index = 0; Index < Config.WheelConfigs.Num(); ++Index)
			{
				if (EffectiveWheelStableId(Config.WheelConfigs[Index], Index) == Binding->StableId)
				{
					WheelIndex = Index;
					break;
				}
			}
			if (WheelIndex == INDEX_NONE) { continue; }
			FCirrovaRoleMountBinding MountBinding;
			MountBinding.RoleName = Declaration.RoleName;
			MountBinding.SourceKind = ECirrovaRoleMountSourceKind::ExplicitLocal;
			MountBinding.Space = ECirrovaRoleMountSpace::ChassisLocal;
			MountBinding.LocalTransform = FTransform(
				FRotator::ZeroRotator,
				Config.WheelConfigs[WheelIndex].MountLocation
			);
			Vehicle.RoleMountBindings.Add(MountBinding);
		}
	}

	void ApplyWheelSuspensionPresets(
		FCirrovaTestPresetConfig& Config,
		const bool bUseBaselineSuspension,
		const bool bUseProgressiveSuspension
	)
	{
		if (bUseBaselineSuspension)
		{
			for (FCirrovaWheelConfig& WheelConfig : Config.WheelConfigs)
			{
				WheelConfig.CompressionDamping = 0.0f;
				WheelConfig.ReboundDamping = 0.0f;
				WheelConfig.SuspensionPreload = 0.0f;
				WheelConfig.BumpStopStiffness = 0.0f;
				WheelConfig.BumpStopStart = 0.0f;
				WheelConfig.SuspensionCurve.Reset();
			}
		}
		if (bUseProgressiveSuspension)
		{
			for (FCirrovaWheelConfig& WheelConfig : Config.WheelConfigs)
			{
				WheelConfig.CompressionDamping = 3600.0f;
				WheelConfig.ReboundDamping = 5200.0f;
				WheelConfig.SuspensionPreload = 200.0f;
				WheelConfig.BumpStopStiffness = 30000.0f;
				WheelConfig.BumpStopStart = 0.12f;
				WheelConfig.SuspensionCurve.Reset();
				auto AddPoint = [&WheelConfig](const float Compression, const float Scale)
				{
					FCirrovaSuspensionCurvePoint Point;
					Point.Compression = Compression;
					Point.StiffnessScale = Scale;
					WheelConfig.SuspensionCurve.Add(Point);
				};
				AddPoint(0.0f, 1.0f);
				AddPoint(0.10f, 1.0f);
				AddPoint(0.13f, 1.25f);
				AddPoint(0.15f, 1.5f);
			}
		}
	}

	bool IsBaseModuleProperty(const FProperty* Property)
	{
		if (!Property) { return true; }
		const UClass* OwnerClass = Property->GetOwnerClass();
		return OwnerClass == nullptr
			|| OwnerClass == UObject::StaticClass()
			|| OwnerClass == UCirrovaModule::StaticClass()
			|| OwnerClass == UCirrovaPhysicsStrategy::StaticClass();
	}

	FName ResolveParameterAlias(const FName Name)
	{
		static const TMap<FName, FName> Aliases = {
			{ FName(TEXT("UseThrottle")), FName(TEXT("bUseThrottle")) },
			{ FName(TEXT("SteeringEnabled")), FName(TEXT("bSteeringEnabled")) },
			{ FName(TEXT("AutoTrigger")), FName(TEXT("bAutoTrigger")) },
			{ FName(TEXT("AlwaysActive")), FName(TEXT("bAlwaysActive")) },
			{ FName(TEXT("EngineMaxTorque")), FName(TEXT("MaxTorque")) },
			{ FName(TEXT("EngineMaxAngularVelocity")), FName(TEXT("MaxAngularVelocity")) },
			{ FName(TEXT("EngineInertia")), FName(TEXT("Inertia")) },
		};
		if (const FName* Alias = Aliases.Find(Name)) { return *Alias; }
		return Name;
	}

	bool SetNumericProperty(FProperty* Property, void* Container, const float Value)
	{
		if (!Property || !Container) { return false; }
		if (FFloatProperty* FloatProperty = CastField<FFloatProperty>(Property))
		{
			FloatProperty->SetPropertyValue_InContainer(Container, Value);
			return true;
		}
		if (FDoubleProperty* DoubleProperty = CastField<FDoubleProperty>(Property))
		{
			DoubleProperty->SetPropertyValue_InContainer(Container, static_cast<double>(Value));
			return true;
		}
		if (FIntProperty* IntProperty = CastField<FIntProperty>(Property))
		{
			IntProperty->SetPropertyValue_InContainer(Container, FMath::RoundToInt(Value));
			return true;
		}
		if (FInt64Property* Int64Property = CastField<FInt64Property>(Property))
		{
			Int64Property->SetPropertyValue_InContainer(Container, static_cast<int64>(FMath::RoundToInt(Value)));
			return true;
		}
		if (FBoolProperty* BoolProperty = CastField<FBoolProperty>(Property))
		{
			BoolProperty->SetPropertyValue_InContainer(Container, Value >= 0.5f);
			return true;
		}
		return false;
	}

	bool ApplyParameterToObject(UObject* Object, const FName Name, const float Value)
	{
		if (!Object) { return false; }
		const FName Candidate = ResolveParameterAlias(Name);
		const FName NamesToTry[] = { Name, Candidate };
		for (const FName PropertyName : NamesToTry)
		{
			FProperty* Property = Object->GetClass()->FindPropertyByName(PropertyName);
			if (!Property || IsBaseModuleProperty(Property)) { continue; }
			if (SetNumericProperty(Property, Object, Value)) { return true; }
		}
		return false;
	}

	void ApplyModuleParameters(UCirrovaModule& Module, const TMap<FName, float>& Parameters)
	{
		if (Parameters.IsEmpty()) { return; }
		UCirrovaPhysicsStrategy* Physics = Module.GetPhysics();
		for (const TPair<FName, float>& Pair : Parameters)
		{
			if (ApplyParameterToObject(Physics, Pair.Key, Pair.Value)) { continue; }
			ApplyParameterToObject(&Module, Pair.Key, Pair.Value);
		}
	}

	UCirrovaModule* CreateBuiltInModule(UObject* Outer, UClass* ModuleClass)
	{
		if (!ModuleClass || !ModuleClass->IsChildOf(UCirrovaModule::StaticClass())) { return nullptr; }
		return CreateModuleInstance(Outer, ModuleClass);
	}

	FName FirstSignalInputPort(const UCirrovaModule& Module)
	{
		for (const FCirrovaModulePortDecl& Port : Module.Ports)
		{
			if (Port.Domain == CirrovaSimulation::EDomain::SignalScalar
				&& (Port.Direction == CirrovaSimulation::EDirection::Input
					|| Port.Direction == CirrovaSimulation::EDirection::Bidirectional))
			{
				return Port.Name;
			}
		}
		for (const FCirrovaModulePortDecl& Port : Module.Ports)
		{
			if (Port.Direction == CirrovaSimulation::EDirection::Input
				|| Port.Direction == CirrovaSimulation::EDirection::Bidirectional)
			{
				return Port.Name;
			}
		}
		return NAME_None;
	}

	void ApplyComponentDynamicsToGraph(
		const UCirrovaVehicleComponent& Component,
		UCirrovaModuleGraph* Graph,
		const TArray<FCirrovaWheelConfig>& WheelConfigs,
		const TArray<FCirrovaAxleConfig>& Axles,
		const ECirrovaDriveLayout DriveLayout
	)
	{
		const int64 Base = 5000000;
		const int32 WheelCount = WheelConfigs.Num();
		constexpr double TwoPi = 6.28318530717958647692;

		UClass* ChassisClass = UChassisModule::StaticClass();
		UClass* SuspensionClass = USuspensionModule::StaticClass();
		UClass* KnuckleClass = USteeringKnuckleModule::StaticClass();
		UClass* WheelClass = UWheelModule::StaticClass();
		UClass* EngineClass = Component.bUseMotor ? UMotorModule::StaticClass() : UEngineModule::StaticClass();
		UClass* GearboxClass = UGearboxModule::StaticClass();
		UClass* ClutchClass = UClutchModule::StaticClass();
		UClass* DifferentialClass = UDifferentialModule::StaticClass();
		UClass* AxleClass = UAxleModule::StaticClass();
		UClass* DriveshaftClass = UDriveshaftModule::StaticClass();
		(void)ChassisClass;

		if (!Graph) { return; }
		const int64 NodeBase = Base;
		const int64 ChassisId = NodeBase + 100;
		Graph->Modules.Reserve(Graph->Modules.Num() + 8 + WheelCount * 3);

		UCirrovaModule* ChassisModule = CreateBuiltInModule(Graph, UChassisModule::StaticClass());
		if (ChassisModule)
		{
			FCirrovaGraphModule& Node = Graph->Modules.AddDefaulted_GetRef();
			Node.StableId = ChassisId;
			Node.Module = ChassisModule;
		}

		TArray<int64> WheelNodeIds;
		WheelNodeIds.SetNum(WheelCount);
		for (int32 Index = 0; Index < WheelCount; ++Index)
		{
			const FCirrovaWheelConfig& Config = WheelConfigs[Index];
			const int64 WheelId = NodeBase + 1000 + Index;
			const int64 SuspensionId = NodeBase + 2000 + Index;
			const int64 KnuckleId = NodeBase + 3000 + Index;
			WheelNodeIds[Index] = WheelId;

			UCirrovaModule* SuspensionModule = CreateBuiltInModule(Graph, SuspensionClass);
			if (USuspensionPhysicsStrategy* Strategy = SuspensionModule
				? Cast<USuspensionPhysicsStrategy>(SuspensionModule->GetPhysics()) : nullptr)
			{
				Strategy->SuspensionStiffness = Config.SuspensionStiffness;
				Strategy->SuspensionDamping = Config.SuspensionDamping;
				Strategy->SuspensionRestLength = Config.SuspensionRestLength;
				Strategy->SuspensionMinLength = Config.SuspensionMinLength;
				Strategy->SuspensionMaxLength = Config.SuspensionMaxLength;
			}
			if (SuspensionModule)
			{
				FCirrovaGraphModule& Node = Graph->Modules.AddDefaulted_GetRef();
				Node.StableId = SuspensionId;
				Node.Module = SuspensionModule;
				Node.LocalTransform = FTransform(FRotator::ZeroRotator, Config.MountLocation);
			}

			const bool bRear = Config.MountLocation.X < 0.0f;
			const float FootCapacity = Config.Slot.MaxBrakeTorque >= 0.0f
				? Config.Slot.MaxBrakeTorque
				: Component.MaxBrakeTorque * (bRear
					? FMath::Max(Component.RearBrakeTorqueScale, 0.0f)
					: FMath::Max(Component.FrontBrakeTorqueScale, 0.0f));
			const bool bHandbrakeEnabled = Config.Slot.bHandbrakeEnabled == ECirrovaInheritBool::Inherit
				? (!Component.bHandbrakeRearOnly || bRear)
				: Config.Slot.bHandbrakeEnabled == ECirrovaInheritBool::Enabled;
			const float HandbrakeCapacity = Config.Slot.HandbrakeTorque >= 0.0f
				? Config.Slot.HandbrakeTorque
				: Component.MaxHandbrakeTorque;
			const float KnuckleCapacity = bHandbrakeEnabled
				? FMath::Max(FootCapacity, HandbrakeCapacity)
				: FMath::Max(FootCapacity, 0.0f);

			UCirrovaModule* KnuckleModule = CreateBuiltInModule(Graph, KnuckleClass);
			if (USteeringKnucklePhysicsStrategy* Strategy = KnuckleModule
				? Cast<USteeringKnucklePhysicsStrategy>(KnuckleModule->GetPhysics()) : nullptr)
			{
				Strategy->MaxBrakeTorque = FMath::Max(KnuckleCapacity, 0.0f);
			}
			if (KnuckleModule)
			{
				FCirrovaGraphModule& Node = Graph->Modules.AddDefaulted_GetRef();
				Node.StableId = KnuckleId;
				Node.Module = KnuckleModule;
				Node.LocalTransform = FTransform(FRotator::ZeroRotator, Config.MountLocation);
			}

			UCirrovaModule* WheelModule = CreateBuiltInModule(Graph, WheelClass);
			if (UWheelPhysicsStrategy* Strategy = WheelModule
				? Cast<UWheelPhysicsStrategy>(WheelModule->GetPhysics()) : nullptr)
			{
				Strategy->WheelInertia = Config.Tire.WheelInertiaOverride > 0.0f
					? Config.Tire.WheelInertiaOverride
					: Component.WheelInertia;
				Strategy->WheelFrictionTorque = Component.WheelFrictionTorque;
				Strategy->RadiusM = Config.Radius * 0.01f;
				Strategy->MaxOmegaRadPerSec = Config.Tire.MaxRotationVelocityRadPerSec;
				Strategy->bSteerable = Config.bSteerable;
			}
			if (WheelModule)
			{
				FCirrovaGraphModule& Node = Graph->Modules.AddDefaulted_GetRef();
				Node.StableId = WheelId;
				Node.Module = WheelModule;
				Node.LocalTransform = FTransform(FRotator::ZeroRotator, Config.MountLocation);
			}
		}

		// 空间链：Chassis.mount -> Suspension.top -> Knuckle.top；Knuckle.bottom -> Wheel.mount。
		if (ChassisModule)
		{
			for (int32 Index = 0; Index < WheelCount; ++Index)
			{
				const int64 SuspensionId = NodeBase + 2000 + Index;
				const int64 KnuckleId = NodeBase + 3000 + Index;
				const int64 WheelId = WheelNodeIds[Index];
				FCirrovaGraphEdge& ToSuspension = Graph->Edges.AddDefaulted_GetRef();
				ToSuspension.StableId = 8000000 + Index * 8;
				ToSuspension.Source.NodeId = ChassisId;
				ToSuspension.Source.Port = FName(TEXT("mount"));
				ToSuspension.Target.NodeId = SuspensionId;
				ToSuspension.Target.Port = FName(TEXT("top"));

				FCirrovaGraphEdge& SuspensionToKnuckle = Graph->Edges.AddDefaulted_GetRef();
				SuspensionToKnuckle.StableId = 8000000 + Index * 8 + 1;
				SuspensionToKnuckle.Source.NodeId = SuspensionId;
				SuspensionToKnuckle.Source.Port = FName(TEXT("bottom"));
				SuspensionToKnuckle.Target.NodeId = KnuckleId;
				SuspensionToKnuckle.Target.Port = FName(TEXT("top"));

				FCirrovaGraphEdge& KnuckleToWheel = Graph->Edges.AddDefaulted_GetRef();
				KnuckleToWheel.StableId = 8000000 + Index * 8 + 2;
				KnuckleToWheel.Source.NodeId = KnuckleId;
				KnuckleToWheel.Source.Port = FName(TEXT("bottom"));
				KnuckleToWheel.Target.NodeId = WheelId;
				KnuckleToWheel.Target.Port = FName(TEXT("mount"));
			}
		}

		// 1D 传动链：动力源 ->（离合）-> 变速箱 ->（中央差速/传动轴）-> 差速器/车轴 -> 车轮。
		const bool bTracked = Component.bTrackedVehicle && Component.Tracks.Num() > 0;
		if (bTracked)
		{
			const int64 PairId = NodeBase + 4000;
			UCirrovaModule* PairModule = CreateBuiltInModule(Graph, UTrackPairModule::StaticClass());
			if (PairModule)
			{
				FCirrovaGraphModule& PairNode = Graph->Modules.AddDefaulted_GetRef();
				PairNode.StableId = PairId;
				PairNode.Module = PairModule;
			}
			int64 NextEdgeId = 8400000;
			for (int32 TrackIndex = 0; TrackIndex < Component.Tracks.Num(); ++TrackIndex)
			{
				const FCirrovaTrackConfig& TrackConfig = Component.Tracks[TrackIndex];
				const int64 TrackId = NodeBase + 6000 + TrackIndex;
				UCirrovaModule* TrackModule = CreateBuiltInModule(Graph, UTrackModule::StaticClass());
				if (!TrackModule) { continue; }
				const int32 DrivenConfigIndex = TrackConfig.DrivenWheelIndex >= 0
					? TrackConfig.DrivenWheelIndex
					: (TrackConfig.WheelIndices.Num() > 0 ? TrackConfig.WheelIndices[0] : INDEX_NONE);
				const float DrivenRadiusM = WheelConfigs.IsValidIndex(DrivenConfigIndex)
					&& FMath::IsFinite(WheelConfigs[DrivenConfigIndex].Radius)
					&& WheelConfigs[DrivenConfigIndex].Radius > 0.0f
					? WheelConfigs[DrivenConfigIndex].Radius * 0.01f : 0.35f;
				TArray<float> Ratios;
				TArray<int32> TrackWheelConfigIndices;
				for (const int32 WheelConfigIndex : TrackConfig.WheelIndices)
				{
					if (!WheelConfigs.IsValidIndex(WheelConfigIndex)) { continue; }
					const float WheelRadiusM = WheelConfigs[WheelConfigIndex].Radius * 0.01f;
					const float Ratio = FMath::IsFinite(WheelRadiusM) && WheelRadiusM > 0.0f
						? DrivenRadiusM / WheelRadiusM : 1.0f;
					Ratios.Add(FMath::IsFinite(Ratio) && Ratio > 0.0f ? Ratio : 1.0f);
					TrackWheelConfigIndices.Add(WheelConfigIndex);
				}
				if (Ratios.IsEmpty())
				{
					Ratios.Add(1.0f);
				}
				if (UTrackPhysicsStrategy* Strategy = Cast<UTrackPhysicsStrategy>(TrackModule->GetPhysics()))
				{
					Strategy->WheelRatios = Ratios;
					Strategy->InertiaKgM2 = TrackConfig.InertiaKgM2;
					Strategy->MaxBrakeTorque = TrackConfig.MaxBrakeTorqueNm;
				}
				TrackModule->Ports.Reset();
				FCirrovaModulePortDecl DrivePort;
				DrivePort.Name = FName(TEXT("drive"));
				DrivePort.Domain = CirrovaSimulation::EDomain::Rotational1D;
				DrivePort.Direction = CirrovaSimulation::EDirection::Bidirectional;
				DrivePort.MaxConnections = 1;
				TrackModule->Ports.Add(DrivePort);
				for (int32 LocalIndex = 0; LocalIndex < Ratios.Num(); ++LocalIndex)
				{
					FCirrovaModulePortDecl WheelPort;
					WheelPort.Name = FName(*FString::Printf(TEXT("wheel%d"), LocalIndex));
					WheelPort.Domain = CirrovaSimulation::EDomain::Rotational1D;
					WheelPort.Direction = CirrovaSimulation::EDirection::Output;
					WheelPort.MaxConnections = 1;
					TrackModule->Ports.Add(WheelPort);
				}
				FCirrovaModulePortDecl BrakePort;
				BrakePort.Name = FName(TEXT("brake"));
				BrakePort.Domain = CirrovaSimulation::EDomain::SignalScalar;
				BrakePort.Direction = CirrovaSimulation::EDirection::Input;
				BrakePort.MaxConnections = 1;
				TrackModule->Ports.Add(BrakePort);

				FCirrovaGraphModule& TrackNode = Graph->Modules.AddDefaulted_GetRef();
				TrackNode.StableId = TrackId;
				TrackNode.Module = TrackModule;

				if (PairModule)
				{
					FCirrovaGraphEdge& DriveEdge = Graph->Edges.AddDefaulted_GetRef();
					DriveEdge.StableId = NextEdgeId++;
					DriveEdge.Source.NodeId = PairId;
					DriveEdge.Source.Port = TrackConfig.TrackSide == ECirrovaTrackSide::Left
						? FName(TEXT("left_drive")) : FName(TEXT("right_drive"));
					DriveEdge.Target.NodeId = TrackId;
					DriveEdge.Target.Port = FName(TEXT("drive"));
				}
				for (int32 LocalIndex = 0; LocalIndex < TrackWheelConfigIndices.Num(); ++LocalIndex)
				{
					const int32 WheelConfigIndex = TrackWheelConfigIndices[LocalIndex];
					if (!WheelNodeIds.IsValidIndex(WheelConfigIndex)) { continue; }
					FCirrovaGraphEdge& WheelEdge = Graph->Edges.AddDefaulted_GetRef();
					WheelEdge.StableId = NextEdgeId++;
					WheelEdge.Source.NodeId = TrackId;
					WheelEdge.Source.Port = FName(*FString::Printf(TEXT("wheel%d"), LocalIndex));
					WheelEdge.Target.NodeId = WheelNodeIds[WheelConfigIndex];
					WheelEdge.Target.Port = FName(TEXT("shaft"));
				}
			}
			return;
		}
		const int64 PowerId = NodeBase + 4000;
		const int64 GearboxId = NodeBase + 4001;
		const int64 ClutchId = NodeBase + 4002;
		const int64 CenterId = NodeBase + 4003;

		UCirrovaModule* PowerModule = CreateBuiltInModule(Graph, EngineClass);
		if (Component.bUseMotor)
		{
			if (UMotorPhysicsStrategy* Strategy = PowerModule
				? Cast<UMotorPhysicsStrategy>(PowerModule->GetPhysics()) : nullptr)
			{
				Strategy->MaxTorque = Component.MotorMaxTorque;
				Strategy->MaxRPM = Component.MotorMaxRPM;
				Strategy->Inertia = Component.MotorInertia;
			}
		}
		else
		{
			if (UEnginePhysicsStrategy* Strategy = PowerModule
				? Cast<UEnginePhysicsStrategy>(PowerModule->GetPhysics()) : nullptr)
			{
				Strategy->MaxTorque = Component.EngineMaxTorque;
				Strategy->MaxAngularVelocity = Component.EngineMaxAngularVelocity;
				Strategy->Inertia = Component.EngineInertia;
				Strategy->IdleAngularVelocity = Component.EngineIdleRPM * 2.0 * TwoPi / 60.0;
				Strategy->IdleTorqueLimit = Component.EngineIdleTorque;
				Strategy->EngineBrakingTorque = Component.bUseEngineBrakingCurve ? 0.0f : Component.EngineBrakingTorque;
				Strategy->TorqueCurve.EditorCurveData.Reset();
				if (Component.EngineTorqueCurve.Num() > 0 && Component.EngineMaxAngularVelocity > KINDA_SMALL_NUMBER)
				{
					for (const FCirrovaEngineCurvePoint& Point : Component.EngineTorqueCurve)
					{
						const float Ratio = FMath::Clamp(
							static_cast<float>(Point.RPM * TwoPi / 60.0 / Component.EngineMaxAngularVelocity),
							0.0f, 1.0f);
						Strategy->TorqueCurve.EditorCurveData.AddKey(Ratio, Point.TorqueScale);
					}
				}
			}
		}
		if (PowerModule)
		{
			FCirrovaGraphModule& Node = Graph->Modules.AddDefaulted_GetRef();
			Node.StableId = PowerId;
			Node.Module = PowerModule;
		}

		UCirrovaModule* GearboxModule = CreateBuiltInModule(Graph, GearboxClass);
		if (UGearboxPhysicsStrategy* Strategy = GearboxModule
			? Cast<UGearboxPhysicsStrategy>(GearboxModule->GetPhysics()) : nullptr)
		{
			Strategy->ForwardRatios = Component.GearRatios;
			Strategy->ReverseRatios = Component.ReverseGearRatios;
			Strategy->FinalDriveRatio = Component.FinalDriveRatio;
			Strategy->GearboxInertia = Component.GearboxInertia;
		}
		if (GearboxModule)
		{
			FCirrovaGraphModule& Node = Graph->Modules.AddDefaulted_GetRef();
			Node.StableId = GearboxId;
			Node.Module = GearboxModule;
		}

		FCirrovaGraphModule* ClutchNode = nullptr;
		if (Component.bUseClutch)
		{
			UCirrovaModule* ClutchModule = CreateBuiltInModule(Graph, ClutchClass);
			if (UClutchPhysicsStrategy* Strategy = ClutchModule
				? Cast<UClutchPhysicsStrategy>(ClutchModule->GetPhysics()) : nullptr)
			{
				Strategy->MaxTorque = Component.ClutchMaxTorque;
				Strategy->ClutchInertia = 0.0f;
			}
			if (ClutchModule)
			{
				ClutchNode = &Graph->Modules.AddDefaulted_GetRef();
				ClutchNode->StableId = ClutchId;
				ClutchNode->Module = ClutchModule;
			}
		}

		// 轴分组：显式轴配置优先；否则按挂点 X 前后分组。
		struct FAxleGroup
		{
			TArray<int32> WheelIndices;
			FCirrovaAxleConfig Config;
			bool bDriven = true;
			bool bFront = true;
		};
		TArray<FAxleGroup> Groups;
		TArray<bool> Assigned;
		Assigned.Init(false, WheelCount);
		const auto MakeDefaultAxleConfig = [&Component](const bool bFront, const int32 Index)
		{
			FCirrovaAxleConfig Axle;
			Axle.StableId = Index;
			Axle.bDriven = true;
			Axle.bUseDifferential = Component.bUseDifferential;
			Axle.DifferentialMaxTorque = bFront
				? Component.FrontDifferentialMaxTorque
				: Component.RearDifferentialMaxTorque;
			Axle.AxleInertia = Component.AxleInertia;
			Axle.TorqueWeight = 1.0f;
			Axle.LsdMode = ECirrovaLsdMode::FrictionCapacity;
			Axle.LeftRightSplit = 0.5f;
			return Axle;
		};
		const auto LayoutDrivesAxle = [DriveLayout](const bool bFront)
		{
			if (DriveLayout == ECirrovaDriveLayout::AWD) { return true; }
			if (DriveLayout == ECirrovaDriveLayout::FWD) { return bFront; }
			return !bFront;
		};
		if (Axles.Num() > 0)
		{
			for (int32 AxleIndex = 0; AxleIndex < Axles.Num(); ++AxleIndex)
			{
				FAxleGroup Group;
				Group.Config = Axles[AxleIndex];
				if (Group.Config.WheelIndices.Num() > 0)
				{
					for (const int32 WheelIndex : Group.Config.WheelIndices)
					{
						if (WheelConfigs.IsValidIndex(WheelIndex) && !Assigned[WheelIndex])
						{
							Group.WheelIndices.Add(WheelIndex);
							Assigned[WheelIndex] = true;
						}
					}
				}
				else
				{
					for (int32 WheelIndex = 0; WheelIndex < WheelCount; ++WheelIndex)
					{
						if (!Assigned[WheelIndex] && WheelConfigs[WheelIndex].AxleIndex == AxleIndex)
						{
							Group.WheelIndices.Add(WheelIndex);
							Assigned[WheelIndex] = true;
						}
					}
				}
				if (Group.WheelIndices.IsEmpty()) { continue; }
				Group.bFront = WheelConfigs[Group.WheelIndices[0]].MountLocation.X >= 0.0f;
				Group.bDriven = LayoutDrivesAxle(Group.bFront);
				Groups.Add(MoveTemp(Group));
			}
		}
		TArray<int32> FrontRemaining;
		TArray<int32> RearRemaining;
		for (int32 WheelIndex = 0; WheelIndex < WheelCount; ++WheelIndex)
		{
			if (Assigned[WheelIndex]) { continue; }
			if (WheelConfigs[WheelIndex].MountLocation.X >= 0.0f) { FrontRemaining.Add(WheelIndex); }
			else { RearRemaining.Add(WheelIndex); }
		}
		if (FrontRemaining.Num() > 0)
		{
			FAxleGroup Group;
			Group.WheelIndices = MoveTemp(FrontRemaining);
			Group.Config = MakeDefaultAxleConfig(true, 0);
			Group.bFront = true;
			Group.bDriven = LayoutDrivesAxle(true);
			Groups.Add(MoveTemp(Group));
		}
		if (RearRemaining.Num() > 0)
		{
			FAxleGroup Group;
			Group.WheelIndices = MoveTemp(RearRemaining);
			Group.Config = MakeDefaultAxleConfig(false, 1);
			Group.bFront = false;
			Group.bDriven = LayoutDrivesAxle(false);
			Groups.Add(MoveTemp(Group));
		}

		// 按行驶方向排序：前轴在前。
		Groups.Sort([](const FAxleGroup& Left, const FAxleGroup& Right)
		{
			return Left.bFront && !Right.bFront;
		});

		// 建立车轮制动摩擦所需的转向节旋转轴连接。
		for (int32 Index = 0; Index < WheelCount; ++Index)
		{
			const int64 KnuckleId = NodeBase + 3000 + Index;
			const int64 WheelId = WheelNodeIds[Index];
			FCirrovaGraphEdge& BrakeEdge = Graph->Edges.AddDefaulted_GetRef();
			BrakeEdge.StableId = 8100000 + Index;
			BrakeEdge.Source.NodeId = KnuckleId;
			BrakeEdge.Source.Port = FName(TEXT("shaft"));
			BrakeEdge.Target.NodeId = WheelId;
			BrakeEdge.Target.Port = FName(TEXT("shaft"));
		}

		TArray<FAxleGroup*> DrivenGroups;
		for (FAxleGroup& Group : Groups)
		{
			if (Group.bDriven) { DrivenGroups.Add(&Group); }
		}

		// 上游输出：动力源 ->（离合）-> 变速箱。
		if (PowerModule && GearboxModule)
		{
			if (ClutchNode)
			{
				FCirrovaGraphEdge& ToClutch = Graph->Edges.AddDefaulted_GetRef();
				ToClutch.StableId = 8200000;
				ToClutch.Source.NodeId = PowerId;
				ToClutch.Source.Port = FName(TEXT("shaft"));
				ToClutch.Target.NodeId = ClutchId;
				ToClutch.Target.Port = FName(TEXT("in"));

				FCirrovaGraphEdge& ClutchOut = Graph->Edges.AddDefaulted_GetRef();
				ClutchOut.StableId = 8200001;
				ClutchOut.Source.NodeId = ClutchId;
				ClutchOut.Source.Port = FName(TEXT("out"));
				ClutchOut.Target.NodeId = GearboxId;
				ClutchOut.Target.Port = FName(TEXT("in"));
			}
			else
			{
				FCirrovaGraphEdge& ToGearbox = Graph->Edges.AddDefaulted_GetRef();
				ToGearbox.StableId = 8200000;
				ToGearbox.Source.NodeId = PowerId;
				ToGearbox.Source.Port = FName(TEXT("shaft"));
				ToGearbox.Target.NodeId = GearboxId;
				ToGearbox.Target.Port = FName(TEXT("in"));
			}
		}

		// 决定驱动组上游分发：1 组直连；2 组用中央差速器（支持扭矩分配与限滑）；多组用传动轴。
		const int64 GearboxOutNode = GearboxModule ? GearboxId : PowerId;
		const FName GearboxOutPort = GearboxModule ? FName(TEXT("out")) : FName(TEXT("shaft"));
		int64 UpstreamNode = GearboxOutNode;
		FName UpstreamPort = GearboxOutPort;
		std::vector<TPair<int64, FName>> AxleInputs;
		if (DrivenGroups.Num() == 1)
		{
			AxleInputs.push_back(TPair<int64, FName>(UpstreamNode, UpstreamPort));
		}
		else if (DrivenGroups.Num() == 2)
		{
			UCirrovaModule* CenterModule = CreateBuiltInModule(Graph, DifferentialClass);
			if (UDifferentialPhysicsStrategy* Strategy = CenterModule
				? Cast<UDifferentialPhysicsStrategy>(CenterModule->GetPhysics()) : nullptr)
			{
				const float Weight0 = FMath::Max(DrivenGroups[0]->Config.TorqueWeight, 0.0f);
				const float Weight1 = FMath::Max(DrivenGroups[1]->Config.TorqueWeight, 0.0f);
				const float TotalWeight = Weight0 + Weight1;
				Strategy->LeftRightSplit = TotalWeight > KINDA_SMALL_NUMBER ? Weight1 / TotalWeight : 0.5f;
				Strategy->DifferentialMaxTorque = Component.CenterDifferentialMaxTorque;
				Strategy->AxleInertia = Component.CenterAxleInertia;
				Strategy->bSpeedRatioMode = false;
				Strategy->LimitedSlipRatio = 1.4f;
			}
			if (CenterModule)
			{
				FCirrovaGraphModule& CenterNode = Graph->Modules.AddDefaulted_GetRef();
				CenterNode.StableId = CenterId;
				CenterNode.Module = CenterModule;
				FCirrovaGraphEdge& InEdge = Graph->Edges.AddDefaulted_GetRef();
				InEdge.StableId = 8210000;
				InEdge.Source.NodeId = UpstreamNode;
				InEdge.Source.Port = UpstreamPort;
				InEdge.Target.NodeId = CenterId;
				InEdge.Target.Port = FName(TEXT("in"));
				AxleInputs.push_back(TPair<int64, FName>(CenterId, FName(TEXT("out0"))));
				AxleInputs.push_back(TPair<int64, FName>(CenterId, FName(TEXT("out1"))));
			}
		}
		else if (DrivenGroups.Num() > 2)
		{
			UCirrovaModule* ShaftModule = CreateBuiltInModule(Graph, DriveshaftClass);
			if (UDriveshaftPhysicsStrategy* Strategy = ShaftModule
				? Cast<UDriveshaftPhysicsStrategy>(ShaftModule->GetPhysics()) : nullptr)
			{
				Strategy->Inertia = Component.CenterAxleInertia;
			}
			if (ShaftModule)
			{
				FCirrovaGraphModule& CenterNode = Graph->Modules.AddDefaulted_GetRef();
				CenterNode.StableId = CenterId;
				CenterNode.Module = ShaftModule;
				FCirrovaGraphEdge& InEdge = Graph->Edges.AddDefaulted_GetRef();
				InEdge.StableId = 8210000;
				InEdge.Source.NodeId = UpstreamNode;
				InEdge.Source.Port = UpstreamPort;
				InEdge.Target.NodeId = CenterId;
				InEdge.Target.Port = FName(TEXT("in"));
				for (int32 Index = 0; Index < FMath::Min(DrivenGroups.Num(), 4); ++Index)
				{
					AxleInputs.push_back(TPair<int64, FName>(
						CenterId, FName(*FString::Printf(TEXT("out%d"), Index))));
				}
			}
		}

		int64 NextAxleModuleId = NodeBase + 5000;
		for (int32 GroupIndex = 0; GroupIndex < DrivenGroups.Num(); ++GroupIndex)
		{
			FAxleGroup& Group = *DrivenGroups[GroupIndex];
			if ((GroupIndex < 0 || GroupIndex >= static_cast<int32>(AxleInputs.size()))) { continue; }
			const TPair<int64, FName>& Input = AxleInputs[GroupIndex];
			const FCirrovaAxleConfig& AxleConfig = Group.Config;
			const bool bUseDifferentialModule = AxleConfig.bUseDifferential && Component.bUseDifferential
				&& Group.WheelIndices.Num() >= 2;
			UClass* AxleModuleClass = bUseDifferentialModule ? DifferentialClass : AxleClass;
			UCirrovaModule* AxleModule = CreateBuiltInModule(Graph, AxleModuleClass);
			const int64 AxleNodeId = NextAxleModuleId++;
			if (bUseDifferentialModule)
			{
				if (UDifferentialPhysicsStrategy* Strategy = AxleModule
					? Cast<UDifferentialPhysicsStrategy>(AxleModule->GetPhysics()) : nullptr)
				{
					Strategy->DifferentialMaxTorque = AxleConfig.DifferentialMaxTorque;
					Strategy->AxleInertia = AxleConfig.AxleInertia;
					Strategy->LeftRightSplit = FMath::Clamp(AxleConfig.LeftRightSplit, 0.0f, 1.0f);
					Strategy->bSpeedRatioMode = AxleConfig.LsdMode == ECirrovaLsdMode::SpeedRatioMap;
					Strategy->LimitedSlipRatio = AxleConfig.LimitedSlipRatio;
				}
			}
			else
			{
				if (UAxlePhysicsStrategy* Strategy = AxleModule
					? Cast<UAxlePhysicsStrategy>(AxleModule->GetPhysics()) : nullptr)
				{
					Strategy->AxleInertia = AxleConfig.AxleInertia;
				}
			}
			if (!AxleModule) { continue; }
			FCirrovaGraphModule& AxleNode = Graph->Modules.AddDefaulted_GetRef();
			AxleNode.StableId = AxleNodeId;
			AxleNode.Module = AxleModule;
			FCirrovaGraphEdge& InEdge = Graph->Edges.AddDefaulted_GetRef();
			InEdge.StableId = 8300000 + GroupIndex * 16;
			InEdge.Source.NodeId = Input.Key;
			InEdge.Source.Port = Input.Value;
			InEdge.Target.NodeId = AxleNodeId;
			InEdge.Target.Port = FName(TEXT("in"));
			for (int32 WheelSlot = 0; WheelSlot < Group.WheelIndices.Num(); ++WheelSlot)
			{
				const int32 WheelIndex = Group.WheelIndices[WheelSlot];
				if (!WheelNodeIds.IsValidIndex(WheelIndex) || WheelSlot >= 2) { continue; }
				FCirrovaGraphEdge& OutEdge = Graph->Edges.AddDefaulted_GetRef();
				OutEdge.StableId = 8300000 + GroupIndex * 16 + 1 + WheelSlot;
				OutEdge.Source.NodeId = AxleNodeId;
				OutEdge.Source.Port = FName(*FString::Printf(TEXT("out%d"), WheelSlot));
				OutEdge.Target.NodeId = WheelNodeIds[WheelIndex];
				OutEdge.Target.Port = FName(TEXT("shaft"));
			}
		}
	}

	void AppendExtraModules(
		UCirrovaModuleGraph* Graph,
		const TArray<FCirrovaTestModuleConfig>& Configs
	)
	{
		if (!Graph || Configs.IsEmpty()) { return; }

		// 1) 保留配置中的正 StableId，仅非正项分配唯一正值。
		TSet<int64> ReservedIds;
		for (const FCirrovaTestModuleConfig& Config : Configs)
		{
			if (Config.StableId > 0) { ReservedIds.Add(Config.StableId); }
		}
		TSet<int64> UsedIds;
		int64 NextFallbackId = 1;
		TArray<int64> ResolvedIds;
		ResolvedIds.Reserve(Configs.Num());
		int64 MaxModuleId = 0;
		for (const FCirrovaTestModuleConfig& Config : Configs)
		{
			int64 Id = Config.StableId;
			if (Id <= 0)
			{
				while (ReservedIds.Contains(NextFallbackId) || UsedIds.Contains(NextFallbackId))
				{
					++NextFallbackId;
				}
				Id = NextFallbackId++;
				ReservedIds.Add(Id);
			}
			UsedIds.Add(Id);
			ResolvedIds.Add(Id);
			MaxModuleId = FMath::Max(MaxModuleId, Id);
		}

		TArray<UCirrovaModule*> InstancedModules;
		InstancedModules.Reserve(Configs.Num());
		for (int32 Index = 0; Index < Configs.Num(); ++Index)
		{
			const FCirrovaTestModuleConfig& Config = Configs[Index];
			UClass* ModuleClass = FCirrovaModuleClassCatalog::Get().FindClassByTypeId(Config.TypeId);
			UCirrovaModule* Module = nullptr;
			if (ModuleClass)
			{
				Module = CreateModuleInstance(Graph, ModuleClass);
				if (Module) { ApplyModuleParameters(*Module, Config.Parameters); }
			}
			InstancedModules.Add(Module);
			FCirrovaGraphModule& Node = Graph->Modules.AddDefaulted_GetRef();
			Node.StableId = ResolvedIds[Index];
			Node.bEnabled = Config.bEnabled;
			Node.LocalTransform = Config.LocalTransform;
			Node.Module = Module;
		}

		// 2) 控制源：命名通道按名称稳定映射；None 通道为每个模块创建独立源。
		constexpr int64 NamedSourceSpan = 500000;
		int64 SourceBase = FMath::Max<int64>(MaxModuleId + 1, 1000000);
		TSet<int64> UsedSourceIds;
		TSet<FString> UsedChannelNames;
		for (const FCirrovaTestModuleConfig& Config : Configs)
		{
			if (!Config.Channel.IsNone()) { UsedChannelNames.Add(Config.Channel.ToString()); }
		}
		TMap<FName, int64> NamedSourceIds;
		TArray<int64> ModuleSourceIds;
		TArray<FName> ModuleChannels;
		ModuleSourceIds.Reserve(Configs.Num());
		ModuleChannels.Reserve(Configs.Num());
		for (int32 Index = 0; Index < Configs.Num(); ++Index)
		{
			const FCirrovaTestModuleConfig& Config = Configs[Index];
			if (!Config.Channel.IsNone())
			{
				ModuleChannels.Add(Config.Channel);
				if (const int64* Existing = NamedSourceIds.Find(Config.Channel))
				{
					ModuleSourceIds.Add(*Existing);
					continue;
				}
				int64 SourceId = SourceBase + 1
					+ static_cast<int64>(HashChannelText(Config.Channel.ToString()) % NamedSourceSpan);
				while (UsedSourceIds.Contains(SourceId) || ReservedIds.Contains(SourceId))
				{
					SourceId = SourceBase + 1 + ((SourceId - SourceBase) % NamedSourceSpan);
				}
				UsedSourceIds.Add(SourceId);
				NamedSourceIds.Add(Config.Channel, SourceId);
				ModuleSourceIds.Add(SourceId);
				continue;
			}
			int64 SourceId = SourceBase + NamedSourceSpan + 1 + ResolvedIds[Index];
			while (UsedSourceIds.Contains(SourceId) || ReservedIds.Contains(SourceId)) { ++SourceId; }
			UsedSourceIds.Add(SourceId);
			ModuleSourceIds.Add(SourceId);
			FString ChannelText = FString::Printf(TEXT("Private%lld"), static_cast<long long>(ResolvedIds[Index]));
			while (UsedChannelNames.Contains(ChannelText)) { ChannelText += TEXT("_"); }
			UsedChannelNames.Add(ChannelText);
			ModuleChannels.Add(FName(*ChannelText));
		}

		TSet<int64> AddedSourceIds;
		for (int32 Index = 0; Index < Configs.Num(); ++Index)
		{
			const int64 SourceId = ModuleSourceIds[Index];
			if (AddedSourceIds.Contains(SourceId)) { continue; }
			AddedSourceIds.Add(SourceId);
			FCirrovaGraphSource& Source = Graph->Sources.AddDefaulted_GetRef();
			Source.StableId = SourceId;
			Source.Channel = ModuleChannels[Index];
		}

		// 3) 每个附加模块连到首个输入端口；边 ID 使用独立区间避免与默认载具边冲突。
		int64 NextEdgeId = 4000000;
		for (int32 Index = 0; Index < Configs.Num(); ++Index)
		{
			const UCirrovaModule* Module = InstancedModules[Index];
			if (!Module) { continue; }
			const FName InputPort = FirstSignalInputPort(*Module);
			if (InputPort.IsNone()) { continue; }
			FCirrovaGraphEdge& Edge = Graph->Edges.AddDefaulted_GetRef();
			Edge.StableId = NextEdgeId++;
			Edge.Source.NodeId = ModuleSourceIds[Index];
			Edge.Source.Port = FName(TEXT("Value"));
			Edge.Target.NodeId = ResolvedIds[Index];
			Edge.Target.Port = InputPort;
		}
	}

	void AppendSourceContractEntries(
		UCirrovaVehicleDefinition* Definition,
		const UCirrovaModuleGraph& Graph
	)
	{
		if (!Definition) { return; }
		for (const FCirrovaGraphSource& Source : Graph.Sources)
		{
			if (Source.Channel.IsNone()) { continue; }
			const bool bExists = Definition->InputContract.ContainsByPredicate(
				[&Source](const FCirrovaInputContractEntry& Entry) { return Entry.Name == Source.Channel; });
			if (bExists) { continue; }
			FCirrovaInputContractEntry Entry;
			Entry.Name = Source.Channel;
			Entry.Type = ECirrovaInputContractValueType::Float;
			Entry.MinValue = 0.0f;
			Entry.MaxValue = 1.0f;
			Entry.DefaultScalar = 0.0f;
			Entry.DefaultVector = FVector::ZeroVector;
			Entry.Semantics = FText::FromString(TEXT("模块图输入源通道"));
			Entry.Description = FText::FromString(TEXT("模块图输入源使用的标量通道。"));
			Definition->InputContract.Add(MoveTemp(Entry));
		}
	}
}

void FillDefaultTestPresetRoles(FCirrovaTestPresetConfig& Config)
{
	Config.RoleDeclarations.Reset();
	Config.RoleProviderBindings.Reset();
	static const TCHAR* FourWheelRoles[] = {
		TEXT("FrontLeft"), TEXT("FrontRight"), TEXT("RearLeft"), TEXT("RearRight")
	};
	const int32 WheelCount = Config.WheelConfigs.Num();
	for (int32 Index = 0; Index < WheelCount; ++Index)
	{
		const FName RoleName = WheelCount == 4
			? FName(FourWheelRoles[Index])
			: FName(*FString::Printf(TEXT("Wheel%d"), Index));
		FCirrovaRoleDeclaration& Declaration = Config.RoleDeclarations.AddDefaulted_GetRef();
		Declaration.RoleName = RoleName;
		Declaration.Type = ECirrovaRoleType::Wheel;
		FCirrovaRoleProviderBinding& Binding = Config.RoleProviderBindings.AddDefaulted_GetRef();
		Binding.RoleName = RoleName;
		Binding.ProviderKind = ECirrovaRoleProviderKind::Wheel;
		Binding.StableId = EffectiveWheelStableId(Config.WheelConfigs[Index], Index);
	}
}

UCirrovaModuleGraph* MakeDefaultVehicleGraph(
	UObject* Outer,
	const TArray<FCirrovaWheelConfig>& WheelConfigs,
	const TArray<FCirrovaAxleConfig>& Axles,
	const ECirrovaDriveLayout DriveLayout,
	const UCirrovaVehicleComponent& Component,
	const TArray<FCirrovaTestModuleConfig>* ExtraModules,
	const TArray<int64>* WheelNodeStableIds
)
{
	UObject* SafeOuter = IsValid(Outer) ? Outer : static_cast<UObject*>(GetTransientPackage());
	UCirrovaModuleGraph* Graph = NewObject<UCirrovaModuleGraph>(SafeOuter);
	if (!Graph) { return nullptr; }

	if (ExtraModules && ExtraModules->Num() > 0)
	{
		AppendExtraModules(Graph, *ExtraModules);
	}

	// 默认载具模块使用独立高位稳定 ID；若提供显式轮节点 ID 则按顺序覆盖。
	const int64 NodeBase = 5000000;
	const int32 ExistingModuleCount = Graph->Modules.Num();
	ApplyComponentDynamicsToGraph(Component, Graph, WheelConfigs, Axles, DriveLayout);

	// 若调用方提供显式轮节点稳定 ID，则重映射车轮模块 ID 及其所有关联边。
	if (WheelNodeStableIds && WheelNodeStableIds->Num() == WheelConfigs.Num())
	{
		TMap<int64, int64> Remap;
		for (int32 Index = 0; Index < WheelConfigs.Num(); ++Index)
		{
			Remap.Add(NodeBase + 1000 + Index, (*WheelNodeStableIds)[Index]);
		}
		for (int32 ModuleIndex = ExistingModuleCount; ModuleIndex < Graph->Modules.Num(); ++ModuleIndex)
		{
			FCirrovaGraphModule& Node = Graph->Modules[ModuleIndex];
			if (const int64* NewId = Remap.Find(Node.StableId))
			{
				Node.StableId = *NewId;
			}
		}
		for (FCirrovaGraphEdge& Edge : Graph->Edges)
		{
			if (const int64* NewSource = Remap.Find(Edge.Source.NodeId)) { Edge.Source.NodeId = *NewSource; }
			if (const int64* NewTarget = Remap.Find(Edge.Target.NodeId)) { Edge.Target.NodeId = *NewTarget; }
		}
	}

	return Graph;
}

UCirrovaModuleGraph* MakeModuleGraphFromConfigs(const TArray<FCirrovaTestModuleConfig>& Configs)
{
	UCirrovaModuleGraph* Graph = NewObject<UCirrovaModuleGraph>(GetTransientPackage());
	if (Graph) { AppendExtraModules(Graph, Configs); }
	return Graph;
}

bool ApplyTestPresetWithModuleGraph(
	UCirrovaVehicleComponent& Component,
	const TArray<FCirrovaWheelConfig>& WheelConfigs,
	const TArray<FCirrovaAxleConfig>& Axles,
	const ECirrovaDriveLayout DriveLayout,
	const TArray<FCirrovaRoleDeclaration>& RoleDeclarations,
	const TArray<FCirrovaRoleProviderBinding>& RoleProviderBindings,
	FString* OutError
)
{
	if (OutError) { OutError->Reset(); }
	Component.SetTestPresetConfiguration(
		WheelConfigs, Axles, DriveLayout, RoleDeclarations, RoleProviderBindings);
	TStrongObjectPtr<UCirrovaModuleGraph> Graph(MakeDefaultVehicleGraph(
		GetTransientPackage(),
		WheelConfigs,
		Axles,
		DriveLayout,
		Component,
		nullptr));
	FString Error;
	if (!Graph.IsValid() || !Component.TrySetModuleGraph(Graph.Get(), Error))
	{
		if (OutError) { *OutError = Error.IsEmpty() ? FString(TEXT("无法构建测试模块图")) : Error; }
		return false;
	}
	if (!Component.TryRebuildTopology(Error))
	{
		if (OutError) { *OutError = Error; }
		return false;
	}
	return true;
}

UCirrovaVehicleDefinition* CreateTestVehicleDefinition(
	UObject* Outer,
	const TArray<FCirrovaWheelConfig>& WheelConfigs,
	const TArray<FCirrovaAxleConfig>& Axles,
	const ECirrovaDriveLayout DriveLayout,
	const UCirrovaVehicleComponent& Component,
	const TArray<FCirrovaTestModuleConfig>* ExtraModules,
	const TArray<int64>* WheelNodeStableIds
)
{
	UObject* SafeOuter = IsValid(Outer) ? Outer : static_cast<UObject*>(GetTransientPackage());
	UCirrovaVehicleDefinition* Definition = NewObject<UCirrovaVehicleDefinition>(SafeOuter);
	if (!Definition) { return nullptr; }
	Definition->InputContract = CirrovaInputContract::BuildDefaultContract();
	UCirrovaModuleGraph* Graph = MakeDefaultVehicleGraph(
		Definition,
		WheelConfigs,
		Axles,
		DriveLayout,
		Component,
		ExtraModules,
		WheelNodeStableIds);
	if (!Graph) { return nullptr; }
	Definition->ModuleGraph = Graph;
	AppendSourceContractEntries(Definition, *Graph);
	return Definition;
}

float UCirrovaTestClusterUnionComponent::GetMass() const
{
	if (ReportedMassKg > 0.0f) { return ReportedMassKg; }
	return Super::GetMass();
}

float UCirrovaTestClusterUnionComponent::GetPhysicsObjectMassKg() const
{
	if (!HasValidPhysicsState() || GetPhysicsObjectById(0) == nullptr) { return 0.0f; }
	const float PhysicsMass = Super::GetMass();
	return FMath::IsFinite(PhysicsMass) ? PhysicsMass : 0.0f;
}

ACirrovaTestVehicle::ACirrovaTestVehicle()
{
	PrimaryActorTick.bCanEverTick = false;

	Chassis = CreateDefaultSubobject<UBoxComponent>(TEXT("Chassis"));
	SetRootComponent(Chassis);
	Chassis->SetBoxExtent(FVector(200.0f, 100.0f, 50.0f));
	Chassis->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
	Chassis->SetCollisionObjectType(ECC_Vehicle);
	Chassis->SetCollisionResponseToAllChannels(ECR_Block);
	Chassis->SetGenerateOverlapEvents(false);
	Chassis->SetCanEverAffectNavigation(false);
	Chassis->SetLinearDamping(0.0f);
	Chassis->SetAngularDamping(0.0f);

	Vehicle = CreateDefaultSubobject<UCirrovaVehicleComponent>(TEXT("CirrovaVehicle"));
	Vehicle->bLogTelemetryPeriodically = false;
	Vehicle->bDrawDebug = false;
}

void ACirrovaTestVehicle::PostInitializeComponents()
{
	Super::PostInitializeComponents();

	if (UsesClusterUnionRoot())
	{
		Chassis->SetBoxExtent(ChassisExtentCm);
		Chassis->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Chassis->SetSimulatePhysics(false);
		AddClusterBoxesToCluster();
	}
	else
	{
		Chassis->SetBoxExtent(ChassisExtentCm);
		Chassis->BodyInstance.SleepFamily = ESleepFamily::Custom;
		Chassis->BodyInstance.CustomSleepThresholdMultiplier = 0.0f;
		Chassis->SetSimulatePhysics(true);
		Chassis->SetMassOverrideInKg(NAME_None, FMath::Max(ChassisMassKg, 1.0f), true);
		Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
		Chassis->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
	}

	FCirrovaTestPresetConfig Config;
	if (WheelConfigs.Num() > 0)
	{
		Config.WheelConfigs = WheelConfigs;
	}
	else
	{
		const FVector DefaultLocations[] = {
			FVector(140.0f, -80.0f, 0.0f),
			FVector(140.0f, 80.0f, 0.0f),
			FVector(-140.0f, -80.0f, 0.0f),
			FVector(-140.0f, 80.0f, 0.0f)
		};
		Config.WheelConfigs.SetNum(UE_ARRAY_COUNT(DefaultLocations));
		for (int32 Index = 0; Index < Config.WheelConfigs.Num(); ++Index)
		{
			Config.WheelConfigs[Index].StableId = Index;
			Config.WheelConfigs[Index].MountLocation = DefaultLocations[Index];
			Config.WheelConfigs[Index].bSteerable = Index < 2;
		}
	}
	Config.Axles = Axles;
	Config.DriveLayout = DriveLayout;
	ApplyWheelSuspensionPresets(Config, bUseBaselineSuspension, bUseProgressiveSuspension);
	FillDefaultTestPresetRoles(Config);
	if (CustomizeDefinition)
	{
		CustomizeDefinition(Config);
	}
	FillDefaultMountBindings(Config, *Vehicle);

	Vehicle->WheelProbeMode = ProbeMode;
	Vehicle->bUseNativeSuspension = bUseNativeSuspension;
	Vehicle->bAllowPhysicsSleep = bAllowPhysicsSleep;
	Vehicle->TireRelaxationLength = TireRelaxationLength;
	Vehicle->TireLateralFrictionScale = TireLateralFrictionScale;
	Vehicle->TireStaticFrictionScale = TireStaticFrictionScale;
	Vehicle->bEnableAerodynamics = bEnableAerodynamics;
	Vehicle->FrontBrakeTorqueScale = FrontBrakeTorqueScale;
	Vehicle->RearBrakeTorqueScale = RearBrakeTorqueScale;
	Vehicle->bEnableABS = bEnableABS;
	if (DifferentialMaxTorqueOverride >= 0.0f)
	{
		Vehicle->FrontDifferentialMaxTorque = DifferentialMaxTorqueOverride;
		Vehicle->RearDifferentialMaxTorque = DifferentialMaxTorqueOverride;
	}
	if (MaxBrakeTorqueOverride >= 0.0f) { Vehicle->MaxBrakeTorque = MaxBrakeTorqueOverride; }
	Vehicle->bForceSuspensionFallback = bForceSuspensionFallback;
	Vehicle->MaxPitchRollAngle = MaxPitchRollAngle;
	Vehicle->SteeringType = SteeringType;
	Vehicle->SteeringRateLimit = SteeringRateLimit;
	Vehicle->MaxHandbrakeTorque = MaxHandbrakeTorque;
	Vehicle->bUseEngineBrakingCurve = bUseEngineBrakingCurve;
	Vehicle->bEnableTorqueVectoring = bEnableTorqueVectoring;
	Vehicle->TorqueVectoringStrength = TorqueVectoringStrength;
	Vehicle->ActiveProbeInterval = ActiveProbeInterval;
	Vehicle->InactiveProbeInterval = InactiveProbeInterval;
	Vehicle->PredictionMaxAgeSteps = PredictionMaxAgeSteps;
	Vehicle->MaxSlopeAngleDeg = MaxSlopeAngleDeg;
	Vehicle->CylinderConvexRadiusFraction = CylinderConvexRadiusFraction;
	Vehicle->CylinderConvexSides = CylinderConvexSides;
	Vehicle->bOverrideGravity = bOverrideGravity;
	Vehicle->GravityOverrideMps2 = GravityOverrideMps2;
	Vehicle->bTrackedVehicle = bTrackedVehicle;
	Vehicle->Tracks = Tracks;
	Vehicle->LeanAssist = LeanAssist;

	if (CustomizeComponent && Vehicle)
	{
		CustomizeComponent(*Vehicle);
	}

	if (Vehicle->VehicleDefinition == nullptr && !Vehicle->HasActiveVehicleDefinition())
	{
		FinalWheelConfigs = Config.WheelConfigs;
		FinalAxles = Config.Axles;
		FinalDriveLayout = Config.DriveLayout;
		FinalRoleDeclarations = Config.RoleDeclarations;
		FinalRoleProviderBindings = Config.RoleProviderBindings;

		BootstrapDefinition = CreateTestVehicleDefinition(
			this,
			FinalWheelConfigs,
			FinalAxles,
			FinalDriveLayout,
			*Vehicle,
			Modules.Num() > 0 ? &Modules : nullptr);
		if (BootstrapDefinition)
		{
			Vehicle->VehicleDefinition = BootstrapDefinition;
			bUseBootstrapPreset = true;
		}
	}
}

void ACirrovaTestVehicle::BeginPlay()
{
	Super::BeginPlay();
	if (!Vehicle || !BootstrapDefinition || !bUseBootstrapPreset)
	{
		return;
	}

	FString Error;
	Vehicle->SetTestPresetConfiguration(
		FinalWheelConfigs,
		FinalAxles,
		FinalDriveLayout,
		FinalRoleDeclarations,
		FinalRoleProviderBindings
	);
	if (BootstrapDefinition->ModuleGraph)
	{
		if (!Vehicle->TrySetModuleGraph(BootstrapDefinition->ModuleGraph, Error))
		{
			UE_LOG(LogCirrova, Warning, TEXT("CirrovaTestVehicle: 测试模块图提交失败：%s"), *Error);
			return;
		}
	}
	if (!Vehicle->TryRebuildTopology(Error))
	{
		UE_LOG(LogCirrova, Warning, TEXT("CirrovaTestVehicle: 测试拓扑重建失败：%s"), *Error);
	}
}

UCirrovaModuleGraph* ACirrovaTestVehicle::BuildModuleGraph(
	const TArray<FCirrovaTestModuleConfig>& ExtraModules
) const
{
	if (!Vehicle) { return nullptr; }
	const TArray<FCirrovaWheelConfig>& Wheels = FinalWheelConfigs.Num() > 0
		? FinalWheelConfigs : WheelConfigs;
	const TArray<FCirrovaAxleConfig>& UsedAxles = FinalAxles.Num() > 0 ? FinalAxles : Axles;
	const ECirrovaDriveLayout UsedLayout = FinalWheelConfigs.Num() > 0 ? FinalDriveLayout : DriveLayout;
	return MakeDefaultVehicleGraph(
		GetTransientPackage(),
		Wheels,
		UsedAxles,
		UsedLayout,
		*Vehicle,
		&ExtraModules);
}

void ACirrovaTestVehicle::Configure(const FCirrovaTestVehicleSetup& InSetup)
{
	ChassisExtentCm = InSetup.ChassisExtentCm;
	ChassisMassKg = InSetup.ChassisMassKg;
	DriveLayout = InSetup.DriveLayout;
	WheelConfigs = InSetup.WheelConfigs;
	Axles = InSetup.Axles;
	ProbeMode = InSetup.ProbeMode;
	bUseNativeSuspension = InSetup.bUseNativeSuspension;
	TireRelaxationLength = InSetup.TireRelaxationLength;
	TireLateralFrictionScale = InSetup.TireLateralFrictionScale;
	TireStaticFrictionScale = InSetup.TireStaticFrictionScale;
	bEnableAerodynamics = InSetup.bEnableAerodynamics;
	bUseBaselineSuspension = InSetup.bUseBaselineSuspension;
	bUseProgressiveSuspension = InSetup.bUseProgressiveSuspension;
	FrontBrakeTorqueScale = InSetup.FrontBrakeTorqueScale;
	RearBrakeTorqueScale = InSetup.RearBrakeTorqueScale;
	bEnableABS = InSetup.bEnableABS;
	DifferentialMaxTorqueOverride = InSetup.DifferentialMaxTorqueOverride;
	MaxBrakeTorqueOverride = InSetup.MaxBrakeTorqueOverride;
	bForceSuspensionFallback = InSetup.bForceSuspensionFallback;
	MaxPitchRollAngle = InSetup.MaxPitchRollAngle;
	SteeringType = InSetup.SteeringType;
	SteeringRateLimit = InSetup.SteeringRateLimit;
	MaxHandbrakeTorque = InSetup.MaxHandbrakeTorque;
	bUseEngineBrakingCurve = InSetup.bUseEngineBrakingCurve;
	bEnableTorqueVectoring = InSetup.bEnableTorqueVectoring;
	TorqueVectoringStrength = InSetup.TorqueVectoringStrength;
	bUseClusterUnionRoot = InSetup.bUseClusterUnionRoot;
	Modules = InSetup.Modules;
	ActiveProbeInterval = InSetup.ActiveProbeInterval;
	InactiveProbeInterval = InSetup.InactiveProbeInterval;
	PredictionMaxAgeSteps = InSetup.PredictionMaxAgeSteps;
	MaxSlopeAngleDeg = InSetup.MaxSlopeAngleDeg;
	CylinderConvexRadiusFraction = InSetup.CylinderConvexRadiusFraction;
	CylinderConvexSides = InSetup.CylinderConvexSides;
	bOverrideGravity = InSetup.bOverrideGravity;
	GravityOverrideMps2 = InSetup.GravityOverrideMps2;
	bAllowPhysicsSleep = InSetup.bAllowPhysicsSleep;
	bTrackedVehicle = InSetup.bTrackedVehicle;
	Tracks = InSetup.Tracks;
	LeanAssist = InSetup.LeanAssist;
	CustomizeDefinition = InSetup.CustomizeDefinition;
	CustomizeComponent = InSetup.CustomizeComponent;

	if (bUseClusterUnionRoot)
	{
		CreateClusterUnionComponents();
	}
}

void ACirrovaTestVehicle::CreateClusterUnionComponents()
{
	if (ClusterRoot) { return; }

	const FTransform VehicleTransform = Chassis ? Chassis->GetComponentTransform() : GetActorTransform();

	ClusterRoot = NewObject<UCirrovaTestClusterUnionComponent>(this, TEXT("ClusterRoot"));
	ClusterRoot->SetMobility(EComponentMobility::Movable);
	ClusterRoot->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
	ClusterRoot->SetCollisionObjectType(ECC_Vehicle);
	ClusterRoot->SetCollisionResponseToAllChannels(ECR_Block);
	ClusterRoot->SetGenerateOverlapEvents(false);
	ClusterRoot->SetCanEverAffectNavigation(false);
	ClusterRoot->BodyInstance.LinearDamping = 0.0f;
	ClusterRoot->BodyInstance.AngularDamping = 0.0f;
	ClusterRoot->BodyInstance.SleepFamily = ESleepFamily::Custom;
	ClusterRoot->BodyInstance.CustomSleepThresholdMultiplier = 0.0f;
	ClusterRoot->SetReportedMassKg(FMath::Max(ChassisMassKg, 1.0f));
	SetRootComponent(ClusterRoot);
	ClusterRoot->SetWorldTransform(VehicleTransform, false, nullptr, ETeleportType::ResetPhysics);
	ClusterRoot->RegisterComponent();

	if (Chassis)
	{
		Chassis->AttachToComponent(ClusterRoot, FAttachmentTransformRules::KeepWorldTransform);
		Chassis->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Chassis->SetGenerateOverlapEvents(false);
		Chassis->SetSimulatePhysics(false);
		Chassis->SetVisibility(false);
	}

	const float HalfX = FMath::Max(ChassisExtentCm.X, 2.0f) * 0.5f;
	const FVector BoxExtent(HalfX, ChassisExtentCm.Y, ChassisExtentCm.Z);
	const float BoxMassKg = FMath::Max(ChassisMassKg, 1.0f) * 0.5f;

	auto AddBox = [this, BoxExtent, BoxMassKg](const FName Name, const FVector& LocalLocation)
	{
		UBoxComponent* Box = NewObject<UBoxComponent>(this, Name);
		Box->SetMobility(EComponentMobility::Movable);
		if (Chassis)
		{
			const FTransform VehicleTM = Chassis->GetComponentTransform();
			Box->SetWorldTransform(
				FTransform(VehicleTM.GetRotation(), VehicleTM.TransformPosition(LocalLocation)),
				false,
				nullptr,
				ETeleportType::ResetPhysics
			);
		}
		Box->SetBoxExtent(BoxExtent);
		Box->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
		Box->SetCollisionObjectType(ECC_Vehicle);
		Box->SetCollisionResponseToAllChannels(ECR_Block);
		Box->SetGenerateOverlapEvents(false);
		Box->SetCanEverAffectNavigation(false);
		Box->BodyInstance.LinearDamping = 0.0f;
		Box->BodyInstance.AngularDamping = 0.0f;
		Box->BodyInstance.SleepFamily = ESleepFamily::Custom;
		Box->BodyInstance.CustomSleepThresholdMultiplier = 0.0f;
		Box->BodyInstance.SetMassOverride(BoxMassKg, true);
		Box->SetSimulatePhysics(true);
		Box->RegisterComponent();
		ClusterBoxes.Add(Box);
		ClusterBoxLocalLocations.Add(LocalLocation);
		ClusterBoxExtents.Add(BoxExtent);
		ClusterBoxMasses.Add(BoxMassKg);
	};

	AddBox(TEXT("ClusterBoxFront"), FVector(HalfX, 0.0f, 0.0f));
	AddBox(TEXT("ClusterBoxRear"), FVector(-HalfX, 0.0f, 0.0f));
}

void ACirrovaTestVehicle::AddClusterBoxesToCluster()
{
	if (!ClusterRoot) { return; }

	const FTransform RootTM = ClusterRoot->GetComponentTransform();
	for (int32 Index = 0; Index < ClusterBoxes.Num(); ++Index)
	{
		UBoxComponent* Box = ClusterBoxes[Index];
		if (!Box || !ClusterBoxLocalLocations.IsValidIndex(Index)
			|| !ClusterBoxExtents.IsValidIndex(Index) || !ClusterBoxMasses.IsValidIndex(Index))
		{
			continue;
		}
		Box->SetBoxExtent(ClusterBoxExtents[Index]);
		const FTransform BoxTM(RootTM.GetRotation(), RootTM.TransformPosition(ClusterBoxLocalLocations[Index]));
		Box->SetWorldTransform(BoxTM, false, nullptr, ETeleportType::ResetPhysics);
		if (!Box->IsSimulatingPhysics()) { Box->SetSimulatePhysics(true); }
		Box->SetMassOverrideInKg(NAME_None, ClusterBoxMasses[Index], true);
		if (FBodyInstance* BoxBody = Box->GetBodyInstance())
		{
			BoxBody->SetBodyTransform(BoxTM, ETeleportType::ResetPhysics, false);
		}
		Box->SetPhysicsLinearVelocity(FVector::ZeroVector);
		Box->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
	}
	for (UBoxComponent* Box : ClusterBoxes)
	{
		if (!Box) { continue; }
		FCirrovaPhysicsAdapter::SetPrimitivePhysicsObjectBodyIndex(Box, 0);
		ClusterRoot->AddComponentToCluster(Box, {0}, true);
	}

	ClusterRoot->SetReportedMassKg(FMath::Max(ChassisMassKg, 1.0f));
	ClusterRoot->BodyInstance.SleepFamily = ESleepFamily::Custom;
	ClusterRoot->BodyInstance.CustomSleepThresholdMultiplier = 0.0f;
	ClusterRoot->SetSimulatePhysics(true);
	ClusterRoot->SetPhysicsLinearVelocity(FVector::ZeroVector);
	ClusterRoot->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
	ClusterRoot->WakeAllRigidBodies();
}

void ACirrovaTestVehicle::RecreateClusterUnionPhysics()
{
	if (!UsesClusterUnionRoot()) { return; }

	if (Vehicle) { Vehicle->OnDestroyPhysicsState(); }
	ClusterRoot->RecreatePhysicsState();
	AddClusterBoxesToCluster();
	if (Vehicle) { Vehicle->OnCreatePhysicsState(); }
}

UPrimitiveComponent* ACirrovaTestVehicle::GetChassis() const
{
	return UsesClusterUnionRoot()
		? static_cast<UPrimitiveComponent*>(ClusterRoot.Get())
		: Chassis.Get();
}

void ACirrovaTestVehicle::SetInputs(
	const float Throttle,
	const float Steering,
	const float Brake,
	const int32 Gear
) const
{
	if (!Vehicle) { return; }

	Vehicle->SetThrottle(FMath::Clamp(Throttle, 0.0f, 1.0f));
	Vehicle->SetSteering(FMath::Clamp(Steering, -1.0f, 1.0f));
	Vehicle->SetBrake(FMath::Clamp(Brake, 0.0f, 1.0f));
	Vehicle->SetGear(FMath::Max(Gear, 0));
}

void ACirrovaTestVehicle::SetHandbrake(const float Value) const
{
	if (Vehicle) { Vehicle->SetHandbrake(FMath::Clamp(Value, 0.0f, 1.0f)); }
}

void ACirrovaTestVehicle::ZeroMotion() const
{
	UPrimitiveComponent* Root = GetChassis();
	if (!Root) { return; }

	Root->SetPhysicsLinearVelocity(FVector::ZeroVector);
	Root->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
}

void ACirrovaTestVehicle::SetHorizontalVelocity(const FVector& Velocity) const
{
	UPrimitiveComponent* Root = GetChassis();
	if (!Root) { return; }

	Root->SetPhysicsLinearVelocity(FVector(Velocity.X, Velocity.Y, 0.0f));
	Root->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
}

void ACirrovaTestVehicle::KeepAwake() const
{
	UPrimitiveComponent* Root = GetChassis();
	if (Root) { Root->WakeAllRigidBodies(); }
}

float ACirrovaTestVehicle::GetChassisMass() const
{
	const UPrimitiveComponent* Root = GetChassis();
	return Root ? Root->GetMass() : 0.0f;
}

float ACirrovaTestVehicle::GetBodyMass() const
{
	const UPrimitiveComponent* Root = GetChassis();
	if (!Root) { return 0.0f; }
	if (UsesClusterUnionRoot()) { return Root->GetMass(); }

	const FBodyInstance* BodyInstance = Root->GetBodyInstance();
	return BodyInstance ? BodyInstance->GetBodyMass() : 0.0f;
}
