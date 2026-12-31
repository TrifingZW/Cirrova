#include "CirrovaTestVehicle.h"

#include "CirrovaModuleRegistry.h"
#include "CirrovaPhysicsAdapter.h"
#include "CirrovaVehicleDefinition.h"
#include "Components/BoxComponent.h"
#include "PhysicsEngine/BodyInstance.h"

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
		// 由旧夹具字段迁移：基线/渐进悬挂统一修改预设内轮配置。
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

FCirrovaModuleGraphDocument MakeModuleGraphFromConfigs(
	const TArray<FCirrovaTestModuleConfig>& Configs,
	const int64 AssemblyId
)
{
	FCirrovaModuleGraphDocument Document;
	Document.AssemblyId = AssemblyId;

	// 1) 保留配置中的正 StableId（含重复项，由图校验拒绝）；仅非正项分配唯一正值。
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

	// 2) 写入模块定义。
	Document.Modules.Reserve(Configs.Num());
	for (int32 Index = 0; Index < Configs.Num(); ++Index)
	{
		const FCirrovaTestModuleConfig& Config = Configs[Index];
		FCirrovaGraphModule& Module = Document.Modules.AddDefaulted_GetRef();
		Module.StableId = ResolvedIds[Index];
		Module.TypeId = Config.TypeId;
		Module.bEnabled = Config.bEnabled;
		Module.LocalTransform = Config.LocalTransform;
		Module.Parameters = Config.Parameters;
	}

	// 3) 控制源：命名通道按名称稳定映射；None 通道为每个模块创建独立源。
	constexpr int64 NamedSourceSpan = 500000;
	const int64 SourceBase = FMath::Max<int64>(MaxModuleId + 1, 1000000);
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
			while (UsedSourceIds.Contains(SourceId))
			{
				SourceId = SourceBase + 1 + ((SourceId - SourceBase) % NamedSourceSpan);
			}
			UsedSourceIds.Add(SourceId);
			NamedSourceIds.Add(Config.Channel, SourceId);
			ModuleSourceIds.Add(SourceId);
			continue;
		}

		int64 SourceId = SourceBase + NamedSourceSpan + 1 + ResolvedIds[Index];
		while (UsedSourceIds.Contains(SourceId)) { ++SourceId; }
		UsedSourceIds.Add(SourceId);
		ModuleSourceIds.Add(SourceId);
		FString ChannelText = FString::Printf(TEXT("Private%lld"), static_cast<long long>(ResolvedIds[Index]));
		while (UsedChannelNames.Contains(ChannelText))
		{
			ChannelText += TEXT("_");
		}
		UsedChannelNames.Add(ChannelText);
		ModuleChannels.Add(FName(*ChannelText));
	}

	TSet<int64> AddedSourceIds;
	for (int32 Index = 0; Index < Configs.Num(); ++Index)
	{
		const int64 SourceId = ModuleSourceIds[Index];
		if (AddedSourceIds.Contains(SourceId)) { continue; }
		AddedSourceIds.Add(SourceId);
		FCirrovaGraphSource& Source = Document.Sources.AddDefaulted_GetRef();
		Source.StableId = SourceId;
		Source.Channel = ModuleChannels[Index];
	}

	// 4) 每个模块连到首个标量输入端口。
	const FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
	int64 NextEdgeId = 1;
	for (int32 Index = 0; Index < Configs.Num(); ++Index)
	{
		FCirrovaModuleTypeDescriptor Descriptor;
		if (!Registry.GetDescriptor(Configs[Index].TypeId, Descriptor)) { continue; }
		const FCirrovaPortSchema* InputPort = Descriptor.Ports.FindByPredicate(
			[](const FCirrovaPortSchema& Port)
			{
				return Port.Domain == CirrovaContainer::EDomain::SignalScalar
					&& (Port.Direction == CirrovaContainer::EDirection::Input
						|| Port.Direction == CirrovaContainer::EDirection::Bidirectional);
			}
		);
		if (!InputPort)
		{
			InputPort = Descriptor.Ports.FindByPredicate(
				[](const FCirrovaPortSchema& Port)
				{
					return Port.Direction == CirrovaContainer::EDirection::Input
						|| Port.Direction == CirrovaContainer::EDirection::Bidirectional;
				}
			);
		}
		if (!InputPort) { continue; }
		FCirrovaGraphEdge& Edge = Document.Edges.AddDefaulted_GetRef();
		Edge.StableId = NextEdgeId++;
		Edge.Source.NodeId = ModuleSourceIds[Index];
		Edge.Source.Port = CirrovaModuleGraph::SourcePort;
		Edge.Target.NodeId = ResolvedIds[Index];
		Edge.Target.Port = InputPort->Name;
	}
	return Document;
}

float UCirrovaTestClusterUnionComponent::GetMass() const
{
	// BeginPlay 阶段粒子尚未同步（引擎默认报告 1 kg），统一返回夹具装配质量。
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
		// Cluster Union 模式：原盒形底盘仅作无碰撞占位，复合子盒体加入集群根。
		Chassis->SetBoxExtent(ChassisExtentCm);
		Chassis->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Chassis->SetSimulatePhysics(false);
		AddClusterBoxesToCluster();
	}
	else
	{
		Chassis->SetBoxExtent(ChassisExtentCm);
		// 测试载具禁用休眠：休眠会跳过约束求解，静态斜坡与气动载荷会读到零轮胎力。
		Chassis->BodyInstance.SleepFamily = ESleepFamily::Custom;
		Chassis->BodyInstance.CustomSleepThresholdMultiplier = 0.0f;
		Chassis->SetSimulatePhysics(true);
		Chassis->SetMassOverrideInKg(NAME_None, FMath::Max(ChassisMassKg, 1.0f), true);
		Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
		Chassis->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
	}

	// 1) 构造测试预设配置；物理回归夹具不创建定义资产。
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

	// 2) 写入非定义组件字段；预设配置在自定义回调后写入组件。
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

	// 3) 写入测试预设配置；必须晚于自定义组件回调。
	// 回调已指定定义资产时保留定义路径，不覆盖为预设配置。
	if (Vehicle->VehicleDefinition == nullptr && !Vehicle->HasActiveVehicleDefinition())
	{
		Vehicle->SetTestPresetConfiguration(
			Config.WheelConfigs,
			Config.Axles,
			Config.DriveLayout,
			Config.RoleDeclarations,
			Config.RoleProviderBindings
		);
	}
}

void ACirrovaTestVehicle::BeginPlay()
{
	Super::BeginPlay();
	if (Vehicle && Modules.Num() > 0)
	{
		FString Error;
		if (!Vehicle->TrySetModuleGraph(MakeModuleGraphFromConfigs(Modules), Error))
		{
			UE_LOG(LogTemp, Warning, TEXT("CirrovaTestVehicle: 测试模块图提交失败：%s"), *Error);
		}
	}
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

	// SpawnActorDeferred 已提前注册默认组件；新增组件必须显式注册后才有物理状态。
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

	// 原盒形底盘退化为无碰撞占位，跟随集群根运动。
	if (Chassis)
	{
		Chassis->AttachToComponent(ClusterRoot, FAttachmentTransformRules::KeepWorldTransform);
		Chassis->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Chassis->SetGenerateOverlapEvents(false);
		Chassis->SetSimulatePhysics(false);
		Chassis->SetVisibility(false);
	}

	// 复合底盘：前后两个盒体沿 X 轴拼接，外包络与质量与原单盒底盘一致。
	const float HalfX = FMath::Max(ChassisExtentCm.X, 2.0f) * 0.5f;
	const FVector BoxExtent(HalfX, ChassisExtentCm.Y, ChassisExtentCm.Z);
	const float BoxMassKg = FMath::Max(ChassisMassKg, 1.0f) * 0.5f;

	auto AddBox = [this, BoxExtent, BoxMassKg](const FName Name, const FVector& LocalLocation)
	{
		UBoxComponent* Box = NewObject<UBoxComponent>(this, Name);
		Box->SetMobility(EComponentMobility::Movable);
		// 运行时物理模拟组件不允许挂接在其它组件下（引擎会强制解绑）；子件世界位姿由集群同步驱动。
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
		// 已模拟的组件再次 SetSimulatePhysics(true) 会解绑附件；保持初始模拟设置即可。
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
		// 单粒子物理对象的 BodyIndex 默认为 INDEX_NONE；AddComponentToCluster 按该索引归档子件。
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

	// 先释放载具组件的旧约束与调度器注册，再重建集群根物理状态（新粒子身份），
	// 重新加入子盒体后重建组件物理状态以把悬挂/轮胎约束重绑到新粒子。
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
