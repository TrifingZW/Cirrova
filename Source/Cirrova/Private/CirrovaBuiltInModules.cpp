#include "CirrovaBuiltInModules.h"

#include "CirrovaBuiltInExecutors.h"
#include "CirrovaModuleInternal.h"
#include "CirrovaPhysicsStrategy.h"
#include "CirrovaSimulationKernels.h"

#include <memory>

namespace
{
	using ECirrovaDomain = CirrovaSimulation::EDomain;
	using ECirrovaDirection = CirrovaSimulation::EDirection;

	FCirrovaModulePortDecl MakePort(
		const TCHAR* Name,
		const ECirrovaDomain Domain,
		const ECirrovaDirection Direction,
		const int32 MaxConnections = 1
	)
	{
		FCirrovaModulePortDecl Port;
		Port.Name = FName(Name);
		Port.Domain = Domain;
		Port.Direction = Direction;
		Port.MaxConnections = MaxConnections;
		return Port;
	}

	FCirrovaModuleRoleSlotDecl MakeRoleSlot(
		const TCHAR* SlotName,
		const ECirrovaRoleType RoleType,
		const TCHAR* DisplayName,
		const TCHAR* Description,
		const TArray<FName>& FieldKeys = TArray<FName>()
	)
	{
		FCirrovaModuleRoleSlotDecl Slot;
		Slot.SlotName = FName(SlotName);
		Slot.RoleType = RoleType;
		Slot.DisplayName = FText::FromString(DisplayName);
		Slot.Description = FText::FromString(Description);
		Slot.FieldKeys = FieldKeys;
		return Slot;
	}

	FCirrovaModuleOutputDecl MakeOutput(
		const TCHAR* Key,
		const ECirrovaSamplePhase Phase,
		const ECirrovaOutputUnit Unit,
		const bool bContinuous,
		const bool bRequiresConnection,
		const TCHAR* Semantics
	)
	{
		FCirrovaModuleOutputDecl Output;
		Output.Key = FName(Key);
		Output.Phase = Phase;
		Output.Unit = Unit;
		Output.bContinuous = bContinuous;
		Output.bRequiresConnection = bRequiresConnection;
		Output.Semantics = Semantics;
		return Output;
	}

	void AddModuleRoleSlot(UCirrovaModule& Module)
	{
		FCirrovaModuleRoleSlotDecl Slot = MakeRoleSlot(
			TEXT("Module"),
			ECirrovaRoleType::Module,
			TEXT("模块"),
			TEXT("模块角色，字段键为模块公开输出。"));
		for (const FCirrovaModuleOutputDecl& Output : Module.Outputs)
		{
			Slot.FieldKeys.Add(Output.Key);
		}
		Module.RoleSlots.Add(MoveTemp(Slot));
	}

	void AddChainOutputs(UCirrovaModule& Module, const int32 Count)
	{
		for (int32 Index = 0; Index < Count; ++Index)
		{
			const FString Name = FString::Printf(TEXT("out%d"), Index);
			Module.Ports.Add(MakePort(*Name, ECirrovaDomain::Rotational1D, ECirrovaDirection::Output));
		}
	}

	void AddSignalOutputs(UCirrovaModule& Module, const int32 Count)
	{
		for (int32 Index = 0; Index < Count; ++Index)
		{
			const FString Name = FString::Printf(TEXT("out%d"), Index);
			Module.Ports.Add(MakePort(*Name, ECirrovaDomain::SignalScalar, ECirrovaDirection::Output));
		}
	}

	void AddTriggerPort(UCirrovaModule& Module)
	{
		Module.Ports.Add(MakePort(TEXT("trigger"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Input));
	}
}

void UChassisPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FChassisKernel>();
}

void USuspensionPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FSuspensionKernel>(
		SuspensionStiffness,
		SuspensionDamping,
		SuspensionRestLength,
		SuspensionMinLength,
		SuspensionMaxLength);
}

void USteeringKnucklePhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FSteeringKnuckleKernel>(MaxBrakeTorque);
}

void UWheelPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FWheelKernel>(
		WheelInertia,
		WheelFrictionTorque,
		RadiusM,
		MaxOmegaRadPerSec);
}

void UEnginePhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	CirrovaSimulation::FEngineParams Params;
	Params.MaxTorque = MaxTorque;
	Params.MaxAngularVelocity = MaxAngularVelocity;
	Params.Inertia = Inertia;
	Params.IdleAngularVelocity = IdleAngularVelocity;
	Params.IdleTorqueLimit = IdleTorqueLimit;
	Params.EngineBrakingTorque = EngineBrakingTorque;
	Params.Curve = CirrovaModuleInternal::ConvertCurve(TorqueCurve, true);
	Out.Kernel = std::make_shared<CirrovaSimulation::FEngineKernel>(Params);
}

void UMotorPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FMotorKernel>(MaxTorque, MaxRPM, Inertia);
}

void UTrackPairPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FTrackPairKernel>();
}

void UTrackPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FTrackKernel>(
		CirrovaModuleInternal::ToFloatVector(WheelRatios),
		InertiaKgM2,
		MaxBrakeTorque);
}

void UDriveshaftPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FAxleKernel>(4, Inertia);
}

void UPtoTapPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FAxleKernel>(4, Inertia);
}

void UAxlePhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FAxleKernel>(2, AxleInertia);
}

void UDifferentialPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	const auto Kernel = std::make_shared<CirrovaSimulation::FDifferentialKernel>(2, DifferentialMaxTorque, AxleInertia);
	const float Split = FMath::IsFinite(LeftRightSplit) ? FMath::Clamp(LeftRightSplit, 0.0f, 1.0f) : 0.5f;
	Kernel->SetOutputWeights(std::vector<float>{ 1.0f - Split, Split });
	if (bSpeedRatioMode)
	{
		Kernel->SetSpeedRatioMode(true, LimitedSlipRatio);
	}
	Out.Kernel = Kernel;
}

void UGearboxPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FGearboxKernel>(
		CirrovaModuleInternal::ToFloatVector(ForwardRatios),
		CirrovaModuleInternal::ToFloatVector(ReverseRatios),
		FinalDriveRatio,
		GearboxInertia);
}

void UClutchPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FClutchKernel>(MaxTorque, ClutchInertia);
}

void UBrakePhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FBrakeKernel>(MaxBrakeTorque);
}

void UCockpitInputPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FCockpitInputKernel>();
}

void USignalSplitterPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FSignalSplitterKernel>(4);
}

void UShaftLoadPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	(void)Owner;
	Out.Kernel = std::make_shared<CirrovaSimulation::FShaftLoadKernel>(
		CirrovaModuleInternal::ConvertCurve(LoadCurve, false),
		MaxLoadTorqueNm,
		ReferenceOmegaRadPerSec);
}

void UExecutorPhysicsStrategy::BuildEffectorRuntime(
	const UCirrovaModule& Owner,
	const TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe>& Executor,
	FCirrovaModuleRuntimeSpec& Out
) const
{
	if (!Executor)
	{
		Out.Error = TEXT("效应器执行器创建失败。");
		return;
	}
	Out.Kernel = std::make_shared<CirrovaSimulation::FModuleKernel>(CirrovaModuleInternal::ToKernelPorts(Owner.Ports));
	Out.Executor = Executor;
}

void UPropellerPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	FCirrovaPropellerExecutorParams Params;
	Params.ThrustN = ThrustN;
	Params.MaxThrustN = MaxThrustN;
	Params.ReferenceOmegaRadPerSec = ReferenceOmegaRadPerSec;
	Params.LoadTorqueCoefficient = LoadTorqueCoefficient;
	BuildEffectorRuntime(Owner, CreateCirrovaPropellerExecutor(Params), Out);
}

void UThrusterPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	FCirrovaThrusterExecutorParams Params;
	Params.ThrustN = ThrustN;
	Params.MaxThrustN = MaxThrustN;
	Params.bUseThrottle = bUseThrottle;
	Params.BoostMultiplier = BoostMultiplier;
	Params.bSteeringEnabled = bSteeringEnabled;
	Params.MaxSteeringAngleDeg = MaxSteeringAngleDeg;
	Params.SteeringForceEffect = SteeringForceEffect;
	Params.MaxSpeedMps = MaxSpeedMps;
	Params.AnimationMultiplier = AnimationMultiplier;
	BuildEffectorRuntime(Owner, CreateCirrovaThrusterExecutor(Params), Out);
}

void UFireworkPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	FCirrovaFireworkExecutorParams Params;
	Params.ThrustN = ThrustN;
	Params.DurationSeconds = DurationSeconds;
	Params.StartDelaySeconds = StartDelaySeconds;
	Params.bAutoTrigger = bAutoTrigger;
	BuildEffectorRuntime(Owner, CreateCirrovaFireworkExecutor(Params), Out);
}

void UBalloonPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	FCirrovaBalloonExecutorParams Params;
	Params.LiftN = LiftN;
	BuildEffectorRuntime(Owner, CreateCirrovaBalloonExecutor(Params), Out);
}

void UUmbrellaPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	FCirrovaUmbrellaExecutorParams Params;
	Params.DragAreaM2 = DragAreaM2;
	Params.AirDensityKgM3 = AirDensityKgM3;
	BuildEffectorRuntime(Owner, CreateCirrovaUmbrellaExecutor(Params), Out);
}

void UAerofoilPhysicsStrategy::BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const
{
	FCirrovaAerofoilExecutorParams Params;
	Params.Type = Type;
	Params.Area = Area;
	Params.CamberDeg = CamberDeg;
	Params.MaxControlAngleDeg = MaxControlAngleDeg;
	Params.StallAngleDeg = StallAngleDeg;
	Params.LiftMultiplier = LiftMultiplier;
	Params.DragMultiplier = DragMultiplier;
	Params.AnimationMultiplier = AnimationMultiplier;
	Params.AirDensityKgM3 = AirDensityKgM3;
	Params.bAlwaysActive = bAlwaysActive;
	Params.ChordM = ChordM;
	BuildEffectorRuntime(Owner, CreateCirrovaAerofoilExecutor(Params), Out);
}

UChassisModule::UChassisModule()
{
	TypeId = FName(TEXT("Chassis"));
	DisplayName = FText::FromString(TEXT("车体"));
	Description = FText::FromString(TEXT("承载全部部件的车体根模块"));
	Category = FName(TEXT("Chassis"));
	Ports.Add(MakePort(TEXT("mount"), ECirrovaDomain::Spatial6DoF, ECirrovaDirection::Bidirectional, 8));
	RoleSlots.Add(MakeRoleSlot(TEXT("Chassis"), ECirrovaRoleType::Chassis, TEXT("车体"), TEXT("车体角色，作为全部空间部件的根。")));
	PhysicsStrategyClass = UChassisPhysicsStrategy::StaticClass();
}

USuspensionModule::USuspensionModule()
{
	TypeId = FName(TEXT("Suspension"));
	DisplayName = FText::FromString(TEXT("悬挂"));
	Description = FText::FromString(TEXT("连接车体与转向节的弹簧阻尼悬挂"));
	Category = FName(TEXT("RunningGear"));
	Ports.Add(MakePort(TEXT("top"), ECirrovaDomain::Spatial6DoF, ECirrovaDirection::Bidirectional));
	Ports.Add(MakePort(TEXT("bottom"), ECirrovaDomain::Spatial6DoF, ECirrovaDirection::Bidirectional));
	PhysicsStrategyClass = USuspensionPhysicsStrategy::StaticClass();
}

USteeringKnuckleModule::USteeringKnuckleModule()
{
	TypeId = FName(TEXT("SteeringKnuckle"));
	DisplayName = FText::FromString(TEXT("转向节"));
	Description = FText::FromString(TEXT("连接悬挂与车轮的转向节"));
	Category = FName(TEXT("RunningGear"));
	Ports.Add(MakePort(TEXT("top"), ECirrovaDomain::Spatial6DoF, ECirrovaDirection::Bidirectional));
	Ports.Add(MakePort(TEXT("bottom"), ECirrovaDomain::Spatial6DoF, ECirrovaDirection::Bidirectional));
	Ports.Add(MakePort(TEXT("steering"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Input));
	Ports.Add(MakePort(TEXT("brake"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Input));
	Ports.Add(MakePort(TEXT("shaft"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Bidirectional));
	PhysicsStrategyClass = USteeringKnucklePhysicsStrategy::StaticClass();
}

UWheelModule::UWheelModule()
{
	TypeId = FName(TEXT("Wheel"));
	DisplayName = FText::FromString(TEXT("车轮"));
	Description = FText::FromString(TEXT("接收驱动力矩并提供滚动阻力与空间安装接口的车轮"));
	Category = FName(TEXT("RunningGear"));
	Ports.Add(MakePort(TEXT("shaft"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Bidirectional, 2));
	Ports.Add(MakePort(TEXT("mount"), ECirrovaDomain::Spatial6DoF, ECirrovaDirection::Bidirectional));
	RoleSlots.Add(MakeRoleSlot(
		TEXT("Wheel"),
		ECirrovaRoleType::Wheel,
		TEXT("车轮"),
		TEXT("车轮角色，提供悬挂行程、转向角、自转角与接地状态。"),
		TArray<FName>{ FName(TEXT("Travel")), FName(TEXT("SteerAngle")), FName(TEXT("SpinAngle")), FName(TEXT("InContact")) }));
	PhysicsStrategyClass = UWheelPhysicsStrategy::StaticClass();
}

UEngineModule::UEngineModule()
{
	TypeId = FName(TEXT("Engine"));
	DisplayName = FText::FromString(TEXT("发动机"));
	Description = FText::FromString(TEXT("按油门输入输出旋转动力的动力源"));
	Category = FName(TEXT("Powertrain"));
	Ports.Add(MakePort(TEXT("throttle"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Input));
	Ports.Add(MakePort(TEXT("shaft"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Output, 8));
	RoleSlots.Add(MakeRoleSlot(
		TEXT("Engine"),
		ECirrovaRoleType::Engine,
		TEXT("发动机"),
		TEXT("发动机角色，提供输出轴角速度与扭矩观测。")));
	PhysicsStrategyClass = UEnginePhysicsStrategy::StaticClass();
}

UMotorModule::UMotorModule()
{
	TypeId = FName(TEXT("Motor"));
	DisplayName = FText::FromString(TEXT("电动机"));
	Description = FText::FromString(TEXT("按目标转速与扭矩上限输出动力的动力源"));
	Category = FName(TEXT("Powertrain"));
	Ports.Add(MakePort(TEXT("throttle"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Input));
	Ports.Add(MakePort(TEXT("shaft"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Output, 8));
	RoleSlots.Add(MakeRoleSlot(
		TEXT("Engine"),
		ECirrovaRoleType::Engine,
		TEXT("电动机"),
		TEXT("动力源角色，提供输出轴角速度与扭矩观测。")));
	PhysicsStrategyClass = UMotorPhysicsStrategy::StaticClass();
}

UTrackPairModule::UTrackPairModule()
{
	TypeId = FName(TEXT("TrackPair"));
	DisplayName = FText::FromString(TEXT("履带对"));
	Description = FText::FromString(TEXT("按左右比例约束一对履带的驱动转速"));
	Category = FName(TEXT("Drivetrain"));
	Ports.Add(MakePort(TEXT("left_drive"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Bidirectional));
	Ports.Add(MakePort(TEXT("right_drive"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Bidirectional));
	Ports.Add(MakePort(TEXT("left_ratio"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Input));
	Ports.Add(MakePort(TEXT("right_ratio"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Input));
	PhysicsStrategyClass = UTrackPairPhysicsStrategy::StaticClass();
}

UTrackModule::UTrackModule()
{
	TypeId = FName(TEXT("Track"));
	DisplayName = FText::FromString(TEXT("履带"));
	Description = FText::FromString(TEXT("按轮比驱动多个负重轮并支持制动的履带"));
	Category = FName(TEXT("RunningGear"));
	Ports.Add(MakePort(TEXT("drive"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Bidirectional));
	Ports.Add(MakePort(TEXT("wheel0"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Output));
	Ports.Add(MakePort(TEXT("wheel1"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Output));
	Ports.Add(MakePort(TEXT("brake"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Input));
	PhysicsStrategyClass = UTrackPhysicsStrategy::StaticClass();
}

UDriveshaftModule::UDriveshaftModule()
{
	TypeId = FName(TEXT("Driveshaft"));
	DisplayName = FText::FromString(TEXT("传动轴"));
	Description = FText::FromString(TEXT("汇合多路输入并分配到多路输出的传动轴"));
	Category = FName(TEXT("Drivetrain"));
	Ports.Add(MakePort(TEXT("in"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Input, 2));
	AddChainOutputs(*this, 4);
	RoleSlots.Add(MakeRoleSlot(TEXT("Shaft"), ECirrovaRoleType::Shaft, TEXT("传动轴"), TEXT("传动轴角色，提供输入与输出角速度观测。")));
	PhysicsStrategyClass = UDriveshaftPhysicsStrategy::StaticClass();
}

UPtoTapModule::UPtoTapModule()
{
	TypeId = FName(TEXT("PtoTap"));
	DisplayName = FText::FromString(TEXT("取力器"));
	Description = FText::FromString(TEXT("从传动系取出动力并分配到多路输出的节点"));
	Category = FName(TEXT("Drivetrain"));
	Ports.Add(MakePort(TEXT("in"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Input, 2));
	AddChainOutputs(*this, 4);
	RoleSlots.Add(MakeRoleSlot(TEXT("Shaft"), ECirrovaRoleType::Shaft, TEXT("取力轴"), TEXT("取力器角色，提供输入与输出角速度观测。")));
	PhysicsStrategyClass = UPtoTapPhysicsStrategy::StaticClass();
}

UAxleModule::UAxleModule()
{
	TypeId = FName(TEXT("Axle"));
	DisplayName = FText::FromString(TEXT("车轴"));
	Description = FText::FromString(TEXT("把输入旋转动力分配到多路输出的车轴"));
	Category = FName(TEXT("Drivetrain"));
	Ports.Add(MakePort(TEXT("in"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Input, 2));
	AddChainOutputs(*this, 2);
	RoleSlots.Add(MakeRoleSlot(TEXT("Shaft"), ECirrovaRoleType::Shaft, TEXT("车轴"), TEXT("车轴角色，提供输入与输出角速度观测。")));
	PhysicsStrategyClass = UAxlePhysicsStrategy::StaticClass();
}

UDifferentialModule::UDifferentialModule()
{
	TypeId = FName(TEXT("Differential"));
	DisplayName = FText::FromString(TEXT("差速器"));
	Description = FText::FromString(TEXT("具备限滑与左右扭矩分配的差速器"));
	Category = FName(TEXT("Drivetrain"));
	Ports.Add(MakePort(TEXT("in"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Input));
	AddChainOutputs(*this, 2);
	RoleSlots.Add(MakeRoleSlot(TEXT("Shaft"), ECirrovaRoleType::Shaft, TEXT("差速器"), TEXT("差速器角色，提供输入与输出角速度观测。")));
	PhysicsStrategyClass = UDifferentialPhysicsStrategy::StaticClass();
}

UGearboxModule::UGearboxModule()
{
	TypeId = FName(TEXT("Gearbox"));
	DisplayName = FText::FromString(TEXT("变速箱"));
	Description = FText::FromString(TEXT("按挡位信号切换速比的变速箱"));
	Category = FName(TEXT("Drivetrain"));
	Ports.Add(MakePort(TEXT("gear"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Input));
	Ports.Add(MakePort(TEXT("in"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Input));
	Ports.Add(MakePort(TEXT("out"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Output));
	RoleSlots.Add(MakeRoleSlot(TEXT("Shaft"), ECirrovaRoleType::Shaft, TEXT("变速箱"), TEXT("变速箱角色，提供输入与输出角速度观测。")));
	PhysicsStrategyClass = UGearboxPhysicsStrategy::StaticClass();
}

UClutchModule::UClutchModule()
{
	TypeId = FName(TEXT("Clutch"));
	DisplayName = FText::FromString(TEXT("离合器"));
	Description = FText::FromString(TEXT("按接合信号限制传递扭矩的离合器"));
	Category = FName(TEXT("Drivetrain"));
	Ports.Add(MakePort(TEXT("engage"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Input));
	Ports.Add(MakePort(TEXT("in"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Input));
	Ports.Add(MakePort(TEXT("out"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Output));
	RoleSlots.Add(MakeRoleSlot(TEXT("Shaft"), ECirrovaRoleType::Shaft, TEXT("离合器"), TEXT("离合器角色，提供输入与输出角速度观测。")));
	PhysicsStrategyClass = UClutchPhysicsStrategy::StaticClass();
}

UBrakeModule::UBrakeModule()
{
	TypeId = FName(TEXT("Brake"));
	DisplayName = FText::FromString(TEXT("制动器"));
	Description = FText::FromString(TEXT("按制动信号对旋转轴施加库仑摩擦的制动器"));
	Category = FName(TEXT("RunningGear"));
	Ports.Add(MakePort(TEXT("brake"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Input));
	Ports.Add(MakePort(TEXT("shaft"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Bidirectional, 2));
	PhysicsStrategyClass = UBrakePhysicsStrategy::StaticClass();
}

UCockpitInputModule::UCockpitInputModule()
{
	TypeId = FName(TEXT("CockpitInput"));
	DisplayName = FText::FromString(TEXT("驾驶舱输入"));
	Description = FText::FromString(TEXT("输出油门、转向、挡位与制动四路标量信号"));
	Category = FName(TEXT("GameplayDevice"));
	Ports.Add(MakePort(TEXT("throttle"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Output));
	Ports.Add(MakePort(TEXT("steering"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Output));
	Ports.Add(MakePort(TEXT("gear"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Output));
	Ports.Add(MakePort(TEXT("brake"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Output));
	PhysicsStrategyClass = UCockpitInputPhysicsStrategy::StaticClass();
}

USignalSplitterModule::USignalSplitterModule()
{
	TypeId = FName(TEXT("SignalSplitter"));
	DisplayName = FText::FromString(TEXT("信号分线"));
	Description = FText::FromString(TEXT("将一路标量信号复制到多路输出"));
	Category = FName(TEXT("Other"));
	Ports.Add(MakePort(TEXT("in"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Input));
	AddSignalOutputs(*this, 4);
	PhysicsStrategyClass = USignalSplitterPhysicsStrategy::StaticClass();
}

UPropellerModule::UPropellerModule()
{
	TypeId = FName(TEXT("Propeller"));
	DisplayName = FText::FromString(TEXT("螺旋桨"));
	Description = FText::FromString(TEXT("信号或传动轴驱动的螺旋桨"));
	Category = FName(TEXT("Aerodynamics"));
	AddTriggerPort(*this);
	Ports.Add(MakePort(TEXT("shaft"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Bidirectional));
	Outputs.Add(MakeOutput(
		TEXT("CumulativeAngleRad"),
		ECirrovaSamplePhase::PostSolveResult,
		ECirrovaOutputUnit::Radians,
		true,
		true,
		TEXT("按步后轴角速度累计的轴转角（rad，连续不环绕）")));
	Outputs.Add(MakeOutput(
		TEXT("ShaftOmegaRadPerSec"),
		ECirrovaSamplePhase::PostSolveResult,
		ECirrovaOutputUnit::RadiansPerSecond,
		true,
		true,
		TEXT("求解后实际轴角速度（rad/s）")));
	Outputs.Add(MakeOutput(
		TEXT("ThrustN"),
		ECirrovaSamplePhase::PreSolveInput,
		ECirrovaOutputUnit::Newtons,
		true,
		false,
		TEXT("本步按步前轴速提交的推力命令（N）")));
	Outputs.Add(MakeOutput(
		TEXT("LoadTorqueNm"),
		ECirrovaSamplePhase::PreSolveInput,
		ECirrovaOutputUnit::NewtonMeters,
		true,
		false,
		TEXT("本步按步前轴速提交的负载扭矩命令（N·m）")));
	AddModuleRoleSlot(*this);
	PhysicsStrategyClass = UPropellerPhysicsStrategy::StaticClass();
}

UThrusterModule::UThrusterModule()
{
	TypeId = FName(TEXT("Thruster"));
	DisplayName = FText::FromString(TEXT("推进器"));
	Description = FText::FromString(TEXT("持续推力效应器"));
	Category = FName(TEXT("GameplayDevice"));
	AddTriggerPort(*this);
	AddModuleRoleSlot(*this);
	PhysicsStrategyClass = UThrusterPhysicsStrategy::StaticClass();
}

UFireworkModule::UFireworkModule()
{
	TypeId = FName(TEXT("Firework"));
	DisplayName = FText::FromString(TEXT("烟花"));
	Description = FText::FromString(TEXT("一次性推进/烟花效应器"));
	Category = FName(TEXT("GameplayDevice"));
	AddTriggerPort(*this);
	AddModuleRoleSlot(*this);
	PhysicsStrategyClass = UFireworkPhysicsStrategy::StaticClass();
}

UBalloonModule::UBalloonModule()
{
	TypeId = FName(TEXT("Balloon"));
	DisplayName = FText::FromString(TEXT("气球"));
	Description = FText::FromString(TEXT("提供恒定升力"));
	Category = FName(TEXT("GameplayDevice"));
	AddTriggerPort(*this);
	AddModuleRoleSlot(*this);
	PhysicsStrategyClass = UBalloonPhysicsStrategy::StaticClass();
}

UUmbrellaModule::UUmbrellaModule()
{
	TypeId = FName(TEXT("Umbrella"));
	DisplayName = FText::FromString(TEXT("雨伞"));
	Description = FText::FromString(TEXT("产生空气阻力"));
	Category = FName(TEXT("Aerodynamics"));
	AddTriggerPort(*this);
	AddModuleRoleSlot(*this);
	PhysicsStrategyClass = UUmbrellaPhysicsStrategy::StaticClass();
}

UAerofoilModule::UAerofoilModule()
{
	TypeId = FName(TEXT("Aerofoil"));
	DisplayName = FText::FromString(TEXT("翼面"));
	Description = FText::FromString(TEXT("按类型提供升力与控制面"));
	Category = FName(TEXT("Aerodynamics"));
	AddTriggerPort(*this);
	AddModuleRoleSlot(*this);
	PhysicsStrategyClass = UAerofoilPhysicsStrategy::StaticClass();
}

UShaftLoadModule::UShaftLoadModule()
{
	TypeId = FName(TEXT("ShaftLoad"));
	DisplayName = FText::FromString(TEXT("轴负载"));
	Description = FText::FromString(TEXT("按转速曲线从传动轴吸收扭矩的通用负载"));
	Category = FName(TEXT("GameplayDevice"));
	Ports.Add(MakePort(TEXT("shaft"), ECirrovaDomain::Rotational1D, ECirrovaDirection::Bidirectional));
	Ports.Add(MakePort(TEXT("load"), ECirrovaDomain::SignalScalar, ECirrovaDirection::Input));
	PhysicsStrategyClass = UShaftLoadPhysicsStrategy::StaticClass();
}
