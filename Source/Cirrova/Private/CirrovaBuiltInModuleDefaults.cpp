#include "CirrovaBuiltInModuleDefaults.h"

namespace
{
	struct FCirrovaBuiltInModuleDefault
	{
		const TCHAR* TypeId;
		ECirrovaModuleCategory Category;
		const TCHAR* DisplayName;
		const TCHAR* Description;
	};

	const FCirrovaBuiltInModuleDefault BuiltInDefaults[] = {
		{ TEXT("Firework"), ECirrovaModuleCategory::GameplayDevice, TEXT("烟花"), TEXT("一次性推进/烟花效应器") },
		{ TEXT("Thruster"), ECirrovaModuleCategory::GameplayDevice, TEXT("推进器"), TEXT("持续推力效应器") },
		{ TEXT("Balloon"), ECirrovaModuleCategory::GameplayDevice, TEXT("气球"), TEXT("提供恒定升力") },
		{ TEXT("Umbrella"), ECirrovaModuleCategory::Aerodynamics, TEXT("雨伞"), TEXT("产生空气阻力") },
		{ TEXT("Propeller"), ECirrovaModuleCategory::Aerodynamics, TEXT("螺旋桨"), TEXT("信号或传动轴驱动的螺旋桨") },
		{ TEXT("Aerofoil"), ECirrovaModuleCategory::Aerodynamics, TEXT("翼面"), TEXT("按类型提供升力与控制面") },
		{ TEXT("Chassis"), ECirrovaModuleCategory::Chassis, TEXT("车体"), TEXT("承载全部部件的车体根模块") },
		{ TEXT("Engine"), ECirrovaModuleCategory::Powertrain, TEXT("发动机"), TEXT("按油门输入输出旋转动力的动力源") },
		{ TEXT("Motor"), ECirrovaModuleCategory::Powertrain, TEXT("电动机"), TEXT("按目标转速与扭矩上限输出动力的动力源") },
		{ TEXT("Driveshaft"), ECirrovaModuleCategory::Drivetrain, TEXT("传动轴"), TEXT("汇合多路输入并分配到多路输出的传动轴") },
		{ TEXT("PtoTap"), ECirrovaModuleCategory::Drivetrain, TEXT("取力器"), TEXT("从传动系取出动力并分配到多路输出的节点") },
		{ TEXT("Clutch"), ECirrovaModuleCategory::Drivetrain, TEXT("离合器"), TEXT("按接合信号限制传递扭矩的离合器") },
		{ TEXT("Gearbox"), ECirrovaModuleCategory::Drivetrain, TEXT("变速箱"), TEXT("按挡位信号切换速比的变速箱") },
		{ TEXT("Axle"), ECirrovaModuleCategory::Drivetrain, TEXT("车轴"), TEXT("把输入旋转动力分配到多路输出的车轴") },
		{ TEXT("Differential"), ECirrovaModuleCategory::Drivetrain, TEXT("差速器"), TEXT("具备限滑与左右扭矩分配的差速器") },
		{ TEXT("Wheel"), ECirrovaModuleCategory::RunningGear, TEXT("车轮"), TEXT("包含悬挂、转向节与车轮空间子图的车轮模块") },
	};

	const FCirrovaBuiltInModuleDefault* FindBuiltInDefault(const FName TypeId)
	{
		for (const FCirrovaBuiltInModuleDefault& Entry : BuiltInDefaults)
		{
			if (TypeId == FName(Entry.TypeId))
			{
				return &Entry;
			}
		}
		return nullptr;
	}

	void InitTopologyDefinition(
		const FName TypeId,
		FCirrovaResolvedModuleDefinition& Out,
		const ECirrovaModuleCategory Category,
		const FName DisplayName,
		const TCHAR* Description,
		const CirrovaContainer::EExecutionClass ExecutionClass,
		const uint64 GraphTypeId
	)
	{
		Out = FCirrovaResolvedModuleDefinition{};
		Out.TypeId = TypeId;
		Out.DisplayName = FText::FromString(DisplayName.ToString());
		Out.Description = FText::FromString(Description);
		Out.Category = Category;
		Out.ExecutionClass = ExecutionClass;
		Out.GraphTypeId = GraphTypeId;
		Out.ExecutorId = NAME_None;
		Out.bHasPhysicsExecutor = false;
		Out.bIsBuiltIn = true;
		Out.TopologyBinding.bCreatesTopologyNode = true;
	}

	void AddPort(
		FCirrovaResolvedModuleDefinition& Definition,
		const TCHAR* Name,
		const CirrovaContainer::EDomain Domain,
		const CirrovaContainer::EDirection Direction,
		const int32 MaxConnections
	)
	{
		FCirrovaPortSchema Port;
		Port.Name = FName(Name);
		Port.Domain = Domain;
		Port.Direction = Direction;
		Port.MaxConnections = MaxConnections;
		Definition.Ports.Add(MoveTemp(Port));
	}

	void AddFloatParameter(
		FCirrovaResolvedModuleDefinition& Definition,
		const TCHAR* Name,
		const TCHAR* DisplayName,
		const TCHAR* Category,
		const float DefaultValue,
		const float MinValue,
		const float MaxValue,
		const TCHAR* Unit = TEXT(""),
		const TCHAR* Description = TEXT("")
	)
	{
		FCirrovaDefinitionParameterSchema Schema;
		Schema.Name = FName(Name);
		Schema.Type = ECirrovaParameterValueType::Float;
		Schema.DefaultValue = FCirrovaParameterValue::MakeFloat(DefaultValue);
		Schema.MinValue = FCirrovaParameterValue::MakeFloat(MinValue);
		Schema.MaxValue = FCirrovaParameterValue::MakeFloat(MaxValue);
		Schema.Unit = Unit;
		Schema.DisplayName = FText::FromString(DisplayName);
		Schema.Category = Category;
		Schema.Description = FText::FromString(Description);
		Definition.Parameters.Add(MoveTemp(Schema));
	}

	void AddBoolParameter(
		FCirrovaResolvedModuleDefinition& Definition,
		const TCHAR* Name,
		const TCHAR* DisplayName,
		const TCHAR* Category,
		const bool bDefaultValue,
		const TCHAR* Description = TEXT("")
	)
	{
		FCirrovaDefinitionParameterSchema Schema;
		Schema.Name = FName(Name);
		Schema.Type = ECirrovaParameterValueType::Bool;
		Schema.DefaultValue = FCirrovaParameterValue::MakeBool(bDefaultValue);
		Schema.MinValue = FCirrovaParameterValue::MakeBool(false);
		Schema.MaxValue = FCirrovaParameterValue::MakeBool(true);
		Schema.DisplayName = FText::FromString(DisplayName);
		Schema.Category = Category;
		Schema.Description = FText::FromString(Description);
		Definition.Parameters.Add(MoveTemp(Schema));
	}

	void AddCurveParameter(
		FCirrovaResolvedModuleDefinition& Definition,
		const TCHAR* Name,
		const TCHAR* DisplayName,
		const TCHAR* Category,
		const TCHAR* Unit,
		const TCHAR* Description
	)
	{
		FCirrovaDefinitionParameterSchema Schema;
		Schema.Name = FName(Name);
		Schema.Type = ECirrovaParameterValueType::Curve;
		Schema.DefaultValue = FCirrovaParameterValue::MakeCurve(TArray<FVector2D>());
		Schema.MinValue = FCirrovaParameterValue::MakeCurve(TArray<FVector2D>());
		Schema.MaxValue = FCirrovaParameterValue::MakeCurve(TArray<FVector2D>());
		Schema.Unit = Unit;
		Schema.DisplayName = FText::FromString(DisplayName);
		Schema.Category = Category;
		Schema.Description = FText::FromString(Description);
		Definition.Parameters.Add(MoveTemp(Schema));
	}

	void AddRoleSlot(
		FCirrovaResolvedModuleDefinition& Definition,
		const TCHAR* SlotName,
		const ECirrovaRoleType RoleType,
		const TCHAR* DisplayName,
		const TCHAR* Description,
		const TArray<FName>& FieldKeys = TArray<FName>()
	)
	{
		FCirrovaModuleRoleSlotDefinition Slot;
		Slot.SlotName = FName(SlotName);
		Slot.RoleType = RoleType;
		Slot.DisplayName = FText::FromString(DisplayName);
		Slot.FieldKeys = FieldKeys;
		Slot.Description = FText::FromString(Description);
		Definition.RoleSlots.Add(MoveTemp(Slot));
	}

	void MapPort(FCirrovaResolvedModuleDefinition& Definition, const TCHAR* ModulePort, const TCHAR* NodePort)
	{
		Definition.TopologyBinding.PortToNodePort.Add(FName(ModulePort), FName(NodePort));
	}

	void MapParameter(
		FCirrovaResolvedModuleDefinition& Definition,
		const TCHAR* ParameterName,
		const TCHAR* NodeField
	)
	{
		Definition.TopologyBinding.ParameterToNodeField.Add(FName(ParameterName), FName(NodeField));
	}

	void AddProviderRole(FCirrovaResolvedModuleDefinition& Definition, const TCHAR* Role)
	{
		Definition.TopologyBinding.ProviderRoles.Add(FName(Role));
	}

	bool BuildBuiltInTopologyDefinition(const FName TypeId, FCirrovaResolvedModuleDefinition& Out)
	{
		using namespace CirrovaContainer;

		if (TypeId == FName(TEXT("Chassis")))
		{
			FCirrovaResolvedModuleDefinition Definition;
			InitTopologyDefinition(
				TypeId,
				Definition,
				ECirrovaModuleCategory::Chassis,
				FName(TEXT("车体")),
				TEXT("承载全部部件的车体根模块"),
				EExecutionClass::SpatialJoint,
				9111);
			AddPort(Definition, TEXT("Body"), EDomain::Spatial6DoF, EDirection::Output, 64);
			Definition.TopologyBinding.NodeKind = FName(TEXT("Chassis"));
			Definition.TopologyBinding.NodeIdPrefix = FName(TEXT("Chassis"));
			Definition.TopologyBinding.bCreatesSpatialSubgraph = false;
			AddRoleSlot(
				Definition,
				TEXT("Chassis"),
				ECirrovaRoleType::Chassis,
				TEXT("车体"),
				TEXT("车体角色，作为全部空间部件的根。"));
			Out = MoveTemp(Definition);
			return true;
		}

		if (TypeId == FName(TEXT("Engine")))
		{
			FCirrovaResolvedModuleDefinition Definition;
			InitTopologyDefinition(
				TypeId,
				Definition,
				ECirrovaModuleCategory::Powertrain,
				FName(TEXT("发动机")),
				TEXT("按油门输入输出旋转动力的动力源"),
				EExecutionClass::Drivetrain1D,
				9101);
			AddPort(Definition, TEXT("Throttle"), EDomain::SignalScalar, EDirection::Input, 1);
			AddPort(Definition, TEXT("Mount"), EDomain::Spatial6DoF, EDirection::Input, 1);
			AddPort(Definition, TEXT("Shaft"), EDomain::Rotational1D, EDirection::Output, 8);
			AddFloatParameter(Definition, TEXT("EngineMaxTorque"), TEXT("最大扭矩"), TEXT("动力"), 300.0f, 0.0f, 1.0e7f, TEXT("N·m"), TEXT("发动机可输出的最大扭矩。"));
			AddFloatParameter(Definition, TEXT("EngineMaxAngularVelocity"), TEXT("最大角速度"), TEXT("动力"), 600.0f, 1.0f, 1.0e4f, TEXT("rad/s"), TEXT("发动机最高角速度。"));
			AddFloatParameter(Definition, TEXT("EngineInertia"), TEXT("转动惯量"), TEXT("动力"), 0.25f, 0.0f, 1.0e4f, TEXT("kg·m²"), TEXT("发动机转动惯量。"));
			AddFloatParameter(Definition, TEXT("IdleAngularVelocity"), TEXT("怠速角速度"), TEXT("动力"), 0.0f, 0.0f, 1.0e4f, TEXT("rad/s"), TEXT("怠速目标角速度。"));
			AddFloatParameter(Definition, TEXT("IdleTorqueLimit"), TEXT("怠速扭矩上限"), TEXT("动力"), 0.0f, 0.0f, 1.0e7f, TEXT("N·m"), TEXT("怠速控制允许的最大扭矩。"));
			AddFloatParameter(Definition, TEXT("EngineBrakingTorque"), TEXT("发动机制动扭矩"), TEXT("动力"), 0.0f, 0.0f, 1.0e7f, TEXT("N·m"), TEXT("松油门时施加的阻力矩。"));
			AddCurveParameter(
				Definition,
				TEXT("TorqueCurve"),
				TEXT("扭矩曲线"),
				TEXT("动力"),
				TEXT(""),
				TEXT("横轴为转速比（0..1），纵轴为扭矩缩放系数；留空使用默认输出。"));
			AddBoolParameter(Definition, TEXT("Primary"), TEXT("主动力源"), TEXT("动力"), false, TEXT("多动力源时作为主仪表与主驱动源。"));
			Definition.TopologyBinding.NodeKind = FName(TEXT("Engine"));
			Definition.TopologyBinding.NodeIdPrefix = FName(TEXT("Engine"));
			Definition.TopologyBinding.bCreatesSpatialSubgraph = false;
			MapPort(Definition, TEXT("Throttle"), TEXT("throttle"));
			MapPort(Definition, TEXT("Shaft"), TEXT("shaft"));
			MapParameter(Definition, TEXT("EngineMaxTorque"), TEXT("EngineMaxTorque"));
			MapParameter(Definition, TEXT("EngineMaxAngularVelocity"), TEXT("EngineMaxAngularVelocity"));
			MapParameter(Definition, TEXT("EngineInertia"), TEXT("EngineInertia"));
			MapParameter(Definition, TEXT("IdleAngularVelocity"), TEXT("IdleAngularVelocity"));
			MapParameter(Definition, TEXT("IdleTorqueLimit"), TEXT("IdleTorqueLimit"));
			MapParameter(Definition, TEXT("EngineBrakingTorque"), TEXT("EngineBrakingTorque"));
			AddProviderRole(Definition, TEXT("PowerSource"));
			AddRoleSlot(
				Definition,
				TEXT("Engine"),
				ECirrovaRoleType::Engine,
				TEXT("发动机"),
				TEXT("发动机角色，提供输出轴角速度与扭矩观测。"));
			Out = MoveTemp(Definition);
			return true;
		}

		if (TypeId == FName(TEXT("Motor")))
		{
			FCirrovaResolvedModuleDefinition Definition;
			InitTopologyDefinition(
				TypeId,
				Definition,
				ECirrovaModuleCategory::Powertrain,
				FName(TEXT("电动机")),
				TEXT("按目标转速与扭矩上限输出动力的动力源"),
				EExecutionClass::Drivetrain1D,
				9102);
			AddPort(Definition, TEXT("Throttle"), EDomain::SignalScalar, EDirection::Input, 1);
			AddPort(Definition, TEXT("Mount"), EDomain::Spatial6DoF, EDirection::Input, 1);
			AddPort(Definition, TEXT("Shaft"), EDomain::Rotational1D, EDirection::Output, 8);
			AddFloatParameter(Definition, TEXT("MotorMaxTorque"), TEXT("最大扭矩"), TEXT("动力"), 300.0f, 0.0f, 1.0e7f, TEXT("N·m"), TEXT("电动机可输出的最大扭矩。"));
			AddFloatParameter(Definition, TEXT("MotorMaxRPM"), TEXT("最大转速"), TEXT("动力"), 6000.0f, 1.0f, 1.0e6f, TEXT("RPM"), TEXT("电动机最高转速。"));
			AddFloatParameter(Definition, TEXT("MotorInertia"), TEXT("转动惯量"), TEXT("动力"), 0.25f, 0.0f, 1.0e4f, TEXT("kg·m²"), TEXT("电动机转动惯量。"));
			AddBoolParameter(Definition, TEXT("Primary"), TEXT("主动力源"), TEXT("动力"), false, TEXT("多动力源时作为主仪表与主驱动源。"));
			Definition.TopologyBinding.NodeKind = FName(TEXT("Motor"));
			Definition.TopologyBinding.NodeIdPrefix = FName(TEXT("Motor"));
			Definition.TopologyBinding.bCreatesSpatialSubgraph = false;
			MapPort(Definition, TEXT("Throttle"), TEXT("throttle"));
			MapPort(Definition, TEXT("Shaft"), TEXT("shaft"));
			MapParameter(Definition, TEXT("MotorMaxTorque"), TEXT("EngineMaxTorque"));
			MapParameter(Definition, TEXT("MotorMaxRPM"), TEXT("MotorMaxRPM"));
			MapParameter(Definition, TEXT("MotorInertia"), TEXT("MotorInertia"));
			AddProviderRole(Definition, TEXT("PowerSource"));
			AddRoleSlot(
				Definition,
				TEXT("Engine"),
				ECirrovaRoleType::Engine,
				TEXT("电动机"),
				TEXT("动力源角色，提供输出轴角速度与扭矩观测。"));
			Out = MoveTemp(Definition);
			return true;
		}

		if (TypeId == FName(TEXT("Driveshaft")))
		{
			FCirrovaResolvedModuleDefinition Definition;
			InitTopologyDefinition(
				TypeId,
				Definition,
				ECirrovaModuleCategory::Drivetrain,
				FName(TEXT("传动轴")),
				TEXT("汇合多路输入并分配到多路输出的传动轴"),
				EExecutionClass::Drivetrain1D,
				9103);
			AddPort(Definition, TEXT("In"), EDomain::Rotational1D, EDirection::Input, 2);
			AddPort(Definition, TEXT("Mount"), EDomain::Spatial6DoF, EDirection::Input, 1);
			AddPort(Definition, TEXT("Out"), EDomain::Rotational1D, EDirection::Output, 8);
			AddFloatParameter(Definition, TEXT("Inertia"), TEXT("转动惯量"), TEXT("传动"), 0.05f, 0.0f, 1.0e4f, TEXT("kg·m²"), TEXT("传动轴转动惯量。"));
			Definition.TopologyBinding.NodeKind = FName(TEXT("Driveshaft"));
			Definition.TopologyBinding.NodeIdPrefix = FName(TEXT("Driveshaft"));
			Definition.TopologyBinding.bCreatesSpatialSubgraph = false;
			MapPort(Definition, TEXT("In"), TEXT("in"));
			MapPort(Definition, TEXT("Out"), TEXT("out"));
			MapParameter(Definition, TEXT("Inertia"), TEXT("AxleInertia"));
			AddRoleSlot(
				Definition,
				TEXT("Shaft"),
				ECirrovaRoleType::Shaft,
				TEXT("传动轴"),
				TEXT("传动轴角色，提供输入与输出角速度观测。"));
			Out = MoveTemp(Definition);
			return true;
		}

		if (TypeId == FName(TEXT("PtoTap")))
		{
			FCirrovaResolvedModuleDefinition Definition;
			InitTopologyDefinition(
				TypeId,
				Definition,
				ECirrovaModuleCategory::Drivetrain,
				FName(TEXT("取力器")),
				TEXT("从传动系取出动力并分配到多路输出的节点"),
				EExecutionClass::Drivetrain1D,
				9110);
			AddPort(Definition, TEXT("In"), EDomain::Rotational1D, EDirection::Input, 1);
			AddPort(Definition, TEXT("Mount"), EDomain::Spatial6DoF, EDirection::Input, 1);
			AddPort(Definition, TEXT("Out"), EDomain::Rotational1D, EDirection::Output, 8);
			Definition.TopologyBinding.NodeKind = FName(TEXT("PtoTap"));
			Definition.TopologyBinding.NodeIdPrefix = FName(TEXT("PtoTap"));
			Definition.TopologyBinding.bCreatesSpatialSubgraph = false;
			MapPort(Definition, TEXT("In"), TEXT("in"));
			MapPort(Definition, TEXT("Out"), TEXT("out"));
			AddProviderRole(Definition, TEXT("Pto"));
			AddRoleSlot(
				Definition,
				TEXT("Shaft"),
				ECirrovaRoleType::Shaft,
				TEXT("取力轴"),
				TEXT("取力器角色，提供输入与输出角速度观测。"));
			Out = MoveTemp(Definition);
			return true;
		}

		if (TypeId == FName(TEXT("Clutch")))
		{
			FCirrovaResolvedModuleDefinition Definition;
			InitTopologyDefinition(
				TypeId,
				Definition,
				ECirrovaModuleCategory::Drivetrain,
				FName(TEXT("离合器")),
				TEXT("按接合信号限制传递扭矩的离合器"),
				EExecutionClass::Drivetrain1D,
				9104);
			AddPort(Definition, TEXT("In"), EDomain::Rotational1D, EDirection::Input, 1);
			AddPort(Definition, TEXT("Mount"), EDomain::Spatial6DoF, EDirection::Input, 1);
			AddPort(Definition, TEXT("Out"), EDomain::Rotational1D, EDirection::Output, 8);
			AddPort(Definition, TEXT("Engage"), EDomain::SignalScalar, EDirection::Input, 1);
			AddFloatParameter(Definition, TEXT("MaxTorque"), TEXT("最大传递扭矩"), TEXT("传动"), 1000.0f, 0.0f, 1.0e7f, TEXT("N·m"), TEXT("离合器可传递的最大扭矩。"));
			Definition.TopologyBinding.NodeKind = FName(TEXT("Clutch"));
			Definition.TopologyBinding.NodeIdPrefix = FName(TEXT("Clutch"));
			Definition.TopologyBinding.bCreatesSpatialSubgraph = false;
			MapPort(Definition, TEXT("In"), TEXT("in"));
			MapPort(Definition, TEXT("Out"), TEXT("out"));
			MapPort(Definition, TEXT("Engage"), TEXT("engage"));
			MapParameter(Definition, TEXT("MaxTorque"), TEXT("MaxTorque"));
			AddRoleSlot(
				Definition,
				TEXT("Shaft"),
				ECirrovaRoleType::Shaft,
				TEXT("离合器"),
				TEXT("离合器角色，提供输入与输出角速度观测。"));
			Out = MoveTemp(Definition);
			return true;
		}

		if (TypeId == FName(TEXT("Gearbox")))
		{
			FCirrovaResolvedModuleDefinition Definition;
			InitTopologyDefinition(
				TypeId,
				Definition,
				ECirrovaModuleCategory::Drivetrain,
				FName(TEXT("变速箱")),
				TEXT("按挡位信号切换速比的变速箱"),
				EExecutionClass::Drivetrain1D,
				9105);
			AddPort(Definition, TEXT("In"), EDomain::Rotational1D, EDirection::Input, 1);
			AddPort(Definition, TEXT("Mount"), EDomain::Spatial6DoF, EDirection::Input, 1);
			AddPort(Definition, TEXT("Out"), EDomain::Rotational1D, EDirection::Output, 8);
			AddPort(Definition, TEXT("Gear"), EDomain::SignalScalar, EDirection::Input, 1);
			AddCurveParameter(
				Definition,
				TEXT("ForwardRatios"),
				TEXT("前进挡速比"),
				TEXT("传动"),
				TEXT(""),
				TEXT("横轴为挡位索引（0..N-1），纵轴为速比；留空使用默认前进挡速比表。"));
			AddCurveParameter(
				Definition,
				TEXT("ReverseRatios"),
				TEXT("倒挡速比"),
				TEXT("传动"),
				TEXT(""),
				TEXT("横轴为挡位索引（0..N-1），纵轴为速比；留空使用默认倒挡速比表。"));
			AddFloatParameter(Definition, TEXT("FinalDriveRatio"), TEXT("主减速比"), TEXT("传动"), 1.0f, 0.0001f, 1000.0f, TEXT(""), TEXT("变速箱输出端的固定减速比。"));
			AddFloatParameter(Definition, TEXT("GearboxInertia"), TEXT("变速箱惯量"), TEXT("传动"), 0.5f, 0.0f, 1.0e4f, TEXT("kg·m²"), TEXT("变速箱转动惯量。"));
			Definition.TopologyBinding.NodeKind = FName(TEXT("Gearbox"));
			Definition.TopologyBinding.NodeIdPrefix = FName(TEXT("Gearbox"));
			Definition.TopologyBinding.bCreatesSpatialSubgraph = false;
			MapPort(Definition, TEXT("In"), TEXT("in"));
			MapPort(Definition, TEXT("Out"), TEXT("out"));
			MapPort(Definition, TEXT("Gear"), TEXT("gear"));
			MapParameter(Definition, TEXT("FinalDriveRatio"), TEXT("FinalDriveRatio"));
			MapParameter(Definition, TEXT("GearboxInertia"), TEXT("GearboxInertia"));
			AddProviderRole(Definition, TEXT("Gearbox"));
			AddRoleSlot(
				Definition,
				TEXT("Shaft"),
				ECirrovaRoleType::Shaft,
				TEXT("变速箱"),
				TEXT("变速箱角色，提供输入与输出角速度观测。"));
			Out = MoveTemp(Definition);
			return true;
		}

		if (TypeId == FName(TEXT("Axle")))
		{
			FCirrovaResolvedModuleDefinition Definition;
			InitTopologyDefinition(
				TypeId,
				Definition,
				ECirrovaModuleCategory::Drivetrain,
				FName(TEXT("车轴")),
				TEXT("把输入旋转动力分配到多路输出的车轴"),
				EExecutionClass::Drivetrain1D,
				9106);
			AddPort(Definition, TEXT("In"), EDomain::Rotational1D, EDirection::Input, 2);
			AddPort(Definition, TEXT("Mount"), EDomain::Spatial6DoF, EDirection::Input, 1);
			AddPort(Definition, TEXT("Out"), EDomain::Rotational1D, EDirection::Output, 8);
			AddFloatParameter(Definition, TEXT("Inertia"), TEXT("轴转动惯量"), TEXT("传动"), 0.05f, 0.0f, 1.0e4f, TEXT("kg·m²"), TEXT("车轴转动惯量。"));
			AddFloatParameter(Definition, TEXT("TorqueWeight"), TEXT("扭矩权重"), TEXT("传动"), 1.0f, 0.0f, 1.0e6f, TEXT(""), TEXT("按扭矩分配时使用的相对权重。"));
			Definition.TopologyBinding.NodeKind = FName(TEXT("Axle"));
			Definition.TopologyBinding.NodeIdPrefix = FName(TEXT("Axle"));
			Definition.TopologyBinding.bCreatesSpatialSubgraph = false;
			MapPort(Definition, TEXT("In"), TEXT("in"));
			MapPort(Definition, TEXT("Out"), TEXT("out"));
			MapParameter(Definition, TEXT("Inertia"), TEXT("AxleInertia"));
			AddRoleSlot(
				Definition,
				TEXT("Shaft"),
				ECirrovaRoleType::Shaft,
				TEXT("车轴"),
				TEXT("车轴角色，提供输入与输出角速度观测。"));
			Out = MoveTemp(Definition);
			return true;
		}

		if (TypeId == FName(TEXT("Differential")))
		{
			FCirrovaResolvedModuleDefinition Definition;
			InitTopologyDefinition(
				TypeId,
				Definition,
				ECirrovaModuleCategory::Drivetrain,
				FName(TEXT("差速器")),
				TEXT("具备限滑与左右扭矩分配的差速器"),
				EExecutionClass::Drivetrain1D,
				9107);
			AddPort(Definition, TEXT("In"), EDomain::Rotational1D, EDirection::Input, 1);
			AddPort(Definition, TEXT("Mount"), EDomain::Spatial6DoF, EDirection::Input, 1);
			AddPort(Definition, TEXT("Out"), EDomain::Rotational1D, EDirection::Output, 8);
			AddFloatParameter(Definition, TEXT("DifferentialMaxTorque"), TEXT("最大扭矩"), TEXT("传动"), 100.0f, 0.0f, 1.0e7f, TEXT("N·m"), TEXT("差速器限滑控制的最大扭矩。"));
			AddFloatParameter(Definition, TEXT("Inertia"), TEXT("转动惯量"), TEXT("传动"), 0.05f, 0.0f, 1.0e4f, TEXT("kg·m²"), TEXT("差速器转动惯量。"));
			AddFloatParameter(Definition, TEXT("LimitedSlipRatio"), TEXT("限滑比"), TEXT("传动"), 1.4f, 1.0f, 100.0f, TEXT(""), TEXT("速度比模式下的限滑倍率。"));
			AddFloatParameter(Definition, TEXT("LeftRightSplit"), TEXT("左右分配"), TEXT("传动"), 0.5f, 0.0f, 1.0f, TEXT(""), TEXT("左右输出的扭矩分配比例。"));
			AddBoolParameter(Definition, TEXT("SpeedRatioMode"), TEXT("速度比模式"), TEXT("传动"), false, TEXT("启用速度比限滑模式。"));
			Definition.TopologyBinding.NodeKind = FName(TEXT("Differential"));
			Definition.TopologyBinding.NodeIdPrefix = FName(TEXT("Differential"));
			Definition.TopologyBinding.bCreatesSpatialSubgraph = false;
			MapPort(Definition, TEXT("In"), TEXT("in"));
			MapPort(Definition, TEXT("Out"), TEXT("out"));
			MapParameter(Definition, TEXT("DifferentialMaxTorque"), TEXT("DifferentialMaxTorque"));
			MapParameter(Definition, TEXT("Inertia"), TEXT("AxleInertia"));
			MapParameter(Definition, TEXT("LimitedSlipRatio"), TEXT("LimitedSlipRatio"));
			MapParameter(Definition, TEXT("LeftRightSplit"), TEXT("LeftRightSplit"));
			MapParameter(Definition, TEXT("SpeedRatioMode"), TEXT("bSpeedRatioMode"));
			AddRoleSlot(
				Definition,
				TEXT("Shaft"),
				ECirrovaRoleType::Shaft,
				TEXT("差速器"),
				TEXT("差速器角色，提供输入与输出角速度观测。"));
			Out = MoveTemp(Definition);
			return true;
		}

		if (TypeId == FName(TEXT("Wheel")))
		{
			FCirrovaResolvedModuleDefinition Definition;
			InitTopologyDefinition(
				TypeId,
				Definition,
				ECirrovaModuleCategory::RunningGear,
				FName(TEXT("车轮")),
				TEXT("包含悬挂、转向节与车轮空间子图的车轮模块"),
				EExecutionClass::SpatialJoint,
				9108);
			AddPort(Definition, TEXT("Shaft"), EDomain::Rotational1D, EDirection::Input, 1);
			AddPort(Definition, TEXT("Brake"), EDomain::SignalScalar, EDirection::Input, 1);
			AddPort(Definition, TEXT("Mount"), EDomain::Spatial6DoF, EDirection::Input, 1);
			AddFloatParameter(Definition, TEXT("RadiusM"), TEXT("车轮半径"), TEXT("行走"), 0.35f, 0.01f, 10.0f, TEXT("m"), TEXT("车轮滚动半径。"));
			AddFloatParameter(Definition, TEXT("WheelInertia"), TEXT("车轮转动惯量"), TEXT("行走"), 0.8f, 0.0f, 1.0e4f, TEXT("kg·m²"), TEXT("车轮转动惯量。"));
			AddFloatParameter(Definition, TEXT("WheelFrictionTorque"), TEXT("车轮摩擦扭矩"), TEXT("行走"), 2.0f, 0.0f, 1.0e6f, TEXT("N·m"), TEXT("车轮滚动阻力矩。"));
			AddFloatParameter(Definition, TEXT("MaxOmegaRadPerSec"), TEXT("最大角速度"), TEXT("行走"), 0.0f, 0.0f, 1.0e5f, TEXT("rad/s"), TEXT("车轮允许的最大角速度。"));
			AddFloatParameter(Definition, TEXT("SuspensionStiffness"), TEXT("悬挂刚度"), TEXT("行走"), 30000.0f, 0.0f, 1.0e9f, TEXT("N/m"), TEXT("悬挂弹簧刚度。"));
			AddFloatParameter(Definition, TEXT("SuspensionDamping"), TEXT("悬挂阻尼"), TEXT("行走"), 3500.0f, 0.0f, 1.0e8f, TEXT("N·s/m"), TEXT("悬挂阻尼系数。"));
			AddFloatParameter(Definition, TEXT("SuspensionRestLength"), TEXT("悬挂自由长度"), TEXT("行走"), 0.35f, 0.01f, 10.0f, TEXT("m"), TEXT("悬挂无载荷时的长度。"));
			AddFloatParameter(Definition, TEXT("SuspensionMinLength"), TEXT("悬挂最小长度"), TEXT("行走"), 0.1f, 0.001f, 10.0f, TEXT("m"), TEXT("悬挂压缩极限长度。"));
			AddFloatParameter(Definition, TEXT("SuspensionMaxLength"), TEXT("悬挂最大长度"), TEXT("行走"), 0.6f, 0.001f, 10.0f, TEXT("m"), TEXT("悬挂伸张极限长度。"));
			AddBoolParameter(Definition, TEXT("Steerable"), TEXT("可转向"), TEXT("行走"), false, TEXT("车轮是否参与转向。"));
			AddFloatParameter(Definition, TEXT("MaxBrakeTorque"), TEXT("制动扭矩上限"), TEXT("行走"), -1.0f, -1.0f, 1.0e7f, TEXT("N·m"), TEXT("大于 0 时作为转向节制动扭矩上限；小于等于 0 表示继承。"));
			Definition.TopologyBinding.NodeKind = FName(TEXT("Wheel"));
			Definition.TopologyBinding.NodeIdPrefix = FName(TEXT("Wheel"));
			Definition.TopologyBinding.bCreatesSpatialSubgraph = true;
			MapPort(Definition, TEXT("Shaft"), TEXT("shaft"));
			AddProviderRole(Definition, TEXT("WheelEnd"));
			AddRoleSlot(
				Definition,
				TEXT("Wheel"),
				ECirrovaRoleType::Wheel,
				TEXT("车轮"),
				TEXT("车轮角色，提供悬挂行程、转向角、自转角与接地状态。"),
				TArray<FName>{ FName(TEXT("Travel")), FName(TEXT("SteerAngle")), FName(TEXT("SpinAngle")), FName(TEXT("InContact")) });
			Out = MoveTemp(Definition);
			return true;
		}

		return false;
	}
}

namespace CirrovaBuiltInModuleDefaults
{
	bool IsBuiltInType(const FName TypeId)
	{
		return FindBuiltInDefault(TypeId) != nullptr;
	}

	void GetBuiltInTypes(TArray<FName>& OutTypes)
	{
		OutTypes.Reset();
		for (const FCirrovaBuiltInModuleDefault& Entry : BuiltInDefaults)
		{
			OutTypes.Add(FName(Entry.TypeId));
		}
	}

	void ApplyBuiltInDefaults(const FName TypeId, FCirrovaResolvedModuleDefinition& InOut)
	{
		const FCirrovaBuiltInModuleDefault* Entry = FindBuiltInDefault(TypeId);
		if (!Entry)
		{
			return;
		}
		InOut.DisplayName = FText::FromString(Entry->DisplayName);
		InOut.Category = Entry->Category;
		InOut.Description = FText::FromString(Entry->Description);
	}

	bool TryBuildBuiltInDefinition(const FName TypeId, FCirrovaResolvedModuleDefinition& Out)
	{
		if (!BuildBuiltInTopologyDefinition(TypeId, Out))
		{
			return false;
		}
		ApplyBuiltInDefaults(TypeId, Out);
		return true;
	}
}
