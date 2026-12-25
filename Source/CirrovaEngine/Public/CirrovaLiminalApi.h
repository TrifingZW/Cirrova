#pragma once

#include <cstddef>

#include "CoreMinimal.h"

// liminal C ABI 绑定，与 ThirdParty/liminal/src/capi.rs 一一对应。
// 修改任何结构体布局或函数签名时须同步递增 LiminalAbiVersion 与 Rust 侧常量。
// 版本 7：执行模式与能力协商、稳定 ID 唯一性、状态快照与最近错误查询。
constexpr uint32 LiminalAbiVersion = 7;
// 契约见 ThirdParty/liminal/docs/adapter-contract.md。
// 使用前须先构建 Rust 静态库：cd ThirdParty/liminal && cargo build --release。

enum class ELiminalStatus : int32
{
	Ok = 0,
	InvalidHandle = 1,
	NodeNotFound = 2,
	PortNotFound = 3,
	SelfConnection = 4,
	DomainMismatch = 5,
	DirectionIncompatible = 6,
	CapacityReached = 7,
	CompileFailed = 8,
	WrongPayload = 9,
	IndexOutOfRange = 10,
	InvalidArgument = 11,
	ModuleTypeNotFound = 12,
	InvalidState = 13,
};

enum class ELiminalJointKind : int32
{
	Rigid = 0,
	Revolute = 1,
	PrismaticSpring = 2,
};

// 外部模块端口描述；数值与 Rust 侧 LiminalPortDescriptor 一一对应。
enum class ELiminalPortDomain : int32
{
	Rotational1D = 0,
	Spatial6DoF = 1,
	SignalScalar = 2,
	FluidFuel = 3,
};

enum class ELiminalPortDirection : int32
{
	Input = 0,
	Output = 1,
	Bidirectional = 2,
};

// 模块执行类别；liminal 只写入编译计划，具体执行由宿主负责。
enum class ELiminalExecutionClass : int32
{
	Signal = 0,
	Drivetrain1D = 1,
	SpatialJoint = 2,
	Effector = 3,
	Constraint = 4,
	Substance = 5,
	Presentation = 6,
	Composite = 7,
};

struct FLiminalPortDescriptor
{
	ELiminalPortDomain Domain;
	ELiminalPortDirection Direction;
	size_t MaxConnections;
};

// 编译计划中的模块实例元数据。
struct FLiminalModuleInfo
{
	uint64 Node;
	uint64 ModuleType;
	uint64 StableId;
	ELiminalExecutionClass ExecutionClass;
	size_t PortCount;
};

// 模块执行模式描述；端口索引指向模块类型声明的端口顺序。
// 64 位布局：RequiredCapabilities 偏移 0，RequiredPorts 8，RequiredPortCount 16，
// ForbiddenPorts 24，ForbiddenPortCount 32，ModeId 40，Priority 44，ClassMask 48，
// 结构体大小 56 字节。
struct FLiminalModeDescriptor
{
	uint64 RequiredCapabilities;
	const uint32* RequiredPorts;
	size_t RequiredPortCount;
	const uint32* ForbiddenPorts;
	size_t ForbiddenPortCount;
	uint32 ModeId;
	int32 Priority;
	uint32 ClassMask;
};

struct FLiminalVec3
{
	float X;
	float Y;
	float Z;
};

struct FLiminalTireForces
{
	float Longitudinal;
	float Lateral;
	// 摩擦对车轮的反作用力矩（N·m），不含滚动阻力。
	float WheelTorque;
};

// 轮胎模型参数：载荷敏感与滚动阻力非正值时关闭；静摩擦倍率非正值按 1 处理。
struct FLiminalTireModel
{
	float FrictionCoefficient;
	float LateralFrictionCoefficient;
	float LateralStiffness;
	float LoadSensitivity;
	float ReferenceLoad;
	float RollingResistance;
	float StaticFrictionScale;
};

// 约束式轮胎耦合的摩擦椭圆界与外部力（N）。
struct FLiminalTireConstraint
{
	// 纵向动摩擦上限（椭圆长轴界）。
	float LongitudinalLimit;
	// 侧向动摩擦上限（椭圆短轴界）。
	float LateralLimit;
	// 纵向静摩擦上限（低速/静止过渡）。
	float StaticLongitudinalLimit;
	// 侧向静摩擦上限（低速/静止过渡）。
	float StaticLateralLimit;
	// 侧向力（含低速速度阻尼，已按侧向动摩擦界裁剪）。
	float LateralForce;
	// 滚动阻力（逆向地面速度，不产生车轮反作用）。
	float RollingForce;
};

struct FLiminalJointDesc
{
	ELiminalJointKind Kind;
	FLiminalVec3 Axis;
	float Stiffness;
	float Damping;
	float RestLength;
	float MinLength;
	float MaxLength;
};

// 发动机全油门扭矩曲线采样点：归一化角速度与扭矩比例。
struct FLiminalEngineCurvePoint
{
	float SpeedRatio;
	float TorqueScale;
};

// 发动机参数：曲线为空时线性衰减；怠速与制动参数为 0 时关闭。
struct FLiminalEngineParams
{
	float MaxTorque;
	float MaxAngularVelocity;
	float Inertia;
	float IdleAngularVelocity;
	float IdleTorqueLimit;
	float EngineBrakingTorque;
	const FLiminalEngineCurvePoint* Curve;
	size_t CurveCount;
};

// 刚体变换：旋转分量顺序为 (x, y, z, w)。
struct FLiminalFrame
{
	FLiminalVec3 Translation;
	float Rotation[4];
};

struct FLiminalSignalOp
{
	uint64 SourcePort;
	uint64 TargetPort;
};

struct FLiminalSpatialLink
{
	uint64 Parent;
	uint64 Child;
	FLiminalJointDesc Joint;
	uint64 ControlPort;
	uint32 HasControl;
	FLiminalFrame RestPose;
	FLiminalFrame PoseInRoot;
};

using FLiminalVehicleHandle = void*;

// 布局校验：Rust 侧为 #[repr(C)]，字段偏移必须与 C++ 侧一致。
static_assert(sizeof(FLiminalVec3) == 12, "FLiminalVec3 布局漂移");
static_assert(sizeof(FLiminalTireForces) == 12, "FLiminalTireForces 布局漂移");
static_assert(sizeof(FLiminalTireModel) == 28, "FLiminalTireModel 布局漂移");
static_assert(sizeof(FLiminalTireConstraint) == 24, "FLiminalTireConstraint 布局漂移");
static_assert(sizeof(FLiminalJointDesc) == 36, "FLiminalJointDesc 布局漂移");
static_assert(sizeof(FLiminalEngineCurvePoint) == 8, "FLiminalEngineCurvePoint 布局漂移");
static_assert(sizeof(FLiminalFrame) == 28, "FLiminalFrame 布局漂移");
static_assert(sizeof(FLiminalSignalOp) == 16, "FLiminalSignalOp 布局漂移");
static_assert(offsetof(FLiminalSpatialLink, Joint) == 16, "FLiminalSpatialLink.Joint 偏移漂移");
static_assert(sizeof(FLiminalPortDescriptor) == 16, "FLiminalPortDescriptor 布局漂移");
static_assert(sizeof(FLiminalModuleInfo) == 40, "FLiminalModuleInfo 布局漂移");
static_assert(offsetof(FLiminalModuleInfo, Node) == 0, "FLiminalModuleInfo.Node 偏移漂移");
static_assert(offsetof(FLiminalModuleInfo, ModuleType) == 8, "FLiminalModuleInfo.ModuleType 偏移漂移");
static_assert(offsetof(FLiminalModuleInfo, StableId) == 16, "FLiminalModuleInfo.StableId 偏移漂移");
static_assert(offsetof(FLiminalModuleInfo, ExecutionClass) == 24, "FLiminalModuleInfo.ExecutionClass 偏移漂移");
static_assert(offsetof(FLiminalModuleInfo, PortCount) == 32, "FLiminalModuleInfo.PortCount 偏移漂移");
static_assert(offsetof(FLiminalPortDescriptor, Domain) == 0, "FLiminalPortDescriptor.Domain 偏移漂移");
static_assert(offsetof(FLiminalPortDescriptor, Direction) == 4, "FLiminalPortDescriptor.Direction 偏移漂移");
static_assert(offsetof(FLiminalPortDescriptor, MaxConnections) == 8, "FLiminalPortDescriptor.MaxConnections 偏移漂移");
static_assert(sizeof(FLiminalModeDescriptor) == 56, "FLiminalModeDescriptor 布局漂移");
static_assert(offsetof(FLiminalModeDescriptor, RequiredCapabilities) == 0, "FLiminalModeDescriptor.RequiredCapabilities 偏移漂移");
static_assert(offsetof(FLiminalModeDescriptor, RequiredPorts) == 8, "FLiminalModeDescriptor.RequiredPorts 偏移漂移");
static_assert(offsetof(FLiminalModeDescriptor, RequiredPortCount) == 16, "FLiminalModeDescriptor.RequiredPortCount 偏移漂移");
static_assert(offsetof(FLiminalModeDescriptor, ForbiddenPorts) == 24, "FLiminalModeDescriptor.ForbiddenPorts 偏移漂移");
static_assert(offsetof(FLiminalModeDescriptor, ForbiddenPortCount) == 32, "FLiminalModeDescriptor.ForbiddenPortCount 偏移漂移");
static_assert(offsetof(FLiminalModeDescriptor, ModeId) == 40, "FLiminalModeDescriptor.ModeId 偏移漂移");
static_assert(offsetof(FLiminalModeDescriptor, Priority) == 44, "FLiminalModeDescriptor.Priority 偏移漂移");
static_assert(offsetof(FLiminalModeDescriptor, ClassMask) == 48, "FLiminalModeDescriptor.ClassMask 偏移漂移");
static_assert(sizeof(FLiminalEngineParams) == 40, "FLiminalEngineParams 布局漂移");
static_assert(offsetof(FLiminalEngineParams, Curve) == 24, "FLiminalEngineParams.Curve 偏移漂移");
static_assert(offsetof(FLiminalSpatialLink, ControlPort) == 56, "FLiminalSpatialLink.ControlPort 偏移漂移");
static_assert(offsetof(FLiminalSpatialLink, HasControl) == 64, "FLiminalSpatialLink.HasControl 偏移漂移");
static_assert(offsetof(FLiminalSpatialLink, RestPose) == 68, "FLiminalSpatialLink.RestPose 偏移漂移");
static_assert(offsetof(FLiminalSpatialLink, PoseInRoot) == 96, "FLiminalSpatialLink.PoseInRoot 偏移漂移");
static_assert(sizeof(FLiminalSpatialLink) == 128, "FLiminalSpatialLink 布局漂移");

extern "C" {
uint32 liminal_abi_version();
FLiminalVehicleHandle liminal_vehicle_new();
void liminal_vehicle_free(FLiminalVehicleHandle Vehicle);
// 分叉拓扑与类型注册表，不继承运行载荷；返回独立句柄，失败时为空。
FLiminalVehicleHandle liminal_vehicle_fork_topology(FLiminalVehicleHandle Source);
// 仅在同源、已编译且不同的句柄间继承共有端口的载荷，不修改 Source。
ELiminalStatus liminal_vehicle_inherit_payloads(FLiminalVehicleHandle Target, FLiminalVehicleHandle Source);

ELiminalStatus liminal_vehicle_add_cockpit(FLiminalVehicleHandle Vehicle, uint64* OutNode);
ELiminalStatus liminal_vehicle_add_engine(
	FLiminalVehicleHandle Vehicle,
	float MaxTorque,
	float MaxAngularVelocity,
	float Inertia,
	uint64* OutNode
);
ELiminalStatus liminal_vehicle_add_engine_with_params(
	FLiminalVehicleHandle Vehicle,
	const FLiminalEngineParams* Params,
	uint64* OutNode
);
ELiminalStatus liminal_vehicle_add_gearbox(
	FLiminalVehicleHandle Vehicle,
	const float* Ratios,
	size_t RatioCount,
	float Inertia,
	uint64* OutNode
);
ELiminalStatus liminal_vehicle_add_axle(
	FLiminalVehicleHandle Vehicle,
	size_t OutputCount,
	float Inertia,
	uint64* OutNode
);
ELiminalStatus liminal_vehicle_add_differential(
	FLiminalVehicleHandle Vehicle,
	size_t OutputCount,
	float MaxTorque,
	float Inertia,
	uint64* OutNode
);
ELiminalStatus liminal_vehicle_add_wheel(
	FLiminalVehicleHandle Vehicle,
	float Inertia,
	float FrictionTorque,
	float Radius,
	uint64* OutNode
);
ELiminalStatus liminal_vehicle_add_brake(FLiminalVehicleHandle Vehicle, float MaxTorque, uint64* OutNode);
ELiminalStatus liminal_vehicle_add_clutch(
	FLiminalVehicleHandle Vehicle,
	float MaxTorque,
	float Inertia,
	uint64* OutNode
);
ELiminalStatus liminal_vehicle_add_chassis(
	FLiminalVehicleHandle Vehicle,
	const FLiminalFrame* Mounts,
	size_t MountCount,
	uint64* OutNode
);
ELiminalStatus liminal_vehicle_add_suspension(
	FLiminalVehicleHandle Vehicle,
	float Stiffness,
	float Damping,
	float RestLength,
	float MinLength,
	float MaxLength,
	uint64* OutNode
);
ELiminalStatus liminal_vehicle_add_knuckle(FLiminalVehicleHandle Vehicle, float MaxBrakeTorque, uint64* OutNode);
ELiminalStatus liminal_vehicle_add_splitter(FLiminalVehicleHandle Vehicle, size_t OutputCount, uint64* OutNode);
// 添加宿主定义的外部模块；端口由调用方声明，库不解释模块行为。
ELiminalStatus liminal_vehicle_add_external_module(
	FLiminalVehicleHandle Vehicle,
	uint64 ModuleType,
	const FLiminalPortDescriptor* Descriptors,
	size_t DescriptorCount,
	uint64* OutNode
);
// 注册模块类型；同 ID 重复注册以最后一次为准。
ELiminalStatus liminal_vehicle_register_module_type(
	FLiminalVehicleHandle Vehicle,
	uint64 ModuleType,
	ELiminalExecutionClass ExecutionClass,
	const FLiminalPortDescriptor* Descriptors,
	size_t DescriptorCount
);
// 按已注册类型添加模块实例。
ELiminalStatus liminal_vehicle_add_module(
	FLiminalVehicleHandle Vehicle,
	uint64 ModuleType,
	uint64 StableId,
	uint64* OutNode
);
// 编译计划中的模块数量；需先重新编译。
ELiminalStatus liminal_vehicle_module_count(FLiminalVehicleHandle Vehicle, size_t* OutCount);
// 读取编译计划中的模块元数据；需先重新编译。
ELiminalStatus liminal_vehicle_module(
	FLiminalVehicleHandle Vehicle,
	size_t Index,
	FLiminalModuleInfo* OutInfo
);
// 为已注册模块类型添加或替换执行模式；缺失类型返回 ModuleTypeNotFound，空指针或字段非法返回 InvalidArgument。
ELiminalStatus liminal_vehicle_register_module_mode(
	FLiminalVehicleHandle Vehicle,
	uint64 ModuleType,
	const FLiminalModeDescriptor* Mode
);
// 设置宿主能力位；需重新编译后参与模式解析。
ELiminalStatus liminal_vehicle_set_capabilities(FLiminalVehicleHandle Vehicle, uint64 Capabilities);
// 查询编译计划中模块解析出的模式 ID 与类别掩码；未声明显式模式时模式 ID 为 0。
ELiminalStatus liminal_vehicle_module_mode(
	FLiminalVehicleHandle Vehicle,
	size_t Index,
	uint32* OutModeId,
	uint32* OutClassMask
);
// 读取最近一次编译/步进失败的错误文本，返回不含结尾 NUL 的所需字节数；
// Buffer 为空且 Capacity 为 0 时仅查询长度；无效句柄返回 0。
size_t liminal_vehicle_last_error(FLiminalVehicleHandle Vehicle, char* Buffer, size_t Capacity);
// 查询当前状态快照的字节长度。
ELiminalStatus liminal_vehicle_state_blob_size(FLiminalVehicleHandle Vehicle, size_t* OutSize);
// 导出当前状态快照；Buffer 为空或 Capacity 小于所需大小时返回 InvalidArgument。
ELiminalStatus liminal_vehicle_export_state(
	FLiminalVehicleHandle Vehicle,
	uint8* Buffer,
	size_t Capacity,
	size_t* OutWritten
);
// 导入状态快照；解码或结构校验失败返回 InvalidState，不修改运行载荷。
ELiminalStatus liminal_vehicle_import_state(
	FLiminalVehicleHandle Vehicle,
	const uint8* Data,
	size_t Size
);

ELiminalStatus liminal_vehicle_port_count(FLiminalVehicleHandle Vehicle, uint64 Node, size_t* OutCount);
ELiminalStatus liminal_vehicle_port(FLiminalVehicleHandle Vehicle, uint64 Node, size_t Index, uint64* OutPort);
ELiminalStatus liminal_vehicle_connect(
	FLiminalVehicleHandle Vehicle,
	uint64 SourcePort,
	uint64 TargetPort,
	uint64* OutEdge
);
ELiminalStatus liminal_vehicle_disconnect(FLiminalVehicleHandle Vehicle, uint64 Edge);
ELiminalStatus liminal_vehicle_remove_node(FLiminalVehicleHandle Vehicle, uint64 Node);

int32 liminal_vehicle_is_dirty(FLiminalVehicleHandle Vehicle);
ELiminalStatus liminal_vehicle_recompile(FLiminalVehicleHandle Vehicle);
/** 同步信号（必要时先重编译），不积分、不消费待施加的扭矩。 */
ELiminalStatus liminal_vehicle_sync_signals(FLiminalVehicleHandle Vehicle);
ELiminalStatus liminal_vehicle_step(FLiminalVehicleHandle Vehicle, float Dt);

ELiminalStatus liminal_vehicle_write_signal(FLiminalVehicleHandle Vehicle, uint64 Port, float Value);
ELiminalStatus liminal_vehicle_write_torque(FLiminalVehicleHandle Vehicle, uint64 Port, float Torque);
ELiminalStatus liminal_vehicle_read_signal(FLiminalVehicleHandle Vehicle, uint64 Port, float* OutValue);
ELiminalStatus liminal_vehicle_read_omega(FLiminalVehicleHandle Vehicle, uint64 Port, float* OutOmega);
// 轮端等效转动惯量（kg·m²），包含传动链折算惯量；端口不在动力岛内时返回 PortNotFound。
ELiminalStatus liminal_vehicle_effective_inertia(
	FLiminalVehicleHandle Vehicle,
	uint64 Port,
	float* OutInertia
);

ELiminalStatus liminal_vehicle_signal_op_count(FLiminalVehicleHandle Vehicle, size_t* OutCount);
ELiminalStatus liminal_vehicle_signal_op(FLiminalVehicleHandle Vehicle, size_t Index, FLiminalSignalOp* OutOp);
ELiminalStatus liminal_vehicle_spatial_link_count(FLiminalVehicleHandle Vehicle, size_t* OutCount);
ELiminalStatus liminal_vehicle_spatial_link(FLiminalVehicleHandle Vehicle, size_t Index, FLiminalSpatialLink* OutLink);

// 轮胎冲量解：LateralSpeed 为接触点侧向相对速度（m/s），用于低速侧向保持。
FLiminalTireForces liminal_tire_impulse_forces(
	const FLiminalTireModel* Model,
	float AngularVelocity,
	float GroundSpeed,
	float Radius,
	float WheelInertia,
	float SlipAngle,
	float LateralSpeed,
	float NormalForce,
	float Dt
);
float liminal_suspension_force(float Stiffness, float Damping, float Compression, float CompressionVelocity);
float liminal_anti_roll_force(float Stiffness, float CompressionA, float CompressionB);
// 约束式轮胎耦合：Sideslip 为侧偏角（弧度），LateralSpeed 与 GroundSpeed 为接触点相对速度（m/s）。
FLiminalTireConstraint liminal_tire_constraint(
	const FLiminalTireModel* Model,
	float GroundSpeed,
	float Sideslip,
	float LateralSpeed,
	float NormalForce
);
}
