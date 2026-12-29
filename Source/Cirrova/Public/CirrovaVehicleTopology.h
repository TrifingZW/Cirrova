#pragma once

#include "CoreMinimal.h"
#include "CirrovaContainerCompiler.h"
#include "CirrovaContainerGraph.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaOutputContract.h"

/**
 * 可编程载具拓扑：标准车预设生成器与显式整车图输入共用同一数据模型和编译器。
 *
 * 拓扑只描述节点、命名端口连接、提供者表、观测与输出声明，不持有 UObject；
 * 物理求解仍由容器图与现有仿真路径完成。
 */
namespace CirrovaTopology
{
	/** 拓扑节点种类；与容器内置单元一一对应。 */
	enum class ENodeKind : uint8
	{
		Chassis,
		Suspension,
		Knuckle,
		Wheel,
		Cockpit,
		Engine,
		Motor,
		Clutch,
		Gearbox,
		PtoTap,
		Axle,
		Differential,
		CenterAxle,
		CenterDifferential,
		TrackPair,
		Track,
		SignalSplitter,
	};

	/** 提供者种类：把角色/职责解析到具体拓扑节点。 */
	enum class EProviderKind : uint8
	{
		Chassis,
		WheelEnd,
		PowerSource,
		Input,
		Gearbox,
		Clutch,
		Axle,
		Pto,
		Track,
		Module,
	};

	/** 观测来源类型。 */
	enum class EObservationKind : uint8
	{
		RotationalOmega,
		RotationalAngle,
		ScalarSignal,
	};

	enum class EDiagnosticSeverity : uint8
	{
		Info,
		Warning,
		Error,
	};

	/** 拓扑节点声明；各字段按 Kind 使用，非法或无关字段被忽略。 */
	struct FCirrovaNodeSpec
	{
		FName StableId;
		ENodeKind Kind = ENodeKind::Chassis;

		// 底盘挂点（米，底盘局部；顺序对应挂点端口 mount0..N）。
		TArray<FVector> MountTranslationsM;

		// 悬挂。
		float Stiffness = 0.0f;
		float Damping = 0.0f;
		float RestLength = 0.0f;
		float MinLength = 0.0f;
		float MaxLength = 0.0f;

		// 车轮。
		float WheelInertia = 0.0f;
		float WheelFrictionTorque = 0.0f;
		float RadiusM = 0.0f;
		float MaxOmegaRadPerSec = 0.0f;

		// 制动器/转向节/离合器/差速器共用最大扭矩。
		float MaxTorque = 0.0f;

		// 动力源。
		bool bMotor = false;
		float EngineMaxTorque = 0.0f;
		float EngineMaxAngularVelocity = 0.0f;
		float EngineInertia = 0.0f;
		float IdleAngularVelocity = 0.0f;
		float IdleTorqueLimit = 0.0f;
		float EngineBrakingTorque = 0.0f;
		struct FTorqueCurvePoint
		{
			float SpeedRatio = 0.0f;
			float TorqueScale = 0.0f;
		};
		TArray<FTorqueCurvePoint> TorqueCurve;
		float MotorMaxRPM = 0.0f;
		float MotorInertia = 0.0f;

		// 变速箱。
		TArray<float> ForwardRatios;
		TArray<float> ReverseRatios;
		float FinalDriveRatio = 1.0f;
		float GearboxInertia = 0.0f;

		// 轴/差速器/取力轴。
		int32 OutputCount = 0;
		bool bDifferential = false;
		float DifferentialMaxTorque = 0.0f;
		float AxleInertia = 0.0f;
		bool bSpeedRatioMode = false;
		float LimitedSlipRatio = 1.4f;
		float LeftRightSplit = 0.5f;
		TArray<float> OutputWeights;

		// 履带。
		TArray<float> WheelRatios;
		float TrackInertia = 0.0f;
		float TrackMaxBrakeTorque = 0.0f;

		// 信号分发。
		int32 SignalOutputCount = 0;
	};

	/** 具名端口边：按稳定节点 ID 与端口名连接。 */
	struct FCirrovaEdgeSpec
	{
		FName StableId;
		FName SourceNode;
		FName SourcePort;
		FName TargetNode;
		FName TargetPort;
	};

	/** 提供者表条目：把角色/职责解析到拓扑节点，并可选标记主仪表/主驱动源。 */
	struct FCirrovaProviderEntry
	{
		FName Role;
		EProviderKind Kind = EProviderKind::Chassis;
		FName Node;
		int64 StableId = 0;
		bool bPrimary = false;
	};

	/** 只读观测声明：按稳定键读取指定节点端口，不增加机械边或端口容量占用。 */
	struct FCirrovaObservationSpec
	{
		FName StableKey;
		FName Node;
		FName Port;
		EObservationKind Kind = EObservationKind::RotationalOmega;
		ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;
		ECirrovaOutputUnit Unit = ECirrovaOutputUnit::RadiansPerSecond;
		bool bPrimaryTachometer = false;
		bool bContinuous = true;
	};

	/** 输出声明：供 GT 计划/表现消费，不要求 PT 分配 UObject。 */
	struct FCirrovaOutputSpec
	{
		FName StableKey;
		ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;
		ECirrovaOutputUnit Unit = ECirrovaOutputUnit::None;
		bool bContinuous = true;
		bool bRequiresConnection = false;
		FString Semantics;
	};

	/** 宿主机械锚点声明：把锚点名称解析到拓扑端口（例如 PTO 输出）。 */
	struct FCirrovaAnchorSpec
	{
		FName Name;
		FName Node;
		FName Port;
	};

	/** 网络/快照旋转状态稳定键别名；标准预设沿用既有键名。 */
	struct FCirrovaRotationAliasSpec
	{
		FString StableKey;
		FName Node;
		FName Port;
	};

	/** 完整拓扑输入：标准预设生成器与显式整车图都产出此结构。 */
	struct FCirrovaVehicleTopologySpec
	{
		/** 提供者表；决定角色、动力源与主仪表的解析。 */
		TArray<FCirrovaProviderEntry> Providers;
		TArray<FCirrovaNodeSpec> Nodes;
		TArray<FCirrovaEdgeSpec> Edges;
		TArray<FCirrovaObservationSpec> Observations;
		TArray<FCirrovaOutputSpec> Outputs;
		TArray<FCirrovaAnchorSpec> Anchors;
		TArray<FCirrovaRotationAliasSpec> RotationAliases;
		/** 多动力源时必须显式指定主仪表/主驱动源节点；单源可留空自动解析。 */
		FName PrimaryPowerSource;
		bool bTracked = false;
	};

	/** 标准车预设参数：由组件现有配置归一化后输入，不依赖 UObject。 */
	struct FCirrovaPresetWheel
	{
		int32 ActiveIndex = INDEX_NONE;
		int32 ConfigIndex = INDEX_NONE;
		int32 StableId = 0;
		FVector MountTranslationM = FVector::ZeroVector;
		float RadiusM = 0.35f;
		float WheelInertia = 0.0f;
		float FrictionTorque = 0.0f;
		float MaxOmegaRadPerSec = 0.0f;
		float KnuckleBrakeTorque = 0.0f;
		float SuspensionStiffness = 0.0f;
		float SuspensionDamping = 0.0f;
		float SuspensionRestLength = 0.0f;
		float SuspensionMinLength = 0.0f;
		float SuspensionMaxLength = 0.0f;
		bool bSteerable = false;
	};

	struct FCirrovaPresetAxle
	{
		int32 StableId = 0;
		int32 ConfigIndex = 0;
		bool bDriven = false;
		bool bDifferential = true;
		float DifferentialMaxTorque = 100.0f;
		float AxleInertia = 0.5f;
		float TorqueWeight = 1.0f;
		bool bSpeedRatioMode = false;
		float LimitedSlipRatio = 1.4f;
		float LeftRightSplit = 0.5f;
		/** 活跃车轮索引（对应 FCirrovaPresetWheel::ActiveIndex）。 */
		TArray<int32> ActiveWheelIndices;
	};

	struct FCirrovaPresetPowerSource
	{
		bool bUseMotor = false;
		float EngineMaxTorque = 0.0f;
		float EngineMaxAngularVelocity = 0.0f;
		float EngineInertia = 0.0f;
		float IdleAngularVelocity = 0.0f;
		float IdleTorqueLimit = 0.0f;
		float EngineBrakingTorque = 0.0f;
		TArray<FCirrovaNodeSpec::FTorqueCurvePoint> TorqueCurve;
		float MotorMaxTorque = 0.0f;
		float MotorMaxRPM = 0.0f;
		float MotorInertia = 0.0f;
	};

	struct FCirrovaPresetTrack
	{
		int32 StableId = 0;
		int32 Side = 0;
		float DifferentialRatio = 6.0f;
		float InertiaKgM2 = 10.0f;
		float AngularDamping = 0.5f;
		float MaxBrakeTorqueNm = 15000.0f;
		float DrivenRadiusM = 0.35f;
		/** 履带覆盖的活跃轮索引（WheelRatios 同序）。 */
		TArray<int32> ActiveWheelIndices;
		TArray<float> WheelRatios;
	};

	struct FCirrovaStandardPresetParams
	{
		TArray<FCirrovaPresetWheel> Wheels;
		TArray<FCirrovaPresetAxle> DrivenAxles;
		FCirrovaPresetPowerSource PowerSource;
		bool bUseClutch = false;
		float ClutchMaxTorque = 0.0f;
		TArray<float> ForwardRatios;
		TArray<float> ReverseRatios;
		float FinalDriveRatio = 1.0f;
		float GearboxInertia = 0.0f;
		bool bUseCenterDifferential = true;
		float CenterDifferentialMaxTorque = 0.0f;
		float CenterAxleInertia = 0.0f;
		bool bTracked = false;
		TArray<FCirrovaPresetTrack> Tracks;
	};

	/** 拓扑诊断：包含错误码、定位节点/端口、预期/实际与建议动作。 */
	struct FCirrovaTopologyDiagnostic
	{
		EDiagnosticSeverity Severity = EDiagnosticSeverity::Error;
		FName Code;
		FName Node;
		FName Port;
		FName OtherNode;
		FName OtherPort;
		FString Expected;
		FString Actual;
		FString Message;
		FString SuggestedAction;

		bool IsError() const { return Severity == EDiagnosticSeverity::Error; }
	};

	/** 编译后只读观测（GT 计划）。 */
	struct FCirrovaGtObservation
	{
		FName StableKey;
		FName Node;
		FName Port;
		EObservationKind Kind = EObservationKind::RotationalOmega;
		ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;
		ECirrovaOutputUnit Unit = ECirrovaOutputUnit::RadiansPerSecond;
		bool bPrimaryTachometer = false;
		bool bContinuous = true;
	};

	/** GT 计划中的模块输出声明。 */
	struct FCirrovaGtModuleOutput
	{
		FName ModuleType;
		FName Key;
		ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;
		ECirrovaOutputUnit Unit = ECirrovaOutputUnit::None;
		bool bContinuous = true;
		bool bRequiresConnection = false;
	};

	/** GT 计划中的表现项摘要：只保留索引与类型，不持有 UObject 目标指针。 */
	struct FCirrovaGtPresentationEntry
	{
		int32 BindingIndex = INDEX_NONE;
		FName BindingName;
		FName RoleName;
		/** ECirrovaPresentationSource 的稳定值。 */
		uint8 Source = 0;
		/** ECirrovaPresentationTargetKind 的稳定值。 */
		uint8 TargetKind = 0;
		bool bEnabled = true;
	};

	/** GT 计划中的行为槽位声明；未绑定行为模板时为空表。 */
	struct FCirrovaGtBehaviorSlot
	{
		FName BehaviorId;
		FName TemplateId;
		FName ModuleType;
		int64 ModuleStableId = 0;
		int32 Order = 0;
		bool bRequiresPhysicsModule = true;
		bool bActive = false;
	};

	/** 纯 GT 计划：只读观测、输出声明、表现项摘要与行为槽位；不进入 PT 快照。 */
	struct FCirrovaGtPlan
	{
		uint64 Revision = 0;
		uint64 LayoutId = 0;
		TArray<FCirrovaGtObservation> Observations;
		TArray<FCirrovaOutputSpec> Outputs;
		TArray<FCirrovaGtModuleOutput> ModuleOutputs;
		TArray<FCirrovaGtPresentationEntry> Presentation;
		TArray<FCirrovaGtBehaviorSlot> Behaviors;
		TArray<FName> CapabilityDependencies;
	};

	/** GT 消费的观测样本：带有效位、采样阶段与单位；缺失不等于零。 */
	struct FCirrovaObservationSample
	{
		FName StableKey;
		float Value = 0.0f;
		bool bValid = false;
		ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;
		ECirrovaOutputUnit Unit = ECirrovaOutputUnit::None;
	};

	/** PT 采样描述：仅含数值端口与单位/阶段，不含 UObject 或字段路径。 */
	struct FCirrovaPtSampleBinding
	{
		FName StableKey;
		CirrovaContainer::FPortId Port;
		EObservationKind Kind = EObservationKind::RotationalOmega;
		ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;
		ECirrovaOutputUnit Unit = ECirrovaOutputUnit::RadiansPerSecond;
		bool bValidOnlyWhenConnected = false;
	};

	/** 编译结果：稳定 ID 到容器句柄的绑定、诊断、GT 计划与 PT 采样描述。 */
	struct CIRROVA_API FCirrovaCompiledTopology
	{
		bool bSuccess = false;
		TArray<FCirrovaTopologyDiagnostic> Diagnostics;
		TArray<FCirrovaProviderEntry> Providers;
		TMap<FName, CirrovaContainer::FNodeId> NodeIds;
		TMap<FString, CirrovaContainer::FPortId> PortIds;
		TArray<FCirrovaGtObservation> Observations;
		TArray<FCirrovaOutputSpec> Outputs;
		TArray<FCirrovaPtSampleBinding> PtSampleBindings;
		TMap<FName, CirrovaContainer::FPortId> AnchorPorts;
		TArray<FCirrovaRotationAliasSpec> RotationAliases;
		TArray<FName> DrivenWheelNodes;
		TArray<FName> PowerSourceNodes;
		TArray<FName> PowerSourceRoles;
		FName PrimaryPowerSourceNode;
		CirrovaContainer::FPortId PrimaryTachometerPort;
		CirrovaContainer::FCompiledVehicle Compiled;
		bool bTracked = false;
		bool bHasGearbox = false;
		bool bHasClutch = false;

		const CirrovaContainer::FNodeId* FindNode(FName Node) const { return NodeIds.Find(Node); }
		const CirrovaContainer::FPortId* FindPort(FName Node, FName Port) const;
		CirrovaContainer::FNodeId Node(FName StableId) const;
		CirrovaContainer::FPortId Port(FName StableId, FName Port) const;
		bool HasErrors() const;
		const FCirrovaTopologyDiagnostic* FirstError() const;
	};

	/** 标准车预设生成器：输出与显式图相同的 FCirrovaVehicleTopologySpec。 */
	CIRROVA_API FCirrovaVehicleTopologySpec GenerateStandardPreset(const FCirrovaStandardPresetParams& Params);

	/**
	 * 把拓扑规格写入图并编译；两种入口共用。
	 * 失败时返回 false，Out 包含全部诊断；写入 Graph 的节点在失败时仍保留（调用方丢弃）。
	 */
	CIRROVA_API bool CompileTopology(
		const FCirrovaVehicleTopologySpec& Spec,
		CirrovaContainer::FGraph& Graph,
		uint64 Capabilities,
		FCirrovaCompiledTopology& Out,
		bool bCompileGraph = true
	);

	/** 在临时图上验证拓扑规格；不修改外部状态。 */
	CIRROVA_API bool ValidateTopology(
		const FCirrovaVehicleTopologySpec& Spec,
		uint64 Capabilities,
		FCirrovaCompiledTopology& Out
	);

	/** 稳定端口键格式：Node.Port。 */
	CIRROVA_API FString MakePortKey(FName Node, FName Port);
}

// 顶层短名别名，供运行时/组件/装配头文件跨模块引用而不污染命名空间。
using FCirrovaVehicleTopologySpec = CirrovaTopology::FCirrovaVehicleTopologySpec;
using FCirrovaTopologyDiagnostic = CirrovaTopology::FCirrovaTopologyDiagnostic;
using FCirrovaCompiledTopology = CirrovaTopology::FCirrovaCompiledTopology;
using FCirrovaGtObservation = CirrovaTopology::FCirrovaGtObservation;
using FCirrovaGtModuleOutput = CirrovaTopology::FCirrovaGtModuleOutput;
using FCirrovaGtPresentationEntry = CirrovaTopology::FCirrovaGtPresentationEntry;
using FCirrovaGtBehaviorSlot = CirrovaTopology::FCirrovaGtBehaviorSlot;
using FCirrovaGtPlan = CirrovaTopology::FCirrovaGtPlan;
using FCirrovaObservationSample = CirrovaTopology::FCirrovaObservationSample;
using FCirrovaPtSampleBinding = CirrovaTopology::FCirrovaPtSampleBinding;
using FCirrovaOutputSpec = CirrovaTopology::FCirrovaOutputSpec;
using FCirrovaNodeSpec = CirrovaTopology::FCirrovaNodeSpec;
using FCirrovaEdgeSpec = CirrovaTopology::FCirrovaEdgeSpec;
using FCirrovaProviderEntry = CirrovaTopology::FCirrovaProviderEntry;
using FCirrovaObservationSpec = CirrovaTopology::FCirrovaObservationSpec;
using FCirrovaAnchorSpec = CirrovaTopology::FCirrovaAnchorSpec;
using FCirrovaRotationAliasSpec = CirrovaTopology::FCirrovaRotationAliasSpec;
using FCirrovaStandardPresetParams = CirrovaTopology::FCirrovaStandardPresetParams;
using FCirrovaPresetWheel = CirrovaTopology::FCirrovaPresetWheel;
using FCirrovaPresetAxle = CirrovaTopology::FCirrovaPresetAxle;
