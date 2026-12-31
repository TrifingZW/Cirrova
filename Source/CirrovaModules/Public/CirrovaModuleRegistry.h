#pragma once

#include "CoreMinimal.h"
#include "CirrovaContainerTypes.h"
#include "CirrovaModule.h"
#include "CirrovaModuleConfig.h"
#include "CirrovaOutputContract.h"

using FCirrovaModuleFactory = TFunction<
	TUniquePtr<FCirrovaModuleExecutor>(const FCirrovaModuleConfig&)
>;

/**
 * 宿主能力位：模块只声明所需能力，由宿主统一提供，与容器能力掩码一致。
 * `Drivetrain1D` 表示宿主支持容器一维轴端口与负载注入。
 */
namespace CirrovaHostCapability
{
	inline constexpr uint64 None = 0;
	inline constexpr uint64 EffectorForce = 1ULL << 0;
	inline constexpr uint64 EffectorImpulse = 1ULL << 1;
	inline constexpr uint64 NativeSuspension = 1ULL << 2;
	inline constexpr uint64 TireConstraint = 1ULL << 3;
	inline constexpr uint64 NativeConstraint = 1ULL << 4;
	inline constexpr uint64 ContactQuery = 1ULL << 5;
	inline constexpr uint64 Drivetrain1D = 1ULL << 6;
	inline constexpr uint64 Default = EffectorForce | NativeSuspension | TireConstraint | ContactQuery
		| Drivetrain1D;
	inline constexpr uint64 All = EffectorForce | EffectorImpulse | NativeSuspension | TireConstraint
		| NativeConstraint | ContactQuery | Drivetrain1D;
}

/**
 * 模块端口描述；索引即容器模块类型的端口声明顺序。
 * `Name` 与图文档边的端口名一致（当前效应器的端口 0 为 `Trigger`）。
 */
struct CIRROVAMODULES_API FCirrovaPortSchema
{
	CirrovaContainer::EDomain Domain = CirrovaContainer::EDomain::SignalScalar;
	CirrovaContainer::EDirection Direction = CirrovaContainer::EDirection::Input;
	int32 MaxConnections = 1;
	/** 图端口名；必须非空且在模块类型内唯一。 */
	FName Name = NAME_None;
};

/** 执行模式描述；端口索引指向模块类型的端口声明顺序。特异度由所需端口数量决定。 */
struct CIRROVAMODULES_API FCirrovaModeSchema
{
	uint32 ModeId = 0;
	int32 Priority = 0;
	/** 执行类别位掩码；位值对应 CirrovaContainer::EExecutionClass。 */
	uint32 ClassMask = 0;
	uint64 RequiredCapabilities = 0;
	TArray<int32> RequiredPorts;
	TArray<int32> ForbiddenPorts;
};

/** 模块参数类型；当前仅支持有限 float，保留类型枚举供后续 UI 与序列化。 */
enum class ECirrovaParameterType : uint8
{
	Float = 0,
};

/** 模块参数 schema；缺失键采用 DefaultValue，未知键、非有限值与越界值拒绝。 */
struct CIRROVAMODULES_API FCirrovaParameterSchema
{
	FName Name;
	ECirrovaParameterType Type = ECirrovaParameterType::Float;
	float DefaultValue = 0.0f;
	float MinValue = 0.0f;
	float MaxValue = 0.0f;
	/** true 时下界排他（值必须严格大于 MinValue）。 */
	bool bExclusiveMin = false;
	/** true 时上界排他（值必须严格小于 MaxValue）。 */
	bool bExclusiveMax = false;
	FString Unit;
	FString Description;

	FCirrovaParameterSchema() = default;
	FCirrovaParameterSchema(
		const FName InName,
		const float InDefault,
		const float InMin,
		const float InMax,
		const TCHAR* InUnit = TEXT(""),
		const TCHAR* InDescription = TEXT(""),
		const bool bInExclusiveMin = false,
		const bool bInExclusiveMax = false
	)
		: Name(InName)
		, Type(ECirrovaParameterType::Float)
		, DefaultValue(InDefault)
		, MinValue(InMin)
		, MaxValue(InMax)
		, bExclusiveMin(bInExclusiveMin)
		, bExclusiveMax(bInExclusiveMax)
		, Unit(InUnit)
		, Description(InDescription)
	{
	}
};

/** 模块类型描述符：端口、执行模式与参数 schema 的唯一声明来源。 */
struct CIRROVAMODULES_API FCirrovaModuleTypeDescriptor
{
	FName TypeId;
	uint64 GraphTypeId = 0;
	CirrovaContainer::EExecutionClass ExecutionClass = CirrovaContainer::EExecutionClass::Effector;
	TArray<FCirrovaPortSchema> Ports;
	TArray<FCirrovaModeSchema> Modes;
	TArray<FCirrovaParameterSchema> Parameters;
	/** 模块公开输出声明；GT 计划直接读取，PT 只接收采样描述。 */
	TArray<FCirrovaModuleOutputSchema> Outputs;

	/**
	 * 构造保持现有语义的信号效应器描述符：端口 0 为名为 `Trigger` 的单容量标量触发输入，
	 * 模式 1 在宿主具备 `EffectorForce` 能力时解析为 `Effector`。
	 */
	static FCirrovaModuleTypeDescriptor SignalEffector(FName InTypeId, uint64 InGraphTypeId);
};

/**
 * 模块类型注册表。
 *
 * 注册在游戏线程完成；运行态创建也只发生在组合体构建阶段。注册表不持有 UObject。
 * 内置模块由 CirrovaModules 启动时注册，游戏/第三方模块可在自身模块启动时追加。
 */
class CIRROVAMODULES_API FCirrovaModuleRegistry
{
public:
	static FCirrovaModuleRegistry& Get();


	/** 注册带端口、执行模式与参数 schema 的类型；非法或重复返回 false 且不破坏已有条目。 */
	bool Register(const FCirrovaModuleTypeDescriptor& Descriptor, FCirrovaModuleFactory Factory);

	/** 查询类型元数据副本；未注册返回 false。 */
	bool GetDescriptor(FName TypeId, FCirrovaModuleTypeDescriptor& OutDescriptor) const;
	/** 按原生执行器 ID 查询描述符副本；未注册返回 false。 */
	bool GetNativeDescriptor(FName ExecutorId, FCirrovaModuleTypeDescriptor& OutDescriptor) const;
	/** 是否存在以 ExecutorId 为键的注册条目。 */
	bool HasExecutor(FName ExecutorId) const;
	/** 查询单个参数 schema；类型或参数未注册返回 false。 */
	bool GetParameterSchema(FName TypeId, FName Parameter, FCirrovaParameterSchema& OutSchema) const;

	/** 按类型参数 schema 校验参数；未知键、非有限值或越界返回 false，缺失键采用默认值。 */
	bool ValidateParameters(FName TypeId, const TMap<FName, float>& Parameters, FString& OutError) const;
	/** 类型化参数校验；仅 Float/Int32/Bool 可转数值，其余类型、未知键或越界返回 false。 */
	bool ValidateParameters(FName TypeId, const TMap<FName, FCirrovaParameterValue>& Parameters, FString& OutError) const;
	/** 校验完整模块配置；类型未注册或参数非法返回 false。 */
	bool ValidateConfig(const FCirrovaModuleConfig& Config, FString& OutError) const;

	/** 返回类型的图类型 ID；未注册时返回 0。 */
	uint64 GetGraphTypeId(FName TypeId) const;
	/** 查询 GraphTypeId 是否已被占用。 */
	bool IsGraphTypeIdTaken(uint64 GraphTypeId) const;
	/** 返回所有已注册的 GraphTypeId（升序）。 */
	TArray<uint64> GetRegisteredGraphTypeIds() const;
	bool IsRegistered(const FName TypeId) const;
	/** 按参数 schema 校验并补齐缺失默认值后创建执行器；非法参数返回空且不调用工厂。 */
	TUniquePtr<FCirrovaModuleExecutor> Create(const FCirrovaModuleConfig& Config) const;
	/** 按原生执行器 ID 创建；空 ID、未注册、禁用或参数非法时返回空且不调用工厂。 */
	TUniquePtr<FCirrovaModuleExecutor> CreateByExecutor(FName ExecutorId, const FCirrovaModuleConfig& Config) const;
	void GetRegisteredTypes(TArray<FName>& OutTypes) const;
	TArray<FName> GetRegisteredTypeIds() const;

	/** 宿主能力位唯一来源；编译装配时同步给容器，不按模块各自声明推导。 */
	uint64 GetHostCapabilities() const { return HostCapabilities; }
	void SetHostCapabilities(const uint64 Capabilities) { HostCapabilities = Capabilities; }

	void Reset();

private:
	struct FEntry
	{
		FCirrovaModuleTypeDescriptor Descriptor;
		FCirrovaModuleFactory Factory;
	};

	bool RegisterInternal(
		FCirrovaModuleTypeDescriptor Descriptor,
		FCirrovaModuleFactory Factory
	);
	bool ValidateDescriptor(const FCirrovaModuleTypeDescriptor& Descriptor, FString& OutError) const;
	bool ValidateParametersAgainst(
		const FEntry& Entry,
		const TMap<FName, float>& Parameters,
		FString& OutError
	) const;
	bool ValidateTypedParametersAgainst(
		const FEntry& Entry,
		const TMap<FName, FCirrovaParameterValue>& Parameters,
		FString& OutError
	) const;

	TMap<FName, FEntry> Entries;
	uint64 HostCapabilities = CirrovaHostCapability::Default;
};
