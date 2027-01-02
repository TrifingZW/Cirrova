#pragma once

#include "CoreMinimal.h"
#include "CirrovaInputContract.h"
#include "CirrovaRoleContract.h"
#include "CirrovaVehicleConfig.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"

class UCirrovaModule;
class UCirrovaModuleGraph;
class UCirrovaVehicleComponent;

/** 解析后的模块节点摘要：稳定标识、类型与实例。 */
struct FCirrovaResolvedModuleInstance
{
	int64 StableId = 0;
	FName TypeId;
	const UCirrovaModule* Module = nullptr;
};

/** 定义编译后的候选构建数据：在修改组件前完成解析与静态校验。 */
struct FCirrovaCompiledVehicleDefinition
{
	/** 由模块图派生的有效角色声明。 */
	TArray<FCirrovaRoleDeclaration> RoleDeclarations;

	/** 由模块图派生的提供者映射（结合实例覆盖后的结果）。 */
	TArray<FCirrovaRoleProviderBinding> RoleProviderBindings;

	/** 解析后的角色安装位姿（底盘局部静止空间）。 */
	TMap<FName, FTransform> ResolvedRoleMountPoses;

	/** 由启用的 Wheel 模块派生的轮配置（MountLocation 已写入安装位姿）。 */
	TArray<FCirrovaWheelConfig> WheelConfigs;

	/** 由启用的 Axle/Differential 等模块派生的轴配置。 */
	TArray<FCirrovaAxleConfig> Axles;

	/** 由驱动轴连接轮位置派生的驱动布局。 */
	ECirrovaDriveLayout DriveLayout = ECirrovaDriveLayout::AWD;

	/** 输入契约。 */
	TArray<FCirrovaInputContractEntry> InputContract;

	/** 源模块图；不作为编译结果持有其生命周期。 */
	const UCirrovaModuleGraph* ModuleGraph = nullptr;

	/** 模块图中各节点的解析结果。 */
	TArray<FCirrovaResolvedModuleInstance> ResolvedModules;

	/** 候选构建数据的确定性内容签名（用于二次应用幂等判断）。 */
	uint64 ContentSignature = 0;

	/** 聚合诊断。 */
	TArray<FCirrovaDefinitionDiagnostic> Diagnostics;

	/** 是否存在 Error 级诊断。 */
	bool HasErrors() const;
};

/** 定义静态校验、实例解析、安装位姿采样与诊断的无副作用辅助。 */
class FCirrovaDefinitionCompiler
{
public:
	/**
	 * 静态校验定义（不依赖世界与 Actor）：模块实例契约、端口/边、输入契约、角色与派生轮/轴。
	 * OutDiagnostics 会被重置。
	 */
	static bool ValidateStatic(
		const UCirrovaVehicleDefinition* Definition,
		TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics
	);

	/**
	 * 在指定实例组件上解析定义：派生模块角色与拓扑配置、合并实例覆盖、解析安装源、采样安装位姿、
	 * 校验并构建候选构建数据。不修改组件与 Actor。
	 * OutCompiled 会被重置。
	 */
	static bool ResolveForInstance(
		const UCirrovaVehicleDefinition* Definition,
		const UCirrovaVehicleComponent* VehicleComponent,
		FCirrovaCompiledVehicleDefinition& OutCompiled
	);

	/** 错误诊断谓词。 */
	static bool HasError(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics);
};
