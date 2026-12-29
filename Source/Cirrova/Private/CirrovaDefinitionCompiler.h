#pragma once

#include "CoreMinimal.h"
#include "CirrovaRoleContract.h"
#include "CirrovaVehicleDefinition.h"

class UCirrovaVehicleComponent;
class USceneComponent;

/** 定义编译后的候选构建数据：在修改组件前完成解析与静态校验。 */
struct FCirrovaCompiledVehicleDefinition
{
	/** 有效角色声明（来自资产）。 */
	TArray<FCirrovaRoleDeclaration> RoleDeclarations;

	/** 有效提供者映射（资产默认 + 实例覆盖后的结果）。 */
	TArray<FCirrovaRoleProviderBinding> RoleProviderBindings;

	/** 解析后的角色安装位姿（底盘局部静止空间）。 */
	TMap<FName, FTransform> ResolvedRoleMountPoses;

	/** 解析后的轮配置（MountLocation 已写入采样安装位姿）。 */
	TArray<FCirrovaWheelConfig> WheelConfigs;

	/** 轴配置。 */
	TArray<FCirrovaAxleConfig> Axles;

	/** 驱动布局。 */
	ECirrovaDriveLayout DriveLayout = ECirrovaDriveLayout::AWD;

	/** 可选模块图。 */
	bool bHasModuleGraph = false;
	FCirrovaModuleGraphDocument ModuleGraph;

	/** 可选控制图。 */
	bool bHasControlGraph = false;
	FCirrovaControlGraphDocument ControlGraph;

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
	 * 静态校验定义（不依赖世界与 Actor）：schema、角色表、默认映射、轮配置、轴、可选模块/控制图。
	 * OutDiagnostics 会被重置。
	 */
	static bool ValidateStatic(
		const UCirrovaVehicleDefinition* Definition,
		TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics
	);

	/**
	 * 在指定实例组件上解析定义：合并资产默认提供者与实例覆盖、解析安装源、采样安装位姿、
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
