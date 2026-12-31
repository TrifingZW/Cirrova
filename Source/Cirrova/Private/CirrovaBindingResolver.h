#pragma once

#include "CoreMinimal.h"
#include "CirrovaObservation.h"
#include "CirrovaRoleContract.h"

/** GT 侧角色解析所需的活动车辆布局上下文。 */
struct FCirrovaRoleLayoutContext
{
	bool bPhysicsActive = false;
	int32 ComponentInstanceId = 0;
	int32 VehicleGeneration = 0;
	int64 LayoutId = 0;
	const TArray<int32>* WheelStableIds = nullptr;
	/** 当前活动模块节点 StableId 集合；可为空。 */
	const TSet<int64>* ModuleStableIds = nullptr;
};

/** 角色声明、提供者映射与活动布局的无状态解析辅助。 */
class FCirrovaRoleBindingResolver
{
public:
	/** 由有序轮稳定标识与配置索引计算布局标识。 */
	static uint64 ComputeWheelLayoutId(
		const TArray<int32>& StableIds,
		const TArray<int32>& ConfigIndices
	);

	/** 解析任意受支持角色并生成当前代次/布局的只读句柄。 */
	static ECirrovaRoleQueryResult ResolveRoleHandle(
		const TArray<FCirrovaRoleDeclaration>& Declarations,
		const TArray<FCirrovaRoleProviderBinding>& Bindings,
		FName RoleName,
		const FCirrovaRoleLayoutContext& Layout,
		FCirrovaRoleHandle& OutHandle
	);

	/** 校验既有通用角色句柄；成功时输出槽位（模块提供者为 INDEX_NONE）。 */
	static ECirrovaRoleQueryResult ValidateRoleHandle(
		const TArray<FCirrovaRoleDeclaration>& Declarations,
		const TArray<FCirrovaRoleProviderBinding>& Bindings,
		const FCirrovaRoleHandle& Handle,
		const FCirrovaRoleLayoutContext& Layout,
		int32& OutSlot
	);

	/** 解析车轮角色并生成当前代次/布局的只读句柄。 */
	static ECirrovaRoleQueryResult ResolveWheelRole(
		const TArray<FCirrovaRoleDeclaration>& Declarations,
		const TArray<FCirrovaRoleProviderBinding>& Bindings,
		FName RoleName,
		const FCirrovaRoleLayoutContext& Layout,
		FCirrovaRoleHandle& OutHandle
	);

	/** 校验既有句柄仍对应当前实例、代次、布局与映射；成功时输出槽位。 */
	static ECirrovaRoleQueryResult ValidateWheelHandle(
		const TArray<FCirrovaRoleDeclaration>& Declarations,
		const TArray<FCirrovaRoleProviderBinding>& Bindings,
		const FCirrovaRoleHandle& Handle,
		const FCirrovaRoleLayoutContext& Layout,
		int32& OutSlot
	);

	/** 聚合声明、映射与当前布局的诊断。 */
	static void CollectDiagnostics(
		const TArray<FCirrovaRoleDeclaration>& Declarations,
		const TArray<FCirrovaRoleProviderBinding>& Bindings,
		const FCirrovaRoleLayoutContext& Layout,
		TArray<FCirrovaRoleDiagnostic>& OutDiagnostics
	);

	/** 诊断码常量。 */
	static FName DuplicateDeclarationCode();
	static FName DuplicateBindingCode();
	static FName BindingWithoutDeclarationCode();
	static FName UnboundRoleCode();
	static FName InvalidNameCode();
	static FName InvalidStableIdCode();
	static FName UnsupportedProviderCode();
	static FName ProviderUnavailableCode();
};
