#pragma once

#include "CoreMinimal.h"
#include "Delegates/Delegate.h"
#include "UObject/SoftObjectPath.h"
#include "UObject/StrongObjectPtr.h"
#include "CirrovaContainerTypes.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleRegistry.h"
#include "CirrovaOutputContract.h"

using FCirrovaModuleValidationResolver = CirrovaModuleGraph::FCirrovaModuleValidationResolver;

/** 解析后的默认行为；行为类只保存软路径，GT 实例化时才加载。 */
struct CIRROVA_API FCirrovaResolvedBehaviorDefault
{
	FName BehaviorId;
	FSoftClassPath BehaviorClass;
	int32 Order = 0;
	bool bEnabledByDefault = true;
	bool bRequiresPhysicsModule = true;
	TArray<FName> ClaimedResources;
	int32 RequiredCapabilities = 0;
	FString ConfigJson;
};

/** 解析后的有效模块定义快照；不持 UObject，可跨修订缓存与拷贝。 */
struct CIRROVA_API FCirrovaResolvedModuleDefinition
{
	FName TypeId;
	FText DisplayName;
	FText Description;
	ECirrovaModuleCategory Category = ECirrovaModuleCategory::Other;
	FString SourcePath;
	uint64 ContentSignature = 0;
	CirrovaContainer::EExecutionClass ExecutionClass = CirrovaContainer::EExecutionClass::Effector;
	uint64 GraphTypeId = 0;
	TArray<FCirrovaPortSchema> Ports;
	TArray<FCirrovaModeSchema> Modes;
	TArray<FCirrovaDefinitionParameterSchema> Parameters;
	TArray<FCirrovaModuleRoleSlotDefinition> RoleSlots;
	TArray<FCirrovaModuleOutputSchema> Outputs;
	FName ExecutorId;
	bool bHasPhysicsExecutor = false;
	bool bIsBuiltIn = false;
	TArray<FCirrovaResolvedBehaviorDefault> Behaviors;
	TArray<FCirrovaPresentationRule> PresentationRules;
	FSoftClassPath PresentationHandlerClass;
	FCirrovaModuleTopologyBinding TopologyBinding;
};

/**
 * 模块目录：把定义资产、瞬态注册定义与原生注册表桥接为统一的有效定义视图。
 *
 * 全部状态与缓存只在游戏线程读写；物理线程只接收值类型描述符与执行器工厂。
 * 定义对象由强引用保持，避免解析期间被 GC 回收。
 */
class CIRROVA_API FCirrovaModuleCatalog final
{
public:
	static FCirrovaModuleCatalog& Get();

	void Reset();

	/** 注册瞬态/非资产定义；按 TypeId 索引并广播变化。 */
	void RegisterDefinition(UCirrovaModuleDefinition* Definition);
	/** 按对象指针注销定义并广播变化。 */
	void UnregisterDefinition(const UCirrovaModuleDefinition* Definition);

	/** 从 AssetRegistry 重新枚举模块定义资产并同步资产型条目；模块不可用时静默返回。 */
	void RefreshFromAssetRegistry();

	/** 解析节点引用：资产路径优先，其次类默认对象，最后按回退 TypeId 查目录与原生内置。 */
	bool ResolveEffectiveDefinition(
		const FCirrovaModuleDefinitionRef& Ref,
		FName FallbackTypeId,
		FCirrovaResolvedModuleDefinition& Out,
		FString* OutError = nullptr
	) const;

	/** 按 TypeId 解析有效定义（目录定义优先，其次原生内置合成）。 */
	bool ResolveByTypeId(
		FName TypeId,
		FCirrovaResolvedModuleDefinition& Out,
		FString* OutError = nullptr
	) const;

	/** 输出全部可解析的 TypeId 定义（含目录与原生内置），按 TypeId 字符串排序。 */
	void GetEffectiveLibrary(TArray<FCirrovaResolvedModuleDefinition>& Out) const;

	/** 构造图文档校验使用的描述符与参数校验器。 */
	CirrovaModuleGraph::FCirrovaModuleValidationResolver MakeValidationResolver() const;

	/** 构造图文档校验解析器；节点级定义覆盖按 StableId 优先解析。 */
	CirrovaModuleGraph::FCirrovaModuleValidationResolver MakeValidationResolver(
		const TArray<FCirrovaModuleNodeOverride>& ModuleNodeOverrides) const;

	/** 目录内容变化事件；仅在游戏线程广播。 */
	FSimpleMulticastDelegate OnCatalogChanged;

private:
	bool RegisterInternal(UCirrovaModuleDefinition* Definition, bool bAssetBacked);

	TMap<FName, TStrongObjectPtr<UCirrovaModuleDefinition>> Registered;
	// 瞬态定义覆盖资产定义时保留的原资产快照，注销覆盖定义后恢复。
	TMap<FName, TStrongObjectPtr<UCirrovaModuleDefinition>> ShadowedAssetDefinitions;
	TSet<FName> AssetBacked;
	TSet<FString> AssetPaths;
};
