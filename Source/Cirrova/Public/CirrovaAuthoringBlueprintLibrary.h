#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "CirrovaAuthoringBlueprintLibrary.generated.h"

class UCirrovaVehicleDefinition;
class UCirrovaAuthoringSessionObject;

/**
 * 供普通蓝图函数/编辑器工具复用的编写层入口。
 *
 * 仅转调 Runtime 的 CirrovaAuthoring 纯 C++ 校验/检查/会话实现；
 * 不复制规则，不序列化运行时指针或编辑器图节点。
 */
UCLASS()
class CIRROVA_API UCirrovaAuthoringLibrary : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()

public:
	/** 返回模块库与端口/模式/参数/输出的文本描述。 */
	UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Cirrova|Authoring")
	static FString DescribeModuleLibrary();

	/** 校验模块图 JSON，输出共享运行时编译校验的完整文本。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	static bool ValidateModuleGraphJson(
		const FString& ModuleGraphJson,
		FString& OutReport
	);

	/** 生成图检查文本：采用修订、执行模式、提供者->角色->消费者与字段可用性。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	static FString BuildDefinitionInspectionText(
		const UCirrovaVehicleDefinition* Definition,
		int32 AdoptedRevision
	);

	/** Cook 前校验报告（缺失插件类型、行为类加载、软引用与序列化守卫）。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	static FString BuildCookValidationReport(
		const UCirrovaVehicleDefinition* Definition,
		const TArray<FString>& BehaviorClassPaths,
		const TArray<FSoftObjectPath>& SoftReferences,
		bool& bOutPassed
	);

	/** 从定义资产创建可管理的蓝图编写会话对象（内部包装 FCirrovaAuthoringSession）。 */
	UFUNCTION(BlueprintCallable, Category = "Cirrova|Authoring")
	static UCirrovaAuthoringSessionObject* CreateAuthoringSession(UCirrovaVehicleDefinition* Definition);
};
