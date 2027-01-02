#pragma once

#include "CoreMinimal.h"
#include "CirrovaModule.h"
#include "UObject/Object.h"

#include "CirrovaModuleGraphDocument.generated.h"

USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaGraphSource
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 StableId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FName Channel;
};

/** 模块实例的角色槽命名绑定；RoleName 非空时覆盖派生角色默认名。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaModuleRoleBinding
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FName SlotName;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FName RoleName;
};

USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaGraphEndpoint
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 NodeId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FName Port;
};

USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaGraphEdge
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 StableId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FCirrovaGraphEndpoint Source;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FCirrovaGraphEndpoint Target;
};

/** 模块图节点：节点级数据与所属模块实例对象。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaGraphModule
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 StableId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	bool bEnabled = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FTransform LocalTransform = FTransform::Identity;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Instanced, Category = "Cirrova|Graph")
	TObjectPtr<UCirrovaModule> Module;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	TArray<FCirrovaModuleRoleBinding> RoleBindings;
};

/** 模块图容器：拥有模块实例子对象，记录来源、节点与连线。 */
UCLASS()
class CIRROVA_API UCirrovaModuleGraph : public UObject
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "Cirrova|Graph")
	TArray<FCirrovaGraphSource> Sources;

	UPROPERTY(EditAnywhere, Category = "Cirrova|Graph")
	TArray<FCirrovaGraphModule> Modules;

	UPROPERTY(EditAnywhere, Category = "Cirrova|Graph")
	TArray<FCirrovaGraphEdge> Edges;

	void Clear();
	FCirrovaGraphModule* FindModule(int64 StableId);
	const FCirrovaGraphModule* FindModule(int64 StableId) const;
};

/** 创建模块实例：按模块类实例化并初始化独立物理策略与默认玩法/表现数据。 */
CIRROVA_API UCirrovaModule* CreateModuleInstance(UObject* Outer, UClass* ModuleClass);

/** 把模块图序列化为包含反射属性文本的 JSON。 */
CIRROVA_API bool SerializeModuleGraphJson(const UCirrovaModuleGraph& Graph, FString& OutJson, FString& OutError);

/** 从 JSON 反序列化模块图及模块实例；失败时保持 OutGraph 不变。 */
CIRROVA_API bool DeserializeModuleGraphJson(
	const FString& Json,
	UObject* Outer,
	UCirrovaModuleGraph*& OutGraph,
	FString& OutError
);
