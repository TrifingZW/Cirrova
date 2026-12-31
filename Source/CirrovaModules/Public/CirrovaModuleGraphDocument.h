#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleConfig.h"
#include "CirrovaModuleParameterValue.h"
#include "CirrovaModuleRegistry.h"
#include "CirrovaModuleGraphDocument.generated.h"

/**
 * Persisted wiring. Sources are input-contract driven graph inputs with a single `Value` scalar output;
 * module edges connect output ports to input ports under port-schema domain and capacity rules.
 */
namespace CirrovaModuleGraph
{
	extern CIRROVAMODULES_API const FName SourcePort; // Value
	inline constexpr int32 MaxFanout = 64;

	/** 图校验解析回调：由上层提供模块描述符解析与类型化参数校验，不依赖 UObject。 */
	struct CIRROVAMODULES_API FCirrovaModuleValidationResolver
	{
		TFunction<bool(FName TypeId, FCirrovaModuleTypeDescriptor& OutDescriptor)> ResolveDescriptor;
		TFunction<bool(FName TypeId, const TMap<FName, FCirrovaParameterValue>& Parameters, FString& OutError)> ValidateParameters;
		/** 可选：按模块节点解析描述符（节点级定义覆盖）；设置后优先于 ResolveDescriptor。 */
		TFunction<bool(int64 StableId, FName TypeId, FCirrovaModuleTypeDescriptor& OutDescriptor)> ResolveNodeDescriptor;
		/** 可选：按模块节点校验参数（节点级定义覆盖）；设置后优先于 ValidateParameters。 */
		TFunction<bool(int64 StableId, FName TypeId, const TMap<FName, FCirrovaParameterValue>& Parameters, FString& OutError)> ValidateNodeParameters;
	};
}

USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaGraphSource
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 StableId = 0;

	/** 引用输入契约条目名称。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FName Channel = NAME_None;
};

/** 模块实例的角色槽命名绑定；RoleName 非空时覆盖派生角色默认名。 */
USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaModuleRoleBinding
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FName SlotName = NAME_None;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FName RoleName = NAME_None;
};

USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaGraphModule
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 StableId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FName TypeId = NAME_None;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	bool bEnabled = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FTransform LocalTransform = FTransform::Identity;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	TMap<FName, FCirrovaParameterValue> Parameters;

	/** 模块实例的角色名绑定；槽名必须存在于解析后的模块定义角色槽中。 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	TArray<FCirrovaModuleRoleBinding> RoleBindings;

	/** 转换为运行配置；ExecutorId 留空由上层按定义填充，连线保存在 Edges。 */
	FCirrovaModuleConfig ToConfig() const;
};

USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaGraphEndpoint
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 NodeId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FName Port = NAME_None;
};

USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaGraphEdge
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 StableId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FCirrovaGraphEndpoint Source;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	FCirrovaGraphEndpoint Target;
};

/** Authoring data only. Validate/load on the game thread after module registration. */
USTRUCT(BlueprintType)
struct CIRROVAMODULES_API FCirrovaModuleGraphDocument
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	int64 AssemblyId = 0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	TArray<FCirrovaGraphSource> Sources;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	TArray<FCirrovaGraphModule> Modules;

	/** Includes bindings to disabled modules. Compilers must skip those bindings, not delete them. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Cirrova|Graph")
	TArray<FCirrovaGraphEdge> Edges;

	bool Validate(FString& OutError) const;
	/** 与 Validate 相同的校验实现，并返回首个错误的机器码与定位目标。 */
	bool ValidateWithDiagnostic(
		FString& OutError,
		FName* OutCode = nullptr,
		int64* OutNodeId = nullptr,
		FName* OutPort = nullptr,
		int64* OutEdgeId = nullptr
	) const;
	/** 使用调用方提供的描述符解析与参数校验回调执行校验。 */
	bool ValidateWithDiagnostic(
		FString& OutError,
		FName* OutCode,
		int64* OutNodeId,
		FName* OutPort,
		int64* OutEdgeId,
		const CirrovaModuleGraph::FCirrovaModuleValidationResolver& Resolver
	) const;
	bool ToJson(
		FString& OutJson,
		FString& OutError,
		const CirrovaModuleGraph::FCirrovaModuleValidationResolver* Resolver = nullptr
	) const;
	static bool FromJson(
		const FString& Json,
		FCirrovaModuleGraphDocument& Out,
		FString& OutError,
		const CirrovaModuleGraph::FCirrovaModuleValidationResolver* Resolver = nullptr
	);
};
