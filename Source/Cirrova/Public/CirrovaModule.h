#pragma once

#include "CoreMinimal.h"
#include "CirrovaModuleRuntime.h"
#include "CirrovaOutputContract.h"
#include "CirrovaPresentationRule.h"
#include "CirrovaRoleContract.h"
#include "CirrovaSimulationTypes.h"
#include "UObject/Object.h"

#include "CirrovaModule.generated.h"

class UCirrovaPhysicsStrategy;
class UCirrovaGameplayBehavior;
class UCirrovaPresentationHandler;
class UTexture2D;

/** 模块端口声明；与物理策略生成的内核端口按顺序一一对应。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaModulePortDecl
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|端口")
	FName Name;

	// 核心仿真枚举不参与 UObject 反射，保持原生类型。
	CirrovaSimulation::EDomain Domain = CirrovaSimulation::EDomain::SignalScalar;

	CirrovaSimulation::EDirection Direction = CirrovaSimulation::EDirection::Input;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|端口")
	int32 MaxConnections = 1;
};

/** 模块可提供的角色槽声明。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaModuleRoleSlotDecl
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|角色槽")
	FName SlotName;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|角色槽")
	ECirrovaRoleType RoleType = ECirrovaRoleType::Module;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|角色槽")
	FText DisplayName;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|角色槽")
	FText Description;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|角色槽")
	TArray<FName> FieldKeys;
};

/** 模块对外输出声明。 */
USTRUCT(BlueprintType)
struct CIRROVA_API FCirrovaModuleOutputDecl
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|输出")
	FName Key;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|输出")
	ECirrovaSamplePhase Phase = ECirrovaSamplePhase::PostSolveResult;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|输出")
	ECirrovaOutputUnit Unit = ECirrovaOutputUnit::None;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|输出")
	bool bContinuous = true;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|输出")
	bool bRequiresConnection = false;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "模块|输出")
	FString Semantics;
};

/**
 * 模块基类：模块类型即类，节点实例持有参数与可编辑物理策略。
 *
 * 类默认值声明身份、端口/角色/输出契约与模板玩法表现；实例从类默认值继承并独立持有子对象。
 */
UCLASS(Abstract, Blueprintable, BlueprintType, EditInlineNew, DefaultToInstanced)
class CIRROVA_API UCirrovaModule : public UObject
{
	GENERATED_BODY()

public:
	UPROPERTY(EditDefaultsOnly, Category = "身份")
	FName TypeId;

	UPROPERTY(EditDefaultsOnly, Category = "身份")
	FText DisplayName;

	UPROPERTY(EditDefaultsOnly, Category = "身份")
	FText Description;

	UPROPERTY(EditDefaultsOnly, Category = "身份")
	FName Category;

	UPROPERTY(EditDefaultsOnly, Category = "身份")
	TSoftObjectPtr<UTexture2D> Icon;

	UPROPERTY(EditDefaultsOnly, Category = "契约")
	TArray<FCirrovaModulePortDecl> Ports;

	UPROPERTY(EditDefaultsOnly, Category = "契约")
	TArray<FCirrovaModuleRoleSlotDecl> RoleSlots;

	UPROPERTY(EditDefaultsOnly, Category = "契约")
	TArray<FCirrovaModuleOutputDecl> Outputs;

	UPROPERTY(EditDefaultsOnly, Category = "物理", meta = (DisplayName = "物理策略类"))
	TSubclassOf<UCirrovaPhysicsStrategy> PhysicsStrategyClass;

	/** 实例物理策略；编辑器细节内联展开其字段，参数直接编辑在实例策略上。 */
	UPROPERTY(EditAnywhere, Instanced, Category = "物理", meta = (DisplayName = "物理策略"))
	TObjectPtr<UCirrovaPhysicsStrategy> Physics;

	UPROPERTY(EditAnywhere, Instanced, Category = "玩法", meta = (DisplayName = "玩法行为"))
	TArray<TObjectPtr<UCirrovaGameplayBehavior>> GameplayBehaviors;

	UPROPERTY(EditAnywhere, Category = "表现", meta = (DisplayName = "表现规则"))
	TArray<FCirrovaPresentationRule> PresentationRules;

	UPROPERTY(EditAnywhere, Category = "表现", meta = (DisplayName = "表现处理器类"))
	TSoftClassPtr<UCirrovaPresentationHandler> PresentationHandlerClass;

	/** 实例化后调用：确保实例拥有独立策略与默认玩法/表现数据；可重复调用。 */
	virtual void InitializeModuleInstance();

	/** 返回实例物理策略；缺少时按类默认值创建。 */
	virtual UCirrovaPhysicsStrategy* GetPhysics() const;

	/** 校验身份、端口契约与物理策略运行时端口一致性。 */
	virtual bool ValidateModuleContract(FString& OutError) const;

	UFUNCTION(BlueprintNativeEvent, Category = "模块|玩法")
	void OnModuleGameplayStart();
	virtual void OnModuleGameplayStart_Implementation();

private:
	bool bModuleInstanceInitialized = false;
};
