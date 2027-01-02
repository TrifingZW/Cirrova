#pragma once

#include <memory>

#include "CoreMinimal.h"
#include "UObject/Object.h"

#include "CirrovaPhysicsStrategy.generated.h"

class UCirrovaModule;
class FCirrovaModuleExecutor;

namespace CirrovaSimulation
{
	class FCirrovaPhysicsKernel;
}

/** 单模块实例的运行时产出：一个物理内核，效应器模块可附带执行器。 */
struct FCirrovaModuleRuntimeSpec
{
	std::shared_ptr<const CirrovaSimulation::FCirrovaPhysicsKernel> Kernel;
	TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> Executor;
	FString Error;

	bool IsValid() const
	{
		return Kernel != nullptr && Error.IsEmpty();
	}
};

/** 物理策略基类：参数即策略子类的 UPROPERTY；运行时编译只在原生代码中执行。 */
UCLASS(Abstract, BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UCirrovaPhysicsStrategy : public UObject
{
	GENERATED_BODY()

public:
	/** 由模块实例生成一个运行时内核；不得产出多个隐藏节点。 */
	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const PURE_VIRTUAL(UCirrovaPhysicsStrategy::BuildRuntime, );

	virtual FString GetDebugName() const;
};
