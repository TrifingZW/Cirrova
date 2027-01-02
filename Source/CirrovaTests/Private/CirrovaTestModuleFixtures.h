#pragma once

#include "CoreMinimal.h"
#include "CirrovaModule.h"
#include "CirrovaPhysicsStrategy.h"

#include "CirrovaTestModuleFixtures.generated.h"

/** 上下文探针模块：验证模块实例、输入源与物理线程执行器上下文。 */
UCLASS()
class UTestContextProbeModule : public UCirrovaModule
{
	GENERATED_BODY()

public:
	UTestContextProbeModule();
};

UCLASS()
class UTestContextProbePhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

/** 测试泵模块：排量/压差/效率参数位于物理策略。 */
UCLASS()
class UTestPumpModule : public UCirrovaModule
{
	GENERATED_BODY()

public:
	UTestPumpModule();
};

UCLASS()
class UTestPumpPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "模块|物理")
	float DisplacementM3PerRev = 5.0e-5f;

	UPROPERTY(EditAnywhere, Category = "模块|物理")
	float PressureDeltaPa = 100000.0f;

	UPROPERTY(EditAnywhere, Category = "模块|物理")
	float VolumetricEfficiency = 1.0f;

	UPROPERTY(EditAnywhere, Category = "模块|物理")
	float MechanicalEfficiency = 1.0f;

	UPROPERTY(EditAnywhere, Category = "模块|物理")
	float MinActiveOmegaRadPerSec = 1.0e-3f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

/** 测试泵调速模块：在传动轴上施加 PI 调节扭矩。 */
UCLASS()
class UTestPumpGovernorModule : public UCirrovaModule
{
	GENERATED_BODY()

public:
	UTestPumpGovernorModule();
};

UCLASS()
class UTestPumpGovernorPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "模块|物理")
	float TargetOmegaRadPerSec = 125.663706f;

	UPROPERTY(EditAnywhere, Category = "模块|物理")
	float MaxTorqueNm = 100.0f;

	UPROPERTY(EditAnywhere, Category = "模块|物理")
	float ProportionalGain = 20.0f;

	UPROPERTY(EditAnywhere, Category = "模块|物理")
	float IntegralGain = 5.0f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

/** 测试模块：填满单步命令预算验证后续命令被拒。 */
UCLASS()
class UTestPumpBudgetHogModule : public UCirrovaModule
{
	GENERATED_BODY()

public:
	UTestPumpBudgetHogModule();
};

UCLASS()
class UTestPumpBudgetHogPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};
