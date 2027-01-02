#pragma once

#include "CoreMinimal.h"
#include "CirrovaTestHarness.h"
#include "CirrovaTestScenarios.h"
#include "Subsystems/WorldSubsystem.h"
#include "CirrovaTestWorldSubsystem.generated.h"

/**
 * 自动化测试世界子系统。
 *
 * 通过命令行 -CirrovaTest=<ALL|以逗号分隔的场景名> 启用，在游戏世界中创建受控地面与载具，
 * 按场景顺序执行并输出 CSV/JSON 报告；完成后按 -CirrovaTestExit=<0|1> 请求退出，
 * 可用 -CirrovaTestOut=<目录> 指定输出目录、-CirrovaTestMaxSeconds=<秒> 指定总超时。
 */
UCLASS()
class UCirrovaTestWorldSubsystem final : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
#pragma region Subsystem Interface

	virtual bool ShouldCreateSubsystem(UObject* Outer) const override;
	virtual bool DoesSupportWorldType(const EWorldType::Type WorldType) const override;
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void OnWorldBeginPlay(UWorld& InWorld) override;
	virtual void Deinitialize() override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;
	virtual bool IsTickable() const override;

#pragma endregion

private:
#pragma region Internal Function

	void ParseCommandLine();
	void AdvanceBaselinePurge(float DeltaTime);
	void StartNextScenario();
	void FinishActiveScenario();
	void FinishAll();
	void RequestExitIfConfigured(bool bAllPassed) const;

#pragma endregion

#pragma region State

	TArray<FString> ScenarioQueue;
	int32 NextScenarioIndex = 0;
	int32 BaselinePurgeZeroFrames = 0;
	float BaselinePurgeElapsed = 0.0f;
	TUniquePtr<FCirrovaTestHarness> Harness;
	TUniquePtr<FCirrovaTestScenario> ActiveScenario;
	TArray<FCirrovaTestScenarioResult> Results;

	FString OutputDir;
	FString ScenarioSpec;
	bool bEnabled = false;
	bool bQuitWhenDone = true;
	bool bFinishedAll = false;
	bool bWaitingForBaselinePurge = false;
	bool bAppliedFixedFrameRate = false;
	bool bSavedUseFixedFrameRate = false;
	float SavedFixedFrameRate = 30.0f;
	float CooldownRemaining = 0.0f;
	float TotalElapsed = 0.0f;
	float MaxTotalSeconds = 900.0f;

#pragma endregion
};
