#pragma once

#include "CoreMinimal.h"
#include "CirrovaVehicleInput.h"
#include "UObject/Object.h"
#include "CirrovaInputProducer.generated.h"

class UCirrovaVehicleComponent;

/** 输入生产者基类：在游戏线程物理预步前生成控制帧。 */
UCLASS(Abstract, Blueprintable, BlueprintType)
class CIRROVA_API UCirrovaVehicleInputProducer : public UObject
{
	GENERATED_BODY()

public:
#pragma region Producer Interface

	/** 绑定载具组件；重建输入配置时调用。 */
	virtual void Initialize(UCirrovaVehicleComponent* InVehicle);

	/** 生成一帧控制输入；默认不修改 InOutFrame。 */
	virtual void ProduceInput(float DeltaTime, FCirrovaControlFrame& InOutFrame);

	/** 重置内部时序与平滑状态。 */
	virtual void ResetState() {}

	/** 当前绑定的载具组件。 */
	UCirrovaVehicleComponent* GetVehicle() const { return Vehicle; }

#pragma endregion

protected:
	// 绑定的载具组件（弱语义：由拥有组件持有本生产者）。
	UPROPERTY(Transient)
	TObjectPtr<UCirrovaVehicleComponent> Vehicle = nullptr;
};

/** 默认输入生产者：保存 setter 写入的缓冲通道，输出平滑后的控制帧。 */
UCLASS(BlueprintType)
class CIRROVA_API UCirrovaDefaultInputProducer : public UCirrovaVehicleInputProducer
{
	GENERATED_BODY()

public:
#pragma region Default Producer

	virtual void Initialize(UCirrovaVehicleComponent* InVehicle) override;
	virtual void ProduceInput(float DeltaTime, FCirrovaControlFrame& InOutFrame) override;
	virtual void ResetState() override;

	/** 写入命名通道缓冲值；未声明通道按值类型自动创建。 */
	void SetChannelValue(
		FName Name,
		const FCirrovaChannelValue& Value,
		ECirrovaInputBufferAction Action = ECirrovaInputBufferAction::Override
	);

	/** 声明命名通道及类型；已存在且类型不同则重置为中性值。 */
	void DeclareChannel(FName Name, ECirrovaChannelType Type);

	/** 读取缓冲目标值；不存在返回 false。 */
	bool GetChannelValue(FName Name, FCirrovaChannelValue& OutValue) const;

	/** 设置通道平滑升/降速率（单位/秒）；0 表示不限。 */
	void SetChannelSmoothing(FName Name, float RiseRatePerSec, float FallRatePerSec);

	/** 清零全部缓冲通道（保留声明、类型与平滑配置）。 */
	void ClearBuffers();

private:
	struct FChannelState
	{
		ECirrovaChannelType Type = ECirrovaChannelType::Float;
		FCirrovaChannelValue Target;
		FCirrovaChannelValue Smoothed;
		float RiseRate = 0.0f;
		float FallRate = 0.0f;
		bool bDeclared = false;
	};

	static float MoveToward(float Current, float Target, float RiseRate, float FallRate, float DeltaTime);
	static FVector MoveVectorToward(
		const FVector& Current,
		const FVector& Target,
		float RiseRate,
		float FallRate,
		float DeltaTime
	);

	TMap<FName, FChannelState> Channels;
};

/** 回放输入生产者：按记录帧序列循环/单次产出；帧已为最终控制帧。 */
UCLASS(BlueprintType)
class CIRROVA_API UCirrovaPlaybackInputProducer : public UCirrovaVehicleInputProducer
{
	GENERATED_BODY()

public:
#pragma region Playback Producer

	virtual void ProduceInput(float DeltaTime, FCirrovaControlFrame& InOutFrame) override;
	virtual void ResetState() override;

	/** 设置回放帧序列（已闸门/平滑/量化的最终帧）。 */
	void SetFrames(const TArray<FCirrovaControlFrame>& InFrames, bool bInLoop, bool bInHoldLast);

	/** 是否循环播放。 */
	void SetLoop(bool bInLoop) { bLoop = bInLoop; }

	/** 当前已产出帧数。 */
	int32 GetProducedCount() const { return ProducedCount; }

private:
	TArray<FCirrovaControlFrame> Frames;
	bool bLoop = true;
	bool bHoldLast = true;
	int32 NextIndex = 0;
	int32 ProducedCount = 0;
};

/** 随机输入生产者：按种子与帧号确定性生成控制帧，不依赖全局随机状态。 */
UCLASS(BlueprintType)
class CIRROVA_API UCirrovaRandomInputProducer : public UCirrovaVehicleInputProducer
{
	GENERATED_BODY()

public:
#pragma region Random Producer

	virtual void ProduceInput(float DeltaTime, FCirrovaControlFrame& InOutFrame) override;
	virtual void ResetState() override;

	/** 设置随机种子并重置帧计数。 */
	void SetSeed(int32 InSeed);

	/** 生成幅度：油门/制动上限与转向范围。 */
	void SetAmplitude(float InMaxThrottle, float InSteeringRange, float InBrakeProbability);

	int32 GetSeed() const { return Seed; }

private:
	int32 Seed = 1337;
	int32 FrameCounter = 0;
	float MaxThrottle = 1.0f;
	float SteeringRange = 1.0f;
	float BrakeProbability = 0.1f;
};
