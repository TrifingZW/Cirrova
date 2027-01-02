#pragma once

#include "CoreMinimal.h"
#include "CirrovaPhysicsStrategy.h"
#include "Curves/CurveFloat.h"

#include "CirrovaBuiltInStrategies.generated.h"

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UChassisPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API USuspensionPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "悬挂刚度 (N/m)", ToolTip = "弹簧刚度，沿悬挂行程线性变化。"))
	float SuspensionStiffness = 30000.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "悬挂阻尼 (N·s/m)", ToolTip = "阻尼力与压缩速度的比值。"))
	float SuspensionDamping = 3500.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "自由长度 (m)", ToolTip = "悬挂无载荷时的弹簧长度。"))
	float SuspensionRestLength = 0.35f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最小长度 (m)", ToolTip = "悬挂压缩到极限时的最小长度。"))
	float SuspensionMinLength = 0.1f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大长度 (m)", ToolTip = "悬挂伸张到极限时的最大长度。"))
	float SuspensionMaxLength = 0.6f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API USteeringKnucklePhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大制动扭矩 (N·m)", ToolTip = "制动信号满量程时施加到轮端的扭矩。"))
	float MaxBrakeTorque = 0.0f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UWheelPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "车轮转动惯量 (kg·m²)"))
	float WheelInertia = 0.8f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "滚动阻力扭矩 (N·m)"))
	float WheelFrictionTorque = 2.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "车轮半径 (m)"))
	float RadiusM = 0.35f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大角速度 (rad/s)", ToolTip = "0 表示不限制。"))
	float MaxOmegaRadPerSec = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "可转向"))
	bool bSteerable = false;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UEnginePhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大扭矩 (N·m)"))
	float MaxTorque = 300.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大角速度 (rad/s)"))
	float MaxAngularVelocity = 600.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "转动惯量 (kg·m²)"))
	float Inertia = 0.25f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "怠速角速度 (rad/s)", ToolTip = "0 表示不启用怠速控制。"))
	float IdleAngularVelocity = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "怠速扭矩上限 (N·m)"))
	float IdleTorqueLimit = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "发动机制动扭矩 (N·m)"))
	float EngineBrakingTorque = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "扭矩曲线", ToolTip = "横轴为归一化转速，纵轴为归一化扭矩倍率。"))
	FRuntimeFloatCurve TorqueCurve;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UMotorPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大扭矩 (N·m)"))
	float MaxTorque = 300.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大转速 (RPM)"))
	float MaxRPM = 6000.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "转动惯量 (kg·m²)"))
	float Inertia = 0.25f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

/** 履带对策略：仅通过左右比例信号约束两路履带驱动转速比。 */
UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UTrackPairPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

/** 单条履带策略：以固定轮比把驱动自由度分配给多个车轮，并支持制动。 */
UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UTrackPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "负重轮传动比", ToolTip = "各负重轮相对履带驱动的转速比。"))
	TArray<float> WheelRatios = { 1.0f, 1.0f };

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "转动惯量 (kg·m²)"))
	float InertiaKgM2 = 10.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大制动扭矩 (N·m)"))
	float MaxBrakeTorque = 15000.0f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UDriveshaftPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "转动惯量 (kg·m²)"))
	float Inertia = 0.05f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UPtoTapPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "转动惯量 (kg·m²)"))
	float Inertia = 0.0f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UAxlePhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "车轴转动惯量 (kg·m²)"))
	float AxleInertia = 0.05f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UDifferentialPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "差速器最大扭矩 (N·m)"))
	float DifferentialMaxTorque = 100.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "车轴转动惯量 (kg·m²)"))
	float AxleInertia = 0.05f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "左右分配", ToolTip = "0 为全左，0.5 为对半，1 为全右。"))
	float LeftRightSplit = 0.5f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "转速比模式", ToolTip = "按转速比而非扭矩分配左右输出。"))
	bool bSpeedRatioMode = false;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "限滑比"))
	float LimitedSlipRatio = 1.4f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UGearboxPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "前进挡传动比"))
	TArray<float> ForwardRatios = { 0.15f, 0.25f, 0.4f, 0.6f };

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "倒挡传动比"))
	TArray<float> ReverseRatios = { 0.15f, 0.25f, 0.4f, 0.6f };

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "主减速比"))
	float FinalDriveRatio = 1.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "变速箱转动惯量 (kg·m²)"))
	float GearboxInertia = 0.5f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UClutchPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "离合器最大扭矩 (N·m)"))
	float MaxTorque = 1000.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "离合器转动惯量 (kg·m²)"))
	float ClutchInertia = 0.0f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UBrakePhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大制动扭矩 (N·m)"))
	float MaxBrakeTorque = 1000.0f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UCockpitInputPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API USignalSplitterPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UShaftLoadPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "负载曲线", ToolTip = "横轴为归一化转速，纵轴为归一化负载扭矩。"))
	FRuntimeFloatCurve LoadCurve;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大负载扭矩 (N·m)"))
	float MaxLoadTorqueNm = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "参考角速度 (rad/s)"))
	float ReferenceOmegaRadPerSec = 100.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "传动效率"))
	float Efficiency = 1.0f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

/** 效应器策略公共基类：提供 FModuleKernel 端口声明运行时构建。 */
UCLASS(Abstract, BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UExecutorPhysicsStrategy : public UCirrovaPhysicsStrategy
{
	GENERATED_BODY()

protected:
	void BuildEffectorRuntime(
		const UCirrovaModule& Owner,
		const TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe>& Executor,
		FCirrovaModuleRuntimeSpec& Out
	) const;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UPropellerPhysicsStrategy : public UExecutorPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "推力 (N)", ToolTip = "信号驱动模式下触发时输出的推力。"))
	float ThrustN = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大推力 (N)"))
	float MaxThrustN = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "参考角速度 (rad/s)"))
	float ReferenceOmegaRadPerSec = 100.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "负载扭矩系数", ToolTip = "0 表示不向传动轴回馈负载扭矩。"))
	float LoadTorqueCoefficient = 0.0f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UThrusterPhysicsStrategy : public UExecutorPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "推力 (N)"))
	float ThrustN = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大推力 (N)"))
	float MaxThrustN = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "受油门调制"))
	bool bUseThrottle = false;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "增压倍率"))
	float BoostMultiplier = 2.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "启用转向"))
	bool bSteeringEnabled = false;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大转向角 (度)"))
	float MaxSteeringAngleDeg = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "转向力影响"))
	float SteeringForceEffect = 1.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大速度 (m/s)", ToolTip = "0 表示不限制。"))
	float MaxSpeedMps = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "动画倍率"))
	float AnimationMultiplier = 1.0f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UFireworkPhysicsStrategy : public UExecutorPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "推力 (N)"))
	float ThrustN = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "持续时间 (s)"))
	float DurationSeconds = 1.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "启动延迟 (s)"))
	float StartDelaySeconds = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "自动触发"))
	bool bAutoTrigger = false;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UBalloonPhysicsStrategy : public UExecutorPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "升力 (N)"))
	float LiftN = 0.0f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UUmbrellaPhysicsStrategy : public UExecutorPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "阻力面积 (m²)"))
	float DragAreaM2 = 1.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "空气密度 (kg/m³)"))
	float AirDensityKgM3 = 1.225f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};

UCLASS(BlueprintType, DefaultToInstanced, EditInlineNew)
class CIRROVA_API UAerofoilPhysicsStrategy : public UExecutorPhysicsStrategy
{
	GENERATED_BODY()

public:
	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "翼型类型"))
	int32 Type = 0;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "翼面积 (m²)"))
	float Area = 5.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "弯度 (度)"))
	float CamberDeg = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "最大控制角 (度)"))
	float MaxControlAngleDeg = 30.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "失速角 (度)"))
	float StallAngleDeg = 16.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "升力倍率"))
	float LiftMultiplier = 1.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "阻力倍率"))
	float DragMultiplier = 1.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "动画倍率"))
	float AnimationMultiplier = 1.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "空气密度 (kg/m³)"))
	float AirDensityKgM3 = 0.0f;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "始终生效"))
	bool bAlwaysActive = false;

	UPROPERTY(EditAnywhere, Category = "参数", meta = (DisplayName = "弦长 (m)"))
	float ChordM = 1.0f;

	virtual void BuildRuntime(const UCirrovaModule& Owner, FCirrovaModuleRuntimeSpec& Out) const override;
};
