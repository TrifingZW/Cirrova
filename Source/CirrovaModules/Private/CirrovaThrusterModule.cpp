#include "CirrovaThrusterModule.h"

#include "CirrovaEngineAero.h"
#include "CirrovaModuleRegistry.h"
#include "CirrovaMountedForce.h"

namespace
{
	// 参数：ThrustN（N）、MaxThrustN（N）、UseThrottle（0/1）、BoostMultiplier、SteeringEnabled（0/1）、
	// MaxSteeringAngleDeg（deg）、SteeringForceEffect、MaxSpeedMps（m/s）、AnimationMultiplier。

	const FName ThrusterThrustParameter(TEXT("ThrustN"));
	const FName ThrusterMaxThrustParameter(TEXT("MaxThrustN"));
	const FName UseThrottleParameter(TEXT("UseThrottle"));
	const FName BoostMultiplierParameter(TEXT("BoostMultiplier"));
	const FName SteeringEnabledParameter(TEXT("SteeringEnabled"));
	const FName MaxSteeringAngleParameter(TEXT("MaxSteeringAngleDeg"));
	const FName SteeringForceEffectParameter(TEXT("SteeringForceEffect"));
	const FName MaxSpeedParameter(TEXT("MaxSpeedMps"));
	const FName ThrusterAnimationMultiplierParameter(TEXT("AnimationMultiplier"));

	constexpr float MaxThrustN = 1.0e7f;
	constexpr float DefaultBoostMultiplier = 2.0f;
	constexpr float MaxBoostMultiplier = 100.0f;
	constexpr float MaxSteeringAngleDeg = 180.0f;
	constexpr float DefaultSteeringForceEffect = 1.0f;
	constexpr float MaxSteeringForceEffect = 10.0f;
	constexpr float MaxSpeedMpsLimit = 1000.0f;
	constexpr float DefaultAnimationMultiplier = 1.0f;
	constexpr float MaxAnimationMultiplier = 100.0f;

	float ReadThrusterTriggerLevel(const FCirrovaModuleContext& Context)
	{
		const FCirrovaModulePortSample* Sample = Context.FindSignalInput(FName(TEXT("Trigger")));
		if (!Sample || !Sample->bValid || !FMath::IsFinite(Sample->Value)) { return 0.0f; }
		return FMath::Clamp(Sample->Value, 0.0f, 1.0f);
	}

	/** 构建模拟输入；字段原样映射，钳制与有限性由纯模型处理。 */
	CirrovaEngine::FThrusterInput MakeThrusterInput(const FCirrovaModuleContext& Context)
	{
		CirrovaEngine::FThrusterInput Input;
		Input.TriggerLevel = ReadThrusterTriggerLevel(Context);
		Input.bTriggered = Input.TriggerLevel > 0.5f;
		Input.Throttle = Context.Throttle;
		Input.Boost = Context.Boost;
		Input.Steering = Context.Steering;
		Input.VehicleSpeedMps = Context.VehicleSpeedMps;
		return Input;
	}

	/** 推进器效应器：保留旧触发恒力模式，支持模拟油门、Boost、矢量转向、限速与偏转动画。 */
	class FThrusterModule final : public FCirrovaModuleExecutor
	{
	public:
		explicit FThrusterModule(const FCirrovaModuleConfig& Config)
			: Mount(Config)
			, LocalRotation(Config.LocalTransform.GetRotation())
		{
			Params.ThrustN = FCirrovaMountedForce::ClampParameter(
				Config, ThrusterThrustParameter, 0.0f, 0.0f, MaxThrustN);
			Params.MaxThrustN = FCirrovaMountedForce::ClampParameter(
				Config, ThrusterMaxThrustParameter, 0.0f, 0.0f, MaxThrustN);
			Params.bUseThrottle = FCirrovaMountedForce::ClampParameter(
				Config, UseThrottleParameter, 0.0f, 0.0f, 1.0f) >= 0.5f;
			Params.BoostMultiplier = FCirrovaMountedForce::ClampParameter(
				Config, BoostMultiplierParameter, DefaultBoostMultiplier, 0.0f, MaxBoostMultiplier);
			Params.bSteeringEnabled = FCirrovaMountedForce::ClampParameter(
				Config, SteeringEnabledParameter, 0.0f, 0.0f, 1.0f) >= 0.5f;
			Params.MaxSteeringAngleDeg = FCirrovaMountedForce::ClampParameter(
				Config, MaxSteeringAngleParameter, 0.0f, 0.0f, MaxSteeringAngleDeg);
			Params.SteeringForceEffect = FCirrovaMountedForce::ClampParameter(
				Config, SteeringForceEffectParameter, DefaultSteeringForceEffect, 0.0f, MaxSteeringForceEffect);
			Params.MaxSpeedMps = FCirrovaMountedForce::ClampParameter(
				Config, MaxSpeedParameter, 0.0f, 0.0f, MaxSpeedMpsLimit);
			Params.AnimationMultiplier = FCirrovaMountedForce::ClampParameter(
				Config, ThrusterAnimationMultiplierParameter, DefaultAnimationMultiplier, 0.0f, MaxAnimationMultiplier);
		}

		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
		{
			const CirrovaEngine::FThrusterResult Result =
				CirrovaEngine::EvaluateThruster(Params, MakeThrusterInput(Context));
			LastEffectiveAngleDeg = FMath::IsFinite(Result.EffectiveAngleDeg)
				? Result.EffectiveAngleDeg
				: 0.0f;
			if (!Result.bApplied || !FCirrovaMountedForce::IsUsableStep(Context))
			{
				return;
			}

			// 模型力为模块本地坐标；先按安装旋转转到底盘本地，再转世界（保持旧 LocalTransform +X 轴语义）。
			const FVector LocalForceN(Result.LocalForceN[0], Result.LocalForceN[1], Result.LocalForceN[2]);
			const FVector ChassisForceN = LocalRotation.RotateVector(LocalForceN);
			const FVector ForceWorld = Context.ChassisToWorld.TransformVectorNoScale(ChassisForceN);
			Mount.TrySubmit(Context, Commands, ForceWorld);
		}

		virtual void Reset() override
		{
			LastEffectiveAngleDeg = 0.0f;
		}

		virtual void GetAnimationState(FCirrovaModuleAnimationState& Out) const override
		{
			Out = FCirrovaModuleAnimationState();
			Out.bRotate = true;
			Out.LocalRotation = FQuat(
				FVector::UpVector,
				FMath::DegreesToRadians(LastEffectiveAngleDeg * Params.AnimationMultiplier));
			Out.Scalar = LastEffectiveAngleDeg;
		}

		virtual FString GetDebugString() const override
		{
			return FString::Printf(TEXT("thruster steer %.2f deg"), LastEffectiveAngleDeg);
		}

	private:
		FCirrovaMountedForce Mount;
		FQuat LocalRotation = FQuat::Identity;
		CirrovaEngine::FThrusterParams Params;
		float LastEffectiveAngleDeg = 0.0f;
	};
}

void RegisterCirrovaThrusterModule(FCirrovaModuleRegistry& Registry)
{
	FCirrovaModuleTypeDescriptor Descriptor =
		FCirrovaModuleTypeDescriptor::SignalEffector(FName(TEXT("Thruster")), 2ULL);
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		ThrusterThrustParameter, 0.0f, 0.0f, 1.0e7f, TEXT("N")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		ThrusterMaxThrustParameter, 0.0f, 0.0f, 1.0e7f, TEXT("N"),
		TEXT("模拟油门模式的基准最大推力；0 时保留旧触发恒力模式")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		UseThrottleParameter, 0.0f, 0.0f, 1.0f, TEXT(""),
		TEXT("0=旧触发恒力模式，1=模拟油门模式")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		BoostMultiplierParameter, DefaultBoostMultiplier, 0.0f, MaxBoostMultiplier, TEXT(""),
		TEXT("Boost 倍率：Thrust *= 1 + clamp(Boost,0,1) * BoostMultiplier")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		SteeringEnabledParameter, 0.0f, 0.0f, 1.0f, TEXT(""),
		TEXT("0=关闭矢量转向，1=启用")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		MaxSteeringAngleParameter, 0.0f, 0.0f, MaxSteeringAngleDeg, TEXT("deg"),
		TEXT("矢量偏转角上限")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		SteeringForceEffectParameter, DefaultSteeringForceEffect, 0.0f, MaxSteeringForceEffect, TEXT(""),
		TEXT("矢量转角生效系数")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		MaxSpeedParameter, 0.0f, 0.0f, MaxSpeedMpsLimit, TEXT("m/s"),
		TEXT("0=不限速；超过该速度时推力按比例衰减")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		ThrusterAnimationMultiplierParameter, DefaultAnimationMultiplier, 0.0f, MaxAnimationMultiplier, TEXT(""),
		TEXT("矢量偏转动画倍率")));

	Registry.Register(
		Descriptor,
		[](const FCirrovaModuleConfig& Config) -> TUniquePtr<FCirrovaModuleExecutor>
		{
			return MakeUnique<FThrusterModule>(Config);
		}
	);
}
