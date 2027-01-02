#include "CirrovaBuiltInExecutors.h"

#include "CirrovaEngineAero.h"

#include <cmath>

namespace
{
	bool IsFiniteVector(const FVector& Value)
	{
		return FMath::IsFinite(Value.X) && FMath::IsFinite(Value.Y) && FMath::IsFinite(Value.Z);
	}

	bool IsUsableStep(const FCirrovaModuleContext& Context)
	{
		return FMath::IsFinite(Context.DeltaTime)
			&& Context.DeltaTime > 0.0f
			&& !Context.ChassisToWorld.ContainsNaN();
	}

	bool TrySubmitForce(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands, const FVector& ForceN)
	{
		if (!IsUsableStep(Context) || !IsFiniteVector(ForceN) || ForceN.IsNearlyZero())
		{
			return false;
		}
		const FVector PositionCm = Context.ChassisToWorld.TransformPosition(FVector::ZeroVector);
		if (!IsFiniteVector(PositionCm))
		{
			return false;
		}
		return Commands.AddForceChecked(ForceN, PositionCm, Context.ModuleIndex).bAccepted;
	}

	float ClampParameter(const float Value, const float Default, const float Min, const float Max)
	{
		return FMath::Clamp(FMath::IsFinite(Value) ? Value : Default, Min, Max);
	}

	float ReadTriggerLevel(const FCirrovaModuleContext& Context)
	{
		const FCirrovaModulePortSample* Sample = Context.FindSignalInput(FName(TEXT("trigger")));
		if (!Sample || !Sample->bValid || !FMath::IsFinite(Sample->Value))
		{
			return 0.0f;
		}
		return FMath::Clamp(Sample->Value, 0.0f, 1.0f);
	}

	bool IsTriggered(const FCirrovaModuleContext& Context)
	{
		return ReadTriggerLevel(Context) > 0.5f;
	}

	/** 螺旋桨执行器：连接轴时按轴速产生推力与粘性负载扭矩，否则按触发信号施加恒定推力。 */
	class FPropellerExecutor final : public FCirrovaModuleExecutor
	{
	public:
		explicit FPropellerExecutor(const FCirrovaPropellerExecutorParams& Params)
			: ThrustN(ClampParameter(Params.ThrustN, 0.0f, 0.0f, 1.0e7f))
			, MaxThrustN(ClampParameter(Params.MaxThrustN, 0.0f, 0.0f, 1.0e7f))
			, ReferenceOmegaRadPerSec(ClampParameter(Params.ReferenceOmegaRadPerSec, 100.0f, 0.01f, 1000.0f))
			, LoadTorqueCoefficient(ClampParameter(Params.LoadTorqueCoefficient, 0.0f, 0.0f, 1.0e4f))
		{
		}

		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
		{
			const bool bUsableStep = IsUsableStep(Context);
			bLastStepUsable = bUsableStep;
			if (!bUsableStep)
			{
				return;
			}

			const FCirrovaModuleShaftSample* ShaftSample = FindPropellerShaft(Context);
			const bool bShaftConnected = ShaftSample && ShaftSample->bConnected;
			const float ShaftOmegaRad = bShaftConnected ? ShaftSample->OmegaRad : 0.0f;
			bLastShaftDrive = bShaftConnected;
			LastThrustN = 0.0f;
			LastLoadTorqueNm = 0.0f;
			LastOmegaRad = ShaftOmegaRad;

			const FVector WorldAxis = Context.ChassisToWorld.TransformVectorNoScale(FVector::ForwardVector).GetSafeNormal();
			if (bShaftConnected)
			{
				if (!FMath::IsFinite(ShaftOmegaRad))
				{
					return;
				}
				const float Speed = FMath::Abs(ShaftOmegaRad);
				if (Speed <= MinShaftSpeedRadPerSec || ReferenceOmegaRadPerSec <= 0.0f)
				{
					return;
				}

				const float Factor = FMath::Clamp(Speed / ReferenceOmegaRadPerSec, 0.0f, 1.0f);
				const float Thrust = MaxThrustN * Factor;
				const float DirectionSign = ShaftOmegaRad >= 0.0f ? 1.0f : -1.0f;
				if (FMath::IsFinite(Thrust) && Thrust > 0.0f && !WorldAxis.IsNearlyZero())
				{
					if (TrySubmitForce(Context, Commands, WorldAxis * (DirectionSign * Thrust)))
					{
						LastThrustN = Thrust;
					}
				}

				const float LoadTorque = -LoadTorqueCoefficient * ShaftOmegaRad;
				if (FMath::IsFinite(LoadTorque) && FMath::Abs(LoadTorque) > MinLoadTorqueNm)
				{
					if (Commands.AddShaftTorqueChecked(LoadTorque, Context.ModuleIndex, ShaftPortSlot).bAccepted)
					{
						LastLoadTorqueNm = LoadTorque;
					}
				}
				return;
			}

			if (IsTriggered(Context) && ThrustN > 0.0f && FMath::IsFinite(ThrustN) && !WorldAxis.IsNearlyZero())
			{
				if (TrySubmitForce(Context, Commands, WorldAxis * ThrustN))
				{
					LastThrustN = ThrustN;
				}
			}
		}

		virtual void Reset() override
		{
			LastOmegaRad = 0.0f;
			PostSolveOmegaRad = 0.0f;
			LastThrustN = 0.0f;
			LastLoadTorqueNm = 0.0f;
			bLastShaftDrive = false;
			bLastPostShaftConnected = false;
			CumulativeAngleRad = 0.0f;
			bCumulativeAngleValid = false;
			bLastStepUsable = false;
		}

		virtual void GetOutputDeclarations(TArray<FCirrovaModuleOutputSchema>& Out) const override
		{
			Out.Reset();
			AddOutputSchemas(Out);
		}

		virtual void GetOutputValues(TArray<FCirrovaModuleOutputValue>& Out) const override
		{
			Out.Reset();

			FCirrovaModuleOutputValue CumulativeAngle;
			CumulativeAngle.Key = CumulativeAngleKey;
			CumulativeAngle.Value = CumulativeAngleRad;
			CumulativeAngle.Unit = ECirrovaOutputUnit::Radians;
			CumulativeAngle.Phase = ECirrovaSamplePhase::PostSolveResult;
			CumulativeAngle.bValid = bCumulativeAngleValid && bLastPostShaftConnected;
			Out.Add(CumulativeAngle);

			FCirrovaModuleOutputValue ShaftOmega;
			ShaftOmega.Key = ShaftOmegaKey;
			ShaftOmega.Value = bLastPostShaftConnected ? PostSolveOmegaRad : 0.0f;
			ShaftOmega.Unit = ECirrovaOutputUnit::RadiansPerSecond;
			ShaftOmega.Phase = ECirrovaSamplePhase::PostSolveResult;
			ShaftOmega.bValid = bLastStepUsable && bLastPostShaftConnected && FMath::IsFinite(PostSolveOmegaRad);
			Out.Add(ShaftOmega);

			FCirrovaModuleOutputValue Thrust;
			Thrust.Key = ThrustKey;
			Thrust.Value = LastThrustN;
			Thrust.Unit = ECirrovaOutputUnit::Newtons;
			Thrust.Phase = ECirrovaSamplePhase::PreSolveInput;
			Thrust.bValid = bLastStepUsable;
			Out.Add(Thrust);

			FCirrovaModuleOutputValue LoadTorque;
			LoadTorque.Key = LoadTorqueKey;
			LoadTorque.Value = LastLoadTorqueNm;
			LoadTorque.Unit = ECirrovaOutputUnit::NewtonMeters;
			LoadTorque.Phase = ECirrovaSamplePhase::PreSolveInput;
			LoadTorque.bValid = bLastStepUsable;
			Out.Add(LoadTorque);
		}

		virtual void SamplePostSolveOutputs(FCirrovaModuleContext& Context, TArray<FCirrovaModuleOutputValue>& Out) override
		{
			bool bConnected = false;
			float Omega = 0.0f;
			if (const FCirrovaModuleShaftSample* ShaftSample = FindPropellerShaft(Context))
			{
				bConnected = ShaftSample->bConnected;
				Omega = bConnected ? ShaftSample->OmegaRad : 0.0f;
			}
			bConnected = bConnected && FMath::IsFinite(Omega);
			bLastPostShaftConnected = bConnected;
			PostSolveOmegaRad = bConnected ? Omega : 0.0f;
			if (bConnected && FMath::IsFinite(Context.DeltaTime) && Context.DeltaTime > 0.0f)
			{
				const double NextAngle = static_cast<double>(CumulativeAngleRad)
					+ static_cast<double>(Omega) * static_cast<double>(Context.DeltaTime);
				const float NextAngleFloat = static_cast<float>(NextAngle);
				if (FMath::IsFinite(NextAngleFloat)
					&& FMath::Abs(NextAngle) <= static_cast<double>(TNumericLimits<float>::Max()))
				{
					CumulativeAngleRad = NextAngleFloat;
					bCumulativeAngleValid = true;
				}
				else
				{
					bCumulativeAngleValid = false;
				}
			}
			else
			{
				bCumulativeAngleValid = false;
			}
			LastOmegaRad = bConnected ? Omega : 0.0f;
			GetOutputValues(Out);
		}

		virtual FString GetDebugString() const override
		{
			if (bLastShaftDrive)
			{
				return FString::Printf(
					TEXT("propeller shaft omega %.2f rad/s thrust %.0f N load %.2f Nm"),
					LastOmegaRad,
					LastThrustN,
					LastLoadTorqueNm);
			}
			return FString::Printf(TEXT("propeller signal thrust %.0f N"), LastThrustN);
		}

		static void AddOutputSchemas(TArray<FCirrovaModuleOutputSchema>& Out)
		{
			FCirrovaModuleOutputSchema CumulativeAngle;
			CumulativeAngle.Key = CumulativeAngleKey;
			CumulativeAngle.Phase = ECirrovaSamplePhase::PostSolveResult;
			CumulativeAngle.Unit = ECirrovaOutputUnit::Radians;
			CumulativeAngle.bContinuous = true;
			CumulativeAngle.bRequiresConnection = true;
			CumulativeAngle.Semantics = TEXT("按步后轴角速度累计的轴转角（rad，连续不环绕）");
			Out.Add(CumulativeAngle);

			FCirrovaModuleOutputSchema ShaftOmega;
			ShaftOmega.Key = ShaftOmegaKey;
			ShaftOmega.Phase = ECirrovaSamplePhase::PostSolveResult;
			ShaftOmega.Unit = ECirrovaOutputUnit::RadiansPerSecond;
			ShaftOmega.bContinuous = true;
			ShaftOmega.bRequiresConnection = true;
			ShaftOmega.Semantics = TEXT("求解后实际轴角速度（rad/s）");
			Out.Add(ShaftOmega);

			FCirrovaModuleOutputSchema Thrust;
			Thrust.Key = ThrustKey;
			Thrust.Phase = ECirrovaSamplePhase::PreSolveInput;
			Thrust.Unit = ECirrovaOutputUnit::Newtons;
			Thrust.bContinuous = true;
			Thrust.bRequiresConnection = false;
			Thrust.Semantics = TEXT("本步按步前轴速提交的推力命令（N）");
			Out.Add(Thrust);

			FCirrovaModuleOutputSchema LoadTorque;
			LoadTorque.Key = LoadTorqueKey;
			LoadTorque.Phase = ECirrovaSamplePhase::PreSolveInput;
			LoadTorque.Unit = ECirrovaOutputUnit::NewtonMeters;
			LoadTorque.bContinuous = true;
			LoadTorque.bRequiresConnection = false;
			LoadTorque.Semantics = TEXT("本步按步前轴速提交的负载扭矩命令（N·m）");
			Out.Add(LoadTorque);
		}

		static const FName CumulativeAngleKey;
		static const FName ShaftOmegaKey;
		static const FName ThrustKey;
		static const FName LoadTorqueKey;

	private:
		static const FCirrovaModuleShaftSample* FindPropellerShaft(const FCirrovaModuleContext& Context)
		{
			for (const FCirrovaModuleShaftSample& Sample : Context.Shafts)
			{
				if (Sample.Name == ShaftPortName)
				{
					return &Sample;
				}
			}
			return Context.FindShaft(ShaftPortSlot);
		}

		static constexpr float MinShaftSpeedRadPerSec = 1.0e-3f;
		static constexpr float MinLoadTorqueNm = 1.0e-6f;
		// 端口顺序：0 trigger，1 shaft。
		static constexpr int32 ShaftPortSlot = 1;
		static const FName ShaftPortName;

		float ThrustN = 0.0f;
		float MaxThrustN = 0.0f;
		float ReferenceOmegaRadPerSec = 100.0f;
		float LoadTorqueCoefficient = 0.0f;

		float LastOmegaRad = 0.0f;
		float PostSolveOmegaRad = 0.0f;
		float LastThrustN = 0.0f;
		float LastLoadTorqueNm = 0.0f;
		float CumulativeAngleRad = 0.0f;
		bool bLastShaftDrive = false;
		bool bLastPostShaftConnected = false;
		bool bCumulativeAngleValid = false;
		bool bLastStepUsable = false;
	};

	const FName FPropellerExecutor::CumulativeAngleKey(TEXT("CumulativeAngleRad"));
	const FName FPropellerExecutor::ShaftOmegaKey(TEXT("ShaftOmegaRadPerSec"));
	const FName FPropellerExecutor::ThrustKey(TEXT("ThrustN"));
	const FName FPropellerExecutor::LoadTorqueKey(TEXT("LoadTorqueNm"));
	const FName FPropellerExecutor::ShaftPortName(TEXT("shaft"));

	/** 推进器执行器：旧触发恒力模式与模拟油门/Boost/矢量转向/限速模式。 */
	class FThrusterExecutor final : public FCirrovaModuleExecutor
	{
	public:
		explicit FThrusterExecutor(const FCirrovaThrusterExecutorParams& InParams)
		{
			Params.ThrustN = ClampParameter(InParams.ThrustN, 0.0f, 0.0f, 1.0e7f);
			Params.MaxThrustN = ClampParameter(InParams.MaxThrustN, 0.0f, 0.0f, 1.0e7f);
			Params.bUseThrottle = InParams.bUseThrottle;
			Params.BoostMultiplier = ClampParameter(InParams.BoostMultiplier, 2.0f, 0.0f, 100.0f);
			Params.bSteeringEnabled = InParams.bSteeringEnabled;
			Params.MaxSteeringAngleDeg = ClampParameter(InParams.MaxSteeringAngleDeg, 0.0f, 0.0f, 180.0f);
			Params.SteeringForceEffect = ClampParameter(InParams.SteeringForceEffect, 1.0f, 0.0f, 10.0f);
			Params.MaxSpeedMps = ClampParameter(InParams.MaxSpeedMps, 0.0f, 0.0f, 1000.0f);
			Params.AnimationMultiplier = ClampParameter(InParams.AnimationMultiplier, 1.0f, 0.0f, 100.0f);
		}

		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
		{
			CirrovaEngine::FThrusterInput Input;
			Input.TriggerLevel = ReadTriggerLevel(Context);
			Input.bTriggered = Input.TriggerLevel > 0.5f;
			Input.Throttle = Context.Throttle;
			Input.Boost = Context.Boost;
			Input.Steering = Context.Steering;
			Input.VehicleSpeedMps = Context.VehicleSpeedMps;

			const CirrovaEngine::FThrusterResult Result = CirrovaEngine::EvaluateThruster(Params, Input);
			LastEffectiveAngleDeg = FMath::IsFinite(Result.EffectiveAngleDeg) ? Result.EffectiveAngleDeg : 0.0f;
			if (!Result.bApplied || !IsUsableStep(Context))
			{
				return;
			}

			const FVector LocalForceN(Result.LocalForceN[0], Result.LocalForceN[1], Result.LocalForceN[2]);
			const FVector ForceWorld = Context.ChassisToWorld.TransformVectorNoScale(LocalForceN);
			TrySubmitForce(Context, Commands, ForceWorld);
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
		CirrovaEngine::FThrusterParams Params;
		float LastEffectiveAngleDeg = 0.0f;
	};

	/** 一次性推力执行器：沿本地 X 轴在持续时间内施加恒定力。 */
	class FFireworkExecutor final : public FCirrovaModuleExecutor
	{
	public:
		explicit FFireworkExecutor(const FCirrovaFireworkExecutorParams& Params)
			: ThrustN(ClampParameter(Params.ThrustN, 0.0f, 0.0f, 1.0e7f))
			, DurationSeconds(FMath::Clamp(FMath::IsFinite(Params.DurationSeconds) ? Params.DurationSeconds : 1.0f, 0.01f, 60.0f))
			, StartDelaySeconds(FMath::Clamp(FMath::IsFinite(Params.StartDelaySeconds) ? Params.StartDelaySeconds : 0.0f, 0.0f, 60.0f))
			, bAutoTrigger(Params.bAutoTrigger)
		{
		}

		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
		{
			if (!FMath::IsFinite(Context.DeltaTime) || Context.DeltaTime <= 0.0f)
			{
				return;
			}
			if (bHasFired && !bActive)
			{
				return;
			}

			double AvailableSeconds = Context.DeltaTime;
			if (!bHasFired)
			{
				if (!bAutoTrigger && !IsTriggered(Context))
				{
					return;
				}
				if (bAutoTrigger)
				{
					const double Wait = FMath::Min(AvailableSeconds, static_cast<double>(StartDelaySeconds) - ElapsedSeconds);
					ElapsedSeconds += Wait;
					AvailableSeconds -= Wait;
					if (AvailableSeconds <= 0.0)
					{
						return;
					}
				}

				bHasFired = true;
				bActive = true;
			}

			const double BurnSeconds = FMath::Min(AvailableSeconds, static_cast<double>(DurationSeconds) - ActiveElapsedSeconds);
			const bool bHasThrust = ApplyThrust(Context, Commands, BurnSeconds / Context.DeltaTime);
			ActiveElapsedSeconds += BurnSeconds;
			bActive = bHasThrust && ActiveElapsedSeconds < DurationSeconds;
		}

		virtual void Reset() override
		{
			ElapsedSeconds = 0.0f;
			ActiveElapsedSeconds = 0.0f;
			bHasFired = false;
			bActive = false;
		}

		virtual FString GetDebugString() const override
		{
			if (bActive)
			{
				return FString::Printf(TEXT("firework active %.2f/%.2f s"), ActiveElapsedSeconds, DurationSeconds);
			}
			return bHasFired ? TEXT("firework spent") : TEXT("firework armed");
		}

	private:
		bool ApplyThrust(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands, const double StepFraction) const
		{
			if (!IsUsableStep(Context) || ThrustN <= 0.0f || !FMath::IsFinite(StepFraction) || StepFraction <= 0.0)
			{
				return false;
			}
			const FVector Direction = Context.ChassisToWorld.TransformVectorNoScale(FVector::ForwardVector).GetSafeNormal();
			if (Direction.IsNearlyZero())
			{
				return false;
			}
			return TrySubmitForce(Context, Commands, Direction * (ThrustN * static_cast<float>(StepFraction)));
		}

		float ThrustN = 0.0f;
		float DurationSeconds = 1.0f;
		float StartDelaySeconds = 0.0f;
		bool bAutoTrigger = false;

		double ElapsedSeconds = 0.0;
		double ActiveElapsedSeconds = 0.0;
		bool bHasFired = false;
		bool bActive = false;
	};

	/** 气球执行器：触发时在安装点沿世界 +Z 施加恒定升力。 */
	class FBalloonExecutor final : public FCirrovaModuleExecutor
	{
	public:
		explicit FBalloonExecutor(const FCirrovaBalloonExecutorParams& Params)
			: LiftN(ClampParameter(Params.LiftN, 0.0f, 0.0f, 1.0e7f))
		{
		}

		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
		{
			if (!IsTriggered(Context) || LiftN <= 0.0f || !IsUsableStep(Context))
			{
				return;
			}
			TrySubmitForce(Context, Commands, FVector::UpVector * LiftN);
		}

		virtual FString GetDebugString() const override
		{
			return FString::Printf(TEXT("balloon %.0f N"), LiftN);
		}

	private:
		float LiftN = 0.0f;
	};

	/** 雨伞执行器：触发时在安装点施加与底盘线速度反向的二次空气阻力。 */
	class FUmbrellaExecutor final : public FCirrovaModuleExecutor
	{
	public:
		explicit FUmbrellaExecutor(const FCirrovaUmbrellaExecutorParams& Params)
			: DragAreaM2(ClampParameter(Params.DragAreaM2, 1.0f, 0.0f, 1.0e4f))
			, AirDensityKgM3(ClampParameter(Params.AirDensityKgM3, 1.225f, 0.0f, 100.0f))
		{
		}

		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
		{
			if (!IsTriggered(Context) || DragAreaM2 <= 0.0f || AirDensityKgM3 <= 0.0f || !IsUsableStep(Context))
			{
				return;
			}

			const FVector VelocityMps = Context.LinearVelocityCm * 0.01;
			const float SpeedMps = static_cast<float>(VelocityMps.Size());
			if (!FMath::IsFinite(SpeedMps) || SpeedMps <= MinSpeedMps)
			{
				return;
			}

			const FVector Direction = VelocityMps.GetSafeNormal();
			const float MagnitudeN = 0.5f * AirDensityKgM3 * DragAreaM2 * SpeedMps * SpeedMps;
			if (Direction.IsNearlyZero() || !FMath::IsFinite(MagnitudeN) || MagnitudeN <= 0.0f)
			{
				return;
			}

			TrySubmitForce(Context, Commands, -Direction * MagnitudeN);
		}

		virtual FString GetDebugString() const override
		{
			return FString::Printf(TEXT("umbrella A %.2f m2 rho %.3f"), DragAreaM2, AirDensityKgM3);
		}

	private:
		static constexpr float MinSpeedMps = 0.01f;
		float DragAreaM2 = 1.0f;
		float AirDensityKgM3 = 1.225f;
	};

	/** 翼面执行器：按翼型/弯度/控制偏转与相对气流计算升阻力并提交到作用点。 */
	class FAerofoilExecutor final : public FCirrovaModuleExecutor
	{
	public:
		explicit FAerofoilExecutor(const FCirrovaAerofoilExecutorParams& InParams)
		{
			const int32 TypeValue = FMath::Clamp(InParams.Type, 0, 3);
			Params.Type = static_cast<CirrovaEngine::ECirrovaAerofoilType>(TypeValue);
			Params.AreaM2 = ClampParameter(InParams.Area, 5.0f, 0.0f, 1.0e4f);
			Params.CamberDeg = ClampParameter(InParams.CamberDeg, 0.0f, -90.0f, 90.0f);
			Params.MaxControlAngleDeg = ClampParameter(InParams.MaxControlAngleDeg, 30.0f, 0.0f, 180.0f);
			Params.StallAngleDeg = ClampParameter(InParams.StallAngleDeg, 16.0f, 0.1f, 90.0f);
			Params.LiftMultiplier = ClampParameter(InParams.LiftMultiplier, 1.0f, 0.0f, 100.0f);
			Params.DragMultiplier = ClampParameter(InParams.DragMultiplier, 1.0f, 0.0f, 100.0f);
			Params.ChordM = ClampParameter(InParams.ChordM, 1.0f, 0.01f, 100.0f);
			Params.bAlwaysActive = InParams.bAlwaysActive;
			Params.AirDensityKgM3 = DefaultAirDensityKgM3;
			AirDensityOverrideKgM3 = ClampParameter(InParams.AirDensityKgM3, 0.0f, 0.0f, 100.0f);
			AnimationMultiplier = ClampParameter(InParams.AnimationMultiplier, 1.0f, 0.0f, 100.0f);
		}

		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
		{
			const float RawControl = SelectControlInput(Context);
			const float ControlInput = FMath::IsFinite(RawControl) ? FMath::Clamp(RawControl, -1.0f, 1.0f) : 0.0f;
			const float ControlAngleDeg = ControlInput * Params.MaxControlAngleDeg;
			LastControlAngleDeg = FMath::IsFinite(ControlAngleDeg) ? ControlAngleDeg : 0.0f;

			if (!FMath::IsFinite(Context.DeltaTime) || Context.DeltaTime <= 0.0f || Context.ChassisToWorld.ContainsNaN())
			{
				return;
			}

			const FVector OffsetWorldCm = Context.ChassisToWorld.TransformPosition(FVector::ZeroVector) - Context.CenterOfMassWorld;
			const FVector VpWorldCm = Context.LinearVelocityCm
				+ FVector::CrossProduct(Context.AngularVelocityRad, OffsetWorldCm);
			const FVector LocalV = Context.ChassisToWorld.InverseTransformVectorNoScale(VpWorldCm * 0.01);

			CirrovaEngine::FAerofoilInput Input;
			Input.LocalVelocityMps[0] = static_cast<float>(LocalV.X);
			Input.LocalVelocityMps[1] = static_cast<float>(LocalV.Y);
			Input.LocalVelocityMps[2] = static_cast<float>(LocalV.Z);
			Input.ForceAxisLocal[0] = 1.0f;
			Input.ForceAxisLocal[1] = 0.0f;
			Input.ForceAxisLocal[2] = 0.0f;
			Input.TriggerLevel = Params.bAlwaysActive ? 1.0f : ReadTriggerLevel(Context);
			Input.ControlInput = ControlInput;

			CirrovaEngine::FAerofoilParams StepParams = Params;
			StepParams.AirDensityKgM3 = AirDensityOverrideKgM3 > 0.0f
				? AirDensityOverrideKgM3
				: (FMath::IsFinite(Context.AirDensityKgM3) && Context.AirDensityKgM3 > 0.0f
					? Context.AirDensityKgM3
					: DefaultAirDensityKgM3);

			const CirrovaEngine::FAerofoilResult Result = CirrovaEngine::EvaluateAerofoil(StepParams, Input);
			if (!Result.bApplied)
			{
				return;
			}

			const FVector LocalForceN(Result.LocalForceN[0], Result.LocalForceN[1], Result.LocalForceN[2]);
			const FVector ForceWorld = Context.ChassisToWorld.TransformVectorNoScale(LocalForceN);
			const FVector PositionCm = Context.ChassisToWorld.TransformPosition(
				FVector::ForwardVector * (Result.LocalCenterShiftM * 100.0f));
			if (!IsFiniteVector(ForceWorld) || ForceWorld.IsNearlyZero() || !IsFiniteVector(PositionCm))
			{
				return;
			}
			Commands.AddForce(ForceWorld, PositionCm, Context.ModuleIndex);
		}

		virtual void Reset() override
		{
			LastControlAngleDeg = 0.0f;
		}

		virtual void GetAnimationState(FCirrovaModuleAnimationState& Out) const override
		{
			Out = FCirrovaModuleAnimationState();
			Out.bRotate = true;
			Out.LocalRotation = FQuat(
				FVector::UpVector,
				FMath::DegreesToRadians(LastControlAngleDeg * AnimationMultiplier));
			Out.Scalar = LastControlAngleDeg;
		}

		virtual FString GetDebugString() const override
		{
			return FString::Printf(
				TEXT("aerofoil type %d control %.1f deg"),
				static_cast<int32>(Params.Type),
				LastControlAngleDeg);
		}

	private:
		float SelectControlInput(const FCirrovaModuleContext& Context) const
		{
			switch (Params.Type)
			{
			case CirrovaEngine::ECirrovaAerofoilType::Wing:
				return Context.Roll;
			case CirrovaEngine::ECirrovaAerofoilType::Rudder:
				return Context.Yaw;
			case CirrovaEngine::ECirrovaAerofoilType::Elevator:
				return Context.Pitch;
			default:
				return 0.0f;
			}
		}

		static constexpr float DefaultAirDensityKgM3 = 1.225f;

		CirrovaEngine::FAerofoilParams Params;
		float AirDensityOverrideKgM3 = 0.0f;
		float AnimationMultiplier = 1.0f;
		float LastControlAngleDeg = 0.0f;
	};
}

TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreateCirrovaPropellerExecutor(const FCirrovaPropellerExecutorParams& Params)
{
	return MakeShared<FPropellerExecutor, ESPMode::ThreadSafe>(Params);
}

TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreateCirrovaThrusterExecutor(const FCirrovaThrusterExecutorParams& Params)
{
	return MakeShared<FThrusterExecutor, ESPMode::ThreadSafe>(Params);
}

TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreateCirrovaFireworkExecutor(const FCirrovaFireworkExecutorParams& Params)
{
	return MakeShared<FFireworkExecutor, ESPMode::ThreadSafe>(Params);
}

TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreateCirrovaBalloonExecutor(const FCirrovaBalloonExecutorParams& Params)
{
	return MakeShared<FBalloonExecutor, ESPMode::ThreadSafe>(Params);
}

TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreateCirrovaUmbrellaExecutor(const FCirrovaUmbrellaExecutorParams& Params)
{
	return MakeShared<FUmbrellaExecutor, ESPMode::ThreadSafe>(Params);
}

TSharedPtr<FCirrovaModuleExecutor, ESPMode::ThreadSafe> CreateCirrovaAerofoilExecutor(const FCirrovaAerofoilExecutorParams& Params)
{
	return MakeShared<FAerofoilExecutor, ESPMode::ThreadSafe>(Params);
}
