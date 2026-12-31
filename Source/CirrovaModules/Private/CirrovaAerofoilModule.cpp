#include "CirrovaAerofoilModule.h"

#include "CirrovaEngineAero.h"
#include "CirrovaModuleRegistry.h"
#include "CirrovaMountedForce.h"

namespace
{
	// 参数：Type、Area（m²）、CamberDeg（deg）、MaxControlAngleDeg（deg）、StallAngleDeg（deg）、
	// LiftMultiplier、DragMultiplier、AnimationMultiplier、AirDensityKgM3（kg/m³）、AlwaysActive（0/1）、
	// ChordM（m）。

	const FName TypeParameter(TEXT("Type"));
	const FName AreaParameter(TEXT("Area"));
	const FName CamberParameter(TEXT("CamberDeg"));
	const FName MaxControlAngleParameter(TEXT("MaxControlAngleDeg"));
	const FName StallAngleParameter(TEXT("StallAngleDeg"));
	const FName LiftMultiplierParameter(TEXT("LiftMultiplier"));
	const FName DragMultiplierParameter(TEXT("DragMultiplier"));
	const FName AerofoilAnimationMultiplierParameter(TEXT("AnimationMultiplier"));
	const FName AerofoilAirDensityParameter(TEXT("AirDensityKgM3"));
	const FName AlwaysActiveParameter(TEXT("AlwaysActive"));
	const FName ChordParameter(TEXT("ChordM"));

	constexpr float DefaultAreaM2 = 5.0f;
	constexpr float MaxAreaM2 = 1.0e4f;
	constexpr float MaxCamberDeg = 90.0f;
	constexpr float DefaultMaxControlAngleDeg = 30.0f;
	constexpr float MaxControlAngleDegLimit = 180.0f;
	constexpr float DefaultStallAngleDeg = 16.0f;
	constexpr float MinStallAngleDeg = 0.1f;
	constexpr float MaxStallAngleDeg = 90.0f;
	constexpr float DefaultMultiplier = 1.0f;
	constexpr float MaxMultiplier = 100.0f;
	constexpr float AerofoilMaxAirDensityKgM3 = 100.0f;
	constexpr float AerofoilDefaultAirDensityKgM3 = 1.225f;
	constexpr float DefaultChordM = 1.0f;
	constexpr float MinChordM = 0.01f;
	constexpr float MaxChordM = 100.0f;

	bool IsFiniteVector(const FVector& Value)
	{
		return FMath::IsFinite(Value.X) && FMath::IsFinite(Value.Y) && FMath::IsFinite(Value.Z);
	}

	float ReadAerofoilTriggerLevel(const FCirrovaModuleContext& Context)
	{
		const FCirrovaModulePortSample* Sample = Context.FindSignalInput(FName(TEXT("Trigger")));
		if (!Sample || !Sample->bValid || !FMath::IsFinite(Sample->Value)) { return 0.0f; }
		return FMath::Clamp(Sample->Value, 0.0f, 1.0f);
	}

	/** 翼面效应器：按翼型/弯度/控制偏转与相对气流计算升阻力并提交到作用点。 */
	class FAerofoilModule final : public FCirrovaModuleExecutor
	{
	public:
		explicit FAerofoilModule(const FCirrovaModuleConfig& Config)
			: ForceAxisLocal(Config.LocalTransform.GetUnitAxis(EAxis::X))
			, OffsetLocalCm(Config.LocalTransform.GetLocation())
			, ControlAxisLocal(Config.LocalTransform.GetUnitAxis(EAxis::Z))
		{
			const float TypeValue = FCirrovaMountedForce::ClampParameter(
				Config, TypeParameter, 0.0f, 0.0f, 3.0f);
			Params.Type = static_cast<CirrovaEngine::ECirrovaAerofoilType>(
				FMath::Clamp(FMath::RoundToInt(TypeValue), 0, 3));
			Params.AreaM2 = FCirrovaMountedForce::ClampParameter(
				Config, AreaParameter, DefaultAreaM2, 0.0f, MaxAreaM2);
			Params.CamberDeg = FCirrovaMountedForce::ClampParameter(
				Config, CamberParameter, 0.0f, -MaxCamberDeg, MaxCamberDeg);
			Params.MaxControlAngleDeg = FCirrovaMountedForce::ClampParameter(
				Config, MaxControlAngleParameter, DefaultMaxControlAngleDeg, 0.0f, MaxControlAngleDegLimit);
			Params.StallAngleDeg = FCirrovaMountedForce::ClampParameter(
				Config, StallAngleParameter, DefaultStallAngleDeg, MinStallAngleDeg, MaxStallAngleDeg);
			Params.LiftMultiplier = FCirrovaMountedForce::ClampParameter(
				Config, LiftMultiplierParameter, DefaultMultiplier, 0.0f, MaxMultiplier);
			Params.DragMultiplier = FCirrovaMountedForce::ClampParameter(
				Config, DragMultiplierParameter, DefaultMultiplier, 0.0f, MaxMultiplier);
			Params.ChordM = FCirrovaMountedForce::ClampParameter(
				Config, ChordParameter, DefaultChordM, MinChordM, MaxChordM);
			Params.bAlwaysActive = FCirrovaMountedForce::ClampParameter(
				Config, AlwaysActiveParameter, 0.0f, 0.0f, 1.0f) >= 0.5f;
			Params.AirDensityKgM3 = AerofoilDefaultAirDensityKgM3;
			AirDensityOverrideKgM3 = FCirrovaMountedForce::ClampParameter(
				Config, AerofoilAirDensityParameter, 0.0f, 0.0f, AerofoilMaxAirDensityKgM3);
			AnimationMultiplier = FCirrovaMountedForce::ClampParameter(
				Config, AerofoilAnimationMultiplierParameter, DefaultMultiplier, 0.0f, MaxMultiplier);
		}

		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
		{
			// 控制输入按类型选择；控制角在无步长/无效变换时也缓存，保证动画连续。
			const float RawControl = SelectControlInput(Context);
			const float ControlInput = FMath::IsFinite(RawControl)
				? FMath::Clamp(RawControl, -1.0f, 1.0f)
				: 0.0f;
			const float ControlAngleDeg = ControlInput * Params.MaxControlAngleDeg;
			LastControlAngleDeg = FMath::IsFinite(ControlAngleDeg) ? ControlAngleDeg : 0.0f;

			if (!FMath::IsFinite(Context.DeltaTime) || Context.DeltaTime <= 0.0f
				|| Context.ChassisToWorld.ContainsNaN())
			{
				return;
			}

			// 安装点相对质心的速度：线速度 + ω×r，转底盘本地 m/s。
			const FVector OffsetWorldCm =
				Context.ChassisToWorld.TransformPosition(OffsetLocalCm) - Context.CenterOfMassWorld;
			const FVector VpWorldCm = Context.LinearVelocityCm
				+ FVector::CrossProduct(Context.AngularVelocityRad, OffsetWorldCm);
			const FVector LocalV = Context.ChassisToWorld.InverseTransformVectorNoScale(VpWorldCm * 0.01);

			CirrovaEngine::FAerofoilInput Input;
			Input.LocalVelocityMps[0] = static_cast<float>(LocalV.X);
			Input.LocalVelocityMps[1] = static_cast<float>(LocalV.Y);
			Input.LocalVelocityMps[2] = static_cast<float>(LocalV.Z);
			Input.ForceAxisLocal[0] = static_cast<float>(ForceAxisLocal.X);
			Input.ForceAxisLocal[1] = static_cast<float>(ForceAxisLocal.Y);
			Input.ForceAxisLocal[2] = static_cast<float>(ForceAxisLocal.Z);
			Input.TriggerLevel = Params.bAlwaysActive ? 1.0f : ReadAerofoilTriggerLevel(Context);
			Input.ControlInput = ControlInput;

			CirrovaEngine::FAerofoilParams StepParams = Params;
			StepParams.AirDensityKgM3 = AirDensityOverrideKgM3 > 0.0f
				? AirDensityOverrideKgM3
				: (FMath::IsFinite(Context.AirDensityKgM3) && Context.AirDensityKgM3 > 0.0f
					? Context.AirDensityKgM3
					: AerofoilDefaultAirDensityKgM3);

			const CirrovaEngine::FAerofoilResult Result = CirrovaEngine::EvaluateAerofoil(StepParams, Input);
			if (!Result.bApplied)
			{
				return;
			}

			const FVector LocalForceN(Result.LocalForceN[0], Result.LocalForceN[1], Result.LocalForceN[2]);
			const FVector ForceWorld = Context.ChassisToWorld.TransformVectorNoScale(LocalForceN);
			// 纯模型偏移为沿模块本地 X 的标量（m）；转 cm 后沿底盘本地的模块 X 轴叠加。
			const FVector PositionCm = Context.ChassisToWorld.TransformPosition(
				OffsetLocalCm + ForceAxisLocal * (Result.LocalCenterShiftM * 100.0f));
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
			const FVector RotationAxis = IsFiniteVector(ControlAxisLocal) && !ControlAxisLocal.IsNearlyZero()
				? ControlAxisLocal
				: FVector::UpVector;
			Out.LocalRotation = FQuat(
				RotationAxis,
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

		FVector ForceAxisLocal = FVector::ForwardVector;
		FVector OffsetLocalCm = FVector::ZeroVector;
		FVector ControlAxisLocal = FVector::UpVector;
		CirrovaEngine::FAerofoilParams Params;
		float AirDensityOverrideKgM3 = 0.0f;
		float AnimationMultiplier = 1.0f;
		float LastControlAngleDeg = 0.0f;
	};
}

void RegisterCirrovaAerofoilModule(FCirrovaModuleRegistry& Registry)
{
	FCirrovaModuleTypeDescriptor Descriptor =
		FCirrovaModuleTypeDescriptor::SignalEffector(FName(TEXT("Aerofoil")), 6ULL);
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		TypeParameter, 0.0f, 0.0f, 3.0f, TEXT(""),
		TEXT("0=Fixed,1=Wing,2=Rudder,3=Elevator（Wing→Roll,Rudder→Yaw,Elevator→Pitch）")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		AreaParameter, DefaultAreaM2, 0.0f, MaxAreaM2, TEXT("m^2"), TEXT("翼面积")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		CamberParameter, 0.0f, -MaxCamberDeg, MaxCamberDeg, TEXT("deg"), TEXT("弯度角，叠加到总攻角")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		MaxControlAngleParameter, DefaultMaxControlAngleDeg, 0.0f, MaxControlAngleDegLimit, TEXT("deg"),
		TEXT("控制面最大偏转角")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		StallAngleParameter, DefaultStallAngleDeg, MinStallAngleDeg, MaxStallAngleDeg, TEXT("deg"),
		TEXT("失速角")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		LiftMultiplierParameter, DefaultMultiplier, 0.0f, MaxMultiplier, TEXT(""), TEXT("升力倍率")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		DragMultiplierParameter, DefaultMultiplier, 0.0f, MaxMultiplier, TEXT(""), TEXT("阻力倍率")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		AerofoilAnimationMultiplierParameter, DefaultMultiplier, 0.0f, MaxMultiplier, TEXT(""),
		TEXT("动画偏转倍率")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		AerofoilAirDensityParameter, 0.0f, 0.0f, AerofoilMaxAirDensityKgM3, TEXT("kg/m^3"),
		TEXT("0=使用车辆空气密度，>0 时覆盖")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		AlwaysActiveParameter, 0.0f, 0.0f, 1.0f, TEXT(""),
		TEXT("0=受触发电平门控，1=忽略触发电平")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		ChordParameter, DefaultChordM, MinChordM, MaxChordM, TEXT("m"),
		TEXT("机翼升力中心前后移动参考弦长（仅 Wing 类型）")));

	Registry.Register(
		Descriptor,
		[](const FCirrovaModuleConfig& Config) -> TUniquePtr<FCirrovaModuleExecutor>
		{
			return MakeUnique<FAerofoilModule>(Config);
		}
	);
}
