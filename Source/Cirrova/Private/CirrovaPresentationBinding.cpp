#include "CirrovaPresentationBinding.h"

#include "Components/AudioComponent.h"
#include "Components/SceneComponent.h"

namespace
{
	bool PresentationIsFiniteVector(const FVector& Value)
	{
		return FMath::IsFinite(Value.X)
			&& FMath::IsFinite(Value.Y)
			&& FMath::IsFinite(Value.Z);
	}

	bool PresentationIsFiniteQuat(const FQuat& Value)
	{
		return FMath::IsFinite(Value.X)
			&& FMath::IsFinite(Value.Y)
			&& FMath::IsFinite(Value.Z)
			&& FMath::IsFinite(Value.W);
	}

	bool PresentationIsFiniteTransform(const FTransform& Value)
	{
		return PresentationIsFiniteVector(Value.GetTranslation())
			&& PresentationIsFiniteQuat(Value.GetRotation())
			&& PresentationIsFiniteVector(Value.GetScale3D());
	}

	bool PresentationIsValidTransform(const FTransform& Value)
	{
		if (!PresentationIsFiniteTransform(Value)) { return false; }
		return Value.GetRotation().SizeSquared() > KINDA_SMALL_NUMBER;
	}

	FName MakeWheelBindingName(const FName RoleName, const TCHAR* Suffix)
	{
		return FName(*FString::Printf(TEXT("%s.%s"), *RoleName.ToString(), Suffix));
	}

	void SetReason(FString* OutReason, const TCHAR* Reason)
	{
		if (OutReason) { *OutReason = Reason; }
	}
}

FCirrovaCollisionBinding::FCirrovaCollisionBinding()
{
	SuppressedCollisionResponses.SetAllChannels(ECR_Ignore);
}

namespace CirrovaPresentation
{
	FCirrovaPresentationBinding MakeWheelTireBinding(
		const FName RoleName,
		USceneComponent* Target,
		const FName BindingName
	)
	{
		FCirrovaPresentationBinding Binding;
		Binding.BindingName = BindingName.IsNone()
			? MakeWheelBindingName(RoleName, TEXT("Tire"))
			: BindingName;
		Binding.RoleName = RoleName;
		Binding.Source = ECirrovaPresentationSource::WheelTravel;
		Binding.TargetKind = ECirrovaPresentationTargetKind::SceneComponentTransform;
		Binding.SceneTarget = Target;
		Binding.bAnimateTravel = true;
		Binding.bAnimateSteer = true;
		Binding.bAnimateSpin = true;
		return Binding;
	}

	FCirrovaPresentationBinding MakeWheelCaliperBinding(
		const FName RoleName,
		USceneComponent* Target,
		const FName BindingName
	)
	{
		FCirrovaPresentationBinding Binding;
		Binding.BindingName = BindingName.IsNone()
			? MakeWheelBindingName(RoleName, TEXT("Caliper"))
			: BindingName;
		Binding.RoleName = RoleName;
		Binding.Source = ECirrovaPresentationSource::WheelTravel;
		Binding.TargetKind = ECirrovaPresentationTargetKind::SceneComponentTransform;
		Binding.SceneTarget = Target;
		Binding.bAnimateTravel = true;
		Binding.bAnimateSteer = true;
		Binding.bAnimateSpin = false;
		return Binding;
	}

	FCirrovaPresentationBinding MakeWheelContactEffectBinding(
		const FName RoleName,
		USceneComponent* Target,
		const FName BindingName
	)
	{
		FCirrovaPresentationBinding Binding;
		Binding.BindingName = BindingName.IsNone()
			? MakeWheelBindingName(RoleName, TEXT("ContactEffect"))
			: BindingName;
		Binding.RoleName = RoleName;
		Binding.Source = ECirrovaPresentationSource::WheelInContact;
		Binding.TargetKind = ECirrovaPresentationTargetKind::SceneComponentVisibility;
		Binding.SceneTarget = Target;
		Binding.bInvertVisibilitySource = false;
		return Binding;
	}

	FCirrovaPresentationBinding MakeAudioParameterBinding(
		const FName BindingName,
		const ECirrovaPresentationSource Source,
		const FName RoleName,
		UAudioComponent* Audio,
		const FName ParameterName,
		const float Scale,
		const float Offset
	)
	{
		FCirrovaPresentationBinding Binding;
		if (!BindingName.IsNone())
		{
			Binding.BindingName = BindingName;
		}
		else if (!ParameterName.IsNone())
		{
			Binding.BindingName = ParameterName;
		}
		else
		{
			Binding.BindingName = FName(TEXT("AudioParameter"));
		}
		Binding.RoleName = RoleName;
		Binding.Source = Source;
		Binding.TargetKind = ECirrovaPresentationTargetKind::AudioParameter;
		Binding.AudioTarget = Audio;
		Binding.ParameterName = ParameterName;
		Binding.ValueScale = Scale;
		Binding.ValueOffset = Offset;
		return Binding;
	}

	FCirrovaPresentationBinding MakeCustomBinding(
		const FName BindingName,
		const ECirrovaPresentationSource Source,
		const FName RoleName,
		UObject* CustomTarget,
		const FName ParameterName,
		const float Scale,
		const float Offset
	)
	{
		FCirrovaPresentationBinding Binding;
		if (!BindingName.IsNone())
		{
			Binding.BindingName = BindingName;
		}
		else if (!ParameterName.IsNone())
		{
			Binding.BindingName = ParameterName;
		}
		else
		{
			Binding.BindingName = FName(TEXT("Custom"));
		}
		Binding.RoleName = RoleName;
		Binding.Source = Source;
		Binding.TargetKind = ECirrovaPresentationTargetKind::CustomTarget;
		Binding.CustomTarget = CustomTarget;
		Binding.ParameterName = ParameterName;
		Binding.ValueScale = Scale;
		Binding.ValueOffset = Offset;
		return Binding;
	}

	TArray<FCirrovaPresentationBinding> MakeDefaultWheelPresentations(
		const FName RoleName,
		USceneComponent* Tire,
		USceneComponent* Caliper,
		USceneComponent* ContactEffect
	)
	{
		TArray<FCirrovaPresentationBinding> Out;
		Out.Reserve(3);
		if (Tire)
		{
			Out.Add(MakeWheelTireBinding(RoleName, Tire));
		}
		if (Caliper)
		{
			Out.Add(MakeWheelCaliperBinding(RoleName, Caliper));
		}
		if (ContactEffect)
		{
			Out.Add(MakeWheelContactEffectBinding(RoleName, ContactEffect));
		}
		return Out;
	}

	bool IsWheelRoleSource(const ECirrovaPresentationSource Source)
	{
		switch (Source)
		{
		case ECirrovaPresentationSource::WheelTravel:
		case ECirrovaPresentationSource::WheelSteerAngle:
		case ECirrovaPresentationSource::WheelSpinAngle:
		case ECirrovaPresentationSource::WheelInContact:
		case ECirrovaPresentationSource::WheelContactPoint:
		case ECirrovaPresentationSource::WheelSlipRatio:
		case ECirrovaPresentationSource::WheelOmega:
			return true;
		case ECirrovaPresentationSource::EngineRPM:
		case ECirrovaPresentationSource::VehicleSpeedKmh:
		case ECirrovaPresentationSource::GameplayValue:
		case ECirrovaPresentationSource::ModuleAnimation:
		case ECirrovaPresentationSource::ModuleOutput:
		default:
			return false;
		}
	}

	bool IsBooleanSource(const ECirrovaPresentationSource Source)
	{
		return Source == ECirrovaPresentationSource::WheelInContact;
	}

	bool IsVectorSource(const ECirrovaPresentationSource Source)
	{
		return Source == ECirrovaPresentationSource::WheelContactPoint;
	}

	bool IsSourceCompatible(
		const ECirrovaPresentationSource Source,
		const ECirrovaPresentationTargetKind TargetKind,
		FString* OutReason
	)
	{
		if (OutReason) { OutReason->Reset(); }
		switch (TargetKind)
		{
		case ECirrovaPresentationTargetKind::SceneComponentTransform:
			if (IsWheelRoleSource(Source)
				|| Source == ECirrovaPresentationSource::GameplayValue
				|| Source == ECirrovaPresentationSource::ModuleAnimation
				|| Source == ECirrovaPresentationSource::ModuleOutput)
			{
				return true;
			}
			SetReason(OutReason, TEXT("场景组件变换需要车轮角色来源、玩法数值来源或模块动画来源"));
			return false;
		case ECirrovaPresentationTargetKind::SkeletalBoneTransform:
			if (Source == ECirrovaPresentationSource::WheelTravel
				|| Source == ECirrovaPresentationSource::WheelSteerAngle
				|| Source == ECirrovaPresentationSource::WheelSpinAngle
				|| Source == ECirrovaPresentationSource::ModuleAnimation
				|| Source == ECirrovaPresentationSource::ModuleOutput)
			{
				return true;
			}
			SetReason(OutReason, TEXT("骨骼变换需要车轮行程/转向/自转来源或模块动画来源"));
			return false;
		case ECirrovaPresentationTargetKind::SceneComponentVisibility:
			if (IsBooleanSource(Source) || Source == ECirrovaPresentationSource::ModuleOutput) { return true; }
			SetReason(OutReason, TEXT("场景组件可见性需要布尔来源（WheelInContact）"));
			return false;
		case ECirrovaPresentationTargetKind::AudioParameter:
			if (Source == ECirrovaPresentationSource::ModuleAnimation)
			{
				SetReason(OutReason, TEXT("模块动画来源仅支持变换类目标"));
				return false;
			}
			if (IsVectorSource(Source))
			{
				SetReason(OutReason, TEXT("音频参数需要标量来源，不接受车轮接触点向量"));
				return false;
			}
			if (IsWheelRoleSource(Source)
				|| Source == ECirrovaPresentationSource::EngineRPM
				|| Source == ECirrovaPresentationSource::VehicleSpeedKmh
				|| Source == ECirrovaPresentationSource::GameplayValue
				|| Source == ECirrovaPresentationSource::ModuleOutput)
			{
				return true;
			}
			SetReason(OutReason, TEXT("音频参数需要标量车轮来源、发动机转速、车速或玩法数值"));
			return false;
		case ECirrovaPresentationTargetKind::CustomTarget:
			if (Source == ECirrovaPresentationSource::ModuleAnimation)
			{
				SetReason(OutReason, TEXT("模块动画来源仅支持变换类目标"));
				return false;
			}
			return true;
		default:
			SetReason(OutReason, TEXT("未知表现目标类型"));
			return false;
		}
	}

	FString DescribeSource(const ECirrovaPresentationSource Source)
	{
		switch (Source)
		{
		case ECirrovaPresentationSource::WheelTravel:
			return TEXT("车轮行程");
		case ECirrovaPresentationSource::WheelSteerAngle:
			return TEXT("车轮转向角");
		case ECirrovaPresentationSource::WheelSpinAngle:
			return TEXT("车轮自转角");
		case ECirrovaPresentationSource::WheelInContact:
			return TEXT("车轮接地");
		case ECirrovaPresentationSource::WheelContactPoint:
			return TEXT("车轮接触点");
		case ECirrovaPresentationSource::WheelSlipRatio:
			return TEXT("轮胎滑移率");
		case ECirrovaPresentationSource::WheelOmega:
			return TEXT("车轮角速度");
		case ECirrovaPresentationSource::EngineRPM:
			return TEXT("发动机转速");
		case ECirrovaPresentationSource::VehicleSpeedKmh:
			return TEXT("车速");
		case ECirrovaPresentationSource::GameplayValue:
			return TEXT("玩法数值");
		case ECirrovaPresentationSource::ModuleAnimation:
			return TEXT("模块动画");
		case ECirrovaPresentationSource::ModuleOutput:
			return TEXT("模块输出");
		default:
			return TEXT("未知来源");
		}
	}

	FString DescribeTargetKind(const ECirrovaPresentationTargetKind TargetKind)
	{
		switch (TargetKind)
		{
		case ECirrovaPresentationTargetKind::SceneComponentTransform:
			return TEXT("场景组件变换");
		case ECirrovaPresentationTargetKind::SceneComponentVisibility:
			return TEXT("场景组件可见性");
		case ECirrovaPresentationTargetKind::AudioParameter:
			return TEXT("音频参数");
		case ECirrovaPresentationTargetKind::CustomTarget:
			return TEXT("自定义目标");
		case ECirrovaPresentationTargetKind::SkeletalBoneTransform:
			return TEXT("骨骼变换");
		default:
			return TEXT("未知目标类型");
		}
	}

	bool ComputeWheelPresentationTransform(
		const FCirrovaPresentationBinding& Binding,
		const FTransform& RestRelative,
		const FCirrovaPresentationWheelPoseInputs& Inputs,
		FTransform& OutLocalTransform
	)
	{
		if (!PresentationIsFiniteTransform(RestRelative)) { return false; }
		if (!FMath::IsFinite(Inputs.TravelM)
			|| !FMath::IsFinite(Inputs.SteerAngleDegrees)
			|| !FMath::IsFinite(Inputs.SpinAngleRad))
		{
			return false;
		}
		if (!PresentationIsFiniteVector(Inputs.SuspensionAxisLocal)
			|| !PresentationIsFiniteVector(Inputs.DefaultSpinAxisLocal))
		{
			return false;
		}
		if (!PresentationIsFiniteVector(Binding.AnimationOffset)
			|| !PresentationIsValidTransform(Binding.ComponentOffset))
		{
			return false;
		}

		// 轴近零时回退到默认轴；非有限输入在前面已拒绝。
		FVector SuspensionAxis = FVector::UpVector;
		if (Binding.bAnimateTravel)
		{
			SuspensionAxis = Inputs.SuspensionAxisLocal.IsNearlyZero()
				? FVector::UpVector
				: Inputs.SuspensionAxisLocal.GetSafeNormal();
			if (SuspensionAxis.IsNearlyZero()) { SuspensionAxis = FVector::UpVector; }
		}

		FVector SteerAxis = FVector(0.0f, 0.0f, 1.0f);
		if (Binding.bAnimateSteer)
		{
			if (!PresentationIsFiniteVector(Binding.SteerAxisLocal)) { return false; }
			SteerAxis = Binding.SteerAxisLocal.IsNearlyZero()
				? FVector(0.0f, 0.0f, 1.0f)
				: Binding.SteerAxisLocal.GetSafeNormal();
			if (SteerAxis.IsNearlyZero()) { SteerAxis = FVector(0.0f, 0.0f, 1.0f); }
		}

		FVector SpinAxis = FVector(0.0f, 1.0f, 0.0f);
		if (Binding.bAnimateSpin)
		{
			const FVector& RequestedSpinAxis = Binding.bUseCustomSpinAxis
				? Binding.SpinAxisLocal
				: Inputs.DefaultSpinAxisLocal;
			if (!PresentationIsFiniteVector(RequestedSpinAxis)) { return false; }
			if (!RequestedSpinAxis.IsNearlyZero())
			{
				SpinAxis = RequestedSpinAxis.GetSafeNormal();
			}
			else if (Binding.bUseCustomSpinAxis && !Inputs.DefaultSpinAxisLocal.IsNearlyZero())
			{
				SpinAxis = Inputs.DefaultSpinAxisLocal.GetSafeNormal();
			}
			if (SpinAxis.IsNearlyZero()) { SpinAxis = FVector(0.0f, 1.0f, 0.0f); }
		}

		const FTransform Base = RestRelative * Binding.ComponentOffset;
		if (!PresentationIsFiniteTransform(Base)) { return false; }

		FVector NewLocation = Base.GetTranslation() + Binding.AnimationOffset;
		FQuat NewRotation = Base.GetRotation();

		if (Binding.bAnimateTravel)
		{
			// TravelM 压缩为正，等价于旧动画中的 -DeltaLengthM。
			NewLocation += SuspensionAxis * (Inputs.TravelM * 100.0f);
		}
		if (Binding.bAnimateSteer)
		{
			NewRotation = NewRotation * FQuat(
				SteerAxis,
				FMath::DegreesToRadians(Inputs.SteerAngleDegrees)
			);
		}
		if (Binding.bAnimateSpin)
		{
			// 绑定反转与轮配置默认反转按异或决定最终方向。
			const bool bReverse = Inputs.bDefaultReverseSpin != Binding.bReverseSpin;
			const float SpinAngle = Inputs.SpinAngleRad * (bReverse ? -1.0f : 1.0f);
			NewRotation = NewRotation * FQuat(SpinAxis, SpinAngle);
		}

		NewRotation.Normalize();
		if (!PresentationIsFiniteQuat(NewRotation)
			|| NewRotation.SizeSquared() <= KINDA_SMALL_NUMBER)
		{
			return false;
		}
		if (!PresentationIsFiniteVector(NewLocation)) { return false; }

		const FTransform Result(NewRotation, NewLocation, Base.GetScale3D());
		if (!PresentationIsFiniteTransform(Result)) { return false; }
		OutLocalTransform = Result;
		return true;
	}
}
