#include "CirrovaWheelFrictionConstraints.h"

#include "Chaos/Evolution/SolverBody.h"
#include "Chaos/Island/IslandManager.h"

namespace
{
	Chaos::FSolverVec3 WheelFrictionToSolverVector(const Chaos::FVec3& Vector)
	{
		return Chaos::FSolverVec3(
			static_cast<Chaos::FSolverReal>(Vector.X),
			static_cast<Chaos::FSolverReal>(Vector.Y),
			static_cast<Chaos::FSolverReal>(Vector.Z)
		);
	}

	bool WheelFrictionIsFiniteVector(const Chaos::FSolverVec3& Vector)
	{
		return FMath::IsFinite(Vector.X)
			&& FMath::IsFinite(Vector.Y)
			&& FMath::IsFinite(Vector.Z);
	}

	bool WheelFrictionValidAxis(const Chaos::FSolverVec3& Axis)
	{
		return WheelFrictionIsFiniteVector(Axis)
			&& Axis.SizeSquared() > Chaos::FSolverReal(KINDA_SMALL_NUMBER);
	}

	/**
	 * 取得粒子在本组求解体容器中的实例。
	 *
	 * Chaos 的查找入口未从模块导出，插件无法直接链接；动态粒子把求解体索引保存在
	 * 粒子上，同组的悬挂约束先于本容器加入该粒子，因此可直接按索引取用。
	 */
	Chaos::FSolverBody* WheelFrictionResolveSolverBody(
		Chaos::FSolverBodyContainer& SolverBodyContainer,
		Chaos::FGeometryParticleHandle* Particle
	)
	{
		if (!Particle) { return nullptr; }

		const Chaos::FGenericParticleHandle Generic(Particle);
		const int32 Index = Generic->SolverBodyIndex();
		if (Index < 0 || Index >= SolverBodyContainer.Num()) { return nullptr; }
		if (SolverBodyContainer.GetParticle(Index) != Particle) { return nullptr; }
		return &SolverBodyContainer.GetSolverBody(Index);
	}

	/**
	 * 单轴冲量求解：把接触点沿轴的速度驱动到目标速度，冲量按累计值钳制。
	 *
	 * 目标速度来自本步约束设置，冲量界在 GatherInput 中按步长折算；累计值跨
	 * 速度迭代保留，保证多迭代下的收敛与不越界。AdditionalInverseMass 为轮端
	 * 自由度消元项 R²/J（1/kg），侧向约束传 0。
	 *
	 * 单刚体旧路径必须保持此函数的公式与浮点顺序不变。
	 */
	void WheelFrictionSolveAxis(
		Chaos::FSolverBody& Body,
		const Chaos::FSolverVec3& ContactPoint,
		const Chaos::FSolverVec3& Axis,
		Chaos::FSolverReal TargetSpeed,
		Chaos::FSolverReal MaxImpulse,
		Chaos::FSolverReal& Accumulated,
		Chaos::FSolverReal AdditionalInverseMass = Chaos::FSolverReal(0)
	)
	{
		if (!FMath::IsFinite(TargetSpeed)
			|| !FMath::IsFinite(MaxImpulse)
			|| MaxImpulse < Chaos::FSolverReal(0)
			|| !WheelFrictionIsFiniteVector(ContactPoint)
			|| !WheelFrictionValidAxis(Axis))
		{
			return;
		}
		if (!FMath::IsFinite(Accumulated)) { Accumulated = Chaos::FSolverReal(0); }

		const Chaos::FSolverVec3 Arm = ContactPoint - WheelFrictionToSolverVector(Body.CorrectedP());
		const Chaos::FSolverVec3 ArmCrossAxis = Chaos::FSolverVec3::CrossProduct(Arm, Axis);
		const Chaos::FSolverReal InverseMass =
			Body.InvM()
			+ Chaos::FSolverVec3::DotProduct(ArmCrossAxis, Body.InvI() * ArmCrossAxis)
			+ AdditionalInverseMass;
		if (!FMath::IsFinite(InverseMass)
			|| InverseMass <= Chaos::FSolverReal(KINDA_SMALL_NUMBER)) { return; }

		const Chaos::FSolverVec3 PointVelocity =
			Body.V() + Chaos::FSolverVec3::CrossProduct(Body.W(), Arm);
		const Chaos::FSolverReal CurrentSpeed = Chaos::FSolverVec3::DotProduct(PointVelocity, Axis);
		if (!FMath::IsFinite(CurrentSpeed)) { return; }

		const Chaos::FSolverReal Desired = Accumulated + (TargetSpeed - CurrentSpeed) / InverseMass;
		if (!FMath::IsFinite(Desired)) { return; }
		const Chaos::FSolverReal Clamped = FMath::Clamp(Desired, -MaxImpulse, MaxImpulse);
		const Chaos::FSolverReal Applied = Clamped - Accumulated;
		Accumulated = Clamped;
		if (Applied == Chaos::FSolverReal(0)) { return; }

		const Chaos::FSolverVec3 Impulse = Axis * Applied;
		Body.ApplyLinearVelocityDelta(Impulse * Body.InvM());
		Body.ApplyAngularVelocityDelta(Body.InvI() * Chaos::FSolverVec3::CrossProduct(Arm, Impulse));
	}

	/**
	 * 两体单轴冲量求解：作用点 P 同时连接底盘 A 与可选动态地面 B。
	 *
	 * 相对速度 = (v_A + ω_A×r_A) - (v_B + ω_B×r_B)；广义逆质量额外加入 B 的
	 * 平动与转动项；冲量增量对 A 施加 +Δλ·n（P 点），对 B 施加 -Δλ·n（P 点）。
	 * GroundVelocity 仍由调用方的 TargetSpeed 携带静态/运动学地面速度分量。
	 */
	void WheelFrictionSolveAxisTwoBody(
		Chaos::FSolverBody& BodyA,
		Chaos::FSolverBody& BodyB,
		const Chaos::FSolverVec3& ContactPoint,
		const Chaos::FSolverVec3& Axis,
		Chaos::FSolverReal TargetSpeed,
		Chaos::FSolverReal MaxImpulse,
		Chaos::FSolverReal& Accumulated,
		Chaos::FSolverReal AdditionalInverseMass = Chaos::FSolverReal(0)
	)
	{
		if (!FMath::IsFinite(TargetSpeed)
			|| !FMath::IsFinite(MaxImpulse)
			|| MaxImpulse < Chaos::FSolverReal(0)
			|| !WheelFrictionIsFiniteVector(ContactPoint)
			|| !WheelFrictionValidAxis(Axis))
		{
			return;
		}
		if (!FMath::IsFinite(Accumulated)) { Accumulated = Chaos::FSolverReal(0); }

		const Chaos::FSolverVec3 ArmA = ContactPoint - WheelFrictionToSolverVector(BodyA.CorrectedP());
		const Chaos::FSolverVec3 ArmB = ContactPoint - WheelFrictionToSolverVector(BodyB.CorrectedP());
		const Chaos::FSolverVec3 ArmCrossAxisA = Chaos::FSolverVec3::CrossProduct(ArmA, Axis);
		const Chaos::FSolverVec3 ArmCrossAxisB = Chaos::FSolverVec3::CrossProduct(ArmB, Axis);
		const Chaos::FSolverReal InverseMass =
			BodyA.InvM()
			+ Chaos::FSolverVec3::DotProduct(ArmCrossAxisA, BodyA.InvI() * ArmCrossAxisA)
			+ BodyB.InvM()
			+ Chaos::FSolverVec3::DotProduct(ArmCrossAxisB, BodyB.InvI() * ArmCrossAxisB)
			+ AdditionalInverseMass;
		if (!FMath::IsFinite(InverseMass)
			|| InverseMass <= Chaos::FSolverReal(KINDA_SMALL_NUMBER)) { return; }

		const Chaos::FSolverVec3 PointVelocityA =
			BodyA.V() + Chaos::FSolverVec3::CrossProduct(BodyA.W(), ArmA);
		const Chaos::FSolverVec3 PointVelocityB =
			BodyB.V() + Chaos::FSolverVec3::CrossProduct(BodyB.W(), ArmB);
		const Chaos::FSolverReal CurrentSpeed = Chaos::FSolverVec3::DotProduct(
			PointVelocityA - PointVelocityB,
			Axis
		);
		if (!FMath::IsFinite(CurrentSpeed)) { return; }

		const Chaos::FSolverReal Desired = Accumulated + (TargetSpeed - CurrentSpeed) / InverseMass;
		if (!FMath::IsFinite(Desired)) { return; }
		const Chaos::FSolverReal Clamped = FMath::Clamp(Desired, -MaxImpulse, MaxImpulse);
		const Chaos::FSolverReal Applied = Clamped - Accumulated;
		Accumulated = Clamped;
		if (Applied == Chaos::FSolverReal(0)) { return; }

		const Chaos::FSolverVec3 Impulse = Axis * Applied;
		BodyA.ApplyLinearVelocityDelta(Impulse * BodyA.InvM());
		BodyA.ApplyAngularVelocityDelta(
			BodyA.InvI() * Chaos::FSolverVec3::CrossProduct(ArmA, Impulse)
		);

		const Chaos::FSolverVec3 NegativeImpulse = -Impulse;
		BodyB.ApplyLinearVelocityDelta(NegativeImpulse * BodyB.InvM());
		BodyB.ApplyAngularVelocityDelta(
			BodyB.InvI() * Chaos::FSolverVec3::CrossProduct(ArmB, NegativeImpulse)
		);
	}

	/**
	 * 摩擦椭圆单轴可用冲量：另一轴冲量占用椭圆后，本轴剩余的半轴长度。
	 *
	 * 椭圆方程 `(x/LimitX)² + (y/LimitY)² = 1`；任一轴界非正时退化为单轴约束。
	 */
	Chaos::FSolverReal WheelFrictionEllipseAxisBound(
		const Chaos::FSolverReal AxisLimit,
		const Chaos::FSolverReal OtherLimit,
		const Chaos::FSolverReal OtherImpulse
	)
	{
		if (!FMath::IsFinite(AxisLimit) || AxisLimit <= Chaos::FSolverReal(0))
		{
			return Chaos::FSolverReal(0);
		}
		if (!FMath::IsFinite(OtherLimit) || OtherLimit <= Chaos::FSolverReal(0))
		{
			return AxisLimit;
		}
		if (!FMath::IsFinite(OtherImpulse)) { return AxisLimit; }

		const Chaos::FSolverReal Ratio = FMath::Clamp(
			FMath::Abs(OtherImpulse) / OtherLimit,
			Chaos::FSolverReal(0),
			Chaos::FSolverReal(1)
		);
		return AxisLimit * FMath::Sqrt(Chaos::FSolverReal(1) - Ratio * Ratio);
	}

	// 侧向 warm start 保留系数：上一步累计侧向冲量乘此系数预施加，
	// 降低横向 PGS 残差；纵向不做 warm start（避免保留发动机/制动力）。
	constexpr float WheelFrictionLateralWarmStartFactor = 0.5f;

	/** 解析接触点冲量对应的速度增量；任意中间量非有限时返回 false。 */
	bool WheelFrictionResolveImpulseAtPoint(
		Chaos::FSolverBody& Body,
		const Chaos::FSolverVec3& ContactPoint,
		const Chaos::FSolverVec3& ImpulseVector,
		Chaos::FSolverVec3& OutLinearDelta,
		Chaos::FSolverVec3& OutAngularDelta
	)
	{
		if (!WheelFrictionIsFiniteVector(ImpulseVector)) { return false; }
		const Chaos::FSolverVec3 Arm = ContactPoint - WheelFrictionToSolverVector(Body.CorrectedP());
		const Chaos::FSolverVec3 Torque = Chaos::FSolverVec3::CrossProduct(Arm, ImpulseVector);
		if (!WheelFrictionIsFiniteVector(Arm) || !WheelFrictionIsFiniteVector(Torque)) { return false; }
		OutLinearDelta = ImpulseVector * Body.InvM();
		OutAngularDelta = Body.InvI() * Torque;
		return WheelFrictionIsFiniteVector(OutLinearDelta) && WheelFrictionIsFiniteVector(OutAngularDelta);
	}

	/** 在接触点沿轴施加线性冲量（kg·cm/s）；输入非法或零冲量时不施加并返回 false。 */
	bool WheelFrictionApplyImpulseAtPoint(
		Chaos::FSolverBody& Body,
		const Chaos::FSolverVec3& ContactPoint,
		const Chaos::FSolverVec3& Axis,
		const Chaos::FSolverReal Impulse
	)
	{
		if (!FMath::IsFinite(Impulse) || Impulse == Chaos::FSolverReal(0)
			|| !WheelFrictionIsFiniteVector(ContactPoint) || !WheelFrictionValidAxis(Axis))
		{
			return false;
		}

		Chaos::FSolverVec3 LinearDelta;
		Chaos::FSolverVec3 AngularDelta;
		if (!WheelFrictionResolveImpulseAtPoint(Body, ContactPoint, Axis * Impulse, LinearDelta, AngularDelta))
		{
			return false;
		}
		Body.ApplyLinearVelocityDelta(LinearDelta);
		Body.ApplyAngularVelocityDelta(AngularDelta);
		return true;
	}

	/** 两体接触点施加冲量：A 受 +Impulse，B 受 -Impulse；B 为空时退化为单刚体。 */
	bool WheelFrictionApplyImpulseAtPointPair(
		Chaos::FSolverBody& BodyA,
		Chaos::FSolverBody* BodyB,
		const Chaos::FSolverVec3& ContactPoint,
		const Chaos::FSolverVec3& Axis,
		const Chaos::FSolverReal Impulse
	)
	{
		if (!BodyB || BodyB == &BodyA)
		{
			return WheelFrictionApplyImpulseAtPoint(BodyA, ContactPoint, Axis, Impulse);
		}
		if (!FMath::IsFinite(Impulse) || Impulse == Chaos::FSolverReal(0)
			|| !WheelFrictionIsFiniteVector(ContactPoint) || !WheelFrictionValidAxis(Axis))
		{
			return false;
		}
		Chaos::FSolverVec3 LinearDeltaA;
		Chaos::FSolverVec3 AngularDeltaA;
		Chaos::FSolverVec3 LinearDeltaB;
		Chaos::FSolverVec3 AngularDeltaB;
		if (!WheelFrictionResolveImpulseAtPoint(BodyA, ContactPoint, Axis * Impulse, LinearDeltaA, AngularDeltaA)
			|| !WheelFrictionResolveImpulseAtPoint(*BodyB, ContactPoint, Axis * -Impulse, LinearDeltaB, AngularDeltaB))
		{
			return false;
		}
		BodyA.ApplyLinearVelocityDelta(LinearDeltaA);
		BodyA.ApplyAngularVelocityDelta(AngularDeltaA);
		BodyB->ApplyLinearVelocityDelta(LinearDeltaB);
		BodyB->ApplyAngularVelocityDelta(AngularDeltaB);
		return true;
	}

	// 组比例清洗：非有限或过小（<= KINDA_SMALL_NUMBER）回退 1（普通轮）。
	float WheelFrictionSanitizeGroupRatio(const float Ratio)
	{
		return FMath::IsFinite(Ratio) && Ratio > KINDA_SMALL_NUMBER ? Ratio : 1.0f;
	}

	float WheelFrictionSanitizeImpulseBound(const float Value)
	{
		return FMath::IsFinite(Value) ? FMath::Max(Value, 0.0f) : 0.0f;
	}

	float WheelFrictionSaturatingAdd(const float A, const float B)
	{
		if (!FMath::IsFinite(B)) { return FMath::IsFinite(A) ? A : 0.0f; }
		if (!FMath::IsFinite(A)) { return B; }
		const float Sum = A + B;
		if (FMath::IsFinite(Sum)) { return Sum; }
		return B > 0.0f ? TNumericLimits<float>::Max() : -TNumericLimits<float>::Max();
	}

	bool WheelFrictionIsParticleUsable(Chaos::FGeometryParticleHandle* Particle)
	{
		if (!Particle) { return false; }
		const Chaos::FGenericParticleHandle Generic(Particle);
		return Generic->Handle() != nullptr && !Generic->Disabled();
	}

	bool WheelFrictionContainsConstraintIndex(const TArrayView<int32>& ConstraintIndices, const int32 ConstraintIndex)
	{
		for (const int32 Candidate : ConstraintIndices)
		{
			if (Candidate == ConstraintIndex) { return true; }
		}
		return false;
	}

	bool WheelFrictionValidatePersistentSlot(const FCirrovaWheelFrictionPersistentSlot& Slot)
	{
		if (Slot.SlotOrdinal < 0) { return false; }
		const int32 ValidMask = static_cast<int32>(ECirrovaWheelFrictionPersistentGroupFlags::ValidMask);
		if ((Slot.GroupFlags & ~ValidMask) != 0) { return false; }
		if (Slot.GroupKey < 0 && Slot.GroupFlags != 0) { return false; }

		const float FiniteValues[] = {
			Slot.AccumulatedLongitudinal,
			Slot.AccumulatedLateral,
			Slot.AccumulatedTireAngularImpulse,
			Slot.AccumulatedBrakeAngularImpulse,
			Slot.WarmStartLateralImpulse,
			Slot.LastAccumulatedLongitudinal,
			Slot.LastAccumulatedLateral,
			Slot.LastMaxLongitudinalImpulse,
			Slot.LastMaxLateralImpulse,
			Slot.LocalOmega,
			Slot.WheelInverseMass,
			Slot.MaxLongitudinalImpulse,
			Slot.MaxLateralImpulse,
			Slot.MaxBrakeAngularImpulse,
			Slot.GroupOmega,
			Slot.GroupInertiaKgCm2,
			Slot.GroupAccumulatedBrakeAngularImpulse,
			Slot.GroupMaxBrakeAngularImpulse,
			Slot.GroupStepAngularImpulseKgCm2s,
		};
		for (const float Value : FiniteValues)
		{
			if (!FMath::IsFinite(Value)) { return false; }
		}

		if (Slot.WheelInverseMass < 0.0f) { return false; }
		if (Slot.MaxLongitudinalImpulse < 0.0f
			|| Slot.MaxLateralImpulse < 0.0f
			|| Slot.MaxBrakeAngularImpulse < 0.0f
			|| Slot.LastMaxLongitudinalImpulse < 0.0f
			|| Slot.LastMaxLateralImpulse < 0.0f
			|| Slot.GroupInertiaKgCm2 < 0.0f
			|| Slot.GroupMaxBrakeAngularImpulse < 0.0f)
		{
			return false;
		}
		return true;
	}
}

const Chaos::FConstraintHandleTypeID& FCirrovaWheelFrictionConstraintHandle::StaticType()
{
	static const Chaos::FConstraintHandleTypeID STypeID(
		TEXT("FCirrovaWheelFrictionConstraintHandle"),
		&Chaos::FIndexedConstraintHandle::StaticType()
	);
	return STypeID;
}

Chaos::TVec2<Chaos::FGeometryParticleHandle*> FCirrovaWheelFrictionConstraintHandle::
	GetConstrainedParticles() const
{
	return ConcreteContainer()->GetConstrainedParticles(GetConstraintIndex());
}

FCirrovaWheelFrictionConstraints::FCirrovaWheelFrictionConstraints()
	: Base(FCirrovaWheelFrictionConstraintHandle::StaticType())
{
}

FCirrovaWheelFrictionConstraints::~FCirrovaWheelFrictionConstraints()
{
	for (int32 Index = 0; Index < Handles.Num(); ++Index)
	{
		FConstraintContainerHandle* Handle = Handles[Index];
		if (!Handle) { continue; }

		// 容器通常先于求解器销毁：摘除残留图边，避免句柄析构校验失败。
		if (Handle->IsInConstraintGraph() && IslandManager) { IslandManager->RemoveConstraint(Handle); }
		if (Slots.IsValidIndex(Index))
		{
			FSlot& Slot = Slots[Index];
			if (Slot.Particle) { Slot.Particle->RemoveConstraintHandle(Handle); }
			if (Slot.RegisteredGroundParticle
				&& Slot.RegisteredGroundParticle != Slot.Particle)
			{
				Slot.RegisteredGroundParticle->RemoveConstraintHandle(Handle);
			}
		}
		HandleAllocator.FreeHandle(Handle);
	}
}

void FCirrovaWheelFrictionConstraints::SetIslandManager(
	Chaos::Private::FPBDIslandManager* InIslandManager
)
{
	IslandManager = InIslandManager;
}

int32 FCirrovaWheelFrictionConstraints::AcquireConstraint(
	Chaos::FGeometryParticleHandle* Particle,
	int32 OwnerId
)
{
	int32 Index = INDEX_NONE;
	for (int32 Candidate = 0; Candidate < Slots.Num(); ++Candidate)
	{
		if (!Slots[Candidate].bBound)
		{
			Index = Candidate;
			break;
		}
	}
	if (Index == INDEX_NONE)
	{
		Index = Slots.AddDefaulted();
		Handles.Add(HandleAllocator.AllocHandle(this, Index));
	}

	FSlot& Slot = Slots[Index];
	Slot.Settings = FCirrovaWheelFrictionSettings();
	ResetFrameOutput(Slot);
	Slot.Particle = Particle;
	Slot.RegisteredGroundParticle = nullptr;
	Slot.SolverBody = nullptr;
	Slot.SolverBodyB = nullptr;
	Slot.GroupIndex = INDEX_NONE;
	Slot.OwnerId = OwnerId;
	Slot.LastSeenFrame = FrameCounter;
	Slot.bBound = true;
	Slot.bHandleEnabled = true;
	Slot.bParticleEnabled = WheelFrictionIsParticleUsable(Particle);
	Slot.bGraphDirty = true;
	bGroupsDirty = true;

	if (Particle && Handles.IsValidIndex(Index)) { Particle->AddConstraintHandle(Handles[Index]); }
	return Index;
}

bool FCirrovaWheelFrictionConstraints::IsBoundToOwner(int32 ConstraintIndex, int32 OwnerId) const
{
	return Slots.IsValidIndex(ConstraintIndex)
		&& Slots[ConstraintIndex].bBound
		&& Slots[ConstraintIndex].OwnerId == OwnerId;
}

bool FCirrovaWheelFrictionConstraints::IsBoundToParticle(
	int32 ConstraintIndex,
	const Chaos::FGeometryParticleHandle* Particle
) const
{
	return Slots.IsValidIndex(ConstraintIndex)
		&& Slots[ConstraintIndex].bBound
		&& Slots[ConstraintIndex].Particle == Particle
		&& Particle != nullptr;
}

int32 FCirrovaWheelFrictionConstraints::NumActiveConstraints() const
{
	int32 Count = 0;
	for (const FSlot& Slot : Slots) { if (Slot.bBound) { ++Count; } }
	return Count;
}

float FCirrovaWheelFrictionConstraints::GetWheelInverseMass(const int32 ConstraintIndex) const
{
	return IsConstraintEnabled(ConstraintIndex) ? Slots[ConstraintIndex].WheelInverseMass : 0.0f;
}

float FCirrovaWheelFrictionConstraints::GetWheelAngularVelocity(const int32 ConstraintIndex) const
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return 0.0f; }

	const FSlot& Slot = Slots[ConstraintIndex];
	if (Slot.Settings.GroupKey < 0) { return Slot.LocalOmega; }

	if (const FGroupState* Group = FindGroupForSlot(ConstraintIndex))
	{
		if (Group->bInitialized)
		{
			const float Ratio = WheelFrictionSanitizeGroupRatio(Slot.Settings.GroupRatio);
			const float Omega = Ratio * Group->Omega;
			return FMath::IsFinite(Omega) ? Omega : 0.0f;
		}
	}
	return Slot.LocalOmega;
}

float FCirrovaWheelFrictionConstraints::GetGroupOmegaRad(const int32 ConstraintIndex) const
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return 0.0f; }

	const FSlot& Slot = Slots[ConstraintIndex];
	if (Slot.Settings.GroupKey >= 0)
	{
		if (const FGroupState* Group = FindGroupForSlot(ConstraintIndex))
		{
			return FMath::IsFinite(Group->Omega) ? Group->Omega : 0.0f;
		}
	}
	return Slot.LocalOmega;
}

bool FCirrovaWheelFrictionConstraints::IsWheelLocked(const int32 ConstraintIndex) const
{
	if (!Slots.IsValidIndex(ConstraintIndex) || !IsConstraintEnabled(ConstraintIndex)) { return false; }

	const FSlot& Slot = Slots[ConstraintIndex];

	if (Slot.Settings.GroupKey >= 0)
	{
		const FGroupState* Group = FindGroupForSlot(ConstraintIndex);
		return Group
			&& Group->MaxBrakeAngularImpulse > 0.0f
			&& FMath::Abs(Group->Omega) < 0.5f;
	}

	return Slot.MaxBrakeAngularImpulse > 0.0f
		&& FMath::Abs(Slot.LocalOmega) < 0.5f;
}

void FCirrovaWheelFrictionConstraints::ReleaseConstraint(int32 ConstraintIndex)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	if (Slot.RegisteredGroundParticle
		&& Slot.RegisteredGroundParticle != Slot.Particle
		&& Handles.IsValidIndex(ConstraintIndex))
	{
		Slot.RegisteredGroundParticle->RemoveConstraintHandle(Handles[ConstraintIndex]);
	}
	if (Slot.Particle && Handles.IsValidIndex(ConstraintIndex))
	{
		Slot.Particle->RemoveConstraintHandle(Handles[ConstraintIndex]);
	}

	Slot.Settings = FCirrovaWheelFrictionSettings();
	ResetFrameOutput(Slot);
	Slot.Particle = nullptr;
	Slot.RegisteredGroundParticle = nullptr;
	Slot.SolverBody = nullptr;
	Slot.SolverBodyB = nullptr;
	Slot.GroupIndex = INDEX_NONE;
	Slot.OwnerId = INDEX_NONE;
	Slot.LastSeenFrame = -1;
	Slot.bBound = false;
	Slot.bHandleEnabled = false;
	Slot.bParticleEnabled = false;
	Slot.bGraphDirty = true;
	bGroupsDirty = true;

	// 图边由下一次 AddConstraintsToGraph 依据 IsConstraintEnabled 移除。
}

void FCirrovaWheelFrictionConstraints::BeginFrame()
{
	++FrameCounter;
}

void FCirrovaWheelFrictionConstraints::MarkOwnerActive(int32 OwnerId)
{
	for (FSlot& Slot : Slots)
	{
		if (Slot.bBound && Slot.OwnerId == OwnerId) { Slot.LastSeenFrame = FrameCounter; }
	}
}

void FCirrovaWheelFrictionConstraints::EndFrame()
{
	for (int32 Index = 0; Index < Slots.Num(); ++Index)
	{
		const FSlot& Slot = Slots[Index];
		if (Slot.bBound && Slot.LastSeenFrame != FrameCounter) { ReleaseConstraint(Index); }
	}
}

void FCirrovaWheelFrictionConstraints::DetachFromSolver()
{
	// 调用方保证求解器已停止步进；此时摘除图边不会与建图/求解并发。
	for (int32 Index = 0; Index < Handles.Num(); ++Index)
	{
		FConstraintContainerHandle* Handle = Handles[Index];
		if (Handle && Handle->IsInConstraintGraph() && IslandManager)
		{
			IslandManager->RemoveConstraint(Handle);
		}

		if (Slots.IsValidIndex(Index))
		{
			FSlot& Slot = Slots[Index];
			if (Slot.Particle && Handle) { Slot.Particle->RemoveConstraintHandle(Handle); }
			if (Slot.RegisteredGroundParticle
				&& Slot.RegisteredGroundParticle != Slot.Particle
				&& Handle)
			{
				Slot.RegisteredGroundParticle->RemoveConstraintHandle(Handle);
			}
			Slot.Particle = nullptr;
			Slot.RegisteredGroundParticle = nullptr;
			Slot.SolverBody = nullptr;
			Slot.SolverBodyB = nullptr;
			Slot.GroupIndex = INDEX_NONE;
			Slot.Settings = FCirrovaWheelFrictionSettings();
			Slot.bBound = false;
			Slot.bHandleEnabled = false;
			Slot.bParticleEnabled = false;
			Slot.OwnerId = INDEX_NONE;
			Slot.bGraphDirty = false;
			ResetFrameOutput(Slot);
		}
	}

	Groups.Reset();
	bGroupsDirty = false;
	IslandManager = nullptr;
}

void FCirrovaWheelFrictionConstraints::ResetConstraints()
{
	// 求解器关闭流程会先清空图与粒子约束列表，此处只清理容器状态，不再访问粒子。
	for (FSlot& Slot : Slots)
	{
		Slot.Settings = FCirrovaWheelFrictionSettings();
		Slot.Particle = nullptr;
		Slot.RegisteredGroundParticle = nullptr;
		Slot.SolverBody = nullptr;
		Slot.SolverBodyB = nullptr;
		Slot.GroupIndex = INDEX_NONE;
		Slot.OwnerId = INDEX_NONE;
		Slot.LastSeenFrame = -1;
		Slot.bBound = false;
		Slot.bHandleEnabled = false;
		Slot.bParticleEnabled = false;
		Slot.bGraphDirty = false;
		ResetFrameOutput(Slot);
	}
	Groups.Reset();
	bGroupsDirty = true;
}

void FCirrovaWheelFrictionConstraints::UnprepareTick()
{
	for (FSlot& Slot : Slots)
	{
		Slot.SolverBody = nullptr;
		Slot.SolverBodyB = nullptr;
	}
}

void FCirrovaWheelFrictionConstraints::SetSettings(
	int32 ConstraintIndex,
	const FCirrovaWheelFrictionSettings& Settings
)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	const bool bHasParticle = WheelFrictionIsParticleUsable(Slot.Particle);
	const bool bWasEnabled = IsConstraintEnabled(ConstraintIndex);
	const int32 OldGroupKey = Slot.Settings.GroupKey;

	// 清洗第二粒子：禁止自约束、已销毁/禁用粒子。
	Chaos::FGeometryParticleHandle* NewGround = Settings.GroundParticle;
	if (NewGround)
	{
		const Chaos::FGenericParticleHandle Ground(NewGround);
		if (!Slot.bBound
			|| NewGround == Slot.Particle
			|| Ground->Handle() == nullptr
			|| Ground->Disabled())
		{
			NewGround = nullptr;
		}
	}

	Slot.Settings = Settings;
	Slot.Settings.GroundParticle = NewGround;
	Slot.Settings.bEnabled = Settings.bEnabled;
	Slot.bParticleEnabled = bHasParticle;
	const bool bEnabledChanged = IsConstraintEnabled(ConstraintIndex) != bWasEnabled;
	if (bEnabledChanged) { Slot.bGraphDirty = true; }

	if (Slot.RegisteredGroundParticle != NewGround)
	{
		// 地面粒子身份变化：迁移约束句柄注册并标记图边重建。
		if (Slot.RegisteredGroundParticle
			&& Slot.RegisteredGroundParticle != Slot.Particle
			&& Handles.IsValidIndex(ConstraintIndex))
		{
			Slot.RegisteredGroundParticle->RemoveConstraintHandle(Handles[ConstraintIndex]);
		}
		if (NewGround && Handles.IsValidIndex(ConstraintIndex))
		{
			NewGround->AddConstraintHandle(Handles[ConstraintIndex]);
		}
		Slot.RegisteredGroundParticle = NewGround;
		Slot.SolverBodyB = nullptr;
		Slot.bGraphDirty = true;

		// 地面变化后旧接触的 warm start 与滑动门控不再适用。
		Slot.WarmStartLateralImpulse = 0.0f;
		Slot.LastAccumulatedLongitudinal = 0.0f;
		Slot.LastAccumulatedLateral = 0.0f;
		Slot.LastMaxLongitudinalImpulse = 0.0f;
		Slot.LastMaxLateralImpulse = 0.0f;
	}

	if (Slot.Settings.GroupKey != OldGroupKey)
	{
		Slot.GroupIndex = INDEX_NONE;
		bGroupsDirty = true;
	}
	if (Slot.Settings.GroupKey >= 0 && bEnabledChanged) { bGroupsDirty = true; }

	if (!IsConstraintEnabled(ConstraintIndex))
	{
		// 接触中断：清除 warm start、滑动门控与位置锚点，避免恢复时用过期的冲量。
		Slot.WarmStartLateralImpulse = 0.0f;
		Slot.LastAccumulatedLongitudinal = 0.0f;
		Slot.LastAccumulatedLateral = 0.0f;
		Slot.LastMaxLongitudinalImpulse = 0.0f;
		Slot.LastMaxLateralImpulse = 0.0f;
		ResetFrameOutput(Slot);
	}
}

	float FCirrovaWheelFrictionConstraints::ComputeWarmStartLateralImpulse(
		const float WarmStartLateralImpulse,
		const float MaxLateralImpulse
	)
	{
		if (!FMath::IsFinite(WarmStartLateralImpulse)
			|| !FMath::IsFinite(MaxLateralImpulse)
			|| !(MaxLateralImpulse > 0.0f))
		{
			return 0.0f;
		}
		const float WarmStart = FMath::Clamp(
			WarmStartLateralImpulse * WheelFrictionLateralWarmStartFactor,
			-MaxLateralImpulse,
			MaxLateralImpulse
		);
		return FMath::IsFinite(WarmStart) ? WarmStart : 0.0f;
	}

	void FCirrovaWheelFrictionConstraints::CapturePersistentState(
		int32 MaxSlots,
		TArray<FCirrovaWheelFrictionPersistentSlot>& OutSlots
	) const
	{
		OutSlots.Reset();
		const int32 Limit = FMath::Clamp(MaxSlots, 0, FCirrovaWheelFrictionPersistentState::MaxPersistentSlots);
		if (Limit == 0) { return; }

		for (int32 Index = 0; Index < Slots.Num() && OutSlots.Num() < Limit; ++Index)
		{
			const FSlot& Slot = Slots[Index];
			if (!Slot.bBound) { continue; }

			FCirrovaWheelFrictionPersistentSlot Out;
			Out.OwnerId = Slot.OwnerId;
			Out.GroupKey = Slot.Settings.GroupKey;
			int32 Ordinal = 0;
			for (int32 Prev = 0; Prev < Index; ++Prev)
			{
				const FSlot& Other = Slots[Prev];
				if (Other.bBound
					&& Other.OwnerId == Slot.OwnerId
					&& Other.Settings.GroupKey == Slot.Settings.GroupKey)
				{
					++Ordinal;
				}
			}
			Out.SlotOrdinal = Ordinal;

			Out.AccumulatedLongitudinal = Slot.AccumulatedLongitudinal;
			Out.AccumulatedLateral = Slot.AccumulatedLateral;
			Out.AccumulatedTireAngularImpulse = Slot.AccumulatedTireAngularImpulse;
			Out.AccumulatedBrakeAngularImpulse = Slot.AccumulatedBrakeAngularImpulse;
			Out.WarmStartLateralImpulse = Slot.WarmStartLateralImpulse;
			Out.LastAccumulatedLongitudinal = Slot.LastAccumulatedLongitudinal;
			Out.LastAccumulatedLateral = Slot.LastAccumulatedLateral;
			Out.LastMaxLongitudinalImpulse = Slot.LastMaxLongitudinalImpulse;
			Out.LastMaxLateralImpulse = Slot.LastMaxLateralImpulse;
			Out.LocalOmega = Slot.LocalOmega;
			Out.WheelInverseMass = Slot.WheelInverseMass;
			Out.MaxLongitudinalImpulse = Slot.MaxLongitudinalImpulse;
			Out.MaxLateralImpulse = Slot.MaxLateralImpulse;
			Out.MaxBrakeAngularImpulse = Slot.MaxBrakeAngularImpulse;

			if (!bGroupsDirty)
			{
				if (const FGroupState* Group = FindGroupForSlot(Index))
				{
					Out.GroupOmega = Group->Omega;
					Out.GroupInertiaKgCm2 = Group->InertiaKgCm2;
					Out.GroupAccumulatedBrakeAngularImpulse = Group->AccumulatedBrakeAngularImpulse;
					Out.GroupMaxBrakeAngularImpulse = Group->MaxBrakeAngularImpulse;
					Out.GroupStepAngularImpulseKgCm2s = Group->StepGroupAngularImpulseKgCm2s;
					int32 GroupFlags = static_cast<int32>(ECirrovaWheelFrictionPersistentGroupFlags::None);
					if (Group->bHeld) { GroupFlags |= static_cast<int32>(ECirrovaWheelFrictionPersistentGroupFlags::Held); }
					if (Group->bInitialized) { GroupFlags |= static_cast<int32>(ECirrovaWheelFrictionPersistentGroupFlags::Initialized); }
					Out.GroupFlags = GroupFlags;
				}
			}
			OutSlots.Add(Out);
		}
	}

	bool FCirrovaWheelFrictionConstraints::RestorePersistentState(
		const TArray<FCirrovaWheelFrictionPersistentSlot>& InSlots
	)
	{
		if (InSlots.Num() > FCirrovaWheelFrictionPersistentState::MaxPersistentSlots) { return false; }
		for (const FCirrovaWheelFrictionPersistentSlot& InSlot : InSlots)
		{
			if (!WheelFrictionValidatePersistentSlot(InSlot)) { return false; }
		}
		if (InSlots.Num() == 0) { return true; }

		// 活动槽位按容器索引升序建立 (OwnerId, GroupKey, Ordinal) 描述表；不写入任何状态。
		struct FActivePersistentSlot
		{
			int32 SlotIndex = INDEX_NONE;
			int32 OwnerId = INDEX_NONE;
			int32 GroupKey = -1;
			int32 Ordinal = 0;
		};
		TArray<FActivePersistentSlot> ActiveSlots;
		for (int32 Index = 0; Index < Slots.Num(); ++Index)
		{
			const FSlot& Slot = Slots[Index];
			if (!Slot.bBound) { continue; }
			FActivePersistentSlot Active;
			Active.SlotIndex = Index;
			Active.OwnerId = Slot.OwnerId;
			Active.GroupKey = Slot.Settings.GroupKey;
			for (const FActivePersistentSlot& Other : ActiveSlots)
			{
				if (Other.OwnerId == Active.OwnerId && Other.GroupKey == Active.GroupKey) { ++Active.Ordinal; }
			}
			ActiveSlots.Add(Active);
		}

		TArray<int32> MatchedSlotIndices;
		MatchedSlotIndices.Init(INDEX_NONE, InSlots.Num());
		TArray<bool> UsedActive;
		UsedActive.Init(false, ActiveSlots.Num());
		for (int32 InIndex = 0; InIndex < InSlots.Num(); ++InIndex)
		{
			const FCirrovaWheelFrictionPersistentSlot& InSlot = InSlots[InIndex];
			int32 FoundActive = INDEX_NONE;
			for (int32 ActiveIndex = 0; ActiveIndex < ActiveSlots.Num(); ++ActiveIndex)
			{
				if (UsedActive[ActiveIndex]) { continue; }
				const FActivePersistentSlot& Active = ActiveSlots[ActiveIndex];
				if (Active.OwnerId == InSlot.OwnerId
					&& Active.GroupKey == InSlot.GroupKey
					&& Active.Ordinal == InSlot.SlotOrdinal)
				{
					FoundActive = ActiveIndex;
					break;
				}
			}
			if (FoundActive == INDEX_NONE) { return false; }
			UsedActive[FoundActive] = true;
			MatchedSlotIndices[InIndex] = ActiveSlots[FoundActive].SlotIndex;
		}

		// 全部校验通过后才写入。
		EnsureGroupsBuilt();
		for (int32 InIndex = 0; InIndex < InSlots.Num(); ++InIndex)
		{
			const FCirrovaWheelFrictionPersistentSlot& InSlot = InSlots[InIndex];
			const int32 SlotIndex = MatchedSlotIndices[InIndex];
			if (!Slots.IsValidIndex(SlotIndex)) { return false; }
			FSlot& Slot = Slots[SlotIndex];
			Slot.AccumulatedLongitudinal = InSlot.AccumulatedLongitudinal;
			Slot.AccumulatedLateral = InSlot.AccumulatedLateral;
			Slot.AccumulatedTireAngularImpulse = InSlot.AccumulatedTireAngularImpulse;
			Slot.AccumulatedBrakeAngularImpulse = InSlot.AccumulatedBrakeAngularImpulse;
			Slot.WarmStartLateralImpulse = InSlot.WarmStartLateralImpulse;
			Slot.LastAccumulatedLongitudinal = InSlot.LastAccumulatedLongitudinal;
			Slot.LastAccumulatedLateral = InSlot.LastAccumulatedLateral;
			Slot.LastMaxLongitudinalImpulse = InSlot.LastMaxLongitudinalImpulse;
			Slot.LastMaxLateralImpulse = InSlot.LastMaxLateralImpulse;
			Slot.LocalOmega = InSlot.LocalOmega;
			Slot.WheelInverseMass = InSlot.WheelInverseMass;
			Slot.MaxLongitudinalImpulse = InSlot.MaxLongitudinalImpulse;
			Slot.MaxLateralImpulse = InSlot.MaxLateralImpulse;
			Slot.MaxBrakeAngularImpulse = InSlot.MaxBrakeAngularImpulse;
		}

		// 共享组状态每组只应用一次：取该组 SlotOrdinal 最小的捕获槽位，避免顺序依赖。
		for (int32 InIndex = 0; InIndex < InSlots.Num(); ++InIndex)
		{
			const FCirrovaWheelFrictionPersistentSlot& InSlot = InSlots[InIndex];
			if (InSlot.GroupKey < 0) { continue; }

			int32 Representative = InIndex;
			for (int32 Other = 0; Other < InSlots.Num(); ++Other)
			{
				const FCirrovaWheelFrictionPersistentSlot& Candidate = InSlots[Other];
				if (Candidate.OwnerId != InSlot.OwnerId || Candidate.GroupKey != InSlot.GroupKey) { continue; }
				if (Candidate.SlotOrdinal < InSlots[Representative].SlotOrdinal)
				{
					Representative = Other;
				}
			}
			if (Representative != InIndex) { continue; }

			const int32 SlotIndex = MatchedSlotIndices[InIndex];
			if (!Slots.IsValidIndex(SlotIndex)) { continue; }
			const FSlot& Slot = Slots[SlotIndex];
			FGroupState* Group = nullptr;
			if (Groups.IsValidIndex(Slot.GroupIndex)
				&& Groups[Slot.GroupIndex].OwnerId == InSlot.OwnerId
				&& Groups[Slot.GroupIndex].GroupKey == InSlot.GroupKey)
			{
				Group = &Groups[Slot.GroupIndex];
			}
			if (!Group)
			{
				for (FGroupState& Candidate : Groups)
				{
					if (Candidate.OwnerId == InSlot.OwnerId && Candidate.GroupKey == InSlot.GroupKey)
					{
						Group = &Candidate;
						break;
					}
				}
			}
			if (!Group) { continue; }

			const FCirrovaWheelFrictionPersistentSlot& Source = InSlots[Representative];
			Group->Omega = Source.GroupOmega;
			Group->InertiaKgCm2 = Source.GroupInertiaKgCm2;
			Group->AccumulatedBrakeAngularImpulse = Source.GroupAccumulatedBrakeAngularImpulse;
			Group->MaxBrakeAngularImpulse = Source.GroupMaxBrakeAngularImpulse;
			Group->StepGroupAngularImpulseKgCm2s = Source.GroupStepAngularImpulseKgCm2s;
			Group->bHeld = (Source.GroupFlags & static_cast<int32>(ECirrovaWheelFrictionPersistentGroupFlags::Held)) != 0;
			Group->bInitialized =
				(Source.GroupFlags & static_cast<int32>(ECirrovaWheelFrictionPersistentGroupFlags::Initialized)) != 0;

			int32 BrakeOwnerSlot = INDEX_NONE;
			for (int32 Pass = 0; Pass < 2 && BrakeOwnerSlot == INDEX_NONE; ++Pass)
			{
				for (int32 MemberIndex = 0; MemberIndex < Slots.Num(); ++MemberIndex)
				{
					const FSlot& Member = Slots[MemberIndex];
					if (!Member.bBound
						|| Member.OwnerId != Source.OwnerId
						|| Member.Settings.GroupKey != Source.GroupKey
						|| !Member.Settings.bGroupOwnsBrake)
					{
						continue;
					}
					if (Pass == 0 && !Member.Settings.bEnabled) { continue; }
					BrakeOwnerSlot = MemberIndex;
					break;
				}
			}
			Group->BrakeOwnerSlot = BrakeOwnerSlot;
		}
		return true;
	}

	bool FCirrovaWheelFrictionConstraints::SetGroundParticle(
		int32 ConstraintIndex,
		Chaos::FGeometryParticleHandle* Particle
	)
	{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return false; }

	FSlot& Slot = Slots[ConstraintIndex];
	Chaos::FGeometryParticleHandle* OldNormalized = Slot.Settings.GroundParticle;
	if (OldNormalized
		&& (OldNormalized == Slot.Particle || !WheelFrictionIsParticleUsable(OldNormalized)))
	{
		OldNormalized = nullptr;
	}
	if (OldNormalized == Particle && Slot.Settings.GroundParticle == Particle) { return true; }

	FCirrovaWheelFrictionSettings Updated = Slot.Settings;
	Updated.GroundParticle = Particle;
	SetSettings(ConstraintIndex, Updated);
	return true;
}

FCirrovaWheelFrictionResults FCirrovaWheelFrictionConstraints::ConsumeFrameResults(
	int32 ConstraintIndex
)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return FCirrovaWheelFrictionResults(); }

	FSlot& Slot = Slots[ConstraintIndex];
	const FCirrovaWheelFrictionResults Results = Slot.FrameResults;
	Slot.FrameResults = FCirrovaWheelFrictionResults();
	return Results;
}

const FCirrovaWheelFrictionResults* FCirrovaWheelFrictionConstraints::PeekFrameResults(
	int32 ConstraintIndex
) const
{
	return Slots.IsValidIndex(ConstraintIndex) ? &Slots[ConstraintIndex].FrameResults : nullptr;
}

void FCirrovaWheelFrictionConstraints::ResetFrameOutput(FSlot& Slot)
{
	Slot.FrameResults = FCirrovaWheelFrictionResults();
	Slot.MaxLongitudinalImpulse = 0.0f;
	Slot.MaxLateralImpulse = 0.0f;
	Slot.AccumulatedLongitudinal = 0.0f;
	Slot.AccumulatedLateral = 0.0f;
	Slot.AccumulatedTireAngularImpulse = 0.0f;
	Slot.AccumulatedBrakeAngularImpulse = 0.0f;
	Slot.MaxBrakeAngularImpulse = 0.0f;
	Slot.LocalOmega = 0.0f;
	Slot.WheelInverseMass = 0.0f;
	Slot.WarmStartLateralImpulse = 0.0f;
	Slot.LastAccumulatedLongitudinal = 0.0f;
	Slot.LastAccumulatedLateral = 0.0f;
	Slot.LastMaxLongitudinalImpulse = 0.0f;
	Slot.LastMaxLateralImpulse = 0.0f;
	Slot.bGatheredThisTick = false;
}

void FCirrovaWheelFrictionConstraints::SetConstraintEnabled(int32 ConstraintIndex, bool bEnabled)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	const bool bWasEnabled = IsConstraintEnabled(ConstraintIndex);
	Slot.bHandleEnabled = bEnabled;
	const bool bNowEnabled = IsConstraintEnabled(ConstraintIndex);
	if (!bNowEnabled)
	{
		Slot.SolverBody = nullptr;
		Slot.SolverBodyB = nullptr;
		ResetFrameOutput(Slot);
	}
	if (Slot.Settings.GroupKey >= 0 && bNowEnabled != bWasEnabled)
	{
		// 组槽位启用状态变化：重建组映射并清理残留组状态。
		Slot.GroupIndex = INDEX_NONE;
		bGroupsDirty = true;
	}
	Slot.bGraphDirty = true;
}

bool FCirrovaWheelFrictionConstraints::IsConstraintEnabled(int32 ConstraintIndex) const
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return false; }
	const FSlot& Slot = Slots[ConstraintIndex];
	return Slot.bBound
		&& Slot.bHandleEnabled
		&& Slot.bParticleEnabled
		&& Slot.Particle != nullptr
		&& Slot.Settings.bEnabled;
}

Chaos::TVec2<Chaos::FGeometryParticleHandle*> FCirrovaWheelFrictionConstraints::
	GetConstrainedParticles(int32 ConstraintIndex) const
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return {nullptr, nullptr}; }
	const FSlot& Slot = Slots[ConstraintIndex];
	return {Slot.Particle, ResolveGroundParticle(Slot)};
}

void FCirrovaWheelFrictionConstraints::DisconnectConstraints(
	const TSet<Chaos::FGeometryParticleHandle*>& RemovedParticles
)
{
	for (Chaos::FGeometryParticleHandle* RemovedParticle : RemovedParticles)
	{
		if (!RemovedParticle) { continue; }
		for (Chaos::FConstraintHandle* ConstraintHandle : RemovedParticle->ParticleConstraints())
		{
			auto* Handle = ConstraintHandle
				? ConstraintHandle->As<FCirrovaWheelFrictionConstraintHandle>()
				: nullptr;
			if (!Handle || Handle->GetContainerId() != ContainerId) { continue; }

			const int32 Index = Handle->GetConstraintIndex();
			if (!Slots.IsValidIndex(Index)) { continue; }

			// 粒子正处于销毁过程：只在本容器状态中摘除，不再访问被销毁粒子。
			FSlot& Slot = Slots[Index];
			if (Slot.Particle == RemovedParticle)
			{
				Chaos::FGeometryParticleHandle* Ground = Slot.RegisteredGroundParticle;
				if (Ground
					&& Ground != RemovedParticle
					&& Handles.IsValidIndex(Index)
					&& !RemovedParticles.Contains(Ground))
				{
					Ground->RemoveConstraintHandle(Handles[Index]);
				}
				Slot.RegisteredGroundParticle = nullptr;
				Slot.Settings.GroundParticle = nullptr;
				Slot.Particle = nullptr;
				Slot.SolverBody = nullptr;
				Slot.SolverBodyB = nullptr;
				Slot.GroupIndex = INDEX_NONE;
				Slot.Settings.bEnabled = false;
				Slot.bBound = false;
				Slot.bHandleEnabled = false;
				Slot.bParticleEnabled = false;
				Slot.OwnerId = INDEX_NONE;
				Slot.bGraphDirty = true;
				ResetFrameOutput(Slot);
				bGroupsDirty = true;
			}
			else if (Slot.Settings.GroundParticle == RemovedParticle
				|| Slot.RegisteredGroundParticle == RemovedParticle)
			{
				// 动态地面粒子销毁：清除地面并禁用两体约束，槽位保留在底盘粒子上。
				ClearGroundAssociation(Index, false, true);
			}
		}
	}
}

void FCirrovaWheelFrictionConstraints::OnDisableParticle(
	Chaos::FGeometryParticleHandle* DisabledParticle
)
{
	if (!DisabledParticle) { return; }

	for (int32 Index = 0; Index < Slots.Num(); ++Index)
	{
		FSlot& Slot = Slots[Index];
		FConstraintContainerHandle* Handle = Handles.IsValidIndex(Index)
			? Handles[Index]
			: nullptr;
		if (!Handle) { continue; }

		if (Slot.Particle == DisabledParticle)
		{
			const bool bWasEnabled = IsConstraintEnabled(Index);
			Slot.bParticleEnabled = false;
			if (Handle->GetContainerId() == ContainerId && Handle->IsEnabled())
			{
				Handle->SetEnabled(false);
			}
			else
			{
				Slot.bHandleEnabled = false;
			}
			if (Slot.Settings.GroupKey >= 0 && bWasEnabled)
			{
				Slot.GroupIndex = INDEX_NONE;
				bGroupsDirty = true;
			}
			Slot.SolverBody = nullptr;
			Slot.SolverBodyB = nullptr;
			Slot.bGraphDirty = true;
			ResetFrameOutput(Slot);
		}
		else if (Slot.RegisteredGroundParticle == DisabledParticle
			|| Slot.Settings.GroundParticle == DisabledParticle)
		{
			// 地面粒子禁用：解除地面关联并禁用约束，直到运行时重新写入有效地面。
			ClearGroundAssociation(Index, true, true);
		}
	}
}

void FCirrovaWheelFrictionConstraints::OnEnableParticle(
	Chaos::FGeometryParticleHandle* EnabledParticle
)
{
	if (!EnabledParticle) { return; }

	for (Chaos::FConstraintHandle* Handle : EnabledParticle->ParticleConstraints())
	{
		if (!Handle || Handle->GetContainerId() != ContainerId) { continue; }
		auto* WheelHandle = Handle->As<FCirrovaWheelFrictionConstraintHandle>();
		if (!WheelHandle) { continue; }
		const int32 Index = WheelHandle->GetConstraintIndex();
		if (!Slots.IsValidIndex(Index) || Slots[Index].Particle != EnabledParticle) { continue; }

		// 仅当启用的是底盘粒子时自动重新启用；地面关联已清除时需由运行时重新写入。
		const bool bWasEnabled = IsConstraintEnabled(Index);
		FSlot& Slot = Slots[Index];
		Slot.bParticleEnabled = true;
		if (Handle->IsEnabled())
		{
			Slot.bHandleEnabled = true;
		}
		else
		{
			Handle->SetEnabled(true);
		}
		if (Slot.Settings.GroupKey >= 0 && !bWasEnabled && IsConstraintEnabled(Index))
		{
			Slot.GroupIndex = INDEX_NONE;
			bGroupsDirty = true;
		}
		Slot.bGraphDirty = true;
	}
}

void FCirrovaWheelFrictionConstraints::AddConstraintsToGraph(
	Chaos::Private::FPBDIslandManager& InIslandManager
)
{
	for (int32 Index = 0; Index < Slots.Num(); ++Index)
	{
		FConstraintContainerHandle* Handle = Handles.IsValidIndex(Index) ? Handles[Index] : nullptr;
		if (!Handle) { continue; }

		bool bInGraph = Handle->IsInConstraintGraph();
		const bool bShouldBeInGraph = IsConstraintEnabled(Index);
		if (bInGraph && (Slots[Index].bGraphDirty || !bShouldBeInGraph))
		{
			InIslandManager.RemoveConstraint(Handle);
			bInGraph = false;
		}
		if (bShouldBeInGraph && !bInGraph)
		{
			// GetConstrainedParticles 返回单粒子或 {底盘, 动态地面}，两者进入同一约束岛。
			InIslandManager.AddConstraint(ContainerId, Handle, Handle->GetConstrainedParticles());
		}
		Slots[Index].bGraphDirty = false;
	}
}

void FCirrovaWheelFrictionConstraints::AddBodies(
	const TArrayView<int32>& ConstraintIndices,
	Chaos::FSolverBodyContainer& SolverBodyContainer
)
{
	for (const int32 ConstraintIndex : ConstraintIndices)
	{
		AddBody(ConstraintIndex, SolverBodyContainer);
	}
}

void FCirrovaWheelFrictionConstraints::AddBodies(Chaos::FSolverBodyContainer& SolverBodyContainer)
{
	for (int32 ConstraintIndex = 0; ConstraintIndex < Slots.Num(); ++ConstraintIndex)
	{
		if (IsConstraintEnabled(ConstraintIndex)) { AddBody(ConstraintIndex, SolverBodyContainer); }
	}
}

void FCirrovaWheelFrictionConstraints::AddBody(
	int32 ConstraintIndex,
	Chaos::FSolverBodyContainer& SolverBodyContainer
)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	const bool bEnabled = IsConstraintEnabled(ConstraintIndex);
	Slot.SolverBody = (bEnabled && Slot.Particle)
		? WheelFrictionResolveSolverBody(SolverBodyContainer, Slot.Particle)
		: nullptr;
	Slot.SolverBodyB = nullptr;

	// 第二求解体解析：底盘求解体必须存在；地面若尚未加入容器则用 FindOrAdd
	// 确保动态地面刚体与底盘处于同一求解体容器（同一约束岛）。
	if (!Slot.SolverBody || !bEnabled || !Slot.Particle) { return; }

	Chaos::FGeometryParticleHandle* GroundParticle = ResolveGroundParticle(Slot);
	if (!GroundParticle) { return; }

	Chaos::FSolverBody* GroundBody = WheelFrictionResolveSolverBody(SolverBodyContainer, GroundParticle);
	if (!GroundBody)
	{
		const Chaos::FGenericParticleHandle Generic(GroundParticle);
		if (Generic->Handle() != nullptr && !Generic->Disabled())
		{
			GroundBody = SolverBodyContainer.FindOrAdd(Generic);
		}
	}
	if (GroundBody && GroundBody != Slot.SolverBody) { Slot.SolverBodyB = GroundBody; }
}

void FCirrovaWheelFrictionConstraints::GatherInput(
	const TArrayView<int32>& ConstraintIndices,
	const Chaos::FReal Dt
)
{
	EnsureGroupsBuilt();
	for (const int32 ConstraintIndex : ConstraintIndices)
	{
		GatherSingle(ConstraintIndex, static_cast<float>(Dt));
	}
}

void FCirrovaWheelFrictionConstraints::GatherInput(const Chaos::FReal Dt)
{
	EnsureGroupsBuilt();
	for (int32 ConstraintIndex = 0; ConstraintIndex < Slots.Num(); ++ConstraintIndex)
	{
		if (IsConstraintEnabled(ConstraintIndex))
		{
			GatherSingle(ConstraintIndex, static_cast<float>(Dt));
		}
	}
}

void FCirrovaWheelFrictionConstraints::GatherSingle(int32 ConstraintIndex, float Dt)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	if (Slot.Settings.GroupKey >= 0)
	{
		GatherGroupSlot(ConstraintIndex, Dt);
		return;
	}

	// 以下为旧单轮路径：公式与浮点顺序保持与旧实现一致。
	Slot.AccumulatedLongitudinal = 0.0f;
	Slot.AccumulatedLateral = 0.0f;
	Slot.AccumulatedTireAngularImpulse = 0.0f;
	Slot.AccumulatedBrakeAngularImpulse = 0.0f;
	const float SafeDt = FMath::IsFinite(Dt) && Dt > 0.0f ? Dt : 0.0f;

	Chaos::FSolverBody* Body = Slot.SolverBody;
	Chaos::FSolverBody* BodyB = ResolveActiveGroundBody(Slot);

	Slot.MaxLongitudinalImpulse = WheelFrictionSanitizeImpulseBound(Slot.Settings.LongitudinalForceLimit * SafeDt);
	Slot.MaxLateralImpulse = WheelFrictionSanitizeImpulseBound(Slot.Settings.LateralForceLimit * SafeDt);
	// N·m → kg·cm²/s²（力 ×10⁴ × cm²）再乘 dt 得角冲量界。
	const float SafeCapacity = WheelFrictionSanitizeImpulseBound(Slot.Settings.BrakeTorqueCapacity);
	Slot.MaxBrakeAngularImpulse =
		WheelFrictionSanitizeImpulseBound(SafeCapacity * SafeDt * 10000.0f);

	// 轮端自由度消元：R²/J（cm² / (kg·cm²) = 1/kg）。制动不再切换该值——
	// 锁止由制动约束行与轮胎约束行在同一迭代内的竞争涌现。
	const float RadiusCm = Slot.Settings.WheelRadiusCm;
	const float Inertia = Slot.Settings.WheelInertiaKgCm2;
	Slot.WheelInverseMass = RadiusCm > KINDA_SMALL_NUMBER && Inertia > KINDA_SMALL_NUMBER
		? (RadiusCm * RadiusCm) / Inertia
		: 0.0f;
	if (!FMath::IsFinite(Slot.WheelInverseMass)) { Slot.WheelInverseMass = 0.0f; }

	// 本地轮速副本：迭代内被制动行与轮胎反作用实时更新；步初值来自内核上一步回读。
	Slot.LocalOmega = FMath::IsFinite(Slot.Settings.WheelAngularVelocity)
		? Slot.Settings.WheelAngularVelocity
		: 0.0f;

	// 侧向 warm start：上一步累计侧向冲量衰减后预施加，降低动态 PGS 残差。
	// 仅在上一步未达椭圆界（静摩擦区间）且底盘有速度时启用：静止/缓蠕工况下
	// 旧冲量会与位置级静摩擦相互叠加而放大漂移（回归验证）。
	Slot.AccumulatedLateral = 0.0f;
	const bool bWarmStartAllowed = Body && Body->IsDynamic()
		&& Slot.LastMaxLateralImpulse > 0.0f
		&& FMath::Abs(Slot.LastAccumulatedLateral)
			< Slot.LastMaxLateralImpulse * 0.98f
		&& Body->V().Size() > Chaos::FSolverReal(50.0);
	if (bWarmStartAllowed
		&& Slot.WarmStartLateralImpulse != 0.0f
		&& Slot.MaxLateralImpulse > 0.0f)
	{
		const float WarmStart = ComputeWarmStartLateralImpulse(
			Slot.WarmStartLateralImpulse,
			Slot.MaxLateralImpulse
		);
		const Chaos::FVec3 ApplicationPoint = Slot.Settings.bHasForceApplicationPoint
			? Slot.Settings.ForceApplicationPoint
			: Slot.Settings.ContactPoint;
		const bool bWarmStartApplied = BodyB
			? WheelFrictionApplyImpulseAtPointPair(
				*Body,
				BodyB,
				WheelFrictionToSolverVector(ApplicationPoint),
				WheelFrictionToSolverVector(Slot.Settings.LateralAxis),
				static_cast<Chaos::FSolverReal>(WarmStart))
			: WheelFrictionApplyImpulseAtPoint(
				*Body,
				WheelFrictionToSolverVector(ApplicationPoint),
				WheelFrictionToSolverVector(Slot.Settings.LateralAxis),
				static_cast<Chaos::FSolverReal>(WarmStart));
		if (bWarmStartApplied) { Slot.AccumulatedLateral = WarmStart; }
	}
}

void FCirrovaWheelFrictionConstraints::GatherGroupSlot(int32 ConstraintIndex, float Dt)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	EnsureGroupsBuilt();
	FSlot& Slot = Slots[ConstraintIndex];
	if (!Groups.IsValidIndex(Slot.GroupIndex))
	{
		EnsureGroupsBuilt();
	}
	if (!Groups.IsValidIndex(Slot.GroupIndex)) { return; }

	FGroupState& Group = Groups[Slot.GroupIndex];
	if (!Group.bInitialized)
	{
		const float SafeDt = FMath::IsFinite(Dt) && Dt > 0.0f ? Dt : 0.0f;
		GatherGroupInitialization(Group, SafeDt);
	}

	Slot.bGatheredThisTick = true;
	Slot.AccumulatedLongitudinal = 0.0f;
	Slot.AccumulatedLateral = 0.0f;
	Slot.AccumulatedTireAngularImpulse = 0.0f;
	Slot.AccumulatedBrakeAngularImpulse = 0.0f;
	const float SafeDt = FMath::IsFinite(Dt) && Dt > 0.0f ? Dt : 0.0f;

	Chaos::FSolverBody* Body = Slot.SolverBody;
	Chaos::FSolverBody* BodyB = ResolveActiveGroundBody(Slot);

	Slot.MaxLongitudinalImpulse = WheelFrictionSanitizeImpulseBound(Slot.Settings.LongitudinalForceLimit * SafeDt);
	Slot.MaxLateralImpulse = WheelFrictionSanitizeImpulseBound(Slot.Settings.LateralForceLimit * SafeDt);
	Slot.MaxBrakeAngularImpulse = Group.MaxBrakeAngularImpulse;

	// 轮端消元项：有效半径 = R·ratio，逆质量 = (R·ratio)²/J_group。
	const float Ratio = WheelFrictionSanitizeGroupRatio(Slot.Settings.GroupRatio);
	const float EffectiveRadius = Slot.Settings.WheelRadiusCm * Ratio;
	Slot.WheelInverseMass =
		EffectiveRadius > KINDA_SMALL_NUMBER && Group.InertiaKgCm2 > KINDA_SMALL_NUMBER
		? (EffectiveRadius * EffectiveRadius) / Group.InertiaKgCm2
		: 0.0f;
	if (!FMath::IsFinite(Slot.WheelInverseMass)) { Slot.WheelInverseMass = 0.0f; }

	const float WheelOmega = FMath::IsFinite(Group.Omega) ? Ratio * Group.Omega : 0.0f;
	Slot.LocalOmega = FMath::IsFinite(WheelOmega) ? WheelOmega : 0.0f;

	// 侧向 warm start 按轮独立处理（侧向不耦合轮端 DOF）。
	Slot.AccumulatedLateral = 0.0f;
	const bool bWarmStartAllowed = Body && Body->IsDynamic()
		&& Slot.LastMaxLateralImpulse > 0.0f
		&& FMath::Abs(Slot.LastAccumulatedLateral)
			< Slot.LastMaxLateralImpulse * 0.98f
		&& Body->V().Size() > Chaos::FSolverReal(50.0);
	if (bWarmStartAllowed
		&& Slot.WarmStartLateralImpulse != 0.0f
		&& Slot.MaxLateralImpulse > 0.0f)
	{
		const float WarmStart = ComputeWarmStartLateralImpulse(
			Slot.WarmStartLateralImpulse,
			Slot.MaxLateralImpulse
		);
		const Chaos::FVec3 ApplicationPoint = Slot.Settings.bHasForceApplicationPoint
			? Slot.Settings.ForceApplicationPoint
			: Slot.Settings.ContactPoint;
		const bool bWarmStartApplied = BodyB
			? WheelFrictionApplyImpulseAtPointPair(
				*Body,
				BodyB,
				WheelFrictionToSolverVector(ApplicationPoint),
				WheelFrictionToSolverVector(Slot.Settings.LateralAxis),
				static_cast<Chaos::FSolverReal>(WarmStart))
			: WheelFrictionApplyImpulseAtPoint(
				*Body,
				WheelFrictionToSolverVector(ApplicationPoint),
				WheelFrictionToSolverVector(Slot.Settings.LateralAxis),
				static_cast<Chaos::FSolverReal>(WarmStart));
		if (bWarmStartApplied) { Slot.AccumulatedLateral = WarmStart; }
	}
}

void FCirrovaWheelFrictionConstraints::GatherGroupInitialization(
	FGroupState& Group,
	float SafeDt
)
{
	if (Group.bInitialized) { return; }

	const int32 SavedOwnerId = Group.OwnerId;
	const int32 SavedGroupKey = Group.GroupKey;
	Group = FGroupState();
	Group.OwnerId = SavedOwnerId;
	Group.GroupKey = SavedGroupKey;

	auto IsMember = [&](int32 SlotIndex) -> bool
	{
		if (!Slots.IsValidIndex(SlotIndex)) { return false; }
		const FSlot& Slot = Slots[SlotIndex];
		return Slot.bBound
			&& Slot.Settings.GroupKey >= 0
			&& Slot.Settings.GroupKey == SavedGroupKey
			&& Slot.OwnerId == SavedOwnerId;
	};

	// 制动归属：优先启用槽位中 Index 最小且 bGroupOwnsBrake 为 true 者；
	// 若无启用者则回退到任意成员中 Index 最小者（保持确定性）。
	for (int32 Pass = 0; Pass < 2 && Group.BrakeOwnerSlot == INDEX_NONE; ++Pass)
	{
		for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
		{
			if (!IsMember(SlotIndex) || !Slots[SlotIndex].Settings.bGroupOwnsBrake) { continue; }
			if (Pass == 0 && !Slots[SlotIndex].Settings.bEnabled) { continue; }
			Group.BrakeOwnerSlot = SlotIndex;
			break;
		}
	}

	// 组参考初始角速度：优先取启用槽位中 Index 最小者的 WheelAngularVelocity / ratio。
	bool bFoundOmega = false;
	for (int32 Pass = 0; Pass < 2 && !bFoundOmega; ++Pass)
	{
		for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
		{
			if (!IsMember(SlotIndex)) { continue; }
			const FSlot& Slot = Slots[SlotIndex];
			if (Pass == 0 && !Slot.Settings.bEnabled) { continue; }
			if (!FMath::IsFinite(Slot.Settings.WheelAngularVelocity)) { continue; }

			const float Ratio = WheelFrictionSanitizeGroupRatio(Slot.Settings.GroupRatio);
			const float Omega = Slot.Settings.WheelAngularVelocity / Ratio;
			if (!FMath::IsFinite(Omega)) { continue; }
			Group.Omega = Omega;
			bFoundOmega = true;
			break;
		}
	}

	// 组参考惯量：优先 owner 的 GroupInertiaKgCm2；<=0 时回退到成员 GroupInertia
	// 或 WheelInertiaKgCm2（普通轮组大小 1 时与旧 WheelInertia 一致）。
	float Inertia = 0.0f;
	auto TryInertia = [&](const float Candidate)
	{
		if (Inertia > 0.0f) { return; }
		if (FMath::IsFinite(Candidate) && Candidate > KINDA_SMALL_NUMBER)
		{
			Inertia = Candidate;
		}
	};

	if (Slots.IsValidIndex(Group.BrakeOwnerSlot))
	{
		TryInertia(Slots[Group.BrakeOwnerSlot].Settings.GroupInertiaKgCm2);
	}
	for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
	{
		if (IsMember(SlotIndex) && Slots[SlotIndex].Settings.bEnabled)
		{
			TryInertia(Slots[SlotIndex].Settings.GroupInertiaKgCm2);
		}
	}
	for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
	{
		if (IsMember(SlotIndex))
		{
			TryInertia(Slots[SlotIndex].Settings.GroupInertiaKgCm2);
		}
	}
	if (Slots.IsValidIndex(Group.BrakeOwnerSlot))
	{
		TryInertia(Slots[Group.BrakeOwnerSlot].Settings.WheelInertiaKgCm2);
	}
	for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
	{
		if (IsMember(SlotIndex) && Slots[SlotIndex].Settings.bEnabled)
		{
			TryInertia(Slots[SlotIndex].Settings.WheelInertiaKgCm2);
		}
	}
	for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
	{
		if (IsMember(SlotIndex))
		{
			TryInertia(Slots[SlotIndex].Settings.WheelInertiaKgCm2);
		}
	}
	Group.InertiaKgCm2 = FMath::IsFinite(Inertia) && Inertia > 0.0f ? Inertia : 0.0f;

	// 组制动界取自 owner 槽位容量（N·m → kg·cm²/s）。
	Group.MaxBrakeAngularImpulse = 0.0f;
	if (Slots.IsValidIndex(Group.BrakeOwnerSlot))
	{
		float Capacity = Slots[Group.BrakeOwnerSlot].Settings.BrakeTorqueCapacity;
		if (!FMath::IsFinite(Capacity) || Capacity < 0.0f) { Capacity = 0.0f; }
		const float Bound = Capacity * SafeDt * 10000.0f;
		Group.MaxBrakeAngularImpulse = FMath::IsFinite(Bound) ? Bound : 0.0f;
	}

	Group.AccumulatedBrakeAngularImpulse = 0.0f;
	Group.bHeld = false;
	Group.bInitialized = true;
}

void FCirrovaWheelFrictionConstraints::EnsureGroupsBuilt()
{
	if (!bGroupsDirty) { return; }
	bGroupsDirty = false;

	Groups.Reset();
	for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
	{
		FSlot& Slot = Slots[SlotIndex];
		Slot.GroupIndex = INDEX_NONE;

		if (!Slot.bBound || Slot.Settings.GroupKey < 0) { continue; }

		int32 FoundGroup = INDEX_NONE;
		for (int32 GroupIndex = 0; GroupIndex < Groups.Num(); ++GroupIndex)
		{
			if (Groups[GroupIndex].OwnerId == Slot.OwnerId
				&& Groups[GroupIndex].GroupKey == Slot.Settings.GroupKey)
			{
				FoundGroup = GroupIndex;
				break;
			}
		}
		if (FoundGroup == INDEX_NONE)
		{
			FoundGroup = Groups.AddDefaulted();
			Groups[FoundGroup].OwnerId = Slot.OwnerId;
			Groups[FoundGroup].GroupKey = Slot.Settings.GroupKey;
		}
		Slot.GroupIndex = FoundGroup;
	}
}

const FCirrovaWheelFrictionConstraints::FGroupState*
FCirrovaWheelFrictionConstraints::FindGroupForSlot(int32 ConstraintIndex) const
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return nullptr; }
	const FSlot& Slot = Slots[ConstraintIndex];
	if (Slot.Settings.GroupKey < 0) { return nullptr; }

	if (Groups.IsValidIndex(Slot.GroupIndex)
		&& Groups[Slot.GroupIndex].OwnerId == Slot.OwnerId
		&& Groups[Slot.GroupIndex].GroupKey == Slot.Settings.GroupKey)
	{
		return &Groups[Slot.GroupIndex];
	}
	for (const FGroupState& Group : Groups)
	{
		if (Group.OwnerId == Slot.OwnerId && Group.GroupKey == Slot.Settings.GroupKey)
		{
			return &Group;
		}
	}
	return nullptr;
}

Chaos::FGeometryParticleHandle* FCirrovaWheelFrictionConstraints::ResolveGroundParticle(
	const FSlot& Slot
) const
{
	if (!Slot.bBound || !Slot.Particle) { return nullptr; }
	Chaos::FGeometryParticleHandle* Ground = Slot.Settings.GroundParticle;
	if (!Ground || Ground == Slot.Particle) { return nullptr; }

	const Chaos::FGenericParticleHandle Generic(Ground);
	if (Generic->Handle() == nullptr || Generic->Disabled()) { return nullptr; }
	return Ground;
}

Chaos::FSolverBody* FCirrovaWheelFrictionConstraints::ResolveActiveGroundBody(
	const FSlot& Slot
) const
{
	if (!Slot.Settings.bEnabled || !Slot.Settings.GroundParticle) { return nullptr; }
	if (!Slot.SolverBodyB || Slot.SolverBodyB == Slot.SolverBody) { return nullptr; }
	return Slot.SolverBodyB;
}

void FCirrovaWheelFrictionConstraints::ClearGroundAssociation(
	int32 ConstraintIndex,
	bool bRemoveHandleFromGround,
	bool bDisableConstraint
)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	FConstraintContainerHandle* Handle = Handles.IsValidIndex(ConstraintIndex)
		? Handles[ConstraintIndex]
		: nullptr;
	const bool bHadGround = Slot.RegisteredGroundParticle != nullptr
		|| Slot.Settings.GroundParticle != nullptr;

	if (bRemoveHandleFromGround
		&& Slot.RegisteredGroundParticle
		&& Slot.RegisteredGroundParticle != Slot.Particle
		&& Handle)
	{
		Slot.RegisteredGroundParticle->RemoveConstraintHandle(Handle);
	}
	Slot.RegisteredGroundParticle = nullptr;
	Slot.Settings.GroundParticle = nullptr;
	Slot.SolverBodyB = nullptr;

	if (!bHadGround) { return; }

	Slot.bGraphDirty = true;
	Slot.WarmStartLateralImpulse = 0.0f;
	Slot.LastAccumulatedLongitudinal = 0.0f;
	Slot.LastAccumulatedLateral = 0.0f;
	Slot.LastMaxLongitudinalImpulse = 0.0f;
	Slot.LastMaxLateralImpulse = 0.0f;

	if (bDisableConstraint)
	{
		Slot.Settings.bEnabled = false;
		ResetFrameOutput(Slot);
		if (Slot.Settings.GroupKey >= 0)
		{
			Slot.GroupIndex = INDEX_NONE;
			bGroupsDirty = true;
		}
	}
}

void FCirrovaWheelFrictionConstraints::ScatterOutput(
	const TArrayView<int32>& ConstraintIndices,
	const Chaos::FReal Dt
)
{
	for (const int32 ConstraintIndex : ConstraintIndices)
	{
		ScatterSingle(ConstraintIndex, static_cast<float>(Dt));
	}
}

void FCirrovaWheelFrictionConstraints::ScatterOutput(const Chaos::FReal Dt)
{
	for (int32 ConstraintIndex = 0; ConstraintIndex < Slots.Num(); ++ConstraintIndex)
	{
		if (IsConstraintEnabled(ConstraintIndex))
		{
			ScatterSingle(ConstraintIndex, static_cast<float>(Dt));
		}
	}
}

void FCirrovaWheelFrictionConstraints::ScatterSingle(int32 ConstraintIndex, float Dt)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	Slot.FrameResults.LongitudinalImpulse = WheelFrictionSaturatingAdd(
		Slot.FrameResults.LongitudinalImpulse, Slot.AccumulatedLongitudinal);
	Slot.FrameResults.LateralImpulse = WheelFrictionSaturatingAdd(
		Slot.FrameResults.LateralImpulse, Slot.AccumulatedLateral);
	Slot.FrameResults.WheelAngularImpulse = WheelFrictionSaturatingAdd(
		Slot.FrameResults.WheelAngularImpulse,
		WheelFrictionSaturatingAdd(Slot.AccumulatedTireAngularImpulse, Slot.AccumulatedBrakeAngularImpulse));

	// 地面/第二刚体实际收到的反向线性冲量（kg·cm/s），等于底盘冲量的反向。
	const float StepLongitudinal = Slot.AccumulatedLongitudinal;
	const float StepLateral = Slot.AccumulatedLateral;
	if (FMath::IsFinite(StepLongitudinal) && FMath::IsFinite(StepLateral))
	{
		Slot.FrameResults.GroundImpulseLongitudinal = WheelFrictionSaturatingAdd(
			Slot.FrameResults.GroundImpulseLongitudinal, -StepLongitudinal);
		Slot.FrameResults.GroundImpulseLateral = WheelFrictionSaturatingAdd(
			Slot.FrameResults.GroundImpulseLateral, -StepLateral);
		const Chaos::FVec3 GroundStep =
			-(Slot.Settings.LongitudinalAxis * StepLongitudinal
				+ Slot.Settings.LateralAxis * StepLateral);
		if (FMath::IsFinite(GroundStep.X)
			&& FMath::IsFinite(GroundStep.Y)
			&& FMath::IsFinite(GroundStep.Z))
		{
			Slot.FrameResults.GroundImpulseLinear += GroundStep;
		}
	}

	// 组输出：GroupOmegaRad 为最终组参考角速度；组净角冲量为各轮胎端冲量 × ratio
	// 与按 ratio 折算后的制动份额之和（单轮/旧路径即该轮净角冲量）。
	if (Slot.Settings.GroupKey >= 0)
	{
		FGroupState* GroupState = nullptr;
		if (Groups.IsValidIndex(Slot.GroupIndex)
			&& Groups[Slot.GroupIndex].OwnerId == Slot.OwnerId
			&& Groups[Slot.GroupIndex].GroupKey == Slot.Settings.GroupKey)
		{
			GroupState = &Groups[Slot.GroupIndex];
		}
		else
		{
			for (FGroupState& Candidate : Groups)
			{
				if (Candidate.OwnerId == Slot.OwnerId
					&& Candidate.GroupKey == Slot.Settings.GroupKey)
				{
					GroupState = &Candidate;
					break;
				}
			}
		}
		if (GroupState)
		{
			Slot.FrameResults.GroupOmegaRad = GroupState->Omega;
			// 组结果为整组广义净角冲量，写入每个组槽位以保持结果一致。
			if (FMath::IsFinite(GroupState->StepGroupAngularImpulseKgCm2s))
			{
				Slot.FrameResults.GroupAngularImpulseKgCm2s = WheelFrictionSaturatingAdd(
					Slot.FrameResults.GroupAngularImpulseKgCm2s,
					GroupState->StepGroupAngularImpulseKgCm2s);
			}
			// 本步求解结束：下次 Gather 重新初始化组状态（保留最终 Omega 供访问器读取）。
			GroupState->bInitialized = false;
		}
	}
	else
	{
		Slot.FrameResults.GroupOmegaRad = Slot.LocalOmega;
		Slot.FrameResults.GroupAngularImpulseKgCm2s = WheelFrictionSaturatingAdd(
			Slot.FrameResults.GroupAngularImpulseKgCm2s,
			WheelFrictionSaturatingAdd(Slot.AccumulatedTireAngularImpulse, Slot.AccumulatedBrakeAngularImpulse));
	}

	if (FMath::IsFinite(Dt) && Dt > 0.0f)
	{
		Slot.FrameResults.FrameDeltaTime = WheelFrictionSaturatingAdd(Slot.FrameResults.FrameDeltaTime, Dt);
	}
	Slot.SolverBody = nullptr;
	Slot.SolverBodyB = nullptr;
	Slot.bGatheredThisTick = false;

	// 滑动门控：本步任一轴触及界即视为滑动。
	Slot.LastAccumulatedLongitudinal = Slot.AccumulatedLongitudinal;
	Slot.LastAccumulatedLateral = Slot.AccumulatedLateral;
	Slot.LastMaxLongitudinalImpulse = Slot.MaxLongitudinalImpulse;
	Slot.LastMaxLateralImpulse = Slot.MaxLateralImpulse;

	// 侧向 warm start：本步累计量衰减后留给下一步预施加。
	Slot.WarmStartLateralImpulse = Slot.Settings.bEnabled ? Slot.AccumulatedLateral : 0.0f;
}

void FCirrovaWheelFrictionConstraints::ApplyPositionConstraints(
	const TArrayView<int32>&,
	const Chaos::FReal,
	const int32,
	const int32
)
{
	// 位置级静止保持与防翻滚在物理线程准备阶段实施（见 FCirrovaAsyncCallback）。
}

void FCirrovaWheelFrictionConstraints::ApplyPositionConstraints(
	const Chaos::FReal,
	const int32,
	const int32
)
{
}

void FCirrovaWheelFrictionConstraints::ApplyVelocityConstraints(
	const TArrayView<int32>& ConstraintIndices,
	const Chaos::FReal,
	const int32,
	const int32
)
{
	bool bHasGroup = false;
	for (const int32 ConstraintIndex : ConstraintIndices)
	{
		if (Slots.IsValidIndex(ConstraintIndex)
			&& Slots[ConstraintIndex].Settings.GroupKey >= 0)
		{
			bHasGroup = true;
			break;
		}
	}
	if (!bHasGroup)
	{
		// 纯旧单轮场景：完全保持旧迭代顺序与旧路径。
		for (const int32 ConstraintIndex : ConstraintIndices) { ApplySingle(ConstraintIndex); }
		return;
	}

	EnsureGroupsBuilt();
	// 含组时按槽位 Index 升序确定性处理；组在其最小成员槽位处整体求解一次。
	for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
	{
		if (!WheelFrictionContainsConstraintIndex(ConstraintIndices, SlotIndex)) { continue; }
		const FSlot& Slot = Slots[SlotIndex];
		if (Slot.Settings.GroupKey < 0)
		{
			ApplySingle(SlotIndex);
			continue;
		}

		const int32 GroupIndex = Slot.GroupIndex;
		if (!Groups.IsValidIndex(GroupIndex)) { continue; }

		bool bProcessedEarlier = false;
		for (int32 OtherIndex = 0; OtherIndex < SlotIndex; ++OtherIndex)
		{
			if (Slots[OtherIndex].GroupIndex == GroupIndex
				&& WheelFrictionContainsConstraintIndex(ConstraintIndices, OtherIndex))
			{
				bProcessedEarlier = true;
				break;
			}
		}
		if (!bProcessedEarlier) { ApplyGroup(GroupIndex); }
	}
}

void FCirrovaWheelFrictionConstraints::ApplyVelocityConstraints(
	const Chaos::FReal,
	const int32,
	const int32
)
{
	bool bHasGroup = false;
	for (int32 ConstraintIndex = 0; ConstraintIndex < Slots.Num(); ++ConstraintIndex)
	{
		if (Slots[ConstraintIndex].Settings.GroupKey >= 0)
		{
			bHasGroup = true;
			break;
		}
	}

	if (!bHasGroup)
	{
		for (int32 ConstraintIndex = 0; ConstraintIndex < Slots.Num(); ++ConstraintIndex)
		{
			if (IsConstraintEnabled(ConstraintIndex)) { ApplySingle(ConstraintIndex); }
		}
		return;
	}

	EnsureGroupsBuilt();
	for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
	{
		if (!IsConstraintEnabled(SlotIndex)) { continue; }
		const FSlot& Slot = Slots[SlotIndex];
		if (Slot.Settings.GroupKey < 0)
		{
			ApplySingle(SlotIndex);
			continue;
		}

		const int32 GroupIndex = Slot.GroupIndex;
		if (!Groups.IsValidIndex(GroupIndex)) { continue; }

		bool bProcessedEarlier = false;
		for (int32 OtherIndex = 0; OtherIndex < SlotIndex; ++OtherIndex)
		{
			if (Slots[OtherIndex].GroupIndex == GroupIndex
				&& IsConstraintEnabled(OtherIndex))
			{
				bProcessedEarlier = true;
				break;
			}
		}
		if (!bProcessedEarlier) { ApplyGroup(GroupIndex); }
	}
}

void FCirrovaWheelFrictionConstraints::ApplySingle(int32 ConstraintIndex)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	Chaos::FSolverBody* Body = Slot.SolverBody;
	if (!IsConstraintEnabled(ConstraintIndex) || !Body || !Body->IsDynamic()) { return; }
	Chaos::FSolverBody* BodyB = ResolveActiveGroundBody(Slot);

	const Chaos::FSolverVec3 ContactPoint = WheelFrictionToSolverVector(
		Slot.Settings.bHasForceApplicationPoint ? Slot.Settings.ForceApplicationPoint : Slot.Settings.ContactPoint
	);
	const Chaos::FSolverVec3 LongitudinalAxis = WheelFrictionToSolverVector(Slot.Settings.LongitudinalAxis);
	const Chaos::FSolverVec3 LateralAxis = WheelFrictionToSolverVector(Slot.Settings.LateralAxis);
	const Chaos::FSolverVec3 GroundVelocity = WheelFrictionToSolverVector(Slot.Settings.GroundVelocity);

	const Chaos::FSolverReal GroundLongitudinal =
		Chaos::FSolverVec3::DotProduct(GroundVelocity, LongitudinalAxis);
	const Chaos::FSolverReal LateralTarget =
		Chaos::FSolverVec3::DotProduct(GroundVelocity, LateralAxis);
	// 纵向目标：地面速度 + 松弛轮面速度（语义，轮胎力建立滞后）。
	const Chaos::FSolverReal RelaxedLongitudinalTarget = GroundLongitudinal
		+ static_cast<Chaos::FSolverReal>(Slot.Settings.RelaxedWheelSurfaceSpeed);

	const Chaos::FSolverReal LimitX = FMath::Max(
		static_cast<Chaos::FSolverReal>(Slot.MaxLongitudinalImpulse),
		Chaos::FSolverReal(0)
	);
	const Chaos::FSolverReal LimitY = FMath::Max(
		static_cast<Chaos::FSolverReal>(Slot.MaxLateralImpulse),
		Chaos::FSolverReal(0)
	);
	const Chaos::FSolverReal BrakeImpulseBound = FMath::Max(
		static_cast<Chaos::FSolverReal>(Slot.MaxBrakeAngularImpulse),
		Chaos::FSolverReal(0)
	);
	const float RawWheelRadius = Slot.Settings.WheelRadiusCm;
	const Chaos::FSolverReal WheelRadius =
		FMath::IsFinite(RawWheelRadius) && RawWheelRadius > 0.0f
			? static_cast<Chaos::FSolverReal>(RawWheelRadius)
			: Chaos::FSolverReal(0);
	// 轮端惯量（kg·cm²），由 GatherInput 消元项反解；非正或非有限时制动行退化。
	Chaos::FSolverReal WheelInertia = Chaos::FSolverReal(0);
	if (Slot.WheelInverseMass > Chaos::FSolverReal(0) && WheelRadius > Chaos::FSolverReal(0))
	{
		const Chaos::FSolverReal RawWheelInertia =
			(WheelRadius * WheelRadius) / static_cast<Chaos::FSolverReal>(Slot.WheelInverseMass);
		if (FMath::IsFinite(RawWheelInertia) && RawWheelInertia > Chaos::FSolverReal(0))
		{
			WheelInertia = RawWheelInertia;
		}
	}
	Chaos::FSolverReal AccumulatedLongitudinal =
		static_cast<Chaos::FSolverReal>(Slot.AccumulatedLongitudinal);
	Chaos::FSolverReal AccumulatedLateral =
		static_cast<Chaos::FSolverReal>(Slot.AccumulatedLateral);
	Chaos::FSolverReal AccumulatedBrake =
		static_cast<Chaos::FSolverReal>(Slot.AccumulatedBrakeAngularImpulse);
	Chaos::FSolverReal AccumulatedTireAngular =
		static_cast<Chaos::FSolverReal>(Slot.AccumulatedTireAngularImpulse);
	Chaos::FSolverReal LocalOmega = static_cast<Chaos::FSolverReal>(Slot.LocalOmega);

	// 摩擦椭圆：坐标块迭代求交。每轴可用界由另一轴当前冲量在椭圆上的剩余量决定，
	// 纵向先求解，侧向跟随，制动行在每轮末尾收尾。
	//
	// 制动行在末尾执行，保证迭代结束时轮端状态已经过制动修正：
	// 末尾的轮胎反作用不会残留到 Scatter（否则净角冲量会把轮速重新推起）。
	// 锁止判定：制动能把轮端角速度在步内预算内维持为零时，纵向行退化为纯底盘
	// 约束（目标为地面速度、无轮端消元项），即旧锁止语义的连续化；预算不足时
	// 保持自由轮语义，由制动累计冲量按容量缓慢减速。
	const auto SolveBrakeRow = [&]() -> bool
	{
		if (BrakeImpulseBound <= Chaos::FSolverReal(0) || WheelInertia <= Chaos::FSolverReal(0))
		{
			return false;
		}

		// 冲量变化量钳制在剩余预算内：累计制动冲量不得超出 ±T_b·dt。
		const Chaos::FSolverReal BrakeDelta = FMath::Clamp(
			-LocalOmega * WheelInertia,
			-BrakeImpulseBound - AccumulatedBrake,
			BrakeImpulseBound - AccumulatedBrake
		);
		if (BrakeDelta != Chaos::FSolverReal(0))
		{
			AccumulatedBrake += BrakeDelta;
			LocalOmega += BrakeDelta / WheelInertia;
		}
		// 轮端被制动持有：角速度已归零且累计制动冲量未触及预算。
		return FMath::Abs(LocalOmega) < Chaos::FSolverReal(0.01)
			&& FMath::Abs(AccumulatedBrake) < BrakeImpulseBound * Chaos::FSolverReal(0.999);
	};

	bool bWheelHeld = FMath::Abs(LocalOmega) < Chaos::FSolverReal(0.01)
		&& BrakeImpulseBound > Chaos::FSolverReal(0)
		&& WheelInertia > Chaos::FSolverReal(0);
	constexpr int32 AxisIterations = 3;
	for (int32 Iteration = 0; Iteration < AxisIterations; ++Iteration)
	{
		const Chaos::FSolverReal LongitudinalTarget = bWheelHeld
			? GroundLongitudinal
			: RelaxedLongitudinalTarget;
		// 制动持有时轮端不参与冲量分配；否则保留 R²/J 消元项（自由轮）。
		const Chaos::FSolverReal AdditionalInverseMass = bWheelHeld
			? Chaos::FSolverReal(0)
			: static_cast<Chaos::FSolverReal>(Slot.WheelInverseMass);

		const Chaos::FSolverReal LongitudinalBound = WheelFrictionEllipseAxisBound(
			LimitX,
			LimitY,
			AccumulatedLateral
		);
		if (BodyB)
		{
			WheelFrictionSolveAxisTwoBody(
				*Body,
				*BodyB,
				ContactPoint,
				LongitudinalAxis,
				LongitudinalTarget,
				LongitudinalBound,
				AccumulatedLongitudinal,
				AdditionalInverseMass
			);
		}
		else
		{
			WheelFrictionSolveAxis(
				*Body,
				ContactPoint,
				LongitudinalAxis,
				LongitudinalTarget,
				LongitudinalBound,
				AccumulatedLongitudinal,
				AdditionalInverseMass
			);
		}

		// 轮胎反作用实时进入轮端：ΔL = −λ·R（角冲量，kg·cm²/s）。
		const Chaos::FSolverReal TireAngular = -AccumulatedLongitudinal * WheelRadius;
		if (WheelInertia > Chaos::FSolverReal(0))
		{
			LocalOmega += (TireAngular - AccumulatedTireAngular) / WheelInertia;
		}
		AccumulatedTireAngular = TireAngular;

		const Chaos::FSolverReal LateralBound = WheelFrictionEllipseAxisBound(
			LimitY,
			LimitX,
			AccumulatedLongitudinal
		);
		if (BodyB)
		{
			WheelFrictionSolveAxisTwoBody(
				*Body,
				*BodyB,
				ContactPoint,
				LateralAxis,
				LateralTarget,
				LateralBound,
				AccumulatedLateral,
				Chaos::FSolverReal(0)
			);
		}
		else
		{
			WheelFrictionSolveAxis(
				*Body,
				ContactPoint,
				LateralAxis,
				LateralTarget,
				LateralBound,
				AccumulatedLateral,
				Chaos::FSolverReal(0)
			);
		}

		// 制动行收尾：吸收本轮的轮胎反作用，并更新下一轮的锁止判定。
		bWheelHeld = SolveBrakeRow();
	}
	Slot.AccumulatedLongitudinal = static_cast<float>(AccumulatedLongitudinal);
	Slot.AccumulatedLateral = static_cast<float>(AccumulatedLateral);
	Slot.AccumulatedBrakeAngularImpulse = static_cast<float>(AccumulatedBrake);
	Slot.AccumulatedTireAngularImpulse = static_cast<float>(AccumulatedTireAngular);
	Slot.LocalOmega = static_cast<float>(LocalOmega);
}

void FCirrovaWheelFrictionConstraints::ApplyGroup(int32 GroupIndex)
{
	if (!Groups.IsValidIndex(GroupIndex)) { return; }

	FGroupState& Group = Groups[GroupIndex];
	if (!Group.bInitialized) { return; }

	Chaos::FSolverReal GroupOmega = static_cast<Chaos::FSolverReal>(Group.Omega);
	Chaos::FSolverReal GroupInertia = static_cast<Chaos::FSolverReal>(Group.InertiaKgCm2);
	Chaos::FSolverReal AccumulatedBrake =
		static_cast<Chaos::FSolverReal>(Group.AccumulatedBrakeAngularImpulse);
	const Chaos::FSolverReal BrakeImpulseBound = FMath::Max(
		static_cast<Chaos::FSolverReal>(Group.MaxBrakeAngularImpulse),
		Chaos::FSolverReal(0)
	);

	const auto IsActiveMember = [&](const FSlot& Slot) -> bool
	{
		return Slot.GroupIndex == GroupIndex
			&& Slot.Settings.bEnabled
			&& Slot.bHandleEnabled
			&& Slot.bParticleEnabled
			&& Slot.Particle
			&& Slot.bGatheredThisTick
			&& Slot.SolverBody
			&& Slot.SolverBody->IsDynamic();
	};

	// 至少一个本步参与求解的启用成员才参与求解。
	bool bHasActiveMember = false;
	for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
	{
		if (IsActiveMember(Slots[SlotIndex]))
		{
			bHasActiveMember = true;
			break;
		}
	}
	if (!bHasActiveMember) { return; }

	const auto SolveGroupBrakeRow = [&]() -> bool
	{
		if (BrakeImpulseBound <= Chaos::FSolverReal(0)
			|| GroupInertia <= Chaos::FSolverReal(0))
		{
			return false;
		}

		// 组参考自由度的制动行：冲量变化量钳制在剩余预算内。
		const Chaos::FSolverReal BrakeDelta = FMath::Clamp(
			-GroupOmega * GroupInertia,
			-BrakeImpulseBound - AccumulatedBrake,
			BrakeImpulseBound - AccumulatedBrake
		);
		if (BrakeDelta != Chaos::FSolverReal(0))
		{
			AccumulatedBrake += BrakeDelta;
			GroupOmega += BrakeDelta / GroupInertia;
		}
		return FMath::Abs(GroupOmega) < Chaos::FSolverReal(0.01)
			&& FMath::Abs(AccumulatedBrake) < BrakeImpulseBound * Chaos::FSolverReal(0.999);
	};

	bool bGroupHeld = FMath::Abs(GroupOmega) < Chaos::FSolverReal(0.01)
		&& BrakeImpulseBound > Chaos::FSolverReal(0)
		&& GroupInertia > Chaos::FSolverReal(0);
	constexpr int32 AxisIterations = 3;
	for (int32 Iteration = 0; Iteration < AxisIterations; ++Iteration)
	{
		// 1) 组内各轮纵向行（槽位 Index 升序），每个纵向冲量同时更新底盘/地面与组参考角速度。
		for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
		{
			FSlot& Slot = Slots[SlotIndex];
			if (!IsActiveMember(Slot)) { continue; }
			Chaos::FSolverBody* Body = Slot.SolverBody;
			Chaos::FSolverBody* BodyB = ResolveActiveGroundBody(Slot);

			const Chaos::FSolverVec3 ContactPoint = WheelFrictionToSolverVector(
				Slot.Settings.bHasForceApplicationPoint
				? Slot.Settings.ForceApplicationPoint
				: Slot.Settings.ContactPoint
			);
			const Chaos::FSolverVec3 LongitudinalAxis = WheelFrictionToSolverVector(Slot.Settings.LongitudinalAxis);
			const Chaos::FSolverVec3 GroundVelocity = WheelFrictionToSolverVector(Slot.Settings.GroundVelocity);

			const Chaos::FSolverReal GroundLongitudinal =
				Chaos::FSolverVec3::DotProduct(GroundVelocity, LongitudinalAxis);
			const Chaos::FSolverReal RelaxedLongitudinalTarget = GroundLongitudinal
				+ static_cast<Chaos::FSolverReal>(Slot.Settings.RelaxedWheelSurfaceSpeed);
			const Chaos::FSolverReal LongitudinalTarget = bGroupHeld
				? GroundLongitudinal
				: RelaxedLongitudinalTarget;

			const Chaos::FSolverReal LimitX = FMath::Max(
				static_cast<Chaos::FSolverReal>(Slot.MaxLongitudinalImpulse),
				Chaos::FSolverReal(0)
			);
			const Chaos::FSolverReal LimitY = FMath::Max(
				static_cast<Chaos::FSolverReal>(Slot.MaxLateralImpulse),
				Chaos::FSolverReal(0)
			);
			Chaos::FSolverReal AccumulatedLongitudinal =
				static_cast<Chaos::FSolverReal>(Slot.AccumulatedLongitudinal);
			Chaos::FSolverReal AccumulatedLateral =
				static_cast<Chaos::FSolverReal>(Slot.AccumulatedLateral);

			const Chaos::FSolverReal LongitudinalBound = WheelFrictionEllipseAxisBound(
				LimitX,
				LimitY,
				AccumulatedLateral
			);
			const Chaos::FSolverReal AdditionalInverseMass = bGroupHeld
				? Chaos::FSolverReal(0)
				: static_cast<Chaos::FSolverReal>(Slot.WheelInverseMass);
			if (BodyB)
			{
				WheelFrictionSolveAxisTwoBody(
					*Body,
					*BodyB,
					ContactPoint,
					LongitudinalAxis,
					LongitudinalTarget,
					LongitudinalBound,
					AccumulatedLongitudinal,
					AdditionalInverseMass
				);
			}
			else
			{
				WheelFrictionSolveAxis(
					*Body,
					ContactPoint,
					LongitudinalAxis,
					LongitudinalTarget,
					LongitudinalBound,
					AccumulatedLongitudinal,
					AdditionalInverseMass
				);
			}
			Slot.AccumulatedLongitudinal = static_cast<float>(AccumulatedLongitudinal);

			// 轮胎反作用角冲量：轮端 ΔL_i = −λ_i·R_i，折算到组参考为 ratio_i 倍。
			const float RawWheelRadius = Slot.Settings.WheelRadiusCm;
			const Chaos::FSolverReal WheelRadius =
				FMath::IsFinite(RawWheelRadius) && RawWheelRadius > 0.0f
					? static_cast<Chaos::FSolverReal>(RawWheelRadius)
					: Chaos::FSolverReal(0);
			const Chaos::FSolverReal Ratio =
				static_cast<Chaos::FSolverReal>(WheelFrictionSanitizeGroupRatio(Slot.Settings.GroupRatio));
			const Chaos::FSolverReal TireAngular = -AccumulatedLongitudinal * WheelRadius;
			const Chaos::FSolverReal PreviousTireAngular =
				static_cast<Chaos::FSolverReal>(Slot.AccumulatedTireAngularImpulse);
			if (GroupInertia > Chaos::FSolverReal(0))
			{
				GroupOmega += (TireAngular - PreviousTireAngular) * Ratio / GroupInertia;
			}
			Slot.AccumulatedTireAngularImpulse = static_cast<float>(TireAngular);
		}

		// 2) 组内各轮侧向行（槽位 Index 升序）；侧向不作用于轮端 DOF。
		for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
		{
			FSlot& Slot = Slots[SlotIndex];
			if (!IsActiveMember(Slot)) { continue; }
			Chaos::FSolverBody* Body = Slot.SolverBody;
			Chaos::FSolverBody* BodyB = ResolveActiveGroundBody(Slot);

			const Chaos::FSolverVec3 ContactPoint = WheelFrictionToSolverVector(
				Slot.Settings.bHasForceApplicationPoint
				? Slot.Settings.ForceApplicationPoint
				: Slot.Settings.ContactPoint
			);
			const Chaos::FSolverVec3 LateralAxis = WheelFrictionToSolverVector(Slot.Settings.LateralAxis);
			const Chaos::FSolverVec3 GroundVelocity = WheelFrictionToSolverVector(Slot.Settings.GroundVelocity);
			const Chaos::FSolverReal LateralTarget =
				Chaos::FSolverVec3::DotProduct(GroundVelocity, LateralAxis);

			const Chaos::FSolverReal LimitX = FMath::Max(
				static_cast<Chaos::FSolverReal>(Slot.MaxLongitudinalImpulse),
				Chaos::FSolverReal(0)
			);
			const Chaos::FSolverReal LimitY = FMath::Max(
				static_cast<Chaos::FSolverReal>(Slot.MaxLateralImpulse),
				Chaos::FSolverReal(0)
			);
			const Chaos::FSolverReal AccumulatedLongitudinal =
				static_cast<Chaos::FSolverReal>(Slot.AccumulatedLongitudinal);
			const Chaos::FSolverReal LateralBound = WheelFrictionEllipseAxisBound(
				LimitY,
				LimitX,
				AccumulatedLongitudinal
			);
			Chaos::FSolverReal AccumulatedLateral =
				static_cast<Chaos::FSolverReal>(Slot.AccumulatedLateral);
			if (BodyB)
			{
				WheelFrictionSolveAxisTwoBody(
					*Body,
					*BodyB,
					ContactPoint,
					LateralAxis,
					LateralTarget,
					LateralBound,
					AccumulatedLateral,
					Chaos::FSolverReal(0)
				);
			}
			else
			{
				WheelFrictionSolveAxis(
					*Body,
					ContactPoint,
					LateralAxis,
					LateralTarget,
					LateralBound,
					AccumulatedLateral,
					Chaos::FSolverReal(0)
				);
			}
			Slot.AccumulatedLateral = static_cast<float>(AccumulatedLateral);
		}

		// 3) 组制动行收尾：仅 owner 容量驱动，作用于组参考自由度。
		bGroupHeld = SolveGroupBrakeRow();
	}

	Group.Omega = static_cast<float>(GroupOmega);
	Group.AccumulatedBrakeAngularImpulse = static_cast<float>(AccumulatedBrake);
	Group.bHeld = bGroupHeld;

	// 本求解步整组广义净角冲量 = Σ(轮端轮胎角冲量 × ratio) + 组制动广义冲量。
	float StepGroupAngularImpulse = static_cast<float>(AccumulatedBrake);
	for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
	{
		const FSlot& Slot = Slots[SlotIndex];
		if (!IsActiveMember(Slot)) { continue; }
		const float Ratio = WheelFrictionSanitizeGroupRatio(Slot.Settings.GroupRatio);
		StepGroupAngularImpulse += Slot.AccumulatedTireAngularImpulse * Ratio;
	}
	Group.StepGroupAngularImpulseKgCm2s =
		FMath::IsFinite(StepGroupAngularImpulse) ? StepGroupAngularImpulse : 0.0f;

	// 写回成员槽位：本地轮角速度 = ratio·ω_group；组制动份额优先分配到 owner 槽位的
	// 轮端（广义制动冲量 / ratio_owner，使按端口 ratio 折算后的广义和守恒）；若 owner
	// 本步未参与求解，则分配到槽位 Index 最小的活跃成员，避免结果丢失。
	int32 BrakeOutputSlot = INDEX_NONE;
	if (Slots.IsValidIndex(Group.BrakeOwnerSlot)
		&& IsActiveMember(Slots[Group.BrakeOwnerSlot]))
	{
		BrakeOutputSlot = Group.BrakeOwnerSlot;
	}
	else
	{
		for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
		{
			if (IsActiveMember(Slots[SlotIndex]))
			{
				BrakeOutputSlot = SlotIndex;
				break;
			}
		}
	}

	for (int32 SlotIndex = 0; SlotIndex < Slots.Num(); ++SlotIndex)
	{
		FSlot& Slot = Slots[SlotIndex];
		if (Slot.GroupIndex != GroupIndex) { continue; }
		const bool bActive = IsActiveMember(Slot);
		if (bActive)
		{
			const float Ratio = WheelFrictionSanitizeGroupRatio(Slot.Settings.GroupRatio);
			const float WheelOmega = Ratio * Group.Omega;
			Slot.LocalOmega = FMath::IsFinite(WheelOmega) ? WheelOmega : 0.0f;
		}

		if (SlotIndex == BrakeOutputSlot && SlotIndex != INDEX_NONE)
		{
			const float Ratio = WheelFrictionSanitizeGroupRatio(Slot.Settings.GroupRatio);
			const float WheelBrake = static_cast<float>(
				AccumulatedBrake / static_cast<Chaos::FSolverReal>(Ratio)
			);
			Slot.AccumulatedBrakeAngularImpulse =
				FMath::IsFinite(WheelBrake) ? WheelBrake : 0.0f;
		}
		else
		{
			Slot.AccumulatedBrakeAngularImpulse = 0.0f;
		}
	}
}

void FCirrovaWheelFrictionConstraints::PrepareTick()
{
	// 求解体指针只在当前物理步有效；步进前清空，避免休眠约束遗留悬垂指针。
	for (FSlot& Slot : Slots)
	{
		Slot.SolverBody = nullptr;
		Slot.SolverBodyB = nullptr;
		Slot.bGatheredThisTick = false;
	}
	for (FGroupState& Group : Groups)
	{
		// 组状态每物理步由 GatherInput 重新初始化一次（保留最终 Omega 供访问器）。
		Group.bInitialized = false;
	}
}
