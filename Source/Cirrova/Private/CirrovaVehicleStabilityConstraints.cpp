#include "CirrovaVehicleStabilityConstraints.h"

#include "Chaos/Evolution/SolverBody.h"
#include "Chaos/Island/IslandManager.h"

namespace
{
	Chaos::FSolverVec3 VehicleStabilityToSolverVector(const Chaos::FVec3& Vector)
	{
		return Chaos::FSolverVec3(
			static_cast<Chaos::FSolverReal>(Vector.X),
			static_cast<Chaos::FSolverReal>(Vector.Y),
			static_cast<Chaos::FSolverReal>(Vector.Z)
		);
	}

	Chaos::FVec3 VehicleStabilityToWorldVector(const Chaos::FSolverVec3& Vector)
	{
		return Chaos::FVec3(
			static_cast<Chaos::FReal>(Vector.X),
			static_cast<Chaos::FReal>(Vector.Y),
			static_cast<Chaos::FReal>(Vector.Z)
		);
	}

	bool VehicleStabilityIsFiniteVector(const Chaos::FSolverVec3& Vector)
	{
		return FMath::IsFinite(Vector.X)
			&& FMath::IsFinite(Vector.Y)
			&& FMath::IsFinite(Vector.Z);
	}

	/** 归一化求解器向量；非有限或长度平方退化时返回 false。 */
	bool VehicleStabilityNormalizeSolverVector(const Chaos::FSolverVec3& In, Chaos::FSolverVec3& Out)
	{
		if (!VehicleStabilityIsFiniteVector(In)) { return false; }

		const Chaos::FSolverReal LengthSquared = In.SizeSquared();
		if (!FMath::IsFinite(LengthSquared)
			|| LengthSquared <= Chaos::FSolverReal(1e-12f))
		{
			return false;
		}

		const Chaos::FSolverReal InverseLength =
			Chaos::FSolverReal(1) / FMath::Sqrt(LengthSquared);
		if (!FMath::IsFinite(InverseLength)) { return false; }

		Out = In * InverseLength;
		return VehicleStabilityIsFiniteVector(Out);
	}

	/**
	 * 取得粒子在本组求解体容器中的实例。
	 *
	 * Chaos 的查找入口未从模块导出，插件无法直接链接；动态粒子把求解体索引保存在
	 * 粒子上，同组的悬挂约束先于本容器加入该粒子，因此可直接按索引取用。
	 */
	Chaos::FSolverBody* VehicleStabilityResolveSolverBody(
		Chaos::FSolverBodyContainer& SolverBodyContainer,
		Chaos::FGeometryParticleHandle* Particle
	)
	{
		if (!Particle) { return nullptr; }

		const Chaos::FGenericParticleHandle Generic(Particle);
		const int32 Index = Generic->SolverBodyIndex();
		if (Index == INDEX_NONE || Index >= SolverBodyContainer.Num()) { return nullptr; }
		if (SolverBodyContainer.GetParticle(Index) != Particle) { return nullptr; }
		return &SolverBodyContainer.GetSolverBody(Index);
	}

	/** MaxPitchRollCos 是否构成有效限位配置（-1 表示整圆允许，< -1 或非有限关闭）。 */
	bool VehicleStabilityIsLimitConfigured(const float MaxPitchRollCos)
	{
		return FMath::IsFinite(MaxPitchRollCos) && MaxPitchRollCos >= -1.0f;
	}

	struct FVehicleStabilitySanitizedSettings
	{
		Chaos::FSolverVec3 WorldUp;
		Chaos::FSolverVec3 VehicleUpLocal;
		Chaos::FSolverReal MaxPitchRollCos = Chaos::FSolverReal(-1);
	};

	/**
	 * 清洗求解输入：关闭/无效阈值返回 false；Up 轴归一化，退化或非有限回退局部/世界 +Z。
	 * 所有输出均为有限值，避免 NaN 进入求解迭代。
	 */
	bool VehicleStabilitySanitizeSettings(
		const FCirrovaVehicleStabilitySettings& Settings,
		FVehicleStabilitySanitizedSettings& Out
	)
	{
		if (!Settings.bEnabled) { return false; }
		if (!VehicleStabilityIsLimitConfigured(Settings.MaxPitchRollCos)) { return false; }

		const float ClampedMaxCos = FMath::Clamp(Settings.MaxPitchRollCos, -1.0f, 1.0f);
		if (!FMath::IsFinite(ClampedMaxCos)) { return false; }
		Out.MaxPitchRollCos = static_cast<Chaos::FSolverReal>(ClampedMaxCos);

		const Chaos::FSolverVec3 WorldUpRaw = VehicleStabilityToSolverVector(Settings.WorldUp);
		if (!VehicleStabilityNormalizeSolverVector(WorldUpRaw, Out.WorldUp))
		{
			Out.WorldUp = Chaos::FSolverVec3(
				Chaos::FSolverReal(0),
				Chaos::FSolverReal(0),
				Chaos::FSolverReal(1)
			);
		}

		const Chaos::FSolverVec3 VehicleUpRaw = VehicleStabilityToSolverVector(Settings.VehicleUp);
		if (!VehicleStabilityNormalizeSolverVector(VehicleUpRaw, Out.VehicleUpLocal))
		{
			Out.VehicleUpLocal = Chaos::FSolverVec3(
				Chaos::FSolverReal(0),
				Chaos::FSolverReal(0),
				Chaos::FSolverReal(1)
			);
		}

		return VehicleStabilityIsFiniteVector(Out.WorldUp)
			&& VehicleStabilityIsFiniteVector(Out.VehicleUpLocal)
			&& FMath::IsFinite(Out.MaxPitchRollCos);
	}

	/**
	 * 通过求解体当前校正后的车体旋转把局部 Up 变换到世界坐标。
	 * 使用 CorrectedActorQ() 以纳入本步位置修正，避免使用未校正旧姿态。
	 */
	bool VehicleStabilityComputeVehicleUpWorld(
		const Chaos::FSolverBody& Body,
		const Chaos::FSolverVec3& VehicleUpLocal,
		Chaos::FSolverVec3& OutVehicleUpWorld
	)
	{
		const Chaos::FRotation3 Rotation = Body.CorrectedActorQ();
		const Chaos::FVec3 VehicleUpWorldF = Rotation.RotateVector(VehicleStabilityToWorldVector(VehicleUpLocal));
		return VehicleStabilityNormalizeSolverVector(
			VehicleStabilityToSolverVector(VehicleUpWorldF),
			OutVehicleUpWorld
		);
	}

	/**
	 * 计算使车体 Up 向世界 Up 靠近的旋转轴：axis = normalize(cross(vehicleUp, worldUp))。
	 *
	 * 符号推导：axis × vehicleUp = (worldUp - cosθ·vehicleUp) / sinθ，指向世界 Up；
	 * 因此绕 +axis 的正向旋转/正角速度使夹角减小、cosθ 增大。速度约束仅限制
	 * ω·axis >= 0（阻止误差继续增大），位置修正沿 +axis 施加正向旋转。
	 * 当车体 Up 与世界 Up 平行/反平行时叉积退化，返回 false 并跳过。
	 */
	bool VehicleStabilityComputeLimitAxis(
		const Chaos::FSolverVec3& VehicleUpWorld,
		const Chaos::FSolverVec3& WorldUp,
		Chaos::FSolverVec3& OutAxis
	)
	{
		const Chaos::FSolverVec3 Cross = Chaos::FSolverVec3::CrossProduct(VehicleUpWorld, WorldUp);
		return VehicleStabilityNormalizeSolverVector(Cross, OutAxis);
	}

	bool VehicleStabilityValidatePersistentSlot(const FCirrovaStabilityPersistentSlot& Slot)
	{
		const int32 ValidMask = static_cast<int32>(ECirrovaStabilityPersistentFlags::ValidMask);
		if ((Slot.Flags & ~ValidMask) != 0) { return false; }
		if (!FMath::IsFinite(Slot.AccumulatedImpulse)
			|| !FMath::IsFinite(Slot.FrameCosPitchRoll)
			|| !FMath::IsFinite(Slot.FrameAccumulatedImpulse)
			|| !FMath::IsFinite(Slot.SubstepCosPitchRoll))
		{
			return false;
		}
		if (Slot.AccumulatedImpulse < 0.0f || Slot.FrameAccumulatedImpulse < 0.0f) { return false; }
		if (Slot.FrameCosPitchRoll < -1.0f || Slot.FrameCosPitchRoll > 1.0f) { return false; }
		if (Slot.SubstepCosPitchRoll < -1.0f || Slot.SubstepCosPitchRoll > 1.0f) { return false; }
		return true;
	}
}

const Chaos::FConstraintHandleTypeID& FCirrovaVehicleStabilityConstraintHandle::StaticType()
{
	static const Chaos::FConstraintHandleTypeID VehicleStabilityConstraintHandleTypeID(
		TEXT("FCirrovaVehicleStabilityConstraintHandle"),
		&Chaos::FIndexedConstraintHandle::StaticType()
	);
	return VehicleStabilityConstraintHandleTypeID;
}

Chaos::TVec2<Chaos::FGeometryParticleHandle*> FCirrovaVehicleStabilityConstraintHandle::
	GetConstrainedParticles() const
{
	return ConcreteContainer()->GetConstrainedParticles(GetConstraintIndex());
}

FCirrovaVehicleStabilityConstraints::FCirrovaVehicleStabilityConstraints()
	: Base(FCirrovaVehicleStabilityConstraintHandle::StaticType())
{
}

FCirrovaVehicleStabilityConstraints::~FCirrovaVehicleStabilityConstraints()
{
	for (int32 Index = 0; Index < Handles.Num(); ++Index)
	{
		FConstraintContainerHandle* Handle = Handles[Index];
		if (!Handle) { continue; }

		// 容器通常先于求解器销毁：摘除残留图边，避免句柄析构校验失败。
		if (Handle->IsInConstraintGraph() && IslandManager) { IslandManager->RemoveConstraint(Handle); }
		if (Slots.IsValidIndex(Index) && Slots[Index].Particle)
		{
			Slots[Index].Particle->RemoveConstraintHandle(Handle);
		}
		HandleAllocator.FreeHandle(Handle);
	}
}

void FCirrovaVehicleStabilityConstraints::SetIslandManager(
	Chaos::Private::FPBDIslandManager* InIslandManager
)
{
	IslandManager = InIslandManager;
}

int32 FCirrovaVehicleStabilityConstraints::AcquireConstraint(
	Chaos::FGeometryParticleHandle* Particle,
	int32 OwnerId
)
{
	int32 Index = INDEX_NONE;
	for (int32 Candidate = 0; Candidate < Slots.Num(); ++Candidate)
	{
		FSlot& Existing = Slots[Candidate];
		if (Existing.bBound && Existing.OwnerId == OwnerId)
		{
			if (Existing.Particle == Particle)
			{
				// 同载具同粒子重复获取：保持原槽位与设置不变。
				Existing.LastSeenFrame = FrameCounter;
				return Candidate;
			}

			// 同载具换绑粒子：断开旧粒子关联并原位复用槽位，保持载具索引稳定。
			if (Existing.Particle && Handles.IsValidIndex(Candidate))
			{
				Existing.Particle->RemoveConstraintHandle(Handles[Candidate]);
			}
			Index = Candidate;
			break;
		}
	}
	if (Index == INDEX_NONE)
	{
		for (int32 Candidate = 0; Candidate < Slots.Num(); ++Candidate)
		{
			if (!Slots[Candidate].bBound)
			{
				Index = Candidate;
				break;
			}
		}
	}
	if (Index == INDEX_NONE)
	{
		Index = Slots.AddDefaulted();
		Handles.Add(HandleAllocator.AllocHandle(this, Index));
	}

	bool bParticleEnabled = false;
	if (Particle)
	{
		const Chaos::FGenericParticleHandle Generic(Particle);
		bParticleEnabled = Generic->Handle() != nullptr && !Generic->Disabled();
	}

	FSlot& Slot = Slots[Index];
	Slot.Settings = FCirrovaVehicleStabilitySettings();
	ResetFrameOutput(Slot);
	Slot.Particle = Particle;
	Slot.SolverBody = nullptr;
	Slot.OwnerId = OwnerId;
	Slot.LastSeenFrame = FrameCounter;
	Slot.bBound = true;
	Slot.bHandleEnabled = true;
	Slot.bParticleEnabled = bParticleEnabled;
	Slot.bGraphDirty = true;

	if (Particle && Handles.IsValidIndex(Index)) { Particle->AddConstraintHandle(Handles[Index]); }
	return Index;
}

bool FCirrovaVehicleStabilityConstraints::IsBoundToOwner(
	int32 ConstraintIndex,
	int32 OwnerId
) const
{
	return Slots.IsValidIndex(ConstraintIndex)
		&& Slots[ConstraintIndex].bBound
		&& Slots[ConstraintIndex].OwnerId == OwnerId;
}

bool FCirrovaVehicleStabilityConstraints::IsBoundToParticle(
	int32 ConstraintIndex,
	const Chaos::FGeometryParticleHandle* Particle
) const
{
	return Slots.IsValidIndex(ConstraintIndex)
		&& Slots[ConstraintIndex].bBound
		&& Slots[ConstraintIndex].Particle == Particle
		&& Particle != nullptr;
}

int32 FCirrovaVehicleStabilityConstraints::NumActiveConstraints() const
{
	int32 Count = 0;
	for (const FSlot& Slot : Slots) { if (Slot.bBound) { ++Count; } }
	return Count;
}

void FCirrovaVehicleStabilityConstraints::ReleaseConstraint(int32 ConstraintIndex)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	if (Slot.Particle && Handles.IsValidIndex(ConstraintIndex))
	{
		Slot.Particle->RemoveConstraintHandle(Handles[ConstraintIndex]);
	}

	Slot.Settings = FCirrovaVehicleStabilitySettings();
	ResetFrameOutput(Slot);
	Slot.Particle = nullptr;
	Slot.SolverBody = nullptr;
	Slot.OwnerId = INDEX_NONE;
	Slot.LastSeenFrame = -1;
	Slot.bBound = false;
	Slot.bHandleEnabled = false;
	Slot.bParticleEnabled = false;
	Slot.bGraphDirty = true;

	// 图边由下一次 AddConstraintsToGraph 依据 IsConstraintEnabled 移除。
}

void FCirrovaVehicleStabilityConstraints::BeginFrame()
{
	++FrameCounter;
}

void FCirrovaVehicleStabilityConstraints::MarkOwnerActive(int32 OwnerId)
{
	for (FSlot& Slot : Slots)
	{
		if (Slot.bBound && Slot.OwnerId == OwnerId) { Slot.LastSeenFrame = FrameCounter; }
	}
}

void FCirrovaVehicleStabilityConstraints::EndFrame()
{
	for (int32 Index = 0; Index < Slots.Num(); ++Index)
	{
		const FSlot& Slot = Slots[Index];
		if (Slot.bBound && Slot.LastSeenFrame != FrameCounter) { ReleaseConstraint(Index); }
	}
}

void FCirrovaVehicleStabilityConstraints::DetachFromSolver()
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
			Slot.Particle = nullptr;
			Slot.SolverBody = nullptr;
			Slot.Settings = FCirrovaVehicleStabilitySettings();
			Slot.OwnerId = INDEX_NONE;
			Slot.LastSeenFrame = -1;
			Slot.bBound = false;
			Slot.bHandleEnabled = false;
			Slot.bParticleEnabled = false;
			Slot.bGraphDirty = false;
			ResetFrameOutput(Slot);
		}
	}

	IslandManager = nullptr;
}

void FCirrovaVehicleStabilityConstraints::SetSettings(
	int32 ConstraintIndex,
	const FCirrovaVehicleStabilitySettings& Settings
)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	const bool bWasEnabled = IsConstraintEnabled(ConstraintIndex);

	bool bHasParticle = false;
	if (Slot.Particle)
	{
		const Chaos::FGenericParticleHandle Particle(Slot.Particle);
		bHasParticle = Particle->Handle() != nullptr && !Particle->Disabled();
	}
	Slot.Settings = Settings;
	Slot.bParticleEnabled = bHasParticle;

	const bool bNowEnabled = IsConstraintEnabled(ConstraintIndex);
	if (bNowEnabled != bWasEnabled) { Slot.bGraphDirty = true; }
	if (!bNowEnabled)
	{
		// 禁用或无效输入：清零累计冲量与帧输出，避免恢复时沿用过期状态。
		Slot.SolverBody = nullptr;
		ResetFrameOutput(Slot);
	}
}

void FCirrovaVehicleStabilityConstraints::CapturePersistentState(
	FCirrovaStabilityPersistentState& OutState
) const
{
	OutState = FCirrovaStabilityPersistentState();
	for (const FSlot& Slot : Slots)
	{
		if (!Slot.bBound) { continue; }
		if (OutState.Slots.Num() >= FCirrovaStabilityPersistentState::MaxPersistentSlots) { break; }

		FCirrovaStabilityPersistentSlot Out;
		Out.OwnerId = Slot.OwnerId;
		Out.AccumulatedImpulse = Slot.AccumulatedImpulse;
		Out.FrameCosPitchRoll = Slot.FrameResults.CosPitchRoll;
		Out.FrameAccumulatedImpulse = Slot.FrameResults.AccumulatedImpulse;
		Out.SubstepCosPitchRoll = Slot.SubstepCosPitchRoll;
		int32 Flags = static_cast<int32>(ECirrovaStabilityPersistentFlags::None);
		if (Slot.FrameResults.bLimitActive) { Flags |= static_cast<int32>(ECirrovaStabilityPersistentFlags::FrameLimitActive); }
		if (Slot.FrameResults.bSolved) { Flags |= static_cast<int32>(ECirrovaStabilityPersistentFlags::FrameSolved); }
		if (Slot.bSubstepLimitActive) { Flags |= static_cast<int32>(ECirrovaStabilityPersistentFlags::SubstepLimitActive); }
		if (Slot.bSubstepSolved) { Flags |= static_cast<int32>(ECirrovaStabilityPersistentFlags::SubstepSolved); }
		Out.Flags = Flags;
		OutState.Slots.Add(Out);
	}
}

	bool FCirrovaVehicleStabilityConstraints::RestorePersistentState(
		const FCirrovaStabilityPersistentState& InState
	)
	{
		if (InState.Version != FCirrovaStabilityPersistentState::CurrentVersion) { return false; }
		if (InState.Slots.Num() > FCirrovaStabilityPersistentState::MaxPersistentSlots) { return false; }

		TArray<int32> MatchedSlotIndices;
		MatchedSlotIndices.Init(INDEX_NONE, InState.Slots.Num());
		for (int32 InIndex = 0; InIndex < InState.Slots.Num(); ++InIndex)
		{
			const FCirrovaStabilityPersistentSlot& InSlot = InState.Slots[InIndex];
			if (!VehicleStabilityValidatePersistentSlot(InSlot)) { return false; }

			for (int32 Prev = 0; Prev < InIndex; ++Prev)
			{
				if (InState.Slots[Prev].OwnerId == InSlot.OwnerId) { return false; }
			}

			int32 FoundIndex = INDEX_NONE;
			for (int32 Index = 0; Index < Slots.Num(); ++Index)
			{
				const FSlot& Slot = Slots[Index];
				if (Slot.bBound && Slot.OwnerId == InSlot.OwnerId)
				{
					FoundIndex = Index;
					break;
				}
			}
			if (FoundIndex == INDEX_NONE) { return false; }
			MatchedSlotIndices[InIndex] = FoundIndex;
		}

		// 全部校验通过后才写入。
		for (int32 InIndex = 0; InIndex < InState.Slots.Num(); ++InIndex)
		{
			const FCirrovaStabilityPersistentSlot& InSlot = InState.Slots[InIndex];
			const int32 SlotIndex = MatchedSlotIndices[InIndex];
			if (!Slots.IsValidIndex(SlotIndex)) { return false; }
			FSlot& Slot = Slots[SlotIndex];
			Slot.AccumulatedImpulse = InSlot.AccumulatedImpulse;
			Slot.FrameResults.CosPitchRoll = InSlot.FrameCosPitchRoll;
			Slot.FrameResults.AccumulatedImpulse = InSlot.FrameAccumulatedImpulse;
			Slot.FrameResults.bLimitActive =
				(InSlot.Flags & static_cast<int32>(ECirrovaStabilityPersistentFlags::FrameLimitActive)) != 0;
			Slot.FrameResults.bSolved =
				(InSlot.Flags & static_cast<int32>(ECirrovaStabilityPersistentFlags::FrameSolved)) != 0;
			Slot.SubstepCosPitchRoll = InSlot.SubstepCosPitchRoll;
			Slot.bSubstepLimitActive =
				(InSlot.Flags & static_cast<int32>(ECirrovaStabilityPersistentFlags::SubstepLimitActive)) != 0;
			Slot.bSubstepSolved =
				(InSlot.Flags & static_cast<int32>(ECirrovaStabilityPersistentFlags::SubstepSolved)) != 0;
		}
		return true;
	}

	FCirrovaVehicleStabilityResults FCirrovaVehicleStabilityConstraints::GetResults(
		int32 ConstraintIndex
	) const
	{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return FCirrovaVehicleStabilityResults(); }
	return Slots[ConstraintIndex].FrameResults;
}

FCirrovaVehicleStabilityResults FCirrovaVehicleStabilityConstraints::ConsumeFrameResults(
	int32 ConstraintIndex
)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return FCirrovaVehicleStabilityResults(); }

	FSlot& Slot = Slots[ConstraintIndex];
	const FCirrovaVehicleStabilityResults Results = Slot.FrameResults;
	Slot.FrameResults = FCirrovaVehicleStabilityResults();
	return Results;
}

void FCirrovaVehicleStabilityConstraints::ResetFrameOutput(int32 ConstraintIndex)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }
	ResetFrameOutput(Slots[ConstraintIndex]);
}

void FCirrovaVehicleStabilityConstraints::ResetFrameOutput(FSlot& Slot)
{
	Slot.FrameResults = FCirrovaVehicleStabilityResults();
	Slot.AccumulatedImpulse = 0.0f;
	Slot.SubstepCosPitchRoll = 1.0f;
	Slot.bSubstepLimitActive = false;
	Slot.bSubstepSolved = false;
}

void FCirrovaVehicleStabilityConstraints::ResetConstraints()
{
	// 求解器关闭流程会先清空图与粒子约束列表，此处只清理容器状态，不再访问粒子。
	for (FSlot& Slot : Slots)
	{
		Slot.Settings = FCirrovaVehicleStabilitySettings();
		Slot.Particle = nullptr;
		Slot.SolverBody = nullptr;
		Slot.OwnerId = INDEX_NONE;
		Slot.LastSeenFrame = -1;
		Slot.bBound = false;
		Slot.bHandleEnabled = false;
		Slot.bParticleEnabled = false;
		Slot.bGraphDirty = false;
		ResetFrameOutput(Slot);
	}
}

void FCirrovaVehicleStabilityConstraints::PrepareTick()
{
	// 求解体指针只在当前物理步有效；步进前清空，避免休眠约束遗留悬垂指针。
	for (FSlot& Slot : Slots) { Slot.SolverBody = nullptr; }
}

void FCirrovaVehicleStabilityConstraints::UnprepareTick()
{
	for (FSlot& Slot : Slots) { Slot.SolverBody = nullptr; }
}

void FCirrovaVehicleStabilityConstraints::SetConstraintEnabled(int32 ConstraintIndex, bool bEnabled)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	Slot.bHandleEnabled = bEnabled;
	if (!IsConstraintEnabled(ConstraintIndex))
	{
		Slot.SolverBody = nullptr;
		ResetFrameOutput(Slot);
	}
	Slot.bGraphDirty = true;
}

bool FCirrovaVehicleStabilityConstraints::IsConstraintEnabled(int32 ConstraintIndex) const
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return false; }

	const FSlot& Slot = Slots[ConstraintIndex];
	return Slot.bBound
		&& Slot.bHandleEnabled
		&& Slot.bParticleEnabled
		&& Slot.Particle != nullptr
		&& Slot.Settings.bEnabled
		&& VehicleStabilityIsLimitConfigured(Slot.Settings.MaxPitchRollCos);
}

Chaos::TVec2<Chaos::FGeometryParticleHandle*> FCirrovaVehicleStabilityConstraints::
	GetConstrainedParticles(int32 ConstraintIndex) const
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return {nullptr, nullptr}; }
	return {Slots[ConstraintIndex].Particle, nullptr};
}

void FCirrovaVehicleStabilityConstraints::DisconnectConstraints(
	const TSet<Chaos::FGeometryParticleHandle*>& RemovedParticles
)
{
	for (Chaos::FGeometryParticleHandle* RemovedParticle : RemovedParticles)
	{
		if (!RemovedParticle) { continue; }

		for (Chaos::FConstraintHandle* ConstraintHandle : RemovedParticle->ParticleConstraints())
		{
			auto* Handle = ConstraintHandle
				? ConstraintHandle->As<FCirrovaVehicleStabilityConstraintHandle>()
				: nullptr;
			if (!Handle || Handle->GetContainerId() != ContainerId) { continue; }

			const int32 Index = Handle->GetConstraintIndex();
			if (!Slots.IsValidIndex(Index)) { continue; }

			FSlot& Slot = Slots[Index];
			if (Slot.Particle != RemovedParticle) { continue; }

			// 粒子正处于销毁过程：只在本容器状态中摘除，不再访问粒子。
			Slot.Particle = nullptr;
			Slot.SolverBody = nullptr;
			Slot.Settings = FCirrovaVehicleStabilitySettings();
			Slot.OwnerId = INDEX_NONE;
			Slot.LastSeenFrame = -1;
			Slot.bBound = false;
			Slot.bHandleEnabled = false;
			Slot.bParticleEnabled = false;
			Slot.bGraphDirty = true;
			ResetFrameOutput(Slot);
		}
	}
}

void FCirrovaVehicleStabilityConstraints::OnDisableParticle(
	Chaos::FGeometryParticleHandle* DisabledParticle
)
{
	if (!DisabledParticle) { return; }

	for (Chaos::FConstraintHandle* ConstraintHandle : DisabledParticle->ParticleConstraints())
	{
		auto* Handle = ConstraintHandle
			? ConstraintHandle->As<FCirrovaVehicleStabilityConstraintHandle>()
			: nullptr;
		if (!Handle || Handle->GetContainerId() != ContainerId) { continue; }

		const int32 Index = Handle->GetConstraintIndex();
		if (Slots.IsValidIndex(Index))
		{
			Slots[Index].bParticleEnabled = false;
			Slots[Index].bGraphDirty = true;
		}
		Handle->SetEnabled(false);
	}
}

void FCirrovaVehicleStabilityConstraints::OnEnableParticle(
	Chaos::FGeometryParticleHandle* EnabledParticle
)
{
	if (!EnabledParticle) { return; }

	for (Chaos::FConstraintHandle* ConstraintHandle : EnabledParticle->ParticleConstraints())
	{
		auto* Handle = ConstraintHandle
			? ConstraintHandle->As<FCirrovaVehicleStabilityConstraintHandle>()
			: nullptr;
		if (!Handle || Handle->GetContainerId() != ContainerId) { continue; }

		const int32 Index = Handle->GetConstraintIndex();
		if (Slots.IsValidIndex(Index))
		{
			Slots[Index].bParticleEnabled = true;
			Slots[Index].bGraphDirty = true;
		}
		Handle->SetEnabled(true);
	}
}

void FCirrovaVehicleStabilityConstraints::AddConstraintsToGraph(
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
			InIslandManager.AddConstraint(ContainerId, Handle, Handle->GetConstrainedParticles());
		}
		Slots[Index].bGraphDirty = false;
	}
}

void FCirrovaVehicleStabilityConstraints::AddBodies(
	const TArrayView<int32>& ConstraintIndices,
	Chaos::FSolverBodyContainer& SolverBodyContainer
)
{
	for (const int32 ConstraintIndex : ConstraintIndices)
	{
		AddBody(ConstraintIndex, SolverBodyContainer);
	}
}

void FCirrovaVehicleStabilityConstraints::AddBodies(Chaos::FSolverBodyContainer& SolverBodyContainer)
{
	for (int32 ConstraintIndex = 0; ConstraintIndex < Slots.Num(); ++ConstraintIndex)
	{
		if (IsConstraintEnabled(ConstraintIndex)) { AddBody(ConstraintIndex, SolverBodyContainer); }
	}
}

void FCirrovaVehicleStabilityConstraints::AddBody(
	int32 ConstraintIndex,
	Chaos::FSolverBodyContainer& SolverBodyContainer
)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	Slot.SolverBody = (IsConstraintEnabled(ConstraintIndex) && Slot.Particle)
		? VehicleStabilityResolveSolverBody(SolverBodyContainer, Slot.Particle)
		: nullptr;
}

void FCirrovaVehicleStabilityConstraints::GatherInput(
	const TArrayView<int32>& ConstraintIndices,
	const Chaos::FReal
)
{
	for (const int32 ConstraintIndex : ConstraintIndices) { GatherSingle(ConstraintIndex); }
}

void FCirrovaVehicleStabilityConstraints::GatherInput(const Chaos::FReal)
{
	for (int32 ConstraintIndex = 0; ConstraintIndex < Slots.Num(); ++ConstraintIndex)
	{
		if (IsConstraintEnabled(ConstraintIndex)) { GatherSingle(ConstraintIndex); }
	}
}

void FCirrovaVehicleStabilityConstraints::GatherSingle(int32 ConstraintIndex)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	// 每个求解子步重置累计冲量与子步输出；累计冲量在随后的速度迭代间保留。
	Slot.AccumulatedImpulse = 0.0f;
	Slot.SubstepCosPitchRoll = 1.0f;
	Slot.bSubstepLimitActive = false;
	Slot.bSubstepSolved = false;
}

void FCirrovaVehicleStabilityConstraints::ScatterOutput(
	const TArrayView<int32>& ConstraintIndices,
	const Chaos::FReal
)
{
	for (const int32 ConstraintIndex : ConstraintIndices) { ScatterSingle(ConstraintIndex); }
}

void FCirrovaVehicleStabilityConstraints::ScatterOutput(const Chaos::FReal)
{
	for (int32 ConstraintIndex = 0; ConstraintIndex < Slots.Num(); ++ConstraintIndex)
	{
		if (IsConstraintEnabled(ConstraintIndex)) { ScatterSingle(ConstraintIndex); }
	}
}

void FCirrovaVehicleStabilityConstraints::ScatterSingle(int32 ConstraintIndex)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	if (Slot.bSubstepSolved)
	{
		Slot.FrameResults.CosPitchRoll = Slot.SubstepCosPitchRoll;
		Slot.FrameResults.bSolved = true;
	}
	if (Slot.bSubstepLimitActive) { Slot.FrameResults.bLimitActive = true; }

	const float SubstepImpulse = FMath::IsFinite(Slot.AccumulatedImpulse)
		? FMath::Max(Slot.AccumulatedImpulse, 0.0f)
		: 0.0f;
	const float Sum = Slot.FrameResults.AccumulatedImpulse + SubstepImpulse;
	Slot.FrameResults.AccumulatedImpulse = FMath::IsFinite(Sum)
		? Sum
		: TNumericLimits<float>::Max();

	Slot.SolverBody = nullptr;
	Slot.AccumulatedImpulse = 0.0f;
	Slot.SubstepCosPitchRoll = 1.0f;
	Slot.bSubstepLimitActive = false;
	Slot.bSubstepSolved = false;
}

void FCirrovaVehicleStabilityConstraints::ApplyPositionConstraints(
	const TArrayView<int32>& ConstraintIndices,
	const Chaos::FReal,
	const int32,
	const int32 NumIterations
)
{
	for (const int32 ConstraintIndex : ConstraintIndices)
	{
		ApplyPositionSingle(ConstraintIndex, NumIterations);
	}
}

void FCirrovaVehicleStabilityConstraints::ApplyPositionConstraints(
	const Chaos::FReal,
	const int32,
	const int32 NumIterations
)
{
	for (int32 ConstraintIndex = 0; ConstraintIndex < Slots.Num(); ++ConstraintIndex)
	{
		if (IsConstraintEnabled(ConstraintIndex))
		{
			ApplyPositionSingle(ConstraintIndex, NumIterations);
		}
	}
}

void FCirrovaVehicleStabilityConstraints::ApplyVelocityConstraints(
	const TArrayView<int32>& ConstraintIndices,
	const Chaos::FReal,
	const int32,
	const int32
)
{
	for (const int32 ConstraintIndex : ConstraintIndices) { ApplyVelocitySingle(ConstraintIndex); }
}

void FCirrovaVehicleStabilityConstraints::ApplyVelocityConstraints(
	const Chaos::FReal,
	const int32,
	const int32
)
{
	for (int32 ConstraintIndex = 0; ConstraintIndex < Slots.Num(); ++ConstraintIndex)
	{
		if (IsConstraintEnabled(ConstraintIndex)) { ApplyVelocitySingle(ConstraintIndex); }
	}
}

void FCirrovaVehicleStabilityConstraints::ApplyVelocitySingle(int32 ConstraintIndex)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	if (!IsConstraintEnabled(ConstraintIndex)) { return; }

	Chaos::FSolverBody* Body = Slot.SolverBody;
	if (!Body || !Body->IsDynamic()) { return; }

	FVehicleStabilitySanitizedSettings Sanitized;
	if (!VehicleStabilitySanitizeSettings(Slot.Settings, Sanitized)) { return; }

	Chaos::FSolverVec3 VehicleUpWorld;
	if (!VehicleStabilityComputeVehicleUpWorld(*Body, Sanitized.VehicleUpLocal, VehicleUpWorld)) { return; }

	const Chaos::FSolverReal RawCosTheta =
		Chaos::FSolverVec3::DotProduct(VehicleUpWorld, Sanitized.WorldUp);
	if (!FMath::IsFinite(RawCosTheta)) { return; }
	const Chaos::FSolverReal CosTheta = FMath::Clamp(
		RawCosTheta,
		Chaos::FSolverReal(-1),
		Chaos::FSolverReal(1)
	);

	Slot.SubstepCosPitchRoll = static_cast<float>(CosTheta);
	Slot.bSubstepSolved = true;

	if (CosTheta >= Sanitized.MaxPitchRollCos) { return; }
	Slot.bSubstepLimitActive = true;

	Chaos::FSolverVec3 Axis;
	if (!VehicleStabilityComputeLimitAxis(VehicleUpWorld, Sanitized.WorldUp, Axis)) { return; }

	// 广义逆惯量 J = axisᵀ I⁻¹ axis（世界坐标，1/(kg·cm²)）。
	const Chaos::FSolverReal EffectiveInverseInertia = Chaos::FSolverVec3::DotProduct(
		Axis,
		Body->InvI() * Axis
	);
	if (!FMath::IsFinite(EffectiveInverseInertia)
		|| EffectiveInverseInertia <= Chaos::FSolverReal(KINDA_SMALL_NUMBER))
	{
		return;
	}

	const Chaos::FSolverReal OmegaAlongAxis = Chaos::FSolverVec3::DotProduct(Body->W(), Axis);
	if (!FMath::IsFinite(OmegaAlongAxis)) { return; }

	const Chaos::FSolverReal Accumulated = static_cast<Chaos::FSolverReal>(Slot.AccumulatedImpulse);
	if (!FMath::IsFinite(Accumulated) || Accumulated < Chaos::FSolverReal(0)) { return; }

	// 单边约束目标：ω·axis >= 0（阻止 cosθ 继续减小）；冲量累计值界 [0, FLT_MAX)。
	const Chaos::FSolverReal MaxImpulse = static_cast<Chaos::FSolverReal>(TNumericLimits<float>::Max());
	const Chaos::FSolverReal Desired = Accumulated
		- OmegaAlongAxis / EffectiveInverseInertia;
	if (!FMath::IsFinite(Desired)) { return; }

	const Chaos::FSolverReal Clamped = FMath::Clamp(
		Desired,
		Chaos::FSolverReal(0),
		MaxImpulse
	);
	const Chaos::FSolverReal Delta = Clamped - Accumulated;
	if (!FMath::IsFinite(Delta)) { return; }

	if (Delta != Chaos::FSolverReal(0))
	{
		// 沿 +axis 施加角冲量：Δω = I⁻¹ axis·Δλ，使 ω·axis 增大至 0 为止。
		const Chaos::FSolverVec3 AngularVelocityDelta = Body->InvI() * Axis * Delta;
		if (!VehicleStabilityIsFiniteVector(AngularVelocityDelta)) { return; }
		Body->ApplyAngularVelocityDelta(AngularVelocityDelta);
		Slot.AccumulatedImpulse = static_cast<float>(Clamped);
	}
}

void FCirrovaVehicleStabilityConstraints::ApplyPositionSingle(int32 ConstraintIndex, int32 NumIterations)
{
	if (!Slots.IsValidIndex(ConstraintIndex)) { return; }

	FSlot& Slot = Slots[ConstraintIndex];
	if (!IsConstraintEnabled(ConstraintIndex)) { return; }

	Chaos::FSolverBody* Body = Slot.SolverBody;
	if (!Body || !Body->IsDynamic()) { return; }

	FVehicleStabilitySanitizedSettings Sanitized;
	if (!VehicleStabilitySanitizeSettings(Slot.Settings, Sanitized)) { return; }

	Chaos::FSolverVec3 VehicleUpWorld;
	if (!VehicleStabilityComputeVehicleUpWorld(*Body, Sanitized.VehicleUpLocal, VehicleUpWorld)) { return; }

	const Chaos::FSolverReal RawCosTheta =
		Chaos::FSolverVec3::DotProduct(VehicleUpWorld, Sanitized.WorldUp);
	if (!FMath::IsFinite(RawCosTheta)) { return; }
	const Chaos::FSolverReal CosTheta = FMath::Clamp(
		RawCosTheta,
		Chaos::FSolverReal(-1),
		Chaos::FSolverReal(1)
	);

	Slot.SubstepCosPitchRoll = static_cast<float>(CosTheta);
	Slot.bSubstepSolved = true;

	if (CosTheta >= Sanitized.MaxPitchRollCos) { return; }
	Slot.bSubstepLimitActive = true;

	Chaos::FSolverVec3 Axis;
	if (!VehicleStabilityComputeLimitAxis(VehicleUpWorld, Sanitized.WorldUp, Axis)) { return; }

	const Chaos::FSolverReal MaxCos = FMath::Clamp(
		Sanitized.MaxPitchRollCos,
		Chaos::FSolverReal(-1),
		Chaos::FSolverReal(1)
	);
	const Chaos::FSolverReal Angle = FMath::Acos(CosTheta);
	const Chaos::FSolverReal MaxAngle = FMath::Acos(MaxCos);
	const Chaos::FSolverReal Error = Angle - MaxAngle;
	if (!FMath::IsFinite(Error) || Error <= Chaos::FSolverReal(0)) { return; }

	// 位置级小角度回正：总修正系数按位置迭代数分配，逐步压缩角度误差；
	// 使用 ApplyRotationCorrectionDelta（同时计入 CQ/DQ，不产生隐式角速度），
	// 避免与速度阶段的角速度约束重复注入。
	const int32 SafeIterations = FMath::Max(NumIterations, 1);
	const Chaos::FSolverReal IterationCount = static_cast<Chaos::FSolverReal>(SafeIterations);
	const Chaos::FSolverReal Correction = FMath::Min(
		Error * (Chaos::FSolverReal(0.2f) / IterationCount),
		Chaos::FSolverReal(0.05f) / IterationCount
	);
	if (!FMath::IsFinite(Correction) || Correction <= Chaos::FSolverReal(0)) { return; }

	const Chaos::FSolverVec3 RotationCorrection = Axis * Correction;
	if (!VehicleStabilityIsFiniteVector(RotationCorrection)) { return; }
	Body->ApplyRotationCorrectionDelta(RotationCorrection);
}
