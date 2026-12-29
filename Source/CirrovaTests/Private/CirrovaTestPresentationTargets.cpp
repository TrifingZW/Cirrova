#include "CirrovaTestPresentationTargets.h"

#include "Components/AudioComponent.h"
#include "Components/SceneComponent.h"
#include "GameFramework/Actor.h"

namespace
{
	FName ResolvePresentationBindingKey(const FName BindingName)
	{
		return BindingName.IsNone() ? NAME_None : BindingName;
	}
}

void UCirrovaTestPresentationTarget::OnPresentationSample_Implementation(const FCirrovaPresentationSample& Sample)
{
	const FName Key = ResolvePresentationBindingKey(Sample.BindingName);

	++SampleCount;
	LastBindingName = Key;
	LastSample = Sample;

	SamplesByBinding.Add(Key, Sample);
	ValuesByBinding.Add(Key, Sample.Value);

	int32& BindingCount = CountsByBinding.FindOrAdd(Key);
	++BindingCount;
	if (BindingCount == 1)
	{
		FirstSampleTimeByBinding.Add(Key, Sample.TimeSeconds);
	}
	LastSampleTimeByBinding.Add(Key, Sample.TimeSeconds);
}

void UCirrovaTestPresentationTarget::ResetSamples()
{
	SampleCount = 0;
	LastBindingName = NAME_None;
	LastSample = FCirrovaPresentationSample();

	SamplesByBinding.Reset();
	ValuesByBinding.Reset();
	CountsByBinding.Reset();
	FirstSampleTimeByBinding.Reset();
	LastSampleTimeByBinding.Reset();
}

bool UCirrovaTestPresentationTarget::GetSample(
	const FName BindingName,
	FCirrovaPresentationSample& Out
) const
{
	const FCirrovaPresentationSample* Found = SamplesByBinding.Find(
		ResolvePresentationBindingKey(BindingName)
	);
	if (!Found) { return false; }
	Out = *Found;
	return true;
}

float UCirrovaTestPresentationTarget::GetValue(const FName BindingName, const float Fallback) const
{
	const float* Found = ValuesByBinding.Find(ResolvePresentationBindingKey(BindingName));
	return Found ? *Found : Fallback;
}

int32 UCirrovaTestPresentationTarget::GetSampleCount() const
{
	return SampleCount;
}

namespace CirrovaTestPresentation
{
	USceneComponent* AddVisualTarget(
		AActor* Owner,
		USceneComponent* Parent,
		const FName Name,
		const FTransform& RelativeTransform
	)
	{
		if (!IsValid(Owner) || Name.IsNone()) { return nullptr; }

		USceneComponent* Component = NewObject<USceneComponent>(Owner, Name);
		if (!IsValid(Component)) { return nullptr; }

		Component->SetMobility(EComponentMobility::Movable);
		if (IsValid(Parent)) { Component->SetupAttachment(Parent); }
		Component->SetRelativeTransform(RelativeTransform);
		Component->RegisterComponent();
		if (!IsValid(Component)) { return nullptr; }

		if (!Component->GetRelativeTransform().Equals(RelativeTransform, UE_KINDA_SMALL_NUMBER))
		{
			Component->SetRelativeTransform(RelativeTransform);
		}
		return Component;
	}

	UAudioComponent* AddAudioTarget(AActor* Owner, USceneComponent* Parent, const FName Name)
	{
		if (!IsValid(Owner) || Name.IsNone()) { return nullptr; }

		UAudioComponent* Component = NewObject<UAudioComponent>(Owner, Name);
		if (!IsValid(Component)) { return nullptr; }

		Component->bAutoActivate = false;
		if (IsValid(Parent)) { Component->SetupAttachment(Parent); }
		Component->RegisterComponent();
		return IsValid(Component) ? Component : nullptr;
	}

	UCirrovaTestPresentationTarget* AddCustomTarget(AActor* Owner, const FName Name)
	{
		if (!IsValid(Owner) || Name.IsNone()) { return nullptr; }

		UCirrovaTestPresentationTarget* Target = NewObject<UCirrovaTestPresentationTarget>(Owner, Name);
		return IsValid(Target) ? Target : nullptr;
	}
}
