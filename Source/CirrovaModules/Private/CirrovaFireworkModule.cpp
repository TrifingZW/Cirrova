#include "CirrovaFireworkModule.h"

#include "CirrovaMountedThrust.h"
#include "CirrovaModuleRegistry.h"

namespace
{
	// 参数：ThrustN（N）、DurationSeconds（s）、StartDelaySeconds（s）、AutoTrigger（0/1）。

	const FName DurationParameter(TEXT("DurationSeconds"));
	const FName StartDelayParameter(TEXT("StartDelaySeconds"));
	const FName AutoTriggerParameter(TEXT("AutoTrigger"));

	bool IsFireworkTriggered(const FCirrovaModuleContext& Context)
	{
		const FCirrovaModulePortSample* Sample = Context.FindSignalInput(FName(TEXT("Trigger")));
		if (!Sample || !Sample->bValid || !FMath::IsFinite(Sample->Value)) { return false; }
		return FMath::Clamp(Sample->Value, 0.0f, 1.0f) > 0.5f;
	}

	/** 一次性推力效应器：沿本地 X 轴在持续时间内施加恒定力。 */
	class FFireworkModule final : public FCirrovaModuleExecutor
	{
	public:
		explicit FFireworkModule(const FCirrovaModuleConfig& Config)
			: Thrust(Config)
			, DurationSeconds(FMath::Clamp(Config.GetParameter(DurationParameter, 1.0f), 0.01f, 60.0f))
			, StartDelaySeconds(FMath::Clamp(Config.GetParameter(StartDelayParameter, 0.0f), 0.0f, 60.0f))
			, bAutoTrigger(Config.GetParameter(AutoTriggerParameter, 0.0f) > 0.5f)
		{
		}

		virtual void PreSolve(
			const FCirrovaModuleContext& Context,
			FCirrovaCommandBuffer& Commands
		) override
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
				if (!bAutoTrigger && !IsFireworkTriggered(Context))
				{
					return;
				}
				if (bAutoTrigger)
				{
					const double Wait = FMath::Min(AvailableSeconds, StartDelaySeconds - ElapsedSeconds);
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

			// The solver integrates this force over the whole step, not just the burn interval.
			const double BurnSeconds = FMath::Min(AvailableSeconds, DurationSeconds - ActiveElapsedSeconds);
			const bool bHasThrust = Thrust.Apply(Context, Commands, BurnSeconds / Context.DeltaTime);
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
		FCirrovaMountedThrust Thrust;
		float DurationSeconds = 1.0f;
		float StartDelaySeconds = 0.0f;
		bool bAutoTrigger = false;

		double ElapsedSeconds = 0.0;
		double ActiveElapsedSeconds = 0.0;
		bool bHasFired = false;
		bool bActive = false;
	};
}

void RegisterCirrovaFireworkModule(FCirrovaModuleRegistry& Registry)
{
	FCirrovaModuleTypeDescriptor Descriptor =
		FCirrovaModuleTypeDescriptor::SignalEffector(FName(TEXT("Firework")), 1ULL);
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		FName(TEXT("ThrustN")), 0.0f, 0.0f, 1.0e7f, TEXT("N"), TEXT("推力大小")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		DurationParameter, 1.0f, 0.01f, 60.0f, TEXT("s")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		StartDelayParameter, 0.0f, 0.0f, 60.0f, TEXT("s")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		AutoTriggerParameter, 0.0f, 0.0f, 1.0f, TEXT(""), TEXT("0 为手动触发，1 为自动触发")));

	Registry.Register(
		Descriptor,
		[](const FCirrovaModuleConfig& Config) -> TUniquePtr<FCirrovaModuleExecutor>
		{
			return MakeUnique<FFireworkModule>(Config);
		}
	);
}
