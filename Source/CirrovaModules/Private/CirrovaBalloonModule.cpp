#include "CirrovaBalloonModule.h"

#include "CirrovaMountedForce.h"
#include "CirrovaModuleRegistry.h"

namespace
{
	// 参数：LiftN（N）。

	const FName LiftParameter(TEXT("LiftN"));
	constexpr float DefaultLiftN = 0.0f;
	constexpr float MaxLiftN = 1.0e7f;

	bool IsBalloonTriggered(const FCirrovaModuleContext& Context)
	{
		const FCirrovaModulePortSample* Sample = Context.FindSignalInput(FName(TEXT("Trigger")));
		if (!Sample || !Sample->bValid || !FMath::IsFinite(Sample->Value)) { return false; }
		return FMath::Clamp(Sample->Value, 0.0f, 1.0f) > 0.5f;
	}

	/** 触发时在安装点沿世界 +Z 施加恒定升力。 */
	class FBalloonModule final : public FCirrovaModuleExecutor
	{
	public:
		explicit FBalloonModule(const FCirrovaModuleConfig& Config)
			: Mount(Config)
			, LiftN(FCirrovaMountedForce::ClampParameter(Config, LiftParameter, DefaultLiftN, 0.0f, MaxLiftN))
		{
		}

		virtual void PreSolve(
			const FCirrovaModuleContext& Context,
			FCirrovaCommandBuffer& Commands
		) override
		{
			if (!IsBalloonTriggered(Context) || LiftN <= 0.0f || !FCirrovaMountedForce::IsUsableStep(Context))
			{
				return;
			}
			Mount.TrySubmit(Context, Commands, FVector::UpVector * LiftN);
		}

		virtual void Reset() override {}

		virtual FString GetDebugString() const override
		{
			return FString::Printf(TEXT("balloon %.0f N"), LiftN);
		}

	private:
		FCirrovaMountedForce Mount;
		float LiftN = 0.0f;
	};
}

void RegisterCirrovaBalloonModule(FCirrovaModuleRegistry& Registry)
{
	FCirrovaModuleTypeDescriptor Descriptor =
		FCirrovaModuleTypeDescriptor::SignalEffector(FName(TEXT("Balloon")), 3ULL);
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		LiftParameter, DefaultLiftN, 0.0f, MaxLiftN, TEXT("N")));

	Registry.Register(
		Descriptor,
		[](const FCirrovaModuleConfig& Config) -> TUniquePtr<FCirrovaModuleExecutor>
		{
			return MakeUnique<FBalloonModule>(Config);
		}
	);
}
