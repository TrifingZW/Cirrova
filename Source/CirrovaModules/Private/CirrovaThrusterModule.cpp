#include "CirrovaThrusterModule.h"

#include "CirrovaModuleRegistry.h"
#include "CirrovaMountedThrust.h"

namespace
{
	class FThrusterModule final : public FCirrovaModuleExecutor
	{
	public:
		explicit FThrusterModule(const FCirrovaModuleConfig& Config)
			: Thrust(Config)
		{
		}

		virtual void PreSolve(const FCirrovaModuleContext& Context, FCirrovaCommandBuffer& Commands) override
		{
			if (Context.bTriggered && FMath::IsFinite(Context.DeltaTime) && Context.DeltaTime > 0.0f)
			{
				Thrust.Apply(Context, Commands);
			}
		}

	private:
		FCirrovaMountedThrust Thrust;
	};
}

void RegisterCirrovaThrusterModule(FCirrovaModuleRegistry& Registry)
{
	FCirrovaModuleTypeDescriptor Descriptor =
		FCirrovaModuleTypeDescriptor::SignalEffector(FName(TEXT("Thruster")), 2ULL);
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		FName(TEXT("ThrustN")), 0.0f, 0.0f, 1.0e7f, TEXT("N")));

	Registry.Register(
		Descriptor,
		[](const FCirrovaModuleConfig& Config) -> TUniquePtr<FCirrovaModuleExecutor>
		{
			return MakeUnique<FThrusterModule>(Config);
		}
	);
}
