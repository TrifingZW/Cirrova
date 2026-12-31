#include "CirrovaUmbrellaModule.h"

#include "CirrovaMountedForce.h"
#include "CirrovaModuleRegistry.h"

namespace
{
	// 参数：DragAreaM2（m²，等效面积×阻力系数）、AirDensityKgM3（kg/m³）。

	const FName DragAreaParameter(TEXT("DragAreaM2"));
	const FName AirDensityParameter(TEXT("AirDensityKgM3"));
	constexpr float DefaultDragAreaM2 = 1.0f;
	constexpr float MaxDragAreaM2 = 1.0e4f;
	constexpr float DefaultAirDensityKgM3 = 1.225f;
	constexpr float MaxAirDensityKgM3 = 100.0f;
	constexpr float MinSpeedMps = 0.01f;

	bool IsUmbrellaTriggered(const FCirrovaModuleContext& Context)
	{
		const FCirrovaModulePortSample* Sample = Context.FindSignalInput(FName(TEXT("Trigger")));
		if (!Sample || !Sample->bValid || !FMath::IsFinite(Sample->Value)) { return false; }
		return FMath::Clamp(Sample->Value, 0.0f, 1.0f) > 0.5f;
	}

	/** 触发时在安装点施加与底盘线速度反向的二次空气阻力。 */
	class FUmbrellaModule final : public FCirrovaModuleExecutor
	{
	public:
		explicit FUmbrellaModule(const FCirrovaModuleConfig& Config)
			: Mount(Config)
			, DragAreaM2(FCirrovaMountedForce::ClampParameter(
				Config, DragAreaParameter, DefaultDragAreaM2, 0.0f, MaxDragAreaM2))
			, AirDensityKgM3(FCirrovaMountedForce::ClampParameter(
				Config, AirDensityParameter, DefaultAirDensityKgM3, 0.0f, MaxAirDensityKgM3))
		{
		}

		virtual void PreSolve(
			const FCirrovaModuleContext& Context,
			FCirrovaCommandBuffer& Commands
		) override
		{
			if (!IsUmbrellaTriggered(Context) || DragAreaM2 <= 0.0f || AirDensityKgM3 <= 0.0f
				|| !FCirrovaMountedForce::IsUsableStep(Context))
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

			Mount.TrySubmit(Context, Commands, -Direction * MagnitudeN);
		}

		virtual FString GetDebugString() const override
		{
			return FString::Printf(TEXT("umbrella A %.2f m2 rho %.3f"), DragAreaM2, AirDensityKgM3);
		}

	private:
		FCirrovaMountedForce Mount;
		float DragAreaM2 = 1.0f;
		float AirDensityKgM3 = 1.225f;
	};
}

void RegisterCirrovaUmbrellaModule(FCirrovaModuleRegistry& Registry)
{
	FCirrovaModuleTypeDescriptor Descriptor =
		FCirrovaModuleTypeDescriptor::SignalEffector(FName(TEXT("Umbrella")), 4ULL);
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		DragAreaParameter, DefaultDragAreaM2, 0.0f, MaxDragAreaM2, TEXT("m^2"),
		TEXT("等效面积×阻力系数")));
	Descriptor.Parameters.Add(FCirrovaParameterSchema(
		AirDensityParameter, DefaultAirDensityKgM3, 0.0f, MaxAirDensityKgM3, TEXT("kg/m^3")));

	Registry.Register(
		Descriptor,
		[](const FCirrovaModuleConfig& Config) -> TUniquePtr<FCirrovaModuleExecutor>
		{
			return MakeUnique<FUmbrellaModule>(Config);
		}
	);
}
