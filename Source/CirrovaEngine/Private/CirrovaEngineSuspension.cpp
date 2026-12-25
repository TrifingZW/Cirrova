#include "CirrovaEngineSuspension.h"

#include <cmath>

namespace CirrovaEngine
{
	float SuspensionNormalForce(
		const float Stiffness,
		const float Damping,
		const float Compression,
		const float CompressionVelocity
	)
	{
		const float Force = Stiffness * Compression + Damping * CompressionVelocity;
		return std::fmax(Force, 0.0f);
	}

	float AntiRollForce(const float Stiffness, const float CompressionA, const float CompressionB)
	{
		if (!std::isfinite(Stiffness) || Stiffness <= 0.0f
			|| !std::isfinite(CompressionA) || !std::isfinite(CompressionB))
		{
			return 0.0f;
		}
		return Stiffness * (CompressionA - CompressionB);
	}
}
