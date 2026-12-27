#pragma once

#include "CirrovaContainerUnits.h"

#include <cmath>

namespace CirrovaContainer
{
	namespace Detail
	{
		/** 非负有限值清洗：非有限或负值回退 0。 */
		inline float SanitizeNonNegativeFinite(const float Value)
		{
			return std::isfinite(Value) ? std::fmax(Value, 0.0f) : 0.0f;
		}

		/** 构造端口描述符；各内置单元的端口命名与方向声明共用。 */
		inline FPortDescriptor MakePortDescriptor(
			const char* Name,
			const EDomain Domain,
			const EDirection Direction,
			const uint32_t MaxConnections = 1
		)
		{
			FPortDescriptor Descriptor;
			Descriptor.Name = Name;
			Descriptor.Domain = Domain;
			Descriptor.Direction = Direction;
			Descriptor.MaxConnections = MaxConnections;
			return Descriptor;
		}
	}
}
