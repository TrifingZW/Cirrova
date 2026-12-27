#include "CirrovaEngineCurve.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace CirrovaEngine
{
	namespace
	{
		float CurveFiniteOrZero(const float Value)
		{
			return std::isfinite(Value) ? Value : 0.0f;
		}

		/** 逐字节混入 64 位值（显式低位优先，避免依赖主机字节序）。 */
		void CurveMixBytes(uint64_t& Hash, const uint64_t Value)
		{
			constexpr uint64_t FnvPrime = 1099511628211ULL;
			for (int Index = 0; Index < 8; ++Index)
			{
				Hash ^= (Value >> (Index * 8)) & 0xFFULL;
				Hash *= FnvPrime;
			}
		}

		/** 混入 float 位模式；±0 归一化为同一表示，与 operator== 语义一致。 */
		void CurveMixFloat(uint64_t& Hash, const float Value)
		{
			uint32_t Bits = 0;
			if (Value == 0.0f)
			{
				Bits = 0;
			}
			else
			{
				std::memcpy(&Bits, &Value, sizeof(Bits));
			}
			CurveMixBytes(Hash, static_cast<uint64_t>(Bits));
		}
	}

	bool FCirrovaCurve1D::IsEmpty() const
	{
		return Points.empty();
	}

	bool FCirrovaCurve1D::Validate(std::string* OutError) const
	{
		for (size_t Index = 0; Index < Points.size(); ++Index)
		{
			const FCirrovaCurvePoint& Point = Points[Index];
			if (!std::isfinite(Point.X) || !std::isfinite(Point.Y))
			{
				if (OutError != nullptr)
				{
					*OutError = "曲线第 " + std::to_string(Index) + " 个点包含非有限值。";
				}
				return false;
			}
			if (Index > 0 && !(Point.X > Points[Index - 1].X))
			{
				if (OutError != nullptr)
				{
					*OutError = "曲线第 " + std::to_string(Index) + " 个点的 X 必须严格递增且不重复。";
				}
				return false;
			}
		}
		if (OutError != nullptr) { OutError->clear(); }
		return true;
	}

	float FCirrovaCurve1D::Evaluate(const float X, const float EmptyValue) const
	{
		if (Points.empty() || !std::isfinite(X))
		{
			// 非有限 EmptyValue 也做保护，保证返回值有限。
			return std::isfinite(EmptyValue) ? EmptyValue : 0.0f;
		}

		auto SanitizedX = [this](const size_t Index)
		{
			return CurveFiniteOrZero(Points[Index].X);
		};
		auto SanitizedY = [this](const size_t Index)
		{
			return CurveFiniteOrZero(Points[Index].Y);
		};

		if (Points.size() == 1)
		{
			return SanitizedY(0);
		}

		// 端点钳制使用 >= / <=，避免浮点误差在端点外产生外推。
		const float FirstX = SanitizedX(0);
		if (X <= FirstX) { return SanitizedY(0); }

		const size_t LastIndex = Points.size() - 1;
		const float LastX = SanitizedX(LastIndex);
		if (X >= LastX) { return SanitizedY(LastIndex); }

		for (size_t Index = 1; Index < Points.size(); ++Index)
		{
			const float NextX = SanitizedX(Index);
			if (X > NextX) { continue; }

			const float PreviousX = SanitizedX(Index - 1);
			const float PreviousY = SanitizedY(Index - 1);
			const float NextY = SanitizedY(Index);
			const double Span = static_cast<double>(NextX) - static_cast<double>(PreviousX);
			if (!std::isfinite(Span) || Span <= 0.0)
			{
				return NextY;
			}

			const double Alpha = std::clamp(
				(static_cast<double>(X) - static_cast<double>(PreviousX)) / Span,
				0.0,
				1.0
			);
			const double Value = static_cast<double>(PreviousY)
				+ (static_cast<double>(NextY) - static_cast<double>(PreviousY)) * Alpha;
			if (!std::isfinite(Value))
			{
				return NextY;
			}
			return static_cast<float>(Value);
		}
		return SanitizedY(LastIndex);
	}

	uint64_t FCirrovaCurve1D::ContentHash() const
	{
		// FNV-1a 64-bit 初始值。
		uint64_t Hash = 14695981039346656037ULL;
		CurveMixBytes(Hash, static_cast<uint64_t>(Points.size()));
		for (const FCirrovaCurvePoint& Point : Points)
		{
			CurveMixFloat(Hash, Point.X);
			CurveMixFloat(Hash, Point.Y);
		}
		return Hash;
	}

	bool FCirrovaCurve1D::operator==(const FCirrovaCurve1D& Other) const
	{
		if (Points.size() != Other.Points.size()) { return false; }
		for (size_t Index = 0; Index < Points.size(); ++Index)
		{
			if (Points[Index].X != Other.Points[Index].X || Points[Index].Y != Other.Points[Index].Y)
			{
				return false;
			}
		}
		return true;
	}

	bool FCirrovaCurve1D::operator!=(const FCirrovaCurve1D& Other) const
	{
		return !(*this == Other);
	}

	FCirrovaCurve1D FCirrovaCurve1D::FromPairs(const std::vector<std::pair<float, float>>& Pairs)
	{
		FCirrovaCurve1D Curve;
		Curve.Points.reserve(Pairs.size());
		for (const std::pair<float, float>& Pair : Pairs)
		{
			FCirrovaCurvePoint Point;
			Point.X = Pair.first;
			Point.Y = Pair.second;
			Curve.Points.push_back(Point);
		}
		return Curve;
	}
}
