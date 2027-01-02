#pragma once

#include "CirrovaSimulationKernels.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace CirrovaSimulation
{
	namespace Detail
	{
		/** 非负有限值清洗：非有限或负值回退 0。 */
		inline float SanitizeNonNegativeFinite(const float Value)
		{
			return std::isfinite(Value) ? std::fmax(Value, 0.0f) : 0.0f;
		}

		/** 构造端口描述符；各内置内核的端口命名与方向声明共用。 */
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

		/** 清洗扭矩曲线：丢弃非有限点，归一化到 [0,1] 并按转速比稳定排序。 */
		inline std::vector<FTorqueCurvePoint> SanitizeTorqueCurve(std::vector<FTorqueCurvePoint> Points)
		{
			std::vector<FTorqueCurvePoint> Result;
			Result.reserve(Points.size());
			for (FTorqueCurvePoint Point : Points)
			{
				if (!std::isfinite(Point.SpeedRatio) || !std::isfinite(Point.TorqueScale)) { continue; }
				Point.SpeedRatio = std::clamp(Point.SpeedRatio, 0.0f, 1.0f);
				Point.TorqueScale = std::clamp(Point.TorqueScale, 0.0f, 1.0f);
				Result.push_back(Point);
			}
			std::stable_sort(Result.begin(), Result.end(), [](const FTorqueCurvePoint& Left, const FTorqueCurvePoint& Right)
			{
				return Left.SpeedRatio < Right.SpeedRatio;
			});
			return Result;
		}

		/** 在已清洗、非空的曲线上按转速比线性插值。 */
		inline float SampleTorqueCurve(const std::vector<FTorqueCurvePoint>& Curve, const float SpeedRatio)
		{
			const float Epsilon = std::numeric_limits<float>::epsilon();
			const float Ratio = std::isfinite(SpeedRatio) ? std::clamp(SpeedRatio, 0.0f, 1.0f) : 0.0f;
			if (Curve.size() == 1) { return Curve[0].TorqueScale; }

			FTorqueCurvePoint Previous = Curve[0];
			for (size_t Index = 1; Index < Curve.size(); ++Index)
			{
				const FTorqueCurvePoint& Point = Curve[Index];
				if (Ratio <= Point.SpeedRatio)
				{
					const float Width = Point.SpeedRatio - Previous.SpeedRatio;
					if (Width <= Epsilon) { return Point.TorqueScale; }
					const float T = std::clamp((Ratio - Previous.SpeedRatio) / Width, 0.0f, 1.0f);
					return Previous.TorqueScale + (Point.TorqueScale - Previous.TorqueScale) * T;
				}
				Previous = Point;
			}
			return Curve.back().TorqueScale;
		}
	}
}
