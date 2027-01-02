#pragma once

#include "CirrovaModule.h"
#include "CirrovaSimulationKernels.h"
#include "CirrovaSimulationTypes.h"
#include "Curves/CurveFloat.h"

#include <algorithm>
#include <vector>

namespace CirrovaModuleInternal
{
	inline std::vector<CirrovaSimulation::FPortDescriptor> ToKernelPorts(const TArray<FCirrovaModulePortDecl>& Ports)
	{
		std::vector<CirrovaSimulation::FPortDescriptor> Result;
		Result.reserve(static_cast<size_t>(Ports.Num()));
		for (const FCirrovaModulePortDecl& Decl : Ports)
		{
			const FString Name = Decl.Name.ToString();
			CirrovaSimulation::FPortDescriptor Descriptor;
			Descriptor.Name = std::string(TCHAR_TO_UTF8(*Name));
			Descriptor.Domain = Decl.Domain;
			Descriptor.Direction = Decl.Direction;
			Descriptor.MaxConnections = static_cast<uint32_t>(FMath::Max(Decl.MaxConnections, 0));
			Result.push_back(std::move(Descriptor));
		}
		return Result;
	}

	inline FString KernelPortNameToString(const CirrovaSimulation::FPortDescriptor& Port)
	{
		return FString(UTF8_TO_TCHAR(Port.Name.c_str()));
	}

	inline std::vector<CirrovaSimulation::FTorqueCurvePoint> ConvertCurve(
		const FRuntimeFloatCurve& Curve,
		const bool bUseLinearDefault
	)
	{
		std::vector<CirrovaSimulation::FTorqueCurvePoint> Points;
		if (const FRichCurve* RichCurve = Curve.GetRichCurveConst())
		{
			for (const auto& Key : RichCurve->Keys)
			{
				CirrovaSimulation::FTorqueCurvePoint Point;
				Point.SpeedRatio = static_cast<float>(Key.Time);
				Point.TorqueScale = static_cast<float>(Key.Value);
				if (FMath::IsFinite(Point.SpeedRatio) && FMath::IsFinite(Point.TorqueScale))
				{
					Points.push_back(Point);
				}
			}
		}
		std::stable_sort(Points.begin(), Points.end(), [](const CirrovaSimulation::FTorqueCurvePoint& Left, const CirrovaSimulation::FTorqueCurvePoint& Right)
		{
			return Left.SpeedRatio < Right.SpeedRatio;
		});
		if (Points.empty() && bUseLinearDefault)
		{
			Points.push_back(CirrovaSimulation::FTorqueCurvePoint{ 0.0f, 1.0f });
			Points.push_back(CirrovaSimulation::FTorqueCurvePoint{ 1.0f, 0.0f });
		}
		return Points;
	}

	inline std::vector<float> ToFloatVector(const TArray<float>& Values)
	{
		std::vector<float> Result;
		Result.reserve(static_cast<size_t>(Values.Num()));
		for (const float Value : Values)
		{
			Result.push_back(Value);
		}
		return Result;
	}
}
