#include "CirrovaContainerTypes.h"

#include <array>
#include <cmath>

namespace CirrovaContainer
{
	namespace
	{
		std::array<float, 4> QuatConjugate(const float (&Q)[4])
		{
			return {-Q[0], -Q[1], -Q[2], Q[3]};
		}

		std::array<float, 4> QuatMul(const float (&A)[4], const float (&B)[4])
		{
			const float Ax = A[0], Ay = A[1], Az = A[2], Aw = A[3];
			const float Bx = B[0], By = B[1], Bz = B[2], Bw = B[3];
			return {
				Aw * Bx + Ax * Bw + Ay * Bz - Az * By,
				Aw * By - Ax * Bz + Ay * Bw + Az * Bx,
				Aw * Bz + Ax * By - Ay * Bx + Az * Bw,
				Aw * Bw - Ax * Bx - Ay * By - Az * Bz,
			};
		}

		std::array<float, 3> QuatRotate(const float* Q, const std::array<float, 3>& V)
		{
			const float X = Q[0], Y = Q[1], Z = Q[2], W = Q[3];
			const std::array<float, 3> Cross = {
				2.0f * (Y * V[2] - Z * V[1]),
				2.0f * (Z * V[0] - X * V[2]),
				2.0f * (X * V[1] - Y * V[0]),
			};
			return {
				V[0] + W * Cross[0] + (Y * Cross[2] - Z * Cross[1]),
				V[1] + W * Cross[1] + (Z * Cross[0] - X * Cross[2]),
				V[2] + W * Cross[2] + (X * Cross[1] - Y * Cross[0]),
			};
		}
	}

	FFrame FFrame::Identity()
	{
		return FFrame{};
	}

	FFrame FFrame::FromTranslation(const float (&InTranslation)[3])
	{
		FFrame Frame;
		for (int32_t Index = 0; Index < 3; ++Index) { Frame.Translation[Index] = InTranslation[Index]; }
		Frame.Rotation[0] = 0.0f;
		Frame.Rotation[1] = 0.0f;
		Frame.Rotation[2] = 0.0f;
		Frame.Rotation[3] = 1.0f;
		return Frame;
	}

	FFrame FFrame::Inverse() const
	{
		const std::array<float, 4> Conjugate = QuatConjugate(Rotation);
		const std::array<float, 3> Negated = {-Translation[0], -Translation[1], -Translation[2]};
		const std::array<float, 3> Rotated = QuatRotate(Conjugate.data(), Negated);
		FFrame Result;
		for (int32_t Index = 0; Index < 3; ++Index) { Result.Translation[Index] = Rotated[Index]; }
		for (int32_t Index = 0; Index < 4; ++Index) { Result.Rotation[Index] = Conjugate[Index]; }
		return Result;
	}

	FFrame FFrame::Then(const FFrame& Other) const
	{
		const std::array<float, 3> OtherTranslation = {Other.Translation[0], Other.Translation[1], Other.Translation[2]};
		const std::array<float, 3> Rotated = QuatRotate(Rotation, OtherTranslation);
		const std::array<float, 4> ResultRotation = QuatMul(Rotation, Other.Rotation);
		FFrame Result;
		for (int32_t Index = 0; Index < 3; ++Index)
		{
			Result.Translation[Index] = Translation[Index] + Rotated[Index];
		}
		for (int32_t Index = 0; Index < 4; ++Index) { Result.Rotation[Index] = ResultRotation[Index]; }
		return Result;
	}

	bool FFrame::operator==(const FFrame& Other) const
	{
		for (int32_t Index = 0; Index < 3; ++Index)
		{
			if (Translation[Index] != Other.Translation[Index]) { return false; }
		}
		for (int32_t Index = 0; Index < 4; ++Index)
		{
			if (Rotation[Index] != Other.Rotation[Index]) { return false; }
		}
		return true;
	}
}
