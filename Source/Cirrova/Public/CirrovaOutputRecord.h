#pragma once

#include "CoreMinimal.h"

/**
 * 输出帧插值时间辅助（纯函数，供调度器与 CORE 自检共用）。
 *
 * 约定：Prev/Next 为相邻两次物理输出携带的 Sim InternalTime（秒），
 * ResultsTime 为求解器物理结果时间，AsyncDeltaSeconds 为当前物理步长。
 * 分母 <= 0、输入非有限或时间相等时返回 0，不产生 NaN/跳变。
 */
namespace CirrovaOutput
{
	inline float ComputeInterpolationAlpha(
		const float PreviousInternalTime,
		const float NextInternalTime,
		const float ResultsTime,
		const float AsyncDeltaSeconds
	)
	{
		if (!FMath::IsFinite(PreviousInternalTime) || !FMath::IsFinite(NextInternalTime)
			|| !FMath::IsFinite(ResultsTime) || !FMath::IsFinite(AsyncDeltaSeconds))
		{
			return 0.0f;
		}
		const float Denominator = NextInternalTime - PreviousInternalTime;
		if (!(Denominator > KINDA_SMALL_NUMBER)) { return 0.0f; }
		const float RenderTime = ResultsTime - AsyncDeltaSeconds;
		return FMath::Clamp((RenderTime - PreviousInternalTime) / Denominator, 0.0f, 1.0f);
	}
}
