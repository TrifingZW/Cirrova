#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace CirrovaEngine
{
	/** 一维分段线性曲线点：X 为横坐标（业务单位由调用方定义），Y 为采样值。 */
	struct FCirrovaCurvePoint
	{
		float X = 0.0f;
		float Y = 0.0f;
	};

	/**
	 * 一维分段线性曲线（纯模型，无 UE 依赖）。
	 *
	 * 边界约定：
	 * - 空曲线合法，由调用方在 Evaluate 中显式声明 EmptyValue；
	 * - 单点曲线合法，等价于常值曲线；
	 * - 点必须有限且 X 严格递增；Validate 拒绝不合法输入并给出可读原因；
	 * - Evaluate 对范围外输入钳制端点 Y，内部线性插值，结果做有限性保护；
	 * - 内容哈希与相等比较仅依赖点内容，与容器地址/UE 类型无关。
	 */
	struct CIRROVAENGINE_API FCirrovaCurve1D
	{
		std::vector<FCirrovaCurvePoint> Points;

		/** 曲线是否无任何点。 */
		bool IsEmpty() const;

		/**
		 * 校验曲线：每个点 X/Y 必须有限，且 X 严格递增。
		 * 空曲线与单点曲线合法。失败时写入中文原因并返回 false；成功时清空 OutError。
		 */
		bool Validate(std::string* OutError = nullptr) const;

		/**
		 * 采样曲线：空曲线或 X 非有限返回 EmptyValue（非有限 EmptyValue 按 0 保护）；
		 * 单点返回该点 Y；范围外钳制端点 Y；内部线性插值（double 中间计算）。
		 * 任何非有限结果回退到端点/0，保证返回值有限。
		 */
		float Evaluate(float X, float EmptyValue = 0.0f) const;

		/** 按点内容计算稳定的 64 位 FNV-1a 哈希（不依赖 UE）。 */
		uint64_t ContentHash() const;

		/** 按点内容比较（顺序敏感；NaN 视为不相等）。 */
		bool operator==(const FCirrovaCurve1D& Other) const;

		bool operator!=(const FCirrovaCurve1D& Other) const;

		/** 由 (X, Y) 点对构造曲线，保持输入顺序（不做排序/过滤，交由 Validate 校验）。 */
		static FCirrovaCurve1D FromPairs(const std::vector<std::pair<float, float>>& Pairs);
	};
}
