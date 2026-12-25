#pragma once

#ifndef CIRROVAENGINE_API
#define CIRROVAENGINE_API
#endif

namespace CirrovaEngine
{
	/** 由压缩量与压缩速度计算悬挂法向力，只推不拉；非有限结果按 0 处理。 */
	CIRROVAENGINE_API float SuspensionNormalForce(
		float Stiffness,
		float Damping,
		float Compression,
		float CompressionVelocity
	);

	/** 由两侧悬挂压缩量计算附加在 A 侧的法向力（N），B 侧取反；非有限输入或非正刚度返回 0。 */
	CIRROVAENGINE_API float AntiRollForce(
		float Stiffness,
		float CompressionA,
		float CompressionB
	);
}
