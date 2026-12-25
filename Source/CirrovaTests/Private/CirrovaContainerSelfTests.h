#pragma once

#include <cstddef>
#include <string>
#include <vector>

/** 容器与物理核心的独立自检结果。 */
struct FCirrovaCoreSelfTestResult
{
	size_t Checks = 0;
	std::vector<std::string> Failures;
};

/** 运行核心自检；不访问 UObject/世界，可在任意环境调用。 */
FCirrovaCoreSelfTestResult RunCirrovaContainerSelfTests();
