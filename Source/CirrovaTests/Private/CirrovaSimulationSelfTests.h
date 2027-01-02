#pragma once

#include <cstddef>
#include <string>
#include <vector>

/** CirrovaSimulation 内核与直接编译的独立自检结果。 */
struct FCirrovaSimulationSelfTestResult
{
	size_t Checks = 0;
	std::vector<std::string> Failures;
};

/** 运行核心自检；不访问 UObject/世界，可在任意环境调用。 */
FCirrovaSimulationSelfTestResult RunCirrovaSimulationSelfTests();
