#include "CirrovaTestScenarios.h"

#include "CirrovaContainerSelfTests.h"
#include "Containers/StringConv.h"

namespace
{
	/** CORE：容器与物理核心的独立自检，不创建或查询场景世界。 */
	class FCoreSelfTestScenario final : public FCirrovaTestScenario
	{
	public:
		FCoreSelfTestScenario() : FCirrovaTestScenario(TEXT("CORE"), 10.0f) {}

	protected:
		void OnBegin(FCirrovaTestHarness&) override
		{
			const FCirrovaCoreSelfTestResult SelfTest = RunCirrovaContainerSelfTests();
			for (const std::string& Failure : SelfTest.Failures)
			{
				AddFailure(FString(UTF8_TO_TCHAR(Failure.c_str())));
			}
			Complete(FString::Printf(TEXT("核心自检 %d 项通过"), static_cast<int32>(SelfTest.Checks)));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateCoreSelfTestScenario()
{
	return MakeUnique<FCoreSelfTestScenario>();
}
