#pragma once

#include "CoreMinimal.h"
#include "CirrovaAuthoring.h"

namespace CirrovaEditor
{
	/** 在空模块图上生成显式四轮模块图；失败时恢复会话原有快照。 */
	bool BuildDefaultFourWheelGraph(CirrovaAuthoring::FCirrovaAuthoringSession& Session, FString& OutError);
}
