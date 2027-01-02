#include "CirrovaModuleDetails.h"

#include "CirrovaModule.h"
#include "DetailLayoutBuilder.h"

TSharedRef<IDetailCustomization> FCirrovaModuleDetails::MakeInstance()
{
	return MakeShared<FCirrovaModuleDetails>();
}

void FCirrovaModuleDetails::CustomizeDetails(IDetailLayoutBuilder& DetailBuilder)
{
	TArray<TWeakObjectPtr<UObject>> Objects;
	DetailBuilder.GetObjectsBeingCustomized(Objects);
	for (const TWeakObjectPtr<UObject>& Object : Objects)
	{
		// 类默认值视图需要完整的身份与契约字段；只有模块实例才隐藏。
		if (const UObject* Instance = Object.Get())
		{
			if (Instance->IsTemplate())
			{
				return;
			}
		}
	}

	DetailBuilder.HideCategory(FName(TEXT("身份")));
	DetailBuilder.HideCategory(FName(TEXT("契约")));
	DetailBuilder.HideProperty(GET_MEMBER_NAME_CHECKED(UCirrovaModule, PhysicsStrategyClass));
}
