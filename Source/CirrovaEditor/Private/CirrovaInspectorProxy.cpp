#include "CirrovaInspectorProxy.h"

#include "CirrovaEditorController.h"
#include "UObject/UnrealType.h"

void UCirrovaInspectorProxy::PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent)
{
	if (bSyncingFromController)
	{
		return;
	}
	Super::PostEditChangeProperty(PropertyChangedEvent);
	if (!Controller)
	{
		return;
	}

	const FName PropertyName = PropertyChangedEvent.GetPropertyName();
	const FName MemberPropertyName = PropertyChangedEvent.GetMemberPropertyName();
	if (PropertyName == GET_MEMBER_NAME_CHECKED(UCirrovaInspectorProxy, LocalTransform)
		|| MemberPropertyName == GET_MEMBER_NAME_CHECKED(UCirrovaInspectorProxy, LocalTransform))
	{
		Controller->SetModuleTransform(StableId, LocalTransform);
	}
	else if (PropertyName == GET_MEMBER_NAME_CHECKED(UCirrovaInspectorProxy, bEnabled)
		|| MemberPropertyName == GET_MEMBER_NAME_CHECKED(UCirrovaInspectorProxy, bEnabled))
	{
		Controller->SetModuleEnabled(StableId, bEnabled);
	}
}
