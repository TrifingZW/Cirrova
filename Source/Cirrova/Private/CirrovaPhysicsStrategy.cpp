#include "CirrovaPhysicsStrategy.h"

FString UCirrovaPhysicsStrategy::GetDebugName() const
{
	return GetClass() ? GetClass()->GetName() : FString();
}
