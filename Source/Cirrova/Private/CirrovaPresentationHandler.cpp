#include "CirrovaPresentationHandler.h"

void UCirrovaPresentationHandler::OnResolve_Implementation(const FCirrovaPresentationHandlerContext& Context)
{
	(void)Context;
}

void UCirrovaPresentationHandler::OnEvaluate_Implementation(const FCirrovaPresentationHandlerContext& Context)
{
	(void)Context;
}

void UCirrovaPresentationHandler::OnRelease_Implementation(const FCirrovaPresentationHandlerContext& Context)
{
	(void)Context;
}

FString UCirrovaPresentationHandler::GetConfigSignature() const
{
	const UClass* Class = GetClass();
	return Class ? Class->GetName() : FString();
}
