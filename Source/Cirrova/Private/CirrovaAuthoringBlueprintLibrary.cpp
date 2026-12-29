#include "CirrovaAuthoringBlueprintLibrary.h"

#include "CirrovaAuthoring.h"
#include "CirrovaAuthoringSessionBlueprint.h"
#include "CirrovaVehicleDefinition.h"
#include "UObject/Package.h"

FString UCirrovaAuthoringLibrary::DescribeModuleLibrary()
{
	const TArray<CirrovaAuthoring::FCirrovaModuleTypeInfo> Library = CirrovaAuthoring::GetModuleLibrary();
	TArray<FString> Lines;
	for (const CirrovaAuthoring::FCirrovaModuleTypeInfo& Info : Library)
	{
		Lines.Add(Info.Describe());
	}
	return FString::Join(Lines, TEXT("\n"));
}

bool UCirrovaAuthoringLibrary::ValidateModuleGraphJson(
	const FString& ModuleGraphJson,
	const TArray<FName>& HostAnchors,
	FString& OutReport
)
{
	FCirrovaModuleGraphDocument Document;
	FString Error;
	if (!FCirrovaModuleGraphDocument::FromJson(ModuleGraphJson, Document, Error))
	{
		OutReport = TEXT("[错误] Graph.JsonInvalid: ") + Error;
		return false;
	}
	const CirrovaAuthoring::FCirrovaModuleGraphValidationResult Validation =
		CirrovaAuthoring::ValidateModuleGraphForHost(Document, HostAnchors);
	OutReport = Validation.Describe();
	return Validation.bValid;
}

FString UCirrovaAuthoringLibrary::BuildDefinitionInspectionText(
	const UCirrovaVehicleDefinition* Definition,
	const int32 AdoptedRevision
)
{
	if (!Definition) { return TEXT("采用修订：N/A（定义为空）"); }
	const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
		CirrovaAuthoring::CaptureDefinitionSnapshot(Definition);
	return CirrovaAuthoring::BuildInspectionText(
		Snapshot, CirrovaAuthoring::GetStandardHostAnchors(), AdoptedRevision);
}

FString UCirrovaAuthoringLibrary::PreviewLegacyVehicleImportReport(
	const UCirrovaVehicleComponent* LegacyComponent,
	bool& bOutCandidateValid
)
{
	const CirrovaAuthoring::FCirrovaLegacyImportPreview Preview =
		CirrovaAuthoring::PreviewLegacyVehicleImport(LegacyComponent);
	bOutCandidateValid = Preview.bCandidateValid;
	return Preview.BuildReportText();
}

FString UCirrovaAuthoringLibrary::BuildCookValidationReport(
	const UCirrovaVehicleDefinition* Definition,
	const TArray<FString>& BehaviorClassPaths,
	const TArray<FSoftObjectPath>& SoftReferences,
	bool& bOutPassed
)
{
	const CirrovaAuthoring::FCirrovaPreCookReport Report =
		CirrovaAuthoring::ValidateDefinitionForCook(Definition, BehaviorClassPaths, SoftReferences);
	bOutPassed = Report.bPassed;
	return Report.Describe();
}

UCirrovaVehicleDefinition* UCirrovaAuthoringLibrary::MigrateDefinitionCopy(
	const UCirrovaVehicleDefinition* Definition,
	FString& OutReport
)
{
	if (!Definition)
	{
		OutReport = TEXT("定义为空，无法迁移。");
		return nullptr;
	}
	CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot = CirrovaAuthoring::CaptureDefinitionSnapshot(Definition);
	TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic> Diagnostics;
	const bool bOk = CirrovaAuthoring::MigrateSnapshotToCurrent(Snapshot, &Diagnostics);
	OutReport = CirrovaAuthoring::Diagnostics::JoinText(Diagnostics);
	if (!bOk)
	{
		return nullptr;
	}
	UCirrovaVehicleDefinition* Copy = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
	CirrovaAuthoring::ApplySnapshotToDefinition(Snapshot, Copy);
	return Copy;
}

UCirrovaAuthoringSessionObject* UCirrovaAuthoringLibrary::CreateAuthoringSession(UCirrovaVehicleDefinition* Definition)
{
	UCirrovaAuthoringSessionObject* SessionObject = NewObject<UCirrovaAuthoringSessionObject>(GetTransientPackage());
	if (SessionObject)
	{
		SessionObject->InitializeFromDefinition(Definition);
	}
	return SessionObject;
}
