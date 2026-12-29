#include "CirrovaEditorGraphController.h"

#include "CirrovaEditorModule.h"
#include "CirrovaVehicleDefinition.h"
#include "Logging/MessageLog.h"
#include "HAL/FileManager.h"
#include "Misc/PackageName.h"
#include "Misc/Paths.h"
#include "UObject/Package.h"
#include "UObject/SavePackage.h"

FCirrovaEditorGraphController::FCirrovaEditorGraphController() = default;

void FCirrovaEditorGraphController::InitializeFromDefinition(
	const UCirrovaVehicleDefinition* Definition,
	const FString& InAssetPath
)
{
	AssetPath = InAssetPath;
	Session.InitializeFromDefinition(Definition);
}

void FCirrovaEditorGraphController::InitializeFromGraph(
	const FCirrovaModuleGraphDocument& Graph,
	const TArray<FCirrovaRoleDeclaration>& Roles,
	const TArray<FCirrovaRoleProviderBinding>& Bindings
)
{
	CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot;
	Snapshot.bUseModuleGraph = true;
	Snapshot.ModuleGraph = Graph;
	Snapshot.RoleDeclarations = Roles;
	Snapshot.RoleProviderBindings = Bindings;
	Session.InitializeFromSnapshot(Snapshot);
}

bool FCirrovaEditorGraphController::CreateSource(const FName Channel) { return Session.CreateSource(Channel); }
bool FCirrovaEditorGraphController::CreateAnchor(const FName AnchorName) { return Session.CreateAnchor(AnchorName); }
bool FCirrovaEditorGraphController::CreateModule(const FName TypeId, const FTransform& LocalTransform) { return Session.CreateModule(TypeId, 0, LocalTransform); }
bool FCirrovaEditorGraphController::CreateEdge(const int64 SourceNodeId, const FName SourcePort, const int64 TargetNodeId, const FName TargetPort)
{
	return Session.CreateEdge(SourceNodeId, SourcePort, TargetNodeId, TargetPort);
}
bool FCirrovaEditorGraphController::DeleteNode(const int64 NodeId) { return Session.DeleteNode(NodeId); }
bool FCirrovaEditorGraphController::DeleteEdge(const int64 EdgeId) { return Session.DeleteEdge(EdgeId); }
bool FCirrovaEditorGraphController::ReconnectEdge(const int64 EdgeId, const int64 NewSourceNodeId, const FName NewSourcePort, const int64 NewTargetNodeId, const FName NewTargetPort)
{
	return Session.ReconnectEdge(EdgeId, NewSourceNodeId, NewSourcePort, NewTargetNodeId, NewTargetPort);
}
bool FCirrovaEditorGraphController::CopyNodes(const TArray<int64>& NodeIds) { return Session.CopyNodes(NodeIds); }
TArray<int64> FCirrovaEditorGraphController::PasteClipboard() { return Session.PasteClipboard(); }
bool FCirrovaEditorGraphController::RenameRole(const FName OldRoleName, const FName NewRoleName) { return Session.RenameRole(OldRoleName, NewRoleName); }
bool FCirrovaEditorGraphController::Undo() { return Session.Undo(); }
bool FCirrovaEditorGraphController::Redo() { return Session.Redo(); }
CirrovaAuthoring::FCirrovaModuleGraphValidationResult FCirrovaEditorGraphController::Validate() const { return Session.ValidateGraph(); }
TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> FCirrovaEditorGraphController::SuggestConnections(const int64 SourceNodeId, const FName SourcePort) const
{
	return Session.SuggestConnections(SourceNodeId, SourcePort);
}

FString FCirrovaEditorGraphController::BuildInspectionText(const int32 AdoptedRevision) const
{
	return CirrovaAuthoring::BuildInspectionText(Session.GetSnapshot(), Session.GetHostAnchors(), AdoptedRevision);
}

CirrovaAuthoring::FCirrovaDiagnosticJumpTarget FCirrovaEditorGraphController::JumpToDiagnostic(
	const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic
) const
{
	const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget Target = Session.ResolveJumpTarget(Diagnostic);
	FMessageLog MessageLog(FName(TEXT("Cirrova")));
	if (Target.bResolved)
	{
		MessageLog.Info(FText::FromString(FString::Printf(TEXT("跳转诊断：%s（%s）"), *Target.Label, *Diagnostic.ToText())));
	}
	else
	{
		MessageLog.Warning(FText::FromString(FString::Printf(TEXT("诊断无可用图内目标：%s"), *Diagnostic.ToText())));
	}
	MessageLog.Open(EMessageSeverity::Info, false);
	return Target;
}

CirrovaAuthoring::FCirrovaLegacyImportPreview FCirrovaEditorGraphController::PreviewLegacyImport(const UCirrovaVehicleComponent* LegacyComponent) const
{
	return CirrovaAuthoring::PreviewLegacyVehicleImport(LegacyComponent);
}

bool FCirrovaEditorGraphController::SavePreviewExplicit(
	const CirrovaAuthoring::FCirrovaLegacyImportPreview& Preview,
	const FString& OutputDirectory,
	FString& OutCandidatePath,
	FString& OutReportPath,
	FString& OutError
) const
{
	return CirrovaAuthoring::SaveLegacyImportExplicit(Preview, OutputDirectory, OutCandidatePath, OutReportPath, OutError);
}

bool FCirrovaEditorGraphController::SaveDefinitionAssetExplicit(
	const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
	const FString& PackagePath,
	const FString& AssetName,
	FString& OutObjectPath,
	FString& OutError
) const
{
	OutError.Reset();
	OutObjectPath.Reset();
	if (PackagePath.IsEmpty() || !PackagePath.StartsWith(TEXT("/")))
	{
		OutError = TEXT("资产保存路径必须以 / 开头（例如 /Game/Cirrova）。");
		return false;
	}
	if (AssetName.IsEmpty() || AssetName.Contains(TEXT("/")) || AssetName.Contains(TEXT("\\"))
		|| AssetName == TEXT(".") || AssetName == TEXT(".."))
	{
		OutError = TEXT("资产名称无效。");
		return false;
	}
	const FString NormalizedPath = PackagePath.EndsWith(TEXT("/")) ? PackagePath.LeftChop(1) : PackagePath;
	const FString PackageName = NormalizedPath / AssetName;
	if (!FPackageName::IsValidLongPackageName(PackageName)
		|| PackageName.StartsWith(TEXT("/Script/"), ESearchCase::IgnoreCase)
		|| PackageName.StartsWith(TEXT("/Engine/"), ESearchCase::IgnoreCase)
		|| PackageName.StartsWith(TEXT("/Temp/"), ESearchCase::IgnoreCase))
	{
		OutError = TEXT("资产包路径无效或受保护：") + PackageName;
		return false;
	}
	if (FindPackage(nullptr, *PackageName) != nullptr || FindObject<UObject>(nullptr, *PackageName) != nullptr)
	{
		OutError = TEXT("目标资产包已存在，拒绝覆盖：") + PackageName;
		return false;
	}
	UPackage* Package = CreatePackage(*PackageName);
	if (!Package)
	{
		OutError = TEXT("无法创建包：") + PackageName;
		return false;
	}
	UCirrovaVehicleDefinition* Definition = NewObject<UCirrovaVehicleDefinition>(
		Package, *AssetName, RF_Public | RF_Standalone);
	if (!Definition)
	{
		OutError = TEXT("无法创建载具定义资产。");
		return false;
	}
	CirrovaAuthoring::ApplySnapshotToDefinition(Snapshot, Definition);
	Package->MarkPackageDirty();
	const FString FileName = FPackageName::LongPackageNameToFilename(PackageName, FPackageName::GetAssetPackageExtension());
	if (FileName.IsEmpty())
	{
		OutError = TEXT("无法解析定义资产包文件名：") + PackageName;
		return false;
	}
	IFileManager::Get().MakeDirectory(*FPaths::GetPath(FileName), true);
	FSavePackageArgs SaveArgs;
	SaveArgs.TopLevelFlags = RF_Public | RF_Standalone;
	SaveArgs.SaveFlags = SAVE_NoError;
	const bool bSaved = UPackage::SavePackage(Package, Definition, *FileName, SaveArgs);
	if (!bSaved)
	{
		Package->SetDirtyFlag(false);
		OutError = TEXT("保存定义资产包失败：") + FileName;
		return false;
	}
	OutObjectPath = Definition->GetPathName();
	UE_LOG(LogCirrovaEditor, Log, TEXT("已显式另存载具定义资产：%s"), *OutObjectPath);
	return true;
}

bool FCirrovaEditorGraphController::SaveOpenedDefinitionExplicit(
	UCirrovaVehicleDefinition* Definition,
	FString& OutError
) const
{
	OutError.Reset();
	if (!Definition)
	{
		OutError = TEXT("没有已打开的定义资产。");
		return false;
	}
	UPackage* Package = Definition->GetPackage();
	if (!Package || Package == GetTransientPackage()
		|| Package->HasAnyPackageFlags(PKG_CompiledIn)
		|| Package->HasAnyPackageFlags(PKG_IsSaving)
		|| Package->HasAnyPackageFlags(PKG_ReloadingForCooker)
		|| Package->GetName().StartsWith(TEXT("/Temp/")))
	{
		OutError = TEXT("定义资产尚未属于可保存的磁盘包；请使用显式另存为指定路径。");
		return false;
	}
	if (Package->GetName().StartsWith(TEXT("/Script/")))
	{
		OutError = TEXT("定义资产不能保存到脚本包 /Script/。");
		return false;
	}
	const FString FileName = FPackageName::LongPackageNameToFilename(
		Package->GetName(), FPackageName::GetAssetPackageExtension());
	if (FileName.IsEmpty())
	{
		OutError = TEXT("无法解析定义资产包文件名。");
		return false;
	}
	IFileManager::Get().MakeDirectory(*FPaths::GetPath(FileName), true);
	const bool bWasDirty = Package->IsDirty();
	const CirrovaAuthoring::FCirrovaAuthoringSnapshot PreviousSnapshot =
		CirrovaAuthoring::CaptureDefinitionSnapshot(Definition);
	CirrovaAuthoring::ApplySnapshotToDefinition(Session.GetSnapshot(), Definition);
	Package->MarkPackageDirty();
	FSavePackageArgs SaveArgs;
	SaveArgs.TopLevelFlags = RF_Public | RF_Standalone;
	SaveArgs.SaveFlags = SAVE_NoError;
	if (!UPackage::SavePackage(Package, Definition, *FileName, SaveArgs))
	{
		CirrovaAuthoring::ApplySnapshotToDefinition(PreviousSnapshot, Definition);
		Package->SetDirtyFlag(bWasDirty);
		OutError = TEXT("保存定义资产包失败：") + FileName;
		return false;
	}
	return true;
}
