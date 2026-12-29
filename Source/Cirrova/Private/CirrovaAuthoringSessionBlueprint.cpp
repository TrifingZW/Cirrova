#include "CirrovaAuthoringSessionBlueprint.h"

#include "CirrovaVehicleDefinition.h"

using namespace CirrovaAuthoring;

void UCirrovaAuthoringSessionObject::InitializeFromDefinition(UCirrovaVehicleDefinition* Definition)
{
	Session.InitializeFromDefinition(Definition);
	RefreshDiagnostics();
}

bool UCirrovaAuthoringSessionObject::InitializeFromSnapshotJson(const FString& SnapshotJson, FString& OutError)
{
	OutError.Reset();
	FCirrovaAuthoringSnapshot Snapshot;
	if (!CirrovaAuthoring::DeserializeSnapshotFromJson(SnapshotJson, Snapshot, OutError))
	{
		return false;
	}
	Session.InitializeFromSnapshot(Snapshot);
	RefreshDiagnostics();
	return true;
}

bool UCirrovaAuthoringSessionObject::GetSnapshotJson(FString& OutJson, FString& OutError) const
{
	return CirrovaAuthoring::SerializeSnapshotToJson(Session.GetSnapshot(), OutJson, OutError);
}

void UCirrovaAuthoringSessionObject::ApplyToDefinition(UCirrovaVehicleDefinition* Definition) const
{
	CirrovaAuthoring::ApplySnapshotToDefinition(Session.GetSnapshot(), Definition);
}

void UCirrovaAuthoringSessionObject::SetHostAnchors(const TArray<FName>& AnchorNames)
{
	Session.SetHostAnchors(AnchorNames);
	RefreshDiagnostics();
}

bool UCirrovaAuthoringSessionObject::CreateSource(const FName Channel, FString& OutDiagnostics)
{
	const bool bOk = Session.CreateSource(Channel);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::CreateAnchor(const FName AnchorName, FString& OutDiagnostics)
{
	const bool bOk = Session.CreateAnchor(AnchorName);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::CreateModule(const FName TypeId, FString& OutDiagnostics)
{
	const bool bOk = Session.CreateModule(TypeId);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::CreateEdge(
	const int64 SourceNodeId,
	const FName SourcePort,
	const int64 TargetNodeId,
	const FName TargetPort,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.CreateEdge(SourceNodeId, SourcePort, TargetNodeId, TargetPort);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::DeleteNode(const int64 NodeId, FString& OutDiagnostics)
{
	const bool bOk = Session.DeleteNode(NodeId);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::DeleteEdge(const int64 EdgeId, FString& OutDiagnostics)
{
	const bool bOk = Session.DeleteEdge(EdgeId);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::ReconnectEdge(
	const int64 EdgeId,
	const int64 NewSourceNodeId,
	const FName NewSourcePort,
	const int64 NewTargetNodeId,
	const FName NewTargetPort,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.ReconnectEdge(EdgeId, NewSourceNodeId, NewSourcePort, NewTargetNodeId, NewTargetPort);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::CopyNodes(const TArray<int64>& NodeIds, int32& OutClipboardNodeCount)
{
	const bool bOk = Session.CopyNodes(NodeIds);
	OutClipboardNodeCount = Session.GetClipboardNodeCount();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::PasteClipboard(TArray<int64>& OutCreatedNodeIds, FString& OutDiagnostics)
{
	OutCreatedNodeIds = Session.PasteClipboard();
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return !OutCreatedNodeIds.IsEmpty();
}

bool UCirrovaAuthoringSessionObject::RenameRole(const FName OldRoleName, const FName NewRoleName, FString& OutDiagnostics)
{
	const bool bOk = Session.RenameRole(OldRoleName, NewRoleName);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::Undo()
{
	const bool bOk = Session.Undo();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::Redo()
{
	const bool bOk = Session.Redo();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::ValidateGraph(FString& OutReport) const
{
	const CirrovaAuthoring::FCirrovaModuleGraphValidationResult Validation = Session.ValidateGraph();
	OutReport = Validation.Describe();
	return Validation.bValid;
}

void UCirrovaAuthoringSessionObject::GetConnectionSuggestions(
	const int64 SourceNodeId,
	const FName SourcePort,
	TArray<FString>& OutSuggestions
) const
{
	OutSuggestions.Reset();
	const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> Suggestions =
		CirrovaAuthoring::SuggestModuleConnections(
			Session.GetSnapshot().ModuleGraph, SourceNodeId, SourcePort, Session.GetHostAnchors());
	for (const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion : Suggestions)
	{
		OutSuggestions.Add(FString::Printf(TEXT("[%s] %s"),
			Suggestion.bValid ? TEXT("有效") : TEXT("冲突"), *Suggestion.SummaryText));
	}
}

FString UCirrovaAuthoringSessionObject::BuildInspectionText(const int32 AdoptedRevision) const
{
	return CirrovaAuthoring::BuildInspectionText(
		Session.GetSnapshot(), Session.GetHostAnchors(), AdoptedRevision);
}

FString UCirrovaAuthoringSessionObject::GetLastOperationDiagnosticsText() const
{
	return LastDiagnosticsText();
}

int32 UCirrovaAuthoringSessionObject::GetDiagnosticCount() const
{
	RefreshDiagnostics();
	return Diagnostics.Num();
}

FString UCirrovaAuthoringSessionObject::GetDiagnosticText(const int32 Index) const
{
	RefreshDiagnostics();
	return Diagnostics.IsValidIndex(Index) ? Diagnostics[Index].ToText() : FString();
}

bool UCirrovaAuthoringSessionObject::JumpToDiagnosticIndex(
	const int32 Index,
	FString& OutFocusKind,
	int64& OutNodeId,
	int64& OutEdgeId,
	FName& OutPortName,
	FName& OutRoleName,
	FName& OutChannelName,
	FString& OutLabel
) const
{
	RefreshDiagnostics();
	OutFocusKind.Reset();
	OutNodeId = 0;
	OutEdgeId = 0;
	OutPortName = NAME_None;
	OutRoleName = NAME_None;
	OutChannelName = NAME_None;
	OutLabel.Reset();
	if (!Diagnostics.IsValidIndex(Index)) { return false; }
	const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget Target =
		Session.ResolveJumpTarget(Diagnostics[Index]);
	if (!Target.bResolved) { return false; }
	OutFocusKind = Target.FocusKind.ToString();
	OutNodeId = Target.NodeId;
	OutEdgeId = Target.EdgeId;
	OutPortName = Target.PortName;
	OutRoleName = Target.RoleName;
	OutChannelName = Target.ChannelName;
	OutLabel = Target.Label;
	return true;
}

void UCirrovaAuthoringSessionObject::RefreshDiagnostics() const
{
	TArray<FCirrovaAuthoringDiagnostic> Merged;
	const auto AddUnique = [&Merged](const FCirrovaAuthoringDiagnostic& Diagnostic)
	{
		const FString Text = Diagnostic.ToText();
		for (const FCirrovaAuthoringDiagnostic& Existing : Merged)
		{
			if (Existing.ToText() == Text) { return; }
		}
		if (Merged.Num() < 64) { Merged.Add(Diagnostic); }
	};
	const FCirrovaModuleGraphValidationResult Validation = Session.ValidateGraph();
	for (const FCirrovaAuthoringDiagnostic& Diagnostic : Validation.Diagnostics) { AddUnique(Diagnostic); }
	for (const FCirrovaAuthoringDiagnostic& Diagnostic : Session.GetLastDiagnostics()) { AddUnique(Diagnostic); }
	Diagnostics = MoveTemp(Merged);
}

FString UCirrovaAuthoringSessionObject::LastDiagnosticsText() const
{
	return CirrovaAuthoring::Diagnostics::JoinText(Session.GetLastDiagnostics(), TEXT("；"));
}
