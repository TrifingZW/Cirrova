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


bool UCirrovaAuthoringSessionObject::CreateSource(const FName Channel, FString& OutDiagnostics)
{
	const bool bOk = Session.CreateSource(Channel);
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
			Session.GetSnapshot().ModuleGraph, SourceNodeId, SourcePort);
	for (const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion : Suggestions)
	{
		OutSuggestions.Add(FString::Printf(TEXT("[%s] %s"),
			Suggestion.bValid ? TEXT("有效") : TEXT("冲突"), *Suggestion.SummaryText));
	}
}

FString UCirrovaAuthoringSessionObject::BuildInspectionText(const int32 AdoptedRevision) const
{
	return CirrovaAuthoring::BuildInspectionText(Session.GetSnapshot(), AdoptedRevision);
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

void UCirrovaAuthoringSessionObject::SetTrackHistory(const bool bEnabled)
{
	Session.SetTrackHistory(bEnabled);
}

bool UCirrovaAuthoringSessionObject::IsTrackingHistory() const
{
	return Session.IsTrackingHistory();
}

FString UCirrovaAuthoringSessionObject::GetDiagnosticJumpGraphKind(const int32 Index) const
{
	RefreshDiagnostics();
	if (!Diagnostics.IsValidIndex(Index)) { return FString(); }
	const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget Target = Session.ResolveJumpTarget(Diagnostics[Index]);
	return Target.bResolved ? Target.GraphKind.ToString() : FString();
}

bool UCirrovaAuthoringSessionObject::ValidateAll(FString& OutReport) const
{
	const CirrovaAuthoring::FCirrovaDefinitionEditorValidation Validation = Session.ValidateAll();
	OutReport = FString::Printf(TEXT("编辑器校验：%s\n"), Validation.HasErrors() ? TEXT("失败") : TEXT("通过"));
	for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Validation.Diagnostics)
	{
		OutReport += Diagnostic.ToText() + TEXT("\n");
	}
	return !Validation.HasErrors();
}

bool UCirrovaAuthoringSessionObject::SetSourceChannel(const int64 SourceId, const FName Channel, FString& OutDiagnostics)
{
	const bool bOk = Session.SetSourceChannel(SourceId, Channel);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}


bool UCirrovaAuthoringSessionObject::SetModuleEnabled(const int64 ModuleId, const bool bEnabled, FString& OutDiagnostics)
{
	const bool bOk = Session.SetModuleEnabled(ModuleId, bEnabled);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::SetModuleTransform(
	const int64 ModuleId,
	const FTransform& LocalTransform,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.SetModuleTransform(ModuleId, LocalTransform);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::SetModuleParameter(
	const int64 ModuleId,
	const FName Parameter,
	const float Value,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.SetModuleParameter(ModuleId, Parameter, Value);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::SetModuleTypedParameter(
	const int64 ModuleId,
	const FName Parameter,
	const FCirrovaParameterValue& Value,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.SetModuleTypedParameter(ModuleId, Parameter, Value);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::ResetModuleParameter(
	const int64 ModuleId,
	const FName Parameter,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.ResetModuleParameter(ModuleId, Parameter);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::SetModuleNodeDefinition(
	const int64 ModuleId,
	const FCirrovaModuleDefinitionRef& Definition,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.SetModuleNodeDefinition(ModuleId, Definition);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::SetModuleRoleName(
	const int64 ModuleId,
	const FName SlotName,
	const FName RoleName,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.SetModuleRoleName(ModuleId, SlotName, RoleName);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::SetModuleBehaviorOverride(
	const int64 ModuleId,
	const FCirrovaModuleBehaviorOverride& Override,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.SetModuleBehaviorOverride(ModuleId, Override);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::RemoveModuleBehaviorOverride(
	const int64 ModuleId,
	const FName BehaviorId,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.RemoveModuleBehaviorOverride(ModuleId, BehaviorId);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::SetModulePresentationOverride(
	const int64 ModuleId,
	const FCirrovaPresentationRuleOverride& Override,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.SetModulePresentationOverride(ModuleId, Override);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::RemoveModulePresentationOverride(
	const int64 ModuleId,
	const FName RuleId,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.RemoveModulePresentationOverride(ModuleId, RuleId);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::RenameChannel(const FName OldChannel, const FName NewChannel, FString& OutDiagnostics)
{
	const bool bOk = Session.RenameChannel(OldChannel, NewChannel);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::SetInputContract(
	const TArray<FCirrovaInputContractEntry>& Entries,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.SetInputContract(Entries);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::AddInputContractEntry(
	const FCirrovaInputContractEntry& Entry,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.AddInputContractEntry(Entry);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::RemoveInputContractEntry(const FName Name, FString& OutDiagnostics)
{
	const bool bOk = Session.RemoveInputContractEntry(Name);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
}

bool UCirrovaAuthoringSessionObject::RenameInputContractEntry(
	const FName OldName,
	const FName NewName,
	FString& OutDiagnostics
)
{
	const bool bOk = Session.RenameInputContractEntry(OldName, NewName);
	OutDiagnostics = LastDiagnosticsText();
	RefreshDiagnostics();
	return bOk;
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
