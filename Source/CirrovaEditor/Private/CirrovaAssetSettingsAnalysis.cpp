#include "CirrovaAssetSettingsAnalysis.h"

#include "CirrovaModuleGraphDocument.h"

namespace CirrovaEditor
{
	namespace
	{
		FString BuildDetail(const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic)
		{
			TArray<FString> Parts;
			if (!Diagnostic.Expected.IsEmpty())
			{
				Parts.Add(FString::Printf(TEXT("预期：%s"), *Diagnostic.Expected));
			}
			if (!Diagnostic.Actual.IsEmpty())
			{
				Parts.Add(FString::Printf(TEXT("实际：%s"), *Diagnostic.Actual));
			}
			if (!Diagnostic.SuggestedAction.IsEmpty())
			{
				Parts.Add(FString::Printf(TEXT("建议：%s"), *Diagnostic.SuggestedAction));
			}
			return FString::Join(Parts, TEXT("\n"));
		}

		void AppendDiagnosticItem(
			FCirrovaAssetSettingsAnalysis& Result,
			TSet<FString>& SeenKeys,
			CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic,
			const FString& AssetPath
		)
		{
			if (Diagnostic.AssetPath.IsEmpty())
			{
				Diagnostic.AssetPath = AssetPath;
			}
			const FString Key = Diagnostic.ToText();
			if (SeenKeys.Contains(Key))
			{
				return;
			}
			SeenKeys.Add(Key);

			FCirrovaAssetChecklistItem Item;
			Item.Diagnostic = Diagnostic;
			Item.bError = Diagnostic.IsError();
			Item.bWarning = Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Warning;
			Item.DisplayText = Diagnostic.Message.IsEmpty()
				? FString::Printf(TEXT("[%s]"), *Diagnostic.Code.ToString())
				: Diagnostic.Message;
			Item.Detail = BuildDetail(Diagnostic);
			Result.Items.Add(MoveTemp(Item));
		}
	}

	bool FCirrovaAssetSettingsAnalysis::HasErrors() const
	{
		return Items.ContainsByPredicate([](const FCirrovaAssetChecklistItem& Item) { return Item.bError; });
	}

	bool FCirrovaAssetSettingsAnalysis::HasWarnings() const
	{
		return Items.ContainsByPredicate([](const FCirrovaAssetChecklistItem& Item) { return Item.bWarning; });
	}

	FCirrovaAssetSettingsAnalysis AnalyzeAssetSettings(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		const CirrovaAuthoring::FCirrovaDefinitionEditorValidation* Validation,
		const FString& AssetPath
	)
	{
		FCirrovaAssetSettingsAnalysis Result;
		TSet<FString> SeenKeys;
		const CirrovaAuthoring::FCirrovaDefinitionEditorValidation LocalValidation = Validation
			? *Validation
			: CirrovaAuthoring::ValidateDefinitionForEditor(Snapshot);
		for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : LocalValidation.Diagnostics)
		{
			AppendDiagnosticItem(Result, SeenKeys, Diagnostic, AssetPath);
		}
		for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : LocalValidation.ModuleGraph.Diagnostics)
		{
			AppendDiagnosticItem(Result, SeenKeys, Diagnostic, AssetPath);
		}

		const UCirrovaModuleGraph* Graph = Snapshot.GetModuleGraph();
		const bool bHasGraphContent = Graph
			&& (!Graph->Modules.IsEmpty() || !Graph->Sources.IsEmpty() || !Graph->Edges.IsEmpty());
		if (bHasGraphContent)
		{
			TSet<FName> ReferencedChannels;
			for (const FCirrovaGraphSource& Source : Graph->Sources)
			{
				if (!Source.Channel.IsNone())
				{
					ReferencedChannels.Add(Source.Channel);
				}
			}
			for (const FCirrovaInputContractEntry& Entry : Snapshot.InputContract)
			{
				if (Entry.Name.IsNone() || ReferencedChannels.Contains(Entry.Name))
				{
					continue;
				}
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic;
				Diagnostic.Severity = ECirrovaDefinitionDiagnosticSeverity::Info;
				Diagnostic.Code = FName(TEXT("InputContract.EntryUnused"));
				Diagnostic.AssetPath = AssetPath;
				Diagnostic.ChannelName = Entry.Name;
				Diagnostic.Message = FString::Printf(TEXT("输入契约条目 %s 未被模块图输入源引用"), *Entry.Name.ToString());
				Diagnostic.Expected = TEXT("被输入源引用");
				Diagnostic.Actual = TEXT("未引用");
				Diagnostic.SuggestedAction = TEXT("如需使用，可从节点库或输入契约面板拖入该条目生成输入源");
				AppendDiagnosticItem(Result, SeenKeys, MoveTemp(Diagnostic), AssetPath);
			}
		}
		return Result;
	}
}
