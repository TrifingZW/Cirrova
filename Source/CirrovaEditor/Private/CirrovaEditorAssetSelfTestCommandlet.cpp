#include "CirrovaEditorAssetSelfTestCommandlet.h"

#include "AssetToolsModule.h"
#include "CirrovaAssetSettingsAnalysis.h"
#include "CirrovaAuthoring.h"
#include "CirrovaEditorAssetUtils.h"
#include "CirrovaEditorModule.h"
#include "CirrovaGameplayBehavior.h"
#include "CirrovaInputContract.h"
#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleDefinitionAssetUtils.h"
#include "CirrovaModuleDefinitionFactory.h"
#include "CirrovaModuleLibrary.h"
#include "CirrovaPresentationHandler.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleDefinitionFactory.h"
#include "CirrovaVehicleDefinitionValidator.h"
#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "Editor.h"
#include "EditorValidatorBase.h"
#include "EditorValidatorSubsystem.h"
#include "HAL/FileManager.h"
#include "IAssetTools.h"
#include "Misc/DataValidation.h"
#include "Misc/FileHelper.h"
#include "Misc/Guid.h"
#include "Misc/PackageName.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "PackageTools.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"
#include "UObject/UObjectGlobals.h"

namespace
{
	const FString SelfTestMountRoot = TEXT("/CirrovaEditorSelfTest/");

	FCirrovaModuleGraphDocument MakeSelfTestThrusterGraph(const FName Channel, const FName ModuleType = FName(TEXT("Thruster")))
	{
		FCirrovaModuleGraphDocument Doc;
		Doc.AssemblyId = 14401;
		FCirrovaGraphSource& Source = Doc.Sources.AddDefaulted_GetRef();
		Source.StableId = 1;
		Source.Channel = Channel;
		FCirrovaGraphModule& Module = Doc.Modules.AddDefaulted_GetRef();
		Module.StableId = 77;
		Module.TypeId = ModuleType;
		Module.Parameters.Add(FName(TEXT("ThrustN")), 125.0f);
		FCirrovaGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
		Edge.StableId = 1;
		Edge.Source.NodeId = 1;
		Edge.Source.Port = CirrovaModuleGraph::SourcePort;
		Edge.Target.NodeId = 77;
		Edge.Target.Port = FName(TEXT("Trigger"));
		return Doc;
	}

	CirrovaAuthoring::FCirrovaAuthoringSnapshot MakeSelfTestSnapshot()
	{
		CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot;
		FCirrovaModuleGraphDocument& Graph = Snapshot.ModuleGraph;
		Graph.AssemblyId = 14401;

		auto AddContract = [&Snapshot](const TCHAR* Name, const float MinValue, const float MaxValue)
		{
			FCirrovaInputContractEntry& Entry = Snapshot.InputContract.AddDefaulted_GetRef();
			Entry.Name = FName(Name);
			Entry.Type = ECirrovaInputContractValueType::Float;
			Entry.MinValue = MinValue;
			Entry.MaxValue = MaxValue;
			Entry.DefaultScalar = 0.0f;
			Entry.DefaultVector = FVector::ZeroVector;
			Entry.Unit = TEXT("比例");
			Entry.Semantics = FText::FromString(TEXT("自检输入通道"));
			Entry.Description = FText::FromString(TEXT("自检模块图输入源"));
			Entry.bOneShot = false;
			Entry.bContinuous = true;
		};
		AddContract(TEXT("EditorSelfTestChannel"), -1.0f, 1.0f);
		AddContract(TEXT("Throttle"), 0.0f, 1.0f);
		AddContract(TEXT("Brake"), 0.0f, 1.0f);

		auto AddSource = [&Graph](const int64 StableId, const TCHAR* Channel)
		{
			FCirrovaGraphSource& Source = Graph.Sources.AddDefaulted_GetRef();
			Source.StableId = StableId;
			Source.Channel = FName(Channel);
		};
		AddSource(1, TEXT("EditorSelfTestChannel"));
		AddSource(2, TEXT("Throttle"));
		AddSource(3, TEXT("Brake"));

		{
			FCirrovaGraphModule& Module = Graph.Modules.AddDefaulted_GetRef();
			Module.StableId = 77;
			Module.TypeId = FName(TEXT("Thruster"));
			Module.Parameters.Add(FName(TEXT("ThrustN")), FCirrovaParameterValue::MakeFloat(125.0f));
		}
		auto AddRoleModule = [&Graph](const int64 StableId, const TCHAR* TypeId, const TCHAR* SlotName, const TCHAR* RoleName, const FVector& Location)
		{
			FCirrovaGraphModule& Module = Graph.Modules.AddDefaulted_GetRef();
			Module.StableId = StableId;
			Module.TypeId = FName(TypeId);
			Module.LocalTransform = FTransform(FRotator::ZeroRotator, Location);
			if (SlotName && RoleName)
			{
				FCirrovaModuleRoleBinding& Binding = Module.RoleBindings.AddDefaulted_GetRef();
				Binding.SlotName = FName(SlotName);
				Binding.RoleName = FName(RoleName);
			}
			return &Module;
		};
		AddRoleModule(101, TEXT("Chassis"), TEXT("Chassis"), TEXT("Chassis"), FVector::ZeroVector);
		AddRoleModule(102, TEXT("Engine"), TEXT("Engine"), TEXT("Engine"), FVector::ZeroVector);
		AddRoleModule(103, TEXT("Axle"), TEXT("Shaft"), TEXT("Axle"), FVector::ZeroVector);
		const TCHAR* WheelRoles[4] = { TEXT("FrontLeft"), TEXT("FrontRight"), TEXT("RearLeft"), TEXT("RearRight") };
		const FVector WheelLocations[4] = {
			FVector(140.0f, -80.0f, 0.0f),
			FVector(140.0f, 80.0f, 0.0f),
			FVector(-140.0f, -80.0f, 0.0f),
			FVector(-140.0f, 80.0f, 0.0f)
		};
		for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
		{
			FCirrovaGraphModule* Wheel = AddRoleModule(
				104 + WheelIndex,
				TEXT("Wheel"),
				TEXT("Wheel"),
				WheelRoles[WheelIndex],
				WheelLocations[WheelIndex]);
			if (Wheel && WheelIndex < 2)
			{
				Wheel->Parameters.Add(FName(TEXT("Steerable")), FCirrovaParameterValue::MakeBool(true));
			}
		}

		int64 EdgeId = 1;
		auto AddEdge = [&Graph, &EdgeId](const int64 SourceId, const FName SourcePort, const int64 TargetId, const FName TargetPort)
		{
			FCirrovaGraphEdge& Edge = Graph.Edges.AddDefaulted_GetRef();
			Edge.StableId = EdgeId++;
			Edge.Source.NodeId = SourceId;
			Edge.Source.Port = SourcePort;
			Edge.Target.NodeId = TargetId;
			Edge.Target.Port = TargetPort;
		};
		AddEdge(1, CirrovaModuleGraph::SourcePort, 77, FName(TEXT("Trigger")));
		AddEdge(101, FName(TEXT("Body")), 102, FName(TEXT("Mount")));
		AddEdge(101, FName(TEXT("Body")), 103, FName(TEXT("Mount")));
		for (int32 WheelIndex = 0; WheelIndex < 4; ++WheelIndex)
		{
			AddEdge(101, FName(TEXT("Body")), 104 + WheelIndex, FName(TEXT("Mount")));
			AddEdge(103, FName(TEXT("Out")), 104 + WheelIndex, FName(TEXT("Shaft")));
			AddEdge(3, CirrovaModuleGraph::SourcePort, 104 + WheelIndex, FName(TEXT("Brake")));
		}
		AddEdge(102, FName(TEXT("Shaft")), 103, FName(TEXT("In")));
		AddEdge(2, CirrovaModuleGraph::SourcePort, 102, FName(TEXT("Throttle")));
		return Snapshot;
	}

	CirrovaAuthoring::FCirrovaAuthoringSnapshot MakeInvalidSnapshot()
	{
		CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot = MakeSelfTestSnapshot();
		Snapshot.ModuleGraph.Modules[0].TypeId = FName(TEXT("MissingEditorSelfTestModule"));
		return Snapshot;
	}

	FString FindDetailErrorsAndWarnings(const FValidateAssetsResults& Results, const FName AssetName, EDataValidationResult& OutResult)
	{
		FString Text;
		for (const TPair<FString, FValidateAssetsDetails>& Pair : Results.AssetsDetails)
		{
			if (Pair.Value.AssetName != AssetName) { continue; }
			OutResult = Pair.Value.Result;
			for (const FText& Error : Pair.Value.ValidationErrors) { Text += Error.ToString() + TEXT(" | "); }
			for (const FText& Warning : Pair.Value.ValidationWarnings) { Text += Warning.ToString() + TEXT(" | "); }
			return Text;
		}
		return Text;
	}

	bool TextEquals(const FText& A, const FText& B)
	{
		return A.EqualTo(B);
	}

	bool ParameterSchemaEquals(
		const FCirrovaDefinitionParameterSchema& A,
		const FCirrovaDefinitionParameterSchema& B
	)
	{
		return A.Name == B.Name
			&& A.Type == B.Type
			&& A.DefaultValue.Equals(B.DefaultValue)
			&& A.MinValue.Equals(B.MinValue)
			&& A.MaxValue.Equals(B.MaxValue)
			&& A.bExclusiveMin == B.bExclusiveMin
			&& A.bExclusiveMax == B.bExclusiveMax
			&& A.bReadOnly == B.bReadOnly
			&& A.Unit == B.Unit
			&& TextEquals(A.DisplayName, B.DisplayName)
			&& A.Category == B.Category
			&& TextEquals(A.Description, B.Description)
			&& A.EnumOptions == B.EnumOptions;
	}

	template <typename SlotTypeA, typename SlotTypeB>
	bool RoleSlotEquals(
		const SlotTypeA& A,
		const SlotTypeB& B
	)
	{
		return A.SlotName == B.SlotName
			&& A.RoleType == B.RoleType
			&& TextEquals(A.DisplayName, B.DisplayName)
			&& A.FieldKeys == B.FieldKeys
			&& TextEquals(A.Description, B.Description);
	}

	template <typename SlotArrayTypeA, typename SlotArrayTypeB>
	bool RoleSlotsEqual(
		const SlotArrayTypeA& A,
		const SlotArrayTypeB& B
	)
	{
		if (A.Num() != B.Num())
		{
			return false;
		}
		for (int32 Index = 0; Index < A.Num(); ++Index)
		{
			if (!RoleSlotEquals(A[Index], B[Index]))
			{
				return false;
			}
		}
		return true;
	}

	bool InputContractEquals(
		const TArray<FCirrovaInputContractEntry>& A,
		const TArray<FCirrovaInputContractEntry>& B
	)
	{
		if (A.Num() != B.Num())
		{
			return false;
		}
		for (int32 Index = 0; Index < A.Num(); ++Index)
		{
			const FCirrovaInputContractEntry& Left = A[Index];
			const FCirrovaInputContractEntry& Right = B[Index];
			if (Left.Name != Right.Name
				|| Left.Type != Right.Type
				|| Left.MinValue != Right.MinValue
				|| Left.MaxValue != Right.MaxValue
				|| Left.DefaultScalar != Right.DefaultScalar
				|| !Left.DefaultVector.Equals(Right.DefaultVector)
				|| Left.Unit != Right.Unit
				|| !TextEquals(Left.Semantics, Right.Semantics)
				|| !TextEquals(Left.Description, Right.Description)
				|| Left.bOneShot != Right.bOneShot
				|| Left.bContinuous != Right.bContinuous)
			{
				return false;
			}
		}
		return true;
	}

	bool NameMapEquals(const TMap<FName, FName>& A, const TMap<FName, FName>& B)
	{
		if (A.Num() != B.Num()) { return false; }
		for (const TPair<FName, FName>& Pair : A)
		{
			const FName* Found = B.Find(Pair.Key);
			if (!Found || *Found != Pair.Value) { return false; }
		}
		return true;
	}

	bool TopologyBindingEquals(const FCirrovaModuleTopologyBinding& A, const FCirrovaModuleTopologyBinding& B)
	{
		return A.bCreatesTopologyNode == B.bCreatesTopologyNode
			&& A.NodeKind == B.NodeKind
			&& A.NodeIdPrefix == B.NodeIdPrefix
			&& NameMapEquals(A.PortToNodePort, B.PortToNodePort)
			&& NameMapEquals(A.ParameterToNodeField, B.ParameterToNodeField)
			&& A.bCreatesSpatialSubgraph == B.bCreatesSpatialSubgraph
			&& A.ProviderRoles == B.ProviderRoles;
	}

	bool PresentationRuleEquals(const FCirrovaPresentationRule& A, const FCirrovaPresentationRule& B)
	{
		return A.RuleId == B.RuleId
			&& A.SourceKind == B.SourceKind
			&& A.SourceKey == B.SourceKey
			&& A.Semantic == B.Semantic
			&& A.TargetSlot == B.TargetSlot
			&& A.AxisLocal == B.AxisLocal
			&& A.Scale == B.Scale
			&& A.Offset == B.Offset
			&& A.Description.EqualTo(B.Description);
	}

	bool ResolvedFieldsMatch(const FCirrovaResolvedModuleDefinition& A, const FCirrovaResolvedModuleDefinition& B)
	{
		if (A.TypeId != B.TypeId
			|| !A.DisplayName.EqualTo(B.DisplayName)
			|| !A.Description.EqualTo(B.Description)
			|| A.Category != B.Category
			|| A.ExecutionClass != B.ExecutionClass
			|| A.GraphTypeId != B.GraphTypeId
			|| A.ExecutorId != B.ExecutorId
			|| A.bHasPhysicsExecutor != B.bHasPhysicsExecutor
			|| A.Ports.Num() != B.Ports.Num()
			|| A.Modes.Num() != B.Modes.Num()
			|| A.Outputs.Num() != B.Outputs.Num()
			|| A.Parameters.Num() != B.Parameters.Num()
			|| A.RoleSlots.Num() != B.RoleSlots.Num()
			|| A.Behaviors.Num() != B.Behaviors.Num()
			|| A.PresentationRules.Num() != B.PresentationRules.Num())
		{
			return false;
		}
		for (int32 Index = 0; Index < A.Ports.Num(); ++Index)
		{
			const FCirrovaPortSchema& Left = A.Ports[Index];
			const FCirrovaPortSchema& Right = B.Ports[Index];
			if (Left.Name != Right.Name
				|| Left.Domain != Right.Domain
				|| Left.Direction != Right.Direction
				|| Left.MaxConnections != Right.MaxConnections)
			{
				return false;
			}
		}
		for (int32 Index = 0; Index < A.Modes.Num(); ++Index)
		{
			const FCirrovaModeSchema& Left = A.Modes[Index];
			const FCirrovaModeSchema& Right = B.Modes[Index];
			if (Left.ModeId != Right.ModeId
				|| Left.Priority != Right.Priority
				|| Left.ClassMask != Right.ClassMask
				|| Left.RequiredCapabilities != Right.RequiredCapabilities
				|| Left.RequiredPorts != Right.RequiredPorts
				|| Left.ForbiddenPorts != Right.ForbiddenPorts)
			{
				return false;
			}
		}
		for (int32 Index = 0; Index < A.Outputs.Num(); ++Index)
		{
			const FCirrovaModuleOutputSchema& Left = A.Outputs[Index];
			const FCirrovaModuleOutputSchema& Right = B.Outputs[Index];
			if (Left.Key != Right.Key
				|| Left.Phase != Right.Phase
				|| Left.Unit != Right.Unit
				|| Left.bContinuous != Right.bContinuous
				|| Left.bRequiresConnection != Right.bRequiresConnection
				|| Left.Semantics != Right.Semantics)
			{
				return false;
			}
		}
		for (int32 Index = 0; Index < A.Parameters.Num(); ++Index)
		{
			if (!ParameterSchemaEquals(A.Parameters[Index], B.Parameters[Index])) { return false; }
		}
		if (!RoleSlotsEqual(A.RoleSlots, B.RoleSlots)) { return false; }
		for (int32 Index = 0; Index < A.Behaviors.Num(); ++Index)
		{
			const FCirrovaResolvedBehaviorDefault& Left = A.Behaviors[Index];
			const FCirrovaResolvedBehaviorDefault& Right = B.Behaviors[Index];
			if (Left.BehaviorId != Right.BehaviorId
				|| Left.BehaviorClass.ToString() != Right.BehaviorClass.ToString()
				|| Left.Order != Right.Order
				|| Left.bEnabledByDefault != Right.bEnabledByDefault
				|| Left.bRequiresPhysicsModule != Right.bRequiresPhysicsModule
				|| Left.ClaimedResources != Right.ClaimedResources
				|| Left.RequiredCapabilities != Right.RequiredCapabilities
				|| Left.ConfigJson != Right.ConfigJson)
			{
				return false;
			}
		}
		for (int32 Index = 0; Index < A.PresentationRules.Num(); ++Index)
		{
			if (!PresentationRuleEquals(A.PresentationRules[Index], B.PresentationRules[Index])) { return false; }
		}
		return TopologyBindingEquals(A.TopologyBinding, B.TopologyBinding);
	}

	bool ModuleDefinitionMatchesTemplate(
		const UCirrovaModuleDefinition& Target,
		const FCirrovaResolvedModuleDefinition& Template
	)
	{
		if (Target.TypeId != Template.TypeId
			|| !Target.DisplayName.EqualTo(Template.DisplayName)
			|| !Target.Description.EqualTo(Template.Description)
			|| Target.Category != Template.Category
			|| Target.GraphTypeId != Template.GraphTypeId
			|| Target.ExecutorId != Template.ExecutorId
			|| CirrovaModuleDefinitionConvert::ToCoreExecutionClass(Target.ExecutionClass) != Template.ExecutionClass
			|| Target.Ports.Num() != Template.Ports.Num()
			|| Target.Modes.Num() != Template.Modes.Num()
			|| Target.Outputs.Num() != Template.Outputs.Num()
			|| Target.Parameters.Num() != Template.Parameters.Num()
			|| Target.RoleSlots.Num() != Template.RoleSlots.Num()
			|| Target.DefaultBehaviors.Num() != Template.Behaviors.Num()
			|| Target.DefaultPresentationRules.Num() != Template.PresentationRules.Num())
		{
			return false;
		}
		for (int32 Index = 0; Index < Target.Ports.Num(); ++Index)
		{
			const FCirrovaModulePortDefinition& Port = Target.Ports[Index];
			const FCirrovaPortSchema& Schema = Template.Ports[Index];
			if (Port.Name != Schema.Name
				|| CirrovaModuleDefinitionConvert::ToCorePortDomain(Port.Domain) != Schema.Domain
				|| CirrovaModuleDefinitionConvert::ToCorePortDirection(Port.Direction) != Schema.Direction
				|| Port.MaxConnections != Schema.MaxConnections)
			{
				return false;
			}
		}
		for (int32 Index = 0; Index < Target.Modes.Num(); ++Index)
		{
			const FCirrovaModuleModeDefinition& Mode = Target.Modes[Index];
			const FCirrovaModeSchema& Schema = Template.Modes[Index];
			if (Mode.ModeId != Schema.ModeId
				|| Mode.Priority != Schema.Priority
				|| Mode.ClassMask != Schema.ClassMask
				|| Mode.RequiredCapabilities != Schema.RequiredCapabilities
				|| Mode.RequiredPorts != Schema.RequiredPorts
				|| Mode.ForbiddenPorts != Schema.ForbiddenPorts)
			{
				return false;
			}
		}
		for (int32 Index = 0; Index < Target.Outputs.Num(); ++Index)
		{
			const FCirrovaModuleOutputDeclaration& Output = Target.Outputs[Index];
			const FCirrovaModuleOutputSchema& Schema = Template.Outputs[Index];
			if (Output.Key != Schema.Key
				|| CirrovaModuleDefinitionConvert::ToCoreSamplePhase(Output.Phase) != Schema.Phase
				|| CirrovaModuleDefinitionConvert::ToCoreOutputUnit(Output.Unit) != Schema.Unit
				|| Output.bContinuous != Schema.bContinuous
				|| Output.bRequiresConnection != Schema.bRequiresConnection
				|| Output.Semantics != Schema.Semantics)
			{
				return false;
			}
		}
		for (int32 Index = 0; Index < Target.Parameters.Num(); ++Index)
		{
			if (!ParameterSchemaEquals(Target.Parameters[Index], Template.Parameters[Index])) { return false; }
		}
		for (int32 Index = 0; Index < Target.RoleSlots.Num(); ++Index)
		{
			if (!RoleSlotEquals(Target.RoleSlots[Index], Template.RoleSlots[Index])) { return false; }
		}
		for (int32 Index = 0; Index < Target.DefaultBehaviors.Num(); ++Index)
		{
			const FCirrovaModuleBehaviorDefault& Behavior = Target.DefaultBehaviors[Index];
			const FCirrovaResolvedBehaviorDefault& Schema = Template.Behaviors[Index];
			if (Behavior.BehaviorId != Schema.BehaviorId
				|| Behavior.BehaviorClass.ToSoftObjectPath().ToString() != Schema.BehaviorClass.ToString()
				|| Behavior.Order != Schema.Order
				|| Behavior.bEnabledByDefault != Schema.bEnabledByDefault
				|| Behavior.bRequiresPhysicsModule != Schema.bRequiresPhysicsModule
				|| Behavior.ClaimedResources != Schema.ClaimedResources
				|| Behavior.RequiredCapabilities != Schema.RequiredCapabilities
				|| Behavior.ConfigJson != Schema.ConfigJson)
			{
				return false;
			}
		}
		for (int32 Index = 0; Index < Target.DefaultPresentationRules.Num(); ++Index)
		{
			if (!PresentationRuleEquals(Target.DefaultPresentationRules[Index], Template.PresentationRules[Index]))
			{
				return false;
			}
		}
		return TopologyBindingEquals(Target.TopologyBinding, Template.TopologyBinding);
	}

	const CirrovaEditor::FCirrovaAssetChecklistItem* FindChecklistItem(
		const CirrovaEditor::FCirrovaAssetSettingsAnalysis& Analysis,
		const FName Code,
		const int64 NodeId = 0,
		const int64 EdgeId = 0,
		const FName RoleName = NAME_None,
		const FName ChannelName = NAME_None
	)
	{
		return Analysis.Items.FindByPredicate(
			[Code, NodeId, EdgeId, RoleName, ChannelName](const CirrovaEditor::FCirrovaAssetChecklistItem& Item)
			{
				return Item.Diagnostic.Code == Code
					&& (NodeId == 0 || Item.Diagnostic.NodeId == NodeId)
					&& (EdgeId == 0 || Item.Diagnostic.EdgeId == EdgeId)
					&& (RoleName.IsNone() || Item.Diagnostic.RoleName == RoleName)
					&& (ChannelName.IsNone() || Item.Diagnostic.ChannelName == ChannelName);
			});
	}
}

UCirrovaEditorAssetSelfTestCommandlet::UCirrovaEditorAssetSelfTestCommandlet()
{
	IsClient = false;
	IsEditor = true;
	IsServer = false;
	LogToConsole = true;
	// 无效定义校验会按预期记录 Error 日志；退出码以本 Commandlet 的 Check 结果为准。
	UseCommandletResultAsExitCode = true;
}

int32 UCirrovaEditorAssetSelfTestCommandlet::Main(const FString& Params)
{
	FString Phase = TEXT("All");
	FParse::Value(*Params, TEXT("SelfTestPhase="), Phase);
	FString RootDirectory;
	if (!FParse::Value(*Params, TEXT("SelfTestRoot="), RootDirectory) || RootDirectory.IsEmpty())
	{
		RootDirectory = FPaths::Combine(
			FPaths::ProjectSavedDir(), TEXT("CirrovaTests"),
			FString::Printf(TEXT("DefinitionAssetSelfTest_%s"), *FGuid::NewGuid().ToString(EGuidFormats::Short)));
	}
	RootDirectory = FPaths::ConvertRelativePathToFull(RootDirectory);
	const FString MountDirectory = FPaths::Combine(RootDirectory, TEXT("Mount"));
	const FString ContentDirectory = MountDirectory.EndsWith(TEXT("/")) ? MountDirectory : MountDirectory + TEXT("/");
	FString ProjectContentDirectory = FPaths::ConvertRelativePathToFull(FPaths::ProjectContentDir());
	if (!ProjectContentDirectory.EndsWith(TEXT("/"))) { ProjectContentDirectory += TEXT("/"); }
	const auto IsUnderProjectContent = [&ProjectContentDirectory](const FString& Path)
	{
		FString FullPath = FPaths::ConvertRelativePathToFull(Path);
		FullPath.ReplaceInline(TEXT("\\"), TEXT("/"));
		FString FullDir = ProjectContentDirectory;
		FullDir.ReplaceInline(TEXT("\\"), TEXT("/"));
		const FString RootDir = FullDir.EndsWith(TEXT("/")) ? FullDir.LeftChop(1) : FullDir;
		return FullPath.Equals(RootDir, ESearchCase::IgnoreCase)
			|| FullPath.StartsWith(FullDir, ESearchCase::IgnoreCase);
	};

	TArray<FString> ReportLines;
	int32 FailureCount = 0;
	const auto Check = [&ReportLines, &FailureCount, &Phase](const bool bCondition, const FString& Label)
	{
		const FString Line = FString::Printf(TEXT("[%s][%s] %s"), *Phase, bCondition ? TEXT("PASS") : TEXT("FAIL"), *Label);
		ReportLines.Add(Line);
		UE_LOG(LogCirrovaEditor, Display, TEXT("DefinitionAssetSelfTest: %s"), *Line);
		if (!bCondition) { ++FailureCount; }
	};
	const auto WriteReport = [&ReportLines, &Phase, &RootDirectory, &FailureCount]()
	{
		const FString Path = FPaths::Combine(RootDirectory, FString::Printf(TEXT("DefinitionAssetSelfTest_%s_report.txt"), *Phase));
		ReportLines.Add(FString::Printf(TEXT("Result: %s (%d failures)"),
			FailureCount == 0 ? TEXT("PASS") : TEXT("FAIL"), FailureCount));
		FFileHelper::SaveStringToFile(FString::Join(ReportLines, TEXT("\n")) + TEXT("\n"), *Path,
			FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
		UE_LOG(LogCirrovaEditor, Display, TEXT("DefinitionAssetSelfTest: Report=%s"), *Path);
	};

	UE_LOG(LogCirrovaEditor, Display, TEXT("DefinitionAssetSelfTest: Phase=%s Root=%s"), *Phase, *RootDirectory);
	Check(Phase == TEXT("Write") || Phase == TEXT("Reload") || Phase == TEXT("All"), TEXT("Phase 参数合法: ") + Phase);
	const bool bRootUnderProjectContent = IsUnderProjectContent(ContentDirectory);
	Check(!bRootUnderProjectContent, TEXT("隔离根目录不在项目 Content 目录: ") + ContentDirectory);
	if (FailureCount != 0)
	{
		if (!bRootUnderProjectContent)
		{
			IFileManager::Get().MakeDirectory(*RootDirectory, true);
			WriteReport();
		}
		UE_LOG(LogCirrovaEditor, Error, TEXT("DefinitionAssetSelfTest: 隔离根或 Phase 非法，已中止且未写出资产。"));
		return 1;
	}
	IFileManager::Get().MakeDirectory(*ContentDirectory, true);

	const CirrovaAuthoring::FCirrovaAuthoringSnapshot ExpectedSnapshot = MakeSelfTestSnapshot();
	const uint64 ExpectedHash = CirrovaAuthoring::ComputeSnapshotHash(ExpectedSnapshot);
	const CirrovaModuleGraph::FCirrovaModuleValidationResolver GraphResolver =
		FCirrovaModuleCatalog::Get().MakeValidationResolver();
	FString ExpectedGraphJson;
	FString JsonError;
	Check(ExpectedSnapshot.ModuleGraph.ToJson(ExpectedGraphJson, JsonError, &GraphResolver), TEXT("源模块图 JSON 可序列化: ") + JsonError);

	const TRefCountPtr<UE::PackageName::IMountPoint> MountPoint =
		FPackageName::RegisterMountPoint(SelfTestMountRoot, ContentDirectory);
	Check(MountPoint.IsValid(), TEXT("注册 Saved 隔离挂载点: ") + SelfTestMountRoot + TEXT(" -> ") + ContentDirectory);
	if (!MountPoint.IsValid())
	{
		WriteReport();
		return 1;
	}

	// 最小模块定义资产检查：工厂默认字段 -> 目录注册 -> 按 TypeId 解析。
	{
		UCirrovaModuleDefinitionFactory* ModuleFactory = NewObject<UCirrovaModuleDefinitionFactory>(GetTransientPackage());
		Check(ModuleFactory != nullptr, TEXT("创建 UCirrovaModuleDefinitionFactory"));
		UCirrovaModuleDefinition* ModuleDefinition = ModuleFactory
			? Cast<UCirrovaModuleDefinition>(ModuleFactory->FactoryCreateNew(
				UCirrovaModuleDefinition::StaticClass(), GetTransientPackage(),
				FName(TEXT("EditorSelfTestModuleDefinition")), RF_Transient, nullptr, nullptr))
			: nullptr;
		Check(ModuleDefinition != nullptr
			&& ModuleDefinition->TypeId == FName(TEXT("EditorSelfTestModuleDefinition"))
			&& !ModuleDefinition->DisplayName.IsEmpty()
			&& ModuleDefinition->SchemaVersion == 1
			&& ModuleDefinition->GraphTypeId != 0,
			TEXT("模块定义工厂生成默认身份/版本/GraphTypeId"));
		if (ModuleDefinition)
		{
			FCirrovaModuleCatalog& Catalog = FCirrovaModuleCatalog::Get();
			Catalog.RegisterDefinition(ModuleDefinition);
			FCirrovaResolvedModuleDefinition Resolved;
			FString ResolveError;
			const bool bResolved = Catalog.ResolveByTypeId(ModuleDefinition->TypeId, Resolved, &ResolveError);
			Check(bResolved && Resolved.TypeId == ModuleDefinition->TypeId,
				TEXT("模块定义目录注册并按 TypeId 解析: ") + ResolveError);
			Catalog.UnregisterDefinition(ModuleDefinition);
		}
	}

	const FString ValidPackageName = SelfTestMountRoot + TEXT("PersistDefinition");
	const FString InvalidPackageName = SelfTestMountRoot + TEXT("InvalidDefinition");
	const FString CopyPackageName = SelfTestMountRoot + TEXT("PersistDefinitionCopy");
	const FString ValidFileName = FPackageName::LongPackageNameToFilename(ValidPackageName, FPackageName::GetAssetPackageExtension());
	const FString InvalidFileName = FPackageName::LongPackageNameToFilename(InvalidPackageName, FPackageName::GetAssetPackageExtension());
	const FString CopyFileName = FPackageName::LongPackageNameToFilename(CopyPackageName, FPackageName::GetAssetPackageExtension());

	const auto WritePhase = [&]() -> bool
	{
		UCirrovaVehicleDefinitionFactory* Factory = NewObject<UCirrovaVehicleDefinitionFactory>(GetTransientPackage());
		Check(Factory != nullptr, TEXT("创建 UCirrovaVehicleDefinitionFactory"));
		const auto SaveDefinition = [&](const FString& PackageName, const FString& AssetName,
			const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot, const FString& ExpectedFile,
			const bool bWriteEditorData) -> bool
		{
			UPackage* Package = CreatePackage(*PackageName);
			UCirrovaVehicleDefinition* Asset = (Package && Factory)
				? Cast<UCirrovaVehicleDefinition>(Factory->FactoryCreateNew(
					UCirrovaVehicleDefinition::StaticClass(), Package, FName(*AssetName),
					RF_Public | RF_Standalone, nullptr, nullptr))
				: nullptr;
			Check(Asset != nullptr, FString::Printf(TEXT("工厂创建定义资产: %s"), *PackageName));
			if (!Asset) { return false; }
			CirrovaAuthoring::ApplySnapshotToDefinition(Snapshot, Asset);
			if (bWriteEditorData)
			{
#if WITH_EDITORONLY_DATA
				FCirrovaEditorNodePlacement Placement;
				Placement.StableId = 1;
				Placement.Position = FVector2D(12.0, 34.0);
				Asset->EditorData.ModuleGraph.bHasNodePlacements = true;
				Asset->EditorData.ModuleGraph.NodePlacements.Add(Placement);
#endif
			}
			FString SaveError;
			const bool bSaved = CirrovaEditor::SaveOpenedDefinitionExplicit(Asset, SaveError);
			Check(bSaved, FString::Printf(TEXT("SaveOpenedDefinitionExplicit 保存: %s %s"), *PackageName, *SaveError));
			Check(IFileManager::Get().FileExists(*ExpectedFile), TEXT(".uasset 已写出: ") + ExpectedFile);
			Check(!IsUnderProjectContent(ExpectedFile),
				TEXT(".uasset 未写入项目 Content 目录: ") + ExpectedFile);
			return bSaved;
		};
		SaveDefinition(ValidPackageName, TEXT("PersistDefinition"), ExpectedSnapshot, ValidFileName, true);
		SaveDefinition(InvalidPackageName, TEXT("InvalidDefinition"), MakeInvalidSnapshot(), InvalidFileName, false);

		// 卸载写入阶段的内存包，便于同一进程 All 模式或下一进程从磁盘重新加载。
		TArray<UPackage*> ToUnload;
		for (const FString& PackageName : { ValidPackageName, InvalidPackageName })
		{
			if (UPackage* Package = FindPackage(nullptr, *PackageName))
			{
				ToUnload.Add(Package);
			}
		}
		if (!ToUnload.IsEmpty())
		{
			FText UnloadError;
			const bool bUnloaded = UPackageTools::UnloadPackages(ToUnload, UnloadError, true);
			Check(bUnloaded, TEXT("写入阶段后卸载内存包: ") + UnloadError.ToString());
		}
		ReportLines.Add(TEXT("ExpectedHash=") + LexToString(ExpectedHash));
		ReportLines.Add(TEXT("ValidAsset=") + ValidFileName);
		ReportLines.Add(TEXT("InvalidAsset=") + InvalidFileName);
		return FailureCount == 0;
	};

	const auto ReloadPhase = [&]() -> bool
	{
		for (const FString& File : { ValidFileName, InvalidFileName })
		{
			Check(IFileManager::Get().FileExists(*File), TEXT("磁盘上存在隔离资产: ") + File);
		}
		const auto LoadDefinition = [&](const FString& PackageName, const FString& AssetName) -> UCirrovaVehicleDefinition*
		{
			UPackage* Package = LoadPackage(nullptr, *PackageName, LOAD_None);
			UCirrovaVehicleDefinition* Asset = Package
				? FindObject<UCirrovaVehicleDefinition>(Package, *AssetName)
				: nullptr;
			Check(Asset != nullptr, FString::Printf(TEXT("从磁盘重新加载: %s.%s"), *PackageName, *AssetName));
			return Asset;
		};
		UCirrovaVehicleDefinition* ReloadedValid = LoadDefinition(ValidPackageName, TEXT("PersistDefinition"));
		UCirrovaVehicleDefinition* ReloadedInvalid = LoadDefinition(InvalidPackageName, TEXT("InvalidDefinition"));
		if (!ReloadedValid || !ReloadedInvalid)
		{
			return false;
		}

		// 编辑器布局数据不属于规范快照，重载后应完整保留且不影响规范哈希。
#if WITH_EDITORONLY_DATA
		const FCirrovaDefinitionEditorData& EditorData = ReloadedValid->EditorData;
		const bool bPlacementPreserved = EditorData.ModuleGraph.NodePlacements.Num() == 1
			&& EditorData.ModuleGraph.NodePlacements[0].StableId == 1
			&& EditorData.ModuleGraph.NodePlacements[0].Position.Equals(FVector2D(12.0, 34.0), 1.0e-4);
		Check(EditorData.ModuleGraph.bHasNodePlacements && bPlacementPreserved,
			FString::Printf(TEXT("EditorData 跨重载保留: bHasNodePlacements=%d placements=%d"),
				EditorData.ModuleGraph.bHasNodePlacements ? 1 : 0,
				EditorData.ModuleGraph.NodePlacements.Num()));
#endif

		const CirrovaAuthoring::FCirrovaAuthoringSnapshot ReloadedSnapshot =
			CirrovaAuthoring::CaptureDefinitionSnapshot(ReloadedValid);
		const uint64 ReloadedHash = CirrovaAuthoring::ComputeSnapshotHash(ReloadedSnapshot);
		Check(ReloadedHash == ExpectedHash, FString::Printf(TEXT("跨进程重载哈希无漂移: %llu == %llu"),
			static_cast<unsigned long long>(ExpectedHash), static_cast<unsigned long long>(ReloadedHash)));
		Check(InputContractEquals(ReloadedSnapshot.InputContract, ExpectedSnapshot.InputContract),
			TEXT("跨进程重载输入契约无漂移"));
		FString ReloadedGraphJson;
		Check(ReloadedSnapshot.ModuleGraph.ToJson(ReloadedGraphJson, JsonError, &GraphResolver) && ReloadedGraphJson == ExpectedGraphJson,
			TEXT("跨进程重载模块图 JSON 无漂移"));
		const CirrovaAuthoring::FCirrovaPreCookReport CookReport =
			CirrovaAuthoring::ValidateDefinitionForCook(ReloadedValid);
		Check(CookReport.bPassed && CookReport.CanonicalHash == ExpectedHash,
			TEXT("跨进程重载后 ValidateDefinitionForCook 通过且哈希一致: ") + CookReport.Describe());

		// 1) 通过 UEditorValidatorSubsystem 自动发现并执行注册校验器（有效/无效）。
		UEditorValidatorSubsystem* Subsystem = GEditor
			? GEditor->GetEditorSubsystem<UEditorValidatorSubsystem>() : nullptr;
		Check(Subsystem != nullptr, TEXT("获取编辑器校验子系统 UEditorValidatorSubsystem"));
		if (Subsystem)
		{
			const FAssetData ValidData(ReloadedValid);
			const FAssetData InvalidData(ReloadedInvalid);
			Check(ValidData.IsValid() && InvalidData.IsValid(), TEXT("构造两份 FAssetData"));
			TArray<FAssetData> AssetDataList;
			AssetDataList.Add(ValidData);
			AssetDataList.Add(InvalidData);
			FValidateAssetsSettings Settings;
			Settings.bSilent = true;
			Settings.bCollectPerAssetDetails = true;
			Settings.bSkipExcludedDirectories = false;
			Settings.bShowIfNoFailures = false;
			Settings.bLoadAssetsForValidation = true;
			Settings.ValidationUsecase = EDataValidationUsecase::Commandlet;
			Settings.ShowMessageLogSeverity.Reset();
			FValidateAssetsResults Results;
			Subsystem->ValidateAssetsWithSettings(AssetDataList, Settings, Results);
			const FTopLevelAssetPath ValidatorPath = UCirrovaVehicleDefinitionValidator::StaticClass()->GetClassPathName();
			const FValidatorStatistics* Stats = Results.ValidatorStatistics.Find(ValidatorPath);
			Check(Stats != nullptr && Stats->AssetsValidated >= 2,
				FString::Printf(TEXT("校验子系统自动发现 UCirrovaVehicleDefinitionValidator 并运行（AssetsValidated=%d, 全部统计=%d）"),
					Stats ? Stats->AssetsValidated : 0, Results.ValidatorStatistics.Num()));
			Check(Results.NumRequested == 2 && Results.NumChecked == 2,
				FString::Printf(TEXT("校验子系统检查数量（requested=%d checked=%d valid=%d invalid=%d warnings=%d skipped=%d）"),
					Results.NumRequested, Results.NumChecked, Results.NumValid, Results.NumInvalid,
					Results.NumWarnings, Results.NumSkipped));
			EDataValidationResult DetailResult = EDataValidationResult::NotValidated;
			FString DetailText = FindDetailErrorsAndWarnings(Results, FName(TEXT("PersistDefinition")), DetailResult);
			Check(DetailResult == EDataValidationResult::Valid && !DetailText.Contains(TEXT("Cook.")),
				TEXT("校验子系统有效资产结果 Valid 且无错误: ") + DetailText);
			DetailResult = EDataValidationResult::NotValidated;
			DetailText = FindDetailErrorsAndWarnings(Results, FName(TEXT("InvalidDefinition")), DetailResult);
			Check(DetailResult == EDataValidationResult::Invalid
				&& (DetailText.Contains(TEXT("Cook.MissingModuleType"))
					|| DetailText.Contains(TEXT("Module.DefinitionMissing"))
					|| DetailText.Contains(TEXT("MissingModule"))),
				TEXT("校验子系统无效资产结果 Invalid 且包含模块定义缺失诊断: ") + DetailText);

			// 与直接调用校验器结果对照，确认自动发现路径与直接调用一致。
			TStrongObjectPtr<UCirrovaVehicleDefinitionValidator> DirectValidator(
				NewObject<UCirrovaVehicleDefinitionValidator>(GetTransientPackage()));
			FDataValidationContext GoodContext;
			FDataValidationContext BadContext;
			const EDataValidationResult DirectGood = DirectValidator->ValidateLoadedAsset(FAssetData(), ReloadedValid, GoodContext);
			const EDataValidationResult DirectBad = DirectValidator->ValidateLoadedAsset(FAssetData(), ReloadedInvalid, BadContext);
			Check(DirectGood == EDataValidationResult::Valid && GoodContext.GetNumErrors() == 0
				&& DirectBad == EDataValidationResult::Invalid && BadContext.GetNumErrors() > 0,
				FString::Printf(TEXT("直接调用结果与自动发现预期一致（valid=%d invalid=%d errors=%u）"),
					static_cast<int32>(DirectGood), static_cast<int32>(DirectBad),
					BadContext.GetNumErrors()));
		}

		// 2) 通过 AssetTools 复制定义资产到隔离挂载目录，保存后重新加载副本验证 canonical 数据一致。
		FAssetToolsModule& AssetToolsModule = FModuleManager::LoadModuleChecked<FAssetToolsModule>(TEXT("AssetTools"));
		IAssetTools& AssetTools = AssetToolsModule.Get();
		UObject* DuplicatedObject = AssetTools.DuplicateAsset(
			TEXT("PersistDefinitionCopy"), TEXT("/CirrovaEditorSelfTest"), ReloadedValid);
		UCirrovaVehicleDefinition* Duplicated = Cast<UCirrovaVehicleDefinition>(DuplicatedObject);
		Check(Duplicated != nullptr && Duplicated != ReloadedValid,
			FString::Printf(TEXT("AssetTools 复制资产到隔离目录: %s"), Duplicated ? *Duplicated->GetPathName() : TEXT("<null>")));
		if (Duplicated)
		{
			FString CopySaveError;
			const int32 CopyFlags = Duplicated->GetPackage() ? static_cast<int32>(Duplicated->GetPackage()->GetFlags()) : -1;
			const bool bCopySaved = CirrovaEditor::SaveOpenedDefinitionExplicit(Duplicated, CopySaveError);
			Check(bCopySaved, FString::Printf(TEXT("副本显式保存（flags=0x%X）: %s"), CopyFlags, *CopySaveError));
			Check(IFileManager::Get().FileExists(*CopyFileName), TEXT("副本 .uasset 已写出: ") + CopyFileName);
			Check(!IsUnderProjectContent(CopyFileName),
				TEXT("副本 .uasset 未写入项目 Content 目录"));

			if (UPackage* CopyPackage = Duplicated->GetPackage())
			{
				TArray<UPackage*> CopyPackages;
				CopyPackages.Add(CopyPackage);
				FText CopyUnloadError;
				UPackageTools::UnloadPackages(CopyPackages, CopyUnloadError, true);
			}
			UPackage* ReloadedCopyPackage = LoadPackage(nullptr, *CopyPackageName, LOAD_None);
			UCirrovaVehicleDefinition* ReloadedCopy = ReloadedCopyPackage
				? FindObject<UCirrovaVehicleDefinition>(ReloadedCopyPackage, TEXT("PersistDefinitionCopy"))
				: nullptr;
			Check(ReloadedCopy != nullptr, TEXT("从磁盘重新加载副本: ") + CopyPackageName);
			if (ReloadedCopy)
			{
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot CopySnapshot =
					CirrovaAuthoring::CaptureDefinitionSnapshot(ReloadedCopy);
				const uint64 CopyHash = CirrovaAuthoring::ComputeSnapshotHash(CopySnapshot);
				Check(CopyHash == ExpectedHash, FString::Printf(TEXT("重载副本哈希无漂移: %llu == %llu"),
					static_cast<unsigned long long>(ExpectedHash), static_cast<unsigned long long>(CopyHash)));
				Check(InputContractEquals(CopySnapshot.InputContract, ExpectedSnapshot.InputContract),
					TEXT("重载副本输入契约无漂移"));
				FString CopyGraphJson;
				Check(CopySnapshot.ModuleGraph.ToJson(CopyGraphJson, JsonError, &GraphResolver) && CopyGraphJson == ExpectedGraphJson,
					TEXT("重载副本模块图 JSON 无漂移"));
				const CirrovaAuthoring::FCirrovaPreCookReport CopyCookReport =
					CirrovaAuthoring::ValidateDefinitionForCook(ReloadedCopy);
				Check(CopyCookReport.bPassed && CopyCookReport.CanonicalHash == ExpectedHash,
					TEXT("重载副本 ValidateDefinitionForCook 通过且哈希一致"));
				if (Subsystem)
				{
					FValidateAssetsSettings CopySettings;
					CopySettings.bSilent = true;
					CopySettings.bCollectPerAssetDetails = true;
					CopySettings.bSkipExcludedDirectories = false;
					CopySettings.bShowIfNoFailures = false;
					CopySettings.ValidationUsecase = EDataValidationUsecase::Commandlet;
					CopySettings.ShowMessageLogSeverity.Reset();
					FValidateAssetsResults CopyResults;
					TArray<FAssetData> CopyDataList;
					CopyDataList.Add(FAssetData(ReloadedCopy));
					Subsystem->ValidateAssetsWithSettings(CopyDataList, CopySettings, CopyResults);
					EDataValidationResult CopyDetailResult = EDataValidationResult::NotValidated;
					const FString CopyDetailText = FindDetailErrorsAndWarnings(
						CopyResults, FName(TEXT("PersistDefinitionCopy")), CopyDetailResult);
					Check(CopyDetailResult == EDataValidationResult::Valid && CopyResults.NumInvalid == 0,
						TEXT("校验子系统验证重载副本有效: ") + CopyDetailText);
				}
			}
			if (ReloadedCopyPackage)
			{
				TArray<UPackage*> CopyPackages;
				CopyPackages.Add(ReloadedCopyPackage);
				FText CopyUnloadError;
				UPackageTools::UnloadPackages(CopyPackages, CopyUnloadError, true);
			}
		}

		TArray<UPackage*> LoadedPackages;
		for (const FString& PackageName : { ValidPackageName, InvalidPackageName })
		{
			if (UPackage* Package = FindPackage(nullptr, *PackageName))
			{
				LoadedPackages.Add(Package);
			}
		}
		if (!LoadedPackages.IsEmpty())
		{
			FText UnloadError;
			UPackageTools::UnloadPackages(LoadedPackages, UnloadError, true);
		}
		ReportLines.Add(TEXT("ExpectedHash=") + LexToString(ExpectedHash));
		ReportLines.Add(TEXT("ReloadedHash=") + LexToString(ReloadedHash));
		ReportLines.Add(TEXT("ValidAsset=") + ValidFileName);
		ReportLines.Add(TEXT("CopyAsset=") + CopyFileName);
		return FailureCount == 0;
	};

	if (Phase == TEXT("Write"))
	{
		WritePhase();
	}
	else if (Phase == TEXT("Reload"))
	{
		ReloadPhase();
	}
	else
	{
		if (WritePhase())
		{
			ReloadPhase();
		}
	}

	// 内置模块定义与目录解析检查。
	{
		FCirrovaModuleCatalog& Catalog = FCirrovaModuleCatalog::Get();
		FCirrovaResolvedModuleDefinition EngineResolved;
		FString EngineError;
		const bool bEngineResolved = Catalog.ResolveByTypeId(FName(TEXT("Engine")), EngineResolved, &EngineError);
		Check(bEngineResolved
			&& EngineResolved.bIsBuiltIn
			&& EngineResolved.TopologyBinding.bCreatesTopologyNode
			&& EngineResolved.TopologyBinding.NodeKind == FName(TEXT("Engine")),
			TEXT("内置 Engine 模块定义解析与拓扑绑定: ") + EngineError);

		FCirrovaResolvedModuleDefinition DriveshaftResolved;
		FString DriveshaftError;
		const bool bDriveshaftResolved = Catalog.ResolveByTypeId(FName(TEXT("Driveshaft")), DriveshaftResolved, &DriveshaftError);
		Check(bDriveshaftResolved
			&& DriveshaftResolved.bIsBuiltIn
			&& DriveshaftResolved.TopologyBinding.bCreatesTopologyNode,
			TEXT("内置 Driveshaft 模块定义解析与拓扑绑定: ") + DriveshaftError);

		FCirrovaResolvedModuleDefinition WheelResolved;
		FString WheelError;
		const bool bWheelResolved = Catalog.ResolveByTypeId(FName(TEXT("Wheel")), WheelResolved, &WheelError);
		Check(bWheelResolved
			&& WheelResolved.bIsBuiltIn
			&& WheelResolved.TopologyBinding.bCreatesTopologyNode
			&& !WheelResolved.RoleSlots.IsEmpty(),
			TEXT("内置 Wheel 模块定义解析、拓扑绑定与角色槽: ") + WheelError);

		FCirrovaResolvedModuleDefinition ChassisResolved;
		FString ChassisError;
		const bool bChassisResolved = Catalog.ResolveByTypeId(FName(TEXT("Chassis")), ChassisResolved, &ChassisError);
		Check(bChassisResolved
			&& ChassisResolved.bIsBuiltIn
			&& ChassisResolved.TopologyBinding.bCreatesTopologyNode
			&& ChassisResolved.TopologyBinding.NodeKind == FName(TEXT("Chassis"))
			&& !ChassisResolved.RoleSlots.IsEmpty(),
			TEXT("内置 Chassis 模块定义解析、拓扑绑定与角色槽: ") + ChassisError);

		FCirrovaResolvedModuleDefinition SuspensionResolved;
		FString SuspensionError;
		const bool bSuspensionResolved = Catalog.ResolveByTypeId(FName(TEXT("Suspension")), SuspensionResolved, &SuspensionError);
		Check(!bSuspensionResolved, TEXT("内置模块定义不包含 Suspension"));

		TArray<FCirrovaResolvedModuleDefinition> EffectiveLibrary;
		Catalog.GetEffectiveLibrary(EffectiveLibrary);
		const bool bHasTopologyModules = EffectiveLibrary.ContainsByPredicate(
			[](const FCirrovaResolvedModuleDefinition& Entry)
			{
				return Entry.TypeId == FName(TEXT("Engine"))
					|| Entry.TypeId == FName(TEXT("Driveshaft"))
					|| Entry.TypeId == FName(TEXT("Wheel"))
					|| Entry.TypeId == FName(TEXT("Chassis"));
			});
		Check(bHasTopologyModules, TEXT("模块目录有效库包含 Engine/Driveshaft/Wheel/Chassis"));
	}

	// 内置模块模板查找、填充与瞬态覆盖解析。
	{
		FCirrovaModuleCatalog& Catalog = FCirrovaModuleCatalog::Get();

		FCirrovaResolvedModuleDefinition PropellerTemplate;
		const bool bFoundPropeller = CirrovaEditor::FindBuiltInModuleTemplate(
			FName(TEXT("Propeller")), PropellerTemplate);
		Check(bFoundPropeller
			&& PropellerTemplate.bIsBuiltIn
			&& PropellerTemplate.TypeId == FName(TEXT("Propeller")),
			TEXT("查找内置 Propeller 模板"));

		UCirrovaModuleDefinition* PropellerDefinition = NewObject<UCirrovaModuleDefinition>(
			GetTransientPackage(), NAME_None, RF_Transient);
		Check(PropellerDefinition != nullptr, TEXT("创建 Propeller 瞬态模块定义"));
		if (PropellerDefinition && bFoundPropeller)
		{
			PropellerDefinition->SchemaVersion = 7;
			FString ApplyError;
			const bool bApplied = CirrovaEditor::ApplyBuiltInModuleTemplate(
				*PropellerDefinition, PropellerTemplate, ApplyError);
			Check(bApplied, TEXT("填充 Propeller 内置模板: ") + ApplyError);
			Check(bApplied && ModuleDefinitionMatchesTemplate(*PropellerDefinition, PropellerTemplate),
				TEXT("Propeller 模板字段复制一致（身份/端口/模式/输出/参数/角色槽/行为/表现规则/拓扑绑定）"));
			Check(PropellerDefinition->SchemaVersion == 7, TEXT("填充模板保留 SchemaVersion"));
			if (bApplied)
			{
				Catalog.RegisterDefinition(PropellerDefinition);
				FCirrovaResolvedModuleDefinition PropellerResolved;
				FString ResolveError;
				const bool bResolved = Catalog.ResolveByTypeId(
					PropellerDefinition->TypeId, PropellerResolved, &ResolveError);
				Check(bResolved
					&& !PropellerResolved.bIsBuiltIn
					&& ResolvedFieldsMatch(PropellerResolved, PropellerTemplate),
					TEXT("Propeller 覆盖定义注册解析并与模板一致: ") + ResolveError);
				Check(bResolved
					&& PropellerResolved.ExecutorId == PropellerTemplate.ExecutorId
					&& PropellerResolved.bHasPhysicsExecutor == PropellerTemplate.bHasPhysicsExecutor,
					TEXT("Propeller 覆盖定义保留物理执行器声明"));
				Catalog.UnregisterDefinition(PropellerDefinition);
			}
		}

		FCirrovaResolvedModuleDefinition EngineTemplate;
		const bool bFoundEngine = CirrovaEditor::FindBuiltInModuleTemplate(
			FName(TEXT("Engine")), EngineTemplate);
		Check(bFoundEngine
			&& EngineTemplate.bIsBuiltIn
			&& EngineTemplate.TypeId == FName(TEXT("Engine")),
			TEXT("查找内置 Engine 模板"));

		UCirrovaModuleDefinition* EngineDefinition = NewObject<UCirrovaModuleDefinition>(
			GetTransientPackage(), NAME_None, RF_Transient);
		Check(EngineDefinition != nullptr, TEXT("创建 Engine 瞬态模块定义"));
		if (EngineDefinition && bFoundEngine)
		{
			FString ApplyError;
			const bool bApplied = CirrovaEditor::ApplyBuiltInModuleTemplate(
				*EngineDefinition, EngineTemplate, ApplyError);
			Check(bApplied, TEXT("填充 Engine 内置模板: ") + ApplyError);
			Check(bApplied && ModuleDefinitionMatchesTemplate(*EngineDefinition, EngineTemplate),
				TEXT("Engine 模板字段复制一致（含拓扑绑定、参数元数据与角色槽）"));
			Check(bApplied
				&& EngineDefinition->TopologyBinding.bCreatesTopologyNode
				&& EngineDefinition->TopologyBinding.NodeKind == FName(TEXT("Engine"))
				&& EngineDefinition->TopologyBinding.ParameterToNodeField.Num() == EngineTemplate.TopologyBinding.ParameterToNodeField.Num()
				&& EngineDefinition->Parameters.Num() == EngineTemplate.Parameters.Num()
				&& EngineDefinition->RoleSlots.Num() == EngineTemplate.RoleSlots.Num(),
				TEXT("Engine 模板拓扑绑定、参数与角色槽数量复制一致"));
			if (bApplied)
			{
				Catalog.RegisterDefinition(EngineDefinition);
				FCirrovaResolvedModuleDefinition Resolved;
				FString ResolveError;
				const bool bResolved = Catalog.ResolveByTypeId(
					EngineDefinition->TypeId, Resolved, &ResolveError);
				Check(bResolved
					&& !Resolved.bIsBuiltIn
					&& ResolvedFieldsMatch(Resolved, EngineTemplate),
					TEXT("Engine 覆盖定义注册解析并与模板一致: ") + ResolveError);
				Catalog.UnregisterDefinition(EngineDefinition);
			}
		}

		FCirrovaResolvedModuleDefinition ChassisTemplate;
		const bool bFoundChassis = CirrovaEditor::FindBuiltInModuleTemplate(
			FName(TEXT("Chassis")), ChassisTemplate);
		Check(bFoundChassis
			&& ChassisTemplate.bIsBuiltIn
			&& ChassisTemplate.TypeId == FName(TEXT("Chassis"))
			&& !ChassisTemplate.RoleSlots.IsEmpty(),
			TEXT("查找内置 Chassis 模板并包含角色槽"));

		UCirrovaModuleDefinition* ChassisDefinition = NewObject<UCirrovaModuleDefinition>(
			GetTransientPackage(), NAME_None, RF_Transient);
		Check(ChassisDefinition != nullptr, TEXT("创建 Chassis 瞬态模块定义"));
		if (ChassisDefinition && bFoundChassis)
		{
			FString ApplyError;
			const bool bApplied = CirrovaEditor::ApplyBuiltInModuleTemplate(
				*ChassisDefinition, ChassisTemplate, ApplyError);
			Check(bApplied, TEXT("填充 Chassis 内置模板: ") + ApplyError);
			Check(bApplied && ModuleDefinitionMatchesTemplate(*ChassisDefinition, ChassisTemplate),
				TEXT("Chassis 模板字段复制一致（含角色槽）"));
			Check(bApplied
				&& ChassisDefinition->RoleSlots.Num() == ChassisTemplate.RoleSlots.Num()
				&& RoleSlotsEqual(ChassisDefinition->RoleSlots, ChassisTemplate.RoleSlots)
				&& !ChassisDefinition->RoleSlots.IsEmpty(),
				TEXT("Chassis 模板复制角色槽列表"));
			if (bApplied)
			{
				Catalog.RegisterDefinition(ChassisDefinition);
				FCirrovaResolvedModuleDefinition Resolved;
				FString ResolveError;
				const bool bResolved = Catalog.ResolveByTypeId(
					ChassisDefinition->TypeId, Resolved, &ResolveError);
				Check(bResolved
					&& !Resolved.bIsBuiltIn
					&& ResolvedFieldsMatch(Resolved, ChassisTemplate)
					&& RoleSlotsEqual(Resolved.RoleSlots, ChassisTemplate.RoleSlots),
					TEXT("Chassis 覆盖定义注册解析并与模板一致: ") + ResolveError);
				Catalog.UnregisterDefinition(ChassisDefinition);
			}
		}

		FCirrovaResolvedModuleDefinition SuspensionTemplate;
		const bool bFoundSuspension = CirrovaEditor::FindBuiltInModuleTemplate(
			FName(TEXT("Suspension")), SuspensionTemplate);
		Check(!bFoundSuspension, TEXT("内置模板不包含 Suspension"));

		FCirrovaResolvedModuleDefinition UnknownTemplate;
		const bool bFoundUnknown = CirrovaEditor::FindBuiltInModuleTemplate(
			FName(TEXT("EditorSelfTestUnknownBuiltIn")), UnknownTemplate);
		Check(!bFoundUnknown, TEXT("未知 TypeId 不匹配内置模板"));

		UCirrovaModuleDefinition* InvalidTarget = NewObject<UCirrovaModuleDefinition>(
			GetTransientPackage(), NAME_None, RF_Transient);
		FCirrovaResolvedModuleDefinition InvalidTemplate;
		FString InvalidApplyError;
		const bool bInvalidApplied = InvalidTarget
			&& CirrovaEditor::ApplyBuiltInModuleTemplate(*InvalidTarget, InvalidTemplate, InvalidApplyError);
		Check(InvalidTarget != nullptr && !bInvalidApplied && !InvalidApplyError.IsEmpty(),
			TEXT("无效内置模板输入被拒绝: ") + InvalidApplyError);

		FCirrovaResolvedModuleDefinition MissingGraphTemplate;
		MissingGraphTemplate.TypeId = FName(TEXT("EditorSelfTestTemplate"));
		FString MissingGraphError;
		const bool bMissingGraphApplied = InvalidTarget
			&& CirrovaEditor::ApplyBuiltInModuleTemplate(*InvalidTarget, MissingGraphTemplate, MissingGraphError);
		Check(InvalidTarget != nullptr && !bMissingGraphApplied && !MissingGraphError.IsEmpty(),
			TEXT("缺少 GraphTypeId 的内置模板被拒绝: ") + MissingGraphError);
	}

	// 输入契约与模块图检查分析器。
	{
		FCirrovaModuleCatalog& Catalog = FCirrovaModuleCatalog::Get();

		// (a) 角色重复绑定、未知角色槽与跳转定位。
		UCirrovaModuleDefinition* RoleDefinition = NewObject<UCirrovaModuleDefinition>(
			GetTransientPackage(), NAME_None, RF_Transient);
		RoleDefinition->TypeId = FName(TEXT("EditorSelfTestRoleModule"));
		RoleDefinition->DisplayName = FText::FromString(TEXT("自检角色模块"));
		RoleDefinition->GraphTypeId = 900003;
		FCirrovaModuleRoleSlotDefinition& RoleSlot = RoleDefinition->RoleSlots.AddDefaulted_GetRef();
		RoleSlot.SlotName = FName(TEXT("Wheel"));
		Catalog.RegisterDefinition(RoleDefinition);

		CirrovaAuthoring::FCirrovaAuthoringSnapshot RoleSnapshot = MakeSelfTestSnapshot();
		RoleSnapshot.ModuleGraph.Modules[0].TypeId = RoleDefinition->TypeId;
		FCirrovaModuleRoleBinding& FirstBinding = RoleSnapshot.ModuleGraph.Modules[0].RoleBindings.AddDefaulted_GetRef();
		FirstBinding.SlotName = FName(TEXT("Wheel"));
		FirstBinding.RoleName = FName(TEXT("FrontLeft"));
		FCirrovaGraphModule& SecondModule = RoleSnapshot.ModuleGraph.Modules.AddDefaulted_GetRef();
		SecondModule.StableId = 78;
		SecondModule.TypeId = RoleDefinition->TypeId;
		FCirrovaModuleRoleBinding& SecondBinding = SecondModule.RoleBindings.AddDefaulted_GetRef();
		SecondBinding.SlotName = FName(TEXT("Wheel"));
		SecondBinding.RoleName = FName(TEXT("FrontLeft"));
		FCirrovaModuleRoleBinding& UnknownBinding = SecondModule.RoleBindings.AddDefaulted_GetRef();
		UnknownBinding.SlotName = FName(TEXT("NoSuchSlot"));
		UnknownBinding.RoleName = FName(TEXT("GhostRole"));

		const CirrovaEditor::FCirrovaAssetSettingsAnalysis RoleAnalysis = CirrovaEditor::AnalyzeAssetSettings(
			RoleSnapshot, nullptr, TEXT("/CirrovaEditorSelfTest/AnalyzerRole"));
		const CirrovaEditor::FCirrovaAssetChecklistItem* DuplicateRoleItem = FindChecklistItem(
			RoleAnalysis, FName(TEXT("Role.Duplicate")), 78, 0, FName(TEXT("FrontLeft")));
		Check(DuplicateRoleItem != nullptr && DuplicateRoleItem->bError
			&& !DuplicateRoleItem->DisplayText.IsEmpty() && !DuplicateRoleItem->Detail.IsEmpty(),
			TEXT("重复角色名产生错误清单条目"));
		CirrovaAuthoring::FCirrovaAuthoringDiagnostic DuplicateRoleDiagnostic;
		if (DuplicateRoleItem)
		{
			DuplicateRoleDiagnostic = DuplicateRoleItem->Diagnostic;
		}
		CirrovaAuthoring::FCirrovaAuthoringSession RoleSession;
		RoleSession.InitializeFromSnapshot(RoleSnapshot);
		const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget DuplicateRoleTarget =
			RoleSession.ResolveJumpTarget(DuplicateRoleDiagnostic);
		Check(DuplicateRoleItem != nullptr
			&& DuplicateRoleTarget.bResolved
			&& DuplicateRoleTarget.NodeId == 78,
			TEXT("重复角色名条目可定位到对应模块节点"));

		const CirrovaEditor::FCirrovaAssetChecklistItem* UnknownSlotItem = FindChecklistItem(
			RoleAnalysis, FName(TEXT("Role.SlotUnknown")), 78);
		Check(UnknownSlotItem != nullptr && UnknownSlotItem->bError,
			TEXT("未知角色槽绑定产生错误清单条目"));
		Catalog.UnregisterDefinition(RoleDefinition);

		// (b) 缺失模块定义 -> 条目携带节点定位并解析到模块节点。
		CirrovaAuthoring::FCirrovaAuthoringSnapshot MissingModuleSnapshot = MakeSelfTestSnapshot();
		MissingModuleSnapshot.ModuleGraph.Modules[0].TypeId = FName(TEXT("EditorSelfTestMissingModuleType"));
		const CirrovaEditor::FCirrovaAssetSettingsAnalysis MissingModuleAnalysis = CirrovaEditor::AnalyzeAssetSettings(
			MissingModuleSnapshot, nullptr, TEXT("/CirrovaEditorSelfTest/AnalyzerMissingModule"));
		const CirrovaEditor::FCirrovaAssetChecklistItem* MissingModuleItem = FindChecklistItem(
			MissingModuleAnalysis, FName(TEXT("Module.DefinitionMissing")), 77);
		Check(MissingModuleItem != nullptr && MissingModuleItem->bError && !MissingModuleItem->Detail.IsEmpty(),
			TEXT("缺失模块定义产生清单条目"));
		CirrovaAuthoring::FCirrovaAuthoringDiagnostic MissingModuleDiagnostic;
		if (MissingModuleItem)
		{
			MissingModuleDiagnostic = MissingModuleItem->Diagnostic;
		}
		CirrovaAuthoring::FCirrovaAuthoringSession MissingModuleSession;
		MissingModuleSession.InitializeFromSnapshot(MissingModuleSnapshot);
		const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget MissingModuleTarget =
			MissingModuleSession.ResolveJumpTarget(MissingModuleDiagnostic);
		Check(MissingModuleItem != nullptr && MissingModuleTarget.bResolved
			&& MissingModuleTarget.FocusKind == FName(TEXT("ModuleNode"))
			&& MissingModuleTarget.GraphKind == FName(TEXT("ModuleGraph"))
			&& MissingModuleTarget.NodeId == 77,
			TEXT("缺失模块定义条目可定位到模块节点"));

		// 行为类路径不可加载 -> 生成行为类条目并定位到模块节点。
		UCirrovaModuleDefinition* BadBehaviorDefinition = NewObject<UCirrovaModuleDefinition>(
			GetTransientPackage(), NAME_None, RF_Transient);
		BadBehaviorDefinition->TypeId = FName(TEXT("EditorSelfTestAnalyzerBehaviorModule"));
		BadBehaviorDefinition->GraphTypeId = 900002;
		FCirrovaModuleBehaviorDefault& BadBehavior = BadBehaviorDefinition->DefaultBehaviors.AddDefaulted_GetRef();
		BadBehavior.BehaviorId = FName(TEXT("Idle"));
		BadBehavior.BehaviorClass = TSoftClassPtr<UCirrovaGameplayBehavior>(
			FSoftObjectPath(TEXT("/Game/CirrovaEditorSelfTest/NoSuchBehavior.NoSuchBehavior")));
		Catalog.RegisterDefinition(BadBehaviorDefinition);
		CirrovaAuthoring::FCirrovaAuthoringSnapshot BadBehaviorSnapshot = MakeSelfTestSnapshot();
		BadBehaviorSnapshot.ModuleGraph.Modules[0].TypeId = BadBehaviorDefinition->TypeId;
		const CirrovaEditor::FCirrovaAssetSettingsAnalysis BadBehaviorAnalysis = CirrovaEditor::AnalyzeAssetSettings(
			BadBehaviorSnapshot, nullptr, TEXT("/CirrovaEditorSelfTest/AnalyzerBehaviorClass"));
		const CirrovaEditor::FCirrovaAssetChecklistItem* BadBehaviorItem = FindChecklistItem(
			BadBehaviorAnalysis, FName(TEXT("Module.BehaviorClassInvalid")), 77);
		Check(BadBehaviorItem != nullptr && BadBehaviorItem->bError,
			TEXT("不可加载的默认行为类产生清单条目"));
		CirrovaAuthoring::FCirrovaAuthoringDiagnostic BadBehaviorDiagnostic;
		if (BadBehaviorItem)
		{
			BadBehaviorDiagnostic = BadBehaviorItem->Diagnostic;
		}
		CirrovaAuthoring::FCirrovaAuthoringSession BadBehaviorSession;
		BadBehaviorSession.InitializeFromSnapshot(BadBehaviorSnapshot);
		const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget BadBehaviorTarget =
			BadBehaviorSession.ResolveJumpTarget(BadBehaviorDiagnostic);
		Check(BadBehaviorItem != nullptr && BadBehaviorTarget.bResolved && BadBehaviorTarget.NodeId == 77,
			TEXT("不可加载行为类条目可定位到模块节点"));
		Catalog.UnregisterDefinition(BadBehaviorDefinition);

		// (c) 干净默认定义没有错误。
		UCirrovaVehicleDefinitionFactory* CleanFactory = NewObject<UCirrovaVehicleDefinitionFactory>(GetTransientPackage());
		UCirrovaVehicleDefinition* CleanDefinition = CleanFactory
			? Cast<UCirrovaVehicleDefinition>(CleanFactory->FactoryCreateNew(
				UCirrovaVehicleDefinition::StaticClass(), GetTransientPackage(),
				FName(TEXT("EditorSelfTestCleanAnalyzerDefinition")), RF_Transient, nullptr, nullptr))
			: nullptr;
		Check(CleanDefinition != nullptr, TEXT("创建分析器干净默认定义"));
		if (CleanDefinition)
		{
			const CirrovaAuthoring::FCirrovaAuthoringSnapshot CleanSnapshot =
				CirrovaAuthoring::CaptureDefinitionSnapshot(CleanDefinition);
			const CirrovaEditor::FCirrovaAssetSettingsAnalysis CleanAnalysis = CirrovaEditor::AnalyzeAssetSettings(
				CleanSnapshot, nullptr, TEXT("/CirrovaEditorSelfTest/AnalyzerCleanDefault"));
			Check(!CleanAnalysis.HasErrors(), FString::Printf(
				TEXT("干净默认定义没有错误清单项（%d 项，错误 %d）"),
				CleanAnalysis.Items.Num(),
				CleanAnalysis.HasErrors() ? 1 : 0));
		}
		const CirrovaEditor::FCirrovaAssetSettingsAnalysis SnapshotCleanAnalysis = CirrovaEditor::AnalyzeAssetSettings(
			MakeSelfTestSnapshot(), nullptr, TEXT("/CirrovaEditorSelfTest/AnalyzerCleanSnapshot"));
		Check(!SnapshotCleanAnalysis.HasErrors(), FString::Printf(
			TEXT("自检快照没有错误清单项（%d 项）"), SnapshotCleanAnalysis.Items.Num()));

		// (d) 未知输入源通道、边引用缺失通道与向量类型不兼容，且可定位到源节点。
		CirrovaAuthoring::FCirrovaAuthoringSnapshot ChannelSnapshot = MakeSelfTestSnapshot();
		ChannelSnapshot.InputContract.Reset();
		const CirrovaEditor::FCirrovaAssetSettingsAnalysis ChannelAnalysis = CirrovaEditor::AnalyzeAssetSettings(
			ChannelSnapshot, nullptr, TEXT("/CirrovaEditorSelfTest/AnalyzerChannel"));
		const CirrovaEditor::FCirrovaAssetChecklistItem* SourceItem = FindChecklistItem(
			ChannelAnalysis, FName(TEXT("InputContract.SourceUnbound")), 1, 0, NAME_None, FName(TEXT("EditorSelfTestChannel")));
		Check(SourceItem != nullptr && SourceItem->bError, TEXT("未知输入源通道产生清单条目"));
		const CirrovaEditor::FCirrovaAssetChecklistItem* EdgeChannelItem = FindChecklistItem(
			ChannelAnalysis, FName(TEXT("InputContract.EdgeChannelMissing")), 1, 1, NAME_None, FName(TEXT("EditorSelfTestChannel")));
		Check(EdgeChannelItem != nullptr && EdgeChannelItem->bError, TEXT("边引用缺失契约通道产生清单条目"));
		CirrovaAuthoring::FCirrovaAuthoringDiagnostic ChannelJumpDiagnostic;
		if (SourceItem)
		{
			ChannelJumpDiagnostic = SourceItem->Diagnostic;
		}
		CirrovaAuthoring::FCirrovaAuthoringSession ChannelSession;
		ChannelSession.InitializeFromSnapshot(ChannelSnapshot);
		const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget ChannelTarget =
			ChannelSession.ResolveJumpTarget(ChannelJumpDiagnostic);
		Check(SourceItem != nullptr && ChannelTarget.bResolved
			&& ChannelTarget.FocusKind == FName(TEXT("SourceNode"))
			&& ChannelTarget.GraphKind == FName(TEXT("ModuleGraph"))
			&& ChannelTarget.NodeId == 1,
			TEXT("未知输入源通道条目可定位到输入源节点"));

		CirrovaAuthoring::FCirrovaAuthoringSnapshot VectorSnapshot = MakeSelfTestSnapshot();
		if (!VectorSnapshot.InputContract.IsEmpty())
		{
			VectorSnapshot.InputContract[0].Type = ECirrovaInputContractValueType::Vector2D;
		}
		const CirrovaEditor::FCirrovaAssetSettingsAnalysis VectorAnalysis = CirrovaEditor::AnalyzeAssetSettings(
			VectorSnapshot, nullptr, TEXT("/CirrovaEditorSelfTest/AnalyzerVectorSource"));
		const CirrovaEditor::FCirrovaAssetChecklistItem* VectorItem = FindChecklistItem(
			VectorAnalysis, FName(TEXT("InputContract.SourceTypeIncompatible")), 1, 0, NAME_None, FName(TEXT("EditorSelfTestChannel")));
		Check(VectorItem != nullptr && VectorItem->bError, TEXT("向量输入契约类型作为模块图输入源产生清单条目"));
		CirrovaAuthoring::FCirrovaAuthoringDiagnostic VectorDiagnostic;
		if (VectorItem)
		{
			VectorDiagnostic = VectorItem->Diagnostic;
		}
		const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget VectorTarget = ChannelSession.ResolveJumpTarget(VectorDiagnostic);
		Check(VectorItem != nullptr && VectorTarget.bResolved && VectorTarget.NodeId == 1,
			TEXT("向量类型不兼容条目可定位到输入源节点"));

		// (e) 未使用输入契约条目产生信息项。
		CirrovaAuthoring::FCirrovaAuthoringSnapshot UnusedSnapshot = MakeSelfTestSnapshot();
		FCirrovaInputContractEntry& UnusedEntry = UnusedSnapshot.InputContract.AddDefaulted_GetRef();
		UnusedEntry.Name = FName(TEXT("EditorSelfTestUnused"));
		UnusedEntry.Type = ECirrovaInputContractValueType::Float;
		UnusedEntry.MinValue = 0.0f;
		UnusedEntry.MaxValue = 1.0f;
		const CirrovaEditor::FCirrovaAssetSettingsAnalysis UnusedAnalysis = CirrovaEditor::AnalyzeAssetSettings(
			UnusedSnapshot, nullptr, TEXT("/CirrovaEditorSelfTest/AnalyzerUnusedEntry"));
		const CirrovaEditor::FCirrovaAssetChecklistItem* UnusedItem = FindChecklistItem(
			UnusedAnalysis, FName(TEXT("InputContract.EntryUnused")), 0, 0, NAME_None, FName(TEXT("EditorSelfTestUnused")));
		Check(UnusedItem != nullptr && !UnusedItem->bError && !UnusedItem->bWarning,
			TEXT("未使用输入契约条目产生信息项"));
	}

	// 节点库条目、从内置模板创建与拒绝路径。
	{
		TArray<CirrovaEditor::FCirrovaModuleLibraryEntry> LibraryEntries =
			CirrovaEditor::BuildModuleLibraryEntries();
		const CirrovaEditor::FCirrovaModuleLibraryEntry* EngineEntry = LibraryEntries.FindByPredicate(
			[](const CirrovaEditor::FCirrovaModuleLibraryEntry& Entry)
			{
				return Entry.TypeId == FName(TEXT("Engine"));
			});
		Check(EngineEntry != nullptr && EngineEntry->bIsBuiltIn
			&& !EngineEntry->DisplayName.IsEmpty()
			&& EngineEntry->CategoryText == TEXT("动力")
			&& !EngineEntry->DescriptionText.IsEmpty(),
			TEXT("节点库包含内置 Engine 条目及中文展示字段"));
		const CirrovaEditor::FCirrovaModuleLibraryEntry* ChassisEntry = LibraryEntries.FindByPredicate(
			[](const CirrovaEditor::FCirrovaModuleLibraryEntry& Entry)
			{
				return Entry.TypeId == FName(TEXT("Chassis"));
			});
		Check(ChassisEntry != nullptr && ChassisEntry->bIsBuiltIn
			&& !ChassisEntry->DisplayName.IsEmpty()
			&& ChassisEntry->CategoryText == TEXT("车体")
			&& !ChassisEntry->DescriptionText.IsEmpty(),
			TEXT("节点库包含内置 Chassis 条目及中文车体分类"));

		UCirrovaModuleDefinition* LibraryDefinition = NewObject<UCirrovaModuleDefinition>(
			GetTransientPackage(), NAME_None, RF_Transient);
		LibraryDefinition->TypeId = FName(TEXT("EditorSelfTestLibraryModule"));
		LibraryDefinition->DisplayName = FText::FromString(TEXT("自检库模块"));
		LibraryDefinition->Description = FText::FromString(TEXT("自检模块定义库标记"));
		LibraryDefinition->Category = ECirrovaModuleCategory::GameplayDevice;
		LibraryDefinition->GraphTypeId = 900001;
		FCirrovaModuleBehaviorDefault& LibraryBehavior = LibraryDefinition->DefaultBehaviors.AddDefaulted_GetRef();
		LibraryBehavior.BehaviorId = FName(TEXT("Idle"));
		LibraryBehavior.BehaviorClass = TSoftClassPtr<UCirrovaGameplayBehavior>(
			FSoftObjectPath(TEXT("/Game/CirrovaEditorSelfTest/NoSuchBehavior.NoSuchBehavior")));
		FCirrovaPresentationRule& LibraryRule = LibraryDefinition->DefaultPresentationRules.AddDefaulted_GetRef();
		LibraryRule.RuleId = FName(TEXT("LibraryRule"));
		LibraryRule.SourceKind = ECirrovaPresentationRuleSourceKind::GameplayValue;
		LibraryRule.SourceKey = FName(TEXT("LibraryValue"));
		LibraryRule.Semantic = ECirrovaPresentationSemantic::AudioScalar;
		LibraryRule.TargetSlot = FName(TEXT("LibrarySlot"));
		LibraryDefinition->PresentationHandlerClass = TSoftClassPtr<UCirrovaPresentationHandler>(
			FSoftObjectPath(TEXT("/Game/CirrovaEditorSelfTest/NoSuchHandler.NoSuchHandler")));
		FCirrovaModuleCatalog::Get().RegisterDefinition(LibraryDefinition);
		LibraryEntries = CirrovaEditor::BuildModuleLibraryEntries();
		const CirrovaEditor::FCirrovaModuleLibraryEntry* RegisteredEntry = LibraryEntries.FindByPredicate(
			[](const CirrovaEditor::FCirrovaModuleLibraryEntry& Entry)
			{
				return Entry.TypeId == FName(TEXT("EditorSelfTestLibraryModule"));
			});
		Check(RegisteredEntry != nullptr
			&& !RegisteredEntry->bIsBuiltIn
			&& !RegisteredEntry->bHasPhysicsExecutor
			&& RegisteredEntry->bHasDefaultBehaviors
			&& RegisteredEntry->bHasPresentationRules
			&& RegisteredEntry->BehaviorCount == 1
			&& RegisteredEntry->PresentationRuleCount == 1
			&& RegisteredEntry->bHasPresentationHandler
			&& RegisteredEntry->CategoryText == TEXT("玩法装置")
			&& RegisteredEntry->DisplayName == TEXT("自检库模块")
			&& RegisteredEntry->DescriptionText.Contains(TEXT("自检模块定义库标记")),
			TEXT("节点库包含已注册定义的行为/表现/处理器/分类标记"));
		const TArray<CirrovaEditor::FCirrovaModuleLibraryEntry> FilteredEntries =
			CirrovaEditor::FilterModuleLibraryEntries(LibraryEntries, TEXT("自检库模块"));
		Check(FilteredEntries.Num() == 1
			&& FilteredEntries[0].TypeId == FName(TEXT("EditorSelfTestLibraryModule")),
			TEXT("节点库搜索按显示名过滤"));
		FCirrovaModuleCatalog::Get().UnregisterDefinition(LibraryDefinition);

		const FString LibraryPackagePath = SelfTestMountRoot + TEXT("ModuleLibrary");
		UCirrovaModuleDefinition* CreatedAsset = nullptr;
		FString CreateError;
		const bool bCreated = CirrovaEditor::CreateModuleDefinitionAsset(
			LibraryPackagePath,
			TEXT("CreatedFromChassis"),
			FName(TEXT("Chassis")),
			CreatedAsset,
			CreateError);
		Check(bCreated && CreatedAsset != nullptr,
			TEXT("从内置 Chassis 模板创建模块定义资产: ") + CreateError);
		FCirrovaResolvedModuleDefinition ChassisTemplate;
		const bool bFoundChassisTemplate = CirrovaEditor::FindBuiltInModuleTemplate(
			FName(TEXT("Chassis")), ChassisTemplate);
		Check(bFoundChassisTemplate && !ChassisTemplate.RoleSlots.IsEmpty(),
			TEXT("查找 Chassis 模板用于创建一致性校验"));
		Check(bCreated && CreatedAsset != nullptr && bFoundChassisTemplate
			&& ModuleDefinitionMatchesTemplate(*CreatedAsset, ChassisTemplate)
			&& RoleSlotsEqual(CreatedAsset->RoleSlots, ChassisTemplate.RoleSlots)
			&& !CreatedAsset->RoleSlots.IsEmpty(),
			TEXT("从内置模板创建的模块定义资产字段与 Chassis 模板一致且复制角色槽"));
		Check(bCreated && CreatedAsset != nullptr
			&& CreatedAsset->GetOutermost() != nullptr
			&& CreatedAsset->GetOutermost()->IsDirty(),
			TEXT("新创建的模块定义资产标记包为脏"));

		UCirrovaModuleDefinition* UnknownTemplateAsset = nullptr;
		FString UnknownTemplateError;
		const bool bUnknownTemplateCreated = CirrovaEditor::CreateModuleDefinitionAsset(
			LibraryPackagePath,
			TEXT("ShouldNotCreateUnknownTemplate"),
			FName(TEXT("EditorSelfTestUnknownBuiltIn")),
			UnknownTemplateAsset,
			UnknownTemplateError);
		Check(!bUnknownTemplateCreated && UnknownTemplateAsset == nullptr && !UnknownTemplateError.IsEmpty(),
			TEXT("未知内置模板创建被拒绝: ") + UnknownTemplateError);
		Check(FindPackage(nullptr, *(LibraryPackagePath + TEXT("/ShouldNotCreateUnknownTemplate"))) == nullptr,
			TEXT("未知模板拒绝后未创建资产包"));

		UCirrovaModuleDefinition* DuplicateAsset = nullptr;
		FString DuplicateError;
		const bool bDuplicateCreated = CirrovaEditor::CreateModuleDefinitionAsset(
			LibraryPackagePath,
			TEXT("CreatedFromChassis"),
			FName(TEXT("Chassis")),
			DuplicateAsset,
			DuplicateError);
		Check(!bDuplicateCreated && DuplicateAsset == nullptr
			&& DuplicateError.Contains(TEXT("已存在")),
			TEXT("已存在包路径创建被拒绝（中文错误）: ") + DuplicateError);
		const FString SuggestedName = CirrovaEditor::SuggestUniqueModuleDefinitionAssetName(
			LibraryPackagePath, TEXT("CreatedFromChassis"));
		Check(!SuggestedName.IsEmpty() && SuggestedName != TEXT("CreatedFromChassis"),
			TEXT("唯一资产名建议避开已存在资产: ") + SuggestedName);

		ReportLines.Add(TEXT("ManualPIE=节点库拖放/双击创建与右键“从内置模板新建”为纯编辑器 UI 动作，需手动 PIE 验证。"));
	}

	// 载具定义工厂默认字段与输入契约预置。
	{
		UCirrovaVehicleDefinitionFactory* Factory = NewObject<UCirrovaVehicleDefinitionFactory>(GetTransientPackage());
		UCirrovaVehicleDefinition* Definition = Factory
			? Cast<UCirrovaVehicleDefinition>(Factory->FactoryCreateNew(
				UCirrovaVehicleDefinition::StaticClass(),
				GetTransientPackage(),
				FName(TEXT("EditorSelfTestFactoryDefinition")),
				RF_Transient,
				nullptr,
				nullptr))
			: nullptr;
		Check(Definition != nullptr, TEXT("创建载具定义工厂默认资产"));
		if (Definition)
		{
			Check(Definition->ModuleGraph.AssemblyId == 1
				&& Definition->ModuleGraph.Sources.IsEmpty()
				&& Definition->ModuleGraph.Modules.IsEmpty()
				&& Definition->ModuleGraph.Edges.IsEmpty(),
				TEXT("工厂默认模块图为空且 AssemblyId=1"));
			const TArray<FCirrovaInputContractEntry>& Contract = Definition->InputContract;
			const TCHAR* ExpectedNames[] = {
				TEXT("Throttle"), TEXT("Steering"), TEXT("Brake"), TEXT("Handbrake"),
				TEXT("Clutch"), TEXT("Boost"), TEXT("Pitch"), TEXT("Roll"), TEXT("Yaw"),
				TEXT("Gear"), TEXT("Reverse"), TEXT("ChangeUp"), TEXT("ChangeDown"),
				TEXT("TransmissionNeutral"), TEXT("EngineEnabled"),
				TEXT("LeftTrackRatio"), TEXT("RightTrackRatio")
			};
			bool bAllNamesPresent = true;
			for (const TCHAR* Name : ExpectedNames)
			{
				const FCirrovaInputContractEntry* Found = Contract.FindByPredicate(
					[Name](const FCirrovaInputContractEntry& Entry)
					{
						return Entry.Name == FName(Name);
					});
				if (!Found)
				{
					bAllNamesPresent = false;
				}
			}
			Check(bAllNamesPresent && Contract.Num() == UE_ARRAY_COUNT(ExpectedNames),
				FString::Printf(TEXT("工厂预置全部内置输入契约条目（实际 %d）"), Contract.Num()));
			const FCirrovaInputContractEntry* Throttle = Contract.FindByPredicate(
				[](const FCirrovaInputContractEntry& Entry) { return Entry.Name == FName(TEXT("Throttle")); });
			Check(Throttle != nullptr
				&& Throttle->Type == ECirrovaInputContractValueType::Float
				&& FMath::IsNearlyEqual(Throttle->MinValue, 0.0f)
				&& FMath::IsNearlyEqual(Throttle->MaxValue, 1.0f)
				&& FMath::IsNearlyEqual(Throttle->DefaultScalar, 0.0f),
				TEXT("Throttle 为 Float [0,1] 默认 0"));
			const FCirrovaInputContractEntry* Steering = Contract.FindByPredicate(
				[](const FCirrovaInputContractEntry& Entry) { return Entry.Name == FName(TEXT("Steering")); });
			Check(Steering != nullptr
				&& Steering->Type == ECirrovaInputContractValueType::Float
				&& FMath::IsNearlyEqual(Steering->MinValue, -1.0f)
				&& FMath::IsNearlyEqual(Steering->MaxValue, 1.0f),
				TEXT("Steering 为 Float [-1,1]"));
			const FCirrovaInputContractEntry* Gear = Contract.FindByPredicate(
				[](const FCirrovaInputContractEntry& Entry) { return Entry.Name == FName(TEXT("Gear")); });
			Check(Gear != nullptr && Gear->Type == ECirrovaInputContractValueType::Int,
				TEXT("Gear 为 Int 类型"));
			const FCirrovaInputContractEntry* EngineEnabled = Contract.FindByPredicate(
				[](const FCirrovaInputContractEntry& Entry) { return Entry.Name == FName(TEXT("EngineEnabled")); });
			Check(EngineEnabled != nullptr
				&& EngineEnabled->Type == ECirrovaInputContractValueType::Bool
				&& FMath::IsNearlyEqual(EngineEnabled->DefaultScalar, 1.0f),
				TEXT("EngineEnabled 为 Bool 且默认启用"));
			const FCirrovaInputContractEntry* LeftTrackRatio = Contract.FindByPredicate(
				[](const FCirrovaInputContractEntry& Entry) { return Entry.Name == FName(TEXT("LeftTrackRatio")); });
			Check(LeftTrackRatio != nullptr
				&& LeftTrackRatio->Type == ECirrovaInputContractValueType::Float
				&& FMath::IsNearlyEqual(LeftTrackRatio->MinValue, -1.0f)
				&& FMath::IsNearlyEqual(LeftTrackRatio->MaxValue, 1.0f),
				TEXT("LeftTrackRatio 为 Float [-1,1]"));
#if WITH_EDITORONLY_DATA
			Check(FMath::IsNearlyEqual(Definition->EditorData.ModuleGraph.Zoom, 1.0f)
				&& !Definition->EditorData.ModuleGraph.bHasNodePlacements
				&& Definition->EditorData.ModuleGraph.NodePlacements.IsEmpty(),
				TEXT("EditorData 默认为空视图状态"));
#endif
		}
	}

	// 快照应用/捕获与规范 JSON 版本 3 往返。
	{
		UCirrovaVehicleDefinition* TempDefinition = NewObject<UCirrovaVehicleDefinition>(
			GetTransientPackage(), NAME_None, RF_Transient);
		Check(TempDefinition != nullptr, TEXT("创建快照应用临时定义"));
		if (TempDefinition)
		{
			CirrovaAuthoring::ApplySnapshotToDefinition(ExpectedSnapshot, TempDefinition);
			const CirrovaAuthoring::FCirrovaAuthoringSnapshot Captured =
				CirrovaAuthoring::CaptureDefinitionSnapshot(TempDefinition);
			const uint64 CapturedHash = CirrovaAuthoring::ComputeSnapshotHash(Captured);
			Check(CapturedHash == ExpectedHash
				&& InputContractEquals(Captured.InputContract, ExpectedSnapshot.InputContract),
				TEXT("ApplySnapshotToDefinition 后 CaptureDefinitionSnapshot 哈希与输入契约一致"));
		}

		FString SnapshotJson;
		FString SerializeError;
		const bool bSerialized = CirrovaAuthoring::SerializeSnapshotToJson(ExpectedSnapshot, SnapshotJson, SerializeError);
		Check(bSerialized && !SnapshotJson.IsEmpty(), TEXT("规范快照 JSON 可序列化: ") + SerializeError);

		CirrovaAuthoring::FCirrovaAuthoringSnapshot RoundTripSnapshot;
		FString DeserializeError;
		const bool bDeserialized = bSerialized
			&& CirrovaAuthoring::DeserializeSnapshotFromJson(SnapshotJson, RoundTripSnapshot, DeserializeError);
		const uint64 RoundTripHash = bDeserialized ? CirrovaAuthoring::ComputeSnapshotHash(RoundTripSnapshot) : 0;
		Check(bDeserialized && RoundTripHash == ExpectedHash,
			FString::Printf(TEXT("规范快照 JSON 往返哈希一致: %llu == %llu %s"),
				static_cast<unsigned long long>(ExpectedHash),
				static_cast<unsigned long long>(RoundTripHash),
				*DeserializeError));
		Check(bDeserialized && InputContractEquals(RoundTripSnapshot.InputContract, ExpectedSnapshot.InputContract),
			TEXT("规范快照 JSON 往返输入契约一致"));

		if (bSerialized)
		{
			TSharedPtr<FJsonObject> JsonObject;
			const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(SnapshotJson);
			const bool bParsed = FJsonSerializer::Deserialize(Reader, JsonObject) && JsonObject.IsValid();
			Check(bParsed, TEXT("规范快照 JSON 可解析"));
			if (bParsed)
			{
				static const TCHAR* VersionKeys[] = {
					TEXT("SnapshotVersion"),
					TEXT("snapshotVersion"),
					TEXT("snapshot_version"),
					TEXT("SnapshotSchemaVersion"),
					TEXT("snapshotSchemaVersion"),
					TEXT("SchemaVersion"),
					TEXT("schemaVersion"),
					TEXT("SnapshotJsonVersion"),
					TEXT("snapshotJsonVersion"),
					TEXT("SnapshotFormatVersion"),
					TEXT("snapshotFormatVersion"),
					TEXT("FormatVersion"),
					TEXT("formatVersion"),
					TEXT("JsonVersion"),
					TEXT("jsonVersion"),
					TEXT("Version"),
					TEXT("version")
				};
				FString VersionKey;
				for (const TCHAR* Key : VersionKeys)
				{
					if (JsonObject->HasField(FString(Key)))
					{
						VersionKey = Key;
						break;
					}
				}
				Check(!VersionKey.IsEmpty(), TEXT("规范快照 JSON 包含版本字段"));
				if (!VersionKey.IsEmpty())
				{
					double VersionValue = 0.0;
					const TSharedPtr<FJsonValue> VersionJson = JsonObject->TryGetField(VersionKey);
					const bool bHasNumber = VersionJson.IsValid() && VersionJson->TryGetNumber(VersionValue);
					Check(bHasNumber && FMath::RoundToInt(VersionValue) == 3,
						FString::Printf(TEXT("规范快照 JSON 版本为 3（%s=%.0f）"), *VersionKey, VersionValue));
					JsonObject->SetNumberField(VersionKey, 2);
					FString MutatedJson;
					const TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&MutatedJson);
					if (FJsonSerializer::Serialize(JsonObject.ToSharedRef(), Writer))
					{
						CirrovaAuthoring::FCirrovaAuthoringSnapshot RejectedSnapshot;
						FString RejectError;
						Check(!CirrovaAuthoring::DeserializeSnapshotFromJson(MutatedJson, RejectedSnapshot, RejectError),
							TEXT("规范快照旧版本（2）被拒绝: ") + RejectError);
					}
					else
					{
						Check(false, TEXT("规范快照版本变异 JSON 可写出"));
					}
				}
			}
		}
	}

	ReportLines.Add(TEXT("ManualPIE=节点库拖放/双击创建、检查器角色与参数编辑、模块定义 Details 角色槽与模板填充、诊断跳转与编译结果页签为纯编辑器 UI 动作，需手动验证。"));

	if (MountPoint.IsValid())
	{
		FPackageName::UnRegisterMountPoint(SelfTestMountRoot, ContentDirectory);
	}
	WriteReport();
	return FailureCount == 0 ? 0 : 1;
}
