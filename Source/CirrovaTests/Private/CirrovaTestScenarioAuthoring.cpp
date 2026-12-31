#include "CirrovaTestScenarios.h"

#include "CirrovaAuthoring.h"
#include "CirrovaAuthoringSessionBlueprint.h"
#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleParameterValue.h"
#include "CirrovaRoleContract.h"
#include "CirrovaTestDefinitionActors.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleInput.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Guid.h"
#include "Misc/Paths.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	bool HasDiagnosticCode(const TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& Diagnostics, const FName Code)
	{
		for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Code == Code) { return true; }
		}
		return false;
	}

	const CirrovaAuthoring::FCirrovaAuthoringDiagnostic* FindDiagnostic(
		const TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& Diagnostics,
		const FName Code
	)
	{
		for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Code == Code) { return &Diagnostic; }
		}
		return nullptr;
	}

	FCirrovaInputContractEntry MakeInputEntry(
		const TCHAR* Name,
		const ECirrovaInputContractValueType Type,
		const float MinValue,
		const float MaxValue,
		const float DefaultValue)
	{
		FCirrovaInputContractEntry Entry;
		Entry.Name = FName(Name);
		Entry.Type = Type;
		Entry.MinValue = MinValue;
		Entry.MaxValue = MaxValue;
		Entry.DefaultScalar = DefaultValue;
		Entry.DefaultVector = FVector::ZeroVector;
		return Entry;
	}

	FCirrovaModuleGraphDocument MakeThrusterDocument(
		const int64 AssemblyId,
		const TCHAR* SourceChannel,
		const int64 ModuleId,
		const float ThrustN
	)
	{
		FCirrovaModuleGraphDocument Doc;
		Doc.AssemblyId = AssemblyId;
		FCirrovaGraphSource& Source = Doc.Sources.AddDefaulted_GetRef();
		Source.StableId = 1;
		Source.Channel = FName(SourceChannel);
		FCirrovaGraphModule& Module = Doc.Modules.AddDefaulted_GetRef();
		Module.StableId = ModuleId;
		Module.TypeId = FName(TEXT("Thruster"));
		Module.Parameters.Add(FName(TEXT("ThrustN")), FCirrovaParameterValue::MakeFloat(ThrustN));
		FCirrovaGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
		Edge.StableId = 1;
		Edge.Source.NodeId = 1;
		Edge.Source.Port = CirrovaModuleGraph::SourcePort;
		Edge.Target.NodeId = ModuleId;
		Edge.Target.Port = FName(TEXT("Trigger"));
		return Doc;
	}

	CirrovaAuthoring::FCirrovaAuthoringSnapshot MakeDefaultSnapshot()
	{
		UCirrovaVehicleDefinition* Definition =
			CirrovaTestDefinition::CreateDefaultDefinition(GetTransientPackage());
		return CirrovaAuthoring::CaptureDefinitionSnapshot(Definition);
	}

	int64 FindModuleIdByType(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		const FName TypeId,
		const int32 Occurrence = 0)
	{
		int32 Found = 0;
		for (const FCirrovaGraphModule& Module : Snapshot.ModuleGraph.Modules)
		{
			if (Module.TypeId != TypeId) { continue; }
			if (Found == Occurrence) { return Module.StableId; }
			++Found;
		}
		return 0;
	}

	int64 FindFirstWheelId(const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot)
	{
		return FindModuleIdByType(Snapshot, FName(TEXT("Wheel")), 0);
	}

	CirrovaAuthoring::FCirrovaAuthoringSnapshot MakeCookSnapshot(const int64 AssemblyId)
	{
		CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot = MakeDefaultSnapshot();
		Snapshot.ModuleGraph.AssemblyId = AssemblyId;
		Snapshot.InputContract.Add(MakeInputEntry(
			TEXT("CookThrust"),
			ECirrovaInputContractValueType::Float,
			0.0f,
			1.0f,
			0.0f));
		FCirrovaGraphSource& Source = Snapshot.ModuleGraph.Sources.AddDefaulted_GetRef();
		Source.StableId = 501;
		Source.Channel = FName(TEXT("CookThrust"));
		FCirrovaGraphModule& Module = Snapshot.ModuleGraph.Modules.AddDefaulted_GetRef();
		Module.StableId = 10;
		Module.TypeId = FName(TEXT("Thruster"));
		Module.Parameters.Add(FName(TEXT("ThrustN")), FCirrovaParameterValue::MakeFloat(100.0f));
		FCirrovaGraphEdge& Edge = Snapshot.ModuleGraph.Edges.AddDefaulted_GetRef();
		Edge.StableId = 601;
		Edge.Source.NodeId = 501;
		Edge.Source.Port = CirrovaModuleGraph::SourcePort;
		Edge.Target.NodeId = 10;
		Edge.Target.Port = FName(TEXT("Trigger"));
		return Snapshot;
	}
}

namespace
{
#pragma region T140 Module Library, Port Type Info and Shared Connection Validation

	class FT140AuthoringTypesScenario final : public FCirrovaTestScenario
	{
	public:
		FT140AuthoringTypesScenario() : FCirrovaTestScenario(TEXT("T140"), 10.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			const CirrovaAuthoring::FCirrovaTypeCatalog Catalog = CirrovaAuthoring::BuildTypeCatalog();
			AddCheck(Catalog.Modules.Num() >= 2, TEXT("T140 module library empty"));
			const CirrovaAuthoring::FCirrovaModuleTypeInfo* Thruster = nullptr;
			const CirrovaAuthoring::FCirrovaModuleTypeInfo* Propeller = nullptr;
			for (const CirrovaAuthoring::FCirrovaModuleTypeInfo& Info : Catalog.Modules)
			{
				if (Info.TypeId == FName(TEXT("Thruster"))) { Thruster = &Info; }
				if (Info.TypeId == FName(TEXT("Propeller"))) { Propeller = &Info; }
			}
			AddCheck(Thruster != nullptr && Propeller != nullptr, TEXT("T140 built-in module types missing from library"));
			if (Thruster && Propeller)
			{
				AddCheck(Thruster->Ports.Num() >= 1 && !Thruster->Ports[0].Name.IsNone()
					&& Thruster->Ports[0].DirectionText.Contains(TEXT("输入"))
					&& Thruster->Ports[0].DomainText.Contains(TEXT("SignalScalar"))
					&& Thruster->Ports[0].UnitText.Contains(TEXT("标量"))
					&& Thruster->Ports[0].Describe().Contains(TEXT("必需"))
					&& Thruster->Ports[0].Describe().Contains(TEXT("方向")),
					TEXT("T140 Thruster port type text missing direction/domain/unit/required"));
				const CirrovaAuthoring::FCirrovaPortTypeInfo* ShaftPort = nullptr;
				for (const CirrovaAuthoring::FCirrovaPortTypeInfo& Port : Propeller->Ports)
				{
					if (Port.Name == FName(TEXT("Shaft"))) { ShaftPort = &Port; }
				}
				AddCheck(ShaftPort && ShaftPort->DomainText.Contains(TEXT("Rotational1D"))
					&& ShaftPort->UnitText.Contains(TEXT("rad/s"))
					&& ShaftPort->Describe().Contains(TEXT("方向")),
					TEXT("T140 Propeller Shaft port type text mismatch"));
				AddCheck(Propeller->Describe().Contains(TEXT("执行类别"))
					&& Propeller->Describe().Contains(TEXT("模式"))
					&& Propeller->Describe().Contains(TEXT("输出")),
					TEXT("T140 module type description missing execution class/modes/outputs"));
				AddCheck(Propeller->Outputs.Num() == 4, TEXT("T140 Propeller output metadata count mismatch"));
			}

			AddCheck(Catalog.FindEntry(FName(TEXT("RoleField")), FName(TEXT("SteerAngle"))) != nullptr
				&& Catalog.FindEntry(FName(TEXT("RoleField")), FName(TEXT("SteerAngle")))->Unit == TEXT("度"),
				TEXT("T140 role field type info missing/unit mismatch"));
			AddCheck(Catalog.FindEntry(FName(TEXT("RoleType")), FName(TEXT("Engine"))) != nullptr,
				TEXT("T140 engine role type info missing"));
			AddCheck(Catalog.FindEntry(FName(TEXT("ControlChannel")), CirrovaInput::Throttle()) != nullptr,
				TEXT("T140 control channel type info missing"));
			AddCheck(Catalog.FindEntry(FName(TEXT("Observation")), FName(TEXT("RotationalOmega"))) != nullptr
				&& Catalog.FindEntry(FName(TEXT("Observation")), FName(TEXT("RotationalOmega")))->Unit == TEXT("rad/s"),
				TEXT("T140 observation type info missing/unit mismatch"));
			AddCheck(Catalog.FindEntry(FName(TEXT("GameplayCapability")), FName(TEXT("ProjectCall"))) != nullptr,
				TEXT("T140 gameplay association type info missing"));
			AddCheck(Catalog.FindEntry(FName(TEXT("GameplayLink")), FName(TEXT("Subscription.ModuleOutput"))) != nullptr,
				TEXT("T140 gameplay link type info missing"));
			AddCheck(Catalog.Describe().Contains(TEXT("RoleField"))
				&& Catalog.Describe().Contains(TEXT("ControlChannel"))
				&& Catalog.Describe().Contains(TEXT("Observation")),
				TEXT("T140 catalog text missing categories"));

			AddCheck(CirrovaAuthoring::DescribeDirection(CirrovaContainer::EDirection::Input).Contains(TEXT("输入")),
				TEXT("T140 direction text mismatch"));
			AddCheck(CirrovaAuthoring::DescribeDomain(CirrovaContainer::EDomain::Rotational1D).Contains(TEXT("Rotational1D")),
				TEXT("T140 domain text mismatch"));
			AddCheck(CirrovaAuthoring::DescribeHostCapabilities(CirrovaHostCapability::Drivetrain1D).Contains(TEXT("Drivetrain1D")),
				TEXT("T140 host capability text mismatch"));
			AddCheck(CirrovaAuthoring::DescribeGameplayCapabilities(
					CirrovaGameplayCapability::Observation | CirrovaGameplayCapability::PredictionCompatible)
					.Contains(TEXT("只读观察"))
				&& CirrovaAuthoring::DescribeGameplayCapabilities(CirrovaGameplayCapability::PredictionCompatible)
					.Contains(TEXT("PredictionCompatible")),
				TEXT("T140 gameplay capability text mismatch"));

			// 有效图：共享结构校验与运行时编译预览通过，并解析出执行模式。
			const FCirrovaModuleGraphDocument ValidDoc = MakeThrusterDocument(14001, TEXT("T140Thrust"), 10, 100.0f);
			FString StructureError;
			AddCheck(ValidDoc.Validate(StructureError), TEXT("T140 base document invalid: ") + StructureError);
			const CirrovaAuthoring::FCirrovaModuleGraphValidationResult ValidResult =
				CirrovaAuthoring::ValidateModuleGraphForHost(ValidDoc);
			AddCheck(ValidResult.bValid && !ValidResult.HasErrors(),
				TEXT("T140 valid document rejected by shared host validation: ") + ValidResult.Describe());
			AddCheck(ValidResult.ResolvedModes.Num() == 1
				&& ValidResult.ResolvedModes[0].StableId == 10
				&& ValidResult.ResolvedModes[0].ModeId != 0
				&& ValidResult.ResolvedModes[0].Describe().Contains(TEXT("Effector")),
				TEXT("T140 resolved execution mode not reported"));
			AddCheck(ValidResult.PreviewRevision == 1, TEXT("T140 preview compile revision mismatch"));

			// 未知模块类型：结构化诊断含机器码、定位与文本预期/实际/建议。
			{
				FCirrovaModuleGraphDocument UnknownDoc = ValidDoc;
				UnknownDoc.Modules[0].TypeId = FName(TEXT("NoSuchModule"));
				FString UnknownStructureError;
				AddCheck(!UnknownDoc.Validate(UnknownStructureError), TEXT("T140 unknown type should fail Validate"));
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult ValidationResult =
					CirrovaAuthoring::ValidateModuleGraphForHost(UnknownDoc);
				AddCheck(!ValidationResult.bValid && HasDiagnosticCode(ValidationResult.Diagnostics, FName(TEXT("Graph.ModuleInvalid"))),
					TEXT("T140 unknown type diagnostic code missing"));
				const CirrovaAuthoring::FCirrovaAuthoringDiagnostic* Diagnostic =
					FindDiagnostic(ValidationResult.Diagnostics, FName(TEXT("Graph.ModuleInvalid")));
				AddCheck(Diagnostic && Diagnostic->NodeId == 10 && !Diagnostic->Expected.IsEmpty()
					&& !Diagnostic->Actual.IsEmpty() && !Diagnostic->SuggestedAction.IsEmpty()
					&& Diagnostic->ToText().Contains(TEXT("错误"))
					&& Diagnostic->ToText().Contains(TEXT("预期"))
					&& Diagnostic->ToText().Contains(TEXT("实际"))
					&& Diagnostic->ToText().Contains(TEXT("建议")),
					TEXT("T140 unknown type diagnostic lacks location/text fields"));
			}

			// 输入冲突：同一 Trigger 绑定两条边 -> Graph.EdgeConflict + 节点/端口/边定位。
			{
				FCirrovaModuleGraphDocument ConflictDoc = ValidDoc;
				FCirrovaGraphEdge& SecondEdge = ConflictDoc.Edges.AddDefaulted_GetRef();
				SecondEdge.StableId = 2;
				SecondEdge.Source.NodeId = 1;
				SecondEdge.Source.Port = CirrovaModuleGraph::SourcePort;
				SecondEdge.Target.NodeId = 10;
				SecondEdge.Target.Port = FName(TEXT("Trigger"));
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult ValidationResult =
					CirrovaAuthoring::ValidateModuleGraphForHost(ConflictDoc);
				AddCheck(!ValidationResult.bValid && HasDiagnosticCode(ValidationResult.Diagnostics, FName(TEXT("Graph.EdgeConflict"))),
					TEXT("T140 occupied input conflict diagnostic missing"));
				const CirrovaAuthoring::FCirrovaAuthoringDiagnostic* Diagnostic =
					FindDiagnostic(ValidationResult.Diagnostics, FName(TEXT("Graph.EdgeConflict")));
				AddCheck(Diagnostic && Diagnostic->NodeId == 10 && Diagnostic->PortName == FName(TEXT("Trigger"))
					&& Diagnostic->EdgeId == 2,
					TEXT("T140 edge conflict diagnostic location mismatch"));
			}

			// 参数非法 -> Graph.ParameterInvalid，节点定位。
			{
				FCirrovaModuleGraphDocument ParamDoc = MakeThrusterDocument(14002, TEXT("T140Thrust"), 10, -1.0f);
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult ValidationResult =
					CirrovaAuthoring::ValidateModuleGraphForHost(ParamDoc);
				AddCheck(!ValidationResult.bValid && HasDiagnosticCode(ValidationResult.Diagnostics, FName(TEXT("Graph.ParameterInvalid"))),
					TEXT("T140 invalid parameter diagnostic missing"));
			}

			// 标量源连接到旋转端口：端口域不兼容 -> Graph.EdgeInvalid。
			{
				FCirrovaModuleGraphDocument BadDomainDoc;
				BadDomainDoc.AssemblyId = 14003;
				FCirrovaGraphSource& Source = BadDomainDoc.Sources.AddDefaulted_GetRef();
				Source.StableId = 1;
				Source.Channel = FName(TEXT("T140BadDomain"));
				FCirrovaGraphModule& Module = BadDomainDoc.Modules.AddDefaulted_GetRef();
				Module.StableId = 20;
				Module.TypeId = FName(TEXT("Propeller"));
				FCirrovaGraphEdge& Edge = BadDomainDoc.Edges.AddDefaulted_GetRef();
				Edge.StableId = 2;
				Edge.Source.NodeId = 1;
				Edge.Source.Port = CirrovaModuleGraph::SourcePort;
				Edge.Target.NodeId = 20;
				Edge.Target.Port = FName(TEXT("Shaft"));
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult ValidationResult =
					CirrovaAuthoring::ValidateModuleGraphForHost(BadDomainDoc);
				AddCheck(!ValidationResult.bValid && HasDiagnosticCode(ValidationResult.Diagnostics, FName(TEXT("Graph.EdgeInvalid"))),
					TEXT("T140 incompatible port domain diagnostic missing"));
			}

			// 模式冲突：Propeller 同时连接 Trigger 与 Shaft 无合法模式 -> 预览编译失败。
			{
				FCirrovaModuleGraphDocument ModeDoc;
				ModeDoc.AssemblyId = 14004;
				FCirrovaGraphSource& Source = ModeDoc.Sources.AddDefaulted_GetRef();
				Source.StableId = 1;
				Source.Channel = FName(TEXT("T140Mode"));
				FCirrovaGraphModule& Driver = ModeDoc.Modules.AddDefaulted_GetRef();
				Driver.StableId = 20;
				Driver.TypeId = FName(TEXT("Propeller"));
				FCirrovaGraphModule& Driven = ModeDoc.Modules.AddDefaulted_GetRef();
				Driven.StableId = 30;
				Driven.TypeId = FName(TEXT("Propeller"));
				FCirrovaGraphEdge& TriggerEdge = ModeDoc.Edges.AddDefaulted_GetRef();
				TriggerEdge.StableId = 1;
				TriggerEdge.Source.NodeId = 1;
				TriggerEdge.Source.Port = CirrovaModuleGraph::SourcePort;
				TriggerEdge.Target.NodeId = 30;
				TriggerEdge.Target.Port = FName(TEXT("Trigger"));
				FCirrovaGraphEdge& ShaftEdge = ModeDoc.Edges.AddDefaulted_GetRef();
				ShaftEdge.StableId = 2;
				ShaftEdge.Source.NodeId = 20;
				ShaftEdge.Source.Port = FName(TEXT("Shaft"));
				ShaftEdge.Target.NodeId = 30;
				ShaftEdge.Target.Port = FName(TEXT("Shaft"));
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult ValidationResult =
					CirrovaAuthoring::ValidateModuleGraphForHost(ModeDoc);
				AddCheck(!ValidationResult.bValid && HasDiagnosticCode(ValidationResult.Diagnostics, FName(TEXT("Compile.Failed")))
					&& !ValidationResult.RuntimeCompileError.IsEmpty(),
					TEXT("T140 mode conflict compile diagnostic missing: ") + ValidationResult.Describe());
			}

			// 连接建议：源 -> 模块输入、模块输出 -> 模块输入与车体输出 -> 模块输入。
			{
				FCirrovaModuleGraphDocument SourceDoc;
				SourceDoc.AssemblyId = 14005;
				FCirrovaGraphSource& Source = SourceDoc.Sources.AddDefaulted_GetRef();
				Source.StableId = 1;
				Source.Channel = FName(TEXT("T140Suggest"));
				FCirrovaGraphModule& PropellerModule = SourceDoc.Modules.AddDefaulted_GetRef();
				PropellerModule.StableId = 20;
				PropellerModule.TypeId = FName(TEXT("Propeller"));
				const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> Suggestions =
					CirrovaAuthoring::SuggestModuleConnections(SourceDoc, 1, CirrovaModuleGraph::SourcePort);
				const CirrovaAuthoring::FCirrovaConnectionSuggestion* TriggerSuggestion = nullptr;
				bool bHasShaftSuggestion = false;
				for (const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion : Suggestions)
				{
					if (Suggestion.TargetNodeId == 20 && Suggestion.TargetPort == FName(TEXT("Trigger")))
					{
						TriggerSuggestion = &Suggestion;
					}
					if (Suggestion.TargetPort == FName(TEXT("Shaft")))
					{
						bHasShaftSuggestion = true;
					}
				}
				AddCheck(TriggerSuggestion && TriggerSuggestion->bValid
					&& TriggerSuggestion->SummaryText.Contains(TEXT("方向"))
					&& TriggerSuggestion->SummaryText.Contains(TEXT("类型域"))
					&& TriggerSuggestion->SummaryText.Contains(TEXT("单位"))
					&& TriggerSuggestion->SummaryText.Contains(TEXT("必需"))
					&& TriggerSuggestion->SummaryText.Contains(TEXT("可连接")),
					TEXT("T140 valid connection suggestion missing/mislabeled"));
				AddCheck(!bHasShaftSuggestion, TEXT("T140 scalar source suggested incompatible rotational port"));

				// 占用输入的建议应为冲突。
				FCirrovaGraphEdge& ExistingEdge = SourceDoc.Edges.AddDefaulted_GetRef();
				ExistingEdge.StableId = 1;
				ExistingEdge.Source.NodeId = 1;
				ExistingEdge.Source.Port = CirrovaModuleGraph::SourcePort;
				ExistingEdge.Target.NodeId = 20;
				ExistingEdge.Target.Port = FName(TEXT("Trigger"));
				const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> OccupiedSuggestions =
					CirrovaAuthoring::SuggestModuleConnections(SourceDoc, 1, CirrovaModuleGraph::SourcePort);
				const CirrovaAuthoring::FCirrovaConnectionSuggestion* OccupiedSuggestion = nullptr;
				for (const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion : OccupiedSuggestions)
				{
					if (Suggestion.TargetNodeId == 20 && Suggestion.TargetPort == FName(TEXT("Trigger")))
					{
						OccupiedSuggestion = &Suggestion;
					}
				}
				AddCheck(OccupiedSuggestion && !OccupiedSuggestion->bValid
					&& OccupiedSuggestion->SummaryText.Contains(TEXT("冲突"))
					&& !OccupiedSuggestion->Diagnostics.IsEmpty(),
					TEXT("T140 occupied input suggestion lacks conflict text"));

				// 模块输出 -> 模块输入建议（Propeller.Shaft -> Propeller.Shaft）。
				FCirrovaModuleGraphDocument ShaftDoc;
				ShaftDoc.AssemblyId = 14006;
				for (const int64 Id : { 20, 30 })
				{
					FCirrovaGraphModule& Module = ShaftDoc.Modules.AddDefaulted_GetRef();
					Module.StableId = Id;
					Module.TypeId = FName(TEXT("Propeller"));
				}
				const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> ShaftSuggestions =
					CirrovaAuthoring::SuggestModuleConnections(ShaftDoc, 20, FName(TEXT("Shaft")));
				const CirrovaAuthoring::FCirrovaConnectionSuggestion* ShaftSuggestion = nullptr;
				for (const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion : ShaftSuggestions)
				{
					if (Suggestion.TargetNodeId == 30 && Suggestion.TargetPort == FName(TEXT("Shaft")))
					{
						ShaftSuggestion = &Suggestion;
					}
				}
				AddCheck(ShaftSuggestion && ShaftSuggestion->bValid
					&& ShaftSuggestion->SummaryText.Contains(TEXT("Rotational1D")),
					TEXT("T140 module output connection suggestion invalid"));

				// Chassis.Body -> Engine.Mount 建议。
				FCirrovaModuleGraphDocument ChassisDoc = MakeThrusterDocument(14007, TEXT("T140Chassis"), 60, 10.0f);
				FCirrovaGraphModule& Chassis = ChassisDoc.Modules.AddDefaulted_GetRef();
				Chassis.StableId = 40;
				Chassis.TypeId = FName(TEXT("Chassis"));
				FCirrovaGraphModule& Engine = ChassisDoc.Modules.AddDefaulted_GetRef();
				Engine.StableId = 50;
				Engine.TypeId = FName(TEXT("Engine"));
				const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> ChassisSuggestions =
					CirrovaAuthoring::SuggestModuleConnections(ChassisDoc, 40, FName(TEXT("Body")));
				const CirrovaAuthoring::FCirrovaConnectionSuggestion* MountSuggestion = nullptr;
				for (const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion : ChassisSuggestions)
				{
					if (Suggestion.TargetNodeId == 50 && Suggestion.TargetPort == FName(TEXT("Mount")))
					{
						MountSuggestion = &Suggestion;
					}
				}
				AddCheck(MountSuggestion && MountSuggestion->bValid,
					TEXT("T140 chassis output connection suggestion invalid"));
			}

			Complete(TEXT("T140 module library, port/type text catalog and shared connection validation verified"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T141 Graph Editing Session, Undo/Redo, Reconnect, Copy/Paste, Module Roles and Jump

	class FT141GraphEditingScenario final : public FCirrovaTestScenario
	{
	public:
		FT141GraphEditingScenario() : FCirrovaTestScenario(TEXT("T141"), 10.0f) {}

	private:
		static CirrovaAuthoring::FCirrovaAuthoringSession MakeSession()
		{
			CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot;
			Snapshot.ModuleGraph.AssemblyId = 14101;
			CirrovaAuthoring::FCirrovaAuthoringSession Session;
			Session.InitializeFromSnapshot(Snapshot);
			return Session;
		}

		void OnBegin(FCirrovaTestHarness&) override
		{
			// 1) 创建源/模块/边 + 共享校验 + 撤销重做 + 非破坏性失败。
			{
				CirrovaAuthoring::FCirrovaAuthoringSession Session = MakeSession();
				AddCheck(Session.AddInputContractEntry(MakeInputEntry(
					TEXT("T141Drive"),
					ECirrovaInputContractValueType::Float,
					0.0f,
					1.0f,
					0.0f)),
					TEXT("T141 AddInputContractEntry failed"));
				Session.ClearHistory();
				AddCheck(Session.CreateSource(FName(TEXT("T141Drive"))), TEXT("T141 CreateSource failed"));
				AddCheck(Session.CreateModule(FName(TEXT("Propeller"))), TEXT("T141 CreateModule failed"));
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot& First = Session.GetSnapshot();
				AddCheck(First.ModuleGraph.Sources.Num() == 1 && First.ModuleGraph.Modules.Num() == 1,
					TEXT("T141 created nodes missing"));
				const int64 SourceId = First.ModuleGraph.Sources[0].StableId;
				const int64 ModuleId = First.ModuleGraph.Modules[0].StableId;
				AddCheck(Session.CreateEdge(SourceId, CirrovaModuleGraph::SourcePort, ModuleId, FName(TEXT("Trigger"))),
					TEXT("T141 CreateEdge Trigger failed: ") + CirrovaAuthoring::Diagnostics::JoinText(Session.GetLastDiagnostics()));
				const int32 EdgesAfterCreate = Session.GetSnapshot().ModuleGraph.Edges.Num();
				const int64 EdgeId = Session.GetSnapshot().ModuleGraph.Edges[0].StableId;
				AddCheck(Session.GetUndoCount() == 3, TEXT("T141 undo count after create mismatch"));

				// 第二 Propeller 连接其 Shaft：第一 Propeller 同时连 Trigger 与 Shaft 无合法模式，由共享校验拒绝。
				AddCheck(Session.CreateModule(FName(TEXT("Propeller"))), TEXT("T141 create second propeller failed"));
				const int64 SecondModuleId = Session.GetSnapshot().ModuleGraph.Modules.Last().StableId;
				const bool bConflictRejected = Session.CreateEdge(
					ModuleId, FName(TEXT("Shaft")), SecondModuleId, FName(TEXT("Shaft")));
				AddCheck(!bConflictRejected, TEXT("T141 mode-conflicting edge was accepted"));
				AddCheck(Session.GetSnapshot().ModuleGraph.Edges.Num() == EdgesAfterCreate,
					TEXT("T141 rejected edge mutated graph"));
				const CirrovaAuthoring::FCirrovaAuthoringDiagnostic* ConflictDiag =
					FindDiagnostic(Session.GetLastDiagnostics(), FName(TEXT("Compile.Failed")));
				AddCheck(ConflictDiag && !ConflictDiag->Message.IsEmpty(),
					TEXT("T141 rejected edge did not report shared compile diagnostic"));

				// 诊断跳转：节点/边/通道定位。
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic NodeDiag;
				NodeDiag.NodeId = ModuleId;
				NodeDiag.EdgeId = EdgeId;
				NodeDiag.PortName = FName(TEXT("Trigger"));
				const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget NodeTarget = Session.ResolveJumpTarget(NodeDiag);
				AddCheck(NodeTarget.bResolved && NodeTarget.FocusKind == FName(TEXT("ModuleNode"))
					&& NodeTarget.NodeId == ModuleId,
					TEXT("T141 diagnostic jump to module node failed"));
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic EdgeDiag;
				EdgeDiag.EdgeId = EdgeId;
				const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget EdgeTarget = Session.ResolveJumpTarget(EdgeDiag);
				AddCheck(EdgeTarget.bResolved && EdgeTarget.FocusKind == FName(TEXT("Edge"))
					&& EdgeTarget.EdgeId == EdgeId, TEXT("T141 diagnostic jump to edge failed"));
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic ChannelDiag;
				ChannelDiag.ChannelName = FName(TEXT("T141Drive"));
				const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget ChannelTarget = Session.ResolveJumpTarget(ChannelDiag);
				AddCheck(ChannelTarget.bResolved && ChannelTarget.FocusKind == FName(TEXT("Channel")),
					TEXT("T141 diagnostic jump to channel failed"));

				// 端口重连：源边改为第二 Propeller.Shaft -> 第一 Propeller.Shaft（二者均仅接 Shaft，模式合法）。
				AddCheck(Session.ReconnectEdge(EdgeId, SecondModuleId, FName(TEXT("Shaft")), ModuleId, FName(TEXT("Shaft"))),
					TEXT("T141 ReconnectEdge to shaft failed: ")
						+ CirrovaAuthoring::Diagnostics::JoinText(Session.GetLastDiagnostics()));
				const FCirrovaGraphEdge* Reconnected = Session.GetSnapshot().ModuleGraph.Edges.FindByPredicate(
					[EdgeId](const FCirrovaGraphEdge& Edge) { return Edge.StableId == EdgeId; });
				AddCheck(Reconnected && Reconnected->Source.NodeId == SecondModuleId
					&& Reconnected->Source.Port == FName(TEXT("Shaft"))
					&& Reconnected->Target.NodeId == ModuleId
					&& Reconnected->Target.Port == FName(TEXT("Shaft")),
					TEXT("T141 reconnect state mismatch"));
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult Validated = Session.ValidateGraph();
				AddCheck(Validated.bValid, TEXT("T141 reconnected graph invalid: ") + Validated.Describe());
				AddCheck(Validated.ResolvedModes.ContainsByPredicate(
						[](const CirrovaAuthoring::FCirrovaResolvedModuleMode& Mode)
						{
							return Mode.StableId == 3 && Mode.ModeId != 0;
						}) || Validated.ResolvedModes.ContainsByPredicate(
						[](const CirrovaAuthoring::FCirrovaResolvedModuleMode& Mode)
						{
							return Mode.StableId == 2 && Mode.ModeId != 0;
						}),
					TEXT("T141 reconnected graph mode not resolved"));

				// 检查文本与角色字段可用性。
				{
					const CirrovaAuthoring::FCirrovaAuthoringSnapshot DefaultSnapshot = MakeDefaultSnapshot();
					const int64 WheelId = FindFirstWheelId(DefaultSnapshot);
					const FString Inspection = CirrovaAuthoring::BuildInspectionText(
						DefaultSnapshot, 7, { TEXT("VisualBinding[0]:Wheel.10") });
					AddCheck(Inspection.Contains(TEXT("采用修订：7"))
						&& Inspection.Contains(TEXT("执行模式"))
						&& Inspection.Contains(TEXT("字段可用性"))
						&& Inspection.Contains(TEXT("角色 FrontLeft"))
						&& Inspection.Contains(FString::Printf(TEXT("提供者 Wheel.%lld"), WheelId)),
						TEXT("T141 inspection text missing adopted revision/mode/role/field availability: ") + Inspection);
				}

				AddCheck(Session.Undo(), TEXT("T141 Undo failed"));
				AddCheck(Session.Redo(), TEXT("T141 Redo failed"));

				// 创建与删除节点/边、级联删除与撤销。
				AddCheck(Session.CreateModule(FName(TEXT("Thruster"))), TEXT("T141 create thruster module failed"));
				const int64 ThrusterId = Session.GetSnapshot().ModuleGraph.Modules.Last().StableId;
				AddCheck(Session.DeleteNode(ThrusterId), TEXT("T141 DeleteNode failed"));
				AddCheck(Session.GetSnapshot().ModuleGraph.Modules.Num() == 2, TEXT("T141 DeleteNode did not remove module"));
				AddCheck(Session.Undo(), TEXT("T141 Undo delete failed"));
				AddCheck(Session.GetSnapshot().ModuleGraph.Modules.Num() == 3, TEXT("T141 Undo delete did not restore module"));
				const int64 ExistingEdgeId = Session.GetSnapshot().ModuleGraph.Edges[0].StableId;
				AddCheck(Session.DeleteEdge(ExistingEdgeId), TEXT("T141 DeleteEdge failed"));
				AddCheck(Session.GetSnapshot().ModuleGraph.Edges.IsEmpty(), TEXT("T141 DeleteEdge did not remove edge"));
				AddCheck(Session.Undo() && Session.GetSnapshot().ModuleGraph.Edges.Num() == 1,
					TEXT("T141 Undo delete edge failed"));
			}

			// 2) 复制粘贴（含内部边）与撤销重做。
			{
				CirrovaAuthoring::FCirrovaAuthoringSession Session = MakeSession();
				AddCheck(Session.AddInputContractEntry(MakeInputEntry(
					TEXT("T141Copy"),
					ECirrovaInputContractValueType::Float,
					0.0f,
					1.0f,
					0.0f)),
					TEXT("T141 copy contract entry failed"));
				Session.ClearHistory();
				AddCheck(Session.CreateSource(FName(TEXT("T141Copy"))), TEXT("T141 copy source failed"));
				AddCheck(Session.CreateModule(FName(TEXT("Propeller"))), TEXT("T141 copy module failed"));
				const int64 SourceId = Session.GetSnapshot().ModuleGraph.Sources[0].StableId;
				const int64 ModuleId = Session.GetSnapshot().ModuleGraph.Modules[0].StableId;
				AddCheck(Session.CreateEdge(SourceId, CirrovaModuleGraph::SourcePort, ModuleId, FName(TEXT("Trigger"))),
					TEXT("T141 copy edge failed"));
				AddCheck(Session.CopyNodes({ SourceId, ModuleId }) && Session.GetClipboardNodeCount() == 2,
					TEXT("T141 CopyNodes failed"));
				const int32 ModulesBefore = Session.GetSnapshot().ModuleGraph.Modules.Num();
				const int32 EdgesBefore = Session.GetSnapshot().ModuleGraph.Edges.Num();
				const TArray<int64> Created = Session.PasteClipboard();
				AddCheck(Created.Num() == 1, TEXT("T141 PasteClipboard created node count mismatch: ")
					+ FString::FromInt(Created.Num()) + TEXT(" diag=")
					+ CirrovaAuthoring::Diagnostics::JoinText(Session.GetLastDiagnostics()));
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot AfterPaste = Session.GetSnapshot();
				AddCheck(AfterPaste.ModuleGraph.Modules.Num() == ModulesBefore + 1
					&& AfterPaste.ModuleGraph.Edges.Num() == EdgesBefore + 1
					&& AfterPaste.ModuleGraph.Sources.Num() == 1,
					TEXT("T141 paste graph shape mismatch"));
				AddCheck(AfterPaste.ModuleGraph.Modules.Last().StableId != ModuleId
					&& Session.ValidateGraph().bValid,
					TEXT("T141 pasted module ID reused or graph invalid"));
				AddCheck(Session.Undo() && Session.GetSnapshot().ModuleGraph.Modules.Num() == ModulesBefore,
					TEXT("T141 Undo paste failed"));
				AddCheck(Session.Redo() && Session.GetSnapshot().ModuleGraph.Modules.Num() == ModulesBefore + 1,
					TEXT("T141 Redo paste failed"));
			}

			// 3) 模块角色槽命名、重名诊断、撤销重做与跳转。
			{
				CirrovaAuthoring::FCirrovaAuthoringSession Session;
				Session.InitializeFromSnapshot(MakeDefaultSnapshot());
				const int64 FirstWheelId = FindFirstWheelId(Session.GetSnapshot());
				const int64 SecondWheelId = FindModuleIdByType(Session.GetSnapshot(), FName(TEXT("Wheel")), 1);
				AddCheck(
					Session.SetModuleRoleName(FirstWheelId, FName(TEXT("Wheel")), FName(TEXT("FrontLeftRenamed"))),
					TEXT("T141 SetModuleRoleName failed: ")
						+ CirrovaAuthoring::Diagnostics::JoinText(Session.GetLastDiagnostics()));
				const FCirrovaGraphModule* FirstWheel =
					Session.GetSnapshot().ModuleGraph.Modules.FindByPredicate(
						[FirstWheelId](const FCirrovaGraphModule& Module) { return Module.StableId == FirstWheelId; });
				const FCirrovaModuleRoleBinding* Binding = FirstWheel
					? FirstWheel->RoleBindings.FindByPredicate(
						[](const FCirrovaModuleRoleBinding& Candidate)
						{
							return Candidate.SlotName == FName(TEXT("Wheel"));
						})
					: nullptr;
				AddCheck(Binding && Binding->RoleName == FName(TEXT("FrontLeftRenamed")),
					TEXT("T141 SetModuleRoleName did not update role binding"));
				AddCheck(!Session.SetModuleRoleName(FirstWheelId, FName(TEXT("NoSuchSlot")), FName(TEXT("X"))),
					TEXT("T141 unknown role slot should fail"));
				AddCheck(!Session.SetModuleRoleName(FirstWheelId, FName(TEXT("Wheel")), FName(TEXT("Bad Name"))),
					TEXT("T141 invalid role name should fail"));
				AddCheck(Session.Undo(), TEXT("T141 Undo role edit failed"));
				AddCheck(Session.Redo(), TEXT("T141 Redo role edit failed"));
				AddCheck(
					Session.SetModuleRoleName(SecondWheelId, FName(TEXT("Wheel")), FName(TEXT("FrontLeftRenamed"))),
					TEXT("T141 duplicate role binding set failed"));
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation DuplicateValidation = Session.ValidateAll();
				AddCheck(
					DuplicateValidation.HasErrors()
						&& HasDiagnosticCode(DuplicateValidation.Diagnostics, FName(TEXT("Role.Duplicate"))),
					TEXT("T141 duplicate effective role name missing Role.Duplicate"));
				AddCheck(Session.Undo() && Session.Undo(), TEXT("T141 Undo duplicate/rename failed"));
				AddCheck(Session.Redo(), TEXT("T141 Redo rename failed"));

				CirrovaAuthoring::FCirrovaAuthoringDiagnostic RoleDiag;
				RoleDiag.RoleName = FName(TEXT("FrontLeftRenamed"));
				const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget RoleTarget = Session.ResolveJumpTarget(RoleDiag);
				AddCheck(RoleTarget.bResolved && RoleTarget.FocusKind == FName(TEXT("Role"))
					&& RoleTarget.GraphKind == FName(TEXT("ModuleGraph"))
					&& RoleTarget.NodeId == FirstWheelId,
					TEXT("T141 diagnostic jump to module role failed"));
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic UnknownRoleDiag;
				UnknownRoleDiag.RoleName = FName(TEXT("NoSuchRoleName"));
				const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget UnknownRoleTarget =
					Session.ResolveJumpTarget(UnknownRoleDiag);
				AddCheck(UnknownRoleTarget.bResolved && UnknownRoleTarget.FocusKind == FName(TEXT("Role"))
					&& UnknownRoleTarget.GraphKind == FName(TEXT("Role")),
					TEXT("T141 diagnostic jump to unresolved role failed"));

				// 提供者->角色->消费者与字段可用性。
				TArray<FCirrovaRoleDeclaration> Declarations;
				FCirrovaRoleDeclaration Declaration;
				Declaration.RoleName = FName(TEXT("FrontLeftRenamed"));
				Declaration.Type = ECirrovaRoleType::Wheel;
				Declarations.Add(Declaration);
				TArray<FCirrovaRoleProviderBinding> Bindings;
				FCirrovaRoleProviderBinding ProviderBinding;
				ProviderBinding.RoleName = FName(TEXT("FrontLeftRenamed"));
				ProviderBinding.ProviderKind = ECirrovaRoleProviderKind::Wheel;
				ProviderBinding.StableId = FirstWheelId;
				Bindings.Add(ProviderBinding);
				const FString WheelProviderKey = FString::Printf(TEXT("Wheel.%lld"), FirstWheelId);
				const TArray<CirrovaAuthoring::FCirrovaRoleLinkInfo> Links = CirrovaAuthoring::BuildRoleLinks(
					Declarations,
					Bindings,
					{ WheelProviderKey },
					{ TEXT("VisualBinding[0]:Wheel.10") },
					1);
				AddCheck(Links.Num() == 1 && Links[0].bProviderResolved && Links[0].bRoleDeclared
					&& Links[0].RoleName == FName(TEXT("FrontLeftRenamed"))
					&& Links[0].FieldAvailability.Contains(TEXT("字段可用"))
					&& Links[0].Describe().Contains(WheelProviderKey)
					&& Links[0].Describe().Contains(TEXT("FrontLeftRenamed"))
					&& Links[0].Describe().Contains(TEXT("VisualBinding[0]:Wheel.10")),
					TEXT("T141 provider->role->consumer link missing field availability"));
				const TArray<CirrovaAuthoring::FCirrovaRoleLinkInfo> UnboundLinks = CirrovaAuthoring::BuildRoleLinks(
					Declarations,
					Bindings,
					{ TEXT("Wheel.999") },
					{ TEXT("VisualBinding[1]:Wheel.999") },
					1);
				AddCheck(UnboundLinks.Num() == 1 && !UnboundLinks[0].bProviderResolved
					&& UnboundLinks[0].FieldAvailability.Contains(TEXT("字段不可用")),
					TEXT("T141 unresolved provider should report unavailable fields"));
			}

			// 4) 蓝图可调用会话包装：编辑操作、检查文本、连接建议、诊断跳转与规范 JSON 往返。
			{
				UCirrovaVehicleDefinition* Definition = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
				CirrovaAuthoring::ApplySnapshotToDefinition(MakeSession().GetSnapshot(), Definition);
				UCirrovaAuthoringSessionObject* BlueprintSession =
					NewObject<UCirrovaAuthoringSessionObject>(GetTransientPackage());
				BlueprintSession->InitializeFromDefinition(Definition);
				FString Diagnostics;
				AddCheck(BlueprintSession->AddInputContractEntry(MakeInputEntry(
					TEXT("BPChannel"),
					ECirrovaInputContractValueType::Float,
					0.0f,
					1.0f,
					0.0f), Diagnostics),
					TEXT("T141 Blueprint session AddInputContractEntry failed: ") + Diagnostics);
				AddCheck(BlueprintSession->CreateSource(FName(TEXT("BPChannel")), Diagnostics),
					TEXT("T141 Blueprint session CreateSource failed: ") + Diagnostics);
				AddCheck(BlueprintSession->CreateModule(FName(TEXT("Propeller")), Diagnostics),
					TEXT("T141 Blueprint session CreateModule failed: ") + Diagnostics);
				{
					FString WrapperJson;
					FString WrapperJsonError;
					BlueprintSession->GetSnapshotJson(WrapperJson, WrapperJsonError);
					AddCheck(BlueprintSession->CreateEdge(
						1, CirrovaModuleGraph::SourcePort, 2, FName(TEXT("Trigger")), Diagnostics),
						TEXT("T141 Blueprint session CreateEdge failed: ") + Diagnostics + TEXT(" snapshot=") + WrapperJson);
				}
				AddCheck(BlueprintSession->CreateModule(FName(TEXT("Propeller")), Diagnostics),
					TEXT("T141 Blueprint session second Propeller failed: ") + Diagnostics);
				AddCheck(
					BlueprintSession->SetModuleRoleName(
						3, FName(TEXT("Module")), FName(TEXT("BPModuleRole")), Diagnostics),
					TEXT("T141 Blueprint session SetModuleRoleName failed: ") + Diagnostics);
				FString ValidationReport;
				AddCheck(BlueprintSession->ValidateGraph(ValidationReport) && !ValidationReport.IsEmpty(),
					TEXT("T141 Blueprint session ValidateGraph failed: ") + ValidationReport);
				TArray<FString> Suggestions;
				BlueprintSession->GetConnectionSuggestions(1, CirrovaModuleGraph::SourcePort, Suggestions);
				AddCheck(Suggestions.Num() > 0 && (Suggestions[0].Contains(TEXT("方向")) || Suggestions[0].Contains(TEXT("冲突"))),
					TEXT("T141 Blueprint session connection suggestions empty/invalid"));
				const FString Inspection = BlueprintSession->BuildInspectionText(3);
				AddCheck(Inspection.Contains(TEXT("采用修订：3"))
					&& Inspection.Contains(TEXT("字段可用性")),
					TEXT("T141 Blueprint session inspection text mismatch"));
				int32 ClipboardCount = 0;
				AddCheck(BlueprintSession->CopyNodes({ 1, 2 }, ClipboardCount) && ClipboardCount == 2,
					TEXT("T141 Blueprint session CopyNodes failed"));
				TArray<int64> CreatedIds;
				AddCheck(BlueprintSession->PasteClipboard(CreatedIds, Diagnostics) && !CreatedIds.IsEmpty(),
					TEXT("T141 Blueprint session PasteClipboard failed: ") + Diagnostics);
				AddCheck(BlueprintSession->Undo(), TEXT("T141 Blueprint session Undo failed"));
				AddCheck(BlueprintSession->Redo(), TEXT("T141 Blueprint session Redo failed"));
				AddCheck(BlueprintSession->Undo(), TEXT("T141 Blueprint session second Undo failed"));
				AddCheck(BlueprintSession->SetModuleRoleName(
						3, FName(TEXT("Module")), FName(TEXT("BPRenamed")), Diagnostics),
					TEXT("T141 Blueprint session SetModuleRoleName rename failed: ") + Diagnostics);
				AddCheck(BlueprintSession->ReconnectEdge(
						1, 2, FName(TEXT("Shaft")), 3, FName(TEXT("Shaft")), Diagnostics),
					TEXT("T141 Blueprint session ReconnectEdge failed: ") + Diagnostics);
				AddCheck(BlueprintSession->Undo(), TEXT("T141 Blueprint session Undo reconnect failed"));
				AddCheck(BlueprintSession->CreateEdge(
						1, CirrovaModuleGraph::SourcePort, 2, FName(TEXT("Trigger")), Diagnostics) == false
						&& Diagnostics.Contains(TEXT("EdgeConflict")),
					TEXT("T141 Blueprint session occupied-input rejection/diagnostic mismatch: ") + Diagnostics);
				AddCheck(BlueprintSession->GetDiagnosticCount() > 0,
					TEXT("T141 Blueprint session diagnostics empty"));
				FString FocusKind;
				int64 JumpNodeId = 0;
				int64 JumpEdgeId = 0;
				FName JumpPort;
				FName JumpRole;
				FName JumpChannel;
				FString JumpLabel;
				AddCheck(BlueprintSession->JumpToDiagnosticIndex(
						0, FocusKind, JumpNodeId, JumpEdgeId, JumpPort, JumpRole, JumpChannel, JumpLabel)
					&& !FocusKind.IsEmpty() && !JumpLabel.IsEmpty(),
					TEXT("T141 Blueprint session diagnostic jump failed"));
				FString SnapshotJson;
				FString SnapshotError;
				AddCheck(BlueprintSession->GetSnapshotJson(SnapshotJson, SnapshotError) && !SnapshotJson.IsEmpty(),
					TEXT("T141 Blueprint session GetSnapshotJson failed: ") + SnapshotError);
				UCirrovaAuthoringSessionObject* ReloadedSession =
					NewObject<UCirrovaAuthoringSessionObject>(GetTransientPackage());
				AddCheck(ReloadedSession->InitializeFromSnapshotJson(SnapshotJson, SnapshotError),
					TEXT("T141 Blueprint session InitializeFromSnapshotJson failed: ") + SnapshotError);
				FString ReloadedJson;
				AddCheck(ReloadedSession->GetSnapshotJson(ReloadedJson, SnapshotError) && ReloadedJson == SnapshotJson,
					TEXT("T141 Blueprint session snapshot JSON round-trip drifted"));
				AddCheck(BlueprintSession->DeleteEdge(99, Diagnostics) == false,
					TEXT("T141 Blueprint session DeleteEdge of unknown id should fail"));
				AddCheck(BlueprintSession->DeleteNode(2, Diagnostics), TEXT("T141 Blueprint session DeleteNode failed"));
				AddCheck(BlueprintSession->Undo(), TEXT("T141 Blueprint session Undo delete node failed"));
			}

			Complete(TEXT("T141 graph edit session operations, shared validation, undo/redo, clipboard, module roles, jump and Blueprint session wrapper verified"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T143 Pre-Cook Validation, Soft/Class Loading and Serialization Guard

	class FT143PreCookScenario final : public FCirrovaTestScenario
	{
	public:
		FT143PreCookScenario() : FCirrovaTestScenario(TEXT("T143"), 15.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot = MakeCookSnapshot(14301);
			CirrovaAuthoring::FCirrovaPreCookInput GoodInput;
			GoodInput.Snapshot = Snapshot;
			GoodInput.AssetPath = TEXT("/Game/Test/EditorTestDefinition");
			GoodInput.BehaviorClassPaths.Add(TEXT("/Script/CoreUObject.Object"));
			GoodInput.SoftReferences.Add(FSoftObjectPath(TEXT("/Script/Cirrova.CirrovaVehicleComponent")));

			const CirrovaAuthoring::FCirrovaPreCookReport GoodReport = CirrovaAuthoring::ValidateSnapshotForCook(GoodInput);
			AddCheck(GoodReport.bPassed,
				TEXT("T143 valid snapshot failed pre-cook validation: ") + GoodReport.Describe());
			AddCheck(GoodReport.CanonicalHash != 0, TEXT("T143 canonical hash missing"));
			AddCheck(GoodReport.CheckedCategories.Contains(FName(TEXT("ModuleTypes")))
				&& GoodReport.CheckedCategories.Contains(FName(TEXT("ModuleGraph")))
				&& GoodReport.CheckedCategories.Contains(FName(TEXT("Snapshot")))
				&& GoodReport.CheckedCategories.Contains(FName(TEXT("Definition")))
				&& GoodReport.CheckedCategories.Contains(FName(TEXT("BehaviorClasses")))
				&& GoodReport.CheckedCategories.Contains(FName(TEXT("SoftReferences")))
				&& GoodReport.CheckedCategories.Contains(FName(TEXT("SerializationGuard"))),
				TEXT("T143 pre-cook checked categories incomplete"));

			// 复制/规范数据往返：哈希与校验结果一致。
			{
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot Copied = Snapshot;
				AddCheck(CirrovaAuthoring::ComputeSnapshotHash(Copied) == GoodReport.CanonicalHash,
					TEXT("T143 copied snapshot hash changed"));
				FString CanonicalText;
				FString CanonicalError;
				AddCheck(CirrovaAuthoring::SerializeSnapshotCanonical(Copied, CanonicalText, CanonicalError),
					TEXT("T143 canonical serialization failed: ") + CanonicalError);
				AddCheck(CanonicalText.Contains(TEXT("module_graph_begin"))
					&& CanonicalText.Contains(TEXT("Thruster"))
					&& CanonicalText.Contains(TEXT("snapshot_version=3")),
					TEXT("T143 canonical serialization content mismatch"));
				FCirrovaModuleGraphDocument RoundTripGraph;
				FString RoundTripError;
				FString ModuleJson;
				const CirrovaModuleGraph::FCirrovaModuleValidationResolver CookResolver =
					FCirrovaModuleCatalog::Get().MakeValidationResolver();
				AddCheck(Copied.ModuleGraph.ToJson(ModuleJson, RoundTripError, &CookResolver)
					&& FCirrovaModuleGraphDocument::FromJson(ModuleJson, RoundTripGraph, RoundTripError, &CookResolver)
					&& RoundTripGraph.Modules.ContainsByPredicate(
						[](const FCirrovaGraphModule& Module)
						{
							return Module.StableId == 10 && Module.TypeId == FName(TEXT("Thruster"));
						}),
					TEXT("T143 module graph JSON round-trip failed: ") + RoundTripError);
				CirrovaAuthoring::FCirrovaPreCookInput CopiedInput = GoodInput;
				CopiedInput.Snapshot = Copied;
				const CirrovaAuthoring::FCirrovaPreCookReport CopiedReport =
					CirrovaAuthoring::ValidateSnapshotForCook(CopiedInput);
				AddCheck(CopiedReport.bPassed && CopiedReport.CanonicalHash == GoodReport.CanonicalHash,
					TEXT("T143 copied snapshot validation/hash differs"));
			}

			// 缺失插件模块类型。
			{
				CirrovaAuthoring::FCirrovaAuthoringSnapshot Bad = Snapshot;
				FCirrovaGraphModule* Thruster = Bad.ModuleGraph.Modules.FindByPredicate(
					[](const FCirrovaGraphModule& Module) { return Module.StableId == 10; });
				if (Thruster) { Thruster->TypeId = FName(TEXT("MissingPluginModule")); }
				CirrovaAuthoring::FCirrovaPreCookInput Input = GoodInput;
				Input.Snapshot = Bad;
				const CirrovaAuthoring::FCirrovaPreCookReport Report = CirrovaAuthoring::ValidateSnapshotForCook(Input);
				AddCheck(!Report.bPassed && HasDiagnosticCode(Report.Diagnostics, FName(TEXT("Cook.MissingModuleType"))),
					TEXT("T143 missing module type not reported"));
				const CirrovaAuthoring::FCirrovaAuthoringDiagnostic* Diag =
					FindDiagnostic(Report.Diagnostics, FName(TEXT("Cook.MissingModuleType")));
				AddCheck(Diag && Diag->NodeId == 10 && !Diag->SuggestedAction.IsEmpty(),
					TEXT("T143 missing module type diagnostic lacks location/suggestion"));
			}

			// 行为类加载失败与软引用解析失败。
			{
				CirrovaAuthoring::FCirrovaPreCookInput Input = GoodInput;
				Input.BehaviorClassPaths.Add(TEXT("/Script/NoSuchPlugin.NoSuchBehaviorClass"));
				Input.SoftReferences.Add(FSoftObjectPath(TEXT("/Game/NoSuchPlugin/BP_Missing.BP_Missing")));
				Input.SoftReferences.Add(FSoftObjectPath());
				const CirrovaAuthoring::FCirrovaPreCookReport Report = CirrovaAuthoring::ValidateSnapshotForCook(Input);
				AddCheck(!Report.bPassed, TEXT("T143 missing class/soft reference should fail validation"));
				AddCheck(HasDiagnosticCode(Report.Diagnostics, FName(TEXT("Cook.MissingBehaviorClass"))),
					TEXT("T143 missing behavior class diagnostic missing"));
				AddCheck(HasDiagnosticCode(Report.Diagnostics, FName(TEXT("Cook.MissingSoftReference"))),
					TEXT("T143 missing soft reference diagnostic missing"));
				AddCheck(HasDiagnosticCode(Report.Diagnostics, FName(TEXT("Cook.InvalidSoftReference"))),
					TEXT("T143 invalid soft reference diagnostic missing"));
			}

			// 模块参数越界导致 Cook 校验失败。
			{
				CirrovaAuthoring::FCirrovaAuthoringSnapshot Bad = Snapshot;
				FCirrovaGraphModule* Thruster = Bad.ModuleGraph.Modules.FindByPredicate(
					[](const FCirrovaGraphModule& Module) { return Module.StableId == 10; });
				if (Thruster)
				{
					Thruster->Parameters.Add(
						FName(TEXT("ThrustN")),
						FCirrovaParameterValue::MakeFloat(-1.0f));
				}
				CirrovaAuthoring::FCirrovaPreCookInput Input = GoodInput;
				Input.Snapshot = Bad;
				const CirrovaAuthoring::FCirrovaPreCookReport Report = CirrovaAuthoring::ValidateSnapshotForCook(Input);
				AddCheck(!Report.bPassed
					&& (HasDiagnosticCode(Report.Diagnostics, FName(TEXT("Cook.ModuleParameterInvalid")))
						|| HasDiagnosticCode(Report.Diagnostics, FName(TEXT("Graph.ParameterInvalid")))),
					TEXT("T143 invalid module parameter not rejected"));
			}

			// 禁止序列化 PT 指针/编辑器图节点。
			{
				TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic> ScanDiags;
				AddCheck(!CirrovaAuthoring::ScanForbiddenRuntimeReferences(
					TEXT("{\"module_plan\":{\"ptr\":\"0x1\"}}"), ScanDiags)
					&& HasDiagnosticCode(ScanDiags, FName(TEXT("Cook.ForbiddenRuntimeReference"))),
					TEXT("T143 forbidden module_plan token not detected"));
				ScanDiags.Reset();
				AddCheck(!CirrovaAuthoring::ScanForbiddenRuntimeReferences(TEXT("EdGraphNode"), ScanDiags)
					&& HasDiagnosticCode(ScanDiags, FName(TEXT("Cook.ForbiddenRuntimeReference"))),
					TEXT("T143 forbidden editor graph token not detected"));
				ScanDiags.Reset();
				AddCheck(CirrovaAuthoring::ScanForbiddenRuntimeReferences(
					TEXT("{\"modules\":[]}"), ScanDiags) && ScanDiags.IsEmpty(),
					TEXT("T143 clean canonical JSON falsely flagged"));

				CirrovaAuthoring::FCirrovaPreCookInput BadInput = GoodInput;
				BadInput.ExtraSerializedJson.Add(TEXT("{\"FCirrovaModulePlan\":{\"bound\":true}}"));
				const CirrovaAuthoring::FCirrovaPreCookReport BadReport =
					CirrovaAuthoring::ValidateSnapshotForCook(BadInput);
				AddCheck(!BadReport.bPassed
					&& HasDiagnosticCode(BadReport.Diagnostics, FName(TEXT("Cook.ForbiddenRuntimeReference"))),
					TEXT("T143 extra serialized forbidden runtime reference not rejected"));

				TArray<FString> ForbiddenProperties;
				AddCheck(CirrovaAuthoring::FindForbiddenSerializedProperties(
					UCirrovaVehicleDefinition::StaticClass(), ForbiddenProperties)
					&& ForbiddenProperties.IsEmpty(),
					TEXT("T143 definition class contains forbidden serialized property: ")
						+ FString::Join(ForbiddenProperties, TEXT("; ")));
				AddCheck(CirrovaAuthoring::FindForbiddenSerializedProperties(
					FCirrovaModuleGraphDocument::StaticStruct(), ForbiddenProperties)
					&& ForbiddenProperties.IsEmpty(),
					TEXT("T143 module graph document class unexpectedly flagged: ")
						+ FString::Join(ForbiddenProperties, TEXT("; ")));
			}

			// 通过定义资产入口校验。
			{
				TStrongObjectPtr<UCirrovaVehicleDefinition> Definition(
					NewObject<UCirrovaVehicleDefinition>(GetTransientPackage()));
				CirrovaAuthoring::ApplySnapshotToDefinition(Snapshot, Definition.Get());
				const CirrovaAuthoring::FCirrovaPreCookReport Report =
					CirrovaAuthoring::ValidateDefinitionForCook(Definition.Get(), { TEXT("/Script/CoreUObject.Object") }, {});
				AddCheck(Report.bPassed, TEXT("T143 definition pre-cook validation failed: ") + Report.Describe());
				const CirrovaAuthoring::FCirrovaPreCookReport MissingBehavior =
					CirrovaAuthoring::ValidateDefinitionForCook(
						Definition.Get(), { TEXT("/Script/Missing.MissingBehavior") }, {});
				AddCheck(!MissingBehavior.bPassed
					&& HasDiagnosticCode(MissingBehavior.Diagnostics, FName(TEXT("Cook.MissingBehaviorClass"))),
					TEXT("T143 definition pre-cook missing behavior class not reported"));
			}

			Complete(TEXT("T143 pre-cook module/class/soft-ref/serialization validation verified"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T144 Canonical Snapshot Persistence Round-Trip

	class FT144PersistenceScenario final : public FCirrovaTestScenario
	{
	public:
		FT144PersistenceScenario() : FCirrovaTestScenario(TEXT("T144"), 10.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot = MakeCookSnapshot(14401);
			const uint64 OriginalHash = CirrovaAuthoring::ComputeSnapshotHash(Snapshot);
			FString OriginalGraphJson;
			FString OriginalGraphError;
			const CirrovaModuleGraph::FCirrovaModuleValidationResolver PersistenceResolver =
				FCirrovaModuleCatalog::Get().MakeValidationResolver();
			AddCheck(Snapshot.ModuleGraph.ToJson(OriginalGraphJson, OriginalGraphError, &PersistenceResolver),
				TEXT("T144 source module graph JSON failed: ") + OriginalGraphError);

			FString Json;
			FString Error;
			AddCheck(CirrovaAuthoring::SerializeSnapshotToJson(Snapshot, Json, Error) && !Json.IsEmpty(),
				TEXT("T144 snapshot serialization failed: ") + Error);
			const FString Directory = FPaths::Combine(
				FPaths::ProjectSavedDir(), TEXT("CirrovaTests"),
				FString::Printf(TEXT("Persistence_%s"), *FGuid::NewGuid().ToString(EGuidFormats::Short)));
			const FString SnapshotPath = FPaths::Combine(Directory, TEXT("snapshot.json"));
			AddCheck(IFileManager::Get().MakeDirectory(*Directory, true)
				&& FFileHelper::SaveStringToFile(Json, *SnapshotPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM),
				TEXT("T144 failed to write snapshot persistence file"));

			FString LoadedJson;
			AddCheck(FFileHelper::LoadFileToString(LoadedJson, *SnapshotPath),
				TEXT("T144 failed to read snapshot persistence file"));
			CirrovaAuthoring::FCirrovaAuthoringSnapshot Reloaded;
			AddCheck(CirrovaAuthoring::DeserializeSnapshotFromJson(LoadedJson, Reloaded, Error),
				TEXT("T144 snapshot reload failed: ") + Error);
			const uint64 ReloadedHash = CirrovaAuthoring::ComputeSnapshotHash(Reloaded);
			AddCheck(ReloadedHash == OriginalHash && ReloadedHash != 0,
				FString::Printf(TEXT("T144 hash drift after reload: before=%llu after=%llu"),
					static_cast<unsigned long long>(OriginalHash), static_cast<unsigned long long>(ReloadedHash)));
			{
				FString OrigCanon, RelCanon, OrigErr, RelErr;
				const bool bOrigOk = CirrovaAuthoring::SerializeSnapshotCanonical(Snapshot, OrigCanon, OrigErr);
				const bool bRelOk = CirrovaAuthoring::SerializeSnapshotCanonical(Reloaded, RelCanon, RelErr);
				AddCheck(bOrigOk && bRelOk && !OrigCanon.IsEmpty() && !RelCanon.IsEmpty(),
					TEXT("T144 canonical serialization failed: ") + OrigErr + TEXT(" / ") + RelErr);
				if (bOrigOk && bRelOk)
				{
					int32 DiffIndex = INDEX_NONE;
					for (int32 Index = 0; Index < FMath::Min(OrigCanon.Len(), RelCanon.Len()); ++Index)
					{
						if (OrigCanon[Index] != RelCanon[Index]) { DiffIndex = Index; break; }
					}
					if (DiffIndex == INDEX_NONE && OrigCanon.Len() != RelCanon.Len()) { DiffIndex = FMath::Min(OrigCanon.Len(), RelCanon.Len()); }
					AddCheck(DiffIndex == INDEX_NONE,
						FString::Printf(TEXT("T144 canonical diff at %d: orig=[%s] rel=[%s]"),
							DiffIndex, DiffIndex >= 0 && OrigCanon.Len() > DiffIndex
								? *OrigCanon.Mid(FMath::Max(0, DiffIndex - 40), 120) : TEXT("<end>"),
							DiffIndex >= 0 && RelCanon.Len() > DiffIndex
								? *RelCanon.Mid(FMath::Max(0, DiffIndex - 40), 120) : TEXT("<end>")));
				}
			}

			AddCheck(
				Reloaded.InputContract.Num() == Snapshot.InputContract.Num()
					&& Reloaded.InputContract.ContainsByPredicate(
						[](const FCirrovaInputContractEntry& Entry)
						{
							return Entry.Name == FName(TEXT("CookThrust"));
						}),
				TEXT("T144 input contract drifted after reload"));
			AddCheck(
				Reloaded.ModuleNodeOverrides.Num() == Snapshot.ModuleNodeOverrides.Num(),
				TEXT("T144 module node overrides drifted after reload"));

			FString ReloadedGraphJson;
			FString ReloadedError;
			AddCheck(Reloaded.ModuleGraph.ToJson(ReloadedGraphJson, ReloadedError, &PersistenceResolver)
				&& ReloadedGraphJson == OriginalGraphJson,
				TEXT("T144 module graph drifted after reload"));

			UCirrovaVehicleDefinition* Applied = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
			CirrovaAuthoring::ApplySnapshotToDefinition(Reloaded, Applied);
			const uint64 AppliedHash = CirrovaAuthoring::ComputeSnapshotHash(
				CirrovaAuthoring::CaptureDefinitionSnapshot(Applied));
			AddCheck(AppliedHash == OriginalHash, TEXT("T144 definition capture after reload drifted"));

			CirrovaAuthoring::FCirrovaPreCookInput CookInput;
			CookInput.Snapshot = Reloaded;
			CookInput.AssetPath = TEXT("/Game/Test/EditorTestPersistence");
			const CirrovaAuthoring::FCirrovaPreCookReport CookReport = CirrovaAuthoring::ValidateSnapshotForCook(CookInput);
			AddCheck(CookReport.bPassed && CookReport.CanonicalHash == OriginalHash,
				TEXT("T144 reloaded snapshot Cook validation/hash mismatch: ") + CookReport.Describe());
			AddMetric(TEXT("t144_original_hash"), static_cast<double>(OriginalHash));
			AddMetric(TEXT("t144_reloaded_hash"), static_cast<double>(ReloadedHash));
			AddMetric(TEXT("t144_snapshot_bytes"), Json.Len());
			Complete(TEXT("T144 canonical snapshot save/reload round-trip preserved graphs, overrides, contract and hash"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T153 Asset Editing, Contract/Module Roles and Diagnostic Jump

	class FT153AssetEditingScenario final : public FCirrovaTestScenario
	{
	public:
		FT153AssetEditingScenario() : FCirrovaTestScenario(TEXT("T153"), 15.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			// 通道重命名同步源与输入契约。
			{
				CirrovaAuthoring::FCirrovaAuthoringSession Session;
				Session.InitializeFromSnapshot(MakeDefaultSnapshot());
				AddCheck(Session.RenameChannel(FName(TEXT("Steering")), FName(TEXT("RenamedChannel"))),
					TEXT("T153 通道重命名失败"));
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot Renamed = Session.GetSnapshot();
				const FCirrovaGraphSource* Source = Renamed.ModuleGraph.Sources.FindByPredicate(
					[](const FCirrovaGraphSource& Entry)
					{
						return Entry.Channel == FName(TEXT("RenamedChannel"));
					});
				const bool bContractRenamed = Renamed.InputContract.ContainsByPredicate(
					[](const FCirrovaInputContractEntry& Entry)
					{
						return Entry.Name == FName(TEXT("RenamedChannel"));
					});
				const bool bOldContractGone = !Renamed.InputContract.ContainsByPredicate(
					[](const FCirrovaInputContractEntry& Entry)
					{
						return Entry.Name == FName(TEXT("Steering"));
					});
				AddCheck(Source && bContractRenamed && bOldContractGone,
					TEXT("T153 通道重命名未同步模块图源与输入契约"));
				AddCheck(!Session.RenameChannel(FName(TEXT("RenamedChannel")), FName(TEXT("Throttle"))),
					TEXT("T153 重命名为已有通道未被拒绝"));
				AddCheck(!Session.RenameChannel(FName(TEXT("NoSuchChannel")), FName(TEXT("FreshChannel"))),
					TEXT("T153 不存在的通道重命名应失败"));
				{
					const TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic> Diags = Session.GetLastDiagnostics();
					AddCheck(HasDiagnosticCode(Diags, FName(TEXT("Channel.NotFound")))
						|| HasDiagnosticCode(Diags, FName(TEXT("Channel.Invalid"))),
						TEXT("T153 通道错误诊断缺失"));
				}
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot AfterFailed = Session.GetSnapshot();
				const FCirrovaGraphSource* SourceAfter = AfterFailed.ModuleGraph.Sources.FindByPredicate(
					[](const FCirrovaGraphSource& Entry)
					{
						return Entry.StableId == 103;
					});
				AddCheck(
					SourceAfter && SourceAfter->Channel == FName(TEXT("RenamedChannel"))
						&& AfterFailed.InputContract.ContainsByPredicate(
							[](const FCirrovaInputContractEntry& Entry)
							{
								return Entry.Name == FName(TEXT("RenamedChannel"));
							}),
					TEXT("T153 通道重命名冲突后状态被修改"));
			}

			// 输入契约条目编辑与源同步。
			{
				CirrovaAuthoring::FCirrovaAuthoringSession Session;
				Session.InitializeFromSnapshot(MakeDefaultSnapshot());
				const int32 ContractCountBefore = Session.GetSnapshot().InputContract.Num();
				AddCheck(
					Session.AddInputContractEntry(MakeInputEntry(
						TEXT("T153Custom"),
						ECirrovaInputContractValueType::Float,
						0.0f,
						1.0f,
						0.0f)),
					TEXT("T153 AddInputContractEntry 失败"));
				AddCheck(!Session.AddInputContractEntry(MakeInputEntry(
						TEXT("T153Custom"),
						ECirrovaInputContractValueType::Float,
						0.0f,
						1.0f,
						0.0f)),
					TEXT("T153 重复输入契约条目应被拒绝"));
				int64 SourceId = 0;
				AddCheck(Session.CreateSource(FName(TEXT("T153Custom")), 1531, &SourceId) && SourceId == 1531,
					TEXT("T153 创建 T153Custom 源失败"));
				AddCheck(Session.RemoveInputContractEntry(FName(TEXT("T153Custom"))),
					TEXT("T153 RemoveInputContractEntry 失败"));
				AddCheck(Session.GetSnapshot().InputContract.Num() == ContractCountBefore,
					TEXT("T153 移除契约条目后数量不符"));
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation UnboundValidation = Session.ValidateAll();
				AddCheck(
					HasDiagnosticCode(UnboundValidation.Diagnostics, FName(TEXT("InputContract.SourceUnbound"))),
					TEXT("T153 移除契约条目后缺少 InputContract.SourceUnbound"));
				AddCheck(
					Session.AddInputContractEntry(MakeInputEntry(
						TEXT("T153Renamed"),
						ECirrovaInputContractValueType::Float,
						0.0f,
						1.0f,
						0.0f)),
					TEXT("T153 重新添加契约条目失败"));
				AddCheck(Session.SetSourceChannel(SourceId, FName(TEXT("T153Renamed"))),
					TEXT("T153 SetSourceChannel 失败"));
				AddCheck(!Session.SetSourceChannel(SourceId, FName(TEXT("Throttle"))),
					TEXT("T153 源通道设为已有通道应失败"));
			}

			// 模块角色槽绑定编辑与重名诊断。
			{
				CirrovaAuthoring::FCirrovaAuthoringSession Session;
				Session.InitializeFromSnapshot(MakeDefaultSnapshot());
				const int64 FirstWheelId = FindFirstWheelId(Session.GetSnapshot());
				const int64 SecondWheelId = FindModuleIdByType(Session.GetSnapshot(), FName(TEXT("Wheel")), 1);
				AddCheck(
					Session.SetModuleRoleName(FirstWheelId, FName(TEXT("Wheel")), FName(TEXT("FrontLeftEdited"))),
					TEXT("T153 SetModuleRoleName 合法编辑失败"));
				AddCheck(
					!Session.SetModuleRoleName(FirstWheelId, FName(TEXT("NoSuchSlot")), FName(TEXT("BadRole")))
						&& !Session.GetLastDiagnostics().IsEmpty(),
					TEXT("T153 未知角色槽未被拒绝"));
				AddCheck(
					!Session.SetModuleRoleName(FirstWheelId, FName(TEXT("Wheel")), FName(TEXT("Bad Role")))
						&& !Session.GetLastDiagnostics().IsEmpty(),
					TEXT("T153 非法角色名未被拒绝"));
				AddCheck(
					Session.SetModuleRoleName(SecondWheelId, FName(TEXT("Wheel")), FName(TEXT("FrontLeftEdited"))),
					TEXT("T153 重名角色绑定设置失败"));
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation DuplicateValidation = Session.ValidateAll();
				AddCheck(
					HasDiagnosticCode(DuplicateValidation.Diagnostics, FName(TEXT("Role.Duplicate"))),
					TEXT("T153 模块角色重名缺少 Role.Duplicate"));
				AddCheck(Session.Undo() && Session.Undo(), TEXT("T153 撤销角色绑定失败"));
				AddCheck(Session.Redo(), TEXT("T153 重做角色绑定失败"));
			}

			// 模块图节点编辑：参数、变换、启用与定义引用。
			{
				CirrovaAuthoring::FCirrovaAuthoringSession Session;
				Session.InitializeFromSnapshot(MakeDefaultSnapshot());
				const int64 FirstWheelId = FindFirstWheelId(Session.GetSnapshot());
				int64 EngineId = FindModuleIdByType(Session.GetSnapshot(), FName(TEXT("Engine")), 0);
				AddCheck(
					Session.SetModuleTypedParameter(FirstWheelId, FName(TEXT("RadiusM")), FCirrovaParameterValue::MakeFloat(0.4f)),
					TEXT("T153 SetModuleTypedParameter 合法值失败"));
				const FCirrovaGraphModule* Wheel = Session.GetSnapshot().ModuleGraph.Modules.FindByPredicate(
					[FirstWheelId](const FCirrovaGraphModule& Module) { return Module.StableId == FirstWheelId; });
				const FCirrovaParameterValue* Radius = Wheel ? Wheel->Parameters.Find(FName(TEXT("RadiusM"))) : nullptr;
				AddCheck(Radius && Radius->Equals(FCirrovaParameterValue::MakeFloat(0.4f)),
					TEXT("T153 参数覆盖未写入快照"));
				AddCheck(
					!Session.SetModuleTypedParameter(FirstWheelId, FName(TEXT("RadiusM")), FCirrovaParameterValue::MakeFloat(-1.0f))
						&& !Session.GetLastDiagnostics().IsEmpty(),
					TEXT("T153 越界参数未被拒绝"));
				AddCheck(
					!Session.SetModuleTypedParameter(FirstWheelId, FName(TEXT("UnknownParam")), FCirrovaParameterValue::MakeFloat(1.0f)),
					TEXT("T153 未知参数未被拒绝"));
				AddCheck(Session.ResetModuleParameter(FirstWheelId, FName(TEXT("RadiusM"))),
					TEXT("T153 ResetModuleParameter 失败"));
				const FCirrovaGraphModule* WheelAfterReset = Session.GetSnapshot().ModuleGraph.Modules.FindByPredicate(
					[FirstWheelId](const FCirrovaGraphModule& Module) { return Module.StableId == FirstWheelId; });
				AddCheck(WheelAfterReset && !WheelAfterReset->Parameters.Contains(FName(TEXT("RadiusM"))),
					TEXT("T153 ResetModuleParameter 未移除覆盖"));

				const float NaNValue = FMath::Sqrt(-1.0f);
				AddCheck(
					!Session.SetModuleTransform(
						FirstWheelId,
						FTransform(FRotator::ZeroRotator, FVector(NaNValue, 0.0f, 0.0f)))
						&& !Session.GetLastDiagnostics().IsEmpty(),
					TEXT("T153 非有限模块变换未被拒绝"));
				AddCheck(Session.SetModuleTransform(
						FirstWheelId,
						FTransform(FRotator::ZeroRotator, FVector(160.0f, -85.0f, 0.0f))),
					TEXT("T153 SetModuleTransform 失败"));
				AddCheck(Session.SetModuleEnabled(EngineId, false), TEXT("T153 SetModuleEnabled(false) 失败"));
				{
					const FCirrovaGraphModule* Engine = Session.GetSnapshot().ModuleGraph.Modules.FindByPredicate(
						[EngineId](const FCirrovaGraphModule& Module) { return Module.StableId == EngineId; });
					AddCheck(Engine && !Engine->bEnabled, TEXT("T153 模块禁用状态未写入快照"));
				}
				AddCheck(Session.SetModuleEnabled(EngineId, true), TEXT("T153 SetModuleEnabled(true) 失败"));

				AddCheck(Session.SetModuleNodeDefinition(FirstWheelId, FCirrovaModuleDefinitionRef()),
					TEXT("T153 SetModuleNodeDefinition 空引用失败"));
				{
					FCirrovaModuleDefinitionRef MissingRef;
					MissingRef.AssetPath = FSoftObjectPath(TEXT("/Game/T153/NoSuchDefinition.NoSuchDefinition"));
					AddCheck(
						!Session.SetModuleNodeDefinition(FirstWheelId, MissingRef)
							&& !Session.GetLastDiagnostics().IsEmpty(),
						TEXT("T153 不存在的定义引用未被拒绝"));
				}
			}

			// 编辑器聚合校验、模块角色与诊断跳转目标。
			{
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot Fixture = MakeDefaultSnapshot();
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation Validation =
					CirrovaAuthoring::ValidateDefinitionForEditor(Fixture);
				AddCheck(
					Validation.ModuleGraph.bValid && !Validation.HasErrors(),
					TEXT("T153 合法定义编辑器校验失败"));
				AddCheck(Validation.ResolvedModes.Num() >= 1,
					TEXT("T153 编辑器校验未解析模块执行模式"));
				CirrovaAuthoring::FCirrovaAuthoringSession Session;
				Session.InitializeFromSnapshot(Fixture);
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation SessionValidation = Session.ValidateAll();
				AddCheck(
					!SessionValidation.HasErrors()
						&& SessionValidation.ResolvedModes.Num() == Validation.ResolvedModes.Num(),
					TEXT("T153 会话 ValidateAll 与直接聚合结果不一致"));

				const int64 FirstWheelId = FindFirstWheelId(Fixture);
				const int64 SecondWheelId = FindModuleIdByType(Fixture, FName(TEXT("Wheel")), 1);
				const int64 EngineId = FindModuleIdByType(Fixture, FName(TEXT("Engine")), 0);
				CirrovaAuthoring::FCirrovaAuthoringSnapshot Bad = Fixture;
				{
					FCirrovaGraphModule* Engine = Bad.ModuleGraph.Modules.FindByPredicate(
						[EngineId](const FCirrovaGraphModule& Module) { return Module.StableId == EngineId; });
					if (Engine) { Engine->TypeId = FName(TEXT("NoSuchModule")); }
					FCirrovaGraphModule* Second = Bad.ModuleGraph.Modules.FindByPredicate(
						[SecondWheelId](const FCirrovaGraphModule& Module) { return Module.StableId == SecondWheelId; });
					if (Second)
					{
						for (FCirrovaModuleRoleBinding& Binding : Second->RoleBindings)
						{
							if (Binding.SlotName == FName(TEXT("Wheel")))
							{
								Binding.RoleName = FName(TEXT("FrontLeft"));
							}
						}
					}
					Bad.InputContract.Add(MakeInputEntry(
						TEXT("Dup"),
						ECirrovaInputContractValueType::Float,
						0.0f,
						1.0f,
						0.0f));
					Bad.InputContract.Add(MakeInputEntry(
						TEXT("Dup"),
						ECirrovaInputContractValueType::Float,
						0.0f,
						1.0f,
						0.0f));
				}
				const CirrovaAuthoring::FCirrovaDefinitionEditorValidation BadValidation =
					CirrovaAuthoring::ValidateDefinitionForEditor(Bad);
				AddCheck(BadValidation.HasErrors() && BadValidation.ModuleGraph.HasErrors(),
					TEXT("T153 非法定义聚合校验未报错"));
				AddCheck(
					HasDiagnosticCode(BadValidation.Diagnostics, FName(TEXT("Graph.ModuleInvalid")))
						&& HasDiagnosticCode(BadValidation.Diagnostics, FName(TEXT("Role.Duplicate")))
						&& HasDiagnosticCode(BadValidation.Diagnostics, FName(TEXT("InputContract.DuplicateName"))),
					TEXT("T153 编辑器校验未合并模块图/角色/输入契约诊断"));

				CirrovaAuthoring::FCirrovaAuthoringDiagnostic ModuleDiag;
				ModuleDiag.NodeId = FirstWheelId;
				const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget ModuleTarget = Session.ResolveJumpTarget(ModuleDiag);
				AddCheck(ModuleTarget.bResolved && ModuleTarget.FocusKind == FName(TEXT("ModuleNode"))
					&& ModuleTarget.GraphKind == FName(TEXT("ModuleGraph")) && ModuleTarget.NodeId == FirstWheelId,
					TEXT("T153 模块图节点跳转目标错误"));

				CirrovaAuthoring::FCirrovaAuthoringDiagnostic SourceNodeDiag;
				SourceNodeDiag.NodeId = 101;
				const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget SourceNodeTarget =
					Session.ResolveJumpTarget(SourceNodeDiag);
				AddCheck(SourceNodeTarget.bResolved && SourceNodeTarget.FocusKind == FName(TEXT("SourceNode"))
					&& SourceNodeTarget.GraphKind == FName(TEXT("ModuleGraph")) && SourceNodeTarget.NodeId == 101,
					TEXT("T153 模块图源节点跳转目标错误"));

				CirrovaAuthoring::FCirrovaAuthoringDiagnostic EdgeDiag;
				EdgeDiag.EdgeId = 201;
				const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget EdgeTarget = Session.ResolveJumpTarget(EdgeDiag);
				AddCheck(EdgeTarget.bResolved && EdgeTarget.FocusKind == FName(TEXT("Edge"))
					&& EdgeTarget.GraphKind == FName(TEXT("ModuleGraph")) && EdgeTarget.EdgeId == 201,
					TEXT("T153 模块图边跳转目标错误"));

				CirrovaAuthoring::FCirrovaAuthoringDiagnostic RoleDiag;
				RoleDiag.RoleName = FName(TEXT("FrontLeft"));
				const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget RoleTarget = Session.ResolveJumpTarget(RoleDiag);
				AddCheck(RoleTarget.bResolved && RoleTarget.FocusKind == FName(TEXT("Role"))
					&& RoleTarget.GraphKind == FName(TEXT("ModuleGraph"))
					&& RoleTarget.NodeId == FirstWheelId,
					TEXT("T153 模块角色跳转目标错误"));

				CirrovaAuthoring::FCirrovaAuthoringDiagnostic SourceChannelDiag;
				SourceChannelDiag.ChannelName = FName(TEXT("Steering"));
				const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget SourceChannelTarget =
					Session.ResolveJumpTarget(SourceChannelDiag);
				AddCheck(SourceChannelTarget.bResolved
					&& SourceChannelTarget.FocusKind == FName(TEXT("Channel"))
					&& SourceChannelTarget.GraphKind == FName(TEXT("ModuleGraph"))
					&& SourceChannelTarget.ChannelName == FName(TEXT("Steering")),
					TEXT("T153 模块图源通道跳转目标错误"));

				CirrovaAuthoring::FCirrovaAuthoringDiagnostic ContractChannelDiag;
				ContractChannelDiag.ChannelName = FName(TEXT("Handbrake"));
				const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget ContractChannelTarget =
					Session.ResolveJumpTarget(ContractChannelDiag);
				AddCheck(ContractChannelTarget.bResolved
					&& ContractChannelTarget.FocusKind == FName(TEXT("Channel"))
					&& ContractChannelTarget.GraphKind == FName(TEXT("InputContract"))
					&& ContractChannelTarget.ChannelName == FName(TEXT("Handbrake")),
					TEXT("T153 输入契约通道跳转目标错误"));
			}

			Complete(TEXT("T153 资产编辑、模块角色与输入契约编辑以及跳转目标通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateAuthoringScenario(const FString& Name)
{
	if (Name == TEXT("T140")) { return MakeUnique<FT140AuthoringTypesScenario>(); }
	if (Name == TEXT("T141")) { return MakeUnique<FT141GraphEditingScenario>(); }
	if (Name == TEXT("T143")) { return MakeUnique<FT143PreCookScenario>(); }
	if (Name == TEXT("T144")) { return MakeUnique<FT144PersistenceScenario>(); }
	if (Name == TEXT("T153")) { return MakeUnique<FT153AssetEditingScenario>(); }
	return nullptr;
}
