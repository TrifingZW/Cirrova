#include "CirrovaTestScenarios.h"

#include "CirrovaAuthoring.h"
#include "CirrovaAuthoringSessionBlueprint.h"
#include "CirrovaControlGraph.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaRoleContract.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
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

	bool HasItem(const CirrovaAuthoring::FCirrovaLegacyImportPreview& Preview, const TCHAR* Category, const TCHAR* Status = nullptr)
	{
		for (const CirrovaAuthoring::FCirrovaLegacyImportItem& Item : Preview.Items)
		{
			if (Item.Category != Category) { continue; }
			if (Status && Item.Status != Status) { continue; }
			return true;
		}
		return false;
	}

	bool HasDiffEntry(const CirrovaAuthoring::FCirrovaLegacyImportPreview& Preview, const TCHAR* Path, const TCHAR* Change = nullptr)
	{
		for (const CirrovaAuthoring::FCirrovaDefinitionDiffEntry& Entry : Preview.Diff)
		{
			if (Entry.Path != Path) { continue; }
			if (Change && Entry.Change != Change) { continue; }
			return true;
		}
		return false;
	}

	FCirrovaModuleGraphDocument MakeThrusterDocument(
		const int64 AssemblyId,
		const TCHAR* SourceChannel,
		const int64 ModuleId,
		const float ThrustN
	)
	{
		FCirrovaModuleGraphDocument Doc;
		Doc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
		Doc.AssemblyId = AssemblyId;
		FCirrovaGraphSource& Source = Doc.Sources.AddDefaulted_GetRef();
		Source.StableId = 1;
		Source.Channel = FName(SourceChannel);
		FCirrovaGraphModule& Module = Doc.Modules.AddDefaulted_GetRef();
		Module.StableId = ModuleId;
		Module.TypeId = FName(TEXT("Thruster"));
		Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
		Module.Parameters.Add(FName(TEXT("ThrustN")), ThrustN);
		FCirrovaGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
		Edge.StableId = 1;
		Edge.Source.NodeId = 1;
		Edge.Source.Port = CirrovaModuleGraph::SourcePort;
		Edge.Target.NodeId = ModuleId;
		Edge.Target.Port = FName(TEXT("Trigger"));
		return Doc;
	}

	FCirrovaControlGraphDocument MakeSimpleControlDocument(const TCHAR* ChannelA, const TCHAR* ChannelB = nullptr)
	{
		FCirrovaControlGraphDocument Doc;
		Doc.SchemaVersion = CirrovaControlGraph::SchemaVersion;
		FCirrovaControlGraphNode& Constant = Doc.Nodes.AddDefaulted_GetRef();
		Constant.StableId = 1;
		Constant.Type = CirrovaControlGraph::TypeConstant;
		Constant.Operation = FName(TEXT("Value"));
		Constant.Parameters.Add(FName(TEXT("Value")), 1.0f);
		FCirrovaControlGraphNode& OutputA = Doc.Nodes.AddDefaulted_GetRef();
		OutputA.StableId = 2;
		OutputA.Type = CirrovaControlGraph::TypeOutput;
		OutputA.Operation = FName(TEXT("Channel"));
		OutputA.Channel = FName(ChannelA);
		FCirrovaControlGraphEdge& EdgeA = Doc.Edges.AddDefaulted_GetRef();
		EdgeA.StableId = 1;
		EdgeA.SourceNode = 1;
		EdgeA.SourcePort = CirrovaControlGraph::PortOut;
		EdgeA.TargetNode = 2;
		EdgeA.TargetPort = CirrovaControlGraph::PortA;
		if (ChannelB)
		{
			FCirrovaControlGraphNode& OutputB = Doc.Nodes.AddDefaulted_GetRef();
			OutputB.StableId = 3;
			OutputB.Type = CirrovaControlGraph::TypeOutput;
			OutputB.Operation = FName(TEXT("Channel"));
			OutputB.Channel = FName(ChannelB);
			FCirrovaControlGraphEdge& EdgeB = Doc.Edges.AddDefaulted_GetRef();
			EdgeB.StableId = 2;
			EdgeB.SourceNode = 1;
			EdgeB.SourcePort = CirrovaControlGraph::PortOut;
			EdgeB.TargetNode = 3;
			EdgeB.TargetPort = CirrovaControlGraph::PortA;
		}
		return Doc;
	}

	void FillValidDefinitionBase(CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot)
	{
		Snapshot.SchemaVersion = 1;
		Snapshot.ContractFamily = FName(TEXT("Cirrova.Default"));
		Snapshot.ContractVersion = 1;
		Snapshot.Preset = ECirrovaVehiclePreset::Wheeled;
		Snapshot.DriveLayout = ECirrovaDriveLayout::AWD;
		Snapshot.RoleDeclarations.Reset();
		FCirrovaRoleDeclaration& LeftRole = Snapshot.RoleDeclarations.AddDefaulted_GetRef();
		LeftRole.RoleName = FName(TEXT("FrontLeft"));
		LeftRole.Type = ECirrovaRoleType::Wheel;
		FCirrovaRoleDeclaration& RightRole = Snapshot.RoleDeclarations.AddDefaulted_GetRef();
		RightRole.RoleName = FName(TEXT("FrontRight"));
		RightRole.Type = ECirrovaRoleType::Wheel;
		Snapshot.RoleProviderBindings.Reset();
		FCirrovaRoleProviderBinding& LeftBinding = Snapshot.RoleProviderBindings.AddDefaulted_GetRef();
		LeftBinding.RoleName = FName(TEXT("FrontLeft"));
		LeftBinding.ProviderKind = ECirrovaRoleProviderKind::Wheel;
		LeftBinding.StableId = 10;
		FCirrovaRoleProviderBinding& RightBinding = Snapshot.RoleProviderBindings.AddDefaulted_GetRef();
		RightBinding.RoleName = FName(TEXT("FrontRight"));
		RightBinding.ProviderKind = ECirrovaRoleProviderKind::Wheel;
		RightBinding.StableId = 11;
		Snapshot.WheelConfigs.Reset();
		FCirrovaWheelConfig& WheelA = Snapshot.WheelConfigs.AddDefaulted_GetRef();
		WheelA.StableId = 10;
		WheelA.MountLocation = FVector(150.0f, -80.0f, 0.0f);
		WheelA.Radius = 35.0f;
		WheelA.bSteerable = true;
		FCirrovaWheelConfig& WheelB = Snapshot.WheelConfigs.AddDefaulted_GetRef();
		WheelB.StableId = 11;
		WheelB.MountLocation = FVector(150.0f, 80.0f, 0.0f);
		WheelB.Radius = 35.0f;
		WheelB.bSteerable = true;
		Snapshot.Axles.Reset();
	}

	void BuildValidLegacyComponent(
		UCirrovaVehicleComponent* Legacy,
		const bool bIncludeInvalidModuleParameter,
		const bool bIncludeControlGraph
	)
	{
		Legacy->WheelConfigs.Reset();
		FCirrovaWheelConfig& WheelA = Legacy->WheelConfigs.AddDefaulted_GetRef();
		WheelA.StableId = 10;
		WheelA.MountLocation = FVector(150.0f, -80.0f, 0.0f);
		WheelA.Radius = 35.0f;
		WheelA.bSteerable = true;
		FCirrovaWheelConfig& WheelB = Legacy->WheelConfigs.AddDefaulted_GetRef();
		WheelB.StableId = 11;
		WheelB.MountLocation = FVector(150.0f, 80.0f, 0.0f);
		WheelB.Radius = 35.0f;
		WheelB.bSteerable = true;
		Legacy->Axles.Reset();
		Legacy->DriveLayout = ECirrovaDriveLayout::AWD;
		Legacy->RoleDeclarations.Reset();
		FCirrovaRoleDeclaration& LeftRole = Legacy->RoleDeclarations.AddDefaulted_GetRef();
		LeftRole.RoleName = FName(TEXT("FrontLeft"));
		LeftRole.Type = ECirrovaRoleType::Wheel;
		FCirrovaRoleDeclaration& RightRole = Legacy->RoleDeclarations.AddDefaulted_GetRef();
		RightRole.RoleName = FName(TEXT("FrontRight"));
		RightRole.Type = ECirrovaRoleType::Wheel;
		Legacy->RoleProviderBindings.Reset();
		FCirrovaRoleProviderBinding& LeftBinding = Legacy->RoleProviderBindings.AddDefaulted_GetRef();
		LeftBinding.RoleName = FName(TEXT("FrontLeft"));
		LeftBinding.ProviderKind = ECirrovaRoleProviderKind::Wheel;
		LeftBinding.StableId = 10;
		FCirrovaRoleProviderBinding& RightBinding = Legacy->RoleProviderBindings.AddDefaulted_GetRef();
		RightBinding.RoleName = FName(TEXT("FrontRight"));
		RightBinding.ProviderKind = ECirrovaRoleProviderKind::Wheel;
		RightBinding.StableId = 11;

		Legacy->Modules.Reset();
		FCirrovaModuleConfig& ModuleA = Legacy->Modules.AddDefaulted_GetRef();
		ModuleA.TypeId = FName(TEXT("Thruster"));
		ModuleA.StableId = 20;
		ModuleA.TriggerChannel = FName(TEXT("ThrustChannel"));
		ModuleA.Parameters.Add(FName(TEXT("ThrustN")), bIncludeInvalidModuleParameter ? -10.0f : 250.0f);
		if (!bIncludeInvalidModuleParameter)
		{
			FCirrovaModuleConfig& ModuleB = Legacy->Modules.AddDefaulted_GetRef();
			ModuleB.TypeId = FName(TEXT("Thruster"));
			ModuleB.StableId = 23;
			ModuleB.TriggerChannel = FName(TEXT("ThrustChannel"));
			ModuleB.Parameters.Add(FName(TEXT("ThrustN")), 50.0f);
		}
		FCirrovaModuleConfig& MissingModule = Legacy->Modules.AddDefaulted_GetRef();
		MissingModule.TypeId = FName(TEXT("MissingModule"));
		MissingModule.StableId = 21;
		MissingModule.TriggerChannel = FName(TEXT("GhostChannel"));

		Legacy->VisualBindings.Reset();
		FCirrovaVisualBinding& VisualA = Legacy->VisualBindings.AddDefaulted_GetRef();
		VisualA.TargetKey = FName(TEXT("Wheel.10"));
		VisualA.BoneName = FName(TEXT("WheelFL_Bone"));
		VisualA.CollisionMode = ECirrovaBindingCollisionMode::Suppress;
		VisualA.SuppressedCollisionMode = ECollisionEnabled::QueryOnly;
		FCirrovaVisualBinding& VisualB = Legacy->VisualBindings.AddDefaulted_GetRef();
		VisualB.TargetKey = FName(TEXT("Module.20"));
		VisualB.CollisionMode = ECirrovaBindingCollisionMode::Auto;
		FCirrovaVisualBinding& VisualUnmatched = Legacy->VisualBindings.AddDefaulted_GetRef();
		VisualUnmatched.TargetKey = FName(TEXT("Wheel.999"));
		VisualUnmatched.BoneName = FName(TEXT("GhostBone"));
		VisualUnmatched.CollisionMode = ECirrovaBindingCollisionMode::None;
		FCirrovaVisualBinding& VisualBad = Legacy->VisualBindings.AddDefaulted_GetRef();
		VisualBad.TargetKey = FName(TEXT("BadKey"));
		VisualBad.bEnabled = false;
		VisualBad.CollisionMode = ECirrovaBindingCollisionMode::None;

		if (bIncludeControlGraph)
		{
			FString Error;
			const FCirrovaControlGraphDocument ControlDoc = MakeSimpleControlDocument(TEXT("ThrustChannel"), TEXT("UnusedChannel"));
			Legacy->TrySetControlGraph(ControlDoc, Error);
		}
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
			const TArray<FName> HostAnchors = CirrovaAuthoring::GetStandardHostAnchors();
			AddCheck(HostAnchors.Contains(FName(TEXT("Pto1"))) && HostAnchors.Contains(FName(TEXT("Pto3"))),
				TEXT("T140 standard host anchors incomplete"));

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
			AddCheck(Catalog.FindEntry(FName(TEXT("ControlChannel")), CirrovaInput::Throttle()) != nullptr,
				TEXT("T140 control channel type info missing"));
			AddCheck(Catalog.FindEntry(FName(TEXT("Observation")), FName(TEXT("RotationalOmega"))) != nullptr
				&& Catalog.FindEntry(FName(TEXT("Observation")), FName(TEXT("RotationalOmega")))->Unit == TEXT("rad/s"),
				TEXT("T140 observation type info missing/unit mismatch"));
			AddCheck(Catalog.FindEntry(FName(TEXT("GameplayCapability")), FName(TEXT("ProjectCall"))) != nullptr,
				TEXT("T140 gameplay association type info missing"));
			AddCheck(Catalog.FindEntry(FName(TEXT("GameplayLink")), FName(TEXT("Subscription.ModuleOutput"))) != nullptr,
				TEXT("T140 gameplay link type info missing"));
			AddCheck(Catalog.FindEntry(FName(TEXT("ControlGraphType")), CirrovaControlGraph::TypeOutput) != nullptr,
				TEXT("T140 control graph type info missing"));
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
				CirrovaAuthoring::ValidateModuleGraphForHost(ValidDoc, HostAnchors);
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
					CirrovaAuthoring::ValidateModuleGraphForHost(UnknownDoc, HostAnchors);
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
					CirrovaAuthoring::ValidateModuleGraphForHost(ConflictDoc, HostAnchors);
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
					CirrovaAuthoring::ValidateModuleGraphForHost(ParamDoc, HostAnchors);
				AddCheck(!ValidationResult.bValid && HasDiagnosticCode(ValidationResult.Diagnostics, FName(TEXT("Graph.ParameterInvalid"))),
					TEXT("T140 invalid parameter diagnostic missing"));
			}

			// 宿主缺失锚点 -> Host.AnchorMissing（编辑器与编译共用锚点/编译校验）。
			{
				FCirrovaModuleGraphDocument AnchorDoc;
				AnchorDoc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
				AnchorDoc.AssemblyId = 14003;
				FCirrovaGraphAnchor& Anchor = AnchorDoc.Anchors.AddDefaulted_GetRef();
				Anchor.StableId = 102;
				Anchor.Anchor = FName(TEXT("Pto9"));
				FCirrovaGraphModule& Module = AnchorDoc.Modules.AddDefaulted_GetRef();
				Module.StableId = 20;
				Module.TypeId = FName(TEXT("Propeller"));
				Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
				FCirrovaGraphEdge& Edge = AnchorDoc.Edges.AddDefaulted_GetRef();
				Edge.StableId = 1;
				Edge.Source.NodeId = 102;
				Edge.Source.Port = CirrovaModuleGraph::ShaftPort;
				Edge.Target.NodeId = 20;
				Edge.Target.Port = FName(TEXT("Shaft"));
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult ValidationResult =
					CirrovaAuthoring::ValidateModuleGraphForHost(AnchorDoc, HostAnchors);
				AddCheck(!ValidationResult.bValid && HasDiagnosticCode(ValidationResult.Diagnostics, FName(TEXT("Host.AnchorMissing"))),
					TEXT("T140 missing host anchor diagnostic missing"));
				const CirrovaAuthoring::FCirrovaAuthoringDiagnostic* Diagnostic =
					FindDiagnostic(ValidationResult.Diagnostics, FName(TEXT("Host.AnchorMissing")));
				AddCheck(Diagnostic && Diagnostic->NodeId == 102
					&& Diagnostic->Message.Contains(TEXT("Pto9")), TEXT("T140 missing anchor diagnostic mismatch"));
			}

			// 模式冲突：Propeller 同时连接 Trigger 与 Shaft 无合法模式 -> 编译预览失败并给文本原因。
			{
				FCirrovaModuleGraphDocument ModeDoc;
				ModeDoc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
				ModeDoc.AssemblyId = 14004;
				FCirrovaGraphSource& Source = ModeDoc.Sources.AddDefaulted_GetRef();
				Source.StableId = 1;
				Source.Channel = FName(TEXT("T140Mode"));
				FCirrovaGraphAnchor& Anchor = ModeDoc.Anchors.AddDefaulted_GetRef();
				Anchor.StableId = 2;
				Anchor.Anchor = FName(TEXT("Pto1"));
				FCirrovaGraphModule& Module = ModeDoc.Modules.AddDefaulted_GetRef();
				Module.StableId = 30;
				Module.TypeId = FName(TEXT("Propeller"));
				Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
				FCirrovaGraphEdge& TriggerEdge = ModeDoc.Edges.AddDefaulted_GetRef();
				TriggerEdge.StableId = 1;
				TriggerEdge.Source.NodeId = 1;
				TriggerEdge.Source.Port = CirrovaModuleGraph::SourcePort;
				TriggerEdge.Target.NodeId = 30;
				TriggerEdge.Target.Port = FName(TEXT("Trigger"));
				FCirrovaGraphEdge& ShaftEdge = ModeDoc.Edges.AddDefaulted_GetRef();
				ShaftEdge.StableId = 2;
				ShaftEdge.Source.NodeId = 2;
				ShaftEdge.Source.Port = CirrovaModuleGraph::ShaftPort;
				ShaftEdge.Target.NodeId = 30;
				ShaftEdge.Target.Port = FName(TEXT("Shaft"));
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult ValidationResult =
					CirrovaAuthoring::ValidateModuleGraphForHost(ModeDoc, HostAnchors);
				AddCheck(!ValidationResult.bValid && HasDiagnosticCode(ValidationResult.Diagnostics, FName(TEXT("Compile.Failed")))
					&& !ValidationResult.RuntimeCompileError.IsEmpty(),
					TEXT("T140 mode conflict compile diagnostic missing: ") + ValidationResult.Describe());
			}

			// 连接建议：可用目标给出有效建议；不兼容目标给出文本冲突（方向/类型域/必需/冲突原因）。
			{
				FCirrovaModuleGraphDocument SuggestDoc;
				SuggestDoc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
				SuggestDoc.AssemblyId = 14005;
				FCirrovaGraphSource& Source = SuggestDoc.Sources.AddDefaulted_GetRef();
				Source.StableId = 1;
				Source.Channel = FName(TEXT("T140Suggest"));
				FCirrovaGraphModule& Module = SuggestDoc.Modules.AddDefaulted_GetRef();
				Module.StableId = 20;
				Module.TypeId = FName(TEXT("Propeller"));
				Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
				const TArray<CirrovaAuthoring::FCirrovaConnectionSuggestion> Suggestions =
					CirrovaAuthoring::SuggestModuleConnections(SuggestDoc, 1, CirrovaModuleGraph::SourcePort, HostAnchors);
				const CirrovaAuthoring::FCirrovaConnectionSuggestion* TriggerSuggestion = nullptr;
				const CirrovaAuthoring::FCirrovaConnectionSuggestion* ShaftSuggestion = nullptr;
				for (const CirrovaAuthoring::FCirrovaConnectionSuggestion& Suggestion : Suggestions)
				{
					if (Suggestion.TargetNodeId != 20) { continue; }
					if (Suggestion.TargetPort == FName(TEXT("Trigger"))) { TriggerSuggestion = &Suggestion; }
					if (Suggestion.TargetPort == FName(TEXT("Shaft"))) { ShaftSuggestion = &Suggestion; }
				}
				AddCheck(TriggerSuggestion && TriggerSuggestion->bValid
					&& TriggerSuggestion->SummaryText.Contains(TEXT("方向"))
					&& TriggerSuggestion->SummaryText.Contains(TEXT("类型域"))
					&& TriggerSuggestion->SummaryText.Contains(TEXT("单位"))
					&& TriggerSuggestion->SummaryText.Contains(TEXT("必需")),
					TEXT("T140 valid connection suggestion missing/mislabeled"));
				AddCheck(ShaftSuggestion && !ShaftSuggestion->bValid
					&& ShaftSuggestion->SummaryText.Contains(TEXT("冲突"))
					&& ShaftSuggestion->SummaryText.Contains(TEXT("Rotational1D"))
					&& !ShaftSuggestion->Diagnostics.IsEmpty(),
					TEXT("T140 incompatible connection suggestion lacks conflict text"));
				if (TriggerSuggestion)
				{
					FCirrovaModuleGraphDocument AcceptedDoc = SuggestDoc;
					FCirrovaGraphEdge& Edge = AcceptedDoc.Edges.AddDefaulted_GetRef();
					Edge.StableId = TriggerSuggestion->ProposedEdgeId;
					Edge.Source.NodeId = 1;
					Edge.Source.Port = CirrovaModuleGraph::SourcePort;
					Edge.Target.NodeId = 20;
					Edge.Target.Port = FName(TEXT("Trigger"));
					const CirrovaAuthoring::FCirrovaModuleGraphValidationResult Validation =
						CirrovaAuthoring::ValidateModuleGraphForHost(AcceptedDoc, HostAnchors);
					AddCheck(Validation.bValid, TEXT("T140 accepted suggestion failed shared runtime validation"));
				}
			}

			Complete(TEXT("T140 module library, port/type text catalog and shared connection validation verified"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T141 Graph Editing Session, Undo/Redo, Reconnect, Copy/Paste, Role Rename and Jump

	class FT141GraphEditingScenario final : public FCirrovaTestScenario
	{
	public:
		FT141GraphEditingScenario() : FCirrovaTestScenario(TEXT("T141"), 10.0f) {}

	private:
		static CirrovaAuthoring::FCirrovaAuthoringSession MakeSession()
		{
			CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot;
			FillValidDefinitionBase(Snapshot);
			Snapshot.bUseModuleGraph = true;
			Snapshot.ModuleGraph.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
			Snapshot.ModuleGraph.AssemblyId = 14101;
			Snapshot.ModuleGraph = FCirrovaModuleGraphDocument();
			Snapshot.ModuleGraph.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
			Snapshot.ModuleGraph.AssemblyId = 14101;
			CirrovaAuthoring::FCirrovaAuthoringSession Session;
			Session.InitializeFromSnapshot(Snapshot);
			Session.SetHostAnchors(CirrovaAuthoring::GetStandardHostAnchors());
			return Session;
		}

		void OnBegin(FCirrovaTestHarness&) override
		{
			// 1) 创建控制源/模块/边 + 共享校验 + 撤销重做 + 非破坏性失败。
			{
				CirrovaAuthoring::FCirrovaAuthoringSession Session = MakeSession();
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

				// 同时连接 Trigger 与 Shaft 对 Propeller 是模式冲突：由共享校验拒绝，不改变状态。
				AddCheck(Session.CreateAnchor(FName(TEXT("Pto1"))), TEXT("T141 CreateAnchor failed"));
				const int64 AnchorId = Session.GetSnapshot().ModuleGraph.Anchors[0].StableId;
				const bool bConflictRejected = Session.CreateEdge(
					AnchorId, CirrovaModuleGraph::ShaftPort, ModuleId, FName(TEXT("Shaft")));
				AddCheck(!bConflictRejected, TEXT("T141 mode-conflicting edge was accepted"));
				AddCheck(Session.GetSnapshot().ModuleGraph.Edges.Num() == EdgesAfterCreate,
					TEXT("T141 rejected edge mutated graph"));
				const CirrovaAuthoring::FCirrovaAuthoringDiagnostic* ConflictDiag =
					FindDiagnostic(Session.GetLastDiagnostics(), FName(TEXT("Compile.Failed")));
				AddCheck(ConflictDiag && !ConflictDiag->Message.IsEmpty(),
					TEXT("T141 rejected edge did not report shared compile diagnostic"));

				// 诊断跳转：节点/边/角色/通道定位。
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

				// 端口重连：把控制源边改为锚点轴边（Propeller 切换为 ShaftDrive 模式）。
				AddCheck(Session.ReconnectEdge(EdgeId, AnchorId, CirrovaModuleGraph::ShaftPort, ModuleId, FName(TEXT("Shaft"))),
					TEXT("T141 ReconnectEdge to anchor shaft failed: ")
						+ CirrovaAuthoring::Diagnostics::JoinText(Session.GetLastDiagnostics()));
				const FCirrovaGraphEdge* Reconnected = Session.GetSnapshot().ModuleGraph.Edges.FindByPredicate(
					[EdgeId](const FCirrovaGraphEdge& Edge) { return Edge.StableId == EdgeId; });
				AddCheck(Reconnected && Reconnected->Source.NodeId == AnchorId
					&& Reconnected->Source.Port == CirrovaModuleGraph::ShaftPort
					&& Reconnected->Target.Port == FName(TEXT("Shaft"))
					&& Session.ValidateGraph().bValid,
					TEXT("T141 reconnect state/validation mismatch"));
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult Validated = Session.ValidateGraph();
				AddCheck(Validated.ResolvedModes.Num() == 1 && Validated.ResolvedModes[0].ModeId != 0,
					TEXT("T141 reconnected graph mode not resolved"));
				const FString Inspection = CirrovaAuthoring::BuildInspectionText(
					Session.GetSnapshot(), Session.GetHostAnchors(), 7, { TEXT("VisualBinding[0]:Wheel.10") });
				AddCheck(Inspection.Contains(TEXT("采用修订：7"))
					&& Inspection.Contains(TEXT("执行模式"))
					&& Inspection.Contains(TEXT("字段可用性"))
					&& Inspection.Contains(TEXT("提供者 Wheel.10 -> 角色 FrontLeft"))
					&& Inspection.Contains(TEXT("SteerAngle")),
					TEXT("T141 inspection text missing adopted revision/mode/role/field availability: ") + Inspection);
				AddCheck(Session.Undo(), TEXT("T141 Undo reconnect failed"));
				const FCirrovaGraphEdge* Undone = Session.GetSnapshot().ModuleGraph.Edges.FindByPredicate(
					[EdgeId](const FCirrovaGraphEdge& Edge) { return Edge.StableId == EdgeId; });
				AddCheck(Undone && Undone->Source.NodeId == SourceId && Undone->Target.Port == FName(TEXT("Trigger")),
					TEXT("T141 Undo reconnect did not restore edge"));
				AddCheck(Session.Redo(), TEXT("T141 Redo reconnect failed"));
				const FCirrovaGraphEdge* Redone = Session.GetSnapshot().ModuleGraph.Edges.FindByPredicate(
					[EdgeId](const FCirrovaGraphEdge& Edge) { return Edge.StableId == EdgeId; });
				AddCheck(Redone && Redone->Source.NodeId == AnchorId, TEXT("T141 Redo reconnect mismatch"));

				// 创建与删除节点/边、级联删除与撤销。
				AddCheck(Session.CreateModule(FName(TEXT("Thruster"))), TEXT("T141 create second module failed"));
				const int64 SecondModuleId = Session.GetSnapshot().ModuleGraph.Modules.Last().StableId;
				AddCheck(Session.DeleteNode(SecondModuleId), TEXT("T141 DeleteNode failed"));
				AddCheck(Session.GetSnapshot().ModuleGraph.Modules.Num() == 1, TEXT("T141 DeleteNode did not remove module"));
				AddCheck(Session.Undo(), TEXT("T141 Undo delete failed"));
				AddCheck(Session.GetSnapshot().ModuleGraph.Modules.Num() == 2, TEXT("T141 Undo delete did not restore module"));
				AddCheck(Session.DeleteEdge(EdgeId), TEXT("T141 DeleteEdge failed"));
				AddCheck(Session.GetSnapshot().ModuleGraph.Edges.IsEmpty(), TEXT("T141 DeleteEdge did not remove edge"));
				AddCheck(Session.Undo() && Session.GetSnapshot().ModuleGraph.Edges.Num() == 1,
					TEXT("T141 Undo delete edge failed"));
			}

			// 2) 复制粘贴（含内部边）与撤销重做。
			{
				CirrovaAuthoring::FCirrovaAuthoringSession Session = MakeSession();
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

			// 3) 角色重命名 + 提供者→角色→消费者/字段可用性 + 跳转。
			{
				CirrovaAuthoring::FCirrovaAuthoringSession Session = MakeSession();
				AddCheck(Session.RenameRole(FName(TEXT("FrontLeft")), FName(TEXT("FrontLeftRenamed"))),
					TEXT("T141 RenameRole failed"));
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot Renamed = Session.GetSnapshot();
				AddCheck(Renamed.RoleDeclarations[0].RoleName == FName(TEXT("FrontLeftRenamed"))
					&& Renamed.RoleProviderBindings[0].RoleName == FName(TEXT("FrontLeftRenamed")),
					TEXT("T141 RenameRole did not update declarations/bindings"));
				AddCheck(!Session.RenameRole(FName(TEXT("FrontLeftRenamed")), FName(TEXT("FrontRight"))),
					TEXT("T141 RenameRole duplicate should fail"));
				AddCheck(Session.Undo() && Session.GetSnapshot().RoleDeclarations[0].RoleName == FName(TEXT("FrontLeft")),
					TEXT("T141 RenameRole undo failed"));
				AddCheck(Session.Redo() && Session.GetSnapshot().RoleDeclarations[0].RoleName == FName(TEXT("FrontLeftRenamed")),
					TEXT("T141 RenameRole redo failed"));
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic RoleDiag;
				RoleDiag.RoleName = FName(TEXT("FrontLeftRenamed"));
				const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget RoleTarget = Session.ResolveJumpTarget(RoleDiag);
				AddCheck(RoleTarget.bResolved && RoleTarget.FocusKind == FName(TEXT("Role")),
					TEXT("T141 diagnostic jump to role failed"));

				const TArray<CirrovaAuthoring::FCirrovaRoleLinkInfo> Links = CirrovaAuthoring::BuildRoleLinks(
					Renamed.RoleDeclarations,
					Renamed.RoleProviderBindings,
					{ TEXT("Wheel.10") },
					{ TEXT("VisualBinding[0]:Wheel.10") },
					1);
				AddCheck(Links.Num() == 1 && Links[0].bProviderResolved && Links[0].bRoleDeclared
					&& Links[0].RoleName == FName(TEXT("FrontLeftRenamed"))
					&& Links[0].FieldAvailability.Contains(TEXT("字段可用"))
					&& Links[0].Describe().Contains(TEXT("Wheel.10"))
					&& Links[0].Describe().Contains(TEXT("FrontLeftRenamed"))
					&& Links[0].Describe().Contains(TEXT("VisualBinding[0]:Wheel.10")),
					TEXT("T141 provider->role->consumer link missing field availability"));
				const TArray<CirrovaAuthoring::FCirrovaRoleLinkInfo> UnboundLinks = CirrovaAuthoring::BuildRoleLinks(
					Renamed.RoleDeclarations,
					Renamed.RoleProviderBindings,
					{ TEXT("Wheel.999") },
					{ TEXT("VisualBinding[1]:Wheel.999") },
					1);
				AddCheck(UnboundLinks.Num() == 1 && !UnboundLinks[0].bProviderResolved
					&& UnboundLinks[0].FieldAvailability.Contains(TEXT("字段不可用")),
					TEXT("T141 unresolved provider should report unavailable fields"));
			}

			// 4) 蓝图可调用会话包装：全部编辑操作、检查文本、连接建议、诊断跳转与规范 JSON 往返。
			{
				UCirrovaVehicleDefinition* Definition = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
				CirrovaAuthoring::ApplySnapshotToDefinition(MakeSession().GetSnapshot(), Definition);
				UCirrovaAuthoringSessionObject* BlueprintSession =
					NewObject<UCirrovaAuthoringSessionObject>(GetTransientPackage());
				BlueprintSession->InitializeFromDefinition(Definition);
				FString Diagnostics;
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
				AddCheck(BlueprintSession->CreateAnchor(FName(TEXT("Pto1")), Diagnostics),
					TEXT("T141 Blueprint session CreateAnchor failed: ") + Diagnostics);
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
				AddCheck(BlueprintSession->RenameRole(FName(TEXT("FrontLeft")), FName(TEXT("BPFrontLeft")), Diagnostics),
					TEXT("T141 Blueprint session RenameRole failed: ") + Diagnostics);
				AddCheck(BlueprintSession->ReconnectEdge(1, 3, CirrovaModuleGraph::ShaftPort, 2, FName(TEXT("Shaft")), Diagnostics),
					TEXT("T141 Blueprint session ReconnectEdge failed: ") + Diagnostics);
				AddCheck(BlueprintSession->Undo(), TEXT("T141 Blueprint session Undo reconnect failed"));
				AddCheck(BlueprintSession->CreateEdge(1, CirrovaModuleGraph::SourcePort, 2, FName(TEXT("Trigger")), Diagnostics) == false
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

			Complete(TEXT("T141 graph edit session operations, shared validation, undo/redo, clipboard, role rename, jump and Blueprint session wrapper verified"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T142 Legacy Read-Only Import Preview, Diff Report and Explicit Save

	class FT142LegacyImportScenario final : public FCirrovaTestScenario
	{
	public:
		FT142LegacyImportScenario() : FCirrovaTestScenario(TEXT("T142"), 15.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			TStrongObjectPtr<UCirrovaVehicleComponent> Legacy(NewObject<UCirrovaVehicleComponent>(GetTransientPackage()));
			BuildValidLegacyComponent(Legacy.Get(), false, true);

			// 记录导入前状态，验证预览只读。
			const int32 BeforeWheels = Legacy->WheelConfigs.Num();
			const int32 BeforeRoles = Legacy->RoleDeclarations.Num();
			const int32 BeforeProviders = Legacy->RoleProviderBindings.Num();
			const int32 BeforeModules = Legacy->Modules.Num();
			const int32 BeforeVisuals = Legacy->VisualBindings.Num();
			const FString BeforeWheel0Stable = FString::FromInt(Legacy->WheelConfigs[0].StableId);
			const FString BeforeModule0Type = Legacy->Modules[0].TypeId.ToString();
			const FString BeforeVisual0Key = Legacy->VisualBindings[0].TargetKey.ToString();
			FString BeforeControlJson;
			FString ControlJsonError;
			AddCheck(Legacy->TrySaveControlGraphJson(BeforeControlJson, ControlJsonError),
				TEXT("T142 fixture control graph not accepted: ") + ControlJsonError);

			const FString OutputDir = FPaths::Combine(
				FPaths::ProjectSavedDir(),
				TEXT("CirrovaTests"),
				FString::Printf(TEXT("ImportPreview_%s"), *FGuid::NewGuid().ToString(EGuidFormats::Short)));
			const FString ExpectedCandidate = FPaths::Combine(OutputDir, TEXT("candidate.txt"));
			const FString ExpectedReport = FPaths::Combine(OutputDir, TEXT("report.txt"));

			const CirrovaAuthoring::FCirrovaLegacyImportPreview Preview =
				CirrovaAuthoring::PreviewLegacyVehicleImport(Legacy.Get());
			AddCheck(!IFileManager::Get().FileExists(*ExpectedCandidate)
				&& !IFileManager::Get().FileExists(*ExpectedReport)
				&& !IFileManager::Get().DirectoryExists(*OutputDir),
				TEXT("T142 preview wrote files before explicit save"));

			AddCheck(Legacy->WheelConfigs.Num() == BeforeWheels
				&& Legacy->RoleDeclarations.Num() == BeforeRoles
				&& Legacy->RoleProviderBindings.Num() == BeforeProviders
				&& Legacy->Modules.Num() == BeforeModules
				&& Legacy->VisualBindings.Num() == BeforeVisuals
				&& Legacy->WheelConfigs[0].StableId == 10
				&& Legacy->Modules[0].TypeId == FName(TEXT("Thruster"))
				&& Legacy->VisualBindings[0].TargetKey == FName(TEXT("Wheel.10")),
				TEXT("T142 preview mutated legacy component fields"));
			FString AfterControlJson;
			FString AfterControlError;
			AddCheck(Legacy->TrySaveControlGraphJson(AfterControlJson, AfterControlError)
				&& AfterControlJson == BeforeControlJson,
				TEXT("T142 preview mutated legacy control graph"));

			const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Candidate = Preview.Candidate;
			AddCheck(Candidate.SchemaVersion == 1 && Candidate.WheelConfigs.Num() == 2
				&& Candidate.RoleDeclarations.Num() == 2 && Candidate.RoleProviderBindings.Num() == 2,
				TEXT("T142 candidate copied definition base fields mismatch"));
			AddCheck(Candidate.bUseModuleGraph && Candidate.ModuleGraph.Modules.Num() == 2
				&& Candidate.ModuleGraph.Sources.Num() == 1
				&& Candidate.ModuleGraph.Edges.Num() == 2,
				TEXT("T142 candidate module graph conversion mismatch"));
			AddCheck(Candidate.bUseControlGraph && Candidate.ControlGraph.Nodes.Num() == 3,
				TEXT("T142 candidate accepted control graph not converted"));
			AddCheck(Preview.bCandidateValid,
				TEXT("T142 expected valid candidate, diagnostics: ")
					+ CirrovaAuthoring::Diagnostics::JoinText(Preview.Diagnostics));

			// 转换报告：模块参数、未匹配模块类型、控制通道匹配/未匹配、旧视觉键、骨骼、碰撞策略、未匹配项。
			AddCheck(HasItem(Preview, TEXT("ModuleParameter"), TEXT("Valid")),
				TEXT("T142 module parameter report item missing"));
			AddCheck(HasItem(Preview, TEXT("Module"), TEXT("Unmatched"))
				&& HasDiagnosticCode(Preview.Diagnostics, FName(TEXT("Import.UnmatchedModuleType"))),
				TEXT("T142 unmatched module type not reported"));
			AddCheck(HasItem(Preview, TEXT("ControlChannel"), TEXT("MatchedControlGraph"))
				&& HasItem(Preview, TEXT("ControlChannel"), TEXT("UnmatchedControlGraph"))
				&& HasDiagnosticCode(Preview.Diagnostics, FName(TEXT("Import.ControlChannelUnmatched"))),
				TEXT("T142 control channel match/unmatched report missing"));
			AddCheck(HasItem(Preview, TEXT("VisualKey"), TEXT("MatchedWheel"))
				&& HasItem(Preview, TEXT("VisualKey"), TEXT("MatchedModule"))
				&& HasItem(Preview, TEXT("VisualKey"), TEXT("Unmatched"))
				&& HasDiagnosticCode(Preview.Diagnostics, FName(TEXT("Import.UnmatchedVisualKey"))),
				TEXT("T142 visual key match/unmatched report missing"));
			AddCheck(HasItem(Preview, TEXT("Bone"), TEXT("PreservedOnInstance"))
				&& HasItem(Preview, TEXT("CollisionPolicy"), TEXT("PreservedOnInstance")),
				TEXT("T142 bone/collision policy report items missing"));
			AddCheck(Preview.UnmatchedKeys.Contains(FName(TEXT("Wheel.999")))
				&& Preview.UnmatchedKeys.Contains(FName(TEXT("BadKey")))
				&& Preview.UnmatchedKeys.Contains(FName(TEXT("UnusedChannel"))),
				TEXT("T142 unmatched key list incomplete"));
			AddCheck(HasDiffEntry(Preview, TEXT("Modules"), TEXT("Converted"))
				&& HasDiffEntry(Preview, TEXT("ControlChannels"))
				&& HasDiffEntry(Preview, TEXT("VisualBindings"), TEXT("NotPersistedInDefinition"))
				&& HasDiffEntry(Preview, TEXT("BoneReferences"), TEXT("PreservedOnInstance"))
				&& HasDiffEntry(Preview, TEXT("CollisionPolicies"), TEXT("PreservedOnInstance"))
				&& HasDiffEntry(Preview, TEXT("Unmatched")),
				TEXT("T142 diff report entries missing"));

			const FString ReportText = Preview.BuildReportText();
			AddCheck(ReportText.Contains(TEXT("WheelFL_Bone")) && ReportText.Contains(TEXT("GhostBone"))
				&& ReportText.Contains(TEXT("Suppress")) && ReportText.Contains(TEXT("ThrustChannel"))
				&& ReportText.Contains(TEXT("Wheel.10")) && ReportText.Contains(TEXT("FrontLeft"))
				&& ReportText.Contains(TEXT("字段可用")) && ReportText.Contains(TEXT("SteerAngle"))
				&& ReportText.Contains(TEXT("度"))
				&& ReportText.Contains(TEXT("Unmatched")) && ReportText.Contains(TEXT("VisualBinding[0]")),
				TEXT("T142 report text missing conversion details/role links"));
			AddCheck(!Preview.RoleLinkLines.IsEmpty()
				&& Preview.RoleLinkLines[0].Contains(TEXT("提供者"))
				&& Preview.RoleLinkLines[0].Contains(TEXT("->"))
				&& Preview.RoleLinkLines[0].Contains(TEXT("字段")),
				TEXT("T142 role link lines missing provider->role->consumer/fields"));

			// 显式另存：只有调用 SaveLegacyImportExplicit 才写盘，且原组件仍不变。
			FString CandidatePath;
			FString ReportPath;
			FString SaveError;
			AddCheck(CirrovaAuthoring::SaveLegacyImportExplicit(Preview, OutputDir, CandidatePath, ReportPath, SaveError),
				TEXT("T142 explicit save failed: ") + SaveError);
			AddCheck(CandidatePath == ExpectedCandidate && ReportPath == ExpectedReport
				&& IFileManager::Get().FileExists(*CandidatePath)
				&& IFileManager::Get().FileExists(*ReportPath),
				TEXT("T142 explicit save did not create expected files"));
			FString CandidateFileText;
			FString ReportFileText;
			AddCheck(FFileHelper::LoadFileToString(CandidateFileText, *CandidatePath)
				&& FFileHelper::LoadFileToString(ReportFileText, *ReportPath),
				TEXT("T142 saved files unreadable"));
			AddCheck(CandidateFileText.Contains(TEXT("cirrova_snapshot_v1"))
				&& CandidateFileText.Contains(TEXT("module_graph_begin"))
				&& CandidateFileText.Contains(TEXT("Thruster"))
				&& CandidateFileText.Contains(TEXT("control_graph_begin")),
				TEXT("T142 candidate file content mismatch"));
			AddCheck(ReportFileText.Contains(TEXT("WheelFL_Bone"))
				&& ReportFileText.Contains(TEXT("Unmatched"))
				&& ReportFileText.Contains(TEXT("差异报告")),
				TEXT("T142 report file content mismatch"));
			AddCheck(Legacy->WheelConfigs.Num() == BeforeWheels
				&& Legacy->Modules.Num() == BeforeModules
				&& Legacy->VisualBindings.Num() == BeforeVisuals
				&& Legacy->WheelConfigs[0].StableId == 10
				&& Legacy->Modules[0].TypeId == FName(TEXT("Thruster"))
				&& Legacy->VisualBindings[0].TargetKey == FName(TEXT("Wheel.10")),
				TEXT("T142 explicit save mutated legacy component"));

			// 候选数据仅在显式应用时才写入目标定义对象。
			TStrongObjectPtr<UCirrovaVehicleDefinition> Applied(NewObject<UCirrovaVehicleDefinition>(GetTransientPackage()));
			AddCheck(Applied->WheelConfigs.IsEmpty() && Applied->RoleDeclarations.IsEmpty(),
				TEXT("T142 preview implicitly applied candidate to definition asset"));
			CirrovaAuthoring::ApplySnapshotToDefinition(Preview.Candidate, Applied.Get());
			AddCheck(Applied->WheelConfigs.Num() == 2 && Applied->RoleDeclarations.Num() == 2
				&& Applied->ModuleGraph.Modules.Num() == 2 && Applied->bUseModuleGraph
				&& Applied->bUseControlGraph,
				TEXT("T142 explicit candidate apply to definition failed"));

			// 非法模块参数检查：报告 Item Invalid 与 Error 诊断，候选无效。
			{
				TStrongObjectPtr<UCirrovaVehicleComponent> BadLegacy(NewObject<UCirrovaVehicleComponent>(GetTransientPackage()));
				BuildValidLegacyComponent(BadLegacy.Get(), true, false);
				const CirrovaAuthoring::FCirrovaLegacyImportPreview BadPreview =
					CirrovaAuthoring::PreviewLegacyVehicleImport(BadLegacy.Get());
				AddCheck(HasItem(BadPreview, TEXT("ModuleParameter"), TEXT("Invalid"))
					&& HasDiagnosticCode(BadPreview.Diagnostics, FName(TEXT("Import.ModuleParameterInvalid")))
					&& !BadPreview.bCandidateValid,
					TEXT("T142 invalid module parameter not reported as error"));
			}

			AddMetric(TEXT("t142_items"), Preview.Items.Num());
			AddMetric(TEXT("t142_diag_count"), Preview.Diagnostics.Num());
			AddMetric(TEXT("t142_unmatched_keys"), Preview.UnmatchedKeys.Num());
			Complete(TEXT("T142 legacy read-only preview, conversion/diff report and explicit save verified"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion

#pragma region T143 Pre-Cook Validation, Migration, Soft/Class Loading and Serialization Guard

	class FT143PreCookScenario final : public FCirrovaTestScenario
	{
	public:
		FT143PreCookScenario() : FCirrovaTestScenario(TEXT("T143"), 15.0f) {}

	private:
		static CirrovaAuthoring::FCirrovaAuthoringSnapshot MakeCookSnapshot()
		{
			CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot;
			FillValidDefinitionBase(Snapshot);
			Snapshot.bUseModuleGraph = true;
			Snapshot.ModuleGraph = MakeThrusterDocument(14301, TEXT("CookThrust"), 10, 100.0f);
			Snapshot.bUseControlGraph = true;
			Snapshot.ControlGraph = MakeSimpleControlDocument(TEXT("CookThrust"));
			return Snapshot;
		}

		void OnBegin(FCirrovaTestHarness&) override
		{
			CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot = MakeCookSnapshot();
			CirrovaAuthoring::FCirrovaPreCookInput GoodInput;
			GoodInput.Snapshot = Snapshot;
			GoodInput.AssetPath = TEXT("/Game/Test/EditorTestDefinition");
			GoodInput.BehaviorClassPaths.Add(TEXT("/Script/CoreUObject.Object"));
			GoodInput.SoftReferences.Add(FSoftObjectPath(TEXT("/Script/Cirrova.CirrovaVehicleComponent")));

			const CirrovaAuthoring::FCirrovaPreCookReport GoodReport = CirrovaAuthoring::ValidateSnapshotForCook(GoodInput);
			AddCheck(GoodReport.bPassed && !GoodReport.bMigrationRequired,
				TEXT("T143 valid snapshot failed pre-cook validation: ") + GoodReport.Describe());
			AddCheck(GoodReport.CanonicalHash != 0, TEXT("T143 canonical hash missing"));
			AddCheck(GoodReport.CheckedCategories.Contains(FName(TEXT("Version")))
				&& GoodReport.CheckedCategories.Contains(FName(TEXT("ModuleTypes")))
				&& GoodReport.CheckedCategories.Contains(FName(TEXT("ModuleGraph")))
				&& GoodReport.CheckedCategories.Contains(FName(TEXT("ControlGraph")))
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
					&& CanonicalText.Contains(TEXT("control_graph_begin"))
					&& CanonicalText.Contains(TEXT("Thruster")),
					TEXT("T143 canonical serialization content mismatch"));
				FCirrovaModuleGraphDocument RoundTripGraph;
				FString RoundTripError;
				FString ModuleJson;
				AddCheck(Copied.ModuleGraph.ToJson(ModuleJson, RoundTripError)
					&& FCirrovaModuleGraphDocument::FromJson(ModuleJson, RoundTripGraph, RoundTripError)
					&& RoundTripGraph.Modules.Num() == 1 && RoundTripGraph.Modules[0].TypeId == FName(TEXT("Thruster")),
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
				Bad.ModuleGraph.Modules[0].TypeId = FName(TEXT("MissingPluginModule"));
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

			// 版本迁移：旧 schema 提示并可通过显式迁移；不隐式修改原输入；不支持版本报错。
			{
				CirrovaAuthoring::FCirrovaAuthoringSnapshot Old = Snapshot;
				Old.SchemaVersion = 0;
				Old.ContractVersion = 0;
				Old.ModuleGraph.Modules[0].TypeVersion = 0;
				CirrovaAuthoring::FCirrovaPreCookInput Input = GoodInput;
				Input.Snapshot = Old;
				const CirrovaAuthoring::FCirrovaPreCookReport OldReport = CirrovaAuthoring::ValidateSnapshotForCook(Input);
				AddCheck(OldReport.bPassed && OldReport.bMigrationRequired
					&& HasDiagnosticCode(OldReport.Diagnostics, FName(TEXT("Cook.MigrationRequired"))),
					TEXT("T143 old version migration warning missing"));
				AddCheck(Old.SchemaVersion == 0 && Old.ContractVersion == 0
					&& Old.ModuleGraph.Modules[0].TypeVersion == 0,
					TEXT("T143 pre-cook validation implicitly mutated old input"));

				CirrovaAuthoring::FCirrovaAuthoringSnapshot Migrated = Old;
				TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic> MigrationDiags;
				AddCheck(CirrovaAuthoring::MigrateSnapshotToCurrent(Migrated, &MigrationDiags),
					TEXT("T143 migration failed"));
				AddCheck(Migrated.SchemaVersion == 1 && Migrated.ContractVersion == 1
					&& Migrated.ModuleGraph.Modules[0].TypeVersion == CirrovaModuleGraph::EffectorTypeVersion,
					TEXT("T143 migrated versions mismatch"));
				CirrovaAuthoring::FCirrovaPreCookInput MigratedInput = GoodInput;
				MigratedInput.Snapshot = Migrated;
				const CirrovaAuthoring::FCirrovaPreCookReport MigratedReport =
					CirrovaAuthoring::ValidateSnapshotForCook(MigratedInput);
				AddCheck(MigratedReport.bPassed && !MigratedReport.bMigrationRequired,
					TEXT("T143 migrated snapshot still requires migration"));

				CirrovaAuthoring::FCirrovaAuthoringSnapshot Future = Snapshot;
				Future.SchemaVersion = 9;
				CirrovaAuthoring::FCirrovaPreCookInput FutureInput = GoodInput;
				FutureInput.Snapshot = Future;
				const CirrovaAuthoring::FCirrovaPreCookReport FutureReport =
					CirrovaAuthoring::ValidateSnapshotForCook(FutureInput);
				AddCheck(!FutureReport.bPassed
					&& HasDiagnosticCode(FutureReport.Diagnostics, FName(TEXT("Cook.VersionUnsupported"))),
					TEXT("T143 unsupported schema version not rejected"));
				AddCheck(!CirrovaAuthoring::MigrateSnapshotToCurrent(Future),
					TEXT("T143 migration should fail on future schema"));
				CirrovaAuthoring::FCirrovaAuthoringSnapshot FutureModule = Snapshot;
				FutureModule.ModuleGraph.Modules[0].TypeVersion = 99;
				CirrovaAuthoring::FCirrovaPreCookInput FutureModuleInput = GoodInput;
				FutureModuleInput.Snapshot = FutureModule;
				const CirrovaAuthoring::FCirrovaPreCookReport FutureModuleReport =
					CirrovaAuthoring::ValidateSnapshotForCook(FutureModuleInput);
				AddCheck(!FutureModuleReport.bPassed
					&& HasDiagnosticCode(FutureModuleReport.Diagnostics, FName(TEXT("Cook.ModuleVersionUnsupported"))),
					TEXT("T143 unsupported module version not rejected"));
			}

			// 控制图非法与反馈环无延迟。
			{
				CirrovaAuthoring::FCirrovaAuthoringSnapshot BadGraph = Snapshot;
				FCirrovaControlGraphNode& BadNode = BadGraph.ControlGraph.Nodes.AddDefaulted_GetRef();
				BadNode.StableId = 99;
				BadNode.Type = CirrovaControlGraph::TypeOutput;
				BadNode.Operation = FName(TEXT("Channel"));
				BadNode.Channel = NAME_None;
				CirrovaAuthoring::FCirrovaPreCookInput Input = GoodInput;
				Input.Snapshot = BadGraph;
				const CirrovaAuthoring::FCirrovaPreCookReport Report = CirrovaAuthoring::ValidateSnapshotForCook(Input);
				AddCheck(!Report.bPassed
					&& (HasDiagnosticCode(Report.Diagnostics, FName(TEXT("Cook.ControlGraphInvalid")))
						|| HasDiagnosticCode(Report.Diagnostics, FName(TEXT("Cook.ControlGraphCompileFailed")))),
					TEXT("T143 invalid control graph not rejected"));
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
					TEXT("{\"modules\":[],\"schema_version\":0}"), ScanDiags) && ScanDiags.IsEmpty(),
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

			Complete(TEXT("T143 pre-cook module/class/soft-ref/version/migration/serialization validation verified"));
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
			CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot;
			FillValidDefinitionBase(Snapshot);
			Snapshot.bUseModuleGraph = true;
			Snapshot.ModuleGraph = MakeThrusterDocument(14401, TEXT("CookThrust"), 10, 100.0f);
			Snapshot.bUseControlGraph = true;
			Snapshot.ControlGraph = MakeSimpleControlDocument(TEXT("CookThrust"));
			const uint64 OriginalHash = CirrovaAuthoring::ComputeSnapshotHash(Snapshot);
			FString OriginalGraphJson;
			FString OriginalGraphError;
			FString OriginalControlJson;
			FString OriginalControlError;
			AddCheck(Snapshot.ModuleGraph.ToJson(OriginalGraphJson, OriginalGraphError),
				TEXT("T144 source module graph JSON failed: ") + OriginalGraphError);
			AddCheck(Snapshot.ControlGraph.ToJson(OriginalControlJson, OriginalControlError),
				TEXT("T144 source control graph JSON failed: ") + OriginalControlError);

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

			AddCheck(Reloaded.RoleDeclarations.Num() == Snapshot.RoleDeclarations.Num()
				&& Reloaded.RoleProviderBindings.Num() == Snapshot.RoleProviderBindings.Num(),
				TEXT("T144 role/provider counts drifted after reload"));
			bool bRolesEqual = Reloaded.RoleDeclarations.Num() == Snapshot.RoleDeclarations.Num();
			for (int32 Index = 0; Index < Snapshot.RoleDeclarations.Num() && bRolesEqual; ++Index)
			{
				bRolesEqual = Reloaded.RoleDeclarations[Index].RoleName == Snapshot.RoleDeclarations[Index].RoleName
					&& Reloaded.RoleDeclarations[Index].Type == Snapshot.RoleDeclarations[Index].Type;
			}
			AddCheck(bRolesEqual, TEXT("T144 roles drifted after reload"));
			bool bBindingsEqual = Reloaded.RoleProviderBindings.Num() == Snapshot.RoleProviderBindings.Num();
			for (int32 Index = 0; Index < Snapshot.RoleProviderBindings.Num() && bBindingsEqual; ++Index)
			{
				bBindingsEqual = Reloaded.RoleProviderBindings[Index].RoleName == Snapshot.RoleProviderBindings[Index].RoleName
					&& Reloaded.RoleProviderBindings[Index].ProviderKind == Snapshot.RoleProviderBindings[Index].ProviderKind
					&& Reloaded.RoleProviderBindings[Index].StableId == Snapshot.RoleProviderBindings[Index].StableId;
			}
			AddCheck(bBindingsEqual, TEXT("T144 provider bindings drifted after reload"));
			AddCheck(Reloaded.WheelConfigs.Num() == Snapshot.WheelConfigs.Num()
				&& Reloaded.Axles.Num() == Snapshot.Axles.Num()
				&& Reloaded.WheelConfigs[0].StableId == Snapshot.WheelConfigs[0].StableId
				&& Reloaded.WheelConfigs[0].MountLocation.Equals(Snapshot.WheelConfigs[0].MountLocation, 1.0e-3),
				TEXT("T144 wheel/axle data drifted after reload"));

			FString ReloadedGraphJson;
			FString ReloadedControlJson;
			FString ReloadedError;
			AddCheck(Reloaded.ModuleGraph.ToJson(ReloadedGraphJson, ReloadedError)
				&& ReloadedGraphJson == OriginalGraphJson,
				TEXT("T144 module graph drifted after reload"));
			AddCheck(Reloaded.ControlGraph.ToJson(ReloadedControlJson, ReloadedError)
				&& ReloadedControlJson == OriginalControlJson,
				TEXT("T144 control graph drifted after reload"));
			AddCheck(Reloaded.bUseModuleGraph && Reloaded.bUseControlGraph
				&& Reloaded.SchemaVersion == Snapshot.SchemaVersion
				&& Reloaded.ContractVersion == Snapshot.ContractVersion,
				TEXT("T144 definition flags/versions drifted after reload"));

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
			Complete(TEXT("T144 canonical snapshot save/reload round-trip preserved roles, providers, graphs and hash"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateAuthoringScenario(const FString& Name)
{
	if (Name == TEXT("T140")) { return MakeUnique<FT140AuthoringTypesScenario>(); }
	if (Name == TEXT("T141")) { return MakeUnique<FT141GraphEditingScenario>(); }
	if (Name == TEXT("T142")) { return MakeUnique<FT142LegacyImportScenario>(); }
	if (Name == TEXT("T143")) { return MakeUnique<FT143PreCookScenario>(); }
	if (Name == TEXT("T144")) { return MakeUnique<FT144PersistenceScenario>(); }
	return nullptr;
}
