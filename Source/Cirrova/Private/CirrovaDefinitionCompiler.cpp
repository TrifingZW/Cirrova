#include "CirrovaDefinitionCompiler.h"

#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaModule.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaPhysicsStrategy.h"
#include "CirrovaRoleContract.h"
#include "CirrovaVehicleSocket.h"
#include "Components/SceneComponent.h"
#include "GameFramework/Actor.h"
#include "Misc/Crc.h"

namespace CirrovaDefinitionDetail
{
	FString DescribeFloat(const double Value)
	{
		return FString::Printf(TEXT("%.6g"), Value);
	}

	FString DescribeVector(const FVector& Value)
	{
		return FString::Printf(
			TEXT("(X=%.6g, Y=%.6g, Z=%.6g)"),
			Value.X,
			Value.Y,
			Value.Z
		);
	}

	FString DescribeTransform(const FTransform& Transform)
	{
		const FQuat Rotation = Transform.GetRotation();
		return FString::Printf(
			TEXT("Location=%s Rotation=(X=%.6g, Y=%.6g, Z=%.6g, W=%.6g) Scale=%s"),
			*DescribeVector(Transform.GetLocation()),
			Rotation.X,
			Rotation.Y,
			Rotation.Z,
			Rotation.W,
			*DescribeVector(Transform.GetScale3D())
		);
	}

	bool DefIsFiniteVector(const FVector& Value)
	{
		return FMath::IsFinite(Value.X) && FMath::IsFinite(Value.Y) && FMath::IsFinite(Value.Z);
	}

	bool IsFiniteQuat(const FQuat& Value)
	{
		return FMath::IsFinite(Value.X)
			&& FMath::IsFinite(Value.Y)
			&& FMath::IsFinite(Value.Z)
			&& FMath::IsFinite(Value.W);
	}

	bool IsFiniteTransform(const FTransform& Value)
	{
		return DefIsFiniteVector(Value.GetLocation())
			&& IsFiniteQuat(Value.GetRotation())
			&& DefIsFiniteVector(Value.GetScale3D());
	}

	bool IsFiniteRotator(const FRotator& Value)
	{
		return FMath::IsFinite(Value.Pitch) && FMath::IsFinite(Value.Yaw) && FMath::IsFinite(Value.Roll);
	}

	FName MakeIndexedFieldName(const TCHAR* Prefix, const int32 Index, const TCHAR* Field = nullptr)
	{
		if (Field && Field[0] != TCHAR('\0'))
		{
			return FName(*FString::Printf(TEXT("%s[%d].%s"), Prefix, Index, Field));
		}
		return FName(*FString::Printf(TEXT("%s[%d]"), Prefix, Index));
	}

	FString DescribeRoleType(const ECirrovaRoleType Type)
	{
		const FName TypeName = CirrovaRoleContract::GetRoleTypeName(Type);
		return FString::Printf(TEXT("%s (%u)"), *TypeName.ToString(), static_cast<uint32>(static_cast<uint8>(Type)));
	}

	FString DescribeProviderKind(const ECirrovaRoleProviderKind Kind)
	{
		const FName KindName = CirrovaRoleContract::GetProviderKindName(Kind);
		return FString::Printf(TEXT("%s (%u)"), *KindName.ToString(), static_cast<uint32>(static_cast<uint8>(Kind)));
	}

	FString DescribeAllowedProviderKinds(const ECirrovaRoleType Type)
	{
		const FCirrovaRoleTypeDescriptor* Descriptor = CirrovaRoleContract::FindRoleTypeDescriptor(Type);
		if (!Descriptor)
		{
			return FString(TEXT("Wheel/Module"));
		}
		TArray<FString> Names;
		for (const ECirrovaRoleProviderKind Kind : Descriptor->AllowedProviders)
		{
			const FName KindName = CirrovaRoleContract::GetProviderKindName(Kind);
			if (!KindName.IsNone())
			{
				Names.Add(KindName.ToString());
			}
		}
		return Names.IsEmpty() ? FString(TEXT("Wheel/Module")) : FString::Join(Names, TEXT("/"));
	}

	bool DefIsSupportedProviderKind(const ECirrovaRoleProviderKind Kind)
	{
		return Kind == ECirrovaRoleProviderKind::Wheel || Kind == ECirrovaRoleProviderKind::Module;
	}

	bool DefIsValidControlName(const FName Name)
	{
		if (Name.IsNone()) { return false; }
		const FString Text = Name.ToString();
		if (Text.IsEmpty() || Text.Len() > 128) { return false; }
		if (Text.Equals(TEXT("None"), ESearchCase::IgnoreCase)) { return false; }
		for (int32 Index = 0; Index < Text.Len(); ++Index)
		{
			const TCHAR Ch = Text[Index];
			if (Ch < TEXT(' ') || Ch == 0x7f || FChar::IsWhitespace(Ch)) { return false; }
		}
		return true;
	}

	bool IsValidInputContractName(const FString& Text)
	{
		if (Text.IsEmpty() || Text.Len() > 128 || Text.Equals(TEXT("None"), ESearchCase::IgnoreCase))
		{
			return false;
		}
		bool bHasVisibleChar = false;
		for (int32 Index = 0; Index < Text.Len(); ++Index)
		{
			const TCHAR Ch = Text[Index];
			if (Ch < TEXT(' ') || Ch == 0x7f) { return false; }
			bHasVisibleChar |= !FChar::IsWhitespace(Ch);
		}
		return bHasVisibleChar;
	}

	bool DefIsValidInputContractValueType(const ECirrovaInputContractValueType Type)
	{
		return static_cast<uint8>(Type) <= static_cast<uint8>(ECirrovaInputContractValueType::Vector3D);
	}

	FString FormatProviderKindUnsupportedMessage(
		const FName RoleName,
		const ECirrovaRoleProviderKind ProviderKind,
		const TMap<FName, ECirrovaRoleType>& DeclaredRoleTypes
	)
	{
		const ECirrovaRoleType* DeclaredType = DeclaredRoleTypes.Find(RoleName);
		if (DeclaredType && CirrovaRoleContract::IsRoleTypeSupported(*DeclaredType))
		{
			return FString::Printf(
				TEXT("角色 %s 的提供者种类 %s 不被角色类型 %s 允许（允许：%s）。"),
				*RoleName.ToString(),
				*DescribeProviderKind(ProviderKind),
				*CirrovaRoleContract::GetRoleTypeName(*DeclaredType).ToString(),
				*DescribeAllowedProviderKinds(*DeclaredType)
			);
		}
		return FString::Printf(
			TEXT("角色 %s 的提供者种类 %s 不受支持（允许：Wheel/Module）。"),
			*RoleName.ToString(),
			*DescribeProviderKind(ProviderKind)
		);
	}

	FString DefDescribePortDomain(const CirrovaSimulation::EDomain Domain)
	{
		switch (Domain)
		{
		case CirrovaSimulation::EDomain::Rotational1D: return TEXT("Rotational1D");
		case CirrovaSimulation::EDomain::Spatial6DoF: return TEXT("Spatial6DoF");
		case CirrovaSimulation::EDomain::SignalScalar: return TEXT("SignalScalar");
		default: return TEXT("Unknown");
		}
	}

	FString DescribeMountSourceKind(const ECirrovaRoleMountSourceKind Kind)
	{
		switch (Kind)
		{
		case ECirrovaRoleMountSourceKind::ExplicitLocal: return TEXT("ExplicitLocal");
		case ECirrovaRoleMountSourceKind::Socket: return TEXT("Socket");
		case ECirrovaRoleMountSourceKind::Component: return TEXT("Component");
		default: return FString::Printf(TEXT("Unknown(%u)"), static_cast<uint32>(static_cast<uint8>(Kind)));
		}
	}

	FString DescribeMountSpace(const ECirrovaRoleMountSpace Space)
	{
		switch (Space)
		{
		case ECirrovaRoleMountSpace::ChassisLocal: return TEXT("ChassisLocal");
		case ECirrovaRoleMountSpace::World: return TEXT("World");
		default: return FString::Printf(TEXT("Unknown(%u)"), static_cast<uint32>(static_cast<uint8>(Space)));
		}
	}

	void AddDiagnostic(
		TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics,
		const UCirrovaVehicleDefinition* Definition,
		const TCHAR* Code,
		const FName FieldName,
		const FString& Expected,
		const FString& Actual,
		const FString& SuggestedAction,
		const FString& Message,
		const FName RoleName = NAME_None,
		const ECirrovaRoleProviderKind ProviderKind = ECirrovaRoleProviderKind::Wheel,
		const int64 ProviderStableId = -1,
		const ECirrovaDefinitionDiagnosticSeverity Severity = ECirrovaDefinitionDiagnosticSeverity::Error
	)
	{
		FCirrovaDefinitionDiagnostic Diagnostic;
		Diagnostic.Severity = Severity;
		Diagnostic.Code = FName(Code);
		Diagnostic.AssetPath = Definition ? Definition->GetPathName() : FString(TEXT("<null>"));
		Diagnostic.RoleName = RoleName;
		Diagnostic.ProviderKind = ProviderKind;
		Diagnostic.ProviderStableId = ProviderStableId;
		Diagnostic.FieldName = FieldName;
		Diagnostic.Expected = Expected;
		Diagnostic.Actual = Actual;
		Diagnostic.SuggestedAction = SuggestedAction;
		Diagnostic.Message = Message;
		OutDiagnostics.Add(MoveTemp(Diagnostic));
	}

	const FCirrovaModulePortDecl* FindPort(const UCirrovaModule& Module, const FName PortName)
	{
		for (const FCirrovaModulePortDecl& Port : Module.Ports)
		{
			if (Port.Name == PortName) { return &Port; }
		}
		return nullptr;
	}

	bool DefPortAllowsOutput(const FCirrovaModulePortDecl& Port)
	{
		return Port.Direction == CirrovaSimulation::EDirection::Output
			|| Port.Direction == CirrovaSimulation::EDirection::Bidirectional;
	}

	bool DefPortAllowsInput(const FCirrovaModulePortDecl& Port)
	{
		return Port.Direction == CirrovaSimulation::EDirection::Input
			|| Port.Direction == CirrovaSimulation::EDirection::Bidirectional;
	}

	FName GetEffectiveModuleRoleName(const FCirrovaGraphModule& Node, const FName SlotName)
	{
		for (const FCirrovaModuleRoleBinding& Binding : Node.RoleBindings)
		{
			if (Binding.SlotName == SlotName && !Binding.RoleName.IsNone())
			{
				return Binding.RoleName;
			}
		}
		return FName(*FString::Printf(TEXT("%s.%lld"), *SlotName.ToString(), Node.StableId));
	}

	int32 FindWheelConfigIndexByStableId(const TArray<FCirrovaWheelConfig>& WheelConfigs, const int64 StableId)
	{
		if (StableId < 0 || StableId > MAX_int32) { return INDEX_NONE; }
		const int32 TargetId = static_cast<int32>(StableId);
		for (int32 Index = 0; Index < WheelConfigs.Num(); ++Index)
		{
			const FCirrovaWheelConfig& Config = WheelConfigs[Index];
			const int32 EffectiveId = Config.StableId >= 0 ? Config.StableId : Index;
			if (EffectiveId == TargetId) { return Index; }
		}
		return INDEX_NONE;
	}

	ECirrovaDriveLayout ComputeDriveLayout(const FCirrovaCompiledVehicleDefinition& Compiled)
	{
		bool bHasFront = false;
		bool bHasRear = false;
		for (const FCirrovaAxleConfig& Axle : Compiled.Axles)
		{
			if (!Axle.bDriven) { continue; }
			for (const int32 WheelIndex : Axle.WheelIndices)
			{
				if (!Compiled.WheelConfigs.IsValidIndex(WheelIndex)) { continue; }
				if (Compiled.WheelConfigs[WheelIndex].MountLocation.X >= 0.0f) { bHasFront = true; }
				else { bHasRear = true; }
			}
		}
		if (bHasFront && bHasRear) { return ECirrovaDriveLayout::AWD; }
		if (bHasFront) { return ECirrovaDriveLayout::FWD; }
		if (bHasRear) { return ECirrovaDriveLayout::RWD; }
		return ECirrovaDriveLayout::AWD;
	}

	bool IsAxleLikeType(const FName TypeId)
	{
		return TypeId == FName(TEXT("Axle"))
			|| TypeId == FName(TEXT("Differential"))
			|| TypeId == FName(TEXT("Driveshaft"))
			|| TypeId == FName(TEXT("PtoTap"));
	}

	bool IsCoreAxleType(const FName TypeId)
	{
		return TypeId == FName(TEXT("Axle")) || TypeId == FName(TEXT("Differential"));
	}

	bool IsRotationalInputPort(const FCirrovaModulePortDecl& Port)
	{
		return Port.Domain == CirrovaSimulation::EDomain::Rotational1D && DefPortAllowsInput(Port);
	}

	void DeriveModuleTopology(
		const UCirrovaVehicleDefinition* Definition,
		FCirrovaCompiledVehicleDefinition& OutCompiled,
		TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics,
		const bool bAddDiagnostics
	)
	{
		OutCompiled.RoleDeclarations.Reset();
		OutCompiled.RoleProviderBindings.Reset();
		OutCompiled.ResolvedRoleMountPoses.Reset();
		OutCompiled.WheelConfigs.Reset();
		OutCompiled.Axles.Reset();
		OutCompiled.DriveLayout = ECirrovaDriveLayout::AWD;
		if (!Definition) { return; }

		const UCirrovaModuleGraph* Graph = Definition->ModuleGraph;
		if (!Graph) { return; }

		TMap<int64, const FCirrovaGraphModule*> NodeByStableId;
		for (const FCirrovaGraphModule& Node : Graph->Modules)
		{
			if (Node.StableId > 0 && !NodeByStableId.Contains(Node.StableId))
			{
				NodeByStableId.Add(Node.StableId, &Node);
			}
		}

		TSet<FName> UsedRoleNames;
		for (int32 ModuleIndex = 0; ModuleIndex < Graph->Modules.Num(); ++ModuleIndex)
		{
			const FCirrovaGraphModule& Node = Graph->Modules[ModuleIndex];
			if (!Node.bEnabled || !Node.Module) { continue; }
			const UCirrovaModule& Module = *Node.Module;
			for (const FCirrovaModuleRoleSlotDecl& Slot : Module.RoleSlots)
			{
				if (Slot.SlotName.IsNone()) { continue; }
				const FName RoleName = GetEffectiveModuleRoleName(Node, Slot.SlotName);
				if (!DefIsValidControlName(RoleName))
				{
					if (bAddDiagnostics)
					{
						AddDiagnostic(
							OutDiagnostics,
							Definition,
							TEXT("Definition.RoleNameInvalid"),
							MakeIndexedFieldName(TEXT("ModuleGraph.Modules"), ModuleIndex, TEXT("RoleBindings")),
							TEXT("valid role name"),
							RoleName.ToString(),
							TEXT("为模块槽位填写有效角色名或留空使用默认角色名"),
							FString::Printf(TEXT("模块节点 %lld 的角色槽 %s 派生角色名无效。"), Node.StableId, *Slot.SlotName.ToString()),
							NAME_None,
							ECirrovaRoleProviderKind::Module,
							Node.StableId);
					}
					continue;
				}
				if (UsedRoleNames.Contains(RoleName))
				{
					if (bAddDiagnostics)
					{
						AddDiagnostic(
							OutDiagnostics,
							Definition,
							TEXT("Definition.RoleDuplicate"),
							MakeIndexedFieldName(TEXT("ModuleGraph.Modules"), ModuleIndex, TEXT("RoleBindings")),
							TEXT("unique effective role name"),
							RoleName.ToString(),
							TEXT("为其中一个模块槽位设置不同的角色名"),
							FString::Printf(TEXT("模块节点 %lld 派生的角色名 %s 与其他角色重复。"), Node.StableId, *RoleName.ToString()),
							RoleName,
							ECirrovaRoleProviderKind::Module,
							Node.StableId);
					}
					continue;
				}
				if (!CirrovaRoleContract::IsRoleTypeSupported(Slot.RoleType) && bAddDiagnostics)
				{
					AddDiagnostic(
						OutDiagnostics,
						Definition,
						TEXT("Definition.RoleTypeUnsupported"),
						MakeIndexedFieldName(TEXT("ModuleGraph.Modules"), ModuleIndex, TEXT("RoleBindings")),
						TEXT("Wheel/Shaft/Signal/Module/Chassis/Engine"),
						DescribeRoleType(Slot.RoleType),
						TEXT("修正模块的角色槽类型"),
						FString::Printf(TEXT("模块节点 %lld 的角色槽 %s 使用了未注册的角色类型。"), Node.StableId, *Slot.SlotName.ToString()),
						RoleName,
						ECirrovaRoleProviderKind::Module,
						Node.StableId);
				}
				UsedRoleNames.Add(RoleName);
				FCirrovaRoleDeclaration Declaration;
				Declaration.RoleName = RoleName;
				Declaration.Type = Slot.RoleType;
				OutCompiled.RoleDeclarations.Add(Declaration);
				FCirrovaRoleProviderBinding ProviderBinding;
				ProviderBinding.RoleName = RoleName;
				ProviderBinding.ProviderKind = Slot.RoleType == ECirrovaRoleType::Wheel
					? ECirrovaRoleProviderKind::Wheel
					: ECirrovaRoleProviderKind::Module;
				ProviderBinding.StableId = Node.StableId;
				OutCompiled.RoleProviderBindings.Add(ProviderBinding);
			}
		}

		// 建立空间边邻接，用于从车轮沿空间链查找悬挂/转向节/制动参数。
		TMap<int64, TArray<int64>> SpatialNeighbors;
		for (const FCirrovaGraphEdge& Edge : Graph->Edges)
		{
			const FCirrovaGraphModule* const* SourceNode = NodeByStableId.Find(Edge.Source.NodeId);
			const FCirrovaGraphModule* const* TargetNode = NodeByStableId.Find(Edge.Target.NodeId);
			if (!SourceNode || !TargetNode || !*SourceNode || !*TargetNode) { continue; }
			if (!(*SourceNode)->Module || !(*TargetNode)->Module) { continue; }
			const FCirrovaModulePortDecl* SourcePort = FindPort(*(*SourceNode)->Module, Edge.Source.Port);
			const FCirrovaModulePortDecl* TargetPort = FindPort(*(*TargetNode)->Module, Edge.Target.Port);
			if (!SourcePort || !TargetPort
				|| SourcePort->Domain != CirrovaSimulation::EDomain::Spatial6DoF
				|| TargetPort->Domain != CirrovaSimulation::EDomain::Spatial6DoF)
			{
				continue;
			}
			SpatialNeighbors.FindOrAdd(Edge.Source.NodeId).AddUnique(Edge.Target.NodeId);
			SpatialNeighbors.FindOrAdd(Edge.Target.NodeId).AddUnique(Edge.Source.NodeId);
		}

		const auto FindNearestModule = [&](const int64 StartStableId, const FName WantedType) -> const FCirrovaGraphModule*
		{
			TArray<int64> Queue;
			TSet<int64> Visited;
			Queue.Add(StartStableId);
			Visited.Add(StartStableId);
			for (int32 Index = 0; Index < Queue.Num(); ++Index)
			{
				const int64 CurrentId = Queue[Index];
				const FCirrovaGraphModule* const* CurrentNode = NodeByStableId.Find(CurrentId);
				if (CurrentNode && *CurrentNode && (*CurrentNode)->bEnabled && (*CurrentNode)->Module
					&& CurrentId != StartStableId
					&& (*CurrentNode)->Module->TypeId == WantedType)
				{
					return *CurrentNode;
				}
				const TArray<int64>* Neighbors = SpatialNeighbors.Find(CurrentId);
				if (!Neighbors) { continue; }
				for (const int64 NeighborId : *Neighbors)
				{
					if (!Visited.Contains(NeighborId))
					{
						Visited.Add(NeighborId);
						Queue.Add(NeighborId);
					}
				}
			}
			return nullptr;
		};

		TMap<int64, int32> WheelIndexByModuleId;
		for (int32 ModuleIndex = 0; ModuleIndex < Graph->Modules.Num(); ++ModuleIndex)
		{
			const FCirrovaGraphModule& Node = Graph->Modules[ModuleIndex];
			if (!Node.bEnabled || !Node.Module) { continue; }
			const UCirrovaModule& Module = *Node.Module;
			if (Module.TypeId != FName(TEXT("Wheel"))) { continue; }
			if (Node.StableId < 0 || Node.StableId > MAX_int32) { continue; }

			FCirrovaWheelConfig Config;
			Config.StableId = static_cast<int32>(Node.StableId);
			Config.MountLocation = Node.LocalTransform.GetLocation();

			if (const UWheelPhysicsStrategy* WheelStrategy = Cast<UWheelPhysicsStrategy>(Module.GetPhysics()))
			{
				Config.Radius = FMath::IsFinite(WheelStrategy->RadiusM) ? WheelStrategy->RadiusM * 100.0f : Config.Radius;
				Config.Tire.MaxRotationVelocityRadPerSec = WheelStrategy->MaxOmegaRadPerSec;
				Config.bSteerable = WheelStrategy->bSteerable;
				if (WheelStrategy->WheelInertia > 0.0f)
				{
					Config.Tire.WheelInertiaOverride = WheelStrategy->WheelInertia;
				}
			}

			if (const FCirrovaGraphModule* SuspensionNode = FindNearestModule(Node.StableId, FName(TEXT("Suspension"))))
			{
				if (const USuspensionPhysicsStrategy* SuspensionStrategy =
					Cast<USuspensionPhysicsStrategy>(SuspensionNode->Module->GetPhysics()))
				{
					Config.SuspensionStiffness = SuspensionStrategy->SuspensionStiffness;
					Config.SuspensionDamping = SuspensionStrategy->SuspensionDamping;
					Config.SuspensionRestLength = SuspensionStrategy->SuspensionRestLength;
					Config.SuspensionMinLength = SuspensionStrategy->SuspensionMinLength;
					Config.SuspensionMaxLength = SuspensionStrategy->SuspensionMaxLength;
				}
			}
			if (const FCirrovaGraphModule* KnuckleNode = FindNearestModule(Node.StableId, FName(TEXT("SteeringKnuckle"))))
			{
				if (const USteeringKnucklePhysicsStrategy* KnuckleStrategy =
					Cast<USteeringKnucklePhysicsStrategy>(KnuckleNode->Module->GetPhysics()))
				{
					if (KnuckleStrategy->MaxBrakeTorque > 0.0f)
					{
						Config.Slot.MaxBrakeTorque = KnuckleStrategy->MaxBrakeTorque;
					}
				}
			}
			if (const FCirrovaGraphModule* BrakeNode = FindNearestModule(Node.StableId, FName(TEXT("Brake"))))
			{
				if (const UBrakePhysicsStrategy* BrakeStrategy =
					Cast<UBrakePhysicsStrategy>(BrakeNode->Module->GetPhysics()))
				{
					if (BrakeStrategy->MaxBrakeTorque > 0.0f)
					{
						Config.Slot.MaxBrakeTorque = BrakeStrategy->MaxBrakeTorque;
					}
				}
			}

			WheelIndexByModuleId.Add(Node.StableId, OutCompiled.WheelConfigs.Num());
			OutCompiled.WheelConfigs.Add(MoveTemp(Config));
		}

		if (OutCompiled.WheelConfigs.IsEmpty() && bAddDiagnostics)
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.WheelConfigsEmpty"),
				TEXT("ModuleGraph.Modules"),
				TEXT("at least one enabled Wheel module"),
				TEXT("0"),
				TEXT("在模块图中添加启用的 Wheel 模块"),
				TEXT("模块图没有启用的 Wheel 模块，无法派生轮配置。"));
		}

		for (int32 ModuleIndex = 0; ModuleIndex < Graph->Modules.Num(); ++ModuleIndex)
		{
			const FCirrovaGraphModule& Node = Graph->Modules[ModuleIndex];
			if (!Node.bEnabled || !Node.Module) { continue; }
			const UCirrovaModule& Module = *Node.Module;
			const FName TypeId = Module.TypeId;
			if (!IsAxleLikeType(TypeId)) { continue; }
			if (Node.StableId < 0 || Node.StableId > MAX_int32) { continue; }

			FCirrovaAxleConfig Axle;
			Axle.StableId = static_cast<int32>(Node.StableId);
			for (const FCirrovaGraphEdge& Edge : Graph->Edges)
			{
				if (Edge.Source.NodeId != Node.StableId) { continue; }
				if (const int32* WheelIndex = WheelIndexByModuleId.Find(Edge.Target.NodeId))
				{
					Axle.WheelIndices.AddUnique(*WheelIndex);
				}
			}
			Axle.WheelIndices.Sort();
			if (!IsCoreAxleType(TypeId) && Axle.WheelIndices.IsEmpty()) { continue; }

			bool bDriven = false;
			for (const FCirrovaGraphEdge& Edge : Graph->Edges)
			{
				if (Edge.Target.NodeId != Node.StableId) { continue; }
				const FCirrovaModulePortDecl* TargetPort = FindPort(Module, Edge.Target.Port);
				if (!TargetPort || !IsRotationalInputPort(*TargetPort)) { continue; }
				const FCirrovaGraphModule* const* SourceNode = NodeByStableId.Find(Edge.Source.NodeId);
				if (!SourceNode || !*SourceNode || !(*SourceNode)->Module) { continue; }
				if ((*SourceNode)->Module->TypeId == FName(TEXT("Chassis"))) { continue; }
				bDriven = true;
				break;
			}
			Axle.bDriven = bDriven;

			const UCirrovaPhysicsStrategy* Physics = Module.GetPhysics();
			if (const UDifferentialPhysicsStrategy* Differential = Cast<UDifferentialPhysicsStrategy>(Physics))
			{
				Axle.bUseDifferential = true;
				Axle.DifferentialMaxTorque = Differential->DifferentialMaxTorque;
				Axle.AxleInertia = Differential->AxleInertia;
				Axle.LeftRightSplit = Differential->LeftRightSplit;
				Axle.LimitedSlipRatio = Differential->LimitedSlipRatio;
				Axle.LsdMode = Differential->bSpeedRatioMode
					? ECirrovaLsdMode::SpeedRatioMap
					: ECirrovaLsdMode::FrictionCapacity;
			}
			else if (const UAxlePhysicsStrategy* AxleStrategy = Cast<UAxlePhysicsStrategy>(Physics))
			{
				Axle.bUseDifferential = false;
				Axle.AxleInertia = AxleStrategy->AxleInertia;
			}
			else if (const UDriveshaftPhysicsStrategy* DriveshaftStrategy = Cast<UDriveshaftPhysicsStrategy>(Physics))
			{
				Axle.bUseDifferential = false;
				Axle.AxleInertia = DriveshaftStrategy->Inertia;
			}
			else if (const UPtoTapPhysicsStrategy* PtoTapStrategy = Cast<UPtoTapPhysicsStrategy>(Physics))
			{
				Axle.bUseDifferential = false;
				Axle.AxleInertia = PtoTapStrategy->Inertia;
			}

			const int32 AxleIndex = OutCompiled.Axles.Num();
			for (const int32 WheelIndex : Axle.WheelIndices)
			{
				if (OutCompiled.WheelConfigs.IsValidIndex(WheelIndex))
				{
					OutCompiled.WheelConfigs[WheelIndex].AxleIndex = AxleIndex;
				}
			}
			OutCompiled.Axles.Add(MoveTemp(Axle));
		}

		OutCompiled.DriveLayout = ComputeDriveLayout(OutCompiled);
	}

	FString BuildCanonicalGraphFallback(const UCirrovaModuleGraph& Graph)
	{
		FString Text;
		for (const FCirrovaGraphSource& Source : Graph.Sources)
		{
			Text += FString::Printf(TEXT("S|%lld|%s\n"), Source.StableId, *Source.Channel.ToString());
		}
		for (const FCirrovaGraphModule& Node : Graph.Modules)
		{
			const FName TypeId = Node.Module ? Node.Module->TypeId : NAME_None;
			const FTransform& Transform = Node.LocalTransform;
			Text += FString::Printf(
				TEXT("M|%lld|%s|%d|%s|%s|%s\n"),
				Node.StableId,
				*TypeId.ToString(),
				Node.bEnabled ? 1 : 0,
				*DescribeVector(Transform.GetLocation()),
				*DescribeVector(Transform.GetRotation().Euler()),
				*DescribeVector(Transform.GetScale3D()));
			for (const FCirrovaModuleRoleBinding& Binding : Node.RoleBindings)
			{
				Text += FString::Printf(TEXT("B|%s|%s\n"), *Binding.SlotName.ToString(), *Binding.RoleName.ToString());
			}
		}
		for (const FCirrovaGraphEdge& Edge : Graph.Edges)
		{
			Text += FString::Printf(
				TEXT("E|%lld|%lld|%s|%lld|%s\n"),
				Edge.StableId,
				Edge.Source.NodeId,
				*Edge.Source.Port.ToString(),
				Edge.Target.NodeId,
				*Edge.Target.Port.ToString());
		}
		return Text;
	}

	uint64 ComputeContentSignature(
		const UCirrovaModuleGraph* Graph,
		const TArray<FCirrovaInputContractEntry>& Contract
	)
	{
		FString GraphText;
		if (Graph)
		{
			FString Error;
			if (!SerializeModuleGraphJson(*Graph, GraphText, Error))
			{
				GraphText = BuildCanonicalGraphFallback(*Graph);
			}
		}
		uint32 GraphHash = FCrc::StrCrc32(*GraphText);

		FString ContractText;
		for (const FCirrovaInputContractEntry& Entry : Contract)
		{
			ContractText += FString::Printf(
				TEXT("%s|%u|%.6g|%.6g|%.6g|%.6g|%.6g|%.6g|%s|%s|%d|%d|%s\n"),
				*Entry.Name.ToString(),
				static_cast<uint32>(static_cast<uint8>(Entry.Type)),
				Entry.MinValue,
				Entry.MaxValue,
				Entry.DefaultScalar,
				Entry.DefaultVector.X,
				Entry.DefaultVector.Y,
				Entry.DefaultVector.Z,
				*Entry.Unit,
				*Entry.Semantics.ToString(),
				Entry.bOneShot ? 1 : 0,
				Entry.bContinuous ? 1 : 0,
				*Entry.Description.ToString());
		}
		const uint32 ContractHash = FCrc::StrCrc32(*ContractText);
		return (static_cast<uint64>(GraphHash) << 32) | static_cast<uint64>(ContractHash);
	}

	/** 安装位姿解析上下文。 */
	struct FMountResolutionContext
	{
		const UCirrovaVehicleDefinition* Definition = nullptr;
		const UCirrovaVehicleComponent* VehicleComponent = nullptr;
		const AActor* Owner = nullptr;
		FTransform ChassisTransform = FTransform::Identity;
		TArray<FCirrovaDefinitionDiagnostic>* Diagnostics = nullptr;
	};

	void AddMountDiagnostic(
		const FMountResolutionContext& Context,
		const TCHAR* Code,
		const FName RoleName,
		const int64 ProviderStableId,
		const FName FieldName,
		const FString& Expected,
		const FString& Actual,
		const FString& SuggestedAction,
		const FString& Message
	)
	{
		if (!Context.Diagnostics) { return; }
		AddDiagnostic(
			*Context.Diagnostics,
			Context.Definition,
			Code,
			FieldName,
			Expected,
			Actual,
			SuggestedAction,
			Message,
			RoleName,
			ECirrovaRoleProviderKind::Wheel,
			ProviderStableId);
	}

	bool ConvertWorldToChassisLocal(
		const FTransform& ChassisTransform,
		const FTransform& WorldTransform,
		FTransform& OutLocalTransform
	)
	{
		OutLocalTransform = FTransform::Identity;
		if (!IsFiniteTransform(WorldTransform)) { return false; }
		const FVector LocalLocation = ChassisTransform.InverseTransformPosition(WorldTransform.GetLocation());
		const FQuat LocalRotation = ChassisTransform.GetRotation().Inverse() * WorldTransform.GetRotation();
		OutLocalTransform = FTransform(LocalRotation, LocalLocation, FVector::OneVector);
		if (!IsFiniteTransform(OutLocalTransform))
		{
			OutLocalTransform = FTransform::Identity;
			return false;
		}
		return true;
	}

	bool ResolveMountBinding(
		const FMountResolutionContext& Context,
		const FName RoleName,
		const int64 ProviderStableId,
		const FCirrovaRoleMountBinding& Binding,
		FTransform& OutLocalPose
	)
	{
		OutLocalPose = FTransform::Identity;
		if (!Context.VehicleComponent) { return false; }

		switch (Binding.SourceKind)
		{
		case ECirrovaRoleMountSourceKind::ExplicitLocal:
		{
			if (Binding.Space != ECirrovaRoleMountSpace::ChassisLocal)
			{
				AddMountDiagnostic(
					Context,
					TEXT("Mount.SpaceMismatch"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.Space"),
					TEXT("ChassisLocal"),
					DescribeMountSpace(Binding.Space),
					TEXT("将显式安装空间设为 ChassisLocal 或改用 Socket/Component 安装源"),
					FString::Printf(TEXT("角色 %s 的显式安装位姿空间不是底盘局部。"), *RoleName.ToString()));
				return false;
			}
			if (!IsFiniteTransform(Binding.LocalTransform))
			{
				AddMountDiagnostic(
					Context,
					TEXT("Mount.InvalidTransform"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.LocalTransform"),
					TEXT("finite transform"),
					DescribeTransform(Binding.LocalTransform),
					TEXT("把显式安装位姿的位置、旋转与缩放改为有限值"),
					FString::Printf(TEXT("角色 %s 的显式安装位姿包含非有限分量。"), *RoleName.ToString()));
				return false;
			}
			OutLocalPose = FTransform(
				Binding.LocalTransform.GetRotation(),
				Binding.LocalTransform.GetLocation(),
				FVector::OneVector);
			return true;
		}
		case ECirrovaRoleMountSourceKind::Socket:
		{
			if (Binding.SocketName.IsNone())
			{
				AddMountDiagnostic(
					Context,
					TEXT("Mount.SocketNameMissing"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.SocketName"),
					TEXT("non-None socket name"),
					TEXT("None"),
					TEXT("为 Socket 安装源填写有效的 Socket 名称"),
					FString::Printf(TEXT("角色 %s 的 Socket 安装源缺少 Socket 名称。"), *RoleName.ToString()));
				return false;
			}
			const USceneComponent* SourceComponent = Binding.SourceComponent.Get();
			if (SourceComponent)
			{
				if (!Context.Owner || SourceComponent->GetOwner() != Context.Owner)
				{
					const AActor* SourceOwner = SourceComponent->GetOwner();
					AddMountDiagnostic(
						Context,
						TEXT("Mount.WrongOwner"),
						RoleName,
						ProviderStableId,
						TEXT("MountPose.SourceComponent"),
						Context.Owner ? Context.Owner->GetName() : FString(TEXT("<null>")),
						SourceOwner ? SourceOwner->GetName() : FString(TEXT("<null>")),
						TEXT("让来源组件与载具组件属于同一个 Actor，或改用 Owner 内的 Socket"),
						FString::Printf(TEXT("角色 %s 的 Socket 来源组件不属于载具 Owner。"), *RoleName.ToString()));
					return false;
				}
				if (!SourceComponent->DoesSocketExist(Binding.SocketName))
				{
					AddMountDiagnostic(
						Context,
						TEXT("Mount.SocketMissing"),
						RoleName,
						ProviderStableId,
						TEXT("MountPose.SocketName"),
						Binding.SocketName.ToString(),
						FString::Printf(TEXT("SourceComponent %s has no socket '%s'"), *SourceComponent->GetName(), *Binding.SocketName.ToString()),
						TEXT("在来源组件上创建同名 Socket 或修正 Socket 名称"),
						FString::Printf(TEXT("角色 %s 的来源组件上找不到指定 Socket。"), *RoleName.ToString()));
					return false;
				}
				const FTransform WorldTransform = SourceComponent->GetSocketTransform(Binding.SocketName, RTS_World);
				if (!ConvertWorldToChassisLocal(Context.ChassisTransform, WorldTransform, OutLocalPose))
				{
					AddMountDiagnostic(
						Context,
						TEXT("Mount.InvalidTransform"),
						RoleName,
						ProviderStableId,
						TEXT("MountPose.SocketName"),
						TEXT("finite transform"),
						DescribeTransform(WorldTransform),
						TEXT("修正来源组件或 Socket 的变换，使其分量为有限值"),
						FString::Printf(TEXT("角色 %s 的 Socket 世界位姿无法转换到底盘局部。"), *RoleName.ToString()));
					return false;
				}
				return true;
			}
			if (!Context.Owner)
			{
				AddMountDiagnostic(
					Context,
					TEXT("Mount.InstanceMissing"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.Owner"),
					TEXT("valid owner actor"),
					TEXT("null"),
					TEXT("把载具组件挂载到包含底盘根组件的 Actor"),
					TEXT("载具组件没有所属 Actor，无法解析 Socket 安装位姿。"));
				return false;
			}

			TArray<int32> SocketIndices;
			for (int32 SocketIndex = 0; SocketIndex < Context.VehicleComponent->Sockets.Num(); ++SocketIndex)
			{
				if (Context.VehicleComponent->Sockets[SocketIndex].SocketName == Binding.SocketName)
				{
					SocketIndices.Add(SocketIndex);
				}
			}
			if (SocketIndices.Num() > 1)
			{
				AddMountDiagnostic(
					Context,
					TEXT("Mount.SocketAmbiguous"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.SocketName"),
					TEXT("unique socket candidate"),
					Binding.SocketName.ToString(),
					TEXT("显式指定 SourceComponent 或移除重复插槽"),
					FString::Printf(TEXT("角色 %s 的 Socket 在组件 Sockets 中不唯一。"), *RoleName.ToString()));
				return false;
			}
			if (SocketIndices.Num() == 1)
			{
				const FCirrovaVehicleSocket& Socket = Context.VehicleComponent->Sockets[SocketIndices[0]];
				if (!DefIsFiniteVector(Socket.RelativeLocation) || !IsFiniteRotator(Socket.RelativeRotation))
				{
					AddMountDiagnostic(
						Context,
						TEXT("Mount.InvalidTransform"),
						RoleName,
						ProviderStableId,
						TEXT("MountPose.SocketName"),
						TEXT("finite socket relative location/rotation"),
						DescribeVector(Socket.RelativeLocation),
						TEXT("把该插槽的相对位置与旋转改为有限值"),
						FString::Printf(TEXT("角色 %s 的显式插槽位姿包含非有限分量。"), *RoleName.ToString()));
					return false;
				}
				OutLocalPose = FTransform(Socket.RelativeRotation.Quaternion(), Socket.RelativeLocation, FVector::OneVector);
				return true;
			}

			TArray<USceneComponent*> SceneComponents;
			Context.Owner->GetComponents(SceneComponents);
			TArray<USceneComponent*> Candidates;
			for (USceneComponent* Component : SceneComponents)
			{
				if (Component && Component->DoesSocketExist(Binding.SocketName))
				{
					Candidates.Add(Component);
				}
			}
			if (Candidates.Num() != 1)
			{
				AddMountDiagnostic(
					Context,
					Candidates.Num() > 1 ? TEXT("Mount.SocketAmbiguous") : TEXT("Mount.SocketMissing"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.SocketName"),
					TEXT("unique socket candidate"),
					Binding.SocketName.ToString(),
					TEXT("显式指定 SourceComponent 或创建唯一 Socket"),
					FString::Printf(TEXT("角色 %s 找不到唯一 Socket 候选。"), *RoleName.ToString()));
				return false;
			}
			const FTransform WorldTransform = Candidates[0]->GetSocketTransform(Binding.SocketName, RTS_World);
			if (!ConvertWorldToChassisLocal(Context.ChassisTransform, WorldTransform, OutLocalPose))
			{
				AddMountDiagnostic(
					Context,
					TEXT("Mount.InvalidTransform"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.SocketName"),
					TEXT("finite transform"),
					DescribeTransform(WorldTransform),
					TEXT("修正来源组件或 Socket 的变换，使其分量为有限值"),
					FString::Printf(TEXT("角色 %s 的 Socket 世界位姿无法转换到底盘局部。"), *RoleName.ToString()));
				return false;
			}
			return true;
		}
		case ECirrovaRoleMountSourceKind::Component:
		{
			const USceneComponent* SourceComponent = Binding.SourceComponent.Get();
			if (!SourceComponent)
			{
				AddMountDiagnostic(
					Context,
					TEXT("Mount.SourceMissing"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.SourceComponent"),
					TEXT("non-null scene component"),
					TEXT("null"),
					TEXT("为 Component 安装源指定有效的来源场景组件"),
					FString::Printf(TEXT("角色 %s 的组件安装源为空。"), *RoleName.ToString()));
				return false;
			}
			if (!Context.Owner || SourceComponent->GetOwner() != Context.Owner)
			{
				AddMountDiagnostic(
					Context,
					TEXT("Mount.WrongOwner"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.SourceComponent"),
					Context.Owner ? Context.Owner->GetName() : FString(TEXT("<null>")),
					SourceComponent->GetOwner() ? SourceComponent->GetOwner()->GetName() : FString(TEXT("<null>")),
					TEXT("让来源组件与载具组件属于同一个 Actor"),
					FString::Printf(TEXT("角色 %s 的组件安装源不属于载具 Owner。"), *RoleName.ToString()));
				return false;
			}
			const FTransform WorldTransform = SourceComponent->GetComponentTransform();
			if (!ConvertWorldToChassisLocal(Context.ChassisTransform, WorldTransform, OutLocalPose))
			{
				AddMountDiagnostic(
					Context,
					TEXT("Mount.InvalidTransform"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.SourceComponent"),
					TEXT("finite transform"),
					DescribeTransform(WorldTransform),
					TEXT("修正来源组件的变换，使其分量为有限值"),
					FString::Printf(TEXT("角色 %s 的组件安装位姿无法转换到底盘局部。"), *RoleName.ToString()));
				return false;
			}
			return true;
		}
		default:
			AddMountDiagnostic(
				Context,
				TEXT("Mount.UnsupportedSourceKind"),
				RoleName,
				ProviderStableId,
				TEXT("MountPose.SourceKind"),
				TEXT("ExplicitLocal|Socket|Component"),
				DescribeMountSourceKind(Binding.SourceKind),
				TEXT("把安装来源改为 ExplicitLocal、Socket 或 Component"),
				FString::Printf(TEXT("角色 %s 的安装来源种类不受支持。"), *RoleName.ToString()));
			return false;
		}
	}
}

using namespace CirrovaDefinitionDetail;

bool FCirrovaCompiledVehicleDefinition::HasErrors() const
{
	return FCirrovaDefinitionCompiler::HasError(Diagnostics);
}

bool FCirrovaDefinitionCompiler::HasError(const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics)
{
	for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diagnostics)
	{
		if (Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Error)
		{
			return true;
		}
	}
	return false;
}

bool FCirrovaDefinitionCompiler::ValidateStatic(
	const UCirrovaVehicleDefinition* Definition,
	TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics
)
{
	OutDiagnostics.Reset();
	if (!Definition)
	{
		AddDiagnostic(
			OutDiagnostics,
			nullptr,
			TEXT("Definition.Null"),
			TEXT("Definition"),
			TEXT("valid definition asset"),
			TEXT("null"),
			TEXT("指定有效的 UCirrovaVehicleDefinition 资产"),
			TEXT("载具定义为空，无法校验。"));
		return false;
	}

	TSet<FName> SeenInputContractNames;
	TMap<FName, ECirrovaInputContractValueType> ContractTypes;
	for (int32 InputIndex = 0; InputIndex < Definition->InputContract.Num(); ++InputIndex)
	{
		const FCirrovaInputContractEntry& Entry = Definition->InputContract[InputIndex];
		const FName NameField = MakeIndexedFieldName(TEXT("InputContract"), InputIndex, TEXT("Name"));
		if (!IsValidInputContractName(Entry.Name.ToString()))
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.InputContractInvalid"), NameField,
				TEXT("valid input name (non-empty, <= 128 chars, not None, no control characters)"),
				Entry.Name.ToString(), TEXT("为输入契约条目填写非空、合法且唯一的名称"),
				FString::Printf(TEXT("输入契约条目 %d 的名称无效。"), InputIndex));
		}
		else if (SeenInputContractNames.Contains(Entry.Name))
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.InputContractDuplicate"), NameField,
				TEXT("unique input name"), Entry.Name.ToString(),
				TEXT("移除重复的输入契约条目或改用唯一名称"),
				FString::Printf(TEXT("输入契约条目 %d 的名称 %s 重复。"), InputIndex, *Entry.Name.ToString()));
		}
		else
		{
			SeenInputContractNames.Add(Entry.Name);
			ContractTypes.Add(Entry.Name, Entry.Type);
		}

		const bool bValidInputType = DefIsValidInputContractValueType(Entry.Type);
		if (!bValidInputType)
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.InputContractInvalid"),
				MakeIndexedFieldName(TEXT("InputContract"), InputIndex, TEXT("Type")),
				TEXT("Bool|Int|Float|Vector2D|Vector3D"),
				FString::Printf(TEXT("%u"), static_cast<uint32>(static_cast<uint8>(Entry.Type))),
				TEXT("把输入类型设为 Bool、Int、Float、Vector2D 或 Vector3D"),
				FString::Printf(TEXT("输入契约条目 %d 的值类型枚举无效。"), InputIndex));
		}

		const FName DefaultScalarField = MakeIndexedFieldName(TEXT("InputContract"), InputIndex, TEXT("DefaultScalar"));
		if (!FMath::IsFinite(Entry.DefaultScalar))
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.InputContractInvalid"), DefaultScalarField,
				TEXT("finite scalar"), DescribeFloat(Entry.DefaultScalar), TEXT("把默认标量设为有限值"),
				FString::Printf(TEXT("输入契约条目 %d 的默认标量不是有限值。"), InputIndex));
		}

		if (bValidInputType)
		{
			switch (Entry.Type)
			{
			case ECirrovaInputContractValueType::Bool:
				break;
			case ECirrovaInputContractValueType::Int:
			case ECirrovaInputContractValueType::Float:
			{
				if (!FMath::IsFinite(Entry.MinValue) || !FMath::IsFinite(Entry.MaxValue) || Entry.MinValue > Entry.MaxValue)
				{
					AddDiagnostic(
						OutDiagnostics, Definition, TEXT("Definition.InputContractInvalid"),
						MakeIndexedFieldName(TEXT("InputContract"), InputIndex, TEXT("MinValue")),
						TEXT("finite MinValue <= MaxValue"),
						FString::Printf(TEXT("MinValue=%s, MaxValue=%s"), *DescribeFloat(Entry.MinValue), *DescribeFloat(Entry.MaxValue)),
						TEXT("修正输入范围使 MinValue 不大于 MaxValue"),
						FString::Printf(TEXT("输入契约条目 %d 的范围无效。"), InputIndex));
				}
				else if (FMath::IsFinite(Entry.DefaultScalar)
					&& (Entry.DefaultScalar < Entry.MinValue || Entry.DefaultScalar > Entry.MaxValue))
				{
					AddDiagnostic(
						OutDiagnostics, Definition, TEXT("Definition.InputContractInvalid"), DefaultScalarField,
						FString::Printf(TEXT("[%s, %s]"), *DescribeFloat(Entry.MinValue), *DescribeFloat(Entry.MaxValue)),
						DescribeFloat(Entry.DefaultScalar), TEXT("把默认标量改为范围内的有限值"),
						FString::Printf(TEXT("输入契约条目 %d 的默认值超出范围。"), InputIndex));
				}
				break;
			}
			case ECirrovaInputContractValueType::Vector2D:
			case ECirrovaInputContractValueType::Vector3D:
			{
				if (!DefIsFiniteVector(Entry.DefaultVector))
				{
					AddDiagnostic(
						OutDiagnostics, Definition, TEXT("Definition.InputContractInvalid"),
						MakeIndexedFieldName(TEXT("InputContract"), InputIndex, TEXT("DefaultVector")),
						TEXT("finite vector"), DescribeVector(Entry.DefaultVector), TEXT("把默认向量改为有限值"),
						FString::Printf(TEXT("输入契约条目 %d 的默认向量包含非有限分量。"), InputIndex));
				}
				break;
			}
			default:
				break;
			}
		}
	}

	const UCirrovaModuleGraph* Graph = Definition->ModuleGraph;
	if (!Graph)
	{
		AddDiagnostic(
			OutDiagnostics, Definition, TEXT("Definition.ModuleGraphMissing"), TEXT("ModuleGraph"),
			TEXT("valid module graph"), TEXT("null"), TEXT("在载具定义中配置模块图"),
			TEXT("载具定义缺少模块图。"));
		return false;
	}

	TMap<int64, const FCirrovaGraphModule*> NodeById;
	TSet<int64> SeenModuleIds;
	for (int32 ModuleIndex = 0; ModuleIndex < Graph->Modules.Num(); ++ModuleIndex)
	{
		const FCirrovaGraphModule& Node = Graph->Modules[ModuleIndex];
		const FName StableIdField = MakeIndexedFieldName(TEXT("ModuleGraph.Modules"), ModuleIndex, TEXT("StableId"));
		if (Node.StableId <= 0)
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.ModuleStableIdInvalid"), StableIdField,
				TEXT("positive module stable id"), FString::Printf(TEXT("%lld"), Node.StableId),
				TEXT("为模块节点设置正整数 StableId"), FString::Printf(TEXT("模块节点 %d 的 StableId 无效。"), ModuleIndex));
		}
		else if (SeenModuleIds.Contains(Node.StableId))
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.ModuleStableIdDuplicate"), StableIdField,
				TEXT("unique module stable id"), FString::Printf(TEXT("%lld"), Node.StableId),
				TEXT("为模块节点设置唯一 StableId"), FString::Printf(TEXT("模块节点 %d 的 StableId %lld 重复。"), ModuleIndex, Node.StableId));
		}
		else
		{
			SeenModuleIds.Add(Node.StableId);
			NodeById.Add(Node.StableId, &Node);
		}

		if (!Node.Module)
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.ModuleInstanceMissing"),
				MakeIndexedFieldName(TEXT("ModuleGraph.Modules"), ModuleIndex, TEXT("Module")),
				TEXT("valid module instance"), TEXT("null"), TEXT("为模块节点指定有效的模块类实例"),
				FString::Printf(TEXT("模块节点 %lld 缺少模块实例。"), Node.StableId));
			continue;
		}

		FString ContractError;
		if (!Node.Module->ValidateModuleContract(ContractError))
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.ModuleContractInvalid"),
				MakeIndexedFieldName(TEXT("ModuleGraph.Modules"), ModuleIndex, TEXT("Module")),
				TEXT("valid module contract"), ContractError,
				TEXT("修正模块类端口/角色槽/输出声明与物理策略"),
				FString::Printf(TEXT("模块节点 %lld（%s）契约无效：%s"),
					Node.StableId, *Node.Module->TypeId.ToString(), *ContractError));
		}

		for (int32 BindingIndex = 0; BindingIndex < Node.RoleBindings.Num(); ++BindingIndex)
		{
			const FCirrovaModuleRoleBinding& Binding = Node.RoleBindings[BindingIndex];
			const FName BindingField = MakeIndexedFieldName(TEXT("ModuleGraph.Modules"), ModuleIndex, TEXT("RoleBindings"));
			if (Binding.SlotName.IsNone()
				|| !Node.Module->RoleSlots.ContainsByPredicate([&Binding](const FCirrovaModuleRoleSlotDecl& Slot)
				{
					return Slot.SlotName == Binding.SlotName;
				}))
			{
				AddDiagnostic(
					OutDiagnostics, Definition, TEXT("Definition.RoleSlotUnknown"), BindingField,
					TEXT("declared role slot name"), Binding.SlotName.ToString(),
					TEXT("修正角色槽名或移除该绑定"),
					FString::Printf(TEXT("模块节点 %lld 的角色绑定槽 %s 不存在。"), Node.StableId, *Binding.SlotName.ToString()),
					Binding.RoleName);
			}
			if (!Binding.RoleName.IsNone() && !DefIsValidControlName(Binding.RoleName))
			{
				AddDiagnostic(
					OutDiagnostics, Definition, TEXT("Definition.RoleNameInvalid"), BindingField,
					TEXT("valid role name"), Binding.RoleName.ToString(),
					TEXT("修正角色名或留空使用默认角色名"),
					FString::Printf(TEXT("模块节点 %lld 的角色绑定名称 %s 无效。"), Node.StableId, *Binding.RoleName.ToString()),
					Binding.RoleName);
			}
		}
	}

	TSet<int64> SeenSourceIds;
	TSet<FName> SeenSourceChannels;
	for (int32 SourceIndex = 0; SourceIndex < Graph->Sources.Num(); ++SourceIndex)
	{
		const FCirrovaGraphSource& Source = Graph->Sources[SourceIndex];
		const FName SourceField = MakeIndexedFieldName(TEXT("ModuleGraph.Sources"), SourceIndex, TEXT("StableId"));
		if (Source.StableId <= 0 || SeenModuleIds.Contains(Source.StableId) || SeenSourceIds.Contains(Source.StableId))
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.SourceStableIdInvalid"), SourceField,
				TEXT("unique positive source stable id"), FString::Printf(TEXT("%lld"), Source.StableId),
				TEXT("为输入源节点分配唯一正整数 StableId"),
				FString::Printf(TEXT("输入源节点 %d 的 StableId %lld 无效或重复。"), SourceIndex, Source.StableId),
				NAME_None, ECirrovaRoleProviderKind::Wheel, Source.StableId);
		}
		else
		{
			SeenSourceIds.Add(Source.StableId);
		}
		if (!Source.Channel.IsNone() && SeenSourceChannels.Contains(Source.Channel))
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.SourceChannelDuplicate"),
				MakeIndexedFieldName(TEXT("ModuleGraph.Sources"), SourceIndex, TEXT("Channel")),
				TEXT("unique source channel"), Source.Channel.ToString(),
				TEXT("移除重复的输入源或改用唯一通道"),
				FString::Printf(TEXT("输入源通道 %s 重复。"), *Source.Channel.ToString()),
				NAME_None, ECirrovaRoleProviderKind::Wheel, Source.StableId);
		}
		else if (!Source.Channel.IsNone())
		{
			SeenSourceChannels.Add(Source.Channel);
		}
	}

	TSet<int64> SeenEdgeIds;
	TMap<FString, int32> EndpointConnectionCounts;
	for (int32 EdgeIndex = 0; EdgeIndex < Graph->Edges.Num(); ++EdgeIndex)
	{
		const FCirrovaGraphEdge& Edge = Graph->Edges[EdgeIndex];
		const FName EdgeField = MakeIndexedFieldName(TEXT("ModuleGraph.Edges"), EdgeIndex);
		if (Edge.StableId <= 0)
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.EdgeStableIdInvalid"), EdgeField,
				TEXT("positive edge stable id"), FString::Printf(TEXT("%lld"), Edge.StableId),
				TEXT("为连线设置正整数 StableId"), FString::Printf(TEXT("连线 %d 的 StableId 无效。"), EdgeIndex));
		}
		else if (SeenEdgeIds.Contains(Edge.StableId))
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.EdgeStableIdDuplicate"), EdgeField,
				TEXT("unique edge stable id"), FString::Printf(TEXT("%lld"), Edge.StableId),
				TEXT("为连线设置唯一 StableId"), FString::Printf(TEXT("连线 %d 的 StableId %lld 重复。"), EdgeIndex, Edge.StableId));
		}
		else
		{
			SeenEdgeIds.Add(Edge.StableId);
		}

		if (Edge.Source.NodeId == Edge.Target.NodeId)
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.EdgeSelfLoop"), EdgeField,
				TEXT("distinct source and target nodes"), FString::Printf(TEXT("%lld"), Edge.Source.NodeId),
				TEXT("连接不同节点"), FString::Printf(TEXT("连线 %lld 连接了同一节点。"), Edge.StableId));
		}

		FCirrovaModulePortDecl SourcePort;
		FCirrovaModulePortDecl TargetPort;
		bool bHasSourcePort = false;
		bool bHasTargetPort = false;
		const FCirrovaGraphModule* SourceNode = NodeById.FindRef(Edge.Source.NodeId);
		const FCirrovaGraphModule* TargetNode = NodeById.FindRef(Edge.Target.NodeId);
		if (Edge.Source.NodeId > 0 && !SourceNode)
		{
			const bool bIsSourceNode = Graph->Sources.ContainsByPredicate([&Edge](const FCirrovaGraphSource& Source)
			{
				return Source.StableId == Edge.Source.NodeId;
			});
			if (bIsSourceNode)
			{
				SourcePort.Name = FName(TEXT("Value"));
				SourcePort.Domain = CirrovaSimulation::EDomain::SignalScalar;
				SourcePort.Direction = CirrovaSimulation::EDirection::Output;
				SourcePort.MaxConnections = 64;
				bHasSourcePort = true;
				if (Edge.Source.Port != FName(TEXT("Value")))
				{
					AddDiagnostic(
						OutDiagnostics, Definition, TEXT("Definition.EdgePortMissing"), EdgeField,
						TEXT("Value"), Edge.Source.Port.ToString(),
						TEXT("把输入源的源端口设为 Value"),
						FString::Printf(TEXT("连线 %lld 的输入源端口 %s 无效。"), Edge.StableId, *Edge.Source.Port.ToString()));
				}
			}
			else
			{
				AddDiagnostic(
					OutDiagnostics, Definition, TEXT("Definition.EdgeEndpointMissing"), EdgeField,
					TEXT("existing source node"), FString::Printf(TEXT("%lld"), Edge.Source.NodeId),
					TEXT("修正连线源节点或恢复节点"),
					FString::Printf(TEXT("连线 %lld 的源节点 %lld 不存在。"), Edge.StableId, Edge.Source.NodeId));
			}
		}
		else if (SourceNode)
		{
			if (!SourceNode->Module)
			{
				AddDiagnostic(
					OutDiagnostics, Definition, TEXT("Definition.EdgeEndpointMissing"), EdgeField,
					TEXT("valid source module"), TEXT("null"), TEXT("为源节点指定模块实例"),
					FString::Printf(TEXT("连线 %lld 的源节点 %lld 缺少模块实例。"), Edge.StableId, Edge.Source.NodeId));
			}
			else if (const FCirrovaModulePortDecl* Port = FindPort(*SourceNode->Module, Edge.Source.Port))
			{
				if (!DefPortAllowsOutput(*Port))
				{
					AddDiagnostic(
						OutDiagnostics, Definition, TEXT("Definition.EdgeDirectionMismatch"), EdgeField,
						TEXT("Output|Bidirectional"), TEXT("Input"),
						TEXT("从模块输出或双向端口引出连线"),
						FString::Printf(TEXT("连线 %lld 的源端口 %s 不是输出端口。"), Edge.StableId, *Edge.Source.Port.ToString()));
				}
				else
				{
					SourcePort = *Port;
					bHasSourcePort = true;
				}
			}
			else
			{
				AddDiagnostic(
					OutDiagnostics, Definition, TEXT("Definition.EdgePortMissing"), EdgeField,
					TEXT("declared module port"), Edge.Source.Port.ToString(),
					TEXT("修正连线源端口"),
					FString::Printf(TEXT("连线 %lld 的源端口 %s 不存在。"), Edge.StableId, *Edge.Source.Port.ToString()));
			}
		}

		if (!TargetNode || !TargetNode->Module)
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.EdgeEndpointMissing"), EdgeField,
				TEXT("existing target module node"), FString::Printf(TEXT("%lld"), Edge.Target.NodeId),
				TEXT("修正连线目标节点或恢复节点"),
				FString::Printf(TEXT("连线 %lld 的目标节点 %lld 不存在或缺少模块实例。"), Edge.StableId, Edge.Target.NodeId));
		}
		else if (const FCirrovaModulePortDecl* Port = FindPort(*TargetNode->Module, Edge.Target.Port))
		{
			if (!DefPortAllowsInput(*Port))
			{
				AddDiagnostic(
					OutDiagnostics, Definition, TEXT("Definition.EdgeDirectionMismatch"), EdgeField,
					TEXT("Input|Bidirectional"), TEXT("Output"),
					TEXT("连接到模块输入或双向端口"),
					FString::Printf(TEXT("连线 %lld 的目标端口 %s 不是输入端口。"), Edge.StableId, *Edge.Target.Port.ToString()));
			}
			else
			{
				TargetPort = *Port;
				bHasTargetPort = true;
			}
		}
		else
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.EdgePortMissing"), EdgeField,
				TEXT("declared module port"), Edge.Target.Port.ToString(),
				TEXT("修正连线目标端口"),
				FString::Printf(TEXT("连线 %lld 的目标端口 %s 不存在。"), Edge.StableId, *Edge.Target.Port.ToString()));
		}

		if (bHasSourcePort && bHasTargetPort && SourcePort.Domain != TargetPort.Domain)
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.EdgeDomainMismatch"), EdgeField,
				TEXT("matching port domain"),
				FString::Printf(TEXT("%s != %s"), *DefDescribePortDomain(SourcePort.Domain), *DefDescribePortDomain(TargetPort.Domain)),
				TEXT("连接相同类型域的端口"),
				FString::Printf(TEXT("连线 %lld 的源端口与目标端口类型域不一致。"), Edge.StableId));
		}

		if (bHasSourcePort)
		{
			const FString Key = FString::Printf(TEXT("%lld:%s"), Edge.Source.NodeId, *Edge.Source.Port.ToString());
			int32& Count = EndpointConnectionCounts.FindOrAdd(Key);
			++Count;
			if (SourcePort.MaxConnections > 0 && Count > SourcePort.MaxConnections)
			{
				AddDiagnostic(
					OutDiagnostics, Definition, TEXT("Definition.EdgeCapacityExceeded"), EdgeField,
					FString::Printf(TEXT("<= %d connections"), SourcePort.MaxConnections), FString::FromInt(Count),
					TEXT("移除多余连线或提高端口连接容量"),
					FString::Printf(TEXT("端口 %lld.%s 的连接数超过容量。"), Edge.Source.NodeId, *Edge.Source.Port.ToString()));
			}
		}
		if (bHasTargetPort)
		{
			const FString Key = FString::Printf(TEXT("%lld:%s"), Edge.Target.NodeId, *Edge.Target.Port.ToString());
			int32& Count = EndpointConnectionCounts.FindOrAdd(Key);
			++Count;
			if (TargetPort.MaxConnections > 0 && Count > TargetPort.MaxConnections)
			{
				AddDiagnostic(
					OutDiagnostics, Definition, TEXT("Definition.EdgeCapacityExceeded"), EdgeField,
					FString::Printf(TEXT("<= %d connections"), TargetPort.MaxConnections), FString::FromInt(Count),
					TEXT("移除多余连线或提高端口连接容量"),
					FString::Printf(TEXT("端口 %lld.%s 的连接数超过容量。"), Edge.Target.NodeId, *Edge.Target.Port.ToString()));
			}
		}
	}

	for (int32 SourceIndex = 0; SourceIndex < Graph->Sources.Num(); ++SourceIndex)
	{
		const FCirrovaGraphSource& Source = Graph->Sources[SourceIndex];
		if (Source.Channel.IsNone()) { continue; }
		const FName SourceField = MakeIndexedFieldName(TEXT("ModuleGraph.Sources"), SourceIndex, TEXT("Channel"));
		if (const ECirrovaInputContractValueType* Type = ContractTypes.Find(Source.Channel))
		{
			if (*Type == ECirrovaInputContractValueType::Vector2D || *Type == ECirrovaInputContractValueType::Vector3D)
			{
				const FString TypeText = *Type == ECirrovaInputContractValueType::Vector2D
					? FString(TEXT("Vector2D")) : FString(TEXT("Vector3D"));
				AddDiagnostic(
					OutDiagnostics, Definition, TEXT("Definition.InputSourceTypeIncompatible"), SourceField,
					TEXT("Bool/Int/Float"), TypeText,
					TEXT("将输入契约条目改为 Bool/Int/Float 标量类型，或移除引用该通道的输入源"),
					FString::Printf(TEXT("模块图输入源通道 %s 的输入契约类型 %s 为向量，不能作为标量通道源。"),
						*Source.Channel.ToString(), *TypeText),
					NAME_None, ECirrovaRoleProviderKind::Wheel, Source.StableId);
			}
		}
		else
		{
			AddDiagnostic(
				OutDiagnostics, Definition, TEXT("Definition.InputSourceUnknown"), SourceField,
				TEXT("InputContract entry"), Source.Channel.ToString(),
				TEXT("在输入契约中添加该条目或修正输入源通道"),
				FString::Printf(TEXT("模块图输入源通道 %s 未在输入契约中声明。"), *Source.Channel.ToString()),
				NAME_None, ECirrovaRoleProviderKind::Wheel, Source.StableId);
		}
	}

	FCirrovaCompiledVehicleDefinition Derived;
	DeriveModuleTopology(Definition, Derived, OutDiagnostics, true);
	return !HasError(OutDiagnostics);
}

bool FCirrovaDefinitionCompiler::ResolveForInstance(
	const UCirrovaVehicleDefinition* Definition,
	const UCirrovaVehicleComponent* VehicleComponent,
	FCirrovaCompiledVehicleDefinition& OutCompiled
)
{
	OutCompiled = FCirrovaCompiledVehicleDefinition();

	TArray<FCirrovaDefinitionDiagnostic> StaticDiagnostics;
	ValidateStatic(Definition, StaticDiagnostics);
	OutCompiled.Diagnostics.Append(StaticDiagnostics);

	if (!VehicleComponent)
	{
		AddDiagnostic(
			OutCompiled.Diagnostics, Definition, TEXT("Mount.InstanceMissing"), TEXT("VehicleComponent"),
			TEXT("valid vehicle component instance"), TEXT("null"),
			TEXT("把载具定义解析到有效的载具组件实例"),
			TEXT("实例组件为空，无法解析安装位姿。"));
	}
	if (!Definition) { return false; }

	OutCompiled.ModuleGraph = Definition->ModuleGraph;
	OutCompiled.InputContract = Definition->InputContract;

	const UCirrovaModuleGraph* Graph = Definition->ModuleGraph;
	if (Graph)
	{
		for (const FCirrovaGraphModule& Node : Graph->Modules)
		{
			FCirrovaResolvedModuleInstance Instance;
			Instance.StableId = Node.StableId;
			Instance.Module = Node.Module.Get();
			Instance.TypeId = Node.Module ? Node.Module->TypeId : NAME_None;
			OutCompiled.ResolvedModules.Add(MoveTemp(Instance));
		}
	}

	DeriveModuleTopology(Definition, OutCompiled, OutCompiled.Diagnostics, false);
	if (!VehicleComponent) { return false; }

	TSet<FName> DeclaredRoles;
	TMap<FName, ECirrovaRoleType> DeclaredRoleTypes;
	for (const FCirrovaRoleDeclaration& Declaration : OutCompiled.RoleDeclarations)
	{
		if (!Declaration.RoleName.IsNone())
		{
			DeclaredRoles.Add(Declaration.RoleName);
			if (!DeclaredRoleTypes.Contains(Declaration.RoleName))
			{
				DeclaredRoleTypes.Add(Declaration.RoleName, Declaration.Type);
			}
		}
	}

	TSet<int64> GraphModuleStableIds;
	if (Graph)
	{
		for (const FCirrovaGraphModule& Node : Graph->Modules)
		{
			if (Node.StableId > 0) { GraphModuleStableIds.Add(Node.StableId); }
		}
	}

	TMap<FName, FCirrovaRoleProviderBinding> InstanceOverrideMap;
	TArray<FName> AcceptedOverrideOrder;
	TSet<FName> SeenInstanceRoles;
	for (int32 BindingIndex = 0; BindingIndex < VehicleComponent->RoleProviderBindings.Num(); ++BindingIndex)
	{
		const FCirrovaRoleProviderBinding& Binding = VehicleComponent->RoleProviderBindings[BindingIndex];
		if (Binding.RoleName.IsNone() || !DeclaredRoles.Contains(Binding.RoleName))
		{
			AddDiagnostic(
				OutCompiled.Diagnostics, Definition, TEXT("Definition.ProviderBindingWithoutDeclaration"),
				MakeIndexedFieldName(TEXT("RoleProviderBindings"), BindingIndex, TEXT("RoleName")),
				TEXT("declared role name"), TEXT("instance override"),
				TEXT("确保实例覆盖条目指向模块图派生的角色"),
				Binding.RoleName.IsNone()
					? FString(TEXT("实例提供者覆盖的角色名为空。"))
					: FString::Printf(TEXT("实例提供者覆盖的角色 %s 未在模块图派生角色中声明。"), *Binding.RoleName.ToString()),
				Binding.RoleName, Binding.ProviderKind, Binding.StableId);
		}
		bool bDuplicateOverride = false;
		if (!Binding.RoleName.IsNone())
		{
			if (SeenInstanceRoles.Contains(Binding.RoleName)) { bDuplicateOverride = true; }
			else { SeenInstanceRoles.Add(Binding.RoleName); }
		}
		if (bDuplicateOverride)
		{
			AddDiagnostic(
				OutCompiled.Diagnostics, Definition, TEXT("Definition.InstanceProviderDuplicate"),
				MakeIndexedFieldName(TEXT("RoleProviderBindings"), BindingIndex, TEXT("RoleName")),
				TEXT("at most one instance override per role"), Binding.RoleName.ToString(),
				TEXT("移除同角色多余的实例提供者覆盖"),
				FString::Printf(TEXT("角色 %s 存在多条实例提供者覆盖。"), *Binding.RoleName.ToString()),
				Binding.RoleName, Binding.ProviderKind, Binding.StableId);
		}
		const ECirrovaRoleType* DeclaredType = DeclaredRoleTypes.Find(Binding.RoleName);
		const bool bDeclaredTypeSupported = DeclaredType && CirrovaRoleContract::IsRoleTypeSupported(*DeclaredType);
		const bool bProviderKindAllowed = bDeclaredTypeSupported
			? CirrovaRoleContract::IsProviderKindAllowed(*DeclaredType, Binding.ProviderKind)
			: DefIsSupportedProviderKind(Binding.ProviderKind);
		if (!bProviderKindAllowed)
		{
			const FString ExpectedKinds = bDeclaredTypeSupported
				? DescribeAllowedProviderKinds(*DeclaredType) : FString(TEXT("Wheel/Module"));
			AddDiagnostic(
				OutCompiled.Diagnostics, Definition, TEXT("Definition.ProviderKindUnsupported"),
				MakeIndexedFieldName(TEXT("RoleProviderBindings"), BindingIndex, TEXT("ProviderKind")),
				ExpectedKinds, DescribeProviderKind(Binding.ProviderKind),
				FString::Printf(TEXT("把提供者种类设为角色类型允许的种类：%s"), *ExpectedKinds),
				FormatProviderKindUnsupportedMessage(Binding.RoleName, Binding.ProviderKind, DeclaredRoleTypes),
				Binding.RoleName, Binding.ProviderKind, Binding.StableId);
		}
		if (Binding.ProviderKind == ECirrovaRoleProviderKind::Wheel)
		{
			if (Binding.StableId < 0 || Binding.StableId > MAX_int32)
			{
				AddDiagnostic(
					OutCompiled.Diagnostics, Definition, TEXT("Definition.ProviderStableIdInvalid"),
					MakeIndexedFieldName(TEXT("RoleProviderBindings"), BindingIndex, TEXT("StableId")),
					TEXT("[0, 2147483647]"), FString::Printf(TEXT("%lld"), Binding.StableId),
					TEXT("把提供者稳定标识设为非负 32 位整数"),
					FString::Printf(TEXT("实例角色 %s 的提供者稳定标识超出有效范围。"), *Binding.RoleName.ToString()),
					Binding.RoleName, Binding.ProviderKind, Binding.StableId);
			}
		}
		else if (Binding.ProviderKind == ECirrovaRoleProviderKind::Module)
		{
			if (Binding.StableId <= 0)
			{
				AddDiagnostic(
					OutCompiled.Diagnostics, Definition, TEXT("Definition.ProviderStableIdInvalid"),
					MakeIndexedFieldName(TEXT("RoleProviderBindings"), BindingIndex, TEXT("StableId")),
					TEXT("positive module stable id (> 0)"), FString::Printf(TEXT("%lld"), Binding.StableId),
					TEXT("把模块提供者稳定标识设为模块图中的正整数节点标识"),
					FString::Printf(TEXT("实例角色 %s 的模块提供者稳定标识必须为正整数。"), *Binding.RoleName.ToString()),
					Binding.RoleName, Binding.ProviderKind, Binding.StableId);
			}
			else if (!GraphModuleStableIds.Contains(Binding.StableId))
			{
				AddDiagnostic(
					OutCompiled.Diagnostics, Definition, TEXT("Definition.ModuleProviderTargetMissing"),
					MakeIndexedFieldName(TEXT("RoleProviderBindings"), BindingIndex, TEXT("StableId")),
					TEXT("existing module node stable id in ModuleGraph"), FString::Printf(TEXT("%lld"), Binding.StableId),
					TEXT("在模块图中添加该 StableId 的模块节点或修正实例提供者覆盖"),
					FString::Printf(TEXT("实例角色 %s 的模块提供者稳定标识 %lld 未匹配模块图中的任何模块节点。"),
						*Binding.RoleName.ToString(), Binding.StableId),
					Binding.RoleName, Binding.ProviderKind, Binding.StableId);
			}
		}
		if (!Binding.RoleName.IsNone()
			&& DeclaredRoles.Contains(Binding.RoleName)
			&& !bDuplicateOverride
			&& !InstanceOverrideMap.Contains(Binding.RoleName))
		{
			InstanceOverrideMap.Add(Binding.RoleName, Binding);
			AcceptedOverrideOrder.Add(Binding.RoleName);
		}
	}

	const TArray<FCirrovaRoleProviderBinding> DerivedAssetBindings = OutCompiled.RoleProviderBindings;
	TArray<FCirrovaRoleProviderBinding> EffectiveBindings;
	TMap<FName, FCirrovaRoleProviderBinding> FinalBindingMap;
	TSet<FName> AddedRoles;
	for (const FCirrovaRoleProviderBinding& AssetBinding : DerivedAssetBindings)
	{
		const FName RoleName = AssetBinding.RoleName;
		if (RoleName.IsNone() || !DeclaredRoles.Contains(RoleName) || AddedRoles.Contains(RoleName)) { continue; }
		FCirrovaRoleProviderBinding EffectiveBinding = AssetBinding;
		if (const FCirrovaRoleProviderBinding* Override = InstanceOverrideMap.Find(RoleName))
		{
			EffectiveBinding = *Override;
		}
		EffectiveBindings.Add(EffectiveBinding);
		FinalBindingMap.Add(RoleName, EffectiveBinding);
		AddedRoles.Add(RoleName);
	}
	for (const FName& RoleName : AcceptedOverrideOrder)
	{
		if (RoleName.IsNone() || !DeclaredRoles.Contains(RoleName) || AddedRoles.Contains(RoleName)) { continue; }
		if (const FCirrovaRoleProviderBinding* Override = InstanceOverrideMap.Find(RoleName))
		{
			EffectiveBindings.Add(*Override);
			FinalBindingMap.Add(RoleName, *Override);
			AddedRoles.Add(RoleName);
		}
	}
	OutCompiled.RoleProviderBindings = EffectiveBindings;

	TSet<FName> CheckedRoles;
	for (const FCirrovaRoleDeclaration& Declaration : OutCompiled.RoleDeclarations)
	{
		const FName RoleName = Declaration.RoleName;
		if (RoleName.IsNone() || CheckedRoles.Contains(RoleName)) { continue; }
		CheckedRoles.Add(RoleName);
		if (AddedRoles.Contains(RoleName)) { continue; }
		bool bAlreadyReported = false;
		for (const FCirrovaDefinitionDiagnostic& Existing : OutCompiled.Diagnostics)
		{
			if (Existing.Code == FName(TEXT("Definition.RoleUnbound")) && Existing.RoleName == RoleName)
			{
				bAlreadyReported = true;
				break;
			}
		}
		if (bAlreadyReported) { continue; }
		AddDiagnostic(
			OutCompiled.Diagnostics, Definition, TEXT("Definition.RoleUnbound"), TEXT("RoleProviderBindings"),
			TEXT("one default or instance provider binding"), TEXT("none"),
			TEXT("检查模块图派生角色或实例组件提供者绑定"),
			FString::Printf(TEXT("角色 %s 已声明但没有最终提供者绑定。"), *RoleName.ToString()), RoleName);
	}

	const AActor* Owner = VehicleComponent->GetOwner();
	const USceneComponent* Chassis = Owner ? Owner->GetRootComponent() : nullptr;
	const FTransform ChassisTransform = Chassis ? Chassis->GetComponentTransform() : FTransform::Identity;
	FMountResolutionContext Context;
	Context.Definition = Definition;
	Context.VehicleComponent = VehicleComponent;
	Context.Owner = Owner;
	Context.ChassisTransform = ChassisTransform;
	Context.Diagnostics = &OutCompiled.Diagnostics;

	for (const FCirrovaRoleDeclaration& Declaration : OutCompiled.RoleDeclarations)
	{
		if (Declaration.RoleName.IsNone()) { continue; }
		const FCirrovaRoleProviderBinding* FinalBinding = FinalBindingMap.Find(Declaration.RoleName);
		if (!FinalBinding) { continue; }
		const FCirrovaGraphModule* ProviderNode = nullptr;
		if (Graph && FinalBinding->StableId > 0)
		{
			ProviderNode = Graph->Modules.FindByPredicate([FinalBinding](const FCirrovaGraphModule& Node)
			{
				return Node.StableId == FinalBinding->StableId;
			});
		}
		if (!ProviderNode || !IsFiniteTransform(ProviderNode->LocalTransform)) { continue; }
		OutCompiled.ResolvedRoleMountPoses.FindOrAdd(
			Declaration.RoleName,
			FTransform(ProviderNode->LocalTransform.GetRotation(), ProviderNode->LocalTransform.GetLocation(), FVector::OneVector));
	}

	TArray<bool> ConfigBound;
	ConfigBound.Init(false, OutCompiled.WheelConfigs.Num());
	TArray<FName> ConfigRoles;
	ConfigRoles.Init(NAME_None, OutCompiled.WheelConfigs.Num());
	TArray<FVector> ConfigLocations;
	ConfigLocations.Init(FVector::ZeroVector, OutCompiled.WheelConfigs.Num());

	TSet<FName> ResolvedRoleNames;
	for (const FCirrovaRoleDeclaration& Declaration : OutCompiled.RoleDeclarations)
	{
		if (Declaration.Type != ECirrovaRoleType::Wheel) { continue; }
		const FName RoleName = Declaration.RoleName;
		if (RoleName.IsNone() || ResolvedRoleNames.Contains(RoleName)) { continue; }
		ResolvedRoleNames.Add(RoleName);

		const FCirrovaRoleProviderBinding* FinalBinding = FinalBindingMap.Find(RoleName);
		const int64 ProviderStableId = FinalBinding ? FinalBinding->StableId : -1;

		TArray<int32> MountIndices;
		for (int32 MountIndex = 0; MountIndex < VehicleComponent->RoleMountBindings.Num(); ++MountIndex)
		{
			if (VehicleComponent->RoleMountBindings[MountIndex].RoleName == RoleName)
			{
				MountIndices.Add(MountIndex);
			}
		}

		FTransform LocalPose = FTransform::Identity;
		if (MountIndices.Num() > 1)
		{
			AddDiagnostic(
				OutCompiled.Diagnostics, Definition, TEXT("Mount.DuplicateBinding"), TEXT("MountPose"),
				TEXT("one mount binding"), FString::Printf(TEXT("%d bindings"), MountIndices.Num()),
				TEXT("移除重复的角色安装绑定"),
				FString::Printf(TEXT("角色 %s 存在多个安装绑定。"), *RoleName.ToString()),
				RoleName, ECirrovaRoleProviderKind::Wheel, ProviderStableId);
			continue;
		}
		if (MountIndices.Num() == 1)
		{
			if (!Owner || !Chassis)
			{
				AddDiagnostic(
					OutCompiled.Diagnostics, Definition, TEXT("Mount.InstanceMissing"), TEXT("Owner"),
					TEXT("actor owning the vehicle component"), TEXT("null"),
					TEXT("把载具组件挂载到包含底盘根组件的 Actor"),
					TEXT("载具组件缺少所属 Actor 或底盘根组件，无法解析安装绑定。"));
				continue;
			}
			if (!IsFiniteTransform(ChassisTransform))
			{
				AddDiagnostic(
					OutCompiled.Diagnostics, Definition, TEXT("Mount.InvalidTransform"), TEXT("ChassisTransform"),
					TEXT("finite transform"), DescribeTransform(ChassisTransform),
					TEXT("把底盘根组件的世界变换修正为有限值"),
					TEXT("底盘根组件变换包含非有限分量。"));
				continue;
			}
			if (!ResolveMountBinding(Context, RoleName, ProviderStableId, VehicleComponent->RoleMountBindings[MountIndices[0]], LocalPose))
			{
				continue;
			}
		}
		else
		{
			// 未显式配置安装绑定时，由提供者模块节点的 LocalTransform 得到底盘局部静止位姿。
			const FCirrovaGraphModule* ProviderNode = nullptr;
			if (Graph && ProviderStableId > 0)
			{
				ProviderNode = Graph->Modules.FindByPredicate([ProviderStableId](const FCirrovaGraphModule& Node)
				{
					return Node.StableId == ProviderStableId;
				});
			}
			if (!ProviderNode)
			{
				AddDiagnostic(
					OutCompiled.Diagnostics, Definition, TEXT("Mount.BindingMissing"), TEXT("MountPose"),
					TEXT("module node with LocalTransform"), TEXT("none"),
					TEXT("为角色提供模块提供者或显式安装绑定"),
					FString::Printf(TEXT("角色 %s 缺少安装来源。"), *RoleName.ToString()),
					RoleName, ECirrovaRoleProviderKind::Wheel, ProviderStableId);
				continue;
			}
			const FTransform& NodeTransform = ProviderNode->LocalTransform;
			if (!IsFiniteTransform(NodeTransform))
			{
				AddDiagnostic(
					OutCompiled.Diagnostics, Definition, TEXT("Mount.InvalidTransform"), TEXT("ModuleGraph.Modules.LocalTransform"),
					TEXT("finite transform"), DescribeTransform(NodeTransform),
					TEXT("把模块节点 LocalTransform 改为有限值"),
					FString::Printf(TEXT("角色 %s 的提供者节点位姿包含非有限分量。"), *RoleName.ToString()),
					RoleName, ECirrovaRoleProviderKind::Wheel, ProviderStableId);
				continue;
			}
			LocalPose = FTransform(NodeTransform.GetRotation(), NodeTransform.GetLocation(), FVector::OneVector);
		}

		OutCompiled.ResolvedRoleMountPoses.Add(RoleName, LocalPose);
		if (!FinalBinding) { continue; }
		if (FinalBinding->ProviderKind != ECirrovaRoleProviderKind::Wheel) { continue; }
		if (FinalBinding->StableId < 0 || FinalBinding->StableId > MAX_int32) { continue; }

		const int32 ConfigIndex = FindWheelConfigIndexByStableId(OutCompiled.WheelConfigs, FinalBinding->StableId);
		if (ConfigIndex == INDEX_NONE)
		{
			AddDiagnostic(
				OutCompiled.Diagnostics, Definition, TEXT("Definition.ProviderTargetMissing"), TEXT("ProviderStableId"),
				TEXT("derived wheel config stable id"), FString::Printf(TEXT("%lld"), FinalBinding->StableId),
				TEXT("修正提供者绑定或恢复对应 StableId 的 Wheel 模块"),
				FString::Printf(TEXT("角色 %s 的提供者稳定标识 %lld 未匹配任何派生轮配置。"),
					*RoleName.ToString(), FinalBinding->StableId),
				RoleName, FinalBinding->ProviderKind, FinalBinding->StableId);
			continue;
		}
		if (!ConfigBound.IsValidIndex(ConfigIndex)) { continue; }
		const FVector LocalLocation = LocalPose.GetLocation();
		if (!ConfigBound[ConfigIndex])
		{
			ConfigBound[ConfigIndex] = true;
			ConfigRoles[ConfigIndex] = RoleName;
			ConfigLocations[ConfigIndex] = LocalLocation;
		}
		else if (FVector::DistSquared(ConfigLocations[ConfigIndex], LocalLocation) > 1.0e-3 * 1.0e-3)
		{
			AddDiagnostic(
				OutCompiled.Diagnostics, Definition, TEXT("Mount.ProviderConflict"), TEXT("MountLocation"),
				FString::Printf(TEXT("consistent mount location with role %s (%s)"),
					*ConfigRoles[ConfigIndex].ToString(), *DescribeVector(ConfigLocations[ConfigIndex])),
				DescribeVector(LocalLocation),
				TEXT("为共享同一轮配置的角色提供一致安装位姿或为每个角色分配独立角色名"),
				FString::Printf(TEXT("角色 %s 复用轮配置 %d 但安装位置与角色 %s 不一致。"),
					*RoleName.ToString(), ConfigIndex, *ConfigRoles[ConfigIndex].ToString()),
				RoleName, FinalBinding->ProviderKind, FinalBinding->StableId);
		}
		OutCompiled.WheelConfigs[ConfigIndex].MountLocation = LocalLocation;
	}

	OutCompiled.DriveLayout = ComputeDriveLayout(OutCompiled);
	OutCompiled.ContentSignature = ComputeContentSignature(Graph, OutCompiled.InputContract);
	return !HasError(OutCompiled.Diagnostics);
}
