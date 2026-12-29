#include "CirrovaAuthoring.h"

#include "CirrovaContainerSimulator.h"
#include "CirrovaContainerUnits.h"
#include "CirrovaDefinitionCompiler.h"
#include "CirrovaGameplayBehavior.h"
#include "CirrovaLog.h"
#include "CirrovaModuleAssembly.h"
#include "CirrovaObservation.h"
#include "CirrovaPresentationBinding.h"
#include "CirrovaVehicleTopology.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Dom/JsonObject.h"
#include "HAL/FileManager.h"
#include "JsonObjectConverter.h"
#include "Misc/FileHelper.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Misc/Paths.h"
#include "UObject/Package.h"
#include "UObject/UObjectIterator.h"

namespace
{
	FString JoinNameList(const TArray<FName>& Names)
	{
		TArray<FString> Parts;
		for (const FName Name : Names) { Parts.Add(Name.ToString()); }
		return FString::Join(Parts, TEXT(", "));
	}

	FString SeverityText(const ECirrovaDefinitionDiagnosticSeverity Severity)
	{
		switch (Severity)
		{
		case ECirrovaDefinitionDiagnosticSeverity::Info: return TEXT("信息");
		case ECirrovaDefinitionDiagnosticSeverity::Warning: return TEXT("警告");
		default: return TEXT("错误");
		}
	}

	FString DescribeRoleUnit(const ECirrovaRoleValueUnit Unit)
	{
		switch (Unit)
		{
		case ECirrovaRoleValueUnit::Degrees: return TEXT("度");
		case ECirrovaRoleValueUnit::Radians: return TEXT("弧度");
		case ECirrovaRoleValueUnit::Meters: return TEXT("米");
		case ECirrovaRoleValueUnit::Bool: return TEXT("布尔");
		default: return TEXT("无");
		}
	}

	FString DescribeRoleFieldName(const ECirrovaRoleField Field)
	{
		switch (Field)
		{
		case ECirrovaRoleField::Validity: return TEXT("Validity");
		case ECirrovaRoleField::SteerAngle: return TEXT("SteerAngle");
		case ECirrovaRoleField::SpinAngle: return TEXT("SpinAngle");
		case ECirrovaRoleField::Travel: return TEXT("Travel");
		case ECirrovaRoleField::InContact: return TEXT("InContact");
		default: return TEXT("Unknown");
		}
	}

	FString DescribeObservationKind(const CirrovaTopology::EObservationKind Kind)
	{
		switch (Kind)
		{
		case CirrovaTopology::EObservationKind::RotationalOmega: return TEXT("角速度 (rad/s)");
		case CirrovaTopology::EObservationKind::RotationalAngle: return TEXT("转角 (rad)");
		case CirrovaTopology::EObservationKind::ScalarSignal: return TEXT("标量信号 (无单位)");
		default: return TEXT("未知");
		}
	}

	FString DescribeCollisionMode(const ECirrovaBindingCollisionMode Mode)
	{
		switch (Mode)
		{
		case ECirrovaBindingCollisionMode::Suppress: return TEXT("Suppress（抑制碰撞）");
		case ECirrovaBindingCollisionMode::None: return TEXT("None（不处理）");
		default: return TEXT("Auto（轮目标自动抑制/模块不处理）");
		}
	}

	FString DescribeCollisionEnabled(const TEnumAsByte<ECollisionEnabled::Type> Mode)
	{
		switch (Mode.GetValue())
		{
		case ECollisionEnabled::NoCollision: return TEXT("NoCollision");
		case ECollisionEnabled::QueryOnly: return TEXT("QueryOnly");
		case ECollisionEnabled::PhysicsOnly: return TEXT("PhysicsOnly");
		case ECollisionEnabled::QueryAndPhysics: return TEXT("QueryAndPhysics");
		default: return TEXT("Unknown");
		}
	}

	FString DescribeWheelStableId(const FCirrovaWheelConfig& Config, const int32 Index)
	{
		return Config.StableId >= 0 ? FString::FromInt(Config.StableId) : FString::Printf(TEXT("index:%d"), Index);
	}

	int32 ResolveLegacyWheelStableId(const FCirrovaWheelConfig& Config, const int32 Index)
	{
		return Config.StableId >= 0 ? Config.StableId : Index;
	}

	CirrovaAuthoring::FCirrovaAuthoringDiagnostic MakeDiagnostic(
		const ECirrovaDefinitionDiagnosticSeverity Severity,
		const FName Code,
		const FString& Message
	)
	{
		CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic;
		Diagnostic.Severity = Severity;
		Diagnostic.Code = Code;
		Diagnostic.Message = Message;
		return Diagnostic;
	}

	FString SerializeRolesAndBindings(const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot)
	{
		FString Text;
		for (const FCirrovaRoleDeclaration& Decl : Snapshot.RoleDeclarations)
		{
			Text += FString::Printf(TEXT("role %s type=%d\n"), *Decl.RoleName.ToString(), static_cast<int32>(Decl.Type));
		}
		for (const FCirrovaRoleProviderBinding& Binding : Snapshot.RoleProviderBindings)
		{
			Text += FString::Printf(TEXT("provider %s kind=%d stable=%lld\n"),
				*Binding.RoleName.ToString(), static_cast<int32>(Binding.ProviderKind), Binding.StableId);
		}
		for (int32 Index = 0; Index < Snapshot.WheelConfigs.Num(); ++Index)
		{
			const FCirrovaWheelConfig& Wheel = Snapshot.WheelConfigs[Index];
			Text += FString::Printf(TEXT("wheel[%d] stable=%d mount=(%.3f,%.3f,%.3f) radius=%.3f width=%.3f steer=%d\n"),
				Index, Wheel.StableId, Wheel.MountLocation.X, Wheel.MountLocation.Y, Wheel.MountLocation.Z,
				Wheel.Radius, Wheel.WheelWidth, Wheel.bSteerable ? 1 : 0);
		}
		for (int32 Index = 0; Index < Snapshot.Axles.Num(); ++Index)
		{
			const FCirrovaAxleConfig& Axle = Snapshot.Axles[Index];
			Text += FString::Printf(TEXT("axle[%d] stable=%d driven=%d\n"),
				Index, Axle.StableId, Axle.bDriven ? 1 : 0);
		}
		return Text;
	}

	bool ParsePrefixedStableId(const FString& Key, const TCHAR* Prefix, int64& OutId)
	{
		const FString PrefixText(Prefix);
		if (!Key.StartsWith(PrefixText)) { return false; }
		const FString Tail = Key.Mid(PrefixText.Len());
		if (Tail.IsEmpty()) { return false; }
		for (const TCHAR Ch : Tail)
		{
			if (!FChar::IsDigit(Ch)) { return false; }
		}
		OutId = FCString::Strtoui64(*Tail, nullptr, 10);
		return OutId >= 0;
	}


	void AddValidationDiagnostic(
		TArray<CirrovaAuthoring::FCirrovaAuthoringDiagnostic>& Diagnostics,
		const ECirrovaDefinitionDiagnosticSeverity Severity,
		const FName Code,
		const FString& Message
	)
	{
		Diagnostics.Add(MakeDiagnostic(Severity, Code, Message));
	}

	bool IsForbiddenToken(const FString& Text, FString& OutToken)
	{
		static const TCHAR* Tokens[] = {
			TEXT("FCirrovaModulePlan"),
			TEXT("FCirrovaBoundEffector"),
			TEXT("FCirrovaModuleExecutor"),
			TEXT("FSimulator"),
			TEXT("FPortId"),
			TEXT("FNodeId"),
			TEXT("UEdGraphNode"),
			TEXT("UEdGraph"),
			TEXT("EdGraphNode"),
			TEXT("EditorGraph"),
			TEXT("module_plan"),
			TEXT("bound_effector"),
			TEXT("module_executor"),
			TEXT("port_id"),
			TEXT("node_id_runtime"),
		};
		for (const TCHAR* Token : Tokens)
		{
			if (Text.Contains(Token, ESearchCase::CaseSensitive))
			{
				OutToken = Token;
				return true;
			}
		}
		return false;
	}

	FString EscapeForJson(const FString& In)
	{
		FString Out = In;
		Out.ReplaceInline(TEXT("\\"), TEXT("\\\\"));
		Out.ReplaceInline(TEXT("\""), TEXT("\\\""));
		Out.ReplaceInline(TEXT("\r"), TEXT("\\r"));
		Out.ReplaceInline(TEXT("\n"), TEXT("\\n"));
		Out.ReplaceInline(TEXT("\t"), TEXT("\\t"));
		return Out;
	}

	FString BuildModuleGraphCanonical(const FCirrovaModuleGraphDocument& Document, FString& OutError)
	{
		FString Json;
		if (Document.ToJson(Json, OutError))
		{
			return Json;
		}
		return FString();
	}

	FString BuildControlGraphCanonical(const FCirrovaControlGraphDocument& Document, FString& OutError)
	{
		FString Json;
		if (Document.ToJson(Json, OutError))
		{
			return Json;
		}
		return FString();
	}

	bool IsDefinitionSnapshotEmptyGraph(const FCirrovaModuleGraphDocument& Graph)
	{
		return Graph.Sources.IsEmpty() && Graph.Modules.IsEmpty() && Graph.Edges.IsEmpty() && Graph.Anchors.IsEmpty();
	}
}

namespace CirrovaAuthoring
{
	FCirrovaAuthoringDiagnostic Diagnostics::MakeError(const FName Code, const FString& Message)
	{
		return MakeDiagnostic(ECirrovaDefinitionDiagnosticSeverity::Error, Code, Message);
	}

	FCirrovaAuthoringDiagnostic Diagnostics::MakeWarning(const FName Code, const FString& Message)
	{
		return MakeDiagnostic(ECirrovaDefinitionDiagnosticSeverity::Warning, Code, Message);
	}

	FCirrovaAuthoringDiagnostic Diagnostics::MakeInfo(const FName Code, const FString& Message)
	{
		return MakeDiagnostic(ECirrovaDefinitionDiagnosticSeverity::Info, Code, Message);
	}

	void Diagnostics::AppendConverted(
		TArray<FCirrovaAuthoringDiagnostic>& Out,
		const TArray<FCirrovaDefinitionDiagnostic>& In
	)
	{
		for (const FCirrovaDefinitionDiagnostic& Source : In)
		{
			FCirrovaAuthoringDiagnostic Diagnostic;
			Diagnostic.Severity = Source.Severity;
			Diagnostic.Code = Source.Code;
			Diagnostic.Message = Source.Message;
			Diagnostic.Expected = Source.Expected;
			Diagnostic.Actual = Source.Actual;
			Diagnostic.SuggestedAction = Source.SuggestedAction;
			Diagnostic.AssetPath = Source.AssetPath;
			Diagnostic.RoleName = Source.RoleName;
			Out.Add(MoveTemp(Diagnostic));
		}
	}

	bool Diagnostics::HasError(const TArray<FCirrovaAuthoringDiagnostic>& Diagnostics)
	{
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.IsError()) { return true; }
		}
		return false;
	}

	FString Diagnostics::JoinText(const TArray<FCirrovaAuthoringDiagnostic>& Diagnostics, const TCHAR* Separator)
	{
		TArray<FString> Lines;
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : Diagnostics)
		{
			Lines.Add(Diagnostic.ToText());
		}
		return FString::Join(Lines, Separator);
	}

	FString FCirrovaAuthoringDiagnostic::ToText() const
	{
		FString Location;
		if (NodeId > 0) { Location += FString::Printf(TEXT(" 节点=%lld"), NodeId); }
		if (EdgeId > 0) { Location += FString::Printf(TEXT(" 边=%lld"), EdgeId); }
		if (!PortName.IsNone()) { Location += FString::Printf(TEXT(" 端口=%s"), *PortName.ToString()); }
		if (!RoleName.IsNone()) { Location += FString::Printf(TEXT(" 角色=%s"), *RoleName.ToString()); }
		if (!ChannelName.IsNone()) { Location += FString::Printf(TEXT(" 通道=%s"), *ChannelName.ToString()); }
		if (!AssetPath.IsEmpty()) { Location += FString::Printf(TEXT(" 资产=%s"), *AssetPath); }
		FString Text = FString::Printf(TEXT("[%s] %s%s: %s"),
			*SeverityText(Severity), *Code.ToString(), *Location, *Message);
		if (!Expected.IsEmpty() || !Actual.IsEmpty())
		{
			Text += FString::Printf(TEXT("（预期：%s；实际：%s）"), *Expected, *Actual);
		}
		if (!SuggestedAction.IsEmpty())
		{
			Text += FString::Printf(TEXT(" 建议：%s"), *SuggestedAction);
		}
		return Text;
	}

	FString DescribeExecutionClass(const CirrovaContainer::EExecutionClass Class)
	{
		switch (Class)
		{
		case CirrovaContainer::EExecutionClass::Signal: return TEXT("Signal（信号）");
		case CirrovaContainer::EExecutionClass::Drivetrain1D: return TEXT("Drivetrain1D（一维传动/轴）");
		case CirrovaContainer::EExecutionClass::SpatialJoint: return TEXT("SpatialJoint（空间关节）");
		case CirrovaContainer::EExecutionClass::Effector: return TEXT("Effector（效应器）");
		case CirrovaContainer::EExecutionClass::Constraint: return TEXT("Constraint（约束）");
		case CirrovaContainer::EExecutionClass::Substance: return TEXT("Substance（物质）");
		case CirrovaContainer::EExecutionClass::Presentation: return TEXT("Presentation（表现）");
		case CirrovaContainer::EExecutionClass::Composite: return TEXT("Composite（复合）");
		default: return TEXT("Unknown");
		}
	}

	FString DescribeDomain(const CirrovaContainer::EDomain Domain)
	{
		switch (Domain)
		{
		case CirrovaContainer::EDomain::Rotational1D: return TEXT("Rotational1D（一维旋转轴）");
		case CirrovaContainer::EDomain::Spatial6DoF: return TEXT("Spatial6DoF（空间六自由度变换）");
		case CirrovaContainer::EDomain::SignalScalar: return TEXT("SignalScalar（标量信号）");
		default: return TEXT("未知类型域");
		}
	}

	FString DescribeDirection(const CirrovaContainer::EDirection Direction)
	{
		switch (Direction)
		{
		case CirrovaContainer::EDirection::Input: return TEXT("输入 (Input)");
		case CirrovaContainer::EDirection::Output: return TEXT("输出 (Output)");
		case CirrovaContainer::EDirection::Bidirectional: return TEXT("双向 (Bidirectional)");
		default: return TEXT("未知方向");
		}
	}

	FString DescribeOutputUnit(const ECirrovaOutputUnit Unit)
	{
		switch (Unit)
		{
		case ECirrovaOutputUnit::Radians: return TEXT("rad（弧度）");
		case ECirrovaOutputUnit::RadiansPerSecond: return TEXT("rad/s（弧度/秒）");
		case ECirrovaOutputUnit::Degrees: return TEXT("deg（度）");
		case ECirrovaOutputUnit::DegreesPerSecond: return TEXT("deg/s（度/秒）");
		case ECirrovaOutputUnit::Meters: return TEXT("m（米）");
		case ECirrovaOutputUnit::MetersPerSecond: return TEXT("m/s（米/秒）");
		case ECirrovaOutputUnit::Newtons: return TEXT("N（牛顿）");
		case ECirrovaOutputUnit::NewtonMeters: return TEXT("N·m（牛·米）");
		case ECirrovaOutputUnit::Bool: return TEXT("布尔");
		case ECirrovaOutputUnit::Pascals: return TEXT("Pa（帕斯卡）");
		case ECirrovaOutputUnit::CubicMeters: return TEXT("m³（立方米）");
		case ECirrovaOutputUnit::Liters: return TEXT("L（升）");
		case ECirrovaOutputUnit::CubicMetersPerSecond: return TEXT("m³/s（立方米/秒）");
		case ECirrovaOutputUnit::LitersPerSecond: return TEXT("L/s（升/秒）");
		case ECirrovaOutputUnit::Watts: return TEXT("W（瓦特）");
		default: return TEXT("无单位");
		}
	}

	FString DescribeSamplePhase(const ECirrovaSamplePhase Phase)
	{
		switch (Phase)
		{
		case ECirrovaSamplePhase::PreSolveInput: return TEXT("PreSolveInput（步前输入/命令）");
		case ECirrovaSamplePhase::PostSolveResult: return TEXT("PostSolveResult（步后结果）");
		case ECirrovaSamplePhase::PresentationInterpolated: return TEXT("PresentationInterpolated（表现插值）");
		default: return TEXT("未知阶段");
		}
	}

	FString DescribeHostCapabilities(const uint64 Capabilities)
	{
		struct FCapabilityName { uint64 Bit; const TCHAR* Name; };
		static const FCapabilityName Names[] = {
			{ CirrovaHostCapability::EffectorForce, TEXT("EffectorForce（效应器作用力）") },
			{ CirrovaHostCapability::EffectorImpulse, TEXT("EffectorImpulse（效应器冲量）") },
			{ CirrovaHostCapability::NativeSuspension, TEXT("NativeSuspension（原生悬挂）") },
			{ CirrovaHostCapability::TireConstraint, TEXT("TireConstraint（轮胎约束）") },
			{ CirrovaHostCapability::NativeConstraint, TEXT("NativeConstraint（原生约束）") },
			{ CirrovaHostCapability::ContactQuery, TEXT("ContactQuery（接触查询）") },
			{ CirrovaHostCapability::Drivetrain1D, TEXT("Drivetrain1D（一维传动/轴负载）") },
		};
		TArray<FString> Parts;
		for (const FCapabilityName& Entry : Names)
		{
			if ((Capabilities & Entry.Bit) != 0) { Parts.Add(Entry.Name); }
		}
		return Parts.IsEmpty() ? TEXT("无宿主能力") : FString::Join(Parts, TEXT("; "));
	}

	FString DescribeGameplayCapabilities(const uint32 Capabilities)
	{
		struct FCapabilityName { uint32 Bit; const TCHAR* Name; };
		static const FCapabilityName Names[] = {
			{ CirrovaGameplayCapability::Observation, TEXT("Observation（只读观察）") },
			{ CirrovaGameplayCapability::ContinuousControl, TEXT("ContinuousControl（持续控制）") },
			{ CirrovaGameplayCapability::DiscreteAction, TEXT("DiscreteAction（离散动作）") },
			{ CirrovaGameplayCapability::ProjectCall, TEXT("ProjectCall（项目接口调用）") },
			{ CirrovaGameplayCapability::RadialDamage, TEXT("RadialDamage（径向伤害）") },
			{ CirrovaGameplayCapability::RadialImpulse, TEXT("RadialImpulse（径向冲量）") },
			{ CirrovaGameplayCapability::PredictionCompatible, TEXT("PredictionCompatible（预测兼容通道）") },
		};
		TArray<FString> Parts;
		for (const FCapabilityName& Entry : Names)
		{
			if ((Capabilities & Entry.Bit) != 0) { Parts.Add(Entry.Name); }
		}
		return Parts.IsEmpty() ? TEXT("无玩法能力") : FString::Join(Parts, TEXT("; "));
	}

	FString FCirrovaPortTypeInfo::Describe() const
	{
		return FString::Printf(
			TEXT("端口 %s | 方向：%s | 类型域：%s | 容量：%d | 单位：%s | 必需：%s | 禁止：%s | %s"),
			*Name.ToString(),
			*DirectionText,
			*DomainText,
			MaxConnections,
			*UnitText,
			bRequiredByMode ? TEXT("是（模式要求）") : TEXT("否（可选）"),
			bForbiddenByMode ? TEXT("是（模式禁止）") : TEXT("否"),
			*Semantics
		);
	}

	FString FCirrovaModeTypeInfo::Describe() const
	{
		TArray<FString> Required; for (const FName Name : RequiredPorts) { Required.Add(Name.ToString()); }
		TArray<FString> Forbidden; for (const FName Name : ForbiddenPorts) { Forbidden.Add(Name.ToString()); }
		return FString::Printf(
			TEXT("模式 %u（优先级 %d）| 类别掩码：0x%X | 需要宿主能力：%s | 必需端口：[%s] | 禁止端口：[%s]"),
			ModeId, Priority, ClassMask, *DescribeHostCapabilities(RequiredCapabilities),
			*FString::Join(Required, TEXT(", ")), *FString::Join(Forbidden, TEXT(", "))
		);
	}

	FString FCirrovaParameterTypeInfo::RangeText() const
	{
		return FString::Printf(TEXT("%s%g, %g%s"), bExclusiveMin ? TEXT("(") : TEXT("["),
			MinValue, MaxValue, bExclusiveMax ? TEXT(")") : TEXT("]"));
	}

	FString FCirrovaParameterTypeInfo::Describe() const
	{
		return FString::Printf(TEXT("参数 %s | 默认=%g | 范围=%s | 单位=%s | %s"),
			*Name.ToString(), DefaultValue, *RangeText(), *Unit, *Description);
	}

	FString FCirrovaOutputTypeInfo::Describe() const
	{
		return FString::Printf(TEXT("输出 %s | 阶段：%s | 单位：%s | 连续=%s | 需连接=%s | %s"),
			*Key.ToString(), *DescribeSamplePhase(Phase), *DescribeOutputUnit(Unit),
			bContinuous ? TEXT("是") : TEXT("否"), bRequiresConnection ? TEXT("是") : TEXT("否"), *Semantics);
	}

	FString FCirrovaModuleTypeInfo::Describe() const
	{
		FString Text = FString::Printf(TEXT("模块类型 %s（GraphTypeId=%llu，执行类别：%s）\n"),
			*TypeId.ToString(), GraphTypeId, *ExecutionClassText);
		for (const FCirrovaPortTypeInfo& Port : Ports) { Text += TEXT("  ") + Port.Describe() + TEXT("\n"); }
		for (const FCirrovaModeTypeInfo& Mode : Modes) { Text += TEXT("  ") + Mode.Describe() + TEXT("\n"); }
		for (const FCirrovaParameterTypeInfo& Parameter : Parameters) { Text += TEXT("  ") + Parameter.Describe() + TEXT("\n"); }
		for (const FCirrovaOutputTypeInfo& Output : Outputs) { Text += TEXT("  ") + Output.Describe() + TEXT("\n"); }
		return Text;
	}

	FCirrovaModuleTypeInfo BuildModuleTypeInfo(const FCirrovaModuleTypeDescriptor& Descriptor)
	{
		FCirrovaModuleTypeInfo Info;
		Info.TypeId = Descriptor.TypeId;
		Info.GraphTypeId = Descriptor.GraphTypeId;
		Info.ExecutionClass = Descriptor.ExecutionClass;
		Info.ExecutionClassText = DescribeExecutionClass(Descriptor.ExecutionClass);
		for (int32 PortIndex = 0; PortIndex < Descriptor.Ports.Num(); ++PortIndex)
		{
			const FCirrovaPortSchema& Port = Descriptor.Ports[PortIndex];
			FCirrovaPortTypeInfo PortInfo;
			PortInfo.Name = Port.Name;
			PortInfo.Domain = Port.Domain;
			PortInfo.Direction = Port.Direction;
			PortInfo.MaxConnections = Port.MaxConnections;
			PortInfo.DirectionText = DescribeDirection(Port.Direction);
			PortInfo.DomainText = DescribeDomain(Port.Domain);
			if (Port.Domain == CirrovaContainer::EDomain::SignalScalar)
			{
				PortInfo.UnitText = TEXT("标量 [0,1]（无单位）");
				PortInfo.Semantics = TEXT("控制/触发信号输入或输出，按标量域连接");
			}
			else if (Port.Domain == CirrovaContainer::EDomain::Rotational1D)
			{
				PortInfo.UnitText = TEXT("角速度 rad/s / 扭矩 N·m / 转角 rad（轴连接）");
				PortInfo.Semantics = TEXT("一维旋转轴端口；锚点或动力源可作为轴源，模块接收轴负载/转速");
			}
			else
			{
				PortInfo.UnitText = DescribeDomain(Port.Domain);
				PortInfo.Semantics = TEXT("按类型域连接");
			}
			for (const FCirrovaModeSchema& Mode : Descriptor.Modes)
			{
				if (Mode.RequiredPorts.Contains(PortIndex)) { PortInfo.bRequiredByMode = true; }
				if (Mode.ForbiddenPorts.Contains(PortIndex)) { PortInfo.bForbiddenByMode = true; }
			}
			Info.Ports.Add(MoveTemp(PortInfo));
		}
		for (const FCirrovaModeSchema& Mode : Descriptor.Modes)
		{
			FCirrovaModeTypeInfo ModeInfo;
			ModeInfo.ModeId = Mode.ModeId;
			ModeInfo.Priority = Mode.Priority;
			ModeInfo.ClassMask = Mode.ClassMask;
			ModeInfo.RequiredCapabilities = Mode.RequiredCapabilities;
			for (const int32 PortIndex : Mode.RequiredPorts)
			{
				if (Descriptor.Ports.IsValidIndex(PortIndex)) { ModeInfo.RequiredPorts.Add(Descriptor.Ports[PortIndex].Name); }
			}
			for (const int32 PortIndex : Mode.ForbiddenPorts)
			{
				if (Descriptor.Ports.IsValidIndex(PortIndex)) { ModeInfo.ForbiddenPorts.Add(Descriptor.Ports[PortIndex].Name); }
			}
			Info.Modes.Add(MoveTemp(ModeInfo));
		}
		for (const FCirrovaParameterSchema& Parameter : Descriptor.Parameters)
		{
			FCirrovaParameterTypeInfo ParamInfo;
			ParamInfo.Name = Parameter.Name;
			ParamInfo.DefaultValue = Parameter.DefaultValue;
			ParamInfo.MinValue = Parameter.MinValue;
			ParamInfo.MaxValue = Parameter.MaxValue;
			ParamInfo.bExclusiveMin = Parameter.bExclusiveMin;
			ParamInfo.bExclusiveMax = Parameter.bExclusiveMax;
			ParamInfo.Unit = Parameter.Unit;
			ParamInfo.Description = Parameter.Description;
			Info.Parameters.Add(MoveTemp(ParamInfo));
		}
		for (const FCirrovaModuleOutputSchema& Output : Descriptor.Outputs)
		{
			FCirrovaOutputTypeInfo OutputInfo;
			OutputInfo.Key = Output.Key;
			OutputInfo.Phase = Output.Phase;
			OutputInfo.Unit = Output.Unit;
			OutputInfo.bContinuous = Output.bContinuous;
			OutputInfo.bRequiresConnection = Output.bRequiresConnection;
			OutputInfo.Semantics = Output.Semantics;
			Info.Outputs.Add(MoveTemp(OutputInfo));
		}
		return Info;
	}

	FCirrovaModuleTypeInfo BuildModuleTypeInfo(const FName TypeId)
	{
		FCirrovaModuleTypeDescriptor Descriptor;
		if (!FCirrovaModuleRegistry::Get().GetDescriptor(TypeId, Descriptor))
		{
			FCirrovaModuleTypeInfo Info;
			Info.TypeId = TypeId;
			Info.ExecutionClassText = TEXT("未注册");
			return Info;
		}
		return BuildModuleTypeInfo(Descriptor);
	}

	TArray<FCirrovaModuleTypeInfo> GetModuleLibrary()
	{
		TArray<FName> Types;
		FCirrovaModuleRegistry::Get().GetRegisteredTypes(Types);
		Types.Sort([](const FName& A, const FName& B) { return A.ToString() < B.ToString(); });
		TArray<FCirrovaModuleTypeInfo> Library;
		for (const FName Type : Types)
		{
			Library.Add(BuildModuleTypeInfo(Type));
		}
		return Library;
	}

	const FCirrovaTypeCatalogEntry* FCirrovaTypeCatalog::FindEntry(const FName Category, const FName Key) const
	{
		for (const FCirrovaTypeCatalogEntry& Entry : Entries)
		{
			if (Entry.Category == Category && Entry.Key == Key) { return &Entry; }
		}
		return nullptr;
	}

	FString FCirrovaTypeCatalog::Describe() const
	{
		FString Text = FString::Printf(TEXT("类型目录：%d 个模块类型，%d 个条目\n"), Modules.Num(), Entries.Num());
		for (const FCirrovaTypeCatalogEntry& Entry : Entries)
		{
			Text += FString::Printf(TEXT("[%s] %s（%s，单位：%s）：%s\n"),
				*Entry.Category.ToString(), *Entry.Key.ToString(), *Entry.DisplayName, *Entry.Unit, *Entry.Semantics);
		}
		return Text;
	}

	FCirrovaTypeCatalog BuildTypeCatalog()
	{
		FCirrovaTypeCatalog Catalog;
		Catalog.Modules = GetModuleLibrary();
		const auto AddEntry = [&Catalog](const TCHAR* Category, const FName Key, const FString& DisplayName, const FString& Unit, const FString& Semantics)
		{
			FCirrovaTypeCatalogEntry Entry;
			Entry.Category = FName(Category);
			Entry.Key = Key;
			Entry.DisplayName = DisplayName;
			Entry.Unit = Unit;
			Entry.Semantics = Semantics;
			Catalog.Entries.Add(MoveTemp(Entry));
		};

		AddEntry(TEXT("RoleType"), CirrovaRoleContract::GetRoleTypeName(ECirrovaRoleType::Wheel),
			TEXT("车轮角色"), TEXT("包含多个角色字段"), TEXT("角色逻辑身份；提供者映射解析为具体车轮或模块"));
		for (const FCirrovaRoleFieldDescriptor& Field : CirrovaRoleContract::GetWheelFieldDescriptors())
		{
			const FName Key(DescribeRoleFieldName(Field.Field));
			AddEntry(TEXT("RoleField"), Key, *Field.Name.ToString(), *DescribeRoleUnit(Field.Unit), *Field.Semantics);
		}

		AddEntry(TEXT("ControlChannel"), CirrovaInput::Throttle(), TEXT("油门"), TEXT("[0,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Steering(), TEXT("转向"), TEXT("[-1,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Brake(), TEXT("制动"), TEXT("[0,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Handbrake(), TEXT("手刹"), TEXT("[0,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Clutch(), TEXT("离合"), TEXT("[0,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Boost(), TEXT("增压"), TEXT("[0,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Pitch(), TEXT("俯仰"), TEXT("[-1,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Roll(), TEXT("横滚"), TEXT("[-1,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Yaw(), TEXT("偏航"), TEXT("[-1,1]"), TEXT("驾驶/行为控制通道；标量输入"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Gear(), TEXT("挡位请求"), TEXT("整数挡位"), TEXT("驾驶/行为控制通道；离散挡位"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::Reverse(), TEXT("倒挡请求"), TEXT("布尔"), TEXT("驾驶/行为控制通道；离散事件"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::ChangeUp(), TEXT("升挡脉冲"), TEXT("布尔"), TEXT("驾驶/行为控制通道；一次性事件"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::ChangeDown(), TEXT("降挡脉冲"), TEXT("布尔"), TEXT("驾驶/行为控制通道；一次性事件"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::TransmissionNeutral(), TEXT("回空挡脉冲"), TEXT("布尔"), TEXT("驾驶/行为控制通道；一次性事件"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::EngineEnabled(), TEXT("动力启用"), TEXT("布尔"), TEXT("驾驶/行为控制通道；启停动力"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::LeftTrackRatio(), TEXT("左履带比"), TEXT("[-1,1]"), TEXT("履带控制通道"));
		AddEntry(TEXT("ControlChannel"), CirrovaInput::RightTrackRatio(), TEXT("右履带比"), TEXT("[-1,1]"), TEXT("履带控制通道"));
		AddEntry(TEXT("ControlChannel"), FName(TEXT("Module.<TriggerChannel>")), TEXT("模块命名触发通道"), TEXT("[0,1]"),
			TEXT("模块图 Sources 中的命名通道；与模块 Trigger 输入边连接，由控制图/行为/驾驶输入写入"));

		AddEntry(TEXT("ControlGraphType"), CirrovaControlGraph::TypeInput, TEXT("控制图输入"), TEXT("见运算"), TEXT("读取宿主输入/遥测/传感器"));
		AddEntry(TEXT("ControlGraphType"), CirrovaControlGraph::TypeConstant, TEXT("控制图常量"), TEXT("标量"), TEXT("输出参数 Value"));
		AddEntry(TEXT("ControlGraphType"), CirrovaControlGraph::TypeMath, TEXT("控制图数学"), TEXT("标量"), TEXT("Add/Subtract/Multiply/Min/Max/Divide/Clamp/Abs/Sin/Cos/Remap/Curve"));
		AddEntry(TEXT("ControlGraphType"), CirrovaControlGraph::TypeLogic, TEXT("控制图逻辑"), TEXT("标量/布尔"), TEXT("Compare/Select/And/Or/Not/Hysteresis/Latch/Timer/Counter/Sequencer"));
		AddEntry(TEXT("ControlGraphType"), CirrovaControlGraph::TypeControl, TEXT("控制图控制"), TEXT("标量/状态"), TEXT("PID/Delay/Memory/RateLimit/Filter/StateMachine；反馈环必须经过 Delay 或 Memory"));
		AddEntry(TEXT("ControlGraphType"), CirrovaControlGraph::TypeOutput, TEXT("控制图输出"), TEXT("[0,1]"), TEXT("按 Channel 写入物理图命名触发通道"));

		AddEntry(TEXT("Observation"), FName(TEXT("RotationalOmega")), TEXT("旋转角速度观测"), TEXT("rad/s"), DescribeObservationKind(CirrovaTopology::EObservationKind::RotationalOmega));
		AddEntry(TEXT("Observation"), FName(TEXT("RotationalAngle")), TEXT("旋转角度观测"), TEXT("rad"), DescribeObservationKind(CirrovaTopology::EObservationKind::RotationalAngle));
		AddEntry(TEXT("Observation"), FName(TEXT("ScalarSignal")), TEXT("标量信号观测"), TEXT("无单位"), DescribeObservationKind(CirrovaTopology::EObservationKind::ScalarSignal));
		AddEntry(TEXT("Observation"), FName(TEXT("SamplePhase")), TEXT("观测采样阶段"), TEXT("PreSolveInput/PostSolveResult/PresentationInterpolated"),
			TEXT("只读观测带采样阶段与有效位，与输出阶段规则一致"));

		AddEntry(TEXT("GameplayCapability"), FName(TEXT("Observation")), TEXT("只读观察"), TEXT("无"),
			TEXT("订阅观测/模块输出/事件，不修改物理或资源"));
		AddEntry(TEXT("GameplayCapability"), FName(TEXT("ContinuousControl")), TEXT("持续控制请求"), TEXT("通道值"),
			TEXT("向命名/驾驶通道写入持续值，进入后续步输入快照"));
		AddEntry(TEXT("GameplayCapability"), FName(TEXT("DiscreteAction")), TEXT("离散动作请求"), TEXT("值/请求 ID"),
			TEXT("一次性动作请求，需宿主/项目处理器"));
		AddEntry(TEXT("GameplayCapability"), FName(TEXT("ProjectCall")), TEXT("项目接口调用"), TEXT("负载字符串"),
			TEXT("调用项目现有爆炸组件/脚本接口，不要求物理模块执行器"));
		AddEntry(TEXT("GameplayCapability"), FName(TEXT("RadialDamage")), TEXT("径向伤害"), TEXT("伤害值/半径"),
			TEXT("由项目伤害能力执行"));
		AddEntry(TEXT("GameplayCapability"), FName(TEXT("RadialImpulse")), TEXT("径向冲量"), TEXT("冲量/半径"),
			TEXT("由项目冲量/爆炸能力执行"));
		AddEntry(TEXT("GameplayCapability"), FName(TEXT("PredictionCompatible")), TEXT("预测兼容通道"), TEXT("协议"),
			TEXT("当前宿主未提供该能力，声明后激活被拒绝"));

		AddEntry(TEXT("GameplayLink"), FName(TEXT("Subscription.Observation")), TEXT("行为订阅：只读观测"), TEXT("键"), TEXT("按观测键变化触发求值"));
		AddEntry(TEXT("GameplayLink"), FName(TEXT("Subscription.ModuleOutput")), TEXT("行为订阅：模块输出"), TEXT("模块稳定 ID + 键"), TEXT("按模块输出变化触发求值"));
		AddEntry(TEXT("GameplayLink"), FName(TEXT("Subscription.Event")), TEXT("行为订阅：事件"), TEXT("键"), TEXT("按事件到达触发求值"));
		AddEntry(TEXT("GameplayLink"), FName(TEXT("Action.ContinuousControl")), TEXT("行为动作：持续控制"), TEXT("通道+值"), TEXT("写入命名/驾驶通道并同步模块触发源"));
		AddEntry(TEXT("GameplayLink"), FName(TEXT("Action.DiscreteAction")), TEXT("行为动作：离散动作"), TEXT("动作键+值"), TEXT("请求项目离散动作"));
		AddEntry(TEXT("GameplayLink"), FName(TEXT("Action.ProjectCall")), TEXT("行为动作：项目接口调用"), TEXT("函数键+负载"), TEXT("请求项目接口"));
		AddEntry(TEXT("GameplayLink"), FName(TEXT("Action.Event")), TEXT("行为动作：发出事件"), TEXT("事件键+值"), TEXT("交付同修订订阅者"));
		return Catalog;
	}

	TArray<FName> GetStandardHostAnchors()
	{
		return { FName(TEXT("Pto1")), FName(TEXT("Pto2")), FName(TEXT("Pto3")) };
	}

	FCirrovaModuleGraphValidationResult ValidateModuleGraphForHost(
		const FCirrovaModuleGraphDocument& Document,
		const TArray<FName>& HostAnchors
	)
	{
		FCirrovaModuleGraphValidationResult Result;
		FString StructureError;
		FName StructureCode;
		int64 StructureNodeId = 0;
		int64 StructureEdgeId = 0;
		FName StructurePort;
		if (!Document.ValidateWithDiagnostic(StructureError, &StructureCode, &StructureNodeId, &StructurePort, &StructureEdgeId))
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(
				StructureCode.IsNone() ? FName(TEXT("Graph.Invalid")) : StructureCode,
				StructureError);
			Diagnostic.NodeId = StructureNodeId;
			Diagnostic.EdgeId = StructureEdgeId;
			Diagnostic.PortName = StructurePort;
			Diagnostic.Expected = TEXT("有效模块图文档（ID、端口、参数、容量与唯一绑定）");
			Diagnostic.Actual = StructureError;
			Diagnostic.SuggestedAction = TEXT("按诊断定位修改节点/端口/边，或使用连接建议查看冲突原因");
			Result.Diagnostics.Add(MoveTemp(Diagnostic));
			Result.RuntimeCompileError = StructureError;
			Result.bValid = false;
			return Result;
		}

		TSet<FName> HostAnchorSet;
		for (const FName Anchor : HostAnchors) { HostAnchorSet.Add(Anchor); }
		for (const FCirrovaGraphAnchor& Anchor : Document.Anchors)
		{
			if (HostAnchorSet.Contains(Anchor.Anchor)) { continue; }
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(
				FName(TEXT("Host.AnchorMissing")),
				FString::Printf(TEXT("模块图锚点 %s（节点 %lld）未在宿主可用锚点中注册。"),
					*Anchor.Anchor.ToString(), Anchor.StableId));
			Diagnostic.NodeId = Anchor.StableId;
			Diagnostic.Expected = TEXT("宿主锚点之一：") + JoinNameList(HostAnchors);
			Diagnostic.Actual = Anchor.Anchor.ToString();
			Diagnostic.SuggestedAction = TEXT("选择宿主提供的锚点（例如 Pto1/Pto2/Pto3）或先在车体拓扑注册该锚点");
			Result.Diagnostics.Add(MoveTemp(Diagnostic));
			Result.bValid = false;
		}
		if (Result.HasErrors())
		{
			Result.RuntimeCompileError = Result.Diagnostics[0].Message;
			return Result;
		}

		// 使用与运行时 FCirrovaModuleAssembly::Submit 完全相同的编译路径做预览校验。
		FCirrovaModuleAssembly Preview;
		Preview.SetInitialRevision(1);
		CirrovaContainer::FGraph& BaseGraph = Preview.GetBase()->Graph();
		const int32 AnchorCount = FMath::Max(1, HostAnchors.Num());
		const CirrovaContainer::FNodeId AnchorNode =
			BaseGraph.AddNode(std::make_shared<CirrovaContainer::FAxle>(static_cast<size_t>(AnchorCount), 0.1f));
		if (!AnchorNode.IsValid())
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(
				FName(TEXT("Compile.PreviewSetupFailed")), TEXT("无法创建预览锚点节点。"));
			Diagnostic.Expected = TEXT("可编译的临时锚点拓扑");
			Diagnostic.Actual = TEXT("AddNode 失败");
			Diagnostic.SuggestedAction = TEXT("检查容器模块状态");
			Result.Diagnostics.Add(MoveTemp(Diagnostic));
			Result.bValid = false;
			return Result;
		}
		for (int32 Index = 0; Index < HostAnchors.Num(); ++Index)
		{
			const CirrovaContainer::FPortId Port =
				BaseGraph.GetNodePort(AnchorNode, CirrovaContainer::FAxle::OutputPort(static_cast<size_t>(Index)));
			if (Port.IsValid())
			{
				Preview.SetAnchorPort(HostAnchors[Index], Port);
			}
		}
		FString CompileError;
		if (!Preview.Submit(Document, false, CompileError))
		{
			FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(
				FName(TEXT("Compile.Failed")),
				CompileError.IsEmpty() ? TEXT("模块图编译失败。") : CompileError);
			Diagnostic.Expected = TEXT("运行时模块装配编译通过（锚点、模式必需端口、宿主能力与参数有效）");
			Diagnostic.Actual = CompileError;
			Diagnostic.SuggestedAction = TEXT("检查端口方向/类型域、模式要求与禁止端口、宿主能力及参数范围；使用连接建议查看冲突原因");
			Result.Diagnostics.Add(MoveTemp(Diagnostic));
			Result.RuntimeCompileError = CompileError;
			Result.bValid = false;
			return Result;
		}

		Result.bValid = true;
		Result.PreviewRevision = Preview.GetPlan().IsValid() ? Preview.GetPlan()->Revision : 0;
		for (const FCirrovaGraphModule& Module : Document.Modules)
		{
			uint32 ModeId = 0;
			uint32 ClassMask = 0;
			if (!Preview.GetResolvedMode(Module.StableId, ModeId, ClassMask)) { continue; }
			FCirrovaResolvedModuleMode Resolved;
			Resolved.StableId = Module.StableId;
			Resolved.ModeId = ModeId;
			Resolved.ClassMask = ClassMask;
			int32 FirstClass = 0;
			for (int32 Bit = 0; Bit < 8; ++Bit)
			{
				if ((ClassMask & (1u << Bit)) != 0) { FirstClass = Bit; break; }
			}
			Resolved.ExecutionClassText = DescribeExecutionClass(static_cast<CirrovaContainer::EExecutionClass>(FirstClass));
			Result.ResolvedModes.Add(MoveTemp(Resolved));
		}
		return Result;
	}

	TArray<FCirrovaConnectionSuggestion> SuggestModuleConnections(
		const FCirrovaModuleGraphDocument& Document,
		const int64 SourceNodeId,
		const FName SourcePort,
		const TArray<FName>& HostAnchors
	)
	{
		TArray<FCirrovaConnectionSuggestion> Suggestions;
		FName CanonicalSourcePort;
		const bool bSource = Document.Sources.ContainsByPredicate([SourceNodeId](const FCirrovaGraphSource& Source) { return Source.StableId == SourceNodeId; });
		const bool bAnchor = Document.Anchors.ContainsByPredicate([SourceNodeId](const FCirrovaGraphAnchor& Anchor) { return Anchor.StableId == SourceNodeId; });
		if (!bSource && !bAnchor) { return Suggestions; }
		CanonicalSourcePort = bSource ? CirrovaModuleGraph::SourcePort : CirrovaModuleGraph::ShaftPort;
		const FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
		const int64 ProposedEdgeId = [&Document]()
		{
			int64 MaxId = 0;
			for (const FCirrovaGraphEdge& Edge : Document.Edges) { MaxId = FMath::Max(MaxId, Edge.StableId); }
			return MaxId + 1;
		}();

		for (const FCirrovaGraphModule& Module : Document.Modules)
		{
			const FCirrovaModuleTypeDescriptor* Descriptor = nullptr;
			FCirrovaModuleTypeDescriptor DescriptorStorage;
			if (!Registry.GetDescriptor(Module.TypeId, DescriptorStorage)) { continue; }
			Descriptor = &DescriptorStorage;
			const FCirrovaModuleTypeInfo ModuleInfo = BuildModuleTypeInfo(DescriptorStorage);
			for (int32 PortIndex = 0; PortIndex < Descriptor->Ports.Num(); ++PortIndex)
			{
				const FCirrovaPortSchema& Port = Descriptor->Ports[PortIndex];
				if (Port.Direction == CirrovaContainer::EDirection::Output) { continue; }
				const FCirrovaPortTypeInfo* PortInfo = ModuleInfo.Ports.IsValidIndex(PortIndex) ? &ModuleInfo.Ports[PortIndex] : nullptr;
				FCirrovaConnectionSuggestion Suggestion;
				Suggestion.SourceNodeId = SourceNodeId;
				Suggestion.SourcePort = SourcePort.IsNone() ? CanonicalSourcePort : SourcePort;
				Suggestion.TargetNodeId = Module.StableId;
				Suggestion.TargetPort = Port.Name;
				Suggestion.ProposedEdgeId = ProposedEdgeId;

				FCirrovaModuleGraphDocument Candidate = Document;
				FCirrovaGraphEdge& Edge = Candidate.Edges.AddDefaulted_GetRef();
				Edge.StableId = ProposedEdgeId;
				Edge.Source.NodeId = SourceNodeId;
				Edge.Source.Port = Suggestion.SourcePort;
				Edge.Target.NodeId = Module.StableId;
				Edge.Target.Port = Port.Name;
				const FCirrovaModuleGraphValidationResult Validation = ValidateModuleGraphForHost(Candidate, HostAnchors);
				Suggestion.bValid = Validation.bValid;
				Suggestion.Diagnostics = Validation.Diagnostics;
				FString ResultText = Suggestion.bValid ? TEXT("可连接") : TEXT("冲突：");
				if (!Suggestion.bValid)
				{
					ResultText += Diagnostics::JoinText(Validation.Diagnostics, TEXT("；"));
				}
				Suggestion.SummaryText = FString::Printf(
					TEXT("源节点 %lld.%s -> 模块 %lld（%s）.%s | 方向：%s | 类型域：%s | 单位：%s | 必需：%s | 结果：%s"),
					SourceNodeId, *Suggestion.SourcePort.ToString(), Module.StableId, *Module.TypeId.ToString(), *Port.Name.ToString(),
					PortInfo ? *PortInfo->DirectionText : *DescribeDirection(Port.Direction),
					PortInfo ? *PortInfo->DomainText : *DescribeDomain(Port.Domain),
					PortInfo ? *PortInfo->UnitText : TEXT("-"),
					PortInfo && PortInfo->bRequiredByMode ? TEXT("是") : TEXT("否"),
					*ResultText
				);
				Suggestions.Add(MoveTemp(Suggestion));
			}
		}
		return Suggestions;
	}

	FCirrovaAuthoringSnapshot CaptureDefinitionSnapshot(const UCirrovaVehicleDefinition* Definition)
	{
		FCirrovaAuthoringSnapshot Snapshot;
		if (!Definition) { return Snapshot; }
		Snapshot.SchemaVersion = Definition->SchemaVersion;
		Snapshot.ContractFamily = Definition->ContractFamily;
		Snapshot.ContractVersion = Definition->ContractVersion;
		Snapshot.Preset = Definition->Preset;
		Snapshot.RoleDeclarations = Definition->RoleDeclarations;
		Snapshot.RoleProviderBindings = Definition->RoleProviderBindings;
		Snapshot.WheelConfigs = Definition->WheelConfigs;
		Snapshot.Axles = Definition->Axles;
		Snapshot.DriveLayout = Definition->DriveLayout;
		Snapshot.bUseModuleGraph = Definition->bUseModuleGraph;
		Snapshot.ModuleGraph = Definition->ModuleGraph;
		Snapshot.bUseControlGraph = Definition->bUseControlGraph;
		Snapshot.ControlGraph = Definition->ControlGraph;
		return Snapshot;
	}

	void ApplySnapshotToDefinition(const FCirrovaAuthoringSnapshot& Snapshot, UCirrovaVehicleDefinition* Definition)
	{
		if (!Definition) { return; }
		Definition->SchemaVersion = Snapshot.SchemaVersion;
		Definition->ContractFamily = Snapshot.ContractFamily;
		Definition->ContractVersion = Snapshot.ContractVersion;
		Definition->Preset = Snapshot.Preset;
		Definition->RoleDeclarations = Snapshot.RoleDeclarations;
		Definition->RoleProviderBindings = Snapshot.RoleProviderBindings;
		Definition->WheelConfigs = Snapshot.WheelConfigs;
		Definition->Axles = Snapshot.Axles;
		Definition->DriveLayout = Snapshot.DriveLayout;
		Definition->bUseModuleGraph = Snapshot.bUseModuleGraph;
		Definition->ModuleGraph = Snapshot.ModuleGraph;
		Definition->bUseControlGraph = Snapshot.bUseControlGraph;
		Definition->ControlGraph = Snapshot.ControlGraph;
	}

	bool SerializeSnapshotCanonical(const FCirrovaAuthoringSnapshot& Snapshot, FString& OutText, FString& OutError)
	{
		OutText.Reset();
		OutError.Reset();
		FString Text = FString::Printf(
			TEXT("cirrova_snapshot_v1\nschema=%d\ncontract_family=%s\ncontract_version=%d\npreset=%d\ndrive_layout=%d\nuse_module_graph=%d\nuse_control_graph=%d\n"),
			Snapshot.SchemaVersion,
			*Snapshot.ContractFamily.ToString(),
			Snapshot.ContractVersion,
			static_cast<int32>(Snapshot.Preset),
			static_cast<int32>(Snapshot.DriveLayout),
			Snapshot.bUseModuleGraph ? 1 : 0,
			Snapshot.bUseControlGraph ? 1 : 0);
		Text += SerializeRolesAndBindings(Snapshot);
		if (Snapshot.bUseModuleGraph || !IsDefinitionSnapshotEmptyGraph(Snapshot.ModuleGraph))
		{
			FString GraphJson;
			FString GraphError;
			if (!Snapshot.ModuleGraph.ToJson(GraphJson, GraphError))
			{
				OutError = TEXT("module_graph: ") + GraphError;
				return false;
			}
			Text += TEXT("module_graph_begin\n") + GraphJson + TEXT("\nmodule_graph_end\n");
		}
		else
		{
			Text += TEXT("module_graph_begin\nnull\nmodule_graph_end\n");
		}
		if (Snapshot.bUseControlGraph)
		{
			FString ControlJson;
			FString ControlError;
			if (!Snapshot.ControlGraph.ToJson(ControlJson, ControlError))
			{
				OutError = TEXT("control_graph: ") + ControlError;
				return false;
			}
			Text += TEXT("control_graph_begin\n") + ControlJson + TEXT("\ncontrol_graph_end\n");
		}
		else
		{
			Text += TEXT("control_graph_begin\nnull\ncontrol_graph_end\n");
		}
		OutText = MoveTemp(Text);
		return true;
	}

	bool SerializeSnapshotToJson(const FCirrovaAuthoringSnapshot& Snapshot, FString& OutJson, FString& OutError)
	{
		OutJson.Reset();
		OutError.Reset();
		UCirrovaVehicleDefinition* Temp = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
		ApplySnapshotToDefinition(Snapshot, Temp);
		if (!FJsonObjectConverter::UStructToJsonObjectString(
			UCirrovaVehicleDefinition::StaticClass(), Temp, OutJson, 0, 0, 0, nullptr, false))
		{
			OutError = TEXT("无法将定义规范快照序列化为 JSON。");
			return false;
		}
		return true;
	}

	bool DeserializeSnapshotFromJson(const FString& Json, FCirrovaAuthoringSnapshot& OutSnapshot, FString& OutError)
	{
		OutError.Reset();
		TSharedPtr<FJsonObject> JsonObject;
		const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Json);
		if (!FJsonSerializer::Deserialize(Reader, JsonObject) || !JsonObject.IsValid())
		{
			OutError = TEXT("定义规范快照 JSON 解析失败。");
			return false;
		}
		UCirrovaVehicleDefinition* Temp = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
		FText FailReason;
		if (!FJsonObjectConverter::JsonObjectToUStruct(
			JsonObject.ToSharedRef(), UCirrovaVehicleDefinition::StaticClass(), Temp, 0, 0, true, &FailReason))
		{
			OutError = FailReason.IsEmpty()
				? FString(TEXT("定义规范快照 JSON 反序列化失败。"))
				: FailReason.ToString();
			return false;
		}
		OutSnapshot = CaptureDefinitionSnapshot(Temp);
		// JSON 转换器会标准化属性名大小写；按模块参数 schema 还原规范键名，保证规范数据重载不漂移。
		const FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
		for (FCirrovaGraphModule& Module : OutSnapshot.ModuleGraph.Modules)
		{
			FCirrovaModuleTypeDescriptor Descriptor;
			if (!Registry.GetDescriptor(Module.TypeId, Descriptor)) { continue; }
			TMap<FName, float> Normalized;
			for (const TPair<FName, float>& Pair : Module.Parameters)
			{
				FName Canonical = Pair.Key;
				for (const FCirrovaParameterSchema& Schema : Descriptor.Parameters)
				{
					if (Schema.Name == Pair.Key) { Canonical = Schema.Name; break; }
				}
				Normalized.Add(Canonical, Pair.Value);
			}
			Module.Parameters = MoveTemp(Normalized);
		}
		for (FCirrovaControlGraphNode& Node : OutSnapshot.ControlGraph.Nodes)
		{
			TMap<FName, float> Normalized;
			for (const TPair<FName, float>& Pair : Node.Parameters)
			{
				Normalized.Add(
					CirrovaControlGraph::CanonicalParameterName(Node.Type, Node.Operation, Pair.Key), Pair.Value);
			}
			Node.Parameters = MoveTemp(Normalized);
		}
		return true;
	}

	uint64 ComputeSnapshotHash(const FCirrovaAuthoringSnapshot& Snapshot)
	{
		FString Text;
		FString Error;
		if (!SerializeSnapshotCanonical(Snapshot, Text, Error))
		{
			Text += TEXT("hash_fallback_error=") + Error;
		}
		uint64 Hash = 1469598103934665603ULL;
		for (int32 Index = 0; Index < Text.Len(); ++Index)
		{
			Hash ^= static_cast<uint64>(Text[Index]);
			Hash *= 1099511628211ULL;
		}
		return Hash;
	}

	TArray<FCirrovaRoleLinkInfo> BuildRoleLinks(
		const TArray<FCirrovaRoleDeclaration>& RoleDeclarations,
		const TArray<FCirrovaRoleProviderBinding>& ProviderBindings,
		const TArray<FString>& ProviderKeys,
		const TArray<FString>& ConsumerKeys,
		const int32 ConsumerCount
	)
	{
		TArray<FCirrovaRoleLinkInfo> Links;
		const int32 Count = FMath::Max(ProviderKeys.Num(), ConsumerCount);
		for (int32 Index = 0; Index < Count; ++Index)
		{
			FCirrovaRoleLinkInfo Link;
			Link.ProviderKey = Index < ProviderKeys.Num() ? FName(*ProviderKeys[Index]) : NAME_None;
			Link.Consumer = Index < ConsumerKeys.Num() ? FName(*ConsumerKeys[Index]) : NAME_None;
			if (Index < ProviderKeys.Num())
			{
				int64 StableId = -1;
				if (ParsePrefixedStableId(ProviderKeys[Index], TEXT("Wheel."), StableId))
				{
					for (const FCirrovaRoleProviderBinding& Binding : ProviderBindings)
					{
						if (Binding.ProviderKind == ECirrovaRoleProviderKind::Wheel && Binding.StableId == StableId)
						{
							Link.bProviderResolved = true;
							Link.RoleName = Binding.RoleName;
							break;
						}
					}
				}
			}
			if (!Link.RoleName.IsNone())
			{
				for (const FCirrovaRoleDeclaration& Declaration : RoleDeclarations)
				{
					if (Declaration.RoleName == Link.RoleName)
					{
						Link.bRoleDeclared = true;
						break;
					}
				}
			}
			if (Link.bProviderResolved && Link.bRoleDeclared)
			{
				TArray<FString> Fields;
				for (const FCirrovaRoleFieldDescriptor& Field : CirrovaRoleContract::GetWheelFieldDescriptors())
				{
					Fields.Add(FString::Printf(TEXT("%s(%s)"), *DescribeRoleFieldName(Field.Field), *DescribeRoleUnit(Field.Unit)));
				}
				Link.FieldAvailability = TEXT("字段可用：") + FString::Join(Fields, TEXT(", "));
			}
			else
			{
				Link.FieldAvailability = Link.bProviderResolved
					? TEXT("字段不可用：角色未声明")
					: TEXT("字段不可用：提供者未解析到角色");
			}
			Links.Add(MoveTemp(Link));
		}
		return Links;
	}

	FString FCirrovaRoleLinkInfo::Describe() const
	{
		return FString::Printf(TEXT("提供者 %s -> 角色 %s -> 消费者 %s | %s"),
			*ProviderKey.ToString(),
			RoleName.IsNone() ? TEXT("<未解析>") : *RoleName.ToString(),
			Consumer.IsNone() ? TEXT("<未指定>") : *Consumer.ToString(),
			*FieldAvailability);
	}

	FString BuildInspectionText(
		const FCirrovaAuthoringSnapshot& Snapshot,
		const TArray<FName>& HostAnchors,
		const int32 AdoptedRevision,
		const TArray<FString>& ConsumerTargets
	)
	{
		FString Text = FString::Printf(TEXT("采用修订：%d\n"), AdoptedRevision);
		FCirrovaModuleGraphValidationResult Validation;
		const bool bSkipEmptyGraph = !Snapshot.bUseModuleGraph
			&& IsDefinitionSnapshotEmptyGraph(Snapshot.ModuleGraph);
		if (bSkipEmptyGraph)
		{
			Validation.bValid = true;
		}
		else
		{
			Validation = ValidateModuleGraphForHost(Snapshot.ModuleGraph, HostAnchors);
		}
		Text += FString::Printf(TEXT("图校验：%s（预览编译修订：%llu）\n"),
			Validation.bValid ? TEXT("通过") : TEXT("失败"), Validation.PreviewRevision);
		TMap<int64, FString> ModeTexts;
		TMap<int64, uint32> ClassMasks;
		for (const FCirrovaResolvedModuleMode& Mode : Validation.ResolvedModes)
		{
			ModeTexts.Add(Mode.StableId, Mode.Describe());
			ClassMasks.Add(Mode.StableId, Mode.ClassMask);
		}
		for (const FCirrovaGraphModule& Module : Snapshot.ModuleGraph.Modules)
		{
			const FCirrovaModuleTypeInfo Info = BuildModuleTypeInfo(Module.TypeId);
			const FString* ModeText = ModeTexts.Find(Module.StableId);
			Text += FString::Printf(TEXT("模块 %lld（%s）| 执行模式：%s\n"),
				Module.StableId, *Module.TypeId.ToString(),
				ModeText ? **ModeText : TEXT("未解析（图校验失败）"));
			Text += TEXT("  字段可用性：");
			if (Info.Outputs.IsEmpty())
			{
				Text += TEXT("无公开输出字段\n");
			}
			else
			{
				TArray<FString> Fields;
				for (const FCirrovaOutputTypeInfo& Output : Info.Outputs)
				{
					Fields.Add(FString::Printf(TEXT("%s[%s, %s, 连续=%s, 需连接=%s]"),
						*Output.Key.ToString(), *DescribeOutputUnit(Output.Unit), *DescribeSamplePhase(Output.Phase),
						Output.bContinuous ? TEXT("是") : TEXT("否"),
						Output.bRequiresConnection ? TEXT("是") : TEXT("否")));
				}
				Text += FString::Join(Fields, TEXT("; ")) + TEXT("\n");
			}
		}
		TArray<FString> ProviderKeys;
		for (const FCirrovaRoleProviderBinding& Binding : Snapshot.RoleProviderBindings)
		{
			if (Binding.ProviderKind == ECirrovaRoleProviderKind::Wheel && Binding.StableId >= 0)
			{
				ProviderKeys.Add(FString::Printf(TEXT("Wheel.%lld"), Binding.StableId));
			}
		}
		const TArray<FCirrovaRoleLinkInfo> Links = BuildRoleLinks(
			Snapshot.RoleDeclarations, Snapshot.RoleProviderBindings,
			ProviderKeys, ConsumerTargets, ConsumerTargets.Num());
		for (const FCirrovaRoleLinkInfo& Link : Links)
		{
			Text += Link.Describe() + TEXT("\n");
		}
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : Validation.Diagnostics)
		{
			Text += Diagnostic.ToText() + TEXT("\n");
		}
		return Text;
	}

	FCirrovaAuthoringSession::FCirrovaAuthoringSession()
	{
		Snapshot.SchemaVersion = 1;
		Snapshot.ContractFamily = FName(TEXT("Cirrova.Default"));
		Snapshot.ContractVersion = 1;
		Snapshot.bUseModuleGraph = true;
		Snapshot.ModuleGraph.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
		Snapshot.ModuleGraph.AssemblyId = 1;
		Snapshot.ControlGraph.SchemaVersion = CirrovaControlGraph::SchemaVersion;
		HostAnchors = GetStandardHostAnchors();
	}

	void FCirrovaAuthoringSession::InitializeFromSnapshot(const FCirrovaAuthoringSnapshot& InSnapshot)
	{
		Snapshot = InSnapshot;
		Snapshot.ModuleGraph.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
		if (Snapshot.ModuleGraph.AssemblyId <= 0) { Snapshot.ModuleGraph.AssemblyId = 1; }
		if (Snapshot.ControlGraph.SchemaVersion < 0) { Snapshot.ControlGraph.SchemaVersion = CirrovaControlGraph::SchemaVersion; }
		LastDiagnostics.Reset();
		Clipboard = FClipboard();
		ClearHistory();
	}

	void FCirrovaAuthoringSession::InitializeFromDefinition(const UCirrovaVehicleDefinition* Definition)
	{
		InitializeFromSnapshot(CaptureDefinitionSnapshot(Definition));
	}

	FCirrovaModuleGraphValidationResult FCirrovaAuthoringSession::ValidateGraph() const
	{
		return ValidateModuleGraphForHost(Snapshot.ModuleGraph, HostAnchors);
	}

	int64 FCirrovaAuthoringSession::NextNodeId() const
	{
		int64 MaxId = 0;
		for (const FCirrovaGraphSource& Source : Snapshot.ModuleGraph.Sources) { MaxId = FMath::Max(MaxId, Source.StableId); }
		for (const FCirrovaGraphAnchor& Anchor : Snapshot.ModuleGraph.Anchors) { MaxId = FMath::Max(MaxId, Anchor.StableId); }
		for (const FCirrovaGraphModule& Module : Snapshot.ModuleGraph.Modules) { MaxId = FMath::Max(MaxId, Module.StableId); }
		return MaxId + 1;
	}

	int64 FCirrovaAuthoringSession::NextEdgeId() const
	{
		int64 MaxId = 0;
		for (const FCirrovaGraphEdge& Edge : Snapshot.ModuleGraph.Edges) { MaxId = FMath::Max(MaxId, Edge.StableId); }
		return MaxId + 1;
	}

	bool FCirrovaAuthoringSession::NodeExists(const int64 NodeId) const
	{
		if (Snapshot.ModuleGraph.Sources.ContainsByPredicate([NodeId](const FCirrovaGraphSource& S) { return S.StableId == NodeId; })) { return true; }
		if (Snapshot.ModuleGraph.Anchors.ContainsByPredicate([NodeId](const FCirrovaGraphAnchor& A) { return A.StableId == NodeId; })) { return true; }
		return Snapshot.ModuleGraph.Modules.ContainsByPredicate([NodeId](const FCirrovaGraphModule& M) { return M.StableId == NodeId; });
	}

	void FCirrovaAuthoringSession::RemoveEdgesForNode(const int64 NodeId)
	{
		Snapshot.ModuleGraph.Edges.RemoveAll([NodeId](const FCirrovaGraphEdge& Edge)
		{
			return Edge.Source.NodeId == NodeId || Edge.Target.NodeId == NodeId;
		});
	}

	bool FCirrovaAuthoringSession::ValidateCurrentOrCandidate(
		const FCirrovaAuthoringSnapshot& Candidate,
		FCirrovaModuleGraphValidationResult& OutValidation
	) const
	{
		OutValidation = ValidateModuleGraphForHost(Candidate.ModuleGraph, HostAnchors);
		return OutValidation.bValid;
	}

	bool FCirrovaAuthoringSession::CommitCandidate(
		const FCirrovaAuthoringSnapshot& Candidate,
		const bool bRequireValid
	)
	{
		FCirrovaModuleGraphValidationResult Validation;
		if (bRequireValid && !ValidateCurrentOrCandidate(Candidate, Validation))
		{
			LastDiagnostics = Validation.Diagnostics;
			return false;
		}
		UndoStack.Add(Snapshot);
		if (UndoStack.Num() > 64) { UndoStack.RemoveAt(0); }
		RedoStack.Reset();
		Snapshot = Candidate;
		if (Snapshot.ModuleGraph.AssemblyId <= 0) { Snapshot.ModuleGraph.AssemblyId = 1; }
		LastDiagnostics = bRequireValid ? Validation.Diagnostics : TArray<FCirrovaAuthoringDiagnostic>();
		return true;
	}

	void FCirrovaAuthoringSession::SetDiagnosticsFromValidation(const FCirrovaModuleGraphValidationResult& Validation)
	{
		LastDiagnostics = Validation.Diagnostics;
	}

	bool FCirrovaAuthoringSession::CreateSource(const FName Channel, const int64 PreferredId)
	{
		if (Channel.IsNone())
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.SourceInvalid")), TEXT("控制源通道名不能为空。")) };
			return false;
		}
		if (Snapshot.ModuleGraph.Sources.ContainsByPredicate([Channel](const FCirrovaGraphSource& Source) { return Source.Channel == Channel; }))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.SourceInvalid")), TEXT("控制源通道名已存在。")) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphSource& Source = Candidate.ModuleGraph.Sources.AddDefaulted_GetRef();
		Source.StableId = PreferredId > 0 ? PreferredId : Snapshot.ModuleGraph.Modules.Num() + Snapshot.ModuleGraph.Anchors.Num() + Snapshot.ModuleGraph.Sources.Num() + 1;
		if (NodeExists(Source.StableId) || Candidate.ModuleGraph.Sources.ContainsByPredicate([&Source](const FCirrovaGraphSource& S) { return S.StableId == Source.StableId && &S != &Source; }))
		{
			Source.StableId = FMath::Max(NextNodeId(), Source.StableId + 1);
		}
		Source.Channel = Channel;
		Candidate.bUseModuleGraph = true;
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::CreateAnchor(const FName AnchorName, const int64 PreferredId)
	{
		if (AnchorName.IsNone())
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.AnchorInvalid")), TEXT("锚点名不能为空。")) };
			return false;
		}
		if (Snapshot.ModuleGraph.Anchors.ContainsByPredicate([AnchorName](const FCirrovaGraphAnchor& Anchor) { return Anchor.Anchor == AnchorName; }))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Graph.AnchorInvalid")), TEXT("锚点名已存在。")) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphAnchor& Anchor = Candidate.ModuleGraph.Anchors.AddDefaulted_GetRef();
		Anchor.StableId = PreferredId > 0 ? PreferredId : FMath::Max(NextNodeId(), 1LL);
		if (NodeExists(Anchor.StableId) || Candidate.ModuleGraph.Anchors.ContainsByPredicate([&Anchor](const FCirrovaGraphAnchor& A) { return A.StableId == Anchor.StableId && &A != &Anchor; }))
		{
			Anchor.StableId = FMath::Max(NextNodeId(), Anchor.StableId + 1);
		}
		Anchor.Anchor = AnchorName;
		Candidate.bUseModuleGraph = true;
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::CreateModule(const FName TypeId, const int64 PreferredId, const FTransform& LocalTransform)
	{
		FCirrovaModuleTypeDescriptor Descriptor;
		if (!FCirrovaModuleRegistry::Get().GetDescriptor(TypeId, Descriptor))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Module.UnknownType")),
				FString::Printf(TEXT("模块类型 %s 未注册。"), *TypeId.ToString())) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphModule& Module = Candidate.ModuleGraph.Modules.AddDefaulted_GetRef();
		Module.StableId = PreferredId > 0 ? PreferredId : FMath::Max(NextNodeId(), 1LL);
		if (NodeExists(Module.StableId) || Candidate.ModuleGraph.Modules.ContainsByPredicate([&Module](const FCirrovaGraphModule& M) { return M.StableId == Module.StableId && &M != &Module; }))
		{
			Module.StableId = FMath::Max(NextNodeId(), Module.StableId + 1);
		}
		Module.TypeId = TypeId;
		Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
		Module.bEnabled = true;
		Module.LocalTransform = LocalTransform;
		Candidate.bUseModuleGraph = true;
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::CreateEdge(
		const int64 SourceNodeId,
		const FName SourcePort,
		const int64 TargetNodeId,
		const FName TargetPort,
		const int64 PreferredId
	)
	{
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphEdge& Edge = Candidate.ModuleGraph.Edges.AddDefaulted_GetRef();
		Edge.StableId = PreferredId > 0 ? PreferredId : NextEdgeId();
		if (Candidate.ModuleGraph.Edges.ContainsByPredicate([&Edge](const FCirrovaGraphEdge& E) { return E.StableId == Edge.StableId && &E != &Edge; }))
		{
			Edge.StableId = NextEdgeId() + 1;
		}
		Edge.Source.NodeId = SourceNodeId;
		const bool bAnchorSource = Candidate.ModuleGraph.Anchors.ContainsByPredicate(
			[SourceNodeId](const FCirrovaGraphAnchor& Anchor) { return Anchor.StableId == SourceNodeId; });
		Edge.Source.Port = SourcePort.IsNone()
			? (bAnchorSource ? CirrovaModuleGraph::ShaftPort : CirrovaModuleGraph::SourcePort)
			: SourcePort;
		Edge.Target.NodeId = TargetNodeId;
		Edge.Target.Port = TargetPort;
		Candidate.bUseModuleGraph = true;
		return CommitCandidate(Candidate, true);
	}

	bool FCirrovaAuthoringSession::DeleteNode(const int64 NodeId)
	{
		if (!NodeExists(NodeId)) { return false; }
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		Candidate.ModuleGraph.Sources.RemoveAll([NodeId](const FCirrovaGraphSource& S) { return S.StableId == NodeId; });
		Candidate.ModuleGraph.Anchors.RemoveAll([NodeId](const FCirrovaGraphAnchor& A) { return A.StableId == NodeId; });
		Candidate.ModuleGraph.Modules.RemoveAll([NodeId](const FCirrovaGraphModule& M) { return M.StableId == NodeId; });
		Candidate.ModuleGraph.Edges.RemoveAll([NodeId](const FCirrovaGraphEdge& E) { return E.Source.NodeId == NodeId || E.Target.NodeId == NodeId; });
		Candidate.bUseModuleGraph = true;
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::DeleteEdge(const int64 EdgeId)
	{
		if (!Snapshot.ModuleGraph.Edges.ContainsByPredicate([EdgeId](const FCirrovaGraphEdge& E) { return E.StableId == EdgeId; })) { return false; }
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		Candidate.ModuleGraph.Edges.RemoveAll([EdgeId](const FCirrovaGraphEdge& E) { return E.StableId == EdgeId; });
		Candidate.bUseModuleGraph = true;
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::ReconnectEdge(
		const int64 EdgeId,
		const int64 NewSourceNodeId,
		const FName NewSourcePort,
		const int64 NewTargetNodeId,
		const FName NewTargetPort
	)
	{
		const int32 EdgeIndex = Snapshot.ModuleGraph.Edges.IndexOfByPredicate([EdgeId](const FCirrovaGraphEdge& E) { return E.StableId == EdgeId; });
		if (EdgeIndex == INDEX_NONE) { return false; }
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		FCirrovaGraphEdge& Edge = Candidate.ModuleGraph.Edges[EdgeIndex];
		Edge.Source.NodeId = NewSourceNodeId;
		Edge.Source.Port = NewSourcePort;
		Edge.Target.NodeId = NewTargetNodeId;
		Edge.Target.Port = NewTargetPort;
		Candidate.bUseModuleGraph = true;
		return CommitCandidate(Candidate, true);
	}

	bool FCirrovaAuthoringSession::CopyNodes(const TArray<int64>& NodeIds)
	{
		FClipboard NewClipboard;
		for (const int64 NodeId : NodeIds)
		{
			FCopiedNode Copied;
			Copied.OldId = NodeId;
			if (const FCirrovaGraphSource* Source = Snapshot.ModuleGraph.Sources.FindByPredicate([NodeId](const FCirrovaGraphSource& S) { return S.StableId == NodeId; }))
			{
				Copied.NodeKind = 0;
				Copied.SourceIndex = NewClipboard.Sources.Num();
				NewClipboard.Sources.Add(*Source);
				NewClipboard.OriginalIds.Add(NodeId);
				NewClipboard.Nodes.Add(Copied);
				continue;
			}
			if (const FCirrovaGraphAnchor* Anchor = Snapshot.ModuleGraph.Anchors.FindByPredicate([NodeId](const FCirrovaGraphAnchor& A) { return A.StableId == NodeId; }))
			{
				Copied.NodeKind = 1;
				Copied.AnchorIndex = NewClipboard.Anchors.Num();
				NewClipboard.Anchors.Add(*Anchor);
				NewClipboard.OriginalIds.Add(NodeId);
				NewClipboard.Nodes.Add(Copied);
				continue;
			}
			if (const FCirrovaGraphModule* Module = Snapshot.ModuleGraph.Modules.FindByPredicate([NodeId](const FCirrovaGraphModule& M) { return M.StableId == NodeId; }))
			{
				Copied.NodeKind = 2;
				Copied.ModuleIndex = NewClipboard.Modules.Num();
				NewClipboard.Modules.Add(*Module);
				NewClipboard.OriginalIds.Add(NodeId);
				NewClipboard.Nodes.Add(Copied);
			}
		}
		if (NewClipboard.Nodes.IsEmpty()) { return false; }
		TSet<int64> IdSet;
		for (const int64 Id : NodeIds) { IdSet.Add(Id); }
		for (const FCirrovaGraphEdge& Edge : Snapshot.ModuleGraph.Edges)
		{
			if (IdSet.Contains(Edge.Source.NodeId) && IdSet.Contains(Edge.Target.NodeId))
			{
				NewClipboard.Edges.Add(Edge);
			}
		}
		Clipboard = MoveTemp(NewClipboard);
		return true;
	}

	TArray<int64> FCirrovaAuthoringSession::PasteClipboard()
	{
		TArray<int64> CreatedIds;
		if (Clipboard.Nodes.IsEmpty()) { return CreatedIds; }
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		if (Candidate.ModuleGraph.AssemblyId <= 0) { Candidate.ModuleGraph.AssemblyId = 1; }
		int64 MaxId = 0;
		for (const FCirrovaGraphSource& S : Candidate.ModuleGraph.Sources) { MaxId = FMath::Max(MaxId, S.StableId); }
		for (const FCirrovaGraphAnchor& A : Candidate.ModuleGraph.Anchors) { MaxId = FMath::Max(MaxId, A.StableId); }
		for (const FCirrovaGraphModule& M : Candidate.ModuleGraph.Modules) { MaxId = FMath::Max(MaxId, M.StableId); }
		int64 NextNode = MaxId + 1;
		int64 MaxEdge = 0;
		for (const FCirrovaGraphEdge& E : Candidate.ModuleGraph.Edges) { MaxEdge = FMath::Max(MaxEdge, E.StableId); }
		int64 NextEdge = MaxEdge + 1;
		TMap<int64, int64> OldToNew;
		for (const FCopiedNode& Copied : Clipboard.Nodes)
		{
			if (Copied.NodeKind == 0 && Clipboard.Sources.IsValidIndex(Copied.SourceIndex))
			{
				FCirrovaGraphSource Source = Clipboard.Sources[Copied.SourceIndex];
				const int64 OldId = Source.StableId;
				if (const FCirrovaGraphSource* Existing = Candidate.ModuleGraph.Sources.FindByPredicate([&](const FCirrovaGraphSource& S) { return S.Channel == Source.Channel; }))
				{
					OldToNew.Add(OldId, Existing->StableId);
					continue;
				}
				Source.StableId = NextNode++;
				OldToNew.Add(OldId, Source.StableId);
				Candidate.ModuleGraph.Sources.Add(Source);
				CreatedIds.Add(Source.StableId);
			}
			else if (Copied.NodeKind == 1 && Clipboard.Anchors.IsValidIndex(Copied.AnchorIndex))
			{
				FCirrovaGraphAnchor Anchor = Clipboard.Anchors[Copied.AnchorIndex];
				const int64 OldId = Anchor.StableId;
				if (const FCirrovaGraphAnchor* Existing = Candidate.ModuleGraph.Anchors.FindByPredicate([&](const FCirrovaGraphAnchor& A) { return A.Anchor == Anchor.Anchor; }))
				{
					OldToNew.Add(OldId, Existing->StableId);
					continue;
				}
				Anchor.StableId = NextNode++;
				OldToNew.Add(OldId, Anchor.StableId);
				Candidate.ModuleGraph.Anchors.Add(Anchor);
				CreatedIds.Add(Anchor.StableId);
			}
			else if (Copied.NodeKind == 2 && Clipboard.Modules.IsValidIndex(Copied.ModuleIndex))
			{
				FCirrovaGraphModule Module = Clipboard.Modules[Copied.ModuleIndex];
				const int64 OldId = Module.StableId;
				Module.StableId = NextNode++;
				OldToNew.Add(OldId, Module.StableId);
				Candidate.ModuleGraph.Modules.Add(Module);
				CreatedIds.Add(Module.StableId);
			}
		}
		for (const FCirrovaGraphEdge& SourceEdge : Clipboard.Edges)
		{
			const int64* NewSource = OldToNew.Find(SourceEdge.Source.NodeId);
			const int64* NewTarget = OldToNew.Find(SourceEdge.Target.NodeId);
			if (!NewSource || !NewTarget) { continue; }
			FCirrovaGraphEdge Edge = SourceEdge;
			Edge.StableId = NextEdge++;
			Edge.Source.NodeId = *NewSource;
			Edge.Target.NodeId = *NewTarget;
			Candidate.ModuleGraph.Edges.Add(Edge);
		}
		if (!CommitCandidate(Candidate, true))
		{
			return TArray<int64>();
		}
		return CreatedIds;
	}

	bool FCirrovaAuthoringSession::RenameRole(const FName OldRoleName, const FName NewRoleName)
	{
		if (OldRoleName.IsNone() || NewRoleName.IsNone())
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Role.NameInvalid")), TEXT("角色名不能为空。")) };
			return false;
		}
		if (OldRoleName == NewRoleName)
		{
			return true;
		}
		if (!Snapshot.RoleDeclarations.ContainsByPredicate([OldRoleName](const FCirrovaRoleDeclaration& D) { return D.RoleName == OldRoleName; }))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Role.NotFound")), FString::Printf(TEXT("角色 %s 未声明。"), *OldRoleName.ToString())) };
			return false;
		}
		if (Snapshot.RoleDeclarations.ContainsByPredicate([NewRoleName](const FCirrovaRoleDeclaration& D) { return D.RoleName == NewRoleName; }))
		{
			LastDiagnostics = { Diagnostics::MakeError(FName(TEXT("Role.Duplicate")), FString::Printf(TEXT("角色 %s 已存在。"), *NewRoleName.ToString())) };
			return false;
		}
		FCirrovaAuthoringSnapshot Candidate = Snapshot;
		for (FCirrovaRoleDeclaration& Declaration : Candidate.RoleDeclarations)
		{
			if (Declaration.RoleName == OldRoleName) { Declaration.RoleName = NewRoleName; }
		}
		for (FCirrovaRoleProviderBinding& Binding : Candidate.RoleProviderBindings)
		{
			if (Binding.RoleName == OldRoleName) { Binding.RoleName = NewRoleName; }
		}
		return CommitCandidate(Candidate, false);
	}

	bool FCirrovaAuthoringSession::Undo()
	{
		if (UndoStack.IsEmpty()) { return false; }
		RedoStack.Add(Snapshot);
		Snapshot = UndoStack.Pop();
		LastDiagnostics.Reset();
		return true;
	}

	bool FCirrovaAuthoringSession::Redo()
	{
		if (RedoStack.IsEmpty()) { return false; }
		UndoStack.Add(Snapshot);
		Snapshot = RedoStack.Pop();
		LastDiagnostics.Reset();
		return true;
	}

	void FCirrovaAuthoringSession::ClearHistory()
	{
		UndoStack.Reset();
		RedoStack.Reset();
	}

	TArray<FCirrovaConnectionSuggestion> FCirrovaAuthoringSession::SuggestConnections(
		const int64 SourceNodeId,
		const FName SourcePort
	) const
	{
		return SuggestModuleConnections(Snapshot.ModuleGraph, SourceNodeId, SourcePort, HostAnchors);
	}

	FCirrovaDiagnosticJumpTarget FCirrovaAuthoringSession::ResolveJumpTarget(const FCirrovaAuthoringDiagnostic& Diagnostic) const
	{
		FCirrovaDiagnosticJumpTarget Target;
		if (Diagnostic.NodeId > 0)
		{
			if (Snapshot.ModuleGraph.Sources.ContainsByPredicate([&](const FCirrovaGraphSource& S) { return S.StableId == Diagnostic.NodeId; }))
			{
				Target.bResolved = true; Target.FocusKind = FName(TEXT("SourceNode")); Target.NodeId = Diagnostic.NodeId;
				Target.PortName = Diagnostic.PortName;
				Target.Label = FString::Printf(TEXT("模块图控制源节点 %lld"), Diagnostic.NodeId);
				return Target;
			}
			if (Snapshot.ModuleGraph.Anchors.ContainsByPredicate([&](const FCirrovaGraphAnchor& A) { return A.StableId == Diagnostic.NodeId; }))
			{
				Target.bResolved = true; Target.FocusKind = FName(TEXT("AnchorNode")); Target.NodeId = Diagnostic.NodeId;
				Target.PortName = Diagnostic.PortName;
				Target.Label = FString::Printf(TEXT("模块图锚点节点 %lld"), Diagnostic.NodeId);
				return Target;
			}
			if (Snapshot.ModuleGraph.Modules.ContainsByPredicate([&](const FCirrovaGraphModule& M) { return M.StableId == Diagnostic.NodeId; }))
			{
				Target.bResolved = true; Target.FocusKind = FName(TEXT("ModuleNode")); Target.NodeId = Diagnostic.NodeId;
				Target.PortName = Diagnostic.PortName;
				Target.Label = FString::Printf(TEXT("模块节点 %lld（%s）"), Diagnostic.NodeId,
					*Snapshot.ModuleGraph.Modules.FindByPredicate([&](const FCirrovaGraphModule& M) { return M.StableId == Diagnostic.NodeId; })->TypeId.ToString());
				return Target;
			}
		}
		if (Diagnostic.EdgeId > 0 && Snapshot.ModuleGraph.Edges.ContainsByPredicate([&](const FCirrovaGraphEdge& E) { return E.StableId == Diagnostic.EdgeId; }))
		{
			Target.bResolved = true; Target.FocusKind = FName(TEXT("Edge")); Target.EdgeId = Diagnostic.EdgeId;
			Target.PortName = Diagnostic.PortName;
			Target.Label = FString::Printf(TEXT("模块图边 %lld"), Diagnostic.EdgeId);
			return Target;
		}
		if (!Diagnostic.RoleName.IsNone() && Snapshot.RoleDeclarations.ContainsByPredicate([&](const FCirrovaRoleDeclaration& D) { return D.RoleName == Diagnostic.RoleName; }))
		{
			Target.bResolved = true; Target.FocusKind = FName(TEXT("Role")); Target.RoleName = Diagnostic.RoleName;
			Target.PortName = Diagnostic.PortName;
			Target.Label = FString::Printf(TEXT("角色 %s"), *Diagnostic.RoleName.ToString());
			return Target;
		}
		if (!Diagnostic.ChannelName.IsNone())
		{
			const bool bChannel = Snapshot.ModuleGraph.Sources.ContainsByPredicate([&](const FCirrovaGraphSource& S) { return S.Channel == Diagnostic.ChannelName; })
				|| Snapshot.ControlGraph.Nodes.ContainsByPredicate([&](const FCirrovaControlGraphNode& N) { return N.Channel == Diagnostic.ChannelName; });
			if (bChannel)
			{
				Target.bResolved = true; Target.FocusKind = FName(TEXT("Channel")); Target.ChannelName = Diagnostic.ChannelName;
				Target.PortName = Diagnostic.PortName;
				Target.Label = FString::Printf(TEXT("通道 %s"), *Diagnostic.ChannelName.ToString());
				return Target;
			}
		}
		return Target;
	}

	FString FCirrovaResolvedModuleMode::Describe() const
	{
		return FString::Printf(TEXT("模块 %lld -> 执行模式 %u（类别掩码 0x%X，%s）"),
			StableId, ModeId, ClassMask, *ExecutionClassText);
	}

	FString FCirrovaModuleGraphValidationResult::Describe() const
	{
		FString Text = FString::Printf(TEXT("模块图校验：%s，预览修订=%llu\n"),
			bValid ? TEXT("通过") : TEXT("失败"), PreviewRevision);
		for (const FCirrovaResolvedModuleMode& Mode : ResolvedModes)
		{
			Text += FString::Printf(TEXT("  %s\n"), *Mode.Describe());
		}
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : Diagnostics)
		{
			Text += Diagnostic.ToText() + TEXT("\n");
		}
		return Text;
	}

	// ---- 旧车只读导入预览 ----

	FCirrovaLegacyImportPreview PreviewLegacyVehicleImport(const UCirrovaVehicleComponent* LegacyComponent)
	{
		FCirrovaLegacyImportPreview Preview;
		if (!LegacyComponent)
		{
			Preview.Diagnostics.Add(Diagnostics::MakeError(FName(TEXT("Import.SourceMissing")), TEXT("旧车组件为空，无法导入预览。")));
			return Preview;
		}
		Preview.SourceComponentPath = LegacyComponent->GetPathName();
		Preview.SourceActorPath = LegacyComponent->GetOwner() ? LegacyComponent->GetOwner()->GetPathName() : FString(TEXT("<transient-or-no-owner>"));

		FCirrovaAuthoringSnapshot& Candidate = Preview.Candidate;
		Candidate.SchemaVersion = 1;
		Candidate.ContractFamily = FName(TEXT("Cirrova.Default"));
		Candidate.ContractVersion = 1;
		Candidate.Preset = ECirrovaVehiclePreset::Wheeled;
		Candidate.RoleDeclarations = LegacyComponent->RoleDeclarations;
		Candidate.RoleProviderBindings = LegacyComponent->RoleProviderBindings;
		Candidate.WheelConfigs = LegacyComponent->WheelConfigs;
		Candidate.Axles = LegacyComponent->Axles;
		Candidate.DriveLayout = LegacyComponent->DriveLayout;

		const FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
		const auto AddItem = [&Preview](const TCHAR* Category, const FString& Key, const TCHAR* Status, const FString& Detail)
		{
			FCirrovaLegacyImportItem Item;
			Item.Category = Category;
			Item.Key = Key;
			Item.Status = Status;
			Item.Detail = Detail;
			Preview.Items.Add(MoveTemp(Item));
		};
		const auto AddDiff = [&Preview](const TCHAR* Path, const TCHAR* Change, const FString& Before, const FString& After)
		{
			FCirrovaDefinitionDiffEntry Entry;
			Entry.Path = Path;
			Entry.Change = Change;
			Entry.Before = Before;
			Entry.After = After;
			Preview.Diff.Add(MoveTemp(Entry));
		};

		// 1) 已接受显式模块图优先；否则由旧模块列表转换。
		bool bUsedAcceptedModuleGraph = false;
		FString AcceptedModuleJson;
		FString AcceptedModuleError;
		if (LegacyComponent->TrySaveModuleGraphJson(AcceptedModuleJson, AcceptedModuleError) && !AcceptedModuleJson.IsEmpty())
		{
			FCirrovaModuleGraphDocument ParsedGraph;
			if (FCirrovaModuleGraphDocument::FromJson(AcceptedModuleJson, ParsedGraph, AcceptedModuleError))
			{
				Candidate.ModuleGraph = ParsedGraph;
				Candidate.bUseModuleGraph = true;
				bUsedAcceptedModuleGraph = true;
				AddItem(TEXT("ModuleGraph"), TEXT("Accepted"), TEXT("Converted"), TEXT("使用组件已接受的显式模块图"));
			}
			else
			{
				Preview.Diagnostics.Add(Diagnostics::MakeWarning(FName(TEXT("Import.AcceptedModuleGraphParseFailed")), AcceptedModuleError));
			}
		}

		TMap<FName, TArray<int64>> ChannelToModules;
		TMap<int64, FName> ModuleTriggerPorts;
		TMap<int64, bool> ModulePresent;
		TMap<int64, FName> ModuleTypeById;
		TArray<FName> LegacyNamedChannels;
		if (bUsedAcceptedModuleGraph)
		{
			for (const FCirrovaGraphSource& Source : Candidate.ModuleGraph.Sources)
			{
				LegacyNamedChannels.AddUnique(Source.Channel);
			}
			for (const FCirrovaGraphModule& Module : Candidate.ModuleGraph.Modules)
			{
				ModulePresent.Add(Module.StableId, true);
				ModuleTypeById.Add(Module.StableId, Module.TypeId);
			}
		}
		else
		{
			Candidate.ModuleGraph = FCirrovaModuleGraphDocument();
			Candidate.ModuleGraph.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
			Candidate.ModuleGraph.AssemblyId = 7001;
			TSet<int64> UsedModuleIds;
			int64 NextAssignedId = 1001;
			for (const FCirrovaModuleConfig& Module : LegacyComponent->Modules)
			{
				if (Module.StableId > NextAssignedId) { NextAssignedId = Module.StableId; }
			}
			++NextAssignedId;
			TArray<int64> AssignedIds;
			AssignedIds.Reserve(LegacyComponent->Modules.Num());
			for (int32 Index = 0; Index < LegacyComponent->Modules.Num(); ++Index)
			{
				const FCirrovaModuleConfig& Config = LegacyComponent->Modules[Index];
				int64 StableId = Config.StableId > 0 ? Config.StableId : 0;
				if (StableId <= 0 || UsedModuleIds.Contains(StableId))
				{
					StableId = NextAssignedId++;
					Preview.Diagnostics.Add(Diagnostics::MakeWarning(
						FName(TEXT("Import.ModuleStableIdAssigned")),
						FString::Printf(TEXT("旧模块索引 %d（%s）缺少唯一稳定 ID，导入候选分配为 %lld。"),
							Index, *Config.TypeId.ToString(), StableId)));
				}
				UsedModuleIds.Add(StableId);
				AssignedIds.Add(StableId);

				FCirrovaModuleTypeDescriptor Descriptor;
				if (!Registry.GetDescriptor(Config.TypeId, Descriptor))
				{
					AddItem(TEXT("Module"), FString::Printf(TEXT("%s(%lld)"), *Config.TypeId.ToString(), StableId),
						TEXT("Unmatched"), TEXT("模块类型未注册，未加入候选模块图"));
					Preview.Diagnostics.Add(Diagnostics::MakeWarning(
						FName(TEXT("Import.UnmatchedModuleType")),
						FString::Printf(TEXT("旧模块 %lld 的类型 %s 未注册，已列为未匹配项。"), StableId, *Config.TypeId.ToString())));
					Preview.UnmatchedKeys.Add(Config.TypeId);
					ModulePresent.Add(StableId, false);
					ModuleTypeById.Add(StableId, Config.TypeId);
					continue;
				}

				FCirrovaGraphModule& GraphModule = Candidate.ModuleGraph.Modules.AddDefaulted_GetRef();
				GraphModule.StableId = StableId;
				GraphModule.TypeId = Config.TypeId;
				GraphModule.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
				GraphModule.bEnabled = Config.bEnabled;
				GraphModule.LocalTransform = Config.LocalTransform;
				GraphModule.Parameters = Config.Parameters;
				ModulePresent.Add(StableId, true);
				ModuleTypeById.Add(StableId, Config.TypeId);

				for (const TPair<FName, float>& Parameter : Config.Parameters)
				{
					TMap<FName, float> Single;
					Single.Add(Parameter.Key, Parameter.Value);
					FString SingleError;
					const bool bSingleOk = Registry.ValidateParameters(Config.TypeId, Single, SingleError);
					AddItem(TEXT("ModuleParameter"),
						FString::Printf(TEXT("%s.%s"), *Config.TypeId.ToString(), *Parameter.Key.ToString()),
						bSingleOk ? TEXT("Valid") : TEXT("Invalid"),
						FString::Printf(TEXT("值=%g %s"), Parameter.Value, *SingleError));
					if (!bSingleOk)
					{
						Preview.Diagnostics.Add(Diagnostics::MakeError(
							FName(TEXT("Import.ModuleParameterInvalid")),
							FString::Printf(TEXT("模块 %lld（%s）参数 %s 非法：%s"),
								StableId, *Config.TypeId.ToString(), *Parameter.Key.ToString(), *SingleError)));
					}
				}
				if (Config.Parameters.IsEmpty())
				{
					AddItem(TEXT("ModuleParameter"), Config.TypeId.ToString(), TEXT("Defaults"), TEXT("未覆写参数，使用 schema 默认值"));
				}

				FName TriggerChannel = Config.TriggerChannel;
				if (TriggerChannel.IsNone())
				{
					TriggerChannel = FName(*FString::Printf(TEXT("LegacyTrigger.%lld"), StableId));
					AddItem(TEXT("ControlChannel"), TriggerChannel.ToString(), TEXT("Synthesized"),
						FString::Printf(TEXT("模块 %lld 未命名触发通道，已生成候选命名通道"), StableId));
				}
				else
				{
					LegacyNamedChannels.AddUnique(TriggerChannel);
					AddItem(TEXT("ControlChannel"), TriggerChannel.ToString(), TEXT("Named"),
						FString::Printf(TEXT("模块 %lld 的命名触发通道"), StableId));
				}
				ChannelToModules.FindOrAdd(TriggerChannel).Add(StableId);
				ModuleTriggerPorts.Add(StableId, Descriptor.Ports.IsEmpty() ? FName(TEXT("Trigger")) : Descriptor.Ports[0].Name);

				for (const FCirrovaPortSchema& Port : Descriptor.Ports)
				{
					if (Port.Domain == CirrovaContainer::EDomain::Rotational1D)
					{
						AddItem(TEXT("MechanicalPort"), FString::Printf(TEXT("%s.%s"), *Config.TypeId.ToString(), *Port.Name.ToString()),
							TEXT("ManualWiringRequired"), TEXT("旧模块轴端口未携带锚点接线，需在新模块图中手动连接"));
						Preview.ManualFollowUps.Add(FString::Printf(TEXT("模块 %lld（%s）轴端口 %s 需要手动连接宿主锚点"),
							StableId, *Config.TypeId.ToString(), *Port.Name.ToString()));
					}
				}
			}

			TSet<int64> UsedNodeIds;
			for (const FCirrovaGraphModule& Module : Candidate.ModuleGraph.Modules) { UsedNodeIds.Add(Module.StableId); }
			int64 NextSourceId = 1;
			int64 NextEdgeId = 1;
			for (const TPair<FName, TArray<int64>>& Pair : ChannelToModules)
			{
				while (UsedNodeIds.Contains(NextSourceId)) { ++NextSourceId; }
				FCirrovaGraphSource& Source = Candidate.ModuleGraph.Sources.AddDefaulted_GetRef();
				Source.StableId = NextSourceId++;
				Source.Channel = Pair.Key;
				UsedNodeIds.Add(Source.StableId);
				for (const int64 ModuleId : Pair.Value)
				{
					FCirrovaGraphEdge& Edge = Candidate.ModuleGraph.Edges.AddDefaulted_GetRef();
					Edge.StableId = NextEdgeId++;
					Edge.Source.NodeId = Source.StableId;
					Edge.Source.Port = CirrovaModuleGraph::SourcePort;
					Edge.Target.NodeId = ModuleId;
					Edge.Target.Port = ModuleTriggerPorts.FindRef(ModuleId);
				}
				AddItem(TEXT("ControlChannel"), Pair.Key.ToString(), TEXT("MappedToModuleTrigger"),
					FString::Printf(TEXT("源节点 %lld 连接 %d 个模块 Trigger"), Source.StableId, Pair.Value.Num()));
			}
			Candidate.bUseModuleGraph = !Candidate.ModuleGraph.Modules.IsEmpty() || !Candidate.ModuleGraph.Sources.IsEmpty();
			if (IsDefinitionSnapshotEmptyGraph(Candidate.ModuleGraph))
			{
				Candidate.ModuleGraph.AssemblyId = 1;
				Candidate.bUseModuleGraph = false;
			}
		}

		// 2) 已接受控制图（只读 JSON）。
		FString ControlJson;
		FString ControlError;
		if (LegacyComponent->TrySaveControlGraphJson(ControlJson, ControlError) && !ControlJson.IsEmpty())
		{
			FCirrovaControlGraphDocument ParsedControl;
			if (FCirrovaControlGraphDocument::FromJson(ControlJson, ParsedControl, ControlError))
			{
				Candidate.ControlGraph = ParsedControl;
				Candidate.bUseControlGraph = true;
				AddItem(TEXT("ControlGraph"), TEXT("Accepted"), TEXT("Converted"),
					FString::Printf(TEXT("%d 个节点，%d 条边"), ParsedControl.Nodes.Num(), ParsedControl.Edges.Num()));
			}
			else
			{
				Preview.Diagnostics.Add(Diagnostics::MakeWarning(FName(TEXT("Import.ControlGraphParseFailed")), ControlError));
			}
		}
		else
		{
			AddItem(TEXT("ControlGraph"), TEXT("None"), TEXT("Absent"), TEXT("未找到已接受控制图，保持无控制图"));
		}

		// 命名控制通道与模块触发源/控制图输出匹配检查。
		TSet<FName> GraphSourceChannels;
		for (const FCirrovaGraphSource& Source : Candidate.ModuleGraph.Sources) { GraphSourceChannels.Add(Source.Channel); }
		if (Candidate.bUseControlGraph)
		{
			TSet<FName> ControlOutputChannels;
			for (const FCirrovaControlGraphNode& Node : Candidate.ControlGraph.Nodes)
			{
				if (Node.Type != CirrovaControlGraph::TypeOutput || Node.Channel.IsNone()) { continue; }
				ControlOutputChannels.Add(Node.Channel);
				if (GraphSourceChannels.Contains(Node.Channel))
				{
					AddItem(TEXT("ControlChannel"), Node.Channel.ToString(), TEXT("MatchedControlGraph"),
						TEXT("控制图 Output 通道匹配到模块触发源"));
				}
				else
				{
					AddItem(TEXT("ControlChannel"), Node.Channel.ToString(), TEXT("UnmatchedControlGraph"),
						TEXT("控制图 Output 通道没有对应模块触发源"));
					Preview.Diagnostics.Add(Diagnostics::MakeWarning(
						FName(TEXT("Import.ControlChannelUnmatched")),
						FString::Printf(TEXT("控制图输出通道 %s 未匹配到模块图控制源。"), *Node.Channel.ToString())));
					Preview.UnmatchedKeys.Add(Node.Channel);
				}
			}
			for (const FName Channel : GraphSourceChannels)
			{
				if (!ControlOutputChannels.Contains(Channel))
				{
					AddItem(TEXT("ControlChannel"), Channel.ToString(), TEXT("NoControlGraphOutput"),
						TEXT("命名通道由宿主输入/行为直接写入，无控制图输出"));
				}
			}
		}
		else
		{
			for (const FName Channel : LegacyNamedChannels)
			{
				AddItem(TEXT("ControlChannel"), Channel.ToString(), TEXT("NamedModuleTrigger"),
					TEXT("无控制图；命名通道作为模块触发源"));
			}
		}

		// 3) 旧视觉键、骨骼、碰撞策略与角色链检查。
		TMap<int64, int32> WheelIdToIndex;
		for (int32 Index = 0; Index < Candidate.WheelConfigs.Num(); ++Index)
		{
			const FCirrovaWheelConfig& Wheel = Candidate.WheelConfigs[Index];
			const int64 WheelId = ResolveLegacyWheelStableId(Wheel, Index);
			if (!WheelIdToIndex.Contains(WheelId)) { WheelIdToIndex.Add(WheelId, Index); }
			if (Wheel.StableId < 0)
			{
				AddItem(TEXT("Wheel"), FString::Printf(TEXT("index:%d"), Index), TEXT("DefaultStableId"),
					FString::Printf(TEXT("按索引解析稳定 ID 为 %lld"), WheelId));
			}
		}

		TMap<int64, FName> ProviderWheelToRole;
		for (const FCirrovaRoleProviderBinding& Binding : Candidate.RoleProviderBindings)
		{
			if (Binding.ProviderKind == ECirrovaRoleProviderKind::Wheel && Binding.StableId >= 0)
			{
				ProviderWheelToRole.Add(Binding.StableId, Binding.RoleName);
			}
		}
		TMap<FName, TArray<FString>> RoleConsumers;
		const TArray<FCirrovaVisualBinding>& VisualBindings = LegacyComponent->GetVisualBindings();
		int32 BoneReferenceCount = 0;
		int32 CollisionPolicyCount = 0;
		for (int32 BindingIndex = 0; BindingIndex < VisualBindings.Num(); ++BindingIndex)
		{
			const FCirrovaVisualBinding& Binding = VisualBindings[BindingIndex];
			const FString TargetKey = Binding.TargetKey.ToString();
			const FString ConsumerName = FString::Printf(TEXT("VisualBinding[%d]"), BindingIndex);
			int64 StableId = -1;
			if (ParsePrefixedStableId(TargetKey, TEXT("Wheel."), StableId))
			{
				if (WheelIdToIndex.Contains(StableId))
				{
					const FName ProviderKey(*FString::Printf(TEXT("Wheel.%lld"), StableId));
					const FName* Role = ProviderWheelToRole.Find(StableId);
					AddItem(TEXT("VisualKey"), TargetKey, TEXT("MatchedWheel"),
						FString::Printf(TEXT("%s -> 角色 %s -> %s"), *ProviderKey.ToString(),
							Role ? *Role->ToString() : TEXT("<未解析>"), *ConsumerName));
					if (!Role)
					{
						Preview.Diagnostics.Add(Diagnostics::MakeWarning(
							FName(TEXT("Import.RoleUnresolved")),
							FString::Printf(TEXT("视觉键 %s 对应的车轮提供者没有角色映射。"), *TargetKey)));
						Preview.ManualFollowUps.Add(FString::Printf(TEXT("为 %s 补充角色声明与提供者映射"), *TargetKey));
					}
					RoleConsumers.FindOrAdd(Role ? *Role : NAME_None).Add(ConsumerName + TEXT(":") + TargetKey);
				}
				else
				{
					AddItem(TEXT("VisualKey"), TargetKey, TEXT("Unmatched"), TEXT("车轮稳定 ID 未匹配到轮配置"));
					Preview.Diagnostics.Add(Diagnostics::MakeWarning(
						FName(TEXT("Import.UnmatchedVisualKey")),
						FString::Printf(TEXT("视觉键 %s 未匹配到任何轮配置。"), *TargetKey)));
					Preview.UnmatchedKeys.AddUnique(Binding.TargetKey);
				}
			}
			else if (ParsePrefixedStableId(TargetKey, TEXT("Module."), StableId))
			{
				if (ModulePresent.Contains(StableId) && ModulePresent[StableId])
				{
					AddItem(TEXT("VisualKey"), TargetKey, TEXT("MatchedModule"),
						FString::Printf(TEXT("Module.%lld -> 模块类型 %s -> %s"),
							StableId, *ModuleTypeById.FindRef(StableId).ToString(), *ConsumerName));
				}
				else
				{
					AddItem(TEXT("VisualKey"), TargetKey, TEXT("Unmatched"), TEXT("模块稳定 ID 未匹配到候选模块"));
					Preview.Diagnostics.Add(Diagnostics::MakeWarning(
						FName(TEXT("Import.UnmatchedVisualKey")),
						FString::Printf(TEXT("视觉键 %s 未匹配到已转换模块。"), *TargetKey)));
					Preview.UnmatchedKeys.AddUnique(Binding.TargetKey);
				}
			}
			else
			{
				AddItem(TEXT("VisualKey"), TargetKey, TEXT("Unmatched"), TEXT("不是 Wheel.<id>/Module.<id> 旧视觉键"));
				Preview.Diagnostics.Add(Diagnostics::MakeWarning(
					FName(TEXT("Import.UnmatchedVisualKey")),
					FString::Printf(TEXT("视觉键 %s 格式未匹配。"), *TargetKey)));
				Preview.UnmatchedKeys.AddUnique(Binding.TargetKey);
			}

			if (!Binding.BoneName.IsNone())
			{
				++BoneReferenceCount;
				AddItem(TEXT("Bone"), TargetKey, TEXT("PreservedOnInstance"),
					FString::Printf(TEXT("骨骼=%s（定义资产无表现目标引用，保留在实例侧）"), *Binding.BoneName.ToString()));
				Preview.ManualFollowUps.Add(FString::Printf(TEXT("视觉目标 %s 的骨骼 %s 需在实例表现迁移中保留/校验"),
					*TargetKey, *Binding.BoneName.ToString()));
			}
			if (!Binding.bEnabled)
			{
				AddItem(TEXT("VisualBindingState"), TargetKey, TEXT("DisabledOnInstance"),
					TEXT("旧视觉绑定已禁用；候选定义不包含视觉目标引用"));
			}
			{
				++CollisionPolicyCount;
				AddItem(TEXT("CollisionPolicy"), TargetKey, TEXT("PreservedOnInstance"),
					FString::Printf(TEXT("碰撞策略=%s；抑制启用模式=%s；保留在实例碰撞策略侧"),
						*DescribeCollisionMode(Binding.CollisionMode),
						*DescribeCollisionEnabled(Binding.SuppressedCollisionMode)));
				Preview.ManualFollowUps.Add(FString::Printf(TEXT("视觉目标 %s 的碰撞策略（%s）需在实例侧保留（定义资产不保存场景组件/碰撞引用）"),
					*TargetKey, *DescribeCollisionMode(Binding.CollisionMode)));
			}
		}

		// 角色链与字段可用性文本。
		TSet<FName> LinkRoles;
		for (const FCirrovaRoleProviderBinding& Binding : Candidate.RoleProviderBindings)
		{
			if (Binding.ProviderKind != ECirrovaRoleProviderKind::Wheel || Binding.StableId < 0) { continue; }
			const FString ProviderKey = FString::Printf(TEXT("Wheel.%lld"), Binding.StableId);
			TArray<FString> Consumers = RoleConsumers.FindRef(Binding.RoleName);
			if (Consumers.IsEmpty()) { Consumers.Add(TEXT("RoleBinding")); }
			for (const FString& Consumer : Consumers)
			{
				const TArray<FCirrovaRoleLinkInfo> Links = BuildRoleLinks(
					Candidate.RoleDeclarations, Candidate.RoleProviderBindings,
					{ ProviderKey }, { Consumer }, 1);
				for (const FCirrovaRoleLinkInfo& Link : Links)
				{
					Preview.RoleLinkLines.Add(Link.Describe());
					LinkRoles.Add(Link.RoleName);
				}
			}
		}
		for (const FCirrovaRoleDeclaration& Declaration : Candidate.RoleDeclarations)
		{
			if (!LinkRoles.Contains(Declaration.RoleName))
			{
				Preview.RoleLinkLines.Add(FString::Printf(TEXT("提供者 <无> -> 角色 %s -> 消费者 <无> | 字段不可用：无提供者映射"),
					*Declaration.RoleName.ToString()));
			}
		}

		// 4) 差异报告。
		AddDiff(TEXT("SchemaVersion"), TEXT("Migrated"), TEXT("LegacyComponent"), TEXT("1"));
		AddDiff(TEXT("Preset"), TEXT("Set"), TEXT("-"), TEXT("Wheeled"));
		AddDiff(TEXT("DriveLayout"), TEXT("Copied"), FString::FromInt(static_cast<int32>(LegacyComponent->DriveLayout)),
			FString::FromInt(static_cast<int32>(Candidate.DriveLayout)));
		AddDiff(TEXT("RoleDeclarations"), TEXT("Copied"),
			FString::FromInt(LegacyComponent->RoleDeclarations.Num()), FString::FromInt(Candidate.RoleDeclarations.Num()));
		AddDiff(TEXT("RoleProviderBindings"), TEXT("Copied"),
			FString::FromInt(LegacyComponent->RoleProviderBindings.Num()), FString::FromInt(Candidate.RoleProviderBindings.Num()));
		AddDiff(TEXT("WheelConfigs"), TEXT("Copied"),
			FString::FromInt(LegacyComponent->WheelConfigs.Num()), FString::FromInt(Candidate.WheelConfigs.Num()));
		AddDiff(TEXT("Axles"), TEXT("Copied"),
			FString::FromInt(LegacyComponent->Axles.Num()), FString::FromInt(Candidate.Axles.Num()));
		AddDiff(TEXT("Modules"), TEXT("Converted"),
			FString::FromInt(LegacyComponent->Modules.Num()), FString::FromInt(Candidate.ModuleGraph.Modules.Num()));
		AddDiff(TEXT("ControlChannels"), TEXT("Converted"),
			JoinNameList(LegacyNamedChannels), JoinNameList([&Candidate]()
			{
				TArray<FName> Channels;
				for (const FCirrovaGraphSource& Source : Candidate.ModuleGraph.Sources) { Channels.AddUnique(Source.Channel); }
				return Channels;
			}()));
		AddDiff(TEXT("ControlGraph"), TEXT("Checked"),
			LegacyComponent->GetLastControlGraphError().IsEmpty() ? TEXT("CheckAccepted") : TEXT("CheckAcceptedWithError"),
			Candidate.bUseControlGraph ? TEXT("Converted") : TEXT("Absent"));
		AddDiff(TEXT("VisualBindings"), TEXT("NotPersistedInDefinition"),
			FString::FromInt(VisualBindings.Num()), TEXT("0（保留在实例表现侧）"));
		AddDiff(TEXT("BoneReferences"), TEXT("PreservedOnInstance"),
			FString::FromInt(BoneReferenceCount), FString::FromInt(BoneReferenceCount));
		AddDiff(TEXT("CollisionPolicies"), TEXT("PreservedOnInstance"),
			FString::FromInt(CollisionPolicyCount), FString::FromInt(CollisionPolicyCount));
		AddDiff(TEXT("Unmatched"), TEXT("Reported"), TEXT("0"), FString::FromInt(Preview.UnmatchedKeys.Num()));

		// 5) 候选校验（模块图共享编译校验 + 定义静态校验）。
		if (Candidate.bUseModuleGraph)
		{
			Preview.CandidateValidation = ValidateModuleGraphForHost(Candidate.ModuleGraph, GetStandardHostAnchors());
			Preview.Diagnostics.Append(Preview.CandidateValidation.Diagnostics);
		}
		UCirrovaVehicleDefinition* TransientDefinition = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
		ApplySnapshotToDefinition(Candidate, TransientDefinition);
		TArray<FCirrovaDefinitionDiagnostic> DefinitionDiagnostics;
		FCirrovaDefinitionCompiler::ValidateStatic(TransientDefinition, DefinitionDiagnostics);
		Diagnostics::AppendConverted(Preview.Diagnostics, DefinitionDiagnostics);
		Preview.bCandidateValid = !Preview.HasErrors()
			&& (!Candidate.bUseModuleGraph || Preview.CandidateValidation.bValid);
		return Preview;
	}

	FString FCirrovaLegacyImportPreview::BuildCandidateCanonicalText() const
	{
		FString Text;
		FString Error;
		if (!SerializeSnapshotCanonical(Candidate, Text, Error))
		{
			return FString::Printf(TEXT("candidate_serialization_failed: %s"), *Error);
		}
		return Text;
	}

	FString FCirrovaLegacyImportPreview::BuildReportText() const
	{
		FString Text = FString::Printf(
			TEXT("Cirrova 旧车只读导入预览\n源 Actor：%s\n源组件：%s\n候选有效：%s\n"),
			*SourceActorPath, *SourceComponentPath, bCandidateValid ? TEXT("是") : TEXT("否"));
		Text += TEXT("\n== 诊断 ==\n") + (Diagnostics.IsEmpty() ? FString(TEXT("<无>\n")) : Diagnostics::JoinText(Diagnostics, TEXT("\n")) + TEXT("\n"));
		Text += TEXT("\n== 转换条目 ==\n");
		for (const FCirrovaLegacyImportItem& Item : Items)
		{
			Text += FString::Printf(TEXT("[%s] %s | %s | %s\n"), *Item.Category, *Item.Key, *Item.Status, *Item.Detail);
		}
		Text += TEXT("\n== 差异报告 ==\n");
		for (const FCirrovaDefinitionDiffEntry& Entry : Diff)
		{
			Text += FString::Printf(TEXT("%s | %s | 旧：%s | 候选：%s\n"), *Entry.Path, *Entry.Change, *Entry.Before, *Entry.After);
		}
		Text += TEXT("\n== 提供者 -> 已解析角色 -> 消费者 / 字段可用性 ==\n");
		for (const FString& Line : RoleLinkLines) { Text += Line + TEXT("\n"); }
		Text += TEXT("\n== 未匹配项 ==\n");
		for (const FName Key : UnmatchedKeys) { Text += Key.ToString() + TEXT("\n"); }
		Text += TEXT("\n== 需人工/实例侧处理 ==\n");
		for (const FString& FollowUp : ManualFollowUps) { Text += FollowUp + TEXT("\n"); }
		return Text;
	}

	FString FCirrovaLegacyImportPreview::ToJsonText() const
	{
		return FString::Printf(TEXT("{\"candidate_valid\":%s,\"diagnostic_count\":%d,\"item_count\":%d,\"diff_count\":%d,\"unmatched_count\":%d,\"source\":\"%s\"}"),
			bCandidateValid ? TEXT("true") : TEXT("false"), Diagnostics.Num(), Items.Num(), Diff.Num(), UnmatchedKeys.Num(),
			*EscapeForJson(SourceComponentPath));
	}

	bool SaveLegacyImportExplicit(
		const FCirrovaLegacyImportPreview& Preview,
		const FString& OutputDirectory,
		FString& OutCandidatePath,
		FString& OutReportPath,
		FString& OutError
	)
	{
		OutError.Reset();
		OutCandidatePath.Reset();
		OutReportPath.Reset();
		if (OutputDirectory.IsEmpty())
		{
			OutError = TEXT("显式另存需要非空输出目录。");
			return false;
		}
		if (!IFileManager::Get().MakeDirectory(*OutputDirectory, true))
		{
			OutError = TEXT("无法创建输出目录：") + OutputDirectory;
			return false;
		}
		OutCandidatePath = FPaths::Combine(OutputDirectory, TEXT("candidate.txt"));
		OutReportPath = FPaths::Combine(OutputDirectory, TEXT("report.txt"));
		if (!FFileHelper::SaveStringToFile(Preview.BuildCandidateCanonicalText(), *OutCandidatePath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
		{
			OutError = TEXT("无法写出候选文件：") + OutCandidatePath;
			return false;
		}
		if (!FFileHelper::SaveStringToFile(Preview.BuildReportText(), *OutReportPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
		{
			OutError = TEXT("无法写出差异报告：") + OutReportPath;
			return false;
		}
		return true;
	}

	// ---- Cook 前校验、迁移与序列化守卫 ----

	namespace
	{
		void CollectForbiddenPropertyPaths(
			const UStruct* Struct,
			const FString& Prefix,
			TSet<const UStruct*>& Visited,
			TArray<FString>& OutPaths
		)
		{
			if (!Struct || Visited.Contains(Struct)) { return; }
			Visited.Add(Struct);
			for (TFieldIterator<FProperty> It(Struct); It; ++It)
			{
				const FProperty* Property = *It;
				const FString Path = Prefix.IsEmpty() ? Property->GetName() : Prefix + TEXT(".") + Property->GetName();
				const FString TypeText = Property->GetCPPType();
				FString Token;
				if (IsForbiddenToken(TypeText, Token) || IsForbiddenToken(Path, Token))
				{
					OutPaths.Add(FString::Printf(TEXT("%s（类型 %s 命中禁用标记 %s）"), *Path, *TypeText, *Token));
				}
				const FStructProperty* StructProperty = CastField<FStructProperty>(Property);
				if (StructProperty)
				{
					CollectForbiddenPropertyPaths(StructProperty->Struct, Path, Visited, OutPaths);
				}
				const FArrayProperty* ArrayProperty = CastField<FArrayProperty>(Property);
				if (ArrayProperty && ArrayProperty->Inner)
				{
					if (const FStructProperty* InnerStruct = CastField<FStructProperty>(ArrayProperty->Inner))
					{
						CollectForbiddenPropertyPaths(InnerStruct->Struct, Path, Visited, OutPaths);
					}
				}
			}
		}
	}

	bool FindForbiddenSerializedProperties(const UStruct* Struct, TArray<FString>& OutPropertyPaths)
	{
		OutPropertyPaths.Reset();
		TSet<const UStruct*> Visited;
		CollectForbiddenPropertyPaths(Struct, FString(), Visited, OutPropertyPaths);
		return OutPropertyPaths.IsEmpty();
	}

	bool ScanForbiddenRuntimeReferences(const FString& Text, TArray<FCirrovaAuthoringDiagnostic>& OutDiagnostics)
	{
		FString Token;
		if (!IsForbiddenToken(Text, Token))
		{
			return true;
		}
		FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(
			FName(TEXT("Cook.ForbiddenRuntimeReference")),
			FString::Printf(TEXT("规范序列化数据包含禁止的运行时/编辑器图节点标记：%s。"), *Token));
		Diagnostic.Expected = TEXT("仅包含可序列化规范字段（模块图/控制图/定义/角色/参数）");
		Diagnostic.Actual = Token;
		Diagnostic.SuggestedAction = TEXT("从保存数据中移除 PT 指针、运行时句柄或编辑器图节点；只保存稳定 ID 与规范字段");
		OutDiagnostics.Add(MoveTemp(Diagnostic));
		return false;
	}

	bool MigrateSnapshotToCurrent(
		FCirrovaAuthoringSnapshot& InOutSnapshot,
		TArray<FCirrovaAuthoringDiagnostic>* OutDiagnostics
	)
	{
		bool bOk = true;
		if (InOutSnapshot.SchemaVersion > 1)
		{
			FCirrovaAuthoringDiagnostic Diag = Diagnostics::MakeError(FName(TEXT("Cook.VersionUnsupported")),
				FString::Printf(TEXT("定义 Schema 版本 %d 高于当前支持版本 1。"), InOutSnapshot.SchemaVersion));
			Diag.Expected = TEXT("SchemaVersion <= 1");
			Diag.Actual = FString::FromInt(InOutSnapshot.SchemaVersion);
			Diag.SuggestedAction = TEXT("升级 Cirrova 插件或移除不支持的版本字段");
			if (OutDiagnostics) { OutDiagnostics->Add(Diag); }
			bOk = false;
		}
		else if (InOutSnapshot.SchemaVersion < 1)
		{
			InOutSnapshot.SchemaVersion = 1;
			if (OutDiagnostics)
			{
				OutDiagnostics->Add(Diagnostics::MakeInfo(FName(TEXT("Cook.MigrationApplied")),
					TEXT("已将定义 SchemaVersion 迁移到 1。")));
			}
		}
		if (InOutSnapshot.ContractVersion < 1)
		{
			InOutSnapshot.ContractVersion = 1;
			if (OutDiagnostics)
			{
				OutDiagnostics->Add(Diagnostics::MakeInfo(FName(TEXT("Cook.MigrationApplied")),
					TEXT("已将 ContractVersion 迁移到 1。")));
			}
		}
		if (InOutSnapshot.ContractFamily.IsNone())
		{
			InOutSnapshot.ContractFamily = FName(TEXT("Cirrova.Default"));
		}
		for (FCirrovaGraphModule& Module : InOutSnapshot.ModuleGraph.Modules)
		{
			if (Module.TypeVersion <= 0)
			{
				Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
				if (OutDiagnostics)
				{
					OutDiagnostics->Add(Diagnostics::MakeInfo(FName(TEXT("Cook.MigrationApplied")),
						FString::Printf(TEXT("模块 %lld（%s）TypeVersion 已迁移到 %d。"),
							Module.StableId, *Module.TypeId.ToString(), CirrovaModuleGraph::EffectorTypeVersion)));
				}
			}
			else if (Module.TypeVersion > CirrovaModuleGraph::EffectorTypeVersion)
			{
				FCirrovaAuthoringDiagnostic Diag = Diagnostics::MakeError(FName(TEXT("Cook.ModuleVersionUnsupported")),
					FString::Printf(TEXT("模块 %lld（%s）版本 %d 高于当前支持版本 %d。"),
						Module.StableId, *Module.TypeId.ToString(), Module.TypeVersion, CirrovaModuleGraph::EffectorTypeVersion));
				Diag.NodeId = Module.StableId;
				Diag.Expected = FString::Printf(TEXT("TypeVersion <= %d"), CirrovaModuleGraph::EffectorTypeVersion);
				Diag.Actual = FString::FromInt(Module.TypeVersion);
				Diag.SuggestedAction = TEXT("升级插件或迁移模块版本");
				if (OutDiagnostics) { OutDiagnostics->Add(Diag); }
				bOk = false;
			}
		}
		if (InOutSnapshot.ModuleGraph.AssemblyId <= 0)
		{
			InOutSnapshot.ModuleGraph.AssemblyId = 1;
		}
		if (InOutSnapshot.ControlGraph.SchemaVersion > CirrovaControlGraph::SchemaVersion)
		{
			FCirrovaAuthoringDiagnostic Diag = Diagnostics::MakeError(FName(TEXT("Cook.ControlGraphVersionUnsupported")),
				FString::Printf(TEXT("控制图 Schema 版本 %d 高于当前支持版本 %d。"),
					InOutSnapshot.ControlGraph.SchemaVersion, CirrovaControlGraph::SchemaVersion));
			if (OutDiagnostics) { OutDiagnostics->Add(Diag); }
			bOk = false;
		}
		return bOk;
	}

	FString FCirrovaPreCookReport::Describe() const
	{
		FString Text = FString::Printf(TEXT("Cook 前校验：%s，需要迁移：%s，规范哈希：%llu\n"),
			bPassed ? TEXT("通过") : TEXT("失败"),
			bMigrationRequired ? TEXT("是") : TEXT("否"),
			static_cast<unsigned long long>(CanonicalHash));
		for (const FName Category : CheckedCategories)
		{
			Text += FString::Printf(TEXT("  已检查类别：%s\n"), *Category.ToString());
		}
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : Diagnostics)
		{
			Text += Diagnostic.ToText() + TEXT("\n");
		}
		return Text;
	}

	FCirrovaPreCookReport ValidateSnapshotForCook(const FCirrovaPreCookInput& Input)
	{
		FCirrovaPreCookReport Report;
		const auto AddCategory = [&Report](const TCHAR* Category) { Report.CheckedCategories.AddUnique(FName(Category)); };
		const auto AddDiag = [&Report, &Input](FCirrovaAuthoringDiagnostic Diagnostic)
		{
			if (!Input.AssetPath.IsEmpty() && Diagnostic.AssetPath.IsEmpty()) { Diagnostic.AssetPath = Input.AssetPath; }
			Report.Diagnostics.Add(MoveTemp(Diagnostic));
		};

		AddCategory(TEXT("Version"));
		const bool bNeedsMigration = Input.Snapshot.SchemaVersion < 1
			|| Input.Snapshot.ContractVersion < 1
			|| Input.Snapshot.ModuleGraph.Modules.ContainsByPredicate([](const FCirrovaGraphModule& Module)
			{
				return Module.TypeVersion <= 0;
			});
		FCirrovaAuthoringSnapshot Mutable = Input.Snapshot;
		TArray<FCirrovaAuthoringDiagnostic> MigrationDiagnostics;
		const bool bMigrationOk = MigrateSnapshotToCurrent(Mutable, &MigrationDiagnostics);
		for (const FCirrovaAuthoringDiagnostic& Diagnostic : MigrationDiagnostics)
		{
			if (Diagnostic.IsError()) { AddDiag(Diagnostic); }
		}
		if (bNeedsMigration)
		{
			Report.bMigrationRequired = true;
			AddDiag(Diagnostics::MakeWarning(FName(TEXT("Cook.MigrationRequired")),
				TEXT("规范数据是旧版本；Cook 前应调用显式迁移并重新保存。")));
		}
		if (bMigrationOk && bNeedsMigration)
		{
			AddDiag(Diagnostics::MakeInfo(FName(TEXT("Cook.MigrationPreviewOk")),
				TEXT("旧版本副本可按当前规范迁移；原输入未被隐式修改。")));
		}

		AddCategory(TEXT("ModuleTypes"));
		const FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
		for (const FCirrovaGraphModule& Module : Mutable.ModuleGraph.Modules)
		{
			FString ParamError;
			if (!Registry.IsRegistered(Module.TypeId))
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingModuleType")),
					FString::Printf(TEXT("模块 %lld 引用的插件类型 %s 缺失或未注册。"),
						Module.StableId, *Module.TypeId.ToString()));
				Diagnostic.NodeId = Module.StableId;
				Diagnostic.Expected = TEXT("已注册模块类型（含插件/项目扩展类型）");
				Diagnostic.Actual = Module.TypeId.ToString();
				Diagnostic.SuggestedAction = TEXT("启用提供该模块类型的插件/模块，或在迁移报告中替换/移除该模块");
				AddDiag(MoveTemp(Diagnostic));
			}
			else if (!Registry.ValidateParameters(Module.TypeId, Module.Parameters, ParamError))
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.ModuleParameterInvalid")),
					FString::Printf(TEXT("模块 %lld（%s）参数非法：%s"),
						Module.StableId, *Module.TypeId.ToString(), *ParamError));
				Diagnostic.NodeId = Module.StableId;
				Diagnostic.Expected = TEXT("符合模块参数 schema 的有限值");
				Diagnostic.Actual = ParamError;
				Diagnostic.SuggestedAction = TEXT("修正参数或使用模块参数默认值");
				AddDiag(MoveTemp(Diagnostic));
			}
		}

		AddCategory(TEXT("ModuleGraph"));
		FCirrovaModuleGraphValidationResult GraphValidation;
		const bool bHasGraph = Mutable.bUseModuleGraph || !IsDefinitionSnapshotEmptyGraph(Mutable.ModuleGraph);
		if (bHasGraph)
		{
			TArray<FName> HostAnchors = GetStandardHostAnchors();
			for (const FCirrovaGraphAnchor& Anchor : Mutable.ModuleGraph.Anchors)
			{
				if (!Anchor.Anchor.IsNone()) { HostAnchors.AddUnique(Anchor.Anchor); }
			}
			GraphValidation = ValidateModuleGraphForHost(Mutable.ModuleGraph, HostAnchors);
			if (!GraphValidation.bValid)
			{
				for (const FCirrovaAuthoringDiagnostic& Diagnostic : GraphValidation.Diagnostics)
				{
					if (Diagnostic.IsError()) { AddDiag(Diagnostic); }
				}
				if (!GraphValidation.Diagnostics.ContainsByPredicate([](const FCirrovaAuthoringDiagnostic& D) { return D.IsError(); }))
				{
					AddDiag(Diagnostics::MakeError(FName(TEXT("Cook.ModuleGraphCompileFailed")),
						GraphValidation.RuntimeCompileError.IsEmpty() ? TEXT("模块图编译失败。") : GraphValidation.RuntimeCompileError));
				}
			}
		}

		AddCategory(TEXT("ControlGraph"));
		const bool bHasControl = Mutable.bUseControlGraph || !Mutable.ControlGraph.Nodes.IsEmpty() || !Mutable.ControlGraph.Edges.IsEmpty();
		if (bHasControl)
		{
			FString ControlError;
			if (!Mutable.ControlGraph.Validate(ControlError))
			{
				AddDiag(Diagnostics::MakeError(FName(TEXT("Cook.ControlGraphInvalid")),
					ControlError.IsEmpty() ? TEXT("控制图文档校验失败。") : ControlError));
			}
			else
			{
				FCirrovaControlGraph Compiled;
				if (!Compiled.Compile(Mutable.ControlGraph, ControlError))
				{
					AddDiag(Diagnostics::MakeError(FName(TEXT("Cook.ControlGraphCompileFailed")),
						ControlError.IsEmpty() ? TEXT("控制图编译失败。") : ControlError));
				}
			}
		}

		AddCategory(TEXT("Definition"));
		UCirrovaVehicleDefinition* TransientDefinition = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
		ApplySnapshotToDefinition(Mutable, TransientDefinition);
		TArray<FCirrovaDefinitionDiagnostic> DefinitionDiagnostics;
		FCirrovaDefinitionCompiler::ValidateStatic(TransientDefinition, DefinitionDiagnostics);
		for (const FCirrovaDefinitionDiagnostic& Source : DefinitionDiagnostics)
		{
			FCirrovaAuthoringDiagnostic Diagnostic;
			Diagnostic.Severity = Source.Severity;
			Diagnostic.Code = Source.Code;
			Diagnostic.Message = Source.Message;
			Diagnostic.Expected = Source.Expected;
			Diagnostic.Actual = Source.Actual;
			Diagnostic.SuggestedAction = Source.SuggestedAction;
			Diagnostic.RoleName = Source.RoleName;
			Diagnostic.AssetPath = Input.AssetPath.IsEmpty() ? Source.AssetPath : Input.AssetPath;
			AddDiag(MoveTemp(Diagnostic));
		}

		AddCategory(TEXT("BehaviorClasses"));
		for (const FString& ClassPath : Input.BehaviorClassPaths)
		{
			if (ClassPath.IsEmpty())
			{
				AddDiag(Diagnostics::MakeError(FName(TEXT("Cook.MissingBehaviorClass")), TEXT("行为类路径为空。")));
				continue;
			}
			UClass* LoadedClass = LoadObject<UClass>(nullptr, *ClassPath, nullptr, LOAD_NoWarn | LOAD_Quiet);
			if (!LoadedClass)
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingBehaviorClass")),
					FString::Printf(TEXT("行为类 %s 无法加载。"), *ClassPath));
				Diagnostic.Expected = TEXT("可加载的 UClass（含插件/项目行为类）");
				Diagnostic.Actual = ClassPath;
				Diagnostic.SuggestedAction = TEXT("启用对应插件/模块、修复类引用或重新指定行为类");
				AddDiag(MoveTemp(Diagnostic));
			}
			else if (!LoadedClass->IsChildOf(UObject::StaticClass()))
			{
				AddDiag(Diagnostics::MakeError(FName(TEXT("Cook.InvalidBehaviorClass")),
					FString::Printf(TEXT("行为引用 %s 不是 UObject 类。"), *ClassPath)));
			}
		}

		AddCategory(TEXT("SoftReferences"));
		for (const FSoftObjectPath& SoftPath : Input.SoftReferences)
		{
			if (!SoftPath.IsValid())
			{
				AddDiag(Diagnostics::MakeError(FName(TEXT("Cook.InvalidSoftReference")), TEXT("软引用路径非法或为空。")));
				continue;
			}
			UObject* Resolved = SoftPath.ResolveObject();
			if (!Resolved)
			{
				Resolved = LoadObject<UObject>(nullptr, *SoftPath.ToString(), nullptr, LOAD_NoWarn | LOAD_Quiet);
			}
			if (!Resolved)
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.MissingSoftReference")),
					FString::Printf(TEXT("软引用 %s 无法解析/加载。"), *SoftPath.ToString()));
				Diagnostic.Expected = TEXT("可加载的软引用资产或类");
				Diagnostic.Actual = SoftPath.ToString();
				Diagnostic.SuggestedAction = TEXT("检查资产路径、Cook 目录与依赖插件是否启用");
				AddDiag(MoveTemp(Diagnostic));
			}
		}

		AddCategory(TEXT("SerializationGuard"));
		FString GraphJson;
		FString GraphJsonError;
		if (bHasGraph && Mutable.ModuleGraph.ToJson(GraphJson, GraphJsonError))
		{
			TArray<FCirrovaAuthoringDiagnostic> ScanDiagnostics;
			ScanForbiddenRuntimeReferences(GraphJson, ScanDiagnostics);
			for (FCirrovaAuthoringDiagnostic& Diagnostic : ScanDiagnostics) { AddDiag(MoveTemp(Diagnostic)); }
		}
		FString ControlJson;
		FString ControlJsonError;
		if (bHasControl && Mutable.ControlGraph.ToJson(ControlJson, ControlJsonError))
		{
			TArray<FCirrovaAuthoringDiagnostic> ScanDiagnostics;
			ScanForbiddenRuntimeReferences(ControlJson, ScanDiagnostics);
			for (FCirrovaAuthoringDiagnostic& Diagnostic : ScanDiagnostics) { AddDiag(MoveTemp(Diagnostic)); }
		}
		FString SnapshotText;
		FString SnapshotError;
		if (SerializeSnapshotCanonical(Mutable, SnapshotText, SnapshotError))
		{
			TArray<FCirrovaAuthoringDiagnostic> ScanDiagnostics;
			ScanForbiddenRuntimeReferences(SnapshotText, ScanDiagnostics);
			for (FCirrovaAuthoringDiagnostic& Diagnostic : ScanDiagnostics) { AddDiag(MoveTemp(Diagnostic)); }
		}
		for (const FString& ExtraJson : Input.ExtraSerializedJson)
		{
			TArray<FCirrovaAuthoringDiagnostic> ScanDiagnostics;
			ScanForbiddenRuntimeReferences(ExtraJson, ScanDiagnostics);
			for (FCirrovaAuthoringDiagnostic& Diagnostic : ScanDiagnostics) { AddDiag(MoveTemp(Diagnostic)); }
		}
		TArray<FString> ForbiddenProperties;
		if (!FindForbiddenSerializedProperties(UCirrovaVehicleDefinition::StaticClass(), ForbiddenProperties))
		{
			for (const FString& PropertyPath : ForbiddenProperties)
			{
				FCirrovaAuthoringDiagnostic Diagnostic = Diagnostics::MakeError(FName(TEXT("Cook.ForbiddenRuntimeProperty")),
					FString::Printf(TEXT("定义 USTRUCT 包含禁止序列化的运行时/编辑器字段：%s"), *PropertyPath));
				Diagnostic.Expected = TEXT("仅规范字段（稳定 ID、文档结构、角色/参数）");
				Diagnostic.Actual = PropertyPath;
				Diagnostic.SuggestedAction = TEXT("移除 PT 指针/编辑器图节点字段或改为稳定 ID/软引用");
				AddDiag(MoveTemp(Diagnostic));
			}
		}

		Report.CanonicalHash = ComputeSnapshotHash(Mutable);
		Report.bPassed = !Diagnostics::HasError(Report.Diagnostics);
		return Report;
	}

	FCirrovaPreCookReport ValidateDefinitionForCook(
		const UCirrovaVehicleDefinition* Definition,
		const TArray<FString>& BehaviorClassPaths,
		const TArray<FSoftObjectPath>& SoftReferences
	)
	{
		FCirrovaPreCookInput Input;
		Input.BehaviorClassPaths = BehaviorClassPaths;
		Input.SoftReferences = SoftReferences;
		if (!Definition)
		{
			FCirrovaPreCookReport Report;
			Report.Diagnostics.Add(Diagnostics::MakeError(FName(TEXT("Cook.DefinitionNull")), TEXT("载具定义为空，无法执行 Cook 前校验。")));
			Report.bPassed = false;
			return Report;
		}
		Input.Snapshot = CaptureDefinitionSnapshot(Definition);
		Input.AssetPath = Definition->GetPathName();
		return ValidateSnapshotForCook(Input);
	}
}
