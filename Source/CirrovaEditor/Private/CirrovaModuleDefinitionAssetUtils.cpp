#include "CirrovaModuleDefinitionAssetUtils.h"

#include "CirrovaGameplayBehavior.h"
#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaRoleContract.h"

namespace
{
	bool IsValidDefinitionName(const FName Name)
	{
		if (Name.IsNone())
		{
			return false;
		}
		const FString Text = Name.ToString();
		return !Text.IsEmpty()
			&& Text.Len() <= 128
			&& !Text.Equals(TEXT("None"), ESearchCase::IgnoreCase);
	}

	bool IsSupportedRoleType(const ECirrovaRoleType Type)
	{
		return CirrovaRoleContract::IsRoleTypeSupported(Type);
	}

	bool ToMirrorPortDomain(const CirrovaContainer::EDomain Value, ECirrovaModulePortDomain& Out)
	{
		switch (Value)
		{
		case CirrovaContainer::EDomain::Rotational1D:
			Out = ECirrovaModulePortDomain::Rotational1D;
			return true;
		case CirrovaContainer::EDomain::Spatial6DoF:
			Out = ECirrovaModulePortDomain::Spatial6DoF;
			return true;
		case CirrovaContainer::EDomain::SignalScalar:
			Out = ECirrovaModulePortDomain::SignalScalar;
			return true;
		default:
			return false;
		}
	}

	bool ToMirrorPortDirection(const CirrovaContainer::EDirection Value, ECirrovaModulePortDirection& Out)
	{
		switch (Value)
		{
		case CirrovaContainer::EDirection::Input:
			Out = ECirrovaModulePortDirection::Input;
			return true;
		case CirrovaContainer::EDirection::Output:
			Out = ECirrovaModulePortDirection::Output;
			return true;
		case CirrovaContainer::EDirection::Bidirectional:
			Out = ECirrovaModulePortDirection::Bidirectional;
			return true;
		default:
			return false;
		}
	}

	bool ToMirrorExecutionClass(const CirrovaContainer::EExecutionClass Value, ECirrovaModuleExecutionClass& Out)
	{
		switch (Value)
		{
		case CirrovaContainer::EExecutionClass::Signal:
			Out = ECirrovaModuleExecutionClass::Signal;
			return true;
		case CirrovaContainer::EExecutionClass::Drivetrain1D:
			Out = ECirrovaModuleExecutionClass::Drivetrain1D;
			return true;
		case CirrovaContainer::EExecutionClass::SpatialJoint:
			Out = ECirrovaModuleExecutionClass::SpatialJoint;
			return true;
		case CirrovaContainer::EExecutionClass::Effector:
			Out = ECirrovaModuleExecutionClass::Effector;
			return true;
		case CirrovaContainer::EExecutionClass::Constraint:
			Out = ECirrovaModuleExecutionClass::Constraint;
			return true;
		case CirrovaContainer::EExecutionClass::Substance:
			Out = ECirrovaModuleExecutionClass::Substance;
			return true;
		case CirrovaContainer::EExecutionClass::Presentation:
			Out = ECirrovaModuleExecutionClass::Presentation;
			return true;
		case CirrovaContainer::EExecutionClass::Composite:
			Out = ECirrovaModuleExecutionClass::Composite;
			return true;
		default:
			return false;
		}
	}

	bool ToMirrorSamplePhase(const ECirrovaSamplePhase Value, ECirrovaModuleSamplePhase& Out)
	{
		switch (Value)
		{
		case ECirrovaSamplePhase::PreSolveInput:
			Out = ECirrovaModuleSamplePhase::PreSolveInput;
			return true;
		case ECirrovaSamplePhase::PostSolveResult:
			Out = ECirrovaModuleSamplePhase::PostSolveResult;
			return true;
		case ECirrovaSamplePhase::PresentationInterpolated:
			Out = ECirrovaModuleSamplePhase::PresentationInterpolated;
			return true;
		default:
			return false;
		}
	}

	bool ToMirrorOutputUnit(const ECirrovaOutputUnit Value, ECirrovaModuleOutputUnit& Out)
	{
		switch (Value)
		{
		case ECirrovaOutputUnit::None:
			Out = ECirrovaModuleOutputUnit::None;
			return true;
		case ECirrovaOutputUnit::Radians:
			Out = ECirrovaModuleOutputUnit::Radians;
			return true;
		case ECirrovaOutputUnit::RadiansPerSecond:
			Out = ECirrovaModuleOutputUnit::RadiansPerSecond;
			return true;
		case ECirrovaOutputUnit::Degrees:
			Out = ECirrovaModuleOutputUnit::Degrees;
			return true;
		case ECirrovaOutputUnit::DegreesPerSecond:
			Out = ECirrovaModuleOutputUnit::DegreesPerSecond;
			return true;
		case ECirrovaOutputUnit::Meters:
			Out = ECirrovaModuleOutputUnit::Meters;
			return true;
		case ECirrovaOutputUnit::MetersPerSecond:
			Out = ECirrovaModuleOutputUnit::MetersPerSecond;
			return true;
		case ECirrovaOutputUnit::Newtons:
			Out = ECirrovaModuleOutputUnit::Newtons;
			return true;
		case ECirrovaOutputUnit::NewtonMeters:
			Out = ECirrovaModuleOutputUnit::NewtonMeters;
			return true;
		case ECirrovaOutputUnit::Bool:
			Out = ECirrovaModuleOutputUnit::Bool;
			return true;
		case ECirrovaOutputUnit::Pascals:
			Out = ECirrovaModuleOutputUnit::Pascals;
			return true;
		case ECirrovaOutputUnit::CubicMeters:
			Out = ECirrovaModuleOutputUnit::CubicMeters;
			return true;
		case ECirrovaOutputUnit::Liters:
			Out = ECirrovaModuleOutputUnit::Liters;
			return true;
		case ECirrovaOutputUnit::CubicMetersPerSecond:
			Out = ECirrovaModuleOutputUnit::CubicMetersPerSecond;
			return true;
		case ECirrovaOutputUnit::LitersPerSecond:
			Out = ECirrovaModuleOutputUnit::LitersPerSecond;
			return true;
		case ECirrovaOutputUnit::Watts:
			Out = ECirrovaModuleOutputUnit::Watts;
			return true;
		default:
			return false;
		}
	}

	bool ValidateResolvedTemplate(const FCirrovaResolvedModuleDefinition& BuiltIn, FString& OutError)
	{
		if (!IsValidDefinitionName(BuiltIn.TypeId))
		{
			OutError = TEXT("内置模块定义缺少有效的 TypeId。");
			return false;
		}
		if (BuiltIn.GraphTypeId == 0)
		{
			OutError = FString::Printf(
				TEXT("内置模块定义 %s 的 GraphTypeId 不能为 0。"),
				*BuiltIn.TypeId.ToString());
			return false;
		}
		if (!BuiltIn.ExecutorId.IsNone() && BuiltIn.ExecutorId != BuiltIn.TypeId)
		{
			OutError = FString::Printf(
				TEXT("内置模块定义 %s 包装原生执行器 %s 时，TypeId 必须与 ExecutorId 一致。"),
				*BuiltIn.TypeId.ToString(),
				*BuiltIn.ExecutorId.ToString());
			return false;
		}

		ECirrovaModuleExecutionClass ExecutionClass = ECirrovaModuleExecutionClass::Effector;
		if (!ToMirrorExecutionClass(BuiltIn.ExecutionClass, ExecutionClass))
		{
			OutError = FString::Printf(
				TEXT("内置模块定义 %s 的执行类别无效。"),
				*BuiltIn.TypeId.ToString());
			return false;
		}

		TSet<FName> PortNames;
		for (int32 Index = 0; Index < BuiltIn.Ports.Num(); ++Index)
		{
			const FCirrovaPortSchema& Port = BuiltIn.Ports[Index];
			if (!IsValidDefinitionName(Port.Name))
			{
				OutError = FString::Printf(TEXT("内置模块定义端口 %d 缺少有效名称。"), Index);
				return false;
			}
			if (PortNames.Contains(Port.Name))
			{
				OutError = FString::Printf(TEXT("内置模块定义端口名称 %s 重复。"), *Port.Name.ToString());
				return false;
			}
			PortNames.Add(Port.Name);

			ECirrovaModulePortDomain Domain = ECirrovaModulePortDomain::SignalScalar;
			ECirrovaModulePortDirection Direction = ECirrovaModulePortDirection::Input;
			if (!ToMirrorPortDomain(Port.Domain, Domain) || !ToMirrorPortDirection(Port.Direction, Direction))
			{
				OutError = FString::Printf(
					TEXT("内置模块定义端口 %s 的物理域或方向无效。"),
					*Port.Name.ToString());
				return false;
			}
			if (Port.MaxConnections < 1 || Port.MaxConnections > 64)
			{
				OutError = FString::Printf(
					TEXT("内置模块定义端口 %s 的最大连接数必须在 1..64。"),
					*Port.Name.ToString());
				return false;
			}
		}

		TSet<uint32> ModeIds;
		for (int32 Index = 0; Index < BuiltIn.Modes.Num(); ++Index)
		{
			const FCirrovaModeSchema& Mode = BuiltIn.Modes[Index];
			if (Mode.ModeId == 0)
			{
				OutError = FString::Printf(TEXT("内置模块定义模式 %d 的 ModeId 不能为 0。"), Index);
				return false;
			}
			if (ModeIds.Contains(Mode.ModeId))
			{
				OutError = FString::Printf(TEXT("内置模块定义模式 %u 重复。"), Mode.ModeId);
				return false;
			}
			ModeIds.Add(Mode.ModeId);
			for (const int32 PortIndex : Mode.RequiredPorts)
			{
				if (PortIndex < 0 || PortIndex >= BuiltIn.Ports.Num())
				{
					OutError = FString::Printf(
						TEXT("内置模块定义模式 %u 的必需端口索引 %d 超出范围。"),
						Mode.ModeId,
						PortIndex);
					return false;
				}
			}
			for (const int32 PortIndex : Mode.ForbiddenPorts)
			{
				if (PortIndex < 0 || PortIndex >= BuiltIn.Ports.Num())
				{
					OutError = FString::Printf(
						TEXT("内置模块定义模式 %u 的禁止端口索引 %d 超出范围。"),
						Mode.ModeId,
						PortIndex);
					return false;
				}
			}
		}

		TSet<FName> OutputKeys;
		for (int32 Index = 0; Index < BuiltIn.Outputs.Num(); ++Index)
		{
			const FCirrovaModuleOutputSchema& Output = BuiltIn.Outputs[Index];
			if (!IsValidDefinitionName(Output.Key))
			{
				OutError = FString::Printf(TEXT("内置模块定义输出 %d 缺少有效键名。"), Index);
				return false;
			}
			if (OutputKeys.Contains(Output.Key))
			{
				OutError = FString::Printf(TEXT("内置模块定义输出键 %s 重复。"), *Output.Key.ToString());
				return false;
			}
			OutputKeys.Add(Output.Key);

			ECirrovaModuleSamplePhase Phase = ECirrovaModuleSamplePhase::PostSolveResult;
			ECirrovaModuleOutputUnit Unit = ECirrovaModuleOutputUnit::None;
			if (!ToMirrorSamplePhase(Output.Phase, Phase) || !ToMirrorOutputUnit(Output.Unit, Unit))
			{
				OutError = FString::Printf(
					TEXT("内置模块定义输出 %s 的采样阶段或单位无效。"),
					*Output.Key.ToString());
				return false;
			}
		}

		TSet<FName> ParameterNames;
		for (int32 Index = 0; Index < BuiltIn.Parameters.Num(); ++Index)
		{
			const FCirrovaDefinitionParameterSchema& Parameter = BuiltIn.Parameters[Index];
			if (!IsValidDefinitionName(Parameter.Name))
			{
				OutError = FString::Printf(TEXT("内置模块定义参数 %d 缺少有效名称。"), Index);
				return false;
			}
			if (ParameterNames.Contains(Parameter.Name))
			{
				OutError = FString::Printf(TEXT("内置模块定义参数 %s 重复。"), *Parameter.Name.ToString());
				return false;
			}
			ParameterNames.Add(Parameter.Name);

			if (Parameter.Type > ECirrovaParameterValueType::Curve)
			{
				OutError = FString::Printf(TEXT("内置模块定义参数 %s 的类型无效。"), *Parameter.Name.ToString());
				return false;
			}
			if (!Parameter.DefaultValue.IsFinite()
				|| !Parameter.MinValue.IsFinite()
				|| !Parameter.MaxValue.IsFinite())
			{
				OutError = FString::Printf(
					TEXT("内置模块定义参数 %s 的默认值或范围包含非有限数。"),
					*Parameter.Name.ToString());
				return false;
			}
		}

		TSet<FName> RoleSlotNames;
		for (int32 Index = 0; Index < BuiltIn.RoleSlots.Num(); ++Index)
		{
			const FCirrovaModuleRoleSlotDefinition& Slot = BuiltIn.RoleSlots[Index];
			if (!IsValidDefinitionName(Slot.SlotName))
			{
				OutError = FString::Printf(TEXT("内置模块定义角色槽 %d 缺少有效槽名。"), Index);
				return false;
			}
			if (RoleSlotNames.Contains(Slot.SlotName))
			{
				OutError = FString::Printf(TEXT("内置模块定义角色槽 %s 重复。"), *Slot.SlotName.ToString());
				return false;
			}
			RoleSlotNames.Add(Slot.SlotName);
			if (!IsSupportedRoleType(Slot.RoleType))
			{
				OutError = FString::Printf(
					TEXT("内置模块定义角色槽 %s 的角色类型未在 CirrovaRoleContract 中注册。"),
					*Slot.SlotName.ToString());
				return false;
			}
		}

		TSet<FName> BehaviorIds;
		for (int32 Index = 0; Index < BuiltIn.Behaviors.Num(); ++Index)
		{
			const FCirrovaResolvedBehaviorDefault& Behavior = BuiltIn.Behaviors[Index];
			if (!IsValidDefinitionName(Behavior.BehaviorId))
			{
				OutError = FString::Printf(TEXT("内置模块定义默认行为 %d 缺少有效 ID。"), Index);
				return false;
			}
			if (BehaviorIds.Contains(Behavior.BehaviorId))
			{
				OutError = FString::Printf(TEXT("内置模块定义默认行为 %s 重复。"), *Behavior.BehaviorId.ToString());
				return false;
			}
			BehaviorIds.Add(Behavior.BehaviorId);
			if (Behavior.BehaviorClass.IsNull())
			{
				OutError = FString::Printf(
					TEXT("内置模块定义默认行为 %s 未指定行为类。"),
					*Behavior.BehaviorId.ToString());
				return false;
			}
		}

		TSet<FName> RuleIds;
		for (int32 Index = 0; Index < BuiltIn.PresentationRules.Num(); ++Index)
		{
			const FCirrovaPresentationRule& Rule = BuiltIn.PresentationRules[Index];
			if (!IsValidDefinitionName(Rule.RuleId))
			{
				OutError = FString::Printf(TEXT("内置模块定义表现规则 %d 缺少有效 ID。"), Index);
				return false;
			}
			if (RuleIds.Contains(Rule.RuleId))
			{
				OutError = FString::Printf(TEXT("内置模块定义表现规则 %s 重复。"), *Rule.RuleId.ToString());
				return false;
			}
			RuleIds.Add(Rule.RuleId);
			if (!FMath::IsFinite(Rule.Scale) || !FMath::IsFinite(Rule.Offset))
			{
				OutError = FString::Printf(
					TEXT("内置模块定义表现规则 %s 的 Scale/Offset 必须为有限数。"),
					*Rule.RuleId.ToString());
				return false;
			}
		}

		const FCirrovaModuleTopologyBinding& Binding = BuiltIn.TopologyBinding;
		if (Binding.bCreatesTopologyNode && !IsValidDefinitionName(Binding.NodeKind))
		{
			OutError = FString::Printf(
				TEXT("内置模块定义 %s 声明创建拓扑节点时 NodeKind 必须有效。"),
				*BuiltIn.TypeId.ToString());
			return false;
		}
		for (const TPair<FName, FName>& Pair : Binding.PortToNodePort)
		{
			if (!PortNames.Contains(Pair.Key))
			{
				OutError = FString::Printf(
					TEXT("内置模块定义拓扑绑定引用了未声明的端口 %s。"),
					*Pair.Key.ToString());
				return false;
			}
		}
		for (const TPair<FName, FName>& Pair : Binding.ParameterToNodeField)
		{
			if (!ParameterNames.Contains(Pair.Key))
			{
				OutError = FString::Printf(
					TEXT("内置模块定义拓扑绑定引用了未声明的参数 %s。"),
					*Pair.Key.ToString());
				return false;
			}
		}

		if (BuiltIn.ExecutorId.IsNone())
		{
			if (Binding.bCreatesTopologyNode)
			{
				if (!BuiltIn.Modes.IsEmpty() || !BuiltIn.Outputs.IsEmpty())
				{
					OutError = FString::Printf(
						TEXT("内置模块定义 %s 为拓扑模块，不允许声明执行模式或输出。"),
						*BuiltIn.TypeId.ToString());
					return false;
				}
			}
			else if (!BuiltIn.Ports.IsEmpty() || !BuiltIn.Modes.IsEmpty() || !BuiltIn.Outputs.IsEmpty())
			{
				OutError = FString::Printf(
					TEXT("内置模块定义 %s 无物理执行器且不创建拓扑节点，不允许声明端口、执行模式或输出。"),
					*BuiltIn.TypeId.ToString());
				return false;
			}
		}
		return true;
	}
}

namespace CirrovaEditor
{
	bool FindBuiltInModuleTemplate(const FName TypeId, FCirrovaResolvedModuleDefinition& Out)
	{
		Out = FCirrovaResolvedModuleDefinition();
		if (TypeId.IsNone())
		{
			return false;
		}
		TArray<FCirrovaResolvedModuleDefinition> Library;
		FCirrovaModuleCatalog::Get().GetEffectiveLibrary(Library);
		for (FCirrovaResolvedModuleDefinition& Entry : Library)
		{
			if (Entry.bIsBuiltIn && Entry.TypeId == TypeId)
			{
				Out = MoveTemp(Entry);
				return true;
			}
		}
		return false;
	}

	bool ApplyBuiltInModuleTemplate(
		UCirrovaModuleDefinition& Target,
		const FCirrovaResolvedModuleDefinition& BuiltIn,
		FString& OutError
	)
	{
		OutError.Reset();
		if (!ValidateResolvedTemplate(BuiltIn, OutError))
		{
			return false;
		}

		ECirrovaModuleExecutionClass ExecutionClass = ECirrovaModuleExecutionClass::Effector;
		ToMirrorExecutionClass(BuiltIn.ExecutionClass, ExecutionClass);

		TArray<FCirrovaModulePortDefinition> Ports;
		Ports.Reserve(BuiltIn.Ports.Num());
		for (const FCirrovaPortSchema& Port : BuiltIn.Ports)
		{
			FCirrovaModulePortDefinition Converted;
			Converted.Name = Port.Name;
			ToMirrorPortDomain(Port.Domain, Converted.Domain);
			ToMirrorPortDirection(Port.Direction, Converted.Direction);
			Converted.MaxConnections = Port.MaxConnections;
			Ports.Add(MoveTemp(Converted));
		}

		TArray<FCirrovaModuleModeDefinition> Modes;
		Modes.Reserve(BuiltIn.Modes.Num());
		for (const FCirrovaModeSchema& Mode : BuiltIn.Modes)
		{
			FCirrovaModuleModeDefinition Converted;
			Converted.ModeId = Mode.ModeId;
			Converted.Priority = Mode.Priority;
			Converted.ClassMask = Mode.ClassMask;
			Converted.RequiredCapabilities = Mode.RequiredCapabilities;
			Converted.RequiredPorts = Mode.RequiredPorts;
			Converted.ForbiddenPorts = Mode.ForbiddenPorts;
			Modes.Add(MoveTemp(Converted));
		}

		TArray<FCirrovaModuleOutputDeclaration> Outputs;
		Outputs.Reserve(BuiltIn.Outputs.Num());
		for (const FCirrovaModuleOutputSchema& Output : BuiltIn.Outputs)
		{
			FCirrovaModuleOutputDeclaration Converted;
			Converted.Key = Output.Key;
			ToMirrorSamplePhase(Output.Phase, Converted.Phase);
			ToMirrorOutputUnit(Output.Unit, Converted.Unit);
			Converted.bContinuous = Output.bContinuous;
			Converted.bRequiresConnection = Output.bRequiresConnection;
			Converted.Semantics = Output.Semantics;
			Outputs.Add(MoveTemp(Converted));
		}

		TArray<FCirrovaModuleBehaviorDefault> Behaviors;
		Behaviors.Reserve(BuiltIn.Behaviors.Num());
		for (const FCirrovaResolvedBehaviorDefault& Behavior : BuiltIn.Behaviors)
		{
			FCirrovaModuleBehaviorDefault Converted;
			Converted.BehaviorId = Behavior.BehaviorId;
			if (!Behavior.BehaviorClass.IsNull())
			{
				Converted.BehaviorClass = TSoftClassPtr<UCirrovaGameplayBehavior>(
					FSoftObjectPath(Behavior.BehaviorClass.ToString()));
			}
			Converted.Order = Behavior.Order;
			Converted.bEnabledByDefault = Behavior.bEnabledByDefault;
			Converted.bRequiresPhysicsModule = Behavior.bRequiresPhysicsModule;
			Converted.ClaimedResources = Behavior.ClaimedResources;
			Converted.RequiredCapabilities = Behavior.RequiredCapabilities;
			Converted.ConfigJson = Behavior.ConfigJson;
			Behaviors.Add(MoveTemp(Converted));
		}

		Target.TypeId = BuiltIn.TypeId;
		Target.DisplayName = BuiltIn.DisplayName;
		Target.Description = BuiltIn.Description;
		Target.Category = BuiltIn.Category;
		Target.ExecutionClass = ExecutionClass;
		Target.GraphTypeId = BuiltIn.GraphTypeId;
		Target.Ports = MoveTemp(Ports);
		Target.Modes = MoveTemp(Modes);
		Target.ExecutorId = BuiltIn.ExecutorId;
		Target.Outputs = MoveTemp(Outputs);
		Target.Parameters = BuiltIn.Parameters;
		Target.RoleSlots = BuiltIn.RoleSlots;
		Target.DefaultBehaviors = MoveTemp(Behaviors);
		Target.DefaultPresentationRules = BuiltIn.PresentationRules;
		Target.TopologyBinding = BuiltIn.TopologyBinding;

		if (Target.TypeId != BuiltIn.TypeId
			|| Target.GraphTypeId == 0
			|| Target.Ports.Num() != BuiltIn.Ports.Num()
			|| Target.Modes.Num() != BuiltIn.Modes.Num()
			|| Target.Outputs.Num() != BuiltIn.Outputs.Num()
			|| Target.Parameters.Num() != BuiltIn.Parameters.Num()
			|| Target.RoleSlots.Num() != BuiltIn.RoleSlots.Num()
			|| Target.DefaultBehaviors.Num() != BuiltIn.Behaviors.Num()
			|| Target.DefaultPresentationRules.Num() != BuiltIn.PresentationRules.Num())
		{
			OutError = TEXT("填充内置模板后模块定义不满足基本不变量。");
			return false;
		}
		return true;
	}
}
