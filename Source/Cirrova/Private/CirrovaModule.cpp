#include "CirrovaModule.h"

#include "CirrovaGameplayBehavior.h"
#include "CirrovaModuleInternal.h"
#include "CirrovaPhysicsStrategy.h"
#include "CirrovaSimulationKernels.h"
#include "UObject/Class.h"
#include "UObject/UObjectGlobals.h"

#include <vector>

namespace
{
	UCirrovaModule* GetModuleClassDefault(const UCirrovaModule& Module)
	{
		UClass* Class = Module.GetClass();
		return Class ? Class->GetDefaultObject<UCirrovaModule>() : nullptr;
	}

}

UCirrovaPhysicsStrategy* UCirrovaModule::GetPhysics() const
{
	UCirrovaModule* MutableThis = const_cast<UCirrovaModule*>(this);
	UCirrovaModule* ClassDefault = GetModuleClassDefault(*this);
	if (ClassDefault == MutableThis)
	{
		if (Physics && Physics->GetOuter() == MutableThis)
		{
			return Physics;
		}
		return PhysicsStrategyClass
			? Cast<UCirrovaPhysicsStrategy>(PhysicsStrategyClass->GetDefaultObject())
			: nullptr;
	}
	if (Physics && Physics->GetOuter() == MutableThis)
	{
		return Physics;
	}
	UClass* StrategyClass = PhysicsStrategyClass;
	if (!StrategyClass && ClassDefault)
	{
		StrategyClass = ClassDefault->PhysicsStrategyClass;
	}
	if (StrategyClass && StrategyClass->IsChildOf(UCirrovaPhysicsStrategy::StaticClass()))
	{
		MutableThis->PhysicsStrategyClass = StrategyClass;
		MutableThis->Physics = NewObject<UCirrovaPhysicsStrategy>(MutableThis, StrategyClass);
	}
	else
	{
		MutableThis->Physics = nullptr;
	}
	return MutableThis->Physics;
}

void UCirrovaModule::InitializeModuleInstance()
{
	if (bModuleInstanceInitialized)
	{
		return;
	}
	bModuleInstanceInitialized = true;

	UCirrovaModule* ClassDefault = GetModuleClassDefault(*this);
	if (!ClassDefault || ClassDefault == this)
	{
		return;
	}

	if (!PhysicsStrategyClass)
	{
		PhysicsStrategyClass = ClassDefault->PhysicsStrategyClass;
	}

	if (Physics && Physics->GetOuter() != this)
	{
		Physics = nullptr;
	}
	if (!Physics && PhysicsStrategyClass && PhysicsStrategyClass->IsChildOf(UCirrovaPhysicsStrategy::StaticClass()))
	{
		Physics = NewObject<UCirrovaPhysicsStrategy>(this, PhysicsStrategyClass);
	}

	if (GameplayBehaviors.IsEmpty())
	{
		for (UCirrovaGameplayBehavior* DefaultBehavior : ClassDefault->GameplayBehaviors)
		{
			if (DefaultBehavior)
			{
				GameplayBehaviors.Add(DuplicateObject<UCirrovaGameplayBehavior>(DefaultBehavior, this));
			}
		}
	}
	else
	{
		for (TObjectPtr<UCirrovaGameplayBehavior>& Behavior : GameplayBehaviors)
		{
			if (Behavior && Behavior->GetOuter() != this)
			{
				Behavior = DuplicateObject<UCirrovaGameplayBehavior>(Behavior, this);
			}
		}
	}

	if (PresentationRules.IsEmpty())
	{
		PresentationRules = ClassDefault->PresentationRules;
	}
	if (PresentationHandlerClass.IsNull())
	{
		PresentationHandlerClass = ClassDefault->PresentationHandlerClass;
	}
}

bool UCirrovaModule::ValidateModuleContract(FString& OutError) const
{
	OutError.Reset();
	if (TypeId.IsNone())
	{
		OutError = TEXT("模块缺少 TypeId。");
		return false;
	}

	TSet<FName> PortNames;
	for (const FCirrovaModulePortDecl& Port : Ports)
	{
		if (Port.Name.IsNone())
		{
			OutError = TEXT("模块端口名称不能为空。");
			return false;
		}
		if (PortNames.Contains(Port.Name))
		{
			OutError = FString::Printf(TEXT("模块端口名称 %s 重复。"), *Port.Name.ToString());
			return false;
		}
		if (Port.MaxConnections < 1)
		{
			OutError = FString::Printf(TEXT("模块端口 %s 的连接容量必须大于 0。"), *Port.Name.ToString());
			return false;
		}
		PortNames.Add(Port.Name);
	}

	TSet<FName> SlotNames;
	for (const FCirrovaModuleRoleSlotDecl& Slot : RoleSlots)
	{
		if (Slot.SlotName.IsNone())
		{
			OutError = TEXT("模块角色槽名称不能为空。");
			return false;
		}
		if (SlotNames.Contains(Slot.SlotName))
		{
			OutError = FString::Printf(TEXT("模块角色槽名称 %s 重复。"), *Slot.SlotName.ToString());
			return false;
		}
		SlotNames.Add(Slot.SlotName);
	}

	TSet<FName> OutputKeys;
	for (const FCirrovaModuleOutputDecl& Output : Outputs)
	{
		if (Output.Key.IsNone())
		{
			OutError = TEXT("模块输出键不能为空。");
			return false;
		}
		if (OutputKeys.Contains(Output.Key))
		{
			OutError = FString::Printf(TEXT("模块输出键 %s 重复。"), *Output.Key.ToString());
			return false;
		}
		OutputKeys.Add(Output.Key);
	}

	const UCirrovaPhysicsStrategy* Strategy = GetPhysics();
	if (!Strategy)
	{
		OutError = TEXT("模块缺少物理策略。");
		return false;
	}

	FCirrovaModuleRuntimeSpec Spec;
	Strategy->BuildRuntime(*this, Spec);
	if (!Spec.IsValid())
	{
		OutError = Spec.Error.IsEmpty() ? TEXT("物理策略未生成运行时内核。") : Spec.Error;
		return false;
	}

	const std::vector<CirrovaSimulation::FPortDescriptor> KernelPorts = Spec.Kernel->PortDescriptors();
	if (KernelPorts.size() != static_cast<size_t>(Ports.Num()))
	{
		OutError = FString::Printf(
			TEXT("模块端口数量 %d 与物理策略内核端口数量 %llu 不一致。"),
			Ports.Num(),
			static_cast<unsigned long long>(KernelPorts.size()));
		return false;
	}
	for (int32 Index = 0; Index < Ports.Num(); ++Index)
	{
		const FCirrovaModulePortDecl& Decl = Ports[Index];
		const CirrovaSimulation::FPortDescriptor& KernelPort = KernelPorts[static_cast<size_t>(Index)];
		const FString KernelName = CirrovaModuleInternal::KernelPortNameToString(KernelPort);
		if (KernelName != Decl.Name.ToString())
		{
			OutError = FString::Printf(
				TEXT("模块端口 %d 名称 %s 与内核端口 %s 不一致。"),
				Index,
				*Decl.Name.ToString(),
				*KernelName);
			return false;
		}
		if (KernelPort.Domain != Decl.Domain)
		{
			OutError = FString::Printf(TEXT("模块端口 %s 的域与内核端口不一致。"), *Decl.Name.ToString());
			return false;
		}
		if (KernelPort.Direction != Decl.Direction)
		{
			OutError = FString::Printf(TEXT("模块端口 %s 的方向与内核端口不一致。"), *Decl.Name.ToString());
			return false;
		}
		if (static_cast<int32>(KernelPort.MaxConnections) != Decl.MaxConnections)
		{
			OutError = FString::Printf(TEXT("模块端口 %s 的连接容量与内核端口不一致。"), *Decl.Name.ToString());
			return false;
		}
	}
	return true;
}

void UCirrovaModule::OnModuleGameplayStart_Implementation()
{
}
