#include "CirrovaModuleRegistry.h"

namespace
{
	constexpr int32 MaxPortCount = 64;
	constexpr int32 MaxPortNameChars = 128;
	constexpr int32 MaxModeCount = 16;
	constexpr int32 MaxParameterCount = 64;
	constexpr int32 MaxOutputCount = 64;
	constexpr uint32 ValidClassMask = 0xFF;
	constexpr uint32 EffectorClassMask = 1u << static_cast<uint32>(CirrovaContainer::EExecutionClass::Effector);

	bool IsValidDomain(const CirrovaContainer::EDomain Domain)
	{
		const int32 Raw = static_cast<int32>(Domain);
		return Raw >= static_cast<int32>(CirrovaContainer::EDomain::Rotational1D)
			&& Raw <= static_cast<int32>(CirrovaContainer::EDomain::SignalScalar);
	}

	bool IsValidDirection(const CirrovaContainer::EDirection Direction)
	{
		const int32 Raw = static_cast<int32>(Direction);
		return Raw >= static_cast<int32>(CirrovaContainer::EDirection::Input)
			&& Raw <= static_cast<int32>(CirrovaContainer::EDirection::Bidirectional);
	}

	bool IsValidExecutionClass(const CirrovaContainer::EExecutionClass ExecutionClass)
	{
		const uint32 Raw = static_cast<uint32>(ExecutionClass);
		return Raw <= static_cast<uint32>(CirrovaContainer::EExecutionClass::Composite);
	}

	const FCirrovaParameterSchema* FindParameterSchema(
		const FCirrovaModuleTypeDescriptor& Descriptor,
		const FName Name
	)
	{
		return Descriptor.Parameters.FindByPredicate(
			[Name](const FCirrovaParameterSchema& Schema) { return Schema.Name == Name; }
		);
	}
}

FCirrovaModuleTypeDescriptor FCirrovaModuleTypeDescriptor::SignalEffector(
	const FName InTypeId,
	const uint64 InGraphTypeId
)
{
	FCirrovaModuleTypeDescriptor Descriptor;
	Descriptor.TypeId = InTypeId;
	Descriptor.GraphTypeId = InGraphTypeId;
	Descriptor.ExecutionClass = CirrovaContainer::EExecutionClass::Effector;

	FCirrovaPortSchema Port;
	Port.Domain = CirrovaContainer::EDomain::SignalScalar;
	Port.Direction = CirrovaContainer::EDirection::Input;
	Port.MaxConnections = 1;
	Port.Name = FName(TEXT("Trigger"));
	Descriptor.Ports.Add(Port);

	FCirrovaModeSchema Mode;
	Mode.ModeId = 1;
	Mode.Priority = 0;
	Mode.ClassMask = EffectorClassMask;
	Mode.RequiredCapabilities = CirrovaHostCapability::EffectorForce;
	Mode.RequiredPorts.Add(0);
	Descriptor.Modes.Add(Mode);
	return Descriptor;
}

FCirrovaModuleRegistry& FCirrovaModuleRegistry::Get()
{
	static FCirrovaModuleRegistry Registry;
	return Registry;
}

bool FCirrovaModuleRegistry::Register(
	const FCirrovaModuleTypeDescriptor& Descriptor,
	FCirrovaModuleFactory Factory
)
{
	return RegisterInternal(Descriptor, MoveTemp(Factory));
}

bool FCirrovaModuleRegistry::RegisterInternal(
	FCirrovaModuleTypeDescriptor Descriptor,
	FCirrovaModuleFactory Factory
)
{
	FString Error;
	if (!Factory || !ValidateDescriptor(Descriptor, Error))
	{
		return false;
	}
	if (Entries.Contains(Descriptor.TypeId))
	{
		return false;
	}
	for (const auto& Pair : Entries)
	{
		if (Pair.Value.Descriptor.GraphTypeId == Descriptor.GraphTypeId)
		{
			return false;
		}
	}

	const FName TypeId = Descriptor.TypeId;
	Entries.Add(TypeId, FEntry{MoveTemp(Descriptor), MoveTemp(Factory)});
	return true;
}

bool FCirrovaModuleRegistry::ValidateDescriptor(
	const FCirrovaModuleTypeDescriptor& Descriptor,
	FString& OutError
) const
{
	if (Descriptor.TypeId.IsNone())
	{
		OutError = TEXT("模块类型 ID 不能为空。");
		return false;
	}
	if (Descriptor.GraphTypeId == 0)
	{
		OutError = FString::Printf(TEXT("模块类型 %s 的 GraphTypeId 不能为 0。"), *Descriptor.TypeId.ToString());
		return false;
	}
	if (!IsValidExecutionClass(Descriptor.ExecutionClass))
	{
		OutError = FString::Printf(TEXT("模块类型 %s 的执行类别无效。"), *Descriptor.TypeId.ToString());
		return false;
	}
	if (Descriptor.Ports.IsEmpty() || Descriptor.Ports.Num() > MaxPortCount)
	{
		OutError = FString::Printf(TEXT("模块类型 %s 的端口数量必须在 1..%d。"), *Descriptor.TypeId.ToString(), MaxPortCount);
		return false;
	}
	for (int32 Index = 0; Index < Descriptor.Ports.Num(); ++Index)
	{
		const FCirrovaPortSchema& Port = Descriptor.Ports[Index];
		if (!IsValidDomain(Port.Domain) || !IsValidDirection(Port.Direction)
			|| Port.MaxConnections < 1 || Port.MaxConnections > 64)
		{
			OutError = FString::Printf(
				TEXT("模块类型 %s 的端口 %d 描述无效。"),
				*Descriptor.TypeId.ToString(),
				Index
			);
			return false;
		}
		const FString PortName = Port.Name.ToString();
		if (Port.Name.IsNone() || PortName.IsEmpty() || PortName.Len() > MaxPortNameChars)
		{
			OutError = FString::Printf(
				TEXT("模块类型 %s 的端口 %d 名称必须非空且不超过 %d 字符。"),
				*Descriptor.TypeId.ToString(),
				Index,
				MaxPortNameChars
			);
			return false;
		}
		const int32 FirstIndex = Descriptor.Ports.IndexOfByPredicate(
			[&Port](const FCirrovaPortSchema& Other) { return Other.Name == Port.Name; }
		);
		if (FirstIndex != Index)
		{
			OutError = FString::Printf(
				TEXT("模块类型 %s 的端口名称 %s 重复。"),
				*Descriptor.TypeId.ToString(),
				*PortName
			);
			return false;
		}
	}
	const FCirrovaPortSchema& TriggerPort = Descriptor.Ports[0];
	if (TriggerPort.Domain != CirrovaContainer::EDomain::SignalScalar
		|| TriggerPort.Direction != CirrovaContainer::EDirection::Input)
	{
		OutError = FString::Printf(
			TEXT("模块类型 %s 的端口 0 必须是标量信号输入。"),
			*Descriptor.TypeId.ToString()
		);
		return false;
	}

	if (Descriptor.Modes.Num() > MaxModeCount)
	{
		OutError = FString::Printf(
			TEXT("模块类型 %s 的执行模式数量不能超过 %d。"),
			*Descriptor.TypeId.ToString(),
			MaxModeCount
		);
		return false;
	}
	for (int32 ModeIndex = 0; ModeIndex < Descriptor.Modes.Num(); ++ModeIndex)
	{
		const FCirrovaModeSchema& Mode = Descriptor.Modes[ModeIndex];
		const FString TypeName = Descriptor.TypeId.ToString();
		const TCHAR* TypeText = *TypeName;
		if (Mode.ModeId == 0)
		{
			OutError = FString::Printf(TEXT("模块类型 %s 的模式 %d 的 ModeId 不能为 0。"), TypeText, ModeIndex);
			return false;
		}
		for (int32 Other = 0; Other < ModeIndex; ++Other)
		{
			if (Descriptor.Modes[Other].ModeId == Mode.ModeId)
			{
				OutError = FString::Printf(TEXT("模块类型 %s 的 ModeId %u 重复。"), TypeText, Mode.ModeId);
				return false;
			}
		}
		if (Mode.ClassMask == 0 || (Mode.ClassMask & ~ValidClassMask) != 0
			|| (Mode.ClassMask & EffectorClassMask) == 0)
		{
			OutError = FString::Printf(
				TEXT("模块类型 %s 的模式 %u 的类别掩码无效或缺少 Effector。"),
				TypeText,
				Mode.ModeId
			);
			return false;
		}

		const auto ValidatePortList = [&](const TArray<int32>& Ports) -> bool
		{
			for (int32 PortIndex = 0; PortIndex < Ports.Num(); ++PortIndex)
			{
				const int32 Port = Ports[PortIndex];
				const int32 FirstIndex = Ports.IndexOfByPredicate(
					[Port](const int32 Entry) { return Entry == Port; }
				);
				if (Port < 0 || Port >= Descriptor.Ports.Num() || FirstIndex != PortIndex)
				{
					OutError = FString::Printf(
						TEXT("模块类型 %s 的模式 %u 的端口列表无效。"),
						TypeText,
						Mode.ModeId
					);
					return false;
				}
			}
			return true;
		};
		if (!ValidatePortList(Mode.RequiredPorts) || !ValidatePortList(Mode.ForbiddenPorts))
		{
			return false;
		}
		for (const int32 Port : Mode.RequiredPorts)
		{
			if (Mode.ForbiddenPorts.Contains(Port))
			{
				OutError = FString::Printf(
					TEXT("模块类型 %s 的模式 %u 同时把端口 %d 列为必需与禁止。"),
					TypeText,
					Mode.ModeId,
					Port
				);
				return false;
			}
		}
	}

	if (Descriptor.Parameters.Num() > MaxParameterCount)
	{
		OutError = FString::Printf(
			TEXT("模块类型 %s 的参数数量不能超过 %d。"),
			*Descriptor.TypeId.ToString(),
			MaxParameterCount
		);
		return false;
	}
	for (int32 ParamIndex = 0; ParamIndex < Descriptor.Parameters.Num(); ++ParamIndex)
	{
		const FCirrovaParameterSchema& Schema = Descriptor.Parameters[ParamIndex];
		if (Schema.Name.IsNone())
		{
			OutError = FString::Printf(
				TEXT("模块类型 %s 的参数 %d 名称为空。"),
				*Descriptor.TypeId.ToString(),
				ParamIndex
			);
			return false;
		}
		const int32 ExistingIndex = Descriptor.Parameters.IndexOfByPredicate(
			[&Schema](const FCirrovaParameterSchema& Other) { return Other.Name == Schema.Name; }
		);
		if (ExistingIndex != ParamIndex)
		{
			OutError = FString::Printf(
				TEXT("模块类型 %s 的参数 %s 重复。"),
				*Descriptor.TypeId.ToString(),
				*Schema.Name.ToString()
			);
			return false;
		}
		const bool bDefaultBelowMin = Schema.bExclusiveMin
			? Schema.DefaultValue <= Schema.MinValue : Schema.DefaultValue < Schema.MinValue;
		const bool bDefaultAboveMax = Schema.bExclusiveMax
			? Schema.DefaultValue >= Schema.MaxValue : Schema.DefaultValue > Schema.MaxValue;
		if (!FMath::IsFinite(Schema.DefaultValue) || !FMath::IsFinite(Schema.MinValue)
			|| !FMath::IsFinite(Schema.MaxValue) || Schema.MinValue > Schema.MaxValue
			|| bDefaultBelowMin || bDefaultAboveMax)
		{
			OutError = FString::Printf(
				TEXT("模块类型 %s 的参数 %s 默认值或范围无效。"),
				*Descriptor.TypeId.ToString(),
				*Schema.Name.ToString()
			);
			return false;
		}
	}

	if (Descriptor.Outputs.Num() > MaxOutputCount)
	{
		OutError = FString::Printf(
			TEXT("模块类型 %s 的输出数量不能超过 %d。"),
			*Descriptor.TypeId.ToString(),
			MaxOutputCount
		);
		return false;
	}
	for (int32 OutputIndex = 0; OutputIndex < Descriptor.Outputs.Num(); ++OutputIndex)
	{
		const FCirrovaModuleOutputSchema& Schema = Descriptor.Outputs[OutputIndex];
		const FString KeyText = Schema.Key.ToString();
		if (Schema.Key.IsNone() || KeyText.IsEmpty() || KeyText.Len() > MaxPortNameChars)
		{
			OutError = FString::Printf(
				TEXT("模块类型 %s 的输出 %d 名称必须非空且不超过 %d 字符。"),
				*Descriptor.TypeId.ToString(),
				OutputIndex,
				MaxPortNameChars
			);
			return false;
		}
		const int32 ExistingIndex = Descriptor.Outputs.IndexOfByPredicate(
			[&Schema](const FCirrovaModuleOutputSchema& Other) { return Other.Key == Schema.Key; }
		);
		if (ExistingIndex != OutputIndex)
		{
			OutError = FString::Printf(
				TEXT("模块类型 %s 的输出 %s 重复。"),
				*Descriptor.TypeId.ToString(),
				*KeyText
			);
			return false;
		}
	}

	OutError.Reset();
	return true;
}

bool FCirrovaModuleRegistry::GetDescriptor(
	const FName TypeId,
	FCirrovaModuleTypeDescriptor& OutDescriptor
) const
{
	const FEntry* Entry = Entries.Find(TypeId);
	if (!Entry)
	{
		return false;
	}
	OutDescriptor = Entry->Descriptor;
	return true;
}

bool FCirrovaModuleRegistry::GetNativeDescriptor(
	const FName ExecutorId,
	FCirrovaModuleTypeDescriptor& OutDescriptor
) const
{
	const FEntry* Entry = Entries.Find(ExecutorId);
	if (!Entry)
	{
		return false;
	}
	OutDescriptor = Entry->Descriptor;
	return true;
}

bool FCirrovaModuleRegistry::HasExecutor(const FName ExecutorId) const
{
	return Entries.Contains(ExecutorId);
}

bool FCirrovaModuleRegistry::GetParameterSchema(
	const FName TypeId,
	const FName Parameter,
	FCirrovaParameterSchema& OutSchema
) const
{
	const FEntry* Entry = Entries.Find(TypeId);
	if (!Entry)
	{
		return false;
	}
	const FCirrovaParameterSchema* Schema = FindParameterSchema(Entry->Descriptor, Parameter);
	if (!Schema)
	{
		return false;
	}
	OutSchema = *Schema;
	return true;
}

bool FCirrovaModuleRegistry::ValidateParameters(
	const FName TypeId,
	const TMap<FName, float>& Parameters,
	FString& OutError
) const
{
	const FEntry* Entry = Entries.Find(TypeId);
	if (!Entry)
	{
		OutError = FString::Printf(TEXT("模块类型 %s 未注册。"), *TypeId.ToString());
		return false;
	}
	return ValidateParametersAgainst(*Entry, Parameters, OutError);
}

bool FCirrovaModuleRegistry::ValidateParameters(
	const FName TypeId,
	const TMap<FName, FCirrovaParameterValue>& Parameters,
	FString& OutError
) const
{
	const FEntry* Entry = Entries.Find(TypeId);
	if (!Entry)
	{
		OutError = FString::Printf(TEXT("模块类型 %s 未注册。"), *TypeId.ToString());
		return false;
	}
	return ValidateTypedParametersAgainst(*Entry, Parameters, OutError);
}

bool FCirrovaModuleRegistry::ValidateConfig(
	const FCirrovaModuleConfig& Config,
	FString& OutError
) const
{
	if (Config.TypeId.IsNone())
	{
		OutError = TEXT("模块配置缺少 TypeId。");
		return false;
	}
	return ValidateParameters(Config.TypeId, Config.Parameters, OutError);
}

bool FCirrovaModuleRegistry::ValidateParametersAgainst(
	const FEntry& Entry,
	const TMap<FName, float>& Parameters,
	FString& OutError
) const
{
	const FString TypeName = Entry.Descriptor.TypeId.ToString();
	for (const auto& Pair : Parameters)
	{
		if (Pair.Key.IsNone() || !FMath::IsFinite(Pair.Value))
		{
			OutError = FString::Printf(TEXT("模块类型 %s 的参数 %s 无效。"), *TypeName, *Pair.Key.ToString());
			return false;
		}
		const FCirrovaParameterSchema* Schema = FindParameterSchema(Entry.Descriptor, Pair.Key);
		if (!Schema)
		{
			OutError = FString::Printf(
				TEXT("模块类型 %s 不支持参数 %s。"),
				*TypeName,
				*Pair.Key.ToString()
			);
			return false;
		}
		const bool bBelowMin = Schema->bExclusiveMin
			? Pair.Value <= Schema->MinValue : Pair.Value < Schema->MinValue;
		const bool bAboveMax = Schema->bExclusiveMax
			? Pair.Value >= Schema->MaxValue : Pair.Value > Schema->MaxValue;
		if (bBelowMin || bAboveMax)
		{
			const TCHAR* LeftBracket = Schema->bExclusiveMin ? TEXT("(") : TEXT("[");
			const TCHAR* RightBracket = Schema->bExclusiveMax ? TEXT(")") : TEXT("]");
			OutError = FString::Printf(
				TEXT("模块类型 %s 的参数 %s = %g 超出范围 %s%g, %g%s。"),
				*TypeName,
				*Pair.Key.ToString(),
				Pair.Value,
				LeftBracket,
				Schema->MinValue,
				Schema->MaxValue,
				RightBracket
			);
			return false;
		}
	}
	OutError.Reset();
	return true;
}

bool FCirrovaModuleRegistry::ValidateTypedParametersAgainst(
	const FEntry& Entry,
	const TMap<FName, FCirrovaParameterValue>& Parameters,
	FString& OutError
) const
{
	const FString TypeName = Entry.Descriptor.TypeId.ToString();
	for (const auto& Pair : Parameters)
	{
		if (Pair.Key.IsNone() || !Pair.Value.IsFinite())
		{
			OutError = FString::Printf(TEXT("模块类型 %s 的参数 %s 无效。"), *TypeName, *Pair.Key.ToString());
			return false;
		}
		const FCirrovaParameterSchema* Schema = FindParameterSchema(Entry.Descriptor, Pair.Key);
		if (!Schema)
		{
			OutError = FString::Printf(
				TEXT("模块类型 %s 不支持参数 %s。"),
				*TypeName,
				*Pair.Key.ToString()
			);
			return false;
		}
		float Value = 0.0f;
		switch (Pair.Value.Type)
		{
		case ECirrovaParameterValueType::Float:
			Value = Pair.Value.FloatValue;
			break;
		case ECirrovaParameterValueType::Int32:
			Value = static_cast<float>(Pair.Value.IntValue);
			break;
		case ECirrovaParameterValueType::Bool:
			Value = Pair.Value.BoolValue ? 1.0f : 0.0f;
			break;
		default:
			OutError = FString::Printf(
				TEXT("模块类型 %s 的参数 %s 类型不受支持。"),
				*TypeName,
				*Pair.Key.ToString()
			);
			return false;
		}
		if (!FMath::IsFinite(Value))
		{
			OutError = FString::Printf(TEXT("模块类型 %s 的参数 %s 无效。"), *TypeName, *Pair.Key.ToString());
			return false;
		}
		const bool bBelowMin = Schema->bExclusiveMin
			? Value <= Schema->MinValue : Value < Schema->MinValue;
		const bool bAboveMax = Schema->bExclusiveMax
			? Value >= Schema->MaxValue : Value > Schema->MaxValue;
		if (bBelowMin || bAboveMax)
		{
			const TCHAR* LeftBracket = Schema->bExclusiveMin ? TEXT("(") : TEXT("[");
			const TCHAR* RightBracket = Schema->bExclusiveMax ? TEXT(")") : TEXT("]");
			OutError = FString::Printf(
				TEXT("模块类型 %s 的参数 %s = %g 超出范围 %s%g, %g%s。"),
				*TypeName,
				*Pair.Key.ToString(),
				Value,
				LeftBracket,
				Schema->MinValue,
				Schema->MaxValue,
				RightBracket
			);
			return false;
		}
	}
	OutError.Reset();
	return true;
}

uint64 FCirrovaModuleRegistry::GetGraphTypeId(const FName TypeId) const
{
	const FEntry* Entry = Entries.Find(TypeId);
	return Entry ? Entry->Descriptor.GraphTypeId : 0;
}

bool FCirrovaModuleRegistry::IsGraphTypeIdTaken(const uint64 GraphTypeId) const
{
	for (const auto& Pair : Entries)
	{
		if (Pair.Value.Descriptor.GraphTypeId == GraphTypeId)
		{
			return true;
		}
	}
	return false;
}

TArray<uint64> FCirrovaModuleRegistry::GetRegisteredGraphTypeIds() const
{
	TArray<uint64> Ids;
	Ids.Reserve(Entries.Num());
	for (const auto& Pair : Entries)
	{
		Ids.Add(Pair.Value.Descriptor.GraphTypeId);
	}
	Ids.Sort();
	return Ids;
}

bool FCirrovaModuleRegistry::IsRegistered(const FName TypeId) const
{
	return Entries.Contains(TypeId);
}

TUniquePtr<FCirrovaModuleExecutor> FCirrovaModuleRegistry::Create(
	const FCirrovaModuleConfig& Config
) const
{
	const FName ExecutorId = Config.ExecutorId.IsNone() ? Config.TypeId : Config.ExecutorId;
	return CreateByExecutor(ExecutorId, Config);
}

TUniquePtr<FCirrovaModuleExecutor> FCirrovaModuleRegistry::CreateByExecutor(
	const FName ExecutorId,
	const FCirrovaModuleConfig& Config
) const
{
	if (ExecutorId.IsNone() || !Config.bEnabled)
	{
		return nullptr;
	}

	const FEntry* Entry = Entries.Find(ExecutorId);
	if (!Entry)
	{
		return nullptr;
	}
	FString Error;
	if (!ValidateTypedParametersAgainst(*Entry, Config.Parameters, Error))
	{
		return nullptr;
	}
	FCirrovaModuleConfig Resolved = Config;
	for (const FCirrovaParameterSchema& Schema : Entry->Descriptor.Parameters)
	{
		if (!Resolved.Parameters.Contains(Schema.Name))
		{
			Resolved.Parameters.Add(Schema.Name, FCirrovaParameterValue(Schema.DefaultValue));
		}
	}
	return Entry->Factory(Resolved);
}

void FCirrovaModuleRegistry::GetRegisteredTypes(TArray<FName>& OutTypes) const
{
	Entries.GenerateKeyArray(OutTypes);
}

TArray<FName> FCirrovaModuleRegistry::GetRegisteredTypeIds() const
{
	TArray<FName> Ids;
	Entries.GenerateKeyArray(Ids);
	return Ids;
}

void FCirrovaModuleRegistry::Reset()
{
	Entries.Reset();
	HostCapabilities = CirrovaHostCapability::Default;
}
