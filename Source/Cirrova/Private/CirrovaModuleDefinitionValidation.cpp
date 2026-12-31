#include "CirrovaModuleDefinitionValidation.h"

#include "CirrovaGameplayBehavior.h"
#include "CirrovaRoleContract.h"

namespace
{
	constexpr int32 MaxNameChars = 128;
	constexpr int32 MaxPortCount = 64;
	constexpr int32 MaxModeCount = 16;
	constexpr int32 MaxParameterCount = 64;
	constexpr int32 MaxOutputCount = 64;
	constexpr int32 MaxBehaviorCount = 32;
	constexpr int32 MaxPresentationRuleCount = 64;
	constexpr int32 MaxRoleSlotCount = 16;
	constexpr int32 MinCurvePointCount = 2;
	constexpr int32 MaxCurvePointCount = 64;
	constexpr uint32 ValidClassMask = 0xFFu;

	bool IsValidNameText(const FString& Text)
	{
		if (Text.IsEmpty() || Text.Len() > MaxNameChars || Text.Equals(TEXT("None"), ESearchCase::IgnoreCase))
		{
			return false;
		}
		bool bHasVisibleChar = false;
		for (int32 Index = 0; Index < Text.Len(); ++Index)
		{
			const TCHAR Ch = Text[Index];
			if (Ch < TEXT(' ') || Ch == 0x7f)
			{
				return false;
			}
			bHasVisibleChar |= !FChar::IsWhitespace(Ch);
		}
		return bHasVisibleChar;
	}

	bool IsValidName(const FName Name)
	{
		return IsValidNameText(Name.ToString());
	}

	bool IsValidParameterType(const ECirrovaParameterValueType Type)
	{
		return static_cast<uint8>(Type) <= static_cast<uint8>(ECirrovaParameterValueType::Curve);
	}

	const TCHAR* ParameterValueTypeText(const ECirrovaParameterValueType Type)
	{
		switch (Type)
		{
		case ECirrovaParameterValueType::Bool: return TEXT("Bool");
		case ECirrovaParameterValueType::Int32: return TEXT("Int32");
		case ECirrovaParameterValueType::Float: return TEXT("Float");
		case ECirrovaParameterValueType::Enum: return TEXT("Enum");
		case ECirrovaParameterValueType::Vector: return TEXT("Vector");
		case ECirrovaParameterValueType::Curve: return TEXT("Curve");
		default: return TEXT("Unknown");
		}
	}

	bool IsValidPortDomain(const ECirrovaModulePortDomain Domain)
	{
		return static_cast<uint8>(Domain) <= static_cast<uint8>(ECirrovaModulePortDomain::SignalScalar);
	}

	bool IsValidPortDirection(const ECirrovaModulePortDirection Direction)
	{
		return static_cast<uint8>(Direction) <= static_cast<uint8>(ECirrovaModulePortDirection::Bidirectional);
	}

	bool IsValidExecutionClass(const ECirrovaModuleExecutionClass ExecutionClass)
	{
		return static_cast<uint8>(ExecutionClass) <= static_cast<uint8>(ECirrovaModuleExecutionClass::Composite);
	}

	bool IsValidSamplePhase(const ECirrovaModuleSamplePhase Phase)
	{
		return static_cast<uint8>(Phase) <= static_cast<uint8>(ECirrovaModuleSamplePhase::PresentationInterpolated);
	}

	bool IsValidOutputUnit(const ECirrovaModuleOutputUnit Unit)
	{
		return static_cast<uint8>(Unit) <= static_cast<uint8>(ECirrovaModuleOutputUnit::Watts);
	}

	bool IsValidPresentationSourceKind(const ECirrovaPresentationRuleSourceKind SourceKind)
	{
		return static_cast<uint8>(SourceKind) <= static_cast<uint8>(ECirrovaPresentationRuleSourceKind::Event);
	}

	bool IsValidPresentationSemantic(const ECirrovaPresentationSemantic Semantic)
	{
		return static_cast<uint8>(Semantic) <= static_cast<uint8>(ECirrovaPresentationSemantic::CustomChannel);
	}

	bool IsFiniteVectorValue(const FVector& Value)
	{
		return FMath::IsFinite(Value.X) && FMath::IsFinite(Value.Y) && FMath::IsFinite(Value.Z);
	}

	bool ValidateCurvePoints(const TArray<FVector2D>& Points, FString& OutReason)
	{
		if (Points.IsEmpty())
		{
			OutReason.Reset();
			return true;
		}
		if (Points.Num() < MinCurvePointCount || Points.Num() > MaxCurvePointCount)
		{
			OutReason = FString::Printf(
				TEXT("曲线点数必须在 %d..%d"),
				MinCurvePointCount,
				MaxCurvePointCount
			);
			return false;
		}
		for (int32 Index = 0; Index < Points.Num(); ++Index)
		{
			const FVector2D& Point = Points[Index];
			if (!FMath::IsFinite(Point.X) || !FMath::IsFinite(Point.Y))
			{
				OutReason = FString::Printf(TEXT("曲线第 %d 个点包含非有限分量"), Index);
				return false;
			}
			if (Index > 0 && !(Point.X > Points[Index - 1].X))
			{
				OutReason = FString::Printf(TEXT("曲线 X 必须严格递增（第 %d 个点）"), Index);
				return false;
			}
		}
		OutReason.Reset();
		return true;
	}

	void AddIssue(
		TArray<FCirrovaModuleDefinitionIssue>& OutIssues,
		const TCHAR* Code,
		const FString& Field,
		const FString& Message,
		const bool bError = true
	)
	{
		FCirrovaModuleDefinitionIssue Issue;
		Issue.Code = FName(Code);
		Issue.Field = Field;
		Issue.Message = Message;
		Issue.bError = bError;
		OutIssues.Add(MoveTemp(Issue));
	}

	bool ValidateParameterSchema(const FCirrovaDefinitionParameterSchema& Schema, FString& OutReason)
	{
		OutReason.Reset();
		if (!IsValidName(Schema.Name))
		{
			OutReason = TEXT("参数名称必须非空、合法且不超过 128 字符");
			return false;
		}
		if (!IsValidParameterType(Schema.Type))
		{
			OutReason = TEXT("参数类型无效");
			return false;
		}

		const FString ParameterName = Schema.Name.ToString();
		switch (Schema.Type)
		{
		case ECirrovaParameterValueType::Bool:
			if (Schema.DefaultValue.Type != ECirrovaParameterValueType::Bool
				|| Schema.MinValue.Type != ECirrovaParameterValueType::Bool
				|| Schema.MaxValue.Type != ECirrovaParameterValueType::Bool)
			{
				OutReason = FString::Printf(TEXT("参数 %s 的默认值/最小值/最大值类型必须为 Bool"), *ParameterName);
				return false;
			}
			return true;

		case ECirrovaParameterValueType::Int32:
		{
			if (Schema.DefaultValue.Type != ECirrovaParameterValueType::Int32
				|| Schema.MinValue.Type != ECirrovaParameterValueType::Int32
				|| Schema.MaxValue.Type != ECirrovaParameterValueType::Int32)
			{
				OutReason = FString::Printf(TEXT("参数 %s 的默认值/最小值/最大值类型必须为 Int32"), *ParameterName);
				return false;
			}
			const int32 MinValue = Schema.MinValue.IntValue;
			const int32 MaxValue = Schema.MaxValue.IntValue;
			const int32 DefaultValue = Schema.DefaultValue.IntValue;
			if (MinValue > MaxValue)
			{
				OutReason = FString::Printf(TEXT("参数 %s 的最小值 %d 大于最大值 %d"), *ParameterName, MinValue, MaxValue);
				return false;
			}
			const bool bBelowMin = Schema.bExclusiveMin ? DefaultValue <= MinValue : DefaultValue < MinValue;
			const bool bAboveMax = Schema.bExclusiveMax ? DefaultValue >= MaxValue : DefaultValue > MaxValue;
			if (bBelowMin || bAboveMax)
			{
				OutReason = FString::Printf(
					TEXT("参数 %s 的默认值 %d 超出范围 [%d, %d]"),
					*ParameterName,
					DefaultValue,
					MinValue,
					MaxValue
				);
				return false;
			}
			return true;
		}

		case ECirrovaParameterValueType::Float:
		{
			if (Schema.DefaultValue.Type != ECirrovaParameterValueType::Float
				|| Schema.MinValue.Type != ECirrovaParameterValueType::Float
				|| Schema.MaxValue.Type != ECirrovaParameterValueType::Float)
			{
				OutReason = FString::Printf(TEXT("参数 %s 的默认值/最小值/最大值类型必须为 Float"), *ParameterName);
				return false;
			}
			const float MinValue = Schema.MinValue.FloatValue;
			const float MaxValue = Schema.MaxValue.FloatValue;
			const float DefaultValue = Schema.DefaultValue.FloatValue;
			if (!FMath::IsFinite(MinValue) || !FMath::IsFinite(MaxValue) || !FMath::IsFinite(DefaultValue))
			{
				OutReason = FString::Printf(TEXT("参数 %s 的默认值/最小值/最大值必须为有限数"), *ParameterName);
				return false;
			}
			if (MinValue > MaxValue)
			{
				OutReason = FString::Printf(TEXT("参数 %s 的最小值 %g 大于最大值 %g"), *ParameterName, MinValue, MaxValue);
				return false;
			}
			const bool bBelowMin = Schema.bExclusiveMin ? DefaultValue <= MinValue : DefaultValue < MinValue;
			const bool bAboveMax = Schema.bExclusiveMax ? DefaultValue >= MaxValue : DefaultValue > MaxValue;
			if (bBelowMin || bAboveMax)
			{
				OutReason = FString::Printf(
					TEXT("参数 %s 的默认值 %g 超出范围 [%g, %g]"),
					*ParameterName,
					DefaultValue,
					MinValue,
					MaxValue
				);
				return false;
			}
			return true;
		}

		case ECirrovaParameterValueType::Enum:
		{
			if (Schema.EnumOptions.IsEmpty())
			{
				OutReason = FString::Printf(TEXT("枚举参数 %s 至少需要一个选项"), *ParameterName);
				return false;
			}
			TSet<FName> SeenOptions;
			for (const FName& Option : Schema.EnumOptions)
			{
				if (!IsValidName(Option))
				{
					OutReason = FString::Printf(TEXT("枚举参数 %s 的选项 %s 非法"), *ParameterName, *Option.ToString());
					return false;
				}
				if (SeenOptions.Contains(Option))
				{
					OutReason = FString::Printf(TEXT("枚举参数 %s 的选项 %s 重复"), *ParameterName, *Option.ToString());
					return false;
				}
				SeenOptions.Add(Option);
			}
			if (Schema.DefaultValue.Type != ECirrovaParameterValueType::Enum)
			{
				OutReason = FString::Printf(TEXT("枚举参数 %s 的默认值类型必须为 Enum"), *ParameterName);
				return false;
			}
			if (!Schema.EnumOptions.Contains(Schema.DefaultValue.EnumValue))
			{
				OutReason = FString::Printf(
					TEXT("枚举参数 %s 的默认值 %s 不在选项中"),
					*ParameterName,
					*Schema.DefaultValue.EnumValue.ToString()
				);
				return false;
			}
			return true;
		}

		case ECirrovaParameterValueType::Vector:
		{
			// 向量参数仅校验默认值类型与有限性；Min/Max 不强制，避免编辑默认值造成误报。
			if (Schema.DefaultValue.Type != ECirrovaParameterValueType::Vector)
			{
				OutReason = FString::Printf(TEXT("参数 %s 的默认值类型必须为 Vector"), *ParameterName);
				return false;
			}
			if (!IsFiniteVectorValue(Schema.DefaultValue.VectorValue))
			{
				OutReason = FString::Printf(TEXT("向量参数 %s 的默认值包含非有限分量"), *ParameterName);
				return false;
			}
			return true;
		}

		case ECirrovaParameterValueType::Curve:
		{
			if (Schema.DefaultValue.Type != ECirrovaParameterValueType::Curve)
			{
				OutReason = FString::Printf(TEXT("曲线参数 %s 的默认值类型必须为 Curve"), *ParameterName);
				return false;
			}
			FString CurveReason;
			if (!ValidateCurvePoints(Schema.DefaultValue.CurvePoints, CurveReason))
			{
				OutReason = FString::Printf(TEXT("曲线参数 %s 无效：%s"), *ParameterName, *CurveReason);
				return false;
			}
			return true;
		}

		default:
			OutReason = FString::Printf(TEXT("参数 %s 的类型无效"), *ParameterName);
			return false;
		}
	}

	bool ValidateValueAgainstSchema(
		const FCirrovaDefinitionParameterSchema& Schema,
		const FCirrovaParameterValue& Value,
		FString& OutError
	)
	{
		OutError.Reset();
		if (!IsValidParameterType(Schema.Type))
		{
			OutError = TEXT("参数 schema 的类型无效。");
			return false;
		}
		const FString ParameterName = Schema.Name.ToString();
		if (Value.Type != Schema.Type)
		{
			OutError = FString::Printf(
				TEXT("参数 %s 类型不匹配：期望 %s，实际 %s。"),
				*ParameterName,
				ParameterValueTypeText(Schema.Type),
				ParameterValueTypeText(Value.Type)
			);
			return false;
		}

		switch (Schema.Type)
		{
		case ECirrovaParameterValueType::Bool:
			return true;

		case ECirrovaParameterValueType::Int32:
		{
			if (Schema.MinValue.Type != ECirrovaParameterValueType::Int32
				|| Schema.MaxValue.Type != ECirrovaParameterValueType::Int32)
			{
				OutError = FString::Printf(TEXT("参数 %s 的最小值/最大值类型必须为 Int32。"), *ParameterName);
				return false;
			}
			const double MinValue = static_cast<double>(Schema.MinValue.IntValue);
			const double MaxValue = static_cast<double>(Schema.MaxValue.IntValue);
			const double CurrentValue = static_cast<double>(Value.IntValue);
			const bool bBelowMin = Schema.bExclusiveMin ? CurrentValue <= MinValue : CurrentValue < MinValue;
			const bool bAboveMax = Schema.bExclusiveMax ? CurrentValue >= MaxValue : CurrentValue > MaxValue;
			if (bBelowMin || bAboveMax)
			{
				OutError = FString::Printf(
					TEXT("参数 %s 的值 %d 超出范围 [%d, %d]。"),
					*ParameterName,
					Value.IntValue,
					Schema.MinValue.IntValue,
					Schema.MaxValue.IntValue
				);
				return false;
			}
			return true;
		}

		case ECirrovaParameterValueType::Float:
		{
			if (!FMath::IsFinite(Value.FloatValue))
			{
				OutError = FString::Printf(TEXT("参数 %s 的值必须为有限数。"), *ParameterName);
				return false;
			}
			if (Schema.MinValue.Type != ECirrovaParameterValueType::Float
				|| Schema.MaxValue.Type != ECirrovaParameterValueType::Float)
			{
				OutError = FString::Printf(TEXT("参数 %s 的最小值/最大值类型必须为 Float。"), *ParameterName);
				return false;
			}
			const float MinValue = Schema.MinValue.FloatValue;
			const float MaxValue = Schema.MaxValue.FloatValue;
			if (!FMath::IsFinite(MinValue) || !FMath::IsFinite(MaxValue) || MinValue > MaxValue)
			{
				OutError = FString::Printf(TEXT("参数 %s 的最小值/最大值范围无效。"), *ParameterName);
				return false;
			}
			const bool bBelowMin = Schema.bExclusiveMin ? Value.FloatValue <= MinValue : Value.FloatValue < MinValue;
			const bool bAboveMax = Schema.bExclusiveMax ? Value.FloatValue >= MaxValue : Value.FloatValue > MaxValue;
			if (bBelowMin || bAboveMax)
			{
				OutError = FString::Printf(
					TEXT("参数 %s 的值 %g 超出范围 [%g, %g]。"),
					*ParameterName,
					Value.FloatValue,
					MinValue,
					MaxValue
				);
				return false;
			}
			return true;
		}

		case ECirrovaParameterValueType::Enum:
		{
			if (!Schema.EnumOptions.Contains(Value.EnumValue))
			{
				OutError = FString::Printf(
					TEXT("参数 %s 的枚举值 %s 不在允许选项内。"),
					*ParameterName,
					*Value.EnumValue.ToString()
				);
				return false;
			}
			return true;
		}

		case ECirrovaParameterValueType::Vector:
		{
			if (!IsFiniteVectorValue(Value.VectorValue))
			{
				OutError = FString::Printf(TEXT("参数 %s 的向量值包含非有限分量。"), *ParameterName);
				return false;
			}
			return true;
		}

		case ECirrovaParameterValueType::Curve:
		{
			FString CurveReason;
			if (!ValidateCurvePoints(Value.CurvePoints, CurveReason))
			{
				OutError = FString::Printf(TEXT("参数 %s 无效：%s。"), *ParameterName, *CurveReason);
				return false;
			}
			return true;
		}

		default:
			OutError = FString::Printf(TEXT("参数 %s 的类型无效。"), *ParameterName);
			return false;
		}
	}

	void ValidateParameterList(
		const TArray<FCirrovaDefinitionParameterSchema>& Parameters,
		TArray<FCirrovaModuleDefinitionIssue>& OutIssues
	)
	{
		if (Parameters.Num() > MaxParameterCount)
		{
			AddIssue(
				OutIssues,
				TEXT("Module.ParameterSchemaInvalid"),
				TEXT("Parameters"),
				FString::Printf(TEXT("参数数量不能超过 %d。"), MaxParameterCount)
			);
		}
		TSet<FName> SeenNames;
		for (int32 Index = 0; Index < Parameters.Num(); ++Index)
		{
			const FCirrovaDefinitionParameterSchema& Schema = Parameters[Index];
			const FString Field = FString::Printf(TEXT("Parameters[%d]"), Index);
			FString Reason;
			if (!ValidateParameterSchema(Schema, Reason))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.ParameterSchemaInvalid"),
					Field,
					FString::Printf(TEXT("参数 %s 定义无效：%s。"), *Schema.Name.ToString(), *Reason)
				);
			}
			if (IsValidName(Schema.Name))
			{
				if (SeenNames.Contains(Schema.Name))
				{
					AddIssue(
						OutIssues,
						TEXT("Module.ParameterSchemaInvalid"),
						Field,
						FString::Printf(TEXT("参数名称 %s 重复。"), *Schema.Name.ToString())
					);
				}
				else
				{
					SeenNames.Add(Schema.Name);
				}
			}
		}
	}

	void ValidatePorts(
		const UCirrovaModuleDefinition& Definition,
		TArray<FCirrovaModuleDefinitionIssue>& OutIssues
	)
	{
		if (Definition.Ports.IsEmpty())
		{
			return;
		}
		if (Definition.Ports.Num() > MaxPortCount)
		{
			AddIssue(
				OutIssues,
				TEXT("Module.PortInvalid"),
				TEXT("Ports"),
				FString::Printf(TEXT("端口数量不能超过 %d。"), MaxPortCount)
			);
		}
		TMap<FName, int32> FirstPortIndex;
		for (int32 Index = 0; Index < Definition.Ports.Num(); ++Index)
		{
			const FCirrovaModulePortDefinition& Port = Definition.Ports[Index];
			const FString Field = FString::Printf(TEXT("Ports[%d]"), Index);
			if (!IsValidName(Port.Name))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.PortInvalid"),
					Field + TEXT(".Name"),
					FString::Printf(TEXT("端口 %d 的名称必须非空、合法且不超过 128 字符。"), Index)
				);
			}
			else if (const int32* FirstIndex = FirstPortIndex.Find(Port.Name))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.PortDuplicate"),
					Field + TEXT(".Name"),
					FString::Printf(TEXT("端口名称 %s 重复（首次出现在端口 %d）。"), *Port.Name.ToString(), *FirstIndex)
				);
			}
			else
			{
				FirstPortIndex.Add(Port.Name, Index);
			}
			if (!IsValidPortDomain(Port.Domain))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.PortInvalid"),
					Field + TEXT(".Domain"),
					FString::Printf(TEXT("端口 %d 的物理域无效。"), Index)
				);
			}
			if (!IsValidPortDirection(Port.Direction))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.PortInvalid"),
					Field + TEXT(".Direction"),
					FString::Printf(TEXT("端口 %d 的方向无效。"), Index)
				);
			}
			if (Port.MaxConnections < 1 || Port.MaxConnections > 64)
			{
				AddIssue(
					OutIssues,
					TEXT("Module.PortInvalid"),
					Field + TEXT(".MaxConnections"),
					FString::Printf(TEXT("端口 %d 的最大连接数必须在 1..64。"), Index)
				);
			}
		}
		if (Definition.ExecutionClass == ECirrovaModuleExecutionClass::Effector)
		{
			const FCirrovaModulePortDefinition& FirstPort = Definition.Ports[0];
			if (FirstPort.Domain != ECirrovaModulePortDomain::SignalScalar
				|| FirstPort.Direction != ECirrovaModulePortDirection::Input)
			{
				AddIssue(
					OutIssues,
					TEXT("Module.PortInvalid"),
					TEXT("Ports[0]"),
					TEXT("Effector 模块的端口 0 必须是 SignalScalar 输入。")
				);
			}
		}
	}

	void ValidateModes(
		const UCirrovaModuleDefinition& Definition,
		TArray<FCirrovaModuleDefinitionIssue>& OutIssues
	)
	{
		const uint32 ExecutionClassBit = IsValidExecutionClass(Definition.ExecutionClass)
			? (1u << static_cast<uint32>(CirrovaModuleDefinitionConvert::ToCoreExecutionClass(Definition.ExecutionClass)))
			: 0u;
		if (Definition.Modes.Num() > MaxModeCount)
		{
			AddIssue(
				OutIssues,
				TEXT("Module.ModeInvalid"),
				TEXT("Modes"),
				FString::Printf(TEXT("执行模式数量不能超过 %d。"), MaxModeCount)
			);
		}
		TSet<uint32> SeenModeIds;
		for (int32 Index = 0; Index < Definition.Modes.Num(); ++Index)
		{
			const FCirrovaModuleModeDefinition& Mode = Definition.Modes[Index];
			const FString Field = FString::Printf(TEXT("Modes[%d]"), Index);
			if (Mode.ModeId == 0)
			{
				AddIssue(OutIssues, TEXT("Module.ModeInvalid"), Field + TEXT(".ModeId"), TEXT("ModeId 不能为 0。"));
			}
			else if (SeenModeIds.Contains(Mode.ModeId))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.ModeInvalid"),
					Field + TEXT(".ModeId"),
					FString::Printf(TEXT("ModeId %u 重复。"), Mode.ModeId)
				);
			}
			else
			{
				SeenModeIds.Add(Mode.ModeId);
			}

			if (Mode.ClassMask == 0 || (Mode.ClassMask & ~ValidClassMask) != 0)
			{
				AddIssue(
					OutIssues,
					TEXT("Module.ModeInvalid"),
					Field + TEXT(".ClassMask"),
					FString::Printf(TEXT("模式 %u 的类别掩码无效或包含非法位。"), Mode.ModeId)
				);
			}
			else if (ExecutionClassBit == 0 || (Mode.ClassMask & ExecutionClassBit) == 0)
			{
				AddIssue(
					OutIssues,
					TEXT("Module.ModeInvalid"),
					Field + TEXT(".ClassMask"),
					FString::Printf(TEXT("模式 %u 的类别掩码缺少模块自身执行类别对应的位。"), Mode.ModeId)
				);
			}

			TSet<int32> RequiredPorts;
			for (const int32 PortIndex : Mode.RequiredPorts)
			{
				if (PortIndex < 0 || PortIndex >= Definition.Ports.Num())
				{
					AddIssue(
						OutIssues,
						TEXT("Module.ModeInvalid"),
						Field + TEXT(".RequiredPorts"),
						FString::Printf(
							TEXT("模式 %u 的必需端口索引 %d 超出端口数量 %d。"),
							Mode.ModeId,
							PortIndex,
							Definition.Ports.Num()
						)
					);
				}
				else if (RequiredPorts.Contains(PortIndex))
				{
					AddIssue(
						OutIssues,
						TEXT("Module.ModeInvalid"),
						Field + TEXT(".RequiredPorts"),
						FString::Printf(TEXT("模式 %u 的必需端口索引 %d 重复。"), Mode.ModeId, PortIndex)
					);
				}
				else
				{
					RequiredPorts.Add(PortIndex);
				}
			}

			TSet<int32> ForbiddenPorts;
			for (const int32 PortIndex : Mode.ForbiddenPorts)
			{
				if (PortIndex < 0 || PortIndex >= Definition.Ports.Num())
				{
					AddIssue(
						OutIssues,
						TEXT("Module.ModeInvalid"),
						Field + TEXT(".ForbiddenPorts"),
						FString::Printf(
							TEXT("模式 %u 的禁止端口索引 %d 超出端口数量 %d。"),
							Mode.ModeId,
							PortIndex,
							Definition.Ports.Num()
						)
					);
				}
				else if (ForbiddenPorts.Contains(PortIndex))
				{
					AddIssue(
						OutIssues,
						TEXT("Module.ModeInvalid"),
						Field + TEXT(".ForbiddenPorts"),
						FString::Printf(TEXT("模式 %u 的禁止端口索引 %d 重复。"), Mode.ModeId, PortIndex)
					);
				}
				else
				{
					ForbiddenPorts.Add(PortIndex);
					if (RequiredPorts.Contains(PortIndex))
					{
						AddIssue(
							OutIssues,
							TEXT("Module.ModeInvalid"),
							Field,
							FString::Printf(TEXT("模式 %u 同时把端口 %d 列为必需与禁止。"), Mode.ModeId, PortIndex)
						);
					}
				}
			}
		}
	}

	void ValidateOutputs(
		const UCirrovaModuleDefinition& Definition,
		TArray<FCirrovaModuleDefinitionIssue>& OutIssues
	)
	{
		if (Definition.Outputs.Num() > MaxOutputCount)
		{
			AddIssue(
				OutIssues,
				TEXT("Module.OutputInvalid"),
				TEXT("Outputs"),
				FString::Printf(TEXT("输出数量不能超过 %d。"), MaxOutputCount)
			);
		}
		TSet<FName> SeenKeys;
		for (int32 Index = 0; Index < Definition.Outputs.Num(); ++Index)
		{
			const FCirrovaModuleOutputDeclaration& Output = Definition.Outputs[Index];
			const FString Field = FString::Printf(TEXT("Outputs[%d]"), Index);
			if (!IsValidName(Output.Key))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.OutputInvalid"),
					Field + TEXT(".Key"),
					FString::Printf(TEXT("输出 %d 的键名必须非空、合法且不超过 128 字符。"), Index)
				);
			}
			else if (SeenKeys.Contains(Output.Key))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.OutputInvalid"),
					Field + TEXT(".Key"),
					FString::Printf(TEXT("输出键 %s 重复。"), *Output.Key.ToString())
				);
			}
			else
			{
				SeenKeys.Add(Output.Key);
			}
			if (!IsValidSamplePhase(Output.Phase))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.OutputInvalid"),
					Field + TEXT(".Phase"),
					FString::Printf(TEXT("输出 %d 的采样阶段无效。"), Index)
				);
			}
			if (!IsValidOutputUnit(Output.Unit))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.OutputInvalid"),
					Field + TEXT(".Unit"),
					FString::Printf(TEXT("输出 %d 的单位无效。"), Index)
				);
			}
		}
	}

	void ValidateBehaviors(
		const UCirrovaModuleDefinition& Definition,
		TArray<FCirrovaModuleDefinitionIssue>& OutIssues
	)
	{
		if (Definition.DefaultBehaviors.Num() > MaxBehaviorCount)
		{
			AddIssue(
				OutIssues,
				TEXT("Module.BehaviorDefaultInvalid"),
				TEXT("DefaultBehaviors"),
				FString::Printf(TEXT("默认行为数量不能超过 %d。"), MaxBehaviorCount)
			);
		}
		TSet<FName> SeenIds;
		for (int32 Index = 0; Index < Definition.DefaultBehaviors.Num(); ++Index)
		{
			const FCirrovaModuleBehaviorDefault& Behavior = Definition.DefaultBehaviors[Index];
			const FString Field = FString::Printf(TEXT("DefaultBehaviors[%d]"), Index);
			if (!IsValidName(Behavior.BehaviorId))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.BehaviorDefaultInvalid"),
					Field + TEXT(".BehaviorId"),
					FString::Printf(TEXT("默认行为 %d 的 BehaviorId 必须非空、合法且不超过 128 字符。"), Index)
				);
			}
			else if (SeenIds.Contains(Behavior.BehaviorId))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.BehaviorDefaultInvalid"),
					Field + TEXT(".BehaviorId"),
					FString::Printf(TEXT("默认行为 ID %s 重复。"), *Behavior.BehaviorId.ToString())
				);
			}
			else
			{
				SeenIds.Add(Behavior.BehaviorId);
			}
			if (Behavior.BehaviorClass.IsNull())
			{
				AddIssue(
					OutIssues,
					TEXT("Module.BehaviorClassUnresolved"),
					Field + TEXT(".BehaviorClass"),
					FString::Printf(TEXT("默认行为 %s 未指定行为类。"), *Behavior.BehaviorId.ToString())
				);
			}
		}
	}

	void ValidatePresentationRules(
		const UCirrovaModuleDefinition& Definition,
		TArray<FCirrovaModuleDefinitionIssue>& OutIssues
	)
	{
		if (Definition.DefaultPresentationRules.Num() > MaxPresentationRuleCount)
		{
			AddIssue(
				OutIssues,
				TEXT("Module.PresentationRuleInvalid"),
				TEXT("DefaultPresentationRules"),
				FString::Printf(TEXT("默认表现规则数量不能超过 %d。"), MaxPresentationRuleCount)
			);
		}
		TSet<FName> OutputKeys;
		for (const FCirrovaModuleOutputDeclaration& Output : Definition.Outputs)
		{
			OutputKeys.Add(Output.Key);
		}
		const FName RotationKey(TEXT("Rotation"));
		const FName TranslationKey(TEXT("Translation"));
		const FName ScalarKey(TEXT("Scalar"));

		TSet<FName> SeenRuleIds;
		for (int32 Index = 0; Index < Definition.DefaultPresentationRules.Num(); ++Index)
		{
			const FCirrovaPresentationRule& Rule = Definition.DefaultPresentationRules[Index];
			const FString Field = FString::Printf(TEXT("DefaultPresentationRules[%d]"), Index);
			if (!IsValidName(Rule.RuleId))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.PresentationRuleInvalid"),
					Field + TEXT(".RuleId"),
					FString::Printf(TEXT("表现规则 %d 的 RuleId 必须非空、合法且不超过 128 字符。"), Index)
				);
			}
			else if (SeenRuleIds.Contains(Rule.RuleId))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.PresentationRuleInvalid"),
					Field + TEXT(".RuleId"),
					FString::Printf(TEXT("表现规则 ID %s 重复。"), *Rule.RuleId.ToString())
				);
			}
			else
			{
				SeenRuleIds.Add(Rule.RuleId);
			}

			if (!IsValidPresentationSourceKind(Rule.SourceKind))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.PresentationRuleInvalid"),
					Field + TEXT(".SourceKind"),
					FString::Printf(TEXT("表现规则 %s 的来源种类无效。"), *Rule.RuleId.ToString())
				);
			}
			if (!IsValidPresentationSemantic(Rule.Semantic))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.PresentationRuleInvalid"),
					Field + TEXT(".Semantic"),
					FString::Printf(TEXT("表现规则 %s 的语义无效。"), *Rule.RuleId.ToString())
				);
			}

			if (!IsValidName(Rule.SourceKey))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.PresentationRuleInvalid"),
					Field + TEXT(".SourceKey"),
					FString::Printf(TEXT("表现规则 %s 的 SourceKey 必须非空且合法。"), *Rule.RuleId.ToString())
				);
			}
			else if (Rule.SourceKind == ECirrovaPresentationRuleSourceKind::ModuleOutput)
			{
				if (!OutputKeys.Contains(Rule.SourceKey))
				{
					AddIssue(
						OutIssues,
						TEXT("Module.PresentationRuleInvalid"),
						Field + TEXT(".SourceKey"),
						FString::Printf(
							TEXT("表现规则 %s 引用的模块输出 %s 未在 Outputs 中声明。"),
							*Rule.RuleId.ToString(),
							*Rule.SourceKey.ToString()
						)
					);
				}
			}
			else if (Rule.SourceKind == ECirrovaPresentationRuleSourceKind::ModuleAnimation)
			{
				const bool bValidAnimationKey = Rule.SourceKey == RotationKey
					|| Rule.SourceKey == TranslationKey
					|| Rule.SourceKey == ScalarKey;
				if (!bValidAnimationKey)
				{
					AddIssue(
						OutIssues,
						TEXT("Module.PresentationRuleInvalid"),
						Field + TEXT(".SourceKey"),
						FString::Printf(
							TEXT("表现规则 %s 的模块动画来源键 %s 必须为 Rotation/Translation/Scalar。"),
							*Rule.RuleId.ToString(),
							*Rule.SourceKey.ToString()
						)
					);
				}
			}

			if (!FMath::IsFinite(Rule.Scale) || !FMath::IsFinite(Rule.Offset))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.PresentationRuleInvalid"),
					Field,
					FString::Printf(TEXT("表现规则 %s 的 Scale/Offset 必须为有限数。"), *Rule.RuleId.ToString())
				);
			}
		}
	}

	bool IsRoleSlotProviderAllowed(const ECirrovaRoleType RoleType)
	{
		const FCirrovaRoleTypeDescriptor* Descriptor = CirrovaRoleContract::FindRoleTypeDescriptor(RoleType);
		if (!Descriptor)
		{
			return false;
		}
		return Descriptor->AllowedProviders.Contains(ECirrovaRoleProviderKind::Module)
			|| Descriptor->AllowedProviders.Contains(ECirrovaRoleProviderKind::Wheel);
	}

	void ValidateRoleSlots(
		const UCirrovaModuleDefinition& Definition,
		TArray<FCirrovaModuleDefinitionIssue>& OutIssues
	)
	{
		if (Definition.RoleSlots.Num() > MaxRoleSlotCount)
		{
			AddIssue(
				OutIssues,
				TEXT("Module.RoleSlotInvalid"),
				TEXT("RoleSlots"),
				FString::Printf(TEXT("角色槽数量不能超过 %d。"), MaxRoleSlotCount)
			);
		}
		TSet<FName> SeenSlotNames;
		for (int32 Index = 0; Index < Definition.RoleSlots.Num(); ++Index)
		{
			const FCirrovaModuleRoleSlotDefinition& Slot = Definition.RoleSlots[Index];
			const FString Field = FString::Printf(TEXT("RoleSlots[%d]"), Index);
			if (!IsValidName(Slot.SlotName))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.RoleSlotInvalid"),
					Field + TEXT(".SlotName"),
					FString::Printf(
						TEXT("角色槽 %d 的 SlotName 必须非空、合法且不超过 %d 字符。"),
						Index,
						MaxNameChars)
				);
			}
			else if (SeenSlotNames.Contains(Slot.SlotName))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.RoleSlotInvalid"),
					Field + TEXT(".SlotName"),
					FString::Printf(TEXT("角色槽名称 %s 重复。"), *Slot.SlotName.ToString())
				);
			}
			else
			{
				SeenSlotNames.Add(Slot.SlotName);
			}

			const FCirrovaRoleTypeDescriptor* RoleDescriptor =
				CirrovaRoleContract::FindRoleTypeDescriptor(Slot.RoleType);
			if (!RoleDescriptor || !CirrovaRoleContract::IsRoleTypeNameValid(Slot.RoleType))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.RoleSlotInvalid"),
					Field + TEXT(".RoleType"),
					TEXT("角色槽声明的角色类型无效或未注册。")
				);
			}
			else if (!IsRoleSlotProviderAllowed(Slot.RoleType))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.RoleSlotInvalid"),
					Field + TEXT(".RoleType"),
					FString::Printf(
						TEXT("角色类型 %s 不允许模块或车轮提供者。"),
						*RoleDescriptor->TypeName.ToString())
				);
			}

			TSet<FName> SeenFieldKeys;
			for (int32 FieldIndex = 0; FieldIndex < Slot.FieldKeys.Num(); ++FieldIndex)
			{
				const FName& FieldKey = Slot.FieldKeys[FieldIndex];
				if (!IsValidName(FieldKey))
				{
					AddIssue(
						OutIssues,
						TEXT("Module.RoleSlotInvalid"),
						Field + TEXT(".FieldKeys"),
						FString::Printf(
							TEXT("角色槽 %s 的字段键 %d 非法。"),
							*Slot.SlotName.ToString(),
							FieldIndex)
					);
				}
				else if (SeenFieldKeys.Contains(FieldKey))
				{
					AddIssue(
						OutIssues,
						TEXT("Module.RoleSlotInvalid"),
						Field + TEXT(".FieldKeys"),
						FString::Printf(
							TEXT("角色槽 %s 的字段键 %s 重复。"),
							*Slot.SlotName.ToString(),
							*FieldKey.ToString())
					);
				}
				else
				{
					SeenFieldKeys.Add(FieldKey);
				}
			}
		}
	}

	void ValidateTopologyBinding(
		const UCirrovaModuleDefinition& Definition,
		TArray<FCirrovaModuleDefinitionIssue>& OutIssues
	)
	{
		const FCirrovaModuleTopologyBinding& Binding = Definition.TopologyBinding;
		if (Binding.bCreatesTopologyNode && !IsValidName(Binding.NodeKind))
		{
			AddIssue(
				OutIssues,
				TEXT("Module.TopologyBindingInvalid"),
				TEXT("TopologyBinding.NodeKind"),
				TEXT("拓扑绑定声明创建拓扑节点时，NodeKind 必须非空且合法。")
			);
		}
		if (Binding.bCreatesTopologyNode && Binding.NodeKind == FName(TEXT("Suspension")))
		{
			AddIssue(
				OutIssues,
				TEXT("Module.SuspensionBuiltInRemoved"),
				TEXT("TopologyBinding.NodeKind"),
				TEXT("独立 Suspension 拓扑模块已移除，请改用 Wheel 模块内建空间子图。")
			);
		}
		for (const TPair<FName, FName>& Pair : Binding.PortToNodePort)
		{
			const bool bPortExists = Definition.Ports.ContainsByPredicate(
				[&Pair](const FCirrovaModulePortDefinition& Port) { return Port.Name == Pair.Key; }
			);
			if (!bPortExists)
			{
				AddIssue(
					OutIssues,
					TEXT("Module.TopologyBindingInvalid"),
					FString::Printf(TEXT("TopologyBinding.PortToNodePort[%s]"), *Pair.Key.ToString()),
					FString::Printf(TEXT("拓扑绑定引用的端口 %s 未在 Ports 中声明。"), *Pair.Key.ToString())
				);
			}
		}
		for (const TPair<FName, FName>& Pair : Binding.ParameterToNodeField)
		{
			const bool bParameterExists = Definition.Parameters.ContainsByPredicate(
				[&Pair](const FCirrovaDefinitionParameterSchema& Schema) { return Schema.Name == Pair.Key; }
			);
			if (!bParameterExists)
			{
				AddIssue(
					OutIssues,
					TEXT("Module.TopologyBindingInvalid"),
					FString::Printf(TEXT("TopologyBinding.ParameterToNodeField[%s]"), *Pair.Key.ToString()),
					FString::Printf(TEXT("拓扑绑定引用的参数 %s 未在 Parameters 中声明。"), *Pair.Key.ToString())
				);
			}
		}
	}

	void ValidateNativeCompatibility(
		const UCirrovaModuleDefinition& Definition,
		const FCirrovaModuleTypeDescriptor& Native,
		TArray<FCirrovaModuleDefinitionIssue>& OutIssues
	)
	{
		const auto AddNativeIssue = [&OutIssues](const FString& Field, const FString& Message)
		{
			AddIssue(OutIssues, TEXT("Module.NativeDescriptorIncompatible"), Field, Message);
		};

		if (Definition.TypeId != Definition.ExecutorId)
		{
			AddNativeIssue(
				TEXT("TypeId"),
				FString::Printf(
					TEXT("包装原生执行器 %s 时，定义的 TypeId 必须与执行器标识一致。"),
					*Definition.ExecutorId.ToString()
				)
			);
		}
		if (Definition.GraphTypeId != Native.GraphTypeId)
		{
			AddNativeIssue(
				TEXT("GraphTypeId"),
				FString::Printf(
					TEXT("GraphTypeId %llu 与原生描述符 %llu 不一致。"),
					Definition.GraphTypeId,
					Native.GraphTypeId
				)
			);
		}
		if (!IsValidExecutionClass(Definition.ExecutionClass)
			|| CirrovaModuleDefinitionConvert::ToCoreExecutionClass(Definition.ExecutionClass) != Native.ExecutionClass)
		{
			AddNativeIssue(TEXT("ExecutionClass"), TEXT("执行类别与原生描述符不一致。"));
		}

		if (Definition.Ports.Num() != Native.Ports.Num())
		{
			AddNativeIssue(
				TEXT("Ports"),
				FString::Printf(
					TEXT("端口数量与原生描述符不一致（定义 %d，原生 %d）。"),
					Definition.Ports.Num(),
					Native.Ports.Num()
				)
			);
		}
		const int32 PortCount = FMath::Min(Definition.Ports.Num(), Native.Ports.Num());
		for (int32 Index = 0; Index < PortCount; ++Index)
		{
			const FCirrovaModulePortDefinition& Port = Definition.Ports[Index];
			const FCirrovaPortSchema& NativePort = Native.Ports[Index];
			const FString Field = FString::Printf(TEXT("Ports[%d]"), Index);
			if (Port.Name != NativePort.Name)
			{
				AddNativeIssue(
					Field + TEXT(".Name"),
					FString::Printf(
						TEXT("端口 %d 名称 %s 与原生描述符 %s 不一致。"),
						Index,
						*Port.Name.ToString(),
						*NativePort.Name.ToString()
					)
				);
			}
			if (CirrovaModuleDefinitionConvert::ToCorePortDomain(Port.Domain) != NativePort.Domain)
			{
				AddNativeIssue(Field + TEXT(".Domain"), FString::Printf(TEXT("端口 %d 的物理域与原生描述符不一致。"), Index));
			}
			if (CirrovaModuleDefinitionConvert::ToCorePortDirection(Port.Direction) != NativePort.Direction)
			{
				AddNativeIssue(Field + TEXT(".Direction"), FString::Printf(TEXT("端口 %d 的方向与原生描述符不一致。"), Index));
			}
			if (Port.MaxConnections != NativePort.MaxConnections)
			{
				AddNativeIssue(Field + TEXT(".MaxConnections"), FString::Printf(TEXT("端口 %d 的最大连接数与原生描述符不一致。"), Index));
			}
		}

		if (Definition.Modes.Num() != Native.Modes.Num())
		{
			AddNativeIssue(
				TEXT("Modes"),
				FString::Printf(
					TEXT("执行模式数量与原生描述符不一致（定义 %d，原生 %d）。"),
					Definition.Modes.Num(),
					Native.Modes.Num()
				)
			);
		}
		const int32 ModeCount = FMath::Min(Definition.Modes.Num(), Native.Modes.Num());
		for (int32 Index = 0; Index < ModeCount; ++Index)
		{
			const FCirrovaModuleModeDefinition& Mode = Definition.Modes[Index];
			const FCirrovaModeSchema& NativeMode = Native.Modes[Index];
			const FString Field = FString::Printf(TEXT("Modes[%d]"), Index);
			if (Mode.ModeId != NativeMode.ModeId)
			{
				AddNativeIssue(Field + TEXT(".ModeId"), FString::Printf(TEXT("模式 %d 的 ModeId 与原生描述符不一致。"), Index));
			}
			if (Mode.Priority != NativeMode.Priority)
			{
				AddNativeIssue(Field + TEXT(".Priority"), FString::Printf(TEXT("模式 %d 的 Priority 与原生描述符不一致。"), Index));
			}
			if (Mode.ClassMask != NativeMode.ClassMask)
			{
				AddNativeIssue(Field + TEXT(".ClassMask"), FString::Printf(TEXT("模式 %d 的 ClassMask 与原生描述符不一致。"), Index));
			}
			if (Mode.RequiredCapabilities != NativeMode.RequiredCapabilities)
			{
				AddNativeIssue(Field + TEXT(".RequiredCapabilities"), FString::Printf(TEXT("模式 %d 的 RequiredCapabilities 与原生描述符不一致。"), Index));
			}
			if (Mode.RequiredPorts != NativeMode.RequiredPorts)
			{
				AddNativeIssue(Field + TEXT(".RequiredPorts"), FString::Printf(TEXT("模式 %d 的 RequiredPorts 与原生描述符不一致。"), Index));
			}
			if (Mode.ForbiddenPorts != NativeMode.ForbiddenPorts)
			{
				AddNativeIssue(Field + TEXT(".ForbiddenPorts"), FString::Printf(TEXT("模式 %d 的 ForbiddenPorts 与原生描述符不一致。"), Index));
			}
		}

		if (Definition.Outputs.Num() != Native.Outputs.Num())
		{
			AddNativeIssue(
				TEXT("Outputs"),
				FString::Printf(
					TEXT("输出数量与原生描述符不一致（定义 %d，原生 %d）。"),
					Definition.Outputs.Num(),
					Native.Outputs.Num()
				)
			);
		}
		const int32 OutputCount = FMath::Min(Definition.Outputs.Num(), Native.Outputs.Num());
		for (int32 Index = 0; Index < OutputCount; ++Index)
		{
			const FCirrovaModuleOutputDeclaration& Output = Definition.Outputs[Index];
			const FCirrovaModuleOutputSchema& NativeOutput = Native.Outputs[Index];
			const FString Field = FString::Printf(TEXT("Outputs[%d]"), Index);
			if (Output.Key != NativeOutput.Key)
			{
				AddNativeIssue(Field + TEXT(".Key"), FString::Printf(TEXT("输出 %d 的键名与原生描述符不一致。"), Index));
			}
			if (CirrovaModuleDefinitionConvert::ToCoreSamplePhase(Output.Phase) != NativeOutput.Phase)
			{
				AddNativeIssue(Field + TEXT(".Phase"), FString::Printf(TEXT("输出 %d 的采样阶段与原生描述符不一致。"), Index));
			}
			if (CirrovaModuleDefinitionConvert::ToCoreOutputUnit(Output.Unit) != NativeOutput.Unit)
			{
				AddNativeIssue(Field + TEXT(".Unit"), FString::Printf(TEXT("输出 %d 的单位与原生描述符不一致。"), Index));
			}
			if (Output.bContinuous != NativeOutput.bContinuous)
			{
				AddNativeIssue(Field + TEXT(".bContinuous"), FString::Printf(TEXT("输出 %d 的连续性声明与原生描述符不一致。"), Index));
			}
			if (Output.bRequiresConnection != NativeOutput.bRequiresConnection)
			{
				AddNativeIssue(Field + TEXT(".bRequiresConnection"), FString::Printf(TEXT("输出 %d 的连接依赖声明与原生描述符不一致。"), Index));
			}
		}

		if (Definition.Parameters.Num() != Native.Parameters.Num())
		{
			AddNativeIssue(
				TEXT("Parameters"),
				FString::Printf(
					TEXT("参数数量与原生描述符不一致（定义 %d，原生 %d）。"),
					Definition.Parameters.Num(),
					Native.Parameters.Num()
				)
			);
		}
		for (const FCirrovaDefinitionParameterSchema& Parameter : Definition.Parameters)
		{
			const FCirrovaParameterSchema* NativeParameter = Native.Parameters.FindByPredicate(
				[&Parameter](const FCirrovaParameterSchema& Schema) { return Schema.Name == Parameter.Name; }
			);
			const FString Field = FString::Printf(TEXT("Parameters.%s"), *Parameter.Name.ToString());
			if (!NativeParameter)
			{
				AddNativeIssue(
					Field,
					FString::Printf(TEXT("定义参数 %s 不存在于原生描述符。"), *Parameter.Name.ToString())
				);
				continue;
			}
			if (Parameter.Type != ECirrovaParameterValueType::Float)
			{
				AddNativeIssue(
					Field + TEXT(".Type"),
					FString::Printf(TEXT("定义参数 %s 必须为 Float 以匹配原生执行器。"), *Parameter.Name.ToString())
				);
				continue;
			}
			if (Parameter.DefaultValue.Type != ECirrovaParameterValueType::Float
				|| Parameter.MinValue.Type != ECirrovaParameterValueType::Float
				|| Parameter.MaxValue.Type != ECirrovaParameterValueType::Float)
			{
				AddNativeIssue(
					Field,
					FString::Printf(TEXT("定义参数 %s 的默认值/最小值/最大值类型必须为 Float。"), *Parameter.Name.ToString())
				);
				continue;
			}
			const float DefaultValue = Parameter.DefaultValue.GetNumeric(0.0f);
			const float MinValue = Parameter.MinValue.GetNumeric(0.0f);
			const float MaxValue = Parameter.MaxValue.GetNumeric(0.0f);
			if (!FMath::IsFinite(DefaultValue) || !FMath::IsFinite(MinValue) || !FMath::IsFinite(MaxValue))
			{
				AddNativeIssue(
					Field,
					FString::Printf(TEXT("定义参数 %s 的默认值或范围必须为有限数。"), *Parameter.Name.ToString())
				);
				continue;
			}
			if (MinValue < NativeParameter->MinValue)
			{
				AddNativeIssue(
					Field + TEXT(".MinValue"),
					FString::Printf(
						TEXT("定义参数 %s 的最小值 %g 小于原生最小值 %g。"),
						*Parameter.Name.ToString(),
						MinValue,
						NativeParameter->MinValue
					)
				);
			}
			if (MaxValue > NativeParameter->MaxValue)
			{
				AddNativeIssue(
					Field + TEXT(".MaxValue"),
					FString::Printf(
						TEXT("定义参数 %s 的最大值 %g 大于原生最大值 %g。"),
						*Parameter.Name.ToString(),
						MaxValue,
						NativeParameter->MaxValue
					)
				);
			}
			const bool bBelowNativeMin = NativeParameter->bExclusiveMin
				? DefaultValue <= NativeParameter->MinValue
				: DefaultValue < NativeParameter->MinValue;
			const bool bAboveNativeMax = NativeParameter->bExclusiveMax
				? DefaultValue >= NativeParameter->MaxValue
				: DefaultValue > NativeParameter->MaxValue;
			if (bBelowNativeMin || bAboveNativeMax)
			{
				AddNativeIssue(
					Field + TEXT(".DefaultValue"),
					FString::Printf(
						TEXT("定义参数 %s 的默认值 %g 超出原生范围 [%g, %g]。"),
						*Parameter.Name.ToString(),
						DefaultValue,
						NativeParameter->MinValue,
						NativeParameter->MaxValue
					)
				);
			}
		}
		for (const FCirrovaParameterSchema& NativeParameter : Native.Parameters)
		{
			const bool bDefined = Definition.Parameters.ContainsByPredicate(
				[&NativeParameter](const FCirrovaDefinitionParameterSchema& Schema)
				{
					return Schema.Name == NativeParameter.Name;
				}
			);
			if (!bDefined)
			{
				AddNativeIssue(
					TEXT("Parameters"),
					FString::Printf(TEXT("定义缺少原生参数 %s。"), *NativeParameter.Name.ToString())
				);
			}
		}
	}
}

namespace CirrovaModuleDefinitionValidation
{
	void ValidateDefinition(
		const UCirrovaModuleDefinition& Definition,
		const FCirrovaModuleRegistry& Registry,
		TArray<FCirrovaModuleDefinitionIssue>& OutIssues
	)
	{
		OutIssues.Reset();

		const FString TypeName = Definition.TypeId.ToString();
		if (!IsValidName(Definition.TypeId))
		{
			if (Definition.TypeId.IsNone() || TypeName.IsEmpty() || TypeName.Equals(TEXT("None"), ESearchCase::IgnoreCase))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.DefinitionTypeIdEmpty"),
					TEXT("TypeId"),
					TEXT("模块定义的 TypeId 不能为空。")
				);
			}
			else
			{
				AddIssue(
					OutIssues,
					TEXT("Module.DefinitionTypeIdInvalid"),
					TEXT("TypeId"),
					FString::Printf(
						TEXT("模块定义 TypeId %s 非法：须非空、不超过 128 字符、不含控制字符且至少含一个非空白字符。"),
						*TypeName
					)
				);
			}
		}
		if (!IsValidExecutionClass(Definition.ExecutionClass))
		{
			AddIssue(
				OutIssues,
				TEXT("Module.ExecutionClassInvalid"),
				TEXT("ExecutionClass"),
				TEXT("模块定义的执行类别无效。")
			);
		}
		if (Definition.GraphTypeId == 0)
		{
			AddIssue(
				OutIssues,
				TEXT("Module.GraphTypeIdInvalid"),
				TEXT("GraphTypeId"),
				TEXT("模块定义的 GraphTypeId 不能为 0。")
			);
		}

		const bool bHasExecutor = !Definition.ExecutorId.IsNone();
		const bool bCreatesTopologyNode = Definition.TopologyBinding.bCreatesTopologyNode;
		if (bHasExecutor)
		{
			if (!Registry.HasExecutor(Definition.ExecutorId))
			{
				AddIssue(
					OutIssues,
					TEXT("Module.ExecutorMissing"),
					TEXT("ExecutorId"),
					FString::Printf(TEXT("模块定义声明的执行器 %s 未注册。"), *Definition.ExecutorId.ToString())
				);
			}
			FCirrovaModuleTypeDescriptor Native;
			if (Registry.GetNativeDescriptor(Definition.ExecutorId, Native))
			{
				ValidateNativeCompatibility(Definition, Native, OutIssues);
			}
		}
		else if (bCreatesTopologyNode)
		{
			if (!Definition.Modes.IsEmpty())
			{
				AddIssue(
					OutIssues,
					TEXT("Module.TopologyModesUnsupported"),
					TEXT("Modes"),
					TEXT("拓扑模块不允许声明执行模式。")
				);
			}
			if (!Definition.Outputs.IsEmpty())
			{
				AddIssue(
					OutIssues,
					TEXT("Module.GtOnlyOutputsUnsupported"),
					TEXT("Outputs"),
					TEXT("无物理执行器的模块不允许声明输出。")
				);
			}
		}
		else
		{
			if (!Definition.Ports.IsEmpty())
			{
				AddIssue(
					OutIssues,
					TEXT("Module.GtOnlyPortsUnsupported"),
					TEXT("Ports"),
					TEXT("无物理执行器的模块不允许声明端口。")
				);
			}
			if (!Definition.Modes.IsEmpty())
			{
				AddIssue(
					OutIssues,
					TEXT("Module.GtOnlyPortsUnsupported"),
					TEXT("Modes"),
					TEXT("无物理执行器的模块不允许声明执行模式。")
				);
			}
			if (!Definition.Outputs.IsEmpty())
			{
				AddIssue(
					OutIssues,
					TEXT("Module.GtOnlyOutputsUnsupported"),
					TEXT("Outputs"),
					TEXT("无物理执行器的模块不允许声明输出。")
				);
			}
		}

		ValidatePorts(Definition, OutIssues);
		ValidateModes(Definition, OutIssues);
		ValidateParameterList(Definition.Parameters, OutIssues);
		ValidateOutputs(Definition, OutIssues);
		ValidateBehaviors(Definition, OutIssues);
		ValidatePresentationRules(Definition, OutIssues);
		ValidateRoleSlots(Definition, OutIssues);
		ValidateTopologyBinding(Definition, OutIssues);

		if (!bHasExecutor
			&& Definition.DefaultBehaviors.IsEmpty()
			&& Definition.DefaultPresentationRules.IsEmpty()
			&& Definition.Parameters.IsEmpty())
		{
			AddIssue(
				OutIssues,
				TEXT("Module.EmptyDefinition"),
				TEXT("Definition"),
				TEXT("模块定义没有物理执行器、玩法行为、表现规则或参数。"),
				false
			);
		}
	}

	bool ValidateParameterValues(
		const FCirrovaDefinitionParameterSchema& Schema,
		const FCirrovaParameterValue& Value,
		FString& OutError
	)
	{
		return ValidateValueAgainstSchema(Schema, Value, OutError);
	}

	bool ValidateParameterOverrides(
		const TArray<FCirrovaDefinitionParameterSchema>& Schemas,
		const TMap<FName, FCirrovaParameterValue>& Values,
		FString& OutError
	)
	{
		for (const FCirrovaDefinitionParameterSchema& Schema : Schemas)
		{
			if (const FCirrovaParameterValue* Value = Values.Find(Schema.Name))
			{
				if (!ValidateParameterValues(Schema, *Value, OutError))
				{
					return false;
				}
			}
		}
		for (const TPair<FName, FCirrovaParameterValue>& Pair : Values)
		{
			const bool bKnown = Schemas.ContainsByPredicate(
				[&Pair](const FCirrovaDefinitionParameterSchema& Schema)
				{
					return Schema.Name == Pair.Key;
				}
			);
			if (!bKnown)
			{
				OutError = FString::Printf(TEXT("模块不支持参数 %s。"), *Pair.Key.ToString());
				return false;
			}
		}
		OutError.Reset();
		return true;
	}

	bool BuildTypeDescriptor(
		const UCirrovaModuleDefinition& Definition,
		FCirrovaModuleTypeDescriptor& OutDescriptor,
		FString& OutError
	)
	{
		OutError.Reset();
		OutDescriptor = FCirrovaModuleTypeDescriptor();

		if (!IsValidExecutionClass(Definition.ExecutionClass))
		{
			OutError = TEXT("模块定义的执行类别无效。");
			return false;
		}
		FCirrovaModuleTypeDescriptor Descriptor;
		Descriptor.TypeId = Definition.TypeId;
		Descriptor.GraphTypeId = Definition.GraphTypeId;
		Descriptor.ExecutionClass = CirrovaModuleDefinitionConvert::ToCoreExecutionClass(Definition.ExecutionClass);

		for (int32 Index = 0; Index < Definition.Ports.Num(); ++Index)
		{
			const FCirrovaModulePortDefinition& Port = Definition.Ports[Index];
			if (!IsValidPortDomain(Port.Domain) || !IsValidPortDirection(Port.Direction))
			{
				OutError = FString::Printf(TEXT("端口 %d 的物理域或方向无效。"), Index);
				return false;
			}
			FCirrovaPortSchema Converted;
			Converted.Name = Port.Name;
			Converted.Domain = CirrovaModuleDefinitionConvert::ToCorePortDomain(Port.Domain);
			Converted.Direction = CirrovaModuleDefinitionConvert::ToCorePortDirection(Port.Direction);
			Converted.MaxConnections = Port.MaxConnections;
			Descriptor.Ports.Add(Converted);
		}

		for (const FCirrovaModuleModeDefinition& Mode : Definition.Modes)
		{
			FCirrovaModeSchema Converted;
			Converted.ModeId = Mode.ModeId;
			Converted.Priority = Mode.Priority;
			Converted.ClassMask = Mode.ClassMask;
			Converted.RequiredCapabilities = Mode.RequiredCapabilities;
			Converted.RequiredPorts = Mode.RequiredPorts;
			Converted.ForbiddenPorts = Mode.ForbiddenPorts;
			Descriptor.Modes.Add(MoveTemp(Converted));
		}

		for (const FCirrovaDefinitionParameterSchema& Schema : Definition.Parameters)
		{
			if (Schema.Type != ECirrovaParameterValueType::Float)
			{
				// 原生描述符仅支持 Float schema；非 Float 参数由目录的参数校验器处理。
				continue;
			}
			FCirrovaParameterSchema Converted;
			Converted.Name = Schema.Name;
			Converted.Type = ECirrovaParameterType::Float;
			Converted.DefaultValue = Schema.DefaultValue.GetNumeric(0.0f);
			Converted.MinValue = Schema.MinValue.GetNumeric(0.0f);
			Converted.MaxValue = Schema.MaxValue.GetNumeric(0.0f);
			Converted.bExclusiveMin = Schema.bExclusiveMin;
			Converted.bExclusiveMax = Schema.bExclusiveMax;
			Converted.Unit = Schema.Unit;
			Converted.Description = Schema.Description.ToString();
			Descriptor.Parameters.Add(MoveTemp(Converted));
		}

		for (int32 Index = 0; Index < Definition.Outputs.Num(); ++Index)
		{
			const FCirrovaModuleOutputDeclaration& Output = Definition.Outputs[Index];
			if (!IsValidSamplePhase(Output.Phase) || !IsValidOutputUnit(Output.Unit))
			{
				OutError = FString::Printf(TEXT("输出 %d 的采样阶段或单位无效。"), Index);
				return false;
			}
			FCirrovaModuleOutputSchema Converted;
			Converted.Key = Output.Key;
			Converted.Phase = CirrovaModuleDefinitionConvert::ToCoreSamplePhase(Output.Phase);
			Converted.Unit = CirrovaModuleDefinitionConvert::ToCoreOutputUnit(Output.Unit);
			Converted.bContinuous = Output.bContinuous;
			Converted.bRequiresConnection = Output.bRequiresConnection;
			Converted.Semantics = Output.Semantics;
			Descriptor.Outputs.Add(MoveTemp(Converted));
		}

		OutDescriptor = MoveTemp(Descriptor);
		OutError.Reset();
		return true;
	}
}
