#include "CirrovaDefinitionCompiler.h"

#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinitionValidation.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaRoleContract.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleSocket.h"
#include "Components/SceneComponent.h"
#include "GameFramework/Actor.h"

namespace
{
	/** 浮点诊断文本。 */
	FString DescribeFloat(const double Value)
	{
		return FString::Printf(TEXT("%.6g"), Value);
	}

	/** 向量诊断文本。 */
	FString DescribeVector(const FVector& Value)
	{
		return FString::Printf(
			TEXT("(X=%.6g, Y=%.6g, Z=%.6g)"),
			Value.X,
			Value.Y,
			Value.Z
		);
	}

	/** 变换诊断文本。 */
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
		return FMath::IsFinite(Value.X)
			&& FMath::IsFinite(Value.Y)
			&& FMath::IsFinite(Value.Z);
	}

	bool IsFiniteRotator(const FRotator& Value)
	{
		return FMath::IsFinite(Value.Pitch)
			&& FMath::IsFinite(Value.Yaw)
			&& FMath::IsFinite(Value.Roll);
	}

	bool DefIsFiniteQuat(const FQuat& Value)
	{
		return FMath::IsFinite(Value.X)
			&& FMath::IsFinite(Value.Y)
			&& FMath::IsFinite(Value.Z)
			&& FMath::IsFinite(Value.W);
	}

	bool IsFiniteTransform(const FTransform& Value)
	{
		return DefIsFiniteVector(Value.GetLocation())
			&& DefIsFiniteQuat(Value.GetRotation())
			&& DefIsFiniteVector(Value.GetScale3D());
	}

	/** 生成数组索引字段名：Prefix[Index].Field 或 Prefix[Index]。 */
	FName MakeIndexedFieldName(
		const TCHAR* Prefix,
		const int32 Index,
		const TCHAR* Field = nullptr
	)
	{
		if (Field && Field[0] != TCHAR('\0'))
		{
			return FName(*FString::Printf(TEXT("%s[%d].%s"), Prefix, Index, Field));
		}
		return FName(*FString::Printf(TEXT("%s[%d]"), Prefix, Index));
	}

	/** 角色类型诊断描述。 */
	FString DescribeRoleType(const ECirrovaRoleType Type)
	{
		const FName TypeName = CirrovaRoleContract::GetRoleTypeName(Type);
		return FString::Printf(
			TEXT("%s (%u)"),
			*TypeName.ToString(),
			static_cast<uint32>(static_cast<uint8>(Type))
		);
	}

	/** 提供者种类诊断描述。 */
	FString DescribeProviderKind(const ECirrovaRoleProviderKind Kind)
	{
		const FName KindName = CirrovaRoleContract::GetProviderKindName(Kind);
		return FString::Printf(
			TEXT("%s (%u)"),
			*KindName.ToString(),
			static_cast<uint32>(static_cast<uint8>(Kind))
		);
	}

	/** 支持的角色类型列表文本。 */
	FString DescribeSupportedRoleTypes()
	{
		TArray<FString> Names;
		for (const FCirrovaRoleTypeDescriptor& Descriptor : CirrovaRoleContract::GetRoleTypeDescriptors())
		{
			if (!Descriptor.TypeName.IsNone())
			{
				Names.Add(Descriptor.TypeName.ToString());
			}
		}
		return Names.IsEmpty()
			? FString(TEXT("Wheel/Shaft/Signal/Module/Chassis/Engine"))
			: FString::Join(Names, TEXT("/"));
	}

	/** 角色类型允许的提供者种类列表文本。 */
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
		return Names.IsEmpty()
			? FString(TEXT("Wheel/Module"))
			: FString::Join(Names, TEXT("/"));
	}

	bool CompilerIsSupportedProviderKind(const ECirrovaRoleProviderKind Kind)
	{
		return Kind == ECirrovaRoleProviderKind::Wheel
			|| Kind == ECirrovaRoleProviderKind::Module;
	}

	/** 输入契约名称规则：非空、长度受限、非 None、无控制字符且至少含一个可见字符。 */
	bool IsValidInputContractName(const FString& Text)
	{
		if (Text.IsEmpty() || Text.Len() > 128
			|| Text.Equals(TEXT("None"), ESearchCase::IgnoreCase))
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

	bool CompilerIsValidInputContractValueType(const ECirrovaInputContractValueType Type)
	{
		return static_cast<uint8>(Type)
			<= static_cast<uint8>(ECirrovaInputContractValueType::Vector3D);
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

	/** 安装来源种类诊断描述。 */
	FString DescribeMountSourceKind(const ECirrovaRoleMountSourceKind Kind)
	{
		switch (Kind)
		{
		case ECirrovaRoleMountSourceKind::ExplicitLocal: return TEXT("ExplicitLocal");
		case ECirrovaRoleMountSourceKind::Socket: return TEXT("Socket");
		case ECirrovaRoleMountSourceKind::Component: return TEXT("Component");
		default:
			return FString::Printf(
				TEXT("Unknown(%u)"),
				static_cast<uint32>(static_cast<uint8>(Kind))
			);
		}
	}

	/** 安装空间诊断描述。 */
	FString DescribeMountSpace(const ECirrovaRoleMountSpace Space)
	{
		switch (Space)
		{
		case ECirrovaRoleMountSpace::ChassisLocal: return TEXT("ChassisLocal");
		case ECirrovaRoleMountSpace::World: return TEXT("World");
		default:
			return FString::Printf(
				TEXT("Unknown(%u)"),
				static_cast<uint32>(static_cast<uint8>(Space))
			);
		}
	}

	/** 追加一条定义诊断；默认严重度为 Error。 */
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

	/** 仅在相同错误码与字段尚未存在时追加诊断，避免静态与实例解析阶段重复上报。 */
	void AddModuleDiagnosticOnce(
		TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics,
		const UCirrovaVehicleDefinition* Definition,
		const TCHAR* Code,
		const FName FieldName,
		const FString& Expected,
		const FString& Actual,
		const FString& SuggestedAction,
		const FString& Message
	)
	{
		const FName CodeName(Code);
		for (const FCirrovaDefinitionDiagnostic& Existing : OutDiagnostics)
		{
			if (Existing.Code == CodeName && Existing.FieldName == FieldName)
			{
				return;
			}
		}
		AddDiagnostic(
			OutDiagnostics,
			Definition,
			Code,
			FieldName,
			Expected,
			Actual,
			SuggestedAction,
			Message
		);
	}

	/** 确定性 FNV-1a 64 位内容哈希器：只混入稳定有效数据，不混入指针与无序容器迭代。 */
	struct FDefinitionHasher
	{
		uint64 State = 14695981039346656037ull;

		void MixByte(const uint8 Value)
		{
			State ^= static_cast<uint64>(Value);
			State *= 1099511628211ull;
		}

		void MixUInt32(const uint32 Value)
		{
			uint32 Remaining = Value;
			for (int32 Index = 0; Index < 4; ++Index)
			{
				MixByte(static_cast<uint8>(Remaining & 0xFFu));
				Remaining >>= 8;
			}
		}

		void MixUInt64(const uint64 Value)
		{
			uint64 Remaining = Value;
			for (int32 Index = 0; Index < 8; ++Index)
			{
				MixByte(static_cast<uint8>(Remaining & 0xFFull));
				Remaining >>= 8;
			}
		}

		void MixInt32(const int32 Value) { MixUInt32(static_cast<uint32>(Value)); }
		void MixInt64(const int64 Value) { MixUInt64(static_cast<uint64>(Value)); }
		void MixBool(const bool bValue) { MixByte(bValue ? 1 : 0); }

		void MixFloat(const float Value)
		{
			uint32 Bits = 0;
			FMemory::Memcpy(&Bits, &Value, sizeof(Bits));
			MixUInt32(Bits);
		}

		void MixDouble(const double Value)
		{
			uint64 Bits = 0;
			FMemory::Memcpy(&Bits, &Value, sizeof(Bits));
			MixUInt64(Bits);
		}

		void MixString(const FString& Text)
		{
			MixInt32(Text.Len());
			for (int32 Index = 0; Index < Text.Len(); ++Index)
			{
				MixUInt32(static_cast<uint32>(Text[Index]));
			}
		}

		void MixName(const FName& Name) { MixString(Name.ToString()); }

		/** 混入类型化参数值：类型标签与当前类型对应字段。 */
		void MixParameterValue(const FCirrovaParameterValue& Value)
		{
			MixByte(static_cast<uint8>(Value.Type));
			switch (Value.Type)
			{
			case ECirrovaParameterValueType::Bool:
				MixBool(Value.BoolValue);
				break;
			case ECirrovaParameterValueType::Int32:
				MixInt32(Value.IntValue);
				break;
			case ECirrovaParameterValueType::Float:
				MixFloat(Value.FloatValue);
				break;
			case ECirrovaParameterValueType::Enum:
				MixName(Value.EnumValue);
				break;
			case ECirrovaParameterValueType::Vector:
				MixVector(Value.VectorValue);
				break;
			case ECirrovaParameterValueType::Curve:
				MixInt32(Value.CurvePoints.Num());
				for (const FVector2D& Point : Value.CurvePoints)
				{
					MixDouble(Point.X);
					MixDouble(Point.Y);
				}
				break;
			default:
				break;
			}
		}

		/** 按键名排序混入参数表，保证签名与容器迭代顺序无关。 */
		void MixParameterMap(const TMap<FName, FCirrovaParameterValue>& Parameters)
		{
			TArray<FName> ParameterNames;
			Parameters.GenerateKeyArray(ParameterNames);
			ParameterNames.Sort([](const FName& A, const FName& B)
			{
				return A.ToString() < B.ToString();
			});
			MixInt32(ParameterNames.Num());
			for (const FName& Name : ParameterNames)
			{
				MixName(Name);
				if (const FCirrovaParameterValue* Value = Parameters.Find(Name))
				{
					MixBool(true);
					MixParameterValue(*Value);
				}
				else
				{
					MixBool(false);
				}
			}
		}

		void MixModuleDefinitionRef(const FCirrovaModuleDefinitionRef& Ref)
		{
			MixString(Ref.AssetPath.ToString());
			MixString(Ref.ClassPath.ToString());
		}

		void MixBehaviorOverride(const FCirrovaModuleBehaviorOverride& Override)
		{
			MixName(Override.BehaviorId);
			MixBool(Override.bRemoved);
			MixString(Override.ReplacementClassPath.ToString());
			MixString(Override.ConfigJson);
			MixInt32(Override.OrderDelta);
			MixBool(Override.bOverrideEnabled);
			MixBool(Override.bEnabledOverride);
			MixBool(Override.bAddIfMissing);
		}

		void MixPresentationOverride(const FCirrovaPresentationRuleOverride& Override)
		{
			MixName(Override.RuleId);
			MixBool(Override.bRemoved);
			MixBool(Override.bOverrideEnabled);
			MixBool(Override.bEnabledOverride);
			MixBool(Override.bOverrideSourceKey);
			MixName(Override.SourceKeyOverride);
			MixBool(Override.bOverrideSemantic);
			MixByte(static_cast<uint8>(Override.SemanticOverride));
			MixBool(Override.bOverrideScale);
			MixFloat(Override.Scale);
			MixBool(Override.bOverrideOffset);
			MixFloat(Override.Offset);
			MixBool(Override.bAddIfMissing);
		}

		void MixInputContractEntry(const FCirrovaInputContractEntry& Entry)
		{
			MixName(Entry.Name);
			MixByte(static_cast<uint8>(Entry.Type));
			MixFloat(Entry.MinValue);
			MixFloat(Entry.MaxValue);
			MixFloat(Entry.DefaultScalar);
			MixVector(Entry.DefaultVector);
			MixString(Entry.Unit);
			MixString(Entry.Semantics.ToString());
			MixBool(Entry.bOneShot);
			MixBool(Entry.bContinuous);
			MixString(Entry.Description.ToString());
		}

		void MixVector(const FVector& Value)
		{
			MixDouble(Value.X);
			MixDouble(Value.Y);
			MixDouble(Value.Z);
		}

		void MixQuat(const FQuat& Value)
		{
			MixDouble(Value.X);
			MixDouble(Value.Y);
			MixDouble(Value.Z);
			MixDouble(Value.W);
		}

		void MixTransform(const FTransform& Value)
		{
			MixVector(Value.GetLocation());
			MixQuat(Value.GetRotation());
			MixVector(Value.GetScale3D());
		}

		void MixFrictionCurve(const TArray<FCirrovaFrictionCurvePoint>& Curve)
		{
			MixInt32(Curve.Num());
			for (const FCirrovaFrictionCurvePoint& Point : Curve)
			{
				MixFloat(Point.X);
				MixFloat(Point.Y);
			}
		}

		void MixTire(const FCirrovaWheelTireConfig& Tire)
		{
			MixFloat(Tire.FrictionMultiplier);
			MixFloat(Tire.LateralFrictionScale);
			MixFloat(Tire.StaticFrictionScale);
			MixFloat(Tire.LateralStiffnessOverride);
			MixInt32(Tire.LateralSlipGraph.Num());
			for (const FCirrovaTireSlipPoint& Point : Tire.LateralSlipGraph)
			{
				MixFloat(Point.AngleDeg);
				MixFloat(Point.ForceN);
			}
			MixFloat(Tire.LateralSlipGraphMultiplier);
			MixFloat(Tire.SlipAngleLimitDeg);
			MixFloat(Tire.SlipModifier);
			MixFloat(Tire.MaxRotationVelocityRadPerSec);
			MixFloat(Tire.WheelInertiaOverride);
			MixFrictionCurve(Tire.LongitudinalFrictionCurve);
			MixFrictionCurve(Tire.LateralFrictionCurve);
		}

		void MixSlot(const FCirrovaWheelSlotConfig& Slot)
		{
			MixBool(Slot.bReverseDirection);
			MixVector(Slot.ForceOffsetCm);
			MixFloat(Slot.MaxBrakeTorque);
			MixByte(static_cast<uint8>(Slot.bHandbrakeEnabled));
			MixFloat(Slot.HandbrakeTorque);
			MixByte(static_cast<uint8>(Slot.bAutoHandbrakeEnabled));
			MixFloat(Slot.AutoHandbrakeTorque);
			MixByte(static_cast<uint8>(Slot.bABSEnabled));
			MixByte(static_cast<uint8>(Slot.bTCSEnabled));
			MixByte(static_cast<uint8>(Slot.bSteeringTypeInherit));
			MixByte(static_cast<uint8>(Slot.SteeringType));
			MixFloat(Slot.SteeringMaxAngleDeg);
			MixFloat(Slot.SteeringRiseRateDegPerS);
			MixFloat(Slot.SteeringFallRateDegPerS);
			MixFloat(Slot.SteeringAngleRatio);
			MixFloat(Slot.SelfAligningTorqueGainDegPerNs);
			MixFloat(Slot.SteeringWheelBaseCm);
			MixFloat(Slot.SteeringTrackWidthCm);
			MixFloat(Slot.SteeringInitialAngleDeg);
			MixBool(Slot.bOverrideWheelBasis);
			MixVector(Slot.WheelUpLocal);
			MixVector(Slot.WheelForwardLocal);
			MixVector(Slot.SteeringAxisLocal);
			MixByte(static_cast<uint8>(Slot.bProbeModeInherit));
			MixByte(static_cast<uint8>(Slot.ProbeModeOverride));
			MixFloat(Slot.MaxSlopeAngleOverrideDeg);
			MixInt32(Slot.ProbeIntervalOverride);
			MixByte(static_cast<uint8>(Slot.SuspensionForcePointMode));
			MixVector(Slot.SuspensionForcePointLocalCm);
		}

		void MixWheelConfig(const FCirrovaWheelConfig& Config)
		{
			MixVector(Config.MountLocation);
			MixFloat(Config.Radius);
			MixFloat(Config.WheelWidth);
			MixBool(Config.bSteerable);
			MixFloat(Config.SuspensionStiffness);
			MixFloat(Config.SuspensionDamping);
			MixFloat(Config.CompressionDamping);
			MixFloat(Config.ReboundDamping);
			MixFloat(Config.SuspensionPreload);
			MixFloat(Config.BumpStopStiffness);
			MixFloat(Config.BumpStopStart);
			MixInt32(Config.SuspensionCurve.Num());
			for (const FCirrovaSuspensionCurvePoint& Point : Config.SuspensionCurve)
			{
				MixFloat(Point.Compression);
				MixFloat(Point.StiffnessScale);
			}
			MixFloat(Config.SuspensionRestLength);
			MixFloat(Config.SuspensionMinLength);
			MixFloat(Config.SuspensionMaxLength);
			MixInt32(Config.StableId);
			MixInt32(Config.AxleIndex);
			MixTire(Config.Tire);
			MixSlot(Config.Slot);
			MixFloat(Config.SuspensionForceEffect);
			MixByte(static_cast<uint8>(Config.SpringMode));
			MixFloat(Config.SuspensionFrequencyHz);
			MixFloat(Config.SuspensionDampingRatio);
			MixFloat(Config.SuspensionStiffnessPerMass);
			MixFloat(Config.SuspensionDampingPerMass);
			MixBool(Config.bUseGeometryCompensation);
			MixFloat(Config.SuspensionPreloadLengthM);
			MixFloat(Config.WheelAngularDamping);
		}

		void MixAxle(const FCirrovaAxleConfig& Axle)
		{
			MixInt32(Axle.StableId);
			MixInt32(Axle.WheelIndices.Num());
			for (const int32 WheelIndex : Axle.WheelIndices)
			{
				MixInt32(WheelIndex);
			}
			MixBool(Axle.bDriven);
			MixBool(Axle.bUseDifferential);
			MixFloat(Axle.DifferentialMaxTorque);
			MixFloat(Axle.AxleInertia);
			MixFloat(Axle.TorqueWeight);
			MixByte(static_cast<uint8>(Axle.LsdMode));
			MixFloat(Axle.LimitedSlipRatio);
			MixFloat(Axle.LeftRightSplit);
		}

		void MixModuleGraph(
			const FCirrovaModuleGraphDocument& Graph,
			const TArray<FCirrovaModuleNodeOverride>& Overrides)
		{
			FString Json;
			FString Error;
			const CirrovaModuleGraph::FCirrovaModuleValidationResolver Resolver =
				FCirrovaModuleCatalog::Get().MakeValidationResolver(Overrides);
			if (Graph.ToJson(Json, Error, &Resolver))
			{
				MixByte(1);
				MixString(Json);
				return;
			}

			MixByte(0);
			MixInt64(Graph.AssemblyId);
			MixInt32(Graph.Sources.Num());
			for (const FCirrovaGraphSource& Source : Graph.Sources)
			{
				MixInt64(Source.StableId);
				MixName(Source.Channel);
			}
			MixInt32(Graph.Modules.Num());
			for (const FCirrovaGraphModule& Module : Graph.Modules)
			{
				MixInt64(Module.StableId);
				MixName(Module.TypeId);
				MixBool(Module.bEnabled);
				MixTransform(Module.LocalTransform);
				TArray<FName> ParameterNames;
				Module.Parameters.GenerateKeyArray(ParameterNames);
				ParameterNames.Sort([](const FName& A, const FName& B)
				{
					return A.ToString() < B.ToString();
				});
				MixInt32(ParameterNames.Num());
				for (const FName& Name : ParameterNames)
				{
					MixName(Name);
					if (const FCirrovaParameterValue* Value = Module.Parameters.Find(Name))
					{
						MixBool(true);
						MixParameterValue(*Value);
					}
					else
					{
						MixBool(false);
					}
				}
				MixInt32(Module.RoleBindings.Num());
				for (const FCirrovaModuleRoleBinding& Binding : Module.RoleBindings)
				{
					MixName(Binding.SlotName);
					MixName(Binding.RoleName);
				}
			}
			MixInt32(Graph.Edges.Num());
			for (const FCirrovaGraphEdge& Edge : Graph.Edges)
			{
				MixInt64(Edge.StableId);
				MixInt64(Edge.Source.NodeId);
				MixName(Edge.Source.Port);
				MixInt64(Edge.Target.NodeId);
				MixName(Edge.Target.Port);
			}
		}

	};

	/** 由有效候选构建数据计算确定性内容签名。 */
	uint64 ComputeContentSignature(const FCirrovaCompiledVehicleDefinition& Compiled)
	{
		FDefinitionHasher Hasher;
		Hasher.MixUInt64(0x436972726F766144ull);
		Hasher.MixInt32(Compiled.RoleDeclarations.Num());
		for (const FCirrovaRoleDeclaration& Declaration : Compiled.RoleDeclarations)
		{
			Hasher.MixName(Declaration.RoleName);
			Hasher.MixByte(static_cast<uint8>(Declaration.Type));
		}

		Hasher.MixInt32(Compiled.RoleProviderBindings.Num());
		for (const FCirrovaRoleProviderBinding& Binding : Compiled.RoleProviderBindings)
		{
			Hasher.MixName(Binding.RoleName);
			Hasher.MixByte(static_cast<uint8>(Binding.ProviderKind));
			Hasher.MixInt64(Binding.StableId);
		}

		TArray<FName> PoseNames;
		Compiled.ResolvedRoleMountPoses.GenerateKeyArray(PoseNames);
		PoseNames.Sort([](const FName& A, const FName& B)
		{
			return A.ToString() < B.ToString();
		});
		Hasher.MixInt32(PoseNames.Num());
		for (const FName& PoseName : PoseNames)
		{
			Hasher.MixName(PoseName);
			if (const FTransform* Pose = Compiled.ResolvedRoleMountPoses.Find(PoseName))
			{
				Hasher.MixBool(true);
				Hasher.MixTransform(*Pose);
			}
			else
			{
				Hasher.MixBool(false);
			}
		}

		Hasher.MixInt32(Compiled.WheelConfigs.Num());
		for (const FCirrovaWheelConfig& Config : Compiled.WheelConfigs)
		{
			Hasher.MixWheelConfig(Config);
		}

		Hasher.MixInt32(Compiled.Axles.Num());
		for (const FCirrovaAxleConfig& Axle : Compiled.Axles)
		{
			Hasher.MixAxle(Axle);
		}

		Hasher.MixByte(static_cast<uint8>(Compiled.DriveLayout));
		Hasher.MixInt32(Compiled.InputContract.Num());
		for (const FCirrovaInputContractEntry& Entry : Compiled.InputContract)
		{
			Hasher.MixInputContractEntry(Entry);
		}
		Hasher.MixInt32(Compiled.ModuleNodeOverrides.Num());
		for (const FCirrovaModuleNodeOverride& Override : Compiled.ModuleNodeOverrides)
		{
			Hasher.MixInt64(Override.ModuleStableId);
			Hasher.MixModuleDefinitionRef(Override.Definition);
			Hasher.MixInt32(Override.BehaviorOverrides.Num());
			for (const FCirrovaModuleBehaviorOverride& BehaviorOverride : Override.BehaviorOverrides)
			{
				Hasher.MixBehaviorOverride(BehaviorOverride);
			}
			Hasher.MixInt32(Override.PresentationOverrides.Num());
			for (const FCirrovaPresentationRuleOverride& PresentationOverride : Override.PresentationOverrides)
			{
				Hasher.MixPresentationOverride(PresentationOverride);
			}
		}
		Hasher.MixInt32(Compiled.ResolvedModules.Num());
		for (const FCirrovaResolvedModuleInstance& Instance : Compiled.ResolvedModules)
		{
			Hasher.MixInt64(Instance.StableId);
			Hasher.MixName(Instance.TypeId);
			Hasher.MixName(Instance.Definition.TypeId);
			Hasher.MixName(Instance.Definition.ExecutorId);
			Hasher.MixUInt64(Instance.Definition.GraphTypeId);
			Hasher.MixUInt64(Instance.Definition.ContentSignature);
			Hasher.MixParameterMap(Instance.EffectiveParameters);
			Hasher.MixInt32(Instance.BehaviorOverrides.Num());
			for (const FCirrovaModuleBehaviorOverride& BehaviorOverride : Instance.BehaviorOverrides)
			{
				Hasher.MixBehaviorOverride(BehaviorOverride);
			}
			Hasher.MixInt32(Instance.PresentationOverrides.Num());
			for (const FCirrovaPresentationRuleOverride& PresentationOverride : Instance.PresentationOverrides)
			{
				Hasher.MixPresentationOverride(PresentationOverride);
			}
		}
		Hasher.MixModuleGraph(Compiled.ModuleGraph, Compiled.ModuleNodeOverrides);
		return Hasher.State;
	}

	/** 把世界变换转换到底盘根局部空间，缩放归一为 1。 */
	bool ConvertWorldToChassisLocal(
		const FTransform& ChassisTransform,
		const FTransform& WorldTransform,
		FTransform& OutLocalTransform
	)
	{
		OutLocalTransform = FTransform::Identity;
		if (!IsFiniteTransform(WorldTransform)) { return false; }
		const FVector LocalLocation = ChassisTransform.InverseTransformPosition(
			WorldTransform.GetLocation()
		);
		const FQuat LocalRotation = ChassisTransform.GetRotation().Inverse()
			* WorldTransform.GetRotation();
		OutLocalTransform = FTransform(LocalRotation, LocalLocation, FVector::OneVector);
		if (!IsFiniteTransform(OutLocalTransform))
		{
			OutLocalTransform = FTransform::Identity;
			return false;
		}
		return true;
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

	/** 追加一条安装解析诊断。 */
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
			ProviderStableId
		);
	}

	/** 解析单个角色的安装绑定为底盘局部静止位姿。 */
	bool ResolveMountBinding(
		const FMountResolutionContext& Context,
		const FName RoleName,
		const int64 ProviderStableId,
		const FCirrovaRoleMountBinding& Binding,
		FTransform& OutLocalPose
	)
	{
		OutLocalPose = FTransform::Identity;
		if (!Context.VehicleComponent || !Context.Owner) { return false; }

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
					FString::Printf(
						TEXT("角色 %s 的显式安装位姿空间不是底盘局部。"),
						*RoleName.ToString()
					)
				);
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
					FString::Printf(
						TEXT("角色 %s 的显式安装位姿包含非有限分量。"),
						*RoleName.ToString()
					)
				);
				return false;
			}
			OutLocalPose = FTransform(
				Binding.LocalTransform.GetRotation(),
				Binding.LocalTransform.GetLocation(),
				FVector::OneVector
			);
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
					FString::Printf(
						TEXT("角色 %s 的 Socket 安装源缺少 Socket 名称。"),
						*RoleName.ToString()
					)
				);
				return false;
			}

			const USceneComponent* SourceComponent = Binding.SourceComponent.Get();
			if (SourceComponent)
			{
				if (SourceComponent->GetOwner() != Context.Owner)
				{
					const AActor* SourceOwner = SourceComponent->GetOwner();
					AddMountDiagnostic(
						Context,
						TEXT("Mount.WrongOwner"),
						RoleName,
						ProviderStableId,
						TEXT("MountPose.SourceComponent"),
						Context.Owner->GetName(),
						SourceOwner ? SourceOwner->GetName() : FString(TEXT("<null>")),
						TEXT("让来源组件与载具组件属于同一个 Actor，或改用 Owner 内的 Socket"),
						FString::Printf(
							TEXT("角色 %s 的 Socket 来源组件不属于载具 Owner。"),
							*RoleName.ToString()
						)
					);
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
						FString::Printf(
							TEXT("SourceComponent %s has no socket '%s'"),
							*SourceComponent->GetName(),
							*Binding.SocketName.ToString()
						),
						TEXT("在来源组件上创建同名 Socket 或修正 Socket 名称"),
						FString::Printf(
							TEXT("角色 %s 的来源组件上找不到指定 Socket。"),
							*RoleName.ToString()
						)
					);
					return false;
				}
				const FTransform WorldTransform = SourceComponent->GetSocketTransform(
					Binding.SocketName,
					RTS_World
				);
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
						FString::Printf(
							TEXT("角色 %s 的 Socket 世界位姿无法转换到底盘局部。"),
							*RoleName.ToString()
						)
					);
					return false;
				}
				return true;
			}

			TArray<int32> SocketIndices;
			for (int32 SocketIndex = 0; SocketIndex < Context.VehicleComponent->Sockets.Num(); ++SocketIndex)
			{
				const FCirrovaVehicleSocket& Socket = Context.VehicleComponent->Sockets[SocketIndex];
				if (Socket.SocketName == Binding.SocketName)
				{
					SocketIndices.Add(SocketIndex);
				}
			}
			if (SocketIndices.Num() > 1)
			{
				TArray<FString> CandidateTexts;
				for (const int32 SocketIndex : SocketIndices)
				{
					CandidateTexts.Add(FString::Printf(
						TEXT("Sockets[%d]=%s"),
						SocketIndex,
						*Binding.SocketName.ToString()
					));
				}
				AddMountDiagnostic(
					Context,
					TEXT("Mount.SocketAmbiguous"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.SocketName"),
					TEXT("unique socket candidate"),
					FString::Join(CandidateTexts, TEXT(", ")),
					TEXT("显式指定 SourceComponent 或移除重复插槽"),
					FString::Printf(
						TEXT("角色 %s 的 Socket 在组件 Sockets 中不唯一。"),
						*RoleName.ToString()
					)
				);
				return false;
			}
			if (SocketIndices.Num() == 1)
			{
				const FCirrovaVehicleSocket& Socket = Context.VehicleComponent->Sockets[SocketIndices[0]];
				if (!DefIsFiniteVector(Socket.RelativeLocation)
					|| !IsFiniteRotator(Socket.RelativeRotation))
				{
					AddMountDiagnostic(
						Context,
						TEXT("Mount.InvalidTransform"),
						RoleName,
						ProviderStableId,
						TEXT("MountPose.SocketName"),
						TEXT("finite socket relative location/rotation"),
						FString::Printf(
							TEXT("Location=%s Rotation=(Pitch=%.6g, Yaw=%.6g, Roll=%.6g)"),
							*DescribeVector(Socket.RelativeLocation),
							Socket.RelativeRotation.Pitch,
							Socket.RelativeRotation.Yaw,
							Socket.RelativeRotation.Roll
						),
						TEXT("把该插槽的相对位置与旋转改为有限值"),
						FString::Printf(
							TEXT("角色 %s 的显式插槽位姿包含非有限分量。"),
							*RoleName.ToString()
						)
					);
					return false;
				}
				OutLocalPose = FTransform(
					Socket.RelativeRotation.Quaternion(),
					Socket.RelativeLocation,
					FVector::OneVector
				);
				return true;
			}

			TArray<USceneComponent*> SceneComponents;
			Context.Owner->GetComponents(SceneComponents);
			TArray<USceneComponent*> Candidates;
			for (USceneComponent* Component : SceneComponents)
			{
				if (!Component) { continue; }
				if (Component->DoesSocketExist(Binding.SocketName))
				{
					Candidates.Add(Component);
				}
			}
			if (Candidates.Num() > 1)
			{
				TArray<FString> CandidateNames;
				for (const USceneComponent* Component : Candidates)
				{
					CandidateNames.Add(Component->GetName());
				}
				AddMountDiagnostic(
					Context,
					TEXT("Mount.SocketAmbiguous"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.SocketName"),
					TEXT("unique socket candidate"),
					FString::Join(CandidateNames, TEXT(", ")),
					TEXT("显式指定 SourceComponent 或移除重复插槽"),
					FString::Printf(
						TEXT("角色 %s 的 Socket 在 Owner 场景组件中不唯一。"),
						*RoleName.ToString()
					)
				);
				return false;
			}
			if (Candidates.Num() == 0)
			{
				AddMountDiagnostic(
					Context,
					TEXT("Mount.SocketMissing"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.SocketName"),
					Binding.SocketName.ToString(),
					FString::Printf(
						TEXT("no socket '%s' on component Sockets or owner scene components"),
						*Binding.SocketName.ToString()
					),
					TEXT("在组件 Sockets 或 Owner 场景组件上创建同名 Socket，或显式指定 SourceComponent"),
					FString::Printf(
						TEXT("角色 %s 找不到指定 Socket 候选。"),
						*RoleName.ToString()
					)
				);
				return false;
			}
			const FTransform WorldTransform = Candidates[0]->GetSocketTransform(
				Binding.SocketName,
				RTS_World
			);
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
					FString::Printf(
						TEXT("角色 %s 的 Socket 世界位姿无法转换到底盘局部。"),
						*RoleName.ToString()
					)
				);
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
					FString::Printf(
						TEXT("角色 %s 的组件安装源为空。"),
						*RoleName.ToString()
					)
				);
				return false;
			}
			if (SourceComponent->GetOwner() != Context.Owner)
			{
				const AActor* SourceOwner = SourceComponent->GetOwner();
				AddMountDiagnostic(
					Context,
					TEXT("Mount.WrongOwner"),
					RoleName,
					ProviderStableId,
					TEXT("MountPose.SourceComponent"),
					Context.Owner->GetName(),
					SourceOwner ? SourceOwner->GetName() : FString(TEXT("<null>")),
					TEXT("让来源组件与载具组件属于同一个 Actor"),
					FString::Printf(
						TEXT("角色 %s 的组件安装源不属于载具 Owner。"),
						*RoleName.ToString()
					)
				);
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
					FString::Printf(
						TEXT("角色 %s 的组件安装位姿无法转换到底盘局部。"),
						*RoleName.ToString()
					)
				);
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
				FString::Printf(
					TEXT("角色 %s 的安装来源种类不受支持。"),
					*RoleName.ToString()
				)
			);
			return false;
		}
	}

	/** 按稳定标识查找轮配置索引。 */
	int32 FindWheelConfigIndexByStableId(
		const TArray<FCirrovaWheelConfig>& WheelConfigs,
		const int64 StableId
	)
	{
		if (StableId < 0 || StableId > MAX_int32) { return INDEX_NONE; }
		const int32 TargetId = static_cast<int32>(StableId);
		for (int32 Index = 0; Index < WheelConfigs.Num(); ++Index)
		{
			const FCirrovaWheelConfig& Config = WheelConfigs[Index];
			if (Config.StableId < -1) { continue; }
			const int32 EffectiveId = Config.StableId >= 0 ? Config.StableId : Index;
			if (EffectiveId == TargetId) { return Index; }
		}
		return INDEX_NONE;
	}

	bool GetEffectiveModuleParameter(
		const FCirrovaResolvedModuleDefinition& Resolved,
		const TMap<FName, FCirrovaParameterValue>& Overrides,
		const FName Name,
		FCirrovaParameterValue& OutValue
	)
	{
		if (const FCirrovaParameterValue* Override = Overrides.Find(Name))
		{
			OutValue = *Override;
			return true;
		}
		for (const FCirrovaDefinitionParameterSchema& Schema : Resolved.Parameters)
		{
			if (Schema.Name == Name)
			{
				OutValue = Schema.DefaultValue;
				return true;
			}
		}
		return false;
	}

	float GetEffectiveFloatParameter(
		const FCirrovaResolvedModuleDefinition& Resolved,
		const TMap<FName, FCirrovaParameterValue>& Overrides,
		const FName Name,
		const float DefaultValue
	)
	{
		FCirrovaParameterValue Value;
		if (!GetEffectiveModuleParameter(Resolved, Overrides, Name, Value)) { return DefaultValue; }
		switch (Value.Type)
		{
		case ECirrovaParameterValueType::Bool:
			return Value.BoolValue ? 1.0f : 0.0f;
		case ECirrovaParameterValueType::Int32:
			return static_cast<float>(Value.IntValue);
		case ECirrovaParameterValueType::Float:
			return FMath::IsFinite(Value.FloatValue) ? Value.FloatValue : DefaultValue;
		default:
			return DefaultValue;
		}
	}

	bool GetEffectiveBoolParameter(
		const FCirrovaResolvedModuleDefinition& Resolved,
		const TMap<FName, FCirrovaParameterValue>& Overrides,
		const FName Name,
		const bool bDefaultValue
	)
	{
		FCirrovaParameterValue Value;
		if (!GetEffectiveModuleParameter(Resolved, Overrides, Name, Value)) { return bDefaultValue; }
		if (Value.Type == ECirrovaParameterValueType::Bool) { return Value.BoolValue; }
		return Value.GetNumeric(bDefaultValue ? 1.0f : 0.0f) > 0.5f;
	}

	bool IsWheelModuleDefinition(const FCirrovaResolvedModuleDefinition& Resolved)
	{
		return Resolved.TopologyBinding.bCreatesSpatialSubgraph
			|| Resolved.TypeId == FName(TEXT("Wheel"));
	}

	bool IsChassisModuleDefinition(const FCirrovaResolvedModuleDefinition& Resolved)
	{
		return Resolved.TypeId == FName(TEXT("Chassis"))
			|| Resolved.TopologyBinding.NodeKind == FName(TEXT("Chassis"));
	}

	bool IsAxleModuleDefinition(const FCirrovaResolvedModuleDefinition& Resolved)
	{
		const FName TypeId = Resolved.TypeId;
		const FName NodeKind = Resolved.TopologyBinding.NodeKind;
		return TypeId == FName(TEXT("Axle"))
			|| TypeId == FName(TEXT("Differential"))
			|| NodeKind == FName(TEXT("Differential"))
			|| (NodeKind == FName(TEXT("Axle")) && TypeId != FName(TEXT("Driveshaft")));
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

	void DeriveModuleTopology(
		const UCirrovaVehicleDefinition* Definition,
		const TArray<FCirrovaResolvedModuleInstance>& ResolvedModules,
		FCirrovaCompiledVehicleDefinition& OutCompiled,
		TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics,
		const bool bAddDiagnostics
	)
	{
		OutCompiled.RoleDeclarations.Reset();
		OutCompiled.RoleProviderBindings.Reset();
		OutCompiled.WheelConfigs.Reset();
		OutCompiled.Axles.Reset();
		OutCompiled.DriveLayout = ECirrovaDriveLayout::AWD;
		if (!Definition) { return; }

		const TArray<FCirrovaGraphModule>& Modules = Definition->ModuleGraph.Modules;
		TSet<FName> UsedRoleNames;
		for (int32 ModuleIndex = 0; ModuleIndex < Modules.Num(); ++ModuleIndex)
		{
			const FCirrovaGraphModule& Module = Modules[ModuleIndex];
			if (!Module.bEnabled || !ResolvedModules.IsValidIndex(ModuleIndex)) { continue; }
			const FCirrovaResolvedModuleDefinition& Resolved = ResolvedModules[ModuleIndex].Definition;
			if (Resolved.TypeId.IsNone()) { continue; }
			for (const auto& Slot : Resolved.RoleSlots)
			{
				if (Slot.SlotName.IsNone()) { continue; }
				FName RoleName = Slot.SlotName;
				const FCirrovaModuleRoleBinding* Binding = Module.RoleBindings.FindByPredicate(
					[&Slot](const FCirrovaModuleRoleBinding& Candidate)
					{
						return Candidate.SlotName == Slot.SlotName;
					});
				if (Binding && !Binding->RoleName.IsNone())
				{
					RoleName = Binding->RoleName;
				}
				else
				{
					RoleName = FName(*FString::Printf(
						TEXT("%s.%lld"),
						*Slot.SlotName.ToString(),
						Module.StableId));
				}
				if (RoleName.IsNone())
				{
					if (bAddDiagnostics)
					{
						AddDiagnostic(
							OutDiagnostics,
							Definition,
							TEXT("Definition.RoleNameInvalid"),
							MakeIndexedFieldName(TEXT("ModuleGraph.Modules"), ModuleIndex, TEXT("RoleBindings")),
							TEXT("non-None role name"),
							TEXT("None"),
							TEXT("为模块槽位填写有效角色名或留空使用默认角色名"),
							FString::Printf(TEXT("模块节点 %lld 的角色槽 %s 派生角色名为空。"), Module.StableId, *Slot.SlotName.ToString()),
							NAME_None,
							ECirrovaRoleProviderKind::Module,
							Module.StableId);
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
							FString::Printf(
								TEXT("模块节点 %lld 派生的角色名 %s 与其他角色重复。"),
								Module.StableId,
								*RoleName.ToString()),
							RoleName,
							ECirrovaRoleProviderKind::Module,
							Module.StableId);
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
						DescribeSupportedRoleTypes(),
						DescribeRoleType(Slot.RoleType),
						TEXT("修正模块定义的角色槽类型或升级模块定义"),
						FString::Printf(
							TEXT("模块节点 %lld 的角色槽 %s 使用了未注册的角色类型。"),
							Module.StableId,
							*Slot.SlotName.ToString()),
						RoleName,
						ECirrovaRoleProviderKind::Module,
						Module.StableId);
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
				ProviderBinding.StableId = Module.StableId;
				OutCompiled.RoleProviderBindings.Add(ProviderBinding);
			}
		}

		TMap<int64, int32> WheelIndexByModuleId;
		for (int32 ModuleIndex = 0; ModuleIndex < Modules.Num(); ++ModuleIndex)
		{
			const FCirrovaGraphModule& Module = Modules[ModuleIndex];
			if (!Module.bEnabled || !ResolvedModules.IsValidIndex(ModuleIndex)) { continue; }
			const FCirrovaResolvedModuleDefinition& Resolved = ResolvedModules[ModuleIndex].Definition;
			if (Resolved.TypeId.IsNone() || !IsWheelModuleDefinition(Resolved)) { continue; }
			FCirrovaWheelConfig Config;
			Config.StableId = static_cast<int32>(Module.StableId);
			Config.MountLocation = Module.LocalTransform.GetLocation();
			Config.Radius = GetEffectiveFloatParameter(
				Resolved, Module.Parameters, FName(TEXT("RadiusM")), 0.35f) * 100.0f;
			Config.SuspensionStiffness = GetEffectiveFloatParameter(
				Resolved, Module.Parameters, FName(TEXT("SuspensionStiffness")), Config.SuspensionStiffness);
			Config.SuspensionDamping = GetEffectiveFloatParameter(
				Resolved, Module.Parameters, FName(TEXT("SuspensionDamping")), Config.SuspensionDamping);
			Config.SuspensionRestLength = GetEffectiveFloatParameter(
				Resolved, Module.Parameters, FName(TEXT("SuspensionRestLength")), Config.SuspensionRestLength);
			Config.SuspensionMinLength = GetEffectiveFloatParameter(
				Resolved, Module.Parameters, FName(TEXT("SuspensionMinLength")), Config.SuspensionMinLength);
			Config.SuspensionMaxLength = GetEffectiveFloatParameter(
				Resolved, Module.Parameters, FName(TEXT("SuspensionMaxLength")), Config.SuspensionMaxLength);
			Config.bSteerable = GetEffectiveBoolParameter(
				Resolved, Module.Parameters, FName(TEXT("Steerable")), false);
			const float WheelInertia = GetEffectiveFloatParameter(
				Resolved, Module.Parameters, FName(TEXT("WheelInertia")), 0.0f);
			if (WheelInertia > 0.0f) { Config.Tire.WheelInertiaOverride = WheelInertia; }
			Config.Tire.MaxRotationVelocityRadPerSec = GetEffectiveFloatParameter(
				Resolved,
				Module.Parameters,
				FName(TEXT("MaxOmegaRadPerSec")),
				Config.Tire.MaxRotationVelocityRadPerSec);
			const float MaxBrakeTorque = GetEffectiveFloatParameter(
				Resolved, Module.Parameters, FName(TEXT("MaxBrakeTorque")), -1.0f);
			if (MaxBrakeTorque >= 0.0f) { Config.Slot.MaxBrakeTorque = MaxBrakeTorque; }
			WheelIndexByModuleId.Add(Module.StableId, OutCompiled.WheelConfigs.Num());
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

		TMap<int64, int32> ModuleIndexByStableId;
		for (int32 ModuleIndex = 0; ModuleIndex < Modules.Num(); ++ModuleIndex)
		{
			ModuleIndexByStableId.Add(Modules[ModuleIndex].StableId, ModuleIndex);
		}
		for (int32 ModuleIndex = 0; ModuleIndex < Modules.Num(); ++ModuleIndex)
		{
			const FCirrovaGraphModule& Module = Modules[ModuleIndex];
			if (!Module.bEnabled || !ResolvedModules.IsValidIndex(ModuleIndex)) { continue; }
			const FCirrovaResolvedModuleDefinition& Resolved = ResolvedModules[ModuleIndex].Definition;
			if (Resolved.TypeId.IsNone() || !IsAxleModuleDefinition(Resolved)) { continue; }
			FCirrovaAxleConfig Axle;
			Axle.StableId = static_cast<int32>(Module.StableId);
			for (const FCirrovaGraphEdge& Edge : Definition->ModuleGraph.Edges)
			{
				if (Edge.Source.NodeId != Module.StableId) { continue; }
				if (const int32* WheelIndex = WheelIndexByModuleId.Find(Edge.Target.NodeId))
				{
					Axle.WheelIndices.AddUnique(*WheelIndex);
				}
			}
			Axle.WheelIndices.Sort();
			bool bDriven = false;
			for (const FCirrovaGraphEdge& Edge : Definition->ModuleGraph.Edges)
			{
				if (Edge.Target.NodeId != Module.StableId) { continue; }
				if (Edge.Target.Port != FName(TEXT("In"))) { continue; }
				const int32* SourceIndex = ModuleIndexByStableId.Find(Edge.Source.NodeId);
				if (!SourceIndex || !ResolvedModules.IsValidIndex(*SourceIndex)) { continue; }
				const FCirrovaResolvedModuleDefinition& SourceResolved = ResolvedModules[*SourceIndex].Definition;
				if (SourceResolved.TypeId.IsNone()) { continue; }
				if (IsChassisModuleDefinition(SourceResolved)) { continue; }
				bDriven = true;
				break;
			}
			Axle.bDriven = bDriven;
			Axle.bUseDifferential = Resolved.TopologyBinding.NodeKind == FName(TEXT("Differential"));
			Axle.DifferentialMaxTorque = GetEffectiveFloatParameter(
				Resolved, Module.Parameters, FName(TEXT("DifferentialMaxTorque")), Axle.DifferentialMaxTorque);
			Axle.AxleInertia = GetEffectiveFloatParameter(
				Resolved, Module.Parameters, FName(TEXT("Inertia")), Axle.AxleInertia);
			Axle.TorqueWeight = GetEffectiveFloatParameter(
				Resolved, Module.Parameters, FName(TEXT("TorqueWeight")), Axle.TorqueWeight);
			Axle.LimitedSlipRatio = GetEffectiveFloatParameter(
				Resolved, Module.Parameters, FName(TEXT("LimitedSlipRatio")), Axle.LimitedSlipRatio);
			Axle.LeftRightSplit = GetEffectiveFloatParameter(
				Resolved, Module.Parameters, FName(TEXT("LeftRightSplit")), Axle.LeftRightSplit);
			const bool bSpeedRatioMode = GetEffectiveBoolParameter(
				Resolved, Module.Parameters, FName(TEXT("SpeedRatioMode")), false);
			Axle.LsdMode = bSpeedRatioMode ? ECirrovaLsdMode::SpeedRatioMap : ECirrovaLsdMode::FrictionCapacity;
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

	/** 解析模块图中每个节点的有效定义与有效参数；诊断与静态阶段去重。 */
	void ResolveCompiledModules(
		const UCirrovaVehicleDefinition* Definition,
		TArray<FCirrovaResolvedModuleInstance>& OutModules,
		TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics
	)
	{
		OutModules.Reset();
		if (!Definition) { return; }

		TMap<int64, const FCirrovaModuleNodeOverride*> OverrideByStableId;
		for (const FCirrovaModuleNodeOverride& Override : Definition->ModuleNodeOverrides)
		{
			if (Override.ModuleStableId > 0 && !OverrideByStableId.Contains(Override.ModuleStableId))
			{
				OverrideByStableId.Add(Override.ModuleStableId, &Override);
			}
		}

		for (int32 ModuleIndex = 0; ModuleIndex < Definition->ModuleGraph.Modules.Num(); ++ModuleIndex)
		{
			const FCirrovaGraphModule& Module = Definition->ModuleGraph.Modules[ModuleIndex];
			const FCirrovaModuleNodeOverride* NodeOverride =
				OverrideByStableId.FindRef(Module.StableId);
			FCirrovaModuleDefinitionRef Ref;
			if (NodeOverride)
			{
				Ref = NodeOverride->Definition;
			}

			FCirrovaResolvedModuleInstance Instance;
			Instance.StableId = Module.StableId;
			Instance.TypeId = Module.TypeId;
			if (NodeOverride)
			{
				Instance.BehaviorOverrides = NodeOverride->BehaviorOverrides;
				Instance.PresentationOverrides = NodeOverride->PresentationOverrides;
			}

			FCirrovaResolvedModuleDefinition Resolved;
			FString ResolveError;
			const FName TypeField = MakeIndexedFieldName(
				TEXT("ModuleGraph.Modules"),
				ModuleIndex,
				TEXT("TypeId")
			);
			if (FCirrovaModuleCatalog::Get().ResolveEffectiveDefinition(
				Ref,
				Module.TypeId,
				Resolved,
				&ResolveError))
			{
				Instance.Definition = Resolved;
				if (Resolved.TypeId != Module.TypeId)
				{
					AddModuleDiagnosticOnce(
						OutDiagnostics,
						Definition,
						TEXT("Definition.ModuleDefinitionTypeMismatch"),
						TypeField,
						Module.TypeId.ToString(),
						Resolved.TypeId.ToString(),
						TEXT("选择 TypeId 与模块节点一致的模块定义或修正节点类型"),
						FString::Printf(
							TEXT("模块节点 %lld 的类型 %s 与解析定义类型 %s 不一致。"),
							Module.StableId,
							*Module.TypeId.ToString(),
							*Resolved.TypeId.ToString()
						)
					);
				}

				for (const FCirrovaDefinitionParameterSchema& Schema : Resolved.Parameters)
				{
					FCirrovaParameterValue Effective = Schema.DefaultValue;
					if (const FCirrovaParameterValue* Override = Module.Parameters.Find(Schema.Name))
					{
						FString ValueError;
						if (CirrovaModuleDefinitionValidation::ValidateParameterValues(Schema, *Override, ValueError))
						{
							Effective = *Override;
						}
					}
					Instance.EffectiveParameters.Add(Schema.Name, Effective);
				}

				FString ParamError;
				if (!CirrovaModuleDefinitionValidation::ValidateParameterOverrides(
					Resolved.Parameters,
					Module.Parameters,
					ParamError))
				{
					AddModuleDiagnosticOnce(
						OutDiagnostics,
						Definition,
						TEXT("Definition.ModuleParameterOverrideInvalid"),
						MakeIndexedFieldName(
							TEXT("ModuleGraph.Modules"),
							ModuleIndex,
							TEXT("Parameters")
						),
						TEXT("valid parameter overrides"),
						ParamError,
						TEXT("修正模块节点参数名、类型或取值范围"),
						FString::Printf(
							TEXT("模块节点 %lld（类型 %s）的参数覆盖无效：%s"),
							Module.StableId,
							*Module.TypeId.ToString(),
							*ParamError
						)
					);
				}
			}
			else
			{
				const FString Reason = ResolveError.IsEmpty()
					? FString(TEXT("未找到定义"))
					: ResolveError;
				AddModuleDiagnosticOnce(
					OutDiagnostics,
					Definition,
					TEXT("Definition.ModuleDefinitionMissing"),
					TypeField,
					TEXT("resolvable module definition"),
					Reason,
					TEXT("在模块目录中注册该类型或为节点配置有效的模块定义引用"),
					FString::Printf(
						TEXT("模块节点 %lld（类型 %s）的定义解析失败：%s"),
						Module.StableId,
						*Module.TypeId.ToString(),
						*Reason
					)
				);
				Instance.EffectiveParameters = Module.Parameters;
			}
			OutModules.Add(MoveTemp(Instance));
		}
	}
}

bool FCirrovaCompiledVehicleDefinition::HasErrors() const
{
	return FCirrovaDefinitionCompiler::HasError(Diagnostics);
}

bool FCirrovaDefinitionCompiler::HasError(
	const TArray<FCirrovaDefinitionDiagnostic>& Diagnostics
)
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
			TEXT("载具定义为空，无法校验。")
		);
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
				OutDiagnostics,
				Definition,
				TEXT("Definition.InputContractInvalid"),
				NameField,
				TEXT("valid input name (non-empty, <= 128 chars, not None, no control characters)"),
				Entry.Name.ToString(),
				TEXT("为输入契约条目填写非空、合法且唯一的名称"),
				FString::Printf(TEXT("输入契约条目 %d 的名称无效。"), InputIndex)
			);
		}
		else if (SeenInputContractNames.Contains(Entry.Name))
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.InputContractDuplicate"),
				NameField,
				TEXT("unique input name"),
				Entry.Name.ToString(),
				TEXT("移除重复的输入契约条目或改用唯一名称"),
				FString::Printf(
					TEXT("输入契约条目 %d 的名称 %s 重复。"),
					InputIndex,
					*Entry.Name.ToString()
				)
			);
		}
		else
		{
			SeenInputContractNames.Add(Entry.Name);
			ContractTypes.Add(Entry.Name, Entry.Type);
		}

		const bool bValidInputType = CompilerIsValidInputContractValueType(Entry.Type);
		if (!bValidInputType)
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.InputContractInvalid"),
				MakeIndexedFieldName(TEXT("InputContract"), InputIndex, TEXT("Type")),
				TEXT("Bool|Int|Float|Vector2D|Vector3D"),
				FString::Printf(TEXT("%u"), static_cast<uint32>(static_cast<uint8>(Entry.Type))),
				TEXT("把输入类型设为 Bool、Int、Float、Vector2D 或 Vector3D"),
				FString::Printf(TEXT("输入契约条目 %d 的值类型枚举无效。"), InputIndex)
			);
		}

		const FName DefaultScalarField = MakeIndexedFieldName(
			TEXT("InputContract"),
			InputIndex,
			TEXT("DefaultScalar")
		);
		if (!FMath::IsFinite(Entry.DefaultScalar))
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.InputContractInvalid"),
				DefaultScalarField,
				TEXT("finite scalar"),
				DescribeFloat(Entry.DefaultScalar),
				TEXT("把默认标量设为有限值"),
				FString::Printf(TEXT("输入契约条目 %d 的默认标量不是有限值。"), InputIndex)
			);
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
				if (!FMath::IsFinite(Entry.MinValue)
					|| !FMath::IsFinite(Entry.MaxValue)
					|| Entry.MinValue > Entry.MaxValue)
				{
					AddDiagnostic(
						OutDiagnostics,
						Definition,
						TEXT("Definition.InputContractInvalid"),
						MakeIndexedFieldName(TEXT("InputContract"), InputIndex, TEXT("MinValue")),
						TEXT("finite MinValue <= MaxValue"),
						FString::Printf(
							TEXT("MinValue=%s, MaxValue=%s"),
							*DescribeFloat(Entry.MinValue),
							*DescribeFloat(Entry.MaxValue)
						),
						TEXT("修正输入范围使 MinValue 不大于 MaxValue"),
						FString::Printf(TEXT("输入契约条目 %d 的范围无效。"), InputIndex)
					);
				}
				else if (FMath::IsFinite(Entry.DefaultScalar)
					&& (Entry.DefaultScalar < Entry.MinValue || Entry.DefaultScalar > Entry.MaxValue))
				{
					AddDiagnostic(
						OutDiagnostics,
						Definition,
						TEXT("Definition.InputContractInvalid"),
						DefaultScalarField,
						FString::Printf(
							TEXT("[%s, %s]"),
							*DescribeFloat(Entry.MinValue),
							*DescribeFloat(Entry.MaxValue)
						),
						DescribeFloat(Entry.DefaultScalar),
						TEXT("把默认标量改为范围内的有限值"),
						FString::Printf(TEXT("输入契约条目 %d 的默认值超出范围。"), InputIndex)
					);
				}
				break;
			}
			case ECirrovaInputContractValueType::Vector2D:
			case ECirrovaInputContractValueType::Vector3D:
			{
				if (!DefIsFiniteVector(Entry.DefaultVector))
				{
					AddDiagnostic(
						OutDiagnostics,
						Definition,
						TEXT("Definition.InputContractInvalid"),
						MakeIndexedFieldName(TEXT("InputContract"), InputIndex, TEXT("DefaultVector")),
						TEXT("finite vector"),
						DescribeVector(Entry.DefaultVector),
						TEXT("把默认向量改为有限值"),
						FString::Printf(TEXT("输入契约条目 %d 的默认向量包含非有限分量。"), InputIndex)
					);
				}
				break;
			}
			default:
				break;
			}
		}
	}

	TSet<int64> GraphModuleIds;
	for (const FCirrovaGraphModule& Module : Definition->ModuleGraph.Modules)
	{
		if (Module.StableId > 0) { GraphModuleIds.Add(Module.StableId); }
	}
	TSet<int64> SeenOverrideIds;
	for (int32 OverrideIndex = 0; OverrideIndex < Definition->ModuleNodeOverrides.Num(); ++OverrideIndex)
	{
		const FCirrovaModuleNodeOverride& Override = Definition->ModuleNodeOverrides[OverrideIndex];
		const FName StableIdField = MakeIndexedFieldName(
			TEXT("ModuleNodeOverrides"),
			OverrideIndex,
			TEXT("ModuleStableId")
		);
		if (Override.ModuleStableId <= 0)
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.ModuleOverrideOrphan"),
				StableIdField,
				TEXT("positive module stable id"),
				FString::Printf(TEXT("%lld"), Override.ModuleStableId),
				TEXT("把 ModuleStableId 设为模块图中的正整数节点标识"),
				FString::Printf(TEXT("模块覆盖 %d 的 ModuleStableId 无效。"), OverrideIndex)
			);
			continue;
		}
		if (SeenOverrideIds.Contains(Override.ModuleStableId))
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.ModuleOverrideDuplicate"),
				StableIdField,
				TEXT("unique ModuleStableId per override"),
				FString::Printf(TEXT("%lld"), Override.ModuleStableId),
				TEXT("移除同 StableId 的重复模块覆盖"),
				FString::Printf(
					TEXT("模块覆盖 %d 对模块节点 %lld 重复。"),
					OverrideIndex,
					Override.ModuleStableId
				)
			);
			continue;
		}
		SeenOverrideIds.Add(Override.ModuleStableId);
		if (!GraphModuleIds.Contains(Override.ModuleStableId))
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.ModuleOverrideOrphan"),
				StableIdField,
				TEXT("existing module node stable id in ModuleGraph"),
				FString::Printf(TEXT("%lld"), Override.ModuleStableId),
				TEXT("为该 StableId 在模块图中添加模块节点或移除模块覆盖"),
				FString::Printf(
					TEXT("模块覆盖 %d 指向不存在的模块节点 %lld。"),
					OverrideIndex,
					Override.ModuleStableId
				)
			);
			continue;
		}

		TSet<FName> SeenBehaviorIds;
		for (int32 BehaviorIndex = 0; BehaviorIndex < Override.BehaviorOverrides.Num(); ++BehaviorIndex)
		{
			const FCirrovaModuleBehaviorOverride& BehaviorOverride = Override.BehaviorOverrides[BehaviorIndex];
			if (BehaviorOverride.BehaviorId.IsNone() || SeenBehaviorIds.Contains(BehaviorOverride.BehaviorId))
			{
				AddDiagnostic(
					OutDiagnostics,
					Definition,
					TEXT("Definition.ModuleBehaviorOverrideInvalid"),
					FName(*FString::Printf(
						TEXT("ModuleNodeOverrides[%d].BehaviorOverrides[%d].BehaviorId"),
						OverrideIndex,
						BehaviorIndex)),
					TEXT("non-None unique behavior id"),
					BehaviorOverride.BehaviorId.ToString(),
					TEXT("为行为覆盖填写非空且不重复的 BehaviorId"),
					FString::Printf(
						TEXT("模块节点 %lld 的行为覆盖 %d 的 BehaviorId 为空或重复。"),
						Override.ModuleStableId,
						BehaviorIndex));
			}
			else
			{
				SeenBehaviorIds.Add(BehaviorOverride.BehaviorId);
			}
		}

		TSet<FName> SeenPresentationIds;
		for (int32 RuleIndex = 0; RuleIndex < Override.PresentationOverrides.Num(); ++RuleIndex)
		{
			const FCirrovaPresentationRuleOverride& RuleOverride = Override.PresentationOverrides[RuleIndex];
			if (RuleOverride.RuleId.IsNone() || SeenPresentationIds.Contains(RuleOverride.RuleId))
			{
				AddDiagnostic(
					OutDiagnostics,
					Definition,
					TEXT("Definition.ModulePresentationOverrideInvalid"),
					FName(*FString::Printf(
						TEXT("ModuleNodeOverrides[%d].PresentationOverrides[%d].RuleId"),
						OverrideIndex,
						RuleIndex)),
					TEXT("non-None unique rule id"),
					RuleOverride.RuleId.ToString(),
					TEXT("为表现覆盖填写非空且不重复的 RuleId"),
					FString::Printf(
						TEXT("模块节点 %lld 的表现覆盖 %d 的 RuleId 为空或重复。"),
						Override.ModuleStableId,
						RuleIndex));
			}
			else
			{
				SeenPresentationIds.Add(RuleOverride.RuleId);
			}
		}
	}

	{
		FString Error;
		FName Code = NAME_None;
		int64 NodeId = 0;
		FName Port = NAME_None;
		int64 EdgeId = 0;
		if (!Definition->ModuleGraph.ValidateWithDiagnostic(
			Error,
			&Code,
			&NodeId,
			&Port,
			&EdgeId,
			FCirrovaModuleCatalog::Get().MakeValidationResolver(Definition->ModuleNodeOverrides)))
		{
			const FString Actual = Error.IsEmpty()
				? FString(TEXT("module graph validation failed"))
				: Error;
			FString Location;
			if (!Code.IsNone() || NodeId != 0 || !Port.IsNone() || EdgeId != 0)
			{
				Location = FString::Printf(
					TEXT("（%s，节点 %lld，端口 %s，边 %lld）"),
					*Code.ToString(),
					NodeId,
					*Port.ToString(),
					EdgeId
				);
			}
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.ModuleGraphInvalid"),
				TEXT("ModuleGraph"),
				TEXT("valid module graph document"),
				Actual,
				TEXT("修正模块图节点、端口、参数或接线"),
				FString::Printf(TEXT("定义内模块图未通过校验%s。"), *Location)
			);
		}
	}

	TArray<FCirrovaResolvedModuleInstance> ResolvedModules;
	ResolveCompiledModules(Definition, ResolvedModules, OutDiagnostics);

	for (int32 SourceIndex = 0; SourceIndex < Definition->ModuleGraph.Sources.Num(); ++SourceIndex)
	{
		const FCirrovaGraphSource& Source = Definition->ModuleGraph.Sources[SourceIndex];
		if (Source.Channel.IsNone()) { continue; }
		const FName SourceField = MakeIndexedFieldName(
			TEXT("ModuleGraph.Sources"),
			SourceIndex,
			TEXT("Channel")
		);
		if (const ECirrovaInputContractValueType* Type = ContractTypes.Find(Source.Channel))
		{
			if (*Type == ECirrovaInputContractValueType::Vector2D
				|| *Type == ECirrovaInputContractValueType::Vector3D)
			{
				const FString TypeText = *Type == ECirrovaInputContractValueType::Vector2D
					? FString(TEXT("Vector2D"))
					: FString(TEXT("Vector3D"));
				AddDiagnostic(
					OutDiagnostics,
					Definition,
					TEXT("Definition.InputSourceTypeIncompatible"),
					SourceField,
					TEXT("Bool/Int/Float"),
					TypeText,
					TEXT("将输入契约条目改为 Bool/Int/Float 标量类型，或移除引用该通道的输入源"),
					FString::Printf(
						TEXT("模块图输入源通道 %s 的输入契约类型 %s 为向量，不能作为标量通道源。"),
						*Source.Channel.ToString(),
						*TypeText),
					NAME_None,
					ECirrovaRoleProviderKind::Wheel,
					Source.StableId);
			}
		}
		else
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.InputSourceUnknown"),
				SourceField,
				TEXT("InputContract entry"),
				Source.Channel.ToString(),
				TEXT("在输入契约中添加该条目或修正输入源通道"),
				FString::Printf(
					TEXT("模块图输入源通道 %s 未在输入契约中声明。"),
					*Source.Channel.ToString()),
				NAME_None,
				ECirrovaRoleProviderKind::Wheel,
				Source.StableId);
		}
	}

	FCirrovaCompiledVehicleDefinition Derived;
	DeriveModuleTopology(Definition, ResolvedModules, Derived, OutDiagnostics, true);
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
			OutCompiled.Diagnostics,
			Definition,
			TEXT("Mount.InstanceMissing"),
			TEXT("VehicleComponent"),
			TEXT("valid vehicle component instance"),
			TEXT("null"),
			TEXT("把载具定义解析到有效的载具组件实例"),
			TEXT("实例组件为空，无法解析安装位姿。")
		);
	}
	if (!Definition) { return false; }

	OutCompiled.ModuleGraph = Definition->ModuleGraph;
	OutCompiled.ModuleNodeOverrides = Definition->ModuleNodeOverrides;
	OutCompiled.InputContract = Definition->InputContract;

	ResolveCompiledModules(Definition, OutCompiled.ResolvedModules, OutCompiled.Diagnostics);
	DeriveModuleTopology(Definition, OutCompiled.ResolvedModules, OutCompiled, OutCompiled.Diagnostics, false);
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
	for (const FCirrovaGraphModule& Module : Definition->ModuleGraph.Modules)
	{
		if (Module.StableId > 0) { GraphModuleStableIds.Add(Module.StableId); }
	}

	TMap<FName, FCirrovaRoleProviderBinding> InstanceOverrideMap;
	TArray<FName> AcceptedOverrideOrder;
	TSet<FName> SeenInstanceRoles;
	for (int32 BindingIndex = 0; BindingIndex < VehicleComponent->RoleProviderBindings.Num(); ++BindingIndex)
	{
		const FCirrovaRoleProviderBinding& Binding =
			VehicleComponent->RoleProviderBindings[BindingIndex];
		if (Binding.RoleName.IsNone() || !DeclaredRoles.Contains(Binding.RoleName))
		{
			AddDiagnostic(
				OutCompiled.Diagnostics,
				Definition,
				TEXT("Definition.ProviderBindingWithoutDeclaration"),
				MakeIndexedFieldName(TEXT("RoleProviderBindings"), BindingIndex, TEXT("RoleName")),
				TEXT("declared role name"),
				TEXT("instance override"),
				TEXT("确保实例覆盖条目指向模块图派生的角色"),
				Binding.RoleName.IsNone()
					? FString(TEXT("实例提供者覆盖的角色名为空。"))
					: FString::Printf(
						TEXT("实例提供者覆盖的角色 %s 未在模块图派生角色中声明。"),
						*Binding.RoleName.ToString()
					),
				Binding.RoleName,
				Binding.ProviderKind,
				Binding.StableId
			);
		}
		bool bDuplicateOverride = false;
		if (!Binding.RoleName.IsNone())
		{
			if (SeenInstanceRoles.Contains(Binding.RoleName))
			{
				bDuplicateOverride = true;
			}
			else
			{
				SeenInstanceRoles.Add(Binding.RoleName);
			}
		}
		if (bDuplicateOverride)
		{
			AddDiagnostic(
				OutCompiled.Diagnostics,
				Definition,
				TEXT("Definition.InstanceProviderDuplicate"),
				MakeIndexedFieldName(TEXT("RoleProviderBindings"), BindingIndex, TEXT("RoleName")),
				TEXT("at most one instance override per role"),
				Binding.RoleName.ToString(),
				TEXT("移除同角色多余的实例提供者覆盖"),
				FString::Printf(
					TEXT("角色 %s 存在多条实例提供者覆盖。"),
					*Binding.RoleName.ToString()
				),
				Binding.RoleName,
				Binding.ProviderKind,
				Binding.StableId
			);
		}
		const ECirrovaRoleType* DeclaredType = DeclaredRoleTypes.Find(Binding.RoleName);
		const bool bDeclaredTypeSupported = DeclaredType
			&& CirrovaRoleContract::IsRoleTypeSupported(*DeclaredType);
		const bool bProviderKindAllowed = bDeclaredTypeSupported
			? CirrovaRoleContract::IsProviderKindAllowed(*DeclaredType, Binding.ProviderKind)
			: CompilerIsSupportedProviderKind(Binding.ProviderKind);
		if (!bProviderKindAllowed)
		{
			const FString ExpectedKinds = bDeclaredTypeSupported
				? DescribeAllowedProviderKinds(*DeclaredType)
				: FString(TEXT("Wheel/Module"));
			AddDiagnostic(
				OutCompiled.Diagnostics,
				Definition,
				TEXT("Definition.ProviderKindUnsupported"),
				MakeIndexedFieldName(TEXT("RoleProviderBindings"), BindingIndex, TEXT("ProviderKind")),
				ExpectedKinds,
				DescribeProviderKind(Binding.ProviderKind),
				FString::Printf(TEXT("把提供者种类设为角色类型允许的种类：%s"), *ExpectedKinds),
				FormatProviderKindUnsupportedMessage(Binding.RoleName, Binding.ProviderKind, DeclaredRoleTypes),
				Binding.RoleName,
				Binding.ProviderKind,
				Binding.StableId
			);
		}
		if (Binding.ProviderKind == ECirrovaRoleProviderKind::Wheel)
		{
			if (Binding.StableId < 0 || Binding.StableId > MAX_int32)
			{
				AddDiagnostic(
					OutCompiled.Diagnostics,
					Definition,
					TEXT("Definition.ProviderStableIdInvalid"),
					MakeIndexedFieldName(TEXT("RoleProviderBindings"), BindingIndex, TEXT("StableId")),
					TEXT("[0, 2147483647]"),
					FString::Printf(TEXT("%lld"), Binding.StableId),
					TEXT("把提供者稳定标识设为非负 32 位整数"),
					FString::Printf(
						TEXT("实例角色 %s 的提供者稳定标识超出有效范围。"),
						*Binding.RoleName.ToString()
					),
					Binding.RoleName,
					Binding.ProviderKind,
					Binding.StableId
				);
			}
		}
		else if (Binding.ProviderKind == ECirrovaRoleProviderKind::Module)
		{
			const FName StableIdField = MakeIndexedFieldName(
				TEXT("RoleProviderBindings"),
				BindingIndex,
				TEXT("StableId")
			);
			if (Binding.StableId <= 0)
			{
				AddDiagnostic(
					OutCompiled.Diagnostics,
					Definition,
					TEXT("Definition.ProviderStableIdInvalid"),
					StableIdField,
					TEXT("positive module stable id (> 0)"),
					FString::Printf(TEXT("%lld"), Binding.StableId),
					TEXT("把模块提供者稳定标识设为模块图中的正整数节点标识"),
					FString::Printf(
						TEXT("实例角色 %s 的模块提供者稳定标识必须为正整数。"),
						*Binding.RoleName.ToString()
					),
					Binding.RoleName,
					Binding.ProviderKind,
					Binding.StableId
				);
			}
			else if (!GraphModuleStableIds.Contains(Binding.StableId))
			{
				AddDiagnostic(
					OutCompiled.Diagnostics,
					Definition,
					TEXT("Definition.ModuleProviderTargetMissing"),
					StableIdField,
					TEXT("existing module node stable id in ModuleGraph"),
					FString::Printf(TEXT("%lld"), Binding.StableId),
					TEXT("在模块图中添加该 StableId 的模块节点或修正实例提供者覆盖"),
					FString::Printf(
						TEXT("实例角色 %s 的模块提供者稳定标识 %lld 未匹配模块图中的任何模块节点。"),
						*Binding.RoleName.ToString(),
						Binding.StableId
					),
					Binding.RoleName,
					Binding.ProviderKind,
					Binding.StableId
				);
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
		if (RoleName.IsNone()) { continue; }
		if (!DeclaredRoles.Contains(RoleName)) { continue; }
		if (AddedRoles.Contains(RoleName)) { continue; }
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
		if (RoleName.IsNone()) { continue; }
		if (!DeclaredRoles.Contains(RoleName)) { continue; }
		if (AddedRoles.Contains(RoleName)) { continue; }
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
			if (Existing.Code == FName(TEXT("Definition.RoleUnbound"))
				&& Existing.RoleName == RoleName)
			{
				bAlreadyReported = true;
				break;
			}
		}
		if (bAlreadyReported) { continue; }
		AddDiagnostic(
			OutCompiled.Diagnostics,
			Definition,
			TEXT("Definition.RoleUnbound"),
			TEXT("RoleProviderBindings"),
			TEXT("one default or instance provider binding"),
			TEXT("none"),
			TEXT("检查模块图派生角色或实例组件提供者绑定"),
			FString::Printf(TEXT("角色 %s 已声明但没有最终提供者绑定。"), *RoleName.ToString()),
			RoleName
		);
	}

	const AActor* Owner = VehicleComponent->GetOwner();
	if (!Owner)
	{
		AddDiagnostic(
			OutCompiled.Diagnostics,
			Definition,
			TEXT("Mount.InstanceMissing"),
			TEXT("Owner"),
			TEXT("actor owning the vehicle component"),
			TEXT("null"),
			TEXT("把载具组件挂载到包含底盘根组件的 Actor"),
			TEXT("载具组件没有所属 Actor，无法解析安装位姿。")
		);
		return false;
	}
	const USceneComponent* Chassis = Owner->GetRootComponent();
	if (!Chassis)
	{
		AddDiagnostic(
			OutCompiled.Diagnostics,
			Definition,
			TEXT("Mount.ChassisMissing"),
			TEXT("ChassisRoot"),
			TEXT("scene component root"),
			TEXT("null"),
			TEXT("为载具 Actor 指定底盘根场景组件"),
			TEXT("载具 Actor 缺少底盘根组件。")
		);
		return false;
	}
	const FTransform ChassisTransform = Chassis->GetComponentTransform();
	if (!IsFiniteTransform(ChassisTransform))
	{
		AddDiagnostic(
			OutCompiled.Diagnostics,
			Definition,
			TEXT("Mount.InvalidTransform"),
			TEXT("ChassisTransform"),
			TEXT("finite transform"),
			DescribeTransform(ChassisTransform),
			TEXT("把底盘根组件的世界变换修正为有限值"),
			TEXT("底盘根组件变换包含非有限分量。")
		);
		return false;
	}

	FMountResolutionContext Context;
	Context.Definition = Definition;
	Context.VehicleComponent = VehicleComponent;
	Context.Owner = Owner;
	Context.ChassisTransform = ChassisTransform;
	Context.Diagnostics = &OutCompiled.Diagnostics;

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
		if (MountIndices.Num() == 0)
		{
			AddDiagnostic(
				OutCompiled.Diagnostics,
				Definition,
				TEXT("Mount.BindingMissing"),
				TEXT("MountPose"),
				TEXT("one mount binding"),
				TEXT("none"),
				TEXT("在组件 RoleMountBindings 中为该角色提供显式位姿、Socket 或组件安装源"),
				FString::Printf(TEXT("角色 %s 缺少安装绑定。"), *RoleName.ToString()),
				RoleName,
				ECirrovaRoleProviderKind::Wheel,
				ProviderStableId
			);
			continue;
		}
		if (MountIndices.Num() > 1)
		{
			AddDiagnostic(
				OutCompiled.Diagnostics,
				Definition,
				TEXT("Mount.DuplicateBinding"),
				TEXT("MountPose"),
				TEXT("one mount binding"),
				FString::Printf(TEXT("%d bindings"), MountIndices.Num()),
				TEXT("移除重复的角色安装绑定"),
				FString::Printf(TEXT("角色 %s 存在多个安装绑定。"), *RoleName.ToString()),
				RoleName,
				ECirrovaRoleProviderKind::Wheel,
				ProviderStableId
			);
			continue;
		}

		const FCirrovaRoleMountBinding& MountBinding =
			VehicleComponent->RoleMountBindings[MountIndices[0]];
		FTransform LocalPose = FTransform::Identity;
		if (!ResolveMountBinding(Context, RoleName, ProviderStableId, MountBinding, LocalPose))
		{
			continue;
		}

		OutCompiled.ResolvedRoleMountPoses.Add(RoleName, LocalPose);
		if (!FinalBinding) { continue; }
		if (FinalBinding->ProviderKind != ECirrovaRoleProviderKind::Wheel) { continue; }
		if (FinalBinding->StableId < 0 || FinalBinding->StableId > MAX_int32) { continue; }

		const int32 ConfigIndex = FindWheelConfigIndexByStableId(
			OutCompiled.WheelConfigs,
			FinalBinding->StableId
		);
		if (ConfigIndex == INDEX_NONE)
		{
			AddDiagnostic(
				OutCompiled.Diagnostics,
				Definition,
				TEXT("Definition.ProviderTargetMissing"),
				TEXT("ProviderStableId"),
				TEXT("derived wheel config stable id"),
				FString::Printf(TEXT("%lld"), FinalBinding->StableId),
				TEXT("修正提供者绑定或恢复对应 StableId 的 Wheel 模块"),
				FString::Printf(
					TEXT("角色 %s 的提供者稳定标识 %lld 未匹配任何派生轮配置。"),
					*RoleName.ToString(),
					FinalBinding->StableId
				),
				RoleName,
				FinalBinding->ProviderKind,
				FinalBinding->StableId
			);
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
		else if (FVector::DistSquared(ConfigLocations[ConfigIndex], LocalLocation)
			> 1.0e-3 * 1.0e-3)
		{
			AddDiagnostic(
				OutCompiled.Diagnostics,
				Definition,
				TEXT("Mount.ProviderConflict"),
				TEXT("MountLocation"),
				FString::Printf(
					TEXT("consistent mount location with role %s (%s)"),
					*ConfigRoles[ConfigIndex].ToString(),
					*DescribeVector(ConfigLocations[ConfigIndex])
				),
				DescribeVector(LocalLocation),
				TEXT("为共享同一轮配置的角色提供一致安装位姿或为每个角色分配独立角色名"),
				FString::Printf(
					TEXT("角色 %s 复用轮配置 %d 但安装位置与角色 %s 不一致。"),
					*RoleName.ToString(),
					ConfigIndex,
					*ConfigRoles[ConfigIndex].ToString()
				),
				RoleName,
				FinalBinding->ProviderKind,
				FinalBinding->StableId
			);
		}
		OutCompiled.WheelConfigs[ConfigIndex].MountLocation = LocalLocation;
	}

	OutCompiled.DriveLayout = ComputeDriveLayout(OutCompiled);
	OutCompiled.ContentSignature = ComputeContentSignature(OutCompiled);
	return !HasError(OutCompiled.Diagnostics);
}


