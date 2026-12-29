#include "CirrovaDefinitionCompiler.h"

#include "CirrovaControlGraph.h"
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

	/** 预设类型诊断描述。 */
	FString DescribePreset(const ECirrovaVehiclePreset Preset)
	{
		if (Preset == ECirrovaVehiclePreset::Wheeled) { return TEXT("Wheeled"); }
		return FString::Printf(
			TEXT("Unknown(%u)"),
			static_cast<uint32>(static_cast<uint8>(Preset))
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

	/** 追加一条 Error 级定义诊断。 */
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
		const int64 ProviderStableId = -1
	)
	{
		FCirrovaDefinitionDiagnostic Diagnostic;
		Diagnostic.Severity = ECirrovaDefinitionDiagnosticSeverity::Error;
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
			MixByte(static_cast<uint8>(Slot.AxisType));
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

		void MixModuleGraph(const FCirrovaModuleGraphDocument& Graph)
		{
			FString Json;
			FString Error;
			if (Graph.ToJson(Json, Error))
			{
				MixByte(1);
				MixString(Json);
				return;
			}

			MixByte(0);
			MixInt32(Graph.SchemaVersion);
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
				MixInt32(Module.TypeVersion);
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
					if (const float* Value = Module.Parameters.Find(Name))
					{
						MixBool(true);
						MixFloat(*Value);
					}
					else
					{
						MixBool(false);
					}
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
			MixInt32(Graph.Anchors.Num());
			for (const FCirrovaGraphAnchor& Anchor : Graph.Anchors)
			{
				MixInt64(Anchor.StableId);
				MixName(Anchor.Anchor);
			}
		}

		void MixControlGraph(const FCirrovaControlGraphDocument& Graph)
		{
			FString Json;
			FString Error;
			if (Graph.ToJson(Json, Error))
			{
				MixByte(1);
				MixString(Json);
				return;
			}

			MixByte(0);
			MixInt32(Graph.SchemaVersion);
			MixInt32(Graph.Nodes.Num());
			for (const FCirrovaControlGraphNode& Node : Graph.Nodes)
			{
				MixInt64(Node.StableId);
				MixName(Node.Type);
				MixName(Node.Operation);
				TArray<FName> ParameterNames;
				Node.Parameters.GenerateKeyArray(ParameterNames);
				ParameterNames.Sort([](const FName& A, const FName& B)
				{
					return A.ToString() < B.ToString();
				});
				MixInt32(ParameterNames.Num());
				for (const FName& Name : ParameterNames)
				{
					MixName(Name);
					if (const float* Value = Node.Parameters.Find(Name))
					{
						MixBool(true);
						MixFloat(*Value);
					}
					else
					{
						MixBool(false);
					}
				}
				MixName(Node.Channel);
				MixName(Node.Sensor);
				MixInt32(Node.Transitions.Num());
				for (const FCirrovaControlGraphTransition& Transition : Node.Transitions)
				{
					MixInt32(Transition.From);
					MixInt32(Transition.To);
					MixInt32(Transition.Input);
				}
			}
			MixInt32(Graph.Edges.Num());
			for (const FCirrovaControlGraphEdge& Edge : Graph.Edges)
			{
				MixInt64(Edge.StableId);
				MixInt64(Edge.SourceNode);
				MixName(Edge.SourcePort);
				MixInt64(Edge.TargetNode);
				MixName(Edge.TargetPort);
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
		Hasher.MixBool(Compiled.bHasModuleGraph);
		if (Compiled.bHasModuleGraph)
		{
			Hasher.MixModuleGraph(Compiled.ModuleGraph);
		}
		Hasher.MixBool(Compiled.bHasControlGraph);
		if (Compiled.bHasControlGraph)
		{
			Hasher.MixControlGraph(Compiled.ControlGraph);
		}
		return Hasher.State;
	}

	/** 校验单个轮配置字段；失败使用 Definition.WheelConfigInvalid 并指明字段。 */
	void ValidateWheelConfigFields(
		const UCirrovaVehicleDefinition* Definition,
		const FCirrovaWheelConfig& Config,
		const int32 WheelIndex,
		const int32 EffectiveStableId,
		TArray<FCirrovaDefinitionDiagnostic>& OutDiagnostics
	)
	{
		const int64 DiagnosticStableId = EffectiveStableId >= 0
			? static_cast<int64>(EffectiveStableId)
			: -1;
		const auto AddWheelError = [&](
			const TCHAR* Field,
			const FString& Expected,
			const FString& Actual
		)
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.WheelConfigInvalid"),
				MakeIndexedFieldName(TEXT("WheelConfigs"), WheelIndex, Field),
				Expected,
				Actual,
				TEXT("修正该轮配置字段或使用预设默认值"),
				FString::Printf(TEXT("车轮 %d 的 %s 无效。"), WheelIndex, Field),
				NAME_None,
				ECirrovaRoleProviderKind::Wheel,
				DiagnosticStableId
			);
		};

		if (!DefIsFiniteVector(Config.MountLocation))
		{
			AddWheelError(
				TEXT("MountLocation"),
				TEXT("finite vector"),
				DescribeVector(Config.MountLocation)
			);
		}
		if (!FMath::IsFinite(Config.Radius) || Config.Radius <= 0.0f)
		{
			AddWheelError(TEXT("Radius"), TEXT("> 0 and finite"), DescribeFloat(Config.Radius));
		}
		if (!FMath::IsFinite(Config.WheelWidth) || Config.WheelWidth < 0.0f)
		{
			AddWheelError(TEXT("WheelWidth"), TEXT(">= 0 and finite"), DescribeFloat(Config.WheelWidth));
		}
		if (!FMath::IsFinite(Config.SuspensionStiffness) || Config.SuspensionStiffness < 0.0f)
		{
			AddWheelError(
				TEXT("SuspensionStiffness"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Config.SuspensionStiffness)
			);
		}
		if (!FMath::IsFinite(Config.SuspensionDamping) || Config.SuspensionDamping < 0.0f)
		{
			AddWheelError(
				TEXT("SuspensionDamping"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Config.SuspensionDamping)
			);
		}
		if (!FMath::IsFinite(Config.CompressionDamping) || Config.CompressionDamping < 0.0f)
		{
			AddWheelError(
				TEXT("CompressionDamping"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Config.CompressionDamping)
			);
		}
		if (!FMath::IsFinite(Config.ReboundDamping) || Config.ReboundDamping < 0.0f)
		{
			AddWheelError(
				TEXT("ReboundDamping"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Config.ReboundDamping)
			);
		}
		if (!FMath::IsFinite(Config.SuspensionPreload) || Config.SuspensionPreload < 0.0f)
		{
			AddWheelError(
				TEXT("SuspensionPreload"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Config.SuspensionPreload)
			);
		}
		if (!FMath::IsFinite(Config.BumpStopStiffness) || Config.BumpStopStiffness < 0.0f)
		{
			AddWheelError(
				TEXT("BumpStopStiffness"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Config.BumpStopStiffness)
			);
		}
		if (!FMath::IsFinite(Config.BumpStopStart) || Config.BumpStopStart < 0.0f)
		{
			AddWheelError(
				TEXT("BumpStopStart"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Config.BumpStopStart)
			);
		}
		if (!FMath::IsFinite(Config.SuspensionPreloadLengthM) || Config.SuspensionPreloadLengthM < 0.0f)
		{
			AddWheelError(
				TEXT("SuspensionPreloadLengthM"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Config.SuspensionPreloadLengthM)
			);
		}
		if (!FMath::IsFinite(Config.WheelAngularDamping) || Config.WheelAngularDamping < 0.0f)
		{
			AddWheelError(
				TEXT("WheelAngularDamping"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Config.WheelAngularDamping)
			);
		}

		const uint8 SpringModeValue = static_cast<uint8>(Config.SpringMode);
		const bool bFrequencyFinite = FMath::IsFinite(Config.SuspensionFrequencyHz);
		const bool bDampingRatioFinite = FMath::IsFinite(Config.SuspensionDampingRatio);
		const bool bStiffnessPerMassFinite = FMath::IsFinite(Config.SuspensionStiffnessPerMass);
		const bool bDampingPerMassFinite = FMath::IsFinite(Config.SuspensionDampingPerMass);
		if (SpringModeValue > 2)
		{
			AddWheelError(
				TEXT("SpringMode"),
				TEXT("RawStiffnessDamping|FrequencyAndDamping|MassNormalizedStiffnessAndDamping"),
				FString::Printf(TEXT("%u"), static_cast<uint32>(SpringModeValue))
			);
		}
		if (!bFrequencyFinite)
		{
			AddWheelError(
				TEXT("SuspensionFrequencyHz"),
				TEXT("finite"),
				DescribeFloat(Config.SuspensionFrequencyHz)
			);
		}
		if (!bDampingRatioFinite)
		{
			AddWheelError(
				TEXT("SuspensionDampingRatio"),
				TEXT("finite"),
				DescribeFloat(Config.SuspensionDampingRatio)
			);
		}
		if (!bStiffnessPerMassFinite)
		{
			AddWheelError(
				TEXT("SuspensionStiffnessPerMass"),
				TEXT("finite"),
				DescribeFloat(Config.SuspensionStiffnessPerMass)
			);
		}
		if (!bDampingPerMassFinite)
		{
			AddWheelError(
				TEXT("SuspensionDampingPerMass"),
				TEXT("finite"),
				DescribeFloat(Config.SuspensionDampingPerMass)
			);
		}
		if (Config.SpringMode == ECirrovaSuspensionSpringMode::FrequencyAndDamping)
		{
			if (bFrequencyFinite && Config.SuspensionFrequencyHz <= 0.0f)
			{
				AddWheelError(
					TEXT("SuspensionFrequencyHz"),
					TEXT("> 0 and finite"),
					DescribeFloat(Config.SuspensionFrequencyHz)
				);
			}
			if (bDampingRatioFinite && Config.SuspensionDampingRatio < 0.0f)
			{
				AddWheelError(
					TEXT("SuspensionDampingRatio"),
					TEXT(">= 0 and finite"),
					DescribeFloat(Config.SuspensionDampingRatio)
				);
			}
		}
		if (Config.SpringMode == ECirrovaSuspensionSpringMode::MassNormalizedStiffnessAndDamping)
		{
			if (bStiffnessPerMassFinite && Config.SuspensionStiffnessPerMass <= 0.0f)
			{
				AddWheelError(
					TEXT("SuspensionStiffnessPerMass"),
					TEXT("> 0 and finite"),
					DescribeFloat(Config.SuspensionStiffnessPerMass)
				);
			}
			if (bDampingPerMassFinite && Config.SuspensionDampingPerMass < 0.0f)
			{
				AddWheelError(
					TEXT("SuspensionDampingPerMass"),
					TEXT(">= 0 and finite"),
					DescribeFloat(Config.SuspensionDampingPerMass)
				);
			}
		}

		const bool bRestFinite = FMath::IsFinite(Config.SuspensionRestLength);
		const bool bMinFinite = FMath::IsFinite(Config.SuspensionMinLength);
		const bool bMaxFinite = FMath::IsFinite(Config.SuspensionMaxLength);
		if (!bMinFinite || Config.SuspensionMinLength <= 0.0f)
		{
			AddWheelError(
				TEXT("SuspensionMinLength"),
				TEXT("> 0 and finite"),
				DescribeFloat(Config.SuspensionMinLength)
			);
		}
		if (!bMaxFinite)
		{
			AddWheelError(
				TEXT("SuspensionMaxLength"),
				TEXT("finite"),
				DescribeFloat(Config.SuspensionMaxLength)
			);
		}
		else if (bMinFinite
			&& Config.SuspensionMinLength > 0.0f
			&& Config.SuspensionMaxLength < Config.SuspensionMinLength)
		{
			AddWheelError(
				TEXT("SuspensionMaxLength"),
				FString::Printf(
					TEXT(">= SuspensionMinLength (%s)"),
					*DescribeFloat(Config.SuspensionMinLength)
				),
				DescribeFloat(Config.SuspensionMaxLength)
			);
		}
		if (!bRestFinite)
		{
			AddWheelError(
				TEXT("SuspensionRestLength"),
				TEXT("finite"),
				DescribeFloat(Config.SuspensionRestLength)
			);
		}
		else if (bMinFinite
			&& bMaxFinite
			&& Config.SuspensionMinLength > 0.0f
			&& Config.SuspensionMaxLength >= Config.SuspensionMinLength
			&& (Config.SuspensionRestLength < Config.SuspensionMinLength
				|| Config.SuspensionRestLength > Config.SuspensionMaxLength))
		{
			AddWheelError(
				TEXT("SuspensionRestLength"),
				FString::Printf(
					TEXT("[%s, %s]"),
					*DescribeFloat(Config.SuspensionMinLength),
					*DescribeFloat(Config.SuspensionMaxLength)
				),
				DescribeFloat(Config.SuspensionRestLength)
			);
		}

		for (int32 PointIndex = 0; PointIndex < Config.SuspensionCurve.Num(); ++PointIndex)
		{
			const FCirrovaSuspensionCurvePoint& Point = Config.SuspensionCurve[PointIndex];
			if (!FMath::IsFinite(Point.Compression) || Point.Compression < 0.0f
				|| !FMath::IsFinite(Point.StiffnessScale) || Point.StiffnessScale < 0.0f)
			{
				AddWheelError(
					TEXT("SuspensionCurve"),
					TEXT("finite and non-negative Compression/StiffnessScale"),
					FString::Printf(
						TEXT("Point[%d]: Compression=%s, StiffnessScale=%s"),
						PointIndex,
						*DescribeFloat(Point.Compression),
						*DescribeFloat(Point.StiffnessScale)
					)
				);
			}
		}

		if (!FMath::IsFinite(Config.SuspensionForceEffect)
			|| Config.SuspensionForceEffect < 0.0f || Config.SuspensionForceEffect > 10.0f)
		{
			AddWheelError(
				TEXT("SuspensionForceEffect"),
				TEXT("[0, 10]"),
				DescribeFloat(Config.SuspensionForceEffect)
			);
		}

		const FCirrovaWheelTireConfig& Tire = Config.Tire;
		if (!FMath::IsFinite(Tire.FrictionMultiplier) || Tire.FrictionMultiplier < 0.0f)
		{
			AddWheelError(
				TEXT("Tire.FrictionMultiplier"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Tire.FrictionMultiplier)
			);
		}
		if (!FMath::IsFinite(Tire.LateralFrictionScale)
			|| Tire.LateralFrictionScale < 0.0f || Tire.LateralFrictionScale > 2.0f)
		{
			AddWheelError(
				TEXT("Tire.LateralFrictionScale"),
				TEXT("[0, 2]"),
				DescribeFloat(Tire.LateralFrictionScale)
			);
		}
		if (!FMath::IsFinite(Tire.StaticFrictionScale)
			|| Tire.StaticFrictionScale <= 0.0f || Tire.StaticFrictionScale > 2.0f)
		{
			AddWheelError(
				TEXT("Tire.StaticFrictionScale"),
				TEXT("(0, 2]"),
				DescribeFloat(Tire.StaticFrictionScale)
			);
		}
		if (!FMath::IsFinite(Tire.LateralStiffnessOverride) || Tire.LateralStiffnessOverride < 0.0f)
		{
			AddWheelError(
				TEXT("Tire.LateralStiffnessOverride"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Tire.LateralStiffnessOverride)
			);
		}
		for (int32 PointIndex = 0; PointIndex < Tire.LateralSlipGraph.Num(); ++PointIndex)
		{
			const FCirrovaTireSlipPoint& Point = Tire.LateralSlipGraph[PointIndex];
			if (!FMath::IsFinite(Point.AngleDeg) || !FMath::IsFinite(Point.ForceN))
			{
				AddWheelError(
					TEXT("Tire.LateralSlipGraph"),
					TEXT("finite AngleDeg/ForceN"),
					FString::Printf(
						TEXT("Point[%d]: AngleDeg=%s, ForceN=%s"),
						PointIndex,
						*DescribeFloat(Point.AngleDeg),
						*DescribeFloat(Point.ForceN)
					)
				);
				continue;
			}
			if (PointIndex > 0)
			{
				const FCirrovaTireSlipPoint& Previous = Tire.LateralSlipGraph[PointIndex - 1];
				if (FMath::IsFinite(Previous.AngleDeg)
					&& !(Point.AngleDeg > Previous.AngleDeg))
				{
					AddWheelError(
						TEXT("Tire.LateralSlipGraph"),
						TEXT("strictly increasing AngleDeg"),
						FString::Printf(
							TEXT("Point[%d].AngleDeg=%s, Point[%d].AngleDeg=%s"),
							PointIndex - 1,
							*DescribeFloat(Previous.AngleDeg),
							PointIndex,
							*DescribeFloat(Point.AngleDeg)
						)
					);
				}
			}
		}
		if (!FMath::IsFinite(Tire.LateralSlipGraphMultiplier) || Tire.LateralSlipGraphMultiplier < 0.0f)
		{
			AddWheelError(
				TEXT("Tire.LateralSlipGraphMultiplier"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Tire.LateralSlipGraphMultiplier)
			);
		}
		if (!FMath::IsFinite(Tire.SlipAngleLimitDeg) || Tire.SlipAngleLimitDeg < 0.0f)
		{
			AddWheelError(
				TEXT("Tire.SlipAngleLimitDeg"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Tire.SlipAngleLimitDeg)
			);
		}
		if (!FMath::IsFinite(Tire.SlipModifier) || Tire.SlipModifier < 0.0f || Tire.SlipModifier > 1.0f)
		{
			AddWheelError(
				TEXT("Tire.SlipModifier"),
				TEXT("[0, 1]"),
				DescribeFloat(Tire.SlipModifier)
			);
		}
		if (!FMath::IsFinite(Tire.MaxRotationVelocityRadPerSec) || Tire.MaxRotationVelocityRadPerSec < 0.0f)
		{
			AddWheelError(
				TEXT("Tire.MaxRotationVelocityRadPerSec"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Tire.MaxRotationVelocityRadPerSec)
			);
		}
		if (!FMath::IsFinite(Tire.WheelInertiaOverride) || Tire.WheelInertiaOverride < 0.0f)
		{
			AddWheelError(
				TEXT("Tire.WheelInertiaOverride"),
				TEXT(">= 0 and finite"),
				DescribeFloat(Tire.WheelInertiaOverride)
			);
		}

		const auto ValidateFrictionCurve = [&AddWheelError](
			const TCHAR* Field,
			const TArray<FCirrovaFrictionCurvePoint>& Curve
		)
		{
			for (int32 PointIndex = 0; PointIndex < Curve.Num(); ++PointIndex)
			{
				const FCirrovaFrictionCurvePoint& Point = Curve[PointIndex];
				if (!FMath::IsFinite(Point.X) || Point.X < 0.0f || !FMath::IsFinite(Point.Y))
				{
					AddWheelError(
						Field,
						TEXT("finite Y and finite non-negative X"),
						FString::Printf(
							TEXT("Point[%d]: X=%s, Y=%s"),
							PointIndex,
							*DescribeFloat(Point.X),
							*DescribeFloat(Point.Y)
						)
					);
					continue;
				}
				if (PointIndex > 0)
				{
					const FCirrovaFrictionCurvePoint& Previous = Curve[PointIndex - 1];
					if (FMath::IsFinite(Previous.X) && !(Point.X > Previous.X))
					{
						AddWheelError(
							Field,
							TEXT("strictly increasing X"),
							FString::Printf(
								TEXT("Point[%d].X=%s, Point[%d].X=%s"),
								PointIndex - 1,
								*DescribeFloat(Previous.X),
								PointIndex,
								*DescribeFloat(Point.X)
							)
						);
					}
				}
			}
		};
		ValidateFrictionCurve(TEXT("Tire.LongitudinalFrictionCurve"), Tire.LongitudinalFrictionCurve);
		ValidateFrictionCurve(TEXT("Tire.LateralFrictionCurve"), Tire.LateralFrictionCurve);

		const FCirrovaWheelSlotConfig& Slot = Config.Slot;
		if (static_cast<uint8>(Slot.AxisType) > 1)
		{
			AddWheelError(
				TEXT("Slot.AxisType"),
				TEXT("X|Y"),
				FString::Printf(TEXT("%u"), static_cast<uint32>(static_cast<uint8>(Slot.AxisType)))
			);
		}
		if (static_cast<uint8>(Slot.bHandbrakeEnabled) > 2
			|| static_cast<uint8>(Slot.bAutoHandbrakeEnabled) > 2
			|| static_cast<uint8>(Slot.bABSEnabled) > 2
			|| static_cast<uint8>(Slot.bTCSEnabled) > 2
			|| static_cast<uint8>(Slot.bSteeringTypeInherit) > 2)
		{
			AddWheelError(
				TEXT("Slot"),
				TEXT("valid ECirrovaInheritBool values (0..2)"),
				TEXT("out of range")
			);
		}
		if (static_cast<uint8>(Slot.SteeringType) > 2)
		{
			AddWheelError(
				TEXT("Slot.SteeringType"),
				TEXT("SingleAngle|AngleRatio|Ackermann"),
				FString::Printf(
					TEXT("%u"),
					static_cast<uint32>(static_cast<uint8>(Slot.SteeringType))
				)
			);
		}
		if (!DefIsFiniteVector(Slot.ForceOffsetCm))
		{
			AddWheelError(
				TEXT("Slot.ForceOffsetCm"),
				TEXT("finite vector"),
				DescribeVector(Slot.ForceOffsetCm)
			);
		}
		if (!DefIsFiniteVector(Slot.WheelUpLocal)
			|| !DefIsFiniteVector(Slot.WheelForwardLocal)
			|| !DefIsFiniteVector(Slot.SteeringAxisLocal))
		{
			AddWheelError(
				TEXT("Slot.WheelBasis"),
				TEXT("finite vectors"),
				TEXT("non-finite basis vector")
			);
		}
		else if (Slot.bOverrideWheelBasis)
		{
			if (Slot.WheelUpLocal.Size() <= 1.0e-4f
				|| Slot.WheelForwardLocal.Size() <= 1.0e-4f
				|| Slot.SteeringAxisLocal.Size() <= 1.0e-4f
				|| FVector::CrossProduct(Slot.WheelUpLocal, Slot.WheelForwardLocal).Size() <= 1.0e-4f)
			{
				AddWheelError(
					TEXT("Slot.WheelBasis"),
					TEXT("non-zero, non-parallel WheelUpLocal/WheelForwardLocal/SteeringAxisLocal"),
					TEXT("degenerate basis vectors")
				);
			}
		}
		if (static_cast<uint8>(Slot.bProbeModeInherit) > 2)
		{
			AddWheelError(
				TEXT("Slot.bProbeModeInherit"),
				TEXT("valid ECirrovaInheritBool value (0..2)"),
				FString::Printf(
					TEXT("%u"),
					static_cast<uint32>(static_cast<uint8>(Slot.bProbeModeInherit))
				)
			);
		}
		if (static_cast<uint8>(Slot.ProbeModeOverride) > 2)
		{
			AddWheelError(
				TEXT("Slot.ProbeModeOverride"),
				TEXT("valid wheel probe mode (0..2)"),
				FString::Printf(
					TEXT("%u"),
					static_cast<uint32>(static_cast<uint8>(Slot.ProbeModeOverride))
				)
			);
		}
		if (!FMath::IsFinite(Slot.MaxSlopeAngleOverrideDeg)
			|| Slot.MaxSlopeAngleOverrideDeg < 0.0f || Slot.MaxSlopeAngleOverrideDeg > 90.0f)
		{
			AddWheelError(
				TEXT("Slot.MaxSlopeAngleOverrideDeg"),
				TEXT("[0, 90]"),
				DescribeFloat(Slot.MaxSlopeAngleOverrideDeg)
			);
		}
		if (Slot.ProbeIntervalOverride < -1 || Slot.ProbeIntervalOverride > 1000)
		{
			AddWheelError(
				TEXT("Slot.ProbeIntervalOverride"),
				TEXT("[-1, 1000]"),
				FString::FromInt(Slot.ProbeIntervalOverride)
			);
		}
		if (static_cast<uint8>(Slot.SuspensionForcePointMode) > 2)
		{
			AddWheelError(
				TEXT("Slot.SuspensionForcePointMode"),
				TEXT("WheelCenter|ContactPoint|FixedBodyPoint"),
				FString::Printf(
					TEXT("%u"),
					static_cast<uint32>(static_cast<uint8>(Slot.SuspensionForcePointMode))
				)
			);
		}
		if (!DefIsFiniteVector(Slot.SuspensionForcePointLocalCm))
		{
			AddWheelError(
				TEXT("Slot.SuspensionForcePointLocalCm"),
				TEXT("finite vector"),
				DescribeVector(Slot.SuspensionForcePointLocalCm)
			);
		}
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
				if (!ConvertWorldToChassisLocal(
					Context.ChassisTransform,
					WorldTransform,
					OutLocalPose))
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
				const FCirrovaVehicleSocket& Socket =
					Context.VehicleComponent->Sockets[SocketIndices[0]];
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
			if (!ConvertWorldToChassisLocal(
				Context.ChassisTransform,
				WorldTransform,
				OutLocalPose))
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
			if (!ConvertWorldToChassisLocal(
				Context.ChassisTransform,
				WorldTransform,
				OutLocalPose))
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

	/** 当前资产可用轮稳定标识列表文本。 */
	FString DescribeWheelStableIds(const TArray<FCirrovaWheelConfig>& WheelConfigs)
	{
		TArray<FString> Parts;
		Parts.Reserve(WheelConfigs.Num());
		for (int32 Index = 0; Index < WheelConfigs.Num(); ++Index)
		{
			const FCirrovaWheelConfig& Config = WheelConfigs[Index];
			if (Config.StableId < -1) { continue; }
			const int32 EffectiveId = Config.StableId >= 0 ? Config.StableId : Index;
			Parts.Add(FString::FromInt(EffectiveId));
		}
		if (Parts.IsEmpty()) { return TEXT("[]"); }
		return FString::Printf(TEXT("[%s]"), *FString::Join(Parts, TEXT(", ")));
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

	if (Definition->SchemaVersion != 1)
	{
		AddDiagnostic(
			OutDiagnostics,
			Definition,
			TEXT("Definition.SchemaVersion"),
			TEXT("SchemaVersion"),
			TEXT("1"),
			FString::FromInt(Definition->SchemaVersion),
			TEXT("将 SchemaVersion 设为 1"),
			TEXT("定义 Schema 版本不受支持。")
		);
	}
	if (Definition->ContractVersion < 1)
	{
		AddDiagnostic(
			OutDiagnostics,
			Definition,
			TEXT("Definition.ContractVersion"),
			TEXT("ContractVersion"),
			TEXT(">= 1"),
			FString::FromInt(Definition->ContractVersion),
			TEXT("将 ContractVersion 设为不小于 1 的版本"),
			TEXT("定义契约版本无效。")
		);
	}
	if (Definition->Preset != ECirrovaVehiclePreset::Wheeled)
	{
		AddDiagnostic(
			OutDiagnostics,
			Definition,
			TEXT("Definition.PresetUnsupported"),
			TEXT("Preset"),
			TEXT("Wheeled"),
			DescribePreset(Definition->Preset),
			TEXT("把预设切换为轮式预设或移除不支持的预设值"),
			TEXT("定义预设不受当前编译器支持。")
		);
	}

	TArray<FName> OrderedDeclaredRoles;
	TSet<FName> DeclaredRoleSet;
	if (Definition->RoleDeclarations.IsEmpty())
	{
		AddDiagnostic(
			OutDiagnostics,
			Definition,
			TEXT("Definition.RoleTableEmpty"),
			TEXT("RoleDeclarations"),
			TEXT("at least one role declaration"),
			TEXT("0"),
			TEXT("在定义资产中声明至少一个角色"),
			TEXT("角色声明表为空。")
		);
	}
	for (int32 RoleIndex = 0; RoleIndex < Definition->RoleDeclarations.Num(); ++RoleIndex)
	{
		const FCirrovaRoleDeclaration& Declaration = Definition->RoleDeclarations[RoleIndex];
		const FName RoleNameField = MakeIndexedFieldName(
			TEXT("RoleDeclarations"),
			RoleIndex,
			TEXT("RoleName")
		);
		const FName TypeField = MakeIndexedFieldName(
			TEXT("RoleDeclarations"),
			RoleIndex,
			TEXT("Type")
		);
		if (Declaration.RoleName.IsNone())
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.RoleNameInvalid"),
				RoleNameField,
				TEXT("non-None role name"),
				TEXT("None"),
				TEXT("为角色声明填写非空且唯一的角色名"),
				TEXT("角色声明的角色名为空。")
			);
			continue;
		}
		if (DeclaredRoleSet.Contains(Declaration.RoleName))
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.DuplicateRoleDeclaration"),
				RoleNameField,
				TEXT("unique role name"),
				Declaration.RoleName.ToString(),
				TEXT("移除重复的角色声明或改用唯一角色名"),
				FString::Printf(
					TEXT("角色 %s 存在重复声明。"),
					*Declaration.RoleName.ToString()
				),
				Declaration.RoleName
			);
		}
		else
		{
			DeclaredRoleSet.Add(Declaration.RoleName);
			OrderedDeclaredRoles.Add(Declaration.RoleName);
		}
		if (Declaration.Type != ECirrovaRoleType::Wheel)
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.RoleTypeUnsupported"),
				TypeField,
				TEXT("Wheel"),
				DescribeRoleType(Declaration.Type),
				TEXT("把角色类型设为 Wheel"),
				FString::Printf(
					TEXT("角色 %s 的类型不受支持。"),
					*Declaration.RoleName.ToString()
				),
				Declaration.RoleName
			);
		}
	}

	TArray<int32> EffectiveWheelIds;
	EffectiveWheelIds.Init(INDEX_NONE, Definition->WheelConfigs.Num());
	TMap<int32, int32> WheelIdCounts;
	if (Definition->WheelConfigs.IsEmpty())
	{
		AddDiagnostic(
			OutDiagnostics,
			Definition,
			TEXT("Definition.WheelConfigsEmpty"),
			TEXT("WheelConfigs"),
			TEXT("at least one wheel config"),
			TEXT("0"),
			TEXT("在定义资产中至少配置一个车轮"),
			TEXT("轮配置列表为空。")
		);
	}
	for (int32 WheelIndex = 0; WheelIndex < Definition->WheelConfigs.Num(); ++WheelIndex)
	{
		const FCirrovaWheelConfig& Config = Definition->WheelConfigs[WheelIndex];
		const FName StableIdField = MakeIndexedFieldName(
			TEXT("WheelConfigs"),
			WheelIndex,
			TEXT("StableId")
		);
		if (Config.StableId < -1)
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.WheelStableIdInvalid"),
				StableIdField,
				TEXT(">= -1"),
				FString::FromInt(Config.StableId),
				TEXT("把轮 StableId 设为 -1（使用索引）或非负唯一值"),
				FString::Printf(
					TEXT("轮配置 %d 的稳定标识无效。"),
					WheelIndex
				),
				NAME_None,
				ECirrovaRoleProviderKind::Wheel,
				Config.StableId
			);
		}
		else
		{
			const int32 EffectiveId = Config.StableId >= 0 ? Config.StableId : WheelIndex;
			EffectiveWheelIds[WheelIndex] = EffectiveId;
			int32& Count = WheelIdCounts.FindOrAdd(EffectiveId);
			++Count;
		}
		ValidateWheelConfigFields(
			Definition,
			Config,
			WheelIndex,
			EffectiveWheelIds[WheelIndex],
			OutDiagnostics
		);
	}
	TSet<int32> SeenWheelStableIds;
	for (int32 WheelIndex = 0; WheelIndex < EffectiveWheelIds.Num(); ++WheelIndex)
	{
		const int32 EffectiveId = EffectiveWheelIds[WheelIndex];
		if (EffectiveId == INDEX_NONE) { continue; }
		if (SeenWheelStableIds.Contains(EffectiveId))
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.DuplicateWheelStableId"),
				MakeIndexedFieldName(TEXT("WheelConfigs"), WheelIndex, TEXT("StableId")),
				TEXT("unique wheel stable id"),
				FString::Printf(TEXT("%d (duplicate)"), EffectiveId),
				TEXT("为每个轮配置分配唯一的稳定标识"),
				FString::Printf(
					TEXT("轮配置 %d 的稳定标识 %d 重复。"),
					WheelIndex,
					EffectiveId
				),
				NAME_None,
				ECirrovaRoleProviderKind::Wheel,
				EffectiveId
			);
			continue;
		}
		SeenWheelStableIds.Add(EffectiveId);
	}
	TSet<int32> ValidWheelStableIds;
	for (int32 WheelIndex = 0; WheelIndex < EffectiveWheelIds.Num(); ++WheelIndex)
	{
		const int32 EffectiveId = EffectiveWheelIds[WheelIndex];
		if (EffectiveId == INDEX_NONE) { continue; }
		if (const int32* Count = WheelIdCounts.Find(EffectiveId))
		{
			if (*Count == 1) { ValidWheelStableIds.Add(EffectiveId); }
		}
	}

	TSet<FName> BoundDefaultRoles;
	TSet<FName> SeenBindingRoles;
	for (int32 BindingIndex = 0; BindingIndex < Definition->RoleProviderBindings.Num(); ++BindingIndex)
	{
		const FCirrovaRoleProviderBinding& Binding = Definition->RoleProviderBindings[BindingIndex];
		const FName RoleField = MakeIndexedFieldName(
			TEXT("RoleProviderBindings"),
			BindingIndex,
			TEXT("RoleName")
		);
		const FName KindField = MakeIndexedFieldName(
			TEXT("RoleProviderBindings"),
			BindingIndex,
			TEXT("ProviderKind")
		);
		const FName StableIdField = MakeIndexedFieldName(
			TEXT("RoleProviderBindings"),
			BindingIndex,
			TEXT("StableId")
		);
		if (Binding.RoleName.IsNone())
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.ProviderBindingWithoutDeclaration"),
				RoleField,
				TEXT("declared role name"),
				TEXT("None"),
				TEXT("为默认提供者映射填写已声明的角色名"),
				TEXT("默认提供者映射的角色名为空。"),
				NAME_None,
				Binding.ProviderKind,
				Binding.StableId
			);
		}
		else
		{
			if (!DeclaredRoleSet.Contains(Binding.RoleName))
			{
				AddDiagnostic(
					OutDiagnostics,
					Definition,
					TEXT("Definition.ProviderBindingWithoutDeclaration"),
					RoleField,
					TEXT("declared role name"),
					Binding.RoleName.ToString(),
					TEXT("先声明该角色或修正提供者映射的角色名"),
					FString::Printf(
						TEXT("默认提供者映射引用了未声明的角色 %s。"),
						*Binding.RoleName.ToString()
					),
					Binding.RoleName,
					Binding.ProviderKind,
					Binding.StableId
				);
			}
			if (SeenBindingRoles.Contains(Binding.RoleName))
			{
				AddDiagnostic(
					OutDiagnostics,
					Definition,
					TEXT("Definition.DuplicateProviderBinding"),
					RoleField,
					TEXT("at most one default binding per role"),
					Binding.RoleName.ToString(),
					TEXT("移除同角色多余的默认提供者映射"),
					FString::Printf(
						TEXT("角色 %s 存在多条默认提供者映射。"),
						*Binding.RoleName.ToString()
					),
					Binding.RoleName,
					Binding.ProviderKind,
					Binding.StableId
				);
			}
			else
			{
				SeenBindingRoles.Add(Binding.RoleName);
			}
			if (DeclaredRoleSet.Contains(Binding.RoleName))
			{
				BoundDefaultRoles.Add(Binding.RoleName);
			}
		}
		if (Binding.ProviderKind != ECirrovaRoleProviderKind::Wheel)
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.ProviderKindUnsupported"),
				KindField,
				TEXT("Wheel"),
				DescribeProviderKind(Binding.ProviderKind),
				TEXT("把提供者种类设为 Wheel"),
				FString::Printf(
					TEXT("角色 %s 的提供者种类不受支持。"),
					*Binding.RoleName.ToString()
				),
				Binding.RoleName,
				Binding.ProviderKind,
				Binding.StableId
			);
		}
		if (Binding.StableId < 0 || Binding.StableId > MAX_int32)
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.ProviderStableIdInvalid"),
				StableIdField,
				TEXT("[0, 2147483647]"),
				FString::Printf(TEXT("%lld"), Binding.StableId),
				TEXT("把提供者稳定标识设为非负 32 位整数"),
				FString::Printf(
					TEXT("角色 %s 的提供者稳定标识超出有效范围。"),
					*Binding.RoleName.ToString()
				),
				Binding.RoleName,
				Binding.ProviderKind,
				Binding.StableId
			);
		}
		else if (!ValidWheelStableIds.Contains(static_cast<int32>(Binding.StableId)))
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.ProviderNotInPreset"),
				StableIdField,
				DescribeWheelStableIds(Definition->WheelConfigs),
				FString::Printf(TEXT("%lld"), Binding.StableId),
				TEXT("修正提供者绑定或添加对应稳定标识的轮配置"),
				FString::Printf(
					TEXT("角色 %s 的提供者稳定标识未匹配任何有效轮配置。"),
					*Binding.RoleName.ToString()
				),
				Binding.RoleName,
				Binding.ProviderKind,
				Binding.StableId
			);
		}
	}
	for (const FName& RoleName : OrderedDeclaredRoles)
	{
		if (BoundDefaultRoles.Contains(RoleName)) { continue; }
		AddDiagnostic(
			OutDiagnostics,
			Definition,
			TEXT("Definition.RoleUnbound"),
			TEXT("RoleProviderBindings"),
			TEXT("one default provider binding"),
			TEXT("none"),
			TEXT("在资产默认提供者映射中为该角色添加绑定"),
			FString::Printf(
				TEXT("角色 %s 已声明但没有默认提供者映射。"),
				*RoleName.ToString()
			),
			RoleName
		);
	}

	TSet<int32> SeenAxleStableIds;
	for (int32 AxleIndex = 0; AxleIndex < Definition->Axles.Num(); ++AxleIndex)
	{
		const FCirrovaAxleConfig& Axle = Definition->Axles[AxleIndex];
		const FName StableIdField = MakeIndexedFieldName(
			TEXT("Axles"),
			AxleIndex,
			TEXT("StableId")
		);
		if (Axle.StableId < -1)
		{
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.AxleConfigInvalid"),
				StableIdField,
				TEXT(">= -1"),
				FString::FromInt(Axle.StableId),
				TEXT("把轴 StableId 设为 -1（使用索引）或非负唯一值"),
				FString::Printf(
					TEXT("轴配置 %d 的稳定标识无效。"),
					AxleIndex
				),
				NAME_None,
				ECirrovaRoleProviderKind::Wheel,
				Axle.StableId
			);
		}
		else
		{
			const int32 EffectiveId = Axle.StableId >= 0 ? Axle.StableId : AxleIndex;
			if (SeenAxleStableIds.Contains(EffectiveId))
			{
				AddDiagnostic(
					OutDiagnostics,
					Definition,
					TEXT("Definition.DuplicateAxleStableId"),
					StableIdField,
					TEXT("unique axle stable id"),
					FString::Printf(TEXT("%d (duplicate)"), EffectiveId),
					TEXT("为每个轴配置分配唯一的稳定标识"),
					FString::Printf(
						TEXT("轴配置 %d 的稳定标识 %d 重复。"),
						AxleIndex,
						EffectiveId
					),
					NAME_None,
					ECirrovaRoleProviderKind::Wheel,
					EffectiveId
				);
			}
			else
			{
				SeenAxleStableIds.Add(EffectiveId);
			}
		}
		const FName WheelIndicesField = MakeIndexedFieldName(
			TEXT("Axles"),
			AxleIndex,
			TEXT("WheelIndices")
		);
		const FString ExpectedWheelIndex = Definition->WheelConfigs.IsEmpty()
			? FString(TEXT("valid wheel config index (WheelConfigs is empty)"))
			: FString::Printf(
				TEXT("valid wheel config index in [0, %d]"),
				Definition->WheelConfigs.Num() - 1
			);
		for (int32 Index = 0; Index < Axle.WheelIndices.Num(); ++Index)
		{
			const int32 WheelIndex = Axle.WheelIndices[Index];
			if (WheelIndex < 0) { continue; }
			if (Definition->WheelConfigs.IsValidIndex(WheelIndex)) { continue; }
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.AxleConfigInvalid"),
				WheelIndicesField,
				ExpectedWheelIndex,
				FString::Printf(TEXT("WheelIndices[%d]=%d"), Index, WheelIndex),
				TEXT("修正轴配置中的车轮索引，使其指向已存在的轮配置"),
				FString::Printf(
					TEXT("轴配置 %d 的车轮索引 %d 越界。"),
					AxleIndex,
					WheelIndex
				)
			);
		}
	}

	if (Definition->bUseModuleGraph)
	{
		FString Error;
		if (!Definition->ModuleGraph.Validate(Error))
		{
			const FString Actual = Error.IsEmpty()
				? FString(TEXT("module graph validation failed"))
				: Error;
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.ModuleGraphInvalid"),
				TEXT("ModuleGraph"),
				TEXT("valid module graph document"),
				Actual,
				TEXT("修正模块图节点、端口、参数或接线"),
				TEXT("定义内模块图未通过校验。")
			);
		}
	}

	if (Definition->bUseControlGraph)
	{
		FString Error;
		if (!Definition->ControlGraph.Validate(Error))
		{
			const FString Actual = Error.IsEmpty()
				? FString(TEXT("control graph validation failed"))
				: Error;
			AddDiagnostic(
				OutDiagnostics,
				Definition,
				TEXT("Definition.ControlGraphInvalid"),
				TEXT("ControlGraph"),
				TEXT("valid control graph document"),
				Actual,
				TEXT("修正控制图节点、参数、端口或转移表"),
				TEXT("定义内控制图未通过结构校验。")
			);
		}
		else
		{
			FCirrovaControlGraph TestGraph;
			FString CompileError;
			if (!TestGraph.Compile(Definition->ControlGraph, CompileError))
			{
				const FString Actual = CompileError.IsEmpty()
					? FString(TEXT("control graph compile failed"))
					: CompileError;
				AddDiagnostic(
					OutDiagnostics,
					Definition,
					TEXT("Definition.ControlGraphInvalid"),
					TEXT("ControlGraph"),
					TEXT("compilable control graph document"),
					Actual,
					TEXT("消除未经过 Delay/Memory 的反馈环或修正控制图接线"),
					TEXT("定义内控制图无法编译。")
				);
			}
		}
	}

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
	if (!VehicleComponent) { return false; }

	OutCompiled.RoleDeclarations = Definition->RoleDeclarations;
	OutCompiled.WheelConfigs = Definition->WheelConfigs;
	OutCompiled.Axles = Definition->Axles;
	OutCompiled.DriveLayout = Definition->DriveLayout;
	OutCompiled.bHasModuleGraph = Definition->bUseModuleGraph;
	if (OutCompiled.bHasModuleGraph)
	{
		OutCompiled.ModuleGraph = Definition->ModuleGraph;
	}
	else
	{
		OutCompiled.ModuleGraph = FCirrovaModuleGraphDocument();
	}
	OutCompiled.bHasControlGraph = Definition->bUseControlGraph;
	if (OutCompiled.bHasControlGraph)
	{
		OutCompiled.ControlGraph = Definition->ControlGraph;
	}
	else
	{
		OutCompiled.ControlGraph = FCirrovaControlGraphDocument();
	}

	TSet<FName> DeclaredRoles;
	for (const FCirrovaRoleDeclaration& Declaration : Definition->RoleDeclarations)
	{
		if (!Declaration.RoleName.IsNone())
		{
			DeclaredRoles.Add(Declaration.RoleName);
		}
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
				TEXT("确保实例覆盖条目指向资产中已声明的角色"),
				Binding.RoleName.IsNone()
					? FString(TEXT("实例提供者覆盖的角色名为空。"))
					: FString::Printf(
						TEXT("实例提供者覆盖的角色 %s 未在资产中声明。"),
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
		if (Binding.ProviderKind != ECirrovaRoleProviderKind::Wheel)
		{
			AddDiagnostic(
				OutCompiled.Diagnostics,
				Definition,
				TEXT("Definition.ProviderKindUnsupported"),
				MakeIndexedFieldName(TEXT("RoleProviderBindings"), BindingIndex, TEXT("ProviderKind")),
				TEXT("Wheel"),
				DescribeProviderKind(Binding.ProviderKind),
				TEXT("把提供者种类设为 Wheel"),
				FString::Printf(
					TEXT("实例角色 %s 的提供者种类不受支持。"),
					*Binding.RoleName.ToString()
				),
				Binding.RoleName,
				Binding.ProviderKind,
				Binding.StableId
			);
		}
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
		if (!Binding.RoleName.IsNone()
			&& DeclaredRoles.Contains(Binding.RoleName)
			&& !bDuplicateOverride
			&& !InstanceOverrideMap.Contains(Binding.RoleName))
		{
			InstanceOverrideMap.Add(Binding.RoleName, Binding);
			AcceptedOverrideOrder.Add(Binding.RoleName);
		}
	}

	TArray<FCirrovaRoleProviderBinding> EffectiveBindings;
	TMap<FName, FCirrovaRoleProviderBinding> FinalBindingMap;
	TSet<FName> AddedRoles;
	for (const FCirrovaRoleProviderBinding& AssetBinding : Definition->RoleProviderBindings)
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
	for (const FCirrovaRoleDeclaration& Declaration : Definition->RoleDeclarations)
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
			TEXT("在资产默认映射或实例组件中为该角色提供提供者绑定"),
			FString::Printf(
				TEXT("角色 %s 已声明但没有最终提供者绑定。"),
				*RoleName.ToString()
			),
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
	for (const FCirrovaRoleDeclaration& Declaration : Definition->RoleDeclarations)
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
				FString::Printf(
					TEXT("角色 %s 缺少安装绑定。"),
					*RoleName.ToString()
				),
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
				FString::Printf(
					TEXT("角色 %s 存在多个安装绑定。"),
					*RoleName.ToString()
				),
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
			bool bAlreadyReported = false;
			for (const FCirrovaDefinitionDiagnostic& Existing : OutCompiled.Diagnostics)
			{
				if (Existing.Code == FName(TEXT("Definition.ProviderNotInPreset"))
					&& Existing.RoleName == RoleName
					&& Existing.ProviderStableId == FinalBinding->StableId)
				{
					bAlreadyReported = true;
					break;
				}
			}
			if (!bAlreadyReported)
			{
				AddDiagnostic(
					OutCompiled.Diagnostics,
					Definition,
					TEXT("Definition.ProviderNotInPreset"),
					TEXT("ProviderStableId"),
					DescribeWheelStableIds(OutCompiled.WheelConfigs),
					FString::Printf(TEXT("%lld"), FinalBinding->StableId),
					TEXT("修正提供者绑定或添加对应稳定标识的轮配置"),
					FString::Printf(
						TEXT("角色 %s 的提供者稳定标识 %lld 未匹配任何轮配置。"),
						*RoleName.ToString(),
						FinalBinding->StableId
					),
					RoleName,
					FinalBinding->ProviderKind,
					FinalBinding->StableId
				);
			}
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
				TEXT("为共享同一轮配置的角色提供一致安装位姿或为每个角色分配独立轮配置"),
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

	for (int32 ConfigIndex = 0; ConfigIndex < OutCompiled.WheelConfigs.Num(); ++ConfigIndex)
	{
		if (ConfigBound.IsValidIndex(ConfigIndex) && ConfigBound[ConfigIndex]) { continue; }
		const FCirrovaWheelConfig& Config = OutCompiled.WheelConfigs[ConfigIndex];
		const int32 EffectiveId = Config.StableId >= 0 ? Config.StableId : ConfigIndex;
		AddDiagnostic(
			OutCompiled.Diagnostics,
			Definition,
			TEXT("Definition.WheelConfigUnused"),
			MakeIndexedFieldName(TEXT("WheelConfigs"), ConfigIndex),
			TEXT("bound by at least one role provider"),
			TEXT("unbound"),
			TEXT("移除未使用轮配置或为角色绑定其稳定标识"),
			FString::Printf(
				TEXT("轮配置 %d（稳定标识 %d）未被任何角色绑定。"),
				ConfigIndex,
				EffectiveId
			),
			NAME_None,
			ECirrovaRoleProviderKind::Wheel,
			EffectiveId
		);
	}

	OutCompiled.ContentSignature = ComputeContentSignature(OutCompiled);
	return !HasError(OutCompiled.Diagnostics);
}
