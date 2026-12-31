#include "CirrovaTestScenarios.h"

#include "CirrovaModule.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaModuleRegistry.h"

namespace
{
	constexpr uint32 T33EffectorMask = 1u << static_cast<uint32>(CirrovaContainer::EExecutionClass::Effector);

	class FT33NoopExecutor final : public FCirrovaModuleExecutor
	{
	public:
		virtual void PreSolve(const FCirrovaModuleContext&, FCirrovaCommandBuffer&) override {}
	};

	FCirrovaModeSchema MakeT33Mode(const uint32 ModeId, const int32 Priority, const uint64 RequiredCapabilities)
	{
		FCirrovaModeSchema Mode;
		Mode.ModeId = ModeId;
		Mode.Priority = Priority;
		Mode.ClassMask = T33EffectorMask;
		Mode.RequiredCapabilities = RequiredCapabilities;
		Mode.RequiredPorts.Add(0);
		return Mode;
	}

	FCirrovaModuleFactory MakeT33Factory()
	{
		return [](const FCirrovaModuleConfig&) -> TUniquePtr<FCirrovaModuleExecutor>
		{
			return MakeUnique<FT33NoopExecutor>();
		};
	}

	FCirrovaTestModuleConfig MakeBalloonConfig(const int64 StableId)
	{
		FCirrovaTestModuleConfig Config;
		Config.TypeId = TEXT("Balloon");
		Config.StableId = StableId;
		Config.Parameters.Add(TEXT("LiftN"), 6000.0f);
		return Config;
	}

	/** 模块描述符元数据、能力驱动模式解析与参数 schema 校验。 */
	class FT33ModuleSchemaScenario final : public FCirrovaTestScenario
	{
	public:
		FT33ModuleSchemaScenario() : FCirrovaTestScenario(TEXT("T33"), 15.0f) {}

	private:
		bool bRan = false;
		bool bRegisteredTestTypes = false;

		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			FCirrovaTestVehicleSetup Setup;
			Setup.bEnableAerodynamics = false;
			Setup.bUseNativeSuspension = false;
			Setup.ChassisMassKg = 1000.0f;
			const FTransform Pose(Harness.GetTestOrigin() + FVector(0, 0, 5000));
			ACirrovaTestVehicle* Rig = Harness.SpawnVehicle(Pose, Setup);
			if (!Rig || !Rig->GetChassis() || !Rig->GetVehicleComponent())
			{
				Fail(TEXT("Could not spawn T33 vehicle"));
				return;
			}
			Rig->GetChassis()->SetEnableGravity(false);
			Rig->ZeroMotion();
			Rig->KeepAwake();
			Harness.SetVehicleLabel(0, TEXT("schema_test"));
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (bRan) { return; }
			if (Elapsed < 0.25f || Harness.GetRegisteredVehicleCount() != 1) { return; }
			ACirrovaTestVehicle* Rig = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* Component = IsValid(Rig) ? Rig->GetVehicleComponent() : nullptr;
			if (!Component) { return; }
			bRan = true;
			RunChecks(*Component);
			Complete(TEXT("模块描述符、能力模式解析与参数 schema 校验通过"));
		}

		void RegisterTestTypes()
		{
			if (bRegisteredTestTypes) { return; }
			bRegisteredTestTypes = true;
			FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
			if (Registry.IsRegistered(FName(TEXT("T33DualMode")))) { return; }

			FCirrovaModuleTypeDescriptor Dual = FCirrovaModuleTypeDescriptor::SignalEffector(
				FName(TEXT("T33DualMode")), 9001);
			Dual.Modes.Reset();
			Dual.Modes.Add(MakeT33Mode(1, 0, 0));
			Dual.Modes.Add(MakeT33Mode(3, 10, CirrovaHostCapability::EffectorImpulse));
			AddCheck(Registry.Register(Dual, MakeT33Factory()), TEXT("Failed to register T33DualMode"));

			FCirrovaModuleTypeDescriptor Ambiguous = FCirrovaModuleTypeDescriptor::SignalEffector(
				FName(TEXT("T33Ambiguous")), 9002);
			Ambiguous.Modes.Reset();
			Ambiguous.Modes.Add(MakeT33Mode(10, 0, 0));
			Ambiguous.Modes.Add(MakeT33Mode(11, 0, 0));
			AddCheck(Registry.Register(Ambiguous, MakeT33Factory()), TEXT("Failed to register T33Ambiguous"));

			FCirrovaModuleTypeDescriptor Unresolved = FCirrovaModuleTypeDescriptor::SignalEffector(
				FName(TEXT("T33Unresolved")), 9003);
			Unresolved.Modes.Reset();
			Unresolved.Modes.Add(MakeT33Mode(20, 0, CirrovaHostCapability::EffectorImpulse));
			AddCheck(Registry.Register(Unresolved, MakeT33Factory()), TEXT("Failed to register T33Unresolved"));
		}

		void CheckDescriptors()
		{
			FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
			FCirrovaModuleTypeDescriptor Balloon;
			const bool bBalloon = Registry.GetDescriptor(FName(TEXT("Balloon")), Balloon);
			AddCheck(bBalloon, TEXT("Balloon descriptor missing"));
			if (bBalloon)
			{
				AddCheck(Balloon.Ports.Num() == 1,
					FString::Printf(TEXT("Balloon ports=%d, expected 1"), Balloon.Ports.Num()));
				if (Balloon.Ports.Num() == 1)
				{
					const FCirrovaPortSchema& Port = Balloon.Ports[0];
					AddCheck(Port.Domain == CirrovaContainer::EDomain::SignalScalar
						&& Port.Direction == CirrovaContainer::EDirection::Input
						&& Port.MaxConnections == 1,
						TEXT("Balloon port 0 must be a single-capacity scalar signal input"));
				}
				AddCheck(Balloon.Modes.Num() == 1,
					FString::Printf(TEXT("Balloon modes=%d, expected 1"), Balloon.Modes.Num()));
				if (Balloon.Modes.Num() == 1)
				{
					const FCirrovaModeSchema& Mode = Balloon.Modes[0];
					AddCheck(Mode.ModeId == 1, FString::Printf(TEXT("Balloon mode id %u, expected 1"), Mode.ModeId));
					AddCheck(Mode.RequiredPorts.Contains(0), TEXT("Balloon mode 1 does not require port 0"));
					AddCheck((Mode.RequiredCapabilities & CirrovaHostCapability::EffectorForce) != 0,
						TEXT("Balloon mode 1 does not require EffectorForce"));
				}
				AddCheck(Balloon.Parameters.Num() == 1,
					FString::Printf(TEXT("Balloon parameters=%d, expected 1"), Balloon.Parameters.Num()));
			}

			FCirrovaParameterSchema Lift;
			const bool bLift = Registry.GetParameterSchema(
				FName(TEXT("Balloon")), FName(TEXT("LiftN")), Lift);
			AddCheck(bLift, TEXT("Balloon LiftN schema missing"));
			if (bLift)
			{
				AddCheck(Lift.Type == ECirrovaParameterType::Float, TEXT("Balloon LiftN type is not float"));
				AddCheck(Lift.DefaultValue == 0.0f, TEXT("Balloon LiftN default is not 0"));
				AddCheck(Lift.MinValue == 0.0f, TEXT("Balloon LiftN minimum is not 0"));
				AddCheck(FMath::IsNearlyEqual(Lift.MaxValue, 1.0e7f), TEXT("Balloon LiftN maximum is not 1e7"));
				AddCheck(Lift.Unit == TEXT("N"), TEXT("Balloon LiftN unit is not N"));
				AddMetric(TEXT("balloon_lift_default_n"), Lift.DefaultValue);
				AddMetric(TEXT("balloon_lift_max_n"), Lift.MaxValue);
			}
			FCirrovaParameterSchema Unknown;
			AddCheck(!Registry.GetParameterSchema(FName(TEXT("Balloon")), FName(TEXT("Bogus")), Unknown),
				TEXT("Unknown Balloon parameter resolved"));

			FCirrovaModuleTypeDescriptor InvalidGraphId =
				FCirrovaModuleTypeDescriptor::SignalEffector(FName(TEXT("T33Invalid")), 0);
			AddCheck(!Registry.Register(InvalidGraphId, MakeT33Factory()),
				TEXT("Descriptor with GraphTypeId 0 was accepted"));
			FCirrovaModuleTypeDescriptor BadRange =
				FCirrovaModuleTypeDescriptor::SignalEffector(FName(TEXT("T33BadRange")), 9010);
			BadRange.Parameters.Add(FCirrovaParameterSchema(
				FName(TEXT("Bad")), 5.0f, 0.0f, 1.0f));
			AddCheck(!Registry.Register(BadRange, MakeT33Factory()),
				TEXT("Descriptor with default outside range was accepted"));
			FCirrovaModuleTypeDescriptor DuplicateBalloon =
				FCirrovaModuleTypeDescriptor::SignalEffector(FName(TEXT("Balloon")), 9999);
			AddCheck(!Registry.Register(DuplicateBalloon, MakeT33Factory()),
				TEXT("Duplicate module type registration was accepted"));
			FCirrovaModuleTypeDescriptor BalloonAfterDuplicates;
			AddCheck(Registry.GetDescriptor(FName(TEXT("Balloon")), BalloonAfterDuplicates)
				&& BalloonAfterDuplicates.GraphTypeId == 3,
				TEXT("Failed registrations damaged existing Balloon descriptor"));

			FCirrovaModuleTypeDescriptor Firework;
			AddCheck(Registry.GetDescriptor(FName(TEXT("Firework")), Firework), TEXT("Firework descriptor missing"));
			AddCheck(Firework.Parameters.Num() == 4,
				FString::Printf(TEXT("Firework parameters=%d, expected 4"), Firework.Parameters.Num()));

			FCirrovaModuleTypeDescriptor Umbrella;
			AddCheck(Registry.GetDescriptor(FName(TEXT("Umbrella")), Umbrella), TEXT("Umbrella descriptor missing"));
			AddCheck(Umbrella.Parameters.Num() == 2,
				FString::Printf(TEXT("Umbrella parameters=%d, expected 2"), Umbrella.Parameters.Num()));
			FCirrovaParameterSchema DragArea;
			FCirrovaParameterSchema AirDensity;
			const bool bDrag = Registry.GetParameterSchema(
				FName(TEXT("Umbrella")), FName(TEXT("DragAreaM2")), DragArea);
			const bool bAir = Registry.GetParameterSchema(
				FName(TEXT("Umbrella")), FName(TEXT("AirDensityKgM3")), AirDensity);
			AddCheck(bDrag && FMath::IsNearlyEqual(DragArea.DefaultValue, 1.0f),
				TEXT("Umbrella DragAreaM2 default is not 1.0"));
			AddCheck(bAir && FMath::IsNearlyEqual(AirDensity.DefaultValue, 1.225f),
				TEXT("Umbrella AirDensityKgM3 default is not 1.225"));
			if (bDrag) { AddMetric(TEXT("umbrella_drag_area_default_m2"), DragArea.DefaultValue); }
			if (bAir) { AddMetric(TEXT("umbrella_air_density_default_kg_m3"), AirDensity.DefaultValue); }
		}

		void CheckDescriptorSync(UCirrovaVehicleComponent& Component)
		{
			FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
			FCirrovaTestModuleConfig Dual;
			Dual.TypeId = TEXT("T33DualMode");
			Dual.StableId = 101;
			FString Error;
			const bool bDualAccepted = Component.TrySetModuleGraph(MakeModuleGraphFromConfigs({Dual}), Error);
			AddCheck(bDualAccepted, TEXT("Dual-mode module rejected: ") + Error);

			uint32 ModeId = 0;
			uint32 ClassMask = 0;
			AddCheck(Component.GetModuleExecutionMode(101, ModeId, ClassMask),
				TEXT("Dual-mode module 101 missing from accepted plan"));
			AddCheck(ModeId == 1, FString::Printf(TEXT("Default capabilities selected mode %u, expected 1"), ModeId));
			AddCheck(ClassMask == T33EffectorMask,
				FString::Printf(TEXT("Dual-mode mask %u, expected %u"), ClassMask, T33EffectorMask));
			AddMetric(TEXT("dual_fallback_mode"), ModeId);

			const uint64 Saved = Registry.GetHostCapabilities();
			Registry.SetHostCapabilities(Saved | CirrovaHostCapability::EffectorImpulse);
			FString CapabilityError;
			const bool bPremiumAccepted = Component.TrySetModuleGraph(MakeModuleGraphFromConfigs({Dual}), CapabilityError);
			Registry.SetHostCapabilities(Saved);
			AddCheck(bPremiumAccepted, TEXT("Premium capability submission rejected: ") + CapabilityError);
			if (bPremiumAccepted)
			{
				uint32 PremiumMode = 0;
				uint32 PremiumMask = 0;
				AddCheck(Component.GetModuleExecutionMode(101, PremiumMode, PremiumMask),
					TEXT("Dual-mode module 101 missing after capability switch"));
				AddCheck(PremiumMode == 3,
					FString::Printf(TEXT("EffectorImpulse selected mode %u, expected 3"), PremiumMode));
				AddCheck(PremiumMask == T33EffectorMask,
					FString::Printf(TEXT("Premium mask %u, expected %u"), PremiumMask, T33EffectorMask));
				AddMetric(TEXT("dual_premium_mode"), PremiumMode);
			}

			FString RestoreError;
			const bool bRestored = Component.TrySetModuleGraph(MakeModuleGraphFromConfigs({Dual}), RestoreError);
			AddCheck(bRestored, TEXT("Fallback resubmission rejected: ") + RestoreError);
			uint32 RestoredMode = 0;
			uint32 RestoredMask = 0;
			AddCheck(Component.GetModuleExecutionMode(101, RestoredMode, RestoredMask)
				&& RestoredMode == 1 && RestoredMask == T33EffectorMask,
				FString::Printf(TEXT("Restored mode %u/%u, expected 1/%u"),
					RestoredMode, RestoredMask, T33EffectorMask));

			FCirrovaTestModuleConfig Ambiguous;
			Ambiguous.TypeId = TEXT("T33Ambiguous");
			Ambiguous.StableId = 102;
			FString AmbiguousError;
			AddCheck(!Component.TrySetModuleGraph(MakeModuleGraphFromConfigs({Ambiguous}), AmbiguousError) && !AmbiguousError.IsEmpty(),
				TEXT("Ambiguous modes should fail with a reason"));
			uint32 AfterAmbiguousMode = 0;
			uint32 AfterAmbiguousMask = 0;
			AddCheck(Component.GetModuleExecutionMode(101, AfterAmbiguousMode, AfterAmbiguousMask)
				&& AfterAmbiguousMode == 1 && AfterAmbiguousMask == T33EffectorMask,
				TEXT("Ambiguous rejection changed the accepted module"));

			FCirrovaTestModuleConfig Unresolved;
			Unresolved.TypeId = TEXT("T33Unresolved");
			Unresolved.StableId = 103;
			FString UnresolvedError;
			AddCheck(!Component.TrySetModuleGraph(MakeModuleGraphFromConfigs({Unresolved}), UnresolvedError) && !UnresolvedError.IsEmpty(),
				TEXT("Unresolved mode should fail with a reason"));
			AddCheck(UnresolvedError.Contains(TEXT("模式")),
				TEXT("Unresolved mode error did not surface container error: ") + UnresolvedError);
			uint32 AfterUnresolvedMode = 0;
			uint32 AfterUnresolvedMask = 0;
			AddCheck(Component.GetModuleExecutionMode(101, AfterUnresolvedMode, AfterUnresolvedMask)
				&& AfterUnresolvedMode == 1 && AfterUnresolvedMask == T33EffectorMask,
				TEXT("Unresolved rejection changed the accepted module"));
		}

		void CheckParameterValidation(UCirrovaVehicleComponent& Component)
		{
			FCirrovaModuleRegistry& Registry = FCirrovaModuleRegistry::Get();
			const FCirrovaTestModuleConfig Balloon = MakeBalloonConfig(201);
			FString Error;
			const bool bBalloonAccepted = Component.TrySetModuleGraph(MakeModuleGraphFromConfigs({Balloon}), Error);
			AddCheck(bBalloonAccepted, TEXT("Balloon with LiftN=6000 rejected: ") + Error);
			uint32 ModeId = 0;
			uint32 ClassMask = 0;
			AddCheck(Component.GetModuleExecutionMode(201, ModeId, ClassMask)
				&& ModeId == 1 && ClassMask == T33EffectorMask,
				FString::Printf(TEXT("Balloon 201 mode %u/%u, expected 1/%u"),
					ModeId, ClassMask, T33EffectorMask));

			const auto ExpectRejected = [&](const FCirrovaTestModuleConfig& Bad, const TCHAR* Label)
			{
				FString RejectError;
				const bool bAccepted = Component.TrySetModuleGraph(MakeModuleGraphFromConfigs({Bad}), RejectError);
				AddCheck(!bAccepted && !RejectError.IsEmpty(),
					FString::Printf(TEXT("%s: expected rejection with a reason"), Label));
				TUniquePtr<FCirrovaModuleExecutor> Created = Registry.Create(Bad.ToConfig());
				AddCheck(!Created.IsValid(),
					FString::Printf(TEXT("%s: Registry.Create accepted invalid parameters"), Label));
				uint32 KeptMode = 0;
				uint32 KeptMask = 0;
				AddCheck(Component.GetModuleExecutionMode(201, KeptMode, KeptMask)
					&& KeptMode == 1 && KeptMask == T33EffectorMask,
					FString::Printf(TEXT("%s: rejection changed accepted module 201"), Label));
			};

			FCirrovaTestModuleConfig UnknownKey = MakeBalloonConfig(201);
			UnknownKey.Parameters.Add(TEXT("Bogus"), 1.0f);
			ExpectRejected(UnknownKey, TEXT("unknown Balloon parameter"));

			FCirrovaTestModuleConfig OutOfRange;
			OutOfRange.TypeId = TEXT("Balloon");
			OutOfRange.StableId = 201;
			OutOfRange.Parameters.Add(TEXT("LiftN"), 2.0e7f);
			ExpectRejected(OutOfRange, TEXT("out-of-range Balloon LiftN"));

			FCirrovaTestModuleConfig NonFinite;
			NonFinite.TypeId = TEXT("Balloon");
			NonFinite.StableId = 201;
			NonFinite.Parameters.Add(TEXT("LiftN"), FMath::Sqrt(-1.0f));
			ExpectRejected(NonFinite, TEXT("non-finite Balloon LiftN"));

			FCirrovaTestModuleConfig Empty;
			Empty.TypeId = TEXT("Balloon");
			Empty.StableId = 203;
			FString MissingError;
			const bool bEmptyAccepted = Component.TrySetModuleGraph(MakeModuleGraphFromConfigs({Empty}), MissingError);
			AddCheck(bEmptyAccepted,
				TEXT("Balloon with missing LiftN rejected: ") + MissingError);
			TUniquePtr<FCirrovaModuleExecutor> CreatedEmpty = Registry.Create(Empty.ToConfig());
			AddCheck(CreatedEmpty.IsValid(), TEXT("Registry.Create rejected missing-parameter config"));
			uint32 EmptyMode = 0;
			uint32 EmptyMask = 0;
			AddCheck(Component.GetModuleExecutionMode(203, EmptyMode, EmptyMask)
				&& EmptyMode == 1 && EmptyMask == T33EffectorMask,
				FString::Printf(TEXT("Balloon 203 mode %u/%u, expected 1/%u"),
					EmptyMode, EmptyMask, T33EffectorMask));
			FString ValidateError;
			const bool bEmptyValid = Registry.ValidateConfig(Empty.ToConfig(), ValidateError);
			AddCheck(bEmptyValid,
				TEXT("Registry rejected missing-parameter config: ") + ValidateError);

			FCirrovaTestModuleConfig Invalid = MakeBalloonConfig(203);
			Invalid.Parameters.Add(TEXT("Bogus"), 1.0f);
			FString InvalidError;
			AddCheck(!Registry.ValidateConfig(Invalid.ToConfig(), InvalidError) && !InvalidError.IsEmpty(),
				TEXT("Registry accepted a config with an unknown parameter"));
		}

		void CheckGraphDocument(UCirrovaVehicleComponent& Component)
		{
			FCirrovaModuleGraphDocument Doc;
			Doc.AssemblyId = 433;
			FCirrovaGraphSource& Source = Doc.Sources.AddDefaulted_GetRef();
			Source.StableId = 4001;
			Source.Channel = TEXT("T33Boost");
			FCirrovaGraphModule& Module = Doc.Modules.AddDefaulted_GetRef();
			Module.StableId = 4002;
			Module.TypeId = TEXT("Balloon");
			Module.Parameters.Add(TEXT("LiftN"), 6000.0f);
			Module.Parameters.Add(TEXT("Bogus"), 1.0f);
			FCirrovaGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
			Edge.StableId = 4003;
			Edge.Source.NodeId = 4001;
			Edge.Source.Port = CirrovaModuleGraph::SourcePort;
			Edge.Target.NodeId = 4002;
			Edge.Target.Port = FName(TEXT("Trigger"));

			FString DocError;
			AddCheck(!Doc.Validate(DocError) && !DocError.IsEmpty(),
				TEXT("Graph document with unknown parameter should fail validation"));
			Module.Parameters.Remove(FName(TEXT("Bogus")));
			DocError.Reset();
			const bool bDocValid = Doc.Validate(DocError);
			AddCheck(bDocValid, TEXT("Graph document validation failed: ") + DocError);
			FString GraphError;
			const bool bGraphAccepted = Component.TrySetModuleGraph(Doc, GraphError);
			AddCheck(bGraphAccepted, TEXT("Graph document rejected: ") + GraphError);
			uint32 ModeId = 0;
			uint32 ClassMask = 0;
			AddCheck(Component.GetModuleExecutionMode(4002, ModeId, ClassMask)
				&& ModeId == 1 && ClassMask == T33EffectorMask,
				FString::Printf(TEXT("Graph Balloon mode %u/%u, expected 1/%u"),
					ModeId, ClassMask, T33EffectorMask));
		}

		void RunChecks(UCirrovaVehicleComponent& Component)
		{
			RegisterTestTypes();
			CheckDescriptors();
			CheckDescriptorSync(Component);
			CheckParameterValidation(Component);
			CheckGraphDocument(Component);
			AddMetric(TEXT("registered_test_types"), 3);
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateModuleSchemaScenario(const FString& Name)
{
	if (Name == TEXT("T33")) { return MakeUnique<FT33ModuleSchemaScenario>(); }
	return nullptr;
}
