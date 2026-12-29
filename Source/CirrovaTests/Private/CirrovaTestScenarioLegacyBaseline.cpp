#include "CirrovaTestScenarios.h"

#include "CirrovaPhysicsAdapter.h"
#include "CirrovaVehicleTelemetry.h"
#include "Components/PrimitiveComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Actor.h"
#include "HAL/PlatformMemory.h"
#include "HAL/PlatformProperties.h"
#include "Misc/App.h"
#include "Misc/Build.h"
#include "Misc/DateTime.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Policies/PrettyJsonPrintPolicy.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"

namespace
{
#pragma region 旧车基线常量
	// 固定控制输入：跨构建保持同一驱动/转向/制动工况。
	constexpr float StraightThrottle = 0.6f;
	constexpr float StraightSteering = 0.0f;
	constexpr float StraightBrake = 0.0f;
	constexpr float SteeringThrottle = 0.4f;
	constexpr float SteeringSteering = 0.5f;
	constexpr float SteeringBrake = 0.0f;
	constexpr float BrakingThrottle = 0.0f;
	constexpr float BrakingSteering = 0.0f;
	constexpr float BrakingBrake = 0.8f;
	constexpr int32 DriveGear = 1;

	// 阶段时长（秒）：总和远小于 20 s 超时。
	constexpr float SettleSeconds = 0.5f;
	constexpr float StraightSeconds = 1.2f;
	constexpr float SteeringSeconds = 1.0f;
	constexpr float BrakingSeconds = 0.8f;
	constexpr float AirborneSeconds = 0.3f;
	constexpr float RebuildSeconds = 0.5f;

	constexpr int32 FixtureWheelCount = 4;
	constexpr int32 FixtureStableIds[FixtureWheelCount] = {101, 102, 103, 104};
	constexpr int32 AirStableIds[FixtureWheelCount] = {201, 202, 203, 204};

	// 物理数值断言容差：按固定输入与 60 Hz 协议下的可观测变化设定，不作“接近零”比较。
	constexpr float StraightMinForwardDisplacementM = 0.15f;
	constexpr float StraightMinForwardSpeedMps = 0.2f;
	constexpr float StraightMinWheelAngleDeltaRad = 0.1f;
	constexpr float GroundContactFractionMin = 0.8f;
	constexpr float SteeringMinFrontAngleDeg = 1.0f;
	constexpr float SteeringMaxRearAngleDeg = 0.2f;
	constexpr float SteeringMinHeadingDeltaDeg = 0.5f;
	constexpr float SteeringMinLateralDisplacementM = 0.01f;
	constexpr float BrakingMinSpeedDropMps = 0.05f;
	constexpr float BrakingMinTorqueCapacityNm = 1.0f;
#pragma endregion

#pragma region 数据结构

	struct FWheelConfigRecord
	{
		int32 StableId = -1;
		FVector MountLocation = FVector::ZeroVector;
		bool bSteerable = false;
		float Radius = 0.0f;
	};

	struct FModuleConfigRecord
	{
		FName TypeId;
		int64 StableId = 0;
		FName TriggerChannel;
	};

	struct FVehicleSnapshot
	{
		TWeakObjectPtr<AActor> Actor;
		TWeakObjectPtr<UCirrovaVehicleComponent> Component;
		FString Source;
		FString ActorName;
		FString ActorClass;
		FString RootName;
		FString RootClass;
		float RootMassKg = 0.0f;
		bool bRootSimulatingPhysics = false;
		FString CollisionEnabled;
		int32 CollisionObjectType = 0;
		int32 ResponseWorldStatic = 0;
		int32 ResponseWorldDynamic = 0;
		int32 ResponsePawn = 0;
		int32 ResponseVehicle = 0;
		FString ComponentName;
		FString ComponentClass;
		int32 WheelConfigCount = 0;
		TArray<FWheelConfigRecord> WheelConfigs;
		TArray<int32> RuntimeWheelStableIds;
		int32 RuntimeWheelStateCount = 0;
		int32 VisualBindingCount = 0;
		TArray<FString> VisualTargetKeys;
		uint64 SettingsHash = 0;
		FString SettingsJson;
		int32 ModuleCount = 0;
		TArray<FModuleConfigRecord> Modules;
		bool bModuleGraphSaved = false;
		FString ModuleGraphJson;
		FString ModuleGraphError;
		bool bHasControlGraph = false;
		bool bControlGraphSaved = false;
		FString ControlGraphJson;
		FString ControlGraphError;
		int64 AppliedModuleRevision = 0;
		bool bEnableNetworkPhysicsPrediction = false;
		bool bNetworkPredictionActive = false;
		bool bTelemetryValid = false;
		float TelemetrySpeedKmh = 0.0f;
		int32 TelemetryGear = 0;
		bool bTelemetryReversing = false;
		float TelemetryEngineRPM = 0.0f;
		float TelemetryEngineMaxRPM = 0.0f;
		float TelemetryEngineTorque = 0.0f;
		float TelemetryClutchEngagement = 0.0f;
		float TelemetryTCSModulation = 0.0f;
		int32 TelemetryWheelCount = 0;
		bool bTelemetryGrounded = false;
		int32 TelemetrySlippingWheelCount = 0;
		bool bTelemetryWheelSlip = false;
		int64 TelemetryModuleRevision = 0;
		FVector TelemetryEffectiveGravity = FVector::ZeroVector;
	};

	struct FRecordedEvent
	{
		double Time = 0.0;
		FString Type;
		int32 Index = -1;
		int64 StableId = 0;
		bool bValue = false;
	};

#pragma endregion

#pragma region 通用辅助

	FString FormatIdList(const TArray<int32>& Ids)
	{
		FString Text;
		for (int32 Index = 0; Index < Ids.Num(); ++Index)
		{
			if (Index > 0) { Text += TEXT(","); }
			Text += FString::FromInt(Ids[Index]);
		}
		return Text;
	}

	bool ExactVectorEqual(const FVector& A, const FVector& B)
	{
		return A.X == B.X && A.Y == B.Y && A.Z == B.Z;
	}

	FString CollisionEnabledText(const ECollisionEnabled::Type Type)
	{
		switch (Type)
		{
		case ECollisionEnabled::NoCollision: return TEXT("NoCollision");
		case ECollisionEnabled::QueryOnly: return TEXT("QueryOnly");
		case ECollisionEnabled::PhysicsOnly: return TEXT("PhysicsOnly");
		case ECollisionEnabled::QueryAndPhysics: return TEXT("QueryAndPhysics");
		default: return FString::Printf(TEXT("Unknown(%d)"), static_cast<int32>(Type));
		}
	}

	FString BuildConfigurationText(const EBuildConfiguration Configuration)
	{
		switch (Configuration)
		{
		case EBuildConfiguration::Debug: return TEXT("Debug");
		case EBuildConfiguration::DebugGame: return TEXT("DebugGame");
		case EBuildConfiguration::Development: return TEXT("Development");
		case EBuildConfiguration::Shipping: return TEXT("Shipping");
		case EBuildConfiguration::Test: return TEXT("Test");
		default: return FString::Printf(TEXT("Unknown(%d)"), static_cast<int32>(Configuration));
		}
	}

	TArray<int32> GroundFixtureStableIds()
	{
		return {FixtureStableIds[0], FixtureStableIds[1], FixtureStableIds[2], FixtureStableIds[3]};
	}

	TArray<int32> AirFixtureStableIds()
	{
		return {AirStableIds[0], AirStableIds[1], AirStableIds[2], AirStableIds[3]};
	}

	float SampleSpeedMps(const FCirrovaTestVehicleSample* Sample)
	{
		return Sample ? static_cast<float>(Sample->Velocity.Size() * 0.01) : 0.0f;
	}

	float WheelContactFraction(
		const TArray<FCirrovaTestVehicleSample>& Samples,
		const int32 WheelIndex,
		const double Start,
		const double End
	)
	{
		int32 Count = 0;
		int32 Contact = 0;
		for (const FCirrovaTestVehicleSample& Sample : Samples)
		{
			if (Sample.Time < Start || Sample.Time > End || !Sample.Wheels.IsValidIndex(WheelIndex)) { continue; }
			++Count;
			if (Sample.Wheels[WheelIndex].bInContact) { ++Contact; }
		}
		return Count > 0 ? static_cast<float>(Contact) / static_cast<float>(Count) : 0.0f;
	}

	bool WindowAllFinite(
		const TArray<FCirrovaTestVehicleSample>& Samples,
		const double Start,
		const double End,
		int32& OutCount
	)
	{
		OutCount = 0;
		bool bAllFinite = true;
		for (const FCirrovaTestVehicleSample& Sample : Samples)
		{
			if (Sample.Time < Start || Sample.Time > End) { continue; }
			++OutCount;
			bAllFinite &= Sample.IsFinite();
		}
		return bAllFinite;
	}

	float WindowMaxBrakeTorqueCapacity(
		const TArray<FCirrovaTestVehicleSample>& Samples,
		const double Start,
		const double End
	)
	{
		float MaxCapacity = 0.0f;
		for (const FCirrovaTestVehicleSample& Sample : Samples)
		{
			if (Sample.Time < Start || Sample.Time > End) { continue; }
			for (const FCirrovaWheelState& Wheel : Sample.Wheels)
			{
				if (FMath::IsFinite(Wheel.BrakeTorqueCapacity))
				{
					MaxCapacity = FMath::Max(MaxCapacity, FMath::Abs(Wheel.BrakeTorqueCapacity));
				}
			}
		}
		return MaxCapacity;
	}

	float HeadingDeltaDeg(const FQuat& From, const FQuat& To)
	{
		const FVector FromForward = From.GetForwardVector();
		const FVector ToForward = To.GetForwardVector();
		const float CrossZ = static_cast<float>(FVector::CrossProduct(FromForward, ToForward).Z);
		const float Dot = static_cast<float>(FVector::DotProduct(FromForward, ToForward));
		return FMath::RadiansToDegrees(FMath::Atan2(CrossZ, Dot));
	}

#pragma endregion

#pragma region JSON 辅助

	TSharedPtr<FJsonObject> MakeVectorJson(const FVector& Vector)
	{
		const TSharedPtr<FJsonObject> Object = MakeShared<FJsonObject>();
		Object->SetNumberField(TEXT("x"), Vector.X);
		Object->SetNumberField(TEXT("y"), Vector.Y);
		Object->SetNumberField(TEXT("z"), Vector.Z);
		return Object;
	}

	TSharedPtr<FJsonObject> MakeInputsJson(
		const float Throttle,
		const float Steering,
		const float Brake,
		const int32 Gear
	)
	{
		const TSharedPtr<FJsonObject> Inputs = MakeShared<FJsonObject>();
		Inputs->SetNumberField(TEXT("throttle"), Throttle);
		Inputs->SetNumberField(TEXT("steering"), Steering);
		Inputs->SetNumberField(TEXT("brake"), Brake);
		Inputs->SetNumberField(TEXT("gear"), Gear);
		return Inputs;
	}

	TArray<TSharedPtr<FJsonValue>> MakeFloatArrayJson(const TArray<float>& Values)
	{
		TArray<TSharedPtr<FJsonValue>> Result;
		for (const float Value : Values)
		{
			Result.Add(MakeShared<FJsonValueNumber>(Value));
		}
		return Result;
	}

	TArray<TSharedPtr<FJsonValue>> MakeIntArrayJson(const TArray<int32>& Values)
	{
		TArray<TSharedPtr<FJsonValue>> Result;
		for (const int32 Value : Values)
		{
			Result.Add(MakeShared<FJsonValueNumber>(Value));
		}
		return Result;
	}

	TSharedPtr<FJsonObject> MakeWheelConfigRecordJson(const int32 Index, const FWheelConfigRecord& Record)
	{
		const TSharedPtr<FJsonObject> Object = MakeShared<FJsonObject>();
		Object->SetNumberField(TEXT("index"), Index);
		Object->SetNumberField(TEXT("stable_id"), Record.StableId);
		Object->SetBoolField(TEXT("explicit_stable_id"), Record.StableId >= 0);
		Object->SetObjectField(TEXT("mount_location"), MakeVectorJson(Record.MountLocation));
		Object->SetBoolField(TEXT("steerable"), Record.bSteerable);
		Object->SetNumberField(TEXT("radius_cm"), Record.Radius);
		return Object;
	}

	TSharedPtr<FJsonObject> MakeVehicleSnapshotJson(const FVehicleSnapshot& Snapshot)
	{
		const TSharedPtr<FJsonObject> Object = MakeShared<FJsonObject>();
		Object->SetStringField(TEXT("source"), Snapshot.Source);

		const TSharedPtr<FJsonObject> ActorObject = MakeShared<FJsonObject>();
		ActorObject->SetStringField(TEXT("name"), Snapshot.ActorName);
		ActorObject->SetStringField(TEXT("class"), Snapshot.ActorClass);
		Object->SetObjectField(TEXT("actor"), ActorObject);

		const TSharedPtr<FJsonObject> RootObject = MakeShared<FJsonObject>();
		RootObject->SetStringField(TEXT("name"), Snapshot.RootName);
		RootObject->SetStringField(TEXT("class"), Snapshot.RootClass);
		RootObject->SetNumberField(TEXT("mass_kg"), Snapshot.RootMassKg);
		RootObject->SetBoolField(TEXT("simulate_physics"), Snapshot.bRootSimulatingPhysics);
		RootObject->SetStringField(TEXT("collision_enabled"), Snapshot.CollisionEnabled);
		RootObject->SetNumberField(TEXT("collision_object_type"), Snapshot.CollisionObjectType);
		RootObject->SetNumberField(TEXT("response_world_static"), Snapshot.ResponseWorldStatic);
		RootObject->SetNumberField(TEXT("response_world_dynamic"), Snapshot.ResponseWorldDynamic);
		RootObject->SetNumberField(TEXT("response_pawn"), Snapshot.ResponsePawn);
		RootObject->SetNumberField(TEXT("response_vehicle"), Snapshot.ResponseVehicle);
		Object->SetObjectField(TEXT("root_component"), RootObject);

		const TSharedPtr<FJsonObject> ComponentObject = MakeShared<FJsonObject>();
		ComponentObject->SetStringField(TEXT("name"), Snapshot.ComponentName);
		ComponentObject->SetStringField(TEXT("class"), Snapshot.ComponentClass);
		Object->SetObjectField(TEXT("component"), ComponentObject);

		Object->SetNumberField(TEXT("wheel_config_count"), Snapshot.WheelConfigCount);
		TArray<TSharedPtr<FJsonValue>> WheelValues;
		for (int32 Index = 0; Index < Snapshot.WheelConfigs.Num(); ++Index)
		{
			WheelValues.Add(MakeShared<FJsonValueObject>(
				MakeWheelConfigRecordJson(Index, Snapshot.WheelConfigs[Index])
			));
		}
		Object->SetArrayField(TEXT("wheel_configs"), WheelValues);
		Object->SetNumberField(TEXT("runtime_wheel_state_count"), Snapshot.RuntimeWheelStateCount);
		Object->SetArrayField(TEXT("runtime_wheel_stable_ids"), MakeIntArrayJson(Snapshot.RuntimeWheelStableIds));

		Object->SetNumberField(TEXT("visual_binding_count"), Snapshot.VisualBindingCount);
		TArray<TSharedPtr<FJsonValue>> VisualValues;
		for (const FString& TargetKey : Snapshot.VisualTargetKeys)
		{
			VisualValues.Add(MakeShared<FJsonValueString>(TargetKey));
		}
		Object->SetArrayField(TEXT("visual_binding_target_keys"), VisualValues);

		const TSharedPtr<FJsonObject> TelemetryObject = MakeShared<FJsonObject>();
		TelemetryObject->SetBoolField(TEXT("valid"), Snapshot.bTelemetryValid);
		TelemetryObject->SetNumberField(TEXT("speed_kmh"), Snapshot.TelemetrySpeedKmh);
		TelemetryObject->SetNumberField(TEXT("gear"), Snapshot.TelemetryGear);
		TelemetryObject->SetBoolField(TEXT("reversing"), Snapshot.bTelemetryReversing);
		TelemetryObject->SetNumberField(TEXT("engine_rpm"), Snapshot.TelemetryEngineRPM);
		TelemetryObject->SetNumberField(TEXT("engine_max_rpm"), Snapshot.TelemetryEngineMaxRPM);
		TelemetryObject->SetNumberField(TEXT("engine_torque_nm"), Snapshot.TelemetryEngineTorque);
		TelemetryObject->SetNumberField(TEXT("clutch_engagement"), Snapshot.TelemetryClutchEngagement);
		TelemetryObject->SetNumberField(TEXT("tcs_modulation"), Snapshot.TelemetryTCSModulation);
		TelemetryObject->SetNumberField(TEXT("wheel_count"), Snapshot.TelemetryWheelCount);
		TelemetryObject->SetBoolField(TEXT("grounded"), Snapshot.bTelemetryGrounded);
		TelemetryObject->SetNumberField(TEXT("slipping_wheel_count"), Snapshot.TelemetrySlippingWheelCount);
		TelemetryObject->SetBoolField(TEXT("wheel_slip"), Snapshot.bTelemetryWheelSlip);
		TelemetryObject->SetNumberField(TEXT("module_revision"), static_cast<double>(Snapshot.TelemetryModuleRevision));
		TelemetryObject->SetObjectField(TEXT("effective_gravity_mps2"), MakeVectorJson(Snapshot.TelemetryEffectiveGravity));
		Object->SetObjectField(TEXT("telemetry"), TelemetryObject);

		Object->SetStringField(
			TEXT("resolved_settings_hash"),
			FString::Printf(TEXT("%llu"), static_cast<unsigned long long>(Snapshot.SettingsHash))
		);
		Object->SetStringField(TEXT("resolved_settings_json"), Snapshot.SettingsJson);

		const TSharedPtr<FJsonObject> ModulesObject = MakeShared<FJsonObject>();
		ModulesObject->SetNumberField(TEXT("count"), Snapshot.ModuleCount);
		TArray<TSharedPtr<FJsonValue>> ModuleValues;
		for (const FModuleConfigRecord& Module : Snapshot.Modules)
		{
			const TSharedPtr<FJsonObject> ModuleObject = MakeShared<FJsonObject>();
			ModuleObject->SetStringField(TEXT("type_id"), Module.TypeId.ToString());
			ModuleObject->SetNumberField(TEXT("stable_id"), static_cast<double>(Module.StableId));
			ModuleObject->SetStringField(TEXT("trigger_channel"), Module.TriggerChannel.ToString());
			ModuleValues.Add(MakeShared<FJsonValueObject>(ModuleObject));
		}
		ModulesObject->SetArrayField(TEXT("items"), ModuleValues);
		ModulesObject->SetBoolField(TEXT("graph_saved"), Snapshot.bModuleGraphSaved);
		ModulesObject->SetStringField(TEXT("graph_json"), Snapshot.ModuleGraphJson);
		ModulesObject->SetStringField(TEXT("graph_error"), Snapshot.ModuleGraphError);
		ModulesObject->SetNumberField(TEXT("applied_revision"), static_cast<double>(Snapshot.AppliedModuleRevision));
		Object->SetObjectField(TEXT("modules"), ModulesObject);

		const TSharedPtr<FJsonObject> ControlGraphObject = MakeShared<FJsonObject>();
		ControlGraphObject->SetBoolField(TEXT("has_graph"), Snapshot.bHasControlGraph);
		ControlGraphObject->SetBoolField(TEXT("saved"), Snapshot.bControlGraphSaved);
		ControlGraphObject->SetStringField(TEXT("json"), Snapshot.ControlGraphJson);
		ControlGraphObject->SetStringField(TEXT("error"), Snapshot.ControlGraphError);
		Object->SetObjectField(TEXT("control_graph"), ControlGraphObject);

		const TSharedPtr<FJsonObject> PredictionObject = MakeShared<FJsonObject>();
		PredictionObject->SetBoolField(
			TEXT("component_enable_network_physics_prediction"),
			Snapshot.bEnableNetworkPhysicsPrediction
		);
		PredictionObject->SetBoolField(TEXT("component_prediction_active"), Snapshot.bNetworkPredictionActive);
		Object->SetObjectField(TEXT("network_prediction"), PredictionObject);
		return Object;
	}

#pragma endregion

#pragma region 快照采集

	void CaptureTelemetry(UCirrovaVehicleComponent* Component, FVehicleSnapshot& Snapshot)
	{
		if (!Component) { return; }

		Snapshot.RuntimeWheelStateCount = Component->GetWheelStates().Num();
		Snapshot.RuntimeWheelStableIds.Reset();
		for (int32 Index = 0; Index < Snapshot.RuntimeWheelStateCount; ++Index)
		{
			Snapshot.RuntimeWheelStableIds.Add(Component->GetWheelStableId(Index));
		}
		Snapshot.bNetworkPredictionActive = Component->IsNetworkPhysicsPredictionActive();

		const FCirrovaVehicleTelemetry Telemetry = Component->GetVehicleTelemetry();
		Snapshot.bTelemetryValid = Telemetry.bValid;
		Snapshot.TelemetrySpeedKmh = Telemetry.SpeedKmh;
		Snapshot.TelemetryGear = Telemetry.Gear;
		Snapshot.bTelemetryReversing = Telemetry.bReversing;
		Snapshot.TelemetryEngineRPM = Telemetry.EngineRPM;
		Snapshot.TelemetryEngineMaxRPM = Telemetry.EngineMaxRPM;
		Snapshot.TelemetryEngineTorque = Telemetry.EngineTorque;
		Snapshot.TelemetryClutchEngagement = Telemetry.ClutchEngagement;
		Snapshot.TelemetryTCSModulation = Telemetry.TCSModulation;
		Snapshot.TelemetryWheelCount = Telemetry.WheelCount;
		Snapshot.bTelemetryGrounded = Telemetry.bGrounded;
		Snapshot.TelemetrySlippingWheelCount = Telemetry.SlippingWheelCount;
		Snapshot.bTelemetryWheelSlip = Telemetry.bWheelSlip;
		Snapshot.TelemetryModuleRevision = Telemetry.CurrentModuleRevision;
		Snapshot.TelemetryEffectiveGravity = Telemetry.EffectiveGravityMps2;
	}

	FVehicleSnapshot CaptureVehicleSnapshot(
		AActor* Actor,
		UPrimitiveComponent* RootOverride,
		UCirrovaVehicleComponent* Component,
		const TCHAR* Source
	)
	{
		FVehicleSnapshot Snapshot;
		Snapshot.Source = Source;
		Snapshot.Actor = Actor;
		Snapshot.Component = Component;

		if (Actor)
		{
			Snapshot.ActorName = Actor->GetName();
			Snapshot.ActorClass = Actor->GetClass() ? Actor->GetClass()->GetName() : FString();
		}

		UPrimitiveComponent* Root = RootOverride;
		if (!Root && Actor) { Root = Cast<UPrimitiveComponent>(Actor->GetRootComponent()); }
		if (Root)
		{
			Snapshot.RootName = Root->GetName();
			Snapshot.RootClass = Root->GetClass() ? Root->GetClass()->GetName() : FString();
			Snapshot.RootMassKg = Root->GetMass();
			Snapshot.bRootSimulatingPhysics = Root->IsSimulatingPhysics();
			Snapshot.CollisionEnabled = CollisionEnabledText(Root->GetCollisionEnabled());
			Snapshot.CollisionObjectType = static_cast<int32>(Root->GetCollisionObjectType());
			Snapshot.ResponseWorldStatic = static_cast<int32>(Root->GetCollisionResponseToChannel(ECC_WorldStatic));
			Snapshot.ResponseWorldDynamic = static_cast<int32>(Root->GetCollisionResponseToChannel(ECC_WorldDynamic));
			Snapshot.ResponsePawn = static_cast<int32>(Root->GetCollisionResponseToChannel(ECC_Pawn));
			Snapshot.ResponseVehicle = static_cast<int32>(Root->GetCollisionResponseToChannel(ECC_Vehicle));
		}

		if (!Component) { return Snapshot; }

		Snapshot.ComponentName = Component->GetName();
		Snapshot.ComponentClass = Component->GetClass() ? Component->GetClass()->GetName() : FString();

		Snapshot.WheelConfigCount = Component->WheelConfigs.Num();
		for (int32 Index = 0; Index < Component->WheelConfigs.Num(); ++Index)
		{
			const FCirrovaWheelConfig& Config = Component->WheelConfigs[Index];
			FWheelConfigRecord Record;
			Record.StableId = Config.StableId;
			Record.MountLocation = Config.MountLocation;
			Record.bSteerable = Config.bSteerable;
			Record.Radius = Config.Radius;
			Snapshot.WheelConfigs.Add(Record);
		}

		const TArray<FCirrovaVisualBinding>& Bindings = Component->GetVisualBindings();
		Snapshot.VisualBindingCount = Bindings.Num();
		for (const FCirrovaVisualBinding& Binding : Bindings)
		{
			Snapshot.VisualTargetKeys.Add(Binding.TargetKey.ToString());
		}

		Snapshot.SettingsHash = Component->GetResolvedSettingsHash();
		Snapshot.SettingsJson = Component->GetResolvedSettingsJson();

		Snapshot.ModuleCount = Component->Modules.Num();
		for (const FCirrovaModuleConfig& Module : Component->Modules)
		{
			FModuleConfigRecord Record;
			Record.TypeId = Module.TypeId;
			Record.StableId = Module.StableId;
			Record.TriggerChannel = Module.TriggerChannel;
			Snapshot.Modules.Add(Record);
		}
		Snapshot.bModuleGraphSaved = Component->TrySaveModuleGraphJson(
			Snapshot.ModuleGraphJson,
			Snapshot.ModuleGraphError
		);

		Snapshot.bHasControlGraph = Component->HasControlGraph();
		Snapshot.bControlGraphSaved = Component->TrySaveControlGraphJson(
			Snapshot.ControlGraphJson,
			Snapshot.ControlGraphError
		);
		Snapshot.AppliedModuleRevision = Component->GetAppliedModuleRevision();

		Snapshot.bEnableNetworkPhysicsPrediction = Component->bEnableNetworkPhysicsPrediction;
		Snapshot.bNetworkPredictionActive = Component->IsNetworkPhysicsPredictionActive();
		CaptureTelemetry(Component, Snapshot);
		return Snapshot;
	}

#pragma endregion

#pragma region T114 旧车基线

	/** 隔离夹具上采集旧路径基线并写出基线 JSON。 */
	class FT114LegacyBaselineScenario final : public FCirrovaTestScenario
	{
	public:
		FT114LegacyBaselineScenario() : FCirrovaTestScenario(TEXT("T114"), 20.0f) {}

		~FT114LegacyBaselineScenario() override
		{
			UnbindEvents();
		}

	protected:
		void OnBegin(FCirrovaTestHarness& Harness) override
		{
			EventHarness = &Harness;
			UWorld* World = Harness.GetWorld();
			MapName = World ? World->GetMapName() : FString(TEXT("unknown"));
			BuildConfiguration = BuildConfigurationText(FApp::GetBuildConfiguration());
			PlatformName = FString(FPlatformProperties::IniPlatformName());
			bFixedFrameRate = GEngine && GEngine->bUseFixedFrameRate != 0;
			FixedFrameRateHz = GEngine ? GEngine->FixedFrameRate : 0.0f;
			EnginePredictionEnabled = FCirrovaPhysicsAdapter::IsNetworkPhysicsPredictionEnabled();

			const FPlatformMemoryStats MemoryStats = FPlatformMemory::GetStats();
			StartUsedPhysicalMB = static_cast<double>(MemoryStats.UsedPhysical) / (1024.0 * 1024.0);
			StartPeakPhysicalMB = static_cast<double>(MemoryStats.PeakUsedPhysical) / (1024.0 * 1024.0);
			StartUsedVirtualMB = static_cast<double>(MemoryStats.UsedVirtual) / (1024.0 * 1024.0);
			StartPeakVirtualMB = static_cast<double>(MemoryStats.PeakUsedVirtual) / (1024.0 * 1024.0);

			// 先扫描关卡旧车；夹具在扫描之后创建，因此不会混入旧车列表。
			if (World)
			{
				for (TActorIterator<AActor> Iterator(World); Iterator; ++Iterator)
				{
					AActor* Actor = *Iterator;
					if (!IsValid(Actor) || Actor->IsA<ACirrovaTestVehicle>()) { continue; }
					UCirrovaVehicleComponent* VehicleComponent =
						Actor->FindComponentByClass<UCirrovaVehicleComponent>();
					if (!VehicleComponent) { continue; }
					OldSnapshots.Add(CaptureVehicleSnapshot(Actor, nullptr, VehicleComponent, TEXT("old_vehicle")));
				}
			}
			AddCheck(
				!OldSnapshots.IsEmpty(),
				TEXT("未找到关卡旧车（含 UCirrovaVehicleComponent 的非夹具 Actor）；T114 仅适用于 CirrovaExample 地图")
			);

			const FTransform Ground = Harness.MakeFlatGround(Harness.GetTestOrigin(), 200.0f);
			Harness.SpawnGround(Ground);

			FCirrovaTestVehicleSetup GroundSetup;
			GroundSetup.bEnableAerodynamics = false;
			GroundSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (int32 Index = 0; Index < Vehicle.WheelConfigs.Num() && Index < FixtureWheelCount; ++Index)
				{
					Vehicle.WheelConfigs[Index].StableId = FixtureStableIds[Index];
				}
			};
			ACirrovaTestVehicle* GroundVehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 0.02f),
				GroundSetup
			);
			Harness.SetVehicleLabel(0, TEXT("m0_ground"));
			if (!GroundVehicle || !GroundVehicle->GetVehicleComponent() || !GroundVehicle->GetChassis())
			{
				Fail(TEXT("地面夹具载具或组件创建失败"));
				return;
			}
			GroundVehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
			if (GroundVehicle->GetVehicleComponent()->WheelConfigs.Num() != FixtureWheelCount)
			{
				AddFailure(FString::Printf(
					TEXT("地面夹具轮配置数量 %d 不是 %d"),
					GroundVehicle->GetVehicleComponent()->WheelConfigs.Num(),
					FixtureWheelCount
				));
			}

			FCirrovaTestVehicleSetup AirSetup;
			AirSetup.bEnableAerodynamics = false;
			AirSetup.CustomizeComponent = [](UCirrovaVehicleComponent& Vehicle)
			{
				for (int32 Index = 0; Index < Vehicle.WheelConfigs.Num() && Index < FixtureWheelCount; ++Index)
				{
					Vehicle.WheelConfigs[Index].StableId = AirStableIds[Index];
				}
			};
			ACirrovaTestVehicle* AirVehicle = Harness.SpawnVehicle(
				Harness.MakeVehicleOnGround(Ground, 10.0f, 0.0f, 20.0f),
				AirSetup
			);
			Harness.SetVehicleLabel(1, TEXT("m0_airborne"));
			if (AirVehicle)
			{
				AirVehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
				if (UPrimitiveComponent* AirChassis = AirVehicle->GetChassis())
				{
					AirChassis->SetEnableGravity(false);
					AirChassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
					AirChassis->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
				}
			}
			AddCheck(
				AirVehicle && AirVehicle->GetVehicleComponent() && AirVehicle->GetChassis(),
				TEXT("离地夹具载具或组件创建失败")
			);

			BindEvents(GroundVehicle->GetVehicleComponent());
			Phase = EPhase::Settle;
			PhaseStartElapsed = 0.0f;
		}

		void OnTick(FCirrovaTestHarness& Harness, float) override
		{
			if (Phase == EPhase::Finished) { return; }

			ACirrovaTestVehicle* GroundVehicle = Harness.GetVehicle(0);
			UCirrovaVehicleComponent* GroundComponent = GroundVehicle ? GroundVehicle->GetVehicleComponent() : nullptr;
			if (!GroundVehicle || !GroundComponent)
			{
				Fail(TEXT("地面夹具载具丢失"));
				return;
			}

			const float PhaseTime = Elapsed - PhaseStartElapsed;
			switch (Phase)
			{
			case EPhase::Settle:
				if (Elapsed < SettleSeconds) { return; }
				CaptureSettledBaselines(Harness, GroundVehicle, GroundComponent);
				if (IsFinished()) { return; }
				StartStraight(Harness, GroundVehicle);
				return;
			case EPhase::Straight:
				if (PhaseTime < StraightSeconds) { return; }
				EvaluateStraight(Harness, GroundVehicle, GroundComponent);
				if (IsFinished()) { return; }
				StartSteering(Harness, GroundVehicle);
				return;
			case EPhase::Steering:
				if (PhaseTime < SteeringSeconds) { return; }
				EvaluateSteering(Harness, GroundVehicle, GroundComponent);
				if (IsFinished()) { return; }
				StartBraking(Harness, GroundVehicle);
				return;
			case EPhase::Braking:
				if (PhaseTime < BrakingSeconds) { return; }
				EvaluateBraking(Harness, GroundVehicle, GroundComponent);
				if (IsFinished()) { return; }
				StartAirborne(Harness, GroundVehicle);
				return;
			case EPhase::Airborne:
				if (PhaseTime < AirborneSeconds) { return; }
				EvaluateAirborne(Harness);
				if (IsFinished()) { return; }
				StartRebuild(Harness, GroundVehicle, GroundComponent);
				return;
			case EPhase::Rebuild:
				if (PhaseTime < RebuildSeconds) { return; }
				EvaluateRebuildAndFinish(Harness, GroundVehicle, GroundComponent);
				return;
			default:
				return;
			}
		}

	private:
		enum class EPhase : uint8
		{
			Settle,
			Straight,
			Steering,
			Braking,
			Airborne,
			Rebuild,
			Finished
		};

		void RecordEvent(const TCHAR* Type, const int32 Index, const int64 StableId, const bool bValue)
		{
			if (bEventsUnbound) { return; }
			FRecordedEvent Event;
			Event.Time = EventHarness ? EventHarness->GetTime() : 0.0;
			Event.Type = Type;
			Event.Index = Index;
			Event.StableId = StableId;
			Event.bValue = bValue;
			Events.Add(Event);
		}

		void BindEvents(UCirrovaVehicleComponent* Component)
		{
			if (!Component) { return; }
			BoundComponent = Component;

			WheelAddedHandle = Component->OnWheelAddedNative.AddLambda(
				[this](const int32 WheelIndex, const int64 WheelStableId)
				{
					RecordEvent(TEXT("WheelAdded"), WheelIndex, WheelStableId, false);
				}
			);
			WheelRemovedHandle = Component->OnWheelRemovedNative.AddLambda(
				[this](const int32 WheelIndex, const int64 WheelStableId)
				{
					RecordEvent(TEXT("WheelRemoved"), WheelIndex, WheelStableId, false);
				}
			);
			PlanRevisionHandle = Component->OnPlanRevisionAppliedNative.AddLambda(
				[this](const int64 AppliedRevision)
				{
					RecordEvent(TEXT("PlanRevisionApplied"), -1, AppliedRevision, false);
				}
			);
			WheelTouchHandle = Component->OnWheelTouchChangedNative.AddLambda(
				[this](const int32 WheelIndex, const bool bInContact)
				{
					const int32 StableId = BoundComponent.IsValid()
						? BoundComponent->GetWheelStableId(WheelIndex)
						: -1;
					RecordEvent(TEXT("WheelTouchChanged"), WheelIndex, StableId, bInContact);
				}
			);
			SuspensionBottomedHandle = Component->OnSuspensionBottomedOutNative.AddLambda(
				[this](const int32 WheelIndex)
				{
					const int32 StableId = BoundComponent.IsValid()
						? BoundComponent->GetWheelStableId(WheelIndex)
						: -1;
					RecordEvent(TEXT("SuspensionBottomedOut"), WheelIndex, StableId, false);
				}
			);
			VehicleResetHandle = Component->OnVehicleResetNative.AddLambda(
				[this]()
				{
					RecordEvent(TEXT("VehicleReset"), -1, 0, false);
				}
			);
		}

		void UnbindEvents()
		{
			bEventsUnbound = true;
			if (UCirrovaVehicleComponent* Component = BoundComponent.Get())
			{
				if (WheelAddedHandle.IsValid()) { Component->OnWheelAddedNative.Remove(WheelAddedHandle); }
				if (WheelRemovedHandle.IsValid()) { Component->OnWheelRemovedNative.Remove(WheelRemovedHandle); }
				if (PlanRevisionHandle.IsValid()) { Component->OnPlanRevisionAppliedNative.Remove(PlanRevisionHandle); }
				if (WheelTouchHandle.IsValid()) { Component->OnWheelTouchChangedNative.Remove(WheelTouchHandle); }
				if (SuspensionBottomedHandle.IsValid())
				{
					Component->OnSuspensionBottomedOutNative.Remove(SuspensionBottomedHandle);
				}
				if (VehicleResetHandle.IsValid()) { Component->OnVehicleResetNative.Remove(VehicleResetHandle); }
			}
			BoundComponent.Reset();
			WheelAddedHandle.Reset();
			WheelRemovedHandle.Reset();
			PlanRevisionHandle.Reset();
			WheelTouchHandle.Reset();
			SuspensionBottomedHandle.Reset();
			VehicleResetHandle.Reset();
		}

		void CaptureSettledBaselines(
			FCirrovaTestHarness& Harness,
			ACirrovaTestVehicle* GroundVehicle,
			UCirrovaVehicleComponent* GroundComponent
		)
		{
			for (FVehicleSnapshot& Snapshot : OldSnapshots)
			{
				AActor* OldActor = Snapshot.Actor.Get();
				UCirrovaVehicleComponent* OldComponent = Snapshot.Component.Get();
				if (IsValid(OldActor) && OldComponent)
				{
					Snapshot = CaptureVehicleSnapshot(OldActor, nullptr, OldComponent, TEXT("old_vehicle"));
				}
			}

			FixtureSnapshots.Reset();
			FixtureSnapshots.Add(CaptureVehicleSnapshot(
				GroundVehicle,
				GroundVehicle->GetChassis(),
				GroundComponent,
				TEXT("fixture_ground")
			));
			if (ACirrovaTestVehicle* AirVehicle = Harness.GetVehicle(1))
			{
				if (UCirrovaVehicleComponent* AirComponent = AirVehicle->GetVehicleComponent())
				{
					FixtureSnapshots.Add(CaptureVehicleSnapshot(
						AirVehicle,
						AirVehicle->GetChassis(),
						AirComponent,
						TEXT("fixture_airborne")
					));
				}
			}
		}

		void StartStraight(FCirrovaTestHarness& Harness, ACirrovaTestVehicle* GroundVehicle)
		{
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
			if (!Latest)
			{
				Fail(TEXT("直行阶段开始前没有夹具遥测样本"));
				return;
			}
			StraightStartLocation = Latest->Location;
			StraightStartRotation = Latest->Rotation;
			StraightStartWheels = Latest->Wheels;
			StraightStartTime = Harness.GetTime();
			GroundVehicle->SetInputs(StraightThrottle, StraightSteering, StraightBrake, DriveGear);
			PhaseStartElapsed = Elapsed;
			Phase = EPhase::Straight;
		}

		void EvaluateStraight(
			FCirrovaTestHarness& Harness,
			ACirrovaTestVehicle*,
			UCirrovaVehicleComponent* GroundComponent
		)
		{
			const double EndTime = Harness.GetTime();
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
			if (!Latest)
			{
				Fail(TEXT("直行阶段缺少夹具遥测样本"));
				return;
			}

			const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(0);
			int32 WindowSamples = 0;
			const bool bWindowFinite = WindowAllFinite(Samples, StraightStartTime, EndTime, WindowSamples);
			const bool bLatestFinite = Latest->IsFinite();
			const FVector Forward = StraightStartRotation.GetForwardVector();
			const float ForwardDisplacementM = static_cast<float>(
				FVector::DotProduct(Latest->Location - StraightStartLocation, Forward) * 0.01
			);
			const float ForwardSpeedMps = static_cast<float>(
				FVector::DotProduct(Latest->Velocity, Forward) * 0.01
			);

			TArray<float> ContactFractions;
			float MinContactFraction = 1.0f;
			float SumContactFraction = 0.0f;
			for (int32 WheelIndex = 0; WheelIndex < FixtureWheelCount; ++WheelIndex)
			{
				const float Fraction = WheelContactFraction(
					Samples,
					WheelIndex,
					StraightStartTime,
					EndTime
				);
				ContactFractions.Add(Fraction);
				MinContactFraction = FMath::Min(MinContactFraction, Fraction);
				SumContactFraction += Fraction;
			}
			const float MeanContactFraction = SumContactFraction / static_cast<float>(FixtureWheelCount);

			TArray<float> WheelDeltas;
			float SumWheelDelta = 0.0f;
			for (int32 WheelIndex = 0; WheelIndex < FixtureWheelCount; ++WheelIndex)
			{
				const float Delta = StraightStartWheels.IsValidIndex(WheelIndex)
					&& Latest->Wheels.IsValidIndex(WheelIndex)
					? FMath::Abs(
						Latest->Wheels[WheelIndex].WheelAngleRad
						- StraightStartWheels[WheelIndex].WheelAngleRad
					)
					: 0.0f;
				WheelDeltas.Add(Delta);
				SumWheelDelta += Delta;
			}
			const float MeanWheelDelta = SumWheelDelta / static_cast<float>(FixtureWheelCount);

			int32 LatestContactCount = 0;
			for (const FCirrovaWheelState& Wheel : Latest->Wheels)
			{
				if (Wheel.bInContact) { ++LatestContactCount; }
			}

			TArray<int32> RuntimeStableIds;
			bool bIdentityExact = true;
			for (int32 WheelIndex = 0; WheelIndex < FixtureWheelCount; ++WheelIndex)
			{
				const int32 StableId = GroundComponent->GetWheelStableId(WheelIndex);
				RuntimeStableIds.Add(StableId);
				if (StableId != FixtureStableIds[WheelIndex]) { bIdentityExact = false; }
			}

			AddCheck(bLatestFinite && bWindowFinite, TEXT("直行阶段遥测出现非有限值"));
			AddCheck(
				Latest->Wheels.Num() == FixtureWheelCount,
				FString::Printf(TEXT("直行阶段轮数 %d 不是 %d"), Latest->Wheels.Num(), FixtureWheelCount)
			);
			AddCheck(
				bIdentityExact,
				FString::Printf(
					TEXT("直行阶段轮端 StableId 映射不符：运行时 %s，期望 %s"),
					*FormatIdList(RuntimeStableIds),
					*FormatIdList(GroundFixtureStableIds())
				)
			);
			AddCheck(
				ForwardDisplacementM > StraightMinForwardDisplacementM,
				FString::Printf(
					TEXT("直行前进位移 %.3f m 小于 %.3f m"),
					ForwardDisplacementM,
					StraightMinForwardDisplacementM
				)
			);
			AddCheck(
				ForwardSpeedMps > StraightMinForwardSpeedMps,
				FString::Printf(
					TEXT("直行前向速度 %.3f m/s 小于 %.3f m/s"),
					ForwardSpeedMps,
					StraightMinForwardSpeedMps
				)
			);
			AddCheck(
				MinContactFraction > GroundContactFractionMin,
				FString::Printf(
					TEXT("直行阶段最小轮接地比例 %.3f 低于 %.3f"),
					MinContactFraction,
					GroundContactFractionMin
				)
			);
			AddCheck(
				LatestContactCount == FixtureWheelCount,
				FString::Printf(TEXT("直行阶段结束接地轮数 %d 不是 %d"), LatestContactCount, FixtureWheelCount)
			);
			AddCheck(
				MeanWheelDelta > StraightMinWheelAngleDeltaRad,
				FString::Printf(
					TEXT("直行阶段平均轮自转变化 %.3f rad 小于 %.3f rad"),
					MeanWheelDelta,
					StraightMinWheelAngleDeltaRad
				)
			);

			AddMetric(TEXT("straight_forward_displacement_m"), ForwardDisplacementM);
			AddMetric(TEXT("straight_forward_speed_mps"), ForwardSpeedMps);
			AddMetric(TEXT("straight_speed_mps"), SampleSpeedMps(Latest));
			AddMetric(TEXT("straight_min_contact_fraction"), MinContactFraction);
			AddMetric(TEXT("straight_mean_contact_fraction"), MeanContactFraction);
			AddMetric(TEXT("straight_wheel_angle_delta_mean_rad"), MeanWheelDelta);
			AddMetric(TEXT("straight_window_samples"), WindowSamples);
			AddMetric(TEXT("straight_all_finite"), bLatestFinite && bWindowFinite ? 1.0 : 0.0);

			const TSharedPtr<FJsonObject> PhaseJson = MakeShared<FJsonObject>();
			PhaseJson->SetNumberField(TEXT("start_time"), StraightStartTime);
			PhaseJson->SetNumberField(TEXT("end_time"), EndTime);
			PhaseJson->SetNumberField(TEXT("duration_s"), EndTime - StraightStartTime);
			PhaseJson->SetObjectField(
				TEXT("inputs"),
				MakeInputsJson(StraightThrottle, StraightSteering, StraightBrake, DriveGear)
			);
			PhaseJson->SetNumberField(TEXT("forward_displacement_m"), ForwardDisplacementM);
			PhaseJson->SetNumberField(TEXT("forward_speed_mps"), ForwardSpeedMps);
			PhaseJson->SetNumberField(TEXT("speed_mps"), SampleSpeedMps(Latest));
			PhaseJson->SetNumberField(TEXT("min_contact_fraction"), MinContactFraction);
			PhaseJson->SetNumberField(TEXT("mean_contact_fraction"), MeanContactFraction);
			PhaseJson->SetNumberField(TEXT("latest_contact_count"), LatestContactCount);
			PhaseJson->SetNumberField(TEXT("wheel_angle_delta_mean_rad"), MeanWheelDelta);
			PhaseJson->SetArrayField(TEXT("wheel_angle_delta_rad"), MakeFloatArrayJson(WheelDeltas));
			PhaseJson->SetArrayField(TEXT("wheel_contact_fraction"), MakeFloatArrayJson(ContactFractions));
			PhaseJson->SetArrayField(TEXT("runtime_wheel_stable_ids"), MakeIntArrayJson(RuntimeStableIds));
			PhaseJson->SetNumberField(TEXT("window_samples"), WindowSamples);
			PhaseJson->SetBoolField(TEXT("all_finite"), bLatestFinite && bWindowFinite);
			StraightPhase = PhaseJson;
		}

		void StartSteering(FCirrovaTestHarness& Harness, ACirrovaTestVehicle* GroundVehicle)
		{
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
			if (!Latest)
			{
				Fail(TEXT("转向阶段开始前没有夹具遥测样本"));
				return;
			}
			SteeringStartLocation = Latest->Location;
			SteeringStartRotation = Latest->Rotation;
			SteeringStartTime = Harness.GetTime();
			GroundVehicle->SetInputs(SteeringThrottle, SteeringSteering, SteeringBrake, DriveGear);
			PhaseStartElapsed = Elapsed;
			Phase = EPhase::Steering;
		}

		void EvaluateSteering(
			FCirrovaTestHarness& Harness,
			ACirrovaTestVehicle*,
			UCirrovaVehicleComponent* GroundComponent
		)
		{
			const double EndTime = Harness.GetTime();
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
			if (!Latest || Latest->Wheels.Num() < FixtureWheelCount)
			{
				Fail(TEXT("转向阶段缺少夹具遥测样本或轮数不足"));
				return;
			}

			const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(0);
			int32 WindowSamples = 0;
			const bool bWindowFinite = WindowAllFinite(Samples, SteeringStartTime, EndTime, WindowSamples);
			const bool bLatestFinite = Latest->IsFinite();

			const float FrontLeftDeg = FMath::Abs(Latest->Wheels[0].SteeringAngleDegrees);
			const float FrontRightDeg = FMath::Abs(Latest->Wheels[1].SteeringAngleDegrees);
			const float RearMaxDeg = FMath::Max(
				FMath::Abs(Latest->Wheels[2].SteeringAngleDegrees),
				FMath::Abs(Latest->Wheels[3].SteeringAngleDegrees)
			);
			const float FrontMinDeg = FMath::Min(FrontLeftDeg, FrontRightDeg);
			const float FrontMeanDeg = 0.5f * (FrontLeftDeg + FrontRightDeg);
			const float HeadingDeltaDegrees = HeadingDeltaDeg(SteeringStartRotation, Latest->Rotation);
			const FVector StartRight = SteeringStartRotation.GetRightVector();
			const float LateralDisplacementM = static_cast<float>(
				FVector::DotProduct(Latest->Location - SteeringStartLocation, StartRight) * 0.01
			);
			const float LateralDisplacementAbsM = FMath::Abs(LateralDisplacementM);

			TArray<int32> RuntimeStableIds;
			bool bIdentityExact = true;
			for (int32 WheelIndex = 0; WheelIndex < FixtureWheelCount; ++WheelIndex)
			{
				const int32 StableId = GroundComponent->GetWheelStableId(WheelIndex);
				RuntimeStableIds.Add(StableId);
				if (StableId != FixtureStableIds[WheelIndex]) { bIdentityExact = false; }
			}

			AddCheck(bLatestFinite && bWindowFinite, TEXT("转向阶段遥测出现非有限值"));
			AddCheck(
				Latest->Wheels.Num() == FixtureWheelCount,
				FString::Printf(TEXT("转向阶段轮数 %d 不是 %d"), Latest->Wheels.Num(), FixtureWheelCount)
			);
			AddCheck(
				FrontMinDeg > SteeringMinFrontAngleDeg,
				FString::Printf(
					TEXT("前轮转向角不足（左 %.2f 度，右 %.2f 度，下限 %.2f 度）"),
					FrontLeftDeg,
					FrontRightDeg,
					SteeringMinFrontAngleDeg
				)
			);
			AddCheck(
				RearMaxDeg < SteeringMaxRearAngleDeg,
				FString::Printf(
					TEXT("后轮转向角 %.2f 度超过不可转向上限 %.2f 度"),
					RearMaxDeg,
					SteeringMaxRearAngleDeg
				)
			);
			AddCheck(
				FrontMeanDeg > RearMaxDeg + SteeringMinFrontAngleDeg,
				FString::Printf(
					TEXT("前后轮转向角未明显区分（前均 %.2f 度，后最大 %.2f 度）"),
					FrontMeanDeg,
					RearMaxDeg
				)
			);
			AddCheck(
				FMath::Abs(HeadingDeltaDegrees) > SteeringMinHeadingDeltaDeg,
				FString::Printf(
					TEXT("转向阶段航向变化 %.3f 度小于 %.3f 度"),
					FMath::Abs(HeadingDeltaDegrees),
					SteeringMinHeadingDeltaDeg
				)
			);
			AddCheck(
				LateralDisplacementAbsM > SteeringMinLateralDisplacementM,
				FString::Printf(
					TEXT("转向阶段横向位移 %.4f m 小于 %.4f m"),
					LateralDisplacementAbsM,
					SteeringMinLateralDisplacementM
				)
			);
			AddCheck(
				bIdentityExact,
				FString::Printf(
					TEXT("转向阶段轮端 StableId 映射变化：运行时 %s，期望 %s"),
					*FormatIdList(RuntimeStableIds),
					*FormatIdList(GroundFixtureStableIds())
				)
			);

			AddMetric(TEXT("steering_front_left_deg"), FrontLeftDeg);
			AddMetric(TEXT("steering_front_right_deg"), FrontRightDeg);
			AddMetric(TEXT("steering_rear_max_deg"), RearMaxDeg);
			AddMetric(TEXT("steering_heading_delta_deg"), HeadingDeltaDegrees);
			AddMetric(TEXT("steering_lateral_displacement_m"), LateralDisplacementM);
			AddMetric(TEXT("steering_speed_mps"), SampleSpeedMps(Latest));
			AddMetric(TEXT("steering_window_samples"), WindowSamples);
			AddMetric(TEXT("steering_all_finite"), bLatestFinite && bWindowFinite ? 1.0 : 0.0);

			const TSharedPtr<FJsonObject> PhaseJson = MakeShared<FJsonObject>();
			PhaseJson->SetNumberField(TEXT("start_time"), SteeringStartTime);
			PhaseJson->SetNumberField(TEXT("end_time"), EndTime);
			PhaseJson->SetNumberField(TEXT("duration_s"), EndTime - SteeringStartTime);
			PhaseJson->SetObjectField(
				TEXT("inputs"),
				MakeInputsJson(SteeringThrottle, SteeringSteering, SteeringBrake, DriveGear)
			);
			PhaseJson->SetNumberField(TEXT("front_left_deg"), FrontLeftDeg);
			PhaseJson->SetNumberField(TEXT("front_right_deg"), FrontRightDeg);
			PhaseJson->SetNumberField(TEXT("front_min_deg"), FrontMinDeg);
			PhaseJson->SetNumberField(TEXT("front_mean_deg"), FrontMeanDeg);
			PhaseJson->SetNumberField(TEXT("rear_max_deg"), RearMaxDeg);
			PhaseJson->SetNumberField(TEXT("heading_delta_deg"), HeadingDeltaDegrees);
			PhaseJson->SetNumberField(TEXT("lateral_displacement_m"), LateralDisplacementM);
			PhaseJson->SetNumberField(TEXT("speed_mps"), SampleSpeedMps(Latest));
			PhaseJson->SetArrayField(TEXT("runtime_wheel_stable_ids"), MakeIntArrayJson(RuntimeStableIds));
			PhaseJson->SetNumberField(TEXT("window_samples"), WindowSamples);
			PhaseJson->SetBoolField(TEXT("all_finite"), bLatestFinite && bWindowFinite);
			SteeringPhase = PhaseJson;
		}

		void StartBraking(FCirrovaTestHarness& Harness, ACirrovaTestVehicle* GroundVehicle)
		{
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
			if (!Latest)
			{
				Fail(TEXT("制动阶段开始前没有夹具遥测样本"));
				return;
			}
			BrakingStartSpeedMps = SampleSpeedMps(Latest);
			BrakingStartTime = Harness.GetTime();
			GroundVehicle->SetInputs(BrakingThrottle, BrakingSteering, BrakingBrake, DriveGear);
			PhaseStartElapsed = Elapsed;
			Phase = EPhase::Braking;
		}

		void EvaluateBraking(
			FCirrovaTestHarness& Harness,
			ACirrovaTestVehicle*,
			UCirrovaVehicleComponent* GroundComponent
		)
		{
			const double EndTime = Harness.GetTime();
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
			if (!Latest)
			{
				Fail(TEXT("制动阶段缺少夹具遥测样本"));
				return;
			}

			const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(0);
			int32 WindowSamples = 0;
			const bool bWindowFinite = WindowAllFinite(Samples, BrakingStartTime, EndTime, WindowSamples);
			const bool bLatestFinite = Latest->IsFinite();
			const float EndSpeedMps = SampleSpeedMps(Latest);
			const float SpeedDropMps = BrakingStartSpeedMps - EndSpeedMps;
			const float MaxTorqueCapacityNm = WindowMaxBrakeTorqueCapacity(
				Samples,
				BrakingStartTime,
				EndTime
			);

			TArray<int32> RuntimeStableIds;
			for (int32 WheelIndex = 0; WheelIndex < FixtureWheelCount; ++WheelIndex)
			{
				RuntimeStableIds.Add(GroundComponent->GetWheelStableId(WheelIndex));
			}

			AddCheck(bLatestFinite && bWindowFinite, TEXT("制动阶段遥测出现非有限值"));
			AddCheck(
				Latest->Wheels.Num() == FixtureWheelCount,
				FString::Printf(TEXT("制动阶段轮数 %d 不是 %d"), Latest->Wheels.Num(), FixtureWheelCount)
			);
			AddCheck(
				SpeedDropMps > BrakingMinSpeedDropMps,
				FString::Printf(
					TEXT("制动速度下降 %.3f m/s 小于 %.3f m/s（%.3f -> %.3f m/s）"),
					SpeedDropMps,
					BrakingMinSpeedDropMps,
					BrakingStartSpeedMps,
					EndSpeedMps
				)
			);
			AddCheck(
				MaxTorqueCapacityNm > BrakingMinTorqueCapacityNm,
				FString::Printf(
					TEXT("制动阶段最大制动力矩容量 %.3f N·m 小于 %.3f N·m"),
					MaxTorqueCapacityNm,
					BrakingMinTorqueCapacityNm
				)
			);

			AddMetric(TEXT("braking_speed_start_mps"), BrakingStartSpeedMps);
			AddMetric(TEXT("braking_speed_end_mps"), EndSpeedMps);
			AddMetric(TEXT("braking_speed_drop_mps"), SpeedDropMps);
			AddMetric(TEXT("braking_max_torque_capacity_nm"), MaxTorqueCapacityNm);
			AddMetric(TEXT("braking_window_samples"), WindowSamples);
			AddMetric(TEXT("braking_all_finite"), bLatestFinite && bWindowFinite ? 1.0 : 0.0);

			const TSharedPtr<FJsonObject> PhaseJson = MakeShared<FJsonObject>();
			PhaseJson->SetNumberField(TEXT("start_time"), BrakingStartTime);
			PhaseJson->SetNumberField(TEXT("end_time"), EndTime);
			PhaseJson->SetNumberField(TEXT("duration_s"), EndTime - BrakingStartTime);
			PhaseJson->SetObjectField(
				TEXT("inputs"),
				MakeInputsJson(BrakingThrottle, BrakingSteering, BrakingBrake, DriveGear)
			);
			PhaseJson->SetNumberField(TEXT("start_speed_mps"), BrakingStartSpeedMps);
			PhaseJson->SetNumberField(TEXT("end_speed_mps"), EndSpeedMps);
			PhaseJson->SetNumberField(TEXT("speed_drop_mps"), SpeedDropMps);
			PhaseJson->SetNumberField(TEXT("max_brake_torque_capacity_nm"), MaxTorqueCapacityNm);
			PhaseJson->SetArrayField(TEXT("runtime_wheel_stable_ids"), MakeIntArrayJson(RuntimeStableIds));
			PhaseJson->SetNumberField(TEXT("window_samples"), WindowSamples);
			PhaseJson->SetBoolField(TEXT("all_finite"), bLatestFinite && bWindowFinite);
			BrakingPhase = PhaseJson;
		}

		void StartAirborne(FCirrovaTestHarness& Harness, ACirrovaTestVehicle* GroundVehicle)
		{
			GroundVehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
			AirborneStartTime = Harness.GetTime();
			PhaseStartElapsed = Elapsed;
			Phase = EPhase::Airborne;
		}

		void EvaluateAirborne(FCirrovaTestHarness& Harness)
		{
			const double EndTime = Harness.GetTime();
			ACirrovaTestVehicle* AirVehicle = Harness.GetVehicle(1);
			UCirrovaVehicleComponent* AirComponent = AirVehicle ? AirVehicle->GetVehicleComponent() : nullptr;
			const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(1);
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(1);

			int32 WindowSamples = 0;
			bool bAllFinite = true;
			bool bWheelCountFour = true;
			int32 MaxContactCount = 0;
			for (const FCirrovaTestVehicleSample& Sample : Samples)
			{
				if (Sample.Time < AirborneStartTime || Sample.Time > EndTime) { continue; }
				++WindowSamples;
				bAllFinite &= Sample.IsFinite();
				if (Sample.Wheels.Num() != FixtureWheelCount) { bWheelCountFour = false; }
				int32 ContactCount = 0;
				for (const FCirrovaWheelState& Wheel : Sample.Wheels)
				{
					if (Wheel.bInContact) { ++ContactCount; }
				}
				MaxContactCount = FMath::Max(MaxContactCount, ContactCount);
			}

			const bool bLatestFinite = Latest && Latest->IsFinite();
			int32 LatestContactCount = 0;
			if (Latest)
			{
				for (const FCirrovaWheelState& Wheel : Latest->Wheels)
				{
					if (Wheel.bInContact) { ++LatestContactCount; }
				}
			}
			const float LatestHeightM = Latest ? static_cast<float>(Latest->Location.Z * 0.01) : 0.0f;

			AddCheck(AirVehicle && AirComponent, TEXT("离地夹具载具或组件缺失"));
			AddCheck(WindowSamples > 0, TEXT("离地阶段未采集到夹具样本"));
			AddCheck(bAllFinite && bLatestFinite, TEXT("离地夹具遥测出现非有限值"));
			AddCheck(bWheelCountFour, FString::Printf(TEXT("离地夹具轮数不是 %d"), FixtureWheelCount));
			AddCheck(
				MaxContactCount == 0 && LatestContactCount == 0,
				FString::Printf(
					TEXT("离地夹具存在接地车轮（窗口最大 %d，末帧 %d）"),
					MaxContactCount,
					LatestContactCount
				)
			);

			AddMetric(TEXT("airborne_window_samples"), WindowSamples);
			AddMetric(TEXT("airborne_max_contact_count"), MaxContactCount);
			AddMetric(TEXT("airborne_latest_contact_count"), LatestContactCount);
			AddMetric(TEXT("airborne_latest_height_m"), LatestHeightM);
			AddMetric(TEXT("airborne_all_finite"), bAllFinite && bLatestFinite ? 1.0 : 0.0);

			const TSharedPtr<FJsonObject> PhaseJson = MakeShared<FJsonObject>();
			PhaseJson->SetNumberField(TEXT("start_time"), AirborneStartTime);
			PhaseJson->SetNumberField(TEXT("end_time"), EndTime);
			PhaseJson->SetNumberField(TEXT("duration_s"), EndTime - AirborneStartTime);
			PhaseJson->SetObjectField(
				TEXT("inputs"),
				MakeInputsJson(0.0f, 0.0f, 0.0f, 0)
			);
			PhaseJson->SetBoolField(TEXT("gravity_disabled"), true);
			PhaseJson->SetNumberField(TEXT("window_samples"), WindowSamples);
			PhaseJson->SetNumberField(TEXT("max_contact_count"), MaxContactCount);
			PhaseJson->SetNumberField(TEXT("latest_contact_count"), LatestContactCount);
			PhaseJson->SetNumberField(TEXT("latest_height_m"), LatestHeightM);
			PhaseJson->SetBoolField(TEXT("all_finite"), bAllFinite && bLatestFinite);
			AirbornePhase = PhaseJson;
		}

		void StartRebuild(
			FCirrovaTestHarness& Harness,
			ACirrovaTestVehicle* GroundVehicle,
			UCirrovaVehicleComponent* GroundComponent
		)
		{
			GroundVehicle->SetInputs(0.0f, 0.0f, 0.0f, 0);
			RebuildBeforeConfigs = GroundComponent->WheelConfigs;
			RebuildBeforeRuntimeIds.Reset();
			for (int32 WheelIndex = 0; WheelIndex < GroundComponent->WheelConfigs.Num(); ++WheelIndex)
			{
				RebuildBeforeRuntimeIds.Add(GroundComponent->GetWheelStableId(WheelIndex));
			}
			RebuildEventStartIndex = Events.Num();
			RebuildStartTime = Harness.GetTime();
			RebuildError.Reset();
			bRebuildSucceeded = false;

			if (GroundComponent->WheelConfigs.Num() >= 2)
			{
				// 整项交换保留各自 StableId 与挂点，只改变轮序。
				Swap(GroundComponent->WheelConfigs[0], GroundComponent->WheelConfigs[1]);
				bRebuildSucceeded = GroundComponent->TryRebuildTopology(RebuildError);
			}
			else
			{
				RebuildError = TEXT("轮配置不足 2 项，无法交换");
			}
			AddCheck(
				bRebuildSucceeded,
				FString::Printf(TEXT("拓扑重建失败：%s"), *RebuildError)
			);
			PhaseStartElapsed = Elapsed;
			Phase = EPhase::Rebuild;
		}

		void EvaluateRebuildAndFinish(
			FCirrovaTestHarness& Harness,
			ACirrovaTestVehicle* GroundVehicle,
			UCirrovaVehicleComponent* GroundComponent
		)
		{
			const double EndTime = Harness.GetTime();
			const FCirrovaTestVehicleSample* Latest = Harness.GetLatest(0);
			const TArray<FCirrovaTestVehicleSample>& Samples = Harness.GetSamples(0);

			int32 PostSamples = 0;
			bool bPostFinite = true;
			for (const FCirrovaTestVehicleSample& Sample : Samples)
			{
				if (Sample.Time <= RebuildStartTime) { continue; }
				++PostSamples;
				bPostFinite &= Sample.IsFinite();
			}
			const bool bLatestFresh = Latest && Latest->Time > RebuildStartTime;
			const bool bLatestFinite = Latest && Latest->IsFinite();

			TArray<int32> AfterRuntimeIds;
			TArray<int32> AfterConfigIds;
			bool bRuntimeMatchesConfig = GroundComponent->WheelConfigs.Num() == FixtureWheelCount;
			for (int32 WheelIndex = 0; WheelIndex < GroundComponent->WheelConfigs.Num(); ++WheelIndex)
			{
				AfterConfigIds.Add(GroundComponent->WheelConfigs[WheelIndex].StableId);
				const int32 RuntimeId = GroundComponent->GetWheelStableId(WheelIndex);
				AfterRuntimeIds.Add(RuntimeId);
				if (RuntimeId != GroundComponent->WheelConfigs[WheelIndex].StableId)
				{
					bRuntimeMatchesConfig = false;
				}
			}

			const TArray<int32> ExpectedAfterIds = GroundFixtureStableIds();
			bool bExpectedOrder = AfterRuntimeIds.Num() == FixtureWheelCount;
			if (bExpectedOrder)
			{
				const int32 ExpectedOrder[FixtureWheelCount] = {
					ExpectedAfterIds[1],
					ExpectedAfterIds[0],
					ExpectedAfterIds[2],
					ExpectedAfterIds[3]
				};
				for (int32 WheelIndex = 0; WheelIndex < FixtureWheelCount; ++WheelIndex)
				{
					if (AfterRuntimeIds[WheelIndex] != ExpectedOrder[WheelIndex])
					{
						bExpectedOrder = false;
					}
				}
			}

			const bool bSwapIdentityPreserved = RebuildBeforeConfigs.Num() >= 2
				&& GroundComponent->WheelConfigs.Num() >= 2
				&& GroundComponent->WheelConfigs[0].StableId == RebuildBeforeConfigs[1].StableId
				&& GroundComponent->WheelConfigs[1].StableId == RebuildBeforeConfigs[0].StableId
				&& ExactVectorEqual(
					GroundComponent->WheelConfigs[0].MountLocation,
					RebuildBeforeConfigs[1].MountLocation
				)
				&& ExactVectorEqual(
					GroundComponent->WheelConfigs[1].MountLocation,
					RebuildBeforeConfigs[0].MountLocation
				);

			int32 AddedInRebuild = 0;
			int32 RemovedInRebuild = 0;
			bool bRebuildEventsValid = true;
			FString RebuildEventError;
			for (int32 EventIndex = FMath::Max(RebuildEventStartIndex, 0); EventIndex < Events.Num(); ++EventIndex)
			{
				const FRecordedEvent& Event = Events[EventIndex];
				if (Event.Type == TEXT("WheelAdded"))
				{
					++AddedInRebuild;
					if (!GroundComponent->GetWheelStates().IsValidIndex(Event.Index)
						|| GroundComponent->GetWheelStableId(Event.Index) != static_cast<int32>(Event.StableId))
					{
						bRebuildEventsValid = false;
						if (RebuildEventError.IsEmpty())
						{
							RebuildEventError = FString::Printf(
								TEXT("新增事件轮序/StableId 不符（索引 %d，StableId %lld）"),
								Event.Index,
								static_cast<long long>(Event.StableId)
							);
						}
					}
				}
				else if (Event.Type == TEXT("WheelRemoved"))
				{
					++RemovedInRebuild;
					if (!RebuildBeforeRuntimeIds.Contains(static_cast<int32>(Event.StableId)))
					{
						bRebuildEventsValid = false;
						if (RebuildEventError.IsEmpty())
						{
							RebuildEventError = FString::Printf(
								TEXT("移除事件 StableId %lld 不在重建前轮序 %s 中"),
								static_cast<long long>(Event.StableId),
								*FormatIdList(RebuildBeforeRuntimeIds)
							);
						}
					}
				}
			}

			bool bEventTimesMonotonic = true;
			for (int32 EventIndex = 0; EventIndex < Events.Num(); ++EventIndex)
			{
				const double EventTime = Events[EventIndex].Time;
				if (!FMath::IsFinite(EventTime)
					|| (EventIndex > 0 && EventTime < Events[EventIndex - 1].Time))
				{
					bEventTimesMonotonic = false;
					break;
				}
			}

			AddCheck(PostSamples > 0, TEXT("重建后没有新的载具样本"));
			AddCheck(
				bLatestFresh && bLatestFinite && bPostFinite,
				TEXT("重建后遥测未更新或出现非有限值")
			);
			AddCheck(
				GroundComponent->GetWheelStates().Num() == FixtureWheelCount,
				FString::Printf(
					TEXT("重建后轮数 %d 不是 %d"),
					GroundComponent->GetWheelStates().Num(),
					FixtureWheelCount
				)
			);
			AddCheck(
				bRuntimeMatchesConfig,
				FString::Printf(
					TEXT("重建后 GetWheelStableId 与显式轮配置不一致：运行时 %s，配置 %s"),
					*FormatIdList(AfterRuntimeIds),
					*FormatIdList(AfterConfigIds)
				)
			);
			AddCheck(
				bExpectedOrder,
				FString::Printf(
					TEXT("重建后轮序不符合交换结果：运行时 %s，期望 %d,%d,%d,%d"),
					*FormatIdList(AfterRuntimeIds),
					FixtureStableIds[1],
					FixtureStableIds[0],
					FixtureStableIds[2],
					FixtureStableIds[3]
				)
			);
			AddCheck(
				bSwapIdentityPreserved,
				TEXT("重建配置交换后 StableId/挂点与交换前不一致")
			);
			AddCheck(
				bRebuildEventsValid,
				FString::Printf(TEXT("重建轮增删事件与身份核对失败：%s"), *RebuildEventError)
			);
			AddCheck(bEventTimesMonotonic, TEXT("事件时间戳非有限或非递减"));

			AddMetric(TEXT("rebuild_success"), bRebuildSucceeded ? 1.0 : 0.0);
			AddMetric(TEXT("rebuild_getwheelstableid_0"), AfterRuntimeIds.IsValidIndex(0) ? AfterRuntimeIds[0] : -1);
			AddMetric(TEXT("rebuild_getwheelstableid_1"), AfterRuntimeIds.IsValidIndex(1) ? AfterRuntimeIds[1] : -1);
			AddMetric(TEXT("rebuild_getwheelstableid_2"), AfterRuntimeIds.IsValidIndex(2) ? AfterRuntimeIds[2] : -1);
			AddMetric(TEXT("rebuild_getwheelstableid_3"), AfterRuntimeIds.IsValidIndex(3) ? AfterRuntimeIds[3] : -1);
			AddMetric(TEXT("rebuild_events_added"), AddedInRebuild);
			AddMetric(TEXT("rebuild_events_removed"), RemovedInRebuild);
			AddMetric(TEXT("rebuild_post_samples"), PostSamples);
			AddMetric(
				TEXT("rebuild_post_finite"),
				bLatestFresh && bLatestFinite && bPostFinite ? 1.0 : 0.0
			);

			TArray<TSharedPtr<FJsonValue>> BeforeWheelValues;
			for (int32 Index = 0; Index < RebuildBeforeConfigs.Num(); ++Index)
			{
				FWheelConfigRecord Record;
				Record.StableId = RebuildBeforeConfigs[Index].StableId;
				Record.MountLocation = RebuildBeforeConfigs[Index].MountLocation;
				Record.bSteerable = RebuildBeforeConfigs[Index].bSteerable;
				Record.Radius = RebuildBeforeConfigs[Index].Radius;
				BeforeWheelValues.Add(MakeShared<FJsonValueObject>(MakeWheelConfigRecordJson(Index, Record)));
			}
			TArray<TSharedPtr<FJsonValue>> AfterWheelValues;
			for (int32 Index = 0; Index < GroundComponent->WheelConfigs.Num(); ++Index)
			{
				const FCirrovaWheelConfig& Config = GroundComponent->WheelConfigs[Index];
				FWheelConfigRecord Record;
				Record.StableId = Config.StableId;
				Record.MountLocation = Config.MountLocation;
				Record.bSteerable = Config.bSteerable;
				Record.Radius = Config.Radius;
				AfterWheelValues.Add(MakeShared<FJsonValueObject>(MakeWheelConfigRecordJson(Index, Record)));
			}

			const TSharedPtr<FJsonObject> PhaseJson = MakeShared<FJsonObject>();
			PhaseJson->SetNumberField(TEXT("start_time"), RebuildStartTime);
			PhaseJson->SetNumberField(TEXT("end_time"), EndTime);
			PhaseJson->SetNumberField(TEXT("duration_s"), EndTime - RebuildStartTime);
			PhaseJson->SetBoolField(TEXT("rebuild_succeeded"), bRebuildSucceeded);
			PhaseJson->SetStringField(TEXT("rebuild_error"), RebuildError);
			PhaseJson->SetArrayField(TEXT("before_wheel_configs"), BeforeWheelValues);
			PhaseJson->SetArrayField(TEXT("after_wheel_configs"), AfterWheelValues);
			PhaseJson->SetArrayField(TEXT("before_runtime_stable_ids"), MakeIntArrayJson(RebuildBeforeRuntimeIds));
			PhaseJson->SetArrayField(TEXT("after_runtime_stable_ids"), MakeIntArrayJson(AfterRuntimeIds));
			PhaseJson->SetArrayField(TEXT("after_config_stable_ids"), MakeIntArrayJson(AfterConfigIds));
			PhaseJson->SetNumberField(TEXT("event_start_index"), RebuildEventStartIndex);
			PhaseJson->SetNumberField(TEXT("event_count_total"), Events.Num());
			PhaseJson->SetNumberField(TEXT("events_added"), AddedInRebuild);
			PhaseJson->SetNumberField(TEXT("events_removed"), RemovedInRebuild);
			PhaseJson->SetBoolField(TEXT("events_valid"), bRebuildEventsValid);
			PhaseJson->SetBoolField(TEXT("event_times_monotonic"), bEventTimesMonotonic);
			PhaseJson->SetNumberField(TEXT("post_samples"), PostSamples);
			PhaseJson->SetBoolField(TEXT("post_finite"), bLatestFresh && bLatestFinite && bPostFinite);
			RebuildPhase = PhaseJson;

			Phase = EPhase::Finished;
			WriteBaselineAndComplete(Harness);
		}

		void WriteBaselineAndComplete(FCirrovaTestHarness& Harness)
		{
			const TArray<float>& StepMs = Harness.GetPhysicsStepMs();
			double SumStepMs = 0.0;
			double PeakStepMs = 0.0;
			double MinStepMs = 0.0;
			bool bHaveMinStep = false;
			int32 FiniteStepCount = 0;
			int32 NonFiniteStepCount = 0;
			TArray<TSharedPtr<FJsonValue>> StepValues;
			for (const float Step : StepMs)
			{
				if (!FMath::IsFinite(Step))
				{
					++NonFiniteStepCount;
					continue;
				}
				++FiniteStepCount;
				SumStepMs += Step;
				PeakStepMs = FMath::Max(PeakStepMs, static_cast<double>(Step));
				if (!bHaveMinStep || Step < MinStepMs)
				{
					MinStepMs = Step;
					bHaveMinStep = true;
				}
				StepValues.Add(MakeShared<FJsonValueNumber>(Step));
			}
			const double MeanStepMs = FiniteStepCount > 0
				? SumStepMs / static_cast<double>(FiniteStepCount)
				: 0.0;

			const FPlatformMemoryStats EndStats = FPlatformMemory::GetStats();
			const double EndUsedPhysicalMB = static_cast<double>(EndStats.UsedPhysical) / (1024.0 * 1024.0);
			const double EndPeakPhysicalMB = static_cast<double>(EndStats.PeakUsedPhysical) / (1024.0 * 1024.0);
			const double EndUsedVirtualMB = static_cast<double>(EndStats.UsedVirtual) / (1024.0 * 1024.0);
			const double EndPeakVirtualMB = static_cast<double>(EndStats.PeakUsedVirtual) / (1024.0 * 1024.0);
			const double DeltaUsedPhysicalMB = EndUsedPhysicalMB - StartUsedPhysicalMB;

			const TSharedPtr<FJsonObject> Root = MakeShared<FJsonObject>();
			Root->SetStringField(TEXT("scenario"), GetName());
			Root->SetStringField(TEXT("generated"), FDateTime::Now().ToString(TEXT("%Y-%m-%d %H:%M:%S")));
			Root->SetStringField(TEXT("output_dir"), Harness.GetOutputDir());

			const TSharedPtr<FJsonObject> Environment = MakeShared<FJsonObject>();
			Environment->SetStringField(TEXT("map"), MapName);
			Environment->SetStringField(TEXT("build_configuration"), BuildConfiguration);
			Environment->SetStringField(TEXT("platform"), PlatformName);
			Environment->SetBoolField(TEXT("fixed_frame_rate_enabled"), bFixedFrameRate);
			Environment->SetNumberField(TEXT("fixed_frame_rate_hz"), FixedFrameRateHz);
			Environment->SetStringField(
				TEXT("fixed_frame_rate_note"),
				FString(TEXT("测试子系统固定 60 Hz 逻辑帧；本轮不作多帧率覆盖"))
			);
			Root->SetObjectField(TEXT("environment"), Environment);

			const TSharedPtr<FJsonObject> Inputs = MakeShared<FJsonObject>();
			Inputs->SetObjectField(
				TEXT("straight"),
				MakeInputsJson(StraightThrottle, StraightSteering, StraightBrake, DriveGear)
			);
			Inputs->SetObjectField(
				TEXT("steering"),
				MakeInputsJson(SteeringThrottle, SteeringSteering, SteeringBrake, DriveGear)
			);
			Inputs->SetObjectField(
				TEXT("braking"),
				MakeInputsJson(BrakingThrottle, BrakingSteering, BrakingBrake, DriveGear)
			);
			Inputs->SetObjectField(TEXT("airborne"), MakeInputsJson(0.0f, 0.0f, 0.0f, 0));
			Inputs->SetObjectField(TEXT("rebuild"), MakeInputsJson(0.0f, 0.0f, 0.0f, 0));
			Inputs->SetArrayField(TEXT("fixture_wheel_stable_ids"), MakeIntArrayJson(GroundFixtureStableIds()));
			Inputs->SetArrayField(TEXT("airborne_wheel_stable_ids"), MakeIntArrayJson(AirFixtureStableIds()));
			Inputs->SetNumberField(TEXT("settle_seconds"), SettleSeconds);
			Inputs->SetNumberField(TEXT("straight_seconds"), StraightSeconds);
			Inputs->SetNumberField(TEXT("steering_seconds"), SteeringSeconds);
			Inputs->SetNumberField(TEXT("braking_seconds"), BrakingSeconds);
			Inputs->SetNumberField(TEXT("airborne_seconds"), AirborneSeconds);
			Inputs->SetNumberField(TEXT("rebuild_seconds"), RebuildSeconds);
			Root->SetObjectField(TEXT("inputs"), Inputs);

			const TSharedPtr<FJsonObject> Tolerances = MakeShared<FJsonObject>();
			Tolerances->SetNumberField(
				TEXT("straight_min_forward_displacement_m"),
				StraightMinForwardDisplacementM
			);
			Tolerances->SetNumberField(TEXT("straight_min_forward_speed_mps"), StraightMinForwardSpeedMps);
			Tolerances->SetNumberField(
				TEXT("straight_min_wheel_angle_delta_rad"),
				StraightMinWheelAngleDeltaRad
			);
			Tolerances->SetNumberField(TEXT("ground_contact_fraction_min"), GroundContactFractionMin);
			Tolerances->SetNumberField(TEXT("steering_min_front_angle_deg"), SteeringMinFrontAngleDeg);
			Tolerances->SetNumberField(TEXT("steering_max_rear_angle_deg"), SteeringMaxRearAngleDeg);
			Tolerances->SetNumberField(TEXT("steering_min_heading_delta_deg"), SteeringMinHeadingDeltaDeg);
			Tolerances->SetNumberField(
				TEXT("steering_min_lateral_displacement_m"),
				SteeringMinLateralDisplacementM
			);
			Tolerances->SetNumberField(TEXT("braking_min_speed_drop_mps"), BrakingMinSpeedDropMps);
			Tolerances->SetNumberField(
				TEXT("braking_min_torque_capacity_nm"),
				BrakingMinTorqueCapacityNm
			);
			Root->SetObjectField(TEXT("physical_tolerances"), Tolerances);

			const TSharedPtr<FJsonObject> Prediction = MakeShared<FJsonObject>();
			Prediction->SetBoolField(
				TEXT("engine_is_network_physics_prediction_enabled"),
				EnginePredictionEnabled
			);
			Root->SetObjectField(TEXT("network_prediction"), Prediction);

			TArray<TSharedPtr<FJsonValue>> OldValues;
			for (const FVehicleSnapshot& Snapshot : OldSnapshots)
			{
				OldValues.Add(MakeShared<FJsonValueObject>(MakeVehicleSnapshotJson(Snapshot)));
			}
			Root->SetArrayField(TEXT("old_vehicles"), OldValues);

			TArray<TSharedPtr<FJsonValue>> FixtureValues;
			for (const FVehicleSnapshot& Snapshot : FixtureSnapshots)
			{
				FixtureValues.Add(MakeShared<FJsonValueObject>(MakeVehicleSnapshotJson(Snapshot)));
			}
			Root->SetArrayField(TEXT("fixtures"), FixtureValues);

			const TSharedPtr<FJsonObject> Phases = MakeShared<FJsonObject>();
			if (StraightPhase) { Phases->SetObjectField(TEXT("straight"), StraightPhase); }
			if (SteeringPhase) { Phases->SetObjectField(TEXT("steering"), SteeringPhase); }
			if (BrakingPhase) { Phases->SetObjectField(TEXT("braking"), BrakingPhase); }
			if (AirbornePhase) { Phases->SetObjectField(TEXT("airborne"), AirbornePhase); }
			if (RebuildPhase) { Phases->SetObjectField(TEXT("rebuild"), RebuildPhase); }
			Root->SetObjectField(TEXT("phases"), Phases);

			TArray<TSharedPtr<FJsonValue>> EventValues;
			for (int32 EventIndex = 0; EventIndex < Events.Num(); ++EventIndex)
			{
				const FRecordedEvent& Event = Events[EventIndex];
				const TSharedPtr<FJsonObject> EventObject = MakeShared<FJsonObject>();
				EventObject->SetNumberField(TEXT("sequence"), EventIndex);
				EventObject->SetNumberField(TEXT("time"), Event.Time);
				EventObject->SetStringField(TEXT("type"), Event.Type);
				EventObject->SetNumberField(TEXT("wheel_index"), Event.Index);
				EventObject->SetNumberField(TEXT("stable_id"), static_cast<double>(Event.StableId));
				EventObject->SetBoolField(TEXT("value"), Event.bValue);
				EventValues.Add(MakeShared<FJsonValueObject>(EventObject));
			}
			Root->SetArrayField(TEXT("events"), EventValues);

			const TSharedPtr<FJsonObject> Performance = MakeShared<FJsonObject>();
			Performance->SetNumberField(TEXT("physics_step_count"), StepMs.Num());
			Performance->SetNumberField(TEXT("physics_step_finite_count"), FiniteStepCount);
			Performance->SetNumberField(TEXT("physics_step_non_finite_count"), NonFiniteStepCount);
			Performance->SetNumberField(TEXT("mean_ms"), MeanStepMs);
			Performance->SetNumberField(TEXT("peak_ms"), PeakStepMs);
			Performance->SetNumberField(TEXT("min_ms"), MinStepMs);
			Performance->SetNumberField(TEXT("last_ms"), Harness.GetLastStepMs());
			Performance->SetNumberField(TEXT("harness_average_ms"), Harness.GetAverageStepMs());
			Performance->SetNumberField(TEXT("harness_peak_ms"), Harness.GetPeakStepMs());
			Performance->SetArrayField(TEXT("samples_ms"), StepValues);
			Root->SetObjectField(TEXT("performance"), Performance);

			const TSharedPtr<FJsonObject> Memory = MakeShared<FJsonObject>();
			Memory->SetNumberField(TEXT("start_used_physical_mb"), StartUsedPhysicalMB);
			Memory->SetNumberField(TEXT("start_peak_physical_mb"), StartPeakPhysicalMB);
			Memory->SetNumberField(TEXT("start_used_virtual_mb"), StartUsedVirtualMB);
			Memory->SetNumberField(TEXT("start_peak_virtual_mb"), StartPeakVirtualMB);
			Memory->SetNumberField(TEXT("end_used_physical_mb"), EndUsedPhysicalMB);
			Memory->SetNumberField(TEXT("end_peak_physical_mb"), EndPeakPhysicalMB);
			Memory->SetNumberField(TEXT("end_used_virtual_mb"), EndUsedVirtualMB);
			Memory->SetNumberField(TEXT("end_peak_virtual_mb"), EndPeakVirtualMB);
			Memory->SetNumberField(TEXT("delta_used_physical_mb"), DeltaUsedPhysicalMB);
			Root->SetObjectField(TEXT("memory"), Memory);

			const FString BaselinePath = FPaths::Combine(Harness.GetOutputDir(), TEXT("Legacy-baseline.json"));
			FString BaselineJson;
			const TSharedRef<TJsonWriter<TCHAR, TPrettyJsonPrintPolicy<TCHAR>>> Writer =
				TJsonWriterFactory<TCHAR, TPrettyJsonPrintPolicy<TCHAR>>::Create(&BaselineJson);
			const bool bSerialized = FJsonSerializer::Serialize(Root.ToSharedRef(), Writer);
			AddCheck(bSerialized, TEXT("旧车基线 JSON 序列化失败"));
			const bool bSaved = FFileHelper::SaveStringToFile(
				BaselineJson,
				*BaselinePath,
				FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM
			);
			AddCheck(bSaved, FString::Printf(TEXT("旧车基线文件写入失败：%s"), *BaselinePath));

			FString ReadBack;
			const bool bRead = FFileHelper::LoadFileToString(ReadBack, *BaselinePath);
			AddCheck(
				bRead && !ReadBack.IsEmpty(),
				FString::Printf(TEXT("旧车基线文件不可读取或为空：%s"), *BaselinePath)
			);

			AddMetric(TEXT("old_vehicle_count"), OldSnapshots.Num());
			AddMetric(TEXT("fixture_count"), FixtureSnapshots.Num());
			AddMetric(TEXT("network_prediction_engine_enabled"), EnginePredictionEnabled ? 1.0 : 0.0);
			AddMetric(TEXT("event_count"), Events.Num());
			AddMetric(TEXT("physics_step_count"), StepMs.Num());
			AddMetric(TEXT("physics_step_mean_ms"), MeanStepMs);
			AddMetric(TEXT("physics_step_peak_ms"), PeakStepMs);
			AddMetric(TEXT("physics_step_last_ms"), Harness.GetLastStepMs());
			AddMetric(TEXT("memory_used_physical_mb"), EndUsedPhysicalMB);
			AddMetric(TEXT("memory_peak_physical_mb"), EndPeakPhysicalMB);
			AddMetric(TEXT("memory_delta_used_physical_mb"), DeltaUsedPhysicalMB);
			AddMetric(TEXT("baseline_file_chars"), ReadBack.Len());

			UnbindEvents();
			Complete(FString::Printf(
				TEXT("旧车基线：旧车 %d 辆，夹具 %d 辆，事件 %d 条，步耗时均值 %.3f ms / 峰值 %.3f ms"),
				OldSnapshots.Num(),
				FixtureSnapshots.Num(),
				Events.Num(),
				MeanStepMs,
				PeakStepMs
			));
		}

		EPhase Phase = EPhase::Settle;
		float PhaseStartElapsed = 0.0f;

		FCirrovaTestHarness* EventHarness = nullptr;
		TWeakObjectPtr<UCirrovaVehicleComponent> BoundComponent;
		FDelegateHandle WheelAddedHandle;
		FDelegateHandle WheelRemovedHandle;
		FDelegateHandle PlanRevisionHandle;
		FDelegateHandle WheelTouchHandle;
		FDelegateHandle SuspensionBottomedHandle;
		FDelegateHandle VehicleResetHandle;
		bool bEventsUnbound = false;
		TArray<FRecordedEvent> Events;

		FString MapName;
		FString BuildConfiguration;
		FString PlatformName;
		bool bFixedFrameRate = false;
		float FixedFrameRateHz = 0.0f;
		bool EnginePredictionEnabled = false;

		double StartUsedPhysicalMB = 0.0;
		double StartPeakPhysicalMB = 0.0;
		double StartUsedVirtualMB = 0.0;
		double StartPeakVirtualMB = 0.0;

		TArray<FVehicleSnapshot> OldSnapshots;
		TArray<FVehicleSnapshot> FixtureSnapshots;

		FVector StraightStartLocation = FVector::ZeroVector;
		FQuat StraightStartRotation = FQuat::Identity;
		TArray<FCirrovaWheelState> StraightStartWheels;
		double StraightStartTime = 0.0;

		FVector SteeringStartLocation = FVector::ZeroVector;
		FQuat SteeringStartRotation = FQuat::Identity;
		double SteeringStartTime = 0.0;

		float BrakingStartSpeedMps = 0.0f;
		double BrakingStartTime = 0.0;

		double AirborneStartTime = 0.0;

		TArray<FCirrovaWheelConfig> RebuildBeforeConfigs;
		TArray<int32> RebuildBeforeRuntimeIds;
		int32 RebuildEventStartIndex = 0;
		double RebuildStartTime = 0.0;
		FString RebuildError;
		bool bRebuildSucceeded = false;

		TSharedPtr<FJsonObject> StraightPhase;
		TSharedPtr<FJsonObject> SteeringPhase;
		TSharedPtr<FJsonObject> BrakingPhase;
		TSharedPtr<FJsonObject> AirbornePhase;
		TSharedPtr<FJsonObject> RebuildPhase;
	};

#pragma endregion
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateLegacyBaselineScenario()
{
	return MakeUnique<FT114LegacyBaselineScenario>();
}
