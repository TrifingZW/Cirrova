#include "CirrovaTestScenarios.h"

#include "CirrovaAuthoring.h"
#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaInputContract.h"
#include "CirrovaModule.h"
#include "CirrovaModuleClassCatalog.h"
#include "CirrovaModuleGraphCompiler.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaPhysicsStrategy.h"
#include "CirrovaPlanRevision.h"
#include "CirrovaSimulationSimulator.h"
#include "CirrovaSimulationTopology.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleRuntime.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"
#include <limits>

namespace
{
	FCirrovaGraphModule& AddNode(
		UCirrovaModuleGraph& Graph,
		const int64 StableId,
		UClass* ModuleClass,
		const FTransform& LocalTransform = FTransform::Identity)
	{
		UCirrovaModule* Module = CreateModuleInstance(&Graph, ModuleClass);
		FCirrovaGraphModule& Node = Graph.Modules.AddDefaulted_GetRef();
		Node.StableId = StableId;
		Node.bEnabled = true;
		Node.LocalTransform = LocalTransform;
		Node.Module = Module;
		return Node;
	}

	FCirrovaGraphEdge& AddEdge(
		UCirrovaModuleGraph& Graph,
		const int64 StableId,
		const int64 SourceId,
		const FName SourcePort,
		const int64 TargetId,
		const FName TargetPort)
	{
		FCirrovaGraphEdge& Edge = Graph.Edges.AddDefaulted_GetRef();
		Edge.StableId = StableId;
		Edge.Source.NodeId = SourceId;
		Edge.Source.Port = SourcePort;
		Edge.Target.NodeId = TargetId;
		Edge.Target.Port = TargetPort;
		return Edge;
	}

	bool DiagnosticsContain(const TArray<FCirrovaModuleGraphCompileDiagnostic>& Diagnostics, const FName Code)
	{
		for (const FCirrovaModuleGraphCompileDiagnostic& Diagnostic : Diagnostics)
		{
			if (Diagnostic.Code == Code) { return true; }
		}
		return false;
	}

	bool CompilerRejects(const UCirrovaModuleGraph& Graph, const TArray<FName>& ExpectedCodes)
	{
		FCirrovaModuleGraphCompiler Compiler;
		TArray<FCirrovaInputContractEntry> Contract;
		FString Error;
		if (Compiler.Compile(Graph, Contract, true, Error)) { return false; }
		const TArray<FCirrovaModuleGraphCompileDiagnostic>& Diagnostics = Compiler.GetLastDiagnostics();
		for (const FName Code : ExpectedCodes)
		{
			if (!DiagnosticsContain(Diagnostics, Code)) { return false; }
		}
		return !Error.IsEmpty();
	}

	TStrongObjectPtr<UCirrovaModuleGraph> MakeDefaultGraphForTests()
	{
		TStrongObjectPtr<UCirrovaVehicleComponent> Component(
			NewObject<UCirrovaVehicleComponent>(GetTransientPackage()));
		TArray<FCirrovaWheelConfig> Wheels;
		Wheels.SetNum(4);
		const FVector Locations[4] = {
			FVector(140, -80, 0), FVector(140, 80, 0), FVector(-140, -80, 0), FVector(-140, 80, 0)
		};
		for (int32 Index = 0; Index < 4; ++Index)
		{
			Wheels[Index].StableId = Index;
			Wheels[Index].MountLocation = Locations[Index];
			Wheels[Index].bSteerable = Index < 2;
		}
		return TStrongObjectPtr<UCirrovaModuleGraph>(MakeDefaultVehicleGraph(
			GetTransientPackage(),
			Wheels,
			TArray<FCirrovaAxleConfig>(),
			ECirrovaDriveLayout::AWD,
			*Component));
	}

	FCirrovaModulePortDecl MakePortDecl(
		const TCHAR* Name,
		const CirrovaSimulation::EDomain Domain,
		const CirrovaSimulation::EDirection Direction,
		const int32 MaxConnections)
	{
		FCirrovaModulePortDecl Port;
		Port.Name = FName(Name);
		Port.Domain = Domain;
		Port.Direction = Direction;
		Port.MaxConnections = MaxConnections;
		return Port;
	}

	TArray<FCirrovaModulePortDecl> ExpectedPortsForType(const FName TypeId)
	{
		TArray<FCirrovaModulePortDecl> Ports;
		if (TypeId == FName(TEXT("Engine")))
		{
			Ports.Add(MakePortDecl(TEXT("throttle"), CirrovaSimulation::EDomain::SignalScalar, CirrovaSimulation::EDirection::Input, 1));
			Ports.Add(MakePortDecl(TEXT("shaft"), CirrovaSimulation::EDomain::Rotational1D, CirrovaSimulation::EDirection::Output, 8));
		}
		else if (TypeId == FName(TEXT("Wheel")))
		{
			Ports.Add(MakePortDecl(TEXT("shaft"), CirrovaSimulation::EDomain::Rotational1D, CirrovaSimulation::EDirection::Bidirectional, 2));
			Ports.Add(MakePortDecl(TEXT("mount"), CirrovaSimulation::EDomain::Spatial6DoF, CirrovaSimulation::EDirection::Bidirectional, 1));
		}
		else if (TypeId == FName(TEXT("Gearbox")))
		{
			Ports.Add(MakePortDecl(TEXT("gear"), CirrovaSimulation::EDomain::SignalScalar, CirrovaSimulation::EDirection::Input, 1));
			Ports.Add(MakePortDecl(TEXT("in"), CirrovaSimulation::EDomain::Rotational1D, CirrovaSimulation::EDirection::Input, 1));
			Ports.Add(MakePortDecl(TEXT("out"), CirrovaSimulation::EDomain::Rotational1D, CirrovaSimulation::EDirection::Output, 1));
		}
		else if (TypeId == FName(TEXT("ShaftLoad")))
		{
			Ports.Add(MakePortDecl(TEXT("shaft"), CirrovaSimulation::EDomain::Rotational1D, CirrovaSimulation::EDirection::Bidirectional, 1));
			Ports.Add(MakePortDecl(TEXT("load"), CirrovaSimulation::EDomain::SignalScalar, CirrovaSimulation::EDirection::Input, 1));
		}
		return Ports;
	}

	/** T122：默认四轮载具图显式模块一对一编译。 */
	class FT122StandardCompositionScenario final : public FCirrovaTestScenario
	{
	public:
		FT122StandardCompositionScenario() : FCirrovaTestScenario(TEXT("T122"), 20.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			TStrongObjectPtr<UCirrovaModuleGraph> Graph = MakeDefaultGraphForTests();
			AddCheck(Graph.IsValid(), TEXT("T122 默认模块图创建失败"));
			if (!Graph.IsValid())
			{
				Complete(TEXT(""));
				return;
			}
			int32 WheelCount = 0;
			int32 SuspensionCount = 0;
			int32 KnuckleCount = 0;
			for (const FCirrovaGraphModule& Node : Graph->Modules)
			{
				if (!Node.Module) { continue; }
				const FName TypeId = Node.Module->TypeId;
				if (TypeId == FName(TEXT("Wheel"))) { ++WheelCount; }
				if (TypeId == FName(TEXT("Suspension"))) { ++SuspensionCount; }
				if (TypeId == FName(TEXT("SteeringKnuckle"))) { ++KnuckleCount; }
			}
			AddCheck(WheelCount == 4, TEXT("T122 默认图 Wheel 模块数量不是 4"));
			AddCheck(SuspensionCount == 4, TEXT("T122 默认图 Suspension 模块数量不是 4"));
			AddCheck(KnuckleCount == 4, TEXT("T122 默认图 SteeringKnuckle 模块数量不是 4"));

			FCirrovaModuleGraphCompiler Compiler;
			TArray<FCirrovaInputContractEntry> Contract;
			FString Error;
			AddCheck(Compiler.Compile(*Graph, Contract, true, Error),
				TEXT("T122 默认图编译失败：") + Error);
			const TSharedPtr<FCirrovaModulePlan, ESPMode::ThreadSafe>& Plan = Compiler.GetPlan();
			AddCheck(Plan.IsValid() && Plan->Simulator != nullptr, TEXT("T122 未生成计划/仿真器"));
			if (Plan.IsValid() && Plan->Simulator)
			{
				const CirrovaSimulation::FTopology& Topology = Plan->Simulator->Topology();
				AddCheck(Topology.NodeIds().size() == static_cast<size_t>(Graph->Modules.Num()),
					TEXT("T122 运行节点数量与模块实例数量不一致（隐藏展开）"));
				AddCheck(Plan->Simulator->Compiled().SpatialLinks().size() == 12,
					TEXT("T122 空间链数量不是 12（4 悬挂 + 4 转向节 + 4 车轮）"));
				AddCheck(Plan->Simulator->Compiled().Modules().size()
					== static_cast<size_t>(Graph->Modules.Num()),
					TEXT("T122 编译模块表数量与模块实例数量不一致"));
				AddCheck(!Plan->Effectors.IsEmpty(), TEXT("T122 计划效应器列表为空"));
			}
			Complete(TEXT("T122 默认四轮显式模块图一对一编译通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T123：模块图 JSON 版本 4 序列化与实例重建往返。 */
	class FT123GraphJsonRoundTripScenario final : public FCirrovaTestScenario
	{
	public:
		FT123GraphJsonRoundTripScenario() : FCirrovaTestScenario(TEXT("T123"), 25.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			TStrongObjectPtr<UCirrovaModuleGraph> Graph = MakeDefaultGraphForTests();
			if (!Graph.IsValid())
			{
				AddFailure(TEXT("T123 默认图创建失败"));
				Complete(TEXT(""));
				return;
			}
			// 改写一个物理策略参数与角色绑定，验证反思导出与导入。
			for (FCirrovaGraphModule& Node : Graph->Modules)
			{
				if (Node.Module && Node.Module->TypeId == FName(TEXT("Engine")))
				{
					if (UEnginePhysicsStrategy* Strategy = Cast<UEnginePhysicsStrategy>(Node.Module->GetPhysics()))
					{
						Strategy->MaxTorque = 777.0f;
						Strategy->IdleTorqueLimit = 33.0f;
					}
					FCirrovaModuleRoleBinding& Binding = Node.RoleBindings.AddDefaulted_GetRef();
					Binding.SlotName = FName(TEXT("Engine"));
					Binding.RoleName = FName(TEXT("T123Engine"));
				}
			}
			FString Json;
			FString Error;
			AddCheck(SerializeModuleGraphJson(*Graph, Json, Error),
				TEXT("T123 序列化失败：") + Error);
			AddCheck(Json.Contains(TEXT("\"Version\":4")), TEXT("T123 JSON 版本不是 4"));
			AddCheck(Json.Contains(TEXT("T123Engine"), ESearchCase::CaseSensitive),
				TEXT("T123 JSON 缺少角色绑定"));
			AddCheck(Json.Contains(TEXT("777"), ESearchCase::CaseSensitive)
				&& Json.Contains(TEXT("IdleTorqueLimit"), ESearchCase::CaseSensitive),
				TEXT("T123 JSON 缺少物理策略反射参数"));

			UCirrovaModuleGraph* Parsed = nullptr;
			AddCheck(DeserializeModuleGraphJson(Json, GetTransientPackage(), Parsed, Error),
				TEXT("T123 反序列化失败：") + Error);
			if (Parsed)
			{
				TStrongObjectPtr<UCirrovaModuleGraph> ParsedRef(Parsed);
				int32 EngineCount = 0;
				for (const FCirrovaGraphModule& Node : Parsed->Modules)
				{
					if (!Node.Module || Node.Module->TypeId != FName(TEXT("Engine"))) { continue; }
					++EngineCount;
					const UEnginePhysicsStrategy* Strategy =
						Cast<UEnginePhysicsStrategy>(Node.Module->GetPhysics());
					AddCheck(Strategy && FMath::IsNearlyEqual(Strategy->MaxTorque, 777.0f, 1e-2f),
						TEXT("T123 反序列化 Engine MaxTorque 丢失"));
					AddCheck(Node.RoleBindings.ContainsByPredicate(
							[](const FCirrovaModuleRoleBinding& Binding)
							{
								return Binding.SlotName == FName(TEXT("Engine"))
									&& Binding.RoleName == FName(TEXT("T123Engine"));
							}),
						TEXT("T123 反序列化角色绑定丢失"));
				}
				AddCheck(EngineCount >= 1, TEXT("T123 反序列化后缺少 Engine 模块"));
				FString Resaved;
				AddCheck(SerializeModuleGraphJson(*Parsed, Resaved, Error),
					TEXT("T123 重新序列化失败：") + Error);
				AddCheck(Resaved.Equals(Json, ESearchCase::CaseSensitive),
					TEXT("T123 JSON 往返文本不一致"));
				TArray<FCirrovaModuleGraphCompileDiagnostic> Diagnostics;
				AddCheck(FCirrovaModuleGraphCompiler::Validate(*Parsed, TArray<FCirrovaInputContractEntry>(), 0, Diagnostics),
					TEXT("T123 反序列化图编译校验失败"));
			}
			else
			{
				FailureJsonCheck(Json);
			}
			Complete(TEXT("T123 模块图 JSON 版本 4 往返与实例重建通过"));
		}

		void FailureJsonCheck(const FString& Json) const
		{
			(void)Json;
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T124：模块类替换与属性保留后的编译。 */
	class FT124ModuleClassReplacementCompileScenario final : public FCirrovaTestScenario
	{
	public:
		FT124ModuleClassReplacementCompileScenario() : FCirrovaTestScenario(TEXT("T124"), 15.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			TStrongObjectPtr<UCirrovaModuleGraph> Graph = MakeDefaultGraphForTests();
			if (!Graph.IsValid())
			{
				AddFailure(TEXT("T124 默认图创建失败"));
				Complete(TEXT(""));
				return;
			}
			TStrongObjectPtr<UCirrovaVehicleDefinition> Definition(
				NewObject<UCirrovaVehicleDefinition>(GetTransientPackage()));
			Definition->ModuleGraph = Graph.Get();
			Definition->InputContract = CirrovaInputContract::BuildDefaultContract();
			CirrovaAuthoring::FCirrovaAuthoringSession Session;
			Session.InitializeFromDefinition(Definition.Get());
			const FCirrovaGraphModule* Engine = nullptr;
			for (const FCirrovaGraphModule& Node : Session.GetModuleGraph()->Modules)
			{
				if (Node.Module && Node.Module->TypeId == FName(TEXT("Engine")))
				{
					Engine = &Node;
					break;
				}
			}
			AddCheck(Engine != nullptr, TEXT("T124 缺少 Engine 模块"));
			if (!Engine)
			{
				Complete(TEXT(""));
				return;
			}
			const int64 EngineId = Engine->StableId;
			AddCheck(Session.SetModuleParameter(EngineId, FName(TEXT("MaxTorque")), 640.0f),
				TEXT("T124 设置 MaxTorque 失败"));
			AddCheck(Session.SetModuleClass(EngineId, UMotorModule::StaticClass()),
				TEXT("T124 替换为 Motor 失败"));
			const FCirrovaGraphModule* Replaced = Session.GetModuleGraph()->FindModule(EngineId);
			AddCheck(Replaced && Replaced->Module && Replaced->Module->TypeId == FName(TEXT("Motor")),
				TEXT("T124 替换后类型不是 Motor"));
			const UMotorPhysicsStrategy* Motor = Replaced && Replaced->Module
				? Cast<UMotorPhysicsStrategy>(Replaced->Module->GetPhysics()) : nullptr;
			AddCheck(Motor && FMath::IsNearlyEqual(Motor->MaxTorque, 640.0f, 1e-3f),
				TEXT("T124 替换后兼容参数未保留"));
			FCirrovaModuleGraphCompiler Compiler;
			FString Error;
			const CirrovaAuthoring::FCirrovaAuthoringSnapshot SessionSnapshot = Session.GetSnapshot();
			AddCheck(Compiler.Compile(*Session.GetModuleGraph(), SessionSnapshot.InputContract, true, Error),
				TEXT("T124 替换类后的图编译失败：") + Error);
			// 使用不同端口契约替换应触发编写层校验诊断。
			AddCheck(Session.SetModuleClass(EngineId, UShaftLoadModule::StaticClass()),
				TEXT("T124 替换为 ShaftLoad 失败"));
			AddCheck(!Session.SetModuleParameter(EngineId, FName(TEXT("MaxRPM")), 1000.0f),
				TEXT("T124 替换为 ShaftLoad 后旧 Motor 参数不应仍可写"));
			Complete(TEXT("T124 模块类替换参数保留与图编译通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T125：模块契约与蓝图边界诊断。 */
	class FT125ModuleContractBoundaryScenario final : public FCirrovaTestScenario
	{
	public:
		FT125ModuleContractBoundaryScenario() : FCirrovaTestScenario(TEXT("T125"), 10.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			AddCheck(UCirrovaModule::StaticClass()->HasAnyClassFlags(CLASS_Abstract),
				TEXT("T125 模块基类应为抽象类"));
			AddCheck(UCirrovaModule::StaticClass()->GetBoolMetaDataHierarchical(FName(TEXT("IsBlueprintBase"))),
				TEXT("T125 模块基类应可蓝图化"));
			bool bHasGameplayEvent = false;
			for (TFieldIterator<UFunction> It(UCirrovaModule::StaticClass()); It; ++It)
			{
				if (It->GetFName() == FName(TEXT("OnModuleGameplayStart")))
				{
					bHasGameplayEvent = It->HasAnyFunctionFlags(FUNC_BlueprintEvent);
				}
			}
			AddCheck(bHasGameplayEvent, TEXT("T125 模块蓝图原生事件契约缺失"));
			for (TFieldIterator<UFunction> It(UCirrovaPhysicsStrategy::StaticClass()); It; ++It)
			{
				AddCheck(It->GetFName() != FName(TEXT("BuildRuntime")),
					TEXT("T125 物理策略编译契约不应暴露为 UFUNCTION"));
			}

			// 端口契约不匹配：修改模块端口后编译诊断。
			TStrongObjectPtr<UCirrovaModuleGraph> Graph(
				NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
			FCirrovaGraphModule& Node = AddNode(*Graph, 5, UEngineModule::StaticClass());
			if (Node.Module && Node.Module->Ports.Num() > 0)
			{
				Node.Module->Ports[0].Name = FName(TEXT("renamed_throttle"));
			}
			AddCheck(CompilerRejects(*Graph, { FName(TEXT("ModuleGraph.ModuleContract")) }),
				TEXT("T125 端口契约不一致应被编译拒绝"));
			Complete(TEXT("T125 模块契约与蓝图边界诊断通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T126：模块图编译诊断代码与错误文本。 */
	class FT126DiagnosticsScenario final : public FCirrovaTestScenario
	{
	public:
		FT126DiagnosticsScenario() : FCirrovaTestScenario(TEXT("T126"), 10.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Graph(
					NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
				FCirrovaGraphModule& Node = Graph->Modules.AddDefaulted_GetRef();
				Node.StableId = 1;
				AddCheck(CompilerRejects(*Graph, { FName(TEXT("ModuleGraph.ModuleMissing")) }),
					TEXT("T126 缺少模块实例诊断缺失"));
			}
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Graph(
					NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
				AddNode(*Graph, 1, UThrusterModule::StaticClass());
				AddNode(*Graph, 1, UFireworkModule::StaticClass());
				AddCheck(CompilerRejects(*Graph, { FName(TEXT("ModuleGraph.DuplicateStableId")) }),
					TEXT("T126 重复稳定 ID 诊断缺失"));
			}
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Graph(
					NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
				AddNode(*Graph, 1, UThrusterModule::StaticClass());
				AddEdge(*Graph, 1, 1, FName(TEXT("trigger")), 999, FName(TEXT("trigger")));
				AddCheck(CompilerRejects(*Graph, { FName(TEXT("ModuleGraph.EdgeUnknownNode")) }),
					TEXT("T126 未知节点诊断缺失"));
			}
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Graph(
					NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
				AddNode(*Graph, 1, UThrusterModule::StaticClass());
				AddNode(*Graph, 2, UFireworkModule::StaticClass());
				AddEdge(*Graph, 1, 1, FName(TEXT("trigger")), 2, FName(TEXT("trigger")));
				AddCheck(CompilerRejects(*Graph, { FName(TEXT("ModuleGraph.EdgeDirection")) }),
					TEXT("T126 端口方向诊断缺失"));
			}
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Graph(
					NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
				AddNode(*Graph, 1, UThrusterModule::StaticClass());
				AddNode(*Graph, 2, UFireworkModule::StaticClass());
				AddEdge(*Graph, 1, 1, FName(TEXT("trigger")), 2, FName(TEXT("no_such_port")));
				AddCheck(CompilerRejects(*Graph, { FName(TEXT("ModuleGraph.EdgeUnknownPort")) }),
					TEXT("T126 未知端口诊断缺失"));
			}
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Graph(
					NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
				UCirrovaModule* Module = CreateModuleInstance(Graph.Get(), UThrusterModule::StaticClass());
				FCirrovaGraphModule& Node = Graph->Modules.AddDefaulted_GetRef();
				Node.StableId = 4;
				Node.Module = Module;
				Node.LocalTransform = FTransform(FVector(std::numeric_limits<float>::quiet_NaN(), 0, 0));
				AddCheck(CompilerRejects(*Graph, { FName(TEXT("ModuleGraph.InvalidTransform")) }),
					TEXT("T126 非法位姿诊断缺失"));
			}
			Complete(TEXT("T126 模块图编译诊断代码与错误文本通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T127：修订历史保留与查询窗口。 */
	class FT127RevisionHistoryScenario final : public FCirrovaTestScenario
	{
	public:
		FT127RevisionHistoryScenario() : FCirrovaTestScenario(TEXT("T127"), 20.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			TArray<FCirrovaTestModuleConfig> Configs;
			FCirrovaTestModuleConfig Base;
			Base.TypeId = FName(TEXT("Thruster"));
			Base.StableId = 12701;
			Base.Channel = NAME_None;
			Configs.Add(Base);
			TStrongObjectPtr<UCirrovaModuleGraph> Graph(MakeModuleGraphFromConfigs(Configs));
			FCirrovaModuleGraphCompiler Compiler;
			Compiler.SetInitialRevision(100);
			TArray<FCirrovaInputContractEntry> Contract;
			FString Error;
			AddCheck(Compiler.Compile(*Graph, Contract, true, Error),
				TEXT("T127 首次编译失败：") + Error);
			uint64 LastRevision = Compiler.GetLatestRevision();
			AddCheck(LastRevision == 100, TEXT("T127 初始修订号不符"));
			for (int32 Iteration = 1; Iteration <= 18; ++Iteration)
			{
				FCirrovaTestModuleConfig Extra = Base;
				Extra.StableId = 12700 + Iteration * 10;
				Configs.Add(Extra);
				TStrongObjectPtr<UCirrovaModuleGraph> Next(MakeModuleGraphFromConfigs(Configs));
				AddCheck(Compiler.Compile(*Next, Contract, false, Error),
					TEXT("T127 增量编译失败：") + Error);
				AddCheck(Compiler.GetLatestRevision() == LastRevision + 1,
					TEXT("T127 修订号未递增"));
				LastRevision = Compiler.GetLatestRevision();
			}
			FCirrovaPlanRevisionLayout LatestLayout;
			AddCheck(Compiler.FindRevisionLayout(LastRevision, LatestLayout),
				TEXT("T127 最新修订布局缺失"));
			AddCheck(LatestLayout.Modules.Num() == Configs.Num(),
				TEXT("T127 最新修订布局模块数不符"));
			FCirrovaPlanRevisionLayout OldLayout;
			AddCheck(!Compiler.FindRevisionLayout(100, OldLayout),
				TEXT("T127 超出窗口的历史修订应已淘汰"));
			int32 Retained = 0;
			for (uint64 Revision = 100; Revision <= LastRevision; ++Revision)
			{
				FCirrovaPlanRevisionLayout Layout;
				if (Compiler.FindRevisionLayout(Revision, Layout)) { ++Retained; }
			}
			AddCheck(Retained <= 16 && Retained >= 1, TEXT("T127 保留修订数量超出上限"));
			Complete(TEXT("T127 编译器修订历史窗口与布局查询通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T128：显式模块组合（直连车轮 / 完整悬挂链 / 轴负载）。 */
	class FT128TrackedNoPtoScenario final : public FCirrovaTestScenario
	{
	public:
		FT128TrackedNoPtoScenario() : FCirrovaTestScenario(TEXT("T128"), 20.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			// 无悬挂：Chassis -> Wheel 空间直连。
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Graph(
					NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
				AddNode(*Graph, 1, UChassisModule::StaticClass());
				AddNode(*Graph, 2, UWheelModule::StaticClass());
				AddEdge(*Graph, 1, 1, FName(TEXT("mount")), 2, FName(TEXT("mount")));
				AddNode(*Graph, 3, UShaftLoadModule::StaticClass());
				AddEdge(*Graph, 2, 2, FName(TEXT("shaft")), 3, FName(TEXT("shaft")));
				FCirrovaModuleGraphCompiler Compiler;
				FString Error;
				AddCheck(Compiler.Compile(*Graph, TArray<FCirrovaInputContractEntry>(), true, Error),
					TEXT("T128 无悬挂 Chassis->Wheel 图编译失败：") + Error);
				if (Compiler.GetPlan().IsValid() && Compiler.GetPlan()->Simulator)
				{
					AddCheck(Compiler.GetPlan()->Simulator->Compiled().SpatialLinks().size() == 1,
						TEXT("T128 无悬挂空间链数量不是 1"));
					AddCheck(Compiler.GetPlan()->Simulator->Compiled().DrivetrainIslands().size() == 1,
						TEXT("T128 轮+轴负载 1D 岛数量不是 1"));
				}
			}
			// 完整悬挂链：Chassis -> Suspension -> SteeringKnuckle -> Wheel。
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Graph(
					NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
				AddNode(*Graph, 1, UChassisModule::StaticClass());
				AddNode(*Graph, 2, USuspensionModule::StaticClass());
				AddNode(*Graph, 3, USteeringKnuckleModule::StaticClass());
				AddNode(*Graph, 4, UWheelModule::StaticClass());
				AddEdge(*Graph, 1, 1, FName(TEXT("mount")), 2, FName(TEXT("top")));
				AddEdge(*Graph, 2, 2, FName(TEXT("bottom")), 3, FName(TEXT("top")));
				AddEdge(*Graph, 3, 3, FName(TEXT("bottom")), 4, FName(TEXT("mount")));
				AddEdge(*Graph, 4, 3, FName(TEXT("shaft")), 4, FName(TEXT("shaft")));
				FCirrovaModuleGraphCompiler Compiler;
				FString Error;
				AddCheck(Compiler.Compile(*Graph, TArray<FCirrovaInputContractEntry>(), true, Error),
					TEXT("T128 完整悬挂链图编译失败：") + Error);
				if (Compiler.GetPlan().IsValid() && Compiler.GetPlan()->Simulator)
				{
					AddCheck(Compiler.GetPlan()->Simulator->Compiled().SpatialLinks().size() == 3,
						TEXT("T128 完整悬挂链空间链数量不是 3"));
				}
			}
			// 轴负载模块参数与端口契约。
			TStrongObjectPtr<UCirrovaModuleGraph> LoadGraph(
				NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
			FCirrovaGraphModule& LoadNode = AddNode(*LoadGraph, 10, UShaftLoadModule::StaticClass());
			UShaftLoadPhysicsStrategy* LoadStrategy = LoadNode.Module
				? Cast<UShaftLoadPhysicsStrategy>(LoadNode.Module->GetPhysics()) : nullptr;
			AddCheck(LoadStrategy != nullptr, TEXT("T128 ShaftLoad 缺少物理策略"));
			if (LoadStrategy)
			{
				LoadStrategy->MaxLoadTorqueNm = 80.0f;
				LoadStrategy->ReferenceOmegaRadPerSec = 120.0f;
				LoadStrategy->Efficiency = 0.9f;
				AddCheck(FMath::IsNearlyEqual(LoadStrategy->MaxLoadTorqueNm, 80.0f), TEXT("T128 ShaftLoad 参数不可写"));
			}
			FString LoadContractError;
			AddCheck(LoadNode.Module && LoadNode.Module->ValidateModuleContract(LoadContractError),
				TEXT("T128 ShaftLoad 模块契约无效：") + LoadContractError);
			Complete(TEXT("T128 显式模块组合（无悬挂/完整悬挂/轴负载）编译通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T129：Propeller 模块输出声明与执行器策略契约。 */
	class FT129PropellerCumulativeAngleScenario final : public FCirrovaTestScenario
	{
	public:
		FT129PropellerCumulativeAngleScenario() : FCirrovaTestScenario(TEXT("T129"), 15.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			TStrongObjectPtr<UCirrovaModuleGraph> Graph(
				NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
			FCirrovaGraphModule& Node = AddNode(*Graph, 12901, UPropellerModule::StaticClass());
			AddCheck(Node.Module != nullptr, TEXT("T129 Propeller 模块实例缺失"));
			if (!Node.Module)
			{
				Complete(TEXT(""));
				return;
			}
			FString Error;
			AddCheck(Node.Module->ValidateModuleContract(Error),
				TEXT("T129 Propeller 契约无效：") + Error);
			const UCirrovaModule& Module = *Node.Module;
			AddCheck(Module.Outputs.ContainsByPredicate(
					[](const FCirrovaModuleOutputDecl& Output)
					{
						return Output.Key == FName(TEXT("CumulativeAngleRad"))
							&& Output.Unit == ECirrovaOutputUnit::Radians;
					}),
				TEXT("T129 Propeller 缺少 CumulativeAngleRad 输出声明"));
			AddCheck(Module.Outputs.ContainsByPredicate(
					[](const FCirrovaModuleOutputDecl& Output)
					{
						return Output.Key == FName(TEXT("ThrustN"))
							&& Output.Unit == ECirrovaOutputUnit::Newtons;
					}),
				TEXT("T129 Propeller 缺少 ThrustN 输出声明"));
			AddCheck(Module.Outputs.ContainsByPredicate(
					[](const FCirrovaModuleOutputDecl& Output)
					{
						return Output.Key == FName(TEXT("LoadTorqueNm"))
							&& Output.Phase == ECirrovaSamplePhase::PreSolveInput;
					}),
				TEXT("T129 Propeller 缺少 LoadTorqueNm 相位声明"));

			if (const UCirrovaPhysicsStrategy* Strategy = Module.GetPhysics())
			{
				FCirrovaModuleRuntimeSpec Spec;
				Strategy->BuildRuntime(Module, Spec);
				AddCheck(Spec.IsValid(), TEXT("T129 Propeller 运行时规格无效"));
				AddCheck(Spec.Kernel != nullptr && Spec.Executor.IsValid(),
					TEXT("T129 Propeller 应生成内核与执行器"));
				if (Spec.Executor.IsValid())
				{
					TArray<FCirrovaModuleOutputSchema> Schemas;
					Spec.Executor->GetOutputDeclarations(Schemas);
					AddCheck(Schemas.ContainsByPredicate(
							[](const FCirrovaModuleOutputSchema& Schema)
							{
								return Schema.Key == FName(TEXT("CumulativeAngleRad"));
							}),
						TEXT("T129 Propeller 执行器未声明 CumulativeAngleRad"));
				}
			}
			FCirrovaModuleGraphCompiler Compiler;
			AddCheck(Compiler.Compile(*Graph, TArray<FCirrovaInputContractEntry>(), true, Error),
				TEXT("T129 Propeller 图编译失败：") + Error);
			const TSharedPtr<FCirrovaModulePlan, ESPMode::ThreadSafe>& Plan = Compiler.GetPlan();
			AddCheck(Plan.IsValid(), TEXT("T129 未生成计划"));
			if (Plan.IsValid())
			{
				AddCheck(Plan->Effectors.Num() == 1 && Plan->Effectors[0].Executor.IsValid(),
					TEXT("T129 计划效应器未绑定 Propeller 执行器"));
			}
			Complete(TEXT("T129 Propeller 输出声明与执行器内核契约通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};

	/** T130：内置模块端口声明与内核一致性。 */
	class FT130ModulePortsScenario final : public FCirrovaTestScenario
	{
	public:
		FT130ModulePortsScenario() : FCirrovaTestScenario(TEXT("T130"), 10.0f) {}

	private:
		void OnBegin(FCirrovaTestHarness&) override
		{
			FCirrovaModuleClassCatalog& Catalog = FCirrovaModuleClassCatalog::Get();
			Catalog.Refresh();
			int32 Checked = 0;
			for (UClass* ModuleClass : Catalog.GetModuleClasses())
			{
				const UCirrovaModule* Default = Catalog.GetDefaultForClass(ModuleClass);
				if (!Default) { continue; }
				FString Error;
				AddCheck(Default->ValidateModuleContract(Error), FString::Printf(
					TEXT("T130 内置模块 %s 契约校验失败：%s"),
					*Default->TypeId.ToString(), *Error));
				++Checked;
				const TArray<FCirrovaModulePortDecl> Expected = ExpectedPortsForType(Default->TypeId);
				for (const FCirrovaModulePortDecl& ExpectedPort : Expected)
				{
					const FCirrovaModulePortDecl* Actual = Default->Ports.FindByPredicate(
						[&ExpectedPort](const FCirrovaModulePortDecl& Port)
						{
							return Port.Name == ExpectedPort.Name;
						});
					AddCheck(Actual != nullptr, FString::Printf(
						TEXT("T130 模块 %s 缺少端口 %s"),
						*Default->TypeId.ToString(), *ExpectedPort.Name.ToString()));
					if (Actual)
					{
						AddCheck(Actual->Domain == ExpectedPort.Domain
							&& Actual->Direction == ExpectedPort.Direction,
							FString::Printf(TEXT("T130 模块 %s 端口 %s 域/方向不符"),
								*Default->TypeId.ToString(), *ExpectedPort.Name.ToString()));
					}
				}
			}
			AddCheck(Checked >= 18, TEXT("T130 目录模块类数量不足"));

			// 未声明端口连接被编译拒绝。
			TStrongObjectPtr<UCirrovaModuleGraph> Graph(
				NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
			AddNode(*Graph, 1, UEngineModule::StaticClass());
			AddNode(*Graph, 2, UFireworkModule::StaticClass());
			AddEdge(*Graph, 1, 1, FName(TEXT("shaft")), 2, FName(TEXT("unknown")));
			AddCheck(CompilerRejects(*Graph, { FName(TEXT("ModuleGraph.EdgeUnknownPort")) }),
				TEXT("T130 未声明端口连接未被拒绝"));
			Complete(TEXT("T130 内置模块端口表与内核一致性通过"));
		}

		void OnTick(FCirrovaTestHarness&, float) override {}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateTopologyScenario(const FString& Name)
{
	if (Name == TEXT("T122")) { return MakeUnique<FT122StandardCompositionScenario>(); }
	if (Name == TEXT("T123")) { return MakeUnique<FT123GraphJsonRoundTripScenario>(); }
	if (Name == TEXT("T124")) { return MakeUnique<FT124ModuleClassReplacementCompileScenario>(); }
	if (Name == TEXT("T125")) { return MakeUnique<FT125ModuleContractBoundaryScenario>(); }
	if (Name == TEXT("T126")) { return MakeUnique<FT126DiagnosticsScenario>(); }
	if (Name == TEXT("T127")) { return MakeUnique<FT127RevisionHistoryScenario>(); }
	if (Name == TEXT("T128")) { return MakeUnique<FT128TrackedNoPtoScenario>(); }
	if (Name == TEXT("T129")) { return MakeUnique<FT129PropellerCumulativeAngleScenario>(); }
	if (Name == TEXT("T130")) { return MakeUnique<FT130ModulePortsScenario>(); }
	return nullptr;
}
