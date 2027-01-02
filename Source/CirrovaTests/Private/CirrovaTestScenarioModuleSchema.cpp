#include "CirrovaTestScenarios.h"

#include "CirrovaAuthoring.h"
#include "CirrovaBuiltInModules.h"
#include "CirrovaBuiltInStrategies.h"
#include "CirrovaModuleClassCatalog.h"
#include "CirrovaModuleGraphDocument.h"
#include "UObject/StrongObjectPtr.h"

namespace
{
	UCirrovaModule* AddTestModule(
		UCirrovaModuleGraph& Graph,
		const int64 StableId,
		UClass* ModuleClass,
		const FTransform& LocalTransform = FTransform::Identity
	)
	{
		UCirrovaModule* Module = CreateModuleInstance(&Graph, ModuleClass);
		FCirrovaGraphModule& Node = Graph.Modules.AddDefaulted_GetRef();
		Node.StableId = StableId;
		Node.bEnabled = true;
		Node.LocalTransform = LocalTransform;
		Node.Module = Module;
		return Module;
	}

	bool HasParameter(const CirrovaAuthoring::FCirrovaModuleTypeInfo& Info, const FName Name)
	{
		return Info.Parameters.ContainsByPredicate(
			[Name](const CirrovaAuthoring::FCirrovaParameterTypeInfo& Parameter)
			{
				return Parameter.Name == Name;
			});
	}

	bool HasPort(const CirrovaAuthoring::FCirrovaModuleTypeInfo& Info, const FName Name)
	{
		return Info.Ports.ContainsByPredicate(
			[Name](const CirrovaAuthoring::FCirrovaPortTypeInfo& Port)
			{
				return Port.Name == Name;
			});
	}

	class FT33ModuleSchemaScenario final : public FCirrovaTestScenario
	{
	public:
		FT33ModuleSchemaScenario() : FCirrovaTestScenario(TEXT("T33"), 15.0f) {}

	protected:
		bool bRan = false;

		void OnBegin(FCirrovaTestHarness&) override
		{
			FCirrovaModuleClassCatalog::Get().Refresh();
		}

		void OnTick(FCirrovaTestHarness&, float) override
		{
			if (bRan) { return; }
			bRan = true;
			RunChecks();
			Complete(TEXT("模块类目录/契约/编写层参数/图校验与 JSON 版本 4 往返通过"));
		}

	private:
		void CheckCatalogAndTypeInfo()
		{
			FCirrovaModuleClassCatalog& Catalog = FCirrovaModuleClassCatalog::Get();
			const TCHAR* BuiltInTypes[] = {
				TEXT("Chassis"), TEXT("Wheel"), TEXT("Suspension"), TEXT("SteeringKnuckle"),
				TEXT("Engine"), TEXT("Motor"), TEXT("Gearbox"), TEXT("Clutch"), TEXT("Differential"),
				TEXT("Axle"), TEXT("Brake"), TEXT("Propeller"), TEXT("Thruster"), TEXT("Firework"),
				TEXT("Balloon"), TEXT("Umbrella"), TEXT("Aerofoil"), TEXT("ShaftLoad")
			};
			for (const TCHAR* TypeText : BuiltInTypes)
			{
				UClass* ModuleClass = Catalog.FindClassByTypeId(FName(TypeText));
				AddCheck(ModuleClass != nullptr, FString::Printf(TEXT("内置模块类 %s 未在目录中"), TypeText));
				if (ModuleClass)
				{
					const UCirrovaModule* Default = Catalog.GetDefaultForClass(ModuleClass);
					FString ContractError;
					AddCheck(Default && Default->ValidateModuleContract(ContractError),
						FString::Printf(TEXT("内置模块 %s 契约无效：%s"), TypeText, *ContractError));
				}
			}

			const CirrovaAuthoring::FCirrovaModuleTypeInfo WheelInfo =
				CirrovaAuthoring::BuildModuleTypeInfo(UWheelModule::StaticClass());
			AddCheck(WheelInfo.TypeId == FName(TEXT("Wheel")), TEXT("Wheel 模块类型信息 TypeId 错误"));
			AddCheck(WheelInfo.bHasPhysicsStrategy, TEXT("Wheel 模块类型信息未识别物理策略"));
			AddCheck(WheelInfo.PhysicsStrategyClassPath.ToString().Contains(TEXT("WheelPhysicsStrategy")),
				TEXT("Wheel 模块物理策略类路径错误"));
			AddCheck(HasPort(WheelInfo, FName(TEXT("shaft"))) && HasPort(WheelInfo, FName(TEXT("mount"))),
				TEXT("Wheel 模块端口信息缺失"));
			AddCheck(HasParameter(WheelInfo, FName(TEXT("RadiusM")))
				&& HasParameter(WheelInfo, FName(TEXT("WheelInertia"))),
				TEXT("Wheel 物理策略参数未进入类型信息"));

			const CirrovaAuthoring::FCirrovaModuleTypeInfo AerofoilInfo =
				CirrovaAuthoring::BuildModuleTypeInfo(FName(TEXT("Aerofoil")));
			AddCheck(AerofoilInfo.TypeId == FName(TEXT("Aerofoil")), TEXT("按 TypeId 构造类型信息失败"));
			AddCheck(HasParameter(AerofoilInfo, FName(TEXT("ThrustN"))) == false,
				TEXT("Aerofoil 类型信息不应包含 ThrustN"));
			AddCheck(HasParameter(AerofoilInfo, FName(TEXT("Area"))), TEXT("Aerofoil 缺少 Area 参数"));

			const TArray<CirrovaAuthoring::FCirrovaModuleTypeInfo> Library =
				CirrovaAuthoring::GetModuleLibrary();
			AddCheck(Library.Num() >= static_cast<int32>(UE_ARRAY_COUNT(BuiltInTypes)),
				TEXT("模块库条目少于内置模块数"));
			AddCheck(!CirrovaAuthoring::BuildTypeCatalog().Entries.IsEmpty(), TEXT("类型目录为空"));
		}

		void CheckModuleContractValidation()
		{
			TStrongObjectPtr<UCirrovaModuleGraph> Graph(
				NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
			UWheelModule* Wheel = Cast<UWheelModule>(AddTestModule(*Graph, 1, UWheelModule::StaticClass()));
			AddCheck(Wheel != nullptr, TEXT("无法创建 Wheel 模块实例"));
			if (!Wheel) { return; }
			FString Error;
			AddCheck(Wheel->ValidateModuleContract(Error), TEXT("新建 Wheel 模块契约应有效：") + Error);

			if (Wheel->Ports.Num() > 0)
			{
				Wheel->Ports[0].Name = FName(TEXT("renamed"));
				AddCheck(!Wheel->ValidateModuleContract(Error), TEXT("端口声明与物理策略不一致应被拒绝"));
				AddCheck(!Error.IsEmpty(), TEXT("端口契约失败未返回原因"));
			}
		}

		void CheckGraphValidationAndRoundTrip()
		{
			TStrongObjectPtr<UCirrovaModuleGraph> Graph(
				NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
			FCirrovaGraphSource& Source = Graph->Sources.AddDefaulted_GetRef();
			Source.StableId = 500;
			Source.Channel = FName(TEXT("T33Run"));
			UBalloonModule* Balloon = Cast<UBalloonModule>(
				AddTestModule(*Graph, 501, UBalloonModule::StaticClass()));
			if (UBalloonPhysicsStrategy* Strategy = Balloon
				? Cast<UBalloonPhysicsStrategy>(Balloon->GetPhysics()) : nullptr)
			{
				Strategy->LiftN = 4321.0f;
			}
			if (Balloon)
			{
				FCirrovaModuleRoleBinding& Binding = Graph->Modules.Last().RoleBindings.AddDefaulted_GetRef();
				Binding.SlotName = FName(TEXT("Module"));
				Binding.RoleName = FName(TEXT("T33Balloon"));
			}
			FCirrovaGraphEdge& Edge = Graph->Edges.AddDefaulted_GetRef();
			Edge.StableId = 601;
			Edge.Source.NodeId = 500;
			Edge.Source.Port = FName(TEXT("Value"));
			Edge.Target.NodeId = 501;
			Edge.Target.Port = FName(TEXT("trigger"));

			const CirrovaAuthoring::FCirrovaModuleGraphValidationResult Valid =
				CirrovaAuthoring::ValidateModuleGraphForHost(Graph.Get());
			AddCheck(Valid.bValid, TEXT("有效模块图校验失败：") + Valid.Describe());

			FString Json;
			FString Error;
			AddCheck(SerializeModuleGraphJson(*Graph, Json, Error),
				TEXT("模块图序列化失败：") + Error);
			AddCheck(Json.Contains(TEXT("\"Version\":4")), TEXT("模块图 JSON 版本不是 4"));
			AddCheck(Json.Contains(TEXT("\"ModuleClass\""), ESearchCase::CaseSensitive)
				&& Json.Contains(TEXT("Balloon"), ESearchCase::CaseSensitive),
				TEXT("模块图 JSON 缺少模块类信息"));
			AddCheck(Json.Contains(TEXT("LiftN"), ESearchCase::CaseSensitive)
				&& Json.Contains(TEXT("4321"), ESearchCase::CaseSensitive),
				TEXT("模块图 JSON 缺少物理策略反射属性"));
			AddCheck(Json.Contains(TEXT("T33Balloon"), ESearchCase::CaseSensitive),
				TEXT("模块图 JSON 缺少角色绑定"));

			UCirrovaModuleGraph* Parsed = nullptr;
			AddCheck(DeserializeModuleGraphJson(Json, GetTransientPackage(), Parsed, Error),
				TEXT("模块图 JSON 反序列化失败：") + Error);
			if (Parsed)
			{
				TStrongObjectPtr<UCirrovaModuleGraph> ParsedRef(Parsed);
				const FCirrovaGraphModule* ParsedNode = Parsed->FindModule(501);
				AddCheck(ParsedNode && ParsedNode->Module
					&& ParsedNode->Module->TypeId == FName(TEXT("Balloon")),
					TEXT("反序列化后模块实例或类型丢失"));
				if (ParsedNode && ParsedNode->Module)
				{
					const UBalloonPhysicsStrategy* Strategy =
						Cast<UBalloonPhysicsStrategy>(ParsedNode->Module->GetPhysics());
					AddCheck(Strategy && FMath::IsNearlyEqual(Strategy->LiftN, 4321.0f, 1e-3f),
						TEXT("反序列化后物理策略参数未保留"));
					AddCheck(ParsedNode->RoleBindings.Num() == 1
						&& ParsedNode->RoleBindings[0].RoleName == FName(TEXT("T33Balloon")),
						TEXT("反序列化后角色绑定未保留"));
				}
				FString RoundTripJson;
				AddCheck(SerializeModuleGraphJson(*Parsed, RoundTripJson, Error),
					TEXT("反序列化后重新序列化失败：") + Error);
				AddCheck(RoundTripJson.Equals(Json, ESearchCase::CaseSensitive),
					TEXT("模块图 JSON 往返文本不一致"));
				AddCheck(CirrovaAuthoring::ValidateModuleGraphForHost(Parsed).bValid,
					TEXT("反序列化后的模块图校验失败"));
			}

			// 非法图：缺少模块实例与重复稳定标识。
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Bad(
					NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
				Bad->Modules.AddDefaulted();
				Bad->Modules.Last().StableId = 1;
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult Invalid =
					CirrovaAuthoring::ValidateModuleGraphForHost(Bad.Get());
				AddCheck(!Invalid.bValid, TEXT("缺少模块实例的图应校验失败"));
			}
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Bad(
					NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
				AddTestModule(*Bad, 10, UBalloonModule::StaticClass());
				AddTestModule(*Bad, 10, UBalloonModule::StaticClass());
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult Invalid =
					CirrovaAuthoring::ValidateModuleGraphForHost(Bad.Get());
				AddCheck(!Invalid.bValid, TEXT("重复 StableId 的图应校验失败"));
			}
			{
				TStrongObjectPtr<UCirrovaModuleGraph> Bad(
					NewObject<UCirrovaModuleGraph>(GetTransientPackage()));
				AddTestModule(*Bad, 10, UBalloonModule::StaticClass());
				FCirrovaGraphEdge& BadEdge = Bad->Edges.AddDefaulted_GetRef();
				BadEdge.StableId = 1;
				BadEdge.Source.NodeId = 10;
				BadEdge.Source.Port = FName(TEXT("trigger"));
				BadEdge.Target.NodeId = 10;
				BadEdge.Target.Port = FName(TEXT("missing"));
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult Invalid =
					CirrovaAuthoring::ValidateModuleGraphForHost(Bad.Get());
				AddCheck(!Invalid.bValid, TEXT("非法端口/自连边应校验失败"));
			}
		}

		void CheckAuthoringSessionParameters()
		{
			UCirrovaVehicleDefinition* Definition = NewObject<UCirrovaVehicleDefinition>(GetTransientPackage());
			TStrongObjectPtr<UCirrovaVehicleDefinition> DefinitionRef(Definition);
			CirrovaAuthoring::ApplySnapshotToDefinition(CirrovaAuthoring::FCirrovaAuthoringSnapshot(), Definition);
			CirrovaAuthoring::FCirrovaAuthoringSession Session;
			Session.InitializeFromDefinition(Definition);
			int64 ModuleId = 0;
			AddCheck(Session.CreateModule(UBalloonModule::StaticClass(), 701, FTransform::Identity, &ModuleId),
				TEXT("编写会话创建 Balloon 模块失败"));
			AddCheck(Session.SetModuleParameter(ModuleId, FName(TEXT("LiftN")), 1234.0f),
				TEXT("编写会话设置物理策略参数失败"));
			const UCirrovaModuleGraph* Graph = Session.GetModuleGraph();
			const FCirrovaGraphModule* Node = Graph ? Graph->FindModule(701) : nullptr;
			const UBalloonPhysicsStrategy* Strategy = Node && Node->Module
				? Cast<UBalloonPhysicsStrategy>(Node->Module->GetPhysics()) : nullptr;
			AddCheck(Strategy && FMath::IsNearlyEqual(Strategy->LiftN, 1234.0f, 1e-3f),
				TEXT("编写会话参数未写入物理策略"));
			AddCheck(Session.ResetModuleParameter(ModuleId, FName(TEXT("LiftN"))), TEXT("编写会话重置参数失败"));
			Graph = Session.GetModuleGraph();
			Node = Graph ? Graph->FindModule(701) : nullptr;
			Strategy = Node && Node->Module
			? Cast<UBalloonPhysicsStrategy>(Node->Module->GetPhysics()) : nullptr;
			AddCheck(Strategy && !FMath::IsNearlyEqual(Strategy->LiftN, 1234.0f, 1e-3f),
				TEXT("编写会话重置参数未恢复默认值"));
			AddCheck(Session.SetModuleClass(ModuleId, UPropellerModule::StaticClass()),
				TEXT("编写会话替换模块类失败"));
			const FCirrovaGraphModule* Replaced = Session.GetModuleGraph()
				? Session.GetModuleGraph()->FindModule(701) : nullptr;
			AddCheck(Replaced && Replaced->Module
				&& Replaced->Module->TypeId == FName(TEXT("Propeller")),
				TEXT("模块类替换后节点未使用新类实例"));
			AddCheck(!Session.SetModuleParameter(ModuleId, FName(TEXT("NoSuchParameter")), 1.0f),
				TEXT("未知参数应被拒绝"));
		}

		void RunChecks()
		{
			CheckCatalogAndTypeInfo();
			CheckModuleContractValidation();
			CheckGraphValidationAndRoundTrip();
			CheckAuthoringSessionParameters();
		}
	};
}

TUniquePtr<FCirrovaTestScenario> CirrovaTest::CreateModuleSchemaScenario(const FString& Name)
{
	if (Name == TEXT("T33")) { return MakeUnique<FT33ModuleSchemaScenario>(); }
	return nullptr;
}
