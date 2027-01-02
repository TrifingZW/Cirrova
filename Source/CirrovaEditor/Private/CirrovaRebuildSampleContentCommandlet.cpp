#include "CirrovaRebuildSampleContentCommandlet.h"

#include "CirrovaAuthoring.h"
#include "CirrovaDefaultGraph.h"
#include "CirrovaEditorAssetUtils.h"
#include "CirrovaEditorModule.h"
#include "CirrovaModuleClassCatalog.h"
#include "CirrovaModuleGraphCompiler.h"
#include "CirrovaModuleGraphDocument.h"
#include "CirrovaVehicleComponent.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleDefinitionFactory.h"
#include "Engine/Blueprint.h"
#include "Engine/BlueprintGeneratedClass.h"
#include "Engine/SCS_Node.h"
#include "Engine/SimpleConstructionScript.h"
#include "HAL/FileManager.h"
#include "Kismet2/KismetEditorUtilities.h"
#include "Misc/PackageName.h"
#include "PackageTools.h"
#include "UObject/Package.h"
#include "UObject/SavePackage.h"

namespace
{
	const TCHAR* DefinitionPackagePath = TEXT("/Game/CirrovaExample/Blueprints/NewCirrovaVehicleDefinition");
	const TCHAR* DefinitionAssetName = TEXT("NewCirrovaVehicleDefinition");
	const TCHAR* CarBlueprintPath = TEXT("/Game/CirrovaExample/Blueprints/BP_CirrovaCar.BP_CirrovaCar");

	int32 Failures = 0;

	void Check(const bool bCondition, const FString& Message)
	{
		UE_LOG(LogCirrovaEditor, Display, TEXT("[Rebuild] %s %s"), bCondition ? TEXT("PASS") : TEXT("FAIL"), *Message);
		if (!bCondition)
		{
			++Failures;
		}
	}

	void Report(const FString& Message)
	{
		UE_LOG(LogCirrovaEditor, Display, TEXT("[Rebuild] %s"), *Message);
	}

	UCirrovaVehicleDefinition* CreateDefaultDefinition()
	{
		const FString FileName = FPackageName::LongPackageNameToFilename(
			DefinitionPackagePath, FPackageName::GetAssetPackageExtension());
		if (IFileManager::Get().FileExists(*FileName))
		{
			const bool bDeleted = IFileManager::Get().Delete(*FileName, false, true, true);
			Check(bDeleted, TEXT("删除旧资产文件: ") + FileName);
		}
		if (UPackage* Existing = FindPackage(nullptr, DefinitionPackagePath))
		{
			TArray<UPackage*> Packages;
			Packages.Add(Existing);
			FText UnloadError;
			UPackageTools::UnloadPackages(Packages, UnloadError, true);
		}

		UPackage* Package = CreatePackage(DefinitionPackagePath);
		Check(Package != nullptr, TEXT("创建资产包: ") + FString(DefinitionPackagePath));
		if (!Package)
		{
			return nullptr;
		}

		UCirrovaVehicleDefinitionFactory* Factory = NewObject<UCirrovaVehicleDefinitionFactory>(GetTransientPackage());
		UCirrovaVehicleDefinition* Definition = Factory
			? Cast<UCirrovaVehicleDefinition>(Factory->FactoryCreateNew(
				UCirrovaVehicleDefinition::StaticClass(),
				Package,
				FName(DefinitionAssetName),
				RF_Public | RF_Standalone,
				nullptr,
				nullptr))
			: nullptr;
		Check(Definition != nullptr, TEXT("工厂创建载具定义资产"));
		if (!Definition)
		{
			return nullptr;
		}

		CirrovaAuthoring::FCirrovaAuthoringSession Session;
		Session.SetTrackHistory(false);
		Session.InitializeFromDefinition(Definition);
		FString GraphError;
		Check(CirrovaEditor::BuildDefaultFourWheelGraph(Session, GraphError),
			TEXT("生成默认四轮模块图: ") + GraphError);
		CirrovaAuthoring::ApplySnapshotToDefinition(Session.GetSnapshot(), Definition);

		FString SaveError;
		Check(CirrovaEditor::SaveOpenedDefinitionExplicit(Definition, SaveError),
			TEXT("保存载具定义资产: ") + SaveError);
		return Definition;
	}

	void VerifyReloadedDefinition()
	{
		UPackage* Existing = FindPackage(nullptr, DefinitionPackagePath);
		if (Existing)
		{
			TArray<UPackage*> Packages;
			Packages.Add(Existing);
			FText UnloadError;
			UPackageTools::UnloadPackages(Packages, UnloadError, true);
		}

		UPackage* Package = LoadPackage(nullptr, DefinitionPackagePath, LOAD_None);
		UCirrovaVehicleDefinition* Loaded = Package
			? FindObject<UCirrovaVehicleDefinition>(Package, DefinitionAssetName)
			: nullptr;
		Check(Loaded != nullptr, TEXT("从磁盘重新加载载具定义资产"));
		if (!Loaded)
		{
			return;
		}

		const UCirrovaModuleGraph* Graph = Loaded->GetModuleGraph();
		const int32 ModuleCount = Graph ? Graph->Modules.Num() : 0;
		const int32 SourceCount = Graph ? Graph->Sources.Num() : 0;
		const int32 EdgeCount = Graph ? Graph->Edges.Num() : 0;
		Check(Graph && ModuleCount == 15, FString::Printf(TEXT("重载限模块数=%d"), ModuleCount));
		Check(Graph && SourceCount == 3, FString::Printf(TEXT("重载限输入源数=%d"), SourceCount));
		Check(Graph && EdgeCount == 30, FString::Printf(TEXT("重载限连线数=%d"), EdgeCount));
		Check(Loaded->InputContract.Num() == 17, FString::Printf(TEXT("重载限输入契约条目=%d"), Loaded->InputContract.Num()));

		bool bAllInstancesValid = true;
		if (Graph)
		{
			for (const FCirrovaGraphModule& Node : Graph->Modules)
			{
				if (!Node.Module || Node.Module->GetClass()->HasAnyClassFlags(CLASS_Abstract))
				{
					bAllInstancesValid = false;
					Report(FString::Printf(TEXT("模块实例无效 StableId=%lld"), Node.StableId));
				}
			}
		}
		Check(bAllInstancesValid, TEXT("重载限全部模块实例子对象有效"));

		const CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot =
			CirrovaAuthoring::CaptureDefinitionSnapshot(Loaded);
		const CirrovaAuthoring::FCirrovaDefinitionEditorValidation Validation =
			CirrovaAuthoring::ValidateDefinitionForEditor(Snapshot);
		Check(!Validation.HasErrors(), TEXT("重载限通过编辑校验: ")
			+ CirrovaAuthoring::Diagnostics::JoinText(Validation.Diagnostics, TEXT("；")));

		const CirrovaAuthoring::FCirrovaPreCookReport CookReport =
			CirrovaAuthoring::ValidateDefinitionForCook(Loaded);
		Check(CookReport.bPassed, TEXT("重载限通过 Cook 前校验: ") + CookReport.Describe());

		FCirrovaModuleGraphCompiler Compiler;
		FString CompileError;
		const bool bCompiled = Graph && Compiler.Compile(*Graph, Loaded->InputContract, true, CompileError);
		Check(bCompiled, TEXT("重载限模块图编译: ") + CompileError);
		if (!bCompiled)
		{
			for (const FCirrovaModuleGraphCompileDiagnostic& Diagnostic : Compiler.GetLastDiagnostics())
			{
				Report(FString::Printf(TEXT("编译诊断 [%s] 节点=%lld 端口=%s: %s"),
					*Diagnostic.Code.ToString(), Diagnostic.StableId, *Diagnostic.Port.ToString(), *Diagnostic.Message));
			}
		}

		TStrongObjectPtr<UCirrovaVehicleComponent> Probe(NewObject<UCirrovaVehicleComponent>(GetTransientPackage()));
		TArray<FCirrovaDefinitionDiagnostic> Diags = Probe->ValidateVehicleDefinition(Loaded);
		int32 ErrorCount = 0;
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diags)
		{
			if (Diagnostic.IsError())
			{
				++ErrorCount;
				Report(FString::Printf(TEXT("定义诊断 [%s]: %s"), *Diagnostic.Code.ToString(), *Diagnostic.Message));
			}
		}
		Check(ErrorCount == 0, FString::Printf(TEXT("重载限定义校验错误数=%d"), ErrorCount));
	}

	void VerifyCarBlueprint(UCirrovaVehicleDefinition* Definition)
	{
		UBlueprint* Blueprint = LoadObject<UBlueprint>(nullptr, CarBlueprintPath);
		Check(Blueprint != nullptr, TEXT("加载 BP_CirrovaCar"));
		if (!Blueprint)
		{
			return;
		}
		Report(FString::Printf(TEXT("BP_CirrovaCar 编译状态=%d"), static_cast<int32>(Blueprint->Status)));
		if (Blueprint->Status != BS_UpToDate && Blueprint->Status != BS_UpToDateWithWarnings)
		{
			FKismetEditorUtilities::CompileBlueprint(Blueprint);
			Report(FString::Printf(TEXT("编译后 BP_CirrovaCar 状态=%d"), static_cast<int32>(Blueprint->Status)));
		}
		Check(Blueprint->Status == BS_UpToDate || Blueprint->Status == BS_UpToDateWithWarnings,
			TEXT("BP_CirrovaCar 蓝图编译无错误"));

		UBlueprintGeneratedClass* GeneratedClass = Cast<UBlueprintGeneratedClass>(Blueprint->GeneratedClass);
		AActor* CDO = GeneratedClass ? Cast<AActor>(GeneratedClass->GetDefaultObject()) : nullptr;
		Check(CDO != nullptr, TEXT("获取 BP_CirrovaCar 默认对象"));
		if (!CDO)
		{
			return;
		}

		TArray<UCirrovaVehicleComponent*> Components;
		CDO->GetComponents(Components);
		UCirrovaVehicleComponent* Component = Components.IsEmpty() ? nullptr : Components[0];
		Report(FString::Printf(TEXT("CDO 载具组件数=%d"), Components.Num()));

		USCS_Node* ComponentNode = nullptr;
		UCirrovaVehicleComponent* TemplateComponent = nullptr;
		if (Blueprint->SimpleConstructionScript)
		{
			for (USCS_Node* Node : Blueprint->SimpleConstructionScript->GetAllNodes())
			{
				if (Node && Node->ComponentTemplate)
				{
					Report(FString::Printf(TEXT("SCS 节点=%s 模板类=%s"),
						*Node->GetVariableName().ToString(), *Node->ComponentTemplate->GetClass()->GetName()));
				}
				if (Node && Cast<UCirrovaVehicleComponent>(Node->ComponentTemplate))
				{
					ComponentNode = Node;
					TemplateComponent = Cast<UCirrovaVehicleComponent>(Node->ComponentTemplate);
					break;
				}
			}
		}

		UCirrovaVehicleComponent* EffectiveComponent = Component ? Component : TemplateComponent;
		Check(EffectiveComponent != nullptr, TEXT("找到 BP_CirrovaCar 上的 UCirrovaVehicleComponent"));
		if (!EffectiveComponent)
		{
			return;
		}

		Report(FString::Printf(TEXT("当前 VehicleDefinition=%s"),
			EffectiveComponent->VehicleDefinition ? *EffectiveComponent->VehicleDefinition->GetPathName() : TEXT("<null>")));
		if (Component)
		{
			Report(FString::Printf(TEXT("CDO 组件 VehicleDefinition=%s"),
				Component->VehicleDefinition ? *Component->VehicleDefinition->GetPathName() : TEXT("<null>")));
		}
		if (TemplateComponent)
		{
			Report(FString::Printf(TEXT("SCS 模板 VehicleDefinition=%s"),
				TemplateComponent->VehicleDefinition ? *TemplateComponent->VehicleDefinition->GetPathName() : TEXT("<null>")));
		}

		bool bModified = false;
		if (Component && Component->VehicleDefinition != Definition)
		{
			Component->Modify();
			Component->VehicleDefinition = Definition;
			bModified = true;
		}
		if (TemplateComponent && TemplateComponent->VehicleDefinition != Definition)
		{
			TemplateComponent->Modify();
			TemplateComponent->VehicleDefinition = Definition;
			bModified = true;
		}
		if (bModified)
		{
			Blueprint->Modify();
			Blueprint->MarkPackageDirty();
			FKismetEditorUtilities::CompileBlueprint(Blueprint);
			Report(FString::Printf(TEXT("已写入 VehicleDefinition 并重编译，状态=%d"), static_cast<int32>(Blueprint->Status)));

			UBlueprintGeneratedClass* Recompiled = Cast<UBlueprintGeneratedClass>(Blueprint->GeneratedClass);
			AActor* NewCDO = Recompiled ? Cast<AActor>(Recompiled->GetDefaultObject()) : nullptr;
			TArray<UCirrovaVehicleComponent*> NewComponents;
			if (NewCDO) { NewCDO->GetComponents(NewComponents); }
			UCirrovaVehicleComponent* NewComponent = NewComponents.IsEmpty() ? nullptr : NewComponents[0];
			if (NewComponent)
			{
				Report(FString::Printf(TEXT("重编译后 CDO 组件 VehicleDefinition=%s"),
					NewComponent->VehicleDefinition ? *NewComponent->VehicleDefinition->GetPathName() : TEXT("<null>")));
				Check(NewComponent->VehicleDefinition == Definition, TEXT("重编译后组件引用重建后的载具资产"));
			}

			FString SaveError;
			const FString FileName = FPackageName::LongPackageNameToFilename(
				Blueprint->GetOutermost()->GetName(), FPackageName::GetAssetPackageExtension());
			FSavePackageArgs SaveArgs;
			SaveArgs.TopLevelFlags = RF_Public | RF_Standalone;
			SaveArgs.SaveFlags = SAVE_NoError;
			const bool bSaved = UPackage::SavePackage(Blueprint->GetOutermost(), Blueprint, *FileName, SaveArgs);
			Check(bSaved, TEXT("保存 BP_CirrovaCar: ") + FileName);
		}
		else
		{
			Report(TEXT("BP_CirrovaCar 已引用目标载具资产，无需修改"));
		}

		// 用最终组件验证定义解析与模块图编译。
		const TArray<FCirrovaDefinitionDiagnostic> Diags = EffectiveComponent->ValidateVehicleDefinition(Definition);
		int32 ErrorCount = 0;
		for (const FCirrovaDefinitionDiagnostic& Diagnostic : Diags)
		{
			if (Diagnostic.IsError())
			{
				++ErrorCount;
				Report(FString::Printf(TEXT("组件定义诊断 [%s]: %s"), *Diagnostic.Code.ToString(), *Diagnostic.Message));
			}
		}
		Check(ErrorCount == 0, FString::Printf(TEXT("BP_CirrovaCar 组件定义校验错误数=%d"), ErrorCount));
	}
}

UCirrovaRebuildSampleContentCommandlet::UCirrovaRebuildSampleContentCommandlet()
{
	IsClient = false;
	IsServer = false;
	IsEditor = true;
	LogToConsole = true;
}

int32 UCirrovaRebuildSampleContentCommandlet::Main(const FString& Params)
{
	Failures = 0;
	const bool bVerifyOnly = Params.Contains(TEXT("-VerifyOnly"));
	FCirrovaModuleClassCatalog::Get().Refresh();

	if (!bVerifyOnly)
	{
		CreateDefaultDefinition();
	}
	VerifyReloadedDefinition();

	UCirrovaVehicleDefinition* Reloaded = nullptr;
	if (UPackage* Package = FindPackage(nullptr, DefinitionPackagePath))
	{
		Reloaded = FindObject<UCirrovaVehicleDefinition>(Package, DefinitionAssetName);
	}
	Check(Reloaded != nullptr, TEXT("获取重建后的定义资产用于蓝图验证"));
	if (Reloaded)
	{
		VerifyCarBlueprint(Reloaded);
	}

	UE_LOG(LogCirrovaEditor, Display, TEXT("[Rebuild] 完成，失败项=%d"), Failures);
	return Failures == 0 ? 0 : 1;
}
