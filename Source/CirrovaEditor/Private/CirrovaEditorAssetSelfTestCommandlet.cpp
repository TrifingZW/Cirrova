#include "CirrovaEditorAssetSelfTestCommandlet.h"

#include "AssetToolsModule.h"
#include "CirrovaAuthoring.h"
#include "CirrovaEditorGraphController.h"
#include "CirrovaEditorModule.h"
#include "CirrovaVehicleDefinition.h"
#include "CirrovaVehicleDefinitionFactory.h"
#include "CirrovaVehicleDefinitionValidator.h"
#include "Editor.h"
#include "EditorValidatorBase.h"
#include "EditorValidatorSubsystem.h"
#include "HAL/FileManager.h"
#include "IAssetTools.h"
#include "Misc/DataValidation.h"
#include "Misc/FileHelper.h"
#include "Misc/Guid.h"
#include "Misc/PackageName.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "PackageTools.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"
#include "UObject/UObjectGlobals.h"

namespace
{
	const FString SelfTestMountRoot = TEXT("/CirrovaEditorSelfTest/");

	FCirrovaModuleGraphDocument MakeSelfTestThrusterGraph(const FName Channel, const FName ModuleType = FName(TEXT("Thruster")))
	{
		FCirrovaModuleGraphDocument Doc;
		Doc.SchemaVersion = CirrovaModuleGraph::SchemaVersion;
		Doc.AssemblyId = 14401;
		FCirrovaGraphSource& Source = Doc.Sources.AddDefaulted_GetRef();
		Source.StableId = 1;
		Source.Channel = Channel;
		FCirrovaGraphModule& Module = Doc.Modules.AddDefaulted_GetRef();
		Module.StableId = 77;
		Module.TypeId = ModuleType;
		Module.TypeVersion = CirrovaModuleGraph::EffectorTypeVersion;
		Module.Parameters.Add(FName(TEXT("ThrustN")), 125.0f);
		FCirrovaGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
		Edge.StableId = 1;
		Edge.Source.NodeId = 1;
		Edge.Source.Port = CirrovaModuleGraph::SourcePort;
		Edge.Target.NodeId = 77;
		Edge.Target.Port = FName(TEXT("Trigger"));
		return Doc;
	}

	FCirrovaControlGraphDocument MakeSelfTestControlGraph()
	{
		FCirrovaControlGraphDocument Doc;
		Doc.SchemaVersion = CirrovaControlGraph::SchemaVersion;
		FCirrovaControlGraphNode& Constant = Doc.Nodes.AddDefaulted_GetRef();
		Constant.StableId = 1;
		Constant.Type = CirrovaControlGraph::TypeConstant;
		Constant.Operation = FName(TEXT("Value"));
		Constant.Parameters.Add(FName(TEXT("Value")), 1.0f);
		FCirrovaControlGraphNode& Output = Doc.Nodes.AddDefaulted_GetRef();
		Output.StableId = 2;
		Output.Type = CirrovaControlGraph::TypeOutput;
		Output.Operation = FName(TEXT("Channel"));
		Output.Channel = FName(TEXT("EditorSelfTestChannel"));
		FCirrovaControlGraphEdge& Edge = Doc.Edges.AddDefaulted_GetRef();
		Edge.StableId = 1;
		Edge.SourceNode = 1;
		Edge.SourcePort = CirrovaControlGraph::PortOut;
		Edge.TargetNode = 2;
		Edge.TargetPort = CirrovaControlGraph::PortA;
		return Doc;
	}

	CirrovaAuthoring::FCirrovaAuthoringSnapshot MakeSelfTestSnapshot()
	{
		CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot;
		Snapshot.SchemaVersion = 1;
		Snapshot.ContractFamily = FName(TEXT("Cirrova.Default"));
		Snapshot.ContractVersion = 1;
		Snapshot.Preset = ECirrovaVehiclePreset::Wheeled;
		Snapshot.DriveLayout = ECirrovaDriveLayout::AWD;
		FCirrovaRoleDeclaration& LeftRole = Snapshot.RoleDeclarations.AddDefaulted_GetRef();
		LeftRole.RoleName = FName(TEXT("EditorLeft"));
		LeftRole.Type = ECirrovaRoleType::Wheel;
		FCirrovaRoleDeclaration& RightRole = Snapshot.RoleDeclarations.AddDefaulted_GetRef();
		RightRole.RoleName = FName(TEXT("EditorRight"));
		RightRole.Type = ECirrovaRoleType::Wheel;
		FCirrovaRoleProviderBinding& LeftBinding = Snapshot.RoleProviderBindings.AddDefaulted_GetRef();
		LeftBinding.RoleName = FName(TEXT("EditorLeft"));
		LeftBinding.ProviderKind = ECirrovaRoleProviderKind::Wheel;
		LeftBinding.StableId = 10;
		FCirrovaRoleProviderBinding& RightBinding = Snapshot.RoleProviderBindings.AddDefaulted_GetRef();
		RightBinding.RoleName = FName(TEXT("EditorRight"));
		RightBinding.ProviderKind = ECirrovaRoleProviderKind::Wheel;
		RightBinding.StableId = 11;
		FCirrovaWheelConfig& WheelA = Snapshot.WheelConfigs.AddDefaulted_GetRef();
		WheelA.StableId = 10;
		WheelA.MountLocation = FVector(150.0f, -80.0f, 0.0f);
		WheelA.Radius = 35.0f;
		WheelA.bSteerable = true;
		FCirrovaWheelConfig& WheelB = Snapshot.WheelConfigs.AddDefaulted_GetRef();
		WheelB.StableId = 11;
		WheelB.MountLocation = FVector(150.0f, 80.0f, 0.0f);
		WheelB.Radius = 35.0f;
		WheelB.bSteerable = true;
		Snapshot.bUseModuleGraph = true;
		Snapshot.ModuleGraph = MakeSelfTestThrusterGraph(FName(TEXT("EditorSelfTestChannel")));
		Snapshot.bUseControlGraph = true;
		Snapshot.ControlGraph = MakeSelfTestControlGraph();
		return Snapshot;
	}

	CirrovaAuthoring::FCirrovaAuthoringSnapshot MakeInvalidSnapshot()
	{
		CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot = MakeSelfTestSnapshot();
		Snapshot.ModuleGraph.Modules[0].TypeId = FName(TEXT("MissingEditorSelfTestModule"));
		return Snapshot;
	}

	CirrovaAuthoring::FCirrovaAuthoringSnapshot MakeOldSnapshot()
	{
		CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot = MakeSelfTestSnapshot();
		Snapshot.SchemaVersion = 0;
		Snapshot.ContractVersion = 0;
		Snapshot.ModuleGraph.Modules[0].TypeVersion = 0;
		return Snapshot;
	}

	bool RolesAndBindingsEqual(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& A,
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& B
	)
	{
		if (A.RoleDeclarations.Num() != B.RoleDeclarations.Num()
			|| A.RoleProviderBindings.Num() != B.RoleProviderBindings.Num())
		{
			return false;
		}
		for (int32 Index = 0; Index < A.RoleDeclarations.Num(); ++Index)
		{
			if (A.RoleDeclarations[Index].RoleName != B.RoleDeclarations[Index].RoleName
				|| A.RoleDeclarations[Index].Type != B.RoleDeclarations[Index].Type)
			{
				return false;
			}
		}
		for (int32 Index = 0; Index < A.RoleProviderBindings.Num(); ++Index)
		{
			if (A.RoleProviderBindings[Index].RoleName != B.RoleProviderBindings[Index].RoleName
				|| A.RoleProviderBindings[Index].ProviderKind != B.RoleProviderBindings[Index].ProviderKind
				|| A.RoleProviderBindings[Index].StableId != B.RoleProviderBindings[Index].StableId)
			{
				return false;
			}
		}
		return true;
	}

	FString FindDetailErrorsAndWarnings(const FValidateAssetsResults& Results, const FName AssetName, EDataValidationResult& OutResult)
	{
		FString Text;
		for (const TPair<FString, FValidateAssetsDetails>& Pair : Results.AssetsDetails)
		{
			if (Pair.Value.AssetName != AssetName) { continue; }
			OutResult = Pair.Value.Result;
			for (const FText& Error : Pair.Value.ValidationErrors) { Text += Error.ToString() + TEXT(" | "); }
			for (const FText& Warning : Pair.Value.ValidationWarnings) { Text += Warning.ToString() + TEXT(" | "); }
			return Text;
		}
		return Text;
	}
}

UCirrovaEditorAssetSelfTestCommandlet::UCirrovaEditorAssetSelfTestCommandlet()
{
	IsClient = false;
	IsEditor = true;
	IsServer = false;
	LogToConsole = true;
	// 无效定义校验会按预期记录 Error 日志；退出码以本 Commandlet 的 Check 结果为准。
	UseCommandletResultAsExitCode = true;
}

int32 UCirrovaEditorAssetSelfTestCommandlet::Main(const FString& Params)
{
	FString Phase = TEXT("All");
	FParse::Value(*Params, TEXT("SelfTestPhase="), Phase);
	FString RootDirectory;
	if (!FParse::Value(*Params, TEXT("SelfTestRoot="), RootDirectory) || RootDirectory.IsEmpty())
	{
		RootDirectory = FPaths::Combine(
			FPaths::ProjectSavedDir(), TEXT("CirrovaTests"),
			FString::Printf(TEXT("DefinitionAssetSelfTest_%s"), *FGuid::NewGuid().ToString(EGuidFormats::Short)));
	}
	RootDirectory = FPaths::ConvertRelativePathToFull(RootDirectory);
	const FString MountDirectory = FPaths::Combine(RootDirectory, TEXT("Mount"));
	const FString ContentDirectory = MountDirectory.EndsWith(TEXT("/")) ? MountDirectory : MountDirectory + TEXT("/");
	FString ProjectContentDirectory = FPaths::ConvertRelativePathToFull(FPaths::ProjectContentDir());
	if (!ProjectContentDirectory.EndsWith(TEXT("/"))) { ProjectContentDirectory += TEXT("/"); }
	const auto IsUnderProjectContent = [&ProjectContentDirectory](const FString& Path)
	{
		FString FullPath = FPaths::ConvertRelativePathToFull(Path);
		FullPath.ReplaceInline(TEXT("\\"), TEXT("/"));
		FString FullDir = ProjectContentDirectory;
		FullDir.ReplaceInline(TEXT("\\"), TEXT("/"));
		const FString RootDir = FullDir.EndsWith(TEXT("/")) ? FullDir.LeftChop(1) : FullDir;
		return FullPath.Equals(RootDir, ESearchCase::IgnoreCase)
			|| FullPath.StartsWith(FullDir, ESearchCase::IgnoreCase);
	};

	TArray<FString> ReportLines;
	int32 FailureCount = 0;
	const auto Check = [&ReportLines, &FailureCount, &Phase](const bool bCondition, const FString& Label)
	{
		const FString Line = FString::Printf(TEXT("[%s][%s] %s"), *Phase, bCondition ? TEXT("PASS") : TEXT("FAIL"), *Label);
		ReportLines.Add(Line);
		UE_LOG(LogCirrovaEditor, Display, TEXT("DefinitionAssetSelfTest: %s"), *Line);
		if (!bCondition) { ++FailureCount; }
	};
	const auto WriteReport = [&ReportLines, &Phase, &RootDirectory, &FailureCount]()
	{
		const FString Path = FPaths::Combine(RootDirectory, FString::Printf(TEXT("DefinitionAssetSelfTest_%s_report.txt"), *Phase));
		ReportLines.Add(FString::Printf(TEXT("Result: %s (%d failures)"),
			FailureCount == 0 ? TEXT("PASS") : TEXT("FAIL"), FailureCount));
		FFileHelper::SaveStringToFile(FString::Join(ReportLines, TEXT("\n")) + TEXT("\n"), *Path,
			FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
		UE_LOG(LogCirrovaEditor, Display, TEXT("DefinitionAssetSelfTest: Report=%s"), *Path);
	};

	UE_LOG(LogCirrovaEditor, Display, TEXT("DefinitionAssetSelfTest: Phase=%s Root=%s"), *Phase, *RootDirectory);
	Check(Phase == TEXT("Write") || Phase == TEXT("Reload") || Phase == TEXT("All"), TEXT("Phase 参数合法: ") + Phase);
	const bool bRootUnderProjectContent = IsUnderProjectContent(ContentDirectory);
	Check(!bRootUnderProjectContent, TEXT("隔离根目录不在项目 Content 目录: ") + ContentDirectory);
	if (FailureCount != 0)
	{
		if (!bRootUnderProjectContent)
		{
			IFileManager::Get().MakeDirectory(*RootDirectory, true);
			WriteReport();
		}
		UE_LOG(LogCirrovaEditor, Error, TEXT("DefinitionAssetSelfTest: 隔离根或 Phase 非法，已中止且未写出资产。"));
		return 1;
	}
	IFileManager::Get().MakeDirectory(*ContentDirectory, true);

	const CirrovaAuthoring::FCirrovaAuthoringSnapshot ExpectedSnapshot = MakeSelfTestSnapshot();
	const uint64 ExpectedHash = CirrovaAuthoring::ComputeSnapshotHash(ExpectedSnapshot);
	FString ExpectedGraphJson;
	FString ExpectedControlJson;
	FString JsonError;
	Check(ExpectedSnapshot.ModuleGraph.ToJson(ExpectedGraphJson, JsonError), TEXT("源模块图 JSON 可序列化: ") + JsonError);
	Check(ExpectedSnapshot.ControlGraph.ToJson(ExpectedControlJson, JsonError), TEXT("源控制图 JSON 可序列化: ") + JsonError);

	const TRefCountPtr<UE::PackageName::IMountPoint> MountPoint =
		FPackageName::RegisterMountPoint(SelfTestMountRoot, ContentDirectory);
	Check(MountPoint.IsValid(), TEXT("注册 Saved 隔离挂载点: ") + SelfTestMountRoot + TEXT(" -> ") + ContentDirectory);
	if (!MountPoint.IsValid())
	{
		WriteReport();
		return 1;
	}

	const FString ValidPackageName = SelfTestMountRoot + TEXT("PersistDefinition");
	const FString InvalidPackageName = SelfTestMountRoot + TEXT("InvalidDefinition");
	const FString OldPackageName = SelfTestMountRoot + TEXT("OldDefinition");
	const FString CopyPackageName = SelfTestMountRoot + TEXT("PersistDefinitionCopy");
	const FString ValidFileName = FPackageName::LongPackageNameToFilename(ValidPackageName, FPackageName::GetAssetPackageExtension());
	const FString InvalidFileName = FPackageName::LongPackageNameToFilename(InvalidPackageName, FPackageName::GetAssetPackageExtension());
	const FString OldFileName = FPackageName::LongPackageNameToFilename(OldPackageName, FPackageName::GetAssetPackageExtension());
	const FString CopyFileName = FPackageName::LongPackageNameToFilename(CopyPackageName, FPackageName::GetAssetPackageExtension());

	const auto WritePhase = [&]() -> bool
	{
		UCirrovaVehicleDefinitionFactory* Factory = NewObject<UCirrovaVehicleDefinitionFactory>(GetTransientPackage());
		Check(Factory != nullptr, TEXT("创建 UCirrovaVehicleDefinitionFactory"));
		const auto SaveDefinition = [&](const FString& PackageName, const FString& AssetName,
			const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot, const FString& ExpectedFile) -> bool
		{
			UPackage* Package = CreatePackage(*PackageName);
			UCirrovaVehicleDefinition* Asset = (Package && Factory)
				? Cast<UCirrovaVehicleDefinition>(Factory->FactoryCreateNew(
					UCirrovaVehicleDefinition::StaticClass(), Package, FName(*AssetName),
					RF_Public | RF_Standalone, nullptr, nullptr))
				: nullptr;
			Check(Asset != nullptr, FString::Printf(TEXT("工厂创建定义资产: %s"), *PackageName));
			if (!Asset) { return false; }
			CirrovaAuthoring::ApplySnapshotToDefinition(Snapshot, Asset);
			FCirrovaEditorGraphController Controller;
			Controller.InitializeFromDefinition(Asset, PackageName);
			FString SaveError;
			const bool bSaved = Controller.SaveOpenedDefinitionExplicit(Asset, SaveError);
			Check(bSaved, FString::Printf(TEXT("SaveOpenedDefinitionExplicit 保存: %s %s"), *PackageName, *SaveError));
			Check(IFileManager::Get().FileExists(*ExpectedFile), TEXT(".uasset 已写出: ") + ExpectedFile);
			Check(!IsUnderProjectContent(ExpectedFile),
				TEXT(".uasset 未写入项目 Content 目录: ") + ExpectedFile);
			return bSaved;
		};
		SaveDefinition(ValidPackageName, TEXT("PersistDefinition"), ExpectedSnapshot, ValidFileName);
		SaveDefinition(InvalidPackageName, TEXT("InvalidDefinition"), MakeInvalidSnapshot(), InvalidFileName);
		SaveDefinition(OldPackageName, TEXT("OldDefinition"), MakeOldSnapshot(), OldFileName);

		// 卸载写入阶段的内存包，便于同一进程 All 模式或下一进程从磁盘重新加载。
		TArray<UPackage*> ToUnload;
		for (const FString& PackageName : { ValidPackageName, InvalidPackageName, OldPackageName })
		{
			if (UPackage* Package = FindPackage(nullptr, *PackageName))
			{
				ToUnload.Add(Package);
			}
		}
		if (!ToUnload.IsEmpty())
		{
			FText UnloadError;
			const bool bUnloaded = UPackageTools::UnloadPackages(ToUnload, UnloadError, true);
			Check(bUnloaded, TEXT("写入阶段后卸载内存包: ") + UnloadError.ToString());
		}
		ReportLines.Add(TEXT("ExpectedHash=") + LexToString(ExpectedHash));
		ReportLines.Add(TEXT("ValidAsset=") + ValidFileName);
		ReportLines.Add(TEXT("InvalidAsset=") + InvalidFileName);
		ReportLines.Add(TEXT("OldAsset=") + OldFileName);
		return FailureCount == 0;
	};

	const auto ReloadPhase = [&]() -> bool
	{
		for (const FString& File : { ValidFileName, InvalidFileName, OldFileName })
		{
			Check(IFileManager::Get().FileExists(*File), TEXT("磁盘上存在隔离资产: ") + File);
		}
		const auto LoadDefinition = [&](const FString& PackageName, const FString& AssetName) -> UCirrovaVehicleDefinition*
		{
			UPackage* Package = LoadPackage(nullptr, *PackageName, LOAD_None);
			UCirrovaVehicleDefinition* Asset = Package
				? FindObject<UCirrovaVehicleDefinition>(Package, *AssetName)
				: nullptr;
			Check(Asset != nullptr, FString::Printf(TEXT("从磁盘重新加载: %s.%s"), *PackageName, *AssetName));
			return Asset;
		};
		UCirrovaVehicleDefinition* ReloadedValid = LoadDefinition(ValidPackageName, TEXT("PersistDefinition"));
		UCirrovaVehicleDefinition* ReloadedInvalid = LoadDefinition(InvalidPackageName, TEXT("InvalidDefinition"));
		UCirrovaVehicleDefinition* ReloadedOld = LoadDefinition(OldPackageName, TEXT("OldDefinition"));
		if (!ReloadedValid || !ReloadedInvalid || !ReloadedOld)
		{
			return false;
		}

		const CirrovaAuthoring::FCirrovaAuthoringSnapshot ReloadedSnapshot =
			CirrovaAuthoring::CaptureDefinitionSnapshot(ReloadedValid);
		const uint64 ReloadedHash = CirrovaAuthoring::ComputeSnapshotHash(ReloadedSnapshot);
		Check(ReloadedHash == ExpectedHash, FString::Printf(TEXT("跨进程重载哈希无漂移: %llu == %llu"),
			static_cast<unsigned long long>(ExpectedHash), static_cast<unsigned long long>(ReloadedHash)));
		Check(RolesAndBindingsEqual(ReloadedSnapshot, ExpectedSnapshot), TEXT("跨进程重载角色声明与提供者映射无漂移"));
		FString ReloadedGraphJson;
		FString ReloadedControlJson;
		Check(ReloadedSnapshot.ModuleGraph.ToJson(ReloadedGraphJson, JsonError) && ReloadedGraphJson == ExpectedGraphJson,
			TEXT("跨进程重载模块图 JSON 无漂移"));
		Check(ReloadedSnapshot.ControlGraph.ToJson(ReloadedControlJson, JsonError) && ReloadedControlJson == ExpectedControlJson,
			TEXT("跨进程重载控制图 JSON 无漂移"));
		const CirrovaAuthoring::FCirrovaPreCookReport CookReport =
			CirrovaAuthoring::ValidateDefinitionForCook(ReloadedValid);
		Check(CookReport.bPassed && CookReport.CanonicalHash == ExpectedHash,
			TEXT("跨进程重载后 ValidateDefinitionForCook 通过且哈希一致: ") + CookReport.Describe());

		// 1) 通过 UEditorValidatorSubsystem 自动发现并执行注册校验器（有效/无效/旧版本）。
		UEditorValidatorSubsystem* Subsystem = GEditor
			? GEditor->GetEditorSubsystem<UEditorValidatorSubsystem>() : nullptr;
		Check(Subsystem != nullptr, TEXT("获取编辑器校验子系统 UEditorValidatorSubsystem"));
		if (Subsystem)
		{
			const FAssetData ValidData(ReloadedValid);
			const FAssetData InvalidData(ReloadedInvalid);
			const FAssetData OldData(ReloadedOld);
			Check(ValidData.IsValid() && InvalidData.IsValid() && OldData.IsValid(), TEXT("构造三份 FAssetData"));
			TArray<FAssetData> AssetDataList;
			AssetDataList.Add(ValidData);
			AssetDataList.Add(InvalidData);
			AssetDataList.Add(OldData);
			FValidateAssetsSettings Settings;
			Settings.bSilent = true;
			Settings.bCollectPerAssetDetails = true;
			Settings.bSkipExcludedDirectories = false;
			Settings.bShowIfNoFailures = false;
			Settings.bLoadAssetsForValidation = true;
			Settings.ValidationUsecase = EDataValidationUsecase::Commandlet;
			Settings.ShowMessageLogSeverity.Reset();
			FValidateAssetsResults Results;
			Subsystem->ValidateAssetsWithSettings(AssetDataList, Settings, Results);
			const FTopLevelAssetPath ValidatorPath = UCirrovaVehicleDefinitionValidator::StaticClass()->GetClassPathName();
			const FValidatorStatistics* Stats = Results.ValidatorStatistics.Find(ValidatorPath);
			Check(Stats != nullptr && Stats->AssetsValidated >= 3,
				FString::Printf(TEXT("校验子系统自动发现 UCirrovaVehicleDefinitionValidator 并运行（AssetsValidated=%d, 全部统计=%d）"),
					Stats ? Stats->AssetsValidated : 0, Results.ValidatorStatistics.Num()));
			Check(Results.NumRequested == 3 && Results.NumChecked == 3,
				FString::Printf(TEXT("校验子系统检查数量（requested=%d checked=%d valid=%d invalid=%d warnings=%d skipped=%d）"),
					Results.NumRequested, Results.NumChecked, Results.NumValid, Results.NumInvalid,
					Results.NumWarnings, Results.NumSkipped));
			EDataValidationResult DetailResult = EDataValidationResult::NotValidated;
			FString DetailText = FindDetailErrorsAndWarnings(Results, FName(TEXT("PersistDefinition")), DetailResult);
			Check(DetailResult == EDataValidationResult::Valid && !DetailText.Contains(TEXT("Cook.")),
				TEXT("校验子系统有效资产结果 Valid 且无错误: ") + DetailText);
			DetailResult = EDataValidationResult::NotValidated;
			DetailText = FindDetailErrorsAndWarnings(Results, FName(TEXT("InvalidDefinition")), DetailResult);
			Check(DetailResult == EDataValidationResult::Invalid && DetailText.Contains(TEXT("Cook.MissingModuleType")),
				TEXT("校验子系统无效资产结果 Invalid+Cook.MissingModuleType: ") + DetailText);
			DetailResult = EDataValidationResult::NotValidated;
			DetailText = FindDetailErrorsAndWarnings(Results, FName(TEXT("OldDefinition")), DetailResult);
			Check(DetailResult == EDataValidationResult::Valid && DetailText.Contains(TEXT("Cook.MigrationRequired")),
				TEXT("校验子系统旧版本资产结果 Valid+Cook.MigrationRequired Warning: ") + DetailText);

			// 与直接调用校验器结果对照，确认自动发现路径与直接调用一致。
			TStrongObjectPtr<UCirrovaVehicleDefinitionValidator> DirectValidator(
				NewObject<UCirrovaVehicleDefinitionValidator>(GetTransientPackage()));
			FDataValidationContext GoodContext;
			FDataValidationContext BadContext;
			FDataValidationContext OldContext;
			const EDataValidationResult DirectGood = DirectValidator->ValidateLoadedAsset(FAssetData(), ReloadedValid, GoodContext);
			const EDataValidationResult DirectBad = DirectValidator->ValidateLoadedAsset(FAssetData(), ReloadedInvalid, BadContext);
			const EDataValidationResult DirectOld = DirectValidator->ValidateLoadedAsset(FAssetData(), ReloadedOld, OldContext);
			Check(DirectGood == EDataValidationResult::Valid && GoodContext.GetNumErrors() == 0
				&& DirectBad == EDataValidationResult::Invalid && BadContext.GetNumErrors() > 0
				&& DirectOld == EDataValidationResult::Valid && OldContext.GetNumWarnings() > 0,
				FString::Printf(TEXT("直接调用结果与自动发现预期一致（valid=%d invalid=%d old=%d errors=%u warnings=%u）"),
					static_cast<int32>(DirectGood), static_cast<int32>(DirectBad), static_cast<int32>(DirectOld),
					BadContext.GetNumErrors(), OldContext.GetNumWarnings()));
		}

		// 2) 通过 AssetTools 复制定义资产到隔离挂载目录，保存后重新加载副本验证 canonical 数据一致。
		FAssetToolsModule& AssetToolsModule = FModuleManager::LoadModuleChecked<FAssetToolsModule>(TEXT("AssetTools"));
		IAssetTools& AssetTools = AssetToolsModule.Get();
		UObject* DuplicatedObject = AssetTools.DuplicateAsset(
			TEXT("PersistDefinitionCopy"), TEXT("/CirrovaEditorSelfTest"), ReloadedValid);
		UCirrovaVehicleDefinition* Duplicated = Cast<UCirrovaVehicleDefinition>(DuplicatedObject);
		Check(Duplicated != nullptr && Duplicated != ReloadedValid,
			FString::Printf(TEXT("AssetTools 复制资产到隔离目录: %s"), Duplicated ? *Duplicated->GetPathName() : TEXT("<null>")));
		if (Duplicated)
		{
			FCirrovaEditorGraphController CopyController;
			CopyController.InitializeFromDefinition(Duplicated, CopyPackageName);
			FString CopySaveError;
			const int32 CopyFlags = Duplicated->GetPackage() ? static_cast<int32>(Duplicated->GetPackage()->GetFlags()) : -1;
			const bool bCopySaved = CopyController.SaveOpenedDefinitionExplicit(Duplicated, CopySaveError);
			Check(bCopySaved, FString::Printf(TEXT("副本显式保存（flags=0x%X）: %s"), CopyFlags, *CopySaveError));
			Check(IFileManager::Get().FileExists(*CopyFileName), TEXT("副本 .uasset 已写出: ") + CopyFileName);
			Check(!IsUnderProjectContent(CopyFileName),
				TEXT("副本 .uasset 未写入项目 Content 目录"));

			if (UPackage* CopyPackage = Duplicated->GetPackage())
			{
				TArray<UPackage*> CopyPackages;
				CopyPackages.Add(CopyPackage);
				FText CopyUnloadError;
				UPackageTools::UnloadPackages(CopyPackages, CopyUnloadError, true);
			}
			UPackage* ReloadedCopyPackage = LoadPackage(nullptr, *CopyPackageName, LOAD_None);
			UCirrovaVehicleDefinition* ReloadedCopy = ReloadedCopyPackage
				? FindObject<UCirrovaVehicleDefinition>(ReloadedCopyPackage, TEXT("PersistDefinitionCopy"))
				: nullptr;
			Check(ReloadedCopy != nullptr, TEXT("从磁盘重新加载副本: ") + CopyPackageName);
			if (ReloadedCopy)
			{
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot CopySnapshot =
					CirrovaAuthoring::CaptureDefinitionSnapshot(ReloadedCopy);
				const uint64 CopyHash = CirrovaAuthoring::ComputeSnapshotHash(CopySnapshot);
				Check(CopyHash == ExpectedHash, FString::Printf(TEXT("重载副本哈希无漂移: %llu == %llu"),
					static_cast<unsigned long long>(ExpectedHash), static_cast<unsigned long long>(CopyHash)));
				FString CopyGraphJson;
				FString CopyControlJson;
				Check(CopySnapshot.ModuleGraph.ToJson(CopyGraphJson, JsonError) && CopyGraphJson == ExpectedGraphJson,
					TEXT("重载副本模块图 JSON 无漂移"));
				Check(CopySnapshot.ControlGraph.ToJson(CopyControlJson, JsonError) && CopyControlJson == ExpectedControlJson,
					TEXT("重载副本控制图 JSON 无漂移"));
				const CirrovaAuthoring::FCirrovaPreCookReport CopyCookReport =
					CirrovaAuthoring::ValidateDefinitionForCook(ReloadedCopy);
				Check(CopyCookReport.bPassed && CopyCookReport.CanonicalHash == ExpectedHash,
					TEXT("重载副本 ValidateDefinitionForCook 通过且哈希一致"));
				const CirrovaAuthoring::FCirrovaModuleGraphValidationResult CopyGraphValidation =
					CirrovaAuthoring::ValidateModuleGraphForHost(
						CopySnapshot.ModuleGraph, CirrovaAuthoring::GetStandardHostAnchors());
				Check(CopyGraphValidation.bValid, TEXT("重载副本模块图共享编译校验通过"));
				if (Subsystem)
				{
					FValidateAssetsSettings CopySettings;
					CopySettings.bSilent = true;
					CopySettings.bCollectPerAssetDetails = true;
					CopySettings.bSkipExcludedDirectories = false;
					CopySettings.bShowIfNoFailures = false;
					CopySettings.ValidationUsecase = EDataValidationUsecase::Commandlet;
					CopySettings.ShowMessageLogSeverity.Reset();
					FValidateAssetsResults CopyResults;
					TArray<FAssetData> CopyDataList;
					CopyDataList.Add(FAssetData(ReloadedCopy));
					Subsystem->ValidateAssetsWithSettings(CopyDataList, CopySettings, CopyResults);
					EDataValidationResult CopyDetailResult = EDataValidationResult::NotValidated;
					const FString CopyDetailText = FindDetailErrorsAndWarnings(
						CopyResults, FName(TEXT("PersistDefinitionCopy")), CopyDetailResult);
					Check(CopyDetailResult == EDataValidationResult::Valid && CopyResults.NumInvalid == 0,
						TEXT("校验子系统验证重载副本有效: ") + CopyDetailText);
				}
			}
			if (ReloadedCopyPackage)
			{
				TArray<UPackage*> CopyPackages;
				CopyPackages.Add(ReloadedCopyPackage);
				FText CopyUnloadError;
				UPackageTools::UnloadPackages(CopyPackages, CopyUnloadError, true);
			}
		}

		TArray<UPackage*> LoadedPackages;
		for (const FString& PackageName : { ValidPackageName, InvalidPackageName, OldPackageName })
		{
			if (UPackage* Package = FindPackage(nullptr, *PackageName))
			{
				LoadedPackages.Add(Package);
			}
		}
		if (!LoadedPackages.IsEmpty())
		{
			FText UnloadError;
			UPackageTools::UnloadPackages(LoadedPackages, UnloadError, true);
		}
		ReportLines.Add(TEXT("ExpectedHash=") + LexToString(ExpectedHash));
		ReportLines.Add(TEXT("ReloadedHash=") + LexToString(ReloadedHash));
		ReportLines.Add(TEXT("ValidAsset=") + ValidFileName);
		ReportLines.Add(TEXT("CopyAsset=") + CopyFileName);
		return FailureCount == 0;
	};

	if (Phase == TEXT("Write"))
	{
		WritePhase();
	}
	else if (Phase == TEXT("Reload"))
	{
		ReloadPhase();
	}
	else
	{
		if (WritePhase())
		{
			ReloadPhase();
		}
	}

	if (MountPoint.IsValid())
	{
		FPackageName::UnRegisterMountPoint(SelfTestMountRoot, ContentDirectory);
	}
	WriteReport();
	return FailureCount == 0 ? 0 : 1;
}
