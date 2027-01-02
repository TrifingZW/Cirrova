#include "CirrovaEditorAssetSelfTestCommandlet.h"

#include "AssetToolsModule.h"
#include "CirrovaAssetSettingsAnalysis.h"
#include "CirrovaAuthoring.h"
#include "CirrovaBuiltInModules.h"
#include "CirrovaDefaultGraph.h"
#include "CirrovaEditorAssetUtils.h"
#include "CirrovaEditorModule.h"
#include "CirrovaInputContract.h"
#include "CirrovaModule.h"
#include "CirrovaModuleClassCatalog.h"
#include "CirrovaModuleGraphDocument.h"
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
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "UObject/Package.h"
#include "UObject/StrongObjectPtr.h"
#include "UObject/UObjectGlobals.h"
#include "UObject/UnrealType.h"

namespace
{
	const FString SelfTestMountRoot = TEXT("/CirrovaEditorSelfTest/");

	void AddInputContractEntry(
		TArray<FCirrovaInputContractEntry>& Entries,
		const TCHAR* Name,
		const ECirrovaInputContractValueType Type,
		const float MinValue,
		const float MaxValue,
		const float DefaultValue
	)
	{
		FCirrovaInputContractEntry& Entry = Entries.AddDefaulted_GetRef();
		Entry.Name = FName(Name);
		Entry.Type = Type;
		Entry.MinValue = MinValue;
		Entry.MaxValue = MaxValue;
		Entry.DefaultScalar = DefaultValue;
		Entry.DefaultVector = FVector::ZeroVector;
		Entry.Unit = TEXT("比例");
		Entry.Semantics = FText::FromString(TEXT("自检输入通道"));
		Entry.Description = FText::FromString(TEXT("自检模块图输入源"));
		Entry.bOneShot = false;
		Entry.bContinuous = true;
	}

	FString JoinSessionDiagnostics(const CirrovaAuthoring::FCirrovaAuthoringSession& Session, const TCHAR* Fallback)
	{
		const FString Text = CirrovaAuthoring::Diagnostics::JoinText(Session.GetLastDiagnostics(), TEXT("；"));
		return Text.IsEmpty() ? FString(Fallback) : Text;
	}

	CirrovaAuthoring::FCirrovaAuthoringSnapshot MakeSelfTestSnapshot(FString& OutError)
	{
		OutError.Reset();
		FCirrovaModuleClassCatalog::Get().Refresh();
		CirrovaAuthoring::FCirrovaAuthoringSession Session;
		Session.SetTrackHistory(false);

		TArray<FCirrovaInputContractEntry> Contract;
		AddInputContractEntry(Contract, TEXT("EditorSelfTestChannel"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f);
		AddInputContractEntry(Contract, TEXT("Throttle"), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f);
		AddInputContractEntry(Contract, TEXT("Brake"), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f);
		AddInputContractEntry(Contract, TEXT("Steering"), ECirrovaInputContractValueType::Float, -1.0f, 1.0f, 0.0f);
		AddInputContractEntry(Contract, TEXT("EditorSelfTestUnused"), ECirrovaInputContractValueType::Float, 0.0f, 1.0f, 0.0f);
		if (!Session.SetInputContract(Contract))
		{
			OutError = JoinSessionDiagnostics(Session, TEXT("无法写入自检输入契约。"));
			return Session.GetSnapshot();
		}

		const auto AddSource = [&Session, &OutError](const TCHAR* Channel, const int64 PreferredId)
		{
			if (OutError.IsEmpty() && !Session.CreateSource(FName(Channel), PreferredId))
			{
				OutError = JoinSessionDiagnostics(Session, TEXT("无法创建自检输入源。"));
			}
		};
		AddSource(TEXT("EditorSelfTestChannel"), 1);
		AddSource(TEXT("Throttle"), 2);
		AddSource(TEXT("Brake"), 3);
		AddSource(TEXT("Steering"), 4);

		const auto AddModule = [&Session, &OutError](
			UClass* ModuleClass,
			const int64 StableId,
			const FVector& Location) -> bool
		{
			if (!OutError.IsEmpty())
			{
				return false;
			}
			if (!Session.CreateModule(ModuleClass, StableId, FTransform(FRotator::ZeroRotator, Location)))
			{
				OutError = JoinSessionDiagnostics(Session, TEXT("无法创建自检模块。"));
				return false;
			}
			return true;
		};
		AddModule(UThrusterModule::StaticClass(), 77, FVector(0.0, 0.0, 40.0));
		AddModule(UChassisModule::StaticClass(), 101, FVector::ZeroVector);
		AddModule(UEngineModule::StaticClass(), 102, FVector::ZeroVector);
		AddModule(UDriveshaftModule::StaticClass(), 103, FVector::ZeroVector);
		AddModule(USuspensionModule::StaticClass(), 104, FVector(140.0, -80.0, 0.0));
		AddModule(USteeringKnuckleModule::StaticClass(), 105, FVector(140.0, -80.0, 0.0));
		AddModule(UWheelModule::StaticClass(), 106, FVector(140.0, -80.0, 0.0));

		if (OutError.IsEmpty() && !Session.SetModuleParameter(77, FName(TEXT("ThrustN")), 125.0f))
		{
			OutError = JoinSessionDiagnostics(Session, TEXT("无法设置自检模块参数。"));
		}

		const auto AddEdge = [&Session, &OutError](
			const int64 SourceNodeId,
			const TCHAR* SourcePort,
			const int64 TargetNodeId,
			const TCHAR* TargetPort)
		{
			if (!OutError.IsEmpty())
			{
				return;
			}
			if (!Session.CreateEdge(SourceNodeId, FName(SourcePort), TargetNodeId, FName(TargetPort)))
			{
				OutError = JoinSessionDiagnostics(Session, TEXT("无法创建自检连线。"));
			}
		};
		AddEdge(1, TEXT("Value"), 77, TEXT("trigger"));
		AddEdge(2, TEXT("Value"), 102, TEXT("throttle"));
		AddEdge(3, TEXT("Value"), 105, TEXT("brake"));
		AddEdge(4, TEXT("Value"), 105, TEXT("steering"));
		AddEdge(101, TEXT("mount"), 104, TEXT("top"));
		AddEdge(104, TEXT("bottom"), 105, TEXT("top"));
		AddEdge(105, TEXT("bottom"), 106, TEXT("mount"));
		AddEdge(105, TEXT("shaft"), 106, TEXT("shaft"));
		AddEdge(102, TEXT("shaft"), 103, TEXT("in"));
		AddEdge(103, TEXT("out0"), 106, TEXT("shaft"));

		if (OutError.IsEmpty())
		{
			Session.SetModuleRoleName(101, FName(TEXT("Chassis")), FName(TEXT("Chassis")));
			Session.SetModuleRoleName(102, FName(TEXT("Engine")), FName(TEXT("Engine")));
			Session.SetModuleRoleName(103, FName(TEXT("Shaft")), FName(TEXT("Driveshaft")));
			Session.SetModuleRoleName(106, FName(TEXT("Wheel")), FName(TEXT("Wheel")));
		}
		return Session.GetSnapshot();
	}

	CirrovaAuthoring::FCirrovaAuthoringSnapshot MakeInvalidSnapshot()
	{
		FString Error;
		CirrovaAuthoring::FCirrovaAuthoringSnapshot Snapshot = MakeSelfTestSnapshot(Error);
		if (UCirrovaModuleGraph* Graph = Snapshot.GetMutableModuleGraph())
		{
			if (!Graph->Edges.IsEmpty())
			{
				Graph->Edges[0].Target.Port = FName(TEXT("MissingPort"));
			}
		}
		return Snapshot;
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

	bool TextEquals(const FText& A, const FText& B)
	{
		return A.EqualTo(B);
	}

	bool InputContractEquals(
		const TArray<FCirrovaInputContractEntry>& A,
		const TArray<FCirrovaInputContractEntry>& B
	)
	{
		if (A.Num() != B.Num())
		{
			return false;
		}
		for (int32 Index = 0; Index < A.Num(); ++Index)
		{
			const FCirrovaInputContractEntry& Left = A[Index];
			const FCirrovaInputContractEntry& Right = B[Index];
			if (Left.Name != Right.Name
				|| Left.Type != Right.Type
				|| Left.MinValue != Right.MinValue
				|| Left.MaxValue != Right.MaxValue
				|| Left.DefaultScalar != Right.DefaultScalar
				|| !Left.DefaultVector.Equals(Right.DefaultVector)
				|| Left.Unit != Right.Unit
				|| !TextEquals(Left.Semantics, Right.Semantics)
				|| !TextEquals(Left.Description, Right.Description)
				|| Left.bOneShot != Right.bOneShot
				|| Left.bContinuous != Right.bContinuous)
			{
				return false;
			}
		}
		return true;
	}

	const CirrovaEditor::FCirrovaAssetChecklistItem* FindChecklistItem(
		const CirrovaEditor::FCirrovaAssetSettingsAnalysis& Analysis,
		const FName Code,
		const int64 NodeId = 0,
		const int64 EdgeId = 0,
		const FName ChannelName = NAME_None
	)
	{
		return Analysis.Items.FindByPredicate(
			[Code, NodeId, EdgeId, ChannelName](const CirrovaEditor::FCirrovaAssetChecklistItem& Item)
			{
				return Item.Diagnostic.Code == Code
					&& (NodeId == 0 || Item.Diagnostic.NodeId == NodeId)
					&& (EdgeId == 0 || Item.Diagnostic.EdgeId == EdgeId)
					&& (ChannelName.IsNone() || Item.Diagnostic.ChannelName == ChannelName);
			});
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

	FString SnapshotError;
	const CirrovaAuthoring::FCirrovaAuthoringSnapshot ExpectedSnapshot = MakeSelfTestSnapshot(SnapshotError);
	Check(SnapshotError.IsEmpty(), TEXT("自检快照构建成功: ") + SnapshotError);
	const CirrovaAuthoring::FCirrovaDefinitionEditorValidation ExpectedValidation =
		CirrovaAuthoring::ValidateDefinitionForEditor(ExpectedSnapshot);
	Check(!ExpectedValidation.HasErrors(), TEXT("自检快照通过编辑器校验: ") + CirrovaAuthoring::Diagnostics::JoinText(ExpectedValidation.Diagnostics, TEXT("；")));
	const uint64 ExpectedHash = CirrovaAuthoring::ComputeSnapshotHash(ExpectedSnapshot);
	FString ExpectedGraphJson;
	FString JsonError;
	Check(ExpectedSnapshot.GetModuleGraph() != nullptr
		&& SerializeModuleGraphJson(
			*ExpectedSnapshot.GetModuleGraph(), ExpectedGraphJson, JsonError),
		TEXT("源模块图 JSON 可序列化: ") + JsonError);

	const TRefCountPtr<UE::PackageName::IMountPoint> MountPoint =
		FPackageName::RegisterMountPoint(SelfTestMountRoot, ContentDirectory);
	Check(MountPoint.IsValid(), TEXT("注册 Saved 隔离挂载点: ") + SelfTestMountRoot + TEXT(" -> ") + ContentDirectory);
	if (!MountPoint.IsValid())
	{
		WriteReport();
		return 1;
	}

	// 模块类目录、类型信息与实例创建。
	{
		FCirrovaModuleClassCatalog& ClassCatalog = FCirrovaModuleClassCatalog::Get();
		ClassCatalog.Refresh();
		for (const TCHAR* TypeId : { TEXT("Engine"), TEXT("Chassis"), TEXT("Wheel"), TEXT("Driveshaft"), TEXT("Suspension"), TEXT("SteeringKnuckle") })
		{
			Check(ClassCatalog.FindClassByTypeId(FName(TypeId)) != nullptr,
				FString::Printf(TEXT("模块类目录包含 %s"), TypeId));
		}

		const CirrovaAuthoring::FCirrovaModuleTypeInfo EngineInfo =
			CirrovaAuthoring::BuildModuleTypeInfo(FName(TEXT("Engine")));
		Check(EngineInfo.TypeId == FName(TEXT("Engine"))
			&& !EngineInfo.DisplayName.IsEmpty()
			&& EngineInfo.bHasPhysicsStrategy
			&& !EngineInfo.Ports.IsEmpty()
			&& !EngineInfo.RoleSlots.IsEmpty(),
			TEXT("Engine 类型信息含显示名/物理策略/端口/角色槽"));

		const TArray<CirrovaAuthoring::FCirrovaModuleTypeInfo> Library = CirrovaAuthoring::GetModuleLibrary();
		Check(Library.ContainsByPredicate([](const CirrovaAuthoring::FCirrovaModuleTypeInfo& Info)
			{
				return Info.TypeId == FName(TEXT("Chassis")) || Info.TypeId == FName(TEXT("Engine"));
			}),
			TEXT("模块库包含内置模块类型"));

		TStrongObjectPtr<UCirrovaModule> EngineInstance(
			CreateModuleInstance(GetTransientPackage(), UEngineModule::StaticClass()));
		Check(EngineInstance.IsValid()
			&& EngineInstance->TypeId == FName(TEXT("Engine"))
			&& EngineInstance->GetPhysics() != nullptr,
			TEXT("CreateModuleInstance 创建模块实例并初始化物理策略"));
	}

	const FString ValidPackageName = SelfTestMountRoot + TEXT("PersistDefinition");
	const FString InvalidPackageName = SelfTestMountRoot + TEXT("InvalidDefinition");
	const FString CopyPackageName = SelfTestMountRoot + TEXT("PersistDefinitionCopy");
	const FString ValidFileName = FPackageName::LongPackageNameToFilename(ValidPackageName, FPackageName::GetAssetPackageExtension());
	const FString InvalidFileName = FPackageName::LongPackageNameToFilename(InvalidPackageName, FPackageName::GetAssetPackageExtension());
	const FString CopyFileName = FPackageName::LongPackageNameToFilename(CopyPackageName, FPackageName::GetAssetPackageExtension());

	const auto WritePhase = [&]() -> bool
	{
		UCirrovaVehicleDefinitionFactory* Factory = NewObject<UCirrovaVehicleDefinitionFactory>(GetTransientPackage());
		Check(Factory != nullptr, TEXT("创建 UCirrovaVehicleDefinitionFactory"));
		const auto SaveDefinition = [&](const FString& PackageName, const FString& AssetName,
			const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot, const FString& ExpectedFile,
			const bool bWriteEditorData) -> bool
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
			if (bWriteEditorData)
			{
#if WITH_EDITORONLY_DATA
				FCirrovaEditorNodePlacement Placement;
				Placement.StableId = 1;
				Placement.Position = FVector2D(12.0, 34.0);
				Asset->EditorData.ModuleGraph.bHasNodePlacements = true;
				Asset->EditorData.ModuleGraph.NodePlacements.Add(Placement);
#endif
			}
			FString SaveError;
			const bool bSaved = CirrovaEditor::SaveOpenedDefinitionExplicit(Asset, SaveError);
			Check(bSaved, FString::Printf(TEXT("SaveOpenedDefinitionExplicit 保存: %s %s"), *PackageName, *SaveError));
			Check(IFileManager::Get().FileExists(*ExpectedFile), TEXT(".uasset 已写出: ") + ExpectedFile);
			Check(!IsUnderProjectContent(ExpectedFile),
				TEXT(".uasset 未写入项目 Content 目录: ") + ExpectedFile);
			return bSaved;
		};
		SaveDefinition(ValidPackageName, TEXT("PersistDefinition"), ExpectedSnapshot, ValidFileName, true);
		SaveDefinition(InvalidPackageName, TEXT("InvalidDefinition"), MakeInvalidSnapshot(), InvalidFileName, false);

		TArray<UPackage*> ToUnload;
		for (const FString& PackageName : { ValidPackageName, InvalidPackageName })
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
		return FailureCount == 0;
	};

	const auto ReloadPhase = [&]() -> bool
	{
		for (const FString& File : { ValidFileName, InvalidFileName })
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
		if (!ReloadedValid || !ReloadedInvalid)
		{
			return false;
		}

#if WITH_EDITORONLY_DATA
		const FCirrovaDefinitionEditorData& EditorData = ReloadedValid->EditorData;
		const bool bPlacementPreserved = EditorData.ModuleGraph.NodePlacements.Num() == 1
			&& EditorData.ModuleGraph.NodePlacements[0].StableId == 1
			&& EditorData.ModuleGraph.NodePlacements[0].Position.Equals(FVector2D(12.0, 34.0), 1.0e-4);
		Check(EditorData.ModuleGraph.bHasNodePlacements && bPlacementPreserved,
			FString::Printf(TEXT("EditorData 跨重载保留: bHasNodePlacements=%d placements=%d"),
				EditorData.ModuleGraph.bHasNodePlacements ? 1 : 0,
				EditorData.ModuleGraph.NodePlacements.Num()));
#endif

		const CirrovaAuthoring::FCirrovaAuthoringSnapshot ReloadedSnapshot =
			CirrovaAuthoring::CaptureDefinitionSnapshot(ReloadedValid);
		const uint64 ReloadedHash = CirrovaAuthoring::ComputeSnapshotHash(ReloadedSnapshot);
		Check(ReloadedHash == ExpectedHash, FString::Printf(TEXT("跨进程重载哈希无漂移: %llu == %llu"),
			static_cast<unsigned long long>(ExpectedHash), static_cast<unsigned long long>(ReloadedHash)));
		Check(InputContractEquals(ReloadedSnapshot.InputContract, ExpectedSnapshot.InputContract),
			TEXT("跨进程重载输入契约无漂移"));
		FString ReloadedGraphJson;
		Check(ReloadedSnapshot.GetModuleGraph() != nullptr
			&& SerializeModuleGraphJson(*ReloadedSnapshot.GetModuleGraph(), ReloadedGraphJson, JsonError)
			&& ReloadedGraphJson == ExpectedGraphJson,
			TEXT("跨进程重载模块图 JSON 无漂移"));
		const CirrovaAuthoring::FCirrovaPreCookReport CookReport =
			CirrovaAuthoring::ValidateDefinitionForCook(ReloadedValid);
		Check(CookReport.bPassed && CookReport.CanonicalHash == ExpectedHash,
			TEXT("跨进程重载后 ValidateDefinitionForCook 通过且哈希一致: ") + CookReport.Describe());

		UEditorValidatorSubsystem* Subsystem = GEditor
			? GEditor->GetEditorSubsystem<UEditorValidatorSubsystem>() : nullptr;
		Check(Subsystem != nullptr, TEXT("获取编辑器校验子系统 UEditorValidatorSubsystem"));
		if (Subsystem)
		{
			const FAssetData ValidData(ReloadedValid);
			const FAssetData InvalidData(ReloadedInvalid);
			Check(ValidData.IsValid() && InvalidData.IsValid(), TEXT("构造两份 FAssetData"));
			TArray<FAssetData> AssetDataList;
			AssetDataList.Add(ValidData);
			AssetDataList.Add(InvalidData);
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
			Check(Stats != nullptr && Stats->AssetsValidated >= 2,
				FString::Printf(TEXT("校验子系统自动发现 UCirrovaVehicleDefinitionValidator 并运行（AssetsValidated=%d, 全部统计=%d）"),
					Stats ? Stats->AssetsValidated : 0, Results.ValidatorStatistics.Num()));
			Check(Results.NumRequested == 2 && Results.NumChecked == 2,
				FString::Printf(TEXT("校验子系统检查数量（requested=%d checked=%d valid=%d invalid=%d warnings=%d skipped=%d）"),
					Results.NumRequested, Results.NumChecked, Results.NumValid, Results.NumInvalid,
					Results.NumWarnings, Results.NumSkipped));
			EDataValidationResult DetailResult = EDataValidationResult::NotValidated;
			FString DetailText = FindDetailErrorsAndWarnings(Results, FName(TEXT("PersistDefinition")), DetailResult);
			Check(DetailResult == EDataValidationResult::Valid && !DetailText.Contains(TEXT("Cook.")),
				TEXT("校验子系统有效资产结果 Valid 且无错误: ") + DetailText);
			DetailResult = EDataValidationResult::NotValidated;
			DetailText = FindDetailErrorsAndWarnings(Results, FName(TEXT("InvalidDefinition")), DetailResult);
			Check(DetailResult == EDataValidationResult::Invalid
				&& (DetailText.Contains(TEXT("Graph.EdgePortMissing"))
					|| DetailText.Contains(TEXT("Module.ContractInvalid"))
					|| DetailText.Contains(TEXT("Graph.Edge"))),
				TEXT("校验子系统无效资产结果 Invalid 且包含模块图错误诊断: ") + DetailText);

			TStrongObjectPtr<UCirrovaVehicleDefinitionValidator> DirectValidator(
				NewObject<UCirrovaVehicleDefinitionValidator>(GetTransientPackage()));
			FDataValidationContext GoodContext;
			FDataValidationContext BadContext;
			const EDataValidationResult DirectGood = DirectValidator->ValidateLoadedAsset(FAssetData(), ReloadedValid, GoodContext);
			const EDataValidationResult DirectBad = DirectValidator->ValidateLoadedAsset(FAssetData(), ReloadedInvalid, BadContext);
			Check(DirectGood == EDataValidationResult::Valid && GoodContext.GetNumErrors() == 0
				&& DirectBad == EDataValidationResult::Invalid && BadContext.GetNumErrors() > 0,
				FString::Printf(TEXT("直接调用结果与自动发现预期一致（valid=%d invalid=%d errors=%u）"),
					static_cast<int32>(DirectGood), static_cast<int32>(DirectBad),
					BadContext.GetNumErrors()));
		}

		FAssetToolsModule& AssetToolsModule = FModuleManager::LoadModuleChecked<FAssetToolsModule>(TEXT("AssetTools"));
		IAssetTools& AssetTools = AssetToolsModule.Get();
		UObject* DuplicatedObject = AssetTools.DuplicateAsset(
			TEXT("PersistDefinitionCopy"), TEXT("/CirrovaEditorSelfTest"), ReloadedValid);
		UCirrovaVehicleDefinition* Duplicated = Cast<UCirrovaVehicleDefinition>(DuplicatedObject);
		Check(Duplicated != nullptr && Duplicated != ReloadedValid,
			FString::Printf(TEXT("AssetTools 复制资产到隔离目录: %s"), Duplicated ? *Duplicated->GetPathName() : TEXT("<null>")));
		if (Duplicated)
		{
			FString CopySaveError;
			const int32 CopyFlags = Duplicated->GetPackage() ? static_cast<int32>(Duplicated->GetPackage()->GetFlags()) : -1;
			const bool bCopySaved = CirrovaEditor::SaveOpenedDefinitionExplicit(Duplicated, CopySaveError);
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
				Check(InputContractEquals(CopySnapshot.InputContract, ExpectedSnapshot.InputContract),
					TEXT("重载副本输入契约无漂移"));
				FString CopyGraphJson;
				Check(CopySnapshot.GetModuleGraph() != nullptr
					&& SerializeModuleGraphJson(*CopySnapshot.GetModuleGraph(), CopyGraphJson, JsonError)
					&& CopyGraphJson == ExpectedGraphJson,
					TEXT("重载副本模块图 JSON 无漂移"));
				const CirrovaAuthoring::FCirrovaPreCookReport CopyCookReport =
					CirrovaAuthoring::ValidateDefinitionForCook(ReloadedCopy);
				Check(CopyCookReport.bPassed && CopyCookReport.CanonicalHash == ExpectedHash,
					TEXT("重载副本 ValidateDefinitionForCook 通过且哈希一致"));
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
		for (const FString& PackageName : { ValidPackageName, InvalidPackageName })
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

	// 编写会话：创建/删除/撤销与类替换。
	{
		CirrovaAuthoring::FCirrovaAuthoringSession Session;
		Session.InitializeFromSnapshot(ExpectedSnapshot);
		int64 CreatedId = 0;
		Check(Session.CreateModule(UCirrovaModule::StaticClass(), 0, FTransform::Identity, &CreatedId) == false,
			TEXT("抽象模块类创建被拒绝"));
		Check(Session.CreateModule(UBalloonModule::StaticClass(), 500, FTransform::Identity, &CreatedId)
			&& CreatedId == 500,
			TEXT("会话创建模块实例: ") + JoinSessionDiagnostics(Session, TEXT("未知错误")));
		Check(Session.DeleteNode(500) && Session.Undo(), TEXT("会话删除与撤销模块节点"));
		Check(Session.GetModuleGraph() && Session.GetModuleGraph()->FindModule(500) != nullptr,
			TEXT("撤销恢复被删除模块节点"));
		Check(Session.Redo() && Session.GetModuleGraph() && Session.GetModuleGraph()->FindModule(500) == nullptr,
			TEXT("重做再次删除模块节点"));
		Check(Session.SetModuleClass(77, UBalloonModule::StaticClass()),
			TEXT("会话替换模块类: ") + JoinSessionDiagnostics(Session, TEXT("未知错误")));
		const FCirrovaGraphModule* Replaced = Session.GetModuleGraph() ? Session.GetModuleGraph()->FindModule(77) : nullptr;
		Check(Replaced && Replaced->Module && Replaced->Module->IsA<UBalloonModule>(),
			TEXT("替换后模块实例类正确"));
	}

	// 资产设置分析：未使用输入契约信息项、错误项定位与重复角色。
	{
		const CirrovaEditor::FCirrovaAssetSettingsAnalysis CleanAnalysis =
			CirrovaEditor::AnalyzeAssetSettings(ExpectedSnapshot, nullptr, TEXT("/CirrovaEditorSelfTest/AnalyzerClean"));
		Check(!CleanAnalysis.HasErrors(), FString::Printf(TEXT("自检快照分析无错误（%d 项）"), CleanAnalysis.Items.Num()));
		const CirrovaEditor::FCirrovaAssetChecklistItem* UnusedItem = FindChecklistItem(
			CleanAnalysis,
			FName(TEXT("InputContract.EntryUnused")),
			0,
			0,
			FName(TEXT("EditorSelfTestUnused")));
		Check(UnusedItem != nullptr && !UnusedItem->bError && !UnusedItem->bWarning,
			TEXT("未使用输入契约条目产生信息项"));

		const CirrovaAuthoring::FCirrovaAuthoringSnapshot InvalidSnapshot = MakeInvalidSnapshot();
		const CirrovaEditor::FCirrovaAssetSettingsAnalysis InvalidAnalysis =
			CirrovaEditor::AnalyzeAssetSettings(InvalidSnapshot, nullptr, TEXT("/CirrovaEditorSelfTest/AnalyzerInvalid"));
		const CirrovaEditor::FCirrovaAssetChecklistItem* InvalidEdgeItem =
			FindChecklistItem(InvalidAnalysis, FName(TEXT("Graph.EdgePortMissing")));
		Check(InvalidEdgeItem != nullptr && InvalidEdgeItem->bError,
			TEXT("缺失端口边产生错误清单条目"));
		if (InvalidEdgeItem)
		{
			CirrovaAuthoring::FCirrovaAuthoringSession InvalidSession;
			InvalidSession.InitializeFromSnapshot(InvalidSnapshot);
			const CirrovaAuthoring::FCirrovaDiagnosticJumpTarget Target =
				InvalidSession.ResolveJumpTarget(InvalidEdgeItem->Diagnostic);
			Check(Target.bResolved
				&& InvalidEdgeItem->Diagnostic.EdgeId > 0
				&& (Target.NodeId != 0 || Target.EdgeId == InvalidEdgeItem->Diagnostic.EdgeId),
				TEXT("缺失端口的边诊断可定位到图内目标"));
		}

		CirrovaAuthoring::FCirrovaAuthoringSnapshot DuplicateRoleSnapshot = ExpectedSnapshot;
		if (UCirrovaModuleGraph* Graph = DuplicateRoleSnapshot.GetMutableModuleGraph())
		{
			if (FCirrovaGraphModule* WheelNode = Graph->FindModule(106))
			{
				bool bBound = false;
				for (FCirrovaModuleRoleBinding& Binding : WheelNode->RoleBindings)
				{
					if (Binding.SlotName == FName(TEXT("Wheel")))
					{
						Binding.RoleName = FName(TEXT("Chassis"));
						bBound = true;
						break;
					}
				}
				if (!bBound)
				{
					FCirrovaModuleRoleBinding& Binding = WheelNode->RoleBindings.AddDefaulted_GetRef();
					Binding.SlotName = FName(TEXT("Wheel"));
					Binding.RoleName = FName(TEXT("Chassis"));
				}
			}
		}
		const CirrovaEditor::FCirrovaAssetSettingsAnalysis DuplicateRoleAnalysis =
			CirrovaEditor::AnalyzeAssetSettings(DuplicateRoleSnapshot, nullptr, TEXT("/CirrovaEditorSelfTest/AnalyzerDuplicateRole"));
		const CirrovaEditor::FCirrovaAssetChecklistItem* DuplicateRoleItem =
			FindChecklistItem(DuplicateRoleAnalysis, FName(TEXT("Role.Duplicate")), 106);
		Check(DuplicateRoleItem != nullptr && DuplicateRoleItem->bError,
			TEXT("重复角色名产生错误清单条目"));
	}

	// 默认四轮模块图：显式 15 模块 / 30 连线，并通过编辑校验。
	{
		CirrovaAuthoring::FCirrovaAuthoringSession DefaultSession;
		FString DefaultError;
		Check(CirrovaEditor::BuildDefaultFourWheelGraph(DefaultSession, DefaultError),
			TEXT("生成默认四轮模块图: ") + DefaultError);
		const UCirrovaModuleGraph* DefaultGraph = DefaultSession.GetModuleGraph();
		Check(DefaultGraph && DefaultGraph->Modules.Num() == 15 && DefaultGraph->Sources.Num() == 3,
			FString::Printf(TEXT("默认四轮图模块=%d 输入源=%d"),
				DefaultGraph ? DefaultGraph->Modules.Num() : 0,
				DefaultGraph ? DefaultGraph->Sources.Num() : 0));
		Check(DefaultGraph && DefaultGraph->Edges.Num() == 30,
			FString::Printf(TEXT("默认四轮图连线=%d"), DefaultGraph ? DefaultGraph->Edges.Num() : 0));
		const CirrovaAuthoring::FCirrovaDefinitionEditorValidation DefaultValidation =
			CirrovaAuthoring::ValidateDefinitionForEditor(DefaultSession.GetSnapshot());
		Check(!DefaultValidation.HasErrors(),
			TEXT("默认四轮图通过编辑校验: ") + CirrovaAuthoring::Diagnostics::JoinText(DefaultValidation.Diagnostics, TEXT("；")));
	}

	// 载具定义工厂默认字段与输入契约预置。
	{
		UCirrovaVehicleDefinitionFactory* Factory = NewObject<UCirrovaVehicleDefinitionFactory>(GetTransientPackage());
		UCirrovaVehicleDefinition* Definition = Factory
			? Cast<UCirrovaVehicleDefinition>(Factory->FactoryCreateNew(
				UCirrovaVehicleDefinition::StaticClass(),
				GetTransientPackage(),
				FName(TEXT("EditorSelfTestFactoryDefinition")),
				RF_Transient,
				nullptr,
				nullptr))
			: nullptr;
		Check(Definition != nullptr, TEXT("创建载具定义工厂默认资产"));
		if (Definition)
		{
			const UCirrovaModuleGraph* Graph = Definition->GetModuleGraph();
			Check(Graph != nullptr
				&& Graph->Sources.IsEmpty()
				&& Graph->Modules.IsEmpty()
				&& Graph->Edges.IsEmpty(),
				TEXT("工厂默认模块图为空"));
			const TArray<FCirrovaInputContractEntry>& Contract = Definition->InputContract;
			const TCHAR* ExpectedNames[] = {
				TEXT("Throttle"), TEXT("Steering"), TEXT("Brake"), TEXT("Handbrake"),
				TEXT("Clutch"), TEXT("Boost"), TEXT("Pitch"), TEXT("Roll"), TEXT("Yaw"),
				TEXT("Gear"), TEXT("Reverse"), TEXT("ChangeUp"), TEXT("ChangeDown"),
				TEXT("TransmissionNeutral"), TEXT("EngineEnabled"),
				TEXT("LeftTrackRatio"), TEXT("RightTrackRatio")
			};
			bool bAllNamesPresent = true;
			for (const TCHAR* Name : ExpectedNames)
			{
				const FCirrovaInputContractEntry* Found = Contract.FindByPredicate(
					[Name](const FCirrovaInputContractEntry& Entry)
					{
						return Entry.Name == FName(Name);
					});
				if (!Found)
				{
					bAllNamesPresent = false;
				}
			}
			Check(bAllNamesPresent && Contract.Num() == UE_ARRAY_COUNT(ExpectedNames),
				FString::Printf(TEXT("工厂预置全部内置输入契约条目（实际 %d）"), Contract.Num()));
#if WITH_EDITORONLY_DATA
			Check(FMath::IsNearlyEqual(Definition->EditorData.ModuleGraph.Zoom, 1.0f)
				&& !Definition->EditorData.ModuleGraph.bHasNodePlacements
				&& Definition->EditorData.ModuleGraph.NodePlacements.IsEmpty(),
				TEXT("EditorData 默认为空视图状态"));
#endif
		}
	}

	// 快照应用/捕获与规范 JSON 版本 4 往返。
	{
		UCirrovaVehicleDefinition* TempDefinition = NewObject<UCirrovaVehicleDefinition>(
			GetTransientPackage(), NAME_None, RF_Transient);
		Check(TempDefinition != nullptr, TEXT("创建快照应用临时定义"));
		if (TempDefinition)
		{
			CirrovaAuthoring::ApplySnapshotToDefinition(ExpectedSnapshot, TempDefinition);
			const CirrovaAuthoring::FCirrovaAuthoringSnapshot Captured =
				CirrovaAuthoring::CaptureDefinitionSnapshot(TempDefinition);
			const uint64 CapturedHash = CirrovaAuthoring::ComputeSnapshotHash(Captured);
			Check(CapturedHash == ExpectedHash
				&& InputContractEquals(Captured.InputContract, ExpectedSnapshot.InputContract),
				TEXT("ApplySnapshotToDefinition 后 CaptureDefinitionSnapshot 哈希与输入契约一致"));
		}

		FString SnapshotJson;
		FString SerializeError;
		const bool bSerialized = CirrovaAuthoring::SerializeSnapshotToJson(ExpectedSnapshot, SnapshotJson, SerializeError);
		Check(bSerialized && !SnapshotJson.IsEmpty(), TEXT("规范快照 JSON 可序列化: ") + SerializeError);

		CirrovaAuthoring::FCirrovaAuthoringSnapshot RoundTripSnapshot;
		FString DeserializeError;
		const bool bDeserialized = bSerialized
			&& CirrovaAuthoring::DeserializeSnapshotFromJson(SnapshotJson, RoundTripSnapshot, DeserializeError);
		const uint64 RoundTripHash = bDeserialized ? CirrovaAuthoring::ComputeSnapshotHash(RoundTripSnapshot) : 0;
		Check(bDeserialized && RoundTripHash == ExpectedHash,
			FString::Printf(TEXT("规范快照 JSON 往返哈希一致: %llu == %llu %s"),
				static_cast<unsigned long long>(ExpectedHash),
				static_cast<unsigned long long>(RoundTripHash),
				*DeserializeError));
		Check(bDeserialized && InputContractEquals(RoundTripSnapshot.InputContract, ExpectedSnapshot.InputContract),
			TEXT("规范快照 JSON 往返输入契约一致"));

		if (bSerialized)
		{
			TSharedPtr<FJsonObject> JsonObject;
			const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(SnapshotJson);
			const bool bParsed = FJsonSerializer::Deserialize(Reader, JsonObject) && JsonObject.IsValid();
			Check(bParsed, TEXT("规范快照 JSON 可解析"));
			if (bParsed)
			{
				double VersionValue = 0.0;
				const TSharedPtr<FJsonValue> VersionJson = JsonObject->TryGetField(TEXT("snapshotVersion"));
				const bool bHasNumber = VersionJson.IsValid() && VersionJson->TryGetNumber(VersionValue);
				Check(bHasNumber && FMath::RoundToInt(VersionValue) == 4,
					FString::Printf(TEXT("规范快照 JSON 版本为 4（snapshotVersion=%.0f）"), VersionValue));
				JsonObject->SetNumberField(TEXT("snapshotVersion"), 3);
				FString MutatedJson;
				const TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&MutatedJson);
				if (FJsonSerializer::Serialize(JsonObject.ToSharedRef(), Writer))
				{
					CirrovaAuthoring::FCirrovaAuthoringSnapshot RejectedSnapshot;
					FString RejectError;
					Check(!CirrovaAuthoring::DeserializeSnapshotFromJson(MutatedJson, RejectedSnapshot, RejectError),
						TEXT("规范快照旧版本（3）被拒绝: ") + RejectError);
				}
				else
				{
					Check(false, TEXT("规范快照版本变异 JSON 可写出"));
				}
			}
		}
	}

	ReportLines.Add(TEXT("ManualPIE=节点库拖放/双击创建、细节参数与物理策略编辑、角色绑定、输入契约折叠/搜索、编译结果跳转与默认四轮图交互为纯编辑器 UI 动作，需手动验证。"));

	if (MountPoint.IsValid())
	{
		FPackageName::UnRegisterMountPoint(SelfTestMountRoot, ContentDirectory);
	}
	WriteReport();
	return FailureCount == 0 ? 0 : 1;
}
