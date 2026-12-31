#include "CirrovaModuleLibrary.h"

#include "AssetRegistry/AssetRegistryModule.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaModuleDefinitionAssetUtils.h"
#include "CirrovaModuleDefinitionFactory.h"
#include "Misc/PackageName.h"
#include "Modules/ModuleManager.h"
#include "UObject/Package.h"
#include "UObject/UObjectGlobals.h"

namespace CirrovaEditor
{
	namespace
	{
		FString DescribeModuleCategory(const ECirrovaModuleCategory Category)
		{
			switch (Category)
			{
			case ECirrovaModuleCategory::Powertrain: return TEXT("动力");
			case ECirrovaModuleCategory::Chassis: return TEXT("车体");
			case ECirrovaModuleCategory::Drivetrain: return TEXT("传动");
			case ECirrovaModuleCategory::RunningGear: return TEXT("行走");
			case ECirrovaModuleCategory::Aerodynamics: return TEXT("空气动力");
			case ECirrovaModuleCategory::GameplayDevice: return TEXT("玩法装置");
			case ECirrovaModuleCategory::Sensor: return TEXT("仪表与观测");
			case ECirrovaModuleCategory::Other: return TEXT("其他");
			default: return TEXT("其他");
			}
		}

		FString NormalizePackagePath(const FString& PackagePath)
		{
			FString Normalized = PackagePath.TrimStartAndEnd();
			while (Normalized.EndsWith(TEXT("/")))
			{
				Normalized.LeftChopInline(1);
			}
			return Normalized;
		}

		bool IsPackagePathProtected(const FString& PackageName)
		{
			return PackageName.StartsWith(TEXT("/Script/"), ESearchCase::IgnoreCase)
				|| PackageName.StartsWith(TEXT("/Engine/"), ESearchCase::IgnoreCase)
				|| PackageName.StartsWith(TEXT("/Temp/"), ESearchCase::IgnoreCase);
		}

		bool DoesPackageOrObjectExist(const FString& PackageName, const FString& AssetName)
		{
			if (FindPackage(nullptr, *PackageName) != nullptr)
			{
				return true;
			}
			const FString ObjectPath = PackageName + TEXT(".") + AssetName;
			if (FindObject<UObject>(nullptr, *ObjectPath) != nullptr)
			{
				return true;
			}
			if (FPackageName::IsValidLongPackageName(PackageName) && FPackageName::DoesPackageExist(PackageName))
			{
				return true;
			}
			return false;
		}

		/** 模板填充会改写的字段快照，用于失败时完整回滚。 */
		struct FCirrovaModuleDefinitionTemplateBackup
		{
			FName TypeId;
			FText DisplayName;
			FText Description;
			ECirrovaModuleCategory Category = ECirrovaModuleCategory::Other;
			ECirrovaModuleExecutionClass ExecutionClass = ECirrovaModuleExecutionClass::Effector;
			uint64 GraphTypeId = 0;
			TArray<FCirrovaModulePortDefinition> Ports;
			TArray<FCirrovaModuleModeDefinition> Modes;
			FName ExecutorId;
			TArray<FCirrovaModuleOutputDeclaration> Outputs;
			TArray<FCirrovaDefinitionParameterSchema> Parameters;
			TArray<FCirrovaModuleRoleSlotDefinition> RoleSlots;
			TArray<FCirrovaModuleBehaviorDefault> DefaultBehaviors;
			TArray<FCirrovaPresentationRule> DefaultPresentationRules;
			FCirrovaModuleTopologyBinding TopologyBinding;

			explicit FCirrovaModuleDefinitionTemplateBackup(const UCirrovaModuleDefinition& Source)
				: TypeId(Source.TypeId)
				, DisplayName(Source.DisplayName)
				, Description(Source.Description)
				, Category(Source.Category)
				, ExecutionClass(Source.ExecutionClass)
				, GraphTypeId(Source.GraphTypeId)
				, Ports(Source.Ports)
				, Modes(Source.Modes)
				, ExecutorId(Source.ExecutorId)
				, Outputs(Source.Outputs)
				, Parameters(Source.Parameters)
				, RoleSlots(Source.RoleSlots)
				, DefaultBehaviors(Source.DefaultBehaviors)
				, DefaultPresentationRules(Source.DefaultPresentationRules)
				, TopologyBinding(Source.TopologyBinding)
			{
			}

			void Restore(UCirrovaModuleDefinition& Target) const
			{
				Target.TypeId = TypeId;
				Target.DisplayName = DisplayName;
				Target.Description = Description;
				Target.Category = Category;
				Target.ExecutionClass = ExecutionClass;
				Target.GraphTypeId = GraphTypeId;
				Target.Ports = Ports;
				Target.Modes = Modes;
				Target.ExecutorId = ExecutorId;
				Target.Outputs = Outputs;
				Target.Parameters = Parameters;
				Target.RoleSlots = RoleSlots;
				Target.DefaultBehaviors = DefaultBehaviors;
				Target.DefaultPresentationRules = DefaultPresentationRules;
				Target.TopologyBinding = TopologyBinding;
			}
		};
	}

	TArray<FCirrovaModuleLibraryEntry> BuildModuleLibraryEntries()
	{
		TArray<FCirrovaResolvedModuleDefinition> ResolvedLibrary;
		FCirrovaModuleCatalog::Get().GetEffectiveLibrary(ResolvedLibrary);

		TArray<FCirrovaModuleLibraryEntry> Entries;
		Entries.Reserve(ResolvedLibrary.Num());
		for (const FCirrovaResolvedModuleDefinition& Resolved : ResolvedLibrary)
		{
			FCirrovaModuleLibraryEntry Entry;
			Entry.TypeId = Resolved.TypeId;
			Entry.DisplayName = Resolved.DisplayName.IsEmpty()
				? Resolved.TypeId.ToString()
				: Resolved.DisplayName.ToString();
			Entry.CategoryText = DescribeModuleCategory(Resolved.Category);
			Entry.DescriptionText = Resolved.Description.ToString();
			Entry.SourcePath = Resolved.SourcePath;
			Entry.bIsBuiltIn = Resolved.bIsBuiltIn;
			Entry.bHasPhysicsExecutor = Resolved.bHasPhysicsExecutor;
			Entry.bHasDefaultBehaviors = !Resolved.Behaviors.IsEmpty();
			Entry.bHasPresentationRules = !Resolved.PresentationRules.IsEmpty();
			Entry.BehaviorCount = Resolved.Behaviors.Num();
			Entry.PresentationRuleCount = Resolved.PresentationRules.Num();
			Entry.bHasPresentationHandler = !Resolved.PresentationHandlerClass.IsNull();
			Entry.SearchText = FString::Printf(
				TEXT("%s %s %s %s"),
				*Entry.DisplayName,
				*Entry.TypeId.ToString(),
				*Entry.CategoryText,
				*Entry.DescriptionText);
			Entries.Add(MoveTemp(Entry));
		}
		return Entries;
	}

	TArray<FCirrovaModuleLibraryEntry> FilterModuleLibraryEntries(
		const TArray<FCirrovaModuleLibraryEntry>& Entries,
		const FString& SearchText
	)
	{
		const FString Trimmed = SearchText.TrimStartAndEnd();
		if (Trimmed.IsEmpty())
		{
			return Entries;
		}
		TArray<FCirrovaModuleLibraryEntry> Filtered;
		Filtered.Reserve(Entries.Num());
		for (const FCirrovaModuleLibraryEntry& Entry : Entries)
		{
			if (Entry.SearchText.Contains(Trimmed, ESearchCase::IgnoreCase))
			{
				Filtered.Add(Entry);
			}
		}
		return Filtered;
	}

	FString SuggestUniqueModuleDefinitionAssetName(const FString& PackagePath, const FString& BaseName)
	{
		FString Clean;
		const FString TrimmedBase = BaseName.TrimStartAndEnd();
		for (const TCHAR Ch : TrimmedBase)
		{
			if (FChar::IsAlnum(Ch) || Ch == TEXT('_'))
			{
				Clean.AppendChar(Ch);
			}
			else if (!FChar::IsWhitespace(Ch))
			{
				Clean.AppendChar(TEXT('_'));
			}
		}
		if (Clean.IsEmpty() || Clean.Equals(TEXT("None"), ESearchCase::IgnoreCase))
		{
			Clean = TEXT("NewModuleDefinition");
		}
		const FString NormalizedPath = NormalizePackagePath(PackagePath);
		for (int32 Index = 0; Index < 10000; ++Index)
		{
			const FString Candidate = Index == 0
				? Clean
				: FString::Printf(TEXT("%s%d"), *Clean, Index + 1);
			const FString PackageName = NormalizedPath.IsEmpty() ? FString() : NormalizedPath / Candidate;
			if (PackageName.IsEmpty()
				|| !FPackageName::IsValidLongPackageName(PackageName)
				|| !DoesPackageOrObjectExist(PackageName, Candidate))
			{
				return Candidate;
			}
		}
		return Clean;
	}

	bool ResolveModuleDefinitionTemplate(
		const FName TemplateTypeId,
		FCirrovaResolvedModuleDefinition& OutTemplate,
		FString& OutError
	)
	{
		OutTemplate = FCirrovaResolvedModuleDefinition();
		OutError.Reset();
		if (TemplateTypeId.IsNone())
		{
			OutError = TEXT("未选择内置模块定义模板。");
			return false;
		}

		FCirrovaResolvedModuleDefinition BuiltInTemplate;
		if (!FindBuiltInModuleTemplate(TemplateTypeId, BuiltInTemplate))
		{
			OutError = FString::Printf(TEXT("未找到内置模块定义模板：%s。"), *TemplateTypeId.ToString());
			return false;
		}

		UCirrovaModuleDefinition* Probe = NewObject<UCirrovaModuleDefinition>(
			GetTransientPackage(), NAME_None, RF_Transient);
		FString ProbeError;
		if (!Probe || !ApplyBuiltInModuleTemplate(*Probe, BuiltInTemplate, ProbeError))
		{
			OutError = ProbeError.IsEmpty()
				? FString(TEXT("内置模块定义模板无效。"))
				: ProbeError;
			return false;
		}

		OutTemplate = MoveTemp(BuiltInTemplate);
		return true;
	}

	bool ApplyModuleDefinitionTemplate(
		UCirrovaModuleDefinition& Asset,
		const FCirrovaResolvedModuleDefinition& Template,
		FString& OutError
	)
	{
		OutError.Reset();
		if (Template.TypeId.IsNone())
		{
			OutError = TEXT("内置模块定义模板无效。");
			return false;
		}

		const FCirrovaModuleDefinitionTemplateBackup Backup(Asset);
		if (!ApplyBuiltInModuleTemplate(Asset, Template, OutError))
		{
			Backup.Restore(Asset);
			if (OutError.IsEmpty())
			{
				OutError = TEXT("应用内置模块定义模板失败。");
			}
			return false;
		}
		return true;
	}

	bool CreateModuleDefinitionAsset(
		const FString& PackagePath,
		const FString& AssetName,
		const FName TemplateTypeId,
		UCirrovaModuleDefinition*& OutAsset,
		FString& OutError
	)
	{
		OutAsset = nullptr;
		OutError.Reset();

		if (PackagePath.IsEmpty() || !PackagePath.StartsWith(TEXT("/")))
		{
			OutError = TEXT("模块定义资产包路径必须以 / 开头（例如 /Game/Cirrova/Modules）。");
			return false;
		}
		const FString NormalizedPath = NormalizePackagePath(PackagePath);
		const FString TrimmedName = AssetName.TrimStartAndEnd();
		if (TrimmedName.IsEmpty() || TrimmedName.Equals(TEXT("None"), ESearchCase::IgnoreCase))
		{
			OutError = TEXT("模块定义资产名称不能为空。");
			return false;
		}
		if (TrimmedName.Contains(TEXT("/")) || TrimmedName.Contains(TEXT("\\"))
			|| TrimmedName.Contains(TEXT(".")) || TrimmedName.Contains(TEXT(" "))
			|| TrimmedName.Contains(TEXT(":")))
		{
			OutError = TEXT("模块定义资产名称无效：不能包含路径分隔符、点、冒号或空白。");
			return false;
		}
		const FString PackageName = NormalizedPath / TrimmedName;
		if (!FPackageName::IsValidLongPackageName(PackageName) || IsPackagePathProtected(PackageName))
		{
			OutError = TEXT("模块定义资产包路径无效或受保护：") + PackageName;
			return false;
		}
		if (DoesPackageOrObjectExist(PackageName, TrimmedName))
		{
			OutError = TEXT("目标模块定义资产已存在，拒绝覆盖：") + PackageName;
			return false;
		}

		FCirrovaResolvedModuleDefinition BuiltInTemplate;
		const bool bUseTemplate = !TemplateTypeId.IsNone();
		if (bUseTemplate && !ResolveModuleDefinitionTemplate(TemplateTypeId, BuiltInTemplate, OutError))
		{
			return false;
		}

		UPackage* Package = CreatePackage(*PackageName);
		if (!Package)
		{
			OutError = TEXT("无法创建模块定义资产包：") + PackageName;
			return false;
		}
		UCirrovaModuleDefinitionFactory* Factory = NewObject<UCirrovaModuleDefinitionFactory>(GetTransientPackage());
		if (!Factory)
		{
			OutError = TEXT("无法创建模块定义工厂。");
			return false;
		}
		UCirrovaModuleDefinition* Asset = Cast<UCirrovaModuleDefinition>(Factory->FactoryCreateNew(
			UCirrovaModuleDefinition::StaticClass(),
			Package,
			FName(*TrimmedName),
			RF_Public | RF_Standalone,
			nullptr,
			nullptr));
		if (!Asset)
		{
			OutError = TEXT("创建模块定义资产失败：") + PackageName;
			return false;
		}
		if (bUseTemplate)
		{
			FString ApplyError;
			if (!ApplyModuleDefinitionTemplate(*Asset, BuiltInTemplate, ApplyError))
			{
				OutError = ApplyError.IsEmpty()
					? FString(TEXT("应用内置模块定义模板失败。"))
					: ApplyError;
				Asset->ClearFlags(RF_Public | RF_Standalone);
				Asset->MarkAsGarbage();
				Package->MarkAsGarbage();
				return false;
			}
		}
		Package->MarkPackageDirty();
		if (FModuleManager::Get().IsModuleLoaded(FName(TEXT("AssetRegistry"))))
		{
			FAssetRegistryModule::AssetCreated(Asset);
		}
		OutAsset = Asset;
		return true;
	}
}
