#include "CirrovaModuleClassCatalog.h"

#include "AssetRegistry/AssetData.h"
#include "AssetRegistry/AssetRegistryModule.h"
#include "AssetRegistry/IAssetRegistry.h"
#include "CirrovaLog.h"
#include "Engine/Blueprint.h"
#include "Modules/ModuleManager.h"
#include "UObject/Class.h"
#include "UObject/UObjectIterator.h"

namespace
{
	bool IsCandidateModuleClass(UClass* Class)
	{
		if (!Class || !Class->IsChildOf(UCirrovaModule::StaticClass()))
		{
			return false;
		}
		return !Class->HasAnyClassFlags(CLASS_Abstract | CLASS_Deprecated | CLASS_NewerVersionExists | CLASS_Transient);
	}

	void AddCandidate(TArray<UClass*>& Candidates, TSet<UClass*>& Seen, UClass* Class)
	{
		if (!IsCandidateModuleClass(Class) || Seen.Contains(Class))
		{
			return;
		}
		Seen.Add(Class);
		Candidates.Add(Class);
	}
}

FCirrovaModuleClassCatalog& FCirrovaModuleClassCatalog::Get()
{
	static FCirrovaModuleClassCatalog* Catalog = new FCirrovaModuleClassCatalog();
	return *Catalog;
}

void FCirrovaModuleClassCatalog::EnsureRefreshed() const
{
	if (!bRefreshed)
	{
		const_cast<FCirrovaModuleClassCatalog*>(this)->Refresh();
	}
}

void FCirrovaModuleClassCatalog::Refresh()
{
	TArray<UClass*> NativeCandidates;
	TArray<UClass*> BlueprintCandidates;
	TSet<UClass*> Seen;
	for (TObjectIterator<UClass> It; It; ++It)
	{
		UClass* Class = *It;
		if (!IsCandidateModuleClass(Class))
		{
			continue;
		}
		if (Class->HasAnyClassFlags(CLASS_Native))
		{
			AddCandidate(NativeCandidates, Seen, Class);
		}
		else
		{
			AddCandidate(BlueprintCandidates, Seen, Class);
		}
	}

	FModuleManager& ModuleManager = FModuleManager::Get();
	FAssetRegistryModule* AssetRegistryModule = ModuleManager.GetModulePtr<FAssetRegistryModule>(TEXT("AssetRegistry"));
	if (!AssetRegistryModule)
	{
		AssetRegistryModule = ModuleManager.LoadModulePtr<FAssetRegistryModule>(TEXT("AssetRegistry"));
	}
	if (AssetRegistryModule)
	{
		IAssetRegistry& AssetRegistry = AssetRegistryModule->Get();
		TArray<FAssetData> BlueprintAssets;
		AssetRegistry.GetAssetsByClass(UBlueprint::StaticClass()->GetClassPathName(), BlueprintAssets, true);
		BlueprintAssets.Sort([](const FAssetData& Left, const FAssetData& Right)
		{
			return Left.GetObjectPathString() < Right.GetObjectPathString();
		});
		for (const FAssetData& AssetData : BlueprintAssets)
		{
			UBlueprint* Blueprint = Cast<UBlueprint>(AssetData.GetAsset());
			if (Blueprint && Blueprint->GeneratedClass)
			{
				AddCandidate(BlueprintCandidates, Seen, Blueprint->GeneratedClass);
			}
		}
	}

	const auto SortByPath = [](const UClass& Left, const UClass& Right)
	{
		return Left.GetPathName() < Right.GetPathName();
	};
	NativeCandidates.Sort(SortByPath);
	BlueprintCandidates.Sort(SortByPath);

	TArray<TStrongObjectPtr<UClass>> NextOwned;
	TMap<FName, UClass*> NextByTypeId;
	TMap<UClass*, FName> NextTypeIds;
	TArray<UClass*> NextClasses;

	const auto RegisterClass = [&](UClass* Class)
	{
		UCirrovaModule* ClassDefault = Class ? Class->GetDefaultObject<UCirrovaModule>() : nullptr;
		if (!ClassDefault)
		{
			return;
		}
		ClassDefault->GetPhysics();
		if (ClassDefault->TypeId.IsNone())
		{
			UE_LOG(LogCirrova, Warning, TEXT("模块类 %s 缺少 TypeId，已跳过。"), *Class->GetPathName());
			return;
		}
		if (UClass** Existing = NextByTypeId.Find(ClassDefault->TypeId))
		{
			UE_LOG(
				LogCirrova,
				Warning,
				TEXT("模块 TypeId %s 重复，保留 %s，跳过 %s。"),
				*ClassDefault->TypeId.ToString(),
				*(*Existing)->GetPathName(),
				*Class->GetPathName());
			return;
		}
		NextOwned.Add(TStrongObjectPtr<UClass>(Class));
		NextByTypeId.Add(ClassDefault->TypeId, Class);
		NextTypeIds.Add(Class, ClassDefault->TypeId);
		NextClasses.Add(Class);
	};

	for (UClass* Class : NativeCandidates)
	{
		RegisterClass(Class);
	}
	for (UClass* Class : BlueprintCandidates)
	{
		RegisterClass(Class);
	}

	NextClasses.Sort([&NextTypeIds](const UClass& LeftRef, const UClass& RightRef)
	{
		const UClass* Left = &LeftRef;
		const UClass* Right = &RightRef;
		const UCirrovaModule* LeftDefault = Left->GetDefaultObject<UCirrovaModule>();
		const UCirrovaModule* RightDefault = Right->GetDefaultObject<UCirrovaModule>();
		const FString LeftCategory = LeftDefault ? LeftDefault->Category.ToString() : FString();
		const FString RightCategory = RightDefault ? RightDefault->Category.ToString() : FString();
		if (LeftCategory != RightCategory)
		{
			return LeftCategory < RightCategory;
		}
		const FString LeftDisplay = LeftDefault ? LeftDefault->DisplayName.ToString() : FString();
		const FString RightDisplay = RightDefault ? RightDefault->DisplayName.ToString() : FString();
		if (LeftDisplay != RightDisplay)
		{
			return LeftDisplay < RightDisplay;
		}
		const FString LeftType = NextTypeIds.FindRef(Left).ToString();
		const FString RightType = NextTypeIds.FindRef(Right).ToString();
		if (LeftType != RightType)
		{
			return LeftType < RightType;
		}
		return Left->GetPathName() < Right->GetPathName();
	});

	OwnedClasses = MoveTemp(NextOwned);
	ClassesByTypeId = MoveTemp(NextByTypeId);
	TypeIdByClass = MoveTemp(NextTypeIds);
	ModuleClasses = MoveTemp(NextClasses);
	bRefreshed = true;
}

const TArray<UClass*>& FCirrovaModuleClassCatalog::GetModuleClasses() const
{
	EnsureRefreshed();
	return ModuleClasses;
}

UClass* FCirrovaModuleClassCatalog::FindClassByTypeId(const FName TypeId) const
{
	EnsureRefreshed();
	UClass* const* Found = ClassesByTypeId.Find(TypeId);
	return Found ? *Found : nullptr;
}

const UCirrovaModule* FCirrovaModuleClassCatalog::GetDefaultForClass(UClass* Class) const
{
	EnsureRefreshed();
	if (!Class || !Class->IsChildOf(UCirrovaModule::StaticClass()))
	{
		return nullptr;
	}
	return Class->GetDefaultObject<UCirrovaModule>();
}

FName FCirrovaModuleClassCatalog::GetTypeIdForClass(UClass* Class) const
{
	EnsureRefreshed();
	if (!Class)
	{
		return NAME_None;
	}
	if (const FName* Found = TypeIdByClass.Find(Class))
	{
		return *Found;
	}
	const UCirrovaModule* ClassDefault = Class->IsChildOf(UCirrovaModule::StaticClass())
		? Class->GetDefaultObject<UCirrovaModule>()
		: nullptr;
	return ClassDefault ? ClassDefault->TypeId : NAME_None;
}
