#pragma once

#include "CoreMinimal.h"
#include "CirrovaModule.h"
#include "UObject/Class.h"
#include "UObject/StrongObjectPtr.h"

/** 模块类目录：扫描原生与蓝图模块类，按 TypeId 建立唯一映射。 */
class CIRROVA_API FCirrovaModuleClassCatalog final
{
public:
	static FCirrovaModuleClassCatalog& Get();

	/** 重新扫描模块类；重复 TypeId 保留先序类并记录日志。 */
	void Refresh();

	const TArray<UClass*>& GetModuleClasses() const;
	UClass* FindClassByTypeId(FName TypeId) const;
	const UCirrovaModule* GetDefaultForClass(UClass* Class) const;
	FName GetTypeIdForClass(UClass* Class) const;

private:
	FCirrovaModuleClassCatalog() = default;
	void EnsureRefreshed() const;

	mutable bool bRefreshed = false;
	mutable TArray<TStrongObjectPtr<UClass>> OwnedClasses;
	mutable TArray<UClass*> ModuleClasses;
	mutable TMap<FName, UClass*> ClassesByTypeId;
	mutable TMap<UClass*, FName> TypeIdByClass;
};
