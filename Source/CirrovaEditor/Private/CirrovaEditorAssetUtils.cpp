#include "CirrovaEditorAssetUtils.h"

#include "CirrovaVehicleDefinition.h"
#include "HAL/FileManager.h"
#include "Misc/PackageName.h"
#include "Misc/Paths.h"
#include "UObject/Package.h"
#include "UObject/SavePackage.h"

namespace CirrovaEditor
{
	bool SaveOpenedDefinitionExplicit(UCirrovaVehicleDefinition* Definition, FString& OutError)
	{
		OutError.Reset();
		if (!Definition)
		{
			OutError = TEXT("没有已打开的定义资产。");
			return false;
		}
		UPackage* Package = Definition->GetPackage();
		if (!Package || Package == GetTransientPackage()
			|| Package->HasAnyPackageFlags(PKG_CompiledIn)
			|| Package->HasAnyPackageFlags(PKG_IsSaving)
			|| Package->HasAnyPackageFlags(PKG_ReloadingForCooker)
			|| Package->GetName().StartsWith(TEXT("/Temp/")))
		{
			OutError = TEXT("定义资产尚未属于可保存的磁盘包；请使用显式另存为指定路径。");
			return false;
		}
		if (Package->GetName().StartsWith(TEXT("/Script/")))
		{
			OutError = TEXT("定义资产不能保存到脚本包 /Script/。");
			return false;
		}
		const FString FileName = FPackageName::LongPackageNameToFilename(
			Package->GetName(), FPackageName::GetAssetPackageExtension());
		if (FileName.IsEmpty())
		{
			OutError = TEXT("无法解析定义资产包文件名。");
			return false;
		}
		IFileManager::Get().MakeDirectory(*FPaths::GetPath(FileName), true);
		const bool bWasDirty = Package->IsDirty();
		Package->MarkPackageDirty();
		FSavePackageArgs SaveArgs;
		SaveArgs.TopLevelFlags = RF_Public | RF_Standalone;
		SaveArgs.SaveFlags = SAVE_NoError;
		if (!UPackage::SavePackage(Package, Definition, *FileName, SaveArgs))
		{
			Package->SetDirtyFlag(bWasDirty);
			OutError = TEXT("保存定义资产包失败：") + FileName;
			return false;
		}
		return true;
	}
}
