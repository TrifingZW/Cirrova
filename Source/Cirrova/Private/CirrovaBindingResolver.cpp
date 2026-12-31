#include "CirrovaBindingResolver.h"

namespace
{
	FCirrovaRoleDiagnostic MakeDiagnostic(
		const ECirrovaRoleDiagnosticSeverity Severity,
		const FName Code,
		const FName RoleName,
		const ECirrovaRoleType RoleType,
		const ECirrovaRoleProviderKind ProviderKind,
		const int64 StableId,
		FString Message
	)
	{
		FCirrovaRoleDiagnostic Diagnostic;
		Diagnostic.Severity = Severity;
		Diagnostic.Code = Code;
		Diagnostic.RoleName = RoleName;
		Diagnostic.RoleType = RoleType;
		Diagnostic.ProviderKind = ProviderKind;
		Diagnostic.StableId = StableId;
		Diagnostic.Message = MoveTemp(Message);
		return Diagnostic;
	}

	int32 FindUniqueDeclaration(
		const TArray<FCirrovaRoleDeclaration>& Declarations,
		const FName RoleName
	)
	{
		int32 Found = INDEX_NONE;
		for (int32 Index = 0; Index < Declarations.Num(); ++Index)
		{
			if (Declarations[Index].RoleName != RoleName) { continue; }
			if (Found != INDEX_NONE) { return INDEX_NONE; }
			Found = Index;
		}
		return Found;
	}

	int32 CountDeclarations(const TArray<FCirrovaRoleDeclaration>& Declarations, const FName RoleName)
	{
		int32 Count = 0;
		for (const FCirrovaRoleDeclaration& Declaration : Declarations)
		{
			Count += Declaration.RoleName == RoleName ? 1 : 0;
		}
		return Count;
	}

	int32 CountBindings(const TArray<FCirrovaRoleProviderBinding>& Bindings, const FName RoleName)
	{
		int32 Count = 0;
		for (const FCirrovaRoleProviderBinding& Binding : Bindings)
		{
			Count += Binding.RoleName == RoleName ? 1 : 0;
		}
		return Count;
	}

	bool IsValidWheelStableId(const int64 StableId)
	{
		return StableId >= 0 && StableId <= MAX_int32;
	}

	bool IsSupportedProviderKind(const ECirrovaRoleProviderKind Kind)
	{
		return Kind == ECirrovaRoleProviderKind::Wheel
			|| Kind == ECirrovaRoleProviderKind::Module;
	}

	bool IsValidModuleStableId(const int64 StableId)
	{
		return StableId > 0;
	}
}

uint64 FCirrovaRoleBindingResolver::ComputeWheelLayoutId(
	const TArray<int32>& StableIds,
	const TArray<int32>& ConfigIndices
)
{
	// FNV-1a 64 位；混入布局版本与有序 (StableId, ConfigIndex) 对，顺序敏感。
	uint64 Hash = 14695981039346656037ull;
	const auto Mix = [&Hash](const uint64 Value)
	{
		Hash ^= Value;
		Hash *= 1099511628211ull;
	};
	Mix(0x436972726F766152ull);
	Mix(static_cast<uint64>(StableIds.Num()));
	for (int32 Index = 0; Index < StableIds.Num(); ++Index)
	{
		Mix(static_cast<uint64>(static_cast<uint32>(StableIds[Index])));
		const int32 ConfigIndex = ConfigIndices.IsValidIndex(Index) ? ConfigIndices[Index] : INDEX_NONE;
		Mix(static_cast<uint64>(static_cast<uint32>(ConfigIndex)));
	}
	return Hash;
}

ECirrovaRoleQueryResult FCirrovaRoleBindingResolver::ResolveWheelRole(
	const TArray<FCirrovaRoleDeclaration>& Declarations,
	const TArray<FCirrovaRoleProviderBinding>& Bindings,
	const FName RoleName,
	const FCirrovaRoleLayoutContext& Layout,
	FCirrovaRoleHandle& OutHandle
)
{
	OutHandle = FCirrovaRoleHandle();
	if (RoleName.IsNone()) { return ECirrovaRoleQueryResult::RoleInvalid; }

	const int32 DeclarationCount = CountDeclarations(Declarations, RoleName);
	if (DeclarationCount == 0) { return ECirrovaRoleQueryResult::RoleNotDeclared; }
	if (DeclarationCount > 1) { return ECirrovaRoleQueryResult::RoleInvalid; }

	const int32 DeclarationIndex = FindUniqueDeclaration(Declarations, RoleName);
	if (DeclarationIndex == INDEX_NONE) { return ECirrovaRoleQueryResult::RoleInvalid; }
	const FCirrovaRoleDeclaration& Declaration = Declarations[DeclarationIndex];
	if (Declaration.Type != ECirrovaRoleType::Wheel) { return ECirrovaRoleQueryResult::RoleInvalid; }

	const int32 BindingCount = CountBindings(Bindings, RoleName);
	if (BindingCount == 0) { return ECirrovaRoleQueryResult::Unbound; }
	if (BindingCount > 1) { return ECirrovaRoleQueryResult::RoleInvalid; }

	const FCirrovaRoleProviderBinding* Binding = Bindings.FindByPredicate(
		[RoleName](const FCirrovaRoleProviderBinding& Candidate)
		{
			return Candidate.RoleName == RoleName;
		}
	);
	if (!Binding
		|| Binding->ProviderKind != ECirrovaRoleProviderKind::Wheel
		|| !CirrovaRoleContract::IsProviderKindAllowed(Declaration.Type, Binding->ProviderKind))
	{
		return ECirrovaRoleQueryResult::RoleInvalid;
	}
	if (!IsValidWheelStableId(Binding->StableId))
	{
		return ECirrovaRoleQueryResult::RoleInvalid;
	}

	if (!Layout.bPhysicsActive || !Layout.WheelStableIds)
	{
		return ECirrovaRoleQueryResult::Unavailable;
	}
	const int32 Slot = Layout.WheelStableIds->IndexOfByKey(static_cast<int32>(Binding->StableId));
	if (Slot == INDEX_NONE)
	{
		return ECirrovaRoleQueryResult::ProviderUnavailable;
	}

	OutHandle.RoleName = RoleName;
	OutHandle.RoleType = Declaration.Type;
	OutHandle.ProviderKind = Binding->ProviderKind;
	OutHandle.ProviderStableId = Binding->StableId;
	OutHandle.ComponentInstanceId = Layout.ComponentInstanceId;
	OutHandle.VehicleGeneration = Layout.VehicleGeneration;
	OutHandle.LayoutId = Layout.LayoutId;
	OutHandle.WheelSlot = Slot;
	return ECirrovaRoleQueryResult::HandleResolved;
}

ECirrovaRoleQueryResult FCirrovaRoleBindingResolver::ResolveRoleHandle(
	const TArray<FCirrovaRoleDeclaration>& Declarations,
	const TArray<FCirrovaRoleProviderBinding>& Bindings,
	const FName RoleName,
	const FCirrovaRoleLayoutContext& Layout,
	FCirrovaRoleHandle& OutHandle
)
{
	OutHandle = FCirrovaRoleHandle();
	if (RoleName.IsNone()) { return ECirrovaRoleQueryResult::RoleInvalid; }

	const int32 DeclarationCount = CountDeclarations(Declarations, RoleName);
	if (DeclarationCount == 0) { return ECirrovaRoleQueryResult::RoleNotDeclared; }
	if (DeclarationCount > 1) { return ECirrovaRoleQueryResult::RoleInvalid; }

	const int32 DeclarationIndex = FindUniqueDeclaration(Declarations, RoleName);
	if (DeclarationIndex == INDEX_NONE) { return ECirrovaRoleQueryResult::RoleInvalid; }
	const FCirrovaRoleDeclaration& Declaration = Declarations[DeclarationIndex];
	if (!CirrovaRoleContract::IsRoleTypeSupported(Declaration.Type))
	{
		return ECirrovaRoleQueryResult::RoleInvalid;
	}

	const int32 BindingCount = CountBindings(Bindings, RoleName);
	if (BindingCount == 0) { return ECirrovaRoleQueryResult::Unbound; }
	if (BindingCount > 1) { return ECirrovaRoleQueryResult::RoleInvalid; }

	const FCirrovaRoleProviderBinding* Binding = Bindings.FindByPredicate(
		[RoleName](const FCirrovaRoleProviderBinding& Candidate)
		{
			return Candidate.RoleName == RoleName;
		}
	);
	if (!Binding
		|| !IsSupportedProviderKind(Binding->ProviderKind)
		|| !CirrovaRoleContract::IsProviderKindAllowed(Declaration.Type, Binding->ProviderKind))
	{
		return ECirrovaRoleQueryResult::RoleInvalid;
	}

	switch (Binding->ProviderKind)
	{
	case ECirrovaRoleProviderKind::Wheel:
	{
		if (Declaration.Type != ECirrovaRoleType::Wheel) { return ECirrovaRoleQueryResult::RoleInvalid; }
		if (!IsValidWheelStableId(Binding->StableId)) { return ECirrovaRoleQueryResult::RoleInvalid; }
		if (!Layout.bPhysicsActive || !Layout.WheelStableIds)
		{
			return ECirrovaRoleQueryResult::Unavailable;
		}
		const int32 Slot = Layout.WheelStableIds->IndexOfByKey(static_cast<int32>(Binding->StableId));
		if (Slot == INDEX_NONE) { return ECirrovaRoleQueryResult::ProviderUnavailable; }

		OutHandle.RoleName = RoleName;
		OutHandle.RoleType = Declaration.Type;
		OutHandle.ProviderKind = Binding->ProviderKind;
		OutHandle.ProviderStableId = Binding->StableId;
		OutHandle.ComponentInstanceId = Layout.ComponentInstanceId;
		OutHandle.VehicleGeneration = Layout.VehicleGeneration;
		OutHandle.LayoutId = Layout.LayoutId;
		OutHandle.WheelSlot = Slot;
		return ECirrovaRoleQueryResult::HandleResolved;
	}
	case ECirrovaRoleProviderKind::Module:
	{
		if (!IsValidModuleStableId(Binding->StableId)) { return ECirrovaRoleQueryResult::RoleInvalid; }
		if (!Layout.ModuleStableIds) { return ECirrovaRoleQueryResult::Unavailable; }
		if (!Layout.ModuleStableIds->Contains(Binding->StableId))
		{
			return ECirrovaRoleQueryResult::ProviderUnavailable;
		}

		OutHandle.RoleName = RoleName;
		OutHandle.RoleType = Declaration.Type;
		OutHandle.ProviderKind = Binding->ProviderKind;
		OutHandle.ProviderStableId = Binding->StableId;
		OutHandle.ComponentInstanceId = Layout.ComponentInstanceId;
		OutHandle.VehicleGeneration = Layout.VehicleGeneration;
		OutHandle.LayoutId = Layout.LayoutId;
		OutHandle.WheelSlot = INDEX_NONE;
		return ECirrovaRoleQueryResult::HandleResolved;
	}
	default:
		return ECirrovaRoleQueryResult::RoleInvalid;
	}
}

ECirrovaRoleQueryResult FCirrovaRoleBindingResolver::ValidateRoleHandle(
	const TArray<FCirrovaRoleDeclaration>& Declarations,
	const TArray<FCirrovaRoleProviderBinding>& Bindings,
	const FCirrovaRoleHandle& Handle,
	const FCirrovaRoleLayoutContext& Layout,
	int32& OutSlot
)
{
	OutSlot = INDEX_NONE;
	if (!Handle.IsSet()) { return ECirrovaRoleQueryResult::InvalidHandle; }
	if (Handle.ProviderKind == ECirrovaRoleProviderKind::Wheel)
	{
		return ValidateWheelHandle(Declarations, Bindings, Handle, Layout, OutSlot);
	}
	if (Handle.ProviderKind != ECirrovaRoleProviderKind::Module)
	{
		return ECirrovaRoleQueryResult::StaleHandle;
	}
	if (Handle.ComponentInstanceId != Layout.ComponentInstanceId)
	{
		return ECirrovaRoleQueryResult::StaleHandle;
	}
	if (Handle.VehicleGeneration != Layout.VehicleGeneration
		|| Handle.LayoutId != Layout.LayoutId
		|| !Layout.ModuleStableIds)
	{
		return ECirrovaRoleQueryResult::StaleHandle;
	}

	const int32 DeclarationCount = CountDeclarations(Declarations, Handle.RoleName);
	if (DeclarationCount != 1) { return ECirrovaRoleQueryResult::StaleHandle; }
	const int32 DeclarationIndex = FindUniqueDeclaration(Declarations, Handle.RoleName);
	if (DeclarationIndex == INDEX_NONE) { return ECirrovaRoleQueryResult::StaleHandle; }
	const FCirrovaRoleDeclaration& Declaration = Declarations[DeclarationIndex];
	if (Declaration.Type != Handle.RoleType
		|| !CirrovaRoleContract::IsRoleTypeSupported(Declaration.Type)
		|| !CirrovaRoleContract::IsProviderKindAllowed(Declaration.Type, Handle.ProviderKind))
	{
		return ECirrovaRoleQueryResult::StaleHandle;
	}

	const int32 BindingCount = CountBindings(Bindings, Handle.RoleName);
	if (BindingCount != 1) { return ECirrovaRoleQueryResult::StaleHandle; }
	const FCirrovaRoleProviderBinding* Binding = Bindings.FindByPredicate(
		[&Handle](const FCirrovaRoleProviderBinding& Candidate)
		{
			return Candidate.RoleName == Handle.RoleName;
		}
	);
	if (!Binding
		|| Binding->ProviderKind != Handle.ProviderKind
		|| Binding->StableId != Handle.ProviderStableId
		|| !IsValidModuleStableId(Handle.ProviderStableId))
	{
		return ECirrovaRoleQueryResult::StaleHandle;
	}
	if (!Layout.ModuleStableIds->Contains(Handle.ProviderStableId))
	{
		return ECirrovaRoleQueryResult::StaleHandle;
	}

	OutSlot = INDEX_NONE;
	return ECirrovaRoleQueryResult::HandleResolved;
}

ECirrovaRoleQueryResult FCirrovaRoleBindingResolver::ValidateWheelHandle(
	const TArray<FCirrovaRoleDeclaration>& Declarations,
	const TArray<FCirrovaRoleProviderBinding>& Bindings,
	const FCirrovaRoleHandle& Handle,
	const FCirrovaRoleLayoutContext& Layout,
	int32& OutSlot
)
{
	OutSlot = INDEX_NONE;
	if (!Handle.IsSet()) { return ECirrovaRoleQueryResult::InvalidHandle; }
	if (Handle.RoleType != ECirrovaRoleType::Wheel
		|| Handle.ProviderKind != ECirrovaRoleProviderKind::Wheel)
	{
		return ECirrovaRoleQueryResult::StaleHandle;
	}
	if (Handle.ComponentInstanceId != Layout.ComponentInstanceId)
	{
		return ECirrovaRoleQueryResult::StaleHandle;
	}
	if (!Layout.bPhysicsActive || !Layout.WheelStableIds
		|| Handle.VehicleGeneration != Layout.VehicleGeneration
		|| Handle.LayoutId != Layout.LayoutId)
	{
		return ECirrovaRoleQueryResult::StaleHandle;
	}

	const int32 DeclarationCount = CountDeclarations(Declarations, Handle.RoleName);
	if (DeclarationCount != 1) { return ECirrovaRoleQueryResult::StaleHandle; }
	const int32 DeclarationIndex = FindUniqueDeclaration(Declarations, Handle.RoleName);
	if (DeclarationIndex == INDEX_NONE) { return ECirrovaRoleQueryResult::StaleHandle; }
	const FCirrovaRoleDeclaration& Declaration = Declarations[DeclarationIndex];
	if (Declaration.Type != Handle.RoleType) { return ECirrovaRoleQueryResult::StaleHandle; }

	const int32 BindingCount = CountBindings(Bindings, Handle.RoleName);
	if (BindingCount != 1) { return ECirrovaRoleQueryResult::StaleHandle; }
	const FCirrovaRoleProviderBinding* Binding = Bindings.FindByPredicate(
		[&Handle](const FCirrovaRoleProviderBinding& Candidate)
		{
			return Candidate.RoleName == Handle.RoleName;
		}
	);
	if (!Binding
		|| Binding->ProviderKind != Handle.ProviderKind
		|| Binding->StableId != Handle.ProviderStableId)
	{
		return ECirrovaRoleQueryResult::StaleHandle;
	}

	const int32 Slot = Layout.WheelStableIds->IndexOfByKey(static_cast<int32>(Handle.ProviderStableId));
	if (Slot == INDEX_NONE || Slot != Handle.WheelSlot)
	{
		return ECirrovaRoleQueryResult::StaleHandle;
	}
	OutSlot = Slot;
	return ECirrovaRoleQueryResult::HandleResolved;
}

void FCirrovaRoleBindingResolver::CollectDiagnostics(
	const TArray<FCirrovaRoleDeclaration>& Declarations,
	const TArray<FCirrovaRoleProviderBinding>& Bindings,
	const FCirrovaRoleLayoutContext& Layout,
	TArray<FCirrovaRoleDiagnostic>& OutDiagnostics
)
{
	TSet<FName> DeclaredNames;
	TMap<FName, ECirrovaRoleType> DeclaredTypes;
	TSet<FName> SeenDeclarationNames;
	for (const FCirrovaRoleDeclaration& Declaration : Declarations)
	{
		if (Declaration.RoleName.IsNone())
		{
			OutDiagnostics.Add(MakeDiagnostic(
				ECirrovaRoleDiagnosticSeverity::Error,
				InvalidNameCode(),
				Declaration.RoleName,
				Declaration.Type,
				ECirrovaRoleProviderKind::Wheel,
				-1,
				TEXT("角色声明的角色名为空。")
			));
			continue;
		}
		if (SeenDeclarationNames.Contains(Declaration.RoleName))
		{
			OutDiagnostics.Add(MakeDiagnostic(
				ECirrovaRoleDiagnosticSeverity::Error,
				DuplicateDeclarationCode(),
				Declaration.RoleName,
				Declaration.Type,
				ECirrovaRoleProviderKind::Wheel,
				-1,
				FString::Printf(TEXT("角色 %s 存在重复声明，无法唯一解析。"), *Declaration.RoleName.ToString())
			));
			continue;
		}
		SeenDeclarationNames.Add(Declaration.RoleName);
		DeclaredNames.Add(Declaration.RoleName);
		DeclaredTypes.Add(Declaration.RoleName, Declaration.Type);
		if (!CirrovaRoleContract::IsRoleTypeSupported(Declaration.Type))
		{
			OutDiagnostics.Add(MakeDiagnostic(
				ECirrovaRoleDiagnosticSeverity::Error,
				UnsupportedProviderCode(),
				Declaration.RoleName,
				Declaration.Type,
				ECirrovaRoleProviderKind::Wheel,
				-1,
				FString::Printf(TEXT("角色 %s 的类型不受支持。"), *Declaration.RoleName.ToString())
			));
		}
	}

	TMap<FName, int32> BindingCounts;
	for (const FCirrovaRoleProviderBinding& Binding : Bindings)
	{
		if (Binding.RoleName.IsNone())
		{
			OutDiagnostics.Add(MakeDiagnostic(
				ECirrovaRoleDiagnosticSeverity::Error,
				InvalidNameCode(),
				Binding.RoleName,
				ECirrovaRoleType::Wheel,
				Binding.ProviderKind,
				Binding.StableId,
				TEXT("角色提供者映射的角色名为空。")
			));
			continue;
		}

		const ECirrovaRoleType* DeclaredType = DeclaredTypes.Find(Binding.RoleName);
		const ECirrovaRoleType DiagnosticRoleType = DeclaredType
			? *DeclaredType
			: ECirrovaRoleType::Wheel;

		int32& Count = BindingCounts.FindOrAdd(Binding.RoleName);
		++Count;
		if (Count > 1)
		{
			OutDiagnostics.Add(MakeDiagnostic(
				ECirrovaRoleDiagnosticSeverity::Error,
				DuplicateBindingCode(),
				Binding.RoleName,
				DiagnosticRoleType,
				Binding.ProviderKind,
				Binding.StableId,
				FString::Printf(TEXT("角色 %s 存在多个提供者映射，无法唯一解析。"), *Binding.RoleName.ToString())
			));
			continue;
		}

		if (!DeclaredNames.Contains(Binding.RoleName))
		{
			OutDiagnostics.Add(MakeDiagnostic(
				ECirrovaRoleDiagnosticSeverity::Error,
				BindingWithoutDeclarationCode(),
				Binding.RoleName,
				DiagnosticRoleType,
				Binding.ProviderKind,
				Binding.StableId,
				FString::Printf(TEXT("角色 %s 的提供者映射没有对应声明。"), *Binding.RoleName.ToString())
			));
			continue;
		}

		const bool bDeclaredTypeSupported = DeclaredType
			&& CirrovaRoleContract::IsRoleTypeSupported(*DeclaredType);
		const bool bProviderKindAllowed = bDeclaredTypeSupported
			? CirrovaRoleContract::IsProviderKindAllowed(*DeclaredType, Binding.ProviderKind)
			: IsSupportedProviderKind(Binding.ProviderKind);
		if (!bProviderKindAllowed)
		{
			const FString Message = bDeclaredTypeSupported
				? FString::Printf(
					TEXT("角色 %s 的提供者种类 %s 不被角色类型 %s 允许。"),
					*Binding.RoleName.ToString(),
					*CirrovaRoleContract::GetProviderKindName(Binding.ProviderKind).ToString(),
					*CirrovaRoleContract::GetRoleTypeName(*DeclaredType).ToString()
				)
				: FString::Printf(
					TEXT("角色 %s 的提供者种类不受支持。"),
					*Binding.RoleName.ToString()
				);
			OutDiagnostics.Add(MakeDiagnostic(
				ECirrovaRoleDiagnosticSeverity::Error,
				UnsupportedProviderCode(),
				Binding.RoleName,
				DiagnosticRoleType,
				Binding.ProviderKind,
				Binding.StableId,
				Message
			));
			continue;
		}

		if (Binding.ProviderKind == ECirrovaRoleProviderKind::Wheel)
		{
			if (!IsValidWheelStableId(Binding.StableId))
			{
				OutDiagnostics.Add(MakeDiagnostic(
					ECirrovaRoleDiagnosticSeverity::Error,
					InvalidStableIdCode(),
					Binding.RoleName,
					DiagnosticRoleType,
					Binding.ProviderKind,
					Binding.StableId,
					FString::Printf(
						TEXT("角色 %s 的车轮稳定标识 %lld 超出有效范围。"),
						*Binding.RoleName.ToString(),
						Binding.StableId
					)
				));
				continue;
			}

			if (Layout.bPhysicsActive && Layout.WheelStableIds
				&& Layout.WheelStableIds->IndexOfByKey(static_cast<int32>(Binding.StableId)) == INDEX_NONE)
			{
				OutDiagnostics.Add(MakeDiagnostic(
					ECirrovaRoleDiagnosticSeverity::Error,
					ProviderUnavailableCode(),
					Binding.RoleName,
					DiagnosticRoleType,
					Binding.ProviderKind,
					Binding.StableId,
					FString::Printf(
						TEXT("角色 %s 映射的车轮稳定标识 %lld 不在当前活动轮布局中。"),
						*Binding.RoleName.ToString(),
						Binding.StableId
					)
				));
			}
			continue;
		}

		if (Binding.ProviderKind == ECirrovaRoleProviderKind::Module)
		{
			if (!IsValidModuleStableId(Binding.StableId))
			{
				OutDiagnostics.Add(MakeDiagnostic(
					ECirrovaRoleDiagnosticSeverity::Error,
					InvalidStableIdCode(),
					Binding.RoleName,
					DiagnosticRoleType,
					Binding.ProviderKind,
					Binding.StableId,
					FString::Printf(
						TEXT("角色 %s 的模块稳定标识 %lld 必须为正整数。"),
						*Binding.RoleName.ToString(),
						Binding.StableId
					)
				));
				continue;
			}

			if (Layout.ModuleStableIds && !Layout.ModuleStableIds->Contains(Binding.StableId))
			{
				OutDiagnostics.Add(MakeDiagnostic(
					ECirrovaRoleDiagnosticSeverity::Error,
					ProviderUnavailableCode(),
					Binding.RoleName,
					DiagnosticRoleType,
					Binding.ProviderKind,
					Binding.StableId,
					FString::Printf(
						TEXT("角色 %s 映射的模块稳定标识 %lld 不在当前活动模块布局中。"),
						*Binding.RoleName.ToString(),
						Binding.StableId
					)
				));
			}
		}
	}

	for (const FName RoleName : DeclaredNames)
	{
		if (!BindingCounts.Contains(RoleName))
		{
			const ECirrovaRoleType* DeclaredType = DeclaredTypes.Find(RoleName);
			OutDiagnostics.Add(MakeDiagnostic(
				ECirrovaRoleDiagnosticSeverity::Error,
				UnboundRoleCode(),
				RoleName,
				DeclaredType ? *DeclaredType : ECirrovaRoleType::Wheel,
				ECirrovaRoleProviderKind::Wheel,
				-1,
				FString::Printf(TEXT("角色 %s 已声明但没有提供者映射。"), *RoleName.ToString())
			));
		}
	}
}

FName FCirrovaRoleBindingResolver::DuplicateDeclarationCode() { return TEXT("Role.DuplicateDeclaration"); }
FName FCirrovaRoleBindingResolver::DuplicateBindingCode() { return TEXT("Role.DuplicateBinding"); }
FName FCirrovaRoleBindingResolver::BindingWithoutDeclarationCode() { return TEXT("Role.BindingWithoutDeclaration"); }
FName FCirrovaRoleBindingResolver::UnboundRoleCode() { return TEXT("Role.Unbound"); }
FName FCirrovaRoleBindingResolver::InvalidNameCode() { return TEXT("Role.InvalidName"); }
FName FCirrovaRoleBindingResolver::InvalidStableIdCode() { return TEXT("Role.InvalidStableId"); }
FName FCirrovaRoleBindingResolver::UnsupportedProviderCode() { return TEXT("Role.UnsupportedProvider"); }
FName FCirrovaRoleBindingResolver::ProviderUnavailableCode() { return TEXT("Role.ProviderUnavailable"); }
