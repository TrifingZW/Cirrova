#include "CirrovaAssetSettingsAnalysis.h"

#include "CirrovaGameplayBehavior.h"
#include "CirrovaModuleCatalog.h"
#include "CirrovaModuleDefinition.h"
#include "CirrovaPresentationHandler.h"
#include "UObject/Class.h"
#include "UObject/UObjectGlobals.h"

namespace CirrovaEditor
{
	namespace
	{
		const FName InputContractInvalidEntryCode(TEXT("InputContract.InvalidEntry"));
		const FName InputContractDuplicateNameCode(TEXT("InputContract.DuplicateName"));
		const FName InputContractSourceTypeIncompatibleCode(TEXT("InputContract.SourceTypeIncompatible"));
		const FName InputContractSourceUnboundCode(TEXT("InputContract.SourceUnbound"));
		const FName InputContractEdgeChannelMissingCode(TEXT("InputContract.EdgeChannelMissing"));
		const FName InputContractEntryUnusedCode(TEXT("InputContract.EntryUnused"));
		const FName ModuleDefinitionMissingCode(TEXT("Module.DefinitionMissing"));
		const FName ModuleDefinitionTypeMismatchCode(TEXT("Module.DefinitionTypeMismatch"));
		const FName ModuleBehaviorClassUnresolvedCode(TEXT("Module.BehaviorClassUnresolved"));
		const FName ModuleBehaviorClassInvalidCode(TEXT("Module.BehaviorClassInvalid"));
		const FName ModuleBehaviorOverrideUnknownCode(TEXT("Module.BehaviorOverrideUnknown"));
		const FName ModuleBehaviorOverrideInvalidCode(TEXT("Module.BehaviorOverrideInvalid"));
		const FName ModuleBehaviorOverrideClassInvalidCode(TEXT("Module.BehaviorOverrideClassInvalid"));
		const FName ModulePresentationOverrideUnknownCode(TEXT("Module.PresentationOverrideUnknown"));
		const FName ModulePresentationRuleInvalidCode(TEXT("Module.PresentationRuleInvalid"));
		const FName ModulePresentationHandlerInvalidCode(TEXT("Module.PresentationHandlerInvalid"));
		const FName ModuleOverrideInvalidCode(TEXT("Module.OverrideInvalid"));
		const FName ModuleRoleSlotUnknownCode(TEXT("Role.SlotUnknown"));
		const FName ModuleRoleNameDuplicateCode(TEXT("Role.Duplicate"));
		const FName ModuleRoleNameInvalidCode(TEXT("Role.NameInvalid"));
		const FName DefinitionMissingChassisCode(TEXT("Definition.MissingChassisModule"));
		const FName DefinitionMissingWheelCode(TEXT("Definition.MissingWheelModule"));

		const FName ChassisTypeId(TEXT("Chassis"));
		const FName WheelTypeId(TEXT("Wheel"));

		FString DescribePresentationSourceKind(const ECirrovaPresentationRuleSourceKind Kind)
		{
			switch (Kind)
			{
			case ECirrovaPresentationRuleSourceKind::ModuleOutput: return TEXT("模块输出");
			case ECirrovaPresentationRuleSourceKind::ModuleAnimation: return TEXT("模块动画");
			case ECirrovaPresentationRuleSourceKind::GameplayValue: return TEXT("玩法数值");
			case ECirrovaPresentationRuleSourceKind::Event: return TEXT("玩法事件");
			default: return FString::Printf(TEXT("未知来源种类（%d）"), static_cast<int32>(Kind));
			}
		}

		bool IsValidName(const FName Name, const int32 MaxLength = 128)
		{
			if (Name.IsNone())
			{
				return false;
			}
			const FString Text = Name.ToString();
			if (Text.IsEmpty() || Text.Len() > MaxLength || Text.Equals(TEXT("None"), ESearchCase::IgnoreCase))
			{
				return false;
			}
			for (const TCHAR Ch : Text)
			{
				if (Ch < TEXT(' ') || Ch == 0x7f || FChar::IsWhitespace(Ch))
				{
					return false;
				}
			}
			return true;
		}

		bool IsAnimationSourceKey(const FName Key)
		{
			return Key == FName(TEXT("Rotation"))
				|| Key == FName(TEXT("Translation"))
				|| Key == FName(TEXT("Scalar"));
		}

		FName MakeDefaultRoleName(const FName SlotName, const int64 ModuleStableId)
		{
			return FName(*FString::Printf(TEXT("%s.%lld"), *SlotName.ToString(), ModuleStableId));
		}

		FString MakeTargetKey(const FName Code, const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic)
		{
			return FString::Printf(
				TEXT("%s|%lld|%lld|%s|%s|%s"),
				*Code.ToString(),
				Diagnostic.NodeId,
				Diagnostic.EdgeId,
				*Diagnostic.RoleName.ToString(),
				*Diagnostic.ChannelName.ToString(),
				*Diagnostic.PortName.ToString());
		}

		FString BuildDetail(const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic)
		{
			TArray<FString> Parts;
			if (!Diagnostic.Expected.IsEmpty())
			{
				Parts.Add(FString::Printf(TEXT("预期：%s"), *Diagnostic.Expected));
			}
			if (!Diagnostic.Actual.IsEmpty())
			{
				Parts.Add(FString::Printf(TEXT("实际：%s"), *Diagnostic.Actual));
			}
			if (!Diagnostic.SuggestedAction.IsEmpty())
			{
				Parts.Add(FString::Printf(TEXT("建议：%s"), *Diagnostic.SuggestedAction));
			}
			return FString::Join(Parts, TEXT("\n"));
		}

		class FAnalyzer
		{
		public:
			FAnalyzer(
				const CirrovaAuthoring::FCirrovaAuthoringSnapshot& InSnapshot,
				const FString& InAssetPath
			)
				: Snapshot(InSnapshot)
				, AssetPath(InAssetPath)
			{
			}

			FCirrovaAssetSettingsAnalysis Run(const CirrovaAuthoring::FCirrovaDefinitionEditorValidation* Validation)
			{
				AnalyzeModules();
				AnalyzeInputContract();
				AppendValidationDiagnostics(Validation);
				return MoveTemp(Result);
			}

		private:
			void AddItem(
				const bool bError,
				const FName Code,
				const FString& DisplayText,
				const FString& Detail,
				const FString& Expected = FString(),
				const FString& Actual = FString(),
				const FString& SuggestedAction = FString(),
				const int64 NodeId = 0,
				const int64 EdgeId = 0,
				const FName PortName = NAME_None,
				const FName RoleName = NAME_None,
				const FName ChannelName = NAME_None
			)
			{
				AddItemWithSeverity(
					bError ? ECirrovaDefinitionDiagnosticSeverity::Error : ECirrovaDefinitionDiagnosticSeverity::Warning,
					Code, DisplayText, Detail, Expected, Actual, SuggestedAction,
					NodeId, EdgeId, PortName, RoleName, ChannelName);
			}

			void AddInfo(
				const FName Code,
				const FString& DisplayText,
				const FString& Detail,
				const FString& Expected = FString(),
				const FString& Actual = FString(),
				const FString& SuggestedAction = FString(),
				const int64 NodeId = 0,
				const int64 EdgeId = 0,
				const FName PortName = NAME_None,
				const FName RoleName = NAME_None,
				const FName ChannelName = NAME_None
			)
			{
				AddItemWithSeverity(
					ECirrovaDefinitionDiagnosticSeverity::Info,
					Code, DisplayText, Detail, Expected, Actual, SuggestedAction,
					NodeId, EdgeId, PortName, RoleName, ChannelName);
			}

			void AddItemWithSeverity(
				const ECirrovaDefinitionDiagnosticSeverity Severity,
				const FName Code,
				const FString& DisplayText,
				const FString& Detail,
				const FString& Expected,
				const FString& Actual,
				const FString& SuggestedAction,
				const int64 NodeId,
				const int64 EdgeId,
				const FName PortName,
				const FName RoleName,
				const FName ChannelName
			)
			{
				CirrovaAuthoring::FCirrovaAuthoringDiagnostic Diagnostic;
				Diagnostic.Severity = Severity;
				Diagnostic.Code = Code;
				Diagnostic.Message = DisplayText;
				Diagnostic.Expected = Expected;
				Diagnostic.Actual = Actual;
				Diagnostic.SuggestedAction = SuggestedAction;
				Diagnostic.AssetPath = AssetPath;
				Diagnostic.NodeId = NodeId;
				Diagnostic.EdgeId = EdgeId;
				Diagnostic.PortName = PortName;
				Diagnostic.RoleName = RoleName;
				Diagnostic.ChannelName = ChannelName;

				FCirrovaAssetChecklistItem Item;
				Item.DisplayText = DisplayText;
				Item.Detail = Detail;
				Item.Diagnostic = Diagnostic;
				Item.bError = Severity == ECirrovaDefinitionDiagnosticSeverity::Error;
				Item.bWarning = Severity == ECirrovaDefinitionDiagnosticSeverity::Warning;
				Result.Items.Add(MoveTemp(Item));

				CoveredKeys.Add(MakeTargetKey(Code, Diagnostic));
				if (Code == ModuleDefinitionMissingCode)
				{
					CoveredKeys.Add(MakeTargetKey(FName(TEXT("Compile.ModuleDefinitionMissing")), Diagnostic));
				}
			}

			bool ValidateClassPath(
				const FString& ClassPath,
				const UClass* BaseClass,
				FString& OutReason
			) const
			{
				if (ClassPath.IsEmpty() || ClassPath == TEXT("None"))
				{
					OutReason = TEXT("类路径为空。");
					return false;
				}
				UClass* LoadedClass = LoadClass<UObject>(nullptr, *ClassPath);
				if (!LoadedClass)
				{
					OutReason = FString::Printf(TEXT("类无法加载：%s。"), *ClassPath);
					return false;
				}
				if (!LoadedClass->IsChildOf(BaseClass))
				{
					OutReason = FString::Printf(
						TEXT("类 %s 不是 %s 的子类。"),
						*LoadedClass->GetName(),
						*BaseClass->GetName());
					return false;
				}
				if (LoadedClass->HasAnyClassFlags(CLASS_Abstract))
				{
					OutReason = FString::Printf(TEXT("类 %s 是抽象类。"), *LoadedClass->GetName());
					return false;
				}
				if (!LoadedClass->GetDefaultObject())
				{
					OutReason = FString::Printf(TEXT("类 %s 无法创建默认对象。"), *LoadedClass->GetName());
					return false;
				}
				return true;
			}

			const FCirrovaModuleNodeOverride* FindNodeOverride(const int64 ModuleStableId) const
			{
				for (const FCirrovaModuleNodeOverride& Entry : Snapshot.ModuleNodeOverrides)
				{
					if (Entry.ModuleStableId == ModuleStableId)
					{
						return &Entry;
					}
				}
				return nullptr;
			}

			void ValidatePresentationRule(
				const FCirrovaPresentationRule& Rule,
				const TSet<FName>& OutputKeys,
				const int64 NodeId,
				const FString& ModuleLabel
			)
			{
				if (Rule.RuleId.IsNone())
				{
					AddItem(
						true,
						ModulePresentationRuleInvalidCode,
						FString::Printf(TEXT("%s 的表现规则缺少 RuleId"), *ModuleLabel),
						TEXT("默认表现规则的 RuleId 不能为空。"),
						TEXT("非空 RuleId"),
						TEXT("None"),
						TEXT("为表现规则填写唯一 RuleId"),
						NodeId);
				}
				if (Rule.SourceKey.IsNone())
				{
					AddItem(
						true,
						ModulePresentationRuleInvalidCode,
						FString::Printf(TEXT("%s 的表现规则 %s 缺少来源键"), *ModuleLabel, *Rule.RuleId.ToString()),
						TEXT("表现规则的 SourceKey 不能为空。"),
						TEXT("非空来源键"),
						TEXT("None"),
						TEXT("为表现规则填写来源键"),
						NodeId);
				}
				else if (Rule.SourceKind == ECirrovaPresentationRuleSourceKind::ModuleOutput)
				{
					if (!OutputKeys.Contains(Rule.SourceKey))
					{
						AddItem(
							true,
							ModulePresentationRuleInvalidCode,
							FString::Printf(
								TEXT("%s 的表现规则 %s 引用了未声明的模块输出 %s"),
								*ModuleLabel,
								*Rule.RuleId.ToString(),
								*Rule.SourceKey.ToString()),
							FString::Printf(
								TEXT("表现规则来源为模块输出，但 SourceKey=%s 不在模块定义的 Outputs 中。"),
								*Rule.SourceKey.ToString()),
							TEXT("已声明的模块输出键"),
							Rule.SourceKey.ToString(),
							TEXT("把 SourceKey 改为已声明的输出键或调整规则来源种类"),
							NodeId);
					}
				}
				else if (Rule.SourceKind == ECirrovaPresentationRuleSourceKind::ModuleAnimation)
				{
					if (!IsAnimationSourceKey(Rule.SourceKey))
					{
						AddItem(
							true,
							ModulePresentationRuleInvalidCode,
							FString::Printf(
								TEXT("%s 的表现规则 %s 引用了无效的模块动画来源键 %s"),
								*ModuleLabel,
								*Rule.RuleId.ToString(),
								*Rule.SourceKey.ToString()),
							FString::Printf(
								TEXT("模块动画来源键必须是 Rotation、Translation 或 Scalar，实际为 %s。"),
								*Rule.SourceKey.ToString()),
							TEXT("Rotation/Translation/Scalar"),
							Rule.SourceKey.ToString(),
							TEXT("修正表现规则的模块动画来源键"),
							NodeId);
					}
				}
				if (!FMath::IsFinite(Rule.Scale) || !FMath::IsFinite(Rule.Offset))
				{
					AddItem(
						true,
						ModulePresentationRuleInvalidCode,
						FString::Printf(
							TEXT("%s 的表现规则 %s 的 Scale/Offset 非有限数"),
							*ModuleLabel,
							*Rule.RuleId.ToString()),
						TEXT("表现规则的 Scale 与 Offset 必须是有限数。"),
						TEXT("有限数"),
						FString::Printf(TEXT("Scale=%g Offset=%g"), Rule.Scale, Rule.Offset),
						TEXT("修正表现规则的 Scale/Offset"),
						NodeId);
				}
			}

			void ValidateRawDefinition(
				const UCirrovaModuleDefinition& Raw,
				const int64 NodeId,
				const FString& ModuleLabel
			)
			{
				TSet<FName> OutputKeys;
				for (const FCirrovaModuleOutputDeclaration& Output : Raw.Outputs)
				{
					OutputKeys.Add(Output.Key);
				}
				for (const FCirrovaModuleBehaviorDefault& Behavior : Raw.DefaultBehaviors)
				{
					if (Behavior.BehaviorClass.IsNull())
					{
						AddItem(
							true,
							ModuleBehaviorClassUnresolvedCode,
							FString::Printf(
								TEXT("%s 的默认行为 %s 未指定行为类"),
								*ModuleLabel,
								*Behavior.BehaviorId.ToString()),
							FString::Printf(
								TEXT("模块定义 %s 的默认行为 %s 的 BehaviorClass 为空。"),
								*Raw.TypeId.ToString(),
								*Behavior.BehaviorId.ToString()),
							TEXT("UCirrovaGameplayBehavior 的具体子类"),
							TEXT("空"),
							TEXT("为该默认行为指定具体可加载的行为类"),
							NodeId);
						continue;
					}
					const FString ClassPath = Behavior.BehaviorClass.ToSoftObjectPath().ToString();
					FString Reason;
					if (!ValidateClassPath(ClassPath, UCirrovaGameplayBehavior::StaticClass(), Reason))
					{
						AddItem(
							true,
							ModuleBehaviorClassInvalidCode,
							FString::Printf(
								TEXT("%s 的默认行为 %s 的行为类无效"),
								*ModuleLabel,
								*Behavior.BehaviorId.ToString()),
							FString::Printf(
								TEXT("默认行为 %s 的行为类 %s 不可用：%s"),
								*Behavior.BehaviorId.ToString(),
								*ClassPath,
								*Reason),
							TEXT("可加载、非抽象且继承自 UCirrovaGameplayBehavior 的类"),
							ClassPath,
							TEXT("修正默认行为的行为类路径"),
							NodeId);
					}
				}
				TSet<FName> SeenRuleIds;
				for (const FCirrovaPresentationRule& Rule : Raw.DefaultPresentationRules)
				{
					if (!Rule.RuleId.IsNone() && SeenRuleIds.Contains(Rule.RuleId))
					{
						AddItem(
							true,
							ModulePresentationRuleInvalidCode,
							FString::Printf(
								TEXT("%s 的表现规则 ID %s 重复"),
								*ModuleLabel,
								*Rule.RuleId.ToString()),
							TEXT("默认表现规则的 RuleId 必须唯一。"),
							TEXT("唯一 RuleId"),
							Rule.RuleId.ToString(),
							TEXT("为重复的表现规则改用唯一 RuleId"),
							NodeId);
					}
					SeenRuleIds.Add(Rule.RuleId);
					ValidatePresentationRule(Rule, OutputKeys, NodeId, ModuleLabel);
				}
				if (!Raw.PresentationHandlerClass.IsNull())
				{
					const FString ClassPath = Raw.PresentationHandlerClass.ToSoftObjectPath().ToString();
					FString Reason;
					if (!ValidateClassPath(ClassPath, UCirrovaPresentationHandler::StaticClass(), Reason))
					{
						AddItem(
							true,
							ModulePresentationHandlerInvalidCode,
							FString::Printf(TEXT("%s 的表现处理器类无效"), *ModuleLabel),
							FString::Printf(
								TEXT("表现处理器类 %s 不可用：%s"),
								*ClassPath,
								*Reason),
							TEXT("可加载、非抽象且继承自 UCirrovaPresentationHandler 的类"),
							ClassPath,
							TEXT("修正模块定义的 PresentationHandlerClass"),
							NodeId);
					}
				}
			}

			void ValidateResolvedDefinition(
				const FCirrovaResolvedModuleDefinition& Resolved,
				const int64 NodeId,
				const FString& ModuleLabel
			)
			{
				TSet<FName> OutputKeys;
				for (const FCirrovaModuleOutputSchema& Output : Resolved.Outputs)
				{
					OutputKeys.Add(Output.Key);
				}
				for (const FCirrovaResolvedBehaviorDefault& Behavior : Resolved.Behaviors)
				{
					if (Behavior.BehaviorClass.IsNull())
					{
						AddItem(
							true,
							ModuleBehaviorClassUnresolvedCode,
							FString::Printf(
								TEXT("%s 的默认行为 %s 未指定行为类"),
								*ModuleLabel,
								*Behavior.BehaviorId.ToString()),
							FString::Printf(
								TEXT("模块定义 %s 的默认行为 %s 的 BehaviorClass 为空。"),
								*Resolved.TypeId.ToString(),
								*Behavior.BehaviorId.ToString()),
							TEXT("UCirrovaGameplayBehavior 的具体子类"),
							TEXT("空"),
							TEXT("为该默认行为指定具体可加载的行为类"),
							NodeId);
						continue;
					}
					const FString ClassPath = Behavior.BehaviorClass.ToString();
					FString Reason;
					if (!ValidateClassPath(ClassPath, UCirrovaGameplayBehavior::StaticClass(), Reason))
					{
						AddItem(
							true,
							ModuleBehaviorClassInvalidCode,
							FString::Printf(
								TEXT("%s 的默认行为 %s 的行为类无效"),
								*ModuleLabel,
								*Behavior.BehaviorId.ToString()),
							FString::Printf(
								TEXT("默认行为 %s 的行为类 %s 不可用：%s"),
								*Behavior.BehaviorId.ToString(),
								*ClassPath,
								*Reason),
							TEXT("可加载、非抽象且继承自 UCirrovaGameplayBehavior 的类"),
							ClassPath,
							TEXT("修正模块定义的行为类路径"),
							NodeId);
					}
				}
				TSet<FName> SeenRuleIds;
				for (const FCirrovaPresentationRule& Rule : Resolved.PresentationRules)
				{
					if (!Rule.RuleId.IsNone() && SeenRuleIds.Contains(Rule.RuleId))
					{
						AddItem(
							true,
							ModulePresentationRuleInvalidCode,
							FString::Printf(
								TEXT("%s 的表现规则 ID %s 重复"),
								*ModuleLabel,
								*Rule.RuleId.ToString()),
							TEXT("默认表现规则的 RuleId 必须唯一。"),
							TEXT("唯一 RuleId"),
							Rule.RuleId.ToString(),
							TEXT("为重复的表现规则改用唯一 RuleId"),
							NodeId);
					}
					SeenRuleIds.Add(Rule.RuleId);
					ValidatePresentationRule(Rule, OutputKeys, NodeId, ModuleLabel);
				}
				if (!Resolved.PresentationHandlerClass.IsNull())
				{
					const FString ClassPath = Resolved.PresentationHandlerClass.ToString();
					FString Reason;
					if (!ValidateClassPath(ClassPath, UCirrovaPresentationHandler::StaticClass(), Reason))
					{
						AddItem(
							true,
							ModulePresentationHandlerInvalidCode,
							FString::Printf(TEXT("%s 的表现处理器类无效"), *ModuleLabel),
							FString::Printf(
								TEXT("表现处理器类 %s 不可用：%s"),
								*ClassPath,
								*Reason),
							TEXT("可加载、非抽象且继承自 UCirrovaPresentationHandler 的类"),
							ClassPath,
							TEXT("修正模块定义的 PresentationHandlerClass"),
							NodeId);
					}
				}
			}

			void ValidateNodeOverrides(
				const FCirrovaModuleNodeOverride& Override,
				const FCirrovaResolvedModuleDefinition& Resolved,
				const int64 NodeId,
				const FString& ModuleLabel
			)
			{
				TSet<FName> OutputKeys;
				for (const FCirrovaModuleOutputSchema& Output : Resolved.Outputs)
				{
					OutputKeys.Add(Output.Key);
				}
				for (const FCirrovaModuleBehaviorOverride& BehaviorOverride : Override.BehaviorOverrides)
				{
					if (BehaviorOverride.BehaviorId.IsNone())
					{
						AddItem(
							true,
							ModuleOverrideInvalidCode,
							FString::Printf(TEXT("%s 的行为覆盖缺少 BehaviorId"), *ModuleLabel),
							TEXT("节点行为覆盖的 BehaviorId 不能为空。"),
							TEXT("非空 BehaviorId"),
							TEXT("None"),
							TEXT("为行为覆盖填写 BehaviorId 或移除该覆盖"),
							NodeId);
						continue;
					}
					const FCirrovaResolvedBehaviorDefault* BaseBehavior = Resolved.Behaviors.FindByPredicate(
						[&BehaviorOverride](const FCirrovaResolvedBehaviorDefault& Candidate)
						{
							return Candidate.BehaviorId == BehaviorOverride.BehaviorId;
						});
					if (!BaseBehavior && !BehaviorOverride.bAddIfMissing && !BehaviorOverride.bRemoved)
					{
						AddItem(
							true,
							ModuleBehaviorOverrideUnknownCode,
							FString::Printf(
								TEXT("%s 的行为覆盖引用了未知行为 ID %s"),
								*ModuleLabel,
								*BehaviorOverride.BehaviorId.ToString()),
							FString::Printf(
								TEXT("模块定义 %s 的默认行为中不存在 BehaviorId=%s；若需新增行为请启用 bAddIfMissing。"),
								*Resolved.TypeId.ToString(),
								*BehaviorOverride.BehaviorId.ToString()),
							TEXT("已存在的默认行为 ID 或 bAddIfMissing"),
							BehaviorOverride.BehaviorId.ToString(),
							TEXT("修正行为 ID 或启用 bAddIfMissing 并指定替换行为类"),
							NodeId);
					}
					if (BehaviorOverride.bRemoved)
					{
						continue;
					}
					const FString ClassPath = BehaviorOverride.ReplacementClassPath.ToString();
					if (!BehaviorOverride.ReplacementClassPath.IsNull())
					{
						FString Reason;
						if (!ValidateClassPath(ClassPath, UCirrovaGameplayBehavior::StaticClass(), Reason))
						{
							AddItem(
								true,
								ModuleBehaviorOverrideClassInvalidCode,
								FString::Printf(
									TEXT("%s 的行为覆盖 %s 的替换类无效"),
									*ModuleLabel,
									*BehaviorOverride.BehaviorId.ToString()),
								FString::Printf(
									TEXT("行为覆盖 %s 的替换类 %s 不可用：%s"),
									*BehaviorOverride.BehaviorId.ToString(),
									*ClassPath,
									*Reason),
								TEXT("可加载、非抽象且继承自 UCirrovaGameplayBehavior 的类"),
								ClassPath,
								TEXT("修正行为覆盖的替换类路径"),
								NodeId);
						}
					}
					else if (BehaviorOverride.bAddIfMissing || !BaseBehavior)
					{
						AddItem(
							true,
							ModuleBehaviorOverrideInvalidCode,
							FString::Printf(
								TEXT("%s 的行为覆盖 %s 未指定替换行为类"),
								*ModuleLabel,
								*BehaviorOverride.BehaviorId.ToString()),
							FString::Printf(
								TEXT("新增或缺失的行为覆盖 %s 需要提供 ReplacementClassPath。"),
								*BehaviorOverride.BehaviorId.ToString()),
							TEXT("UCirrovaGameplayBehavior 的具体子类"),
							TEXT("空"),
							TEXT("为行为覆盖指定替换行为类或移除该覆盖"),
							NodeId);
					}
				}

				for (const FCirrovaPresentationRuleOverride& RuleOverride : Override.PresentationOverrides)
				{
					if (RuleOverride.RuleId.IsNone())
					{
						AddItem(
							true,
							ModuleOverrideInvalidCode,
							FString::Printf(TEXT("%s 的表现规则覆盖缺少 RuleId"), *ModuleLabel),
							TEXT("节点表现规则覆盖的 RuleId 不能为空。"),
							TEXT("非空 RuleId"),
							TEXT("None"),
							TEXT("为表现规则覆盖填写 RuleId 或移除该覆盖"),
							NodeId);
						continue;
					}
					const FCirrovaPresentationRule* BaseRule = Resolved.PresentationRules.FindByPredicate(
						[&RuleOverride](const FCirrovaPresentationRule& Candidate)
						{
							return Candidate.RuleId == RuleOverride.RuleId;
						});
					if (!BaseRule && !RuleOverride.bAddIfMissing && !RuleOverride.bRemoved)
					{
						AddItem(
							true,
							ModulePresentationOverrideUnknownCode,
							FString::Printf(
								TEXT("%s 的表现规则覆盖引用了未知规则 ID %s"),
								*ModuleLabel,
								*RuleOverride.RuleId.ToString()),
							FString::Printf(
								TEXT("模块定义 %s 的默认表现规则中不存在 RuleId=%s；若需新增规则请启用 bAddIfMissing。"),
								*Resolved.TypeId.ToString(),
								*RuleOverride.RuleId.ToString()),
							TEXT("已存在的默认表现规则 ID 或 bAddIfMissing"),
							RuleOverride.RuleId.ToString(),
							TEXT("修正规则 ID 或启用 bAddIfMissing"),
							NodeId);
					}
					if (RuleOverride.bRemoved)
					{
						continue;
					}
					if (RuleOverride.bOverrideSourceKey)
					{
						if (RuleOverride.SourceKeyOverride.IsNone())
						{
							AddItem(
								true,
								ModulePresentationRuleInvalidCode,
								FString::Printf(
									TEXT("%s 的表现规则覆盖 %s 的来源键为空"),
									*ModuleLabel,
									*RuleOverride.RuleId.ToString()),
								TEXT("覆盖表现规则来源键时 SourceKeyOverride 不能为空。"),
								TEXT("非空来源键"),
								TEXT("None"),
								TEXT("填写有效来源键或关闭来源键覆盖"),
								NodeId);
						}
						else if (BaseRule)
						{
							const FName SourceKey = RuleOverride.SourceKeyOverride;
							if (BaseRule->SourceKind == ECirrovaPresentationRuleSourceKind::ModuleOutput)
							{
								if (!OutputKeys.Contains(SourceKey))
								{
									AddItem(
										true,
										ModulePresentationRuleInvalidCode,
										FString::Printf(
											TEXT("%s 的表现规则覆盖 %s 引用了未声明的模块输出 %s"),
											*ModuleLabel,
											*RuleOverride.RuleId.ToString(),
											*SourceKey.ToString()),
										FString::Printf(
											TEXT("规则 %s（来源种类：%s）覆盖的来源键 %s 不在模块定义的 Outputs 中。"),
											*RuleOverride.RuleId.ToString(),
											*DescribePresentationSourceKind(BaseRule->SourceKind),
											*SourceKey.ToString()),
										TEXT("已声明的模块输出键"),
										SourceKey.ToString(),
										TEXT("把来源键改为已声明的输出键"),
										NodeId);
								}
							}
							else if (BaseRule->SourceKind == ECirrovaPresentationRuleSourceKind::ModuleAnimation)
							{
								if (!IsAnimationSourceKey(SourceKey))
								{
									AddItem(
										true,
										ModulePresentationRuleInvalidCode,
										FString::Printf(
											TEXT("%s 的表现规则覆盖 %s 引用了无效的模块动画来源键 %s"),
											*ModuleLabel,
											*RuleOverride.RuleId.ToString(),
											*SourceKey.ToString()),
										FString::Printf(
											TEXT("规则 %s 的模块动画来源键必须是 Rotation、Translation 或 Scalar，实际为 %s。"),
											*RuleOverride.RuleId.ToString(),
											*SourceKey.ToString()),
										TEXT("Rotation/Translation/Scalar"),
										SourceKey.ToString(),
										TEXT("修正覆盖的来源键"),
										NodeId);
								}
							}
						}
					}
					if (RuleOverride.bOverrideScale && !FMath::IsFinite(RuleOverride.Scale))
					{
						AddItem(
							true,
							ModulePresentationRuleInvalidCode,
							FString::Printf(
								TEXT("%s 的表现规则覆盖 %s 的 Scale 非有限数"),
								*ModuleLabel,
								*RuleOverride.RuleId.ToString()),
							TEXT("覆盖 Scale 必须是有限数。"),
							TEXT("有限数"),
							FString::Printf(TEXT("%g"), RuleOverride.Scale),
							TEXT("修正覆盖的 Scale"),
							NodeId);
					}
					if (RuleOverride.bOverrideOffset && !FMath::IsFinite(RuleOverride.Offset))
					{
						AddItem(
							true,
							ModulePresentationRuleInvalidCode,
							FString::Printf(
								TEXT("%s 的表现规则覆盖 %s 的 Offset 非有限数"),
								*ModuleLabel,
								*RuleOverride.RuleId.ToString()),
							TEXT("覆盖 Offset 必须是有限数。"),
							TEXT("有限数"),
							FString::Printf(TEXT("%g"), RuleOverride.Offset),
							TEXT("修正覆盖的 Offset"),
							NodeId);
					}
				}
			}

			void InspectRawOverrideDefinition(
				const FCirrovaModuleDefinitionRef& Ref,
				const int64 NodeId,
				const FString& ModuleLabel
			)
			{
				const UCirrovaModuleDefinition* Raw = nullptr;
				if (!Ref.AssetPath.IsNull())
				{
					Raw = LoadObject<UCirrovaModuleDefinition>(nullptr, *Ref.AssetPath.ToString());
				}
				else if (!Ref.ClassPath.IsNull())
				{
					UClass* LoadedClass = LoadClass<UCirrovaModuleDefinition>(nullptr, *Ref.ClassPath.ToString());
					if (LoadedClass)
					{
						Raw = Cast<UCirrovaModuleDefinition>(LoadedClass->GetDefaultObject());
					}
				}
				if (Raw)
				{
					ValidateRawDefinition(*Raw, NodeId, ModuleLabel);
				}
			}

			void AnalyzeModuleRoles(
				const FCirrovaGraphModule& Module,
				const FCirrovaResolvedModuleDefinition& Resolved,
				const FString& ModuleLabel,
				TMap<FName, int64>& RoleNameOwners
			)
			{
				for (const FCirrovaModuleRoleBinding& Binding : Module.RoleBindings)
				{
					const bool bSlotExists = Resolved.RoleSlots.ContainsByPredicate(
						[&Binding](const auto& Slot)
						{
							return Slot.SlotName == Binding.SlotName;
						});
					if (!bSlotExists)
					{
						AddItem(
							true,
							ModuleRoleSlotUnknownCode,
							FString::Printf(
								TEXT("%s 的角色绑定引用了未知角色槽 %s"),
								*ModuleLabel,
								*Binding.SlotName.ToString()),
							FString::Printf(
								TEXT("模块定义 %s 未声明角色槽 %s。"),
								*Resolved.TypeId.ToString(),
								*Binding.SlotName.ToString()),
							TEXT("模块定义声明的角色槽名"),
							Binding.SlotName.ToString(),
							TEXT("移除该绑定或改用已声明的角色槽名"),
							Module.StableId,
							0,
							NAME_None,
							Binding.RoleName);
					}
				}

				for (const auto& Slot : Resolved.RoleSlots)
				{
					const FName SlotName = Slot.SlotName;
					const FCirrovaModuleRoleBinding* Binding = Module.RoleBindings.FindByPredicate(
						[SlotName](const FCirrovaModuleRoleBinding& Candidate)
						{
							return Candidate.SlotName == SlotName;
						});
					const bool bHasExplicitRoleName = Binding && !Binding->RoleName.IsNone();
					const FName EffectiveRoleName = bHasExplicitRoleName
						? Binding->RoleName
						: MakeDefaultRoleName(SlotName, Module.StableId);
					if (!IsValidName(EffectiveRoleName))
					{
						AddItem(
							true,
							ModuleRoleNameInvalidCode,
							FString::Printf(
								TEXT("%s 的角色槽 %s 角色名无效"),
								*ModuleLabel,
								*SlotName.ToString()),
							FString::Printf(
								TEXT("角色名 %s 必须非空、不含空白/控制字符且长度不超过 128。"),
								*EffectiveRoleName.ToString()),
							TEXT("合法角色名"),
							EffectiveRoleName.ToString(),
							TEXT("修改模块实例的角色名"),
							Module.StableId,
							0,
							NAME_None,
							EffectiveRoleName);
						continue;
					}
					const int64* ExistingOwner = RoleNameOwners.Find(EffectiveRoleName);
					if (Module.bEnabled && ExistingOwner && *ExistingOwner != Module.StableId)
					{
						AddItem(
							true,
							ModuleRoleNameDuplicateCode,
							FString::Printf(
								TEXT("角色名 %s 在多个模块中重复"),
								*EffectiveRoleName.ToString()),
							FString::Printf(
								TEXT("%s 的角色槽 %s 使用角色名 %s，已由模块 #%lld 使用。"),
								*ModuleLabel,
								*SlotName.ToString(),
								*EffectiveRoleName.ToString(),
								*ExistingOwner),
							TEXT("全局唯一的角色名"),
							EffectiveRoleName.ToString(),
							TEXT("修改其中一个模块的角色名"),
							Module.StableId,
							0,
							NAME_None,
							EffectiveRoleName);
					}
					else if (Module.bEnabled)
					{
						RoleNameOwners.Add(EffectiveRoleName, Module.StableId);
					}
				}
			}

			void AnalyzeModules()
			{
				FCirrovaModuleCatalog& Catalog = FCirrovaModuleCatalog::Get();
				TMap<FName, int64> RoleNameOwners;
				bool bHasTopologyModule = false;
				bool bHasChassis = false;
				bool bHasWheel = false;

				for (const FCirrovaGraphModule& Module : Snapshot.ModuleGraph.Modules)
				{
					const FString ModuleLabel = FString::Printf(
						TEXT("模块节点 #%lld（%s）"),
						Module.StableId,
						*Module.TypeId.ToString());
					const FCirrovaModuleNodeOverride* Override = FindNodeOverride(Module.StableId);
					const bool bHasDefinitionRef = Override
						&& (!Override->Definition.AssetPath.IsNull() || !Override->Definition.ClassPath.IsNull());

					FCirrovaResolvedModuleDefinition Resolved;
					FString ResolveError;
					const FCirrovaModuleDefinitionRef DefinitionRef = bHasDefinitionRef
						? Override->Definition
						: FCirrovaModuleDefinitionRef();
					const bool bResolved = Catalog.ResolveEffectiveDefinition(
						DefinitionRef, Module.TypeId, Resolved, &ResolveError);
					if (!bResolved)
					{
						const FString Actual = bHasDefinitionRef
							? FString::Printf(
								TEXT("定义引用：%s"),
								*Override->Definition.AssetPath.ToString())
							: Module.TypeId.ToString();
						AddItem(
							true,
							ModuleDefinitionMissingCode,
							FString::Printf(
								TEXT("%s 无法解析模块定义"),
								*ModuleLabel),
							ResolveError.IsEmpty()
								? FString::Printf(TEXT("模块类型 %s 未找到可解析的模块定义。"), *Module.TypeId.ToString())
								: FString::Printf(TEXT("模块定义解析失败：%s"), *ResolveError),
							TEXT("可解析的模块定义引用或目录定义"),
							Actual,
							TEXT("检查模块定义资产/类型或清除无效的节点定义覆盖"),
							Module.StableId);
						if (bHasDefinitionRef)
						{
							InspectRawOverrideDefinition(Override->Definition, Module.StableId, ModuleLabel);
						}
						continue;
					}

					if (Resolved.TypeId != Module.TypeId)
					{
						AddItem(
							true,
							ModuleDefinitionTypeMismatchCode,
							FString::Printf(
								TEXT("%s 的 TypeId 与解析的模块定义类型不一致"),
								*ModuleLabel),
							FString::Printf(
								TEXT("模块节点 TypeId=%s，但解析出的模块定义 TypeId=%s。"),
								*Module.TypeId.ToString(),
								*Resolved.TypeId.ToString()),
							Module.TypeId.ToString(),
							Resolved.TypeId.ToString(),
							TEXT("选择与模块节点 TypeId 一致的定义，或修改模块节点类型"),
							Module.StableId);
					}

					ValidateResolvedDefinition(Resolved, Module.StableId, ModuleLabel);
					if (Override)
					{
						ValidateNodeOverrides(*Override, Resolved, Module.StableId, ModuleLabel);
					}
					AnalyzeModuleRoles(Module, Resolved, ModuleLabel, RoleNameOwners);

					if (Module.bEnabled)
					{
						const bool bIsChassis = Resolved.TypeId == ChassisTypeId
							|| Resolved.TopologyBinding.NodeKind == ChassisTypeId;
						const bool bIsWheel = Resolved.TypeId == WheelTypeId
							|| Resolved.TopologyBinding.NodeKind == WheelTypeId;
						bHasChassis |= bIsChassis;
						bHasWheel |= bIsWheel;
						bHasTopologyModule |= Resolved.TopologyBinding.bCreatesTopologyNode;
					}
				}

				if (bHasTopologyModule)
				{
					if (!bHasChassis)
					{
						AddItem(
							false,
							DefinitionMissingChassisCode,
							TEXT("模块图包含拓扑模块但缺少车体模块"),
							TEXT("拓扑模块需要车体 Chassis 模块提供空间挂点。"),
							TEXT("Chassis 模块"),
							TEXT("未找到"),
							TEXT("向模块图添加 Chassis（车体）模块并连接车体 Body 输出"));
					}
					if (!bHasWheel)
					{
						AddItem(
							false,
							DefinitionMissingWheelCode,
							TEXT("模块图包含拓扑模块但缺少车轮模块"),
							TEXT("拓扑模块尚未配置任何车轮 Wheel 模块。"),
							TEXT("Wheel 模块"),
							TEXT("未找到"),
							TEXT("向模块图添加 Wheel（车轮）模块并连接旋转与空间端口"));
					}
				}
			}

			void AnalyzeInputContract()
			{
				TSet<FName> SeenNames;
				TSet<FName> ReferencedChannels;
				TMap<FName, const FCirrovaInputContractEntry*> ContractByName;
				for (int32 Index = 0; Index < Snapshot.InputContract.Num(); ++Index)
				{
					const FCirrovaInputContractEntry& Entry = Snapshot.InputContract[Index];
					const FString EntryLabel = FString::Printf(
						TEXT("输入契约条目 #%d（%s）"),
						Index,
						Entry.Name.IsNone() ? TEXT("None") : *Entry.Name.ToString());
					if (!IsValidName(Entry.Name))
					{
						AddItem(
							true,
							InputContractInvalidEntryCode,
							FString::Printf(TEXT("%s 名称无效"), *EntryLabel),
							TEXT("输入契约名称不能为空、不能含空白/控制字符、长度不超过 128。"),
							TEXT("合法、唯一的输入契约名称"),
							Entry.Name.IsNone() ? FString(TEXT("None")) : Entry.Name.ToString(),
							TEXT("修正输入契约条目名称"),
							0, 0, NAME_None, NAME_None, Entry.Name);
						continue;
					}
					if (SeenNames.Contains(Entry.Name))
					{
						AddItem(
							true,
							InputContractDuplicateNameCode,
							FString::Printf(TEXT("输入契约条目重复：%s"), *Entry.Name.ToString()),
							TEXT("名称与其他契约条目重复。"),
							TEXT("唯一输入契约名称"),
							Entry.Name.ToString(),
							TEXT("移除重复条目或改用唯一名称"),
							0, 0, NAME_None, NAME_None, Entry.Name);
						continue;
					}
					SeenNames.Add(Entry.Name);
					ContractByName.Add(Entry.Name, &Entry);

					if (static_cast<uint8>(Entry.Type) > static_cast<uint8>(ECirrovaInputContractValueType::Vector3D))
					{
						AddItem(
							true,
							InputContractInvalidEntryCode,
							FString::Printf(TEXT("%s 的值类型无效"), *EntryLabel),
							TEXT("输入契约条目的值类型未注册。"),
							TEXT("Bool/Int/Float/Vector2D/Vector3D"),
							FString::Printf(TEXT("%d"), static_cast<int32>(Entry.Type)),
							TEXT("选择有效的值类型"),
							0, 0, NAME_None, NAME_None, Entry.Name);
						continue;
					}
					if (!FMath::IsFinite(Entry.MinValue)
						|| !FMath::IsFinite(Entry.MaxValue)
						|| !FMath::IsFinite(Entry.DefaultScalar))
					{
						AddItem(
							true,
							InputContractInvalidEntryCode,
							FString::Printf(TEXT("%s 的范围或默认标量包含非有限值"), *EntryLabel),
							TEXT("输入契约条目的 MinValue/MaxValue/DefaultScalar 必须是有限数。"),
							TEXT("有限数"),
							FString::Printf(
								TEXT("Min=%g Max=%g Default=%g"),
								Entry.MinValue,
								Entry.MaxValue,
								Entry.DefaultScalar),
							TEXT("修正输入契约条目的范围与默认值"),
							0, 0, NAME_None, NAME_None, Entry.Name);
						continue;
					}
					if (Entry.MinValue > Entry.MaxValue)
					{
						AddItem(
							true,
							InputContractInvalidEntryCode,
							FString::Printf(TEXT("%s 的范围无效：最小值大于最大值"), *EntryLabel),
							FString::Printf(
								TEXT("MinValue=%g 大于 MaxValue=%g。"),
								Entry.MinValue,
								Entry.MaxValue),
							TEXT("MinValue <= MaxValue"),
							FString::Printf(TEXT("[%g, %g]"), Entry.MinValue, Entry.MaxValue),
							TEXT("修正输入契约条目的范围"),
							0, 0, NAME_None, NAME_None, Entry.Name);
						continue;
					}
					if (Entry.Type == ECirrovaInputContractValueType::Bool)
					{
						// 布尔条目不需要标量范围检查。
					}
					else if (Entry.Type == ECirrovaInputContractValueType::Int
						|| Entry.Type == ECirrovaInputContractValueType::Float)
					{
						if (Entry.DefaultScalar < Entry.MinValue || Entry.DefaultScalar > Entry.MaxValue)
						{
							AddItem(
								true,
								InputContractInvalidEntryCode,
								FString::Printf(TEXT("%s 的默认标量超出范围"), *EntryLabel),
								FString::Printf(
									TEXT("DefaultScalar=%g 超出 [%g, %g]。"),
									Entry.DefaultScalar,
									Entry.MinValue,
									Entry.MaxValue),
								FString::Printf(TEXT("[%g, %g]"), Entry.MinValue, Entry.MaxValue),
								FString::Printf(TEXT("%g"), Entry.DefaultScalar),
								TEXT("修正默认值或范围"),
								0, 0, NAME_None, NAME_None, Entry.Name);
						}
					}
					else
					{
						if (!FMath::IsFinite(Entry.DefaultVector.X)
							|| !FMath::IsFinite(Entry.DefaultVector.Y)
							|| !FMath::IsFinite(Entry.DefaultVector.Z))
						{
							AddItem(
								true,
								InputContractInvalidEntryCode,
								FString::Printf(TEXT("%s 的默认向量包含非有限分量"), *EntryLabel),
								TEXT("默认向量分量必须是有限数。"),
								TEXT("有限向量"),
								Entry.DefaultVector.ToString(),
								TEXT("修正默认向量"),
								0, 0, NAME_None, NAME_None, Entry.Name);
						}
					}
				}

				for (const FCirrovaGraphSource& Source : Snapshot.ModuleGraph.Sources)
				{
					if (Source.Channel.IsNone())
					{
						AddItem(
							true,
							InputContractSourceUnboundCode,
							FString::Printf(TEXT("模块图输入源 #%lld 未指定通道"), Source.StableId),
							FString::Printf(
								TEXT("输入源节点 #%lld 的 Channel 为空，无法引用输入契约条目。"),
								Source.StableId),
							TEXT("输入契约条目名称"),
							TEXT("None"),
							TEXT("为该输入源选择输入契约条目"),
							Source.StableId, 0, NAME_None, NAME_None, Source.Channel);
						continue;
					}
					const FCirrovaInputContractEntry* const* Found = ContractByName.Find(Source.Channel);
					if (!Found)
					{
						AddItem(
							true,
							InputContractSourceUnboundCode,
							FString::Printf(
								TEXT("模块图输入源通道 %s 未在输入契约中声明"),
								*Source.Channel.ToString()),
							FString::Printf(
								TEXT("输入源节点 #%lld 的通道 %s 未在输入契约中声明。"),
								Source.StableId,
								*Source.Channel.ToString()),
							TEXT("InputContract 条目"),
							Source.Channel.ToString(),
							TEXT("在输入契约中添加该条目，或把输入源通道改为已有条目"),
							Source.StableId, 0, NAME_None, NAME_None, Source.Channel);
						continue;
					}
					ReferencedChannels.Add(Source.Channel);
					const ECirrovaInputContractValueType Type = (*Found)->Type;
					if (Type == ECirrovaInputContractValueType::Vector2D
						|| Type == ECirrovaInputContractValueType::Vector3D)
					{
						const FString TypeText = Type == ECirrovaInputContractValueType::Vector2D
							? FString(TEXT("Vector2D"))
							: FString(TEXT("Vector3D"));
						AddItem(
							true,
							InputContractSourceTypeIncompatibleCode,
							FString::Printf(
								TEXT("模块图输入源通道 %s 的输入契约类型 %s 为向量，不能作为标量通道源"),
								*Source.Channel.ToString(),
								*TypeText),
							FString::Printf(
								TEXT("输入源节点 #%lld 引用的输入契约条目 %s 类型为 %s。"),
								Source.StableId,
								*Source.Channel.ToString(),
								*TypeText),
							TEXT("Bool/Int/Float"),
							TypeText,
							TEXT("将输入契约条目改为标量类型，或移除引用该通道的输入源"),
							Source.StableId, 0, NAME_None, NAME_None, Source.Channel);
					}
				}

				for (const FCirrovaGraphEdge& Edge : Snapshot.ModuleGraph.Edges)
				{
					const FCirrovaGraphSource* SourceNode = Snapshot.ModuleGraph.Sources.FindByPredicate(
						[&Edge](const FCirrovaGraphSource& Candidate)
						{
							return Candidate.StableId == Edge.Source.NodeId;
						});
					if (!SourceNode || SourceNode->Channel.IsNone())
					{
						continue;
					}
					if (ContractByName.Contains(SourceNode->Channel))
					{
						continue;
					}
					AddItem(
						true,
						InputContractEdgeChannelMissingCode,
						FString::Printf(
							TEXT("边 #%lld 引用的输入源通道 %s 未在输入契约中声明"),
							Edge.StableId,
							*SourceNode->Channel.ToString()),
						FString::Printf(
							TEXT("边 #%lld 的源节点 #%lld 使用通道 %s，该通道不在输入契约中。"),
							Edge.StableId,
							SourceNode->StableId,
							*SourceNode->Channel.ToString()),
						TEXT("InputContract 条目"),
						SourceNode->Channel.ToString(),
						TEXT("在输入契约中添加该条目，或修改输入源通道"),
						SourceNode->StableId,
						Edge.StableId,
						Edge.Source.Port,
						NAME_None,
						SourceNode->Channel);
				}

				const bool bHasGraphContent = !Snapshot.ModuleGraph.Modules.IsEmpty()
					|| !Snapshot.ModuleGraph.Sources.IsEmpty()
					|| !Snapshot.ModuleGraph.Edges.IsEmpty();
				if (bHasGraphContent)
				{
					for (const FCirrovaInputContractEntry& Entry : Snapshot.InputContract)
					{
						if (!SeenNames.Contains(Entry.Name) || ReferencedChannels.Contains(Entry.Name))
						{
							continue;
						}
						AddInfo(
							InputContractEntryUnusedCode,
							FString::Printf(TEXT("输入契约条目 %s 未被模块图输入源引用"), *Entry.Name.ToString()),
							TEXT("当前模块图中没有输入源节点引用该契约条目。"),
							TEXT("被输入源引用"),
							TEXT("未引用"),
							TEXT("如需使用，可从节点库或输入契约面板拖入该条目生成输入源"),
							0, 0, NAME_None, NAME_None, Entry.Name);
					}
				}
			}

			void AppendValidationDiagnostics(const CirrovaAuthoring::FCirrovaDefinitionEditorValidation* Validation)
			{
				if (!Validation)
				{
					return;
				}
				const auto AppendOne = [this](const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic)
				{
					if (Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Info)
					{
						return;
					}
					const FString Key = MakeTargetKey(Diagnostic.Code, Diagnostic);
					if (CoveredKeys.Contains(Key))
					{
						return;
					}
					FCirrovaAssetChecklistItem Item;
					Item.Diagnostic = Diagnostic;
					Item.bError = Diagnostic.IsError();
					Item.bWarning = Diagnostic.Severity == ECirrovaDefinitionDiagnosticSeverity::Warning;
					Item.DisplayText = Diagnostic.Message.IsEmpty()
						? FString::Printf(TEXT("[%s]"), *Diagnostic.Code.ToString())
						: Diagnostic.Message;
					Item.Detail = BuildDetail(Diagnostic);
					Result.Items.Add(MoveTemp(Item));
					CoveredKeys.Add(Key);
				};
				for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Validation->Diagnostics)
				{
					AppendOne(Diagnostic);
				}
				for (const CirrovaAuthoring::FCirrovaAuthoringDiagnostic& Diagnostic : Validation->ModuleGraph.Diagnostics)
				{
					AppendOne(Diagnostic);
				}
			}

			const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot;
			FString AssetPath;
			FCirrovaAssetSettingsAnalysis Result;
			TSet<FString> CoveredKeys;
		};
	}

	bool FCirrovaAssetSettingsAnalysis::HasErrors() const
	{
		return Items.ContainsByPredicate([](const FCirrovaAssetChecklistItem& Item) { return Item.bError; });
	}

	bool FCirrovaAssetSettingsAnalysis::HasWarnings() const
	{
		return Items.ContainsByPredicate([](const FCirrovaAssetChecklistItem& Item) { return Item.bWarning; });
	}

	FCirrovaAssetSettingsAnalysis AnalyzeAssetSettings(
		const CirrovaAuthoring::FCirrovaAuthoringSnapshot& Snapshot,
		const CirrovaAuthoring::FCirrovaDefinitionEditorValidation* Validation,
		const FString& AssetPath
	)
	{
		FAnalyzer Analyzer(Snapshot, AssetPath);
		return Analyzer.Run(Validation);
	}
}
