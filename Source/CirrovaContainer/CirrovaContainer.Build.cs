using UnrealBuildTool;

public class CirrovaContainer : ModuleRules
{
	public CirrovaContainer(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		PublicDependencyModuleNames.Add("Core");
	}
}
