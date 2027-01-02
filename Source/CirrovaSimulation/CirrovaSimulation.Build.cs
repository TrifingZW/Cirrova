using UnrealBuildTool;

public class CirrovaSimulation : ModuleRules
{
	public CirrovaSimulation(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		PublicDependencyModuleNames.AddRange(
			[
				"Core",
				"CirrovaEngine"
			]
		);
	}
}
