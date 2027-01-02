using UnrealBuildTool;

public class CirrovaModules : ModuleRules
{
	public CirrovaModules(ReadOnlyTargetRules target) : base(target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		PrivateDependencyModuleNames.Add("Json");

		PublicDependencyModuleNames.AddRange(
			[
				"Core",
				"CoreUObject",
				"Engine",
				"CirrovaSimulation",
				"CirrovaEngine"
			]
		);
	}
}
