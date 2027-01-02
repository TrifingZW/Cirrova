using UnrealBuildTool;

public class CirrovaEditor : ModuleRules
{
	public CirrovaEditor(ReadOnlyTargetRules target) : base(target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		PublicDependencyModuleNames.AddRange(
			[
				"Core",
				"CoreUObject",
				"Engine",
				"Cirrova",
				"CirrovaModules"
			]
		);

		PrivateDependencyModuleNames.AddRange(
			[
				"UnrealEd",
				"AssetTools",
				"AssetDefinition",
				"AssetRegistry",
				"DataValidation",
				"PropertyEditor",
				"Slate",
				"SlateCore",
				"InputCore",
				"Json",
				"JsonUtilities",
				"GraphEditor",
				"ToolMenus",
				"CirrovaSimulation"
			]
		);
	}
}
