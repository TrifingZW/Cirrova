using UnrealBuildTool;

public class CirrovaTests : ModuleRules
{
	public CirrovaTests(ReadOnlyTargetRules target) : base(target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		// 测试场景各自维护文件内辅助函数与常量；关闭 Unity 避免跨场景匿名命名空间碰撞。
		bUseUnity = false;

		// 测试通过物理后边界头访问少量导出入口（Private/CirrovaPhysicsAdapter.h）。
		PrivateIncludePaths.Add(System.IO.Path.Combine(ModuleDirectory, "..", "Cirrova", "Private"));

		PublicDependencyModuleNames.AddRange(
			[
				"Core",
				"CoreUObject",
				"Engine",
				"Cirrova",
				"CirrovaModules",
				"CirrovaSimulation",
				"CirrovaEngine"
			]
		);

		PrivateDependencyModuleNames.AddRange(
			[
				"Json",
				"PhysicsCore",
				"Chaos"
			]
		);
	}
}
