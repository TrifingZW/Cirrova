using UnrealBuildTool;

public class Cirrova : ModuleRules
{
	public Cirrova(ReadOnlyTargetRules target) : base(target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		// 物理后端依赖（Chaos / PhysicsCore）由 UBT 按目标平台补齐。
		SetupModulePhysicsSupport(Target);

		// 载具组件的公开头文件暴露容器类型，容器模块提供端口图与仿真核心。
		PublicDependencyModuleNames.Add("CirrovaContainer");

		// 载具组件的公开配置暴露模块类型，模块包负责命令缓冲、注册表与内置效应器。
		PublicDependencyModuleNames.Add("CirrovaModules");

		PrivateDependencyModuleNames.AddRange(
			[
				"Core",
				"CoreUObject",
				"Engine",

				// 物理仿真纯函数（轮胎、悬挂、防倾杆）。
				"CirrovaEngine",

				// 控制图文档的严格 JSON 读写。
				"Json",

				// 物理线程回调、Chaos 粒子与物理对象查询接口。
				"Chaos",
				"PhysicsCore",
				"ChaosSolverEngine",

				"ChaosVehiclesCore",

				"InputCore",
				"EnhancedInput",

				"GameplayTags"
			]
		);
	}
}
