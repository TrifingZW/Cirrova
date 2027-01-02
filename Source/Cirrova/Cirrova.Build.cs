using UnrealBuildTool;

public class Cirrova : ModuleRules
{
	public Cirrova(ReadOnlyTargetRules target) : base(target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		// 物理后端依赖（Chaos / PhysicsCore）由 UBT 按目标平台补齐。
		SetupModulePhysicsSupport(Target);

		// 载具组件的公开头文件暴露运行时句柄类型，仿真模块提供内核与 1D 求解核心。
		PublicDependencyModuleNames.Add("CirrovaSimulation");

		// 载具组件的公开配置暴露模块类型，模块包负责命令缓冲、注册表与内置效应器。
		PublicDependencyModuleNames.Add("CirrovaModules");

		// 公开性能测量类型与纯函数模型（轮胎、悬挂、防倾杆、传动/转向/气动）。
		PublicDependencyModuleNames.Add("CirrovaEngine");

		PrivateDependencyModuleNames.AddRange(
			[
				"Core",
				"CoreUObject",
				"Engine",

				// 模块目录枚举定义资产。
				"AssetRegistry",

				// 模块图/定义快照的严格 JSON 读写。
				"Json",
				// 定义规范快照 JSON 往返（持久化验证）。
				"JsonUtilities",

				// 物理线程回调、Chaos 粒子与物理对象查询接口。
				"Chaos",
				"PhysicsCore",
				"ChaosSolverEngine",

				"ChaosVehiclesCore",

				"InputCore",
				"EnhancedInput",

				"GameplayTags",

				// 载具控件组件（UUserWidget 与视口）：UMG / Slate。
				"UMG",
				"Slate",
				"SlateCore"
			]
		);
	}
}
