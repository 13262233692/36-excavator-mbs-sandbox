using UnrealBuildTool;
using System.IO;

public class ExcavatorMBSSandbox : ModuleRules
{
	public ExcavatorMBSSandbox(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		PrivatePCHHeaderFile = "ExcavatorMBSSandbox.h";

		PublicDependencyModuleNames.AddRange(new string[]
		{
			"Core",
			"CoreUObject",
			"Engine",
			"InputCore",
			"PhysicsCore",
			"Chaos",
			"ChaosSolverEngine",
			"GeometryCore"
		});

		PrivateDependencyModuleNames.AddRange(new string[]
		{
			"RenderCore",
			"RHI",
			"Projects"
		});

		PublicIncludePaths.AddRange(new string[]
		{
			Path.Combine(ModuleDirectory, "Math"),
			Path.Combine(ModuleDirectory, "MBS"),
			Path.Combine(ModuleDirectory, "Vehicle"),
			Path.Combine(ModuleDirectory, "Bucket"),
			Path.Combine(ModuleDirectory, "Ore")
		});
	}
}
