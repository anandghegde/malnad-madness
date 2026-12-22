using UnrealBuildTool;

public class MalnadMadness : ModuleRules
{
	public MalnadMadness(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		CppStandard = CppStandardVersion.Cpp20;

		PublicDependencyModuleNames.AddRange(new string[]
		{
			"Core",
			"CoreUObject",
			"Engine",
			"InputCore",
			"MMBikeSimCore",
			"MMBikeSimUE"
		});
	}
}
