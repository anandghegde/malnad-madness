using UnrealBuildTool;

public class MMBikeSimCore : ModuleRules
{
	public MMBikeSimCore(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		CppStandard = CppStandardVersion.Cpp20;
		bEnableUndefinedIdentifierWarnings = false;

		PublicDefinitions.Add("MMBIKESIM_WITH_UE=1");

		// Core is only used by MMBikeSimCoreModule.cpp for IMPLEMENT_MODULE;
		// the 240 Hz physics loop has zero UObject or Chaos dependencies.
		PrivateDependencyModuleNames.Add("Core");
	}
}
