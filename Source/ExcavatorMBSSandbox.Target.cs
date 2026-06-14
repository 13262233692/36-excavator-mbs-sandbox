using UnrealBuildTool;
using System.Collections.Generic;

public class ExcavatorMBSSandboxTarget : TargetRules
{
	public ExcavatorMBSSandboxTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Game;
		DefaultBuildSettings = BuildSettingsVersion.V2;
		IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_3;
		ExtraModuleNames.AddRange(new string[] { "ExcavatorMBSSandbox" });
	}
}
