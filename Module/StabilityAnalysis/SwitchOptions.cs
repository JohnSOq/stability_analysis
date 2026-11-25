namespace StabilityAnalysis;

/// <summary>
/// One choice of a point between switches that exclude each other: a ray short of probe depth left out (Unswitched
/// null) or switched to one of the supports it can switch to, or a direct ray (Unswitched) on its own connection or
/// switched to one of the supports it crosses. Every valid support is an option; which one, if any, is up to the
/// deflection it leaves - see ChooseSwitchOptionsByDeflection. A Required ray short of probe depth is not left out,
/// only its support is chosen - see SwitchOptionCantilevers.OptionsToCantilevers.
/// </summary>
internal sealed record SwitchOptions(Cantilever? Unswitched, List<Cantilever> Options, bool Required = false);
