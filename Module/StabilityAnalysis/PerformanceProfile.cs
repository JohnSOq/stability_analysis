using System.Collections.Concurrent;
using System.Diagnostics;

namespace StabilityAnalysis;

/// <summary>
/// Where a run spends its time. A stage measured with Measure records its wall clock and the CPU time the whole
/// process used meanwhile, so their ratio tells how many cores it kept busy; stages are meant to follow one
/// another, or to nest. Work spread over threads inside a stage is added with AddThreadTime instead: summed over
/// the threads, as a share of what the threads did, not of the wall clock.
/// </summary>
public sealed class PerformanceProfile
{
    private sealed class Stage
    {
        public readonly int Order;
        public long WallTicks, CpuTicks, ThreadTicks, Calls;
        public Stage(int order) => Order = order;
    }

    private readonly ConcurrentDictionary<string, Stage> _stages = new();
    private int _order;

    private Stage Get(string name) => _stages.GetOrAdd(name, _ => new Stage(Interlocked.Increment(ref _order)));

    // The CPU time of the whole process so far, in ticks: straight from the OS on Windows - a Process object for
    // every reading cost more than the stages being measured, measured tens of thousands of times.
    private static long ProcessCpuTicks()
    {
        if (OperatingSystem.IsWindows() && GetProcessTimes(GetCurrentProcess(), out _, out _, out long kernel, out long user))
            return kernel + user; // 100ns units, as TimeSpan ticks
        using var process = Process.GetCurrentProcess();
        return process.TotalProcessorTime.Ticks;
    }

    [System.Runtime.InteropServices.DllImport("kernel32.dll")]
    private static extern IntPtr GetCurrentProcess();

    [System.Runtime.InteropServices.DllImport("kernel32.dll", SetLastError = true)]
    [return: System.Runtime.InteropServices.MarshalAs(System.Runtime.InteropServices.UnmanagedType.Bool)]
    private static extern bool GetProcessTimes(IntPtr process, out long creation, out long exit, out long kernel, out long user);

    /// <summary>Measures a stage until the returned handle is disposed.</summary>
    public IDisposable Measure(string name) => new Scope(Get(name));

    private sealed class Scope : IDisposable
    {
        private readonly Stage _stage;
        private readonly long _wallStart = Stopwatch.GetTimestamp(), _cpuStart = ProcessCpuTicks();
        public Scope(Stage stage) => _stage = stage;

        public void Dispose()
        {
            Interlocked.Add(ref _stage.WallTicks, Stopwatch.GetElapsedTime(_wallStart).Ticks);
            Interlocked.Add(ref _stage.CpuTicks, ProcessCpuTicks() - _cpuStart);
            Interlocked.Increment(ref _stage.Calls);
        }
    }

    /// <summary>Adds a thread's time on a stage, from a Stopwatch.GetTimestamp() taken when it began.</summary>
    public void AddThreadTime(string name, long startTimestamp)
    {
        var stage = Get(name);
        Interlocked.Add(ref stage.ThreadTicks, Stopwatch.GetElapsedTime(startTimestamp).Ticks);
        Interlocked.Increment(ref stage.Calls);
    }

    /// <summary>The stages in the order first met: wall clock, CPU and cores in use, or summed thread time.</summary>
    public string Report()
    {
        var lines = new List<string> { $"{"stage",-34} {"wall s",9} {"cpu s",9} {"cores",6} {"thread s",9} {"calls",8}" };
        int cores = Environment.ProcessorCount;
        foreach (var (name, s) in _stages.OrderBy(kv => kv.Value.Order).Select(kv => (kv.Key, kv.Value)))
        {
            double wall = TimeSpan.FromTicks(s.WallTicks).TotalSeconds, cpu = TimeSpan.FromTicks(s.CpuTicks).TotalSeconds;
            double thread = TimeSpan.FromTicks(s.ThreadTicks).TotalSeconds;
            lines.Add(s.WallTicks > 0
                ? $"{name,-34} {wall,9:F2} {cpu,9:F2} {cpu / wall,6:F1} {"",9} {s.Calls,8}"
                : $"{name,-34} {"",9} {"",9} {"",6} {thread,9:F2} {s.Calls,8}");
        }
        lines.Add($"cores available: {cores}");
        return string.Join(Environment.NewLine, lines);
    }
}
