using ScreamSim.Core.Import;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Tests;

/// <summary>Locates the repo's fixtures: the Onshape export zip and the 4766 robot.json.</summary>
public static class TestData
{
    public static readonly string RepoRoot = FindRepoRoot();
    public static string CadZip => Path.Combine(RepoRoot, "testdata", "Master Assembly 2 Copy 1.zip");
    public static string RobotJson => Path.Combine(RepoRoot, "robots", "4766-2026", "robot.json");

    public static RobotConfig LoadConfig() => RobotConfig.Load(RobotJson);

    private static string FindRepoRoot()
    {
        for (var dir = new DirectoryInfo(AppContext.BaseDirectory); dir != null; dir = dir.Parent)
            if (Directory.Exists(Path.Combine(dir.FullName, "testdata")) && Directory.Exists(Path.Combine(dir.FullName, "robots")))
                return dir.FullName;
        throw new DirectoryNotFoundException("Could not find the repo root (a folder holding testdata/ and robots/).");
    }
}

/// <summary>Opens the 23 MB export once for all import tests.</summary>
public sealed class CadFixture : IDisposable
{
    public UrdfPackage Package { get; } = UrdfPackage.Open(TestData.CadZip);
    public RobotConfig Config { get; } = TestData.LoadConfig();
    private ImportResult? _result;
    public ImportResult Result => _result ??= ImportPipeline.Run(Package, Config);
    public void Dispose() => Package.Dispose();
}
