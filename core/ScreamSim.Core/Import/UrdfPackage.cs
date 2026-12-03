using System.IO.Compression;

namespace ScreamSim.Core.Import;

/// <summary>An Onshape URDF export zip: one .urdf plus a meshes folder. Read in place, never extracted.</summary>
public sealed class UrdfPackage : IDisposable
{
    private readonly ZipArchive _zip;
    private readonly Dictionary<string, ZipArchiveEntry> _meshes = new(StringComparer.OrdinalIgnoreCase);
    private readonly Dictionary<string, MeshStats> _stats = new(StringComparer.OrdinalIgnoreCase);

    public UrdfModel Urdf { get; }
    public IReadOnlyCollection<string> MeshFiles => _meshes.Keys;

    private UrdfPackage(ZipArchive zip)
    {
        _zip = zip;
        ZipArchiveEntry? urdf = null;
        foreach (var e in zip.Entries)
        {
            if (e.Name.EndsWith(".urdf", StringComparison.OrdinalIgnoreCase)) urdf ??= e;
            else if (e.Name.EndsWith(".gltf", StringComparison.OrdinalIgnoreCase)) _meshes[e.Name] = e;
        }
        if (urdf == null) throw new FormatException("The zip contains no .urdf file. Is this an Onshape URDF export?");
        using var s = urdf.Open();
        Urdf = UrdfParser.Parse(s);
    }

    public static UrdfPackage Open(string zipPath) => new(ZipFile.OpenRead(zipPath));

    public bool HasMesh(string file) => _meshes.ContainsKey(file);

    public Stream OpenMesh(string file) => _meshes[file].Open();

    /// <summary>Geometry stats for a mesh file, computed once and cached. Null when the file is missing.</summary>
    public MeshStats? Stats(string file)
    {
        if (_stats.TryGetValue(file, out var cached)) return cached;
        if (!_meshes.TryGetValue(file, out var entry)) return null;
        using var s = entry.Open();
        return _stats[file] = GltfStats.Read(s);
    }

    public void Dispose() => _zip.Dispose();
}
