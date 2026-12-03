using System.Text.RegularExpressions;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Meshes;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Import;

public sealed class BakeOptions
{
    /// <summary>Parts whose bounding-box diagonal is under this are left out: fasteners, shims, clips.</summary>
    public double MinPartDiagonalM { get; init; } = 0.015;
    /// <summary>Triangle target for the whole robot.</summary>
    public int TriangleBudget { get; init; } = 300_000;
    /// <summary>No mesh is decimated below this many triangles, so small parts keep a recognisable shape.</summary>
    public int MinTrianglesPerMesh { get; init; } = 150;
    /// <summary>Optional regular expression on the URDF link name; matching parts are left out.</summary>
    public string? ExcludeLinkPattern { get; init; }
    public IMeshDecimator Decimator { get; init; } = new ClusterDecimator();
}

public sealed record BakedBody(string Body, byte[] Glb, int Parts, int DroppedParts, int SourceTriangles, int Triangles);

public sealed record BakeResult(List<BakedBody> Bodies)
{
    public int SourceTriangles => Bodies.Sum(b => b.SourceTriangles);
    public int Triangles => Bodies.Sum(b => b.Triangles);
    public int Parts => Bodies.Sum(b => b.Parts);
    public int DroppedParts => Bodies.Sum(b => b.DroppedParts);

    /// <summary>Write one .glb per body into the folder, replacing what is there.</summary>
    public void WriteTo(string meshFolder)
    {
        Directory.CreateDirectory(meshFolder);
        foreach (var old in Directory.GetFiles(meshFolder, "*.glb")) File.Delete(old);
        foreach (var b in Bodies) File.WriteAllBytes(Path.Combine(meshFolder, b.Body + ".glb"), b.Glb);
    }
}

/// <summary>
/// Turns a body's hundreds of part meshes into one light .glb: small parts are dropped, each unique
/// source mesh is decimated once against a robot-wide triangle budget, and instances are merged by
/// colour in the body frame.
/// </summary>
public static class MeshBaker
{
    public static BakeResult Bake(UrdfPackage package, RobotModel model, BakeOptions? options = null)
    {
        options ??= new BakeOptions();
        var exclude = options.ExcludeLinkPattern == null
            ? null
            : new Regex(options.ExcludeLinkPattern, RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);

        // Decide which parts survive, and how often each source mesh is used.
        var kept = new Dictionary<string, List<Part>>();
        var dropped = new Dictionary<string, int>();
        var uses = new Dictionary<string, int>(StringComparer.OrdinalIgnoreCase);
        foreach (var body in model.Bodies)
        {
            kept[body.Name] = [];
            dropped[body.Name] = 0;
            foreach (var part in body.Parts)
            {
                var stats = package.Stats(part.MeshFile);
                bool keep = stats != null && stats.Triangles > 0 && stats.Diagonal >= options.MinPartDiagonalM &&
                            (exclude == null || !exclude.IsMatch(part.Link));
                if (!keep) { dropped[body.Name]++; continue; }
                kept[body.Name].Add(part);
                uses[part.MeshFile] = uses.GetValueOrDefault(part.MeshFile) + 1;
            }
        }

        double ratio = SolveRatio(package, uses, options);

        // Decimate each unique mesh once.
        var baked = new Dictionary<string, List<RenderGroup>>(StringComparer.OrdinalIgnoreCase);
        foreach (string file in uses.Keys)
        {
            using var s = package.OpenMesh(file);
            var mesh = MeshOps.Weld(GltfReader.Read(s));
            int target = Target(package.Stats(file)!.Triangles, ratio, options);
            baked[file] = MeshOps.ToRenderGroups(options.Decimator.Decimate(mesh, target));
        }

        var result = new List<BakedBody>();
        foreach (var body in model.Bodies)
        {
            var buckets = new Dictionary<uint, Bucket>();
            int source = 0;
            foreach (var part in kept[body.Name])
            {
                source += package.Stats(part.MeshFile)!.Triangles;
                foreach (var g in baked[part.MeshFile])
                {
                    if (!buckets.TryGetValue(g.Color.Key, out var bucket)) buckets[g.Color.Key] = bucket = new Bucket(g.Color);
                    bucket.Append(g, part.Pose);
                }
            }
            var groups = buckets.Values.Select(b => b.ToGroup()).ToList();
            result.Add(new BakedBody(body.Name, GlbWriter.Write(body.Name, groups), kept[body.Name].Count,
                dropped[body.Name], source, groups.Sum(g => g.TriangleCount)));
        }
        return new BakeResult(result);
    }

    private static int Target(int triangles, double ratio, BakeOptions o) =>
        System.Math.Max(System.Math.Min(triangles, o.MinTrianglesPerMesh), (int)(triangles * ratio));

    /// <summary>The uniform keep-fraction that brings the instanced total to the budget, given the per-mesh floor.</summary>
    private static double SolveRatio(UrdfPackage package, Dictionary<string, int> uses, BakeOptions o)
    {
        long Total(double r) => uses.Sum(u => (long)u.Value * Target(package.Stats(u.Key)!.Triangles, r, o));
        if (Total(1.0) <= o.TriangleBudget) return 1.0;
        double lo = 0, hi = 1;
        for (int i = 0; i < 30; i++)
        {
            double mid = (lo + hi) / 2;
            if (Total(mid) <= o.TriangleBudget) lo = mid; else hi = mid;
        }
        return lo;
    }

    private sealed class Bucket(Rgba color)
    {
        private readonly List<float> _positions = [], _normals = [];
        private readonly List<int> _indices = [];

        public void Append(RenderGroup g, Pose pose)
        {
            int baseVertex = _positions.Count / 3;
            for (int i = 0; i < g.Positions.Length; i += 3)
            {
                var p = pose.Apply(new Vec3(g.Positions[i], g.Positions[i + 1], g.Positions[i + 2]));
                var n = pose.Rotate(new Vec3(g.Normals[i], g.Normals[i + 1], g.Normals[i + 2]));
                _positions.Add((float)p.X); _positions.Add((float)p.Y); _positions.Add((float)p.Z);
                _normals.Add((float)n.X); _normals.Add((float)n.Y); _normals.Add((float)n.Z);
            }
            foreach (int i in g.Indices) _indices.Add(baseVertex + i);
        }

        public RenderGroup ToGroup() => new(color, _positions.ToArray(), _normals.ToArray(), _indices.ToArray());
    }
}
