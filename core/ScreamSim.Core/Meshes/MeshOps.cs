using ScreamSim.Core.Geometry;

namespace ScreamSim.Core.Meshes;

/// <summary>Vertices and indices for one colour, ready to draw: positions and normals as xyz triples.</summary>
public sealed record RenderGroup(Rgba Color, float[] Positions, float[] Normals, int[] Indices)
{
    public int TriangleCount => Indices.Length / 3;
}

public interface IMeshDecimator
{
    /// <summary>Return a mesh with roughly <paramref name="targetTriangles"/> triangles or fewer.</summary>
    MeshData Decimate(MeshData welded, int targetTriangles);
}

public static class MeshOps
{
    /// <summary>
    /// Merge vertices closer than the tolerance and drop degenerate triangles. Onshape exports each
    /// CAD face as its own mesh, so shared edges arrive as duplicate vertices.
    /// </summary>
    public static MeshData Weld(MeshData m, double tolerance = 1e-5)
    {
        var map = new Dictionary<(long, long, long), int>();
        var remap = new int[m.VertexCount];
        var positions = new List<float>();
        double inv = 1.0 / tolerance;
        for (int i = 0; i < m.VertexCount; i++)
        {
            float x = m.Positions[3 * i], y = m.Positions[3 * i + 1], z = m.Positions[3 * i + 2];
            var key = ((long)System.Math.Round(x * inv), (long)System.Math.Round(y * inv), (long)System.Math.Round(z * inv));
            if (!map.TryGetValue(key, out int id))
            {
                id = positions.Count / 3;
                map[key] = id;
                positions.Add(x); positions.Add(y); positions.Add(z);
            }
            remap[i] = id;
        }
        return Rebuild(m, positions.ToArray(), remap, dedupe: false);
    }

    /// <summary>Apply a vertex remap, dropping triangles that collapse and optionally exact duplicates.</summary>
    internal static MeshData Rebuild(MeshData m, float[] positions, int[] remap, bool dedupe)
    {
        var tris = new List<int>(m.Triangles.Length);
        var colors = new List<int>(m.TriColor.Length);
        var seen = dedupe ? new HashSet<(int, int, int, int)>() : null;
        for (int t = 0; t < m.TriangleCount; t++)
        {
            int a = remap[m.Triangles[3 * t]], b = remap[m.Triangles[3 * t + 1]], c = remap[m.Triangles[3 * t + 2]];
            if (a == b || b == c || a == c) continue;
            if (seen != null)
            {
                // Sorted key: materials are double sided, so a triangle and its mirror are the same thing.
                int lo = System.Math.Min(a, System.Math.Min(b, c)), hi = System.Math.Max(a, System.Math.Max(b, c));
                int mid = a + b + c - lo - hi;
                if (!seen.Add((lo, mid, hi, m.TriColor[t]))) continue;
            }
            tris.Add(a); tris.Add(b); tris.Add(c);
            colors.Add(m.TriColor[t]);
        }
        return new MeshData { Positions = positions, Triangles = tris.ToArray(), TriColor = colors.ToArray(), Colors = m.Colors };
    }

    /// <summary>
    /// Split a mesh into one drawable group per colour, with normals smoothed across edges flatter
    /// than the crease angle and kept sharp across the rest, so machined parts keep their edges.
    /// </summary>
    public static List<RenderGroup> ToRenderGroups(MeshData m, double creaseDegrees = 40)
    {
        int nt = m.TriangleCount, nv = m.VertexCount;
        var faceNormal = new Vec3[nt]; // area weighted
        var faceUnit = new Vec3[nt];
        for (int t = 0; t < nt; t++)
        {
            var a = m.Vertex(m.Triangles[3 * t]);
            var n = (m.Vertex(m.Triangles[3 * t + 1]) - a).Cross(m.Vertex(m.Triangles[3 * t + 2]) - a);
            faceNormal[t] = n;
            faceUnit[t] = n.Normalized();
        }

        // Triangles around each vertex, in compressed-row form.
        var start = new int[nv + 1];
        foreach (int v in m.Triangles) start[v + 1]++;
        for (int v = 0; v < nv; v++) start[v + 1] += start[v];
        var fill = (int[])start.Clone();
        var incident = new int[m.Triangles.Length];
        for (int t = 0; t < nt; t++)
            for (int k = 0; k < 3; k++) incident[fill[m.Triangles[3 * t + k]]++] = t;

        double cos = System.Math.Cos(creaseDegrees * System.Math.PI / 180);
        var builders = new Dictionary<int, GroupBuilder>();
        for (int t = 0; t < nt; t++)
        {
            if (faceUnit[t] == Vec3.Zero) continue;
            int color = m.TriColor[t];
            if (!builders.TryGetValue(color, out var g)) builders[color] = g = new GroupBuilder();
            for (int k = 0; k < 3; k++)
            {
                int v = m.Triangles[3 * t + k];
                var sum = Vec3.Zero;
                for (int i = start[v]; i < start[v + 1]; i++)
                    if (faceUnit[incident[i]].Dot(faceUnit[t]) > cos) sum += faceNormal[incident[i]];
                var n = sum.Normalized();
                if (n == Vec3.Zero) n = faceUnit[t];
                g.Add(v, m.Vertex(v), n);
            }
        }

        return builders
            .Select(kv => new RenderGroup(m.Colors[kv.Key], kv.Value.Positions.ToArray(), kv.Value.Normals.ToArray(), kv.Value.Indices.ToArray()))
            .ToList();
    }

    private sealed class GroupBuilder
    {
        public readonly List<float> Positions = [], Normals = [];
        public readonly List<int> Indices = [];
        private readonly Dictionary<(int, int, int, int), int> _lookup = [];

        public void Add(int sourceVertex, Vec3 p, Vec3 n)
        {
            var key = (sourceVertex, (int)System.Math.Round(n.X * 64), (int)System.Math.Round(n.Y * 64), (int)System.Math.Round(n.Z * 64));
            if (!_lookup.TryGetValue(key, out int id))
            {
                id = Positions.Count / 3;
                _lookup[key] = id;
                Positions.Add((float)p.X); Positions.Add((float)p.Y); Positions.Add((float)p.Z);
                Normals.Add((float)n.X); Normals.Add((float)n.Y); Normals.Add((float)n.Z);
            }
            Indices.Add(id);
        }
    }
}

/// <summary>
/// Decimation by vertex clustering: snap vertices to a grid, merge each cell to its average and
/// drop the triangles that collapse. Crude next to edge-collapse methods, but it cannot fail on the
/// open, non-manifold surfaces CAD exports are full of, and it is fast.
/// </summary>
public sealed class ClusterDecimator : IMeshDecimator
{
    public MeshData Decimate(MeshData welded, int targetTriangles)
    {
        if (welded.TriangleCount <= targetTriangles) return welded;
        var (min, max) = welded.Bounds();
        double diagonal = (max - min).Length;
        if (diagonal <= 0) return welded;

        // Geometric bisection on cell size for the finest grid that meets the target.
        var size = max - min;
        double lo = diagonal * 1e-4, hi = diagonal / 4;
        var best = Cluster(welded, hi, min, size);
        if (best.TriangleCount > targetTriangles) return best; // coarsest allowed; keep some shape
        for (int i = 0; i < 12; i++)
        {
            double mid = System.Math.Sqrt(lo * hi);
            var attempt = Cluster(welded, mid, min, size);
            if (attempt.TriangleCount <= targetTriangles) { best = attempt; hi = mid; }
            else lo = mid;
            if (best.TriangleCount >= 0.85 * targetTriangles) break;
        }
        return best;
    }

    /// <summary>
    /// Along each axis the cell is capped at just under half the part's extent, so there are always
    /// at least three layers. Without that, the two faces of a plate lying in an axis plane fall into
    /// the same cells and the plate collapses to a zero-thickness sheet.
    /// </summary>
    private static MeshData Cluster(MeshData m, double cell, Vec3 min, Vec3 size)
    {
        var cells = new Dictionary<(int, int, int), int>();
        var remap = new int[m.VertexCount];
        var sums = new List<double>();
        var counts = new List<int>();
        static double Inv(double cell, double extent) => 1.0 / System.Math.Max(System.Math.Min(cell, 0.45 * extent), 1e-9);
        double ix = Inv(cell, size.X), iy = Inv(cell, size.Y), iz = Inv(cell, size.Z);
        for (int i = 0; i < m.VertexCount; i++)
        {
            double x = m.Positions[3 * i], y = m.Positions[3 * i + 1], z = m.Positions[3 * i + 2];
            var key = ((int)((x - min.X) * ix), (int)((y - min.Y) * iy), (int)((z - min.Z) * iz));
            if (!cells.TryGetValue(key, out int id))
            {
                id = counts.Count;
                cells[key] = id;
                sums.Add(0); sums.Add(0); sums.Add(0);
                counts.Add(0);
            }
            sums[3 * id] += x; sums[3 * id + 1] += y; sums[3 * id + 2] += z;
            counts[id]++;
            remap[i] = id;
        }

        var positions = new float[sums.Count];
        for (int id = 0; id < counts.Count; id++)
            for (int k = 0; k < 3; k++) positions[3 * id + k] = (float)(sums[3 * id + k] / counts[id]);
        return MeshOps.Rebuild(m, positions, remap, dedupe: true);
    }
}
