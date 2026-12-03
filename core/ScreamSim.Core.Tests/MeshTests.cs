using System.Diagnostics;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Import;
using ScreamSim.Core.Meshes;
using Xunit.Abstractions;

namespace ScreamSim.Core.Tests;

public class MeshOpsTests
{
    /// <summary>A unit cube as 12 triangles with every face carrying its own four vertices, like a CAD export.</summary>
    private static MeshData Cube(int subdivisions = 1)
    {
        var pos = new List<float>();
        var tri = new List<int>();
        void Face(Vec3 o, Vec3 u, Vec3 v)
        {
            int n = subdivisions;
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++)
                {
                    int b = pos.Count / 3;
                    foreach (var p in new[] { o + u * ((double)i / n) + v * ((double)j / n), o + u * ((i + 1.0) / n) + v * ((double)j / n),
                                              o + u * ((i + 1.0) / n) + v * ((j + 1.0) / n), o + u * ((double)i / n) + v * ((j + 1.0) / n) })
                    { pos.Add((float)p.X); pos.Add((float)p.Y); pos.Add((float)p.Z); }
                    tri.AddRange([b, b + 1, b + 2, b, b + 2, b + 3]);
                }
        }
        Vec3 x = new(1, 0, 0), y = new(0, 1, 0), z = new(0, 0, 1), o = Vec3.Zero;
        Face(o, y, x); Face(z, x, y);           // bottom, top
        Face(o, x, z); Face(y, z, x);           // front, back
        Face(o, z, y); Face(x, y, z);           // left, right
        return new MeshData { Positions = pos.ToArray(), Triangles = tri.ToArray(), TriColor = new int[tri.Count / 3], Colors = [Rgba.White] };
    }

    [Fact]
    public void Cube_volume_is_one()
    {
        Assert.Equal(1.0, Cube().Volume(), 6);
        Assert.Equal(1.0, Cube(4).Volume(), 6);
    }

    [Fact]
    public void Weld_merges_the_duplicate_corner_vertices()
    {
        var welded = MeshOps.Weld(Cube());
        Assert.Equal(8, welded.VertexCount);
        Assert.Equal(12, welded.TriangleCount);
        Assert.Equal(1.0, welded.Volume(), 6);
    }

    [Fact]
    public void Crease_normals_keep_cube_edges_sharp()
    {
        var groups = MeshOps.ToRenderGroups(MeshOps.Weld(Cube()));
        var g = Assert.Single(groups);
        Assert.Equal(24, g.Positions.Length / 3);   // each corner split three ways
        for (int i = 0; i < g.Normals.Length; i += 3)
        {
            double len = System.Math.Sqrt(g.Normals[i] * g.Normals[i] + g.Normals[i + 1] * g.Normals[i + 1] + g.Normals[i + 2] * g.Normals[i + 2]);
            Assert.Equal(1, len, 4);
            Assert.Equal(1, System.Math.Max(System.Math.Abs(g.Normals[i]), System.Math.Max(System.Math.Abs(g.Normals[i + 1]), System.Math.Abs(g.Normals[i + 2]))), 4);
        }
    }

    [Fact]
    public void Decimator_meets_the_target_and_keeps_the_shape()
    {
        var dense = MeshOps.Weld(Cube(20));        // 4800 triangles
        Assert.Equal(4800, dense.TriangleCount);
        var light = new ClusterDecimator().Decimate(dense, 600);
        Assert.InRange(light.TriangleCount, 100, 600);
        var (min, max) = light.Bounds();
        Assert.InRange((max - min).Length, 1.5, 1.7321);   // still about a unit cube
        Assert.InRange(light.Volume(), 0.8, 1.0);
    }

    [Fact]
    public void Glb_round_trips_and_is_stored_y_up()
    {
        var groups = MeshOps.ToRenderGroups(MeshOps.Weld(Cube()));
        // Stretch along robot z so the axis conversion is visible.
        var tall = groups.Select(g => g with { Positions = g.Positions.Select((v, i) => i % 3 == 2 ? v * 3 : v).ToArray() }).ToList();
        byte[] glb = GlbWriter.Write("cube", tall);

        var back = GltfReader.Read(new MemoryStream(glb));
        Assert.Equal(12, back.TriangleCount);
        var (min, max) = back.Bounds();
        Assert.Equal(3, max.Y - min.Y, 5);          // robot z became glTF y
        Assert.Equal(1, max.X - min.X, 5);
        Assert.Equal(-1, min.Z, 5);                 // robot y became glTF -z
        Assert.Equal(3.0, back.Volume(), 4);
    }
}

/// <summary>Bakes the real export once and checks the result.</summary>
public sealed class BakeFixture : IDisposable
{
    public CadFixture Cad { get; } = new();
    public BakeResult Result { get; }
    public TimeSpan Elapsed { get; }

    public BakeFixture()
    {
        var model = Cad.Result.Model;
        var sw = Stopwatch.StartNew();
        Result = MeshBaker.Bake(Cad.Package, model);
        Elapsed = sw.Elapsed;
    }

    public void Dispose() => Cad.Dispose();
}

public class BakeTests(BakeFixture bake, ITestOutputHelper output) : IClassFixture<BakeFixture>
{
    [Fact]
    public void Robot_lands_near_the_triangle_budget()
    {
        foreach (var b in bake.Result.Bodies)
            output.WriteLine($"{b.Body,-12} parts={b.Parts,-4} dropped={b.DroppedParts,-4} tris {b.SourceTriangles,9:N0} -> {b.Triangles,7:N0}  glb={b.Glb.Length / 1024.0:F0} KiB");
        output.WriteLine($"total {bake.Result.SourceTriangles:N0} -> {bake.Result.Triangles:N0} in {bake.Elapsed.TotalSeconds:F1} s");


        Assert.True(bake.Result.SourceTriangles > 3_000_000);
        Assert.InRange(bake.Result.Triangles, 100_000, 300_000);
    }

    [Fact]
    public void Small_hardware_is_dropped_but_most_parts_stay()
    {
        Assert.InRange(bake.Result.DroppedParts, 50, 400);
        Assert.True(bake.Result.Parts > 600);
    }

    [Fact]
    public void Every_body_gets_a_readable_glb_of_plausible_size()
    {
        Assert.Equal(5, bake.Result.Bodies.Count);
        foreach (var b in bake.Result.Bodies)
        {
            var mesh = GltfReader.Read(new MemoryStream(b.Glb));
            Assert.Equal(b.Triangles, mesh.TriangleCount);
            var (min, max) = mesh.Bounds();
            double diagonal = (max - min).Length;
            Assert.InRange(diagonal, 0.05, 2.0);
        }

        // Chassis: about bumper-sized in plan, in glTF's y-up frame (x and z horizontal).
        var chassis = GltfReader.Read(new MemoryStream(bake.Result.Bodies.Single(b => b.Body == "chassis").Glb));
        var (cmin, cmax) = chassis.Bounds();
        Assert.InRange(cmax.X - cmin.X, 0.6, 1.1);
        Assert.InRange(cmax.Z - cmin.Z, 0.6, 1.1);
        Assert.InRange(cmax.Y - cmin.Y, 0.3, 1.0);
        Assert.InRange(cmin.Y, -0.01, 0.02);        // the CAD origin is on the floor: wheel treads bottom out at about z = 0
    }

    [Fact]
    public void Mesh_files_are_in_the_link_frame()
    {
        // If the meshes used a different axis convention from the URDF, a part's CAD centre of mass
        // would not sit at the middle of its mesh.
        var cad = bake.Cad.Package;
        foreach (string link in new[] { "first_stage_tube", "bottom_cross_tube", "back_chassis_tube" })
        {
            var l = cad.Urdf.Links[link];
            var stats = cad.Stats(l.Visuals[0].MeshFile)!;
            var center = l.Visuals[0].Origin.Apply(stats.Center);
            Assert.True((center - l.Com).Length < 0.1 * stats.Diagonal, $"{link}: mesh centre {center} vs CAD centre of mass {l.Com}");
        }
    }
}
