using ScreamSim.Core.Geometry;
using ScreamSim.Core.Meshes;

namespace ScreamSim.Core.Import;

/// <summary>Geometry facts about one mesh file, in the mesh's own frame.</summary>
public sealed record MeshStats(double VolumeM3, Vec3 Min, Vec3 Max, int Triangles)
{
    public Vec3 Size => Max - Min;
    public Vec3 Center => (Min + Max) / 2;
    public double Diagonal => Size.Length;
}

/// <summary>Triangle count, bounds and enclosed volume of a glTF file.</summary>
public static class GltfStats
{
    public static MeshStats Read(Stream stream) => Of(GltfReader.Read(stream));

    public static MeshStats Of(MeshData mesh)
    {
        var (min, max) = mesh.Bounds();
        return new MeshStats(mesh.Volume(), min, max, mesh.TriangleCount);
    }
}
