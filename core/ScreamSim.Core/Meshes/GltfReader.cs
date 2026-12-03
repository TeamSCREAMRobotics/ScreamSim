using System.Text.Json;
using ScreamSim.Core.Geometry;

namespace ScreamSim.Core.Meshes;

public readonly record struct Rgba(float R, float G, float B, float A)
{
    public static readonly Rgba White = new(1, 1, 1, 1);
    /// <summary>Colour quantised to 8 bits per channel, for grouping.</summary>
    public uint Key => ((uint)Q(R) << 24) | ((uint)Q(G) << 16) | ((uint)Q(B) << 8) | Q(A);
    private static byte Q(float v) => (byte)System.Math.Clamp((int)System.Math.Round(v * 255), 0, 255);
}

/// <summary>Triangle soup with a colour per triangle. Positions are xyz triples in metres.</summary>
public sealed class MeshData
{
    public float[] Positions { get; init; } = [];
    public int[] Triangles { get; init; } = [];
    /// <summary>Index into <see cref="Colors"/> for each triangle.</summary>
    public int[] TriColor { get; init; } = [];
    public List<Rgba> Colors { get; init; } = [];

    public int VertexCount => Positions.Length / 3;
    public int TriangleCount => Triangles.Length / 3;

    public Vec3 Vertex(int i) => new(Positions[3 * i], Positions[3 * i + 1], Positions[3 * i + 2]);

    public (Vec3 Min, Vec3 Max) Bounds()
    {
        if (VertexCount == 0) return (Vec3.Zero, Vec3.Zero);
        double x0 = double.MaxValue, y0 = double.MaxValue, z0 = double.MaxValue;
        double x1 = double.MinValue, y1 = double.MinValue, z1 = double.MinValue;
        for (int i = 0; i < Positions.Length; i += 3)
        {
            x0 = System.Math.Min(x0, Positions[i]); x1 = System.Math.Max(x1, Positions[i]);
            y0 = System.Math.Min(y0, Positions[i + 1]); y1 = System.Math.Max(y1, Positions[i + 1]);
            z0 = System.Math.Min(z0, Positions[i + 2]); z1 = System.Math.Max(z1, Positions[i + 2]);
        }
        return (new Vec3(x0, y0, z0), new Vec3(x1, y1, z1));
    }

    /// <summary>Enclosed volume in cubic metres, valid when the surface is closed and consistently wound.</summary>
    public double Volume()
    {
        double v = 0;
        for (int t = 0; t < Triangles.Length; t += 3)
            v += Vertex(Triangles[t]).Dot(Vertex(Triangles[t + 1]).Cross(Vertex(Triangles[t + 2]))) / 6.0;
        return System.Math.Abs(v);
    }
}

/// <summary>
/// Reads triangle geometry and material colours from glTF 2.0: either a .gltf with embedded data-URI
/// buffers (what Onshape's URDF export writes) or a binary .glb. Node transforms are applied.
/// </summary>
public static class GltfReader
{
    private const uint GlbMagic = 0x46546C67, JsonChunk = 0x4E4F534A, BinChunk = 0x004E4942;
    private const int UnsignedByte = 5121, UnsignedShort = 5123, UnsignedInt = 5125;

    public static MeshData Read(Stream stream)
    {
        using var ms = new MemoryStream();
        stream.CopyTo(ms);
        byte[] bytes = ms.GetBuffer();
        int length = (int)ms.Length;

        ReadOnlyMemory<byte> json;
        byte[]? bin = null;
        if (length >= 12 && BitConverter.ToUInt32(bytes, 0) == GlbMagic)
        {
            json = default;
            for (int off = 12; off + 8 <= length;)
            {
                int chunkLength = BitConverter.ToInt32(bytes, off);
                uint type = BitConverter.ToUInt32(bytes, off + 4);
                if (type == JsonChunk) json = bytes.AsMemory(off + 8, chunkLength);
                else if (type == BinChunk) bin = bytes.AsSpan(off + 8, chunkLength).ToArray();
                off += 8 + chunkLength;
            }
        }
        else
        {
            int start = length >= 3 && bytes[0] == 0xEF && bytes[1] == 0xBB && bytes[2] == 0xBF ? 3 : 0;
            json = bytes.AsMemory(start, length - start);
        }

        using var doc = JsonDocument.Parse(json);
        return Extract(doc.RootElement, bin);
    }

    private static MeshData Extract(JsonElement root, byte[]? bin)
    {
        var positions = new List<float>();
        var triangles = new List<int>();
        var triColor = new List<int>();
        var colors = new List<Rgba>();

        if (!root.TryGetProperty("meshes", out var meshesEl) || !root.TryGetProperty("nodes", out var nodesEl))
            return new MeshData();

        var buffers = root.GetProperty("buffers").EnumerateArray().Select(b => DecodeBuffer(b, bin)).ToArray();
        var views = root.GetProperty("bufferViews").EnumerateArray().ToArray();
        var accessors = root.GetProperty("accessors").EnumerateArray().ToArray();
        var meshes = meshesEl.EnumerateArray().ToArray();
        var nodes = nodesEl.EnumerateArray().ToArray();

        // Material index -> colour index. Slot 0 of "extra" is white for primitives without a material.
        var materialColor = new List<int>();
        if (root.TryGetProperty("materials", out var mats))
        {
            foreach (var m in mats.EnumerateArray())
            {
                var c = Rgba.White;
                if (m.TryGetProperty("pbrMetallicRoughness", out var pbr) && pbr.TryGetProperty("baseColorFactor", out var f))
                {
                    var a = f.EnumerateArray().Select(e => e.GetSingle()).ToArray();
                    if (a.Length == 4) c = new Rgba(a[0], a[1], a[2], a[3]);
                }
                materialColor.Add(colors.Count);
                colors.Add(c);
            }
        }
        int white = -1;

        var isChild = new bool[nodes.Length];
        foreach (var n in nodes)
            if (n.TryGetProperty("children", out var kids))
                foreach (var k in kids.EnumerateArray()) isChild[k.GetInt32()] = true;

        var stack = new Stack<(int Node, Pose World)>();
        for (int i = 0; i < nodes.Length; i++)
            if (!isChild[i]) stack.Push((i, Pose.Identity));

        while (stack.Count > 0)
        {
            var (index, parent) = stack.Pop();
            var node = nodes[index];
            var world = parent * LocalTransform(node);
            if (node.TryGetProperty("children", out var kids))
                foreach (var k in kids.EnumerateArray()) stack.Push((k.GetInt32(), world));
            if (!node.TryGetProperty("mesh", out var meshIndex)) continue;

            foreach (var prim in meshes[meshIndex.GetInt32()].GetProperty("primitives").EnumerateArray())
            {
                if (prim.TryGetProperty("mode", out var mode) && mode.GetInt32() != 4) continue; // triangles only
                if (!prim.GetProperty("attributes").TryGetProperty("POSITION", out var posIndex)) continue;

                int color;
                if (prim.TryGetProperty("material", out var matIndex) && matIndex.GetInt32() < materialColor.Count)
                    color = materialColor[matIndex.GetInt32()];
                else
                {
                    if (white < 0) { white = colors.Count; colors.Add(Rgba.White); }
                    color = white;
                }

                var pos = Accessor.From(accessors[posIndex.GetInt32()], views);
                byte[] pb = buffers[pos.Buffer];
                int stride = pos.Stride == 0 ? 12 : pos.Stride;
                int baseVertex = positions.Count / 3;
                bool identity = world == Pose.Identity;
                for (int k = 0; k < pos.Count; k++)
                {
                    int o = pos.Offset + k * stride;
                    float x = BitConverter.ToSingle(pb, o), y = BitConverter.ToSingle(pb, o + 4), z = BitConverter.ToSingle(pb, o + 8);
                    if (!identity)
                    {
                        var p = world.Apply(new Vec3(x, y, z));
                        x = (float)p.X; y = (float)p.Y; z = (float)p.Z;
                    }
                    positions.Add(x); positions.Add(y); positions.Add(z);
                }

                int count;
                Func<int, int> at;
                if (prim.TryGetProperty("indices", out var idxEl))
                {
                    var idx = Accessor.From(accessors[idxEl.GetInt32()], views);
                    byte[] ib = buffers[idx.Buffer];
                    count = idx.Count;
                    at = idx.ComponentType switch
                    {
                        UnsignedInt => t => (int)BitConverter.ToUInt32(ib, idx.Offset + 4 * t),
                        UnsignedShort => t => BitConverter.ToUInt16(ib, idx.Offset + 2 * t),
                        UnsignedByte => t => ib[idx.Offset + t],
                        _ => throw new FormatException($"Unsupported index component type {idx.ComponentType}."),
                    };
                }
                else
                {
                    count = pos.Count;
                    at = t => t;
                }

                for (int t = 0; t + 2 < count; t += 3)
                {
                    triangles.Add(baseVertex + at(t));
                    triangles.Add(baseVertex + at(t + 1));
                    triangles.Add(baseVertex + at(t + 2));
                    triColor.Add(color);
                }
            }
        }

        return new MeshData
        {
            Positions = positions.ToArray(),
            Triangles = triangles.ToArray(),
            TriColor = triColor.ToArray(),
            Colors = colors,
        };
    }

    private static Pose LocalTransform(JsonElement node)
    {
        if (node.TryGetProperty("matrix", out var m))
        {
            var a = m.EnumerateArray().Select(e => e.GetDouble()).ToArray(); // column-major 4x4
            return new Pose(new Mat3(a[0], a[4], a[8], a[1], a[5], a[9], a[2], a[6], a[10]), new Vec3(a[12], a[13], a[14]));
        }

        var t = Vec3.Zero;
        var r = Mat3.Identity;
        if (node.TryGetProperty("translation", out var tr))
            t = Vec3.FromArray(tr.EnumerateArray().Select(e => e.GetDouble()).ToArray());
        if (node.TryGetProperty("rotation", out var rot))
        {
            var q = rot.EnumerateArray().Select(e => e.GetDouble()).ToArray(); // x, y, z, w
            double x = q[0], y = q[1], z = q[2], w = q[3];
            r = new Mat3(
                1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
                2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
                2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y));
        }
        if (node.TryGetProperty("scale", out var sc))
        {
            var s = sc.EnumerateArray().Select(e => e.GetDouble()).ToArray();
            r *= new Mat3(s[0], 0, 0, 0, s[1], 0, 0, 0, s[2]);
        }
        return new Pose(r, t);
    }

    private static byte[] DecodeBuffer(JsonElement buffer, byte[]? bin)
    {
        if (!buffer.TryGetProperty("uri", out var uriEl))
            return bin ?? throw new FormatException("glTF buffer has no uri and the file has no binary chunk.");
        string uri = uriEl.GetString() ?? "";
        int comma = uri.IndexOf(',');
        if (!uri.StartsWith("data:", StringComparison.Ordinal) || comma < 0)
            throw new FormatException("glTF files that reference external .bin buffers are not supported.");
        return Convert.FromBase64String(uri[(comma + 1)..]);
    }

    private readonly record struct Accessor(int Buffer, int Offset, int Stride, int Count, int ComponentType)
    {
        public static Accessor From(JsonElement accessor, JsonElement[] views)
        {
            var view = views[accessor.GetProperty("bufferView").GetInt32()];
            static int Opt(JsonElement e, string name) => e.TryGetProperty(name, out var v) ? v.GetInt32() : 0;
            return new Accessor(
                view.GetProperty("buffer").GetInt32(),
                Opt(view, "byteOffset") + Opt(accessor, "byteOffset"),
                Opt(view, "byteStride"),
                accessor.GetProperty("count").GetInt32(),
                accessor.GetProperty("componentType").GetInt32());
        }
    }
}
