using System.Text.Json;

namespace ScreamSim.Core.Meshes;

/// <summary>Writes one mesh, one primitive per colour, as a binary glTF 2.0 file.</summary>
public static class GlbWriter
{
    private const int ArrayBuffer = 34962, ElementArrayBuffer = 34963, Float = 5126, UnsignedInt = 5125;

    /// <param name="zUp">
    /// True when the geometry is in the robot frame (z up). The file then carries a root rotation to
    /// glTF's y-up convention, so robot (x, y, z) appears at glTF (x, z, -y).
    /// </param>
    public static byte[] Write(string name, IReadOnlyList<RenderGroup> groups, bool zUp = true)
    {
        groups = groups.Where(g => g.Indices.Length > 0).ToList();
        using var bin = new MemoryStream();
        var views = new List<(int Offset, int Length, int Target)>();

        int AddView(ReadOnlySpan<byte> data, int target)
        {
            int offset = (int)bin.Length;
            bin.Write(data);
            while (bin.Length % 4 != 0) bin.WriteByte(0);
            views.Add((offset, data.Length, target));
            return views.Count - 1;
        }

        using var jsonStream = new MemoryStream();
        using (var w = new Utf8JsonWriter(jsonStream))
        {
            w.WriteStartObject();
            w.WriteStartObject("asset");
            w.WriteString("version", "2.0");
            w.WriteString("generator", "ScreamSim");
            w.WriteEndObject();
            w.WriteNumber("scene", 0);

            w.WriteStartArray("scenes");
            w.WriteStartObject(); w.WriteStartArray("nodes"); w.WriteNumberValue(0); w.WriteEndArray(); w.WriteEndObject();
            w.WriteEndArray();

            w.WriteStartArray("nodes");
            w.WriteStartObject();
            w.WriteString("name", name);
            if (groups.Count > 0) w.WriteNumber("mesh", 0);
            if (zUp)
            {
                w.WriteStartArray("rotation"); // -90 degrees about x
                w.WriteNumberValue(-0.70710678118654752); w.WriteNumberValue(0); w.WriteNumberValue(0); w.WriteNumberValue(0.70710678118654752);
                w.WriteEndArray();
            }
            w.WriteEndObject();
            w.WriteEndArray();

            if (groups.Count > 0)
            {
                w.WriteStartArray("materials");
                foreach (var g in groups)
                {
                    w.WriteStartObject();
                    w.WriteStartObject("pbrMetallicRoughness");
                    w.WriteStartArray("baseColorFactor");
                    w.WriteNumberValue(g.Color.R); w.WriteNumberValue(g.Color.G); w.WriteNumberValue(g.Color.B); w.WriteNumberValue(g.Color.A);
                    w.WriteEndArray();
                    w.WriteNumber("metallicFactor", 0.1);
                    w.WriteNumber("roughnessFactor", 0.6);
                    w.WriteEndObject();
                    w.WriteBoolean("doubleSided", true);
                    if (g.Color.A < 0.999f) w.WriteString("alphaMode", "BLEND");
                    w.WriteEndObject();
                }
                w.WriteEndArray();

                // Three accessors per group: position, normal, indices. Accessor i uses buffer view i.
                var accessors = new List<Action>();
                w.WriteStartArray("meshes");
                w.WriteStartObject();
                w.WriteString("name", name);
                w.WriteStartArray("primitives");
                for (int i = 0; i < groups.Count; i++)
                {
                    var g = groups[i];
                    int pos = AddView(System.Runtime.InteropServices.MemoryMarshal.AsBytes<float>(g.Positions), ArrayBuffer);
                    int nrm = AddView(System.Runtime.InteropServices.MemoryMarshal.AsBytes<float>(g.Normals), ArrayBuffer);
                    int idx = AddView(System.Runtime.InteropServices.MemoryMarshal.AsBytes<int>(g.Indices), ElementArrayBuffer);

                    accessors.Add(() => WriteVec3Accessor(w, pos, g.Positions, withBounds: true));
                    accessors.Add(() => WriteVec3Accessor(w, nrm, g.Normals, withBounds: false));
                    accessors.Add(() =>
                    {
                        w.WriteStartObject();
                        w.WriteNumber("bufferView", idx);
                        w.WriteNumber("componentType", UnsignedInt);
                        w.WriteNumber("count", g.Indices.Length);
                        w.WriteString("type", "SCALAR");
                        w.WriteEndObject();
                    });

                    w.WriteStartObject();
                    w.WriteStartObject("attributes");
                    w.WriteNumber("POSITION", pos);
                    w.WriteNumber("NORMAL", nrm);
                    w.WriteEndObject();
                    w.WriteNumber("indices", idx);
                    w.WriteNumber("material", i);
                    w.WriteEndObject();
                }
                w.WriteEndArray();
                w.WriteEndObject();
                w.WriteEndArray();

                w.WriteStartArray("accessors");
                foreach (var write in accessors) write();
                w.WriteEndArray();

                w.WriteStartArray("bufferViews");
                foreach (var (offset, length, target) in views)
                {
                    w.WriteStartObject();
                    w.WriteNumber("buffer", 0);
                    w.WriteNumber("byteOffset", offset);
                    w.WriteNumber("byteLength", length);
                    w.WriteNumber("target", target);
                    w.WriteEndObject();
                }
                w.WriteEndArray();

                w.WriteStartArray("buffers");
                w.WriteStartObject(); w.WriteNumber("byteLength", bin.Length); w.WriteEndObject();
                w.WriteEndArray();
            }
            w.WriteEndObject();
        }
        while (jsonStream.Length % 4 != 0) jsonStream.WriteByte((byte)' ');

        bool hasBin = bin.Length > 0;
        int total = 12 + 8 + (int)jsonStream.Length + (hasBin ? 8 + (int)bin.Length : 0);
        using var output = new MemoryStream(total);
        using (var bw = new BinaryWriter(output, System.Text.Encoding.UTF8, leaveOpen: true))
        {
            bw.Write(0x46546C67u); // "glTF"
            bw.Write(2u);
            bw.Write((uint)total);
            bw.Write((uint)jsonStream.Length);
            bw.Write(0x4E4F534Au); // "JSON"
            bw.Write(jsonStream.GetBuffer(), 0, (int)jsonStream.Length);
            if (hasBin)
            {
                bw.Write((uint)bin.Length);
                bw.Write(0x004E4942u); // "BIN\0"
                bw.Write(bin.GetBuffer(), 0, (int)bin.Length);
            }
        }
        return output.ToArray();
    }

    private static void WriteVec3Accessor(Utf8JsonWriter w, int view, float[] data, bool withBounds)
    {
        w.WriteStartObject();
        w.WriteNumber("bufferView", view);
        w.WriteNumber("componentType", Float);
        w.WriteNumber("count", data.Length / 3);
        w.WriteString("type", "VEC3");
        if (withBounds)
        {
            var min = new[] { float.MaxValue, float.MaxValue, float.MaxValue };
            var max = new[] { float.MinValue, float.MinValue, float.MinValue };
            for (int i = 0; i < data.Length; i++)
            {
                min[i % 3] = System.Math.Min(min[i % 3], data[i]);
                max[i % 3] = System.Math.Max(max[i % 3], data[i]);
            }
            w.WriteStartArray("min"); foreach (float v in min) w.WriteNumberValue(v); w.WriteEndArray();
            w.WriteStartArray("max"); foreach (float v in max) w.WriteNumberValue(v); w.WriteEndArray();
        }
        w.WriteEndObject();
    }
}
