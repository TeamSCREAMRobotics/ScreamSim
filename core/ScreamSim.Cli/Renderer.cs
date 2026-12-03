using System.IO.Compression;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Meshes;
using ScreamSim.Core.Model;

/// <summary>
/// A tiny orthographic software renderer, so an imported robot can be checked without opening the
/// app: reads a robot package's baked meshes, poses the bodies at joint zero and writes PNGs.
/// </summary>
internal static class Renderer
{
    private sealed record View(string Name, Vec3 Right, Vec3 Up);

    // Robot frame: x forward, y left, z up.
    private static readonly View[] Views =
    [
        new("iso", new Vec3(0.6, -0.8, 0).Normalized(), new Vec3(0.35, 0.26, 0.9).Normalized()),
        new("side", new Vec3(1, 0, 0), new Vec3(0, 0, 1)),     // from the robot's right
        new("front", new Vec3(0, 1, 0), new Vec3(0, 0, 1)),    // from ahead, looking back
        new("top", new Vec3(0, -1, 0), new Vec3(1, 0, 0)),     // from above, forward is up
    ];

    /// <param name="jointPositions">Body name to joint position (radians or metres); others sit at zero.</param>
    /// <param name="solid">Draw what is solid (the colliders) in place of the CAD.</param>
    public static void RenderPackage(string robotFolder, string outputPrefix, IReadOnlyDictionary<string, double>? jointPositions = null, bool solid = false, int width = 1300, int height = 1000)
    {
        jointPositions ??= new Dictionary<string, double>();
        var model = RobotModel.FromJson(File.ReadAllText(Path.Combine(robotFolder, "model.json")));
        var tris = new List<(Vec3 A, Vec3 B, Vec3 C, Rgba Color)>();
        if (solid)
        {
            // From the CAD in a colour per body; hand-written ones in orange.
            var config = RobotConfig.Load(Path.Combine(robotFolder, "robot.json"));
            var colours = new[] { new Rgba(0.55f, 0.6f, 0.68f, 1), new Rgba(0.3f, 0.65f, 0.35f, 1), new Rgba(0.3f, 0.5f, 0.85f, 1), new Rgba(0.75f, 0.3f, 0.7f, 1), new Rgba(0.8f, 0.75f, 0.25f, 1) };
            var generated = config.Collision.FromCad ? model.Colliders : [];
            foreach (var (c, byHand) in generated.Select(c => (c, false)).Concat(config.Colliders.Select(c => (c, true))))
            {
                var pose = c.PoseAtZero();
                int index = model.Bodies.FindIndex(b => b.Name == c.Body);
                if (index > 0) pose = model.PoseInChassis(c.Body, jointPositions) * model.ZeroPoseInChassis(c.Body).Inverse() * pose;
                var colour = byHand ? new Rgba(0.95f, 0.55f, 0.15f, 1) : colours[Math.Max(index, 0) % colours.Length];
                Vec3 Corner(int k) => pose.Apply(new Vec3(((k & 1) - 0.5) * c.SizeM[0], ((k >> 1 & 1) - 0.5) * c.SizeM[1], ((k >> 2 & 1) - 0.5) * c.SizeM[2]));
                foreach (var (a, b, d, e) in new[] { (0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3) })
                {
                    tris.Add((Corner(a), Corner(b), Corner(d), colour));
                    tris.Add((Corner(a), Corner(d), Corner(e), colour));
                }
            }
        }
        foreach (var body in solid ? [] : model.Bodies)
        {
            string file = Path.Combine(robotFolder, "meshes", body.Name + ".glb");
            if (!File.Exists(file)) continue;
            using var s = File.OpenRead(file);
            var mesh = GltfReader.Read(s);
            var pose = model.PoseInChassis(body.Name, jointPositions);
            // The reader returns glTF y-up coordinates; robot (x, y, z) = glTF (x, -z, y).
            Vec3 P(int i) { var g = mesh.Vertex(i); return pose.Apply(new Vec3(g.X, -g.Z, g.Y)); }
            for (int t = 0; t < mesh.TriangleCount; t++)
                tris.Add((P(mesh.Triangles[3 * t]), P(mesh.Triangles[3 * t + 1]), P(mesh.Triangles[3 * t + 2]), mesh.Colors[mesh.TriColor[t]]));
        }

        foreach (var view in Views)
        {
            string path = $"{outputPrefix}-{view.Name}.png";
            File.WriteAllBytes(path, Png(Draw(tris, view, width, height), width, height));
            Console.WriteLine($"Wrote {path}");
        }
    }

    private static byte[] Draw(List<(Vec3 A, Vec3 B, Vec3 C, Rgba Color)> tris, View view, int w, int h)
    {
        var right = view.Right;
        var up = (view.Up - right * view.Up.Dot(right)).Normalized();
        var toward = right.Cross(up); // points at the camera
        var light = (toward + up * 0.6 + right * 0.3).Normalized();

        double minU = double.MaxValue, maxU = double.MinValue, minV = double.MaxValue, maxV = double.MinValue;
        foreach (var (a, b, c, _) in tris)
            foreach (var p in new[] { a, b, c })
            {
                minU = Math.Min(minU, p.Dot(right)); maxU = Math.Max(maxU, p.Dot(right));
                minV = Math.Min(minV, p.Dot(up)); maxV = Math.Max(maxV, p.Dot(up));
            }
        double scale = 0.94 * Math.Min(w / (maxU - minU), h / (maxV - minV));
        double cu = (minU + maxU) / 2, cv = (minV + maxV) / 2;

        var rgb = new byte[w * h * 3];
        Array.Fill(rgb, (byte)238);
        var depth = new double[w * h];
        Array.Fill(depth, double.MinValue);

        foreach (var (a, b, c, color) in tris)
        {
            var n = (b - a).Cross(c - a).Normalized();
            double shade = 0.35 + 0.65 * Math.Abs(n.Dot(light));
            byte r = (byte)Math.Clamp(color.R * shade * 255, 0, 255), g = (byte)Math.Clamp(color.G * shade * 255, 0, 255), bl = (byte)Math.Clamp(color.B * shade * 255, 0, 255);

            double ax = (a.Dot(right) - cu) * scale + w / 2.0, ay = h / 2.0 - (a.Dot(up) - cv) * scale, az = a.Dot(toward);
            double bx = (b.Dot(right) - cu) * scale + w / 2.0, by = h / 2.0 - (b.Dot(up) - cv) * scale, bz = b.Dot(toward);
            double cx = (c.Dot(right) - cu) * scale + w / 2.0, cy = h / 2.0 - (c.Dot(up) - cv) * scale, cz = c.Dot(toward);
            double area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
            if (Math.Abs(area) < 1e-9) continue;

            int x0 = Math.Max(0, (int)Math.Floor(Math.Min(ax, Math.Min(bx, cx)))), x1 = Math.Min(w - 1, (int)Math.Ceiling(Math.Max(ax, Math.Max(bx, cx))));
            int y0 = Math.Max(0, (int)Math.Floor(Math.Min(ay, Math.Min(by, cy)))), y1 = Math.Min(h - 1, (int)Math.Ceiling(Math.Max(ay, Math.Max(by, cy))));
            for (int y = y0; y <= y1; y++)
                for (int x = x0; x <= x1; x++)
                {
                    double px = x + 0.5, py = y + 0.5;
                    double w0 = ((bx - px) * (cy - py) - (by - py) * (cx - px)) / area;
                    double w1 = ((cx - px) * (ay - py) - (cy - py) * (ax - px)) / area;
                    double w2 = 1 - w0 - w1;
                    if (w0 < 0 || w1 < 0 || w2 < 0) continue;
                    double z = w0 * az + w1 * bz + w2 * cz;
                    int i = y * w + x;
                    if (z <= depth[i]) continue;
                    depth[i] = z;
                    rgb[3 * i] = r; rgb[3 * i + 1] = g; rgb[3 * i + 2] = bl;
                }
        }
        return rgb;
    }

    private static byte[] Png(byte[] rgb, int w, int h)
    {
        using var raw = new MemoryStream();
        using (var z = new ZLibStream(raw, CompressionLevel.Fastest, leaveOpen: true))
            for (int y = 0; y < h; y++)
            {
                z.WriteByte(0); // filter: none
                z.Write(rgb, y * w * 3, w * 3);
            }

        using var png = new MemoryStream();
        png.Write([0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A]);
        var header = new byte[13];
        WriteBe(header, 0, (uint)w); WriteBe(header, 4, (uint)h);
        header[8] = 8; header[9] = 2; // 8-bit RGB
        Chunk(png, "IHDR", header);
        Chunk(png, "IDAT", raw.ToArray());
        Chunk(png, "IEND", []);
        return png.ToArray();
    }

    private static void Chunk(Stream s, string type, byte[] data)
    {
        var len = new byte[4];
        WriteBe(len, 0, (uint)data.Length);
        s.Write(len);
        var body = new byte[4 + data.Length];
        for (int i = 0; i < 4; i++) body[i] = (byte)type[i];
        data.CopyTo(body, 4);
        s.Write(body);
        uint crc = 0xFFFFFFFF;
        foreach (byte b in body)
        {
            crc ^= b;
            for (int k = 0; k < 8; k++) crc = (crc & 1) != 0 ? (crc >> 1) ^ 0xEDB88320 : crc >> 1;
        }
        var c = new byte[4];
        WriteBe(c, 0, ~crc);
        s.Write(c);
    }

    private static void WriteBe(byte[] b, int at, uint v)
    {
        b[at] = (byte)(v >> 24); b[at + 1] = (byte)(v >> 16); b[at + 2] = (byte)(v >> 8); b[at + 3] = (byte)v;
    }
}
