using ScreamSim.Core.Geometry;
using ScreamSim.Core.Meshes;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Import;

/// <summary>An axis-aligned box: where a space is kept open, or a solid piece that was found.</summary>
public readonly record struct Aabb(Vec3 Min, Vec3 Max)
{
    public Vec3 Center => (Min + Max) / 2;
    public Vec3 Size => Max - Min;
    public bool Contains(Vec3 p) => p.X >= Min.X && p.X <= Max.X && p.Y >= Min.Y && p.Y <= Max.Y && p.Z >= Min.Z && p.Z <= Max.Z;
}

public sealed class ShellOptions
{
    /// <summary>Direction the shape is sliced across: 0 x, 1 y, 2 z. Null picks the thinnest, so a plate keeps its outline.</summary>
    public int? Axis { get; init; }
    /// <summary>Grid spacing within a slice, metres. Null scales with the shape, 1.5 to 4 mm.</summary>
    public double? CellM { get; init; }
    /// <summary>Thickness of a slice, metres.</summary>
    public double SliceM { get; init; } = 0.02;
    /// <summary>Geometry below this height is ignored: wheels meet the floor, the solid outline does not.</summary>
    public double FloorM { get; init; } = double.NegativeInfinity;
    /// <summary>
    /// Sliced across z, everything from the floor up to this height is one slab with the outline of
    /// all of it seen from above, and a flat top: the frame, bumpers and deck.
    /// </summary>
    public double? SlabTopM { get; init; }
    /// <summary>Spaces left empty whatever geometry is in them.</summary>
    public List<Aabb> Open { get; init; } = [];
    /// <summary>Pieces smaller than this many cells in a slice are dropped.</summary>
    public int MinCells { get; init; } = 12;
}

/// <summary>
/// Works out what is solid from the CAD itself. Each body is cut into slices; in each slice the
/// outline of the geometry is filled in and broken into rectangles, which become boxes whose faces
/// are moved onto the real surfaces. The result follows the outside of the robot — bumpers with
/// their cutouts, arms, hooks — and ignores what is hidden inside.
/// </summary>
public static class CollisionBuilder
{
    public static List<ColliderConfig> Build(UrdfPackage package, RobotModel model, RobotConfig config, double minPartDiagonalM = 0.015)
    {
        var result = new List<ColliderConfig>();
        var settings = config.Collision;
        if (!settings.FromCad) return result;

        var open = OpenSpaces(config);
        var walkers = Walkers(package, model, minPartDiagonalM);
        Action<Action<Vec3, Vec3, Vec3>> Walker(Body body) => walkers[model.Bodies.IndexOf(body)];
        return Build(model, config, settings, open, Walker);
    }

    /// <summary>For each body, a way to walk its triangles in the robot frame with every joint at zero. Meshes are read once between them.</summary>
    public static List<Action<Action<Vec3, Vec3, Vec3>>> Walkers(UrdfPackage package, RobotModel model, double minPartDiagonalM = 0.015)
    {
        var meshes = new Dictionary<string, MeshData?>(StringComparer.OrdinalIgnoreCase);
        MeshData? Mesh(string file)
        {
            if (meshes.TryGetValue(file, out var cached)) return cached;
            MeshData? mesh = null;
            if (package.Stats(file) is { Triangles: > 0 } stats && stats.Diagonal >= minPartDiagonalM)
            {
                using var s = package.OpenMesh(file);
                mesh = GltfReader.Read(s);
            }
            return meshes[file] = mesh;
        }

        return model.Bodies.Select(Walker).ToList();

        Action<Action<Vec3, Vec3, Vec3>> Walker(Body body)
        {
            var bodyPose = model.ZeroPoseInChassis(body.Name);
            return emit =>
            {
                foreach (var part in body.Parts)
                {
                    if (Mesh(part.MeshFile) is not { } mesh) continue;
                    var pose = bodyPose * part.Pose;
                    for (int t = 0; t < mesh.Triangles.Length; t += 3)
                        emit(pose.Apply(mesh.Vertex(mesh.Triangles[t])), pose.Apply(mesh.Vertex(mesh.Triangles[t + 1])), pose.Apply(mesh.Vertex(mesh.Triangles[t + 2])));
                }
            };
        }
    }

    private static List<ColliderConfig> Build(RobotModel model, RobotConfig config, CollisionConfig settings, List<Aabb> open, Func<Body, Action<Action<Vec3, Vec3, Vec3>>> Walker)
    {
        var result = new List<ColliderConfig>();
        foreach (var body in model.Bodies)
        {
            var Triangles = Walker(body);
            bool chassis = body.Parent == null;
            var boxes = Boxes(Triangles, new ShellOptions
            {
                Axis = chassis ? 2 : null,
                SlabTopM = chassis ? config.Chassis.DeckHeightM : null,
                FloorM = settings.FloorM,
                SliceM = settings.SliceM,
                CellM = settings.CellM,
                Open = open,
            });
            int n = 0;
            foreach (var b in boxes)
                result.Add(new ColliderConfig
                {
                    Name = $"cad {body.Name} {++n}",
                    Body = chassis ? "" : body.Name,
                    CenterM = Round(b.Center),
                    SizeM = Round(b.Size),
                });
        }

        // Inside the hopper, what holds the pieces: everything a piece cannot get into.
        if (settings.PieceDiameterM is > 0 and var diameter && HopperSpace(config) is { } hopper)
        {
            double radius = diameter / 2 * (1 - settings.PieceSqueeze);
            // An intake's zone counts as full, and as part of whatever the intake rides on.
            var plugs = config.Intakes.Select(i => (new Aabb(
                    new Vec3(i.CenterM[0] - i.SizeM[0] / 2, i.CenterM[1] - i.SizeM[1] / 2, i.CenterM[2] - i.SizeM[2] / 2),
                    new Vec3(i.CenterM[0] + i.SizeM[0] / 2, i.CenterM[1] + i.SizeM[1] / 2, i.CenterM[2] + i.SizeM[2] / 2)),
                Math.Max(0, model.Bodies.FindIndex(b => b.Name == i.Requires?.Mechanism)))).ToList();
            int intakePlugs = plugs.Count;
            // So does the mouth of a shooter: a piece that drops into it from above is thrown out by the wheel, not left sitting there.
            plugs.AddRange(config.Shooters.Select(s => (new Aabb(
                new Vec3(s.ExitM[0] - diameter / 2, s.ExitM[1] - diameter / 2, s.ExitM[2] - diameter / 2),
                new Vec3(s.ExitM[0] + diameter / 2, s.ExitM[1] + diameter / 2, s.ExitM[2] + diameter / 2)), 0)));
            if (PieceSpace.Solve(model.Bodies.Select(Walker).ToList(), radius, plugs: plugs) is { } grid)
                for (int b = 0; b < model.Bodies.Count; b++)
                {
                    int n = 0;
                    var boxes = PieceSpace.Boxes(grid, b, hopper);
                    // The top of an intake's zone is a floor to the pieces above it, thin enough that a piece on the carpet still passes under.
                    foreach (var (zone, owner) in plugs.Take(intakePlugs).Where(p => p.Item2 == b))
                    {
                        double thick = Math.Clamp(zone.Max.Z - diameter, 0.005, 0.02);
                        // Kept in from the zone's edges: it has only to cover the opening, and the real floor carries it from there.
                        const double inset = 0.02;
                        var lid = new Aabb(
                            new Vec3(Math.Max(zone.Min.X + inset, hopper.Min.X), Math.Max(zone.Min.Y + inset, hopper.Min.Y), zone.Max.Z - thick),
                            new Vec3(Math.Min(zone.Max.X - inset, hopper.Max.X), Math.Min(zone.Max.Y - inset, hopper.Max.Y), Math.Max(zone.Max.Z, hopper.Min.Z)));
                        if (lid.Max.X > lid.Min.X && lid.Max.Y > lid.Min.Y) boxes.AddRange(PieceSpace.Boxes(grid, b, lid));
                    }
                    foreach (var box in boxes)
                        result.Add(new ColliderConfig
                        {
                            Name = $"cad inside {model.Bodies[b].Name} {++n}",
                            Body = b == 0 ? "" : model.Bodies[b].Name,
                            CenterM = Round(box.Center),
                            SizeM = Round(box.Size),
                        });
                }
        }
        return result;
    }

    /// <summary>
    /// The hopper from its floor (the deck) up, when the robot has one. The hopper's box in
    /// robot.json is where the centre of a held piece can be; what holds the pieces is half a piece
    /// further out, so when the piece's size is known the space reaches that far and a little more.
    /// </summary>
    public static Aabb? HopperSpace(RobotConfig config)
    {
        if (config.Hopper.Capacity <= 1) return null;
        double[] c = config.Hopper.CenterM, s = config.Hopper.SizeM;
        double out_ = config.Collision.PieceDiameterM is > 0 and var d ? d / 2 + 0.02 : 0;
        return new Aabb(new Vec3(c[0] - s[0] / 2 - out_, c[1] - s[1] / 2 - out_, config.Chassis.DeckHeightM), new Vec3(c[0] + s[0] / 2 + out_, c[1] + s[1] / 2 + out_, c[2] + s[2] / 2));
    }

    /// <summary>The spaces the simulator fills with game pieces itself, which hand-written colliders describe.</summary>
    public static List<Aabb> OpenSpaces(RobotConfig config)
    {
        var open = new List<Aabb>();
        if (!config.Collision.KeepPieceSpacesOpen) return open;
        static Aabb Box(double[] c, double[] s) => new(
            new Vec3(c[0] - s[0] / 2, c[1] - s[1] / 2, c[2] - s[2] / 2), new Vec3(c[0] + s[0] / 2, c[1] + s[1] / 2, c[2] + s[2] / 2));
        if (HopperSpace(config) is { } hopper) open.Add(hopper);
        open.AddRange(config.Intakes.Select(i => Box(i.CenterM, i.SizeM)));
        return open;
    }

    private static double[] Round(Vec3 v) => [System.Math.Round(v.X, 4), System.Math.Round(v.Y, 4), System.Math.Round(v.Z, 4)];

    private static double Get(Vec3 v, int axis) => axis == 0 ? v.X : axis == 1 ? v.Y : v.Z;

    /// <summary>The solid boxes for one rigid shape, given a way to walk its triangles (which is done twice).</summary>
    public static List<Aabb> Boxes(Action<Action<Vec3, Vec3, Vec3>> triangles, ShellOptions o)
    {
        // How big is it?
        double[] lo = [double.MaxValue, double.MaxValue, double.MaxValue], hi = [double.MinValue, double.MinValue, double.MinValue];
        var facing = new double[3];     // how much surface faces along each axis
        triangles((a, b, c) =>
        {
            var normal = (b - a).Cross(c - a);
            facing[0] += System.Math.Abs(normal.X); facing[1] += System.Math.Abs(normal.Y); facing[2] += System.Math.Abs(normal.Z);
            foreach (var p in new[] { a, b, c })
                for (int k = 0; k < 3; k++)
                {
                    double v = Get(p, k);
                    if (v < lo[k]) lo[k] = v;
                    if (v > hi[k]) hi[k] = v;
                }
        });
        lo[2] = System.Math.Max(lo[2], o.FloorM);
        if (hi[0] <= lo[0] || hi[1] <= lo[1] || hi[2] <= lo[2]) return [];

        int w = o.Axis ?? Flattest(lo, hi, facing), u = (w + 1) % 3, v2 = (w + 2) % 3;
        double longest = System.Math.Max(hi[0] - lo[0], System.Math.Max(hi[1] - lo[1], hi[2] - lo[2]));
        double cell = o.CellM ?? System.Math.Clamp(longest / 150, 0.0015, 0.004);
        // One empty cell all round, so the outside is connected.
        double u0 = lo[u] - cell, v0 = lo[v2] - cell;
        int nu = (int)System.Math.Ceiling((hi[u] - lo[u]) / cell) + 2, nv = (int)System.Math.Ceiling((hi[v2] - lo[v2]) / cell) + 2;

        // A small part gets thinner slices, so that it keeps its shape.
        double thickness = System.Math.Clamp(longest / 40, cell, System.Math.Max(cell, o.SliceM));
        // Slice boundaries: planes that must be respected, with even slices between them.
        var planes = new SortedSet<double> { lo[w], hi[w] };
        var hard = new HashSet<double>();
        bool slab = w == 2 && o.SlabTopM is { } top && top > lo[2] + 1e-6;
        // The slab is the frame and bumpers: it stays whole, whatever spaces are kept open around it.
        double slabTop = slab ? o.SlabTopM!.Value : double.NegativeInfinity;
        void Plane(double at) { if (at > lo[w] + 1e-6 && at < hi[w] - 1e-6 && (!slab || at >= slabTop)) { planes.Add(at); hard.Add(at); } }
        if (slab) { Plane(slabTop); hard.Add(lo[2]); }
        foreach (var box in o.Open) { Plane(Get(box.Min, w)); Plane(Get(box.Max, w)); }
        var bounds = new List<double>();
        var sliver = new HashSet<double>();     // slices that start here are a thin leftover between two such planes
        double? previous = null;
        foreach (double at in planes)
        {
            if (previous is { } from)
            {
                bool whole = at <= slabTop + 1e-9;
                int pieces = whole ? 1 : System.Math.Max(1, (int)System.Math.Ceiling((at - from) / thickness - 1e-6));
                if (!whole && hard.Contains(from) && hard.Contains(at) && at - from < thickness / 2) sliver.Add(from);
                for (int k = 0; k < pieces; k++) bounds.Add(from + (at - from) * k / pieces);
            }
            previous = at;
        }
        bounds.Add(hi[w]);
        int ns = bounds.Count - 1;

        // Scatter points over every triangle and note which cells they land in, and where in the cell.
        var hit = new bool[ns][];
        var extent = new float[ns][];   // per cell: least and greatest u, v and w of the points in it
        double step = cell / 2;
        triangles((a, b, c) =>
        {
            double edge = System.Math.Max((a - b).Length, System.Math.Max((b - c).Length, (c - a).Length));
            int n = System.Math.Max(1, (int)System.Math.Ceiling(edge / step));
            for (int i = 0; i <= n; i++)
                for (int j = 0; j <= n - i; j++)
                {
                    var p = a * ((double)i / n) + b * ((double)j / n) + c * ((double)(n - i - j) / n);
                    double pw = Get(p, w);
                    if (p.Z < o.FloorM || pw < lo[w] || pw > hi[w]) continue;
                    bool inOpen = false;
                    if (p.Z >= slabTop) foreach (var box in o.Open) if (box.Contains(p)) { inOpen = true; break; }
                    if (inOpen) continue;
                    int s = bounds.BinarySearch(pw);
                    if (s < 0) s = ~s - 1;
                    s = System.Math.Clamp(s, 0, ns - 1);
                    double pu = Get(p, u), pv = Get(p, v2);
                    int iu = System.Math.Clamp((int)((pu - u0) / cell), 0, nu - 1), iv = System.Math.Clamp((int)((pv - v0) / cell), 0, nv - 1);
                    int at = iv * nu + iu;
                    hit[s] ??= new bool[nu * nv];
                    extent[s] ??= new float[nu * nv * 6];
                    var e = extent[s];
                    if (!hit[s][at])
                    {
                        hit[s][at] = true;
                        e[at * 6] = e[at * 6 + 1] = (float)pu; e[at * 6 + 2] = e[at * 6 + 3] = (float)pv; e[at * 6 + 4] = e[at * 6 + 5] = (float)pw;
                        continue;
                    }
                    if (pu < e[at * 6]) e[at * 6] = (float)pu; else if (pu > e[at * 6 + 1]) e[at * 6 + 1] = (float)pu;
                    if (pv < e[at * 6 + 2]) e[at * 6 + 2] = (float)pv; else if (pv > e[at * 6 + 3]) e[at * 6 + 3] = (float)pv;
                    if (pw < e[at * 6 + 4]) e[at * 6 + 4] = (float)pw; else if (pw > e[at * 6 + 5]) e[at * 6 + 5] = (float)pw;
                }
        });

        // In each slice, whatever the outside cannot reach is solid.
        var solid = new bool[ns][];
        var slices = new List<(int I0, int J0, int I1, int J1)>[ns];
        for (int s = 0; s < ns; s++)
        {
            slices[s] = [];
            if (hit[s] == null || sliver.Contains(bounds[s])) { solid[s] = null!; hit[s] = null!; continue; }
            solid[s] = Fill(hit[s], nu, nv);
            double mid = (bounds[s] + bounds[s + 1]) / 2;
            var at = new double[3];
            for (int j = 0; j < nv; j++)
                for (int i = 0; i < nu; i++)
                {
                    if (!solid[s][j * nu + i]) continue;
                    at[u] = u0 + (i + 0.5) * cell; at[v2] = v0 + (j + 0.5) * cell; at[w] = mid;
                    var centre = new Vec3(at[0], at[1], at[2]);
                    if (centre.Z < o.FloorM) { solid[s][j * nu + i] = false; continue; }
                    if (centre.Z >= slabTop) foreach (var box in o.Open) if (box.Contains(centre)) { solid[s][j * nu + i] = false; break; }
                }
            slices[s] = Rectangles(solid[s], nu, nv, o.MinCells);
        }

        // Join a rectangle to the same rectangle in the next slice, then set each face on the real surface.
        var result = new List<Aabb>();
        var running = new Dictionary<(int, int, int, int), int>();
        void Close((int I0, int J0, int I1, int J1) r, int s0, int s1)
        {
            bool Free(int s, int i, int j) => s < 0 || s >= ns || solid[s] == null || i < 0 || i >= nu || j < 0 || j >= nv || !solid[s][j * nu + i];
            // A face keeps to the grid where more solid lies beyond it; where it is the outside, it moves to the outermost point.
            double Face(int which, double grid, Func<int, int, int, (int S, int I, int J)> beyond)
            {
                int total = 0, free = 0;
                double best = which % 2 == 0 ? double.MaxValue : double.MinValue;
                bool alongW = which >= 4;
                for (int s = alongW ? (which == 4 ? s0 : s1) : s0; s <= (alongW ? (which == 4 ? s0 : s1) : s1); s++)
                    for (int j = which == 2 ? r.J0 : which == 3 ? r.J1 : r.J0; j <= (which == 2 ? r.J0 : r.J1); j++)
                        for (int i = which == 0 ? r.I0 : which == 1 ? r.I1 : r.I0; i <= (which == 0 ? r.I0 : r.I1); i++)
                        {
                            total++;
                            var (bs, bi, bj) = beyond(s, i, j);
                            if (Free(bs, bi, bj)) free++;
                            if (hit[s] == null || !hit[s][j * nu + i]) continue;
                            double e = extent[s][(j * nu + i) * 6 + which];
                            best = which % 2 == 0 ? System.Math.Min(best, e) : System.Math.Max(best, e);
                        }
                return free >= 0.9 * total && best is > double.MinValue and < double.MaxValue ? best : grid;
            }
            var min = new double[3];
            var max = new double[3];
            min[u] = Face(0, u0 + r.I0 * cell, (s, i, j) => (s, i - 1, j));
            max[u] = Face(1, u0 + (r.I1 + 1) * cell, (s, i, j) => (s, i + 1, j));
            min[v2] = Face(2, v0 + r.J0 * cell, (s, i, j) => (s, i, j - 1));
            max[v2] = Face(3, v0 + (r.J1 + 1) * cell, (s, i, j) => (s, i, j + 1));
            min[w] = hard.Contains(bounds[s0]) ? bounds[s0] : Face(4, bounds[s0], (s, i, j) => (s - 1, i, j));
            max[w] = hard.Contains(bounds[s1 + 1]) ? bounds[s1 + 1] : Face(5, bounds[s1 + 1], (s, i, j) => (s + 1, i, j));
            if (max[0] - min[0] < 1e-3 || max[1] - min[1] < 1e-3 || max[2] - min[2] < 1e-3) return;    // thinner than anything real
            result.Add(new Aabb(new Vec3(min[0], min[1], min[2]), new Vec3(max[0], max[1], max[2])));
        }
        for (int s = 0; s <= ns; s++)
        {
            var next = new Dictionary<(int, int, int, int), int>();
            if (s < ns)
                foreach (var r in slices[s])
                    next[r] = running.Remove(r, out int since) ? since : s;
            foreach (var (r, since) in running) Close(r, since, s - 1);
            running = next;
        }
        return result;
    }

    /// <summary>
    /// The direction to slice across. A shape that is clearly flat, or most of whose surface faces
    /// one way (a plate with a shaft through it), is cut across that direction so the plate keeps
    /// its outline; anything else is cut in level slices.
    /// </summary>
    private static int Flattest(double[] lo, double[] hi, double[] facing)
    {
        var size = new[] { hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2] };
        int thin = size[0] <= size[1] && size[0] <= size[2] ? 0 : size[1] <= size[2] ? 1 : 2;
        if (size[thin] < 0.35 * size.OrderBy(x => x).ElementAt(1)) return thin;
        int most = facing[0] >= facing[1] && facing[0] >= facing[2] ? 0 : facing[1] >= facing[2] ? 1 : 2;
        return facing[most] > 0.5 * facing.Sum() ? most : 2;
    }

    /// <summary>Cells the outside cannot reach without crossing an occupied cell.</summary>
    private static bool[] Fill(bool[] hit, int nu, int nv)
    {
        var outside = new bool[hit.Length];
        var stack = new Stack<int>();
        void Try(int i, int j)
        {
            if (i < 0 || j < 0 || i >= nu || j >= nv) return;
            int at = j * nu + i;
            if (hit[at] || outside[at]) return;
            outside[at] = true;
            stack.Push(at);
        }
        for (int i = 0; i < nu; i++) { Try(i, 0); Try(i, nv - 1); }
        for (int j = 0; j < nv; j++) { Try(0, j); Try(nu - 1, j); }
        while (stack.Count > 0)
        {
            int at = stack.Pop(), i = at % nu, j = at / nu;
            Try(i - 1, j); Try(i + 1, j); Try(i, j - 1); Try(i, j + 1);
        }
        var solid = new bool[hit.Length];
        for (int k = 0; k < solid.Length; k++) solid[k] = !outside[k];
        return solid;
    }

    /// <summary>Covers the solid cells with rectangles, largest first, until what is left is too small to matter.</summary>
    internal static List<(int I0, int J0, int I1, int J1)> Rectangles(bool[] solid, int nu, int nv, int minCells)
    {
        var left = (bool[])solid.Clone();
        var result = new List<(int, int, int, int)>();
        var height = new int[nu];
        var stack = new Stack<int>();
        while (true)
        {
            Array.Clear(height);
            int best = 0;
            (int I0, int J0, int I1, int J1) rect = default;
            for (int j = 0; j < nv; j++)
            {
                for (int i = 0; i < nu; i++) height[i] = left[j * nu + i] ? height[i] + 1 : 0;
                // Largest rectangle under this row's histogram.
                stack.Clear();
                for (int i = 0; i <= nu; i++)
                {
                    int h = i < nu ? height[i] : 0;
                    while (stack.Count > 0 && height[stack.Peek()] >= h)
                    {
                        int tall = height[stack.Pop()];
                        int from = stack.Count > 0 ? stack.Peek() + 1 : 0;
                        int area = tall * (i - from);
                        if (area > best) { best = area; rect = (from, j - tall + 1, i - 1, j); }
                    }
                    stack.Push(i);
                }
            }
            if (best < System.Math.Max(1, minCells)) break;
            result.Add(rect);
            for (int j = rect.J0; j <= rect.J1; j++)
                for (int i = rect.I0; i <= rect.I1; i++) left[j * nu + i] = false;
        }
        return result;
    }
}
