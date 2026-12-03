using ScreamSim.Core.Geometry;
using ScreamSim.Core.Meshes;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Import;

/// <summary>How a passive part moves as a mechanism does, as far as the CAD's geometry decides it.</summary>
public sealed class FoldResult
{
    /// <summary>The mechanism whose motion lets the part move or pushes it back.</summary>
    public string Follows { get; init; } = "";
    /// <summary>Pairs of [mechanism position, the part's position], in order of mechanism position.</summary>
    public List<double[]> Points { get; init; } = [];
    /// <summary>"lower" or "upper": the end the part goes to when nothing is in its way. Empty when the geometry does not say.</summary>
    public string RestsToward { get; init; } = "";
    /// <summary>True when that end was worked out from which side the stops are on, not given.</summary>
    public bool RestInferred { get; init; }
    /// <summary>False when nothing in the CAD ever stops the part: it would sit at its resting end throughout.</summary>
    public bool Constrained { get; init; }
    public string Note { get; init; } = "";
}

/// <summary>
/// Works out a passive part's motion from the CAD. A hook that a spring holds open, and that a
/// plate on the frame folds back as the carriage comes down, is at each carriage height as far
/// open as the plate allows. So the part is swept through its range at every position of the
/// mechanism, checking it against the geometry it moves past, and the furthest it can get toward
/// its resting end is its position there.
/// </summary>
public static class PassiveSolver
{
    private const double Cell = 0.002;
    private const int MechanismSteps = 72, PartSteps = 45;

    /// <param name="passives">The part, with any others that are tied to it and so move as one (two hooks on one shaft).</param>
    /// <param name="restsToward">"lower" or "upper" when known; otherwise it is inferred from the side the stops are on.</param>
    public static FoldResult? Solve(UrdfPackage package, RobotModel model, IReadOnlyList<string> passives, IReadOnlyCollection<string> mechanisms, string? restsToward = null)
    {
        var parts = passives.Select(p => model.Bodies.FirstOrDefault(b => b.Name == p)).Where(b => b?.Parent != null && b.Upper > b.Lower).Select(b => b!).ToList();
        if (parts.Count == 0) return null;
        FoldResult? unconstrained = null;
        // The mechanism that carries the part comes first: it is the usual answer.
        foreach (string mechanism in mechanisms.OrderBy(m => IsAncestor(model, m, parts[0].Name) ? 0 : 1))
        {
            var m = model.Bodies.FirstOrDefault(b => b.Name == mechanism);
            if (m == null || m.Upper <= m.Lower || parts.Any(p => p.Name == mechanism)) continue;
            // Tied parts are free only where every one of them is.
            bool[][]? free = null;
            foreach (var part in parts)
            {
                var one = FreeMap(package, model, part, m);
                if (one == null) continue;
                if (free == null) free = one;
                else for (int q = 0; q < free.Length; q++) for (int t = 0; t < free[q].Length; t++) free[q][t] &= one[q][t];
            }
            var result = free == null
                ? new FoldResult { Follows = mechanism, RestsToward = restsToward ?? "", Note = $"Nothing on the robot is ever in its way as {mechanism} moves." }
                : Track(free, parts[0], m, restsToward);
            if (result.Constrained) return result;
            unconstrained ??= result;
        }
        return unconstrained;
    }

    public static FoldResult? Solve(UrdfPackage package, RobotModel model, string passive, IReadOnlyCollection<string> mechanisms, string? restsToward = null) =>
        Solve(package, model, [passive], mechanisms, restsToward);

    /// <summary>True when two parts turn about the same line through the same range: most likely one shaft.</summary>
    public static bool Coaxial(RobotModel model, string a, string b)
    {
        Body x = model.GetBody(a), y = model.GetBody(b);
        if (x.Parent != y.Parent || x.JointType != y.JointType || Math.Abs(x.Lower - y.Lower) > 1e-3 || Math.Abs(x.Upper - y.Upper) > 1e-3) return false;
        Pose px = model.ZeroPoseInChassis(a), py = model.ZeroPoseInChassis(b);
        Vec3 ax = px.Rotate(x.Axis).Normalized(), ay = py.Rotate(y.Axis).Normalized();
        if (Math.Abs(ax.Dot(ay)) < 0.999) return false;
        var between = py.T - px.T;
        return (between - ax * between.Dot(ax)).Length < 0.003;
    }

    private static bool IsAncestor(RobotModel model, string ancestor, string body)
    {
        for (var b = model.GetBody(body); b.Parent != null; b = model.GetBody(b.Parent))
            if (b.Parent == ancestor) return true;
        return false;
    }

    /// <summary>For every position of the mechanism and of the part: is the part clear of what it moves past? Null when nothing is ever near it.</summary>
    private static bool[][]? FreeMap(UrdfPackage package, RobotModel model, Body part, Body mechanism)
    {
        // What the part moves past as the mechanism moves: if the mechanism carries the part, everything
        // the mechanism does not carry; otherwise, the mechanism and what it carries.
        bool carried = IsAncestor(model, mechanism.Name, part.Name);
        bool OnMechanism(Body b) => b.Name == mechanism.Name || IsAncestor(model, mechanism.Name, b.Name);
        var obstacles = model.Bodies.Where(b => b.Name != part.Name && !IsAncestor(model, part.Name, b.Name) && OnMechanism(b) != carried).ToList();
        // A body on some other mechanism could be anywhere; only the ones that are fixed to the frame are counted.
        obstacles = obstacles.Where(b => carried ? AllFixedOrChassis(model, b) : true).ToList();

        // A piece that hugs the pivot (the shaft, a spacer) cannot be what a stop acts on, and where CAD
        // draws it through a bearing it would look jammed at every angle.
        var axis = part.Axis.Normalized();
        double Radius(Vec3 p) => part.JointType == BodyJointType.Revolute ? (p - axis * p.Dot(axis)).Length : double.MaxValue;
        var pieces = part.Parts.Select(p => SamplePart(package, p, Pose.Identity, null)).Where(s => s.Count > 0 && s.Max(Radius) > 0.02).ToList();
        if (pieces.Count == 0) return null;

        Dictionary<string, double> At(double q, double theta) => new() { [mechanism.Name] = q, [part.Name] = theta };
        double Q(int i) => mechanism.Lower + (mechanism.Upper - mechanism.Lower) * i / MechanismSteps;
        double Theta(int i) => part.Lower + (part.Upper - part.Lower) * i / PartSteps;

        // Everything the part can reach, to know which geometry is worth looking at.
        var lo = new Vec3(double.MaxValue, double.MaxValue, double.MaxValue);
        var hi = new Vec3(double.MinValue, double.MinValue, double.MinValue);
        for (int qi = 0; qi <= 6; qi++)
            for (int ti = 0; ti <= 9; ti++)
            {
                var pose = model.PoseInChassis(part.Name, At(Q(qi * MechanismSteps / 6), Theta(ti * PartSteps / 9)));
                foreach (var piece in pieces)
                    for (int k = 0; k < piece.Count; k += 7)
                    {
                        var w = pose.Apply(piece[k]);
                        lo = new Vec3(Math.Min(lo.X, w.X), Math.Min(lo.Y, w.Y), Math.Min(lo.Z, w.Z));
                        hi = new Vec3(Math.Max(hi.X, w.X), Math.Max(hi.Y, w.Y), Math.Max(hi.Z, w.Z));
                    }
            }
        var reach = new Aabb(lo - new Vec3(0.01, 0.01, 0.01), hi + new Vec3(0.01, 0.01, 0.01));

        // The obstacles as occupied cells, in the frame they do not move in.
        var occupied = new HashSet<(int, int, int)>();
        foreach (var body in obstacles)
        {
            // With the part carried, obstacles are fixed in the chassis frame. Otherwise they ride on the mechanism, and the reach box is only approximate for them, so take them whole.
            var pose = model.ZeroPoseInChassis(body.Name);
            foreach (var p in body.Parts)
                foreach (var point in SamplePart(package, p, pose, carried ? reach : null))
                    occupied.Add(Key(point));
        }
        if (occupied.Count == 0) return null;

        // free[q][theta]: no piece of the part is inside an obstacle. A piece that is inside one at every
        // angle (a shaft turning in its bearing) says nothing about the angle and is left out.
        var free = new bool[MechanismSteps + 1][];
        var zeroInverse = carried ? Pose.Identity : model.ZeroPoseInChassis(mechanism.Name);
        for (int qi = 0; qi <= MechanismSteps; qi++)
        {
            free[qi] = new bool[PartSteps + 1];
            Array.Fill(free[qi], true);
            foreach (var piece in pieces)
            {
                int limit = Math.Max(3, piece.Count / 500);
                var blocked = new bool[PartSteps + 1];
                for (int ti = 0; ti <= PartSteps; ti++)
                {
                    var joints = At(Q(qi), Theta(ti));
                    // Into the frame the obstacles were recorded in.
                    var pose = model.PoseInChassis(part.Name, joints);
                    if (!carried) pose = zeroInverse * model.PoseInChassis(mechanism.Name, joints).Inverse() * pose;
                    int hits = 0;
                    foreach (var point in piece)
                        if (occupied.Contains(Key(pose.Apply(point))) && ++hits > limit) break;
                    blocked[ti] = hits > limit;
                }
                if (blocked.All(b => b)) continue;
                for (int ti = 0; ti <= PartSteps; ti++) if (blocked[ti]) free[qi][ti] = false;
            }
        }
        return free;
    }

    private static FoldResult Track(bool[][] free, Body part, Body mechanism, string? restsToward)
    {
        double Q(int i) => mechanism.Lower + (mechanism.Upper - mechanism.Lower) * i / MechanismSteps;
        double Theta(int i) => part.Lower + (part.Upper - part.Lower) * i / PartSteps;

        // Which end does it rest toward? A stop only matters to a part that is pushed against it, so
        // the side the stops are on is the side it would otherwise go to.
        bool upperBlocked = free.Any(row => !row[PartSteps] && row.Any(f => f)), lowerBlocked = free.Any(row => !row[0] && row.Any(f => f));
        bool inferred = false;
        if (restsToward is not ("lower" or "upper"))
        {
            if (upperBlocked == lowerBlocked)
                return new FoldResult
                {
                    Follows = mechanism.Name, Constrained = upperBlocked,
                    Note = upperBlocked ? $"Stops limit it at both ends as {mechanism.Name} moves, so the CAD does not say which way it is pushed." : $"Nothing on the robot is ever in its way as {mechanism.Name} moves.",
                };
            restsToward = upperBlocked ? "upper" : "lower";
            inferred = true;
        }
        bool up = restsToward == "upper";
        int rest = up ? PartSteps : 0;
        bool constrained = up ? upperBlocked : lowerBlocked;

        // Follow the part from a position where it is at rest: at each next step it is as far toward
        // its resting end as the free stretch it is in allows.
        var at = new int[MechanismSteps + 1];
        int start = Enumerable.Range(0, MechanismSteps + 1).Where(q => free[q][rest]).DefaultIfEmpty(-1).First();
        if (start < 0) start = Enumerable.Range(0, MechanismSteps + 1).MaxBy(q => free[q].Count(f => f));
        int Settle(int q, int from)
        {
            var row = free[q];
            int t = from;
            if (!row[t])
            {
                // Pushed back: the nearest free position away from the resting end, or failing that the nearest at all.
                int back = t;
                while (back >= 0 && back <= PartSteps && !row[back]) back += up ? -1 : 1;
                if (back >= 0 && back <= PartSteps) t = back;
                else
                {
                    int nearest = Enumerable.Range(0, PartSteps + 1).Where(i => row[i]).DefaultIfEmpty(from).MinBy(i => Math.Abs(i - from));
                    t = nearest;
                }
            }
            while (t + (up ? 1 : -1) is >= 0 and <= PartSteps and var next && row[next]) t = next;
            return t;
        }
        at[start] = Settle(start, free[start][rest] ? rest : Enumerable.Range(0, PartSteps + 1).Where(i => free[start][i]).DefaultIfEmpty(rest).First());
        for (int q = start + 1; q <= MechanismSteps; q++) at[q] = Settle(q, at[q - 1]);
        for (int q = start - 1; q >= 0; q--) at[q] = Settle(q, at[q + 1]);

        var curve = Enumerable.Range(0, MechanismSteps + 1).Select(q => new[] { Q(q), Theta(at[q]) }).ToList();
        var points = Simplify(curve, (part.Upper - part.Lower) / PartSteps * 1.5);
        return new FoldResult
        {
            Follows = mechanism.Name,
            Points = points.Select(p => new[] { Math.Round(p[0], 4), Math.Round(p[1], 4) }).ToList(),
            RestsToward = restsToward!,
            RestInferred = inferred,
            Constrained = constrained,
            Note = constrained ? "" : $"Nothing on the robot is ever in its way as {mechanism.Name} moves, so it stays at its resting end.",
        };
    }

    private static bool AllFixedOrChassis(RobotModel model, Body b)
    {
        for (var x = b; x.Parent != null; x = model.GetBody(x.Parent))
            if (x.JointType != BodyJointType.Fixed) return false;
        return true;
    }

    private static (int, int, int) Key(Vec3 p) => ((int)Math.Floor(p.X / Cell), (int)Math.Floor(p.Y / Cell), (int)Math.Floor(p.Z / Cell));

    /// <summary>Points scattered over a part's surface, one per cell it touches, in the body frame moved by <paramref name="bodyPose"/>.</summary>
    private static List<Vec3> SamplePart(UrdfPackage package, Part part, Pose bodyPose, Aabb? within)
    {
        var result = new List<Vec3>();
        if (package.Stats(part.MeshFile) is not { Triangles: > 0 } stats) return result;
        var pose = bodyPose * part.Pose;
        if (within is { } box)
        {
            // Skip a part whose bounds do not come near.
            var lo = new Vec3(double.MaxValue, double.MaxValue, double.MaxValue);
            var hi = new Vec3(double.MinValue, double.MinValue, double.MinValue);
            for (int k = 0; k < 8; k++)
            {
                var c = pose.Apply(new Vec3((k & 1) == 0 ? stats.Min.X : stats.Max.X, (k & 2) == 0 ? stats.Min.Y : stats.Max.Y, (k & 4) == 0 ? stats.Min.Z : stats.Max.Z));
                lo = new Vec3(Math.Min(lo.X, c.X), Math.Min(lo.Y, c.Y), Math.Min(lo.Z, c.Z));
                hi = new Vec3(Math.Max(hi.X, c.X), Math.Max(hi.Y, c.Y), Math.Max(hi.Z, c.Z));
            }
            if (lo.X > box.Max.X || hi.X < box.Min.X || lo.Y > box.Max.Y || hi.Y < box.Min.Y || lo.Z > box.Max.Z || hi.Z < box.Min.Z) return result;
        }
        using var stream = package.OpenMesh(part.MeshFile);
        var mesh = GltfReader.Read(stream);
        var seen = new HashSet<(int, int, int)>();
        double step = Cell * 0.8;
        for (int t = 0; t < mesh.Triangles.Length; t += 3)
        {
            Vec3 a = pose.Apply(mesh.Vertex(mesh.Triangles[t])), b = pose.Apply(mesh.Vertex(mesh.Triangles[t + 1])), c = pose.Apply(mesh.Vertex(mesh.Triangles[t + 2]));
            int n = Math.Max(1, (int)Math.Ceiling(Math.Max((a - b).Length, Math.Max((b - c).Length, (c - a).Length)) / step));
            for (int i = 0; i <= n; i++)
                for (int j = 0; j <= n - i; j++)
                {
                    var p = a * ((double)i / n) + b * ((double)j / n) + c * ((double)(n - i - j) / n);
                    if (within is { } w && !w.Contains(p)) continue;
                    if (seen.Add(Key(p))) result.Add(p);
                }
        }
        return result;
    }

    /// <summary>The fewest points that keep the curve within a tolerance (Douglas-Peucker on the second coordinate).</summary>
    private static List<double[]> Simplify(List<double[]> curve, double tolerance)
    {
        var keep = new bool[curve.Count];
        keep[0] = keep[^1] = true;
        var stack = new Stack<(int, int)>();
        stack.Push((0, curve.Count - 1));
        while (stack.Count > 0)
        {
            var (a, b) = stack.Pop();
            double worst = 0;
            int at = -1;
            for (int i = a + 1; i < b; i++)
            {
                double f = (curve[i][0] - curve[a][0]) / (curve[b][0] - curve[a][0]);
                double error = Math.Abs(curve[i][1] - (curve[a][1] + f * (curve[b][1] - curve[a][1])));
                if (error > worst) { worst = error; at = i; }
            }
            if (at < 0 || worst <= tolerance) continue;
            keep[at] = true;
            stack.Push((a, at));
            stack.Push((at, b));
        }
        return curve.Where((_, i) => keep[i]).ToList();
    }
}
