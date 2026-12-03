using ScreamSim.Core.Game;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Meshes;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Import;

/// <summary>
/// What the CAD says about where game pieces go: the space inside the robot that holds them, how
/// many might fit, and where an intake reaches the floor. All of it comes from rolling a piece of
/// the right size over the geometry (<see cref="PieceSpace"/>); none of it is a setting.
/// </summary>
public sealed class PieceStudy
{
    public double DiameterM { get; private init; }
    /// <summary>Where a piece's centre can be and not roll off the robot: the hopper. Null when the robot has no such space.</summary>
    public Aabb? Hopper { get; private set; }
    /// <summary>A rough count of how many pieces that space takes.</summary>
    public int CapacityEstimate { get; private set; }
    /// <summary>The part of a mechanism that reaches the floor outside the frame, where it is when it does, and how.</summary>
    public (Aabb Zone, string Mechanism, bool AtUpper)? Intake { get; private set; }
    private PieceSpace.Grid _grid = null!;
    private bool[] _held = [];

    public static PieceStudy? Run(UrdfPackage package, RobotModel model, double deckM, double diameterM, double squeeze, IReadOnlyList<string> mechanisms)
    {
        double radius = diameterM / 2 * (1 - squeeze);
        var grid = PieceSpace.Solve(CollisionBuilder.Walkers(package, model), radius);
        if (grid == null) return null;
        var study = new PieceStudy { DiameterM = diameterM, _grid = grid };
        study.FindHopper(deckM, radius);
        study.FindIntake(package, model, mechanisms, deckM);
        return study;
    }

    /// <summary>
    /// The hopper is where a piece cannot roll off sideways: at each height, the places its centre can
    /// be that are walled off from the outside at that height. The largest connected such space is it.
    /// </summary>
    private void FindHopper(double deckM, double radius)
    {
        var g = _grid;
        var held = new bool[g.Centre.Length];
        var stack = new Stack<(int, int)>();
        for (int k = 0; k < g.Nz; k++)
        {
            if (g.Origin.Z + (k + 0.5) * g.Cell < deckM + radius * 0.5) continue;
            var outside = new bool[g.Nx * g.Ny];
            void Try(int i, int j)
            {
                if (i < 0 || j < 0 || i >= g.Nx || j >= g.Ny || outside[j * g.Nx + i] || !g.Centre[g.At(i, j, k)]) return;
                outside[j * g.Nx + i] = true;
                stack.Push((i, j));
            }
            for (int i = 0; i < g.Nx; i++) { Try(i, 0); Try(i, g.Ny - 1); }
            for (int j = 0; j < g.Ny; j++) { Try(0, j); Try(g.Nx - 1, j); }
            while (stack.Count > 0)
            {
                var (i, j) = stack.Pop();
                Try(i - 1, j); Try(i + 1, j); Try(i, j - 1); Try(i, j + 1);
            }
            for (int j = 0; j < g.Ny; j++)
                for (int i = 0; i < g.Nx; i++)
                    if (g.Centre[g.At(i, j, k)] && !outside[j * g.Nx + i]) held[g.At(i, j, k)] = true;
        }

        // Largest connected piece.
        var seen = new bool[held.Length];
        List<int> best = [];
        var queue = new Queue<int>();
        for (int start = 0; start < held.Length; start++)
        {
            if (!held[start] || seen[start]) continue;
            var part = new List<int>();
            seen[start] = true;
            queue.Enqueue(start);
            while (queue.Count > 0)
            {
                int at = queue.Dequeue();
                part.Add(at);
                int i = at % g.Nx, j = at / g.Nx % g.Ny, k = at / (g.Nx * g.Ny);
                foreach (var (x, y, z) in new[] { (i - 1, j, k), (i + 1, j, k), (i, j - 1, k), (i, j + 1, k), (i, j, k - 1), (i, j, k + 1) })
                    if (g.Inside(x, y, z) && held[g.At(x, y, z)] && !seen[g.At(x, y, z)]) { seen[g.At(x, y, z)] = true; queue.Enqueue(g.At(x, y, z)); }
            }
            if (part.Count > best.Count) best = part;
        }
        _held = new bool[held.Length];
        // Too small to hold even one piece and a bit: not a hopper.
        if (best.Count * g.Cell * g.Cell * g.Cell < 0.2 * DiameterM * DiameterM * DiameterM) return;
        Vec3 lo = new(double.MaxValue, double.MaxValue, double.MaxValue), hi = new(double.MinValue, double.MinValue, double.MinValue);
        foreach (int at in best)
        {
            _held[at] = true;
            var c = g.CellCentre(at % g.Nx, at / g.Nx % g.Ny, at / (g.Nx * g.Ny));
            lo = new Vec3(Math.Min(lo.X, c.X), Math.Min(lo.Y, c.Y), Math.Min(lo.Z, c.Z));
            hi = new Vec3(Math.Max(hi.X, c.X), Math.Max(hi.Y, c.Y), Math.Max(hi.Z, c.Z));
        }
        var half = new Vec3(g.Cell, g.Cell, g.Cell) * 0.5;
        // The box holds centres; a piece heaped a little above the rim still counts as in.
        Hopper = new Aabb(lo - half, hi + half + new Vec3(0, 0, radius));
        // Spheres packed at random fill about 64% of the space they are in; the space here is that of
        // their centres, so each layer and each row gains most of one piece at its edge.
        double volume = (hi.X - lo.X + DiameterM * 0.8) * (hi.Y - lo.Y + DiameterM * 0.8) * (hi.Z - lo.Z + DiameterM * 0.8) *
                        (best.Count * g.Cell * g.Cell * g.Cell / Math.Max(1e-9, (hi.X - lo.X + g.Cell) * (hi.Y - lo.Y + g.Cell) * (hi.Z - lo.Z + g.Cell)));
        CapacityEstimate = Math.Max(1, (int)Math.Round(0.64 * volume / (Math.PI / 6 * DiameterM * DiameterM * DiameterM)));
    }

    /// <summary>An intake is a mechanism part of which, at one end of its travel, is down at piece height outside the frame.</summary>
    private void FindIntake(UrdfPackage package, RobotModel model, IReadOnlyList<string> mechanisms, double deckM)
    {
        // The frame's outline is what is fixed to it below the deck: bumpers and tubes. Walls above that
        // can reach out over the intake and are not the frame.
        Vec3 low = new(double.MaxValue, double.MaxValue, 0), high = new(double.MinValue, double.MinValue, 0);
        foreach (var part in model.Chassis.Parts)
        {
            if (package.Stats(part.MeshFile) is not { Triangles: > 0, Diagonal: > 0.015 }) continue;
            using var s = package.OpenMesh(part.MeshFile);
            var mesh = GltfReader.Read(s);
            for (int v = 0; v < mesh.VertexCount; v++)
            {
                var p = part.Pose.Apply(mesh.Vertex(v));
                if (p.Z > deckM || p.Z < 0.03) continue;
                low = new Vec3(Math.Min(low.X, p.X), Math.Min(low.Y, p.Y), 0);
                high = new Vec3(Math.Max(high.X, p.X), Math.Max(high.Y, p.Y), 0);
            }
        }
        var frame = high.X > low.X ? new Aabb(low, high) : _grid.Extent[0];
        int most = 0;
        foreach (string name in mechanisms)
        {
            var body = model.Bodies.FirstOrDefault(b => b.Name == name);
            if (body == null) continue;
            foreach (bool upper in new[] { false, true })
            {
                var pose = model.PoseInChassis(name, new Dictionary<string, double> { [name] = upper ? body.Upper : body.Lower });
                Vec3 lo = new(double.MaxValue, double.MaxValue, double.MaxValue), hi = new(double.MinValue, double.MinValue, double.MinValue);
                int count = 0;
                foreach (var part in body.Parts)
                {
                    if (package.Stats(part.MeshFile) is not { Triangles: > 0, Diagonal: > 0.015 }) continue;
                    using var s = package.OpenMesh(part.MeshFile);
                    var mesh = GltfReader.Read(s);
                    var toRobot = pose * part.Pose;
                    for (int v = 0; v < mesh.VertexCount; v++)
                    {
                        var p = toRobot.Apply(mesh.Vertex(v));
                        if (p.Z > DiameterM || p.Z < -0.02) continue;
                        // Outside the outline of everything fixed to the frame, taken a little in from its edge.
                        if (p.X > frame.Min.X + 0.03 && p.X < frame.Max.X - 0.03 && p.Y > frame.Min.Y + 0.03 && p.Y < frame.Max.Y - 0.03) continue;
                        count++;
                        lo = new Vec3(Math.Min(lo.X, p.X), Math.Min(lo.Y, p.Y), 0);
                        hi = new Vec3(Math.Max(hi.X, p.X), Math.Max(hi.Y, p.Y), 0);
                    }
                }
                if (count <= most || count < 50) continue;
                most = count;
                // From the frame out to the far side of what reaches the floor, and as high as a piece and a little.
                lo = new Vec3(hi.X > frame.Max.X ? Math.Min(lo.X, frame.Max.X - DiameterM / 2) : lo.X, lo.Y, 0);
                hi = new Vec3(lo.X < frame.Min.X ? Math.Max(hi.X, frame.Min.X + DiameterM / 2) : hi.X, hi.Y, DiameterM + 0.02);
                Intake = (new Aabb(lo, hi), name, upper);
            }
        }
    }

    /// <summary>The place in the hopper nearest a point, as a box one piece across: where a feeder beside that point would take pieces from.</summary>
    public Aabb? FeedNear(Vec3 point)
    {
        if (Hopper == null) return null;
        var g = _grid;
        double best = double.MaxValue;
        Vec3 nearest = default;
        for (int at = 0; at < _held.Length; at++)
        {
            if (!_held[at]) continue;
            var c = g.CellCentre(at % g.Nx, at / g.Nx % g.Ny, at / (g.Nx * g.Ny));
            // Pieces are taken from the bottom of the pile: height counts double.
            double d = (c.X - point.X) * (c.X - point.X) + (c.Y - point.Y) * (c.Y - point.Y) + 4 * (c.Z - Hopper.Value.Min.Z) * (c.Z - Hopper.Value.Min.Z);
            if (d < best) { best = d; nearest = c; }
        }
        var half = new Vec3(DiameterM, DiameterM, DiameterM) * 0.5;
        return new Aabb(nearest - half, nearest + half);
    }

    /// <summary>Launch angle and efficiency under which shots tuned on the real robot come down through the target.</summary>
    /// <param name="shots">Distance from the robot's centre to the target, and flywheel speed in rotations per second.</param>
    public static (double AngleDeg, double Efficiency, double RmsM)? FitShooter(
        IReadOnlyList<(double DistanceM, double Rps)> shots, double exitXM, double exitHeightM, double wheelRadiusM, double spinRatio, double targetHeightM, double diameterM, double massKg)
    {
        var real = shots.Where(s => s.DistanceM > 0.3 && s.Rps > 0).ToList();
        if (real.Count < 3) return null;
        (double Angle, double Efficiency, double Rms) best = (0, 0, double.MaxValue);
        for (double angle = 40; angle <= 85; angle += 0.5)
            for (double eff = 0.25; eff <= 1.0; eff += 0.005)
            {
                double sum = 0;
                foreach (var (distance, rps) in real)
                {
                    double speed = eff * rps * 2 * Math.PI * wheelRadiusM;
                    double landed = Ballistics.RangeAtHeight(speed, angle, exitHeightM, targetHeightM, diameterM, massKg, spinRatio) is { } r ? r + exitXM : 0;
                    sum += (landed - distance) * (landed - distance);
                    if (sum / real.Count > best.Rms * best.Rms) break;
                }
                double rms = Math.Sqrt(sum / real.Count);
                if (rms < best.Rms) best = (angle, eff, rms);
            }
        return best.Rms < double.MaxValue ? best : null;
    }
}
