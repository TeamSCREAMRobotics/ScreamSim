using System.Text;
using System.Text.RegularExpressions;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Import;

public sealed record CandidateInfo(
    string Joint, UrdfJointType Type, double Lower, double Upper,
    int PartCount, double CadMassKg, bool DefaultName, bool Empty,
    // A revolute joint with no stops, offered because it stands upright and carries enough to be a turret.
    bool Unlimited = false,
    // Vertical part of the joint's axis in the robot frame: positive when it points up.
    double AxisUp = 0);

/// <summary>All instances of one mesh: how many, their combined mass and where that mass came from.</summary>
public sealed record PartGroupInfo(string Mesh, int Count, double MassKg, string MassSource);

public sealed record BodyInfo(string Name, string? Joint, int Parts, double CadMassKg, double MassKg, int Triangles);

/// <summary>What the user is shown before an import is saved.</summary>
public sealed partial class ImportAudit
{
    public int Links { get; init; }
    public int Joints { get; init; }
    public Dictionary<JointClass, int> JointClasses { get; init; } = [];
    public List<CandidateInfo> Candidates { get; init; } = [];
    public List<BodyInfo> Bodies { get; init; } = [];
    public List<Reassignment> SuggestedReassignments { get; init; } = [];
    public List<string> Frames { get; init; } = [];
    public double CadMassKg { get; init; }
    public double EstimatedMassKg { get; init; }
    public int Triangles { get; init; }
    public List<string> Warnings { get; init; } = [];
    /// <summary>Part groups that contribute most to the estimated mass, heaviest first.</summary>
    public List<PartGroupInfo> HeaviestParts { get; init; } = [];

    /// <summary>Onshape's default mate names, such as "revolute_1_7". They renumber when the assembly changes.</summary>
    [GeneratedRegex(@"^(revolute|slider|cylindrical|planar|fastened|ball|pin_slot|parallel|tangent)_\d+(_\d+)*$")]
    private static partial Regex DefaultNamePattern();

    public static bool IsDefaultName(string joint) => DefaultNamePattern().IsMatch(joint);

    /// <summary>Mechanism candidates in the URDF, with enough context to recognise them.</summary>
    public static List<CandidateInfo> ListCandidates(UrdfModel urdf)
    {
        var classes = JointClassifier.Classify(urdf);
        var list = new List<CandidateInfo>();
        var up = AxesUp(urdf, classes);
        foreach (var j in urdf.Joints)
        {
            bool turntable = classes[j.Name] == JointClass.Spinner && System.Math.Abs(up.GetValueOrDefault(j.Name)) > TurntableUpright;
            if (classes[j.Name] != JointClass.MechanismCandidate && !turntable) continue;
            int parts = 0;
            double mass = 0;
            var stack = new Stack<string>();
            stack.Push(j.Child);
            while (stack.Count > 0)
            {
                var link = urdf.Links[stack.Pop()];
                parts += link.Visuals.Count;
                mass += link.Mass;
                foreach (var c in urdf.ChildrenOf(link.Name))
                    if (classes[c.Name] != JointClass.LoopClosureStub) stack.Push(c.Child);
            }
            // A joint with no stops is nearly always a wheel, a roller or a swerve module's steering.
            // One that stands upright and carries a good part of the robot is offered as a turret.
            if (turntable && parts < TurntableParts) continue;
            // "Empty" means the loop cut left this joint carrying almost nothing: usually the twin of a real one.
            list.Add(new CandidateInfo(j.Name, j.Type, turntable ? 0 : j.Lower ?? 0, turntable ? 0 : j.Upper ?? 0, parts, mass,
                IsDefaultName(j.Name), Empty: parts <= 1 && mass < 0.01, Unlimited: turntable, AxisUp: up.GetValueOrDefault(j.Name)));
        }
        return list;
    }

    /// <summary>How close to vertical a free-turning joint's axis must be to count as a turntable (cosine), and how many parts it must carry.</summary>
    public const double TurntableUpright = 0.95;
    public const int TurntableParts = 8;

    /// <summary>The vertical part of every movable joint's axis in the root frame with all joints at zero: +1 points straight up.</summary>
    private static Dictionary<string, double> AxesUp(UrdfModel urdf, Dictionary<string, JointClass> classes)
    {
        var up = new Dictionary<string, double>(StringComparer.Ordinal);
        var world = new Dictionary<string, Geometry.Pose>(StringComparer.Ordinal) { [urdf.Root] = Geometry.Pose.Identity };
        var order = new List<string> { urdf.Root };
        for (int i = 0; i < order.Count; i++)
            foreach (var j in urdf.ChildrenOf(order[i]))
            {
                if (classes[j.Name] == JointClass.LoopClosureStub) continue;
                world[j.Child] = world[order[i]] * j.Origin;
                if (j.Type != UrdfJointType.Fixed) up[j.Name] = world[j.Child].Rotate(j.Axis).Normalized().Z;
                order.Add(j.Child);
            }
        return up;
    }

    public static ImportAudit Build(UrdfPackage package, RobotModel model, double? configuredMassKg = null)
    {
        var urdf = package.Urdf;
        var classes = JointClassifier.Classify(urdf);
        var candidates = ListCandidates(urdf);

        int Tris(Body b) => b.Parts.Sum(p => package.Stats(p.MeshFile)?.Triangles ?? 0);
        var bodies = model.Bodies
            .Select(b => new BodyInfo(b.Name, b.SourceJoint, b.Parts.Count, b.CadMassKg, b.MassKg, Tris(b)))
            .ToList();

        var audit = new ImportAudit
        {
            Links = urdf.Links.Count,
            Joints = urdf.Joints.Count,
            JointClasses = classes.Values.GroupBy(c => c).ToDictionary(g => g.Key, g => g.Count()),
            Candidates = candidates,
            Bodies = bodies,
            SuggestedReassignments = ModelReducer.SuggestReassignments(urdf, model),
            Frames = model.Frames.Where(f => f.Kind == FrameKind.Connector).Select(f => f.Name).ToList(),
            CadMassKg = bodies.Sum(b => b.CadMassKg),
            EstimatedMassKg = bodies.Sum(b => b.MassKg),
            Triangles = bodies.Sum(b => b.Triangles),
            HeaviestParts = model.Bodies.SelectMany(b => b.Parts)
                .GroupBy(p => p.MeshFile)
                .Select(g => new PartGroupInfo(g.Key, g.Count(), g.Sum(p => p.MassKg), g.First().MassSource))
                .OrderByDescending(g => g.MassKg)
                .Take(25)
                .ToList(),
        };

        var selected = model.Bodies.Where(b => b.SourceJoint != null).Select(b => b.SourceJoint!).ToHashSet();
        foreach (var c in candidates.Where(c => selected.Contains(c.Joint)))
        {
            if (c.DefaultName)
                audit.Warnings.Add($"Joint '{c.Joint}' has a default Onshape name and may renumber when CAD changes. Name the mate.");
            if (c.Empty)
                audit.Warnings.Add($"Joint '{c.Joint}' carries no geometry. It is probably the cut twin of another joint.");
        }
        foreach (var r in audit.SuggestedReassignments)
            audit.Warnings.Add($"'{r.Link}' is fixed to another body but its mirror part moves with '{r.Body}'. Move it?");
        if (configuredMassKg is { } target && audit.CadMassKg < 0.5 * target)
            audit.Warnings.Add($"CAD mass is {audit.CadMassKg:F1} kg against a configured {target:F1} kg. Materials are probably not assigned in CAD.");
        // A stray is alone: far from the rest of its body and with nothing else on the robot near it either.
        // (One side of a wide mechanism is far from the middle of it, but it is not alone.)
        var everything = new List<Geometry.Vec3>();
        foreach (var body in model.Bodies)
        {
            var pose = model.ZeroPoseInChassis(body.Name);
            foreach (var p in body.Parts)
                if (package.Stats(p.MeshFile) is { Triangles: > 0 } s) everything.Add((pose * p.Pose).Apply(s.Center));
        }
        foreach (var body in model.Bodies)
            foreach (var (link, distance) in Outliers(package, body, model.ZeroPoseInChassis(body.Name), everything))
                audit.Warnings.Add($"Part '{link}' sits {distance:F2} m from the rest of '{body.Name}'. If it is a stray, add it to import.excludeLinks.");
        int missing = model.Bodies.SelectMany(b => b.Parts).Count(p => !package.HasMesh(p.MeshFile));
        if (missing > 0) audit.Warnings.Add($"{missing} parts reference mesh files that are not in the zip.");

        return audit;
    }

    /// <summary>Parts whose geometry centre is far outside the cloud formed by the rest of the body.</summary>
    private static IEnumerable<(string Link, double Distance)> Outliers(UrdfPackage package, Body body, Geometry.Pose bodyPose, List<Geometry.Vec3> everything)
    {
        var centres = new List<(string Link, Geometry.Vec3 C)>();
        foreach (var p in body.Parts)
            if (package.Stats(p.MeshFile) is { Triangles: > 0 } s) centres.Add((p.Link, p.Pose.Apply(s.Center)));
        if (centres.Count < 10) yield break;

        static double Median(IEnumerable<double> v) { var a = v.Order().ToArray(); return a[a.Length / 2]; }
        var mid = new Geometry.Vec3(Median(centres.Select(c => c.C.X)), Median(centres.Select(c => c.C.Y)), Median(centres.Select(c => c.C.Z)));
        double typical = Median(centres.Select(c => (c.C - mid).Length));
        foreach (var (link, c) in centres)
        {
            double d = (c - mid).Length;
            if (d <= 0.5 || d <= 3 * typical) continue;
            var at = bodyPose.Apply(c);
            // Its own centre is in the list, so look for a second part within reach.
            if (everything.Count(other => (other - at).Length < 0.25) <= 1) yield return (link, d);
        }
    }

    public override string ToString()
    {
        var sb = new StringBuilder();
        sb.AppendLine($"URDF: {Links} links, {Joints} joints ({string.Join(", ", JointClasses.OrderBy(k => k.Key).Select(k => $"{k.Value} {k.Key}"))})");
        sb.AppendLine("Mechanism candidates:");
        foreach (var c in Candidates)
            sb.AppendLine($"  {c.Joint,-16} {c.Type,-9} {c.Lower,8:F4} .. {c.Upper,-8:F4} parts={c.PartCount,-4} cadMass={c.CadMassKg:F3} kg{(c.Empty ? "  (empty)" : "")}");
        sb.AppendLine("Bodies:");
        foreach (var b in Bodies)
            sb.AppendLine($"  {b.Name,-16} parts={b.Parts,-4} cad={b.CadMassKg,7:F3} kg  est={b.MassKg,7:F3} kg  tris={b.Triangles}");
        sb.AppendLine($"Mass: CAD {CadMassKg:F2} kg, estimated {EstimatedMassKg:F2} kg. Triangles: {Triangles:N0}.");
        sb.AppendLine($"Frames: {string.Join(", ", Frames)}");
        sb.AppendLine("Heaviest parts by estimate:");
        foreach (var p in HeaviestParts)
            sb.AppendLine($"  {p.MassKg,7:F3} kg  {p.Count,3}x {p.Mesh}  [{p.MassSource}]");
        foreach (var w in Warnings) sb.AppendLine("! " + w);
        return sb.ToString();
    }
}
