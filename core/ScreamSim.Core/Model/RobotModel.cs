using System.Text.Json;
using System.Text.Json.Serialization;
using ScreamSim.Core.Geometry;

namespace ScreamSim.Core.Model;

public enum BodyJointType { Fixed, Revolute, Prismatic }

/// <summary>One CAD part instance carried by a body.</summary>
public sealed class Part
{
    /// <summary>URDF link name the part came from.</summary>
    public required string Link { get; init; }
    public required string MeshFile { get; init; }
    /// <summary>Mesh pose in the body frame.</summary>
    public required Pose Pose { get; init; }
    public required double[] Rgba { get; init; }
    /// <summary>Mass as exported from CAD, kg. Often near zero when no material is assigned.</summary>
    public double CadMassKg { get; init; }
    /// <summary>Best mass estimate, kg. Filled by <c>MassEstimator</c>; equals CAD mass until then.</summary>
    public double MassKg { get; set; }
    /// <summary>Where <see cref="MassKg"/> came from: "cad", "catalog", "volume:&lt;material&gt;" or "none".</summary>
    public string MassSource { get; set; } = "cad";
    /// <summary>Centre of mass in the body frame (link origin when CAD gave none).</summary>
    public Vec3 Com { get; init; }
    /// <summary>What the part is made of, as a <see cref="StructuralMaterial"/> name. Filled by <c>MaterialEstimator</c>; empty in a model from before that.</summary>
    public string Material { get; set; } = "";
    /// <summary>What decided <see cref="Material"/>: "catalog", "name", "density", "colour" or "default".</summary>
    public string MaterialSource { get; set; } = "";
    /// <summary>Middle of the part's shape in the body frame, metres: where it is, for parts the CAD gave no centre of mass. Null in a model from before this was recorded.</summary>
    public double[]? CenterM { get; set; }
}

/// <summary>A rigid group of parts. The chassis is the root body; every other body hangs off one joint.</summary>
public sealed class Body
{
    public required string Name { get; init; }
    /// <summary>Parent body name; null for the chassis.</summary>
    public string? Parent { get; init; }
    /// <summary>URDF joint that connects this body to its parent; null for the chassis.</summary>
    public string? SourceJoint { get; init; }
    public BodyJointType JointType { get; init; } = BodyJointType.Fixed;
    /// <summary>Body frame in the parent body frame at joint position zero.</summary>
    public Pose Origin { get; init; } = Pose.Identity;
    /// <summary>Joint axis in this body's frame (unit).</summary>
    public Vec3 Axis { get; init; } = Vec3.UnitZ;
    /// <summary>Joint limits in radians or metres.</summary>
    public double Lower { get; init; }
    public double Upper { get; init; }
    /// <summary>A joint that turns without stops, such as a turret that can go all the way round. Lower and Upper are then both zero.</summary>
    public bool Unlimited { get; init; }
    public List<Part> Parts { get; init; } = [];

    [JsonIgnore] public double MassKg => Parts.Sum(p => p.MassKg);
    [JsonIgnore] public double CadMassKg => Parts.Sum(p => p.CadMassKg);

    /// <summary>Mass-weighted centre in the body frame; geometric mean of part origins when massless.</summary>
    [JsonIgnore]
    public Vec3 Com
    {
        get
        {
            double m = MassKg;
            if (Parts.Count == 0) return Vec3.Zero;
            if (m <= 1e-9) return Parts.Aggregate(Vec3.Zero, (s, p) => s + p.Com) / Parts.Count;
            return Parts.Aggregate(Vec3.Zero, (s, p) => s + p.Com * p.MassKg) / m;
        }
    }

    /// <summary>Moment of inertia about the joint axis through the body origin, parts as point masses. kg·m².</summary>
    [JsonIgnore]
    public double InertiaAboutAxis => Parts.Sum(p =>
    {
        var along = Axis * p.Com.Dot(Axis);
        var radial = p.Com - along;
        return p.MassKg * radial.Dot(radial);
    });
}

public enum FrameKind
{
    /// <summary>A mate connector: a leaf link with no geometry.</summary>
    Connector,
    /// <summary>The origin of a sub-assembly: no geometry of its own, but parts hang off it.</summary>
    AssemblyOrigin,
}

/// <summary>A named reference frame riding on a body.</summary>
public sealed record Frame(string Name, string Body, Pose Pose, FrameKind Kind);

/// <summary>The reduced robot: a handful of rigid bodies, their joints and named frames. Serialised as model.json.</summary>
public sealed class RobotModel
{
    public const string ChassisName = "chassis";

    public required string Name { get; init; }
    public List<Body> Bodies { get; init; } = [];
    public List<Frame> Frames { get; init; } = [];
    /// <summary>What is solid, worked out from the CAD on import: boxes in the robot frame with every joint at zero.</summary>
    public List<ColliderConfig> Colliders { get; set; } = [];
    /// <summary>How passive parts move, worked out from the CAD on import for those robot.json gives no points for.</summary>
    public List<PassiveConfig> Passives { get; set; } = [];

    [JsonIgnore] public Body Chassis => Bodies[0];
    public Body GetBody(string name) => Bodies.First(b => b.Name == name);
    public Frame? FindFrame(string name) => Frames.FirstOrDefault(f => f.Name == name);

    /// <summary>
    /// Whole-robot mass properties with every joint at zero, parts as point masses: total mass, centre
    /// of mass in the chassis frame, and moments of inertia about axes through it along chassis x, y and z.
    /// </summary>
    public (double MassKg, Vec3 Com, Vec3 Inertia) MassProperties()
    {
        var points = Bodies.SelectMany(b => { var pose = ZeroPoseInChassis(b.Name); return b.Parts.Select(p => (p.MassKg, At: pose.Apply(p.Com))); }).ToList();
        double mass = points.Sum(p => p.MassKg);
        if (mass <= 1e-9) return (0, Vec3.Zero, Vec3.Zero);
        var com = points.Aggregate(Vec3.Zero, (s, p) => s + p.At * p.MassKg) / mass;
        double ix = 0, iy = 0, iz = 0;
        foreach (var (m, at) in points)
        {
            var d = at - com;
            ix += m * (d.Y * d.Y + d.Z * d.Z);
            iy += m * (d.X * d.X + d.Z * d.Z);
            iz += m * (d.X * d.X + d.Y * d.Y);
        }
        return (mass, com, new Vec3(ix, iy, iz));
    }

    /// <summary>Height, metres, at which mass the CAD does not show is taken to sit: bumpers, wiring, fasteners and the like are low on a robot.</summary>
    public const double UnmodelledMassHeightM = 0.10;

    /// <summary>
    /// The robot's centre of mass, given the CAD's estimate and what the robot really weighs. A CAD
    /// model nearly always comes out lighter than the robot: bumpers, wiring, fasteners and
    /// pneumatics are missing or weightless. That missing mass is low and roughly central, so it is
    /// put over the middle of the drivetrain at <see cref="UnmodelledMassHeightM"/>. Leaving it out
    /// puts the centre of mass too high and the robot tips when it brakes.
    /// </summary>
    public static Vec3 CentreOfMass(Vec3 cadCom, double cadMassKg, double realMassKg)
    {
        if (cadMassKg <= 0 || realMassKg <= cadMassKg) return cadCom;
        double share = cadMassKg / realMassKg;
        return new Vec3(cadCom.X * share, cadCom.Y * share, cadCom.Z * share + UnmodelledMassHeightM * (1 - share));
    }

    /// <summary>Pose of a body frame in the chassis frame with every joint at zero.</summary>
    public Pose ZeroPoseInChassis(string bodyName)
    {
        var pose = Pose.Identity;
        for (var b = GetBody(bodyName); b.Parent != null; b = GetBody(b.Parent))
            pose = b.Origin * pose;
        return pose;
    }

    /// <summary>
    /// Pose of a body frame in the chassis frame for the given joint positions (radians or metres,
    /// keyed by body name; missing bodies sit at zero).
    /// </summary>
    public Pose PoseInChassis(string bodyName, IReadOnlyDictionary<string, double> positions)
    {
        var pose = Pose.Identity;
        for (var b = GetBody(bodyName); b.Parent != null; b = GetBody(b.Parent))
        {
            double q = positions.GetValueOrDefault(b.Name);
            var motion = b.JointType == BodyJointType.Prismatic
                ? new Pose(Mat3.Identity, b.Axis * q)
                : new Pose(Mat3.FromAxisAngle(b.Axis, q), Vec3.Zero);
            pose = b.Origin * motion * pose;
        }
        return pose;
    }

    public static readonly JsonSerializerOptions Json = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        WriteIndented = true,
        Converters = { new JsonStringEnumConverter(JsonNamingPolicy.CamelCase), new Vec3Converter(), new PoseConverter() },
    };

    public string ToJson() => JsonSerializer.Serialize(this, Json);
    public static RobotModel FromJson(string json) =>
        JsonSerializer.Deserialize<RobotModel>(json, Json) ?? throw new FormatException("Empty model.json.");
}

internal sealed class Vec3Converter : JsonConverter<Vec3>
{
    public override Vec3 Read(ref Utf8JsonReader reader, Type t, JsonSerializerOptions o) =>
        Vec3.FromArray(JsonSerializer.Deserialize<double[]>(ref reader, o)!);
    public override void Write(Utf8JsonWriter w, Vec3 v, JsonSerializerOptions o) =>
        JsonSerializer.Serialize(w, v.ToArray(), o);
}

/// <summary>Pose as { "t": [x,y,z], "r": [nine row-major values] }.</summary>
internal sealed class PoseConverter : JsonConverter<Pose>
{
    private sealed record Dto(double[] T, double[] R);
    public override Pose Read(ref Utf8JsonReader reader, Type t, JsonSerializerOptions o)
    {
        var d = JsonSerializer.Deserialize<Dto>(ref reader, o)!;
        return new Pose(Mat3.FromArray(d.R), Vec3.FromArray(d.T));
    }
    public override void Write(Utf8JsonWriter w, Pose p, JsonSerializerOptions o) =>
        JsonSerializer.Serialize(w, new Dto(p.T.ToArray(), p.R.ToArray()), o);
}
