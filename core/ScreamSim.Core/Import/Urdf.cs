using System.Globalization;
using System.Xml.Linq;
using ScreamSim.Core.Geometry;

namespace ScreamSim.Core.Import;

public enum UrdfJointType { Fixed, Revolute, Continuous, Prismatic, Other }

public sealed record UrdfVisual(string MeshFile, Pose Origin, double[] Rgba);

public sealed class UrdfLink
{
    public required string Name { get; init; }
    /// <summary>Mass in kg; 0 when the link has no inertial element.</summary>
    public double Mass { get; init; }
    public bool HasInertial { get; init; }
    /// <summary>Centre of mass in the link frame.</summary>
    public Vec3 Com { get; init; }
    public List<UrdfVisual> Visuals { get; } = [];
}

public sealed class UrdfJoint
{
    public required string Name { get; init; }
    public required UrdfJointType Type { get; init; }
    public required string Parent { get; init; }
    public required string Child { get; init; }
    /// <summary>Pose of the child link frame in the parent link frame at joint position zero.</summary>
    public Pose Origin { get; init; } = Pose.Identity;
    /// <summary>Joint axis in the child link frame.</summary>
    public Vec3 Axis { get; init; } = Vec3.UnitZ;
    public double? Lower { get; init; }
    public double? Upper { get; init; }
}

public sealed class UrdfModel
{
    public required string Name { get; init; }
    public Dictionary<string, UrdfLink> Links { get; } = new(StringComparer.Ordinal);
    public List<UrdfJoint> Joints { get; } = [];

    /// <summary>Joint whose child is the given link.</summary>
    public Dictionary<string, UrdfJoint> ParentJoint { get; } = new(StringComparer.Ordinal);
    /// <summary>Joints whose parent is the given link.</summary>
    public Dictionary<string, List<UrdfJoint>> ChildJoints { get; } = new(StringComparer.Ordinal);

    public string Root { get; private set; } = "";

    internal void Index()
    {
        foreach (var j in Joints)
        {
            ParentJoint[j.Child] = j;
            if (!ChildJoints.TryGetValue(j.Parent, out var list)) ChildJoints[j.Parent] = list = [];
            list.Add(j);
        }
        var roots = Links.Keys.Where(l => !ParentJoint.ContainsKey(l)).ToList();
        if (roots.Count != 1)
            throw new FormatException($"URDF must have exactly one root link; found {roots.Count}.");
        Root = roots[0];
    }

    public IEnumerable<UrdfJoint> ChildrenOf(string link) =>
        ChildJoints.TryGetValue(link, out var list) ? list : [];
}

/// <summary>Reads the subset of URDF that Onshape's exporter writes.</summary>
public static class UrdfParser
{
    public static UrdfModel Parse(Stream stream) => Parse(XDocument.Load(stream));

    public static UrdfModel Parse(XDocument doc)
    {
        var robot = doc.Root ?? throw new FormatException("Empty URDF.");
        if (robot.Name.LocalName != "robot") throw new FormatException("Root element is not <robot>.");
        var model = new UrdfModel { Name = (string?)robot.Attribute("name") ?? "robot" };

        foreach (var e in robot.Elements("link"))
        {
            var inertial = e.Element("inertial");
            var link = new UrdfLink
            {
                Name = Required(e, "name"),
                HasInertial = inertial != null,
                Mass = Num(inertial?.Element("mass")?.Attribute("value")) ?? 0,
                Com = Vec(inertial?.Element("origin")?.Attribute("xyz")) ?? Vec3.Zero,
            };
            foreach (var v in e.Elements("visual"))
            {
                var file = (string?)v.Element("geometry")?.Element("mesh")?.Attribute("filename");
                if (file == null) continue;
                var rgba = (string?)v.Element("material")?.Element("color")?.Attribute("rgba");
                link.Visuals.Add(new UrdfVisual(
                    MeshFileName(file),
                    ReadOrigin(v.Element("origin")),
                    rgba != null ? Numbers(rgba) : [0.7, 0.7, 0.7, 1]));
            }
            model.Links.Add(link.Name, link);
        }

        foreach (var e in robot.Elements("joint"))
        {
            var limit = e.Element("limit");
            model.Joints.Add(new UrdfJoint
            {
                Name = Required(e, "name"),
                Type = ((string?)e.Attribute("type")) switch
                {
                    "fixed" => UrdfJointType.Fixed,
                    "revolute" => UrdfJointType.Revolute,
                    "continuous" => UrdfJointType.Continuous,
                    "prismatic" => UrdfJointType.Prismatic,
                    _ => UrdfJointType.Other,
                },
                Parent = Required(e.Element("parent") ?? throw new FormatException("Joint without parent."), "link"),
                Child = Required(e.Element("child") ?? throw new FormatException("Joint without child."), "link"),
                Origin = ReadOrigin(e.Element("origin")),
                Axis = (Vec(e.Element("axis")?.Attribute("xyz")) ?? Vec3.UnitZ).Normalized(),
                Lower = Num(limit?.Attribute("lower")),
                Upper = Num(limit?.Attribute("upper")),
            });
        }

        model.Index();
        return model;
    }

    /// <summary>"package://name/meshes/Part.gltf" becomes "Part.gltf".</summary>
    private static string MeshFileName(string uri)
    {
        int slash = uri.LastIndexOf('/');
        return slash >= 0 ? uri[(slash + 1)..] : uri;
    }

    private static Pose ReadOrigin(XElement? origin) => Pose.FromXyzRpy(
        Vec(origin?.Attribute("xyz")) ?? Vec3.Zero,
        Vec(origin?.Attribute("rpy")) ?? Vec3.Zero);

    private static string Required(XElement e, string attr) =>
        (string?)e.Attribute(attr) ?? throw new FormatException($"<{e.Name.LocalName}> is missing '{attr}'.");

    private static double? Num(XAttribute? a) =>
        a == null ? null : double.Parse(a.Value, CultureInfo.InvariantCulture);

    private static Vec3? Vec(XAttribute? a)
    {
        if (a == null) return null;
        var n = Numbers(a.Value);
        return n.Length == 3 ? new Vec3(n[0], n[1], n[2]) : throw new FormatException($"Expected 3 numbers, got '{a.Value}'.");
    }

    private static double[] Numbers(string text) => text
        .Split(' ', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries)
        .Select(s => double.Parse(s, CultureInfo.InvariantCulture))
        .ToArray();
}
