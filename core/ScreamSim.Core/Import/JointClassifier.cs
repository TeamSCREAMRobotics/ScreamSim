namespace ScreamSim.Core.Import;

public enum JointClass
{
    /// <summary>A fixed joint. Merged on reduction.</summary>
    Fixed,
    /// <summary>Stub the exporter leaves where it cut a closed kinematic loop. Dropped with its link.</summary>
    LoopClosureStub,
    /// <summary>One leg of a cylindrical or planar mate, exported as a chain through dummy links. Locked.</summary>
    CompoundMate,
    /// <summary>Revolute or prismatic with real limits. Offered to the user as a mechanism.</summary>
    MechanismCandidate,
    /// <summary>Free-spinning continuous joint (wheel, roller, gear). Locked; may spin visually.</summary>
    Spinner,
}

/// <summary>Sorts the movable joints of an Onshape URDF export into real mechanisms and export artifacts.</summary>
public static class JointClassifier
{
    /// <summary>Limits beyond this (metres or radians) are the exporter's "unlimited" placeholder of ±10000.</summary>
    public const double UnlimitedThreshold = 100.0;

    private const string LoopClosureMarker = "_loop_closure";

    public static Dictionary<string, JointClass> Classify(UrdfModel model)
    {
        var dummies = FindDummyLinks(model);
        var result = new Dictionary<string, JointClass>(StringComparer.Ordinal);
        foreach (var j in model.Joints)
            result[j.Name] = ClassifyOne(j, dummies);
        return result;
    }

    public static bool IsLoopClosure(UrdfJoint j) =>
        j.Name.Contains(LoopClosureMarker, StringComparison.Ordinal) ||
        j.Child.Contains(LoopClosureMarker, StringComparison.Ordinal);

    /// <summary>True when the joint has real stops, not the exporter's placeholder for none.</summary>
    public static bool HasLimits(UrdfJoint j) =>
        j.Type != UrdfJointType.Continuous && j.Lower is { } lo && j.Upper is { } hi &&
        System.Math.Abs(lo) < UnlimitedThreshold && System.Math.Abs(hi) < UnlimitedThreshold;

    private static JointClass ClassifyOne(UrdfJoint j, HashSet<string> dummies)
    {
        if (IsLoopClosure(j)) return JointClass.LoopClosureStub;
        if (j.Type == UrdfJointType.Fixed) return JointClass.Fixed;
        if (dummies.Contains(j.Child) || dummies.Contains(j.Parent)) return JointClass.CompoundMate;

        bool finite = HasLimits(j);
        return j.Type switch
        {
            UrdfJointType.Revolute or UrdfJointType.Prismatic when finite => JointClass.MechanismCandidate,
            UrdfJointType.Prismatic => JointClass.CompoundMate,
            _ => JointClass.Spinner,
        };
    }

    /// <summary>
    /// A dummy link has no geometry and no mass and hangs off a movable joint. The exporter inserts
    /// them to express a multi-degree-of-freedom mate as a chain of single-degree joints.
    /// </summary>
    private static HashSet<string> FindDummyLinks(UrdfModel model)
    {
        var set = new HashSet<string>(StringComparer.Ordinal);
        foreach (var j in model.Joints)
        {
            if (j.Type == UrdfJointType.Fixed) continue;
            var child = model.Links[j.Child];
            if (child.Visuals.Count == 0 && child.Mass <= 0) set.Add(child.Name);
        }
        return set;
    }
}
