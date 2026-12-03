using ScreamSim.Core.Geometry;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Import;

/// <summary>Move a part, and everything fastened beyond it, onto another body.</summary>
public sealed record Reassignment(string Link, string Body);

public sealed class ReduceOptions
{
    /// <summary>URDF joint name to body name, for each joint that stays movable.</summary>
    public Dictionary<string, string> Mechanisms { get; init; } = new(StringComparer.Ordinal);
    public List<Reassignment> Reassignments { get; init; } = [];
    /// <summary>Where the URDF root sits in the robot frame: turns the CAD so that the robot's front is +x.</summary>
    public Pose RootPose { get; init; } = Pose.Identity;

    /// <summary>The turn that brings a CAD axis ("+x", "-x", "+y" or "-y") round to robot-forward.</summary>
    public static Pose RootPoseFor(string forward) => new(Mat3.FromRpy(0, 0, forward.Trim().ToLowerInvariant() switch
    {
        "+y" or "y" => -System.Math.PI / 2,
        "-x" => System.Math.PI,
        "-y" => System.Math.PI / 2,
        _ => 0,
    }), Vec3.Zero);
}

/// <summary>
/// Collapses a one-link-per-part URDF into a few rigid bodies: every joint that is not a selected
/// mechanism is locked at zero and the links on either side are merged.
/// </summary>
public static class ModelReducer
{
    private static readonly System.Text.RegularExpressions.Regex InstanceSuffix =
        new(@"__\d+_(_\d+)?$", System.Text.RegularExpressions.RegexOptions.Compiled);

    public static RobotModel Reduce(UrdfModel urdf, ReduceOptions options)
    {
        var classes = JointClassifier.Classify(urdf);
        foreach (var name in options.Mechanisms.Keys)
        {
            if (!classes.TryGetValue(name, out var c))
                throw new ArgumentException($"No joint named '{name}' in the URDF.");
            // A joint with no stops is normally a wheel or a roller and stays locked, but one named as a
            // mechanism is taken at its word: a turret that can go all the way round.
            if (c is not (JointClass.MechanismCandidate or JointClass.Spinner))
                throw new ArgumentException($"Joint '{name}' is {c}, not a mechanism candidate.");
        }

        // World pose (root frame, all joints at zero) and owning body for every surviving link.
        var world = new Dictionary<string, Pose>(StringComparer.Ordinal) { [urdf.Root] = options.RootPose };
        var bodyOf = new Dictionary<string, string>(StringComparer.Ordinal) { [urdf.Root] = RobotModel.ChassisName };
        var order = new List<string> { urdf.Root };
        // Body name -> (joint, parent body), in discovery order so parents come first.
        var bodyJoints = new List<(string Body, UrdfJoint Joint, string ParentBody)>();

        for (int i = 0; i < order.Count; i++)
        {
            string link = order[i];
            foreach (var j in urdf.ChildrenOf(link))
            {
                if (classes[j.Name] == JointClass.LoopClosureStub) continue; // drop stub and its subtree
                world[j.Child] = world[link] * j.Origin;
                if (options.Mechanisms.TryGetValue(j.Name, out var bodyName))
                {
                    bodyOf[j.Child] = bodyName;
                    bodyJoints.Add((bodyName, j, bodyOf[link]));
                }
                else bodyOf[j.Child] = bodyOf[link];
                order.Add(j.Child);
            }
        }

        var bodyNames = new HashSet<string>(bodyJoints.Select(b => b.Body)) { RobotModel.ChassisName };
        foreach (var r in options.Reassignments)
        {
            if (!bodyOf.TryGetValue(r.Link, out var from))
                throw new ArgumentException($"Cannot reassign '{r.Link}': no such link.");
            if (!bodyNames.Contains(r.Body))
                throw new ArgumentException($"Cannot reassign '{r.Link}': no body named '{r.Body}'.");
            foreach (var l in RigidSubtree(urdf, classes, options, r.Link))
                if (bodyOf.TryGetValue(l, out var b) && b == from) bodyOf[l] = r.Body;
        }

        // Body frames in the root frame at zero. The chassis frame is the root frame.
        var bodyWorld = new Dictionary<string, Pose>(StringComparer.Ordinal) { [RobotModel.ChassisName] = Pose.Identity };
        foreach (var (body, joint, _) in bodyJoints) bodyWorld[body] = world[joint.Child];

        var bodies = new Dictionary<string, Body>(StringComparer.Ordinal)
        {
            [RobotModel.ChassisName] = new Body { Name = RobotModel.ChassisName },
        };
        foreach (var (body, joint, parent) in bodyJoints)
        {
            bodies[body] = new Body
            {
                Name = body,
                Parent = parent,
                SourceJoint = joint.Name,
                JointType = joint.Type == UrdfJointType.Prismatic ? BodyJointType.Prismatic : BodyJointType.Revolute,
                Origin = bodyWorld[parent].Inverse() * bodyWorld[body],
                Axis = joint.Axis,
                Lower = JointClassifier.HasLimits(joint) ? joint.Lower ?? 0 : 0,
                Upper = JointClassifier.HasLimits(joint) ? joint.Upper ?? 0 : 0,
                Unlimited = joint.Type != UrdfJointType.Prismatic && !JointClassifier.HasLimits(joint),
            };
        }

        var model = new RobotModel { Name = urdf.Name };
        model.Bodies.Add(bodies[RobotModel.ChassisName]);
        model.Bodies.AddRange(bodyJoints.Select(b => bodies[b.Body]));

        var dummies = new HashSet<string>(urdf.Joints
            .Where(j => classes[j.Name] == JointClass.CompoundMate)
            .SelectMany(j => new[] { j.Child, j.Parent })
            .Where(l => urdf.Links[l].Visuals.Count == 0 && urdf.Links[l].Mass <= 0));

        foreach (string name in order)
        {
            var link = urdf.Links[name];
            string body = bodyOf[name];
            var toBody = bodyWorld[body].Inverse() * world[name];

            foreach (var v in link.Visuals)
            {
                bodies[body].Parts.Add(new Part
                {
                    Link = name,
                    MeshFile = v.MeshFile,
                    Pose = toBody * v.Origin,
                    Rgba = v.Rgba,
                    // A link with several visuals is rare; give the mass to the first one only.
                    CadMassKg = ReferenceEquals(v, link.Visuals[0]) ? link.Mass : 0,
                    MassKg = ReferenceEquals(v, link.Visuals[0]) ? link.Mass : 0,
                    Com = toBody.Apply(link.Com),
                });
            }

            if (link.Visuals.Count == 0 && link.Mass < 1e-6 && name != urdf.Root && !dummies.Contains(name) &&
                urdf.ParentJoint[name].Type == UrdfJointType.Fixed)
            {
                // Sub-assembly origins carry Onshape's instance suffix, "name (1)" exported as "name__1_".
                bool leaf = !urdf.ChildrenOf(name).Any(j => classes[j.Name] != JointClass.LoopClosureStub);
                bool instance = InstanceSuffix.IsMatch(name);
                model.Frames.Add(new Frame(name, body, toBody,
                    leaf && !instance ? FrameKind.Connector : FrameKind.AssemblyOrigin));
            }
        }

        return model;
    }

    /// <summary>The link plus every link rigidly attached beyond it (stops at selected mechanisms and stubs).</summary>
    private static IEnumerable<string> RigidSubtree(
        UrdfModel urdf, Dictionary<string, JointClass> classes, ReduceOptions options, string start)
    {
        var stack = new Stack<string>();
        stack.Push(start);
        while (stack.Count > 0)
        {
            string link = stack.Pop();
            yield return link;
            foreach (var j in urdf.ChildrenOf(link))
            {
                if (classes[j.Name] == JointClass.LoopClosureStub) continue;
                if (options.Mechanisms.ContainsKey(j.Name)) continue;
                stack.Push(j.Child);
            }
        }
    }

    /// <summary>
    /// Proposes reassignments for two-sided mechanisms where the export left one side on the parent:
    /// a moving body holds a "left_*" part whose "right_*" twin (or the reverse) sits on another body.
    /// Only the root-most twin of each fastened group is returned.
    /// </summary>
    public static List<Reassignment> SuggestReassignments(UrdfModel urdf, RobotModel model)
    {
        var bodyOf = new Dictionary<string, string>(StringComparer.Ordinal);
        foreach (var b in model.Bodies)
            foreach (var p in b.Parts) bodyOf[p.Link] = b.Name;

        var picked = new Dictionary<string, string>(StringComparer.Ordinal); // twin link -> target body
        foreach (var b in model.Bodies.Where(b => b.Parent != null))
        {
            foreach (var p in b.Parts)
            {
                string? twin = Twin(p.Link);
                if (twin != null && bodyOf.TryGetValue(twin, out var twinBody) && twinBody != b.Name)
                    picked[twin] = b.Name;
            }
        }

        // Drop any twin that already has a picked ancestor within the same body.
        var result = new List<Reassignment>();
        foreach (var (link, target) in picked)
        {
            bool covered = false;
            for (string l = link; urdf.ParentJoint.TryGetValue(l, out var j); l = j.Parent)
            {
                if (!bodyOf.TryGetValue(j.Parent, out var pb) || pb != bodyOf[link]) break;
                if (picked.ContainsKey(j.Parent)) { covered = true; break; }
            }
            if (!covered) result.Add(new Reassignment(link, target));
        }
        return result.OrderBy(r => r.Link, StringComparer.Ordinal).ToList();
    }

    private static string? Twin(string link)
    {
        if (link.StartsWith("left_", StringComparison.Ordinal)) return "right_" + link[5..];
        if (link.StartsWith("right_", StringComparison.Ordinal)) return "left_" + link[6..];
        return null;
    }
}
