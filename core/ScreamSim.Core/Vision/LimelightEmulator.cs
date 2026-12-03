using System.Text.Json;
using ScreamSim.Core.Geometry;

namespace ScreamSim.Core.Vision;

/// <summary>One AprilTag on the field. Normal is the direction the printed face points.</summary>
public sealed record AprilTag(int Id, Vec3 Position, Vec3 Normal);

public sealed record AprilTagField(IReadOnlyList<AprilTag> Tags, double Length, double Width)
{
    /// <summary>Read WPILib's AprilTag layout JSON (the format of AprilTagFieldLayout and PathPlanner).</summary>
    public static AprilTagField FromJson(string json)
    {
        using var doc = JsonDocument.Parse(json);
        var tags = new List<AprilTag>();
        foreach (var t in doc.RootElement.GetProperty("tags").EnumerateArray())
        {
            var tr = t.GetProperty("pose").GetProperty("translation");
            var q = t.GetProperty("pose").GetProperty("rotation").GetProperty("quaternion");
            double w = q.GetProperty("W").GetDouble(), x = q.GetProperty("X").GetDouble(), y = q.GetProperty("Y").GetDouble(), z = q.GetProperty("Z").GetDouble();
            // The tag faces along its own +x axis: rotate (1, 0, 0) by the quaternion.
            var normal = new Vec3(1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w));
            tags.Add(new AprilTag(t.GetProperty("ID").GetInt32(),
                new Vec3(tr.GetProperty("x").GetDouble(), tr.GetProperty("y").GetDouble(), tr.GetProperty("z").GetDouble()), normal.Normalized()));
        }
        var field = doc.RootElement.GetProperty("field");
        return new AprilTagField(tags, field.GetProperty("length").GetDouble(), field.GetProperty("width").GetDouble());
    }
}

/// <summary>Where a camera sits on the robot and what it can see.</summary>
public sealed class CameraMount
{
    public required string Name { get; init; }
    /// <summary>Lens position in the robot frame (x forward, y left, z up), metres.</summary>
    public Vec3 Position { get; init; }
    /// <summary>Direction the lens points, degrees counter-clockwise from robot-forward seen from above.</summary>
    public double YawDeg { get; init; }
    /// <summary>Upward tilt of the lens, degrees.</summary>
    public double PitchDeg { get; init; }
    public double HorizontalFovDeg { get; init; } = 82;     // Limelight 3G
    public double VerticalFovDeg { get; init; } = 56.2;
    public double MaxRangeM { get; init; } = 6.5;
    /// <summary>Largest angle between the tag's face and the line of sight at which it is still decoded.</summary>
    public double MaxSkewDeg { get; init; } = 65;

    /// <summary>
    /// The same camera after the part it rides on has moved: <paramref name="motion"/> takes a point
    /// fixed to that part from where it was with every joint at zero to where it is now, robot frame.
    /// </summary>
    public CameraMount MovedBy(Pose motion)
    {
        double yaw = YawDeg * System.Math.PI / 180, pitch = PitchDeg * System.Math.PI / 180;
        var forward = motion.Rotate(new Vec3(System.Math.Cos(pitch) * System.Math.Cos(yaw), System.Math.Cos(pitch) * System.Math.Sin(yaw), System.Math.Sin(pitch)));
        return new CameraMount
        {
            Name = Name,
            Position = motion.Apply(Position),
            YawDeg = System.Math.Atan2(forward.Y, forward.X) * 180 / System.Math.PI,
            PitchDeg = System.Math.Asin(System.Math.Clamp(forward.Z, -1, 1)) * 180 / System.Math.PI,
            HorizontalFovDeg = HorizontalFovDeg, VerticalFovDeg = VerticalFovDeg, MaxRangeM = MaxRangeM, MaxSkewDeg = MaxSkewDeg,
        };
    }
}

/// <summary>One tag as one camera saw it.</summary>
public sealed record TagSighting(int Id, double TxDeg, double TyDeg, double AreaPercent, double DistToCamera, double DistToRobot, double Ambiguity);

/// <summary>What a Limelight would publish for one frame.</summary>
public sealed class LimelightFrame
{
    public IReadOnlyList<TagSighting> Tags { get; init; } = [];
    public bool HasTarget => Tags.Count > 0;
    /// <summary>The primary target: the tag filling most of the image.</summary>
    public TagSighting? Primary => Tags.Count == 0 ? null : Tags.MaxBy(t => t.AreaPercent);
    /// <summary>botpose_wpiblue: MegaTag1, position and heading both from the tags.</summary>
    public double[] BotposeBlue { get; init; } = new double[11];
    /// <summary>botpose_orb_wpiblue: MegaTag2, heading taken from the gyro.</summary>
    public double[] BotposeOrbBlue { get; init; } = new double[11];
}

/// <summary>
/// Produces the NetworkTables values a Limelight would, from the simulator's true robot pose:
/// which tags are in view, the targeting angles, and noisy pose estimates in the array layout
/// LimelightHelpers parses. Noise grows with distance and shrinks with the number of tags seen.
/// </summary>
public sealed class LimelightEmulator(CameraMount mount, AprilTagField field, int seed = 4766)
{
    private const double TagSizeM = 0.1651;
    private readonly Random _rng = new(seed);

    /// <summary>Where the camera is now. The host replaces it each frame for a camera that rides on a mechanism.</summary>
    public CameraMount Mount { get; set; } = mount;

    /// <param name="position">True robot position on the field, metres.</param>
    /// <param name="heading">True robot heading, radians.</param>
    /// <param name="latencyMs">Age of the image this frame describes, reported in the pose arrays.</param>
    public LimelightFrame Capture(Vec2 position, double heading, double latencyMs)
    {
        var m = Mount;
        double yaw = heading + m.YawDeg * System.Math.PI / 180, pitch = m.PitchDeg * System.Math.PI / 180;
        var forward = new Vec3(System.Math.Cos(pitch) * System.Math.Cos(yaw), System.Math.Cos(pitch) * System.Math.Sin(yaw), System.Math.Sin(pitch));
        var left = new Vec3(-System.Math.Sin(yaw), System.Math.Cos(yaw), 0);
        var up = forward.Cross(left);
        var mountOffset = new Vec2(m.Position.X, m.Position.Y).Rotate(heading);
        var camera = new Vec3(position.X + mountOffset.X, position.Y + mountOffset.Y, m.Position.Z);

        double halfH = m.HorizontalFovDeg / 2 * System.Math.PI / 180, halfV = m.VerticalFovDeg / 2 * System.Math.PI / 180;
        double minFacing = System.Math.Cos(m.MaxSkewDeg * System.Math.PI / 180);
        var seen = new List<TagSighting>();
        var seenAt = new List<Vec3>();
        foreach (var tag in field.Tags)
        {
            var v = tag.Position - camera;
            double dist = v.Length, f = v.Dot(forward);
            if (f < 0.1 || dist > m.MaxRangeM) continue;
            double tx = -System.Math.Atan2(v.Dot(left), f), ty = System.Math.Atan2(v.Dot(up), f);
            if (System.Math.Abs(tx) > halfH || System.Math.Abs(ty) > halfV) continue;
            double facing = tag.Normal.Dot(v * (-1 / dist));
            if (facing < minFacing) continue;

            double area = 100 * TagSizeM * TagSizeM * facing / (4 * dist * dist * System.Math.Tan(halfH) * System.Math.Tan(halfV));
            double toRobot = (tag.Position - new Vec3(position.X, position.Y, 0)).Length;
            // A lone tag far away or seen nearly face-on is where the two pose solutions get confused.
            double ambiguity = System.Math.Clamp(0.03 * dist * dist, 0.02, 0.95);
            seen.Add(new TagSighting(tag.Id, tx * 180 / System.Math.PI, ty * 180 / System.Math.PI, area, dist, toRobot, ambiguity));
            seenAt.Add(tag.Position);
        }

        var frame = new LimelightFrame { Tags = seen };
        if (seen.Count == 0)
        {
            frame.BotposeBlue[6] = frame.BotposeOrbBlue[6] = latencyMs;
            return frame;
        }

        double avgDist = seen.Average(t => t.DistToCamera), avgArea = seen.Average(t => t.AreaPercent);
        double span = 0;
        for (int i = 0; i < seenAt.Count; i++)
            for (int j = i + 1; j < seenAt.Count; j++) span = System.Math.Max(span, (seenAt[i] - seenAt[j]).Length);
        double n = System.Math.Sqrt(seen.Count);

        // MegaTag1 solves heading from the tags too, so both position and heading wander with range.
        double xy1 = 0.012 * avgDist * avgDist / n, th1 = 0.6 * avgDist / n;
        // MegaTag2 is given the gyro heading, which removes most of the position error as well.
        double xy2 = 0.005 * avgDist * avgDist / n;
        return new LimelightFrame
        {
            Tags = seen,
            BotposeBlue = Pack(position.X + Gauss() * xy1, position.Y + Gauss() * xy1, heading * 180 / System.Math.PI + Gauss() * th1),
            BotposeOrbBlue = Pack(position.X + Gauss() * xy2, position.Y + Gauss() * xy2, heading * 180 / System.Math.PI),
        };

        double[] Pack(double x, double y, double yawDeg)
        {
            // x, y, z, roll, pitch, yaw, latency, tag count, tag span, average distance, average
            // area, then seven values per tag: id, tx, ty, area, distance to camera, distance to robot, ambiguity.
            var a = new double[11 + 7 * seen.Count];
            a[0] = x; a[1] = y; a[5] = System.Math.IEEERemainder(yawDeg, 360);
            a[6] = latencyMs; a[7] = seen.Count; a[8] = span; a[9] = avgDist; a[10] = avgArea;
            for (int i = 0; i < seen.Count; i++)
            {
                var t = seen[i];
                int o = 11 + 7 * i;
                a[o] = t.Id; a[o + 1] = t.TxDeg; a[o + 2] = t.TyDeg; a[o + 3] = t.AreaPercent;
                a[o + 4] = t.DistToCamera; a[o + 5] = t.DistToRobot; a[o + 6] = t.Ambiguity;
            }
            return a;
        }
    }

    private double Gauss()
    {
        double u1 = 1 - _rng.NextDouble(), u2 = _rng.NextDouble();
        return System.Math.Sqrt(-2 * System.Math.Log(u1)) * System.Math.Cos(2 * System.Math.PI * u2);
    }
}
