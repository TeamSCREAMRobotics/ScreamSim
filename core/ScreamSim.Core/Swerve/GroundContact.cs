using ScreamSim.Core.Geometry;

namespace ScreamSim.Core.Swerve;

/// <summary>
/// A rigid body's state in field coordinates (x down the field, y to the left, z up).
/// Position and velocity are those of the robot origin: the point on the floor under the centre of
/// the drivetrain when the robot stands level. Rotation takes robot axes (x forward, y left, z up)
/// to field axes.
/// </summary>
public readonly record struct BodyState(Vec3 Position, Mat3 Rotation, Vec3 Velocity, Vec3 AngularVelocity)
{
    public Vec3 PointToField(Vec3 robotPoint) => Rotation * robotPoint + Position;
    public Vec3 VelocityAt(Vec3 fieldPoint) => Velocity + AngularVelocity.Cross(fieldPoint - Position);

    /// <summary>Compass heading of the robot's forward axis over the floor, radians, CCW positive.</summary>
    public double Heading => System.Math.Atan2(Rotation.M10, Rotation.M00);
    /// <summary>Nose-up pitch, radians.</summary>
    public double Pitch => System.Math.Asin(System.Math.Clamp(Rotation.M20, -1, 1));
    /// <summary>Left-side-up roll, radians.</summary>
    public double Roll => System.Math.Atan2(Rotation.M21, Rotation.M22);
    /// <summary>Velocity of the robot origin along the robot's own axes.</summary>
    public Vec3 BodyVelocity => Rotation.Transpose() * Velocity;
    /// <summary>Angular velocity about the robot's own axes: x roll (left side rising), y pitch (nose dropping), z yaw.</summary>
    public Vec3 BodyAngularVelocity => Rotation.Transpose() * AngularVelocity;

    /// <summary>A robot standing at a floor position with a heading, nose-up pitch and left-up roll.</summary>
    public static BodyState At(double x, double y, double z, double heading, double pitch = 0, double roll = 0) =>
        new(new Vec3(x, y, z), Mat3.FromRpy(roll, -pitch, heading), Vec3.Zero, Vec3.Zero);
}

/// <summary>A force acting at a point, both in field coordinates.</summary>
public readonly record struct PointForce(Vec3 Point, Vec3 Force);

public sealed class GroundContactConfig
{
    public required double MassKg { get; init; }
    /// <summary>Where each wheel touches the floor, in the robot frame (x forward, y left), metres.</summary>
    public required IReadOnlyList<Vec2> WheelPositions { get; init; }
    /// <summary>
    /// How far the robot settles into tread and carpet under its own weight, metres. This sets the
    /// stiffness of each wheel's contact; a swerve module has no suspension, so it is small.
    /// </summary>
    public double SagM { get; init; } = 0.002;
    /// <summary>Damping of the contact as a fraction of critical. Carpet does not bounce much.</summary>
    public double DampingRatio { get; init; } = 0.8;
    /// <summary>
    /// Points on the frame and bumpers that can touch the floor when the robot tips or lands hard,
    /// robot frame, metres. They slide rather than roll.
    /// </summary>
    public IReadOnlyList<Vec3> Skids { get; init; } = [];
    public double SkidFriction { get; init; } = 0.5;
    public double Gravity { get; init; } = 9.80665;
}

/// <summary>
/// What holds a free rigid body off the floor: a stiff, damped contact under each wheel, pushing
/// along the surface normal. From it come the load on every wheel (so grip follows weight transfer
/// and vanishes in the air) and the directions in which the tread's forces act. Nothing here moves
/// the body: the caller applies the forces to its own rigid body.
/// </summary>
public sealed class GroundContact
{
    private readonly double _stiffness, _damping;
    private readonly Vec3[] _point, _normal;
    private readonly double[] _load;

    public GroundContactConfig Config { get; }
    /// <summary>Force the floor carries under each wheel, newtons; zero when the wheel is off the ground.</summary>
    public IReadOnlyList<double> Loads => _load;

    public GroundContact(GroundContactConfig config)
    {
        Config = config;
        int n = config.WheelPositions.Count;
        _stiffness = config.MassKg * config.Gravity / n / config.SagM;
        _damping = 2 * config.DampingRatio * System.Math.Sqrt(_stiffness * config.MassKg / n);
        _point = new Vec3[n];
        _normal = new Vec3[n];
        _load = new double[n];
    }

    /// <summary>Find each wheel's contact and load for the body's present state.</summary>
    /// <param name="surface">Height of the driving surface and its gradient at a field point.</param>
    public void Update(BodyState body, Func<double, double, (double Height, Vec2 Gradient)> surface)
    {
        for (int i = 0; i < _load.Length; i++)
        {
            var w = Config.WheelPositions[i];
            _load[i] = Press(body, new Vec3(w.X, w.Y, 0), surface, out _point[i], out _normal[i]);
        }
    }

    /// <summary>Spring and damper along the surface normal at one body point. Returns the normal force.</summary>
    private double Press(BodyState body, Vec3 robotPoint, Func<double, double, (double Height, Vec2 Gradient)> surface, out Vec3 point, out Vec3 normal)
    {
        point = body.PointToField(robotPoint);
        var (height, grad) = surface(point.X, point.Y);
        normal = new Vec3(-grad.X, -grad.Y, 1).Normalized();
        double depth = (height - point.Z) * normal.Z;
        if (depth <= 0) return 0;
        double closing = -body.VelocityAt(point).Dot(normal);
        return System.Math.Max(0, _stiffness * depth + _damping * closing);
    }

    /// <summary>
    /// Total force on the body at a wheel: the floor's push along the normal, plus the tread force
    /// from the swerve model laid into the surface.
    /// </summary>
    /// <param name="tread">Tread force in the robot frame: x along robot-forward, y to its left.</param>
    public PointForce WheelForce(BodyState body, int wheel, Vec2 tread)
    {
        var n = _normal[wheel];
        if (_load[wheel] <= 0) return new PointForce(_point[wheel], Vec3.Zero);
        // Robot-forward and robot-left, pressed flat onto the surface under this wheel.
        var forward = body.Rotation * new Vec3(1, 0, 0);
        forward = (forward - n * forward.Dot(n)).Normalized();
        var left = n.Cross(forward);
        return new PointForce(_point[wheel], n * _load[wheel] + forward * tread.X + left * tread.Y);
    }

    /// <summary>Forces on the frame points that are touching the floor: support, and friction against sliding.</summary>
    public IEnumerable<PointForce> SkidForces(BodyState body, Func<double, double, (double Height, Vec2 Gradient)> surface)
    {
        foreach (var skid in Config.Skids)
        {
            double load = Press(body, skid, surface, out var point, out var normal);
            if (load <= 0) continue;
            var v = body.VelocityAt(point);
            var slide = v - normal * v.Dot(normal);
            // Friction opposes sliding, easing in below a few centimetres per second so it cannot chatter.
            var friction = slide.Length > 1e-9 ? slide.Normalized() * (-Config.SkidFriction * load * System.Math.Min(1, slide.Length / 0.05)) : Vec3.Zero;
            yield return new PointForce(point, normal * load + friction);
        }
    }
}
