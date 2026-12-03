using ScreamSim.Core.Geometry;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Motors;

/// <summary>A CAD joint bound to its motors: the joint model plus the mapping to rotor units.</summary>
public sealed class Mechanism
{
    private const double TwoPi = 2 * System.Math.PI;

    public required string Name { get; init; }
    public required string Body { get; init; }
    public required JointModel Joint { get; init; }
    public required IReadOnlyList<int> Motors { get; init; }
    /// <summary>Joint position at which the rotor reads zero.</summary>
    public required double ZeroPosition { get; init; }
    /// <summary>+1 when positive rotor rotation raises the joint position, -1 otherwise.</summary>
    public required double Sign { get; init; }

    /// <summary>Rotor position in rotations, as the motor controller's sensor reads it.</summary>
    public double RotorRotations => Sign * (Joint.Position - ZeroPosition) * Joint.Config.Ratio / TwoPi;
    public double RotorRps => Sign * Joint.Velocity * Joint.Config.Ratio / TwoPi;

    /// <summary>
    /// Load on the joint from outside the mechanism, in joint units (newtons or newton metres along
    /// the joint's positive direction): the robot's weight on a climber, say. The host sets it.
    /// </summary>
    public double ExternalForce { get; set; }

    /// <summary>Advance with the leader's applied voltage, in the rotor's sign convention.</summary>
    public void Step(double rotorVolts, double dt) => Joint.Step(Sign * rotorVolts, dt, ExternalForce);

    /// <summary>
    /// Build a mechanism from a reduced body and its robot.json entry. Inertia and gravity treat the
    /// body as a point mass at its centre, which is what the available mass data supports.
    /// Assumes the chassis frame has z up.
    /// </summary>
    public static Mechanism Create(RobotModel model, MechanismConfig cfg, double gravity = 9.80665)
    {
        var body = model.Bodies.FirstOrDefault(b => b.SourceJoint == cfg.Joint)
            ?? throw new ArgumentException($"Mechanism '{cfg.Name}': the model has no body on joint '{cfg.Joint}'.");

        var inChassis = model.ZeroPoseInChassis(body.Name);
        var axis = inChassis.Rotate(body.Axis).Normalized();
        var com = inChassis.Rotate(body.Com);
        double mass = cfg.MovingMassKg ?? body.MassKg;
        var motor = DcMotor.ByName(cfg.Motor);

        double ratio, inertia;
        Func<double, double> gravityForce;
        if (body.JointType == BodyJointType.Prismatic)
        {
            double drum = cfg.DrumRadiusM ?? throw new ArgumentException($"Mechanism '{cfg.Name}' is linear and needs drumRadiusM.");
            ratio = cfg.Ratio / drum;
            inertia = mass;
            double f = -mass * gravity * axis.Z;
            gravityForce = _ => f;
        }
        else
        {
            ratio = cfg.Ratio;
            var arm = com - axis * com.Dot(axis); // lever arm perpendicular to the axis, at position zero
            inertia = System.Math.Max(mass * arm.Dot(arm), 1e-4);
            var across = axis.Cross(arm);
            var weight = new Vec3(0, 0, -mass * gravity);
            gravityForce = q =>
            {
                var r = arm * System.Math.Cos(q) + across * System.Math.Sin(q);
                return axis.Dot(r.Cross(weight));
            };
        }

        bool zeroAtUpper = cfg.RotorZeroAt.Equals("upper", StringComparison.OrdinalIgnoreCase);
        // A joint with no stops has no ends to be zero at: the rotor reads zero where the CAD draws it.
        double zero = body.Unlimited ? 0 : zeroAtUpper ? body.Upper : body.Lower;
        var joint = new JointModel(new JointConfig
        {
            Motor = motor,
            MotorCount = System.Math.Max(1, cfg.Motors.Count),
            Ratio = ratio,
            Inertia = inertia,
            Friction = cfg.Friction,
            Lower = body.Unlimited ? null : body.Lower,
            Upper = body.Unlimited ? null : body.Upper,
            StatorLimitA = cfg.StatorLimitA,
            Gravity = gravityForce,
        })
        { Position = zero };

        return new Mechanism
        {
            Name = cfg.Name,
            Body = body.Name,
            Joint = joint,
            Motors = cfg.Motors,
            ZeroPosition = zero,
            Sign = cfg.Invert ? -1 : 1,
        };
    }
}
