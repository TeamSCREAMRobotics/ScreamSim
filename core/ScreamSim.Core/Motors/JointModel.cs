namespace ScreamSim.Core.Motors;

/// <summary>
/// Parameters of a one-degree-of-freedom mechanism driven by one or more identical motors.
/// "Joint units" are radians for a revolute joint and metres for a prismatic one; forces are then
/// N·m or N, and inertia kg·m² or kg.
/// </summary>
public sealed class JointConfig
{
    public required DcMotor Motor { get; init; }
    public int MotorCount { get; init; } = 1;
    /// <summary>Rotor radians per joint unit. Gear ratio for revolute; gear ratio / drum radius for prismatic.</summary>
    public required double Ratio { get; init; }
    /// <summary>Load inertia at the joint, in joint units.</summary>
    public required double Inertia { get; init; }
    /// <summary>Inertia of one rotor, kg·m². Reflected through the ratio squared.</summary>
    public double RotorInertia { get; init; }
    /// <summary>Coulomb friction at the joint, in joint force units.</summary>
    public double Friction { get; init; }
    /// <summary>Viscous friction at the joint, force per joint velocity.</summary>
    public double ViscousFriction { get; init; }
    public double? Lower { get; init; }
    public double? Upper { get; init; }
    /// <summary>Per-motor stator current limit, amps. Null for none.</summary>
    public double? StatorLimitA { get; init; }
    /// <summary>Gravity (or any position-dependent) force at the joint as a function of position.</summary>
    public Func<double, double>? Gravity { get; init; }
}

/// <summary>
/// The plan's joint equation, J*a = G*T_motor - T_gravity - T_friction, with hard stops and a current limit.
/// Back-EMF makes this stiff for small inertias behind large ratios, so each step integrates the
/// linear part exactly instead of using Euler.
/// </summary>
public sealed class JointModel(JointConfig config)
{
    private const double StictionSpeed = 1e-6;

    public JointConfig Config { get; } = config;

    /// <summary>Per-motor stator limit reported by the motor controller itself; overrides the config value.</summary>
    public double? StatorLimitOverride { get; set; }
    private double? StatorLimit => StatorLimitOverride ?? Config.StatorLimitA;

    /// <summary>Joint position, joint units.</summary>
    public double Position { get; set; }
    /// <summary>Joint velocity, joint units per second.</summary>
    public double Velocity { get; set; }
    /// <summary>Stator current of one motor after the last step, amps (signed).</summary>
    public double StatorCurrentA { get; private set; }
    /// <summary>Applied voltage at the last step.</summary>
    public double AppliedVolts { get; private set; }

    public double RotorRadians => Position * Config.Ratio;
    public double RotorRadPerSec => Velocity * Config.Ratio;

    /// <summary>Battery-side current of all motors, amps. Power in equals power out, ignoring controller loss.</summary>
    public double SupplyCurrentA(double batteryVolts) =>
        batteryVolts > 1e-6 ? System.Math.Abs(StatorCurrentA * AppliedVolts) * Config.MotorCount / batteryVolts : 0;

    /// <summary>Electrical power all the motors draw from the battery, watts. Braking returns none.</summary>
    public double ElectricalPowerW => System.Math.Max(0, StatorCurrentA * AppliedVolts) * Config.MotorCount;

    public double TotalInertia => Config.Inertia + Config.MotorCount * Config.RotorInertia * Config.Ratio * Config.Ratio;

    /// <summary>Advance by dt seconds with the given voltage applied to every motor.</summary>
    /// <param name="externalForce">Extra force at the joint this step, joint force units.</param>
    public void Step(double volts, double dt, double externalForce = 0)
    {
        var c = Config;
        var m = c.Motor;
        double n = c.MotorCount, ratio = c.Ratio, inertia = TotalInertia;
        AppliedVolts = volts;

        double extra = (c.Gravity?.Invoke(Position) ?? 0) + externalForce;
        double torquePerAmp = n * m.Kt * ratio;

        // Coulomb friction: holds a stationary joint, otherwise opposes motion. Decided once per step.
        double startCurrent = m.Current(volts, Velocity * ratio);
        if (StatorLimit is { } startLimit) startCurrent = System.Math.Clamp(startCurrent, -startLimit, startLimit);
        double drive = torquePerAmp * startCurrent + extra;
        bool startedStill = System.Math.Abs(Velocity) < StictionSpeed;
        double friction;
        if (startedStill)
        {
            if (System.Math.Abs(drive) <= c.Friction) { Velocity = 0; Finish(volts); return; }
            friction = -System.Math.Sign(drive) * c.Friction;
        }
        else friction = -System.Math.Sign(Velocity) * c.Friction;

        // Motor force is linear in velocity, F = a0 - b*v, in each of two regimes: at the current
        // limit (constant torque) and below it (back-EMF damping). Each regime is integrated exactly,
        // switching at the instant the current comes off the limit. Stepping the constant-torque
        // regime blindly for a whole step overshoots that point by a wide margin on a light joint
        // behind a big ratio, and the joint then slams back and forth between the two limits.
        double v0 = Velocity, v1 = v0, remaining = dt;
        for (int segment = 0; segment < 4 && remaining > 1e-12; segment++)
        {
            double current = m.Current(volts, v1 * ratio);
            double a0, b, h = remaining;
            if (StatorLimit is { } lim && System.Math.Abs(current) > lim * (1 + 1e-9))
            {
                double sign = System.Math.Sign(current);
                a0 = torquePerAmp * sign * lim + extra + friction;
                b = c.ViscousFriction;
                // Speed at which the unlimited current would equal the limit, and how long until then.
                double exitSpeed = (volts - sign * lim * m.R) * m.Kv / ratio;
                double accel = (a0 - b * v1) / inertia;
                if (System.Math.Abs(accel) > 1e-12)
                {
                    double t = (exitSpeed - v1) / accel;
                    if (t > 0 && t < remaining) h = t;
                }
            }
            else
            {
                a0 = torquePerAmp * volts / m.R + extra + friction;
                b = torquePerAmp * ratio / (m.Kv * m.R) + c.ViscousFriction;
            }

            if (b > 1e-12)
            {
                double vInf = a0 / b;
                double k = System.Math.Exp(-b * h / inertia);
                Position += vInf * h + (v1 - vInf) * (1 - k) * inertia / b;
                v1 = vInf + (v1 - vInf) * k;
            }
            else
            {
                double next = v1 + a0 / inertia * h;
                Position += 0.5 * (v1 + next) * h;
                v1 = next;
            }
            remaining -= h;
        }
        // Friction cannot reverse the motion: if the sign flipped and the drive cannot beat stiction, stop.
        if (!startedStill && v0 * v1 < 0 && System.Math.Abs(drive) <= c.Friction) v1 = 0;
        Velocity = v1;

        if (c.Lower is { } lo && Position <= lo) { Position = lo; if (Velocity < 0) Velocity = 0; }
        if (c.Upper is { } hi && Position >= hi) { Position = hi; if (Velocity > 0) Velocity = 0; }

        Finish(volts);
    }

    private void Finish(double volts)
    {
        double current = Config.Motor.Current(volts, Velocity * Config.Ratio);
        if (StatorLimit is { } lim) current = System.Math.Clamp(current, -lim, lim);
        StatorCurrentA = current;
    }
}
