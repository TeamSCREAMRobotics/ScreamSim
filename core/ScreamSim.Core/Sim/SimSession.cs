using ScreamSim.Core.Geometry;
using ScreamSim.Core.Model;
using ScreamSim.Core.Motors;
using ScreamSim.Core.Net;
using ScreamSim.Core.Power;
using ScreamSim.Core.Swerve;

namespace ScreamSim.Core.Sim;

/// <summary>A motor group with no CAD joint: roller, indexer or flywheel.</summary>
public sealed class Roller(RollerConfig config)
{
    public RollerConfig Config { get; } = config;
    public JointModel Joint { get; } = new(new JointConfig
    {
        Motor = DcMotor.ByName(config.Motor),
        MotorCount = System.Math.Max(1, config.Motors.Count),
        Ratio = config.Ratio,
        Inertia = config.InertiaKgM2,
    });

    /// <summary>Roller speed, rotations per second.</summary>
    public double Rps => Joint.Velocity / (2 * System.Math.PI);
}

/// <summary>
/// One robot's physics, independent of any engine. Each step takes the newest frame of motor
/// voltages and the chassis velocity, advances every motor model, and returns the load the floor
/// puts on the chassis. The caller owns the chassis body: the app uses the engine's rigid body so
/// the robot can hit things; headless runs use <see cref="PlanarChassis"/>.
/// </summary>
public sealed class SimSession
{
    private const double TwoPi = 2 * System.Math.PI;

    public RobotConfig Config { get; }
    public DeviceLayout Layout { get; }
    public SwerveModel Swerve { get; }
    public IReadOnlyList<Mechanism> Mechanisms { get; }
    public IReadOnlyList<Roller> Rollers { get; }
    public Battery Battery { get; } = new();

    public double Time { get; private set; }
    public double BatteryVolts { get; private set; }
    public double SupplyCurrentA { get; private set; }
    public long Seq { get; private set; }
    public long LastOutSeq { get; private set; }

    private readonly double[] _driveVolts, _steerVolts;

    /// <summary>Which sensors have a game piece in front of them, by name. The host says so each step.</summary>
    public HashSet<string> BlockedSensors { get; } = [];

    /// <param name="model">Reduced CAD model. Null runs the drivetrain and rollers only.</param>
    public SimSession(RobotConfig config, RobotModel? model)
    {
        Config = config;
        Layout = config.BuildLayout();
        Swerve = new SwerveModel(config.ToSwerveConfig());
        Mechanisms = model == null ? [] : config.Mechanisms.Select(m => Mechanism.Create(model, m)).ToList();
        Rollers = config.Rollers.Select(r => new Roller(r)).ToList();
        BatteryVolts = Battery.Volts;
        _driveVolts = new double[Swerve.Modules.Count];
        _steerVolts = new double[Swerve.Modules.Count];
    }

    /// <summary>
    /// Apply the stator current limits the motor controllers report (amps per motor, by CAN ID; 0 or
    /// missing means no limit). The controller enforces its limit on average, but its voltage lags
    /// by a few milliseconds on a step, so the models cap current too.
    /// </summary>
    public void SetStatorLimits(IReadOnlyDictionary<int, double> limits)
    {
        double? Limit(int can) => limits.TryGetValue(can, out double a) && a > 0 ? a : null;
        var modules = Config.Drivetrain.Modules;
        if (Config.Drivetrain.IsTank)
        {
            int perSide = Config.Drivetrain.WheelXM.Length;
            for (int i = 0; i < Swerve.Modules.Count; i++)
            {
                var side = i < perSide ? Config.Drivetrain.Left : Config.Drivetrain.Right;
                Swerve.Modules[i].DriveStatorLimitOverride = side.Motors.Count > 0 ? Limit(side.Motors[0]) : null;
            }
        }
        else
            for (int i = 0; i < modules.Count; i++)
            {
                Swerve.Modules[i].DriveStatorLimitOverride = Limit(modules[i].Drive);
                Swerve.Modules[i].Steer.StatorLimitOverride = Limit(modules[i].Steer);
            }
        foreach (var m in Mechanisms) if (m.Motors.Count > 0) m.Joint.StatorLimitOverride = Limit(m.Motors[0]);
        foreach (var r in Rollers) if (r.Config.Motors.Count > 0) r.Joint.StatorLimitOverride = Limit(r.Config.Motors[0]);
    }

    /// <summary>Advance every motor model by dt.</summary>
    /// <param name="frame">Newest voltages from the robot, or null when none have arrived (all motors at 0 V).</param>
    /// <param name="robotVelocity">Chassis velocity in the robot frame, m/s.</param>
    /// <returns>Force and torque on the chassis, robot frame.</returns>
    /// <param name="slopes">Surface gradient under each module, robot frame; null on a flat floor.</param>
    /// <param name="loads">Force the floor carries under each module, newtons; null shares the weight evenly.</param>
    public ChassisLoad Step(OutFrame? frame, Vec2 robotVelocity, double yawRate, double dt, IReadOnlyList<Vec2>? slopes = null, IReadOnlyList<double>? loads = null)
    {
        // A controller cannot put out more than the battery is giving it.
        double Volts(int can) => System.Math.Clamp(frame?.MotorVolts(Config.MotorKey(can)) ?? 0, -BatteryVolts, BatteryVolts);
        if (frame != null) LastOutSeq = frame.Seq;

        var modules = Config.Drivetrain.Modules;
        if (Config.Drivetrain.IsTank)
        {
            // Every wheel of a side gets that side's voltage; nothing steers.
            int perSide = Config.Drivetrain.WheelXM.Length;
            for (int i = 0; i < _driveVolts.Length; i++)
            {
                var side = i < perSide ? Config.Drivetrain.Left : Config.Drivetrain.Right;
                _driveVolts[i] = side.Motors.Count > 0 ? (side.Invert ? -1 : 1) * Volts(side.Motors[0]) : 0;
            }
        }
        else
            for (int i = 0; i < modules.Count; i++)
            {
                _driveVolts[i] = Volts(modules[i].Drive);
                _steerVolts[i] = Volts(modules[i].Steer);
            }
        var load = Swerve.Step(robotVelocity, yawRate, _driveVolts, _steerVolts, dt, slopes, loads);

        foreach (var m in Mechanisms) m.Step(m.Motors.Count > 0 ? Volts(m.Motors[0]) : 0, dt);
        foreach (var r in Rollers) r.Joint.Step(r.Config.Motors.Count > 0 ? Volts(r.Config.Motors[0]) : 0, dt);

        double power = Swerve.ElectricalPowerW + Mechanisms.Sum(m => m.Joint.ElectricalPowerW) + Rollers.Sum(r => r.Joint.ElectricalPowerW);
        BatteryVolts = Battery.Step(power, dt);
        SupplyCurrentA = power / BatteryVolts;
        Time += dt;
        return load;
    }

    /// <summary>Write every sensor value the robot reads into a frame.</summary>
    /// <param name="heading">Chassis yaw, radians, CCW positive.</param>
    /// <param name="tilt">How the chassis sits on the surface; default is level.</param>
    public void Fill(InFrame f, double heading, double yawRate, ChassisTilt tilt = default)
    {
        f.Seq = ++Seq;
        f.SimTime = Time;
        f.LastOutSeq = LastOutSeq;
        f.BatteryVolts = BatteryVolts;

        var modules = Config.Drivetrain.Modules;
        if (Config.Drivetrain.IsTank)
        {
            // The wheels of a side are geared together: its motors read the average of them.
            int perSide = Config.Drivetrain.WheelXM.Length;
            for (int s = 0; s < 2; s++)
            {
                var side = s == 0 ? Config.Drivetrain.Left : Config.Drivetrain.Right;
                double turns = 0, rps = 0;
                for (int i = 0; i < perSide; i++) { turns += Swerve.DriveRotorRotations(s * perSide + i) / perSide; rps += Swerve.DriveRotorRps(s * perSide + i) / perSide; }
                foreach (int can in side.Motors)
                {
                    double sign = (side.Invert ? -1 : 1) * (side.Opposed.Contains(can) ? -1 : 1);
                    f.SetRotary(Config.MotorKey(can), sign * turns, sign * rps);
                }
            }
        }
        else
            for (int i = 0; i < modules.Count; i++)
            {
                f.SetRotary(Config.MotorKey(modules[i].Drive), Swerve.DriveRotorRotations(i), Swerve.DriveRotorRps(i));
                f.SetRotary(Config.MotorKey(modules[i].Steer), Swerve.SteerRotorRotations(i), Swerve.SteerRotorRps(i));
                f.SetRotary(DeviceLayout.CanCoder(modules[i].Encoder), Swerve.AzimuthRotations(i), Swerve.AzimuthRps(i));
            }
        if (Config.Drivetrain.Gyro is { } gyro)
            // A Pigeon 2 measures about its own axes, x forward and y left: positive roll lifts the
            // left side, positive pitch drops the nose.
            f.SetPigeon(gyro.Key, heading, -tilt.Pitch, tilt.Roll, tilt.RollRate, -tilt.PitchRate, yawRate);

        foreach (var s in Config.Sensors)
        {
            bool blocked = BlockedSensors.Contains(s.Name);
            f.SetValue(s.Key, s.IsRange ? (blocked ? s.BlockedDistanceM : s.ClearDistanceM) : (blocked != s.ClearReads ? 1 : 0));
        }

        foreach (var m in Mechanisms)
            foreach (int can in m.Motors)
            {
                double sign = Config.Mechanisms.First(c => c.Name == m.Name).Opposed.Contains(can) ? -1 : 1;
                f.SetRotary(Config.MotorKey(can), sign * m.RotorRotations, sign * m.RotorRps);
            }
        foreach (var r in Rollers)
            foreach (int can in r.Config.Motors)
            {
                double sign = r.Config.Opposed.Contains(can) ? -1 : 1;
                f.SetRotary(Config.MotorKey(can), sign * r.Joint.RotorRadians / TwoPi, sign * r.Joint.RotorRadPerSec / TwoPi);
            }
    }

    /// <summary>Ground-truth pose as the truePose topic carries it: x, y, z, then quaternion w, x, y, z.</summary>
    public static double[] TruePose(Vec2 position, double heading, ChassisTilt tilt = default)
    {
        // Yaw about z, then nose-up pitch (a negative turn about y, which points left), then roll about x.
        double cy = System.Math.Cos(heading / 2), sy = System.Math.Sin(heading / 2);
        double cp = System.Math.Cos(-tilt.Pitch / 2), sp = System.Math.Sin(-tilt.Pitch / 2);
        double cr = System.Math.Cos(tilt.Roll / 2), sr = System.Math.Sin(tilt.Roll / 2);
        return [position.X, position.Y, tilt.Lift,
            cy * cp * cr + sy * sp * sr,
            cy * cp * sr - sy * sp * cr,
            cy * sp * cr + sy * cp * sr,
            sy * cp * cr - cy * sp * sr];
    }
}

/// <summary>
/// How the chassis sits on the driving surface. Lift is the height of the robot origin, metres;
/// pitch is nose-up and roll is left-side-up, radians, with their rates in rad/s.
/// </summary>
public readonly record struct ChassisTilt(double Lift, double Pitch, double Roll, double PitchRate, double RollRate);
