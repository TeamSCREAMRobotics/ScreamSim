using ScreamSim.Core.Geometry;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Sim;

/// <summary>A piece leaving the shooter: where, how fast, and how it is spinning (rad/s), in the robot frame (x forward, y left, z up).</summary>
public readonly record struct Shot(Vec3 Exit, Vec3 Velocity, Vec3 Spin = default);


/// <summary>
/// What the robot's mechanisms do to game pieces, read off its motors. The pieces themselves are
/// bodies in the host's physics; this decides when the intake takes one off the floor, which way
/// the powered surfaces inside the robot carry it, when each shooter's feeder takes one, and how
/// fast the flywheel throws it. All positions are in the robot frame.
/// </summary>
public sealed class FuelHandler
{
    private readonly RobotConfig _config;
    private readonly SimSession _session;
    private readonly Random _random;
    private readonly double[] _sinceFeed;
    private readonly int[] _feeding;

    public FuelHandler(RobotConfig config, SimSession session, int seed = 4766)
    {
        _config = config;
        _session = session;
        _random = new Random(seed);
        _sinceFeed = Enumerable.Repeat(1e9, config.Shooters.Count).ToArray();
        _feeding = new int[config.Shooters.Count];
    }

    /// <summary>Pieces inside the robot. The host counts them and says so each step.</summary>
    public int Held { get; set; }
    public int Capacity => _config.Hopper.Capacity;
    public int Shots { get; private set; }
    public int Collected { get; private set; }

    private Roller? Roller(string name) => _session.Rollers.FirstOrDefault(r => r.Config.Name == name);

    private static bool Inside(Vec3 p, double[] center, double[] size) =>
        System.Math.Abs(p.X - center[0]) <= size[0] / 2 && System.Math.Abs(p.Y - center[1]) <= size[1] / 2 && System.Math.Abs(p.Z - center[2]) <= size[2] / 2;

    /// <summary>True for a piece whose centre is in the hopper.</summary>
    public bool InHopper(Vec3 pieceInRobot) => Inside(pieceInRobot, _config.Hopper.CenterM, _config.Hopper.SizeM);

    /// <summary>True while this intake would take a piece that reached it.</summary>
    public bool IntakeRunning(IntakeConfig intake)
    {
        if (Roller(intake.Roller) is not { } roller) return false;
        bool turning = intake.MinRollerRps >= 0 ? roller.Rps > intake.MinRollerRps : roller.Rps < intake.MinRollerRps;
        if (!turning) return false;
        if (intake.Requires is { } req && _session.Mechanisms.FirstOrDefault(m => m.Name == req.Mechanism) is { } mech)
        {
            double at = mech.Joint.Position;
            if (req.Above is { } above && at < above) return false;
            if (req.Below is { } below && at > below) return false;
        }
        return true;
    }

    public bool AnyIntakeRunning => _config.Intakes.Any(IntakeRunning);

    /// <summary>The intake that would take a piece at this position right now, if any. Does not take it.</summary>
    public IntakeConfig? IntakeFor(Vec3 pieceInRobot)
    {
        if (Held >= Capacity) return null;
        foreach (var intake in _config.Intakes)
            if (Inside(pieceInRobot, intake.CenterM, intake.SizeM) && IntakeRunning(intake)) return intake;
        return null;
    }

    /// <summary>The host took a piece into the robot.</summary>
    public void Collect()
    {
        Held++;
        Collected++;
    }

    /// <summary>
    /// What the powered surfaces do to a piece: its acceleration in the robot frame, m/s², given
    /// where it is and how it is moving relative to the robot. Each surface that reaches it drags
    /// it toward that surface's own speed along its own direction, as hard as its grip allows.
    /// Null if none reaches it or none is turning. <paramref name="load"/> is what presses the piece
    /// onto the surface, in piece weights: one for a piece on its own, more with others piled on it.
    /// </summary>
    public Vec3? Convey(Vec3 pieceInRobot, Vec3 relativeVelocity, double load = 1)
    {
        Vec3 sum = Vec3.Zero;
        bool any = false;
        foreach (var c in _config.Conveyors)
        {
            if (!Inside(pieceInRobot, c.CenterM, c.SizeM) || Roller(c.Roller) is not { } roller || System.Math.Abs(roller.Rps) < 0.5) continue;
            var direction = new Vec3(c.DirectionM[0], c.DirectionM[1], c.DirectionM[2]).Normalized();
            if (c.TowardM is { Length: 3 } toward)
            {
                // Toward a point: along the floor from wherever the piece is.
                direction = new Vec3(toward[0] - pieceInRobot.X, toward[1] - pieceInRobot.Y, 0);
                if (direction.Length < 0.02) continue;
                direction = direction.Normalized();
            }
            double limit = c.Grip * Game.Ballistics.Gravity * System.Math.Max(load, 1);
            double surface = roller.Rps * c.MetersPerRev, along = relativeVelocity.Dot(direction);
            sum += direction * System.Math.Clamp((surface - along) / 0.05, -limit, limit);
            // Held up against something, a piece is carried up and over it: the surface keeps turning under it.
            double shortfall = System.Math.Abs(surface) > 1e-6 ? System.Math.Clamp(1 - along / surface, 0, 1) : 0;
            // Not at a feeder's mouth, though: what stops it there is the feeder, which is about to take it.
            bool atMouth = _config.Shooters.Any(s => System.Math.Abs(pieceInRobot.X - s.FeedCenterM[0]) <= s.FeedSizeM[0] / 2 && System.Math.Abs(pieceInRobot.Y - s.FeedCenterM[1]) <= s.FeedSizeM[1] / 2);
            // Nor once it is riding high: it is over whatever stopped it, and must come down again to be fed.
            bool low = pieceInRobot.Z < c.CenterM[2] + c.SizeM[2] * 0.4;
            if (!atMouth && low) sum += new Vec3(0, 0, 1) * (limit * c.Lift * shortfall);
            any = true;
        }
        return any ? sum : null;
    }
    /// <summary>Advance the feeders' clocks.</summary>
    public void Step(double dt)
    {
        for (int i = 0; i < _sinceFeed.Length; i++) _sinceFeed[i] += dt;
    }

    /// <summary>True while this shooter has a piece on its way from the feeder to the exit.</summary>
    public bool Feeding(int shooter) => _feeding[shooter] > 0;

    /// <summary>
    /// Offer a piece to a shooter's feeder. True if the feeder took it: it is turning, the piece is
    /// in its mouth, the last one has gone and the feeder has had time to take another.
    /// The piece leaves <see cref="ShooterConfig.TransitSeconds"/> later; call <see cref="Launch"/> then.
    /// </summary>
    public bool TryFeed(int shooter, Vec3 pieceInRobot)
    {
        var s = _config.Shooters[shooter];
        if (_feeding[shooter] >= System.Math.Max(s.AtOnce, 1) || _sinceFeed[shooter] < 1 / System.Math.Max(s.FeedPerSecond, 1e-3)) return false;
        if (!Inside(pieceInRobot, s.FeedCenterM, s.FeedSizeM)) return false;
        if (Roller(s.Feeder) is not { } feeder || feeder.Rps < s.MinFeederRps) return false;
        _feeding[shooter]++;
        _sinceFeed[shooter] = 0;
        return true;
    }

    /// <summary>
    /// The piece reaches the flywheel and leaves, at whatever speed the wheel has at that moment.
    /// Its energy comes out of the flywheel, which is why a burst sags and the robot code has to
    /// wait for the wheel to recover.
    /// </summary>
    public Shot Launch(int shooter, double pieceMassKg, double acrossM = 0, double pieceDiameterM = 0.15)
    {
        var s = _config.Shooters[shooter];
        _feeding[shooter] = System.Math.Max(0, _feeding[shooter] - 1);
        Shots++;
        var exit = new Vec3(s.ExitM[0], s.ExitM[1] + System.Math.Clamp(acrossM, -s.ExitWidthM / 2, s.ExitWidthM / 2), s.ExitM[2]);
        if (Roller(s.Flywheel) is not { } flywheel) return new Shot(exit, Vec3.Zero);

        double spin = System.Math.Abs(flywheel.Joint.Velocity);                       // rad/s at the wheel
        double speed = s.Efficiency * spin * s.WheelRadiusM * (1 + s.SpeedSpread * Gaussian());
        // A hood turns the shot: the angle changes with the hood's position, and the point the piece
        // leaves from swings about the hood's axis by the same amount, staying square to the shot.
        double hoodDeg = 0;
        if (s.Hood.Length > 0 && _session.Mechanisms.FirstOrDefault(m => m.Name == s.Hood) is { } hood)
        {
            hoodDeg = s.HoodDegPerUnit * hood.Joint.Position;
            if (s.HoodPivotM is { Length: 2 } pivot)
            {
                double heading = s.YawDeg * System.Math.PI / 180, turn = hoodDeg * System.Math.PI / 180;
                // The exit relative to the axis, as distance along the shot's heading (forward or backward) and height.
                double facing = System.Math.Cos(heading) >= 0 ? 1 : -1;
                double h = (exit.X - pivot[0]) * facing, v = exit.Z - pivot[1];
                double h2 = h * System.Math.Cos(turn) - v * System.Math.Sin(turn), v2 = h * System.Math.Sin(turn) + v * System.Math.Cos(turn);
                exit = new Vec3(pivot[0] + h2 * facing, exit.Y, pivot[1] + v2);
            }
        }
        // A turret carries the whole shooter round a vertical axis: the exit point and the shot turn with it.
        double turretDeg = 0;
        if (s.Turret.Length > 0 && _session.Mechanisms.FirstOrDefault(m => m.Name == s.Turret) is { } turret)
        {
            turretDeg = s.TurretDegPerUnit * turret.Joint.Position;
            double px = s.TurretPivotM.Length > 0 ? s.TurretPivotM[0] : 0, py = s.TurretPivotM.Length > 1 ? s.TurretPivotM[1] : 0;
            var arm = new Vec2(exit.X - px, exit.Y - py).Rotate(turretDeg * System.Math.PI / 180);
            exit = new Vec3(px + arm.X, py + arm.Y, exit.Z);
        }
        double pitch = (s.LaunchAngleDeg + hoodDeg + s.SpreadDeg * Gaussian()) * System.Math.PI / 180;
        double yaw = (s.YawDeg + turretDeg + s.SpreadDeg * Gaussian()) * System.Math.PI / 180;
        var direction = new Vec3(System.Math.Cos(pitch) * System.Math.Cos(yaw), System.Math.Cos(pitch) * System.Math.Sin(yaw), System.Math.Sin(pitch));

        double taken = s.ShotEnergyFactor * 0.5 * pieceMassKg * speed * speed;
        double inertia = System.Math.Max(flywheel.Config.InertiaKgM2, 1e-6);
        double left = System.Math.Max(0, spin * spin - 2 * taken / inertia);
        flywheel.Joint.Velocity = System.Math.Sign(flywheel.Joint.Velocity) * System.Math.Sqrt(left);
        // Backspin: the top of the piece moves back along its flight.
        var backspin = direction.Cross(new Vec3(0, 0, 1)).Normalized() * (s.SpinRatio * speed / (pieceDiameterM / 2));
        return new Shot(exit, direction * speed, backspin);
    }

    private double Gaussian()
    {
        double u = 1 - _random.NextDouble(), v = _random.NextDouble();
        return System.Math.Sqrt(-2 * System.Math.Log(u)) * System.Math.Cos(2 * System.Math.PI * v);
    }
}
