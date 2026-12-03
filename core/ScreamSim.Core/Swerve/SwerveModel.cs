using ScreamSim.Core.Geometry;
using ScreamSim.Core.Motors;

namespace ScreamSim.Core.Swerve;

public sealed class SwerveConfig
{
    public required double MassKg { get; init; }
    public required double YawInertiaKgM2 { get; init; }
    public required double WheelRadiusM { get; init; }
    /// <summary>Static friction coefficient between tread and carpet.</summary>
    public required double WheelFriction { get; init; }
    /// <summary>Kinetic friction as a fraction of static, used while a wheel is spinning or sliding.</summary>
    public double KineticFraction { get; init; } = 0.8;
    public required double DriveRatio { get; init; }
    public required double SteerRatio { get; init; }
    /// <summary>Drive rotor turns per azimuth turn.</summary>
    public double CouplingRatio { get; init; }
    public required DcMotor DriveMotor { get; init; }
    public required DcMotor SteerMotor { get; init; }
    /// <summary>Module positions in the robot frame (x forward, y left), metres.</summary>
    public required IReadOnlyList<Vec2> ModulePositions { get; init; }
    /// <summary>Azimuth inertia at the module output, kg·m².</summary>
    public double SteerInertiaKgM2 { get; init; } = 0.005;
    public double SteerFrictionNm { get; init; } = 0.3;
    /// <summary>Wheel plus reflected drivetrain inertia at the wheel, kg·m². Matters only while slipping.</summary>
    public double WheelInertiaKgM2 { get; init; } = 0.003;
    /// <summary>Fraction of motor torque that reaches the tread after gear and bearing losses.</summary>
    public double DriveEfficiency { get; init; } = 0.92;
    /// <summary>
    /// How long drive force must exceed what the tread can hold before the wheel breaks loose,
    /// seconds. Tread and belt compliance and motor inductance absorb shorter spikes; without this
    /// every voltage step at standstill reads as a burnout.
    /// </summary>
    public double SlipOnsetSeconds { get; init; } = 0.02;
    /// <summary>
    /// How much driving force eats into sideways grip. 1 is a strict friction circle: a wheel driving
    /// at its traction limit has no sideways grip at all, so a robot accelerating hard skids through
    /// every direction change. 0 treats the two as independent. Real treads sit in between.
    /// </summary>
    public double FrictionCoupling { get; init; } = 0.5;
    /// <summary>Slip angle at which sideways force reaches the friction limit, degrees. Smaller is a stiffer tread.</summary>
    public double TireSlipAngleDeg { get; init; } = 8;
    public double? DriveStatorLimitA { get; init; }
    public double? SteerStatorLimitA { get; init; }
    /// <summary>
    /// Drive motors behind each wheel. One for a swerve module. On a tank drive the motors of a side
    /// are shared among its wheels, so this is motors per side over wheels per side and need not be whole.
    /// </summary>
    public double DriveMotorsPerModule { get; init; } = 1;
    /// <summary>Sideways grip of each wheel as a fraction of its grip along its heading. Null is 1 for all; an omni wheel has next to none.</summary>
    public IReadOnlyList<double>? LateralGrip { get; init; }
    public double Gravity { get; init; } = 9.80665;
}

/// <summary>One module's state. Angles in radians at the wheel and azimuth, not the rotors.</summary>
public sealed class SwerveModule
{
    internal SwerveModule(JointModel steer) => Steer = steer;

    /// <summary>Azimuth joint. Position is the wheel heading in the robot frame, radians, CCW positive.</summary>
    public JointModel Steer { get; }
    /// <summary>Accumulated wheel rotation, radians.</summary>
    public double WheelAngle { get; set; }
    public double WheelSpeed { get; set; }
    /// <summary>True while the tread is spinning against the carpet instead of rolling.</summary>
    public bool Slipping { get; internal set; }
    public double DriveStatorCurrentA { get; internal set; }
    public double DriveVolts { get; internal set; }
    /// <summary>Drive stator limit reported by the motor controller; overrides the config value.</summary>
    public double? DriveStatorLimitOverride { get; set; }
    internal double OverLimitTime;
    /// <summary>Force the floor applied to this module last step, robot frame, newtons.</summary>
    public Vec2 Force { get; internal set; }
}

/// <summary>Net load on the chassis from all modules, robot frame.</summary>
public readonly record struct ChassisLoad(Vec2 Force, double Torque);

/// <summary>
/// Swerve force model. Each step takes the chassis velocity and motor voltages and returns the
/// force and torque the floor applies to the chassis. It does not move the chassis: the caller
/// (a rigid body in the app, or <see cref="PlanarChassis"/> in tests) integrates that.
/// </summary>
public sealed class SwerveModel
{
    private readonly Vec2[] _forward;
    private readonly double[] _fLong, _latBudget, _latImpulse;
    private readonly bool[] _latFixed;
    private const int LateralSweeps = 30;

    public SwerveConfig Config { get; }
    public IReadOnlyList<SwerveModule> Modules { get; }

    public SwerveModel(SwerveConfig config)
    {
        Config = config;
        int count = config.ModulePositions.Count;
        _forward = new Vec2[count];
        _fLong = new double[count];
        _latBudget = new double[count];
        _latImpulse = new double[count];
        _latFixed = new bool[count];
        Modules = config.ModulePositions.Select(_ => new SwerveModule(new JointModel(new JointConfig
        {
            Motor = config.SteerMotor,
            Ratio = config.SteerRatio,
            Inertia = config.SteerInertiaKgM2,
            Friction = config.SteerFrictionNm,
            StatorLimitA = config.SteerStatorLimitA,
        }))).ToList();
    }

    /// <param name="loads">
    /// Force the floor carries under each module, newtons, when the caller models the chassis as a
    /// free body on its wheels: grip then follows weight transfer and is gone while a wheel is in
    /// the air. Null shares the robot's weight evenly. Give either this or <paramref name="slopes"/>:
    /// a free body already feels gravity and already moves along the surface.
    /// </param>
    /// <param name="velocity">Chassis velocity at the robot origin, expressed in the robot frame, m/s.</param>
    /// <param name="yawRate">Chassis yaw rate, rad/s, CCW positive.</param>
    /// <param name="slopes">
    /// Gradient of the driving surface under each module, in the robot frame (rise per metre forward
    /// and per metre left). Null is a flat floor. The chassis is still described by its horizontal
    /// velocity; a slope changes how far the tread travels for that motion, how hard gravity pulls
    /// the robot downhill, and how much grip is left.
    /// </param>
    public ChassisLoad Step(Vec2 velocity, double yawRate, IReadOnlyList<double> driveVolts, IReadOnlyList<double> steerVolts, double dt,
        IReadOnlyList<Vec2>? slopes = null, IReadOnlyList<double>? loads = null)
    {
        var c = Config;
        int n = Modules.Count;
        double evenShare = c.MassKg * c.Gravity / n;
        double r = c.WheelRadiusM, g = c.DriveRatio;

        var total = Vec2.Zero;
        double torque = 0;

        for (int i = 0; i < n; i++)
        {
            var mod = Modules[i];
            var pos = c.ModulePositions[i];
            mod.Steer.Step(steerVolts[i], dt);

            double a = mod.Steer.Position;
            var forward = new Vec2(System.Math.Cos(a), System.Math.Sin(a));
            var patch = new Vec2(velocity.X - yawRate * pos.Y, velocity.Y + yawRate * pos.X);

            // On a slope the tread covers more surface than the robot covers floor, by 1 / cos of
            // the incline along the wheel's heading; force along the surface moves the robot
            // horizontally by the inverse. The floor carries the weight times cos of the full incline.
            var grad = slopes?[i] ?? Vec2.Zero;
            double weight = loads?[i] ?? evenShare;
            double steep = 1 + grad.Dot(grad), along = grad.Dot(forward);
            double stretch = System.Math.Sqrt(1 + along * along);
            double staticLimit = c.WheelFriction * weight / System.Math.Sqrt(steep);
            double kineticLimit = staticLimit * c.KineticFraction;
            // Gravity's pull downhill, as a horizontal force: weight * sin * cos of the incline.
            var pull = grad * (-weight / steep);
            total += pull;
            torque += pos.Cross(pull);

            double vLong = patch.Dot(forward) * stretch;

            double volts = driveVolts[i];
            mod.DriveVolts = volts;
            double rollSpeed = vLong / r;
            double fLong;

            if (!mod.Slipping)
            {
                double wanted = WheelTorque(mod, volts, rollSpeed, out _) / r;
                mod.OverLimitTime = System.Math.Abs(wanted) > staticLimit ? mod.OverLimitTime + dt : 0;
                if (mod.OverLimitTime <= c.SlipOnsetSeconds)
                {
                    mod.WheelSpeed = rollSpeed;
                    fLong = System.Math.Clamp(wanted, -staticLimit, staticLimit);
                }
                else
                {
                    // Break loose from rolling speed, so the slip direction comes from the drive torque.
                    mod.WheelSpeed = rollSpeed;
                    mod.Slipping = true;
                    fLong = 0;
                }
            }
            else fLong = 0;

            if (mod.Slipping)
            {
                double slip = mod.WheelSpeed * r - vLong;
                double dir = System.Math.Abs(slip) > 1e-6
                    ? System.Math.Sign(slip)
                    : System.Math.Sign(WheelTorque(mod, volts, rollSpeed, out _));
                mod.WheelSpeed = SpinWheel(mod, mod.WheelSpeed, volts, -dir * kineticLimit * r, dt);
                double newSlip = mod.WheelSpeed * r - vLong;
                if (dir == 0 || newSlip * dir <= 0)
                {
                    // The tread caught up with the floor: roll again.
                    mod.Slipping = false;
                    mod.OverLimitTime = 0;
                    mod.WheelSpeed = rollSpeed;
                    fLong = System.Math.Clamp(WheelTorque(mod, volts, rollSpeed, out _) / r, -staticLimit, staticLimit);
                }
                else fLong = dir * kineticLimit;
            }

            mod.WheelAngle += mod.WheelSpeed * dt;
            WheelTorque(mod, volts, mod.WheelSpeed, out double current);
            mod.DriveStatorCurrentA = current;

            double limit = mod.Slipping ? kineticLimit : staticLimit;
            fLong = System.Math.Clamp(fLong, -limit, limit);
            _forward[i] = forward;
            // What is left of the friction budget after driving is available sideways.
            double used = c.FrictionCoupling * fLong;
            double sideways = System.Math.Sqrt(System.Math.Max(limit * limit - used * used, 0));
            // A tread is not a rigid constraint: sideways force builds with slip angle and only reaches
            // the friction limit at several degrees. Without this, a wheel one degree off its direction
            // of travel pushes as hard as one skidding broadside, and steering lag turns into violent,
            // alternating side forces. Below walking pace the angle is ill-defined, so grip is full.
            double speed = patch.Length;
            if (speed > 0.15)
            {
                double slipAngle = System.Math.Atan2(System.Math.Abs(patch.Dot(new Vec2(-forward.Y, forward.X))), System.Math.Abs(vLong));
                sideways *= System.Math.Min(1, slipAngle / (c.TireSlipAngleDeg * System.Math.PI / 180));
            }
            _latBudget[i] = sideways * (c.LateralGrip?[i] ?? 1) * dt;
            _latImpulse[i] = 0;
            fLong /= stretch;       // from here on, the horizontal part
            _fLong[i] = fLong;
            total += forward * fLong;
            torque += pos.Cross(forward * fLong);
        }

        // Sideways, a rolling tread does not slide: find the impulses that leave every contact patch
        // with as little sideways velocity as friction allows at the end of the step.
        double invM = 1 / c.MassKg, invI = 1 / c.YawInertiaKgM2;
        var v = velocity + total * (invM * dt);
        double w = yawRate + torque * invI * dt;

        // Each tread in turn pushes against its own sideways motion, as hard as it takes to stop it
        // or as hard as its friction allows, and the sweep repeats until the four agree. A tread that
        // cannot hold ends at its limit pushing against its own slide, never along it. That matters
        // when the wheels disagree about where the robot should go (a fast spin while changing
        // direction): solving for the four together and clamping afterwards could leave a wheel
        // pushing the way it was already sliding, and the robot then coasted on grip it still had.
        Array.Clear(_latFixed);
        var dv = Vec2.Zero;
        double dw = 0;
        for (int sweep = 0; sweep < LateralSweeps; sweep++)
        {
            for (int i = 0; i < n; i++)
            {
                if (_latBudget[i] <= 0) continue;
                var pos = c.ModulePositions[i];
                var left = new Vec2(-_forward[i].Y, _forward[i].X);
                double arm = pos.Cross(left);
                double vx = v.X + dv.X, vy = v.Y + dv.Y, ww = w + dw;
                double vLat = (vx - ww * pos.Y) * left.X + (vy + ww * pos.X) * left.Y;
                // Once it is sliding sideways the tread is on kinetic friction, which is lower.
                // (A wheel already spinning has had that taken off its budget.)
                double bound = _latBudget[i] * (_latFixed[i] && !Modules[i].Slipping ? c.KineticFraction : 1);
                double j = System.Math.Clamp(_latImpulse[i] - vLat / (invM + arm * arm * invI), -bound, bound);
                double d = j - _latImpulse[i];
                _latImpulse[i] = j;
                dv += left * (d * invM);
                dw += arm * d * invI;
            }
            // Part way through, the treads still at their limit are taken to be sliding.
            if (sweep == LateralSweeps / 3 || sweep == 2 * LateralSweeps / 3)
                for (int i = 0; i < n; i++)
                    if (System.Math.Abs(_latImpulse[i]) >= _latBudget[i] * (1 - 1e-9)) _latFixed[i] = true;
        }
        for (int i = 0; i < n; i++)
        {
            var left = new Vec2(-_forward[i].Y, _forward[i].X);
            var lateral = left * (_latImpulse[i] / dt);
            Modules[i].Force = _forward[i] * _fLong[i] + lateral;
            total += lateral;
            torque += c.ModulePositions[i].Cross(lateral);
        }

        return new ChassisLoad(total, torque);
    }

    /// <summary>Solve a symmetric 3x3 system by Cramer's rule.</summary>
    private static void Solve3(double a00, double a01, double a02, double a11, double a12, double a22,
        double b0, double b1, double b2, out double x0, out double x1, out double x2)
    {
        double c00 = a11 * a22 - a12 * a12, c01 = a02 * a12 - a01 * a22, c02 = a01 * a12 - a02 * a11;
        double det = a00 * c00 + a01 * c01 + a02 * c02;
        double c11 = a00 * a22 - a02 * a02, c12 = a01 * a02 - a00 * a12, c22 = a00 * a11 - a01 * a01;
        x0 = (c00 * b0 + c01 * b1 + c02 * b2) / det;
        x1 = (c01 * b0 + c11 * b1 + c12 * b2) / det;
        x2 = (c02 * b0 + c12 * b1 + c22 * b2) / det;
    }

    /// <summary>Drive torque at the wheel for a given wheel speed, honouring the stator limit.</summary>
    private double WheelTorque(SwerveModule mod, double volts, double wheelSpeed, out double current)
    {
        var m = Config.DriveMotor;
        current = m.Current(volts, wheelSpeed * Config.DriveRatio);
        if ((mod.DriveStatorLimitOverride ?? Config.DriveStatorLimitA) is { } lim) current = System.Math.Clamp(current, -lim, lim);
        return m.Kt * current * Config.DriveRatio * Config.DriveEfficiency * Config.DriveMotorsPerModule;
    }

    /// <summary>Integrate a slipping wheel for one step under motor torque and a constant floor torque.</summary>
    private double SpinWheel(SwerveModule mod, double speed, double volts, double floorTorque, double dt)
    {
        var m = Config.DriveMotor;
        // Several motors on one wheel push together; the factor rides along with the efficiency.
        double g = Config.DriveRatio, j = Config.WheelInertiaKgM2, eff = Config.DriveEfficiency * Config.DriveMotorsPerModule;
        double current = m.Current(volts, speed * g);
        if ((mod.DriveStatorLimitOverride ?? Config.DriveStatorLimitA) is { } lim && System.Math.Abs(current) > lim)
        {
            // Constant torque only until the current comes off the limit; then back-EMF takes over.
            double sign = System.Math.Sign(current);
            double accel = (m.Kt * g * eff * sign * lim + floorTorque) / j;
            double exitSpeed = (volts - sign * lim * m.R) * m.Kv / g;
            double t = System.Math.Abs(accel) > 1e-12 ? (exitSpeed - speed) / accel : -1;
            if (t <= 0 || t >= dt) return speed + accel * dt;
            speed = exitSpeed;
            dt -= t;
        }

        double a0 = m.Kt * g * eff * volts / m.R + floorTorque;
        double b = m.Kt * g * g * eff / (m.Kv * m.R);
        double wInf = a0 / b;
        return wInf + (speed - wInf) * System.Math.Exp(-b * dt / j);
    }

    // ---- Sensor values in the units the bridge sends: rotor rotations and rotations per second ----

    private const double TwoPi = 2 * System.Math.PI;

    public double DriveRotorRotations(int i) =>
        (Modules[i].WheelAngle * Config.DriveRatio + Modules[i].Steer.Position * Config.CouplingRatio) / TwoPi;
    public double DriveRotorRps(int i) =>
        (Modules[i].WheelSpeed * Config.DriveRatio + Modules[i].Steer.Velocity * Config.CouplingRatio) / TwoPi;
    public double SteerRotorRotations(int i) => Modules[i].Steer.RotorRadians / TwoPi;
    public double SteerRotorRps(int i) => Modules[i].Steer.RotorRadPerSec / TwoPi;
    /// <summary>Azimuth angle in rotations, as an absolute encoder on the module output reads it.</summary>
    public double AzimuthRotations(int i) => Modules[i].Steer.Position / TwoPi;
    public double AzimuthRps(int i) => Modules[i].Steer.Velocity / TwoPi;

    /// <summary>Electrical power every drive and steer motor draws from the battery, watts.</summary>
    public double ElectricalPowerW => Modules.Sum(m => System.Math.Max(0, m.DriveStatorCurrentA * m.DriveVolts) * Config.DriveMotorsPerModule + m.Steer.ElectricalPowerW);

    /// <summary>Battery-side current of every drive and steer motor, amps.</summary>
    public double SupplyCurrentA(double batteryVolts) => batteryVolts <= 1e-6 ? 0 : Modules.Sum(m =>
        System.Math.Abs(m.DriveStatorCurrentA * m.DriveVolts) * Config.DriveMotorsPerModule / batteryVolts + m.Steer.SupplyCurrentA(batteryVolts));
}

/// <summary>
/// A chassis that slides on a flat floor with nothing to hit. Used for headless tests; the app
/// uses a physics-engine rigid body instead so the robot can collide with the field.
/// </summary>
public sealed class PlanarChassis(double massKg, double yawInertiaKgM2)
{
    /// <summary>Field-frame position, metres.</summary>
    public Vec2 Position { get; set; }
    /// <summary>Heading, radians, CCW positive.</summary>
    public double Heading { get; set; }
    /// <summary>Field-frame velocity, m/s.</summary>
    public Vec2 Velocity { get; set; }
    public double YawRate { get; set; }

    /// <summary>Velocity expressed in the robot frame.</summary>
    public Vec2 RobotVelocity => Velocity.Rotate(-Heading);

    public void Step(ChassisLoad load, double dt)
    {
        Velocity += load.Force.Rotate(Heading) / massKg * dt;
        YawRate += load.Torque / yawInertiaKgM2 * dt;
        Position += Velocity * dt;
        Heading += YawRate * dt;
    }
}
