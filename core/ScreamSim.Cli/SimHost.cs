using System.Diagnostics;
using System.Globalization;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Model;
using ScreamSim.Core.Net;
using ScreamSim.Core.Sim;
using ScreamSim.Core.Swerve;

/// <summary>
/// Runs a robot's physics with no window: the robot code connects over NetworkTables exactly as it
/// does to the app. Used to test the bridge and the models end to end, and to measure loop latency.
/// </summary>
internal static class SimHost
{
    private const double Dt = 1.0 / 240;

    /// <param name="script">Null to run until Ctrl+C with the robot's own driver station; "drive" for the scripted test.</param>
    public static int Run(string robotFolder, string? script, string? csvPath, int port = 5810)
    {
        var config = RobotConfig.Load(Path.Combine(robotFolder, "robot.json"));
        string modelPath = Path.Combine(robotFolder, "model.json");
        var model = File.Exists(modelPath) ? RobotModel.FromJson(File.ReadAllText(modelPath)) : null;
        var session = new SimSession(config, model);
        var start = config.Chassis.StartPose;
        var chassis = new PlanarChassis(config.Chassis.MassKg, config.Chassis.YawInertiaKgM2)
        {
            Position = new Vec2(start[0], start[1]),
            Heading = start.Length > 2 ? start[2] * Math.PI / 180 : 0,
        };
        using var link = new SimLink(session.Layout, config.CanBus, port: port);
        link.Watch("/Pose/robotPose");

        Console.WriteLine($"ScreamSim headless: {config.Name}, {session.Layout.Keys.Count} devices. Waiting for robot code on localhost:5810...");
        var test = script == "drive" ? new DriveTest(link, session, chassis, csvPath) : null;

        using var stop = new CancellationTokenSource();
        Console.CancelKeyPress += (_, e) => { e.Cancel = true; stop.Cancel(); };

        var clock = Stopwatch.StartNew();
        double next = 0;
        long steps = 0;
        bool wasLinked = false;
        while (!stop.IsCancellationRequested)
        {
            double now = clock.Elapsed.TotalSeconds;
            if (now < next)
            {
                if (next - now > 0.002) Thread.Sleep(1); else Thread.SpinWait(200);
                continue;
            }
            if (now - next > 0.1) next = now; // fell far behind (debugger, sleep): do not try to catch up
            next += Dt;

            var frame = link.LatestOut();
            if (link.NewStatorLimits() is { } limits)
            {
                session.SetStatorLimits(limits);
                Console.WriteLine("stator limits from the motor controllers (A): " + string.Join(", ", limits.Select(kv => $"{kv.Key}:{kv.Value:F0}")));
            }
            bool linked = frame != null;
            if (linked != wasLinked)
            {
                Console.WriteLine(linked ? $"[{now,7:F2}] robot connected, layout matches" : $"[{now,7:F2}] robot disconnected");
                wasLinked = linked;
            }

            var load = session.Step(frame, chassis.RobotVelocity, chassis.YawRate, Dt);
            chassis.Step(load, Dt);
            session.Fill(link.InFrame, chassis.Heading, chassis.YawRate);
            link.Send(chassis.Position, chassis.Heading);
            steps++;

            if (test != null && test.Step(linked, Dt)) break;
            if (test == null && steps % 240 == 0)
                Console.WriteLine($"[{now,7:F1}] {(linked ? "linked" : "waiting")}  pose=({chassis.Position.X:F2}, {chassis.Position.Y:F2}, {chassis.Heading * 180 / Math.PI:F0} deg)  battery={session.BatteryVolts:F2} V  lag={link.EchoLagFrames} frames");
        }
        return test?.Report() ?? 0;
    }

    /// <summary>
    /// Scripted teleop: forward, strafe, stop, spin, stop. Compares the simulator's true pose with
    /// the robot's odometry and looks at how well the steer loop behaves across the process boundary.
    /// </summary>
    private sealed class DriveTest(SimLink link, SimSession session, PlanarChassis chassis, string? csvPath)
    {
        private readonly List<string> _rows = ["t,phase,trueX,trueY,trueDeg,odomX,odomY,odomDeg,az0Deg,steerV0,driveV0,battery,lagFrames"];
        private readonly List<(string Phase, double Az, double SteerV, double Err)> _samples = [];
        private double _t = -1;       // time since link came up
        private int _tick;
        private long _lagSum, _lagMax, _lagCount;
        private double _maxErr;
        private Vec2 _odom, _wheelOdom;
        private bool _wheelInit;
        private readonly int[] _slip = new int[4];
        private double _linkedFor;
        private readonly Vec2 _start = chassis.Position;
        private double _odomDeg;

        private static readonly (string Name, double Until, double Ly, double Lx, double Rx)[] Phases =
        [
            ("settle", 2.0, 0, 0, 0),
            ("forward", 4.0, -0.6, 0, 0),         // stick forward: +x
            ("strafe", 6.0, 0, -0.3, 0),          // stick left: +y
            ("combined", 8.0, 0.5, 0.3, -0.4),    // back and right while spinning
            ("reverse", 10.0, 1, 0, 0),           // full-stick reversals twice a second
            ("spin", 12.0, 0, 0, 0.8),
            ("arc", 14.0, -0.7, 0, 0.3),
            ("stop", 15.0, 0, 0, 0),
        ];

        public bool Step(bool linked, double dt)
        {
            // The script only runs on a settled link: if the robot drops out (it re-reads every
            // device config when a simulator reconnects) start again from the top.
            if (!linked)
            {
                if (_t >= 0) Console.WriteLine("Link lost; the script will restart.");
                _t = -1;
                _linkedFor = 0;
                return false;
            }
            _linkedFor += dt;
            if (_t < 0)
            {
                if (_linkedFor < 1.0) return false;
                _t = 0;
                _tick = 0;
                _maxErr = 0;
                _wheelInit = false;
                _samples.Clear();
                _rows.RemoveRange(1, _rows.Count - 1);
                chassis.Position = _start;
                chassis.Heading = 0;
                chassis.Velocity = Vec2.Zero;
                chassis.YawRate = 0;
                link.DriverStation.PoseSeed++;
                Console.WriteLine("Link settled. Running drive script...");
            }
            _t += dt;
            // Wheel odometry computed here with no latency: what a perfect robot-side estimator would see.
            {
                var sw = session.Swerve;
                var sum = Vec2.Zero;
                for (int i = 0; i < sw.Modules.Count; i++)
                {
                    double a = sw.Modules[i].Steer.Position;
                    sum += new Vec2(Math.Cos(a), Math.Sin(a)) * (sw.Modules[i].WheelSpeed * sw.Config.WheelRadiusM * dt);
                }
                if (!_wheelInit) { _wheelOdom = chassis.Position; _wheelInit = true; }
                _wheelOdom += (sum / sw.Modules.Count).Rotate(chassis.Heading);
            }
            for (int i = 0; i < 4; i++) if (session.Swerve.Modules[i].Slipping) _slip[i]++;
            if (_t > 6.0 && _t < 8.0 && _tick % 24 == 0)
            {
                var sw = session.Swerve;
                Console.WriteLine($"  comb t={_t:F2} hdg={chassis.Heading * 180 / Math.PI:F0} w={chassis.YawRate:F2} v=({chassis.RobotVelocity.X:F2},{chassis.RobotVelocity.Y:F2}) " + string.Join(" | ", Enumerable.Range(0, 4).Select(i =>
                {
                    var m = sw.Modules[i]; var p = sw.Config.ModulePositions[i];
                    var patch = new Vec2(chassis.RobotVelocity.X - chassis.YawRate * p.Y, chassis.RobotVelocity.Y + chassis.YawRate * p.X);
                    double patchDir = Math.Atan2(patch.Y, patch.X) * 180 / Math.PI;
                    double az = Math.IEEERemainder(m.Steer.Position * 180 / Math.PI, 360);
                    double mis = Math.IEEERemainder(az - patchDir, 180);
                    return $"mis={mis:F0} V={m.DriveVolts:F1} F=({m.Force.X:F0},{m.Force.Y:F0})";
                })));
            }
            var phase = Phases.FirstOrDefault(p => _t < p.Until);
            if (phase.Name == null) return true;

            var ds = link.DriverStation;
            ds.Manage = true;
            ds.Mode = 0;
            ds.Enabled = _t > 1.0;
            double ly = phase.Name == "reverse" ? ((int)(_t * 2) % 2 == 0 ? -1 : 1) : phase.Ly;
            link.SetJoystick(0, 0, -1, phase.Lx, ly, 0, 0, phase.Rx, 0);

            if (link.Nt.Get("/Pose/robotPose") is { } v && v.AsDoubleArray() is { Length: 3 } p)
            {
                _odom = new Vec2(p[0], p[1]);
                _odomDeg = p[2];
            }
            if (linked) { _lagSum += link.EchoLagFrames; _lagMax = Math.Max(_lagMax, link.EchoLagFrames); _lagCount++; }

            if (++_tick % 4 == 0) // 60 Hz log
            {
                double err = (chassis.Position - _odom).Length;
                if (_t > 2.0) _maxErr = Math.Max(_maxErr, err);
                if (_tick % 120 == 0) Console.WriteLine($"t={_t:F1} {phase.Name,-9} true=({chassis.Position.X:F2},{chassis.Position.Y:F2},{chassis.Heading * 180 / Math.PI:F0}) odom=({_odom.X:F2},{_odom.Y:F2},{_odomDeg:F0}) gap={err * 100:F1}cm inSimWheelOdomGap={(chassis.Position - _wheelOdom).Length * 100:F1}cm az0={session.Swerve.Modules[0].Steer.Position * 180 / Math.PI:F0} speed={chassis.Velocity.Length:F2}");
                var m0 = session.Swerve.Modules[0];
                double az = m0.Steer.Position * 180 / Math.PI;
                _samples.Add((phase.Name, az, m0.Steer.AppliedVolts, err));
                _rows.Add(string.Create(CultureInfo.InvariantCulture,
                    $"{_t:F3},{phase.Name},{chassis.Position.X:F4},{chassis.Position.Y:F4},{chassis.Heading * 180 / Math.PI:F2},{_odom.X:F4},{_odom.Y:F4},{_odomDeg:F2},{az:F2},{m0.Steer.AppliedVolts:F3},{m0.DriveVolts:F3},{session.BatteryVolts:F2},{link.EchoLagFrames}"));
            }
            return false;
        }

        public int Report()
        {
            if (csvPath != null) File.WriteAllLines(csvPath, _rows);
            if (_t < 0) { Console.WriteLine("Robot never connected."); return 1; }

            Console.WriteLine($"slip ticks per module: {string.Join(", ", _slip)}");
            Console.WriteLine($"True pose : ({chassis.Position.X:F3}, {chassis.Position.Y:F3}) m, {chassis.Heading * 180 / Math.PI:F1} deg");
            Console.WriteLine($"Odometry  : ({_odom.X:F3}, {_odom.Y:F3}) m, {_odomDeg:F1} deg");
            Console.WriteLine($"Largest true-vs-odometry gap while driving: {_maxErr * 1000:F0} mm");
            Console.WriteLine($"Echo lag: mean {(double)_lagSum / Math.Max(1, _lagCount):F2} frames ({(double)_lagSum / Math.Max(1, _lagCount) / 240 * 1000:F1} ms), max {_lagMax} frames. NT round trip {link.Nt.RoundTripUs / 1000.0:F2} ms.");

            foreach (string name in new[] { "forward", "strafe", "combined", "spin" })
            {
                // Second half of each phase: the module should be holding a steady angle.
                var s = _samples.Where(x => x.Phase == name).ToList();
                s = s.Skip(s.Count / 2).ToList();
                if (s.Count < 4) continue;
                double mean = s.Average(x => x.Az);
                double ripple = Math.Sqrt(s.Average(x => (x.Az - mean) * (x.Az - mean)));
                int flips = 0;
                for (int i = 1; i < s.Count; i++) if (Math.Sign(s[i].SteerV) != Math.Sign(s[i - 1].SteerV) && Math.Abs(s[i].SteerV) > 0.05) flips++;
                Console.WriteLine($"Steer, steady part of '{name}': azimuth {mean:F1} deg, ripple {ripple:F3} deg rms, steer voltage peak {s.Max(x => Math.Abs(x.SteerV)):F2} V, sign flips {flips}/{s.Count}");
            }
            return 0;
        }
    }
}
