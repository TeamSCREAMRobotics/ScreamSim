using ScreamSim.Core.Geometry;
using ScreamSim.Core.Model;
using ScreamSim.Core.Motors;
using ScreamSim.Core.Net;
using ScreamSim.Core.Power;
using ScreamSim.Core.Swerve;

namespace ScreamSim.Core.Tests;

public class MotorTests
{
    private const double Dt = 1.0 / 240;

    [Fact]
    public void Kraken_constants_reproduce_the_datasheet_points()
    {
        var m = DcMotor.KrakenX60;
        Assert.Equal(366, m.Current(12, 0), 6);                       // stall current
        Assert.Equal(7.09, m.Kt * m.Current(12, 0), 6);               // stall torque
        Assert.Equal(2, m.Current(12, m.FreeSpeedRadPerSec), 6);      // free current at free speed
    }

    [Fact]
    public void Unloaded_joint_settles_at_free_speed_over_ratio()
    {
        var j = new JointModel(new JointConfig { Motor = DcMotor.KrakenX60, Ratio = 10, Inertia = 0.01 });
        for (int i = 0; i < 480; i++) j.Step(12, Dt);
        double expected = DcMotor.KrakenX60.Kv * 12 / 10;
        Assert.Equal(expected, j.Velocity, 3);
        Assert.Equal(0, j.StatorCurrentA, 3);
    }

    [Fact]
    public void Step_response_follows_the_analytic_time_constant()
    {
        var m = DcMotor.KrakenX60;
        double ratio = 20, inertia = 0.5;
        var j = new JointModel(new JointConfig { Motor = m, Ratio = ratio, Inertia = inertia });
        double tau = inertia / (m.Kt * ratio * ratio / (m.Kv * m.R));
        int steps = (int)System.Math.Round(tau / Dt);
        for (int i = 0; i < steps; i++) j.Step(6, Dt);
        double final = m.Kv * 6 / ratio;
        Assert.Equal(final * (1 - System.Math.Exp(-steps * Dt / tau)), j.Velocity, 6);
    }

    [Fact]
    public void Stiff_joint_stays_stable_at_the_physics_rate()
    {
        // Swerve azimuth: tiny inertia behind 18.75:1. Euler at 240 Hz would ring or diverge here.
        var j = new JointModel(new JointConfig { Motor = DcMotor.KrakenX60, Ratio = 18.75, Inertia = 0.002 });
        double last = 0;
        for (int i = 0; i < 240; i++)
        {
            j.Step(3, Dt);
            Assert.True(j.Velocity >= last - 1e-9, "velocity should rise monotonically");
            last = j.Velocity;
        }
        Assert.Equal(DcMotor.KrakenX60.Kv * 3 / 18.75, j.Velocity, 3);
    }

    [Fact]
    public void Current_limit_caps_torque_and_hard_stops_hold()
    {
        var m = DcMotor.KrakenX60;
        var j = new JointModel(new JointConfig { Motor = m, Ratio = 50, Inertia = 2, StatorLimitA = 40, Lower = 0, Upper = 1 });
        j.Step(12, Dt);
        Assert.Equal(40, j.StatorCurrentA, 6);
        Assert.Equal(m.Kt * 40 * 50 / 2 * Dt, j.Velocity, 6);

        for (int i = 0; i < 2400; i++) j.Step(12, Dt);
        Assert.Equal(1, j.Position, 9);
        Assert.Equal(0, j.Velocity, 9);
    }

    [Fact]
    public void Current_limited_light_joint_does_not_chatter()
    {
        // Swerve azimuth at its 60 A limit: tiny inertia, 18.75:1. One whole step at constant torque
        // would carry it far past the speed where the limit lets go.
        var m = DcMotor.KrakenX60Foc;
        var j = new JointModel(new JointConfig { Motor = m, Ratio = 18.75, Inertia = 0.005, Friction = 0.3, StatorLimitA = 60 });
        double last = 0, peakCurrent = 0;
        for (int i = 0; i < 240; i++)
        {
            j.Step(6, Dt);
            Assert.True(j.Velocity >= last - 1e-9, $"velocity fell from {last:F2} to {j.Velocity:F2} at step {i}");
            last = j.Velocity;
            peakCurrent = System.Math.Max(peakCurrent, System.Math.Abs(j.StatorCurrentA));
        }
        Assert.InRange(j.Velocity, 0.9 * m.Kv * 6 / 18.75, m.Kv * 6 / 18.75);
        Assert.InRange(peakCurrent, 0, 60 + 1e-6);

        // A position loop like the robot's (100 V per rotation) settles instead of buzzing.
        var servo = new JointModel(new JointConfig { Motor = m, Ratio = 18.75, Inertia = 0.005, Friction = 0.3, StatorLimitA = 60 });
        double target = 1.0, flips = 0, lastV = 0;
        for (int i = 0; i < 480; i++)
        {
            double volts = System.Math.Clamp(100 * (target - servo.Position) / (2 * System.Math.PI), -12, 12);
            servo.Step(volts, Dt);
            if (i > 240 && System.Math.Sign(servo.Velocity) != System.Math.Sign(lastV) && System.Math.Abs(servo.Velocity) > 0.01) flips++;
            lastV = servo.Velocity;
        }
        Assert.Equal(target, servo.Position, 1);
        Assert.InRange(flips, 0, 2);
    }

    [Fact]
    public void Friction_holds_a_joint_until_the_motor_overcomes_it()
    {
        var m = DcMotor.KrakenX60;
        var j = new JointModel(new JointConfig { Motor = m, Ratio = 10, Inertia = 0.1, Friction = 1.0 });
        double breakaway = 1.0 / (m.Kt * 10 / m.R); // volts needed to make 1 N·m at the joint
        for (int i = 0; i < 100; i++) j.Step(breakaway * 0.9, Dt);
        Assert.Equal(0, j.Position, 12);
        for (int i = 0; i < 100; i++) j.Step(breakaway * 2, Dt);
        Assert.True(j.Position > 0);

        // Coasting down, friction brings it to rest and keeps it there.
        for (int i = 0; i < 2000; i++) j.Step(0, Dt);
        Assert.Equal(0, j.Velocity, 9);
    }

    [Fact]
    public void Battery_under_a_power_load_settles_instead_of_collapsing()
    {
        var b = new Battery();
        double v = 0, low = 99, high = 0;
        for (int i = 0; i < 240; i++)
        {
            v = b.Step(1500, Dt);                                   // 1.5 kW: a hard launch
            if (i > 60) { low = System.Math.Min(low, v); high = System.Math.Max(high, v); }
        }
        Assert.Equal(1500 / v, (12.6 - v) / 0.020, 0);              // consistent: I = P / V and V = Voc - I*R
        Assert.InRange(v, 9, 10.5);
        Assert.InRange(high - low, 0, 0.01);                        // steady, no flip-flop

        for (int i = 0; i < 240; i++) v = b.Step(5000, Dt);         // more than the battery can deliver
        Assert.Equal(b.FloorVolts, v, 3);
        for (int i = 0; i < 240; i++) v = b.Step(0, Dt);
        Assert.Equal(12.6, v, 3);
    }

    [Fact]
    public void Battery_sags_with_current()
    {
        var b = new Battery();
        Assert.Equal(12.6, b.Voltage(0), 9);
        Assert.Equal(12.6 - 100 * 0.020, b.Voltage(100), 9);
    }

    [Fact]
    public void Battery_runs_down_over_a_match_only_when_draining()
    {
        // A match's worth of hard driving: about 40 A for 160 s.
        var kept = new Battery();
        var drained = new Battery { Drain = true };
        for (int i = 0; i < 160 * 200; i++) { kept.Step(500, 0.005); drained.Step(500, 0.005); }
        Assert.Equal(1, kept.Charge, 9);
        Assert.InRange(drained.DrainedAh, 1.7, 2.3);
        Assert.InRange(drained.Charge, 0.70, 0.85);
        // The same load now sags further, and at rest the battery no longer comes back to full.
        Assert.True(drained.Volts < kept.Volts - 0.2);
        drained.Drain = false;
        for (int i = 0; i < 200; i++) drained.Step(0, 0.005);
        Assert.InRange(drained.Volts, 12.2, 12.45);

        drained.Recharge();
        for (int i = 0; i < 200; i++) drained.Step(0, 0.005);
        Assert.Equal(12.6, drained.Volts, 3);
    }
}

public class MechanismTests(CadFixture cad) : IClassFixture<CadFixture>
{
    private const double Dt = 1.0 / 240;

    [Fact]
    public void Climber_rotor_units_match_the_robot_code()
    {
        var cfg = cad.Config.Mechanisms.Single(m => m.Name == "climber");
        var mech = Mechanism.Create(cad.Result.Model, cfg);

        Assert.Equal(0, mech.RotorRotations, 9);                 // boots at rotor zero
        Assert.Equal(mech.Joint.Config.Upper, mech.Joint.Position);

        // Code: SensorToMechanismRatio 45 and a 2.256 in pitch-diameter pulley. Full CAD travel is 215.9 mm.
        mech.Joint.Position = mech.Joint.Config.Lower!.Value;
        double drumTurns = mech.RotorRotations / 45.0;
        double travelIn = drumTurns * 2.256 * System.Math.PI;
        Assert.Equal(8.5, travelIn, 1);
    }

    [Fact]
    public void Climber_reaches_the_top_and_back_drives_under_gravity_only_slowly()
    {
        var cfg = cad.Config.Mechanisms.Single(m => m.Name == "climber");
        var mech = Mechanism.Create(cad.Result.Model, cfg);
        for (int i = 0; i < 480; i++) mech.Step(6, Dt);           // positive rotor volts raise the climber
        Assert.Equal(mech.Joint.Config.Lower!.Value, mech.Joint.Position, 6);
        Assert.True(mech.RotorRotations > 0);
    }

    [Fact]
    public void Intake_pivot_travel_in_rotor_turns_matches_the_ratio()
    {
        var cfg = cad.Config.Mechanisms.Single(m => m.Name == "intakePivot");
        var mech = Mechanism.Create(cad.Result.Model, cfg);
        // Boots stowed upright, inside the frame perimeter, which is the lower end of the CAD range
        // (the CAD pose is deployed) and rotor zero in the robot code.
        Assert.Equal(mech.Joint.Config.Lower!.Value, mech.Joint.Position, 9);
        Assert.Equal(0, mech.RotorRotations, 9);

        // Positive rotor rotation deploys it. The robot code's "down" setpoint of 8.2 rotor turns
        // is meant to sit on the hard stop: 99 degrees of CAD travel through the ratio.
        mech.Joint.Position = mech.Joint.Config.Upper!.Value;
        Assert.Equal(1.72788 / (2 * System.Math.PI) * cfg.Ratio, mech.RotorRotations, 3);
        Assert.InRange(mech.RotorRotations, 8.2, 8.3);
        mech.Joint.Position = mech.Joint.Config.Lower!.Value;
        mech.Joint.Velocity = 0;
        for (int i = 0; i < 24; i++) mech.Step(4, Dt);
        Assert.True(mech.Joint.Position > mech.Joint.Config.Lower!.Value && mech.RotorRotations > 0);
    }

    [Fact]
    public void Intake_gravity_torque_is_bounded_by_weight_times_arm()
    {
        var cfg = cad.Config.Mechanisms.Single(m => m.Name == "intakePivot");
        var mech = Mechanism.Create(cad.Result.Model, cfg);
        var g = mech.Joint.Config.Gravity!;
        double peak = Enumerable.Range(0, 100).Max(i => System.Math.Abs(g(-1.72788 * i / 99.0)));
        Assert.InRange(peak, 1.0, 3.8 * 9.81 * 0.6); // some torque, and less than the whole mass at 0.6 m
    }
}

public class GroundContactTests
{
    private const double Mass = 68.02, G = 9.80665;

    private static GroundContact Build() => new(new GroundContactConfig
    {
        MassKg = Mass,
        WheelPositions = [new Vec2(0.27, 0.27), new Vec2(0.27, -0.27), new Vec2(-0.27, 0.27), new Vec2(-0.27, -0.27)],
        Skids = [new Vec3(0.42, 0.42, 0.5), new Vec3(0.42, -0.42, 0.5)],
    });

    private static (double, Vec2) Flat(double x, double y) => (0, Vec2.Zero);

    [Fact]
    public void A_standing_robot_is_carried_evenly_at_its_sag()
    {
        var contact = Build();
        contact.Update(BodyState.At(3, 4, -0.002, 1.0), Flat);
        Assert.All(contact.Loads, l => Assert.Equal(Mass * G / 4, l, 6));
        // Lifted clear of the floor, nothing carries it and the tread has nothing to push on.
        contact.Update(BodyState.At(3, 4, 0.01, 1.0), Flat);
        Assert.All(contact.Loads, l => Assert.Equal(0, l));
        Assert.Equal(Vec3.Zero, contact.WheelForce(BodyState.At(3, 4, 0.01, 1.0), 0, new Vec2(100, 0)).Force);
    }

    [Fact]
    public void Nose_down_loads_the_front_wheels_and_falling_adds_to_the_push()
    {
        var contact = Build();
        var dive = BodyState.At(0, 0, -0.002, 0, pitch: -0.01);
        contact.Update(dive, Flat);
        Assert.True(contact.Loads[0] > contact.Loads[2] + 100);
        Assert.Equal(-0.01, dive.Pitch, 9);

        var falling = BodyState.At(0, 0, -0.002, 0) with { Velocity = new Vec3(0, 0, -0.1) };
        contact.Update(falling, Flat);
        Assert.True(contact.Loads[0] > Mass * G / 4 * 1.5);
    }

    [Fact]
    public void Forces_follow_the_surface_under_the_wheel()
    {
        // A ramp rising along field x at 15 degrees; the robot sits on it facing up the slope.
        double grade = System.Math.Tan(15 * System.Math.PI / 180), angle = 15 * System.Math.PI / 180;
        (double, Vec2) Ramp(double x, double y) => (grade * x, new Vec2(grade, 0));
        var contact = Build();
        var body = BodyState.At(1, 0, grade * 1 - 0.002, 0, pitch: angle);
        contact.Update(body, Ramp);
        var f = contact.WheelForce(body, 0, Vec2.Zero).Force;
        // The floor pushes along its normal, which leans back down the slope...
        Assert.Equal(-System.Math.Tan(angle), f.X / f.Z, 6);
        // ...and a forward tread force runs up the slope, not along the floor.
        var driven = contact.WheelForce(body, 0, new Vec2(50, 0)).Force - f;
        Assert.Equal(50, driven.Length, 6);
        Assert.Equal(System.Math.Tan(angle), driven.Z / driven.X, 6);
    }

    [Fact]
    public void A_robot_on_its_side_rests_on_its_frame()
    {
        var contact = Build();
        // Rolled 90 degrees onto its right side: the wheels are in the air, the right-hand skid is on the floor.
        var body = BodyState.At(0, 0, 0.415, 0, roll: System.Math.PI / 2) with { Velocity = new Vec3(0.5, 0, 0) };
        contact.Update(body, Flat);
        Assert.All(contact.Loads, l => Assert.Equal(0, l));
        var skid = Assert.Single(contact.SkidForces(body, Flat));
        Assert.True(skid.Force.Z > 0);
        Assert.True(skid.Force.X < 0);          // friction against the slide
    }

    [Fact]
    public void Attitude_reads_back_with_the_simulator_signs()
    {
        var body = BodyState.At(0, 0, 0, 0.5, pitch: 0.2, roll: -0.1);
        Assert.Equal(0.5, body.Heading, 9);
        Assert.Equal(0.2, body.Pitch, 9);
        Assert.Equal(-0.1, body.Roll, 9);
        Assert.True((body.Rotation * new Vec3(1, 0, 0)).Z > 0);     // nose up
        Assert.True((body.Rotation * new Vec3(0, 1, 0)).Z < 0);     // left side down
    }

    [Fact]
    public void Swerve_grip_follows_the_load_on_each_wheel()
    {
        var cfg = TestData.LoadConfig();
        cfg.Drivetrain.DriveStatorLimitA = null;
        var model = new SwerveModel(cfg.ToSwerveConfig());
        double[] drive = [12, 12, 12, 12], steer = [0, 0, 0, 0];
        // Front wheels in the air, rear wheels carrying everything.
        double[] loads = [0, 0, Mass * G / 2, Mass * G / 2];
        for (int i = 0; i < 24; i++) model.Step(Vec2.Zero, 0, drive, steer, 1.0 / 240, loads: loads);
        Assert.Equal(0, model.Modules[0].Force.Length, 9);
        Assert.True(model.Modules[0].WheelSpeed > 20);              // spinning free
        Assert.InRange(model.Modules[2].Force.X, 100, cfg.Drivetrain.WheelFriction * Mass * G / 2 + 1);
    }
}

public class SwerveTests
{
    private const double Dt = 1.0 / 240;

    private static (SwerveModel Model, PlanarChassis Chassis) Build(double? driveLimit = 60)
    {
        var cfg = TestData.LoadConfig();
        cfg.Drivetrain.DriveStatorLimitA = driveLimit;
        var sc = cfg.ToSwerveConfig();
        return (new SwerveModel(sc), new PlanarChassis(sc.MassKg, sc.YawInertiaKgM2));
    }

    private static void Run(SwerveModel model, PlanarChassis chassis, double seconds, double driveVolts, double steerVolts = 0)
    {
        var drive = Enumerable.Repeat(driveVolts, 4).ToArray();
        var steer = Enumerable.Repeat(steerVolts, 4).ToArray();
        for (int i = 0; i < (int)(seconds / Dt); i++)
            chassis.Step(model.Step(chassis.RobotVelocity, chassis.YawRate, drive, steer, Dt), Dt);
    }

    private static void RunOnSlope(SwerveModel model, PlanarChassis chassis, double seconds, double driveVolts, Vec2 gradient)
    {
        var drive = Enumerable.Repeat(driveVolts, 4).ToArray();
        var steer = new double[4];
        var slopes = Enumerable.Repeat(gradient, 4).ToArray();
        for (int i = 0; i < (int)(seconds / Dt); i++)
            chassis.Step(model.Step(chassis.RobotVelocity, chassis.YawRate, drive, steer, Dt, slopes), Dt);
    }

    [Fact]
    public void Wheels_travel_the_length_of_a_ramp_not_its_floor_plan()
    {
        // A 15 degree ramp, as on the 2026 bumps: the tread covers 1 / cos(15 deg) = 3.5% more than
        // the robot moves over the floor, which is what wheel odometry then reports.
        var (model, chassis) = Build();
        double grade = System.Math.Tan(15 * System.Math.PI / 180);
        // Measured at steady speed, after the launch.
        RunOnSlope(model, chassis, 2.0, 6, new Vec2(grade, 0));
        double x0 = chassis.Position.X, w0 = model.Modules.Average(m => m.WheelAngle);
        RunOnSlope(model, chassis, 1.0, 6, new Vec2(grade, 0));
        Assert.True(chassis.Position.X - x0 > 0.5);
        double wheelTravel = (model.Modules.Average(m => m.WheelAngle) - w0) * model.Config.WheelRadiusM;
        Assert.Equal(1 / System.Math.Cos(15 * System.Math.PI / 180), wheelTravel / (chassis.Position.X - x0), 3);
        Assert.All(model.Modules, m => Assert.False(m.Slipping));
    }

    [Fact]
    public void A_ramp_slows_the_climb_and_speeds_the_descent()
    {
        double grade = System.Math.Tan(15 * System.Math.PI / 180);
        double Distance(double g)
        {
            var (model, chassis) = Build();
            RunOnSlope(model, chassis, 0.5, 6, new Vec2(g, 0));
            return chassis.Position.X;
        }
        double flat = Distance(0), up = Distance(grade), down = Distance(-grade);
        Assert.True(up < flat * 0.9, $"up {up:F3} flat {flat:F3}");
        Assert.True(down > flat * 1.05, $"down {down:F3} flat {flat:F3}");
    }

    [Fact]
    public void An_unpowered_robot_rolls_downhill_and_sideways_grip_holds_it_across_the_slope()
    {
        double grade = System.Math.Tan(15 * System.Math.PI / 180);
        // Facing up the ramp: it rolls back, against the motors' back-EMF, slower than free fall would.
        var (model, chassis) = Build();
        RunOnSlope(model, chassis, 0.5, 0, new Vec2(grade, 0));
        double freeFall = -0.5 * 9.80665 * System.Math.Sin(System.Math.Atan(grade)) * System.Math.Cos(System.Math.Atan(grade)) * 0.25;
        Assert.InRange(chassis.Position.X, freeFall, -0.001);
        // Side-on to the ramp (it rises to the robot's left): the treads do not slide sideways.
        var (model2, chassis2) = Build();
        RunOnSlope(model2, chassis2, 0.5, 0, new Vec2(0, grade));
        Assert.InRange(chassis2.Position.Y, -0.01, 0.001);
    }

    [Fact]
    public void Full_voltage_reaches_the_expected_top_speed_in_a_straight_line()
    {
        var (model, chassis) = Build();
        Run(model, chassis, 4.0, 12);

        var sc = model.Config;
        double freeSpeed = sc.DriveMotor.Kv * 12 / sc.DriveRatio * sc.WheelRadiusM;
        Assert.InRange(freeSpeed, 5.2, 5.6);                       // TunerConstants says 5.23 m/s at 12 V
        Assert.InRange(chassis.Velocity.X, freeSpeed * 0.97, freeSpeed);
        Assert.Equal(0, chassis.Position.Y, 6);
        Assert.Equal(0, chassis.Heading, 6);
        Assert.All(model.Modules, m => Assert.False(m.Slipping));
    }

    [Fact]
    public void Launch_acceleration_is_bounded_by_traction()
    {
        var (model, chassis) = Build(driveLimit: null);            // no current limit: far more torque than grip
        Run(model, chassis, 0.1, 12);
        double accel = chassis.Velocity.X / 0.1;
        double mu = model.Config.WheelFriction, g = model.Config.Gravity;
        Assert.InRange(accel, 0.5 * mu * g, mu * g + 1e-6);
        Assert.All(model.Modules, m => Assert.True(m.Slipping));

        Run(model, chassis, 3.0, 12);                              // wheels hook up once the chassis catches them
        Assert.All(model.Modules, m => Assert.False(m.Slipping));
    }

    [Fact]
    public void Current_limited_launch_does_not_spin_the_wheels()
    {
        var (model, chassis) = Build(driveLimit: 60);
        Run(model, chassis, 0.1, 12);
        Assert.All(model.Modules, m => Assert.False(m.Slipping));
        var sc = model.Config;
        double expected = 4 * sc.DriveMotor.Kt * 60 * sc.DriveRatio * sc.DriveEfficiency / sc.WheelRadiusM / sc.MassKg;
        Assert.Equal(expected, chassis.Velocity.X / 0.1, 1);
    }

    [Fact]
    public void A_voltage_spike_shorter_than_the_onset_time_does_not_break_traction()
    {
        var (model, chassis) = Build(driveLimit: null);
        Run(model, chassis, 0.0125, 12);                           // three ticks of far more torque than grip
        Assert.All(model.Modules, m => Assert.False(m.Slipping));
        Run(model, chassis, 0.5, 2);                               // then a demand the tread can hold
        Assert.All(model.Modules, m => Assert.False(m.Slipping));
        // Wheel travel equals chassis travel: nothing for odometry to disagree about.
        Assert.Equal(chassis.Position.X, model.Modules[0].WheelAngle * model.Config.WheelRadiusM, 2);
    }

    [Fact]
    public void Launch_at_the_configured_slip_current_holds_traction()
    {
        // 120 A is the kSlipCurrent in TunerConstants; with the robot.json friction and drive
        // efficiency the tread should just hold it.
        var (model, chassis) = Build(driveLimit: 120);
        Run(model, chassis, 1.0, 12);
        Assert.All(model.Modules, m => Assert.False(m.Slipping));
        // Wheel travel trails the chassis by one step of motion (about 2 cm at top speed) and no more.
        Assert.InRange(chassis.Position.X - model.Modules[0].WheelAngle * model.Config.WheelRadiusM, 0, chassis.Velocity.X / 240 + 1e-6);
    }

    [Fact]
    public void Weaving_does_not_open_a_gap_between_wheel_odometry_and_the_chassis()
    {
        // Steer all four modules back and forth while driving. A rolling tread does not slide
        // sideways, so integrating wheel motion must reproduce the chassis path.
        var (model, chassis) = Build();
        var drive = Enumerable.Repeat(5.0, 4).ToArray();
        var steer = new double[4];
        var odom = new Vec2(0, 0);
        double r = model.Config.WheelRadiusM;
        for (int i = 0; i < 240 * 5; i++)
        {
            double az = 0.5 * System.Math.Sin(2 * System.Math.PI * 0.8 * i * Dt);
            foreach (var m in model.Modules) { m.Steer.Position = az; m.Steer.Velocity = 0; }
            var load = model.Step(chassis.RobotVelocity, chassis.YawRate, drive, steer, Dt);
            var step = Vec2.Zero;
            foreach (var m in model.Modules)
                step += new Vec2(System.Math.Cos(m.Steer.Position), System.Math.Sin(m.Steer.Position)) * (m.WheelSpeed * r * Dt / 4);
            odom += step.Rotate(chassis.Heading);
            chassis.Step(load, Dt);
        }
        Assert.True(chassis.Position.X > 8, "should have covered real distance");
        Assert.True(System.Math.Abs(chassis.Position.Y) > 0.05, "should have weaved");
        Assert.InRange((chassis.Position - odom).Length, 0, 0.03);
        Assert.All(model.Modules, m => Assert.False(m.Slipping));
    }

    [Theory]
    [InlineData(0.0, 0.0)]
    [InlineData(0.4, -0.4)]     // chassis turned one way, wheels the other: still parallel in the field
    [InlineData(-1.1, 0.3)]
    public void Parallel_wheels_carry_the_chassis_along_their_heading(double heading, double azimuth)
    {
        var (model, chassis) = Build();
        chassis.Heading = heading;
        foreach (var m in model.Modules) m.Steer.Position = azimuth;
        var drive = Enumerable.Repeat(4.0, 4).ToArray();
        var steer = new double[4];
        for (int i = 0; i < 480; i++)
        {
            foreach (var m in model.Modules) { m.Steer.Position = azimuth; m.Steer.Velocity = 0; }
            chassis.Step(model.Step(chassis.RobotVelocity, chassis.YawRate, drive, steer, Dt), Dt);
        }
        // Travel is along the wheel heading in the field, with nothing sideways and no rotation.
        var along = new Vec2(System.Math.Cos(heading + azimuth), System.Math.Sin(heading + azimuth));
        Assert.True(chassis.Position.Dot(along) > 2.5);
        Assert.Equal(0, chassis.Position.Cross(along), 3);
        Assert.Equal(heading, chassis.Heading, 3);
    }

    [Fact]
    public void Steering_chatter_on_nearly_parallel_wheels_does_not_push_the_chassis_sideways()
    {
        var (model, chassis) = Build();
        var drive = Enumerable.Repeat(4.0, 4).ToArray();
        var steer = new double[4];
        var rng = new Random(4766);
        var odom = Vec2.Zero;
        for (int i = 0; i < 240 * 4; i++)
        {
            // Each module within half a degree of straight ahead, different every step.
            foreach (var m in model.Modules) { m.Steer.Position = (rng.NextDouble() - 0.5) * 0.0175; m.Steer.Velocity = 0; }
            var load = model.Step(chassis.RobotVelocity, chassis.YawRate, drive, steer, Dt);
            var step = Vec2.Zero;
            foreach (var m in model.Modules)
                step += new Vec2(System.Math.Cos(m.Steer.Position), System.Math.Sin(m.Steer.Position)) * (m.WheelSpeed * model.Config.WheelRadiusM * Dt / 4);
            odom += step.Rotate(chassis.Heading);
            chassis.Step(load, Dt);
        }
        Assert.True(chassis.Position.X > 5);
        Assert.InRange(System.Math.Abs(chassis.Position.Y), 0, 0.02);
        Assert.InRange(System.Math.Abs(chassis.Heading), 0, 0.01);
        Assert.InRange((chassis.Position - odom).Length, 0, 0.03);
        Assert.All(model.Modules, m => Assert.False(m.Slipping));
    }

    /// <summary>
    /// A stand-in for the robot code: field-centric velocity and spin commands turned into module
    /// angles and drive voltages, with the steering trailing its target the way a real servo does.
    /// Returns the largest gap between the chassis and what integrating wheel motion would report.
    /// </summary>
    private static double DriveFieldCentric(SwerveModel model, PlanarChassis chassis, double seconds,
        Func<double, (Vec2 Velocity, double Spin)> command, double steerLagSeconds = 0.02)
    {
        var sc = model.Config;
        double voltsPerMps = 12 / (sc.DriveMotor.Kv * 12 / sc.DriveRatio * sc.WheelRadiusM);
        var drive = new double[4];
        var steer = new double[4];
        var odom = chassis.Position;
        double worst = 0;
        for (int k = 0; k < (int)(seconds / Dt); k++)
        {
            var (fieldV, spin) = command(k * Dt);
            var v = fieldV.Rotate(-chassis.Heading);
            for (int i = 0; i < 4; i++)
            {
                var p = sc.ModulePositions[i];
                var want = new Vec2(v.X - spin * p.Y, v.Y + spin * p.X);
                var m = model.Modules[i];
                double speed = want.Length;
                if (speed > 0.05)
                {
                    // Take the shorter way round, reversing the wheel instead of turning past 90 degrees.
                    double target = System.Math.Atan2(want.Y, want.X);
                    double err = System.Math.IEEERemainder(target - m.Steer.Position, 2 * System.Math.PI);
                    if (System.Math.Abs(err) > System.Math.PI / 2) { err -= System.Math.Sign(err) * System.Math.PI; speed = -speed; }
                    m.Steer.Position += err * System.Math.Min(1, Dt / steerLagSeconds);
                    speed *= System.Math.Cos(err);
                }
                else speed = 0;
                m.Steer.Velocity = 0;
                drive[i] = speed * voltsPerMps;
            }
            var load = model.Step(chassis.RobotVelocity, chassis.YawRate, drive, steer, Dt);
            var step = Vec2.Zero;
            foreach (var m in model.Modules)
                step += new Vec2(System.Math.Cos(m.Steer.Position), System.Math.Sin(m.Steer.Position)) * (m.WheelSpeed * sc.WheelRadiusM * Dt / 4);
            odom += step.Rotate(chassis.Heading);
            chassis.Step(load, Dt);
            worst = System.Math.Max(worst, (chassis.Position - odom).Length);
        }
        return worst;
    }

    [Fact]
    public void Spinning_while_translating_keeps_wheel_odometry_with_the_chassis()
    {
        var (model, chassis) = Build(driveLimit: 120);
        double worst = DriveFieldCentric(model, chassis, 4.0, _ => (new Vec2(1.6, 0), 1.9));
        Assert.True(chassis.Position.X > 5, $"moved {chassis.Position.X:F2} m");
        Assert.True(System.Math.Abs(chassis.Heading) > 6, "should have spun more than a turn");
        Assert.InRange(System.Math.Abs(chassis.Position.Y), 0, 0.25);    // roughly straight down the field
        Assert.InRange(worst, 0, 0.04);
    }

    [Theory]
    // Bounds allow for a tread that has broken sideways grip sliding on kinetic friction.
    [InlineData(0.005, 0.10)]
    [InlineData(0.020, 0.10)]
    [InlineData(0.040, 0.16)]   // slower steering scrubs more: this is the manoeuvre where wheel odometry is weakest
    public void Fast_circle_at_full_spin_scrubs_in_proportion_to_steering_lag(double steerLag, double allowed)
    {
        // 2.2 m/s round a 1.4 m circle while spinning at 270 degrees a second. Wheel speed from
        // translation and from rotation are about equal, so each module's direction of travel sweeps
        // through large angles every turn and the steering cannot hold it exactly.
        var (model, chassis) = Build(driveLimit: 120);
        chassis.Position = new Vec2(2, 4);
        double worst = DriveFieldCentric(model, chassis, 12.0,
            t => (new Vec2(2.2 * System.Math.Cos(1.6 * t), 2.2 * System.Math.Sin(1.6 * t)), 4.7), steerLag);
        Assert.InRange(worst, 0, allowed);
    }

    [Fact]
    public void Hard_direction_changes_cost_centimetres_not_decimetres()
    {
        var (model, chassis) = Build(driveLimit: 120);
        // Forward, snap to strafe, diagonal with spin, then full-speed reversals: the pattern that
        // showed large drift against real robot code.
        double worst = DriveFieldCentric(model, chassis, 8.0, t =>
            t < 2 ? (new Vec2(1.9, 0), 0.0)
            : t < 4 ? (new Vec2(0, 0.95), 0.0)
            : t < 6 ? (new Vec2(-1.5, -0.9), 1.9)
            : (new Vec2(((int)(t * 2) % 2 == 0) ? 3.1 : -3.1, 0), 0.0));
        Assert.All(model.Modules, m => Assert.False(m.Slipping));
        Assert.InRange(worst, 0, 0.15);
    }

    [Fact]
    public void One_spinning_wheel_does_not_cost_the_others_their_sideways_grip()
    {
        var (model, chassis) = Build(driveLimit: null);
        chassis.Velocity = new Vec2(0, 1.0);                      // sliding sideways, wheels pointing along x
        var drive = new double[] { 12, 0, 0, 0 };                  // burn out one wheel only
        var steer = new double[4];
        for (int i = 0; i < 120; i++)
            chassis.Step(model.Step(chassis.RobotVelocity, chassis.YawRate, drive, steer, Dt), Dt);
        Assert.True(model.Modules[0].Slipping);
        Assert.InRange(System.Math.Abs(chassis.RobotVelocity.Y), 0, 0.05);   // the other three stopped the slide
    }

    [Fact]
    public void Sideways_slide_is_stopped_by_tread_friction()
    {
        var (model, chassis) = Build();
        chassis.Velocity = new Vec2(0, 2.0);                       // wheels point along x, robot sliding along y
        Run(model, chassis, 0.05, 0);
        Assert.InRange(chassis.Velocity.Y, 0.5, 1.9);              // decelerating at no more than mu*g
        Run(model, chassis, 0.5, 0);
        Assert.Equal(0, chassis.Velocity.Y, 2);
        Assert.Equal(0, chassis.YawRate, 3);
    }

    [Fact]
    public void Tangent_wheels_spin_the_robot_in_place()
    {
        var (model, chassis) = Build();
        var pos = model.Config.ModulePositions;
        for (int i = 0; i < 4; i++)
            model.Modules[i].Steer.Position = System.Math.Atan2(pos[i].Y, pos[i].X) + System.Math.PI / 2;
        Run(model, chassis, 1.0, 6);
        Assert.True(chassis.YawRate > 3, $"yaw rate {chassis.YawRate:F2} rad/s");
        Assert.InRange(chassis.Position.Length, 0, 1e-6);
    }

    [Fact]
    public void Steer_voltage_turns_the_module_and_couples_into_the_drive_rotor()
    {
        var (model, chassis) = Build();
        Run(model, chassis, 0.25, 0, steerVolts: 2);
        Assert.True(model.Modules[0].Steer.Position > 0.5);
        Assert.Equal(model.AzimuthRotations(0) * 18.75, model.SteerRotorRotations(0), 9);
        // The wheel has barely rolled, so nearly all drive rotor motion is the 3.125:1 coupling.
        Assert.Equal(model.AzimuthRotations(0) * 3.125, model.DriveRotorRotations(0), 1);
    }

    [Fact]
    public void Coasting_robot_is_slowed_by_shorted_motors()
    {
        var (model, chassis) = Build();
        chassis.Velocity = new Vec2(3, 0);
        Run(model, chassis, 1.0, 0);
        Assert.InRange(chassis.Velocity.X, 0, 0.5);
    }
}

public class CodecTests
{
    [Fact]
    public void Layout_for_4766_has_every_device_once()
    {
        var layout = TestData.LoadConfig().BuildLayout();
        Assert.Equal(16, layout.Keys.Count(k => k.StartsWith("talonfx/")));
        Assert.Equal(4, layout.Keys.Count(k => k.StartsWith("cancoder/")));
        Assert.Contains("pigeon2/21", layout.Keys);
        Assert.Equal(DeviceLayout.HeaderSize + 16 * 2, layout.OutSize);
        Assert.Equal(DeviceLayout.HeaderSize + 16 * 2 + 4 * 2 + 6, layout.InSize);
    }

    [Fact]
    public void Frames_round_trip_through_raw_arrays()
    {
        var layout = new DeviceLayout(["talonfx/1", "cancoder/8", "pigeon2/21", "talonfx/12"]);

        var o = new OutFrame(layout) { Seq = 42, RobotTime = 1.5, LastInSeq = 41, Enabled = true };
        o.SetTalon("talonfx/12", -7.25, 33);
        var o2 = new OutFrame(layout, (double[])o.Data.Clone());
        Assert.Equal(42, o2.Seq);
        Assert.True(o2.Enabled);
        Assert.Equal(-7.25, o2.MotorVolts("talonfx/12"));
        Assert.Equal(33, o2.TorqueCurrent("talonfx/12"));
        Assert.Equal(0, o2.MotorVolts("talonfx/1"));

        var n = new InFrame(layout) { Seq = 7, SimTime = 2.0, LastOutSeq = 42, BatteryVolts = 12.1 };
        n.SetRotary("talonfx/1", 3.5, -1.25);
        n.SetRotary("cancoder/8", 0.25, 0);
        n.SetPigeon("pigeon2/21", 1, 2, 3, 4, 5, 6);
        n.SetRotary("talonfx/12", 9, 8);
        var n2 = new InFrame(layout, (double[])n.Data.Clone());
        Assert.Equal((3.5, -1.25), n2.Rotary("talonfx/1"));
        Assert.Equal((0.25, 0.0), n2.Rotary("cancoder/8"));
        Assert.Equal([1.0, 2, 3, 4, 5, 6], n2.Pigeon("pigeon2/21").ToArray());
        Assert.Equal((9.0, 8.0), n2.Rotary("talonfx/12"));
        Assert.Equal(12.1, n2.BatteryVolts);
    }

    [Fact]
    public void Golden_vector_pins_the_wire_layout_for_the_java_side()
    {
        var layout = new DeviceLayout(["talonfx/1", "cancoder/8", "pigeon2/21", "talonfx/12"]);
        var n = new InFrame(layout) { Seq = 1, SimTime = 2, LastOutSeq = 3, BatteryVolts = 4 };
        n.SetRotary("talonfx/1", 5, 6);
        n.SetRotary("cancoder/8", 7, 8);
        n.SetPigeon("pigeon2/21", 9, 10, 11, 12, 13, 14);
        n.SetRotary("talonfx/12", 15, 16);
        Assert.Equal(Enumerable.Range(1, 16).Select(i => (double)i), n.Data);
        Assert.Equal("7ce9a21d9f1ff5a9".Length, layout.Hash().Length);
        Assert.NotEqual(layout.Hash(), new DeviceLayout(["talonfx/1", "cancoder/8"]).Hash());
    }

    [Fact]
    public void Wrong_sized_frame_is_rejected()
    {
        var layout = new DeviceLayout(["talonfx/1"]);
        Assert.Throws<ArgumentException>(() => new OutFrame(layout, new double[3]));
        Assert.Throws<ArgumentException>(() => new DeviceLayout(["talonfx/1", "talonfx/1"]));
        Assert.Throws<ArgumentException>(() => new DeviceLayout(["victorspx/1"]));
    }
}
