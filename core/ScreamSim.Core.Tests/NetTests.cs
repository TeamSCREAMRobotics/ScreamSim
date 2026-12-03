using ScreamSim.Core.Geometry;
using ScreamSim.Core.Net;
using ScreamSim.Core.Sim;
using ScreamSim.Core.Swerve;

namespace ScreamSim.Core.Tests;

public class MsgPackTests
{
    [Fact]
    public void Values_round_trip()
    {
        var w = new MsgPackWriter();
        w.ArrayHeader(4);
        w.Int(7);
        w.Int(1_234_567_890_123);
        w.Int(17);
        w.ArrayHeader(3);
        w.Double(1.5); w.Double(-2.25); w.Double(0);
        w.ArrayHeader(4);
        w.Int(-1); w.Int(-200); w.Bool(true); w.String("hello");
        w.String(new string('x', 300));
        w.Binary([1, 2, 3]);

        var r = new MsgPackReader(w.Written.Span);
        var a = Assert.IsType<object?[]>(r.Read());
        Assert.Equal(7L, a[0]);
        Assert.Equal(1_234_567_890_123L, a[1]);
        Assert.Equal(17L, a[2]);
        Assert.Equal(new object?[] { 1.5, -2.25, 0.0 }, Assert.IsType<object?[]>(a[3]));
        Assert.Equal(new object?[] { -1L, -200L, true, "hello" }, Assert.IsType<object?[]>(r.Read()));
        Assert.Equal(300, Assert.IsType<string>(r.Read()).Length);
        Assert.Equal(new byte[] { 1, 2, 3 }, Assert.IsType<byte[]>(r.Read()));
        Assert.True(r.AtEnd);
    }

    [Fact]
    public void Known_encodings_match_the_spec()
    {
        var w = new MsgPackWriter();
        w.ArrayHeader(2); w.Int(5); w.Double(1.0);
        Assert.Equal(new byte[] { 0x92, 0x05, 0xCB, 0x3F, 0xF0, 0, 0, 0, 0, 0, 0 }, w.Written.ToArray());

        // Sixteen-element array and an unsigned 16-bit integer, as another encoder would write them.
        var r = new MsgPackReader([0xDC, 0x00, 0x01, 0xCD, 0x01, 0x00]);
        Assert.Equal(new object?[] { 256L }, Assert.IsType<object?[]>(r.Read()));
    }

    [Fact]
    public void Nt_value_converts_integral_doubles()
    {
        var v = new NtValue("/x", "double[]", new object?[] { 1L, 2.5 }, 0, 1);
        Assert.Equal([1.0, 2.5], v.AsDoubleArray());
    }
}

public class SessionTests(CadFixture cad) : IClassFixture<CadFixture>
{
    private const double Dt = 1.0 / 240;

    [Fact]
    public void Session_drives_and_reports_consistent_sensors()
    {
        var session = new SimSession(cad.Config, cad.Result.Model);
        var chassis = new PlanarChassis(cad.Config.Chassis.MassKg, cad.Config.Chassis.YawInertiaKgM2);
        var frame = new OutFrame(session.Layout) { Enabled = true };
        foreach (var m in cad.Config.Drivetrain.Modules) frame.SetTalon(DeviceLayout.TalonFx(m.Drive), 6, 0);
        frame.SetTalon("talonfx/16", 8, 0); // flywheel leader

        var inFrame = new InFrame(session.Layout);
        for (int i = 0; i < 480; i++)
        {
            frame.Seq = i + 1;
            chassis.Step(session.Step(frame, chassis.RobotVelocity, chassis.YawRate, Dt), Dt);
            session.Fill(inFrame, chassis.Heading, chassis.YawRate);
        }

        Assert.InRange(chassis.Velocity.X, 2.3, 2.7);                       // half of 5.23 m/s
        Assert.Equal(480, inFrame.Seq);
        Assert.Equal(480, inFrame.LastOutSeq);
        Assert.InRange(inFrame.BatteryVolts, 11.5, 12.6);

        // Drive rotor speed agrees with chassis speed through the wheel and gearing.
        var (_, rps) = inFrame.Rotary("talonfx/1");
        Assert.Equal(chassis.Velocity.X / (2 * System.Math.PI * 0.0508) * cad.Config.Drivetrain.DriveRatio, rps, 1);

        // Flywheel leader spins forward, its opposed follower reads the mirror image.
        var lead = inFrame.Rotary("talonfx/16");
        var follow = inFrame.Rotary("talonfx/17");
        Assert.True(lead.Velocity > 50);
        Assert.Equal(-lead.Velocity, follow.Velocity, 9);

        // Intake pivot boots at rotor zero and stays put with no voltage against its hard stop or friction-free gravity.
        Assert.Equal(0, inFrame.Pigeon("pigeon2/21")[0], 6);
    }

    [Fact]
    public void No_frame_means_no_voltage()
    {
        var session = new SimSession(cad.Config, null);
        var load = session.Step(null, Vec2.Zero, 0, Dt);
        Assert.Equal(0, load.Force.Length, 9);
        Assert.Empty(session.Mechanisms);
    }

    [Fact]
    public void True_pose_quaternion_encodes_heading()
    {
        double[] p = SimSession.TruePose(new Vec2(1, 2), System.Math.PI / 2);
        Assert.Equal([1.0, 2, 0], p[..3]);
        Assert.Equal(System.Math.Sqrt(0.5), p[3], 9);
        Assert.Equal(System.Math.Sqrt(0.5), p[6], 9);
    }

    [Fact]
    public void Tilt_reaches_the_gyro_with_pigeon_signs_and_the_true_pose()
    {
        var cfg = TestData.LoadConfig();
        var session = new SimSession(cfg, null);
        var frame = new InFrame(session.Layout);
        // Nose up 0.2 rad and rising, left side up 0.1 rad.
        var tilt = new ChassisTilt(0.05, 0.2, 0.1, 1.5, -0.5);
        session.Fill(frame, 0.3, 0.7, tilt);
        // Pigeon 2: yaw, pitch (nose down positive), roll, then rates about x (roll), y (pitch), z (yaw).
        Assert.Equal([0.3, -0.2, 0.1, -0.5, -1.5, 0.7], frame.Pigeon(DeviceLayout.Pigeon2(cfg.Drivetrain.Gyro!.Can)).ToArray());

        // Nose-up pitch alone is a negative turn about y; height is carried in z.
        double[] p = SimSession.TruePose(new Vec2(1, 2), 0, new ChassisTilt(0.05, 0.2, 0, 0, 0));
        Assert.Equal(0.05, p[2]);
        Assert.Equal(-System.Math.Sin(0.1), p[5], 9);
        Assert.Equal(0, p[4], 9);
    }
}
