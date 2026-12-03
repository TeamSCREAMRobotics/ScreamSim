using ScreamSim.Core.Geometry;
using ScreamSim.Core.Model;
using ScreamSim.Core.Net;
using ScreamSim.Core.Sim;
using ScreamSim.Core.Swerve;

namespace ScreamSim.Core.Tests;

public class TankTests
{
    private static RobotConfig Tank(params int[] omni)
    {
        var cfg = new RobotConfig { Chassis = { MassKg = 50, YawInertiaKgM2 = 4 } };
        cfg.Drivetrain = new DrivetrainConfig
        {
            Type = "tank", WheelRadiusM = 0.0762, DriveRatio = 8.45, DriveMotor = "falcon500", TrackWidthM = 0.56,
            WheelXM = [0.25, 0, -0.25], OmniWheels = [.. omni],
            Left = new TankSideConfig { Motors = [1, 2] }, Right = new TankSideConfig { Motors = [3, 4], Opposed = [4] },
            Gyro = new GyroConfig { Can = 9 },
        };
        return cfg;
    }

    /// <summary>Drive with fixed voltages on the two sides for a while; return the chassis and the last sensor frame.</summary>
    private static (PlanarChassis Chassis, InFrame Frame, SimSession Session) Run(RobotConfig cfg, double left, double right, double seconds)
    {
        var session = new SimSession(cfg, null);
        var chassis = new PlanarChassis(cfg.Chassis.MassKg, cfg.Chassis.YawInertiaKgM2);
        var frame = new OutFrame(session.Layout);
        var sensors = new InFrame(session.Layout);
        const double dt = 1.0 / 240;
        for (double t = 0; t < seconds; t += dt)
        {
            frame.Seq++;
            foreach (int can in cfg.Drivetrain.Left.Motors) frame.SetTalon(cfg.MotorKey(can), left, 0);
            foreach (int can in cfg.Drivetrain.Right.Motors) frame.SetTalon(cfg.MotorKey(can), right, 0);
            chassis.Step(session.Step(frame, chassis.RobotVelocity, chassis.YawRate, dt), dt);
            session.Fill(sensors, chassis.Heading, chassis.YawRate);
        }
        return (chassis, sensors, session);
    }

    [Fact]
    public void LayoutIsTheSideMotorsAndTheGyro()
    {
        var layout = Tank().BuildLayout();
        Assert.Equal(["talonfx/1", "talonfx/2", "talonfx/3", "talonfx/4", "pigeon2/9"], layout.Keys);
    }

    [Fact]
    public void EqualVoltsDriveStraightAtTheGearedSpeed()
    {
        var cfg = Tank();
        var (chassis, sensors, _) = Run(cfg, 6, 6, 4);
        // Half voltage: about half the free speed at the wheel, less a little for losses.
        double free = Motors.DcMotor.Falcon500.FreeSpeedRadPerSec / cfg.Drivetrain.DriveRatio * cfg.Drivetrain.WheelRadiusM;
        Assert.InRange(chassis.Velocity.X, 0.45 * free, 0.52 * free);
        Assert.Equal(0, chassis.Velocity.Y, 3);
        Assert.Equal(0, chassis.Heading, 3);
        // The motors read the distance travelled, and an opposed follower reads it backwards.
        double turns = chassis.Position.X / (2 * Math.PI * cfg.Drivetrain.WheelRadiusM) * cfg.Drivetrain.DriveRatio;
        Assert.InRange(sensors.Rotary("talonfx/1").Position, 0.99 * turns, 1.01 * turns);
        Assert.Equal(sensors.Rotary("talonfx/1").Position, sensors.Rotary("talonfx/3").Position, 6);
        Assert.Equal(-sensors.Rotary("talonfx/3").Position, sensors.Rotary("talonfx/4").Position, 6);
    }

    [Fact]
    public void OppositeVoltsTurnOnTheSpot()
    {
        var (chassis, _, _) = Run(Tank(), -6, 6, 2);
        Assert.True(chassis.YawRate > 1, $"yaw rate {chassis.YawRate}");
        Assert.True(chassis.Position.Length < 0.05, $"moved {chassis.Position.Length} m");
    }

    [Fact]
    public void OmniCornersTurnFasterThanSixTractionWheels()
    {
        // Traction wheels at the corners have to be dragged sideways to turn; omni wheels roll.
        double traction = Run(Tank(), -4, 4, 2).Chassis.YawRate;
        double omni = Run(Tank(0, 2), -4, 4, 2).Chassis.YawRate;
        Assert.True(omni > traction * 1.15, $"omni {omni:F2} rad/s, traction {traction:F2} rad/s");
        // With no scrub the turn rate is what the wheel speed gives across the track.
        var cfg = Tank(0, 2);
        double wheel = Motors.DcMotor.Falcon500.FreeSpeedRadPerSec * 4 / 12 / cfg.Drivetrain.DriveRatio * cfg.Drivetrain.WheelRadiusM;
        Assert.InRange(omni, 0.85 * wheel / (cfg.Drivetrain.TrackWidthM / 2), 1.0 * wheel / (cfg.Drivetrain.TrackWidthM / 2));
    }

    [Fact]
    public void InvertedSideDrivesTheOtherWay()
    {
        var cfg = Tank();
        cfg.Drivetrain.Right.Invert = true;
        var (chassis, sensors, _) = Run(cfg, 6, -6, 3);
        Assert.True(chassis.Velocity.X > 1, $"speed {chassis.Velocity.X}");
        Assert.True(sensors.Rotary("talonfx/3").Position < -1);
    }

    [Fact]
    public void TankConfigRoundTripsThroughJson()
    {
        var back = RobotConfig.FromJson(Tank(0, 2).ToJson());
        Assert.True(back.Drivetrain.IsTank);
        Assert.Equal([1, 2], back.Drivetrain.Left.Motors);
        Assert.Equal(6, back.Drivetrain.WheelPositions().Count);
        Assert.Equal(new Vec2(0.25, -0.28), back.Drivetrain.WheelPositions()[3]);
    }
}