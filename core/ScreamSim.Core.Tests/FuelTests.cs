using ScreamSim.Core.Game;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Net;
using ScreamSim.Core.Sim;
using ScreamSim.Core.Vision;

namespace ScreamSim.Core.Tests;

public class FuelTests
{
    private const double Dt = 1.0 / 240, In = 0.0254;

    private static readonly FieldDefinition Field = Rebuilt2026.Build(AprilTagField.FromJson(
        File.ReadAllText(Path.Combine(TestData.RepoRoot, "fields", "2026-rebuilt", "apriltags.json"))));

    [Fact]
    public void Fuel_is_staged_as_the_manual_says()
    {
        Assert.Equal(5.91 * In, Field.FuelDiameterM, 6);
        Assert.InRange(Field.FuelMassKg, 0.203, 0.227);
        // 24 in each depot; the centre box holds 408 in one layer and one robot's preload of 8 comes out of it.
        Assert.Equal(24, Field.Fuel.Single(s => s.Name == "blue depot").Positions(Field.FuelDiameterM).Count());
        Assert.Equal(24, Field.Fuel.Single(s => s.Name == "red depot").Positions(Field.FuelDiameterM).Count());
        var neutral = Field.Fuel.Single(s => s.Name == "neutral zone");
        var spots = neutral.Positions(Field.FuelDiameterM).ToList();
        Assert.Equal(400, spots.Count);
        Assert.Equal(spots.Count, spots.Distinct().Count());
        Assert.All(spots, p => Assert.InRange(p.X, Field.LengthM / 2 - 36 * In, Field.LengthM / 2 + 36 * In));
        Assert.All(spots, p => Assert.InRange(p.Y, Field.WidthM / 2 - 103 * In, Field.WidthM / 2 + 103 * In));
        // No two closer than a ball.
        Assert.True(spots.Zip(spots.Skip(1)).All(pair => (pair.First - pair.Second).Length >= Field.FuelDiameterM - 1e-9));
    }

    [Fact]
    public void A_ball_scores_only_at_the_bottom_of_its_hubs_throat()
    {
        var blue = Field.Goals.Single(g => g.Alliance == "blue");
        double r = Field.FuelDiameterM / 2, x = blue.CenterM[0], y = blue.CenterM[1];
        Assert.True(blue.Scores(new Vec3(x, y, blue.FloorHeightM + r), r));             // resting on the throat floor
        Assert.False(blue.Scores(new Vec3(x, y, 72 * In), r));                          // still at the rim
        Assert.False(blue.Scores(new Vec3(x + 0.45, y, blue.FloorHeightM + r), r));     // out on the funnel wall
        Assert.False(blue.Scores(new Vec3(x, y, 0.1), r));                              // on the carpet
        // It comes back out on the neutral-zone side of each hub.
        Assert.Equal(4, blue.ExitsM.Length);
        Assert.All(blue.ExitsM, e => Assert.True(e[0] > x + 0.6));
        Assert.True(blue.ExitVelocityM[0] > 0);
        var red = Field.Goals.Single(g => g.Alliance == "red");
        Assert.All(red.ExitsM, e => Assert.True(e[0] < red.CenterM[0] - 0.6));
        Assert.True(red.ExitVelocityM[0] < 0);
    }

    [Fact]
    public void Drag_shortens_a_shot()
    {
        double? still = Ballistics.RangeAtHeight(7, 60, 0.5, 1.8, 1e-6, 0.215);
        double? air = Ballistics.RangeAtHeight(7, 60, 0.5, 1.8, 0.150, 0.215);
        // Without drag this is the textbook parabola.
        double vx = 7 * System.Math.Cos(System.Math.PI / 3), vz = 7 * System.Math.Sin(System.Math.PI / 3);
        double t = (vz + System.Math.Sqrt(vz * vz - 2 * Ballistics.Gravity * 1.3)) / Ballistics.Gravity;
        Assert.Equal(vx * t, still!.Value, 2);
        Assert.InRange(air!.Value, still.Value * 0.80, still.Value * 0.97);
        Assert.Null(Ballistics.RangeAtHeight(3, 60, 0.5, 1.8, 0.150, 0.215));          // never gets that high
    }

    [Theory]
    // Distance from robot centre to hub centre against flywheel speed, from the 4766 code's shot map.
    [InlineData(1.139, 38.0)]
    [InlineData(1.607, 42.0)]
    [InlineData(2.066, 45.0)]
    [InlineData(2.538, 48.5)]
    [InlineData(3.021, 52.8)]
    [InlineData(3.825, 60.0)]
    public void The_teams_measured_shots_come_down_inside_the_hub(double distance, double rps)
    {
        var shooter = TestData.LoadConfig().Shooters[0];
        double speed = shooter.Efficiency * rps * 2 * System.Math.PI * shooter.WheelRadiusM;
        double? range = Ballistics.RangeAtHeight(speed, shooter.LaunchAngleDeg, shooter.ExitM[2], 72 * In, Field.FuelDiameterM, Field.FuelMassKg, shooter.SpinRatio);
        // The opening is 41.7 in across its flats; the ball's centre has to be a radius inside it.
        Assert.InRange(range!.Value + shooter.ExitM[0], distance - (41.7 / 2 * In - Field.FuelDiameterM / 2), distance + (41.7 / 2 * In - Field.FuelDiameterM / 2));
    }

    private static (SimSession Session, FuelHandler Fuel, OutFrame Frame) Robot()
    {
        var cfg = TestData.LoadConfig();
        var session = new SimSession(cfg, ScreamSim.Core.Model.RobotModel.FromJson(File.ReadAllText(Path.Combine(TestData.RepoRoot, "robots", "4766-2026", "model.json"))));
        return (session, new FuelHandler(cfg, session), new OutFrame(session.Layout));
    }

    private static void Run(SimSession session, OutFrame frame, double seconds)
    {
        for (int i = 0; i < (int)(seconds / Dt); i++) { frame.Seq++; session.Step(frame, Vec2.Zero, 0, Dt); }
    }

    [Fact]
    public void Intake_collects_only_when_deployed_and_running_and_stops_when_full()
    {
        var (session, fuel, frame) = Robot();
        var cfg = session.Config;
        var intake = cfg.Intakes[0];
        var inZone = new Vec3(intake.CenterM[0], intake.CenterM[1], 0.075);

        Assert.Null(fuel.IntakeFor(inZone));                            // roller not turning
        frame.SetTalon(DeviceLayout.TalonFx(cfg.Rollers.Single(r => r.Name == intake.Roller).Motors[0]), 9, 0);
        Run(session, frame, 0.5);
        // The robot starts with its intake stowed inside the frame: a turning roller picks nothing up.
        var pivot = session.Mechanisms.Single(m => m.Name == intake.Requires!.Mechanism);
        Assert.True(pivot.Joint.Position < intake.Requires!.Above);
        Assert.Null(fuel.IntakeFor(inZone));
        pivot.Joint.Position = 0;
        Assert.True(fuel.AnyIntakeRunning);
        Assert.Null(fuel.IntakeFor(new Vec3(-0.5, 0, 0.075)));          // behind the robot
        Assert.Same(intake, fuel.IntakeFor(inZone));
        // A ball already resting in the hopper above the intake is not picked up again.
        Assert.Null(fuel.IntakeFor(new Vec3(intake.CenterM[0], 0, cfg.Chassis.DeckHeightM + 0.075)));

        fuel.Held = fuel.Capacity - 1;
        Assert.NotNull(fuel.IntakeFor(inZone));
        fuel.Collect();
        Assert.Null(fuel.IntakeFor(inZone));                            // 40 is all it holds
    }

    [Fact]
    public void The_preload_fits_in_the_hopper_without_touching()
    {
        var cfg = TestData.LoadConfig();
        var (session, fuel, _) = Robot();
        var spots = cfg.Hopper.LoadPositions(Field.FuelDiameterM).ToList();
        Assert.Equal(cfg.Hopper.Preload, spots.Count);
        Assert.All(spots, s => Assert.True(fuel.InHopper(s)));
        Assert.All(spots, s => Assert.True(s.Z - Field.FuelDiameterM / 2 >= cfg.Chassis.DeckHeightM));
        for (int i = 0; i < spots.Count; i++)
            for (int j = i + 1; j < spots.Count; j++)
                Assert.True((spots[i] - spots[j]).Length >= Field.FuelDiameterM);
        // Not already in a feeder's mouth or outside on the bumpers.
        Assert.False(fuel.InHopper(new Vec3(0, 0.40, 0.25)));
    }

    [Fact]
    public void Floor_rollers_carry_fuel_toward_the_shooters_only_while_they_turn()
    {
        var (session, fuel, frame) = Robot();
        var cfg = session.Config;
        var onFloor = new Vec3(0.25, 0.1, cfg.Chassis.DeckHeightM + 0.075);
        Assert.Null(fuel.Convey(onFloor, Vec3.Zero));
        frame.SetTalon(DeviceLayout.TalonFx(cfg.Rollers.Single(r => r.Name == "indexer").Motors[0]), 12, 0);
        Run(session, frame, 0.5);
        var carried = fuel.Convey(onFloor, Vec3.Zero)!.Value;
        Assert.InRange(carried.X, -Ballistics.Gravity, -2);             // rearward, toward the feeders, no harder than grip allows
        Assert.Equal(0, carried.Y, 6);
        // A ball already moving at the rollers' speed is left alone; one riding on top is not touched.
        Assert.Equal(0, fuel.Convey(onFloor, new Vec3(-session.Rollers.Single(r => r.Config.Name == "indexer").Rps * 0.02, 0, 0))!.Value.X, 3);
        Assert.Null(fuel.Convey(onFloor + new Vec3(0, 0, 0.16), Vec3.Zero));
        // Against the back wall, out to the side, the centring wheels push toward the lanes.
        Assert.True(fuel.Convey(new Vec3(0.03, 0.25, onFloor.Z), Vec3.Zero)!.Value.Y < -2);
        Assert.True(fuel.Convey(new Vec3(0.03, -0.25, onFloor.Z), Vec3.Zero)!.Value.Y > 2);
    }

    [Fact]
    public void Each_shooter_takes_fuel_from_its_own_mouth_and_throws_it_at_flywheel_speed()
    {
        var (session, fuel, frame) = Robot();
        var cfg = session.Config;
        Assert.Equal(2, cfg.Shooters.Count);
        var left = cfg.Shooters[0];
        var mouth = new Vec3(left.FeedCenterM[0], left.FeedCenterM[1], left.FeedCenterM[2]);
        var flywheel = session.Rollers.Single(r => r.Config.Name == left.Flywheel);

        frame.SetTalon(DeviceLayout.TalonFx(flywheel.Config.Motors[0]), 6, 0);
        Run(session, frame, 2.0);
        Assert.False(fuel.TryFeed(0, mouth));                           // feeder still: nothing leaves

        frame.SetTalon(DeviceLayout.TalonFx(cfg.Rollers.Single(r => r.Name == left.Feeder).Motors[0]), 12, 0);
        Run(session, frame, 0.5);
        Assert.False(fuel.TryFeed(1, mouth));                           // that ball is in the other lane
        Assert.False(fuel.TryFeed(0, mouth + new Vec3(0.3, 0, 0)));     // not at the feeder yet
        Assert.True(fuel.TryFeed(0, mouth));
        Assert.True(fuel.Feeding(0));
        Assert.False(fuel.TryFeed(0, mouth));                           // one at a time per lane
        Assert.True(fuel.TryFeed(1, new Vec3(mouth.X, -mouth.Y, mouth.Z)));   // the lanes feed independently

        double before = flywheel.Rps;
        var shot = fuel.Launch(0, Field.FuelMassKg);
        Assert.Equal(left.ExitM[1], shot.Exit.Y, 6);
        Assert.Equal(left.Efficiency * before * 2 * System.Math.PI * left.WheelRadiusM, shot.Velocity.Length, 0);
        Assert.InRange(System.Math.Atan2(shot.Velocity.Z, shot.Velocity.X) * 180 / System.Math.PI, left.LaunchAngleDeg - 4, left.LaunchAngleDeg + 4);
        Assert.InRange(flywheel.Rps, before * 0.5, before * 0.98);      // the shot took energy out of the wheel
        Assert.Equal(1, fuel.Shots);

        // The lane is clear but the feeder needs its interval before the next ball.
        Assert.False(fuel.TryFeed(0, mouth));
        fuel.Step(1.0 / left.FeedPerSecond + 1e-6);
        Assert.True(fuel.TryFeed(0, mouth));
    }
    [Fact]
    public void A_hood_changes_the_angle_of_the_shot_and_swings_the_exit_with_it()
    {
        // The 4766 shooter turned into one that throws backward off a drum, with a hood on the intake's pivot for want of a real one.
        var cfg = TestData.LoadConfig();
        var s = cfg.Shooters[0];
        s.YawDeg = 180; s.LaunchAngleDeg = 69.2; s.SpreadDeg = 0; s.SpeedSpread = 0;
        s.ExitM = [-0.170, 0, 0.516];
        s.Hood = "intakePivot"; s.HoodDegPerUnit = -180 / System.Math.PI; s.HoodPivotM = [-0.283, 0.473];
        var session = new SimSession(cfg, ScreamSim.Core.Model.RobotModel.FromJson(File.ReadAllText(Path.Combine(TestData.RepoRoot, "robots", "4766-2026", "model.json"))));
        var fuel = new FuelHandler(cfg, session);
        var hood = session.Mechanisms.Single(m => m.Name == "intakePivot");
        session.Rollers.Single(r => r.Config.Name == s.Flywheel).Joint.Velocity = 300;

        double Elevation(Shot shot) => System.Math.Atan2(shot.Velocity.Z, -shot.Velocity.X) * 180 / System.Math.PI;
        hood.Joint.Position = 0;
        var steep = fuel.Launch(0, Field.FuelMassKg);
        Assert.Equal(69.2, Elevation(steep), 1);
        Assert.True(steep.Velocity.X < 0);                               // thrown backward
        Assert.Equal(-0.170, steep.Exit.X, 3);

        // The hood turned 0.5 rad: the shot is that much flatter, and the exit has moved round the drum, up and back.
        session.Rollers.Single(r => r.Config.Name == s.Flywheel).Joint.Velocity = 300;
        hood.Joint.Position = 0.5;
        var flat = fuel.Launch(0, Field.FuelMassKg);
        Assert.Equal(69.2 - 0.5 * 180 / System.Math.PI, Elevation(flat), 1);
        Assert.True(flat.Exit.X < steep.Exit.X && flat.Exit.Z > steep.Exit.Z);
        // It stays the same distance from the axis, and square to the shot.
        double Radius(Shot shot) => System.Math.Sqrt(System.Math.Pow(shot.Exit.X + 0.283, 2) + System.Math.Pow(shot.Exit.Z - 0.473, 2));
        Assert.Equal(Radius(steep), Radius(flat), 6);
        Assert.Equal(0, (flat.Exit.X + 0.283) * flat.Velocity.X + (flat.Exit.Z - 0.473) * flat.Velocity.Z, 2);
    }
}