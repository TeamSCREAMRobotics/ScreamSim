using System.Xml.Linq;
using ScreamSim.Core.Game;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Import;
using ScreamSim.Core.Model;
using ScreamSim.Core.Motors;
using ScreamSim.Core.Sim;
using ScreamSim.Core.Vision;

namespace ScreamSim.Core.Tests;

/// <summary>
/// Turrets: a shooter (and perhaps a camera) on a joint that turns about an upright axis, often with
/// no stops. There is no turret robot's CAD to test with, so the export here is made by hand.
/// </summary>
public class TurretTests
{
    private const double Deg = System.Math.PI / 180;

    /// <summary>
    /// A chassis with a turret on a joint with no stops at (0.1, 0, 0.3), carrying a dozen parts; one
    /// swerve module's steering (upright, no stops, three parts); and a wheel on a level axle.
    /// </summary>
    private static UrdfModel Export(string turretType = "continuous", string turretAxis = "0 0 1", string? limits = null)
    {
        var robot = new XElement("robot", new XAttribute("name", "turret-test"));
        void Link(string name, double mass = 0.2, string com = "0.15 0 0.1") => robot.Add(new XElement("link", new XAttribute("name", name),
            new XElement("inertial", new XElement("mass", new XAttribute("value", mass)), new XElement("origin", new XAttribute("xyz", com))),
            new XElement("visual", new XElement("geometry", new XElement("mesh", new XAttribute("filename", $"package://r/meshes/{name}.gltf"))))));
        void Joint(string name, string type, string parent, string child, string xyz = "0 0 0", string axis = "0 0 1", string? limit = null)
        {
            var j = new XElement("joint", new XAttribute("name", name), new XAttribute("type", type),
                new XElement("parent", new XAttribute("link", parent)), new XElement("child", new XAttribute("link", child)),
                new XElement("origin", new XAttribute("xyz", xyz)), new XElement("axis", new XAttribute("xyz", axis)));
            if (limit != null) j.Add(new XElement("limit", new XAttribute("lower", limit.Split(' ')[0]), new XAttribute("upper", limit.Split(' ')[1])));
            robot.Add(j);
        }

        Link("root", 30, "0 0 0.1");
        Link("turret_base");
        Joint("turret", turretType, "root", "turret_base", "0.1 0 0.3", turretAxis, limits);
        for (int i = 0; i < 11; i++) { Link($"turret_part_{i}"); Joint($"turret_fix_{i}", "fixed", "turret_base", $"turret_part_{i}"); }
        Link("fork");
        Joint("steer", "continuous", "root", "fork", "0.3 0.3 0.1");
        Link("wheel"); Joint("wheel_fix", "fixed", "fork", "wheel");
        Link("bevel"); Joint("bevel_fix", "fixed", "fork", "bevel");
        Link("roller");
        Joint("axle", "continuous", "root", "roller", "0.3 0 0.2", "0 1 0");
        return UrdfParser.Parse(new XDocument(robot));
    }

    [Theory]
    [InlineData("continuous", "0 0 1", null, 1.0)]
    [InlineData("continuous", "0 0 -1", null, -1.0)]
    [InlineData("revolute", "0 0 1", "-10000 10000", 1.0)]        // the exporter's way of writing "no limits"
    public void An_upright_joint_with_no_stops_that_carries_a_lot_is_offered_as_a_turret(string type, string axis, string? limits, double up)
    {
        var list = ImportAudit.ListCandidates(Export(type, axis, limits));
        var turret = Assert.Single(list);                            // not the module's steering, not the roller
        Assert.Equal("turret", turret.Joint);
        Assert.True(turret.Unlimited);
        Assert.Equal(up, turret.AxisUp, 6);
        Assert.Equal(12, turret.PartCount);
        Assert.Equal((0.0, 0.0), (turret.Lower, turret.Upper));
    }

    [Fact]
    public void A_turret_with_stops_is_an_ordinary_mechanism()
    {
        var turret = Assert.Single(ImportAudit.ListCandidates(Export("revolute", "0 0 1", "-3 3")));
        Assert.False(turret.Unlimited);
        Assert.Equal((-3.0, 3.0), (turret.Lower, turret.Upper));
    }

    private static (RobotModel Model, Mechanism Turret) Build()
    {
        var options = new ReduceOptions();
        options.Mechanisms["turret"] = "turret";
        var model = ModelReducer.Reduce(Export(), options);
        var mechanism = Mechanism.Create(model, new MechanismConfig { Name = "turret", Joint = "turret", Motors = [30], Ratio = 40, RotorZeroAt = "upper" });
        return (model, mechanism);
    }

    [Fact]
    public void A_turret_with_no_stops_goes_all_the_way_round()
    {
        var (model, turret) = Build();
        Assert.True(model.GetBody("turret").Unlimited);
        Assert.Equal(12, model.GetBody("turret").Parts.Count);
        Assert.Equal(0, turret.RotorRotations, 9);                   // the rotor reads zero where the CAD draws it

        for (int i = 0; i < 240 * 6; i++) turret.Step(6, 1.0 / 240);
        Assert.True(turret.Joint.Position > 4 * System.Math.PI, $"turned {turret.Joint.Position:F1} rad");
        Assert.Equal(turret.Joint.Position * 40 / (2 * System.Math.PI), turret.RotorRotations, 6);
        for (int i = 0; i < 240 * 12; i++) turret.Step(-6, 1.0 / 240);
        Assert.True(turret.Joint.Position < -4 * System.Math.PI);    // and back past where it started, the other way
    }

    [Fact]
    public void A_joint_that_is_not_named_as_a_mechanism_stays_locked()
    {
        var model = ModelReducer.Reduce(Export(), new ReduceOptions());
        Assert.Single(model.Bodies);
        Assert.Throws<ArgumentException>(() => { var o = new ReduceOptions(); o.Mechanisms["turret_fix_0"] = "x"; ModelReducer.Reduce(Export(), o); });
    }

    [Fact]
    public void A_camera_on_the_turret_looks_where_the_turret_points()
    {
        var (model, _) = Build();
        var camera = new CameraMount { Name = "limelight-turret", Position = new Vec3(0.3, 0, 0.5), YawDeg = 0, PitchDeg = 20 };
        Pose Motion(double q) => model.PoseInChassis("turret", new Dictionary<string, double> { ["turret"] = q }) * model.ZeroPoseInChassis("turret").Inverse();

        var still = camera.MovedBy(Motion(0));
        Assert.Equal((0.3, 0.0, 0.5), (System.Math.Round(still.Position.X, 9), System.Math.Round(still.Position.Y, 9), System.Math.Round(still.Position.Z, 9)));
        Assert.Equal((0.0, 20.0), (System.Math.Round(still.YawDeg, 6), System.Math.Round(still.PitchDeg, 6)));

        // A quarter turn to the left about the axis at (0.1, 0): the lens goes from 0.2 m ahead of the axis to 0.2 m left of it.
        var turned = camera.MovedBy(Motion(90 * Deg));
        Assert.Equal(0.1, turned.Position.X, 6);
        Assert.Equal(0.2, turned.Position.Y, 6);
        Assert.Equal(0.5, turned.Position.Z, 6);
        Assert.Equal(90, turned.YawDeg, 6);
        Assert.Equal(20, turned.PitchDeg, 6);
        Assert.Equal(camera.HorizontalFovDeg, turned.HorizontalFovDeg);
    }

    [Fact]
    public void A_tag_behind_the_robot_comes_into_view_when_the_turret_turns_to_it()
    {
        var field = new AprilTagField([new AprilTag(1, new Vec3(0, 4, 0.6), new Vec3(1, 0, 0))], 16.5, 8);
        var (model, _) = Build();
        var atZero = new CameraMount { Name = "c", Position = new Vec3(0.3, 0, 0.5) };
        var emulator = new LimelightEmulator(atZero, field);
        // The robot at (3, 4) facing +x has the tag straight behind it.
        Assert.False(emulator.Capture(new Vec2(3, 4), 0, 30).HasTarget);
        emulator.Mount = atZero.MovedBy(model.PoseInChassis("turret", new Dictionary<string, double> { ["turret"] = 180 * Deg }) * model.ZeroPoseInChassis("turret").Inverse());
        var frame = emulator.Capture(new Vec2(3, 4), 0, 30);
        Assert.True(frame.HasTarget);
        Assert.Equal(0, frame.Primary!.TxDeg, 3);
    }

    [Fact]
    public void A_turret_turns_the_shot_and_carries_the_exit_round_its_axis()
    {
        // The 4766 shooter on a turret, with the intake's pivot standing in for the turret's joint.
        var cfg = TestData.LoadConfig();
        var s = cfg.Shooters[0];
        s.YawDeg = 180; s.LaunchAngleDeg = 60; s.SpreadDeg = 0; s.SpeedSpread = 0; s.Hood = ""; s.ExitWidthM = 0;
        s.ExitM = [-0.2, 0, 0.5];
        s.Turret = "intakePivot"; s.TurretPivotM = [0.1, 0];
        var session = new SimSession(cfg, RobotModel.FromJson(File.ReadAllText(Path.Combine(TestData.RepoRoot, "robots", "4766-2026", "model.json"))));
        var fuel = new FuelHandler(cfg, session);
        var turret = session.Mechanisms.Single(m => m.Name == "intakePivot");
        var flywheel = session.Rollers.Single(r => r.Config.Name == s.Flywheel);

        Shot At(double q, double degPerUnit = 180 / System.Math.PI)
        {
            s.TurretDegPerUnit = degPerUnit;
            turret.Joint.Position = q;
            flywheel.Joint.Velocity = 300;
            return fuel.Launch(0, 0.215);
        }
        static double Heading(Shot shot) => System.Math.Atan2(shot.Velocity.Y, shot.Velocity.X) / Deg;
        static double Elevation(Shot shot) => System.Math.Atan2(shot.Velocity.Z, System.Math.Sqrt(shot.Velocity.X * shot.Velocity.X + shot.Velocity.Y * shot.Velocity.Y)) / Deg;

        // As drawn: straight out of the back, from 0.3 m behind the axis.
        var back = At(0);
        Assert.Equal(180, System.Math.Abs(Heading(back)), 6);
        Assert.Equal((-0.2, 0.0, 0.5), (System.Math.Round(back.Exit.X, 9), System.Math.Round(back.Exit.Y, 9), back.Exit.Z));

        // A quarter turn clockwise seen from above: what pointed backward now points left.
        var left = At(-90 * Deg);
        Assert.Equal(90, Heading(left), 6);
        Assert.Equal(60, Elevation(left), 6);
        Assert.Equal(0.1, left.Exit.X, 6);
        Assert.Equal(0.3, left.Exit.Y, 6);
        Assert.Equal(0.5, left.Exit.Z, 9);
        Assert.Equal(back.Velocity.Length, left.Velocity.Length, 6);

        // A joint whose axis points down turns the other way for the same reading.
        var right = At(-90 * Deg, -180 / System.Math.PI);
        Assert.Equal(-90, Heading(right), 6);
        Assert.Equal(-0.3, right.Exit.Y, 6);
    }
}
