using ScreamSim.Core.Geometry;
using ScreamSim.Core.Import;
using ScreamSim.Core.Model;
using ScreamSim.Core.Sim;

namespace ScreamSim.Core.Tests;

public class MaterialTests(CadFixture cad) : IClassFixture<CadFixture>
{
    private static Part PartOf(string link, double cadKg = 0, double[]? rgba = null, string source = "cad") => new()
    {
        Link = link, MeshFile = link + ".gltf", Pose = Pose.Identity, Rgba = rgba ?? [0.2, 0.2, 0.2, 1],
        CadMassKg = cadKg, MassKg = cadKg, MassSource = source,
    };

    [Theory]
    [InlineData("left_polycarb_side_panel", "polycarbonate")]
    [InlineData("chassi_bottom_polly_plate", "polycarbonate")]
    [InlineData("60t_aluminum_spur_gear__20_dp", "aluminum")]
    [InlineData("25_76_1_2_hex_axle", "aluminum")]
    [InlineData("bottom__3d_print__1", "printed plastic")]
    [InlineData("56_links__25_chain", "steel")]
    [InlineData("kraken_x60_brushless_motor_2", "component")]
    [InlineData("2__flex_wheel__30a__1_2__wide", "rubber")]
    public void A_part_named_for_its_material_is_that_material(string link, string material)
    {
        var (found, source) = MaterialEstimator.Guess(PartOf(link), null);
        Assert.Equal(material, found.Name);
        Assert.Equal("name", source);
    }

    [Theory]
    [InlineData(2700, "aluminum")]
    [InlineData(2810, "aluminum")]      // 7075
    [InlineData(7850, "steel")]
    [InlineData(1410, "acetal")]
    [InlineData(950, "hdpe")]
    [InlineData(4430, "titanium")]
    public void Density_decides_when_the_designer_set_a_material(double density, string material)
    {
        const double volume = 2e-5;
        var (found, source) = MaterialEstimator.Guess(PartOf("part_32", density * volume), volume);
        Assert.Equal(material, found.Name);
        Assert.Equal("density", source);
    }

    [Fact]
    public void Plastics_of_one_density_are_told_apart_by_colour()
    {
        const double volume = 1e-4;
        Assert.Equal("polycarbonate", MaterialEstimator.Guess(PartOf("side_wall", 1200 * volume, [0.8, 0.9, 1, 0.4]), volume).Material.Name);
        Assert.Equal("printed plastic", MaterialEstimator.Guess(PartOf("spacer_block", 1240 * volume, [0.9, 0.3, 0.1, 1]), volume).Material.Name);
    }

    [Fact]
    public void With_no_material_set_colour_is_the_guide()
    {
        // No CAD mass: the mass estimator filled one in, so density says nothing.
        Assert.Equal(("polycarbonate", "colour"), Named(PartOf("hopper_wall", 0, [0.9, 0.9, 0.9, 0.3], "volume:aluminum")));
        Assert.Equal(("aluminum", "colour"), Named(PartOf("big_guy", 0, [0.65, 0.65, 0.65, 1], "volume:aluminum")));
        Assert.Equal(("printed plastic", "colour"), Named(PartOf("ball_guide", 0, [0.98, 0.71, 0.0, 1], "volume:aluminum")));
        // Black could be anodised aluminium or plastic: it stays the default.
        Assert.Equal(("aluminum", "default"), Named(PartOf("superholder", 0, [0.1, 0.1, 0.1, 1], "volume:aluminum")));

        static (string, string) Named(Part p) { var (m, s) = MaterialEstimator.Guess(p, 1e-4); return (m.Name, s); }
    }

    [Fact]
    public void A_part_with_no_cad_mass_is_weighed_as_what_it_looks_like()
    {
        // The see-through hopper walls weigh what polycarbonate of that shape weighs, not aluminium: under half as much.
        var parts = cad.Result.Model.Bodies.SelectMany(b => b.Parts).ToList();
        var wall = parts.First(p => p.Link == "right_hopper_wall");
        Assert.Equal("volume:polycarbonate", wall.MassSource);
        Assert.Equal(cad.Package.Stats(wall.MeshFile)!.VolumeM3 * 1200, wall.MassKg, 6);
    }

    [Fact]
    public void Mass_the_cad_does_not_show_sits_low_and_pulls_the_centre_of_mass_down()
    {
        // 55 kg of CAD centred 21 cm up, on a robot that really weighs 74 kg: the other 19 kg is bumpers and wiring, 10 cm up.
        var com = RobotModel.CentreOfMass(new Vec3(0.04, 0.01, 0.21), 55, 74);
        Assert.Equal((55 * 0.21 + 19 * RobotModel.UnmodelledMassHeightM) / 74, com.Z, 9);
        Assert.Equal(0.04 * 55 / 74, com.X, 9);
        Assert.InRange(com.Z, 0.17, 0.19);
        // A CAD model as heavy as the robot, or heavier, is taken as it is.
        Assert.Equal(new Vec3(0.04, 0.01, 0.21), RobotModel.CentreOfMass(new Vec3(0.04, 0.01, 0.21), 74, 74));
        Assert.Equal(new Vec3(0.04, 0.01, 0.21), RobotModel.CentreOfMass(new Vec3(0.04, 0.01, 0.21), 80, 74));
    }

    [Fact]
    public void A_shell_around_nothing_is_not_taken_for_foam()
    {
        // A hollow CAD model of a bought part: its mass over its mesh volume is no material's density.
        Assert.NotEqual("density", MaterialEstimator.Guess(PartOf("thing", 0.001), 1.0).Source);
    }

    [Fact]
    public void The_import_gives_every_part_a_material_and_the_frame_is_aluminium()
    {
        var model = cad.Result.Model;
        var parts = model.Bodies.SelectMany(b => b.Parts).ToList();
        Assert.All(parts, p => Assert.False(string.IsNullOrEmpty(p.Material)));
        Assert.All(parts, p => Assert.Contains(p.MaterialSource, new[] { "catalog", "name", "density", "colour", "default" }));
        // The chassis tubes have a material in the CAD, so density decides them.
        var tube = parts.First(p => p.Link == "back_chassis_tube");
        Assert.Equal(("aluminum", "density"), (tube.Material, tube.MaterialSource));
        // The see-through hopper walls are polycarbonate.
        Assert.Equal("polycarbonate", parts.First(p => p.Link == "right_hopper_wall").Material);
        // Materials survive the round trip through model.json.
        var back = RobotModel.FromJson(model.ToJson());
        Assert.Equal(parts.Select(p => p.Material), back.Bodies.SelectMany(b => b.Parts).Select(p => p.Material));
    }
}

public class ImpactTests
{
    /// <summary>A robot with one arm: half a kilo of plate at its tip, in the given material.</summary>
    private static RobotModel Arm(string material, double tipKg = 0.5)
    {
        Part Plate(string link, Vec3 at, double kg, string made) => new()
        {
            Link = link, MeshFile = link + ".gltf", Pose = new Pose(Mat3.Identity, at), Rgba = [0.5, 0.5, 0.5, 1],
            CadMassKg = kg, MassKg = kg, Com = at, Material = made, MaterialSource = "name",
        };
        var model = new RobotModel { Name = "arm" };
        model.Bodies.Add(new Body { Name = RobotModel.ChassisName, Parts = [Plate("frame", Vec3.Zero, 20, "aluminum")] });
        model.Bodies.Add(new Body
        {
            Name = "arm", Parent = RobotModel.ChassisName, JointType = BodyJointType.Revolute,
            Parts = [Plate("tip", new Vec3(1.0, 0, 0), tipKg, material), Plate("motor", Vec3.Zero, 0.5, "component"), Plate("root", Vec3.Zero, 1.0, "aluminum")],
        });
        return model;
    }

    [Fact]
    public void Resilience_follows_yield_squared_over_twice_the_modulus()
    {
        Assert.Equal(276e6 * 276e6 / (2 * 69e9), StructuralMaterial.Aluminum.ResilienceJm3, 3);
        Assert.Equal(0, StructuralMaterial.Component.ResilienceJm3);
        Assert.Equal(0, StructuralMaterial.Rubber.ResilienceJm3);
        // Printed plastic cracks: it is weaker than solid polycarbonate by a wide margin.
        Assert.True(StructuralMaterial.PrintedPlastic.ResilienceJm3 < StructuralMaterial.Polycarbonate.ResilienceJm3 / 3);
    }

    [Fact]
    public void Capacity_comes_from_the_parts_near_the_hit()
    {
        var model = new ImpactModel(Arm("aluminum"));
        var (tip, tipMaterial) = model.CapacityAt("arm", new Vec3(1.0, 0, 0));
        var (root, _) = model.CapacityAt("arm", Vec3.Zero);
        // Half a kilo of aluminium at the tip: 0.5 / 2700 m3 at 552 kJ/m3 is 102 J, of which one hit can use the load share.
        Assert.InRange(tip, ImpactModel.LoadShare * 102, ImpactModel.LoadShare * 102 * 1.1);
        Assert.Equal("aluminum", tipMaterial);
        // Twice the material at the root, and the motor there counts for nothing.
        Assert.InRange(root / tip, 1.8, 2.1);
        // More material nearby takes a harder hit. The same weight of printed plastic takes less than
        // aluminium, though it is more than twice the volume.
        Assert.True(new ImpactModel(Arm("aluminum", 1.0)).CapacityAt("arm", new Vec3(1.0, 0, 0)).Joules > tip * 1.8);
        var (printed, printedMaterial) = new ImpactModel(Arm("printed plastic")).CapacityAt("arm", new Vec3(1.0, 0, 0));
        Assert.InRange(printed / tip, 0.6, 0.75);
        Assert.Equal("printed plastic", printedMaterial);
        // A body the model does not know is as weak as anything gets, not a crash.
        Assert.Equal(ImpactModel.LeastJ, model.CapacityAt("nothing", Vec3.Zero).Joules);
    }

    [Fact]
    public void Stopping_a_spot_on_a_body_takes_its_energy_square_on_and_less_off_centre()
    {
        var inertia = new Vec3(5, 8, 10);
        // Square on the centre of mass: all of half m v squared.
        Assert.Equal(0.5 * 60 * 4, ImpactModel.StopEnergy(60, inertia, new Vec3(0.4, 0, 0), new Vec3(-1, 0, 0), 2), 9);
        // On a corner the body spins away instead: 1/m_eff = 1/m + (r x n)^2 / I, here 0.4 m off line about the 10 kg m2 axis.
        double corner = ImpactModel.StopEnergy(60, inertia, new Vec3(0.4, 0.4, 0), new Vec3(-1, 0, 0), 2);
        Assert.Equal(0.5 * 4 / (1.0 / 60 + 0.16 / 10), corner, 9);
        Assert.True(corner < 0.55 * 120);
        Assert.Equal(0, ImpactModel.StopEnergy(60, inertia, Vec3.Zero, new Vec3(-1, 0, 0), 0));
    }

    /// <summary>A 50 kg robot run arm-first into the trench at the given speed: the same hit seen over four steps as it stops.</summary>
    private static List<ImpactReport> Ram(ImpactTracker tracker, double speed, double from = 0)
    {
        var reports = new List<ImpactReport>();
        const int steps = 4;
        for (int i = 0; i < steps; i++)
        {
            double v = speed * (steps - i) / steps;
            tracker.Add("arm", "trench", new Vec3(1.0, 0, 0), 0.5 * 50 * v * v, v, from + i * 0.005);
            reports.AddRange(tracker.Step(from + i * 0.005));
        }
        reports.AddRange(tracker.Step(from + 1.0));
        return reports;
    }

    [Fact]
    public void A_hit_is_as_hard_as_its_hardest_moment_and_is_not_counted_twice()
    {
        var tracker = new ImpactTracker(new ImpactModel(Arm("aluminum")));
        var reports = Ram(tracker, 2.0);
        var last = reports[^1];
        Assert.True(last.Final);
        // Half of 50 kg at 2 m/s, once: not once for each step the stop took.
        Assert.Equal(100, last.EnergyJ, 6);
        Assert.Equal(2.0, last.SpeedMps, 6);
        Assert.Equal("trench", last.Against);
        Assert.Equal(2, last.Level);
        Assert.Equal(1, tracker.Damaging);
        Assert.Same(last, tracker.Worst);
        // The driver is told as soon as it turns bad, not only when it is over.
        Assert.Contains(reports, r => !r.Final && r.Level == 2);
    }

    [Fact]
    public void A_gentle_touch_and_a_steady_push_say_nothing()
    {
        var tracker = new ImpactTracker(new ImpactModel(Arm("aluminum")));
        Assert.Empty(Ram(tracker, 0.2));          // 1 J against about 8
        // Wedged against the wall: the physics jitters at a few centimetres a second, which is not hitting it.
        for (int i = 0; i < 200; i++) { tracker.Add("arm", "wall", new Vec3(1.0, 0, 0), 500, 0.05, 2 + i * 0.005); Assert.Empty(tracker.Step(2 + i * 0.005)); }
        Assert.Equal(0, tracker.Damaging + tracker.Hard);
        Assert.Null(tracker.Worst);
    }

    [Fact]
    public void A_hard_hit_short_of_the_limit_is_a_warning_and_two_hits_are_counted_apart()
    {
        var tracker = new ImpactTracker(new ImpactModel(Arm("aluminum")));
        double capacity = new ImpactModel(Arm("aluminum")).CapacityAt("arm", new Vec3(1.0, 0, 0)).Joules;
        double speed = Math.Sqrt(2 * 0.7 * capacity / 50);       // 70 % of the limit
        var first = Ram(tracker, speed);
        Assert.Equal(1, first[^1].Level);
        Assert.Equal(0.7, first[^1].Severity, 6);
        var second = Ram(tracker, speed, 5);
        Assert.Equal(1, second[^1].Level);
        Assert.Equal((2, 0), (tracker.Hard, tracker.Damaging));
        tracker.Reset();
        Assert.Equal((0, 0), (tracker.Hard, tracker.Damaging));
    }
}