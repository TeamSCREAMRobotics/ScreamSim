using ScreamSim.Core.Import;
using ScreamSim.Core.Model;
using Xunit.Abstractions;

namespace ScreamSim.Core.Tests;

/// <summary>Importer tests against the real 4766 Onshape export.</summary>
public class ImportTests(CadFixture cad, ITestOutputHelper output) : IClassFixture<CadFixture>
{
    private static readonly string[] RealJoints = ["revolute_1_7", "revolute_1_8", "revolute_1_9", "slider_1", "slider_1_1"];

    [Fact]
    public void Parser_reads_every_link_and_joint()
    {
        var urdf = cad.Package.Urdf;
        Assert.Equal(1253, urdf.Links.Count);
        Assert.Equal(1252, urdf.Joints.Count);
        Assert.Equal("root", urdf.Root);
        Assert.Equal(293, cad.Package.MeshFiles.Count);
    }

    [Fact]
    public void Classifier_finds_exactly_the_real_mechanism_joints()
    {
        var classes = JointClassifier.Classify(cad.Package.Urdf);
        var candidates = classes.Where(kv => kv.Value == JointClass.MechanismCandidate).Select(kv => kv.Key).Order();
        Assert.Equal(RealJoints, candidates);

        // 117 movable joints in the export; everything that is not a candidate is an artifact or a spinner.
        int movable = cad.Package.Urdf.Joints.Count(j => j.Type != UrdfJointType.Fixed);
        Assert.Equal(117, movable);
        Assert.True(classes.Values.Count(c => c == JointClass.CompoundMate) > 40);
        Assert.True(classes.Values.Count(c => c == JointClass.LoopClosureStub) > 100);
    }

    [Fact]
    public void Planar_mate_holding_the_battery_is_locked()
    {
        var classes = JointClassifier.Classify(cad.Package.Urdf);
        var battery = cad.Package.Urdf.ParentJoint["robot_battery"];
        Assert.Equal(JointClass.CompoundMate, classes[battery.Name]);
    }

    [Fact]
    public void Candidates_report_limits_and_flag_the_empty_twin()
    {
        var list = ImportAudit.ListCandidates(cad.Package.Urdf).ToDictionary(c => c.Joint);
        Assert.Equal(-1.72788, list["revolute_1_7"].Lower, 4);
        Assert.Equal(0, list["revolute_1_7"].Upper, 4);
        Assert.Equal(-0.2159, list["slider_1_1"].Lower, 4);
        Assert.True(list["slider_1"].Empty);
        Assert.False(list["slider_1_1"].Empty);
        Assert.False(list["revolute_1_9"].Empty);
        Assert.All(list.Values, c => Assert.True(c.DefaultName));
    }

    [Fact]
    public void Wheels_rollers_and_module_steering_are_not_offered_as_turrets()
    {
        // The export has dozens of joints with no stops. None of them is a turret, and none may show up as one.
        var list = ImportAudit.ListCandidates(cad.Package.Urdf);
        Assert.Equal(RealJoints, list.Select(c => c.Joint).Order());
        Assert.DoesNotContain(list, c => c.Unlimited);
    }

    [Fact]
    public void Reducer_collapses_the_export_to_five_bodies()
    {
        var model = cad.Result.Model;
        Assert.Equal(["chassis", "intakePivot", "climber", "hookLeft", "hookRight"], model.Bodies.Select(b => b.Name).Order(StringComparer.Ordinal).OrderBy(n => Array.IndexOf(["chassis", "intakePivot", "climber", "hookLeft", "hookRight"], n)));
        Assert.Equal("climber", model.GetBody("hookLeft").Parent);
        Assert.Equal("chassis", model.GetBody("intakePivot").Parent);
        Assert.Equal(BodyJointType.Prismatic, model.GetBody("climber").JointType);
        Assert.Equal(BodyJointType.Revolute, model.GetBody("intakePivot").JointType);

        // Every part with geometry lands on exactly one body.
        var excluded = cad.Config.Import.ExcludeLinks.Select(p => new System.Text.RegularExpressions.Regex(p)).ToList();
        int visuals = cad.Package.Urdf.Links.Values
            .Where(l => !l.Name.Contains("_loop_closure") && !excluded.Any(r => r.IsMatch(l.Name)))
            .Sum(l => l.Visuals.Count);
        Assert.Equal(visuals, model.Bodies.Sum(b => b.Parts.Count));
        Assert.True(model.Chassis.Parts.Count > 800);
    }

    [Fact]
    public void Without_reassignment_the_right_intake_side_is_left_on_the_chassis_and_suggested()
    {
        var options = new ReduceOptions { Mechanisms = { ["revolute_1_7"] = "intakePivot" } };
        var model = ModelReducer.Reduce(cad.Package.Urdf, options);
        Assert.Equal(41, model.GetBody("intakePivot").Parts.Count);
        Assert.Contains(model.Chassis.Parts, p => p.Link == "right_intake_arm");

        var suggestions = ModelReducer.SuggestReassignments(cad.Package.Urdf, model);
        Assert.Contains(new Reassignment("right_intake_shoulder", "intakePivot"), suggestions);
        Assert.DoesNotContain(suggestions, s => s.Link == "right_intake_arm"); // covered by the shoulder
    }

    [Fact]
    public void Reassignment_moves_the_right_intake_side_with_the_left()
    {
        var model = cad.Result.Model;
        var intake = model.GetBody("intakePivot");
        Assert.Contains(intake.Parts, p => p.Link == "right_intake_arm");
        Assert.Contains(intake.Parts, p => p.Link == "right_intake_hopper_wall");
        Assert.DoesNotContain(model.Chassis.Parts, p => p.Link.StartsWith("right_intake_arm"));
        Assert.True(intake.Parts.Count > 41);
        Assert.Empty(cad.Result.Audit.SuggestedReassignments);
    }

    [Fact]
    public void Stray_part_far_from_the_robot_is_flagged_then_excluded()
    {
        // The export's root link is a bearing floating 1.1 m behind the robot.
        var config = TestData.LoadConfig();
        config.Import.ExcludeLinks.Clear();
        var withStray = ImportPipeline.Run(cad.Package, config);
        Assert.Contains(withStray.Audit.Warnings, w => w.Contains("'root'") && w.Contains("excludeLinks"));
        Assert.Single(withStray.Audit.Warnings, w => w.Contains("excludeLinks"));

        Assert.DoesNotContain(cad.Result.Audit.Warnings, w => w.Contains("excludeLinks"));
        Assert.DoesNotContain(cad.Result.Model.Chassis.Parts, p => p.Link == "root");
    }

    [Fact]
    public void Mesh_volume_times_aluminium_density_matches_cad_mass()
    {
        var stats = cad.Package.Stats("First_Stage_Tube.gltf")!;
        Assert.Equal(69.6, stats.VolumeM3 * 1e6, 0); // cm^3
        double cadMass = cad.Package.Urdf.Links["first_stage_tube"].Mass;
        Assert.Equal(0.1893, cadMass, 3);
        Assert.InRange(stats.VolumeM3 * Material.Aluminum.DensityKgM3, cadMass * 0.97, cadMass * 1.03);
    }

    [Fact]
    public void Mass_estimate_is_far_closer_to_the_real_robot_than_cad()
    {
        var audit = cad.Result.Audit;
        Assert.InRange(audit.CadMassKg, 14, 15.5);
        // The real robot is 68 kg. Wiring, fasteners, bumper fabric and two motors are not in the CAD.
        Assert.InRange(audit.EstimatedMassKg, 45, 72);
        Assert.Contains(audit.Warnings, w => w.Contains("Materials are probably not assigned"));

        var motor = cad.Result.Model.Bodies.SelectMany(b => b.Parts).First(p => p.Link.StartsWith("kraken_x60_brushless_motor"));
        Assert.Equal("catalog", motor.MassSource);
        Assert.Equal(0.544, motor.MassKg, 3);
    }

    [Fact]
    public void Moving_mass_estimates_are_in_the_range_worked_out_by_hand()
    {
        var model = cad.Result.Model;
        Assert.InRange(model.GetBody("intakePivot").MassKg, 3.0, 4.8);
        Assert.InRange(model.GetBody("climber").MassKg + model.GetBody("hookLeft").MassKg + model.GetBody("hookRight").MassKg, 1.0, 1.7);
    }

    [Fact]
    public void Mate_connectors_come_through_as_frames()
    {
        var model = cad.Result.Model;
        Assert.NotNull(model.FindFrame("mate_connector_1"));
        Assert.Equal(FrameKind.Connector, model.FindFrame("wheel_contact_point")!.Kind);
        Assert.Equal("intakePivot", model.FindFrame("mate_connector_1")!.Body);
        Assert.DoesNotContain(model.Frames, f => f.Name.Contains("_loop_closure"));
        Assert.DoesNotContain(model.Frames, f => f.Name.StartsWith("cylindrical_") || f.Name.StartsWith("planar_"));
    }

    [Fact]
    public void Joint_axes_are_sensible_in_the_chassis_frame()
    {
        var model = cad.Result.Model;
        var pivot = model.GetBody("intakePivot");
        var axis = model.ZeroPoseInChassis("intakePivot").Rotate(pivot.Axis);
        Assert.Equal(0, axis.Z, 3); // intake pivots about a horizontal axis

        var climber = model.GetBody("climber");
        var up = model.ZeroPoseInChassis("climber").Rotate(climber.Axis);
        Assert.Equal(1, System.Math.Abs(up.Z), 3); // climber slides vertically
    }

    [Fact]
    public void Model_json_round_trips()
    {
        var model = cad.Result.Model;
        var back = RobotModel.FromJson(model.ToJson());
        Assert.Equal(model.Bodies.Count, back.Bodies.Count);
        Assert.Equal(model.Frames.Count, back.Frames.Count);
        var a = model.GetBody("intakePivot");
        var b = back.GetBody("intakePivot");
        Assert.Equal(a.Parts.Count, b.Parts.Count);
        Assert.Equal(a.Origin.T.X, b.Origin.T.X, 9);
        Assert.Equal(a.MassKg, b.MassKg, 9);
        Assert.Equal(a.Lower, b.Lower, 9);
    }

    [Fact]
    public void Audit_prints()
    {
        var text = cad.Result.Audit.ToString();
        output.WriteLine(text);
        Assert.Contains("intakePivot", text);
        Assert.True(cad.Result.Audit.Triangles > 3_500_000);
    }
}
