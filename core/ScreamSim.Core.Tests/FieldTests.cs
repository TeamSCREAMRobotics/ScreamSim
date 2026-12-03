using ScreamSim.Core.Game;
using ScreamSim.Core.Vision;

namespace ScreamSim.Core.Tests;

public class FieldTests
{
    private static readonly AprilTagField Tags = AprilTagField.FromJson(
        File.ReadAllText(Path.Combine(TestData.RepoRoot, "fields", "2026-rebuilt", "apriltags.json")));
    private static readonly FieldDefinition Field = Rebuilt2026.Build(Tags);

    private static FieldBox Box(string name) => Field.Boxes.Single(b => b.Name == name);

    [Fact]
    public void Hubs_sit_where_their_tags_are()
    {
        var hub = Box("blue hub");
        Assert.Equal(4.0345, hub.CenterM[1], 3);                         // on the field's long centre line
        Assert.Equal(1.1938, hub.SizeM[0], 4);
        // Tags 25 and 26 are on the near face, 19 and 20 on the far face, 18 and 21 on the sides.
        Assert.Equal(Tags.Tags.Single(t => t.Id == 26).Position.X, hub.CenterM[0] - hub.SizeM[0] / 2, 3);
        Assert.Equal(Tags.Tags.Single(t => t.Id == 20).Position.X, hub.CenterM[0] + hub.SizeM[0] / 2, 1);
        Assert.Equal(Tags.Tags.Single(t => t.Id == 21).Position.Y, hub.CenterM[1] + hub.SizeM[1] / 2, 1);

        var red = Box("red hub");
        Assert.Equal(Field.LengthM - hub.CenterM[0], red.CenterM[0], 6);
        Assert.Equal(Tags.Tags.Single(t => t.Id == 10).Position.X, red.CenterM[0] + red.SizeM[0] / 2, 1);
    }

    [Fact]
    public void Bumps_fill_the_gap_between_hub_and_trench()
    {
        var hub = Box("blue hub");
        var left = Field.Bumps.Single(b => b.Name == "blue left bump");
        Assert.Equal(hub.CenterM[1] + hub.SizeM[1] / 2, left.CenterM[1] - left.SizeM[1] / 2, 6);   // starts at the hub
        Assert.InRange(left.SizeM[1], 1.84, 1.86);                        // the published 73 in, to within the 255 in datum
        Assert.Equal(6.513 * 0.0254, left.HeightAt(left.CenterM[0], left.CenterM[1]), 6);          // peak along the ridge
        Assert.Equal(0, left.HeightAt(left.CenterM[0] + left.SizeM[0] / 2 + 0.01, left.CenterM[1]), 6);
        Assert.InRange(Field.SurfaceHeight(left.CenterM[0] + left.SizeM[0] / 4, left.CenterM[1]), 0.08, 0.085);

        var support = Box("blue left trench support");
        Assert.Equal(left.CenterM[1] + left.SizeM[1] / 2, support.CenterM[1] - support.SizeM[1] / 2, 6);
        Assert.Equal(12 * 0.0254, support.SizeM[1], 1);
    }

    [Fact]
    public void Trench_opening_reaches_the_side_wall_and_clears_a_short_robot()
    {
        var over = Box("blue left trench overhead");
        Assert.Equal(Field.WidthM, over.CenterM[1] + over.SizeM[1] / 2, 6);
        Assert.Equal(50.34 * 0.0254, over.SizeM[1], 4);
        Assert.Equal(22.25 * 0.0254, over.HeightM[0], 4);       // a robot under 22.25 in drives beneath it
        var right = Box("blue right trench overhead");
        Assert.Equal(0, right.CenterM[1] - right.SizeM[1] / 2, 6);
        // Trench tags 17 and 22 are on the trench structures.
        Assert.InRange(Tags.Tags.Single(t => t.Id == 22).Position.X, over.CenterM[0] - over.SizeM[0] / 2 - 0.05, over.CenterM[0] + over.SizeM[0] / 2 + 0.05);
    }

    [Fact]
    public void Bump_ramps_slope_up_to_the_ridge_at_fifteen_degrees()
    {
        var left = Field.Bumps.Single(b => b.Name == "blue left bump");
        double q = left.SizeM[0] / 4;
        var near = Field.SurfaceGradient(left.CenterM[0] - q, left.CenterM[1]);
        var far = Field.SurfaceGradient(left.CenterM[0] + q, left.CenterM[1]);
        Assert.InRange(System.Math.Atan(near.X) * 180 / System.Math.PI, 15, 17.5);    // 6.513 in over 22.2 in
        Assert.Equal(-near.X, far.X, 9);
        Assert.Equal(0, near.Y);
        Assert.Equal(0, Field.SurfaceGradient(2, 4).X);
    }

    [Fact]
    public void Hub_and_trench_are_shaped_not_blocks()
    {
        // The collision volumes are hidden; what is seen is the funnel, the wedge and a slim arm.
        Assert.False(Box("blue hub").Visible);
        Assert.False(Box("blue left trench support").Visible);
        var funnel = Field.Panels.Where(p => p.Name == "blue hub funnel").ToList();
        Assert.Equal(6, funnel.Count);
        Assert.Equal(72 * 0.0254, funnel.Max(p => p.PointsM.Max(c => c[2])), 6);
        // 41.7 in across the flats, which face the bumps.
        Assert.Equal(41.7 * 0.0254, funnel.Max(p => p.PointsM.Max(c => c[1])) - funnel.Min(p => p.PointsM.Min(c => c[1])), 4);
        var arm = Box("blue left trench overhead");
        Assert.InRange(arm.SizeM[0], 0.05, 0.10);
        Assert.Equal(40.25 * 0.0254, Field.Panels.Where(p => p.Name.StartsWith("blue left trench support")).Max(p => p.PointsM.Max(c => c[2])), 6);
        Assert.Equal(Field.Panels.Count(p => p.Name.StartsWith("blue ")), Field.Panels.Count(p => p.Name.StartsWith("red ")));
    }

    [Fact]
    public void Field_is_symmetric_through_its_centre()
    {
        Assert.Equal(Field.Boxes.Count(b => b.Name.StartsWith("blue ")), Field.Boxes.Count(b => b.Name.StartsWith("red ")));
        foreach (var b in Field.Boxes.Where(b => b.Name.StartsWith("blue ")))
        {
            var r = Field.Boxes.First(x => x.Name == "red " + b.Name[5..] &&
                System.Math.Abs(x.CenterM[0] - (Field.LengthM - b.CenterM[0])) < 1e-9 && System.Math.Abs(x.CenterM[1] - (Field.WidthM - b.CenterM[1])) < 1e-9);
            Assert.Equal(b.SizeM, r.SizeM);
            Assert.Equal(b.YawDeg + 180, r.YawDeg, 6);
        }
        // The red tower is centred on tag 15, as the blue one is on tag 31.
        Assert.Equal(Tags.Tags.Single(t => t.Id == 15).Position.Y, Field.Boxes.Where(b => b.Name == "red tower upright").Average(b => b.CenterM[1]), 2);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(-28.9)]
    [InlineData(60)]
    [InlineData(135)]
    [InlineData(-170)]
    public void Robot_rests_with_every_wheel_on_the_ramp_at_any_heading(double headingDeg)
    {
        // All four wheels on the near face of the blue left bump, which is a single plane.
        var bump = Field.Bumps.Single(b => b.Name == "blue left bump");
        double x = bump.CenterM[0] - bump.SizeM[0] / 4, y = bump.CenterM[1], heading = headingDeg * System.Math.PI / 180;
        var wheels = new[] { new Geometry.Vec2(0.12, 0.12), new Geometry.Vec2(0.12, -0.12), new Geometry.Vec2(-0.12, 0.12), new Geometry.Vec2(-0.12, -0.12) };
        var (lift, pitch, roll) = Field.RestingPose(x, y, heading, wheels);

        Assert.Equal(Field.SurfaceHeight(x, y), lift, 6);
        foreach (var w in wheels)
        {
            var p = w.Rotate(heading);
            double onPlane = lift + w.X * System.Math.Tan(pitch) + w.Y * System.Math.Tan(roll);
            Assert.Equal(Field.SurfaceHeight(x + p.X, y + p.Y), onPlane, 6);
        }
        // Facing up the ramp the nose is up and the robot is level side to side; side-on it is the reverse.
        if (headingDeg == 0) { Assert.True(pitch > 0.1); Assert.Equal(0, roll, 6); }
        if (headingDeg == -28.9) { Assert.True(pitch > 0); Assert.True(roll > 0); }   // uphill is ahead and to the left
    }

    [Fact]
    public void Robot_is_level_on_flat_carpet()
    {
        var wheels = new[] { new Geometry.Vec2(0.27, 0.27), new Geometry.Vec2(0.27, -0.27), new Geometry.Vec2(-0.27, 0.27), new Geometry.Vec2(-0.27, -0.27) };
        Assert.Equal((0.0, 0.0, 0.0), Field.RestingPose(8.0, 4.0, 1.0, wheels));
    }

    [Fact]
    public void Field_json_round_trips()
    {
        var back = FieldDefinition.FromJson(Field.ToJson());
        Assert.Equal(Field.Boxes.Count, back.Boxes.Count);
        Assert.Equal(Field.Bumps.Count, back.Bumps.Count);
        Assert.Equal(Box("red hub").CenterM, back.Boxes.Single(b => b.Name == "red hub").CenterM);

        // The committed field.json is what the generator produces.
        string committed = Path.Combine(TestData.RepoRoot, "fields", "2026-rebuilt", "field.json");
        Assert.True(File.Exists(committed), "run: screamsim field-2026 fields/2026-rebuilt/apriltags.json fields/2026-rebuilt/field.json");
        Assert.Equal(Field.Boxes.Count, FieldDefinition.FromJson(File.ReadAllText(committed)).Boxes.Count);
    }
}
