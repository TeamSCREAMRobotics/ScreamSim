using ScreamSim.Core.Geometry;
using ScreamSim.Core.Vision;

namespace ScreamSim.Core.Tests;

public class VisionTests
{
    private static readonly AprilTagField Field = AprilTagField.FromJson(
        File.ReadAllText(Path.Combine(TestData.RepoRoot, "fields", "2026-rebuilt", "apriltags.json")));

    private static CameraMount Forward(double pitch = 0) =>
        new() { Name = "test", Position = new Vec3(0.1, 0, 0.5), YawDeg = 0, PitchDeg = pitch };

    [Fact]
    public void Layout_loads_the_2026_field()
    {
        Assert.Equal(32, Field.Tags.Count);
        Assert.Equal(16.541, Field.Length, 3);
        // Tag 31 is on the blue alliance wall and faces down the field; tag 15 is on the red wall and faces back.
        Assert.Equal(1, Field.Tags.Single(t => t.Id == 31).Normal.X, 6);
        Assert.Equal(-1, Field.Tags.Single(t => t.Id == 15).Normal.X, 6);
    }

    [Fact]
    public void Camera_sees_tags_in_front_and_not_behind()
    {
        var cam = new LimelightEmulator(Forward(), Field);
        // 2 m in front of the blue wall tags 31 and 32, first facing them, then facing away.
        var toward = cam.Capture(new Vec2(2.0, 3.96), System.Math.PI, 20);
        Assert.Contains(toward.Tags, t => t.Id == 31);
        Assert.Contains(toward.Tags, t => t.Id == 32);
        var away = cam.Capture(new Vec2(2.0, 3.96), 0, 20);
        Assert.DoesNotContain(away.Tags, t => t.Id is 31 or 32);
    }

    [Fact]
    public void Targeting_angles_have_limelight_signs()
    {
        var cam = new LimelightEmulator(Forward(), Field);
        // Facing the blue wall (-x). Tag 32 is at y = 4.18, tag 31 at y = 3.75; from y = 3.96 looking
        // toward -x, +y is on the right, so tag 32 is right (positive tx) and tag 31 left.
        var f = cam.Capture(new Vec2(2.0, 3.96), System.Math.PI, 20);
        Assert.True(f.Tags.Single(t => t.Id == 32).TxDeg > 0);
        Assert.True(f.Tags.Single(t => t.Id == 31).TxDeg < 0);
        // Tags at 0.55 m are just above a lens at 0.5 m.
        Assert.InRange(f.Tags.Single(t => t.Id == 31).TyDeg, 0, 5);
        Assert.InRange(f.Primary!.AreaPercent, 0.05, 2);
        Assert.Equal(1.9, f.Tags.Single(t => t.Id == 31).DistToCamera, 1);
    }

    [Fact]
    public void Pose_arrays_follow_the_limelight_helpers_layout()
    {
        var cam = new LimelightEmulator(Forward(), Field);
        var f = cam.Capture(new Vec2(2.0, 3.96), System.Math.PI, 25);
        int n = f.Tags.Count;
        Assert.True(n >= 2);
        Assert.Equal(11 + 7 * n, f.BotposeBlue.Length);
        Assert.Equal(11 + 7 * n, f.BotposeOrbBlue.Length);
        Assert.Equal(25, f.BotposeBlue[6]);
        Assert.Equal(n, f.BotposeBlue[7]);
        Assert.Equal(f.Tags[0].Id, f.BotposeBlue[11]);
        Assert.Equal(f.Tags[0].Ambiguity, f.BotposeBlue[17]);
        // MegaTag2 heading is the gyro's, exactly; position is within a few centimetres at this range.
        Assert.Equal(180, System.Math.Abs(f.BotposeOrbBlue[5]), 6);
        Assert.InRange(f.BotposeOrbBlue[0], 1.9, 2.1);
        Assert.InRange(f.BotposeOrbBlue[1], 3.86, 4.06);
    }

    [Fact]
    public void Noise_grows_with_distance()
    {
        double Spread(double x)
        {
            var cam = new LimelightEmulator(Forward(), Field);
            var xs = Enumerable.Range(0, 400).Select(_ => cam.Capture(new Vec2(x, 3.96), System.Math.PI, 20).BotposeBlue[0] - x).ToList();
            return System.Math.Sqrt(xs.Average(e => e * e));
        }
        double near = Spread(1.5), far = Spread(5.0);
        Assert.InRange(near, 0.002, 0.05);
        Assert.True(far > 4 * near, $"near {near:F4} far {far:F4}");
    }

    [Fact]
    public void No_tags_gives_an_empty_estimate()
    {
        var cam = new LimelightEmulator(Forward(), Field);
        var f = cam.Capture(new Vec2(8.27, 4.0), System.Math.PI / 2, 20);   // mid-field, looking at a side wall
        Assert.False(f.HasTarget);
        Assert.Equal(11, f.BotposeBlue.Length);
        Assert.Equal(0, f.BotposeBlue[7]);
        Assert.Null(f.Primary);
    }
}
