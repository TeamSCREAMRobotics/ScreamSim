using ScreamSim.Core.Model;

namespace ScreamSim.Core.Tests;

/// <summary>The settings screen changes values in robot.json one at a time and must leave the rest of the file alone.</summary>
public class JsonTextTests
{
    private const string File = """
        {
          // the robot
          "name": "TARS",
          "chassis": { "massKg": 74.088, "startPose": [2, 4, 0] },
          "shooters": [
            { "efficiency": 0.62, "hood": "hood" },
            { "efficiency": 0.5 },
          ],
          "vision": {},
          "sensors": [
            { "name": "beam", "centerM": [0.2, 0, 0.26] }
          ]
        }
        """;

    [Fact]
    public void A_number_is_replaced_and_nothing_else_moves()
    {
        string after = JsonText.Set(File, "chassis.massKg", JsonText.Number(61.5));
        Assert.Equal(File.Replace("74.088", "61.5"), after);
        Assert.Equal(61.5, RobotConfig.FromJson(after).Chassis.MassKg);
    }

    [Fact]
    public void A_place_in_a_list_is_found_by_its_number()
    {
        string after = JsonText.Set(File, "shooters[1].efficiency", "0.47");
        Assert.Equal(File.Replace("\"efficiency\": 0.5 ", "\"efficiency\": 0.47 "), after);
        Assert.Equal(File.Replace("[0.2, 0, 0.26]", "[0.2, 0, 0.3]"), JsonText.Set(File, "sensors[0].centerM[2]", "0.3"));
    }

    [Fact]
    public void A_whole_list_can_be_replaced()
    {
        string after = JsonText.Set(File, "chassis.startPose", JsonText.Array([3.5, 1, -90]));
        Assert.Equal(File.Replace("[2, 4, 0]", "[3.5, 1, -90]"), after);
    }

    [Fact]
    public void A_setting_the_file_leaves_out_is_added_to_its_object()
    {
        // Laid out as the object's first member is: on one line here, on its own line in the shooter.
        string mass = JsonText.Set(File, "chassis.yawInertiaKgM2", "11");
        Assert.Contains("\"chassis\": { \"yawInertiaKgM2\": 11, \"massKg\": 74.088,", mass);
        Assert.Equal(11, RobotConfig.FromJson(mass).Chassis.YawInertiaKgM2);

        string spin = JsonText.Set(File, "shooters[0].spinRatio", "1.3");
        Assert.Contains("{ \"spinRatio\": 1.3, \"efficiency\": 0.62, \"hood\": \"hood\" }", spin);

        string empty = JsonText.Set(File, "vision.poseEstimate", "false");
        Assert.Contains("\"vision\": { \"poseEstimate\": false },", empty);
        Assert.False(RobotConfig.FromJson(empty).Vision.PoseEstimate);

        // At the top of the file the new line goes under the comment's line, not into it.
        string top = JsonText.Set(File, "canBus", "\"canivore\"");
        Assert.Equal("canivore", RobotConfig.FromJson(top).CanBus);
        Assert.Contains("// the robot", top);
    }

    [Fact]
    public void Changes_stack_and_the_file_still_loads()
    {
        string text = File;
        foreach (var (path, value) in new[] { ("chassis.massKg", "60"), ("shooters[0].efficiency", "0.7"), ("shooters[0].launchAngleDeg", "65"), ("chassis.massKg", "62") })
            text = JsonText.Set(text, path, value);
        var config = RobotConfig.FromJson(text);
        Assert.Equal((62, 0.7, 65), (config.Chassis.MassKg, config.Shooters[0].Efficiency, config.Shooters[0].LaunchAngleDeg));
        Assert.Equal("hood", config.Shooters[0].Hood);
        Assert.Contains("// the robot", text);
    }

    [Theory]
    [InlineData("nothing.massKg")]            // no such object to add to
    [InlineData("shooters[5].efficiency")]    // no such place
    [InlineData("name.first")]                // not an object
    [InlineData("chassis[0]")]                // not a list
    public void What_cannot_be_found_is_an_error_not_a_guess(string path) =>
        Assert.Throws<FormatException>(() => JsonText.Set(File, path, "1"));

    [Fact]
    public void The_real_files_survive_a_round_trip_through_every_kind_of_change()
    {
        foreach (string robot in new[] { "4766-2026", "4522-2026" })
        {
            string text = System.IO.File.ReadAllText(Path.Combine(TestData.RepoRoot, "robots", robot, "robot.json"));
            var before = RobotConfig.FromJson(text);
            string after = JsonText.Set(JsonText.Set(JsonText.Set(text, "chassis.massKg", "55.5"), "drivetrain.kineticFraction", "0.9"), "cameras[0].poseM", "[0.1, 0.2, 0.3]");
            var config = RobotConfig.FromJson(after);
            Assert.Equal((55.5, 0.9), (config.Chassis.MassKg, config.Drivetrain.KineticFraction));
            Assert.Equal([0.1, 0.2, 0.3], config.Cameras[0].PoseM);
            Assert.Equal(before.Mechanisms.Count, config.Mechanisms.Count);
            // Only those values changed: the file is the same length give or take a line.
            Assert.InRange(System.Math.Abs(after.Length - text.Length), 0, 120);
        }
    }
}
