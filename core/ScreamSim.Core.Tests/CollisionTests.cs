using ScreamSim.Core.Game;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Import;
using ScreamSim.Core.Model;
using ScreamSim.Core.Vision;

namespace ScreamSim.Core.Tests;

/// <summary>The robot's solid outline: bumpers with their cutouts, and the boxes that stand for its arms and hooks.</summary>
public class CollisionTests
{
    private const double In = 0.0254;
    private static readonly RobotConfig Config = TestData.LoadConfig();
    private static readonly RobotModel Model = RobotModel.FromJson(
        File.ReadAllText(Path.Combine(TestData.RepoRoot, "robots", "4766-2026", "model.json")));
    private static readonly FieldDefinition Field = Rebuilt2026.Build(AprilTagField.FromJson(
        File.ReadAllText(Path.Combine(TestData.RepoRoot, "fields", "2026-rebuilt", "apriltags.json"))));

    private static bool Covers(Rect r, double x, double y) =>
        Math.Abs(x - r.X) <= r.SizeX / 2 && Math.Abs(y - r.Y) <= r.SizeY / 2;

    /// <summary>Corners of a collider box in the robot frame at the given joint positions.</summary>
    private static IEnumerable<Vec3> Corners(ColliderConfig c, Dictionary<string, double> joints)
    {
        var pose = c.PoseAtZero();
        if (c.Body.Length > 0) pose = Model.PoseInChassis(c.Body, joints) * Model.ZeroPoseInChassis(c.Body).Inverse() * pose;
        foreach (double sx in new[] { -0.5, 0.5 })
            foreach (double sy in new[] { -0.5, 0.5 })
                foreach (double sz in new[] { -0.5, 0.5 })
                    yield return pose.Apply(new Vec3(sx * c.SizeM[0], sy * c.SizeM[1], sz * c.SizeM[2]));
    }

    /// <summary>Everything solid: what the importer found in the CAD and what robot.json adds.</summary>
    private static IEnumerable<ColliderConfig> All => Model.Colliders.Concat(Config.Colliders);

    private static (Vec3 Min, Vec3 Max) Bounds(ColliderConfig c, Dictionary<string, double> joints)
    {
        var corners = Corners(c, joints).ToList();
        return (new Vec3(corners.Min(p => p.X), corners.Min(p => p.Y), corners.Min(p => p.Z)), new Vec3(corners.Max(p => p.X), corners.Max(p => p.Y), corners.Max(p => p.Z)));
    }

    /// <summary>The twelve triangles of a box, for feeding shapes to the builder.</summary>
    private static void Box(Action<Vec3, Vec3, Vec3> emit, Vec3 min, Vec3 max)
    {
        Vec3 P(int k) => new((k & 1) == 0 ? min.X : max.X, (k & 2) == 0 ? min.Y : max.Y, (k & 4) == 0 ? min.Z : max.Z);
        foreach (var (a, b, c, d) in new[] { (0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3) })
        {
            emit(P(a), P(b), P(c));
            emit(P(a), P(c), P(d));
        }
    }

    private static bool Inside(Aabb b, double x, double y, double z) => b.Contains(new Vec3(x, y, z));

    private static Dictionary<string, double> Joints(double climber, double intake)
    {
        var joints = new Dictionary<string, double> { ["climber"] = climber, ["intakePivot"] = intake };
        foreach (var p in Config.PassivesWith(Model)) joints[p.Name] = p.PositionAt(climber);
        return joints;
    }

    [Fact]
    public void A_block_comes_back_as_one_box_with_its_real_faces()
    {
        Vec3 min = new(-0.1234, 0.0517, 0.2001), max = new(0.2771, 0.3456, 0.4999);
        var only = Assert.Single(CollisionBuilder.Boxes(emit => Box(emit, min, max), new ShellOptions()));
        foreach (var (got, want) in new[] { (only.Min, min), (only.Max, max) })
        {
            Assert.Equal(want.X, got.X, 5);
            Assert.Equal(want.Y, got.Y, 5);
            Assert.Equal(want.Z, got.Z, 5);
        }
    }

    [Fact]
    public void A_hook_cut_from_plate_keeps_its_throat()
    {
        // A 6 mm plate standing in the x-z plane, shaped like a C lying open to the rear.
        void Hook(Action<Vec3, Vec3, Vec3> emit)
        {
            Box(emit, new Vec3(0, 0, 0), new Vec3(0.02, 0.006, 0.10));        // spine
            Box(emit, new Vec3(-0.06, 0, 0.08), new Vec3(0, 0.006, 0.10));    // top
            Box(emit, new Vec3(-0.06, 0, 0), new Vec3(0, 0.006, 0.02));       // bottom
        }
        var boxes = CollisionBuilder.Boxes(Hook, new ShellOptions());
        Assert.InRange(boxes.Count, 2, 4);
        Assert.Contains(boxes, b => Inside(b, 0.01, 0.003, 0.05));               // spine
        Assert.Contains(boxes, b => Inside(b, -0.05, 0.003, 0.09));              // top
        Assert.Contains(boxes, b => Inside(b, -0.05, 0.003, 0.01));              // bottom
        Assert.DoesNotContain(boxes, b => Inside(b, -0.03, 0.003, 0.05));        // the throat is open
        Assert.All(boxes, b => { Assert.Equal(0, b.Min.Y, 5); Assert.Equal(0.006, b.Max.Y, 5); });
        Assert.Equal(0.02 * 0.10 + 2 * 0.06 * 0.02, boxes.Sum(b => b.Size.X * b.Size.Z), 4);
    }

    [Fact]
    public void A_frame_is_filled_in_up_to_the_deck_and_piece_spaces_stay_open()
    {
        // Four rails with a gap in the rear one, a post standing on a rail, and a post in the middle of the hopper.
        void Robot(Action<Vec3, Vec3, Vec3> emit)
        {
            Box(emit, new Vec3(0.35, -0.4, 0.02), new Vec3(0.4, 0.4, 0.12));
            Box(emit, new Vec3(-0.4, 0.35, 0.02), new Vec3(0.4, 0.4, 0.12));
            Box(emit, new Vec3(-0.4, -0.4, 0.02), new Vec3(0.4, -0.35, 0.12));
            Box(emit, new Vec3(-0.4, 0.1, 0.02), new Vec3(-0.35, 0.4, 0.12));
            Box(emit, new Vec3(-0.4, -0.4, 0.02), new Vec3(-0.35, -0.1, 0.12));
            Box(emit, new Vec3(-0.3, -0.35, 0.02), new Vec3(-0.25, 0.35, 0.12));     // cross member behind the gap
            Box(emit, new Vec3(-0.4, 0.3, 0.12), new Vec3(-0.35, 0.35, 0.5));        // post on the rear rail
            Box(emit, new Vec3(0.1, -0.02, 0.12), new Vec3(0.14, 0.02, 0.5));        // post inside the hopper
        }
        var open = new Aabb(new Vec3(-0.2, -0.3, 0.2), new Vec3(0.3, 0.3, 0.6));
        var boxes = CollisionBuilder.Boxes(Robot, new ShellOptions { Axis = 2, FloorM = 0.05, SlabTopM = 0.2, Open = [open] });
        Assert.Contains(boxes, b => Inside(b, 0, 0, 0.1));                       // the middle of the frame is solid
        Assert.Contains(boxes, b => Inside(b, 0, 0, 0.199));                     // all the way up to the deck
        Assert.DoesNotContain(boxes, b => Inside(b, 0, 0, 0.21));
        Assert.DoesNotContain(boxes, b => Inside(b, 0, 0, 0.04));                // and nothing under the floor line
        Assert.DoesNotContain(boxes, b => Inside(b, -0.38, 0, 0.1));             // the gap in the rear rail is open
        Assert.Contains(boxes, b => Inside(b, -0.28, 0, 0.1));                   // down to the member behind it
        Assert.Contains(boxes, b => Inside(b, -0.375, 0.325, 0.4));              // the post outside the hopper is solid
        Assert.DoesNotContain(boxes, b => Inside(b, 0.12, 0, 0.4));              // the one inside is left out
        Assert.Contains(boxes, b => Inside(b, 0.12, 0, 0.195));                  // though the deck under it is whole
    }

    [Fact]
    public void A_robot_without_cutouts_is_one_block()
    {
        var chassis = new ChassisConfig { BumperSizeM = [0.8, 0.7] };
        var only = Assert.Single(chassis.Footprint());
        Assert.Equal(new Rect(0, 0, 0.8, 0.7), only);
    }

    [Fact]
    public void A_bumper_cutout_given_by_hand_opens_the_bumper_down_to_the_frame()
    {
        var chassis = new ChassisConfig { BumperSizeM = [0.854, 0.856], BumperCenterM = [0.026, 0], BumperThicknessM = 0.083, BumperCutouts = [new BumperCutoutConfig { Side = "rear", AtM = 0, WidthM = 0.158 }] };
        var rects = chassis.Footprint();
        Assert.Equal(6, rects.Count);                                   // frame, front, two halves of the rear, left, right
        double rear = -0.401;
        Assert.DoesNotContain(rects, r => Covers(r, rear + 0.04, 0));
        Assert.Contains(rects, r => Covers(r, rear + 0.04, 0.09));
        Assert.Contains(rects, r => Covers(r, -0.317, 0));               // frame
        Assert.Equal(0.854 * 0.856 - 0.158 * 0.083, rects.Sum(r => r.SizeX * r.SizeY), 6);
    }

    [Fact]
    public void A_passive_part_follows_its_mechanism_between_the_given_points()
    {
        var hook = new PassiveConfig { Points = [[-0.07, 1.5], [-0.02, 0]] };
        Assert.Equal(0, hook.PositionAt(0));                             // carriage down: folded
        Assert.Equal(0, hook.PositionAt(-0.02));
        Assert.Equal(0.75, hook.PositionAt(-0.045), 9);                  // half way out
        Assert.Equal(1.5, hook.PositionAt(-0.07), 9);
        Assert.Equal(1.5, hook.PositionAt(-0.21));                       // and it stays out above that
    }

    [Fact]
    public void The_cad_gives_the_bumper_outline_with_its_rear_cutout()
    {
        var slab = Model.Colliders.Where(c => c.Body.Length == 0 && c.CenterM[2] < Config.Chassis.DeckHeightM)
            .Select(c => new Rect(c.CenterM[0], c.CenterM[1], c.SizeM[0], c.SizeM[1])).ToList();
        Assert.All(Model.Colliders.Where(c => c.Body.Length == 0 && c.CenterM[2] < Config.Chassis.DeckHeightM), c =>
        {
            Assert.Equal(Config.Collision.FloorM, c.CenterM[2] - c.SizeM[2] / 2, 4);       // one slab, floor line to deck
            Assert.Equal(Config.Chassis.DeckHeightM, c.CenterM[2] + c.SizeM[2] / 2, 4);
        });
        double rear = slab.Min(r => r.X - r.SizeX / 2), front = slab.Max(r => r.X + r.SizeX / 2);
        Assert.Equal(-0.401, rear, 3);
        Assert.Equal(0.453, front, 3);
        Assert.Equal(0.856, slab.Max(r => r.Y + r.SizeY / 2) - slab.Min(r => r.Y - r.SizeY / 2), 3);
        // In the gap nothing is solid until the frame's rear tube.
        Assert.DoesNotContain(slab, r => Covers(r, rear + 0.04, 0));
        Assert.DoesNotContain(slab, r => Covers(r, rear + 0.04, 0.07));
        Assert.DoesNotContain(slab, r => Covers(r, rear + 0.075, -0.07));
        Assert.Contains(slab, r => Covers(r, rear + 0.04, 0.09));        // bumper either side of it
        Assert.Contains(slab, r => Covers(r, rear + 0.04, -0.09));
        Assert.Contains(slab, r => Covers(r, -0.317, 0));                // frame
        // Everywhere else the outline is whole, the hopper floor included.
        foreach (var (x, y) in new[] { (0.44, 0.1), (0.44, -0.2), (0.42, 0.39), (-0.38, 0.39), (-0.38, -0.39), (0.0, 0.42), (0.0, -0.42), (0.0, 0.0), (0.3, 0.2) })
            Assert.Contains(slab, r => Covers(r, x, y));
    }

    [Fact]
    public void What_a_piece_cannot_get_into_is_solid()
    {
        // An open-topped bin 40 cm square: a floor of slats with 4 cm gaps, and a 5 cm slot down one wall.
        void Bin(Action<Vec3, Vec3, Vec3> emit)
        {
            for (int k = 0; k < 7; k++) Box(emit, new Vec3(-0.2 + k * 0.06, -0.2, 0.2), new Vec3(-0.18 + k * 0.06, 0.2, 0.23));
            Box(emit, new Vec3(-0.21, -0.2, 0.2), new Vec3(-0.2, 0.2, 0.5));
            Box(emit, new Vec3(0.2, -0.2, 0.2), new Vec3(0.21, 0.2, 0.5));
            Box(emit, new Vec3(-0.2, -0.21, 0.2), new Vec3(0.2, -0.2, 0.5));
            Box(emit, new Vec3(-0.2, 0.2, 0.2), new Vec3(-0.03, 0.21, 0.5));
            Box(emit, new Vec3(0.02, 0.2, 0.2), new Vec3(0.2, 0.21, 0.5));
        }
        var grid = PieceSpace.Solve([Bin], radiusM: 0.07)!;
        bool Solid(double x, double y, double z) { var (i, j, k) = grid.CellOf(new Vec3(x, y, z)); return grid.Inside(i, j, k) && grid.Owner[grid.At(i, j, k)] == 0; }
        Assert.False(Solid(0, 0, 0.35));                       // the inside is open
        Assert.True(grid.CentreCanBe(new Vec3(0, 0, 0.32)));   // a piece rests on the slats, its centre a radius above them
        Assert.False(grid.CentreCanBe(new Vec3(0, 0, 0.26)));
        Assert.True(Solid(-0.15, 0, 0.21));                    // a gap between slats is floor like the slats
        Assert.True(Solid(-0.005, 0.205, 0.35));               // the slot in the wall is wall
        Assert.False(grid.CentreCanBe(new Vec3(0, 0.3, 0.35)) && Solid(0, 0.3, 0.35));
        Assert.False(Solid(0, 0, 0.7));                        // nothing above it
        // As boxes: few, and they hold a ball in.
        var boxes = PieceSpace.Boxes(grid, 0, new Aabb(new Vec3(-0.3, -0.3, 0.15), new Vec3(0.3, 0.3, 0.6)));
        Assert.InRange(boxes.Count, 4, 200);
        Assert.Contains(boxes, b => Inside(b, -0.15, 0, 0.21));
        Assert.Equal(0.23, boxes.Where(b => Inside(b, -0.07, 0, 0.228)).Max(b => b.Max.Z), 3);    // on a slat, the floor's top is the slat's real top
        Assert.InRange(boxes.Where(b => Inside(b, -0.15, 0, 0.21)).Max(b => b.Max.Z), 0.215, 0.23);  // between slats it is as far down as a piece sags
        Assert.DoesNotContain(boxes, b => Inside(b, 0, 0, 0.35));
    }

    [Fact]
    public void The_hopper_is_generated_as_what_holds_pieces_and_the_rest_as_the_outline()
    {
        var hopper = CollisionBuilder.HopperSpace(Config)!.Value;
        var inside = Model.Colliders.Where(c => c.Name.StartsWith("cad inside")).ToList();
        var outline = Model.Colliders.Except(inside).ToList();
        // The outline keeps out of the piece spaces above the deck.
        var open = CollisionBuilder.OpenSpaces(Config);
        Assert.Equal(2, open.Count);                                     // the hopper above the deck, and the intake
        Assert.All(outline.Where(c => c.CenterM[2] > Config.Chassis.DeckHeightM), c =>
            Assert.DoesNotContain(open, o => o.Contains(new Vec3(c.CenterM[0], c.CenterM[1], c.CenterM[2]))));
        // What holds pieces is inside the hopper's box (or the lid over the intake's zone, just under the deck), on the frame and on the extension that folds.
        Assert.All(inside, c => Assert.True(c.CenterM[0] > hopper.Min.X && c.CenterM[0] < hopper.Max.X && Math.Abs(c.CenterM[1]) < hopper.Max.Y && c.CenterM[2] > Config.Chassis.DeckHeightM - 0.03 && c.CenterM[2] < hopper.Max.Z));
        Assert.Contains(inside, c => c.Body.Length == 0);
        Assert.Contains(inside, c => c.Body == "intakePivot");
        bool Solid(double x, double y, double z) => inside.Any(c => Math.Abs(x - c.CenterM[0]) <= c.SizeM[0] / 2 && Math.Abs(y - c.CenterM[1]) <= c.SizeM[1] / 2 && Math.Abs(z - c.CenterM[2]) <= c.SizeM[2] / 2);
        // Open where the pieces sit, in the fixed part and out in the extension.
        Assert.False(Solid(0.15, 0.1, 0.30));
        Assert.False(Solid(0.45, -0.1, 0.30));
        Assert.False(Solid(0.3, 0, 0.6));
        // Walls either side and at the front of the extension, and the shooter behind.
        Assert.True(Solid(0.3, 0.345, 0.30));
        Assert.True(Solid(0.3, -0.345, 0.30));
        Assert.True(Solid(0.64, 0, 0.30));
        Assert.True(Solid(-0.09, 0.2, 0.30));
        // The mouth of each shooter is closed: a piece cannot settle in it.
        foreach (var s in Config.Shooters) Assert.True(Solid(s.ExitM[0], s.ExitM[1], s.ExitM[2] - 0.06));
        // Over the opening the intake brings pieces up through, there is a floor.
        var intake = Config.Intakes[0];
        Assert.True(Solid(0.56, 0, intake.CenterM[2] + intake.SizeM[2] / 2 - 0.005));
        Assert.InRange(Model.Colliders.Count, 500, 3000);
        foreach (string body in new[] { "climber", "hookLeft", "hookRight", "intakePivot" })
            Assert.Contains(Model.Colliders, c => c.Body == body);
    }
    [Fact]
    public void Stowed_the_robot_fits_under_the_trench()
    {
        double opening = 22.25 * In;
        var stowed = Joints(climber: 0, intake: Model.GetBody("intakePivot").Lower);
        foreach (var c in All)
            Assert.True(Bounds(c, stowed).Max.Z < opening, $"{c.Name} reaches {Bounds(c, stowed).Max.Z:F3} m");
        // With the climber up it does not.
        var up = Joints(climber: Model.GetBody("climber").Lower, intake: Model.GetBody("intakePivot").Lower);
        Assert.Contains(All, c => Bounds(c, up).Max.Z > opening);
    }

    [Fact]
    public void Raised_hooks_pass_over_the_low_rung_and_come_down_on_it()
    {
        var rung = Field.Pipes.First(p => p.Name == "blue tower rung 27 in");
        Assert.True(rung.Solid);
        double radius = rung.DiameterM / 2, rungZ = rung.FromM[2];
        var upright = Field.Boxes.First(b => b.Name == "blue tower upright");
        Assert.Equal(43.51 * In, upright.CenterM[0] + upright.SizeM[0] / 2, 4);   // its field-side face
        Assert.Equal(upright.CenterM[0], rung.FromM[0], 6);

        // Backed up until the frame meets the upright, this is where the rung is in the robot frame.
        double frameRear = Model.Colliders.Where(c => c.Body.Length == 0 && c.CenterM[2] < Config.Chassis.DeckHeightM && Math.Abs(c.CenterM[1]) < c.SizeM[1] / 2)
            .Min(c => c.CenterM[0] - c.SizeM[0] / 2);
        Assert.Equal(-0.321, frameRear, 3);
        double rungX = frameRear - upright.SizeM[0] / 2;

        // How far a box reaches into the rung, seen from the side; negative is clear air.
        double Into((Vec3 Min, Vec3 Max) b)
        {
            double dx = Math.Max(Math.Max(b.Min.X - rungX, rungX - b.Max.X), 0), dz = Math.Max(Math.Max(b.Min.Z - rungZ, rungZ - b.Max.Z), 0);
            return radius - Math.Sqrt(dx * dx + dz * dz);
        }
        foreach (string hook in new[] { "hookLeft", "hookRight" })
        {
            // The plate itself, not the shaft that joins the two hooks.
            double y = hook == "hookLeft" ? -0.078 : 0.078;
            var parts = Model.Colliders.Where(c => c.Body == hook && Math.Abs(c.CenterM[1] - y) < 0.004).ToList();
            Assert.InRange(parts.Count, 10, 80);

            var up = parts.Select(c => Bounds(c, Joints(climber: Model.GetBody("climber").Lower, intake: 0))).ToList();
            Assert.All(up, b => Assert.True(Into(b) < 0, $"{hook} touches the rung with the climber up"));
            // Driving in, the tip that hangs down behind the rung has to pass over it first.
            var crossing = up.Where(b => b.Min.X < rungX + radius).ToList();
            Assert.InRange(crossing.Min(b => b.Min.Z) - (rungZ + radius), 0.002, 0.03);
            // Once there, the hook is above the rung and its tip is behind it, below the top of the rung.
            Assert.Contains(up, b => b.Min.X < rungX && b.Max.X > rungX && b.Min.Z > rungZ);
            // Pulled down 4 cm, it has come down onto the rung, and the tip is behind and below the rung's middle.
            var pulled = parts.Select(c => Bounds(c, Joints(climber: Model.GetBody("climber").Lower + 0.04, intake: 0))).ToList();
            Assert.Contains(pulled, b => Into(b) > 0.002);
            Assert.Contains(pulled, b => b.Max.X < rungX - radius * 0.7 && b.Min.Z < rungZ);
        }
        // The fold comes from the CAD: held nearly shut by the rest plate, then open before the top.
        var fold = Assert.Single(Config.PassivesWith(Model), p => p.Name == "hookLeft");
        Assert.Equal("climber", fold.Follows);
        Assert.InRange(fold.PositionAt(-0.03), 0, 0.1);
        Assert.Equal(Math.PI / 2, fold.PositionAt(-0.07), 2);
        // Folded, the hooks stay inside the bumpers, clear of where the upright comes in.
        var down = Joints(climber: 0, intake: 0);
        Assert.All(Model.Colliders.Where(c => c.Body.StartsWith("hook")), c => Assert.True(Bounds(c, down).Min.X > frameRear - 0.05 && (Bounds(c, down).Min.X > frameRear || Math.Abs(c.CenterM[1]) > 0.05)));
    }
}