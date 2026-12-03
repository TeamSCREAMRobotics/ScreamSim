using System.Text.Json;
using System.Text.Json.Serialization;

namespace ScreamSim.Core.Game;

/// <summary>
/// A solid, axis-aligned block of field: a wall, a hub, a post, an overhead bar. Its height range
/// matters: the robot is a block of its own height, so it drives under anything that starts above it.
/// </summary>
public sealed class FieldBox
{
    public string Name { get; set; } = "";
    /// <summary>Centre on the floor plane, field coordinates, metres.</summary>
    public double[] CenterM { get; set; } = [0, 0];
    /// <summary>Extent along field x and y, metres.</summary>
    public double[] SizeM { get; set; } = [1, 1];
    /// <summary>Bottom and top above the carpet, metres.</summary>
    public double[] HeightM { get; set; } = [0, 1];
    /// <summary>Red, green, blue, alpha, each 0 to 1.</summary>
    public double[] Color { get; set; } = [0.6, 0.6, 0.6, 1];
    /// <summary>False for things that are only drawn (rungs, markings with thickness).</summary>
    public bool Solid { get; set; } = true;
    /// <summary>False for a collision volume whose look comes from other shapes (panels, frames).</summary>
    public bool Visible { get; set; } = true;
    /// <summary>Rotation about the vertical axis, degrees counter-clockwise from above.</summary>
    public double YawDeg { get; set; }
}

/// <summary>A flat sheet between three or more corners, for sloped and angled surfaces. Drawn only.</summary>
public sealed class FieldPanel
{
    public string Name { get; set; } = "";
    /// <summary>Corners in order around the sheet; each is field x, y and height, metres.</summary>
    public double[][] PointsM { get; set; } = [];
    public double[] Color { get; set; } = [0.6, 0.6, 0.6, 1];
}

/// <summary>A round bar between two points: a rung, a brace.</summary>
public sealed class FieldPipe
{
    public string Name { get; set; } = "";
    /// <summary>Field x, y and height above the carpet, metres.</summary>
    public double[] FromM { get; set; } = [0, 0, 0];
    public double[] ToM { get; set; } = [0, 0, 0];
    public double DiameterM { get; set; } = 0.04;
    public double[] Color { get; set; } = [0.6, 0.6, 0.6, 1];
    /// <summary>True for a bar the robot and game pieces meet (a rung); false for one that is only drawn.</summary>
    public bool Solid { get; set; }
}

/// <summary>
/// A ramp the robot drives over: a ridge running along field y, rising from both x edges to a peak.
/// The simulator's robot stays on the floor plane, so a bump is drawn, and the robot is drawn
/// riding over it, but it does not block or tip anything.
/// </summary>
public sealed class FieldBump
{
    public string Name { get; set; } = "";
    public double[] CenterM { get; set; } = [0, 0];
    public double[] SizeM { get; set; } = [1, 1];
    public double PeakHeightM { get; set; } = 0.1;
    public double[] Color { get; set; } = [0.5, 0.5, 0.55, 1];

    /// <summary>Surface height at a field point; zero outside the bump.</summary>
    public double HeightAt(double x, double y)
    {
        double dx = System.Math.Abs(x - CenterM[0]), dy = System.Math.Abs(y - CenterM[1]);
        if (dx >= SizeM[0] / 2 || dy >= SizeM[1] / 2) return 0;
        return PeakHeightM * (1 - dx / (SizeM[0] / 2));
    }

    /// <summary>Rise per metre along field x at a field point: up towards the ridge, zero outside the bump.</summary>
    public double SlopeAt(double x, double y)
    {
        double dx = x - CenterM[0];
        if (System.Math.Abs(dx) >= SizeM[0] / 2 || System.Math.Abs(y - CenterM[1]) >= SizeM[1] / 2) return 0;
        return -System.Math.Sign(dx) * PeakHeightM / (SizeM[0] / 2);
    }
}

/// <summary>A flat rectangle on the carpet with a meaning but no physics: a depot, an outpost mark, a zone.</summary>
public sealed class FieldArea
{
    public string Name { get; set; } = "";
    public double[] CenterM { get; set; } = [0, 0];
    public double[] SizeM { get; set; } = [1, 1];
    public double[] Color { get; set; } = [1, 1, 1, 0.25];
}

public sealed class FieldLine
{
    public double[] FromM { get; set; } = [0, 0];
    public double[] ToM { get; set; } = [0, 0];
    public double[] Color { get; set; } = [1, 1, 1, 1];
}

/// <summary>
/// Somewhere game pieces score: they drop in through a mouth at the top, count once they reach the
/// floor of the throat, and are handed back to the field through the exits.
/// </summary>
public sealed class FieldGoal
{
    public string Name { get; set; } = "";
    /// <summary>"blue" or "red": whose score a piece here adds to.</summary>
    public string Alliance { get; set; } = "blue";
    public double[] CenterM { get; set; } = [0, 0];
    /// <summary>Radius of the throat a piece falls into, and the height of its floor, metres.</summary>
    public double ThroatRadiusM { get; set; } = 0.25;
    public double FloorHeightM { get; set; } = 1.4;
    /// <summary>Height of the rim a shot has to come down through, metres. Zero when the opening is at the floor height.</summary>
    public double RimHeightM { get; set; }
    /// <summary>Where scored pieces come back out: field x, y and height.</summary>
    public double[][] ExitsM { get; set; } = [];
    /// <summary>Velocity a piece leaves an exit with, field x, y, z, m/s.</summary>
    public double[] ExitVelocityM { get; set; } = [0, 0, 0];

    /// <summary>True once a piece of the given radius has dropped to the floor of the throat.</summary>
    public bool Scores(Geometry.Vec3 piece, double radius)
    {
        double dx = piece.X - CenterM[0], dy = piece.Y - CenterM[1];
        return dx * dx + dy * dy < ThroatRadiusM * ThroatRadiusM && piece.Z > FloorHeightM && piece.Z < FloorHeightM + radius * 1.8;
    }
}

/// <summary>A bonus ranking point an alliance earns during a match, shown on the scoreboard.</summary>
public sealed class FieldRankingPoint
{
    public string Name { get; set; } = "";
    /// <summary>Game pieces the alliance has to score to earn it. Zero when it is earned some other way, which the simulator does not count.</summary>
    public int Pieces { get; set; }
    /// <summary>The scoreboard icon: "bolt", "bolts" or "ladder"; anything else is a dot.</summary>
    public string Icon { get; set; } = "";
    /// <summary>The rule, in a sentence.</summary>
    public string How { get; set; } = "";
}

/// <summary>Game pieces staged in a rectangle on the floor before the match, in a grid.</summary>
public sealed class FieldFuelStack
{
    public string Name { get; set; } = "";
    public double[] CenterM { get; set; } = [0, 0];
    public double[] SizeM { get; set; } = [1, 1];
    public int Count { get; set; }

    /// <summary>Floor positions of the pieces: rows across the rectangle, one piece-width apart.</summary>
    public IEnumerable<Geometry.Vec2> Positions(double spacing)
    {
        int nx = System.Math.Max(1, (int)(SizeM[0] / spacing + 1e-6)), ny = System.Math.Max(1, (int)(SizeM[1] / spacing + 1e-6));
        // Spread the rows over the whole rectangle, so the pieces sit a hair apart, not pressed together.
        double px = System.Math.Max(spacing, SizeM[0] / nx), py = System.Math.Max(spacing, SizeM[1] / ny);
        int placed = 0;
        for (int iy = 0; iy < ny; iy++)
            for (int ix = 0; ix < nx && placed < Count; ix++, placed++)
                yield return new Geometry.Vec2(CenterM[0] + (ix - (nx - 1) / 2.0) * px, CenterM[1] + (iy - (ny - 1) / 2.0) * py);
    }
}

/// <summary>field.json: one season's field, as data.</summary>
public sealed class FieldDefinition
{
    public string Name { get; set; } = "field";
    public double LengthM { get; set; } = 16.541;
    public double WidthM { get; set; } = 8.069;
    public double WallHeightM { get; set; } = 0.5;
    public List<FieldBox> Boxes { get; set; } = [];
    public List<FieldPipe> Pipes { get; set; } = [];
    public List<FieldPanel> Panels { get; set; } = [];
    public List<FieldBump> Bumps { get; set; } = [];
    public List<FieldArea> Areas { get; set; } = [];
    public List<FieldLine> Lines { get; set; } = [];
    /// <summary>The game piece: a ball of this diameter and mass.</summary>
    public double FuelDiameterM { get; set; } = 0.150;
    public double FuelMassKg { get; set; } = 0.215;
    public List<FieldFuelStack> Fuel { get; set; } = [];
    public List<FieldGoal> Goals { get; set; } = [];
    public List<FieldRankingPoint> RankingPoints { get; set; } = [];

    /// <summary>Height of the driving surface at a field point: the tallest bump there, or zero.</summary>
    public double SurfaceHeight(double x, double y)
    {
        double h = 0;
        foreach (var b in Bumps) h = System.Math.Max(h, b.HeightAt(x, y));
        return h;
    }

    /// <summary>Gradient of the driving surface at a field point: rise per metre along field x and y.</summary>
    public Geometry.Vec2 SurfaceGradient(double x, double y)
    {
        double slope = 0;
        foreach (var b in Bumps) { double s = b.SlopeAt(x, y); if (s != 0) slope = s; }
        return new Geometry.Vec2(slope, 0);
    }

    /// <summary>
    /// How a robot rests on the surface: the plane through the heights under its wheels.
    /// Lift is the height of the robot origin; pitch is nose-up and roll is left-side-up, radians.
    /// </summary>
    /// <param name="wheels">Wheel positions in the robot frame (x forward, y left).</param>
    public (double Lift, double Pitch, double Roll) RestingPose(double x, double y, double heading, IReadOnlyList<Geometry.Vec2> wheels)
    {
        // Least-squares plane h = lift + a * wx + b * wy through the wheel heights. For wheels placed
        // symmetrically about the origin the three terms separate.
        double sum = 0, sxx = 0, syy = 0, sxh = 0, syh = 0;
        foreach (var w in wheels)
        {
            var p = w.Rotate(heading);
            double h = SurfaceHeight(x + p.X, y + p.Y);
            sum += h; sxx += w.X * w.X; syy += w.Y * w.Y; sxh += w.X * h; syh += w.Y * h;
        }
        if (wheels.Count == 0 || sxx <= 0 || syy <= 0) return (0, 0, 0);
        return (sum / wheels.Count, System.Math.Atan(sxh / sxx), System.Math.Atan(syh / syy));
    }

    private static readonly JsonSerializerOptions Json = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        PropertyNameCaseInsensitive = true,
        WriteIndented = true,
        ReadCommentHandling = JsonCommentHandling.Skip,
        AllowTrailingCommas = true,
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals,
    };

    public static FieldDefinition FromJson(string json) =>
        JsonSerializer.Deserialize<FieldDefinition>(json, Json) ?? throw new FormatException("Empty field.json.");
    public string ToJson() => JsonSerializer.Serialize(this, Json);
}
