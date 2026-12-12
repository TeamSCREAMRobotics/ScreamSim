using System.Text.RegularExpressions;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Import;

/// <summary>
/// Works out what each part is made of without asking anyone. The export carries no material
/// names, so this goes by, in order: what the part is called, how dense it is (the CAD's mass over
/// the mesh's volume, when the designer gave it a material), and its colour. Each part records
/// which of those decided it.
/// </summary>
public static class MaterialEstimator
{
    private static readonly (Regex Pattern, StructuralMaterial Material)[] Names =
    [
        // Bought parts with their own insides come first: "aluminum" in a motor's name does not make it a plate.
        (Rx(@"motor|kraken|falcon|talon|spark|\bneo\b|cancoder|pigeon|limelight|camera|battery|pdh|pdp|power_distribution|roborio|radio|breaker|canivore|canrange|encoder|sensor|servo|solenoid|compressor|gearbox|swerve|mk4|mk5|sds_|bearing"), StructuralMaterial.Component),
        (Rx(@"wheel|tread|belt|tire|tyre|roller_grip|flex_wheel|compliant|o-ring|oring|surgical|tubing_rubber|rubber"), StructuralMaterial.Rubber),
        (Rx(@"noodle|foam|bumper_fabric|fabric"), StructuralMaterial.Foam),
        (Rx(@"polycarb|lexan|makrolon|(^|_)pc(_|$)|(^|_)pol+y(_|$)"), StructuralMaterial.Polycarbonate),
        (Rx(@"delrin|acetal|(^|_)pom(_|$)"), StructuralMaterial.Acetal),
        (Rx(@"hdpe|uhmw|polyethylene"), StructuralMaterial.Hdpe),
        (Rx(@"carbon_fib|carbon_fiber|carbonfiber|(^|_)cf(_|$)|g10|garolite"), StructuralMaterial.CarbonFibre),
        (Rx(@"plywood|(^|_)wood|birch"), StructuralMaterial.Wood),
        (Rx(@"3d_?print|printed|(^|_)pla(_|$)|petg|(^|_)abs(_|$)|onyx|nylon|(^|_)tpu(_|$)"), StructuralMaterial.PrintedPlastic),
        (Rx(@"titanium"), StructuralMaterial.Titanium),
        (Rx(@"alumin|6061|7075|(^|_)al(_|$)|axle|shaft|thunderhex|(^|_)hex(_|$)"), StructuralMaterial.Aluminum),
        (Rx(@"steel|4130|chromoly|stainless|screw|bolt|(^|_)nut(_|$)|nutstrip|rivet|shcs|bhcs|fhcs|washer|shoulder|sprocket|chain|spring|dowel|standoff"), StructuralMaterial.Steel),
    ];

    private static Regex Rx(string pattern) => new(pattern, RegexOptions.IgnoreCase | RegexOptions.CultureInvariant | RegexOptions.Compiled);

    /// <summary>Fills in <see cref="Part.Material"/> and <see cref="Part.MaterialSource"/> for every part.</summary>
    public static void Apply(RobotModel model, UrdfPackage package)
    {
        foreach (var part in model.Bodies.SelectMany(b => b.Parts))
        {
            var stats = package.Stats(part.MeshFile);
            var (material, source) = Guess(part, stats?.VolumeM3);
            part.Material = material.Name;
            part.MaterialSource = source;
            if (stats != null) part.CenterM = part.Pose.Apply(stats.Center).ToArray().Select(v => System.Math.Round(v, 4)).ToArray();
        }
    }

    /// <summary>The material of one part and what decided it: "catalog", "name", "density", "colour" or "default".</summary>
    /// <param name="volumeM3">Volume of the part's mesh, when the mesh is to hand. Without it density cannot be used.</param>
    public static (StructuralMaterial Material, string Source) Guess(Part part, double? volumeM3)
    {
        if (part.MassSource == "catalog") return (StructuralMaterial.Component, "catalog");
        foreach (var (pattern, material) in Names)
            if (pattern.IsMatch(part.Link) || pattern.IsMatch(part.MeshFile)) return (material, "name");

        // A mass the designer's material choice produced, over the volume of the shape, is that material's density.
        if (part.MassSource == "cad" && part.CadMassKg > 0 && volumeM3 is > 1e-9 && FromDensity(part.CadMassKg / volumeM3.Value, part.Rgba) is { } dense)
            return (dense, "density");

        if (FromColour(part.Rgba) is { } coloured) return (coloured, "colour");
        return (StructuralMaterial.Aluminum, "default");
    }

    /// <summary>
    /// The material a density points to, or null when it points to none. The bands are wide: a
    /// mesh is often simpler than the part (threads, pockets and fillets left out), which shifts
    /// the density either way. Plastics all sit near 1.2 g/cm³, so there colour has the last word.
    /// </summary>
    public static StructuralMaterial? FromDensity(double kgM3, double[] rgba)
    {
        bool clear = rgba.Length > 3 && rgba[3] < 0.95;
        return kgM3 switch
        {
            < 15 => null,                                       // a shell around nothing: the mesh is not the part
            < 250 => StructuralMaterial.Foam,
            < 850 => StructuralMaterial.Wood,
            < 1050 => StructuralMaterial.Hdpe,
            < 1330 => clear || IsGrey(rgba, 0.55, 1) && !IsWhite(rgba) ? StructuralMaterial.Polycarbonate : StructuralMaterial.PrintedPlastic,
            < 1500 => StructuralMaterial.Acetal,
            < 2200 => StructuralMaterial.CarbonFibre,
            < 3300 => StructuralMaterial.Aluminum,
            < 5500 => StructuralMaterial.Titanium,
            < 9500 => StructuralMaterial.Steel,
            _ => null,
        };
    }

    /// <summary>
    /// A guess from colour alone, for parts with no material set: see-through is polycarbonate,
    /// silver and grey are aluminium, strong colours are printed plastic. Black is left alone: it
    /// is as likely anodised aluminium as plastic.
    /// </summary>
    public static StructuralMaterial? FromColour(double[] rgba)
    {
        if (rgba.Length < 3) return null;
        if (rgba.Length > 3 && rgba[3] < 0.95) return StructuralMaterial.Polycarbonate;
        double max = System.Math.Max(rgba[0], System.Math.Max(rgba[1], rgba[2])), min = System.Math.Min(rgba[0], System.Math.Min(rgba[1], rgba[2]));
        double saturation = max <= 0 ? 0 : (max - min) / max;
        if (IsWhite(rgba)) return StructuralMaterial.PrintedPlastic;
        if (IsGrey(rgba, 0.40, 1)) return StructuralMaterial.Aluminum;
        if (saturation > 0.45 && max > 0.35) return StructuralMaterial.PrintedPlastic;
        return null;
    }

    private static bool IsGrey(double[] rgba, double from, double to)
    {
        if (rgba.Length < 3) return false;
        double max = System.Math.Max(rgba[0], System.Math.Max(rgba[1], rgba[2])), min = System.Math.Min(rgba[0], System.Math.Min(rgba[1], rgba[2]));
        return max - min < 0.12 && max >= from && max <= to;
    }

    private static bool IsWhite(double[] rgba) => rgba.Length >= 3 && rgba[0] > 0.93 && rgba[1] > 0.93 && rgba[2] > 0.93;
}
