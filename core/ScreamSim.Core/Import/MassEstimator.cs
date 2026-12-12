using System.Text.RegularExpressions;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Import;

/// <summary>A material a part can be assigned. Fill is the solid fraction (1 for stock, lower for 3D prints).</summary>
public sealed record Material(string Name, double DensityKgM3, double Fill = 1.0)
{
    public double EffectiveDensity => DensityKgM3 * Fill;

    public static readonly Material Aluminum = new("aluminum", 2700);
    public static readonly Material Steel = new("steel", 7850);
    public static readonly Material Polycarbonate = new("polycarbonate", 1200);
    public static readonly Material Rubber = new("rubber", 1150);
    /// <summary>Plywood, as used for bumper backing.</summary>
    public static readonly Material Wood = new("wood", 600);
    /// <summary>Closed-cell bumper foam (pool noodle).</summary>
    public static readonly Material Foam = new("foam", 30);

    /// <summary>
    /// Printed PLA. Walls and top/bottom layers are solid, so effective density is well above the
    /// infill percentage; 30% infill prints come out near 50% of solid.
    /// </summary>
    public static Material Pla(double infill = 0.30) => new("pla", 1240, System.Math.Min(1.0, 0.25 + 0.85 * infill));
}

/// <summary>Assigns a material to parts whose link name matches a pattern. First match wins.</summary>
public sealed record MaterialRule(string LinkPattern, Material Material);

public sealed class MassOptions
{
    /// <summary>A CAD mass at or above this is trusted as is.</summary>
    public double TrustCadAboveKg { get; init; } = 0.001;
    public List<MaterialRule> Rules { get; init; } = [];
    /// <summary>Material for parts no rule matches. Null leaves them at their CAD mass.</summary>
    public Material? Default { get; init; } = Material.Aluminum;
    /// <summary>Extra purchased parts, link-name pattern to kg, checked before the built-in catalog.</summary>
    public Dictionary<string, double> Catalog { get; init; } = [];
}

/// <summary>
/// Fills in part masses where CAD has none: purchased parts from a catalog, everything else as
/// mesh volume times material density.
/// </summary>
public static class MassEstimator
{
    /// <summary>Known purchased parts whose CAD models are hollow shells or carry no material. kg.</summary>
    public static readonly IReadOnlyDictionary<string, double> BuiltInCatalog = new Dictionary<string, double>
    {
        ["^kraken_x60_brushless_motor"] = 0.544,
        ["^kraken_x44_brushless_motor"] = 0.336,
        ["^robot_battery"] = 5.67,
        ["^cancoder"] = 0.045,
        ["^simplified_pdh|^power_distribution_hub"] = 0.48,
        ["^120a_main_breaker"] = 0.11,
        ["^limelight"] = 0.12,
    };

    /// <summary>The material a part's name or colour points to, for weighing it; null when neither says, or when it is a bought part whose inside is unknown.</summary>
    private static Material? Inferred(Part part)
    {
        var (material, source) = MaterialEstimator.Guess(part, null);
        if (source is not ("name" or "colour") || material == StructuralMaterial.Component) return null;
        // Printed parts are mostly air inside; everything else is weighed solid.
        return material == StructuralMaterial.PrintedPlastic ? Material.Pla() : new Material(material.Name, material.DensityKgM3);
    }

    public static void Apply(RobotModel model, UrdfPackage package, MassOptions options)
    {
        var catalog = options.Catalog.Concat(BuiltInCatalog)
            .Select(kv => (Pattern: new Regex(kv.Key, RegexOptions.IgnoreCase | RegexOptions.CultureInvariant), Kg: kv.Value))
            .ToList();
        var rules = options.Rules
            .Select(r => (Pattern: new Regex(r.LinkPattern, RegexOptions.IgnoreCase | RegexOptions.CultureInvariant), r.Material))
            .ToList();

        foreach (var part in model.Bodies.SelectMany(b => b.Parts))
        {
            var hit = catalog.FirstOrDefault(c => c.Pattern.IsMatch(part.Link));
            if (hit.Pattern != null)
            {
                part.MassKg = hit.Kg;
                part.MassSource = "catalog";
                continue;
            }
            if (part.CadMassKg >= options.TrustCadAboveKg)
            {
                part.MassKg = part.CadMassKg;
                part.MassSource = "cad";
                continue;
            }

            // A rule from robot.json first; then what the part's name or colour says it is made of, so a
            // see-through wall is weighed as polycarbonate and not as the same shape in aluminium; then the default.
            var material = rules.FirstOrDefault(r => r.Pattern.IsMatch(part.Link)).Material ?? Inferred(part) ?? options.Default;
            var stats = package.Stats(part.MeshFile);
            if (material == null || stats == null)
            {
                part.MassKg = part.CadMassKg;
                part.MassSource = "none";
                continue;
            }
            part.MassKg = stats.VolumeM3 * material.EffectiveDensity;
            part.MassSource = "volume:" + material.Name;
        }
    }
}
