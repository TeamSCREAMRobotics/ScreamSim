namespace ScreamSim.Core.Model;

/// <summary>
/// What a part is made of, as far as taking a hit goes. The strengths are typical handbook values
/// for the grades FRC robots are built from, not measurements of any particular part.
/// </summary>
/// <param name="Name">The name stored in model.json.</param>
/// <param name="DensityKgM3">Solid density.</param>
/// <param name="YieldMPa">Stress at which it bends for good (or, for a brittle material, breaks).</param>
/// <param name="ModulusGPa">Stiffness.</param>
/// <param name="Toughness">How much of its elastic energy can be counted on: 1 for metals and tough plastics that bend first, less for materials that crack.</param>
/// <param name="Structural">False for what is not there to carry load: motors and electronics, rubber, foam.</param>
public sealed record StructuralMaterial(string Name, double DensityKgM3, double YieldMPa, double ModulusGPa, double Toughness = 1, bool Structural = true)
{
    /// <summary>Energy a cubic metre of it can take in and give back without bending for good, joules: yield² / (2 × modulus).</summary>
    public double ResilienceJm3 => Structural ? Toughness * YieldMPa * YieldMPa * 1e12 / (2 * ModulusGPa * 1e9) : 0;

    public static readonly StructuralMaterial Aluminum = new("aluminum", 2700, 276, 69);            // 6061-T6
    public static readonly StructuralMaterial Steel = new("steel", 7850, 350, 200);                 // between mild steel and 4130
    public static readonly StructuralMaterial Titanium = new("titanium", 4500, 830, 114);
    public static readonly StructuralMaterial Polycarbonate = new("polycarbonate", 1200, 62, 2.4);
    public static readonly StructuralMaterial Acetal = new("acetal", 1410, 65, 3.0);                // Delrin
    public static readonly StructuralMaterial Hdpe = new("hdpe", 960, 26, 1.0);
    /// <summary>Printed PLA or PETG: it cracks along its layers well before solid plastic would.</summary>
    public static readonly StructuralMaterial PrintedPlastic = new("printed plastic", 1240, 45, 3.0, 0.5);
    public static readonly StructuralMaterial CarbonFibre = new("carbon fibre", 1600, 600, 70, 0.5);
    public static readonly StructuralMaterial Wood = new("wood", 600, 40, 9, 0.7);
    public static readonly StructuralMaterial Rubber = new("rubber", 1150, 0, 1, 1, false);
    public static readonly StructuralMaterial Foam = new("foam", 30, 0, 1, 1, false);
    /// <summary>A bought part with its own insides: a motor, a sensor, the battery. Not counted as structure.</summary>
    public static readonly StructuralMaterial Component = new("component", 2700, 0, 1, 1, false);

    public static readonly IReadOnlyList<StructuralMaterial> All =
        [Aluminum, Steel, Titanium, Polycarbonate, Acetal, Hdpe, PrintedPlastic, CarbonFibre, Wood, Rubber, Foam, Component];

    /// <summary>The material with this name; aluminium when the name is unknown or empty.</summary>
    public static StructuralMaterial Named(string? name) =>
        All.FirstOrDefault(m => m.Name.Equals(name, StringComparison.OrdinalIgnoreCase)) ?? Aluminum;
}
