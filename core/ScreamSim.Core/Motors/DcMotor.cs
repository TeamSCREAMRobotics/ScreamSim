namespace ScreamSim.Core.Motors;

/// <summary>Brushed-equivalent DC motor model, defined by its datasheet points at nominal voltage.</summary>
public sealed record DcMotor(
    string Name,
    double NominalVoltage,
    double StallTorqueNm,
    double StallCurrentA,
    double FreeCurrentA,
    double FreeSpeedRadPerSec)
{
    private const double RpmToRadPerSec = System.Math.PI / 30.0;

    /// <summary>Winding resistance, ohms.</summary>
    public double R => NominalVoltage / StallCurrentA;
    /// <summary>Torque constant, N·m per amp.</summary>
    public double Kt => StallTorqueNm / StallCurrentA;
    /// <summary>Velocity constant, rad/s per volt.</summary>
    public double Kv => FreeSpeedRadPerSec / (NominalVoltage - R * FreeCurrentA);

    /// <summary>Stator current at the given applied voltage and rotor speed.</summary>
    public double Current(double volts, double rotorRadPerSec) => (volts - rotorRadPerSec / Kv) / R;

    // Datasheet values as published by the vendors and used by WPILib's DCMotor class.
    public static readonly DcMotor KrakenX60 = new("krakenX60", 12, 7.09, 366, 2, 6000 * RpmToRadPerSec);
    public static readonly DcMotor KrakenX60Foc = new("krakenX60FOC", 12, 9.37, 483, 2, 5800 * RpmToRadPerSec);
    public static readonly DcMotor KrakenX44 = new("krakenX44", 12, 4.05, 275, 1.4, 7530 * RpmToRadPerSec);
    public static readonly DcMotor Falcon500 = new("falcon500", 12, 4.69, 257, 1.5, 6380 * RpmToRadPerSec);
    public static readonly DcMotor Neo = new("neo", 12, 2.6, 105, 1.8, 5676 * RpmToRadPerSec);
    public static readonly DcMotor NeoVortex = new("neoVortex", 12, 3.6, 211, 3.6, 6784 * RpmToRadPerSec);
    public static readonly DcMotor Neo550 = new("neo550", 12, 0.97, 100, 1.4, 11000 * RpmToRadPerSec);
    public static readonly DcMotor Cim = new("cim", 12, 2.42, 133, 2.7, 5310 * RpmToRadPerSec);
    public static readonly DcMotor MiniCim = new("miniCim", 12, 1.41, 89, 3, 5840 * RpmToRadPerSec);

    private static readonly Dictionary<string, DcMotor> Known = new(StringComparer.OrdinalIgnoreCase)
    {
        [KrakenX60.Name] = KrakenX60,
        [KrakenX60Foc.Name] = KrakenX60Foc,
        [KrakenX44.Name] = KrakenX44,
        [Falcon500.Name] = Falcon500,
        [Neo.Name] = Neo,
        [NeoVortex.Name] = NeoVortex,
        [Neo550.Name] = Neo550,
        [Cim.Name] = Cim,
        [MiniCim.Name] = MiniCim,
    };

    public static DcMotor ByName(string name) =>
        Known.TryGetValue(name, out var m) ? m
        : throw new ArgumentException($"Unknown motor '{name}'. Known: {string.Join(", ", Known.Keys)}.");
}
