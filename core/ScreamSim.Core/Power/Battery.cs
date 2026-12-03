namespace ScreamSim.Core.Power;

/// <summary>
/// Battery as a source behind an internal resistance. With <see cref="Drain"/> on it also runs
/// down: what has been drawn lowers its resting voltage and raises its resistance, so late in a
/// match the same load sags further than it did at the start.
/// </summary>
public sealed class Battery
{
    /// <summary>Resting voltage of a fully charged battery.</summary>
    public double OpenCircuitVolts { get; init; } = 12.6;
    /// <summary>Battery plus main wiring when fully charged, ohms.</summary>
    public double ResistanceOhm { get; init; } = 0.020;
    /// <summary>
    /// Lowest voltage reported to the robot. Below about 7 V a real robot browns out and its motor
    /// controllers and sensors drop off; until that is modelled on purpose, the simulator stops short of it.
    /// </summary>
    public double FloorVolts { get; init; } = 7.0;
    /// <summary>How quickly the terminal voltage follows a change in load, seconds.</summary>
    public double TimeConstant { get; init; } = 0.03;

    /// <summary>
    /// Amp-hours the battery gives at the currents of a match. The FRC battery is rated 18 Ah, but
    /// that is over twenty hours; drawn at tens of amps a lead-acid battery delivers about half.
    /// </summary>
    public double CapacityAh { get; init; } = 9.0;
    /// <summary>How far the resting voltage falls from full to empty, volts.</summary>
    public double EmptyDropVolts { get; init; } = 1.1;
    /// <summary>How much the internal resistance grows from full to empty, as a fraction: 1 doubles it.</summary>
    public double EmptyResistanceGain { get; init; } = 1.0;
    /// <summary>What the robot draws with every motor idle: roboRIO, radio, controllers, cameras. Amps.</summary>
    public double IdleCurrentA { get; init; } = 3.0;

    /// <summary>Whether drawing current runs the battery down. Off, it stays as charged as it is.</summary>
    public bool Drain { get; set; }
    /// <summary>Amp-hours drawn since the battery was last full.</summary>
    public double DrainedAh { get; private set; }
    /// <summary>Charge left, 1 full to 0 empty.</summary>
    public double Charge => System.Math.Clamp(1 - DrainedAh / CapacityAh, 0, 1);

    /// <summary>Terminal voltage after the last <see cref="Step"/>.</summary>
    public double Volts { get; private set; } = 12.6;

    /// <summary>Resting voltage and resistance at the present charge.</summary>
    public double RestingVolts => OpenCircuitVolts - EmptyDropVolts * (1 - Charge);
    public double PresentResistanceOhm => ResistanceOhm * (1 + EmptyResistanceGain * (1 - Charge));

    /// <summary>Swap in a fresh battery.</summary>
    public void Recharge() => DrainedAh = 0;

    /// <summary>Terminal voltage while supplying a given current.</summary>
    public double Voltage(double totalCurrentA) =>
        System.Math.Max(0, RestingVolts - System.Math.Max(0, totalCurrentA) * PresentResistanceOhm);

    /// <summary>
    /// Advance with the electrical power the motors are drawing. Power, not current, is what the
    /// motor controllers demand: as voltage falls they draw more current to deliver the same power,
    /// so voltage and current have to be solved together. Dividing last step's power by last step's
    /// voltage instead runs away: the voltage collapses, the controllers cut out, it recovers, and
    /// the whole robot shudders at the step rate.
    /// </summary>
    public double Step(double powerW, double dt)
    {
        // V = Voc - (P / V) * R  =>  V^2 - Voc*V + P*R = 0. No real root means the battery cannot
        // supply that power at all; the most it can do is at half its open-circuit voltage.
        double voc = RestingVolts, r = PresentResistanceOhm;
        double disc = voc * voc - 4 * System.Math.Max(0, powerW) * r;
        double target = disc > 0 ? (voc + System.Math.Sqrt(disc)) / 2 : voc / 2;
        target = System.Math.Max(target, FloorVolts);
        Volts += (target - Volts) * System.Math.Min(1, dt / TimeConstant);
        if (Drain) DrainedAh = System.Math.Min(CapacityAh, DrainedAh + (System.Math.Max(0, powerW) / Volts + IdleCurrentA) * dt / 3600);
        return Volts;
    }
}
