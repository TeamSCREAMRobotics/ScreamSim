using ScreamSim.Core.Geometry;
using ScreamSim.Core.Import;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Sim;

/// <summary>
/// How hard a hit each part of the robot can take, estimated from what it is made of.
///
/// A part that is hit has to soak up the energy of the hit. Material that is bent and springs back
/// stores yield² / (2 × modulus) joules per cubic metre; past that it stays bent or breaks. So the
/// parts near where the hit lands, their volumes and their materials give an energy the structure
/// can take. Only a small share of that material is in the path of any one load, which is what
/// <see cref="LoadShare"/> stands for.
///
/// This is an estimate for telling a driver "that would have hurt", not a structural analysis: it
/// knows nothing of wall thickness, welds, fasteners or where the load path really runs.
/// </summary>
public sealed class ImpactModel
{
    /// <summary>How far from the point of a hit parts still help carry it, metres. Their help falls away with distance.</summary>
    public const double ReachM = 0.35;
    /// <summary>The share of the nearby material's elastic energy that one hit can actually use before something yields.</summary>
    public const double LoadShare = 0.08;
    /// <summary>No part of a robot is taken to be weaker than this, joules: about a dropped wrench.</summary>
    public const double LeastJ = 1.0;

    private readonly Dictionary<string, List<(Vec3 At, double Joules, StructuralMaterial Material)>> _parts = new(StringComparer.Ordinal);

    public ImpactModel(RobotModel model)
    {
        foreach (var body in model.Bodies)
        {
            var list = new List<(Vec3, double, StructuralMaterial)>();
            foreach (var part in body.Parts)
            {
                var material = MaterialOf(part);
                if (!material.Structural || part.MassKg <= 0) continue;
                double volume = part.MassKg / material.DensityKgM3;
                // Where the part is: the middle of its shape; in a model from before that was recorded, its CAD
                // centre of mass, or failing that its mesh origin, which can be well away from the part.
                var at = part.CenterM is { Length: 3 } c ? new Vec3(c[0], c[1], c[2]) : part.CadMassKg > 0 ? part.Com : part.Pose.T;
                list.Add((at, material.ResilienceJm3 * volume, material));
            }
            _parts[body.Name] = list;
        }
    }

    /// <summary>
    /// The energy a free rigid body gives up when one spot on it, moving at a given speed straight into
    /// something that does not move, is brought to rest: half the effective mass at that spot times the
    /// speed squared. Hit square on the centre of mass that is all of the body's energy; hit on a corner
    /// it is less, because the rest goes into spinning the body round.
    /// </summary>
    /// <param name="inertia">Moments of inertia about the body's own axes through its centre of mass.</param>
    /// <param name="arm">From the centre of mass to the spot, in those axes.</param>
    /// <param name="normal">The direction of the push on the body, in those axes (unit).</param>
    public static double StopEnergy(double massKg, Vec3 inertia, Vec3 arm, Vec3 normal, double closingMps)
    {
        if (massKg <= 0 || closingMps <= 0) return 0;
        var turn = arm.Cross(normal);
        double inverse = 1 / massKg
            + (inertia.X > 0 ? turn.X * turn.X / inertia.X : 0)
            + (inertia.Y > 0 ? turn.Y * turn.Y / inertia.Y : 0)
            + (inertia.Z > 0 ? turn.Z * turn.Z / inertia.Z : 0);
        return 0.5 * closingMps * closingMps / inverse;
    }

    /// <summary>The material recorded for a part, or for a model imported before materials were recorded, the best guess from its name and colour.</summary>
    public static StructuralMaterial MaterialOf(Part part) =>
        part.Material.Length > 0 ? StructuralMaterial.Named(part.Material) : MaterialEstimator.Guess(part, null).Material;

    /// <summary>
    /// The energy a body can take from a hit at a point (in the body's own frame), joules, and the
    /// material doing most of the work there.
    /// </summary>
    public (double Joules, string Material) CapacityAt(string body, Vec3 pointInBody)
    {
        if (!_parts.TryGetValue(body, out var parts) || parts.Count == 0) return (LeastJ, "");
        double near = 0, whole = 0;
        var byMaterial = new Dictionary<string, double>();
        foreach (var (at, joules, material) in parts)
        {
            double d = (at - pointInBody).Length / ReachM;
            double share = joules * System.Math.Exp(-d * d);
            near += share;
            whole += joules;
            byMaterial[material.Name] = byMaterial.GetValueOrDefault(material.Name) + share + joules * 1e-6;
        }
        // Where no part's centre is close (a long tube hit at its end), fall back on a tenth of the whole body.
        double capacity = System.Math.Max(LeastJ, LoadShare * System.Math.Max(near, whole * 0.1));
        return (capacity, byMaterial.MaxBy(kv => kv.Value).Key);
    }
}

/// <summary>One hit on one part of the robot, as told to the driver.</summary>
/// <param name="Body">The part of the robot that was hit: a mechanism's name, or "chassis" for what is fixed to the frame above the bumpers.</param>
/// <param name="Against">What it hit.</param>
/// <param name="EnergyJ">Energy the part had to take.</param>
/// <param name="CapacityJ">Energy it is estimated to take without bending.</param>
/// <param name="SpeedMps">How fast the two were closing when they met.</param>
/// <param name="Material">What the part is mostly made of where it was hit.</param>
/// <param name="Final">True once the hit is over and the numbers will not grow.</param>
public sealed record ImpactReport(string Body, string Against, double EnergyJ, double CapacityJ, double SpeedMps, string Material, bool Final)
{
    /// <summary>Energy over capacity: 1 is the estimated limit.</summary>
    public double Severity => EnergyJ / CapacityJ;
    /// <summary>1 a hard hit, 2 past the limit.</summary>
    public int Level => Severity >= ImpactTracker.DamageAt ? 2 : Severity >= ImpactTracker.WarnAt ? 1 : 0;
}

/// <summary>
/// Adds up the contacts the physics reports, step by step, into hits: everything one part takes
/// from first touch until it has been clear for a moment is one hit.
/// </summary>
public sealed class ImpactTracker(ImpactModel model)
{
    /// <summary>Severity at which a hit is worth mentioning, and at which damage is likely.</summary>
    public const double WarnAt = 0.5, DamageAt = 1.0;
    /// <summary>A part clear of everything for this long has finished being hit, seconds.</summary>
    public const double QuietSeconds = 0.25;
    /// <summary>Contact slower than this is leaning or rubbing, not a hit, metres per second.</summary>
    public const double SlowestMps = 0.15;

    private sealed class Hit
    {
        public string Against = "";
        public double Energy, Capacity, Speed, Last;
        public string Material = "";
        public int Told;
    }

    private readonly Dictionary<string, Hit> _hits = new(StringComparer.Ordinal);

    /// <summary>Hits past the limit, and hard hits, since the start or the last <see cref="Reset"/>.</summary>
    public int Damaging { get; private set; }
    public int Hard { get; private set; }
    public ImpactReport? Worst { get; private set; }

    public void Reset() { _hits.Clear(); Damaging = Hard = 0; Worst = null; }

    /// <summary>One contact in one physics step.</summary>
    /// <param name="energyJ">The energy the robot has to lose for this spot to stop moving into what it touched (<see cref="ImpactModel.StopEnergy"/>).</param>
    /// <param name="closingMps">How fast the spot was moving into what it touched.</param>
    public void Add(string body, string against, Vec3 pointInBody, double energyJ, double closingMps, double time)
    {
        // A part wedged against something is pressed hard while barely moving, and the physics jitters:
        // that is not being hit. Nothing is damaged by meeting a wall slower than this.
        if (energyJ <= 0 || closingMps < SlowestMps) return;
        if (!_hits.TryGetValue(body, out var hit))
        {
            var (capacity, material) = model.CapacityAt(body, pointInBody);
            _hits[body] = hit = new Hit { Against = against, Capacity = capacity, Material = material };
        }
        // The hit is as hard as its hardest moment, normally the first: while the part is still being stopped the
        // same energy is seen again step after step, growing smaller, and must not be counted twice.
        hit.Energy = System.Math.Max(hit.Energy, energyJ);
        hit.Speed = System.Math.Max(hit.Speed, closingMps);
        hit.Last = time;
    }

    /// <summary>What there is to tell the driver now: a hit that has just become hard or damaging, or one that has just ended.</summary>
    public List<ImpactReport> Step(double time)
    {
        var reports = new List<ImpactReport>();
        foreach (var (body, hit) in _hits.ToList())
        {
            bool over = time - hit.Last > QuietSeconds;
            var report = new ImpactReport(body, hit.Against, hit.Energy, hit.Capacity, hit.Speed, hit.Material, over);
            if (report.Level > hit.Told)
            {
                hit.Told = report.Level;
                if (!over) reports.Add(report);
            }
            if (!over) continue;
            _hits.Remove(body);
            if (hit.Told == 0) continue;
            if (hit.Told == 2) Damaging++; else Hard++;
            if (Worst == null || report.Severity > Worst.Severity) Worst = report;
            reports.Add(report);
        }
        return reports;
    }
}
