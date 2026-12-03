using System.Globalization;
using System.Text.Json;
using System.Text.RegularExpressions;
using ScreamSim.Core.Model;

namespace ScreamSim.Core.Import;

public enum FieldState
{
    /// <summary>Read from the CAD, the robot code or an earlier import, or entered by the user.</summary>
    Known,
    /// <summary>A guess with a stated reason. It does not count until the user confirms it.</summary>
    Suggested,
    /// <summary>Nothing to go on. The user has to say.</summary>
    Needed,
}

public enum FieldKind { Text, Number, Choice, Bool, Vector }

/// <summary>An answer given on the form: the value, and whether it was a suggestion accepted as it stood.</summary>
public sealed record SavedAnswer(string Value, bool Confirmed);

/// <summary>What the importer is told about the game from outside the robot: the field it will play on.</summary>
public sealed record ImportContext(double? PieceDiameterM, double PieceMassKg, double? TargetHeightM, string Source);

/// <summary>One setting on the import form: its value, where the value came from, and whether it still needs the user.</summary>
public sealed class DraftField
{
    public required string Key { get; init; }
    public required string Label { get; init; }
    public FieldKind Kind { get; init; } = FieldKind.Number;
    /// <summary>For a choice: the values, and what each is shown as.</summary>
    public List<(string Value, string Text)> Choices { get; set; } = [];
    public string Value { get; private set; } = "";
    public FieldState State { get; private set; } = FieldState.Needed;
    /// <summary>Where the value came from, in words the form shows beside it.</summary>
    public string Source { get; private set; } = "";
    public string Help { get; set; } = "";
    public string Unit { get; init; } = "";
    /// <summary>For a vector: how many numbers, separated by commas.</summary>
    public int Arity { get; init; } = 3;
    /// <summary>May be left empty: the simulator has a sound fallback that is not a guess about this robot.</summary>
    public bool Optional { get; init; }
    /// <summary>Changing it changes which bodies the robot is made of, so the parts have to be looked at again.</summary>
    public bool Structural { get; init; }

    /// <summary>Still stopping the import: empty, or a suggestion nobody has confirmed.</summary>
    public bool Blocking => State == FieldState.Suggested || (State == FieldState.Needed && !Optional);

    public DraftField Know(string value, string source) { Value = value; State = FieldState.Known; Source = source; return this; }
    public DraftField Know(double value, string source) { Know(Num(value), source); _exact = value; _exactText = Value; return this; }
    // The form shows six decimals; the number read from a file is kept whole behind it.
    private double _exact;
    private string? _exactText;
    public DraftField Suggest(string value, string reason) { Value = value; State = FieldState.Suggested; Source = reason; return this; }
    public DraftField Need(string why = "") { Value = ""; State = FieldState.Needed; Source = why; return this; }

    /// <summary>The user typed or picked a value.</summary>
    public void Enter(string value)
    {
        Value = value.Trim();
        if (Value.Length == 0) { State = FieldState.Needed; Source = ""; }
        else { State = FieldState.Known; Source = "entered here"; }
    }

    /// <summary>The user accepted a suggestion as it stands.</summary>
    public void Confirm()
    {
        if (State != FieldState.Suggested) return;
        State = FieldState.Known;
        Source = "confirmed here (" + Source + ")";
    }

    public bool HasValue => Value.Length > 0;
    public double Number => NumberOrNull ?? throw new FormatException($"{Label}: '{Value}' is not a number.");
    public double? NumberOrNull => Value == _exactText ? _exact : double.TryParse(Value, NumberStyles.Float, CultureInfo.InvariantCulture, out double v) ? v : null;
    public bool Flag => Value == "true";
    /// <summary>The numbers of a vector, or null when it is empty or malformed.</summary>
    public double[]? Vector
    {
        get
        {
            var parts = Value.Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries);
            var numbers = parts.Select(p => double.TryParse(p, NumberStyles.Float, CultureInfo.InvariantCulture, out double v) ? v : double.NaN).ToArray();
            return numbers.Length == Arity && numbers.All(n => !double.IsNaN(n)) ? numbers : null;
        }
    }

    /// <summary>Null when the value is acceptable, otherwise what is wrong with it.</summary>
    public string? Problem()
    {
        if (!HasValue) return null;
        if (Kind == FieldKind.Number && NumberOrNull == null) return "not a number";
        if (Kind == FieldKind.Vector && Vector == null) return $"needs {Arity} numbers separated by commas";
        if (Kind == FieldKind.Choice && Choices.Count > 0 && Choices.All(c => c.Value != Value)) return "not one of the choices";
        return null;
    }

    public static string Num(double v) => Math.Round(v, 6).ToString("0.######", CultureInfo.InvariantCulture);
}

public sealed class DraftSection
{
    public required string Title { get; init; }
    public string Note { get; set; } = "";
    /// <summary>URDF joint this section is about, so the form can show it moving.</summary>
    public string? Joint { get; init; }
    public List<DraftField> Fields { get; } = [];
    /// <summary>Fields the form shows now; the rest do not apply given the other answers.</summary>
    public Func<DraftField, bool> Applies { get; set; } = _ => true;
    public IEnumerable<DraftField> Shown => Fields.Where(Applies);
}

/// <summary>
/// The import form's contents. Built from the CAD export, a scan of the robot code and (when the
/// robot was imported before) its robot.json. Every value says where it came from; anything that
/// none of the three settles is a question for the user, and the import cannot be saved while one
/// is open. Suggestions are questions too: they are filled in but have to be confirmed.
/// </summary>
public sealed class ImportDraft
{
    public const string Fixed = "fixed", Passive = "passive", MotorPrefix = "motor:";

    public List<DraftSection> Sections { get; } = [];
    /// <summary>What was found, for the head of the form.</summary>
    public List<string> Findings { get; } = [];
    public List<string> Warnings { get; } = [];
    /// <summary>Things about the robot itself that no answer on the form can fix, and that would stop the result working.</summary>
    public List<string> Blockers { get; } = [];
    public IReadOnlyList<CandidateInfo> Joints => _joints;

    private readonly UrdfPackage _package;
    private readonly CodeScan? _code;
    private readonly RobotConfig? _previous;
    private readonly List<CandidateInfo> _joints;
    private readonly Dictionary<string, DraftField> _byKey = new(StringComparer.Ordinal);
    private DraftSection _parts = null!;

    private static readonly List<(string, string)> MotorModels =
    [
        ("krakenX60", "Kraken X60"), ("krakenX60FOC", "Kraken X60 with FOC"), ("krakenX44", "Kraken X44"), ("falcon500", "Falcon 500"),
    ];

    public DraftField this[string key] => _byKey[key];
    public DraftField? Find(string key) => _byKey.GetValueOrDefault(key);
    public IEnumerable<DraftField> ShownFields => Sections.SelectMany(s => s.Shown);
    /// <summary>What still stands between the user and saving.</summary>
    public IEnumerable<(DraftSection Section, DraftField Field)> Open =>
        Sections.SelectMany(s => s.Shown.Where(f => f.Blocking || f.Problem() != null).Select(f => (s, f)));
    public bool Ready => !Open.Any() && Blockers.Count == 0;

    private readonly ImportContext? _context;

    private ImportDraft(UrdfPackage package, CodeScan? code, RobotConfig? previous, ImportContext? context)
    {
        _context = context;
        _package = package;
        _code = code;
        _previous = previous;
        _joints = ImportAudit.ListCandidates(package.Urdf);
    }

    public static ImportDraft Create(UrdfPackage package, CodeScan? code, RobotConfig? previous, ImportContext? context = null)
    {
        var draft = new ImportDraft(package, code, previous, context);
        draft.BuildRobot();
        draft.BuildDrivetrain();
        draft.BuildJoints();
        draft.BuildRollers();
        draft.BuildCameras();
        draft.BuildPieces();
        draft._parts = new DraftSection { Title = "Parts" };
        draft.Sections.Add(draft._parts);
        draft.RefreshParts();
        draft.Summarise();
        return draft;
    }

    private DraftField Add(DraftSection section, DraftField field)
    {
        section.Fields.Add(field);
        _byKey[field.Key] = field;
        return field;
    }

    private const string Kept = "kept from robot.json";
    private bool _rectangular;

    // ---------------------------------------------------------------------------------------------

    private void BuildRobot()
    {
        var s = new DraftSection { Title = "Robot" };
        Sections.Add(s);
        var pp = _code?.PathPlanner;

        var name = Add(s, new DraftField { Key = "name", Label = "Name", Kind = FieldKind.Text, Help = "Names the robot's folder." });
        if (_previous != null) name.Know(_previous.Name, Kept);
        else name.Need();

        var mass = Add(s, new DraftField { Key = "massKg", Label = "Mass with battery and bumpers", Unit = "kg", Help = "From the scale. CAD mass is not used: it is rarely complete." });
        if (pp?.MassKg is { } m) mass.Know(Settle(m, _previous?.Chassis.MassKg), pp.Source + Differs(_previous?.Chassis.MassKg, m));
        else if (_previous != null) mass.Know(_previous.Chassis.MassKg, Kept);
        else mass.Need();

        var moi = Add(s, new DraftField { Key = "yawInertia", Label = "Moment of inertia about vertical", Unit = "kg m²" });
        if (pp?.MoiKgM2 is { } i) moi.Know(Settle(i, _previous?.Chassis.YawInertiaKgM2), pp.Source + Differs(_previous?.Chassis.YawInertiaKgM2, i));
        else if (_previous != null) moi.Know(_previous.Chassis.YawInertiaKgM2, Kept);
        else moi.Need("PathPlanner's robot config has one, if the team uses it");

        var forward = Add(s, new DraftField
        {
            Key = "forward", Label = "Front of the robot in CAD", Kind = FieldKind.Choice, Structural = true,
            Choices = [("+x", "+X (red arrow)"), ("-x", "-X"), ("+y", "+Y (green arrow)"), ("-y", "-Y")],
            Help = "Which CAD axis points out of the front of the robot, as the code means front. The preview draws the axes.",
        });
        if (_previous != null) forward.Know(_previous.Chassis.Forward, Kept);
        else forward.Need();

        var deck = Add(s, new DraftField
        {
            Key = "deckHeightM", Label = "Deck height", Unit = "m",
            Help = "Below this the robot is one solid slab with the outline of the frame and bumpers. Use the floor of the hopper if the robot carries pieces inside, otherwise the top of the bumpers.",
        });
        if (_previous != null) deck.Know(_previous.Chassis.DeckHeightM, Kept);
        else deck.Need();

        var bus = Add(s, new DraftField { Key = "canBus", Label = "CAN bus of the drivetrain", Kind = FieldKind.Text, Optional = true, Help = "Empty for the roboRIO's own bus." });
        if (_code?.Swerve?.CanBus is { } b) bus.Know(b, _code.Swerve.Source);
        else if (_previous != null) bus.Know(_previous.CanBus, Kept);
        else bus.Need();
    }

    /// <summary>The value read now, unless the earlier file holds the same number to more digits or written more plainly.</summary>
    private static double Settle(double now, double? previous) =>
        previous is { } p && Math.Abs(p - now) <= 1e-6 * Math.Max(1, Math.Abs(now)) ? p : now;

    private static string Differs(double? previous, double now) =>
        previous is { } p && Math.Abs(p - now) > 1e-6 * Math.Max(1, Math.Abs(now)) ? $"; robot.json had {DraftField.Num(p)}" : "";

    private void BuildDrivetrain()
    {
        var s = new DraftSection { Title = "Swerve drive" };
        Sections.Add(s);
        var sw = _code?.Swerve;
        var pp = _code?.PathPlanner;
        var old = _previous?.Drivetrain;
        if (sw == null) s.Note = _code == null ? "No robot code was given, so nothing here could be read." : "No Phoenix Tuner X swerve constants were found in the code.";

        void Number(string key, string label, string unit, double? fromCode, double? fromOld, string help = "", string codeNote = "")
        {
            var f = Add(s, new DraftField { Key = key, Label = label, Unit = unit, Help = help });
            if (fromCode is { } c) f.Know(Settle(c, fromOld), sw!.Source + codeNote + Differs(fromOld, c));
            else if (fromOld is { } o) f.Know(o, Kept);
            else f.Need();
        }
        string gearNote = sw?.DriveRatio is { } dr && pp?.DriveGearing is { } pg && Math.Abs(dr - pg) > 0.01 ? $"; PathPlanner's settings say {DraftField.Num(pg)}" : "";
        Number("drive.driveRatio", "Drive gear ratio", "", sw?.DriveRatio, old?.DriveRatio, codeNote: gearNote);
        Number("drive.steerRatio", "Steer gear ratio", "", sw?.SteerRatio, old?.SteerRatio);
        Number("drive.couplingRatio", "Coupling ratio", "", sw?.CouplingRatio, old?.CouplingRatio, "Drive rotor turns per turn of the module.");
        Number("drive.wheelRadiusM", "Wheel radius", "m", sw?.WheelRadiusM, old?.WheelRadiusM);
        Number("drive.gyro", "Pigeon 2 CAN ID", "", sw?.PigeonId, old?.Gyro?.Can);

        var motor = Add(s, new DraftField { Key = "drive.driveMotor", Label = "Drive motor", Kind = FieldKind.Choice, Choices = MotorModels, Help = "The code says TalonFX, which does not tell a Kraken from a Falcon." });
        if (pp?.DriveMotorType is { } t && MotorModels.Any(mm => mm.Item1.Equals(t, StringComparison.OrdinalIgnoreCase)))
            motor.Know(MotorModels.First(mm => mm.Item1.Equals(t, StringComparison.OrdinalIgnoreCase)).Item1, pp.Source);
        else if (old != null) motor.Know(old.DriveMotor, Kept);
        else motor.Need();
        var steer = Add(s, new DraftField { Key = "drive.steerMotor", Label = "Steer motor", Kind = FieldKind.Choice, Choices = MotorModels });
        if (old != null) steer.Know(old.SteerMotor, Kept);
        else steer.Need();

        var grip = Add(s, new DraftField { Key = "drive.wheelFriction", Label = "Tread grip on carpet (coefficient of friction)", Help = "Sets how hard the robot can accelerate before the wheels slip." });
        if (pp?.WheelCof is { } cof) grip.Know(Settle(cof, old?.WheelFriction), pp.Source + Differs(old?.WheelFriction, cof));
        else if (old != null) grip.Know(old.WheelFriction, Kept);
        else grip.Need();

        // Modules at the corners of a rectangle about the centre, as nearly every swerve is, are two numbers:
        // wheelbase and track width. Only a layout that is not gets a position for each module.
        static (double Wheelbase, double Track)? Rectangle(IEnumerable<(string Name, double X, double Y)> modules)
        {
            var m = modules.ToDictionary(x => x.Name);
            if (m.Count != 4 || !new[] { "fl", "fr", "bl", "br" }.All(m.ContainsKey)) return null;
            double x = m["fl"].X, y = m["fl"].Y;
            bool same = Math.Abs(m["fr"].X - x) < 1e-4 && Math.Abs(m["fr"].Y + y) < 1e-4 && Math.Abs(m["bl"].X + x) < 1e-4 && Math.Abs(m["bl"].Y - y) < 1e-4 &&
                        Math.Abs(m["br"].X + x) < 1e-4 && Math.Abs(m["br"].Y + y) < 1e-4;
            return same && x > 0 && y > 0 ? (2 * x, 2 * y) : null;
        }
        var codeLayout = sw is { Modules.Count: 4 } ? Rectangle(sw.Modules.Select(m => (m.Name, m.XM, m.YM))) : null;
        var oldLayout = old is { Modules.Count: 4 } ? Rectangle(old.Modules.Select(m => (m.Name, m.PositionM[0], m.PositionM[1]))) : null;
        _rectangular = codeLayout != null || (sw is not { Modules.Count: 4 } && (oldLayout != null || old is not { Modules.Count: 4 }));
        if (_rectangular)
        {
            Number("drive.wheelbaseM", "Wheelbase: front to back between module centres", "m", codeLayout?.Wheelbase, oldLayout?.Wheelbase, "As the swerve generator and PathPlanner ask for it.");
            Number("drive.trackwidthM", "Track width: left to right between module centres", "m", codeLayout?.Track, oldLayout?.Track);
        }
        foreach (var (key, label) in new[] { ("fl", "Front left"), ("fr", "Front right"), ("bl", "Back left"), ("br", "Back right") })
        {
            var code = sw?.Modules.FirstOrDefault(m => m.Name == key);
            var was = old?.Modules.FirstOrDefault(m => m.Name == key);
            if (!_rectangular)
            {
                Number($"drive.{key}.x", $"{label}: x", "m", code?.XM, was?.PositionM[0], "Forward of the robot's centre.");
                Number($"drive.{key}.y", $"{label}: y", "m", code?.YM, was?.PositionM[1], "Left of the robot's centre.");
            }
            Number($"drive.{key}.drive", $"{label}: drive motor CAN ID", "", code?.Drive, was?.Drive);
            Number($"drive.{key}.steer", $"{label}: steer motor CAN ID", "", code?.Steer, was?.Steer);
            Number($"drive.{key}.encoder", $"{label}: CANcoder ID", "", code?.Encoder, was?.Encoder);
        }
    }

    /// <summary>Motor groups to offer: the ones in the code, or failing that the ones an earlier import recorded.</summary>
    private List<CodeMotorGroup> Groups()
    {
        if (_code != null) return _code.Groups;
        if (_previous == null) return [];
        return _previous.Mechanisms.Select(m => new CodeMotorGroup { Name = m.Name, Source = "robot.json", Motors = m.Motors, Opposed = m.Opposed })
            .Concat(_previous.Rollers.Select(r => new CodeMotorGroup { Name = r.Name, Source = "robot.json", Motors = r.Motors, Opposed = r.Opposed })).ToList();
    }

    private static string GroupText(CodeMotorGroup g) =>
        $"{g.Name} (CAN {string.Join(", ", g.Motors)}; {g.Source})";

    /// <summary>The group an earlier answer names, matched by its leader's CAN ID so that renaming a class does not lose it.</summary>
    private CodeMotorGroup? GroupFor(List<int> motors) =>
        motors.Count == 0 ? null : Groups().FirstOrDefault(g => g.Motors.Count > 0 && g.Motors[0] == motors[0]);

    private void BuildJoints()
    {
        var groups = Groups();
        foreach (var j in _joints)
        {
            if (j.Empty)
            {
                Findings.Add($"Joint {j.Joint} carries no geometry (the cut twin of another joint) and is left fixed.");
                continue;
            }
            bool slides = j.Type == UrdfJointType.Prismatic;
            string range = slides ? $"{j.Lower * 1000:F0} to {j.Upper * 1000:F0} mm" : $"{j.Lower * 180 / Math.PI:F0}° to {j.Upper * 180 / Math.PI:F0}°";
            string lowerText = slides ? $"{j.Lower * 1000:F0} mm" : $"{j.Lower * 180 / Math.PI:F0}°", upperText = slides ? $"{j.Upper * 1000:F0} mm" : $"{j.Upper * 180 / Math.PI:F0}°";
            // A joint with no stops has no ends to name: its two directions are told apart from above.
            if (j.Unlimited) (lowerText, upperText) = j.AxisUp >= 0 ? ("clockwise seen from above", "anticlockwise seen from above") : ("anticlockwise seen from above", "clockwise seen from above");
            var s = new DraftSection
            {
                Title = $"Joint {j.Joint}",
                Joint = j.Joint,
                Note = (j.Unlimited ? $"Turns about an upright axis with no stops, as a turret does (and as a wheel or a module's steering does); carries {j.PartCount} parts." : $"{(slides ? "Slides" : "Turns")} {range}; carries {j.PartCount} parts.") +
                       (j.DefaultName ? " The name is Onshape's default and can renumber when the CAD changes: name the mate and answers here will carry over." : ""),
            };
            Sections.Add(s);
            string k = "joint." + j.Joint + ".";

            var role = Add(s, new DraftField
            {
                Key = k + "role", Label = "What moves it", Kind = FieldKind.Choice, Structural = true,
                Choices = [(Fixed, "Nothing: treat it as fixed"), (Passive, "No motor: it moves by itself (a hook, a flap)"), .. groups.Select(g => (MotorPrefix + g.Name, GroupText(g)))],
                Help = "The preview can run the joint through its range to show which one this is.",
            });
            var wasMechanism = _previous?.Mechanisms.FirstOrDefault(m => m.Joint == j.Joint);
            string? wasPassive = _previous?.Import.PassiveJoints.GetValueOrDefault(j.Joint);
            if (wasMechanism != null && GroupFor(wasMechanism.Motors) is { } keptGroup) role.Know(MotorPrefix + keptGroup.Name, Kept);
            else if (wasPassive != null) role.Know(Passive, Kept);
            else if (_previous?.Import.FixedJoints.Contains(j.Joint) == true) role.Know(Fixed, Kept);
            else
            {
                // Suggest a group only when the parts' names point at exactly one.
                var hits = groups.Where(g => NameHits(j.Joint, g.Name) > 0).ToList();
                if (hits.Count == 1) role.Suggest(MotorPrefix + hits[0].Name, $"{NameHits(j.Joint, hits[0].Name)} of its parts have '{Words(hits[0].Name)[0]}' in their names");
                else if (j.Unlimited) role.Suggest(Fixed, "most joints with no stops are not mechanisms; pick its motors if this is a turret");
                else role.Need();
            }

            var name = Add(s, new DraftField { Key = k + "name", Label = "Name", Kind = FieldKind.Text, Help = "What the simulator calls this part." });
            if (wasMechanism != null) name.Know(wasMechanism.Name, Kept);
            else if (wasPassive != null) name.Know(wasPassive, Kept);
            else name.Need();

            // A part with no motor: which way it goes when let go, and what else it is tied to. From those
            // two the importer works out its motion, by finding how far it can get at each position of the
            // mechanism before the CAD's geometry stops it.
            var wasFold = wasPassive == null ? null : _previous!.Passives.FirstOrDefault(p => p.Name == wasPassive);
            var rests = Add(s, new DraftField
            {
                Key = k + "rests", Label = "Left to itself it goes to", Kind = FieldKind.Choice, Choices = [("lower", lowerText), ("upper", upperText)],
                Help = "The end a spring or its own weight takes it to. From there the importer finds where the rest of the robot stops it.",
            });
            if (wasFold?.RestsToward.ToLowerInvariant() is "lower" or "upper") rests.Know(wasFold.RestsToward.ToLowerInvariant(), Kept);
            else if (wasFold?.Points.Length > 0) rests.Know(wasFold.Points.OrderBy(p => Math.Abs(p[1] - j.Upper)).First()[1] is var end && Math.Abs(end - j.Upper) < Math.Abs(end - j.Lower) ? "upper" : "lower", "robot.json gives its motion by hand, which is kept");
            var tied = Add(s, new DraftField
            {
                Key = k + "movesWith", Label = "Tied to another part without a motor", Kind = FieldKind.Choice, Optional = true, Choices = [("", "No")],
                Help = "Two hooks on one shaft move as one, but the export cuts the loop and shows them as separate joints.",
            });
            if (wasFold != null)
            {
                string other = _previous!.Import.PassiveJoints.FirstOrDefault(p => p.Value == wasFold.MovesWith).Key ?? "";
                tied.Know(other, Kept);
                if (other.Length == 0) tied.Need();
            }

            var model = Add(s, new DraftField { Key = k + "motor", Label = "Motor", Kind = FieldKind.Choice, Choices = MotorModels, Help = "The code says TalonFX, which does not tell a Kraken from a Falcon." });
            if (wasMechanism != null) model.Know(wasMechanism.Motor, Kept); else model.Need();

            Add(s, new DraftField
            {
                Key = k + "ratio", Label = slides ? "Gear ratio: rotor turns per turn of the drum" : "Gear ratio: rotor turns per turn of the joint",
            });
            if (slides)
                Add(s, new DraftField { Key = k + "drumRadiusM", Label = "Drum or pulley radius", Unit = "m", Help = "Travel per turn of the drum is 2π times this." });

            var zero = Add(s, new DraftField
            {
                Key = k + "zeroAt", Label = "Where the mechanism is when the motor reads zero", Kind = FieldKind.Choice,
                Choices = j.Unlimited ? [("lower", "Where the CAD draws it")] : [("lower", $"At {lowerText}"), ("upper", $"At {upperText}")],
                Help = "Where it sits when the robot is switched on. The preview can show each end.",
            });
            if (j.Unlimited) zero.Know("lower", "a joint with no stops has no ends; draw it in the CAD where the code calls zero");
            else if (wasMechanism != null) zero.Know(wasMechanism.RotorZeroAt.ToLowerInvariant(), Kept); else zero.Need();

            var toward = Add(s, new DraftField
            {
                Key = k + "positive", Label = "Positive motor rotation moves it toward", Kind = FieldKind.Choice,
                Choices = [("upper", upperText), ("lower", lowerText)],
            });
            if (wasMechanism != null) toward.Know(wasMechanism.Invert ? "lower" : "upper", Kept); else toward.Need();

            var moving = Add(s, new DraftField { Key = k + "movingMassKg", Label = "Mass that moves with it", Unit = "kg", Optional = true, Help = "Left empty, the importer estimates it from the CAD's volumes." });
            if (wasMechanism?.MovingMassKg is { } mm) moving.Know(mm, Kept);

            Add(s, new DraftField { Key = k + "statorLimitA", Label = "Stator current limit", Unit = "A", Optional = true, Help = "Left empty, the limit the robot code applies is the only one." });

            s.Applies = f =>
            {
                if (f == role) return true;
                if (role.Value == Fixed || !role.HasValue) return false;
                if (role.Value == Passive) return f == name || f == rests || f == tied;
                return f != rests && f != tied;
            };
            FillFromGroup(j.Joint);
        }
    }

    /// <summary>Fills the values that depend on which motors drive a joint. Called again whenever that answer changes.</summary>
    public void FillFromGroup(string joint)
    {
        string k = "joint." + joint + ".";
        var role = this[k + "role"];
        if (!role.Value.StartsWith(MotorPrefix, StringComparison.Ordinal)) return;
        var group = Groups().FirstOrDefault(g => MotorPrefix + g.Name == role.Value);
        if (group == null) return;
        var was = _previous?.Mechanisms.FirstOrDefault(m => m.Joint == joint);
        if (was != null && GroupFor(was.Motors) != group) was = null;

        var name = this[k + "name"];
        if (!name.HasValue || name.Source != Kept && name.Source != "entered here") name.Know(was?.Name ?? group.Name, was != null ? Kept : "named after the code");

        var ratio = this[k + "ratio"];
        if (ratio.Source != "entered here")
        {
            if (group.SensorToMechanismRatio is { } r) ratio.Know(Settle(r, was?.Ratio), $"SensorToMechanismRatio in {group.Source.Split(':')[0]}" + Differs(was?.Ratio, r));
            else if (was != null) ratio.Know(was.Ratio, Kept);
            else
            {
                string hint = group.ForwardSoftLimit is { } hi && group.ReverseSoftLimit is { } lo
                    ? $"the code sets no SensorToMechanismRatio; its soft limits span {DraftField.Num(hi - lo)} rotor turns" : "the code sets no SensorToMechanismRatio";
                ratio.Need(hint);
            }
        }
        if (Find(k + "drumRadiusM") is { } drum && drum.Source != "entered here")
        {
            if (was?.DrumRadiusM is { } d) drum.Know(d, Kept);
            else if (group.PulleyDiameterM is { } dia) drum.Suggest(DraftField.Num(dia / 2), $"{group.PulleySource} converts turns to distance with a diameter of {DraftField.Num(dia / 0.0254)} in");
            else drum.Need();
        }
        var limit = this[k + "statorLimitA"];
        if (limit.Source != "entered here")
        {
            if (was?.StatorLimitA is { } sl) limit.Know(sl, Kept);
            else limit.Need(group.StatorLimitA is { } codeLimit ? $"the code already limits it to {DraftField.Num(codeLimit)} A" : "");
        }
    }

    private static List<string> Words(string name) =>
        Regex.Matches(name, @"[A-Z]?[a-z]+|[A-Z]+(?![a-z])|\d+").Select(m => m.Value.ToLowerInvariant()).Where(w => w.Length >= 4).ToList();

    /// <summary>How many parts beyond a joint have the group's first word in their name.</summary>
    private int NameHits(string joint, string group)
    {
        var words = Words(group);
        if (words.Count == 0) return 0;
        var urdf = _package.Urdf;
        var classes = JointClassifier.Classify(urdf);
        int hits = 0;
        var stack = new Stack<string>();
        stack.Push(urdf.Joints.First(x => x.Name == joint).Child);
        while (stack.Count > 0)
        {
            string link = stack.Pop();
            if (urdf.Links[link].Visuals.Count > 0 && link.Contains(words[0], StringComparison.OrdinalIgnoreCase)) hits++;
            foreach (var c in urdf.ChildrenOf(link))
                if (classes[c.Name] != JointClass.LoopClosureStub) stack.Push(c.Child);
        }
        return hits;
    }

    private IEnumerable<CodeMotorGroup> UnassignedGroups()
    {
        var used = _joints.Select(j => Find("joint." + j.Joint + ".role")?.Value).ToHashSet();
        return Groups().Where(g => !used.Contains(MotorPrefix + g.Name));
    }

    private void BuildRollers()
    {
        var s = new DraftSection
        {
            Title = "Motors with no joint",
            Note = "Motors in the code that drive none of the joints above are rollers and flywheels: they spin, and nothing in the CAD moves with them.",
        };
        Sections.Add(s);
        foreach (var g in Groups())
        {
            string k = "roller." + g.Name + ".";
            var was = _previous?.Rollers.FirstOrDefault(r => r.Motors.Count > 0 && r.Motors[0] == g.Motors[0]);
            var name = Add(s, new DraftField { Key = k + "name", Label = $"CAN {string.Join(", ", g.Motors)}: name", Kind = FieldKind.Text });
            name.Know(was?.Name ?? g.Name, was != null ? Kept : $"named after the code ({g.Source})");
            var model = Add(s, new DraftField { Key = k + "motor", Label = $"{g.Name}: motor", Kind = FieldKind.Choice, Choices = MotorModels });
            if (was != null) model.Know(was.Motor, Kept); else model.Need();
            var ratio = Add(s, new DraftField { Key = k + "ratio", Label = $"{g.Name}: rotor turns per roller turn" });
            if (g.SensorToMechanismRatio is { } r) ratio.Know(r, $"SensorToMechanismRatio in {g.Source.Split(':')[0]}");
            else if (was != null) ratio.Know(was.Ratio, Kept);
            else ratio.Need();
            var inertia = Add(s, new DraftField { Key = k + "inertia", Label = $"{g.Name}: inertia of what it spins", Unit = "kg m²", Help = "Sets how quickly it spins up. A flywheel's matters; an intake roller's hardly does." });
            if (was != null) inertia.Know(was.InertiaKgM2, Kept);
            else inertia.Suggest("0.0005", "about right for a light roller; a flywheel needs its own figure");
        }
        s.Applies = f => UnassignedGroups().Any(g => f.Key.StartsWith("roller." + g.Name + ".", StringComparison.Ordinal));
    }

    private void BuildCameras()
    {
        var s = new DraftSection { Title = "Limelights" };
        Sections.Add(s);
        var names = (_code?.Cameras.Select(c => (c.Name, Source: c.Source)) ?? []).ToList();
        foreach (var c in _previous?.Cameras ?? [])
            if (names.All(n => n.Name != c.Name)) names.Add((c.Name, "robot.json"));
        if (names.Count == 0) { s.Note = "The code names no Limelight."; return; }

        // Where the CAD has Limelights, to help the user tell the cameras apart. Not used as an answer.
        var inCad = _package.Urdf.Links.Keys.Where(l => l.Contains("limelight", StringComparison.OrdinalIgnoreCase) && _package.Urdf.Links[l].Visuals.Count > 0).ToList();
        if (inCad.Count > 0) s.Note = $"The CAD has {inCad.Count} part{(inCad.Count == 1 ? "" : "s")} named after a Limelight ({string.Join(", ", inCad.Take(4))}), but nothing says which camera is which or where its lens points.";

        foreach (var (cam, source) in names)
        {
            string k = "camera." + cam + ".";
            var was = _previous?.Cameras.FirstOrDefault(c => c.Name == cam);
            var use = Add(s, new DraftField { Key = k + "use", Label = $"{cam}: on the robot", Kind = FieldKind.Bool, Help = "Untick a name the code mentions but the robot does not carry." });
            if (was != null) use.Know("true", Kept);
            else if (_previous != null && _previous.Cameras.Count > 0) use.Suggest("false", $"named in {source} but not in robot.json");
            else use.Suggest("true", $"named in {source}");
            foreach (var (key, label, unit, value) in new[]
            {
                ("x", "forward of centre", "m", was?.PoseM[0]), ("y", "left of centre", "m", was?.PoseM[1]), ("z", "above the floor", "m", was?.PoseM[2]),
                ("pitch", "tilted up", "°", was?.RpyDeg.ElementAtOrDefault(1)), ("yaw", "turned left of straight ahead", "°", was?.RpyDeg.ElementAtOrDefault(2)),
            })
            {
                var f = Add(s, new DraftField { Key = k + key, Label = $"{cam}: {label}", Unit = unit });
                if (value is { } v && was != null) f.Know(v, Kept);
                else if (_code?.CameraPoses.TryGetValue(cam, out var pose) == true)
                    f.Know(Math.Round(key switch { "x" => pose.X, "y" => pose.Y, "z" => pose.Z, "pitch" => pose.PitchUpDeg, _ => pose.YawDeg }, 4), "the Pose3d beside its name at " + pose.Source);
                else f.Need();
            }
            var mount = Add(s, new DraftField
            {
                Key = k + "mount", Label = $"{cam}: it rides on", Kind = FieldKind.Choice, Optional = true, Choices = [("", "The chassis: it does not move")],
                Help = "For a camera on a turret or an arm. The position above is then where it is with that mechanism as the CAD draws it.",
            });
            if (was?.Mount is { Length: > 0 } rides && _previous!.Mechanisms.FirstOrDefault(m => m.Name == rides) is { } carrier) mount.Know(carrier.Joint, Kept);
            else mount.Need();
        }
        s.Applies = f =>
        {
            if (f.Key.EndsWith(".use", StringComparison.Ordinal)) return true;
            string cam = f.Key[..f.Key.LastIndexOf('.')];
            return this[cam + ".use"].Flag;
        };
    }

    // ---------------------------------------------------------------------------------------------

    /// <summary>The joints that stay movable under the present answers: URDF joint to body name.</summary>
    public Dictionary<string, string> MovingJoints()
    {
        var moving = new Dictionary<string, string>(StringComparer.Ordinal);
        foreach (var j in _joints.Where(j => !j.Empty))
        {
            string role = this["joint." + j.Joint + ".role"].Value;
            if (role is Fixed or "") continue;
            string name = this["joint." + j.Joint + ".name"].Value;
            moving[j.Joint] = name.Length > 0 ? name : j.Joint;
        }
        return moving;
    }

    /// <summary>
    /// Looks at the parts again under the present answers: halves of a mechanism the export left
    /// behind, and parts that sit far from the rest. Earlier answers to the same questions are kept.
    /// </summary>
    public void RefreshParts()
    {
        var answered = _parts.Fields.ToDictionary(f => f.Key);
        foreach (var f in _parts.Fields) _byKey.Remove(f.Key);
        _parts.Fields.Clear();

        var options = new ReduceOptions { RootPose = ReduceOptions.RootPoseFor(Find("forward")?.Value ?? "+x") };
        foreach (var (joint, body) in MovingJoints()) options.Mechanisms[joint] = body;
        var model = ModelReducer.Reduce(_package.Urdf, options);

        DraftField Carry(DraftField fresh) => Add(_parts, answered.TryGetValue(fresh.Key, out var old) && old.State == FieldState.Known ? old : fresh);

        foreach (var r in ModelReducer.SuggestReassignments(_package.Urdf, model))
        {
            var f = new DraftField
            {
                Key = $"reassign.{r.Link}.{r.Body}", Label = $"Move '{r.Link}' and what is fastened to it onto {r.Body}", Kind = FieldKind.Bool, Structural = true,
                Help = "A two-sided mechanism whose second side is fastened to the chassis through its bearing moves on one side only.",
            };
            bool was = _previous?.Import.Reassign.Any(x => x.Link == r.Link && x.Body == r.Body) == true;
            if (was) f.Know("true", Kept);
            else f.Suggest("true", $"its mirror part moves with {r.Body}, but the export left this one on another body");
            Carry(f);
        }
        foreach (var x in _previous?.Import.Reassign ?? [])
            if (!_byKey.ContainsKey($"reassign.{x.Link}.{x.Body}") && model.Bodies.Any(b => b.Name == x.Body) && _package.Urdf.Links.ContainsKey(x.Link))
                Carry(new DraftField { Key = $"reassign.{x.Link}.{x.Body}", Label = $"Move '{x.Link}' and what is fastened to it onto {x.Body}", Kind = FieldKind.Bool, Structural = true }.Know("true", Kept));

        // Where each driven joint's axis is, for the ones that turn about a line across the robot.
        _axes.Clear();
        _turnAxes.Clear();
        foreach (var (joint, bodyName) in MovingJoints())
        {
            var body = model.Bodies.FirstOrDefault(b => b.Name == bodyName);
            if (body is not { JointType: BodyJointType.Revolute }) continue;
            var pose = model.ZeroPoseInChassis(bodyName);
            var along = pose.Rotate(body.Axis).Normalized();
            if (Math.Abs(along.Y) > 0.95) _axes[joint] = (pose.T.X, pose.T.Z, Math.Sign(along.Y));
            if (Math.Abs(along.Z) > 0.95) _turnAxes[joint] = (pose.T.X, pose.T.Y, Math.Sign(along.Z));
        }
        // What a camera can ride on: any joint a motor drives.
        var carriers = _joints.Where(j => !j.Empty && this["joint." + j.Joint + ".role"].Value.StartsWith(MotorPrefix, StringComparison.Ordinal)).Select(j => (j.Joint, MovingJoints()[j.Joint])).ToList();
        foreach (var mount in _byKey.Values.Where(f => f.Key.StartsWith("camera.", StringComparison.Ordinal) && f.Key.EndsWith(".mount", StringComparison.Ordinal)))
        {
            mount.Choices = [("", "The chassis: it does not move"), .. carriers];
            if (mount.Problem() != null) mount.Need();
        }
        RefreshPassives(model);
        RefreshPieces();
        SuggestFromCad(model);

        // Strays: geometry far from the rest of its body, such as a part left floating in the assembly.
        var keptPatterns = _previous?.Import.ExcludeLinks ?? [];
        var keptRegex = keptPatterns.Select(p => new Regex(p, RegexOptions.IgnoreCase | RegexOptions.CultureInvariant)).ToList();
        var audit = ImportAudit.Build(_package, model);
        foreach (string warning in audit.Warnings)
        {
            var m = Regex.Match(warning, @"^Part '([^']+)' sits ([\d.]+) m from the rest of '([^']+)'");
            if (!m.Success) continue;
            string link = m.Groups[1].Value;
            var f = new DraftField { Key = "exclude." + link, Label = $"Leave out '{link}'", Kind = FieldKind.Bool, Structural = true };
            if (keptRegex.Any(r => r.IsMatch(link))) f.Know("true", Kept);
            else f.Suggest("true", $"it sits {m.Groups[2].Value} m from the rest of the {m.Groups[3].Value}");
            Carry(f);
        }
        // Game pieces left in the assembly for show are not part of the robot. Solid, they would fill the hopper.
        foreach (var mesh in model.Bodies.SelectMany(b => b.Parts).Where(p => GamePiece().IsMatch(p.MeshFile) || GamePiece().IsMatch(p.Link)).GroupBy(p => Path.GetFileNameWithoutExtension(p.MeshFile)))
        {
            var f = new DraftField { Key = "exclude-mesh." + mesh.Key, Label = $"Leave out {mesh.Count()} part{(mesh.Count() == 1 ? "" : "s")} drawn from '{mesh.Key}'", Kind = FieldKind.Bool, Structural = true };
            if (keptRegex.Any(r => r.IsMatch(mesh.Key))) f.Know("true", Kept);
            else f.Suggest("true", "by its name it is a game piece placed in the CAD, not part of the robot");
            Carry(f);
        }
        _parts.Note = _parts.Fields.Count == 0 ? "Nothing looks out of place." : "";
    }

    // ---------------------------------------------------------------------------------------------
    // Game pieces

    private bool _piecesKept;
    private readonly Dictionary<string, (double X, double Z, double Along)> _axes = [];
    private readonly Dictionary<string, (double X, double Y, double Up)> _turnAxes = [];
    private DraftSection _pieces = null!;
    private PieceStudy? _study;
    private string? _studyKey;

    private void BuildPieces()
    {
        var s = _pieces = new DraftSection { Title = "Game pieces" };
        Sections.Add(s);
        var diameter = Add(s, new DraftField { Key = "pieces.diameter", Label = "Game piece diameter", Unit = "m", Optional = true, Structural = true, Help = "With this the importer generates the inside of the hopper: whatever a piece of this size cannot get into is solid." });
        if (_previous?.Collision.PieceDiameterM is { } was) diameter.Know(was, Kept);
        else if (_context?.PieceDiameterM is { } d) diameter.Know(d, _context.Source);
        else diameter.Need();

        if (_previous != null && (_previous.Hopper.Capacity > 1 || _previous.Intakes.Count > 0 || _previous.Shooters.Count > 0))
        {
            _piecesKept = true;
            s.Note = $"Kept from robot.json as they are: a hopper for {_previous.Hopper.Capacity}, {_previous.Intakes.Count} intake zone(s), {_previous.Conveyors.Count} conveyor(s) and {_previous.Shooters.Count} shooter lane(s). Change them there.";
            return;
        }

        Add(s, new DraftField { Key = "pieces.carries", Label = "The robot carries game pieces inside", Kind = FieldKind.Bool, Structural = true }).Need();
        Add(s, new DraftField { Key = "hopper.center", Label = "Hopper: centre of the space pieces sit in", Kind = FieldKind.Vector, Unit = "m", Help = "x forward, y left, z up. A piece whose centre is in this box counts as held." }).Need("being worked out from the CAD");
        Add(s, new DraftField { Key = "hopper.size", Label = "Hopper: size of that space", Kind = FieldKind.Vector, Unit = "m" }).Need("being worked out from the CAD");
        Add(s, new DraftField { Key = "hopper.capacity", Label = "Hopper: most pieces it takes" }).Need();
        Add(s, new DraftField { Key = "hopper.preload", Label = "Hopper: pieces in it at the start", Help = "What the game lets a robot start with." }).Need();

        Add(s, new DraftField { Key = "intake.roller", Label = "Intake: the motors that pull pieces in", Kind = FieldKind.Choice, Structural = true, Choices = [("", "None: it has no floor intake")] }).Need();
        Add(s, new DraftField { Key = "intake.center", Label = "Intake: centre of the zone where it takes pieces off the floor", Kind = FieldKind.Vector, Unit = "m" }).Need();
        Add(s, new DraftField { Key = "intake.size", Label = "Intake: size of that zone", Kind = FieldKind.Vector, Unit = "m" }).Need();
        Add(s, new DraftField { Key = "intake.direction", Label = "Intake: it collects when the motor runs", Kind = FieldKind.Choice, Choices = [("forward", "Forward (positive voltage)"), ("backward", "Backward (negative voltage)")] }).Need();
        Add(s, new DraftField { Key = "intake.mechanism", Label = "Intake: it only collects while this is deployed", Kind = FieldKind.Choice, Structural = true, Choices = [("", "Nothing: it always can")] }).Need();
        Add(s, new DraftField { Key = "intake.at", Label = "Intake: deployed is", Kind = FieldKind.Choice, Choices = [("lower", "the lower end of its travel"), ("upper", "the upper end of its travel")] }).Need();
        Add(s, new DraftField { Key = "intake.deliver", Label = "Intake: where it lets go of a piece inside (x forward, z up)", Kind = FieldKind.Vector, Arity = 2, Unit = "m" }).Need();

        Add(s, new DraftField { Key = "shooter.flywheel", Label = "Shooter: the flywheel motors", Kind = FieldKind.Choice, Structural = true, Choices = [("", "None: it does not shoot")] }).Need();
        Add(s, new DraftField { Key = "shooter.feeder", Label = "Shooter: the motors that feed it", Kind = FieldKind.Choice, Structural = true }).Need();
        Add(s, new DraftField { Key = "shooter.wheelRadiusM", Label = "Shooter: flywheel radius", Unit = "m", Structural = true }).Need();
        Add(s, new DraftField { Key = "shooter.exit", Label = "Shooter: where a piece leaves it", Kind = FieldKind.Vector, Unit = "m", Structural = true, Help = "x forward, y left, z up from the floor. The preview marks the point." }).Need();
        Add(s, new DraftField { Key = "shooter.direction", Label = "Shooter: it throws", Kind = FieldKind.Choice, Structural = true, Choices = [("0", "Forward, out over the front"), ("180", "Backward, out over the rear")] }).Need();
        Add(s, new DraftField { Key = "shooter.width", Label = "Shooter: width of its opening", Unit = "m", Structural = true, Help = "One piece's width for a single lane. A full-width drum takes pieces anywhere across it and can throw several at once." }).Need();
        Add(s, new DraftField { Key = "shooter.hood", Label = "Shooter: a mechanism that changes the launch angle", Kind = FieldKind.Choice, Structural = true, Choices = [("", "None: the angle is fixed")] }).Need();
        Add(s, new DraftField { Key = "shooter.turret", Label = "Shooter: a turret that turns the whole shooter", Kind = FieldKind.Choice, Structural = true, Optional = true, Choices = [("", "None: it is fixed to the chassis")], Help = "The direction above is then the way it throws with the turret where the CAD draws it." }).Need();
        Add(s, new DraftField { Key = "shooter.spin", Label = "Shooter: the piece is driven by", Kind = FieldKind.Choice, Structural = true, Choices = [("1", "One wheel against a fixed hood (backspin)"), ("0", "Wheels on both sides (no spin)")] }).Need();
        Add(s, new DraftField { Key = "shooter.launchAngleDeg", Label = "Shooter: launch angle above level", Unit = "°" }).Need();
        Add(s, new DraftField { Key = "shooter.efficiency", Label = "Shooter: piece speed as a fraction of wheel surface speed" }).Need();
        Add(s, new DraftField { Key = "shooter.feedCenter", Label = "Shooter: centre of the feeder's mouth", Kind = FieldKind.Vector, Unit = "m", Help = "A held piece whose centre is in this box is taken while the feeder turns." }).Need();
        Add(s, new DraftField { Key = "shooter.feedSize", Label = "Shooter: size of the feeder's mouth", Kind = FieldKind.Vector, Unit = "m" }).Need();
        Add(s, new DraftField { Key = "conveyor.metersPerRev", Label = "Feeder: how far it carries a piece along the hopper floor per turn of its motor", Unit = "m", Help = "Circumference of the roller or pulley, divided by its gearing." }).Need();

        s.Applies = f =>
        {
            if (f.Key is "pieces.diameter" or "pieces.carries") return true;
            if (!this["pieces.carries"].Flag) return false;
            if (f.Key.StartsWith("hopper.") || f.Key is "intake.roller" or "shooter.flywheel") return true;
            if (f.Key.StartsWith("intake.")) return this["intake.roller"].HasValue && (f.Key != "intake.at" || this["intake.mechanism"].HasValue);
            return this["shooter.flywheel"].HasValue;
        };
    }

    private string StudyKeyNow() =>
        string.Join("|", MovingJoints().OrderBy(m => m.Key).Select(m => m.Key + "=" + m.Value)) + "|" + Find("forward")?.Value + "|" + Find("deckHeightM")?.Value + "|" + Find("pieces.diameter")?.Value;

    /// <summary>True when the CAD has to be looked at (again) for where pieces go. It takes about ten seconds, so the form does it in the background.</summary>
    public bool PieceStudyDue =>
        !_piecesKept && Find("pieces.carries")?.Flag == true && this["pieces.diameter"].NumberOrNull is > 0 && this["deckHeightM"].NumberOrNull != null && this["forward"].HasValue && _studyKey != StudyKeyNow();

    /// <summary>The study as a job that can run on another thread with its own copy of the export. Give its result to <see cref="ApplyPieceStudy"/>.</summary>
    public Func<UrdfPackage, PieceStudy?> PlanPieceStudy(out string key)
    {
        key = StudyKeyNow();
        var options = new ReduceOptions { RootPose = ReduceOptions.RootPoseFor(this["forward"].Value) };
        var moving = MovingJoints();
        foreach (var (joint, body) in moving) options.Mechanisms[joint] = body;
        // The same parts moved and left out as the import itself will, so far as those questions stand now.
        options.Reassignments.AddRange(_parts.Fields.Where(f => f.Key.StartsWith("reassign.", StringComparison.Ordinal) && f.Flag)
            .Select(f => { string[] p = f.Key.Split('.'); return new Reassignment(string.Join('.', p[1..^1]), p[^1]); }));
        var exclude = (_previous?.Import.ExcludeLinks ?? []).Select(p => new Regex(p, RegexOptions.IgnoreCase | RegexOptions.CultureInvariant))
            .Concat(_parts.Fields.Where(f => f.Key.StartsWith("exclude.", StringComparison.Ordinal) && f.Flag).Select(f => new Regex("^" + Regex.Escape(f.Key["exclude.".Length..]) + "$")))
            .Concat(_parts.Fields.Where(f => f.Key.StartsWith("exclude-mesh.", StringComparison.Ordinal) && f.Flag).Select(f => new Regex("^" + Regex.Escape(f.Key["exclude-mesh.".Length..]) + @"\.", RegexOptions.IgnoreCase))).ToList();
        var mechanisms = _joints.Where(j => !j.Empty && this["joint." + j.Joint + ".role"].Value.StartsWith(MotorPrefix, StringComparison.Ordinal)).Select(j => moving[j.Joint]).ToList();
        double deck = this["deckHeightM"].Number, diameter = this["pieces.diameter"].Number, squeeze = _previous?.Collision.PieceSqueeze ?? new CollisionConfig().PieceSqueeze;
        return package =>
        {
            var model = ModelReducer.Reduce(package.Urdf, options);
            foreach (var body in model.Bodies) body.Parts.RemoveAll(part => exclude.Any(r => r.IsMatch(part.Link) || r.IsMatch(part.MeshFile)));
            return PieceStudy.Run(package, model, deck, diameter, squeeze, mechanisms);
        };
    }

    public void ApplyPieceStudy(PieceStudy? study, string key)
    {
        _study = study;
        _studyKey = key;
        const string entered = "entered here";
        void Fill(string field, Action<DraftField> how) { if (this[field].Source != entered) how(this[field]); }
        if (study?.Hopper is { } h)
        {
            const string why = "worked out from the CAD: where a piece can sit and not roll off";
            Fill("hopper.center", f => f.Know(Vec(h.Center), why));
            Fill("hopper.size", f => f.Know(Vec(h.Size), why));
            Fill("hopper.capacity", f => f.Suggest(study.CapacityEstimate.ToString(CultureInfo.InvariantCulture), "estimated from the size of that space, packed loosely"));
        }
        else
        {
            foreach (string field in new[] { "hopper.center", "hopper.size" }) Fill(field, f => f.Need("the CAD shows no space that would hold a piece of this size"));
            Fill("hopper.capacity", f => f.Need());
        }
        if (study?.Intake is { } intake)
        {
            string why = $"the part of {intake.Mechanism} that comes down to piece height outside the frame";
            Fill("intake.center", f => f.Suggest(Vec(intake.Zone.Center), why));
            Fill("intake.size", f => f.Suggest(Vec(intake.Zone.Size), why));
            string joint = MovingJoints().FirstOrDefault(m => m.Value == intake.Mechanism).Key ?? "";
            Fill("intake.mechanism", f => f.Suggest(joint, "that is the mechanism the zone is on"));
            Fill("intake.at", f => f.Suggest(intake.AtUpper ? "upper" : "lower", "that is the end at which it reaches the floor"));
            if (study.Hopper is { } hopper)
            {
                double x = Math.Clamp(intake.Zone.Center.X, hopper.Min.X + study.DiameterM / 2, hopper.Max.X - study.DiameterM / 2);
                Fill("intake.deliver", f => f.Suggest($"{DraftField.Num(Math.Round(x, 3))}, {DraftField.Num(Math.Round(hopper.Min.Z + study.DiameterM * 0.6, 3))}", "inside the hopper, at the end nearest the intake"));
            }
        }
        RefreshPieces();
    }

    private static string Vec(Geometry.Vec3 v) => $"{DraftField.Num(Math.Round(v.X, 3))}, {DraftField.Num(Math.Round(v.Y, 3))}, {DraftField.Num(Math.Round(v.Z, 3))}";

    /// <summary>Choices and suggestions in the game piece section that follow from other answers.</summary>
    private void RefreshPieces()
    {
        if (_piecesKept || Find("pieces.carries") == null) return;
        var rollers = UnassignedGroups().Select(g => (g.Name, GroupText(g))).ToList();
        this["intake.roller"].Choices = [("", "None: it has no floor intake"), .. rollers];
        this["shooter.flywheel"].Choices = [("", "None: it does not shoot"), .. rollers];
        this["shooter.feeder"].Choices = rollers;
        var moving = MovingJoints();
        var driven = _joints.Where(j => !j.Empty && this["joint." + j.Joint + ".role"].Value.StartsWith(MotorPrefix, StringComparison.Ordinal)).Select(j => (j.Joint, moving[j.Joint])).ToList();
        this["intake.mechanism"].Choices = [("", "Nothing: it always can"), .. driven];
        // A hood turns about an axis across the robot; only such joints are offered.
        this["shooter.hood"].Choices = [("", "None: the angle is fixed"), .. driven.Where(d => _axes.ContainsKey(d.Joint))];
        // A turret turns about an upright axis.
        this["shooter.turret"].Choices = [("", "None: it is fixed to the chassis"), .. driven.Where(d => _turnAxes.ContainsKey(d.Joint))];
        var width = this["shooter.width"];
        if (width.State == FieldState.Needed && this["pieces.diameter"].NumberOrNull is { } one)
            width.Suggest(DraftField.Num(Math.Round(one, 3)), "one piece wide, a single lane; give the real width if it is a drum or a row of wheels");
        this["shooter.launchAngleDeg"].Help = this["shooter.hood"].HasValue ? "With the hood where the CAD draws it. The hood's position then adds to or takes from this." : "";
        foreach (string key in new[] { "intake.roller", "shooter.flywheel", "shooter.feeder", "intake.mechanism", "shooter.hood", "shooter.turret" })
            if (this[key].Problem() != null) this[key].Need();

        const string entered = "entered here";
        // A wheel diameter in the flywheel's own file is most likely the flywheel's.
        var radiusField = this["shooter.wheelRadiusM"];
        if (radiusField.Source != entered && radiusField.State != FieldState.Known &&
            Groups().FirstOrDefault(g => g.Name == this["shooter.flywheel"].Value) is { PulleyDiameterM: > 0 } wheel)
            radiusField.Suggest(DraftField.Num(wheel.PulleyDiameterM!.Value / 2), $"{wheel.PulleySource} gives a diameter of {DraftField.Num(wheel.PulleyDiameterM.Value / 0.0254)} in");
        if (this["shooter.exit"].Vector is { } exit && this["shooter.exit"].Problem() == null)
        {
            double facing = this["shooter.direction"].Value == "180" ? -1 : 1;
            if (_study?.FeedNear(new Geometry.Vec3(exit[0], exit[1], exit[2])) is { } feed)
            {
                // As wide as the shooter's opening, centred on it.
                double across = Math.Max(feed.Size.Y, width.NumberOrNull ?? 0);
                if (this["shooter.feedCenter"].Source != entered) this["shooter.feedCenter"].Suggest(Vec(feed.Center with { Y = across > feed.Size.Y ? exit[1] : feed.Center.Y }), "the place in the hopper nearest the exit, at the bottom of the pile");
                if (this["shooter.feedSize"].Source != entered) this["shooter.feedSize"].Suggest(Vec(feed.Size with { Y = across }), across > feed.Size.Y ? "one piece deep and as wide as the shooter" : "one piece across");
            }
            // With a hood, the piece rides round the hood's axis and leaves square to the line from that axis to the exit.
            if (this["shooter.hood"].Value is { Length: > 0 } hoodJoint && _axes.TryGetValue(hoodJoint, out var axis) && this["shooter.direction"].HasValue)
            {
                double h = (exit[0] - axis.X) * facing, v = exit[2] - axis.Z;
                double angle = Math.Atan2(v >= 0 ? -h : h, v >= 0 ? v : -v) * 180 / Math.PI;
                if (this["shooter.launchAngleDeg"].Source != entered && this["shooter.launchAngleDeg"].State != FieldState.Known)
                    this["shooter.launchAngleDeg"].Suggest(DraftField.Num(Math.Round(angle, 1)), "a piece carried round the hood's axis leaves square to the line from that axis to the exit point you gave; this is with the hood where the CAD draws it");
            }
            // A shot map in the code, with the field's target height, pins down the two numbers nobody measures.
            var table = _code?.Tables.OrderByDescending(t => t.Name.Contains("shoot", StringComparison.OrdinalIgnoreCase)).ThenByDescending(t => t.Points.Count).FirstOrDefault();
            if (!this["shooter.hood"].HasValue && table is { Points.Count: >= 3 } && _context?.TargetHeightM is { } target && this["shooter.wheelRadiusM"].NumberOrNull is > 0 and var radius && this["shooter.spin"].NumberOrNull is { } spin &&
                this["pieces.diameter"].NumberOrNull is { } diameter &&
                PieceStudy.FitShooter(table.Value.Points, exit[0] * facing, exit[2], radius, spin, target, diameter, _context.PieceMassKg) is { } fit)
            {
                string why = $"fitted to the {table.Value.Points.Count} points of {table.Value.Name} ({table.Value.Source}), read as metres to the target against flywheel rev/s; " +
                             $"with it they come down within {fit.RmsM * 100:F0} cm of a target {DraftField.Num(target)} m up";
                if (this["shooter.launchAngleDeg"].Source != entered) this["shooter.launchAngleDeg"].Suggest(DraftField.Num(fit.AngleDeg), why);
                if (this["shooter.efficiency"].Source != entered) this["shooter.efficiency"].Suggest(DraftField.Num(fit.Efficiency), why);
            }
        }
    }

    private void WritePieces(RobotConfig config)
    {
        if (this["pieces.diameter"].NumberOrNull is { } d) config.Collision.PieceDiameterM = d;
        if (_piecesKept || !this["pieces.carries"].Flag) return;
        string Roller(string group) => this["roller." + group + ".name"].Value;
        double[] V(string key) => this[key].Vector!;
        config.Hopper = new HopperConfig { CenterM = V("hopper.center"), SizeM = V("hopper.size"), Capacity = (int)Math.Round(this["hopper.capacity"].Number), Preload = (int)Math.Round(this["hopper.preload"].Number) };
        double[] hc = config.Hopper.CenterM, hs = config.Hopper.SizeM;

        config.Intakes = [];
        if (this["intake.roller"].HasValue)
        {
            var intake = new IntakeConfig
            {
                CenterM = V("intake.center"), SizeM = V("intake.size"), Roller = Roller(this["intake.roller"].Value),
                MinRollerRps = this["intake.direction"].Value == "backward" ? -5 : 5,
                DeliverM = V("intake.deliver"),
            };
            intake.DeliverVelocityM = [Math.Sign(hc[0] - intake.DeliverM[0]) * 1.5, 0, 0];
            if (this["intake.mechanism"].Value is { Length: > 0 } joint && _joints.FirstOrDefault(j => j.Joint == joint) is { } range)
            {
                // Deployed means within an eighth of its travel of that end.
                double margin = (range.Upper - range.Lower) * 0.12;
                bool upper = this["intake.at"].Value == "upper";
                intake.Requires = new IntakeRequirement { Mechanism = MovingJoints()[joint], Above = upper ? Math.Round(range.Upper - margin, 4) : null, Below = upper ? null : Math.Round(range.Lower + margin, 4) };
            }
            config.Intakes.Add(intake);
        }

        config.Shooters = [];
        config.Conveyors = [];
        if (this["shooter.flywheel"].HasValue)
        {
            var shooter = new ShooterConfig
            {
                Flywheel = Roller(this["shooter.flywheel"].Value), Feeder = Roller(this["shooter.feeder"].Value), WheelRadiusM = this["shooter.wheelRadiusM"].Number,
                ExitM = V("shooter.exit"), LaunchAngleDeg = this["shooter.launchAngleDeg"].Number, Efficiency = this["shooter.efficiency"].Number,
                SpinRatio = this["shooter.spin"].Number, FeedCenterM = V("shooter.feedCenter"), FeedSizeM = V("shooter.feedSize"),
            };
            shooter.YawDeg = this["shooter.direction"].Number;
            double pieceWidth = this["pieces.diameter"].NumberOrNull ?? 0.15, opening = this["shooter.width"].Number;
            shooter.ExitWidthM = Math.Round(Math.Max(0, opening - pieceWidth), 4);
            // So many lanes side by side, each with room for two pieces nose to tail and passing a dozen a second.
            int lanes = Math.Max(1, (int)(opening / pieceWidth + 1e-6));
            shooter.AtOnce = lanes * 2;
            shooter.FeedPerSecond = lanes * 12;
            if (this["shooter.hood"].Value is { Length: > 0 } hood && _axes.TryGetValue(hood, out var hoodAxis))
            {
                shooter.Hood = MovingJoints()[hood];
                // Turning about +y carries a forward shot downward; the other way for a backward one or an axis the other way round.
                shooter.HoodDegPerUnit = Math.Round(-(shooter.YawDeg == 180 ? -1 : 1) * hoodAxis.Along * 180 / Math.PI, 4);
                shooter.HoodPivotM = [Math.Round(hoodAxis.X, 4), Math.Round(hoodAxis.Z, 4)];
            }
            if (this["shooter.turret"].Value is { Length: > 0 } turret && _turnAxes.TryGetValue(turret, out var turnAxis))
            {
                shooter.Turret = MovingJoints()[turret];
                // Seen from above, a joint whose axis points up turns the shot anticlockwise as it goes positive.
                shooter.TurretDegPerUnit = Math.Round(turnAxis.Up * 180 / Math.PI, 4);
                shooter.TurretPivotM = [Math.Round(turnAxis.X, 4), Math.Round(turnAxis.Y, 4)];
            }
            config.Shooters.Add(shooter);
            // The feeder also carries pieces along the hopper floor toward its mouth.
            double floor = hc[2] - hs[2] / 2, dx = shooter.FeedCenterM[0] - hc[0], dy = shooter.FeedCenterM[1] - hc[1], length = Math.Max(1e-6, Math.Sqrt(dx * dx + dy * dy));
            double reach = this["pieces.diameter"].NumberOrNull ?? 0.15;
            config.Conveyors.Add(new ConveyorConfig
            {
                Name = shooter.Feeder + " floor", Roller = shooter.Feeder, MetersPerRev = this["conveyor.metersPerRev"].Number, Grip = 0.8,
                CenterM = [hc[0], hc[1], Math.Round(floor + reach * 0.4, 3)], SizeM = [hs[0], hs[1], Math.Round(reach * 0.8, 3)],
                DirectionM = [Math.Round(dx / length, 3), Math.Round(dy / length, 3), 0],
                // From anywhere on the floor toward the mouth: one conveyor standing for whatever rollers and centring wheels the hopper has.
                // A mouth as wide as the hopper needs none of that: everything goes straight at it.
                TowardM = shooter.FeedSizeM[1] >= hs[1] * 0.8 ? null : shooter.FeedCenterM,
            });
        }
    }
    /// <summary>
    /// Measurements the CAD can offer when nothing better has: the deck at the top of the bumpers, and
    /// the wheelbase and track width from four wheels standing on the floor. Suggestions, since they
    /// go by what parts are called.
    /// </summary>
    private void SuggestFromCad(RobotModel model)
    {
        (Geometry.Vec3 Min, Geometry.Vec3 Max)? Bounds(Part part)
        {
            if (_package.Stats(part.MeshFile) is not { Triangles: > 0 } s) return null;
            double x0 = double.MaxValue, y0 = x0, z0 = x0, x1 = double.MinValue, y1 = x1, z1 = x1;
            for (int k = 0; k < 8; k++)
            {
                var c = part.Pose.Apply(new Geometry.Vec3((k & 1) == 0 ? s.Min.X : s.Max.X, (k & 2) == 0 ? s.Min.Y : s.Max.Y, (k & 4) == 0 ? s.Min.Z : s.Max.Z));
                x0 = Math.Min(x0, c.X); x1 = Math.Max(x1, c.X); y0 = Math.Min(y0, c.Y); y1 = Math.Max(y1, c.Y); z0 = Math.Min(z0, c.Z); z1 = Math.Max(z1, c.Z);
            }
            return (new Geometry.Vec3(x0, y0, z0), new Geometry.Vec3(x1, y1, z1));
        }
        var parts = model.Chassis.Parts.Select(p => (Part: p, Box: Bounds(p))).Where(p => p.Box != null).Select(p => (p.Part, Box: p.Box!.Value)).ToList();
        if (parts.Count == 0) return;

        var deck = this["deckHeightM"];
        if (deck.State != FieldState.Known)
        {
            var bumpers = parts.Where(p => p.Part.Link.Contains("bumper", StringComparison.OrdinalIgnoreCase)).ToList();
            if (bumpers.Count > 0)
                deck.Suggest(DraftField.Num(Math.Round(bumpers.Max(b => b.Box.Max.Z), 3)), $"the top of the {bumpers.Count} part{(bumpers.Count == 1 ? "" : "s")} in the CAD with 'bumper' in the name; use the hopper's floor instead if that is higher");
        }

        if (!_rectangular) return;
        var wheelbase = this["drive.wheelbaseM"];
        var track = this["drive.trackwidthM"];
        // Wheels: parts called a wheel that stand on the floor, of drive-wheel size. Exactly four, in a rectangle.
        double floor = parts.Min(p => p.Box.Min.Z);
        var wheels = parts.Where(p => p.Part.Link.Contains("wheel", StringComparison.OrdinalIgnoreCase) && p.Box.Min.Z < floor + 0.01 && p.Box.Max.Z - p.Box.Min.Z is > 0.06 and < 0.16).ToList();
        if (wheels.Count != 4) return;
        var centres = wheels.Select(w => (X: (w.Box.Min.X + w.Box.Max.X) / 2, Y: (w.Box.Min.Y + w.Box.Max.Y) / 2)).ToList();
        double wb = centres.Max(c => c.X) - centres.Min(c => c.X), tw = centres.Max(c => c.Y) - centres.Min(c => c.Y);
        if (centres.Any(c => Math.Abs(Math.Abs(c.X - centres.Average(a => a.X)) - wb / 2) > 0.003 || Math.Abs(Math.Abs(c.Y - centres.Average(a => a.Y)) - tw / 2) > 0.003)) return;
        // The steer motor: where every module in the CAD carries the drive motor and one other model, the other is it.
        var steer = this["drive.steerMotor"];
        if (steer.State == FieldState.Needed && this["drive.driveMotor"].HasValue)
        {
            static string? Model(string link) => link.Contains("kraken_x60", StringComparison.OrdinalIgnoreCase) ? "krakenX60"
                : link.Contains("kraken_x44", StringComparison.OrdinalIgnoreCase) ? "krakenX44" : link.Contains("falcon", StringComparison.OrdinalIgnoreCase) ? "falcon500" : null;
            string drive = this["drive.driveMotor"].Value.Replace("FOC", "");
            var others = new List<string>();
            foreach (var c in centres)
            {
                var near = parts.Where(p => Model(p.Part.Link) != null && Math.Abs((p.Box.Min.X + p.Box.Max.X) / 2 - c.X) < 0.13 && Math.Abs((p.Box.Min.Y + p.Box.Max.Y) / 2 - c.Y) < 0.13 && p.Box.Min.Z < floor + 0.07)
                    .Select(p => Model(p.Part.Link)!).ToList();
                if (near.Count == 2 && near.Contains(drive) && near.Distinct().Count() == 2) others.Add(near.First(m => m != drive));
            }
            if (others.Count == 4 && others.Distinct().Count() == 1)
                steer.Suggest(others[0], $"each module in the CAD carries two motors, a {drive} and this; whether it runs FOC the CAD cannot say");
        }
        var front = this["forward"];
        if (!front.HasValue)
        {
            // With no front chosen the model is still in the CAD's own axes. When the code's layout is not
            // square, only one of those axes fits it as the front-to-back one. That halves the question.
            if (wheelbase.NumberOrNull is { } codeWb && track.NumberOrNull is { } codeTw && Math.Abs(codeWb - codeTw) > 0.004)
            {
                bool alongX = Math.Abs(wb - codeWb) < 0.003 && Math.Abs(tw - codeTw) < 0.003, alongY = Math.Abs(tw - codeWb) < 0.003 && Math.Abs(wb - codeTw) < 0.003;
                if (alongX != alongY)
                    front.Need($"the code's wheelbase of {DraftField.Num(codeWb)} m and track of {DraftField.Num(codeTw)} m fit the wheels in the CAD with the front along {(alongX ? "X" : "Y")}, so it is +{(alongX ? "X" : "Y")} or -{(alongX ? "X" : "Y")}, unless the code has those two numbers the wrong way round");
            }
            return;
        }
        if (wheelbase.State == FieldState.Known && track.State == FieldState.Known) return;
        string why = $"the four parts named like '{wheels[0].Part.Link}' that stand on the floor in the CAD, with the front where you said; good to about a centimetre, since a wheel need not sit square under its steering axis";
        if (wheelbase.State != FieldState.Known) wheelbase.Suggest(DraftField.Num(Math.Round(wb, 3)), why);
        if (track.State != FieldState.Known) track.Suggest(DraftField.Num(Math.Round(tw, 3)), why);
    }

    /// <summary>What the user has typed, picked or confirmed so far, so that an unfinished form can be picked up again.</summary>
    public Dictionary<string, SavedAnswer> Answers() =>
        _byKey.Values.Where(f => f.Source == "entered here" || f.Source.StartsWith("confirmed here", StringComparison.Ordinal))
            .ToDictionary(f => f.Key, f => new SavedAnswer(f.Value, f.Source != "entered here"));

    /// <summary>
    /// Puts saved answers back. Answers decide which questions exist, so it goes round a few times;
    /// one whose question is not there (yet) is left for a later call, such as after the piece study.
    /// A confirmation only counts if the suggestion is still the one that was confirmed.
    /// </summary>
    public int Restore(IReadOnlyDictionary<string, SavedAnswer> answers)
    {
        int applied = 0;
        for (int pass = 0; pass < 4; pass++)
        {
            bool changed = false;
            foreach (var (key, saved) in answers)
            {
                if (Find(key) is not { } f) continue;
                if (saved.Confirmed)
                {
                    if (f.State != FieldState.Suggested || f.Value != saved.Value) continue;
                    f.Confirm();
                }
                else
                {
                    if (f.Value == saved.Value && f.Source == "entered here") continue;
                    if (f.Kind == FieldKind.Choice && f.Choices.Count > 0 && f.Choices.All(c => c.Value != saved.Value)) continue;
                    f.Enter(saved.Value);
                    if (key.StartsWith("joint.", StringComparison.Ordinal) && key.EndsWith(".role", StringComparison.Ordinal)) FillFromGroup(key["joint.".Length..^".role".Length]);
                }
                changed = true;
                applied++;
            }
            if (!changed) break;
            RefreshParts();
        }
        return applied;
    }

    private static Regex GamePiece() => new(@"game[ _-]?piece", RegexOptions.IgnoreCase | RegexOptions.CultureInvariant);

    private readonly Dictionary<string, FoldResult?> _folds = [];

    /// <summary>For each part without a motor: what it could be tied to, and which way the CAD's stops say it is pushed.</summary>
    private void RefreshPassives(RobotModel model)
    {
        var passive = _joints.Where(j => !j.Empty && this["joint." + j.Joint + ".role"].Value == Passive).ToList();
        var moving = MovingJoints();
        var mechanisms = _joints.Where(j => !j.Empty && this["joint." + j.Joint + ".role"].Value.StartsWith(MotorPrefix, StringComparison.Ordinal)).Select(j => moving[j.Joint]).ToList();
        foreach (var j in passive)
        {
            string k = "joint." + j.Joint + ".";
            var tied = this[k + "movesWith"];
            var others = passive.Where(o => o.Joint != j.Joint).ToList();
            tied.Choices = [("", "No"), .. others.Select(o => (o.Joint, $"Yes, to {moving[o.Joint]} ({o.Joint})"))];
            if (tied.HasValue && others.All(o => o.Joint != tied.Value)) tied.Need();
            if (!tied.HasValue && tied.Source != "entered here")
            {
                var same = others.Where(o => PassiveSolver.Coaxial(model, moving[j.Joint], moving[o.Joint])).ToList();
                if (same.Count == 1) tied.Suggest(same[0].Joint, "the two turn on the same line through the same range, as parts on one shaft do");
            }

            var rests = this[k + "rests"];
            if (rests.State == FieldState.Known) continue;
            // Solving takes a second or two, so each case is done once.
            string key = j.Joint + "|" + string.Join(",", moving.OrderBy(m => m.Key).Select(m => m.Key)) + "|" + Find("forward")?.Value;
            if (!_folds.TryGetValue(key, out var fold)) _folds[key] = fold = mechanisms.Count == 0 ? null : PassiveSolver.Solve(_package, model, moving[j.Joint], mechanisms);
            if (fold is { RestInferred: true })
                rests.Suggest(fold.RestsToward, $"as {fold.Follows} moves, the only things in its way stop it short of that end, and a stop does nothing unless the part is pushed against it");
            else rests.Need(fold?.Note ?? "with no mechanism chosen yet there is nothing to compare it against");
        }
    }

    private void Summarise()
    {
        var urdf = _package.Urdf;
        Findings.Insert(0, $"CAD: {urdf.Links.Count} links and {urdf.Joints.Count} joints, of which {_joints.Count(j => !j.Empty)} could be mechanisms.");
        if (_code == null) Findings.Add("No robot code was given: CAN IDs, ratios and motors have to be entered by hand.");
        else
        {
            Findings.Add($"Code: {_code.JavaFiles} Java files; {(_code.Swerve != null ? "swerve constants from " + _code.Swerve.Source : "no swerve constants")}; " +
                         $"{_code.Groups.Count} other motor group{(_code.Groups.Count == 1 ? "" : "s")}; {_code.Cameras.Count} Limelight name{(_code.Cameras.Count == 1 ? "" : "s")}" +
                         (_code.PathPlanner != null ? "; PathPlanner settings." : "."));
            Warnings.AddRange(_code.Notes);
            // One CAN ID on two buses is fine on the robot. Phoenix's simulation does not tell buses apart, so there the two are one motor.
            var users = new List<(int Id, string Who)>();
            foreach (var m in _code.Swerve?.Modules ?? [])
            {
                users.Add((m.Drive, $"the {m.Name} drive motor"));
                users.Add((m.Steer, $"the {m.Name} steer motor"));
            }
            foreach (var g in _code.Groups) users.AddRange(g.Motors.Select(id => (id, g.Name)));
            var shared = users.GroupBy(u => u.Id).Where(g => g.Count() > 1).OrderBy(g => g.Key).ToList();
            if (shared.Count > 0)
                Blockers.Add($"{shared.Count} TalonFX CAN ID{(shared.Count == 1 ? " is" : "s are")} used by two motors: " +
                             string.Join("; ", shared.Select(g => $"{g.Key} ({string.Join(" and ", g.Select(u => u.Who))})")) +
                             ". On the robot that works when they are on different buses. Phoenix's simulation does not tell buses apart: two motors with one ID are a single simulated motor there, " +
                             "in WPILib's own simulation as much as in this one. Give each motor its own ID when the code runs in simulation, then read the code again.");
        }
        Findings.Add(_previous != null
            ? "robot.json from an earlier import was found: its answers are kept, and its fuel handling, hand-written colliders and tuning are left as they are."
            : "Not covered by this form: more than one intake, shooter lane or conveyor, and colliders for parts that are not in the CAD. Those are added to robot.json by hand.");
    }

    // ---------------------------------------------------------------------------------------------

    /// <summary>robot.json under the present answers. Sections the form does not cover are carried over from the earlier file.</summary>
    public RobotConfig ToConfig()
    {
        if (!Ready) throw new InvalidOperationException("The form still has open questions.");
        var config = _previous != null ? RobotConfig.FromJson(_previous.ToJson()) : new RobotConfig();
        double N(string key) => this[key].Number;
        int I(string key) => (int)Math.Round(this[key].Number);

        config.Name = this["name"].Value;
        config.CanBus = this["canBus"].Value;
        config.Chassis.MassKg = N("massKg");
        config.Chassis.YawInertiaKgM2 = N("yawInertia");
        config.Chassis.Forward = this["forward"].Value;
        config.Chassis.DeckHeightM = N("deckHeightM");

        var d = config.Drivetrain;
        d.DriveRatio = N("drive.driveRatio");
        d.SteerRatio = N("drive.steerRatio");
        d.CouplingRatio = N("drive.couplingRatio");
        d.WheelRadiusM = N("drive.wheelRadiusM");
        d.WheelFriction = N("drive.wheelFriction");
        d.DriveMotor = this["drive.driveMotor"].Value;
        d.SteerMotor = this["drive.steerMotor"].Value;
        d.Gyro = new GyroConfig { Type = "pigeon2", Can = I("drive.gyro") };
        d.Modules = new[] { "fl", "fr", "bl", "br" }.Select(k => new ModuleConfig
        {
            Name = k,
            PositionM = _rectangular
                ? [(k[0] == 'f' ? 1 : -1) * N("drive.wheelbaseM") / 2, (k[1] == 'l' ? 1 : -1) * N("drive.trackwidthM") / 2]
                : [N($"drive.{k}.x"), N($"drive.{k}.y")], Drive = I($"drive.{k}.drive"), Steer = I($"drive.{k}.steer"), Encoder = I($"drive.{k}.encoder"),
        }).ToList();

        var oldMechanisms = config.Mechanisms;
        config.Mechanisms = [];
        config.Import.PassiveJoints = [];
        config.Import.FixedJoints = [];
        foreach (var j in _joints.Where(j => !j.Empty))
        {
            string k = "joint." + j.Joint + ".";
            string role = this[k + "role"].Value;
            if (role == Fixed) config.Import.FixedJoints.Add(j.Joint);
            if (role == Passive) config.Import.PassiveJoints[j.Joint] = this[k + "name"].Value;
            if (!role.StartsWith(MotorPrefix, StringComparison.Ordinal)) continue;
            var group = Groups().First(g => MotorPrefix + g.Name == role);
            var m = oldMechanisms.FirstOrDefault(x => x.Joint == j.Joint) ?? new MechanismConfig();
            m.Name = this[k + "name"].Value;
            m.Joint = j.Joint;
            m.Motor = this[k + "motor"].Value;
            m.Motors = [.. group.Motors];
            m.Opposed = [.. group.Opposed];
            m.Ratio = N(k + "ratio");
            m.DrumRadiusM = Find(k + "drumRadiusM")?.NumberOrNull;
            m.RotorZeroAt = this[k + "zeroAt"].Value;
            m.Invert = this[k + "positive"].Value == "lower";
            m.MovingMassKg = this[k + "movingMassKg"].NumberOrNull;
            m.StatorLimitA = this[k + "statorLimitA"].NumberOrNull;
            config.Mechanisms.Add(m);
        }

        var oldRollers = config.Rollers;
        config.Rollers = [];
        foreach (var g in UnassignedGroups())
        {
            string k = "roller." + g.Name + ".";
            var r = oldRollers.FirstOrDefault(x => x.Motors.Count > 0 && x.Motors[0] == g.Motors[0]) ?? new RollerConfig();
            r.Name = this[k + "name"].Value;
            r.Motor = this[k + "motor"].Value;
            r.Motors = [.. g.Motors];
            r.Opposed = [.. g.Opposed];
            r.Ratio = N(k + "ratio");
            r.InertiaKgM2 = N(k + "inertia");
            config.Rollers.Add(r);
        }

        // Keep the earlier file's order, so that a re-import with nothing new changes nothing.
        static int Place<T>(List<T> old, T item) => old.IndexOf(item) is >= 0 and var at ? at : int.MaxValue;
        config.Mechanisms = [.. config.Mechanisms.OrderBy(m => Place(oldMechanisms, m))];
        config.Rollers = [.. config.Rollers.OrderBy(r => Place(oldRollers, r))];

        var oldCameras = config.Cameras;
        config.Cameras = [];
        foreach (var use in _byKey.Values.Where(f => f.Key.StartsWith("camera.", StringComparison.Ordinal) && f.Key.EndsWith(".use", StringComparison.Ordinal) && f.Flag))
        {
            string k = use.Key[..^3], cam = k["camera.".Length..^1];
            var c = oldCameras.FirstOrDefault(x => x.Name == cam) ?? new CameraConfig { Name = cam };
            c.PoseM = [N(k + "x"), N(k + "y"), N(k + "z")];
            c.RpyDeg = [c.RpyDeg.ElementAtOrDefault(0), N(k + "pitch"), N(k + "yaw")];
            c.Mount = this[k + "mount"].Value is { Length: > 0 } on && MovingJoints().TryGetValue(on, out var onBody) ? onBody : "";
            config.Cameras.Add(c);
        }

        config.Cameras = [.. config.Cameras.OrderBy(c => Place(oldCameras, c))];

        config.Import.Reassign = _parts.Fields.Where(f => f.Key.StartsWith("reassign.", StringComparison.Ordinal) && f.Flag)
            .Select(f => { string[] p = f.Key.Split('.'); return new ReassignConfig { Link = string.Join('.', p[1..^1]), Body = p[^1] }; }).ToList();
        // Patterns from the earlier file stay; newly excluded parts are added by exact name.
        var exclude = new List<string>(_previous?.Import.ExcludeLinks ?? []);
        var existing = exclude.Select(p => new Regex(p, RegexOptions.IgnoreCase | RegexOptions.CultureInvariant)).ToList();
        foreach (var f in _parts.Fields.Where(f => f.Key.StartsWith("exclude.", StringComparison.Ordinal) && f.Flag))
        {
            string link = f.Key["exclude.".Length..];
            if (!existing.Any(r => r.IsMatch(link))) exclude.Add("^" + Regex.Escape(link) + "$");
        }
        foreach (var f in _parts.Fields.Where(f => f.Key.StartsWith("exclude-mesh.", StringComparison.Ordinal) && f.Flag))
        {
            string mesh = f.Key["exclude-mesh.".Length..];
            if (!existing.Any(r => r.IsMatch(mesh + ".gltf"))) exclude.Add("^" + Regex.Escape(mesh) + @"\.");
        }
        config.Import.ExcludeLinks = exclude;

        WritePieces(config);

        // Parts without a motor: the two answers the importer needs. Motion written by hand in the earlier file is kept.
        var oldPassives = config.Passives;
        config.Passives = [];
        foreach (var (joint, body) in config.Import.PassiveJoints)
        {
            var p = oldPassives.FirstOrDefault(x => x.Name == body) ?? new PassiveConfig { Name = body };
            p.RestsToward = this["joint." + joint + ".rests"].Value;
            string other = this["joint." + joint + ".movesWith"].Value;
            p.MovesWith = other.Length > 0 ? config.Import.PassiveJoints.GetValueOrDefault(other, "") : "";
            if (p.Follows.Length > 0 && config.Mechanisms.All(m => m.Name != p.Follows)) { p.Follows = ""; p.Points = []; }
            config.Passives.Add(p);
        }
        config.Passives = [.. config.Passives.OrderBy(p => Place(oldPassives, p))];
        return config;
    }
}

/// <summary>Writes a robot package: robot.json, model.json and the meshes.</summary>
public static class ImportJob
{
    /// <param name="progress">Told what is being done, and how far along (0 to 1).</param>
    public static ImportResult Run(UrdfPackage package, RobotConfig config, string folder, Action<string, double>? progress = null)
    {
        progress?.Invoke("Reducing the CAD to bodies", 0.02);
        var result = ImportPipeline.Run(package, config);
        progress?.Invoke("Working out what is solid and how passive parts move", 0.10);
        ImportPipeline.Derive(package, result.Model, config);
        progress?.Invoke("Baking meshes", 0.75);
        var bake = MeshBaker.Bake(package, result.Model);

        progress?.Invoke("Writing files", 0.95);
        Directory.CreateDirectory(folder);
        string robotJson = Path.Combine(folder, "robot.json");
        string text = config.ToJson();
        if (File.Exists(robotJson) && !SameSettings(File.ReadAllText(robotJson), text))
            File.Copy(robotJson, Path.Combine(folder, "robot.json.bak"), overwrite: true);
        if (!File.Exists(robotJson) || !SameSettings(File.ReadAllText(robotJson), text)) File.WriteAllText(robotJson, text);
        File.WriteAllText(Path.Combine(folder, "model.json"), result.Model.ToJson());
        bake.WriteTo(Path.Combine(folder, "meshes"));
        progress?.Invoke("Done", 1);
        return result;
    }

    /// <summary>True when two robot.json texts say the same thing, however they are laid out. A hand-formatted file is then left alone.</summary>
    public static bool SameSettings(string a, string b)
    {
        try { return RobotConfig.FromJson(a).ToJson() == RobotConfig.FromJson(b).ToJson(); }
        catch (Exception e) when (e is JsonException or FormatException) { return false; }
    }
}
