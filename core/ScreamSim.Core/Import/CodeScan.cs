using System.Globalization;
using System.IO.Compression;
using System.Text.Json;
using System.Text.RegularExpressions;

namespace ScreamSim.Core.Import;

/// <summary>One swerve module as the robot code declares it.</summary>
public sealed record CodeModule(string Name, int Drive, int Steer, int Encoder, double XM, double YM);

/// <summary>The swerve drivetrain constants a Phoenix Tuner X project generates.</summary>
public sealed class CodeSwerve
{
    public string Source { get; init; } = "";
    public string? CanBus { get; init; }
    public int? PigeonId { get; init; }
    public double? DriveRatio { get; init; }
    public double? SteerRatio { get; init; }
    public double? CouplingRatio { get; init; }
    public double? WheelRadiusM { get; init; }
    public double? SlipCurrentA { get; init; }
    public List<CodeModule> Modules { get; init; } = [];
}

/// <summary>What PathPlanner's settings file says about the robot.</summary>
public sealed class CodePathPlanner
{
    public string Source { get; init; } = "";
    public double? MassKg { get; init; }
    public double? MoiKgM2 { get; init; }
    public double? WheelRadiusM { get; init; }
    public double? DriveGearing { get; init; }
    public double? WheelCof { get; init; }
    public string? DriveMotorType { get; init; }
    public double? DriveCurrentLimitA { get; init; }
}

/// <summary>Motors the code runs together: a leader and whatever follows it.</summary>
public sealed class CodeMotorGroup
{
    /// <summary>Named after the class or field that owns the motors, in camelCase.</summary>
    public string Name { get; set; } = "";
    public string Source { get; init; } = "";
    /// <summary>CAN IDs, leader first.</summary>
    public List<int> Motors { get; init; } = [];
    /// <summary>Followers set to turn against the leader.</summary>
    public List<int> Opposed { get; init; } = [];
    /// <summary>CAN bus name given in the constructor; empty for the roboRIO's own bus.</summary>
    public string Bus { get; set; } = "";
    /// <summary>Feedback.SensorToMechanismRatio, when the code sets one.</summary>
    public double? SensorToMechanismRatio { get; set; }
    public double? StatorLimitA { get; set; }
    /// <summary>A diameter the class multiplies by pi to convert turns to distance, metres. A hint at the drum, nothing more.</summary>
    public double? PulleyDiameterM { get; set; }
    public string? PulleySource { get; set; }
    /// <summary>Software limits on position, in the units the code commands.</summary>
    public double? ForwardSoftLimit { get; set; }
    public double? ReverseSoftLimit { get; set; }
}

/// <summary>
/// Everything about the robot that can be read out of its WPILib Java project without running it:
/// the swerve constants, every other TalonFX and which ones run together, Limelight names, and
/// PathPlanner's settings. It reads text with patterns; whatever it cannot resolve to a number it
/// leaves out, so that nothing here is a guess.
/// </summary>
public sealed partial class CodeScan
{
    public CodeSwerve? Swerve { get; private set; }
    public CodePathPlanner? PathPlanner { get; private set; }
    public List<CodeMotorGroup> Groups { get; } = [];
    /// <summary>Limelight names used in the code, with where each was first seen.</summary>
    public List<(string Name, string Source)> Cameras { get; } = [];
    /// <summary>Where the code says a camera is, when it gives a Pose3d beside the camera's name: metres, and degrees up and to the left.</summary>
    public Dictionary<string, (double X, double Y, double Z, double PitchUpDeg, double YawDeg, string Source)> CameraPoses { get; } = [];
    /// <summary>Tables the code fills with put(a, b): for a shooter, usually distance against flywheel speed.</summary>
    public List<(string Name, string Source, List<(double A, double B)> Points)> Tables { get; } = [];
    /// <summary>Things seen but not understood, for the user to know about.</summary>
    public List<string> Notes { get; } = [];
    public int JavaFiles { get; private set; }

    private sealed record Constant(string Class, string Expression, string File);
    private readonly Dictionary<string, List<Constant>> _constants = new(StringComparer.Ordinal);

    public static CodeScan ScanFolder(string folder)
    {
        var files = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
        foreach (string path in Directory.EnumerateFiles(folder, "*", SearchOption.AllDirectories))
        {
            string rel = Path.GetRelativePath(folder, path).Replace('\\', '/');
            if (Wanted(rel)) files[rel] = File.ReadAllText(path);
        }
        return Scan(files);
    }

    public static CodeScan ScanZip(string zipPath)
    {
        var files = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
        using var zip = ZipFile.OpenRead(zipPath);
        foreach (var e in zip.Entries)
        {
            if (!Wanted(e.FullName)) continue;
            using var reader = new StreamReader(e.Open());
            files[e.FullName] = reader.ReadToEnd();
        }
        return Scan(files);
    }

    /// <summary>A folder or a zip of one.</summary>
    public static CodeScan ScanPath(string path) =>
        Directory.Exists(path) ? ScanFolder(path) : ScanZip(path);

    private static bool Wanted(string rel)
    {
        string p = "/" + rel.Replace('\\', '/');
        if (p.Contains("/build/") || p.Contains("/bin/") || p.Contains("/.gradle/") || p.Contains("/src/test/")) return false;
        return p.EndsWith(".java", StringComparison.OrdinalIgnoreCase) || p.EndsWith("pathplanner/settings.json", StringComparison.OrdinalIgnoreCase);
    }

    public static CodeScan Scan(IReadOnlyDictionary<string, string> files)
    {
        var scan = new CodeScan();
        var java = files.Where(f => f.Key.EndsWith(".java", StringComparison.OrdinalIgnoreCase))
            .Select(f => (Path: f.Key, Name: f.Key[(f.Key.LastIndexOf('/') + 1)..], Text: StripComments(f.Value)))
            .OrderBy(f => f.Path, StringComparer.Ordinal).ToList();
        scan.JavaFiles = java.Count;
        foreach (var f in java) scan.CollectConstants(f.Name, f.Text);
        foreach (var f in java)
        {
            if (f.Text.Contains("SwerveModuleConstantsFactory") && scan.Swerve == null) scan.Swerve = scan.ReadSwerve(f.Name, f.Text);
            // A vendor's helper class mentions every topic it can read; it names no camera.
            if (f.Name != "LimelightHelpers.java")
                foreach (Match m in LimelightName().Matches(f.Text))
                    if (scan.Cameras.All(c => c.Name != m.Groups[1].Value))
                        scan.Cameras.Add((m.Groups[1].Value, $"{f.Name}:{Line(f.Text, m.Index)}"));
        }
        foreach (var f in java) scan.ReadMotors(f.Name, f.Text);
        foreach (var f in java.Where(f => f.Name != "LimelightHelpers.java"))
            foreach (Match m in Regex.Matches(f.Text, @"""(limelight[\w-]*)""\s*,\s*new\s+Pose3d\s*\("))
            {
                // The arguments of Pose3d(x, y, z, new Rotation3d(roll, pitch, yaw)), up to its closing bracket.
                int start = m.Index + m.Length, level = 1, end = start;
                while (end < f.Text.Length && level > 0) { if (f.Text[end] == '(') level++; else if (f.Text[end] == ')') level--; end++; }
                var args = SplitArguments(f.Text[start..(end - 1)]);
                string cls = ClassDeclaration().Match(f.Text).Groups[1].Value;
                if (args.Count != 4 || scan.Resolve(args[0], f.Name, cls) is not { } x || scan.Resolve(args[1], f.Name, cls) is not { } y || scan.Resolve(args[2], f.Name, cls) is not { } z) continue;
                var turn = Regex.Match(args[3], @"^new\s+Rotation3d\s*\((.*)\)$", RegexOptions.Singleline);
                if (!turn.Success || SplitArguments(turn.Groups[1].Value) is not { Count: 3 } rpy || scan.Resolve(rpy[1], f.Name, cls) is not { } pitch || scan.Resolve(rpy[2], f.Name, cls) is not { } yaw) continue;
                // WPILib counts pitch positive nose-down.
                scan.CameraPoses[m.Groups[1].Value] = (x, y, z, -pitch * 180 / Math.PI, yaw * 180 / Math.PI, $"{f.Name}:{Line(f.Text, m.Index)}");
            }
        foreach (var f in java)
            foreach (var table in TablePut().Matches(f.Text).GroupBy(m => m.Groups[1].Value))
            {
                var points = table.Select(m => (double.Parse(m.Groups[2].Value, CultureInfo.InvariantCulture), double.Parse(m.Groups[3].Value, CultureInfo.InvariantCulture))).ToList();
                if (points.Count >= 3) scan.Tables.Add((table.Key, $"{f.Name}:{Line(f.Text, table.First().Index)}", points));
            }
        scan.NameGroups();
        var settings = files.FirstOrDefault(f => f.Key.EndsWith("pathplanner/settings.json", StringComparison.OrdinalIgnoreCase));
        if (settings.Value != null) scan.PathPlanner = ReadPathPlanner(settings.Key, settings.Value, scan.Notes);
        return scan;
    }

    // ---------------------------------------------------------------------------------------------

    [GeneratedRegex(@"(\w+)\s*\.\s*put\s*\(\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*\)")]
    private static partial Regex TablePut();
    [GeneratedRegex(@"""(limelight[\w-]*)""")]
    private static partial Regex LimelightName();
    [GeneratedRegex(@"\bfinal\s+[\w.<>]+\s+(\w+)\s*=\s*([^;]+);")]
    private static partial Regex ConstantDeclaration();
    [GeneratedRegex(@"\b(?:class|interface|enum|record)\s+(\w+)")]
    private static partial Regex ClassDeclaration();
    [GeneratedRegex(@"(\w+)\s*=\s*new\s+TalonFX\s*\(\s*([^,()]+(?:\([^()]*\))?)\s*(?:,\s*([^()]+?))?\s*\)")]
    private static partial Regex TalonConstruction();
    [GeneratedRegex(@"new\s+CANDevice\s*\(\s*([^,()]+)\s*(?:,\s*([^()]+?))?\s*\)\s*(?:,\s*InvertedValue\.(\w+))?")]
    private static partial Regex CanDeviceConstruction();
    [GeneratedRegex(@"(\w+)\s*\.\s*setControl\s*\(\s*new\s+(?:Strict)?Follower\s*\(\s*([^,]+?)\s*,\s*([\w.]+)\s*\)")]
    private static partial Regex FollowerControl();
    [GeneratedRegex(@"(\w+)\s*\.\s*getConfigurator\s*\(\s*\)\s*\.\s*apply\s*\(\s*(\w+)")]
    private static partial Regex ConfigApply();
    [GeneratedRegex(@"(\w+)\s*\.\s*(?:Feedback\s*\.\s*)?(SensorToMechanismRatio|StatorCurrentLimit|ForwardSoftLimitThreshold|ReverseSoftLimitThreshold)\s*=\s*([^;]+);")]
    private static partial Regex ConfigField();
    [GeneratedRegex(@"(\w+)\s*\.\s*(?:CurrentLimits|SoftwareLimitSwitch)\s*\.\s*(StatorCurrentLimit|ForwardSoftLimitThreshold|ReverseSoftLimitThreshold)\s*=\s*([^;]+);")]
    private static partial Regex NestedConfigField();
    [GeneratedRegex(@"fromInches\s*\(\s*([\d.]+)\s*\*\s*Math\.PI\s*\)|Inches\.of\s*\(\s*([\d.]+)\s*\*\s*Math\.PI\s*\)")]
    private static partial Regex PulleyInches();
    [GeneratedRegex(@"\.\s*name\s*=\s*""([^""]+)""")]
    private static partial Regex SubsystemName();

    /// <summary>Blanks out comments, keeping every line break so line numbers still hold.</summary>
    public static string StripComments(string text)
    {
        var chars = text.ToCharArray();
        int i = 0;
        while (i < chars.Length)
        {
            if (chars[i] == '"')
            {
                i++;
                while (i < chars.Length && chars[i] != '"' && chars[i] != '\n') i += chars[i] == '\\' ? 2 : 1;
                i++;
            }
            else if (chars[i] == '/' && i + 1 < chars.Length && chars[i + 1] == '/')
                while (i < chars.Length && chars[i] != '\n') chars[i++] = ' ';
            else if (chars[i] == '/' && i + 1 < chars.Length && chars[i + 1] == '*')
            {
                while (i < chars.Length && !(chars[i] == '*' && i + 1 < chars.Length && chars[i + 1] == '/'))
                {
                    if (chars[i] != '\n' && chars[i] != '\r') chars[i] = ' ';
                    i++;
                }
                if (i + 1 < chars.Length) { chars[i] = ' '; chars[i + 1] = ' '; }
                i += 2;
            }
            else i++;
        }
        return new string(chars);
    }

    private static int Line(string text, int index)
    {
        int line = 1;
        for (int i = 0; i < index && i < text.Length; i++) if (text[i] == '\n') line++;
        return line;
    }

    /// <summary>The class whose braces enclose a position: the innermost one.</summary>
    private static string ClassAt(string text, int index)
    {
        var stack = new List<(string Name, int Depth)>();
        string? pending = null;
        int depth = 0;
        var declarations = ClassDeclaration().Matches(text).ToDictionary(m => m.Index, m => m.Groups[1].Value);
        for (int i = 0; i < index && i < text.Length; i++)
        {
            if (declarations.TryGetValue(i, out var name)) pending = name;
            if (text[i] == '{')
            {
                depth++;
                if (pending != null) { stack.Add((pending, depth)); pending = null; }
            }
            else if (text[i] == '}')
            {
                if (stack.Count > 0 && stack[^1].Depth == depth) stack.RemoveAt(stack.Count - 1);
                depth--;
            }
        }
        return stack.Count > 0 ? stack[^1].Name : "";
    }

    private void CollectConstants(string file, string text)
    {
        foreach (Match m in ConstantDeclaration().Matches(text))
        {
            if (!_constants.TryGetValue(m.Groups[1].Value, out var list)) _constants[m.Groups[1].Value] = list = [];
            list.Add(new Constant(ClassAt(text, m.Index), m.Groups[2].Value.Trim(), file));
        }
    }

    private static readonly Dictionary<string, double> UnitScale = new(StringComparer.Ordinal)
    {
        ["Inches"] = 0.0254, ["Inch"] = 0.0254, ["Meters"] = 1, ["Meter"] = 1, ["Centimeters"] = 0.01, ["Millimeters"] = 0.001, ["Feet"] = 0.3048,
        ["Amps"] = 1, ["Rotations"] = 1, ["Volts"] = 1, ["MetersPerSecond"] = 1, ["Kilograms"] = 1, ["KilogramSquareMeters"] = 1,
    };

    /// <summary>The number an expression stands for, following constants by name. Null when it cannot be told.</summary>
    private double? Resolve(string expression, string file, string inClass, int depth = 0)
    {
        string e = expression.Trim();
        if (depth > 8 || e.Length == 0) return null;
        while (e.StartsWith('(') && e.EndsWith(')') && Balanced(e[1..^1])) e = e[1..^1].Trim();
        string number = e.Replace("_", "").TrimEnd('d', 'D', 'f', 'F', 'L', 'l');
        if (double.TryParse(number, NumberStyles.Float, CultureInfo.InvariantCulture, out double literal) && !number.Contains(' ')) return literal;
        if (e == "Math.PI") return Math.PI;
        if (e.StartsWith('-') && Resolve(e[1..], file, inClass, depth + 1) is { } negated) return -negated;
        // A value that differs in simulation: the simulator is what this is being read for, so take that branch.
        var choice = Regex.Match(e, @"^(.*?(?:isSimulation|isReal)\s*\(\s*\).*?)\?(.*):(.*)$", RegexOptions.Singleline);
        if (choice.Success && Balanced(choice.Groups[2].Value) && Balanced(choice.Groups[3].Value))
        {
            string condition = choice.Groups[1].Value.Trim();
            bool simulated = condition.Contains("isSimulation") != condition.TrimStart('(', ' ').StartsWith('!');
            return Resolve(simulated ? choice.Groups[2].Value : choice.Groups[3].Value, file, inClass, depth + 1);
        }
        // A sum or difference, split at the last such operator outside any brackets that has something to its left.
        int level = 0;
        for (int i = e.Length - 1; i > 0; i--)
        {
            if (e[i] == ')') level++;
            else if (e[i] == '(') level--;
            else if (level == 0 && (e[i] == '+' || e[i] == '-') && e[..i].TrimEnd() is { Length: > 0 } before && (char.IsLetterOrDigit(before[^1]) || before[^1] is ')' or '_' or '.') && !(before[^1] is 'e' or 'E' && before.Length > 1 && char.IsDigit(before[^2])))
            {
                double? left = Resolve(e[..i], file, inClass, depth + 1), right = Resolve(e[(i + 1)..], file, inClass, depth + 1);
                if (left == null || right == null) return null;
                return e[i] == '+' ? left + right : left - right;
            }
        }
        // A product or quotient, split at the last operator outside any brackets.
        level = 0;
        for (int i = e.Length - 1; i > 0; i--)
        {
            if (e[i] == ')') level++;
            else if (e[i] == '(') level--;
            else if (level == 0 && (e[i] == '*' || e[i] == '/'))
            {
                double? left = Resolve(e[..i], file, inClass, depth + 1), right = Resolve(e[(i + 1)..], file, inClass, depth + 1);
                if (left == null || right == null) return null;
                return e[i] == '*' ? left * right : left / right;
            }
        }
        // Lengths and conversions as WPILib and team libraries write them. Everything comes out in SI units.
        var call = Regex.Match(e, @"^(?:\w+\.)*(Length\.fromInches|Units\.inchesToMeters|Length\.fromMeters|Length\.fromFeet|Units\.feetToMeters|Units\.degreesToRadians|Units\.rotationsToRadians)\s*\((.*)\)$", RegexOptions.Singleline);
        if (call.Success && Balanced(call.Groups[2].Value))
            return Resolve(call.Groups[2].Value, file, inClass, depth + 1) * call.Groups[1].Value switch
            {
                "Length.fromInches" or "Units.inchesToMeters" => 0.0254,
                "Length.fromFeet" or "Units.feetToMeters" => 0.3048,
                "Units.degreesToRadians" => Math.PI / 180,
                "Units.rotationsToRadians" => 2 * Math.PI,
                _ => 1,
            };
        var getter = Regex.Match(e, @"^([A-Za-z_]\w*(?:\.[A-Za-z_]\w*)*)\s*\.\s*(getMeters|getInches|in\s*\(\s*Meters\s*\)|getX|getY)\s*\(?\s*\)?$");
        if (getter.Success)
        {
            string target = getter.Groups[1].Value, what = getter.Groups[2].Value;
            if (what is "getX" or "getY")
            {
                // A point declared as new Translation2d(x, y).
                if (!_constants.TryGetValue(target.Split('.')[^1], out var points)) return null;
                foreach (var point in points)
                {
                    var made = Regex.Match(point.Expression, @"^new\s+Translation2d\s*\((.*)\)$", RegexOptions.Singleline);
                    if (made.Success && SplitArguments(made.Groups[1].Value) is { Count: 2 } xy)
                        return Resolve(xy[what == "getX" ? 0 : 1], point.File, point.Class, depth + 1);
                }
                return null;
            }
            return Resolve(target, file, inClass, depth + 1) / (what == "getInches" ? 0.0254 : 1);
        }
        // Units.of(x), with or without a package in front.
        var unit = Regex.Match(e, @"^(?:\w+\.)*(\w+)\.of\s*\((.*)\)$", RegexOptions.Singleline);
        if (unit.Success && UnitScale.TryGetValue(unit.Groups[1].Value, out double scale))
            return Resolve(unit.Groups[2].Value, file, inClass, depth + 1) * scale;
        // A name, possibly qualified by the class that holds it.
        if (Regex.IsMatch(e, @"^[A-Za-z_]\w*(\.[A-Za-z_]\w*)*$"))
        {
            string[] parts = e.Split('.');
            if (!_constants.TryGetValue(parts[^1], out var found)) return null;
            string? qualifier = parts.Length > 1 ? parts[^2] : null;
            var candidates = qualifier != null ? found.Where(c => c.Class == qualifier).ToList()
                : found.Where(c => c.Class == inClass && c.File == file).ToList();
            if (candidates.Count == 0 && qualifier == null) candidates = found.Where(c => c.File == file).ToList();
            if (candidates.Count == 0) candidates = found;
            var values = candidates.Select(c => Resolve(c.Expression, c.File, c.Class, depth + 1)).Distinct().ToList();
            return values.Count == 1 ? values[0] : null;
        }
        return null;
    }

    private static bool Balanced(string s)
    {
        int level = 0;
        foreach (char c in s)
        {
            if (c == '(') level++;
            else if (c == ')' && --level < 0) return false;
        }
        return level == 0;
    }

    private CodeSwerve ReadSwerve(string file, string text)
    {
        string cls = ClassDeclaration().Match(text).Groups[1].Value;
        double? Value(string name) => Resolve(name, file, cls);
        int? Id(string name) => Value(name) is { } v ? (int)Math.Round(v) : null;
        var modules = ReadModules(file, text, cls);
        var bus = Regex.Match(text, @"new\s+CANBus\s*\(\s*""([^""]*)""");
        return new CodeSwerve
        {
            Source = file,
            CanBus = bus.Success ? bus.Groups[1].Value : null,
            PigeonId = Id("kPigeonId"),
            DriveRatio = Value("kDriveGearRatio"),
            SteerRatio = Value("kSteerGearRatio"),
            CouplingRatio = Value("kCoupleRatio"),
            WheelRadiusM = Value("kWheelRadius"),
            SlipCurrentA = Value("kSlipCurrent"),
            Modules = modules,
        };
    }

    /// <summary>
    /// The four modules, from the calls that create them. The generator writes
    /// createModuleConstants(steer ID, drive ID, encoder ID, offset, x, y, ...); a project may then
    /// move a module with withLocationX and withLocationY, under another name.
    /// </summary>
    private List<CodeModule> ReadModules(string file, string text, string cls)
    {
        var made = new Dictionary<string, (int Steer, int Drive, int Encoder, double? X, double? Y)>(StringComparer.Ordinal);
        foreach (Match m in Regex.Matches(text, @"(\w+)\s*=\s*(?:\w+\s*\.\s*)*createModuleConstants\s*\(([^;]*)\)\s*;", RegexOptions.Singleline))
        {
            var args = SplitArguments(m.Groups[2].Value);
            if (args.Count < 6 || Resolve(args[0], file, cls) is not { } steer || Resolve(args[1], file, cls) is not { } drive || Resolve(args[2], file, cls) is not { } encoder)
            {
                Notes.Add($"{file}:{Line(text, m.Index)}: could not read the IDs of the module '{m.Groups[1].Value}'.");
                continue;
            }
            made[m.Groups[1].Value] = ((int)Math.Round(steer), (int)Math.Round(drive), (int)Math.Round(encoder), Resolve(args[4], file, cls), Resolve(args[5], file, cls));
        }
        // A module renamed and moved: frontLeft = module_0.withLocationX(...).withLocationY(...).
        var named = new Dictionary<string, (int Steer, int Drive, int Encoder, double? X, double? Y)>(made, StringComparer.Ordinal);
        foreach (Match m in Regex.Matches(text, @"(\w+)\s*=\s*(\w+)\s*((?:\.\s*with\w+\s*\((?:[^()]|\([^()]*\))*\)\s*)+);", RegexOptions.Singleline))
        {
            if (!made.TryGetValue(m.Groups[2].Value, out var module)) continue;
            foreach (Match with in Regex.Matches(m.Groups[3].Value, @"\.\s*withLocation(X|Y)\s*\(((?:[^()]|\([^()]*\))*)\)"))
            {
                double? value = Resolve(with.Groups[2].Value, file, cls);
                module = with.Groups[1].Value == "X" ? module with { X = value } : module with { Y = value };
            }
            named.Remove(m.Groups[2].Value);
            named[m.Groups[1].Value] = module;
        }

        var modules = new List<CodeModule>();
        foreach (var (name, module) in named)
        {
            if (module.X is not { } x || module.Y is not { } y)
            {
                Notes.Add($"{file}: the position of the module '{name}' could not be worked out.");
                continue;
            }
            // Which corner: by its name when that says, otherwise by where it is.
            string n = name.ToLowerInvariant();
            string corner = (n.Contains("front") ? "f" : n.Contains("back") || n.Contains("rear") ? "b" : x >= 0 ? "f" : "b") + (n.Contains("left") ? "l" : n.Contains("right") ? "r" : y >= 0 ? "l" : "r");
            if (modules.Any(existing => existing.Name == corner)) { Notes.Add($"{file}: two modules both look like the {corner} corner."); continue; }
            modules.Add(new CodeModule(corner, module.Drive, module.Steer, module.Encoder, x, y));
        }
        if (modules.Count != 4) Notes.Add($"{file}: found {modules.Count} of the four swerve modules.");
        return [.. modules.OrderBy(m => Array.IndexOf(["fl", "fr", "bl", "br"], m.Name))];
    }

    private static List<string> SplitArguments(string text)
    {
        var args = new List<string>();
        int level = 0, start = 0;
        for (int i = 0; i < text.Length; i++)
        {
            if (text[i] is '(' or '[' or '{') level++;
            else if (text[i] is ')' or ']' or '}') level--;
            else if (text[i] == ',' && level == 0) { args.Add(text[start..i].Trim()); start = i + 1; }
        }
        if (text[start..].Trim().Length > 0) args.Add(text[start..].Trim());
        return args;
    }

    private sealed class FoundMotor
    {
        public required string Field, File, Class;
        public required int Id, Line;
        public string Bus = "";
        public string? LeaderField;
        public int? LeaderId;
        public bool Opposed;
    }

    private void ReadMotors(string file, string text)
    {
        var motors = new List<FoundMotor>();
        string topClass = ClassDeclaration().Match(text).Groups[1].Value;
        string BusOf(string argument)
        {
            var literal = Regex.Match(argument, @"""([^""]*)""");
            return literal.Success ? literal.Groups[1].Value : argument.Trim().Length > 0 ? Swerve?.CanBus ?? "" : "";
        }
        foreach (Match m in TalonConstruction().Matches(text))
        {
            string cls = ClassAt(text, m.Index);
            if (Resolve(m.Groups[2].Value, file, cls) is not { } id)
            {
                Notes.Add($"{file}:{Line(text, m.Index)}: a TalonFX named '{m.Groups[1].Value}' has an ID that could not be worked out ({m.Groups[2].Value.Trim()}).");
                continue;
            }
            motors.Add(new FoundMotor { Field = m.Groups[1].Value, File = file, Class = topClass, Id = (int)Math.Round(id), Line = Line(text, m.Index), Bus = BusOf(m.Groups[3].Value) });
        }
        // SCREAMLib style: each subsystem is a configuration object with a master, perhaps slaves, and its settings.
        var masters = Regex.Matches(text, @"(\w+)\s*\.\s*masterConstants\s*=\s*([^;]+);", RegexOptions.Singleline);
        foreach (Match master in masters)
        {
            string config = master.Groups[1].Value;
            var first = CanDeviceConstruction().Match(master.Groups[2].Value);
            if (!first.Success || Resolve(first.Groups[1].Value, file, topClass) is not { } masterId)
            {
                Notes.Add($"{file}:{Line(text, master.Index)}: the master device of {config} has an ID that could not be worked out.");
                continue;
            }
            var group = new CodeMotorGroup { Name = config, Source = $"{file}:{Line(text, master.Index)}", Motors = [(int)Math.Round(masterId)], Bus = BusOf(first.Groups[2].Value) };
            foreach (Match slaves in Regex.Matches(text, @"\b" + Regex.Escape(config) + @"\s*\.\s*slaveConstants\s*=\s*([^;]+);", RegexOptions.Singleline))
                foreach (Match slave in CanDeviceConstruction().Matches(slaves.Groups[1].Value))
                {
                    if (Resolve(slave.Groups[1].Value, file, topClass) is not { } id) { Notes.Add($"{file}:{Line(text, slaves.Index)}: a follower in {config} has an ID that could not be worked out."); continue; }
                    group.Motors.Add((int)Math.Round(id));
                    if (slave.Groups[3].Value.Length > 0 && first.Groups[3].Value.Length > 0 && slave.Groups[3].Value != first.Groups[3].Value) group.Opposed.Add((int)Math.Round(id));
                }
            string? declared = null;
            foreach (Match set in Regex.Matches(text, @"\b" + Regex.Escape(config) + @"\s*\.\s*(\w+)\s*=\s*([^;]+);", RegexOptions.Singleline))
            {
                string field = set.Groups[1].Value, value = set.Groups[2].Value.Trim();
                if (field == "name" && Regex.Match(value, @"^""([^""]+)""$") is { Success: true } text0) declared = text0.Groups[1].Value;
                else if (field == "sensorToMechRatio") group.SensorToMechanismRatio = Resolve(value, file, topClass);
                else if (field == "statorCurrentLimit") group.StatorLimitA = Resolve(value, file, topClass);
                else if (field == "maxUnitsLimit") group.ForwardSoftLimit = Resolve(value, file, topClass);
                else if (field == "minUnitsLimit") group.ReverseSoftLimit = Resolve(value, file, topClass);
            }
            // A wheel or drum size the same file works with: a diameter given by name or multiplied by pi.
            var diameter = Regex.Match(text, @"\b\w*DIAMETER\w*\s*=\s*([^;]+);", RegexOptions.IgnoreCase);
            if (masters.Count == 1 && diameter.Success && Resolve(diameter.Groups[1].Value, file, topClass) is > 0 and var d)
            {
                group.PulleyDiameterM = d;
                group.PulleySource = $"{file}:{Line(text, diameter.Index)}";
            }
            // Each configuration is named for itself, however many share a file.
            _groupOwners[group] = (topClass + "." + config, declared ?? Regex.Replace(config, "_?CONFIG$", "", RegexOptions.IgnoreCase));
            Groups.Add(group);
        }
        var devices = CanDeviceConstruction().Matches(text);
        if (devices.Count > 0 && masters.Count == 0)
        {
            int slaves = text.IndexOf("slaveConstants", StringComparison.Ordinal);
            string? masterInvert = null;
            FoundMotor? master = null;
            foreach (Match m in devices)
            {
                if (Resolve(m.Groups[1].Value, file, ClassAt(text, m.Index)) is not { } id)
                {
                    Notes.Add($"{file}:{Line(text, m.Index)}: a CAN device has an ID that could not be worked out ({m.Groups[1].Value.Trim()}).");
                    continue;
                }
                var motor = new FoundMotor { Field = "device" + (int)id, File = file, Class = topClass, Id = (int)Math.Round(id), Line = Line(text, m.Index), Bus = BusOf(m.Groups[2].Value) };
                bool isSlave = slaves >= 0 && m.Index > slaves && master != null;
                if (!isSlave) { master = motor; masterInvert = m.Groups[3].Value; }
                else
                {
                    motor.LeaderId = master!.Id;
                    motor.Opposed = m.Groups[3].Value.Length > 0 && masterInvert is { Length: > 0 } && m.Groups[3].Value != masterInvert;
                }
                motors.Add(motor);
            }
        }
        if (motors.Count == 0) return;

        foreach (Match m in FollowerControl().Matches(text))
        {
            if (motors.FirstOrDefault(x => x.Field == m.Groups[1].Value) is not { } follower) continue;
            var viaField = Regex.Match(m.Groups[2].Value, @"^(\w+)\s*\.\s*getDeviceID\s*\(\s*\)$");
            if (viaField.Success) follower.LeaderField = viaField.Groups[1].Value;
            else if (Resolve(m.Groups[2].Value, file, follower.Class) is { } id) follower.LeaderId = (int)Math.Round(id);
            string how = m.Groups[3].Value;
            follower.Opposed = how.EndsWith("Opposed", StringComparison.Ordinal) || how == "true";
        }

        // Which configuration object goes to which motor, and what it sets.
        var appliedTo = new Dictionary<string, List<string>>(StringComparer.Ordinal);
        foreach (Match m in ConfigApply().Matches(text))
        {
            if (!appliedTo.TryGetValue(m.Groups[2].Value, out var list)) appliedTo[m.Groups[2].Value] = list = [];
            list.Add(m.Groups[1].Value);
        }
        var settings = ConfigField().Matches(text).Concat(NestedConfigField().Matches(text))
            .Select(m => (Config: m.Groups[1].Value, Field: m.Groups[2].Value, Value: Resolve(m.Groups[3].Value, file, topClass)))
            .Where(s => s.Value != null).ToList();

        var pulley = PulleyInches().Match(text);
        foreach (var leader in motors.Where(x => x.LeaderField == null && x.LeaderId == null))
        {
            var followers = motors.Where(x => x != leader && (x.LeaderField == leader.Field || x.LeaderId == leader.Id)).ToList();
            var group = new CodeMotorGroup
            {
                Name = leader.Field,
                Source = $"{file}:{leader.Line}",
                Motors = [leader.Id, .. followers.Select(f => f.Id)],
                Opposed = followers.Where(f => f.Opposed).Select(f => f.Id).ToList(),
                Bus = leader.Bus,
            };
            foreach (var s in settings)
            {
                bool forThis = appliedTo.TryGetValue(s.Config, out var targets) ? targets.Contains(leader.Field)
                    : motors.Count(x => x.LeaderField == null && x.LeaderId == null) == 1;
                if (!forThis) continue;
                if (s.Field == "SensorToMechanismRatio") group.SensorToMechanismRatio = s.Value;
                else if (s.Field == "StatorCurrentLimit") group.StatorLimitA = s.Value;
                else if (s.Field == "ForwardSoftLimitThreshold") group.ForwardSoftLimit = s.Value;
                else if (s.Field == "ReverseSoftLimitThreshold") group.ReverseSoftLimit = s.Value;
            }
            if (pulley.Success && motors.Count(x => x.LeaderField == null && x.LeaderId == null) == 1)
            {
                string inches = pulley.Groups[1].Success ? pulley.Groups[1].Value : pulley.Groups[2].Value;
                group.PulleyDiameterM = double.Parse(inches, CultureInfo.InvariantCulture) * 0.0254;
                group.PulleySource = $"{file}:{Line(text, pulley.Index)}";
            }
            _groupOwners[group] = (topClass, SubsystemName().Match(text) is { Success: true } n ? n.Groups[1].Value : null);
            Groups.Add(group);
        }
    }

    private readonly Dictionary<CodeMotorGroup, (string Class, string? Declared)> _groupOwners = [];

    /// <summary>A class that runs one set of motors lends it its name; a class with several keeps the field names.</summary>
    private void NameGroups()
    {
        foreach (var byClass in Groups.GroupBy(g => _groupOwners[g].Class))
        {
            if (byClass.Count() != 1) continue;
            var (cls, declared) = _groupOwners[byClass.First()];
            string name = declared ?? Regex.Replace(cls, "(Config|Constants|Subsystem)$", "");
            if (name.Length > 0) byClass.First().Name = char.ToLowerInvariant(name[0]) + name[1..];
        }
        foreach (var clash in Groups.GroupBy(g => g.Name).Where(g => g.Count() > 1))
        {
            int n = 0;
            foreach (var g in clash) g.Name += ++n;
        }
    }

    private static CodePathPlanner? ReadPathPlanner(string path, string json, List<string> notes)
    {
        try
        {
            using var doc = JsonDocument.Parse(json);
            var root = doc.RootElement;
            double? Number(string name) => root.TryGetProperty(name, out var v) && v.ValueKind == JsonValueKind.Number ? v.GetDouble() : null;
            return new CodePathPlanner
            {
                Source = "pathplanner/settings.json",
                MassKg = Number("robotMass"),
                MoiKgM2 = Number("robotMOI"),
                WheelRadiusM = Number("driveWheelRadius"),
                DriveGearing = Number("driveGearing"),
                WheelCof = Number("wheelCOF"),
                DriveCurrentLimitA = Number("driveCurrentLimit"),
                DriveMotorType = root.TryGetProperty("driveMotorType", out var t) && t.ValueKind == JsonValueKind.String ? t.GetString() : null,
            };
        }
        catch (JsonException e)
        {
            notes.Add($"{path} could not be read: {e.Message}");
            return null;
        }
    }
}
