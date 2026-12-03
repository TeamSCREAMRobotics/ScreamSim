using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using Godot;
using ScreamSim.Core.Model;

namespace ScreamSim.App;

/// <summary>
/// The robot's physical numbers, editable in the app: weight, grip, ratios, the shooter, the cameras.
/// Saving changes only those values in the settings file (the rest of the file is left exactly as it
/// was, and the first save keeps a copy beside it) and reloads the robot. The robot code keeps running.
/// </summary>
public partial class SettingsPanel : PanelContainer
{
    private sealed class Item
    {
        public required string Path, Label;
        public string Help = "", Unit = "";
        public double Min = double.NegativeInfinity, Max = double.PositiveInfinity;
        public double? Was;
        public bool Whole, Optional;
        /// <summary>For one number of a list: the list as it stands and this number's place in it.</summary>
        public double[]? List;
        public int Place;
        public Func<double, string>? Also;
        public LineEdit? Edit;
        public CheckButton? Toggle;
        public bool WasOn;
        public Label Note = null!;

        public bool Changed => Toggle != null ? Toggle.ButtonPressed != WasOn : Value != Was;
        public string? Problem;
        /// <summary>The number typed, or null for an empty box.</summary>
        public double? Value;
    }

    private readonly RobotConfig _config;
    private readonly string _file;
    private readonly Action _saved, _closed;
    private readonly List<Item> _items = [];
    private VBoxContainer _form = null!;
    private Button _save = null!, _discard = null!;
    private Label _foot = null!;

    public SettingsPanel(RobotConfig config, string file, Action saved, Action closed)
    {
        _config = config;
        _file = file;
        _saved = saved;
        _closed = closed;
    }

    public override void _Ready()
    {
        AddThemeStyleboxOverride("panel", Ui.Box(new Color(0.09f, 0.10f, 0.12f, 0.96f), 8, 14, Ui.Edge));
        var column = Ui.Column(8);
        AddChild(column);

        var close = Ui.Button("Close", "Close without saving (Esc).", _closed);
        var title = Ui.Text("Robot settings", 20);
        title.SizeFlagsHorizontal = SizeFlags.ExpandFill;
        column.AddChild(Ui.Row(8, title, close));
        column.AddChild(Ui.Text($"The physical numbers the simulator uses for {_config.Name}. Saving writes them to {Path.GetFileName(_file)} and reloads the robot; your robot code keeps running.", 13, Ui.Dim, wrap: true));

        var scroll = new ScrollContainer { SizeFlagsVertical = SizeFlags.ExpandFill, HorizontalScrollMode = ScrollContainer.ScrollMode.Disabled };
        column.AddChild(scroll);
        _form = Ui.Column(4);
        _form.SizeFlagsHorizontal = SizeFlags.ExpandFill;
        scroll.AddChild(Ui.Margin(_form, 0));
        Fill();

        _foot = Ui.Text("", 13, Ui.Dim, wrap: true);
        column.AddChild(_foot);
        _save = Ui.Button("Save and reload robot", "Write the changed values to the settings file and put the robot back at its start.", Save, Ui.Accent);
        _discard = Ui.Button("Undo changes", "Put every box back to what the file says.", () => { foreach (var i in _items) Reset(i); Check(); });
        column.AddChild(Ui.Row(8, _save, _discard));
        Check();
    }

    // ---------------------------------------------------------------------------------------------
    // What can be changed

    private void Fill()
    {
        var c = _config;
        const double LbPerKg = 2.20462;

        Section("Robot");
        Number("chassis.massKg", "Weight", c.Chassis.MassKg, "kg", 5, 100, "The whole robot as it drives: battery and bumpers included.", also: v => $"{v * LbPerKg:F0} lb");
        Number("chassis.yawInertiaKgM2", "Resistance to spinning", c.Chassis.YawInertiaKgM2, "kg·m²", 0.2, 40, "How hard the robot is to start and stop turning. Heavy things far from the centre (modules, bumpers) raise it. Most swerve robots are between 4 and 12.");
        double[] start = [.. c.Chassis.StartPose, 0, 0, 0];
        start = start[..3];
        Number("chassis.startPose", "Start: distance from the blue wall", start[0], "m", 0, 17, "Where the robot is put on Reset, on the blue alliance. Red starts at the same spot seen from the other end.", list: start, place: 0);
        Number("chassis.startPose", "Start: distance from the right-hand edge", start[1], "m", 0, 8.5, "Measured from the edge on blue's right.", list: start, place: 1);
        Number("chassis.startPose", "Start: facing", start[2], "°", -360, 360, "0 faces away from the blue wall; positive turns left.", list: start, place: 2);

        Section("Drive");
        Number("drivetrain.wheelFriction", "Wheel grip", c.Drivetrain.WheelFriction, "", 0.2, 3, "How hard the tread holds the carpet. About 1.0 to 1.3 for most treads; more lets the robot accelerate and stop harder.");
        Number("drivetrain.driveEfficiency", "Drive efficiency", c.Drivetrain.DriveEfficiency, "", 0.3, 1, "The share of motor torque that reaches the carpet after gears and bearings.");
        if (!c.Drivetrain.IsTank)
        {
            Number("drivetrain.tireSlipAngleDeg", "Tread stiffness", c.Drivetrain.TireSlipAngleDeg, "°", 1, 20, "How far a wheel must be pointed off its direction of travel before it grips sideways at full strength. Smaller is a stiffer tread.");
            Number("drivetrain.kineticFraction", "Grip while sliding", c.Drivetrain.KineticFraction, "", 0.3, 1, "Grip of a tread that has broken loose, as a fraction of its grip while rolling.");
            Number("drivetrain.frictionCoupling", "Driving eats sideways grip", c.Drivetrain.FrictionCoupling, "", 0, 1, "0: a wheel pushing as hard as it can still grips fully sideways. 1: it has no sideways grip left.");
        }

        for (int i = 0; i < c.Mechanisms.Count; i++)
        {
            var m = c.Mechanisms[i];
            string p = $"mechanisms[{i}].";
            Section(m.Name, "A part of the robot a motor moves.");
            Number(p + "ratio", "Gear ratio", m.Ratio, ": 1", 0.01, 2000, "Motor turns for one turn of the mechanism (or of its drum, if it slides).");
            Number(p + "friction", "Friction", m.Friction, "N·m", 0, 500, "Drag the motor has to overcome before the mechanism moves. 0 for none.");
            Number(p + "movingMassKg", "Weight that moves", m.MovingMassKg, "kg", 0.01, 80, "Leave empty to use the importer's estimate from the CAD.", optional: true, also: v => $"{v * LbPerKg:F1} lb");
            Number(p + "statorLimitA", "Current limit", m.StatorLimitA, "A", 1, 400, "Leave empty if the robot code already limits the motor: its limit is then the only one.", optional: true);
        }
        for (int i = 0; i < c.Rollers.Count; i++)
        {
            var r = c.Rollers[i];
            string p = $"rollers[{i}].";
            Section(r.Name, "Motors that spin something: a roller, a feeder, a flywheel.");
            Number(p + "ratio", "Gear ratio", r.Ratio, ": 1", 0.01, 2000, "Motor turns for one turn of the roller.");
            Number(p + "inertiaKgM2", "Flywheel effect", r.InertiaKgM2, "kg·m²", 0.000001, 1, "How much the spinning parts resist changing speed. A heavy flywheel is around 0.01 to 0.03; a light roller around 0.0005.");
        }
        for (int i = 0; i < c.Shooters.Count; i++)
        {
            var s = c.Shooters[i];
            string p = $"shooters[{i}].";
            Section(c.Shooters.Count == 1 ? "Shooter" : $"Shooter lane {i + 1}");
            Number(p + "launchAngleDeg", "Launch angle", s.LaunchAngleDeg, "°", 0, 90, s.Hood.Length > 0 ? $"Above level, with {s.Hood} where the CAD draws it. The hood then adds to or takes from this." : "Above level.");
            Number(p + "efficiency", "Speed kept from the wheel", s.Efficiency, "", 0.05, 1.5, "The piece's speed as a fraction of the flywheel's rim speed. One wheel against a fixed hood gives about half.");
            Number(p + "spinRatio", "Backspin", s.SpinRatio, "", -3, 3, "0 for none; about 1 for one wheel against a hood. Backspin lifts the shot and makes it stop or roll back when it lands.");
            Number(p + "spreadDeg", "Scatter", s.SpreadDeg, "°", 0, 20, "How much one shot differs from the next in direction.");
            Number(p + "feedPerSecond", "Fastest feed", s.FeedPerSecond, "/ s", 0.1, 200, "The most pieces the feeder can pass in a second.");
        }
        if (c.Shooters.Count > 0 || c.Intakes.Count > 0)
        {
            Section("Hopper");
            Number("hopper.capacity", "Most pieces it holds", c.Hopper.Capacity, "", 0, 500, "The intake stops collecting at this many.", whole: true);
            Number("hopper.preload", "Pieces at the start", c.Hopper.Preload, "", 0, 500, "What the robot is loaded with on Reset.", whole: true);
        }
        for (int i = 0; i < c.Cameras.Count; i++)
        {
            var cam = c.Cameras[i];
            string p = $"cameras[{i}].";
            Section(cam.Name, "Where the lens is on the robot, so the camera sees the tags the real one would.");
            double[] pose = [.. cam.PoseM, 0, 0, 0], rpy = [.. cam.RpyDeg, 0, 0, 0];
            pose = pose[..3]; rpy = rpy[..3];
            Number(p + "poseM", "Forward of centre", pose[0], "m", -1.5, 1.5, "Negative for behind centre.", list: pose, place: 0);
            Number(p + "poseM", "Left of centre", pose[1], "m", -1.5, 1.5, "Negative for right of centre.", list: pose, place: 1);
            Number(p + "poseM", "Above the floor", pose[2], "m", 0, 2.5, "", list: pose, place: 2);
            Number(p + "rpyDeg", "Tilted up", rpy[1], "°", -90, 90, "", list: rpy, place: 1);
            Number(p + "rpyDeg", "Turned left of straight ahead", rpy[2], "°", -360, 360, "180 looks backward; 90 looks left.", list: rpy, place: 2);
        }
        if (c.Cameras.Count > 0)
        {
            Section("Vision");
            Switch("vision.poseEstimate", "Cameras report the robot's position", c.Vision.PoseEstimate, "Off leaves the robot code with wheel odometry alone, as if the cameras were unplugged.");
            Switch("vision.targeting", "Cameras report the target they see", c.Vision.Targeting, "The tx, ty and tid values a Limelight gives for aiming.");
        }
    }

    private void Section(string title, string note = "")
    {
        _form.AddChild(new Control { CustomMinimumSize = new Vector2(0, 8) });
        _form.AddChild(Ui.Text(title, 17, Ui.Accent.Lightened(0.25f)));
        if (note.Length > 0) _form.AddChild(Ui.Text(note, 12, Ui.Dim, wrap: true));
    }

    private static string Show(double? v) => v is { } x ? x.ToString("0.######", CultureInfo.InvariantCulture) : "";

    private void Number(string path, string label, double? was, string unit, double min, double max, string help,
        bool optional = false, bool whole = false, double[]? list = null, int place = 0, Func<double, string>? also = null)
    {
        var item = new Item { Path = path, Label = label, Help = help, Unit = unit, Min = min, Max = max, Was = was, Optional = optional, Whole = whole, List = list, Place = place, Also = also, Value = was };
        var name = Ui.Text(label, 15);
        name.SizeFlagsHorizontal = SizeFlags.ExpandFill;
        name.TooltipText = help;
        name.MouseFilter = MouseFilterEnum.Stop;
        item.Edit = new LineEdit { Text = Show(was), CustomMinimumSize = new Vector2(110, 0), Alignment = HorizontalAlignment.Right, PlaceholderText = optional ? "not set" : "", TooltipText = help, SelectAllOnFocus = true };
        item.Edit.AddThemeFontSizeOverride("font_size", 15);
        item.Edit.AddThemeStyleboxOverride("normal", Ui.Box(new Color(0.16f, 0.18f, 0.21f), 5, 6, Ui.Edge));
        item.Edit.AddThemeStyleboxOverride("focus", Ui.Box(new Color(0.16f, 0.18f, 0.21f), 5, 6, Ui.Accent));
        item.Edit.TextChanged += _ => { Read(item); Check(); };
        var unitLabel = Ui.Text(unit, 13, Ui.Dim);
        unitLabel.CustomMinimumSize = new Vector2(52, 0);
        item.Note = Ui.Text("", 12, Ui.Dim, wrap: true);
        _form.AddChild(Ui.Row(8, name, item.Edit, unitLabel));
        if (help.Length > 0) _form.AddChild(Ui.Text(help, 12, Ui.Dim, wrap: true));
        _form.AddChild(item.Note);
        _items.Add(item);
        Read(item);
    }

    private void Switch(string path, string label, bool on, string help)
    {
        var item = new Item { Path = path, Label = label, Help = help, WasOn = on };
        item.Toggle = new CheckButton { Text = label, ButtonPressed = on, TooltipText = help, FocusMode = FocusModeEnum.None };
        item.Toggle.AddThemeFontSizeOverride("font_size", 15);
        item.Toggle.Toggled += _ => { Read(item); Check(); };
        item.Note = Ui.Text("", 12, Ui.Dim, wrap: true);
        _form.AddChild(item.Toggle);
        if (help.Length > 0) _form.AddChild(Ui.Text(help, 12, Ui.Dim, wrap: true));
        _form.AddChild(item.Note);
        _items.Add(item);
        Read(item);
    }

    // ---------------------------------------------------------------------------------------------
    // Checking and saving

    private void Reset(Item item)
    {
        if (item.Toggle != null) item.Toggle.SetPressedNoSignal(item.WasOn);
        else item.Edit!.Text = Show(item.Was);
        Read(item);
    }

    /// <summary>Takes what is in the box and says, under it, what is wrong with it or what it replaces.</summary>
    private void Read(Item item)
    {
        item.Problem = null;
        if (item.Toggle != null)
        {
            Tell(item, item.Changed ? $"Changed: was {(item.WasOn ? "on" : "off")}." : "", Ui.Ask);
            return;
        }
        string text = item.Edit!.Text.Trim().Replace(',', '.');
        if (text.Length == 0)
        {
            item.Value = null;
            if (!item.Optional) item.Problem = "Needs a number.";
        }
        else if (!double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out double v) || double.IsNaN(v) || double.IsInfinity(v))
        {
            item.Value = double.NaN;
            item.Problem = "That is not a number.";
        }
        else
        {
            item.Value = v;
            if (v < item.Min || v > item.Max) item.Problem = $"Must be between {Show(item.Min)} and {Show(item.Max)}.";
            else if (item.Whole && v != Math.Floor(v)) item.Problem = "Must be a whole number.";
        }
        string also = item.Value is { } shown && item.Problem == null && item.Also != null ? item.Also(shown) : "";
        if (item.Problem != null) Tell(item, item.Problem, Ui.Bad);
        else if (item.Changed) Tell(item, $"Changed: was {(item.Was == null ? "not set" : Show(item.Was) + " " + item.Unit.Trim())}." + (also.Length > 0 ? $"  Now {also}." : ""), Ui.Ask);
        else Tell(item, also, Ui.Dim);
    }

    private static void Tell(Item item, string text, Color colour)
    {
        item.Note.Text = text;
        item.Note.Visible = text.Length > 0;
        item.Note.AddThemeColorOverride("font_color", colour);
    }

    public bool HasChanges => _items.Any(i => i.Changed);

    private void Check()
    {
        int changed = _items.Count(i => i.Changed), wrong = _items.Count(i => i.Problem != null);
        _save.Disabled = changed == 0 || wrong > 0;
        _discard.Disabled = changed == 0;
        _foot.AddThemeColorOverride("font_color", wrong > 0 ? Ui.Bad : Ui.Dim);
        _foot.Text = wrong > 0 ? $"{wrong} value{(wrong == 1 ? "" : "s")} above cannot be used yet."
            : changed > 0 ? $"{changed} value{(changed == 1 ? "" : "s")} changed, not saved yet."
            : "Nothing changed.";
    }

    /// <summary>The settings file's text with the changed values put in. Throws if one cannot be placed.</summary>
    private string Apply(string text)
    {
        var listsDone = new HashSet<string>();
        foreach (var item in _items.Where(i => i.Changed))
        {
            if (item.Toggle != null) text = JsonText.Set(text, item.Path, item.Toggle.ButtonPressed ? "true" : "false");
            else if (item.List != null)
            {
                // Every number of one list is written together.
                if (!listsDone.Add(item.Path)) continue;
                var list = (double[])item.List.Clone();
                foreach (var part in _items.Where(i => i.Path == item.Path && i.Value is not null)) list[part.Place] = part.Value!.Value;
                text = JsonText.Set(text, item.Path, JsonText.Array(list));
            }
            else text = JsonText.Set(text, item.Path, item.Value is { } v ? JsonText.Number(v) : "null");
        }
        return text;
    }

    private void Save()
    {
        try
        {
            byte[] raw = File.ReadAllBytes(_file);
            bool bom = raw.Length >= 3 && raw[0] == 0xEF && raw[1] == 0xBB && raw[2] == 0xBF;
            string before = File.ReadAllText(_file);
            string after = Apply(before);
            RobotConfig.FromJson(after);                                    // it must still load
            string backup = _file + ".bak";
            if (!File.Exists(backup)) File.WriteAllText(backup, before, new System.Text.UTF8Encoding(bom));
            File.WriteAllText(_file, after, new System.Text.UTF8Encoding(bom));
        }
        catch (Exception e)
        {
            _foot.AddThemeColorOverride("font_color", Ui.Bad);
            _foot.Text = "Not saved: " + e.Message;
            return;
        }
        _saved();
    }

    /// <summary>For tests: type a value into the box with this label, as a user would.</summary>
    public bool Enter(string label, string value)
    {
        var item = _items.FirstOrDefault(i => i.Label == label && i.Edit != null);
        if (item == null) return false;
        item.Edit!.Text = value;
        Read(item);
        Check();
        return true;
    }

    public void PressSave() { if (!_save.Disabled) Save(); }
}
