using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Godot;
using ScreamSim.Core.Model;

namespace ScreamSim.App;

/// <summary>
/// The first thing a new user sees: the robots that have been imported, a way to bring in another,
/// and what has to be running for the robot to move. Picking a robot here replaces the --robot,
/// --config and --alliance command-line flags.
///
/// Test hooks (after "--"):  --start-screen  --start-pick=FOLDERNAME  --start-open  --screenshot=FILE  --after=SECONDS
/// </summary>
public partial class StartScreen : Control
{
    private sealed record Robot(string Folder, string Name, string Summary, string? Problem, List<string> Files);

    private readonly string _root;
    private readonly string[] _args;
    private readonly List<Robot> _robots = [];
    private readonly Dictionary<Robot, Button> _rows = [];
    private Robot? _picked;
    private bool _red;
    private string _file = "robot.json";

    private VBoxContainer _details = null!;
    private string? _screenshot;
    private double _screenshotAfter = 2, _since;

    public StartScreen(string robotsRoot, string[] args)
    {
        _root = robotsRoot;
        _args = args;
    }

    public override void _Ready()
    {
        SetAnchorsAndOffsetsPreset(LayoutPreset.FullRect);
        var back = new ColorRect { Color = Ui.Back };
        AddChild(back);
        back.SetAnchorsAndOffsetsPreset(LayoutPreset.FullRect);

        FindRobots();
        var remembered = new ConfigFile();
        string last = remembered.Load("user://start.cfg") == Error.Ok ? (string)remembered.GetValue("start", "robot", "") : "";
        _red = remembered.HasSectionKey("start", "red") && (bool)remembered.GetValue("start", "red", false);
        foreach (string arg in _args)
        {
            if (arg.StartsWith("--start-pick=")) last = Path.Combine(_root, arg["--start-pick=".Length..]);
            else if (arg.StartsWith("--screenshot=")) _screenshot = arg["--screenshot=".Length..];
            else if (arg.StartsWith("--after=")) _screenshotAfter = double.Parse(arg["--after=".Length..], System.Globalization.CultureInfo.InvariantCulture);
        }

        var page = Ui.Column(18);
        var frame = Ui.Margin(page, 36);
        AddChild(frame);
        frame.SetAnchorsAndOffsetsPreset(LayoutPreset.FullRect);

        page.AddChild(Ui.Column(2, Ui.Text("ScreamSim", 34), Ui.Text("Drive your real robot code on a simulated field.", 16, Ui.Dim)));

        var middle = Ui.Row(18);
        middle.SizeFlagsVertical = SizeFlags.ExpandFill;
        page.AddChild(middle);

        // Left: the robots.
        var list = Ui.Column(6);
        list.SizeFlagsHorizontal = SizeFlags.ExpandFill;
        foreach (var robot in _robots)
        {
            var row = Ui.Button($"{robot.Name}\n{Path.GetFileName(robot.Folder)}", robot.Folder, () => Pick(robot), focus: true);
            row.Alignment = HorizontalAlignment.Left;
            row.CustomMinimumSize = new Vector2(0, 58);
            _rows[robot] = row;
            list.AddChild(row);
        }
        if (_robots.Count == 0)
            list.AddChild(Ui.Text("No robot has been imported yet. Start with \"Import a new robot\" below: it needs the zip that Onshape's URDF exporter writes, and your robot code's folder.", 15, Ui.Dim, wrap: true));
        var scroll = new ScrollContainer { SizeFlagsVertical = SizeFlags.ExpandFill, HorizontalScrollMode = ScrollContainer.ScrollMode.Disabled };
        scroll.AddChild(list);
        var add = Ui.Button("+  Import a new robot", "Open the import form on a new folder. It reads your CAD export and robot code and asks for what they do not say.", () => Import(NewFolder()), focus: true);
        var left = Ui.Card(Ui.Column(10, Ui.Text("Robots", 20), scroll, add), 16, new Color(0.15f, 0.16f, 0.19f));
        left.CustomMinimumSize = new Vector2(430, 0);
        middle.AddChild(left);

        // Right: the one picked.
        _details = Ui.Column(12);
        var right = Ui.Card(_details, 22, new Color(0.15f, 0.16f, 0.19f));
        right.SizeFlagsHorizontal = SizeFlags.ExpandFill;
        middle.AddChild(right);

        page.AddChild(Ui.Card(Ui.Column(4,
            Ui.Text("What makes the robot move", 16),
            Ui.Text("1.  Your robot project starts the bridge: one line in Robot.java and one in the drivetrain (the README's \"Connect your robot code\" has both).", 14, Ui.Dim, wrap: true),
            Ui.Text("2.  In VS Code, run \"WPILib: Simulate Robot Code\". ScreamSim finds it by itself, before or after this window opens.", 14, Ui.Dim, wrap: true),
            Ui.Text("3.  Open a robot here, press Enable, and drive with a gamepad or the keyboard.", 14, Ui.Dim, wrap: true)), 16, new Color(0.15f, 0.16f, 0.19f)));

        Pick(_robots.FirstOrDefault(r => Path.GetFullPath(r.Folder) == (last.Length > 0 ? Path.GetFullPath(last) : "")) ?? _robots.FirstOrDefault());
    }

    private void FindRobots()
    {
        if (!Directory.Exists(_root)) return;
        foreach (string folder in Directory.GetDirectories(_root).OrderBy(f => f, StringComparer.OrdinalIgnoreCase))
        {
            // Every settings file in the folder: robot.json first, then variants of it kept beside it.
            var files = Directory.GetFiles(folder, "*.json").Select(Path.GetFileName).Where(f => f != null && !f.Equals("model.json", StringComparison.OrdinalIgnoreCase))
                .Select(f => f!).OrderBy(f => f.Equals("robot.json", StringComparison.OrdinalIgnoreCase) ? 0 : 1).ThenBy(f => f, StringComparer.OrdinalIgnoreCase).ToList();
            if (files.Count == 0 || !files[0].Equals("robot.json", StringComparison.OrdinalIgnoreCase)) continue;
            try
            {
                var c = RobotConfig.Load(Path.Combine(folder, "robot.json"));
                var parts = new List<string> { c.Drivetrain.IsTank ? "Tank drive" : "Swerve drive" };
                void Count(int n, string one, string many) { if (n > 0) parts.Add($"{n} {(n == 1 ? one : many)}"); }
                Count(c.Mechanisms.Count, "mechanism", "mechanisms");
                Count(c.Rollers.Count, "roller group", "roller groups");
                Count(c.Shooters.Count, "shooter lane", "shooter lanes");
                Count(c.Cameras.Count, "camera", "cameras");
                bool meshes = File.Exists(Path.Combine(folder, "model.json"));
                _robots.Add(new Robot(folder, c.Name, string.Join("   ·   ", parts), meshes ? null : "This folder has no model.json, so the robot will be drawn as a plain box. Update it from the CAD to get its shape.", files));
            }
            catch (Exception e)
            {
                _robots.Add(new Robot(folder, Path.GetFileName(folder), "", "robot.json could not be read: " + e.Message, files));
            }
        }
    }

    private string NewFolder()
    {
        for (int n = 1; ; n++)
        {
            string folder = Path.Combine(_root, n == 1 ? "new-robot" : $"new-robot-{n}");
            if (!Directory.Exists(folder)) return folder;
        }
    }

    private void Pick(Robot? robot)
    {
        _picked = robot;
        _file = "robot.json";
        foreach (var (r, row) in _rows) Ui.Paint(row, r == robot ? Ui.Accent.Darkened(0.25f) : Ui.Raised);
        ShowDetails();
    }

    private void ShowDetails()
    {
        foreach (var child in _details.GetChildren()) { _details.RemoveChild(child); child.QueueFree(); }
        if (_picked is not { } robot)
        {
            _details.AddChild(Ui.Text("Pick a robot on the left, or import one.", 16, Ui.Dim));
            return;
        }
        _details.AddChild(Ui.Column(2, Ui.Text(robot.Name, 26), Ui.Text(robot.Folder, 13, Ui.Dim)));
        if (robot.Summary.Length > 0) _details.AddChild(Ui.Text(robot.Summary, 15));
        bool broken = robot.Summary.Length == 0;
        if (robot.Problem != null) _details.AddChild(Ui.Text(robot.Problem, 14, broken ? Ui.Bad : Ui.Ask, wrap: true));

        if (!broken)
        {
            // Which side of the field it starts on.
            Button blue = null!, red = null!;
            void Side(bool isRed) { _red = isRed; Ui.Paint(blue, _red ? Ui.Raised : Ui.Blue); Ui.Paint(red, _red ? Ui.Red : Ui.Raised); }
            blue = Ui.Button("Blue", "Start on the blue alliance.", () => Side(false), focus: true);
            red = Ui.Button("Red", "Start on the red alliance: the same spot seen from the other end of the field.", () => Side(true), focus: true);
            blue.CustomMinimumSize = red.CustomMinimumSize = new Vector2(90, 0);
            Side(_red);
            var alliance = Ui.Row(8, Label("Alliance"), blue, red);
            _details.AddChild(alliance);

            if (robot.Files.Count > 1)
            {
                var files = new OptionButton { TooltipText = "robot.json is the robot. Other files in its folder are variants of it, kept to try a change without touching the original." };
                foreach (string f in robot.Files) files.AddItem(f == "robot.json" ? "robot.json  (the robot as imported)" : f);
                files.ItemSelected += i => _file = robot.Files[(int)i];
                files.AddThemeFontSizeOverride("font_size", 15);
                _details.AddChild(Ui.Row(8, Label("Settings file"), files));
            }
        }

        _details.AddChild(new Control { SizeFlagsVertical = SizeFlags.ExpandFill });
        var open = Ui.Button("Open simulator", "Load this robot onto the field.", Open, Ui.Accent, 20, focus: true);
        open.CustomMinimumSize = new Vector2(260, 54);
        open.Disabled = broken;
        var update = Ui.Button("Update from CAD or code", "Open the import form on this robot. Answers already given are kept; only what changed is asked again.", () => Import(robot.Folder), focus: true);
        _details.AddChild(Ui.Row(12, open, update));
        if (!broken) open.CallDeferred(Control.MethodName.GrabFocus);
    }

    private static Label Label(string text)
    {
        var label = Ui.Text(text, 15, Ui.Dim);
        label.CustomMinimumSize = new Vector2(110, 0);
        return label;
    }

    private void Remember()
    {
        var file = new ConfigFile();
        file.SetValue("start", "robot", _picked?.Folder ?? "");
        file.SetValue("start", "red", _red);
        file.Save("user://start.cfg");
    }

    private void Open()
    {
        if (_picked == null) return;
        Remember();
        Main.NextRobot = _picked.Folder;
        Main.NextConfig = _file;
        Main.NextRed = _red;
        Main.NextManageDs = true;
        Main.NextImport = false;
        Main.NextStart = false;
        GetTree().ReloadCurrentScene();
    }

    private void Import(string folder)
    {
        Main.NextRobot = folder;
        Main.NextConfig = null;
        Main.NextImport = true;
        Main.NextStart = false;
        GetTree().ReloadCurrentScene();
    }

    public override void _Process(double delta)
    {
        _since += delta;
        // --start-open: press Open as a user would, to test the way from here into the simulator.
        if (_since > 0.5 && System.Array.IndexOf(_args, "--start-open") >= 0) { Open(); return; }
        if (_screenshot != null && _since > _screenshotAfter)
        {
            GetViewport().GetTexture().GetImage().SavePng(_screenshot);
            GetTree().Quit();
        }
    }
}
