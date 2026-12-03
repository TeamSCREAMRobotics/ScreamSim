using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Threading.Tasks;
using Godot;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Import;
using ScreamSim.Core.Model;

namespace ScreamSim.App;

/// <summary>
/// The import form. Give it an Onshape URDF export and the robot's code and it fills in everything
/// those two settle, says where each value came from, and asks for the rest. Nothing is saved while
/// a question is open. All the deciding is done by <see cref="ImportDraft"/>; this class draws it.
///
/// Command line (after "--"):  --import  --import-zip=FILE  --import-code=FOLDER|ZIP
/// For tests:  --import-set=KEY=VALUE  --import-confirm  --import-go  --import-open  --import-scroll=PIXELS  --import-joint=NAME
/// </summary>
public partial class ImportScreen : Control
{
    private static readonly Color Good = new(0.36f, 0.78f, 0.45f), Ask = new(0.98f, 0.72f, 0.2f), Missing = new(0.95f, 0.38f, 0.35f), Dim = new(0.62f, 0.65f, 0.7f);

    private readonly string _robotFolder;
    private readonly string[] _args;
    private LineEdit _zip = null!, _code = null!, _folder = null!;
    private Button _read = null!, _run = null!, _next = null!, _open = null!;
    private Label _status = null!, _findings = null!, _left = null!;
    private VBoxContainer _form = null!;
    private ScrollContainer _scroll = null!;
    private ProgressBar _bar = null!;

    private ImportDraft? _draft;
    private UrdfPackage? _package;
    private readonly Dictionary<DraftField, (ColorRect Dot, Label Source, Button Confirm, Control Row)> _rows = [];
    private readonly HashSet<string> _unfolded = [];

    // Work that takes seconds runs off the main thread; the screen polls for what it produced.
    private Task<(UrdfPackage Package, ImportDraft Draft)>? _reading;
    private Task<(RobotModel Model, BakeResult Bake)>? _previewing;
    private Task<string>? _importing;
    private Task<PieceStudy?>? _studying;
    private string _studyingKey = "";
    private volatile string _progressText = "";
    private volatile float _progress;
    private string? _importedFolder;

    // Preview.
    private SubViewport _view = null!;
    private Node3D _robot = null!, _front = null!, _overlay = null!;
    private Camera3D _camera = null!;
    private Label _previewNote = null!;
    private RobotModel? _previewModel;
    private readonly Dictionary<string, Node3D> _bodies = [];
    private string? _joint;
    private int _jointMode;        // 0 sweep, 1 lower, 2 upper
    private double _sweep;
    private float _yaw = 0.9f, _pitch = 0.5f, _distance = 3.0f;

    // Test hooks.
    private readonly List<(string Key, string Value)> _set = [];
    private bool _confirmAll, _go, _hooksApplied;
    private int _scrollTo = -1;
    private string? _screenshot;
    private double _screenshotAfter = 3, _sinceReady = -1;

    public ImportScreen(string robotFolder, string[] args)
    {
        _robotFolder = robotFolder;
        _args = args;
    }

    public override void _Ready()
    {
        SetAnchorsAndOffsetsPreset(LayoutPreset.FullRect);
        var back = new ColorRect { Color = new Color(0.11f, 0.12f, 0.14f) };
        AddChild(back);
        back.SetAnchorsAndOffsetsPreset(LayoutPreset.FullRect);

        var split = new HBoxContainer();
        split.AddThemeConstantOverride("separation", 0);
        AddChild(split);
        split.SetAnchorsAndOffsetsPreset(LayoutPreset.FullRect);

        var left = new MarginContainer { CustomMinimumSize = new Vector2(860, 0) };
        foreach (string side in new[] { "left", "right", "top", "bottom" }) left.AddThemeConstantOverride("margin_" + side, 14);
        split.AddChild(left);
        var column = new VBoxContainer();
        column.AddThemeConstantOverride("separation", 8);
        left.AddChild(column);

        column.AddChild(Text("Import a robot", 22));
        column.AddChild(Text("Give the CAD export and the robot code. Everything they settle is filled in; you are asked for the rest.", 14, Dim, wrap: true));

        var saved = LoadPaths().GetValueOrDefault(Path.GetFullPath(_robotFolder));
        _folder = PathRow(column, "Robot folder", _robotFolder, folder: true, "Where robot.json, model.json and the meshes go. A robot.json already there supplies earlier answers.");
        _zip = PathRow(column, "CAD export (.zip)", saved?.Zip ?? "", folder: false, "The zip Onshape's URDF exporter writes.");
        _code = PathRow(column, "Robot code", saved?.Code ?? "", folder: true, "The WPILib project's folder, or a zip of it. Optional, but without it every CAN ID and ratio has to be typed in.");

        var actions = new HBoxContainer();
        actions.AddThemeConstantOverride("separation", 10);
        column.AddChild(actions);
        _read = new Button { Text = "Read CAD and code" };
        _read.Pressed += StartReading;
        actions.AddChild(_read);
        _status = Text("", 14, Dim);
        _status.SizeFlagsHorizontal = SizeFlags.ExpandFill;
        _status.ClipText = true;
        _status.TextOverrunBehavior = TextServer.OverrunBehavior.TrimEllipsis;
        actions.AddChild(_status);

        _findings = Text("", 13, Dim, wrap: true);
        column.AddChild(_findings);

        _scroll = new ScrollContainer { SizeFlagsVertical = SizeFlags.ExpandFill, HorizontalScrollMode = ScrollContainer.ScrollMode.Disabled };
        column.AddChild(_scroll);
        _form = new VBoxContainer { SizeFlagsHorizontal = SizeFlags.ExpandFill };
        _form.AddThemeConstantOverride("separation", 4);
        _scroll.AddChild(_form);

        var foot = new HBoxContainer();
        foot.AddThemeConstantOverride("separation", 10);
        column.AddChild(foot);
        _left = Text("", 15);
        foot.AddChild(_left);
        _next = new Button { Text = "Go to next", Visible = false };
        _next.Pressed += ScrollToNextOpen;
        foot.AddChild(_next);
        _bar = new ProgressBar { MinValue = 0, MaxValue = 1, CustomMinimumSize = new Vector2(180, 0), SizeFlagsHorizontal = SizeFlags.ExpandFill, Visible = false, ShowPercentage = false };
        foot.AddChild(_bar);
        foot.AddChild(new Control { SizeFlagsHorizontal = SizeFlags.ExpandFill });
        _run = new Button { Text = "Import", Disabled = true };
        _run.Pressed += StartImport;
        foot.AddChild(_run);
        _open = new Button { Text = "Open in simulator", Visible = false };
        _open.Pressed += () => { Main.NextRobot = _importedFolder; Main.NextImport = false; GetTree().ReloadCurrentScene(); };
        foot.AddChild(_open);
        var robots = new Button { Text = "Back to robots", TooltipText = "Leave the form and go to the list of robots. Nothing is saved until Import is pressed." };
        robots.Pressed += () => { Main.NextRobot = null; Main.NextImport = null; Main.NextStart = true; GetTree().ReloadCurrentScene(); };
        foot.AddChild(robots);

        BuildPreview(split);

        foreach (string arg in _args)
        {
            if (arg.StartsWith("--import-zip=")) _zip.Text = arg["--import-zip=".Length..];
            else if (arg.StartsWith("--import-code=")) _code.Text = arg["--import-code=".Length..];
            else if (arg.StartsWith("--import-set=") && arg.IndexOf('=', 13) is > 0 and var eq) _set.Add((arg[13..eq], arg[(eq + 1)..]));
            else if (arg.StartsWith("--import-set-later=") && arg.IndexOf('=', 19) is > 0 and var eq2) _setLater.Add((arg[19..eq2], arg[(eq2 + 1)..]));
            else if (arg == "--import-confirm") _confirmAll = true;
            else if (arg == "--import-go") _go = true;
            else if (arg.StartsWith("--import-scroll=")) _scrollTo = int.Parse(arg["--import-scroll=".Length..]);
            else if (arg.StartsWith("--import-joint=")) _joint = arg["--import-joint=".Length..];
            else if (arg.StartsWith("--import-click="))
            {
                // x,y,seconds after the form is up: a real mouse click, to test the controls themselves.
                var v = arg["--import-click=".Length..].Split(',').Select(x => double.Parse(x, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
                _clicks.Add((new Vector2((float)v[0], (float)v[1]), v[2]));
            }
            else if (arg.StartsWith("--import-type=")) _typing.Add((arg["--import-type=".Length..arg.LastIndexOf(',')], double.Parse(arg[(arg.LastIndexOf(',') + 1)..], System.Globalization.CultureInfo.InvariantCulture)));
            else if (arg.StartsWith("--screenshot=")) _screenshot = arg["--screenshot=".Length..];
            else if (arg.StartsWith("--after=")) _screenshotAfter = double.Parse(arg["--after=".Length..], System.Globalization.CultureInfo.InvariantCulture);
        }
        if (_zip.Text.Length > 0 && (_args.Any(a => a.StartsWith("--import-zip=")))) StartReading();
        UpdateFoot();
    }

    // ---------------------------------------------------------------------------------------------
    // Small pieces

    private static Label Text(string text, int size, Color? colour = null, bool wrap = false)
    {
        var label = new Label { Text = text };
        label.AddThemeFontSizeOverride("font_size", size);
        if (colour is { } c) label.AddThemeColorOverride("font_color", c);
        if (wrap) { label.AutowrapMode = TextServer.AutowrapMode.WordSmart; label.CustomMinimumSize = new Vector2(200, 0); label.SizeFlagsHorizontal = SizeFlags.ExpandFill; }
        return label;
    }

    private LineEdit PathRow(VBoxContainer parent, string label, string value, bool folder, string tip)
    {
        var row = new HBoxContainer();
        row.AddThemeConstantOverride("separation", 8);
        parent.AddChild(row);
        var name = Text(label, 14);
        name.CustomMinimumSize = new Vector2(150, 0);
        row.AddChild(name);
        var edit = new LineEdit { Text = value, SizeFlagsHorizontal = SizeFlags.ExpandFill, TooltipText = tip };
        row.AddChild(edit);
        var browse = new Button { Text = "Browse" };
        browse.Pressed += () =>
        {
            var dialog = new FileDialog
            {
                Access = FileDialog.AccessEnum.Filesystem,
                FileMode = folder ? FileDialog.FileModeEnum.OpenDir : FileDialog.FileModeEnum.OpenFile,
                UseNativeDialog = true,
                Title = label,
            };
            if (!folder) dialog.Filters = ["*.zip"];
            if (Directory.Exists(edit.Text)) dialog.CurrentDir = edit.Text;
            else if (Path.GetDirectoryName(edit.Text) is { Length: > 0 } dir && Directory.Exists(dir)) dialog.CurrentDir = dir;
            dialog.FileSelected += path => edit.Text = path;
            dialog.DirSelected += path => edit.Text = path;
            AddChild(dialog);
            dialog.PopupCentered(new Vector2I(900, 600));
        };
        row.AddChild(browse);
        return edit;
    }

    private void Say(string text, Color? colour = null)
    {
        if (text != _status.Text) GD.Print("import: " + text);
        _status.Text = text;
        _status.TooltipText = text;
        _status.AddThemeColorOverride("font_color", colour ?? Dim);
    }

    /// <summary>What the field package says about the game: the piece, and how high it has to be thrown.</summary>
    private static ImportContext? FieldContext()
    {
        string file = Path.GetFullPath(Path.Combine(ProjectSettings.GlobalizePath("res://"), "..", "fields", "2026-rebuilt", "field.json"));
        if (!File.Exists(file)) return null;
        var field = ScreamSim.Core.Game.FieldDefinition.FromJson(File.ReadAllText(file));
        double? rim = field.Goals.Select(h => h.RimHeightM > 0 ? h.RimHeightM : h.FloorHeightM).Cast<double?>().FirstOrDefault();
        return new ImportContext(field.FuelDiameterM, field.FuelMassKg, rim, "the " + field.Name + " field");
    }

    // Answers are written to disk as they are given, so closing the window or updating the simulator loses nothing.
    private string AnswersFile =>
        Path.Combine(ProjectSettings.GlobalizePath("user://"), "import-answers-" + Convert.ToHexString(System.Security.Cryptography.SHA1.HashData(System.Text.Encoding.UTF8.GetBytes(Path.GetFullPath(_folder.Text.Trim().Trim('"')).ToLowerInvariant())))[..12] + ".json");
    private Dictionary<string, SavedAnswer> _saved = [];

    private void SaveAnswers()
    {
        if (_draft == null || _testing) return;
        try { File.WriteAllText(AnswersFile, JsonSerializer.Serialize(_draft.Answers())); }
        catch (IOException) { }
    }

    private void LoadAnswers()
    {
        _saved = [];
        if (_testing) return;
        try { _saved = JsonSerializer.Deserialize<Dictionary<string, SavedAnswer>>(File.ReadAllText(AnswersFile)) ?? []; }
        catch (Exception e) when (e is IOException or JsonException) { }
    }

    private sealed record SavedPaths(string Zip, string Code);
    private static string PathsFile => ProjectSettings.GlobalizePath("user://import-paths.json");

    private static Dictionary<string, SavedPaths> LoadPaths()
    {
        try { return JsonSerializer.Deserialize<Dictionary<string, SavedPaths>>(File.ReadAllText(PathsFile)) ?? []; }
        catch (Exception e) when (e is IOException or JsonException) { return []; }
    }

    private void RememberPaths()
    {
        try
        {
            var all = LoadPaths();
            all[Path.GetFullPath(_folder.Text)] = new SavedPaths(_zip.Text, _code.Text);
            File.WriteAllText(PathsFile, JsonSerializer.Serialize(all));
        }
        catch (IOException) { }   // only a convenience
    }

    // ---------------------------------------------------------------------------------------------
    // Reading

    private void StartReading()
    {
        if (_reading is { IsCompleted: false } || _importing is { IsCompleted: false }) return;
        string zip = _zip.Text.Trim().Trim('"'), code = _code.Text.Trim().Trim('"'), folder = _folder.Text.Trim().Trim('"');
        if (!File.Exists(zip)) { Say("Choose the CAD export zip first.", Missing); return; }
        if (code.Length > 0 && !Directory.Exists(code) && !File.Exists(code)) { Say("The robot code path does not exist.", Missing); return; }
        if (folder.Length == 0) { Say("Choose a folder for the robot.", Missing); return; }

        Say("Reading the CAD export and the code...");
        _read.Disabled = true;
        _draft = null;
        _open.Visible = false;
        Rebuild();
        _reading = Task.Run(() =>
        {
            var package = UrdfPackage.Open(zip);
            var scan = code.Length > 0 ? CodeScan.ScanPath(code) : null;
            string robotJson = Path.Combine(folder, "robot.json");
            var previous = File.Exists(robotJson) ? RobotConfig.Load(robotJson) : null;
            return (package, ImportDraft.Create(package, scan, previous, FieldContext()));
        });
        // The preview shows every candidate joint as its own body, so each can be moved to show which it is.
        _previewing = Task.Run(() =>
        {
            using var package = UrdfPackage.Open(zip);
            var options = new ReduceOptions();
            foreach (var c in ImportAudit.ListCandidates(package.Urdf).Where(c => !c.Empty)) options.Mechanisms[c.Joint] = c.Joint;
            var model = ModelReducer.Reduce(package.Urdf, options);
            return (model, MeshBaker.Bake(package, model, new BakeOptions { TriangleBudget = 200_000 }));
        });
        _previewNote.Text = "Loading the preview...";
    }

    public override void _Process(double delta)
    {
        if (_reading is { IsCompleted: true } reading)
        {
            _reading = null;
            _read.Disabled = false;
            if (reading.IsFaulted) Say("Could not read it: " + reading.Exception!.InnerException?.Message, Missing);
            else
            {
                _package?.Dispose();
                (_package, _draft) = reading.Result;
                Say(_draft.Warnings.Count > 0 ? $"Read, with {_draft.Warnings.Count} thing(s) the code scan could not follow (see below)." : "Read.");
                _findings.Text = string.Join("\n", _draft.Blockers.Select(b => "CANNOT BE SIMULATED AS IT IS: " + b).Concat(_draft.Findings.Select(f => "• " + f)).Concat(_draft.Warnings.Select(w => "! " + w)));
                _findings.AddThemeColorOverride("font_color", _draft.Blockers.Count > 0 ? Missing : Dim);
                RememberPaths();
                LoadAnswers();
                int restored = _saved.Count > 0 ? _draft.Restore(_saved) : 0;
                if (restored > 0) Say($"Read. {restored} answers from last time were put back.");
                Rebuild();
                _sinceReady = 0;
            }
        }
        if (_previewing is { IsCompleted: true } previewing)
        {
            _previewing = null;
            if (previewing.IsFaulted) { _previewNote.Text = "No preview: " + previewing.Exception!.InnerException?.Message; GD.PrintErr("import preview: " + previewing.Exception!.InnerException); }
            else ShowPreview(previewing.Result.Model, previewing.Result.Bake);
        }
        if (_importing != null)
        {
            _bar.Value = _progress;
            Say(_progressText);
            if (_importing.IsCompleted)
            {
                var done = _importing;
                _importing = null;
                _bar.Visible = false;
                _read.Disabled = false;
                if (done.IsFaulted) Say("Import failed: " + done.Exception!.InnerException?.Message, Missing);
                else
                {
                    // The answers are in robot.json now; the unfinished-form copy has done its job.
                    try { File.Delete(AnswersFile); } catch (IOException) { }
                    Say("Imported.", Good);
                    _status.TooltipText = _importedFolder;
                    _findings.Text = done.Result;
                    _open.Visible = true;
                }
                UpdateFoot();
                if (_goPending) { GD.Print(done.IsFaulted ? "IMPORT FAILED " + done.Exception!.InnerException : "IMPORT DONE\n" + done.Result); _wentDone = true; _sinceReady = 0; }
            }
        }

        // Where pieces fit is worked out from the CAD in the background whenever the answers it rests on change.
        if (_studying is { IsCompleted: true } studying)
        {
            _studying = null;
            if (studying.IsFaulted) Say("Could not work out where pieces go: " + studying.Exception!.InnerException?.Message, Missing);
            else if (_draft != null)
            {
                _draft.ApplyPieceStudy(studying.Result, _studyingKey);
                // Answers that depended on the study can go back now.
                if (_saved.Count > 0) _draft.Restore(_saved);
                Say("Worked out where pieces go.");
                Rebuild();
            }
        }
        if (_draft is { PieceStudyDue: true } due && _studying == null && _reading == null && _importing == null && (_hooksApplied || !_testing))
        {
            var job = due.PlanPieceStudy(out _studyingKey);
            string zip = _zip.Text.Trim().Trim('"');
            Say("Working out from the CAD where pieces go (about ten seconds)...");
            _studying = Task.Run(() => { using var package = UrdfPackage.Open(zip); return job(package); });
        }

        if (_draft != null && !_hooksApplied && _previewModel != null) ApplyHooks();
        UpdatePreview(delta);

        if (_hooksApplied)
        {
            foreach (var click in _clicks.Where(c => c.After <= _sinceReady).ToList())
            {
                _clicks.Remove(click);
                Input.ParseInputEvent(new InputEventMouseMotion { Position = click.At, GlobalPosition = click.At });
                foreach (bool down in new[] { true, false })
                    Input.ParseInputEvent(new InputEventMouseButton { Position = click.At, GlobalPosition = click.At, ButtonIndex = MouseButton.Left, Pressed = down, ButtonMask = down ? MouseButtonMask.Left : 0 });
            }
            foreach (var typed in _typing.Where(c => c.After <= _sinceReady).ToList())
            {
                _typing.Remove(typed);
                foreach (char c in typed.Text)
                    foreach (bool down in new[] { true, false })
                        Input.ParseInputEvent(new InputEventKey { Unicode = c, Pressed = down });
            }
        }
        // Driven from the command line: take the picture once things have settled (after the import, if one was asked for) and leave.
        if (_hooksApplied && _studying == null && _draft is not { PieceStudyDue: true } && !_secondPass)
        {
            // Answers that only make sense once the study has filled its part in.
            _secondPass = true;
            foreach (var (key, value) in _setLater) if (_draft!.Find(key) is { } f) Change(f, value, rebuild: false); else GD.PrintErr($"--import-set-later: no field '{key}'");
            if (_confirmAll) for (int pass = 0; pass < 3; pass++) foreach (var (_, f) in _draft!.Open.ToList()) f.Confirm();
            Rebuild();
            foreach (var (s, f) in _draft!.Open) GD.Print($"OPEN2 [{s.Title}] {f.Label}: {f.State} '{f.Value}' {f.Source}");
            if (_scrollTo >= 0) Callable.From(() => _scroll.ScrollVertical = _scrollTo).CallDeferred();
            _sinceReady = 0;
            if (_go && !_goPending) { if (_draft.Ready) { _goPending = true; StartImport(); } else GD.PrintErr("--import-go: the form still has open questions"); }
        }
        if (_hooksApplied && _secondPass && _studying == null && _draft is not { PieceStudyDue: true } && (!_goPending || _wentDone))
        {
            _sinceReady += delta;
            if (_sinceReady > _screenshotAfter && (_screenshot != null || _wentDone))
            {
                if (_wentDone && _args.Contains("--import-open")) { _open.EmitSignal(BaseButton.SignalName.Pressed); return; }
                if (_screenshot != null) GetViewport().GetTexture().GetImage().SavePng(_screenshot);
                GetTree().Quit();
            }
        }
    }

    private bool _goPending, _wentDone, _secondPass;
    private bool _testing => _set.Count > 0 || _confirmAll || _go;
    private readonly List<(string Key, string Value)> _setLater = [];
    private readonly List<(Vector2 At, double After)> _clicks = [];
    private readonly List<(string Text, double After)> _typing = [];

    /// <summary>Answers given on the command line, so the screen can be driven without a mouse.</summary>
    private void ApplyHooks()
    {
        _hooksApplied = true;
        var draft = _draft!;
        foreach (var (key, value) in _set)
        {
            if (draft.Find(key) is not { } f) { GD.PrintErr($"--import-set: no field '{key}'"); continue; }
            Change(f, value, rebuild: false);
        }
        if (_confirmAll)
            for (int pass = 0; pass < 3; pass++)
                foreach (var (_, f) in draft.Open.ToList()) f.Confirm();
        Rebuild();
        foreach (var (s, f) in draft.Open) GD.Print($"OPEN [{s.Title}] {f.Label}: {f.State} '{f.Value}' {f.Source}");
        if (_scrollTo >= 0) Callable.From(() => _scroll.ScrollVertical = _scrollTo).CallDeferred();
        if (_args.FirstOrDefault(a => a.StartsWith("--import-joint=")) is { } shown) _joint = shown["--import-joint=".Length..];
        _sinceReady = 0;
    }

    // ---------------------------------------------------------------------------------------------
    // The form

    private void Rebuild()
    {
        int at = _scroll.ScrollVertical;
        foreach (var child in _form.GetChildren()) { _form.RemoveChild(child); child.QueueFree(); }
        _rows.Clear();
        if (_draft != null)
            foreach (var section in _draft.Sections)
            {
                var shown = section.Shown.ToList();
                if (shown.Count == 0 && section.Note.Length == 0) continue;
                if (shown.Count == 0 && section.Title == "Motors with no joint") continue;
                _form.AddChild(new Control { CustomMinimumSize = new Vector2(0, 8) });
                var head = new HBoxContainer();
                head.AddThemeConstantOverride("separation", 8);
                _form.AddChild(head);
                head.AddChild(Text(section.Title, 17));
                if (section.Joint is { } joint)
                {
                    head.AddChild(new Control { SizeFlagsHorizontal = SizeFlags.ExpandFill });
                    foreach (var (text, mode) in new[] { ("Show it moving", 0), ("Lower end", 1), ("Upper end", 2) })
                    {
                        var b = new Button { Text = text };
                        b.Pressed += () => { _joint = joint; _jointMode = mode; _sweep = 0; };
                        head.AddChild(b);
                    }
                }
                // A section with nothing left to answer folds away, so the questions are what is on screen.
                bool settled = shown.Count > 0 && shown.All(f => !f.Blocking && f.Problem() == null);
                bool folded = settled && !_unfolded.Contains(section.Title);
                if (settled)
                {
                    if (section.Joint == null) head.AddChild(new Control { SizeFlagsHorizontal = SizeFlags.ExpandFill });
                    var sources = shown.Where(f => f.HasValue).Select(f => f.Source.Split(new[] { ";", " (" }, StringSplitOptions.None)[0]).Distinct().ToList();
                    var fold = new Button { Text = folded ? $"Show {shown.Count} settled" : "Hide", TooltipText = "Nothing here needs you: " + string.Join(", ", sources) + "." };
                    fold.Pressed += () => { if (!_unfolded.Remove(section.Title)) _unfolded.Add(section.Title); Callable.From(Rebuild).CallDeferred(); };
                    head.AddChild(fold);
                }
                if (section.Note.Length > 0) _form.AddChild(Text(section.Note, 13, Dim, wrap: true));
                if (folded)
                {
                    var from = shown.Where(f => f.HasValue).GroupBy(f => f.Source.Split(new[] { ";", " (" }, StringSplitOptions.None)[0]).OrderByDescending(g => g.Count())
                        .Select(g => $"{g.Count()} from {(g.Key == "kept from robot.json" ? "robot.json" : g.Key == "entered here" ? "you" : g.Key)}");
                    _form.AddChild(Text("Settled: " + string.Join(", ", from) + ".", 13, Good, wrap: true));
                    continue;
                }
                foreach (var field in shown) _form.AddChild(Row(field));
            }
        Callable.From(() => _scroll.ScrollVertical = at).CallDeferred();
        UpdateFoot();
        UpdateOverlay();
    }

    /// <summary>The spaces the form is asking about, drawn over the robot: the hopper, the intake's zone, the feeder's mouth and the shooter's exit.</summary>
    private void UpdateOverlay()
    {
        foreach (var child in _overlay.GetChildren()) { _overlay.RemoveChild(child); child.QueueFree(); }
        if (_draft == null || _previewModel == null) return;
        _overlay.Rotation = _front.Rotation;
        var shown = _draft.ShownFields.ToHashSet();
        double[]? Vector(string key) => _draft.Find(key) is { } f && shown.Contains(f) ? f.Vector : null;
        foreach (var (name, colour) in new[] { ("hopper", new Color(0.3f, 0.9f, 0.45f, 0.22f)), ("intake", new Color(0.3f, 0.6f, 1f, 0.3f)), ("shooter.feed", new Color(1f, 0.6f, 0.15f, 0.4f)) })
        {
            string centreKey = name == "shooter.feed" ? "shooter.feedCenter" : name + ".center", sizeKey = name == "shooter.feed" ? "shooter.feedSize" : name + ".size";
            if (Vector(centreKey) is not { } c || Vector(sizeKey) is not { } s) continue;
            _overlay.AddChild(new MeshInstance3D
            {
                Mesh = new BoxMesh { Size = new Vector3((float)s[0], (float)s[2], (float)s[1]) },
                Position = ToGodot(new Vec3(c[0], c[1], c[2])),
                MaterialOverride = new StandardMaterial3D { AlbedoColor = colour, Transparency = BaseMaterial3D.TransparencyEnum.Alpha, ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded, CullMode = BaseMaterial3D.CullModeEnum.Disabled },
            });
        }
        if (Vector("shooter.exit") is { } exit)
            _overlay.AddChild(new MeshInstance3D
            {
                Mesh = new SphereMesh { Radius = 0.03f, Height = 0.06f },
                Position = ToGodot(new Vec3(exit[0], exit[1], exit[2])),
                MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(1f, 0.2f, 0.2f), ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded, NoDepthTest = true },
            });
    }

    private Control Row(DraftField f)
    {
        var box = new VBoxContainer();
        box.AddThemeConstantOverride("separation", 0);
        var line = new HBoxContainer();
        line.AddThemeConstantOverride("separation", 8);
        box.AddChild(line);

        var dot = new ColorRect { CustomMinimumSize = new Vector2(10, 10), SizeFlagsVertical = SizeFlags.ShrinkCenter };
        line.AddChild(dot);
        var label = Text(f.Label, 14, wrap: true);
        label.CustomMinimumSize = new Vector2(330, 0);
        label.SizeFlagsHorizontal = SizeFlags.Fill;
        label.TooltipText = f.Help;
        label.MouseFilter = MouseFilterEnum.Stop;
        line.AddChild(label);

        switch (f.Kind)
        {
            case FieldKind.Choice:
                var pick = new OptionButton { SizeFlagsHorizontal = SizeFlags.ExpandFill, TooltipText = f.Help, ClipText = true, FitToLongestItem = false };
                foreach (var (_, text) in f.Choices) pick.AddItem(text);
                pick.Selected = f.Choices.FindIndex(c => c.Value == f.Value);
                if (pick.Selected < 0) pick.Text = "Choose...";
                pick.ItemSelected += index => Change(f, f.Choices[(int)index].Value, rebuild: true);
                line.AddChild(pick);
                break;
            case FieldKind.Bool:
                var tick = new CheckBox { ButtonPressed = f.Flag, Text = f.Flag ? "Yes" : "No", TooltipText = f.Help };
                tick.Toggled += on => Change(f, on ? "true" : "false", rebuild: true);
                line.AddChild(tick);
                line.AddChild(new Control { SizeFlagsHorizontal = SizeFlags.ExpandFill });
                break;
            default:
                var edit = new LineEdit
                {
                    Text = f.Value, CustomMinimumSize = new Vector2(f.Kind is FieldKind.Text or FieldKind.Vector ? 220 : 130, 0), TooltipText = f.Help,
                    PlaceholderText = f.Kind == FieldKind.Vector ? (f.Arity == 2 ? "x, z" : "x, y, z") : f.Optional ? "optional" : "",
                };
                edit.TextChanged += text => Change(f, text, rebuild: false);
                // A name decides what the body is called, which the part questions refer to.
                if (f.Key.StartsWith("joint.") && f.Key.EndsWith(".name")) edit.FocusExited += () => { if (!IsInsideTree()) return; _draft?.RefreshParts(); Callable.From(Rebuild).CallDeferred(); };
                line.AddChild(edit);
                if (f.Unit.Length > 0) line.AddChild(Text(f.Unit, 13, Dim));
                line.AddChild(new Control { SizeFlagsHorizontal = SizeFlags.ExpandFill });
                break;
        }

        var confirm = new Button { Text = "Confirm" };
        confirm.Pressed += () => { f.Confirm(); UpdateRow(f); UpdateFoot(); SaveAnswers(); };
        line.AddChild(confirm);

        var source = Text("", 12, Dim, wrap: true);
        var indent = new MarginContainer();
        indent.AddThemeConstantOverride("margin_left", 18);
        indent.AddThemeConstantOverride("margin_bottom", 4);
        indent.AddChild(source);
        box.AddChild(indent);

        _rows[f] = (dot, source, confirm, box);
        UpdateRow(f);
        return box;
    }

    private void UpdateRow(DraftField f)
    {
        if (!_rows.TryGetValue(f, out var row)) return;
        string? problem = f.Problem();
        var colour = problem != null ? Missing : f.State switch
        {
            FieldState.Known => Good,
            FieldState.Suggested => Ask,
            _ => f.Optional ? Dim : Missing,
        };
        row.Dot.Color = colour;
        row.Confirm.Visible = f.State == FieldState.Suggested;
        string text = problem != null ? "Not usable: " + problem
            : f.State switch
            {
                FieldState.Known => f.Source,
                FieldState.Suggested => "Suggested because " + f.Source + ". Confirm it or change it.",
                _ when f.Optional => f.Source.Length > 0 ? "Optional: " + f.Source : f.Help,
                _ => "Needed" + (f.Source.Length > 0 ? ": " + f.Source : "") + (f.Help.Length > 0 ? ". " + f.Help : "."),
            };
        row.Source.Text = text;
        row.Source.AddThemeColorOverride("font_color", f.State == FieldState.Known && problem == null ? Dim : colour);
    }

    /// <summary>The user changed a value. Some answers change which questions there are.</summary>
    private void Change(DraftField f, string value, bool rebuild)
    {
        if (_draft == null) return;
        f.Enter(value);
        if (f.Key.StartsWith("joint.") && f.Key.EndsWith(".role"))
        {
            string joint = f.Key["joint.".Length..^".role".Length];
            _draft.FillFromGroup(joint);
            _joint = joint;
            _jointMode = 0;
        }
        if (f.Structural) _draft.RefreshParts();
        if (f.Key == "forward") { UpdateFront(); UpdateOverlay(); }
        SaveAnswers();
        // Rebuilding frees the control whose signal this is, so it waits until the signal has returned.
        if (rebuild) Callable.From(Rebuild).CallDeferred();
        else { UpdateRow(f); UpdateFoot(); if (f.Kind == FieldKind.Vector) UpdateOverlay(); }
    }

    private void UpdateFoot()
    {
        bool busy = _importing is { IsCompleted: false };
        int open = _draft?.Open.Count() ?? 0;
        bool blocked = _draft is { Blockers.Count: > 0 };
        _left.Text = _draft == null ? "" : (open == 0 ? "Every question is answered." : $"{open} question{(open == 1 ? "" : "s")} left") + (blocked ? " It cannot be imported until the problem at the top is fixed in the robot code." : "");
        _left.AddThemeColorOverride("font_color", blocked ? Missing : open == 0 ? Good : Ask);
        _next.Visible = open > 0 && !busy;
        _run.Disabled = _draft == null || open > 0 || busy || blocked;
    }

    private void ScrollToNextOpen()
    {
        if (_draft == null) return;
        // The first open row below the top of what is showing, or failing that the first of all.
        var open = _draft.Open.Select(o => o.Field).Where(_rows.ContainsKey).Select(f => _rows[f].Row).ToList();
        if (open.Count == 0) return;
        float top = _scroll.ScrollVertical;
        var target = open.FirstOrDefault(r => r.Position.Y > top + 4) ?? open[0];
        _scroll.ScrollVertical = (int)Math.Max(0, target.Position.Y - 40);
    }

    // ---------------------------------------------------------------------------------------------
    // Importing

    private void StartImport()
    {
        if (_draft is not { Ready: true } draft || _importing is { IsCompleted: false }) return;
        RobotConfig config;
        try { config = draft.ToConfig(); }
        catch (Exception e) when (e is FormatException or InvalidOperationException) { Say(e.Message, Missing); return; }
        string zip = _zip.Text.Trim().Trim('"'), folder = Path.GetFullPath(_folder.Text.Trim().Trim('"'));
        _importedFolder = folder;
        _bar.Visible = true;
        _read.Disabled = true;
        _run.Disabled = true;
        _next.Visible = false;
        _progress = 0;
        _progressText = "Starting";
        _importing = Task.Run(() =>
        {
            using var package = UrdfPackage.Open(zip);
            var result = ImportJob.Run(package, config, folder, (text, done) => { _progressText = text + "..."; _progress = (float)done; });
            var audit = result.Audit;
            var lines = new List<string>
            {
                $"• {result.Model.Bodies.Count} bodies: " + string.Join(", ", audit.Bodies.Select(b => $"{b.Name} ({b.Parts} parts)")),
                $"• {result.Model.Colliders.Count} collision boxes from the CAD" + (result.Model.Colliders.Any(c => c.Name.StartsWith("cad inside")) ? ", the inside of the hopper among them." : "."),
                $"• CAD mass {audit.CadMassKg:F1} kg, estimated from volumes {audit.EstimatedMassKg:F1} kg, configured {config.Chassis.MassKg:F1} kg. The configured mass is what the simulator uses.",
            };
            foreach (var p in result.Model.Passives)
            {
                double open = p.Points.Max(x => x[1]), shut = p.Points.Min(x => x[1]);
                var moving = p.Points.Where(x => x[1] > shut + 0.1 * (open - shut) && x[1] < open - 0.1 * (open - shut)).Select(x => x[0]).ToList();
                lines.Add(moving.Count == 0
                    ? $"• {p.Name}: nothing on the robot moves it as {p.Follows} travels."
                    : $"• {p.Name} follows {p.Follows}: it moves between {moving.Min() * 1000:F0} and {moving.Max() * 1000:F0} mm of travel, from the CAD's stops.");
            }
            lines.AddRange(audit.Warnings.Where(w => !w.StartsWith("Part '") && !w.Contains("Move it?")).Select(w => "! " + w));
            return string.Join("\n", lines);
        });
    }

    // ---------------------------------------------------------------------------------------------
    // Preview

    private static Vector3 ToGodot(Vec3 v) => new((float)v.X, (float)v.Z, (float)-v.Y);

    private static Transform3D ToGodot(Pose p) =>
        new(new Basis(ToGodot(p.R * new Vec3(1, 0, 0)), ToGodot(p.R * new Vec3(0, 0, 1)), ToGodot(p.R * new Vec3(0, -1, 0))), ToGodot(p.T));

    private void BuildPreview(Control parent)
    {
        var holder = new SubViewportContainer { Stretch = true, SizeFlagsHorizontal = SizeFlags.ExpandFill, SizeFlagsVertical = SizeFlags.ExpandFill };
        parent.AddChild(holder);
        _view = new SubViewport { OwnWorld3D = true, Msaa3D = Viewport.Msaa.Msaa4X };
        holder.AddChild(_view);
        _view.AddChild(new WorldEnvironment
        {
            Environment = new Godot.Environment
            {
                BackgroundMode = Godot.Environment.BGMode.Color, BackgroundColor = new Color(0.17f, 0.18f, 0.2f),
                AmbientLightSource = Godot.Environment.AmbientSource.Color, AmbientLightColor = new Color(1, 1, 1), AmbientLightEnergy = 0.45f,
            },
        });
        var sun = new DirectionalLight3D { LightEnergy = 0.9f };
        sun.RotationDegrees = new Vector3(-50, 40, 0);
        _view.AddChild(sun);
        _camera = new Camera3D { Fov = 40, Near = 0.02f };
        _view.AddChild(_camera);
        _robot = new Node3D();
        _view.AddChild(_robot);
        _overlay = new Node3D();
        _view.AddChild(_overlay);

        // The CAD's own axes, so "which way is the front" can be answered by looking.
        foreach (var (axis, colour, name) in new[] { (new Vec3(1, 0, 0), new Color(0.95f, 0.3f, 0.3f), "+X"), (new Vec3(0, 1, 0), new Color(0.35f, 0.85f, 0.4f), "+Y") })
        {
            var material = new StandardMaterial3D { AlbedoColor = colour, ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded };
            _view.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = ToGodot(axis * 1.2).Abs() + new Vector3(0.012f, 0.012f, 0.012f) }, Position = ToGodot(axis * 0.6) + new Vector3(0, 0.004f, 0), MaterialOverride = material });
            _view.AddChild(new Label3D { Text = name, Position = ToGodot(axis * 1.27) + new Vector3(0, 0.05f, 0), Billboard = BaseMaterial3D.BillboardModeEnum.Enabled, Modulate = colour, PixelSize = 0.002f, FontSize = 48, NoDepthTest = true });
        }
        _front = new Node3D { Visible = false };
        var white = new StandardMaterial3D { AlbedoColor = new Color(1, 1, 1), ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded };
        _front.AddChild(new MeshInstance3D { Mesh = new BoxMesh { Size = new Vector3(0.35f, 0.02f, 0.05f) }, Position = new Vector3(0.85f, 0.03f, 0), MaterialOverride = white });
        _front.AddChild(new MeshInstance3D { Mesh = new PrismMesh { Size = new Vector3(0.16f, 0.16f, 0.02f) }, Position = new Vector3(1.1f, 0.03f, 0), RotationDegrees = new Vector3(90, 0, -90), MaterialOverride = white });
        _front.AddChild(new Label3D { Text = "front", Position = new Vector3(1.0f, 0.16f, 0), Billboard = BaseMaterial3D.BillboardModeEnum.Enabled, PixelSize = 0.0012f, FontSize = 48, NoDepthTest = true });
        _view.AddChild(_front);
        _view.AddChild(new MeshInstance3D
        {
            Mesh = new PlaneMesh { Size = new Vector2(3, 3) },
            MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.24f, 0.25f, 0.27f), Roughness = 1 },
        });

        _previewNote = Text("The robot appears here once the CAD is read.", 14, Dim);
        _previewNote.Position = new Vector2(14, 10);
        holder.AddChild(_previewNote);
        holder.GuiInput += e =>
        {
            if (e is InputEventMouseMotion { ButtonMask: MouseButtonMask.Left } move)
            {
                _yaw -= move.Relative.X * 0.008f;
                _pitch = Mathf.Clamp(_pitch + move.Relative.Y * 0.008f, -0.2f, 1.5f);
            }
            else if (e is InputEventMouseButton { Pressed: true } button)
            {
                if (button.ButtonIndex == MouseButton.WheelUp) _distance = Math.Max(0.5f, _distance * 0.9f);
                else if (button.ButtonIndex == MouseButton.WheelDown) _distance = Math.Min(8, _distance * 1.1f);
            }
        };
    }

    private void ShowPreview(RobotModel model, BakeResult bake)
    {
        foreach (var child in _robot.GetChildren()) { _robot.RemoveChild(child); child.QueueFree(); }
        _bodies.Clear();
        _previewModel = model;
        foreach (var body in model.Bodies)
        {
            var node = new Node3D { Name = body.Name };
            _robot.AddChild(node);
            _bodies[body.Name] = node;
            if (bake.Bodies.FirstOrDefault(b => b.Body == body.Name) is not { } baked) continue;
            var doc = new GltfDocument();
            var state = new GltfState();
            if (doc.AppendFromBuffer(baked.Glb, "", state) == Error.Ok) node.AddChild(doc.GenerateScene(state));
        }
        _previewNote.Text = "Drag to turn, wheel to zoom. The joint you are answering about is tinted and can be moved from its section.";
        UpdateFront();
        UpdateOverlay();
    }

    /// <summary>The white arrow points out of whichever side the user has said is the front.</summary>
    private void UpdateFront()
    {
        string? forward = _draft?.Find("forward")?.Value;
        _front.Visible = forward is { Length: > 0 } && _previewModel != null;
        _front.Rotation = new Vector3(0, forward switch { "+y" => Mathf.Pi / 2, "-x" => Mathf.Pi, "-y" => -Mathf.Pi / 2, _ => 0 }, 0);
    }

    private static readonly StandardMaterial3D Tint = new()
    {
        AlbedoColor = new Color(1f, 0.75f, 0.1f, 0.45f), Transparency = BaseMaterial3D.TransparencyEnum.Alpha, ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
    };
    private string? _tinted;

    private void UpdatePreview(double delta)
    {
        var target = new Vector3(0, 0.3f, 0);
        _camera.Position = target + new Vector3(Mathf.Cos(_yaw) * Mathf.Cos(_pitch), Mathf.Sin(_pitch), Mathf.Sin(_yaw) * Mathf.Cos(_pitch)) * _distance;
        _camera.LookAt(target);
        if (_previewModel == null) return;

        var positions = new Dictionary<string, double>();
        if (_joint != null && _previewModel.Bodies.FirstOrDefault(b => b.Name == _joint) is { } body)
        {
            _sweep += delta;
            double mid = (body.Lower + body.Upper) / 2, half = (body.Upper - body.Lower) / 2;
            // A joint with no stops is shown going all the way round.
            positions[_joint] = body.Unlimited ? _sweep * 0.8 : _jointMode switch { 1 => body.Lower, 2 => body.Upper, _ => mid - half * Math.Cos(_sweep * 1.6) };
        }
        foreach (var b in _previewModel.Bodies)
            _bodies[b.Name].Transform = ToGodot(_previewModel.PoseInChassis(b.Name, positions));

        if (_tinted != _joint)
        {
            foreach (var (name, node) in _bodies)
                foreach (var mesh in node.FindChildren("*", "MeshInstance3D", owned: false).Cast<MeshInstance3D>())
                    mesh.MaterialOverlay = name == _joint ? Tint : null;
            _tinted = _joint;
        }
    }

    public override void _ExitTree() => _package?.Dispose();
}
