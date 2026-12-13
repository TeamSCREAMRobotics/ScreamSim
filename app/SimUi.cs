using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Godot;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Model;

namespace ScreamSim.App;

/// <summary>
/// What sits over the field: a bar for the driver station, a status panel, the tool buttons, and the
/// messages that say what to do when the robot code is not connected. Every button has a key that
/// does the same; the buttons never take the keyboard, so the keys go on driving the robot.
///
/// Test hooks (after "--"):  --ui=settings | controls | hidden | detailed   --ui-set=LABEL=VALUE   --ui-save
///                           --ui=match | match-find   (the shared match panel; match-find also looks for matches)
///                           --ui-match=0 | 1 | 2   (teleop, autonomous or practice match, enabled from the start)
///                           --ui-score=N           (blue starts with N scored, to see the ranking points light)
/// </summary>
public partial class Main
{
    private Control _ui = null!;
    private Label _pillText = null!, _banner = null!, _toast = null!;
    private PanelContainer _pill = null!, _bannerCard = null!;
    private Control _dsHere = null!, _dsElsewhere = null!;
    private Button _teleop = null!, _auto = null!, _blue = null!, _red = null!, _enable = null!, _dsOwner = null!;
    private Button _cameraButton = null!, _snap = null!, _visionButton = null!;
    private PanelContainer _status = null!;
    private VBoxContainer _statusRows = null!, _side = null!;
    private Button _statusFold = null!;
    private readonly Dictionary<string, Label> _values = [];
    private SettingsPanel? _settings;
    private Control? _controls;
    private bool _detailed;
    private double _nextStatus;
    private readonly List<(string Label, string Value)> _uiSet = [];
    private bool _uiSave;
    private double _uiSaveAt = -1;

    private static readonly string[] CameraNames = ["Behind the robot", "Whole field", "From above", "Fixed", "Driver's view"];

    private void BuildUi(CanvasLayer layer)
    {
        _ui = new Control { MouseFilter = Control.MouseFilterEnum.Ignore };
        layer.AddChild(_ui);
        _ui.SetAnchorsAndOffsetsPreset(Control.LayoutPreset.FullRect);

        var page = Ui.Column(8);
        page.MouseFilter = Control.MouseFilterEnum.Ignore;
        var frame = Ui.Margin(page, 10);
        _ui.AddChild(frame);
        frame.SetAnchorsAndOffsetsPreset(Control.LayoutPreset.FullRect);

        // ---- Top bar: which robot, is the code connected, and the driver station.
        _pillText = Ui.Text("", 14);
        _pill = new PanelContainer();
        _pill.AddChild(_pillText);

        _teleop = Ui.Button("Teleop", "Driver control (1).", () => SetMode(0));
        _auto = Ui.Button("Auto", "Run the autonomous routine the robot code has chosen (2).", () => SetMode(1));
        _blue = Ui.Button("Blue", "Blue alliance. Changing sides puts the robot back at its start (B).", () => SetAlliance(false));
        _red = Ui.Button("Red", "Red alliance. Changing sides puts the robot back at its start (B).", () => SetAlliance(true));
        _enable = Ui.Button("Enable", "", ToggleEnable, Ui.Good.Darkened(0.25f), 17);
        _enable.CustomMinimumSize = new Vector2(150, 0);
        _practiceButton = Ui.Button("Practice match", $"A whole match: {AutoSeconds:F0} seconds of autonomous, a short pause, then {Clock(TeleopSeconds)} of teleop (3).", () => SetMode(2));
        _dsHere = Ui.Row(6, _teleop, _auto, _practiceButton, new Control { CustomMinimumSize = new Vector2(10, 0) }, _blue, _red, new Control { CustomMinimumSize = new Vector2(10, 0) }, _enable);
        _dsElsewhere = Ui.Row(8, Ui.Text("Enable, mode and alliance come from the FRC Driver Station or the WPILib sim window.", 14, Ui.Dim));
        _dsOwner = Ui.Button("", "", ToggleDriverStation);

        // ---- Top: which robot and whether its code is connected on the left, the scoreboard in the middle.
        _matchPill = Ui.Text("", 14);
        _matchPill.Visible = false;
        var who = Ui.Card(Ui.Row(12, Ui.Text(_config.Name, 19), _pill, _matchPill), 8);
        who.SizeFlagsVertical = Control.SizeFlags.ShrinkBegin;
        var top = Ui.Row(8, who, Ui.Spacer());
        top.MouseFilter = Control.MouseFilterEnum.Ignore;
        top.CustomMinimumSize = new Vector2(0, 84);    // the scoreboard is laid over this row, and is taller than the card
        page.AddChild(top);

        Control Score(string side, Color colour, bool pipsFirst, out Label score, out Label[] pips, out RpIcon[] icons)
        {
            var title = Ui.Text(side, 12);
            title.HorizontalAlignment = HorizontalAlignment.Center;
            score = Ui.Text("0", 30);
            score.HorizontalAlignment = HorizontalAlignment.Center;
            var number = Ui.Column(0, title, score);
            number.CustomMinimumSize = new Vector2(84, 0);
            // The bonus ranking points, each with how far along it is.
            // The bonus ranking points: an icon each that lights when it is earned, with its count on the outer side.
            pips = [.. _field.RankingPoints.Select(rp => { var pip = Ui.Text("", 11); pip.TooltipText = rp.How; pip.MouseFilter = Control.MouseFilterEnum.Pass; return pip; })];
            icons = [.. _field.RankingPoints.Select(rp => new RpIcon(rp.Icon) { TooltipText = rp.How })];
            var list = Ui.Column(2);
            list.Alignment = BoxContainer.AlignmentMode.Center;
            for (int i = 0; i < pips.Length; i++)
            {
                pips[i].CustomMinimumSize = new Vector2(46, 0);
                pips[i].HorizontalAlignment = pipsFirst ? HorizontalAlignment.Right : HorizontalAlignment.Left;
                list.AddChild(pipsFirst ? Ui.Row(5, pips[i], icons[i]) : Ui.Row(5, icons[i], pips[i]));
            }
            var box = Ui.Card(pipsFirst ? Ui.Row(6, list, number) : Ui.Row(6, number, list), 4, colour.Darkened(0.1f));
            box.TooltipText = "Game pieces scored in the " + side.ToLowerInvariant() + " goal. Reset field puts it back to zero.";
            return box;
        }
        _clock = Ui.Text("0:00", 32);
        _clock.HorizontalAlignment = HorizontalAlignment.Center;
        _period = Ui.Text("", 12, Ui.Dim);
        _period.HorizontalAlignment = HorizontalAlignment.Center;
        var time = Ui.Column(0, _clock, _period);
        time.CustomMinimumSize = new Vector2(190, 0);
        var board = Ui.Card(Ui.Row(10, Score("BLUE", Ui.Blue, true, out _blueScoreText, out _bluePips, out _blueIcons), time, Score("RED", Ui.Red, false, out _redScoreText, out _redPips, out _redIcons)), 6);
        // Pinned to the middle of the window's top edge and growing evenly both ways, so the clock is dead centre.
        _ui.AddChild(board);
        board.AnchorLeft = board.AnchorRight = 0.5f;
        board.AnchorTop = board.AnchorBottom = 0;
        board.GrowHorizontal = Control.GrowDirection.Both;
        board.OffsetLeft = board.OffsetRight = 0;
        board.OffsetTop = board.OffsetBottom = 10;

        // ---- What to do when it is not connected.
        _banner = Ui.Text("", 15, wrap: true);
        _bannerCard = Ui.Card(_banner, 12, new Color(0.20f, 0.15f, 0.05f, 0.95f));
        page.AddChild(_bannerCard);
        // ---- A hit that was hard on the robot.
        _impactText = Ui.Text("", 15, wrap: true);
        _impactCard = Ui.Card(_impactText, 12);
        _impactCard.TooltipText = "An estimate from what the parts are made of, to show which hits to avoid. It is not a structural analysis.";
        _impactCard.SizeFlagsVertical = Control.SizeFlags.ShrinkBegin;
        _toast = Ui.Text("", 15, Ui.Ask);
        _toast.HorizontalAlignment = HorizontalAlignment.Center;
        page.AddChild(_toast);

        // ---- Right: status, or the settings while they are open.
        _statusRows = Ui.Column(3);
        _statusFold = Ui.Button("Hide", "Fold the status panel away.", () => { _statusRows.Visible = !_statusRows.Visible; _statusFold.Text = _statusRows.Visible ? "Hide" : "Show"; });
        var statusTitle = Ui.Text("Status", 16);
        statusTitle.SizeFlagsHorizontal = Control.SizeFlags.ExpandFill;
        _status = Ui.Card(Ui.Column(6, Ui.Row(8, statusTitle, _statusFold), _statusRows), 10);
        _status.CustomMinimumSize = new Vector2(330, 0);
        _status.SizeFlagsVertical = Control.SizeFlags.ShrinkBegin;
        BuildStatusRows();
        _side = Ui.Column(8, _status);
        _side.MouseFilter = Control.MouseFilterEnum.Ignore;
        // The hit warning sits in the open space beside the status panel, so nothing else moves when it appears.
        var notes = Ui.Column(6, _impactCard);
        notes.SizeFlagsHorizontal = Control.SizeFlags.ExpandFill;
        notes.MouseFilter = Control.MouseFilterEnum.Ignore;
        // The status panel is as tall as the robot has mechanisms, sensors and cameras. It scrolls when it does not
        // fit, so it can never push the driver station and the buttons below it off the bottom of the window.
        _status.MouseFilter = Control.MouseFilterEnum.Pass;
        var sideScroll = new ScrollContainer
        {
            HorizontalScrollMode = ScrollContainer.ScrollMode.Disabled,
            SizeFlagsVertical = Control.SizeFlags.Fill,
            MouseFilter = Control.MouseFilterEnum.Pass,
        };
        sideScroll.AddChild(_side);
        var middle = Ui.Row(8, notes, sideScroll);
        middle.MouseFilter = Control.MouseFilterEnum.Ignore;
        middle.SizeFlagsVertical = Control.SizeFlags.ExpandFill;
        page.AddChild(middle);

        // ---- Bottom: things to do to the field on the left, screens on the right.
        _cameraButton = Ui.Button("", "Change the view (C).", NextCamera);
        _snap = Ui.Button("Move robot to where the code thinks it is", "The green ghost shows where the robot code believes the robot is. This puts the robot there (P).", () => { if (_haveOdom) PlaceRobot(_odom.X, _odom.Y, _odomDeg * Math.PI / 180); });
        _visionButton = Ui.Button("", "Whether the cameras report the robot's position to the robot code (V).", () => _visionPose = !_visionPose);
        _visionButton.Visible = _cameras.Count > 0;
        var tools = Ui.Row(6,
            _cameraButton,
            Ui.Button("Reset robot", "Put the robot back at its start and its odometry with it (R).", ResetRobot),
            Ui.Button("Reset field", "Put every game piece back where a match starts (F).", StageFuel),
            _snap, _visionButton);
        var screens = Ui.Row(6,
            Ui.Button("Shared match", "Put several robots on one field, each driven from its own computer.", () => ShowMatch(_matchPanel == null)),
            Ui.Button("Controls", "Which keys and gamepad buttons do what (F1).", () => ShowControls(_controls == null)),
            Ui.Button("Robot settings", "Change weight, grip, ratios, the shooter and the cameras.", () => ShowSettings(_settings == null)),
            Ui.Button("Update from CAD", "Open the import form on this robot (F2).", OpenImport),
            Ui.Button("Change robot", "Back to the list of robots.", OpenStart));
        // ---- The driver station, in the middle above the tools, where the real one sits below the field.
        var station = Ui.Row(8, Ui.Spacer(), Ui.Card(Ui.Row(12, _dsHere, _dsElsewhere, _dsOwner), 8), Ui.Spacer());
        station.MouseFilter = Control.MouseFilterEnum.Ignore;
        page.AddChild(station);
        var bottom = Ui.Row(8, Ui.Card(tools, 6), Ui.Spacer(), Ui.Card(screens, 6));
        bottom.MouseFilter = Control.MouseFilterEnum.Ignore;
        page.AddChild(bottom);

        foreach (string arg in OS.GetCmdlineUserArgs())
        {
            if (arg == "--ui=settings") ShowSettings(true);
            else if (arg == "--ui=controls") ShowControls(true);
            else if (arg == "--ui=match") ShowMatch(true);
            else if (arg == "--ui=match-find") { ShowMatch(true); FindMatches(); }
            else if (arg == "--ui=hidden") _ui.Visible = false;
            else if (arg == "--ui=detailed") _detailed = true;
            else if (arg.StartsWith("--ui-set=") && arg.IndexOf('=', 9) is > 0 and var eq) _uiSet.Add((arg[9..eq], arg[(eq + 1)..]));
            else if (arg == "--ui-save") _uiSave = true;
            else if (arg.StartsWith("--ui-score=") && int.TryParse(arg[11..], out int scored)) _blueScore = scored;
            else if (arg.StartsWith("--ui-match=") && int.TryParse(arg[11..], out int match)) { _manageDs = true; SetMode(match); _enabled = true; }
        }
        if (_uiSet.Count > 0 || _uiSave) ShowSettings(true);
    }

    private void BuildStatusRows()
    {
        void Row(string key, string label)
        {
            var name = Ui.Text(label, 14, Ui.Dim);
            name.CustomMinimumSize = new Vector2(120, 0);
            var value = Ui.Text("", 14);
            value.SizeFlagsHorizontal = Control.SizeFlags.ExpandFill;
            value.HorizontalAlignment = HorizontalAlignment.Right;
            _values[key] = value;
            _statusRows.AddChild(Ui.Row(8, name, value));
        }
        void Head(string title)
        {
            _statusRows.AddChild(new Control { CustomMinimumSize = new Vector2(0, 4) });
            _statusRows.AddChild(Ui.Text(title, 13, Ui.Accent.Lightened(0.25f)));
        }

        Row("pose", "Robot is at");
        Row("speed", "Speed");
        Row("odom", "Code thinks");
        Row("battery", "Battery");
        Row("drive", "Driving with");
        if (_config.Shooters.Count > 0 || _config.Intakes.Count > 0)
        {
            Head("Game pieces");
            Row("hopper", "In the robot");
            Row("shots", "Shots");
            Row("score", "Score");
        }
        if (_impacts != null)
        {
            Head("Hits off the bumpers");
            Row("hits", "Hard hits");
            Row("worst", "Worst");
        }
        if (_session.Mechanisms.Count + _session.Rollers.Count > 0) Head("Mechanisms");
        foreach (var m in _session.Mechanisms) Row("m:" + m.Name, m.Name);
        foreach (var r in _session.Rollers) Row("r:" + r.Config.Name, r.Config.Name);
        if (_config.Sensors.Count > 0) Head("Sensors");
        foreach (var s in _config.Sensors) Row("s:" + s.Name, s.Name);
        if (_cameras.Count > 0) Head("Cameras: tags in view");
        foreach (var c in _cameras) Row("c:" + c.Config.Name, c.Config.Name);
    }

    // ---------------------------------------------------------------------------------------------
    // What the buttons do. The keys in _UnhandledKeyInput call the same things.

    /// <summary>0 teleop, 1 autonomous, 2 a practice match (autonomous, then teleop, each for its real length).</summary>
    private void SetMode(int mode)
    {
        if (Following) { Note("The host chooses the mode and starts the match."); return; }
        if (!_manageDs) return;
        _practice = mode == 2;
        _mode = mode == 0 ? 0 : 1;      // a practice match waits in autonomous, as a real one does
        _enabled = false;
        _periodOver = false;
        _session.Battery.Recharge();
    }

    // ---------------------------------------------------------------------------------------------
    // The match clock. Autonomous stops itself when its time is up; a practice match then goes on to
    // teleop after a pause and stops at the end of that. Teleop on its own runs until it is disabled.

    private const double AutoSeconds = 20, TeleopSeconds = 140, BetweenSeconds = 3;
    private bool _practice, _clockWasEnabled, _between, _periodOver;
    private double _periodStart;
    private Label _clock = null!, _period = null!, _blueScoreText = null!, _redScoreText = null!;
    private Button _practiceButton = null!;
    private bool _otherWasEnabled;
    private double _otherStart;

    private static string Clock(double seconds) => $"{(int)seconds / 60}:{(int)seconds % 60:00}";

    private double PeriodTime => _session.Time - _periodStart;

    /// <summary>Seconds left in the period, as the driver station tells the robot code; -1 when nothing is counting down.</summary>
    private double MatchTimeLeft => !_enabled ? -1 : _between ? 0 : _mode == 1 ? Math.Max(0, AutoSeconds - PeriodTime) : _practice ? Math.Max(0, TeleopSeconds - PeriodTime) : -1;

    private void RunMatchClock()
    {
        if (FollowHostClock()) return;
        if (_enabled && !_clockWasEnabled)
        {
            _periodStart = _session.Time;
            _between = _periodOver = false;
            if (_practice) { _mode = 1; ResetScore(); }
            if (_practice || _mode == 1) { _session.Battery.Recharge(); _impacts?.Reset(); }    // a timed run starts on a fresh battery and a clean record
        }
        // The battery runs down in the timed modes. In plain teleop it stays full, so it can be driven for as long as it takes.
        _session.Battery.Drain = _manageDs && (_practice || _mode == 1);
        if (_enabled)
        {
            if (_between) { if (PeriodTime >= BetweenSeconds) { _between = false; _mode = 0; _periodStart = _session.Time; } }
            else if (_mode == 1 && PeriodTime >= AutoSeconds)
            {
                if (_practice) { _between = true; _periodStart = _session.Time; }
                else { _enabled = false; _periodOver = true; }
            }
            else if (_practice && _mode == 0 && PeriodTime >= TeleopSeconds) { _enabled = false; _periodOver = true; }
        }
        _clockWasEnabled = _enabled;
    }

    private Label _impactText = null!;
    private PanelContainer _impactCard = null!;
    private bool _impactDamage;
    private Label[] _bluePips = [], _redPips = [];
    private RpIcon[] _blueIcons = [], _redIcons = [];

    private void ShowRankingPoints(Label[] pips, RpIcon[] icons, int scored)
    {
        for (int i = 0; i < pips.Length; i++)
        {
            var rp = _field.RankingPoints[i];
            bool earned = rp.Pieces > 0 && scored >= rp.Pieces;
            icons[i].Lit = earned;
            pips[i].Text = rp.Pieces <= 0 ? "" : $"{Math.Min(scored, rp.Pieces)}/{rp.Pieces}";
            pips[i].AddThemeColorOverride("font_color", earned ? new Color(1, 0.9f, 0.35f) : new Color(1, 1, 1, 0.8f));
        }
    }

    private void UpdateScoreboard()
    {
        _blueScoreText.Text = _blueScore.ToString();
        _redScoreText.Text = _redScore.ToString();
        ShowRankingPoints(_bluePips, _blueIcons, _blueScore);
        ShowRankingPoints(_redPips, _redIcons, _redScore);
        if (!_manageDs)
        {
            // Another program is the driver station: all that is known is whether the robot is enabled and in which mode.
            int word = _link.Nt.Get("/FMSInfo/FMSControlData") is { } control ? (int)control.AsDouble() : 0;
            bool on = (word & 1) != 0;
            if (on && !_otherWasEnabled) _otherStart = _elapsed;
            _otherWasEnabled = on;
            _clock.Text = Clock(on ? _elapsed - _otherStart : 0);
            _period.Text = !on ? "DISABLED" : (word & 2) != 0 ? "AUTONOMOUS" : "TELEOP";
            return;
        }
        string match = _practice ? "PRACTICE MATCH: " : "";
        if (!_enabled)
        {
            _clock.Text = _periodOver ? "0:00" : Clock(_mode == 1 ? AutoSeconds : 0);
            _period.Text = _periodOver ? (_practice ? "MATCH OVER" : "AUTONOMOUS OVER") : _practice ? "PRACTICE MATCH: READY" : _mode == 1 ? "AUTONOMOUS: READY" : "TELEOP: READY";
        }
        else if (_between)
        {
            _clock.Text = Clock(TeleopSeconds);
            _period.Text = $"TELEOP STARTS IN {Math.Ceiling(BetweenSeconds - PeriodTime):F0}";
        }
        else
        {
            double left = MatchTimeLeft;
            _clock.Text = Clock(left < 0 ? PeriodTime : Math.Ceiling(left));
            _period.Text = match + (_mode == 1 ? "AUTONOMOUS" : "TELEOP");
        }
        _clock.AddThemeColorOverride("font_color", _enabled && !_between && MatchTimeLeft is >= 0 and <= 5 ? Ui.Ask : Colors.White);
    }

    private void SetAlliance(bool red)
    {
        if (!_manageDs || _link.DriverStation.RedAlliance == red) return;
        _link.DriverStation.RedAlliance = red;
        _enabled = false;
        _periodOver = false;
        ResetRobot();
        // Some robot code works out its autonomous paths for one alliance and keeps them: say so before it surprises anyone.
        if (_linked) _allianceNoteUntil = _elapsed + 12;
    }
    private double _allianceNoteUntil;

    private void ToggleDriverStation()
    {
        if (Net != null) { Note("In a shared match this window is the driver station. Leave the match to hand it to another program."); return; }
        _manageDs = !_manageDs;
        if (!_manageDs) _enabled = false;
    }

    private void NextCamera() => _cameraMode = _cameraMode switch { 0 => 4, 4 => 1, 1 => 2, _ => 0 };

    private void OpenImport() { NextRobot = _robotFolder; NextImport = true; NextStart = false; GetTree().ReloadCurrentScene(); }

    private void OpenStart() { NextRobot = null; NextImport = null; NextStart = true; GetTree().ReloadCurrentScene(); }

    /// <summary>Load the same robot again, on the same side, after its settings file has changed.</summary>
    private void ReloadRobot()
    {
        NextRobot = _robotFolder;
        NextConfig = _configFile;
        NextRed = _manageDs ? _link.DriverStation.RedAlliance : _startRed;
        NextManageDs = _manageDs;
        NextImport = false;
        NextStart = false;
        GetTree().ReloadCurrentScene();
    }

    private void ShowSettings(bool show)
    {
        if (!show)
        {
            if (_settings != null) { _settings.QueueFree(); _settings = null; }
            _status.Visible = true;
            GetViewport().GuiReleaseFocus();
            return;
        }
        if (_settings != null) return;
        ShowControls(false);
        if (_matchPanel != null) ShowMatch(false);
        _settings = new SettingsPanel(_config, Path.Combine(_robotFolder, _configFile), ReloadRobot, () => ShowSettings(false))
        {
            CustomMinimumSize = new Vector2(520, 0),
            SizeFlagsVertical = Control.SizeFlags.ExpandFill,
        };
        _status.Visible = false;
        _side.AddChild(_settings);
    }

    private void ShowControls(bool show)
    {
        if (_controls != null) { _controls.QueueFree(); _controls = null; }
        if (!show) return;
        ShowSettings(false);
        if (_matchPanel != null) ShowMatch(false);
        static Control Line(string keys, string what)
        {
            var k = Ui.Text(keys, 15);
            k.CustomMinimumSize = new Vector2(190, 0);
            return Ui.Row(12, k, Ui.Text(what, 15, Ui.Dim));
        }
        var column = Ui.Column(5,
            Ui.Text("Controls", 20),
            Ui.Text("A gamepad, if one is plugged in, is the driver's controller exactly as on the real robot (a second one is the operator's). Without one, the keyboard stands in:", 14, Ui.Dim, wrap: true),
            Line("W  A  S  D", "left stick: drive"),
            Line("Q  E", "right stick: turn left, turn right"),
            Line("J", "A button"),
            Line("K", "right bumper"),
            Line("L", "right trigger"),
            Line("Arrow keys", "D-pad"),
            new Control { CustomMinimumSize = new Vector2(0, 6) },
            Ui.Text("Simulator", 16),
            Line("Enter", "enable or disable"),
            Line("Space", "disable, always"),
            Line("1   2   3", "teleop, autonomous (20 s), practice match"),
            Line("B", "swap alliance"),
            Line("R", "reset the robot to its start"),
            Line("F", "reset the game pieces"),
            Line("C", "change the view"),
            Line("P", "move the robot to where the code thinks it is"),
            Line("V", "cameras report position: on or off"),
            Line("G", "hand the driver station to another program, or take it back"),
            Line("Shared match", "the button at the bottom right: several robots, one field"),
            Line("H", "hide or show these panels"),
            Line("F3", "detailed readout, for tuning"),
            Line("F2", "update the robot from its CAD or code"),
            new Control { CustomMinimumSize = new Vector2(0, 6) },
            Ui.Button("Close", "Esc", () => ShowControls(false)));
        var card = Ui.Card(column, 20, new Color(0.09f, 0.10f, 0.12f, 0.97f));
        card.CustomMinimumSize = new Vector2(640, 0);
        var centre = new CenterContainer { MouseFilter = Control.MouseFilterEnum.Ignore };
        centre.AddChild(card);
        _ui.AddChild(centre);
        centre.SetAnchorsAndOffsetsPreset(Control.LayoutPreset.FullRect);
        _controls = centre;
    }

    /// <summary>True while the user is typing into a box, when the keys must not also drive the robot.</summary>
    private bool Typing => GetViewport().GuiGetFocusOwner() is LineEdit;

    /// <summary>Keys that belong to the panels. True if the key was one of them.</summary>
    private bool UiKey(Key key)
    {
        switch (key)
        {
            case Key.H: _ui.Visible = !_ui.Visible; return true;
            case Key.F3: _detailed = !_detailed; return true;
            case Key.F1: ShowControls(_controls == null); return true;
            case Key.Escape:
                if (_controls != null) ShowControls(false);
                else if (_matchPanel != null) ShowMatch(false);
                else if (_settings != null) ShowSettings(false);
                return true;
        }
        return false;
    }

    // ---------------------------------------------------------------------------------------------
    // Keeping it up to date

    private void UpdateUi()
    {
        _hud.Visible = _detailed;
        if (_uiSet.Count > 0 && _settings != null && _settings.IsNodeReady())
        {
            foreach (var (label, value) in _uiSet) if (!_settings.Enter(label, value)) GD.Print($"UI: no setting labelled '{label}'");
            _uiSet.Clear();
            if (_uiSave) _uiSaveAt = _elapsed + 1.5;       // long enough for a screenshot of the changed form
        }
        if (_uiSaveAt >= 0 && _elapsed >= _uiSaveAt && _settings != null) { _uiSaveAt = -1; GD.Print("UI: saving settings"); _settings.PressSave(); return; }
        if (!_ui.Visible) return;

        // The connection, and what to do about it.
        var (colour, pill, advice) = _link.Duplicate ? (Ui.Bad, "Another ScreamSim window is open", "Another ScreamSim window is already open and has the robot. Close it and this one takes over.")
            : !_link.Nt.Connected ? (Ui.Ask, "Waiting for robot code", "The robot code is not running yet. In VS Code, open your robot project, press Ctrl+Shift+P and run \"WPILib: Simulate Robot Code\". This window connects by itself when it starts.")
            : _link.OtherSimulator ? (Ui.Bad, "Another simulator is connected", "Another simulator is driving this robot code. Close one of them.")
            : _link.BridgeStatus.Contains("NOT REGISTERED", StringComparison.Ordinal) ? (Ui.Bad, "Robot code and robot do not match", _link.BridgeStatus)
            : !_linked ? (Ui.Ask, "Robot code found, bridge silent", "The robot code is running but ScreamSim's bridge inside it is not answering. Check that Robot.java calls SimBridge.start(...), as the README's \"Connect your robot code\" shows.  " + _link.BridgeStatus)
            : (Ui.Good, "Robot code connected", "");
        if (_link.DriverStationConflict)
            advice = "Two driver stations are giving orders: the WPILib sim window is also sending enable and joystick data. In that window choose DS > Turn off DS, or hand the driver station back with the button at the bottom.";
        _pillText.Text = pill;
        _pill.AddThemeStyleboxOverride("panel", Ui.Box(colour.Darkened(0.45f), 12, 8, colour));
        _banner.Text = advice;
        _bannerCard.Visible = advice.Length > 0;
        _toast.Text = _elapsed < _movedNoteUntil ? "The robot code set its own position, so the robot was moved there."
            : _elapsed < _allianceNoteUntil ? "Alliance changed. If the autonomous now drives to the wrong side, restart the robot code: some code sets its paths up for one alliance and keeps them." : "";
        _toast.Visible = _toast.Text.Length > 0;
        UpdateMatchUi();
        var hit = ImpactNote();
        _impactCard.Visible = hit != null;
        if (hit is { } note && (note.Text != _impactText.Text || note.Damage != _impactDamage))
        {
            _impactText.Text = note.Text;
            _impactDamage = note.Damage;
            var edge = note.Damage ? Ui.Bad : Ui.Ask;
            _impactCard.AddThemeStyleboxOverride("panel", Ui.Box(new Color(edge.R * 0.28f, edge.G * 0.22f, edge.B * 0.22f, 0.95f), 8, 12, edge));
        }

        // The driver station.
        bool red = RedAlliance;
        _dsHere.Visible = _manageDs;
        _dsElsewhere.Visible = !_manageDs;
        _dsOwner.Text = _manageDs ? "Driver station: this window" : "Take over the driver station";
        _dsOwner.TooltipText = _manageDs ? "This window enables the robot and sends the joysticks. Click to hand that to the FRC Driver Station or the WPILib sim window (G)."
            : "Enable the robot and send the joysticks from this window instead (G).";
        UpdateScoreboard();
        Ui.Paint(_teleop, !_practice && _mode == 0 ? Ui.Accent.Darkened(0.2f) : Ui.Raised);
        Ui.Paint(_auto, !_practice && _mode == 1 ? Ui.Accent.Darkened(0.2f) : Ui.Raised);
        Ui.Paint(_practiceButton, _practice ? Ui.Accent.Darkened(0.2f) : Ui.Raised);
        Ui.Paint(_blue, red ? Ui.Raised : Ui.Blue);
        Ui.Paint(_red, red ? Ui.Red : Ui.Raised);
        _teleop.Disabled = _auto.Disabled = _practiceButton.Disabled = Following;
        _enable.Text = Following ? (_enabled ? "Stop my robot" : "Host starts the match") : _practice ? (_enabled ? "Stop match" : "Start match") : _enabled ? "Disable" : "Enable";
        _enable.TooltipText = Following ? "The host starts and stops every robot. You can stop your own at any time (Space)." : _enabled ? "Stop the robot (Enter, or Space at any time)." : _linked ? "Start the robot (Enter)." : "Nothing will move until the robot code is connected.";
        Ui.Paint(_enable, _enabled ? Ui.Bad.Darkened(0.2f) : Ui.Good.Darkened(0.3f));

        _cameraButton.Text = "View: " + CameraNames[Math.Clamp(_cameraMode, 0, CameraNames.Length - 1)];
        _snap.Visible = _haveOdom;
        _visionButton.Text = _visionPose ? "Camera positions: on" : "Camera positions: off";

        if (_elapsed < _nextStatus || !_statusRows.Visible) return;
        _nextStatus = _elapsed + 0.1;
        var pos = FieldPosition;
        double heading = Mathf.RadToDeg((float)Mathf.Wrap(_heading, -Math.PI, Math.PI));
        _values["pose"].Text = $"{pos.X:F2}, {pos.Y:F2} m   {Math.Round(heading) + 0.0:F0}°";
        _values["speed"].Text = $"{new Vec2(_chassis.LinearVelocity.X, _chassis.LinearVelocity.Z).Length:F1} m/s";
        double gap = (pos - _odom).Length;
        _values["odom"].Text = !_haveOdom ? "not published" : gap < 0.05 ? "the same" : $"{gap * 100:F0} cm away";
        _values["odom"].AddThemeColorOverride("font_color", _haveOdom && gap > 0.3 ? Ui.Ask : Colors.White);
        var battery = _session.Battery;
        _values["battery"].Text = $"{_session.BatteryVolts:F1} V   {_session.SupplyCurrentA:F0} A" + (battery.Drain || battery.Charge < 1 ? $"   {battery.Charge * 100:F0}% left" : "");
        _values["battery"].AddThemeColorOverride("font_color", _session.BatteryVolts < 8 ? Ui.Bad : _session.BatteryVolts < 10 ? Ui.Ask : Colors.White);
        _values["drive"].Text = Input.GetConnectedJoypads().Count > 0 ? "gamepad" : "keyboard (see Controls)";
        if (_values.TryGetValue("hopper", out var hopper))
        {
            hopper.Text = $"{_fuelHandler.Held} of {_fuelHandler.Capacity}";
            _values["shots"].Text = _fuelHandler.Shots.ToString();
            _values["score"].Text = $"blue {_blueScore}   red {_redScore}";
        }
        if (_impacts != null && _values.TryGetValue("hits", out var hits))
        {
            hits.Text = _impacts.Hard + _impacts.Damaging == 0 ? "none" : $"{_impacts.Hard} hard, {_impacts.Damaging} damaging";
            hits.AddThemeColorOverride("font_color", _impacts.Damaging > 0 ? Ui.Bad : _impacts.Hard > 0 ? Ui.Ask : Colors.White);
            _values["worst"].Text = _impacts.Worst is { } worst ? $"{worst.Body} {worst.Severity * 100:F0}% of its limit" : "";
        }
        foreach (var m in _session.Mechanisms)
        {
            bool slides = _model?.Bodies.FirstOrDefault(b => b.Name == m.Body)?.JointType == BodyJointType.Prismatic;
            _values["m:" + m.Name].Text = slides ? $"{m.Joint.Position * 1000:F0} mm" : $"{m.Joint.Position * 180 / Math.PI:F0}°";
        }
        foreach (var r in _session.Rollers) _values["r:" + r.Config.Name].Text = $"{r.Rps:F0} rev/s";
        foreach (var s in _config.Sensors) _values["s:" + s.Name].Text = _session.BlockedSensors.Contains(s.Name) ? "blocked" : "clear";
        foreach (var c in _cameras) _values["c:" + c.Config.Name].Text = c.TagsSeen.ToString();
    }
}
