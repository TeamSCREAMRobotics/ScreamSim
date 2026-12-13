using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Godot;
using ScreamSim.Core.Game;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Model;
using ScreamSim.Core.Sim;
using ScreamSim.Core.Swerve;
using ScreamSim.Core.Vision;

namespace ScreamSim.App;

/// <summary>
/// The simulator window. Physics models live in ScreamSim.Core; this class gives them a rigid body
/// to push, a field to hit, meshes to look at and a wire to the robot code.
///
/// Coordinates: WPILib field and robot frames are x forward, y left, z up. Godot is y up, so a
/// WPILib (x, y, z) sits at Godot (x, z, -y). Yaw keeps its sign: counter-clockwise from above.
///
/// Shared matches have their own switches: see Match.cs.
/// Command line (after "--"):  --robot=FOLDER  --import  --camera=0|1|2  --look=x,y,z,tx,ty,tz  --start=x,y,deg  --screenshot=FILE  --after=SECONDS  --demo
/// </summary>
public partial class Main : Node3D
{
    private double FieldLength = 16.541, FieldWidth = 8.069;
    private FieldDefinition? _field;
    private Node3D _visual = null!;

    private RobotConfig _config = null!;
    private RobotModel? _model;
    private SimSession _session = null!;
    private SimLink _link = null!;

    private RigidBody3D _chassis = null!;
    private readonly Dictionary<string, Node3D> _bodyNodes = [];
    private readonly Dictionary<string, double> _jointPositions = [];
    private MeshInstance3D _ghost = null!;
    private Camera3D _camera = null!;
    private Label _hud = null!;

    private double _heading;          // continuous yaw, radians
    private double _gyroOffset;       // true heading minus the yaw reported to the robot
    private long _odomSerial = -1;
    private double _movedNoteUntil;
    private double _linkedSince;
    private string? _autoName;

    private sealed class Camera
    {
        public required CameraConfig Config;
        public required LimelightEmulator Emulator;
        public int Mt1, Mt2, Tv, Tx, Ty, Ta, Tid, Tl, Cl;
        public int TagsSeen;
        /// <summary>Where the camera is with every joint at zero, for one that rides on a mechanism.</summary>
        public CameraMount? AtZero;
    }

    private const double VisionPeriod = 1.0 / 25, VisionLatency = 0.030;
    private AprilTagField? _tags;
    private readonly List<Camera> _cameras = [];
    private readonly Queue<(double Time, Vec2 Position, double Heading)> _poseHistory = new();
    private double _nextVision;
    private bool _visionPose, _visionTargeting;
    private float _lastYaw;
    private bool _linked;
    private bool _manageDs;
    private bool _enabled;
    private int _mode;
    private int _cameraMode;
    private double[] _look = [];
    private double[]? _startOverride; // --start=x,y,deg: where the robot starts instead of robot.json's startPose
    private GroundContact _contact = null!;   // what holds the body up: a sprung contact under each wheel
    private ChassisTilt _tilt;        // how the chassis sits on the surface
    private Vec2 _odom;
    private double _odomDeg;
    private bool _haveOdom;
    private string[] _odometryTopics = [];

    /// <summary>The robot code's pose from whichever of the watched topics has one: x, y in metres and heading in degrees.</summary>
    private (long Serial, double[] Pose)? ReadOdometry()
    {
        foreach (string topic in _odometryTopics)
        {
            if (_link.Nt.Get(topic) is not { } v) continue;
            // A Pose2d struct is three doubles: x, y and the heading in radians.
            if (v.Value is byte[] { Length: 24 } raw)
                return (v.Serial, [BitConverter.ToDouble(raw, 0), BitConverter.ToDouble(raw, 8), BitConverter.ToDouble(raw, 16) * 180 / Math.PI]);
            if (v.AsDoubleArray() is { Length: 3 } numbers) return (v.Serial, numbers);
        }
        return null;
    }

    private string? _screenshot;
    private bool _startRed;
    private double _screenshotAfter = 3;
    private bool _demo;
    private bool _demoWall;
    private bool _demoIdle;
    private bool _demoFull;
    private bool _demoSpin;
    private bool _demoShuttle, _shuttleDown, _ccd;
    private double _bumpStick = 0.45;
    private bool _demoBump;
    private bool _demoFuel, _demoClimb, _demoPlough;
    private int _climbLogTick = -1, _climbPov = 90;
    private bool _rollTest, _hopperTest, _hopperStill;
    private double _hopperPivot;
    private readonly List<string> _watch = [];
    private bool _tankTest;

    /// <summary>
    /// Check for --demo=tank, which needs no robot code: the simulator puts voltages on the two sides
    /// of a tank drive itself. Straight, turn on the spot, then an arc.
    /// </summary>
    private ScreamSim.Core.Net.OutFrame TankTest(double delta)
    {
        _testFrame ??= new ScreamSim.Core.Net.OutFrame(_session.Layout);
        _testFrame.Seq++;
        double t = _elapsed - 1;
        var (left, right) = t < 0 ? (0.0, 0.0) : t < 2.5 ? (6.0, 6.0) : t < 3.5 ? (0.0, 0.0) : t < 5.5 ? (-5.0, 5.0) : t < 6.5 ? (0.0, 0.0) : t < 9 ? (8.0, 4.0) : (0.0, 0.0);
        var d = _config.Drivetrain;
        foreach (int can in d.Left.Motors) _testFrame.SetTalon(_config.MotorKey(can), (d.Left.Invert ? -1 : 1) * (d.Left.Opposed.Contains(can) ? -1 : 1) * left, 0);
        foreach (int can in d.Right.Motors) _testFrame.SetTalon(_config.MotorKey(can), (d.Right.Invert ? -1 : 1) * (d.Right.Opposed.Contains(can) ? -1 : 1) * right, 0);
        if ((int)(t * 4) != (int)((t - delta) * 4))
            GD.Print($"TANK: t={t:F2} volts=({left},{right}) pose=({FieldPosition.X:F2},{FieldPosition.Y:F2},{_heading * 180 / Math.PI:F0}) speed={new Vec2(_chassis.LinearVelocity.X, _chassis.LinearVelocity.Z).Length:F2} yawRate={_chassis.AngularVelocity.Y:F2} lift={_tilt.Lift * 100:F1}cm");
        return _testFrame;
    }
    private double[] _hopperAgitate = [];
    private string _configFile = "robot.json"; // --config=FILE: another settings file in the robot folder, to try a variant of the robot
    private int _bumpPhase;
    private Vec2 _wheelOdom;
    private bool _wheelOdomInit;
    private double _misSum, _misAbs;
    private long _misN;
    private bool _log;
    private double _logHz;
    private double _visionBlankUntil;
    private bool _wasAuto;
    private ulong _lastDiag;
    /// <summary>The NetworkTables port the robot code serves on. Kept across reloads of the scene.</summary>
    public static int LinkPort = 5810;
    private int _port = LinkPort;
    private long _slipTicks;
    private double _maxGap;
    private double _elapsed;

    /// <summary>Set before the scene is reloaded: the robot to load next, and whether to open the import form first.</summary>
    public static string? NextRobot;
    public static bool? NextImport;
    /// <summary>From the start screen: the settings file in the robot's folder, the alliance, and whether to show that screen.</summary>
    public static string? NextConfig;
    public static bool? NextRed;
    public static bool? NextStart;
    /// <summary>Whether this window acts as the driver station from the start. The start screen says yes: a new user expects Enable to work.</summary>
    public static bool? NextManageDs;
    private StartScreen? _start;
    /// <summary>True while a full-window screen (start or import) stands in for the simulator.</summary>
    private bool NoSim => _import != null || _start != null;
    private ImportScreen? _import;
    private string _robotFolder = "";

    /// <summary>The folder that holds robots/ and fields/: beside the program once it is packaged, the repository while run from the Godot editor build.</summary>
    public static string DataRoot => OS.HasFeature("editor") ? Path.GetFullPath(Path.Combine(ProjectSettings.GlobalizePath("res://"), "..")) : Path.GetDirectoryName(OS.GetExecutablePath())!;

    /// <summary>The window size the panels and text are designed for; at this size they are drawn at their own size.</summary>
    private static readonly Vector2 DesignSize = new(1600, 900);

    /// <summary>
    /// Panels, buttons and text grow and shrink with the window, so they stay the same share of it
    /// on a small laptop and on a large monitor. The 3D view is not stretched: it is always drawn sharp.
    /// </summary>
    private void FitUiToWindow()
    {
        var window = GetWindow();
        Vector2 size = window.Size;
        window.ContentScaleFactor = Mathf.Clamp(Mathf.Min(size.X / DesignSize.X, size.Y / DesignSize.Y), 0.6f, 4f);
    }

    public override void _Ready()
    {
        GetWindow().SizeChanged += FitUiToWindow;
        FitUiToWindow();
        string robotFolder = Path.GetFullPath(Path.Combine(Main.DataRoot, "robots", "4766-2026"));
        bool import = false;
        foreach (string arg in OS.GetCmdlineUserArgs())
        {
            if (arg.StartsWith("--robot=")) robotFolder = arg["--robot=".Length..];
            else if (arg == "--import") import = true;
            else if (arg.StartsWith("--config=")) _configFile = arg["--config=".Length..];
            else if (arg.StartsWith("--screenshot=")) _screenshot = arg["--screenshot=".Length..];
            else if (arg.StartsWith("--after=")) _screenshotAfter = double.Parse(arg["--after=".Length..], System.Globalization.CultureInfo.InvariantCulture);
            else if (arg == "--demo") _demo = true;
            else if (arg == "--log") _log = true;
            else if (arg == "--demo=wall") { _demo = true; _demoWall = true; }
            else if (arg == "--demo=idle") { _demo = true; _demoIdle = true; }
            else if (arg == "--demo=full") { _demo = true; _demoFull = true; }
            else if (arg == "--demo=spin") { _demo = true; _demoSpin = true; }
            else if (arg == "--demo=shuttle") { _demo = true; _demoShuttle = true; }
            else if (arg == "--demo=bump") { _demo = true; _demoBump = true; }
            else if (arg == "--demo=bumpfast") { _demo = true; _demoBump = true; _bumpStick = 0.9; }
            else if (arg == "--demo=fuel") { _demo = true; _demoFuel = true; }
            else if (arg == "--demo=plough") { _demo = true; _demoPlough = true; }
            else if (arg.StartsWith("--demo=climb")) { _demo = true; _demoClimb = true; _climbPov = arg.EndsWith(":left") ? 270 : 90; }
            else if (arg == "--demo=roll") _rollTest = true;
            else if (arg == "--tilt-debug") _tiltDebug = true;
            else if (arg.StartsWith("--demo=ram:"))
            {
                // No robot code: shove the robot forward at this speed, to see what it hits. --demo=ram:SPEED[:AFTER[:TIMES]], shoves one second apart.
                var ram = arg["--demo=ram:".Length..].Split(':').Select(v => double.Parse(v, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
                _ramSpeed = ram[0];
                if (ram.Length > 1) _ramAt = ram[1];
                if (ram.Length > 2) _ramTimes = (int)ram[2];
            }
            else if (arg == "--demo=hopper") _hopperTest = true;
            else if (arg.StartsWith("--demo=hopper:agitate:"))
            {
                // Rest angle, then the angles the intake is swung to in turn, 0.4 s each way, a second after shooting starts; the last one repeats.
                _hopperTest = true; _hopperStill = true;
                _hopperAgitate = arg.Split(':')[2].Split(',').Select(v => double.Parse(v, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
                _hopperPivot = _hopperAgitate[0];
            }
            else if (arg.StartsWith("--demo=hopper:still")) { _hopperTest = true; _hopperStill = true; if (arg.Split(':').Length > 2) _hopperPivot = double.Parse(arg.Split(':')[2], System.Globalization.CultureInfo.InvariantCulture); }
            else if (arg.StartsWith("--demo=auto")) { _demo = true; _demoIdle = true; _mode = 1; if (arg.Contains(':')) _autoName = arg[(arg.IndexOf(':') + 1)..]; }
            else if (arg.StartsWith("--loghz=")) _logHz = double.Parse(arg["--loghz=".Length..], System.Globalization.CultureInfo.InvariantCulture);
            else if (arg == "--ccd") _ccd = true;
            else if (arg == "--demo=tank") _tankTest = true;
            else if (arg.StartsWith("--watch=")) _watch.Add(arg["--watch=".Length..]);   // a robot topic to print with the log
            else if (arg == "--alliance=red") _startRed = true;
            else if (arg.StartsWith("--port=")) _port = LinkPort = NextStart == null && NextRobot == null ? int.Parse(arg["--port=".Length..]) : LinkPort;
            else if (arg.StartsWith("--camera=")) _cameraMode = int.Parse(arg["--camera=".Length..]);
            else if (arg.StartsWith("--start=")) _startOverride = arg["--start=".Length..].Split(',').Select(v => double.Parse(v, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
            else if (arg.StartsWith("--look="))
            {
                _look = arg["--look=".Length..].Split(',').Select(v => double.Parse(v, System.Globalization.CultureInfo.InvariantCulture)).ToArray();
                if (_look.Length == 6) _cameraMode = 3;
            }
        }

        // With nothing on the command line saying which robot, the start screen asks.
        var userArgs = OS.GetCmdlineUserArgs();
        bool named = userArgs.Any(a => a.StartsWith("--robot=") || a.StartsWith("--config=") || a.StartsWith("--demo") || a.StartsWith("--import") || a == "--log");
        if (NextStart ?? (NextRobot == null && (!named || userArgs.Contains("--start-screen"))))
        {
            NextStart = null;
            _start = new StartScreen(Path.GetFullPath(Path.Combine(Main.DataRoot, "robots")), userArgs);
            var startLayer = new CanvasLayer();
            startLayer.AddChild(_start);
            AddChild(startLayer);
            return;
        }
        if (NextConfig != null) _configFile = NextConfig;
        if (NextRed is { } nextRed) _startRed = nextRed;
        if (NextManageDs is { } nextManage) _manageDs = nextManage;

        // The import form comes first when asked for, and when the folder holds no robot yet.
        if (NextRobot != null) robotFolder = NextRobot;
        _robotFolder = robotFolder;
        if (NextImport ?? (import || !File.Exists(Path.Combine(robotFolder, _configFile))))
        {
            _import = new ImportScreen(robotFolder, OS.GetCmdlineUserArgs());
            var layer = new CanvasLayer();
            layer.AddChild(_import);
            AddChild(layer);
            return;
        }

        _config = RobotConfig.Load(Path.Combine(robotFolder, _configFile));
        string modelPath = Path.Combine(robotFolder, "model.json");
        if (File.Exists(modelPath)) _model = RobotModel.FromJson(File.ReadAllText(modelPath));
        // Passive parts move as robot.json says where it gives points, otherwise as the importer worked out from the CAD.
        _config.Passives = _config.PassivesWith(_model);
        _session = new SimSession(_config, _model);
        _link = new SimLink(_session.Layout, _config.CanBus, port: _port, exclusive: true);
        // Where the robot code says it is. Projects publish that under different names: the one robot.json
        // gives, or else the usual ones (this project's telemetry, DogLog's, CTRE's swerve telemetry).
        _odometryTopics = [.. new[] { _config.OdometryTopic, "/Pose/robotPose", "/Robot/RobotState/EstimatedPose", "/Robot/Odometry/Pose", "/DriveState/Pose", "/SmartDashboard/DriveState/Pose" }.Where(t => t.Length > 0).Distinct()];
        _link.Watch([.. _odometryTopics, "/FMSInfo/IsRedAlliance", "/FMSInfo/FMSControlData"]);
        if (_watch.Count > 0) _link.Watch([.. _watch]);
        _link.DriverStation.RedAlliance = _startRed;
        // "Chooser/Routine" names the chooser too; projects call theirs different things.
        if (_autoName != null)
        {
            int slash = _autoName.IndexOf('/');
            string chooser = slash < 0 ? "Auto Mode" : _autoName[..slash];
            _link.Nt.Set(_link.Nt.Publish($"/SmartDashboard/{chooser}/selected", "string"), _autoName[(slash + 1)..]);
        }

        string fieldFile = Path.GetFullPath(Path.Combine(Main.DataRoot, "fields", "2026-rebuilt", "field.json"));
        if (File.Exists(fieldFile))
        {
            _field = FieldDefinition.FromJson(File.ReadAllText(fieldFile));
            FieldLength = _field.LengthM;
            FieldWidth = _field.WidthM;
        }
        string tagFile = Path.GetFullPath(Path.Combine(Main.DataRoot, "fields", "2026-rebuilt", "apriltags.json"));
        if (File.Exists(tagFile)) _tags = AprilTagField.FromJson(File.ReadAllText(tagFile));
        _visionPose = _config.Vision.PoseEstimate;
        _visionTargeting = _config.Vision.Targeting;
        if (_tags != null && _config.Cameras.Any(c => c.IsPhoton))
        {
            var tags = new List<double> { _tags.Length, _tags.Width };
            foreach (var tag in _tags.Tags) tags.AddRange([tag.Id, tag.Position.X, tag.Position.Y, tag.Position.Z, tag.Normal.X, tag.Normal.Y, tag.Normal.Z]);
            _link.SetPhotonCameras([.. _config.Cameras.Where(c => c.IsPhoton).Select(c => c.PhotonEntry())], [.. tags]);
        }
        if (_tags != null)
        {
            foreach (var c in _config.Cameras.Where(c => c.Type == "limelight"))
            {
                var mount = new CameraMount
                {
                    Name = c.Name,
                    Position = new Vec3(c.PoseM[0], c.PoseM[1], c.PoseM[2]),
                    PitchDeg = c.RpyDeg.Length > 1 ? c.RpyDeg[1] : 0,
                    YawDeg = c.RpyDeg.Length > 2 ? c.RpyDeg[2] : 0,
                };
                string t = "/" + c.Name + "/";
                var nt = _link.Nt;
                _cameras.Add(new Camera
                {
                    Config = c,
                    Emulator = new LimelightEmulator(mount, _tags, c.Name.GetHashCode()),
                    Mt1 = nt.Publish(t + "botpose_wpiblue", "double[]"), Mt2 = nt.Publish(t + "botpose_orb_wpiblue", "double[]"),
                    Tv = nt.Publish(t + "tv", "double"), Tx = nt.Publish(t + "tx", "double"), Ty = nt.Publish(t + "ty", "double"),
                    Ta = nt.Publish(t + "ta", "double"), Tid = nt.Publish(t + "tid", "double"),
                    Tl = nt.Publish(t + "tl", "double"), Cl = nt.Publish(t + "cl", "double"),
                });
            }
        }

        MatchArgs();
        BuildWorld();
        BuildRobot(robotFolder);
        BuildFuel();
        BuildHud();
        ResetRobot();
    }

    public override void _ExitTree() => _link?.Dispose();

    // ---------------------------------------------------------------------------------------------
    // Scene construction

    private static Vector3 ToGodot(Vec3 v) => new((float)v.X, (float)v.Z, (float)-v.Y);
    private static Vector3 FieldToGodot(double x, double y, double z = 0) => new((float)x, (float)z, (float)-y);

    private static Transform3D ToGodot(Pose p)
    {
        // Godot basis vectors x, y, z correspond to robot x, z, -y.
        var basis = new Basis(ToGodot(p.R * new Vec3(1, 0, 0)), ToGodot(p.R * new Vec3(0, 0, 1)), ToGodot(p.R * new Vec3(0, -1, 0)));
        return new Transform3D(basis, ToGodot(p.T));
    }

    private void BuildWorld()
    {
        var env = new Godot.Environment
        {
            BackgroundMode = Godot.Environment.BGMode.Color,
            BackgroundColor = new Color(0.16f, 0.17f, 0.19f),
            AmbientLightSource = Godot.Environment.AmbientSource.Color,
            AmbientLightColor = new Color(1, 1, 1),
            AmbientLightEnergy = 0.32f,
        };
        AddChild(new WorldEnvironment { Environment = env });
        var sun = new DirectionalLight3D { LightEnergy = 0.85f, ShadowEnabled = true };
        sun.RotationDegrees = new Vector3(-55, 35, 0);
        AddChild(sun);

        // Carpet.
        var floor = new StaticBody3D { Name = "Floor" };
        floor.AddChild(new MeshInstance3D
        {
            Mesh = new PlaneMesh { Size = new Vector2((float)FieldLength, (float)FieldWidth) },
            MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.33f, 0.35f, 0.37f), Roughness = 1 },
        });
        // Solid to fuel only: the robot stands on its wheel contacts, not on this.
        floor.CollisionLayer = LayerGround;
        floor.AddChild(new CollisionShape3D
        {
            Shape = new BoxShape3D { Size = new Vector3((float)FieldLength + 6, 1, (float)FieldWidth + 6) },
            Position = new Vector3(0, -0.5f, 0),
        });
        floor.Position = FieldToGodot(FieldLength / 2, FieldWidth / 2);
        AddChild(floor);

        // Without a field package: plain perimeter walls. A field package brings its own.
        if (_field == null)
        {
            const double h = 0.5, t = 0.1;
            Wall(FieldLength / 2, -t / 2, FieldLength + 2 * t, t, h);
            Wall(FieldLength / 2, FieldWidth + t / 2, FieldLength + 2 * t, t, h);
            Wall(-t / 2, FieldWidth / 2, t, FieldWidth, h);
            Wall(FieldLength + t / 2, FieldWidth / 2, t, FieldWidth, h);
        }

        if (_field != null) BuildField(_field);

        // Metre grid, so motion reads at a glance.
        var lines = new ImmediateMesh();
        lines.SurfaceBegin(Mesh.PrimitiveType.Lines);
        for (int x = 0; x <= (int)FieldLength; x++) { lines.SurfaceAddVertex(FieldToGodot(x, 0, 0.002)); lines.SurfaceAddVertex(FieldToGodot(x, FieldWidth, 0.002)); }
        for (int y = 0; y <= (int)FieldWidth; y++) { lines.SurfaceAddVertex(FieldToGodot(0, y, 0.002)); lines.SurfaceAddVertex(FieldToGodot(FieldLength, y, 0.002)); }
        lines.SurfaceEnd();
        AddChild(new MeshInstance3D
        {
            Mesh = lines,
            MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.45f, 0.47f, 0.5f), ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded },
        });

        // AprilTags, so it is clear what the cameras have to look at.
        if (_tags != null)
        {
            foreach (var tag in _tags.Tags)
            {
                // 5.11: an 8.125 in tag on a 10.5 in polycarbonate panel.
                float yaw = Mathf.Atan2((float)tag.Normal.Y, (float)tag.Normal.X);
                var at = new Transform3D(new Basis(Vector3.Up, yaw), FieldToGodot(tag.Position.X, tag.Position.Y, tag.Position.Z));
                var plate = new MeshInstance3D
                {
                    Mesh = new BoxMesh { Size = new Vector3(0.012f, 0.2667f, 0.2667f) },
                    MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.95f, 0.95f, 0.95f), ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded },
                    Transform = at,
                };
                plate.AddChild(new MeshInstance3D
                {
                    Mesh = new BoxMesh { Size = new Vector3(0.004f, 0.2064f, 0.2064f) },
                    MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.05f, 0.05f, 0.05f), ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded },
                    Position = new Vector3(0.008f, 0, 0),
                });
                AddChild(plate);
            }
        }

        _camera = new Camera3D { Fov = 55, Far = 200 };
        AddChild(_camera);
    }

    private static Color ToColor(double[] c) => new((float)c[0], (float)c[1], (float)c[2], c.Length > 3 ? (float)c[3] : 1);

    private static StandardMaterial3D Paint(double[] c, bool unshaded = false)
    {
        var color = ToColor(c);
        return new StandardMaterial3D
        {
            AlbedoColor = color,
            Roughness = 0.9f,
            CullMode = BaseMaterial3D.CullModeEnum.Disabled,
            Transparency = color.A < 0.99f ? BaseMaterial3D.TransparencyEnum.Alpha : BaseMaterial3D.TransparencyEnum.Disabled,
            ShadingMode = unshaded ? BaseMaterial3D.ShadingModeEnum.Unshaded : BaseMaterial3D.ShadingModeEnum.PerPixel,
        };
    }

    /// <summary>Everything in field.json: solid structures, bumps, floor areas and lines.</summary>
    private void BuildField(FieldDefinition field)
    {
        foreach (var b in field.Boxes)
        {
            var size = new Vector3((float)b.SizeM[0], (float)(b.HeightM[1] - b.HeightM[0]), (float)b.SizeM[1]);
            var at = new Transform3D(new Basis(Vector3.Up, (float)(b.YawDeg * Math.PI / 180)),
                FieldToGodot(b.CenterM[0], b.CenterM[1], (b.HeightM[0] + b.HeightM[1]) / 2));
            var mesh = new MeshInstance3D { Mesh = new BoxMesh { Size = size }, MaterialOverride = Paint(b.Color) };
            if (b.Solid)
            {
                var body = new StaticBody3D { Name = b.Name, Transform = at, PhysicsMaterialOverride = new PhysicsMaterial { Friction = 0.2f, Bounce = 0 } };
                body.AddChild(new CollisionShape3D { Shape = new BoxShape3D { Size = size } });
                if (b.Visible) body.AddChild(mesh); else mesh.Free();
                AddChild(body);
            }
            else if (!b.Visible) mesh.Free();
            else
            {
                mesh.Transform = at;
                AddChild(mesh);
            }
        }

        foreach (var p in field.Pipes)
        {
            Vector3 from = FieldToGodot(p.FromM[0], p.FromM[1], p.FromM[2]), to = FieldToGodot(p.ToM[0], p.ToM[1], p.ToM[2]);
            var axis = to - from;
            if (axis.Length() < 1e-4f) continue;
            // A cylinder mesh runs along its own y axis: turn that onto the pipe's direction.
            var y = axis.Normalized();
            var x = Mathf.Abs(y.Dot(Vector3.Up)) > 0.99f ? Vector3.Right : y.Cross(Vector3.Up).Normalized();
            var z = x.Cross(y);
            AddChild(new MeshInstance3D
            {
                Name = p.Name,
                Mesh = new CylinderMesh { TopRadius = (float)p.DiameterM / 2, BottomRadius = (float)p.DiameterM / 2, Height = axis.Length(), RadialSegments = 12 },
                Transform = new Transform3D(new Basis(x, y, z), (from + to) / 2),
                MaterialOverride = Paint(p.Color),
            });
            if (!p.Solid) continue;
            // A bar the robot can hook and fuel bounces off. A capsule runs along its own y axis too.
            var bar = new StaticBody3D { Name = p.Name + " bar", Transform = new Transform3D(new Basis(x, y, z), (from + to) / 2), PhysicsMaterialOverride = new PhysicsMaterial { Friction = 0.4f, Bounce = 0 } };
            bar.AddChild(new CollisionShape3D { Shape = new CapsuleShape3D { Radius = (float)p.DiameterM / 2, Height = axis.Length() } });
            AddChild(bar);
        }

        var panelFaces = new List<Vector3>();
        foreach (var p in field.Panels)
        {
            if (p.PointsM.Length < 3) continue;
            var corners = p.PointsM.Select(c => FieldToGodot(c[0], c[1], c[2])).ToArray();
            var st = new SurfaceTool();
            st.Begin(Mesh.PrimitiveType.Triangles);
            for (int i = 1; i + 1 < corners.Length; i++) { st.AddVertex(corners[0]); st.AddVertex(corners[i]); st.AddVertex(corners[i + 1]); }
            st.GenerateNormals();
            AddChild(new MeshInstance3D { Name = p.Name, Mesh = st.Commit(), MaterialOverride = Paint(p.Color) });
            for (int i = 1; i + 1 < corners.Length; i++) { panelFaces.Add(corners[0]); panelFaces.Add(corners[i]); panelFaces.Add(corners[i + 1]); }
        }
        if (panelFaces.Count > 0)
        {
            // Sheets are solid to fuel from both sides (a funnel, a net, a sloped cover), not to the robot.
            var sheets = new StaticBody3D { Name = "Panels", CollisionLayer = LayerGround };
            var shape = new ConcavePolygonShape3D { BackfaceCollision = true };
            shape.SetFaces(panelFaces.ToArray());
            sheets.AddChild(new CollisionShape3D { Shape = shape });
            AddChild(sheets);
        }

        foreach (var b in field.Bumps)
        {
            // A ridge along field y: two ramps meeting at the peak, with the triangular ends closed.
            double x0 = b.CenterM[0] - b.SizeM[0] / 2, x1 = b.CenterM[0] + b.SizeM[0] / 2, xm = b.CenterM[0];
            double y0 = b.CenterM[1] - b.SizeM[1] / 2, y1 = b.CenterM[1] + b.SizeM[1] / 2, h = b.PeakHeightM;
            var st = new SurfaceTool();
            st.Begin(Mesh.PrimitiveType.Triangles);
            void Tri(Vector3 a, Vector3 c, Vector3 d) { st.AddVertex(a); st.AddVertex(c); st.AddVertex(d); }
            void Quad(Vector3 a, Vector3 c, Vector3 d, Vector3 e) { Tri(a, c, d); Tri(a, d, e); }
            Quad(FieldToGodot(x0, y0), FieldToGodot(xm, y0, h), FieldToGodot(xm, y1, h), FieldToGodot(x0, y1));
            Quad(FieldToGodot(xm, y0, h), FieldToGodot(x1, y0), FieldToGodot(x1, y1), FieldToGodot(xm, y1, h));
            Tri(FieldToGodot(x0, y0), FieldToGodot(x1, y0), FieldToGodot(xm, y0, h));
            Tri(FieldToGodot(x0, y1), FieldToGodot(xm, y1, h), FieldToGodot(x1, y1));
            st.GenerateNormals();
            AddChild(new MeshInstance3D { Name = b.Name, Mesh = st.Commit(), MaterialOverride = Paint(b.Color) });
            // Fuel rolls over the ramps; the robot's wheels read the same surface from the field data.
            var ramp = new StaticBody3D { Name = b.Name + " surface", CollisionLayer = LayerGround };
            ramp.AddChild(new CollisionShape3D
            {
                Shape = new ConvexPolygonShape3D
                {
                    Points = [FieldToGodot(x0, y0), FieldToGodot(x1, y0), FieldToGodot(xm, y0, h), FieldToGodot(x0, y1), FieldToGodot(x1, y1), FieldToGodot(xm, y1, h)],
                },
            });
            AddChild(ramp);
        }

        foreach (var a in field.Areas)
        {
            AddChild(new MeshInstance3D
            {
                Name = a.Name,
                Mesh = new PlaneMesh { Size = new Vector2((float)a.SizeM[0], (float)a.SizeM[1]) },
                Position = FieldToGodot(a.CenterM[0], a.CenterM[1], 0.004),
                MaterialOverride = Paint(a.Color, unshaded: true),
            });
        }

        foreach (var l in field.Lines)
        {
            double dx = l.ToM[0] - l.FromM[0], dy = l.ToM[1] - l.FromM[1];
            var tape = new MeshInstance3D
            {
                Mesh = new PlaneMesh { Size = new Vector2((float)Math.Sqrt(dx * dx + dy * dy), 0.05f) },
                MaterialOverride = Paint(l.Color, unshaded: true),
            };
            tape.Transform = new Transform3D(new Basis(Vector3.Up, (float)Math.Atan2(dy, dx)),
                FieldToGodot((l.FromM[0] + l.ToM[0]) / 2, (l.FromM[1] + l.ToM[1]) / 2, 0.003));
            AddChild(tape);
        }
    }

    private void Wall(double x, double y, double sizeX, double sizeY, double height)
    {
        var size = new Vector3((float)sizeX, (float)height, (float)sizeY);
        var body = new StaticBody3D { Position = FieldToGodot(x, y, height / 2) };
        body.AddChild(new CollisionShape3D { Shape = new BoxShape3D { Size = size } });
        body.AddChild(new MeshInstance3D
        {
            Mesh = new BoxMesh { Size = size },
            MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.75f, 0.77f, 0.8f, 0.35f), Transparency = BaseMaterial3D.TransparencyEnum.Alpha },
        });
        body.PhysicsMaterialOverride = new PhysicsMaterial { Friction = 0.2f, Bounce = 0 };
        AddChild(body);
    }

    private void BuildRobot(string robotFolder)
    {
        float length = (float)_config.Chassis.BumperSizeM[0], width = (float)_config.Chassis.BumperSizeM[1];
        // The frame and bumpers are one solid block from just off the floor up to the deck.
        float height = (float)Math.Max(_config.Chassis.DeckHeightM - 0.05, 0.05);

        _chassis = new RigidBody3D
        {
            Name = "Chassis",
            Mass = (float)_config.Chassis.MassKg,
            CenterOfMassMode = RigidBody3D.CenterOfMassModeEnum.Custom,
            // A free body: gravity pulls it down and only its wheels (and, tipped over, its frame) hold it up.
            CollisionLayer = LayerRobot,
            CollisionMask = LayerStructure | LayerFuel,
            CanSleep = false,
            LinearDampMode = RigidBody3D.DampMode.Replace,
            AngularDampMode = RigidBody3D.DampMode.Replace,
            LinearDamp = 0,
            AngularDamp = 0,
            // No continuous collision detection: it cuts each step short at the first thing in the way, fuel
            // included, without taking the speed off. Ploughing through fuel the robot then crawled while
            // its wheels, which roll at the body's speed, reported full speed. At 5 m/s a step is 2 cm.
            ContinuousCd = _ccd,
            PhysicsMaterialOverride = new PhysicsMaterial { Friction = 0.3f, Bounce = 0 },
        };
        // Where the mass sits decides how the robot pitches and whether it tips. robot.json wins;
        // otherwise the CAD's mass estimate, scaled to the robot's real mass; otherwise a guess.
        var chassis = _config.Chassis;
        var cad = _model?.MassProperties() ?? (0, Vec3.Zero, Vec3.Zero);
        var com = chassis.ComM is { Length: 3 } c ? new Vec3(c[0], c[1], c[2]) : cad.MassKg > 1 ? RobotModel.CentreOfMass(cad.Com, cad.MassKg, chassis.MassKg) : new Vec3(0, 0, 0.2);
        // --com-height=METRES tries a centre-of-mass height without editing robot.json, for checking how the robot pitches.
        if (OS.GetCmdlineUserArgs().FirstOrDefault(a => a.StartsWith("--com-height=")) is { } tall)
            com = new Vec3(com.X, com.Y, double.Parse(tall["--com-height=".Length..], System.Globalization.CultureInfo.InvariantCulture));
        double scale = cad.MassKg > 1 ? chassis.MassKg / cad.MassKg : 0;
        double boxTilt = chassis.MassKg * (length * length * 0.6 + chassis.HeightM * chassis.HeightM) / 12;
        double rollInertia = chassis.TiltInertiaKgM2 is { Length: 2 } ti ? ti[0] : scale > 0 ? cad.Inertia.X * scale : boxTilt;
        double pitchInertia = chassis.TiltInertiaKgM2 is { Length: 2 } tj ? tj[1] : scale > 0 ? cad.Inertia.Y * scale : boxTilt;
        // Godot's axes for the body are x forward, y up, z right.
        _chassis.CenterOfMass = new Vector3((float)com.X, (float)com.Z, (float)-com.Y);
        _chassis.Inertia = new Vector3((float)rollInertia, (float)chassis.YawInertiaKgM2, (float)pitchInertia);
        GD.Print($"Mass properties: {chassis.MassKg:F1} kg, centre of mass ({com.X:F3}, {com.Y:F3}, {com.Z:F3}) m, inertia roll {rollInertia:F2} pitch {pitchInertia:F2} yaw {chassis.YawInertiaKgM2:F2} kg m2 (CAD estimate {cad.MassKg:F1} kg, CAD yaw inertia at this mass {cad.Inertia.Z * scale:F2})");

        // The frame and bumpers touch the floor only when the robot tips or lands hard.
        double hx = length / 2, hy = width / 2;
        var skids = new List<Vec3>();
        foreach (double z in new[] { 0.07, chassis.HeightM })
            foreach (double sx in new[] { 1.0, -1.0 })
                foreach (double sy in new[] { 1.0, -1.0 })
                    skids.Add(new Vec3(sx * hx, sy * hy, z));
        _contact = new GroundContact(new GroundContactConfig
        {
            MassKg = chassis.MassKg,
            WheelPositions = _session.Swerve.Config.ModulePositions,
            SagM = chassis.ContactSagM,
            Skids = skids,
        });

        // The frame and bumpers meet walls and field structures, not the floor: the wheels do that.
        // Their outline comes from the CAD with the rest of what is solid; without that, it is the
        // bumper rectangle from robot.json, in pieces where that names cutouts.
        bool fromCad = _config.Collision.FromCad && _model?.Colliders.Any(c => c.Body.Length == 0) == true;
        foreach (var r in fromCad ? [] : chassis.Footprint())
        {
            AddLowPart(new Pose(Mat3.Identity, new Vec3(r.X, r.Y, height / 2 + 0.05)), r.SizeX, r.SizeY, height);
            _chassis.AddChild(new CollisionShape3D
            {
                Shape = new BoxShape3D { Size = new Vector3((float)r.SizeX, height, (float)r.SizeY) },
                Position = new Vector3((float)r.X, height / 2 + 0.05f, (float)-r.Y),
            });
        }
        AddChild(_chassis);
        BuildRobotColliders();
        BuildImpacts();
        // Everything drawn hangs off this node.
        _visual = new Node3D { Name = "Visual" };
        _chassis.AddChild(_visual);

        bool anyMesh = false;
        if (_model != null)
        {
            foreach (var body in _model.Bodies)
            {
                var node = new Node3D { Name = body.Name };
                _visual.AddChild(node);
                _bodyNodes[body.Name] = node;
                string glb = Path.Combine(robotFolder, "meshes", body.Name + ".glb");
                if (!File.Exists(glb)) continue;
                var doc = new GltfDocument();
                var state = new GltfState();
                if (doc.AppendFromFile(glb, state) != Error.Ok) { GD.PushWarning($"Could not load {glb}"); continue; }
                node.AddChild(doc.GenerateScene(state));
                anyMesh = true;
            }
        }
        if (!anyMesh)
        {
            // No import yet: a bumper-sized box with a nose so heading is visible.
            _visual.AddChild(new MeshInstance3D
            {
                Mesh = new BoxMesh { Size = new Vector3(length, 0.15f, width) },
                Position = new Vector3(0, 0.1f, 0),
                MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(0.2f, 0.35f, 0.8f) },
            });
            _visual.AddChild(new MeshInstance3D
            {
                Mesh = new BoxMesh { Size = new Vector3(0.12f, 0.16f, 0.3f) },
                Position = new Vector3(length / 2, 0.1f, 0),
                MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(1f, 0.8f, 0.1f) },
            });
        }

        // Where the robot code thinks it is.
        _ghost = new MeshInstance3D
        {
            Mesh = new BoxMesh { Size = new Vector3(length, 0.03f, width) },
            MaterialOverride = new StandardMaterial3D
            {
                AlbedoColor = new Color(0.2f, 0.9f, 0.4f, 0.35f),
                Transparency = BaseMaterial3D.TransparencyEnum.Alpha,
                ShadingMode = BaseMaterial3D.ShadingModeEnum.Unshaded,
            },
            Visible = false,
        };
        AddChild(_ghost);
    }

    private void BuildHud()
    {
        var layer = new CanvasLayer();
        _hud = new Label { Position = new Vector2(16, 78), Visible = false };   // the detailed readout, F3
        _hud.AddThemeFontSizeOverride("font_size", 16);
        _hud.AddThemeColorOverride("font_shadow_color", new Color(0, 0, 0, 0.8f));
        _hud.AddThemeConstantOverride("shadow_offset_x", 1);
        _hud.AddThemeConstantOverride("shadow_offset_y", 1);
        layer.AddChild(_hud);
        BuildUi(layer);
        AddChild(layer);
    }

    // ---------------------------------------------------------------------------------------------
    // Simulation

    private Vec2 FieldPosition => new(_chassis.GlobalPosition.X, -_chassis.GlobalPosition.Z);

    /// <summary>
    /// Move the robot. The gyro reading the robot code sees does not jump: the offset between true
    /// heading and reported yaw absorbs the change, exactly as picking a real robot up and setting
    /// it down elsewhere leaves its gyro where it was.
    /// </summary>
    private void PlaceRobot(double x, double y, double headingRad)
    {
        _gyroOffset += headingRad - _heading;
        _heading = headingRad;
        _lastYaw = (float)Mathf.Wrap(headingRad, -Math.PI, Math.PI);
        // Stand it on the surface, tilted to sit on whatever is under its wheels. In the robot's own
        // Godot axes (x forward, y up, z right) turning about +z lifts the nose and about +x the left side.
        var (lift, pitch, roll) = _field?.RestingPose(x, y, headingRad, _session.Swerve.Config.ModulePositions) ?? (0, 0, 0);
        var basis = new Basis(Vector3.Up, (float)headingRad) * new Basis(new Vector3(0, 0, 1), (float)pitch) * new Basis(new Vector3(1, 0, 0), (float)roll);
        var before = _chassis.GlobalTransform;
        _chassis.GlobalTransform = new Transform3D(basis, FieldToGodot(x, y, lift));
        _chassis.LinearVelocity = Vector3.Zero;
        _chassis.AngularVelocity = Vector3.Zero;
        if (_fuelRoot != null) CarryFuel(before, _chassis.GlobalTransform);
        // The cameras report where the robot was a moment ago. It was never anywhere but here as far
        // as they are concerned: a frame from the old spot would drag the robot code's pose estimate
        // back toward it, and from far-off tags that takes seconds to undo.
        _poseHistory.Clear();
        _nextVision = 0;
        _visionBlankUntil = 0;
        ForgetImpacts(false);
        GhostProxies();
    }

    private void ResetRobot()
    {
        var p = _startOverride ?? _config.Chassis.StartPose;
        double deg = p.Length > 2 ? p[2] : 0;
        // robot.json gives the blue start; red starts at the same spot turned through the field centre.
        bool red = _manageDs ? _link.DriverStation.RedAlliance : RedAlliance;
        double x = p[0], y = p[1];
        // In a shared match the robot starts at the place its driver picked, as far from the wall as robot.json says.
        if (Net != null && Station > 0 && _startOverride == null) y = StationY(Station);
        if (red && _startOverride == null) { x = FieldLength - x; y = FieldWidth - y; deg += 180; }
        // Never inside another robot or the field: the nearest free place instead.
        if (Net != null) (x, y) = FreeSpot(x, y, deg * Math.PI / 180);
        PlaceRobot(x, y, deg * Math.PI / 180);
        _link.DriverStation.PoseSeed++; // odometry follows the robot back to the start
        ForgetImpacts(true);
    }

    public override void _PhysicsProcess(double delta)
    {
        if (NoSim) return;
        var body = ReadBody();
        // Unwrap yaw so the gyro never jumps by a full turn.
        float yaw = (float)body.Heading;
        _heading += Mathf.AngleDifference(_lastYaw, yaw);
        _lastYaw = yaw;

        var spin = body.BodyAngularVelocity;
        var bodyVelocity = body.BodyVelocity;
        var fieldVelocity = new Vec2(body.Velocity.X, body.Velocity.Y);
        double yawRate = spin.Z;
        _tilt = new ChassisTilt(body.Position.Z, body.Pitch, body.Roll, -spin.Y, spin.X);

        var frame = _hopperTest ? HopperTest(delta) : _tankTest ? TankTest(delta) : _link.LatestOut();
        if (frame != null && !_linked) _linkedSince = _elapsed;
        _linked = frame != null;
        if (_link.NewStatorLimits() is { } limits) _session.SetStatorLimits(limits);

        // The robot is a free body standing on its wheels. The floor's push under each wheel decides
        // how much grip that wheel has; the tread forces then act where the wheels touch, below the
        // centre of mass, so the robot squats, dives, leans and can leave the ground.
        _contact.Update(body, Surface);
        LoadClimbers();
        _session.Step(frame, new Vec2(bodyVelocity.X, bodyVelocity.Y), yawRate, delta, loads: _contact.Loads);
        for (int i = 0; i < _session.Swerve.Modules.Count; i++)
            Push(body, _contact.WheelForce(body, i, _session.Swerve.Modules[i].Force));
        foreach (var skid in _contact.SkidForces(body, Surface)) Push(body, skid);
        StepFuel(body, delta);
        FuelDebug(body);
        if (_tiltDebug && _tiltTicks > 0)
        {
            _tiltTicks--;
            var sw = _session.Swerve;
            GD.Print($"  tick t={_session.Time:F4} v=({body.BodyVelocity.X:F2},{body.BodyVelocity.Y:F2},{body.BodyVelocity.Z:F2}) pitch {body.Pitch * 180 / Math.PI:F2} deg rate {-spin.Y * 180 / Math.PI:F0} deg/s z {body.Position.Z * 1000:F1} mm loads [{string.Join(",", _contact.Loads.Select(l => l.ToString("F0")))}] tread [{string.Join(" ", sw.Modules.Select(m => $"({m.Force.X:F0},{m.Force.Y:F0})"))}] wheel speeds [{string.Join(",", sw.Modules.Select(m => (m.WheelSpeed * sw.Config.WheelRadiusM).ToString("F2")))}]");
        }
        if (_tiltDebug)
        {
            // Worst lean, hardest braking and lightest wheel in each half second, for checking how the robot pitches.
            _tiltPitch = Math.Max(_tiltPitch, Math.Abs(body.Pitch)); _tiltRoll = Math.Max(_tiltRoll, Math.Abs(body.Roll));
            _tiltLight = Math.Min(_tiltLight, _contact.Loads.Min());
            double accel = (new Vec2(body.Velocity.X, body.Velocity.Y) - _tiltLastV).Length / delta; _tiltLastV = new Vec2(body.Velocity.X, body.Velocity.Y);
            _tiltAccel = Math.Max(_tiltAccel, accel);
            if (_session.Time >= _tiltNext)
            {
                GD.Print($"TILT: t={_session.Time:F1} pitch {_tiltPitch * 180 / Math.PI:F1} deg, roll {_tiltRoll * 180 / Math.PI:F1} deg, peak accel {_tiltAccel / 9.81:F2} g, lightest wheel {_tiltLight:F0} N, speed {fieldVelocity.Length:F1} m/s, height {body.Position.Z * 1000:F1} mm");
                _tiltNext = _session.Time + 0.5; _tiltPitch = _tiltRoll = _tiltAccel = 0; _tiltLight = double.MaxValue;
            }
        }
        if (_ramSpeed > 0 && _elapsed > _ramAt)
        {
            // Everything that is part of the robot goes together, or the joints between them yank it over.
            var shove = _chassis.GlobalTransform.Basis.X * (float)_ramSpeed;
            _chassis.LinearVelocity = shove;
            foreach (var part in _mechColliders.Values) part.LinearVelocity = shove;
            foreach (var piece in _fuel) if (piece.Held) piece.Body.LinearVelocity = shove;
            if (--_ramTimes > 0) _ramAt += 1; else _ramSpeed = 0;
            _tiltTicks = 40;
        }
        StepImpacts();
        if (_rollTest) RollTest();
        if (_demoClimb && (int)(_session.Time * 4) != _climbLogTick)
        {
            _climbLogTick = (int)(_session.Time * 4);
            var climber = _session.Mechanisms.FirstOrDefault(m => m.Name == "climber");
            GD.Print($"CLIMB: t={_elapsed:F2} x={body.Position.X:F3} y={body.Position.Y:F3} lift={body.Position.Z * 100:F1}cm pitch={body.Pitch * 180 / Math.PI:F1} roll={body.Roll * 180 / Math.PI:F1} climber={(climber?.Joint.Position ?? 0) * 100:F1}cm {climber?.Joint.StatorCurrentA ?? 0:F0}A slideError={_slideError * 1000:F1}mm hooks={string.Join(",", _config.Passives.Select(p => $"{_colliderJoints.GetValueOrDefault(p.Name) * 180 / Math.PI:F0}"))} hookLoad={HookLoad:F2} wheels={string.Join(",", _contact.Loads.Select(l => $"{l:F0}"))}");
        }

        if (_session.Swerve.Modules.Any(m => m.Slipping)) _slipTicks++;
        {
            // Wheel odometry computed here with no latency, to tell model error from robot-side error.
            var sw = _session.Swerve;
            var sum = Vec2.Zero;
            foreach (var m in sw.Modules)
                sum += new Vec2(Math.Cos(m.Steer.Position), Math.Sin(m.Steer.Position)) * (m.WheelSpeed * sw.Config.WheelRadiusM * delta);
            if (!_wheelOdomInit || !_linked) { _wheelOdom = FieldPosition; _wheelOdomInit = true; }
            // Signed angle from each wheel's heading to the direction its contact patch is really moving.
            var rv = new Vec2(bodyVelocity.X, bodyVelocity.Y);
            for (int i = 0; i < sw.Modules.Count; i++)
            {
                var p = sw.Config.ModulePositions[i];
                var patch = new Vec2(rv.X - yawRate * p.Y, rv.Y + yawRate * p.X);
                if (patch.Length < 0.3) continue;
                double mis = Math.IEEERemainder(Math.Atan2(patch.Y, patch.X) - sw.Modules[i].Steer.Position, Math.PI) * 180 / Math.PI;
                _misSum += mis; _misAbs += Math.Abs(mis); _misN++;
            }
            _wheelOdom += (sum / sw.Modules.Count).Rotate(_heading);
        }
        _session.Fill(_link.InFrame, _heading - _gyroOffset, yawRate, _tilt);
        StepMatch();
        UpdateDriverStation();
        // An autonomous routine usually begins by declaring where the robot is, and the robot is then
        // moved there. Until that has happened the cameras would report the old spot, straight into
        // the fresh pose estimate, so they see nothing for the first moments of autonomous.
        bool auto = _manageDs && _link.DriverStation.Enabled && _link.DriverStation.Mode == 1;
        if (auto && !_wasAuto)
        {
            _visionBlankUntil = _session.Time + 0.3;
            foreach (var cam in _cameras) { _link.Nt.Set(cam.Mt1, new double[11]); _link.Nt.Set(cam.Mt2, new double[11]); _link.Nt.Set(cam.Tv, 0.0); }
        }
        _wasAuto = auto;
        _link.Send(FieldPosition, _heading, _tilt);
        UpdateVision();
    }

    // Field axes (x down the field, y left, z up) against Godot's (x, up, -y).
    private static Vec3 ToField(Vector3 v) => new(v.X, -v.Z, v.Y);
    private static Vector3 FromField(Vec3 v) => new((float)v.X, (float)v.Z, (float)-v.Y);

    /// <summary>The rigid body's state in field coordinates, at the robot origin rather than the centre of mass.</summary>
    private BodyState ReadBody()
    {
        var t = _chassis.GlobalTransform;
        // The body's own axes in Godot are x forward, y up, z right.
        Vec3 forward = ToField(t.Basis.X), left = ToField(-t.Basis.Z), up = ToField(t.Basis.Y);
        var rotation = new Mat3(forward.X, left.X, up.X, forward.Y, left.Y, up.Y, forward.Z, left.Z, up.Z);
        // The engine reports the velocity of the centre of mass; move it to the origin.
        var w = _chassis.AngularVelocity;
        var atOrigin = _chassis.LinearVelocity + w.Cross(-(t.Basis * _chassis.CenterOfMass));
        return new BodyState(ToField(t.Origin), rotation, ToField(atOrigin), ToField(w));
    }

    private void Push(BodyState body, PointForce f)
    {
        if (f.Force == Vec3.Zero) return;
        _chassis.ApplyForce(FromField(f.Force), FromField(f.Point - body.Position));
    }

    private (double Height, Vec2 Gradient) Surface(double x, double y) =>
        _field == null ? (0, Vec2.Zero) : (_field.SurfaceHeight(x, y), _field.SurfaceGradient(x, y));

    /// <summary>
    /// Publish what each Limelight would: at camera frame rate, describing the robot as it was one
    /// camera latency ago, which is what a real pipeline delivers and what the robot code compensates for.
    /// </summary>
    private void UpdateVision()
    {
        double now = _session.Time;
        _poseHistory.Enqueue((now, FieldPosition, _heading));
        while (_poseHistory.Count > 1 && _poseHistory.Peek().Time < now - VisionLatency) _poseHistory.Dequeue();
        if (now < _nextVision || _cameras.Count == 0) return;
        _nextVision = now + VisionPeriod;

        var (_, position, heading) = _poseHistory.Peek();
        var nt = _link.Nt;
        foreach (var cam in _cameras)
        {
            // A camera on a turret or an arm looks where that mechanism has carried it.
            if (cam.Config.Mount.Length > 0 && _model != null && _session.Mechanisms.FirstOrDefault(m => m.Name == cam.Config.Mount) is { } carrier)
            {
                cam.AtZero ??= cam.Emulator.Mount;
                cam.Emulator.Mount = cam.AtZero.MovedBy(_model.PoseInChassis(carrier.Body, _jointPositions) * _model.ZeroPoseInChassis(carrier.Body).Inverse());
            }
            var frame = cam.Emulator.Capture(position, heading, VisionLatency * 1000);
            cam.TagsSeen = frame.Tags.Count;

            bool pose = _visionPose && (cam.Config.PoseEstimate ?? true) && now >= _visionBlankUntil;
            var none = new double[11];
            nt.Set(cam.Mt1, pose ? frame.BotposeBlue : none);
            nt.Set(cam.Mt2, pose ? frame.BotposeOrbBlue : none);

            var target = _visionTargeting && (cam.Config.Targeting ?? true) ? frame.Primary : null;
            nt.Set(cam.Tv, target != null ? 1.0 : 0.0);
            nt.Set(cam.Tx, target?.TxDeg ?? 0);
            nt.Set(cam.Ty, target?.TyDeg ?? 0);
            nt.Set(cam.Ta, target?.AreaPercent ?? 0);
            nt.Set(cam.Tid, target?.Id ?? -1);
            nt.Set(cam.Tl, VisionLatency * 500);
            nt.Set(cam.Cl, VisionLatency * 500);
        }
    }

    private void UpdateDriverStation()
    {
        var ds = _link.DriverStation;
        ds.Manage = _manageDs;
        if (!_demo) RunMatchClock();        // scripted runs are not cut off by the clock
        ds.Enabled = _enabled && !_between;
        ds.Mode = _between ? 0 : _mode;
        ds.MatchTime = _demo ? -1 : MatchTimeLeft;
        if (!_manageDs) return;

        if (_demo)
        {
            // Scripted stick input for unattended checks. Stays inside the field from the start pose.
            ds.Enabled = _enabled = _elapsed > 1.5;
            double t = _elapsed, lx = 0, ly = 0, rx = 0;
            ds.Enabled = _enabled = _elapsed > (_mode == 1 ? 5.0 : 3.0);
            if (_demoIdle) { lx = 0.04; ly = -0.03; rx = 0.05; }    // enabled, hands off: a real stick never rests at exactly zero
            else if (t < 2) { }
            else if (_demoSpin) { lx = -0.7 * Math.Sin(1.6 * (t - 2)); ly = -0.7 * Math.Cos(1.6 * (t - 2)); rx = -1.0; } // fast circle clear of the walls, spinning flat out
            else if (_demoBump)
            {
                // Sideways to line up with the left bump, over it into the neutral zone, and back.
                var at = FieldPosition;
                if (_bumpPhase == 0) { lx = -0.4; if (at.Y > 5.5) _bumpPhase = 1; }
                else if (_bumpPhase == 1) { ly = -_bumpStick; if (at.X > 6.6) _bumpPhase = 2; }
                else if (_bumpPhase == 2) { ly = _bumpStick; if (at.X < 2.6) _bumpPhase = 3; }
            }
            else if (_demoFuel)
            {
                // Away from the hub: put the intake down (A), then back into the depot with the
                // roller running (right bumper). Facing the hub: hold the trigger and empty the hopper.
                var at = FieldPosition;
                bool facingHub = Math.Cos(_heading) > 0;
                int buttons = 0;
                double trigger = 0;
                if (t < 3.5) { }                                    // buttons count only once the robot is enabled
                else if (facingHub) trigger = 1;
                else if (t < 4.1) buttons = 1;
                else { buttons = 1 << 5; if (at.X > 0.72) ly = 0.22; }
                _link.SetJoystick(0, buttons, -1, 0, ly, 0, trigger, 0, 0);
                return;
            }
            else if (_demoPlough)
            {
                // Intake down and running, then hard through whatever fuel is ahead, sideways while spinning, and back:
                // rough driving in a pile, to see whether any piece ends up somewhere it should not be.
                double u = t - 4.1;
                if (u > 0 && u < 1.5) ly = -0.9;
                else if (u <= 0) { }
                else if (u < 3) { lx = -0.8; rx = 0.7; }
                else if (u < 4.5) { lx = 0.8; rx = -0.7; }
                else if (u < 6) ly = 0.9;
                else if (u < 7.5) { ly = -0.9; rx = 0.5; }
                else if (u < 9) ly = 0.9;
                _link.SetJoystick(0, t < 3.5 ? 0 : t < 4.1 ? 1 : u < 9.5 ? 1 << 5 : 0, -1, lx, ly, 0, 0, rx, 0);
                return;
            }
            else if (_demoClimb)
            {
                // One press of the D-pad (right, or left with --demo=climb:left): the robot code's own climb, start to finish.
                _link.SetJoystick(0, 0, t > 4 && t < 4.4 ? _climbPov : -1, 0, 0, 0, 0, 0, 0);
                return;
            }
            else if (_demoShuttle) { if (FieldPosition.Y > 6.0) _shuttleDown = true; else if (FieldPosition.Y < 2.0) _shuttleDown = false; lx = _shuttleDown ? 1 : -1; } // flat out side to side, reversing hard at each end
            else if (_demoFull) ly = t < 3 ? 0 : t < 5.5 ? -1 : 0;  // from rest, full stick forward, release
            else if (_demoWall) ly = -0.6;                          // straight into the far wall and keep pushing
            else if (t < 4) ly = -0.6;                              // forward
            else if (t < 6) lx = -0.3;                              // strafe left
            else if (t < 8) { ly = 0.5; lx = 0.3; rx = -0.4; }      // back and right while spinning
            else if (t < 10) ly = ((int)(t * 2) % 2 == 0) ? -1 : 1; // full-stick reversals
            else if (t < 12) rx = 0.8;                              // spin in place
            else if (t < 14) { ly = -0.7; rx = 0.3; }               // arc
            _link.SetJoystick(0, 0, -1, lx, ly, 0, 0, rx, 0);
            return;
        }

        // The first gamepad is the driver (port 0), a second one the operator (port 1).
        var pads = Input.GetConnectedJoypads();
        for (int port = 0; port < Math.Min(pads.Count, 2); port++)
        {
            int pad = pads[port];
            int buttons = 0;
            // WPILib Xbox button numbers 1-10: A B X Y LB RB Back Start LS RS.
            JoyButton[] map = [JoyButton.A, JoyButton.B, JoyButton.X, JoyButton.Y, JoyButton.LeftShoulder, JoyButton.RightShoulder, JoyButton.Back, JoyButton.Start, JoyButton.LeftStick, JoyButton.RightStick];
            for (int i = 0; i < map.Length; i++) if (Input.IsJoyButtonPressed(pad, map[i])) buttons |= 1 << i;
            int pov = -1;
            bool up = Input.IsJoyButtonPressed(pad, JoyButton.DpadUp), down = Input.IsJoyButtonPressed(pad, JoyButton.DpadDown);
            bool left = Input.IsJoyButtonPressed(pad, JoyButton.DpadLeft), right = Input.IsJoyButtonPressed(pad, JoyButton.DpadRight);
            if (up) pov = right ? 45 : left ? 315 : 0;
            else if (down) pov = right ? 135 : left ? 225 : 180;
            else if (right) pov = 90;
            else if (left) pov = 270;
            _link.SetJoystick(port, buttons, pov,
                Input.GetJoyAxis(pad, JoyAxis.LeftX), Input.GetJoyAxis(pad, JoyAxis.LeftY),
                Input.GetJoyAxis(pad, JoyAxis.TriggerLeft), Input.GetJoyAxis(pad, JoyAxis.TriggerRight),
                Input.GetJoyAxis(pad, JoyAxis.RightX), Input.GetJoyAxis(pad, JoyAxis.RightY));
        }
        if (pads.Count == 0 && Typing) _link.SetJoystick(0, 0, -1, 0, 0, 0, 0, 0, 0);   // the keys are going into a box, not to the robot
        else if (pads.Count == 0)
        {
            // Keyboard stand-in for the driver's controller: WASD translate, Q/E rotate,
            // J = A, K = right bumper, L = right trigger, arrow keys = D-pad.
            double lx = (Input.IsKeyPressed(Key.D) ? 1 : 0) - (Input.IsKeyPressed(Key.A) ? 1 : 0);
            double ly = (Input.IsKeyPressed(Key.S) ? 1 : 0) - (Input.IsKeyPressed(Key.W) ? 1 : 0);
            double rx = (Input.IsKeyPressed(Key.E) ? 1 : 0) - (Input.IsKeyPressed(Key.Q) ? 1 : 0);
            int buttons = (Input.IsKeyPressed(Key.J) ? 1 : 0) | (Input.IsKeyPressed(Key.K) ? 1 << 5 : 0);
            int pov = Input.IsKeyPressed(Key.Up) ? 0 : Input.IsKeyPressed(Key.Right) ? 90 : Input.IsKeyPressed(Key.Down) ? 180 : Input.IsKeyPressed(Key.Left) ? 270 : -1;
            _link.SetJoystick(0, buttons, pov, lx, ly, 0, Input.IsKeyPressed(Key.L) ? 1 : 0, rx, 0);
        }
    }

    public override void _UnhandledKeyInput(InputEvent e)
    {
        if (NoSim) return;
        if (e is not InputEventKey { Pressed: true, Echo: false } key) return;
        if (UiKey(key.Keycode)) return;
        switch (key.Keycode)
        {
            case Key.R: ResetRobot(); break;
            case Key.F2: NextRobot = _robotFolder; NextImport = true; GetTree().ReloadCurrentScene(); break;
            case Key.C: _cameraMode = _cameraMode switch { 0 => 4, 4 => 1, 1 => 2, _ => 0 }; break; // chase, driver, field, top-down
            case Key.P when _haveOdom: PlaceRobot(_odom.X, _odom.Y, _odomDeg * Math.PI / 180); break;
            case Key.V: _visionPose = !_visionPose; break;
            case Key.F: StageFuel(); break;
            case Key.G: ToggleDriverStation(); break;
            case Key.Enter when _manageDs: ToggleEnable(); break;
            case Key.Space: StopMine(); break;
            case Key.Key1: SetMode(0); break;
            case Key.Key2: SetMode(1); break;
            case Key.Key3: SetMode(2); break;
            case Key.B when _manageDs: SetAlliance(!_link.DriverStation.RedAlliance); break;
        }
    }

    // ---------------------------------------------------------------------------------------------
    // Presentation

    public override void _Process(double delta)
    {
        if (NoSim) return;
        _elapsed += delta;
        if (_demo) _manageDs = true;

        // Over a bump the robot is drawn lifted and tilted to sit on the surface under its wheels.
        // Mechanism bodies follow their joints.
        if (_model != null)
        {
            foreach (var m in _session.Mechanisms) _jointPositions[m.Body] = m.Joint.Position;
            foreach (var passive in _config.Passives) _jointPositions[passive.Name] = _colliderJoints.GetValueOrDefault(passive.Name);
            foreach (var body in _model.Bodies.Where(b => b.Parent != null))
                _bodyNodes[body.Name].Transform = ToGodot(_model.PoseInChassis(body.Name, _jointPositions));
        }
        DrawProxies();

        if (ReadOdometry() is { } read && read.Serial != _odomSerial && read.Pose is { Length: 3 } p)
        {
            var v = read;
            // When the robot code resets its own pose (an autonomous routine does at its start), the
            // estimate jumps further than the robot could have driven and lands away from where the
            // robot is. On a real field the robot would have been placed there by hand, so move it.
            // A reset that lands on the robot (the simulator seeding odometry) is left alone.
            var next = new Vec2(p[0], p[1]);
            double speed = new Vec2(_chassis.LinearVelocity.X, _chassis.LinearVelocity.Z).Length;
            // Not in the first moments of a link: taking over from the built-in simulation makes
            // odometry lurch before it is seeded. And never to somewhere off the field.
            bool onField = next.X > 0 && next.X < FieldLength && next.Y > 0 && next.Y < FieldWidth;
            if (_haveOdom && _linked && _odomSerial >= 0 && _elapsed - _linkedSince > 1.0 && onField &&
                (next - _odom).Length > Math.Max(0.5, speed * 0.25) && (next - FieldPosition).Length > 0.25)
            {
                PlaceRobot(next.X, next.Y, p[2] * Math.PI / 180);
                _movedNoteUntil = _elapsed + 4;
            }
            _odomSerial = v.Serial;
            _odom = new Vec2(p[0], p[1]);
            _odomDeg = p[2];
            _haveOdom = true;
            _ghost.Visible = _linked;
            _ghost.GlobalTransform = new Transform3D(new Basis(Vector3.Up, (float)(_odomDeg * Math.PI / 180)), FieldToGodot(p[0], p[1], 0.02));
        }

        if (((_demoFull && _elapsed > 2.9 && _elapsed < 4.2 && Engine.GetPhysicsFrames() % 12 == 0) || ((_demoIdle || (_demoFull && _elapsed > 6)) && Engine.GetPhysicsFrames() % 480 == 0)) && _lastDiag != Engine.GetPhysicsFrames())
        {
            _lastDiag = Engine.GetPhysicsFrames();
            var sw = _session.Swerve;
            GD.Print($"  L t={_elapsed:F2} hdg={_heading * 180 / Math.PI:F1} odomHdg={_odomDeg:F1} v=({_chassis.LinearVelocity.X:F2},{-_chassis.LinearVelocity.Z:F2}) batt={_session.BatteryVolts:F1} " + string.Join(" | ", sw.Modules.Select(m => $"az={m.Steer.Position * 180 / Math.PI:F2} sV={m.Steer.AppliedVolts:F3} V={m.DriveVolts:F3} wheel={m.WheelAngle:F4} F=({m.Force.X:F0},{m.Force.Y:F0}){(m.Slipping ? "*" : "")}")));
        }
        double logHz = _logHz > 0 ? _logHz : _demoBump || _demoFull || _demoShuttle ? 10 : 2;
        if ((_demo || _log) && (int)(_elapsed * logHz) != (int)((_elapsed - delta) * logHz))
        {
            if (_watch.Count > 0 || _config.Sensors.Count > 0)
                GD.Print($"WATCH t={_elapsed:F1} " + string.Join(" ", _watch.Select(w => $"{w[(w.LastIndexOf('/') + 1)..]}={(_link.Nt.Get(w)?.Value is object?[] list ? "[" + string.Join(", ", list.Select(v => v is double d ? d.ToString("F2") : v?.ToString())) + "]" : _link.Nt.Get(w)?.Value ?? "none")}"))
                    + " | " + string.Join(" ", _config.Sensors.Select(s => $"{s.Name}:{(_session.BlockedSensors.Contains(s.Name) ? 1 : 0)}"))
                    + " | " + string.Join(" ", _session.Rollers.Select(r => $"{r.Config.Name}={r.Rps:F0}")) + $" held={_fuelHandler.Held} shots={_fuelHandler.Shots}");
            var m0 = _session.Swerve.Modules[0];
            double gap = _haveOdom ? (FieldPosition - _odom).Length : -1;
            if (_elapsed > 2.5) _maxGap = Math.Max(_maxGap, gap);
            GD.Print($"t={_elapsed:F1} fps={Engine.GetFramesPerSecond():F0} true=({FieldPosition.X:F2},{FieldPosition.Y:F2},{_heading * 180 / Math.PI:F0}) odom=({_odom.X:F2},{_odom.Y:F2},{_odomDeg:F0}) gap={gap * 100:F1}cm maxGap={_maxGap * 100:F1}cm speed={new Vec2(_chassis.LinearVelocity.X, _chassis.LinearVelocity.Z).Length:F2} driveV={m0.DriveVolts:F2} driveA={m0.DriveStatorCurrentA:F0} supplyA={m0.DriveStatorCurrentA * m0.DriveVolts / _session.BatteryVolts:F0} wheel={m0.WheelSpeed * _session.Swerve.Config.WheelRadiusM:F2} slipTicks={_slipTicks} misalign(mean,abs)=({_misSum / Math.Max(1, _misN):F1},{_misAbs / Math.Max(1, _misN):F1})deg w={_chassis.AngularVelocity.Y:F2} inSimWheelGap={(FieldPosition - _wheelOdom).Length * 100:F1}cm lag={_link.EchoLagFrames} linked={_linked} other={_link.OtherSimulator} tilt=(pitch {_tilt.Pitch * 180 / Math.PI:F1}, roll {_tilt.Roll * 180 / Math.PI:F1}, lift {_tilt.Lift * 100:F1}cm) loads=[{string.Join(",", _contact.Loads.Select(l => l.ToString("F0")))}] {FuelHud()} flywheel={_session.Rollers.FirstOrDefault(r => r.Config.Name == "flywheel")?.Rps ?? 0:F1}rps rollers=[{string.Join(",", _session.Rollers.Select(r => r.Rps.ToString("F0")))}] pivot={_session.Mechanisms.FirstOrDefault()?.Joint.Position ?? 0:F2} bridge=[{_link.BridgeStatus}]");
        }

        UpdateCamera();
        UpdateHud();
        UpdateUi();

        if (_screenshot != null && _elapsed >= _screenshotAfter)
        {
            GetViewport().GetTexture().GetImage().SavePng(_screenshot);
            _screenshot = null;
            GetTree().Quit();
        }
    }

    /// <summary>The alliance the robot code believes it is on, whoever is acting as driver station.</summary>
    private bool RedAlliance
    {
        get
        {
            if (_link.Nt.Get("/FMSInfo/IsRedAlliance") is not { } red || _link.Nt.Get("/FMSInfo/FMSControlData") is not { } control)
                return _link.DriverStation.RedAlliance; // no robot code yet: what we would ask for
            // With no driver station attached WPILib reports red but the alliance is really unknown,
            // which robot code treats as blue.
            bool attached = ((int)control.AsDouble() & 32) != 0;
            return attached && red.AsDouble() != 0;
        }
    }

    private void UpdateCamera()
    {
        var robot = _chassis.GlobalPosition;
        switch (_cameraMode)
        {
            case 0: // behind and above, following heading loosely
                var back = new Vector3(Mathf.Cos((float)_heading), 0, -Mathf.Sin((float)_heading)) * -3.2f;
                var want = robot + back + new Vector3(0, 2.2f, 0);
                // Stay inside the field walls, so a robot near a wall is not viewed through it.
                want.X = Mathf.Clamp(want.X, 0.4f, (float)FieldLength - 0.4f);
                want.Z = Mathf.Clamp(want.Z, -(float)FieldWidth + 0.4f, -0.4f);
                _camera.GlobalPosition = _camera.GlobalPosition.Lerp(want, 0.08f);
                _camera.LookAt(robot + new Vector3(0, 0.4f, 0));
                break;
            case 4: // driver's view: from behind our own alliance wall, never turning, so stick-up is always up the screen
                const float pitch = 0.61f, distance = 5.5f;
                float side = RedAlliance ? -1 : 1;
                _camera.GlobalPosition = robot + new Vector3(-side * Mathf.Cos(pitch) * distance, 0.3f + Mathf.Sin(pitch) * distance, 0);
                _camera.GlobalRotation = new Vector3(-pitch, -side * Mathf.Pi / 2, 0);
                break;
            case 3: // fixed view from --look=x,y,z,targetX,targetY,targetZ (field metres), for screenshots
                _camera.GlobalPosition = FieldToGodot(_look[0], _look[1], _look[2]);
                _camera.LookAt(FieldToGodot(_look[3], _look[4], _look[5]));
                break;
            case 1: // whole field from the long side
                _camera.GlobalPosition = FieldToGodot(FieldLength / 2, -5.5, 9.5);
                _camera.LookAt(FieldToGodot(FieldLength / 2, FieldWidth / 2 - 0.5));
                break;
            default: // straight down, blue alliance wall at the left
                _camera.GlobalPosition = FieldToGodot(robot.X, -robot.Z, 9);
                _camera.GlobalRotation = new Vector3(-Mathf.Pi / 2, 0, 0);
                break;
        }
    }

    private void UpdateHud()
    {
        var pos = FieldPosition;
        string link = _link.Duplicate ? "ANOTHER ScreamSim WINDOW is already open and has the robot. Close it and this one takes over."
            : !_link.Nt.Connected ? "waiting for robot code (start the WPILib simulation)"
            : _link.OtherSimulator ? "ANOTHER SIMULATOR is driving this robot code. Close one of them."
            : _link.BridgeStatus.Contains("NOT REGISTERED", StringComparison.Ordinal) ? _link.BridgeStatus
            : !_linked ? $"NetworkTables connected, waiting for the bridge (is SimBridge.start() called?)  {_link.BridgeStatus}"
            : $"linked, lag {_link.EchoLagFrames} frames";
        string ds = _manageDs
            ? $"driver station: ScreamSim  [{(_mode == 1 ? "AUTO" : "TELEOP")}] {(RedAlliance ? "RED" : "BLUE")} {(_enabled ? "ENABLED" : "disabled")}   Enter enable, Space disable, 1 teleop, 2 auto, B alliance, G hand back"
            : $"driver station: external (FRC Driver Station or WPILib sim GUI)  {(RedAlliance ? "RED" : "BLUE")}   G to drive from this window";
        if (_link.DriverStationConflict)
            ds = "DRIVER STATION CONFLICT: the WPILib sim GUI is also sending driver-station data. In the sim GUI choose DS > Turn off DS, or press G here to hand back.";
        string odom = _haveOdom ? $"odometry  x {_odom.X,6:F2}  y {_odom.Y,6:F2}  {_odomDeg,6:F1} deg   gap {(pos - _odom).Length * 100,5:F1} cm   (P: place robot here)" : "odometry  not published";
        var lines = new List<string>
        {
            $"ScreamSim  {_config.Name}   {Engine.GetFramesPerSecond():F0} fps",
            link,
            ds,
            $"true pose x {pos.X,6:F2}  y {pos.Y,6:F2}  {Mathf.RadToDeg((float)Mathf.Wrap(_heading, -Math.PI, Math.PI)),6:F1} deg   speed {new Vec2(_chassis.LinearVelocity.X, _chassis.LinearVelocity.Z).Length:F2} m/s",
            odom,
            $"tilt   pitch {Mathf.RadToDeg((float)_tilt.Pitch),5:F1}  roll {Mathf.RadToDeg((float)_tilt.Roll),5:F1} deg   lift {_tilt.Lift * 100,4:F1} cm",
            $"battery {_session.BatteryVolts:F2} V   {_session.SupplyCurrentA,5:F0} A",
            FuelHud(),
        };
        foreach (var m in _session.Mechanisms)
            lines.Add($"{m.Name,-12} {m.Joint.Position,7:F3}   rotor {m.RotorRotations,6:F2} rot   {m.Joint.AppliedVolts,5:F1} V");
        foreach (var r in _session.Rollers)
            lines.Add($"{r.Config.Name,-12} {r.Rps,7:F1} rps   {r.Joint.AppliedVolts,5:F1} V");
        if (_cameras.Count > 0)
            lines.Add($"vision pose estimates {(_visionPose ? "ON" : "off")} (V)   tags in view: " + string.Join("  ", _cameras.Select(c => $"{c.Config.Name.Replace("limelight-", "")} {c.TagsSeen}")));
        if (_elapsed < _movedNoteUntil) lines.Add("robot code reset its pose: robot moved to match");
        lines.Add("R reset (also resets odometry)   C camera   F2 import");
        _hud.Text = string.Join("\n", lines);
    }
}
