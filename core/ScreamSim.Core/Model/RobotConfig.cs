using System.Text.Json;
using System.Text.Json.Serialization;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Motors;
using ScreamSim.Core.Net;
using ScreamSim.Core.Swerve;

namespace ScreamSim.Core.Model;

/// <summary>robot.json: everything about the robot that CAD does not supply. Every value is a sim setting.</summary>
public sealed class RobotConfig
{
    public int Schema { get; set; } = 1;
    public string Name { get; set; } = "robot";
    public string CanBus { get; set; } = "";
    /// <summary>
    /// Motor controllers that are not Talon FX, by kind: "sparkmax" or "sparkflex", each with the
    /// CAN IDs of that kind. Every motor not listed here is a Talon FX.
    /// </summary>
    public Dictionary<string, List<int>> Controllers { get; set; } = [];
    /// <summary>
    /// NetworkTables topic the robot code publishes its pose estimate on: three numbers (x, y in
    /// metres, heading in degrees) or a Pose2d struct. Left out, the usual places are tried.
    /// </summary>
    public string OdometryTopic { get; set; } = "";
    public ChassisConfig Chassis { get; set; } = new();
    public DrivetrainConfig Drivetrain { get; set; } = new();
    public List<MechanismConfig> Mechanisms { get; set; } = [];
    public List<RollerConfig> Rollers { get; set; } = [];
    public List<IntakeConfig> Intakes { get; set; } = [];
    public List<ColliderConfig> Colliders { get; set; } = [];
    public List<PassiveConfig> Passives { get; set; } = [];
    public CollisionConfig Collision { get; set; } = new();
    public List<ConveyorConfig> Conveyors { get; set; } = [];
    public HopperConfig Hopper { get; set; } = new();
    public List<ShooterConfig> Shooters { get; set; } = [];
    public VisionConfig Vision { get; set; } = new();
    public List<CameraConfig> Cameras { get; set; } = [];
    /// <summary>Beam breaks and range sensors that see game pieces inside the robot.</summary>
    public List<SensorConfig> Sensors { get; set; } = [];
    public ImportConfig Import { get; set; } = new();

    public static readonly JsonSerializerOptions Json = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        PropertyNameCaseInsensitive = true,
        WriteIndented = true,
        ReadCommentHandling = JsonCommentHandling.Skip,
        AllowTrailingCommas = true,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
    };

    public static RobotConfig FromJson(string json) =>
        JsonSerializer.Deserialize<RobotConfig>(json, Json) ?? throw new FormatException("Empty robot.json.");
    public static RobotConfig Load(string path) => FromJson(File.ReadAllText(path));

    /// <summary>The passive parts with their motion: as written here where points are given, otherwise as the importer worked it out.</summary>
    public List<PassiveConfig> PassivesWith(RobotModel? model) =>
        Passives.Select(p => p.Points.Length > 0 || model == null ? p : model.Passives.FirstOrDefault(m => m.Name == p.Name) ?? p).ToList();
    public string ToJson() => JsonSerializer.Serialize(this, Json);

    /// <summary>Every device the bridge must bind, in frame order.</summary>
    public DeviceLayout BuildLayout()
    {
        var keys = new List<string>();
        if (Drivetrain.IsTank)
            keys.AddRange(Drivetrain.Left.Motors.Concat(Drivetrain.Right.Motors).Select(MotorKey));
        else
            foreach (var m in Drivetrain.Modules)
            {
                keys.Add(MotorKey(m.Drive));
                keys.Add(MotorKey(m.Steer));
                keys.Add(DeviceLayout.CanCoder(m.Encoder));
            }
        if (Drivetrain.Gyro is { } gyro) keys.Add(gyro.Key);
        keys.AddRange(Mechanisms.SelectMany(m => m.Motors).Select(MotorKey));
        keys.AddRange(Rollers.SelectMany(r => r.Motors).Select(MotorKey));
        keys.AddRange(Sensors.Select(s => s.Key));
        return new DeviceLayout(keys);
    }

    /// <summary>The frame name of the motor controller with this CAN ID.</summary>
    public string MotorKey(int can) =>
        Controllers.FirstOrDefault(c => c.Value.Contains(can)).Key is { } kind ? $"{kind.ToLowerInvariant()}/{can}" : DeviceLayout.TalonFx(can);

    /// <summary>
    /// The drivetrain as the wheel model sees it. A tank drive is the same model with every wheel
    /// fixed pointing forward and each side's motors shared among that side's wheels.
    /// </summary>
    public SwerveConfig ToSwerveConfig() => new()
    {
        DriveMotorsPerModule = Drivetrain.IsTank ? (double)System.Math.Max(1, Drivetrain.Left.Motors.Count) / System.Math.Max(1, Drivetrain.WheelXM.Length) : 1,
        LateralGrip = Drivetrain.IsTank ? Drivetrain.WheelPositions().Select((_, i) => Drivetrain.OmniWheels.Contains(i % Drivetrain.WheelXM.Length) ? Drivetrain.OmniSideGrip : 1.0).ToList() : null,
        MassKg = Chassis.MassKg,
        YawInertiaKgM2 = Chassis.YawInertiaKgM2,
        WheelRadiusM = Drivetrain.WheelRadiusM,
        WheelFriction = Drivetrain.WheelFriction,
        DriveRatio = Drivetrain.DriveRatio,
        SteerRatio = Drivetrain.SteerRatio,
        CouplingRatio = Drivetrain.CouplingRatio,
        DriveMotor = DcMotor.ByName(Drivetrain.DriveMotor),
        SteerMotor = DcMotor.ByName(Drivetrain.SteerMotor),
        ModulePositions = Drivetrain.WheelPositions(),
        DriveEfficiency = Drivetrain.DriveEfficiency,
        FrictionCoupling = Drivetrain.FrictionCoupling,
        TireSlipAngleDeg = Drivetrain.TireSlipAngleDeg,
        KineticFraction = Drivetrain.KineticFraction,
        DriveStatorLimitA = Drivetrain.DriveStatorLimitA,
        SteerStatorLimitA = Drivetrain.SteerStatorLimitA,
    };
}

public sealed class ChassisConfig
{
    public double MassKg { get; set; } = 50;
    public double YawInertiaKgM2 { get; set; } = 5;
    /// <summary>
    /// Centre of mass in the robot frame (x forward, y left, z up from the floor), metres.
    /// Left out, it is taken from the imported CAD's mass estimate.
    /// </summary>
    public double[]? ComM { get; set; }
    /// <summary>Moments of inertia about the centre of mass for roll and pitch, kg·m². Left out, estimated from the CAD.</summary>
    public double[]? TiltInertiaKgM2 { get; set; }
    /// <summary>Height of the tallest point of the robot above the floor, metres. Used when it tips over.</summary>
    public double HeightM { get; set; } = 0.5;
    /// <summary>
    /// Top of the solid block that stands for the frame and bumpers, metres above the floor. Game
    /// pieces rest on it; set it to the floor of the hopper when the robot carries pieces inside.
    /// </summary>
    public double DeckHeightM { get; set; } = 0.30;
    /// <summary>How far the robot settles into tread and carpet under its own weight, metres.</summary>
    public double ContactSagM { get; set; } = 0.002;
    /// <summary>Outer bumper length (x) and width (y), metres.</summary>
    public double[] BumperSizeM { get; set; } = [0.85, 0.85];
    /// <summary>Centre of the bumper outline in the robot frame, x and y, metres.</summary>
    public double[] BumperCenterM { get; set; } = [0, 0];
    /// <summary>How far the bumpers stand out from the frame, metres. Needed for cutouts; zero treats frame and bumpers as one block.</summary>
    public double BumperThicknessM { get; set; }
    /// <summary>Gaps in the bumpers, where something on the field can reach the frame.</summary>
    public List<BumperCutoutConfig> BumperCutouts { get; set; } = [];

    /// <summary>
    /// The frame and bumpers seen from above, as rectangles in the robot frame: the frame, and each
    /// run of bumper between cutouts. One rectangle when there are no cutouts.
    /// </summary>
    public List<Rect> Footprint()
    {
        double cx = BumperCenterM[0], cy = BumperCenterM[1], lx = BumperSizeM[0], ly = BumperSizeM[1], t = BumperThicknessM;
        if (t <= 0 || BumperCutouts.Count == 0 || lx <= 2 * t || ly <= 2 * t) return [new Rect(cx, cy, lx, ly)];
        var rects = new List<Rect> { new(cx, cy, lx - 2 * t, ly - 2 * t) };
        // The side bumpers run the full length and carry the corners; front and rear fit between them.
        foreach (string side in new[] { "front", "rear", "left", "right" })
        {
            bool across = side is "front" or "rear";
            double mid = across ? cy : cx, half = across ? ly / 2 - t : lx / 2;
            double from = mid - half;
            var gaps = BumperCutouts.Where(c => c.Side.Equals(side, StringComparison.OrdinalIgnoreCase))
                .Select(c => (From: c.AtM - c.WidthM / 2, To: c.AtM + c.WidthM / 2)).OrderBy(g => g.From).ToList();
            gaps.Add((mid + half, mid + half));
            foreach (var gap in gaps)
            {
                double to = System.Math.Min(gap.From, mid + half);
                if (to - from > 1e-6)
                {
                    double along = (from + to) / 2, off = side is "front" or "left" ? 1 : -1;
                    rects.Add(across
                        ? new Rect(cx + off * (lx / 2 - t / 2), along, t, to - from)
                        : new Rect(along, cy + off * (ly / 2 - t / 2), to - from, t));
                }
                from = System.Math.Max(from, gap.To);
            }
        }
        return rects;
    }
    /// <summary>Where the robot starts and resets to: field x, y in metres and heading in degrees.</summary>
    public double[] StartPose { get; set; } = [2.0, 4.0, 0];
    /// <summary>Which CAD axis is robot-forward: "+x", "-x", "+y" or "-y".</summary>
    public string Forward { get; set; } = "+x";
}

/// <summary>A rectangle in the robot frame: centre and size along x and y, metres.</summary>
public readonly record struct Rect(double X, double Y, double SizeX, double SizeY);

/// <summary>A gap in one side of the bumpers.</summary>
public sealed class BumperCutoutConfig
{
    /// <summary>"front", "rear", "left" or "right".</summary>
    public string Side { get; set; } = "rear";
    /// <summary>Centre of the gap along that side: robot y for front and rear, robot x for left and right. Metres.</summary>
    public double AtM { get; set; }
    public double WidthM { get; set; } = 0.15;
}

public sealed class DrivetrainConfig
{
    public string Type { get; set; } = "swerve";
    public double WheelRadiusM { get; set; } = 0.0508;
    public double WheelFriction { get; set; } = 1.2;
    public GyroConfig? Gyro { get; set; }
    public double DriveRatio { get; set; } = 6.12;
    public double SteerRatio { get; set; } = 21.43;
    public double CouplingRatio { get; set; }
    public string DriveMotor { get; set; } = "krakenX60";
    public string SteerMotor { get; set; } = "krakenX60";
    /// <summary>Fraction of drive motor torque that reaches the tread.</summary>
    public double DriveEfficiency { get; set; } = 0.92;
    /// <summary>How much driving force eats into sideways grip: 0 not at all, 1 a strict friction circle.</summary>
    public double FrictionCoupling { get; set; } = 0.5;
    /// <summary>Slip angle at which sideways force reaches the friction limit, degrees.</summary>
    public double TireSlipAngleDeg { get; set; } = 8;
    /// <summary>Grip of a tread that is sliding or spinning, as a fraction of its grip while rolling.</summary>
    public double KineticFraction { get; set; } = 0.8;
    public double? DriveStatorLimitA { get; set; }
    public double? SteerStatorLimitA { get; set; }
    public List<ModuleConfig> Modules { get; set; } = [];

    // ---- Tank (differential) drive: "type": "tank". Modules is left empty. ----

    /// <summary>Distance between the left and right wheel lines, metres.</summary>
    public double TrackWidthM { get; set; } = 0.56;
    /// <summary>Where the wheels of one side sit along the robot, front to back, metres from its centre. The other side is the same.</summary>
    public double[] WheelXM { get; set; } = [0.25, 0, -0.25];
    /// <summary>Which of those wheels are omni wheels, counting from 0 at the front.</summary>
    public List<int> OmniWheels { get; set; } = [];
    /// <summary>Sideways grip of an omni wheel as a fraction of a traction wheel's.</summary>
    public double OmniSideGrip { get; set; } = 0.05;
    public TankSideConfig Left { get; set; } = new();
    public TankSideConfig Right { get; set; } = new();

    [JsonIgnore] public bool IsTank => Type.Equals("tank", StringComparison.OrdinalIgnoreCase) || Type.Equals("differential", StringComparison.OrdinalIgnoreCase);

    /// <summary>Every wheel's position in the robot frame: the swerve modules, or a tank's left side front to back and then its right.</summary>
    public List<Vec2> WheelPositions() => IsTank
        ? WheelXM.Select(x => new Vec2(x, TrackWidthM / 2)).Concat(WheelXM.Select(x => new Vec2(x, -TrackWidthM / 2))).ToList()
        : Modules.Select(m => new Vec2(m.PositionM[0], m.PositionM[1])).ToList();
}

/// <summary>One side of a tank drive: its motors turn all of its wheels together.</summary>
public sealed class TankSideConfig
{
    /// <summary>CAN IDs of the side's motors, leader first.</summary>
    public List<int> Motors { get; set; } = [];
    /// <summary>Motors that turn opposite to the leader.</summary>
    public List<int> Opposed { get; set; } = [];
    /// <summary>
    /// True when a positive voltage on the leader drives this side backwards. Leave false when the
    /// robot code sets the motor's invert, which the bridge already follows; set it when the code
    /// negates the output itself.
    /// </summary>
    public bool Invert { get; set; }
}

public sealed class GyroConfig
{
    /// <summary>"pigeon2", "navx" or "adxrs450".</summary>
    public string Type { get; set; } = "pigeon2";
    /// <summary>CAN ID of a Pigeon 2. For a navX, which one when there are several (0 for the first); for an ADXRS450, the SPI port number.</summary>
    public int Can { get; set; }

    [JsonIgnore] public string Key => $"{Type.ToLowerInvariant()}/{Can}";
}

public sealed class ModuleConfig
{
    public string Name { get; set; } = "";
    /// <summary>Module position in the robot frame (x forward, y left), metres.</summary>
    public double[] PositionM { get; set; } = [0, 0];
    public int Drive { get; set; }
    public int Steer { get; set; }
    public int Encoder { get; set; }
}

/// <summary>A motor-driven CAD joint.</summary>
public sealed class MechanismConfig
{
    public string Name { get; set; } = "";
    /// <summary>URDF joint name.</summary>
    public string Joint { get; set; } = "";
    public string Motor { get; set; } = "krakenX60";
    /// <summary>CAN IDs of every motor on the joint, leader first.</summary>
    public List<int> Motors { get; set; } = [];
    /// <summary>Motors that turn opposite to the leader (followers set to oppose it).</summary>
    public List<int> Opposed { get; set; } = [];
    /// <summary>Rotor turns per joint turn (revolute) or per drum turn (prismatic).</summary>
    public double Ratio { get; set; } = 1;
    /// <summary>Drum or pulley radius for a prismatic joint, metres.</summary>
    public double? DrumRadiusM { get; set; }
    /// <summary>Mass that moves with the joint. Null uses the importer's estimate.</summary>
    public double? MovingMassKg { get; set; }
    /// <summary>Which end of the CAD range is rotor position zero: "upper" or "lower".</summary>
    public string RotorZeroAt { get; set; } = "lower";
    /// <summary>True when positive rotor rotation moves the joint toward its lower limit.</summary>
    public bool Invert { get; set; }
    public double? StatorLimitA { get; set; }
    /// <summary>Coulomb friction at the joint, N·m or N.</summary>
    public double Friction { get; set; }
}

/// <summary>Motors with no CAD joint: rollers, indexers, flywheels.</summary>
public sealed class RollerConfig
{
    public string Name { get; set; } = "";
    public string Motor { get; set; } = "krakenX60";
    public List<int> Motors { get; set; } = [];
    /// <summary>Motors that turn opposite to the leader (followers set to oppose it).</summary>
    public List<int> Opposed { get; set; } = [];
    /// <summary>Rotor turns per roller turn.</summary>
    public double Ratio { get; set; } = 1;
    public double InertiaKgM2 { get; set; } = 0.0005;
    public double? StatorLimitA { get; set; }
}

public sealed class IntakeConfig
{
    public string Frame { get; set; } = "";
    /// <summary>Centre of the pickup zone in the robot frame (x forward, y left, z up), metres.</summary>
    public double[] CenterM { get; set; } = [0.5, 0, 0.12];
    /// <summary>Size of the pickup zone along robot x, y and z, metres. A piece whose centre is inside is taken.</summary>
    public double[] SizeM { get; set; } = [0.26, 0.6, 0.3];
    public string Roller { get; set; } = "";
    /// <summary>Roller speed, rotations per second, above which the intake collects. Negative if it collects running backwards.</summary>
    public double MinRollerRps { get; set; } = 5;
    public IntakeRequirement? Requires { get; set; }
    /// <summary>Where the intake lets go of a piece inside the robot: x and z in the robot frame. The piece keeps its own y.</summary>
    public double[] DeliverM { get; set; } = [0.3, 0.3];
    /// <summary>Velocity the piece has, relative to the robot, as it is let go, metres per second.</summary>
    public double[] DeliverVelocityM { get; set; } = [-1.5, 0, 0];
    /// <summary>Time a piece spends in the intake between the floor and the hopper, seconds.</summary>
    public double TransitSeconds { get; set; } = 0.15;
}

/// <summary>
/// A solid part of the robot: a hopper wall or floor that game pieces rest on and bounce off, an
/// arm or hook that meets the field. A box in the robot frame, placed where the part is with every
/// joint at zero. Given a body, it moves with that body.
/// </summary>
public sealed class ColliderConfig
{
    public string Name { get; set; } = "";
    /// <summary>Body it is fixed to: a mechanism or a passive part. Empty for the chassis.</summary>
    public string Body { get; set; } = "";
    public double[] CenterM { get; set; } = [0, 0, 0];
    public double[] SizeM { get; set; } = [0.1, 0.1, 0.1];
    /// <summary>Roll, upward pitch and yaw of the box, degrees.</summary>
    public double[] RpyDeg { get; set; } = [0, 0, 0];

    /// <summary>The box's centre and orientation in the robot frame with every joint at zero.</summary>
    public Pose PoseAtZero()
    {
        var rpy = RpyDeg.Length == 3 ? new Vec3(RpyDeg[0], -RpyDeg[1], RpyDeg[2]) * (System.Math.PI / 180) : Vec3.Zero;
        return Pose.FromXyzRpy(new Vec3(CenterM[0], CenterM[1], CenterM[2]), rpy);
    }
}

/// <summary>How the importer works out what is solid from the CAD.</summary>
public sealed class CollisionConfig
{
    /// <summary>Generate the robot's solid outline from the CAD on import. Off, only the bumper block and hand-written colliders are solid.</summary>
    public bool FromCad { get; set; } = true;
    /// <summary>Geometry below this height is left out, metres: the wheels meet the floor, not the outline.</summary>
    public double FloorM { get; set; } = 0.05;
    /// <summary>
    /// Leave the hopper (above the deck) and the intake zones empty. Game pieces in those spaces
    /// are handled by the zones and hand-written colliders, which real geometry would get in the way of.
    /// </summary>
    public bool KeepPieceSpacesOpen { get; set; } = true;
    /// <summary>
    /// Diameter of the game piece, metres. Given this, the inside of the hopper is generated too:
    /// whatever a piece of this size cannot get into is solid. Left out, the hopper's inside is
    /// only what the colliders list says.
    /// </summary>
    public double? PieceDiameterM { get; set; }
    /// <summary>How much of its radius a piece gives when squeezed, 0 to 1. Lets it into gaps a little narrower than itself.</summary>
    public double PieceSqueeze { get; set; } = 0.1;
    /// <summary>Thickness of the slices the CAD is cut into, metres.</summary>
    public double SliceM { get; set; } = 0.02;
    /// <summary>Grid spacing within a slice, metres. Left out, 1.5 to 4 mm depending on the size of the part.</summary>
    public double? CellM { get; set; }
}

/// <summary>
/// A moving part with no motor of its own, positioned by a mechanism: a hook that a rest plate
/// holds folded until the carriage lifts it clear, a flap pushed open by an arm.
/// </summary>
public sealed class PassiveConfig
{
    /// <summary>Body name, as given under import.passiveJoints.</summary>
    public string Name { get; set; } = "";
    /// <summary>
    /// "lower" or "upper": the end of its range it goes to when nothing is in its way (a spring, or
    /// its weight). With this the importer works out the motion from the CAD, by finding at each
    /// position of the mechanism how far the part can get before something stops it.
    /// </summary>
    public string RestsToward { get; set; } = "";
    /// <summary>Another passive part it is tied to and moves as one with, such as the hook on the other end of a shaft.</summary>
    public string MovesWith { get; set; } = "";
    /// <summary>The mechanism that positions it. Left out with <see cref="Points"/>, the importer finds both.</summary>
    public string Follows { get; set; } = "";
    /// <summary>
    /// Pairs of [mechanism position, this joint's position], in each joint's own units (radians or
    /// metres). In between it moves in proportion; beyond the ends it stays at the nearest.
    /// </summary>
    public double[][] Points { get; set; } = [];

    public double PositionAt(double mechanismPosition)
    {
        var points = Points.Where(p => p.Length >= 2).OrderBy(p => p[0]).ToList();
        if (points.Count == 0) return 0;
        if (mechanismPosition <= points[0][0]) return points[0][1];
        for (int i = 1; i < points.Count; i++)
            if (mechanismPosition <= points[i][0])
            {
                double span = points[i][0] - points[i - 1][0];
                double f = span > 1e-12 ? (mechanismPosition - points[i - 1][0]) / span : 1;
                return points[i - 1][1] + f * (points[i][1] - points[i - 1][1]);
            }
        return points[^1][1];
    }
}

/// <summary>
/// A powered surface inside the robot: floor rollers, a belt, centring wheels. A piece whose centre
/// is in the zone is driven toward the surface's speed with as much force as its grip allows.
/// </summary>
public sealed class ConveyorConfig
{
    public string Name { get; set; } = "";
    public double[] CenterM { get; set; } = [0, 0, 0.2];
    public double[] SizeM { get; set; } = [0.3, 0.3, 0.15];
    public string Roller { get; set; } = "";
    /// <summary>Which way a piece is carried when the roller turns forwards, robot frame.</summary>
    public double[] DirectionM { get; set; } = [-1, 0, 0];
    /// <summary>
    /// A point the pieces are carried toward, robot frame, in place of one fixed direction: rollers
    /// and centring wheels that between them bring everything to a feeder's mouth.
    /// </summary>
    public double[]? TowardM { get; set; }
    /// <summary>Surface travel per roller rotation, metres: circumference of the roller or pulley.</summary>
    public double MetersPerRev { get; set; } = 0.03;
    /// <summary>Most force it can put on a piece, as a fraction of the piece's weight.</summary>
    public double Grip { get; set; } = 0.8;
    /// <summary>
    /// How hard it lifts a piece that is held up against something, as a multiple of its grip. Rollers
    /// stand proud of the floor between them and carry a piece up and over; in the collision shapes they
    /// are fixed ridges, which a piece pushed only sideways would stop against.
    /// </summary>
    public double Lift { get; set; } = 3;
}

/// <summary>
/// A sensor that sees a game piece in front of it: a beam break on a digital input, or a CANrange.
/// It is blocked while any piece overlaps its zone, a box in the robot frame.
/// </summary>
public sealed class SensorConfig
{
    public string Name { get; set; } = "";
    /// <summary>"canrange" or "dio".</summary>
    public string Type { get; set; } = "dio";
    /// <summary>CAN ID of a CANrange, or the roboRIO channel of a digital input.</summary>
    public int Id { get; set; }
    /// <summary>Where it looks, robot frame (x forward, y left, z up), metres: centre and size of the box.</summary>
    public double[] CenterM { get; set; } = [0, 0, 0.3];
    public double[] SizeM { get; set; } = [0.05, 0.05, 0.05];
    /// <summary>Digital input: what the robot code reads while nothing is in the way. Most beam breaks read true until broken.</summary>
    public bool ClearReads { get; set; } = true;
    /// <summary>CANrange: the distance it reports with a piece in front of it and with nothing there, metres.</summary>
    public double BlockedDistanceM { get; set; } = 0.05;
    public double ClearDistanceM { get; set; } = 1.0;

    [JsonIgnore] public bool IsRange => Type.Equals("canrange", StringComparison.OrdinalIgnoreCase);
    [JsonIgnore] public string Key => IsRange ? DeviceLayout.CanRange(Id) : DeviceLayout.Dio(Id);
}

/// <summary>The intake only collects while a mechanism is past a position.</summary>
public sealed class IntakeRequirement
{
    public string Mechanism { get; set; } = "";
    public double? Below { get; set; }
    public double? Above { get; set; }
}

public sealed class HopperConfig
{
    public int Capacity { get; set; } = 1;
    /// <summary>Pieces in the robot at the start and after a reset.</summary>
    public int Preload { get; set; }
    /// <summary>The space inside the robot, robot frame: a piece whose centre is in this box counts as held.</summary>
    public double[] CenterM { get; set; } = [0, 0, 0.4];
    public double[] SizeM { get; set; } = [0.7, 0.7, 0.5];
    /// <summary>Where the preload is stacked, robot frame. Left out, the whole hopper.</summary>
    public double[]? LoadCenterM { get; set; }
    public double[]? LoadSizeM { get; set; }

    /// <summary>Every spot the preload could go: the whole grid in the load box, from the floor up. Some may be inside the robot's walls; the caller checks.</summary>
    public IEnumerable<Vec3> LoadCandidates(double pieceDiameterM)
    {
        double[] c = LoadCenterM ?? CenterM, s = LoadSizeM ?? SizeM;
        double pitch = pieceDiameterM + 0.004;
        // The hopper's box is where centres can be, so a piece may sit right at its edge.
        double inset = LoadCenterM == null ? 0 : pitch / 2;
        int nx = System.Math.Max(1, (int)((s[0] - 2 * inset) / pitch) + 1), ny = System.Math.Max(1, (int)((s[1] - 2 * inset) / pitch) + 1), nz = System.Math.Max(1, (int)((s[2] - 2 * inset) / pitch) + 1);
        for (int k = 0; k < nz; k++)
            for (int i = 0; i < nx; i++)
                for (int j = 0; j < ny; j++)
                    yield return new Vec3(c[0] + (i - (nx - 1) / 2.0) * pitch, c[1] + (j - (ny - 1) / 2.0) * pitch, c[2] - s[2] / 2 + inset + k * pitch);
    }

    /// <summary>Spots for the preload: a grid in the load box, filled from the floor up.</summary>
    public IEnumerable<Vec3> LoadPositions(double pieceDiameterM)
    {
        double[] c = LoadCenterM ?? CenterM, s = LoadSizeM ?? SizeM;
        double pitch = pieceDiameterM + 0.004;
        int nx = (int)(s[0] / pitch), ny = (int)(s[1] / pitch), nz = (int)(s[2] / pitch), made = 0;
        for (int k = 0; k < nz; k++)
            for (int i = 0; i < nx; i++)
                for (int j = 0; j < ny; j++)
                {
                    if (made++ >= System.Math.Min(Preload, Capacity)) yield break;
                    yield return new Vec3(c[0] + (i - (nx - 1) / 2.0) * pitch, c[1] + (j - (ny - 1) / 2.0) * pitch, c[2] - s[2] / 2 + pitch / 2 + k * pitch);
                }
    }
}

public sealed class ShooterConfig
{
    public string ExitFrame { get; set; } = "";
    public string Flywheel { get; set; } = "";
    public string Feeder { get; set; } = "";
    public double WheelRadiusM { get; set; } = 0.05;
    /// <summary>Piece speed as a fraction of flywheel surface speed. A single wheel against a fixed hood gives about half.</summary>
    public double Efficiency { get; set; } = 0.5;
    /// <summary>
    /// Backspin on a piece as it leaves: the speed of its surface as a fraction of the speed it
    /// flies at. One wheel against a fixed hood rolls the piece along the hood, which gives about 1.
    /// Wheels on both sides at equal speed give 0. Negative for topspin.
    /// </summary>
    public double SpinRatio { get; set; }
    /// <summary>Where a piece leaves the shooter, robot frame (x forward, y left, z up), metres.</summary>
    public double[] ExitM { get; set; } = [0, 0, 0.5];
    /// <summary>Launch angle above horizontal, and direction about vertical from robot-forward, degrees. With a hood, the angle when the hood's joint is at zero.</summary>
    public double LaunchAngleDeg { get; set; } = 60;
    /// <summary>A mechanism that changes the launch angle as it moves: an adjustable hood. Empty for a fixed shot.</summary>
    public string Hood { get; set; } = "";
    /// <summary>Change in launch angle per unit of the hood's joint position, degrees per radian (or per metre). Negative when moving the joint up its range flattens the shot.</summary>
    public double HoodDegPerUnit { get; set; }
    /// <summary>The hood's axis, x and z in the robot frame, for a shooter aimed along x. Given it, the exit point swings about the axis with the hood; left out, the exit stays put.</summary>
    public double[]? HoodPivotM { get; set; }
    /// <summary>Direction of the shot about vertical, degrees counter-clockwise from robot-forward seen from above. With a turret, the direction when the turret's joint is at zero.</summary>
    public double YawDeg { get; set; }
    /// <summary>A mechanism that turns the whole shooter about a vertical axis: a turret. Empty for a shooter fixed to the chassis.</summary>
    public string Turret { get; set; } = "";
    /// <summary>Change in shot direction per unit of the turret's joint position, degrees per radian: 57.2958 when the joint's axis points up, negative when it points down.</summary>
    public double TurretDegPerUnit { get; set; } = 180 / System.Math.PI;
    /// <summary>The turret's axis, x and y in the robot frame. The exit point swings about it with the turret.</summary>
    public double[] TurretPivotM { get; set; } = [0, 0];
    /// <summary>Feeder speed, rotations per second, above which pieces are fed to the flywheel, and the most it can take per second.</summary>
    public double MinFeederRps { get; set; } = 5;
    public double FeedPerSecond { get; set; } = 8;
    /// <summary>The feeder's mouth, robot frame: a piece whose centre is in this box is taken while the feeder turns.</summary>
    public double[] FeedCenterM { get; set; } = [0, 0, 0.25];
    public double[] FeedSizeM { get; set; } = [0.16, 0.16, 0.2];
    /// <summary>How many pieces can be between the mouth and the exit at once. One for a lane a single piece wide.</summary>
    public int AtOnce { get; set; } = 1;
    /// <summary>
    /// Width across the exit, metres, over which a piece can leave. Zero for a lane that centres
    /// every piece; for an open shooter with no dividers a piece leaves as far off centre as it
    /// entered the mouth, up to half this.
    /// </summary>
    public double ExitWidthM { get; set; }
    /// <summary>Time from the feeder's mouth to the exit, seconds.</summary>
    public double TransitSeconds { get; set; } = 0.12;
    /// <summary>Random spread of each shot: direction in degrees and speed as a fraction, one standard deviation.</summary>
    public double SpreadDeg { get; set; } = 0.8;
    public double SpeedSpread { get; set; } = 0.01;
    /// <summary>Energy each shot takes from the flywheel, as a multiple of the piece's kinetic energy (the rest is spin and squash).</summary>
    public double ShotEnergyFactor { get; set; } = 2.0;
}

public sealed class VisionConfig
{
    /// <summary>Publish emulated botpose topics. Off leaves the robot on odometry alone.</summary>
    public bool PoseEstimate { get; set; } = true;
    /// <summary>Publish emulated tv, tx, ty, ta and tid.</summary>
    public bool Targeting { get; set; } = true;
}

public sealed class CameraConfig
{
    /// <summary>"limelight", emulated by the simulator, or "photon", simulated in the robot program by PhotonVision's own camera simulation.</summary>
    public string Type { get; set; } = "limelight";
    public string Name { get; set; } = "limelight";
    /// <summary>PhotonVision only: picture size in pixels, diagonal field of view in degrees, frame rate and average latency in milliseconds.</summary>
    public int[] ResolutionPx { get; set; } = [1280, 800];
    public double DiagonalFovDeg { get; set; } = 80;
    public double Fps { get; set; } = 30;
    public double LatencyMs { get; set; } = 30;

    [JsonIgnore] public bool IsPhoton => Type.StartsWith("photon", StringComparison.OrdinalIgnoreCase);
    /// <summary>The camera as the bridge is told about it.</summary>
    public string PhotonEntry() => string.Join(";", new object[] { Name, PoseM[0], PoseM[1], PoseM[2],
        RpyDeg.Length > 0 ? RpyDeg[0] : 0, RpyDeg.Length > 1 ? RpyDeg[1] : 0, RpyDeg.Length > 2 ? RpyDeg[2] : 0,
        ResolutionPx[0], ResolutionPx[1], DiagonalFovDeg, Fps, LatencyMs }.Select(v => System.Convert.ToString(v, System.Globalization.CultureInfo.InvariantCulture)));
    /// <summary>CAD frame to mount at. Overrides PoseM and RpyDeg when set.</summary>
    public string? Frame { get; set; }
    /// <summary>Lens position in the robot frame (x forward, y left, z up), metres.</summary>
    public double[] PoseM { get; set; } = [0, 0, 0];
    /// <summary>Roll, upward pitch, and yaw counter-clockwise from robot-forward, degrees.</summary>
    public double[] RpyDeg { get; set; } = [0, 0, 0];
    /// <summary>
    /// A mechanism the camera rides on: a turret, an arm. PoseM and RpyDeg are then where it is with
    /// that mechanism as the CAD draws it, and it moves from there. Empty for a camera on the chassis.
    /// Limelights only: a PhotonVision camera is simulated in the robot program, which moves it itself.
    /// </summary>
    public string Mount { get; set; } = "";
    public bool? PoseEstimate { get; set; }
    public bool? Targeting { get; set; }
}

/// <summary>Choices made on the import screen, kept so a re-import of new CAD repeats them.</summary>
public sealed class ImportConfig
{
    /// <summary>Movable joints with no motor (hooks, flaps): URDF joint name to body name.</summary>
    public Dictionary<string, string> PassiveJoints { get; set; } = [];
    /// <summary>Joints that could have been mechanisms and were deliberately left fixed, so a re-import does not ask again.</summary>
    public List<string> FixedJoints { get; set; } = [];
    public List<ReassignConfig> Reassign { get; set; } = [];
    /// <summary>Regular expressions on URDF link names and mesh file names. Matching parts are left out of the robot entirely.</summary>
    public List<string> ExcludeLinks { get; set; } = [];
    public List<MaterialRuleConfig> Materials { get; set; } = [];
    /// <summary>Material for parts no rule matches. Null leaves such parts at their CAD mass.</summary>
    public string? DefaultMaterial { get; set; } = "aluminum";
}

public sealed class ReassignConfig
{
    public string Link { get; set; } = "";
    public string Body { get; set; } = "";
}

public sealed class MaterialRuleConfig
{
    /// <summary>Regular expression matched against the URDF link name. First matching rule wins.</summary>
    public string Pattern { get; set; } = "";
    /// <summary>"aluminum", "steel", "polycarbonate", "rubber", "wood", "foam" or "pla".</summary>
    public string Material { get; set; } = "aluminum";
    /// <summary>Infill fraction for printed parts, 0 to 1.</summary>
    public double? Infill { get; set; }
}
