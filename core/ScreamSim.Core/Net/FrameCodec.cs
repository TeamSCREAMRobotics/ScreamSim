namespace ScreamSim.Core.Net;

public enum DeviceKind { TalonFx, CanCoder, Pigeon2, CanRange, Dio, SparkMax, SparkFlex, Navx, Adxrs450 }

/// <summary>
/// The ordered device list both sides agree on. A frame is a header followed by each device's
/// slots in this order. The Java bridge implements the same layout; change both together.
/// </summary>
public sealed class DeviceLayout
{
    public const int ProtocolVersion = 1;
    public const int HeaderSize = 4;

    public IReadOnlyList<string> Keys { get; }
    public int OutSize { get; }
    public int InSize { get; }

    private readonly DeviceKind[] _kinds;
    private readonly int[] _outOffset, _inOffset;
    private readonly Dictionary<string, int> _index = new(StringComparer.Ordinal);

    /// <param name="keys">Entries such as "talonfx/1", "cancoder/8", "pigeon2/21".</param>
    public DeviceLayout(IEnumerable<string> keys)
    {
        Keys = keys.ToList();
        _kinds = new DeviceKind[Keys.Count];
        _outOffset = new int[Keys.Count];
        _inOffset = new int[Keys.Count];
        int o = HeaderSize, n = HeaderSize;
        for (int i = 0; i < Keys.Count; i++)
        {
            string key = Keys[i];
            if (!_index.TryAdd(key, i)) throw new ArgumentException($"Duplicate device '{key}' in layout.");
            _kinds[i] = KindOf(key);
            _outOffset[i] = o;
            _inOffset[i] = n;
            o += OutSlots(_kinds[i]);
            n += InSlots(_kinds[i]);
        }
        OutSize = o;
        InSize = n;
    }

    public static string TalonFx(int can) => $"talonfx/{can}";
    public static string CanCoder(int can) => $"cancoder/{can}";
    public static string Pigeon2(int can) => $"pigeon2/{can}";
    public static string CanRange(int can) => $"canrange/{can}";
    /// <summary>A roboRIO digital input, by channel.</summary>
    public static string Dio(int channel) => $"dio/{channel}";

    public bool Contains(string key) => _index.ContainsKey(key);
    public DeviceKind Kind(string key) => _kinds[Index(key)];
    /// <summary>Offset of the device's first slot in an out frame (robot to sim).</summary>
    public int OutOffset(string key) => _outOffset[Index(key)];
    /// <summary>Offset of the device's first slot in an in frame (sim to robot).</summary>
    public int InOffset(string key) => _inOffset[Index(key)];

    /// <summary>Out slots: a motor controller (Talon FX, SPARK MAX, SPARK Flex) = motor voltage, current. Others send nothing.</summary>
    public static int OutSlots(DeviceKind k) => IsMotor(k) ? 2 : 0;

    /// <summary>True for a motor controller: it sends its voltage and current, and is sent its rotor position and speed.</summary>
    public static bool IsMotor(DeviceKind k) => k is DeviceKind.TalonFx or DeviceKind.SparkMax or DeviceKind.SparkFlex;

    /// <summary>
    /// In slots: Talon = rotor position (rot), rotor velocity (rot/s). CANcoder = absolute position (rot),
    /// velocity (rot/s). Pigeon = yaw, pitch, roll (rad), then angular rates x, y, z (rad/s).
    /// CANrange = distance (m). Digital input = 1 for high, 0 for low.
    /// </summary>
    public static int InSlots(DeviceKind k) => k switch { DeviceKind.Pigeon2 or DeviceKind.Navx or DeviceKind.Adxrs450 => 6, DeviceKind.CanRange or DeviceKind.Dio => 1, _ => 2 };

    /// <summary>FNV-1a hash of the key list, so each side can check it has the same layout.</summary>
    public string Hash()
    {
        ulong h = 14695981039346656037UL;
        foreach (string key in Keys)
        {
            foreach (char ch in key) { h ^= ch; h *= 1099511628211UL; }
            h ^= '\n'; h *= 1099511628211UL;
        }
        return h.ToString("x16");
    }

    private int Index(string key) =>
        _index.TryGetValue(key, out int i) ? i : throw new KeyNotFoundException($"Device '{key}' is not in the layout.");

    private static DeviceKind KindOf(string key) => key[..System.Math.Max(0, key.IndexOf('/'))] switch
    {
        "talonfx" => DeviceKind.TalonFx,
        "cancoder" => DeviceKind.CanCoder,
        "pigeon2" => DeviceKind.Pigeon2,
        "canrange" => DeviceKind.CanRange,
        "dio" => DeviceKind.Dio,
        "sparkmax" => DeviceKind.SparkMax,
        "sparkflex" => DeviceKind.SparkFlex,
        "navx" => DeviceKind.Navx,
        "adxrs450" => DeviceKind.Adxrs450,
        _ => throw new ArgumentException($"Unknown device type in '{key}'."),
    };
}

/// <summary>Robot to sim. Header: seq, robot time (s), last in-seq seen, enabled (0 or 1).</summary>
public sealed class OutFrame
{
    public double[] Data { get; }
    private readonly DeviceLayout _layout;

    public OutFrame(DeviceLayout layout) : this(layout, new double[layout.OutSize]) { }

    public OutFrame(DeviceLayout layout, double[] data)
    {
        if (data.Length != layout.OutSize)
            throw new ArgumentException($"Out frame has {data.Length} values; layout expects {layout.OutSize}.");
        _layout = layout;
        Data = data;
    }

    public long Seq { get => (long)Data[0]; set => Data[0] = value; }
    public double RobotTime { get => Data[1]; set => Data[1] = value; }
    public long LastInSeq { get => (long)Data[2]; set => Data[2] = value; }
    public bool Enabled { get => Data[3] != 0; set => Data[3] = value ? 1 : 0; }

    public double MotorVolts(string talon) => Data[_layout.OutOffset(talon)];
    public double TorqueCurrent(string talon) => Data[_layout.OutOffset(talon) + 1];
    public void SetTalon(string talon, double motorVolts, double torqueCurrent)
    {
        int o = _layout.OutOffset(talon);
        Data[o] = motorVolts;
        Data[o + 1] = torqueCurrent;
    }
}

/// <summary>Sim to robot. Header: seq, sim time (s), last out-seq seen, battery voltage.</summary>
public sealed class InFrame
{
    public double[] Data { get; }
    private readonly DeviceLayout _layout;

    public InFrame(DeviceLayout layout) : this(layout, new double[layout.InSize]) { }

    public InFrame(DeviceLayout layout, double[] data)
    {
        if (data.Length != layout.InSize)
            throw new ArgumentException($"In frame has {data.Length} values; layout expects {layout.InSize}.");
        _layout = layout;
        Data = data;
    }

    public long Seq { get => (long)Data[0]; set => Data[0] = value; }
    public double SimTime { get => Data[1]; set => Data[1] = value; }
    public long LastOutSeq { get => (long)Data[2]; set => Data[2] = value; }
    public double BatteryVolts { get => Data[3]; set => Data[3] = value; }

    /// <summary>Rotor position (rotations) and velocity (rot/s) for a Talon, or absolute position and velocity for a CANcoder.</summary>
    public void SetRotary(string device, double position, double velocity)
    {
        int o = _layout.InOffset(device);
        Data[o] = position;
        Data[o + 1] = velocity;
    }

    /// <summary>A one-number device: distance in metres for a CANrange, 1 or 0 for a digital input.</summary>
    public void SetValue(string device, double value) => Data[_layout.InOffset(device)] = value;
    public double Value(string device) => Data[_layout.InOffset(device)];

    public (double Position, double Velocity) Rotary(string device)
    {
        int o = _layout.InOffset(device);
        return (Data[o], Data[o + 1]);
    }

    public void SetPigeon(string pigeon, double yaw, double pitch, double roll, double rateX, double rateY, double rateZ)
    {
        int o = _layout.InOffset(pigeon);
        Data[o] = yaw; Data[o + 1] = pitch; Data[o + 2] = roll;
        Data[o + 3] = rateX; Data[o + 4] = rateY; Data[o + 5] = rateZ;
    }

    public ReadOnlySpan<double> Pigeon(string pigeon) => Data.AsSpan(_layout.InOffset(pigeon), 6);
}
