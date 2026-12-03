using ScreamSim.Core.Geometry;
using ScreamSim.Core.Net;

namespace ScreamSim.Core.Sim;

/// <summary>What the simulator asks the bridge to do with the driver station.</summary>
public sealed class DriverStationCommand
{
    /// <summary>When false the WPILib sim GUI (or a real Driver Station) stays in charge.</summary>
    public bool Manage { get; set; }
    public bool Enabled { get; set; }
    /// <summary>0 teleop, 1 autonomous, 2 test.</summary>
    public int Mode { get; set; }
    public bool RedAlliance { get; set; }
    public double MatchTime { get; set; } = -1;
    /// <summary>
    /// Change this to make the bridge set the robot's odometry to the true pose (when robot code
    /// passed a pose seeder). Starts at a value unlikely to match a previous simulator run, so a
    /// freshly started simulator always seeds.
    /// </summary>
    public int PoseSeed { get; set; } = (int)(Environment.TickCount64 & 0xFFFFF);
}

/// <summary>
/// The simulator's end of the wire: publishes the device list, sensor frames, true pose and driver
/// station commands, and hands back the newest frame of motor voltages from the robot.
/// </summary>
public sealed class SimLink : IDisposable
{
    public const string Root = "/ScreamSim/";

    private readonly Nt4Client _nt;
    private readonly DeviceLayout _layout;
    private readonly int _devices, _canBus, _in, _pose, _control, _status;
    private readonly int[] _joysticks = new int[2];
    private readonly InFrame _inFrame;
    private long _lastOutSerial = -1;
    private long _lastOutLocalTicks;
    private OutFrame? _lastOut;
    private int _foreignFrames;
    private int _backoff;
    private long _prevAck = long.MinValue;

    public Nt4Client Nt => _nt;
    public InFrame InFrame => _inFrame;
    public DriverStationCommand DriverStation { get; } = new();

    /// <summary>True once the robot's bridge has bound the same device list we publish.</summary>
    public bool LayoutMatches { get; private set; }
    /// <summary>Sim steps between sending a frame and the robot acknowledging it, from the echoed sequence numbers.</summary>
    public long EchoLagFrames { get; private set; }
    public long OutFramesReceived { get; private set; }
    /// <summary>
    /// True when the robot keeps acknowledging sensor frames this simulator never sent: a second
    /// simulator is connected to the same robot code. This one then stops sending until it clears.
    /// </summary>
    public bool OtherSimulator { get; private set; }
    /// <summary>The bridge's status line, for display.</summary>
    public string BridgeStatus => _nt.Get(Root + "status")?.AsString() ?? "";
    /// <summary>True when the bridge reports something else is also acting as driver station.</summary>
    public bool DriverStationConflict => BridgeStatus.Contains("DS-CONFLICT", StringComparison.Ordinal);

    /// <summary>
    /// True when another simulator window on this computer already had this robot when this one
    /// started. This one then sends nothing, and takes over when the other closes.
    /// </summary>
    public bool Duplicate { get; private set; }
    private readonly Mutex? _only;

    /// <param name="exclusive">Allow only one simulator per robot address on this computer: a second one waits its turn.</param>
    public SimLink(DeviceLayout layout, string canBus, string host = "127.0.0.1", int port = 5810, bool exclusive = false)
    {
        if (exclusive)
        {
            _only = new Mutex(false, $"ScreamSim-{host}-{port}");
            Duplicate = !TakeTurn();
        }
        _layout = layout;
        _inFrame = new InFrame(layout);
        _nt = new Nt4Client("ScreamSim", host, port);
        _devices = _nt.Publish(Root + "devices", "string[]");
        _canBus = _nt.Publish(Root + "canBus", "string");
        _in = _nt.Publish(Root + "in", "double[]");
        _pose = _nt.Publish(Root + "truePose", "double[]");
        _control = _nt.Publish(Root + "control", "double[]");
        _status = _nt.Publish(Root + "simStatus", "string");
        for (int i = 0; i < _joysticks.Length; i++) _joysticks[i] = _nt.Publish($"{Root}joystick/{i}", "double[]");
        _nt.Subscribe([Root + "out", Root + "layout", Root + "status", Root + "statorLimits"], periodic: 0.005);

        _nt.Set(_devices, layout.Keys.ToArray());
        _nt.Set(_canBus, canBus);
        _nt.Set(_status, $"sim v{DeviceLayout.ProtocolVersion} layout {layout.Hash()}");
        _nt.Start();
    }

    private bool TakeTurn()
    {
        try { return _only!.WaitOne(0); }
        catch (AbandonedMutexException) { return true; }   // the other one was killed: it is ours now
    }

    /// <summary>
    /// Tell the bridge which PhotonVision cameras to simulate and where the AprilTags are. The bridge
    /// runs PhotonVision's own simulation on the true pose, so robot code reads its cameras as usual.
    /// </summary>
    /// <param name="tags">Field length, field width, then for each tag: id, x, y, z and the direction its face points.</param>
    public void SetPhotonCameras(string[] cameras, double[] tags)
    {
        _nt.Set(_nt.Publish(Root + "tags", "double[]"), tags);
        _nt.Set(_nt.Publish(Root + "photonCameras", "string[]"), cameras);
    }

    private long _limitsSerial = -1;

    /// <summary>
    /// Stator current limits the bridge read from the motor controllers, by CAN ID, when they have
    /// changed since the last call; otherwise null.
    /// </summary>
    public Dictionary<int, double>? NewStatorLimits()
    {
        var v = _nt.Get(Root + "statorLimits");
        if (v == null || v.Serial == _limitsSerial || !LayoutMatches) return null;
        _limitsSerial = v.Serial;
        double[] data = v.AsDoubleArray();
        var talons = _layout.Keys.Where(k => DeviceLayout.IsMotor(_layout.Kind(k))).ToList();
        if (data.Length != talons.Count) return null;
        var result = new Dictionary<int, double>();
        for (int i = 0; i < talons.Count; i++) result[int.Parse(talons[i][(talons[i].IndexOf('/') + 1)..])] = data[i];
        return result;
    }

    /// <summary>Subscribe to extra robot topics, for display or tests.</summary>
    public void Watch(params string[] topics) => _nt.Subscribe(topics, periodic: 0.02);

    /// <summary>
    /// The newest motor-voltage frame, or null when the robot is not connected, has a different
    /// device list, or has gone quiet for longer than the timeout.
    /// </summary>
    public OutFrame? LatestOut(double timeoutSeconds = 0.25)
    {
        if (Duplicate && TakeTurn()) Duplicate = false;
        if (Duplicate) { _lastOut = null; return null; }
        if (!_nt.Connected) { _lastOut = null; return null; }

        if (_nt.Get(Root + "layout") is { } layout)
            LayoutMatches = layout.AsStringArray().SequenceEqual(_layout.Keys);

        var v = _nt.Get(Root + "out");
        if (v != null && v.Serial != _lastOutSerial)
        {
            _lastOutSerial = v.Serial;
            _lastOutLocalTicks = Environment.TickCount64;
            double[] data = v.AsDoubleArray();
            if (data.Length == _layout.OutSize)
            {
                _lastOut = new OutFrame(_layout, data);
                OutFramesReceived++;
                EchoLagFrames = _inFrame.Seq - _lastOut.LastInSeq;

                // An acknowledgement ahead of what we have sent, or far behind it, is not ours. It only
                // means another simulator is live if it keeps changing: a robot that was talking to an
                // earlier simulator run repeats that run's last number until it has heard from us.
                bool moving = _lastOut.LastInSeq != _prevAck;
                _prevAck = _lastOut.LastInSeq;
                bool foreign = moving && (EchoLagFrames < 0 || EchoLagFrames > 480);
                // Two simulators taking turns are each acknowledged half the time, so the foreign ones count for more.
                _foreignFrames = foreign ? Math.Min(_foreignFrames + 4, 400) : Math.Max(_foreignFrames - 1, 0);
                if (_foreignFrames > 120) OtherSimulator = true;
                else if (_foreignFrames == 0) OtherSimulator = false;
            }
        }
        if (OtherSimulator) return null;
        if (!LayoutMatches || Environment.TickCount64 - _lastOutLocalTicks > timeoutSeconds * 1000) return null;
        return _lastOut;
    }

    /// <summary>Publish the sensor frame (already filled by the session), true pose and driver-station command.</summary>
    public void Send(Vec2 position, double heading, ChassisTilt tilt = default)
    {
        // While another simulator owns the robot, stay quiet, but probe now and then so the
        // conflict can clear once the other one closes.
        if (Duplicate) return;
        if (OtherSimulator && ++_backoff % 60 != 0) return;
        _nt.Set(_in, _inFrame.Data);
        _nt.Set(_pose, SimSession.TruePose(position, heading, tilt));
        var ds = DriverStation;
        _nt.Set(_control, [ds.Manage ? 1 : 0, ds.Enabled ? 1 : 0, ds.Mode, ds.RedAlliance ? 1 : 0, ds.MatchTime, ds.PoseSeed]);
    }

    /// <param name="axes">Xbox order: left X, left Y, left trigger, right trigger, right X, right Y.</param>
    public void SetJoystick(int port, int buttons, int pov, params double[] axes)
    {
        var data = new double[2 + axes.Length];
        data[0] = buttons;
        data[1] = pov;
        axes.CopyTo(data, 2);
        _nt.Set(_joysticks[port], data);
    }

    public void Dispose()
    {
        _nt.Dispose();
        if (_only != null && !Duplicate) try { _only.ReleaseMutex(); } catch (ApplicationException) { }
        _only?.Dispose();
    }
}
