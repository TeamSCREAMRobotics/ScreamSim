using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using Godot;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Model;
using ScreamSim.Core.Shared;

namespace ScreamSim.App;

/// <summary>
/// A match shared between computers. Each computer simulates its own robot in full and tells the
/// others where it is; here the others are solid blocks that go where their own computers say.
/// The host's clock, mode and enable run every robot, as the field does at an event. Game pieces
/// and the score are shared too: see Pieces.cs.
///
/// Command line (after "--"):  --host[=PORT]   --join=ADDRESS[:PORT]   --name=NAME   --match-debug   --ui=match   --ui-link-port=N (test hook)
/// </summary>
public partial class Main
{
    /// <summary>The connection outlives a reload of the scene, so changing a setting does not drop out of the match.</summary>
    public static MatchNode? Net;
    public static string PlayerName = "";
    /// <summary>The UDP port matches are hosted on and looked for on. The same on every computer in a match.</summary>
    public static int MatchPort = MatchNode.DefaultPort;
    /// <summary>The starting place chosen in a match, 1 to 3 on this robot's alliance; 0 outside a match.</summary>
    public static int Station;
    private static bool _matchSettingsRead;
    private LineEdit? _matchPortBox, _linkPortBox;
    private Button[]? _stationButtons;
    /// <summary>The robot is to be put at its starting place once the others' positions are known.</summary>
    private bool _spawnPending = true;
    private double _spawnAt = double.NaN, _spawnedAt = double.NegativeInfinity;
    /// <summary>How far one robot may be inside another before the other stops being solid, and the gap needed before it is solid again.</summary>
    private const float DeepM = 0.12f, ClearM = 0.02f;
    /// <summary>How another robot's block is steered to its reported place: the time it closes a gap in, and the most it may accelerate (about what tyres at full grip manage, twice over for hard stops).</summary>
    private const float FollowTime = 0.1f, PushAccel = 20f, TurnAccel = 60f;

    private sealed class Proxy
    {
        public required RigidBody3D Body;
        /// <summary>Everything drawn, so the picture can lift and tilt over a bump while the block that is collided with stays flat on the floor.</summary>
        public required Node3D Look;
        public required CollisionShape3D Shape;
        public required Label3D Tag;
        /// <summary>The block shrunk and the block grown a little, for asking whether this computer's robot is deep inside it or clear of it.</summary>
        public required PhysicsShapeQueryParameters3D Deep, Clear;
        /// <summary>The block shrunk a little, for asking whether the field leaves room for it where its robot says it is.</summary>
        public required PhysicsShapeQueryParameters3D Fits;
        public RobotModel? Model;
        public Node3D[] Parts = [];
        public string Robot = "";
        public Vec3 Size;
        public uint Seq;
        public bool Placed;
        /// <summary>Solid only once it has been clear of this computer's robot: two robots put down on the same spot do not throw each other.</summary>
        public bool Solid;
        public Vector3 LastSeen;
        /// <summary>For --match-debug: the furthest the block has been from where its robot says it is, since last printed.</summary>
        public float Off;
        public readonly Dictionary<string, double> Joints = [];
    }

    private readonly Dictionary<uint, Proxy> _proxies = [];
    private bool _matchDebug, _netStop;
    private double _matchDebugNext, _matchNoteUntil, _restageAt = double.MaxValue;
    private string _matchNote = "";
    private Control? _matchPanel;
    private Label? _matchText, _matchError;
    private LineEdit? _matchName, _matchAddress;
    private VBoxContainer? _matchFound;
    private MatchNode.Finder? _finder;
    private double _finderUntil, _matchTextNext;
    private Label _matchPill = null!;

    /// <summary>True on a computer that has joined someone else's match: the host decides mode and enable.</summary>
    private bool Following => Net is { IsHost: false };

    private string RobotFolderName => Path.GetFileName(_robotFolder.TrimEnd('\\', '/'));

    private void MatchArgs()
    {
        if (!_matchSettingsRead)
        {
            _matchSettingsRead = true;
            var saved = new ConfigFile();
            if (saved.Load("user://match.cfg") == Error.Ok)
            {
                PlayerName = (string)saved.GetValue("match", "name", "");
                int port = (int)saved.GetValue("match", "port", MatchNode.DefaultPort);
                if (port is >= 1024 and <= 65535) MatchPort = port;
            }
        }
        foreach (string arg in OS.GetCmdlineUserArgs())
        {
            if (arg.StartsWith("--name=")) PlayerName = arg["--name=".Length..];
            else if (arg.StartsWith("--station=")) { if (Station == 0) Station = Math.Clamp(int.Parse(arg["--station=".Length..]), 1, 3); }
            else if (arg == "--match-debug") _matchDebug = true;
            else if (arg.StartsWith("--match-restage=")) _restageAt = double.Parse(arg["--match-restage=".Length..], System.Globalization.CultureInfo.InvariantCulture);   // test hook: press Reset field after so many seconds
            else if (Net != null) continue;     // the scene was reloaded: the connection is already up
            else if (arg == "--host" || arg.StartsWith("--host=")) { if (arg.Contains('=')) MatchPort = int.Parse(arg[(arg.IndexOf('=') + 1)..]); HostMatch(MatchPort); }
            else if (arg.StartsWith("--join=")) JoinMatch(arg["--join=".Length..]);
        }
    }

    private string? HostMatch(int port)
    {
        try { Net = MatchNode.Host(port); return null; }
        catch (System.Net.Sockets.SocketException e)
        {
            string why = e.SocketErrorCode == System.Net.Sockets.SocketError.AddressAlreadyInUse || e.SocketErrorCode == System.Net.Sockets.SocketError.AccessDenied
                ? $"Port {port} is already in use: another ScreamSim on this computer is probably hosting. Join it at 127.0.0.1 instead, or change the match port."
                : $"Could not start a match: {e.Message}";
            GD.Print("MATCH: " + why);
            return why;
        }
    }

    private string? JoinMatch(string address)
    {
        if (address.Trim().Length == 0) return "Type the host's address first, or look for matches on this network.";
        try { Net = MatchNode.Join(address, MatchPort); return null; }
        catch (System.Net.Sockets.SocketException e)
        {
            string why = $"\"{address}\" is not an address this computer can find ({e.SocketErrorCode}). Use the numbers the host's Match panel shows, like 192.168.1.20.";
            GD.Print("MATCH: " + why);
            return why;
        }
    }

    private void LeaveMatch()
    {
        Net?.Dispose();
        if (Following) _enabled = false;
        Net = null;
        _netStop = false;
        Station = 0;
        _spawnPending = true;       // for the next match
        _spawnAt = double.NaN;
        foreach (var proxy in _proxies.Values) proxy.Body.QueueFree();
        _proxies.Clear();
    }

    public override void _Notification(int what)
    {
        if (what == NotificationWMCloseRequest) { Net?.Dispose(); Net = null; }
    }

    // ---------------------------------------------------------------------------------------------
    // Every physics step

    private PlayerState MyState()
    {
        var t = _chassis.GlobalTransform;
        var q = t.Basis.Orthonormalized().GetRotationQuaternion();
        var axis = ToField(new Vector3(q.X, q.Y, q.Z));
        var w = _chassis.AngularVelocity;
        var atOrigin = _chassis.LinearVelocity + w.Cross(-(t.Basis * _chassis.CenterOfMass));
        return new PlayerState
        {
            Name = PlayerName.Length > 0 ? PlayerName : _config.Name,
            Robot = RobotFolderName,
            Red = RedAlliance,
            CodeConnected = _linked,
            Station = (byte)Station,
            MassKg = (float)_config.Chassis.MassKg,
            SizeM = new Vec3(_config.Chassis.BumperSizeM[0], _config.Chassis.BumperSizeM[1], _config.Chassis.HeightM),
            Position = ToField(t.Origin),
            Qx = (float)axis.X, Qy = (float)axis.Y, Qz = (float)axis.Z, Qw = q.W,
            Velocity = ToField(atOrigin),
            Spin = ToField(w),
            Joints = [.. _jointPositions.Select(j => (j.Key, j.Value))],
        };
    }

    private void StepMatch()
    {
        if (Net is not { } net)
        {
            if (_proxies.Count > 0) LeaveMatch();
            if (_stagedFor != null && _fuelRoot != null) StageFuel();      // out of the match: this computer's own field again
            return;
        }
        _manageDs = true;       // a shared match is run from these windows, as a field runs the robots at an event
        net.Step(MyState(), net.IsHost ? new MatchClock(_enabled, _mode, _practice, _between, _periodOver, PeriodTime) : null);
        if (_elapsed >= _restageAt) { _restageAt = double.MaxValue; StageFuel(); }
        SharePieces(net);

        double now = net.Now;
        var mine = _chassis.GlobalPosition;
        float myReach = new Vector2((float)_config.Chassis.BumperSizeM[0], (float)_config.Chassis.BumperSizeM[1]).Length() / 2;
        foreach (var peer in net.Peers)
        {
            var s = peer.State;
            if (!_proxies.TryGetValue(peer.Id, out var proxy) || proxy.Robot != s.Robot || (proxy.Size - s.SizeM).Length > 0.01)
            {
                proxy?.Body.QueueFree();
                _proxies[peer.Id] = proxy = BuildProxy(s);
                // The blocks stop at the field's walls, not at each other: each robot's own computer keeps it out of the others.
                foreach (var other in _proxies.Values)
                    if (other != proxy) { proxy.Body.AddCollisionExceptionWith(other.Body); other.Body.AddCollisionExceptionWith(proxy.Body); }
            }
            // Where it was when it last said, carried on at the speed it was going, for a quarter second at most.
            float age = (float)Math.Clamp(now - peer.StateAt, 0, 0.25);
            var spin = FromField(s.Spin);
            var turn = FromField(new Vec3(s.Qx, s.Qy, s.Qz));
            var facing = new Quaternion(turn.X, turn.Y, turn.Z, s.Qw);
            var basis = facing.LengthSquared() > 0.5f ? new Basis(facing.Normalized()) : Basis.Identity;
            if (spin.Length() * age > 1e-4f) basis = new Basis(spin.Normalized(), spin.Length() * age) * basis;
            var seen = FromField(s.Position);
            var target = new Transform3D(basis, seen + FromField(s.Velocity) * age);

            // It jumped (reset, or placed by its own code): it may now be standing in this robot.
            if (proxy.Seq != s.Seq)
            {
                if (proxy.Placed && (seen - proxy.LastSeen).Length() > 0.5f) proxy.Solid = false;
                proxy.LastSeen = seen;
                proxy.Seq = s.Seq;
                proxy.Joints.Clear();
                foreach (var (body, position) in s.Joints) proxy.Joints[body] = position;
                string tag = s.Name.Length > 0 ? s.Name : "Robot";
                if (proxy.Tag.Text != tag) proxy.Tag.Text = tag;
                proxy.Tag.Modulate = s.Red ? Ui.Red.Lightened(0.35f) : Ui.Blue.Lightened(0.35f);
            }
            // Further off than a shove can explain: it was moved, not pushed.
            bool near = !proxy.Placed || (target.Origin - proxy.Body.GlobalPosition).Length() < 1.0f;
            bool jumped = !(proxy.Placed && near);
            float heading = target.Basis.GetEuler(EulerOrder.Yxz).Y;
            if (jumped)
            {
                proxy.Body.GlobalTransform = new Transform3D(new Basis(Vector3.Up, heading), target.Origin);
                proxy.Body.LinearVelocity = Vector3.Zero;
                proxy.Body.AngularVelocity = Vector3.Zero;
            }
            else
            {
                // The block is a body with the other robot's mass, steered to where that robot says it is.
                // What steers it is limited to about what a robot's wheels can push with, so it shoves this
                // robot as hard as a real one would and no harder: a robot pinned in a corner is leaned on,
                // not crushed, and a block this robot runs into gives way and comes back.
                float dt = (float)GetPhysicsProcessDeltaTime();
                var theirs = FromField(s.Velocity);
                var gap = target.Origin - proxy.Body.GlobalPosition;
                proxy.Off = Math.Max(proxy.Off, new Vector2(gap.X, gap.Z).Length());
                var want = theirs + gap / FollowTime;
                want.Y = 0;
                var change = want - proxy.Body.LinearVelocity;
                change.Y = 0;
                proxy.Body.LinearVelocity += change.LimitLength(PushAccel * dt);
                float yawGap = Mathf.AngleDifference(proxy.Body.GlobalTransform.Basis.GetEuler(EulerOrder.Yxz).Y, heading);
                float wantSpin = spin.Y + yawGap / FollowTime;
                proxy.Body.AngularVelocity = new Vector3(0, proxy.Body.AngularVelocity.Y + Mathf.Clamp(wantSpin - proxy.Body.AngularVelocity.Y, -TurnAccel * dt, TurnAccel * dt), 0);
            }
            // The picture shows the height and tilt the other robot reports; across the floor it stays with the block.
            var apartFromBlock = proxy.Body.GlobalTransform.AffineInverse() * target;
            proxy.Look.Transform = new Transform3D(apartFromBlock.Basis, new Vector3(0, apartFromBlock.Origin.Y, 0));
            proxy.Placed = true;

            // Solid only while this robot is not inside it. Bumpers touching is a collision; any part of this
            // robot (an intake reaching past the bumpers counts) deep inside the block is two robots in one
            // place, which nothing can push apart: it is a ghost until every part is clear of it.
            // And never solid in the step it jumps: the physics engine reads a jump as movement at hundreds
            // of metres a second and hits whatever the block touches with it.
            if (jumped) proxy.Solid = false;
            else if (proxy.Solid) { if (RobotInside(proxy, proxy.Deep)) proxy.Solid = false; }
            else if (!RobotInside(proxy, proxy.Clear)) proxy.Solid = true;
            if (proxy.Shape.Disabled == proxy.Solid) proxy.Shape.Disabled = !proxy.Solid;

            // The field stops the block as it stops the robot itself, so a robot shoved against a wall stays
            // at the wall on this computer too. Only where the robot says it is fits, though: one hanging
            // from the tower may report a place its flat block cannot stand, and the field must not hold
            // the block away from it.
            proxy.Fits.Transform = new Transform3D(new Basis(Vector3.Up, heading), new Vector3(target.Origin.X, proxy.Body.GlobalPosition.Y, target.Origin.Z) + proxy.Shape.Position);
            proxy.Fits.Exclude = new Godot.Collections.Array<Rid>(_proxies.Values.Select(p => p.Body.GetRid()));
            uint mask = GetWorld3D().DirectSpaceState.IntersectShape(proxy.Fits, 1).Count == 0 ? LayerRobot | LayerStructure : LayerRobot;
            if (proxy.Body.CollisionMask != mask) proxy.Body.CollisionMask = mask;
        }

        // Two robots that chose the same spot in the same moment: the one that joined with the higher number moves.
        if (!_spawnPending && !_enabled && _elapsed - _spawnedAt < 3 && net.Peers.Any(p => p.Id < net.Id && _proxies.TryGetValue(p.Id, out var other) && TooClose(mine.X, mine.Z, myReach, other)))
            _spawnPending = true;
        if (_spawnPending)
        {
            // A computer that has just joined waits to hear where the others are.
            if (double.IsNaN(_spawnAt) && (net.IsHost || net.Clock != null || net.Now > 2)) _spawnAt = _elapsed + (net.IsHost && net.Peers.Count == 0 ? 0 : 0.3);
            if (_elapsed >= _spawnAt)
            {
                bool red = _link.DriverStation.RedAlliance;
                if (Station == 0) Station = Enumerable.Range(1, 3).Cast<int?>().FirstOrDefault(n => net.Peers.All(p => p.State.Red != red || p.State.Station != n)) ?? 2;
                _spawnPending = false;
                _spawnAt = double.NaN;
                ResetRobot();
                _spawnedAt = _elapsed;
            }
        }
        foreach (uint gone in _proxies.Keys.Where(id => net.Peers.All(p => p.Id != id)).ToArray())
        {
            _proxies[gone].Body.QueueFree();
            _proxies.Remove(gone);
        }

        if (_matchDebug && _elapsed >= _matchDebugNext)
        {
            _matchDebugNext = _elapsed + 1;
            var at = FieldPosition;
            GD.Print($"MATCH: t={_elapsed:F1} {(net.IsHost ? "host" : $"joined reply={net.HostReplyMs:F1}ms silence={net.HostSilence:F2}s")} in={net.Received} out={net.Sent} me=({at.X:F2},{at.Y:F2}) {(_enabled ? "ENABLED" : "disabled")} mode={_mode} practice={_practice} between={_between} period={PeriodTime:F1} "
                + string.Join(" ", net.Peers.Select(p => $"[{p.State.Name} {p.State.Robot} ({p.State.Position.X:F2},{p.State.Position.Y:F2}) drawn=({_proxies[p.Id].Body.GlobalPosition.X:F2},{-_proxies[p.Id].Body.GlobalPosition.Z:F2}) off={_proxies[p.Id].Off:F2} {(_proxies[p.Id].Body.CollisionMask == LayerRobot ? "nofield " : "")}{(_proxies[p.Id].Solid ? "solid" : "ghost")} {(_proxies[p.Id].Model != null ? "meshes" : "box")} reply={p.ReplyMs:F1}ms]")));
            foreach (var proxy in _proxies.Values) proxy.Off = 0;
            GD.Print($"PIECES: t={_elapsed:F1} simulating {_piecesMine} of {_fuel.Count}, held {_fuelHandler.Held}, furthest copy off {_piecesOff:F2} m, {_piecesSnapped} put back in place, stage {(net.IsHost ? StageEpoch : _seenStage)}, score blue {_blueScore} red {_redScore} (counted here {_blueMine}, {_redMine})");
            _piecesOff = 0; _piecesSnapped = 0;
            // Where the loose pieces are, all told: two computers that agree print the same numbers.
            var loose = _fuel.Where(p => !p.Gone && !IsCarried(p)).Select(p => ToField(p.Body.GlobalPosition)).ToList();
            if (loose.Count > 0) GD.Print($"PIECES: {loose.Count} loose, centre ({loose.Average(p => p.X):F3},{loose.Average(p => p.Y):F3}), spread {Math.Sqrt(loose.Average(p => p.X * p.X) - Math.Pow(loose.Average(p => p.X), 2)):F3} by {Math.Sqrt(loose.Average(p => p.Y * p.Y) - Math.Pow(loose.Average(p => p.Y), 2)):F3}, {_fuel.Count(p => !p.Body.Sleeping && !p.Body.Freeze)} awake, {_fuel.Count(p => p.Id < 4096 && !p.Gone && IsCarried(p))} field pieces inside robots");
        }
    }

    /// <summary>This robot was picked up and put down: it may be standing in another one, which must not throw it.</summary>
    private void GhostProxies()
    {
        foreach (var proxy in _proxies.Values) { proxy.Solid = false; proxy.Shape.Disabled = true; }
    }

    /// <summary>Whether any part of this computer's robot is in the block the query describes, placed where the other robot is.</summary>
    private bool RobotInside(Proxy proxy, PhysicsShapeQueryParameters3D query)
    {
        query.Transform = proxy.Body.GlobalTransform * new Transform3D(Basis.Identity, proxy.Shape.Position);
        return GetWorld3D().DirectSpaceState.IntersectShape(query, 1).Count > 0;
    }

    private static bool TooClose(float x, float z, float reach, Proxy other)
    {
        var at = other.Body.GlobalPosition;
        float theirs = new Vector2((float)other.Size.X, (float)other.Size.Y).Length() / 2;
        return new Vector2(at.X - x, at.Z - z).Length() < reach + theirs + 0.05f;
    }

    /// <summary>Where on the field starting place 1, 2 or 3 is for a blue robot: across the field from the drivers' left to their right, at the distance from the wall robot.json gives.</summary>
    private double StationY(int station) => FieldWidth * (station == 1 ? 5 : station == 3 ? 1 : 3) / 6.0;

    /// <summary>
    /// The nearest place to (x, y) where the robot can be put down without standing in another robot,
    /// a field structure or a bump. The same place when it is free.
    /// </summary>
    private (double X, double Y) FreeSpot(double x, double y, double headingRad)
    {
        float length = (float)_config.Chassis.BumperSizeM[0], width = (float)_config.Chassis.BumperSizeM[1], height = (float)Math.Max(_config.Chassis.HeightM, 0.3);
        float reach = new Vector2(length, width).Length() / 2;
        var query = new PhysicsShapeQueryParameters3D
        {
            // The bumpers and everything above them, a little oversize, from just above the carpet.
            Shape = new BoxShape3D { Size = new Vector3(length + 0.08f, height - 0.08f, width + 0.08f) },
            CollisionMask = LayerStructure | LayerGround,
        };
        var space = GetWorld3D().DirectSpaceState;
        var facing = new Basis(Vector3.Up, (float)headingRad);
        bool Clear(double cx, double cy)
        {
            if (cx < 0.3 || cy < 0.3 || cx > FieldLength - 0.3 || cy > FieldWidth - 0.3) return false;
            var at = FieldToGodot(cx, cy, 0.08 + (height - 0.08) / 2);
            if (_proxies.Values.Any(p => TooClose(at.X, at.Z, reach, p))) return false;
            query.Transform = new Transform3D(facing, at);
            return space.IntersectShape(query, 1).Count == 0;
        }
        if (Clear(x, y)) return (x, y);
        // Rings outward, a hand's width at a time: the first free place found is as near as any.
        for (double r = 0.1; r < FieldLength; r += 0.1)
        {
            int steps = Math.Max(8, (int)Math.Ceiling(2 * Math.PI * r / 0.1));
            for (int i = 0; i < steps; i++)
            {
                double a = 2 * Math.PI * i / steps, cx = x + r * Math.Cos(a), cy = y + r * Math.Sin(a);
                if (Clear(cx, cy)) return (cx, cy);
            }
        }
        return (x, y);
    }

    /// <summary>A starting place was picked in the panel: go there, changing alliance if it is on the other side.</summary>
    private void PickStation(bool red, int station)
    {
        Station = station;
        _manageDs = true;
        if (_link.DriverStation.RedAlliance != red) SetAlliance(red);
        else ResetRobot();
        _spawnedAt = _elapsed;
        _matchTextNext = 0;
    }

    /// <summary>On a joined computer the host's clock replaces this one's. True if it did.</summary>
    private bool FollowHostClock()
    {
        if (Net is not { IsHost: false } net) return false;
        var clock = net.Connected ? net.Clock : null;
        if (clock is not { Enabled: true }) _netStop = false;       // a local stop lasts until the host next stops everyone
        bool was = _clockWasEnabled;
        if (clock != null)
        {
            _practice = clock.Practice;
            _mode = clock.Mode;
            _between = clock.Between;
            _periodOver = clock.PeriodOver;
            _periodStart = _session.Time - clock.PeriodTime - net.ClockAge;
        }
        // No word from the host: stop, as a robot does when it loses the field.
        _enabled = clock is { Enabled: true } && !_netStop;
        if (_enabled && !was)
        {
            if (_practice || _mode == 1) { _session.Battery.Recharge(); _impacts?.Reset(); }
        }
        _session.Battery.Drain = _practice || _mode == 1;
        _clockWasEnabled = _enabled;
        return true;
    }

    /// <summary>The Enable button and Enter.</summary>
    private void ToggleEnable()
    {
        if (!Following) { _enabled = !_enabled; return; }
        if (_enabled) StopMine();
        else Note(Net!.Clock is { Enabled: true } ? "Your robot is stopped until the host starts the next run." : "The host starts and stops the match.");
    }

    /// <summary>Space: stop this robot now. In someone else's match it stays stopped until the host stops everyone.</summary>
    private void StopMine()
    {
        if (Following && _enabled) { _netStop = true; Note("Your robot is stopped. It can run again when the host starts the next run."); }
        _enabled = false;
    }

    private void Note(string text) { _matchNote = text; _matchNoteUntil = _elapsed + 5; }

    // ---------------------------------------------------------------------------------------------
    // Drawing the others

    private Proxy BuildProxy(PlayerState s)
    {
        float length = (float)Math.Clamp(s.SizeM.X, 0.2, 2.5), width = (float)Math.Clamp(s.SizeM.Y, 0.2, 2.5), height = (float)Math.Clamp(s.SizeM.Z, 0.15, 2.5);
        // A block the size of its bumpers and as tall as the robot, from just off the floor. Solid to this robot and to game pieces.
        var body = new RigidBody3D
        {
            Name = "other robot",
            Mass = s.MassKg is > 5 and < 200 ? s.MassKg : 55,
            GravityScale = 0,
            CanSleep = false,
            // Flat on the floor: it slides and turns, and cannot be lifted or tipped.
            AxisLockLinearY = true,
            AxisLockAngularX = true,
            AxisLockAngularZ = true,
            CollisionLayer = LayerStructure,
            CollisionMask = LayerRobot,     // the field's structures are added each step, while the robot's reported place has room for the block
            PhysicsMaterialOverride = new PhysicsMaterial { Friction = 0.3f, Bounce = 0 },
        };
        var look = new Node3D();
        body.AddChild(look);
        var shape = new CollisionShape3D
        {
            Shape = new BoxShape3D { Size = new Vector3(length, height - 0.05f, width) },
            Position = new Vector3(0, 0.05f + (height - 0.05f) / 2, 0),
            Disabled = true,
        };
        body.AddChild(shape);
        var tag = new Label3D
        {
            Text = s.Name,
            Position = new Vector3(0, height + 0.3f, 0),
            Billboard = BaseMaterial3D.BillboardModeEnum.Enabled,
            PixelSize = 0.0035f,
            FontSize = 44,
            OutlineSize = 12,
            NoDepthTest = true,
        };
        body.AddChild(tag);
        PhysicsShapeQueryParameters3D Ask(float grow) => new()
        {
            Shape = new BoxShape3D { Size = new Vector3(Math.Max(length + 2 * grow, 0.1f), height - 0.05f, Math.Max(width + 2 * grow, 0.1f)) },
            CollisionMask = LayerRobot,
        };
        var fits = Ask(-0.04f);
        fits.CollisionMask = LayerStructure;
        var proxy = new Proxy { Body = body, Look = look, Shape = shape, Tag = tag, Robot = s.Robot, Size = s.SizeM, Deep = Ask(-DeepM), Clear = Ask(ClearM), Fits = fits };

        // Its real shape, when this computer has that robot too: the same one as ours, or its folder under robots/.
        string folder = Path.Combine(DataRoot, "robots", s.Robot);
        bool safeName = s.Robot.Length > 0 && s.Robot == Path.GetFileName(s.Robot) && s.Robot != "." && s.Robot != "..";
        if (s.Robot == RobotFolderName && _model != null && _visual.GetChildCount() == _model.Bodies.Count)
        {
            var copy = (Node3D)_visual.Duplicate();
            look.AddChild(copy);
            proxy.Model = _model;
            proxy.Parts = [.. copy.GetChildren().Cast<Node3D>()];
        }
        else if (safeName && File.Exists(Path.Combine(folder, "model.json")) && LoadModel(folder) is { } model)
        {
            var parts = new List<Node3D>();
            bool any = false;
            foreach (var part in model.Bodies)
            {
                var node = new Node3D();
                look.AddChild(node);
                parts.Add(node);
                string glb = Path.Combine(folder, "meshes", part.Name + ".glb");
                if (!File.Exists(glb)) continue;
                var doc = new GltfDocument();
                var state = new GltfState();
                if (doc.AppendFromFile(glb, state) != Error.Ok) continue;
                node.AddChild(doc.GenerateScene(state));
                any = true;
            }
            if (any) { proxy.Model = model; proxy.Parts = [.. parts]; }
        }
        if (proxy.Model == null)
        {
            // This computer does not have that robot: a block in its alliance colour, with a nose to show which way it faces.
            look.AddChild(new MeshInstance3D
            {
                Mesh = new BoxMesh { Size = new Vector3(length, height - 0.05f, width) },
                Position = shape.Position,
                MaterialOverride = new StandardMaterial3D { AlbedoColor = s.Red ? Ui.Red : Ui.Blue },
            });
            look.AddChild(new MeshInstance3D
            {
                Mesh = new BoxMesh { Size = new Vector3(0.12f, 0.1f, 0.3f) },
                Position = new Vector3(length / 2, height, 0),
                MaterialOverride = new StandardMaterial3D { AlbedoColor = new Color(1f, 0.8f, 0.1f) },
            });
        }
        AddChild(body);
        return proxy;
    }

    private static RobotModel? LoadModel(string folder)
    {
        try { return RobotModel.FromJson(File.ReadAllText(Path.Combine(folder, "model.json"))); }
        catch (Exception e) when (e is IOException or System.Text.Json.JsonException or InvalidOperationException) { return null; }
    }

    /// <summary>The other robots' mechanisms, moved to where their own computers say they are.</summary>
    private void DrawProxies()
    {
        foreach (var proxy in _proxies.Values)
        {
            if (proxy.Model is not { } model) continue;
            for (int i = 0; i < model.Bodies.Count && i < proxy.Parts.Length; i++)
                if (model.Bodies[i].Parent != null) proxy.Parts[i].Transform = ToGodot(model.PoseInChassis(model.Bodies[i].Name, proxy.Joints));
        }
    }

    // ---------------------------------------------------------------------------------------------
    // The panel

    private void ShowMatch(bool show)
    {
        if (_matchPanel != null) { _matchPanel.QueueFree(); _matchPanel = null; _matchText = _matchError = null; _matchName = _matchAddress = _matchPortBox = _linkPortBox = null; _matchFound = null; _stationButtons = null; }
        _finder?.Dispose();
        _finder = null;
        GetViewport().GuiReleaseFocus();
        if (!show) return;
        ShowControls(false);
        ShowSettings(false);

        var column = Ui.Column(8, Ui.Text("Shared match", 20));
        _matchError = Ui.Text("", 14, Ui.Ask, wrap: true);
        if (Net == null)
        {
            column.AddChild(Ui.Text("Put several robots on one field, each driven from its own computer with its own robot code. One computer hosts and runs the clock; the others join it. Everyone plays with the same game pieces and the same score, and the host resets the field.", 14, Ui.Dim, wrap: true));
            _matchName = new LineEdit { Text = PlayerName.Length > 0 ? PlayerName : _config.Name, MaxLength = 30, CustomMinimumSize = new Vector2(260, 0) };
            _matchName.AddThemeFontSizeOverride("font_size", 15);
            column.AddChild(Ui.Row(10, Ui.Text("Your name on the field", 15), _matchName));
            _matchPortBox = new LineEdit { Text = MatchPort.ToString(), MaxLength = 5, CustomMinimumSize = new Vector2(90, 0), TooltipText = "The UDP port the match uses. Every computer in the match needs the same number. Change it only if 5820 is taken or blocked." };
            _matchPortBox.AddThemeFontSizeOverride("font_size", 15);
            column.AddChild(Ui.Row(10, Ui.Text("Match port", 15), _matchPortBox, Ui.Text("the same on every computer; " + MatchNode.DefaultPort + " unless that is taken", 14, Ui.Dim)));
            column.AddChild(new Control { CustomMinimumSize = new Vector2(0, 4) });
            column.AddChild(Ui.Button("Host a match on this computer", "The others join this computer. It runs the clock and enables every robot.", () => Connect(() => HostMatch(MatchPort)), Ui.Accent.Darkened(0.2f)));
            column.AddChild(new Control { CustomMinimumSize = new Vector2(0, 4) });
            _matchAddress = new LineEdit { PlaceholderText = "host's address, like 192.168.1.20", CustomMinimumSize = new Vector2(300, 0) };
            _matchAddress.AddThemeFontSizeOverride("font_size", 15);
            _matchAddress.TextSubmitted += _ => Connect(() => JoinMatch(_matchAddress.Text));
            column.AddChild(Ui.Row(8, _matchAddress, Ui.Button("Join", "Join the match hosted at that address.", () => Connect(() => JoinMatch(_matchAddress.Text)))));
            column.AddChild(Ui.Button("Look for matches on this network", "Asks every computer on the local network, and this one, whether it is hosting.", FindMatches));
            _matchFound = Ui.Column(4);
            column.AddChild(_matchFound);
        }
        else
        {
            _matchText = Ui.Text("", 14);
            _matchText.AddThemeFontOverride("font", new SystemFont { FontNames = ["Consolas", "Cascadia Mono", "monospace"] });
            column.AddChild(_matchText);
            // Where this robot starts: three places on each side, numbered from each alliance's drivers' left.
            _stationButtons = new Button[6];
            var places = Ui.Row(6, Ui.Text("Start at", 15));
            for (int i = 0; i < 6; i++)
            {
                bool red = i >= 3;
                int n = i % 3 + 1;
                if (i == 3) places.AddChild(new Control { CustomMinimumSize = new Vector2(10, 0) });
                places.AddChild(_stationButtons[i] = Ui.Button($"{(red ? "Red" : "Blue")} {n}", "Put your robot at this starting place. If another robot or part of the field is in the way, it goes as close as it can.", () => PickStation(red, n)));
            }
            column.AddChild(places);
            column.AddChild(Ui.Button("Leave the match", Net.IsHost ? "Ends the match for everyone who joined." : "Your robot leaves the shared field.", () => { LeaveMatch(); ShowMatch(true); }, Ui.Bad.Darkened(0.3f)));
            _matchTextNext = 0;
        }
        // Two windows on one computer cannot both talk to robot code on the same port.
        _linkPortBox = new LineEdit { Text = LinkPort.ToString(), MaxLength = 5, CustomMinimumSize = new Vector2(90, 0) };
        _linkPortBox.AddThemeFontSizeOverride("font_size", 15);
        _linkPortBox.TextSubmitted += _ => UseLinkPort();
        var linkRow = Ui.Row(10, Ui.Text("Robot code port", 15), _linkPortBox, Ui.Button("Use", "Reconnect to robot code on this port.", UseLinkPort), Ui.Text("5810 unless a second window on this computer has its own robot code", 14, Ui.Dim));
        linkRow.TooltipText = "The NetworkTables port this window finds its robot code on. Robot code serves on 5810 unless it was started on another port, which a second copy on the same computer must be.";
        column.AddChild(new Control { CustomMinimumSize = new Vector2(0, 4) });
        column.AddChild(linkRow);
        column.AddChild(_matchError);
        column.AddChild(Ui.Button("Close", "Esc", () => ShowMatch(false)));
        var card = Ui.Card(column, 20, new Color(0.09f, 0.10f, 0.12f, 0.97f));
        card.CustomMinimumSize = new Vector2(720, 0);
        var centre = new CenterContainer { MouseFilter = Control.MouseFilterEnum.Ignore };
        centre.AddChild(card);
        _ui.AddChild(centre);
        centre.SetAnchorsAndOffsetsPreset(Control.LayoutPreset.FullRect);
        _matchPanel = centre;
    }

    private void Connect(Func<string?> how)
    {
        if (_matchName != null) PlayerName = _matchName.Text.Trim();
        if (_matchPortBox != null)
        {
            if (ReadPort(_matchPortBox.Text) is not { } port) { if (_matchError != null) _matchError.Text = "The match port must be a number from 1024 to 65535."; return; }
            MatchPort = port;
        }
        var saved = new ConfigFile();
        saved.SetValue("match", "name", PlayerName);
        saved.SetValue("match", "port", MatchPort);
        saved.Save("user://match.cfg");
        string? problem = how();
        if (problem != null) { if (_matchError != null) _matchError.Text = problem; return; }
        if (Following) { _enabled = false; _clockWasEnabled = false; }
        ShowMatch(true);
    }

    private static int? ReadPort(string text) => int.TryParse(text.Trim(), out int port) && port is >= 1024 and <= 65535 ? port : null;

    /// <summary>Talk to robot code on another NetworkTables port. The link is made when the robot loads, so it is loaded again.</summary>
    private void UseLinkPort()
    {
        if (_linkPortBox == null) return;
        if (ReadPort(_linkPortBox.Text) is not { } port) { if (_matchError != null) _matchError.Text = "The robot code port must be a number from 1024 to 65535."; return; }
        if (port == LinkPort) return;
        LinkPort = port;
        GD.Print($"MATCH: robot code port is now {port}; loading the robot again");
        ReloadRobot();
    }

    private void FindMatches()
    {
        if (_matchPortBox != null && ReadPort(_matchPortBox.Text) is { } typed) MatchPort = typed;
        _finder?.Dispose();
        _finder = new MatchNode.Finder(MatchPort);
        _finderUntil = _elapsed + 1.5;
        if (_matchError != null) _matchError.Text = "Looking...";
    }

    private static IEnumerable<string> MyAddresses()
    {
        System.Net.NetworkInformation.NetworkInterface[] all;
        try { all = System.Net.NetworkInformation.NetworkInterface.GetAllNetworkInterfaces(); } catch (System.Net.NetworkInformation.NetworkInformationException) { yield break; }
        foreach (var nic in all)
        {
            if (nic.OperationalStatus != System.Net.NetworkInformation.OperationalStatus.Up || nic.NetworkInterfaceType == System.Net.NetworkInformation.NetworkInterfaceType.Loopback) continue;
            foreach (var a in nic.GetIPProperties().UnicastAddresses)
                if (a.Address.AddressFamily == System.Net.Sockets.AddressFamily.InterNetwork && !a.Address.ToString().StartsWith("169.254.")) yield return a.Address.ToString();
        }
    }

    /// <summary>What the connection is doing, in words a student can act on. Also the short form for the top bar.</summary>
    private (string Short, Color Colour, string Advice) MatchHealth()
    {
        if (Net is not { } net) return ("", Ui.Dim, "");
        int robots = net.Peers.Count + 1;
        if (net.IsHost) return ($"Hosting: {robots} robot{(robots == 1 ? "" : "s")}", robots > 1 ? Ui.Good : Ui.Ask, "");
        if (net.Refused != null) return ("Match: turned away", Ui.Bad, net.Refused);
        if (!net.EverConnected)
            return ("Match: no answer", net.Now > 2 ? Ui.Bad : Ui.Ask, net.Now <= 2 ? "Asking the host..." :
                $"No answer from {net.HostAddress}:{net.Port}. {net.Sent} packets sent, {(net.Received + net.WrongVersion + net.Unreadable == 0 ? "nothing has come back" : "only unreadable ones came back")}. " +
                "Check, in this order: the host has pressed \"Host a match\"; the address matches one its panel shows; both computers are on the same network; Windows Firewall on the host allows ScreamSim on private networks (it asks the first time; if that was refused, allow it under \"Allow an app through firewall\").");
        if (!net.Connected) return ("Match: host lost", Ui.Bad, $"The host stopped answering {net.HostSilence:F0} s ago. It was working before, so the address is right: the host closed, or the network between you dropped. Your robot is stopped until it answers again.");
        return ($"In a match: {robots} robots", Ui.Good, "");
    }

    private void UpdateMatchUi()
    {
        // Test hook --ui-link-port=N: change the robot code port from the panel, as a user would.
        if (_elapsed > 2 && OS.GetCmdlineUserArgs().FirstOrDefault(a => a.StartsWith("--ui-link-port=")) is { } hook && int.TryParse(hook["--ui-link-port=".Length..], out int wanted) && wanted != LinkPort)
        {
            ShowMatch(true);
            _linkPortBox!.Text = wanted.ToString();
            UseLinkPort();
            return;
        }
        var (brief, colour, advice) = MatchHealth();
        _matchPill.Visible = Net != null;
        _matchPill.Text = brief;
        _matchPill.AddThemeColorOverride("font_color", colour.Lightened(0.2f));
        if (_elapsed < _matchNoteUntil) { _toast.Text = _matchNote; _toast.Visible = true; }

        if (_finder != null && _matchFound != null)
        {
            var found = _finder.Poll();
            if (found.Count != _matchFound.GetChildCount())
            {
                foreach (var child in _matchFound.GetChildren()) child.QueueFree();
                foreach (var match in found)
                {
                    string where = match.Address == "127.0.0.1" ? "this computer" : match.Address;
                    string target = $"{match.Address}:{match.Port}";
                    _matchFound.AddChild(match.SameVersion
                        ? Ui.Button($"Join {match.HostName} ({match.Robot}) on {where}: {match.Players} robot{(match.Players == 1 ? "" : "s")} so far", target, () => Connect(() => JoinMatch(target)), Ui.Good.Darkened(0.4f))
                        : Ui.Text($"A match on {where} runs a different version of ScreamSim. Update both to the same release.", 14, Ui.Ask, wrap: true));
                }
                if (_matchError != null) _matchError.Text = "";
            }
            if (_elapsed > _finderUntil)
            {
                if (found.Count == 0 && _matchError != null)
                    _matchError.Text = "No match answered. If one is being hosted, type its address instead: some networks (school Wi-Fi especially) do not pass the message that looks for matches, and Windows Firewall on the host may be blocking ScreamSim.";
                _finder.Dispose();
                _finder = null;
            }
        }

        if (_matchText == null || Net is not { } net || _elapsed < _matchTextNext) return;
        _matchTextNext = _elapsed + 0.25;
        for (int i = 0; _stationButtons != null && i < 6; i++)
        {
            bool red = i >= 3;
            int n = i % 3 + 1;
            bool mine = RedAlliance == red && Station == n;
            var taken = net.Peers.FirstOrDefault(p => p.State.Red == red && p.State.Station == n);
            string text = $"{(red ? "Red" : "Blue")} {n}" + (mine ? ": you" : taken != null ? ": " + Cut(taken.State.Name, 10) : "");
            if (_stationButtons[i].Text != text) _stationButtons[i].Text = text;
            Ui.Paint(_stationButtons[i], mine ? (red ? Ui.Red : Ui.Blue) : taken != null ? (red ? Ui.Red : Ui.Blue).Darkened(0.6f) : Ui.Raised);
        }
        string Side(bool red, int station) => (red ? "red" : "blue") + (station > 0 ? " " + station : "");
        var lines = new List<string>();
        if (net.IsHost)
        {
            var addresses = MyAddresses().ToList();
            lines.Add($"Hosting on port {net.Port}. Others join at:");
            lines.Add("  " + (addresses.Count > 0 ? string.Join("   or   ", addresses) : "(this computer is not on a network)") + (net.Port == MatchNode.DefaultPort ? "" : $"   with :{net.Port} after it"));
            lines.Add("  127.0.0.1   for another ScreamSim window on this computer");
        }
        else lines.Add($"{(net.EverConnected ? "Joined" : "Trying to join")} the match at {net.HostAddress}:{net.Port}.");
        lines.Add("");
        lines.Add($"{"Robot",-22}{"Model",-16}{"Side",-8}{"Code",-11}{"Reply",-9}Last heard");
        lines.Add($"{Cut(PlayerName.Length > 0 ? PlayerName : _config.Name, 20),-22}{Cut(RobotFolderName, 14),-16}{Side(RedAlliance, Station),-8}{(_linked ? "connected" : "waiting"),-11}{"",-9}this computer{(net.IsHost ? ", host" : "")}");
        foreach (var peer in net.Peers.OrderBy(p => p.State.Name))
        {
            string reply = peer.ReplyMs >= 0 ? $"{peer.ReplyMs:F0} ms" : peer.State.Host && net.HostReplyMs >= 0 ? $"{net.HostReplyMs:F0} ms" : "";
            lines.Add($"{Cut(peer.State.Name, 20),-22}{Cut(peer.State.Robot, 14),-16}{Side(peer.State.Red, peer.State.Station),-8}{(peer.State.CodeConnected ? "connected" : "waiting"),-11}{reply,-9}{net.Now - peer.Heard:F1} s ago{(peer.State.Host ? ", host" : "")}{(_proxies.TryGetValue(peer.Id, out var proxy) && proxy.Model == null ? "  (drawn as a block: this computer does not have that robot)" : "")}");
        }
        lines.Add("");
        lines.Add($"Connection: {net.Received} packets in, {net.Sent} out"
            + (net.WrongVersion > 0 ? $", {net.WrongVersion} from a different ScreamSim version" : "")
            + (net.Unreadable > 0 ? $", {net.Unreadable} unreadable" : "")
            + (net.SocketError != null ? $", last network error: {net.SocketError}" : ""));
        if (net.IsHost && net.Peers.Count == 0)
            lines.Add("Nobody has joined yet. If someone is trying and nothing arrives here (packets in stays at 0),\nWindows Firewall on this computer is the usual cause: allow ScreamSim on private networks.");
        if (net.IsHost && net.WrongVersion > 0) lines.Add("A computer running a different ScreamSim release tried to join. Update both to the same release.");
        _matchText.Text = string.Join("\n", lines);
        if (_matchError != null) _matchError.Text = advice;
    }

    private static string Cut(string text, int most) => text.Length > most ? text[..most] : text;
}
