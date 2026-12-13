using System.Diagnostics;
using System.Net;
using System.Net.NetworkInformation;
using System.Net.Sockets;
using System.Text;
using ScreamSim.Core.Geometry;

namespace ScreamSim.Core.Shared;

/// <summary>
/// What one computer tells the others about its robot: enough to draw it and to bump into it, and
/// nothing about how it works inside. Positions are in field coordinates, metres and radians.
/// </summary>
public sealed class PlayerState
{
    public uint Id;
    public string Name = "";
    /// <summary>The robot's folder name, so a computer that has the same robot can draw its real shape.</summary>
    public string Robot = "";
    public bool Red;
    /// <summary>Whether this player's robot code is connected.</summary>
    public bool CodeConnected;
    /// <summary>True for the robot of the computer that runs the match.</summary>
    public bool Host;
    /// <summary>The starting place this robot chose on its alliance, 1 to 3, or 0 for none.</summary>
    public byte Station;
    /// <summary>Bumper length, bumper width and overall height: the block others collide with.</summary>
    public Vec3 SizeM;
    public Vec3 Position;
    /// <summary>Orientation as a quaternion in field axes.</summary>
    public float Qx, Qy, Qz, Qw = 1;
    public Vec3 Velocity;
    /// <summary>The robot's mass with bumpers and battery: how hard it pushes and how hard it is to push.</summary>
    public float MassKg;
    public Vec3 Spin;
    /// <summary>Where each moving part is, by the name of its body in the robot model.</summary>
    public (string Body, double Position)[] Joints = [];
    /// <summary>Counts up with every state sent; an older one arriving late is thrown away.</summary>
    public uint Seq;

    // Timing, read only by the computer the packet was sent to directly.
    internal uint SentMs, EchoMs;
    internal ushort HeldMs;
}

/// <summary>The match as the host runs it. Every other computer follows this instead of its own clock.</summary>
public sealed record MatchClock(bool Enabled, int Mode, bool Practice, bool Between, bool PeriodOver, double PeriodTime);

public sealed class MatchPeer
{
    public required uint Id;
    public PlayerState State = new();
    /// <summary>Seconds on this node's clock when the peer was last heard.</summary>
    public double Heard;
    /// <summary>Seconds on this node's clock when the state in <see cref="State"/> arrived.</summary>
    public double StateAt;
    /// <summary>Round trip to this peer in milliseconds, or -1 where it is not measured (a client does not time other clients).</summary>
    public double ReplyMs = -1;
    public long Packets;
    /// <summary>What this peer's computer has counted into each hub since the score was last reset, and which reset that was.</summary>
    public int ScoredBlue, ScoredRed;
    public byte ScoreEpoch;
    internal IPEndPoint? Address;
    internal uint TheirSentMs;
    internal double TheirSentAt;
}

/// <summary>A match found on the network.</summary>
public sealed record FoundMatch(string Address, int Port, string HostName, string Robot, int Players, bool SameVersion);

/// <summary>
/// One computer's end of a shared match. The host listens on a known port; everyone else sends to
/// it and it passes each robot's state on to the others, so only the host needs to be reachable.
/// Everything sent is the whole current state, repeated many times a second: a lost packet is
/// replaced by the next one, and nothing needs acknowledging.
/// </summary>
public sealed class MatchNode : IDisposable
{
    public const int DefaultPort = 5820;
    public const byte Version = 3;
    /// <summary>Pieces in one packet: small enough to cross any network in one piece.</summary>
    public const int PiecesPerPacket = 48;
    private const int OwnedPerPacket = 250;
    public const int MostPlayers = 6;
    /// <summary>A peer not heard for this long has left.</summary>
    public const double GoneAfter = 3.0;
    /// <summary>The host not heard for this long: the robot is disabled, as when a real field loses a robot.</summary>
    public const double LostAfter = 1.0;

    private const byte TypeState = 1, TypeClock = 2, TypeProbe = 3, TypeProbeReply = 4, TypeRefuse = 5, TypeBye = 6, TypePieces = 7, TypeOwned = 8;
    private static readonly byte[] Magic = "SSMx"u8.ToArray();

    private readonly UdpClient _socket;
    private readonly Stopwatch _watch = Stopwatch.StartNew();
    private readonly Dictionary<uint, MatchPeer> _peers = [];
    private readonly IPEndPoint? _host;
    private double _nextSend, _clockAt = double.NegativeInfinity, _hostHeard = double.NegativeInfinity;
    private uint _seq, _hostSentMs;
    private double _hostSentAt;
    private PlayerState? _mine;

    public bool IsHost { get; }
    public uint Id { get; } = (uint)Random.Shared.Next(1, int.MaxValue);
    public int Port { get; }
    public string HostAddress { get; } = "";
    /// <summary>Seconds between states sent. Thirty a second by default.</summary>
    public double SendInterval { get; set; } = 1.0 / 30;
    public long Sent { get; private set; }
    public long Received { get; private set; }
    /// <summary>Packets that arrived on the port but were not ScreamSim's, or were damaged.</summary>
    public long Unreadable { get; private set; }
    /// <summary>Packets from a ScreamSim that speaks a different version of this protocol.</summary>
    public long WrongVersion { get; private set; }
    /// <summary>Why the host turned this computer away, when it did.</summary>
    public string? Refused { get; private set; }
    /// <summary>The last socket error, for the connection readout.</summary>
    public string? SocketError { get; private set; }

    public double Now => _watch.Elapsed.TotalSeconds;
    public IReadOnlyCollection<MatchPeer> Peers => _peers.Values;

    /// <summary>On a client: the host's match state, or null before the first one arrives.</summary>
    public MatchClock? Clock { get; private set; }
    /// <summary>On a client: seconds since the host was last heard. Zero on the host.</summary>
    public double HostSilence => IsHost ? 0 : Now - _hostHeard;
    /// <summary>On a client: true while the host is being heard. Always true on the host.</summary>
    public bool Connected => IsHost || HostSilence < LostAfter;
    /// <summary>On a client: true once the host has answered at all.</summary>
    public bool EverConnected => IsHost || !double.IsNegativeInfinity(_hostHeard);
    /// <summary>On a client: round trip to the host in milliseconds, or -1 before it is known.</summary>
    public double HostReplyMs { get; private set; } = -1;

    // Game pieces and score

    /// <summary>True in the step in which states were sent: the moment to send pieces too.</summary>
    public bool Due { get; private set; }
    /// <summary>Counts up each time the host puts the field's pieces back. Reports from before the last time are thrown away.</summary>
    public byte Stage { get; private set; }
    /// <summary>Counts up each time the host resets the score.</summary>
    public byte ScoreEpoch { get; private set; }
    /// <summary>On a client: the score as the host adds it up.</summary>
    public int BlueTotal { get; private set; }
    public int RedTotal { get; private set; }
    /// <summary>On a client: true once the host has said which pieces this computer simulates.</summary>
    public bool OwnedKnown { get; private set; }
    /// <summary>On a client: the pieces the host has given this computer to simulate.</summary>
    public HashSet<uint> Owned { get; } = [];
    /// <summary>Piece reports that have arrived. Whoever reads them clears the list.</summary>
    public List<PieceReport> PieceInbox { get; } = [];

    /// <summary>
    /// Tell the others about the pieces this computer is simulating, and what it has counted into
    /// each hub. From the host, <paramref name="stage"/> and <paramref name="scoreEpoch"/> set the
    /// match's own; from a client they say which staging and score reset the report belongs to.
    /// </summary>
    public void SendPieces(byte stage, byte scoreEpoch, int blue, int red, IReadOnlyList<PieceState> pieces)
    {
        if (IsHost) { Stage = stage; ScoreEpoch = scoreEpoch; }
        for (int start = 0; start == 0 || start < pieces.Count; start += PiecesPerPacket)
        {
            byte[] packet = EncodePieces(Id, stage, scoreEpoch, blue, red, pieces, start, Math.Min(PiecesPerPacket, pieces.Count - start));
            if (!IsHost) Send(packet, _host!);
            else foreach (var peer in _peers.Values) if (peer.Address != null) Send(packet, peer.Address);
        }
    }

    /// <summary>From the host: tell each computer which pieces are its own to simulate (in number order), and the score.</summary>
    public void SendOwned(int blueTotal, int redTotal, IReadOnlyDictionary<uint, List<uint>> byRobot)
    {
        if (!IsHost) return;
        foreach (var peer in _peers.Values)
        {
            if (peer.Address == null) continue;
            var ids = byRobot.GetValueOrDefault(peer.Id) ?? [];
            // Each packet stands alone: "between these two numbers, exactly these are yours".
            uint from = 0;
            for (int start = 0; start == 0 || start < ids.Count; start += OwnedPerPacket)
            {
                int count = Math.Min(OwnedPerPacket, ids.Count - start);
                uint to = start + count >= ids.Count ? uint.MaxValue : ids[start + count] - 1;
                var stream = new MemoryStream(32 + count * 4);
                var w = Begin(stream, TypeOwned);
                w.Write(Stage); w.Write(ScoreEpoch); w.Write((ushort)Math.Clamp(blueTotal, 0, ushort.MaxValue)); w.Write((ushort)Math.Clamp(redTotal, 0, ushort.MaxValue));
                w.Write(from); w.Write(to); w.Write((ushort)count);
                for (int i = 0; i < count; i++) w.Write(ids[start + i]);
                Send(stream.ToArray(), peer.Address);
                from = to + 1;
            }
        }
    }

    private static short Fit(double value, double unit) => (short)Math.Clamp(Math.Round(value / unit), short.MinValue, short.MaxValue);

    /// <summary>Positions to the millimetre, speeds to the millimetre a second, spin to a hundredth of a radian a second.</summary>
    public static byte[] EncodePieces(uint sender, byte stage, byte scoreEpoch, int blue, int red, IReadOnlyList<PieceState> pieces, int start, int count)
    {
        count = Math.Max(count, 0);
        var stream = new MemoryStream(20 + count * 23);
        var w = Begin(stream, TypePieces);
        w.Write(sender); w.Write(stage); w.Write(scoreEpoch);
        w.Write((ushort)Math.Clamp(blue, 0, ushort.MaxValue)); w.Write((ushort)Math.Clamp(red, 0, ushort.MaxValue));
        w.Write((byte)count);
        for (int i = start; i < start + count; i++)
        {
            var p = pieces[i];
            w.Write(p.Id);
            w.Write((byte)((p.Carried ? 1 : 0) | (p.Hidden ? 2 : 0) | (p.Resting ? 4 : 0) | (p.Gone ? 8 : 0)));
            w.Write(Fit(p.Position.X, 0.001)); w.Write(Fit(p.Position.Y, 0.001)); w.Write(Fit(p.Position.Z, 0.001));
            w.Write(Fit(p.Velocity.X, 0.001)); w.Write(Fit(p.Velocity.Y, 0.001)); w.Write(Fit(p.Velocity.Z, 0.001));
            w.Write(Fit(p.Spin.X, 0.01)); w.Write(Fit(p.Spin.Y, 0.01)); w.Write(Fit(p.Spin.Z, 0.01));
        }
        return stream.ToArray();
    }

    private static PieceState ReadPiece(BinaryReader r)
    {
        var p = new PieceState { Id = r.ReadUInt32() };
        byte flags = r.ReadByte();
        p.Carried = (flags & 1) != 0; p.Hidden = (flags & 2) != 0; p.Resting = (flags & 4) != 0; p.Gone = (flags & 8) != 0;
        p.Position = new Vec3(r.ReadInt16() * 0.001, r.ReadInt16() * 0.001, r.ReadInt16() * 0.001);
        p.Velocity = new Vec3(r.ReadInt16() * 0.001, r.ReadInt16() * 0.001, r.ReadInt16() * 0.001);
        p.Spin = new Vec3(r.ReadInt16() * 0.01, r.ReadInt16() * 0.01, r.ReadInt16() * 0.01);
        return p;
    }

    /// <summary>Read a pieces packet whole, header included. Null if it is not one.</summary>
    public static PieceState[]? DecodePieces(byte[] packet)
    {
        if (packet.Length < 6 || !packet.AsSpan(0, 4).SequenceEqual(Magic) || packet[4] != Version || packet[5] != TypePieces) return null;
        using var r = new BinaryReader(new MemoryStream(packet, 6, packet.Length - 6), Encoding.UTF8);
        try
        {
            r.ReadUInt32(); r.ReadByte(); r.ReadByte(); r.ReadUInt16(); r.ReadUInt16();
            var pieces = new PieceState[r.ReadByte()];
            for (int i = 0; i < pieces.Length; i++) pieces[i] = ReadPiece(r);
            return pieces;
        }
        catch (EndOfStreamException) { return null; }
    }

    private MatchNode(bool host, UdpClient socket, int port, IPEndPoint? hostAddress, string hostText)
    {
        IsHost = host;
        _socket = socket;
        Port = port;
        _host = hostAddress;
        HostAddress = hostText;
        _socket.Client.Blocking = false;
        // Windows reports "nobody is listening there" for one UDP packet as an error on the next read. That is not an error here.
        if (OperatingSystem.IsWindows())
            try { _socket.Client.IOControl(unchecked((int)0x9800000C), [0, 0, 0, 0], null); } catch (SocketException) { }
    }

    /// <summary>Start a match others can join. Throws SocketException when the port is already taken.</summary>
    public static MatchNode Host(int port = DefaultPort)
    {
        var socket = new UdpClient(AddressFamily.InterNetwork);
        socket.Client.ExclusiveAddressUse = true;
        socket.Client.Bind(new IPEndPoint(IPAddress.Any, port));
        return new MatchNode(true, socket, ((IPEndPoint)socket.Client.LocalEndPoint!).Port, null, "");
    }

    /// <summary>Join the match hosted at an address: "192.168.1.20", "192.168.1.20:5820" or a computer name.</summary>
    public static MatchNode Join(string address, int port = DefaultPort)
    {
        address = address.Trim();
        int colon = address.LastIndexOf(':');
        if (colon > 0 && int.TryParse(address[(colon + 1)..], out int given)) { port = given; address = address[..colon]; }
        if (!IPAddress.TryParse(address, out var ip))
            ip = Dns.GetHostAddresses(address).FirstOrDefault(a => a.AddressFamily == AddressFamily.InterNetwork)
                ?? throw new SocketException((int)System.Net.Sockets.SocketError.HostNotFound);
        var socket = new UdpClient(AddressFamily.InterNetwork);
        socket.Client.Bind(new IPEndPoint(IPAddress.Any, 0));
        return new MatchNode(false, socket, port, new IPEndPoint(ip, port), address);
    }

    /// <summary>
    /// Read whatever has arrived, and send this computer's robot (and, from the host, the match
    /// clock) if it is time to. Call it every physics step.
    /// </summary>
    public void Step(PlayerState mine, MatchClock? clock)
    {
        mine.Id = Id;
        mine.Host = IsHost;
        _mine = mine;
        Receive();
        double now = Now;
        foreach (uint gone in _peers.Values.Where(p => now - p.Heard > GoneAfter).Select(p => p.Id).ToArray()) _peers.Remove(gone);
        Due = now >= _nextSend;
        if (!Due) return;
        _nextSend = now + SendInterval;
        mine.Seq = ++_seq;

        if (!IsHost)
        {
            mine.SentMs = Ms(now);
            mine.EchoMs = _hostSentMs;
            mine.HeldMs = Held(now - _hostSentAt);
            Send(Encode(mine), _host!);
            return;
        }
        // The host: its own robot and the clock to everyone. Other robots were passed on as they arrived.
        mine.SentMs = mine.EchoMs = 0;
        mine.HeldMs = 0;
        byte[] state = Encode(mine);
        foreach (var peer in _peers.Values)
        {
            if (peer.Address == null) continue;
            Send(state, peer.Address);
            if (clock != null) Send(Encode(clock, Ms(now), peer.TheirSentMs, Held(now - peer.TheirSentAt)), peer.Address);
        }
    }

    private static uint Ms(double seconds) => (uint)(long)(seconds * 1000);
    private static ushort Held(double seconds) => (ushort)Math.Clamp(seconds * 1000, 0, ushort.MaxValue);

    private void Send(byte[] packet, IPEndPoint to)
    {
        try { _socket.Send(packet, packet.Length, to); Sent++; }
        catch (SocketException e) { SocketError = e.SocketErrorCode.ToString(); }
    }

    private void Receive()
    {
        for (int guard = 0; guard < 500; guard++)
        {
            byte[] packet;
            IPEndPoint from = new(IPAddress.Any, 0);
            try
            {
                if (_socket.Available <= 0) return;
                packet = _socket.Receive(ref from);
            }
            catch (SocketException e)
            {
                if (e.SocketErrorCode is System.Net.Sockets.SocketError.WouldBlock) return;
                if (e.SocketErrorCode is not System.Net.Sockets.SocketError.ConnectionReset) SocketError = e.SocketErrorCode.ToString();
                continue;
            }
            catch (ObjectDisposedException) { return; }
            try { Handle(packet, from); }
            catch (Exception e) when (e is EndOfStreamException or ArgumentException or IOException) { Unreadable++; }
        }
    }

    private void Handle(byte[] packet, IPEndPoint from)
    {
        if (packet.Length < 6 || !packet.AsSpan(0, 4).SequenceEqual(Magic)) { Unreadable++; return; }
        byte version = packet[4], type = packet[5];
        if (version != Version)
        {
            WrongVersion++;
            if (IsHost && type is TypeState) Send(Refusal(1), from);
            else if (IsHost && type is TypeProbe) Send(ProbeReply(), from);     // still answer, so the other side can say what is wrong
            else if (!IsHost && from.Equals(_host)) Refused = $"The host runs a different version of ScreamSim (match version {version}, this one is {Version}). Update both to the same release.";
            return;
        }
        Received++;
        double now = Now;
        using var reader = new BinaryReader(new MemoryStream(packet, 6, packet.Length - 6), Encoding.UTF8);
        switch (type)
        {
            case TypeState:
            {
                var state = DecodeState(reader);
                if (state.Id == Id) return;
                if (!IsHost && !from.Equals(_host)) return;     // a client listens only to its host
                if (!_peers.TryGetValue(state.Id, out var peer))
                {
                    if (IsHost && _peers.Count >= MostPlayers - 1) { Send(Refusal(2), from); return; }
                    _peers[state.Id] = peer = new MatchPeer { Id = state.Id, State = state, StateAt = now };
                }
                else if ((int)(state.Seq - peer.State.Seq) > 0) { peer.State = state; peer.StateAt = now; }
                else if ((int)(state.Seq - peer.State.Seq) < -300) { peer.State = state; peer.StateAt = now; }   // it restarted its count
                peer.Heard = now;
                peer.Packets++;
                if (!IsHost) { _hostHeard = now; Refused = null; return; }
                peer.Address = from;
                peer.TheirSentMs = state.SentMs;
                peer.TheirSentAt = now;
                if (state.EchoMs != 0) peer.ReplyMs = Smooth(peer.ReplyMs, Ms(now) - state.EchoMs - state.HeldMs);
                // Pass it straight on, so the others see this robot one network hop later and no more.
                foreach (var other in _peers.Values)
                    if (other.Id != state.Id && other.Address != null) Send(packet, other.Address);
                break;
            }
            case TypeClock when !IsHost && from.Equals(_host):
            {
                Clock = new MatchClock(reader.ReadBoolean(), reader.ReadByte(), reader.ReadBoolean(), reader.ReadBoolean(), reader.ReadBoolean(), reader.ReadDouble());
                uint sent = reader.ReadUInt32(), echo = reader.ReadUInt32();
                ushort held = reader.ReadUInt16();
                _clockAt = _hostHeard = now;
                _hostSentMs = sent;
                _hostSentAt = now;
                Refused = null;
                if (echo != 0) HostReplyMs = Smooth(HostReplyMs, Ms(now) - echo - held);
                break;
            }
            case TypeProbe when IsHost:
                Send(ProbeReply(), from);
                break;
            case TypePieces:
            {
                uint sender = reader.ReadUInt32();
                if (sender == Id) return;
                _peers.TryGetValue(sender, out var peer);
                if (IsHost ? peer?.Address == null || !from.Equals(peer.Address) : !from.Equals(_host)) return;
                byte stage = reader.ReadByte(), epoch = reader.ReadByte();
                int blue = reader.ReadUInt16(), red = reader.ReadUInt16();
                if (peer != null) { peer.ScoredBlue = blue; peer.ScoredRed = red; peer.ScoreEpoch = epoch; }
                if (stage != Stage) return;         // from before the field was last put back
                int count = reader.ReadByte();
                if (PieceInbox.Count > 20000) PieceInbox.Clear();       // nobody is reading them
                for (int i = 0; i < count; i++) PieceInbox.Add(new PieceReport(sender, ReadPiece(reader)));
                if (IsHost)
                    foreach (var other in _peers.Values)
                        if (other.Id != sender && other.Address != null) Send(packet, other.Address);
                break;
            }
            case TypeOwned when !IsHost && from.Equals(_host):
            {
                Stage = reader.ReadByte(); ScoreEpoch = reader.ReadByte();
                BlueTotal = reader.ReadUInt16(); RedTotal = reader.ReadUInt16();
                uint low = reader.ReadUInt32(), high = reader.ReadUInt32();
                int count = reader.ReadUInt16();
                Owned.RemoveWhere(id => id >= low && id <= high);
                for (int i = 0; i < count; i++) Owned.Add(reader.ReadUInt32());
                OwnedKnown = true;
                break;
            }
            case TypeRefuse when !IsHost && from.Equals(_host):
                Refused = reader.ReadByte() == 2 ? $"That match is full ({MostPlayers} robots)." : "The host runs a different version of ScreamSim. Update both to the same release.";
                break;
            case TypeBye:
            {
                uint id = reader.ReadUInt32();
                if (!IsHost && !from.Equals(_host)) return;
                if (_peers.Remove(id, out var left) && IsHost)
                    foreach (var other in _peers.Values) if (other.Address != null) Send(packet, other.Address);
                _ = left;
                break;
            }
        }
    }

    private static double Smooth(double was, double sample)
    {
        if (sample < 0 || sample > 60000) return was;       // a clock that wrapped or a stale echo
        return was < 0 ? sample : was + (sample - was) * 0.2;
    }

    /// <summary>On a client: seconds since the match clock last arrived.</summary>
    public double ClockAge => Now - _clockAt;

    // ---------------------------------------------------------------------------------------------
    // Packets

    private static BinaryWriter Begin(MemoryStream stream, byte type)
    {
        var writer = new BinaryWriter(stream, Encoding.UTF8);
        writer.Write(Magic);
        writer.Write(Version);
        writer.Write(type);
        return writer;
    }

    private static string Short(string text) => text.Length > 40 ? text[..40] : text;

    private static void Write(BinaryWriter w, Vec3 v) { w.Write((float)v.X); w.Write((float)v.Y); w.Write((float)v.Z); }
    private static Vec3 ReadVec(BinaryReader r) => new(r.ReadSingle(), r.ReadSingle(), r.ReadSingle());

    public static byte[] Encode(PlayerState s)
    {
        var stream = new MemoryStream(256);
        var w = Begin(stream, TypeState);
        w.Write(s.Id); w.Write(s.Seq);
        w.Write(s.SentMs); w.Write(s.EchoMs); w.Write(s.HeldMs);
        w.Write(Short(s.Name)); w.Write(Short(s.Robot));
        w.Write((byte)((s.Red ? 1 : 0) | (s.CodeConnected ? 2 : 0) | (s.Host ? 4 : 0) | ((s.Station & 3) << 4)));
        Write(w, s.SizeM); Write(w, s.Position);
        w.Write(s.Qx); w.Write(s.Qy); w.Write(s.Qz); w.Write(s.Qw);
        Write(w, s.Velocity); Write(w, s.Spin); w.Write(s.MassKg);
        int joints = Math.Min(s.Joints.Length, 40);
        w.Write((byte)joints);
        for (int i = 0; i < joints; i++) { w.Write(Short(s.Joints[i].Body)); w.Write((float)s.Joints[i].Position); }
        return stream.ToArray();
    }

    /// <summary>Read a state packet whole, header included. Null if it is not one.</summary>
    public static PlayerState? Decode(byte[] packet)
    {
        if (packet.Length < 6 || !packet.AsSpan(0, 4).SequenceEqual(Magic) || packet[4] != Version || packet[5] != TypeState) return null;
        using var reader = new BinaryReader(new MemoryStream(packet, 6, packet.Length - 6), Encoding.UTF8);
        try { return DecodeState(reader); } catch (Exception e) when (e is EndOfStreamException or ArgumentException) { return null; }
    }

    private static PlayerState DecodeState(BinaryReader r)
    {
        var s = new PlayerState { Id = r.ReadUInt32(), Seq = r.ReadUInt32(), SentMs = r.ReadUInt32(), EchoMs = r.ReadUInt32(), HeldMs = r.ReadUInt16(), Name = r.ReadString(), Robot = r.ReadString() };
        byte flags = r.ReadByte();
        s.Red = (flags & 1) != 0;
        s.CodeConnected = (flags & 2) != 0;
        s.Host = (flags & 4) != 0;
        s.Station = (byte)((flags >> 4) & 3);
        s.SizeM = ReadVec(r); s.Position = ReadVec(r);
        s.Qx = r.ReadSingle(); s.Qy = r.ReadSingle(); s.Qz = r.ReadSingle(); s.Qw = r.ReadSingle();
        s.Velocity = ReadVec(r); s.Spin = ReadVec(r); s.MassKg = r.ReadSingle();
        int joints = r.ReadByte();
        s.Joints = new (string, double)[joints];
        for (int i = 0; i < joints; i++) s.Joints[i] = (r.ReadString(), r.ReadSingle());
        // Numbers that are not numbers would poison the physics of whoever draws this robot.
        foreach (double v in new[] { s.Position.X, s.Position.Y, s.Position.Z, s.Velocity.X, s.Velocity.Y, s.Velocity.Z, s.Spin.X, s.Spin.Y, s.Spin.Z, s.SizeM.X, s.SizeM.Y, s.SizeM.Z, s.Qx, s.Qy, s.Qz, s.Qw, s.MassKg })
            if (!double.IsFinite(v)) throw new ArgumentException("not a finite number");
        return s;
    }

    private static byte[] Encode(MatchClock c, uint sentMs, uint echoMs, ushort heldMs)
    {
        var stream = new MemoryStream(32);
        var w = Begin(stream, TypeClock);
        w.Write(c.Enabled); w.Write((byte)c.Mode); w.Write(c.Practice); w.Write(c.Between); w.Write(c.PeriodOver); w.Write(c.PeriodTime);
        w.Write(sentMs); w.Write(echoMs); w.Write(heldMs);
        return stream.ToArray();
    }

    private byte[] ProbeReply()
    {
        var stream = new MemoryStream(64);
        var w = Begin(stream, TypeProbeReply);
        w.Write(Short(_mine?.Name ?? "")); w.Write(Short(_mine?.Robot ?? "")); w.Write((byte)(_peers.Count + 1));
        return stream.ToArray();
    }

    private static byte[] Refusal(byte reason)
    {
        var stream = new MemoryStream(8);
        Begin(stream, TypeRefuse).Write(reason);
        return stream.ToArray();
    }

    private byte[] Bye()
    {
        var stream = new MemoryStream(12);
        Begin(stream, TypeBye).Write(Id);
        return stream.ToArray();
    }

    public void Dispose()
    {
        try
        {
            byte[] bye = Bye();
            if (IsHost) { foreach (var peer in _peers.Values) if (peer.Address != null) Send(bye, peer.Address); }
            else if (_host != null) Send(bye, _host);
        }
        catch (ObjectDisposedException) { }
        _socket.Dispose();
    }

    // ---------------------------------------------------------------------------------------------
    // Finding matches

    /// <summary>
    /// Asks every computer on the local network, and this one, whether it is hosting a match.
    /// Answers come in over the next moments: call <see cref="Finder.Poll"/> to collect them.
    /// </summary>
    public sealed class Finder : IDisposable
    {
        private readonly UdpClient _socket = new(AddressFamily.InterNetwork);
        private readonly List<FoundMatch> _found = [];
        private readonly HashSet<IPAddress> _own = [];
        public IReadOnlyList<FoundMatch> Found => _found;
        public int Asked { get; }

        public Finder(int port = DefaultPort)
        {
            _socket.Client.Bind(new IPEndPoint(IPAddress.Any, 0));
            _socket.Client.Blocking = false;
            _socket.EnableBroadcast = true;
            if (OperatingSystem.IsWindows())
                try { _socket.Client.IOControl(unchecked((int)0x9800000C), [0, 0, 0, 0], null); } catch (SocketException) { }
            var stream = new MemoryStream(8);
            Begin(stream, TypeProbe);
            byte[] probe = stream.ToArray();
            foreach (var address in BroadcastAddresses().Append(IPAddress.Loopback).Append(IPAddress.Broadcast).Distinct())
            {
                try { _socket.Send(probe, probe.Length, new IPEndPoint(address, port)); Asked++; }
                catch (SocketException) { }
            }
        }

        /// <summary>The "everyone on this network" address of each network this computer is on.</summary>
        private IEnumerable<IPAddress> BroadcastAddresses()
        {
            NetworkInterface[] all;
            try { all = NetworkInterface.GetAllNetworkInterfaces(); } catch (NetworkInformationException) { yield break; }
            foreach (var nic in all)
            {
                if (nic.OperationalStatus != OperationalStatus.Up || nic.NetworkInterfaceType == NetworkInterfaceType.Loopback) continue;
                foreach (var a in nic.GetIPProperties().UnicastAddresses)
                {
                    if (a.Address.AddressFamily != AddressFamily.InterNetwork) continue;
                    _own.Add(a.Address);
                    byte[] ip = a.Address.GetAddressBytes(), mask = a.IPv4Mask.GetAddressBytes();
                    if (mask.All(b => b == 0)) continue;
                    yield return new IPAddress([.. ip.Select((b, i) => (byte)(b | ~mask[i]))]);
                }
            }
        }

        public IReadOnlyList<FoundMatch> Poll()
        {
            for (int guard = 0; guard < 100; guard++)
            {
                try
                {
                    if (_socket.Available <= 0) break;
                    IPEndPoint from = new(IPAddress.Any, 0);
                    byte[] packet = _socket.Receive(ref from);
                    if (packet.Length < 6 || !packet.AsSpan(0, 4).SequenceEqual(Magic) || packet[5] != TypeProbeReply) continue;
                    string address = from.Address.ToString();
                    // A match on this computer answers twice, once from each address it was asked at. It is listed once, as this computer.
                    if (_own.Contains(from.Address)) continue;
                    if (_found.Any(f => f.Address == address && f.Port == from.Port)) continue;
                    bool same = packet[4] == Version;
                    string name = "", robot = "";
                    int players = 0;
                    if (same)
                    {
                        using var r = new BinaryReader(new MemoryStream(packet, 6, packet.Length - 6), Encoding.UTF8);
                        name = r.ReadString(); robot = r.ReadString(); players = r.ReadByte();
                    }
                    _found.Add(new FoundMatch(address, from.Port, name, robot, players, same));
                }
                catch (SocketException) { break; }
                catch (EndOfStreamException) { }
            }
            return _found;
        }

        public void Dispose() => _socket.Dispose();
    }
}
