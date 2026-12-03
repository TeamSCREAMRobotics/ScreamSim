using System.Collections.Concurrent;
using System.Diagnostics;
using System.Net.WebSockets;
using System.Text;
using System.Text.Json;

namespace ScreamSim.Core.Net;

/// <summary>A value received from the server.</summary>
public sealed record NtValue(string Topic, string Type, object? Value, long ServerTimeUs, long Serial)
{
    public double[] AsDoubleArray() => Value switch
    {
        object?[] a => System.Array.ConvertAll(a, ToDouble),
        _ => [],
    };

    public string[] AsStringArray() => Value is object?[] a ? System.Array.ConvertAll(a, o => o as string ?? "") : [];
    public double AsDouble() => ToDouble(Value);
    public string AsString() => Value as string ?? "";

    private static double ToDouble(object? o) => o switch { double d => d, long l => l, bool b => b ? 1 : 0, _ => 0 };
}

/// <summary>
/// Minimal NetworkTables 4 client: publish, subscribe, time sync, automatic reconnect. It speaks the
/// wire protocol directly (WebSocket text frames of JSON control messages, binary frames of
/// MessagePack values), so there are no native libraries to ship and nothing tied to a WPILib year.
/// </summary>
public sealed class Nt4Client : IDisposable
{
    private static readonly Dictionary<string, int> TypeCodes = new()
    {
        ["boolean"] = 0, ["double"] = 1, ["int"] = 2, ["float"] = 3, ["string"] = 4,
        ["boolean[]"] = 16, ["double[]"] = 17, ["int[]"] = 18, ["float[]"] = 19, ["string[]"] = 20,
    };

    private sealed class Publication(int uid, string name, string type)
    {
        public readonly int Uid = uid;
        public readonly string Name = name, Type = type;
        public object? Last;
    }

    private sealed record Subscription(int Uid, string[] Topics, bool Prefix, double Periodic, bool All);

    private readonly Uri _uri;
    private readonly object _sendLock = new();
    private readonly List<Publication> _pubs = [];
    private readonly List<Subscription> _subs = [];
    private readonly ConcurrentDictionary<long, (string Name, string Type)> _announced = new();
    private readonly ConcurrentDictionary<string, NtValue> _values = new(StringComparer.Ordinal);
    private readonly MsgPackWriter _writer = new();
    private readonly CancellationTokenSource _stop = new();
    private readonly Stopwatch _clock = Stopwatch.StartNew();
    private ClientWebSocket? _ws;
    private Task? _loop;
    private long _offsetUs;          // server time minus local time
    private long _lastSyncUs = long.MinValue;
    private long _serial;
    private int _nextUid = 1;

    public bool Connected { get; private set; }
    /// <summary>Round-trip time to the server from the last time sync, microseconds.</summary>
    public long RoundTripUs { get; private set; }
    /// <summary>Raised on the receive thread for every value that arrives.</summary>
    public event Action<NtValue>? ValueReceived;

    public Nt4Client(string clientName, string host = "127.0.0.1", int port = 5810)
    {
        _uri = new Uri($"ws://{host}:{port}/nt/{Uri.EscapeDataString(clientName)}");
    }

    public void Start() => _loop ??= Task.Run(() => RunAsync(_stop.Token));

    /// <summary>Declare a topic this client writes. Returns a handle for the Set methods.</summary>
    public int Publish(string name, string type)
    {
        if (!TypeCodes.ContainsKey(type)) throw new ArgumentException($"Unsupported NT type '{type}'.");
        lock (_sendLock)
        {
            var p = new Publication(_nextUid++, name, type);
            _pubs.Add(p);
            if (Connected) SendText(PublishMessage(p));
            return p.Uid;
        }
    }

    /// <param name="periodic">How often the server may send updates, seconds. The server's floor is about 5 ms.</param>
    /// <param name="all">Deliver every value, not only the newest per period.</param>
    public void Subscribe(string[] topics, bool prefix = false, double periodic = 0.005, bool all = false)
    {
        lock (_sendLock)
        {
            var s = new Subscription(_nextUid++, topics, prefix, periodic, all);
            _subs.Add(s);
            if (Connected) SendText(SubscribeMessage(s));
        }
    }

    public void Set(int handle, double[] value) => SetValue(handle, value);
    public void Set(int handle, string[] value) => SetValue(handle, value);
    public void Set(int handle, double value) => SetValue(handle, value);
    public void Set(int handle, string value) => SetValue(handle, value);
    public void Set(int handle, bool value) => SetValue(handle, value);

    /// <summary>The newest value received for a topic, if any.</summary>
    public NtValue? Get(string topic) => _values.TryGetValue(topic, out var v) ? v : null;

    private long LocalUs => _clock.ElapsedTicks * 1_000_000 / Stopwatch.Frequency;

    private void SetValue(int handle, object value)
    {
        lock (_sendLock)
        {
            var p = _pubs.Find(x => x.Uid == handle) ?? throw new ArgumentException("Unknown publish handle.");
            p.Last = value;
            if (!Connected) return;
            try
            {
                _writer.Reset();
                if (LocalUs - _lastSyncUs > 2_000_000) WriteTimeSync();
                WriteValue(p);
                SendBinary();
            }
            catch (Exception e) when (e is WebSocketException or InvalidOperationException or OperationCanceledException or IOException)
            {
                Connected = false;
            }
        }
    }

    private void WriteTimeSync()
    {
        _lastSyncUs = LocalUs;
        _writer.ArrayHeader(4);
        _writer.Int(-1);
        _writer.Int(0);
        _writer.Int(2);
        _writer.Int(_lastSyncUs);
    }

    private void WriteValue(Publication p)
    {
        _writer.ArrayHeader(4);
        _writer.Int(p.Uid);
        _writer.Int(LocalUs + _offsetUs);
        _writer.Int(TypeCodes[p.Type]);
        switch (p.Last)
        {
            case double d: _writer.Double(d); break;
            case bool b: _writer.Bool(b); break;
            case string s: _writer.String(s); break;
            case double[] a:
                _writer.ArrayHeader(a.Length);
                foreach (double d in a) _writer.Double(d);
                break;
            case string[] a:
                _writer.ArrayHeader(a.Length);
                foreach (string s in a) _writer.String(s);
                break;
            default: throw new InvalidOperationException("Unsupported value type.");
        }
    }

    private void SendBinary() =>
        _ws!.SendAsync(_writer.Written, WebSocketMessageType.Binary, true, _stop.Token).AsTask().GetAwaiter().GetResult();

    private void SendText(string json) =>
        _ws!.SendAsync(new ArraySegment<byte>(Encoding.UTF8.GetBytes(json)), WebSocketMessageType.Text, true, _stop.Token).GetAwaiter().GetResult();

    private static string PublishMessage(Publication p) => JsonSerializer.Serialize(new object[]
    {
        new { method = "publish", @params = new { name = p.Name, pubuid = p.Uid, type = p.Type, properties = new { } } },
    });

    private static string SubscribeMessage(Subscription s) => JsonSerializer.Serialize(new object[]
    {
        new { method = "subscribe", @params = new { topics = s.Topics, subuid = s.Uid, options = new { prefix = s.Prefix, periodic = s.Periodic, all = s.All } } },
    });

    private async Task RunAsync(CancellationToken ct)
    {
        var buffer = new byte[1 << 16];
        using var message = new MemoryStream();
        while (!ct.IsCancellationRequested)
        {
            var ws = new ClientWebSocket();
            ws.Options.AddSubProtocol("v4.1.networktables.first.wpi.edu");
            ws.Options.AddSubProtocol("networktables.first.wpi.edu");
            try
            {
                await ws.ConnectAsync(_uri, ct);
                lock (_sendLock)
                {
                    _ws = ws;
                    _announced.Clear();
                    _writer.Reset();
                    WriteTimeSync();
                    SendBinary();
                    foreach (var p in _pubs) SendText(PublishMessage(p));
                    foreach (var s in _subs) SendText(SubscribeMessage(s));
                    Connected = true;
                    // Replay what was set while offline, so the server has current values.
                    _writer.Reset();
                    foreach (var p in _pubs.Where(p => p.Last != null)) WriteValue(p);
                    if (_writer.Length > 0) SendBinary();
                }

                while (ws.State == WebSocketState.Open && Connected)
                {
                    message.SetLength(0);
                    WebSocketReceiveResult r;
                    do
                    {
                        r = await ws.ReceiveAsync(new ArraySegment<byte>(buffer), ct);
                        message.Write(buffer, 0, r.Count);
                    } while (!r.EndOfMessage);
                    if (r.MessageType == WebSocketMessageType.Close) break;
                    var data = message.GetBuffer().AsMemory(0, (int)message.Length);
                    if (r.MessageType == WebSocketMessageType.Text) HandleText(data);
                    else HandleBinary(data.Span);
                }
            }
            catch (Exception e) when (e is WebSocketException or IOException or OperationCanceledException or InvalidOperationException or FormatException or JsonException)
            {
                // Fall through to reconnect.
            }
            finally
            {
                Connected = false;
                ws.Dispose();
            }
            try { await Task.Delay(250, ct); } catch (OperationCanceledException) { }
        }
    }

    private void HandleText(ReadOnlyMemory<byte> utf8)
    {
        using var doc = JsonDocument.Parse(utf8);
        foreach (var msg in doc.RootElement.EnumerateArray())
        {
            string method = msg.GetProperty("method").GetString() ?? "";
            var p = msg.GetProperty("params");
            if (method == "announce")
                _announced[p.GetProperty("id").GetInt64()] = (p.GetProperty("name").GetString() ?? "", p.GetProperty("type").GetString() ?? "");
            else if (method == "unannounce")
                _announced.TryRemove(p.GetProperty("id").GetInt64(), out _);
        }
    }

    private void HandleBinary(ReadOnlySpan<byte> data)
    {
        var reader = new MsgPackReader(data);
        while (!reader.AtEnd)
        {
            if (reader.Read() is not object?[] { Length: 4 } frame || frame[0] is not long id || frame[1] is not long time) continue;
            if (id == -1)
            {
                // Reply to a time sync: value is the local time we sent, time is the server's clock then.
                if (frame[3] is long sent)
                {
                    long now = LocalUs;
                    RoundTripUs = now - sent;
                    _offsetUs = time + RoundTripUs / 2 - now;
                }
                continue;
            }
            if (!_announced.TryGetValue(id, out var topic)) continue;
            var value = new NtValue(topic.Name, topic.Type, frame[3], time, Interlocked.Increment(ref _serial));
            _values[topic.Name] = value;
            ValueReceived?.Invoke(value);
        }
    }

    public void Dispose()
    {
        _stop.Cancel();
        try { _loop?.Wait(1000); } catch (AggregateException) { }
        _stop.Dispose();
    }
}
