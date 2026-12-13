using System.Net;
using System.Net.Sockets;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Shared;

namespace ScreamSim.Core.Tests;

/// <summary>Shared matches, over this computer's loopback address: no network is needed and none can get in the way.</summary>
public class MatchTests
{
    private static PlayerState Robot(string name, double x) => new()
    {
        Name = name, Robot = "4766-2026", SizeM = new Vec3(0.9, 0.9, 0.5), Position = new Vec3(x, 2, 0),
        Velocity = new Vec3(1, 0, 0), Joints = [("intake", 0.5), ("climber", 0.1)],
    };

    /// <summary>Step every node until the condition holds, for at most two seconds.</summary>
    private static void Until(Func<bool> done, params (MatchNode Node, PlayerState State, MatchClock? Clock)[] nodes)
    {
        var limit = DateTime.UtcNow.AddSeconds(2);
        while (DateTime.UtcNow < limit)
        {
            foreach (var (node, state, clock) in nodes) node.Step(state, clock);
            if (done()) return;
            Thread.Sleep(2);
        }
        Assert.Fail("the nodes did not reach the expected state in two seconds");
    }

    private static MatchNode Fast(MatchNode node) { node.SendInterval = 0.005; return node; }

    [Fact]
    public void A_state_survives_the_wire()
    {
        var sent = Robot("Blue 1", 3.25);
        sent.Id = 77; sent.Seq = 9; sent.Red = true; sent.CodeConnected = true; sent.Host = true; sent.Station = 3;
        sent.Qx = 0.1f; sent.Qw = 0.99f; sent.Spin = new Vec3(0, 0, 2);
        var got = MatchNode.Decode(MatchNode.Encode(sent))!;
        Assert.Equal((77u, 9u, "Blue 1", "4766-2026", true, true, true), (got.Id, got.Seq, got.Name, got.Robot, got.Red, got.CodeConnected, got.Host));
        Assert.Equal(3, got.Station);
        Assert.Equal(3.25, got.Position.X, 5);
        Assert.Equal(2.0, got.Spin.Z, 5);
        Assert.Equal(0.1f, got.Qx);
        Assert.Equal([("intake", 0.5), ("climber", 0.1)], got.Joints.Select(j => (j.Body, Math.Round(j.Position, 5))));
    }

    [Fact]
    public void Damaged_packets_are_refused_not_believed()
    {
        byte[] packet = MatchNode.Encode(Robot("x", 1));
        Assert.Null(MatchNode.Decode(packet[..20]));
        Assert.Null(MatchNode.Decode([1, 2, 3]));
        var nan = Robot("x", double.NaN);
        Assert.Null(MatchNode.Decode(MatchNode.Encode(nan)));
    }

    [Fact]
    public void Everyone_sees_everyone_and_follows_the_hosts_clock()
    {
        using var host = Fast(MatchNode.Host(0));
        using var a = Fast(MatchNode.Join("127.0.0.1", host.Port));
        using var b = Fast(MatchNode.Join($"127.0.0.1:{host.Port}"));
        PlayerState hostBot = Robot("Host", 1), aBot = Robot("A", 2), bBot = Robot("B", 3);
        var clock = new MatchClock(true, 1, true, false, false, 12.5);

        Until(() => host.Peers.Count == 2 && a.Peers.Count == 2 && b.Peers.Count == 2 && a.Clock != null && b.Clock != null && a.HostReplyMs >= 0 && host.Peers.All(p => p.ReplyMs >= 0),
            (host, hostBot, clock), (a, aBot, null), (b, bBot, null));

        Assert.Equal(["A", "B"], host.Peers.Select(p => p.State.Name).Order());
        Assert.Equal(["B", "Host"], a.Peers.Select(p => p.State.Name).Order());
        Assert.Equal(["A", "Host"], b.Peers.Select(p => p.State.Name).Order());
        Assert.True(a.Peers.Single(p => p.State.Name == "Host").State.Host);
        Assert.Equal(3.0, a.Peers.Single(p => p.State.Name == "B").State.Position.X, 5);
        Assert.Equal(clock, a.Clock);
        Assert.True(a.Connected);
        // On loopback a round trip is the time between two steps at most.
        Assert.InRange(a.HostReplyMs, 0, 200);

        // The robot moves: the others see the new place, not the old one.
        aBot.Position = new Vec3(5, 2, 0);
        Until(() => b.Peers.Any(p => p.State.Name == "A" && p.State.Position.X > 4.9), (host, hostBot, clock), (a, aBot, null), (b, bBot, null));
    }

    [Fact]
    public void Leaving_is_seen_at_once_and_silence_after_a_while()
    {
        using var host = Fast(MatchNode.Host(0));
        var a = Fast(MatchNode.Join("127.0.0.1", host.Port));
        using var b = Fast(MatchNode.Join("127.0.0.1", host.Port));
        PlayerState hostBot = Robot("Host", 1), aBot = Robot("A", 2), bBot = Robot("B", 3);
        Until(() => host.Peers.Count == 2 && b.Peers.Count == 2, (host, hostBot, null), (a, aBot, null), (b, bBot, null));
        a.Dispose();
        Until(() => host.Peers.Count == 1 && b.Peers.Count == 1, (host, hostBot, null), (b, bBot, null));
        Assert.Equal("B", host.Peers.Single().State.Name);
    }

    [Fact]
    public void A_client_knows_when_nobody_is_hosting()
    {
        // A port nothing listens on: find a free one by binding and letting go.
        int port;
        using (var probe = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0))) port = ((IPEndPoint)probe.Client.LocalEndPoint!).Port;
        using var a = Fast(MatchNode.Join("127.0.0.1", port));
        var bot = Robot("A", 2);
        for (int i = 0; i < 20; i++) { a.Step(bot, null); Thread.Sleep(2); }
        Assert.False(a.Connected);
        Assert.False(a.EverConnected);
        Assert.Null(a.Clock);
        Assert.True(a.Sent > 0);
        Assert.Equal(0, a.Received);
    }

    [Fact]
    public void A_different_version_is_told_so()
    {
        using var host = Fast(MatchNode.Host(0));
        using var a = Fast(MatchNode.Join("127.0.0.1", host.Port));
        using var raw = new UdpClient(new IPEndPoint(IPAddress.Loopback, 0));
        byte[] old = MatchNode.Encode(Robot("Old", 1));
        old[4] = 200;       // the version byte
        raw.Send(old, old.Length, new IPEndPoint(IPAddress.Loopback, host.Port));
        raw.Client.ReceiveTimeout = 2000;
        var bot = Robot("Host", 1);
        var limit = DateTime.UtcNow.AddSeconds(2);
        while (host.WrongVersion == 0 && DateTime.UtcNow < limit) { host.Step(bot, null); Thread.Sleep(2); }
        Assert.Equal(1, host.WrongVersion);
        Assert.Empty(host.Peers);
        IPEndPoint from = new(IPAddress.Any, 0);
        byte[] answer = raw.Receive(ref from);
        Assert.Equal((byte)5, answer[5]);      // a refusal
    }

    [Fact]
    public void A_match_on_this_computer_is_found()
    {
        using var host = Fast(MatchNode.Host(0));
        var bot = Robot("Practice field", 1);
        host.Step(bot, null);
        using var finder = new MatchNode.Finder(host.Port);
        var limit = DateTime.UtcNow.AddSeconds(2);
        while (finder.Poll().Count == 0 && DateTime.UtcNow < limit) { host.Step(bot, null); Thread.Sleep(2); }
        var found = Assert.Single(finder.Poll());
        Assert.Equal(("127.0.0.1", host.Port, "Practice field", "4766-2026", 1, true), (found.Address, found.Port, found.HostName, found.Robot, found.Players, found.SameVersion));
    }

    [Fact]
    public void Two_matches_cannot_share_a_port()
    {
        using var host = MatchNode.Host(0);
        Assert.Throws<SocketException>(() => MatchNode.Host(host.Port));
    }

    [Fact]
    public void A_piece_survives_the_wire()
    {
        var sent = new PieceState { Id = 0x12345678, Position = new Vec3(8.271, 4.034, 0.075), Velocity = new Vec3(-7.5, 0.25, 6), Spin = new Vec3(0, 120.5, -3), Carried = true, Resting = true };
        var got = MatchNode.DecodePieces(MatchNode.EncodePieces(5, 1, 1, 0, 0, [sent, sent], 1, 1))!.Single();
        Assert.Equal(sent.Id, got.Id);
        Assert.Equal((true, false, true, false), (got.Carried, got.Hidden, got.Resting, got.Gone));
        Assert.Equal(sent.Position.X, got.Position.X, 3);
        Assert.Equal(sent.Position.Z, got.Position.Z, 3);
        Assert.Equal(sent.Velocity.X, got.Velocity.X, 3);
        Assert.Equal(sent.Spin.Y, got.Spin.Y, 2);
        Assert.Null(MatchNode.DecodePieces(MatchNode.EncodePieces(5, 1, 1, 0, 0, [sent], 0, 1)[..15]));
    }

    [Fact]
    public void Pieces_owned_lists_and_scores_reach_everyone()
    {
        using var host = Fast(MatchNode.Host(0));
        using var a = Fast(MatchNode.Join("127.0.0.1", host.Port));
        using var b = Fast(MatchNode.Join("127.0.0.1", host.Port));
        PlayerState hostBot = Robot("Host", 1), aBot = Robot("A", 2), bBot = Robot("B", 3);
        Until(() => host.Peers.Count == 2 && a.Peers.Count == 2 && b.Peers.Count == 2, (host, hostBot, null), (a, aBot, null), (b, bBot, null));

        // More pieces than one packet holds, and more owned than one packet lists.
        var loose = Enumerable.Range(1, 130).Select(i => new PieceState { Id = (uint)i, Position = new Vec3(i * 0.1, 1, 0.075) }).ToList();
        var mine = new List<PieceState> { new() { Id = PieceState.FirstMadeBy(a.Id) | 1, Position = new Vec3(2, 2, 0.4), Carried = true } };
        var owned = new Dictionary<uint, List<uint>> { [a.Id] = [.. Enumerable.Range(1, 600).Select(i => (uint)i * 2)], [b.Id] = [7] };
        void Share()
        {
            if (host.Due) { host.SendPieces(4, 2, 1, 0, loose); host.SendOwned(3, 5, owned); }
            if (a.Due) a.SendPieces(a.Stage, a.ScoreEpoch, 2, 5, mine);
            if (b.Due) b.SendPieces(b.Stage, b.ScoreEpoch, 0, 0, []);
        }
        var limit = DateTime.UtcNow.AddSeconds(2);
        bool Done() => a.Owned.Count == 600 && b.Owned.SetEquals([7u]) && a.Stage == 4
            && host.PieceInbox.Any(r => r.From == a.Id) && b.PieceInbox.Any(r => r.From == a.Id) && b.PieceInbox.Count(r => r.From == host.Id) >= 130
            && host.Peers.Single(p => p.Id == a.Id).ScoredRed == 5;
        while (!Done())
        {
            Assert.True(DateTime.UtcNow < limit, "pieces did not get round in two seconds");
            host.Step(hostBot, null); a.Step(aBot, null); b.Step(bBot, null);
            Share();
            Thread.Sleep(2);
        }
        Assert.Contains(1200u, a.Owned);
        Assert.DoesNotContain(1201u, a.Owned);
        Assert.Equal((3, 5, (byte)2), (b.BlueTotal, b.RedTotal, b.ScoreEpoch));
        Assert.True(b.PieceInbox.First(r => r.From == a.Id).State.Carried);
        Assert.Equal(13.0, b.PieceInbox.First(r => r.From == host.Id && r.State.Id == 130).State.Position.X, 3);

        // The list shrinks: what is no longer listed is no longer owned.
        owned[a.Id] = [2, 1200];
        limit = DateTime.UtcNow.AddSeconds(2);
        while (a.Owned.Count != 2)
        {
            Assert.True(DateTime.UtcNow < limit, "the shorter list did not arrive");
            host.Step(hostBot, null); a.Step(aBot, null); b.Step(bBot, null);
            Share();
            Thread.Sleep(2);
        }
    }

    [Fact]
    public void The_nearest_robot_simulates_a_piece_and_does_not_lose_it_at_the_edge()
    {
        var owners = new PieceOwners();
        var robots = new List<(uint, Vec3)> { (10, new Vec3(2, 2, 0)), (20, new Vec3(6, 2, 0)) };
        void At(double x, bool carried = false) => owners.Update(robots, [(1u, new Vec3(x, 2, 0), carried)]);

        At(4);   Assert.Equal(0u, owners.Of(1));        // nobody near: the host has it
        At(2.9); Assert.Equal(10u, owners.Of(1));       // within reach of the first robot
        At(3.4); Assert.Equal(10u, owners.Of(1));       // drifting off, still its own
        At(3.6); Assert.Equal(0u, owners.Of(1));        // gone too far
        At(3.4); Assert.Equal(0u, owners.Of(1));        // and not picked up again until properly near
        At(5.2); Assert.Equal(20u, owners.Of(1));

        // Two robots side by side: the piece inside one stays with it, however near the other is.
        robots[0] = (10, new Vec3(5.2, 2, 0));
        At(5.3, carried: true); Assert.Equal(20u, owners.Of(1));
        At(5.3); Assert.Equal(10u, owners.Of(1));       // let go, and the other is clearly nearer
        robots.RemoveAt(0);
        At(5.3); Assert.Equal(20u, owners.Of(1));       // its robot left the match
        Assert.Equal([1u], owners.ByRobot()[20]);
    }
}
