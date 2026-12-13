using System;
using System.Collections.Generic;
using System.Linq;
using Godot;
using ScreamSim.Core.Geometry;
using ScreamSim.Core.Shared;

namespace ScreamSim.App;

/// <summary>
/// Game pieces and score in a shared match. Every computer has every piece and runs its physics,
/// but for each piece exactly one computer's version is the real one: the computer of the robot
/// that is near it (so a robot's intake, hopper and shots act on pieces with no delay), and the
/// host for pieces nobody is near. That computer reports the piece many times a second and the
/// others steer their copy to match. The host decides who has which piece. A piece that goes
/// into a hub is counted by the computer simulating it, and the host adds the counts up.
/// </summary>
public partial class Main
{
    /// <summary>Counts up each time this computer, hosting, puts the field back or resets the score. Kept across a reload of the scene.</summary>
    private static byte StageEpoch, ScoreEpochNow;
    private readonly Dictionary<uint, Piece> _pieceById = [];
    private readonly PieceOwners _owners = new();
    private readonly List<PieceState> _piecesOut = [];
    /// <summary>On the host: what each computer has counted since the score was last reset, kept after it leaves.</summary>
    private readonly Dictionary<uint, (int Blue, int Red)> _tally = [];
    /// <summary>The match the pieces on this field were staged and numbered for; null when for this computer alone.</summary>
    private MatchNode? _stagedFor;
    /// <summary>Set around a staging the host asked for, or this computer's own first one.</summary>
    private bool _hostStaged;
    private uint _made;
    private int _seenStage = -1, _seenScoreEpoch = -1, _refreshAt;
    /// <summary>Pieces this computer has itself seen go into each hub since the score was last reset.</summary>
    private int _blueMine, _redMine;
    /// <summary>For --match-debug: pieces this computer simulates, pieces that had to be moved to match, and the furthest one was out.</summary>
    private int _piecesMine, _piecesSnapped;
    private float _piecesOff;

    /// <summary>How far a copy may be from a moving piece's reported place before it is put there outright, and from a resting one's.</summary>
    private const float PieceJumpM = 0.5f, PieceRestM = 0.04f;
    /// <summary>How hard a copy is pulled to the reported place, 1/s.</summary>
    private const float PiecePull = 8;
    /// <summary>Resting pieces re-sent with each report, so a lost packet or a computer that joined late is put right within a second or two.</summary>
    private const int RestingPerReport = 24;

    private void Scored(bool red)
    {
        if (Net == null) { if (red) _redScore++; else _blueScore++; }
        else if (red) _redMine++; else _blueMine++;
    }

    private void ResetScore()
    {
        _blueScore = _redScore = _blueMine = _redMine = 0;
        if (Net is { IsHost: true }) { ScoreEpochNow++; _tally.Clear(); }
    }

    private void MarkGone(Piece piece)
    {
        if (piece.Gone) return;
        piece.Gone = true;
        piece.Transit = 0;
        piece.Held = piece.Near = false;
        Carry(piece, true, visible: false);
    }

    private bool IsCarried(Piece piece) => piece.Mine ? piece.Held || piece.Transit != 0 : piece.RemoteCarried;

    private void SharePieces(MatchNode net)
    {
        if (_field == null || _fuelRoot == null) { net.PieceInbox.Clear(); return; }
        // Joined or started a match with a field already laid out: lay it out again, numbered for the match.
        if (_stagedFor != net) { _hostStaged = true; StageFuel(); _hostStaged = false; _seenStage = -1; }
        double now = _elapsed;

        if (!net.IsHost && net.OwnedKnown)
        {
            if (_seenStage != net.Stage)
            {
                // The host put the field back. (The first word from the host finds this field freshly laid out already.)
                bool first = _seenStage < 0;
                _seenStage = net.Stage;
                if (!first) { _hostStaged = true; StageFuel(); _hostStaged = false; net.PieceInbox.Clear(); }
            }
            if (_seenScoreEpoch != net.ScoreEpoch) { _seenScoreEpoch = net.ScoreEpoch; _blueMine = _redMine = 0; }
            _blueScore = net.BlueTotal;
            _redScore = net.RedTotal;
        }

        // Reports that crossed with the host putting the field back are about pieces that are no longer there.
        if (net.IsHost && net.Stage != StageEpoch) net.PieceInbox.Clear();

        // What the others say about the pieces they are simulating.
        foreach (var report in net.PieceInbox)
        {
            var s = report.State;
            if (!_pieceById.TryGetValue(s.Id, out var piece))
            {
                // One another robot brought with it.
                if (s.Gone) continue;
                piece = AddFuel(FromField(s.Position), FromField(s.Velocity), s.Id);
                piece.Mine = false;
                if (net.IsHost) _owners.Give(s.Id, report.From);
            }
            else if (net.IsHost ? _owners.Of(s.Id) != report.From : piece.Mine) continue;
            piece.Net = s;
            piece.NetAt = now;
            piece.NetNew = true;
        }
        net.PieceInbox.Clear();

        // Whose each piece is.
        if (net.IsHost)
        {
            if (net.Due)
            {
                var robots = new List<(uint, Vec3)> { (net.Id, ToField(_chassis.GlobalPosition)) };
                foreach (var peer in net.Peers) robots.Add((peer.Id, peer.State.Position));
                _owners.Update(robots, _fuel.Where(p => !p.Gone).Select(p => (p.Id, ToField(p.Body.GlobalPosition), IsCarried(p))));
            }
            foreach (var piece in _fuel)
            {
                uint robot = _owners.Of(piece.Id);
                // A robot that leaves the match takes what was inside it along.
                if (piece.RemoteCarried && robot != 0 && robot != net.Id && net.Peers.All(p => p.Id != robot)) { piece.RemoteCarried = false; MarkGone(piece); }
                piece.Mine = robot == 0 || robot == net.Id;
            }
        }
        else
        {
            foreach (var piece in _fuel)
            {
                bool listed = net.Owned.Contains(piece.Id);
                // One made here is this computer's until the host has had time to hear of it and say whose it is.
                if (!net.OwnedKnown && !double.IsNegativeInfinity(piece.ClaimUntil)) piece.ClaimUntil = now + 1;
                piece.Mine = listed || now < piece.ClaimUntil;
            }
        }

        _piecesMine = 0;
        foreach (var piece in _fuel)
        {
            if (piece.PassProxiesUntil > 0 && now >= piece.PassProxiesUntil)
            {
                piece.PassProxiesUntil = 0;
                foreach (var proxy in _proxies.Values) piece.Body.RemoveCollisionExceptionWith(proxy.Body);
            }
            if (piece.Mine)
            {
                _piecesMine++;
                // Taken over while it was inside another robot (that robot left): it is a loose piece again.
                if (piece.RemoteCarried) { piece.RemoteCarried = false; if (!piece.Gone) Carry(piece, false); }
                continue;
            }
            Follow(piece, now);
        }

        if (net.Due && (net.IsHost || net.OwnedKnown)) Report(net);
    }

    /// <summary>Move this computer's copy of a piece someone else is simulating toward what they report.</summary>
    private void Follow(Piece piece, double now)
    {
        if (piece.Transit != 0 || double.IsNegativeInfinity(piece.NetAt)) return;
        var s = piece.Net;
        var ball = piece.Body;
        if (s.Gone) { MarkGone(piece); return; }
        if (piece.Gone) { piece.Gone = false; Carry(piece, false); }
        // Carried on from the report at the speed it had, for a moment at most.
        float age = (float)Math.Clamp(now - piece.NetAt, 0, 0.15);
        var velocity = FromField(s.Velocity);
        var target = FromField(s.Position) + velocity * age;

        if (s.Carried)
        {
            // Inside a robot: where that robot's computer says, and in nobody's way.
            if (!piece.RemoteCarried || ball.Visible == s.Hidden) Carry(piece, true, visible: !s.Hidden);
            piece.RemoteCarried = true;
            ball.GlobalPosition = target;
            return;
        }
        if (piece.RemoteCarried)
        {
            // Let go, or thrown: it starts from where it was reported, clear of the block that stands for the robot it left.
            piece.RemoteCarried = false;
            Carry(piece, false);
            foreach (var proxy in _proxies.Values) ball.AddCollisionExceptionWith(proxy.Body);
            piece.PassProxiesUntil = now + 0.25;
            ball.GlobalPosition = target;
            ball.LinearVelocity = velocity;
            ball.AngularVelocity = FromField(s.Spin);
            piece.NetNew = false;
            return;
        }
        if (!piece.NetNew) return;      // between reports this computer's own physics carries it
        piece.NetNew = false;
        var gap = target - ball.GlobalPosition;
        float off = gap.Length();
        if (s.Resting)
        {
            if (off <= PieceRestM) return;
            // A little out, among others that are a little out: eased over rather than jumped, so a pile does not twitch.
            if (off <= PieceJumpM) { ball.Sleeping = false; ball.LinearVelocity = gap * PiecePull; ball.AngularVelocity = Vector3.Zero; _piecesOff = Math.Max(_piecesOff, off); return; }
            ball.GlobalPosition = FromField(s.Position);
            ball.LinearVelocity = Vector3.Zero;
            ball.AngularVelocity = Vector3.Zero;
            _piecesSnapped++;
            return;
        }
        ball.Sleeping = false;
        if (off > PieceJumpM) { ball.GlobalPosition = target; ball.LinearVelocity = velocity; _piecesSnapped++; }
        else { ball.LinearVelocity = velocity + gap * PiecePull; _piecesOff = Math.Max(_piecesOff, off); }
        ball.AngularVelocity = FromField(s.Spin);
    }

    /// <summary>Tell the others about the pieces this computer simulates: every one that is moving or inside the robot, and the resting ones a few at a time.</summary>
    private void Report(MatchNode net)
    {
        _piecesOut.Clear();
        bool Still(Piece p) => p.Gone || (p.Transit == 0 && !p.Held && (p.Body.Sleeping || (p.Body.LinearVelocity.LengthSquared() < 0.0004f && p.Body.AngularVelocity.LengthSquared() < 0.25f)));
        PieceState State(Piece p, bool still)
        {
            bool carried = !p.Gone && (p.Held || p.Transit != 0);
            // A piece being carried through a mechanism is not moved by the physics engine: it has the robot's speed.
            var velocity = p.Transit != 0 ? _chassis.LinearVelocity : p.Body.LinearVelocity;
            return new PieceState
            {
                Id = p.Id,
                Position = ToField(p.Body.GlobalPosition),
                Velocity = still ? Vec3.Zero : ToField(velocity),
                Spin = still || carried ? Vec3.Zero : ToField(p.Body.AngularVelocity),
                Carried = carried,
                Hidden = carried && !p.Body.Visible,
                Resting = still && !p.Gone,
                Gone = p.Gone,
            };
        }
        foreach (var piece in _fuel)
            if (piece.Mine && !Still(piece)) _piecesOut.Add(State(piece, false));
        int count = _fuel.Count, resting = 0, k = 0;
        for (; k < count && resting < RestingPerReport; k++)
        {
            var piece = _fuel[(_refreshAt + k) % count];
            if (!piece.Mine || !Still(piece)) continue;
            _piecesOut.Add(State(piece, true));
            resting++;
        }
        _refreshAt = count == 0 ? 0 : (_refreshAt + k) % count;

        if (!net.IsHost) { net.SendPieces((byte)_seenStage, (byte)_seenScoreEpoch, _blueMine, _redMine, _piecesOut); return; }
        // The host adds up what every computer has counted, those that have since left included.
        foreach (var peer in net.Peers)
            if (peer.ScoreEpoch == ScoreEpochNow) _tally[peer.Id] = (peer.ScoredBlue, peer.ScoredRed);
        _blueScore = _blueMine + _tally.Values.Sum(t => t.Blue);
        _redScore = _redMine + _tally.Values.Sum(t => t.Red);
        net.SendPieces(StageEpoch, ScoreEpochNow, _blueMine, _redMine, _piecesOut);
        net.SendOwned(_blueScore, _redScore, _owners.ByRobot());
    }
}
