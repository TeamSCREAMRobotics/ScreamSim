using ScreamSim.Core.Geometry;

namespace ScreamSim.Core.Shared;

/// <summary>
/// One game piece as the computer that is simulating it reports it. Every piece in a shared match
/// has one such computer at a time: the one whose robot is nearest while a robot is near, and the
/// host otherwise. Everyone else moves their copy to match.
/// </summary>
public struct PieceState
{
    /// <summary>The same number on every computer. Pieces staged on the field are numbered in staging order from 1; a piece a robot brought (its preload) carries that computer's tag in the upper bits.</summary>
    public uint Id;
    public Vec3 Position, Velocity, Spin;
    /// <summary>Inside a robot: held in its hopper or being carried through a mechanism. Others draw it where it is said to be and do not collide with it.</summary>
    public bool Carried;
    /// <summary>Out of sight inside a mechanism.</summary>
    public bool Hidden;
    /// <summary>Lying still.</summary>
    public bool Resting;
    /// <summary>It has left the field for good.</summary>
    public bool Gone;

    /// <summary>The first number a piece made by the computer with this match id may use, and how many it may make before the numbers repeat.</summary>
    public static uint FirstMadeBy(uint nodeId) => (nodeId % 0xFFFFF + 1) << 12;
    public const uint MadeMask = 0xFFF;
}

/// <summary>A piece report and who sent it.</summary>
public readonly record struct PieceReport(uint From, PieceState State);

/// <summary>
/// The host's decision of which robot's computer simulates each piece. A robot takes a piece when
/// it comes within <see cref="TakeM"/> and keeps it until it is <see cref="KeepM"/> away, so a piece
/// at the edge does not flicker between two computers; another robot takes it over only by being
/// clearly nearer; and a piece inside a robot stays with that robot whatever else is close.
/// </summary>
public sealed class PieceOwners
{
    public const double TakeM = 1.0, KeepM = 1.5, CloserM = 0.3;
    private readonly Dictionary<uint, uint> _owner = [];

    /// <summary>The robot whose computer simulates this piece, or 0 when no robot is near and the host does.</summary>
    public uint Of(uint piece) => _owner.GetValueOrDefault(piece);

    /// <summary>A piece first heard of from the robot that brought it.</summary>
    public void Give(uint piece, uint robot) => _owner[piece] = robot;

    public void Clear() => _owner.Clear();

    /// <summary>Every piece each robot has, in number order.</summary>
    public Dictionary<uint, List<uint>> ByRobot()
    {
        var all = new Dictionary<uint, List<uint>>();
        foreach (var (piece, robot) in _owner)
        {
            if (!all.TryGetValue(robot, out var list)) all[robot] = list = [];
            list.Add(piece);
        }
        foreach (var list in all.Values) list.Sort();
        return all;
    }

    public void Update(IReadOnlyList<(uint Id, Vec3 Position)> robots, IEnumerable<(uint Id, Vec3 Position, bool Carried)> pieces)
    {
        foreach (var (id, at, carried) in pieces)
        {
            uint now = _owner.GetValueOrDefault(id);
            double own = double.MaxValue, best = double.MaxValue;
            uint nearest = 0;
            foreach (var (robot, where) in robots)
            {
                double d = (where - at).Length;
                if (robot == now) own = d;
                if (d < best) { best = d; nearest = robot; }
            }
            if (now != 0 && own == double.MaxValue) now = 0;                // that robot has left
            if (now != 0 && carried) continue;
            if (now != 0 && own <= KeepM && !(best < own - CloserM)) continue;
            uint next = best <= (now != 0 ? KeepM : TakeM) ? nearest : 0;
            if (next == 0) _owner.Remove(id); else _owner[id] = next;
        }
    }
}
