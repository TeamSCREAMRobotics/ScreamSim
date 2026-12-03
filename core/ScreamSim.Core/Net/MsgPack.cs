using System.Buffers.Binary;
using System.Text;

namespace ScreamSim.Core.Net;

/// <summary>The small part of MessagePack that NetworkTables 4 uses: arrays, numbers, booleans, strings and binary.</summary>
public sealed class MsgPackWriter
{
    private readonly MemoryStream _s = new();

    public int Length => (int)_s.Length;
    public ReadOnlyMemory<byte> Written => _s.GetBuffer().AsMemory(0, (int)_s.Length);
    public void Reset() => _s.SetLength(0);

    public void ArrayHeader(int count)
    {
        if (count < 16) _s.WriteByte((byte)(0x90 | count));
        else if (count <= ushort.MaxValue) { _s.WriteByte(0xDC); Be((ushort)count); }
        else { _s.WriteByte(0xDD); Be((uint)count); }
    }

    public void Int(long v)
    {
        if (v >= 0 && v < 128) _s.WriteByte((byte)v);
        else if (v < 0 && v >= -32) _s.WriteByte((byte)v);
        else if (v >= int.MinValue && v <= int.MaxValue) { _s.WriteByte(0xD2); Be((uint)(int)v); }
        else { _s.WriteByte(0xD3); Be((ulong)v); }
    }

    public void Double(double v)
    {
        _s.WriteByte(0xCB);
        Be(BitConverter.DoubleToUInt64Bits(v));
    }

    public void Bool(bool v) => _s.WriteByte(v ? (byte)0xC3 : (byte)0xC2);

    public void String(string v)
    {
        byte[] b = Encoding.UTF8.GetBytes(v);
        if (b.Length < 32) _s.WriteByte((byte)(0xA0 | b.Length));
        else if (b.Length <= byte.MaxValue) { _s.WriteByte(0xD9); _s.WriteByte((byte)b.Length); }
        else if (b.Length <= ushort.MaxValue) { _s.WriteByte(0xDA); Be((ushort)b.Length); }
        else { _s.WriteByte(0xDB); Be((uint)b.Length); }
        _s.Write(b);
    }

    public void Binary(ReadOnlySpan<byte> b)
    {
        if (b.Length <= byte.MaxValue) { _s.WriteByte(0xC4); _s.WriteByte((byte)b.Length); }
        else if (b.Length <= ushort.MaxValue) { _s.WriteByte(0xC5); Be((ushort)b.Length); }
        else { _s.WriteByte(0xC6); Be((uint)b.Length); }
        _s.Write(b);
    }

    private void Be(ushort v) { Span<byte> t = stackalloc byte[2]; BinaryPrimitives.WriteUInt16BigEndian(t, v); _s.Write(t); }
    private void Be(uint v) { Span<byte> t = stackalloc byte[4]; BinaryPrimitives.WriteUInt32BigEndian(t, v); _s.Write(t); }
    private void Be(ulong v) { Span<byte> t = stackalloc byte[8]; BinaryPrimitives.WriteUInt64BigEndian(t, v); _s.Write(t); }
}

/// <summary>
/// Decodes MessagePack into plain objects: long, double, bool, string, byte[], object?[] and null.
/// Maps and extension types are not used by NetworkTables and are rejected.
/// </summary>
public ref struct MsgPackReader(ReadOnlySpan<byte> data)
{
    private ReadOnlySpan<byte> _d = data;

    public readonly bool AtEnd => _d.IsEmpty;

    public object? Read()
    {
        byte b = Take(1)[0];
        if (b <= 0x7F) return (long)b;
        if (b >= 0xE0) return (long)(sbyte)b;
        if (b >= 0xA0 && b <= 0xBF) return Encoding.UTF8.GetString(Take(b & 0x1F));
        if (b >= 0x90 && b <= 0x9F) return Array(b & 0x0F);
        switch (b)
        {
            case 0xC0: return null;
            case 0xC2: return false;
            case 0xC3: return true;
            case 0xC4: return Take(Take(1)[0]).ToArray();
            case 0xC5: return Take(BinaryPrimitives.ReadUInt16BigEndian(Take(2))).ToArray();
            case 0xC6: return Take((int)BinaryPrimitives.ReadUInt32BigEndian(Take(4))).ToArray();
            case 0xCA: return (double)BitConverter.UInt32BitsToSingle(BinaryPrimitives.ReadUInt32BigEndian(Take(4)));
            case 0xCB: return BitConverter.UInt64BitsToDouble(BinaryPrimitives.ReadUInt64BigEndian(Take(8)));
            case 0xCC: return (long)Take(1)[0];
            case 0xCD: return (long)BinaryPrimitives.ReadUInt16BigEndian(Take(2));
            case 0xCE: return (long)BinaryPrimitives.ReadUInt32BigEndian(Take(4));
            case 0xCF: return (long)BinaryPrimitives.ReadUInt64BigEndian(Take(8));
            case 0xD0: return (long)(sbyte)Take(1)[0];
            case 0xD1: return (long)BinaryPrimitives.ReadInt16BigEndian(Take(2));
            case 0xD2: return (long)BinaryPrimitives.ReadInt32BigEndian(Take(4));
            case 0xD3: return BinaryPrimitives.ReadInt64BigEndian(Take(8));
            case 0xD9: return Encoding.UTF8.GetString(Take(Take(1)[0]));
            case 0xDA: return Encoding.UTF8.GetString(Take(BinaryPrimitives.ReadUInt16BigEndian(Take(2))));
            case 0xDB: return Encoding.UTF8.GetString(Take((int)BinaryPrimitives.ReadUInt32BigEndian(Take(4))));
            case 0xDC: return Array(BinaryPrimitives.ReadUInt16BigEndian(Take(2)));
            case 0xDD: return Array((int)BinaryPrimitives.ReadUInt32BigEndian(Take(4)));
            default: throw new FormatException($"Unsupported MessagePack type 0x{b:X2}.");
        }
    }

    private object?[] Array(int count)
    {
        var a = new object?[count];
        for (int i = 0; i < count; i++) a[i] = Read();
        return a;
    }

    private ReadOnlySpan<byte> Take(int n)
    {
        if (n > _d.Length) throw new FormatException("Truncated MessagePack data.");
        var r = _d[..n];
        _d = _d[n..];
        return r;
    }
}
