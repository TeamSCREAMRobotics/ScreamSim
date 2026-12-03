using System.Globalization;
using System.Text;
using System.Text.Json;

namespace ScreamSim.Core.Model;

/// <summary>
/// Changes single values in the text of a JSON file and leaves every other character as it was:
/// the order, the spacing, the comments. robot.json is written by the importer and then kept by
/// hand, so a settings screen that rewrote the whole file would throw that care away.
/// </summary>
public static class JsonText
{
    private static readonly JsonReaderOptions Lenient = new() { CommentHandling = JsonCommentHandling.Skip, AllowTrailingCommas = true };

    public static string Number(double v) => v.ToString("0.############", CultureInfo.InvariantCulture);
    public static string Array(IEnumerable<double> v) => "[" + string.Join(", ", v.Select(Number)) + "]";

    /// <summary>
    /// The text with the value at <paramref name="path"/> replaced by <paramref name="literal"/>,
    /// itself JSON. A path is property names and array places, such as "shooters[0].efficiency".
    /// A property the file leaves out is added to its object; anything else missing is an error.
    /// </summary>
    public static string Set(string json, string path, string literal)
    {
        var segments = Parse(path);
        byte[] bytes = Encoding.UTF8.GetBytes(json);
        var reader = new Utf8JsonReader(bytes, Lenient);
        if (!reader.Read()) throw new FormatException("The file is empty.");
        var (start, end, insert) = Locate(ref reader, bytes, segments, 0, path);
        byte[] value = Encoding.UTF8.GetBytes(insert ?? literal);
        if (insert != null) value = Encoding.UTF8.GetBytes(insert.Replace("\0", literal));
        var result = new byte[bytes.Length - (end - start) + value.Length];
        Buffer.BlockCopy(bytes, 0, result, 0, start);
        Buffer.BlockCopy(value, 0, result, start, value.Length);
        Buffer.BlockCopy(bytes, end, result, start + value.Length, bytes.Length - end);
        return Encoding.UTF8.GetString(result);
    }

    /// <summary>
    /// Where the value is: the bytes to replace. When the last property is not in the file,
    /// an empty span just inside its object and the text to put there, with a NUL where the value goes.
    /// </summary>
    private static (int Start, int End, string? Insert) Locate(ref Utf8JsonReader reader, byte[] bytes, List<object> path, int depth, string whole)
    {
        if (depth == path.Count)
        {
            int start = (int)reader.TokenStartIndex;
            reader.Skip();
            return (start, (int)reader.BytesConsumed, null);
        }
        if (path[depth] is string name)
        {
            if (reader.TokenType != JsonTokenType.StartObject) throw new FormatException($"{whole}: '{name}' is asked of something that is not an object.");
            int open = (int)reader.TokenStartIndex + 1, firstMember = -1;
            while (reader.Read() && reader.TokenType != JsonTokenType.EndObject)
            {
                if (firstMember < 0) firstMember = (int)reader.TokenStartIndex;
                bool match = reader.ValueTextEquals(name);
                reader.Read();
                if (match) return Locate(ref reader, bytes, path, depth + 1, whole);
                reader.Skip();
            }
            if (depth != path.Count - 1) throw new FormatException($"{whole}: the file has no '{name}'.");
            // Not there: put it first in the object, laid out as the object's first member is.
            if (firstMember < 0) return (open, open, $" \"{name}\": \0 ");
            string gap = Encoding.UTF8.GetString(bytes, open, firstMember - open);
            if (gap.Contains("//") || gap.Contains("/*")) gap = gap.Contains('\n') ? gap[gap.LastIndexOf('\n')..] : " ";
            return (open, open, $"{gap}\"{name}\": \0,");
        }
        int index = (int)path[depth];
        if (reader.TokenType != JsonTokenType.StartArray) throw new FormatException($"{whole}: place {index} is asked of something that is not a list.");
        for (int i = 0; reader.Read() && reader.TokenType != JsonTokenType.EndArray; i++)
        {
            if (i == index) return Locate(ref reader, bytes, path, depth + 1, whole);
            reader.Skip();
        }
        throw new FormatException($"{whole}: the list has no place {index}.");
    }

    private static List<object> Parse(string path)
    {
        var segments = new List<object>();
        foreach (string part in path.Split('.', StringSplitOptions.RemoveEmptyEntries))
        {
            int bracket = part.IndexOf('[');
            if (bracket != 0) segments.Add(bracket < 0 ? part : part[..bracket]);
            for (; bracket >= 0; bracket = part.IndexOf('[', bracket + 1))
                segments.Add(int.Parse(part[(bracket + 1)..part.IndexOf(']', bracket)], CultureInfo.InvariantCulture));
        }
        if (segments.Count == 0) throw new FormatException("Empty path.");
        return segments;
    }
}
