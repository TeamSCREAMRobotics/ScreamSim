using Godot;

namespace ScreamSim.App;

/// <summary>A small scoreboard icon for one bonus ranking point: dark until it is earned, then lit.</summary>
public partial class RpIcon : Control
{
    private static readonly Vector2[] Bolt = [new(0.60f, 0), new(0.15f, 0.55f), new(0.45f, 0.55f), new(0.35f, 1), new(0.85f, 0.40f), new(0.55f, 0.40f)];
    private static readonly Color On = new(1, 0.88f, 0.25f), Off = new(0, 0, 0, 0.38f);

    private readonly string _shape;
    private bool _lit;

    /// <param name="shape">"bolt", "bolts" or "ladder"; anything else is a dot.</param>
    public RpIcon(string shape, int size = 20)
    {
        _shape = shape;
        CustomMinimumSize = new Vector2(size, size);
        SizeFlagsVertical = SizeFlags.ShrinkCenter;
    }

    public RpIcon() : this("") { }

    public bool Lit
    {
        get => _lit;
        set { if (_lit != value) { _lit = value; QueueRedraw(); } }
    }

    public override void _Draw()
    {
        float s = Mathf.Min(Size.X, Size.Y);
        var colour = _lit ? On : Off;
        void DrawBolt(float x, float width)
        {
            var points = new Vector2[Bolt.Length];
            for (int i = 0; i < points.Length; i++) points[i] = new Vector2((x + Bolt[i].X * width) * s, Bolt[i].Y * s);
            DrawColoredPolygon(points, colour);
        }
        switch (_shape)
        {
            case "bolt": DrawBolt(0, 1); break;
            case "bolts": DrawBolt(-0.12f, 0.8f); DrawBolt(0.32f, 0.8f); break;
            case "ladder":
                DrawRect(new Rect2(0.18f * s, 0, 0.12f * s, s), colour);
                DrawRect(new Rect2(0.70f * s, 0, 0.12f * s, s), colour);
                foreach (float y in new[] { 0.14f, 0.44f, 0.74f }) DrawRect(new Rect2(0.18f * s, y * s, 0.64f * s, 0.12f * s), colour);
                break;
            default: DrawCircle(new Vector2(s / 2, s / 2), s * 0.38f, colour); break;
        }
    }
}
