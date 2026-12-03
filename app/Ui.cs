using System;
using Godot;

namespace ScreamSim.App;

/// <summary>The look shared by every screen: colours, panels and buttons made the same way.</summary>
public static class Ui
{
    public static readonly Color Back = new(0.11f, 0.12f, 0.14f);
    public static readonly Color Panel = new(0.09f, 0.10f, 0.12f, 0.88f);
    public static readonly Color Raised = new(0.20f, 0.22f, 0.26f);
    public static readonly Color Edge = new(1, 1, 1, 0.10f);
    public static readonly Color Good = new(0.36f, 0.78f, 0.45f), Ask = new(0.98f, 0.72f, 0.2f), Bad = new(0.95f, 0.38f, 0.35f), Dim = new(0.66f, 0.69f, 0.74f);
    public static readonly Color Accent = new(0.30f, 0.56f, 0.95f);
    public static readonly Color Blue = new(0.22f, 0.44f, 0.90f), Red = new(0.85f, 0.24f, 0.24f);

    public static StyleBoxFlat Box(Color fill, int radius = 8, int pad = 10, Color? edge = null)
    {
        var box = new StyleBoxFlat { BgColor = fill };
        box.SetCornerRadiusAll(radius);
        box.SetContentMarginAll(pad);
        if (edge is { } e) { box.BorderColor = e; box.SetBorderWidthAll(1); }
        return box;
    }

    /// <summary>A dark, slightly see-through panel to lay over the field.</summary>
    public static PanelContainer Card(Control content, int pad = 10, Color? fill = null)
    {
        var panel = new PanelContainer();
        panel.AddThemeStyleboxOverride("panel", Box(fill ?? Panel, 8, pad, Edge));
        panel.AddChild(content);
        return panel;
    }

    public static Label Text(string text, int size = 15, Color? colour = null, bool wrap = false)
    {
        var label = new Label { Text = text };
        label.AddThemeFontSizeOverride("font_size", size);
        if (colour is { } c) label.AddThemeColorOverride("font_color", c);
        if (wrap) { label.AutowrapMode = TextServer.AutowrapMode.WordSmart; label.CustomMinimumSize = new Vector2(120, 0); label.SizeFlagsHorizontal = Control.SizeFlags.ExpandFill; }
        return label;
    }

    /// <summary>
    /// A button. Over the field it never takes the keyboard, so the keys go on driving the robot;
    /// on a screen of its own (<paramref name="focus"/>) it can be reached with Tab.
    /// </summary>
    public static Button Button(string text, string tip, Action pressed, Color? fill = null, int size = 15, bool focus = false)
    {
        var button = new Button { Text = text, TooltipText = tip, FocusMode = focus ? Control.FocusModeEnum.All : Control.FocusModeEnum.None, MouseDefaultCursorShape = Control.CursorShape.PointingHand };
        button.AddThemeFontSizeOverride("font_size", size);
        Paint(button, fill ?? Raised);
        button.Pressed += pressed;
        return button;
    }

    public static void Paint(Button button, Color fill)
    {
        button.AddThemeStyleboxOverride("normal", Box(fill, 6, 8));
        button.AddThemeStyleboxOverride("hover", Box(fill.Lightened(0.12f), 6, 8));
        button.AddThemeStyleboxOverride("pressed", Box(fill.Darkened(0.15f), 6, 8));
        button.AddThemeStyleboxOverride("disabled", Box(new Color(fill.R, fill.G, fill.B, 0.35f), 6, 8));
        button.AddThemeStyleboxOverride("focus", Box(new Color(0, 0, 0, 0), 6, 8, Accent));
        button.AddThemeColorOverride("font_color", Colors.White);
        button.AddThemeColorOverride("font_hover_color", Colors.White);
        button.AddThemeColorOverride("font_pressed_color", Colors.White);
        button.AddThemeColorOverride("font_disabled_color", new Color(1, 1, 1, 0.45f));
    }

    public static HBoxContainer Row(int gap = 8, params Control[] children)
    {
        var row = new HBoxContainer();
        row.AddThemeConstantOverride("separation", gap);
        foreach (var c in children) row.AddChild(c);
        return row;
    }

    public static VBoxContainer Column(int gap = 6, params Control[] children)
    {
        var column = new VBoxContainer();
        column.AddThemeConstantOverride("separation", gap);
        foreach (var c in children) column.AddChild(c);
        return column;
    }

    public static Control Spacer() => new Control { SizeFlagsHorizontal = Control.SizeFlags.ExpandFill, MouseFilter = Control.MouseFilterEnum.Ignore };

    public static MarginContainer Margin(Control content, int all)
    {
        var m = new MarginContainer { MouseFilter = Control.MouseFilterEnum.Ignore };
        foreach (string side in new[] { "left", "right", "top", "bottom" }) m.AddThemeConstantOverride("margin_" + side, all);
        m.AddChild(content);
        return m;
    }
}
