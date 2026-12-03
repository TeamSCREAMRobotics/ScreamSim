using ScreamSim.Core.Vision;

namespace ScreamSim.Core.Game;

/// <summary>
/// Generates the 2026 REBUILT field package. Dimensions are from Section 5 (ARENA) of the 2026 Game
/// Manual; positions the manual gives only in figures come from the official AprilTag layout and
/// from Team 6328's FieldConstants (which the 4766 robot code also uses). Where the manual gives no
/// number, the comment says so and the shape is an approximation.
///
/// The output is fields/2026-rebuilt/field.json; edit that file, not this, for one-off tweaks.
/// Each half is laid out for the blue alliance and turned through the field centre for red.
/// </summary>
public static class Rebuilt2026
{
    private const double In = 0.0254;

    private static readonly double[] Aluminum = [0.62, 0.64, 0.67, 1], DarkMetal = [0.26, 0.28, 0.31, 1];
    private static readonly double[] DiamondPlate = [0.50, 0.52, 0.55, 1], Clear = [0.75, 0.85, 0.95, 0.18];
    private static readonly double[] Opening = [0.05, 0.05, 0.06, 1], White = [0.92, 0.92, 0.92, 1], Steel = [0.35, 0.36, 0.38, 1];
    private static readonly double[] HubGraphic = [0.16, 0.50, 0.58, 1], FunnelLight = [0.86, 0.87, 0.89, 1], FunnelDark = [0.72, 0.73, 0.76, 1], Net = [0.06, 0.06, 0.07, 0.55];
    private static readonly double[] BlueC = [0.05, 0.30, 0.78, 1], RedC = [0.80, 0.10, 0.12, 1];

    public static FieldDefinition Build(AprilTagField tags)
    {
        double length = tags.Length, width = tags.Width, midY = width / 2;
        double Tag(int id, bool y) { var t = tags.Tags.Single(t => t.Id == id).Position; return y ? t.Y : t.X; }

        // 5.2: guardrails are 20.0 in tall.
        var field = new FieldDefinition { Name = "2026 REBUILT", LengthM = length, WidthM = width, WallHeightM = 20.0 * In };
        // Bonus ranking points at the regular-season thresholds (district and regional events), not the championship ones.
        field.RankingPoints.Add(new FieldRankingPoint { Name = "Energized", Icon = "bolt", Pieces = 100, How = "Energized ranking point: the alliance scores at least 100 fuel in its hub." });
        field.RankingPoints.Add(new FieldRankingPoint { Name = "Supercharged", Icon = "bolts", Pieces = 360, How = "Supercharged ranking point: the alliance scores at least 360 fuel in its hub." });
        field.RankingPoints.Add(new FieldRankingPoint { Name = "Traversal", Icon = "ladder", How = "Traversal ranking point: the alliance earns at least 50 tower points by climbing. The simulator does not score climbs yet, so this one never lights." });

        // Guardrails along both long sides: clear panel with an aluminium top rail.
        const double t = 0.04;
        foreach (double y in new[] { -t / 2, width + t / 2 })
        {
            field.Boxes.Add(new FieldBox { Name = "guardrail", CenterM = [length / 2, y], SizeM = [length, t], HeightM = [0, 20.0 * In], Color = Clear });
            field.Boxes.Add(new FieldBox { Name = "guardrail top rail", CenterM = [length / 2, y], SizeM = [length, t * 1.3], HeightM = [20.0 * In - 0.04, 20.0 * In], Color = Aluminum, Solid = false });
        }

        foreach (bool red in new[] { false, true })
        {
            string a = red ? "red " : "blue ";
            double[] alliance = red ? RedC : BlueC;
            double[] tint = [alliance[0], alliance[1], alliance[2], 0.35];
            // Turn a blue-side point through the field centre for red.
            double[] P(double x, double y) => red ? [length - x, width - y] : [x, y];
            double Yaw(double deg) => red ? deg + 180 : deg;
            void Box(string name, double x, double y, double sx, double sy, double z0, double z1, double[] color, bool solid = true, double yaw = 0, bool visible = true) =>
                field.Boxes.Add(new FieldBox { Name = a + name, CenterM = P(x, y), SizeM = [sx, sy], HeightM = [z0, z1], Color = color, Solid = solid, Visible = visible, YawDeg = Yaw(yaw) });
            void Panel(string name, double[] color, params (double X, double Y, double Z)[] corners) =>
                field.Panels.Add(new FieldPanel { Name = a + name, Color = color, PointsM = corners.Select(c => { var p = P(c.X, c.Y); return new[] { p[0], p[1], c.Z }; }).ToArray() });
            void Pipe(string name, double x0, double y0, double z0, double x1, double y1, double z1, double diameter, double[] color, bool solid = false)
            {
                double[] p0 = P(x0, y0), p1 = P(x1, y1);
                field.Pipes.Add(new FieldPipe { Name = a + name, FromM = [p0[0], p0[1], z0], ToM = [p1[0], p1[1], z1], DiameterM = diameter, Color = color, Solid = solid });
            }

            // ---- 5.9 ALLIANCE WALL: 36.8 in diamond plate base, 42 in clear sheet above, top rail ----
            double baseH = 36.8 * In, wallH = baseH + 42.0 * In;
            Box("alliance wall base", -t / 2, midY, t, width, 0, baseH, DiamondPlate);
            Box("alliance wall window", -t / 2, midY, t, width, baseH, wallH, Clear);
            Box("alliance wall top rail", -t / 2, midY, t * 1.3, width, wallH - 0.05, wallH, Aluminum, solid: false);
            // Driver station shelf, 12.25 in deep, on the drivers' side of the wall.
            Box("driver station shelf", -t - 12.25 * In / 2, midY, 12.25 * In, 3 * 69.0 * In, baseH - 0.03, baseH, Aluminum, solid: false);

            // OUTPOST, centred on its tag: a 31.8 x 7.0 in opening 28.1 in up, and a 32.0 x 7.0 in
            // opening 1.88 in off the floor. Drawn as dark panels on the field face of the wall.
            double outpostY = Tag(29, true);
            Box("outpost opening", 0.006, outpostY, 0.012, 31.8 * In, 28.1 * In, 35.1 * In, Opening, solid: false);
            Box("outpost floor opening", 0.006, outpostY, 0.012, 32.0 * In, 1.88 * In, 8.88 * In, Opening, solid: false);
            field.Areas.Add(new FieldArea { Name = a + "outpost", CenterM = P(0.20, outpostY), SizeM = [0.40, 31.8 * In], Color = tint });

            // ---- 5.4 HUB: 47 in square, near face 158.6 in from the alliance wall, between the bumps ----
            double hubSize = 47.0 * In, hubNear = Tag(26, false), hubX = hubNear + hubSize / 2;
            // Body height is not in the manual text; 56.5 in is the inner height used by 6328.
            double bodyTop = 56.5 * In, rimTop = 72.0 * In;
            // The whole footprint blocks the robot; what is drawn is the frame and panels below.
            Box("hub", hubX, midY, hubSize, hubSize, 0, bodyTop, DarkMetal, visible: false);
            // The look follows Figures 5-5 to 5-8; none of the sizes below this line are in the manual text.
            double h2 = hubSize / 2, post = 2.0 * In, face = h2 - 0.015, span = hubSize - 2 * post;
            double bandZ = 38.0 * In, skirtZ = 14.0 * In, exitZ = 9.0 * In, barZ = bodyTop - 0.04;
            foreach (double sx in new[] { 1.0, -1.0 })
                foreach (double sy in new[] { 1.0, -1.0 })
                    Box("hub frame post", hubX + sx * (h2 - post / 2), midY + sy * (h2 - post / 2), post, post, 0, barZ, Aluminum, solid: false);
            foreach (double s in new[] { 1.0, -1.0 })
            {
                // Dark band around the top, where the AprilTags hang, under alliance-coloured light bars.
                Box("hub tag band", hubX + s * face, midY, 0.01, span, bandZ, barZ, Opening, solid: false);
                Box("hub tag band", hubX, midY + s * face, span, 0.01, bandZ, barZ, Opening, solid: false);
                Box("hub light bar", hubX, midY + s * (h2 - 0.02), hubSize, 0.04, barZ, bodyTop, alliance, solid: false);
                Box("hub light bar", hubX + s * (h2 - 0.02), midY, 0.04, hubSize, barZ, bodyTop, alliance, solid: false);
                // The sides over the bumps are open frame: a rail under the band, nothing below it.
                Box("hub frame rail", hubX, midY + s * (h2 - post / 2), span, post, bandZ - post, bandZ, Aluminum, solid: false);
            }
            // Alliance-zone face: a graphic panel over a dark skirt.
            Box("hub graphic panel", hubX - face, midY, 0.01, span, skirtZ, bandZ, HubGraphic, solid: false);
            Box("hub skirt", hubX - face, midY, 0.01, span, 0, skirtZ, Opening, solid: false);
            // Neutral-zone face: closed above four exits at the base.
            Box("hub exit header", hubX + face, midY, 0.01, span, exitZ, bandZ, DarkMetal, solid: false);
            for (int k = 1; k < 4; k++)
                Box("hub exit divider", hubX + face, midY + (k - 2) * span / 4, 0.02, 1.0 * In, 0, exitZ, Aluminum, solid: false);
            // Inside, scored fuel rolls down a ramp to the exits.
            Panel("hub ramp", Aluminum, (hubX - h2 + post, midY - h2 + post, 30.0 * In), (hubX - h2 + post, midY + h2 - post, 30.0 * In),
                (hubX + h2, midY + h2 - post, 1.0 * In), (hubX + h2, midY - h2 + post, 1.0 * In));
            Box("hub top", hubX, midY, hubSize - 0.08, hubSize - 0.08, barZ - 0.01, barZ, DarkMetal, solid: false);

            // Top opening: a 41.7 in hexagon (across flats), its edge 72 in off the carpet, at the
            // top of a funnel that narrows into the body. Flats face the bumps, as in Figure 5-7.
            double rimR = 41.7 * In / 2 / System.Math.Cos(System.Math.PI / 6), throatR = rimR * 0.42;
            (double, double, double) Hex(int k, double r, double z) => (hubX + r * System.Math.Cos(k * System.Math.PI / 3), midY + r * System.Math.Sin(k * System.Math.PI / 3), z);
            for (int k = 0; k < 6; k++)
                Panel("hub funnel", k % 2 == 0 ? FunnelLight : FunnelDark, Hex(k, throatR, bodyTop), Hex(k + 1, throatR, bodyTop), Hex(k + 1, rimR, rimTop), Hex(k, rimR, rimTop));
            Panel("hub throat", Opening, Enumerable.Range(0, 6).Select(k => Hex(k, throatR, bodyTop + 0.003)).ToArray());

            // Scored fuel drops through the funnel's throat and comes back out of the four exits.
            field.Goals.Add(new FieldGoal
            {
                Name = a + "hub", Alliance = red ? "red" : "blue", CenterM = P(hubX, midY), ThroatRadiusM = throatR, FloorHeightM = bodyTop, RimHeightM = rimTop,
                ExitsM = Enumerable.Range(0, 4).Select(k => { var p = P(hubX + h2 + 0.12, midY + (k - 1.5) * span / 4); return new[] { p[0], p[1], 0.09 }; }).ToArray(),
                ExitVelocityM = [red ? -1.5 : 1.5, 0, 0],
            });

            // Net behind the opening, on the neutral-zone side, leaning away and braced from the front corners.
            double netTop = 120.0 * In, netX = hubX + h2 + 10.0 * In, netHalf = 18.0 * In, tube = 1.25 * In;
            Panel("hub net", Net, (hubX + h2, midY - h2, bodyTop), (hubX + h2, midY + h2, bodyTop), (netX, midY + netHalf, netTop), (netX, midY - netHalf, netTop));
            foreach (double s in new[] { 1.0, -1.0 })
            {
                Pipe("hub net frame", hubX + h2, midY + s * h2, bodyTop, netX, midY + s * netHalf, netTop, tube, Aluminum);
                Pipe("hub net brace", hubX - h2, midY + s * h2, bodyTop, netX, midY + s * netHalf, netTop, tube, Aluminum);
            }
            Pipe("hub net frame", netX, midY - netHalf, netTop, netX, midY + netHalf, netTop, tube, Aluminum);

            // ---- 5.5 BUMP: 73.0 in wide, 44.4 in deep, 6.513 in tall, alliance-coloured 15 degree ramps ----
            double bumpDepth = 44.4 * In, bumpPeak = 6.513 * In, bumpOuter = 255.0 * In;   // far edge of the left bump from y = 0
            double hubEdge = midY + hubSize / 2, bumpC = (hubEdge + bumpOuter) / 2, bumpW = bumpOuter - hubEdge;
            field.Bumps.Add(new FieldBump { Name = a + "left bump", CenterM = P(hubX, bumpC), SizeM = [bumpDepth, bumpW], PeakHeightM = bumpPeak, Color = alliance });
            field.Bumps.Add(new FieldBump { Name = a + "right bump", CenterM = P(hubX, width - bumpC), SizeM = [bumpDepth, bumpW], PeakHeightM = bumpPeak, Color = alliance });

            // ---- 5.6 TRENCH: 65.65 in wide, 47.0 in deep, 40.25 in tall; opening 50.34 x 22.25 in ----
            double trenchDepth = 47.0 * In, trenchTop = 40.25 * In, openingH = 22.25 * In, openingW = 50.34 * In;
            foreach (bool left in new[] { true, false })
            {
                string sideName = left ? "left" : "right";
                double supportIn = left ? bumpOuter : width - bumpOuter;        // bump-side edge of the support
                double openingEdge = left ? width - openingW : openingW;       // field-side edge of the opening
                double wall = left ? width : 0;
                // The support beside the bump blocks the robot over its whole footprint. It is drawn as
                // in Figure 5-10: a wedge, full height in the middle and sloping down to both ends.
                // The slope and the 8 in end height are read off the figure, not given in the text.
                Box(sideName + " trench support", hubX, (supportIn + openingEdge) / 2, trenchDepth, System.Math.Abs(openingEdge - supportIn), 0, trenchTop, alliance, visible: false);
                double d2 = trenchDepth / 2, flat = 6.0 * In, endH = 8.0 * In;
                (double X, double Z)[] profile = [(-d2, 0), (-d2, endH), (-flat, trenchTop), (flat, trenchTop), (d2, endH), (d2, 0)];
                foreach (double y in new[] { supportIn, openingEdge })
                    Panel(sideName + " trench support side", alliance, profile.Select(p => (hubX + p.X, y, p.Z)).ToArray());
                for (int k = 0; k + 1 < profile.Length; k++)
                    Panel(sideName + " trench support skin", alliance, (hubX + profile[k].X, supportIn, profile[k].Z), (hubX + profile[k].X, openingEdge, profile[k].Z),
                        (hubX + profile[k + 1].X, openingEdge, profile[k + 1].Z), (hubX + profile[k + 1].X, supportIn, profile[k + 1].Z));

                // The arm over the opening: a slim beam from the support to the guardrail, its
                // underside 22.25 in up. It is as deep as the gap between the trench's two tags.
                int[] ids = left ? [22, 23] : [17, 28];
                double armDepth = System.Math.Abs(Tag(ids[0], false) - Tag(ids[1], false)), armTop = openingH + 4.0 * In;
                Box(sideName + " trench overhead", hubX, (openingEdge + wall) / 2, armDepth, openingW, openingH, armTop, alliance);
                // The plate that carries the tags stands on the arm, up to the trench's 40.25 in.
                Box(sideName + " trench tag plate", hubX, Tag(ids[0], true), armDepth - 0.01, 10.5 * In, armTop, trenchTop, Aluminum, solid: false);
                // Pivot block where the arm meets the support, and a foot on the guardrail.
                Box(sideName + " trench pivot", hubX, openingEdge + (left ? 1 : -1) * 3.0 * In, armDepth + 3.0 * In, 6.0 * In, openingH - 1.0 * In, armTop + 1.0 * In, DarkMetal, solid: false);
                Box(sideName + " trench arm foot", hubX, wall + (left ? -0.03 : 0.03), armDepth, 0.06, 20.0 * In, openingH, Aluminum, solid: false);
            }

            // ---- 5.8 TOWER, centred on its tag ----
            // The uprights' field-side face is 43.51 in from the alliance wall (6328's field constants).
            double uprightT = 1.5 * In, uprightD = 3.5 * In, gap = 32.25 * In, uprightH = 72.1 * In;
            double towerY = Tag(31, true), uprightX = 43.51 * In - uprightD / 2;
            // TOWER BASE: 39.0 in wide by 45.18 in deep, flat on the carpet.
            Box("tower base", 45.18 * In / 2, towerY, 45.18 * In, 39.0 * In, 0, 0.012, Steel, solid: false);
            foreach (double s in new[] { 1.0, -1.0 })
            {
                double uy = towerY + s * (gap / 2 + uprightT / 2);
                Box("tower upright", uprightX, uy, uprightD, uprightT, 0, uprightH, alliance);
                // Supports from each upright back to the tower wall, 28.40 in to 43.38 in off the floor.
                Pipe("tower support", uprightX, uy, 43.38 * In, 0, uy, 43.38 * In, 1.5 * In, Aluminum);
                Pipe("tower support", uprightX, uy, 28.40 * In, 0, uy, 43.38 * In, 1.5 * In, Aluminum);
            }
            // RUNGS: 1.66 in pipe, reaching 5.875 in past each upright, centred 27, 45 and 63 in up.
            double rungHalf = gap / 2 + uprightT + 5.875 * In;
            foreach (double h in new[] { 27.0, 45.0, 63.0 })
                Pipe($"tower rung {h:F0} in", uprightX, towerY - rungHalf, h * In, uprightX, towerY + rungHalf, h * In, 1.66 * In, alliance, solid: true);
            // The tower as a whole is 49.25 in wide and 78.25 in tall: its frame against the wall.
            foreach (double s in new[] { 1.0, -1.0 })
                Box("tower wall frame", 0.02, towerY + s * (49.25 * In / 2 - 0.02), 0.04, 0.04, 0, 78.25 * In, Aluminum, solid: false);
            Box("tower wall frame top", 0.02, towerY, 0.04, 49.25 * In, 78.25 * In - 0.04, 78.25 * In, Aluminum, solid: false);

            // ---- 5.7 DEPOT: 42.0 in wide, 27.0 in deep, bounded by 3 in wide, 1.125 in tall barriers ----
            double depotY = midY + 75.93 * In, depotW = 42.0 * In, depotD = 27.0 * In, bar = 3.0 * In, barH = 1.125 * In;
            // 6.3.4: 24 fuel staged in each depot.
            field.Fuel.Add(new FieldFuelStack { Name = a + "depot", CenterM = P((depotD - bar) / 2, depotY), SizeM = [0.61, 0.92], Count = 24 });
            field.Areas.Add(new FieldArea { Name = a + "depot", CenterM = P(depotD / 2, depotY), SizeM = [depotD, depotW], Color = tint });
            Box("depot barrier", depotD - bar / 2, depotY, bar, depotW, 0, barH, Steel, solid: false);
            foreach (double s in new[] { 1.0, -1.0 })
                Box("depot barrier", depotD / 2, depotY + s * (depotW / 2 - bar / 2), depotD, bar, 0, barH, Steel, solid: false);

            // ---- 5.3 markings: the alliance zone ends 158.6 in out, level with the hub's near face ----
            double[] l0 = P(hubNear, 0), l1 = P(hubNear, width);
            field.Lines.Add(new FieldLine { FromM = l0, ToM = l1, Color = alliance });
        }

        field.Lines.Add(new FieldLine { FromM = [length / 2, 0], ToM = [length / 2, width], Color = White });

        // 5.10.1 and 6.3.4: fuel is a 5.91 in foam ball of 0.203 to 0.227 kg. 504 are staged: 24 in
        // each depot, 24 in each outpost chute (human players; not placed here), up to 8 preloaded
        // per robot, and the rest corralled in a 72 in by 206 in box across the centre line. That box
        // holds 408 in one layer; one robot's preload of 8 comes out of it.
        field.FuelDiameterM = 5.91 * In;
        field.FuelMassKg = 0.215;
        field.Fuel.Add(new FieldFuelStack { Name = "neutral zone", CenterM = [length / 2, midY], SizeM = [72.0 * In, 206.0 * In], Count = 400 });
        return field;
    }
}
