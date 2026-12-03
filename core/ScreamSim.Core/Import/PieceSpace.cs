using ScreamSim.Core.Geometry;

namespace ScreamSim.Core.Import;

/// <summary>
/// What a game piece meets inside the robot. A ball cannot tell a wall from a gap too small for it
/// to enter, so here everything a ball cannot get into is solid: roll a ball of the piece's size
/// over the whole robot from outside, and whatever it never covers is the shape that holds pieces.
/// A hopper open at the top stays open; the rollers under its floor, the gussets in its corners
/// and the gaps between slats all close up into plain walls and floor.
/// </summary>
public static class PieceSpace
{
    /// <summary>The result on a grid: which cells a piece can never occupy, and which body each of those belongs to.</summary>
    public sealed class Grid
    {
        public required double Cell { get; init; }
        public required Vec3 Origin { get; init; }
        public required int Nx { get; init; }
        public required int Ny { get; init; }
        public required int Nz { get; init; }
        /// <summary>Index of the body a solid cell belongs to (the nearest geometry), or -1 where a piece can be.</summary>
        public required short[] Owner { get; init; }
        /// <summary>Where the centre of a piece can be.</summary>
        public required bool[] Centre { get; init; }
        /// <summary>For each cell that holds geometry: the least and greatest x, y and z of the surface in it (six values a cell, NaN where there is none).</summary>
        public required float[] Surface { get; init; }
        /// <summary>The real extent of each body's geometry. Nothing solid should reach beyond it.</summary>
        public required Aabb[] Extent { get; init; }

        public int At(int i, int j, int k) => (k * Ny + j) * Nx + i;
        public Vec3 CellCentre(int i, int j, int k) => Origin + new Vec3((i + 0.5) * Cell, (j + 0.5) * Cell, (k + 0.5) * Cell);
        public (int I, int J, int K) CellOf(Vec3 p) => ((int)Math.Floor((p.X - Origin.X) / Cell), (int)Math.Floor((p.Y - Origin.Y) / Cell), (int)Math.Floor((p.Z - Origin.Z) / Cell));
        public bool Inside(int i, int j, int k) => i >= 0 && j >= 0 && k >= 0 && i < Nx && j < Ny && k < Nz;

        /// <summary>Can a piece's centre be here?</summary>
        public bool CentreCanBe(Vec3 p)
        {
            var (i, j, k) = CellOf(p);
            return !Inside(i, j, k) || Centre[At(i, j, k)];
        }
    }

    /// <param name="bodies">A way to walk each body's triangles, in the robot frame with every joint at zero.</param>
    /// <param name="radiusM">The piece's radius, less whatever it gives when squeezed.</param>
    /// <param name="plugs">
    /// Spaces to treat as full, each belonging to a body: where the simulator itself carries pieces
    /// (an intake's zone). The real opening there is how pieces come in, held by rollers; left open,
    /// pieces already inside would drop back out through it.
    /// </param>
    public static Grid? Solve(IReadOnlyList<Action<Action<Vec3, Vec3, Vec3>>> bodies, double radiusM, double? cellM = null, IReadOnlyList<(Aabb Space, int Body)>? plugs = null)
    {
        double cell = cellM ?? radiusM / 9;
        // Bounds of everything, with room all round for a piece to pass.
        double[] lo = [double.MaxValue, double.MaxValue, double.MaxValue], hi = [double.MinValue, double.MinValue, double.MinValue];
        var extent = new Aabb[bodies.Count];
        for (int index = 0; index < bodies.Count; index++)
        {
            double[] l = [double.MaxValue, double.MaxValue, double.MaxValue], h = [double.MinValue, double.MinValue, double.MinValue];
            bodies[index]((a, b, c) =>
            {
                foreach (var p in new[] { a, b, c })
                {
                    l[0] = Math.Min(l[0], p.X); l[1] = Math.Min(l[1], p.Y); l[2] = Math.Min(l[2], p.Z);
                    h[0] = Math.Max(h[0], p.X); h[1] = Math.Max(h[1], p.Y); h[2] = Math.Max(h[2], p.Z);
                }
            });
            extent[index] = new Aabb(new Vec3(l[0], l[1], l[2]), new Vec3(h[0], h[1], h[2]));
            for (int k = 0; k < 3; k++) { lo[k] = Math.Min(lo[k], l[k]); hi[k] = Math.Max(hi[k], h[k]); }
        }
        if (hi[0] <= lo[0]) return null;
        double margin = 2 * radiusM + 2 * cell;
        var origin = new Vec3(lo[0] - margin, lo[1] - margin, Math.Min(lo[2], 0) - 2 * cell);
        int nx = (int)Math.Ceiling((hi[0] + margin - origin.X) / cell), ny = (int)Math.Ceiling((hi[1] + margin - origin.Y) / cell), nz = (int)Math.Ceiling((hi[2] + margin - origin.Z) / cell);
        int At(int i, int j, int k) => (k * ny + j) * nx + i;

        // Which cells hold geometry, and whose.
        var owner = new short[nx * ny * nz];
        Array.Fill(owner, (short)-1);
        var surface = new float[nx * ny * nz * 6];
        Array.Fill(surface, float.NaN);
        for (short index = 0; index < bodies.Count; index++)
        {
            short label = index;
            bodies[index]((a, b, c) =>
            {
                int n = Math.Max(1, (int)Math.Ceiling(Math.Max((a - b).Length, Math.Max((b - c).Length, (c - a).Length)) / (cell * 0.6)));
                for (int i = 0; i <= n; i++)
                    for (int j = 0; j <= n - i; j++)
                    {
                        var p = a * ((double)i / n) + b * ((double)j / n) + c * ((double)(n - i - j) / n);
                        int x = (int)((p.X - origin.X) / cell), y = (int)((p.Y - origin.Y) / cell), z = (int)((p.Z - origin.Z) / cell);
                        if (x < 0 || y < 0 || z < 0 || x >= nx || y >= ny || z >= nz) continue;
                        int at = At(x, y, z);
                        if (owner[at] < 0) owner[at] = label;
                        int s = at * 6;
                        if (float.IsNaN(surface[s])) { surface[s] = surface[s + 1] = (float)p.X; surface[s + 2] = surface[s + 3] = (float)p.Y; surface[s + 4] = surface[s + 5] = (float)p.Z; continue; }
                        if (p.X < surface[s]) surface[s] = (float)p.X; else if (p.X > surface[s + 1]) surface[s + 1] = (float)p.X;
                        if (p.Y < surface[s + 2]) surface[s + 2] = (float)p.Y; else if (p.Y > surface[s + 3]) surface[s + 3] = (float)p.Y;
                        if (p.Z < surface[s + 4]) surface[s + 4] = (float)p.Z; else if (p.Z > surface[s + 5]) surface[s + 5] = (float)p.Z;
                    }
            });
        }
        foreach (var (space, body) in plugs ?? [])
            for (int k = Math.Max(0, (int)((space.Min.Z - origin.Z) / cell)); k < nz && origin.Z + (k + 0.5) * cell < space.Max.Z; k++)
                for (int j = Math.Max(0, (int)((space.Min.Y - origin.Y) / cell)); j < ny && origin.Y + (j + 0.5) * cell < space.Max.Y; j++)
                    for (int i = Math.Max(0, (int)((space.Min.X - origin.X) / cell)); i < nx && origin.X + (i + 0.5) * cell < space.Max.X; i++)
                        if (owner[At(i, j, k)] < 0) owner[At(i, j, k)] = (short)body;
        // The floor: a piece cannot come up from under it.
        int floor = Math.Max(0, (int)Math.Floor((0 - origin.Z) / cell) - 1);
        const short Ground = short.MaxValue;
        for (int k = 0; k <= floor; k++)
            for (int j = 0; j < ny; j++)
                for (int i = 0; i < nx; i++)
                    if (owner[At(i, j, k)] < 0) owner[At(i, j, k)] = Ground;

        // Offsets within one radius, as runs along x for speed.
        int reach = (int)Math.Ceiling(radiusM / cell);
        var runs = new List<(int Dj, int Dk, int Half)>();
        for (int dk = -reach; dk <= reach; dk++)
            for (int dj = -reach; dj <= reach; dj++)
            {
                double left = radiusM * radiusM / (cell * cell) - dk * dk - dj * dj;
                if (left >= 0) runs.Add((dj, dk, (int)Math.Floor(Math.Sqrt(left))));
            }
        bool[] Grow(Func<int, int, int, bool> seed)
        {
            var grown = new bool[nx * ny * nz];
            for (int k = 0; k < nz; k++)
                for (int j = 0; j < ny; j++)
                    for (int i = 0; i < nx; i++)
                    {
                        if (!seed(i, j, k)) continue;
                        foreach (var (dj, dk, half) in runs)
                        {
                            int y = j + dj, z = k + dk;
                            if (y < 0 || z < 0 || y >= ny || z >= nz) continue;
                            int from = Math.Max(0, i - half), to = Math.Min(nx - 1, i + half);
                            Array.Fill(grown, true, At(from, y, z), to - from + 1);
                        }
                    }
            return grown;
        }

        // A piece's centre cannot be within a radius of any geometry. Only cells on the surface of the
        // geometry need growing: the inside adds nothing.
        bool Surface(int i, int j, int k)
        {
            if (owner[At(i, j, k)] < 0) return false;
            return i == 0 || j == 0 || k == 0 || i == nx - 1 || j == ny - 1 || k == nz - 1 ||
                   owner[At(i - 1, j, k)] < 0 || owner[At(i + 1, j, k)] < 0 || owner[At(i, j - 1, k)] < 0 || owner[At(i, j + 1, k)] < 0 || owner[At(i, j, k - 1)] < 0 || owner[At(i, j, k + 1)] < 0;
        }
        var shut = Grow(Surface);

        // Where the centre can get to from outside.
        var centre = new bool[nx * ny * nz];
        var stack = new Stack<int>();
        void Try(int i, int j, int k)
        {
            if (i < 0 || j < 0 || k < 0 || i >= nx || j >= ny || k >= nz) return;
            int at = At(i, j, k);
            if (centre[at] || shut[at] || owner[at] >= 0) return;
            centre[at] = true;
            stack.Push(at);
        }
        for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) Try(i, j, nz - 1);
        for (int k = 0; k < nz; k++) for (int i = 0; i < nx; i++) { Try(i, 0, k); Try(i, ny - 1, k); }
        for (int k = 0; k < nz; k++) for (int j = 0; j < ny; j++) { Try(0, j, k); Try(nx - 1, j, k); }
        while (stack.Count > 0)
        {
            int at = stack.Pop(), i = at % nx, j = at / nx % ny, k = at / (nx * ny);
            Try(i - 1, j, k); Try(i + 1, j, k); Try(i, j - 1, k); Try(i, j + 1, k); Try(i, j, k - 1); Try(i, j, k + 1);
        }

        // Everything the piece covers as its centre goes everywhere it can. Again only the edge of that region matters.
        bool Edge(int i, int j, int k)
        {
            if (!centre[At(i, j, k)]) return false;
            return i > 0 && !centre[At(i - 1, j, k)] || i < nx - 1 && !centre[At(i + 1, j, k)] || j > 0 && !centre[At(i, j - 1, k)] || j < ny - 1 && !centre[At(i, j + 1, k)] ||
                   k > 0 && !centre[At(i, j, k - 1)] || k < nz - 1 && !centre[At(i, j, k + 1)];
        }
        var covered = Grow(Edge);

        // What is left is solid. Each solid cell goes to the body whose geometry is nearest, spreading outward from the geometry.
        var result = new short[nx * ny * nz];
        Array.Fill(result, (short)-1);
        var queue = new Queue<int>();
        for (int at = 0; at < owner.Length; at++)
            // Geometry is solid whatever the rounding of the grid says about the cell it is in.
            if (owner[at] >= 0 && owner[at] != Ground) { result[at] = owner[at]; queue.Enqueue(at); }
        while (queue.Count > 0)
        {
            int at = queue.Dequeue(), i = at % nx, j = at / nx % ny, k = at / (nx * ny);
            void Spread(int x, int y, int z)
            {
                if (x < 0 || y < 0 || z < 0 || x >= nx || y >= ny || z >= nz) return;
                int to = At(x, y, z);
                if (result[to] >= 0 || covered[to] || centre[to] || owner[to] == Ground) return;
                result[to] = result[at];
                queue.Enqueue(to);
            }
            Spread(i - 1, j, k); Spread(i + 1, j, k); Spread(i, j - 1, k); Spread(i, j + 1, k); Spread(i, j, k - 1); Spread(i, j, k + 1);
        }
        // A ball rolled into an inside corner leaves a rounded fillet of space it never covers. That is
        // not a wall, and as boxes it would be a staircase of hundreds. What is kept, beyond the geometry
        // itself, is only what bridges a gap: space with geometry on both sides of it, along some axis,
        // closer together than a piece is wide.
        int span = (int)Math.Ceiling(2 * radiusM / cell);
        bool Geometry(int i, int j, int k) => i >= 0 && j >= 0 && k >= 0 && i < nx && j < ny && k < nz && owner[At(i, j, k)] >= 0;
        var fillet = new List<int>();
        for (int k = 0; k < nz; k++)
            for (int j = 0; j < ny; j++)
                for (int i = 0; i < nx; i++)
                {
                    int at = At(i, j, k);
                    if (result[at] < 0 || owner[at] >= 0) continue;
                    bool bridges = false;
                    foreach (var (dx, dy, dz) in new[] { (1, 0, 0), (0, 1, 0), (0, 0, 1) })
                    {
                        int before = 0, after = 0;
                        for (int s = 1; s <= span && before == 0; s++) if (Geometry(i - dx * s, j - dy * s, k - dz * s)) before = s;
                        for (int s = 1; s <= span - before && before > 0 && after == 0; s++) if (Geometry(i + dx * s, j + dy * s, k + dz * s)) after = s;
                        if (before > 0 && after > 0) { bridges = true; break; }
                    }
                    if (!bridges) fillet.Add(at);
                }
        foreach (int at in fillet) result[at] = -1;

        return new Grid { Cell = cell, Origin = origin, Nx = nx, Ny = ny, Nz = nz, Owner = result, Centre = centre, Extent = extent, Surface = surface };
    }

    /// <summary>The solid cells of one body inside a region, as boxes.</summary>
    public static List<Aabb> Boxes(Grid grid, int body, Aabb region, int minCells = 4)
    {
        var result = new List<Aabb>();
        // Cells are whole and a plugged space is a round figure; the body's real extent trims both.
        var real = grid.Extent[body];
        if (real.Max.X <= real.Min.X) return result;
        region = new Aabb(
            new Vec3(Math.Max(region.Min.X, real.Min.X), Math.Max(region.Min.Y, real.Min.Y), Math.Max(region.Min.Z, real.Min.Z)),
            new Vec3(Math.Min(region.Max.X, real.Max.X), Math.Min(region.Max.Y, real.Max.Y), Math.Min(region.Max.Z, real.Max.Z)));
        var (i0, j0, k0) = grid.CellOf(region.Min);
        var (i1, j1, k1) = grid.CellOf(region.Max);
        i0 = Math.Max(i0, 0); j0 = Math.Max(j0, 0); k0 = Math.Max(k0, 0);
        i1 = Math.Min(i1, grid.Nx - 1); j1 = Math.Min(j1, grid.Ny - 1); k1 = Math.Min(k1, grid.Nz - 1);
        int nu = i1 - i0 + 1, nv = j1 - j0 + 1;
        if (nu <= 0 || nv <= 0) return result;

        var running = new Dictionary<(int, int, int, int), int>();
        void Close((int I0, int J0, int I1, int J1) r, int from, int to)
        {
            // A face with open space beyond it sits on the real surface, not on the edge of the cell the surface happens to be in.
            int a0 = i0 + r.I0, a1 = i0 + r.I1, b0 = j0 + r.J0, b1 = j0 + r.J1;
            double Face(int which, double edge)
            {
                int total = 0, open = 0;
                double best = which % 2 == 0 ? double.MaxValue : double.MinValue;
                for (int k = which == 4 ? from : which == 5 ? to : from; k <= (which == 4 ? from : to); k++)
                    for (int j = which == 2 ? b0 : which == 3 ? b1 : b0; j <= (which == 2 ? b0 : b1); j++)
                        for (int i = which == 0 ? a0 : which == 1 ? a1 : a0; i <= (which == 0 ? a0 : a1); i++)
                        {
                            total++;
                            int x = i + (which == 0 ? -1 : which == 1 ? 1 : 0), y = j + (which == 2 ? -1 : which == 3 ? 1 : 0), z = k + (which == 4 ? -1 : which == 5 ? 1 : 0);
                            if (!grid.Inside(x, y, z) || grid.Owner[grid.At(x, y, z)] < 0) open++;
                            float value = grid.Surface[grid.At(i, j, k) * 6 + which];
                            if (!float.IsNaN(value)) best = which % 2 == 0 ? Math.Min(best, value) : Math.Max(best, value);
                        }
                return open > 0 && best is > double.MinValue and < double.MaxValue ? best : edge;
            }
            var min = new Vec3(Face(0, grid.Origin.X + a0 * grid.Cell), Face(2, grid.Origin.Y + b0 * grid.Cell), Face(4, grid.Origin.Z + from * grid.Cell));
            var max = new Vec3(Face(1, grid.Origin.X + (a1 + 1) * grid.Cell), Face(3, grid.Origin.Y + (b1 + 1) * grid.Cell), Face(5, grid.Origin.Z + (to + 1) * grid.Cell));
            // Keep it within the region asked for.
            min = new Vec3(Math.Max(min.X, region.Min.X), Math.Max(min.Y, region.Min.Y), Math.Max(min.Z, region.Min.Z));
            max = new Vec3(Math.Min(max.X, region.Max.X), Math.Min(max.Y, region.Max.Y), Math.Min(max.Z, region.Max.Z));
            if (max.X - min.X > 1e-3 && max.Y - min.Y > 1e-3 && max.Z - min.Z > 1e-3) result.Add(new Aabb(min, max));
        }
        for (int k = k0; k <= k1 + 1; k++)
        {
            var next = new Dictionary<(int, int, int, int), int>();
            if (k <= k1)
            {
                var layer = new bool[nu * nv];
                bool any = false;
                for (int j = 0; j < nv; j++)
                    for (int i = 0; i < nu; i++)
                        if (grid.Owner[grid.At(i0 + i, j0 + j, k)] == body) { layer[j * nu + i] = true; any = true; }
                if (any)
                    foreach (var r in CollisionBuilder.Rectangles(layer, nu, nv, minCells))
                        next[r] = running.Remove(r, out int since) ? since : k;
            }
            foreach (var (r, since) in running) Close(r, since, k - 1);
            running = next;
        }
        return result;
    }
}
