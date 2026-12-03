using ScreamSim.Core.Geometry;

namespace ScreamSim.Core.Game;

/// <summary>Flight of a ball through air: gravity, drag, and the lift a spinning ball makes.</summary>
public static class Ballistics
{
    public const double Gravity = 9.80665, AirDensity = 1.2, SphereDragCoefficient = 0.47;

    /// <summary>Drag force on a ball, newtons, opposing its velocity.</summary>
    public static Vec3 Drag(Vec3 velocity, double diameterM)
    {
        double area = System.Math.PI * diameterM * diameterM / 4;
        return velocity * (-0.5 * AirDensity * SphereDragCoefficient * area * velocity.Length);
    }

    /// <summary>
    /// Magnus force on a spinning ball, newtons: sideways to its flight, toward the side whose
    /// surface moves with the airflow. Backspin lifts. The lift coefficient follows the usual
    /// fit to sphere measurements, 1 / (2 + v / (spin x radius)): about a third when the surface
    /// moves as fast as the ball flies.
    /// </summary>
    public static Vec3 Magnus(Vec3 velocity, Vec3 spin, double diameterM)
    {
        double v = velocity.Length;
        var across = spin.Cross(velocity);
        if (v < 1e-6 || across.Length < 1e-9) return Vec3.Zero;
        double surface = across.Length / v * diameterM / 2;      // surface speed of the spin that is square to the flight
        double lift = 1 / (2 + v / surface);
        double area = System.Math.PI * diameterM * diameterM / 4;
        return across.Normalized() * (0.5 * AirDensity * lift * area * v * v);
    }

    /// <summary>
    /// How far along the floor a ball has travelled when it comes down through a height, or null if
    /// it never gets that high. Launched in the x-z plane from a height, with backspin whose surface
    /// speed is <paramref name="spinRatio"/> times the launch speed.
    /// </summary>
    public static double? RangeAtHeight(double speed, double angleDeg, double fromHeight, double atHeight, double diameterM, double massKg, double spinRatio = 0)
    {
        var spin = new Vec3(0, -spinRatio * speed / (diameterM / 2), 0);
        double a = angleDeg * System.Math.PI / 180;
        var p = new Vec3(0, 0, fromHeight);
        var v = new Vec3(speed * System.Math.Cos(a), 0, speed * System.Math.Sin(a));
        const double dt = 0.001;
        for (int i = 0; i < 10000; i++)
        {
            var accel = (Drag(v, diameterM) + Magnus(v, spin, diameterM)) / massKg + new Vec3(0, 0, -Gravity);
            var next = p + v * dt + accel * (0.5 * dt * dt);
            v += accel * dt;
            if (v.Z < 0 && p.Z >= atHeight && next.Z < atHeight)
                return p.X + (next.X - p.X) * (p.Z - atHeight) / (p.Z - next.Z);
            if (next.Z < 0) return null;
            p = next;
        }
        return null;
    }
}
