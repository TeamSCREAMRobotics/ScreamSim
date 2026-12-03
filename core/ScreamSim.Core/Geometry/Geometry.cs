namespace ScreamSim.Core.Geometry;

/// <summary>Double-precision 2-vector in the floor plane.</summary>
public readonly record struct Vec2(double X, double Y)
{
    public static readonly Vec2 Zero = new(0, 0);

    public static Vec2 operator +(Vec2 a, Vec2 b) => new(a.X + b.X, a.Y + b.Y);
    public static Vec2 operator -(Vec2 a, Vec2 b) => new(a.X - b.X, a.Y - b.Y);
    public static Vec2 operator *(Vec2 a, double s) => new(a.X * s, a.Y * s);
    public static Vec2 operator /(Vec2 a, double s) => new(a.X / s, a.Y / s);

    public double Dot(Vec2 b) => X * b.X + Y * b.Y;
    /// <summary>Z component of the 3D cross product.</summary>
    public double Cross(Vec2 b) => X * b.Y - Y * b.X;
    public double Length => System.Math.Sqrt(Dot(this));
    public Vec2 Rotate(double radians)
    {
        double c = System.Math.Cos(radians), s = System.Math.Sin(radians);
        return new Vec2(c * X - s * Y, s * X + c * Y);
    }
}

/// <summary>Double-precision 3-vector. Metres unless stated otherwise.</summary>
public readonly record struct Vec3(double X, double Y, double Z)
{
    public static readonly Vec3 Zero = new(0, 0, 0);
    public static readonly Vec3 UnitZ = new(0, 0, 1);

    public static Vec3 operator +(Vec3 a, Vec3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vec3 operator -(Vec3 a, Vec3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vec3 operator -(Vec3 a) => new(-a.X, -a.Y, -a.Z);
    public static Vec3 operator *(Vec3 a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    public static Vec3 operator *(double s, Vec3 a) => a * s;
    public static Vec3 operator /(Vec3 a, double s) => new(a.X / s, a.Y / s, a.Z / s);

    public double Dot(Vec3 b) => X * b.X + Y * b.Y + Z * b.Z;
    public Vec3 Cross(Vec3 b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
    public double Length => System.Math.Sqrt(Dot(this));
    public Vec3 Normalized() => Length > 1e-12 ? this / Length : Zero;
    public double[] ToArray() => [X, Y, Z];
    public static Vec3 FromArray(IReadOnlyList<double> a) => new(a[0], a[1], a[2]);
}

/// <summary>Row-major 3x3 rotation matrix acting on column vectors.</summary>
public readonly record struct Mat3(
    double M00, double M01, double M02,
    double M10, double M11, double M12,
    double M20, double M21, double M22)
{
    public static readonly Mat3 Identity = new(1, 0, 0, 0, 1, 0, 0, 0, 1);

    /// <summary>URDF fixed-axis roll, pitch, yaw: R = Rz(yaw) * Ry(pitch) * Rx(roll).</summary>
    public static Mat3 FromRpy(double roll, double pitch, double yaw)
    {
        double cr = System.Math.Cos(roll), sr = System.Math.Sin(roll);
        double cp = System.Math.Cos(pitch), sp = System.Math.Sin(pitch);
        double cy = System.Math.Cos(yaw), sy = System.Math.Sin(yaw);
        return new Mat3(
            cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
            -sp, cp * sr, cp * cr);
    }

    /// <summary>Rotation by an angle about a unit axis (Rodrigues' formula).</summary>
    public static Mat3 FromAxisAngle(Vec3 axis, double radians)
    {
        double c = System.Math.Cos(radians), s = System.Math.Sin(radians), t = 1 - c;
        double x = axis.X, y = axis.Y, z = axis.Z;
        return new Mat3(
            t * x * x + c, t * x * y - s * z, t * x * z + s * y,
            t * x * y + s * z, t * y * y + c, t * y * z - s * x,
            t * x * z - s * y, t * y * z + s * x, t * z * z + c);
    }

    public static Vec3 operator *(Mat3 m, Vec3 v) => new(
        m.M00 * v.X + m.M01 * v.Y + m.M02 * v.Z,
        m.M10 * v.X + m.M11 * v.Y + m.M12 * v.Z,
        m.M20 * v.X + m.M21 * v.Y + m.M22 * v.Z);

    public static Mat3 operator *(Mat3 a, Mat3 b) => new(
        a.M00 * b.M00 + a.M01 * b.M10 + a.M02 * b.M20, a.M00 * b.M01 + a.M01 * b.M11 + a.M02 * b.M21, a.M00 * b.M02 + a.M01 * b.M12 + a.M02 * b.M22,
        a.M10 * b.M00 + a.M11 * b.M10 + a.M12 * b.M20, a.M10 * b.M01 + a.M11 * b.M11 + a.M12 * b.M21, a.M10 * b.M02 + a.M11 * b.M12 + a.M12 * b.M22,
        a.M20 * b.M00 + a.M21 * b.M10 + a.M22 * b.M20, a.M20 * b.M01 + a.M21 * b.M11 + a.M22 * b.M21, a.M20 * b.M02 + a.M21 * b.M12 + a.M22 * b.M22);

    public Mat3 Transpose() => new(M00, M10, M20, M01, M11, M21, M02, M12, M22);

    /// <summary>Row-major, nine values.</summary>
    public double[] ToArray() => [M00, M01, M02, M10, M11, M12, M20, M21, M22];
    public static Mat3 FromArray(IReadOnlyList<double> a) => new(a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8]);
}

/// <summary>Rigid transform: p_parent = R * p_child + T.</summary>
public readonly record struct Pose(Mat3 R, Vec3 T)
{
    public static readonly Pose Identity = new(Mat3.Identity, Vec3.Zero);

    public static Pose FromXyzRpy(Vec3 xyz, Vec3 rpy) => new(Mat3.FromRpy(rpy.X, rpy.Y, rpy.Z), xyz);

    /// <summary>Compose: (a * b) maps b's child frame into a's parent frame.</summary>
    public static Pose operator *(Pose a, Pose b) => new(a.R * b.R, a.R * b.T + a.T);

    public Vec3 Apply(Vec3 p) => R * p + T;
    public Vec3 Rotate(Vec3 v) => R * v;
    public Pose Inverse()
    {
        var rt = R.Transpose();
        return new Pose(rt, -(rt * T));
    }
}
