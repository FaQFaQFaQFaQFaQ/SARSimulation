// MathD.cs
using System;

public struct Vector3D
{
    public double x, y, z;

    public static Vector3D Zero => new Vector3D(0, 0, 0);

    public Vector3D(double x, double y, double z)
    {
        this.x = x; this.y = y; this.z = z;
    }

    public double this[int axis] => axis == 0 ? x : axis == 1 ? y : z;

    public double Magnitude() => Math.Sqrt(x * x + y * y + z * z);

    public Vector3D Normalized()
    {
        double mag = Magnitude();
        return mag > 0 ? this / mag : Zero;
    }

    public static Vector3D operator +(Vector3D a, Vector3D b) =>
        new Vector3D(a.x + b.x, a.y + b.y, a.z + b.z);

    public static Vector3D operator -(Vector3D a, Vector3D b) =>
        new Vector3D(a.x - b.x, a.y - b.y, a.z - b.z);

    public static Vector3D operator *(Vector3D a, double s) =>
        new Vector3D(a.x * s, a.y * s, a.z * s);

    public static Vector3D operator *(double s, Vector3D a) =>
        new Vector3D(a.x * s, a.y * s, a.z * s);

    public static Vector3D operator /(Vector3D a, double s) =>
        new Vector3D(a.x / s, a.y / s, a.z / s);

    public static double Dot(Vector3D a, Vector3D b) =>
        a.x * b.x + a.y * b.y + a.z * b.z;

    public static Vector3D Cross(Vector3D a, Vector3D b) =>
        new Vector3D(
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x
        );

    public Vector3D Rotate(Vector3D unitAxis, double angle)
    {
        double cosA = Math.Cos(angle);
        double sinA = Math.Sin(angle);
        return this * cosA + Cross(unitAxis, this) * sinA + unitAxis * (Dot(unitAxis, this) * (1 - cosA));
    }

    public UnityEngine.Vector3 ToVector3() =>
        new UnityEngine.Vector3((float)x, (float)y, (float)z);
}

public static class MathD
{
    public const double PI = Math.PI;
    public const double Deg2Rad = PI / 180.0;
    public const double Rad2Deg = 180.0 / PI;
    public static double Acos(double value) => Math.Acos(value);
    public static double Asin(double value) => Math.Asin(value);
    public static double Sqrt(double value) => Math.Sqrt(value);
    public static double Cos(double value) => Math.Cos(value);
    public static double Sin(double value) => Math.Sin(value);
    public static double Atan2(double y, double x) => Math.Atan2(y, x);
    public static double Tan(double value) => Math.Tan(value);
}