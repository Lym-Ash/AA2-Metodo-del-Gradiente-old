using System;

namespace AA2.Core
{

    public struct Vec3
    {
        public float x, y, z;

        public Vec3(float x, float y, float z)
        {
            this.x = x;
            this.y = y;
            this.z = z;
        }

        public static readonly Vec3 Zero = new Vec3(0f, 0f, 0f);
        public static readonly Vec3 UnitX = new Vec3(1f, 0f, 0f);
        public static readonly Vec3 UnitY = new Vec3(0f, 1f, 0f);
        public static readonly Vec3 UnitZ = new Vec3(0f, 0f, 1f);

        public static Vec3 operator +(Vec3 a, Vec3 b)
        {
            return new Vec3(a.x + b.x, a.y + b.y, a.z + b.z);
        }

        public static Vec3 operator -(Vec3 a, Vec3 b)
        {
            return new Vec3(a.x - b.x, a.y - b.y, a.z - b.z);
        }

        public static Vec3 operator -(Vec3 a)
        {
            return new Vec3(-a.x, -a.y, -a.z);
        }

        public static Vec3 operator *(Vec3 a, float s)
        {
            return new Vec3(a.x * s, a.y * s, a.z * s);
        }

        public static Vec3 operator *(float s, Vec3 a)
        {
            return new Vec3(a.x * s, a.y * s, a.z * s);
        }

        public static Vec3 operator /(Vec3 a, float s)
        {
            return new Vec3(a.x / s, a.y / s, a.z / s);
        }

        public float this[int i]
        {
            get
            {
                if (i == 0) return x;
                if (i == 1) return y;
                return z;
            }
        }

        public float SqrMagnitude
        {
            get { return x * x + y * y + z * z; }
        }

        public float Magnitude
        {
            get { return (float)Math.Sqrt(x * x + y * y + z * z); }
        }

        public Vec3 Normalized
        {
            get
            {
                float m = Magnitude;
                return m > 1e-8f ? this / m : Zero;
            }
        }

        public static float Dot(Vec3 a, Vec3 b)
        {
            return a.x * b.x + a.y * b.y + a.z * b.z;
        }

        public static Vec3 Cross(Vec3 a, Vec3 b)
        {
            return new Vec3(
                a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x);
        }

        public static float Distance(Vec3 a, Vec3 b)
        {
            return (a - b).Magnitude;
        }

        public static Vec3 Lerp(Vec3 a, Vec3 b, float t)
        {
            return new Vec3(
                a.x + (b.x - a.x) * t,
                a.y + (b.y - a.y) * t,
                a.z + (b.z - a.z) * t);
        }

        public UnityEngine.Vector3 ToUnity()
        {
            return new UnityEngine.Vector3(x, y, z);
        }

        public static Vec3 FromUnity(UnityEngine.Vector3 v)
        {
            return new Vec3(v.x, v.y, v.z);
        }

        public override string ToString()
        {
            return "(" + x.ToString("F3") + ", " + y.ToString("F3") + ", " + z.ToString("F3") + ")";
        }
    }
}
