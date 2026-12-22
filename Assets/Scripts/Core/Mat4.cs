using UnityEngine;

namespace AA2.Core
{

    public struct Mat4
    {
        public Vec3 R0, R1, R2;
        public Vec3 T;

        public Mat4(Vec3 r0, Vec3 r1, Vec3 r2, Vec3 t)
        {
            R0 = r0; R1 = r1; R2 = r2; T = t;
        }

        public static readonly Mat4 Identity =
            new Mat4(Vec3.UnitX, Vec3.UnitY, Vec3.UnitZ, Vec3.Zero);

        public Vec3 Column(int j)
        {
            return new Vec3(R0[j], R1[j], R2[j]);
        }

        public static Mat4 operator *(Mat4 a, Mat4 b)
        {
            Vec3 b0 = b.Column(0), b1 = b.Column(1), b2 = b.Column(2);
            return new Mat4(
                new Vec3(Vec3.Dot(a.R0, b0), Vec3.Dot(a.R0, b1), Vec3.Dot(a.R0, b2)),
                new Vec3(Vec3.Dot(a.R1, b0), Vec3.Dot(a.R1, b1), Vec3.Dot(a.R1, b2)),
                new Vec3(Vec3.Dot(a.R2, b0), Vec3.Dot(a.R2, b1), Vec3.Dot(a.R2, b2)),
                new Vec3(Vec3.Dot(a.R0, b.T) + a.T.x,
                         Vec3.Dot(a.R1, b.T) + a.T.y,
                         Vec3.Dot(a.R2, b.T) + a.T.z));
        }

        public Vec3 TransformPoint(Vec3 p)
        {
            return new Vec3(
                R0.x * p.x + R0.y * p.y + R0.z * p.z + T.x,
                R1.x * p.x + R1.y * p.y + R1.z * p.z + T.y,
                R2.x * p.x + R2.y * p.y + R2.z * p.z + T.z);
        }

        public Vec3 TransformDirection(Vec3 v)
        {
            return new Vec3(
                R0.x * v.x + R0.y * v.y + R0.z * v.z,
                R1.x * v.x + R1.y * v.y + R1.z * v.z,
                R2.x * v.x + R2.y * v.y + R2.z * v.z);
        }

        public Mat4 InverseRigid()
        {
            Vec3 r0 = new Vec3(R0.x, R1.x, R2.x);
            Vec3 r1 = new Vec3(R0.y, R1.y, R2.y);
            Vec3 r2 = new Vec3(R0.z, R1.z, R2.z);
            Vec3 t = new Vec3(
                -(r0.x * T.x + r0.y * T.y + r0.z * T.z),
                -(r1.x * T.x + r1.y * T.y + r1.z * T.z),
                -(r2.x * T.x + r2.y * T.y + r2.z * T.z));
            return new Mat4(r0, r1, r2, t);
        }

        public static Mat4 Translate(float x, float y, float z)
        {
            return new Mat4(Vec3.UnitX, Vec3.UnitY, Vec3.UnitZ, new Vec3(x, y, z));
        }

        public static Mat4 RotX(float rad)
        {
            float c = Mathf.Cos(rad), s = Mathf.Sin(rad);
            return new Mat4(
                new Vec3(1f, 0f, 0f),
                new Vec3(0f, c, -s),
                new Vec3(0f, s, c),
                Vec3.Zero);
        }

        public static Mat4 RotY(float rad)
        {
            float c = Mathf.Cos(rad), s = Mathf.Sin(rad);
            return new Mat4(
                new Vec3(c, 0f, s),
                new Vec3(0f, 1f, 0f),
                new Vec3(-s, 0f, c),
                Vec3.Zero);
        }

        public static Mat4 RotZ(float rad)
        {
            float c = Mathf.Cos(rad), s = Mathf.Sin(rad);
            return new Mat4(
                new Vec3(c, -s, 0f),
                new Vec3(s, c, 0f),
                new Vec3(0f, 0f, 1f),
                Vec3.Zero);
        }

        public static Mat4 RotAxisAngle(Vec3 axis, float rad)
        {
            Vec3 k = axis * (1f / axis.Magnitude);
            float c = Mathf.Cos(rad), s = Mathf.Sin(rad);
            float v = 1f - c;
            float kx = k.x, ky = k.y, kz = k.z;

            return new Mat4(
                new Vec3(kx * kx * v + c, kx * ky * v - kz * s, kx * kz * v + ky * s),
                new Vec3(ky * kx * v + kz * s, ky * ky * v + c, ky * kz * v - kx * s),
                new Vec3(kz * kx * v - ky * s, kz * ky * v + kx * s, kz * kz * v + c),
                Vec3.Zero);
        }

        public static Mat4 FromPositionRotation(Vec3 position, Quaternion rotation)
        {
            Matrix4x4 m = Matrix4x4.Rotate(rotation);
            return new Mat4(
                new Vec3(m.m00, m.m01, m.m02),
                new Vec3(m.m10, m.m11, m.m12),
                new Vec3(m.m20, m.m21, m.m22),
                position);
        }

        public Quaternion ToQuaternion()
        {
            float m00 = R0.x, m01 = R0.y, m02 = R0.z;
            float m10 = R1.x, m11 = R1.y, m12 = R1.z;
            float m20 = R2.x, m21 = R2.y, m22 = R2.z;

            float trace = m00 + m11 + m22;
            float qw, qx, qy, qz;

            if (trace > 0f)
            {
                float s = Mathf.Sqrt(trace + 1f) * 2f;
                qw = 0.25f * s;
                qx = (m21 - m12) / s;
                qy = (m02 - m20) / s;
                qz = (m10 - m01) / s;
            }
            else if (m00 > m11 && m00 > m22)
            {
                float s = Mathf.Sqrt(1f + m00 - m11 - m22) * 2f;
                qw = (m21 - m12) / s;
                qx = 0.25f * s;
                qy = (m01 + m10) / s;
                qz = (m02 + m20) / s;
            }
            else if (m11 > m22)
            {
                float s = Mathf.Sqrt(1f + m11 - m00 - m22) * 2f;
                qw = (m02 - m20) / s;
                qx = (m01 + m10) / s;
                qy = 0.25f * s;
                qz = (m12 + m21) / s;
            }
            else
            {
                float s = Mathf.Sqrt(1f + m22 - m00 - m11) * 2f;
                qw = (m10 - m01) / s;
                qx = (m02 + m20) / s;
                qy = (m12 + m21) / s;
                qz = 0.25f * s;
            }

            return new Quaternion(qx, qy, qz, qw).normalized;
        }

        public Matrix4x4 ToUnityMatrix()
        {
            Matrix4x4 m = Matrix4x4.identity;
            m.m00 = R0.x; m.m01 = R0.y; m.m02 = R0.z; m.m03 = T.x;
            m.m10 = R1.x; m.m11 = R1.y; m.m12 = R1.z; m.m13 = T.y;
            m.m20 = R2.x; m.m21 = R2.y; m.m22 = R2.z; m.m23 = T.z;
            return m;
        }
    }
}
