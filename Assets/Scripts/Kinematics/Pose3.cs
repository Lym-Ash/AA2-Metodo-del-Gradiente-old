using AA2.Core;

namespace AA2.Kinematics
{

    public struct Pose3
    {
        public Vec3 Position;
        public Mat4 Rotation;

        public Pose3(Vec3 position, Mat4 rotation)
        {
            Position = position;
            Rotation = rotation;
        }

        public static readonly Pose3 Identity = new Pose3(Vec3.Zero, Mat4.Identity);

        public static Pose3 FromMatrix(Mat4 m)
        {
            return new Pose3(m.T, new Mat4(m.R0, m.R1, m.R2, Vec3.Zero));
        }

        public Mat4 ToMatrix()
        {
            return new Mat4(Rotation.R0, Rotation.R1, Rotation.R2, Position);
        }

        public Vec3 Right
        {
            get { return Rotation.Column(0); }
        }

        public Vec3 Up
        {
            get { return Rotation.Column(1); }
        }

        public Vec3 Forward
        {
            get { return Rotation.Column(2); }
        }

        public static Pose3 FromUnity(UnityEngine.Vector3 position, UnityEngine.Quaternion rotation)
        {
            return new Pose3(Vec3.FromUnity(position), Mat4.FromPositionRotation(Vec3.FromUnity(position), rotation));
        }

        public UnityEngine.Vector3 UnityPosition
        {
            get { return Position.ToUnity(); }
        }

        public UnityEngine.Quaternion UnityRotation
        {
            get { return Rotation.ToQuaternion(); }
        }
    }
}
