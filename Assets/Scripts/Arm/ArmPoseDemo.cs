using UnityEngine;

namespace AA2.Arm
{

    public class ArmPoseDemo : MonoBehaviour
    {
        public OctopusArm[] arms;

        [Header("Ondulación")]
        public float speed = 1.1f;
        public float amplitude = 28f;
        public float baseAngle = 24f;
        public float armPhase = 0.8f;
        public float jointPhase = 0.55f;

        float[] _buffer;

        void Update()
        {
            if (arms == null || arms.Length == 0) return;

            float t = Time.time * speed;
            for (int a = 0; a < arms.Length; a++)
            {
                OctopusArm arm = arms[a];
                if (arm == null) continue;

                int n = arm.JointCount;
                if (_buffer == null || _buffer.Length < n) _buffer = new float[n];

                for (int j = 0; j < n; j++)
                {
                    _buffer[j] = baseAngle + amplitude * Mathf.Sin(t + a * armPhase + j * jointPhase);
                }

                arm.SetAngles(_buffer);
            }
        }
    }
}
