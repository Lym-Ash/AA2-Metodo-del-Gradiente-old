using AA2.Arm;
using AA2.Core;
using AA2.IK;
using UnityEditor;
using UnityEngine;

namespace AA2.EditorTools
{

    public static class IKSelfTest
    {
        [MenuItem("AA2/Verificar IK (descenso de gradiente)")]
        public static void Run()
        {
            GameObject testObject = new GameObject("IK_TestArm");
            OctopusArm arm = testObject.AddComponent<OctopusArm>();
            arm.Build();

            const int targets = 40;
            int passed = 0;
            int limitViolations = 0;
            float maxError = 0f;
            float sumError = 0f;
            float minExtensionSeen = 0f;
            float maxExtensionSeen = 0f;

            for (int t = 0; t < targets; t++)
            {
                float theta = Hash01(t * 3 + 1) * Mathf.PI * 2f;
                float phi = Mathf.Acos(2f * Hash01(t * 3 + 2) - 1f);
                float radius = 0.2f + Hash01(t * 3 + 3) * 0.75f;

                Vector3 target = new Vector3(
                    Mathf.Sin(phi) * Mathf.Cos(theta),
                    Mathf.Cos(phi),
                    Mathf.Sin(phi) * Mathf.Sin(theta)) * radius;
                target += new Vector3(0f, 2.0f, 0.9f);

                float[] angles = arm.DefaultPose();
                float[] lengths = arm.DefaultLengths();

                float totalBaseLength = 0f;
                for (int j = 0; j < arm.JointCount; j++) totalBaseLength += arm.definition.segmentLengths[j];
                float distance = (target - arm.definition.basePosition).magnitude;
                float scale = Mathf.Clamp(distance / totalBaseLength, 0.65f, 1.2f);
                for (int j = 0; j < lengths.Length; j++) lengths[j] = arm.definition.segmentLengths[j] * scale;

                IKParameters parameters = IKParameters.Default;
                parameters.iterations = 300;
                parameters.learningRate = 0.3f;
                parameters.tolerance = 0.01f;

                GradientDescentIK.Solve(arm, Vec3.FromUnity(target), angles, lengths, parameters);

                for (int j = 0; j < angles.Length; j++)
                {
                    if (angles[j] < arm.definition.minAngleDeg - 1e-3f ||
                        angles[j] > arm.definition.maxAngleDeg + 1e-3f)
                    {
                        limitViolations++;
                    }

                    float baseLength = arm.definition.segmentLengths[j];
                    float ratio = lengths[j] / baseLength;
                    if (ratio < 1f + arm.definition.minExtension - 1e-4f ||
                        ratio > 1f + arm.definition.maxExtension + 1e-4f)
                    {
                        limitViolations++;
                    }

                    float extension = ratio - 1f;
                    if (extension < minExtensionSeen) minExtensionSeen = extension;
                    if (extension > maxExtensionSeen) maxExtensionSeen = extension;
                }

                float error = Vec3.Distance(arm.ComputeEndEffectorFor(angles, lengths), Vec3.FromUnity(target));
                maxError = Mathf.Max(maxError, error);
                sumError += error;
                if (error < 0.13f && !float.IsNaN(error)) passed++;
            }

            Object.DestroyImmediate(testObject);

            string summary = "passed=" + passed + "/" + targets +
                             " maxError=" + maxError.ToString("F4") +
                             " avgError=" + (sumError / targets).ToString("F4") +
                             " limitViolations=" + limitViolations +
                             " extensionRange=[" + minExtensionSeen.ToString("F2") + ", " + maxExtensionSeen.ToString("F2") + "]";

            if (passed == targets && limitViolations == 0)
            {
                Debug.Log("[AA2] IK SELF-TEST OK — " + summary);
            }
            else
            {
                Debug.LogError("[AA2] IK SELF-TEST FAILED — " + summary);
                if (Application.isBatchMode)
                    throw new System.Exception("AA2 IK self-test failed: " + summary);
            }
        }

        static float Hash01(int seed)
        {
            uint x = (uint)seed;
            x ^= x >> 16;
            x *= 0x7feb352du;
            x ^= x >> 15;
            x *= 0x846ca68bu;
            x ^= x >> 16;
            return (x & 0xffffff) / 16777216f;
        }
    }
}
