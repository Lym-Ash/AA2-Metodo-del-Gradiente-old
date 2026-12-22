using AA2.Arm;
using AA2.Core;
using UnityEngine;

namespace AA2.IK
{
    public struct IKParameters
    {
        public int iterations;
        public float learningRate;
        public float epsilonRad;
        public float maxStepRad;
        public float tolerance;

        public static IKParameters Default
        {
            get
            {
                return new IKParameters
                {
                    iterations = 8,
                    learningRate = 0.6f,
                    epsilonRad = 0.01f,
                    maxStepRad = 0.12f,
                    tolerance = 0.02f
                };
            }
        }
    }

    public static class GradientDescentIK
    {
        public static float Solve(OctopusArm arm, Vec3 target, float[] angles, float[] lengths, IKParameters p)
        {
            int n = arm.JointCount;
            float[] trial = new float[n];
            float epsilonDeg = p.epsilonRad * MathUtil.Rad2Deg;

            for (int j = 0; j < n; j++) angles[j] = arm.definition.ClampAngle(angles[j]);

            Vec3 tip = arm.ComputeEndEffectorFor(angles, lengths);
            float error = (tip - target).Magnitude;

            for (int iter = 0; iter < p.iterations; iter++)
            {
                if (error <= p.tolerance) break;

                Vec3 residual = tip - target;

                for (int j = 0; j < n; j++)
                {
                    float old = angles[j];
                    angles[j] = old + epsilonDeg;
                    Vec3 perturbed = arm.ComputeEndEffectorFor(angles, lengths);
                    angles[j] = old;

                    Vec3 derivative = (perturbed - tip) / p.epsilonRad;
                    float gradient = Vec3.Dot(derivative, residual);
                    float stepRad = Mathf.Clamp(-p.learningRate * gradient, -p.maxStepRad, p.maxStepRad);
                    trial[j] = arm.definition.ClampAngle(old + stepRad * MathUtil.Rad2Deg);
                }

                for (int j = 0; j < n; j++) angles[j] = trial[j];

                tip = arm.ComputeEndEffectorFor(angles, lengths);
                error = (tip - target).Magnitude;
            }

            return error;
        }
    }
}
