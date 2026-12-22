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
        public int lineSearchSteps;

        [Header("Estiramiento")]
        public float learningRateLength;
        public float maxLengthStep;
        public float lengthEpsilon;
        public float lengthRegularization;

        [Header("Postura")]
        public float angleRegularization;

        public static IKParameters Default
        {
            get
            {
                return new IKParameters
                {
                    iterations = 8,
                    learningRate = 0.6f,
                    epsilonRad = 0.01f,
                    maxStepRad = 0.22f,
                    tolerance = 0.02f,
                    lineSearchSteps = 4,
                    learningRateLength = 0.14f,
                    maxLengthStep = 0.06f,
                    lengthEpsilon = 0.005f,
                    lengthRegularization = 0.06f,
                    angleRegularization = 0.25f
                };
            }
        }
    }

    public static class GradientDescentIK
    {
        public static float Solve(OctopusArm arm, Vec3 target, float[] angles, float[] lengths, IKParameters p, float[] restAngles = null)
        {
            int n = arm.JointCount;
            float[] trialAngles = new float[n];
            float[] trialLengths = new float[n];
            float[] gradientAngles = new float[n];
            float[] gradientLengths = new float[n];
            bool optimizeLengths = lengths != null;

            for (int j = 0; j < n; j++)
            {
                angles[j] = arm.definition.ClampAngle(angles[j]);
                if (optimizeLengths) lengths[j] = arm.definition.ClampLength(j, lengths[j]);
            }

            float perturbDeg = p.epsilonRad * MathUtil.Rad2Deg;
            Vec3 tip = arm.ComputeEndEffectorFor(angles, lengths);
            float errorSq = (tip - target).SqrMagnitude;

            for (int iter = 0; iter < p.iterations; iter++)
            {
                if (Mathf.Sqrt(errorSq) <= p.tolerance) break;

                Vec3 residual = tip - target;

                for (int j = 0; j < n; j++)
                {
                    float old = angles[j];
                    angles[j] = old + perturbDeg;
                    Vec3 perturbed = arm.ComputeEndEffectorFor(angles, lengths);
                    angles[j] = old;
                    Vec3 derivative = (perturbed - tip) / p.epsilonRad;
                    float gradient = Vec3.Dot(derivative, residual);

                    if (restAngles != null && j < restAngles.Length)
                    {
                        gradient += p.angleRegularization * (old - restAngles[j]) * MathUtil.Deg2Rad;
                    }

                    gradientAngles[j] = gradient;
                }

                if (optimizeLengths)
                {
                    for (int j = 0; j < n; j++)
                    {
                        float old = lengths[j];
                        lengths[j] = old + p.lengthEpsilon;
                        Vec3 perturbed = arm.ComputeEndEffectorFor(angles, lengths);
                        lengths[j] = old;
                        Vec3 derivative = (perturbed - tip) / p.lengthEpsilon;
                        gradientLengths[j] = Vec3.Dot(derivative, residual) +
                            p.lengthRegularization * (old - arm.definition.segmentLengths[j]);
                    }
                }

                float currentEnergy = Energy(errorSq, lengths, angles, restAngles, arm.definition, p, optimizeLengths);

                bool accepted = false;
                float scale = 1f;
                for (int ls = 0; ls < p.lineSearchSteps && !accepted; ls++)
                {
                    for (int j = 0; j < n; j++)
                    {
                        float deltaRad = -p.learningRate * scale * gradientAngles[j];
                        deltaRad = Mathf.Clamp(deltaRad, -p.maxStepRad, p.maxStepRad);
                        trialAngles[j] = arm.definition.ClampAngle(angles[j] + deltaRad * MathUtil.Rad2Deg);

                        if (optimizeLengths)
                        {
                            float deltaLength = -p.learningRateLength * scale * gradientLengths[j];
                            deltaLength = Mathf.Clamp(deltaLength, -p.maxLengthStep, p.maxLengthStep);
                            trialLengths[j] = arm.definition.ClampLength(j, lengths[j] + deltaLength);
                        }
                    }

                    Vec3 candidate = arm.ComputeEndEffectorFor(trialAngles, trialLengths);
                    float candidateSq = (candidate - target).SqrMagnitude;
                    float candidateEnergy = Energy(candidateSq, trialLengths, trialAngles, restAngles, arm.definition, p, optimizeLengths);

                    if (candidateEnergy < currentEnergy - 1e-7f)
                    {
                        for (int j = 0; j < n; j++)
                        {
                            angles[j] = trialAngles[j];
                            if (optimizeLengths) lengths[j] = trialLengths[j];
                        }
                        tip = candidate;
                        errorSq = candidateSq;
                        accepted = true;
                    }
                    else
                    {
                        scale *= 0.5f;
                    }
                }

                if (!accepted) break;
            }

            return Mathf.Sqrt(errorSq);
        }

        static float Energy(float errorSq, float[] lengths, float[] angles, float[] restAngles, ArmDefinition definition, IKParameters p, bool optimizeLengths)
        {
            float energy = 0.5f * errorSq;

            if (optimizeLengths)
            {
                for (int j = 0; j < lengths.Length; j++)
                {
                    float deviation = lengths[j] - definition.segmentLengths[j];
                    energy += 0.5f * p.lengthRegularization * deviation * deviation;
                }
            }

            if (angles != null && restAngles != null)
            {
                for (int j = 0; j < angles.Length && j < restAngles.Length; j++)
                {
                    float deviation = (angles[j] - restAngles[j]) * MathUtil.Deg2Rad;
                    energy += 0.5f * p.angleRegularization * deviation * deviation;
                }
            }

            return energy;
        }
    }
}
