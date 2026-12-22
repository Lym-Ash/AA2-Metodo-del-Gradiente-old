using AA2.Arm;
using AA2.Core;
using UnityEngine;

namespace AA2.IK
{
    /// <summary>Parámetros del descenso de gradiente.</summary>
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

    /// <summary>
    /// Cinemática inversa por descenso de gradiente sobre ángulos Y longitudes.
    ///
    ///   E(θ, l) = 1/2 · ‖FK(θ, l) − objetivo‖² + λ/2 · Σ (l_j − l0_j)²
    ///   ∂E/∂θ_j = (FK − p) · ∂FK/∂θ_j
    ///   ∂E/∂l_j = (FK − p) · ∂FK/∂l_j + λ (l_j − l0_j)
    ///   θ ← θ − α ∇θE ;  l ← l − β ∇lE
    ///
    /// El Jacobiano se obtiene por diferencias finitas y el paso se acepta solo
    /// si reduce el error (búsqueda de línea que reduce el paso a la mitad). Los
    /// ángulos y las longitudes se recortan siempre a sus límites. El término de
    /// regularización hace que el brazo se encoja hacia su longitud base cuando
    /// no necesita estar estirado.
    /// </summary>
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

                    // Sesgo de postura: atrae los ángulos hacia una pose de reposo
                    // (una onda que recorre el brazo) para que no se quede rígido.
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

                float currentEnergy = Energy(errorSq, lengths, arm.definition, p, optimizeLengths);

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
                    float candidateEnergy = Energy(candidateSq, trialLengths, arm.definition, p, optimizeLengths);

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

        static float Energy(float errorSq, float[] lengths, ArmDefinition definition, IKParameters p, bool optimizeLengths)
        {
            float energy = 0.5f * errorSq;
            if (!optimizeLengths) return energy;

            for (int j = 0; j < lengths.Length; j++)
            {
                float deviation = lengths[j] - definition.segmentLengths[j];
                energy += 0.5f * p.lengthRegularization * deviation * deviation;
            }
            return energy;
        }
    }
}
