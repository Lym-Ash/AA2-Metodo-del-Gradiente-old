using UnityEngine;

namespace AA2.Core
{

    public static class MathUtil
    {
        public const float Deg2Rad = Mathf.PI / 180f;
        public const float Rad2Deg = 180f / Mathf.PI;

        public static float Clamp(float v, float min, float max)
        {
            return v < min ? min : (v > max ? max : v);
        }

        public static float Clamp01(float v)
        {
            return v < 0f ? 0f : (v > 1f ? 1f : v);
        }

        public static float Lerp(float a, float b, float t)
        {
            return a + (b - a) * Clamp01(t);
        }

        public static float WrapDegrees(float degrees)
        {
            float d = degrees % 360f;
            if (d > 180f) d -= 360f;
            if (d <= -180f) d += 360f;
            return d;
        }

        public static float DeltaAngle(float fromDeg, float toDeg)
        {
            return WrapDegrees(toDeg - fromDeg);
        }

        public static float MoveTowards(float current, float target, float maxDelta)
        {
            float diff = target - current;
            if (Mathf.Abs(diff) <= maxDelta) return target;
            return current + Mathf.Sign(diff) * maxDelta;
        }

        public static float SmoothStep(float t)
        {
            t = Clamp01(t);
            return t * t * (3f - 2f * t);
        }

        public static float SmootherStep(float t)
        {
            t = Clamp01(t);
            return t * t * t * (t * (t * 6f - 15f) + 10f);
        }

        public static float Damp(float current, float target, float smoothing, float deltaTime)
        {
            if (smoothing <= 0f) return target;
            float t = 1f - Mathf.Exp(-deltaTime / smoothing);
            return current + (target - current) * t;
        }

        public static Vec3 Damp(Vec3 current, Vec3 target, float smoothing, float deltaTime)
        {
            if (smoothing <= 0f) return target;
            float t = 1f - Mathf.Exp(-deltaTime / smoothing);
            return current + (target - current) * t;
        }
    }
}
