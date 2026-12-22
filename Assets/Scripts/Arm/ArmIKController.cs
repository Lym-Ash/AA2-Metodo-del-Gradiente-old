using AA2.Core;
using AA2.IK;
using AA2.Target;
using UnityEngine;

namespace AA2.Arm
{
    public class ArmIKController : MonoBehaviour
    {
        public OctopusArm arm;
        public Transform target;

        [Header("IK")]
        public int iterationsPerFrame = 8;
        public float learningRate = 0.3f;
        public float maxStepDeg = 6f;
        public float tolerance = 0.02f;

        [Header("Seguimiento")]
        public float followRadius = 0.7f;
        public float targetSmoothing = 0.12f;

        [Header("Agarre")]
        public float lungeRange = 1.8f;
        public float bodyRadius = 0.3f;
        public float lungeSmoothing = 0.05f;
        public float grabTolerance = 0.16f;
        public float closeDuration = 0.2f;
        public float lungeSpeedMultiplier = 7f;

        [Header("Velocidad")]
        public float maxJointSpeedDeg = 8f;
        public float maxLengthSpeed = 0.11f;
        public float stretchMin = 0.65f;
        public float stretchMax = 1.2f;

        public bool Gripped { get; private set; }
        public float Grip { get; private set; }
        public float TipError { get; private set; }
        public bool Lunging { get; private set; }

        Vec3 _smoothedTarget;
        bool _hasTarget;
        bool _closing;
        float _closingTimer;
        float _stretch = 1f;

        void Awake()
        {
            if (arm == null) arm = GetComponent<OctopusArm>();
        }

        void Start()
        {
            ResetArm();
        }

        public void ResetArm()
        {
            _hasTarget = false;
            Lunging = false;
            _closing = false;
            _closingTimer = 0f;
            Gripped = false;
            Grip = 0f;
            _stretch = 1f;

            if (arm != null)
            {
                arm.SetGrip(0f);
                arm.SetAngles(arm.DefaultPose());
                arm.SetLengths(arm.DefaultLengths());
            }
        }

        void Update()
        {
            if (arm == null || target == null) return;

            Vector3 baseWorld = arm.transform.TransformPoint(arm.definition.basePosition);
            Vector3 spiderPosition = target.position;
            Vector3 toSpider = spiderPosition - baseWorld;
            float distanceToSpider = toSpider.magnitude;
            Vector3 dirToBase = distanceToSpider > 0.0001f ? -toSpider / distanceToSpider : Vector3.zero;

            SpiderManTarget spider = target.GetComponent<SpiderManTarget>();

            float range = (spider != null && spider.Held) ? lungeRange * 1.2f : lungeRange;
            if (!Lunging && !Gripped && distanceToSpider <= range) BeginLunge();

            Vector3 desiredPosition;
            float smoothing;
            if (Lunging || Gripped)
            {
                desiredPosition = spiderPosition + dirToBase * bodyRadius;
                smoothing = lungeSmoothing;
            }
            else
            {
                desiredPosition = baseWorld + toSpider.normalized * followRadius;
                smoothing = targetSmoothing;
            }

            Vec3 wanted = Vec3.FromUnity(desiredPosition);
            if (!_hasTarget)
            {
                _smoothedTarget = wanted;
                _hasTarget = true;
            }
            else
            {
                _smoothedTarget = MathUtil.Damp(_smoothedTarget, wanted, smoothing, Time.deltaTime);
            }

            float dt = Mathf.Min(Time.deltaTime, 0.05f);
            float speedMultiplier = (Lunging && !Gripped) ? lungeSpeedMultiplier : 1f;

            float baseLength = 0f;
            for (int j = 0; j < arm.JointCount; j++) baseLength += arm.definition.segmentLengths[j];

            float targetLength = Mathf.Clamp(
                Vector3.Distance(baseWorld, desiredPosition),
                baseLength * stretchMin,
                baseLength * stretchMax);
            float currentLength = _stretch * baseLength;
            currentLength = Mathf.MoveTowards(currentLength, targetLength, maxLengthSpeed * arm.JointCount * speedMultiplier * dt);
            _stretch = currentLength / baseLength;

            float[] angles = arm.Angles;
            float[] lengths = arm.Lengths;
            int n = arm.JointCount;

            float[] currentAngles = new float[n];
            for (int j = 0; j < n; j++)
            {
                currentAngles[j] = angles[j];
                lengths[j] = arm.definition.segmentLengths[j] * _stretch;
            }

            IKParameters parameters = IKParameters.Default;
            parameters.iterations = iterationsPerFrame;
            parameters.learningRate = learningRate;
            parameters.maxStepRad = maxStepDeg * MathUtil.Deg2Rad;
            parameters.tolerance = tolerance;

            GradientDescentIK.Solve(arm, _smoothedTarget, angles, lengths, parameters);

            float maxAngleDelta = maxJointSpeedDeg * speedMultiplier * dt;
            for (int j = 0; j < n; j++)
            {
                angles[j] = Mathf.MoveTowards(currentAngles[j], angles[j], maxAngleDelta);
            }

            arm.SetAngles(angles);
            arm.SetLengths(lengths);

            TipError = Vec3.Distance(arm.EndEffector, wanted);

            if (Gripped)
            {
                arm.SetGrip(1f);
                return;
            }

            if (!Lunging) return;

            if (!_closing && TipError <= grabTolerance)
            {
                _closing = true;
                _closingTimer = 0f;
                if (spider != null) spider.BeginHold();
            }

            if (_closing)
            {
                if (TipError > grabTolerance * 2.5f)
                {
                    _closing = false;
                    _closingTimer = 0f;
                    Grip = 0f;
                    arm.SetGrip(0f);
                    if (spider != null) spider.EndHold();
                    Debug.Log("[AA2] " + arm.definition.id + " suelta en t=" + Time.time.ToString("F2"));
                    return;
                }

                _closingTimer += Time.deltaTime;
                Grip = Mathf.Clamp01(_closingTimer / Mathf.Max(0.01f, closeDuration));
                arm.SetGrip(Grip);
                if (Grip >= 1f)
                {
                    Gripped = true;
                    Debug.Log("[AA2] " + arm.definition.id + " agarrado en t=" + Time.time.ToString("F2"));
                }
            }
        }

        void BeginLunge()
        {
            Lunging = true;
            Debug.Log("[AA2] " + arm.definition.id + " se lanza en t=" + Time.time.ToString("F2"));
        }
    }
}
