using AA2.Core;
using AA2.IK;
using AA2.Target;
using UnityEngine;

namespace AA2.Arm
{
    /// <summary>
    /// Controla un brazo con IK por descenso de gradiente (ángulos + longitudes)
    /// para que su pinza siga al objetivo. El resultado del solver pasa por una
    /// dinámica de muelle-amortiguador por articulación (arranque y parada
    /// suaves, con un poco de inercia) y por límites de velocidad y extensión.
    /// Gestiona también la máquina de estados de agarre:
    /// abierta → cerrando → agarrada.
    /// </summary>
    public class ArmIKController : MonoBehaviour
    {
        public OctopusArm arm;
        public Transform target;
        public Vector3 targetOffset = Vector3.zero;

        [Header("IK")]
        public int iterationsPerFrame = 8;
        public float learningRate = 0.6f;
        public float maxStepDeg = 12f;
        public float tolerance = 0.02f;

        [Header("Velocidad articular y de extensión")]
        [Tooltip("Límite de giro por segundo de cada articulación (grados).")]
        public float maxJointSpeedDeg = 8f;

        [Tooltip("Límite de cambio de longitud por segundo de cada segmento (m).")]
        public float maxLengthSpeed = 0.11f;

        [Header("Dinámica (muelle)")]
        [Tooltip("Frecuencia natural del muelle por articulación (rad/s).")]
        public float springFrequency = 4.5f;

        [Range(0f, 1.5f)]
        public float springDamping = 0.75f;

        [Header("Onda de postura")]
        [Tooltip("Onda sinusoidal que recorre las articulaciones y sesga la pose del IK (grados).")]
        public float waveAmplitudeDeg = 7f;
        public float waveSpeed = 2.2f;
        public float waveJointPhase = 0.8f;
        public float wavePhase = 0f;
        public float angleRegularization = 0.25f;

        [Header("Suavizado y agarre")]
        public float targetSmoothing = 0.2f;
        public float grabRadius = 0.24f;
        public float closeDuration = 0.3f;

        [Header("Aproximación lateral")]
        [Tooltip("Si está activo, cada brazo ataca desde su propio lado (dirección base → objetivo, en 3D).")]
        public bool sideOffset = true;
        public float sideOffsetRadius = 0.22f;
        public float sideOffsetHeight = 0.05f;

        public bool Gripped { get; private set; }
        public float Grip { get; private set; }
        public float TipError { get; private set; }

        Vec3 _smoothedTarget;
        bool _hasTarget;
        bool _closing;
        float _closingTimer;
        float[] _angleVelocity;
        float[] _lengthVelocity;
        float[] _defaultPose;
        float[] _restPose;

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
            _closing = false;
            _closingTimer = 0f;
            Gripped = false;
            Grip = 0f;

            if (arm != null)
            {
                arm.SetGrip(0f);
                arm.SetAngles(arm.DefaultPose());
                arm.SetLengths(arm.DefaultLengths());

                int n = arm.JointCount;
                _angleVelocity = new float[n];
                _lengthVelocity = new float[n];
                _defaultPose = arm.DefaultPose();
                _restPose = new float[n];
            }
        }

        void Update()
        {
            if (arm == null || target == null) return;

            Vector3 desiredPosition;
            if (sideOffset)
            {
                Vector3 baseWorld = arm.transform.TransformPoint(arm.definition.basePosition);
                Vector3 toBase = baseWorld - target.position;
                if (toBase.sqrMagnitude < 0.0001f) toBase = Vector3.zero;
                else toBase.Normalize();
                desiredPosition = target.position + toBase * sideOffsetRadius + Vector3.up * sideOffsetHeight;
            }
            else
            {
                desiredPosition = target.position + targetOffset;
            }

            Vec3 wanted = Vec3.FromUnity(desiredPosition);
            if (!_hasTarget)
            {
                _smoothedTarget = wanted;
                _hasTarget = true;
            }
            else
            {
                _smoothedTarget = MathUtil.Damp(_smoothedTarget, wanted, targetSmoothing, Time.deltaTime);
            }

            float[] angles = arm.Angles;
            float[] lengths = arm.Lengths;
            int n = arm.JointCount;

            if (_angleVelocity == null || _angleVelocity.Length != n)
            {
                _angleVelocity = new float[n];
                _lengthVelocity = new float[n];
            }

            float[] currentAngles = new float[n];
            float[] currentLengths = new float[n];
            for (int j = 0; j < n; j++)
            {
                currentAngles[j] = angles[j];
                currentLengths[j] = lengths[j];
            }

            IKParameters parameters = IKParameters.Default;
            parameters.iterations = iterationsPerFrame;
            parameters.learningRate = learningRate;
            parameters.maxStepRad = maxStepDeg * MathUtil.Deg2Rad;
            parameters.tolerance = tolerance;
            parameters.angleRegularization = angleRegularization;

            if (_defaultPose == null || _defaultPose.Length != n)
            {
                _defaultPose = arm.DefaultPose();
                _restPose = new float[n];
            }

            float waveTime = Time.time * waveSpeed + wavePhase;
            for (int j = 0; j < n; j++)
            {
                _restPose[j] = _defaultPose[j] +
                               waveAmplitudeDeg * Mathf.Sin(waveTime + j * waveJointPhase);
            }

            GradientDescentIK.Solve(arm, _smoothedTarget, angles, lengths, parameters, _restPose);

            float dt = Mathf.Min(Time.deltaTime, 0.05f);
            if (dt > 0f)
            {
                float k = springFrequency * springFrequency;
                float c = 2f * springDamping * springFrequency;
                float maxAngleDelta = maxJointSpeedDeg * dt;
                float maxLengthDelta = maxLengthSpeed * dt;

                for (int j = 0; j < n; j++)
                {
                    _angleVelocity[j] += (k * (angles[j] - currentAngles[j]) - c * _angleVelocity[j]) * dt;
                    float nextAngle = currentAngles[j] + _angleVelocity[j] * dt;
                    nextAngle = Mathf.MoveTowards(currentAngles[j], nextAngle, maxAngleDelta);
                    _angleVelocity[j] = (nextAngle - currentAngles[j]) / dt;
                    angles[j] = nextAngle;

                    _lengthVelocity[j] += (k * (lengths[j] - currentLengths[j]) - c * _lengthVelocity[j]) * dt;
                    float nextLength = currentLengths[j] + _lengthVelocity[j] * dt;
                    nextLength = Mathf.MoveTowards(currentLengths[j], nextLength, maxLengthDelta);
                    _lengthVelocity[j] = (nextLength - currentLengths[j]) / dt;
                    lengths[j] = nextLength;
                }
            }

            arm.SetAngles(angles);
            arm.SetLengths(lengths);

            TipError = Vec3.Distance(arm.EndEffector, wanted);

            if (Gripped)
            {
                arm.SetGrip(1f);
                return;
            }

            if (!_closing && TipError <= grabRadius)
            {
                _closing = true;
            }

            if (_closing)
            {
                if (TipError > grabRadius * 2.2f)
                {
                    _closing = false;
                    _closingTimer = 0f;
                    Grip = 0f;
                    arm.SetGrip(0f);
                    return;
                }

                _closingTimer += Time.deltaTime;
                Grip = Mathf.Clamp01(_closingTimer / Mathf.Max(0.01f, closeDuration));
                arm.SetGrip(Grip);
                if (Grip >= 1f)
                {
                    Gripped = true;
                    if (target != null)
                    {
                        SpiderManTarget spider = target.GetComponent<SpiderManTarget>();
                        if (spider != null) spider.SetHeld(true);
                    }
                    Debug.Log("[AA2] " + arm.definition.id + " agarrado en t=" + Time.time.ToString("F2"));
                }
            }
        }
    }
}
