using AA2.Core;
using AA2.IK;
using AA2.Target;
using UnityEngine;

namespace AA2.Arm
{
    /// <summary>
    /// Controla un brazo con IK por descenso de gradiente (ángulos + longitudes).
    ///
    /// Dos modos:
    ///  - SEGUIMIENTO: el brazo apunta en la dirección de Spider-Man pero se
    ///    queda a una distancia fija de su base (followRadius). Así "sigue su
    ///    movimiento" sin entrar en su espacio ni atravesarlo.
    ///  - AGARRE: cuando Spider-Man entra en el alcance del brazo, el brazo se
    ///    lanza hacia la superficie de su cuerpo (bodyRadius desde su centro),
    ///    cierra la pinza y lo sujeta. A partir de ahí Spider-Man deja de saltar.
    /// La salida del solver pasa por un muelle-amortiguador y por límites de
    /// velocidad; durante el lanzamiento los límites se multiplican.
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

        [Header("Seguimiento (apuntar sin tocar)")]
        [Tooltip("Radio (m) desde la base del brazo al que se queda apuntando en modo seguimiento.")]
        public float followRadius = 0.7f;
        public float targetSmoothing = 0.2f;

        [Header("Agarre")]
        [Tooltip("Distancia (m) base-centro de Spider-Man por debajo de la cual el brazo se lanza a agarrarlo.")]
        public float lungeRange = 2.05f;
        [Tooltip("Distancia (m) desde el centro de Spider-Man a la que se coloca la punta de la pinza al agarrar.")]
        public float bodyRadius = 0.3f;
        public float lungeSmoothing = 0.05f;
        public float grabTolerance = 0.12f;
        public float closeDuration = 0.25f;
        [Tooltip("Multiplicador de los límites de velocidad mientras el brazo se lanza.")]
        public float lungeSpeedMultiplier = 3.5f;

        [Header("Velocidad articular y de extensión")]
        public float maxJointSpeedDeg = 8f;

        [Tooltip("Límite de cambio de longitud por segundo de cada segmento (m).")]
        public float maxLengthSpeed = 0.11f;

        [Header("Dinámica (muelle)")]
        public float springFrequency = 4.5f;

        [Range(0f, 1.5f)]
        public float springDamping = 0.75f;

        [Header("Onda de postura")]
        public float waveAmplitudeDeg = 7f;
        public float waveSpeed = 2.2f;
        public float waveJointPhase = 0.8f;
        public float wavePhase = 0f;
        public float angleRegularization = 0.25f;

        public bool Gripped { get; private set; }
        public float Grip { get; private set; }
        public float TipError { get; private set; }
        public bool Lunging { get; private set; }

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
            Lunging = false;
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

            Vector3 baseWorld = arm.transform.TransformPoint(arm.definition.basePosition);
            Vector3 spiderPosition = target.position;
            Vector3 toSpider = spiderPosition - baseWorld;
            float distanceToSpider = toSpider.magnitude;
            Vector3 dirToBase = distanceToSpider > 0.0001f
                ? -toSpider / distanceToSpider
                : Vector3.zero;

            SpiderManTarget spider = target.GetComponent<SpiderManTarget>();

            // ¿Entra en el alcance? Entonces el brazo se lanza a agarrarlo.
            // Si Spider-Man ya está sujeto por otro brazo, los demás tienen un
            // alcance algo mayor para rodearlo y sujetarlo también.
            float range = (spider != null && spider.Held) ? lungeRange * 1.2f : lungeRange;
            if (!Lunging && !Gripped && distanceToSpider <= range)
            {
                BeginLunge();
            }

            Vector3 desiredPosition;
            float smoothing;
            if (Lunging || Gripped)
            {
                // Punta sobre la superficie del cuerpo de Spider-Man, por el lado
                // del brazo: la pinza se cierra alrededor de su cuerpo.
                desiredPosition = spiderPosition + dirToBase * bodyRadius;
                smoothing = lungeSmoothing;
            }
            else
            {
                // Seguimiento: apuntar en su dirección quedándose a followRadius
                // de la base. El brazo nunca invade el espacio de Spider-Man.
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
                float speedMultiplier = (Lunging && !Gripped) ? lungeSpeedMultiplier : 1f;
                float maxAngleDelta = maxJointSpeedDeg * speedMultiplier * dt;
                float maxLengthDelta = maxLengthSpeed * speedMultiplier * dt;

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

            if (!Lunging) return;

            if (!_closing && TipError <= grabTolerance)
            {
                _closing = true;
                _closingTimer = 0f;
            }

            if (_closing)
            {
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

            if (target != null)
            {
                SpiderManTarget spider = target.GetComponent<SpiderManTarget>();
                if (spider != null) spider.SetHeld(true);
            }
        }
    }
}
