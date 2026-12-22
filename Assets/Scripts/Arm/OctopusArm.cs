using AA2.Core;
using AA2.Kinematics;
using UnityEngine;

namespace AA2.Arm
{
    /// <summary>
    /// Brazo mecánico procedural de N articulaciones con segmentos extensibles.
    ///
    /// La parte visible es un tubo continuo y afinado que se genera por código
    /// (anillos a lo largo de la cadena de bisagras): no hay eslabones ni bolas
    /// de articulación, así el brazo se lee como un tentáculo. La cinemática
    /// directa se calcula con la librería propia (Mat4/Vec3) y debe coincidir con
    /// la posición real de la pinza; el editor lo verifica.
    /// </summary>
    [DisallowMultipleComponent]
    public class OctopusArm : MonoBehaviour
    {
        public ArmDefinition definition = new ArmDefinition();

        [Header("Materiales")]
        public Material segmentMaterial;
        public Material jointMaterial;
        public Material pincerMaterial;

        [Header("Tubo")]
        public int tubeSides = 10;
        public int ringsPerSegment = 4;

        Transform[] _hinges;
        Transform _tip;
        Transform[] _jaws;
        float[] _angles;
        float[] _lengths;
        float _grip;
        bool _built;

        Mesh _tubeMesh;
        Transform _tubeTransform;

        public int JointCount
        {
            get { return definition.JointCount; }
        }

        public float[] Angles
        {
            get { return _angles; }
        }

        public float[] Lengths
        {
            get { return _lengths; }
        }

        public Transform Tip
        {
            get { return _tip; }
        }

        /// <summary>Apertura de la pinza: 0 = abierta, 1 = cerrada.</summary>
        public float Grip
        {
            get { return _grip; }
        }

        void Awake()
        {
            Build();
            SetAngles(DefaultPose());
            SetLengths(DefaultLengths());
        }

        /// <summary>Ángulos iniciales: todos suaves y positivos, con un pequeño rizo.</summary>
        public float[] DefaultPose()
        {
            float[] pose = new float[JointCount];
            for (int i = 0; i < pose.Length; i++)
            {
                pose[i] = definition.poseSign * definition.initialAngleDeg * (1f + 0.25f * i);
            }
            return pose;
        }

        /// <summary>Longitudes iniciales: las longitudes base de la definición.</summary>
        public float[] DefaultLengths()
        {
            float[] lengths = new float[JointCount];
            for (int i = 0; i < lengths.Length; i++) lengths[i] = definition.segmentLengths[i];
            return lengths;
        }

        /// <summary>Crea toda la jerarquía. Se puede llamar desde el editor.</summary>
        public void Build()
        {
            ClearChildren();

            Transform baseTransform = new GameObject("Base").transform;
            baseTransform.SetParent(transform, false);
            baseTransform.localPosition = definition.basePosition;
            baseTransform.localRotation = Quaternion.Euler(definition.baseEuler);

            int n = JointCount;
            _hinges = new Transform[n];
            _angles = new float[n];
            _lengths = DefaultLengths();

            Transform parent = baseTransform;
            for (int i = 0; i < n; i++)
            {
                Transform hinge = new GameObject("Joint_" + i).transform;
                hinge.SetParent(parent, false);
                hinge.localPosition = i == 0 ? Vector3.zero : new Vector3(0f, definition.segmentLengths[i - 1], 0f);
                hinge.localRotation = Quaternion.identity;
                _hinges[i] = hinge;
                parent = hinge;
            }

            _tip = new GameObject("Tip").transform;
            _tip.SetParent(parent, false);
            _tip.localPosition = new Vector3(0f, definition.segmentLengths[n - 1], 0f);

            BuildPincer(_tip, definition.SegmentRadius(n - 1) * 0.9f);
            BuildTube();
            ApplyLengthsToTransforms();
            UpdateTubeMesh();

            _built = true;
        }

        /// <summary>Fija los ángulos (los recorta a los límites) y actualiza la jerarquía y el tubo.</summary>
        public void SetAngles(float[] angles)
        {
            if (!_built) Build();
            for (int i = 0; i < _hinges.Length; i++)
            {
                float raw = (angles != null && i < angles.Length) ? angles[i] : 0f;
                _angles[i] = definition.ClampAngle(raw);
                _hinges[i].localRotation = Quaternion.AngleAxis(_angles[i], JointAxis(i).ToUnity());
            }
            UpdateTubeMesh();
        }

        /// <summary>Fija las longitudes (las recorta a los límites) y actualiza la jerarquía y el tubo.</summary>
        public void SetLengths(float[] lengths)
        {
            if (!_built) Build();
            for (int i = 0; i < _hinges.Length; i++)
            {
                float raw = (lengths != null && i < lengths.Length) ? lengths[i] : definition.segmentLengths[i];
                _lengths[i] = definition.ClampLength(i, raw);
            }
            ApplyLengthsToTransforms();
            UpdateTubeMesh();
        }

        void ApplyLengthsToTransforms()
        {
            for (int i = 1; i < _hinges.Length; i++)
            {
                _hinges[i].localPosition = new Vector3(0f, _lengths[i - 1], 0f);
            }
            if (_tip != null)
            {
                _tip.localPosition = new Vector3(0f, _lengths[_lengths.Length - 1], 0f);
            }
        }

        /// <summary>Eje de rotación local de cada articulación: Y para la de guiñada, Z para el resto.</summary>
        public Vec3 JointAxis(int index)
        {
            return index == definition.yawJointIndex ? Vec3.UnitY : Vec3.UnitZ;
        }

        /// <summary>
        /// Cinemática directa propia: M = base · R(eje, θ0) · T(l0) · R(eje, θ1) · T(l1) …
        /// Devuelve la matriz del extremo y rellena las posiciones de cada articulación.
        /// </summary>
        public Mat4 ComputeEndEffector(out Vec3[] jointPositions)
        {
            return ComputeChain(_angles, _lengths, out jointPositions);
        }

        /// <summary>FK pura con ángulos y longitudes dados, sin tocar la jerarquía ni asignar memoria.</summary>
        public Vec3 ComputeEndEffectorFor(float[] angles, float[] lengths)
        {
            int n = JointCount;
            Mat4 parentPose = Mat4.FromPositionRotation(
                Vec3.FromUnity(transform.position),
                transform.rotation);

            Mat4 m = parentPose * Mat4.FromPositionRotation(
                Vec3.FromUnity(definition.basePosition),
                Quaternion.Euler(definition.baseEuler));

            for (int i = 0; i < n; i++)
            {
                float angle = (angles != null && i < angles.Length) ? angles[i] : 0f;
                float length = (lengths != null && i < lengths.Length) ? lengths[i] : definition.segmentLengths[i];
                m = m * Mat4.RotAxisAngle(JointAxis(i), angle * MathUtil.Deg2Rad);
                m = m * Mat4.Translate(0f, length, 0f);
            }

            return m.T;
        }

        Mat4 ComputeChain(float[] angles, float[] lengths, out Vec3[] jointPositions)
        {
            int n = JointCount;
            jointPositions = new Vec3[n + 1];

            Mat4 parentPose = Mat4.FromPositionRotation(
                Vec3.FromUnity(transform.position),
                transform.rotation);

            Mat4 m = parentPose * Mat4.FromPositionRotation(
                Vec3.FromUnity(definition.basePosition),
                Quaternion.Euler(definition.baseEuler));

            jointPositions[0] = m.T;

            for (int i = 0; i < n; i++)
            {
                float angle = (angles != null && i < angles.Length) ? angles[i] : 0f;
                float length = (lengths != null && i < lengths.Length) ? lengths[i] : definition.segmentLengths[i];
                m = m * Mat4.RotAxisAngle(JointAxis(i), angle * MathUtil.Deg2Rad);
                m = m * Mat4.Translate(0f, length, 0f);
                jointPositions[i + 1] = m.T;
            }

            return m;
        }

        /// <summary>Fija la apertura de la pinza (0 abierta, 1 cerrada) con interpolación suave.</summary>
        public void SetGrip(float t)
        {
            _grip = Mathf.Clamp01(t);
            if (_jaws == null) return;

            for (int i = 0; i < _jaws.Length; i++)
            {
                if (_jaws[i] == null) continue;
                int side = i == 0 ? -1 : 1;
                float openAngle = side * 32f;
                float closedAngle = -side * 14f;
                float angle = Mathf.Lerp(openAngle, closedAngle, _grip);
                _jaws[i].localRotation = Quaternion.Euler(angle, 0f, 0f);
            }
        }

        public Vec3 EndEffector
        {
            get
            {
                Vec3[] unused;
                return ComputeEndEffector(out unused).T;
            }
        }

        /// <summary>Error entre la FK propia y la posición real de la pinza (para validación).</summary>
        public float FkTipError()
        {
            Vec3[] joints;
            Vec3 fk = ComputeEndEffector(out joints).T;
            return Vec3.Distance(fk, Vec3.FromUnity(_tip.position));
        }

        void BuildTube()
        {
            GameObject tube = new GameObject("Tubo");
            tube.transform.SetParent(transform, false);
            _tubeTransform = tube.transform;

            MeshFilter filter = tube.AddComponent<MeshFilter>();
            MeshRenderer renderer = tube.AddComponent<MeshRenderer>();
            renderer.sharedMaterial = segmentMaterial;

            _tubeMesh = new Mesh();
            _tubeMesh.name = "Tentaculo_" + definition.id;
            filter.sharedMesh = _tubeMesh;

            int k = Mathf.Max(1, ringsPerSegment);
            int ringCount = JointCount * k + 1;
            int sides = Mathf.Max(3, tubeSides);
            int vertexCount = ringCount * sides;

            _tubeMesh.vertices = new Vector3[vertexCount];
            _tubeMesh.normals = new Vector3[vertexCount];

            // Cada Quad se añade en los dos sentidos para que el tubo se vea
            // desde cualquier lado; el exterior siempre queda frontal.
            int[] triangles = new int[(ringCount - 1) * sides * 12];
            int t = 0;
            for (int r = 0; r < ringCount - 1; r++)
            {
                for (int s = 0; s < sides; s++)
                {
                    int s2 = (s + 1) % sides;
                    int a = r * sides + s;
                    int b = r * sides + s2;
                    int c = (r + 1) * sides + s;
                    int d = (r + 1) * sides + s2;

                    triangles[t++] = a; triangles[t++] = b; triangles[t++] = c;
                    triangles[t++] = a; triangles[t++] = c; triangles[t++] = b;
                    triangles[t++] = b; triangles[t++] = d; triangles[t++] = c;
                    triangles[t++] = b; triangles[t++] = c; triangles[t++] = d;
                }
            }
            _tubeMesh.triangles = triangles;
        }

        void UpdateTubeMesh()
        {
            if (_tubeMesh == null || _hinges == null) return;

            int n = JointCount;
            int k = Mathf.Max(1, ringsPerSegment);
            int sides = Mathf.Max(3, tubeSides);
            int ringCount = n * k + 1;
            int vertexCount = ringCount * sides;

            Vector3[] vertices = new Vector3[vertexCount];
            Vector3[] normals = new Vector3[vertexCount];

            int v = 0;
            for (int r = 0; r < ringCount; r++)
            {
                int segment = r / k;
                float t = (r % k) / (float)k;
                if (segment >= n)
                {
                    segment = n - 1;
                    t = 1f;
                }

                Transform hinge = _hinges[segment];
                Vector3 centerWorld = hinge.TransformPoint(0f, t * _lengths[segment], 0f);
                Vector3 axisX = hinge.right;
                Vector3 axisZ = hinge.forward;

                float u = (segment + t) / n;
                float baseRadius = Mathf.Lerp(definition.startRadius, definition.endRadius, u);
                // Perfil de segmentos: estrecho en las articulaciones y abombado
                // en el centro de cada segmento, para que se lea como brazo
                // mecánico articulado y no como un tubo liso.
                float rib = 0.78f + 0.34f * Mathf.Sin(Mathf.PI * t);
                float radius = baseRadius * rib;

                for (int s = 0; s < sides; s++)
                {
                    float angle = s * 2f * Mathf.PI / sides;
                    Vector3 radialWorld = axisX * Mathf.Cos(angle) + axisZ * Mathf.Sin(angle);
                    Vector3 pointWorld = centerWorld + radialWorld * radius;

                    vertices[v] = transform.InverseTransformPoint(pointWorld);
                    normals[v] = transform.InverseTransformDirection(radialWorld).normalized;
                    v++;
                }
            }

            _tubeMesh.vertices = vertices;
            _tubeMesh.normals = normals;
            _tubeMesh.RecalculateBounds();
        }

        void BuildPincer(Transform parent, float radius)
        {
            _jaws = new Transform[2];
            for (int i = 0; i < 2; i++)
            {
                int side = i == 0 ? -1 : 1;
                GameObject jaw = GameObject.CreatePrimitive(PrimitiveType.Cube);
                jaw.name = side < 0 ? "Pincer_A" : "Pincer_B";
                jaw.transform.SetParent(parent, false);
                jaw.transform.localPosition = new Vector3(0f, 0.06f, side * radius * 0.7f);
                jaw.transform.localScale = new Vector3(radius * 0.9f, 0.18f, radius * 0.5f);
                StripCollider(jaw);
                Paint(jaw, pincerMaterial != null ? pincerMaterial : jointMaterial);
                _jaws[i] = jaw.transform;
            }
            SetGrip(0f);
        }

        void ClearChildren()
        {
            for (int i = transform.childCount - 1; i >= 0; i--)
            {
                Object child = transform.GetChild(i).gameObject;
                if (Application.isPlaying) Destroy(child);
                else DestroyImmediate(child);
            }
            _jaws = null;
            _tubeMesh = null;
            _tubeTransform = null;
            _grip = 0f;
            _built = false;
        }

        static void StripCollider(GameObject go)
        {
            Collider collider = go.GetComponent<Collider>();
            if (collider == null) return;
            if (Application.isPlaying) Destroy(collider);
            else DestroyImmediate(collider);
        }

        static void Paint(GameObject go, Material material)
        {
            if (material == null) return;
            MeshRenderer renderer = go.GetComponent<MeshRenderer>();
            if (renderer != null) renderer.sharedMaterial = material;
        }

        void OnDrawGizmos()
        {
            if (!_built || _angles == null) return;

            Vec3[] joints;
            ComputeEndEffector(out joints);

            Gizmos.color = new Color(1f, 0.55f, 0.1f, 0.9f);
            for (int i = 0; i < joints.Length - 1; i++)
            {
                Gizmos.DrawLine(joints[i].ToUnity(), joints[i + 1].ToUnity());
            }

            Gizmos.color = Color.yellow;
            Gizmos.DrawWireSphere(joints[joints.Length - 1].ToUnity(), 0.12f);
        }
    }
}
