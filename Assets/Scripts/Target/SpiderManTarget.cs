using UnityEngine;

namespace AA2.Target
{

    public class SpiderManTarget : MonoBehaviour
    {
        [Header("Área de saltos (caja)")]
        public Vector3 min = new Vector3(-1.0f, 1.8f, 0.5f);
        public Vector3 max = new Vector3(1.0f, 2.9f, 1.9f);

        [Header("Salto")]
        public float jumpDuration = 0.65f;
        public float jumpArcHeight = 0.6f;
        public float pauseMin = 0.05f;
        public float pauseMax = 0.2f;
        public float minJumpDistance = 0.85f;

        [Header("Captura")]
        public Vector3 holdPoint = new Vector3(0f, 2.1f, 0.9f);
        public float captureDuration = 0.85f;
        public float struggleAmplitude = 0.04f;

        [Header("Estado")]
        public bool frozen;
        public Vector3 startPoint = new Vector3(0f, 2.9f, 1.2f);

        public bool Held
        {
            get { return _holders > 0 || _captured; }
        }

        bool _jumping;
        int _holders;
        bool _captured;
        float _jumpT;
        float _pauseTimer;
        float _heldTime;
        float _captureT;
        Vector3 _from;
        Vector3 _to;
        Vector3 _position;
        Vector3 _captureFrom;

        void Start()
        {
            ResetTarget();
        }

        public void ResetTarget()
        {
            _jumping = false;
            _holders = 0;
            _captured = false;
            _jumpT = 0f;
            _heldTime = 0f;
            _captureT = 0f;
            _from = startPoint;
            _to = _from;
            _position = _from;
            transform.position = _position;
            _pauseTimer = pauseMin;
        }

        public void BeginHold()
        {
            if (_captured) return;

            _holders++;
            if (_holders == 1)
            {
                _heldTime = 0f;
                _jumping = false;
            }
        }

        public void EndHold()
        {
            if (_captured) return;
            if (_holders > 0) _holders--;
        }

        public void BeginCapture()
        {
            if (_captured) return;

            _captured = true;
            _captureT = 0f;
            _captureFrom = transform.position;
            _jumping = false;
        }

        Vector3 SamplePoint()
        {
            return new Vector3(
                Random.Range(min.x, max.x),
                Random.Range(min.y, max.y),
                Random.Range(min.z, max.z));
        }

        void Update()
        {
            if (_captured)
            {
                _captureT += Time.deltaTime / Mathf.Max(0.05f, captureDuration);
                float t = Mathf.SmoothStep(0f, 1f, Mathf.Clamp01(_captureT));
                _position = Vector3.Lerp(_captureFrom, holdPoint, t);
                transform.position = _position;
                return;
            }

            if (frozen) return;

            if (_holders > 0)
            {
                _heldTime += Time.deltaTime;

                _position = Vector3.MoveTowards(_position, holdPoint, 0.5f * Time.deltaTime);

                float a = struggleAmplitude;
                Vector3 wiggle = new Vector3(
                    Mathf.Sin(_heldTime * 19f) * a,
                    Mathf.Sin(_heldTime * 23f) * a * 0.6f,
                    Mathf.Cos(_heldTime * 17f) * a);
                transform.position = _position + wiggle;
                return;
            }

            if (_jumping)
            {
                _jumpT += Time.deltaTime / Mathf.Max(0.05f, jumpDuration);
                float t = Mathf.Clamp01(_jumpT);
                _position = Vector3.Lerp(_from, _to, t) + Vector3.up * (Mathf.Sin(t * Mathf.PI) * jumpArcHeight);
                transform.position = _position;

                Vector3 direction = _to - _from;
                direction.y = 0f;
                if (direction.sqrMagnitude > 0.0001f)
                {
                    transform.rotation = Quaternion.Euler(0f, Mathf.Atan2(direction.x, direction.z) * Mathf.Rad2Deg, 0f);
                }

                if (t >= 1f)
                {
                    _jumping = false;
                    _position = _to;
                    transform.position = _position;
                    _pauseTimer = Random.Range(pauseMin, pauseMax);
                }
                return;
            }

            _pauseTimer -= Time.deltaTime;
            if (_pauseTimer <= 0f) StartJump();
        }

        void StartJump()
        {
            _from = _position;

            Vector3 target = SamplePoint();
            for (int tries = 0; tries < 8 && (target - _from).magnitude < minJumpDistance; tries++)
            {
                target = SamplePoint();
            }

            _to = target;
            _jumpT = 0f;
            _jumping = true;
        }
    }
}
