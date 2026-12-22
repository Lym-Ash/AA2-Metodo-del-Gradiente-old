using System;
using UnityEngine;

namespace AA2.Arm
{
    /// <summary>
    /// Descripción geométrica de un brazo: cadena de N articulaciones de revolución
    /// (eje Z local) con longitudes decrecientes, más la pose de la base en el cuerpo.
    /// Es serializable para poder ajustarla desde el inspector.
    /// </summary>
    [Serializable]
    public class ArmDefinition
    {
        public string id = "Brazo";

        [Header("Base (relativa al cuerpo)")]
        public Vector3 basePosition = new Vector3(0f, 1.7f, 0f);
        public Vector3 baseEuler = new Vector3(65f, 0f, 0f);

        [Header("Segmentos")]
        public float[] segmentLengths = { 0.45f, 0.40f, 0.35f, 0.30f, 0.26f, 0.22f };

        [Header("Límites articulares (grados)")]
        public float minAngleDeg = -120f;
        public float maxAngleDeg = 120f;

        [Header("Ejes")]
        [Tooltip("Índice de la articulación que gira sobre el eje Y local (giro/guía). Las demás giran sobre Z local.")]
        public int yawJointIndex = 0;

        [Header("Grosor")]
        public float startRadius = 0.15f;
        public float endRadius = 0.055f;

        [Header("Extensión (estiramiento)")]
        [Tooltip("Cada segmento puede variar su longitud entre (1 + minExtension) y (1 + maxExtension) veces su longitud base.")]
        public float minExtension = -0.35f;
        public float maxExtension = 0.22f;

        [Header("Pose inicial")]
        public float initialAngleDeg = 8f;
        [Tooltip("Signo del rizo inicial: +1 o -1 para que los pares izquierda/derecha sean simétricos.")]
        public float poseSign = 1f;

        public int JointCount
        {
            get { return segmentLengths != null ? segmentLengths.Length : 0; }
        }

        public float TotalLength
        {
            get
            {
                float total = 0f;
                if (segmentLengths == null) return total;
                for (int i = 0; i < segmentLengths.Length; i++) total += segmentLengths[i];
                return total;
            }
        }

        public float SegmentRadius(int index)
        {
            if (JointCount <= 1) return startRadius;
            float t = index / (float)(JointCount - 1);
            return Mathf.Lerp(startRadius, endRadius, t);
        }

        public float ClampAngle(float degrees)
        {
            return Mathf.Clamp(degrees, minAngleDeg, maxAngleDeg);
        }

        public float ClampLength(int index, float length)
        {
            float baseLength = segmentLengths[index];
            return Mathf.Clamp(length,
                baseLength * (1f + minExtension),
                baseLength * (1f + maxExtension));
        }
    }
}
