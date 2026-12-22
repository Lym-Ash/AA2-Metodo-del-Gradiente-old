using System.Text;
using AA2.Core;
using UnityEditor;
using UnityEngine;
using Random = UnityEngine.Random;

namespace AA2.EditorTools
{

    public static class MathSelfTest
    {
        const float Tol = 2e-3f;

        static int _checks;
        static int _fails;
        static StringBuilder _log;

        [MenuItem("AA2/Verificar matematicas (Core)")]
        public static void Run()
        {
            _checks = 0;
            _fails = 0;
            _log = new StringBuilder();
            Random.InitState(20261208);

            TestElementalRotations();
            TestAxisAngle();
            TestQuaternionExtraction();
            TestComposition();
            TestInverseRigid();
            TestAngles();

            string summary = "Comprobaciones: " + _checks + " | Fallos: " + _fails;
            if (_fails == 0)
            {
                Debug.Log("[AA2] MATH SELF-TEST OK — " + summary);
                if (!Application.isBatchMode)
                    EditorUtility.DisplayDialog("AA2 · Core matemático", "TODO OK\n\n" + summary, "Cerrar");
            }
            else
            {
                Debug.LogError("[AA2] MATH SELF-TEST FAILED — " + summary + "\n" + _log);
                if (!Application.isBatchMode)
                    EditorUtility.DisplayDialog("AA2 · Core matemático",
                        "HAY FALLOS\n\n" + summary + "\n\nMira la consola para el detalle.", "Cerrar");
                if (Application.isBatchMode)
                    throw new System.Exception("AA2 math self-test failed: " + summary);
            }
        }

        static void TestElementalRotations()
        {
            for (int i = 0; i < 60; i++)
            {
                float deg = Random.Range(-180f, 180f);
                float rad = deg * MathUtil.Deg2Rad;
                CompareRotation(Mat4.RotX(rad), Quaternion.Euler(deg, 0f, 0f), "RotX");
                CompareRotation(Mat4.RotY(rad), Quaternion.Euler(0f, deg, 0f), "RotY");
                CompareRotation(Mat4.RotZ(rad), Quaternion.Euler(0f, 0f, deg), "RotZ");
            }
        }

        static void TestAxisAngle()
        {
            for (int i = 0; i < 60; i++)
            {
                Vector3 axis = Random.onUnitSphere;
                float deg = Random.Range(-180f, 180f);
                CompareRotation(
                    Mat4.RotAxisAngle(Vec3.FromUnity(axis), deg * MathUtil.Deg2Rad),
                    Quaternion.AngleAxis(deg, axis),
                    "RotAxisAngle");
            }
        }

        static void TestQuaternionExtraction()
        {
            for (int i = 0; i < 100; i++)
            {
                Quaternion q = Random.rotation;
                Mat4 m = Mat4.FromPositionRotation(Vec3.Zero, q);
                Quaternion back = m.ToQuaternion();

                Record(Mathf.Abs(Quaternion.Dot(back, back) - 1f) < 1e-3f, "Quaternion normalizado");

                for (int k = 0; k < 3; k++)
                {
                    Vector3 p = RandomPoint();
                    Vector3 expected = q * p;
                    Vector3 got = back * p;
                    Record((got - expected).magnitude < Tol, "ToQuaternion");
                }
            }
        }

        static void TestComposition()
        {
            for (int i = 0; i < 100; i++)
            {
                Quaternion qa = Random.rotation;
                Quaternion qb = Random.rotation;
                Mat4 a = Mat4.FromPositionRotation(new Vec3(1f, 2f, -3f), qa);
                Mat4 b = Mat4.FromPositionRotation(new Vec3(-4f, 0.5f, 2f), qb);

                Vector3 p = RandomPoint();
                Vector3 expected = qa * (qb * p) + new Vector3(1f, 2f, -3f) + qa * new Vector3(-4f, 0.5f, 2f);
                Vector3 got = (a * b).TransformPoint(Vec3.FromUnity(p)).ToUnity();
                Record((got - expected).magnitude < Tol, "Composicion A*B");
            }
        }

        static void TestInverseRigid()
        {
            for (int i = 0; i < 100; i++)
            {
                Mat4 m = Mat4.FromPositionRotation(
                    new Vec3(Random.Range(-5f, 5f), Random.Range(-5f, 5f), Random.Range(-5f, 5f)),
                    Random.rotation);

                Vec3 p = Vec3.FromUnity(RandomPoint());
                Vec3 roundTrip = m.InverseRigid().TransformPoint(m.TransformPoint(p));
                Record((roundTrip - p).Magnitude < Tol, "InverseRigid");
            }
        }

        static void TestAngles()
        {
            Record(Mathf.Abs(MathUtil.WrapDegrees(370f) - 10f) < 1e-4f, "WrapDegrees(370)");
            Record(Mathf.Abs(MathUtil.WrapDegrees(-190f) - 170f) < 1e-4f, "WrapDegrees(-190)");
            Record(Mathf.Abs(MathUtil.DeltaAngle(350f, 10f) - 20f) < 1e-4f, "DeltaAngle(350,10)");
            Record(Mathf.Abs(MathUtil.DeltaAngle(10f, 350f) + 20f) < 1e-4f, "DeltaAngle(10,350)");
            Record(Mathf.Abs(MathUtil.Clamp(1.5f, -1f, 1f) - 1f) < 1e-4f, "Clamp");
        }

        static void CompareRotation(Mat4 m, Quaternion q, string label)
        {
            for (int k = 0; k < 3; k++)
            {
                Vector3 p = RandomPoint();
                Vector3 expected = q * p;
                Vector3 got = m.TransformPoint(Vec3.FromUnity(p)).ToUnity();
                Record((got - expected).magnitude < Tol, label);
            }
        }

        static Vector3 RandomPoint()
        {
            return new Vector3(Random.Range(-10f, 10f), Random.Range(-10f, 10f), Random.Range(-10f, 10f));
        }

        static void Record(bool ok, string label)
        {
            _checks++;
            if (ok) return;
            _fails++;
            if (_fails <= 20) _log.AppendLine("FALLO: " + label);
        }
    }
}
