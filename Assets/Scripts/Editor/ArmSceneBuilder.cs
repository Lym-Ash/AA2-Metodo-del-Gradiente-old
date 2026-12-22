using System;
using System.Text;
using AA2.Arm;
using AA2.Core;
using AA2.Game;
using AA2.Target;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace AA2.EditorTools
{
    /// <summary>
    /// Genera la escena jugable: almacén, Doctor Octopus con 4 brazos de 6
    /// articulaciones controlados por IK de descenso de gradiente, Spider-Man
    /// saltando de forma aleatoria dentro de un cuadrado de 4 barras y el HUD.
    /// Menú: AA2 ▸ Crear escena de brazos (FK)
    /// </summary>
    public static class ArmSceneBuilder
    {
        public const string ScenePath = "Assets/Scenes/AA2_Brazos.unity";

        [MenuItem("AA2/Crear escena de brazos (FK)")]
        public static void BuildAndSave()
        {
            EnsureFolder("Assets/Scenes");
            EnsureFolder("Assets/Materials");

            Material bodyMat = GetOrCreateMaterial("DocOck_Body", new Color(0.09f, 0.15f, 0.17f), 0.35f, 0.55f, null);
            Material metalMat = GetOrCreateMaterial("DocOck_Metal", new Color(0.36f, 0.39f, 0.44f), 0.75f, 0.6f, null);
            Material jointMat = GetOrCreateMaterial("DocOck_Joint", new Color(0.95f, 0.45f, 0.08f), 0.2f, 0.6f, new Color(1f, 0.35f, 0.03f) * 2.2f);
            Material groundMat = GetOrCreateMaterial("Almacen_Suelo", new Color(0.14f, 0.14f, 0.15f), 0.05f, 0.25f, null);
            Material crateMat = GetOrCreateMaterial("Almacen_Caja", new Color(0.33f, 0.26f, 0.18f), 0.05f, 0.2f, null);
            Material redMat = GetOrCreateMaterial("Arana_Rojo", new Color(0.72f, 0.07f, 0.07f), 0.1f, 0.5f, null);
            Material blueMat = GetOrCreateMaterial("Arana_Azul", new Color(0.06f, 0.13f, 0.45f), 0.1f, 0.5f, null);
            Material whiteMat = GetOrCreateMaterial("Arana_Blanco", new Color(0.95f, 0.95f, 0.95f), 0.0f, 0.4f, null);

            Scene scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);

            BuildEnvironment(groundMat, crateMat);
            OctopusArm[] arms = BuildDocOck(bodyMat, metalMat, jointMat);
            SpiderManTarget spider = BuildSpiderMan(redMat, blueMat, whiteMat);
            ArmIKController[] controllers = AttachControllers(arms, spider.transform);
            BuildGameManager(controllers, spider);
            BuildCameraAndLight();

            bool ok = Verify(arms);
            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene, ScenePath);
            AssetDatabase.SaveAssets();
            AssetDatabase.Refresh();

            string msg = "[AA2] ARM SCENE " + (ok ? "OK" : "FAILED") +
                         " — brazos=" + arms.Length +
                         ", controladores=" + controllers.Length +
                         ", objetivo=SpiderMan";
            if (ok)
            {
                Debug.Log(msg);
            }
            else
            {
                Debug.LogError(msg);
                if (Application.isBatchMode) throw new Exception(msg);
            }
        }

        static void BuildEnvironment(Material groundMat, Material crateMat)
        {
            GameObject root = new GameObject("Almacen");

            GameObject ground = GameObject.CreatePrimitive(PrimitiveType.Cube);
            ground.name = "Suelo";
            ground.transform.SetParent(root.transform, false);
            ground.transform.position = new Vector3(0f, -0.1f, 0f);
            ground.transform.localScale = new Vector3(30f, 0.2f, 30f);
            ground.GetComponent<MeshRenderer>().sharedMaterial = groundMat;

            for (int i = 0; i < 4; i++)
            {
                float x = (i % 2 == 0) ? -5.5f : 5.5f;
                float z = (i < 2) ? 6.5f : -4.5f;
                GameObject pillar = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
                pillar.name = "Pilar_" + i;
                pillar.transform.SetParent(root.transform, false);
                pillar.transform.position = new Vector3(x, 3f, z);
                pillar.transform.localScale = new Vector3(0.35f, 3f, 0.35f);
                pillar.GetComponent<MeshRenderer>().sharedMaterial = groundMat;
            }

            Vector3[] cratePositions =
            {
                new Vector3(4.2f, 0.4f, 3.2f),
                new Vector3(-4.6f, 0.4f, 2.4f),
                new Vector3(-3.9f, 1.2f, 2.8f),
                new Vector3(4.8f, 0.4f, -2.6f)
            };
            for (int i = 0; i < cratePositions.Length; i++)
            {
                GameObject crate = GameObject.CreatePrimitive(PrimitiveType.Cube);
                crate.name = "Caja_" + i;
                crate.transform.SetParent(root.transform, false);
                crate.transform.position = cratePositions[i];
                crate.transform.localScale = new Vector3(0.9f, 0.8f, 0.9f);
                crate.GetComponent<MeshRenderer>().sharedMaterial = crateMat;
            }

            // Cuadrado de 4 barras horizontales en el techo (lado 2,8 m,
            // centrado sobre la zona de saltos). Spider-Man salta dentro.
            GameObject frame = new GameObject("Cuadrado_Barras");
            frame.transform.SetParent(root.transform, false);

            const float side = 2.8f;
            const float centerZ = 2.2f;
            const float barY = 4.0f;
            Vector3[] barPositions =
            {
                new Vector3(0f, barY, centerZ - side * 0.5f),
                new Vector3(0f, barY, centerZ + side * 0.5f),
                new Vector3(-side * 0.5f, barY, centerZ),
                new Vector3(side * 0.5f, barY, centerZ)
            };
            Vector3[] barScales =
            {
                new Vector3(side + 0.14f, 0.12f, 0.14f),
                new Vector3(side + 0.14f, 0.12f, 0.14f),
                new Vector3(0.14f, 0.12f, side + 0.14f),
                new Vector3(0.14f, 0.12f, side + 0.14f)
            };

            for (int i = 0; i < 4; i++)
            {
                GameObject bar = GameObject.CreatePrimitive(PrimitiveType.Cube);
                bar.name = "Barra_" + i;
                bar.transform.SetParent(frame.transform, false);
                bar.transform.position = barPositions[i];
                bar.transform.localScale = barScales[i];
                bar.GetComponent<MeshRenderer>().sharedMaterial = groundMat;
            }
        }

        static OctopusArm[] BuildDocOck(Material bodyMat, Material metalMat, Material jointMat)
        {
            GameObject doc = new GameObject("DrOctopus");

            GameObject body = GameObject.CreatePrimitive(PrimitiveType.Capsule);
            body.name = "Cuerpo";
            body.transform.SetParent(doc.transform, false);
            body.transform.position = new Vector3(0f, 1.05f, 0f);
            body.transform.localScale = new Vector3(0.85f, 1.05f, 0.85f);
            body.GetComponent<MeshRenderer>().sharedMaterial = bodyMat;

            GameObject head = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            head.name = "Cabeza";
            head.transform.SetParent(doc.transform, false);
            head.transform.position = new Vector3(0f, 2.20f, 0f);
            head.transform.localScale = Vector3.one * 0.55f;
            head.GetComponent<MeshRenderer>().sharedMaterial = bodyMat;

            // 4 brazos activos: dos altos y dos bajos, a izquierda y derecha.
            Vector3[] basePositions =
            {
                new Vector3(0.42f, 1.92f, 0.10f),
                new Vector3(-0.42f, 1.92f, 0.10f),
                new Vector3(0.40f, 1.58f, 0.10f),
                new Vector3(-0.40f, 1.58f, 0.10f)
            };
            Vector3[] baseEulers =
            {
                new Vector3(58f, 28f, 0f),
                new Vector3(58f, -28f, 0f),
                new Vector3(40f, 35f, 0f),
                new Vector3(40f, -35f, 0f)
            };

            OctopusArm[] arms = new OctopusArm[basePositions.Length];
            for (int i = 0; i < arms.Length; i++)
            {
                GameObject armObject = new GameObject("Brazo_" + i);
                armObject.transform.SetParent(doc.transform, false);

                OctopusArm arm = armObject.AddComponent<OctopusArm>();
                arm.definition.id = "Brazo_" + i;
                arm.definition.basePosition = basePositions[i];
                arm.definition.baseEuler = baseEulers[i];
                arm.definition.poseSign = (i % 2 == 0) ? 1f : -1f;
                arm.segmentMaterial = metalMat;
                arm.jointMaterial = metalMat;
                arm.pincerMaterial = jointMat;

                arm.Build();
                arm.SetAngles(arm.DefaultPose());
                arms[i] = arm;
            }

            return arms;
        }

        static SpiderManTarget BuildSpiderMan(Material red, Material blue, Material white)
        {
            GameObject root = new GameObject("SpiderMan");
            root.transform.position = new Vector3(0f, 2.2f, 1.2f);

            GameObject torso = GameObject.CreatePrimitive(PrimitiveType.Capsule);
            torso.name = "Torso";
            torso.transform.SetParent(root.transform, false);
            torso.transform.localScale = new Vector3(0.42f, 0.30f, 0.42f);
            torso.GetComponent<MeshRenderer>().sharedMaterial = red;

            GameObject head = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            head.name = "Cabeza";
            head.transform.SetParent(root.transform, false);
            head.transform.localPosition = new Vector3(0f, 0.48f, 0f);
            head.transform.localScale = Vector3.one * 0.32f;
            head.GetComponent<MeshRenderer>().sharedMaterial = red;

            for (int side = -1; side <= 1; side += 2)
            {
                GameObject eye = GameObject.CreatePrimitive(PrimitiveType.Sphere);
                eye.name = "Ojo_" + side;
                eye.transform.SetParent(root.transform, false);
                eye.transform.localPosition = new Vector3(side * 0.08f, 0.52f, 0.13f);
                eye.transform.localScale = Vector3.one * 0.10f;
                eye.GetComponent<MeshRenderer>().sharedMaterial = white;

                GameObject arm = GameObject.CreatePrimitive(PrimitiveType.Capsule);
                arm.name = "Brazo_" + side;
                arm.transform.SetParent(root.transform, false);
                arm.transform.localPosition = new Vector3(side * 0.33f, 0.16f, 0f);
                arm.transform.localRotation = Quaternion.Euler(0f, 0f, side * 55f);
                arm.transform.localScale = new Vector3(0.11f, 0.2f, 0.11f);
                arm.GetComponent<MeshRenderer>().sharedMaterial = blue;

                GameObject leg = GameObject.CreatePrimitive(PrimitiveType.Capsule);
                leg.name = "Pierna_" + side;
                leg.transform.SetParent(root.transform, false);
                leg.transform.localPosition = new Vector3(side * 0.18f, -0.42f, 0f);
                leg.transform.localRotation = Quaternion.Euler(0f, 0f, -side * 25f);
                leg.transform.localScale = new Vector3(0.11f, 0.26f, 0.11f);
                leg.GetComponent<MeshRenderer>().sharedMaterial = blue;
            }

            SpiderManTarget target = root.AddComponent<SpiderManTarget>();
            target.min = new Vector3(-1.0f, 2.0f, 1.6f);
            target.max = new Vector3(1.0f, 3.1f, 2.8f);
            target.jumpDuration = 0.7f;
            target.jumpArcHeight = 0.6f;
            target.pauseMin = 0.05f;
            target.pauseMax = 0.2f;
            target.minJumpDistance = 0.85f;
            target.startPoint = new Vector3(1.0f, 3.0f, 2.7f);
            target.holdPoint = new Vector3(0f, 2.1f, 0.9f);
            return target;
        }

        static ArmIKController[] AttachControllers(OctopusArm[] arms, Transform spider)
        {
            ArmIKController[] controllers = new ArmIKController[arms.Length];
            for (int i = 0; i < arms.Length; i++)
            {
                ArmIKController controller = arms[i].gameObject.AddComponent<ArmIKController>();
                controller.arm = arms[i];
                controller.target = spider;
                controller.followRadius = 0.7f;
                controller.lungeRange = 1.8f;
                controller.bodyRadius = 0.3f;
                controller.lungeSpeedMultiplier = 3.5f;
                controller.wavePhase = i * 1.3f;
                controllers[i] = controller;
            }

            return controllers;
        }

        static void BuildGameManager(ArmIKController[] controllers, SpiderManTarget spider)
        {
            GameObject gameObject = new GameObject("Juego");
            GameManager manager = gameObject.AddComponent<GameManager>();
            manager.arms = controllers;
            manager.spider = spider;
            manager.armsNeeded = 2;
            manager.timeLimit = 90f;
        }

        static void BuildCameraAndLight()
        {
            GameObject cameraObject = new GameObject("Main Camera");
            cameraObject.tag = "MainCamera";
            Camera camera = cameraObject.AddComponent<Camera>();
            camera.fieldOfView = 50f;
            cameraObject.transform.position = new Vector3(4.8f, 3.4f, 7.4f);
            cameraObject.transform.LookAt(new Vector3(0f, 2.4f, 1.2f));

            GameObject key = new GameObject("KeyLight");
            Light keyLight = key.AddComponent<Light>();
            keyLight.type = LightType.Directional;
            keyLight.intensity = 1.15f;
            keyLight.color = new Color(1f, 0.96f, 0.9f);
            keyLight.shadows = LightShadows.Soft;
            key.transform.rotation = Quaternion.Euler(48f, -32f, 0f);

            GameObject rim = new GameObject("RimLight");
            Light rimLight = rim.AddComponent<Light>();
            rimLight.type = LightType.Point;
            rimLight.intensity = 5f;
            rimLight.range = 9f;
            rimLight.color = new Color(1f, 0.5f, 0.18f);
            rim.transform.position = new Vector3(0f, 1.2f, 2.6f);

            RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Flat;
            RenderSettings.ambientLight = new Color(0.22f, 0.24f, 0.28f);
        }

        static bool Verify(OctopusArm[] arms)
        {
            bool ok = true;
            float maxError = 0f;
            StringBuilder log = new StringBuilder();

            for (int i = 0; i < arms.Length; i++)
            {
                OctopusArm arm = arms[i];
                int joints = arm.JointCount;
                if (joints < 4 || joints > 7)
                {
                    ok = false;
                    log.AppendLine("Brazo " + i + ": " + joints + " articulaciones (fuera de 4-7)");
                }

                float error = arm.FkTipError();
                maxError = Mathf.Max(maxError, error);
                if (error > 1e-3f) ok = false;

                Vec3[] positions;
                arm.ComputeEndEffector(out positions);
                for (int j = 0; j < joints; j++)
                {
                    float expected = arm.definition.segmentLengths[j];
                    float actual = Vec3.Distance(positions[j], positions[j + 1]);
                    if (Mathf.Abs(expected - actual) > 1e-3f)
                    {
                        ok = false;
                        log.AppendLine("Brazo " + i + " segmento " + j + ": longitud " + actual + " != " + expected);
                    }
                }

                log.AppendLine("Brazo " + i + ": joints=" + joints + " errorPinza=" + error.ToString("F5"));
            }

            Debug.Log("[AA2] Verificación de brazos — error máximo=" + maxError.ToString("F5") + "\n" + log);
            return ok;
        }

        static void EnsureFolder(string path)
        {
            if (AssetDatabase.IsValidFolder(path)) return;
            string parent = System.IO.Path.GetDirectoryName(path).Replace('\\', '/');
            string name = System.IO.Path.GetFileName(path);
            if (!AssetDatabase.IsValidFolder(parent)) EnsureFolder(parent);
            AssetDatabase.CreateFolder(parent, name);
        }

        static Material GetOrCreateMaterial(string name, Color color, float metallic, float smoothness, Color? emission)
        {
            string path = "Assets/Materials/" + name + ".mat";
            Material existing = AssetDatabase.LoadAssetAtPath<Material>(path);
            if (existing != null) return existing;

            Shader shader = Shader.Find("Standard");
            if (shader == null) shader = Shader.Find("Diffuse");

            Material material = new Material(shader);
            material.name = name;
            material.color = color;
            if (material.HasProperty("_Metallic")) material.SetFloat("_Metallic", metallic);
            if (material.HasProperty("_Glossiness")) material.SetFloat("_Glossiness", smoothness);
            if (emission.HasValue)
            {
                material.EnableKeyword("_EMISSION");
                material.SetColor("_EmissionColor", emission.Value);
            }

            AssetDatabase.CreateAsset(material, path);
            return material;
        }
    }
}
