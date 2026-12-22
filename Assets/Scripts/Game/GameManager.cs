using AA2.Arm;
using AA2.Target;
using UnityEngine;

namespace AA2.Game
{
    /// <summary>
    /// Lógica del minijuego: espera a que al menos N brazos cierren la pinza sobre
    /// Spider-Man, lleva el tiempo y muestra un HUD mínimo. R reinicia.
    /// </summary>
    public class GameManager : MonoBehaviour
    {
        public ArmIKController[] arms;
        public SpiderManTarget spider;
        public int armsNeeded = 2;
        public float timeLimit = 90f;

        public int GrippedArms { get; private set; }
        public float Elapsed { get; private set; }
        public bool Won { get; private set; }
        public bool Lost { get; private set; }

        void Update()
        {
            if (!Won && !Lost)
            {
                Elapsed += Time.deltaTime;

                GrippedArms = 0;
                if (arms != null)
                {
                    for (int i = 0; i < arms.Length; i++)
                    {
                        if (arms[i] != null && arms[i].Gripped) GrippedArms++;
                    }
                }

                if (GrippedArms >= armsNeeded)
                {
                    Won = true;
                    if (spider != null)
                    {
                        spider.BeginCapture();
                        spider.frozen = true;
                    }
                }
                else if (Elapsed >= timeLimit)
                {
                    Lost = true;
                }
            }

            if (Input.GetKeyDown(KeyCode.R)) Restart();
        }

        public void Restart()
        {
            Elapsed = 0f;
            Won = false;
            Lost = false;
            GrippedArms = 0;

            if (spider != null)
            {
                spider.frozen = false;
                spider.ResetTarget();
            }

            if (arms != null)
            {
                for (int i = 0; i < arms.Length; i++)
                {
                    if (arms[i] != null) arms[i].ResetArm();
                }
            }
        }

        void OnGUI()
        {
            GUIStyle label = new GUIStyle(GUI.skin.label);
            label.fontSize = 18;
            label.normal.textColor = Color.white;
            GUI.Label(new Rect(16f, 12f, 320f, 26f), "Tiempo: " + Elapsed.ToString("0.0") + " s", label);
            GUI.Label(new Rect(16f, 40f, 320f, 26f), "Brazos: " + Mathf.Min(GrippedArms, armsNeeded) + " / " + armsNeeded, label);

            if (!Won && !Lost) return;

            GUIStyle big = new GUIStyle(GUI.skin.label);
            big.fontSize = 42;
            big.alignment = TextAnchor.MiddleCenter;
            big.normal.textColor = Won ? new Color(1f, 0.85f, 0.2f) : new Color(1f, 0.4f, 0.3f);
            GUI.Label(new Rect(0f, Screen.height * 0.35f, Screen.width, 70f),
                Won ? "¡ATRAPADO!" : "Se escapó...", big);

            GUIStyle small = new GUIStyle(GUI.skin.label);
            small.fontSize = 20;
            small.alignment = TextAnchor.MiddleCenter;
            small.normal.textColor = Color.white;
            GUI.Label(new Rect(0f, Screen.height * 0.35f + 70f, Screen.width, 30f),
                "Pulsa R para reiniciar", small);
        }
    }
}
